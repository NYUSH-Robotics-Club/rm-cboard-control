#!/usr/bin/env python3
"""Offline sentry calibration from can_calibrate watch JSONL or gimbal_monitor CSV."""
import argparse
import csv
import json
import math
from pathlib import Path
from statistics import fmean, pstdev

TURN = 8192
TICKS_PER_RAD = TURN / math.tau


def finite(value):
    value = float(value)
    if not math.isfinite(value):
        raise ValueError('expected a finite number')
    return value


def samples(path):
    with path.open(encoding='utf-8') as stream:
        for line in stream:
            if line.strip():
                yield json.loads(line)


def fresh(row):
    return row and not row.get('stale') and row.get('age_ms', 0) <= 500


def limits(path, bus, std_id, margin_deg):
    if margin_deg < 0:
        raise ValueError('margin must be nonnegative')
    raw = [r['angle_raw'] for frame in samples(path) for r in frame['dji']
           if r['channel'] == bus and r['std_id'] == std_id and fresh(r)]
    if not raw:
        raise ValueError(f'no fresh CAN{bus} 0x{std_id:03X} samples')
    if not all(0 <= q < TURN for q in raw):
        raise ValueError('encoder ticks must be in [0, 8192)')
    q = lo = hi = raw[0]
    for angle in raw[1:]:
        q += (angle - q + TURN // 2) % TURN - TURN // 2
        lo, hi = min(lo, q), max(hi, q)
    x = fmean(math.cos(t / TICKS_PER_RAD) for t in raw)
    y = fmean(math.sin(t / TICKS_PER_RAD) for t in raw)
    mean = None
    if math.hypot(x, y) > 1e-12:
        mean = (math.atan2(y, x) * TICKS_PER_RAD) % TURN
        if mean == TURN:  # Rounding just below zero.
            mean = 0.0
    span = hi - lo
    margin = margin_deg * TURN / 360
    # A stationary capture gives a zero, but cannot establish mechanical travel.
    safe = [lo + margin, (lo + hi) / 2, hi - margin] if 2 * margin < span < TURN else None
    return dict(samples=len(raw), circular_mean_ticks=mean,
                raw_start_ticks=raw[0], raw_end_ticks=raw[-1],
                raw_min_ticks=min(raw), raw_max_ticks=max(raw),
                unwrapped_min_ticks=lo, unwrapped_max_ticks=hi, net_delta_ticks=q - raw[0],
                span_ticks=span, span_deg=span * 360 / TURN, soft_limits_unwrapped_ticks=safe,
                soft_limits_raw_ticks=[v % TURN for v in safe] if safe else None,
                half_range_deg=span * 180 / TURN - margin_deg if safe else None)


def swerve(path):
    errors = [[], []]
    rates = []
    peaks = {}
    for frame in samples(path):
        for row in frame.get('dji', []):
            motor_id = row['std_id']
            if row['channel'] == 1 and motor_id in (0x201, 0x202, 0x205, 0x206) and fresh(row):
                rpm, current = peaks.get(motor_id, (0, 0))
                peaks[motor_id] = (max(rpm, abs(row['speed_rpm'])), max(current, abs(row['current_raw'])))
        state = frame.get('sentry')
        if fresh(state) and state.get('running', True):
            for i in range(2):
                errors[i].append(finite(state['steer_error_deg'][i]))
        imu = frame.get('imu')
        if fresh(imu) and imu.get('valid', True) and imu.get('gyro_z_deg_s') is not None:
            rates.append(finite(imu['gyro_z_deg_s']))

    result = dict(gyro_samples=len(rates), gyro_z_mean_deg_s=fmean(rates) if rates else None,
                  gyro_z_std_deg_s=pstdev(rates) if rates else None)
    for i, name in enumerate(('A', 'B')):
        err = errors[i]
        module = dict(steer_error_rms_deg=math.sqrt(fmean(e*e for e in err)) if err else None,
                      steer_error_max_abs_deg=max(map(abs, err), default=None))
        for motor, base in (('drive', 0x201), ('steer', 0x205)):
            rpm, current = peaks.get(base + i, (None, None))
            module[motor + '_max_abs_rpm'] = rpm
            module[motor + '_max_abs_current_raw'] = current
        result[name] = module
    if not (rates or any(errors) or peaks):
        raise ValueError(f'no fresh swerve or IMU data in {path}')
    return result


def toe(forward, reverse, speed, radius, sign):
    """Use matched steady straight-line windows with both yaw axes fixed.

    Assumes Sentry FLU geometry: module A at rear (-R, 0), module B at front (+R, 0),
    +X along A -> B, and d = (delta_A - delta_B) / 2 so omega_odd = -u * d / R.
    """
    if speed <= 0 or radius <= 0:
        raise ValueError('speed magnitude and radius must be positive')
    if forward is None or reverse is None:
        raise ValueError('both runs require valid gyro samples')
    omega = math.radians(forward - reverse) / 2
    d = -math.asin(max(-1, min(1, radius * omega / speed)))
    trim = sign * max(-TURN/360, min(TURN/360, 0.7 * TICKS_PER_RAD * d))
    return dict(omega_odd_rad_s=omega, toe_rad=d, toe_deg=math.degrees(d),
                delta_Z_A_ticks=-trim, delta_Z_B_ticks=trim)


def hover_points(path):
    with path.open(newline='', encoding='utf-8') as stream:
        for row in csv.DictReader(stream):
            # GIMBAL_MONITOR_CONTROL_ACTIVE = 8, voltage counts = 2.
            if (int(row['pitch_flags']) & 8 and int(row.get('pitch_command_unit', 2)) == 2
                    and int(row.get('pitch_command_status', 0)) == 0
                    and abs(finite(row['pitch_speed_actual_rpm'])) < 1):
                yield finite(row['pitch_position_actual_ticks']), finite(row['pitch_command_raw'])


def pitch_load(points):
    points = list(points)
    if len(points) < 2:
        raise ValueError('need at least two hover points')
    q, u = zip(*points)
    if min(q) < 0 or max(q) >= TURN or min(q) == max(q):
        raise ValueError('need distinct encoder positions in [0, 8192)')
    ref, bias = fmean(q), fmean(u)
    slope = math.fsum((x - ref) * (y - bias) for x, y in points) / math.fsum((x - ref)**2 for x in q)
    residual = max(abs(y - (bias + slope * (x - ref))) for x, y in points)
    return dict(load_gain=0.5, load_reference_ticks=ref, load_bias=bias, load_slope_per_tick=slope,
                load_min_ticks=min(q), load_max_ticks=max(q), load_output_max=1.2 * max(map(abs, u)),
                max_abs_residual=residual, samples=len(points))


def point(text):
    q, u = text.split(':')
    return finite(q), finite(u)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    sweep = commands.add_parser('limits', help='Hand sweep or stationary encoder capture')
    sweep.add_argument('--input', type=Path, required=True)
    sweep.add_argument('--bus', type=int, choices=(1, 2), required=True)
    sweep.add_argument('--id', type=lambda s: int(s, 0), required=True)
    sweep.add_argument('--margin-deg', type=finite, default=5.0)
    drive = commands.add_parser('swerve', help='Use steady forward/reverse recordings at equal speed')
    drive.add_argument('--input', type=Path, required=True)
    drive.add_argument('--reverse', type=Path)
    drive.add_argument('--speed-mps', type=finite, help='Measured speed magnitude for toe estimation')
    drive.add_argument('--radius-m', type=finite, default=0.260215)
    drive.add_argument('--steer-ccw-sign', type=int, choices=(-1, 1), default=-1)
    load = commands.add_parser('pitch-load', help='Fit hover voltage against encoder position')
    source = load.add_mutually_exclusive_group(required=True)
    source.add_argument('--points', type=point, nargs='+', metavar='ticks:voltage')
    source.add_argument('--csv', type=Path)
    args = parser.parse_args(argv)
    try:
        if args.command == 'limits':
            result = limits(args.input, args.bus, args.id, args.margin_deg)
        elif args.command == 'swerve':
            result = dict(forward=swerve(args.input))
            if args.reverse:
                result['reverse'] = swerve(args.reverse)
            if args.speed_mps is not None:
                if not args.reverse:
                    parser.error('--speed-mps requires --reverse')
                result['toe'] = toe(result['forward']['gyro_z_mean_deg_s'],
                                    result['reverse']['gyro_z_mean_deg_s'],
                                    args.speed_mps, args.radius_m, args.steer_ccw_sign)
        else:
            result = pitch_load(args.points or hover_points(args.csv))
        print(json.dumps(result, indent=2, allow_nan=False))
        if args.command == 'pitch-load':
            print('\n/* PitchControlConfig */')
            for key, value in result.items():
                if key.startswith('load_'):
                    literal = format(value, '.9g')
                    if '.' not in literal and 'e' not in literal:
                        literal += '.0'
                    print(f'.{key} = {literal}f,')
    except (OSError, KeyError, TypeError, ValueError, IndexError, OverflowError) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
