#!/usr/bin/env python3
"""Read CAN feedback over ST-Link without halting the running firmware.

Snapshot reads once. Watch displays live changes. Sweep reports the final range.
JSON returns one report, or one per sample for an unbounded watch.
"""
import argparse
import json
import math
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import time

import firmware as fw
import gimbal_monitor as monitor

HEADER = struct.Struct('<IIHHII')
IMU = struct.Struct('<IIHHI4fBB2x')
SENTRY = struct.Struct('<IIHHI2H2f2h2h4B')
OPTIONAL = {'g_imu_monitor': IMU.size, 'g_sentry_monitor': SENTRY.size}
DJI = struct.Struct('<IIHhhBB')
OTHER = struct.Struct('<IIHBB8s')
SIZE = HEADER.size + 22 * DJI.size + 8 * OTHER.size


def dji_hint(std_id):
    # Feedback addresses overlap between ESC families. ID alone cannot identify a model.
    hints = []
    if std_id <= 0x208:
        hints.append(f'M3508/M2006 #{std_id - 0x200}')
    if std_id >= 0x205:
        hints.append(f'GM6020 #{std_id - 0x204}')
    return ' or '.join(hints)


def decode_snapshot(data, tick):
    if len(data) != SIZE:
        raise fw.Failure(f'Expected {SIZE} CAN probe bytes, got {len(data)}')
    seq, magic, version, size, can1, can2 = HEADER.unpack_from(data)
    if seq & 1:
        raise fw.Failure('CAN probe update in progress')
    if (magic, version, size) != (0x43414E50, 1, SIZE):
        raise fw.Failure('Uninitialized or incompatible CAN probe')
    dji, other = [], []
    offset = HEADER.size
    for i in range(22):
        last, count, angle, rpm, current, temp, valid = DJI.unpack_from(data, offset)
        offset += DJI.size
        if valid:
            std_id = 0x201 + i % 11
            dji.append(dict(channel=1 + i // 11, std_id=std_id, hint=dji_hint(std_id),
                            age_ms=(tick-last) & 0xffffffff, rx_count=count, angle_raw=angle,
                            speed_rpm=rpm, current_raw=current, temp_c=temp))
    for last, count, std_id, ch, dlc, payload in OTHER.iter_unpack(data[offset:]):
        if count:
            other.append(dict(channel=ch+1, std_id=None if std_id == 0xffff else std_id,
                              age_ms=(tick-last) & 0xffffffff, rx_count=count,
                              dlc=dlc, data=payload[:dlc].hex()))
    for row in dji + other:
        row['stale'] = row['age_ms'] > 500
    return dict(seq=seq, tick_ms=tick, total_rx_frames=[can1, can2], dji=dji, other=other)


def read_coherent(client, symbol, dump_path=None):
    """Accept only an even sequence that stays unchanged throughout the read."""
    address, size = symbol
    for _ in range(10):
        if dump_path is None:
            words = client.words(address, size // 4)
            data = struct.pack(f'<{len(words)}I', *words)
        else:
            dump_path.unlink(missing_ok=True)
            client.call(f'dump_image {fw.tcl_word(dump_path.as_posix())} 0x{address:x} {size}')
            if not dump_path.is_file() or dump_path.stat().st_size != size:
                raise fw.Failure('OpenOCD snapshot dump failed')
            data = dump_path.read_bytes()
        seq, = struct.unpack_from('<I', data)
        if not seq & 1 and seq == client.words(address, 1)[0]:
            return data
    raise fw.Failure(f'No coherent snapshot at 0x{address:x} after 10 attempts')


def decode_monitor(name, data, tick):
    if not any(data):
        return None  # First control cycle has not published yet.
    imu = name == 'g_imu_monitor'
    layout, expected = (IMU, 0x494D554D) if imu else (SENTRY, 0x53454E4D)
    seq, magic, version, size, last, *fields = layout.unpack(data)
    if seq & 1 or (magic, version, size) != (expected, 1, layout.size):
        raise fw.Failure(f'Incompatible {name} snapshot')
    values = dict(seq=seq, tick_ms=last, age_ms=(tick-last) & 0xffffffff)
    if imu:
        for key, value in zip(('yaw_deg', 'pitch_deg', 'roll_deg', 'gyro_z_deg_s'), fields):
            values[key] = value if math.isfinite(value) else None
        values.update(calibrated=bool(fields[4]), valid=bool(fields[5]))
    else:
        values.update(steer_target_ticks=fields[:2], steer_error_deg=fields[2:4],
                      steer_voltage=fields[4:6], drive_target_rpm=fields[6:8],
                      align_state=fields[8], running=bool(fields[9]),
                      drive_gated=bool(fields[10]), outputs_armed=bool(fields[11]))
    return values


def read_snapshot(client, symbols, dump_path=None):
    data = read_coherent(client, symbols['g_can_probe'], dump_path)
    extra = {name: read_coherent(client, symbols[name], dump_path) for name in OPTIONAL if name in symbols}
    tick = client.words(symbols['uwTick'][0], 1)[0]
    sample = decode_snapshot(data, tick)
    for name, block in extra.items():
        key = 'imu' if name == 'g_imu_monitor' else 'sentry'
        sample[key] = decode_monitor(name, block, tick)
    return sample


def track(sample, history, threshold, hz=10.0):
    """Accumulate the shortest signed step between samples, keeping raw extrema."""
    for row in sample['dji']:
        key = row['channel'], row['std_id']
        if row['stale']:
            # Never bridge a gap with an assumed shortest step on reconnect.
            history.pop(key, None)
            row.update(moved=False, delta_ticks=0, peak_abs_rpm=0, aliasing_warning=False)
            continue
        angle = row['angle_raw']
        prev = history.get(key, {})
        step = (angle - prev.get('end_angle', angle) + 4096) % 8192 - 4096
        delta = prev.get('delta_ticks', 0) + step
        peak = max(prev.get('peak_abs_rpm', 0), abs(row['speed_rpm']))
        row.update(start_angle=prev.get('start_angle', angle), end_angle=angle,
                   min_angle=min(prev.get('min_angle', angle), angle),
                   max_angle=max(prev.get('max_angle', angle), angle),
                   delta_ticks=delta, peak_abs_rpm=peak,
                   aliasing_warning=peak >= 15 * hz, moved=abs(delta) >= threshold or peak >= 5)
        history[key] = row
    sample['dji'].sort(key=lambda r: (not r['moved'], -abs(r['delta_ticks']), -r['peak_abs_rpm']))


def display(sample, tracking):
    can1, can2 = sample['total_rx_frames']
    print(f"Tick {sample['tick_ms']} ms   CAN1 {can1} frames   CAN2 {can2} frames")
    for key in ('imu', 'sentry'):
        if key in sample:
            print(key.upper(), json.dumps(sample[key]))
    stats = '  Start   End   Min   Max   Delta  PeakRPM' if tracking else ''
    print('  Bus  ID     Age(ms) Angle   RPM Current  °C      Count' + stats + '  DJI hint')
    for r in sample['dji']:
        mark = '*' if r.get('moved') else ' '
        warning = ' ALIAS RISK' if r.get('aliasing_warning') else ''
        stats = ('  {start_angle:5} {end_angle:5} {min_angle:5} {max_angle:5} '
                 '{delta_ticks:+7} {peak_abs_rpm:8}'.format(**r)) if tracking and not r['stale'] else ''
        if r['stale']:
            stats = ' STALE'
        print(mark + ' CAN{channel} 0x{std_id:03X} {age_ms:8} {angle_raw:5} {speed_rpm:5} '
              '{current_raw:7} {temp_c:3} {rx_count:10}'.format(**r) + stats + '  ' + r['hint'] + warning)
    for r in sample['other']:
        label = 'extended' if r['std_id'] is None else f"0x{r['std_id']:03X}"
        print('  CAN{channel} {label}  age={age_ms}ms  count={rx_count}  '
              'DLC={dlc}  {data}'.format(label=label, **r) + (' STALE' if r['stale'] else ''))
    if tracking:
        print('* moved    Delta in encoder ticks, peak in absolute RPM')
    sys.stdout.flush()


def collect(client, symbols, args, dump_path=None):
    history = {}
    tracking = args.mode != 'snapshot'
    live = args.mode == 'watch' and (not args.json or args.duration == 0)
    started = time.monotonic()
    sample = None
    try:
        while True:
            before = time.monotonic()
            if sample and args.duration and before - started >= args.duration:
                break
            current = read_snapshot(client, symbols, dump_path)
            if tracking:
                track(current, history, args.move_threshold_ticks, args.hz)
            sample = current
            if live:
                if args.json:
                    print(json.dumps(sample), flush=True)
                else:
                    if sys.stdout.isatty():
                        print('\033[2J\033[H', end='')
                    display(sample, tracking)
            if not tracking:
                break
            deadline = before + 1 / args.hz
            if args.duration:
                deadline = min(deadline, started + args.duration)
            time.sleep(max(0, deadline - time.monotonic()))
    except KeyboardInterrupt:
        if sample is None:
            raise
    if not live:
        if args.json:
            print(json.dumps(sample))
        else:
            display(sample, tracking)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    target = parser.add_mutually_exclusive_group()
    target.add_argument('--robot', choices=fw.ROBOTS, help='Use the configured build mode')
    target.add_argument('--elf', type=Path, help='Exact firmware ELF')
    parser.add_argument('--swd-khz', type=int, default=4000, help='SWD speed after Flash verification (1000..4000)')
    parser.add_argument('--serial', help='ST-Link serial number')
    parser.add_argument('--prepare-only', action='store_true', help='Check ELF locally without hardware')
    parser.add_argument('--mode', choices=('snapshot', 'watch', 'sweep'), default='snapshot')
    parser.add_argument('--duration', type=float, default=5.0, help='Seconds, 0 until Ctrl+C')
    parser.add_argument('--hz', type=float, default=10.0)
    parser.add_argument('--move-threshold-ticks', type=int, default=25)
    parser.add_argument('--with-imu', action='store_true', help='Include available IMU and sentry snapshots')
    parser.add_argument('--json', action='store_true')
    args = parser.parse_args(argv)
    if not 1000 <= args.swd_khz <= 4000:
        parser.error('--swd-khz must be between 1000 and 4000')
    if not math.isfinite(args.duration) or args.duration < 0:
        parser.error('--duration must be finite and nonnegative')
    if not math.isfinite(args.hz) or args.hz <= 0 or args.move_threshold_ticks < 0:
        parser.error('--hz must be finite and positive, --move-threshold-ticks nonnegative')

    cfg = fw.load_config(required=not args.elf)
    gcc = fw.discover(cfg, 'gcc')
    elf = args.elf
    if elf is None:
        elf = fw.build_dir(cfg, fw.selected(cfg, args.robot), {'gcc': gcc}) / 'NYUSH_Infantry.elf'
    with fw.operation_lock(), tempfile.TemporaryDirectory(prefix='rm-can-') as temp:
        directory = Path(temp)
        symbols, expected = monitor.local_image(elf.resolve(), gcc, directory, 'g_can_probe', (SIZE,),
                                                optional=OPTIONAL if args.with_imu else None)
        if args.prepare_only:
            print(json.dumps(dict(elf=str(elf.resolve()), symbols=symbols, hardware_commands_executed=0)))
            return
        executable = fw.discover(cfg, 'openocd')
        settings = {'serial': args.serial} if args.serial else fw.flash_settings(cfg)
        serial = fw.choose_probe(fw.enumerate_probes(), settings)
        log_dir = fw.ROOT / 'build/monitor'
        log_dir.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(dir=log_dir, prefix='can-', suffix='.openocd.log', delete=False) as log:
            with monitor.readonly_session(executable, serial, expected, directory, log) as client:
                client.call(f'adapter speed {args.swd_khz}')
                collect(client, symbols, args, directory / 'snapshot.bin')


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        sys.exit(130)
    except (fw.Failure, OSError, ValueError, subprocess.SubprocessError) as exc:
        sys.exit(f'[ERROR] {exc}')
