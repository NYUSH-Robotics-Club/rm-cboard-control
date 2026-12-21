"""Offline fixtures match can_calibrate JSONL and gimbal_monitor's flattened CSV."""
import io
import json
import math
from contextlib import redirect_stdout
from pathlib import Path
import tempfile
import unittest

from tools import sentry_tune_analyze as tune


class TuneTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)

    def log(self, name, rows):
        path = self.root / name
        path.write_text(''.join(json.dumps(row) + '\n' for row in rows), encoding='utf-8')
        return path

    def run_cli(self, *args):
        with redirect_stdout(io.StringIO()) as out:
            tune.main(list(map(str, args)))
        return out.getvalue()

    def test_wrapped_sweep_and_bus_filter(self):
        rows = [dict(dji=[dict(channel=1, std_id=0x206, angle_raw=4500),
                          dict(channel=2, std_id=0x205, angle_raw=3100),
                          dict(channel=2, std_id=0x206, angle_raw=q, stale=q == 4096)])
                for q in (7900, 8191, 4096, 0, 292)]
        path = self.log('sweep', rows)
        r = json.loads(self.run_cli('limits', '--input', path, '--bus', 2, '--id', '0x206'))
        self.assertEqual(r['samples'], 4)
        self.assertEqual((r['raw_start_ticks'], r['raw_end_ticks']), (7900, 292))
        self.assertEqual((r['raw_min_ticks'], r['raw_max_ticks']), (0, 8191))
        self.assertEqual((r['unwrapped_min_ticks'], r['unwrapped_max_ticks']), (7900, 8484))
        self.assertEqual(r['net_delta_ticks'], 584)
        self.assertEqual(r['span_ticks'], 584)
        self.assertAlmostEqual(r['span_deg'], 584 * 360 / 8192)
        self.assertAlmostEqual(r['half_range_deg'], 292 * 360 / 8192 - 5)
        lo, center, hi = r['soft_limits_raw_ticks']
        self.assertEqual(center, 0)
        self.assertAlmostEqual(lo, 7900 + 5 * 8192 / 360)
        self.assertAlmostEqual(hi, 292 - 5 * 8192 / 360)
        reverse = tune.limits(self.log('reverse', reversed(rows)), 2, 0x206, 5)
        self.assertEqual(reverse['net_delta_ticks'], -584)
        self.assertEqual(reverse['unwrapped_min_ticks'], -292)

    def test_stationary_zero_and_missing_data(self):
        path = self.log('zero', [dict(dji=[dict(channel=2, std_id=0x206, angle_raw=q)])
                                 for q in (8191, 0)])
        r = tune.limits(path, 2, 0x206, 5)
        self.assertAlmostEqual(r['circular_mean_ticks'], 8191.5)
        self.assertIsNone(r['soft_limits_raw_ticks'])
        self.assertIsNone(r['half_range_deg'])
        with self.assertRaises(ValueError):
            tune.limits(path, 1, 0x206, 5)
        with self.assertRaises(ValueError):
            tune.limits(path, 2, 0x206, -1)

    def test_swerve_curves_and_bias_cancellation(self):
        def frame(rate, error):
            return dict(imu=dict(valid=True, gyro_z_deg_s=rate),
                        sentry=dict(running=True, steer_error_deg=[error, -2]),
                        dji=[dict(channel=1, std_id=0x201, speed_rpm=-300, current_raw=-500),
                             dict(channel=1, std_id=0x202, speed_rpm=250, current_raw=400),
                             dict(channel=1, std_id=0x205, speed_rpm=3, current_raw=10),
                             dict(channel=1, std_id=0x206, speed_rpm=-4, current_raw=-20),
                             dict(channel=1, std_id=0x201, speed_rpm=900, current_raw=900, stale=True),
                             dict(channel=2, std_id=0x202, speed_rpm=950, current_raw=950)])
        fwd = self.log('fwd', [frame(2, 3), frame(4, -4),
                               dict(imu=dict(valid=False, gyro_z_deg_s=99))])
        rev = self.log('rev', [frame(1, 0)])
        r = json.loads(self.run_cli('swerve', '--input', fwd, '--reverse', rev, '--speed-mps', .25))
        f = r['forward']
        self.assertAlmostEqual(f['A']['steer_error_rms_deg'], math.sqrt(12.5))
        self.assertEqual(f['A']['steer_error_max_abs_deg'], 4)
        self.assertEqual(f['B']['steer_error_rms_deg'], 2)
        self.assertEqual(f['A']['drive_max_abs_current_raw'], 500)
        self.assertEqual(f['B']['drive_max_abs_rpm'], 250)
        self.assertEqual(f['A']['steer_max_abs_rpm'], 3)
        self.assertEqual(f['B']['steer_max_abs_current_raw'], 20)
        self.assertEqual((f['gyro_z_mean_deg_s'], f['gyro_z_std_deg_s']), (3, 1))
        angle = -math.asin(.260215 * math.radians(1) / .25)
        trim_neg = -1 * .7 * angle * 8192 / math.tau
        self.assertAlmostEqual(r['toe']['omega_odd_rad_s'], math.radians(1))
        self.assertAlmostEqual(r['toe']['toe_rad'], angle)
        self.assertAlmostEqual(r['toe']['delta_Z_A_ticks'], -trim_neg)
        self.assertAlmostEqual(r['toe']['delta_Z_B_ticks'], trim_neg)
        self.assertAlmostEqual(tune.toe(3, 1, .25, .260215, 1)['delta_Z_A_ticks'], trim_neg)
        self.assertNotIn('toe', json.loads(self.run_cli('swerve', '--input', fwd)))

    def test_toe_forward_model_reduces_yaw_rate_for_both_signs(self):
        radius, speed, bias_deg_s = 0.260215, 0.25, 0.4
        for sign in (-1, 1):
            # Rear A (-R, 0) points CW (-0.01 rad), front B (+R, 0) points CCW (+0.01 rad).
            # Forward +u produces CCW rotation omega_+ = u*(sin(dB) - sin(dA)) / (2*R) > 0.
            delta_a, delta_b = -0.01, 0.01
            omega_fwd = math.degrees(speed * (math.sin(delta_b) - math.sin(delta_a)) / (2 * radius)) + bias_deg_s
            omega_rev = math.degrees(-speed * (math.sin(delta_b) - math.sin(delta_a)) / (2 * radius)) + bias_deg_s
            res = tune.toe(omega_fwd, omega_rev, speed, radius, sign)
            self.assertAlmostEqual(res['toe_rad'], (delta_a - delta_b) / 2, places=4)
            # Increasing configured zero Z by dZ moves physical angle at zero by -sign * dZ / K.
            new_a = delta_a + sign * res['delta_Z_A_ticks'] / tune.TICKS_PER_RAD
            new_b = delta_b + sign * res['delta_Z_B_ticks'] / tune.TICKS_PER_RAD
            omega_after = speed * (math.sin(new_b) - math.sin(new_a)) / (2 * radius)
            omega_before = speed * (math.sin(delta_b) - math.sin(delta_a)) / (2 * radius)
            self.assertAlmostEqual(abs(omega_after), 0.3 * abs(omega_before), places=4)

    def test_trim_cap_and_missing_gyro(self):
        r = tune.toe(-100, 100, .1, .26, 1)
        self.assertEqual(r['toe_deg'], 90)
        self.assertAlmostEqual(r['delta_Z_A_ticks'], -8192/360)
        self.assertAlmostEqual(r['delta_Z_B_ticks'], 8192/360)
        with self.assertRaises(ValueError):
            tune.toe(1, 2, 0, .26, 1)
        with self.assertRaises(ValueError):
            tune.toe(None, 2, .25, .26, 1)

    def test_exact_fit_and_c_initializer(self):
        text = self.run_cli('pitch-load', '--points', '3000:-150', '3100:50', '3200:250')
        r, code = text.split('\n\n')
        self.assertEqual(json.loads(r), dict(samples=3, load_gain=.5, load_reference_ticks=3100,
                         load_bias=50, load_slope_per_tick=2, load_min_ticks=3000,
                         load_max_ticks=3200, load_output_max=300, max_abs_residual=0))
        self.assertIn('.load_gain = 0.5f,', code)
        self.assertIn('.load_bias = 50.0f,', code)
        with self.assertRaises(ValueError):
            tune.pitch_load([(100, 3), (100, 5)])

    def test_csv_active_voltage_only_and_residual(self):
        path = self.root / 'pitch.csv'
        path.write_text('pitch_flags,pitch_command_unit,pitch_command_status,'
                        'pitch_speed_actual_rpm,pitch_position_actual_ticks,pitch_command_raw\n'
                        '31,2,0,0,3000,1\n31,2,0,-0.5,3100,7\n31,2,0,0,3200,7\n'
                        '7,2,0,0,3300,999\n31,2,0,-1,3300,999\n31,1,0,0,3300,999\n'
                        '31,2,1,0,3300,999\n', encoding='utf-8')
        r = json.loads(self.run_cli('pitch-load', '--csv', path).split('\n\n')[0])
        self.assertEqual(r['samples'], 3)
        self.assertEqual(r['load_bias'], 5)
        self.assertAlmostEqual(r['load_slope_per_tick'], .03)
        self.assertAlmostEqual(r['max_abs_residual'], 2)


if __name__ == '__main__':
    unittest.main()
