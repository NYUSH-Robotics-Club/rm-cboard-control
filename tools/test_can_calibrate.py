"""Offline CAN probe fixtures use the C ABI offsets, independent of the decoder."""
import contextlib
import io
import json
from pathlib import Path
import struct
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parent))
import can_calibrate as can


def packet(angle=8100, rpm=0):
    data = bytearray(532)
    struct.pack_into('<IIHHII', data, 0, 2, 0x43414E50, 1, 532, 20, 30)
    struct.pack_into('<IIHhhBB', data, 20, 0xfffffffe, 17, angle, rpm, -321, 41, 1)
    struct.pack_into('<IIHhhBB', data, 356, 1, 29, 6530, 0, 88, 34, 1)
    struct.pack_into('<IIHBB8s', data, 372, 2, 3, 0x321, 0, 3, b'\x01\xab\xff')
    return data


class CanCalibrateTests(unittest.TestCase):
    def test_layout_and_read_addresses(self):
        client = Mock()
        client.words.side_effect = [struct.unpack('<133I', packet(rpm=-123)), [2], [4]]
        sample = can.read_snapshot(client, {'g_can_probe': (0x20001000, 532), 'uwTick': (0x20000010, 4)})
        self.assertEqual([c.args for c in client.words.call_args_list], [(0x20001000, 133), (0x20001000, 1), (0x20000010, 1)])
        self.assertEqual(sample['total_rx_frames'], [20, 30])
        a, b = sample['dji']
        self.assertEqual(a, dict(stale=False, channel=1, std_id=0x201, hint='M3508/M2006 #1', age_ms=6,
                                 rx_count=17, angle_raw=8100, speed_rpm=-123, current_raw=-321, temp_c=41))
        self.assertEqual((b['channel'], b['std_id'], b['angle_raw'], b['hint']), (2, 0x20b, 6530, 'GM6020 #7'))
        self.assertEqual(sample['other'], [dict(stale=False, channel=1, std_id=0x321, age_ms=2,
                                                rx_count=3, dlc=3, data='01abff')])
        self.assertIn('GM6020 #1', can.dji_hint(0x205))
        self.assertIn('M3508/M2006 #5', can.dji_hint(0x205))

    def test_sequence_retries_and_optional_monitors(self):
        client = Mock()
        words = struct.unpack('<133I', packet())
        imu = struct.pack('<IIHHI4fBB2x', 4, 0x494D554D, 1, 36, 98, 1, -2, 3, 4, 1, 1)
        sentry = struct.pack('<IIHHI2H2f2h2h4B', 6, 0x53454E4D, 1, 40, 99,
                             1084, 6530, 10, -50, 100, -200, 0, 0, 2, 1, 1, 1)
        client.words.side_effect = [(1, *words[1:]), words, [4], words, [2],
                                    struct.unpack('<9I', imu), [4], struct.unpack('<10I', sentry), [6], [100]]
        sample = can.read_snapshot(client, {'g_can_probe': (0, 532), 'uwTick': (600, 4),
                                            'g_imu_monitor': (700, 36), 'g_sentry_monitor': (800, 40)})
        self.assertEqual(sample['imu']['gyro_z_deg_s'], 4)
        self.assertEqual(sample['imu']['age_ms'], 2)
        self.assertEqual(sample['sentry']['steer_error_deg'], [10, -50])
        self.assertEqual(sample['sentry']['steer_voltage'], [100, -200])
        self.assertTrue(sample['sentry']['drive_gated'])
        self.assertEqual(sample['sentry']['align_state'], 2)
        client.words.side_effect = [[1]] * 10
        with self.assertRaises(can.fw.Failure):
            can.read_coherent(client, (0, 532))

    def test_binary_dump_retries_and_rejects_missing_file(self):
        client = Mock()
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'snapshot.bin'
            client.call.side_effect = lambda command: path.write_bytes(packet())
            client.words.side_effect = [[4]] * 9 + [[2]]
            self.assertEqual(can.read_coherent(client, (0x20001000, 532), path), packet())
            client.call.assert_called_with(f'dump_image {can.fw.tcl_word(path.as_posix())} 0x20001000 532')
            self.assertEqual(client.call.call_count, 10)
            client.words.assert_called_with(0x20001000, 1)
            client.call.side_effect = None
            with self.assertRaises(can.fw.Failure):
                can.read_coherent(client, (0x20001000, 532), path)

    def test_swd_speed_limits(self):
        for speed in (999, 4001):
            with self.subTest(speed=speed), contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                can.main(['--swd-khz', str(speed), '--prepare-only'])

    def test_stale_and_alias_threshold(self):
        history = {}
        sample = can.decode_snapshot(packet(100, -149), 498)
        can.track(sample, history, 25, 10)
        self.assertFalse(sample['dji'][0]['aliasing_warning'])
        sample = can.decode_snapshot(packet(500, 800), 499)
        can.track(sample, history, 25, 10)
        self.assertTrue(sample['dji'][0]['stale'])
        self.assertFalse(sample['dji'][0]['moved'])
        sample = can.decode_snapshot(packet(900, -150), 5)
        can.track(sample, history, 25, 10)
        self.assertEqual(sample['dji'][0]['delta_ticks'], 0)
        self.assertTrue(sample['dji'][0]['aliasing_warning'])

    def test_incompatible_layout(self):
        for offset in (0, 4, 8, 10):
            data = packet()
            data[offset] ^= 1
            with self.assertRaises(can.fw.Failure):
                can.decode_snapshot(data, 4)
        with self.assertRaises(can.fw.Failure):
            can.decode_snapshot(packet()[:-1], 4)

    def test_wrap_and_multiple_turns(self):
        for angles, delta in [([8100, 50], 142), ([50, 8100], -142),
                              ([8100, 50, 3050, 6050, 50], 8334)]:
            history = {}
            for angle in angles:
                sample = can.decode_snapshot(packet(angle), 4)
                can.track(sample, history, 25)
            moving, still = sample['dji']
            self.assertEqual(moving['delta_ticks'], delta)
            self.assertTrue(moving['moved'])
            self.assertFalse(still['moved'])

    def test_sweep_and_movement_sort(self):
        history = {}
        for angle, rpm in [(3412, 0), (2775, -9), (3981, 3), (3412, 0)]:
            sample = can.decode_snapshot(packet(angle, rpm), 4)
            can.track(sample, history, 25)
        row = sample['dji'][0]
        self.assertEqual([row[key] for key in ('start_angle', 'min_angle', 'max_angle',
                                               'end_angle', 'delta_ticks', 'peak_abs_rpm')],
                         [3412, 2775, 3981, 3412, 0, 9])
        self.assertTrue(row['moved'])
        history = {}
        for step in (0, 24, 25):
            sample = can.decode_snapshot(packet(), 4)
            sample['dji'][1]['angle_raw'] -= step
            can.track(sample, history, 25)
            self.assertEqual(sample['dji'][0]['moved'], step >= 25)
        self.assertEqual(sample['dji'][0]['channel'], 2)
        for speed in (4, -5):
            sample = can.decode_snapshot(packet(rpm=speed), 4)
            can.track(sample, {}, 25)
            self.assertEqual(sample['dji'][0]['moved'], abs(speed) >= 5)

    def test_interrupted_sweep_returns_json(self):
        args = Mock(mode='sweep', json=True, duration=0, hz=10, move_threshold_ticks=25)
        samples = [can.decode_snapshot(packet(a), 4) for a in (8100, 50)]
        with patch.object(can, 'read_snapshot', side_effect=[*samples, KeyboardInterrupt]), \
                patch.object(can.time, 'sleep'), contextlib.redirect_stdout(io.StringIO()) as out:
            can.collect(None, {}, args)
        self.assertEqual(json.loads(out.getvalue())['dji'][0]['delta_ticks'], 142)

    def test_prepare_sentry_elf_offline(self):
        with patch.object(can.fw, 'enumerate_probes', side_effect=AssertionError('hardware access')), \
                contextlib.redirect_stdout(io.StringIO()) as out:
            can.main(['--robot', 'sentry_swerve', '--prepare-only', '--with-imu'])
        info = json.loads(out.getvalue())
        self.assertEqual(info['hardware_commands_executed'], 0)
        for key, size in [('g_can_probe', 532), ('uwTick', 4), ('g_imu_monitor', 36), ('g_sentry_monitor', 40)]:
            address, length = info['symbols'][key]
            self.assertEqual((length, address % 4), (size, 0))
            self.assertTrue(0x20000000 <= address < address + length <= 0x20020000)


if __name__ == '__main__':
    unittest.main()
