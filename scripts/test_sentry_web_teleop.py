"""Host-only checks for the sentry web controller and the real SX/ST codec."""

import contextlib
from http.client import HTTPConnection
import io
import json
import math
from pathlib import Path
import socket
import subprocess
import sys
import threading
import time
import unittest
from unittest.mock import Mock, patch
import warnings

SCRIPTS_DIR = str(Path(__file__).resolve().parent)
if SCRIPTS_DIR not in sys.path:
    sys.path.insert(0, SCRIPTS_DIR)

import sentry_web_teleop as web
from sentry_bridge import ST_SIZE, build_st_frame, parse_sx_frame


def wait_until(predicate, timeout=1.0):
    deadline = time.monotonic() + timeout
    while not predicate():
        if time.monotonic() >= deadline:
            raise AssertionError("timed out waiting for controller thread")
        time.sleep(0.002)


class OptionsTests(unittest.TestCase):
    def test_defaults_and_boundaries(self):
        args = web.parse_args([])
        self.assertEqual((args.bind, args.web_port, args.baud), ("127.0.0.1", 8765, 115200))
        self.assertEqual((args.rate, args.max_speed, args.heartbeat_timeout), (25, .60, .30))
        self.assertFalse(args.dry_run)
        for rate, timeout, port in ((5, .05, 0), (50, 5, 65535)):
            web.parse_args(["--rate", str(rate), "--heartbeat-timeout", str(timeout),
                            "--web-port", str(port), "--max-speed", "1"])
        with patch.object(web, "resolve_serial_port", return_value=("dummy", True)) as resolve:
            self.assertEqual(web.find_default_port(), "dummy")
            resolve.assert_called_once_with(None)

    def test_invalid_cli(self):
        limits = {"rate": ["4.99", "50.1"], "heartbeat-timeout": [".049", "5.01"],
                  "max-speed": ["0", "-1", "1.01"], "web-port": ["-1", "65536", "1.1"],
                  "baud": ["0", "-1", "1.2", str(2**32)]}
        for option, values in limits.items():
            for value in values + ["inf", "-inf", "nan", "1e9999", "bad"]:
                with self.subTest(option=option, value=value), contextlib.redirect_stderr(io.StringIO()):
                    with self.assertRaises(SystemExit) as error:
                        web.parse_args([f"--{option}={value}"])
                    self.assertEqual(error.exception.code, 2)

    def test_import_without_site_packages(self):
        script = """
import sys
import sentry_web_teleop as web
assert web.serial is None
assert not any(k == 'serial' or k.startswith('serial.') for k in sys.modules)
assert web.find_default_port('explicit') == 'explicit'
try:
    web.find_default_port()
except RuntimeError as error:
    assert 'pyserial is required' in str(error)
else:
    raise AssertionError('missing pyserial')
"""
        subprocess.run([sys.executable, "-S", "-c", script], cwd=web.SCRIPTS, check=True)


class FrameChecks(unittest.TestCase):
    def assert_frame(self, frame, velocity=(0, 0, 0), flags=0x40):
        self.assertEqual(len(frame), 33)
        decoded = parse_sx_frame(frame)
        for actual, expected in zip(decoded[:3], velocity):
            self.assertAlmostEqual(actual, expected, places=6)
        self.assertEqual(decoded[3:7], (0, 0, flags, 0))
        self.assertTrue(math.isnan(decoded[7]))

    def assert_burst(self, frames):
        self.assertEqual(len(frames), 3)
        for frame in frames:
            self.assert_frame(frame, flags=0)


class ControllerTests(FrameChecks):
    def setUp(self):
        self.now = 0.0
        self.ser = web.MockSerial()
        self.control = web.TeleopController(self.ser, clock=lambda: self.now)
        self.addCleanup(self.control.close)
        self.seq = 0

    def send(self, action="drive", **fields):
        self.seq += 1
        data = dict(client="first", sequence=self.seq, action=action)
        data.update(fields)
        return self.control.command(data, pulse=action == "pulse")

    def pulse(self, duration=.5, **fields):
        return self.send("pulse", duration_s=duration, vx=3, vy=-4, wz=9, label="test", **fields)

    def test_only_explicit_arm_and_neutral_start(self):
        for requested in (True, False):
            state = self.send(armed=requested, keys=["w"])
            self.assertFalse(state["armed"])
            self.assertEqual(state["tx_flags"], 0)
        state = self.send("arm", keys=["w"], vx=1)
        self.assertTrue(state["armed"])
        self.assert_frame(self.ser.tx_log[-1])
        self.send(keys=["w"])
        self.assert_frame(self.ser.tx_log[-1], (.2, 0, 0))
        before = len(self.ser.tx_log)
        self.assertFalse(self.send(armed=False)["armed"])
        self.assert_burst(self.ser.tx_log[before:])
        self.assertFalse(self.send(armed=True, vx=.3)["armed"])

    def test_key_mapping_and_limits(self):
        self.send("arm")
        for keys, expected in [("w", (.6, 0, 0)), ("s", (-.6, 0, 0)), ("a", (0, .6, 0)),
                               ("d", (0, -.6, 0)), ("q", (0, 0, .6)), ("e", (0, 0, -.6)),
                               ("wsadqe", (0, 0, 0)), ("WAQ", (.6/math.sqrt(2), .6/math.sqrt(2), .6))]:
            with self.subTest(keys=keys):
                state = self.send(keys=list(keys), speed=4)
                self.assertLessEqual(math.hypot(state["tx_vx"], state["tx_vy"]), .6)
                self.assert_frame(self.ser.tx_log[-1], expected)
        self.send(keys=["w", "e"], speed=-1)
        self.assert_frame(self.ser.tx_log[-1])
        self.send(vx=3, vy=4, wz=-4)
        self.assert_frame(self.ser.tx_log[-1], (.36, .48, -.6))
        self.send(vx=1.7e308, vy=1.7e308, wz=.2)
        self.assert_frame(self.ser.tx_log[-1], (.6/math.sqrt(2), .6/math.sqrt(2), .2))
        self.assertEqual(web.clamp_velocity(0, -9, 7, 3), (0, -1, 1))

    def test_binary32_rounding_stays_inside_speed_cap(self):
        for limit in (.2, .6, 1.0):
            for vx, vy in [(3, 4), (0, -1), (1, 1), (1, .5)]:
                velocity = web.clamp_velocity(vx, vy, -1, limit)
                x, y, z = parse_sx_frame(web.build_sx_frame(*velocity))[:3]
                self.assertLessEqual(x*x + y*y, limit*limit)
                self.assertLessEqual(abs(z), limit)
                self.assertAlmostEqual(math.hypot(x, y), limit, places=6)

    def test_stale_stop_always_wins_and_preserves_sequence(self):
        for action in ("stop", "disarm", "estop"):
            self.send("arm")
            self.pulse()
            previous = self.seq
            before = len(self.ser.tx_log)
            state = self.send(action, sequence=0)
            self.assertEqual(state["sequence"], previous)
            self.assertFalse(state["armed"])
            self.assertEqual(state["pulse_remaining_s"], 0)
            self.assert_burst(self.ser.tx_log[before:])
            with self.assertRaises(web.Conflict):
                self.send("arm", sequence=previous)
        self.send("arm")
        self.send(keys=["w"])
        state = self.send("stop", client="other", sequence=0)
        self.assertEqual((state["client"], state["sequence"]), ("other", 0))
        self.assert_burst(self.ser.tx_log[-3:])

    def test_watchdog_precedes_late_heartbeat(self):
        self.send("arm")
        self.pulse()
        self.now = .30
        self.assertTrue(self.control.state()["armed"])
        before = len(self.ser.tx_log)
        self.now = .301
        state = self.send(armed=True, keys=["w"])
        self.assertTrue(state["watchdog_tripped"])
        self.assertFalse(state["armed"])
        self.assertEqual(state["pulse_remaining_s"], 0)
        self.assert_burst(self.ser.tx_log[before:])
        self.assertFalse(self.send(armed=True)["armed"])
        self.assertFalse(self.send("arm")["watchdog_tripped"])
        self.assert_frame(self.ser.tx_log[-1])

    def test_pulse_keepalive_and_deadline(self):
        self.send("arm")
        state = self.pulse()
        self.assertAlmostEqual(state["pulse_remaining_s"], .5)
        self.assert_frame(self.ser.tx_log[-1], (.36, -.48, .6))
        for self.now in (.2, .4, .499):
            state = self.send(keys=[])
            self.assertEqual(state["active_cmd"], "test")
            self.assertAlmostEqual(state["pulse_remaining_s"], .5 - self.now)
            self.assert_frame(self.ser.tx_log[-1], (.36, -.48, .6))
        self.now = .5
        state = self.control.state()
        self.assertTrue(state["armed"])
        self.assertEqual(state["pulse_remaining_s"], 0)
        self.assert_frame(self.ser.tx_log[-1])

    def test_manual_override_cancels_pulse(self):
        self.send("arm")
        for input_data, expected in [({"keys": ["s"]}, (-.2, 0, 0)),
                                     ({"keys": ["w", "s"]}, (0, 0, 0)),
                                     ({"wz": -.1}, (0, 0, -.1)),
                                     ({"cancel_pulse": True}, (0, 0, 0))]:
            self.pulse()
            state = self.send(**input_data)
            self.assertEqual(state["pulse_remaining_s"], 0)
            self.assertTrue(state["armed"])
            self.assert_frame(self.ser.tx_log[-1], expected)

    def test_background_watchdog_and_pulse_wake_before_next_tick(self):
        # Freeze the clock between explicit advances. At 5 Hz the first regular
        # tick would be at .2 s, after both deadlines below.
        controller = self.control
        controller.rate_hz = 5
        controller.heartbeat_timeout_s = .1
        controller.start()
        self.assert_burst(self.ser.tx_log)
        controller.command(dict(action="arm", client="x", sequence=1))
        controller.command(dict(vx=.1, vy=0, wz=0, duration_s=.05, client="x", sequence=2), pulse=True)
        before = len(self.ser.tx_log)
        self.now = .05
        wait_until(lambda: len(self.ser.tx_log) > before)
        self.assert_frame(self.ser.tx_log[-1])
        self.now = .101
        wait_until(lambda: len(self.ser.tx_log) == before + 4)
        self.assert_burst(self.ser.tx_log[-3:])
        self.assertTrue(controller.state()["watchdog_tripped"])

    def test_estop_serializes_with_inflight_drive_and_blocks_late_motion(self):
        self.send("arm")
        writing = threading.Event()
        release = threading.Event()
        write = self.ser.write

        def blocked_write(frame):
            if parse_sx_frame(frame)[0]:
                writing.set()
                release.wait(1)
            return write(frame)

        with patch.object(self.ser, "write", blocked_write):
            drive = threading.Thread(target=self.send, kwargs={"vx": .3})
            drive.start()
            self.assertTrue(writing.wait(1))
            stop = threading.Thread(target=self.send, args=("estop",))
            stop.start()
            release.set()
            drive.join(1)
            stop.join(1)
        self.assertFalse(drive.is_alive() or stop.is_alive())
        self.assertFalse(self.send(vx=.3, armed=True)["armed"])
        self.assert_frame(self.ser.tx_log[-4], (.3, 0, 0))
        self.assert_burst(self.ser.tx_log[-3:])

    def test_write_error_disarms_and_attempts_all_stops(self):
        self.send("arm")
        self.pulse()
        before = len(self.ser.tx_log)
        with patch.object(self.ser, "write", side_effect=[OSError("link down"), 0, 0, 0]) as writer:
            state = self.send(wz=-1)
            self.assertEqual(writer.call_count, 4)
            self.assert_burst([call.args[0] for call in writer.call_args_list[1:]])
        self.assertFalse(state["armed"])
        self.assertFalse(state["serial_ok"])
        self.assertEqual(state["serial_error"], "link down")
        self.assertEqual(state["pulse_remaining_s"], 0)
        with self.assertRaises(web.Conflict):
            self.send("arm")
        self.send("stop")
        self.assert_burst(self.ser.tx_log[before:])

    def test_reader_error_during_motion(self):
        fail = threading.Event()

        def read(size):
            if fail.wait(.01):
                raise OSError("read failed")
            return b""

        with patch.object(self.ser, "read", read):
            self.control.start()
            self.send("arm")
            self.pulse()
            before = len(self.ser.tx_log)
            fail.set()
            wait_until(lambda: not self.control.state()["serial_ok"])
            state = self.control.state()
            self.assertEqual(state["serial_error"], "read failed")
            self.assertFalse(state["armed"])
            self.assertEqual(state["pulse_remaining_s"], 0)
            self.assert_burst(self.ser.tx_log[before:])

    def test_gimbal_keys_and_stop_scan_and_pitch_rate(self):
        self.send("arm")
        state = self.send(gimbal_keys=["left", "up"], gimbal_yaw_speed=40.0, gimbal_pitch_speed=0.25)
        self.assertEqual(state["active_cmd"], "gimbal")
        self.assertAlmostEqual(state["tx_yaw_deg_s"], 40.0)
        self.assertAlmostEqual(state["tx_pitch_rate"], -0.25)
        vx, vy, wz, yd, pd, flags, scan, _sp = parse_sx_frame(self.ser.tx_log[-1])
        self.assertEqual((vx, vy, wz, yd), (0.0, 0.0, 0.0, 0.0))
        self.assertAlmostEqual(pd, -0.25)
        self.assertEqual(flags, web.SX_FLAG_AUTONOMY | web.SX_FLAG_SCAN_VALID | web.SX_FLAG_SCAN_ENABLED)
        self.assertAlmostEqual(scan, 40.0)
        # Releasing gimbal keys sends one STOP_SCAN frame and zeros pitch rate.
        state = self.send(gimbal_keys=[])
        self.assertEqual(state["active_cmd"], "idle")
        _vx, _vy, _wz, _yd, pd2, flags2, scan2, _sp2 = parse_sx_frame(self.ser.tx_log[-1])
        self.assertEqual(pd2, 0.0)
        self.assertEqual(flags2, web.SX_FLAG_AUTONOMY | web.SX_FLAG_SCAN_VALID | web.SX_FLAG_STOP_SCAN)
        self.assertEqual(scan2, 0.0)
        self.send("estop")
        self.assert_burst(self.ser.tx_log[-3:])


class MemoryServer(web.TeleopServer):
    """Run the same HTTP handlers on in-memory streams when bind is sandboxed."""

    address_family = socket.AF_UNIX

    def server_bind(self):
        pass

    def server_activate(self):
        pass


class ResourceTests(FrameChecks):
    def test_port_lock_covers_open_through_shutdown_and_open_failure(self):
        args = web.parse_args(["--port", "mock-device"])
        ser = web.MockSerial()
        serial = Mock()
        serial.Serial.return_value = ser
        with patch.object(web, "serial", serial), \
                patch.object(web, "acquire_port_lock", return_value=("handle", "path")) as acquire, \
                patch.object(web, "release_port_lock") as release:
            with MemoryServer(args) as server:
                acquire.assert_called_once_with("mock-device")
                release.assert_not_called()
                server.controller.command(dict(client="a", action="arm", sequence=1))
            self.assertTrue(ser.closed)
            self.assert_burst(ser.tx_log[-3:])
            release.assert_called_once_with("handle", "path")
            release.reset_mock()
            serial.Serial.side_effect = OSError("open failed")
            with self.assertRaisesRegex(OSError, "open failed"):
                MemoryServer(args)
            release.assert_called_once_with("handle", "path")


class MemoryConnection:
    """Pass HTTPConnection's wire bytes to the real request handler."""

    def __init__(self, server):
        self.server = server
        self.request = io.BytesIO()
        self.response = io.BytesIO()

    def sendall(self, data):
        self.request.write(data)

    def makefile(self, mode):
        self.request.seek(0)
        peer = Mock()
        peer.makefile.return_value = self.request
        peer.sendall = self.response.write
        self.server.finish_request(peer, ("localhost", 0))
        self.response.seek(0)
        return self.response

    def close(self):
        self.request.close()


class HttpTests(FrameChecks):
    def setUp(self):
        args = web.parse_args(["--dry-run", "--web-port", "0", "--heartbeat-timeout", "2"])
        with patch.object(web, "acquire_port_lock", side_effect=AssertionError("hardware lock")):
            try:
                self.server = web.TeleopServer(args)
            except PermissionError:
                warnings.warn("loopback unavailable, testing HTTP over in-memory streams")
                self.server = MemoryServer(args)
        self.addCleanup(self.server.server_close)
        if not isinstance(self.server, MemoryServer):
            self.assertGreater(self.server.server_port, 0)
            thread = threading.Thread(target=self.server.serve_forever, args=(.01,))
            thread.start()
            self.addCleanup(self.server.shutdown)
        self.ser = self.server.controller.ser
        self.assertIsInstance(self.ser, web.MockSerial)
        self.token = "?token=" + self.server.token
        self.arm = dict(action="arm", sequence=1, client="a")
        self.pulse = dict(sequence=2, client="a", duration_s=.5, vx=3, vy=-4, wz=-5)

    def http(self, path, data=None, status=200, query=None):
        if isinstance(self.server, MemoryServer):
            conn = HTTPConnection("localhost", timeout=2)
            conn.sock = MemoryConnection(self.server)
        else:
            conn = HTTPConnection(*self.server.server_address, timeout=2)
        with contextlib.closing(conn):
            target = path + (self.token if query is None else query)
            body = data if isinstance(data, bytes) else json.dumps(data).encode()
            if data is None:
                conn.request("GET", target)
            else:
                conn.request("POST", target, body, {"Content-Type": "application/json"})
            response = conn.getresponse()
            raw = response.read()
            self.assertEqual(response.status, status, raw[:200])
            self.assertEqual(response.getheader("Cache-Control"), "no-store")
            return raw.decode() if path == "/" and status == 200 else json.loads(raw)

    def test_token(self):
        for path, body in [("/", None), ("/state", None), ("/command", self.arm), ("/pulse", self.pulse)]:
            for query in ("", "?token=no", "?token=%FF", self.token + "&token=bad"):
                with self.subTest(path=path, query=query):
                    self.http(path, body, 403, query)
        self.http("/", query="?x=1&token=" + self.server.token)
        self.assertFalse(self.http("/state")["armed"])
        self.http("/command", self.arm)
        self.http("/pulse", self.pulse)
        self.http("/", status=403, query="")
        self.assertTrue(self.http("/state")["armed"])
        self.http("/")
        self.assertFalse(self.http("/state")["armed"])

    def test_invalid_request(self):
        for data in [b"", b"{", b"1"*4097, [], 7, b'{"speed":1e999}', {},
                     *[dict(self.arm, **bad) for bad in (
                         {"client": False}, {"client": " "}, {"sequence": True}, {"sequence": -1},
                         {"sequence": 1.5}, {"action": "enable"}, {"speed": True}, {"vx": "0"},
                         {"vy": math.nan}, {"wz": math.inf}, {"keys": "w"}, {"keys": ["r"]},
                         {"keys": [5]}, {"armed": 1}, {"cancel_pulse": 0})]]:
            with self.subTest(data=str(data)[:120]):
                self.http("/command", data, 400)
        self.assertFalse(self.http("/state")["armed"])

    def test_pulse_validation_and_conflicts(self):
        self.http("/pulse", self.pulse, 409)
        self.http("/command", self.arm)
        for value in (.049, 2.01, math.nan, math.inf, -math.inf, True, "1", None):
            self.http("/pulse", dict(self.pulse, duration_s=value), 400)
        for bad in ({"vx": True}, {"vy": math.inf}, {"client": 3}, {"label": []}, {"sequence": False}):
            self.http("/pulse", dict(self.pulse, **bad), 400)
        state = self.http("/pulse", dict(self.pulse, duration_s=2))
        self.assertAlmostEqual(state["tx_vx"], .36, places=6)
        self.assertAlmostEqual(state["tx_vy"], -.48, places=6)
        self.assertAlmostEqual(state["tx_wz"], -.60, places=6)
        self.http("/pulse", self.pulse, 409)
        self.http("/command", self.arm, 409)
        self.http("/command", dict(self.arm, action="stop", sequence=0))
        self.assert_burst(self.ser.tx_log[-3:])
        self.http("/command", self.arm, 409)

    def test_split_noisy_telemetry(self):
        self.assertIsNone(self.http("/state")["st_age_ms"])
        values = (.25, -.5, .125, -.25, .5, -.125, 2, 3, 400, 5, 600, 70, 1, 1)
        frame = build_st_frame(*values)
        self.assertEqual(len(frame), ST_SIZE)
        self.ser.inject_rx(b"noise" + frame[:-1] + bytes([frame[-1] ^ 1]) + frame[:9])
        wait_until(lambda: not self.ser.in_waiting)
        self.assertEqual(self.http("/state")["st_frames"], 0)
        self.ser.inject_rx(frame[9:] + b"junk" + frame)
        wait_until(lambda: self.server.controller.state()["st_frames"] == 2)
        state = self.http("/state")
        self.assertGreaterEqual(state["st_age_ms"], 0)
        self.assertEqual(state["telemetry"], dict(zip(web.ST_FIELDS, values)))
        for k, v in zip(("cmd_vx", "cmd_vy", "cmd_wz", "real_vx", "real_vy", "real_wz"), values):
            self.assertEqual(state[k], v)
        self.assertEqual(self.http("/command", self.arm)["real_vy"], .5)
        self.assertEqual(self.http("/pulse", self.pulse)["cmd_vx"], .25)

    def test_end_to_end_dry_run(self):
        wait_until(lambda: len(self.ser.tx_log) >= 4)
        for frame in self.ser.tx_log:
            self.assert_frame(frame, flags=0)
        page = self.http("/")
        for marker in ("E-STOP (Space)", "sendBeacon", "visibilitychange", "randomUUID", "0.5s"):
            self.assertIn(marker, page)
        self.assertNotIn("__CAP__", page)
        initial = self.http("/state")
        self.assertTrue(initial["dry_run"])
        self.assertFalse(initial["armed"])
        self.assertTrue(self.http("/command", self.arm)["armed"])
        self.assert_frame(self.ser.tx_log[-1])
        drive = dict(self.arm, action="drive", keys=["w"], sequence=2)
        self.http("/command", drive)
        self.assert_frame(self.ser.tx_log[-1], (.2, 0, 0))
        diagonal = dict(drive, keys=["w", "a", "q"], speed=1, sequence=3)
        self.http("/command", diagonal)
        self.assert_frame(self.ser.tx_log[-1], (.6/math.sqrt(2), .6/math.sqrt(2), .6))
        self.http("/command", drive, 409)
        self.http("/command", dict(drive, client="b", sequence=0))
        self.assert_frame(self.ser.tx_log[-1], (.2, 0, 0))
        self.http("/pulse", dict(self.pulse, client="b"))
        self.assert_frame(self.ser.tx_log[-1], (.36, -.48, -.6))
        self.http("/command", dict(drive, action="estop", sequence=0, client="b"))
        self.assert_burst(self.ser.tx_log[-3:])
        self.assertFalse(self.http("/command", drive)["armed"])
        self.http("/command", dict(self.arm, sequence=3))
        self.http("/command", dict(drive, sequence=4))
        if not isinstance(self.server, MemoryServer):
            self.server.shutdown()
        self.server.server_close()
        self.assertTrue(self.ser.closed)
        self.assert_burst(self.ser.tx_log[-3:])
        self.assertTrue(all(not t.is_alive() for t in self.server.controller.threads))


if __name__ == "__main__":
    unittest.main()
