#!/usr/bin/env python3
"""Direct USB CDC teleoperation for sentry_swerve over a local HTTP server."""

from __future__ import annotations

import argparse
from array import array
from collections import deque
from contextlib import ExitStack
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import secrets
import signal
import sys
import threading
import time
from types import ModuleType
from urllib.parse import parse_qs, urlsplit

# The bridge exits at import time without pyserial. Only its codec and lock
# helpers are needed in dry runs, so scope the substitute to this import.
SCRIPTS = str(Path(__file__).resolve().parent)
if SCRIPTS not in sys.path:
    sys.path.insert(0, SCRIPTS)

SERIAL_REQUIRED = "pyserial is required for USB CDC. Install pyserial or use --dry-run."


def _missing_comports():
    raise RuntimeError(SERIAL_REQUIRED)


try:
    import serial
except ImportError:
    serial = None
    stub = ModuleType("serial")
    stub.SerialException = OSError
    stub.tools = ModuleType("serial.tools")
    stub.tools.list_ports = ModuleType("serial.tools.list_ports")
    stub.tools.list_ports.comports = _missing_comports
    sys.modules.update({m.__name__: m for m in (stub, stub.tools, stub.tools.list_ports)})

try:
    from sentry_bridge import (
        McuStreamParser, SP_TX_SIZE, SX_SIZE, acquire_port_lock, build_sx_frame,
        parse_sp_tx_frame, release_port_lock, resolve_serial_port,
    )
finally:
    if serial is None:
        for name in ("serial.tools.list_ports", "serial.tools", "serial"):
            sys.modules.pop(name, None)
        del stub


SX_FLAG_NONE = 0x00
SX_FLAG_SCAN_VALID = 0x01
SX_FLAG_STOP_SCAN = 0x02
SX_FLAG_SCAN_ENABLED = 0x04
SX_FLAG_AUTONOMY = 0x40
DEFAULT_RATE_HZ = 25.0
MIN_RATE_HZ = 5.0
MAX_RATE_HZ = 50.0
DEFAULT_MAX_SPEED = 0.60
DEFAULT_SPEED = 0.20
DEFAULT_GIMBAL_YAW_DEG_S = 35.0
MAX_GIMBAL_YAW_DEG_S = 120.0
DEFAULT_GIMBAL_PITCH_RATE = 0.22
MAX_GIMBAL_PITCH_RATE = 0.60
DEFAULT_HEARTBEAT_TIMEOUT_S = 0.30
STOP_BURST_COUNT = 3
PULSE_MIN_DURATION_S = 0.05
PULSE_MAX_DURATION_S = 2.0
ZERO = (0.0, 0.0, 0.0)
STOP_ACTIONS = ("stop", "disarm", "estop")
DRIVE_KEYS = frozenset("wasdqe")
GIMBAL_KEYS = frozenset(("up", "down", "left", "right", "i", "k", "j", "l"))
ST_FIELDS = (
    "cmd_vx", "cmd_vy", "cmd_wz", "real_vx", "real_vy", "real_wz",
    "robot_status", "game_status", "stage_remain_time", "robot_id",
    "current_hp", "shooter_heat", "team_color", "is_attacked",
)


def find_default_port(requested=None):
    return resolve_serial_port(requested)[0]


class MockSerial:
    """Bounded dry-run history and a blocking RX buffer with a short timeout."""

    def __init__(self):
        self._condition = threading.Condition()
        self._tx = deque(maxlen=10000)
        self._rx = bytearray()
        self.closed = False

    @property
    def tx_log(self):
        with self._condition:
            return list(self._tx)

    @property
    def in_waiting(self):
        with self._condition:
            return len(self._rx)

    def write(self, data):
        with self._condition:
            if self.closed:
                raise OSError("serial port closed")
            self._tx.append(bytes(data))
            return len(data)

    def inject_rx(self, data: bytes):
        with self._condition:
            self._rx.extend(data)
            self._condition.notify()

    def read(self, size=1):
        with self._condition:
            self._condition.wait_for(lambda: self._rx or self.closed, timeout=0.02)
            data = bytes(self._rx[:size])
            del self._rx[:size]
            return data

    def flush(self):
        pass

    def close(self):
        with self._condition:
            self.closed = True
            self._condition.notify_all()


class Conflict(Exception):
    """A valid request that cannot run in the current controller state."""


def number(value):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError("expected a finite number")
    return float(value)


def clamp_velocity(vx, vy, wz, limit):
    # Preserve the FLU heading even for inputs large enough to overflow hypot.
    limit = min(1.0, max(0.0, limit))
    scale = max(abs(vx), abs(vy))
    if scale and math.hypot(vx, vy) > limit:
        x, y = vx / scale, vy / scale
        factor = limit / math.hypot(x, y)
        vx, vy = x * factor, y * factor
    wz = min(limit, max(-limit, wz))
    # SX uses binary32. If rounding pushes a component or vector over the
    # cap, leave one float32 epsilon of headroom without changing heading.
    x, y, z = array("f", (vx, vy, wz))
    inward = 1.0 - 2.0**-23
    if max(math.hypot(x, y), math.hypot(vx, vy)) > limit:
        vx, vy = vx * inward, vy * inward
    if abs(z) > limit:
        wz *= inward
    return vx, vy, wz


def drive_input(data, max_speed):
    for field in ("armed", "cancel_pulse"):
        if field in data and type(data[field]) is not bool:
            raise ValueError(f"{field} must be boolean")
    speed = number(data.get("speed", DEFAULT_SPEED))
    direct = tuple(number(data.get(k, 0)) for k in ("vx", "vy", "wz"))
    if "keys" not in data:
        return clamp_velocity(*direct, max_speed), any(direct)
    keys = data["keys"]
    if not isinstance(keys, list) or any(
        not isinstance(k, str) or k.lower() not in DRIVE_KEYS for k in keys
    ):
        raise ValueError("expected a list of WASD/QE keys")
    held = {k.lower() for k in keys}
    axes = (("w" in held) - ("s" in held), ("a" in held) - ("d" in held),
            ("q" in held) - ("e" in held))
    return clamp_velocity(*axes, min(speed, max_speed)), bool(held)


def gimbal_input(data):
    """Parse optional gimbal yaw (deg/s) and normalized pitch rate commands."""
    yaw_speed = min(MAX_GIMBAL_YAW_DEG_S, max(0.0, number(data.get("gimbal_yaw_speed", DEFAULT_GIMBAL_YAW_DEG_S))))
    pitch_speed = min(MAX_GIMBAL_PITCH_RATE, max(0.0, number(data.get("gimbal_pitch_speed", DEFAULT_GIMBAL_PITCH_RATE))))
    if "gimbal_keys" in data:
        keys = data["gimbal_keys"]
        if not isinstance(keys, list) or any(
            not isinstance(k, str) or k.lower() not in GIMBAL_KEYS for k in keys
        ):
            raise ValueError("expected a list of gimbal keys")
        held = {k.lower() for k in keys}
        left = ("left" in held) or ("j" in held)
        right = ("right" in held) or ("l" in held)
        up = ("up" in held) or ("i" in held)
        down = ("down" in held) or ("k" in held)
        # Yaw: +deg/s is CCW (left); Pitch: negative rate lowers encoder -> barrel pitches UP.
        yaw_rate = (int(left) - int(right)) * yaw_speed
        pitch_rate = (int(down) - int(up)) * pitch_speed
        return (yaw_rate, pitch_rate), bool(held)
    yaw_rate = max(-MAX_GIMBAL_YAW_DEG_S, min(MAX_GIMBAL_YAW_DEG_S, number(data.get("yaw_rate_deg_s", 0.0))))
    pitch_rate = max(-MAX_GIMBAL_PITCH_RATE, min(MAX_GIMBAL_PITCH_RATE, number(data.get("pitch_rate", 0.0))))
    return (yaw_rate, pitch_rate), (yaw_rate != 0.0 or pitch_rate != 0.0)


class TeleopController:
    """The condition protects the entire transition through the last SX write."""

    def __init__(self, ser, *, rate_hz=DEFAULT_RATE_HZ, max_speed=DEFAULT_MAX_SPEED,
                 heartbeat_timeout_s=DEFAULT_HEARTBEAT_TIMEOUT_S, clock=time.monotonic):
        self.ser = ser
        self.rate_hz = rate_hz
        self.max_speed = min(max_speed, 1.0)
        self.heartbeat_timeout_s = heartbeat_timeout_s
        self.clock = clock
        self.changed = threading.Condition()
        self.closed = False
        self.threads = []
        self.client = None
        self.sequence = -1
        self.last_heartbeat = 0.0
        self.watchdog_tripped = False
        self.serial_ok = True
        self.serial_error = None
        self.armed = False
        self.active_cmd = "disarmed"
        self.velocity = ZERO
        self.gimbal = (0.0, 0.0)
        self.gimbal_scan_active = False
        self.pulse_end = None
        self.next_tx = 0.0
        self.tx_frames = 0
        self.tx_velocity = ZERO
        self.tx_gimbal = (0.0, 0.0)
        self.tx_flags = SX_FLAG_NONE
        self.telemetry = {}
        self.st_time = None
        self.st_frames = 0
        self.sp_telemetry = {}
        self.sp_time = None
        self.sp_frames = 0

    def start(self):
        with self.changed:
            self._stop()
            for target in (self._sender, self._reader):
                thread = threading.Thread(target=target, name=target.__name__)
                thread.start()
                self.threads.append(thread)

    def close(self):
        with self.changed:
            if self.closed:
                return
            self.closed = True
            self._stop()
        for thread in self.threads:
            thread.join()
        self.ser.close()

    def _write(self):
        yaw_rate, pitch_rate = self.gimbal if self.armed else (0.0, 0.0)
        if not self.armed:
            flags = SX_FLAG_NONE
            self.gimbal_scan_active = False
        elif yaw_rate != 0.0:
            flags = SX_FLAG_AUTONOMY | SX_FLAG_SCAN_VALID | SX_FLAG_SCAN_ENABLED
            self.gimbal_scan_active = True
        elif self.gimbal_scan_active:
            flags = SX_FLAG_AUTONOMY | SX_FLAG_SCAN_VALID | SX_FLAG_STOP_SCAN
            self.gimbal_scan_active = False
        else:
            flags = SX_FLAG_AUTONOMY
        frame = build_sx_frame(*self.velocity, flags, yaw_rate, math.nan, gimbal_pitch_delta=pitch_rate)
        self.next_tx = self.clock() + 1.0 / self.rate_hz
        if self.ser.write(frame) != SX_SIZE:
            raise OSError("short SX write")
        self.tx_frames += 1
        self.tx_velocity = self.velocity
        self.tx_gimbal = (yaw_rate, pitch_rate)
        self.tx_flags = flags

    def _fault(self, exc):
        # Latch the original error until restart, including after a successful stop.
        if self.serial_ok:
            self.serial_error = str(exc)
        self.serial_ok = False

    def _stop(self, reason="disarmed"):
        self.armed = False
        self.velocity = ZERO
        self.gimbal = (0.0, 0.0)
        self.pulse_end = None
        self.active_cmd = reason
        for _ in range(STOP_BURST_COUNT):
            try:
                self._write()
                if hasattr(self.ser, "flush"):
                    self.ser.flush()
            except (OSError, RuntimeError, ValueError) as exc:
                self._fault(exc)
        self.changed.notify_all()

    def _send(self):
        try:
            self._write()
        except (OSError, RuntimeError, ValueError) as exc:
            self._fault(exc)
            self._stop()

    def _expire(self, now):
        # Also run before accepting requests. A delayed heartbeat must never
        # hide a timeout just because the HTTP thread woke before the sender.
        if self.armed and now - self.last_heartbeat > self.heartbeat_timeout_s:
            self.watchdog_tripped = True
            self._stop("watchdog")
        elif self.pulse_end is not None and now >= self.pulse_end:
            self.pulse_end = None
            self.velocity = ZERO
            self.gimbal = (0.0, 0.0)
            self.active_cmd = "idle"
            self._send()

    def _sender(self):
        with self.changed:
            while not self.closed and self.serial_ok:
                now = self.clock()
                self._expire(now)
                if self.serial_ok and now >= self.next_tx:
                    self._send()
                deadline = self.next_tx
                if self.armed:
                    deadline = min(deadline, self.last_heartbeat + self.heartbeat_timeout_s)
                if self.pulse_end is not None:
                    deadline = min(deadline, self.pulse_end)
                self.changed.wait(max(0.0, deadline - self.clock()))

    def _reader(self):
        parser = McuStreamParser()
        while not self.closed and self.serial_ok:
            try:
                data = self.ser.read(256)
            except (OSError, RuntimeError, ValueError) as exc:
                with self.changed:
                    if not self.closed:
                        self._fault(exc)
                        self._stop()
                return
            for kind, values in parser.feed(data):
                if kind == "st":
                    with self.changed:
                        self.telemetry = {k: v if math.isfinite(v) else None
                                          for k, v in zip(ST_FIELDS, values)}
                        self.st_frames += 1
                        self.st_time = self.clock()
                elif kind == "sp" and isinstance(values, (bytes, bytearray)) and len(values) == SP_TX_SIZE:
                    try:
                        _q, yaw_rad, yaw_vel, pitch_rad, pitch_vel = parse_sp_tx_frame(bytes(values))
                    except ValueError:
                        continue
                    with self.changed:
                        self.sp_telemetry = {
                            "gimbal_yaw_deg": math.degrees(yaw_rad) if math.isfinite(yaw_rad) else None,
                            "gimbal_pitch_deg": math.degrees(pitch_rad) if math.isfinite(pitch_rad) else None,
                            "gimbal_yaw_vel_deg_s": math.degrees(yaw_vel) if math.isfinite(yaw_vel) else None,
                            "gimbal_pitch_vel_deg_s": math.degrees(pitch_vel) if math.isfinite(pitch_vel) else None,
                        }
                        self.sp_frames += 1
                        self.sp_time = self.clock()

    def page_open(self):
        with self.changed:
            if not self.closed:
                self._stop()

    def command(self, data, *, pulse=False):
        if not isinstance(data, dict):
            raise ValueError("expected a JSON object")
        client, seq = data.get("client"), data.get("sequence")
        if not isinstance(client, str) or not client.strip() or type(seq) is not int or seq < 0:
            raise ValueError("expected client name and non-negative integer sequence")
        if pulse:
            action = "pulse"
            duration = number(data.get("duration_s"))
            if not PULSE_MIN_DURATION_S <= duration <= PULSE_MAX_DURATION_S:
                raise ValueError("invalid pulse duration")
            label = data.get("label", "pulse")
            if not isinstance(label, str):
                raise ValueError("invalid pulse label")
            velocity = clamp_velocity(*(number(data.get(k)) for k in ("vx", "vy", "wz")),
                                      self.max_speed)
        else:
            action = data.get("action")
            if action not in ("arm", "drive", *STOP_ACTIONS):
                raise ValueError("invalid action")
            velocity, manual_drive = drive_input(data, self.max_speed)
            gimbal, manual_gimbal = gimbal_input(data)
            manual = manual_drive or manual_gimbal

        with self.changed:
            if self.closed:
                raise Conflict("controller closed")
            now = self.clock()
            self._expire(now)
            same = client == self.client
            stop = action in STOP_ACTIONS
            if same and seq <= self.sequence and not stop:
                raise Conflict("stale sequence")
            if pulse and not self.armed:
                raise Conflict("arm before requesting a pulse")
            if action == "arm" and not self.serial_ok:
                raise Conflict("serial fault")
            self.client = client
            self.sequence = max(seq, self.sequence) if same else seq
            self.last_heartbeat = now
            if stop or (action == "drive" and self.armed and data.get("armed") is False):
                self._stop("estop" if action == "estop" else "disarmed")
            elif pulse:
                self.pulse_end = now + duration
                self.velocity = velocity
                self.gimbal = (0.0, 0.0)
                self.active_cmd = label
                self._send()
            elif action == "arm":
                self.armed = True
                self.watchdog_tripped = False
                self.pulse_end = None
                self.velocity = ZERO
                self.gimbal = (0.0, 0.0)
                self.active_cmd = "idle"
                self._send()
            elif self.armed and (self.pulse_end is None or manual or data.get("cancel_pulse")):
                was_pulse = self.pulse_end is not None
                self.pulse_end = None
                has_drive = any(velocity)
                has_gimbal = any(gimbal)
                self.active_cmd = ("drive+gimbal" if has_drive and has_gimbal else
                                   "drive" if has_drive else
                                   "gimbal" if has_gimbal else "idle")
                if was_pulse or velocity != self.velocity or gimbal != self.gimbal:
                    self.velocity = velocity
                    self.gimbal = gimbal
                    self._send()
            self.changed.notify_all()
            return self._snapshot(now)

    def state(self):
        with self.changed:
            now = self.clock()
            self._expire(now)
            return self._snapshot(now)

    def _snapshot(self, now):
        return {
            "armed": self.armed, "client": self.client, "sequence": self.sequence,
            "active_cmd": self.active_cmd, "pulse_remaining_s": max(0, (self.pulse_end or 0) - now),
            "tx_vx": self.tx_velocity[0], "tx_vy": self.tx_velocity[1], "tx_wz": self.tx_velocity[2],
            "tx_yaw_deg_s": self.tx_gimbal[0], "tx_pitch_rate": self.tx_gimbal[1],
            "tx_flags": self.tx_flags, "tx_frames": self.tx_frames,
            "watchdog_tripped": self.watchdog_tripped, "serial_ok": self.serial_ok,
            "serial_error": self.serial_error, "dry_run": isinstance(self.ser, MockSerial),
            "max_speed": self.max_speed, "rate_hz": self.rate_hz,
            "st_frames": self.st_frames, "telemetry": self.telemetry.copy(),
            "st_age_ms": None if self.st_time is None else (now - self.st_time) * 1000,
            "sp_frames": self.sp_frames,
            "sp_age_ms": None if self.sp_time is None else (now - self.sp_time) * 1000,
            **{key: self.telemetry.get(key) for key in ST_FIELDS[:6]},
            **{key: self.sp_telemetry.get(key) for key in (
                "gimbal_yaw_deg", "gimbal_pitch_deg", "gimbal_yaw_vel_deg_s", "gimbal_pitch_vel_deg_s"
            )},
        }


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--port", help="USB CDC device (default: auto-detect)")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--bind", default="127.0.0.1")
    parser.add_argument("--web-port", type=int, default=8765, help="HTTP port, 0 for automatic")
    parser.add_argument("--rate", type=float, default=DEFAULT_RATE_HZ, help="SX rate in Hz (5..50)")
    parser.add_argument("--max-speed", type=float, default=DEFAULT_MAX_SPEED, help="normalized speed cap")
    parser.add_argument("--heartbeat-timeout", type=float, default=DEFAULT_HEARTBEAT_TIMEOUT_S,
                        help="browser timeout in seconds (0.05..5)")
    parser.add_argument("--dry-run", action="store_true", help="use in-memory serial only")
    args = parser.parse_args(argv)
    if not 1 <= args.baud <= 0xFFFFFFFF:
        parser.error("--baud must be a positive 32-bit integer")
    if not 0 <= args.web_port <= 65535:
        parser.error("--web-port must be in 0..65535")
    if not MIN_RATE_HZ <= args.rate <= MAX_RATE_HZ:
        parser.error("--rate must be in 5..50")
    if not 0.0 < args.max_speed <= 1.0:
        parser.error("--max-speed must be in (0, 1]")
    if not 0.05 <= args.heartbeat_timeout <= 5.0:
        parser.error("--heartbeat-timeout must be in 0.05..5")
    return args


class WebHandler(BaseHTTPRequestHandler):
    timeout = 2

    def log_message(self, format, *args):
        # Request URLs contain the bearer token.
        pass

    def _reply(self, status, result):
        page = isinstance(result, str)
        body = (result if page else json.dumps(result, allow_nan=False)).encode()
        self.send_response(status)
        self.send_header("Content-Type", "text/html; charset=utf-8" if page else "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("Referrer-Policy", "no-referrer")
        self.send_header("X-Frame-Options", "DENY")
        self.end_headers()
        self.wfile.write(body)

    def _path(self):
        try:
            url = urlsplit(self.path)
        except ValueError:
            self._reply(400, {"error": "invalid URL"})
            return None
        tokens = parse_qs(url.query, keep_blank_values=True).get("token", [])
        if len(tokens) != 1 or not secrets.compare_digest(tokens[0].encode(), self.server.token.encode()):
            self._reply(403, {"error": "invalid token"})
            return None
        return url.path

    def do_GET(self):
        path = self._path()
        if path == "/":
            self.server.controller.page_open()
            self._reply(200, self.server.page)
        elif path == "/state":
            self._reply(200, self.server.controller.state())
        elif path is not None:
            self._reply(404, {"error": "unknown endpoint"})

    def do_POST(self):
        path = self._path()
        if path is None:
            return
        if path not in ("/command", "/pulse"):
            self._reply(404, {"error": "unknown endpoint"})
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= 4096 or self.headers.get("Transfer-Encoding"):
                raise ValueError("invalid body length")
            body = self.rfile.read(length)
            if len(body) != length:
                raise ValueError("incomplete body")
            data = json.loads(body, parse_constant=number, parse_float=lambda s: number(float(s)))
            state = self.server.controller.command(data, pulse=path == "/pulse")
        except (ValueError, OverflowError, RecursionError, TimeoutError) as exc:
            self._reply(400, {"error": str(exc)})
        except Conflict as exc:
            self._reply(409, {"error": str(exc)})
        else:
            self._reply(200, state)


class TeleopServer(ThreadingHTTPServer):
    def __init__(self, args):
        self.resources = ExitStack()
        super().__init__((args.bind, args.web_port), WebHandler)
        try:
            self.token = secrets.token_urlsafe(24)
            beat_ms = max(15, min(100, int(round(args.heartbeat_timeout * 300))))
            self.page = (WEB_PAGE.replace("__CAP__", str(args.max_speed))
                         .replace("__BEAT_MS__", str(beat_ms)))
            if args.dry_run:
                ser = MockSerial()
            else:
                if serial is None:
                    raise RuntimeError(SERIAL_REQUIRED)
                port = find_default_port(args.port)
                self.resources.callback(release_port_lock, *acquire_port_lock(port))
                ser = serial.Serial(port, args.baud, timeout=0.02, write_timeout=0.05)
            self.controller = TeleopController(ser, rate_hz=args.rate, max_speed=args.max_speed,
                                               heartbeat_timeout_s=args.heartbeat_timeout)
            self.resources.callback(self.controller.close)
            self.controller.start()
        except BaseException:
            self.server_close()
            raise

    def server_close(self):
        try:
            self.resources.close()
        finally:
            super().server_close()


def _detect_lan_ip():
    import socket
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.connect(("10.255.255.255", 1))
        return sock.getsockname()[0]
    except OSError:
        return None
    finally:
        sock.close()


def main():
    args = parse_args()
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    try:
        with TeleopServer(args) as server:
            port = server.server_port
            if args.dry_run:
                print("DRY RUN — in-memory serial only")
            print(f"ssh -N -L {port}:127.0.0.1:{port} nuc")
            print(f"Local: http://127.0.0.1:{port}/?token={server.token}")
            if args.bind == "0.0.0.0":
                lan_ip = _detect_lan_ip()
                if lan_ip and lan_ip != "127.0.0.1":
                    print(f"LAN:   http://{lan_ip}:{port}/?token={server.token}")
            sys.stdout.flush()
            server.serve_forever(poll_interval=0.1)
    except KeyboardInterrupt:
        return 0
    except (RuntimeError, ValueError, OSError) as exc:
        print(f"sentry_web_teleop: {exc}", file=sys.stderr)
        return 2
    return 0


WEB_PAGE = """<!doctype html>
<html lang="en">
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Sentry · Chassis & Gimbal control</title>
<style>
:root{color-scheme:dark;--line:#383c42;--muted:#aeb4be;--warn:#ffca71;--bad:#ff8585;--ok:#79e7ab}
*{box-sizing:border-box}
body{margin:0 auto;padding:20px;max-width:920px;background:#101114;color:#f6f7f8;font:15px system-ui}
header,.row{display:flex;align-items:center;justify-content:space-between;gap:10px}
h1{font-size:21px;margin:0}h2,small{font:600 12px system-ui;letter-spacing:.09em;color:var(--muted)}
h2{margin:0 0 12px;text-transform:uppercase}
section,#link{background:#191b1f;border:1px solid var(--line);padding:16px;border-radius:10px}
main,.grid{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:12px}
#link,main{margin:14px 0}#link{padding:10px 15px;font-weight:650}
.warn{color:var(--warn)}.bad{color:var(--bad)}.ok{color:var(--ok)}
button,.key{background:#25282e;color:inherit;border:1px solid #464b54;border-radius:7px;
  padding:12px 3px;text-align:center;font:600 14px system-ui;user-select:none;touch-action:none}
button{cursor:pointer}button:hover:enabled{border-color:white}button:disabled{cursor:default;opacity:.4}
#arm,#stop{font-size:19px;padding:17px}#stop{background:#b91f2a;border-color:#ff777d;color:white}
#keys,#pulses,#gkeys{grid-template-columns:repeat(3,1fr);gap:7px}
.key{font-size:20px}.key small{display:block;margin-top:4px}
.gbtn{font-size:18px;padding:10px 3px}.gbtn small{display:block;margin-top:3px}
.spacer{visibility:hidden}
.active,.active small{background:#e1e5eb;color:#121316}
#presets,#gpresets{grid-template-columns:repeat(4,1fr);gap:6px}
input{width:100%;margin:12px 0 16px;accent-color:#eee}
table{width:100%;border-collapse:collapse;text-align:right}
td,output,#age,#sp_age,#flags{font:600 15px ui-monospace,monospace;font-variant-numeric:tabular-nums}
th,td{padding:8px 0;border-bottom:1px solid var(--line)}
th{color:var(--muted);font-size:12px}th:first-child{text-align:left}
p,footer{color:var(--muted);font-size:13px;margin:12px 0 0}
@media(max-width:670px){body{padding:12px}main{grid-template-columns:1fr}#stop,#arm{font-size:16px}}
</style>
<header><h1>Sentry / Chassis & Gimbal</h1><small id="mode">USB CDC</small></header>
<div class="row warn" id="link" role="status">Connecting…</div>
<div class="grid"><button id="arm" disabled>ARM</button><button id="stop">E-STOP (Space)</button></div>
<main>
<section><h2>Hold to drive (Chassis)</h2><div id="keys" class="grid"></div>
<p>WASD / QE · Release to idle. Keep zero input ≥500 ms after ARM with RC off.</p>
<div class="row" style="margin-top:14px"><h2>Chassis speed</h2><output id="value"></output></div>
<div id="presets" class="grid"></div>
<input aria-label="Chassis speed" id="speed" type="range" min="0" max="__CAP__" step="any">
<div class="row"><h2>Calibration</h2><output id="countdown"></output></div>
<div id="pulses" class="grid"></div></section>
<section><h2>Hold to aim (Gimbal · Dual-Yaw & Pitch)</h2><div id="gkeys" class="grid"></div>
<p>Arrow keys (↑↓←→) or IJKL, or hold buttons above. Dual-Yaw auto-follows; Pitch respects hardware limits.</p>
<div class="row" style="margin-top:14px"><h2>Gimbal yaw speed</h2><output id="gvalue"></output></div>
<div id="gpresets" class="grid"></div>
<input aria-label="Gimbal yaw speed" id="gspeed" type="range" min="5" max="120" step="1">
<div class="row"><h2>Gimbal SP telemetry</h2><span id="sp_age" class="warn">SP —</span></div>
<table><thead><tr><th>Axis</th><th>Angle (°)</th><th>Vel (°/s)</th><th>TX</th></tr></thead>
<tbody>
<tr><th>Yaw</th><td id="gimbal_yaw_deg">—</td><td id="gimbal_yaw_vel_deg_s">—</td><td id="tx_yaw_deg_s">—</td></tr>
<tr><th>Pitch</th><td id="gimbal_pitch_deg">—</td><td id="gimbal_pitch_vel_deg_s">—</td><td id="tx_pitch_rate">—</td></tr>
</tbody></table></section>
</main>
<section><div class="row"><h2>Chassis motion feedback</h2><span id="age" class="warn">ST —</span></div>
<table><thead><tr><th>Source</th><th>vx</th><th>vy</th><th>wz</th></tr></thead><tbody id="rows"></tbody></table>
<p id="flags"></p></section>
<footer>Switching windows or losing heartbeat disarms control. ARM requests autonomy.
Board readiness is independent. E-STOP clears SX control only.</footer>
<script>
const $ = id => document.getElementById(id);
const client = window.crypto?.randomUUID?.() ?? Date.now().toString(36)+'-'+Math.random().toString(36).slice(2);
const url = path => '/'+path+location.search;
const held = new Set(), gheld = new Set(), cap = Number($('speed').max);
let seq = 0, rendered = 0, armed = false, pending = false, lastReply = performance.now();
const directions = {q:['CCW',0,0,1], w:['+X',1,0,0], e:['CW',0,0,-1],
                    a:['+Y',0,1,0], s:['-X',-1,0,0], d:['-Y',0,-1,0]};
const gmap = {ArrowUp:'up', ArrowDown:'down', ArrowLeft:'left', ArrowRight:'right',
              KeyI:'up', KeyK:'down', KeyJ:'left', KeyL:'right'};
const glayout = [
  null, ['up','↑ / I','Pitch UP'], null,
  ['left','← / J','Yaw Left'], ['down','↓ / K','Pitch DN'], ['right','→ / L','Yaw Right']
];
function button(parent, text, click) {
  const el = document.createElement('button');
  el.textContent = text;
  el.onclick = click;
  $(parent).append(el);
  return el;
}
for (const [k,[label]] of Object.entries(directions)) {
  const key = document.createElement('div');
  key.id = k; key.className = 'key';
  key.innerHTML = k.toUpperCase()+'<small>'+label+'</small>';
  $('keys').append(key);
}
for (const item of glayout) {
  if (!item) {
    const sp = document.createElement('div'); sp.className = 'spacer'; $('gkeys').append(sp);
    continue;
  }
  const [gk, title, sub] = item;
  const btn = document.createElement('button');
  btn.id = 'g_'+gk; btn.className = 'gbtn';
  btn.innerHTML = title+'<small>'+sub+'</small>';
  const down = e => { e.preventDefault(); if (!armed) return; gheld.add(gk); drive(); };
  const up = () => { if (gheld.delete(gk) && armed) drive(); };
  btn.addEventListener('pointerdown', down);
  btn.addEventListener('pointerup', up);
  btn.addEventListener('pointerleave', up);
  btn.addEventListener('pointercancel', up);
  $('gkeys').append(btn);
}
for (const k of 'wsadqe') {
  const [label,x,y,z] = directions[k];
  button('pulses',label+' 0.5s',()=>{
    if (!armed || held.size || gheld.size) return;
    const v = Number($('speed').value);
    request('pulse',{vx:x*v, vy:y*v, wz:z*v, duration_s:0.5, label});
  }).disabled = true;
}
const presets = [0.15,0.25,0.40,0.60];
presets.forEach((v,i)=>button('presets',(i+1)+' ('+v.toFixed(2)+')',()=>speed(v)));
function speed(v) {
  $('speed').value = Math.min(cap,v);
  $('value').textContent = Number($('speed').value).toFixed(3);
  if (armed && (held.size || gheld.size)) drive();
}
$('speed').oninput = () => speed(Number($('speed').value));
speed(0.20);
const gpresets = [15,35,60,90];
gpresets.forEach(v=>button('gpresets',v+'°/s',()=>gspeed(v)));
function gimbalPitchForYaw(y) {
  return Math.min(0.55, Math.max(0.10, Number((y / 160).toFixed(2))));
}
function gspeed(v) {
  $('gspeed').value = Math.min(120, Math.max(5, v));
  const y = Number($('gspeed').value);
  $('gvalue').textContent = y.toFixed(0)+' °/s · P '+gimbalPitchForYaw(y).toFixed(2);
  if (armed && gheld.size) drive();
}
$('gspeed').oninput = () => gspeed(Number($('gspeed').value));
gspeed(35);
for (const [name,label] of [['tx','SX TX'],['cmd','ST cmd'],['real','ST real']]) {
  const row = $('rows').insertRow();
  row.innerHTML = '<th>'+label+'</th>'+['vx','vy','wz'].map(k=>'<td id="'+name+'_'+k+'">—</td>').join('');
}
function controls(enabled) {
  armed = enabled;
  if (!armed) { held.clear(); gheld.clear(); }
  for (const k in directions) $(k).classList.toggle('active',held.has(k));
  for (const gk of ['up','down','left','right']) {
    const el = $('g_'+gk);
    el.disabled = !armed;
    el.classList.toggle('active', gheld.has(gk));
  }
  for (const b of $('pulses').children) b.disabled = !armed || held.size > 0 || gheld.size > 0;
  $('arm').textContent = armed ? 'DISARM' : 'ARM';
  if (!armed) $('countdown').textContent = '';
}
function banner(text,color) {
  $('link').className = 'row '+color;
  $('link').textContent = text;
}
function render(s) {
  // A late state poll must never restart heartbeats after a local stop.
  controls((armed || pending) && s.armed && s.client === client);
  $('arm').disabled = !s.serial_ok;
  $('mode').textContent = (s.dry_run ? 'DRY RUN' : 'USB CDC')+' · '+s.rate_hz+' Hz';
  if (!s.serial_ok) banner('SERIAL LOST · '+s.serial_error,'bad');
  else if (s.watchdog_tripped) banner('WATCHDOG · DISARMED','bad');
  else if (!s.armed && s.active_cmd === 'estop') banner('E-STOP · DISARMED','bad');
  else if (armed) banner('ARMED · '+s.active_cmd,'ok');
  else banner(s.armed ? 'Other client armed' : 'DISARMED','warn');
  $('countdown').textContent = s.pulse_remaining_s > 0 ? s.active_cmd+' '+s.pulse_remaining_s.toFixed(2)+' s' : '';
  for (const td of document.querySelectorAll('td')) {
    const v = s[td.id];
    td.textContent = v == null ? '—' : (td.id.endsWith('_deg') || td.id.endsWith('_deg_s') ? v.toFixed(1) : v.toFixed(3));
  }
  $('age').textContent = s.st_age_ms == null ? 'ST —' : 'ST '+Math.round(s.st_age_ms)+' ms';
  $('age').className = s.st_age_ms == null || s.st_age_ms > 250 ? 'warn' : '';
  $('sp_age').textContent = s.sp_age_ms == null ? 'SP —' : 'SP '+Math.round(s.sp_age_ms)+' ms';
  $('sp_age').className = s.sp_age_ms == null || s.sp_age_ms > 250 ? 'warn' : '';
  $('flags').textContent = 'TX 0x'+s.tx_flags.toString(16).padStart(2,'0')+' · '+s.tx_frames+' frames / ST '+s.st_frames+' / SP '+s.sp_frames;
}
function stop(action='estop', beacon=false) {
  controls(false);
  pending = false;
  rendered = seq+1;
  $('arm').disabled = true;
  banner('Stopping…','bad');
  if (beacon) {
    rendered = ++seq;
    const body = JSON.stringify({action,client,sequence:seq});
    if (navigator.sendBeacon?.(url('command'),body)) return;
  }
  request('command',{action});
}
function lost() {
  if (armed || pending) stop('disarm',true);
  banner('LINK LOST · Check connection','bad');
  $('arm').disabled = true;
}
async function request(path, payload) {
  const id = ++seq;
  const options = payload ? {method:'POST',body:JSON.stringify({...payload,client,sequence:id}),
    headers:{'Content-Type':'application/json'},keepalive:true} : {};
  try {
    const response = await fetch(url(path),options);
    if (id < rendered || (response.status === 409 && id < seq)) return;
    if (!response.ok) throw Error(response.status);
    const state = await response.json();
    if (id < rendered) return;
    rendered = id;
    lastReply = performance.now();
    render(state);
  } catch {
    if (id >= rendered) lost();
  }
}
function drive() {
  controls(armed);
  if (!armed) return;
  const gy = Number($('gspeed').value);
  request('command',{
    action:'drive',
    keys:[...held],
    speed:Number($('speed').value),
    gimbal_keys:[...gheld],
    gimbal_yaw_speed:gy,
    gimbal_pitch_speed:gimbalPitchForYaw(gy)
  });
}
$('arm').onclick = async () => {
  if (armed) return stop('disarm');
  pending = true;
  rendered = seq+1;
  $('arm').disabled = true;
  await request('command',{action:'arm'});
  pending = false;
};
$('stop').onclick = () => stop();
document.addEventListener('click',e=>e.target.closest('button')?.blur(),true);
window.addEventListener('keydown',e=>{
  if (e.code === 'Space') {
    e.preventDefault();
    if (!e.repeat) stop();
    return;
  }
  if (e.repeat || e.ctrlKey || e.metaKey || e.altKey) return;
  if (e.code in gmap) {
    e.preventDefault();
    if (armed) { gheld.add(gmap[e.code]); drive(); }
    return;
  }
  const k = e.code.slice(3).toLowerCase();
  if (armed && e.code.startsWith('Key') && directions[k]) {
    e.preventDefault(); held.add(k); drive();
  } else if (/^Digit[1-4]$/.test(e.code)) speed(presets[Number(e.code[5])-1]);
},true);
window.addEventListener('keyup',e=>{
  if (e.code in gmap) {
    if (gheld.delete(gmap[e.code]) && armed) drive();
    return;
  }
  if (held.delete(e.code.slice(3).toLowerCase())) drive();
});
window.addEventListener('blur',()=>stop('disarm',true));
window.addEventListener('pagehide',()=>stop('disarm',true));
document.addEventListener('visibilitychange',()=>{ if (document.hidden) stop('disarm',true); });
setInterval(()=>{
  if (performance.now()-lastReply > 1000) lost();
  if (!pending && !document.hidden) armed ? drive() : request('state');
},__BEAT_MS__);
request('state');
</script>
</html>
"""


if __name__ == "__main__":
    raise SystemExit(main())
