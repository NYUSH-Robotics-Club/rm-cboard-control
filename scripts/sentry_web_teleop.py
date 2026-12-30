#!/usr/bin/env python3
"""Direct USB CDC teleoperation for sentry_swerve over a local HTTP server."""

from __future__ import annotations

import argparse
from array import array
from collections import deque
from contextlib import ExitStack
import csv
from datetime import datetime
import errno
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
from pathlib import Path
import pty
import secrets
import select
import shutil
import signal
import socket
import struct
import subprocess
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
        DEFAULT_MINOR_YAW_TOPIC, McuStreamParser, RadarCommandParser,
        SP_RX_SIZE, SP_TX_SIZE, SX_SIZE,
        acquire_port_lock, build_radar_telem_frame, build_sx_frame,
        configure_pty_slave, crc16_x25, install_pty_link, parse_sp_tx_frame,
        release_port_lock, remove_pty_link, resolve_serial_port, safe_write_fd,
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
SX_FLAG_CHASSIS_FRAME = 0x08
SX_FLAG_SPIN_MODE = 0x10
SX_FLAG_RELOCALIZE = 0x20
SX_FLAG_AUTONOMY = 0x40
SX_FLAG_NAV_YAW = 0x80
SF_HEADER = b"SF"
SF_SIZE = 6
SF_FLAG_FRICTION = 0x01
SF_FLAG_FEED = 0x02


def build_sf_frame(friction_enabled: bool, feed_enabled: bool) -> bytes:
    """6-byte SF frame ('S','F', flags, 0, crc16_x25) for hold-to-fire control."""
    flags = (SF_FLAG_FRICTION if friction_enabled else 0) | (SF_FLAG_FEED if feed_enabled else 0)
    payload = struct.pack("<2sBB", SF_HEADER, flags, 0)
    return payload + struct.pack("<H", crc16_x25(payload))
DRIVE_FRAMES = ("gimbal", "chassis")
CONTROL_MODES = ("manual", "auto")
DEFAULT_AUTO_TIMEOUT_S = 0.25
DEFAULT_SPIN_SPEED = 0.65
DEFAULT_RATE_HZ = 25.0
MIN_RATE_HZ = 5.0
MAX_RATE_HZ = 50.0
DEFAULT_MAX_SPEED = 1.00
DEFAULT_SPEED = 0.45
DEFAULT_GIMBAL_YAW_DEG_S = 90.0
MAX_GIMBAL_YAW_DEG_S = 240.0
DEFAULT_GIMBAL_PITCH_RATE = 0.45
MAX_GIMBAL_PITCH_RATE = 1.00
SP_YAW_SIGN = -1.0
SP_PITCH_SIGN = 1.0
MOUSE_PITCH_MIN_DEG = -16.0
MOUSE_PITCH_MAX_DEG = 11.0
MOUSE_MAX_VEL_DEG_S = 300.0
MOUSE_SMOOTH_OMEGA = 35.0      # rad/s (~28 ms tau: crisp, zero-overshoot smoothing without laggy tail)
MOUSE_SP_VEL_FF_CAP_DEG_S = 75.0  # full FF for smooth slow/med drag; capped on fast flicks to avoid overshoot
MOUSE_MAX_LEAD_DEG = 15.0      # anti-backlog clamp: target never piles up >15° ahead of real turret (stops immediately when mouse stops)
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
REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_RECORD_DIR = REPO_ROOT / "logs" / "teleop_recordings"
RECORDER_FIELDS = (
    "t_s", "armed", "active_cmd", "drive_frame", "spin", "spin_speed",
    "keys", "gimbal_keys",
    "tx_vx", "tx_vy", "tx_wz", "tx_yaw_deg_s", "tx_pitch_rate", "tx_flags",
    "mouse_aim", "mouse_session",
    "mouse_off_yaw", "mouse_off_pitch", "mouse_vel_yaw", "mouse_vel_pitch",
    "mouse_tgt_yaw", "mouse_tgt_pitch",
    "mouse_smooth_yaw", "mouse_smooth_pitch", "mouse_smooth_yv", "mouse_smooth_pv",
    "st_cmd_vx", "st_cmd_vy", "st_cmd_wz", "st_real_vx", "st_real_vy", "st_real_wz",
    "sp_yaw_deg", "sp_pitch_deg", "sp_yaw_vel", "sp_pitch_vel",
    "swd_ok",
    "minor_raw", "minor_spd", "minor_spd_tgt", "minor_cmd",
    "pitch_raw", "pitch_spd", "pitch_spd_tgt", "pitch_cmd",
    "big_raw", "big_spd", "big_spd_tgt", "big_cmd",
    "steer_tgt0", "steer_tgt1", "steer_err0", "steer_err1",
    "steer_v0", "steer_v1", "drive_tgt0", "drive_tgt1", "align_state",
)


def _find_openocd_and_elf():
    cand = Path("/home/nyu/.local/opt/rm-firmware/openocd-0.12.0-7/xpack-openocd-0.12.0-7/bin/openocd")
    openocd = str(cand) if cand.is_file() else shutil.which("openocd")
    nm = shutil.which("arm-none-eabi-nm")
    elfs = sorted(REPO_ROOT.glob("build/*/sen-debug/NYUSH_Infantry.elf"))
    elf = elfs[-1] if elfs else None
    cfg = REPO_ROOT / "tools" / "openocd" / "stm32f407-stlink.cfg"
    if openocd and nm and elf and cfg.is_file():
        return openocd, nm, elf, cfg
    return None


class SwdMotorSampler:
    """Optional non-halting OpenOCD SWD sampler for live motor encoders/currents during recording."""

    def __init__(self, tcl_port: int = 6679):
        self.tcl_port = tcl_port
        self._lock = threading.Lock()
        self._stop_ev = threading.Event()
        self._thread = None
        self._proc = None
        self._sock = None
        self._log_fp = None
        self._latest = {}
        self.active = False

    def start(self) -> bool:
        found = _find_openocd_and_elf()
        if not found:
            return False
        openocd, nm, elf, cfg = found
        try:
            out = subprocess.check_output([nm, "-S", str(elf)], text=True, timeout=3.0)
            syms = {}
            for line in out.splitlines():
                parts = line.split()
                if len(parts) == 4 and parts[3] in ("g_gimbal_monitor", "g_sentry_monitor"):
                    syms[parts[3]] = int(parts[0], 16)
            if len(syms) != 2:
                return False
        except Exception:
            return False

        self._stop_ev.clear()
        self._thread = threading.Thread(
            target=self._run, args=(openocd, cfg, syms), name="_swd_sampler", daemon=True
        )
        self._thread.start()
        return True

    def _tcl(self, cmd_text: str) -> str:
        assert self._sock is not None
        self._sock.sendall(cmd_text.encode("ascii") + b"\x1a")
        buf = bytearray()
        while True:
            chunk = self._sock.recv(8192)
            if not chunk:
                raise OSError("OpenOCD closed TCL connection")
            buf.extend(chunk)
            if 0x1A in chunk:
                break
        return buf.split(b"\x1a", 1)[0].decode("ascii", errors="replace").strip()

    def _run(self, openocd: str, cfg: Path, syms: dict[str, int]) -> None:
        log_path = Path("/tmp/teleop_swd_recorder.log")
        try:
            self._log_fp = log_path.open("w")
            cmd = [
                openocd,
                "-c", f"noinit; bindto 127.0.0.1; gdb_port disabled; telnet_port disabled; tcl_port {self.tcl_port}",
                "-f", str(cfg),
                "-c", "adapter speed 1000; stm32f4x.cpu configure -work-area-size 0 -event examine-end {}; init",
            ]
            self._proc = subprocess.Popen(cmd, stdout=self._log_fp, stderr=subprocess.STDOUT, text=True)
            t0 = time.monotonic()
            while not self._stop_ev.is_set() and time.monotonic() - t0 < 5.0:
                if self._proc.poll() is not None:
                    return
                try:
                    s = socket.create_connection(("127.0.0.1", self.tcl_port), timeout=0.3)
                    s.settimeout(2.0)
                    self._sock = s
                    self._tcl("poll")
                    break
                except OSError:
                    time.sleep(0.1)
            if self._sock is None:
                return
            gm = syms["g_gimbal_monitor"]
            sm = syms["g_sentry_monitor"]
            tcl_read = (
                f"concat "
                f"[read_memory 0x{gm + 56:08x} 32 9] "
                f"[read_memory 0x{gm + 112:08x} 32 9] "
                f"[read_memory 0x{gm + 236:08x} 32 9] "
                f"[read_memory 0x{sm + 16:08x} 32 6]"
            )
            with self._lock:
                self.active = True
            while not self._stop_ev.is_set():
                words = [int(tok, 16) for tok in self._tcl(tcl_read).split()]
                if len(words) == 33:
                    m_cmd, _, _, _, m_spd, m_stgt, _, _, m_raw = struct.unpack("<iiffffffI", struct.pack("<9I", *words[0:9]))
                    p_cmd, _, _, _, p_spd, p_stgt, _, _, p_raw = struct.unpack("<iiffffffI", struct.pack("<9I", *words[9:18]))
                    b_cmd, _, _, _, b_spd, b_stgt, _, _, b_raw = struct.unpack("<iiffffffI", struct.pack("<9I", *words[18:27]))
                    st0, st1, se0, se1, sv0, sv1, dt0, dt1, align_st, _, _, _ = struct.unpack(
                        "<HHffhhhhBBBB", struct.pack("<6I", *words[27:33])
                    )
                    snap = {
                        "swd_ok": 1,
                        "minor_raw": m_raw, "minor_spd": round(m_spd, 2), "minor_spd_tgt": round(m_stgt, 2), "minor_cmd": m_cmd,
                        "pitch_raw": p_raw, "pitch_spd": round(p_spd, 2), "pitch_spd_tgt": round(p_stgt, 2), "pitch_cmd": p_cmd,
                        "big_raw": b_raw, "big_spd": round(b_spd, 2), "big_spd_tgt": round(b_stgt, 2), "big_cmd": b_cmd,
                        "steer_tgt0": st0, "steer_tgt1": st1,
                        "steer_err0": round(se0, 3), "steer_err1": round(se1, 3),
                        "steer_v0": sv0, "steer_v1": sv1,
                        "drive_tgt0": dt0, "drive_tgt1": dt1, "align_state": align_st,
                    }
                    with self._lock:
                        self._latest = snap
                time.sleep(0.015)
        except Exception:
            pass
        finally:
            with self._lock:
                self.active = False
            self._cleanup_proc()

    def _cleanup_proc(self) -> None:
        if self._sock:
            try:
                self._tcl("shutdown")
            except Exception:
                pass
            try:
                self._sock.close()
            except Exception:
                pass
            self._sock = None
        if self._proc:
            try:
                self._proc.terminate()
                self._proc.wait(timeout=2.0)
            except Exception:
                try:
                    self._proc.kill()
                except Exception:
                    pass
            self._proc = None
        if self._log_fp:
            try:
                self._log_fp.close()
            except Exception:
                pass
            self._log_fp = None

    def latest(self) -> dict:
        with self._lock:
            return dict(self._latest) if self.active else {}

    def stop(self) -> None:
        self._stop_ev.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=3.0)
        self._thread = None
        self._cleanup_proc()


class TeleopRecorder:
    """Thread-safe CSV recorder for keyboard, mouse, USB CDC telemetry, and optional SWD motor data."""

    def __init__(self, record_dir: Path = DEFAULT_RECORD_DIR, *, enable_swd: bool = True):
        self.record_dir = Path(record_dir)
        self.enable_swd = enable_swd
        self.active = False
        self.path: Path | None = None
        self.last_path: Path | None = None
        self.rows = 0
        self.start_t = 0.0
        self._fp = None
        self._writer = None
        self._swd: SwdMotorSampler | None = None

    @property
    def swd_active(self) -> bool:
        return bool(self._swd and self._swd.active)

    def start(self, now: float) -> Path:
        if self.active and self.path is not None:
            return self.path
        self.record_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        path = self.record_dir / f"rec_{stamp}.csv"
        suffix = 1
        while path.exists():
            path = self.record_dir / f"rec_{stamp}_{suffix}.csv"
            suffix += 1
        self._fp = path.open("w", newline="", encoding="utf-8")
        self._writer = csv.DictWriter(self._fp, fieldnames=RECORDER_FIELDS, extrasaction="ignore")
        self._writer.writeheader()
        self._fp.flush()
        self.path = path
        self.last_path = path
        self.rows = 0
        self.start_t = now
        self.active = True
        if self.enable_swd:
            self._swd = SwdMotorSampler()
            self._swd.start()
        return path

    def write_row(self, now: float, row: dict) -> None:
        if not self.active or self._writer is None or self._fp is None:
            return
        full = {"t_s": round(now - self.start_t, 4), "swd_ok": 0, **row}
        if self._swd:
            swd_data = self._swd.latest()
            if swd_data:
                full.update(swd_data)
        self._writer.writerow(full)
        self.rows += 1
        if self.rows % 25 == 0:
            self._fp.flush()

    def stop(self) -> Path | None:
        saved = self.path
        self.active = False
        if self._swd:
            self._swd.stop()
            self._swd = None
        if self._fp:
            try:
                self._fp.flush()
                self._fp.close()
            except Exception:
                pass
            self._fp = None
        self._writer = None
        self.path = None
        return saved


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


def wrap_deg(angle: float) -> float:
    return ((angle + 180.0) % 360.0) - 180.0


def build_sp_rx_frame(
    mode: int,
    yaw_deg: float = 0.0,
    yaw_vel_deg_s: float = 0.0,
    pitch_deg: float = 0.0,
    pitch_vel_deg_s: float = 0.0,
) -> bytes:
    """Build a 29-byte SP world-frame auto-aim RX frame matching sentry_swerve signs."""
    yaw_rad = math.radians(wrap_deg(yaw_deg)) * SP_YAW_SIGN
    yaw_vel = math.radians(max(-MOUSE_MAX_VEL_DEG_S, min(MOUSE_MAX_VEL_DEG_S, yaw_vel_deg_s))) * SP_YAW_SIGN
    pitch_clamped = max(MOUSE_PITCH_MIN_DEG, min(MOUSE_PITCH_MAX_DEG, pitch_deg))
    pitch_rad = math.radians(pitch_clamped) * SP_PITCH_SIGN
    pitch_vel = math.radians(max(-MOUSE_MAX_VEL_DEG_S, min(MOUSE_MAX_VEL_DEG_S, pitch_vel_deg_s))) * SP_PITCH_SIGN
    payload = struct.pack(
        "<2sB6f",
        b"SP",
        int(mode) & 0xFF,
        yaw_rad,
        yaw_vel,
        0.0,
        pitch_rad,
        pitch_vel,
        0.0,
    )
    frame = payload + struct.pack("<H", crc16_x25(payload))
    assert len(frame) == SP_RX_SIZE
    return frame


def step_critically_damped(pos: float, vel: float, goal: float, dt: float, *,
                           omega: float = MOUSE_SMOOTH_OMEGA, wrap: bool = False) -> tuple[float, float]:
    """Closed-form critically damped 2nd-order tracker (unconditionally stable, zero overshoot)."""
    if dt <= 1e-6:
        return (wrap_deg(goal) if wrap else goal), vel
    dt = min(dt, 0.15)
    d = wrap_deg(pos - goal) if wrap else (pos - goal)
    e = math.exp(-omega * dt)
    c = vel + omega * d
    new_d = (d + c * dt) * e
    new_v = (vel - omega * c * dt) * e
    new_pos = goal + new_d
    if wrap:
        new_pos = wrap_deg(new_pos)
    new_v = max(-MOUSE_MAX_VEL_DEG_S, min(MOUSE_MAX_VEL_DEG_S, new_v))
    return new_pos, new_v


def mouse_input(data):
    """Parse optional mouse-follow SP target offsets and velocities."""
    if "mouse_aim" in data and type(data["mouse_aim"]) is not bool:
        raise ValueError("mouse_aim must be boolean")
    active = bool(data.get("mouse_aim", False))
    if not active:
        return False, None, (0.0, 0.0), (0.0, 0.0)
    session = data.get("mouse_session", 0)
    if type(session) is not int or session < 0:
        raise ValueError("mouse_session must be a non-negative integer")
    yaw_off = number(data.get("mouse_yaw_deg", 0.0))
    pitch_off = number(data.get("mouse_pitch_deg", 0.0))
    yaw_vel = max(-MOUSE_MAX_VEL_DEG_S, min(MOUSE_MAX_VEL_DEG_S, number(data.get("mouse_yaw_vel_deg_s", 0.0))))
    pitch_vel = max(-MOUSE_MAX_VEL_DEG_S, min(MOUSE_MAX_VEL_DEG_S, number(data.get("mouse_pitch_vel_deg_s", 0.0))))
    return True, session, (yaw_off, pitch_off), (yaw_vel, pitch_vel)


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


class MinorYawRosPublisher:
    """Optional ROS 2 publisher for /sentry/minor_yaw_rad (no TF/odom side effects)."""

    def __init__(self, topic=DEFAULT_MINOR_YAW_TOPIC):
        self.topic = topic
        self._lock = threading.Lock()
        self._rclpy = None
        self._float32_cls = None
        self._node = None
        self._pub = None
        self._owns_rclpy = False

    def start(self):
        with self._lock:
            if self._node is not None:
                return True
            try:
                import rclpy
                from std_msgs.msg import Float32
            except ImportError:
                return False
            try:
                if not rclpy.ok():
                    rclpy.init(args=None)
                    self._owns_rclpy = True
                self._node = rclpy.create_node("sentry_web_teleop_ros")
                self._pub = self._node.create_publisher(Float32, self.topic, 10)
                self._rclpy = rclpy
                self._float32_cls = Float32
                return True
            except Exception as exc:
                print(f"[teleop] ROS2 minor_yaw publisher disabled: {exc}", file=sys.stderr)
                self._node = None
                self._pub = None
                return False

    def publish(self, minor_yaw_rad):
        with self._lock:
            if self._node is None or self._pub is None or self._float32_cls is None:
                return
            try:
                msg = self._float32_cls()
                msg.data = float(minor_yaw_rad)
                self._pub.publish(msg)
                self._rclpy.spin_once(self._node, timeout_sec=0.0)
            except Exception:
                pass

    def close(self):
        with self._lock:
            node = self._node
            rclpy = self._rclpy
            owns = self._owns_rclpy
            self._node = None
            self._pub = None
            self._rclpy = None
            self._float32_cls = None
            self._owns_rclpy = False
        if node is not None:
            try:
                node.destroy_node()
            except Exception:
                pass
        if owns and rclpy is not None:
            try:
                if rclpy.ok():
                    rclpy.shutdown()
            except Exception:
                pass


class TeleopController:
    """The condition protects the entire transition through the last SX write."""

    def __init__(self, ser, *, rate_hz=DEFAULT_RATE_HZ, max_speed=DEFAULT_MAX_SPEED,
                 heartbeat_timeout_s=DEFAULT_HEARTBEAT_TIMEOUT_S, clock=time.monotonic,
                 record_dir=DEFAULT_RECORD_DIR, enable_swd_record=None,
                 radar_link=None, auto_timeout_s=DEFAULT_AUTO_TIMEOUT_S,
                 minor_yaw_pub=None):
        self.ser = ser
        self.rate_hz = rate_hz
        self.max_speed = min(max_speed, 1.0)
        self.heartbeat_timeout_s = heartbeat_timeout_s
        self.auto_timeout_s = auto_timeout_s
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
        self.control_mode = "manual"
        self.active_cmd = "disarmed"
        self.velocity = ZERO
        self.drive_frame = "gimbal"
        self.spin = False
        self.spin_speed = DEFAULT_SPIN_SPEED
        self.firing = False
        self._sf_was_active = False
        self.gimbal = (0.0, 0.0)
        self.gimbal_scan_active = False
        self.held_keys = ""
        self.held_gimbal_keys = ""
        self.auto_velocity = ZERO
        self.auto_flags = SX_FLAG_NONE
        self.auto_scan_yaw_deg_s = 0.0
        self.auto_search_pitch_deg = math.nan
        self.auto_last_cmd_t = 0.0
        self.auto_last_ctrl_t = 0.0
        self.auto_rx_frames = 0
        self.radar_link_requested = radar_link
        self.radar_master = None
        self.radar_pty_path = None
        self.radar_link_path = None
        self.mouse_aim = False
        self.mouse_session = None
        self.mouse_anchor = (0.0, 0.0)
        self.mouse_offset = (0.0, 0.0)
        self.mouse_vel = (0.0, 0.0)
        self.mouse_target = (0.0, 0.0)
        self.mouse_smooth_pos = (0.0, 0.0)
        self.mouse_smooth_vel = (0.0, 0.0)
        self._mouse_smooth_t = None
        self._sp_cancel_pending = False
        self._live_yaw_prev = None
        self._live_yaw_unwrapped = None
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
        self.minor_yaw_rad = None
        self.minor_yaw_frames = 0
        if minor_yaw_pub is not None:
            self.minor_yaw_pub = minor_yaw_pub
        elif not isinstance(ser, MockSerial):
            self.minor_yaw_pub = MinorYawRosPublisher()
        else:
            self.minor_yaw_pub = None
        swd_on = (not isinstance(ser, MockSerial)) if enable_swd_record is None else bool(enable_swd_record)
        self.recorder = TeleopRecorder(record_dir, enable_swd=swd_on)

    def start(self):
        if self.minor_yaw_pub is not None:
            self.minor_yaw_pub.start()
        if self.radar_link_requested:
            master_fd, slave_fd = pty.openpty()
            try:
                configure_pty_slave(slave_fd)
                self.radar_pty_path = os.ttyname(slave_fd)
                self.radar_link_path = install_pty_link(self.radar_link_requested, self.radar_pty_path)
                os.set_blocking(master_fd, False)
                self.radar_master = master_fd
            except BaseException:
                os.close(master_fd)
                raise
            finally:
                os.close(slave_fd)
        with self.changed:
            self._stop()
            targets = [self._sender, self._reader]
            if self.radar_master is not None:
                targets.append(self._radar_reader)
            for target in targets:
                thread = threading.Thread(target=target, name=target.__name__)
                thread.start()
                self.threads.append(thread)

    def close(self):
        with self.changed:
            if self.closed:
                return
            self.closed = True
            self._stop()
        self.recorder.stop()
        for thread in self.threads:
            thread.join()
        remove_pty_link(self.radar_link_path, self.radar_pty_path or "")
        if self.radar_master is not None:
            try:
                os.close(self.radar_master)
            except OSError:
                pass
            self.radar_master = None
        if self.minor_yaw_pub is not None:
            self.minor_yaw_pub.close()
        self.ser.close()

    def _radar_reader(self):
        parser = RadarCommandParser()
        while not self.closed and self.serial_ok and self.radar_master is not None:
            try:
                ready, _, _ = select.select([self.radar_master], [], [], 0.05)
            except (OSError, ValueError):
                break
            if not ready:
                continue
            try:
                chunk = os.read(self.radar_master, 4096)
            except OSError as exc:
                if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                    continue
                if exc.errno == errno.EIO:
                    # Slave side closed; keep PTY alive for next Nav2 session and zero auto cmd.
                    with self.changed:
                        self.auto_velocity = ZERO
                        self.auto_flags = SX_FLAG_NONE
                        self.auto_scan_yaw_deg_s = 0.0
                        self.auto_search_pitch_deg = math.nan
                        self.auto_last_cmd_t = 0.0
                        self.auto_last_ctrl_t = 0.0
                    time.sleep(0.05)
                    continue
                break
            if not chunk:
                continue
            events = parser.feed(chunk)
            if not events:
                continue
            with self.changed:
                now = self.clock()
                for kind, payload in events:
                    self.auto_rx_frames += 1
                    if kind == "radar_cmd":
                        vx, vy, wz, _yaw_deg = payload
                        self.auto_velocity = clamp_velocity(vx, vy, wz, self.max_speed)
                        self.auto_last_cmd_t = now
                    elif kind == "robot_control":
                        flags, _spin, scan_yaw, search_pitch = payload
                        self.auto_flags = int(flags) & 0xFF
                        self.auto_scan_yaw_deg_s = max(
                            -MAX_GIMBAL_YAW_DEG_S, min(MAX_GIMBAL_YAW_DEG_S, float(scan_yaw))
                        )
                        self.auto_search_pitch_deg = float(search_pitch)
                        self.auto_last_ctrl_t = now
                if self.armed and self.control_mode == "auto":
                    self.active_cmd = "auto:nav" if any(self.auto_velocity) else "auto:idle"
                    self._send()
                self.changed.notify_all()

    def _write(self):
        now = self.clock()
        if self.armed and self.control_mode == "auto":
            cmd_fresh = (now - self.auto_last_cmd_t) <= self.auto_timeout_s
            ctrl_fresh = (now - self.auto_last_ctrl_t) <= max(self.auto_timeout_s, 0.5)
            vx, vy, wz = self.auto_velocity if cmd_fresh else ZERO
            if ctrl_fresh:
                flags = self.auto_flags
                yaw_rate = self.auto_scan_yaw_deg_s
                search_pitch = self.auto_search_pitch_deg
            else:
                flags = SX_FLAG_AUTONOMY if cmd_fresh else SX_FLAG_NONE
                yaw_rate = 0.0
                search_pitch = math.nan
            pitch_rate = 0.0
            mouse_active = False
            frame = build_sx_frame(vx, vy, wz, flags, yaw_rate, search_pitch, gimbal_pitch_delta=0.0)
            self.next_tx = now + 1.0 / self.rate_hz
            if self.ser.write(frame) != SX_SIZE:
                raise OSError("short SX write")
            if self._sp_cancel_pending:
                sp_frame = build_sp_rx_frame(0, self.mouse_smooth_pos[0], 0.0, self.mouse_smooth_pos[1], 0.0)
                if self.ser.write(sp_frame) != SP_RX_SIZE:
                    raise OSError("short SP write")
                self._sp_cancel_pending = False
                self._mouse_smooth_t = None
            self.tx_frames += 1
            self.tx_velocity = (vx, vy, wz)
            self.tx_gimbal = (yaw_rate, pitch_rate)
            self.tx_flags = flags
            return

        mouse_active = self.armed and self.mouse_aim
        yaw_rate, pitch_rate = (0.0, 0.0) if (not self.armed or mouse_active) else self.gimbal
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
        if self.armed and self.drive_frame == "chassis":
            flags |= SX_FLAG_CHASSIS_FRAME
        vx, vy, wz = self.velocity
        if self.armed and self.spin:
            flags |= SX_FLAG_SPIN_MODE
            if abs(wz) <= 1e-4:
                wz = self.spin_speed
        frame = build_sx_frame(vx, vy, wz, flags, yaw_rate, math.nan, gimbal_pitch_delta=pitch_rate)
        self.next_tx = self.clock() + 1.0 / self.rate_hz
        if self.ser.write(frame) != SX_SIZE:
            raise OSError("short SX write")
        fire_active = self.armed and self.control_mode == "manual" and self.firing
        if fire_active or self._sf_was_active:
            sf_frame = build_sf_frame(fire_active, fire_active)
            if self.ser.write(sf_frame) != SF_SIZE:
                raise OSError("short SF write")
            self._sf_was_active = fire_active
        if mouse_active:
            now = self.clock()
            dt = 0.0 if self._mouse_smooth_t is None else max(0.0, now - self._mouse_smooth_t)
            self._mouse_smooth_t = now
            if dt <= 1e-6:
                sy, sp = self.mouse_target
                syv, spv = self.mouse_vel
            else:
                # Track unwrapped continuous yaw so fast >180° swipes NEVER wrap backward by 360°.
                sy, syv = step_critically_damped(
                    self.mouse_smooth_pos[0], self.mouse_smooth_vel[0],
                    self.mouse_target[0], dt, wrap=False,
                )
                sp, spv = step_critically_damped(
                    self.mouse_smooth_pos[1], self.mouse_smooth_vel[1],
                    self.mouse_target[1], dt, wrap=False,
                )
                sp = max(MOUSE_PITCH_MIN_DEG, min(MOUSE_PITCH_MAX_DEG, sp))
            self.mouse_smooth_pos = (sy, sp)
            self.mouse_smooth_vel = (syv, spv)
            tx_y = sy
            if self._live_yaw_unwrapped is not None:
                lead = sy - self._live_yaw_unwrapped
                if abs(lead) > MOUSE_MAX_LEAD_DEG:
                    tx_y = self._live_yaw_unwrapped + math.copysign(MOUSE_MAX_LEAD_DEG, lead)
            if dt <= 1e-6:
                tx_yv, tx_pv = syv, spv
            else:
                tx_yv = max(-MOUSE_SP_VEL_FF_CAP_DEG_S, min(MOUSE_SP_VEL_FF_CAP_DEG_S, syv))
                tx_pv = max(-MOUSE_SP_VEL_FF_CAP_DEG_S, min(MOUSE_SP_VEL_FF_CAP_DEG_S, spv))
            sp_frame = build_sp_rx_frame(1, tx_y, tx_yv, sp, tx_pv)
            if self.ser.write(sp_frame) != SP_RX_SIZE:
                raise OSError("short SP write")
            self._sp_cancel_pending = False
        elif self._sp_cancel_pending:
            sp_frame = build_sp_rx_frame(0, self.mouse_smooth_pos[0], 0.0, self.mouse_smooth_pos[1], 0.0)
            if self.ser.write(sp_frame) != SP_RX_SIZE:
                raise OSError("short SP write")
            self._sp_cancel_pending = False
            self._mouse_smooth_t = None
        self.tx_frames += 1
        self.tx_velocity = (vx, vy, wz)
        self.tx_gimbal = (yaw_rate, pitch_rate)
        self.tx_flags = flags
        if self.recorder.active:
            self.recorder.write_row(self.clock(), {
                "armed": int(self.armed),
                "active_cmd": self.active_cmd,
                "drive_frame": self.drive_frame,
                "spin": int(self.spin),
                "spin_speed": self.spin_speed,
                "keys": self.held_keys,
                "gimbal_keys": self.held_gimbal_keys,
                "tx_vx": vx, "tx_vy": vy, "tx_wz": wz,
                "tx_yaw_deg_s": yaw_rate, "tx_pitch_rate": pitch_rate, "tx_flags": flags,
                "mouse_aim": int(self.mouse_aim),
                "mouse_session": "" if self.mouse_session is None else self.mouse_session,
                "mouse_off_yaw": round(self.mouse_offset[0], 3),
                "mouse_off_pitch": round(self.mouse_offset[1], 3),
                "mouse_vel_yaw": round(self.mouse_vel[0], 2),
                "mouse_vel_pitch": round(self.mouse_vel[1], 2),
                "mouse_tgt_yaw": round(self.mouse_target[0], 3) if self.mouse_aim else "",
                "mouse_tgt_pitch": round(self.mouse_target[1], 3) if self.mouse_aim else "",
                "mouse_smooth_yaw": round(self.mouse_smooth_pos[0], 3) if self.mouse_aim else "",
                "mouse_smooth_pitch": round(self.mouse_smooth_pos[1], 3) if self.mouse_aim else "",
                "mouse_smooth_yv": round(self.mouse_smooth_vel[0], 2) if self.mouse_aim else "",
                "mouse_smooth_pv": round(self.mouse_smooth_vel[1], 2) if self.mouse_aim else "",
                "st_cmd_vx": self.telemetry.get("cmd_vx", ""),
                "st_cmd_vy": self.telemetry.get("cmd_vy", ""),
                "st_cmd_wz": self.telemetry.get("cmd_wz", ""),
                "st_real_vx": self.telemetry.get("real_vx", ""),
                "st_real_vy": self.telemetry.get("real_vy", ""),
                "st_real_wz": self.telemetry.get("real_wz", ""),
                "sp_yaw_deg": self.sp_telemetry.get("gimbal_yaw_deg", ""),
                "sp_pitch_deg": self.sp_telemetry.get("gimbal_pitch_deg", ""),
                "sp_yaw_vel": self.sp_telemetry.get("gimbal_yaw_vel_deg_s", ""),
                "sp_pitch_vel": self.sp_telemetry.get("gimbal_pitch_vel_deg_s", ""),
            })

    def _fault(self, exc):
        # Latch the original error until restart, including after a successful stop.
        if self.serial_ok:
            self.serial_error = str(exc)
        self.serial_ok = False

    def _stop(self, reason="disarmed"):
        if self.mouse_aim:
            self._sp_cancel_pending = True
        self.armed = False
        self.control_mode = "manual"
        self.spin = False
        self.firing = False
        self.mouse_aim = False
        self.mouse_session = None
        self.mouse_offset = (0.0, 0.0)
        self.mouse_vel = (0.0, 0.0)
        self.mouse_smooth_vel = (0.0, 0.0)
        self._mouse_smooth_t = None
        self.velocity = ZERO
        self.auto_velocity = ZERO
        self.auto_flags = SX_FLAG_NONE
        self.auto_scan_yaw_deg_s = 0.0
        self.auto_search_pitch_deg = math.nan
        self.gimbal = (0.0, 0.0)
        self.held_keys = ""
        self.held_gimbal_keys = ""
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
        if self.armed and self.control_mode == "manual" and now - self.last_heartbeat > self.heartbeat_timeout_s:
            self.watchdog_tripped = True
            self._stop("watchdog")
        elif self.armed and self.control_mode == "auto":
            if now - self.auto_last_cmd_t > self.auto_timeout_s:
                self.auto_velocity = ZERO
                self.active_cmd = "auto:idle"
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
                if self.armed and self.control_mode == "manual":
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
                    if self.radar_master is not None:
                        safe_write_fd(
                            self.radar_master,
                            build_radar_telem_frame(float(values[0]), float(values[1]), float(values[2])),
                        )
                elif kind == "sp" and isinstance(values, (bytes, bytearray)) and len(values) == SP_TX_SIZE:
                    try:
                        _q, yaw_rad, yaw_vel, pitch_rad, pitch_vel = parse_sp_tx_frame(bytes(values))
                    except ValueError:
                        continue
                    with self.changed:
                        # MCU SP TX applies sp_yaw_sign / sp_pitch_sign on wire; invert back to IMU deg.
                        imu_yaw = math.degrees(yaw_rad) * SP_YAW_SIGN if math.isfinite(yaw_rad) else None
                        imu_pitch = math.degrees(pitch_rad) * SP_PITCH_SIGN if math.isfinite(pitch_rad) else None
                        if imu_yaw is not None:
                            if self._live_yaw_prev is None:
                                self._live_yaw_unwrapped = imu_yaw
                            else:
                                self._live_yaw_unwrapped += wrap_deg(imu_yaw - self._live_yaw_prev)
                            self._live_yaw_prev = imu_yaw
                        self.sp_telemetry = {
                            "gimbal_yaw_deg": imu_yaw,
                            "gimbal_pitch_deg": imu_pitch,
                            "gimbal_yaw_vel_deg_s": math.degrees(yaw_vel) * SP_YAW_SIGN if math.isfinite(yaw_vel) else None,
                            "gimbal_pitch_vel_deg_s": math.degrees(pitch_vel) * SP_PITCH_SIGN if math.isfinite(pitch_vel) else None,
                        }
                        self.sp_frames += 1
                        self.sp_time = self.clock()
                elif kind == "sy":
                    minor_yaw_rad, minor_yaw_valid = values
                    if minor_yaw_valid and math.isfinite(minor_yaw_rad):
                        with self.changed:
                            self.minor_yaw_rad = float(minor_yaw_rad)
                            self.minor_yaw_frames += 1
                        if self.minor_yaw_pub is not None:
                            self.minor_yaw_pub.publish(float(minor_yaw_rad))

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
        frame_req = data.get("drive_frame")
        if frame_req is not None and frame_req not in DRIVE_FRAMES:
            raise ValueError("drive_frame must be 'gimbal' or 'chassis'")
        spin_req = data.get("spin")
        if spin_req is not None and type(spin_req) is not bool:
            raise ValueError("spin must be boolean")
        spin_speed_req = data.get("spin_speed")
        if spin_speed_req is not None:
            spin_speed_req = max(-1.0, min(1.0, number(spin_speed_req)))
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
            if action not in ("arm", "drive", "frame", "spin", "fire", "record", "mode", *STOP_ACTIONS):
                raise ValueError("invalid action")
            mode_req = data.get("control_mode")
            if mode_req is not None and mode_req not in CONTROL_MODES:
                raise ValueError("control_mode must be 'manual' or 'auto'")
            if action in ("record", "mode", "fire"):
                rec_req = data.get("recording") if action == "record" else None
                fire_req = data.get("firing") if action == "fire" else None
                if action == "record" and type(rec_req) is not bool:
                    raise ValueError("recording must be boolean")
                if action == "fire" and type(fire_req) is not bool:
                    raise ValueError("firing must be boolean")
                if action == "mode" and mode_req is None:
                    raise ValueError("control_mode is required for mode action")
                velocity, manual_drive = ZERO, False
                gimbal, manual_gimbal = (0.0, 0.0), False
                mouse_req, mouse_sess, mouse_off, mouse_vel = False, None, (0.0, 0.0), (0.0, 0.0)
                manual = False
            else:
                rec_req = None
                velocity, manual_drive = drive_input(data, self.max_speed)
                gimbal, manual_gimbal = gimbal_input(data)
                mouse_req, mouse_sess, mouse_off, mouse_vel = mouse_input(data)
                if manual_gimbal:
                    mouse_req = False
                manual = manual_drive or manual_gimbal or mouse_req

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
            frame_changed = frame_req is not None and frame_req != self.drive_frame
            if frame_req is not None:
                self.drive_frame = frame_req
            spin_changed = False
            if spin_speed_req is not None and spin_speed_req != self.spin_speed:
                self.spin_speed = spin_speed_req
                spin_changed = True
            if stop or (action == "drive" and self.armed and data.get("armed") is False):
                self._stop("estop" if action == "estop" else "disarmed")
            elif action == "record":
                if rec_req and not self.recorder.active:
                    self.recorder.start(now)
                elif not rec_req and self.recorder.active:
                    self.recorder.stop()
            elif action == "fire":
                if fire_req and (not self.armed or self.control_mode != "manual"):
                    raise Conflict("arm in manual mode before firing")
                if fire_req != self.firing:
                    self.firing = bool(fire_req)
                    self._send()
            elif action == "mode":
                if mode_req == "auto":
                    if not self.serial_ok:
                        raise Conflict("serial fault")
                    self.armed = True
                    self.control_mode = "auto"
                    self.spin = False
                    self.firing = False
                    self.mouse_aim = False
                    self.velocity = ZERO
                    self.auto_velocity = ZERO
                    self.auto_flags = SX_FLAG_NONE
                    self.auto_scan_yaw_deg_s = 0.0
                    self.auto_search_pitch_deg = math.nan
                    self.auto_last_cmd_t = 0.0
                    self.auto_last_ctrl_t = 0.0
                    self.gimbal = (0.0, 0.0)
                    self.pulse_end = None
                    self.watchdog_tripped = False
                    self.active_cmd = "auto:idle"
                    self._send()
                else:
                    self.control_mode = "manual"
                    self.auto_velocity = ZERO
                    self.velocity = ZERO
                    self.gimbal = (0.0, 0.0)
                    self.active_cmd = "idle" if self.armed else "disarmed"
                    self._send()
            elif action == "frame":
                if self.armed and frame_changed:
                    self._send()
            elif action == "spin":
                if not self.armed and spin_req:
                    raise Conflict("arm before enabling spin")
                if spin_req is not None and spin_req != self.spin:
                    self.spin = spin_req
                    spin_changed = True
                if self.armed:
                    self.pulse_end = None
                    self.active_cmd = "spin" if self.spin else "idle"
                    if spin_changed or frame_changed:
                        self._send()
            elif pulse:
                self.control_mode = "manual"
                self.auto_velocity = ZERO
                if self.mouse_aim:
                    self._sp_cancel_pending = True
                    self.mouse_aim = False
                    self.mouse_session = None
                self.spin = False
                self.pulse_end = now + duration
                self.velocity = velocity
                self.gimbal = (0.0, 0.0)
                self.active_cmd = label
                self._send()
            elif action == "arm":
                self.armed = True
                self.spin = False
                self.mouse_aim = False
                self.mouse_session = None
                self.mouse_offset = (0.0, 0.0)
                self.mouse_vel = (0.0, 0.0)
                self.watchdog_tripped = False
                self.pulse_end = None
                self.velocity = ZERO
                self.gimbal = (0.0, 0.0)
                self.active_cmd = "idle"
                self._send()
            elif self.armed and (self.pulse_end is None or manual or data.get("cancel_pulse")):
                if self.control_mode == "auto":
                    if manual:
                        # Any manual WASD/gimbal/mouse input immediately preempts autonomous Nav2.
                        self.control_mode = "manual"
                        self.auto_velocity = ZERO
                    else:
                        # Passive browser heartbeat while in auto mode must not overwrite auto control.
                        self.changed.notify_all()
                        return self._snapshot(now)
                was_pulse = self.pulse_end is not None
                self.pulse_end = None
                if spin_req is not None and spin_req != self.spin:
                    self.spin = spin_req
                    spin_changed = True
                mouse_changed = False
                if mouse_req:
                    new_session = not self.mouse_aim or mouse_sess != self.mouse_session
                    if new_session:
                        y0 = (self._live_yaw_unwrapped if self._live_yaw_unwrapped is not None
                              else self.sp_telemetry.get("gimbal_yaw_deg"))
                        p0 = self.sp_telemetry.get("gimbal_pitch_deg")
                        anchor = (
                            0.0 if y0 is None else float(y0),
                            0.0 if p0 is None else float(p0),
                        )
                        self.mouse_anchor = anchor
                        self.mouse_target = anchor
                        self.mouse_offset = (0.0, 0.0)
                        self.mouse_smooth_pos = anchor
                        self.mouse_smooth_vel = (0.0, 0.0)
                        self._mouse_smooth_t = now
                        self.mouse_session = mouse_sess
                        mouse_changed = True
                    # Incremental delta from cumulative browser offset (packet-loss proof) + anti-backlog clamp
                    # so fast/high-DPI swipes never pile up hundreds of degrees of coasting tail after hand stops.
                    dy_off = mouse_off[0] - self.mouse_offset[0]
                    dp_off = mouse_off[1] - self.mouse_offset[1]
                    new_y = self.mouse_target[0] + dy_off
                    if self._live_yaw_unwrapped is not None:
                        lead = new_y - self._live_yaw_unwrapped
                        if abs(lead) > MOUSE_MAX_LEAD_DEG:
                            new_y = self._live_yaw_unwrapped + math.copysign(MOUSE_MAX_LEAD_DEG, lead)
                    new_p = max(MOUSE_PITCH_MIN_DEG, min(MOUSE_PITCH_MAX_DEG, self.mouse_target[1] + dp_off))
                    new_target = (new_y, new_p)
                    if (not self.mouse_aim or new_target != self.mouse_target or
                            mouse_vel != self.mouse_vel or mouse_off != self.mouse_offset):
                        self.mouse_aim = True
                        self.mouse_offset = mouse_off
                        self.mouse_vel = mouse_vel
                        self.mouse_target = new_target
                        mouse_changed = True
                elif self.mouse_aim:
                    self.mouse_aim = False
                    self.mouse_session = None
                    self.mouse_offset = (0.0, 0.0)
                    self.mouse_vel = (0.0, 0.0)
                    self.mouse_smooth_vel = (0.0, 0.0)
                    self._sp_cancel_pending = True
                    mouse_changed = True
                has_drive = any(velocity)
                has_gimbal = any(gimbal) or self.mouse_aim
                self.active_cmd = ("spin+mouse" if self.spin and self.mouse_aim else
                                   "spin+drive" if self.spin and has_drive else
                                   "spin+gimbal" if self.spin and has_gimbal else
                                   "spin" if self.spin else
                                   "drive+mouse" if has_drive and self.mouse_aim else
                                   "mouse" if self.mouse_aim else
                                   "drive+gimbal" if has_drive and has_gimbal else
                                   "drive" if has_drive else
                                   "gimbal" if has_gimbal else "idle")
                self.held_keys = "+".join(sorted(k.lower() for k in data.get("keys", []))) if isinstance(data.get("keys"), list) else ""
                self.held_gimbal_keys = "+".join(sorted(k.lower() for k in data.get("gimbal_keys", []))) if isinstance(data.get("gimbal_keys"), list) else ""
                if (was_pulse or frame_changed or spin_changed or mouse_changed or
                        velocity != self.velocity or gimbal != self.gimbal):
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
            "armed": self.armed, "control_mode": self.control_mode,
            "radar_link": self.radar_link_path,
            "auto_rx_frames": self.auto_rx_frames,
            "auto_fresh": (now - self.auto_last_cmd_t) <= self.auto_timeout_s if self.auto_last_cmd_t > 0 else False,
            "client": self.client, "sequence": self.sequence,
            "active_cmd": self.active_cmd, "drive_frame": self.drive_frame,
            "spin": self.spin, "spin_speed": self.spin_speed, "firing": self.firing,
            "mouse_aim": self.mouse_aim,
            "mouse_target_yaw_deg": wrap_deg(self.mouse_target[0]) if self.mouse_aim else None,
            "mouse_target_pitch_deg": self.mouse_target[1] if self.mouse_aim else None,
            "recording": self.recorder.active,
            "record_rows": self.recorder.rows,
            "record_duration_s": max(0.0, now - self.recorder.start_t) if self.recorder.active else 0.0,
            "record_swd": self.recorder.swd_active,
            "record_file": self.recorder.last_path.name if self.recorder.last_path else None,
            "pulse_remaining_s": max(0, (self.pulse_end or 0) - now),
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
    parser.add_argument("--radar-link", default=None,
                        help="optional POSIX PTY symlink for Nav2/Odin autonomous bridge (e.g. /tmp/nyush-rm-sentry-radar)")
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
    protocol_version = "HTTP/1.1"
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
    daemon_threads = True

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
                                               heartbeat_timeout_s=args.heartbeat_timeout,
                                               radar_link=getattr(args, "radar_link", None))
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
#rec_bar{margin:10px 0 0;padding:10px 14px;background:#191b1f;border:1px solid var(--line);border-radius:10px}
#rec_btn{padding:9px 16px;font-size:14px;min-width:145px}
#rec_btn.rec_on{background:#b91f2a;border-color:#ff777d;color:#fff}
#rec_info{font:600 13px ui-monospace,monospace;color:var(--muted)}
#keys,#pulses,#gkeys{grid-template-columns:repeat(3,1fr);gap:7px}
.key{font-size:20px}.key small{display:block;margin-top:4px}
.gbtn{font-size:18px;padding:10px 3px}.gbtn small{display:block;margin-top:3px}
.spacer{visibility:hidden}
.active,.active small{background:#e1e5eb;color:#121316}
#presets,#gpresets,#mpresets{grid-template-columns:repeat(4,1fr);gap:6px}
#aimpad{position:relative;height:150px;margin:8px 0 10px;border-radius:9px;border:1px dashed #555c68;
  background:radial-gradient(circle at center,#20252f 0%,#14171d 72%);overflow:hidden;cursor:crosshair;
  user-select:none;touch-action:none}
#aimpad.locked,#aimpad.activepad{border:1px solid var(--ok);box-shadow:0 0 0 1px rgba(121,231,171,.25) inset}
#aimpad::before,#aimpad::after{content:"";position:absolute;background:rgba(255,255,255,.10);pointer-events:none}
#aimpad::before{left:50%;top:0;bottom:0;width:1px}#aimpad::after{top:50%;left:0;right:0;height:1px}
#aim_target,#aim_real{position:absolute;left:50%;top:50%;border-radius:50%;pointer-events:none;transform:translate(-50%,-50%)}
#aim_target{width:12px;height:12px;background:#4fd1ff;box-shadow:0 0 10px #4fd1ff}
#aim_real{width:22px;height:22px;border:2px solid var(--ok);opacity:.85}
#aim_hud{position:absolute;left:10px;top:8px;right:10px;display:flex;justify-content:space-between;
  font:600 12px ui-monospace,monospace;color:var(--muted);pointer-events:none}
#aim_hint{position:absolute;left:0;right:0;bottom:8px;text-align:center;font-size:12px;color:var(--muted);pointer-events:none}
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
<div class="row" id="ctrl_mode_bar" style="margin:10px 0 0;padding:10px 14px;background:#191b1f;border:1px solid var(--line);border-radius:10px">
  <div class="grid" style="flex:1.4;gap:6px">
    <button id="mode_manual" class="active">手动控制 MANUAL (WASD)</button>
    <button id="mode_auto">自主导航 AUTO (Nav2)</button>
  </div>
  <span id="nav_link_info" style="font:600 13px ui-monospace,monospace;color:var(--muted)">Nav2 PTY: OFF</span>
</div>
<div class="row" id="rec_bar"><button id="rec_btn">● 开始录制 (REC)</button><span id="rec_info">未录制 · 数据保存到 logs/teleop_recordings/</span></div>
<div class="row" id="fire_bar" style="margin:10px 0 0;padding:10px 14px;background:#191b1f;border:1px solid var(--line);border-radius:10px">
  <button id="fire_btn" style="flex:1;background:#3a1919;border-color:#7a2e2e" disabled>🔥 长按发射 FIRE (按住按钮或 V 键)</button>
  <span id="fire_info" style="font:600 13px ui-monospace,monospace;color:var(--muted)">待机 · 松开即停</span>
</div>
<main>
<section><div class="row"><h2>Hold to drive (Chassis)</h2><small id="frame_label">GIMBAL FWD</small></div>
<div id="frame_btns" class="grid" style="margin-bottom:10px;gap:6px">
<button id="frame_gimbal" class="active">云台正方向 (Gimbal · F)</button>
<button id="frame_chassis">固定底盘 (Chassis · F)</button>
</div>
<div class="row" style="margin-bottom:8px;gap:6px">
<button id="spin_btn" style="flex:1.4" disabled>小陀螺 SPIN (R): OFF</button>
<div id="spresets" class="grid" style="flex:2;grid-template-columns:repeat(4,1fr);gap:4px"></div>
</div>
<div id="keys" class="grid"></div>
<p>WASD / QE · F 切换参考系 · R 开关小陀螺（底盘旋转，云台锁定世界方向）。Keep zero input ≥500 ms after ARM with RC off.</p>
<div class="row" style="margin-top:14px"><h2>Chassis speed</h2><output id="value"></output></div>
<div id="presets" class="grid"></div>
<input aria-label="Chassis speed" id="speed" type="range" min="0" max="__CAP__" step="any">
<div class="row"><h2>Calibration</h2><output id="countdown"></output></div>
<div id="pulses" class="grid"></div></section>
<section><div class="row"><h2>Aim (Gimbal · Mouse & Keys)</h2><small id="mouse_state">MOUSE OFF</small></div>
<div class="row" style="margin-bottom:6px;gap:6px">
<button id="mouse_btn" style="flex:1.4" disabled>鼠标跟随 (M): OFF</button>
<button id="mouse_lock_btn" style="flex:1.6" disabled>FPS 锁定 360° (点击瞄准区)</button>
</div>
<div id="aimpad" tabindex="0">
  <div id="aim_hud"><span id="aim_mode_lbl">待机</span><span id="aim_delta_lbl">ΔY 0.0° · ΔP 0.0°</span></div>
  <div id="aim_real"></div><div id="aim_target"></div>
  <div id="aim_hint">ARM 后点击此处进入 FPS 锁定（Esc退出），或按 M 开启悬停跟随 / 按住左键拖拽</div>
</div>
<div class="row" style="margin-top:4px"><h2>Mouse sensitivity (°/px)</h2><output id="mvalue"></output></div>
<div id="mpresets" class="grid"></div>
<input aria-label="Mouse sensitivity" id="msens" type="range" min="0.01" max="0.30" step="0.01">
<div id="gkeys" class="grid"></div>
<p>鼠标右移=云台右转，上移=枪口抬头（支持与 WASD / 小陀螺同时使用）。也可用 ↑↓←→ 或 IJKL 微调。</p>
<div class="row" style="margin-top:14px"><h2>Gimbal yaw speed</h2><output id="gvalue"></output></div>
<div id="gpresets" class="grid"></div>
<input aria-label="Gimbal yaw speed" id="gspeed" type="range" min="10" max="240" step="5">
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
let seq = 0, rendered = 0, armed = false, pending = false, controlMode = 'manual', driveFrame = 'gimbal', spinOn = false, spinSpeed = 0.65, recording = false, firingOn = false, lastReply = performance.now();
let mouseFollow = false, mouseLocked = false, mouseDragging = false, mouseSession = 0;
let mouseYawOff = 0, mousePitchOff = 0, mouseYawVel = 0, mousePitchVel = 0;
let mouseAnchorYaw = 0, mouseAnchorPitch = 0, liveYaw = null, livePitch = null;
let lastPtrX = null, lastPtrY = null, lastMoveTs = 0, lastFlushTs = 0, mouseIdleTimer = null, lockIgnoreUntil = 0;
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
  const down = e => { e.preventDefault(); if (!armed) return; setMouseMode(false, false); gheld.add(gk); drive(); };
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
    request('pulse',{vx:x*v, vy:y*v, wz:z*v, duration_s:0.5, label, drive_frame:driveFrame});
  }).disabled = true;
}
const presets = [0.25,0.45,0.70,1.00];
presets.forEach((v,i)=>button('presets',(i+1)+' ('+v.toFixed(2)+')',()=>speed(v)));
function speed(v) {
  $('speed').value = Math.min(cap,v);
  $('value').textContent = Number($('speed').value).toFixed(3);
  if (armed && (held.size || gheld.size || spinOn)) drive();
}
$('speed').oninput = () => speed(Number($('speed').value));
speed(0.45);
const gpresets = [45,90,150,210];
gpresets.forEach(v=>button('gpresets',v+'°/s',()=>gspeed(v)));
function gimbalPitchForYaw(y) {
  return Math.min(0.90, Math.max(0.25, Number((y / 210).toFixed(2))));
}
function gspeed(v) {
  $('gspeed').value = Math.min(240, Math.max(10, v));
  const y = Number($('gspeed').value);
  $('gvalue').textContent = y.toFixed(0)+' °/s · P '+gimbalPitchForYaw(y).toFixed(2);
  if (armed && gheld.size) drive();
}
$('gspeed').oninput = () => gspeed(Number($('gspeed').value));
gspeed(90);
const mpresets = [[0.03,'慢'],[0.06,'中'],[0.10,'快'],[0.18,'极速']];
mpresets.forEach(([v,lbl])=>button('mpresets',lbl+' '+v.toFixed(2),()=>msens(v)));
function msens(v) {
  $('msens').value = Math.min(0.30, Math.max(0.01, v));
  $('mvalue').textContent = Number($('msens').value).toFixed(2)+' °/px';
}
$('msens').oninput = () => msens(Number($('msens').value));
msens(0.06);
function wrapDeg(a) { return ((a + 180) % 360 + 360) % 360 - 180; }
function isMouseActive() { return armed && (mouseFollow || mouseLocked || mouseDragging); }
function updateAimPadVisual() {
  const active = isMouseActive();
  $('mouse_btn').disabled = !armed;
  $('mouse_lock_btn').disabled = !armed;
  $('mouse_btn').classList.toggle('active', armed && mouseFollow);
  $('mouse_lock_btn').classList.toggle('active', armed && mouseLocked);
  $('mouse_btn').textContent = '鼠标跟随 (M): '+(armed && mouseFollow ? 'ON' : 'OFF');
  $('mouse_state').textContent = !armed ? 'DISARMED' :
    mouseLocked ? 'FPS LOCKED' : mouseFollow ? 'HOVER FOLLOW' : mouseDragging ? 'DRAG AIM' : 'MOUSE OFF';
  $('aimpad').classList.toggle('locked', armed && mouseLocked);
  $('aimpad').classList.toggle('activepad', active);
  $('aim_mode_lbl').textContent = !armed ? '未解锁' :
    mouseLocked ? 'FPS 360° 锁定中 (Esc退出)' :
    mouseFollow ? '悬停跟随中 (鼠标移入框内即转)' :
    mouseDragging ? '左键拖拽瞄准中' : '点击锁鼠标 · 按 M 悬停跟随';
  $('aim_delta_lbl').textContent = 'ΔY '+(-mouseYawOff).toFixed(1)+'° · ΔP '+mousePitchOff.toFixed(1)+'°';
  const tx = Math.max(-44, Math.min(44, -mouseYawOff * 1.1));
  const ty = Math.max(-42, Math.min(42, mousePitchOff * 2.2));
  $('aim_target').style.left = (50 + tx)+'%';
  $('aim_target').style.top = (50 + ty)+'%';
  if (active && liveYaw != null && livePitch != null) {
    const ry = wrapDeg(liveYaw - mouseAnchorYaw);
    const rp = livePitch - mouseAnchorPitch;
    $('aim_real').style.left = (50 + Math.max(-44, Math.min(44, -ry * 1.1)))+'%';
    $('aim_real').style.top = (50 + Math.max(-42, Math.min(42, rp * 2.2)))+'%';
  } else {
    $('aim_real').style.left = '50%';
    $('aim_real').style.top = '50%';
  }
}
function startMouseSession() {
  mouseSession += 1;
  mouseYawOff = 0; mousePitchOff = 0;
  mouseYawVel = 0; mousePitchVel = 0;
  mouseAnchorYaw = liveYaw ?? 0;
  mouseAnchorPitch = livePitch ?? 0;
  lastMoveTs = performance.now();
}
function setMouseMode(follow, lockReq=false) {
  if (!armed) { follow = false; lockReq = false; }
  const wasActive = isMouseActive();
  mouseFollow = !!follow;
  if (!follow && !lockReq) {
    mouseDragging = false;
    lastPtrX = null; lastPtrY = null;
    if (document.pointerLockElement === $('aimpad')) document.exitPointerLock?.();
  }
  if (lockReq && armed) {
    try { $('aimpad').requestPointerLock?.(); } catch {}
  }
  const nowActive = isMouseActive();
  if (nowActive && !wasActive) startMouseSession();
  if (!nowActive) {
    mouseYawVel = 0; mousePitchVel = 0;
    if (mouseIdleTimer) { clearTimeout(mouseIdleTimer); mouseIdleTimer = null; }
  }
  updateAimPadVisual();
  if (armed && (nowActive !== wasActive)) drive();
}
function applyMouseDelta(dx, dy) {
  if (!isMouseActive()) return;
  if (!dx && !dy) return;
  const now = performance.now();
  if (now < lockIgnoreUntil) return;
  // Filter browser Pointer Lock cursor-warp spikes (e.g. >140 px in a single event).
  if (Math.abs(dx) > 140 || Math.abs(dy) > 140) return;
  const sens = Number($('msens').value);
  const dt = Math.max(0.010, Math.min(0.12, (now - lastMoveTs) / 1000));
  lastMoveTs = now;
  const dYaw = -dx * sens;   // Mouse RIGHT (dx>0) -> CW -> IMU yaw decreases
  const dPitch = dy * sens;  // Mouse UP (dy<0) -> barrel UP -> IMU pitch decreases
  mouseYawOff += dYaw;
  const minOff = -16.0 - mouseAnchorPitch;
  const maxOff = 11.0 - mouseAnchorPitch;
  mousePitchOff = Math.max(minOff, Math.min(maxOff, mousePitchOff + dPitch));
  const instYv = Math.max(-280, Math.min(280, dYaw / dt));
  const instPv = Math.max(-280, Math.min(280, dPitch / dt));
  mouseYawVel = 0.35 * instYv + 0.65 * mouseYawVel;
  mousePitchVel = 0.35 * instPv + 0.65 * mousePitchVel;
  updateAimPadVisual();
  if (now - lastFlushTs >= 20) {
    lastFlushTs = now;
    drive();
  }
  if (mouseIdleTimer) clearTimeout(mouseIdleTimer);
  mouseIdleTimer = setTimeout(()=>{
    mouseYawVel = 0; mousePitchVel = 0;
    if (isMouseActive()) drive();
  }, 110);
}
$('mouse_btn').onclick = () => setMouseMode(!mouseFollow, false);
$('mouse_lock_btn').onclick = () => {
  if (!armed) return;
  if (mouseLocked) { document.exitPointerLock?.(); return; }
  setMouseMode(mouseFollow, true);
};
document.addEventListener('pointerlockchange', ()=>{
  const wasActive = isMouseActive();
  mouseLocked = document.pointerLockElement === $('aimpad');
  if (mouseLocked) {
    lockIgnoreUntil = performance.now() + 40;
    if (!wasActive && armed) startMouseSession();
  }
  if (!mouseLocked && !mouseFollow && !mouseDragging) {
    mouseYawVel = 0; mousePitchVel = 0;
  }
  updateAimPadVisual();
  if (armed) drive();
});
$('aimpad').addEventListener('pointerdown', e => {
  if (!armed || e.button !== 0) return;
  e.preventDefault();
  if (!mouseLocked) {
    if (!mouseFollow) {
      mouseDragging = true;
      lastPtrX = e.clientX; lastPtrY = e.clientY;
      startMouseSession();
      $('aimpad').setPointerCapture?.(e.pointerId);
      updateAimPadVisual();
      drive();
    }
    try { $('aimpad').requestPointerLock?.(); } catch {}
  }
});
$('aimpad').addEventListener('pointerup', e => {
  if (!mouseDragging) return;
  mouseDragging = false;
  lastPtrX = null; lastPtrY = null;
  mouseYawVel = 0; mousePitchVel = 0;
  updateAimPadVisual();
  if (armed) drive();
});
$('aimpad').addEventListener('pointerenter', e => {
  if (armed && mouseFollow && !mouseLocked) {
    lastPtrX = e.clientX; lastPtrY = e.clientY;
  }
});
$('aimpad').addEventListener('pointerleave', () => {
  if (!mouseLocked && !mouseDragging) {
    lastPtrX = null; lastPtrY = null;
    mouseYawVel = 0; mousePitchVel = 0;
    if (armed && mouseFollow) drive();
  }
});
window.addEventListener('mousemove', e => {
  if (!armed) return;
  if (mouseLocked) {
    applyMouseDelta(e.movementX || 0, e.movementY || 0);
  } else if (mouseDragging || (mouseFollow && e.target === $('aimpad'))) {
    if (lastPtrX != null && lastPtrY != null) {
      applyMouseDelta(e.clientX - lastPtrX, e.clientY - lastPtrY);
    }
    lastPtrX = e.clientX; lastPtrY = e.clientY;
  }
});
updateAimPadVisual();
for (const [name,label] of [['tx','SX TX'],['cmd','ST cmd'],['real','ST real']]) {
  const row = $('rows').insertRow();
  row.innerHTML = '<th>'+label+'</th>'+['vx','vy','wz'].map(k=>'<td id="'+name+'_'+k+'">—</td>').join('');
}
function controls(enabled) {
  armed = enabled;
  if (!armed) {
    held.clear(); gheld.clear(); spinOn = false;
    mouseFollow = false; mouseDragging = false; mouseYawVel = 0; mousePitchVel = 0;
    if (document.pointerLockElement === $('aimpad')) document.exitPointerLock?.();
  }
  renderSpin();
  updateAimPadVisual();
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
const spresets = [[0.45,'慢'],[0.65,'中'],[0.90,'快'],[-0.65,'反']];
spresets.forEach(([v,lbl])=>{
  const b = button('spresets',lbl+' '+v.toFixed(2),()=>setSpinSpeed(v));
  b.dataset.sv = String(v);
});
function renderSpin() {
  $('spin_btn').disabled = !armed;
  $('spin_btn').classList.toggle('active', armed && spinOn);
  $('spin_btn').textContent = '小陀螺 SPIN (R): '+(armed && spinOn ? 'ON ('+spinSpeed.toFixed(2)+')' : 'OFF');
  for (const b of $('spresets').children) {
    b.classList.toggle('active', Math.abs(Number(b.dataset.sv) - spinSpeed) < 0.01);
  }
}
function toggleSpin(next) {
  if (!armed) return;
  spinOn = typeof next === 'boolean' ? next : !spinOn;
  renderSpin();
  request('command', {action:'spin', spin:spinOn, spin_speed:spinSpeed, drive_frame:driveFrame});
}
function setSpinSpeed(v) {
  spinSpeed = v;
  renderSpin();
  if (armed && spinOn) request('command', {action:'spin', spin:true, spin_speed:spinSpeed, drive_frame:driveFrame});
}
$('spin_btn').onclick = () => toggleSpin();
renderSpin();
function renderFrame(f) {
  driveFrame = f === 'chassis' ? 'chassis' : 'gimbal';
  $('frame_gimbal').classList.toggle('active', driveFrame === 'gimbal');
  $('frame_chassis').classList.toggle('active', driveFrame === 'chassis');
  $('frame_label').textContent = driveFrame === 'gimbal' ? 'GIMBAL FWD' : 'CHASSIS FIXED';
  const pfx = driveFrame === 'gimbal' ? 'Gim ' : 'Cha ';
  for (const k of 'wasd') {
    $(k).innerHTML = k.toUpperCase()+'<small>'+pfx+directions[k][0]+'</small>';
  }
}
function setDriveFrame(f) {
  renderFrame(f);
  if (armed) drive();
  else request('command', {action:'frame', drive_frame:driveFrame});
}
$('frame_gimbal').onclick = () => setDriveFrame('gimbal');
$('frame_chassis').onclick = () => setDriveFrame('chassis');
renderFrame('gimbal');
function render(s) {
  // A late state poll must never restart heartbeats after a local stop.
  if (s.drive_frame) renderFrame(s.drive_frame);
  if (s.control_mode) {
    controlMode = s.control_mode;
    $('mode_manual').classList.toggle('active', controlMode === 'manual');
    $('mode_auto').classList.toggle('active', controlMode === 'auto');
  }
  $('mode_auto').disabled = !s.serial_ok || !s.radar_link;
  $('nav_link_info').textContent = s.radar_link
    ? ('Nav2 PTY: '+(s.auto_fresh ? 'LIVE' : 'IDLE')+' ('+(s.auto_rx_frames||0)+' rx)')
    : 'Nav2 PTY: OFF';
  $('nav_link_info').className = s.auto_fresh ? 'ok' : '';
  if (typeof s.spin === 'boolean') spinOn = s.spin;
  if (typeof s.spin_speed === 'number') spinSpeed = s.spin_speed;
  if (typeof s.firing === 'boolean') {
    firingOn = s.firing;
    $('fire_btn').style.background = firingOn ? '#c62828' : '#3a1919';
    $('fire_btn').textContent = firingOn ? '🔥 发射中 FIRING… (松开停止)' : '🔥 长按发射 FIRE (按住按钮或 V 键)';
    $('fire_info').textContent = firingOn ? '发射中 · 摩擦轮 ±7500 / 拨弹 +1000' : '待机 · 松开即停';
    $('fire_info').className = firingOn ? 'bad' : '';
  }
  $('fire_btn').disabled = !(armed && controlMode === 'manual' && s.serial_ok);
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
  if (typeof s.gimbal_yaw_deg === 'number') liveYaw = s.gimbal_yaw_deg;
  if (typeof s.gimbal_pitch_deg === 'number') livePitch = s.gimbal_pitch_deg;
  if (typeof s.recording === 'boolean') {
    recording = s.recording;
    $('rec_btn').classList.toggle('rec_on', recording);
    $('rec_btn').textContent = recording ? '■ 停止录制 (REC)' : '● 开始录制 (REC)';
    if (recording) {
      $('rec_info').textContent = '录制中 '+(s.record_duration_s||0).toFixed(1)+'s · '+(s.record_rows||0)+' 帧'+(s.record_swd ? ' · SWD电机✓' : ' · USB遥测')+' · '+(s.record_file||'');
      $('rec_info').className = 'bad';
    } else if (s.record_file) {
      $('rec_info').textContent = '已保存: logs/teleop_recordings/'+s.record_file+' ('+(s.record_rows||0)+' 帧)';
      $('rec_info').className = 'ok';
    } else {
      $('rec_info').textContent = '未录制 · 数据保存到 logs/teleop_recordings/';
      $('rec_info').className = '';
    }
  }
  updateAimPadVisual();
  $('age').textContent = s.st_age_ms == null ? 'ST —' : 'ST '+Math.round(s.st_age_ms)+' ms';
  $('age').className = s.st_age_ms == null || s.st_age_ms > 250 ? 'warn' : '';
  $('sp_age').textContent = s.sp_age_ms == null ? 'SP —' : 'SP '+Math.round(s.sp_age_ms)+' ms';
  $('sp_age').className = s.sp_age_ms == null || s.sp_age_ms > 250 ? 'warn' : '';
  $('flags').textContent = 'Frame: '+driveFrame.toUpperCase()+' · TX 0x'+s.tx_flags.toString(16).padStart(2,'0')+' · '+s.tx_frames+' frames / ST '+s.st_frames+' / SP '+s.sp_frames;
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
  if ((armed || pending) && controlMode === 'manual') stop('disarm',true);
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
  const mActive = isMouseActive();
  const payload = {
    action:'drive',
    drive_frame:driveFrame,
    spin:spinOn,
    spin_speed:spinSpeed,
    keys:[...held],
    speed:Number($('speed').value),
    gimbal_keys:mActive ? [] : [...gheld],
    gimbal_yaw_speed:gy,
    gimbal_pitch_speed:gimbalPitchForYaw(gy),
    mouse_aim:mActive
  };
  if (mActive) {
    payload.mouse_session = mouseSession;
    payload.mouse_yaw_deg = mouseYawOff;
    payload.mouse_pitch_deg = mousePitchOff;
    payload.mouse_yaw_vel_deg_s = mouseYawVel;
    payload.mouse_pitch_vel_deg_s = mousePitchVel;
  }
  request('command', payload);
}
$('arm').onclick = async () => {
  if (armed) return stop('disarm');
  pending = true;
  rendered = seq+1;
  $('arm').disabled = true;
  await request('command',{action:'arm', drive_frame:driveFrame});
  pending = false;
};
$('stop').onclick = () => stop();
$('mode_manual').onclick = () => request('command', {action:'mode', control_mode:'manual'});
$('mode_auto').onclick = () => request('command', {action:'mode', control_mode:'auto'});
$('rec_btn').onclick = () => request('command', {action:'record', recording:!recording});
function setFiring(on) {
  const next = Boolean(on) && armed && controlMode === 'manual';
  if (next === firingOn && !next) return;
  firingOn = next;
  request('command', {action:'fire', firing:next});
}
const fireBtn = $('fire_btn');
fireBtn.addEventListener('pointerdown', e => {
  if (fireBtn.disabled) return;
  e.preventDefault();
  fireBtn.setPointerCapture?.(e.pointerId);
  setFiring(true);
});
for (const ev of ['pointerup', 'pointercancel', 'lostpointercapture']) {
  fireBtn.addEventListener(ev, () => setFiring(false));
}
window.addEventListener('blur', () => { if (firingOn) setFiring(false); });
document.addEventListener('visibilitychange', () => { if (document.hidden && firingOn) setFiring(false); });
window.addEventListener('keydown', e => {
  if (e.code === 'KeyV' && !e.repeat && !e.ctrlKey && !e.metaKey && !e.altKey) {
    if (armed && controlMode === 'manual') { e.preventDefault(); setFiring(true); }
  }
});
window.addEventListener('keyup', e => {
  if (e.code === 'KeyV' && firingOn) { e.preventDefault(); setFiring(false); }
});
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
    if (armed) { setMouseMode(false, false); gheld.add(gmap[e.code]); drive(); }
    return;
  }
  if (e.code === 'KeyM') {
    e.preventDefault();
    if (armed) setMouseMode(!mouseFollow, false);
    return;
  }
  if (e.code === 'Escape' && isMouseActive()) {
    e.preventDefault();
    setMouseMode(false, false);
    return;
  }
  if (e.code === 'KeyF') {
    e.preventDefault();
    setDriveFrame(driveFrame === 'gimbal' ? 'chassis' : 'gimbal');
    return;
  }
  if (e.code === 'KeyR') {
    e.preventDefault();
    toggleSpin();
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
window.addEventListener('blur',()=>{ if (controlMode === 'manual') stop('disarm',true); });
window.addEventListener('pagehide',()=>{ if (controlMode === 'manual') stop('disarm',true); });
document.addEventListener('visibilitychange',()=>{
  if (document.hidden) {
    if (controlMode === 'manual') stop('disarm',true);
  } else {
    lastReply = performance.now();
    if (!pending) request('state');
  }
});
setInterval(()=>{
  if (!document.hidden && performance.now()-lastReply > 1000) lost();
  if (!pending && !document.hidden) (armed && controlMode === 'manual') ? drive() : request('state');
},__BEAT_MS__);
request('state');
</script>
</html>
"""


if __name__ == "__main__":
    raise SystemExit(main())
