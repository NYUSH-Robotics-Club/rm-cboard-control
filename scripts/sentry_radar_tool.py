#!/usr/bin/env python3
"""Interactive sentry radar mock tool for the bridge radar PTY."""

from __future__ import annotations

import argparse
import math
import struct
import sys
import threading
import time
from dataclasses import dataclass

try:
    import serial
    from serial.tools.list_ports import comports
except ImportError:
    print("pyserial is required.  pip install pyserial", file=sys.stderr)
    sys.exit(1)


RADAR_CMD_HEADER = b"\xA5\x5A"
RADAR_TELEM_HEADER = b"\xA6\x6A"
RADAR_FRAME_SIZE = 19
GAME_STATUS_HEADER = b"\x5C"
ROBOT_STATUS_HEADER = b"\x5D"
GAME_STATUS_FRAME_SIZE = 6
ROBOT_STATUS_FRAME_SIZE = 10

BOLD = "\033[1m"
DIM = "\033[2m"
GREEN = "\033[32m"
CYAN = "\033[36m"
YELLOW = "\033[33m"
RED = "\033[31m"
RESET = "\033[0m"


def crc8(data: bytes) -> int:
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x07) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


def crc16_x25(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0x8408
            else:
                crc >>= 1
    return crc & 0xFFFF


def build_radar_cmd_frame(vx: float, vy: float, wz: float, yaw_deg: float) -> bytes:
    payload = struct.pack("<2s4f", RADAR_CMD_HEADER, vx, vy, wz, yaw_deg)
    return payload + bytes([crc8(payload)])


def parse_radar_telem_frame(frame: bytes) -> tuple[float, float, float, float]:
    if len(frame) != RADAR_FRAME_SIZE or frame[:2] != RADAR_TELEM_HEADER:
        raise ValueError("invalid radar telemetry frame")
    if crc8(frame[:-1]) != frame[-1]:
        raise ValueError("invalid radar telemetry CRC8")
    _, vx, vy, wz, reserved0 = struct.unpack("<2s4f", frame[:-1])
    return vx, vy, wz, reserved0


def parse_game_status_frame(frame: bytes) -> tuple[int, int]:
    if len(frame) != GAME_STATUS_FRAME_SIZE or frame[:1] != GAME_STATUS_HEADER:
        raise ValueError("invalid game-status frame")
    if crc16_x25(frame[:-2]) != struct.unpack("<H", frame[-2:])[0]:
        raise ValueError("invalid game-status CRC16")
    _, game_status, stage_remain_time = struct.unpack("<BBH", frame[:-2])
    return int(game_status), int(stage_remain_time)


def parse_robot_status_frame(frame: bytes) -> tuple[int, int, int, int, int]:
    if len(frame) != ROBOT_STATUS_FRAME_SIZE or frame[:1] != ROBOT_STATUS_HEADER:
        raise ValueError("invalid robot-status frame")
    if crc16_x25(frame[:-2]) != struct.unpack("<H", frame[-2:])[0]:
        raise ValueError("invalid robot-status CRC16")
    _, robot_id, current_hp, shooter_heat, team_color, is_attacked = struct.unpack(
        "<BBHHBB", frame[:-2]
    )
    return (
        int(robot_id),
        int(current_hp),
        int(shooter_heat),
        int(team_color),
        int(is_attacked),
    )


def game_status_name(game_status: int) -> str:
    mapping = {
        0: "NOT_STARTED",
        1: "READY",
        2: "SELF_TEST",
        3: "COUNTDOWN",
        4: "BATTLE",
        5: "SETTLING",
    }
    return mapping.get(game_status, "UNKNOWN")


class RadarStreamParser:
    def __init__(self) -> None:
        self.buffer = bytearray()

    def feed(self, data: bytes) -> list[tuple[str, tuple[object, ...]]]:
        frames: list[tuple[str, tuple[object, ...]]] = []
        if data:
            self.buffer.extend(data)

        while self.buffer:
            if len(self.buffer) >= 2 and self.buffer[0:2] == RADAR_TELEM_HEADER:
                if len(self.buffer) < RADAR_FRAME_SIZE:
                    break

                frame = bytes(self.buffer[:RADAR_FRAME_SIZE])
                try:
                    frames.append(("telem", parse_radar_telem_frame(frame)))
                    del self.buffer[:RADAR_FRAME_SIZE]
                except ValueError:
                    del self.buffer[0]
                continue

            if self.buffer[0:1] == GAME_STATUS_HEADER:
                if len(self.buffer) < GAME_STATUS_FRAME_SIZE:
                    break

                frame = bytes(self.buffer[:GAME_STATUS_FRAME_SIZE])
                try:
                    frames.append(("game_status", parse_game_status_frame(frame)))
                    del self.buffer[:GAME_STATUS_FRAME_SIZE]
                except ValueError:
                    del self.buffer[0]
                continue

            if self.buffer[0:1] == ROBOT_STATUS_HEADER:
                if len(self.buffer) < ROBOT_STATUS_FRAME_SIZE:
                    break

                frame = bytes(self.buffer[:ROBOT_STATUS_FRAME_SIZE])
                try:
                    frames.append(("robot_status", parse_robot_status_frame(frame)))
                    del self.buffer[:ROBOT_STATUS_FRAME_SIZE]
                except ValueError:
                    del self.buffer[0]
                continue

            if self.buffer[0] == RADAR_TELEM_HEADER[0] and len(self.buffer) < 2:
                break

            del self.buffer[0]

        return frames


class RadarTelemetryParser:
    def __init__(self) -> None:
        self.stream = RadarStreamParser()

    def feed(self, data: bytes) -> list[tuple[str, tuple[object, ...]]]:
        return self.stream.feed(data)


def prompt(msg: str, default: str = "") -> str:
    hint = f" {DIM}[{default}]{RESET}" if default else ""
    return input(f"  {msg}{hint}: ").strip() or default


def pick_port() -> str:
    ports = sorted(comports(), key=lambda p: p.device)
    if not ports:
        print(f"  {YELLOW}No serial ports detected.{RESET}")
        return prompt("Enter bridge radar PTY manually", "/dev/pts/1")

    print(f"  {BOLD}Available ports:{RESET}")
    for i, p in enumerate(ports, 1):
        desc = f" {DIM}- {p.description}{RESET}" if p.description and p.description != "n/a" else ""
        print(f"    {CYAN}[{i}]{RESET} {p.device}{desc}")
    print(f"  {DIM}Bridge PTYs like /dev/pts/* usually will not appear here.{RESET}")
    print()

    choice = prompt("Select port number or type path", "1")
    if choice.isdigit():
        idx = int(choice) - 1
        if 0 <= idx < len(ports):
            return ports[idx].device
    return choice


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Interactive radar mock tool for the sentry bridge Radar PTY."
    )
    parser.add_argument("--port", help="Bridge radar PTY, for example /dev/pts/1")
    parser.add_argument("--baud", type=int, default=115200, help="Serial baud rate")
    return parser.parse_args()


@dataclass
class RadarCommandState:
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0
    yaw_deg: float = 0.0
    enabled: bool = False
    rate_hz: float = 20.0
    deadline: float | None = None


class RadarTool:
    def __init__(self, ser: serial.Serial) -> None:
        self.ser = ser
        self.state = RadarCommandState()
        self.running = True
        self.lock = threading.Condition()
        self.parser = RadarTelemetryParser()
        self.last_game_status: tuple[int, int] | None = None
        self.last_robot_status: tuple[int, int, int, int, int] | None = None
        self.sender_thread = threading.Thread(target=self._worker, args=(self.sender_loop,), daemon=True)
        self.reader_thread = threading.Thread(target=self._worker, args=(self.reader_loop,), daemon=True)

    def start(self) -> None:
        self.sender_thread.start()
        self.reader_thread.start()

    def _worker(self, loop) -> None:
        try:
            loop()
        except Exception as exc:
            with self.lock:
                self.running = False
                self.stop_command()
            print(f"Radar link failed: {exc}", file=sys.stderr)

    def stop(self) -> None:
        with self.lock:
            self.running = False
            self.stop_command()
        self.sender_thread.join(timeout=0.5)
        self.reader_thread.join(timeout=0.5)

    def sender_loop(self) -> None:
        # Serialize writes with stop_command so no old frame can follow a stop.
        with self.lock:
            while self.running:
                state = self.state
                if not state.enabled:
                    self.lock.wait()
                    continue
                if state.deadline is not None and time.monotonic() >= state.deadline:
                    self.stop_command()
                    continue
                self.ser.write(build_radar_cmd_frame(state.vx, state.vy, state.wz, state.yaw_deg))
                self.ser.flush()
                delay = 1.0 / state.rate_hz
                if state.deadline is not None:
                    delay = min(delay, state.deadline - time.monotonic())
                self.lock.wait(max(0.0, delay))

    def reader_loop(self) -> None:
        while self.running:
            chunk = self.ser.read(max(self.ser.in_waiting, 1))
            if not chunk:
                continue
            for kind, payload in self.parser.feed(chunk):
                if kind == "telem":
                    vx, vy, wz, reserved0 = payload
                    print(
                        f"\n  {GREEN}<-[telem]{RESET} "
                        f"vx={float(vx):+.3f} vy={float(vy):+.3f} "
                        f"wz={float(wz):+.3f} reserved={float(reserved0):+.3f}"
                    )
                elif kind == "game_status":
                    game_status, stage_remain_time = (
                        int(payload[0]),
                        int(payload[1]),
                    )
                    self.last_game_status = (game_status, stage_remain_time)
                    print(
                        f"\n  {CYAN}<-[game]{RESET} "
                        f"status={game_status}({game_status_name(game_status)}) "
                        f"raw=0x{game_status:02X} "
                        f"stage_remain={stage_remain_time}s"
                    )
                elif kind == "robot_status":
                    robot_id, current_hp, shooter_heat, team_color, is_attacked = (
                        int(payload[0]),
                        int(payload[1]),
                        int(payload[2]),
                        int(payload[3]),
                        int(payload[4]),
                    )
                    current = (
                        robot_id,
                        current_hp,
                        shooter_heat,
                        team_color,
                        is_attacked,
                    )
                    if current != self.last_robot_status:
                        self.last_robot_status = current
                        team = "blue" if team_color else "red"
                        print(
                            f"\n  {YELLOW}<-[robot]{RESET} "
                            f"id={robot_id} hp={current_hp} heat={shooter_heat} "
                            f"team={team} attacked={is_attacked}"
                        )

    def set_command(self, vx: float, vy: float, wz: float, yaw_deg: float = 0.0,
                    *, duration_s: float | None = None) -> None:
        with self.lock:
            if not self.running:
                return
            self.state.deadline = None if duration_s is None else time.monotonic() + duration_s
            self.state.vx = vx
            self.state.vy = vy
            self.state.wz = wz
            self.state.yaw_deg = yaw_deg
            self.state.enabled = True
            self.lock.notify_all()

    def set_rate(self, rate_hz: float) -> None:
        with self.lock:
            self.state.rate_hz = max(1.0, rate_hz)
            self.lock.notify_all()

    def stop_command(self) -> None:
        with self.lock:
            self.state = RadarCommandState(rate_hz=self.state.rate_hz)
            self.lock.notify_all()
            try:
                self.ser.write(build_radar_cmd_frame(0.0, 0.0, 0.0, 0.0))
                self.ser.flush()
            except OSError as exc:
                self.running = False
                print(f"Stop frame failed: {exc}", file=sys.stderr)

    def print_state(self) -> None:
        with self.lock:
            state = self.state
            enabled = state.enabled
        print(
            f"  state: enabled={enabled} "
            f"vx={state.vx:+.3f} vy={state.vy:+.3f} wz={state.wz:+.3f} "
            f"yaw_deg={state.yaw_deg:+.3f} rate={state.rate_hz:.1f}Hz"
        )


def print_help() -> None:
    print(f"  {BOLD}Commands{RESET}")
    print(f"    {CYAN}set vx vy wz [yaw_deg]{RESET}  start sending; vx>0 forward, vy>0 left (radar/yaw frame)")
    print(f"    {CYAN}stop{RESET}                     stop sending commands")
    print(f"    {CYAN}rate hz{RESET}                  set send frequency, default 20")
    print(f"    {CYAN}state{RESET}                    show current command state")
    print(f"    {CYAN}pulse vx vy wz sec{RESET}       send one command for a short duration")
    print(f"    {CYAN}help{RESET}                     show this help")
    print(f"    {CYAN}quit{RESET}                     exit")


def parse_float(text: str) -> float:
    value = float(text)
    if not math.isfinite(value) or abs(value) > 3.4028234663852886e38:
        raise ValueError("value must fit a finite float32")
    return value


def main() -> None:
    args = parse_args()

    print()
    print(f"  {BOLD}╔════════════════════════════════════════════════╗{RESET}")
    print(f"  {BOLD}║   Sentry Radar Tool - bridge telemetry         ║{RESET}")
    print(f"  {BOLD}╚════════════════════════════════════════════════╝{RESET}")
    print()

    port = args.port or pick_port()
    if not port:
        return

    baud = args.baud
    try:
        ser = serial.Serial(port, baud, timeout=0.1)
    except serial.SerialException as exc:
        print(f"\n  {RED}Failed to open {port}: {exc}{RESET}\n")
        return

    with ser:
        tool = RadarTool(ser)
        try:
            tool.start()
            print(f"\n  {GREEN}Opened {port} @ {baud}{RESET}")
            print(f"  {DIM}Connect this to the bridge Radar PTY. Telemetry prints asynchronously.{RESET}")
            print_help()
            while tool.running:
                raw = prompt(f"\n  {BOLD}>{RESET}")
                if not raw:
                    continue
                parts = raw.split()
                cmd = parts[0].lower()
                try:
                    if cmd == "set" and len(parts) in (4, 5):
                        yaw_deg = parse_float(parts[4]) if len(parts) == 5 else 0.0
                        tool.set_command(
                            parse_float(parts[1]),
                            parse_float(parts[2]),
                            parse_float(parts[3]),
                            yaw_deg,
                        )
                        tool.print_state()
                    elif cmd == "stop" and len(parts) == 1:
                        tool.stop_command()
                        tool.print_state()
                    elif cmd == "rate" and len(parts) == 2:
                        tool.set_rate(parse_float(parts[1]))
                        tool.print_state()
                    elif cmd == "state" and len(parts) == 1:
                        tool.print_state()
                    elif cmd == "pulse" and len(parts) == 5:
                        vx, vy, wz, duration_s = map(parse_float, parts[1:])
                        if duration_s <= 0:
                            raise ValueError("pulse duration must be positive")
                        tool.set_command(vx, vy, wz, duration_s=duration_s)
                        tool.print_state()
                    elif cmd in ("help", "?"):
                        print_help()
                    elif cmd in ("quit", "exit", "q"):
                        break
                    else:
                        tool.stop_command()
                        print(f"  {RED}Unknown command.{RESET}")
                        print_help()
                except ValueError as exc:
                    tool.stop_command()
                    print(f"  {RED}Invalid input: {exc}{RESET}")
        finally:
            tool.stop()
    print(f"\n  {DIM}Port closed. Bye!{RESET}")


if __name__ == "__main__":
    try:
        main()
    except (KeyboardInterrupt, EOFError):
        print(f"\n  {DIM}Interrupted. Bye!{RESET}")
