# Navigation and vision over USB CDC

Only `sentry_swerve` enables the bridge. `infantry_standard` ignores SX, requires
RC and keeps Seasky at a nominal 100 Hz.

Only the bridge opens the physical serial
port. Connect a Seasky client to `/tmp/nyush-rm-sentry-vision` and a navigation
sender to `/tmp/nyush-rm-sentry-radar`. The radar PTY accepts legacy 19-byte
A5 5A velocity and 16-byte A3 control frames. The interactive radar tool
sends velocity frames. A separate sender must supply the autonomy flags.

```sh
python3 -m pip install pyserial
python3 scripts/sentry_bridge.py --self-test
python3 scripts/sentry_bridge.py --port /dev/ttyACM0
# In a separate terminal
python3 scripts/sentry_radar_tool.py --port /tmp/nyush-rm-sentry-radar
```

The firmware accepts [18-byte Seasky targets](../protocols/seasky-vision.md)
and SX commands on the same stream. The firmware does not decode SP vision
frames. The IMU callback attempts one transfer every 10 ms. Until the first
valid SX it sends only 22-byte Seasky gyro frames. Thereafter it alternates
Seasky and ST at nominally 50 Hz each until reset, even after SX control expires.
USB busy and control timing can reduce delivered rates.

## Commands

SX has 33 bytes. Floats are little-endian IEEE-754 binary32, flags are one byte.
Both SX and ST end in little-endian CRC16 over all preceding bytes, initialized
to 0xFFFF with reflected polynomial 0x8408 and no final XOR.

```text
SX vx vy wz gimbal_yaw_delta gimbal_pitch_delta control_flags scan_yaw_rate_deg_s search_pitch_deg crc16
```

Use normalized translation in the gimbal frame (+x forward, +y left, vector
length at most 1) and normalized chassis rotation in [-1, 1]. The board rotates
translation into chassis axes using the calibrated yaw encoder. Missing or
older-than-20-ms yaw feedback disables the override. The delta and search
pitch fields are reserved. Only search pitch may be NaN.

| Flag | Meaning |
|---|---|
| 0x01 and 0x04 | Both required for a yaw scan |
| 0x02 | Stop scan |
| 0x20 | Relocalization scan, with chassis disabled without RC unless 0x80 is set |
| 0x40 | Autonomy keepalive required without RC |
| 0x80 | Nav2 yaw, permits simultaneous translation |

Without 0x20 or 0x80 the sentry permits behavior-tree scans.
It rejects scan rates above 120 deg/s in magnitude. The speed
reference is capped at the requested magnitude divided by six in RPM.
Manual gimbal sticks, vision, spin hold and exit braking take priority.

Manual chassis sticks and dial take priority over navigation. The latest
valid SX expires after 250 ms. Without RC, keep 0x40 fresh and request zero
chassis speed for 500 ms to re-arm after CAN recovery. The arming cycle
remains disabled. A stationary SX leaves chassis control unchanged. The chassis
stays disabled without RC or with neutral sticks outside spin mode. Active RC
spin and manual commands keep priority. The shooter stays disabled without RC.

## Feedback and calibration

ST has 39 bytes. The first six values are floats. Remaining fields before
the CRC are unsigned bytes except for the three indicated 16-bit values.

```text
ST cmd_vx cmd_vy cmd_wz real_vx real_vy real_wz robot_status game_status
stage_remain_time:u16 robot_id current_hp:u16 shooter_heat:u16 team_color is_attacked crc16
```

Command values reflect the routed chassis command before wheel saturation.
Sentry real values estimate normalized body motion from rotor RPM and
steering encoders. Missing or stale feedback gives zero. Unconnected referee fields remain zero. The reference bridge's
ROS odometry output integrates these values and may fall back to command
values. It has no metric calibration. Keep navigation on independently
validated localization.

The sentry profile pairs CAN1 drive IDs 4/3 with steer IDs 5/6 at 1084/6530
ticks. Confirm yaw forward 5736 and sign +1, steering zeros, wheel directions
and pitch limits 2775–3981 on the bench. First enabled control with all four
feedback events aligns steering with zero drive for ten consecutive cycles
within 100 ticks. A 5 s timeout stops all four motors until the chassis is
disabled and re-enabled. CAN disarm or lost feedback requires fresh alignment.
During motion, either steering error above 45° suppresses both drives.

Use `python3 tools/can_calibrate.py --robot sentry_swerve --with-imu --mode watch`
to inspect CAN, IMU and steering in one read-only ST-Link session. Each snapshot
has its own tick and sequence guard. Check the ticks for sampling skew.
