# Navigation and vision over USB CDC

Only `sentry_swerve` enables the bridge. `infantry_standard` ignores SX, requires
RC and keeps Seasky at a nominal 100 Hz.

Only the bridge opens the physical serial
port. Connect an SP (`nyush-rm-vision`) or legacy Seasky client to
`/tmp/nyush-rm-sentry-vision` and a navigation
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

When `enable_sp_vision` is true (`sentry_swerve` default), the firmware accepts
29-byte SP `VisionToGimbal` frames (`mode` 0/1/2, world-frame `yaw/pitch` rad
and `vel/acc` feedforward, CRC16-X25), legacy [18-byte Seasky targets](../protocols/seasky-vision.md),
and 33-byte SX commands on the same stream. The IMU callback attempts one transfer
every 10 ms: until the first valid SX it sends 43-byte SP `GimbalToVision`
quaternion/attitude frames at nominally 100 Hz, and thereafter alternates SP and
ST at nominally 50 Hz each until reset. `infantry_standard` leaves SP disabled
and stays on legacy Seasky. USB busy and control timing can reduce delivered rates.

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
| 0x08 | Chassis-fixed translation frame (+x chassis forward, +y left); omit for default gimbal-forward frame |
| 0x10 | Spin mode without RC (chassis rotates at `wz` or default `0.6`, gimbal holds world heading) |
| 0x20 | Relocalization scan, with chassis disabled without RC unless 0x80 is set |
| 0x40 | Autonomy keepalive required without RC |
| 0x80 | Nav2 yaw, permits simultaneous translation |

Without 0x20 or 0x80 the sentry permits behavior-tree scans.
It rejects scan rates above 240 deg/s in magnitude. The speed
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
steering encoders. Missing or stale feedback gives zero. Unconnected referee
fields remain zero. The reference bridge's
ROS odometry output integrates these values and may fall back to command
values. It has no metric calibration. Keep navigation on independently
validated localization.

### Sentry wiring

Hardware IDs are local to each motor family and bus. Slots are zero-based.
All five GM6020 motors use voltage mode. The red LED count is the feedback
ID minus 0x200; Sentry mutes the offline alarm buzzer globally
(`mute_offline_alarm_buzzer = true`) while retaining the LED fault codes.

| Bus | Motor | Logical ID | Model / hardware ID | Feedback | Command / slot |
|---|---|---:|---|---|---|
| CAN1 | Drive A | 1 | M3508 / 1 | 0x201 | 0x200 / 0 |
| CAN1 | Drive B | 2 | M3508 / 2 | 0x202 | 0x200 / 1 |
| CAN1 | Steer A | 3 | GM6020 / 1 | 0x205 | 0x1FF / 0 |
| CAN1 | Steer B | 4 | GM6020 / 2 | 0x206 | 0x1FF / 1 |
| CAN1 | Big Yaw | 5 | GM6020 / 3 | 0x207 | 0x1FF / 2 |
| CAN2 | Small Yaw | 6 | GM6020 / 1 | 0x205 | 0x1FF / 0 |
| CAN2 | Pitch | 7 | GM6020 / 2 | 0x206 | 0x1FF / 1 |
| CAN2 | Friction Right (+) | 8 | M3508 / 1 | 0x201 | 0x200 / 0 |
| CAN2 | Friction Left (−) | 9 | M3508 / 2 | 0x202 | 0x200 / 1 |
| CAN2 | Loader | 10 | M2006 / 3 | 0x203 | 0x200 / 2 |

### Calibration

**Phase 1 (default)** keeps Small Yaw at zero output. Big Yaw aims independently
and supplies chassis heading. An unplugged Small Yaw still raises the LED offline
alarm (buzzer muted). Refer to `config/robots/sentry_swerve.c` as the single
source of truth for current calibrated steer zeros, Big Yaw forward zero/sign,
Pitch safe/commanded limits, and load-compensation constants.

**Phase 2** requires hand measurement of Small Yaw center, both travel limits
and encoder direction with motor outputs disabled. The 4096 center and ±80°
range are placeholders. Set a symmetric range inside both mechanical stops
and verify both yaw signs before enabling `s_dual_yaw.enabled` in
`config/robots/sentry_swerve.c` and rebuilding (or build with
`-DSENTRY_STAND_TUNE_SMALL_YAW_ONLY` to commission Small Yaw with Big Yaw held
at zero before enabling follow). Small Yaw now aims and Big Yaw follows outside
the 3° deadband. Chassis heading includes both angles. The v3 gimbal monitor
records aiming yaw, pitch, and Big Yaw simultaneously. Missing feedback or
Small Yaw more than 10° past a soft limit stops all three axes. Recovery
requires 100 ms of stable, safe feedback.

When the chassis is enabled and all four motors report feedback, the drives
stay at zero until both steering axes are within 100 ticks of their zeros
for ten consecutive cycles. A 5 s timeout stops all four motors until the chassis is
disabled and re-enabled. CAN disarm or lost feedback requires fresh alignment.
During motion, either steering error above 45° suppresses both drives.

Use `python3 tools/can_calibrate.py --robot sentry_swerve --with-imu --mode watch`
to inspect CAN, IMU and steering in one read-only ST-Link session. Each snapshot
has its own tick and sequence guard. Check the ticks for sampling skew.
