/*
 * Receives decoded input messages, asks CommandRouter for one command set, and
 * publishes it. Mode policy stays in command_router.c; no motor is driven here.
 */
#include "cmd_controller.h"
#include "command_router.h"
#include "logger.h"
#include "message_center.h"
#include "bsp_can.h"
#include "motor_service.h"
#include "robot_config.h"
#include "bsp_time.h"
#include "vision_comm.h"
#include <math.h>
#include <string.h>

static CommandRouterInput s_input;
typedef struct {
    bool heading_valid;
    float relative_deg;
    uint32_t feedback_ms;
    bool speed_valid;
    float speed_rpm;
    int8_t speed_ccw_sign;
} YawHeadingSnapshot;
static YawHeadingSnapshot s_big_yaw_heading;
static CommandRouterOutput s_output;
static CommandRouter s_router;
static bool s_initialized = false;
static bool s_remote_updated;
static bool s_remote_seen;
static uint32_t s_last_remote_ms;
static bool s_neutral_seen;
static bool s_neutral_from_rc;
static uint32_t s_neutral_since_ms;
static bool s_autonomous_route_active;
static bool s_chassis_hold_valid;
static float s_chassis_hold_yaw_deg;
static bool s_minor_yaw_valid;
static float s_minor_yaw_rad;
/* 派发上下文独占；计数是已交付消息，不是UART接收帧数。 */
static uint32_t s_rc_sequence, s_rc_dispatch_ms, s_route_sequence;

_Static_assert(sizeof(GimbalCmd) <= MC_MAX_PAYLOAD, "gimbal command exceeds message slot");

#define REMOTE_LOSS_TIMEOUT_MS (200U)

static float normalize_angle_180(float angle_deg) {
    while (angle_deg > 180.0f) angle_deg -= 360.0f;
    while (angle_deg < -180.0f) angle_deg += 360.0f;
    return angle_deg;
}

/* 仅 DJI GM6020 提供此处需要的单圈刻度和转子 RPM。 */
static bool yaw_snapshot(MotorRole_e role, MotorSnapshot *snapshot) {
    uint8_t ids[2];
    if (MotorService_FindByRole(role, ids, 2U) != 1U) return false;
    const MotorConfig_t *motor = MotorService_GetConfig(ids[0]);
    return motor && motor->vendor == MOTOR_VENDOR_DJI && motor->type == MOTOR_TYPE_GM6020 &&
        MotorService_GetSnapshot(ids[0], snapshot) == ROBOT_STATUS_OK &&
        snapshot->initialized && snapshot->feedback_valid &&
        isfinite(snapshot->position) && snapshot->position >= 0.0f && snapshot->position < 8192.0f;
}

static void update_yaw_heading(void) {
    const RobotConfig_t *robot = RobotConfig_Get();
    const ChassisFollowConfig *follow = robot ? robot->chassis_follow : NULL;
    s_input.encoder_follow = follow != NULL;
    s_input.yaw_heading_valid = false;
    s_input.yaw_speed_valid = false;
    s_minor_yaw_valid = false;
    s_minor_yaw_rad = 0.0f;
    memset(&s_big_yaw_heading, 0, sizeof(s_big_yaw_heading));
    if (!follow || follow->yaw_forward_ticks >= 8192U ||
        (follow->yaw_ccw_sign != 1 && follow->yaw_ccw_sign != -1)) return;

    MotorSnapshot snapshot;
    if (!yaw_snapshot(MOTOR_ROLE_GIMBAL_YAW, &snapshot)) return;
    float ticks = snapshot.position - (float)follow->yaw_forward_ticks;
    if (ticks > 4096.0f) ticks -= 8192.0f;
    if (ticks < -4096.0f) ticks += 8192.0f;
    float big_relative_deg = ticks * (360.0f / 8192.0f) * follow->yaw_ccw_sign;
    /* 保留纯大 Yaw 航向供 Nav2/SX 使用（Odin1 固连于大 Yaw，不受小 Yaw 偏转影响）。 */
    s_big_yaw_heading.heading_valid = true;
    s_big_yaw_heading.relative_deg = big_relative_deg;
    s_big_yaw_heading.feedback_ms = snapshot.feedback_timestamp_ms;
    s_big_yaw_heading.speed_valid = isfinite(snapshot.speed);
    s_big_yaw_heading.speed_rpm = snapshot.speed;
    s_big_yaw_heading.speed_ccw_sign = follow->yaw_ccw_sign;

    s_input.yaw_relative_deg = big_relative_deg;
    s_input.yaw_feedback_ms = snapshot.feedback_timestamp_ms;
    s_input.yaw_speed_rpm = snapshot.speed;
    s_input.yaw_speed_ccw_sign = follow->yaw_ccw_sign;
    const DualYawConfig *dy = robot->dual_yaw;
    if (dy && dy->enabled) {
        MotorSnapshot minor;
        if (dy->minor_center_ticks >= 8192U ||
            (dy->minor_ccw_sign != 1 && dy->minor_ccw_sign != -1) ||
            !isfinite(dy->minor_chassis_offset_deg) ||
            !isfinite(dy->minor_telemetry_offset_deg) ||
            !isfinite(snapshot.speed) || !yaw_snapshot(MOTOR_ROLE_GIMBAL_YAW_MINOR, &minor) ||
            !isfinite(minor.speed)) return;
        float offset = remainderf(minor.position - dy->minor_center_ticks, 8192.0f);
        float minor_deg = offset * (360.0f / 8192.0f) * dy->minor_ccw_sign;
        float minor_telemetry_deg = normalize_angle_180(minor_deg + dy->minor_telemetry_offset_deg);
        float minor_chassis_deg = normalize_angle_180(minor_deg + dy->minor_chassis_offset_deg);
        s_minor_yaw_rad = minor_telemetry_deg * 0.0174532925f;
        s_minor_yaw_valid = isfinite(s_minor_yaw_rad);
        /* yaw_relative_deg 为底盘相对小 Yaw（枪口）的逆时针角；小 yaw 逆时针转时底盘相对角减小。 */
        s_input.yaw_relative_deg = normalize_angle_180(s_input.yaw_relative_deg - minor_chassis_deg);
        /* 合成航向的有效期取决于较旧的反馈，毫秒计数可回绕。 */
        if ((int32_t)(minor.feedback_timestamp_ms - snapshot.feedback_timestamp_ms) < 0)
            s_input.yaw_feedback_ms = minor.feedback_timestamp_ms;
        s_input.yaw_speed_rpm = snapshot.speed * follow->yaw_ccw_sign - minor.speed * dy->minor_ccw_sign;
        s_input.yaw_speed_ccw_sign = 1;
    }
    s_input.yaw_heading_valid = true;
    s_input.yaw_speed_valid = true;
}

/* 将路由输入切换为纯大 Yaw 参考系（供 SX/Nav2 云台系平移与小陀螺平移使用）。 */
static void apply_big_yaw_heading(CommandRouterInput *dst) {
    dst->yaw_heading_valid = s_big_yaw_heading.heading_valid;
    dst->yaw_relative_deg = s_big_yaw_heading.relative_deg;
    dst->yaw_feedback_ms = s_big_yaw_heading.feedback_ms;
    dst->yaw_speed_valid = s_big_yaw_heading.speed_valid;
    dst->yaw_speed_rpm = s_big_yaw_heading.speed_rpm;
    dst->yaw_speed_ccw_sign = s_big_yaw_heading.speed_ccw_sign;
}

static void on_rc_update(const MsgEvent *event, void *user_data) {
    (void)user_data;
    if (event->size == sizeof(s_input.remote)) {
        memcpy(&s_input.remote, event->data, sizeof(s_input.remote));
        ++s_rc_sequence;
        s_rc_dispatch_ms = BspTime_NowMs();
        s_remote_updated = true;
    }
}

static void on_imu_update(const MsgEvent *event, void *user_data) {
    (void)user_data;
    if (event->size == sizeof(s_input.sensor)) {
        memcpy(&s_input.sensor, event->data, sizeof(s_input.sensor));
    }
}

static void on_vision_update(const MsgEvent *event, void *user_data) {
    (void)user_data;
    if (event->size == sizeof(s_input.vision)) {
        memcpy(&s_input.vision, event->data, sizeof(s_input.vision));
        s_input.vision_updated = true;
    }
}

void CmdController_Init(void) {
    if (s_initialized) {
        return;
    }

    /* 连续输入和命令只需最新值，独立于 CAN 逐条事件队列；容量不足时不启动控制。 */
    const MsgTopic inputs[] = {TOPIC_RC_UPDATE, TOPIC_IMU_UPDATE, TOPIC_VISION_TARGET};
    const MsgTopic commands[] = {TOPIC_CHASSIS_CMD, TOPIC_SHOOT_CMD, TOPIC_GIMBAL_CMD};
    for (size_t i = 0U; i < sizeof(inputs) / sizeof(inputs[0]); ++i) {
        if (MsgCenter_UseLatest(inputs[i], MC_LATEST_STATE) != 0) return;
    }
    for (size_t i = 0U; i < sizeof(commands) / sizeof(commands[0]); ++i) {
        if (MsgCenter_UseLatest(commands[i], MC_LATEST_CONTROL) != 0) return;
    }

    memset(&s_input, 0, sizeof(s_input));
    memset(&s_big_yaw_heading, 0, sizeof(s_big_yaw_heading));
    memset(&s_output, 0, sizeof(s_output));
    s_remote_updated = false;
    s_remote_seen = false;
    s_last_remote_ms = 0U;
    s_autonomous_route_active = false;
    s_chassis_hold_valid = false;
    s_chassis_hold_yaw_deg = 0.0f;
    s_minor_yaw_valid = false;
    s_minor_yaw_rad = 0.0f;
    s_rc_sequence = s_rc_dispatch_ms = s_route_sequence = 0U;
    CommandRouter_Init(&s_router);

    (void)MsgCenter_Subscribe(TOPIC_RC_UPDATE, on_rc_update, NULL);
    (void)MsgCenter_Subscribe(TOPIC_IMU_UPDATE, on_imu_update, NULL);
    (void)MsgCenter_Subscribe(TOPIC_VISION_TARGET, on_vision_update, NULL);
    s_initialized = true;
}

enum {
    SX_SCAN_VALID = 0x01U,
    SX_STOP_SCAN = 0x02U,
    SX_SCAN_ENABLED = 0x04U,
    SX_CHASSIS_FRAME = 0x08U, /* 1: 平移按固定底盘 FLU 坐标系执行；0: 默认按云台正方向旋转到底盘系。 */
    SX_SPIN_MODE = 0x10U,     /* 1: 无 RC 自主模式下启用小陀螺（底盘自转 + 云台世界航向锁定）。 */
    SX_RELOCALIZE = 0x20U,
    SX_AUTONOMY = 0x40U,
    SX_NAV_YAW = 0x80U
};

/* Only a fresh SX with armed outputs reaches this point. Without a live RC
 * the router has already replaced stale switches and sticks with neutral. */
static void apply_navigation(const RobotConfig_t *robot, const SentryBridgeCommand *cmd,
                             const CommandRouterInput *input, uint32_t now_ms) {
    const NavBridgeConfig *nav = robot->nav_bridge;
    const RemoteChannels *rc = &input->remote.rc;
    uint8_t flags = cmd->control_flags;
    bool manual_chassis = rc->ch[2] < -3 || rc->ch[2] > 3 ||
                          rc->ch[3] < -3 || rc->ch[3] > 3 ||
                          rc->ch[4] < -15 || rc->ch[4] > 15;
    bool localization_only = (flags & SX_RELOCALIZE) && !(flags & SX_NAV_YAW);
    bool stationary = fabsf(cmd->vx) < 1e-4f && fabsf(cmd->vy) < 1e-4f && fabsf(cmd->wz) < 1e-4f;
    if (s_output.spin_mode && !s_input.remote_online) {
        /* 无 RC 的 SX 小陀螺：默认复用 CommandRouter 已含 20ms 转速超前预测的云台系平移，
         * 仅覆写自转速度 wz；显式置 SX_CHASSIS_FRAME 时改为底盘固定系平移。 */
        float spin_wz = (isfinite(cmd->wz) && fabsf(cmd->wz) > 0.05f && fabsf(cmd->wz) <= 1.0f)
                            ? cmd->wz
                            : 0.6f;
        ChassisCmd chassis = s_output.chassis;
        chassis.wz = spin_wz;
        chassis.spin_mode = true;
        chassis.enabled = true;
        bool has_trans = fabsf(cmd->vx) >= 1e-4f || fabsf(cmd->vy) >= 1e-4f;
        bool chassis_frame = (flags & SX_CHASSIS_FRAME) != 0U;
        if (!has_trans) {
            chassis.vx = 0.0f;
            chassis.vy = 0.0f;
        } else if (fabsf(cmd->vx) > 1.0f || fabsf(cmd->vy) > 1.0f ||
                   cmd->vx * cmd->vx + cmd->vy * cmd->vy > 1.0001f) {
            chassis.vx = 0.0f;
            chassis.vy = 0.0f;
        } else if (chassis_frame) {
            chassis.vx = cmd->vx;
            chassis.vy = cmd->vy;
        } else if (!input->yaw_heading_valid || !isfinite(input->yaw_relative_deg) ||
                   (uint32_t)(now_ms - input->yaw_feedback_ms) > 20U) {
            chassis.vx = 0.0f;
            chassis.vy = 0.0f;
        }
        s_output.chassis = chassis;
    } else if (!stationary && !manual_chassis && (s_input.remote_online || !localization_only)) {
        /* Invalid navigation must also cancel an RC spin request. */
        ChassisCmd chassis = {0};
        bool chassis_frame = (flags & SX_CHASSIS_FRAME) != 0U;
        if (fabsf(cmd->wz) <= 1.0f && fabsf(cmd->vx) <= 1.0f && fabsf(cmd->vy) <= 1.0f &&
            cmd->vx * cmd->vx + cmd->vy * cmd->vy <= 1.0001f) {
            if (chassis_frame) {
                chassis.vx = cmd->vx;
                chassis.vy = cmd->vy;
                chassis.wz = cmd->wz;
                chassis.enabled = true;
            } else if (CommandRouter_GimbalToChassis(input, now_ms, cmd->vx, cmd->vy,
                                                      &chassis.vx, &chassis.vy)) {
                chassis.wz = cmd->wz;
                chassis.enabled = true;
            }
        }
        s_output.chassis = chassis;
    }

    /* Manual gimbal input, a vision target and spin/exit hold own yaw first. */
    bool pitch_manual = rc->ch[1] < -3 || rc->ch[1] > 3;
    if (!pitch_manual && !s_output.gimbal.vision_valid &&
        isfinite(cmd->gimbal_pitch_delta) &&
        fabsf(cmd->gimbal_pitch_delta) <= 1.0f &&
        fabsf(cmd->gimbal_pitch_delta) > 1e-4f) {
        s_output.gimbal.pitch_rate = cmd->gimbal_pitch_delta;
    }

    bool scan_allowed = (flags & (SX_RELOCALIZE | SX_NAV_YAW))
        ? nav->allow_reloc_scan : nav->allow_bt_scan;
    float rate = cmd->scan_yaw_rate_deg_s;
    if (!scan_allowed || (flags & (SX_SCAN_VALID | SX_STOP_SCAN | SX_SCAN_ENABLED)) !=
                         (SX_SCAN_VALID | SX_SCAN_ENABLED) ||
        s_output.spin_mode || s_output.gimbal.vision_valid || s_output.gimbal.yaw_rate_memo > 0.5f ||
        rc->ch[0] < -3 || rc->ch[0] > 3 || rc->ch[1] < -3 || rc->ch[1] > 3 ||
        !isfinite(nav->max_scan_yaw_rate_deg_s) || nav->max_scan_yaw_rate_deg_s <= 0 ||
        !isfinite(rate) || fabsf(rate) > nav->max_scan_yaw_rate_deg_s) return;

    uint8_t ids[2];
    MotorRole_e role = robot->dual_yaw && robot->dual_yaw->enabled ?
        MOTOR_ROLE_GIMBAL_YAW_MINOR : MOTOR_ROLE_GIMBAL_YAW;
    if (MotorService_FindByRole(role, ids, 2U) != 1U) return;
    const MotorConfig_t *yaw = MotorService_GetConfig(ids[0]);
    const YawControlConfig *cfg = yaw ? yaw->yaw_control : NULL;
    if (!cfg || cfg->manual_rate_deg_s <= 0 || cfg->manual_stick_gain <= 0) return;
    float full_rate = cfg->manual_rate_deg_s * cfg->manual_stick_gain;
    if (!isfinite(full_rate) || full_rate < nav->max_scan_yaw_rate_deg_s) return;
    s_output.gimbal.yaw_rate = rate / full_rate;
    s_output.gimbal.yaw_speed_cap_rpm = fabsf(rate) / 6.0f;
}

/* 双舵轮平移防甩尾闭环：用顶部 IMU 减去双 Yaw 关节角/转速得到底盘真实世界航向与角速度，
 * 在无手动旋转请求且非小陀螺平移时输出小幅反向 wz 抵抗换向冲击、打滑与两轮阻力不均。
 * 舵轮转向+车体响应约有 60ms 相位滞后，kd 过大会在 ~4Hz 激发自激振荡，故保持低阻尼与温和限幅。 */
static void apply_chassis_heading_hold(const RobotConfig_t *robot, uint32_t now_ms) {
    const float rad_to_deg = 57.2957795f;
    const float kp_wz_per_deg = 0.012f;
    const float kd_wz_per_deg_s = 0.0010f;
    const float max_corr_wz = 0.22f;

    if (!robot || robot->chassis_type != CHASSIS_TYPE_SWERVE ||
        !s_output.chassis.enabled || s_output.chassis.spin_mode ||
        fabsf(s_output.chassis.wz) >= 1e-3f ||
        hypotf(s_output.chassis.vx, s_output.chassis.vy) < 0.08f) {
        s_chassis_hold_valid = false;
        return;
    }
    bool imu_fresh = s_input.sensor.imu_valid &&
        isfinite(s_input.sensor.yaw_total_angle) &&
        isfinite(s_input.sensor.g_gz_cal) &&
        (uint32_t)(now_ms - s_input.sensor.imu_timestamp_ms) <= 50U;
    bool yaw_fresh = s_input.yaw_heading_valid && s_input.yaw_speed_valid &&
        isfinite(s_input.yaw_relative_deg) && isfinite(s_input.yaw_speed_rpm) &&
        (uint32_t)(now_ms - s_input.yaw_feedback_ms) <= 50U;
    if (!imu_fresh || !yaw_fresh) {
        s_chassis_hold_valid = false;
        return;
    }
    /* yaw_relative_deg = 底盘相对云台逆时针角，故 底盘世界角 = 云台IMU角 + yaw_relative_deg。 */
    float chassis_yaw_deg = normalize_angle_180(
        s_input.sensor.yaw_total_angle + s_input.yaw_relative_deg);
    float chassis_wz_deg_s = s_input.sensor.g_gz_cal * rad_to_deg +
        s_input.yaw_speed_rpm * (float)s_input.yaw_speed_ccw_sign * 6.0f;
    if (!s_chassis_hold_valid) {
        s_chassis_hold_yaw_deg = chassis_yaw_deg;
        s_chassis_hold_valid = true;
        return;
    }
    float err_deg = normalize_angle_180(s_chassis_hold_yaw_deg - chassis_yaw_deg);
    if (fabsf(err_deg) < 1.0f && fabsf(chassis_wz_deg_s) < 5.0f) return;
    float wz_corr = kp_wz_per_deg * err_deg - kd_wz_per_deg_s * chassis_wz_deg_s;
    if (!isfinite(wz_corr)) return;
    s_output.chassis.wz = fmaxf(-max_corr_wz, fminf(wz_corr, max_corr_wz));
}

void CmdController_Task(uint32_t current_tick) {
    if (!s_initialized) {
        return;
    }
    /* Optional modules may submit CAN after the cycle-start timestamp.
     * Use the current HAL/BSP clock so mailbox ages cannot underflow. */
    BspCan_Service(BspTime_NowMs());

    if (s_remote_updated) {
        s_remote_updated = false;
        s_remote_seen = true;
        s_last_remote_ms = current_tick;
    }
    s_input.remote_online = s_remote_seen &&
        (uint32_t)(current_tick - s_last_remote_ms) <= REMOTE_LOSS_TIMEOUT_MS;

    bool remote_online = s_input.remote_online;
    const RobotConfig_t *robot = RobotConfig_Get();
    const NavBridgeConfig *nav = robot ? robot->nav_bridge : NULL;
    SentryBridgeCommand sentry_command = {0};
    bool sentry_online = nav && nav->enabled && VisionComm_GetSentryCommand(&sentry_command);
    bool autonomous = sentry_online && nav->allow_autonomy_without_rc &&
        (sentry_command.control_flags & SX_AUTONOMY) != 0U;
    SentryBridgeFireCommand fire_command = {0};
    bool fire_online = nav && nav->enabled && VisionComm_GetSentryFireCommand(&fire_command);
    bool fire_requested = fire_online && (fire_command.friction_enabled || fire_command.feed_enabled);
    /* Latch the pre-cycle arm state: recovery must still publish one disabled
     * cycle even if TryArm succeeds below. */
    bool outputs_armed_for_cycle = BspCan_OutputsArmed();
    if (!outputs_armed_for_cycle) {
        bool neutral = remote_online && BspCan_RecoveryReady(current_tick) &&
            switch_is_down(s_input.remote.rc.s[0]) && switch_is_down(s_input.remote.rc.s[1]);
        if (remote_online) {
            for (unsigned i = 0U; i < 5U; ++i) {
                if (s_input.remote.rc.ch[i] < -3 || s_input.remote.rc.ch[i] > 3) neutral = false;
            }
        }
        /* Odin can arm after the same stable CAN interval without an RC.
         * Require a fresh dedicated bridge keepalive and zero chassis speed. */
        if (!remote_online && autonomous && BspCan_RecoveryReady(current_tick) &&
            isfinite(sentry_command.vx) && isfinite(sentry_command.vy) &&
            isfinite(sentry_command.wz) &&
            fabsf(sentry_command.vx) < 0.001f &&
            fabsf(sentry_command.vy) < 0.001f &&
            fabsf(sentry_command.wz) < 0.001f &&
            fabsf(sentry_command.gimbal_pitch_delta) < 0.001f &&
            (sentry_command.control_flags & SX_SPIN_MODE) == 0U &&
            !fire_requested &&
            ((sentry_command.control_flags & SX_SCAN_ENABLED) == 0U ||
             (isfinite(sentry_command.scan_yaw_rate_deg_s) &&
              fabsf(sentry_command.scan_yaw_rate_deg_s) < 0.001f))) neutral = true;
        if (!neutral) s_neutral_seen = false;
        /* Changing authority restarts the full neutral interval. */
        else if (!s_neutral_seen || s_neutral_from_rc != remote_online) {
            s_neutral_from_rc = remote_online;
            s_neutral_seen = true;
            s_neutral_since_ms = current_tick;
        } else if ((uint32_t)(current_tick - s_neutral_since_ms) >= 500U) {
            (void)BspCan_TryArm(current_tick);
            s_neutral_seen = false;
        }
    } else {
        s_neutral_seen = false;
    }

    update_yaw_heading();
    CommandRouterInput route_input = s_input;
    if (!remote_online && autonomous) {
        if (!s_autonomous_route_active) CommandRouter_Init(&s_router);
        s_autonomous_route_active = true;
        /* Give the router neutral operator controls. Stale RC switches must
         * not activate spin or the shooter when autonomous control takes over. */
        memset(&route_input.remote, 0, sizeof(route_input.remote));
        route_input.remote.rc.s[0] = RC_SW_DOWN;
        bool sx_spin = (sentry_command.control_flags & SX_SPIN_MODE) != 0U &&
                       (sentry_command.control_flags & (SX_RELOCALIZE | SX_NAV_YAW)) == 0U;
        route_input.remote.rc.s[1] = sx_spin ? RC_SW_UP : RC_SW_DOWN;
        if (sx_spin && (sentry_command.control_flags & SX_CHASSIS_FRAME) == 0U &&
            isfinite(sentry_command.vx) && isfinite(sentry_command.vy) &&
            fabsf(sentry_command.vx) <= 1.0f && fabsf(sentry_command.vy) <= 1.0f &&
            sentry_command.vx * sentry_command.vx + sentry_command.vy * sentry_command.vy <= 1.0001f) {
            /* 小陀螺下将云台系平移送入 CommandRouter，自动复用 20ms 转速超前预测，
             * 且使用纯大 Yaw 参考系以对齐大 Yaw 上的 Odin1。 */
            apply_big_yaw_heading(&route_input);
            route_input.remote.rc.ch[3] = (int16_t)lroundf(sentry_command.vx * 660.0f);
            route_input.remote.rc.ch[2] = (int16_t)lroundf(-sentry_command.vy * 660.0f);
        }
        if (sx_spin &&
            (sentry_command.control_flags & (SX_SCAN_VALID | SX_STOP_SCAN | SX_SCAN_ENABLED)) ==
                (SX_SCAN_VALID | SX_SCAN_ENABLED) &&
            isfinite(sentry_command.scan_yaw_rate_deg_s) &&
            fabsf(sentry_command.scan_yaw_rate_deg_s) <= nav->max_scan_yaw_rate_deg_s) {
            /* 小陀螺期间允许用网页/SX yaw 扫描率平移世界锁定角（SPIN_GIMBAL_YAW_ADJ = 120 deg/s）。 */
            float norm = fmaxf(-1.0f, fminf(sentry_command.scan_yaw_rate_deg_s / 120.0f, 1.0f));
            route_input.remote.rc.ch[0] = (int16_t)(-norm * 660.0f);
        }
    } else s_autonomous_route_active = false;
    route_input.remote_online = outputs_armed_for_cycle &&
                                (remote_online || autonomous);
    RobotStatus route_status = CommandRouter_Route(&s_router,
                                                    &route_input,
                                                    current_tick,
                                                    &s_output);
    if (route_status != ROBOT_STATUS_OK &&
        route_status != ROBOT_STATUS_NOT_READY) {
        return;
    }
    s_input.vision_updated = false;
    if (!remote_online) {
        /* 无 RC 时默认禁能发射；仅在自主授权且已解锁时接受新鲜 SF 长按发射帧。 */
        s_output.shooter = (ShootCmd){0};
        s_router.shooter_down_seen = false;
        if (autonomous && outputs_armed_for_cycle && fire_online) {
            s_output.shooter.friction_enabled = fire_command.friction_enabled;
            s_output.shooter.feed_enabled = fire_command.feed_enabled;
        }
    }

    if (sentry_online && route_input.remote_online) {
        CommandRouterInput nav_input = route_input;
        apply_big_yaw_heading(&nav_input);
        apply_navigation(robot, &sentry_command, &nav_input, current_tick);
    }

    apply_chassis_heading_hold(robot, current_tick);

    if (nav && nav->enabled) {
        VisionComm_SetSentryCommandTelemetry(s_output.chassis.vx, s_output.chassis.vy,
                                              s_output.chassis.wz);
        VisionComm_SetSentryMinorYaw(s_minor_yaw_rad, s_minor_yaw_valid);
    }

    /* 把本次路由实际使用的输入随结果发送，避免与下一条RC消息错配。 */
    s_output.gimbal.trace = (GimbalCommandTrace){
        .flags = GIMBAL_TRACE_PRESENT |
            (s_remote_seen ? GIMBAL_TRACE_RC_SEEN : 0U) |
            (remote_online ? GIMBAL_TRACE_RC_ONLINE : 0U) |
            (BspCan_OutputsArmed() ? GIMBAL_TRACE_OUTPUTS_ARMED : 0U) |
            (s_output.gimbal.vision_valid ? GIMBAL_TRACE_VISION_REQUESTED : 0U) |
            (s_output.gimbal.yaw_rate_memo > 0.5f ? GIMBAL_TRACE_SPIN_REQUESTED : 0U),
        .rc_sequence = s_rc_sequence,
        .rc_dispatch_ms = s_rc_dispatch_ms,
        .route_sequence = ++s_route_sequence,
        .route_ms = current_tick,
        .rc_ch0 = s_input.remote.rc.ch[0],
    };

    float yaw_error_deg =
        s_output.spin_hold_yaw_deg - s_input.sensor.yaw_total_angle;
    float yaw_world = normalize_angle_180(s_input.sensor.yaw_total_angle);
    float chassis_world = normalize_angle_180(s_input.sensor.c_yaw);
    float yaw_to_chassis = normalize_angle_180(yaw_world - chassis_world);
    LOG_CSV(LOG_TAG_CMD, "%u,%u,%u,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f",
            (unsigned int)(s_output.spin_mode ? 1U : 0U),
            (unsigned int)((uint8_t)s_input.remote.rc.s[0]),
            (unsigned int)((uint8_t)s_input.remote.rc.s[1]),
            s_input.sensor.c_yaw,
            s_input.sensor.yaw_total_angle,
            s_output.spin_hold_yaw_deg,
            yaw_error_deg,
            yaw_world,
            chassis_world,
            yaw_to_chassis,
            s_output.gimbal.yaw_rate,
            s_output.chassis.vx,
            s_output.chassis.vy,
            s_output.chassis.wz);

    (void)MsgCenter_Publish(TOPIC_CHASSIS_CMD,
                            &s_output.chassis,
                            sizeof(s_output.chassis));
    (void)MsgCenter_Publish(TOPIC_SHOOT_CMD,
                            &s_output.shooter,
                            sizeof(s_output.shooter));
    (void)MsgCenter_Publish(TOPIC_GIMBAL_CMD,
                            &s_output.gimbal,
                            sizeof(s_output.gimbal));
}
