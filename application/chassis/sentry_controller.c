/* 双舵轮控制。模块顺序由车型指定，反馈和 PID 状态由控制任务独占。 */
#include "chassis_controller.h"
#include "sentry_monitor.h"
#include <stdatomic.h>
#include "bsp_can.h"
#include "bsp_time.h"
#include "chassis_strategy.h"
#include "control_messages.h"
#include "message_center.h"
#include "motor_driver.h"
#include "motor_service.h"
#include "robot_config.h"
#include "vision_comm.h"
#include <math.h>
#include <string.h>

#define MOTOR_FEEDBACK_TIMEOUT_MS 100U
#define TICKS_PER_DEG (8192.0f / 360.0f)
#define RAD_PER_TICK (6.28318530718f / 8192.0f)
#define CHASSIS_BRAKE_STOP_RPM 80.0f    /* M3508 转子 80 RPM (~2 cm/s) 视为停稳，避免齿轮间隙低速抽搐 */
#define CHASSIS_BRAKE_SETTLE_MS 40U     /* 两轮停稳持续 40 ms 后撤力，避免静止憋压发热 */
#define CHASSIS_BRAKE_MAX_MS 1500U      /* 主动制动超时兜底，防异常打滑长时间大电流 */
#define CHASSIS_BRAKE_KP_SCALE 0.50f    /* 柔和纯比例阻尼制动（6 counts/RPM），防急刹抱死与回弹 */
#define CHASSIS_BRAKE_CURRENT_MAX 6000.0f /* 限制最大制动力矩，避免轮胎打滑或车体点头回弹 */

typedef struct {
    bool started;
    bool complete;
    bool fault;
    uint32_t start_ms;
    uint16_t stable_cycles;
} SentrySteerAlign;

volatile SentryMonitorSnapshot g_sentry_monitor;
static SentrySteerAlign s_align;
static ChassisCmd s_last_cmd;
static ChassisController s_ctrl;
static const SwerveChassisConfig *s_swerve;
static const MotorConfig_t *s_drive[SWERVE_MODULE_COUNT];
static const MotorConfig_t *s_steer[SWERVE_MODULE_COUNT];
static float s_max_rpm;
static bool s_config_valid;
static bool s_braking;
static bool s_brake_settled_seen;
static uint32_t s_brake_start_ms;
static uint32_t s_brake_settled_since_ms;
static float s_brake_hold_steer[SWERVE_MODULE_COUNT];

static bool init_pid(PID_Controller *pid, const PIDParams_t *p)
{
    if (!isfinite(p->kp) || !isfinite(p->ki) || !isfinite(p->kd) ||
        !isfinite(p->integral_max) || p->integral_max < 0 ||
        !(p->output_max > 0 && p->output_max <= INT16_MAX)) return false;
    PID_Init(pid, p->kp, p->ki, p->kd, p->output_max, p->integral_max);
    return true;
}

static bool valid_motor(const MotorConfig_t *m, MotorRole_e role, MotorType_e type)
{
    return m && m->vendor == MOTOR_VENDOR_DJI && m->role == role && m->type == type &&
           m->control_mode == MOTOR_CONTROL_APPLICATION &&
           (m->direction == 1 || m->direction == -1) &&
           MotorDriver_GetCommandLimit(m->motor_id) > 0;
}

void ChassisController_Init(ChassisController *c)
{
    s_config_valid = false;
    if (!c) return;
    memset(c, 0, sizeof(*c));
    s_align = (SentrySteerAlign){0};
    s_last_cmd = (ChassisCmd){0};
    s_braking = false;
    s_brake_settled_seen = false;
    const RobotConfig_t *robot = RobotConfig_Get();
    s_swerve = robot ? robot->swerve : NULL;
    if (!s_swerve || robot->chassis_type != CHASSIS_TYPE_SWERVE ||
        robot->chassis_motor_count != 2U * SWERVE_MODULE_COUNT) return;

    s_max_rpm = s_swerve->drive_max_rpm;
    ChassisKinematicsInput input = {.swerve = s_swerve, .max_drive_speed = s_max_rpm};
    ChassisKinematicsOutput output;
    if (SwerveChassisStrategy_Get()->compute(&input, &output) != ROBOT_STATUS_OK) return;
    for (unsigned i = 0; i < SWERVE_MODULE_COUNT; ++i) {
        const SwerveModuleConfig *m = &s_swerve->modules[i];
        const MotorConfig_t *d = MotorService_GetConfig(m->drive_motor_id);
        const MotorConfig_t *s = MotorService_GetConfig(m->steer_motor_id);
        if (!valid_motor(d, MOTOR_ROLE_CHASSIS_DRIVE, MOTOR_TYPE_M3508) ||
            !valid_motor(s, MOTOR_ROLE_CHASSIS_STEER, MOTOR_TYPE_GM6020) ||
            d->motor_id != m->drive_motor_id || s->motor_id != m->steer_motor_id ||
            s->direction != 1 || s->protocol.dji.gm6020_mode != GM6020_COMMAND_VOLTAGE ||
            s->limits.gm6020.initial_angle != m->steer_init_ticks ||
            !(d->limits.m3508.speed_limit > 0 && d->limits.m3508.speed_limit <= INT16_MAX) ||
            !init_pid(&c->speed_pids[i], &d->pid_outer) ||
            !init_pid(&c->steer_pids[i], &s->pid_outer) ||
            !init_pid(&c->steer_speed_pids[i], &s->pid_inner)) return;
        if (d->pid_inner.output_max != 0) {
            if (!init_pid(&c->current_pids[i], &d->pid_inner)) return;
            c->current_loop_enabled[i] = true;
        }
        s_max_rpm = fminf(s_max_rpm, d->limits.m3508.speed_limit);
        s_drive[i] = d;
        s_steer[i] = s;
    }
    s_config_valid = true;
}

static void reset_drive(ChassisController *c, unsigned i)
{
    PID_Reset(&c->speed_pids[i]);
    c->speed_pids[i].target = 0.0f;
    PID_Reset(&c->current_pids[i]);
    c->output_currents[i] = 0;
    c->target_speeds[i] = 0;
}

static void publish_monitor(const ChassisController *c, uint32_t now, const float *errors, bool gated)
{
    volatile SentryMonitorSnapshot *m = &g_sentry_monitor;
    ++m->seq;
    atomic_thread_fence(memory_order_seq_cst);
    m->magic = 0x53454E4DU;
    m->version = 1U;
    m->size_bytes = sizeof(*m);
    m->tick_ms = now;
    for (unsigned i = 0; i < SWERVE_MODULE_COUNT; ++i) {
        m->steer_target_ticks[i] = (uint16_t)c->steer_target_angles[i];
        m->steer_error_deg[i] = errors ? errors[i] / TICKS_PER_DEG : 0.0f;
        m->steer_voltage[i] = c->steer_output_currents[i];
        m->drive_target_rpm[i] = (int16_t)c->speed_pids[i].target;
    }
    m->align_state = s_align.fault ? 3U : s_align.complete ? 2U : s_align.started ? 1U : 0U;
    m->running = c->running;
    m->drive_gated = gated;
    m->outputs_armed = BspCan_OutputsArmed();
    atomic_thread_fence(memory_order_seq_cst);
    ++m->seq;
}

void ChassisController_Stop(ChassisController *c)
{
    if (!c) return;
    c->running = false;
    s_braking = false;
    s_brake_settled_seen = false;
    /* A feedback gap or CAN disarm invalidates alignment but cannot clear a
     * timeout latch while the command is still enabled. */
    bool fault = s_align.fault && s_last_cmd.enabled;
    s_align = (SentrySteerAlign){.fault = fault};
    for (unsigned i = 0; i < SWERVE_MODULE_COUNT; ++i) {
        reset_drive(c, i);
        PID_Reset(&c->steer_pids[i]);
        PID_Reset(&c->steer_speed_pids[i]);
        c->steer_output_currents[i] = 0;
        c->steer_target_angles[i] = 0;
    }
    /* A broken module map must never redirect a stop to the gimbal. */
    const RobotConfig_t *robot = RobotConfig_Get();
    unsigned count = robot && robot->motor_configs ? robot->total_motor_count : 0;
    for (unsigned i = 0; i < count; ++i) {
        const MotorConfig_t *m = &robot->motor_configs[i];
        if (m->role == MOTOR_ROLE_CHASSIS_DRIVE || m->role == MOTOR_ROLE_CHASSIS_STEER)
            (void)MotorService_CommandCurrent(m->motor_id, 0);
    }
    publish_monitor(c, BspTime_NowMs(), NULL, fault);
}

static bool compute_targets(const ChassisController *c, const ChassisCmd *cmd,
                            ChassisKinematicsOutput *out)
{
    ChassisKinematicsInput in = {
        .vx = cmd->vx, .vy = cmd->vy, .wz = cmd->wz,
        .spin_mode = cmd->spin_mode, .swerve = s_swerve, .max_drive_speed = s_max_rpm
    };
    for (unsigned i = 0; i < SWERVE_MODULE_COUNT; ++i) {
        in.steer_current_ticks[i] = c->steer_feedbacks[i].angle;
        in.steer_feedback_valid[i] = c->steer_feedback_seen[i];
    }
    return SwerveChassisStrategy_Get()->compute(&in, out) == ROBOT_STATUS_OK;
}

void ChassisController_Update(ChassisController *c, SensorData *sensor)
{
    (void)sensor;
    if (!c) return;
    c->running = false;
    if (!s_config_valid || !s_last_cmd.enabled) return;
    ChassisKinematicsOutput out;
    if (!compute_targets(c, &s_last_cmd, &out)) return;
    for (unsigned i = 0; i < SWERVE_MODULE_COUNT; ++i) {
        c->target_speeds[i] = out.drive_speed[i] * s_drive[i]->direction;
        c->steer_target_angles[i] = out.steer_angle[i];
    }
    c->running = true;
}

static bool feedback_ready(const ChassisController *c, uint32_t now)
{
    float rpm[SWERVE_MODULE_COUNT], ticks[SWERVE_MODULE_COUNT];
    for (unsigned i = 0; i < SWERVE_MODULE_COUNT; ++i) {
        if (!c->feedback_seen[i] || !c->steer_feedback_seen[i] ||
            now - c->motor_feedbacks[i].last_update_time > MOTOR_FEEDBACK_TIMEOUT_MS ||
            now - c->steer_feedbacks[i].last_update_time > MOTOR_FEEDBACK_TIMEOUT_MS)
            return false;
        rpm[i] = c->motor_feedbacks[i].speed * s_drive[i]->direction;
        ticks[i] = c->steer_feedbacks[i].angle;
    }
    float x, y, z;
    if (!SwerveChassis_EstimateBodyVelocity(s_swerve, rpm, ticks, &x, &y, &z)) return false;
    VisionComm_SetSentryMeasuredVelocity(x, y, z);
    return true;
}

static void align_steer(ChassisController *c, uint32_t now)
{
    if (s_align.complete || s_align.fault) return;
    if (!s_align.started) {
        s_align.started = true;
        s_align.start_ms = now;
    }
    /* Align directly to the active command's shortest-path steer targets rather
     * than pulling both modules back to steer_init_ticks after every stop. */
    bool stable = true;
    for (unsigned i = 0; i < SWERVE_MODULE_COUNT; ++i) {
        float error = remainderf(c->steer_target_angles[i] - c->steer_feedbacks[i].angle, 8192.0f);
        if (fabsf(error) > s_swerve->steer_alignment_threshold_ticks) stable = false;
        c->target_speeds[i] = 0;
    }
    s_align.stable_cycles = stable ? s_align.stable_cycles + 1U : 0U;
    if (now - s_align.start_ms >= s_swerve->steer_alignment_timeout_ms)
        s_align.fault = true;
    else
        s_align.complete = s_align.stable_cycles >= s_swerve->steer_alignment_stable_cycles;
}

static float clamp(float value, float limit)
{
    return fmaxf(-limit, fminf(value, limit));
}

/* 在线松手主动制动：锁住当前舵向，对驱动轮施加无积分纯比例反接制动，
 * 两轮停稳持续 CHASSIS_BRAKE_SETTLE_MS 或超时后返回 false，由调用方切零电流。 */
static bool apply_active_brake(ChassisController *c, uint32_t now)
{
    bool moving = false;
    for (unsigned i = 0; i < SWERVE_MODULE_COUNT; ++i) {
        if (fabsf((float)c->motor_feedbacks[i].speed) > CHASSIS_BRAKE_STOP_RPM) {
            moving = true;
        }
    }
    if (!s_braking) {
        if (!moving) return false;
        /* 按零速指令锁定共同舵向，避免把松手瞬间的两轮偏差固化到制动目标。 */
        ChassisKinematicsOutput hold;
        if (!compute_targets(c, &(ChassisCmd){0}, &hold)) return false;
        s_braking = true;
        s_brake_start_ms = now;
        s_brake_settled_seen = false;
        for (unsigned i = 0; i < SWERVE_MODULE_COUNT; ++i) {
            reset_drive(c, i);
            s_brake_hold_steer[i] = hold.steer_angle[i];
        }
    }
    if ((uint32_t)(now - s_brake_start_ms) >= CHASSIS_BRAKE_MAX_MS) {
        return false;
    }
    if (!moving) {
        if (!s_brake_settled_seen) {
            s_brake_settled_seen = true;
            s_brake_settled_since_ms = now;
        } else if ((uint32_t)(now - s_brake_settled_since_ms) >= CHASSIS_BRAKE_SETTLE_MS) {
            return false;
        }
    } else {
        s_brake_settled_seen = false;
    }

    float errors[SWERVE_MODULE_COUNT];
    for (unsigned i = 0; i < SWERVE_MODULE_COUNT; ++i) {
        uint8_t drive = s_drive[i]->motor_id, steer = s_steer[i]->motor_id;
        Motor_Feedback *d = &c->motor_feedbacks[i], *s = &c->steer_feedbacks[i];
        if (fabsf((float)d->speed) <= CHASSIS_BRAKE_STOP_RPM) {
            reset_drive(c, i);
        } else {
            float brake_kp = c->speed_pids[i].Kp * CHASSIS_BRAKE_KP_SCALE;
            float brake_limit = fminf(c->speed_pids[i].output_max, CHASSIS_BRAKE_CURRENT_MAX);
            float current = clamp(-brake_kp * (float)d->speed, brake_limit);
            if (c->current_loop_enabled[i]) {
                current = PID_Calculate(&c->current_pids[i], current, d->current);
            }
            c->speed_pids[i].target = 0.0f;
            c->target_speeds[i] = 0.0f;
            c->output_currents[i] = (int16_t)clamp(current, MotorDriver_GetCommandLimit(drive));
        }

        c->steer_target_angles[i] = s_brake_hold_steer[i];
        errors[i] = remainderf(c->steer_target_angles[i] - s->angle, 8192.0f);
        float error = errors[i];
        float rpm = 0.0f;
        if (fabsf(error) <= s_swerve->steer_deadband_deg * TICKS_PER_DEG) {
            PID_Reset(&c->steer_pids[i]);
        } else {
            error = clamp(error, s_swerve->steer_max_delta_deg * TICKS_PER_DEG);
            rpm = PID_Calculate(&c->steer_pids[i], 0.0f, -error);
            rpm = clamp(rpm, s_swerve->steer_speed_limit_rpm);
        }
        float voltage = PID_Calculate(&c->steer_speed_pids[i], rpm, s->speed);
        c->steer_output_currents[i] = (int16_t)clamp(voltage, MotorDriver_GetCommandLimit(steer));
        if (MotorService_CommandConfigured(drive, 0.0f, c->output_currents[i]) != ROBOT_STATUS_OK ||
            MotorService_CommandConfigured(steer, c->steer_target_angles[i], c->steer_output_currents[i]) != ROBOT_STATUS_OK) {
            return false;
        }
    }
    publish_monitor(c, now, errors, false);
    return true;
}

void ChassisController_ComputeCurrents(ChassisController *c, uint32_t now)
{
    if (!c) return;
    bool ready = s_config_valid && feedback_ready(c, now);
    if (!ready) VisionComm_SetSentryMeasuredVelocity(0, 0, 0);
    if (!ready || !BspCan_OutputsArmed() || s_align.fault) {
        ChassisController_Stop(c);
        return;
    }
    if (!c->running || !s_last_cmd.enabled) {
        if (s_last_cmd.active_brake && apply_active_brake(c, now)) return;
        ChassisController_Stop(c);
        return;
    }
    s_braking = false;
    s_brake_settled_seen = false;

    bool gated = !s_align.complete;
    align_steer(c, now);
    if (s_align.fault) {
        ChassisController_Stop(c);
        return;
    }
    /* Check both unclamped errors before either drive command is issued. */
    float errors[SWERVE_MODULE_COUNT];
    for (unsigned i = 0; i < SWERVE_MODULE_COUNT; ++i) {
        errors[i] = remainderf(c->steer_target_angles[i] - c->steer_feedbacks[i].angle, 8192.0f);
        if (fabsf(errors[i]) > s_swerve->steer_drive_gate_deg * TICKS_PER_DEG) gated = true;
    }
    /* 即使各自都在 45° 内，舵向不同步时也要先重新对齐，再允许两轮驱动。 */
    bool out_of_sync = fabsf(remainderf(errors[0] - errors[1], 8192.0f)) >
                       s_swerve->steer_alignment_threshold_ticks;
    if (out_of_sync) gated = true;
    for (unsigned i = 0; i < SWERVE_MODULE_COUNT; ++i) {
        uint8_t drive = s_drive[i]->motor_id, steer = s_steer[i]->motor_id;
        Motor_Feedback *d = &c->motor_feedbacks[i], *s = &c->steer_feedbacks[i];
        /* 沿当前轮向投影，保留原始目标以免重复计算时累乘。 */
        float target = gated ? 0.0f :
            c->target_speeds[i] * fmaxf(0.0f, cosf(errors[i] * RAD_PER_TICK));
        if (fabsf(target) <= s_swerve->drive_output_deadband_rpm) {
            reset_drive(c, i);
        } else {
            float current = PID_Calculate(&c->speed_pids[i], target, d->speed);
            if (c->current_loop_enabled[i])
                current = PID_Calculate(&c->current_pids[i], current, d->current);
            c->output_currents[i] = (int16_t)clamp(current, MotorDriver_GetCommandLimit(drive));
        }
        float error = errors[i];
        /* 同向转舵时让领先轮以零速等候；相向收敛时两轮都继续纠偏。 */
        if (out_of_sync && errors[0] * errors[1] > 0 && fabsf(error) < fabsf(errors[1U - i]))
            error = 0;
        float rpm = 0;
        if (fabsf(error) <= s_swerve->steer_deadband_deg * TICKS_PER_DEG) {
            PID_Reset(&c->steer_pids[i]);
        } else {
            error = clamp(error, s_swerve->steer_max_delta_deg * TICKS_PER_DEG);
            /* 用负误差作测量值，保留测量微分并避开编码器跨圈跳变。 */
            rpm = PID_Calculate(&c->steer_pids[i], 0.0f, -error);
            rpm = clamp(rpm, s_swerve->steer_speed_limit_rpm);
        }
        float voltage = PID_Calculate(&c->steer_speed_pids[i], rpm, s->speed);
        c->steer_output_currents[i] = (int16_t)clamp(voltage, MotorDriver_GetCommandLimit(steer));
        if (MotorService_CommandConfigured(drive, c->speed_pids[i].target, c->output_currents[i]) != ROBOT_STATUS_OK ||
            MotorService_CommandConfigured(steer, c->steer_target_angles[i], c->steer_output_currents[i]) != ROBOT_STATUS_OK) {
            ChassisController_Stop(c);
            return;
        }
    }
    publish_monitor(c, now, errors, gated);
}

void ChassisController_SetTargetSpeeds(ChassisController *c, const float speeds[CHASSIS_MOTOR_COUNT])
{
    if (!c || !speeds || !s_config_valid) return;
    for (unsigned i = 0; i < SWERVE_MODULE_COUNT; ++i) {
        if (!isfinite(speeds[i])) {
            ChassisController_Stop(c);
            return;
        }
        c->target_speeds[i] = clamp(speeds[i], s_max_rpm);
    }
}

const int16_t *ChassisController_GetOutputCurrents(const ChassisController *c)
{
    return c ? c->output_currents : NULL;
}

bool ChassisController_IsRunning(const ChassisController *c)
{
    return c && c->running && (c->target_speeds[0] != 0 || c->target_speeds[1] != 0);
}

void ChassisController_UpdateMotorFeedback(ChassisController *c, uint8_t i, uint16_t angle,
    int16_t speed, int16_t current, uint8_t temp, uint32_t tick)
{
    if (!c || i >= SWERVE_MODULE_COUNT) return;
    c->motor_feedbacks[i] = (Motor_Feedback){angle, speed, current, temp, tick};
    c->feedback_seen[i] = true;
}

static void on_feedback(const MsgEvent *ev, void *user)
{
    (void)user;
    if (!s_config_valid) return;
    for (unsigned i = 0; i < SWERVE_MODULE_COUNT; ++i) {
        if (ev->topic == TOPIC_MOTOR_FEEDBACK && ev->size == sizeof(MotorFeedbackEvent)) {
            MotorFeedbackEvent m;
            memcpy(&m, ev->data, sizeof(m));
            if (m.id == s_drive[i]->motor_id)
                ChassisController_UpdateMotorFeedback(&s_ctrl, i, m.angle, m.speed, m.current, m.temp, m.tick_ms);
        } else if (ev->topic == TOPIC_GM6020_FEEDBACK && ev->size == sizeof(GM6020FeedbackEvent)) {
            GM6020FeedbackEvent m;
            memcpy(&m, ev->data, sizeof(m));
            if (m.id == s_steer[i]->motor_id) {
                s_ctrl.steer_feedbacks[i] = (Motor_Feedback){m.angle, m.speed, m.current, 0, m.tick_ms};
                s_ctrl.steer_feedback_seen[i] = true;
            }
        }
    }
}

static void on_command(const MsgEvent *ev, void *user)
{
    (void)user;
    if (ev->size != sizeof(s_last_cmd)) return;
    memcpy(&s_last_cmd, ev->data, sizeof(s_last_cmd));
    ChassisController_Update(&s_ctrl, NULL);
    ChassisController_ComputeCurrents(&s_ctrl, BspTime_NowMs());
}

void ChassisApp_Init(void)
{
    ChassisController_Init(&s_ctrl);
    (void)MsgCenter_Subscribe(TOPIC_CHASSIS_CMD, on_command, NULL);
    (void)MsgCenter_Subscribe(TOPIC_MOTOR_FEEDBACK, on_feedback, NULL);
    (void)MsgCenter_Subscribe(TOPIC_GM6020_FEEDBACK, on_feedback, NULL);
}

const ChassisController *ChassisApp_GetController(void) { return &s_ctrl; }

uint8_t ChassisApp_GetMotorIds(uint8_t ids[CHASSIS_MOTOR_COUNT])
{
    if (!ids || !s_config_valid) return 0;
    for (unsigned i = 0; i < SWERVE_MODULE_COUNT; ++i) ids[i] = s_drive[i]->motor_id;
    return SWERVE_MODULE_COUNT;
}

void Sentry_WaitForSteerAlignment(void)
{
    /* Frozen startup precedes the first command. Only an enabled control
     * cycle may start alignment, so boot normally returns immediately. */
    if (!s_config_valid || !BspCan_OutputsArmed()) return;
    uint32_t start = BspTime_NowMs();
    while (s_last_cmd.enabled && !s_align.complete && !s_align.fault && BspCan_OutputsArmed() &&
           BspTime_NowMs() - start < s_swerve->steer_alignment_timeout_ms) {
        MsgCenter_Dispatch();
        BspTime_DelayMs(1U);
    }
}
