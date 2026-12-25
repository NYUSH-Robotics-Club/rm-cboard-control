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
/* 单个底盘控制任务持有。以 A 的电机坐标保存斜坡，B 按解算后的相对符号映射。 */
typedef struct {
    uint32_t tick_ms;
    float rpm;
    int8_t b_sign; /* 0 表示差速或尚未进入等幅控制。 */
    bool reversing;
} DrivePair;

static DrivePair s_pair;
static PID_Controller s_common_pid; /* 独立于差速转弯时的两套单轮速度环。 */
static PID_Controller s_sync_pid;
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
    s_pair = (DrivePair){0};
    s_last_cmd = (ChassisCmd){0};
    s_braking = false;
    s_brake_settled_seen = false;
    const RobotConfig_t *robot = RobotConfig_Get();
    s_swerve = robot ? robot->swerve : NULL;
    if (!s_swerve || robot->chassis_type != CHASSIS_TYPE_SWERVE ||
        robot->chassis_motor_count != 2U * SWERVE_MODULE_COUNT) return;

    if (!init_pid(&s_common_pid, &s_swerve->drive_common_pid) ||
        s_common_pid.Kp <= 0 || !isfinite(s_swerve->drive_current_slew_s) ||
        s_swerve->drive_current_slew_s <= 0 ||
        !isfinite(s_swerve->drive_accel_rpm_s) || s_swerve->drive_accel_rpm_s <= 0 ||
        !isfinite(s_swerve->drive_decel_rpm_s) || s_swerve->drive_decel_rpm_s <= 0 ||
        !isfinite(s_swerve->drive_sync_deadband_rpm) || s_swerve->drive_sync_deadband_rpm < 0 ||
        !init_pid(&s_sync_pid, &s_swerve->drive_sync_pid) ||
        s_sync_pid.Kp <= 0 || s_sync_pid.Ki < 0 || s_sync_pid.Kd < 0) return;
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
    s_pair = (DrivePair){0};
    PID_Reset(&s_common_pid);
    PID_Reset(&s_sync_pid);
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

static bool pair_fresh(const ChassisController *c, uint32_t now)
{
    return now - c->motor_feedbacks[0].last_update_time <= 5U &&
           now - c->motor_feedbacks[1].last_update_time <= 5U;
}

/* 差值采用完整的 A-B 转子 RPM。正修正从 A 扣除、加到 B。
 * 松手时只用比例项，防止上一次牵引的积分改变制动力分配。 */
static float sync_trim(const ChassisController *c, uint32_t now, float difference, bool braking)
{
    float excess = fabsf(difference) - s_swerve->drive_sync_deadband_rpm;
    if (!pair_fresh(c, now) || excess <= 0) {
        PID_Reset(&s_sync_pid);
        return 0;
    }
    float error = copysignf(excess, difference);
    if (braking) return clamp(s_sync_pid.Kp * error, s_sync_pid.output_max);
    if (error * s_sync_pid.error[0] < 0) PID_Reset(&s_sync_pid);
    return PID_Calculate(&s_sync_pid, 0, -error);
}

/* 调度停顿后最多推进 10 ms，避免速度和电流同时跳变。 */
static float pair_elapsed(uint32_t now)
{
    float dt = fminf((float)(now - s_pair.tick_ms), 10.0f) * 0.001f;
    s_pair.tick_ms = now;
    return dt;
}

static float drive_current(ChassisController *c, unsigned i, float request)
{
    if (c->current_loop_enabled[i])
        request = PID_Calculate(&c->current_pids[i], request, c->motor_feedbacks[i].current);
    return clamp(request, MotorDriver_GetCommandLimit(s_drive[i]->motor_id));
}

/* request 为电机坐标下的有符号电流。撤力立即生效，切换极性时从零
 * 重新限制电流增幅。可选的电流内环不能越过制动限幅或反转请求。 */
static void set_pair_current(ChassisController *c, unsigned i, float request, float dt)
{
    float dir = copysignf(1, request);
    float previous = fmaxf(0, dir * c->output_currents[i]);
    float limit = fminf(c->speed_pids[i].output_max, MotorDriver_GetCommandLimit(s_drive[i]->motor_id));
    if (request * c->motor_feedbacks[i].speed < 0)
        limit = fminf(limit, CHASSIS_BRAKE_CURRENT_MAX);
    limit = fminf(limit, previous + s_swerve->drive_current_slew_s * dt);
    if (request == 0) {
        PID_Reset(&c->current_pids[i]);
        c->output_currents[i] = 0;
        return;
    }
    float current = drive_current(c, i, clamp(request, limit));
    c->output_currents[i] = (int16_t)(dir * fmaxf(0, fminf(limit, dir * current)));
}

/* 只允许实测超出本轮参考的轮子反向制动。平均速度低于目标时，
 * 差速环即使饱和也不能继续驱动已明显超速的快轮。 */
static float traction_request(float request, float target, float speed)
{
    float dir = copysignf(1, target);
    float overspeed = dir * (speed - target);
    /* 接近目标时按超速量收掉制动力，避免在参考值附近反复大电流切换。 */
    float damping = s_common_pid.Kp * CHASSIS_BRAKE_KP_SCALE * fmaxf(0, overspeed);
    float effort = fmaxf(-damping, dir * request);
    if (overspeed > s_swerve->drive_sync_deadband_rpm) effort = fminf(0, effort);
    return dir * effort;
}

/* 等幅运动共用一个速度积分器。b_sign 已包含安装方向和运动学差速符号，
 * 平移时两电机原始转速异号，原地自转时同号。 */
static void paired_drive(ChassisController *c, uint32_t now, const float errors[2])
{
    float a = c->target_speeds[0], b = c->target_speeds[1];
    int8_t sign = (a < 0) == (b < 0) ? 1 : -1;
    float va = c->motor_feedbacks[0].speed;
    float vb = sign * c->motor_feedbacks[1].speed;
    float mean = 0.5f * (va + vb);
    if (s_pair.b_sign != sign || s_pair.rpm * a < 0) {
        PID_Reset(&s_common_pid);
        PID_Reset(&s_sync_pid);
        for (unsigned i = 0; i < SWERVE_MODULE_COUNT; ++i) {
            PID_Reset(&c->speed_pids[i]);
            PID_Reset(&c->current_pids[i]);
            c->output_currents[i] = 0;
        }
        s_pair.rpm = a * mean > 0 ? clamp(mean, fabsf(a)) : 0;
        s_pair.b_sign = sign;
    }
    float dt = pair_elapsed(now);
    float rate = fabsf(a) > fabsf(s_pair.rpm) ? s_swerve->drive_accel_rpm_s
                                             : s_swerve->drive_decel_rpm_s;
    s_pair.rpm += clamp(a - s_pair.rpm, rate * dt);
    float projection = fmaxf(0, cosf(fmaxf(fabsf(errors[0]), fabsf(errors[1])) * RAD_PER_TICK));
    float target = s_pair.rpm * projection;
    if (fabsf(target) <= s_swerve->drive_output_deadband_rpm) {
        PID_Reset(&s_common_pid);
        PID_Reset(&s_sync_pid);
        for (unsigned i = 0; i < SWERVE_MODULE_COUNT; ++i) reset_drive(c, i);
        return;
    }
    /* 保留每路实际下发的转速参考供监控，单轮速度 PID 不参与等幅运算。 */
    c->speed_pids[0].target = target;
    c->speed_pids[1].target = sign * target;
    float old_i = s_common_pid.iout;
    float base = PID_Calculate(&s_common_pid, target, mean);
    float trim = sync_trim(c, now, va - vb, false);
    bool fresh = pair_fresh(c, now);
    float ra = fresh ? traction_request(base - trim, target, va) : base;
    float rb = fresh ? traction_request(base + trim, target, vb) : base;
    set_pair_current(c, 0, ra, dt);
    set_pair_current(c, 1, sign * rb, dt);

    /* 电流斜坡或分配限幅生效时，禁止积分继续向饱和方向累积。 */
    float applied = 0.5f * (c->output_currents[0] + sign * c->output_currents[1]);
    float residual = s_common_pid.output - applied;
    if (fabsf(residual) > 1 && residual * s_common_pid.error[0] > 0)
        s_common_pid.iout = old_i;
    float applied_trim = 0.5f * (sign * c->output_currents[1] - c->output_currents[0]);
    if (fabsf(trim - applied_trim) > 1 && (trim - applied_trim) * s_sync_pid.error[0] > 0)
        s_sync_pid.iout -= s_sync_pid.iterm;
}

static void compute_drive(ChassisController *c, uint32_t now, bool gated, const float errors[2])
{
    float a = c->target_speeds[0], b = c->target_speeds[1];
    if (!gated && fabsf(a) > s_swerve->drive_output_deadband_rpm && fabsf(a) == fabsf(b)) {
        paired_drive(c, now, errors);
        return;
    }
    /* 横移叠加自转有意产生轮速差，切回单轮闭环时不继承共同环历史。 */
    if (s_pair.b_sign) {
        PID_Reset(&s_common_pid);
        PID_Reset(&s_sync_pid);
        for (unsigned i = 0; i < SWERVE_MODULE_COUNT; ++i) {
            PID_Reset(&c->speed_pids[i]);
            PID_Reset(&c->current_pids[i]);
        }
    }
    s_pair = (DrivePair){.tick_ms = now};
    for (unsigned i = 0; i < SWERVE_MODULE_COUNT; ++i) {
        float target = gated ? 0 : c->target_speeds[i] * fmaxf(0, cosf(errors[i] * RAD_PER_TICK));
        if (fabsf(target) <= s_swerve->drive_output_deadband_rpm) {
            reset_drive(c, i);
        } else {
            float current = PID_Calculate(&c->speed_pids[i], target, c->motor_feedbacks[i].speed);
            c->output_currents[i] = (int16_t)drive_current(c, i, current);
        }
    }
}

/* 松手后以平均速率建立只减不增的参考，禁止为追赶参考重新加速。
 * 用无积分比例制动，转速反号时各自按实测速向制动。 */
static void paired_brake(ChassisController *c, uint32_t now)
{
    float va = fabsf((float)c->motor_feedbacks[0].speed);
    float vb = fabsf((float)c->motor_feedbacks[1].speed);
    float mean = 0.5f * (va + vb);
    float dt = pair_elapsed(now);
    s_pair.rpm = fmaxf(0, fminf(mean, s_pair.rpm) - s_swerve->drive_decel_rpm_s * dt);
    float base = fminf(CHASSIS_BRAKE_CURRENT_MAX, s_common_pid.Kp * (mean - s_pair.rpm));
    /* 低速沿用原有比例阻尼上限，避免接近停稳时制动力骤增。 */
    base = fminf(base, s_common_pid.Kp * CHASSIS_BRAKE_KP_SCALE * mean);
    float trim = sync_trim(c, now, va - vb, true);
    for (unsigned i = 0; i < SWERVE_MODULE_COUNT; ++i) {
        float speed = c->motor_feedbacks[i].speed;
        float effort = fmaxf(0, base + (i == 0 ? trim : -trim));
        float damping = s_common_pid.Kp * CHASSIS_BRAKE_KP_SCALE * fabsf(speed);
        float request = fabsf(speed) <= CHASSIS_BRAKE_STOP_RPM ? 0 :
                        -copysignf(fminf(effort, damping), speed);
        set_pair_current(c, i, request, dt);
    }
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
        PID_Reset(&s_common_pid);
        PID_Reset(&s_sync_pid);
        s_pair.rpm = 0.5f * (fabsf((float)c->motor_feedbacks[0].speed) +
                             fabsf((float)c->motor_feedbacks[1].speed));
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

    if (s_pair.b_sign) paired_brake(c, now);
    float errors[SWERVE_MODULE_COUNT];
    for (unsigned i = 0; i < SWERVE_MODULE_COUNT; ++i) {
        uint8_t drive = s_drive[i]->motor_id, steer = s_steer[i]->motor_id;
        Motor_Feedback *s = &c->steer_feedbacks[i];
        if (!s_pair.b_sign) {
            float speed = c->motor_feedbacks[i].speed;
            float limit = fminf(c->speed_pids[i].output_max, CHASSIS_BRAKE_CURRENT_MAX);
            float current = clamp(-c->speed_pids[i].Kp * CHASSIS_BRAKE_KP_SCALE * speed, limit);
            if (fabsf(speed) <= CHASSIS_BRAKE_STOP_RPM) reset_drive(c, i);
            else c->output_currents[i] = (int16_t)drive_current(c, i, current);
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

/* 松手后很快按反向键时，参考值可能已归零，实车仍在滑行。
 * 沿用原舵向和制动超时，直到两轮都进入停稳区才接受反向牵引。 */
static bool needs_reversal_brake(const ChassisController *c, uint32_t now)
{
    float a = c->target_speeds[0], b = c->target_speeds[1];
    if (!s_pair.b_sign || fabsf(a) <= s_swerve->drive_output_deadband_rpm ||
        b != s_pair.b_sign * a) return false;
    if (!s_pair.reversing && !s_braking && s_pair.rpm * a >= 0) return false;
    if (!pair_fresh(c, now)) return true;
    for (unsigned i = 0; i < SWERVE_MODULE_COUNT; ++i) {
        float speed = c->motor_feedbacks[i].speed;
        if (fabsf(speed) > CHASSIS_BRAKE_STOP_RPM &&
            (s_pair.reversing || speed * c->target_speeds[i] < 0)) return true;
    }
    return false;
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
    if (needs_reversal_brake(c, now)) {
        s_pair.reversing = true;
        if (!apply_active_brake(c, now)) ChassisController_Stop(c);
        return;
    }
    if (s_braking) {
        s_pair.reversing = false;
        s_pair.b_sign = 0;
        for (unsigned i = 0; i < SWERVE_MODULE_COUNT; ++i) {
            PID_Reset(&c->current_pids[i]);
            c->output_currents[i] = 0;
        }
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
    compute_drive(c, now, gated, errors);
    for (unsigned i = 0; i < SWERVE_MODULE_COUNT; ++i) {
        uint8_t drive = s_drive[i]->motor_id, steer = s_steer[i]->motor_id;
        Motor_Feedback *s = &c->steer_feedbacks[i];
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
