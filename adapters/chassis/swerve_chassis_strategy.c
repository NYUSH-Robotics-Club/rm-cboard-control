/* 双舵轮运动学。车体坐标 +x 向前，+y 向左；编码器一圈 8192 刻度。 */
#include "chassis_strategy.h"
#include <math.h>
#include <stdlib.h>

#define TICKS_PER_RAD (8192.0f / 6.28318530718f)

static bool valid_ticks(float ticks)
{
    return ticks >= 0.0f && ticks < 8192.0f;
}

static bool positive(float x)
{
    return isfinite(x) && x > 0.0f;
}

static bool valid_config(const SwerveChassisConfig *c)
{
    if (!c || !c->configured || abs(c->steer_ccw_sign) != 1 ||
        !positive(c->drive_max_rpm) || !positive(c->spin_drive_rpm) ||
        !(c->vel_deadband >= 0 && c->vel_deadband < 1) ||
        !(c->spin_to_translate_deadband >= c->vel_deadband && c->spin_to_translate_deadband < 1) ||
        !(c->drive_output_deadband_rpm >= 0 && c->drive_output_deadband_rpm < c->drive_max_rpm) ||
        !positive(c->steer_max_delta_deg) || c->steer_max_delta_deg > 180 ||
        !(c->steer_deadband_deg >= 0 && c->steer_deadband_deg < c->steer_max_delta_deg) ||
        !(c->steer_drive_gate_deg > c->steer_deadband_deg && c->steer_drive_gate_deg <= 180.0f) ||
        !positive(c->steer_speed_limit_rpm) || !positive(c->steer_alignment_threshold_ticks) ||
        c->steer_alignment_threshold_ticks >= 4096 || !c->steer_alignment_timeout_ms ||
        !c->steer_alignment_stable_cycles || !positive(c->spin_translate_scale) ||
        c->spin_translate_scale > 1.5f) return false;

    /* A/B 位于车体 X 轴两端，切向必须沿相反的 Y 方向。 */
    if (fabsf(c->modules[0].spin_tangent_offset_ticks) != 2048.0f ||
        c->modules[1].spin_tangent_offset_ticks != -c->modules[0].spin_tangent_offset_ticks)
        return false;
    bool used[16] = {false};
    for (unsigned i = 0; i < SWERVE_MODULE_COUNT; ++i) {
        const SwerveModuleConfig *m = &c->modules[i];
        if (m->drive_motor_id >= 16 || m->steer_motor_id >= 16 ||
            m->drive_motor_id == m->steer_motor_id ||
            used[m->drive_motor_id] || used[m->steer_motor_id] ||
            !valid_ticks(m->steer_init_ticks) || fabsf(m->spin_drive_sign) != 1) return false;
        used[m->drive_motor_id] = used[m->steer_motor_id] = true;
    }
    return true;
}

static float wrap(float ticks)
{
    while (ticks < 0.0f) ticks += 8192.0f;
    while (ticks >= 8192.0f) ticks -= 8192.0f;
    return ticks;
}

/* 零点已标定为偏心反向。取相对零点的圆周中点，跨编码器零位也只选一次方向。 */
static float pair_heading(const ChassisKinematicsInput *in)
{
    float delta[2];
    for (unsigned i = 0; i < 2; ++i)
        delta[i] = in->steer_current_ticks[i] - in->swerve->modules[i].steer_init_ticks;
    if (!in->steer_feedback_valid[0]) return in->steer_feedback_valid[1] ? delta[1] : 0;
    if (!in->steer_feedback_valid[1]) return delta[0];
    return delta[0] + 0.5f * remainderf(delta[1] - delta[0], 8192.0f);
}

static RobotStatus compute(const ChassisKinematicsInput *in, ChassisKinematicsOutput *out)
{
    if (!out) return ROBOT_STATUS_INVALID_ARGUMENT;
    *out = (ChassisKinematicsOutput){0};
    if (!in || !positive(in->max_drive_speed) || !isfinite(in->vx) ||
        !isfinite(in->vy) || !isfinite(in->wz)) return ROBOT_STATUS_INVALID_ARGUMENT;
    const SwerveChassisConfig *c = in->swerve;
    if (!c || !c->configured) return ROBOT_STATUS_NOT_READY;
    if (!valid_config(c)) return ROBOT_STATUS_INVALID_ARGUMENT;

    float mag = hypotf(in->vx, in->vy);
    if (!isfinite(mag)) return ROBOT_STATUS_INVALID_ARGUMENT;
    for (unsigned i = 0; i < SWERVE_MODULE_COUNT; ++i)
        if (in->steer_feedback_valid[i] && !valid_ticks(in->steer_current_ticks[i]))
            return ROBOT_STATUS_INVALID_ARGUMENT;

    ChassisKinematicsOutput result = {.drive_count = SWERVE_MODULE_COUNT,
                                       .steer_count = SWERVE_MODULE_COUNT};
    float current = pair_heading(in);
    float offset = current;
    bool translate = mag >= c->vel_deadband && mag > 0;
    bool mix = c->enable_spin_translate_mix;
    /* 平移叠加旋转时放开小幅 wz（供底盘航向防甩尾闭环平滑纠偏），静止仍保留 0.05 死区。 */
    bool rotate = mix ? (in->spin_mode || fabsf(in->wz) > (translate ? 1e-4f : 0.05f))
                      : (in->spin_mode ? mag <= c->spin_to_translate_deadband : fabsf(in->wz) > 0.1f);
    bool longitudinal = translate && fabsf(in->vx) > 1e-6f;
    /* 启用混合时，普通组合转弯与小陀螺边转边走都叠加各自切向速度；禁用混合仍按平移优先。 */
    bool turn = longitudinal && rotate && mix && in->wz != 0.0f;
    if (turn) {
        float scale = c->spin_translate_scale * c->drive_max_rpm;
        float x = in->vx * scale;
        float spin = fmaxf(-1.0f, fminf(1.0f, in->wz)) * c->spin_drive_rpm;
        if (in->spin_mode) {
            /* 小陀螺边转边走优先保证平移速度，剩余轮速裕度分配给自转。 */
            float tx_mag = fminf(1.0f, mag * c->spin_translate_scale);
            float cap = fmaxf(0.25f, 1.0f - tx_mag) * c->drive_max_rpm;
            spin = fmaxf(-cap, fminf(cap, spin));
        }
        for (unsigned i = 0; i < SWERVE_MODULE_COUNT; ++i) {
            const SwerveModuleConfig *m = &c->modules[i];
            /* 切线为 ±Y，先在转子 RPM 单位下合成，再求舵角与轮速。 */
            float tangent = c->steer_ccw_sign * m->spin_tangent_offset_ticks / 2048.0f;
            float y = in->vy * scale + spin * m->spin_drive_sign * tangent;
            float heading = atan2f(y, x) * TICKS_PER_RAD * c->steer_ccw_sign;
            float actual = in->steer_feedback_valid[i]
                         ? in->steer_current_ticks[i] - m->steer_init_ticks : current;
            bool flip = fabsf(remainderf(heading - actual, 8192.0f)) > 2048.0f;
            result.steer_angle[i] = wrap(m->steer_init_ticks + heading + (flip ? 4096.0f : 0));
            result.drive_speed[i] = (flip ? -1.0f : 1.0f) * hypotf(x, y);
        }
    } else if (!longitudinal && rotate && in->wz != 0) {
        float lateral = mix && translate ? in->vy * c->spin_translate_scale : 0;
        float spin = fmaxf(-1, fminf(1, in->wz)) * c->spin_drive_rpm;
        if (in->spin_mode && lateral != 0) {
            float cap = fmaxf(0.25f, 1.0f - fabsf(lateral)) * c->drive_max_rpm;
            spin = fmaxf(-cap, fminf(cap, spin));
        }
        /* 共用 A 的切向，B 的反向切线由有符号轮速表示，零速轮也保持同一舵向。 */
        offset = c->modules[0].spin_tangent_offset_ticks;
        float along = lateral * c->drive_max_rpm * c->steer_ccw_sign * offset / 2048.0f;
        result.drive_speed[0] = along + spin * c->modules[0].spin_drive_sign;
        result.drive_speed[1] = along - spin * c->modules[1].spin_drive_sign;
    } else if (translate) {
        offset = atan2f(in->vy, in->vx) * TICKS_PER_RAD * c->steer_ccw_sign;
        result.drive_speed[0] = result.drive_speed[1] = mag * c->drive_max_rpm;
    }

    /* 共舵向时只能整对翻转，独立翻转任一轮都会令偏心向量同向。 */
    bool reverse = fabsf(remainderf(offset - current, 8192.0f)) > 2048.0f;
    if (reverse) offset += 4096.0f;
    float peak = 0;
    for (unsigned i = 0; i < SWERVE_MODULE_COUNT; ++i) {
        if (!isfinite(result.drive_speed[i])) return ROBOT_STATUS_INVALID_ARGUMENT;
        if (!turn) {
            if (reverse) result.drive_speed[i] = -result.drive_speed[i];
            result.steer_angle[i] = wrap(c->modules[i].steer_init_ticks + offset);
        }
        peak = fmaxf(peak, fabsf(result.drive_speed[i]));
    }
    float limit = fminf(in->max_drive_speed, c->drive_max_rpm);
    if (peak > limit) {
        for (unsigned i = 0; i < SWERVE_MODULE_COUNT; ++i)
            result.drive_speed[i] *= limit / peak;
    }
    *out = result;
    return ROBOT_STATUS_OK;
}

bool SwerveChassis_EstimateBodyVelocity(const SwerveChassisConfig *c,
    const float rpm[SWERVE_MODULE_COUNT], const float ticks[SWERVE_MODULE_COUNT],
    float *vx, float *vy, float *wz)
{
    if (!vx || !vy || !wz) return false;
    *vx = *vy = *wz = 0;
    if (!valid_config(c) || !rpm || !ticks) return false;
    /* 对称安装，两轮速度均值为平移，切向差速按自转满速归一化。 */
    float x = 0, y = 0, z = 0;
    for (unsigned i = 0; i < SWERVE_MODULE_COUNT; ++i) {
        if (!isfinite(rpm[i]) || !valid_ticks(ticks[i])) return false;
        const SwerveModuleConfig *m = &c->modules[i];
        float delta = ticks[i] - m->steer_init_ticks;
        float angle = delta * c->steer_ccw_sign / TICKS_PER_RAD;
        x += rpm[i] * cosf(angle);
        y += rpm[i] * sinf(angle);
        z += rpm[i] * m->spin_drive_sign *
             cosf((delta - m->spin_tangent_offset_ticks) / TICKS_PER_RAD);
    }
    x = 0.5f * x / c->drive_max_rpm;
    y = 0.5f * y / c->drive_max_rpm;
    z = 0.5f * z / c->spin_drive_rpm;
    if (!isfinite(x) || !isfinite(y) || !isfinite(z)) return false;
    *vx = x;
    *vy = y;
    *wz = z;
    return true;
}

const ChassisStrategy *SwerveChassisStrategy_Get(void)
{
    static const ChassisStrategy strategy = {
        .type = CHASSIS_TYPE_SWERVE,
        .name = "sentry-diagonal-swerve",
        .execution = CHASSIS_EXECUTION_KINEMATICS,
        .implemented = true,
        .compute = compute
    };
    return &strategy;
}
