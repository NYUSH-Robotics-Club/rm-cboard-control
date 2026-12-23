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

    bool used[16] = {false};
    for (unsigned i = 0; i < SWERVE_MODULE_COUNT; ++i) {
        const SwerveModuleConfig *m = &c->modules[i];
        if (m->drive_motor_id >= 16 || m->steer_motor_id >= 16 ||
            m->drive_motor_id == m->steer_motor_id ||
            used[m->drive_motor_id] || used[m->steer_motor_id] ||
            !valid_ticks(m->steer_init_ticks) || fabsf(m->spin_drive_sign) != 1 ||
            !(fabsf(m->spin_tangent_offset_ticks) > 0 &&
              fabsf(m->spin_tangent_offset_ticks) <= 4096)) return false;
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

static bool reverse_closer(const ChassisKinematicsInput *in, unsigned i, float offset)
{
    float init = in->swerve->modules[i].steer_init_ticks;
    float current = in->steer_feedback_valid[i] ? in->steer_current_ticks[i] : init;
    return fabsf(remainderf(init + offset - current, 8192.0f)) > 2048.0f;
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
    float spin = fmaxf(-1, fminf(1, in->wz)) * c->spin_drive_rpm;
    bool mix = c->enable_spin_translate_mix && (in->spin_mode || fabsf(in->wz) > 0.05f);
    bool tangent = in->spin_mode ? mag <= c->spin_to_translate_deadband : fabsf(in->wz) > 0.1f;
    ChassisKinematicsOutput result = {.drive_count = SWERVE_MODULE_COUNT,
                                       .steer_count = SWERVE_MODULE_COUNT};
    float peak = 0;
    for (unsigned i = 0; i < SWERVE_MODULE_COUNT; ++i) {
        if (in->steer_feedback_valid[i] && !valid_ticks(in->steer_current_ticks[i]))
            return ROBOT_STATUS_INVALID_ARGUMENT;
        const SwerveModuleConfig *m = &c->modules[i];
        float offset = 0, rpm = 0;
        bool has_target = false;
        if (!mix && tangent) {
            offset = m->spin_tangent_offset_ticks;
            rpm = spin * m->spin_drive_sign;
            if (rpm != 0.0f) {
                has_target = true;
                if (reverse_closer(in, i, offset)) {
                    offset += 4096.0f;
                    rpm = -rpm;
                }
            }
        } else if (mix || mag >= c->vel_deadband) {
            float x = in->vx, y = in->vy;
            if (mix) {
                float scale = mag < c->vel_deadband ? 0 : c->spin_translate_scale;
                float tangent_rad = m->spin_tangent_offset_ticks * c->steer_ccw_sign / TICKS_PER_RAD;
                float spin_norm = spin * m->spin_drive_sign / c->drive_max_rpm;
                if (in->spin_mode && scale > 0.0f) {
                    /* 小陀螺边转边走时优先保证平移速度与普通模式一致，剩余轮速裕度分配给自转。 */
                    float tx_mag = fminf(1.0f, mag * scale);
                    float max_spin = fmaxf(0.25f, 1.0f - tx_mag);
                    spin_norm = fmaxf(-max_spin, fminf(spin_norm, max_spin));
                }
                x = x * scale + cosf(tangent_rad) * spin_norm;
                y = y * scale + sinf(tangent_rad) * spin_norm;
            }
            rpm = hypotf(x, y) * c->drive_max_rpm;
            if (!isfinite(rpm)) return ROBOT_STATUS_INVALID_ARGUMENT;
            if (rpm > 0) {
                has_target = true;
                offset = atan2f(y, x) * TICKS_PER_RAD * c->steer_ccw_sign;
                /* 每只舵轮独立选择 ±90° 最短路径，避免从旋转切平移或停启时绕 180°。 */
                if (reverse_closer(in, i, offset)) {
                    offset += 4096.0f;
                    rpm = -rpm;
                }
            }
        }
        /* 零速指令且存在有效舵向反馈时保持原位，不强行回零点。 */
        result.steer_angle[i] = (!has_target && in->steer_feedback_valid[i])
            ? in->steer_current_ticks[i]
            : wrap(m->steer_init_ticks + offset);
        result.drive_speed[i] = rpm;
        peak = fmaxf(peak, fabsf(rpm));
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
