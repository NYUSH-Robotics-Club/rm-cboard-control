/* Check both selectable robot configurations for IDs, channels, and safe modes. */
#include <assert.h>
#include <stdbool.h>
#include <math.h>
#include "robot_config.h"
#include "dji_motor_protocol.h"

int main(void)
{
    const RobotConfig_t *robot = RobotConfig_Get();
    assert(robot && robot->motor_configs && robot->total_motor_count <= 16U);
    assert(robot->shooter_motor_count == 3 && robot->chassis_motor_count == 4);
    assert(robot->enable_imu_calibration);
    bool logical_id_used[16] = {false};
    for (uint8_t index = 0U; index < robot->total_motor_count; ++index) {
        const MotorConfig_t *motor = &robot->motor_configs[index];
        assert(motor->motor_id < 16U && !logical_id_used[motor->motor_id]);
        logical_id_used[motor->motor_id] = true;
        assert(motor->vendor == MOTOR_VENDOR_DJI);
        /* 当前车型均为已知DJI电调，报警标签必须与现有反馈地址吻合。 */
        assert(motor->offline_alarm_id >= 1U && motor->offline_alarm_id <= 8U);
        assert(motor->can_rx_id == motor->offline_alarm_id +
               (!robot->swerve && motor->type == MOTOR_TYPE_GM6020 ? 0x204U : 0x200U));
        assert(DjiMotor_CommandLimit(motor) > 0);
        assert(motor->control_mode == MOTOR_CONTROL_APPLICATION);
        assert(motor->can_channel < CAN_CHANNEL_COUNT);
        assert(motor->direction == 1 || motor->direction == -1);
        for (uint8_t other = 0U; other < index; ++other) {
            const MotorConfig_t *previous = &robot->motor_configs[other];
            assert(previous->can_channel != motor->can_channel ||
                   previous->can_rx_id != motor->can_rx_id);
        }
        if (motor->role == MOTOR_ROLE_GIMBAL_YAW) {
            assert(motor->limits.gm6020.initial_angle < 0.0f);
        }
        if (motor->role == MOTOR_ROLE_GIMBAL_PITCH &&
            motor->limits.gm6020.initial_angle >= 0.0f) {
            assert(motor->limits.gm6020.initial_angle >= motor->limits.gm6020.angle_min);
            assert(motor->limits.gm6020.initial_angle <= motor->limits.gm6020.angle_max);
        }
    }
#if defined(ROBOT_TYPE_infantry_standard)
    assert(robot->total_motor_count == 9 && robot->gimbal_motor_count == 2 && !robot->dual_yaw);
    assert(robot->chassis_type == CHASSIS_TYPE_OMNI && robot->omni);
    assert(robot->omni->configured && !robot->swerve && !robot->nav_bridge);
    assert(robot->omni->wheels[0].radius_m == 0.07f);
    const uint8_t wheel_ids[4] = {2, 1, 4, 3};
    for (unsigned i = 0; i < 4; ++i) {
        assert(robot->omni->wheels[i].motor_id == wheel_ids[i]);
        const MotorConfig_t *wheel = NULL;
        for (uint8_t j = 0; j < robot->total_motor_count; ++j)
            if (robot->motor_configs[j].motor_id == wheel_ids[i]) wheel = &robot->motor_configs[j];
        assert(wheel && wheel->role == MOTOR_ROLE_CHASSIS_DRIVE);
        assert(wheel->type == MOTOR_TYPE_M3508 && wheel->can_channel == CAN_CHANNEL_1);
        assert(wheel->can_rx_id == 0x200 + wheel_ids[i]);
        assert(wheel->can_tx_id == 0x200 && wheel->tx_slot == wheel_ids[i] - 1);
        /* 实车增益允许独立整定；这里只检查有限值、限幅和可选内环的合法性。 */
        assert(isfinite(wheel->pid_outer.kp) && wheel->pid_outer.kp >= 0.0f);
        assert(wheel->pid_outer.output_max > 0.0f);
        assert(wheel->pid_inner.output_max >= 0.0f);
    }
    const MotorConfig_t *yaw = NULL;
    const MotorConfig_t *pitch = NULL;
    for (uint8_t i = 0; i < robot->total_motor_count; ++i) {
        const MotorConfig_t *m = &robot->motor_configs[i];
        if (m->role == MOTOR_ROLE_GIMBAL_YAW) yaw = m;
        if (m->role == MOTOR_ROLE_GIMBAL_PITCH) pitch = m;
    }
    assert(yaw && pitch);
    assert(yaw->can_tx_id == 0x2FE && yaw->can_rx_id == 0x209 && yaw->tx_slot == 0);
    assert(yaw->protocol.dji.gm6020_mode == GM6020_COMMAND_CURRENT);
    assert(DjiMotor_CommandLimit(yaw) > 0 && DjiMotor_CommandLimit(yaw) <= 16384);
    assert(isfinite(yaw->pid_outer.kp) && yaw->pid_outer.kp >= 0.0f);
    assert(isfinite(yaw->pid_inner.kp) && yaw->pid_inner.kp >= 0.0f);
    assert(isfinite(yaw->pid_inner.ki) && yaw->pid_inner.ki >= 0.0f);
    assert(isfinite(yaw->pid_inner.kd) && yaw->pid_inner.kd >= 0.0f);
    assert(yaw->pid_inner.integral_max <= yaw->pid_inner.output_max);
    assert(pitch->can_tx_id == 0x1FF && pitch->tx_slot == 3);
    assert(pitch->protocol.dji.gm6020_mode == GM6020_COMMAND_VOLTAGE);
    assert(DjiMotor_CommandLimit(pitch) == 25000);
    assert(pitch->limits.gm6020.angle_min == 1607.0f);
    assert(pitch->limits.gm6020.angle_max == 2374.0f);
    assert(pitch->limits.gm6020.initial_angle == 1971.0f);
    assert(pitch->limits.gm6020.gravity_zero_angle == 1971.0f);
    assert(!pitch->limits.gm6020.enable_yaw_pitch_compensation);
#else
    assert(robot->chassis_type == CHASSIS_TYPE_SWERVE && robot->swerve && !robot->omni);
    assert(robot->nav_bridge && robot->nav_bridge->enabled);
    assert(robot->nav_bridge->allow_autonomy_without_rc && robot->nav_bridge->allow_reloc_scan);
    assert(robot->nav_bridge->send_st_telemetry && robot->nav_bridge->max_scan_yaw_rate_deg_s == 240);
    assert(robot->nav_bridge->enable_sp_vision && robot->nav_bridge->sp_yaw_sign == -1 &&
           robot->nav_bridge->sp_pitch_sign == 1 && robot->nav_bridge->sp_roll_sign == 1 &&
           robot->nav_bridge->sp_bullet_speed_mps > 0.0f);
    assert(robot->swerve->steer_drive_gate_deg == 18.0f);
    assert(robot->nav_bridge->allow_bt_scan && robot->chassis_follow->yaw_forward_ticks < 8192U);
    assert(robot->chassis_follow->yaw_ccw_sign == -1);
    assert(robot->total_motor_count == 10 && robot->gimbal_motor_count == 3);
    const DualYawConfig *dy = robot->dual_yaw;
    assert(dy && dy->enabled && !dy->follow_disabled && dy->minor_center_ticks == 4157 && dy->minor_ccw_sign == 1);
    assert(dy->minor_half_range_deg == 13.0f && dy->minor_safe_half_range_deg == 16.0f &&
           dy->follow_deadband_deg == 2.0f && dy->follow_hold_deadband_deg == 6.0f &&
           dy->follow_kp_rpm_per_deg == 0.8f && dy->follow_max_rpm == 80);
    assert(dy->minor_chassis_offset_deg > 1.88f && dy->minor_chassis_offset_deg < 1.90f);
    assert(dy->minor_telemetry_offset_deg > 17.48f && dy->minor_telemetry_offset_deg < 17.50f);
    for (unsigned i = 0; i < 2; ++i) {
        assert(robot->swerve->modules[i].drive_motor_id == i+1);
        assert(robot->swerve->modules[i].steer_motor_id == i+3);
    }
    const uint8_t alarm[] = {0,1,2,5,6,7,5,6,1,2,3};
    const MotorRole_e roles[] = {
        MOTOR_ROLE_CHASSIS_DRIVE, MOTOR_ROLE_CHASSIS_DRIVE,
        MOTOR_ROLE_CHASSIS_STEER, MOTOR_ROLE_CHASSIS_STEER,
        MOTOR_ROLE_GIMBAL_YAW, MOTOR_ROLE_GIMBAL_YAW_MINOR, MOTOR_ROLE_GIMBAL_PITCH,
        MOTOR_ROLE_SHOOTER_FRICTION, MOTOR_ROLE_SHOOTER_FRICTION, MOTOR_ROLE_SHOOTER_FEED
    };
    for (unsigned i = 0; i < robot->total_motor_count; ++i) {
        const MotorConfig_t *m = &robot->motor_configs[i];
        unsigned id = m->motor_id;
        assert(id >= 1 && id <= 10 && m->offline_alarm_id == alarm[id]);
        assert(m->role == roles[id-1]);
        assert(m->can_channel == (id <= 5 ? CAN_CHANNEL_1 : CAN_CHANNEL_2));
        assert(m->tx_slot == (alarm[id]-1)%4);
        bool gm = id >= 3 && id <= 7;
        assert(m->can_tx_id == (gm ? 0x1FF : 0x200));
        assert(m->type == (gm ? MOTOR_TYPE_GM6020 : id == 10 ? MOTOR_TYPE_M2006 : MOTOR_TYPE_M3508));
        if (gm) assert(m->protocol.dji.gm6020_mode == GM6020_COMMAND_VOLTAGE);
        assert(m->direction == ((id == 1 || id == 9) ? -1 : 1));
        assert(m->protocol.dji.invert_command == (id == 5));
        if (id >= 8) {
            assert(m->limits.m3508.speed_limit == 10000.0f);
            assert(m->pid_inner.output_max == 0 && m->pid_inner.kp == 0 &&
                   m->pid_inner.ki == 0 && m->pid_inner.kd == 0 && m->pid_inner.integral_max == 0);
        }
        if (id == 5 || id == 6) assert(m->yaw_control && !m->yaw_control->speed_loop_only);
        if (id == 7) assert(m->pitch_control &&
                            m->limits.gm6020.safe_angle_min <= m->limits.gm6020.angle_min &&
                            m->limits.gm6020.angle_min < m->limits.gm6020.initial_angle &&
                            m->limits.gm6020.initial_angle < m->limits.gm6020.angle_max &&
                            m->limits.gm6020.angle_max <= m->limits.gm6020.safe_angle_max &&
                            m->limits.gm6020.safe_angle_max < 8192.0f);
        if (id <= 2) assert(m->pid_inner.output_max == 0 && m->pid_outer.kp > 0);
        if (id == 3 || id == 4) assert(m->pid_outer.output_max == 108.3f && m->pid_inner.kp > 0);
    }
#endif
    return 0;
}
