/*
 * 执行云台 yaw/pitch 控制、速度前馈、重力补偿和耦合补偿。
 * 电机编号和参数来自机器人配置，不在这里拼接 CAN 数据。
 */
#include "gimbal_controller.h"
#include "gimbal_monitor.h"
#include "yaw_reference.h"
#include "yaw_damping.h"
#include "pitch_control_math.h"
#include "message_center.h"
#include "motor_driver.h"
#include "motor_service.h"
#include "robot_config.h"
#include "pid.h"
#include "printing.h"
#include "logger.h"
#include "bsp_time.h"
#include <math.h>
#include <stddef.h>
#include <string.h>
#include <stdatomic.h>

volatile GimbalMonitorSnapshot g_gimbal_monitor;
_Static_assert(sizeof(GimbalMonitorAxis) == 56U, "monitor axis ABI");
_Static_assert(sizeof(GimbalMonitorSnapshot) == 272U, "monitor v3 snapshot ABI");
_Static_assert(offsetof(GimbalMonitorSnapshot, command_trace) == 148U, "preserve v1 prefix");
_Static_assert(offsetof(GimbalMonitorSnapshot, big_yaw) == 216U, "preserve v2 prefix");

/* 暂存本次服务请求（0=瞄准yaw, 1=pitch, 2=大yaw）；每次有效命令回调先清空。 */
static int16_t s_monitor_commands[3];
static RobotStatus s_monitor_status[3];

// Motor IDs (dynamically assigned during init)
static uint8_t s_pitch_motor_id = 0xFF;
static uint8_t s_yaw_motor_id = 0xFF;
static uint8_t s_minor_yaw_motor_id = 0xFF;
static float s_prev_big_yaw_angle;

static const DualYawConfig *dual_yaw_config(void) {
  const RobotConfig_t *robot = RobotConfig_Get();
  return robot && robot->dual_yaw && robot->dual_yaw->enabled ? robot->dual_yaw : NULL;
}

/* 监控和位置环共用当前瞄准轴。大 yaw 跟随环不占用 v2 的 pitch 通道。 */
static uint8_t aim_yaw_id(void) {
  return dual_yaw_config() ? s_minor_yaw_motor_id : s_yaw_motor_id;
}

static float dual_yaw_safe_half_range_deg(const DualYawConfig *dy) {
  return (dy->minor_safe_half_range_deg > 0.0f)
      ? dy->minor_safe_half_range_deg
      : (dy->minor_half_range_deg + 10.0f);
}

static bool dual_yaw_valid(const DualYawConfig *dy) {
  const ChassisFollowConfig *follow = RobotConfig_Get()->chassis_follow;
  bool safe_ok = isfinite(dy->minor_safe_half_range_deg) &&
      (dy->minor_safe_half_range_deg == 0.0f ||
       (dy->minor_safe_half_range_deg >= dy->minor_half_range_deg &&
        dy->minor_safe_half_range_deg <= 105.0f));
  bool base_ok = s_yaw_motor_id != 0xFF && s_minor_yaw_motor_id != 0xFF &&
      s_pitch_motor_id != 0xFF && follow &&
      (follow->yaw_ccw_sign == 1 || follow->yaw_ccw_sign == -1) &&
      dy->minor_center_ticks < 8192U &&
      (dy->minor_ccw_sign == 1 || dy->minor_ccw_sign == -1) &&
      dy->minor_half_range_deg > 0.0f && dy->minor_half_range_deg <= 95.0f &&
      safe_ok;
  if (!base_ok) return false;
  if (dy->follow_disabled) return true;
  bool hold_db_ok = isfinite(dy->follow_hold_deadband_deg) &&
      (dy->follow_hold_deadband_deg == 0.0f ||
       (dy->follow_hold_deadband_deg >= dy->follow_deadband_deg &&
        dy->follow_hold_deadband_deg < dy->minor_half_range_deg));
  return dy->follow_deadband_deg >= 0.0f && dy->follow_deadband_deg < dy->minor_half_range_deg &&
      hold_db_ok &&
      isfinite(dy->follow_kp_rpm_per_deg) && dy->follow_kp_rpm_per_deg > 0.0f &&
      isfinite(dy->follow_max_rpm) && dy->follow_max_rpm > 0.0f;
}

static float minor_offset_ticks(const DualYawConfig *dy, const MotorContext_t *minor) {
  return remainderf((float)minor->angle_raw - dy->minor_center_ticks, YAW_ENCODER_TICKS);
}

static bool s_minor_yaw_limit_fault; /* 越界停机后要求回到主动软限位内再恢复，防止边界反复通电撞挡。 */

static bool minor_yaw_position_safe(const DualYawConfig *dy) {
  const MotorContext_t *minor = MotorDriver_GetContext(s_minor_yaw_motor_id);
  if (!minor || minor->angle_raw >= 8192U) return false;
  float limit_deg = s_minor_yaw_limit_fault
      ? dy->minor_half_range_deg
      : dual_yaw_safe_half_range_deg(dy);
  return fabsf(minor_offset_ticks(dy, minor)) <= limit_deg * (YAW_ENCODER_TICKS / 360.0f);
}

/* yaw状态只由命令派发上下文修改；电机兼容字段仍保存单圈角。 */
static YawReference s_yaw_reference;
static YawDampingState s_yaw_damping;
/* pitch目标仍使用有界绝对编码；积分时钟只由命令上下文推进。 */
static uint32_t s_pitch_control_ms;
static bool s_pitch_clock_valid;
static bool s_pitch_vision_active;
static uint32_t s_pitch_vision_frame;
static uint32_t s_yaw_vision_frame;
static bool s_pitch_limit_fault; /* 越界恢复对齐到实测pitch，避免再次追向旧端点目标。 */

static void pitch_reset_control(void) {
  s_pitch_clock_valid = false;
  s_pitch_vision_active = false;
}
static YawControlMode s_yaw_mode;
static bool s_yaw_mode_valid;
static float s_spin_turn_offset_deg;

static void command_axis(uint8_t id, int16_t command) {
  if (id == 0xFF) return;
  RobotStatus status = MotorService_CommandCurrent(id, command);
  if (id == aim_yaw_id()) {
    s_monitor_commands[0] = command;
    s_monitor_status[0] = status;
  }
  if (id == s_pitch_motor_id) {
    s_monitor_commands[1] = command;
    s_monitor_status[1] = status;
  }
  if (id == s_yaw_motor_id) {
    s_monitor_commands[2] = command;
    s_monitor_status[2] = status;
  }
}

// Gimbal tilt compensation parameters
#define GIMBAL_HEIGHT_CM (30.0f)  // 云台距地面高度 30cm
#define COMPENSATION_UPDATE_RATE_MS (100) // 更新补偿值的频率 100ms
#define YAW_REVERSE_INTEGRAL_FACTOR (0.20f)
#define YAW_TARGET_ZERO_EPS_RPM (0.5f)
#define YAW_STOP_SPEED_EPS_RPM (1.5f)
#define YAW_MANUAL_STOP_SETTLE_MS (20U)
// Static state for application
static GimbalCmd s_last_cmd;
static SensorData s_last_sensor;
static bool s_initialized = false;
static bool s_startup_position_captured = false;
static bool s_feedback_stable_seen;
static uint32_t s_feedback_stable_since_ms;
static float s_yaw_last_speed_target_rpm;
static bool s_yaw_speed_target_valid;
static bool s_scan_was_active;
static bool s_yaw_manual_stick_active;
static bool s_yaw_manual_braking;
static bool s_yaw_manual_low_speed_seen;
static uint32_t s_yaw_manual_low_speed_since_ms;
static float s_dual_yaw_cmd_ccw_rpm; /* 当前控制周期用户/扫描期望的逆时针转速，供大 yaw 连续巡航前馈。 */
static bool s_dual_yaw_spin_hold;    /* SPIN/世界自瞄稳头期间，大 yaw 切换世界系角速度闭环主动抵消底盘自转。 */
static bool s_dual_yaw_spin_was_active;
static float s_dual_yaw_world_err_deg;
static float s_dual_yaw_world_ccw_rpm;
static bool s_dual_yaw_vision_active; /* 非自旋视觉自瞄期间，允许大 yaw 按完整目标误差+速度前馈高速跟随。 */
static float s_dual_yaw_vision_err_deg;
static float s_dual_yaw_vision_vel_ccw_rpm;
static bool s_big_yaw_vision_tracking;
static bool s_big_yaw_cruise;        /* 连续转向超过死区后锁存巡航态，松手或换向退出，避免死区边界开关震荡。 */
static int8_t s_big_yaw_cruise_dir;  /* +1 逆时针巡航，-1 顺时针巡航。 */
static bool s_big_yaw_hold_valid;    /* 静止锁角标志：解锁/刹停后锁存大 yaw 当前编码，用位置环抵抗外力并回原位。 */
static float s_big_yaw_hold_ticks;   /* 静止锁存的大 yaw 目标编码 (0..8191)。 */
static bool s_big_yaw_recentering;   /* 静态回中迟滞标志：超 hold_deadband 进入，回到安全内圈退出防边缘慢蠕动。 */
static float s_big_in_minor_lpf_rpm; /* 经低通滤波的大 yaw 转速（映射至小 yaw 方向），避免 4 Hz 反作用力矩耦合振荡。 */
static uint32_t s_big_in_minor_lpf_ms;

static void big_yaw_reset_follow_state(void) {
  s_big_yaw_cruise = false;
  s_big_yaw_cruise_dir = 0;
  s_big_yaw_hold_valid = false;
  s_big_yaw_recentering = false;
  s_big_yaw_vision_tracking = false;
  s_big_in_minor_lpf_rpm = 0.0f;
  s_big_in_minor_lpf_ms = 0U;
}

static void yaw_reset_manual_stop(void) {
  s_yaw_manual_stick_active = false;
  s_yaw_manual_braking = false;
  s_yaw_manual_low_speed_seen = false;
}


static void yaw_invalidate(void);
static bool yaw_config_valid(const YawControlConfig *cfg);

/*
 * Limit the position loop's speed target before the motor speed loop runs.
 * The far zone keeps the configured tracking speed; the two inner zones
 * reduce overshoot near a stationary target.  The caller owns the base limit.
 */
static float yaw_segmented_speed_limit(const YawControlConfig *cfg,
                                       float base_limit_rpm,
                                       float angle_error_ticks) {
  if (!cfg || !isfinite(base_limit_rpm) ||
      !isfinite(angle_error_ticks)) {
    return base_limit_rpm;
  }

  float error_deg = fabsf(angle_error_ticks) * 360.0f / YAW_ENCODER_TICKS;
  float limit_rpm = base_limit_rpm;
  if (error_deg <= cfg->near_error_deg) {
    limit_rpm = fminf(limit_rpm, cfg->near_speed_rpm);
  } else if (error_deg <= cfg->approach_error_deg) {
    limit_rpm = fminf(limit_rpm, cfg->approach_speed_rpm);
  }
  return limit_rpm;
}

/* 无历史状态：前馈取本次速度内环目标，单位是电机协议原始命令刻度。
 * 0限幅直接关闭；启用后的非法参数/计算结果交由调用方停止两轴并重新对齐。
 */
static bool calculate_feedforward(const GimbalFeedforwardConfig *cfg,
                                  float speed_target_rpm, float *output) {
  *output = 0.0f;
  if (cfg->output_max == 0.0f) return true;
  if (!isfinite(cfg->output_max) || cfg->output_max < 0.0f ||
      !isfinite(cfg->velocity_gain) || !isfinite(cfg->bias) ||
      !isfinite(speed_target_rpm)) return false;
  float value = cfg->velocity_gain * speed_target_rpm + cfg->bias;
  if (!isfinite(value)) return false;
  *output = fmaxf(-cfg->output_max, fminf(value, cfg->output_max));
  return true;
}

static void yaw_clear_speed_integral(PID_Controller *pid,
                                     float speed_feedback) {
    if (!pid) return;
    pid->integral = 0.0f;
    pid->iout = 0.0f;
    pid->iterm = 0.0f;
    pid->error[0] = 0.0f;
    pid->error[1] = 0.0f;
    pid->error[2] = 0.0f;
    pid->output = 0.0f;
    pid->last_output = 0.0f;
    pid->last_dout = 0.0f;
    pid->dout = 0.0f;
    pid->last_measure = speed_feedback;
  }

  static void yaw_bleed_speed_integral(PID_Controller *pid,
                                       float speed_feedback,
                                       float factor) {
    if (!pid) return;
    pid->integral *= factor;
    pid->iout *= factor;
    pid->iterm = 0.0f;
    pid->error[0] = 0.0f;
    pid->error[1] = 0.0f;
    pid->error[2] = 0.0f;
    pid->output *= factor;
    pid->last_output *= factor;
    pid->last_dout = 0.0f;
    pid->dout = 0.0f;
    pid->last_measure = speed_feedback;
  }

/* Never close a position loop on a sample older than 100 ms. */
static bool axis_feedback_fresh(uint8_t id, uint32_t now_ms) {
  if (id == 0xFF) return true;
  MotorContext_t *motor = MotorDriver_GetContext(id);
  return motor && motor->initialized && motor->last_feedback_time != 0U &&
         (uint32_t)(now_ms - motor->last_feedback_time) <= 100U;
}

/* 大 yaw 增量与瞄准轴使用同一连续性门限，不能用过期角度补偿。 */
static bool dual_yaw_ready(const DualYawConfig *dy, uint32_t now_ms) {
  if (!dual_yaw_valid(dy) || !axis_feedback_fresh(s_yaw_motor_id, now_ms) ||
      !axis_feedback_fresh(s_minor_yaw_motor_id, now_ms)) return false;
  const MotorContext_t *big = MotorDriver_GetContext(s_yaw_motor_id);
  return big->angle_raw < 8192U && now_ms - big->last_feedback_time <= YAW_REFERENCE_MAX_GAP_MS &&
         minor_yaw_position_safe(dy);
}

/* 当配置显式将 Pitch 设为 DISABLED 时，允许单轴独立调试 Yaw 而不必篡改 Pitch 机械限位。 */
static bool pitch_control_disabled(void) {
  if (s_pitch_motor_id == 0xFF) return true;
  const MotorContext_t *pitch = MotorDriver_GetContext(s_pitch_motor_id);
  return pitch && pitch->config && pitch->config->control_mode == MOTOR_CONTROL_DISABLED;
}

/* 提取 pitch 主动运动限位与启动/反馈安全包络；未单独配安全包络时沿用主动限位。 */
static bool pitch_bounds(const MotorConfig_t *cfg,
                         float *cmd_min, float *cmd_max,
                         float *safe_min, float *safe_max) {
  if (!cfg) return false;
  float lo = cfg->limits.gm6020.angle_min;
  float hi = cfg->limits.gm6020.angle_max;
  float s_lo = cfg->limits.gm6020.safe_angle_min;
  float s_hi = cfg->limits.gm6020.safe_angle_max;
  if (s_lo == 0.0f && s_hi == 0.0f) {
    s_lo = lo;
    s_hi = hi;
  }
  if (!isfinite(lo) || !isfinite(hi) || !isfinite(s_lo) || !isfinite(s_hi) ||
      !(s_lo <= lo && lo < hi && hi <= s_hi)) {
    return false;
  }
  *cmd_min = lo;
  *cmd_max = hi;
  *safe_min = s_lo;
  *safe_max = s_hi;
  return true;
}

/* Pitch 的绝对编码超出配置安全包络时立即禁止云台输出，等待人工把机构移回安全区。 */
static bool pitch_position_safe(void) {
  if (pitch_control_disabled()) return true;
  MotorContext_t *pitch = MotorDriver_GetContext(s_pitch_motor_id);
  if (!pitch || !pitch->config || pitch->role != MOTOR_ROLE_GIMBAL_PITCH) return false;
  float cmd_min, cmd_max, safe_min, safe_max;
  if (!pitch_bounds(pitch->config, &cmd_min, &cmd_max, &safe_min, &safe_max)) return false;
  float angle = (float)pitch->angle_raw;
  return isfinite(angle) && angle >= safe_min && angle <= safe_max;
}

/*
 * The yaw/pitch coupling calculation needs two real yaw samples.  Treating the
 * encoder's power-on value as movement from zero would change the pitch target
 * on the first hold command and can make the gimbal jump during calibration.
 */
static bool s_coupling_history_valid = false;
static float s_last_coupling_yaw_angle = 0.0f;
static uint32_t s_last_coupling_yaw_time_ms = 0U;

/*
 * Capture both configured axes as one startup state.  Holding either axis
 * before its first CAN feedback could use a configured angle with a zero
 * encoder value, so the function keeps all gimbal output disabled until every
 * configured axis has reported once.
 */
static bool capture_startup_position(void) {
  const DualYawConfig *dy = dual_yaw_config();
  if (dy) {
    if (!dual_yaw_ready(dy, BspTime_NowMs())) return false;
    s_prev_big_yaw_angle = (float)MotorDriver_GetContext(s_yaw_motor_id)->angle_raw;
  }
  MotorContext_t *yaw = MotorDriver_GetContext(aim_yaw_id());
  MotorContext_t *pitch = MotorDriver_GetContext(s_pitch_motor_id);

  bool pitch_disabled = pitch_control_disabled();
  bool yaw_ready = (aim_yaw_id() == 0xFF) ||
                   (yaw && yaw->initialized && yaw->last_feedback_time != 0U);
  bool pitch_ready = pitch_disabled ||
                     (pitch && pitch->initialized &&
                      pitch->last_feedback_time != 0U);
  if (!yaw_ready || !pitch_ready) {
    return false;
  }

  float pitch_target = pitch ? (float)pitch->angle_raw : 0.0f;
  if (!pitch_disabled && pitch && pitch->config) {
    float cmd_min, cmd_max, safe_min, safe_max;
    if (!pitch_bounds(pitch->config, &cmd_min, &cmd_max, &safe_min, &safe_max)) {
      return false;
    }
    float pitch_angle = (float)pitch->angle_raw;
    /* 上电使用配置初始角；越界自动恢复对齐到实测位置并裁剪回主动工作区，避免顶止挡。 */
    if (!s_pitch_limit_fault && pitch->config->limits.gm6020.initial_angle >= 0.0f) {
      pitch_target = pitch->config->limits.gm6020.initial_angle;
    } else {
      pitch_target = fmaxf(cmd_min, fminf(pitch_angle, cmd_max));
    }
    if (pitch_angle < safe_min || pitch_angle > safe_max ||
        pitch_target < cmd_min || pitch_target > cmd_max) {
      /* 实际位置超出安全包络或启动目标超出主动工作区时，两轴保持零输出。 */
      return false;
    }
  }

  if (yaw) {
    YawReference_Seed(&s_yaw_reference, yaw->angle_raw,
                      yaw->last_feedback_time, BspTime_NowMs());
    s_yaw_mode_valid = false;
    s_scan_was_active = false;
    yaw_reset_manual_stop();
    big_yaw_reset_follow_state();
    YawDamping_Reset(&s_yaw_damping);
    yaw->angle_target = (float)yaw->angle_raw;
    yaw->angle_initialized = true;
    PID_Reset(&yaw->pid_outer);
    PID_Reset(&yaw->pid_inner);
    s_coupling_history_valid = true;
    s_last_coupling_yaw_angle = (float)yaw->angle_raw;
    s_last_coupling_yaw_time_ms = BspTime_NowMs();
  }
  if (!pitch_disabled && pitch) {
    pitch_reset_control();
    s_pitch_control_ms = BspTime_NowMs();
    s_pitch_clock_valid = true;
    pitch->angle_target = pitch_target;
    pitch->angle_initialized = true;
    PID_Reset(&pitch->pid_outer);
    PID_Reset(&pitch->pid_inner);
  }

  s_startup_position_captured = true;
  s_pitch_limit_fault = false;
  return true;
}

int16_t GimbalController_PitchControl(uint8_t id, float rate_normalized,
                                      SensorData *sensor_data, bool disable_yaw_pitch_compensation) {
  (void)sensor_data; // Not used for pitch
  MotorContext_t *c = MotorDriver_GetContext(id);
  MotorContext_t *yaw = MotorDriver_GetContext(aim_yaw_id());
  if (!c || !c->angle_initialized) {
    return 0;
  }
  if (!c->config || !isfinite(rate_normalized)) {
    yaw_invalidate();
    return 0;
  }

  const PitchControlConfig *cfg = c->config->pitch_control;
  uint32_t now = BspTime_NowMs();
  uint32_t elapsed = s_pitch_clock_valid ? now - s_pitch_control_ms : 0U;
  if (!PitchControl_ConfigValid(cfg) ||
      !isfinite(c->angle_target) || elapsed > YAW_REFERENCE_MAX_GAP_MS ||
      !axis_feedback_fresh(id, now) ||
      (uint32_t)(now - c->last_feedback_time) > YAW_REFERENCE_MAX_GAP_MS) {
    yaw_invalidate();
    return 0;
  }
  s_pitch_control_ms = now;
  s_pitch_clock_valid = true;
  /* 与yaw相同的秒积分和输入倍率；保留pitch的编码方向，不对目标绕圈。
   * 同毫秒重复调用不移动；超时不补算停机期间的杆量。 */
  float pitch_delta_ticks = c->config->direction *
      fmaxf(-1.0f, fminf(rate_normalized, 1.0f)) * cfg->manual_rate_deg_s *
      cfg->manual_stick_gain * ((float)elapsed * 0.001f) * YAW_ENCODER_TICKS / 360.0f;
  c->angle_target += pitch_delta_ticks;

  /* 旧视线耦合模型需按机械结构验证，只在配置显式开启且非自瞄时改写目标。
   * 关闭时仍跟踪相邻yaw反馈，避免重新开启时补算关闭期间的累计转角。 */
  if (yaw && yaw->angle_initialized) {
    uint32_t current_time = BspTime_NowMs();
    float current_yaw_angle = (float)yaw->angle_raw;

    if (!s_coupling_history_valid) {
      /*
       * The first valid encoder value is a reference point, not a rotation.
       * Seed the history without applying any pitch correction.
       */
      s_coupling_history_valid = true;
    } else {
      // 计算yaw角度变化（处理0-8192的环绕）
      float yaw_delta = current_yaw_angle - s_last_coupling_yaw_angle;
      if (yaw_delta > 4096.0f) {
        yaw_delta -= 8192.0f;
      } else if (yaw_delta < -4096.0f) {
        yaw_delta += 8192.0f;
      }

      // 只有当yaw有显著变化且时间间隔合理时才计算补偿
      if (c->config->limits.gm6020.enable_yaw_pitch_compensation &&
          !disable_yaw_pitch_compensation && fabsf(yaw_delta) > 1.0f &&
          (current_time - s_last_coupling_yaw_time_ms) > 0U) {
        // 获取当前pitch角度
        // 编码器一圈始终8192刻度，与机械限位及其开关无关。
        const float max_encoder = 8192.0f;
        float current_angle = (float)c->angle_raw;
        float pitch_angle_rad = (current_angle / max_encoder) * (2.0f * (float)M_PI);

        // 将yaw变化转换为弧度
        float yaw_delta_rad = (yaw_delta / 8192.0f) * (2.0f * (float)M_PI);

        // 计算pitch补偿（编码器刻度）
        // Δpitch = sin(Δyaw) * tan(pitch_current)
        float pitch_compensation_rad = sinf(yaw_delta_rad) * tanf(pitch_angle_rad);
        float pitch_compensation_ticks = pitch_compensation_rad * (max_encoder / (2.0f * (float)M_PI));

        // 应用补偿到pitch目标角度（反向补偿以抵消耦合效应）
        c->angle_target -= pitch_compensation_ticks;
      }
    }

    /* Keep the reference current even while compensation is disabled. */
    s_last_coupling_yaw_angle = current_yaw_angle;
    s_last_coupling_yaw_time_ms = current_time;
  }

  // pitch在遥控增量和耦合补偿之后统一裁剪绝对编码目标，不允许绕一圈越过限位。
  bool is_pitch_motor = (c->role == MOTOR_ROLE_GIMBAL_PITCH);
  const float max_encoder = 8192.0f;

  if (is_pitch_motor) {
    if (c->angle_target > c->config->limits.gm6020.angle_max)
      c->angle_target = c->config->limits.gm6020.angle_max;
    if (c->angle_target < c->config->limits.gm6020.angle_min)
      c->angle_target = c->config->limits.gm6020.angle_min;
  } else {
    c->angle_target = fmodf(c->angle_target, max_encoder);
    if (c->angle_target < 0.0f) c->angle_target += max_encoder;
  }

  float current_angle = (float)c->angle_raw;
  if (is_pitch_motor && !pitch_position_safe()) {
    /* 越界时不继续计算环路，避免误差展开后把命令打到电气上限。 */
    PID_Reset(&c->pid_outer);
    PID_Reset(&c->pid_inner);
    c->angle_target = current_angle;
    return 0;
  }
  if (is_pitch_motor) {
    const float endpoint_margin_ticks = 4.0f;
    float lower = c->config->limits.gm6020.angle_min;
    float upper = c->config->limits.gm6020.angle_max;
    bool pushing_lower = current_angle <= lower + endpoint_margin_ticks &&
                         pitch_delta_ticks < 0.0f;
    bool pushing_upper = current_angle >= upper - endpoint_margin_ticks &&
                         pitch_delta_ticks > 0.0f;
    if (pushing_lower || pushing_upper) {
      /* Reject only the outward joystick delta; clamp inside operational travel so a
       * resting angle inside [upper, safe_max] can never be copied back as a target. */
      c->angle_target = fmaxf(lower, fminf(current_angle, upper));
      /* 拒绝越界输入但继续制动/承重，不能在运动中直接撤掉全部输出。 */
    }
  }
  float error = c->angle_target - current_angle;
  if (error > max_encoder / 2.0f)
    error -= max_encoder;
  else if (error < -max_encoder / 2.0f)
    error += max_encoder;

  float speed_target =
      PID_CalculateDivided(&c->pid_outer, error, 0.0f, 1U);
  float pitch_vel_ff_rpm = 0.0f;
  if (is_pitch_motor && s_pitch_vision_active && s_last_cmd.vision_valid &&
      isfinite(s_last_cmd.vision_pitch_vel_rad_s)) {
    float ratio = cfg->pitch_linkage_ratio > 0.0f ? cfg->pitch_linkage_ratio : 1.0f;
    pitch_vel_ff_rpm = s_last_cmd.vision_pitch_vel_rad_s * (30.0f / (float)M_PI) / ratio;
  }
  /* 相对速度阻尼：手动/静止目标时等效原绝对阻尼；跟踪移动自瞄目标时仅阻尼速度误差，避免抵消速度前馈。 */
  speed_target -= cfg->velocity_damping_gain * ((float)c->speed_rpm - pitch_vel_ff_rpm);
  speed_target += pitch_vel_ff_rpm;
  float speed_limit = c->config->pid_outer.output_max;
  if (!isfinite(speed_target) || !isfinite(speed_limit) || speed_limit <= 0.0f) {
    yaw_invalidate();
    return 0;
  }
  speed_target = fmaxf(-speed_limit, fminf(speed_target, speed_limit));
  float feedforward;
  if (!calculate_feedforward(&c->config->feedforward, speed_target, &feedforward)) {
    yaw_invalidate();
    return 0;
  }
  /* 负载前馈不受速度目标过零/换向影响；pitch积分保留承重残差。
   * 停机/故障仍由公共停机路径清PID，不复用yaw运动积分的清理规则。 */
  float previous_iout=c->pid_inner.iout;
  float cmd=PID_Calculate(&c->pid_inner,speed_target,(float)c->speed_rpm)
      +feedforward+PitchControl_Load(cfg,current_angle);

  if (is_pitch_motor) {
    /* 重力相位使用配置的机械零点；非有限配置沿用下方双轴停机路径。 */
    float ang01 = (current_angle - c->config->limits.gm6020.gravity_zero_angle) /
                  max_encoder;
    float ang_rad = ang01 * (2.0f * (float)M_PI);
    float gravity_ff = c->config->direction *
                       c->config->limits.gm6020.gravity_compensation *
                       sinf(ang_rad);
    cmd += gravity_ff;
  }
  if (!isfinite(cmd)) {
    yaw_invalidate();
    return 0;
  }
  float max_abs = fminf((float)MotorDriver_GetCommandLimit(id),
                        c->config->pid_inner.output_max);
  /* 总输出饱和时不继续累积同向积分；前馈也不能越过原内环出力上限。 */
  if (fabsf(cmd)>max_abs && cmd*c->pid_inner.error[0]>0) {
    c->pid_inner.iout=previous_iout;
    c->pid_inner.iterm=0;
  }
  if (cmd > max_abs)
    cmd = max_abs;
  if (cmd < -max_abs)
    cmd = -max_abs;

  // Pitch PID tuning CSV (20Hz rate limited in main.c) - DISABLED for clean output
  // Format: GIM,timestamp_ms,angle_target,angle_current,speed_rpm,cmd,error,rate_scaled
  // LOG_CSV(LOG_TAG_GIM, "PITCH,%.2f,%.2f,%d,%.2f,%.2f,%.2f",
  //         c->angle_target,
  //         current_angle,
  //         c->speed_rpm,
  //         cmd,
  //         error,
  //         rate_normalized * 300.0f);

  return (int16_t)cmd;
}

/* 配置无效时禁止出力，不能静默回退到旧的按回调次数累加。 */
static bool yaw_config_valid(const YawControlConfig *cfg) {
  return cfg && YawDamping_ConfigValid(cfg) && isfinite(cfg->manual_rate_deg_s) && cfg->manual_rate_deg_s > 0.0f &&
      isfinite(cfg->manual_speed_rpm) && cfg->manual_speed_rpm > 0.0f &&
      isfinite(cfg->manual_stop_speed_rpm) && cfg->manual_stop_speed_rpm >= 0.0f &&
      cfg->manual_stop_speed_rpm <= cfg->manual_speed_rpm &&
      isfinite(cfg->vision_speed_rpm) && cfg->vision_speed_rpm > 0.0f &&
      isfinite(cfg->far_damping_gain) && cfg->far_damping_gain >= 0.0f &&
      isfinite(cfg->approach_damping_gain) && cfg->approach_damping_gain >= 0.0f &&
      isfinite(cfg->near_damping_gain) && cfg->near_damping_gain >= 0.0f &&
      isfinite(cfg->manual_stick_gain) && cfg->manual_stick_gain > 0.0f &&
      isfinite(cfg->brake_speed_rpm) && cfg->brake_speed_rpm >= 0.0f &&
      cfg->brake_speed_rpm >= cfg->near_speed_rpm &&
      isfinite(cfg->approach_error_deg) && cfg->approach_error_deg > 0.0f &&
      isfinite(cfg->near_error_deg) && cfg->near_error_deg >= 0.0f &&
      cfg->near_error_deg <= cfg->approach_error_deg &&
      isfinite(cfg->approach_speed_rpm) && cfg->approach_speed_rpm > 0.0f &&
      isfinite(cfg->near_speed_rpm) && cfg->near_speed_rpm > 0.0f &&
      cfg->near_speed_rpm <= cfg->approach_speed_rpm;
}

static void yaw_invalidate(void) {
  pitch_reset_control();
  YawDamping_Reset(&s_yaw_damping);
  s_yaw_reference.valid = false;
  s_yaw_mode_valid = false;
  s_startup_position_captured = false;
  s_yaw_last_speed_target_rpm = 0.0f;
  s_scan_was_active = false;
  yaw_reset_manual_stop();
  s_feedback_stable_seen = false;
}

int16_t GimbalController_YawControlWithCompensation(float rate_normalized,
                                                    SensorData *sensor_data,
                                                    YawControlMode mode) {
  MotorContext_t *yaw = MotorDriver_GetContext(aim_yaw_id());
  if (!yaw || !yaw->angle_initialized || !yaw->config) {
    yaw_invalidate();
    return 0;
  }
  const YawControlConfig *cfg = yaw->config->yaw_control;
  s_dual_yaw_cmd_ccw_rpm = 0.0f;
  s_dual_yaw_spin_hold = false;
  s_dual_yaw_world_err_deg = 0.0f;
  s_dual_yaw_world_ccw_rpm = 0.0f;
  s_dual_yaw_vision_active = false;
  s_dual_yaw_vision_err_deg = 0.0f;
  s_dual_yaw_vision_vel_ccw_rpm = 0.0f;
  /* 所有位置模式共用电机配置中的同一套串级PID。 */
  PID_Controller *outer_pid = &yaw->pid_outer;
  PID_Controller *inner_pid = &yaw->pid_inner;
  float dt_s;
  if (!yaw_config_valid(cfg) || !isfinite(rate_normalized) ||
      (unsigned)mode > YAW_CONTROL_SPIN ||
      !YawReference_Update(&s_yaw_reference, yaw->angle_raw, yaw->speed_rpm,
                            yaw->last_feedback_time, BspTime_NowMs(), &dt_s)) {
    yaw_invalidate();
    return 0;
  }

  const DualYawConfig *dy = dual_yaw_config();
  /* 小 yaw 的软限位依赖位置环，不能旁路。 */
  if (dy && cfg->speed_loop_only) {
    yaw_invalidate();
    return 0;
  }
  /* 速度调试只用电机RPM；视觉和spin位置目标不能偷偷闭合另一条位置环。 */
  if (cfg->speed_loop_only) {
    if (mode != YAW_CONTROL_MANUAL) rate_normalized = 0.0f;
    mode = YAW_CONTROL_MANUAL;
  }
  bool vision_world = (mode == YAW_CONTROL_VISION && s_last_cmd.vision_absolute_world);
  bool vision_world_spin = vision_world && s_last_cmd.yaw_rate_memo > 0.5f;
  if ((mode == YAW_CONTROL_VISION && !isfinite(s_last_cmd.vision_yaw_err_rad)) ||
      (vision_world && (!sensor_data || !isfinite(sensor_data->yaw_total_angle))) ||
      (vision_world_spin && (!sensor_data || !isfinite(sensor_data->g_gz))) ||
      (mode == YAW_CONTROL_SPIN &&
       (!sensor_data || !isfinite(sensor_data->yaw_total_angle) ||
        !isfinite(sensor_data->g_gz) || !isfinite(s_last_cmd.yaw_target_memo)))) {
    yaw_invalidate();
    return 0;
  }
  float imu_sign = dy ? (float)dy->minor_ccw_sign : 1.0f;
  bool use_imu_speed = (mode == YAW_CONTROL_SPIN) || vision_world_spin;
  float imu_gz = (vision_world_spin && sensor_data->imu_valid && isfinite(sensor_data->g_gz_cal))
                     ? sensor_data->g_gz_cal
                     : (sensor_data ? sensor_data->g_gz : 0.0f);
  float speed_feedback = use_imu_speed ?
      imu_sign * imu_gz * 30.0f / (float)M_PI : (float)yaw->speed_rpm;
  bool mode_changed = !s_yaw_mode_valid || mode != s_yaw_mode;
  if (mode_changed) {
    yaw_reset_manual_stop();
    big_yaw_reset_follow_state();
    YawDamping_Reset(&s_yaw_damping);
    s_yaw_reference.target_ticks = s_yaw_reference.position_ticks;
    PID_Reset(outer_pid);
    PID_Reset(inner_pid);
    /* 模式切换以当前速度初始化D历史，避免运动中从零测量产生尖峰。 */
    inner_pid->last_measure = speed_feedback;
    if (mode == YAW_CONTROL_SPIN) {
      float error_deg = s_last_cmd.yaw_target_memo - sensor_data->yaw_total_angle;
      float nearest_deg = YawReference_Wrap((error_deg + 180.0f) *
                                            YAW_ENCODER_TICKS / 360.0f) *
                          360.0f / YAW_ENCODER_TICKS - 180.0f;
      s_spin_turn_offset_deg = nearest_deg - error_deg;
    }
    s_yaw_mode = mode;
    s_yaw_mode_valid = true;
  }

  float rpm_limit = cfg->manual_speed_rpm;
  bool yaw_vision_reanchored = false;
  if (mode == YAW_CONTROL_MANUAL) {
    bool scan_active = isfinite(s_last_cmd.yaw_speed_cap_rpm) && s_last_cmd.yaw_speed_cap_rpm > 0.0f;
    bool scan_ended = s_scan_was_active && !scan_active;
    if (scan_ended) {
      PID_Reset(outer_pid); /* Drop the divided loop’s held scan speed immediately. */
      YawDamping_Reset(&s_yaw_damping);
      /* An explicit stop or expired SX command holds the measured angle,
       * rather than chasing the last scan target after the rate becomes zero. */
      s_yaw_reference.target_ticks = s_yaw_reference.position_ticks;
      if (!cfg->speed_loop_only && cfg->manual_stop_speed_rpm > 0.0f && rate_normalized == 0.0f) {
        /* 扫描/网页松手停止同样先零速刹停再锁角，防止大 yaw 惯性刹停阶段产生枪口反向回拉。 */
        s_yaw_manual_stick_active = false;
        s_yaw_manual_braking = true;
        s_yaw_manual_low_speed_seen = false;
      }
    }
    s_scan_was_active = scan_active;
    bool manual_stop_enabled = !cfg->speed_loop_only &&
        cfg->manual_stop_speed_rpm > 0.0f && !scan_active;
    if (!manual_stop_enabled) yaw_reset_manual_stop();
    if (manual_stop_enabled) {
      if (rate_normalized != 0.0f) {
        if (s_yaw_manual_braking) {
          /* A new stick command takes over from measured position, never the
           * pre-release target that may be far ahead of the motor. */
          s_yaw_reference.target_ticks = s_yaw_reference.position_ticks;
          PID_Reset(outer_pid);
          YawDamping_Reset(&s_yaw_damping);
          s_yaw_manual_braking = false;
          s_yaw_manual_low_speed_seen = false;
        }
        s_yaw_manual_stick_active = true;
      } else {
        if (s_yaw_manual_stick_active) {
          /* The integrated target can lead the motor by many degrees. On
           * release, command zero RPM before latching a new hold position. */
          s_yaw_reference.target_ticks = s_yaw_reference.position_ticks;
          PID_Reset(outer_pid);
          YawDamping_Reset(&s_yaw_damping);
          s_yaw_manual_braking = true;
          s_yaw_manual_low_speed_seen = false;
        }
        s_yaw_manual_stick_active = false;
        if (s_yaw_manual_braking) {
          uint32_t now_ms = BspTime_NowMs();
          float stop_speed_rpm = fabsf(speed_feedback);
          if (dy) {
            const MotorContext_t *big = MotorDriver_GetContext(s_yaw_motor_id);
            if (big && isfinite((float)big->speed_rpm)) {
              stop_speed_rpm = fmaxf(stop_speed_rpm, fabsf((float)big->speed_rpm));
            }
          }
          if (stop_speed_rpm <= cfg->manual_stop_speed_rpm) {
            if (!s_yaw_manual_low_speed_seen) {
              s_yaw_manual_low_speed_since_ms = now_ms;
              s_yaw_manual_low_speed_seen = true;
            } else if ((uint32_t)(now_ms - s_yaw_manual_low_speed_since_ms) >=
                       YAW_MANUAL_STOP_SETTLE_MS) {
              s_yaw_reference.target_ticks = s_yaw_reference.position_ticks;
              PID_Reset(outer_pid);
              YawDamping_Reset(&s_yaw_damping);
              yaw_clear_speed_integral(inner_pid, speed_feedback);
              s_yaw_manual_braking = false;
              s_yaw_manual_low_speed_seen = false;
            }
          } else {
            s_yaw_manual_low_speed_seen = false;
          }
        }
      }
    }
    /* 手动目标独立积分；目标角不再被实际位置或分段阈值裁剪。 */
    YawReference_Advance(&s_yaw_reference, rate_normalized, cfg->manual_rate_deg_s,
                          mode_changed ? 0.0f : dt_s, cfg->manual_stick_gain);
    if (scan_active) {
      /* Bound the target lead to about one sixth of a second at the
       * requested speed. Keep 10 degrees for slower localization scans;
       * 120 deg/s needs 20 degrees so the position loop can ask for 20 RPM. */
      float lead_deg = fmaxf(10.0f, s_last_cmd.yaw_speed_cap_rpm);
      float lead = lead_deg * YAW_ENCODER_TICKS / 360.0f;
      s_yaw_reference.target_ticks = fmaxf(s_yaw_reference.position_ticks - lead,
          fminf(s_yaw_reference.target_ticks, s_yaw_reference.position_ticks + lead));
    }
    if (scan_active) {
      rpm_limit = fminf(rpm_limit, s_last_cmd.yaw_speed_cap_rpm);
    }
    if (dy && !s_yaw_manual_braking && fabsf(rate_normalized) > 1e-4f) {
      float req_rpm = fmaxf(-1.0f, fminf(rate_normalized, 1.0f)) *
                      cfg->manual_rate_deg_s * cfg->manual_stick_gain / 6.0f;
      req_rpm = fmaxf(-rpm_limit, fminf(req_rpm, rpm_limit));
      s_dual_yaw_cmd_ccw_rpm = req_rpm * (float)dy->minor_ccw_sign;
    }
  } else if (mode == YAW_CONTROL_VISION) {
    s_scan_was_active = false;
    float unclipped_vision_err_ccw_deg = 0.0f;
    if (vision_world) {
      /* SP 世界系绝对目标：每拍按当前 IMU 世界航向解最短弧误差，天然抑制底盘/大yaw扰动。 */
      float target_yaw_deg = s_last_cmd.vision_yaw_err_rad * (180.0f / (float)M_PI);
      float err_deg = remainderf(target_yaw_deg - sensor_data->yaw_total_angle, 360.0f);
      unclipped_vision_err_ccw_deg = err_deg;
      s_yaw_reference.target_ticks = s_yaw_reference.position_ticks +
          imu_sign * err_deg * (YAW_ENCODER_TICKS / 360.0f);
      if (vision_world_spin) {
        s_dual_yaw_spin_hold = true;
        s_dual_yaw_world_err_deg = err_deg;
        s_dual_yaw_world_ccw_rpm = imu_gz * (30.0f / (float)M_PI);
      }
      s_yaw_vision_frame = s_last_cmd.vision_frame;
      yaw_vision_reanchored = true;
    } else if (mode_changed || s_yaw_vision_frame != s_last_cmd.vision_frame) {
      /* 旧 Seasky 相对误差：一帧误差只生成一次绝对目标，等待下帧时不随实际位置重新锚定。 */
      s_yaw_reference.target_ticks = s_yaw_reference.position_ticks +
          s_last_cmd.vision_yaw_err_rad * YAW_ENCODER_TICKS / (2.0f * (float)M_PI);
      s_yaw_vision_frame = s_last_cmd.vision_frame;
      yaw_vision_reanchored = true;
    }
    if (!vision_world) {
      unclipped_vision_err_ccw_deg = (s_yaw_reference.target_ticks - s_yaw_reference.position_ticks) *
          (360.0f / YAW_ENCODER_TICKS) * imu_sign;
    }
    if (dy && !vision_world_spin) {
      s_dual_yaw_vision_active = true;
      s_dual_yaw_vision_err_deg = unclipped_vision_err_ccw_deg;
      if (isfinite(s_last_cmd.vision_yaw_vel_rad_s)) {
        s_dual_yaw_vision_vel_ccw_rpm = s_last_cmd.vision_yaw_vel_rad_s * (30.0f / (float)M_PI);
      }
    }
    rpm_limit = cfg->vision_speed_rpm;
  } else {
    s_scan_was_active = false;
    /* 世界航向目标只在进入spin时建立一次；持续保留误差，
     * 让云台始终追踪最初锁存的世界角度，不接受漂移后的角度重定位。 */
    float error_deg = s_last_cmd.yaw_target_memo - sensor_data->yaw_total_angle +
                      s_spin_turn_offset_deg;
    s_yaw_reference.target_ticks = s_yaw_reference.position_ticks +
                                  imu_sign * error_deg * YAW_ENCODER_TICKS / 360.0f;
    s_dual_yaw_spin_hold = true;
    s_dual_yaw_world_err_deg = error_deg;
    s_dual_yaw_world_ccw_rpm = imu_gz * (30.0f / (float)M_PI);
    /* SPIN与遥控共用manual速度上限；底盘自转速度不由此参数决定。 */
  }
  if (!isfinite(s_yaw_reference.target_ticks) || !isfinite(speed_feedback)) {
    yaw_invalidate();
    return 0;
  }
  if (dy) {
    const MotorContext_t *big = MotorDriver_GetContext(s_yaw_motor_id);
    float delta = remainderf((float)big->angle_raw - s_prev_big_yaw_angle, YAW_ENCODER_TICKS);
    s_prev_big_yaw_angle = (float)big->angle_raw;
    /* 大 yaw 已完成的转角从小 yaw 既有目标中扣除；新视觉帧重锚或松手刹停阶段不扣除，避免刹停滑行变成回拉误差。 */
    if (mode != YAW_CONTROL_SPIN && !yaw_vision_reanchored && !s_yaw_manual_braking)
      s_yaw_reference.target_ticks -= delta * (-RobotConfig_Get()->chassis_follow->yaw_ccw_sign) *
                                      dy->minor_ccw_sign;
    float center = s_yaw_reference.position_ticks - minor_offset_ticks(dy, yaw);
    float range = dy->minor_half_range_deg * (YAW_ENCODER_TICKS / 360.0f);
    s_yaw_reference.target_ticks = fmaxf(center - range,
        fminf(s_yaw_reference.target_ticks, center + range));
  }
  yaw->angle_target = YawReference_Wrap(s_yaw_reference.target_ticks);
  float angle_error = s_yaw_reference.target_ticks - s_yaw_reference.position_ticks;
  if (fabsf(angle_error) < 0.02f) angle_error = 0.0f;
  float speed_target;
  if (s_yaw_manual_braking) {
    /* The position loop is intentionally bypassed until the rotor settles. */
    speed_target = 0.0f;
  } else if (cfg->speed_loop_only) {
    /* 暂时旁路下面的位置PID；回中目标是0 RPM，不是零电流或锁位置。 */
    speed_target = fmaxf(-1.0f, fminf(rate_normalized, 1.0f)) *
                   cfg->manual_rate_deg_s / 6.0f;
  } else {
    speed_target = PID_CalculateDivided(outer_pid, 0.0f, -angle_error,
                                        PID_YAW_OUTER_DIVIDER);
  }
  float big_in_minor_rpm = 0.0f;
  float big_in_minor_decouple_rpm = 0.0f;
  if (dy && !use_imu_speed && !cfg->speed_loop_only && !s_yaw_manual_braking) {
    const MotorContext_t *big = MotorDriver_GetContext(s_yaw_motor_id);
    if (big && isfinite((float)big->speed_rpm)) {
      big_in_minor_rpm = (float)big->speed_rpm *
          (-RobotConfig_Get()->chassis_follow->yaw_ccw_sign) * (float)dy->minor_ccw_sign;
      uint32_t now_ms = BspTime_NowMs();
      if (s_big_in_minor_lpf_ms == 0U || (uint32_t)(now_ms - s_big_in_minor_lpf_ms) > 50U) {
        s_big_in_minor_lpf_rpm = big_in_minor_rpm;
      } else {
        float dt_s = (float)(uint32_t)(now_ms - s_big_in_minor_lpf_ms) * 0.001f;
        if (dt_s > 0.0f) {
          /* 25 ms 低通滤除大/小 yaw 4 Hz 反作用力矩振荡，保留 0.90 速度解耦以吸收停手滑行与回中。 */
          float alpha = dt_s / (0.025f + dt_s);
          s_big_in_minor_lpf_rpm += alpha * (big_in_minor_rpm - s_big_in_minor_lpf_rpm);
        }
      }
      s_big_in_minor_lpf_ms = now_ms;
      big_in_minor_decouple_rpm = (mode == YAW_CONTROL_VISION)
          ? (0.90f * s_big_in_minor_lpf_rpm)
          : big_in_minor_rpm;
    }
  } else {
    s_big_in_minor_lpf_rpm = 0.0f;
    s_big_in_minor_lpf_ms = 0U;
  }
  float vision_vel_ff_rpm = 0.0f;
  if (mode == YAW_CONTROL_VISION && !cfg->speed_loop_only && !s_yaw_manual_braking &&
      isfinite(s_last_cmd.vision_yaw_vel_rad_s) &&
      fabsf(s_last_cmd.vision_yaw_vel_rad_s) > 1e-4f) {
    vision_vel_ff_rpm = imu_sign * s_last_cmd.vision_yaw_vel_rad_s * (30.0f / (float)M_PI);
    vision_vel_ff_rpm = fmaxf(-cfg->vision_speed_rpm, fminf(vision_vel_ff_rpm, cfg->vision_speed_rpm));
    /* 小 yaw 接近软限位时平滑衰减向外速度前馈，防止高速目标前馈顶穿 ±9° 软限位撞向硬止挡。 */
    if (dy) {
      float off_ticks = minor_offset_ticks(dy, yaw);
      float off_deg = fabsf(off_ticks) * (360.0f / YAW_ENCODER_TICKS);
      if (vision_vel_ff_rpm * off_ticks > 0.0f && off_deg > dy->minor_half_range_deg - 1.5f) {
        float scale = fmaxf(0.0f, (dy->minor_half_range_deg - off_deg) / 1.5f);
        vision_vel_ff_rpm *= scale;
      }
    }
  }
  if (!cfg->speed_loop_only && !s_yaw_manual_braking) {
    /* 控制算法共用，目标与速度必须处于同一参考系：SPIN使用世界航向
     * 和IMU RPM。自瞄高速追踪时仅对相对目标速度误差施加阻尼，不抵消速度前馈。 */
    float damping_target = mode == YAW_CONTROL_SPIN
        ? imu_sign * (s_last_cmd.yaw_target_memo + s_spin_turn_offset_deg) * YAW_ENCODER_TICKS / 360.0f
        : (vision_world
            ? imu_sign * s_last_cmd.vision_yaw_err_rad * YAW_ENCODER_TICKS / (2.0f * (float)M_PI)
            : s_yaw_reference.target_ticks);
    float damping_speed = speed_feedback;
    if (mode == YAW_CONTROL_VISION) {
      damping_speed = speed_feedback + big_in_minor_rpm - vision_vel_ff_rpm;
    }
    speed_target -= YawDamping_Update(&s_yaw_damping, cfg,
        angle_error * 360.0f / YAW_ENCODER_TICKS, damping_speed,
        damping_target) * damping_speed;
  } else {
    YawDamping_Reset(&s_yaw_damping);
  }
  bool reverse_braking = !cfg->speed_loop_only && !s_yaw_manual_braking &&
                         fabsf(speed_feedback) > YAW_STOP_SPEED_EPS_RPM &&
                         speed_target * speed_feedback < 0.0f;
  float selected_rpm_limit = rpm_limit;
  if (!cfg->speed_loop_only && !s_yaw_manual_braking) {
    rpm_limit = yaw_segmented_speed_limit(cfg, rpm_limit, angle_error);
    selected_rpm_limit = rpm_limit;
    if (reverse_braking) {
      /* Keep normal tracking segmented, but cap the reverse target itself. */
      selected_rpm_limit = fmaxf(selected_rpm_limit, cfg->brake_speed_rpm);
      speed_target = fmaxf(-cfg->brake_speed_rpm,
                           fminf(speed_target, cfg->brake_speed_rpm));
    }
  }
  if (fabsf(vision_vel_ff_rpm) > 1e-4f) {
    speed_target += vision_vel_ff_rpm;
    /* 跟踪高速移动目标时允许近零区速度上限抬升到前馈所需转速（仍受 vision_speed_rpm 约束）。 */
    selected_rpm_limit = fmaxf(selected_rpm_limit, fabsf(vision_vel_ff_rpm));
  }
  /* Apply the scan cap after the normal tracking and braking limits. */
  if (mode == YAW_CONTROL_MANUAL && isfinite(s_last_cmd.yaw_speed_cap_rpm) &&
      s_last_cmd.yaw_speed_cap_rpm > 0.0f) {
    selected_rpm_limit = fminf(selected_rpm_limit,
                               s_last_cmd.yaw_speed_cap_rpm);
  }
  /* 双 yaw 运动学速度解耦：大 yaw 转动（含松手惯性滑行与回中）时直接给小 yaw 叠加反向速度前馈，
   * 视觉/鼠标模式使用低通+0.65增益，避免小 yaw 急反转反作用力矩与大 yaw 速度反馈形成 4 Hz 卡顿耦合。 */
  if (dy && !use_imu_speed && !cfg->speed_loop_only && !s_yaw_manual_braking) {
    speed_target -= big_in_minor_decouple_rpm;
    float max_cap = (mode == YAW_CONTROL_VISION) ? cfg->vision_speed_rpm : cfg->manual_speed_rpm;
    selected_rpm_limit = fminf(max_cap,
                               fmaxf(selected_rpm_limit, fabsf(big_in_minor_decouple_rpm) + 5.0f));
  }
  speed_target = fmaxf(-selected_rpm_limit,
                       fminf(speed_target, selected_rpm_limit));
  /* 软限位硬门禁：小 yaw 已在或超出 ±minor_half_range_deg 时，禁止前馈或解耦输出任何继续向外速度。 */
  if (dy && !cfg->speed_loop_only && !s_yaw_manual_braking) {
    float off_ticks = minor_offset_ticks(dy, yaw);
    float range_ticks = dy->minor_half_range_deg * (YAW_ENCODER_TICKS / 360.0f);
    if (fabsf(off_ticks) >= range_ticks && speed_target * off_ticks > 0.0f) {
      speed_target = 0.0f;
    }
  }

  /* Validate even at standstill, where the zero-output path skips the PID. */
  float feedforward;
  if (!calculate_feedforward(&yaw->config->feedforward, speed_target, &feedforward)) {
    yaw_invalidate();
    return 0;
  }

  bool target_is_zero =
      fabsf(speed_target) <= YAW_TARGET_ZERO_EPS_RPM;

  bool entered_zero =
      target_is_zero &&
      (!s_yaw_speed_target_valid ||
       fabsf(s_yaw_last_speed_target_rpm) > YAW_TARGET_ZERO_EPS_RPM);

  bool reversed =
      s_yaw_speed_target_valid &&
      s_yaw_last_speed_target_rpm > YAW_TARGET_ZERO_EPS_RPM &&
      speed_target < -YAW_TARGET_ZERO_EPS_RPM;

  reversed = reversed ||
      (s_yaw_speed_target_valid &&
       s_yaw_last_speed_target_rpm < -YAW_TARGET_ZERO_EPS_RPM &&
       speed_target > YAW_TARGET_ZERO_EPS_RPM);

  if (entered_zero) {
    yaw_clear_speed_integral(inner_pid, speed_feedback);
  }

  if (reversed) {
    yaw_bleed_speed_integral(inner_pid,
                             speed_feedback,
                             YAW_REVERSE_INTEGRAL_FACTOR);
  }

  /*
   * 目标为0且电机已经基本停止时，不再让Ki积累静止噪声，
   * 也不保留上一方向的残余电流。
   */
  if (target_is_zero &&
      fabsf(speed_feedback) <= YAW_STOP_SPEED_EPS_RPM) {
    yaw_clear_speed_integral(inner_pid, speed_feedback);
    /* This branch skips PID_Calculate; publish this sample, not its old target. */
    inner_pid->target = speed_target;
    inner_pid->actual = speed_feedback;
    inner_pid->pout = 0.0f;
    inner_pid->dt = 0.0f;
    /* Restart must not integrate time spent in the stationary bypass. */
    inner_pid->last_time_us = BspTime_NowUs();

    s_yaw_last_speed_target_rpm = speed_target;
    s_yaw_speed_target_valid = true;
    return 0;
  }

  /* 用已校验且按模式限速后的目标做前馈；总输出饱和时回退同向积分，防抗风积分饱和。 */
  float previous_iout = inner_pid->iout;
  float current = PID_Calculate(inner_pid, speed_target, speed_feedback)
                + feedforward;
  if (!isfinite(current)) {
    yaw_invalidate();
    return 0;
  }
  float limit = fminf((float)MotorDriver_GetCommandLimit(aim_yaw_id()),
                      inner_pid->output_max);
  if (fabsf(current) > limit && current * inner_pid->error[0] > 0.0f) {
    inner_pid->iout = previous_iout;
    inner_pid->iterm = 0.0f;
  }
  int16_t command = (int16_t)fmaxf(-limit, fminf(current, limit));

  s_yaw_last_speed_target_rpm = speed_target;
  s_yaw_speed_target_valid = true;

  return command;
}

/**
 * @brief 计算并显示云台倾斜角度补偿值
 *
 * 当云台pitch轴倾斜时，为了锁定地面目标，需要计算yaw角度补偿
 * 补偿量 = atan(sin(yaw_delta) * tan(pitch))
 *
 * 物理模型：
 * - 云台高度：30cm
 * - pitch角度：θ_p (正值向上)
 * - yaw旋转：θ_y
 * - 当yaw旋转时，由于pitch不为0，会产生垂直方向的指向偏移
 */
void GimbalController_CalculateAndDisplayCompensation(void) {
  static uint32_t last_update_time = 0;
  uint32_t current_time = BspTime_NowMs();

  // 限制更新频率，避免刷屏
  if (current_time - last_update_time < COMPENSATION_UPDATE_RATE_MS) {
    return;
  }
  last_update_time = current_time;

  // 获取pitch和yaw电机上下文
  MotorContext_t *pitch = MotorDriver_GetContext(s_pitch_motor_id);
  MotorContext_t *yaw = MotorDriver_GetContext(aim_yaw_id());

  if (!pitch || !pitch->angle_initialized || !yaw || !yaw->angle_initialized) {
    return;
  }
  /* 配置关闭时不计算或显示旧耦合模型，避免误认为仍在应用补偿。 */
  if (!pitch->config || !pitch->config->limits.gm6020.enable_yaw_pitch_compensation) {
    return;
  }

  // 计算当前pitch角度（弧度）
  const float max_encoder_pitch = 8192.0f;
  float pitch_angle_normalized = (float)pitch->angle_raw / max_encoder_pitch;
  float pitch_angle_rad = pitch_angle_normalized * (2.0f * (float)M_PI);
  float pitch_angle_deg = pitch_angle_rad * 180.0f / (float)M_PI;

  // 计算当前yaw角度（度）
  float max_encoder_yaw = (yaw->config->limits.gm6020.angle_max > 0.0f)
                            ? yaw->config->limits.gm6020.angle_max
                            : 8192.0f;
  float yaw_angle_deg = ((float)yaw->angle_raw / max_encoder_yaw) * 360.0f;

  // 计算目标水平距离（假设目标在地面上）
  // tan(pitch) = height / distance
  // distance = height / tan(pitch)
  float target_distance_cm = 0.0f;
  float pitch_for_distance = pitch_angle_rad;

  if (fabsf(pitch_for_distance) > 0.01f) { // 避免除零
    target_distance_cm = GIMBAL_HEIGHT_CM / tanf(pitch_for_distance);
  }

  // 计算yaw旋转1度时的补偿量
  // 当pitch不为0时，yaw旋转会导致俯仰角度的视觉偏移
  // 补偿公式：Δpitch ≈ sin(Δyaw) * tan(pitch)
  float yaw_delta_rad = 1.0f * (float)M_PI / 180.0f; // 1度
  float pitch_compensation_rad = sinf(yaw_delta_rad) * tanf(pitch_angle_rad);
  float pitch_compensation_deg = pitch_compensation_rad * 180.0f / (float)M_PI;

  // 计算yaw补偿（用于保持指向同一目标）
  // 当pitch角度改变时，如果要保持指向相同水平距离的点
  // yaw角度需要微调
  float yaw_compensation_per_pitch_deg = 0.0f;
  if (fabsf(cosf(pitch_angle_rad)) > 0.01f) {
    // Δyaw ≈ sin(pitch) * Δpitch / cos(pitch)
    yaw_compensation_per_pitch_deg = sinf(pitch_angle_rad) / cosf(pitch_angle_rad);
  }

  // 显示补偿信息
  USB_CDC_Printf("\r\n=== 云台角度补偿计算 ===\r\n");
  USB_CDC_Printf("云台高度: %.1f cm\r\n", GIMBAL_HEIGHT_CM);
  USB_CDC_Printf("当前Pitch角度: %.2f° (%.4f rad)\r\n", pitch_angle_deg, pitch_angle_rad);
  USB_CDC_Printf("当前Yaw角度: %.2f°\r\n", yaw_angle_deg);

  // 显示pitch控制模式
  if (s_last_cmd.vision_valid) {
    USB_CDC_Printf("Pitch控制: 遥控器手动 (自瞄时视觉不控制pitch)\r\n");
  } else {
    USB_CDC_Printf("Pitch控制: 遥控器手动 + Yaw-Pitch耦合补偿\r\n");
  }

  if (fabsf(pitch_for_distance) > 0.01f && target_distance_cm > 0.0f) {
    USB_CDC_Printf("目标水平距离: %.1f cm\r\n", target_distance_cm);
  } else if (target_distance_cm < 0.0f) {
    USB_CDC_Printf("目标水平距离: %.1f cm (目标在云台后方)\r\n", -target_distance_cm);
  } else {
    USB_CDC_Printf("目标水平距离: 无穷远 (pitch≈0°)\r\n");
  }

  USB_CDC_Printf("\r\n补偿值:\r\n");
  USB_CDC_Printf("- Yaw旋转1°时的Pitch耦合: %.4f° (%.6f rad)\r\n",
                 pitch_compensation_deg, pitch_compensation_rad);
  USB_CDC_Printf("- Pitch变化1°时需要的Yaw补偿系数: %.4f\r\n",
                 yaw_compensation_per_pitch_deg);

  // 计算实际补偿到编码器刻度
  float pitch_comp_ticks = pitch_compensation_rad * (max_encoder_pitch / (2.0f * (float)M_PI));
  USB_CDC_Printf("- Yaw旋转1°的Pitch补偿(编码器刻度): %.2f ticks\r\n", pitch_comp_ticks);

  USB_CDC_Printf("========================\r\n\r\n");

  // 记录到日志（CSV格式，便于后续分析）
  LOG_CSV(LOG_TAG_GIM, "COMPENSATION,%.2f,%.2f,%.1f,%.4f,%.4f,%.2f",
          pitch_angle_deg,
          yaw_angle_deg,
          target_distance_cm,
          pitch_compensation_deg,
          yaw_compensation_per_pitch_deg,
          pitch_comp_ticks);
}

// Application layer: Message subscription callbacks
static void stop_axis(uint8_t id) {
  if (id == 0xFF) return;
  if (id == s_yaw_motor_id) {
    big_yaw_reset_follow_state();
    s_dual_yaw_spin_was_active = false;
  }
  MotorContext_t *motor = MotorDriver_GetContext(id);
  if (motor) {
    PID_Reset(&motor->pid_outer);
    PID_Reset(&motor->pid_inner);
    motor->angle_target = (float)motor->angle_raw;
  }
  command_axis(id, 0);
}

static bool big_yaw_follow(const DualYawConfig *dy, int16_t *command) {
  MotorContext_t *big = MotorDriver_GetContext(s_yaw_motor_id);
  const MotorContext_t *minor = MotorDriver_GetContext(s_minor_yaw_motor_id);
  float offset_deg = minor_offset_ticks(dy, minor) * (360.0f / YAW_ENCODER_TICKS) *
                     dy->minor_ccw_sign;
  float big_sign = -(float)RobotConfig_Get()->chassis_follow->yaw_ccw_sign;

  /* 小陀螺/世界稳头模式：大 yaw 在世界系下主动抵消底盘自转并拉回小 yaw 中位，
   * 避免 ±13.7° 窄行程小 yaw 在底盘旋转下迅速撞限位；反电动势前馈按转子相对底盘转速补偿。 */
  if (s_dual_yaw_spin_hold) {
    if (!s_dual_yaw_spin_was_active) {
      big_yaw_reset_follow_state();
      yaw_clear_speed_integral(&big->pid_inner, (float)big->speed_rpm);
      s_dual_yaw_spin_was_active = true;
    }
    float big_world_err_deg = s_dual_yaw_world_err_deg + offset_deg;
    float big_world_target_ccw_rpm = fmaxf(-dy->follow_max_rpm,
        fminf(big_world_err_deg * 2.5f, dy->follow_max_rpm));
    float minor_rel_ccw_rpm = (float)minor->speed_rpm * (float)dy->minor_ccw_sign;
    float big_world_actual_ccw_rpm = s_dual_yaw_world_ccw_rpm - minor_rel_ccw_rpm;
    float target = big_world_target_ccw_rpm * big_sign;
    float actual = big_world_actual_ccw_rpm * big_sign;
    if (!big->config || !isfinite(target) || !isfinite(actual)) return false;
    float bemf_ff = 0.0f;
    if (big->config->feedforward.output_max > 0.0f) {
      if (!isfinite(big->config->feedforward.velocity_gain) ||
          !isfinite(big->config->feedforward.output_max) ||
          big->config->feedforward.output_max < 0.0f) return false;
      float ff_raw = 0.75f * big->config->feedforward.velocity_gain * (float)big->speed_rpm;
      bemf_ff = fmaxf(-big->config->feedforward.output_max,
                      fminf(ff_raw, big->config->feedforward.output_max));
    }
    float previous_iout = big->pid_inner.iout;
    float output = PID_Calculate(&big->pid_inner, target, actual) + bemf_ff;
    float limit = fminf((float)MotorDriver_GetCommandLimit(s_yaw_motor_id),
                        big->pid_inner.output_max);
    if (!isfinite(output) || limit <= 0.0f) return false;
    if (fabsf(output) > limit && output * big->pid_inner.error[0] > 0.0f) {
      big->pid_inner.iout = previous_iout;
      big->pid_inner.iterm = 0.0f;
    }
    *command = (int16_t)fmaxf(-limit, fminf(output, limit));
    return true;
  }
  if (s_dual_yaw_spin_was_active) {
    yaw_clear_speed_integral(&big->pid_inner, (float)big->speed_rpm);
    s_dual_yaw_spin_was_active = false;
  }

  int8_t cmd_dir = (s_dual_yaw_cmd_ccw_rpm > 0.25f) ? 1 :
                   (s_dual_yaw_cmd_ccw_rpm < -0.25f) ? -1 : 0;
  float excess = fabsf(offset_deg) - dy->follow_deadband_deg;
  /* 迟滞巡航锁存：小幅微调留在死区内大 yaw 不动；一旦持续转向推偏超过死区，
   * 锁存连续巡航态，大 yaw 以平滑连续的 (cmd_rpm + kp * offset) 恒速承接，
   * 直到松手或换向才退出，彻底消除死区边界前馈通断引发的黏滑段落感。 */
  if (cmd_dir == 0 || (s_big_yaw_cruise && cmd_dir != s_big_yaw_cruise_dir)) {
    s_big_yaw_cruise = false;
    s_big_yaw_cruise_dir = 0;
  } else if (!s_big_yaw_cruise && excess > 0.0f && (float)cmd_dir * offset_deg > 0.0f) {
    s_big_yaw_cruise = true;
    s_big_yaw_cruise_dir = cmd_dir;
  }

  float ccw_rpm = 0.0f;
  float target = 0.0f;
  bool use_direct_target = false;
  if (!s_dual_yaw_vision_active) {
    s_big_yaw_vision_tracking = false;
  }
  if (s_yaw_manual_braking) {
    /* 松手刹停期间强制大 yaw 归零急刹，等双轴同步停稳后再锁存新位置。 */
    big_yaw_reset_follow_state();
    ccw_rpm = 0.0f;
  } else if (s_dual_yaw_vision_active) {
    /* 自瞄/鼠标高速双 yaw 协同：
     * - 静止微小瞄准 (<= 3.0° 且低速 <= 1.5 RPM) 锁死大 yaw，由低惯量小 yaw 独立瞬时精瞄；
     * - 连续移动 (> 1.5 RPM / 9 deg/s) 或大幅跃变 (> 3.0°) 立即持续保持大 yaw 平滑跟随，
     *   消除慢/中速匀速拖动鼠标时在死区边界反复锁死-猛冲造成的顿挫感。 */
    s_big_yaw_cruise = false;
    s_big_yaw_cruise_dir = 0;
    s_big_yaw_recentering = false;
    float big_err_deg = s_dual_yaw_vision_err_deg + offset_deg;
    float vel_ccw_rpm = s_dual_yaw_vision_vel_ccw_rpm;
    float wake_deg = fmaxf(dy->follow_deadband_deg, 3.0f);
    if (!s_big_yaw_vision_tracking &&
        (fabsf(big_err_deg) > wake_deg || fabsf(vel_ccw_rpm) > 1.5f)) {
      s_big_yaw_vision_tracking = true;
      s_big_yaw_hold_valid = false;
      PID_Reset(&big->pid_outer);
    } else if (s_big_yaw_vision_tracking &&
               fabsf(big_err_deg) <= 0.8f &&
               fabsf(vel_ccw_rpm) <= 0.5f &&
               fabsf((float)big->speed_rpm) <= 2.0f) {
      s_big_yaw_vision_tracking = false;
    }
    if (s_big_yaw_vision_tracking) {
      /* 匀减速制动包络 (a_brake = 220 deg/s^2) + 柔和近零线性段 (1.15 RPM/deg) + 目标速度前馈：
       * 匹配带 Odin1 重负载大 yaw 的真实减速度，提前平缓收速，消除停手过冲与双轴反向回拉。 */
      const float brake_accel_deg_s2 = 220.0f;
      float abs_err = fabsf(big_err_deg);
      /* 鼠标/目标停稳后近零区用柔和斜率 (0.65 RPM/deg) 平滑回中，避免大 yaw 反向猛拉造成停手回弹。 */
      float lin_slope = (fabsf(vel_ccw_rpm) < 1.0f && abs_err < 6.0f) ? 0.65f : 1.15f;
      float lin_rpm = abs_err * lin_slope;
      float sqrt_rpm = sqrtf(2.0f * brake_accel_deg_s2 * abs_err) / 6.0f;
      float pos_ccw_rpm = copysignf(fminf(lin_rpm, sqrt_rpm), big_err_deg);
      float vel_ff_big_rpm = vel_ccw_rpm * big_sign;
      float desired_rpm = pos_ccw_rpm * big_sign + vel_ff_big_rpm;
      target = fmaxf(-dy->follow_max_rpm, fminf(desired_rpm, dy->follow_max_rpm));
      use_direct_target = true;
    } else {
      if (!s_big_yaw_hold_valid) {
        if (fabsf((float)big->speed_rpm) <= YAW_STOP_SPEED_EPS_RPM) {
          s_big_yaw_hold_ticks = (float)big->angle_raw;
          s_big_yaw_hold_valid = true;
          PID_Reset(&big->pid_outer);
        }
      }
      if (s_big_yaw_hold_valid) {
        float hold_err_ticks = remainderf(s_big_yaw_hold_ticks - (float)big->angle_raw, YAW_ENCODER_TICKS);
        if (fabsf(hold_err_ticks) <= 3.0f) {
          PID_Reset(&big->pid_outer);
          target = 0.0f;
        } else {
          float hold_rpm = PID_Calculate(&big->pid_outer, 0.0f, -hold_err_ticks);
          float hold_cap = fminf(50.0f, dy->follow_max_rpm);
          target = fmaxf(-hold_cap, fminf(hold_rpm, hold_cap));
        }
        use_direct_target = true;
      } else {
        ccw_rpm = 0.0f;
      }
    }
  } else if (s_big_yaw_cruise) {
    /* 巡航态仅用温和限幅回中修正 (±3 RPM)，防止大 yaw 超速后急刹造成“加速-减速-加速”段落感。 */
    s_big_yaw_hold_valid = false;
    s_big_yaw_recentering = false;
    float trim_rpm = fmaxf(-3.0f, fminf(offset_deg * 0.35f, 3.0f));
    ccw_rpm = s_dual_yaw_cmd_ccw_rpm + trim_rpm;
  } else {
    /* 非巡航态（静止保持或静态回中）：
     * - 静止停稳后锁存 s_big_yaw_hold_ticks，用大 yaw 自身位置/速度串级死锁当前角度，
     *   外力掰动大 yaw 时立即产生恢复力矩并弹回原位；
     * - 仅当大 yaw 未受外力扰动且小 yaw 主动偏出静态死区时，才迟滞回中并重新锁角，
     *   彻底消除边缘慢蠕动与零力矩松脱。 */
    float hold_deadband = (dy->follow_hold_deadband_deg > 0.0f)
        ? dy->follow_hold_deadband_deg
        : dy->follow_deadband_deg;
    float exit_deadband = (dy->follow_hold_deadband_deg > 0.0f)
        ? fmaxf(dy->follow_deadband_deg, hold_deadband - 0.5f)
        : hold_deadband;
    float hold_err_ticks = s_big_yaw_hold_valid
        ? remainderf(s_big_yaw_hold_ticks - (float)big->angle_raw, YAW_ENCODER_TICKS)
        : 0.0f;
    bool external_disturbance = s_big_yaw_hold_valid && fabsf(hold_err_ticks) > 15.0f;
    if (!external_disturbance && fabsf(offset_deg) > hold_deadband) {
      s_big_yaw_recentering = true;
      s_big_yaw_hold_valid = false;
    } else if (s_big_yaw_recentering && fabsf(offset_deg) <= exit_deadband) {
      s_big_yaw_recentering = false;
    }

    if (s_big_yaw_recentering) {
      float hold_excess = fabsf(offset_deg) - exit_deadband;
      ccw_rpm = hold_excess > 0.0f
          ? copysignf(hold_excess * dy->follow_kp_rpm_per_deg, offset_deg)
          : 0.0f;
    } else {
      if (!s_big_yaw_hold_valid) {
        if (fabsf((float)big->speed_rpm) <= YAW_STOP_SPEED_EPS_RPM) {
          s_big_yaw_hold_ticks = (float)big->angle_raw;
          s_big_yaw_hold_valid = true;
          PID_Reset(&big->pid_outer);
          hold_err_ticks = 0.0f;
        }
      }
      if (s_big_yaw_hold_valid) {
        if (fabsf(hold_err_ticks) <= 3.0f) {
          PID_Reset(&big->pid_outer);
          target = 0.0f;
        } else {
          float hold_rpm = PID_Calculate(&big->pid_outer, 0.0f, -hold_err_ticks);
          float hold_cap = fminf(50.0f, dy->follow_max_rpm);
          target = fmaxf(-hold_cap, fminf(hold_rpm, hold_cap));
        }
        use_direct_target = true;
      } else {
        ccw_rpm = 0.0f;
      }
    }
  }
  if (!use_direct_target) {
    ccw_rpm = fmaxf(-dy->follow_max_rpm, fminf(ccw_rpm, dy->follow_max_rpm));
    target = ccw_rpm * big_sign;
  }
  float feedforward;
  if (!big->config || !calculate_feedforward(&big->config->feedforward, target, &feedforward))
    return false;
  /* 回到跟随死区 / 松手刹停 (target == 0) 时立即清零旧方向静摩擦积分：
   * - 已静止则直接输出 0，不憋压发热；
   * - 仍在滑行则用温和比例阻尼主动反接制动（限增益 <= 140 counts/RPM、限幅 <= 6000），
   *   避免高增益无滤波制动激发大 yaw 25 Hz 扭转共振啸叫（实测 260 counts/RPM / 18000 会起振）。 */
  if (target == 0.0f) {
    yaw_clear_speed_integral(&big->pid_inner, (float)big->speed_rpm);
    big->pid_inner.target = 0.0f;
    if (fabsf((float)big->speed_rpm) <= YAW_STOP_SPEED_EPS_RPM) {
      *command = 0;
      return true;
    }
    float brake_kp = fminf(big->pid_inner.Kp, 140.0f);
    float brake = -brake_kp * (float)big->speed_rpm;
    float limit = fminf(6000.0f,
                        fminf((float)MotorDriver_GetCommandLimit(s_yaw_motor_id),
                              big->pid_inner.output_max));
    if (!isfinite(brake) || limit <= 0.0f) return false;
    *command = (int16_t)fmaxf(-limit, fminf(brake, limit));
    return true;
  }
  /* 跟随方向反转时泄放旧方向积分；减速段 (>2.5 RPM 超速) 温和衰减 iout，
   * 避免高速扫动积累的正向积分在停手时把大 yaw 推过头，同时不因匀速 ±2 RPM 编码抖动误清积分。 */
  float big_spd_err = target - (float)big->speed_rpm;
  if (target * big->pid_inner.iout < 0.0f) {
    yaw_bleed_speed_integral(&big->pid_inner, (float)big->speed_rpm, YAW_REVERSE_INTEGRAL_FACTOR);
  } else if (big_spd_err * big->pid_inner.iout < 0.0f &&
             fabsf((float)big->speed_rpm) > fabsf(target) + 2.5f) {
    big->pid_inner.iout *= 0.88f;
    big->pid_inner.integral *= 0.88f;
  }
  float previous_iout = big->pid_inner.iout;
  float output = PID_Calculate(&big->pid_inner, target, big->speed_rpm) + feedforward;
  float limit = fminf((float)MotorDriver_GetCommandLimit(s_yaw_motor_id),
                      big->pid_inner.output_max);
  if (!isfinite(output) || limit <= 0.0f) return false;
  if (fabsf(output) > limit && output * big->pid_inner.error[0] > 0.0f) {
    big->pid_inner.iout = previous_iout;
    big->pid_inner.iterm = 0.0f;
  }
  *command = (int16_t)fmaxf(-limit, fminf(output, limit));
  return true;
}

static void process_gimbal_cmd(const MsgEvent *ev, void *user) {
  (void)user;
  if (ev->size == sizeof(GimbalCmd)) {
    memcpy(&s_last_cmd, ev->data, sizeof(GimbalCmd));

    /*
     * A command may arrive after the startup wait timed out. Capture late CAN
     * feedback here as well, but never energize a configured axis beforehand.
     */
    uint32_t now_ms = BspTime_NowMs();
    const DualYawConfig *dy = dual_yaw_config();
    bool pitch_disabled = pitch_control_disabled();
    bool dual_fresh = !dy || (dual_yaw_valid(dy) &&
        axis_feedback_fresh(s_yaw_motor_id, now_ms) &&
        axis_feedback_fresh(s_minor_yaw_motor_id, now_ms) &&
        MotorDriver_GetContext(s_yaw_motor_id)->angle_raw < 8192U &&
        now_ms - MotorDriver_GetContext(s_yaw_motor_id)->last_feedback_time <= YAW_REFERENCE_MAX_GAP_MS);
    bool minor_safe = !dy || (dual_fresh && minor_yaw_position_safe(dy));
    if (!s_last_cmd.enabled || !dy) {
      s_minor_yaw_limit_fault = false;
    } else if (dual_fresh && !minor_safe) {
      s_minor_yaw_limit_fault = true;
    } else if (minor_safe) {
      s_minor_yaw_limit_fault = false;
    }
    bool fresh = (pitch_disabled || axis_feedback_fresh(s_pitch_motor_id, now_ms)) &&
                 (dy ? (dual_fresh && minor_safe) : axis_feedback_fresh(s_yaw_motor_id, now_ms));
    bool pitch_safe = fresh && pitch_position_safe();
    if (!s_last_cmd.enabled) s_pitch_limit_fault = false;
    else if (fresh && !pitch_safe) s_pitch_limit_fault = true;
    /* 越界/反馈失联立即停止；连续100ms有效且在原限位内后自动重新对齐。
     * 每次再次越界均重置等待，不能沿用越界前的稳定计时。 */
    if (!s_last_cmd.enabled || !pitch_safe) {
      s_feedback_stable_seen = false;
      s_startup_position_captured = false;
    } else if (!s_feedback_stable_seen) {
      s_feedback_stable_seen = true;
      s_feedback_stable_since_ms = now_ms;
    }
    bool startup_ready = pitch_safe && s_feedback_stable_seen &&
        (uint32_t)(now_ms - s_feedback_stable_since_ms) >= 100U &&
        (s_startup_position_captured || capture_startup_position());

    // Execute only after all required axes have recovered.
    if (s_last_cmd.enabled && startup_ready) {
      bool use_vision_target = s_last_cmd.vision_valid;
      bool use_spin_hold = !use_vision_target && s_last_cmd.yaw_rate_memo > 0.5f;
      YawControlMode mode = use_vision_target ? YAW_CONTROL_VISION :
                            use_spin_hold ? YAW_CONTROL_SPIN : YAW_CONTROL_MANUAL;
      int16_t yaw_current = GimbalController_YawControlWithCompensation(
          s_last_cmd.yaw_rate, &s_last_sensor, mode);
      int16_t pitch_current = 0;
      if (s_yaw_reference.valid && !pitch_disabled) {
        MotorContext_t *pitch = MotorDriver_GetContext(s_pitch_motor_id);
        if (use_vision_target &&
            (!isfinite(s_last_cmd.vision_pitch_err_rad) ||
             (s_last_cmd.vision_absolute_world && !isfinite(s_last_sensor.pitch)))) {
          yaw_invalidate();
        } else if (pitch) {
          const PitchControlConfig *cfg = pitch->config ? pitch->config->pitch_control : NULL;
          float ratio = cfg && cfg->pitch_linkage_ratio > 0.0f ? cfg->pitch_linkage_ratio : 1.0f;
          if (use_vision_target && s_last_cmd.vision_absolute_world) {
            /* SP 世界系绝对仰角：按当前顶部 IMU pitch 计算相对枪管角误差，再经四连杆传动比换算到电机刻度。 */
            float target_pitch_deg = s_last_cmd.vision_pitch_err_rad * (180.0f / (float)M_PI);
            float err_deg = target_pitch_deg - s_last_sensor.pitch;
            pitch->angle_target = (float)pitch->angle_raw +
                err_deg * (YAW_ENCODER_TICKS / 360.0f) / ratio;
            s_pitch_vision_frame = s_last_cmd.vision_frame;
          } else if (use_vision_target && (!s_pitch_vision_active ||
              s_pitch_vision_frame != s_last_cmd.vision_frame)) {
            /* 视觉误差是弧度位置增量，不经过摇杆倍率或dt积分。
             * 共用后面的pitch PID/阻尼/绝对限位；模式退出从实际位置接管。 */
            pitch->angle_target = (float)pitch->angle_raw +
                s_last_cmd.vision_pitch_err_rad * (YAW_ENCODER_TICKS / (2.0f * (float)M_PI)) / ratio;
            s_pitch_vision_frame = s_last_cmd.vision_frame;
          } else if (!use_vision_target && s_pitch_vision_active) {
            pitch->angle_target = (float)pitch->angle_raw;
            s_pitch_control_ms = now_ms;
          }
          if (use_vision_target != s_pitch_vision_active) {
            PID_Reset(&pitch->pid_outer);
            /* 速度内环积分承受弹簧负载，切换输入源时不清除。 */
          }
          s_pitch_vision_active = use_vision_target;
          pitch_current = GimbalController_PitchControl(
              s_pitch_motor_id, use_vision_target ? 0.0f : s_last_cmd.pitch_rate,
              &s_last_sensor, use_vision_target);
        }
      }
      int16_t big_current = 0;
      bool run_big_follow = dy && !dy->follow_disabled;
      if (s_yaw_reference.valid && (!run_big_follow || big_yaw_follow(dy, &big_current))) {
        GimbalController_CalculateAndDisplayCompensation();
        command_axis(s_pitch_motor_id, pitch_current);
        command_axis(aim_yaw_id(), yaw_current);
        if (run_big_follow) command_axis(s_yaw_motor_id, big_current);
        else if (dy) stop_axis(s_yaw_motor_id);
        else stop_axis(s_minor_yaw_motor_id);
        return;
      }
      yaw_invalidate();
    }

    /* 等待稳定反馈时保持计时，任一轴失效时丢弃旧目标和积分。 */
    pitch_reset_control();
    s_yaw_reference.valid = false;
    s_yaw_mode_valid = false;
    yaw_reset_manual_stop();
    big_yaw_reset_follow_state();
    YawDamping_Reset(&s_yaw_damping);
    s_coupling_history_valid = false;
    stop_axis(s_pitch_motor_id);
    stop_axis(s_yaw_motor_id);
    stop_axis(s_minor_yaw_motor_id);
  }
}

/* 从派发上下文中的电机反馈快照复制；IRQ不写这些兼容上下文。 */
static GimbalMonitorAxis monitor_axis(uint8_t id, unsigned index, bool active) {
  GimbalMonitorAxis axis = {0};
  MotorContext_t *motor = MotorDriver_GetContext(id);
  axis.motor_id = id;
  axis.command_status = s_monitor_status[index];
  axis.command_raw = s_monitor_commands[index];
  axis.command_unit = MotorService_GetCommandUnit(id);
  if (!motor || !motor->initialized) return axis;
  axis.flags = GIMBAL_MONITOR_PRESENT;
  if (motor->last_feedback_time != 0U) axis.flags |= GIMBAL_MONITOR_FEEDBACK_SEEN;
  if (axis_feedback_fresh(id, BspTime_NowMs())) axis.flags |= GIMBAL_MONITOR_FEEDBACK_FRESH;
  active = active && axis.command_status == ROBOT_STATUS_OK;
  if (active) axis.flags |= GIMBAL_MONITOR_CONTROL_ACTIVE;
  bool yaw = index == 0U;
  const DualYawConfig *dy = dual_yaw_config();
  bool speed_only = (yaw && motor->config && motor->config->yaw_control &&
                     motor->config->yaw_control->speed_loop_only) ||
                    (index == 2U && dy != NULL);
  if (active && !speed_only && !(yaw && s_yaw_manual_braking))
    axis.flags |= GIMBAL_MONITOR_POSITION_ACTIVE;
  if ((yaw || (index == 2U && !dy)) && active && s_yaw_mode == YAW_CONTROL_SPIN)
    axis.flags |= GIMBAL_MONITOR_SPEED_IMU;
  axis.feedback_ms = motor->last_feedback_time;
  axis.encoder_raw = motor->angle_raw;
  axis.current_actual_raw = motor->feedback_current;
  bool use_yaw_ref = (yaw || (index == 2U && !dy)) && s_yaw_reference.valid;
  axis.position_actual_ticks = use_yaw_ref ?
      s_yaw_reference.position_ticks : (float)motor->angle_raw;
  axis.position_target_ticks = use_yaw_ref ?
      s_yaw_reference.target_ticks : motor->angle_target;
  axis.speed_actual_rpm = motor->speed_rpm;
  /* PID_Reset保留target/actual，禁用时不能把它们冒充当前有效目标。 */
  const PID_Controller *speed_pid = &motor->pid_inner;
  axis.speed_target_rpm = active ? speed_pid->target : 0.0f;
  axis.speed_loop_actual_rpm = active ? speed_pid->actual : 0.0f;
  axis.speed_loop_dt_s = active ? speed_pid->dt : 0.0f;
  return axis;
}

static void on_gimbal_cmd(const MsgEvent *ev, void *user) {
  if (!ev || ev->size != sizeof(GimbalCmd)) return;
  for (unsigned i = 0; i < 3U; ++i) {
    s_monitor_commands[i] = 0;
    s_monitor_status[i] = ROBOT_STATUS_NOT_READY;
  }
  process_gimbal_cmd(ev, user);
  uint32_t now = BspTime_NowMs();
  bool active = s_last_cmd.enabled && s_startup_position_captured && s_yaw_reference.valid;
  const DualYawConfig *dy = dual_yaw_config();
  bool big_yaw_active = active && (!dy || !dy->follow_disabled);
  GimbalMonitorSnapshot next = {0};
  next.magic = 0x474D4F4EU;
  next.version = GIMBAL_MONITOR_VERSION;
  next.size_bytes = sizeof(next);
  next.callback_count = g_gimbal_monitor.callback_count + 1U;
  next.tick_ms = now;
  next.callback_dt_ms = g_gimbal_monitor.callback_count ? now - g_gimbal_monitor.tick_ms : 0U;
  next.enabled = s_last_cmd.enabled;
  next.startup_ready = s_startup_position_captured;
  next.yaw = monitor_axis(aim_yaw_id(), 0U, active);
  next.pitch = monitor_axis(s_pitch_motor_id, 1U, active && !pitch_control_disabled());
  next.big_yaw = monitor_axis(s_yaw_motor_id, 2U, big_yaw_active);
  next.command_trace = s_last_cmd.trace;
  next.yaw_route_rate = s_last_cmd.yaw_rate;
  bool yaw_active = (next.yaw.flags & GIMBAL_MONITOR_CONTROL_ACTIVE) != 0U;
  next.yaw_mode = yaw_active ? (uint32_t)s_yaw_mode : UINT32_MAX;
  MotorContext_t *yaw = MotorDriver_GetContext(aim_yaw_id());
  if (yaw && yaw->initialized) {
    const PID_Controller *pid = &yaw->pid_inner;
    next.yaw_pid_pout = yaw_active ? pid->pout : NAN;
    next.yaw_pid_iout = yaw_active ? pid->iout : NAN;
    next.yaw_pid_dout = yaw_active ? pid->dout : NAN;
    next.yaw_pid_output = yaw_active ? pid->output : NAN;
    next.yaw_pid_kp = pid->Kp;
    next.yaw_pid_ki = pid->Ki;
    next.yaw_pid_kd = pid->Kd;
    next.yaw_pid_output_max = pid->output_max;
    next.yaw_pid_integral_max = pid->integral_max;
  }
  /* Cortex-M4无数据缓存；编译屏障和volatile发布顺序供运行中SWD重读校验。 */
  uint32_t odd = g_gimbal_monitor.sequence + 1U;
  next.sequence = odd;
  g_gimbal_monitor.sequence = odd;
  atomic_signal_fence(memory_order_seq_cst);
  g_gimbal_monitor = next;
  atomic_signal_fence(memory_order_seq_cst);
  g_gimbal_monitor.sequence = odd + 1U;
}

static void on_imu_update(const MsgEvent *ev, void *user) {
  (void)user;
  if (ev->size == sizeof(SensorData)) {
    memcpy(&s_last_sensor, ev->data, sizeof(SensorData));
  }
}

void GimbalApp_Init(void) {
  if (s_initialized) {
    return;
  }

  memset(&s_last_cmd, 0, sizeof(s_last_cmd));
  memset(&s_last_sensor, 0, sizeof(s_last_sensor));
  s_startup_position_captured = false;
  s_coupling_history_valid = false;
  s_last_coupling_yaw_angle = 0.0f;
  s_last_coupling_yaw_time_ms = 0U;

  LOG_INFO(LOG_TAG_GIM, "Gimbal init: searching for motors...");

  // Find gimbal motors by role (module layer handles config)
  uint8_t pitch_motors[1];
  uint8_t yaw_motors[1];

  if (MotorService_FindByRole(MOTOR_ROLE_GIMBAL_PITCH, pitch_motors, 1) > 0) {
    s_pitch_motor_id = pitch_motors[0];
    LOG_INFO(LOG_TAG_GIM, "Found pitch motor: id=%d", s_pitch_motor_id);
  } else {
    LOG_INFO(LOG_TAG_GIM, "No pitch motor configured");
  }

  if (MotorService_FindByRole(MOTOR_ROLE_GIMBAL_YAW, yaw_motors, 1) > 0) {
    s_yaw_motor_id = yaw_motors[0];
    LOG_INFO(LOG_TAG_GIM, "Found yaw motor: id=%d", s_yaw_motor_id);
  } else {
    LOG_ERROR(LOG_TAG_GIM, "ERROR: No yaw motor found!");
  }

  (void)MotorService_FindByRole(MOTOR_ROLE_GIMBAL_YAW_MINOR, &s_minor_yaw_motor_id, 1);

  // Subscribe to messages
  (void)MsgCenter_Subscribe(TOPIC_GIMBAL_CMD, on_gimbal_cmd, NULL);
  (void)MsgCenter_Subscribe(TOPIC_IMU_UPDATE, on_imu_update, NULL);

  LOG_INFO(LOG_TAG_GIM, "Gimbal init complete: yaw=%d pitch=%d", s_yaw_motor_id, s_pitch_motor_id);
  s_initialized = true;
}

/**
 * @brief 等待两轴反馈后对齐：yaw锁存实测角，pitch使用配置初始角。
 * @note pitch初始角为负数时锁存实测角；反馈未就绪或pitch越界时不输出。
 */
void Gimbal_WaitForAlignment(void) {
  const uint32_t TIMEOUT_MS = 5000;        // 5 seconds timeout (reduced from 10s)
  const uint32_t CHECK_INTERVAL_MS = 5;    // 5ms check (reduced from 100ms → 20x faster)

  USB_CDC_Printf("[Gimbal] Waiting for startup position feedback...\r\n");

  // Enable zero-rate holding after each motor has captured its first feedback.
  GimbalCmd cmd = {.enabled = true,
                   .pitch_rate = 0.0f,
                   .yaw_rate = 0.0f,
                   .yaw_rate_memo = 0.0f,
                   .yaw_target_memo = 0.0f,
                   .vision_valid = false,
                   .vision_yaw_err_rad = 0.0f,
                   .vision_pitch_err_rad = 0.0f,
                   .vision_ts_ms = 0};

  uint32_t start_time = BspTime_NowMs();

  while (BspTime_NowMs() - start_time < TIMEOUT_MS) {
    /* Process queued motor feedback before any non-zero holding command. */
    MsgCenter_Dispatch();

    if (s_startup_position_captured || capture_startup_position()) {
      (void)MsgCenter_Publish(TOPIC_GIMBAL_CMD, &cmd, sizeof(cmd));
      MsgCenter_Dispatch();
      USB_CDC_Printf("[Gimbal] Startup position captured!\r\n");
      return;
    }

    BspTime_DelayMs(CHECK_INTERVAL_MS);
  }

  USB_CDC_Printf(
      "[Gimbal] Warning: Startup feedback timeout; output remains zero until feedback arrives.\r\n");
}
