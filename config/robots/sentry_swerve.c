/* 双舵轮哨兵。硬件ID决定总线地址，逻辑ID用于控制器与模块配对。 */
#include "sentry_swerve.h"

#define SENTRY_DRIVE_A_ID 1U
#define SENTRY_DRIVE_B_ID 2U
#define SENTRY_STEER_A_ID 1U
#define SENTRY_STEER_B_ID 2U
#define SENTRY_BIG_YAW_ID 3U
#define SENTRY_SMALL_YAW_ID 1U
#define SENTRY_PITCH_ID 2U
#define SENTRY_FRICTION_R_ID 1U
#define SENTRY_FRICTION_L_ID 2U
#define SENTRY_LOADER_ID 3U

#define SENTRY_STEER_A_ZERO 5143.0f  /* 正后舵轮 (-R,0) 零点：平行度微调值 1047 + 半圈 4096 ticks。 */
#define SENTRY_STEER_B_ZERO 6500.0f  /* 正前舵轮偏心反向基准，保持轮面平行度微调值。 */
#define SENTRY_YAW_FORWARD 5243U             /* 2026-12-28 双角度IMU闭环标定（1147 翻转 180°/+4096 ticks，对齐 C 板 -Y 枪口正前） */
#define SENTRY_SMALL_YAW_CENTER 4157U        /* 2026-12-30 实测硬限位 3759(右)..4554(左)，总行程 34.9° (±17.45°) */
#define SENTRY_SMALL_YAW_CHASSIS_ZERO 4114U  /* 保留原底盘跟随零点（配对 SENTRY_YAW_FORWARD=5243），不改变底盘前进方向逻辑 */
#define SENTRY_SMALL_YAW_ODIN_OPPOSITE 3759U /* 2026-12-30 实测小 yaw 最右侧即与 Odin1 正相反（base_link +X），SY minor_yaw_rad 以此为 0 */
#define SENTRY_PITCH_ZERO 5549.0f     /* 实测 IMU pitch=0.0° 水平编码 */
#define SENTRY_PITCH_MIN 5495.0f      /* 主动运动下限：实测下限 5449 + 2° 安全余量 */
#define SENTRY_PITCH_MAX 6135.0f      /* 主动运动上限：实测硬限位 6157 - 1° 安全余量，防顶止挡 */
#define SENTRY_PITCH_SAFE_MIN 5475.0f /* 启动/反馈安全下限：允许轻度回弹不误触发锁死 */
#define SENTRY_PITCH_SAFE_MAX 6165.0f /* 启动/反馈安全上限：覆盖断电静止位 6150..6157，自动解锁 */

#ifdef SENTRY_STAND_TUNE_YAW_ONLY
#define SENTRY_PITCH_CTRL_MODE MOTOR_CONTROL_DISABLED
#define SENTRY_MAX_SCAN_DEG_S 300.0f
#else
#define SENTRY_PITCH_CTRL_MODE MOTOR_CONTROL_APPLICATION
#define SENTRY_MAX_SCAN_DEG_S 240.0f
#endif

#ifdef SENTRY_STAND_TUNE_SMALL_YAW_ONLY
#define SENTRY_DUAL_YAW_ENABLED true
#define SENTRY_DUAL_YAW_FOLLOW_DISABLED true
/* 隔离整定小 yaw PID 与软限位：温和限幅防止 ±13.7° 窄行程内高速撞挡。 */
#define SENTRY_SMALL_YAW_OUTER_MAX_RPM 30.0f
#define SENTRY_SMALL_YAW_INNER_OUT_MAX 6000.0f
#define SENTRY_SMALL_YAW_INNER_INT_MAX 3000.0f
#else
#define SENTRY_DUAL_YAW_ENABLED true
#define SENTRY_DUAL_YAW_FOLLOW_DISABLED false
#define SENTRY_SMALL_YAW_OUTER_MAX_RPM 75.0f
#define SENTRY_SMALL_YAW_INNER_OUT_MAX 15000.0f
#define SENTRY_SMALL_YAW_INNER_INT_MAX 8500.0f
#endif

#define DJI_ADDRESS_MODE(bus, hw, ctrl_mode) \
    .vendor = MOTOR_VENDOR_DJI, .control_mode = (ctrl_mode), \
    .can_channel = (bus), .tx_slot = ((hw) - 1U) % 4U, \
    .tx_command_ttl_ms = 20U, .tx_abort_timeout_ms = 20U
#define DJI_ADDRESS(bus, hw) DJI_ADDRESS_MODE(bus, hw, MOTOR_CONTROL_APPLICATION)
#define DJI_M(bus, hw) \
    DJI_ADDRESS(bus, hw), .offline_alarm_id = (hw), .can_rx_id = 0x200U + (hw), \
    .can_tx_id = (hw) <= 4U ? 0x200U : 0x1FFU
#define DJI_GM_MODE(bus, hw, mode, ctrl_mode) \
    DJI_ADDRESS_MODE(bus, hw, ctrl_mode), .type = MOTOR_TYPE_GM6020, .can_rx_id = 0x204U + (hw), \
    .offline_alarm_id = 4U + (hw), .protocol.dji.gm6020_mode = (mode), \
    .can_tx_id = (mode) == GM6020_COMMAND_VOLTAGE ? \
        ((hw) <= 4U ? 0x1FFU : 0x2FFU) : ((hw) <= 4U ? 0x1FEU : 0x2FEU)
#define DJI_GM(bus, hw, mode) DJI_GM_MODE(bus, hw, mode, MOTOR_CONTROL_APPLICATION)

static const ChassisFollowConfig s_chassis_follow = {
    .yaw_forward_ticks = SENTRY_YAW_FORWARD,
    /* 沿用 origin/main 约定：yaw_relative_deg 为底盘相对云台逆时针角。
     * 实测云台逆时针转时大yaw编码递增，故底盘相对角递减 -> yaw_ccw_sign = -1。 */
    .yaw_ccw_sign = -1,
};

static const DualYawConfig s_dual_yaw = {
    .enabled = SENTRY_DUAL_YAW_ENABLED,
    .follow_disabled = SENTRY_DUAL_YAW_FOLLOW_DISABLED,
    .minor_center_ticks = SENTRY_SMALL_YAW_CENTER,
    /* 小 yaw 行程改变后将软限位中位(4157)与底盘跟随零点(4114)、Odin1 反方向零点(3759)解耦。 */
    .minor_chassis_offset_deg =
        ((float)((int32_t)SENTRY_SMALL_YAW_CENTER - (int32_t)SENTRY_SMALL_YAW_CHASSIS_ZERO) *
         (360.0f / 8192.0f)),
    .minor_telemetry_offset_deg =
        ((float)((int32_t)SENTRY_SMALL_YAW_CENTER - (int32_t)SENTRY_SMALL_YAW_ODIN_OPPOSITE) *
         (360.0f / 8192.0f)),
    /* 实测硬限位 ±17.45° (3759..4554)，主动软限位 ±13.0° (3861..4453)，
     * 越界立即断力线 ±16.0° (3793..4521)，比物理硬限位早 ~1.45° 切零力矩并防边缘反复重启。 */
    .minor_half_range_deg = 13.0f,
    .minor_safe_half_range_deg = 16.0f,
    /* 实测俯视顺时针转（左->右）时编码器与顶部 IMU yaw 同步减小 -> CCW 编码增大 (+1)。 */
    .minor_ccw_sign = 1,
    /* 2.0° 内小幅微调仅小 yaw 响应；连续转向超 2.0° 后大 yaw 平滑前馈巡航；
     * 松手停稳后在 ±6.0° 内直接保持不动，避免大 yaw 为追回小偏角继续蠕动导致枪口回拉。 */
    .follow_deadband_deg = 2.0f,
    .follow_hold_deadband_deg = 6.0f,
    .follow_kp_rpm_per_deg = 0.8f,
    .follow_max_rpm = 80.0f
};

static const NavBridgeConfig s_nav_bridge = {
    .enabled = true,
    .allow_autonomy_without_rc = true,
    .allow_reloc_scan = true,
    .allow_bt_scan = true,
    .send_st_telemetry = true,
    .max_scan_yaw_rate_deg_s = SENTRY_MAX_SCAN_DEG_S,
    /* SP 协议默认符号与 nyush-rm-vision/configs/sentry.yaml（rx/tx_yaw=-1, rx/tx_pitch=-1）对齐：
     * 线协议 +yaw 为顺时针（相对 BMI088 逆时针取 -1），+pitch 为抬头（与 BMI088 抬头取 +1）。 */
    .enable_sp_vision = true,
    .sp_yaw_sign = -1,
    .sp_pitch_sign = 1,
    .sp_roll_sign = 1,
    .sp_bullet_speed_mps = 25.0f
};

/* CAD《一个烧饼.STEP》：两主动舵轮沿对角布置，纵横各偏 ±184 mm（回转半径 0.2602 m），
 * 轮半径 0.048 m，另有两只被动 Ø153 mm 全向支撑轮。以 A→B 为 +X（A 后 B 前），自转切向 A/B 为 ±2048 刻度。
 * Pitch 四连杆 75/36/70/30 mm，水平处约 1.195°/°。相机高于膛轴 40.5 mm，
 * 大 yaw 上的 Odin1 水平偏移 +113.6 mm。 */
static const SwerveChassisConfig g_swerve_sentry = {
    .configured = true,
    /* 实测两台舵机俯视逆时针编码均递减（转子朝下），steer_ccw_sign = -1。
     * A 在正后 (-R,0)：CCW 自转切向 -90° * (-1) = +2048；B 在正前 (+R,0)：+90° * (-1) = -2048。 */
    .steer_ccw_sign = -1,
    .drive_max_rpm = 6000.0f,
    .spin_drive_rpm = 5000.0f,
    .vel_deadband = 0.08f,
    .spin_to_translate_deadband = 0.15f,
    .drive_output_deadband_rpm = 3.5f,
    .steer_max_delta_deg = 38.0f,
    .steer_deadband_deg = 0.35f,
    .steer_drive_gate_deg = 18.0f,
    .steer_speed_limit_rpm = 108.3f,
    .steer_alignment_threshold_ticks = 100.0f,
    .steer_alignment_timeout_ms = 5000U,
    .steer_alignment_stable_cycles = 10U,
    .enable_spin_translate_mix = true,
    .spin_translate_scale = 1.0f,
    .modules = {
        {1U, 3U, SENTRY_STEER_A_ZERO, 2048.0f, 1.0f},
        {2U, 4U, SENTRY_STEER_B_ZERO, -2048.0f, 1.0f}
    }
};

static const PitchControlConfig s_pitch_control = {
    .manual_rate_deg_s = 180.0f,
    .manual_stick_gain = 1.0f,
    .velocity_damping_gain = 0.68f,
    .pitch_linkage_ratio = 1.195f, /* 四连杆在水平附近的局部传动比。 */
    /* 12 点全行程双向悬停拟合 (5530..6123 ticks)，0.85 欠补偿留给内环积分吸收残差与滞回。 */
    .load_gain = 0.85f,
    .load_reference_ticks = 5829.3f,
    .load_bias = -4843.6f,
    .load_slope_per_tick = 6.467f,
    .load_min_ticks = 5530.0f,
    .load_max_ticks = 6123.0f,
    .load_output_max = 8000.0f
};

/* 哨兵大Yaw串级控制参数：保留分段限速与阻尼，抑制急停过冲。 */
static const YawControlConfig s_yaw_control = {
    .manual_rate_deg_s = 615.234375f,
    .manual_stick_gain = 1.0f,
    .manual_speed_rpm = 80.0f,
    .manual_stop_speed_rpm = 2.0f,
    .vision_speed_rpm = 100.0f,
    .speed_loop_only = false, /* 执行位置/速度串级。 */
    .near_error_deg = 8.0f,
    .near_speed_rpm = 15.0f,
    .brake_speed_rpm = 40.0f,
    .near_damping_gain = 0.55f,
    /* 近端阻尼平滑与高速制动保持。 */
    .near_damping_blend_deg = 3.0f,
    .near_brake_release_rpm = 6.0f,
    .near_brake_full_rpm = 18.0f,
    .approach_error_deg = 35.0f,
    .approach_speed_rpm = 35.0f,
    .approach_damping_gain = 0.55f,
    .far_damping_gain = 0.35f
};

/* 哨兵小Yaw独立串级参数：低惯量轻枪头，放宽近端限速并加强相对阻尼以兼顾高速响应与无过冲急停。 */
static const YawControlConfig s_minor_yaw_control = {
    .manual_rate_deg_s = 615.234375f,
    .manual_stick_gain = 1.0f,
    .manual_speed_rpm = 80.0f,
    .manual_stop_speed_rpm = 2.0f,
    .vision_speed_rpm = 100.0f,
    .speed_loop_only = false,
    .near_error_deg = 3.0f,
    .near_speed_rpm = 30.0f,
    .brake_speed_rpm = 55.0f,
    .near_damping_gain = 0.78f,
    .near_damping_blend_deg = 1.5f,
    .near_brake_release_rpm = 6.0f,
    .near_brake_full_rpm = 18.0f,
    .approach_error_deg = 12.0f,
    .approach_speed_rpm = 55.0f,
    .approach_damping_gain = 0.65f,
    .far_damping_gain = 0.45f
};

/* 驱动速度环 RPM -> 原始电流，内环默认关闭。GM6020 刻度 -> RPM -> 电压。 */
static const MotorConfig_t g_motor_configs_sentry_swerve[] = {
    {
        DJI_M(CAN_CHANNEL_1, SENTRY_DRIVE_A_ID),
        .motor_id = 1, .direction = -1, /* 与 A 轮舵向零点的半圈偏移配对。 */
        .type = MOTOR_TYPE_M3508, .role = MOTOR_ROLE_CHASSIS_DRIVE,
        .limits.m3508.speed_limit = 6000.0f,
        .pid_outer = {4.15f, 20.0f, 0.0f, 12000.0f, 4000.0f},
        .pid_inner = {0}
    },
    {
        DJI_M(CAN_CHANNEL_1, SENTRY_DRIVE_B_ID),
        .motor_id = 2, .direction = 1, /* B 轮零点为 6500 时的滚动正向。 */
        .type = MOTOR_TYPE_M3508, .role = MOTOR_ROLE_CHASSIS_DRIVE,
        .limits.m3508.speed_limit = 6000.0f,
        .pid_outer = {4.05f, 10.0f, 0.0f, 12000.0f, 4000.0f},
        .pid_inner = {0}
    },
    {
        DJI_GM(CAN_CHANNEL_1, SENTRY_STEER_A_ID, GM6020_COMMAND_VOLTAGE),
        .motor_id = 3, .direction = 1, .role = MOTOR_ROLE_CHASSIS_STEER,
        .limits.gm6020 = {.angle_max = 8191.0f, .initial_angle = SENTRY_STEER_A_ZERO},
        .pid_outer = {0.24f, 0.0f, 0.0f, 108.3f, 0.0f},
        .pid_inner = {180.0f, 1200.0f, 0.0f, 18000.0f, 8000.0f}
    },
    {
        DJI_GM(CAN_CHANNEL_1, SENTRY_STEER_B_ID, GM6020_COMMAND_VOLTAGE),
        .motor_id = 4, .direction = 1, .role = MOTOR_ROLE_CHASSIS_STEER,
        .limits.gm6020 = {.angle_max = 8191.0f, .initial_angle = SENTRY_STEER_B_ZERO},
        .pid_outer = {0.24f, 0.0f, 0.0f, 108.3f, 0.0f},
        .pid_inner = {180.0f, 1200.0f, 0.0f, 18000.0f, 8000.0f}
    },
    {
        DJI_GM(CAN_CHANNEL_1, SENTRY_BIG_YAW_ID, GM6020_COMMAND_VOLTAGE),
        /* 实测该大yaw电调指令极性与编码方向相反，通过 protocol.dji.invert_command 在适配层统一反转；
         * 控制器内部与前馈保持原生正向约定，速度斜率实测约 120 counts/RPM，前馈取 100 counts/RPM (~83%)。 */
        .protocol.dji.invert_command = true,
        .motor_id = 5, .direction = 1, .role = MOTOR_ROLE_GIMBAL_YAW,
        .limits.gm6020 = {.angle_max = 8191.0f, .initial_angle = -1.0f},
        .feedforward = {.velocity_gain = 100.0f, .bias = 0.0f, .output_max = 6000.0f},
        .yaw_control = &s_yaw_control,
        /* 锁角外环按 RPM/tick 回正；速度环按电压原始刻度/RPM 比例反馈，积分时间单位为秒。 */
        .pid_outer = {1.15f, 0.0f, 0.0f, 80.0f, 0.0f},
        .pid_inner = {185.0f, 750.0f, 0.0f, 18000.0f, 6500.0f}
    },
    {
        DJI_GM(CAN_CHANNEL_2, SENTRY_SMALL_YAW_ID, GM6020_COMMAND_VOLTAGE),
        .motor_id = 6, .direction = 1, .role = MOTOR_ROLE_GIMBAL_YAW_MINOR,
        .limits.gm6020 = {.angle_max = 8191.0f, .initial_angle = -1.0f},
        .feedforward = {.velocity_gain = 100.0f, .bias = 0.0f, .output_max = 5000.0f},
        .yaw_control = &s_minor_yaw_control,
        .pid_outer = {0.26f, 0.0f, 0.0f, SENTRY_SMALL_YAW_OUTER_MAX_RPM, 0.0f},
        .pid_inner = {500.0f, 2400.0f, 0.0f, SENTRY_SMALL_YAW_INNER_OUT_MAX, SENTRY_SMALL_YAW_INNER_INT_MAX}
    },
    {
        DJI_GM_MODE(CAN_CHANNEL_2, SENTRY_PITCH_ID, GM6020_COMMAND_VOLTAGE, SENTRY_PITCH_CTRL_MODE),
        .motor_id = 7, .direction = 1, .role = MOTOR_ROLE_GIMBAL_PITCH,
        .limits.gm6020 = {
            .angle_min = SENTRY_PITCH_MIN, .angle_max = SENTRY_PITCH_MAX,
            .safe_angle_min = SENTRY_PITCH_SAFE_MIN, .safe_angle_max = SENTRY_PITCH_SAFE_MAX,
            .initial_angle = SENTRY_PITCH_ZERO, .gravity_zero_angle = SENTRY_PITCH_ZERO
        },
        .feedforward = {.velocity_gain = 100.0f, .bias = 0.0f, .output_max = 5500.0f},
        .pitch_control = &s_pitch_control,
        .pid_outer = {0.30f, 0.0f, 0.0f, 60.0f, 0.0f},
        .pid_inner = {420.0f, 2200.0f, 0.0f, 18000.0f, 8000.0f}
    },
    /* 发射控制器按发现顺序给定负、正转速，左轮必须排在右轮前。 */
    {
        DJI_M(CAN_CHANNEL_2, SENTRY_FRICTION_L_ID),
        .motor_id = 9, .direction = -1,
        .type = MOTOR_TYPE_M3508, .role = MOTOR_ROLE_SHOOTER_FRICTION,
        .limits.m3508.speed_limit = 10000.0f,
        .pid_outer = {7.3f, 0.8f, 0.08f, 12000.0f, 20000.0f},
        .pid_inner = {0}
    },
    {
        DJI_M(CAN_CHANNEL_2, SENTRY_FRICTION_R_ID),
        .motor_id = 8, .direction = 1,
        .type = MOTOR_TYPE_M3508, .role = MOTOR_ROLE_SHOOTER_FRICTION,
        .limits.m3508.speed_limit = 10000.0f,
        .pid_outer = {7.3f, 0.8f, 0.08f, 12000.0f, 20000.0f},
        .pid_inner = {0}
    },
    {
        DJI_M(CAN_CHANNEL_2, SENTRY_LOADER_ID),
        .motor_id = 10, .direction = 1,
        .type = MOTOR_TYPE_M2006, .role = MOTOR_ROLE_SHOOTER_FEED,
        .limits.m3508.speed_limit = 10000.0f,
        .pid_outer = {10.0f, 1.0f, 0.0f, 5000.0f, 5000.0f},
        .pid_inner = {0}
    }
};

const RobotConfig_t g_robot_config_sentry_swerve = {
    .name = "Sentry Swerve Standard",
    .chassis_type = CHASSIS_TYPE_SWERVE,
    .chassis_motor_count = 4,
    .gimbal_motor_count = 3,
    .shooter_motor_count = 3,
    .motor_configs = g_motor_configs_sentry_swerve,
    .total_motor_count = sizeof(g_motor_configs_sentry_swerve) / sizeof(MotorConfig_t),
    .enable_imu_calibration = 1,
    .mute_offline_alarm_buzzer = true,
    .chassis_follow = &s_chassis_follow,
    .swerve = &g_swerve_sentry,
    .nav_bridge = &s_nav_bridge,
    .dual_yaw = &s_dual_yaw
};
