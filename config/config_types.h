/*
 * 定义车型、电机、控制模式和机器人配置的公共数据结构。
 * 这里只描述数据，不包含硬件读写或控制流程。
 */
#ifndef CONFIG_TYPES_H
#define CONFIG_TYPES_H

#include <stdint.h>
#include <stdbool.h>

/** Chassis kinematics family selected by a robot configuration. */
typedef enum {
    CHASSIS_TYPE_MECANUM = 0,
    CHASSIS_TYPE_SWERVE,
    CHASSIS_TYPE_OMNI
} ChassisType_e;

#define OMNI_WHEEL_COUNT 4U

/* Wheel position in metres: +x forward, +y left, +yaw counterclockwise.
 * drive_x/y is the unit vector of positive wheel travel, not the roller axis.
 * MotorConfig.direction converts that wheel direction to signed rotor RPM.
 */
typedef struct {
    uint8_t motor_id;
    float x_m;
    float y_m;
    float drive_x;
    float drive_y;
    float radius_m;
    float reduction_ratio; /* Rotor revolutions per wheel revolution, positive. */
} OmniWheelConfig;

typedef struct {
    uint8_t configured; /* Geometry supplied; motor signs still need a wheel test. */
    float max_translation_mps;
    float max_rotation_radps;
    OmniWheelConfig wheels[OMNI_WHEEL_COUNT];
} OmniChassisConfig;

/* 云台相对底盘的安装标定；仅用于中档平移坐标换算，不是云台位置目标。 */
typedef struct {
    uint16_t yaw_forward_ticks; /* GM6020单圈0..8191，云台指向底盘正前方。 */
    int8_t yaw_ccw_sign;        /* 底盘相对云台逆时针角的编码符号：云台逆时针转时编码增大则取-1，减小则取+1。 */
} ChassisFollowConfig;

typedef struct {
    bool enabled;                /* 关闭时大 yaw 独立控制，小 yaw 保持零输出。 */
    bool follow_disabled;        /* true 时小 yaw 单独调参，大 yaw 保持零输出而不启动跟随。 */
    uint16_t minor_center_ticks; /* 机械中位，0..8191。 */
    float minor_half_range_deg;  /* 中位两侧对称主动软限位，(0, 95] 度。 */
    float minor_safe_half_range_deg; /* 越界立即断力锁定的安全半行程；0 时兼容沿用 minor_half_range_deg + 10°。 */
    int8_t minor_ccw_sign;       /* 俯视逆时针方向的编码增量符号。 */
    float follow_deadband_deg;
    float follow_hold_deadband_deg; /* 非巡航态保持/回中死区；0 沿用 follow_deadband_deg，启用须在 [follow_deadband_deg, minor_half_range_deg)。 */
    float follow_kp_rpm_per_deg;
    float follow_max_rpm;
} DualYawConfig;

/**
 * @brief CAN channel enumeration
 */
typedef enum {
    CAN_CHANNEL_1 = 0,
    CAN_CHANNEL_2 = 1,
    CAN_CHANNEL_COUNT
} CAN_Channel_t;

/**
 * @brief Motor type enumeration
 */
typedef enum {
    MOTOR_TYPE_M3508,    // M3508 brushless motor with C620 ESC
    MOTOR_TYPE_GM6020,   // GM6020 brushless gimbal motor
    MOTOR_TYPE_M2006,    // M2006 motor (for future use)
    MOTOR_TYPE_VENDOR_DEFINED = 255
} MotorType_e;

/** Motor protocol/vendor. Zero intentionally preserves all existing configs. */
typedef enum {
    MOTOR_VENDOR_DJI = 0,
    MOTOR_VENDOR_DM,
    MOTOR_VENDOR_BENMO,
    MOTOR_VENDOR_LK
} MotorVendor_e;

/* GM6020 driver mode must match its Assistant current-loop switch. */
typedef enum {
    GM6020_COMMAND_VOLTAGE = 0, /* Preserve existing zero-initialized configs. */
    GM6020_COMMAND_CURRENT
} GM6020CommandMode_e;

/* 本末 BM1505B 的两种运行指令格式。 */
typedef enum {
    BENMO_CONTROL_RAW_CURRENT = 0x01,
    BENMO_CONTROL_SPEED_RPM_X10 = 0x02
} BenmoControlMode_e;

/**
 * Per-motor control switch. APPLICATION is the compatibility mode used by the
 * existing controllers. Other modes are executed by MotorService when the
 * application supplies a configured setpoint.
 */
typedef enum {
    MOTOR_CONTROL_APPLICATION = 0,
    MOTOR_CONTROL_DISABLED,
    MOTOR_CONTROL_OPEN_LOOP_CURRENT,
    MOTOR_CONTROL_SPEED,
    MOTOR_CONTROL_POSITION,
    MOTOR_CONTROL_POSITION_SPEED_CASCADE
} MotorControlMode_e;

/**
 * @brief Motor role enumeration
 * Defines the functional role of each motor in the robot system
 */
typedef enum {
    MOTOR_ROLE_CHASSIS_DRIVE,      // Chassis drive motor (mecanum or swerve)
    
    MOTOR_ROLE_CHASSIS_STEER,      // Swerve drive steering motor
    MOTOR_ROLE_GIMBAL_YAW,         // Gimbal yaw axis
    MOTOR_ROLE_GIMBAL_PITCH,       // Gimbal pitch axis
    MOTOR_ROLE_SHOOTER_FEED,       // Shooter feed/turntable motor
    MOTOR_ROLE_SHOOTER_FRICTION,   // Shooter friction wheel motor
    MOTOR_ROLE_GIMBAL_YAW_MINOR    // Limited-travel yaw above the turret
} MotorRole_e;

/**
 * @brief PID parameters structure
 */
typedef struct {
    float kp;              // Proportional gain
    float ki;              // Integral gain
    float kd;              // Derivative gain
    float output_max;      // Maximum output value
    float integral_max;    // Maximum integral value (anti-windup)
} PIDParams_t;

/* yaw 应用参数；速度调试开关只绕过位置环，不改变电调模式或 PID 参数。 */
typedef struct {
    float manual_rate_deg_s;       /* 满杆目标角速度；速度调试时除以6得到RPM。 */
    float manual_stick_gain;       /* 手动摇杆输入放大倍数；1.0表示不放大。 */
    float manual_speed_rpm;        /* 普通推杆、回中和小陀螺稳头共用的速度上限。 */
    float manual_stop_speed_rpm;   /* 回中后低于此实际速度并持续停稳再锁角；0关闭快速停车。 */
    float vision_speed_rpm;        /* 明确进入视觉模式时的速度上限。 */
    bool speed_loop_only;          /* true：暂时旁路位置环，只调电机RPM速度环。 */
    float near_error_deg;          /* 进入近目标/低速区的位置误差阈值，单位度。 */
    float near_speed_rpm;          /* 近目标/低速区的目标速度上限，单位RPM。 */
    float brake_speed_rpm;         /* 全误差区反向制动时的独立速度上限，单位RPM。 */
    float near_damping_gain;       /* 近目标/低速区的实际RPM阻尼系数。 */
    float near_damping_blend_deg;  /* 近端边界两侧的过渡半宽（度）；0保留硬切换。 */
    float near_brake_release_rpm;  /* 制动保持解除速度；与full同时为0关闭保持。 */
    float near_brake_full_rpm;     /* 达到此实际RPM使用完整制动阻尼，须大于release。 */
    float approach_error_deg;      /* 进入接近/中速区的位置误差阈值，单位度。 */
    float approach_speed_rpm;      /* 接近/中速区的目标速度上限，单位RPM。 */
    float approach_damping_gain;   /* 接近/中速区的实际RPM阻尼系数。 */
    float far_damping_gain;        /* 远距离/高速区的实际RPM阻尼系数。 */
} YawControlConfig;

/* pitch只保留时间积分输入和单一速度阻尼；PID仍由电机配置提供。 */
typedef struct {
    float manual_rate_deg_s;       /* 满杆基础目标变化率，度/秒。 */
    float manual_stick_gain;       /* 无量纲摇杆倍率。 */
    float velocity_damping_gain;   /* 实际RPM阻尼；0关闭，须有限且非负。 */
    float load_reference_ticks;    /* 拟合坐标原点，不是新的机械零点/限位。 */
    float load_bias;               /* 原点负载电压指令刻度。 */
    float load_slope_per_tick;     /* 电压指令刻度/编码刻度。 */
    float load_min_ticks;          /* 实测拟合范围；范围外钳位，不改变目标限位。 */
    float load_max_ticks;
    float load_gain;               /* 拟合补偿启用比例[0,1]；0关闭。 */
    float load_output_max;         /* 补偿绝对限幅，电压指令刻度；0关闭。 */
    float pitch_linkage_ratio;     /* 视觉增量换算：枪管角度/电机角度，0 表示直驱 1:1。 */
} PitchControlConfig;

/* 仅由云台应用在速度PID之后叠加，不改变PID算法或电调模式。 */
typedef struct {
    float velocity_gain; /* 原始命令刻度/RPM，乘速度内环目标；不再乘motor direction。 */
    float bias;          /* 有符号原始命令刻度，零速时也存在；不是重力幅值。 */
    float output_max;    /* 前馈合计绝对限幅；0关闭，启用时须有限且>0。 */
} GimbalFeedforwardConfig;

/**
 * @brief Motor configuration structure
 * Contains all parameters needed to configure a single motor
 */
typedef struct {
    // Basic identification
    uint8_t motor_id;              // Logical motor ID (0-15)
    uint8_t offline_alarm_id;      /* 红灯次数1..16，由车型指定；0表示尚未配置报码。 */
    MotorVendor_e vendor;          // CAN protocol/vendor adapter
    MotorType_e type;              // Motor type
    MotorRole_e role;              // Functional role
    MotorControlMode_e control_mode; // Runtime command interpretation

    // CAN communication parameters
    CAN_Channel_t can_channel;     // CAN bus channel (CAN_CHANNEL_1 or CAN_CHANNEL_2)
    uint16_t can_rx_id;            // CAN ID for receiving feedback
    uint16_t can_tx_id;            // CAN command group selected by the motor protocol
    uint16_t tx_command_ttl_ms;    /* 0采用20ms默认值；从输出生成开始，重试不续期。 */
    uint16_t tx_abort_timeout_ms;  /* 0采用20ms默认值；取消未完成则锁定输出。 */
    uint8_t tx_slot;               // Slot position in TX frame (0-3)

    // Motor-specific parameters
    int8_t direction;              // Motor direction: +1 or -1

    // Type-specific limits (union to save memory)
    union {
        // GM6020-specific parameters
        struct {
            float angle_min;            // Minimum commanded angle limit (encoder units)
            float angle_max;            // Maximum commanded angle limit (encoder units)
            float safe_angle_min;       // Optional startup/feedback safety lower bound; 0 falls back to angle_min.
            float safe_angle_max;       // Optional startup/feedback safety upper bound; 0 falls back to angle_max.
            float gravity_compensation; // Gravity compensation torque (for pitch axis)
            float initial_angle;        // 编码器刻度；pitch启动/重新对齐目标，负数则锁存当前位置。
            float gravity_zero_angle;   // 云台应用重力正弦项的零点，绝对编码刻度；默认0保留原生编码基准。
            bool enable_yaw_pitch_compensation; // 默认false；true允许旧yaw耦合算法改写pitch目标，与重力项独立。
        } gm6020;

        // M3508-specific parameters
        struct {
            float speed_limit;          // Maximum speed (RPM)
        } m3508;
    } limits;

    /*
     * 厂商协议参数。新增型号时只改所选车型配置，不把型号常数写进驱动。
     * DJI 全零配置沿用 GM6020 电压控制；电流模式必须显式指定。
     */
    union {
        struct {
            GM6020CommandMode_e gm6020_mode;
            int16_t command_limit; /* Native counts; 0 uses the protocol maximum. */
            bool invert_command;   /* True only when wire command polarity is opposite to encoder/RPM. */
        } dji;
        struct {
            float position_min;
            float position_max;
            float velocity_min;
            float velocity_max;
            float torque_min;
            float torque_max;
        } dm;
        struct {
            int16_t command_limit;
            uint32_t encoder_counts_per_rev;
        } lk;
        struct {
            uint8_t motor_address;
            BenmoControlMode_e command_mode;
            uint8_t feedback_mode;
            int16_t command_limit;
        } benmo;
    } protocol;

    /* 云台通常为位置/速度环。普通底盘M3508驱动轮在APPLICATION模式下为速度/电流环，
     * 电流环output_max=0表示不启用，保留原速度单环；速度用RPM，电流用原始刻度。
     */
    PIDParams_t pid_outer;
    PIDParams_t pid_inner;
    const PitchControlConfig *pitch_control; /* pitch必填；绝对限位仍由limits提供。 */
    const YawControlConfig *yaw_control; /* 仅yaw应用读取；缺配置时禁止yaw出力。 */
    GimbalFeedforwardConfig feedforward; /* yaw/pitch前馈；省略时全零关闭。 */
} MotorConfig_t;

#define SWERVE_MODULE_COUNT 2U

typedef struct {
    uint8_t drive_motor_id;
    uint8_t steer_motor_id;
    float steer_init_ticks;
    float spin_tangent_offset_ticks;
    float spin_drive_sign;
} SwerveModuleConfig;

typedef struct {
    bool configured;
    int8_t steer_ccw_sign;
    float drive_max_rpm;
    float spin_drive_rpm;
    float vel_deadband;
    float spin_to_translate_deadband;
    float drive_output_deadband_rpm;
    PIDParams_t drive_common_pid; /* 等幅运动的平均转速环，输出为每轮电流原始刻度。 */
    float drive_current_slew_s;   /* 每秒允许增加的电流指令幅值，原始刻度/s。 */
    float drive_accel_rpm_s;     /* M3508 转子目标变化率，RPM/s。 */
    float drive_decel_rpm_s;
    float drive_sync_deadband_rpm;
    PIDParams_t drive_sync_pid;  /* 同向化后的完整转速差 RPM -> 每轮反向叠加的电流刻度。 */
    float steer_max_delta_deg;
    float steer_deadband_deg;
    float steer_drive_gate_deg;
    float steer_speed_limit_rpm;
    float steer_alignment_threshold_ticks;
    uint32_t steer_alignment_timeout_ms;
    uint16_t steer_alignment_stable_cycles;
    bool enable_spin_translate_mix;
    float spin_translate_scale;
    SwerveModuleConfig modules[SWERVE_MODULE_COUNT];
} SwerveChassisConfig;

typedef struct {
    bool enabled;
    bool allow_autonomy_without_rc;
    bool allow_reloc_scan;
    bool allow_bt_scan;
    bool send_st_telemetry;
    float max_scan_yaw_rate_deg_s;
    bool enable_sp_vision;     /* true: 接收 29B SP 绝对角视觉帧并回传 43B SP 四元数帧。 */
    int8_t sp_yaw_sign;        /* SP 线协议 yaw 相对 IMU 逆时针 yaw 的符号（-1 兼容 sentry.yaml）。 */
    int8_t sp_pitch_sign;      /* SP 线协议 pitch 相对 IMU 抬头 pitch 的符号（+1 兼容 sentry.yaml）。 */
    int8_t sp_roll_sign;       /* SP 线协议 roll 相对 IMU roll 的符号。 */
    float sp_bullet_speed_mps; /* 裁判系统接入前的名义弹速（m/s）。 */
} NavBridgeConfig;

/**
 * @brief Robot configuration structure
 * Top-level configuration for a complete robot
 */
typedef struct {
    const char *name;                    // Robot configuration name
    ChassisType_e chassis_type;          // Selected chassis strategy
    uint8_t chassis_motor_count;         // Number of chassis motors
    uint8_t gimbal_motor_count;          // Number of gimbal motors
    uint8_t shooter_motor_count;         // Number of shooter motors
    const MotorConfig_t *motor_configs;  // Pointer to motor configuration array
    uint8_t total_motor_count;           // Total number of motors
    uint8_t enable_imu_calibration;      // Enable IMU calibration at startup (1 = enabled, 0 = disabled)
    bool mute_offline_alarm_buzzer;      // true: offline alarm keeps LED codes without beeping
    const OmniChassisConfig *omni;       // NULL for other chassis families.
    const ChassisFollowConfig *chassis_follow; /* NULL保留该车型原有模式换算。 */
    const SwerveChassisConfig *swerve;
    const NavBridgeConfig *nav_bridge;
    const DualYawConfig *dual_yaw;
} RobotConfig_t;

#endif // CONFIG_TYPES_H
