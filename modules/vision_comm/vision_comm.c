/**
 * @file vision_comm.c
 * @brief Vision communication module - using USB CDC
 * @note The USB callback currently uses the basic receive path. The enhanced
 *       validation/filter path exists below but is not connected to USB yet.
 */

#include "vision_comm.h"
#include "vision_config.h"
#include "vision_messages.h"
#include "seasky_protocol.h"
#include "message_center.h"
#include "gyro_data.h"
#include "bsp_time.h"
#include "bsp_usb.h"
#include "bsp_critical.h"
#include "robot_config.h"
#include "logger.h"
#include <string.h>
#include <stdio.h>
#include <math.h>

static SentryBridgeCommand sentry_command;
static SentryBridgeFireCommand sentry_fire_command;
static SentryBridgeTelemetry sentry_telemetry;

static const NavBridgeConfig *s_nav;
static volatile bool s_sentry_rx_seen;
static bool s_st_next;
static uint32_t s_sp_sequence;

static Vision_Recv_s recv_data;
static Vision_Send_s send_data;

// USB CDC receive processing buffer
static uint8_t s_stream[SENTRY_BRIDGE_SX_SIZE];
static unsigned s_used;

// Vision send frequency control (100Hz = 10ms interval)
#define VISION_SEND_INTERVAL_MS 10
static uint32_t last_send_time = 0;

// Diagnostic and quality monitoring
static VisionDiagnostics g_diag;
static VisionDataQuality g_data_quality;
static ControlDiagnostics g_ctrl_diag;

// Moving average filter buffers
#define MAX_FILTER_SIZE 10
static float pitch_history[MAX_FILTER_SIZE];
static float yaw_history[MAX_FILTER_SIZE];
static uint8_t filter_index = 0;
static uint8_t filter_count = 0;

// EMA filter state
static float pitch_ema = 0.0f;
static float yaw_ema = 0.0f;
static bool ema_initialized = false;

static float sp_axis_sign(int8_t configured)
{
    return configured == -1 ? -1.0f : 1.0f;
}

static void publish_sp_vision_target(const SentrySpVisionCommand *sp)
{
    float yaw_sign = sp_axis_sign(s_nav->sp_yaw_sign);
    float pitch_sign = sp_axis_sign(s_nav->sp_pitch_sign);
    uint8_t fire_mode = VISION_FIRE_NONE;
    uint8_t target_state = VISION_TARGET_NONE;
    if (sp->mode == 1U) {
        fire_mode = VISION_AIM_ONLY;
        target_state = VISION_TARGET_CONVERGING;
    } else if (sp->mode == 2U) {
        fire_mode = VISION_FIRE_AUTO;
        target_state = VISION_TARGET_READY;
    }
    VisionTargetMessage target = {
        .schema_version = VISION_TARGET_SCHEMA_VERSION,
        .field_flags = VISION_FIELD_ABSOLUTE_WORLD | VISION_FIELD_VELOCITY |
                       VISION_FIELD_SOURCE_TIMESTAMP,
        .sequence = ++s_sp_sequence,
        .source_timestamp_ms = BspTime_NowMs(),
        .yaw_error_rad = sp->yaw_rad * yaw_sign,
        .pitch_error_rad = sp->pitch_rad * pitch_sign,
        .distance_m = 0.0f,
        .target_yaw_rate_rad_s = sp->yaw_vel_rad_s * yaw_sign,
        .target_pitch_rate_rad_s = sp->pitch_vel_rad_s * pitch_sign,
        .confidence = 1.0f,
        .target_id = 0U,
        .fire_mode = fire_mode,
        .target_state = target_state,
        .valid = sp->mode == 1U || sp->mode == 2U
    };
    (void)MsgCenter_Publish(TOPIC_VISION_TARGET, &target, sizeof(target));
}

static void send_sp_gimbal_telemetry(const SensorData *sensor_data)
{
    /* CDC retains the buffer until transfer completion. */
    static uint8_t frames[2][SENTRY_BRIDGE_SP_TX_SIZE];
    static unsigned next;
    if (!s_nav || !s_nav->enable_sp_vision || !sensor_data) return;

    const float deg_to_rad = 0.017453292519943295f;
    float yaw_sign = sp_axis_sign(s_nav->sp_yaw_sign);
    float pitch_sign = sp_axis_sign(s_nav->sp_pitch_sign);
    float roll_sign = sp_axis_sign(s_nav->sp_roll_sign);

    float yaw_rad = remainderf(sensor_data->yaw, 360.0f) * deg_to_rad * yaw_sign;
    float pitch_rad = sensor_data->pitch * deg_to_rad * pitch_sign;
    float roll_rad = sensor_data->roll * deg_to_rad * roll_sign;
    if (!isfinite(yaw_rad) || !isfinite(pitch_rad) || !isfinite(roll_rad)) return;

    float gz = sensor_data->imu_valid ? sensor_data->g_gz_cal : sensor_data->g_gz;
    float gx = sensor_data->imu_valid ? sensor_data->g_gx_cal : sensor_data->g_gx;
    if (!isfinite(gz)) gz = 0.0f;
    if (!isfinite(gx)) gx = 0.0f;

    float bullet_speed = (isfinite(s_nav->sp_bullet_speed_mps) &&
                          s_nav->sp_bullet_speed_mps > 0.0f)
                             ? s_nav->sp_bullet_speed_mps
                             : 25.0f;

    SentrySpGimbalTelemetry sp = {
        .mode = 1U, /* AUTO_AIM */
        .yaw_rad = yaw_rad,
        .yaw_vel_rad_s = gz * yaw_sign,
        .pitch_rad = pitch_rad,
        .pitch_vel_rad_s = gx * pitch_sign,
        .bullet_speed_mps = bullet_speed,
        .bullet_count = 0U
    };
    SentryBridge_YprToQuaternion(yaw_rad, pitch_rad, roll_rad, sp.q);

    size_t built = SentryBridge_BuildSp(&sp, frames[next], sizeof(frames[next]));
    if (built == SENTRY_BRIDGE_SP_TX_SIZE && BspUsb_Write(frames[next], (uint16_t)built)) {
        next ^= 1U;
    }
}

/**
 * @brief USB CDC receive callback function (called from CDC_Receive_FS)
 */
void VisionComm_RxCallback(uint8_t *buf, uint32_t len)
{
    if (!buf) return;
    /* CDC may split or concatenate frames. Validate the fixed Seasky/SX/SP payload
     * length before calling decoders so malformed headers resync cleanly. */
    while (len--) {
        s_stream[s_used++] = *buf++;
        while (s_used) {
            bool accepted = false;
            unsigned frame_len = 1U;
            if (s_stream[0] == PROTOCOL_CMD_ID &&
                (s_used < 2 || s_stream[1] == 10U) && (s_used < 3 || s_stream[2] == 0)) {
                if (s_used < VISION_RECV_SIZE) break;
                uint16_t flags;
                if (get_protocol_info(s_stream, &flags, (uint8_t *)&recv_data.pitch) == 1U) {
                    recv_data.fire_mode = (Fire_Mode_e)(flags & 3U);
                    recv_data.target_state = (Target_State_e)((flags >> 2) & 3U);
                    recv_data.target_type = (Target_Type_e)((flags >> 4) & 15U);
                    recv_data.updated = 1U;
                    (void)MsgCenter_Publish(TOPIC_VISION_DATA, &recv_data, sizeof(recv_data));
                    accepted = true;
                    frame_len = VISION_RECV_SIZE;
                }
            } else if (s_nav && s_stream[0] == 'S') {
                if (s_used < 2U) break;
                if (s_stream[1] == 'X') {
                    if (s_used < SENTRY_BRIDGE_SX_SIZE) break;
                    SentryBridgeCommand parsed;
                    if (SentryBridge_ParseSx(s_stream, SENTRY_BRIDGE_SX_SIZE,
                                             &parsed, BspTime_NowMs())) {
                        BspCriticalState key = BspCritical_Enter();
                        sentry_command = parsed;
                        s_sentry_rx_seen = true;
                        BspCritical_Exit(key);
                        accepted = true;
                        frame_len = SENTRY_BRIDGE_SX_SIZE;
                    }
                } else if (s_stream[1] == 'F') {
                    if (s_used < SENTRY_BRIDGE_SF_SIZE) break;
                    SentryBridgeFireCommand parsed_fire;
                    if (SentryBridge_ParseSf(s_stream, SENTRY_BRIDGE_SF_SIZE,
                                             &parsed_fire, BspTime_NowMs())) {
                        BspCriticalState key = BspCritical_Enter();
                        sentry_fire_command = parsed_fire;
                        BspCritical_Exit(key);
                        accepted = true;
                        frame_len = SENTRY_BRIDGE_SF_SIZE;
                    }
                } else if (s_nav->enable_sp_vision && s_stream[1] == 'P') {
                    if (s_used < SENTRY_BRIDGE_SP_RX_SIZE) break;
                    SentrySpVisionCommand sp;
                    if (SentryBridge_ParseSp(s_stream, SENTRY_BRIDGE_SP_RX_SIZE, &sp)) {
                        publish_sp_vision_target(&sp);
                        accepted = true;
                        frame_len = SENTRY_BRIDGE_SP_RX_SIZE;
                    }
                }
            }
            unsigned consumed = accepted ? frame_len : 1U;
            s_used -= consumed;
            memmove(s_stream, s_stream + consumed, s_used);
        }
    }
}

void VisionComm_StartReceive(void)
{
    // USB CDC reception is handled automatically by the USB stack
    // No action needed - the CDC_Receive_FS callback will be called automatically
}

/**
 * @brief IMU update callback - sends vision data at controlled frequency
 */
static void on_imu_update(const MsgEvent *ev, void *user_data)
{
    (void)user_data;
    
    if (ev->size == sizeof(SensorData)) {
        const SensorData *sensor_data = (const SensorData *)ev->data;
        uint32_t current_time = BspTime_NowMs();

        // Control send frequency (100Hz)
        if (current_time - last_send_time >= VISION_SEND_INTERVAL_MS) {
            // Set attitude data from gimbal IMU
            VisionComm_SetAltitude(sensor_data->g_gz, sensor_data->g_gx, sensor_data->g_gy);
            VisionComm_SetFlag(COLOR_BLUE, VISION_MODE_AIM, SMALL_AMU_15);
            /* One CDC transfer per slot. Keep full vision rate until valid SX. */
            bool share = s_nav && s_nav->send_st_telemetry && s_sentry_rx_seen;
            if (share && s_st_next) VisionComm_SendSentryTelemetry();
            else if (s_nav && s_nav->enable_sp_vision) send_sp_gimbal_telemetry(sensor_data);
            else VisionComm_Send();
            s_st_next = share && !s_st_next;

            last_send_time = current_time;
        }
    }
}

/**
 * @brief Initialize vision communication
 */
Vision_Recv_s *VisionComm_Init(void)
{
    /* USB reception can start before the application manifest runs. */
    BspCriticalState key = BspCritical_Enter();
    memset(&recv_data, 0, sizeof(Vision_Recv_s));
    memset(&send_data, 0, sizeof(Vision_Send_s));
    const RobotConfig_t *robot = RobotConfig_Get();
    s_nav = robot && robot->nav_bridge && robot->nav_bridge->enabled ? robot->nav_bridge : NULL;
    sentry_command = (SentryBridgeCommand){0};
    sentry_telemetry = (SentryBridgeTelemetry){0};
    s_used = 0;
    s_st_next = false;
    s_sentry_rx_seen = false;
    s_sp_sequence = 0U;
    last_send_time = 0;
    BspCritical_Exit(key);

    // Initialize diagnostics
    memset(&g_diag, 0, sizeof(VisionDiagnostics));
    memset(&g_data_quality, 0, sizeof(VisionDataQuality));
    memset(&g_ctrl_diag, 0, sizeof(ControlDiagnostics));

    // Initialize filter buffers
    memset(pitch_history, 0, sizeof(pitch_history));
    memset(yaw_history, 0, sizeof(yaw_history));
    filter_index = 0;
    filter_count = 0;
    ema_initialized = false;

    // Initialize configuration to defaults
    VisionConfig_Reset();

    // Subscribe to IMU updates for sending vision data
    (void)MsgCenter_Subscribe(TOPIC_IMU_UPDATE, on_imu_update, NULL);

    LOG_INFO(LOG_TAG_VIS, "Vision communication initialized with diagnostics");

    // Note: USB CDC reception is handled automatically by the USB stack
    // No need to manually start reception

    return &recv_data;
}

bool VisionComm_GetSentryCommand(SentryBridgeCommand *command)
{
    if (!command) return false;
    BspCriticalState critical = BspCritical_Enter();
    if (sentry_command.valid &&
        BspTime_NowMs() - sentry_command.received_ms > SENTRY_BRIDGE_CMD_TIMEOUT_MS)
        sentry_command.valid = false;
    *command = sentry_command;
    BspCritical_Exit(critical);
    return command->valid;
}

bool VisionComm_GetSentryFireCommand(SentryBridgeFireCommand *command)
{
    if (!command) return false;
    BspCriticalState critical = BspCritical_Enter();
    if (sentry_fire_command.valid &&
        BspTime_NowMs() - sentry_fire_command.received_ms > SENTRY_BRIDGE_CMD_TIMEOUT_MS)
        sentry_fire_command.valid = false;
    *command = sentry_fire_command;
    BspCritical_Exit(critical);
    return command->valid;
}

static float s_minor_yaw_rad;
static bool s_minor_yaw_valid;

/* Both telemetry producers and the IMU sender run in control dispatch. */
void VisionComm_SetSentryCommandTelemetry(float cmd_vx, float cmd_vy, float cmd_wz)
{
    sentry_telemetry.cmd_vx = cmd_vx;
    sentry_telemetry.cmd_vy = cmd_vy;
    sentry_telemetry.cmd_wz = cmd_wz;
}

void VisionComm_SetSentryMeasuredVelocity(float real_vx, float real_vy, float real_wz)
{
    sentry_telemetry.real_vx = real_vx;
    sentry_telemetry.real_vy = real_vy;
    sentry_telemetry.real_wz = real_wz;
}

void VisionComm_SetSentryMinorYaw(float minor_yaw_rad, bool valid)
{
    if (valid && isfinite(minor_yaw_rad)) {
        s_minor_yaw_rad = minor_yaw_rad;
        s_minor_yaw_valid = true;
    } else {
        s_minor_yaw_rad = 0.0f;
        s_minor_yaw_valid = false;
    }
}

void VisionComm_SendSentryTelemetry(void)
{
    /* CDC retains the buffer until transfer completion. */
    static uint8_t frames[2][SENTRY_BRIDGE_ST_SIZE + SENTRY_BRIDGE_SY_SIZE];
    static unsigned next;
    if (!s_nav || !s_nav->send_st_telemetry || !s_sentry_rx_seen) return;
    size_t len = SentryBridge_BuildSt(&sentry_telemetry, frames[next], sizeof(frames[next]));
    if (!len) return;
    if (s_minor_yaw_valid && isfinite(s_minor_yaw_rad)) {
        len += SentryBridge_BuildSy(
            s_minor_yaw_rad, true, frames[next] + len, sizeof(frames[next]) - len);
    }
    if (BspUsb_Write(frames[next], (uint16_t)len)) {
        next ^= 1U;
    }
}

/**
 * @brief Set flags
 */
void VisionComm_SetFlag(Enemy_Color_e enemy_color, Work_Mode_e work_mode, Bullet_Speed_e bullet_speed)
{
    send_data.enemy_color = enemy_color;
    send_data.work_mode = work_mode;
    send_data.bullet_speed = bullet_speed;
}

/**
 * @brief Set attitude data
 */
void VisionComm_SetAltitude(float yaw, float pitch, float roll)
{
    send_data.yaw = yaw;
    send_data.pitch = pitch;
    send_data.roll = roll;
}

/**
 * @brief Send vision data
 */
void VisionComm_Send(void)
{
    static uint16_t flag_register;
    static uint8_t send_buff[2][VISION_SEND_SIZE];
    static unsigned next;
    static uint16_t tx_len;

    // Set flag register (example)
    flag_register = 30 << 8 | 0b00000001;

    // Convert data to seasky protocol packet
    get_protocol_send_data(0x02,                // cmd_id = 0x0002 (attitude data)
                          flag_register,
                          &send_data.yaw,       // 3 floats: yaw, pitch, roll
                          3,
                          send_buff[next],
                          &tx_len);

    // Send via USB CDC
    // Update send statistics only when USB accepted the frame.
    if (BspUsb_Write(send_buff[next], tx_len)) {
        next ^= 1U; /* CDC retains the accepted buffer until completion. */
        g_diag.total_sent++;
    }
}

/**
 * @brief Get receive data
 */
Vision_Recv_s *VisionComm_GetData(void)
{
    return &recv_data;
}

// =============================================================================
// Diagnostic and Monitoring Implementation (诊断和监控功能实现)
// =============================================================================

/**
 * @brief Apply moving average filter
 */
static void apply_moving_average(float pitch, float yaw, float *pitch_out, float *yaw_out)
{
    VisionConfig *cfg = VisionConfig_Get();
    uint8_t window = (cfg->filter_window > MAX_FILTER_SIZE) ? MAX_FILTER_SIZE : cfg->filter_window;

    // Add new data to circular buffer
    pitch_history[filter_index] = pitch;
    yaw_history[filter_index] = yaw;
    filter_index = (filter_index + 1) % window;
    if (filter_count < window) {
        filter_count++;
    }

    // Calculate average
    float pitch_sum = 0.0f, yaw_sum = 0.0f;
    for (uint8_t i = 0; i < filter_count; i++) {
        pitch_sum += pitch_history[i];
        yaw_sum += yaw_history[i];
    }

    *pitch_out = pitch_sum / filter_count;
    *yaw_out = yaw_sum / filter_count;
}

/**
 * @brief Apply exponential moving average filter
 */
static void apply_ema(float pitch, float yaw, float *pitch_out, float *yaw_out)
{
    VisionConfig *cfg = VisionConfig_Get();
    float alpha = cfg->ema_alpha;

    if (!ema_initialized) {
        pitch_ema = pitch;
        yaw_ema = yaw;
        ema_initialized = true;
    } else {
        pitch_ema = alpha * pitch + (1.0f - alpha) * pitch_ema;
        yaw_ema = alpha * yaw + (1.0f - alpha) * yaw_ema;
    }

    *pitch_out = pitch_ema;
    *yaw_out = yaw_ema;
}

/**
 * @brief Calculate noise level estimate
 */
static float calculate_noise_level(void)
{
    if (filter_count < 2) {
        return 0.0f;
    }

    // Calculate standard deviation as noise estimate
    float pitch_mean = 0.0f, yaw_mean = 0.0f;
    for (uint8_t i = 0; i < filter_count; i++) {
        pitch_mean += pitch_history[i];
        yaw_mean += yaw_history[i];
    }
    pitch_mean /= filter_count;
    yaw_mean /= filter_count;

    float pitch_variance = 0.0f, yaw_variance = 0.0f;
    for (uint8_t i = 0; i < filter_count; i++) {
        float pitch_diff = pitch_history[i] - pitch_mean;
        float yaw_diff = yaw_history[i] - yaw_mean;
        pitch_variance += pitch_diff * pitch_diff;
        yaw_variance += yaw_diff * yaw_diff;
    }

    float pitch_std = sqrtf(pitch_variance / filter_count);
    float yaw_std = sqrtf(yaw_variance / filter_count);

    // Return combined noise level (Euclidean norm)
    return sqrtf(pitch_std * pitch_std + yaw_std * yaw_std);
}

/**
 * @brief Validate received angle data
 */
ValidationResult VisionComm_ValidateData(float pitch, float yaw)
{
    VisionConfig *cfg = VisionConfig_Get();

    if (!cfg->enable_data_validation) {
        return VALIDATION_OK;
    }

    // Check angle range
    if (pitch < cfg->pitch_min || pitch > cfg->pitch_max ||
        yaw < cfg->yaw_min || yaw > cfg->yaw_max) {
        g_diag.out_of_range_count++;
        LOG_WARN(LOG_TAG_VIS, "Data out of range: P=%.3f Y=%.3f", pitch, yaw);
        return VALIDATION_OUT_OF_RANGE;
    }

    // Check timeout
    if (cfg->enable_timeout_check) {
        uint32_t current_time = BspTime_NowMs();
        uint32_t elapsed = current_time - g_diag.last_recv_time_ms;
        if (elapsed > cfg->data_timeout_ms && g_diag.total_received > 0) {
            g_diag.timeout_count++;
            g_diag.is_data_stale = true;
            LOG_WARN(LOG_TAG_VIS, "Data timeout: %lu ms", elapsed);
            return VALIDATION_TIMEOUT;
        }
    }

    return VALIDATION_OK;
}

/**
 * @brief Enhanced receive callback with validation and filtering
 */
void VisionComm_RxCallback_Enhanced(uint8_t *buf, uint32_t len)
{
    VisionConfig *cfg = VisionConfig_Get();
    uint16_t flag_register;
    uint32_t current_time = BspTime_NowMs();

    // Update receive statistics
    g_diag.total_received++;
    g_diag.last_recv_time_ms = current_time;
    g_diag.is_data_stale = false;

    // Validate packet length
    if (!buf || len != VISION_RECV_SIZE || buf[1] != 10U || buf[2] != 0U) {
        g_diag.length_errors++;
        g_data_quality.validation = VALIDATION_LENGTH_ERROR;
        LOG_ERROR(LOG_TAG_VIS, "Invalid packet length: %lu", len);
        return;
    }


    // Parse protocol
    uint16_t cmd_id = get_protocol_info(buf,
                                        &flag_register,
                                        (uint8_t *)&recv_data.pitch);

    if (cmd_id != 0x0001) {
        g_diag.cmd_id_errors++;
        g_data_quality.validation = VALIDATION_CMD_ID_ERROR;
        LOG_ERROR(LOG_TAG_VIS, "Unknown command ID: 0x%04X", cmd_id);
        return;
    }

    // Parse flags
    recv_data.fire_mode = (Fire_Mode_e)(flag_register & 0x03);
    recv_data.target_state = (Target_State_e)((flag_register >> 2) & 0x03);
    recv_data.target_type = (Target_Type_e)((flag_register >> 4) & 0x0F);

    // Store raw data
    g_data_quality.pitch_raw = recv_data.pitch;
    g_data_quality.yaw_raw = recv_data.yaw;
    g_data_quality.timestamp_ms = current_time;

    // Validate data
    ValidationResult validation = VisionComm_ValidateData(recv_data.pitch, recv_data.yaw);
    g_data_quality.validation = validation;

    if (validation != VALIDATION_OK) {
        // Don't use invalid data
        return;
    }

    // Apply filtering if enabled
    float pitch_filtered = recv_data.pitch;
    float yaw_filtered = recv_data.yaw;

    if (cfg->enable_filtering) {
        // Apply EMA filter (primary filter)
        apply_ema(recv_data.pitch, recv_data.yaw, &pitch_filtered, &yaw_filtered);

        // Also maintain moving average for noise estimation
        float pitch_ma, yaw_ma;
        apply_moving_average(recv_data.pitch, recv_data.yaw, &pitch_ma, &yaw_ma);

        // Update noise estimate
        g_data_quality.noise_estimate = calculate_noise_level();
        g_diag.data_noise_level = g_data_quality.noise_estimate;
    }

    // Update filtered data
    g_data_quality.pitch_filtered = pitch_filtered;
    g_data_quality.yaw_filtered = yaw_filtered;

    // Update recv_data with filtered values
    recv_data.pitch = pitch_filtered;
    recv_data.yaw = yaw_filtered;
    recv_data.updated = 1;

    // Publish vision data to message center
    (void)MsgCenter_Publish(TOPIC_VISION_DATA, &recv_data, sizeof(Vision_Recv_s));

    // Log received data (rate limited by logger)
    LOG_CSV(LOG_TAG_VIS, "RX,%.3f,%.3f,%.3f,%.3f,%d,%d",
            g_data_quality.pitch_raw, g_data_quality.yaw_raw,
            pitch_filtered, yaw_filtered,
            recv_data.target_state, validation);
}

/**
 * @brief Update control diagnostics
 */
void VisionComm_UpdateControlDiag(float pitch_pid_output, float yaw_pid_output,
                                   float pitch_error, float yaw_error)
{
    VisionConfig *cfg = VisionConfig_Get();

    g_ctrl_diag.pid_output_pitch = pitch_pid_output;
    g_ctrl_diag.pid_output_yaw = yaw_pid_output;
    g_ctrl_diag.angle_error_pitch = pitch_error;
    g_ctrl_diag.angle_error_yaw = yaw_error;

    // Check if error is in deadzone
    float error_magnitude = sqrtf(pitch_error * pitch_error + yaw_error * yaw_error);
    g_ctrl_diag.in_deadzone = (error_magnitude < cfg->converge_threshold);

    // Check for output saturation (assuming max output is CURRENT_LIMIT)
    const float OUTPUT_LIMIT = 30000.0f;  // Should match CURRENT_LIMIT in gimbal_controller
    if (fabsf(pitch_pid_output) > OUTPUT_LIMIT * 0.95f ||
        fabsf(yaw_pid_output) > OUTPUT_LIMIT * 0.95f) {
        g_ctrl_diag.output_saturated = true;
        g_ctrl_diag.saturation_count++;
        LOG_WARN(LOG_TAG_VIS, "Control output saturated: P=%.0f Y=%.0f",
                 pitch_pid_output, yaw_pid_output);
    } else {
        g_ctrl_diag.output_saturated = false;
    }

    // Log control diagnostics (rate limited)
    LOG_CSV(LOG_TAG_VIS, "CTRL,%.3f,%.3f,%.0f,%.0f,%d,%d",
            pitch_error, yaw_error,
            pitch_pid_output, yaw_pid_output,
            g_ctrl_diag.in_deadzone, g_ctrl_diag.output_saturated);
}

/**
 * @brief Get diagnostics
 */
VisionDiagnostics* VisionComm_GetDiagnostics(void)
{
    // Update packet loss rate
    if (g_diag.total_sent > 0) {
        uint32_t expected_recv = g_diag.total_sent;  // Simplified assumption
        uint32_t actual_recv = g_diag.total_received;
        if (expected_recv > actual_recv) {
            g_diag.packet_loss_rate = (float)(expected_recv - actual_recv) / expected_recv;
        } else {
            g_diag.packet_loss_rate = 0.0f;
        }
    }

    return &g_diag;
}

/**
 * @brief Get data quality
 */
VisionDataQuality* VisionComm_GetDataQuality(void)
{
    return &g_data_quality;
}

/**
 * @brief Get control diagnostics
 */
ControlDiagnostics* VisionComm_GetControlDiagnostics(void)
{
    return &g_ctrl_diag;
}

/**
 * @brief Reset diagnostics
 */
void VisionComm_ResetDiagnostics(void)
{
    memset(&g_diag, 0, sizeof(VisionDiagnostics));
    memset(&g_data_quality, 0, sizeof(VisionDataQuality));
    memset(&g_ctrl_diag, 0, sizeof(ControlDiagnostics));

    // Reset filter state
    filter_index = 0;
    filter_count = 0;
    ema_initialized = false;

    LOG_INFO(LOG_TAG_VIS, "Diagnostics reset");
}

/**
 * @brief Print diagnostic report
 */
void VisionComm_PrintDiagnostics(void)
{
    char msg[256];

    snprintf(msg, sizeof(msg),
             "\n=== Vision Communication Diagnostics ===\n"
             "Packets: RX=%lu TX=%lu\n"
             "Errors: CRC=%lu Timeout=%lu Range=%lu\n"
             "Quality: Loss=%.1f%% Noise=%.4f Stale=%d\n"
             "Control: InDZ=%d Sat=%d (count=%lu)\n"
             "Angles: P=%.3f/%.3f Y=%.3f/%.3f\n",
             (unsigned long)g_diag.total_received, (unsigned long)g_diag.total_sent,
             (unsigned long)g_diag.crc_errors, (unsigned long)g_diag.timeout_count,
             (unsigned long)g_diag.out_of_range_count,
             g_diag.packet_loss_rate * 100.0f, g_diag.data_noise_level, g_diag.is_data_stale,
             g_ctrl_diag.in_deadzone, g_ctrl_diag.output_saturated,
             (unsigned long)g_ctrl_diag.saturation_count,
             g_data_quality.pitch_raw, g_data_quality.pitch_filtered,
             g_data_quality.yaw_raw, g_data_quality.yaw_filtered);

    (void)BspUsb_Write((const uint8_t *)msg, (uint16_t)strlen(msg));

    LOG_INFO(LOG_TAG_VIS, "Diagnostics printed to USB CDC");
}
