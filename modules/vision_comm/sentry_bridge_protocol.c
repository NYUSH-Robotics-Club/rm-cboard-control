#include "sentry_bridge_protocol.h"

#include <math.h>
#include <string.h>

static uint16_t read_u16(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
}

static void write_u16(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
}

static float read_f32(const uint8_t *data)
{
    float value;
    memcpy(&value, data, sizeof(value));
    return value;
}

static void write_f32(uint8_t *data, float value)
{
    memcpy(data, &value, sizeof(value));
}

uint16_t SentryBridge_Crc16X25(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xFFFFU;
    if (!data) return 0U;
    for (size_t i = 0U; i < length; ++i) {
        crc ^= data[i];
        for (unsigned bit = 0U; bit < 8U; ++bit) {
            crc = (crc & 1U) ? (uint16_t)((crc >> 1U) ^ 0x8408U)
                             : (uint16_t)(crc >> 1U);
        }
    }
    return crc;
}

bool SentryBridge_ParseSx(const uint8_t *frame, size_t length,
                          SentryBridgeCommand *command, uint32_t now_ms)
{
    if (!frame || !command || length != SENTRY_BRIDGE_SX_SIZE ||
        frame[0] != 'S' || frame[1] != 'X') {
        return false;
    }
    if (SentryBridge_Crc16X25(frame, length - 2U) != read_u16(frame + length - 2U)) {
        return false;
    }

    SentryBridgeCommand parsed = {
        .vx = read_f32(frame + 2U),
        .vy = read_f32(frame + 6U),
        .wz = read_f32(frame + 10U),
        .gimbal_yaw_delta = read_f32(frame + 14U),
        .gimbal_pitch_delta = read_f32(frame + 18U),
        .control_flags = frame[22],
        .scan_yaw_rate_deg_s = read_f32(frame + 23U),
        .search_pitch_deg = read_f32(frame + 27U),
        .received_ms = now_ms,
        .valid = true,
    };
    if (!isfinite(parsed.vx) || !isfinite(parsed.vy) || !isfinite(parsed.wz) ||
        !isfinite(parsed.gimbal_yaw_delta) || !isfinite(parsed.gimbal_pitch_delta) ||
        !isfinite(parsed.scan_yaw_rate_deg_s) ||
        (!isfinite(parsed.search_pitch_deg) && !isnan(parsed.search_pitch_deg))) {
        return false;
    }
    *command = parsed;
    return true;
}

bool SentryBridge_ParseSf(const uint8_t *frame, size_t length,
                          SentryBridgeFireCommand *command, uint32_t now_ms)
{
    if (!frame || !command || length != SENTRY_BRIDGE_SF_SIZE ||
        frame[0] != 'S' || frame[1] != 'F') {
        return false;
    }
    if (SentryBridge_Crc16X25(frame, length - 2U) != read_u16(frame + length - 2U)) {
        return false;
    }
    uint8_t flags = frame[2];
    if ((flags & ~0x03U) != 0U || frame[3] != 0U) {
        return false;
    }
    *command = (SentryBridgeFireCommand){
        .friction_enabled = (flags & 0x01U) != 0U,
        .feed_enabled = (flags & 0x02U) != 0U,
        .received_ms = now_ms,
        .valid = true,
    };
    return true;
}

size_t SentryBridge_BuildSt(const SentryBridgeTelemetry *telemetry,
                            uint8_t *frame, size_t capacity)
{
    if (!telemetry || !frame || capacity < SENTRY_BRIDGE_ST_SIZE) return 0U;
    frame[0] = 'S';
    frame[1] = 'T';
    write_f32(frame + 2U, telemetry->cmd_vx);
    write_f32(frame + 6U, telemetry->cmd_vy);
    write_f32(frame + 10U, telemetry->cmd_wz);
    write_f32(frame + 14U, telemetry->real_vx);
    write_f32(frame + 18U, telemetry->real_vy);
    write_f32(frame + 22U, telemetry->real_wz);
    frame[26] = telemetry->robot_status;
    frame[27] = telemetry->game_status;
    write_u16(frame + 28U, telemetry->stage_remain_time);
    frame[30] = telemetry->robot_id;
    write_u16(frame + 31U, telemetry->current_hp);
    write_u16(frame + 33U, telemetry->shooter_heat);
    frame[35] = telemetry->team_color;
    frame[36] = telemetry->is_attacked;
    write_u16(frame + 37U, SentryBridge_Crc16X25(frame, 37U));
    return SENTRY_BRIDGE_ST_SIZE;
}

size_t SentryBridge_BuildSy(float minor_yaw_rad, bool valid,
                            uint8_t *frame, size_t capacity)
{
    if (!frame || capacity < SENTRY_BRIDGE_SY_SIZE || !isfinite(minor_yaw_rad)) return 0U;
    frame[0] = 'S';
    frame[1] = 'Y';
    write_f32(frame + 2U, minor_yaw_rad);
    frame[6] = valid ? 1U : 0U;
    frame[7] = 0U;
    write_u16(frame + 8U, SentryBridge_Crc16X25(frame, 8U));
    return SENTRY_BRIDGE_SY_SIZE;
}

bool SentryBridge_ParseSp(const uint8_t *frame, size_t length,
                          SentrySpVisionCommand *command)
{
    if (!frame || !command || length != SENTRY_BRIDGE_SP_RX_SIZE ||
        frame[0] != 'S' || frame[1] != 'P') {
        return false;
    }
    if (SentryBridge_Crc16X25(frame, length - 2U) != read_u16(frame + length - 2U)) {
        return false;
    }
    uint8_t mode = frame[2];
    if (mode > 2U) {
        return false;
    }
    SentrySpVisionCommand parsed = {
        .mode = mode,
        .yaw_rad = read_f32(frame + 3U),
        .yaw_vel_rad_s = read_f32(frame + 7U),
        .yaw_acc_rad_s2 = read_f32(frame + 11U),
        .pitch_rad = read_f32(frame + 15U),
        .pitch_vel_rad_s = read_f32(frame + 19U),
        .pitch_acc_rad_s2 = read_f32(frame + 23U),
    };
    if (!isfinite(parsed.yaw_rad) || !isfinite(parsed.yaw_vel_rad_s) ||
        !isfinite(parsed.yaw_acc_rad_s2) || !isfinite(parsed.pitch_rad) ||
        !isfinite(parsed.pitch_vel_rad_s) || !isfinite(parsed.pitch_acc_rad_s2) ||
        fabsf(parsed.yaw_rad) > 3.15f || fabsf(parsed.pitch_rad) > 3.15f) {
        return false;
    }
    *command = parsed;
    return true;
}

size_t SentryBridge_BuildSp(const SentrySpGimbalTelemetry *telemetry,
                            uint8_t *frame, size_t capacity)
{
    if (!telemetry || !frame || capacity < SENTRY_BRIDGE_SP_TX_SIZE) return 0U;
    frame[0] = 'S';
    frame[1] = 'P';
    frame[2] = telemetry->mode;
    for (unsigned i = 0U; i < 4U; ++i) {
        write_f32(frame + 3U + i * 4U, telemetry->q[i]);
    }
    write_f32(frame + 19U, telemetry->yaw_rad);
    write_f32(frame + 23U, telemetry->yaw_vel_rad_s);
    write_f32(frame + 27U, telemetry->pitch_rad);
    write_f32(frame + 31U, telemetry->pitch_vel_rad_s);
    write_f32(frame + 35U, telemetry->bullet_speed_mps);
    write_u16(frame + 39U, telemetry->bullet_count);
    write_u16(frame + 41U, SentryBridge_Crc16X25(frame, 41U));
    return SENTRY_BRIDGE_SP_TX_SIZE;
}

void SentryBridge_YprToQuaternion(float yaw_rad, float pitch_rad, float roll_rad,
                                  float q_out[4])
{
    if (!q_out) return;
    /* Intrinsic yaw(Z) * roll(Y) * pitch(X), exact inverse of QuaternionEKF.c and
     * nyush-rm-vision/io/gimbal/gimbal.cpp quaternion_to_protocol_ypr(). */
    float cz = cosf(yaw_rad * 0.5f);
    float sz = sinf(yaw_rad * 0.5f);
    float cy = cosf(roll_rad * 0.5f);
    float sy = sinf(roll_rad * 0.5f);
    float cx = cosf(pitch_rad * 0.5f);
    float sx = sinf(pitch_rad * 0.5f);
    q_out[0] = cz * cy * cx + sz * sy * sx;
    q_out[1] = cz * cy * sx - sz * sy * cx;
    q_out[2] = cz * sy * cx + sz * cy * sx;
    q_out[3] = sz * cy * cx - cz * sy * sx;
}
