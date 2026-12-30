#ifndef SENTRY_BRIDGE_PROTOCOL_H
#define SENTRY_BRIDGE_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define SENTRY_BRIDGE_SX_SIZE 33U
#define SENTRY_BRIDGE_ST_SIZE 39U
#define SENTRY_BRIDGE_SY_SIZE 10U
#define SENTRY_BRIDGE_SF_SIZE 6U
#define SENTRY_BRIDGE_SP_RX_SIZE 29U
#define SENTRY_BRIDGE_SP_TX_SIZE 43U
#define SENTRY_BRIDGE_CMD_TIMEOUT_MS 250U

typedef struct {
    uint8_t mode; /* 0: no control, 1: aim only, 2: aim + fire request */
    float yaw_rad;
    float yaw_vel_rad_s;
    float yaw_acc_rad_s2;
    float pitch_rad;
    float pitch_vel_rad_s;
    float pitch_acc_rad_s2;
} SentrySpVisionCommand;

typedef struct {
    uint8_t mode; /* 0: idle, 1: auto_aim, 2: small_buff, 3: big_buff */
    float q[4];   /* [w, x, y, z] matching nyush-rm-vision protocol_ypr convention */
    float yaw_rad;
    float yaw_vel_rad_s;
    float pitch_rad;
    float pitch_vel_rad_s;
    float bullet_speed_mps;
    uint16_t bullet_count;
} SentrySpGimbalTelemetry;

typedef struct {
    float vx;
    float vy;
    float wz;
    float gimbal_yaw_delta;
    float gimbal_pitch_delta;
    uint8_t control_flags;
    float scan_yaw_rate_deg_s;
    float search_pitch_deg;
    uint32_t received_ms;
    bool valid;
} SentryBridgeCommand;

typedef struct {
    float cmd_vx;
    float cmd_vy;
    float cmd_wz;
    float real_vx;
    float real_vy;
    float real_wz;
    uint8_t robot_status;
    uint8_t game_status;
    uint16_t stage_remain_time;
    uint8_t robot_id;
    uint16_t current_hp;
    uint16_t shooter_heat;
    uint8_t team_color;
    uint8_t is_attacked;
} SentryBridgeTelemetry;

typedef struct {
    bool friction_enabled;
    bool feed_enabled;
    uint32_t received_ms;
    bool valid;
} SentryBridgeFireCommand;

uint16_t SentryBridge_Crc16X25(const uint8_t *data, size_t length);
bool SentryBridge_ParseSx(const uint8_t *frame, size_t length,
                           SentryBridgeCommand *command, uint32_t now_ms);
bool SentryBridge_ParseSf(const uint8_t *frame, size_t length,
                           SentryBridgeFireCommand *command, uint32_t now_ms);
size_t SentryBridge_BuildSt(const SentryBridgeTelemetry *telemetry,
                            uint8_t *frame, size_t capacity);
size_t SentryBridge_BuildSy(float minor_yaw_rad, bool valid,
                            uint8_t *frame, size_t capacity);
bool SentryBridge_ParseSp(const uint8_t *frame, size_t length,
                          SentrySpVisionCommand *command);
size_t SentryBridge_BuildSp(const SentrySpGimbalTelemetry *telemetry,
                            uint8_t *frame, size_t capacity);
void SentryBridge_YprToQuaternion(float yaw_rad, float pitch_rad, float roll_rad,
                                  float q_out[4]);

#endif
