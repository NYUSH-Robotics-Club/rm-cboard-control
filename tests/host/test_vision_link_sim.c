/* Exercise the active USB receive path through the vision bridge and command router. */
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "command_router.h"
#include "robot_config.h"
#include "app_runtime.h"
#include "logger.h"
#include "sensor_messages.h"
#include "message_center.h"
#include "seasky_protocol.h"
#include "vision_comm.h"
#include "vision_messages.h"

static VisionTargetMessage last_target;
static unsigned target_count;
static uint32_t now;
uint32_t BspTime_NowMs(void) { return now; }

static unsigned seasky_sent, sp_sent, st_sent;
static const uint8_t *in_flight;
static bool busy;
void Logger_Log(LogTag_t t, LogLevel_t l, const char *f, ...) { (void)t; (void)l; (void)f; }
static float read_f32_le(const uint8_t *p) { float v; memcpy(&v, p, sizeof(v)); return v; }
static uint16_t read_u16_le(const uint8_t *p) { return (uint16_t)p[0] | ((uint16_t)p[1] << 8); }
bool BspUsb_Write(const uint8_t *data, uint16_t length)
{
    assert(data != in_flight);
    if (busy) return false;
    in_flight = data;
    if (length == SENTRY_BRIDGE_ST_SIZE) {
        float cmd, real;
        memcpy(&cmd, data+2, sizeof(cmd));
        memcpy(&real, data+14, sizeof(real));
        assert(data[0] == 'S' && data[1] == 'T' && cmd == .5f && real == .25f);
        ++st_sent;
    } else if (length == SENTRY_BRIDGE_SP_TX_SIZE) {
        assert(data[0] == 'S' && data[1] == 'P' && data[2] == 1U);
        assert(SentryBridge_Crc16X25(data, length - 2U) == read_u16_le(data + length - 2U));
        float w = read_f32_le(data + 3), x = read_f32_le(data + 7),
              y = read_f32_le(data + 11), z = read_f32_le(data + 15);
        float yaw = read_f32_le(data + 19), pitch = read_f32_le(data + 27),
              bullet = read_f32_le(data + 35);
        /* Verify quaternion matches nyush-rm-vision quaternion_to_protocol_ypr(). */
        float q_yaw = atan2f(2.0f * (w * z + x * y), 2.0f * (w * w + x * x) - 1.0f);
        float q_pitch = atan2f(2.0f * (w * x + y * z), 2.0f * (w * w + z * z) - 1.0f);
        assert(fabsf(q_yaw - yaw) < 1e-4f && fabsf(q_pitch - pitch) < 1e-4f);
        assert(fabsf(bullet - 25.0f) < 1e-4f);
        ++sp_sent;
    } else {
        assert(length == 22 && data[0] == 0xA5);
        ++seasky_sent;
    }
    return true;
}

static void imu_tick(void)
{
    SensorData sensor = {0};
    sensor.yaw = 20.0f;
    sensor.pitch = 15.0f;
    sensor.roll = 5.0f;
    sensor.g_gz_cal = 0.5f;
    sensor.g_gx_cal = -0.25f;
    sensor.imu_valid = 1U;
    now += 10;
    MsgCenter_Publish(TOPIC_IMU_UPDATE, &sensor, sizeof(sensor));
    MsgCenter_Dispatch();
}

static void capture_target(const MsgEvent *event, void *user_data)
{
    (void)user_data;
    assert(event->size == sizeof(last_target));
    memcpy(&last_target, event->data, sizeof(last_target));
    ++target_count;
}

static void dispatch_vision(void)
{
    /* The legacy bridge publishes its target during the first dispatch. */
    MsgCenter_Dispatch();
    MsgCenter_Dispatch();
}

int main(void)
{
    MsgEvent queue[16];
    MsgCenter_Init(queue, 16);
    VisionComm_Init();
    assert(AppRuntime_Init() == ROBOT_STATUS_OK);
    assert(MsgCenter_Subscribe(TOPIC_VISION_TARGET, capture_target, NULL) == 0);

    /* Unchecksummed/invalid 29-byte SP packet is always rejected on every robot. */
    uint8_t sp_packet[29] = {'S', 'P', 1};
    VisionComm_RxCallback(sp_packet, sizeof(sp_packet));
    dispatch_vision();
    assert(target_count == 0);

    /* Valid CRC-checked 29-byte SP packet: accepted on SP-enabled sentry, rejected on infantry. */
    const NavBridgeConfig *nav_cfg = RobotConfig_Get()->nav_bridge;
    bool sp_enabled = nav_cfg && nav_cfg->enabled && nav_cfg->enable_sp_vision;
    uint8_t sp_valid[SENTRY_BRIDGE_SP_RX_SIZE] = {'S', 'P', 1U};
    float sp_floats[6] = {-0.30f, -0.50f, 0.0f, 0.15f, 0.20f, 0.0f};
    memcpy(sp_valid + 3U, sp_floats, sizeof(sp_floats));
    uint16_t sp_crc = SentryBridge_Crc16X25(sp_valid, SENTRY_BRIDGE_SP_RX_SIZE - 2U);
    sp_valid[27] = (uint8_t)sp_crc;
    sp_valid[28] = (uint8_t)(sp_crc >> 8);
    VisionComm_RxCallback(sp_valid, sizeof(sp_valid));
    dispatch_vision();
    if (sp_enabled) {
        assert(target_count == 1);
        assert(last_target.valid && (last_target.field_flags & VISION_FIELD_ABSOLUTE_WORLD));
        assert((last_target.field_flags & VISION_FIELD_VELOCITY) != 0U);
        /* Sentry sp_yaw_sign=-1, sp_pitch_sign=+1 -> world IMU (+0.30 rad CCW, +0.15 rad UP). */
        assert(fabsf(last_target.yaw_error_rad - 0.30f) < 1e-6f);
        assert(fabsf(last_target.pitch_error_rad - 0.15f) < 1e-6f);
        assert(fabsf(last_target.target_yaw_rate_rad_s - 0.50f) < 1e-6f);
        assert(fabsf(last_target.target_pitch_rate_rad_s - 0.20f) < 1e-6f);
        /* SP mode=0 disables tracking cleanly. */
        uint8_t sp_stop[SENTRY_BRIDGE_SP_RX_SIZE] = {'S', 'P', 0U};
        uint16_t stop_crc = SentryBridge_Crc16X25(sp_stop, SENTRY_BRIDGE_SP_RX_SIZE - 2U);
        sp_stop[27] = (uint8_t)stop_crc;
        sp_stop[28] = (uint8_t)(stop_crc >> 8);
        VisionComm_RxCallback(sp_stop, sizeof(sp_stop));
        dispatch_vision();
        assert(target_count == 2 && !last_target.valid);
    } else {
        assert(target_count == 0);
    }
    unsigned base_targets = target_count;

    float error_rad[2] = {-0.05f, 0.10f}; /* Seasky order: pitch, then yaw. */
    uint8_t packet[18];
    uint16_t length = 0;
    uint16_t flags = AUTO_AIM | (TARGET_CONVERGING << 2) | (INFANTRY3 << 4);
    get_protocol_send_data(0x0001, flags, error_rad, 2, packet, &length);
    assert(length == sizeof(packet));

    uint8_t damaged[18];
    memcpy(damaged, packet, sizeof(damaged));
    damaged[8] ^= 1;
    VisionComm_RxCallback(damaged, sizeof(damaged));
    dispatch_vision();
    assert(target_count == base_targets);

    VisionComm_RxCallback(packet, sizeof(packet));
    dispatch_vision();
    assert(target_count == base_targets + 1);
    assert(last_target.valid && last_target.sequence == 1);
    assert(last_target.target_state == VISION_TARGET_CONVERGING);
    assert(fabsf(last_target.pitch_error_rad + 0.05f) < 1e-6f);
    assert(fabsf(last_target.yaw_error_rad - 0.10f) < 1e-6f);

    CommandRouter router;
    CommandRouterInput input = {0};
    CommandRouterOutput output;
    CommandRouter_Init(&router);
    input.remote_online = true;
    input.remote.rc.s[0] = input.remote.rc.s[1] = RC_SW_DOWN;
    input.vision = last_target;
    input.vision_updated = true;
    assert(CommandRouter_Route(&router, &input, 100, &output) == ROBOT_STATUS_OK);
    assert(output.gimbal.enabled && output.gimbal.vision_valid);
    assert(output.gimbal.vision_frame == 1);
    assert(fabsf(output.gimbal.vision_yaw_err_rad - 0.10f) < 1e-6f);
    assert(fabsf(output.gimbal.vision_pitch_err_rad + 0.05f) < 1e-6f);

    input.vision_updated = false;
    assert(CommandRouter_Route(&router, &input, 200, &output) == ROBOT_STATUS_OK);
    assert(output.gimbal.vision_valid && output.gimbal.vision_frame == 1);
    assert(CommandRouter_Route(&router, &input, 201, &output) == ROBOT_STATUS_OK);
    assert(!output.gimbal.vision_valid);

    input.vision_updated = true;
    input.vision = last_target;
    input.vision.yaw_error_rad = NAN;
    assert(CommandRouter_Route(&router, &input, 202, &output) == ROBOT_STATUS_OK);
    assert(!output.gimbal.vision_valid);
    input.vision = last_target;
    input.remote_online = false;
    assert(CommandRouter_Route(&router, &input, 203, &output) == ROBOT_STATUS_NOT_READY);
    assert(!output.gimbal.enabled);

    uint8_t stream[33 + 18] = {'S','X'};
    VisionComm_RxCallback(stream, 33);
    for (unsigned i = 0; i < 100; ++i) imu_tick();
    assert((sp_enabled ? sp_sent : seasky_sent) == 100 && st_sent == 0);
    uint16_t crc = SentryBridge_Crc16X25(stream, 31);
    stream[31] = (uint8_t)crc;
    stream[32] = (uint8_t)(crc >> 8);
    memcpy(stream+33, packet, 18);
    SentryBridgeCommand command;
    VisionComm_RxCallback(stream, 1);
    assert(!VisionComm_GetSentryCommand(&command));
    VisionComm_RxCallback(stream+1, sizeof(stream)-1);
    dispatch_vision();
    assert(target_count == base_targets + 2);
    bool nav = RobotConfig_Get()->nav_bridge != NULL;
    assert(VisionComm_GetSentryCommand(&command) == nav);
    VisionComm_SetSentryCommandTelemetry(.5f, 0, 0);
    VisionComm_SetSentryMeasuredVelocity(.25f, 0, 0);
    for (unsigned i = 1; i <= 100; ++i) {
        imu_tick();
        assert(st_sent == (nav ? i/2 : 0) &&
               (sp_enabled ? sp_sent : seasky_sent) == 100 + i - st_sent);
        assert(VisionComm_GetSentryCommand(&command) == (nav && i <= 25));
    }
    VisionComm_Send();
    busy = true;
    VisionComm_Send();
    VisionComm_Send();
    puts(sp_enabled
             ? "vision link simulation: PASS (SP+Seasky+SX/ST routed; quaternion TX, CRC, timeout and RC loss safe)"
             : "vision link simulation: PASS (SP rejected; Seasky routed; CRC, timeout, invalid and RC loss safe)");
    return 0;
}
