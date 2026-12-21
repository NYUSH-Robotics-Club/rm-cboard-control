/* SWD 只读，模块顺序 A/B。seq 为偶数且读取前后一致时有效。 */
#ifndef SENTRY_MONITOR_H
#define SENTRY_MONITOR_H

#include <stdint.h>

typedef struct {
    uint32_t seq;
    uint32_t magic;
    uint16_t version;
    uint16_t size_bytes;
    uint32_t tick_ms;
    uint16_t steer_target_ticks[2];
    float steer_error_deg[2]; /* 限幅前的最短路径误差。 */
    int16_t steer_voltage[2];
    int16_t drive_target_rpm[2];
    uint8_t align_state; /* 0 空闲，1 对齐，2 完成，3 超时锁定。 */
    uint8_t running;
    uint8_t drive_gated;
    uint8_t outputs_armed;
} SentryMonitorSnapshot;

_Static_assert(sizeof(SentryMonitorSnapshot) == 40, "SENM v1 ABI");
extern volatile SentryMonitorSnapshot g_sentry_monitor;

#endif
