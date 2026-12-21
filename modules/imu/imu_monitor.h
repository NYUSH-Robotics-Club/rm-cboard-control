/* SWD 只读，seq 为偶数且读取前后一致时有效。 */
#ifndef IMU_MONITOR_H
#define IMU_MONITOR_H

#include <stdint.h>

typedef struct {
    uint32_t seq;
    uint32_t magic;
    uint16_t version;
    uint16_t size_bytes;
    uint32_t tick_ms;
    float yaw_deg;
    float pitch_deg;
    float roll_deg;
    float gyro_z_deg_s; /* BMI088 原始角速度换算为度/秒。 */
    uint8_t calibrated;
    uint8_t valid;
    uint16_t reserved;
} ImuMonitorSnapshot;

_Static_assert(sizeof(ImuMonitorSnapshot) == 36, "IMUM v1 ABI");
extern volatile ImuMonitorSnapshot g_imu_monitor;

#endif
