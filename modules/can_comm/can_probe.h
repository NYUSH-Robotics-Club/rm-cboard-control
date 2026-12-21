/* SWD 只读布局 v1。通道下标 0/1 对应 CAN1/CAN2，时间为 HAL 毫秒。 */
#ifndef CAN_PROBE_H
#define CAN_PROBE_H

#include <stdint.h>
#include <stddef.h>

#define CAN_PROBE_MAGIC 0x43414E50U
#define CAN_PROBE_VERSION 1U
#define CAN_PROBE_OTHER_COUNT 8U

typedef struct {
    uint32_t last_tick_ms;
    uint32_t rx_count;
    uint16_t angle_raw;
    int16_t speed_rpm;
    int16_t current_raw;
    uint8_t temp_c;
    uint8_t valid;
} CanProbeDjiSlot;

typedef struct {
    uint32_t last_tick_ms;
    uint32_t rx_count;
    uint16_t std_id; /* UINT16_MAX 表示 BSP 未提供扩展帧 ID。 */
    uint8_t channel;
    uint8_t dlc;
    uint8_t data[8];
} CanProbeOtherSlot;

typedef struct {
    uint32_t seq; /* 控制任务发布时为奇数，主机仅接受前后一致的偶数。 */
    union {
        struct {
            uint32_t magic;
            uint16_t version;
            uint16_t size_bytes;
            uint32_t total_rx_frames[2];
            CanProbeDjiSlot dji[2][11]; /* 下标为标准 ID - 0x201，仅作格式提示。 */
            CanProbeOtherSlot other[CAN_PROBE_OTHER_COUNT];
        };
        uint32_t payload[132]; /* SWD 发布按字复制，不含 seq。 */
    };
} CanProbeSnapshot;

_Static_assert(sizeof(CanProbeDjiSlot) == 16, "CAN probe DJI ABI");
_Static_assert(sizeof(CanProbeOtherSlot) == 20, "CAN probe other ABI");
_Static_assert(offsetof(CanProbeSnapshot, dji) == 20, "CAN probe header ABI");
_Static_assert(offsetof(CanProbeSnapshot, other) == 372, "CAN probe other offset");
_Static_assert(sizeof(CanProbeSnapshot) == 532, "CAN probe v1 ABI");

extern volatile CanProbeSnapshot g_can_probe;
void CanProbe_Reset(void); /* 仅在接收中断启动前或主机测试中调用。 */

void CanProbe_Publish(uint32_t now_ms);

#endif
