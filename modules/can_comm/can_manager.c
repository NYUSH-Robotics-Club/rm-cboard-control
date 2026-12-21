/*
 * 配置一路 CAN、接收电机反馈并发布消息。
 * 本文件只解析已知 DJI 帧，未知厂商协议不在这里猜测。
 */
#include "can_manager.h"
#include "can_probe.h"
#include "motor_registry.h"
#include "robot_config.h"
#include "message_center.h"
#include "can_comm.h"
#include <string.h>
#include <stdatomic.h>
#include "bsp_can.h"
#include "bsp_critical.h"
#include "bsp_time.h"
#include "dji_motor_protocol.h"

volatile CanProbeSnapshot g_can_probe;
static CanProbeSnapshot s_can_probe_live;
static bool s_probe_published;
static uint32_t s_probe_last_ms;

void CanProbe_Reset(void)
{
    s_can_probe_live = (CanProbeSnapshot){
        .magic = CAN_PROBE_MAGIC,
        .version = CAN_PROBE_VERSION,
        .size_bytes = sizeof(CanProbeSnapshot)
    };
    g_can_probe = s_can_probe_live;
    s_probe_published = false;
    s_probe_last_ms = 0;
}

void CanProbe_Publish(uint32_t now_ms)
{
    static CanProbeSnapshot staging;
    if (s_probe_published && now_ms - s_probe_last_ms < 20U) return;
    s_probe_published = true;
    s_probe_last_ms = now_ms;

    /* 仅复制 ISR 数据时屏蔽中断。SWD 读者在两次发布之间有完整的读取窗口。 */
    BspCriticalState state = BspCritical_Enter();
    staging = s_can_probe_live;
    BspCritical_Exit(state);

    ++g_can_probe.seq;
    atomic_thread_fence(memory_order_seq_cst);
    for (size_t i = 0; i < sizeof(staging.payload) / sizeof(staging.payload[0]); ++i)
        g_can_probe.payload[i] = staging.payload[i];
    atomic_thread_fence(memory_order_seq_cst);
    ++g_can_probe.seq;
}

/* 两路 RX 中断同优先级，按帧更新。SWD 读数仅供观察，不参与电机识别或控制。 */
static void probe_rx(CAN_Channel_t ch, const BspCanFrame *rx, uint32_t tick)
{
    ++s_can_probe_live.total_rx_frames[ch];
    uint16_t id = rx->is_standard_frame ? (uint16_t)rx->standard_id : UINT16_MAX;
    const uint8_t *data = rx->data;
    if (rx->is_data_frame && rx->length == 8U && id >= 0x201U && id <= 0x20BU) {
        CanProbeDjiSlot *slot = &s_can_probe_live.dji[ch][id - 0x201U];
        slot->last_tick_ms = tick;
        slot->angle_raw = (uint16_t)((data[0] << 8) | data[1]);
        slot->speed_rpm = (int16_t)((data[2] << 8) | data[3]);
        slot->current_raw = (int16_t)((data[4] << 8) | data[5]);
        slot->temp_c = data[6];
        ++slot->rx_count;
        slot->valid = 1U;
        return;
    }

    /* 其余 ID 按首次出现顺序保留，满后新 ID 只计入总数。 */
    for (unsigned i = 0; i < CAN_PROBE_OTHER_COUNT; ++i) {
        CanProbeOtherSlot *slot = &s_can_probe_live.other[i];
        if (slot->rx_count && (slot->channel != ch || slot->std_id != id)) continue;
        slot->channel = (uint8_t)ch;
        slot->std_id = id;
        slot->last_tick_ms = tick;
        slot->dlc = rx->length;
        for (unsigned j = 0; j < sizeof(slot->data); ++j)
            slot->data[j] = j < rx->length ? data[j] : 0U;
        ++slot->rx_count;
        break;
    }
}

static bool to_bsp_channel(CAN_Channel_t channel, BspCanChannel *bsp_channel)
{
    if (!bsp_channel) {
        return false;
    }
    if (channel == CAN_CHANNEL_1) {
        *bsp_channel = BSP_CAN_CHANNEL_1;
        return true;
    }
    if (channel == CAN_CHANNEL_2) {
        *bsp_channel = BSP_CAN_CHANNEL_2;
        return true;
    }
    return false;
}

HAL_StatusTypeDef CAN_Manager_Init(CAN_Manager_t *manager,
                                  CAN_Channel_t channel,
                                  CAN_HandleTypeDef *hcan,
                                  const RobotConfig_t *robot_config,
                                  MotorRegistry_t *registry_storage)
{
    if (manager == NULL || hcan == NULL || robot_config == NULL || registry_storage == NULL) {
        return HAL_ERROR;
    }

    // Clear manager structure
    memset(manager, 0, sizeof(CAN_Manager_t));
    manager->hcan = hcan;
    manager->channel = channel;

    BspCanChannel bsp_channel;
    if (!to_bsp_channel(channel, &bsp_channel) ||
        !BspCan_MatchesNativeHandle(bsp_channel, hcan)) {
        return HAL_ERROR;
    }

    if (g_can_probe.magic != CAN_PROBE_MAGIC) CanProbe_Reset();

    // Initialize motor registry
    manager->registry = registry_storage;
    MotorRegistry_Init(manager->registry, robot_config, channel);

    // Initialize TX frame buffers
    manager->tx_frames[0].std_id = 0x200;
    manager->tx_frames[1].std_id = 0x1FF;
    manager->tx_frames[2].std_id = 0x2FF;
    manager->tx_frames[3].std_id = 0x1FE;
    manager->tx_frames[4].std_id = 0x2FE;

    for (unsigned i = 0U; i < robot_config->total_motor_count; ++i) {
        const MotorConfig_t *motor = &robot_config->motor_configs[i];
        if (motor->role == MOTOR_ROLE_GIMBAL_YAW && motor->vendor == MOTOR_VENDOR_DJI &&
            motor->type == MOTOR_TYPE_GM6020 && motor->can_channel == channel)
            BspCan_TraceConfigure(bsp_channel, motor->can_tx_id, motor->can_rx_id, motor->tx_slot);
    }
    manager->initialized = 1;
    return HAL_OK;
}

HAL_StatusTypeDef CAN_Manager_Start(CAN_Manager_t *manager)
{
    if (manager == NULL || !manager->initialized) return HAL_ERROR;
    BspCanChannel channel;
    return to_bsp_channel(manager->channel, &channel) && BspCan_Start(channel)
               ? HAL_OK
               : HAL_ERROR;
}

bool CAN_Manager_IsInitialized(const CAN_Manager_t *manager)
{
    if (manager == NULL) return false;
    return manager->initialized;
}

CAN_HandleTypeDef* CAN_Manager_GetHandle(const CAN_Manager_t *manager)
{
    if (manager == NULL || !manager->initialized) return NULL;
    return manager->hcan;
}

void CAN_Manager_ProcessCallback(CAN_Manager_t *manager, CAN_HandleTypeDef *hcan)
{
    if (manager == NULL || !manager->initialized || hcan != manager->hcan) return;
    BspCanChannel channel;
    BspCanFrame rx;
    if (!to_bsp_channel(manager->channel, &channel) || !BspCan_Read(channel, &rx)) return;
    uint32_t current_tick = BspTime_NowMs();
    probe_rx(manager->channel, &rx, current_tick);
    manager->rx_frames++;
    manager->last_rx_id = rx.standard_id;
    manager->last_rx_time = current_tick;

    /* 已注册 DJI 只发布解码后的最新反馈，避免每帧重复占用两条消息。
     * 非 DJI、未知 ID 及非标准帧仍走原始帧路径，保留其他适配器的协议入口。
     */
    const MotorConfig_t *motor = NULL;
    if (rx.is_standard_frame && rx.is_data_frame && rx.length == 8U) {
        motor = MotorRegistry_FindByRxId(manager->registry, rx.standard_id);
    }
    if (!motor || motor->vendor != MOTOR_VENDOR_DJI) {
        CanRxFrame f = {
            .channel = manager->channel,
            .std_id = (uint16_t)rx.standard_id,
            .dlc = rx.length,
            .is_standard_frame = rx.is_standard_frame,
            .is_data_frame = rx.is_data_frame,
            .tick_ms = current_tick
        };
        memcpy(f.data, rx.data, rx.length);
        (void)MsgCenter_Publish(TOPIC_CAN_RX, &f, sizeof(f));
        return;
    }

    // Parse feedback based on motor type
    if (motor->type == MOTOR_TYPE_M3508 || motor->type == MOTOR_TYPE_M2006) {
        // M3508/M2006 feedback format:
        // Bytes [0-1]: Encoder angle (0-8191)
        // Bytes [2-3]: Speed (RPM, signed)
        // Bytes [4-5]: Current (signed)
        // Byte  [6]:   Temperature (degrees C)
        uint16_t angle   = (uint16_t)((rx.data[0] << 8) | rx.data[1]);
        int16_t  speed   = (int16_t)((rx.data[2] << 8) | rx.data[3]);
        int16_t  current = (int16_t)((rx.data[4] << 8) | rx.data[5]);
        uint8_t  temp    = rx.data[6];

        // Publish to message center
        MotorFeedbackEvent ev = {
            .id = motor->motor_id,
            .angle = angle,
            .speed = speed,
            .current = current,
            .temp = temp,
            .tick_ms = current_tick
        };
        (void)MsgCenter_PublishLatest(TOPIC_MOTOR_FEEDBACK, motor->motor_id,
                                     MC_LATEST_STATE, &ev, sizeof(ev));
    }
    else if (motor->type == MOTOR_TYPE_GM6020) {
        // GM6020 feedback format:
        // Bytes [0-1]: Encoder angle (0-8191)
        // Bytes [2-3]: Speed (RPM, signed)
        // Bytes [4-5]: Current (signed)
        // Byte  [6]:   Temperature (degrees C)
        uint16_t angle_raw = (uint16_t)((rx.data[0] << 8) | rx.data[1]);
        int16_t  speed_rpm = (int16_t)((rx.data[2] << 8) | rx.data[3]);
        int16_t  current   = (int16_t)((rx.data[4] << 8) | rx.data[5]);

        /* Record every decoded receive before latest-state coalescing. */
        BspCan_TraceFeedback(channel, (uint16_t)rx.standard_id, current_tick,
                             current, (uint32_t)(int32_t)speed_rpm);

        // Publish to message center
        GM6020FeedbackEvent gev = {
            .id = motor->motor_id,
            .angle = angle_raw,
            .speed = speed_rpm,
            .tick_ms = current_tick,
            .current = current
        };
        (void)MsgCenter_PublishLatest(TOPIC_GM6020_FEEDBACK, motor->motor_id,
                                     MC_LATEST_STATE, &gev, sizeof(gev));
    }
    // ========== END: Dynamic feedback processing ==========
}

extern CAN_Manager_t can1_manager;
extern CAN_Manager_t can2_manager;

void CAN_Manager_GlobalCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan == CAN_Manager_GetHandle(&can1_manager)) {
        CAN_Manager_ProcessCallback(&can1_manager, hcan);
    } else if (hcan == CAN_Manager_GetHandle(&can2_manager)) {
        CAN_Manager_ProcessCallback(&can2_manager, hcan);
    }
}

HAL_StatusTypeDef CAN_Manager_SendMotorCurrents4(CAN_HandleTypeDef *hcan, uint16_t std_id,
                                                int16_t i1, int16_t i2, int16_t i3, int16_t i4)
{
    if (hcan == NULL) return HAL_ERROR;
    static uint32_t last_tx_tick = 0;   
    uint32_t now = BspTime_NowMs();
    if (now - last_tx_tick < 4) {
        return HAL_OK;
    }
    uint8_t d[8];
    d[0] = (uint8_t)(i1 >> 8); d[1] = (uint8_t)i1;
    d[2] = (uint8_t)(i2 >> 8); d[3] = (uint8_t)i2;
    d[4] = (uint8_t)(i3 >> 8); d[5] = (uint8_t)i3;
    d[6] = (uint8_t)(i4 >> 8); d[7] = (uint8_t)i4;
    CAN_Manager_t *m = CAN_Manager_FromHandle(hcan);
    BspCanChannel channel;
    HAL_StatusTypeDef st = m && to_bsp_channel(m->channel, &channel) &&
                           BspCan_Write(channel, std_id, d, sizeof(d))
                               ? HAL_OK
                               : HAL_ERROR;
    if (m) {
        if (st == HAL_OK) m->tx_ok++; else m->tx_err++;
        m->last_tx_time = BspTime_NowMs();
    }
    return st;
}

HAL_StatusTypeDef CAN_Manager_SendGM6020Current(CAN_HandleTypeDef *hcan, uint8_t motor_id, int16_t current)
{
    CAN_Manager_t *m = CAN_Manager_FromHandle(hcan);
    if (!m || !m->initialized || motor_id < 1U || motor_id > 7U) return HAL_ERROR;
    const MotorConfig_t *motor = MotorRegistry_FindByRxId(m->registry, 0x204U + motor_id);
    if (!motor || motor->type != MOTOR_TYPE_GM6020) return HAL_ERROR;
    /* Legacy hardware-ID callers must obey the same mode and limit as logical IDs. */
    if (CAN_Manager_SendMotorCurrent(m, motor->motor_id, current) != HAL_OK) return HAL_ERROR;
    return CAN_Manager_FlushTx(m);
}

/**
 * @brief Send motor current by motor ID (new configurable API)
 */
HAL_StatusTypeDef CAN_Manager_SendMotorCurrent(CAN_Manager_t *manager,
                                              uint8_t motor_id,
                                              int16_t current)
{
    if (manager == NULL || !manager->initialized || manager->registry == NULL) {
        return HAL_ERROR;
    }

    // Find motor configuration
    const MotorConfig_t *motor = MotorRegistry_FindByMotorId(manager->registry, motor_id);
    if (motor == NULL) {
        return HAL_ERROR;  // Motor not found in this CAN channel
    }

    // Enforce the configured protocol even when callers bypass MotorService.
    int16_t limit = DjiMotor_CommandLimit(motor);
    if (limit == 0) return HAL_ERROR;
    if (current > limit) current = limit;
    if (current < -limit) current = (int16_t)-limit;

    // Find appropriate TX frame
    CANTxFrame_t *tx_frame = NULL;
    for (uint8_t i = 0; i < CAN_TX_FRAME_COUNT; i++) {
        if (manager->tx_frames[i].std_id == motor->can_tx_id) {
            tx_frame = &manager->tx_frames[i];
            break;
        }
    }

    if (tx_frame == NULL) {
        return HAL_ERROR;  // Unsupported TX ID
    }

    // Aggregate current into appropriate slot
    if (motor->tx_slot < 4) {
        BspCanChannel channel;
        if (to_bsp_channel(manager->channel, &channel))
            BspCan_TraceCommand(channel, motor->can_tx_id, motor->tx_slot, current);
        tx_frame->currents[motor->tx_slot] = current;
        tx_frame->generated_ms[motor->tx_slot] = BspTime_NowMs();
        tx_frame->ttl_ms[motor->tx_slot] = motor->tx_command_ttl_ms ? motor->tx_command_ttl_ms : 20U;
        tx_frame->abort_ms[motor->tx_slot] = motor->tx_abort_timeout_ms ? motor->tx_abort_timeout_ms : 20U;
        tx_frame->valid_mask |= (uint8_t)(1U << motor->tx_slot);
        tx_frame->pending = 1;  // Mark frame as pending
    } else {
        return HAL_ERROR;  // Invalid slot
    }

    return HAL_OK;
}

/**
 * @brief Flush all pending TX frames
 */
HAL_StatusTypeDef CAN_Manager_FlushTx(CAN_Manager_t *manager)
{
    if (manager == NULL || !manager->initialized) {
        return HAL_ERROR;
    }

    HAL_StatusTypeDef result = HAL_OK;

    /* Recovery must not retain a pre-fault nonzero command in the software queue. */
    if (!BspCan_OutputsArmed()) {
        for (uint8_t i = 0U; i < CAN_TX_FRAME_COUNT; ++i) {
            if(manager->tx_frames[i].valid_mask)manager->tx_frames[i].pending=1;
            manager->tx_frames[i].valid_mask=0;
            memset(manager->tx_frames[i].currents, 0, sizeof(manager->tx_frames[i].currents));
        }
    }

    // Send all pending frames
    for (uint8_t i = 0; i < CAN_TX_FRAME_COUNT; i++) {
        CANTxFrame_t *tx_frame = &manager->tx_frames[i];

        uint32_t now=BspTime_NowMs(), deadline=now+20U, generated=now, abort_ms=20U;
        bool have_deadline=false;
        BspCanChannel frame_channel;
        if(!to_bsp_channel(manager->channel,&frame_channel))return HAL_ERROR;
        for(unsigned slot=0;slot<4;slot++) {
            if(!(tx_frame->valid_mask & (1U<<slot)))continue;
            uint32_t age=now-tx_frame->generated_ms[slot];
            if(age>=tx_frame->ttl_ms[slot]) {
                BspCan_ReportExpiredSlot(frame_channel,tx_frame->std_id,slot,tx_frame->generated_ms[slot]);
                tx_frame->valid_mask &= (uint8_t)~(1U<<slot);
                tx_frame->currents[slot]=0;tx_frame->pending=1;
            } else if(tx_frame->currents[slot]!=0) {
                uint32_t end=tx_frame->generated_ms[slot]+tx_frame->ttl_ms[slot];
                if(!have_deadline || (int32_t)(end-deadline)<0)deadline=end;
                if(!have_deadline || age>now-generated)generated=tx_frame->generated_ms[slot];
                if(!have_deadline || tx_frame->abort_ms[slot]<abort_ms)abort_ms=tx_frame->abort_ms[slot];
                have_deadline=true;
            }
        }
        if (tx_frame->pending) {
            uint8_t data[8] = {0};

            // Pack currents into data buffer (big-endian)
            for (uint8_t slot = 0; slot < 4; slot++) {
                data[slot * 2 + 0] = (uint8_t)((tx_frame->currents[slot] >> 8) & 0xFF);
                data[slot * 2 + 1] = (uint8_t)(tx_frame->currents[slot] & 0xFF);
            }

            BspCanChannel channel;
            BspCanTxResult status = to_bsp_channel(manager->channel, &channel)
                ? BspCan_TryWriteDeadline(channel, tx_frame->std_id, data, sizeof(data), generated, deadline, abort_ms)
                : BSP_CAN_TX_ERROR;
            if (status == BSP_CAN_TX_ACCEPTED) {
                manager->tx_ok++; /* Mailbox accepted, not necessarily transmitted. */
                manager->last_tx_time = BspTime_NowMs();
                tx_frame->pending = 0;
            } else if (status == BSP_CAN_TX_BUSY) {
                manager->tx_busy++;
                if (result == HAL_OK) result = HAL_BUSY;
            } else {
                manager->tx_err++;
                result = HAL_ERROR;
            }
            /* BUSY/error retains one latest value per slot. New commands replace
             * it before the next flush; never append historical setpoints. */
        }
    }

    /* A write can discover bus-off and disarm both buses midway through this
     * flush. Purge retained nonzero values immediately, not only on entry. */
    if (!BspCan_OutputsArmed()) {
        for (uint8_t i = 0U; i < CAN_TX_FRAME_COUNT; ++i) {
            if(manager->tx_frames[i].valid_mask)manager->tx_frames[i].pending=1;
            manager->tx_frames[i].valid_mask=0;
            memset(manager->tx_frames[i].currents, 0, sizeof(manager->tx_frames[i].currents));
        }
    }

    return result;
}

/**
 * @brief Get CAN manager from handle (for reverse lookup)
 */
CAN_Manager_t* CAN_Manager_FromHandle(CAN_HandleTypeDef *hcan)
{
    extern CAN_Manager_t can1_manager;
    extern CAN_Manager_t can2_manager;

    if (hcan == can1_manager.hcan) {
        return &can1_manager;
    } else if (hcan == can2_manager.hcan) {
        return &can2_manager;
    }
    return NULL;
}

uint32_t CAN_Manager_GetTxOk(const CAN_Manager_t *m){ return m?m->tx_ok:0; }
uint32_t CAN_Manager_GetTxErr(const CAN_Manager_t *m){ return m?m->tx_err:0; }
uint32_t CAN_Manager_GetRxFrames(const CAN_Manager_t *m){ return m?m->rx_frames:0; }
uint32_t CAN_Manager_GetLastRxId(const CAN_Manager_t *m){ return m?m->last_rx_id:0; }
uint32_t CAN_Manager_GetLastTxTime(const CAN_Manager_t *m){ return m?m->last_tx_time:0; }
uint32_t CAN_Manager_GetLastRxTime(const CAN_Manager_t *m){ return m?m->last_rx_time:0; }
