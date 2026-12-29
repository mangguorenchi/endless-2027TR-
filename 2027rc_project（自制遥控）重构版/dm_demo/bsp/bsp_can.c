#include "bsp_can.h"
#include "fdcan.h"
#include "robot_crit.h"
#include <stddef.h>
#include <string.h>

typedef struct
{
    bsp_can_bus_t bus;
    uint32_t id;
    uint32_t mask;
    uint8_t is_ext;
    bsp_can_rx_cb_t cb;
    void *ctx;
} bsp_can_listener_t;

static bsp_can_listener_t s_listeners[BSP_CAN_MAX_LISTENERS];
static uint8_t s_listener_cnt = 0u;
bsp_can_stats_t g_bsp_can_stats[BSP_CAN_BUS_COUNT];

static FDCAN_HandleTypeDef *bsp_can_get_handle(bsp_can_bus_t bus)
{
    switch (bus)
    {
    case BSP_CAN_BUS_1: return &hfdcan1;
    case BSP_CAN_BUS_2: return &hfdcan2;
    case BSP_CAN_BUS_3: return &hfdcan3;
    default: return NULL;
    }
}

static uint8_t bsp_can_dlc_to_bytes(uint32_t dlc_code)
{
    switch (dlc_code)
    {
    case FDCAN_DLC_BYTES_0: return 0u;
    case FDCAN_DLC_BYTES_1: return 1u;
    case FDCAN_DLC_BYTES_2: return 2u;
    case FDCAN_DLC_BYTES_3: return 3u;
    case FDCAN_DLC_BYTES_4: return 4u;
    case FDCAN_DLC_BYTES_5: return 5u;
    case FDCAN_DLC_BYTES_6: return 6u;
    case FDCAN_DLC_BYTES_7: return 7u;
    case FDCAN_DLC_BYTES_8: return 8u;
    default: return 8u;
    }
}

static uint32_t bsp_can_bytes_to_dlc(uint8_t len)
{
    static const uint32_t k_dlc[9] = {
        FDCAN_DLC_BYTES_0, FDCAN_DLC_BYTES_1, FDCAN_DLC_BYTES_2,
        FDCAN_DLC_BYTES_3, FDCAN_DLC_BYTES_4, FDCAN_DLC_BYTES_5,
        FDCAN_DLC_BYTES_6, FDCAN_DLC_BYTES_7, FDCAN_DLC_BYTES_8
    };
    return (len <= 8u) ? k_dlc[len] : FDCAN_DLC_BYTES_8;
}

static void bsp_can_start_bus(FDCAN_HandleTypeDef *hfdcan)
{
    if (hfdcan == NULL)
    {
        return;
    }
    (void)HAL_FDCAN_ConfigGlobalFilter(hfdcan,
                                       FDCAN_ACCEPT_IN_RX_FIFO0,
                                       FDCAN_ACCEPT_IN_RX_FIFO0,
                                       FDCAN_FILTER_REMOTE,
                                       FDCAN_FILTER_REMOTE);
    (void)HAL_FDCAN_ActivateNotification(hfdcan, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0u);
    (void)HAL_FDCAN_Start(hfdcan);
}

void bsp_can_reset_registry(void)
{
    uint32_t irq = robot_irq_save();
    memset(s_listeners, 0, sizeof(s_listeners));
    memset(g_bsp_can_stats, 0, sizeof(g_bsp_can_stats));
    s_listener_cnt = 0u;
    robot_irq_restore(irq);
}

uint8_t bsp_can_register(bsp_can_bus_t bus,
                         uint32_t id,
                         uint32_t mask,
                         uint8_t is_ext,
                         bsp_can_rx_cb_t cb,
                         void *ctx)
{
    uint32_t irq;
    if (bus >= BSP_CAN_BUS_COUNT || cb == NULL)
    {
        return 0u;
    }
    irq = robot_irq_save();
    if (s_listener_cnt >= BSP_CAN_MAX_LISTENERS)
    {
        robot_irq_restore(irq);
        return 0u;
    }
    s_listeners[s_listener_cnt].bus = bus;
    s_listeners[s_listener_cnt].id = id;
    s_listeners[s_listener_cnt].mask = mask;
    s_listeners[s_listener_cnt].is_ext = is_ext;
    s_listeners[s_listener_cnt].cb = cb;
    s_listeners[s_listener_cnt].ctx = ctx;
    s_listener_cnt++;
    robot_irq_restore(irq);
    return 1u;
}

void bsp_can_init_all(void)
{
    bsp_can_start_bus(&hfdcan1);
    bsp_can_start_bus(&hfdcan2);
    bsp_can_start_bus(&hfdcan3);
}

uint8_t bsp_can_check_bus_off_and_recover(bsp_can_bus_t bus)
{
    FDCAN_HandleTypeDef *hfdcan = bsp_can_get_handle(bus);
    FDCAN_ProtocolStatusTypeDef status;
    if (hfdcan == NULL)
    {
        return 0u;
    }
    memset(&status, 0, sizeof(status));
    if (HAL_FDCAN_GetProtocolStatus(hfdcan, &status) != HAL_OK)
    {
        return 0u;
    }
    if (status.BusOff != 0u)
    {
        g_bsp_can_stats[bus].bus_off_cnt++;
        (void)HAL_FDCAN_AbortTxRequest(hfdcan, 0xFFFFFFFFu);
        CLEAR_BIT(hfdcan->Instance->CCCR, FDCAN_CCCR_INIT);
        return 1u;
    }
    return 0u;
}

uint8_t bsp_can_send_std(bsp_can_bus_t bus, uint16_t std_id, const uint8_t *data, uint8_t len)
{
    FDCAN_HandleTypeDef *hfdcan = bsp_can_get_handle(bus);
    FDCAN_TxHeaderTypeDef tx;
    uint8_t buf[8];
    uint32_t irq;
    HAL_StatusTypeDef rc;

    if (hfdcan == NULL || data == NULL || len > 8u)
    {
        return 0u;
    }

    memset(&tx, 0, sizeof(tx));
    memset(buf, 0, sizeof(buf));
    if (len > 0u)
    {
        memcpy(buf, data, len);
    }

    tx.Identifier = std_id;
    tx.IdType = FDCAN_STANDARD_ID;
    tx.TxFrameType = FDCAN_DATA_FRAME;
    tx.DataLength = bsp_can_bytes_to_dlc(len);
    tx.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx.BitRateSwitch = FDCAN_BRS_OFF;
    tx.FDFormat = FDCAN_CLASSIC_CAN;
    tx.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    tx.MessageMarker = 0u;

    irq = robot_irq_save();
    if (bsp_can_check_bus_off_and_recover(bus) != 0u)
    {
        robot_irq_restore(irq);
        return 0u;
    }
    if (HAL_FDCAN_GetTxFifoFreeLevel(hfdcan) == 0u)
    {
        g_bsp_can_stats[bus].tx_busy_cnt++;
        robot_irq_restore(irq);
        return 0u;
    }
    rc = HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &tx, buf);
    if (rc == HAL_OK)
    {
        g_bsp_can_stats[bus].tx_ok_cnt++;
    }
    else
    {
        g_bsp_can_stats[bus].tx_busy_cnt++;
    }
    robot_irq_restore(irq);
    return (uint8_t)(rc == HAL_OK);
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    bsp_can_bus_t bus;
    (void)RxFifo0ITs;

    if (hfdcan == &hfdcan1)
    {
        bus = BSP_CAN_BUS_1;
    }
    else if (hfdcan == &hfdcan2)
    {
        bus = BSP_CAN_BUS_2;
    }
    else if (hfdcan == &hfdcan3)
    {
        bus = BSP_CAN_BUS_3;
    }
    else
    {
        return;
    }

    /* 一次回调排空 RX FIFO0 中所有待读帧，防止高负载下积压丢失 */
    while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0u)
    {
        FDCAN_RxHeaderTypeDef rx_header;
        bsp_can_rx_frame_t frame;
        uint8_t i;

        memset(&rx_header, 0, sizeof(rx_header));
        memset(&frame, 0, sizeof(frame));
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx_header, frame.data) != HAL_OK)
        {
            break;
        }
        if (rx_header.RxFrameType != FDCAN_DATA_FRAME)
        {
            continue;
        }

        frame.id = rx_header.Identifier;
        frame.is_ext = (uint8_t)(rx_header.IdType == FDCAN_EXTENDED_ID);
        frame.dlc = bsp_can_dlc_to_bytes(rx_header.DataLength);
        frame.tick_ms = HAL_GetTick();
        g_bsp_can_stats[bus].rx_cnt++;

        for (i = 0u; i < s_listener_cnt; i++)
        {
            const bsp_can_listener_t *l = &s_listeners[i];
            if (l->bus != bus)
            {
                continue;
            }
            /* is_ext == 2u 表示标准帧和扩展帧都接收（例如 CAN3 HI14 诊断） */
            if (l->is_ext != 2u && l->is_ext != frame.is_ext)
            {
                continue;
            }
            if ((frame.id & l->mask) == (l->id & l->mask))
            {
                l->cb(&frame, l->ctx);
            }
        }
    }
}
