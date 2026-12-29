#include "bsp_uart.h"
#include "robot_config.h"
#include "robot_crit.h"
#include "usart.h"
#include <stddef.h>

/* 遥控接收口：USART10（PE2 RX / PE3 TX，DMA1 Stream3 Circular） */
#define BSP_REMOTE_UART huart10

/* 调试计数器固定在 DTCM 起始处（0x20000000 起），不参与 DMA */
#define DTCM_DEBUG(addr) __attribute__((at(addr)))
DTCM_DEBUG(0x20000000) volatile uint16_t remote_last_rx_size;
DTCM_DEBUG(0x20000004) volatile uint32_t remote_rx_start_status;
DTCM_DEBUG(0x20000008) volatile uint32_t remote_rx_event_count;
DTCM_DEBUG(0x2000000C) volatile uint32_t remote_error_count;
DTCM_DEBUG(0x20000010) volatile uint32_t remote_last_error;
DTCM_DEBUG(0x20000014) volatile uint32_t remote_fw_beacon;

volatile uint32_t remote_rx_recover_count = 0u;
volatile uint32_t remote_rx_force_recover_count = 0u;

#define BSP_UART_RECOVER_IDLE   0u
#define BSP_UART_RECOVER_ASYNC  1u
#define BSP_UART_RECOVER_FORCE  2u

/* Circular DMA 接收缓冲：位于默认 AXI SRAM（RW_IRAM2 0x24000000+），供 DMA1 直接写入 */
static uint8_t s_remote_rx_dma_buf[REMOTE_RX_DMA_BUF_SIZE];
static volatile uint16_t s_read_pos = 0u;
static volatile uint32_t s_last_event_tick = 0u;
static volatile uint8_t s_recovering = BSP_UART_RECOVER_IDLE;
static uint32_t s_last_recover_tick = 0u;

static bsp_uart_byte_cb_t s_on_byte = NULL;
static bsp_uart_event_cb_t s_on_error = NULL;
static bsp_uart_event_cb_t s_on_stall = NULL;
static void *s_cb_ctx = NULL;

/* 保留原 Modbus RS485 USART2 接收完成钩子 */
extern void imu_modbus_rx_done(void);

static void bsp_uart_remote_start(void)
{
    s_read_pos = 0u;
    remote_rx_start_status = (uint32_t)HAL_UARTEx_ReceiveToIdle_DMA(&BSP_REMOTE_UART,
                                                                     s_remote_rx_dma_buf,
                                                                     (uint16_t)sizeof(s_remote_rx_dma_buf));
}

static void bsp_uart_remote_force_restart(uint32_t now_ms)
{
    uint32_t irq;

    /* 必须在中断开启的任务上下文调用：HAL_UART_AbortReceive 内部依赖 HAL_GetTick() 超时 */
    (void)HAL_UART_AbortReceive(&BSP_REMOTE_UART);
    if (BSP_REMOTE_UART.hdmarx != NULL &&
        BSP_REMOTE_UART.hdmarx->State != HAL_DMA_STATE_READY)
    {
        (void)HAL_DMA_DeInit(BSP_REMOTE_UART.hdmarx);
        (void)HAL_DMA_Init(BSP_REMOTE_UART.hdmarx);
    }

    if (s_on_error != NULL)
    {
        s_on_error(s_cb_ctx);
    }

    irq = robot_irq_save();
    __HAL_UART_CLEAR_FLAG(&BSP_REMOTE_UART,
                          UART_CLEAR_OREF | UART_CLEAR_FEF | UART_CLEAR_NEF | UART_CLEAR_PEF);
    __HAL_UART_SEND_REQ(&BSP_REMOTE_UART, UART_RXDATA_FLUSH_REQUEST);
    BSP_REMOTE_UART.ErrorCode = HAL_UART_ERROR_NONE;
    s_last_recover_tick = now_ms;
    s_recovering = BSP_UART_RECOVER_IDLE;
    bsp_uart_remote_start();
    robot_irq_restore(irq);
}

void bsp_uart_remote_init(bsp_uart_byte_cb_t on_byte,
                          bsp_uart_event_cb_t on_error,
                          bsp_uart_event_cb_t on_stall,
                          void *ctx)
{
    uint32_t now = HAL_GetTick();

    s_on_byte = on_byte;
    s_on_error = on_error;
    s_on_stall = on_stall;
    s_cb_ctx = ctx;

    __HAL_UART_CLEAR_FLAG(&BSP_REMOTE_UART,
                          UART_CLEAR_OREF | UART_CLEAR_FEF | UART_CLEAR_NEF | UART_CLEAR_PEF);
    __HAL_UART_SEND_REQ(&BSP_REMOTE_UART, UART_RXDATA_FLUSH_REQUEST);

    remote_fw_beacon = 0x5A5A1234u;
    remote_rx_recover_count = 0u;
    remote_rx_force_recover_count = 0u;
    s_last_event_tick = now;
    s_last_recover_tick = now;
    s_recovering = BSP_UART_RECOVER_IDLE;

    bsp_uart_remote_start();
}

void bsp_uart_remote_service(uint32_t now_ms,
                             uint8_t frame_valid,
                             uint32_t last_frame_ms,
                             uint32_t recover_timeout_ms)
{
    uint32_t no_byte;
    uint32_t no_frame;
    uint32_t irq;
    uint8_t stalled = 0u;
    uint8_t force_restart = 0u;

    if (recover_timeout_ms == 0u)
    {
        return;
    }

    irq = robot_irq_save();
    if (s_recovering == BSP_UART_RECOVER_ASYNC)
    {
        /* 异步 AbortReceive_IT 超时未回调（例如 EMI 引发 UART 错误中断改写了 DMA Abort 回调）：
         * 升级为任务态同步强复位，杜绝 s_recovering 永久卡死。 */
        if (robot_elapsed_ms(now_ms, s_last_recover_tick) >= REMOTE_RX_ABORT_TIMEOUT_MS)
        {
            s_last_recover_tick = now_ms;
            s_recovering = BSP_UART_RECOVER_FORCE;
            remote_rx_force_recover_count++;
            force_restart = 1u;
            stalled = 1u;
        }
    }
    else if (s_recovering == BSP_UART_RECOVER_IDLE)
    {
        no_byte = robot_elapsed_ms(now_ms, s_last_event_tick);
        no_frame = robot_elapsed_ms(now_ms, last_frame_ms);

        if (robot_elapsed_ms(now_ms, s_last_recover_tick) >= recover_timeout_ms &&
            (no_byte >= recover_timeout_ms ||
             (frame_valid != 0u && no_frame >= recover_timeout_ms) ||
             remote_rx_start_status != (uint32_t)HAL_OK))
        {
            s_last_recover_tick = now_ms;
            remote_rx_recover_count++;
            stalled = 1u;
            if (remote_rx_start_status != (uint32_t)HAL_OK)
            {
                s_recovering = BSP_UART_RECOVER_FORCE;
                remote_rx_force_recover_count++;
                force_restart = 1u;
            }
            else
            {
                s_recovering = BSP_UART_RECOVER_ASYNC;
                if (HAL_UART_AbortReceive_IT(&BSP_REMOTE_UART) != HAL_OK ||
                    (s_recovering == BSP_UART_RECOVER_IDLE &&
                     remote_rx_start_status != (uint32_t)HAL_OK))
                {
                    s_recovering = BSP_UART_RECOVER_FORCE;
                    remote_rx_force_recover_count++;
                    force_restart = 1u;
                }
            }
        }
    }
    robot_irq_restore(irq);

    if (force_restart != 0u)
    {
        bsp_uart_remote_force_restart(now_ms);
    }

    if (stalled != 0u && s_on_stall != NULL)
    {
        s_on_stall(s_cb_ctx);
    }
}

void HAL_UART_AbortReceiveCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &BSP_REMOTE_UART && s_recovering == BSP_UART_RECOVER_ASYNC)
    {
        __HAL_UART_CLEAR_FLAG(huart,
                              UART_CLEAR_OREF | UART_CLEAR_FEF | UART_CLEAR_NEF | UART_CLEAR_PEF);
        __HAL_UART_SEND_REQ(huart, UART_RXDATA_FLUSH_REQUEST);
        if (s_on_error != NULL)
        {
            s_on_error(s_cb_ctx);
        }
        bsp_uart_remote_start();
        s_recovering = BSP_UART_RECOVER_IDLE;
    }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart == &BSP_REMOTE_UART)
    {
        const uint16_t buf_len = (uint16_t)sizeof(s_remote_rx_dma_buf);
        uint16_t write_pos;
        uint16_t consumed = 0u;
        uint32_t now_ms = HAL_GetTick();

        remote_rx_event_count++;
        s_last_event_tick = now_ms;
        if (s_recovering != BSP_UART_RECOVER_IDLE || Size > buf_len)
        {
            return;
        }

        write_pos = (Size >= buf_len) ? 0u : Size;
        if (write_pos == s_read_pos)
        {
            if (Size == buf_len && huart->RxEventType == HAL_UART_RXEVENT_TC)
            {
                uint16_t i;
                for (i = 0u; i < buf_len; i++)
                {
                    if (s_on_byte != NULL)
                    {
                        s_on_byte(s_remote_rx_dma_buf[i], now_ms, s_cb_ctx);
                    }
                }
                consumed = buf_len;
            }
        }
        else
        {
            while (s_read_pos != write_pos)
            {
                uint8_t b = s_remote_rx_dma_buf[s_read_pos];
                s_read_pos++;
                if (s_read_pos >= buf_len)
                {
                    s_read_pos = 0u;
                }
                if (s_on_byte != NULL)
                {
                    s_on_byte(b, now_ms, s_cb_ctx);
                }
                consumed++;
            }
        }
        remote_last_rx_size = consumed;
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == &BSP_REMOTE_UART)
    {
        remote_error_count++;
        remote_last_error = huart->ErrorCode;
        if (s_on_error != NULL)
        {
            s_on_error(s_cb_ctx);
        }
        if (s_recovering == BSP_UART_RECOVER_FORCE)
        {
            return;
        }
        if (s_recovering == BSP_UART_RECOVER_ASYNC)
        {
            /* 若 EMI 错误中断在 AbortReceive_IT 期间接管了 DMA Abort 回调，
             * 此时 DMA 已停止且 RxState==READY，直接重挂并退出异步恢复态。 */
            if (huart->RxState == HAL_UART_STATE_READY)
            {
                __HAL_UART_CLEAR_FLAG(huart,
                                      UART_CLEAR_OREF | UART_CLEAR_FEF | UART_CLEAR_NEF | UART_CLEAR_PEF);
                __HAL_UART_SEND_REQ(huart, UART_RXDATA_FLUSH_REQUEST);
                bsp_uart_remote_start();
                if (remote_rx_start_status == (uint32_t)HAL_OK)
                {
                    s_recovering = BSP_UART_RECOVER_IDLE;
                }
            }
            return;
        }
        __HAL_UART_CLEAR_FLAG(huart,
                              UART_CLEAR_OREF | UART_CLEAR_FEF | UART_CLEAR_NEF | UART_CLEAR_PEF);
        __HAL_UART_SEND_REQ(huart, UART_RXDATA_FLUSH_REQUEST);
        bsp_uart_remote_start();
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart2)
    {
        imu_modbus_rx_done();
    }
}
