#include "bsp_uart.h"
#include "remote_config.h"
#include "usart.h"
#include <string.h>

#define BSP_SCREEN_RX_RING_SIZE 128U

static uint8_t s_screen_rx_ring[BSP_SCREEN_RX_RING_SIZE];
static uint16_t s_screen_rx_read_pos = 0U;
static volatile uint8_t s_screen_rx_err_flag = 0U;
static volatile uint32_t s_uart_err_cnt = 0U;

static uint8_t s_wireless_tx_dma_buf[REMOTE_WIRELESS_FRAME_LEN];
static uint8_t s_screen_tx_dma_buf[REMOTE_TJC_TX_BUF_SIZE];

static void bsp_uart_start_screen_rx(void)
{
    __HAL_UART_CLEAR_OREFLAG(&huart2);
    __HAL_UART_CLEAR_FEFLAG(&huart2);
    __HAL_UART_CLEAR_NEFLAG(&huart2);
    __HAL_UART_CLEAR_PEFLAG(&huart2);

    s_screen_rx_read_pos = 0U;
    s_screen_rx_err_flag = 0U;

    if (HAL_UART_Receive_DMA(&huart2, s_screen_rx_ring, BSP_SCREEN_RX_RING_SIZE) == HAL_OK)
    {
        if (huart2.hdmarx != NULL)
        {
            /* Main loop drains ring continuously via CNDTR; disable HT/TC interrupts */
            __HAL_DMA_DISABLE_IT(huart2.hdmarx, DMA_IT_HT | DMA_IT_TC);
        }
    }
    else
    {
        s_screen_rx_err_flag = 1U;
    }
}

void bsp_uart_init(void)
{
    bsp_uart_start_screen_rx();
}

void bsp_uart_health_check(void)
{
    bool rx_stopped = (huart2.RxState != HAL_UART_STATE_BUSY_RX) ||
                      ((huart2.Instance->CR3 & USART_CR3_DMAR) == 0U);

    if (rx_stopped || (s_screen_rx_err_flag != 0U && huart2.ErrorCode != HAL_UART_ERROR_NONE))
    {
        (void)HAL_UART_AbortReceive(&huart2);
        bsp_uart_start_screen_rx();
    }
    else
    {
        s_screen_rx_err_flag = 0U;
    }

    if (huart1.ErrorCode != HAL_UART_ERROR_NONE)
    {
        (void)HAL_UART_AbortTransmit(&huart1);
        huart1.ErrorCode = HAL_UART_ERROR_NONE;
    }

    if (huart2.gState != HAL_UART_STATE_READY &&
        (huart2.ErrorCode & HAL_UART_ERROR_DMA) != 0U)
    {
        (void)HAL_UART_AbortTransmit(&huart2);
        huart2.ErrorCode = HAL_UART_ERROR_NONE;
    }
}

size_t bsp_uart_screen_rx_read(uint8_t *buf, size_t max_len)
{
    uint16_t rem;
    uint16_t write_pos;
    size_t count = 0U;

    if (buf == NULL || max_len == 0U || huart2.hdmarx == NULL)
    {
        return 0U;
    }

    rem = (uint16_t)__HAL_DMA_GET_COUNTER(huart2.hdmarx);
    if (rem > BSP_SCREEN_RX_RING_SIZE)
    {
        rem = BSP_SCREEN_RX_RING_SIZE;
    }
    write_pos = (uint16_t)(BSP_SCREEN_RX_RING_SIZE - rem);
    if (write_pos >= BSP_SCREEN_RX_RING_SIZE)
    {
        write_pos = 0U;
    }

    while (s_screen_rx_read_pos != write_pos && count < max_len)
    {
        buf[count++] = s_screen_rx_ring[s_screen_rx_read_pos];
        s_screen_rx_read_pos++;
        if (s_screen_rx_read_pos >= BSP_SCREEN_RX_RING_SIZE)
        {
            s_screen_rx_read_pos = 0U;
        }
    }

    return count;
}

bool bsp_uart_screen_tx_ready(void)
{
    return (huart2.gState == HAL_UART_STATE_READY);
}

bool bsp_uart_screen_tx_send(const uint8_t *data, uint16_t len)
{
    if (data == NULL || len == 0U || len > sizeof(s_screen_tx_dma_buf))
    {
        return false;
    }
    if (huart2.gState != HAL_UART_STATE_READY)
    {
        return false;
    }

    memcpy(s_screen_tx_dma_buf, data, len);
    return (HAL_UART_Transmit_DMA(&huart2, s_screen_tx_dma_buf, len) == HAL_OK);
}

bool bsp_uart_wireless_tx_ready(void)
{
    return (huart1.gState == HAL_UART_STATE_READY);
}

bool bsp_uart_wireless_tx_send(const uint8_t *data, uint16_t len)
{
    if (data == NULL || len == 0U || len > sizeof(s_wireless_tx_dma_buf))
    {
        return false;
    }
    if (huart1.gState != HAL_UART_STATE_READY)
    {
        return false;
    }

    memcpy(s_wireless_tx_dma_buf, data, len);
    return (HAL_UART_Transmit_DMA(&huart1, s_wireless_tx_dma_buf, len) == HAL_OK);
}

uint32_t bsp_uart_get_error_count(void)
{
    return s_uart_err_cnt;
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    s_uart_err_cnt++;
    if (huart == &huart2)
    {
        s_screen_rx_err_flag = 1U;
    }
}
