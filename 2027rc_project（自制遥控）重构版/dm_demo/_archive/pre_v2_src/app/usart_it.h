#ifndef USART_IT_H
#define USART_IT_H

#include "main.h"

/* 自制遥控使用 USART10（PE2 RX / PE3 TX），115200 8N1，DMA 循环环形缓冲区 128 字节。 */
#define HANDLE_SERIAL huart10
#define HANDLE_SERIAL_RX hdma_usart10_rx

/** @brief 初始化自制遥控串口并启动 DMA 接收。
 * @return 无。 */
void Uart_Init(void);
/** @brief 任务中周期调用，接收回调停滞 300 ms 后异步恢复 DMA 接收。 */
void Remote_RxService(void);
extern volatile uint32_t remote_rx_recover_count;

extern volatile uint32_t remote_rx_start_status;
extern volatile uint32_t remote_rx_event_count;
extern volatile uint32_t remote_error_count;
extern volatile uint32_t remote_last_error;
extern volatile uint16_t remote_last_rx_size;

#endif
