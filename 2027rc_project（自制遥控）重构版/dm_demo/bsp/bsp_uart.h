#ifndef BSP_UART_H
#define BSP_UART_H

#include <stdint.h>

typedef void (*bsp_uart_byte_cb_t)(uint8_t byte, uint32_t now_ms, void *ctx);
typedef void (*bsp_uart_event_cb_t)(void *ctx);

/* 保留与原工程完全一致的 DTCM 固定地址诊断计数器（0x20000000..0x20000014） */
extern volatile uint16_t remote_last_rx_size;
extern volatile uint32_t remote_rx_start_status;
extern volatile uint32_t remote_rx_event_count;
extern volatile uint32_t remote_error_count;
extern volatile uint32_t remote_last_error;
extern volatile uint32_t remote_fw_beacon;
extern volatile uint32_t remote_rx_recover_count;
extern volatile uint32_t remote_rx_force_recover_count;

void bsp_uart_remote_init(bsp_uart_byte_cb_t on_byte,
                          bsp_uart_event_cb_t on_error,
                          bsp_uart_event_cb_t on_stall,
                          void *ctx);

void bsp_uart_remote_service(uint32_t now_ms,
                             uint8_t frame_valid,
                             uint32_t last_frame_ms,
                             uint32_t recover_timeout_ms);

#endif /* BSP_UART_H */
