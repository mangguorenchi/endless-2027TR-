#ifndef BSP_UART_H
#define BSP_UART_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

void bsp_uart_init(void);
void bsp_uart_health_check(void);

size_t bsp_uart_screen_rx_read(uint8_t *buf, size_t max_len);
bool bsp_uart_screen_tx_ready(void);
bool bsp_uart_screen_tx_send(const uint8_t *data, uint16_t len);

bool bsp_uart_wireless_tx_ready(void);
bool bsp_uart_wireless_tx_send(const uint8_t *data, uint16_t len);

uint32_t bsp_uart_get_error_count(void);

#endif /* BSP_UART_H */
