#ifndef BSP_CAN_H
#define BSP_CAN_H

#include <stdint.h>

#define BSP_CAN_MAX_LISTENERS 16u

typedef enum
{
    BSP_CAN_BUS_1 = 0,
    BSP_CAN_BUS_2 = 1,
    BSP_CAN_BUS_3 = 2,
    BSP_CAN_BUS_COUNT = 3
} bsp_can_bus_t;

typedef struct
{
    uint32_t id;
    uint8_t is_ext;
    uint8_t dlc;
    uint8_t data[8];
    uint32_t tick_ms;
} bsp_can_rx_frame_t;

typedef struct
{
    volatile uint32_t rx_cnt;
    volatile uint32_t tx_ok_cnt;
    volatile uint32_t tx_busy_cnt;
    volatile uint32_t bus_off_cnt;
} bsp_can_stats_t;

typedef void (*bsp_can_rx_cb_t)(const bsp_can_rx_frame_t *frame, void *ctx);

extern bsp_can_stats_t g_bsp_can_stats[BSP_CAN_BUS_COUNT];

void bsp_can_reset_registry(void);
uint8_t bsp_can_register(bsp_can_bus_t bus,
                         uint32_t id,
                         uint32_t mask,
                         uint8_t is_ext,
                         bsp_can_rx_cb_t cb,
                         void *ctx);
void bsp_can_init_all(void);
uint8_t bsp_can_send_std(bsp_can_bus_t bus, uint16_t std_id, const uint8_t *data, uint8_t len);
uint8_t bsp_can_check_bus_off_and_recover(bsp_can_bus_t bus);

#endif /* BSP_CAN_H */
