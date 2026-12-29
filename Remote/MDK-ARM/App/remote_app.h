#ifndef REMOTE_APP_H
#define REMOTE_APP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "joystick.h"
#include "remote_config.h"
#include "remote_proto.h"
#include "remote_store.h"
#include "screen_proto.h"

typedef struct
{
    bool (*adc_read_window)(uint16_t out[REMOTE_ADC_OVERSAMPLE][REMOTE_ADC_CH_COUNT]);
    size_t (*screen_rx_read)(uint8_t *buf, size_t max_len);
    bool (*screen_tx_ready)(void);
    bool (*screen_tx_send)(const uint8_t *data, uint16_t len);
    bool (*wireless_tx_ready)(void);
    bool (*wireless_tx_send)(const uint8_t *data, uint16_t len);
    bool (*flash_read)(remote_store_record_t *rec);
    bool (*flash_write)(const remote_store_record_t *rec);
    void (*led_set)(bool on);
    void (*watchdog_feed)(void);
    void (*uart_health_check)(void);
} remote_hal_t;

typedef struct
{
    const remote_hal_t *hal;

    joystick_mgr_t joy;
    screen_parser_t screen_rx;
    remote_event_queue_t event_q;
    remote_store_data_t store_data;

    uint8_t page;
    uint8_t run_position;
    uint8_t no_res_btn[4];
    uint8_t chassis_speed_pct;
    uint8_t lift_jog_pct;

    bool flash_save_pending;
    bool hmi_force_refresh;
    bool led_state;
    bool debug_cal_active;
    uint8_t saved_page_before_debug_cal;

    uint8_t estop_burst_remaining;
    bool estop_immediate_pending;

    uint32_t last_joy_ms;
    uint32_t last_tx_ms;
    uint32_t last_hmi_ms;
    uint32_t last_hmi_sent_ms;
    uint32_t last_led_ms;

    screen_view_t last_hmi_view;
    uint8_t wireless_tx_buf[REMOTE_WIRELESS_FRAME_LEN];
    char hmi_tx_buf[REMOTE_TJC_TX_BUF_SIZE];

    /* Runtime diagnostic counters */
    uint32_t wireless_tx_cnt;
    uint32_t wireless_tx_busy_cnt;
    uint32_t estop_trigger_cnt;
    uint32_t flash_save_ok_cnt;
    uint32_t flash_save_err_cnt;
} remote_app_t;

void remote_app_init(remote_app_t *app, const remote_hal_t *hal, uint32_t now_ms);
void remote_app_step(remote_app_t *app, uint32_t now_ms);
/**
 * @brief Keil Watch calibration entry: 1=capture mid & track range, 2=save to Flash, 3=cancel.
 */
void remote_app_debug_cal_cmd(remote_app_t *app, uint8_t cmd);

#endif /* REMOTE_APP_H */
