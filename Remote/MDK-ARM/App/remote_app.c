#include "remote_app.h"
#include <string.h>

static void remote_app_handle_screen_cmd(remote_app_t *app, const screen_cmd_t *cmd)
{
    switch (cmd->cmd)
    {
        case SCREEN_CMD_PAGE:
        {
            uint8_t new_page = cmd->payload[0];
            if (new_page != app->page)
            {
                if (app->page == REMOTE_PAGE_CALIBRATION && new_page != REMOTE_PAGE_CALIBRATION)
                {
                    joystick_cal_cancel(&app->joy);
                    app->debug_cal_active = false;
                }
                if (new_page == REMOTE_PAGE_CALIBRATION)
                {
                    /* Drop queued one-shot actions before entering calibration */
                    remote_eq_clear(&app->event_q);
                }
                app->page = new_page;
                app->hmi_force_refresh = true;
            }
            break;
        }

        case SCREEN_CMD_CAL:
        {
            uint8_t cal_cmd = cmd->payload[0];
            if (cal_cmd == 0x01U)
            {
                joystick_cal_start_range(&app->joy);
                app->hmi_force_refresh = true;
            }
            else if (cal_cmd == 0x02U)
            {
                if (joystick_cal_commit(&app->joy, app->store_data.cal))
                {
                    app->flash_save_pending = true;
                }
                app->hmi_force_refresh = true;
            }
            break;
        }

        case SCREEN_CMD_BUTTON:
        {
            uint8_t key = cmd->payload[0];
            if (key == REMOTE_BTN_ESTOP)
            {
                /* Highest-priority E-Stop: bypasses all page guards and event queue,
                 * triggers immediate send plus multi-frame burst to resist RF packet loss.
                 */
                remote_eq_clear(&app->event_q);
                app->estop_burst_remaining = REMOTE_ESTOP_BURST_FRAMES;
                app->estop_immediate_pending = true;
                app->estop_trigger_cnt++;
            }
            else if (key <= 0x03U)
            {
                app->no_res_btn[key] = (cmd->payload[1] != 0U) ? 1U : 0U;
            }
            else if (app->page != REMOTE_PAGE_CALIBRATION)
            {
                remote_event_t ev;
                memset(&ev, 0, sizeof(ev));
                ev.res_button = (uint8_t)(key & 0x0FU);
                (void)remote_eq_push(&app->event_q, &ev);
            }
            break;
        }

        case SCREEN_CMD_LIFT_SLIDER:
            if (cmd->payload[0] <= 100U)
            {
                app->lift_jog_pct = cmd->payload[0];
            }
            break;

        case SCREEN_CMD_SPEED_SLIDE:
            if (cmd->payload[0] <= 100U)
            {
                app->chassis_speed_pct = cmd->payload[0];
            }
            break;

        case SCREEN_CMD_RUN_POS:
            app->run_position = cmd->payload[0];
            break;

        case SCREEN_CMD_SPECIAL_A1:
            if (app->page != REMOTE_PAGE_CALIBRATION)
            {
                remote_event_t ev;
                memset(&ev, 0, sizeof(ev));
                ev.other_data[0] = 0xFEU;
                ev.other_data[1] = 0x91U;
                ev.other_data[2] = 0x00U;
                (void)remote_eq_push(&app->event_q, &ev);
            }
            break;

        case SCREEN_CMD_THROW_F0:
            if (app->page != REMOTE_PAGE_CALIBRATION)
            {
                remote_event_t ev;
                memset(&ev, 0, sizeof(ev));
                ev.res_button = 6U;
                ev.other_data[0] = cmd->payload[0];
                ev.other_data[1] = cmd->payload[2]; /* High byte */
                ev.other_data[2] = cmd->payload[1]; /* Low byte */
                (void)remote_eq_push(&app->event_q, &ev);
            }
            break;

        default:
            break;
    }
}

static void remote_app_process_screen_rx(remote_app_t *app, uint32_t now_ms)
{
    uint8_t rx_chunk[32];
    size_t n;
    size_t i;

    if (app->hal->screen_rx_read == NULL)
    {
        return;
    }

    for (;;)
    {
        n = app->hal->screen_rx_read(rx_chunk, sizeof(rx_chunk));
        if (n == 0U)
        {
            break;
        }
        for (i = 0U; i < n; i++)
        {
            screen_cmd_t cmd;
            if (screen_parser_feed(&app->screen_rx, rx_chunk[i], now_ms, &cmd))
            {
                remote_app_handle_screen_cmd(app, &cmd);
            }
        }
        if (n < sizeof(rx_chunk))
        {
            break;
        }
    }
}

static void remote_app_process_flash_save(remote_app_t *app)
{
    remote_store_record_t rec;

    if (!app->flash_save_pending)
    {
        return;
    }
    app->flash_save_pending = false;

    if (app->hal->flash_write == NULL)
    {
        return;
    }

    if (!remote_store_pack(&app->store_data, &rec))
    {
        app->flash_save_err_cnt++;
        return;
    }

    if (app->hal->watchdog_feed != NULL)
    {
        app->hal->watchdog_feed();
    }

    if (app->hal->flash_write(&rec))
    {
        app->flash_save_ok_cnt++;
    }
    else
    {
        app->flash_save_err_cnt++;
    }

    if (app->hal->watchdog_feed != NULL)
    {
        app->hal->watchdog_feed();
    }
}

static bool remote_app_send_wireless(remote_app_t *app)
{
    remote_frame_input_t in;
    remote_event_t ev;
    uint8_t i;
    bool is_estop_frame;

    if (app->hal->wireless_tx_send == NULL)
    {
        return false;
    }
    if (app->hal->wireless_tx_ready != NULL && !app->hal->wireless_tx_ready())
    {
        app->wireless_tx_busy_cnt++;
        return false;
    }

    is_estop_frame = (app->estop_burst_remaining > 0U);

    memset(&in, 0, sizeof(in));
    in.chassis_speed_pct = app->chassis_speed_pct;
    in.lift_jog_pct = app->lift_jog_pct;

    if (is_estop_frame)
    {
        /* E-Stop burst frame: neutral sticks, NoRes=0 (pump bit cleared), Res=0x0E */
        for (i = 0U; i < REMOTE_AXIS_COUNT; i++)
        {
            in.joy_x100[i] = REMOTE_JOY_NEUTRAL_X100;
        }
        in.res_btn = REMOTE_BTN_ESTOP;
    }
    else if (app->page == REMOTE_PAGE_CALIBRATION)
    {
        /* Safety interlock: keep heartbeat alive, force neutral sticks & zero buttons */
        for (i = 0U; i < REMOTE_AXIS_COUNT; i++)
        {
            in.joy_x100[i] = REMOTE_JOY_NEUTRAL_X100;
        }
    }
    else
    {
        for (i = 0U; i < REMOTE_AXIS_COUNT; i++)
        {
            in.joy_x100[i] = app->joy.axes[i].out_x100;
            in.no_res_btn[i] = app->no_res_btn[i];
        }
        if (remote_eq_pop(&app->event_q, &ev))
        {
            in.res_btn = ev.res_button;
            in.other_data[0] = ev.other_data[0];
            in.other_data[1] = ev.other_data[1];
            in.other_data[2] = ev.other_data[2];
        }
    }

    remote_frame_build(&in, app->wireless_tx_buf);
    if (app->hal->wireless_tx_send(app->wireless_tx_buf, REMOTE_WIRELESS_FRAME_LEN))
    {
        app->wireless_tx_cnt++;
        if (is_estop_frame)
        {
            app->estop_burst_remaining--;
        }
        return true;
    }

    app->wireless_tx_busy_cnt++;
    return false;
}

static void remote_app_refresh_hmi(remote_app_t *app, uint32_t now_ms)
{
    screen_view_t view;
    uint16_t len;
    uint8_t i;
    bool changed;
    bool keepalive_due;

    if (app->debug_cal_active || app->hal->screen_tx_send == NULL)
    {
        return;
    }
    if (app->hal->screen_tx_ready != NULL && !app->hal->screen_tx_ready())
    {
        return;
    }

    memset(&view, 0, sizeof(view));
    view.page = app->page;
    view.cal_step = app->joy.cal_step;
    if (app->page == REMOTE_PAGE_MAIN || app->page == REMOTE_PAGE_DEBUG)
    {
        for (i = 0U; i < REMOTE_AXIS_COUNT; i++)
        {
            view.joy_pct[i] = app->joy.axes[i].out_pct;
        }
    }
    else if (app->page == REMOTE_PAGE_CALIBRATION)
    {
        for (i = 0U; i < REMOTE_AXIS_COUNT; i++)
        {
            if (app->joy.cal_step == 1U)
            {
                view.joy_raw[i] = app->joy.axes[i].raw_filtered;
            }
            else if (app->joy.cal_step == 2U)
            {
                view.cal_min[i] = app->joy.cal_staging[i].min;
                view.cal_max[i] = app->joy.cal_staging[i].max;
            }
        }
    }

    changed = app->hmi_force_refresh || (memcmp(&view, &app->last_hmi_view, sizeof(view)) != 0);
    keepalive_due = ((uint32_t)(now_ms - app->last_hmi_sent_ms) >= REMOTE_HMI_KEEPALIVE_MS);
    if (!changed && !keepalive_due)
    {
        return;
    }

    len = screen_format_tjc(&view, app->hmi_tx_buf, sizeof(app->hmi_tx_buf));
    if (len == 0U)
    {
        app->hmi_force_refresh = false;
        app->last_hmi_view = view;
        return;
    }

    if (app->hal->screen_tx_send((const uint8_t *)app->hmi_tx_buf, len))
    {
        app->last_hmi_view = view;
        app->last_hmi_sent_ms = now_ms;
        app->hmi_force_refresh = false;
    }
}

void remote_app_init(remote_app_t *app, const remote_hal_t *hal, uint32_t now_ms)
{
    remote_store_record_t rec;

    if (app == NULL || hal == NULL)
    {
        return;
    }

    memset(app, 0, sizeof(*app));
    app->hal = hal;

    remote_store_set_defaults(&app->store_data);
    if (hal->flash_read != NULL && hal->flash_read(&rec))
    {
        remote_store_data_t loaded;
        if (remote_store_unpack(&rec, &loaded))
        {
            app->store_data = loaded;
        }
    }

    joystick_init(&app->joy, app->store_data.cal);
    screen_parser_init(&app->screen_rx);
    remote_eq_init(&app->event_q);

    app->page = 0U;
    app->chassis_speed_pct = REMOTE_DEFAULT_SPEED_PCT;
    app->lift_jog_pct = REMOTE_DEFAULT_LIFT_PCT;
    app->hmi_force_refresh = true;

    app->last_joy_ms = now_ms;
    app->last_tx_ms = now_ms;
    app->last_hmi_ms = now_ms;
    app->last_hmi_sent_ms = now_ms;
    app->last_led_ms = now_ms;

    if (hal->led_set != NULL)
    {
        hal->led_set(false);
    }
}

void remote_app_step(remote_app_t *app, uint32_t now_ms)
{
    uint32_t led_period;

    if (app == NULL || app->hal == NULL)
    {
        return;
    }

    /* 1. Feed watchdog & verify UART RX health */
    if (app->hal->watchdog_feed != NULL)
    {
        app->hal->watchdog_feed();
    }
    if (app->hal->uart_health_check != NULL)
    {
        app->hal->uart_health_check();
    }

    /* 2. Drain screen RX bytes continuously (zero latency) */
    remote_app_process_screen_rx(app, now_ms);

    /* 3. Execute deferred Flash save safely in main context */
    remote_app_process_flash_save(app);

    /* 4. Sample and filter joysticks every 5ms (200 Hz) */
    if ((uint32_t)(now_ms - app->last_joy_ms) >= REMOTE_JOY_PERIOD_MS)
    {
        uint16_t window[REMOTE_ADC_OVERSAMPLE][REMOTE_ADC_CH_COUNT];
        app->last_joy_ms = now_ms;
        if (app->hal->adc_read_window != NULL && app->hal->adc_read_window(window))
        {
            joystick_update(&app->joy, window, (app->page == REMOTE_PAGE_CALIBRATION));
        }
    }

    /* 5. Transmit 18-byte wireless frame:
     *    - E-Stop immediate path bypasses the 20ms cadence as soon as TX is ready.
     *    - Normal path runs at strict 50 Hz (20ms).
     */
    if (app->estop_immediate_pending)
    {
        if (app->hal->wireless_tx_ready == NULL || app->hal->wireless_tx_ready())
        {
            if (remote_app_send_wireless(app))
            {
                app->estop_immediate_pending = false;
                app->last_tx_ms = now_ms;
            }
        }
    }
    else if ((uint32_t)(now_ms - app->last_tx_ms) >= REMOTE_TX_PERIOD_MS)
    {
        /* Advance by exact period unless stalled > 2 periods to prevent burst catch-up */
        if ((uint32_t)(now_ms - app->last_tx_ms) >= (2U * REMOTE_TX_PERIOD_MS))
        {
            app->last_tx_ms = now_ms;
        }
        else
        {
            app->last_tx_ms += REMOTE_TX_PERIOD_MS;
        }
        (void)remote_app_send_wireless(app);
    }

    /* 6. Refresh TJC display (max 20 Hz, only on change or 200ms keepalive) */
    if ((uint32_t)(now_ms - app->last_hmi_ms) >= REMOTE_HMI_PERIOD_MS)
    {
        app->last_hmi_ms = now_ms;
        remote_app_refresh_hmi(app, now_ms);
    }

    /* 7. Heartbeat LED (PA8): 1 Hz normal, 4 Hz in calibration mode */
    led_period = (app->page == REMOTE_PAGE_CALIBRATION)
                     ? REMOTE_LED_CAL_PERIOD_MS
                     : REMOTE_LED_NORMAL_PERIOD_MS;
    if ((uint32_t)(now_ms - app->last_led_ms) >= led_period)
    {
        app->last_led_ms = now_ms;
        app->led_state = !app->led_state;
        if (app->hal->led_set != NULL)
        {
            app->hal->led_set(app->led_state);
        }
    }
}

void remote_app_debug_cal_cmd(remote_app_t *app, uint8_t cmd)
{
    if (app == NULL)
    {
        return;
    }

    if (cmd == 1U)
    {
        if (!app->debug_cal_active)
        {
            app->saved_page_before_debug_cal = app->page;
            app->debug_cal_active = true;
        }
        remote_eq_clear(&app->event_q);
        app->page = REMOTE_PAGE_CALIBRATION;
        joystick_cal_start_range(&app->joy);
        app->hmi_force_refresh = true;
    }
    else if (cmd == 2U)
    {
        if (joystick_cal_commit(&app->joy, app->store_data.cal))
        {
            app->flash_save_pending = true;
        }
        else
        {
            app->flash_save_err_cnt++;
        }
        if (app->debug_cal_active)
        {
            app->page = app->saved_page_before_debug_cal;
            app->debug_cal_active = false;
        }
        app->hmi_force_refresh = true;
    }
    else if (cmd == 3U)
    {
        joystick_cal_cancel(&app->joy);
        if (app->debug_cal_active)
        {
            app->page = app->saved_page_before_debug_cal;
            app->debug_cal_active = false;
        }
        app->hmi_force_refresh = true;
    }
}
