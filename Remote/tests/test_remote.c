#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "joystick.h"
#include "remote_app.h"
#include "remote_config.h"
#include "remote_crc.h"
#include "remote_proto.h"
#include "remote_store.h"
#include "screen_proto.h"

/* ---------------- Mock HAL for end-to-end remote_app testing ---------------- */

typedef struct
{
    uint16_t adc_window[REMOTE_ADC_OVERSAMPLE][REMOTE_ADC_CH_COUNT];
    uint8_t screen_rx_buf[256];
    size_t screen_rx_head;
    size_t screen_rx_tail;

    uint8_t wireless_frames[32][REMOTE_WIRELESS_FRAME_LEN];
    size_t wireless_frame_cnt;
    bool wireless_tx_ready;

    char hmi_frames[16][REMOTE_TJC_TX_BUF_SIZE];
    uint16_t hmi_frame_lens[16];
    size_t hmi_frame_cnt;
    bool screen_tx_ready;

    remote_store_record_t flash_page;
    bool flash_valid;
    size_t flash_write_cnt;

    bool led_on;
    size_t wdg_feeds;
    size_t health_checks;
} mock_env_t;

static mock_env_t g_env;

static void mock_reset(void)
{
    memset(&g_env, 0, sizeof(g_env));
    memset(&g_env.flash_page, 0xFF, sizeof(g_env.flash_page));
    g_env.wireless_tx_ready = true;
    g_env.screen_tx_ready = true;
}

static void mock_set_adc_uniform(uint16_t lx, uint16_t ly, uint16_t rx, uint16_t ry)
{
    uint8_t s;
    for (s = 0U; s < REMOTE_ADC_OVERSAMPLE; s++)
    {
        g_env.adc_window[s][REMOTE_AXIS_LX_ADC_IDX] = lx;
        g_env.adc_window[s][REMOTE_AXIS_LY_ADC_IDX] = ly;
        g_env.adc_window[s][REMOTE_AXIS_RX_ADC_IDX] = rx;
        g_env.adc_window[s][REMOTE_AXIS_RY_ADC_IDX] = ry;
    }
}

static void mock_push_screen_bytes(const uint8_t *data, size_t len)
{
    size_t i;
    for (i = 0U; i < len; i++)
    {
        size_t next = (g_env.screen_rx_tail + 1U) % sizeof(g_env.screen_rx_buf);
        assert(next != g_env.screen_rx_head);
        g_env.screen_rx_buf[g_env.screen_rx_tail] = data[i];
        g_env.screen_rx_tail = next;
    }
}

static void mock_push_screen_cmd(uint8_t cmd, uint8_t d0, uint8_t d1, uint8_t d2)
{
    uint8_t frame[10] = {0xAEU, 0xAAU, cmd, d0, d1, d2, 0x00U, 0x00U, 0xFFU, 0xFEU};
    mock_push_screen_bytes(frame, sizeof(frame));
}

static bool mock_adc_read(uint16_t out[REMOTE_ADC_OVERSAMPLE][REMOTE_ADC_CH_COUNT])
{
    memcpy(out, g_env.adc_window, sizeof(g_env.adc_window));
    return true;
}

static size_t mock_screen_rx_read(uint8_t *buf, size_t max_len)
{
    size_t n = 0U;
    while (g_env.screen_rx_head != g_env.screen_rx_tail && n < max_len)
    {
        buf[n++] = g_env.screen_rx_buf[g_env.screen_rx_head];
        g_env.screen_rx_head = (g_env.screen_rx_head + 1U) % sizeof(g_env.screen_rx_buf);
    }
    return n;
}

static bool mock_screen_tx_ready(void)
{
    return g_env.screen_tx_ready;
}

static bool mock_screen_tx_send(const uint8_t *data, uint16_t len)
{
    if (!g_env.screen_tx_ready)
    {
        return false;
    }
    assert(g_env.hmi_frame_cnt < 16U);
    assert(len < REMOTE_TJC_TX_BUF_SIZE);
    memcpy(g_env.hmi_frames[g_env.hmi_frame_cnt], data, len);
    g_env.hmi_frames[g_env.hmi_frame_cnt][len] = '\0';
    g_env.hmi_frame_lens[g_env.hmi_frame_cnt] = len;
    g_env.hmi_frame_cnt++;
    return true;
}

static bool mock_wireless_tx_ready(void)
{
    return g_env.wireless_tx_ready;
}

static bool mock_wireless_tx_send(const uint8_t *data, uint16_t len)
{
    assert(len == REMOTE_WIRELESS_FRAME_LEN);
    if (!g_env.wireless_tx_ready)
    {
        return false;
    }
    assert(g_env.wireless_frame_cnt < 32U);
    memcpy(g_env.wireless_frames[g_env.wireless_frame_cnt], data, len);
    g_env.wireless_frame_cnt++;
    return true;
}

static bool mock_flash_read(remote_store_record_t *rec)
{
    *rec = g_env.flash_page;
    return true;
}

static bool mock_flash_write(const remote_store_record_t *rec)
{
    g_env.flash_page = *rec;
    g_env.flash_valid = true;
    g_env.flash_write_cnt++;
    return true;
}

static void mock_led_set(bool on)
{
    g_env.led_on = on;
}

static void mock_wdg_feed(void)
{
    g_env.wdg_feeds++;
}

static void mock_health_check(void)
{
    g_env.health_checks++;
}

static const remote_hal_t k_mock_hal = {
    .adc_read_window   = mock_adc_read,
    .screen_rx_read    = mock_screen_rx_read,
    .screen_tx_ready   = mock_screen_tx_ready,
    .screen_tx_send    = mock_screen_tx_send,
    .wireless_tx_ready = mock_wireless_tx_ready,
    .wireless_tx_send  = mock_wireless_tx_send,
    .flash_read        = mock_flash_read,
    .flash_write       = mock_flash_write,
    .led_set           = mock_led_set,
    .watchdog_feed     = mock_wdg_feed,
    .uart_health_check = mock_health_check,
};

/* ---------------- Unit Tests ---------------- */

static void test_wireless_frame_golden(void)
{
    remote_frame_input_t in;
    uint8_t frame[REMOTE_WIRELESS_FRAME_LEN];

    memset(&in, 0, sizeof(in));
    in.joy_x100[REMOTE_AXIS_LX] = 5000U;
    in.joy_x100[REMOTE_AXIS_LY] = 10000U;
    in.joy_x100[REMOTE_AXIS_RX] = 0U;
    in.joy_x100[REMOTE_AXIS_RY] = 2550U;
    in.chassis_speed_pct = 75U;
    in.lift_jog_pct = 95U;
    in.no_res_btn[0] = 1U;
    in.no_res_btn[2] = 7U; /* Non-zero normalized to bit2 */
    in.res_btn = 0x36U;    /* Masked to 0x06 so upper nibble is never corrupted */
    in.other_data[0] = 0x12U;
    in.other_data[1] = 0x34U;
    in.other_data[2] = 0x56U;

    remote_frame_build(&in, frame);

    assert(frame[0] == 0xAEU);
    assert(frame[1] == 0x13U && frame[2] == 0x88U); /* 5000 */
    assert(frame[3] == 0x27U && frame[4] == 0x10U); /* 10000 */
    assert(frame[5] == 0x00U && frame[6] == 0x00U); /* 0 */
    assert(frame[7] == 0x09U && frame[8] == 0xF6U); /* 2550 */
    assert(frame[9] == (0x80U | 75U));
    assert(frame[10] == 0x56U); /* bits 0 & 2 => 0x50, low nibble 0x06 */
    assert(frame[11] == 0x12U && frame[12] == 0x34U && frame[13] == 0x56U);
    assert(frame[14] == (0x80U | 95U));
    assert(frame[15] == Remote_CRC8(frame, 15U));
    assert(frame[16] == 0xFFU && frame[17] == 0xFEU);

    /* Out-of-range speed/lift fall back to 50%; joy > 10000 clamped */
    in.joy_x100[REMOTE_AXIS_LX] = 15000U;
    in.chassis_speed_pct = 101U;
    in.lift_jog_pct = 200U;
    remote_frame_build(&in, frame);
    assert(frame[1] == 0x27U && frame[2] == 0x10U);
    assert(frame[9] == (0x80U | 50U));
    assert(frame[14] == (0x80U | 50U));
}

static void test_joystick_deadzone_invert_and_guards(void)
{
    const joy_axis_cal_t cal = {25U, 290U, 556U};
    uint16_t prev;
    uint16_t raw;

    /* Deadzone continuity: 290 +- 12 => exact 5000 */
    assert(joystick_normalize_axis(290U, &cal, 0U, 12U) == 5000U);
    assert(joystick_normalize_axis(302U, &cal, 0U, 12U) == 5000U);
    assert(joystick_normalize_axis(278U, &cal, 0U, 12U) == 5000U);

    /* First count outside deadzone has no jump (~5020, not ~5380) */
    assert(joystick_normalize_axis(303U, &cal, 0U, 12U) < 5040U);
    assert(joystick_normalize_axis(277U, &cal, 0U, 12U) > 4960U);

    /* Full throw and monotonic ramp */
    assert(joystick_normalize_axis(25U, &cal, 0U, 12U) == 0U);
    assert(joystick_normalize_axis(556U, &cal, 0U, 12U) == 10000U);
    assert(joystick_normalize_axis(0U, &cal, 0U, 12U) == 0U);
    assert(joystick_normalize_axis(4095U, &cal, 0U, 12U) == 10000U);

    prev = 0U;
    for (raw = 25U; raw <= 556U; raw++)
    {
        uint16_t v = joystick_normalize_axis(raw, &cal, 0U, 12U);
        assert(v >= prev);
        prev = v;
    }

    /* Inverted axis */
    assert(joystick_normalize_axis(290U, &cal, 1U, 12U) == 5000U);
    assert(joystick_normalize_axis(556U, &cal, 1U, 12U) == 0U);
    assert(joystick_normalize_axis(25U, &cal, 1U, 12U) == 10000U);

    /* Divide-by-zero and degenerate calibration guards */
    {
        joy_axis_cal_t bad1 = {290U, 290U, 290U};
        joy_axis_cal_t bad2 = {500U, 300U, 100U};
        joy_axis_cal_t bad3 = {280U, 290U, 300U}; /* half-span 10 < 20 */
        joy_axis_cal_t bad4 = {25U, 290U, 5000U}; /* > 4095 */
        assert(joystick_normalize_axis(350U, &bad1, 0U, 12U) == 5000U);
        assert(joystick_normalize_axis(350U, &bad2, 0U, 12U) == 5000U);
        assert(joystick_normalize_axis(350U, &bad3, 0U, 12U) == 5000U);
        assert(joystick_normalize_axis(350U, &bad4, 0U, 12U) == 5000U);
    }
}

static void test_joystick_spike_and_dropout_rejection(void)
{
    joystick_mgr_t mgr;
    uint16_t win[REMOTE_ADC_OVERSAMPLE][REMOTE_ADC_CH_COUNT];
    uint8_t s;
    uint8_t tick;

    joystick_init(&mgr, NULL);

    /* Prime filter at steady slow push = 350 on LX */
    for (s = 0U; s < REMOTE_ADC_OVERSAMPLE; s++)
    {
        win[s][REMOTE_AXIS_LX_ADC_IDX] = 350U;
        win[s][REMOTE_AXIS_LY_ADC_IDX] = 290U;
        win[s][REMOTE_AXIS_RX_ADC_IDX] = 290U;
        win[s][REMOTE_AXIS_RY_ADC_IDX] = 290U;
    }
    for (tick = 0U; tick < 5U; tick++)
    {
        joystick_update(&mgr, win, false);
    }
    assert(mgr.axes[REMOTE_AXIS_LX].raw_filtered == 350U);

    /* Case 1: Inject 4 extreme RF/power spikes inside one 16-sample window */
    win[0][REMOTE_AXIS_LX_ADC_IDX] = 4095U;
    win[3][REMOTE_AXIS_LX_ADC_IDX] = 4095U;
    win[7][REMOTE_AXIS_LX_ADC_IDX] = 0U;
    win[11][REMOTE_AXIS_LX_ADC_IDX] = 4095U;
    joystick_update(&mgr, win, false);
    assert(mgr.axes[REMOTE_AXIS_LX].raw_filtered == 350U);
    assert(mgr.axes[REMOTE_AXIS_LX].spike_count == 1U);

    /* Case 2: Entire 5ms tick has wiper open-circuit dropout (all 16 samples = 4095) */
    for (s = 0U; s < REMOTE_ADC_OVERSAMPLE; s++)
    {
        win[s][REMOTE_AXIS_LX_ADC_IDX] = 4095U;
    }
    joystick_update(&mgr, win, false);
    /* 3-tap median sees {350, 350, 4095} => 350! Zero motor surge! */
    assert(mgr.axes[REMOTE_AXIS_LX].raw_filtered == 350U);

    /* Next tick returns to 355 */
    for (s = 0U; s < REMOTE_ADC_OVERSAMPLE; s++)
    {
        win[s][REMOTE_AXIS_LX_ADC_IDX] = 355U;
    }
    joystick_update(&mgr, win, false);
    /* 3-tap median sees {350, 4095, 355} => 355; EMA smoothly tracks ~353 */
    assert(mgr.axes[REMOTE_AXIS_LX].raw_filtered >= 352U &&
           mgr.axes[REMOTE_AXIS_LX].raw_filtered <= 355U);
}

static void test_screen_parser_resync_and_timeout(void)
{
    screen_parser_t p;
    screen_cmd_t cmd;
    bool got = false;
    size_t i;

    screen_parser_init(&p);

    /* Garbage + TJC return code + stray 0xAE right before valid B2=80 frame */
    {
        const uint8_t stream[] = {
            0x1AU, 0xFFU, 0xFFU, 0xFFU,
            0xAEU, /* stray 0xAE immediately followed by real header 0xAE 0xAA */
            0xAEU, 0xAAU, 0xB2U, 80U, 0x00U, 0x00U, 0x00U, 0x00U, 0xFFU, 0xFEU
        };
        for (i = 0U; i < sizeof(stream); i++)
        {
            if (screen_parser_feed(&p, stream[i], 100U + (uint32_t)i, &cmd))
            {
                got = true;
            }
        }
        assert(got);
        assert(cmd.cmd == SCREEN_CMD_SPEED_SLIDE);
        assert(cmd.payload[0] == 80U);
        assert(p.rx_ok_cnt == 1U);
    }

    /* Truncated 4-byte frame, pause 60ms (> 50ms timeout), then valid B1=100 */
    got = false;
    {
        const uint8_t partial[] = {0xAEU, 0xAAU, 0xB0U, 0x05U};
        const uint8_t valid[] = {0xAEU, 0xAAU, 0xB1U, 100U, 0x00U, 0x00U, 0x00U, 0x00U, 0xFFU, 0xFEU};
        for (i = 0U; i < sizeof(partial); i++)
        {
            assert(!screen_parser_feed(&p, partial[i], 200U + (uint32_t)i, &cmd));
        }
        for (i = 0U; i < sizeof(valid); i++)
        {
            if (screen_parser_feed(&p, valid[i], 270U + (uint32_t)i, &cmd))
            {
                got = true;
            }
        }
        assert(got);
        assert(cmd.cmd == SCREEN_CMD_LIFT_SLIDER);
        assert(cmd.payload[0] == 100U);
        assert(p.rx_timeout_cnt == 1U);
    }
}

static void test_app_event_queue_and_no_swallow(void)
{
    remote_app_t app;
    uint32_t t;

    mock_reset();
    mock_set_adc_uniform(290U, 290U, 290U, 290U);
    remote_app_init(&app, &k_mock_hal, 0U);

    /* Rapid burst of 5 reset button clicks + 0xF0 throw + 0xA1 within same 20ms window */
    mock_push_screen_cmd(SCREEN_CMD_BUTTON, 4U, 0U, 0U);
    mock_push_screen_cmd(SCREEN_CMD_BUTTON, 5U, 0U, 0U);
    mock_push_screen_cmd(SCREEN_CMD_BUTTON, 7U, 0U, 0U);
    mock_push_screen_cmd(SCREEN_CMD_THROW_F0, 0x11U, 0x22U, 0x33U); /* other = {0x11, 0x33, 0x22}, res=6 */
    mock_push_screen_cmd(SCREEN_CMD_SPECIAL_A1, 0U, 0U, 0U);        /* other = {0xFE, 0x91, 0x00}, res=0 */
    mock_push_screen_cmd(SCREEN_CMD_BUTTON, 0U, 1U, 0U);            /* latched NoResButton[0] = 1 */
    mock_push_screen_cmd(SCREEN_CMD_SPEED_SLIDE, 85U, 0U, 0U);
    mock_push_screen_cmd(SCREEN_CMD_LIFT_SLIDER, 10U, 0U, 0U);

    for (t = 1U; t <= 120U; t++)
    {
        remote_app_step(&app, t);
    }

    assert(g_env.wireless_frame_cnt == 6U);

    /* Frame 0 (20ms): key 4 + NoRes[0]=1 */
    assert(g_env.wireless_frames[0][9] == (0x80U | 85U));
    assert(g_env.wireless_frames[0][10] == 0x14U);
    assert(g_env.wireless_frames[0][14] == (0x80U | 10U));

    /* Frame 1 (40ms): key 5 */
    assert(g_env.wireless_frames[1][10] == 0x15U);

    /* Frame 2 (60ms): key 7 */
    assert(g_env.wireless_frames[2][10] == 0x17U);

    /* Frame 3 (80ms): 0xF0 atomic ResButton=6 + other_data={0x11, 0x33, 0x22} */
    assert(g_env.wireless_frames[3][10] == 0x16U);
    assert(g_env.wireless_frames[3][11] == 0x11U);
    assert(g_env.wireless_frames[3][12] == 0x33U);
    assert(g_env.wireless_frames[3][13] == 0x22U);

    /* Frame 4 (100ms): 0xA1 atomic other_data={0xFE, 0x91, 0x00} */
    assert(g_env.wireless_frames[4][10] == 0x10U);
    assert(g_env.wireless_frames[4][11] == 0xFEU);
    assert(g_env.wireless_frames[4][12] == 0x91U);
    assert(g_env.wireless_frames[4][13] == 0x00U);

    /* Frame 5 (120ms): queue drained -> ResButton=0, other_data={0,0,0}, NoRes[0] still 1 */
    assert(g_env.wireless_frames[5][10] == 0x10U);
    assert(g_env.wireless_frames[5][11] == 0x00U);
    assert(g_env.wireless_frames[5][12] == 0x00U);
    assert(g_env.wireless_frames[5][13] == 0x00U);

    /* Invalid B2 > 100 must be ignored */
    mock_push_screen_cmd(SCREEN_CMD_SPEED_SLIDE, 150U, 0U, 0U);
    for (t = 121U; t <= 140U; t++)
    {
        remote_app_step(&app, t);
    }
    assert(g_env.wireless_frames[6][9] == (0x80U | 85U));
}

static void test_calibration_safety_and_flash_persistence(void)
{
    remote_app_t app;
    uint32_t t;

    mock_reset();
    mock_set_adc_uniform(300U, 300U, 300U, 300U);
    remote_app_init(&app, &k_mock_hal, 0U);

    /* Enter calibration page (page=2) and latch NoResButton[0]=1 beforehand */
    mock_push_screen_cmd(SCREEN_CMD_BUTTON, 0U, 1U, 0U);
    mock_push_screen_cmd(SCREEN_CMD_PAGE, REMOTE_PAGE_CALIBRATION, 0U, 0U);
    for (t = 1U; t <= 20U; t++)
    {
        remote_app_step(&app, t);
    }

    /* Step 1: start calibration range recording (0x90 0x01) */
    mock_push_screen_cmd(SCREEN_CMD_CAL, 0x01U, 0U, 0U);
    remote_app_step(&app, 21U);
    assert(app.joy.cal_step == 2U);

    /* Sweep sticks to extremes while on page 2; wireless TX MUST stay neutral 5000 & zero buttons! */
    mock_set_adc_uniform(50U, 50U, 50U, 50U);
    for (t = 22U; t <= 60U; t++)
    {
        remote_app_step(&app, t);
    }
    mock_set_adc_uniform(550U, 550U, 550U, 550U);
    for (t = 61U; t <= 100U; t++)
    {
        remote_app_step(&app, t);
    }

    /* Every wireless frame sent during calibration must have neutral 5000 (0x13 0x88) and byte[10]=0 */
    assert(g_env.wireless_frame_cnt >= 4U);
    {
        size_t f;
        for (f = 0U; f < g_env.wireless_frame_cnt; f++)
        {
            assert(g_env.wireless_frames[f][1] == 0x13U && g_env.wireless_frames[f][2] == 0x88U);
            assert(g_env.wireless_frames[f][3] == 0x13U && g_env.wireless_frames[f][4] == 0x88U);
            assert(g_env.wireless_frames[f][5] == 0x13U && g_env.wireless_frames[f][6] == 0x88U);
            assert(g_env.wireless_frames[f][7] == 0x13U && g_env.wireless_frames[f][8] == 0x88U);
            assert(g_env.wireless_frames[f][10] == 0x00U);
        }
    }

    /* Save calibration (0x90 0x02) */
    mock_push_screen_cmd(SCREEN_CMD_CAL, 0x02U, 0U, 0U);
    remote_app_step(&app, 101U);
    assert(app.joy.cal_step == 1U);
    assert(g_env.flash_write_cnt == 1U);
    assert(app.flash_save_ok_cnt == 1U);
    assert(app.joy.axes[REMOTE_AXIS_LX].cal.mid == 300U);
    assert(app.joy.axes[REMOTE_AXIS_LX].cal.min <= 60U);
    assert(app.joy.axes[REMOTE_AXIS_LX].cal.max >= 540U);

    /* Reboot app against the same Flash page -> must restore saved calibration */
    {
        remote_app_t rebooted;
        remote_app_init(&rebooted, &k_mock_hal, 0U);
        assert(rebooted.joy.axes[REMOTE_AXIS_LX].cal.mid == 300U);
        assert(rebooted.joy.axes[REMOTE_AXIS_LX].cal.min == app.joy.axes[REMOTE_AXIS_LX].cal.min);
        assert(rebooted.joy.axes[REMOTE_AXIS_LX].cal.max == app.joy.axes[REMOTE_AXIS_LX].cal.max);
    }

    /* Corrupt 1 byte in Flash -> reboot must fall back to defaults (25/290/556) */
    g_env.flash_page.habits ^= 0x01U;
    {
        remote_app_t corrupted;
        remote_app_init(&corrupted, &k_mock_hal, 0U);
        assert(corrupted.joy.axes[REMOTE_AXIS_LX].cal.min == REMOTE_JOY_DEFAULT_MIN);
        assert(corrupted.joy.axes[REMOTE_AXIS_LX].cal.mid == REMOTE_JOY_DEFAULT_MID);
        assert(corrupted.joy.axes[REMOTE_AXIS_LX].cal.max == REMOTE_JOY_DEFAULT_MAX);
    }

    /* Attempt invalid save (no stick movement) -> must be rejected */
    mock_push_screen_cmd(SCREEN_CMD_CAL, 0x01U, 0U, 0U);
    remote_app_step(&app, 102U);
    mock_push_screen_cmd(SCREEN_CMD_CAL, 0x02U, 0U, 0U);
    remote_app_step(&app, 103U);
    assert(g_env.flash_write_cnt == 1U); /* unchanged */
}

static void test_hmi_formatting_and_dirty_refresh(void)
{
    remote_app_t app;
    screen_view_t bad_view;
    char buf[REMOTE_TJC_TX_BUF_SIZE];
    uint32_t t;

    /* Invalid cal_step returns 0 safely (no uninitialized stack read) */
    memset(&bad_view, 0, sizeof(bad_view));
    bad_view.page = REMOTE_PAGE_CALIBRATION;
    bad_view.cal_step = 9U;
    assert(screen_format_tjc(&bad_view, buf, sizeof(buf)) == 0U);

    mock_reset();
    mock_set_adc_uniform(290U, 290U, 290U, 290U);
    remote_app_init(&app, &k_mock_hal, 0U);
    mock_push_screen_cmd(SCREEN_CMD_PAGE, REMOTE_PAGE_MAIN, 0U, 0U);

    /* At t=50ms -> immediate refresh due to page change */
    for (t = 1U; t <= 150U; t++)
    {
        remote_app_step(&app, t);
    }
    assert(g_env.hmi_frame_cnt == 1U);
    assert(strstr(g_env.hmi_frames[0], "yaokon.j0.val=50") != NULL);

    /* Still stationary at t=250ms -> 200ms keepalive fires once */
    for (t = 151U; t <= 250U; t++)
    {
        remote_app_step(&app, t);
    }
    assert(g_env.hmi_frame_cnt == 2U);
}

static void test_estop_priority_burst_and_safety(void)
{
    remote_app_t app;
    uint32_t t;
    size_t i;

    /* Case 1: Full event queue + pump on + sticks pushed -> E-Stop preempts & sends immediately + 5-frame burst */
    mock_reset();
    mock_set_adc_uniform(556U, 556U, 25U, 25U);
    remote_app_init(&app, &k_mock_hal, 0U);

    mock_push_screen_cmd(SCREEN_CMD_SPEED_SLIDE, 80U, 0U, 0U);
    mock_push_screen_cmd(SCREEN_CMD_BUTTON, 0U, 1U, 0U); /* Pump bit on */
    /* Fill entire 8-slot normal event queue */
    for (i = 0U; i < REMOTE_EVENT_QUEUE_CAP; i++)
    {
        mock_push_screen_cmd(SCREEN_CMD_BUTTON, 0x0BU, 0U, 0U);
    }
    for (t = 1U; t <= 10U; t++)
    {
        remote_app_step(&app, t);
    }
    assert(app.event_q.count == REMOTE_EVENT_QUEUE_CAP);
    assert(g_env.wireless_frame_cnt == 0U); /* 20ms periodic tick has not fired yet */

    /* Exact screen E-Stop frame: AE AA B0 0E 00 00 00 00 FF FE at t=11ms */
    {
        const uint8_t estop_raw[10] = {0xAEU, 0xAAU, 0xB0U, 0x0EU, 0x00U, 0x00U, 0x00U, 0x00U, 0xFFU, 0xFEU};
        mock_push_screen_bytes(estop_raw, sizeof(estop_raw));
    }
    remote_app_step(&app, 11U);

    /* Must have cleared normal queue and sent E-Stop frame #1 IMMEDIATELY at t=11ms */
    assert(app.event_q.count == 0U);
    assert(app.estop_trigger_cnt == 1U);
    assert(g_env.wireless_frame_cnt == 1U);
    assert(app.estop_burst_remaining == (REMOTE_ESTOP_BURST_FRAMES - 1U));

    /* Advance to t=111ms -> sends remaining 4 E-Stop frames (t=31,51,71,91) + 1 normal frame (t=111) */
    for (t = 12U; t <= 111U; t++)
    {
        remote_app_step(&app, t);
    }
    assert(g_env.wireless_frame_cnt == 6U);

    /* Frames 0..4: all 5 must be E-Stop with neutral 5000 sticks, byte[10]=0x0E (pump bit cleared), valid CRC */
    for (i = 0U; i < REMOTE_ESTOP_BURST_FRAMES; i++)
    {
        const uint8_t *f = g_env.wireless_frames[i];
        assert(f[0] == 0xAEU);
        assert(f[1] == 0x13U && f[2] == 0x88U);
        assert(f[3] == 0x13U && f[4] == 0x88U);
        assert(f[5] == 0x13U && f[6] == 0x88U);
        assert(f[7] == 0x13U && f[8] == 0x88U);
        assert(f[9] == (0x80U | 80U)); /* Local speed setting preserved */
        assert(f[10] == REMOTE_BTN_ESTOP);
        assert(f[11] == 0x00U && f[12] == 0x00U && f[13] == 0x00U);
        assert(f[15] == Remote_CRC8(f, 15U));
        assert(f[16] == 0xFFU && f[17] == 0xFEU);
    }

    /* Frame 5 (t=111ms): burst done, returns to normal frame with speed still 80% and res_btn=0 */
    assert(g_env.wireless_frames[5][9] == (0x80U | 80U));
    assert((g_env.wireless_frames[5][10] & 0x0FU) == 0x00U);

    /* Case 2: E-Stop works even on calibration page (page==2) and retries cleanly if UART TX DMA is busy */
    mock_reset();
    mock_set_adc_uniform(556U, 556U, 25U, 25U);
    remote_app_init(&app, &k_mock_hal, 0U);
    mock_push_screen_cmd(SCREEN_CMD_PAGE, REMOTE_PAGE_CALIBRATION, 0U, 0U);
    remote_app_step(&app, 1U);
    assert(app.page == REMOTE_PAGE_CALIBRATION);

    g_env.wireless_tx_ready = false; /* Simulate DMA TX busy when E-Stop arrives */
    mock_push_screen_cmd(SCREEN_CMD_BUTTON, REMOTE_BTN_ESTOP, 0U, 0U);
    remote_app_step(&app, 2U);
    assert(g_env.wireless_frame_cnt == 0U);
    assert(app.estop_immediate_pending);
    assert(app.estop_burst_remaining == REMOTE_ESTOP_BURST_FRAMES);
    assert(app.wireless_tx_busy_cnt == 0U);

    /* Next millisecond DMA finishes -> E-Stop #1 goes out immediately */
    g_env.wireless_tx_ready = true;
    remote_app_step(&app, 3U);
    assert(g_env.wireless_frame_cnt == 1U);
    assert(!app.estop_immediate_pending);
    assert(g_env.wireless_frames[0][10] == REMOTE_BTN_ESTOP);
    assert(g_env.wireless_frames[0][15] == Remote_CRC8(g_env.wireless_frames[0], 15U));
}

static void test_keil_debug_calibration(void)
{
    remote_app_t app;
    uint32_t t;

    mock_reset();
    mock_set_adc_uniform(295U, 285U, 300U, 290U);
    remote_app_init(&app, &k_mock_hal, 0U);
    mock_push_screen_cmd(SCREEN_CMD_PAGE, REMOTE_PAGE_MAIN, 0U, 0U);
    for (t = 1U; t <= 15U; t++)
    {
        remote_app_step(&app, t);
    }
    assert(app.page == REMOTE_PAGE_MAIN);

    /* 1. Start Keil calibration: enters page 2, captures mid, locks wireless to neutral 5000 */
    remote_app_debug_cal_cmd(&app, 1U);
    assert(app.page == REMOTE_PAGE_CALIBRATION);
    assert(app.joy.cal_step == 2U);

    mock_set_adc_uniform(40U, 35U, 45U, 50U);
    for (t = 16U; t <= 55U; t++)
    {
        remote_app_step(&app, t);
    }
    mock_set_adc_uniform(540U, 545U, 550U, 535U);
    for (t = 56U; t <= 95U; t++)
    {
        remote_app_step(&app, t);
    }
    assert(g_env.wireless_frame_cnt >= 4U);
    assert(g_env.wireless_frames[0][1] == 0x13U && g_env.wireless_frames[0][2] == 0x88U);

    /* 2. Save via Keil command 2: writes Flash and restores original page 1 */
    remote_app_debug_cal_cmd(&app, 2U);
    remote_app_step(&app, 96U);
    assert(app.page == REMOTE_PAGE_MAIN);
    assert(app.joy.cal_step == 1U);
    assert(app.flash_save_ok_cnt == 1U);
    assert(app.flash_save_err_cnt == 0U);
    assert(g_env.flash_write_cnt == 1U);
    assert(app.joy.axes[REMOTE_AXIS_LX].cal.mid == 295U);

    /* 3. Cancel via Keil command 3: restores page 1 without touching Flash */
    remote_app_debug_cal_cmd(&app, 1U);
    assert(app.page == REMOTE_PAGE_CALIBRATION);
    remote_app_debug_cal_cmd(&app, 3U);
    assert(app.page == REMOTE_PAGE_MAIN);
    assert(app.joy.cal_step == 1U);
    assert(g_env.flash_write_cnt == 1U);

    /* 4. Invalid save (unmoved stick) increments flash_save_err_cnt and restores page 1 */
    remote_app_debug_cal_cmd(&app, 1U);
    remote_app_debug_cal_cmd(&app, 2U);
    assert(app.page == REMOTE_PAGE_MAIN);
    assert(app.flash_save_err_cnt == 1U);
    assert(g_env.flash_write_cnt == 1U);
}

int main(void)
{
    test_wireless_frame_golden();
    test_joystick_deadzone_invert_and_guards();
    test_joystick_spike_and_dropout_rejection();
    test_screen_parser_resync_and_timeout();
    test_app_event_queue_and_no_swallow();
    test_calibration_safety_and_flash_persistence();
    test_hmi_formatting_and_dirty_refresh();
    test_estop_priority_burst_and_safety();
    test_keil_debug_calibration();

    printf("ALL 9 REMOTE UNIT TEST SUITES PASSED!\n");
    return 0;
}
