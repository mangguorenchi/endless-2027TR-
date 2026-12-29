#ifndef SCREEN_PROTO_H
#define SCREEN_PROTO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "joystick.h"
#include "remote_config.h"

/* Screen command IDs (byte [2] of 10-byte frame: AE AA <cmd> d0 d1 d2 d3 d4 FF FE) */
#define SCREEN_CMD_PAGE        0xA0U
#define SCREEN_CMD_CAL         0x90U
#define SCREEN_CMD_BUTTON      0xB0U
#define SCREEN_CMD_LIFT_SLIDER 0xB1U
#define SCREEN_CMD_SPEED_SLIDE 0xB2U
#define SCREEN_CMD_RUN_POS     0xD0U
#define SCREEN_CMD_SPECIAL_A1  0xA1U
#define SCREEN_CMD_THROW_F0    0xF0U

typedef struct
{
    uint8_t cmd;
    uint8_t payload[5];
} screen_cmd_t;

typedef struct
{
    uint8_t buf[REMOTE_SCREEN_RX_FRAME_LEN];
    uint8_t pos;
    uint32_t last_byte_ms;
    uint32_t rx_ok_cnt;
    uint32_t rx_err_cnt;
    uint32_t rx_timeout_cnt;
} screen_parser_t;

typedef struct
{
    uint8_t page;
    uint8_t cal_step;
    uint8_t joy_pct[REMOTE_AXIS_COUNT];
    uint16_t joy_raw[REMOTE_AXIS_COUNT];
    uint16_t cal_min[REMOTE_AXIS_COUNT];
    uint16_t cal_max[REMOTE_AXIS_COUNT];
} screen_view_t;

void screen_parser_init(screen_parser_t *parser);
bool screen_parser_feed(screen_parser_t *parser,
                        uint8_t byte,
                        uint32_t now_ms,
                        screen_cmd_t *out_cmd);

/**
 * @brief Format TJC screen refresh command into caller-supplied buffer.
 * @return Number of bytes written (0 if current page/step needs no update).
 */
uint16_t screen_format_tjc(const screen_view_t *view, char *out_buf, size_t out_cap);

#endif /* SCREEN_PROTO_H */
