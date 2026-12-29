#include "screen_proto.h"
#include <stdio.h>
#include <string.h>

void screen_parser_init(screen_parser_t *parser)
{
    if (parser == NULL)
    {
        return;
    }
    memset(parser, 0, sizeof(*parser));
}

static void screen_parser_resync(screen_parser_t *parser, uint8_t byte)
{
    parser->rx_err_cnt++;
    if (byte == 0xAEU)
    {
        parser->buf[0] = 0xAEU;
        parser->pos = 1U;
    }
    else
    {
        parser->pos = 0U;
    }
}

bool screen_parser_feed(screen_parser_t *parser,
                        uint8_t byte,
                        uint32_t now_ms,
                        screen_cmd_t *out_cmd)
{
    if (parser == NULL || out_cmd == NULL)
    {
        return false;
    }

    if (parser->pos > 0U &&
        (uint32_t)(now_ms - parser->last_byte_ms) > REMOTE_SCREEN_RX_TIMEOUT_MS)
    {
        parser->pos = 0U;
        parser->rx_timeout_cnt++;
    }
    parser->last_byte_ms = now_ms;

    switch (parser->pos)
    {
        case 0U:
            if (byte == 0xAEU)
            {
                parser->buf[0] = byte;
                parser->pos = 1U;
            }
            return false;

        case 1U:
            if (byte == 0xAAU)
            {
                parser->buf[1] = byte;
                parser->pos = 2U;
            }
            else
            {
                screen_parser_resync(parser, byte);
            }
            return false;

        case 8U:
            if (byte == 0xFFU)
            {
                parser->buf[8] = byte;
                parser->pos = 9U;
            }
            else
            {
                screen_parser_resync(parser, byte);
            }
            return false;

        case 9U:
            if (byte == 0xFEU)
            {
                parser->buf[9] = byte;
                parser->pos = 0U;
                parser->rx_ok_cnt++;
                out_cmd->cmd = parser->buf[2];
                memcpy(out_cmd->payload, &parser->buf[3], 5U);
                return true;
            }
            else
            {
                screen_parser_resync(parser, byte);
            }
            return false;

        default:
            if (parser->pos < REMOTE_SCREEN_RX_FRAME_LEN)
            {
                parser->buf[parser->pos] = byte;
                parser->pos++;
            }
            else
            {
                parser->pos = 0U;
            }
            return false;
    }
}

uint16_t screen_format_tjc(const screen_view_t *view, char *out_buf, size_t out_cap)
{
    int written = 0;

    if (view == NULL || out_buf == NULL || out_cap == 0U)
    {
        return 0U;
    }

    switch (view->page)
    {
        case REMOTE_PAGE_DEBUG:
            written = snprintf(out_buf,
                               out_cap,
                               "Lx:%u  Ly:%u  Rx:%u  Ry:%u  \r\n",
                               (unsigned)view->joy_pct[REMOTE_AXIS_LX],
                               (unsigned)view->joy_pct[REMOTE_AXIS_LY],
                               (unsigned)view->joy_pct[REMOTE_AXIS_RX],
                               (unsigned)view->joy_pct[REMOTE_AXIS_RY]);
            break;

        case REMOTE_PAGE_MAIN:
            written = snprintf(out_buf,
                               out_cap,
                               "yaokon.j0.val=%u\xff\xff\xff"
                               "yaokon.j1.val=%u\xff\xff\xff"
                               "yaokon.j2.val=%u\xff\xff\xff"
                               "yaokon.j3.val=%u\xff\xff\xff",
                               (unsigned)view->joy_pct[REMOTE_AXIS_LX],
                               (unsigned)view->joy_pct[REMOTE_AXIS_LY],
                               (unsigned)view->joy_pct[REMOTE_AXIS_RX],
                               (unsigned)view->joy_pct[REMOTE_AXIS_RY]);
            break;

        case REMOTE_PAGE_CALIBRATION:
            if (view->cal_step == 1U)
            {
                written = snprintf(out_buf,
                                   out_cap,
                                   "jzym.n0.val=%u\xff\xff\xff"
                                   "jzym.n1.val=%u\xff\xff\xff"
                                   "jzym.n2.val=%u\xff\xff\xff"
                                   "jzym.n3.val=%u\xff\xff\xff",
                                   (unsigned)view->joy_raw[REMOTE_AXIS_LX],
                                   (unsigned)view->joy_raw[REMOTE_AXIS_LY],
                                   (unsigned)view->joy_raw[REMOTE_AXIS_RX],
                                   (unsigned)view->joy_raw[REMOTE_AXIS_RY]);
            }
            else if (view->cal_step == 2U)
            {
                written = snprintf(out_buf,
                                   out_cap,
                                   "jzym.n0.val=%u\xff\xff\xffjzym.n4.val=%u\xff\xff\xff"
                                   "jzym.n1.val=%u\xff\xff\xffjzym.n5.val=%u\xff\xff\xff"
                                   "jzym.n2.val=%u\xff\xff\xffjzym.n6.val=%u\xff\xff\xff"
                                   "jzym.n3.val=%u\xff\xff\xffjzym.n7.val=%u\xff\xff\xff",
                                   (unsigned)view->cal_min[REMOTE_AXIS_LX],
                                   (unsigned)view->cal_max[REMOTE_AXIS_LX],
                                   (unsigned)view->cal_min[REMOTE_AXIS_LY],
                                   (unsigned)view->cal_max[REMOTE_AXIS_LY],
                                   (unsigned)view->cal_min[REMOTE_AXIS_RX],
                                   (unsigned)view->cal_max[REMOTE_AXIS_RX],
                                   (unsigned)view->cal_min[REMOTE_AXIS_RY],
                                   (unsigned)view->cal_max[REMOTE_AXIS_RY]);
            }
            else
            {
                return 0U;
            }
            break;

        default:
            return 0U;
    }

    if (written <= 0 || (size_t)written >= out_cap)
    {
        return 0U;
    }
    return (uint16_t)written;
}
