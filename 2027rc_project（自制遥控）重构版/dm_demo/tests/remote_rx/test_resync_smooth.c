#define main Pump_TestMain
#include "test_pump.c"
#undef main
#include <math.h>

static void BuildJoyFrame(uint8_t out[18], uint16_t lx, uint16_t ly, uint16_t rx, uint16_t ry, uint8_t speed)
{
    memset(out, 0, 18u);
    out[0] = 0xaeu;
    out[1] = (uint8_t)(lx >> 8); out[2] = (uint8_t)(lx & 0xffu);
    out[3] = (uint8_t)(ly >> 8); out[4] = (uint8_t)(ly & 0xffu);
    out[5] = (uint8_t)(rx >> 8); out[6] = (uint8_t)(rx & 0xffu);
    out[7] = (uint8_t)(ry >> 8); out[8] = (uint8_t)(ry & 0xffu);
    out[9] = (uint8_t)(0x80u | speed);
    out[10] = 0x00u;
    out[14] = (uint8_t)(0x80u | 50u);
    out[15] = Remote_CRC8(out, 15u);
    out[16] = 0xffu;
    out[17] = 0xfeu;
}

static void FeedBytes(const uint8_t *buf, size_t len)
{
    for (size_t i = 0u; i < len; i++)
    {
        Remote_UART_analysis(&Remote_Rx, buf[i]);
    }
}

int main(void)
{
    uint8_t frame[18];

    /* 1. Sliding-window 0xAE resync: stray 0xAE bytes right before a real frame must NOT lose the real frame */
    {
        const uint8_t noise1[] = {0xaeu};
        BuildJoyFrame(frame, 7500u, 5000u, 5000u, 5000u, 65u);
        Remote_Rx.Rx_Flag = 0u;
        FeedBytes(noise1, sizeof(noise1));
        FeedBytes(frame, sizeof(frame));
        assert(Remote_Rx.Rx_Flag == 1u);
        assert(Remote_Rx.chassis_speed_percent == 65u);
    }
    {
        /* Three stray 0xAE bytes + garbage before a valid frame */
        const uint8_t noise2[] = {0xaeu, 0x11u, 0xaeu, 0xaeu};
        BuildJoyFrame(frame, 5000u, 5000u, 5000u, 5000u, 90u);
        Remote_Rx.Rx_Flag = 0u;
        FeedBytes(noise2, sizeof(noise2));
        FeedBytes(frame, sizeof(frame));
        assert(Remote_Rx.Rx_Flag == 1u);
        assert(Remote_Rx.chassis_speed_percent == 90u);
    }

    /* 2. Smooth deadzone remapping (+-3%): zero inside +-3%, continuous just outside (no 10% step jump) */
    BuildJoyFrame(frame, 5000u, 5140u, 4860u, 5000u, 50u); /* 0%, +2.8%, -2.8% -> all inside +-3% */
    FeedBytes(frame, sizeof(frame));
    assert(Remote_Rx.Left_X == 0.0f);
    assert(Remote_Rx.Left_Y == 0.0f);
    assert(Remote_Rx.Right_X == 0.0f);

    /* +4.0% raw (5200) -> (4 - 3) / 97 * 100 = +1.03% (smooth, no sudden +10% jump!) */
    BuildJoyFrame(frame, 5200u, 4800u, 10000u, 0u, 50u);
    FeedBytes(frame, sizeof(frame));
    assert(Remote_Rx.Left_X > 0.5f && Remote_Rx.Left_X < 2.0f);
    assert(Remote_Rx.Left_Y < -0.5f && Remote_Rx.Left_Y > -2.0f);
    assert(fabsf(Remote_Rx.Right_X - 100.0f) < 0.01f);
    assert(fabsf(Remote_Rx.Right_Y + 100.0f) < 0.01f);

    puts("Remote RX sliding resync and smooth deadzone tests passed");
    return 0;
}
