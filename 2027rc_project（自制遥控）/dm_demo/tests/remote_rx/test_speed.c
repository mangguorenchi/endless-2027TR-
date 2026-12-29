#define main Pump_TestMain
#include "test_pump.c"
#undef main

/** @brief 发送一帧带独立升降和车速字段的数据，可模拟校验损坏。 */
static void Sliders(uint8_t lift, uint8_t speed, uint8_t corrupt)
{
    uint8_t frame[18] = {0xae};
    frame[14] = lift;
    frame[9] = speed;
    frame[15] = Remote_CRC8(frame, 15u);
    frame[16] = 0xff;
    frame[17] = 0xfe;
    frame[9] ^= corrupt;
    for (uint8_t i = 0u; i < sizeof(frame); i++)
    {
        Remote_UART_analysis(&Remote_Rx, frame[i]);
    }
}

/** @brief 验证两根滑块独立、边界值、默认值以及 CRC 保护车速字段。 */
int main(void)
{
    assert(Remote_Rx.chassis_speed_percent == REMOTE_CHASSIS_SPEED_DEFAULT);
    assert(Pump_TestMain() == 0);
    Sliders(0x80u | 100u, 0x80u | 25u, 0u);
    assert(Remote_Rx.lift_jog_percent == 100u);
    assert(Remote_Rx.chassis_speed_percent == 25u);
    Sliders(0x80u | 100u, 0x80u | 0u, 0u);
    assert(Remote_Rx.lift_jog_percent == 100u);
    assert(Remote_Rx.chassis_speed_percent == 0u);
    Sliders(0x80u | 0u, 0x80u | 100u, 0u);
    assert(Remote_Rx.lift_jog_percent == 0u);
    assert(Remote_Rx.chassis_speed_percent == 100u);
    Sliders(0x80u | 50u, 0x80u | 30u, 1u);
    assert(Remote_Rx.lift_jog_percent == 0u);
    assert(Remote_Rx.chassis_speed_percent == 100u);
    Sliders(0x80u | 50u, 0u, 0u);
    assert(Remote_Rx.lift_jog_percent == 50u);
    assert(Remote_Rx.chassis_speed_percent == REMOTE_CHASSIS_SPEED_DEFAULT);
    Sliders(0x80u | 100u, 0xffu, 0u);
    assert(Remote_Rx.lift_jog_percent == 100u);
    assert(Remote_Rx.chassis_speed_percent == REMOTE_CHASSIS_SPEED_DEFAULT);
    puts("Independent speed/lift slider and CRC tests passed");
    return 0;
}
