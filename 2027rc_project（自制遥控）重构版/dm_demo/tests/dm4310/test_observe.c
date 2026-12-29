#define main Legacy_Main
#include "test_dm4310.c"
#undef main
int main(void)
{
    Suction_Init();
    Observe_Update(0u);
    Observe_Update(20000u);
    for (uint8_t i = 0u; i < DM_MOTOR_NUM; i++)
    {
        assert(dm4310_motor[i].tx_cnt == 2u);
        assert(suction_online[i] == 0u);
    }
    assert(sent_data[7] == 0xfdu && suction_armed == 0u);
    Suction_RequestRemoteAction(0x08u);
    assert(remote_action[1] == 0u);
    dm4310_motor[1].feedback.initialized = 1u;
    dm4310_motor[1].feedback.last_rx_tick = 20010u;
    dm4310_motor[1].feedback.pos_rad = 1.23f;
    Observe_Update(20010u);
    assert(suction_online[1] == 1u && dm4310_motor[1].feedback.pos_rad == 1.23f);
    puts("Angle observe mode tests passed");
    return 0;
}