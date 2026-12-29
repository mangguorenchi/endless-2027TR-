#define main Legacy_Test_Main
#include "test_dm4310.c"
#undef main

int main(void)
{
    float goal;
    Suction_Init();
    now = 10u;
    Suction_RequestRemoteAction(0x0au);
    assert(motor3_pending_steps == 0);
    /* Existing two-axis homing gates the new axis; motor 3 captures its position. */
    manual_home_done[0] = manual_home_done[1] = 1u;
    for (uint8_t i = 0u; i < DM_MOTOR_NUM; i++)
    {
        dm4310_motor[i].feedback.initialized = 1u;
        dm4310_motor[i].feedback.status = (i == 2u) ? 0u : 1u;
        dm4310_motor[i].feedback.last_rx_tick = 7000u;
        dm4310_motor[i].feedback.pos_rad = (i == 2u) ? 0.4f : 0.0f;
    }
    Manual_Update(0u);
    Manual_Update(7000u);
    assert(suction_armed == 1u && manual_captured[2] == 1u);
    assert(target_rad[2] == 0.4f && sent_header.Identifier == 0x103u && sent_data[7] == 0xfcu);
    dm4310_motor[2].feedback.status = 1u;
    now = 7010u; Manual_Update(now);
    assert(manual_enabled[2] == 1u && target_rad[2] == 0.4f);
    now = 7020u;
    Suction_RequestRemoteAction(0x0au); Manual_Update(now);
    assert(fabsf(target_rad[2] - (-1.1f)) < 0.0001f);
    now = 7030u;
    Suction_RequestRemoteAction(0x0au); Manual_Update(now);
    assert(fabsf(target_rad[2] - (-2.6f)) < 0.0001f);
    now = 7040u;
    Suction_RequestRemoteAction(0x09u); Manual_Update(now);
    assert(fabsf(target_rad[2] - (-1.1f)) < 0.0001f);
    /* No new click: continue holding; two distinct clicks between task cycles accumulate. */
    Manual_Update(7050u);
    assert(fabsf(target_rad[2] - (-1.1f)) < 0.0001f);
    now = 7060u;
    Suction_RequestRemoteAction(0x0au); Suction_RequestRemoteAction(0x0au);
    Manual_Update(now);
    assert(fabsf(target_rad[2] - (-4.1f)) < 0.0001f);
    memcpy(&goal, sent_data, 4);
    assert(goal == target_rad[2] && sent_header.Identifier == 0x103u);
    assert(target_rad[0] == 0.0f && target_rad[1] == 0.0f);
    Suction_RequestRemoteAction(0x01u); Suction_RequestRemoteAction(0x02u);
    assert(motor3_pending_steps == 0);
    target_rad[2] = -12.0f;
    now = 7070u; Suction_RequestRemoteAction(0x0au); Manual_Update(now);
    assert(target_rad[2] == -12.0f); /* Reject outside protocol range. */
    now = 7080u; Suction_RequestRemoteAction(0x09u);
    for (uint8_t i = 0u; i < DM_MOTOR_NUM; i++)
    { dm4310_motor[i].feedback.last_rx_tick = 7200u; }
    Manual_Update(7200u);
    assert(target_rad[2] == -12.0f); /* Expired click is discarded. */
    now = 7210u; Suction_RequestRemoteAction(0x09u); Manual_Update(now);
    assert(target_rad[2] == -10.5f);
    for (uint8_t i = 0u; i < 2u; i++)
    { dm4310_motor[i].feedback.last_rx_tick = 7501u; }
    Manual_Update(7501u);
    assert(suction_fault[2] == 1u && sent_data[7] == 0xfdu);
    now = 7510u; Suction_RequestRemoteAction(0x0au);
    assert(motor3_pending_steps == 0);
    Suction_Init();
    suction_armed = 1u;
    manual_enabled[2] = 1u;
    dm4310_motor[2].feedback.initialized = 1u;
    dm4310_motor[2].feedback.status = 1u;
    dm4310_motor[2].feedback.last_rx_tick = 8000u;
    Manual_AxisUpdate(2u, 8000u);
    now = 8010u; Suction_RequestRemoteAction(0x0au);
    Manual_AxisUpdate(2u, now);
    assert(target_rad[2] == -1.5f);
    dm4310_motor[2].feedback.last_rx_tick = now + SUCTION_SINGLE_TIMEOUT_MS + 1u;
    Manual_AxisUpdate(2u, now + SUCTION_SINGLE_TIMEOUT_MS + 1u);
    assert(suction_fault[2] == 1u && sent_data[7] == 0xfdu);
    Suction_Init();
    dm4310_motor[2].feedback.initialized = 1u;
    dm4310_motor[2].feedback.last_rx_tick = 100u;
    free_level = 0u;
    Manual_AxisUpdate(2u, 100u);
    assert(suction_fault[2] == 1u);
    puts("Motor 3 relative action tests passed");
    return 0;
}
