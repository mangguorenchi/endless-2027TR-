#define main Legacy_Lift_Test_Main
#include "test_lift.c"
#undef main

static Gripper_Feedback_t grip_f, lift_f;
static void Cycle(uint32_t t)
{
    grip_f.frames++; lift_f.frames++;
    grip_f.last_tick = lift_f.last_tick = t;
    GripperLift_Update(t, &grip_f, &lift_f);
}
static void Home(void)
{
    Gripper_Init(0u);
    grip_f = (Gripper_Feedback_t){0};
    lift_f = (Gripper_Feedback_t){0};
    grip_f.current = -GRIP_DIRECTION * GRIP_OPEN_CURRENT;
    lift_f.current = LIFT_HOME_DIRECTION * LIFT_HOME_CURRENT;
    lift_f.encoder = 300;
    for (uint32_t t = 0u; t <= 600u; t++) { Cycle(t); }
    assert(gripper_state == GRIP_OPENED && lift_state == LIFT_HOMED);
    assert(lift_home_encoder == 300 && lift_output == 0);
    grip_f.current = lift_f.current = 0;
}
static void StartAndReach(uint8_t ball)
{
    if (ball) { Gripper_RequestBall(); } else { Gripper_RequestClose(); }
    Cycle(610u);
    assert(grab_state == GRAB_LIFTING && gripper_state == GRIP_OPENED);
    assert(lift_target_encoder == 300 - LIFT_HOME_DIRECTION *
        (ball ? 753795 : 314625)); /* 输出轴 5 圈减转子 4 圈 / 输出轴 2 圈。 */
    Cycle(611u);
    assert(lift_output * (-LIFT_HOME_DIRECTION) > 0);
    /* Duplicate command does not change the target or restart timing. */
    Gripper_RequestClose(); Cycle(620u);
    assert(lift_move_tick == 610u);
    lift_f.encoder = lift_target_encoder;
    for (uint32_t t = 700u; t <= 1110u; t++) { Cycle(t); }
    assert(lift_state == LIFT_HOLDING && grab_state == GRAB_HOLDING);
    assert(gripper_state == GRIP_OPENED);
}
#ifndef SEQUENCE_TEST_MAIN
#define SEQUENCE_TEST_MAIN main
#endif
int SEQUENCE_TEST_MAIN(void)
{
    Home(); StartAndReach(1u);
    /* Hold correction remains active with the gripper open. */
    lift_f.encoder = lift_target_encoder + LIFT_COUNTS_PER_TURN;
    for (uint32_t t = 1111u; t < 1300u; t++) { Cycle(t); }
    assert(lift_output < 0 && gripper_state == GRIP_OPENED);
    Gripper_RequestOpen(); Cycle(4010u);
    assert(gripper_state == GRIP_OPENED && lift_state == LIFT_HOMING);
    assert(grab_state == GRAB_RETURNING && grip_request == 0u);
    grip_f.current = -GRIP_DIRECTION * GRIP_OPEN_CURRENT;
    lift_f.current = LIFT_HOME_DIRECTION * LIFT_HOME_CURRENT;
    lift_f.encoder = 350;
    for (uint32_t t = 4011u; t < 4610u; t++) { Cycle(t); }
    assert(grab_state == GRAB_IDLE && lift_home_encoder == 350);
    assert(lift_output == 0 && gripper_output == 0);

    Home(); StartAndReach(0u);
    assert(lift_target_encoder == 300 - LIFT_HOME_DIRECTION * 314625);
    Gripper_RequestOpen(); Cycle(1200u);
    assert(grab_state == GRAB_RETURNING && lift_state == LIFT_HOMING && grip_request == 0u);
    grip_f.current = -GRIP_DIRECTION * GRIP_OPEN_CURRENT;
    lift_f.current = LIFT_HOME_DIRECTION * LIFT_HOME_CURRENT;
    for (uint32_t t = 1201u; t < 4500u; t++) { Cycle(t); }
    assert(gripper_state == GRIP_OPENED && grab_state == GRAB_IDLE);

    Home(); StartAndReach(1u);
    grip_f.last_tick = 1301u; /* Lift goes stale while holding. */
    GripperLift_Update(1301u, &grip_f, &lift_f);
    assert(grab_state == GRAB_FAULT && lift_fault == 2u && lift_output == 0);
    assert(gripper_output == 0 && grip_request == 0u);
    Cycle(5000u);
    assert(gripper_state == GRIP_FAULT && lift_state == LIFT_FAULT);

    /* Stopping short never changes the commanded height or closes the gripper. */
    Home(); Gripper_RequestBall(); Cycle(610u);
    int32_t original_target = lift_target_encoder;
    lift_f.encoder += LIFT_COUNTS_PER_TURN;
    for (uint32_t t = 611u; t <= 1500u; t++) { Cycle(t); }
    assert(grab_state == GRAB_LIFTING && lift_state == LIFT_RAISING);
    assert(lift_target_encoder == original_target && gripper_state == GRIP_OPENED);
    /* Low rpm with continued encoder travel is not stationary. */
    Home(); Gripper_RequestClose(); Cycle(610u);
    for (uint32_t t = 611u; t < 1500u; t++)
    { lift_f.encoder += 2; Cycle(t); }
    assert(grab_state == GRAB_LIFTING && gripper_state == GRIP_OPENED);
    /* Open cancels the positioning motion. */
    Gripper_RequestOpen(); Cycle(1500u);
    assert(grab_state == GRAB_RETURNING && gripper_state == GRIP_OPENED);
    Home(); Gripper_RequestClose(); Cycle(610u);
    original_target = lift_target_encoder;
    for (uint32_t t = 611u; t <= 60000u; t++) { Cycle(t); }
    assert(lift_fault == 0u && grab_state == GRAB_LIFTING && grip_request == 0u);
    assert(lift_target_encoder == original_target && lift_state == LIFT_RAISING);
    assert(lift_output * (-LIFT_HOME_DIRECTION) > 0);
    lift_f.encoder = original_target;
    for (uint32_t t = 60001u; t <= 60300u; t++) { Cycle(t); }
    assert(lift_state == LIFT_HOLDING && grab_state == GRAB_HOLDING);
    for (uint32_t t = 60301u; t <= 90000u; t++) { Cycle(t); }
    assert(lift_fault == 0u && lift_target_encoder == original_target && gripper_state == GRIP_OPENED);
    Gripper_RequestOpen(); Cycle(90001u);
    assert(lift_state == LIFT_HOMING && grab_state == GRAB_RETURNING);
    Home(); StartAndReach(1u);
    for (uint32_t t = 1111u; t < 6000u; t++) { Cycle(t); }
    assert(gripper_state == GRIP_OPENED && grip_request == 0u && grab_state == GRAB_HOLDING);
    Gripper_RequestClose(); Cycle(6000u);
    assert(lift_state == LIFT_RAISING && lift_target_encoder == 300 - LIFT_HOME_DIRECTION * 314625);
    assert(gripper_state == GRIP_OPENED);
    /* 0F closes independently while retaining the raised holding target. */
    Home(); StartAndReach(1u);
    original_target = lift_target_encoder;
    Gripper_RequestClamp(); Cycle(1200u);
    assert(gripper_state == GRIP_CLOSING && grab_state == GRAB_CLAMPING);
    assert(lift_state == LIFT_HOLDING && lift_target_encoder == original_target);
    Cycle(1201u);
    assert(gripper_output * GRIP_DIRECTION > 0);
    uint32_t closing_tick = move_tick;
    Gripper_RequestClamp(); Cycle(1210u);
    assert(move_tick == closing_tick && lift_target_encoder == original_target);
    Gripper_RequestOpen(); Cycle(1220u);
    assert(gripper_state == GRIP_OPENING && lift_state == LIFT_HOMING);
    /* Faults remain latched even if a clamp command arrives. */
    grip_f.last_tick = 1400u;
    GripperLift_Update(1400u, &grip_f, &lift_f);
    Gripper_RequestClamp(); Cycle(1401u);
    assert(gripper_state == GRIP_FAULT && gripper_output == 0);
    /* No homing reference means no raising, even with a request. */
    Gripper_Init(0u);
    Gripper_RequestBall(); Cycle(1u);
    assert(lift_state == LIFT_HOMING && grab_state == GRAB_IDLE);
    puts("Gripper/lift sequence tests passed");
    return 0;
}
