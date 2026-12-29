#define SEQUENCE_TEST_MAIN Legacy_Sequence_Main
#include "test_sequence.c"
int main(void)
{
    int32_t start;
    Home(); StartAndReach(1u);
    start = lift_f.encoder;
    Lift_JogSet(1); Cycle(1200u);
    assert(lift_state == LIFT_HOLDING && lift_target_encoder > start && lift_jog_active == 1u);
    assert(lift_target_encoder - start <= LIFT_COUNTS_PER_TURN / 2);
    for (uint32_t t = 1201u; t < 2200u; t++)
    {
        Cycle(t);
        assert(lift_output <= LIFT_JOG_CURRENT && lift_output >= -LIFT_JOG_CURRENT);
    }
    assert(lift_output > 4000); /* Low-speed loaded output exceeds old ~940 proportional command. */
    assert(lift_target_encoder - start <= LIFT_COUNTS_PER_TURN / 2); /* No queued travel while blocked. */
    lift_f.encoder += 100;
    Lift_JogSet(0); Cycle(2200u);
    assert(lift_target_encoder == lift_f.encoder && lift_jog_active == 0u);
    Cycle(2201u); assert(lift_target_encoder == lift_f.encoder);
    Lift_JogSet(-1); Cycle(2210u);
    assert(lift_target_encoder < lift_f.encoder);
    Lift_JogSet(0); Cycle(2220u);
    assert(lift_target_encoder == lift_f.encoder);
    /* Jog also works with the gripper clamped. */
    Gripper_RequestClamp(); Cycle(2230u);
    Lift_JogSet(1); Cycle(2240u);
    assert(gripper_state == GRIP_CLOSING && lift_target_encoder > lift_f.encoder);
    Gripper_RequestOpen(); Cycle(2250u);
    assert(lift_state == LIFT_HOMING && grab_state == GRAB_RETURNING);
    Lift_JogSet(1); Cycle(2251u);
    assert(lift_state == LIFT_HOMING); /* Jog cannot interrupt bottom homing. */
    /* Bottom and top software bounds. */
    Home(); Lift_JogSet(-1); Cycle(610u);
    assert(lift_target_encoder == lift_home_encoder);
    lift_f.encoder = lift_home_encoder - LIFT_HOME_DIRECTION * Lift_OutputTurnsToCounts(LIFT_BALL_TURNS);
    Lift_JogSet(1); Cycle(611u);
    assert(lift_target_encoder == lift_f.encoder);
    /* Motor direction reversal still maps "up" away from the bottom. */
    puts("Lift slider jog tests passed");
    return 0;
}
