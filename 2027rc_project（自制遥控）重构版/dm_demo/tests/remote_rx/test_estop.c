#define main Pump_TestMain
#include "test_pump.c"
#undef main

int main(void)
{
    Frame(0x10u);
    assert(pump == 1u && Remote_IsEmergencyStopped() == 0u);

    Remote_Rx.Rx_Arr_Cache[10] = 0x1eu; /* Stop byte with stale CRC. */
    Remote_RxArr_Analysis(&Remote_Rx);
    assert(pump == 1u && Remote_IsEmergencyStopped() == 0u);

    Frame(0x1eu); /* Stop takes precedence over the pump-on bit. */
    assert(pump == 0u && Remote_IsEmergencyStopped() != 0u);

    Remote_Rx.received_valid = 0u; /* Simulate restarting UART reception. */
    Frame(0x1fu); /* A normal frame with pump-on and clamp must not rearm. */
    assert(Remote_IsOnline() && Remote_IsEmergencyStopped() != 0u);
    assert(pump == 0u && clamp_requests == 0u);
    puts("Emergency-stop CRC, priority and rearm tests passed");
    return 0;
}
