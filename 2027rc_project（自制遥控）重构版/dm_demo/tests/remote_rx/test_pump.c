#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "main.h"
#define SUCTION_H
void Suction_RequestRemoteAction(uint8_t action) { (void)action; }
void Gripper_RequestBall(void) {}
void Gripper_RequestClose(void) {}
static uint32_t clamp_requests;
void Gripper_RequestClamp(void) { clamp_requests++; }
void Gripper_RequestOpen(void) {}
UART_HandleTypeDef huart10, huart2;
DMA_HandleTypeDef hdma_usart10_rx;
volatile uint32_t remote_rx_start_status;
static uint8_t pump;
static uint32_t pump_writes;
void Board_PumpSet(uint8_t on) { pump = on; pump_writes++; }
uint32_t HAL_GetTick(void) { return 1000u; }
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *h, uint8_t *p, uint16_t n)
{ (void)h; (void)p; (void)n; return HAL_OK; }
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *h, uint8_t *p, uint16_t n)
{ (void)h; (void)p; (void)n; return HAL_OK; }
#include "../../app/remote_Rx.c"
static void Frame(uint8_t buttons)
{
    uint8_t frame[18] = {0xae};
    frame[9] = 0x80u | 50u;
    frame[10] = buttons;
    frame[15] = Remote_CRC8(frame, 15u);
    frame[16] = 0xff; frame[17] = 0xfe;
    for (uint8_t i = 0u; i < 18u; i++) { Remote_UART_analysis(&Remote_Rx, frame[i]); }
}
int main(void)
{
    Frame(0x00u); assert(pump == 0u);
    Frame(0x10u); assert(pump == 1u);
    Frame(0x10u); assert(pump == 1u); /* Repeated on is not a toggle. */
    Frame(0x1fu); assert(pump == 1u); /* Clamp does not clear pump. */
    Frame(0x00u); assert(pump == 0u);
    Frame(0x0bu); assert(pump == 0u);
    uint32_t writes = pump_writes;
    Remote_Rx.Rx_Arr_Cache[10] = 0x10u; /* Invalid CRC. */
    Remote_RxArr_Analysis(&Remote_Rx);
    assert(pump_writes == writes && pump == 0u);
    puts("Pump remote protocol tests passed");
    return 0;
}
