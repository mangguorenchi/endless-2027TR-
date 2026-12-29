#include <assert.h>
#include <stdio.h>
#include "main.h"
#include "config.h"
#include "remote_Rx.h"
UART_HandleTypeDef huart10, huart2;
DMA_HandleTypeDef hdma_usart10_rx;
Remote_Rx_typedef Remote_Rx;
static uint32_t tick, primask, starts, aborts, parsed, aborts_before;
static HAL_StatusTypeDef start_result = HAL_OK, abort_result = HAL_OK;
uint32_t HAL_GetTick(void) { return tick; }
uint32_t __get_PRIMASK(void) { return primask; }
void __disable_irq(void) { primask = 1u; }
void __set_PRIMASK(uint32_t state) { primask = state; }
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *h, uint8_t *p, uint16_t n)
{ (void)h; (void)p; (void)n; starts++; return start_result; }
HAL_StatusTypeDef HAL_UART_AbortReceive_IT(UART_HandleTypeDef *h)
{ (void)h; aborts++; return abort_result; }
void Remote_UART_DMA_Init(Remote_Rx_typedef *r)
{ (void)HAL_UARTEx_ReceiveToIdle_DMA(&huart10, r->Rx_Arr, sizeof(r->Rx_Arr)); }
void Remote_UART_analysis(Remote_Rx_typedef *r, uint8_t b)
{ (void)b; parsed++; r->received_valid = 1u; r->last_rx_tick = tick; }
static int8_t jog_direction;
void Lift_JogSet(int8_t direction) { jog_direction = direction; }
uint8_t Remote_IsOnline(void)
{ return Remote_Rx.received_valid != 0u && (uint32_t)(tick - Remote_Rx.last_rx_tick) <= CHASSIS_REMOTE_TIMEOUT_MS; }
static uint8_t emergency_stopped;
uint8_t Remote_IsEmergencyStopped(void) { return emergency_stopped; }
void imu_modbus_rx_done(void) {}
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wattributes"
#include "../../app/usart_it.c"
#pragma GCC diagnostic pop
int main(void)
{
    Uart_Init();
    assert(starts == 1u);
    tick = 299u; Remote_RxService(); assert(aborts == 0u);
    tick = 300u; Remote_RxService();
    assert(aborts == 1u && remote_rx_recovering == 1u && primask == 0u);
    tick = 600u; Remote_RxService(); assert(aborts == 1u);
    huart10.RxEventType = HAL_UART_RXEVENT_IDLE;
    HAL_UARTEx_RxEventCallback(&huart10, 18u);
    assert(parsed == 0u); /* Recovery must not execute buffered old input. */
    HAL_UART_AbortReceiveCpltCallback(&huart10);
    assert(remote_rx_recovering == 0u && starts == 2u && Remote_Rx.received_valid == 0u);

    /* Circular DMA: normal IDLE increments read_pos without restarting DMA */
    tick = 610u; HAL_UARTEx_RxEventCallback(&huart10, 18u);
    assert(parsed == 18u && remote_last_rx_size == 18u && starts == 2u && Remote_Rx.received_valid == 1u);
    /* Second back-to-back frame in ring (pos 18..36) */
    tick = 630u; HAL_UARTEx_RxEventCallback(&huart10, 36u);
    assert(parsed == 36u && remote_last_rx_size == 18u && starts == 2u);
    /* Wraparound: jump near end (120), then TC at 128 -> duplicate IDLE at 128 ignored -> next IDLE at 10 */
    HAL_UARTEx_RxEventCallback(&huart10, 120u);
    assert(parsed == 120u && remote_last_rx_size == 84u);
    huart10.RxEventType = HAL_UART_RXEVENT_TC;
    HAL_UARTEx_RxEventCallback(&huart10, 128u);
    assert(parsed == 128u && remote_last_rx_size == 8u);
    huart10.RxEventType = HAL_UART_RXEVENT_IDLE;
    HAL_UARTEx_RxEventCallback(&huart10, 128u); /* Duplicate IDLE right after TC must consume 0 */
    assert(parsed == 128u && remote_last_rx_size == 0u);
    HAL_UARTEx_RxEventCallback(&huart10, 10u);
    assert(parsed == 138u && remote_last_rx_size == 10u);

    /* Within 300ms recover window -> no abort */
    tick = 900u; Remote_RxService(); assert(aborts == 1u);
    huart10.ErrorCode = 4u; start_result = HAL_BUSY;
    HAL_UART_ErrorCallback(&huart10);
    assert(remote_error_count == 1u && remote_last_error == 4u);
    /* 单次串口错误只丢半帧，不把遥控判离线：在线与否由 250 ms 超时决定。 */
    assert(remote_rx_start_status == HAL_BUSY && Remote_Rx.received_valid == 1u);
    tick = 930u; Remote_RxService(); assert(aborts == 2u);
    start_result = HAL_ERROR; HAL_UART_AbortReceiveCpltCallback(&huart10);
    tick = 1230u; Remote_RxService(); assert(aborts == 3u);
    start_result = HAL_OK; HAL_UART_AbortReceiveCpltCallback(&huart10);
    assert(Remote_Rx.received_valid == 0u && remote_rx_start_status == HAL_OK);
    tick = 1240u; HAL_UARTEx_RxEventCallback(&huart10, 18u);
    assert(Remote_Rx.last_rx_tick == tick && Remote_Rx.received_valid == 1u);
    tick = 1540u; abort_result = HAL_ERROR; Remote_RxService();
    assert(remote_rx_recovering == 0u && remote_rx_start_status == HAL_ERROR);
    tick = 1840u; abort_result = HAL_OK; Remote_RxService();
    assert(remote_rx_recovering == 1u);
    HAL_UART_AbortReceiveCpltCallback(&huart10);
    /* 分支二：线上一直有字节，但拼不出有效帧（空中丢字节造成错位）也要重启接收。 */
    aborts_before = aborts;
    tick = 3000u;
    Remote_Rx.received_valid = 1u;
    Remote_Rx.last_rx_tick = 2600u;   /* 有效帧已 400 ms 没更新 */
    remote_last_event_tick = 2900u;   /* 字节却在 100 ms 前刚来过 */
    remote_last_recover_tick = 2600u;
    Remote_RxService();
    assert(aborts == aborts_before + 1u && remote_rx_recovering == 1u);
    HAL_UART_AbortReceiveCpltCallback(&huart10);
    tick = 4000u;
    Remote_Rx.received_valid = 1u;
    Remote_Rx.last_rx_tick = remote_last_event_tick = tick;
    Remote_Rx.lift_jog_percent = 100u; Remote_RxService(); assert(jog_direction == 1);
    Remote_Rx.lift_jog_percent = 0u; Remote_RxService(); assert(jog_direction == -1);
    Remote_Rx.lift_jog_percent = 50u; Remote_RxService(); assert(jog_direction == 0);
    Remote_Rx.lift_jog_percent = 89u; Remote_RxService(); assert(jog_direction == 0);
    Remote_Rx.lift_jog_percent = 11u; Remote_RxService(); assert(jog_direction == 0);
    Remote_Rx.lift_jog_percent = 100u; Remote_RxService(); assert(jog_direction == 1);
    emergency_stopped = 1u;
    Remote_RxService(); assert(Remote_IsOnline() && jog_direction == 0);
    emergency_stopped = 0u;
    tick += 251u; Remote_RxService(); assert(jog_direction == 0);
    puts("Remote RX circular DMA, recovery and slider direction tests passed");
    return 0;
}
