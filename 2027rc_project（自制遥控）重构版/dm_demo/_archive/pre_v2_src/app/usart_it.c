#include "usart.h"
#include "usart_it.h"
#include "remote_Rx.h"
#include "imu_modbus.h"
#include "gripper.h"
#include "config.h"
/* 调试计数器固定在 DTCM 起始处（0x20000000 起）：DTCM 是 CPU 直连内存，
 * 读写不受总线竞争影响，调试器读地址也稳定；这些变量都不参与 DMA，DMA 不可达 DTCM 无影响。
 * 地址固定后 Watch 窗口可以写死，不随代码量变化。
 * 注意：上电由启动代码清零，remote_rx_start_status 初值为 0，首次 arm 时由
 * Remote_UART_DMA_Init 写成 HAL_OK / HAL_ERROR。 */
#define DTCM_DEBUG(addr) __attribute__((at(addr)))
DTCM_DEBUG(0x20000000) volatile uint16_t remote_last_rx_size;
DTCM_DEBUG(0x20000004) volatile uint32_t remote_rx_start_status;
DTCM_DEBUG(0x20000008) volatile uint32_t remote_rx_event_count;
DTCM_DEBUG(0x2000000C) volatile uint32_t remote_error_count;
DTCM_DEBUG(0x20000010) volatile uint32_t remote_last_error;
/* 固件哨兵：Uart_Init 里写入 0x5A5A1234，读到这个值才说明板子里跑的是本次编译的固件。 */
DTCM_DEBUG(0x20000014) volatile uint32_t remote_fw_beacon;
volatile uint32_t remote_rx_recover_count;
static volatile uint32_t remote_last_event_tick;
static volatile uint8_t remote_rx_recovering;
static volatile uint16_t remote_rx_read_pos;
static uint32_t remote_last_recover_tick;

/* 必须大于 CHASSIS_REMOTE_TIMEOUT_MS（250 ms），避免在失联超时前误清 received_valid。 */
#define REMOTE_RX_RECOVER_MS 300u

static void Remote_RxStart(void)
{
    remote_rx_read_pos = 0u;
    remote_rx_start_status = HAL_UARTEx_ReceiveToIdle_DMA(&HANDLE_SERIAL,
        Remote_Rx.Rx_Arr, sizeof(Remote_Rx.Rx_Arr));
}

/** @brief 把串口屏滑块百分比换成抬升点动方向。
 * @note 阈值见 app/config.h：不低于 LIFT_JOG_PERCENT_UP 向上、不高于 LIFT_JOG_PERCENT_DOWN 向下，
 *       中间区间停止并保持原位置。遥控离线时必须停止点动，否则失联瞬间滑块停在
 *       极端位置会让抬升轴一直转。
 */
static void Remote_LiftJogService(void)
{
    uint8_t percent;
    if (Remote_IsOnline() == 0u || Remote_IsEmergencyStopped() != 0u)
    {
        Lift_JogSet(0);
        return;
    }
    percent = Remote_Rx.lift_jog_percent;
    if (percent >= LIFT_JOG_PERCENT_UP) { Lift_JogSet(1); }
    else if (percent <= LIFT_JOG_PERCENT_DOWN) { Lift_JogSet(-1); }
    else { Lift_JogSet(0); }
}

/** @brief 在底盘任务中定期检查接收停滞；异步终止旧接收，完成回调重新启动。
 * @note 短临界区避免与串口/DMA 回调同时操作 HAL；不在关中断期间阻塞等待。
 *       停滞有两条判据：一是线上 200 ms 一个字节都没有（断线或模块没发）；
 *       二是曾经收到有效帧后 200 ms 拼不出有效帧，而字节照旧在来（帧结构被破坏，
 *       例如空中丢字节造成错位）。只盯"有没有字节"会漏掉第二种，表现为遥控时好时坏。
 *       清掉旧在线状态，必须收到新的校验有效帧才恢复控制。 */
void Remote_RxService(void)
{
    uint32_t now;
    uint32_t no_byte;
    uint32_t no_frame;
    uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    now = HAL_GetTick();
    no_byte = (uint32_t)(now - remote_last_event_tick);
    no_frame = (uint32_t)(now - Remote_Rx.last_rx_tick);
    if (remote_rx_recovering == 0u &&
        (uint32_t)(now - remote_last_recover_tick) >= REMOTE_RX_RECOVER_MS &&
        (no_byte >= REMOTE_RX_RECOVER_MS ||
         (Remote_Rx.received_valid != 0u && no_frame >= REMOTE_RX_RECOVER_MS)))
    {
        remote_last_recover_tick = now;
        remote_rx_recover_count++;
        remote_rx_recovering = 1u;
        Remote_Rx.received_valid = 0u;
        Remote_Rx.Rx_Position = 0u;
        if (HAL_UART_AbortReceive_IT(&HANDLE_SERIAL) != HAL_OK)
        {
            remote_rx_recovering = 0u;
            remote_rx_start_status = HAL_ERROR;
        }
    }
    __set_PRIMASK(irq_state);
    Remote_LiftJogService();
}

void HAL_UART_AbortReceiveCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &HANDLE_SERIAL && remote_rx_recovering != 0u)
    {
        __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_OREF | UART_CLEAR_FEF | UART_CLEAR_NEF | UART_CLEAR_PEF);
        __HAL_UART_SEND_REQ(huart, UART_RXDATA_FLUSH_REQUEST);
        Remote_Rx.Rx_Position = 0u;
        Remote_RxStart();
        remote_rx_recovering = 0u;
    }
}


/*global variable-----------------------------------------------------------*/

/** @brief 启动 USART10 自制遥控接收。
 * @return 无。
 * @note PE2 RX / PE3 TX，115200 8N1；使用 DMA1 Stream3，由 MX_USART10_UART_Init 初始化外设。 */
void Uart_Init(void)
{
    /* 初始化期间发射端可能已发送，清除遗留错误及未取走的字节后再启动。 */
    __HAL_UART_CLEAR_FLAG(&HANDLE_SERIAL, UART_CLEAR_OREF | UART_CLEAR_FEF | UART_CLEAR_NEF | UART_CLEAR_PEF);
    __HAL_UART_SEND_REQ(&HANDLE_SERIAL, UART_RXDATA_FLUSH_REQUEST);
    remote_fw_beacon = 0x5A5A1234u;
    remote_last_event_tick = HAL_GetTick();
    remote_last_recover_tick = remote_last_event_tick;
    remote_rx_recovering = 0u;
    Remote_RxStart();
}
/**
 * @brief:DMA中断回调函数（Circular 模式：零重启盲窗，仅推进读指针消费新字节）
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
	if (huart == &HANDLE_SERIAL)
	{
		uint16_t buf_len = (uint16_t)sizeof(Remote_Rx.Rx_Arr);
		uint16_t write_pos;
		uint16_t consumed = 0u;

		remote_rx_event_count++;
		remote_last_event_tick = HAL_GetTick();
		if (remote_rx_recovering != 0u || Size > buf_len) { return; }

		write_pos = (Size >= buf_len) ? 0u : Size;
		if (write_pos == remote_rx_read_pos)
		{
			/* 仅在整圈写满的 TC 事件时消费整圈；紧随 TC 后的同位置 IDLE 不重复消费。 */
			if (Size == buf_len && huart->RxEventType == HAL_UART_RXEVENT_TC)
			{
				for (uint16_t i = 0u; i < buf_len; i++)
				{
					Remote_UART_analysis(&Remote_Rx, Remote_Rx.Rx_Arr[i]);
				}
				consumed = buf_len;
			}
		}
		else
		{
			while (remote_rx_read_pos != write_pos)
			{
				Remote_UART_analysis(&Remote_Rx, Remote_Rx.Rx_Arr[remote_rx_read_pos]);
				remote_rx_read_pos++;
				if (remote_rx_read_pos >= buf_len)
				{
					remote_rx_read_pos = 0u;
				}
				consumed++;
			}
		}
		remote_last_rx_size = consumed;
	}

}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	if (huart == &HANDLE_SERIAL)
	{
		remote_error_count++;
		remote_last_error = huart->ErrorCode;
		/* 不清 received_valid：单次 FE/ORE 只是线上一个坏字节，在线与否统一由
		 * Remote_IsOnline 的 100 ms 超时判定。在这里清位会让车在下一帧到达前
		 * （最长 20 ms）被判失联并零电流，表现为"遥控偶尔抽一下"。 */
		Remote_Rx.Rx_Position = 0;   /* 出错时丢掉半帧，下一帧重新对齐 0xAE */
		if (remote_rx_recovering != 0u) { return; }
		__HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_OREF | UART_CLEAR_FEF | UART_CLEAR_NEF | UART_CLEAR_PEF);
		__HAL_UART_SEND_REQ(huart, UART_RXDATA_FLUSH_REQUEST);
		Remote_RxStart();
	}
}
/* 来源 Modbus 接收完成标志接口。 */
extern void imu_modbus_rx_done(void);

/** @brief 沿用来源的 USART2 接收完成回调。
 * @param huart 串口句柄，空指针不匹配。
 * @return 无。
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart2)
    {
        imu_modbus_rx_done();
    }
}
