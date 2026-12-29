/* 接收与 CRC 组帧沿用 R2_Code；USART10（PE2 RX / PE3 TX）接收，在线超时统一取 app/config.h。 */
#include "remote_Rx.h"
#include "remote_crc.h"
#include "config.h"
#include "suction.h"
#include "gripper.h"
#include "usart.h"
#include "usart_it.h"
#include "gpio.h"
#include "math.h"
#define REMOTE_ESTOP_BUTTON 0x0eu
static volatile uint8_t emergency_stop_latched;

void Remote_Angle_analysis(Remote_Rx_typedef *Remote_t);

Remote_Rx_typedef Remote_Rx =
	{
		.ArrTE.header[0] = 0xae,
		.ArrTE.End = {0xff, 0xfe},
		.button_Sum = 8,
		.Rx_Position = 0,
		.Rx_Flag = 0,
		.chassis_speed_percent = REMOTE_CHASSIS_SPEED_DEFAULT,
		.Remote_safeNumber = 3.0f};

/**
 * @brief 启动 USART10 Circular DMA 空闲接收（支持 HT/TC/IDLE 连续接收无盲窗）
 * @param Remote_t 遥控接收结构体指针
 * @retval void
 */
void Remote_UART_DMA_Init(Remote_Rx_typedef *Remote_t)
{
	remote_rx_start_status = HAL_UARTEx_ReceiveToIdle_DMA(&HANDLE_SERIAL, Remote_t->Rx_Arr, sizeof(Remote_t->Rx_Arr));
}

/**
 * @brief 启动 USART10 单字节中断接收（备选方式，不与 DMA 同时使用）
 * @param Remote_t 遥控接收结构体指针
 * @retval void
 */
void Remote_UART_Receive_IT_Init(Remote_Rx_typedef *Remote_t)
{
	HAL_UART_Receive_IT(&HANDLE_SERIAL, &Remote_t->Rx_res, 1);
}

static void Remote_ShiftToNextHeader(Remote_Rx_typedef *Remote_t, uint8_t len)
{
	uint8_t header = Remote_t->ArrTE.header[0];
	while (len > 1u)
	{
		uint8_t found = 0u;
		for (uint8_t i = 1u; i < len; i++)
		{
			if (Remote_t->Rx_Arr_Cache[i] == header)
			{
				uint8_t remain = (uint8_t)(len - i);
				for (uint8_t j = 0u; j < remain; j++)
				{
					Remote_t->Rx_Arr_Cache[j] = Remote_t->Rx_Arr_Cache[i + j];
				}
				len = remain;
				found = 1u;
				break;
			}
		}
		if (found == 0u)
		{
			Remote_t->Rx_Position = 0u;
			return;
		}
		/* 若滑动后恰好剩 17 字节且 [16] 仍非帧尾 0xFF，继续滑向下一个 0xAE。 */
		if (len < 17u || Remote_t->Rx_Arr_Cache[16] == Remote_t->ArrTE.End[0])
		{
			Remote_t->Rx_Position = len;
			return;
		}
	}
	Remote_t->Rx_Position = 0u;
}

/**
 * @brief 逐字节组装 18 字节遥控数据帧（失配时在缓冲内滑动重同步到下一个 0xAE）
 * @param res 本次接收的一个字节
 * @param Remote_t 遥控接收结构体指针
 * @retval void
 */
void Remote_UART_analysis(Remote_Rx_typedef *Remote_t, uint8_t res)
{
	if (Remote_t->Rx_Position == 0u)
	{
		if (res != Remote_t->ArrTE.header[0])
		{
			return;
		}
		Remote_t->Rx_Arr_Cache[0] = res;
		Remote_t->Rx_Position = 1u;
		return;
	}

	if (Remote_t->Rx_Position < 18u)
	{
		Remote_t->Rx_Arr_Cache[Remote_t->Rx_Position] = res;
		Remote_t->Rx_Position++;
	}
	else
	{
		Remote_t->Rx_Position = 0u;
		if (res == Remote_t->ArrTE.header[0])
		{
			Remote_t->Rx_Arr_Cache[0] = res;
			Remote_t->Rx_Position = 1u;
		}
		return;
	}

	if (Remote_t->Rx_Position == 17u)
	{
		if (Remote_t->Rx_Arr_Cache[16] != Remote_t->ArrTE.End[0])
		{
			Remote_ShiftToNextHeader(Remote_t, 17u);
		}
		return;
	}

	if (Remote_t->Rx_Position == 18u)
	{
		if (Remote_t->Rx_Arr_Cache[16] != Remote_t->ArrTE.End[0] ||
			Remote_t->Rx_Arr_Cache[17] != Remote_t->ArrTE.End[1] ||
			Remote_CRC8(Remote_t->Rx_Arr_Cache, 15u) != Remote_t->Rx_Arr_Cache[15])
		{
			Remote_ShiftToNextHeader(Remote_t, 18u);
			return;
		}
		Remote_t->Rx_Position = 0u;
		Remote_t->Rx_Flag = 1u;
		Remote_RxArr_Analysis(Remote_t);
	}
}

/* 死区外线性重映射到 0~100%，消除慢推越过死区边缘时的阶跃窜车。 */
static float Remote_ApplyDeadzone(float val, float deadzone)
{
	float abs_val = fabsf(val);
	if (deadzone <= 0.0f || deadzone >= 100.0f)
	{
		return val;
	}
	if (abs_val <= deadzone)
	{
		return 0.0f;
	}
	float scaled = (abs_val - deadzone) / (100.0f - deadzone) * 100.0f;
	if (scaled > 100.0f)
	{
		scaled = 100.0f;
	}
	return (val > 0.0f) ? scaled : -scaled;
}

/**
 * @brief 校验完整帧并更新摇杆、按键数据
 * @note 当前使用 CRC-8 校验，覆盖帧内下标 0～14
 * @param Remote_t 遥控接收结构体指针
 * @retval void
 */
void Remote_RxArr_Analysis(Remote_Rx_typedef *Remote_t)
{
		 /* CRC 覆盖摇杆、车速、按键及附加数据，共 15 字节。 */
	if(Remote_CRC8(Remote_t->Rx_Arr_Cache, 15) != Remote_t->Rx_Arr_Cache[15])
		return;
	
	/* Check the stop before applying any actuator command in this frame. */
	Remote_t->last_rx_tick = HAL_GetTick();
	Remote_t->received_valid = 1u;
	if ((Remote_t->Rx_Arr_Cache[10] & 0x0fu) == REMOTE_ESTOP_BUTTON)
		emergency_stop_latched = 1u;
	if (Remote_IsEmergencyStopped() != 0u)
	{
		Board_PumpSet(0u);
		return;
	}

	/* [9] 改为车速，不再与按键 [10] 比较；完整性由 CRC 保证。 */

	// 生命周期重置
	Remote_t->remote_tick = 300;

	// 数值转化
	Remote_t->Left_X =
		((0.01f * (((uint16_t)Remote_t->Rx_Arr_Cache[1] << 8) | Remote_t->Rx_Arr_Cache[2])) - 50.0f) / 50.0f * 100.0f;
	Remote_t->Left_Y =
		((0.01f * (((uint16_t)Remote_t->Rx_Arr_Cache[3] << 8) | Remote_t->Rx_Arr_Cache[4])) - 50.0f) / 50.0f * 100.0f;
	Remote_t->Right_X =
		((0.01f * (((uint16_t)Remote_t->Rx_Arr_Cache[5] << 8) | Remote_t->Rx_Arr_Cache[6])) - 50.0f) / 50.0f * 100.0f;
	Remote_t->Right_Y =
		((0.01f * (((uint16_t)Remote_t->Rx_Arr_Cache[7] << 8) | Remote_t->Rx_Arr_Cache[8])) - 50.0f) / 50.0f * 100.0f;

	// 死区平滑重映射（松手严格归零，越过死区连续递增）
	Remote_t->Left_X = Remote_ApplyDeadzone(Remote_t->Left_X, Remote_t->Remote_safeNumber);
	Remote_t->Left_Y = Remote_ApplyDeadzone(Remote_t->Left_Y, Remote_t->Remote_safeNumber);
	Remote_t->Right_X = Remote_ApplyDeadzone(Remote_t->Right_X, Remote_t->Remote_safeNumber);
	Remote_t->Right_Y = Remote_ApplyDeadzone(Remote_t->Right_Y, Remote_t->Remote_safeNumber);

	// 其他信息
	for (char i = 0; i < 4; i++)
		Remote_t->other_data[i] = Remote_t->Rx_Arr_Cache[i + 11];

	/* 第 14 字节是串口屏滑块：最高位 1 表示屏已设置，低 7 位为 0～100 百分比。
	 * 未设置时按中位处理，避免上电瞬间被当成"向下点动"。 */
	if ((Remote_t->Rx_Arr_Cache[14] & 0x80u) != 0u)
	{
		uint8_t jog_percent = (uint8_t)(Remote_t->Rx_Arr_Cache[14] & 0x7fu);
		Remote_t->lift_jog_percent = (jog_percent > 100u) ? REMOTE_LIFT_JOG_MID : jog_percent;
	}
	else
	{
		Remote_t->lift_jog_percent = REMOTE_LIFT_JOG_MID;
	}

	/* 独立车速位 [9]：bit7 标记有效，低 7 位为百分比；不占用抬升位 [14]。 */
	{
		uint8_t speed_field = Remote_t->Rx_Arr_Cache[9];
		uint8_t speed_percent = (uint8_t)(speed_field & 0x7fu);
		Remote_t->chassis_speed_percent =
			((speed_field & 0x80u) != 0u && speed_percent <= 100u) ?
			speed_percent : REMOTE_CHASSIS_SPEED_DEFAULT;
	}

	// 校验通过生成按键
	for (char i = 0; i < 4; i++)
		Remote_t->NoResButton[i] = (Remote_t->Rx_Arr_Cache[10] >> (i + 4)) & 0x01;

	/* 气泵为保持位 0（帧字节 10 的 bit4），重复收到开/关状态不会翻转。 */
	Board_PumpSet((uint8_t)((Remote_t->Rx_Arr_Cache[10] & 0x10u) != 0u));

	/* 转发达妙 04/05、07/08、09/0A 一次性动作；CAN 控制由吸盘任务执行。 */
	Suction_RequestRemoteAction(Remote_t->Rx_Arr_Cache[10] & 0x0fu);
    /* 十键页：夹球/夹块仅抬升到对应位置保持，张开同时下降复位。 */
    switch (Remote_t->Rx_Arr_Cache[10] & 0x0fu)
    {
    case 0x0bu:
        Gripper_RequestBall();
        break;
    case 0x0cu:
        Gripper_RequestClose();
        break;
    case 0x0fu:
        Gripper_RequestClamp();
        break;
    case 0x0du:
        Gripper_RequestOpen();
        break;
    default:
        break;
    }

	// 其他消息处理
}

/**
 * @brief 遥控角度解析
 * @param Remote_t 遥控接收结构体指针
 * @retval void
 */
void Remote_Angle_analysis(Remote_Rx_typedef *Remote_t)
{
	float distance_t;
	distance_t = sqrt((Remote_t->Left_X * Remote_t->Left_X) + (Remote_t->Left_Y * Remote_t->Left_Y));

	/*左摇杆角度求解*/
	if (distance_t == 0)
		Remote_t->Left_Angle = 0;
	else
	{
		// 第一象限
		if (Remote_t->Left_X >= 0 && Remote_t->Left_Y >= 0)
			Remote_t->Left_Angle = acos(Remote_t->Left_Y / distance_t) * (180 / 3.1415926);
		// 第二象限
		if (Remote_t->Left_X < 0 && Remote_t->Left_Y > 0)
			Remote_t->Left_Angle = 360.0 - acos(Remote_t->Left_Y / distance_t) * (180 / 3.1415926);
		// 第三象限
		if (Remote_t->Left_X < 0 && Remote_t->Left_Y < 0)
			Remote_t->Left_Angle = 180.0 + acos(-Remote_t->Left_Y / distance_t) * (180 / 3.1415926);
		// 第四象限
		if (Remote_t->Left_X > 0 && Remote_t->Left_Y < 0)
			Remote_t->Left_Angle = 180.0 - acos(-Remote_t->Left_Y / distance_t) * (180 / 3.1415926);
		// 直线
		if (Remote_t->Left_X > 0 && Remote_t->Left_Y == 0)
			Remote_t->Left_Angle = 90;
		// 直线
		if (Remote_t->Left_X < 0 && Remote_t->Left_Y == 0)
			Remote_t->Left_Angle = 270;
		// 直线
		if (Remote_t->Left_X == 0 && Remote_t->Left_Y > 0)
			Remote_t->Left_Angle = 0;
		// 直线
		if (Remote_t->Left_X == 0 && Remote_t->Left_Y < 0)
			Remote_t->Left_Angle = 180;
	}

	/*右摇杆角度求解*/
	distance_t = sqrt((Remote_t->Right_X * Remote_t->Right_X) + (Remote_t->Right_Y * Remote_t->Right_Y));
	if (distance_t == 0)
		Remote_t->Right_Angle = 0;
	else
	{
		// 第一象限
		if (Remote_t->Right_X >= 0 && Remote_t->Right_Y >= 0)
			Remote_t->Right_Angle = acos(Remote_t->Right_Y / distance_t) * (180 / 3.1415926);
		// 第二象限
		if (Remote_t->Right_X < 0 && Remote_t->Right_Y > 0)
			Remote_t->Right_Angle = 360.0 - acos(Remote_t->Right_Y / distance_t) * (180 / 3.1415926);
		// 第三象限
		if (Remote_t->Right_X < 0 && Remote_t->Right_Y < 0)
			Remote_t->Right_Angle = 180.0 + acos(-Remote_t->Right_Y / distance_t) * (180 / 3.1415926);
		// 第四象限
		if (Remote_t->Right_X > 0 && Remote_t->Right_Y < 0)
			Remote_t->Right_Angle = 180.0 - acos(-Remote_t->Right_Y / distance_t) * (180 / 3.1415926);
		// 直线
		if (Remote_t->Right_X > 0 && Remote_t->Right_Y == 0)
			Remote_t->Right_Angle = 90;
		// 直线
		if (Remote_t->Right_X < 0 && Remote_t->Right_Y == 0)
			Remote_t->Right_Angle = 270;
		// 直线
		if (Remote_t->Right_X == 0 && Remote_t->Right_Y > 0)
			Remote_t->Right_Angle = 0;
		// 直线
		if (Remote_t->Right_X == 0 && Remote_t->Right_Y < 0)
			Remote_t->Right_Angle = 180;
	}
}
uint8_t Remote_IsEmergencyStopped(void)
{
	return emergency_stop_latched;
}

/**
 * @brief 判断遥控器是否在线
 * @retval 1 已收到有效帧且最近接收时间不超过 config.h 的遥控超时
 * @retval 0 尚未收到有效帧或接收超时
 * @note 底盘任务需根据返回值执行失联停车，本函数不直接控制电机
 */
uint8_t Remote_IsOnline(void)
{
	/* 避免上电初期尚未收到数据时误判在线。 */
	if (Remote_Rx.received_valid == 0)
	{
		return 0;
	}

	return (HAL_GetTick() - Remote_Rx.last_rx_tick) <= CHASSIS_REMOTE_TIMEOUT_MS;
}
