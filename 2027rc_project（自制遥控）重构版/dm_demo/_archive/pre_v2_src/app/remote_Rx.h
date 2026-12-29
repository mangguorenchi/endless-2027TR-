#ifndef __remote_Rx_H
#define __remote_Rx_H

#include "main.h"

#define REMOTE_RX_DMA_BUF_SIZE 128u

typedef struct
{
	uint8_t header[2];
	uint8_t End[2];
}ArrTE_typedef;

typedef struct 
{
	uint8_t Rx_res;
	uint8_t Rx_Arr[REMOTE_RX_DMA_BUF_SIZE];
	uint8_t Rx_Arr_Cache[20];
	uint8_t Rx_Position;
	uint8_t Rx_Flag;
	uint16_t remote_tick;
	volatile uint32_t last_rx_tick;	 // 最近一次有效帧的时间
	volatile uint8_t received_valid; // 是否收到过有效帧
	uint8_t button_Sum;
	uint8_t NoResButton[4];
	uint8_t other_data[4];//其他信息
	uint8_t lift_jog_percent;//抬升点动滑块百分比，0～100，中位停止
	uint8_t chassis_speed_percent;//独立车速滑块，0～100%，100% 为原速度
	
	float Left_X;
	float Left_Y;
	float Right_X;
	float Right_Y;
	
	float Remote_safeNumber;//安全阈值
	
	float Left_Angle;
	float Right_Angle;
	
	ArrTE_typedef ArrTE;
}Remote_Rx_typedef;

#ifdef __cplusplus
extern "C" {
#endif

extern Remote_Rx_typedef Remote_Rx;

void Remote_UART_Receive_IT_Init(Remote_Rx_typedef *Remote_t);
void Remote_UART_DMA_Init(Remote_Rx_typedef *Remote_t);
void Remote_UART_analysis(Remote_Rx_typedef *Remote_t,uint8_t res);
void Remote_RxArr_Analysis(Remote_Rx_typedef *Remote_t);
/**
 * @brief 查询遥控在线状态，超过 config.h 的遥控超时则判为失联
 * @retval 1 在线，0 未接收或超时
 */
uint8_t Remote_IsOnline(void);
/* Latched by a CRC-valid stop command. Only an MCU restart clears it. */
uint8_t Remote_IsEmergencyStopped(void);
#ifdef __cplusplus
}
#endif
#endif
