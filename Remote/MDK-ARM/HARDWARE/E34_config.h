#ifndef __E34_config_H
#define __E34_config_H

#include "main.h"

//设置结构体
typedef struct
{
	uint16_t DevAdd;//设备地址
	uint8_t UART_check;//串口校验方式配置
	uint8_t UART_baud;//串口波特率配置
	uint8_t CHAN;//通道配置
	uint8_t IO_mode;//IO驱动方式
	uint8_t send_p;//发射功率
	
}E34_set_typedef;

//反馈结构体
typedef struct
{
	uint16_t DevAdd;//设备地址
	uint8_t UART_check;//串口校验方式配置
	uint8_t UART_baud;//串口波特率配置
	uint8_t CHAN;//通道配置
	uint8_t IO_mode;//IO驱动方式
	uint8_t send_p;//发射功率
	
}E34_retrun_typedef;

typedef struct
{
	E34_set_typedef E34_set;
	E34_retrun_typedef E34_retrun;
	
	GPIO_TypeDef *M0_GPIO;//m0的gpio
	uint16_t M0_Pin;//m0的GPIO_Pin
	GPIO_TypeDef *M1_GPIO;//m1的gpio
	uint16_t M1_Pin;//m1的GPIO_Pin
	
	GPIO_TypeDef *AUX_GPIO;//AUX的gpio
	uint16_t AUX_Pin;//AUX的GPIO_Pin
	
	UART_HandleTypeDef *UART;//数据设置发生的串口
	uint8_t setArr_UART[6];//设置串口数组信息
}E34_config_typedef;

extern E34_config_typedef E34_config;
#endif