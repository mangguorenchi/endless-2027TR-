/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    gpio.h
  * @brief   This file contains all the function prototypes for
  *          the gpio.c file
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __GPIO_H__
#define __GPIO_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

void MX_GPIO_Init(void);

/* USER CODE BEGIN Prototypes */
/** @brief PA0 继电器输出，1 高电平开气泵，0 低电平关气泵；上电默认低。 */
void Board_PumpSet(uint8_t on);
/** @brief 初始化 PA15 按键为下拉输入，松开为低电平。
 * @return 无。@note 在 MX_GPIO_Init() 后、夹爪任务启动前调用。 */
void Board_UserKeyInit(void);
/** @brief 读取 PA15 用户按键，高电平有效。
 * @return 1 表示按下，0 表示松开；不含消抖。 */
uint8_t Board_UserKeyPressed(void);

/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif
#endif /*__ GPIO_H__ */

