/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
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

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "FreeRTOS.h"
#include "cmsis_os2.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "chassis.h"

#include "gripper.h"
#include "config.h"
#include "suction.h"


/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
/* Definitions for FDCAN */
osThreadId_t FDCANHandle;
const osThreadAttr_t FDCAN_attributes = {
  .name = "FDCAN",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal1,
};
/* Definitions for Chassis_To_Can */
osMessageQueueId_t Chassis_To_CanHandle;
const osMessageQueueAttr_t Chassis_To_Can_attributes = {
  .name = "Chassis_To_Can"
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
void Chassis_Task(void *argument);
static const osThreadAttr_t chassis_attributes = {
  .name = "Chassis",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
static osThreadId_t gripperTaskHandle;
/* 夹爪独立任务，栈余量大于 30% 的目标尚待实机验证。 */
static const osThreadAttr_t gripper_attributes = {
  .name = "Gripper",
  .stack_size = GRIP_TASK_STACK_BYTES,
  .priority = (osPriority_t) osPriorityAboveNormal1,
};

/* USER CODE END FunctionPrototypes */

extern void App_FDCAN(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */
  Suction_Init();


  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* Create the queue(s) */
  /* creation of Chassis_To_Can */
  Chassis_To_CanHandle = osMessageQueueNew (1, sizeof(Chassis_Motor), &Chassis_To_Can_attributes);

  /* USER CODE BEGIN RTOS_QUEUES */
  if (Chassis_To_CanHandle == NULL)
  {
    Error_Handler();
  }
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of FDCAN */
  FDCANHandle = osThreadNew(App_FDCAN, NULL, &FDCAN_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  const osThreadAttr_t suction_attributes = {
    .name = "Suction",
    .stack_size = SUCTION_TASK_STACK_BYTES,
    .priority = osPriorityNormal
  };
  if (osThreadNew(Suction_Task, NULL, &suction_attributes) == NULL)
  {
    Error_Handler();
  }
  /* add threads, ... */
  if (FDCANHandle == NULL || osThreadNew(Chassis_Task, NULL, &chassis_attributes) == NULL)
  {
    Error_Handler();
  }
  gripperTaskHandle = osThreadNew(Gripper_Task, NULL, &gripper_attributes);
  if (gripperTaskHandle == NULL)
  {
    /* 任务未建立时不允许继续启动整车控制。 */
    Error_Handler();
  }
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_App_FDCAN */
/**
  * @brief  Function implementing the FDCAN thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_App_FDCAN */
__weak void App_FDCAN(void *argument)
{
  /* USER CODE BEGIN App_FDCAN */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END App_FDCAN */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

