#ifndef MY_MAIN_H
#define MY_MAIN_H

#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "cmsis_os.h"

/* 四轮速度由底盘任务产生，通过单元素队列交给电流控制任务。 */
extern osMessageQueueId_t Chassis_To_CanHandle;

#endif
