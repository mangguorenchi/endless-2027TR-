#ifndef FDCAN_H
#define FDCAN_H


#include "main.h"
#include "DJI_Transform_master.h"

//舵轮电机回零
typedef enum
{
	eHOMING_IDLE,
	eHOMING_READY,
    eHOMING_MOVING,
    eHOMING_DONE	
}Steer_Homing_State;

typedef struct
{
	DJI_HandleTypeDef *steer;
	GPIO_TypeDef *port;           // 光电门所在的 GPIO 组 (如 GPIOC)
    uint16_t pin;                 // 光电门对应的引脚号 (如 GPIO_PIN_1)
    uint8_t is_homed;             // 该单轮是否已完成回零	
}Steer_Homing_TypeDef;

/* HI14 IMU 驱动（bsp 层）：数据结构与解析都在 bsp/chassis/gyro_HI14.c，
 * 这里只做转发，方便 app 层包含。 */
#include "gyro_HI14.h"

extern uint32_t hi14_bitrate_kbps;   // HI14 当前尝试/锁定的 CAN 速率（kbps）

/* 收到的 CAN 帧按 ID 统计（诊断用：看清陀螺仪实际开了哪几路 TPDO） */
#define HI14_ID_MAX 12
typedef struct
{
    uint32_t id;        // CAN ID
    uint32_t cnt;       // 该 ID 的帧数
    uint8_t  idtype;    // 1=29位扩展 0=11位标准
    uint8_t  dlc;       // 数据长度
    uint8_t  d[8];      // 最近一帧数据
} HI14_IdStat;

extern HI14_IdStat hi14_ids[HI14_ID_MAX];
extern uint8_t hi14_id_num;

void Chassis_C620_Init(void);
/** @brief 发送单个 C620 电流，其余三个槽位置零。
 * @param h 电机句柄，支持 ID 1～8；夹爪使用 CAN1、ID 5，发送 0x1FF。 */
#include "DJI_C620.h"
void C620_Single_Send(DJI_C620_HandleTypeDef *h);
/** @brief 合发 CAN1 ID5 夹爪、ID6 抬升电流，ID7/8 置零。 */
void C620_GripperLift_Send(int16_t gripper_current, int16_t lift_current);
void Chassis_Task(void *argument);

#endif
