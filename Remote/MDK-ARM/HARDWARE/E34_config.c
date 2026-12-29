#include "E34_config.h"

E34_config_typedef E34_config=
{
	.setArr_UART[0]=0xc0,
};

/**
	* @brief 设置地址
  * @param E34_config_typedef *E34_config_t--E34的结构体
  * @retval void
	*/
void E34_set_Addr(E34_config_typedef *E34_config_t)
{
	E34_config_t->setArr_UART[1]=E34_config_t->E34_set.DevAdd>>8;
	E34_config_t->setArr_UART[2]=E34_config_t->E34_set.DevAdd&0xff;
}

/**
	* @brief 设置串口
  * @param E34_config_typedef *E34_config_t--E34的结构体
  * @retval void
	*/
void E34_set_SPED(E34_config_typedef *E34_config_t)
{
	E34_config_t->setArr_UART[3]=0;
	E34_config_t->setArr_UART[3]=
		E34_config_t->setArr_UART[3]|
		E34_config_t->E34_set.UART_check|
		E34_config_t->E34_set.UART_baud;
}

/**
	* @brief 设置信道
  * @param E34_config_typedef *E34_config_t--E34的结构体
  * @retval void
	*/
void E34_set_CHAN(E34_config_typedef *E34_config_t)
{
	E34_config_t->setArr_UART[4]=0;
	E34_config_t->setArr_UART[4]=
		E34_config_t->setArr_UART[4]|
		E34_config_t->E34_set.CHAN;
}

/**
	* @brief 设置驱动方式和射频功率
  * @param E34_config_typedef *E34_config_t--E34的结构体
  * @retval void
	*/
void E34_set_OPTION(E34_config_typedef *E34_config_t)
{
	E34_config_t->setArr_UART[5]=0;
	E34_config_t->setArr_UART[5]=
		E34_config_t->setArr_UART[5]|
		E34_config_t->E34_set.IO_mode|
		E34_config_t->E34_set.send_p;
}

/**
	* @brief 配置E34
  * @param E34_config_typedef *E34_config_t--E34的结构体
  * @retval void
	*/
void E34_set(E34_config_typedef *E34_config_t)
{
	//设置M0和M1为1 1 进入设置模式
	HAL_GPIO_WritePin(E34_config_t->M0_GPIO,E34_config_t->M0_Pin,1);
	HAL_GPIO_WritePin(E34_config_t->M1_GPIO,E34_config_t->M1_Pin,1);
	
	//纯粹的等待，等待AUX为高电平
	while(!HAL_GPIO_ReadPin(E34_config_t->AUX_GPIO,E34_config_t->AUX_Pin));
	
	E34_set_Addr(E34_config_t);
	E34_set_SPED(E34_config_t);
	E34_set_CHAN(E34_config_t);
	E34_set_OPTION(E34_config_t);
	
	//发送
	HAL_UART_Transmit(E34_config_t->UART, E34_config_t->setArr_UART, 6, 100);
	while(__HAL_UART_GET_FLAG(E34_config_t->UART, UART_FLAG_TC) != SET);
	
	//纯粹的等待，等待AUX为高电平
	while(!HAL_GPIO_ReadPin(E34_config_t->AUX_GPIO,E34_config_t->AUX_Pin));
	
	//设置M0和M1为0 0 进入半双工
	HAL_GPIO_WritePin(E34_config_t->M0_GPIO,E34_config_t->M0_Pin,0);
	HAL_GPIO_WritePin(E34_config_t->M1_GPIO,E34_config_t->M1_Pin,0);

}












