#include "nrf24l01.h"

//结构体的初始化
nrf24l01_typedef nrf24l01_1=
{
	.NRF_SPI=&hspi1,
	.CS_GPIO=GPIOB,
	.CS_Pin=GPIO_PIN_6,
	.CE_GPIO=GPIOB,
	.CE_Pin=GPIO_PIN_7,
	.IRQ_GPIO=GPIOA,
	.IRQ_Pin=GPIO_PIN_15,
	
	.nrf_Soft.RX_Address={0xaa,0xae,0xee,0xdc,0xfd},
	.nrf_Soft.TX_Address={0xaa,0xae,0xee,0xdc,0xfd},
	
//	.nrf_Soft.TX_Arr=Remote_Main.Remote_SendArr,
//	.nrf_Soft.RX_Arr=Remote_Main.Remote_RxArr,
	
	.nrf_Soft.RX_Length=12,
	.nrf_Soft.TX_Length=12,
};

/**
	* @brief nrf的spi初始化
  * @param nrf的结构体
  * @retval void
	*/
void NRF24L01_SPI_Init(nrf24l01_typedef *nrf24l01_t)
{
    __HAL_SPI_DISABLE(nrf24l01_t->NRF_SPI);               //先关闭SPI1
    nrf24l01_t->NRF_SPI->Init.CLKPolarity=SPI_POLARITY_LOW; //串行同步时钟的空闲状态为低电平
    nrf24l01_t->NRF_SPI->Init.CLKPhase=SPI_PHASE_1EDGE;     //串行同步时钟的第1个跳变沿（上升或下降）数据被采样
    HAL_SPI_Init(nrf24l01_t->NRF_SPI);
    __HAL_SPI_ENABLE(nrf24l01_t->NRF_SPI);                //使能SPI1
}

/**
	* @brief nrf的初始化函数
  * @param nrf的结构体
  * @retval void
	*/
void NRF24L01_Init(nrf24l01_typedef *nrf24l01_t)
{
	NRF24L01_SPI_CE_LOW(nrf24l01_t);
	NRF24L01_SPI_CS_DISABLE(nrf24l01_t);
}

/**
	* @brief 往spi中写入同时读出数据1字节
  * @param nrf的结构体
  * @retval void
	*/
uint8_t SPIx_ReadWriteByte(nrf24l01_typedef *nrf24l01_t,uint8_t byte)
{
  uint8_t d_read,d_send=byte;
  if(HAL_SPI_TransmitReceive(nrf24l01_t->NRF_SPI,&d_send,&d_read,1,0xFF)!=HAL_OK)
  {
    d_read=0xFF;
  }
  return d_read; 
}

/**
	* @brief 检测nrf是否存在
  * @param nrf的结构体
  * @retval void
	*/
uint8_t NRF24L01_Check(nrf24l01_typedef *nrf24l01_t)
{
	uint8_t buf[5]={0XA5,0XA5,0XA5,0XA5,0XA5};
	uint8_t i;
  
	NRF24L01_Write_Buf(nrf24l01_t,NRF_WRITE_REG+TX_ADDR,buf,5);//写入5个字节的地址.	
	NRF24L01_Read_Buf(nrf24l01_t,TX_ADDR,buf,5); //读出写入的地址  
	for(i=0;i<5;i++)if(buf[i]!=0XA5)break;	 							   
	if(i!=5)return 1;//检测24L01错误	
	return 0;		 	//检测到24L01
}

/**
	* @brief nrf写入寄存器
  * @param nrf的结构体
  * @retval void
	*/
uint8_t NRF24L01_Write_Reg(nrf24l01_typedef *nrf24l01_t,uint8_t reg,uint8_t value)
{
	uint8_t status;	
  NRF24L01_SPI_CS_ENABLE(nrf24l01_t);                 //使能SPI传输
  status =SPIx_ReadWriteByte(nrf24l01_t,reg);   //发送寄存器号 
  SPIx_ReadWriteByte(nrf24l01_t,value);         //写入寄存器的值
  NRF24L01_SPI_CS_DISABLE(nrf24l01_t);                //禁止SPI传输	   
  return(status);       			//返回状态值
}

/**
	* @brief nrf读取寄存器的值
  * @param nrf的结构体
  * @retval void
	*/
uint8_t NRF24L01_Read_Reg(nrf24l01_typedef *nrf24l01_t,uint8_t reg)
{
	uint8_t reg_val;	    
 	NRF24L01_SPI_CS_ENABLE(nrf24l01_t);          //使能SPI传输		
  SPIx_ReadWriteByte(nrf24l01_t,reg);   //发送寄存器号
  reg_val=SPIx_ReadWriteByte(nrf24l01_t,0XFF);//读取寄存器内容
  NRF24L01_SPI_CS_DISABLE(nrf24l01_t);          //禁止SPI传输		    
  return(reg_val);           //返回状态值
}

/**
	* @brief 在指定位置读出指定长度的数据
  * @param nrf的结构体
  * @retval void
	*/
uint8_t NRF24L01_Read_Buf(nrf24l01_typedef *nrf24l01_t,uint8_t reg,uint8_t *pBuf,uint8_t len)
{
	uint8_t status,uint8_t_ctr;	   
  
  NRF24L01_SPI_CS_ENABLE(nrf24l01_t);           //使能SPI传输
  status=SPIx_ReadWriteByte(nrf24l01_t,reg);//发送寄存器值(位置),并读取状态值   	   
 	for(uint8_t_ctr=0;uint8_t_ctr<len;uint8_t_ctr++)
  {
    pBuf[uint8_t_ctr]=SPIx_ReadWriteByte(nrf24l01_t,0XFF);//读出数据
  }
  NRF24L01_SPI_CS_DISABLE(nrf24l01_t);       //关闭SPI传输
  return status;        //返回读到的状态值
}

/**
	* @brief 在指定位置写指定长度的数据
  * @param nrf的结构体
  * @retval void
	*/
uint8_t oppo=0;
uint8_t NRF24L01_Write_Buf(nrf24l01_typedef *nrf24l01_t,uint8_t reg, uint8_t *pBuf, uint8_t len)
{
	uint8_t status,uint8_t_ctr;	    
 	NRF24L01_SPI_CS_ENABLE(nrf24l01_t);          //使能SPI传输
  status = SPIx_ReadWriteByte(nrf24l01_t,reg);//发送寄存器值(位置),并读取状态值
  for(uint8_t_ctr=0; uint8_t_ctr<len; uint8_t_ctr++)
  {
    SPIx_ReadWriteByte(nrf24l01_t,*pBuf++); //写入数据	 
  }
  NRF24L01_SPI_CS_DISABLE(nrf24l01_t);       //关闭SPI传输
	oppo=status;
  return status;          //返回读到的状态值
}	

/**
	* @brief 启动NRF24L01发送一次数据
  * @param nrf的结构体
  * @retval void
	*/
uint8_t NRF24L01_TxPacket(nrf24l01_typedef *nrf24l01_t)
{
	uint8_t sta;
	NRF24L01_SPI_CE_LOW(nrf24l01_t);
  NRF24L01_Write_Buf(nrf24l01_t,WR_TX_PLOAD,nrf24l01_t->nrf_Soft.TX_Arr,nrf24l01_t->nrf_Soft.TX_Length);//写数据到TX BUF  32个字节
 	NRF24L01_SPI_CE_HIGH(nrf24l01_t);//启动发送	 
  
	while(NRF24L01_IRQ_PIN_READ(nrf24l01_t)!=0);//等待发送完成
  
	sta=NRF24L01_Read_Reg(nrf24l01_t,STATUS);  //读取状态寄存器的值	   
	NRF24L01_Write_Reg(nrf24l01_t,NRF_WRITE_REG+STATUS,sta); //清除TX_DS或MAX_RT中断标志
	if(sta&MAX_TX)//达到最大重发次数
	{
		NRF24L01_Write_Reg(nrf24l01_t,FLUSH_TX,0xff);//清除TX FIFO寄存器 
		return MAX_TX; 
	}
	if(sta&TX_OK)//发送完成
	{
		while(1);
		return TX_OK;
	}
	return 0xff;//其他原因发送失败
}

/**
	* @brief 启动NRF24L01接收一次数据
  * @param nrf的结构体
  * @retval void
	*/
uint8_t NRF24L01_RxPacket(nrf24l01_typedef *nrf24l01_t)
{
	uint8_t sta;		
	sta=NRF24L01_Read_Reg(nrf24l01_t,STATUS);  //读取状态寄存器的值    	 
	NRF24L01_Write_Reg(nrf24l01_t,NRF_WRITE_REG+STATUS,sta); //清除TX_DS或MAX_RT中断标志
	if(sta&RX_OK)//接收到数据
	{
		NRF24L01_Read_Buf(nrf24l01_t,RD_RX_PLOAD,nrf24l01_t->nrf_Soft.RX_Arr,nrf24l01_t->nrf_Soft.RX_Length);//读取数据
		NRF24L01_Write_Reg(nrf24l01_t,FLUSH_RX,0xff);//清除RX FIFO寄存器 
		return 0; 
	}	   
	return 1;//没收到任何数据
}

/**
	* @brief 该函数初始化NRF24L01到RX模式
  * @param nrf的结构体
  * @retval void
	*/
void NRF24L01_RX_Mode(nrf24l01_typedef *nrf24l01_t)
{
	NRF24L01_SPI_CE_LOW(nrf24l01_t);	  
  NRF24L01_Write_Reg(nrf24l01_t,NRF_WRITE_REG+CONFIG, 0x0F);//配置基本工作模式的参数;PWR_UP,EN_CRC,16BIT_CRC 
  NRF24L01_Write_Reg(nrf24l01_t,NRF_WRITE_REG+EN_AA,0x01);    //使能通道0的自动应答    
  NRF24L01_Write_Reg(nrf24l01_t,NRF_WRITE_REG+EN_RXADDR,0x01);//使能通道0的接收地址  	 
  NRF24L01_Write_Reg(nrf24l01_t,NRF_WRITE_REG+RF_CH,40);	     //设置RF通信频率		  
  NRF24L01_Write_Reg(nrf24l01_t,NRF_WRITE_REG+RF_SETUP,0x0f);//设置TX发射参数,0db增益,2Mbps,低噪声增益开启   
  
  NRF24L01_Write_Reg(nrf24l01_t,NRF_WRITE_REG+RX_PW_P0,RX_PLOAD_WIDTH);//选择通道0的有效数据宽度 	    
    
  NRF24L01_Write_Buf(nrf24l01_t,NRF_WRITE_REG+RX_ADDR_P0,(uint8_t*)nrf24l01_t->nrf_Soft.RX_Address,RX_ADR_WIDTH);//写RX节点地址
	
  NRF24L01_SPI_CE_HIGH(nrf24l01_t); //CE为高,进入接收模式 
  HAL_Delay(1);
}	

/**
	* @brief 该函数初始化NRF24L01到TX模式
  * @param nrf的结构体
  * @retval void
	*/
void NRF24L01_TX_Mode(nrf24l01_typedef *nrf24l01_t)
{														 
	NRF24L01_SPI_CE_LOW(nrf24l01_t);	    
  NRF24L01_Write_Buf(nrf24l01_t,NRF_WRITE_REG+TX_ADDR,(uint8_t*)nrf24l01_t->nrf_Soft.TX_Address,TX_ADR_WIDTH);//写TX节点地址 
  NRF24L01_Write_Buf(nrf24l01_t,NRF_WRITE_REG+RX_ADDR_P0,(uint8_t*)nrf24l01_t->nrf_Soft.RX_Address,RX_ADR_WIDTH); //设置TX节点地址,主要为了使能ACK	  
 
  NRF24L01_Write_Reg(nrf24l01_t,NRF_WRITE_REG+EN_AA,0x01);     //使能通道0的自动应答    
  NRF24L01_Write_Reg(nrf24l01_t,NRF_WRITE_REG+EN_RXADDR,0x01); //使能通道0的接收地址  
  NRF24L01_Write_Reg(nrf24l01_t,NRF_WRITE_REG+SETUP_RETR,0xff);//设置自动重发间隔时间:4000us + 86us;最大自动重发次数:15次
  NRF24L01_Write_Reg(nrf24l01_t,NRF_WRITE_REG+RF_CH,40);       //设置RF通道为40
  NRF24L01_Write_Reg(nrf24l01_t,NRF_WRITE_REG+RF_SETUP,0x0f);  //设置TX发射参数,0db增益,2Mbps,低噪声增益开启   
  NRF24L01_Write_Reg(nrf24l01_t,NRF_WRITE_REG+CONFIG,0x0e);    //配置基本工作模式的参数;PWR_UP,EN_CRC,16BIT_CRC,接收模式,开启所有中断
	NRF24L01_SPI_CE_HIGH(nrf24l01_t);//CE为高,10us后启动发送
  HAL_Delay(1);
}



