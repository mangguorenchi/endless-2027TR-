#ifndef TEST_MAIN_H
#define TEST_MAIN_H
#include <stdint.h>
typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
typedef struct { uint32_t unused; } DMA_HandleTypeDef;
#define HAL_UART_RXEVENT_TC   0u
#define HAL_UART_RXEVENT_HT   1u
#define HAL_UART_RXEVENT_IDLE 2u
typedef struct { uint32_t ErrorCode; uint32_t RxEventType; DMA_HandleTypeDef *hdmarx; } UART_HandleTypeDef;
#define UART_CLEAR_OREF 1u
#define UART_CLEAR_FEF 2u
#define UART_CLEAR_NEF 4u
#define UART_CLEAR_PEF 8u
#define UART_RXDATA_FLUSH_REQUEST 1u
#define DMA_IT_HT 1u
#define __HAL_UART_CLEAR_FLAG(h,f) ((void)(h), (void)(f))
#define __HAL_UART_SEND_REQ(h,r) ((void)(h), (void)(r))
#define __HAL_DMA_DISABLE_IT(h,i) ((void)(h), (void)(i))
uint32_t HAL_GetTick(void);
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __set_PRIMASK(uint32_t state);
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *, uint8_t *, uint16_t);
HAL_StatusTypeDef HAL_UART_AbortReceive_IT(UART_HandleTypeDef *);
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *, uint8_t *, uint16_t);
#endif
