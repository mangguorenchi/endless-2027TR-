#ifndef TEST_GUARD_MAIN_H
#define TEST_GUARD_MAIN_H
#include <stdint.h>
#include <stddef.h>
#define __align(n)
#define CLEAR_BIT(reg, bit) ((reg) &= ~(bit))
#define FDCAN_CCCR_INIT 1u
typedef struct { uint32_t CCCR; } TestCAN;
typedef struct { TestCAN *Instance; } FDCAN_HandleTypeDef;
typedef enum { HAL_OK, HAL_ERROR } HAL_StatusTypeDef;
typedef struct { uint32_t Identifier, IdType, RxFrameType, DataLength; } FDCAN_RxHeaderTypeDef;
typedef struct {
 uint32_t Identifier, IdType, TxFrameType, DataLength, ErrorStateIndicator;
 uint32_t BitRateSwitch, FDFormat, TxEventFifoControl;
} FDCAN_TxHeaderTypeDef;
typedef struct { uint32_t BusOff; } FDCAN_ProtocolStatusTypeDef;
#define FDCAN_STANDARD_ID 0u
#define FDCAN_DATA_FRAME 0u
#define FDCAN_DLC_BYTES_8 8u
#define FDCAN_ESI_ACTIVE 0u
#define FDCAN_BRS_OFF 0u
#define FDCAN_CLASSIC_CAN 0u
#define FDCAN_NO_TX_EVENTS 0u
uint32_t HAL_GetTick(void);
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __set_PRIMASK(uint32_t);
HAL_StatusTypeDef HAL_FDCAN_AbortTxRequest(FDCAN_HandleTypeDef *, uint32_t);
HAL_StatusTypeDef HAL_FDCAN_GetProtocolStatus(FDCAN_HandleTypeDef *, FDCAN_ProtocolStatusTypeDef *);
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(FDCAN_HandleTypeDef *);
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *, FDCAN_TxHeaderTypeDef *, const uint8_t *);
#endif
