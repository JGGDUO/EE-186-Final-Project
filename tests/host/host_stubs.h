/* Host-side stand-ins for the STM32 HAL, CMSIS-RTOS2 and FreeRTOS pieces that the
 * extracted main.c blocks use. Only what the HOSTTEST blocks reference is here; the
 * behaviour of each fake is controlled by the test (see test_main.c). */
#ifndef HOST_STUBS_H
#define HOST_STUBS_H

#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include <math.h>

/* ---- HAL ---------------------------------------------------------------- */
typedef enum { HAL_OK = 0x00, HAL_ERROR = 0x01, HAL_BUSY = 0x02, HAL_TIMEOUT = 0x03 } HAL_StatusTypeDef;

typedef enum {
  HAL_UART_STATE_RESET   = 0x00,
  HAL_UART_STATE_READY   = 0x20,
  HAL_UART_STATE_BUSY_TX = 0x21,
  HAL_UART_STATE_BUSY_RX = 0x22,
} HAL_UART_StateTypeDef;

typedef struct { int unused; } USART_TypeDef;
typedef struct {
  USART_TypeDef *Instance;
  volatile HAL_UART_StateTypeDef gState;   /* TX state */
  volatile HAL_UART_StateTypeDef RxState;  /* RX state */
} UART_HandleTypeDef;

typedef struct { int unused; } SAI_Block_TypeDef;
typedef struct { SAI_Block_TypeDef *Instance; } SAI_HandleTypeDef;

extern USART_TypeDef host_usart2_regs, host_lpuart1_regs;
extern SAI_Block_TypeDef host_sai1a_regs;
#define USART2       (&host_usart2_regs)
#define LPUART1      (&host_lpuart1_regs)
#define SAI1_Block_A (&host_sai1a_regs)

/* Handles that CubeMX declares outside the USER CODE blocks. */
extern UART_HandleTypeDef huart2, hlpuart1;
extern SAI_HandleTypeDef hsai_BlockA1;

HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *huart, const uint8_t *pData, uint16_t Size);
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *huart, uint8_t *pData, uint16_t Size);
HAL_StatusTypeDef HAL_SAI_Transmit_DMA(SAI_HandleTypeDef *hsai, uint8_t *pData, uint16_t Size);

/* HAL weak callbacks that main.c overrides (prototypes as in the HAL headers). */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart);
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart);
void HAL_SAI_TxHalfCpltCallback(SAI_HandleTypeDef *hsai);
void HAL_SAI_TxCpltCallback(SAI_HandleTypeDef *hsai);

/* ---- CMSIS core --------------------------------------------------------- */
void host_disable_irq(void);
void host_enable_irq(void);
#define __disable_irq() host_disable_irq()
#define __enable_irq()  host_enable_irq()

/* ---- CMSIS-RTOS2 -------------------------------------------------------- */
typedef void *osMessageQueueId_t;
typedef enum { osOK = 0, osError = -1, osErrorTimeout = -2, osErrorResource = -3 } osStatus_t;
osStatus_t osMessageQueuePut(osMessageQueueId_t mq_id, const void *msg_ptr, uint8_t msg_prio, uint32_t timeout);
uint32_t osKernelGetTickFreq(void);

/* ---- FreeRTOS ----------------------------------------------------------- */
void host_enter_critical(void);
void host_exit_critical(void);
#define taskENTER_CRITICAL() host_enter_critical()
#define taskEXIT_CRITICAL()  host_exit_critical()

#endif /* HOST_STUBS_H */
