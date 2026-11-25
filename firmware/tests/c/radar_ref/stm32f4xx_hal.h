/* Host shim of the few STM32F4 HAL names the original radar client touches.
 * It lets docs/hardware/radar/original/radar_v6.c and radar_startup.c build
 * unmodified on a PC. Behaviour lives in radar_ref_host.c. */
#ifndef RADAR_REF_HAL_SHIM_H
#define RADAR_REF_HAL_SHIM_H

#include <stdbool.h>
#include <stdint.h>

typedef enum { HAL_OK = 0, HAL_ERROR = 1 } HAL_StatusTypeDef;

typedef struct { uint32_t CR, NDTR; } DMA_Stream_TypeDef;
typedef struct { uint32_t SR, DR, CR3; } USART_TypeDef;

typedef enum {
    HAL_DMA_STATE_RESET = 0, HAL_DMA_STATE_READY = 1, HAL_DMA_STATE_BUSY = 2
} HAL_DMA_StateTypeDef;
typedef struct { uint32_t Mode; } DMA_InitTypeDef;
typedef struct {
    DMA_Stream_TypeDef *Instance;
    DMA_InitTypeDef Init;
    HAL_DMA_StateTypeDef State;
    uint32_t ErrorCode;
} DMA_HandleTypeDef;

typedef enum {
    HAL_UART_STATE_RESET = 0x00, HAL_UART_STATE_READY = 0x20, HAL_UART_STATE_BUSY_RX = 0x22
} HAL_UART_StateTypeDef;
typedef struct {
    USART_TypeDef *Instance;
    DMA_HandleTypeDef *hdmarx, *hdmatx;
    HAL_UART_StateTypeDef RxState;
    uint16_t RxXferCount;
    uint32_t ReceptionType, ErrorCode;
} UART_HandleTypeDef;

#define DMA_SxCR_EN 0x1u
#define USART_CR3_DMAR 0x40u
#define DMA_CIRCULAR 0x100u
#define DMA_IT_HT 0x8u
#define HAL_DMA_ERROR_NONE 0u
#define HAL_UART_ERROR_NONE 0u
#define HAL_UART_RECEPTION_STANDARD 0u

#define CLEAR_BIT(REG, BIT) ((REG) &= ~(BIT))
#define __HAL_DMA_GET_TC_FLAG_INDEX(h) ((void)(h), 0u)
#define __HAL_DMA_GET_HT_FLAG_INDEX(h) ((void)(h), 0u)
#define __HAL_DMA_GET_TE_FLAG_INDEX(h) ((void)(h), 0u)
#define __HAL_DMA_GET_DME_FLAG_INDEX(h) ((void)(h), 0u)
#define __HAL_DMA_GET_FE_FLAG_INDEX(h) ((void)(h), 0u)
#define __HAL_DMA_CLEAR_FLAG(h, flags) ((void)(h), (void)(flags))
#define __HAL_DMA_DISABLE(h) ((h)->Instance->CR &= ~DMA_SxCR_EN)
#define __HAL_DMA_DISABLE_IT(h, it) ((void)(h))
#define __HAL_DMA_GET_COUNTER(h) ((h)->Instance->NDTR)
#define __HAL_UART_CLEAR_PEFLAG(h) ((void)(h))

HAL_StatusTypeDef HAL_DMA_Abort(DMA_HandleTypeDef *dma);
HAL_DMA_StateTypeDef HAL_DMA_GetState(DMA_HandleTypeDef *dma);
uint32_t HAL_DMA_GetError(DMA_HandleTypeDef *dma);
HAL_StatusTypeDef HAL_DMA_DeInit(DMA_HandleTypeDef *dma);
HAL_StatusTypeDef HAL_DMA_Init(DMA_HandleTypeDef *dma);
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *uart);
HAL_StatusTypeDef HAL_UART_AbortTransmit(UART_HandleTypeDef *uart);
HAL_StatusTypeDef HAL_UART_Receive_DMA(UART_HandleTypeDef *uart, uint8_t *data, uint16_t size);
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *uart, uint8_t *data, uint16_t size);
uint32_t HAL_GetTick(void);

static inline uint32_t __get_PRIMASK(void) { return 0u; }
static inline void __disable_irq(void) {}
static inline void __enable_irq(void) {}

#endif
