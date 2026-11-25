#ifndef TRANSPORT_HOST_HAL_H
#define TRANSPORT_HOST_HAL_H

#include <stdint.h>

typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY } HAL_StatusTypeDef;
enum { HAL_UART_STATE_READY, HAL_UART_STATE_BUSY_TX };
typedef struct { unsigned gState; } UART_HandleTypeDef;

HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *uart, const uint8_t *data, uint16_t size);
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *uart, uint16_t size);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart);

#endif
