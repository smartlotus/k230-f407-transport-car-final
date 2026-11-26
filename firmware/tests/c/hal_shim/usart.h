#ifndef HAL_SHIM_USART_H
#define HAL_SHIM_USART_H
#include "stm32f4xx_hal.h"
extern UART_HandleTypeDef huart1, huart2, huart3, huart6;
extern DMA_HandleTypeDef hdma_usart1_rx, hdma_usart2_rx, hdma_usart3_rx;
#endif
