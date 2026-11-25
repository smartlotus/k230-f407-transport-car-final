#ifndef TRANSPORT_BSP_USART_H
#define TRANSPORT_BSP_USART_H

#include "main.h"

/* MotorTask owns these transmitters. A busy DMA never consumes a wheel or axis slot. */
HAL_StatusTypeDef set_chassis_ctrl(UART_HandleTypeDef *huart, float v1, float v2, float v3, float v4);
HAL_StatusTypeDef set_gimbal_ctrl(UART_HandleTypeDef *huart, float yaw_pulse, float lift_pulse);

#endif
