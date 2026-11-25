#include "bsp_usart.h"
#include "Vision.h"
#include "TransportBoard.h"
#include "usart.h"
#include <math.h>

#define MOTOR_CHECKSUM 0x6Bu
#define MAX_SPEED_RPM 3000.0f

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
    if (huart == &huart3) Vision_RxEvent(size);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart3) Vision_RxError();
    if (huart == &huart6) RadarBoard_UartError();
}

HAL_StatusTypeDef set_chassis_ctrl(UART_HandleTypeDef *huart, float v1, float v2, float v3, float v4)
{
    static uint8_t step;
    static uint8_t tx[8];
    if (huart != &huart1) return HAL_ERROR;
    if (huart->gState != HAL_UART_STATE_READY) return HAL_BUSY;

    const float speeds[4] = {v1, v2, v3, v4};
    const bool finite = isfinite(v1) && isfinite(v2) && isfinite(v3) && isfinite(v4);
    const float speed = finite ? speeds[step] : 0.0f;
    const uint16_t rpm = (uint16_t)(fminf(fabsf(speed), MAX_SPEED_RPM) + 0.5f);
    tx[0] = (uint8_t)(step + 1u);
    tx[1] = 0xF6u;
    tx[2] = speed >= 0.0f ? 1u : 0u;
    tx[3] = (uint8_t)(rpm >> 8);
    tx[4] = (uint8_t)rpm;
    tx[5] = 0u;
    tx[6] = 0u;
    tx[7] = MOTOR_CHECKSUM;
    const HAL_StatusTypeDef result = HAL_UART_Transmit_DMA(huart, tx, sizeof(tx));
    if (result == HAL_OK) step = (uint8_t)((step + 1u) & 3u);
    return result;
}

HAL_StatusTypeDef set_gimbal_ctrl(UART_HandleTypeDef *huart, float yaw_pulse, float lift_pulse)
{
    static uint8_t axis;
    static uint8_t tx[13];
    if (huart != &huart2) return HAL_ERROR;
    if (huart->gState != HAL_UART_STATE_READY) return HAL_BUSY;

    const float target = axis == 0u ? yaw_pulse : lift_pulse;
    const double absolute = fabs((double)target);
    if (!isfinite(target) || absolute > (double)UINT32_MAX - 0.5) return HAL_ERROR;
    const uint32_t pulses = (uint32_t)(absolute + 0.5);
    const uint16_t rpm = axis == 0u ? 150u : 300u;
    tx[0] = (uint8_t)(5u + axis);
    tx[1] = 0xFDu;
    tx[2] = target >= 0.0f ? 1u : 0u;
    tx[3] = (uint8_t)(rpm >> 8);
    tx[4] = (uint8_t)rpm;
    tx[5] = 200u;
    tx[6] = (uint8_t)(pulses >> 24);
    tx[7] = (uint8_t)(pulses >> 16);
    tx[8] = (uint8_t)(pulses >> 8);
    tx[9] = (uint8_t)pulses;
    tx[10] = 1u;
    tx[11] = 0u;
    tx[12] = MOTOR_CHECKSUM;
    const HAL_StatusTypeDef result = HAL_UART_Transmit_DMA(huart, tx, sizeof(tx));
    if (result == HAL_OK) axis ^= 1u;
    return result;
}
