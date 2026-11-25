#include "bsp_usart.h"
#include "usart.h"
#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <string.h>

UART_HandleTypeDef huart1, huart2, huart3, huart6;
static const uint8_t *active[2];
static uint16_t length[2];
static bool reject_next;
static unsigned rx_position, errors, radar_errors;

HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *uart, const uint8_t *data, uint16_t size)
{
    assert(uart->gState == HAL_UART_STATE_READY);
    if (reject_next) {
        reject_next = false;
        return HAL_BUSY;
    }
    const unsigned bus = uart == &huart1 ? 0 : 1;
    active[bus] = data;
    length[bus] = size;
    uart->gState = HAL_UART_STATE_BUSY_TX;
    return HAL_OK;
}

void Vision_RxEvent(uint16_t position) { rx_position = position; }
void Vision_RxError(void) { ++errors; }

void RadarBoard_UartError(void) { ++radar_errors; }

int main(void)
{
    const uint8_t wheel_first[] = {1, 0xF6, 0, 0, 100, 0, 0, 0x6B};
    const uint8_t yaw_first[] = {5, 0xFD, 1, 0, 150, 200, 0, 0, 0, 42, 1, 0, 0x6B};
    assert(set_chassis_ctrl(&huart1, -100, 9000, 0, 0) == HAL_OK);
    assert(set_gimbal_ctrl(&huart2, 42, 80) == HAL_OK);
    assert(length[0] == sizeof(wheel_first) && length[1] == sizeof(yaw_first));
    assert(set_chassis_ctrl(&huart1, 77, 77, 77, 77) == HAL_BUSY);
    assert(set_gimbal_ctrl(&huart2, 77, 77) == HAL_BUSY);
    assert(!memcmp(active[0], wheel_first, sizeof(wheel_first)));
    assert(!memcmp(active[1], yaw_first, sizeof(yaw_first)));

    huart1.gState = HAL_UART_STATE_READY;
    reject_next = true;
    assert(set_chassis_ctrl(&huart1, -100, 9000, 0, 0) == HAL_BUSY);
    assert(set_chassis_ctrl(&huart1, -100, 9000, 0, 0) == HAL_OK);
    assert(active[0][0] == 2 && active[0][3] == 0x0B && active[0][4] == 0xB8);
    huart1.gState = HAL_UART_STATE_READY;
    assert(set_chassis_ctrl(&huart1, NAN, 1, 2, 3) == HAL_OK);
    assert(active[0][0] == 3 && active[0][3] == 0 && active[0][4] == 0);

    huart2.gState = HAL_UART_STATE_READY;
    assert(set_gimbal_ctrl(&huart2, 42, INFINITY) == HAL_ERROR);
    assert(set_gimbal_ctrl(&huart2, 42, -80) == HAL_OK);
    assert(active[1][0] == 6 && active[1][2] == 0 && active[1][9] == 80);
    HAL_UARTEx_RxEventCallback(&huart1, 12);
    HAL_UARTEx_RxEventCallback(&huart3, 68);
    HAL_UART_ErrorCallback(&huart2);
    HAL_UART_ErrorCallback(&huart6);
    assert(radar_errors == 1);
    HAL_UART_ErrorCallback(&huart3);
    assert(rx_position == 68 && errors == 1);
    return 0;
}
