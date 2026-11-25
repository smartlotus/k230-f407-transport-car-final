#include "Moto.h"
#include "Gimbal.h"
#include "bsp_usart.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"
#include "Chassis.h"
#include "usart.h"

#define GIMBAL_INTERVAL_MS 20u

#ifndef TRANSPORT_LEGACY_MOTOR_OUTPUT
#define TRANSPORT_LEGACY_MOTOR_OUTPUT 0
#endif

void OS_MotorCallback(void *argument)
{
    (void)argument;
#if TRANSPORT_LEGACY_MOTOR_OUTPUT
    uint32_t last_gimbal = HAL_GetTick();
    for (;;) {
        float wheels[4];
        float yaw, lift;
        taskENTER_CRITICAL();
        for (unsigned i = 0; i < 4u; ++i) wheels[i] = chassis.motor[i].targetSpeed;
        yaw = gimbal.yawMotor.targetPulse;
        lift = gimbal.liftMotor.targetPulse;
        taskEXIT_CRITICAL();

        (void)set_chassis_ctrl(&huart1, wheels[0], wheels[1], wheels[2], wheels[3]);
        const uint32_t now = HAL_GetTick();
        if (now - last_gimbal >= GIMBAL_INTERVAL_MS && set_gimbal_ctrl(&huart2, yaw, lift) == HAL_OK) {
            last_gimbal = now;
        }
        osDelay(1u);
    }
#else
    for (;;) osDelay(1000u);
#endif
}
