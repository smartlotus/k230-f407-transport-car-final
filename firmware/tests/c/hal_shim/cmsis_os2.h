#ifndef HAL_SHIM_CMSIS_OS2_H
#define HAL_SHIM_CMSIS_OS2_H
#include <stdint.h>
uint32_t osKernelGetTickCount(void);
int osDelay(uint32_t ticks);
int osDelayUntil(uint32_t ticks);
#endif
