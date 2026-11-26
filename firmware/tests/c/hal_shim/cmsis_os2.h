#ifndef HAL_SHIM_CMSIS_OS2_H
#define HAL_SHIM_CMSIS_OS2_H
#include <stdint.h>
uint32_t osKernelGetTickCount(void);
int osDelay(uint32_t ticks);
int osDelayUntil(uint32_t ticks);
#endif

typedef void *osThreadId_t;
typedef enum { osPriorityNormal = 24, osPriorityAboveNormal = 32 } osPriority_t;
osThreadId_t osThreadGetId(void);
int osThreadSetPriority(osThreadId_t t, osPriority_t p);
