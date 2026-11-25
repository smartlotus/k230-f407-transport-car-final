#ifndef TRANSPORT_VISION_H
#define TRANSPORT_VISION_H

#include "vision_link.h"

/* USART3 HAL callbacks and a value snapshot for application tasks. */
void Vision_RxEvent(uint16_t position);
void Vision_RxError(void);
void Vision_GetDiagnostics(VisionDiagnostics *out);
/* Request a vision mode from a task. This API has no motor side effects. */
bool Vision_RequestScan(VisionScan scan);
void Vision_SetPrior(const VisionPrior *prior);

#endif
