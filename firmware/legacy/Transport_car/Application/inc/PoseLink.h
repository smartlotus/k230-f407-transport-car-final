#ifndef TRANSPORT_POSE_LINK_H
#define TRANSPORT_POSE_LINK_H

#include "PoseFusion.h"
#include "vision_link.h"

/* Convert sender-reported age and the transport allowance to the F407 time base. */
bool PoseFusion_FieldFix(PoseFusion *f, const VisionFieldPose *v, uint16_t profile, uint32_t now_ms);

#endif
