#ifndef TRANSPORT_CAR_CONFIG_H
#define TRANSPORT_CAR_CONFIG_H

#include "app/car.h"

/* Fills a CarConfig from the generated config_gen.h macros only. Values whose macro is
 * ..._UNKNOWN stay 0 so validation refuses motion. Shared by the ARM build and the host. */
void CarConfig_Default(CarConfig *out);

#endif
