#ifndef TRANSPORT_PORT_GPIO_H
#define TRANSPORT_PORT_GPIO_H

/* One config-named input pin: "PE3" -> port E pin 3. PortUart-style run-time
 * parsing; names are case-sensitive (lower case is rejected). */
#include "stm32f4xx_hal.h"

#define PORT_PIN_NOPULL 0
#define PORT_PIN_UP     1
#define PORT_PIN_DOWN   2

/* Returns a pin handle >= 0, or -1 on an unparseable name or unsupported port. */
int PortPin_Open(const char *name, int pull);
/* Returns 0/1, or -1 on an invalid handle. */
int PortPin_Read(int pin);

/* 20 ms button debounce over the pin level: a change counts only after it
 * holds for PORT_DEBOUNCE_MS. */
#define PORT_DEBOUNCE_MS 20u
typedef struct { int pin, active_level, stable; uint32_t changed_ms; } PortPinDebounce;
int PortPin_DebounceRead(PortPinDebounce *d, uint32_t now_ms);

#endif
