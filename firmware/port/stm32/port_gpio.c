#include "port_gpio.h"
#include <string.h>

typedef struct {
    char letter;
    GPIO_TypeDef *port;
    uint32_t clock;             /* 0: no dedicated clock macro needed here */
} PortEntry;

/* F407 ports actually bonded out on this package; extend when RB-1 needs more. */
static const PortEntry ports[] = {
    {'A', GPIOA, 0}, {'B', GPIOB, 0}, {'C', GPIOC, 0}, {'D', GPIOD, 0},
    {'E', GPIOE, 0},
};

static void port_clock_enable(const GPIO_TypeDef *port)
{
    if (port == GPIOA) __HAL_RCC_GPIOA_CLK_ENABLE();
    else if (port == GPIOB) __HAL_RCC_GPIOB_CLK_ENABLE();
    else if (port == GPIOC) __HAL_RCC_GPIOC_CLK_ENABLE();
    else if (port == GPIOD) __HAL_RCC_GPIOD_CLK_ENABLE();
    else if (port == GPIOE) __HAL_RCC_GPIOE_CLK_ENABLE();
}

static GPIO_TypeDef *pin_port(int pin)
{
    return ports[pin >> 4].port;
}

int PortPin_Open(const char *name, int pull)
{
    if (!name || name[0] != 'P' || strlen(name) < 3) return -1;
    const char letter = name[1];
    const char *digits = name + 2;
    int number = -1;
    for (const char *p = digits; *p; ++p) {
        if (*p < '0' || *p > '9') return -1;   /* no lower-case, no suffixes */
        number = (number < 0 ? 0 : number * 10) + (*p - '0');
    }
    if (number < 0 || number > 15) return -1;
    int index = -1;
    for (unsigned i = 0u; i < sizeof(ports) / sizeof(ports[0]); ++i)
        if (ports[i].letter == letter) index = (int)i;
    if (index < 0) return -1;
    GPIO_TypeDef *port = ports[index].port;
    port_clock_enable(port);
    GPIO_InitTypeDef gpio = {.Pin = (uint16_t)(1u << number),
                             .Mode = GPIO_MODE_INPUT,
                             .Speed = GPIO_SPEED_FREQ_LOW};
    gpio.Pull = pull == PORT_PIN_UP ? GPIO_PULLUP
              : pull == PORT_PIN_DOWN ? GPIO_PULLDOWN : GPIO_NOPULL;
    HAL_GPIO_Init(port, &gpio);
    return (index << 4) | number;
}

int PortPin_Read(int pin)
{
    if (pin < 0 || pin > 0x4F) return -1;
    return HAL_GPIO_ReadPin(pin_port(pin), (uint16_t)(1u << (pin & 0xF))) == GPIO_PIN_SET
           ? 1 : 0;
}

int PortPin_DebounceRead(PortPinDebounce *d, uint32_t now_ms)
{
    const int raw = PortPin_Read(d->pin);
    if (raw < 0) return d->stable;
    if (raw != d->stable) {
        if (!d->changed_ms) {
            d->changed_ms = now_ms ? now_ms : 1u;
        } else if (now_ms - d->changed_ms >= PORT_DEBOUNCE_MS) {
            d->stable = raw;
            d->changed_ms = 0u;
        }
    } else {
        d->changed_ms = 0u;
    }
    return d->stable;
}
