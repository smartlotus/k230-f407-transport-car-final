/* Config-named UART channels for the STM32F407 port (see port_uart.h). */
#include "port_uart.h"
#include "usart.h"
#include <string.h>

typedef struct {
    UART_HandleTypeDef *uart;
    DMA_HandleTypeDef  *rx_dma;     /* NULL: byte-interrupt ring */
    uint8_t  rx[PORT_UART_RX_BYTES];
    uint8_t  tx[PORT_UART_TX_BYTES];
    volatile uint16_t rx_head, rx_tail;  /* IRQ-ring offsets (unused with DMA) */
    volatile uint16_t dma_tail;          /* task-side offset into rx[] */
    volatile uint8_t  rx_started, failed, rx_event;
    volatile uint8_t  rx_irq_byte;
    uint8_t  port_owned;
    uint8_t *q;                       /* TX block queue storage (EnableTxQueue) */
    size_t   q_cap, q_head, q_len;
    uint32_t last_retry;
    PortUartStats stats;
    char name[8];
} PortUart;

static PortUart chans[PORT_UART_MAX_CHANNELS];
static UART_HandleTypeDef huart4, huart5;   /* port-owned, Cube does not know them */
/* Port-owned TX DMA for the UARTs the Cube project left without one.
 * Free streams (Cube takes DMA1 1,3,5,6 and DMA2 2,7): UART4_TX -> DMA1 S4
 * (ch 4), UART5_TX -> DMA1 S7 (ch 4), USART6_TX -> DMA2 S6 (ch 5). */
static DMA_HandleTypeDef hdma_uart4_tx, hdma_uart5_tx, hdma_usart6_tx;

static DMA_HandleTypeDef *port_tx_dma(UART_HandleTypeDef *uart,
                                      DMA_HandleTypeDef *h, DMA_Stream_TypeDef *s,
                                      uint32_t channel, IRQn_Type irqn)
{
    memset(h, 0, sizeof(*h));
    h->Instance = s;
    h->Init.Channel = channel;
    h->Init.Direction = DMA_MEMORY_TO_PERIPH;
    h->Init.PeriphInc = DMA_PINC_DISABLE;
    h->Init.MemInc = DMA_MINC_ENABLE;
    h->Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    h->Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    h->Init.Mode = DMA_NORMAL;
    h->Init.Priority = DMA_PRIORITY_HIGH;
    h->Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(h) != HAL_OK) return NULL;
    h->Parent = uart;   /* __HAL_LINKDMA in reverse: DMA cplt callbacks need it */
    HAL_NVIC_SetPriority(irqn, 5, 0);
    HAL_NVIC_EnableIRQ(irqn);
    return h;
}

void DMA1_Stream4_IRQHandler(void) { HAL_DMA_IRQHandler(&hdma_uart4_tx); }
void DMA1_Stream7_IRQHandler(void) { HAL_DMA_IRQHandler(&hdma_uart5_tx); }
void DMA2_Stream6_IRQHandler(void) { HAL_DMA_IRQHandler(&hdma_usart6_tx); }

static PortUart *channel_of(unsigned channel)
{
    return channel < PORT_UART_MAX_CHANNELS && chans[channel].uart ? &chans[channel] : NULL;
}

static PortUart *channel_by_uart(UART_HandleTypeDef *huart)
{
    for (unsigned i = 0u; i < PORT_UART_MAX_CHANNELS; ++i)
        if (chans[i].uart == huart) return &chans[i];
    return NULL;
}

/* ---- UART4 / UART5: the port owns clock, GPIO AF8, NVIC and the handlers -*/

static bool port_uart_hw_init(UART_HandleTypeDef *huart,
                              USART_TypeDef *inst, unsigned baud)
{
    GPIO_InitTypeDef gpio = {.Mode = GPIO_MODE_AF_PP, .Pull = GPIO_PULLUP,
                             .Speed = GPIO_SPEED_FREQ_VERY_HIGH};
    if (inst == UART4) {
        __HAL_RCC_UART4_CLK_ENABLE();
        __HAL_RCC_GPIOA_CLK_ENABLE();
        gpio.Pin = GPIO_PIN_0 | GPIO_PIN_1;      /* PA0 TX, PA1 RX */
        gpio.Alternate = GPIO_AF8_UART4;
        HAL_GPIO_Init(GPIOA, &gpio);
    } else if (inst == UART5) {
        __HAL_RCC_UART5_CLK_ENABLE();
        __HAL_RCC_GPIOC_CLK_ENABLE();
        __HAL_RCC_GPIOD_CLK_ENABLE();
        gpio.Pin = GPIO_PIN_12;                /* PC12 TX */
        gpio.Alternate = GPIO_AF8_UART5;
        HAL_GPIO_Init(GPIOC, &gpio);
        gpio.Pin = GPIO_PIN_2;                 /* PD2 RX */
        HAL_GPIO_Init(GPIOD, &gpio);
    } else {
        return false;
    }
    memset(huart, 0, sizeof(*huart));
    huart->Instance = inst;
    huart->Init.BaudRate = baud;
    huart->Init.WordLength = UART_WORDLENGTH_8B;
    huart->Init.StopBits = UART_STOPBITS_1;
    huart->Init.Parity = UART_PARITY_NONE;
    huart->Init.Mode = UART_MODE_TX_RX;
    huart->Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart->Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(huart) != HAL_OK) return false;
    HAL_NVIC_SetPriority(inst == UART4 ? UART4_IRQn : UART5_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(inst == UART4 ? UART4_IRQn : UART5_IRQn);
    return true;
}

void UART4_IRQHandler(void) { HAL_UART_IRQHandler(&huart4); }
void UART5_IRQHandler(void) { HAL_UART_IRQHandler(&huart5); }

/* The queue state below is shared between task context (PortUart_Queue/Tick)
 * and the TX-complete ISR (PortUart_OnTxDone): mask interrupts for the
 * bookkeeping windows. */
static inline uint32_t irq_lock(void)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}
static inline void irq_unlock(uint32_t primask) { __set_PRIMASK(primask); }

/* ---- RX ------------------------------------------------------------*/

static void rx_start(PortUart *c)
{
    c->rx_tail = c->rx_head = c->dma_tail = 0u;
    c->failed = 0u;
    c->rx_event = 0u;
    if (c->rx_dma) {
        if (c->rx_dma->Init.Mode != DMA_CIRCULAR) {
            /* Cube set the stream to NORMAL; the port needs a ring. */
            (void)HAL_DMA_DeInit(c->rx_dma);
            c->rx_dma->Init.Mode = DMA_CIRCULAR;
            if (HAL_DMA_Init(c->rx_dma) != HAL_OK) {
                c->failed = 1u;
                return;
            }
        }
        (void)HAL_UART_AbortReceive(c->uart);
        c->rx_started =
            HAL_UARTEx_ReceiveToIdle_DMA(c->uart, c->rx, PORT_UART_RX_BYTES) == HAL_OK;
    } else {
        (void)HAL_UART_AbortReceive(c->uart);
        c->rx_started =
            HAL_UART_Receive_IT(c->uart, (uint8_t *)&c->rx_irq_byte, 1u) == HAL_OK;
    }
    if (!c->rx_started) c->failed = 1u;
    else ++c->stats.restarts;
}

static uint16_t rx_write_pos(const PortUart *c)
{
    if (c->rx_dma)
        return (uint16_t)((PORT_UART_RX_BYTES - __HAL_DMA_GET_COUNTER(c->rx_dma))
                          & (PORT_UART_RX_BYTES - 1u));
    return c->rx_head;
}

/* ---- API ------------------------------------------------------------*/

int PortUart_Open(unsigned channel, const char *name, unsigned baud)
{
    if (channel >= PORT_UART_MAX_CHANNELS || !name) return 0;
    PortUart *c = &chans[channel];
    memset(c, 0, sizeof(*c));
    if (!strcmp(name, "USART1")) {
        c->uart = &huart1; c->rx_dma = &hdma_usart1_rx;
    } else if (!strcmp(name, "USART2")) {
        c->uart = &huart2; c->rx_dma = &hdma_usart2_rx;
    } else if (!strcmp(name, "USART3")) {
        c->uart = &huart3; c->rx_dma = &hdma_usart3_rx;
    } else if (!strcmp(name, "USART6")) {
        c->uart = &huart6;
        {
            DMA_HandleTypeDef *d =
                port_tx_dma(c->uart, &hdma_usart6_tx, DMA2_Stream6,
                            DMA_CHANNEL_5, DMA2_Stream6_IRQn);
            if (d) c->uart->hdmatx = d;   /* failure keeps interrupt TX */
        }
    } else if (!strcmp(name, "UART4")) {
        if (!port_uart_hw_init(&huart4, UART4, baud)) return 0;
        c->uart = &huart4; c->port_owned = 1u;
        {
            DMA_HandleTypeDef *d =
                port_tx_dma(c->uart, &hdma_uart4_tx, DMA1_Stream4,
                            DMA_CHANNEL_4, DMA1_Stream4_IRQn);
            if (d) c->uart->hdmatx = d;
        }
    } else if (!strcmp(name, "UART5")) {
        if (!port_uart_hw_init(&huart5, UART5, baud)) return 0;
        c->uart = &huart5; c->port_owned = 1u;
        {
            DMA_HandleTypeDef *d =
                port_tx_dma(c->uart, &hdma_uart5_tx, DMA1_Stream7,
                            DMA_CHANNEL_4, DMA1_Stream7_IRQn);
            if (d) c->uart->hdmatx = d;
        }
    } else {
        return 0;
    }
    if (!c->port_owned) {   /* Cube MX init ran at its own baud: retarget it */
        c->uart->Init.BaudRate = baud;
        if (HAL_UART_Init(c->uart) != HAL_OK) return 0;
    }
    if (strlen(name) >= sizeof(c->name)) return 0;
    strcpy(c->name, name);
    c->last_retry = HAL_GetTick();
    rx_start(c);
    return 1;
}

size_t PortUart_Read(unsigned channel, uint8_t *buffer, size_t capacity)
{
    PortUart *c = channel_of(channel);
    if (!c || c->failed || !c->rx_started) return 0u;
    if (c->rx_dma) {
        if (c->rx_event) c->rx_event = 0u;
        const uint16_t head = rx_write_pos(c);
        const uint16_t avail = (uint16_t)((head - c->dma_tail) & (PORT_UART_RX_BYTES - 1u));
        size_t n = capacity < avail ? capacity : avail;
        uint16_t pos = c->dma_tail;
        for (size_t i = 0u; i < n; ++i) {
            buffer[i] = c->rx[pos];
            pos = (uint16_t)((pos + 1u) & (PORT_UART_RX_BYTES - 1u));
        }
        c->dma_tail = pos;
        c->stats.rx_bytes += n;
        return n;
    }
    size_t n = 0u;
    while (n < capacity && c->rx_tail != c->rx_head) {
        buffer[n++] = c->rx[c->rx_tail];
        c->rx_tail = (uint16_t)((c->rx_tail + 1u) & (PORT_UART_RX_BYTES - 1u));
    }
    c->stats.rx_bytes += n;
    return n;
}

int PortUart_Write(unsigned channel, const uint8_t *data, size_t size)
{
    PortUart *c = channel_of(channel);
    if (!c || c->failed || !c->rx_started || !size || size > PORT_UART_TX_BYTES ||
        c->uart->gState != HAL_UART_STATE_READY) {
        return 0;   /* previous transmission still in flight, or UART not running */
    }
    memcpy(c->tx, data, size);
    const HAL_StatusTypeDef st = c->uart->hdmatx
        ? HAL_UART_Transmit_DMA(c->uart, c->tx, (uint16_t)size)
        : HAL_UART_Transmit_IT(c->uart, c->tx, (uint16_t)size);
    if (st != HAL_OK) return 0;
    c->stats.tx_bytes += size;
    return 1;
}

/* ---- TX block queue ----------------------------------------------------*/

static void txq_pump(PortUart *c)
{
    /* One chunk in flight per channel; the whole decision runs under the mask
     * so an ISR pump cannot interleave with a task-side one. */
    const uint32_t m = irq_lock();
    if (!c->q || !c->q_len || c->failed || !c->rx_started ||
        c->uart->gState != HAL_UART_STATE_READY) {
        irq_unlock(m);
        return;
    }
    size_t n = c->q_len;
    if (n > c->q_cap - c->q_head) n = c->q_cap - c->q_head;   /* contiguous run */
    const uint8_t *chunk = c->q + c->q_head;
    /* Commit the chunk before handing it to HAL: a TX-complete ISR nested
     * inside the transmit call can legitimately pump the remainder. */
    c->q_head = (c->q_head + n) % c->q_cap;
    c->q_len -= n;
    c->stats.tx_bytes += n;
    const HAL_StatusTypeDef st = c->uart->hdmatx
        ? HAL_UART_Transmit_DMA(c->uart, (uint8_t *)chunk, (uint16_t)n)
        : HAL_UART_Transmit_IT(c->uart, (uint8_t *)chunk, (uint16_t)n);
    if (st != HAL_OK) {   /* nothing was transmitted: take the chunk back */
        c->q_head = (c->q_head + c->q_cap - n) % c->q_cap;
        c->q_len += n;
        c->stats.tx_bytes -= n;
    }
    irq_unlock(m);
}

int PortUart_EnableTxQueue(unsigned channel, uint8_t *storage, size_t bytes)
{
    PortUart *c = channel_of(channel);
    if (!c || !storage || !bytes) return 0;
    c->q = storage;
    c->q_cap = bytes;
    c->q_head = c->q_len = 0u;
    return 1;
}

int PortUart_Queue(unsigned channel, const uint8_t *data, size_t size)
{
    PortUart *c = channel_of(channel);
    if (!c || !c->q || !size) return 0;
    const uint32_t m = irq_lock();
    if (c->failed || size > c->q_cap - c->q_len) {
        irq_unlock(m);
        return 0;
    }
    const size_t tail = (c->q_head + c->q_len) % c->q_cap;
    const size_t first = size < c->q_cap - tail ? size : c->q_cap - tail;
    memcpy(c->q + tail, data, first);
    memcpy(c->q, data + first, size - first);
    c->q_len += size;
    irq_unlock(m);
    txq_pump(c);
    return 1;
}

void PortUart_OnTxDone(UART_HandleTypeDef *huart)
{
    PortUart *c = channel_by_uart(huart);
    if (c) txq_pump(c);
}

void PortUart_Tick(unsigned channel, uint32_t now_ms)
{
    PortUart *c = channel_of(channel);
    if (!c) return;
    txq_pump(c);    /* a missed TX-complete doorbell does not stall the queue */
    if ((!c->rx_started || c->failed) && now_ms - c->last_retry >= PORT_UART_RETRY_MS) {
        c->last_retry = now_ms;
        rx_start(c);
    }
}

const PortUartStats *PortUart_Stats(unsigned channel)
{
    PortUart *c = channel_of(channel);
    return c ? &c->stats : NULL;
}

int PortUart_Failed(unsigned channel)
{
    PortUart *c = channel_of(channel);
    return c ? (int)c->failed : 0;
}

/* ---- HAL callbacks ----------------------------------------------------*/

void PortUart_OnRxEvent(UART_HandleTypeDef *huart, uint16_t size)
{
    (void)size;
    PortUart *c = channel_by_uart(huart);
    if (c) c->rx_event = 1u;
}

void PortUart_OnError(UART_HandleTypeDef *huart)
{
    PortUart *c = channel_by_uart(huart);
    if (c) {
        c->failed = 1u;
        c->rx_started = 0u;
        ++c->stats.errors;
    }
}

void PortUart_OnRxByte(UART_HandleTypeDef *huart)
{
    PortUart *c = channel_by_uart(huart);
    if (!c || c->rx_dma) return;
    const uint16_t next = (uint16_t)((c->rx_head + 1u) & (PORT_UART_RX_BYTES - 1u));
    if (next == c->rx_tail) {
        ++c->stats.rx_overruns;     /* ring full: drop the byte */
    } else {
        c->rx[c->rx_head] = c->rx_irq_byte;
        c->rx_head = next;
    }
    (void)HAL_UART_Receive_IT(c->uart, (uint8_t *)&c->rx_irq_byte, 1u);
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
    PortUart_OnRxEvent(huart, size);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    PortUart_OnError(huart);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    PortUart_OnRxByte(huart);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    huart->gState = HAL_UART_STATE_READY;
    PortUart_OnTxDone(huart);
}
