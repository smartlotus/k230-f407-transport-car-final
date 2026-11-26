/* HAL shim implementation: virtual tick, scripted UART DMA/byte-IRQ/TX,
 * scripted GPIO levels, and stubs for the car core (test_port_stm32.py). */
#include "stm32f4xx_hal.h"
#include "usart.h"
#include "cmsis_os2.h"
#include <string.h>

/* ---- handles the port expects -----------------------------------------*/
static USART_TypeDef us1, us2, us3, us6;
USART_TypeDef shim_uart4, shim_uart5;
static DMA_Stream_TypeDef dma1rx, dma2rx, dma3rx, dma1tx, dma2tx, dma3tx;
DMA_Stream_TypeDef shim_dma1_s4, shim_dma1_s7, shim_dma2_s6;
static DMA_HandleTypeDef tx1 = {.Instance = &dma1tx};
static DMA_HandleTypeDef tx2 = {.Instance = &dma2tx};
static DMA_HandleTypeDef tx3 = {.Instance = &dma3tx};
DMA_HandleTypeDef hdma_usart1_rx = {.Instance = &dma1rx, .Init.Mode = DMA_NORMAL};
DMA_HandleTypeDef hdma_usart2_rx = {.Instance = &dma2rx, .Init.Mode = DMA_NORMAL};
DMA_HandleTypeDef hdma_usart3_rx = {.Instance = &dma3rx, .Init.Mode = DMA_CIRCULAR};
UART_HandleTypeDef huart1 = {.Instance = &us1, .gState = HAL_UART_STATE_READY,
                             .hdmarx = &hdma_usart1_rx, .hdmatx = &tx1};
UART_HandleTypeDef huart2 = {.Instance = &us2, .gState = HAL_UART_STATE_READY,
                             .hdmarx = &hdma_usart2_rx, .hdmatx = &tx2};
UART_HandleTypeDef huart3 = {.Instance = &us3, .gState = HAL_UART_STATE_READY,
                             .hdmarx = &hdma_usart3_rx, .hdmatx = &tx3};
static UART_HandleTypeDef *const tx_owner[] = {&huart1, &huart2, &huart3};
UART_HandleTypeDef huart6 = {.Instance = &us6, .gState = HAL_UART_STATE_READY};

GPIO_TypeDef shim_gpio_a = {0}, shim_gpio_b = {1}, shim_gpio_c = {2},
             shim_gpio_d = {3}, shim_gpio_e = {4};
static int gpio_level[5][16];
static int gpio_inited[5][16];
static int gpio_pull[5][16];

static uint32_t shim_now;
static uint32_t primask_state;
static int irq_dis, irq_set;         /* every disable must pair with a restore */
uint32_t __get_PRIMASK(void) { return primask_state; }
void __disable_irq(void) { primask_state = 1u; ++irq_dis; }
void __set_PRIMASK(uint32_t primask) { primask_state = primask; ++irq_set; }
int Shim_IrqNesting(void) { return irq_dis - irq_set; }
static int tx_reenter;              /* remaining re-entrant TX-done callbacks */
static int in_tx_cplt;              /* depth guard: at most one level */
void Shim_TxReenter(int n) { tx_reenter = n; }
static void maybe_reenter_txdone(UART_HandleTypeDef *h)
{
    if (tx_reenter > 0 && !in_tx_cplt) {
        --tx_reenter;
        in_tx_cplt = 1;
        HAL_UART_TxCpltCallback(h);   /* ISR fires inside the task's Transmit */
        in_tx_cplt = 0;
    }
}
static uint8_t *rx_dma_buf[8];
static uint16_t rx_dma_size[8];
static uint8_t *rx_it_buf[8];
static UART_HandleTypeDef *slot_map[8];
static int slot(UART_HandleTypeDef *h)
{
    slot_map[0] = &huart1; slot_map[1] = &huart2; slot_map[2] = &huart3;
    slot_map[3] = &huart6;
    for (int i = 0; i < 8; ++i) {
        if (slot_map[i] == h) return i;
        if (!slot_map[i]) { slot_map[i] = h; return i; }
    }
    return -1;
}

uint32_t HAL_GetTick(void) { return shim_now; }
void Shim_SetTick(uint32_t now) { shim_now = now; }
uint32_t osKernelGetTickCount(void) { return shim_now; }
int osDelay(uint32_t t) { shim_now += t; return 0; }
int osDelayUntil(uint32_t t) { shim_now = t; return 0; }

HAL_StatusTypeDef HAL_UART_Init(UART_HandleTypeDef *h)
{
    h->gState = HAL_UART_STATE_READY;
    (void)slot(h);
    for (int i = 0; i < 3; ++i)
        if (tx_owner[i] == h && h->hdmatx) h->hdmatx->Parent = h;  /* __HAL_LINKDMA */
    return HAL_OK;
}
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *h, uint8_t *b, uint16_t n)
{
    const int i = slot(h);
    rx_dma_buf[i] = b; rx_dma_size[i] = n;
    if (h->hdmarx) h->hdmarx->Instance->NDTR = n;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *h, uint8_t *b, uint16_t n)
{
    (void)n;
    rx_it_buf[slot(h)] = b;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *h)
{
    (void)h; return HAL_OK;
}
static uint8_t tx_log[65536];
static size_t tx_log_len;
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *h, const uint8_t *b, uint16_t n)
{
    /* DMA cplt callbacks read hdma->Parent: an unlinked handle is a bug. */
    if (!h->hdmatx || h->hdmatx->Parent != h) return HAL_ERROR;
    h->gState = HAL_UART_STATE_BUSY_TX;
    memcpy(tx_log + tx_log_len, b, n);
    tx_log_len += n;
    maybe_reenter_txdone(h);
    return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *h, const uint8_t *b, uint16_t n)
{
    h->gState = HAL_UART_STATE_BUSY_TX;
    memcpy(tx_log + tx_log_len, b, n);
    tx_log_len += n;
    maybe_reenter_txdone(h);
    return HAL_OK;
}
HAL_StatusTypeDef HAL_DMA_Init(DMA_HandleTypeDef *h) { (void)h; return HAL_OK; }
HAL_StatusTypeDef HAL_DMA_DeInit(DMA_HandleTypeDef *h) { (void)h; return HAL_OK; }
void HAL_GPIO_Init(GPIO_TypeDef *p, GPIO_InitTypeDef *g)
{
    for (int i = 0; i < 16; ++i)
        if (g->Pin & (1u << i)) {
            gpio_inited[p->index][i] = 1;
            gpio_pull[p->index][i] = (int)g->Pull;
        }
}
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *p, uint16_t pin)
{
    for (int i = 0; i < 16; ++i)
        if (pin & (1u << i)) return gpio_level[p->index][i] ? GPIO_PIN_SET : GPIO_PIN_RESET;
    return GPIO_PIN_RESET;
}
void HAL_NVIC_SetPriority(int irq, int a, int b) { (void)irq; (void)a; (void)b; }
void HAL_NVIC_EnableIRQ(int irq) { (void)irq; }
void HAL_UART_IRQHandler(UART_HandleTypeDef *h) { (void)h; }
void HAL_DMA_IRQHandler(DMA_HandleTypeDef *h) { (void)h; }
osThreadId_t osThreadGetId(void) { return (osThreadId_t)1; }
int osThreadSetPriority(osThreadId_t t, osPriority_t p) { (void)t; (void)p; return 0; }

/* ---- test hooks ---------------------------------------------------------*/
void Shim_FeedDma(UART_HandleTypeDef *h, const uint8_t *data, int n)
{
    const int i = slot(h);
    DMA_HandleTypeDef *rx = h->hdmarx;
    const uint16_t used = (uint16_t)(rx_dma_size[i] - rx->Instance->NDTR);
    for (int k = 0; k < n; ++k) rx_dma_buf[i][(used + k) % rx_dma_size[i]] = data[k];
    rx->Instance->NDTR = (uint16_t)(rx_dma_size[i] - ((used + n) % rx_dma_size[i]));
    HAL_UARTEx_RxEventCallback(h, 0);
}
void Shim_FeedByte(UART_HandleTypeDef *h, uint8_t b)
{
    *rx_it_buf[slot(h)] = b;
    HAL_UART_RxCpltCallback(h);
}
void Shim_UartError(UART_HandleTypeDef *h) { HAL_UART_ErrorCallback(h); }
void Shim_TxDone(UART_HandleTypeDef *h) { HAL_UART_TxCpltCallback(h); }
const uint8_t *Shim_TxLog(int *n) { *n = (int)tx_log_len; return tx_log; }
void Shim_TxLogClear(void) { tx_log_len = 0; }
void Shim_GpioSet(GPIO_TypeDef *p, int pin, int level) { gpio_level[p->index][pin] = level; }
int Shim_GpioInited(GPIO_TypeDef *p, int pin) { return gpio_inited[p->index][pin]; }
int Shim_GpioPull(GPIO_TypeDef *p, int pin) { return gpio_pull[p->index][pin]; }


/* ---- car-core stubs (OS_NavigationCallback is never called in tests) -----*/
#include "app/car.h"
void Car_Init(const CarConfig *c, const CarPorts *p) { (void)c; (void)p; }
void Car_Step(void) {}
void CarConfig_Default(CarConfig *out) { memset(out, 0, sizeof(*out)); }
