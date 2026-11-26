#ifndef HAL_SHIM_HAL_H
#define HAL_SHIM_HAL_H
/* Minimal HAL shim for firmware/tests/test_port_stm32.py: just the types,
 * constants and entry points port_uart.c/port_gpio.c/port_car.c touch. */
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

typedef enum { HAL_OK = 0, HAL_ERROR } HAL_StatusTypeDef;
#define HAL_UART_STATE_READY  0x20u
#define HAL_UART_STATE_BUSY_TX 0x22u

typedef struct { int dummy; } USART_TypeDef;
typedef struct { volatile uint32_t NDTR; } DMA_Stream_TypeDef;
typedef struct DMA_HandleTypeDef {
    DMA_Stream_TypeDef *Instance;
    struct { uint32_t Channel, Direction, PeriphInc, MemInc, PeriphDataAlignment,
             MemDataAlignment, Mode, Priority, FIFOMode; } Init;
    void *Parent;                    /* the UART (or other peripheral) handle */
} DMA_HandleTypeDef;
typedef struct {
    struct { uint32_t BaudRate, WordLength, StopBits, Parity, Mode, HwFlowCtl,
             OverSampling; } Init;
    USART_TypeDef *Instance;
    uint32_t gState;
    DMA_HandleTypeDef *hdmarx, *hdmatx;
} UART_HandleTypeDef;

#define DMA_NORMAL 0u
#define DMA_CIRCULAR 1u
#define DMA_CHANNEL_4 4u
#define DMA_CHANNEL_5 5u
#define DMA_MEMORY_TO_PERIPH 1u
#define DMA_PERIPH_TO_MEMORY 0u
#define DMA_PINC_DISABLE 0u
#define DMA_MINC_ENABLE 1u
#define DMA_PDATAALIGN_BYTE 0u
#define DMA_MDATAALIGN_BYTE 0u
#define DMA_PRIORITY_LOW 0u
#define DMA_PRIORITY_MEDIUM 1u
#define DMA_PRIORITY_HIGH 2u
#define DMA_FIFOMODE_DISABLE 0u
extern DMA_Stream_TypeDef shim_dma1_s4, shim_dma1_s7, shim_dma2_s6;
#define DMA1_Stream4 (&shim_dma1_s4)
#define DMA1_Stream7 (&shim_dma1_s7)
#define DMA2_Stream6 (&shim_dma2_s6)
#define __HAL_LINKDMA(h, field, dma) do { (h)->field = (dma); } while (0)
typedef enum { DMA1_Stream4_IRQn = 15, DMA1_Stream7_IRQn = 17, DMA2_Stream6_IRQn = 68 } PortIrqn;
#define IRQn_Type int
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __set_PRIMASK(uint32_t primask);
#define UART_WORDLENGTH_8B 0u
#define UART_STOPBITS_1 0u
#define UART_PARITY_NONE 0u
#define UART_MODE_TX_RX 0u
#define UART_HWCONTROL_NONE 0u
#define UART_OVERSAMPLING_16 0u
#define __HAL_DMA_GET_COUNTER(h) ((h)->Instance->NDTR)

typedef struct { int index; } GPIO_TypeDef;
typedef struct { uint16_t Pin; uint32_t Mode, Pull, Speed, Alternate; } GPIO_InitTypeDef;
typedef enum { GPIO_PIN_RESET = 0, GPIO_PIN_SET } GPIO_PinState;
#define GPIO_MODE_INPUT 0u
#define GPIO_MODE_AF_PP 2u
#define GPIO_NOPULL 0u
#define GPIO_PULLUP 1u
#define GPIO_PULLDOWN 2u
#define GPIO_SPEED_FREQ_LOW 0u
#define GPIO_SPEED_FREQ_VERY_HIGH 3u
#define GPIO_AF8_UART4 8u
#define GPIO_AF8_UART5 8u
#define GPIO_PIN(n) ((uint16_t)(1u << (n)))
#define GPIO_PIN_0  GPIO_PIN(0)
#define GPIO_PIN_1  GPIO_PIN(1)
#define GPIO_PIN_2  GPIO_PIN(2)
#define GPIO_PIN_12 GPIO_PIN(12)
extern GPIO_TypeDef shim_gpio_a, shim_gpio_b, shim_gpio_c, shim_gpio_d, shim_gpio_e;
#define GPIOA (&shim_gpio_a)
#define GPIOB (&shim_gpio_b)
#define GPIOC (&shim_gpio_c)
#define GPIOD (&shim_gpio_d)
#define GPIOE (&shim_gpio_e)
extern USART_TypeDef shim_uart4, shim_uart5;
#define UART4 (&shim_uart4)
#define UART5 (&shim_uart5)
enum { UART4_IRQn = 52, UART5_IRQn = 53 };
#define __HAL_RCC_GPIOA_CLK_ENABLE() do { } while (0)
#define __HAL_RCC_GPIOB_CLK_ENABLE() do { } while (0)
#define __HAL_RCC_GPIOC_CLK_ENABLE() do { } while (0)
#define __HAL_RCC_GPIOD_CLK_ENABLE() do { } while (0)
#define __HAL_RCC_GPIOE_CLK_ENABLE() do { } while (0)
#define __HAL_RCC_UART4_CLK_ENABLE() do { } while (0)
#define __HAL_RCC_UART5_CLK_ENABLE() do { } while (0)

uint32_t HAL_GetTick(void);
HAL_StatusTypeDef HAL_UART_Init(UART_HandleTypeDef *h);
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *h, uint8_t *b, uint16_t n);
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *h, uint8_t *b, uint16_t n);
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *h, const uint8_t *b, uint16_t n);
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *h, const uint8_t *b, uint16_t n);
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *h);
HAL_StatusTypeDef HAL_DMA_Init(DMA_HandleTypeDef *h);
HAL_StatusTypeDef HAL_DMA_DeInit(DMA_HandleTypeDef *h);
void HAL_GPIO_Init(GPIO_TypeDef *p, GPIO_InitTypeDef *g);
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *p, uint16_t pin);
void HAL_NVIC_SetPriority(int irq, int a, int b);
void HAL_NVIC_EnableIRQ(int irq);
void HAL_UART_IRQHandler(UART_HandleTypeDef *h);
void HAL_DMA_IRQHandler(DMA_HandleTypeDef *h);
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *h);

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *h, uint16_t size);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *h);
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *h);

#endif
