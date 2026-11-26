#ifndef TRANSPORT_PORT_UART_H
#define TRANSPORT_PORT_UART_H

/* Byte channel over one HAL UART, named from a config string.
 *
 * USART1/USART2/USART3/USART6 use the Cube handles (huart1/2/3/6). Where the
 * Cube project gives the UART an RX DMA stream (1/2/3) the port runs a circular
 * DMA ring; elsewhere (USART6, and the port-initialised UART4 PA0/PA1 and
 * UART5 PC12/PD2, both AF8) RX is byte interrupts into a software ring. TX is
 * DMA where the handle has hdmatx, otherwise interrupt-driven. After a UART
 * error the channel restarts every 20 ms from PortUart_Tick. */
#include "stm32f4xx_hal.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define PORT_UART_MAX_CHANNELS 5u
#define PORT_UART_RX_BYTES    512u      /* power of two; DMA buffer or IRQ ring */
#define PORT_UART_TX_BYTES    384u
#define PORT_UART_RETRY_MS    20u       /* legacy Vision.c RETRY_RX_MS */

typedef struct {
    uint32_t rx_bytes, tx_bytes, rx_overruns, errors, restarts;
} PortUartStats;

int  PortUart_Open(unsigned channel, const char *name, unsigned baud);
size_t PortUart_Read(unsigned channel, uint8_t *buffer, size_t capacity);
int  PortUart_Write(unsigned channel, const uint8_t *data, size_t size);
/* All-or-nothing TX block queue for bursty channels (telemetry): a block is
 * accepted only when it fits the free space whole, then a pump feeds it to the
 * UART in contiguous chunks from the TX-complete callback and PortUart_Tick. */
int  PortUart_EnableTxQueue(unsigned channel, uint8_t *storage, size_t bytes);
int  PortUart_Queue(unsigned channel, const uint8_t *data, size_t size);
void PortUart_Tick(unsigned channel, uint32_t now_ms);
const PortUartStats *PortUart_Stats(unsigned channel);
int  PortUart_Failed(unsigned channel);         /* 1 after an error until restart */

/* IRQ glue, driven from the HAL callbacks in port_uart.c and the Cube NVIC
 * handlers in stm32f4xx_it.c (UART4/5 handlers live here). */
void PortUart_OnRxEvent(UART_HandleTypeDef *huart, uint16_t size);
void PortUart_OnError(UART_HandleTypeDef *huart);
void PortUart_OnRxByte(UART_HandleTypeDef *huart);
void PortUart_OnTxDone(UART_HandleTypeDef *huart);
void UART4_IRQHandler(void);
void UART5_IRQHandler(void);
void DMA1_Stream4_IRQHandler(void);   /* port-owned UART4_TX */
void DMA1_Stream7_IRQHandler(void);   /* port-owned UART5_TX */
void DMA2_Stream6_IRQHandler(void);   /* port-owned USART6_TX */

#endif
