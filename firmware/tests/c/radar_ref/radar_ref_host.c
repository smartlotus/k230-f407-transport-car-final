/* Reference harness: the team's original radar client (radar_v6.c,
 * radar_startup.c, path_plan.c), unmodified, behind an in-memory UART5.
 * Exposed through ctypes. One client per process. */
#include "radar_startup.h"
#include "usart.h"
#include <string.h>

static DMA_Stream_TypeDef rx_stream, tx_stream;
static USART_TypeDef usart5;
static DMA_HandleTypeDef hdma_rx = {.Instance = &rx_stream, .Init = {.Mode = DMA_CIRCULAR},
                                    .State = HAL_DMA_STATE_READY};
static DMA_HandleTypeDef hdma_tx = {.Instance = &tx_stream, .State = HAL_DMA_STATE_READY};
UART_HandleTypeDef huart5 = {.Instance = &usart5, .hdmarx = &hdma_rx, .hdmatx = &hdma_tx,
                             .RxState = HAL_UART_STATE_READY};

static uint32_t tick_ms;
static uint8_t *rx_buffer;
static uint16_t rx_size, rx_position;
static uint8_t tx_fifo[8192];
static size_t tx_len;
static bool tx_in_flight;
static uint32_t tx_done_ms;
static unsigned tx_starts, rx_starts;

uint32_t HAL_GetTick(void) { return tick_ms; }
HAL_DMA_StateTypeDef HAL_DMA_GetState(DMA_HandleTypeDef *dma) { return dma->State; }
uint32_t HAL_DMA_GetError(DMA_HandleTypeDef *dma) { return dma->ErrorCode; }
HAL_StatusTypeDef HAL_DMA_Abort(DMA_HandleTypeDef *dma)
{
    dma->Instance->CR &= ~DMA_SxCR_EN;
    dma->State = HAL_DMA_STATE_READY;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_DMA_DeInit(DMA_HandleTypeDef *dma) { dma->State = HAL_DMA_STATE_RESET; return HAL_OK; }
HAL_StatusTypeDef HAL_DMA_Init(DMA_HandleTypeDef *dma) { dma->State = HAL_DMA_STATE_READY; dma->ErrorCode = 0u; return HAL_OK; }
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *uart)
{
    uart->Instance->CR3 &= ~USART_CR3_DMAR;
    (void)HAL_DMA_Abort(uart->hdmarx);
    uart->RxState = HAL_UART_STATE_READY;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_AbortTransmit(UART_HandleTypeDef *uart)
{
    (void)uart;
    tx_in_flight = false;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_Receive_DMA(UART_HandleTypeDef *uart, uint8_t *data, uint16_t size)
{
    rx_buffer = data;
    rx_size = size;
    rx_position = 0u;
    uart->hdmarx->Instance->NDTR = size;
    uart->hdmarx->Instance->CR |= DMA_SxCR_EN;
    uart->hdmarx->State = HAL_DMA_STATE_BUSY;
    uart->Instance->CR3 |= USART_CR3_DMAR;
    uart->RxState = HAL_UART_STATE_BUSY_RX;
    ++rx_starts;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *uart, uint8_t *data, uint16_t size)
{
    (void)uart;
    if (tx_in_flight || tx_len + size > sizeof(tx_fifo)) return HAL_ERROR;
    memcpy(tx_fifo + tx_len, data, size);
    tx_len += size;
    tx_in_flight = true;
    /* 115200 8N1: 10 bits per byte, rounded up to whole milliseconds. */
    tx_done_ms = tick_ms + ((uint32_t)size * 10u * 1000u + 115199u) / 115200u;
    ++tx_starts;
    return HAL_OK;
}

/* ---- exported to the test ---- */
void Ref_Reset(uint32_t now_ms)
{
    tick_ms = now_ms;
    tx_len = 0u;
    tx_in_flight = false;
    tx_starts = rx_starts = 0u;
    rx_buffer = NULL;
    rx_size = rx_position = 0u;
    memset(&usart5, 0, sizeof(usart5));
    memset(&rx_stream, 0, sizeof(rx_stream));
    hdma_rx.State = HAL_DMA_STATE_READY;
    hdma_rx.ErrorCode = 0u;
    huart5.RxState = HAL_UART_STATE_READY;
    huart5.ErrorCode = 0u;
    memset(&g_radar_startup, 0, sizeof(g_radar_startup));
}
int Ref_Start(uint8_t node, uint8_t zone, uint32_t timeout_ms)
{
    return RadarStartup_Start(node, zone, timeout_ms) ? 1 : 0;
}
void Ref_Step(uint32_t now_ms)
{
    tick_ms = now_ms;
    if (tx_in_flight && (int32_t)(now_ms - tx_done_ms) >= 0) {
        tx_in_flight = false;
        RadarClient_OnUartTxCompleteInterrupt();
    }
    RadarStartup_Process();
}
/* Poll the client without the startup wrapper (keeps heartbeats running after DONE). */
void Ref_Poll(uint32_t now_ms)
{
    tick_ms = now_ms;
    if (tx_in_flight && (int32_t)(now_ms - tx_done_ms) >= 0) {
        tx_in_flight = false;
        RadarClient_OnUartTxCompleteInterrupt();
    }
    RadarClient_Poll();
}
void Ref_Feed(const uint8_t *data, size_t size)
{
    if (!rx_buffer || !rx_size) return;
    for (size_t i = 0; i < size; ++i) {
        rx_buffer[rx_position] = data[i];
        rx_position = (uint16_t)((rx_position + 1u) % rx_size);
        rx_stream.NDTR = (uint32_t)(rx_size - rx_position);
    }
}
size_t Ref_Take(uint8_t *out, size_t capacity)
{
    const size_t n = tx_len < capacity ? tx_len : capacity;
    memcpy(out, tx_fifo, n);
    memmove(tx_fifo, tx_fifo + n, tx_len - n);
    tx_len -= n;
    return n;
}
int Ref_Status(void) { return (int)g_radar_startup.status; }
int Ref_Fault(void) { return (int)g_radar_startup.fault; }
int Ref_LinkState(void) { return (int)g_radar_startup.radar_state.link_state; }
int Ref_Operation(void) { return (int)g_radar_startup.radar_state.operation; }
int Ref_Ready(void) { return RadarClient_IsReady() ? 1 : 0; }
int Ref_Busy(void) { return RadarClient_IsBusy() ? 1 : 0; }
int Ref_GridCount(void) { return g_radar_startup.grid_received ? (int)g_radar_startup.grid_count : -1; }
uint32_t Ref_ScanSequence(void) { return g_radar_startup.scan_sequence; }
void Ref_Grids(uint8_t *out) { memcpy(out, g_radar_startup.grid_ids, RADAR_CLIENT_MAX_GRID_IDS); }
int Ref_LastErrorKind(void) { return (int)g_radar_startup.last_radar_error.kind; }
int Ref_LastErrorCode(void) { return (int)g_radar_startup.last_radar_error.code; }
int Ref_RequestGridScan(void) { return (int)RadarClient_RequestGridScan(); }

/* Codec entry points for differential tests. */
size_t Ref_Encode(uint8_t node, uint8_t type, uint16_t sequence, const uint8_t *payload,
                  uint16_t bytes, uint8_t *wire, size_t capacity)
{
    return link_encode_message(node, type, sequence, payload, bytes, wire, capacity);
}
static link_message_t decoded[64];
static unsigned decoded_count;
static void on_decoded(const link_message_t *message, void *context)
{
    (void)context;
    if (decoded_count < 64u) decoded[decoded_count++] = *message;
}
/* Feed a byte stream to a fresh stream decoder; returns good frames, writes bad count. */
unsigned Ref_Decode(const uint8_t *data, size_t size, unsigned *bad)
{
    link_decoder_t d;
    link_decoder_init(&d);
    decoded_count = 0u;
    link_decoder_feed(&d, data, size, on_decoded, NULL);
    if (bad) *bad = d.bad_frames;
    return decoded_count;
}
int Ref_Decoded(unsigned index, uint8_t *node, uint8_t *type, uint16_t *sequence,
                uint8_t *payload, uint16_t *bytes)
{
    if (index >= decoded_count) return 0;
    *node = decoded[index].node_id;
    *type = decoded[index].type;
    *sequence = decoded[index].sequence;
    *bytes = decoded[index].payload_length;
    memcpy(payload, decoded[index].payload, decoded[index].payload_length);
    return 1;
}
int Ref_GridToEdges(int grid_id, int *edges) { return grid_to_edges(grid_id, edges); }
