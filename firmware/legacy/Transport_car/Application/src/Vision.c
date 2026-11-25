#include "Vision.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"
#include "stream_buffer.h"
#include "usart.h"

#define DMA_BYTES 256u
#define STREAM_BYTES 1025u
#define RETRY_RX_MS 20u

static uint8_t dma_rx[DMA_BYTES];
static uint8_t stream_memory[STREAM_BYTES];
static StaticStreamBuffer_t stream_storage;
static StreamBufferHandle_t stream;
static size_t previous_position;
static volatile bool receiving;
static volatile bool stream_lost;
static volatile bool uart_failed;
static VisionControl tx;
static VisionLink link;
static VisionDiagnostics published;
static VisionScan requested_scan;
static bool scan_requested;
static VisionPrior published_prior;

void Vision_SetPrior(const VisionPrior *prior)
{
    taskENTER_CRITICAL();
    published_prior = prior ? *prior : (VisionPrior){0};
    taskEXIT_CRITICAL();
}

bool Vision_RequestScan(VisionScan scan)
{
    if (!VisionLink_ScanIsValid(scan)) return false;
    taskENTER_CRITICAL();
    requested_scan = scan;
    scan_requested = true;
    taskEXIT_CRITICAL();
    return true;
}

void Vision_RxEvent(uint16_t position)
{
    size_t offset, count, wrapped;
    if (!receiving || uart_failed || stream_lost) return;
    if (!VisionLink_DmaSpans(sizeof(dma_rx), previous_position, position, &offset, &count, &wrapped)) {
        uart_failed = true;
        return;
    }
    previous_position = position;
    /* USART IDLE and DMA interrupts share the same preemption priority. */
    BaseType_t woken = pdFALSE;
    if (count && xStreamBufferSendFromISR(stream, dma_rx + offset, count, &woken) != count) {
        stream_lost = true;
    } else if (wrapped && xStreamBufferSendFromISR(stream, dma_rx, wrapped, &woken) != wrapped) {
        stream_lost = true;
    }
    portYIELD_FROM_ISR(woken);
}

void Vision_RxError(void)
{
    if (receiving) uart_failed = true;
}

void Vision_GetDiagnostics(VisionDiagnostics *out)
{
    if (out == NULL) return;
    taskENTER_CRITICAL();
    *out = published;
    if (stream_lost || uart_failed || !receiving) {
        out->peer_alive = false;
        out->mode_confirmed = false;
        out->observation = (VisionObservation){0};
        out->field_pose.valid = false;
    }
    taskEXIT_CRITICAL();
    if (out->observation.valid && HAL_GetTick() - out->observation.received_ms > VISION_OBSERVATION_TTL_MS) {
        out->observation = (VisionObservation){0};
    }
}

static void start_rx(void)
{
    if (HAL_UART_AbortReceive(&huart3) != HAL_OK) return;
    previous_position = 0u;
    receiving = true;
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart3, dma_rx, sizeof(dma_rx)) != HAL_OK) receiving = false;
}

void OS_VisionCallback(void *argument)
{
    (void)argument;
    VisionLink_Init(&link);
    stream = xStreamBufferCreateStatic(sizeof(stream_memory), 1u, stream_memory, &stream_storage);
    configASSERT(stream != NULL);
    uint32_t last_start = HAL_GetTick() - RETRY_RX_MS;
    for (;;) {
        const uint32_t now = HAL_GetTick();
        taskENTER_CRITICAL();
        const bool lost = stream_lost || uart_failed;
        const bool select_scan = scan_requested;
        const VisionScan scan = requested_scan;
        const VisionPrior prior = published_prior;
        scan_requested = false;
        if (uart_failed) receiving = false;
        if (lost) {
            (void)xStreamBufferReset(stream);
            stream_lost = false;
            uart_failed = false;
        }
        taskEXIT_CRITICAL();
        if (lost) VisionLink_TransportLoss(&link);
        if (select_scan) VisionLink_SelectScan(&link, scan);
        if (!receiving && now - last_start >= RETRY_RX_MS) {
            last_start = now;
            start_rx();
        }

        uint8_t block[96];
        const size_t count = xStreamBufferReceive(stream, block, sizeof(block), 0u);
        if (count && !stream_lost && !uart_failed) VisionLink_Feed(&link, block, count, now);

        /* The task owns TX. Its frame remains stable until UART becomes ready. */
        if (receiving && !stream_lost && !uart_failed && huart3.gState == HAL_UART_STATE_READY &&
            (VisionLink_PrepareControl(&link, now, &tx) ||
             VisionLink_PreparePrior(&link, &prior, now, &tx)) &&
            HAL_UART_Transmit_DMA(&huart3, tx.data, tx.size) == HAL_OK) {
            VisionLink_ControlStarted(&link, &tx, now);
        }
        taskENTER_CRITICAL();
        published = link.diagnostics;
        taskEXIT_CRITICAL();
        osDelay(1u);
    }
}
