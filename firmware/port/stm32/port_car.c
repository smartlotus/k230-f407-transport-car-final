/* STM32F407 port for the diagnostic build.
 *
 * Only the K230 vision link (USART3, DMA circular RX + IDLE events, DMA TX) is
 * wired to real hardware. Every other port reports "no device", so the car can
 * handshake and emit M frames but can never command a motor:
 *   estop_active -> true, start_pressed -> false, start_zone -> 1,
 *   wheels/IMU/arm/radar -> false or empty.
 *
 * The control task is the weak OS_NavigationCallback overridden here: 2 KB
 * stack, so every large object is static. */
#include "app/car.h"
#include "car_config.h"
#include "usart.h"
#include "cmsis_os2.h"
#include "stm32f4xx_hal.h"
#include <string.h>

#define VISION_DMA_BYTES 512u   /* power of two: the DMA buffer is the RX ring */
#define VISION_TX_BYTES  384u   /* one vision control frame never exceeds this */
#define VISION_RETRY_MS  20u    /* UART error recovery period (legacy Vision.c RETRY_RX_MS) */

static uint8_t vision_dma[VISION_DMA_BYTES];
static uint8_t vision_tx[VISION_TX_BYTES];
static volatile uint16_t vision_tail;      /* task-side read offset into vision_dma */
static volatile bool vision_rx_started;
static volatile bool vision_uart_failed;
static volatile bool vision_rx_event;      /* IDLE doorbell from RxEventCallback */
static volatile uint32_t vision_uart_errors; /* telemetry: total RX error callbacks */

static CarConfig car_config;
static CarPorts car_ports;

/* ---- vision UART -------------------------------------------------------*/

static uint16_t vision_write_pos(void)
{
    /* NDTR counts the remaining transfers; the write offset wraps at the buffer end. */
    return (uint16_t)((VISION_DMA_BYTES -
                       __HAL_DMA_GET_COUNTER(&hdma_usart3_rx)) & (VISION_DMA_BYTES - 1u));
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
    (void)size;
    if (huart == &huart3) vision_rx_event = true;
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart3) {
        vision_uart_failed = true;
        vision_rx_started = false; /* the DMA receive is dead until the task restarts it */
        ++vision_uart_errors;
    }
}

static void vision_rx_start(void)
{
    vision_tail = 0u;
    vision_uart_failed = false;
    vision_rx_event = false;
    (void)HAL_UART_AbortReceive(&huart3);
    vision_rx_started =
        HAL_UARTEx_ReceiveToIdle_DMA(&huart3, vision_dma, sizeof(vision_dma)) == HAL_OK;
}

static size_t port_vision_read(uint8_t *buffer, size_t capacity)
{
    if (vision_uart_failed || !vision_rx_started) return 0u;
    if (vision_rx_event) vision_rx_event = false; /* consume the IDLE doorbell */
    const uint16_t head = vision_write_pos();
    const uint16_t avail = (uint16_t)((head - vision_tail) & (VISION_DMA_BYTES - 1u));
    size_t n = capacity < avail ? capacity : avail;
    uint16_t pos = vision_tail;
    for (size_t i = 0u; i < n; ++i) {
        buffer[i] = vision_dma[pos];
        pos = (uint16_t)((pos + 1u) & (VISION_DMA_BYTES - 1u));
    }
    vision_tail = pos;
    return n;
}

static bool port_vision_write(const uint8_t *data, size_t size)
{
    if (vision_uart_failed || !vision_rx_started || size > VISION_TX_BYTES ||
        huart3.gState != HAL_UART_STATE_READY) {
        return false; /* previous frame still on the wire, or UART not running */
    }
    memcpy(vision_tx, data, size);
    return HAL_UART_Transmit_DMA(&huart3, vision_tx, (uint16_t)size) == HAL_OK;
}

/* ---- unbound ports: report "no hardware" -------------------------------*/

static uint32_t port_now_ms(void) { return HAL_GetTick(); }

static bool port_wheels_set_rpm(const float rpm[4])
{
    (void)rpm;
    return false;
}

static bool port_wheels_read(WheelSample *out)
{
    (void)out;
    return false;
}

static void port_motors_enable(bool on) { (void)on; }

static bool port_arm_command(const ArmCommand *command)
{
    (void)command;
    return false;
}

static bool port_arm_read(ArmFeedback *out)
{
    (void)out;
    return false;
}

static bool port_imu_take(PoseImuSample *out)
{
    (void)out;
    return false;
}

static size_t port_radar_read(uint8_t *buffer, size_t capacity)
{
    (void)buffer;
    (void)capacity;
    return 0u;
}

static bool port_radar_write(const uint8_t *data, size_t size)
{
    (void)data;
    (void)size;
    return false;
}

static bool port_start_pressed(void) { return false; }
static bool port_estop_active(void) { return true; }   /* unbound: fail safe */
static uint8_t port_start_zone(void) { return 1u; }

/* ---- 10 ms control task -------------------------------------------------*/

void OS_NavigationCallback(void *argument)
{
    (void)argument;
    CarConfig_Default(&car_config);
    car_ports.now_ms = port_now_ms;
    car_ports.wheels_set_rpm = port_wheels_set_rpm;
    car_ports.wheels_move_rel = NULL;
    car_ports.wheels_read = port_wheels_read;
    car_ports.motors_enable = port_motors_enable;
    car_ports.arm_command = port_arm_command;
    car_ports.arm_read = port_arm_read;
    car_ports.imu_take = port_imu_take;
    car_ports.vision_read = port_vision_read;
    car_ports.vision_write = port_vision_write;
    car_ports.radar_read = port_radar_read;
    car_ports.radar_write = port_radar_write;
    car_ports.start_pressed = port_start_pressed;
    car_ports.estop_active = port_estop_active;
    car_ports.start_zone = port_start_zone;
    car_ports.telemetry = NULL;
    Car_Init(&car_config, &car_ports);
    vision_rx_start();
    uint32_t wake = osKernelGetTickCount();
    uint32_t last_rx_retry = wake - VISION_RETRY_MS;
    for (;;) {
        Car_Step();
        const uint32_t now = osKernelGetTickCount();
        /* A line glitch at K230 power-up must not kill the link until reset. */
        if (!vision_rx_started && now - last_rx_retry >= VISION_RETRY_MS) {
            last_rx_retry = now;
            vision_rx_start();
        }
        wake += 10u;
        (void)osDelayUntil(wake);
    }
}
