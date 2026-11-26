/* STM32F407 port for the diagnostic build.
 *
 * Every byte channel runs through port_uart.c (see that header for the DMA/IRQ
 * layout). Bindings are config-driven: a port is active only when all its
 * config entries are known, so the default build binds nothing but the K230
 * vision link (USART3).
 *   CH_VISION   board.vision_uart + vision_baud   (USART3, as today)
 *   CH_RADAR    board.radar_uart + radar_baud
 *   CH_IMU      board.imu_uart + imu_baud -> yahboom_imu.c
 *   CH_TELEM    board.telemetry_uart + telemetry_baud
 *   CH_WHEEL    board.wheel_uart + wheel_* + wheel_output=1 -> ZdtBus
 * Unbound inputs keep the fail-safe defaults: estop active, start never
 * pressed, zone 1, wheels/IMU/radar/arm silent.
 *
 * The control task is the weak OS_NavigationCallback overridden here: 2 KB
 * stack, so every large object is static. OS_MotorCallback (1 ms, also weak in
 * the Cube skeleton) steps the Zdt wheel bus when it is bound. */
#include "app/car.h"
#include "car_config.h"
#include "config_gen.h"
#include "port_uart.h"
#include "port_gpio.h"
#include "drivers/yahboom_imu.h"
#include "drivers/zdt_bus.h"
#include "usart.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"
#include "stm32f4xx_hal.h"
#include <string.h>

enum { CH_VISION = 0, CH_RADAR, CH_IMU, CH_TELEM, CH_WHEEL };

static CarConfig car_config;
static CarPorts car_ports;

/* ---- config presence ----------------------------------------------------*/

#if defined(CFG_BOARD_RADAR_UART) && defined(CFG_BOARD_RADAR_BAUD)
#define BIND_RADAR 1
#endif
#if defined(CFG_BOARD_IMU_UART) && defined(CFG_BOARD_IMU_BAUD)
#define BIND_IMU 1
#endif
#if defined(CFG_BOARD_TELEMETRY_UART) && defined(CFG_BOARD_TELEMETRY_BAUD)
#define BIND_TELEM 1
#endif
#if defined(CFG_BOARD_START_BUTTON_PIN) && defined(CFG_BOARD_START_BUTTON_ACTIVE_LEVEL)
#define BIND_START 1
#endif
#if defined(CFG_BOARD_ZONE_SWITCH_PIN) && defined(CFG_BOARD_ZONE_SWITCH_ACTIVE_LEVEL)
#define BIND_ZONE 1
#endif
#if defined(CFG_BOARD_ESTOP_PIN) && defined(CFG_BOARD_ESTOP_ACTIVE_LEVEL)
#define BIND_ESTOP 1
#endif
#if defined(CFG_BOARD_WHEEL_UART) && defined(CFG_BOARD_WHEEL_ADDRESSES) && \
    defined(CFG_BOARD_WHEEL_ACK) && defined(CFG_BOARD_WHEEL_COUNTS_PER_REV) && \
    defined(CFG_BOARD_WHEEL_STEPS_PER_REV) && defined(CFG_BOARD_WHEEL_OUTPUT) && \
    CFG_BOARD_WHEEL_OUTPUT
#define BIND_WHEELS 1
#endif

/* ---- vision (channel 0, behaviour unchanged) ------------------------------*/

static size_t port_vision_read(uint8_t *buffer, size_t capacity)
{
    return PortUart_Read(CH_VISION, buffer, capacity);
}

static bool port_vision_write(const uint8_t *data, size_t size)
{
    return PortUart_Write(CH_VISION, data, size) != 0;
}

/* ---- radar / telemetry ---------------------------------------------------*/

#ifdef BIND_RADAR
static size_t port_radar_read(uint8_t *buffer, size_t capacity)
{
    return PortUart_Read(CH_RADAR, buffer, capacity);
}

static bool port_radar_write(const uint8_t *data, size_t size)
{
    return PortUart_Write(CH_RADAR, data, size) != 0;
}
#else
static size_t port_radar_read(uint8_t *buffer, size_t capacity)
{
    (void)buffer; (void)capacity; return 0u;
}
static bool port_radar_write(const uint8_t *data, size_t size)
{
    (void)data; (void)size; return false;
}
#endif

#ifdef BIND_TELEM
static uint8_t telem_queue[16384];   /* a level-2 step p99 is ~0.8 KB; tl_buf 8 KB */
static bool port_telemetry(const uint8_t *data, size_t size)
{
    return PortUart_Queue(CH_TELEM, data, size) != 0;
}
#endif

/* ---- IMU ------------------------------------------------------------------*/

#ifdef BIND_IMU
static YahboomImu imu;
/* Identity rotation; biases zero — a measured matrix lands here later. */
static const ImuCalibration imu_cal = {{1,0,0, 0,1,0, 0,0,1}, {0,0,0}, {0,0,0}};
static float imu_cmd_rpm[4];            /* wheels_set_rpm mirror: 0 ~= stopped */

static bool port_imu_take(PoseImuSample *out)
{
    return YahboomImu_Take(&imu, HAL_GetTick(), out);
}
#else
static bool port_imu_take(PoseImuSample *out) { (void)out; return false; }
#endif

/* ---- buttons --------------------------------------------------------------*/


#ifdef BIND_START
static PortPinDebounce start_pin = {-1, CFG_BOARD_START_BUTTON_ACTIVE_LEVEL, -1, 0};
static bool port_start_pressed(void)
{
    return start_pin.pin >= 0 && PortPin_DebounceRead(&start_pin, HAL_GetTick()) == start_pin.active_level;
}
#else
static bool port_start_pressed(void) { return false; }
#endif

#ifdef BIND_ZONE
static PortPinDebounce zone_pin = {-1, CFG_BOARD_ZONE_SWITCH_ACTIVE_LEVEL, 0, 0};
static uint8_t port_start_zone(void)
{
    return zone_pin.pin >= 0 &&
           PortPin_DebounceRead(&zone_pin, HAL_GetTick()) == zone_pin.active_level ? 2u : 1u;
}
#else
static uint8_t port_start_zone(void) { return 1u; }
#endif

#ifdef BIND_ESTOP
static PortPinDebounce estop_pin = {-1, CFG_BOARD_ESTOP_ACTIVE_LEVEL, -1, 0};
static bool port_estop_active(void)
{
    /* Unbound stays fail-safe only until the pin is open; once bound, the
     * debounced level decides. */
    return estop_pin.pin < 0 || PortPin_DebounceRead(&estop_pin, HAL_GetTick()) == estop_pin.active_level;
}
#else
static bool port_estop_active(void) { return true; }   /* unbound: fail safe */
#endif

/* ---- wheels ---------------------------------------------------------------*/

#ifdef BIND_WHEELS
static ZdtBus wheel_bus;
static const uint8_t wheel_addr[] = CFG_BOARD_WHEEL_ADDRESSES;
static volatile bool wheel_bus_ready;   /* set after ZdtBus_Init + PortUart_Open;
                                           the 1 ms task only steps the bus then */
/* The 1 ms motor task and the 10 ms control task share the ZdtBus state;
 * every driver call on either side is a microseconds-long critical section. */

static bool port_wheels_set_rpm(const float rpm[4])
{
#ifdef BIND_IMU
    memcpy(imu_cmd_rpm, rpm, sizeof(imu_cmd_rpm));
#endif
    taskENTER_CRITICAL();
    ZdtBus_SetRpm(&wheel_bus, rpm);
    taskEXIT_CRITICAL();
    return true;
}

static bool port_wheels_move_rel(const int32_t pulses[4], uint32_t move_id)
{
    bool ok;
    taskENTER_CRITICAL();
    ok = ZdtBus_MoveRel(&wheel_bus, pulses, move_id);
    taskEXIT_CRITICAL();
    return ok;
}

static bool port_wheels_read(WheelSample *out)
{
    bool ok;
    taskENTER_CRITICAL();
    ok = ZdtBus_Read(&wheel_bus, out);
    taskEXIT_CRITICAL();
    return ok;
}

static void port_motors_enable(bool on)
{
    taskENTER_CRITICAL();
    ZdtBus_Enable(&wheel_bus, on);
    taskEXIT_CRITICAL();
}
#else
static bool port_wheels_set_rpm(const float rpm[4])
{
#ifdef BIND_IMU
    memcpy(imu_cmd_rpm, rpm, sizeof(imu_cmd_rpm));
#endif
    (void)rpm;
    return false;   /* wheel_output 0 or entries unknown: nothing on the wire */
}
static bool port_wheels_move_rel(const int32_t pulses[4], uint32_t move_id)
{
    (void)pulses; (void)move_id; return false;
}
static bool port_wheels_read(WheelSample *out) { (void)out; return false; }
static void port_motors_enable(bool on) { (void)on; }
#endif

/* ---- unbound ports: report "no hardware" ---------------------------------*/

static uint32_t port_now_ms(void) { return HAL_GetTick(); }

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

static void open_buttons(void)
{
#ifdef BIND_START
    /* Pulled toward the INACTIVE level: a floating button cannot press itself. */
    start_pin.pin = PortPin_Open(CFG_BOARD_START_BUTTON_PIN,
        CFG_BOARD_START_BUTTON_ACTIVE_LEVEL ? PORT_PIN_DOWN : PORT_PIN_UP);
#endif
#ifdef BIND_ZONE
    zone_pin.pin = PortPin_Open(CFG_BOARD_ZONE_SWITCH_PIN,
        CFG_BOARD_ZONE_SWITCH_ACTIVE_LEVEL ? PORT_PIN_DOWN : PORT_PIN_UP);
#endif
#ifdef BIND_ESTOP
    /* Pulled toward the ACTIVE level: a broken wire reads as estop. */
    estop_pin.pin = PortPin_Open(CFG_BOARD_ESTOP_PIN,
        CFG_BOARD_ESTOP_ACTIVE_LEVEL ? PORT_PIN_UP : PORT_PIN_DOWN);
#endif
}

/* ---- 1 ms wheel-bus task (weak OS_MotorCallback in the Cube skeleton) ------*/

void OS_MotorCallback(void *argument)
{
    (void)argument;
#ifdef BIND_WHEELS
    /* Above the control task so the 1 ms cadence holds while Car_Step runs. */
    (void)osThreadSetPriority(osThreadGetId(), osPriorityAboveNormal);
    uint32_t wake = osKernelGetTickCount();
    for (;;) {
        /* wheel_bus_ready gates the first Step: until the control task has run
         * ZdtBus_Init and PortUart_Open there is no bus state to touch. */
        if (wheel_bus_ready) {
            uint8_t rx[64], tx[ZDT_BUS_FRAME_MAX];
            const uint32_t now = osKernelGetTickCount();
            const size_t rn = PortUart_Read(CH_WHEEL, rx, sizeof(rx));
            taskENTER_CRITICAL();
            const size_t tn = ZdtBus_Step(&wheel_bus, now, rx, rn, tx, sizeof(tx));
            taskEXIT_CRITICAL();
            if (tn) (void)PortUart_Write(CH_WHEEL, tx, tn);
            PortUart_Tick(CH_WHEEL, now);
        }
        wake += 1u;
        (void)osDelayUntil(wake);
    }
#else
    for (;;) (void)osDelay(1);
#endif
}

/* ---- 10 ms control task ----------------------------------------------------*/

void OS_NavigationCallback(void *argument)
{
    (void)argument;
    CarConfig_Default(&car_config);
    car_ports.now_ms = port_now_ms;
    car_ports.wheels_set_rpm = port_wheels_set_rpm;
    car_ports.wheels_move_rel = port_wheels_move_rel;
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
#ifdef BIND_TELEM
    car_ports.telemetry = port_telemetry;
#else
    car_ports.telemetry = NULL;
#endif

    PortUart_Open(CH_VISION, CFG_BOARD_VISION_UART, CFG_BOARD_VISION_BAUD);
#ifdef BIND_RADAR
    PortUart_Open(CH_RADAR, CFG_BOARD_RADAR_UART, CFG_BOARD_RADAR_BAUD);
#endif
#ifdef BIND_IMU
    PortUart_Open(CH_IMU, CFG_BOARD_IMU_UART, CFG_BOARD_IMU_BAUD);
    memset(&imu, 0, sizeof(imu));
#endif
#ifdef BIND_TELEM
    PortUart_Open(CH_TELEM, CFG_BOARD_TELEMETRY_UART, CFG_BOARD_TELEMETRY_BAUD);
    PortUart_EnableTxQueue(CH_TELEM, telem_queue, sizeof(telem_queue));
#endif
#ifdef BIND_WHEELS
    PortUart_Open(CH_WHEEL, CFG_BOARD_WHEEL_UART, CFG_BOARD_WHEEL_BAUD);
#endif
    open_buttons();
#ifdef BIND_WHEELS
    {
        ZdtBusConfig cfg;
        ZdtBus_DefaultConfig(&cfg);
        memcpy(cfg.address, wheel_addr, sizeof(wheel_addr));
        cfg.ack = CFG_BOARD_WHEEL_ACK;
        cfg.counts_per_rev = CFG_BOARD_WHEEL_COUNTS_PER_REV;
        cfg.steps_per_rev = CFG_BOARD_WHEEL_STEPS_PER_REV;
        ZdtBus_Init(&wheel_bus, &cfg, HAL_GetTick());
        wheel_bus_ready = true;    /* the 1 ms task may step the bus now */
    }
#endif
    Car_Init(&car_config, &car_ports);
    uint32_t wake = osKernelGetTickCount();
    for (;;) {
        const uint32_t now = osKernelGetTickCount();
#ifdef BIND_IMU
        {
            /* Stop when every commanded wheel is ~0 rpm. */
            const bool stopped =
                imu_cmd_rpm[0] < 1.0f && imu_cmd_rpm[0] > -1.0f &&
                imu_cmd_rpm[1] < 1.0f && imu_cmd_rpm[1] > -1.0f &&
                imu_cmd_rpm[2] < 1.0f && imu_cmd_rpm[2] > -1.0f &&
                imu_cmd_rpm[3] < 1.0f && imu_cmd_rpm[3] > -1.0f;
            uint8_t buf[64];
            const size_t n = PortUart_Read(CH_IMU, buf, sizeof(buf));
            for (size_t i = 0u; i < n; ++i)
                YahboomImu_Feed(&imu, &imu_cal, buf[i], now, stopped);
        }
#endif
        Car_Step();
        PortUart_Tick(CH_VISION, now);
#ifdef BIND_RADAR
        PortUart_Tick(CH_RADAR, now);
#endif
#ifdef BIND_IMU
        PortUart_Tick(CH_IMU, now);
#endif
#ifdef BIND_TELEM
        PortUart_Tick(CH_TELEM, now);
#endif
        wake += 10u;
        (void)osDelayUntil(wake);
    }
}

/* Host-harness hooks (firmware/tests/test_port_stm32.py); never in the ARM image. */
#ifdef PORT_TEST
int PortCar_TestEstopActive(void) { return port_estop_active() ? 1 : 0; }
int PortCar_TestWheelsSetRpm(const float rpm[4])
{
    return port_wheels_set_rpm(rpm) ? 1 : 0;
}
int PortCar_TestWheelChannel(void) { return CH_WHEEL; }
int PortCar_TestStartPressed(void) { return port_start_pressed() ? 1 : 0; }
void PortCar_TestOpenButtons(void) { open_buttons(); }
#endif
