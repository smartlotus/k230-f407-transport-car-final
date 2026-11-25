#include "TransportBoard.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"
#include "stream_buffer.h"
#include "Vision.h"
#include "PoseLink.h"
#include "usart.h"
#include <math.h>

#define RX_CAPACITY 513u
#define DEG_RAD .01745329251994329577f

static PoseFusion fusion;
static bool pose_valid;

static RadarStartup radar;
static NavigationRoute route;
static TransportMission mission;
static TransportBoardStatus status;
static bool route_ready, plan_attempted;
static uint8_t uart_rx_byte, stream_bytes[RX_CAPACITY];
static StaticStreamBuffer_t stream_state;
static StreamBufferHandle_t stream;
static volatile bool rx_fault;
static VisionScan last_scan = {VISION_QR, VISION_ANY_STATION, 0u};

__weak const TransportBoardBindings *TransportBoard_GetBindings(void)
{
    return NULL;
}

void TransportBoard_GetStatus(TransportBoardStatus *out)
{
    if (!out) return;
    taskENTER_CRITICAL();
    *out = status;
    taskEXIT_CRITICAL();
}

static void publish(void)
{
    taskENTER_CRITICAL();
    status = (TransportBoardStatus){
        .radar = radar.state,
        .mission = mission.state,
        .mission_fault = mission.fault,
        .gripper_fault = mission.gripper.fault,
        .radar_rejected = radar.rejected,
        .scan_sequence = radar.scan_sequence,
        .failed_stage = plan_attempted ? route.failed_stage : UINT8_MAX,
        .stage = mission.stage,
        .grid_count = radar.grid_count,
        .route_ready = route_ready && radar.state == RADAR_READY,
        .may_hold = mission.gripper.may_hold,
        .pose_valid = pose_valid, .imu_fault = fusion.gap_fault,
        .vision_fixes = fusion.accepted, .vision_rejected = fusion.rejected
    };
    taskEXIT_CRITICAL();
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart != &huart6 || !stream || rx_fault) return;
    BaseType_t woken = pdFALSE;
    if (xStreamBufferSendFromISR(stream, &uart_rx_byte, 1u, &woken) != 1u ||
        HAL_UART_Receive_IT(&huart6, &uart_rx_byte, 1u) != HAL_OK) rx_fault = true;
    portYIELD_FROM_ISR(woken);
}

void RadarBoard_UartError(void)
{
    rx_fault = true;
}

static void poll_radar(uint32_t now)
{
    if (rx_fault) {
        Radar_TransportLoss(&radar);
        return;
    }
    uint8_t bytes[64];
    size_t count = xStreamBufferReceive(stream, bytes, sizeof(bytes), 0u);
    for (size_t i = 0u; i < count && !rx_fault; ++i) Radar_Feed(&radar, bytes[i], now);

    uint8_t tx[32];
    count = Radar_Prepare(&radar, now, tx, sizeof(tx));
    if (count && !rx_fault) {
        if (HAL_UART_Transmit(&huart6, tx, (uint16_t)count, 4u) == HAL_OK) Radar_Sent(&radar, now);
        else Radar_TransportLoss(&radar);
    }
    if (rx_fault) Radar_TransportLoss(&radar);
}

static void fuse_pose(const TransportBoardBindings *board, const VisionDiagnostics *vision,
                      MissionFeedback *f, uint32_t now)
{
    f->base_valid = false;
    pose_valid = false;
    if (!board->read_imu || !route_ready) return;
    PoseImuSample imu;
    if (board->read_imu(&imu) && now - imu.ms <= POSE_MAX_IMU_GAP_MS) {
        if (!fusion.count && imu.stationary && f->base_stopped) {
            PoseFusion_Reset(&fusion, imu.ms, route.initial.x_mm * .001f,
                             route.initial.y_mm * .001f, route.initial.yaw_deg * DEG_RAD);
        } else {
            (void)PoseFusion_Predict(&fusion, &imu);
        }
    }

    if (vision->peer_alive)
        (void)PoseFusion_FieldFix(&fusion, &vision->field_pose, board->localization_profile, now);
    PoseState estimate;
    pose_valid = vision->peer_alive && PoseFusion_Get(&fusion, now, &estimate);
    if (pose_valid) {
        f->base = (NavigationPose){estimate.x_m * 1000.f, estimate.y_m * 1000.f,
                                  estimate.yaw_rad / DEG_RAD};
        f->base_sample_ms = estimate.ms;
        f->base_valid = true;
    }
}

static void run_mission(const TransportBoardBindings *board, uint32_t now)
{
    if (!board->sample || !board->apply) return;
    VisionDiagnostics vision;
    MissionFeedback f = {0};
    Vision_GetDiagnostics(&vision);
    const MissionTransfer *transfer =
        (mission.state == MISSION_TARGET || mission.state == MISSION_GRIP) ? &mission.transfer : NULL;
    const bool received = board->sample(transfer, &vision, &f);
    if (board->publish_visual_prior && board->localization_profile) {
        if (received && f.base_valid && route_ready && radar.state == RADAR_READY &&
            fabsf(f.base.x_mm) <= 4000.f && fabsf(f.base.y_mm) <= 4000.f &&
            isfinite(f.base.yaw_deg) && now - f.base_sample_ms <= 120u) {
            const VisionPrior prior = {.profile_id = board->localization_profile, .sample_ms = f.base_sample_ms,
                .x_mm = (int32_t)lroundf(f.base.x_mm), .y_mm = (int32_t)lroundf(f.base.y_mm),
                .yaw_mdeg = (int32_t)lroundf(remainderf(f.base.yaw_deg, 360.f) * 1000.f)};
            Vision_SetPrior(&prior);
        } else Vision_SetPrior(NULL);
    }
    if (board->localization_profile) fuse_pose(board, &vision, &f, now);
    else pose_valid = received && f.base_valid;
    f.enabled = received && f.enabled && route_ready && radar.state == RADAR_READY && !rx_fault;
    if (mission.state == MISSION_IDLE && f.enabled && f.base_valid && f.base_stopped &&
        now - f.base_sample_ms <= 150u && f.tool_clear_for_drive &&
        Navigation_At(&f.base, &route.initial)) {
        if (!Mission_Start(&mission, &route, &board->tool, now)) Mission_Stop(&mission, MISSION_TOOL);
    }
    Mission_Tick(&mission, &f, &vision, now);
    if (mission.state != MISSION_IDLE) {
        if (mission.scan.mode != last_scan.mode || mission.scan.station != last_scan.station ||
            mission.scan.target_id != last_scan.target_id) {
            if (Vision_RequestScan(mission.scan)) last_scan = mission.scan;
        }
    }
    board->apply(mission.drive ? &mission.base_target : NULL,
                 mission.gripper.command.command_id ? &mission.gripper.command : NULL);
}

void OS_NavigationCallback(void *argument)
{
    (void)argument;
    const TransportBoardBindings *board = TransportBoard_GetBindings();
    if (board && board->sample && board->apply) {
        const VisionScan idle = {VISION_IDLE, VISION_ANY_STATION, 0u};
        if (Vision_RequestScan(idle)) last_scan = idle;
    }
    if (board && Radar_Begin(&radar, &board->radar, HAL_GetTick())) {
        stream = xStreamBufferCreateStatic(sizeof(stream_bytes), 1u, stream_bytes, &stream_state);
        if (!stream || HAL_UART_Receive_IT(&huart6, &uart_rx_byte, 1u) != HAL_OK) rx_fault = true;
    }
    for (;;) {
        const uint32_t now = HAL_GetTick();
        if (radar.state != RADAR_DISABLED && radar.state != RADAR_FAULT) poll_radar(now);
        if (radar.state == RADAR_READY && !plan_attempted && board) {
            plan_attempted = true;
            route_ready = Navigation_Build(&route, &board->field, true, radar.grids, radar.grid_count);
        }
        if (board) run_mission(board, now);
        publish();
        osDelay(1u);
    }
}
