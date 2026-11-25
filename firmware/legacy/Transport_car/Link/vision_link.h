#ifndef TRANSPORT_VISION_LINK_H
#define TRANSPORT_VISION_LINK_H

#include "protocol.h"
#include <stdbool.h>

#define VISION_CONTROL_CAPACITY 64u
#define VISION_OBSERVATION_TTL_MS 300u

typedef enum { VISION_NO_REQUEST, VISION_PING, VISION_SET_MODE, VISION_SEND_PRIOR } VisionRequest;
typedef enum { VISION_QR, VISION_COLOR, VISION_RING, VISION_LANE, VISION_TOP, VISION_IDLE } VisionMode;
typedef enum { VISION_ANY_STATION, VISION_RAW, VISION_PROCESS, VISION_BUFFER } VisionStation;

typedef struct {
    VisionMode mode;
    VisionStation station;
    uint8_t target_id; /* Zero requests no specific target. */
} VisionScan;

typedef struct {
    VisionRequest kind;
    uint16_t sequence;
    uint16_t size;
    uint8_t data[VISION_CONTROL_CAPACITY];
} VisionControl;

typedef struct {
    uint32_t received_ms;
    uint32_t frame_id;
    uint16_t sequence;
    VisionMode mode;
    VisionStation station;
    uint8_t target_id, camera_id;
    float u_px, v_px;
    bool valid;
    bool frame_present;
    bool has_pixels;
    bool stable;
    bool ok;
    bool simulated;
    char task_code[33];
} VisionObservation;

typedef struct {
    uint32_t received_ms, frame_id;
    uint16_t profile_id, age_ms, sigma_mm, sigma_mdeg;
    int32_t x_mm, y_mm, yaw_mdeg;
    bool valid;
} VisionFieldPose;

typedef struct {
    uint32_t sample_ms;
    uint16_t profile_id;
    int32_t x_mm, y_mm, yaw_mdeg;
} VisionPrior;

typedef struct {
    uint32_t accepted_frames;
    uint32_t rejected_frames;
    uint32_t material_frames;
    uint32_t discontinuities;
    bool peer_alive;
    bool mode_confirmed;
    VisionObservation observation;
    VisionFieldPose field_pose;
} VisionDiagnostics;

typedef struct {
    k230_parser parser;
    VisionDiagnostics diagnostics;
    VisionScan scan;
    uint32_t next_sequence;
    uint32_t request_ms, prior_sent_ms;
    bool sent_prior;
    uint32_t last_camera_frame[3];
    uint16_t pending_sequence;
    VisionRequest pending;
    bool sent_request;
    bool have_camera_frame[3];
} VisionLink;

bool VisionLink_TaskCodeValid(const char *code);
void VisionLink_Init(VisionLink *link);
bool VisionLink_ScanIsValid(VisionScan scan);
void VisionLink_SelectScan(VisionLink *link, VisionScan scan);
void VisionLink_Feed(VisionLink *link, const uint8_t *data, size_t size, uint32_t now_ms);
void VisionLink_TransportLoss(VisionLink *link);
bool VisionLink_PrepareControl(VisionLink *link, uint32_t now_ms, VisionControl *out);
bool VisionLink_PreparePrior(VisionLink *link, const VisionPrior *prior, uint32_t now_ms, VisionControl *out);
void VisionLink_ControlStarted(VisionLink *link, const VisionControl *control, uint32_t now_ms);
bool VisionLink_DmaSpans(size_t capacity, size_t previous, size_t position,
                         size_t *first, size_t *count, size_t *wrapped);

#endif
