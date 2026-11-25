#ifndef TRANSPORT_VISION_LINK_H
#define TRANSPORT_VISION_LINK_H

#include "protocol.h"
#include <stdbool.h>

#define VISION_CONTROL_CAPACITY 96u
#define VISION_OBSERVATION_TTL_MS 300u
#define VISION_MAX_POINTS 12u
#define VISION_MAX_EDGES 2u

typedef enum { VISION_NO_REQUEST, VISION_HELLO, VISION_PING, VISION_SET_MODE, VISION_SEND_STATUS } VisionRequest;
typedef enum { VISION_QR, VISION_COLOR, VISION_RING, VISION_DRIVE, VISION_TOP, VISION_IDLE } VisionMode;
typedef enum { VISION_ANY_STATION, VISION_RAW, VISION_PROCESS, VISION_BUFFER } VisionStation;
typedef enum { VISION_CAMERA_ARM, VISION_CAMERA_QR } VisionCamera;
typedef enum { VISION_PEER_OK, VISION_PEER_PROTOCOL, VISION_PEER_CONFIG, VISION_PEER_REFUSED } VisionPeerFault;
typedef enum { STATUS_BOOT, STATUS_READY, STATUS_RUN, STATUS_RETURN, STATUS_DONE, STATUS_FAULT } VisionStatusState;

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

/* Pixel units are 0.1 px of the 640x360 source image. */
typedef struct { uint8_t kind, score; uint16_t u, v; } VisionPoint;
typedef struct { uint8_t kind, score; uint16_t u1, v1, u2, v2; } VisionEdge;
typedef struct {
    uint32_t received_ms, frame_id;
    uint16_t age_ms;
    uint8_t point_count, edge_count;
    VisionPoint points[VISION_MAX_POINTS];
    VisionEdge edges[VISION_MAX_EDGES];
} VisionFeatures;

/* Mission snapshot shown by the K230 display. */
typedef struct {
    uint16_t round_id, elapsed_ds;
    VisionStatusState state;
    uint8_t zone, picks, places;
    char task[16];  /* 15 characters or empty */
    char fault[17]; /* A-Z and underscore, or empty */
} VisionStatus;

typedef struct {
    uint32_t accepted_frames;
    uint32_t rejected_frames;
    uint32_t feature_frames;
    uint32_t discontinuities;
    uint32_t features_ms; /* Receive time of the newest K frame, including empty ones. */
    bool peer_alive;      /* Session open: HELLO accepted and replies on time. */
    bool mode_confirmed;
    bool features_seen;
    VisionPeerFault peer_fault;
    VisionObservation observation;
} VisionDiagnostics;

typedef struct {
    k230_parser parser;
    VisionDiagnostics diagnostics;
    VisionScan scan;
    VisionFeatures features;
    VisionStatus status, sent_status;
    uint32_t config_id;
    uint32_t request_ms, status_sent_ms;
    uint32_t last_camera_frame[2], last_feature_frame;
    uint16_t next_sequence, pending_sequence;
    VisionRequest pending;
    bool sent_request, sent_status_once, session_allowed, features_pending, have_feature_frame;
    bool have_camera_frame[2];
} VisionLink;

bool VisionLink_TaskCodeValid(const char *code);
void VisionLink_Init(VisionLink *link, uint32_t config_id);
bool VisionLink_ScanIsValid(VisionScan scan);
void VisionLink_SelectScan(VisionLink *link, VisionScan scan);
/* HELLO is sent only while the caller reports the chassis and arm at rest. */
void VisionLink_AllowSession(VisionLink *link, bool at_rest);
void VisionLink_SetStatus(VisionLink *link, const VisionStatus *status);
void VisionLink_Feed(VisionLink *link, const uint8_t *data, size_t size, uint32_t now_ms);
/* Hands out each accepted K frame once. */
bool VisionLink_TakeFeatures(VisionLink *link, VisionFeatures *out);
void VisionLink_TransportLoss(VisionLink *link);
/* Next frame to transmit, if any: HELLO, PING, MODE, then M. Call ControlStarted once it is on the wire. */
bool VisionLink_PrepareControl(VisionLink *link, uint32_t now_ms, VisionControl *out);
void VisionLink_ControlStarted(VisionLink *link, const VisionControl *control, uint32_t now_ms);
bool VisionLink_DmaSpans(size_t capacity, size_t previous, size_t position,
                         size_t *first, size_t *count, size_t *wrapped);

#endif
