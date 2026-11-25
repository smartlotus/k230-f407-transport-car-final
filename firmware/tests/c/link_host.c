/* Line-driven host for the F407 vision link. Times are milliseconds.
 * T now            next frame to transmit, or "-"
 * R now hex        receive bytes
 * L                transport loss
 * M mode stn tgt   select scan (VisionMode, VisionStation, target)
 * H 0|1            chassis and arm at rest: allow HELLO
 * S round state zone picks places elapsed task fault   mission snapshot ("-" for empty text)
 * K                take the pending feature frame
 * D                diagnostics */
#include "vision_link.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

int main(int argc, char **argv)
{
    static VisionLink link;
    VisionLink_Init(&link, argc > 1 ? (uint32_t)strtoul(argv[1], NULL, 16) : 0xa1b2c3d4u);
    if (argc > 2) link.next_sequence = (uint16_t)strtoul(argv[2], NULL, 10);
    size_t start, count, wrapped;
    assert(VisionLink_DmaSpans(256, 0, 128, &start, &count, &wrapped));
    assert(start == 0 && count == 128 && wrapped == 0);
    assert(VisionLink_DmaSpans(256, 212, 18, &start, &count, &wrapped));
    assert(start == 212 && count == 44 && wrapped == 18);
    assert(VisionLink_DmaSpans(256, 256, 18, &start, &count, &wrapped));
    assert(start == 256 && count == 0 && wrapped == 18);
    assert(VisionLink_DmaSpans(256, 128, 128, &start, &count, &wrapped));
    assert(count == 0 && wrapped == 0);
    assert(!VisionLink_DmaSpans(256, 128, 257, &start, &count, &wrapped));

    static char line[8192];
    while (fgets(line, sizeof(line), stdin)) {
        const uint32_t now = (uint32_t)strtoul(line + 2, NULL, 10);
        if (line[0] == 'T') {
            VisionControl control;
            if (VisionLink_PrepareControl(&link, now, &control)) {
                VisionLink_ControlStarted(&link, &control, now);
                fwrite(control.data, 1, control.size, stdout);
            } else puts("-");
        } else if (line[0] == 'R') {
            const char *hex = strchr(line + 2, ' ');
            assert(hex != NULL);
            ++hex;
            while (hex[0] != '\n' && hex[0] != '\0') {
                const char pair[] = {hex[0], hex[1], '\0'};
                const uint8_t byte = (uint8_t)strtoul(pair, NULL, 16);
                VisionLink_Feed(&link, &byte, 1u, now);
                hex += 2;
            }
            puts("ok");
        } else if (line[0] == 'L') {
            VisionLink_TransportLoss(&link);
            puts("ok");
        } else if (line[0] == 'H') {
            VisionLink_AllowSession(&link, now != 0u);
            puts("ok");
        } else if (line[0] == 'M') {
            unsigned mode, station, target;
            assert(sscanf(line + 2, "%u %u %u", &mode, &station, &target) == 3);
            assert(target <= UINT8_MAX);
            const VisionScan scan = {(VisionMode)mode, (VisionStation)station, (uint8_t)target};
            if (VisionLink_ScanIsValid(scan)) {
                VisionLink_SelectScan(&link, scan);
                puts("ok");
            } else puts("invalid");
        } else if (line[0] == 'S') {
            unsigned round, state, zone, picks, places, elapsed;
            char task[16], fault[17];
            assert(sscanf(line + 2, "%u %u %u %u %u %u %15s %16s", &round, &state, &zone, &picks, &places,
                          &elapsed, task, fault) == 8);
            VisionStatus status = {.round_id = (uint16_t)round, .elapsed_ds = (uint16_t)elapsed,
                                   .state = (VisionStatusState)state, .zone = (uint8_t)zone,
                                   .picks = (uint8_t)picks, .places = (uint8_t)places};
            if (strcmp(task, "-")) memcpy(status.task, task, strlen(task) + 1u);
            if (strcmp(fault, "-")) memcpy(status.fault, fault, strlen(fault) + 1u);
            VisionLink_SetStatus(&link, &status);
            puts("ok");
        } else if (line[0] == 'K') {
            VisionFeatures f;
            if (!VisionLink_TakeFeatures(&link, &f)) puts("-");
            else {
                printf("%lu %lu %u %u %u", (unsigned long)f.frame_id, (unsigned long)f.received_ms,
                       (unsigned)f.age_ms, (unsigned)f.point_count, (unsigned)f.edge_count);
                for (unsigned i = 0; i < f.point_count; ++i)
                    printf(" p:%u,%u,%u,%u", f.points[i].kind, f.points[i].u, f.points[i].v, f.points[i].score);
                for (unsigned i = 0; i < f.edge_count; ++i)
                    printf(" e:%u,%u,%u,%u,%u,%u", f.edges[i].kind, f.edges[i].u1, f.edges[i].v1,
                           f.edges[i].u2, f.edges[i].v2, f.edges[i].score);
                puts("");
            }
        } else if (line[0] == 'D') {
            const VisionDiagnostics *d = &link.diagnostics;
            printf("%u %u %u %lu %lu %u %s %u %lu %u\n", (unsigned)d->peer_alive, (unsigned)d->mode_confirmed,
                   (unsigned)d->observation.valid, (unsigned long)d->accepted_frames,
                   (unsigned long)d->rejected_frames, (unsigned)d->observation.has_pixels,
                   d->observation.task_code[0] ? d->observation.task_code : "-",
                   (unsigned)d->peer_fault, (unsigned long)d->feature_frames, (unsigned)d->observation.camera_id);
        } else return 2;
        fflush(stdout);
    }
    return ferror(stdin) ? 1 : 0;
}
