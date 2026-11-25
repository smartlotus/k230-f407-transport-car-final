#include "vision_link.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

int main(void)
{
    VisionLink link;
    VisionLink_Init(&link);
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

    char line[4096];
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
        } else if (line[0] == 'M') {
            unsigned mode, station, target;
            assert(sscanf(line + 2, "%u %u %u", &mode, &station, &target) == 3);
            assert(target <= UINT8_MAX);
            const VisionScan scan = {(VisionMode)mode, (VisionStation)station, (uint8_t)target};
            if (VisionLink_ScanIsValid(scan)) {
                VisionLink_SelectScan(&link, scan);
                puts("ok");
            } else puts("invalid");
        } else if (line[0] == 'D') {
            const VisionDiagnostics *d = &link.diagnostics;
            printf("%u %u %u %lu %lu %u %s\n", (unsigned)d->peer_alive, (unsigned)d->mode_confirmed,
                   (unsigned)d->observation.valid, (unsigned long)d->accepted_frames,
                   (unsigned long)d->rejected_frames, (unsigned)d->observation.has_pixels,
                   d->observation.task_code[0] ? d->observation.task_code : "-");
        } else return 2;
        fflush(stdout);
    }
    return ferror(stdin) ? 1 : 0;
}
