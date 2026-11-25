#include "host_car.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* SIL entry: run N 10 ms cycles with no peer on either link and print the status line
 * every 100 steps. M1-7 adds replay. Always exits 0. */
int main(int argc, char **argv)
{
    long steps = 300;
    for (int i = 1; i < argc; ++i) {
        if (!strcmp(argv[i], "--steps") && i + 1 < argc) steps = strtol(argv[++i], NULL, 10);
    }
    if (steps < 0) steps = 0;
    Host_Reset();
    Host_Init();
    char line[4096];
    for (long i = 0; i < steps; ++i) {
        Host_SetClock((uint32_t)(i + 1) * 10u);
        Host_Step();
        if ((i + 1) % 100 == 0) {
            Host_StatusLine(line, sizeof(line));
            puts(line);
        }
    }
    return 0;
}
