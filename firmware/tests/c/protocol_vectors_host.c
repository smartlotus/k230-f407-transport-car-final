/* Byte-stream runner used to compare the C parser with the Python codec.
 * N        start a fresh parser
 * F <hex>  feed bytes; prints "type,seq" per accepted frame separated by ';', or "-" */
#include "protocol.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

int main(void)
{
    static char line[8192];
    static k230_parser parser;
    k230_init(&parser, 250);
    while (fgets(line, sizeof(line), stdin)) {
        if (line[0] == 'N') {
            k230_init(&parser, 250);
            puts("ok");
        } else if (line[0] == 'F') {
            const char *hex = line + 2;
            int any = 0;
            while (hex[0] && hex[0] != '\n' && hex[1]) {
                const char pair[] = {hex[0], hex[1], '\0'};
                if (k230_feed(&parser, (uint8_t)strtoul(pair, NULL, 16), 0)) {
                    printf("%s%c,%u", any ? ";" : "", parser.frame.type, (unsigned)parser.frame.seq);
                    any = 1;
                }
                hex += 2;
            }
            puts(any ? "" : "-");
        } else return 2;
        fflush(stdout);
    }
    return ferror(stdin) ? 1 : 0;
}
