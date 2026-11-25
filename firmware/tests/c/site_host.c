/* Site_FitCircleCenter driver: reads a blob of cases on stdin, writes one
 * 16-byte result per case (uint8 ok + 3 pad + float cx, cy, rms).
 * Case record: u32 n, f32 radius, f32 guess[2], then n * f32[2] points. */
#include "site.h"
#include <stdio.h>
#include <string.h>

static unsigned rd32(const unsigned char *p)
{
    return (unsigned)p[0] | ((unsigned)p[1] << 8) | ((unsigned)p[2] << 16) |
           ((unsigned)p[3] << 24);
}

static float rdf(const unsigned char *p)
{
    unsigned u = rd32(p);
    float f;
    memcpy(&f, &u, 4);
    return f;
}

int main(void)
{
    unsigned char hdr[4];
    if (fread(hdr, 1, 4, stdin) != 4) return 2;
    const unsigned count = rd32(hdr);
    for (unsigned c = 0; c < count; ++c) {
        unsigned char ch[16];
        if (fread(ch, 1, 16, stdin) != 16) return 3;
        const unsigned n = rd32(ch);
        const float radius = rdf(ch + 4);
        float guess[2] = {rdf(ch + 8), rdf(ch + 12)};
        if (n > 64u) return 5;
        float pts[64][2];
        for (unsigned i = 0; i < n; ++i) {
            unsigned char pb[8];
            if (fread(pb, 1, 8, stdin) != 8) return 6;
            pts[i][0] = rdf(pb);
            pts[i][1] = rdf(pb + 4);
        }
        float out[2] = {0.0f, 0.0f}, rms = 0.0f;
        const bool ok = Site_FitCircleCenter((const float (*)[2])pts, n,
                                              radius, guess, out, &rms);
        unsigned char res[16] = {0};
        res[0] = ok ? 1u : 0u;
        memcpy(res + 4, &out[0], 4);
        memcpy(res + 8, &out[1], 4);
        memcpy(res + 12, &rms, 4);
        if (fwrite(res, 1, 16, stdout) != 16) return 7;
    }
    return 0;
}
