/* bran_rgbconv.c -- see bran_rgbconv.h for the color-order contract.
 * Clean-room implementation; the 4-pixel block path moves 12 source
 * bytes through three 32-bit loads and emits four BGRA pixels with
 * the R/B swap folded into the byte algebra (same cost as a plain
 * widen -- the swap is register permutes, not extra passes). */
#include "bran_rgbconv.h"

void bran_widen_rgb_bgra(const uint8_t *src, uint8_t *dst, int npix) {
    int i = 0;
    /* Process 4 pixels (12 src bytes -> 16 dst bytes) per iteration.
     * Little-endian loads: A = bytes [s0 s1 s2 s3], B = [s4 s5 s6 s7],
     * C = [s8 s9 s10 s11]; pixel k = [R G B] at s3k..s3k+2.
     * Output pixel = [B G R 255]. */
    for (; i + 4 <= npix; i += 4, src += 12, dst += 16) {
        uint32_t a = *(const uint32_t *)(src);
        uint32_t b = *(const uint32_t *)(src + 4);
        uint32_t c = *(const uint32_t *)(src + 8);
        /* p0: R=s0 G=s1 B=s2 -> dst [s2 s1 s0 255] */
        ((uint32_t *)dst)[0] = ((a >> 16) & 0xFFu)
                             | (((a >> 8) & 0xFFu) << 8)
                             | ((a & 0xFFu) << 16)
                             | 0xFF000000u;
        /* p1: R=s3 G=s4 B=s5 -> [s5 s4 s3 255] */
        ((uint32_t *)dst)[1] = ((b >> 8) & 0xFFu)
                             | ((b & 0xFFu) << 8)
                             | ((a >> 24) & 0xFFu) << 16
                             | 0xFF000000u;
        /* p2: R=s6 G=s7 B=s8 -> [s8 s7 s6 255] */
        ((uint32_t *)dst)[2] = (c & 0xFFu)
                             | ((b >> 24) & 0xFFu) << 8
                             | (((b >> 16) & 0xFFu) << 16)
                             | 0xFF000000u;
        /* p3: R=s9 G=s10 B=s11 -> [s11 s10 s9 255] */
        ((uint32_t *)dst)[3] = ((c >> 24) & 0xFFu)
                             | (((c >> 16) & 0xFFu) << 8)
                             | (((c >> 8) & 0xFFu) << 16)
                             | 0xFF000000u;
    }
    /* Scalar tail: odd pixel counts. */
    for (; i < npix; i++, src += 3, dst += 4) {
        dst[0] = src[2];   /* B */
        dst[1] = src[1];   /* G */
        dst[2] = src[0];   /* R */
        dst[3] = 255;      /* A */
    }
}
