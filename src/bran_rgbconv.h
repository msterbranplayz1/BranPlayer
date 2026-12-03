/* bran_rgbconv.h -- paint-side RGB24 -> BGRA32 conversion.
 *
 * THE COLOR-ORDER CONTRACT (learned the hard way,):
 *   - every decoder in this project (av1dec / h264dec / jpegdec)
 *     emits 24bpp RGB with R at byte 0 (verified at each converter);
 *   - every Windows paint surface we use is BGR-order: 24bpp and
 *     32bpp BI_RGB DIBs (GDI) and DXGI_FORMAT_B8G8R8A8_UNORM (D2D).
 * Before the video paint paths widened RGB into BGR surfaces
 * WITHOUT the swizzle ("widen_bgr_bgra" preserved byte order), so
 * red and blue traded places on screen; album art alone swizzled
 * correctly, which is why only video looked wrong.
 *
 * This module is the ONE swizzle point. scripts/rgb_gate.c unit-gates
 * it (known vectors: pure red -> B=0,G=0,R=255,A=255 in byte order
 * 00 00 FF FF, block + tail pixels). If a new paint path needs RGB24
 * video, route it through here -- never widen raw decoder output. */
#ifndef BRAN_RGBCONV_H
#define BRAN_RGBCONV_H

#include <stdint.h>

/* Widen npix RGB24 pixels to BGRA32 (alpha forced opaque 255),
 * swapping R and B on the way (see header comment). dst must have
 * room for npix*4 bytes, src holds npix*3. Safe for npix < 4
 * (scalar tail). ~2-3ms per 1440p frame. */
void bran_widen_rgb_bgra(const uint8_t *src, uint8_t *dst, int npix);

#endif
