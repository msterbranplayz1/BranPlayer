#ifndef ARTSC_H
#define ARTSC_H
#include <stdint.h>
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif

/* Album-art scaler: center-crop an RGB24 image to a square region and
 * scale it to tw x th BGRA (Windows DIB order: B,G,R,A), written to out
 * (must hold tw*th*4 bytes).
 *
 * Downscale (crop side >= target): exact area average -- every source
 * pixel inside the output pixel's rational footprint contributes to the
 * sum with weight 1 (integer box resampling; no aliasing, no skipped
 * input pixels).  The retired in-player scaler was per-output-pixel
 * float bilinear, which samples only 4 of the covered source pixels and
 * aliases on large ratios.
 *
 * Upscale (crop side < target): bilinear.
 *
 * Returns 0 on success, -1 on invalid arguments.
 */
int artsc_scale(const uint8_t *rgb, int w, int h,
                int tw, int th,
                uint8_t *out);

#ifdef __cplusplus
}
#endif
#endif
