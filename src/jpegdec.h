#ifndef JPEGDEC_H
#define JPEGDEC_H
#include <stdint.h>
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif
typedef struct { uint8_t *rgb; int width, height, components; } jpeg_image_t;
int jpeg_decode(const uint8_t *data, size_t size, jpeg_image_t *img);
void jpeg_image_free(jpeg_image_t *img);
#ifdef __cplusplus
}
#endif
#endif
