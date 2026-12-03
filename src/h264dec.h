#ifndef H264DEC_H
#define H264DEC_H
#include <stdint.h>
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif

typedef struct h264dec_t h264dec_t;

/* Create H.264 decoder from avcC config data (from MP4) */
h264dec_t *h264dec_create(const uint8_t *avcc_data, int avcc_size,
                           int width, int height);

/* Decode one frame (NAL units from MP4 sample data).
 * Returns 0 on success, fills rgb_out with width*height*3 bytes of RGB. */
int h264dec_decode_frame(h264dec_t *dec, const uint8_t *data, size_t size,
                          uint8_t *rgb_out);

/* nonzero once a B slice has been decoded (display-order
 * reorder active; callers must not skip non-reference samples). */
int h264dec_reorder_active(const h264dec_t *dec);
void h264dec_flush(h264dec_t *dec);   /* EOS tailout (reorder streams) */

void h264dec_destroy(h264dec_t *dec);

#ifdef __cplusplus
}
#endif
#endif
