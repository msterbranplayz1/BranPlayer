#ifndef AACDEC_H
#define AACDEC_H
#include <stdint.h>
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif

typedef struct aacdec_t aacdec_t;

typedef struct {
    int16_t *samples;     /* interleaved PCM samples */
    int sample_count;     /* samples per channel */
    int channels;
    int sample_rate;
    /* 1 = the samples buffer is DECODER-OWNED (a 4-deep ring
     * inside aacdec_t) -- do NOT free it; it stays valid until 4 more
     * decode_frame calls rotate the ring. 0 = caller-owned (free it),
 * the pre- contract. Consumers that keep the PCM longer must
     * copy it out first. */
    int persistent;
} aac_pcm_t;

/* Create AAC decoder from AudioSpecificConfig (from MP4 esds) */
aacdec_t *aacdec_create(const uint8_t *config, int config_size);

/* Decode one raw frame (from MP4 sample data) */
int aacdec_decode_frame(aacdec_t *dec, const uint8_t *data, size_t size, aac_pcm_t *out);

/* Decode entire buffer (all frames) */
int aacdec_decode(aacdec_t *dec, const uint8_t *data, size_t size, aac_pcm_t *out);

void aacdec_destroy(aacdec_t *dec);

#ifdef __cplusplus
}
#endif
#endif
