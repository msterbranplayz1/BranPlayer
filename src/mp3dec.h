#ifndef MP3DEC_H
#define MP3DEC_H
#include <stdint.h>
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif
struct z_mp3dec_t;
typedef struct z_mp3dec_t z_mp3dec_t;
typedef struct {
    int16_t *samples;
    int sample_count;
    int channels;
    int sample_rate;
} mp3_pcm_t;

/* Full-file decode (decodes entire MP3 data at once) */
z_mp3dec_t *z_mp3dec_create(void);
void z_mp3dec_destroy(z_mp3dec_t *d);
int z_mp3dec_decode(z_mp3dec_t *d, const uint8_t *data, size_t size, mp3_pcm_t *out);

/* Progressive background decode into a caller-owned buffer ("decode as
 * media is being played"): the pipelined engine writes at int16 slot
 * base_i16 of buf (capacity buf_cap_i16 slots), starting from byte
 * offset start_offset (0 = file start; call z_mp3dec_reset +
 * z_mp3dec_seek_to_sample for a re-anchored run). *progress (optional)
 * receives the frame-aligned, frame-ordered int16 write mark while
 * decoding; *cancel (optional) is polled between frames (in-flight
 * frames complete, so the stop is always frame-aligned and contiguous).
 * out->sample_count = the run's ABSOLUTE end in samples; out->samples
 * aliases the caller buffer. Returns 0 = EOF, 1 = cancelled (partial,
 * contiguous), -1 = error, -2 = cannot use the pipeline (buffer too
 * small / scan mismatch / no threads). */
int z_mp3dec_decode_bg(z_mp3dec_t *d, const uint8_t *data, size_t size,
                       size_t start_offset, int16_t *buf, int64_t buf_cap_i16,
                       int64_t base_i16,
                       volatile int64_t *progress, volatile const int *cancel,
                       mp3_pcm_t *out);

/* Frame-level decode for streaming playback.
 * Decodes one MP3 frame (1152 samples for MPEG-1, 576 for MPEG-2).
 * Caller manages offset - advance by frame_bytes after each call.
 * Enables streaming, seeking, and progress tracking. */
int z_mp3dec_decode_frame(z_mp3dec_t *d, const uint8_t *data, size_t size,
                          size_t *offset, mp3_pcm_t *out);

/* Zero-copy streaming decode: decodes the next frame directly into the
 * caller's interleaved PCM buffer (pcm_cap in int16 slots, must be >= 2304).
 * Returns interleaved sample count (0 = no audio frame, e.g. VBR tag),
 * or negative on error. *offset advances past the consumed bytes.
 * channels/sample_rate report the stream format (valid after the first
 * audio frame). */
int z_mp3dec_decode_stream(z_mp3dec_t *d, const uint8_t *data, size_t size,
                           size_t *offset, int16_t *pcm, int pcm_cap,
                           int *channels, int *sample_rate);

/* Frame-header scan: exact total sample count and stream format,
 * without decoding. Returns the total, or negative if no MP3 frames. */
int64_t z_mp3dec_scan_info(const uint8_t *data, size_t size,
                           int *sample_rate, int *channels);

/* Reset decoder state for seeking.
 * Clears overlap buffers, bit reservoir, and scalefactor history.
 * Call before seeking to a new position. */
void z_mp3dec_reset(z_mp3dec_t *d);

/* Find byte offset of frame at given sample index for instant seeking.
 * Returns byte offset in MP3 data, or 0 if not found. */
size_t z_mp3dec_seek_to_sample(z_mp3dec_t *d, const uint8_t *data, size_t size,
                               int target_sample);

#ifdef __cplusplus
}
#endif
#endif
