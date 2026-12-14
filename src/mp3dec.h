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
 * Caller manages offset — advance by frame_bytes after each call.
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

/* ---- Windowed (v1.0.5) source variants ----------------------------------
 * The same frame-header walks as scan_info / seek_to_sample, driven
 * through a caller pin callback instead of one contiguous buffer:
 * the player feeds these from a sliding window over a read-only file
 * mapping, so a 100 MB MP3 costs a few MB of RAM instead of a whole
 * -file heap image. The walk logic is SHARED with the contiguous API
 * (the contiguous forms are thin wrappers over a trivial whole-buffer
 * pin), so both agree byte-for-byte by construction.
 *
 *   typedef const uint8_t *(*z_mp3_pin_fn)(void *ctx, size_t off,
 *                                          size_t min_len,
 *                                          size_t *out_len);
 *
 * Contract: make [off, off+min_len) readable (clamped to `size`) and
 * return P with P[0] = byte at `off`; set *out_len to the span's valid
 * length from off (>= min(min_len, size-off)). The span stays valid
 * until the next pin call. Returning NULL aborts the walk. */
typedef const uint8_t *(*z_mp3_pin_fn)(void *ctx, size_t off, size_t min_len,
                                       size_t *out_len);

int64_t z_mp3dec_scan_info_src(void *ctx, size_t size, int *sample_rate,
                               int *channels, z_mp3_pin_fn pin);
size_t z_mp3dec_seek_to_sample_src(z_mp3dec_t *d, void *ctx, size_t size,
                                   int target_sample, z_mp3_pin_fn pin);

/* ---- Sparse seek map (v1.0.5 round 2) -------------------------------------
 * A seek on a huge file used to walk every frame header from byte 0 --
 * O(whole file) parse work on the caller's thread (the field report:
 * holding the seek-back key pegged a core and cut the audio). The map
 * is a small set of frame CHECKPOINTS (byte offset + the exact
 * cumulative sample count at that boundary) recorded while a scan walk
 * counts the file; seek_to_sample_map() starts the SAME walk at the
 * last checkpoint at/below the target, so a seek parses a bounded
 * handful of headers no matter where the target is or how big the
 * file is.
 *
 * Exactness: every checkpoint is a true layer-3 frame boundary with
 * its exact cumulative count, produced by the same deterministic
 * forward walk the from-byte-0 seek runs; the walk carries no state
 * besides (offset, samples_so_far), so a walk started at a checkpoint
 * reproduces the from-byte-0 walk's every decision -- including the
 * EOF clamp to the last frame and the pin-failure contract (the
 * seekmap bench gate proves offset-for-offset agreement, contiguous
 * AND windowed, on the corpus).
 *
 * Ownership: the map owns ck (malloc); z_mp3dec_seekmap_free releases
 * it. A map built by scan_info_*_map may be shared read-only by any
 * number of threads once published (it is immutable after the walk). */
typedef struct {
    size_t   off;       /* byte offset of a layer-3 frame boundary */
    int64_t  samples;   /* cumulative samples BEFORE that frame */
} z_mp3_ck_t;
typedef struct {
    z_mp3_ck_t *ck;     /* ascending by off and samples; ck[0] is the
                         * file's first counted frame (samples = 0) */
    int      n;
} z_mp3_seekmap_t;

void z_mp3dec_seekmap_free(z_mp3_seekmap_t *map);

/* scan_info with checkpoint recording (map may be NULL = plain scan).
 * The recording costs a compare + an occasional store per frame; the
 * returned total/format are identical to the plain forms. */
int64_t z_mp3dec_scan_info_src_map(void *ctx, size_t size, int *sample_rate,
                                   int *channels, z_mp3_pin_fn pin,
                                   z_mp3_seekmap_t *map);
int64_t z_mp3dec_scan_info_map(const uint8_t *data, size_t size,
                               int *sample_rate, int *channels,
                               z_mp3_seekmap_t *map);

/* seek_to_sample through a checkpoint map (map may be NULL/empty =
 * the plain from-byte-0 walk). Identical return value to the plain
 * forms for every target; only the work done differs. */
size_t z_mp3dec_seek_to_sample_map(z_mp3dec_t *d, void *ctx, size_t size,
                                   int target_sample, z_mp3_pin_fn pin,
                                   const z_mp3_seekmap_t *map);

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
