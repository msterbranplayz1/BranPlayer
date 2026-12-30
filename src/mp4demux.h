#ifndef MP4DEMUX_H
#define MP4DEMUX_H
#include <stdint.h>
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif

/* =============================================================================
 *  Z MP4 Demuxer - ISO Base Media File Format (ISO/IEC 14496-12) parser.
 *
 *  100% hand-rolled.  No libmp4v2, no libisomedia, no FFmpeg demuxer, no
 *  GStreamer.  Parses:
 *    - ftyp, moov(mvhd, trak(tkhd, mdia(mdhd, hdlr, minf(stbl)))))
 *    - stsd: avc1/avc3 + avcC, mp4a + esds, mjpg/mp4v, av01
 *    - stts: decoding-time-to-sample
 *    - ctts: composition-time-offset (optional)
 *    - stsc: sample-to-chunk
 *    - stsz/stz2: sample sizes
 *    - stco/co64: chunk offsets
 *    - stss: sync sample (keyframe) table for seeking
 *    - elst: edit list (for PTS shifting / initial composition offset)
 *
 *  The public API exposes per-sample DTS/PTS lookup, keyframe-seeking, and
 *  chunk-iterative sample reading.  The decoder consumes one sample at a
 *  time via mp4_read_sample().
 * ==========================================================================*/

typedef struct mp4_t mp4_t;
typedef enum { MP4_TRACK_NONE=0, MP4_TRACK_VIDEO, MP4_TRACK_AUDIO,
               MP4_TRACK_SUBTITLE } mp4_track_type_t;

typedef struct {
    mp4_track_type_t type;
    int track_id;          /* tkhd track_ID                                */
    int timescale;         /* mdia timescale (ticks per second)            */
    int64_t duration;      /* track duration in timescale ticks            */
    double duration_sec;   /* duration / timescale                         */

    /* Video-only fields */
    int width, height;     /* display dimensions (tkhd)                    */
    char codec_fourcc[5];  /* 'avc1', 'av01', 'mjpg', 'mp4v', ...          */
    char mkv_codec[40];    /* Matroska codec ID ("V_MPEGH/ISO/HEVC")
                            * for tracks the mkv demuxer kept visible for
                            * the player's codec gate; empty for MP4 and
                            * for every decodable track.                  */

    /* Audio-only fields */
    int sample_rate, channels, bits_per_sample, bytes_per_sample;
    char audio_format[5];  /* 'mp4a', 'raw ', 'twos', ...                  */

    /* Sample table (shared by audio + video) */
    uint32_t sample_count;
    uint32_t *sample_sizes;       /* per-sample size in bytes           */
    uint64_t *sample_offsets;     /* per-sample file offset (computed)  */
    int32_t  *sample_dts_delta;   /* per-sample DTS delta in ticks      */
    int64_t  *sample_dts;         /* cumulative DTS in ticks            */
    int32_t  *sample_pts_offset;  /* per-sample PTS offset (ctts) ticks */
    int32_t  *sample_pts;         /* cumulative PTS in ticks (incl elst)*/
    /* display-order index -- sample indices sorted by
     * sample_pts (stable: ties keep container order).  B-frame
     * content stores samples in DECODE order with out-of-order PTS,
     * so every "position by display time" question (the present
     * target, the seek landing frame, scrub targets) must go through
     * this index, never a raw scan of sample_pts.  NULL on tracks
     * that never built it (audio; defensive fallbacks). */
    int32_t  *disp_order;         /* display rank -> sample index */
    int32_t  *disp_rank;         /* sample index -> display rank
                                  * (the inverse; NULL alongside) */

    /* Keyframe index (stss) for seeking. If NULL, all samples are
     * treated as sync samples (typical for audio). */
    uint32_t *sync_samples;
    uint32_t sync_sample_count;

    /* Codec-specific config data extracted from stsd */
    uint8_t *codec_config;        /* esds AudioSpecificConfig for AAC,
                                   * avcC for H.264, etc.                */
    uint32_t codec_config_size;

    /* Edit list (first non-empty edit; has_elst=0 when absent).
     * media_time is in TRACK timescale ticks -- for an AAC audio track
     * (timescale == sample_rate) it is the encoder-priming sample count
     * to skip (typically 1024). seg_duration is in MOVIE timescale. */
    int64_t elst_media_time;
    int64_t elst_seg_duration;
    int      has_elst;

    /* (MKV + sub menu): container-native track metadata.
     * language = ISO 639-2/T code ("eng"; Matroska Language element,
     * MP4 mdhd packed language; "und" when neither is present).
     * sub_kind = subtitle payload format: "tx3g" (MP4 timed text),
     * "srt"/"ass"/"ssa"/"vtt" (Matroska S_TEXT variants).  track_name
     * = the Matroska Name element (display name like "English SDH"). */
    char language[8];
    char sub_kind[8];
    char track_name[48];

    /* (, MKV only): DiscardPadding ns carried by the
     * track's FINAL audio block -- the mkvmerge Opus tail trim (the
     * container twin of the Ogg last-page granule end-trim).  0 when
     * the element is absent or sat on a non-final block.  The Opus
     * container arm consumes it; all other paths ignore it. */
    int64_t tail_discard_ns;
} mp4_track_t;

/* Open / close.  mp4_open does NOT take ownership of `data`; the caller
 * must keep it alive until mp4_close().  Returns NULL on parse failure. */
mp4_t *mp4_open(const uint8_t *data, size_t size);
void mp4_close(mp4_t *mp4);

/* build a demux handle from externally-built track tables (the
 * from-scratch Matroska demuxer's output).  The mp4_t COPIES the track
 * structs and TAKES OWNERSHIP of every heap array inside them (they are
 * released by mp4_close exactly like MP4-parsed tracks); the caller's
 * mp4_track_t array itself is only read and stays caller-owned.  The
 * caller keeps owning `data`.  track_count is clamped to 16; a count
 * below 1 fails. */
mp4_t *mp4_from_tracks(const uint8_t *data, size_t size,
                       const mp4_track_t *tracks, int track_count);

/* the encoder tool string from the MP4 metadata (moov.udta.meta
 * .ilst."(c)too".data -- what ffmpeg/Lavf, HandBrake & friends write;

 * "" when the file carries none). */
const char *mp4_encoder_tool(const mp4_t *m);

/* (r37) the embedded cover art (moov.udta.meta.ilst."covr".data): a
 * pointer into the mp4's OWN mapped bytes -- the mapping must stay
 * alive until the caller copies them out; NULL when the file carries
 * no cover. */
const uint8_t *mp4_cover_data(const mp4_t *m, size_t *sz);

/* Track enumeration. */
int mp4_track_count(const mp4_t *mp4);
const mp4_track_t *mp4_get_track(const mp4_t *mp4, int i);

/* Read one sample's bytes (allocates a new buffer; caller frees with free()). */
size_t mp4_read_sample(const mp4_t *m, const mp4_track_t *t, int idx, uint8_t **out);

/* ZERO-COPY view of one sample's bytes inside the resident file
 * map (no malloc, no memcpy). Valid while the mp4_t stays open and
 * until the caller is done reading (nothing writes the map). Returns
 * NULL + *sz_out=0 on the same error conditions mp4_read_sample has.
 * For callers that consume the sample synchronously -- this replaces
 * the per-sample malloc+memcpy+free entirely. */
const uint8_t *mp4_sample_view(const mp4_t *m, const mp4_track_t *t,
                               int idx, size_t *sz_out);

/* Read `count` consecutive samples starting at `start` into `dst`.
 * `dst` must be large enough; returns total bytes read, 0 on error. */
size_t mp4_read_sample_range(const mp4_t *m, const mp4_track_t *t,
                             int start, int count, uint8_t *dst);

/* ---- New seeking/timing API --------------------------------------------- */

/* Find the sample index whose PTS is >= time_ms (milliseconds).
 * For video tracks, snaps to the nearest preceding keyframe.
 * Returns the sample index, or -1 if no such sample. */
int mp4_seek_to_time(const mp4_t *m, const mp4_track_t *t, int64_t time_ms);

/* Find the sample index whose PTS is closest to (and not after) the given
 * tick value in this track's timescale.  Used for A/V sync decisions.
 * on tracks with the display-order index built (video
 * with B-frame reordering) this returns the sample whose DISPLAY
 * window covers the tick -- exact on out-of-order PTS. */
int mp4_find_sample_by_pts(const mp4_t *m, const mp4_track_t *t, int64_t pts_ticks);

/* build the display-order index (disp_order) -- sample
 * indices stable-sorted by sample_pts.  Call AFTER the pts table is
 * final (elst applied / all blocks emitted).  Returns 0 ok, -1 when
 * unavailable (lookups fall back to the legacy monotone scan). */
int mp4_build_disp_order(mp4_track_t *t);

/* the display RANK covering pts_ticks (-1 when the
 * index is unavailable).  Rank space: dense, monotone along the
 * emission order -- the presentation core's native coordinate. */
int mp4_find_display_rank(const mp4_t *m, const mp4_track_t *t,
                          int64_t pts_ticks);

/* Convert sample index -> PTS in milliseconds (after edit list applied). */
int64_t mp4_sample_pts_ms(const mp4_t *m, const mp4_track_t *t, int idx);

/* Convert sample index -> DTS in milliseconds. */
int64_t mp4_sample_dts_ms(const mp4_t *m, const mp4_track_t *t, int idx);

/* Get PTS for sample idx in ticks (track timescale). */
int64_t mp4_sample_pts_ticks(const mp4_t *m, const mp4_track_t *t, int idx);

/* Get DTS for sample idx in ticks (track timescale). */
int64_t mp4_sample_dts_ticks(const mp4_t *m, const mp4_track_t *t, int idx);

/* True if sample idx is a keyframe (sync sample). */
int mp4_is_keyframe(const mp4_t *m, const mp4_track_t *t, int idx);

/* Find the nearest keyframe at or before sample idx.  Returns idx if no
 * sync table is present (treated as all-sync, e.g. audio). */
int mp4_prev_keyframe(const mp4_t *m, const mp4_track_t *t, int idx);

/* Find the nearest keyframe at or after sample idx. */
int mp4_next_keyframe(const mp4_t *m, const mp4_track_t *t, int idx);

#ifdef __cplusplus
}
#endif
#endif
