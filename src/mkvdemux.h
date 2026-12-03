#ifndef MKVDEMUX_H
#define MKVDEMUX_H
#include <stdint.h>
#include <stddef.h>
#include "mp4demux.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =============================================================================
 * mkvdemux.h - Z Matroska / WebM demuxer (, written from scratch).
 *
 *  100% hand-rolled EBML/Matroska: no libmatroska, no libebml, no FFmpeg
 *  demuxer.  Parses:
 *    - EBML header (magic + DocType check)
 *    - Segment > Info (TimestampScale, Duration, Title, MuxingApp,
 *      WritingApp)
 *    - Segment > Tracks > TrackEntry (TrackNumber, TrackType, CodecID,
 *      CodecPrivate, Language, Name, DefaultDuration, Video{PixelWidth,
 *      PixelHeight, Display*}, Audio{SamplingFrequency, Channels,
 *      BitDepth})
 *    - Segment > Cluster > { Timestamp, SimpleBlock, BlockGroup >
 *      { Block, BlockDuration } } with all four lacing modes
 *
 *  The output is deliberately shaped as the player's existing container
 *  interface: mkv_demux_handle() returns an mp4_t whose tracks carry the
 *  SAME per-sample tables (sizes/offsets/pts/durations/sync) the MP4
 *  path builds, so the entire playback pipeline (video decode thread,
 *  AAC background decode, A/V sync, keyframe seeking, embedded subs)
 *  runs unchanged.  Track timescale is fixed at 1000 (millisecond
 *  ticks); Matroska block timestamps are converted with TimestampScale.
 *
 *  Codec mapping:
 *    V_AV1                 -> MP4_TRACK_VIDEO   "av01" (av1C config)
 *    V_MPEG4/ISO/AVC       -> MP4_TRACK_VIDEO   "avc1" (avcC config)
 *    V_MJPEG               -> MP4_TRACK_VIDEO   "mjpg" (full JFIF frames)
 *    A_AAC*                -> MP4_TRACK_AUDIO   "mp4a" (ASC config)
 *    A_PCM/INT/LIT (16bit) -> MP4_TRACK_AUDIO   "raw "
 *    S_TEXT/UTF8           -> MP4_TRACK_SUBTITLE "srt"
 *    S_TEXT/SSA|ASS        -> MP4_TRACK_SUBTITLE "ass"
 *    S_TEXT/WEBVTT         -> MP4_TRACK_SUBTITLE "vtt"
 *  (anything else: track skipped, logged in the debug log)
 * ==========================================================================*/

typedef struct mkv_t mkv_t;

/* Open + fully parse a Matroska/WebM view. `data` stays caller-owned and
 * must outlive both this handle and the demux handle. Returns NULL when
 * the view is not MKV/WebM or carries no usable blocks.:
 * ONE fill pass over the clusters (growable tables, exact-size shrink
 * afterwards -- steady-state memory identical to the two-pass era at
 * half the walk).: the segment range is
 * PrefetchVirtualMemory'd before the scan where the OS supports it
 * (BRAN_NOPREFETCH=1 disables). */
mkv_t *mkv_open(const uint8_t *data, size_t size);

/* HEADER-ONLY codec probe for the pre-window gate.
 * Walks the EBML head + Segment children up to Tracks (no clusters, no
 * attachments -- big elements are skipped by size, their bytes never
 * touched) and returns the FIRST video + FIRST audio track in the same
 * mp4_track_t shape the deep open produces, with real CodecPrivate
 * copies (the AAC config-less refusal keys off config presence).
 * Returns 0 when the view is not parseable MKV -- the caller then falls
 * through to the deep open's own reporting, exactly like a NULL
 * mkv_open(); the probe itself never refuses.  A track with neither a
 * mapped fourcc/format nor a codec ID string is treated as absent
 * (parity with the deep open dropping it from the demux view). */
typedef struct {
    mp4_track_t video, audio;   /* zeroed when absent; codec_config owned */
    int has_video, has_audio;
} mkv_probe_t;
int mkv_probe_header(const uint8_t *data, size_t size, mkv_probe_t *out);
void mkv_probe_free(mkv_probe_t *p);   /* frees the two configs */

/* Free the mkv_t (Info strings only). NEVER frees the demux handle --
 * ownership of the sample tables passed to the player with the demux
 * handle; the player's normal mp4_close() path releases them. */
void mkv_close(mkv_t *m);

/* The mp4_t-compatible demux handle (borrowed). */
mp4_t *mkv_demux_handle(mkv_t *m);

/* Segment Info strings ("" when absent) -- the encoder badge source. */
const char *mkv_title(const mkv_t *m);

/* attached files (the fansub font set). The data views stay
 * valid for the lifetime of the caller-owned file buffer. */
int mkv_attachment_count(const mkv_t *m);
const char *mkv_attachment_name(const mkv_t *m, int i);
const char *mkv_attachment_mime(const mkv_t *m, int i);
const uint8_t *mkv_attachment_data(const mkv_t *m, int i, size_t *bytes);
const char *mkv_writing_app(const mkv_t *m);
const char *mkv_muxing_app(const mkv_t *m);

/* sharded cluster-walk diagnostics, valid after the most
 * recent mkv_open() (zeroed when the sharded path did not run).  The
 * player's loader stat-emits this; BRAN_MKVSHARD=1 forces the serial
 * walk, BRAN_MKVSHARD_TABLECHECK=1 runs BOTH and compares every
 * sample table, the keyframe marks and the DiscardPadding cursor
 * (check: 1 MATCH / -1 MISMATCH, serial tables win a mismatch). */
typedef struct {
    int sharded;         /* 1 = the sharded path produced the tables */
    int k, clusters;     /* workers used, clusters the prescan saw */
    double scan_ms;      /* wall time of the sharded walk */
    int check;           /* 0 none, 1 MATCH, -1 MISMATCH (serial won) */
    long check_rows, check_kf;   /* rows / kf entries compared */
} mkv_shard_info_t;
const mkv_shard_info_t *mkv_shard_info(void);

#ifdef __cplusplus
}
#endif
#endif
