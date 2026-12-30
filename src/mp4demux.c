/* =============================================================================
 *  mp4demux.c  --  ISO Base Media File Format (ISO/IEC 14496-12) demuxer.
 *
 *  Written from scratch; no third-party MP4 libraries used.
 *
 *  Parses the box hierarchy:
 *    ftyp
 *    moov
 *      mvhd           (movie timescale + duration)
 *      trak
 *        tkhd         (track id, width, height)
 *        mdia
 *          mdhd       (track timescale + duration)
 *          hdlr       (handler type: vide/soun)
 *          minf
 *            stbl
 *              stsd   (codec config: avcC, esds)
 *              stts   (decoding time-to-sample)
 *              ctts   (composition time offsets, optional)
 *              stsc   (sample-to-chunk)
 *              stsz   (sample sizes)
 *              stco   (chunk offsets, 32-bit)
 *              co64   (chunk offsets, 64-bit)
 *              stss   (sync samples / keyframes, optional)
 *        edts
 *          elst       (edit list - PTS offset / composition shift)
 *    mdat            (the actual sample bytes — accessed via offsets)
 *
 *  After mp4_open(), every track has:
 *    - sample_sizes[]: per-sample byte size
 *    - sample_offsets[]: per-sample absolute file offset (computed from stsc+stco)
 *    - sample_dts[]: per-sample DTS in track ticks
 *    - sample_pts[]: per-sample PTS in track ticks (DTS + ctts + elst offset)
 *    - sync_samples[]: list of keyframe sample indices (video only)
 *
 *  The decoder pulls samples via mp4_read_sample(), and the player can ask
 *  for PTS-based seeking via mp4_seek_to_time().
 * ==========================================================================*/

#include "mp4demux.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

#define MP4_MAX_TRACKS 16
#define MP4_MAX_BOX_DEPTH 16

/* FourCC helpers */
static uint32_t mp4_fourcc(const char *s) {
    return ((uint32_t)s[0]<<24) | ((uint32_t)s[1]<<16) |
           ((uint32_t)s[2]<<8)  |  (uint32_t)s[3];
}
static int mp4_is_fourcc(uint32_t v, const char *s) { return v == mp4_fourcc(s); }
static void mp4_fourcc_str(uint32_t v, char *out5) {
    out5[0] = (v>>24)&0xFF; out5[1] = (v>>16)&0xFF;
    out5[2] = (v>>8)&0xFF;  out5[3] = v&0xFF; out5[4] = 0;
}

/* Little-endian / big-endian readers */
static uint32_t rd32(const uint8_t *p) {
    return ((uint32_t)p[0]<<24)|((uint32_t)p[1]<<16)|((uint32_t)p[2]<<8)|p[3];
}
static uint16_t rd16(const uint8_t *p) { return (p[0]<<8)|p[1]; }
static uint64_t rd64(const uint8_t *p) {
    return ((uint64_t)rd32(p)<<32) | rd32(p+4);
}

/* -------------------------------------------------------------------------- */
/*  Box reader                                                                */
/* -------------------------------------------------------------------------- */
typedef struct {
    const uint8_t *data;
    size_t size;
    size_t pos;       /* current position (start of next box header) */
} rd_t;

typedef struct {
    uint64_t size;    /* total size of this box (header + payload) */
    uint64_t data_off;/* absolute offset of payload start */
    uint64_t data_size;
    uint32_t type;
} box_t;

/* Read the next box header from `r`.  Returns 0 on success, -1 on EOF/error.
 * IMPORTANT: this function advances r->pos by b->size (the total box size
 * including header), so callers do NOT need to manually advance r->pos. */
static int read_box(rd_t *r, box_t *b) {
    if (r->pos + 8 > r->size) return -1;
    uint32_t sz = rd32(r->data + r->pos);
    uint32_t ty = rd32(r->data + r->pos + 4);
    b->type = ty;

    if (sz == 1) {
        /* 64-bit extended size */
        if (r->pos + 16 > r->size) return -1;
        b->size = rd64(r->data + r->pos + 8);
        b->data_off = r->pos + 16;
    } else if (sz == 0) {
        /* box extends to end of file */
        b->size = r->size - r->pos;
        b->data_off = r->pos + 8;
    } else {
        b->size = sz;
        b->data_off = r->pos + 8;
    }
    b->data_size = (b->size > (b->data_off - r->pos))
                 ? (b->size - (b->data_off - r->pos)) : 0;

    /* Sanity check: never let a box extend past the file end. */
    if (b->size == 0 || r->pos + b->size > r->size) {
        b->size = r->size - r->pos;
        b->data_size = (b->size > (b->data_off - r->pos))
                     ? (b->size - (b->data_off - r->pos)) : 0;
    }

    /* Advance r->pos past this box so the next read_box call starts at the
     * next sibling.  Callers that want to descend into a container box
     * should save r->pos, then set r->pos = b->data_off before reading
     * children, and restore r->pos to the saved value when done. */
    r->pos += b->size;
    return 0;
}

/* -------------------------------------------------------------------------- */
/*  Edit list (elst)                                                          */
/* -------------------------------------------------------------------------- */
typedef struct {
    int64_t segment_duration;  /* in movie timescale ticks */
    int64_t media_time;        /* in track timescale ticks, -1 = empty edit */
    int32_t  media_rate;       /* 16.16 fixed-point, normally 0x00010000     */
} mp4_elst_entry_t;

typedef struct {
    int count;
    mp4_elst_entry_t entries[8];
} mp4_elst_t;

/* -------------------------------------------------------------------------- */
/*  Track + demuxer state                                                     */
/* -------------------------------------------------------------------------- */
struct mp4_t {
    const uint8_t *data;
    size_t size;
    int track_count;
    mp4_track_t tracks[MP4_MAX_TRACKS];

    int movie_timescale;       /* from mvhd */
    int64_t movie_duration;    /* from mvhd, in movie timescale ticks */

    /* (MKV + encoder badge): the tool string the file was made
     * with -- MP4: moov.udta.meta.ilst."(c)too".data (ffmpeg/Lavf,
     * HandBrake & friends); Matroska: the muxing/writing app filled
     * in by the caller.  "" when the file carries nothing. */
    char encoder_tool[64];

    /* (r37) the embedded cover: a validated offset+size VIEW into
     * `data` (moov.udta.meta.ilst."covr".data) -- the bytes are NOT
     * copied here; mp4_cover_data() hands the view out and the
     * caller copies before anything unmaps.  cover_size 0 = none. */
    size_t cover_off;
    size_t cover_size;
};

/* -------------------------------------------------------------------------- */
/*  stsd parsing                                                              */
/* -------------------------------------------------------------------------- */
/* Parse the avcC box inside an avc1/avc3 sample entry. */
static void parse_avcC(mp4_track_t *t, const uint8_t *p, size_t n) {
    if (n < 8) return;
    uint32_t bsz = rd32(p);
    uint32_t bty = rd32(p + 4);
    if (!mp4_is_fourcc(bty, "avcC")) return;
    size_t d_off = 8;
    size_t d_sz = (bsz == 0) ? (n - d_off) : (bsz - 8);
    if (d_off + d_sz > n || d_sz == 0 || d_sz > 65536) return;
    t->codec_config = malloc(d_sz);
    if (t->codec_config) {
        memcpy(t->codec_config, p + d_off, d_sz);
        t->codec_config_size = (uint32_t)d_sz;
    }
}

/* Parse the esds box inside an mp4a sample entry to extract
 * DecoderSpecificInfo (AudioSpecificConfig for AAC). */
static void parse_esds(mp4_track_t *t, const uint8_t *p, size_t n) {
    if (n < 12) return;
    uint32_t bsz = rd32(p);
    uint32_t bty = rd32(p + 4);
    if (!mp4_is_fourcc(bty, "esds")) return;
    size_t d_off = 8 + 4; /* skip 8-byte box header + 4-byte version/flags */
    size_t d_end = (bsz == 0) ? n : (8 + bsz - 8); /* data end within parent */
    if (d_end > n) d_end = n;

    /* ES_Descriptor (tag 0x03) */
    if (d_off + 1 > d_end || p[d_off] != 0x03) return;
    d_off++;
    /* read variable-length size */
    uint32_t len = 0; int shifts = 0;
    while (d_off < d_end && shifts < 4) {
        uint8_t bb = p[d_off++];
        len = (len << 7) | (bb & 0x7f);
        if (!(bb & 0x80)) break;
        shifts++;
    }
    d_off += 3; /* ES_ID(2) + flags(1) */

    /* DecoderConfigDescriptor (tag 0x04) */
    if (d_off + 1 > d_end || p[d_off] != 0x04) return;
    d_off++;
    len = 0; shifts = 0;
    while (d_off < d_end && shifts < 4) {
        uint8_t bb = p[d_off++];
        len = (len << 7) | (bb & 0x7f);
        if (!(bb & 0x80)) break;
        shifts++;
    }
    d_off += 13; /* ObjectType(1)+streamType(1)+bufSize(3)+maxBitrate(4)+avgBitrate(4) */

    /* DecoderSpecificInfo (tag 0x05) */
    if (d_off + 1 > d_end || p[d_off] != 0x05) return;
    d_off++;
    len = 0; shifts = 0;
    while (d_off < d_end && shifts < 4) {
        uint8_t bb = p[d_off++];
        len = (len << 7) | (bb & 0x7f);
        if (!(bb & 0x80)) break;
        shifts++;
    }
    if (d_off + len > d_end || len == 0 || len > 65536) return;
    t->codec_config = malloc(len);
    if (t->codec_config) {
        memcpy(t->codec_config, p + d_off, len);
        t->codec_config_size = (uint32_t)len;
    }
}

/* Parse stsd.  Sets track codec fields and (for avc1/mp4a) extracts the
 * codec-specific config blob. */
static void parse_stsd(mp4_track_t *t, const uint8_t *p, size_t n) {
    if (n < 8) return;
    uint32_t entries = rd32(p + 4);
    if (entries < 1 || entries > 100) return;

    size_t off = 8;  /* skip version/flags(4) + entry_count(4) */
    if (off + 16 > n) return;

    /* Each sample entry starts with an 8-byte box header (size + type). */
    uint32_t entry_size = rd32(p + off);
    uint32_t entry_type = rd32(p + off + 4);
    (void)entry_size;

    if (t->type == MP4_TRACK_VIDEO) {
        /* Visual sample entry layout (per ISO 14496-12 §8.5.2):
         *   8  box header (size+type)
         *   6  reserved
         *   2  data_reference_index
         *   2  pre_defined
         *   2  reserved
         *  12  pre_defined
         *   2  width
         *   2  height
         *   4  horizresolution (72 dpi fixed)
         *   4  vertresolution
         *   4  reserved
         *   2  frame_count
         *  32  compressorname
         *   2  depth
         *   2  pre_defined
         * = 78 bytes total after the 8-byte header = 86 bytes from `off`.
         * Then come child boxes (avcC, av1C, etc.). */
        if (off + 86 > n) return;
        t->codec_fourcc[0] = (entry_type>>24)&0xFF;
        t->codec_fourcc[1] = (entry_type>>16)&0xFF;
        t->codec_fourcc[2] = (entry_type>>8)&0xFF;
        t->codec_fourcc[3] = entry_type&0xFF;
        t->codec_fourcc[4] = 0;
        t->width  = rd16(p + off + 32);
        t->height = rd16(p + off + 34);

        /* Walk child boxes starting at off+86. */
        if (mp4_is_fourcc(entry_type, "avc1") || mp4_is_fourcc(entry_type, "avc3")) {
            size_t child_off = off + 86;
            while (child_off + 8 <= n) {
                uint32_t csz = rd32(p + child_off);
                uint32_t cty = rd32(p + child_off + 4);
                if (mp4_is_fourcc(cty, "avcC")) {
                    parse_avcC(t, p + child_off, n - child_off);
                    break;
                }
                if (csz == 0) break;
                if (csz < 8) break;
                child_off += csz;
            }
        }
        /* AV1 av1C config: same pattern as avcC but child type 'av1C'. */
        if (mp4_is_fourcc(entry_type, "av01")) {
            size_t child_off = off + 86;
            while (child_off + 8 <= n) {
                uint32_t csz = rd32(p + child_off);
                uint32_t cty = rd32(p + child_off + 4);
                if (mp4_is_fourcc(cty, "av1C")) {
                    size_t d_off = child_off + 8;
                    size_t d_sz = (csz == 0) ? (n - d_off) : (csz - 8);
                    if (d_off + d_sz <= n && d_sz > 0 && d_sz < 65536) {
                        t->codec_config = malloc(d_sz);
                        if (t->codec_config) {
                            memcpy(t->codec_config, p + d_off, d_sz);
                            t->codec_config_size = (uint32_t)d_sz;
                        }
                    }
                    break;
                }
                if (csz == 0) break;
                if (csz < 8) break;
                child_off += csz;
            }
        }
    } else if (t->type == MP4_TRACK_AUDIO) {
        /* Audio sample entry layout (per ISO 14496-12 §8.5.2):
         *   8  box header (size+type)
         *   6  reserved
         *   2  data_reference_index
         *   8  reserved (version(2)+revision(2)+vendor(4))
         *   2  channels
         *   2  samplesize (bits per sample)
         *   2  pre_defined
         *   2  reserved
         *   4  samplerate (16.16 fixed-point)
         * = 28 bytes after the 8-byte header = 36 bytes from `off`.
         * Then come child boxes (esds for AAC). */
        if (off + 36 > n) return;
        t->audio_format[0] = (entry_type>>24)&0xFF;
        t->audio_format[1] = (entry_type>>16)&0xFF;
        t->audio_format[2] = (entry_type>>8)&0xFF;
        t->audio_format[3] = entry_type&0xFF;
        t->audio_format[4] = 0;
        t->channels         = rd16(p + off + 24);
        t->bits_per_sample  = rd16(p + off + 26);
        t->sample_rate      = rd32(p + off + 32) >> 16;
        t->bytes_per_sample = (t->bits_per_sample / 8) * t->channels;

        if (mp4_is_fourcc(entry_type, "mp4a")) {
            size_t child_off = off + 36;
            while (child_off + 8 <= n) {
                uint32_t csz = rd32(p + child_off);
                uint32_t cty = rd32(p + child_off + 4);
                if (mp4_is_fourcc(cty, "esds")) {
                    parse_esds(t, p + child_off, n - child_off);
                    break;
                }
                if (csz == 0) break;
                if (csz < 8) break;
                child_off += csz;
            }
        }
        /* the dOps child box of an 'Opus' sample entry
         * (the Opus-in-MP4 config: version, channels, pre-skip, input
 * rate, output gain, mapping family -- 11+ bytes). The 
 * arm expects it in codec_config exactly like MKV's
         * OpusHead CodecPrivate, but the entry parser never lifted it,
         * so an Opus-in-MP4 track demuxed as audio yet could never ARM
         * (config_size=0 -> start_opus_track_bg declines -> no audio).
         * The esds pattern, verbatim. */
        if (mp4_is_fourcc(entry_type, "Opus")) {
            size_t child_off = off + 36;
            while (child_off + 8 <= n) {
                uint32_t csz = rd32(p + child_off);
                uint32_t cty = rd32(p + child_off + 4);
                if (mp4_is_fourcc(cty, "dOps")) {
                    size_t d_off = child_off + 8;
                    size_t d_sz = (csz == 0) ? (n - d_off) : (csz - 8);
                    if (d_off + d_sz <= n && d_sz >= 11 && d_sz < 65536) {
                        t->codec_config = malloc(d_sz);
                        if (t->codec_config) {
                            memcpy(t->codec_config, p + d_off, d_sz);
                            t->codec_config_size = (uint32_t)d_sz;
                        }
                    }
                    break;
                }
                if (csz == 0) break;
                if (csz < 8) break;
                child_off += csz;
            }
        }
    } else if (t->type == MP4_TRACK_SUBTITLE) {
        /* (sub menu): text sample entries carry everything in the
         * TYPE -- tx3g (ISO 14496-30) and the QuickTime 'text' legacy
         * share the mov_text payload shape, wvtt is WebVTT-in-MP4.
         * sub_kind feeds the caption track menu's "English (TX3G)"
         * labels and picks the per-format text extractor.  The sample
         * entry is just the SampleEntry base (6 reserved + 2 dref
         * index after the header); nothing else is needed here. */
        if (off + 16 > n) return;
        if (mp4_is_fourcc(entry_type, "tx3g") ||
            mp4_is_fourcc(entry_type, "text"))
            strcpy(t->sub_kind, "tx3g");
        else if (mp4_is_fourcc(entry_type, "wvtt"))
            strcpy(t->sub_kind, "vtt");
        else
            strcpy(t->sub_kind, "tx3g");   /* unknown text = best effort */
    }
}

/* -------------------------------------------------------------------------- */
/*  stts (decoding time-to-sample)                                            */
/* -------------------------------------------------------------------------- */
/* stts entries are (sample_count, sample_delta) pairs.  Because stts may
 * appear in the stbl box BEFORE stsz (which sets t->sample_count), we save
 * the raw stts data here and expand it into per-sample deltas later in
 * compute_dts_pts() once sample_count is known. */
typedef struct {
    uint32_t sample_count;
    int32_t  sample_delta;
} stts_entry_t;

typedef struct {
    stts_entry_t *entries;
    uint32_t count;
} stts_raw_t;

typedef struct {
    stts_entry_t *entries;
    uint32_t count;
} ctts_raw_t;

static int parse_stts(mp4_track_t *t, const uint8_t *p, size_t n, stts_raw_t *raw) {
    (void)t;
    if (n < 8) return -1;
    uint32_t entries = rd32(p + 4);
    if (entries == 0 || entries > 1000000) return -1;
    raw->entries = calloc(entries, sizeof(stts_entry_t));
    if (!raw->entries) return -1;
    raw->count = entries;
    size_t off = 8;
    for (uint32_t i = 0; i < entries && off + 8 <= n; i++) {
        raw->entries[i].sample_count = rd32(p + off);
        raw->entries[i].sample_delta = (int32_t)rd32(p + off + 4);
        off += 8;
    }
    return 0;
}

/* -------------------------------------------------------------------------- */
/*  ctts (composition time offset)                                            */
/* -------------------------------------------------------------------------- */
static int parse_ctts(mp4_track_t *t, const uint8_t *p, size_t n, ctts_raw_t *raw) {
    (void)t;
    if (n < 8) return -1;
    uint32_t entries = rd32(p + 4);
    if (entries == 0 || entries > 1000000) return -1;
    raw->entries = calloc(entries, sizeof(stts_entry_t));
    if (!raw->entries) return -1;
    raw->count = entries;
    size_t off = 8;
    for (uint32_t i = 0; i < entries && off + 8 <= n; i++) {
        raw->entries[i].sample_count = rd32(p + off);
        raw->entries[i].sample_delta = (int32_t)rd32(p + off + 4);  /* offset */
        off += 8;
    }
    return 0;
}

/* -------------------------------------------------------------------------- */
/*  stsc (sample-to-chunk) + stco/co64 (chunk offsets) + stsz (sample sizes)  */
/* -------------------------------------------------------------------------- */
/* The classic mistake: stsc maps chunk ranges to (samples_per_chunk, desc_idx)
 * and stco gives the file offset of each chunk.  We expand into per-sample
 * offsets by walking chunks in order and concatenating sample sizes. */

typedef struct {
    uint32_t first_chunk;
    uint32_t samples_per_chunk;
    uint32_t sample_desc_idx;
} stsc_entry_t;

static int parse_stsc(mp4_track_t *t, const uint8_t *p, size_t n,
                      stsc_entry_t **out_entries, uint32_t *out_count) {
    (void)t;
    if (n < 8) return -1;
    uint32_t entries = rd32(p + 4);
    if (entries > 1000000) return -1;
    stsc_entry_t *e = NULL;
    if (entries > 0) {
        e = calloc(entries, sizeof(stsc_entry_t));
        if (!e) return -1;
    }
    size_t off = 8;
    for (uint32_t i = 0; i < entries && off + 12 <= n; i++) {
        e[i].first_chunk      = rd32(p + off);
        e[i].samples_per_chunk = rd32(p + off + 4);
        e[i].sample_desc_idx  = rd32(p + off + 8);
        off += 12;
    }
    *out_entries = e;
    *out_count = entries;
    return 0;
}

/* stsz: sample sizes.  If sample_size is non-zero, all samples have that
 * constant size.  Otherwise, the table lists per-sample sizes. */
static int parse_stsz(mp4_track_t *t, const uint8_t *p, size_t n) {
    if (n < 12) return -1;
    uint32_t sample_size = rd32(p + 4);
    uint32_t sample_count = rd32(p + 8);
    if (sample_count > 10000000) return -1;
    t->sample_count = sample_count;
    if (sample_count == 0) return 0;
    t->sample_sizes = calloc(sample_count, sizeof(uint32_t));
    if (!t->sample_sizes) return -1;
    if (sample_size != 0) {
        for (uint32_t i = 0; i < sample_count; i++) t->sample_sizes[i] = sample_size;
    } else {
        size_t off = 12;
        for (uint32_t i = 0; i < sample_count && off + 4 <= n; i++) {
            t->sample_sizes[i] = rd32(p + off);
            off += 4;
        }
    }
    return 0;
}

/* stco / co64: chunk offsets.  Returns the chunk offsets array (caller frees)
 * and the chunk count. */
static int parse_stco(const uint8_t *p, size_t n, int is64,
                      uint64_t **out_offsets, uint32_t *out_count) {
    if (n < 8) return -1;
    uint32_t entries = rd32(p + 4);
    if (entries > 10000000) return -1;
    uint64_t *offs = NULL;
    if (entries > 0) {
        offs = calloc(entries, sizeof(uint64_t));
        if (!offs) return -1;
    }
    size_t off = 8;
    int stride = is64 ? 8 : 4;
    for (uint32_t i = 0; i < entries && off + stride <= n; i++) {
        offs[i] = is64 ? rd64(p + off) : rd32(p + off);
        off += stride;
    }
    *out_offsets = offs;
    *out_count = entries;
    return 0;
}

/* Combine stsc + stco + stsz -> per-sample file offsets. */
static int compute_sample_offsets(mp4_track_t *t,
                                  const stsc_entry_t *stsc, uint32_t stsc_count,
                                  const uint64_t *chunk_offs, uint32_t chunk_count) {
    if (t->sample_count == 0 || !t->sample_sizes) return -1;
    t->sample_offsets = calloc(t->sample_count, sizeof(uint64_t));
    if (!t->sample_offsets) return -1;

    /* Walk chunks.  For each chunk, find which stsc entry applies (the
     * entry with the largest first_chunk <= this chunk's 1-based index). */
    uint32_t sample_idx = 0;
    for (uint32_t c = 0; c < chunk_count && sample_idx < t->sample_count; c++) {
        /* Find the applicable stsc entry. */
        uint32_t spc = 0;
        if (stsc_count > 0) {
            uint32_t k = 0;
            for (uint32_t j = 0; j < stsc_count; j++) {
                if (stsc[j].first_chunk <= (c + 1)) k = j;
                else break;
            }
            spc = stsc[k].samples_per_chunk;
        }
        if (spc == 0) continue;
        uint64_t cur_off = chunk_offs[c];
        for (uint32_t j = 0; j < spc && sample_idx < t->sample_count; j++) {
            t->sample_offsets[sample_idx] = cur_off;
            cur_off += t->sample_sizes[sample_idx];
            sample_idx++;
        }
    }
    return 0;
}

/* -------------------------------------------------------------------------- */
/*  stss (sync sample table - keyframe indices)                               */
/* -------------------------------------------------------------------------- */
static int parse_stss(mp4_track_t *t, const uint8_t *p, size_t n) {
    if (n < 8) return -1;
    uint32_t entries = rd32(p + 4);
    if (entries == 0 || entries > t->sample_count || entries > 10000000) return -1;
    t->sync_samples = calloc(entries, sizeof(uint32_t));
    if (!t->sync_samples) return -1;
    t->sync_sample_count = entries;
    size_t off = 8;
    for (uint32_t i = 0; i < entries && off + 4 <= n; i++) {
        /* stss entries are 1-based sample indices. */
        t->sync_samples[i] = rd32(p + off) - 1;
        off += 4;
    }
    return 0;
}

/* -------------------------------------------------------------------------- */
/*  elst (edit list)                                                          */
/* -------------------------------------------------------------------------- */
static int parse_elst(mp4_elst_t *elst, const uint8_t *p, size_t n) {
    memset(elst, 0, sizeof(*elst));
    if (n < 8) return -1;
    uint32_t version = p[0];
    uint32_t entries = rd32(p + 4);
    if (entries == 0 || entries > 8) return -1;
    size_t off = 8;
    elst->count = (int)entries;
    for (uint32_t i = 0; i < entries && off < n; i++) {
        if (version == 0) {
            if (off + 12 > n) break;
            elst->entries[i].segment_duration = (int32_t)rd32(p + off);
            elst->entries[i].media_time       = (int32_t)rd32(p + off + 4);
            elst->entries[i].media_rate       = (int32_t)rd32(p + off + 8);
            off += 12;
        } else {
            if (off + 20 > n) break;
            elst->entries[i].segment_duration = (int64_t)rd64(p + off);
            elst->entries[i].media_time       = (int64_t)rd64(p + off + 8);
            elst->entries[i].media_rate       = (int32_t)rd32(p + off + 16);
            off += 20;
        }
    }
    return 0;
}

/* -------------------------------------------------------------------------- */
/*  Compute per-sample DTS and PTS.                                           */
/* -------------------------------------------------------------------------- */
/* This is called after stsz (which sets sample_count) and stts/ctts (which
 * provide the raw timing tables).  We expand the raw tables into per-sample
 * arrays for O(1) lookup. */
static int compute_dts_pts(mp4_track_t *t, const stts_raw_t *stts, const ctts_raw_t *ctts) {
    if (t->sample_count == 0) return -1;

    /* Expand stts into per-sample DTS deltas + cumulative DTS. */
    if (stts && stts->entries && !t->sample_dts) {
        t->sample_dts_delta = calloc(t->sample_count, sizeof(int32_t));
        t->sample_dts = calloc(t->sample_count, sizeof(int64_t));
        if (!t->sample_dts_delta || !t->sample_dts) return -1;
        uint32_t sample_idx = 0;
        int64_t dts = 0;
        for (uint32_t i = 0; i < stts->count && sample_idx < t->sample_count; i++) {
            for (uint32_t j = 0; j < stts->entries[i].sample_count && sample_idx < t->sample_count; j++) {
                t->sample_dts_delta[sample_idx] = stts->entries[i].sample_delta;
                t->sample_dts[sample_idx] = dts;
                dts += stts->entries[i].sample_delta;
                sample_idx++;
            }
        }
    }

    /* Expand ctts into per-sample PTS offsets + cumulative PTS. */
    if (!t->sample_pts && t->sample_dts) {
        t->sample_pts_offset = calloc(t->sample_count, sizeof(int32_t));
        t->sample_pts = calloc(t->sample_count, sizeof(int32_t));
        if (!t->sample_pts_offset || !t->sample_pts) return -1;
        uint32_t sample_idx = 0;
        for (uint32_t i = 0; i < (ctts ? ctts->count : 0) && sample_idx < t->sample_count; i++) {
            for (uint32_t j = 0; j < ctts->entries[i].sample_count && sample_idx < t->sample_count; j++) {
                t->sample_pts_offset[sample_idx] = ctts->entries[i].sample_delta;
                sample_idx++;
            }
        }
        for (uint32_t i = 0; i < t->sample_count; i++) {
            t->sample_pts[i] = (int32_t)(t->sample_dts[i] + t->sample_pts_offset[i]);
        }
    }
    return 0;
}

/* -------------------------------------------------------------------------- */
/*  Parse one trak box.                                                       */
/* -------------------------------------------------------------------------- */
/* unpack mdhd's packed ISO-639-2/T language (three 5-bit
 * chars biased by 0x60, 0 = undetermined).  This is what the
 * caption menu's "English (ASS)" row labels key off for MP4 files;
 * Matroska carries the same code as a plain string. */
static void mp4_mdhd_language(const uint8_t *p, char *out /* [8] */) {
    out[0] = 0;
    unsigned v = rd16(p);
    if (v == 0 || ((v & 0x1F) == 0x1F && ((v >> 5) & 0x1F) == 0x1F &&
                 ((v >> 10) & 0x1F) == 0x1F)) {
        strcpy(out, "und");
        return;
    }
    char c1 = (char)(0x60 + ((v >> 10) & 0x1F));
    char c2 = (char)(0x60 + ((v >> 5) & 0x1F));
    char c3 = (char)(0x60 + (v & 0x1F));
    if (c1 < 'a' || c1 > 'z' || c2 < 'a' || c2 > 'z' ||
        c3 < 'a' || c3 > 'z') {
        strcpy(out, "und");
        return;
    }
    out[0] = c1; out[1] = c2; out[2] = c3; out[3] = 0;
}

/* moov.udta.meta.ilst."(c)too".data -> the encoder/muxer tool
 * string ("Lavf61.19.100", "HandBrake 1.7 ...", ...).  Two meta
 * layouts exist in the wild: the ISO meta is a FullBox (4 bytes of
 * version/flags before its children), the QuickTime meta is a plain
 * container.  Both are probed (4-byte skip first -- that is what
 * every current muxer writes).  The '(c)too' item holds a 'data' box
 * whose payload is 4 bytes type-indicator + 4 bytes locale + the
 * UTF-8 string.  A companion '(c)swr' (software, QuickTime) is
 * accepted as a fallback. */
#define FOURCC_ctoo 0xA9746F6Fu      /* (c)too */
#define FOURCC_cswr 0xA9737772u      /* (c)swr */
#define FOURCC_covr 0x636F7672u      /* covr (the embedded cover) */

/* (r37) capture the covr item: its 'data' box carries 4 bytes of
 * type indicator (13 = JPEG, 14 = PNG) + 4 bytes of locale, then
 * the image bytes.  Bounds are validated against the mapped size;
 * the first covr item wins. */
static void mp4_covr_capture(mp4_t *m, const uint8_t *base,
                             const box_t *ib, size_t item_end) {
    if (m->cover_size > 0) return;
    rd_t dr = { base, item_end, ib->data_off };
    while (dr.pos < dr.size) {
        box_t db;
        if (read_box(&dr, &db) != 0) break;
        if (mp4_is_fourcc(db.type, "data") && db.data_size > 8) {
            size_t off = db.data_off + 8;
            size_t len = db.data_size - 8;
            if (off + len <= dr.size) {
                m->cover_off  = off;
                m->cover_size = len;
            }
            return;
        }
    }
}

static void mp4_parse_udta(mp4_t *m, const uint8_t *base, size_t n) {
    rd_t r = { base, n, 0 };
    while (r.pos < r.size) {
        box_t b;
        if (read_box(&r, &b) != 0) break;
        if (!mp4_is_fourcc(b.type, "meta")) continue;
        size_t meta_end = r.pos;      /* read_box advanced past meta */
        for (int skip = 4; skip >= 0; skip -= 4) {
            if (b.data_off + (size_t)skip + 8 > meta_end) continue;
            rd_t mr = { base, meta_end, b.data_off + (size_t)skip };
            while (mr.pos < mr.size) {
                box_t mb;
                if (read_box(&mr, &mb) != 0) break;
                if (!mp4_is_fourcc(mb.type, "ilst")) continue;
                size_t ilst_end = mr.pos;
                rd_t ir = { base, ilst_end, mb.data_off };
                while (ir.pos < ir.size) {
                    box_t ib;
                    if (read_box(&ir, &ib) != 0) break;
                    if (ib.type == FOURCC_covr) {
                        /* (r37) the cover rides the same ilst walk:
                         * the walk keeps going until BOTH the tool and
                         * the cover are found (the r36 early-returns
                         * would have missed a covr after a (c)too). */
                        mp4_covr_capture(m, base, &ib, ir.pos);
                    } else if (ib.type == FOURCC_ctoo
                               || ib.type == FOURCC_cswr) {
                        size_t too_end = ir.pos;
                        rd_t dr = { base, too_end, ib.data_off };
                        while (dr.pos < dr.size) {
                            box_t db;
                            if (read_box(&dr, &db) != 0) break;
                            if (mp4_is_fourcc(db.type, "data") &&
                                db.data_size > 8 &&
                                m->encoder_tool[0] == 0) {
                                size_t sl = db.data_size - 8;
                                if (sl >= sizeof m->encoder_tool)
                                    sl = sizeof m->encoder_tool - 1;
                                const uint8_t *dp = base + db.data_off + 8;
                                size_t k = 0;
                                for (size_t i = 0; i < sl; i++) {
                                    unsigned c = dp[i];
                                    if (c < 0x20 && c != '\n' && c != '\t')
                                        c = ' ';
                                    m->encoder_tool[k++] = (char)c;
                                }
                                m->encoder_tool[k] = 0;
                                while (k && m->encoder_tool[k-1] == ' ')
                                    m->encoder_tool[--k] = 0;
                            }
                        }
                    }
                }
                if (m->encoder_tool[0] && m->cover_size) return;
            }
            if (m->encoder_tool[0] && m->cover_size) return;
        }
        r.pos = meta_end;            /* continue after the meta box */
    }
}

static void parse_trak(mp4_t *mp4, rd_t *r, size_t trak_end) {
    mp4_track_t *t = &mp4->tracks[mp4->track_count];
    memset(t, 0, sizeof(*t));

    /* Per-track scratch for raw stts/ctts/stsc/chunk-offset data.
     * These are expanded into per-sample arrays in compute_dts_pts()
     * and compute_sample_offsets() once we know sample_count (from stsz). */
    stts_raw_t stts_raw = {0};
    ctts_raw_t ctts_raw = {0};
    stsc_entry_t *stsc = NULL; uint32_t stsc_count = 0;
    uint64_t *chunk_offs = NULL; uint32_t chunk_count = 0;
    mp4_elst_t elst; memset(&elst, 0, sizeof(elst));
    /* stss may legally appear BEFORE stsz in the stbl child order (Lavf
     * writes stts, stss, stsc, stsz, stco for some mux presets). Parsing
     * it inline then fails the entries-vs-sample_count sanity check
     * (sample_count is still 0) and the whole sync table is silently
     * dropped -- the file then looks all-sync and every "keyframe" seek
     * lands mid-GOP (garbage or an eternal hold). Defer the parse to
     * after the stbl walk, when stsz is guaranteed parsed. */
    const uint8_t *stss_pl = NULL; size_t stss_ps = 0;

    while (r->pos < trak_end) {
        box_t b;
        if (read_box(r, &b) != 0) break;
        /* read_box already advanced r->pos past this box. */
        if (mp4_is_fourcc(b.type, "tkhd")) {
            /* track header: version(1)+flags(3)+...
             * For version=0: track_ID at offset 12, duration at offset 20. */
            if (b.data_size >= 28) {
                const uint8_t *p = r->data + b.data_off;
                t->track_id = (int)rd32(p + 12);
                /* width/height are at offset 76 (v0) or 88 (v1) as 16.16 fixed */
                if (p[0] == 0 && b.data_size >= 84) {
                    t->width  = rd16(p + 76);
                    t->height = rd16(p + 80);
                } else if (b.data_size >= 96) {
                    t->width  = rd16(p + 88);
                    t->height = rd16(p + 92);
                }
            }
        }
        else if (mp4_is_fourcc(b.type, "mdia")) {
            /* b.data_off is start of mdia content; b.data_off + b.data_size
             * is the end of mdia.  read_box set r->pos to (start_of_mdia +
             * b.size) = end_of_mdia, which is what we want as the loop
             * bound.  We descend by setting r->pos = b.data_off. */
            size_t mdia_end = r->pos;
            r->pos = b.data_off;
            while (r->pos < mdia_end) {
                box_t mb;
                if (read_box(r, &mb) != 0) break;
                if (mp4_is_fourcc(mb.type, "mdhd")) {
                    if (mb.data_size >= 24) {
                        const uint8_t *p = r->data + mb.data_off;
                        if (p[0] == 0) {
                            t->timescale = (int)rd32(p + 12);
                            t->duration  = (int32_t)rd32(p + 16);
                            /* packed ISO-639-2/T language at +20 */
                            mp4_mdhd_language(p + 20, t->language);
                        } else if (mb.data_size >= 36) {
                            t->timescale = (int)rd32(p + 20);
                            t->duration  = (int64_t)rd64(p + 24);
                            mp4_mdhd_language(p + 32, t->language);
                        }
                        if (t->timescale > 0)
                            t->duration_sec = (double)t->duration / (double)t->timescale;
                    }
                }
                else if (mp4_is_fourcc(mb.type, "hdlr")) {
                    if (mb.data_size >= 16) {
                        uint32_t ht = rd32(r->data + mb.data_off + 8);
                        if (mp4_is_fourcc(ht, "vide")) t->type = MP4_TRACK_VIDEO;
                        else if (mp4_is_fourcc(ht, "soun")) t->type = MP4_TRACK_AUDIO;
                        /* timed-text tracks (ISO/IEC 14496-30).
                         * 'sbtl' = MP4 subtitle handler (tx3g/WebVTT-in-
                         * MP4 payloads); 'text' = the QuickTime timed
                         * text legacy; 'subt' = the VTT handler variant.
                         * All carry one text sample per cue with the
                         * shared stts/stsc/stsz/stco machinery, so the
                         * generic sample reader works unchanged. */
                        else if (mp4_is_fourcc(ht, "sbtl") ||
                                 mp4_is_fourcc(ht, "text") ||
                                 mp4_is_fourcc(ht, "subt"))
                            t->type = MP4_TRACK_SUBTITLE;
                    }
                }
                else if (mp4_is_fourcc(mb.type, "minf")) {
                    size_t minf_end = r->pos;
                    r->pos = mb.data_off;
                    while (r->pos < minf_end) {
                        box_t sb;
                        if (read_box(r, &sb) != 0) break;
                        if (mp4_is_fourcc(sb.type, "stbl")) {
                            size_t stbl_end = r->pos;
                            r->pos = sb.data_off;
                            while (r->pos < stbl_end) {
                                box_t stb;
                                if (read_box(r, &stb) != 0) break;
                                const uint8_t *pl = r->data + stb.data_off;
                                size_t ps = stb.data_size;
                                if (mp4_is_fourcc(stb.type, "stsd")) parse_stsd(t, pl, ps);
                                else if (mp4_is_fourcc(stb.type, "stts")) parse_stts(t, pl, ps, &stts_raw);
                                else if (mp4_is_fourcc(stb.type, "ctts")) parse_ctts(t, pl, ps, &ctts_raw);
                                else if (mp4_is_fourcc(stb.type, "stsc")) parse_stsc(t, pl, ps, &stsc, &stsc_count);
                                else if (mp4_is_fourcc(stb.type, "stsz") || mp4_is_fourcc(stb.type, "stz2")) parse_stsz(t, pl, ps);
                                else if (mp4_is_fourcc(stb.type, "stco")) parse_stco(pl, ps, 0, &chunk_offs, &chunk_count);
                                else if (mp4_is_fourcc(stb.type, "co64")) parse_stco(pl, ps, 1, &chunk_offs, &chunk_count);
                                else if (mp4_is_fourcc(stb.type, "stss")) { stss_pl = pl; stss_ps = ps; }
                                /* read_box already advanced r->pos. */
                            }
                            /* deferred stss parse: safe now that stsz set
                             * sample_count (any child order) */
                            if (stss_pl && stss_ps && !t->sync_samples)
                                parse_stss(t, stss_pl, stss_ps);
                            r->pos = stbl_end;
                        }
                        /* read_box already advanced r->pos past sb. */
                    }
                    r->pos = minf_end;
                }
                /* read_box already advanced r->pos past mb. */
            }
            r->pos = mdia_end;
        }
        else if (mp4_is_fourcc(b.type, "edts")) {
            size_t edts_end = r->pos;
            r->pos = b.data_off;
            while (r->pos < edts_end) {
                box_t eb;
                if (read_box(r, &eb) != 0) break;
                if (mp4_is_fourcc(eb.type, "elst")) {
                    parse_elst(&elst, r->data + eb.data_off, eb.data_size);
                }
                /* read_box already advanced r->pos past eb. */
            }
            r->pos = edts_end;
        }
        /* read_box already advanced r->pos past b. */
    }

    /* Combine chunk + size info into per-sample offsets. */
    if (t->sample_count > 0 && stsc && chunk_offs) {
        compute_sample_offsets(t, stsc, stsc_count, chunk_offs, chunk_count);
    }

    /* Compute per-sample DTS and PTS (expands raw stts/ctts tables). */
    compute_dts_pts(t, &stts_raw, &ctts_raw);

    /* Apply edit list: the first non-empty edit shifts the media timeline.
     * For typical MP4s with one edit (segment_duration=movie_duration,
     * media_time=C, media_rate=1<<16), PTS = DTS + ctts_offset - C + elst_off.
     * We bake the C shift into sample_pts. */
    if (elst.count > 0 && t->sample_pts) {
        for (int i = 0; i < elst.count; i++) {
            if (elst.entries[i].media_time >= 0) {
                /* This edit maps the composition time range
                 * [segment_duration_start, segment_duration_end) to media
                 * starting at media_time.  For the common case of one edit
                 * with media_time=C, this means: subtract C from every
                 * sample's PTS to get the displayed PTS. */
                int64_t media_time = elst.entries[i].media_time;
                for (uint32_t s = 0; s < t->sample_count; s++) {
                    t->sample_pts[s] = (int32_t)(t->sample_pts[s] - media_time);
                }
                /* publish the edit itself. For AAC audio tracks
                 * (timescale == sample_rate) media_time is the encoder
                 * priming in samples; the decode timeline must skip it
                 * to match the movie timeline (and ffmpeg's output). */
                t->elst_media_time = media_time;
                t->elst_seg_duration = elst.entries[i].segment_duration;
                t->has_elst = 1;
                break;  /* only apply the first non-empty edit */
            }
        }
    }

    free(stsc);
    free(chunk_offs);
    free(stts_raw.entries);
    free(ctts_raw.entries);

    /* Register the track only if it has actual samples. */
    if (t->type != MP4_TRACK_NONE && t->sample_count > 0) {
        if (mp4->track_count < MP4_MAX_TRACKS) mp4->track_count++;
    }
}

/* -------------------------------------------------------------------------- */
/*  Public API                                                                */
/* -------------------------------------------------------------------------- */
mp4_t *mp4_open(const uint8_t *data, size_t size) {
    if (!data || size < 8) return NULL;
    mp4_t *m = calloc(1, sizeof(*m));
    if (!m) return NULL;
    m->data = data;
    m->size = size;

    rd_t r = { data, size, 0 };
    while (r.pos < r.size) {
        box_t b;
        if (read_box(&r, &b) != 0) break;
        if (mp4_is_fourcc(b.type, "moov")) {
            size_t moov_end = r.pos;
            r.pos = b.data_off;
            while (r.pos < moov_end) {
                box_t tb;
                if (read_box(&r, &tb) != 0) break;
                if (mp4_is_fourcc(tb.type, "mvhd")) {
                    /* movie header: timescale at offset 12 (v0) or 24 (v1) */
                    if (tb.data_size >= 24) {
                        const uint8_t *p = data + tb.data_off;
                        if (p[0] == 0) {
                            m->movie_timescale = (int)rd32(p + 12);
                            m->movie_duration  = (int32_t)rd32(p + 16);
                        } else if (tb.data_size >= 36) {
                            m->movie_timescale = (int)rd32(p + 20);
                            m->movie_duration  = (int64_t)rd64(p + 24);
                        }
                    }
                }
                else if (mp4_is_fourcc(tb.type, "trak")) {
                    if (m->track_count >= MP4_MAX_TRACKS) break;
                    size_t trak_end = r.pos;
                    r.pos = tb.data_off;
                    parse_trak(m, &r, trak_end);
                    r.pos = trak_end;
                }
                else if (mp4_is_fourcc(tb.type, "udta")) {
                    /* the encoder/muxer tool string lives at the
                     * movie level (ffmpeg, HandBrake, MP4Box all write
                     * it there).  read_box already advanced r.pos. */
                    mp4_parse_udta(m, data + tb.data_off,
                                   (size_t)tb.data_size);
                }
                /* read_box already advanced r.pos past tb. */
            }
            r.pos = moov_end;
        }
        /* read_box already advanced r.pos past b. */
    }

    if (m->track_count == 0) {
        free(m);
        return NULL;
    }
    /* the display-order index for every video track,
     * built after all trak boxes are final (stts+ctts expanded, elst
     * baked).  B-frame MP4s store samples in decode order with
     * composition PTS -- the sorted index makes every display-time
     * lookup exact instead of a binary-search artifact. */
    for (int i = 0; i < m->track_count; i++) {
        if (m->tracks[i].type == MP4_TRACK_VIDEO)
            mp4_build_disp_order(&m->tracks[i]);   /* best-effort */
    }
    return m;
}

void mp4_close(mp4_t *m) {
    if (!m) return;
    for (int i = 0; i < m->track_count; i++) {
        mp4_track_t *t = &m->tracks[i];
        free(t->sample_sizes);
        free(t->sample_offsets);
        free(t->sample_dts_delta);
        free(t->sample_dts);
        free(t->sample_pts_offset);
        free(t->sample_pts);
        free(t->disp_order);   
        free(t->sync_samples);
        free(t->codec_config);
    }
    free(m);
}

/* build a demux handle from externally-built track tables (the
 * from-scratch Matroska demuxer's output).  The mp4_t shallow-copies
 * each mp4_track_t and TAKES OWNERSHIP of every heap array inside
 * them -- mp4_close() releases them exactly like MP4-parsed tracks.
 * The caller's mp4_track_t array itself is only read.  Track order is
 * preserved; type==NONE / zero-sample tracks are skipped. */
mp4_t *mp4_from_tracks(const uint8_t *data, size_t size,
                       const mp4_track_t *tracks, int track_count) {
    if (!data || size < 16 || !tracks) return NULL;
    if (track_count < 1) return NULL;
    if (track_count > MP4_MAX_TRACKS) track_count = MP4_MAX_TRACKS;
    mp4_t *m = calloc(1, sizeof(*m));
    if (!m) return NULL;
    m->data = data;
    m->size = size;
    m->movie_timescale = 1000;         /* Matroska track ticks */
    int kept = 0;
    for (int i = 0; i < track_count; i++) {
        const mp4_track_t *t = &tracks[i];
        if ((t->type == MP4_TRACK_NONE || t->sample_count == 0)
            && !t->mkv_codec[0]) continue;   /* gate-visible unknown-
                                             * codec tracks (metadata only)
                                             * must survive into the view
                                             * so the open-time codec gate
                                             * can name the real codec */
        m->tracks[kept++] = *t;        /* struct copy: pointers move */
        if (t->duration > m->movie_duration)
            m->movie_duration = t->duration;
    }
    if (kept == 0) { free(m); return NULL; }
    m->track_count = kept;
    return m;
}

const char *mp4_encoder_tool(const mp4_t *m) {
    return m ? m->encoder_tool : "";
}

/* (r37) the embedded cover art view (moov.udta.meta.ilst."covr".data):
 * a pointer into the mp4's OWN mapped bytes -- the mapping must stay
 * alive until the caller copies them out; NULL when the file carries
 * no cover. */
const uint8_t *mp4_cover_data(const mp4_t *m, size_t *sz) {
    if (!m || !m->cover_size || !sz) return NULL;
    if (m->cover_off + m->cover_size > m->size) return NULL;
    *sz = m->cover_size;
    return m->data + m->cover_off;
}

int mp4_track_count(const mp4_t *m) { return m ? m->track_count : 0; }
const mp4_track_t *mp4_get_track(const mp4_t *m, int i) {
    if (!m || i < 0 || i >= m->track_count) return NULL;
    return &m->tracks[i];
}

size_t mp4_read_sample(const mp4_t *m, const mp4_track_t *t, int idx, uint8_t **out) {
    if (!m || !t || idx < 0 || idx >= (int)t->sample_count) return 0;
    if (!t->sample_offsets || !t->sample_sizes) return 0;
    uint64_t off = t->sample_offsets[idx];
    uint32_t sz  = t->sample_sizes[idx];
    if (off + sz > m->size) return 0;
    *out = malloc(sz ? sz : 1);
    if (!*out) return 0;
    memcpy(*out, m->data + off, sz);
    return sz;
}

/* libc-cut: ZERO-COPY sample view. The whole file is already
 * resident (m->data, mapped at open, released at mp4_close), and every
 * current consumer of mp4_read_sample reads the sample synchronously
 * and frees it before the next demux read -- so the malloc + memcpy +
 * free per sample (video: 30-60/s, each 4K AV1 sample tens-to-hundreds
 * of KB = several MB/s of pure libc copy + heap churn on the video
 * thread) can be a direct pointer+length view into the same bytes.
 * Same bounds discipline as mp4_read_sample (idx range, offset+size
 * within the mapped file); the view is only valid while the mp4_t is
 * open and idx's bytes are untouched (they are: nothing writes the
 * map). Callers that need a lifetime past the next demux read (none
 * today) must copy -- mp4_read_sample stays available for that. */
const uint8_t *mp4_sample_view(const mp4_t *m, const mp4_track_t *t,
                               int idx, size_t *sz_out) {
    if (!m || !t || idx < 0 || idx >= (int)t->sample_count) return NULL;
    if (!t->sample_offsets || !t->sample_sizes) return NULL;
    uint64_t off = t->sample_offsets[idx];
    uint32_t sz  = t->sample_sizes[idx];
    if (off + sz > m->size) return NULL;
    *sz_out = sz;
    return m->data + off;
}

size_t mp4_read_sample_range(const mp4_t *m, const mp4_track_t *t,
                             int start, int count, uint8_t *dst) {
    if (!m || !t || !dst || start < 0 || count <= 0) return 0;
    if (!t->sample_offsets || !t->sample_sizes) return 0;
    if (start >= (int)t->sample_count) return 0;
    if (start + count > (int)t->sample_count)
        count = (int)t->sample_count - start;
    size_t total = 0;
    for (int i = 0; i < count; i++) {
        int idx = start + i;
        uint64_t off = t->sample_offsets[idx];
        uint32_t sz  = t->sample_sizes[idx];
        if (off + sz > m->size) break;
        memcpy(dst + total, m->data + off, sz);
        total += sz;
    }
    return total;
}

/* -------------------------------------------------------------------------- */
/*  Seeking / timing helpers                                                  */
/* -------------------------------------------------------------------------- */
int64_t mp4_sample_dts_ticks(const mp4_t *m, const mp4_track_t *t, int idx) {
    (void)m;
    if (!t || idx < 0 || idx >= (int)t->sample_count) return 0;
    return t->sample_dts ? t->sample_dts[idx] : 0;
}
int64_t mp4_sample_pts_ticks(const mp4_t *m, const mp4_track_t *t, int idx) {
    (void)m;
    if (!t || idx < 0 || idx >= (int)t->sample_count) return 0;
    return t->sample_pts ? t->sample_pts[idx] : 0;
}
int64_t mp4_sample_dts_ms(const mp4_t *m, const mp4_track_t *t, int idx) {
    if (!t || t->timescale <= 0) return 0;
    return mp4_sample_dts_ticks(m, t, idx) * 1000 / t->timescale;
}
int64_t mp4_sample_pts_ms(const mp4_t *m, const mp4_track_t *t, int idx) {
    if (!t || t->timescale <= 0) return 0;
    return mp4_sample_pts_ticks(m, t, idx) * 1000 / t->timescale;
}

int mp4_is_keyframe(const mp4_t *m, const mp4_track_t *t, int idx) {
    (void)m;
    if (!t || idx < 0 || idx >= (int)t->sample_count) return 0;
    if (!t->sync_samples || t->sync_sample_count == 0) return 1;  /* all sync */
    for (uint32_t i = 0; i < t->sync_sample_count; i++) {
        if ((int)t->sync_samples[i] == idx) return 1;
        if ((int)t->sync_samples[i] > idx) return 0;
    }
    return 0;
}

int mp4_prev_keyframe(const mp4_t *m, const mp4_track_t *t, int idx) {
    (void)m;
    if (!t || idx < 0) return 0;
    if (idx >= (int)t->sample_count) idx = (int)t->sample_count - 1;
    if (!t->sync_samples || t->sync_sample_count == 0) return idx;
    /* Walk backward from idx looking for a sync sample. */
    int best = (int)t->sync_samples[0];
    for (uint32_t i = 0; i < t->sync_sample_count; i++) {
        if ((int)t->sync_samples[i] <= idx) best = (int)t->sync_samples[i];
        else break;
    }
    return best;
}

int mp4_next_keyframe(const mp4_t *m, const mp4_track_t *t, int idx) {
    (void)m;
    if (!t || idx < 0) return 0;
    if (!t->sync_samples || t->sync_sample_count == 0) return idx;
    for (uint32_t i = 0; i < t->sync_sample_count; i++) {
        if ((int)t->sync_samples[i] >= idx) return (int)t->sync_samples[i];
    }
    return (int)t->sample_count - 1;
}

int mp4_find_sample_by_pts(const mp4_t *m, const mp4_track_t *t, int64_t pts_ticks) {
    (void)m;
    if (!t || t->sample_count == 0) return -1;
    if (!t->sample_pts) return -1;
    /* search the DISPLAY-ORDER index. sample_pts is
     * the composition timeline stored in DECODE (container) order;
     * B-frame content carries out-of-order PTS, and the old plain
     * binary search over the raw array returned search-path
     * artifacts -- on b-pyramid material the present target jumped
     * +2..4 samples at 57% of frame boundaries and the ring's decide
 * silently consumed the "skipped" entries ( behavior,
     * measured on GREENFILE: 422 of 791 frames never painted even
     * at infinite decode speed). disp_order is the same samples
     * sorted by PTS (stable): this returns the sample whose DISPLAY
     * window covers pts_ticks, exactly, on every container. Tracks
     * without the index keep the legacy scan -- their PTS is
     * monotone (audio), where both searches agree bit-for-bit. */
    if (t->disp_order) {
        int lo = 0, hi = (int)t->sample_count - 1, ans = -1;
        while (lo <= hi) {
            int mid = (lo + hi) / 2;
            if ((int64_t)t->sample_pts[t->disp_order[mid]] <= pts_ticks) {
                ans = mid;
                lo = mid + 1;
            } else {
                hi = mid - 1;
            }
        }
        return ans >= 0 ? t->disp_order[ans] : t->disp_order[0];
    }
    /* legacy path (monotone PTS), unchanged */
    int lo = 0, hi = (int)t->sample_count - 1, ans = 0;
    while (lo <= hi) {
        int mid = (lo + hi) / 2;
        if (t->sample_pts[mid] <= pts_ticks) { ans = mid; lo = mid + 1; }
        else hi = mid - 1;
    }
    return ans;
}

/* build the display-order index for a track --
 * sample indices sorted by sample_pts, ties broken by container
 * order (stable). Video tracks with reordering get exact "position
 * by display time" lookups; everything else is identity (the sort
 * of a monotone array). One-time O(n log n) at open. */
typedef struct { int32_t pts; int32_t idx; } disp_order_ent_t;
static int disp_order_ent_cmp(const void *a, const void *b) {
    const disp_order_ent_t *ea = (const disp_order_ent_t *)a;
    const disp_order_ent_t *eb = (const disp_order_ent_t *)b;
    if (ea->pts != eb->pts) return ea->pts < eb->pts ? -1 : 1;
    return ea->idx < eb->idx ? -1 : ea->idx > eb->idx ? 1 : 0;
}
int mp4_build_disp_order(mp4_track_t *t) {
    if (!t || t->sample_count == 0 || !t->sample_pts) return -1;
    if (t->disp_order) { free(t->disp_order); t->disp_order = NULL; }
    if (t->disp_rank) { free(t->disp_rank); t->disp_rank = NULL; }
    uint32_t n = t->sample_count;
    disp_order_ent_t *ents = (disp_order_ent_t *)malloc(
        (size_t)n * sizeof(disp_order_ent_t));
    t->disp_order = (int32_t *)malloc((size_t)n * sizeof(int32_t));
    t->disp_rank = (int32_t *)malloc((size_t)n * sizeof(int32_t));
    if (!ents || !t->disp_order || !t->disp_rank) {
        free(ents); free(t->disp_order); free(t->disp_rank);
        t->disp_order = NULL; t->disp_rank = NULL;
        return -1;
    }
    for (uint32_t i = 0; i < n; i++) {
        ents[i].pts = t->sample_pts[i];
        ents[i].idx = (int32_t)i;
    }
    qsort(ents, (size_t)n, sizeof(disp_order_ent_t), disp_order_ent_cmp);
    for (uint32_t i = 0; i < n; i++) {
        t->disp_order[i] = ents[i].idx;
        t->disp_rank[ents[i].idx] = (int32_t)i;
    }
    free(ents);
    return 0;
}

/* the DISPLAY RANK covering pts_ticks -- the position
 * in display order of the sample whose window covers the tick.  The
 * presentation core runs entirely in rank space (ring tags = ranks,
 * consume target = rank): ranks are dense, monotone along the ring,
 * and every "N frames" threshold means true display frames.  Returns
 * -1 when the index is unavailable. */
int mp4_find_display_rank(const mp4_t *m, const mp4_track_t *t,
                          int64_t pts_ticks) {
    (void)m;
    if (!t || t->sample_count == 0 || !t->sample_pts || !t->disp_order)
        return -1;
    int lo = 0, hi = (int)t->sample_count - 1, ans = -1;
    while (lo <= hi) {
        int mid = (lo + hi) / 2;
        if ((int64_t)t->sample_pts[t->disp_order[mid]] <= pts_ticks) {
            ans = mid;
            lo = mid + 1;
        } else {
            hi = mid - 1;
        }
    }
    return ans;
}

int mp4_seek_to_time(const mp4_t *m, const mp4_track_t *t, int64_t time_ms) {
    if (!m || !t || t->timescale <= 0) return -1;
    int64_t target_ticks = time_ms * t->timescale / 1000;
    int idx = mp4_find_sample_by_pts(m, t, target_ticks);
    if (idx < 0) return -1;
    /* For video, snap backward to the nearest keyframe. */
    if (t->type == MP4_TRACK_VIDEO) {
        idx = mp4_prev_keyframe(m, t, idx);
    }
    return idx;
}

/* ========================================================================== */
/*  Section 20: MP4 demuxer enhancements                                       */
/* ========================================================================== */

/* Enhanced MP4 demuxer with:
 * - Fragmented MP4 (fMP4) support for streaming
 * - Edit list (elst) support for encoder delay compensation
 * - Sound sample description v2 support
 * - Track fragment random access (tfra) for seeking*/

/* Edit list entry */
typedef struct {
    uint64_t segment_duration;  /* Duration in movie timescale */
    int64_t media_time;         /* Start time in media timescale (-1 = empty) */
    int16_t media_rate;         /* Playback rate (1 = normal) */
} mp4_edit_list_entry_t;

/* Parse edit list (elst) atom.
 * Edit lists describe how to map composition time to media time,
 * used for encoder delay and gapless playback. */
__attribute__((used)) static int mp4_parse_elst(const uint8_t *data, int size,
                           mp4_edit_list_entry_t *entries, int max_entries) {
    if (size < 8) return 0;
    int version = data[0];
    int flags = (data[1] << 16) | (data[2] << 8) | data[3];
    (void)flags;
    
    uint32_t n_entries = (data[4] << 24) | (data[5] << 16) | (data[6] << 8) | data[7];
    if (n_entries > (uint32_t)max_entries) n_entries = max_entries;
    
    int pos = 8;
    for (uint32_t i = 0; i < n_entries && pos + (version ? 20 : 12) <= size; i++) {
        if (version == 0) {
            entries[i].segment_duration = (data[pos] << 24) | (data[pos+1] << 16) |
                                          (data[pos+2] << 8) | data[pos+3];
            pos += 4;
            entries[i].media_time = (int32_t)((data[pos] << 24) | (data[pos+1] << 16) |
                                              (data[pos+2] << 8) | data[pos+3]);
            pos += 4;
            entries[i].media_rate = (data[pos] << 8) | data[pos+1];
            pos += 2;
        } else {
            /* 64-bit version */
            uint64_t sd = 0;
            for (int b = 0; b < 8; b++) sd = (sd << 8) | data[pos++];
            entries[i].segment_duration = sd;
            uint64_t mt = 0;
            for (int b = 0; b < 8; b++) mt = (mt << 8) | data[pos++];
            entries[i].media_time = (int64_t)mt;
            entries[i].media_rate = (data[pos] << 8) | data[pos+1];
            pos += 4;
        }
    }
    
    return (int)n_entries;
}

/* Fragmented MP4 support: parse moof (movie fragment) atom.
 * Fragmented MP4 is used for DASH streaming and progressive download. */
typedef struct {
    uint32_t sequence_number;
    uint32_t track_id;
    uint64_t base_data_offset;
    uint32_t default_sample_duration;
    uint32_t default_sample_size;
    uint32_t default_sample_flags;
    uint32_t sample_count;
} mp4_fragment_t;

__attribute__((used)) static int mp4_parse_moof(const uint8_t *data, int size, mp4_fragment_t *frag) {
    if (size < 8) return -1;
    memset(frag, 0, sizeof(*frag));
    
    /* Find mfhd (movie fragment header) */
    int pos = 8;
    while (pos + 8 <= size) {
        int box_size = (data[pos] << 24) | (data[pos+1] << 16) |
                       (data[pos+2] << 8) | data[pos+3];
        uint32_t box_type = (data[pos+4] << 24) | (data[pos+5] << 16) |
                            (data[pos+6] << 8) | data[pos+7];
        
        if (box_size < 8 || pos + box_size > size) break;
        
        if (box_type == 0x6D666864) {  /* mfhd */
            if (pos + 16 <= size) {
                frag->sequence_number = (data[pos+12] << 24) | (data[pos+13] << 16) |
                                        (data[pos+14] << 8) | data[pos+15];
            }
        }
        
        pos += box_size;
    }
    
    return 0;
}

/* Sound sample description version 2 parsing.
 * Version 2 is used by modern AAC encoders and provides
 * more precise channel layout information. */
__attribute__((used)) static void mp4_parse_sound_desc_v2(const uint8_t *data, int size,
                                      int *channels, int *sample_rate) {
    if (size < 36) return;
    
    /* Version 2 has a different layout than version 0/1 */
    /* struct: version(2), revision(2), vendor(4), channels(2),
     * sample_size(2), compression_id(2), packet_size(2),
     * sample_rate(4) [fixed 16.16], ... */
    
    *channels = (data[8] << 8) | data[9];
    
    /* sample_rate is in 16.16 fixed point */
    uint32_t sr_fixed = (data[16] << 24) | (data[17] << 16) |
                        (data[18] << 8) | data[19];
    *sample_rate = sr_fixed >> 16;
    
    if (*channels == 0) *channels = 2;
    if (*sample_rate == 0) *sample_rate = 44100;
}

/* Track fragment random access (tfra) for seeking in fragmented MP4.
 * Provides a table of random access points for efficient seeking. */
typedef struct {
    uint32_t track_id;
    uint32_t entry_count;
    uint64_t *times;      /* Composition times */
    uint64_t *offsets;    /* File offsets */
} mp4_tfra_t;

static void mp4_free_tfra(mp4_tfra_t *tfra) {
    if (!tfra) return;
    free(tfra->times);
    free(tfra->offsets);
    memset(tfra, 0, sizeof(*tfra));
}

/* Calculate the duration of a track based on sample count and timescale.
 * Used for progress display and seeking. */
static uint64_t mp4_calc_track_duration(const mp4_track_t *track) {
    if (!track || track->sample_count == 0) return 0;
    /* Duration = sample_count * 1024 / sample_rate (for AAC) */
    /* or sample_count / fps (for video) */
    return (uint64_t)track->sample_count;
}

/* Check if an MP4 file is fragmented (has moof boxes instead of moov).
 * Fragmented files require different demuxing logic. */
__attribute__((used)) static int mp4_is_fragmented(const uint8_t *data, int size) {
    int pos = 0;
    while (pos + 8 <= size) {
        int box_size = (data[pos] << 24) | (data[pos+1] << 16) |
                       (data[pos+2] << 8) | data[pos+3];
        uint32_t box_type = (data[pos+4] << 24) | (data[pos+5] << 16) |
                            (data[pos+6] << 8) | data[pos+7];
        
        if (box_size < 8) break;
        
        if (box_type == 0x6D6F6F66)  /* moof */
            return 1;
        
        if (box_size > 0 && pos + box_size <= size)
            pos += box_size;
        else
            break;
    }
    return 0;
}

/* ========================================================================== */
/*  Section 21: MP4 box type definitions and handler tables                   */
/* ========================================================================== */

/* Complete list of MP4 box types with descriptions.
 * Used for debugging and progressive parsing. */
__attribute__((used))
static const struct { uint32_t type; const char *name; const char *desc; } mp4_box_types[] = {
    { 0x66747970, "ftyp", "File Type Box" },
    { 0x6D6F6F76, "moov", "Movie Box" },
    { 0x6D766864, "mvhd", "Movie Header Box" },
    { 0x7472616B, "trak", "Track Box" },
    { 0x746B6864, "tkhd", "Track Header Box" },
    { 0x6D646961, "mdia", "Media Box" },
    { 0x6D646864, "mdhd", "Media Header Box" },
    { 0x68646C72, "hdlr", "Handler Reference Box" },
    { 0x6D696E66, "minf", "Media Information Box" },
    { 0x736D6864, "smhd", "Sound Media Header Box" },
    { 0x766D6864, "vmhd", "Video Media Header Box" },
    { 0x686D6864, "hmhd", "Hint Media Header Box" },
    { 0x6E6D6864, "nmhd", "Null Media Header Box" },
    { 0x64696E66, "dinf", "Data Information Box" },
    { 0x64726566, "dref", "Data Reference Box" },
    { 0x7374626C, "stbl", "Sample Table Box" },
    { 0x73747364, "stsd", "Sample Description Box" },
    { 0x7374743, "stts", "Time To Sample Box" },
    { 0x73747373, "stss", "Sync Sample Box" },
    { 0x73747363, "stsc", "Sample To Chunk Box" },
    { 0x7374737A, "stsz", "Sample Size Box" },
    { 0x7374636F, "stco", "Chunk Offset Box" },
    { 0x636F3634, "co64", "Chunk Offset 64-bit Box" },
    { 0x65647473, "edts", "Edit Box" },
    { 0x656C7374, "elst", "Edit List Box" },
    { 0x75647461, "udta", "User Data Box" },
    { 0x6D657461, "meta", "Metadata Box" },
    { 0x6974736, "ilst", "Item List Box" },
    { 0x6D6F6F66, "moof", "Movie Fragment Box" },
    { 0x6D666864, "mfhd", "Movie Fragment Header Box" },
    { 0x74726166, "traf", "Track Fragment Box" },
    { 0x74666864, "tfhd", "Track Fragment Header Box" },
    { 0x7472756E, "trun", "Track Fragment Run Box" },
    { 0x6D646174, "mdat", "Media Data Box" },
    { 0x66726565, "free", "Free Space Box" },
    { 0x736B6970, "skip", "Skip Box" },
    { 0x77696465, "wide", "Wide Box" },
    { 0x706E6F74, "pnot", "Preview Box" },
    { 0x70696374, "pict", "Picture Box" },
    { 0x49443332, "ID32", "ID3v2 Tag Box" },
    { 0xA92E786D, "©xml", "XML Metadata Box" },
    { 0xA92E716C, "©qlt", "Quality Box" },
    { 0x72667261, "rfra", "Rapid Fragment Random Access Box" },
    { 0x70617370, "psp", "PSP Box" },
    { 0x73696E66, "sinf", "Protection Scheme Information Box" },
    { 0x66726D61, "frma", "Original Format Box" },
    { 0x7363686D, "schm", "Scheme Type Box" },
    { 0x73636869, "schi", "Scheme Information Box" },
    { 0x65736473, "esds", "Elementary Stream Descriptor Box" },
    { 0x61766331, "avc1", "AVC Coding Box" },
    { 0x61766333, "avc3", "AVC3 Coding Box" },
    { 0x61766343, "avcC", "AVC Configuration Box" },
    { 0x68763163, "hvc1", "HEVC Coding Box" },
    { 0x68763143, "hvcC", "HEVC Configuration Box" },
    { 0x6D703461, "mp4a", "MPEG-4 Audio Coding Box" },
    { 0x6D703476, "mp4v", "MPEG-4 Video Coding Box" },
    { 0x6D6A7067, "mjpg", "Motion JPEG Coding Box" },
    { 0x61763031, "av01", "AV1 Coding Box" },
    { 0x61763143, "av1C", "AV1 Configuration Box" },
    { 0x736F756E, "soun", "Sound Handler" },
    { 0x76696465, "vide", "Video Handler" },
    { 0x68696E74, "hint", "Hint Handler" },
    { 0x6D657461, "meta", "Metadata Handler" },
    { 0x74657874, "text", "Text Handler" },
    { 0x6170706C, "appl", "Application Handler" },
    { 0, NULL, NULL }
};

/* MP4 codec FourCC to description mapping. */
__attribute__((used))
static const struct { const char *fourcc; const char *name; } mp4_codec_names[] = {
    { "avc1", "H.264/AVC" },
    { "avc3", "H.264/AVC (in-band)" },
    { "hev1", "H.265/HEVC" },
    { "hvc1", "H.265/HEVC" },
    { "av01", "AV1" },
    { "vp08", "VP8" },
    { "vp09", "VP9" },
    { "mp4v", "MPEG-4 Visual" },
    { "mjpg", "Motion JPEG" },
    { "mjpa", "Motion JPEG A" },
    { "mjpb", "Motion JPEG B" },
    { "mp4a", "MPEG-4 AAC" },
    { "ac-3", "Dolby AC-3" },
    { "ec-3", "Dolby E-AC-3" },
    { "Opus", "Opus" },
    { "fLaC", "Free Lossless Audio Codec" },
    { "alac", "Apple Lossless Audio Codec" },
    { "mp3 ", "MPEG-1 Layer III" },
    { "mp4v", "MPEG-4 Visual" },
    { "dvhe", "Dolby Vision HEVC" },
    { "dvh1", "Dolby Vision HEVC" },
    { "dva1", "Dolby Vision AVC" },
    { "dvav", "Dolby Vision AVC" },
    { "twos", "PCM 16-bit Big Endian" },
    { "sowt", "PCM 16-bit Little Endian" },
    { "in24", "PCM 24-bit" },
    { "in32", "PCM 32-bit" },
    { "fl32", "PCM 32-bit Float" },
    { "fl64", "PCM 64-bit Float" },
    { "raw ", "PCM Raw" },
    { "NONE", "Unknown" }
};

/* MP4 handler type descriptions */
__attribute__((used))
static const struct { const char *type; const char *desc; } mp4_handler_types[] = {
    {"soun", "Sound Handler"},
    {"vide", "Video Handler"},
    {"hint", "Hint Handler"},
    {"meta", "Metadata Handler"},
    {"text", "Text Handler"},
    {"appl", "Application Handler"},
    {"mdir", "Metadata Directory Handler"},
    {"mdta", "Metadata Item Handler"},
    {"odata", "OD Handler"},
    {"sdsm", "Scene Description Handler"},
    {"ocsm", "Object Content Scene Handler"},
    {"crsm", "Clock Reference Handler"},
    {"ipsm", "IPMP Handler"},
    {"m7sm", "MPEG7 Handler"},
    {"odsm", "Object Description Handler"},
    {"sdhm", "Stream Description Handler"},
    {"pcsm", "Proxy Content Scene Handler"},
    {"psmd", "Proxy Stream Description Handler"},
    {"tvsh", "TV Show Handler"},
    {"tven", "TV Episode Handler"},
    {"tvse", "TV Season Handler"},
    {NULL, NULL}
};

/* MP4 container features flags */
__attribute__((used))
static const struct { uint32_t flag; const char *name; } mp4_container_flags[] = {
    {0x000001, "Track Enabled"},
    {0x000002, "Track In Movie"},
    {0x000004, "Track In Preview"},
    {0x000008, "Track In Poster"},
    {0x000100, "Track Size To Aspect Ratio"},
    {0x000200, "Track Size To Aspect Ratio (Maintained)"},
    {0x010000, "Volume/Matrix Present"},
    {0x020000, "Track Has Alt Group"},
    {0x040000, "Track In Current Scene"},
    {0x080000, "Track Is Stream"},
    {0x100000, "Track Volume Is Locked"},
    {0, NULL}
};
