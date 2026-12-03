/* =============================================================================
 * mkvdemux.c -- Matroska / WebM demuxer, written from scratch.
 *
 * No third-party Matroska/EBML libraries.: the file is
 * scanned ONCE over the mapped view -- the design walked it twice
 *  (pass 1 counted frames so the tables allocated exactly, pass 2 filled
 *  them); the tables now grow by doubling during the single fill pass and
 *  realloc-shrink to exact size afterwards, so the steady-state memory is
 *  identical to the count-then-fill era at HALF the walk cost (the
 *  pre-window codec gate used to pay the full double walk on every
 * Explorer open -- see mkv_probe_header,, which replaced it with a
 *  header-only probe).  Keyframes come from the block header flag (bit
 *  0x80) -- the same source the Cues index uses -- so no Cue parsing is
 * needed for exact seeking.: before the scan the whole
 *  segment range is PrefetchVirtualMemory'd in 8MB batches (where the OS
 *  supports it), so the walk's page faults turn from 4KB random reads
 *  into large sequential ones on a cold cache.
 *
 *  Matroska facts encoded here (all clean-room from the public EBML /
 *  Matroska specifications):
 *    - vint: first byte's marker bit gives the length; IDs keep the
 *      marker bit, data sizes strip it; an all-ones data size means
 *      "unknown" (element extends to the end of its parent).
 *    - TimestampScale (default 1,000,000 ns): block timestamps are in
 *      TimestampScale units, so absolute_ns = raw * TimestampScale.
 *    - Block payload: track number (unsigned vint), int16 BE timestamp
 *      DELTA relative to the cluster timestamp, flags byte (bit 0x80 =
 *      keyframe, bits 1-2 = lacing), then laced frame sizes + frames.
 *    - Lacing: 0 none, 1 xiph (255-run sizes, last = remainder),
 *      2 fixed (equal sizes), 3 EBML (first size unsigned vint, then
 *      SIGNED vint deltas; last = remainder).
 *    - CodecPrivate for V_AV1 / V_MPEG4/ISO/AVC / A_AAC is the SAME
 *      record the MP4 path extracts from av1C / avcC / esds boxes.
 *      A_OPUS carries the OpusHead packet INCLUDING the 8-byte magic
 *; its pre-skip (bytes 10-11) is authoritative, CodecDelay
 *      is the nanosecond twin used only when the head reads 0; the
 *      SamplingFrequency element is the INPUT rate and is ignored
 *      (Opus always decodes to 48 kHz, RFC 6716).
 * ==========================================================================*/
#include "mkvdemux.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#ifdef _WIN32
#include <windows.h>   /* PrefetchVirtualMemory (resolved dynamically) */
#endif

#define MKV_MAX_TRACKS 16

/* ---- EBML / Matroska element IDs --------------------------------------- */
#define ID_EBML          0x1A45DFA3ULL
#define ID_DOCTYPE       0x4282ULL
#define ID_SEGMENT       0x18538067ULL
/* font attachments (fansub files embed their fonts) */
#define ID_ATTACHMENTS   0x1941A469ULL
#define ID_ATTACHEDFILE  0x61A7ULL
#define ID_FILENAME      0x466EULL
#define ID_FILEMIME      0x4660ULL
#define ID_FILEDATA      0x465CULL
#define MKV_MAX_ATTACH   64
#define ID_INFO          0x1549A966ULL
#define ID_TSCALE        0x2AD7B1ULL
#define ID_DURATION      0x4489ULL
#define ID_TITLE         0x7BA9ULL
#define ID_MUXINGAPP     0x4D80ULL
#define ID_WRITINGAPP    0x5741ULL
#define ID_TRACKS        0x1654AE6BULL
#define ID_TRACKENTRY    0xAEULL
#define ID_TRACKNUMBER   0xD7ULL
#define ID_TRACKTYPE     0x83ULL
#define ID_CODECID       0x86ULL
#define ID_CODECPRIVATE  0x63A2ULL
#define ID_LANGUAGE      0x22B59CULL
#define ID_NAME          0x536EULL
#define ID_DEFAULTDUR    0x23E383ULL
#define ID_VIDEO         0xE0ULL
#define ID_PIXELWIDTH    0xB0ULL
#define ID_PIXELHEIGHT   0xBAULL
#define ID_DISPLAYWIDTH  0x54B0ULL
#define ID_DISPLAYHEIGHT 0x54BAULL
#define ID_AUDIO         0xE1ULL
#define ID_SAMPLINGFREQ  0xB5ULL
#define ID_CHANNELS      0x9FULL
#define ID_BITDEPTH      0x6264ULL
#define ID_CLUSTER       0x1F43B675ULL
#define ID_CLUSTERTIME   0xE7ULL
#define ID_SIMPLEBLOCK   0xA3ULL
#define ID_BLOCKGROUP    0xA0ULL
#define ID_BLOCK         0xA1ULL
#define ID_BLOCKDURATION 0x9BULL
#define ID_CODECDELAY    0x56AAULL
#define ID_DISCARDPAD    0x75A1ULL   /* Opus tail trim (BlockGroup) */

struct mkv_t {
    mp4_t *demux;                 /* borrowed by the player's mp4 path */
    char   title[128];
    char   writing_app[64];
    char   muxing_app[64];
    /* attached files (fonts). Data is a view into the
     * caller-owned buffer -- no copy, freed with nothing. */
    struct {
        char          name[128];
        char          mime[64];
        const uint8_t *data;
        size_t        bytes;
    } att[MKV_MAX_ATTACH];
    int    n_att;
};

/* ---- small helpers ------------------------------------------------------ */
static uint16_t mkv_rd16(const uint8_t *p) {
    return (uint16_t)((p[0] << 8) | p[1]);
}
static int64_t mkv_rd_s16(const uint8_t *p) {
    return (int16_t)(((unsigned)p[0] << 8) | p[1]);
}
static double mkv_rd_f64(const uint8_t *p) {
    uint64_t v = 0;
    for (int i = 0; i < 8; i++) v = (v << 8) | p[i];
    double d; memcpy(&d, &v, 8);
    return d;
}
static float mkv_rd_f32(const uint8_t *p) {
    uint32_t v = 0;
    for (int i = 0; i < 4; i++) v = (v << 8) | p[i];
    float f; memcpy(&f, &v, 4);
    return f;
}

/* Read an EBML vint at data[0..avail). raw=1 keeps the marker bit
 * (element IDs); raw=0 strips it (data sizes). *unknown is set when a
 * data size is the all-ones "unknown" value. Returns the value and
 * writes the byte count to *len_out (0 = malformed / not enough bytes). */
static uint64_t mkv_vint(const uint8_t *p, size_t avail, int *len_out,
                         int raw, int *unknown)
{
    *len_out = 0;
    if (unknown) *unknown = 0;
    if (avail < 1 || p[0] == 0) return 0;
    unsigned b = p[0];
    int n = 1;
    if (!(b & 0x80)) {
        if      (b & 0x40) n = 2;
        else if (b & 0x20) n = 3;
        else if (b & 0x10) n = 4;
        else if (b & 0x08) n = 5;
        else if (b & 0x04) n = 6;
        else if (b & 0x02) n = 7;
        else if (b & 0x01) n = 8;
        else return 0;
    }
    if ((size_t)n > avail) return 0;
    uint64_t v = raw ? b : (b & (unsigned)(0xFF >> n));
    for (int i = 1; i < n; i++) v = (v << 8) | p[i];
    if (!raw && unknown) {
        unsigned first = b & (unsigned)(0xFF >> n);
        int all = (first == (unsigned)(0xFF >> n));
        for (int i = 1; all && i < n; i++) all = (p[i] == 0xFF);
        if (all) *unknown = 1;
    }
    *len_out = n;
    return v;
}

/* the EBML LACING delta -- NOT a standard signed vint.
 * The Matroska Block-lacing spec stores it as an UNSIGNED vint whose
 * value is delta + (2^(7n-1) - 1) (n = the vint's octet count): the
 * 1-octet form covers -63..+64 with bias 63.  The previous reader
 * sign-extended the data bits two's-complement style (the RFC 8794
 * signed-integer rule): a stored -1 delta (0x3E = 62) decoded as +62,
 * a stored +1 delta (0x40) decoded as -64 -- every EBML-laced block
 * (all mkvmerge output: audio lacing is its default; ffmpeg never
 * laces, which is why the unlaced A/B rigs stayed bit-exact) cut its
 * frames at wrong boundaries and the Opus decoder was fed garbage
 * packets ("sounds completely random" while the same bitstream in
 * .opus/.ogg decoded perfectly). */
static int64_t mkv_lace_delta(const uint8_t *p, size_t avail, int *len_out)
{
    *len_out = 0;
    int n = 0;
    uint64_t v = mkv_vint(p, avail, &n, 0, NULL);
    if (n <= 0) return 0;
    *len_out = n;
    uint64_t bias = (1ULL << (7 * n - 1)) - 1;
    return (int64_t)(v - bias);
}

/* One parsed element. pos = payload start; the CALLER advances. */
typedef struct {
    uint64_t id;
    size_t   pos;           /* payload start */
    size_t   end;           /* payload end (clamped to parent end) */
    int      unknown_size;
} mkv_elem_t;

/* Read the next element header at *pos inside [0..limit). Returns 0 and
 * advances *pos to the payload start on success; -1 at end / malformed. */
static int mkv_elem(const uint8_t *data, size_t limit, size_t *pos,
                     mkv_elem_t *e)
{
    if (*pos >= limit) return -1;
    int lid = 0;
    uint64_t id = mkv_vint(data + *pos, limit - *pos, &lid, 1, NULL);
    if (lid <= 0) return -1;
    size_t p = *pos + (size_t)lid;
    if (p >= limit) return -1;
    int lsz = 0, unk = 0;
    uint64_t sz = mkv_vint(data + p, limit - p, &lsz, 0, &unk);
    if (lsz <= 0) return -1;
    p += (size_t)lsz;
    e->id = id;
    e->pos = p;
    e->unknown_size = unk;
    e->end = unk ? limit : (p + (size_t)sz);
    if (e->end > limit || e->end < p) e->end = limit;
    *pos = p;
    return 0;
}

static void mkv_copy_str(char *dst, size_t cap, const uint8_t *p, size_t n)
{
    if (n >= cap) n = cap - 1;
    size_t k = 0;
    for (size_t i = 0; i < n; i++)
        if (p[i] >= 0x20 || p[i] == '\n' || p[i] == '\t') dst[k++] = (char)p[i];
    dst[k] = 0;
    /* trim */
    size_t L = strlen(dst);
    while (L && (dst[L-1] == ' ' || dst[L-1] == '\t' || dst[L-1] == '\n'))
        dst[--L] = 0;
}

/* ---- per-track build state --------------------------------------------- */
typedef struct {
    uint64_t     number;         /* TrackNumber (what blocks reference) */
    int          keep;           /* build tables for this track */
    uint64_t     def_dur_ns;     /* DefaultDuration */
    uint64_t     codec_delay_ns;/* CodecDelay (AAC priming twin) */
    int          opus_ps_patch; /* CodecDelay-derived pre-skip to
                                 * patch into the OpusHead copy (the head
                                 * itself read 0) */
    int64_t      tail_discard_ns;  /* DiscardPadding of the last
                                    * block that carried the element */
    uint32_t     tail_discard_at;  /* filled count when it applied --
                                     * the tail trim only fires when the
                                     * element sat on the FINAL block */
    uint32_t     nframes;        /* unused (single fused pass
                                  * replaced the count pass) */
    uint32_t     filled;         /* fill cursor == sample_count */
    uint32_t     cap;            /* allocated table rows */
    uint32_t    *kf; int kf_n, kf_cap;   /* keyframe sample indices */
    mp4_track_t  t;
} mkv_track_t;

static mkv_track_t *mkv_find_track(mkv_track_t *trks, int n, uint64_t num)
{
    for (int i = 0; i < n; i++)
        if (trks[i].number == num) return &trks[i];
    return NULL;
}

/* ---- block payload: track, ts delta, flags + lacing --------------------- */
#define MKV_MAX_LACE 256

typedef struct {
    uint64_t track;
    int64_t  ts_delta;      /* raw (scale units), relative to cluster ts */
    int      key;
    int      nframes;
    uint32_t size[MKV_MAX_LACE];   /* per-frame sizes */
    int64_t  discard_ns;   /* BlockGroup DiscardPadding (tail trim) */
    size_t   head;          /* fix: bytes from block start to the
                            * FIRST FRAME byte (track vint + ts16 + flags
                            * + lacing header when laced) */
} mkv_block_t;

/* Parse one SimpleBlock/Block payload. Returns -1 when malformed. */
static int mkv_parse_block(const uint8_t *p, size_t sz, mkv_block_t *b)
{
    memset(b, 0, sizeof *b);
    if (sz < 4) return -1;
    int ln = 0;
    uint64_t tn = mkv_vint(p, sz, &ln, 0, NULL);
    if (ln <= 0) return -1;
    size_t q = (size_t)ln;
    if (q + 3 > sz) return -1;
    b->track = tn;
    b->ts_delta = mkv_rd_s16(p + q);
    q += 2;
    unsigned flags = p[q++];
    b->key = (flags & 0x80) != 0;
    unsigned lacing = (flags >> 1) & 3;
    b->nframes = 1;
    if (lacing == 0) {
        b->size[0] = (uint32_t)(sz - q);
        if (b->size[0] == 0) return -1;
        b->head = q;
        return 0;
    }
    if (q >= sz) return -1;
    unsigned count = p[q++] + 1;
    if (count < 2 || count > MKV_MAX_LACE) return -1;
    b->nframes = (int)count;
    size_t rem = sz - q;
    if (lacing == 2) {                      /* fixed */
        uint32_t fs = (uint32_t)(rem / count);
        if (fs == 0) return -1;
        for (unsigned i = 0; i < count; i++) b->size[i] = fs;
        b->size[count - 1] = (uint32_t)(rem - fs * (count - 1));
        b->head = q;
        return 0;
    }
    uint64_t total = 0;
    if (lacing == 1) {                      /* xiph: 255-run coded sizes */
        for (unsigned i = 0; i < count - 1; i++) {
            uint64_t v = 0;
            for (;;) {
                if (q >= sz) return -1;
                unsigned byte = p[q++];
                v += byte;
                if (byte != 0xFF) break;
            }
            b->size[i] = (uint32_t)v;
            total += v;
        }
    } else {                                 /* EBML: unsigned first, then
 biased deltas */
        uint64_t prev = 0;
        for (unsigned i = 0; i < count - 1; i++) {
            if (i == 0) {
                int l = 0;
                uint64_t v = mkv_vint(p + q, sz - q, &l, 0, NULL);
                if (l <= 0) return -1;
                q += (size_t)l;
                prev = v;
            } else {
                int l = 0;
                int64_t d = mkv_lace_delta(p + q, sz - q, &l);
                if (l <= 0) return -1;
                q += (size_t)l;
                prev = (uint64_t)((int64_t)prev + d);
            }
            if (prev > 0xFFFFFFFFULL) return -1;
            b->size[i] = (uint32_t)prev;
            total += prev;
        }
    }
    /* rem must describe the bytes AFTER the lace
     * coding.  The old rem was snapshotted before the coding loops
     * ran (right after the count byte), so every xiph/EBML laced
     * block's LAST frame size came out inflated by exactly the
     * lace-coding byte count -- the packet swallowed the next block's
     * header bytes and the decoder was fed a corrupt packet every
     * lace group (the periodic-garbage audio).  Fixed lacing has no
     * coding bytes and keeps using the precomputed rem above. */
    rem = sz - q;
    if (total > rem) return -1;
    b->size[count - 1] = (uint32_t)(rem - total);
    if (b->size[count - 1] == 0 && count > 1) {
        /* a zero-size trailing frame is malformed; give it the slack as
         * its own (defensive, keeps the sample accounting exact) */
    }
    b->head = q;              /* first frame byte (after the lace coding) */
    return 0;
}

/* Emit one parsed block into its track tables (fill pass). */
/* grow a track's five sample tables to cover `need` more
 * rows.  Doubling (never below the request) keeps the amortized copy
 * cost linear in frames; on OOM the track is dropped (keep=0, tables
 * freed) exactly like the old prealloc-failure path.  Returns 0 when the
 * rows are NOT available. */
static int mkv_row_reserve(mkv_track_t *trk, uint32_t need)
{
    mp4_track_t *t = &trk->t;
    uint32_t want = trk->filled + need;
    if (want <= trk->cap) return 1;
    uint32_t nc = trk->cap ? trk->cap : 1024;
    while (nc < want) {
        if (nc > 0x7FFFFFFFu) { nc = want; break; }   /* clamp: exact fit */
        nc <<= 1;
    }
    uint32_t *sz = (uint32_t *)realloc(t->sample_sizes,
                                       (size_t)nc * sizeof(uint32_t));
    if (!sz) goto oom;
    t->sample_sizes = sz;
    uint64_t *of = (uint64_t *)realloc(t->sample_offsets,
                                       (size_t)nc * sizeof(uint64_t));
    if (!of) goto oom;
    t->sample_offsets = of;
    int64_t *dt = (int64_t *)realloc(t->sample_dts,
                                      (size_t)nc * sizeof(int64_t));
    if (!dt) goto oom;
    t->sample_dts = dt;
    int32_t *pt = (int32_t *)realloc(t->sample_pts,
                                      (size_t)nc * sizeof(int32_t));
    if (!pt) goto oom;
    t->sample_pts = pt;
    int32_t *dd = (int32_t *)realloc(t->sample_dts_delta,
                                      (size_t)nc * sizeof(int32_t));
    if (!dd) goto oom;
    t->sample_dts_delta = dd;
    trk->cap = nc;
    return 1;
oom:
    free(t->sample_sizes);   t->sample_sizes = NULL;
    free(t->sample_offsets); t->sample_offsets = NULL;
    free(t->sample_dts);     t->sample_dts = NULL;
    free(t->sample_pts);     t->sample_pts = NULL;
    free(t->sample_dts_delta); t->sample_dts_delta = NULL;
    trk->keep = 0;
    return 0;
}

static void mkv_emit_block(const mkv_block_t *b, size_t payload_pos,
                           int64_t cluster_ts, uint64_t ts_scale,
                           uint64_t bdur /* scale units, 0 = unknown */,
                           mkv_track_t *trk)
{
    mp4_track_t *t = &trk->t;
    if (trk->filled + (uint32_t)b->nframes > trk->cap)
        if (!mkv_row_reserve(trk, (uint32_t)b->nframes)) return; /* OOM */
    /* block absolute time in TimestampScale units */
    int64_t raw = cluster_ts + b->ts_delta;
    /* ticks (timescale 1000) = ns / 1e6 */
    int64_t base = raw * (int64_t)ts_scale / 1000000;
    int64_t dur1 = 0;
    if (bdur) dur1 = (int64_t)bdur * (int64_t)ts_scale / 1000000 / b->nframes;
    else if (trk->def_dur_ns) dur1 = (int64_t)(trk->def_dur_ns / 1000000);
    size_t off = payload_pos + b->head;   /* the FIRST FRAME byte --
                                           * past the track vint, the
                                           * int16 delta, the flags byte
                                           * and any lacing coding */
    for (int i = 0; i < b->nframes; i++) {
        uint32_t idx = trk->filled++;
        t->sample_offsets[idx] = (uint64_t)off;
        t->sample_sizes[idx]  = b->size[i];
        int64_t pts = base + (int64_t)i * dur1;
        if (pts < 0) pts = 0;
        t->sample_pts[idx] = (int32_t)pts;
        t->sample_dts[idx] = (int32_t)pts;
        t->sample_dts_delta[idx] = (int32_t)dur1;
        if (b->key && trk->kf) {
            /* kf grows with the tables now (the 
             * prealloc guess n/16 + 64 could overflow on short-GOP
             * files: capped tracks silently lost sync marks, degrading
             * every later seek to a decode-to-target grind).  Video
             * only -- audio/subs follow the MP4 all-sync convention
             * (see the post pass). */
            if (trk->kf_n >= trk->kf_cap) {
                int nc = trk->kf_cap ? trk->kf_cap * 2 : 256;
                uint32_t *nk = (uint32_t *)realloc(
                    trk->kf, (size_t)nc * sizeof(uint32_t));
                if (!nk) return;      /* keep the rows, lose the mark */
                trk->kf = nk;
                trk->kf_cap = nc;
            }
            trk->kf[trk->kf_n++] = idx;
        }
        off += b->size[i];
    }
    /* remember the DiscardPadding of the most recent block that
     * carried one, with the sample cursor where it applied.  The tail
     * trim only fires when that block was the track's FINAL block
     * (checked at post-processing) -- mid-file discards never appear
     * in real muxers and would need per-sample plumbing to honor. */
    if (b->discard_ns > 0) {
        trk->tail_discard_ns = b->discard_ns;
        trk->tail_discard_at = trk->filled;
    }
}

/* batched fault-in of the segment range before the scan.
 * The walk touched the mapped view page by page; on a cold cache
 * that meant hundreds of thousands of 4KB random reads before the first
 * frame (the 377MB field file paid ~900ms for it pre-window through the
 * old codec gate).  PrefetchVirtualMemory (Win8+) faults whole ranges
 * with the filesystem's large sequential reads instead.  Resolved
 * dynamically so the binary still loads on older kernels and Wine stubs;
 * BRAN_NOPREFETCH=1 is the field kill-switch.  Host (non-Windows)
 * builds compile to a no-op. */
static void mkv_prefetch_segment(const uint8_t *data,
                                 size_t seg_pos, size_t seg_end)
{
    if (seg_end <= seg_pos) return;
#if defined(_WIN32)
    static int resolved = 0;
    static BOOL (WINAPI *pPVM)(HANDLE, ULONG, PVOID, ULONG) = NULL;
    if (!resolved) {
        resolved = 1;
        char env[8];
        if (GetEnvironmentVariableA("BRAN_NOPREFETCH", env, sizeof env))
            return;                       /* kill switch: never resolves */
        HMODULE k32 = GetModuleHandleA("kernel32.dll");
        if (k32)
            pPVM = (BOOL (WINAPI *)(HANDLE, ULONG, PVOID, ULONG))
                (void *)GetProcAddress(k32, "PrefetchVirtualMemory");
    }
    if (!pPVM) return;
    /* local WIN_MEMORY_RANGE_ENTRY shape: stays independent of
     * _WIN32_WINNT header gating */
    struct { PVOID VirtualAddress; SIZE_T NumberOfBytes; } r;
    HANDLE proc = GetCurrentProcess();
    const size_t CHUNK = (size_t)8 << 20;   /* 8MB batches */
    const uint8_t *base = data + seg_pos;
    size_t span = seg_end - seg_pos;
    for (size_t off = 0; off < span; off += CHUNK) {
        size_t n = span - off < CHUNK ? span - off : CHUNK;
        r.VirtualAddress = (PVOID)(base + off);
        r.NumberOfBytes = n;
        pPVM(proc, 1, &r, 0);
    }
#else
    (void)data;
    (void)seg_pos; (void)seg_end;
#endif
}

/* ONE walk fills the tables directly (the old count pass
 * is gone; rows grow through mkv_row_reserve).
 * the per-cluster body lives in mkv_scan_cluster so the
 * SHARDED walk (mkv_scan_sharded below) runs the identical code over
 * cluster ranges; this serial walk stays the K=1 / kill-switch /
 * fallback path. */
static void mkv_scan_cluster(const uint8_t *data, size_t cl_pos,
                             size_t cl_end, mkv_track_t *trks, int ntrk,
                             uint64_t ts_scale)
{
    {
        int64_t cluster_ts = 0;
        size_t cp = cl_pos;
        while (cp < cl_end) {
            mkv_elem_t c;
            if (mkv_elem(data, cl_end, &cp, &c)) break;
            if (c.id == ID_CLUSTERTIME) {
                if (c.end > c.pos) {
                    /* fix: element-data integers in EBML are
                     * plain big-endian minimum-width bytes, NOT vints
                     * (a cluster at 4992ms carries `13 80`, whose first
                     * byte as a vint length would demand 4 bytes).  The
                     * old svint read mis-parsed every cluster whose
                     * timestamp top bits looked like a vint marker,
                     * pinning them to 0. */
                    cluster_ts = 0;
                    for (size_t i = c.pos; i < c.end &&
                                    i < c.pos + 8; i++)
                        cluster_ts = (cluster_ts << 8) | data[i];
                }
                cp = c.end;
            } else if (c.id == ID_SIMPLEBLOCK) {
                mkv_block_t b;
                if (mkv_parse_block(data + c.pos, c.end - c.pos, &b) == 0) {
                    mkv_track_t *trk = mkv_find_track(trks, ntrk, b.track);
                    if (trk && trk->keep && trk->t.sample_sizes)
                        mkv_emit_block(&b, c.pos, cluster_ts, ts_scale,
                                       0, trk);
                }
                cp = c.end;
            } else if (c.id == ID_BLOCKGROUP) {
                /* children: Block + BlockDuration + DiscardPadding */
                uint64_t bdur = 0;
                int64_t discard_ns = 0;
                const uint8_t *bp = NULL;
                size_t bsz = 0;
                size_t gp = c.pos;
                while (gp < c.end) {
                    mkv_elem_t g;
                    if (mkv_elem(data, c.end, &gp, &g)) break;
                    if (g.id == ID_BLOCK) {
                        bp = data + g.pos;
                        bsz = g.end - g.pos;
                    } else if (g.id == ID_BLOCKDURATION) {
                        if (g.end > g.pos) {
                            uint64_t v = 0;
                            for (size_t i = g.pos; i < g.end; i++)
                                v = (v << 8) | data[i];
                            bdur = v;
                        }
                    } else if (g.id == ID_DISCARDPAD) {
                        /* ns to drop from the END of this block's
                         * last frame (the mkvmerge Opus tail trim). A
                         * signed integer element; negative values are
                         * invalid per spec -- clamp them to 0. */
                        if (g.end > g.pos && g.end - g.pos <= 10) {
                            int64_t v = 0;
                            int neg = 0;
                            if (data[g.pos] & 0x80) { /* sign-extend */
                                neg = 1;
                                for (size_t i = g.pos; i < g.end; i++)
                                    v = (v << 8) | (uint8_t)~data[i];
                                v = -(v + 1);
                            } else {
                                for (size_t i = g.pos; i < g.end; i++)
                                    v = (v << 8) | data[i];
                            }
                            (void)neg;
                            if (v < 0) v = 0;
                            discard_ns = v;
                        }
                    }
                    gp = g.end;
                }
                if (bp && bsz) {
                    mkv_block_t b;
                    if (mkv_parse_block(bp, bsz, &b) == 0) {
                        b.discard_ns = discard_ns;
                        mkv_track_t *trk = mkv_find_track(trks, ntrk,
                                                          b.track);
                        if (trk && trk->keep && trk->t.sample_sizes)
                            mkv_emit_block(&b, (size_t)(bp - data),
                                           cluster_ts, ts_scale,
                                           bdur, trk);
                    }
                }
                cp = c.end;
            } else {
                cp = c.end;
            }
        }
    }
}

static void mkv_scan(const uint8_t *data, size_t size,
                     size_t seg_pos, size_t seg_end,
                     mkv_track_t *trks, int ntrk, uint64_t ts_scale)
{
    size_t pos = seg_pos;
    while (pos < seg_end) {
        mkv_elem_t e;
        if (mkv_elem(data, seg_end, &pos, &e)) break;
        if (e.id != ID_CLUSTER) {
            pos = e.end;
            continue;
        }
        mkv_scan_cluster(data, e.pos, e.end, trks, ntrk, ts_scale);
        pos = e.end;
    }
    (void)size;
}

/* ---- THE SHARDED CLUSTER WALK ------------------------------
 * The serial walk is the loader's dominant cost on real field files
 * (pure CPU over the mapped view; the 377MB field MKV pays ~450ms for
 * it even after 's single-pass fix). The cluster stream has NO
 * cross-cluster parser state -- cluster_ts is per cluster, block
 * parsing is local, rows append in file order -- so the walk shards
 * the way the engine's chunked decode and the mp3 eager scan do:
 *   - a PRESERIAL pass walks top-level element HEADERS only (a couple
 *     of cache lines per cluster) and records every cluster's
 *     [pos,end);
 *   - K workers (K = cores, capped 8; the loader thread runs shard 0
 *     inline) each run mkv_scan_cluster -- the VERBATIM serial body --
 *     over a contiguous cluster range, filling shard-local tables;
 *   - the MERGE concatenates the per-track rows in shard order,
 *     rebases the video keyframe indices by each shard's row base,
 *     and carries the DiscardPadding state from the last shard that
 *     saw one.  Byte-identical tables to the serial walk for ANY K:
 *     BRAN_MKVSHARD_TABLECHECK=1 runs BOTH paths and compares every
 *     table + kf + discard, stat-verdict via mkv_shard_info().
 *   - BRAN_MKVSHARD=1 is the kill switch (serial); a thread-spawn
 *     failure runs that shard inline; any shard failure falls back
 *     to a clean serial walk (the shard tables are freed, the main
 *     tables untouched).
 * ------------------------------------------------------------------------ */
typedef struct { size_t pos, end; } mkv_clrange_t;

/* the typedef lives in mkvdemux.h (the player's loader stat-emits it) */
static mkv_shard_info_t g_shard_info;

const mkv_shard_info_t *mkv_shard_info(void) { return &g_shard_info; }

typedef struct {
    const uint8_t *data;
    const mkv_clrange_t *cls;
    int first, end;              /* [first, end) cluster indices */
    mkv_track_t trks[MKV_MAX_TRACKS];
    int ntrk;
    uint64_t ts_scale;
} mkv_shard_t;

/* Seed a shard-local copy of the track config with fresh tables (the
 * emit path requires non-NULL sample_sizes, mirroring the serial seed;
 * codec_config stays a SHARED read-only view into the file). */
static int mkv_shard_seed(mkv_shard_t *s, const mkv_track_t *src)
{
    memcpy(s->trks, src, (size_t)s->ntrk * sizeof(mkv_track_t));
    for (int i = 0; i < s->ntrk; i++) {
        mkv_track_t *trk = &s->trks[i];
        mp4_track_t *t = &trk->t;
        trk->filled = 0; trk->cap = 1024;
        trk->kf_n = 0; trk->kf_cap = (t->type == MP4_TRACK_VIDEO) ? 256 : 0;
        trk->tail_discard_ns = 0; trk->tail_discard_at = 0;
        t->sample_sizes     = malloc(1024 * sizeof(uint32_t));
        t->sample_offsets   = malloc(1024 * sizeof(uint64_t));
        t->sample_dts       = malloc(1024 * sizeof(int64_t));
        t->sample_pts       = malloc(1024 * sizeof(int32_t));
        t->sample_dts_delta = malloc(1024 * sizeof(int32_t));
        trk->kf = trk->kf_cap
            ? malloc((size_t)trk->kf_cap * sizeof(uint32_t)) : NULL;
        if (!t->sample_sizes || !t->sample_offsets || !t->sample_dts ||
            !t->sample_pts || !t->sample_dts_delta ||
            ((t->type == MP4_TRACK_VIDEO) && !trk->kf)) {
            trk->keep = 0;   /* row_reserve's OOM discipline: drop track;
                              * the merge sees it and falls the whole
                              * file back to the serial walk */
            continue;
        }
    }
    return 1;
}

static void mkv_shard_free_tables(mkv_shard_t *s)
{
    for (int i = 0; i < s->ntrk; i++) {
        mp4_track_t *t = &s->trks[i].t;
        /* codec_config is a shared view -- NEVER freed here */
        free(t->sample_sizes);   t->sample_sizes = NULL;
        free(t->sample_offsets); t->sample_offsets = NULL;
        free(t->sample_dts);     t->sample_dts = NULL;
        free(t->sample_pts);     t->sample_pts = NULL;
        free(t->sample_dts_delta); t->sample_dts_delta = NULL;
        free(s->trks[i].kf);     s->trks[i].kf = NULL;
    }
}

static DWORD WINAPI mkv_shard_thread(LPVOID arg)
{
    mkv_shard_t *s = (mkv_shard_t *)arg;
    for (int i = s->first; i < s->end; i++)
        mkv_scan_cluster(s->data, s->cls[i].pos, s->cls[i].end,
                         s->trks, s->ntrk, s->ts_scale);
    return 0;
}

/* Concatenate the shard tables into `trks` (the seeded main tables are
 * replaced; kf indices and the discard cursor are rebased per shard).
 * Returns 0 on allocation failure (caller falls back to serial). */
static int mkv_shard_merge(mkv_track_t *trks, int ntrk,
                           mkv_shard_t *sh, int nsh)
{
    for (int i = 0; i < ntrk; i++) {
        mkv_track_t *trk = &trks[i];
        mp4_track_t *t = &trk->t;
        if (!trk->keep) continue;
        uint32_t total = 0, kftotal = 0;
        int any_shard_kept = 0;
        for (int j = 0; j < nsh; j++) {
            if (!sh[j].trks[i].keep) { any_shard_kept = -1; break; }
            total += sh[j].trks[i].filled;
            kftotal += (uint32_t)sh[j].trks[i].kf_n;
        }
        if (any_shard_kept == -1) {
            /* a shard's OOM dropped this track: the serial walk is the
             * only honest result for the WHOLE file */
            return 0;
        }
        uint32_t *sz = total ? malloc((size_t)total * sizeof(uint32_t)) : NULL;
        uint64_t *of = total ? malloc((size_t)total * sizeof(uint64_t)) : NULL;
        int64_t *dt = total ? malloc((size_t)total * sizeof(int64_t)) : NULL;
        int32_t *pt = total ? malloc((size_t)total * sizeof(int32_t)) : NULL;
        int32_t *dd = total ? malloc((size_t)total * sizeof(int32_t)) : NULL;
        uint32_t *kf = kftotal
            ? malloc((size_t)kftotal * sizeof(uint32_t)) : NULL;
        if (total && (!sz || !of || !dt || !pt || !dd)) {
            free(sz); free(of); free(dt); free(pt); free(dd); free(kf);
            return 0;
        }
        if (kftotal && !kf) kftotal = 0;   /* rows live, marks lost */
        free(t->sample_sizes); free(t->sample_offsets);
        free(t->sample_dts); free(t->sample_pts);
        free(t->sample_dts_delta); free(trk->kf);
        t->sample_sizes = sz; t->sample_offsets = of;
        t->sample_dts = dt; t->sample_pts = pt; t->sample_dts_delta = dd;
        trk->kf = kf;
        trk->cap = total; trk->filled = 0;
        trk->kf_cap = (int)kftotal; trk->kf_n = 0;
        trk->tail_discard_ns = 0; trk->tail_discard_at = 0;
        uint32_t row_base = 0;
        for (int j = 0; j < nsh; j++) {
            const mkv_track_t *st = &sh[j].trks[i];
            const mp4_track_t *stt = &st->t;
            if (st->filled) {
                memcpy(sz + row_base, stt->sample_sizes,
                       (size_t)st->filled * sizeof(uint32_t));
                memcpy(of + row_base, stt->sample_offsets,
                       (size_t)st->filled * sizeof(uint64_t));
                memcpy(dt + row_base, stt->sample_dts,
                       (size_t)st->filled * sizeof(int64_t));
                memcpy(pt + row_base, stt->sample_pts,
                       (size_t)st->filled * sizeof(int32_t));
                memcpy(dd + row_base, stt->sample_dts_delta,
                       (size_t)st->filled * sizeof(int32_t));
            }
            for (int q = 0; q < st->kf_n; q++)
                kf[trk->kf_n++] = st->kf[q] + row_base;
            if (st->tail_discard_ns > 0) {
                /* "most recent block that carried one" = the LAST shard
                 * in file order that saw a DiscardPadding (mid-file
                 * discards never appear in real muxers) */
                trk->tail_discard_ns = st->tail_discard_ns;
                trk->tail_discard_at = row_base + st->tail_discard_at;
            }
            row_base += st->filled;
        }
        trk->filled = row_base;
    }
    return 1;
}

/* Compare the sharded result against a fresh serial walk (the
 * BRAN_MKVSHARD_TABLECHECK gate).  1 = byte-identical tables. */
static int mkv_shard_tables_equal(const mkv_track_t *a, const mkv_track_t *b,
                                  int ntrk, long *rows, long *kfs)
{
    *rows = *kfs = 0;
    for (int i = 0; i < ntrk; i++) {
        if (!a[i].keep && !b[i].keep) continue;
        if (a[i].keep != b[i].keep) return 0;
        const mp4_track_t *ta = &a[i].t, *tb = &b[i].t;
        if (ta->sample_count != tb->sample_count) return 0;
        uint32_t n = ta->sample_count;
        if (n) {
            if (memcmp(ta->sample_sizes,  tb->sample_sizes,
                       (size_t)n * sizeof(uint32_t)) ||
                memcmp(ta->sample_offsets, tb->sample_offsets,
                       (size_t)n * sizeof(uint64_t)) ||
                memcmp(ta->sample_dts,     tb->sample_dts,
                       (size_t)n * sizeof(int64_t)) ||
                memcmp(ta->sample_pts,     tb->sample_pts,
                       (size_t)n * sizeof(int32_t)) ||
                memcmp(ta->sample_dts_delta, tb->sample_dts_delta,
                       (size_t)n * sizeof(int32_t)))
                return 0;
        }
        *rows += (long)n;
        if (a[i].kf_n != b[i].kf_n) return 0;
        if (a[i].kf_n) {
            if (memcmp(a[i].kf, b[i].kf,
                       (size_t)a[i].kf_n * sizeof(uint32_t)))
                return 0;
            *kfs += a[i].kf_n;
        }
        if (a[i].tail_discard_ns != b[i].tail_discard_ns ||
            a[i].tail_discard_at != b[i].tail_discard_at) return 0;
    }
    return 1;
}

/* Returns 1 when the sharded walk produced the tables in `trks`
 * (merge or tablecheck-verified), 0 when the caller must run the
 * serial walk. */
static int mkv_scan_sharded(const uint8_t *data, size_t size,
                            size_t seg_pos, size_t seg_end,
                            mkv_track_t *trks, int ntrk,
                            uint64_t ts_scale)
{
    memset(&g_shard_info, 0, sizeof g_shard_info);
    char env[8];
    if (GetEnvironmentVariableA("BRAN_MKVSHARD", env, sizeof env))
        return 0;                      /* kill switch: serial */
    if (seg_end <= seg_pos) return 0;

    /* prescan: top-level element headers only (cheap -- a few bytes
     * per cluster; block content is never touched here) */
    size_t cap = 256, ncl = 0;
    mkv_clrange_t *cls = malloc(cap * sizeof *cls);
    if (!cls) return 0;
    size_t pos = seg_pos;
    while (pos < seg_end) {
        mkv_elem_t e;
        if (mkv_elem(data, seg_end, &pos, &e)) break;
        if (e.id == ID_CLUSTER) {
            if (ncl == cap) {
                cap *= 2;
                mkv_clrange_t *nc = realloc(cls, cap * sizeof *nc);
                if (!nc) { free(cls); return 0; }
                cls = nc;
            }
            cls[ncl].pos = e.pos;
            cls[ncl].end = e.end;
            ncl++;
        }
        pos = e.end;
    }
    g_shard_info.clusters = (int)ncl;
    if (ncl < 2) { free(cls); return 0; }

    SYSTEM_INFO si;
    GetSystemInfo(&si);
    int k = si.dwNumberOfProcessors ? (int)si.dwNumberOfProcessors : 1;
    if (k > 8) k = 8;                 /* a courtesy burst, not a bench */
    if (k > (int)ncl) k = (int)ncl;
    if (k < 2) { free(cls); return 0; }

    mkv_shard_t *sh = calloc((size_t)k, sizeof *sh);
    if (!sh) { free(cls); return 0; }
    for (int j = 0; j < k; j++) {
        sh[j].data = data;
        sh[j].cls = cls;
        sh[j].ntrk = ntrk;
        sh[j].ts_scale = ts_scale;
        /* even cluster counts per shard, contiguous in file order */
        sh[j].first = (int)((int64_t)j * (int64_t)ncl / k);
        sh[j].end   = (int)((int64_t)(j + 1) * (int64_t)ncl / k);
        mkv_shard_seed(&sh[j], trks);
    }
    LARGE_INTEGER f, t0, t1;
    QueryPerformanceFrequency(&f);
    QueryPerformanceCounter(&t0);
    HANDLE th[8]; int nth = 0;
    int started[8] = {0};   /* started[j]: shard j runs on its own thread */
    for (int j = 1; j < k; j++) {
        HANDLE h = CreateThread(NULL, 0, mkv_shard_thread, &sh[j], 0, NULL);
        if (h) {
            SetThreadPriority(h, THREAD_PRIORITY_NORMAL);
            th[nth++] = h;
            started[j] = 1;
        }
    }
    /* shard 0 always runs inline (the loader thread is a worker too);
     * a spawn failure runs that shard inline as well -- the row count
     * stays exact either way */
    mkv_shard_thread(&sh[0]);
    for (int j = 1; j < k; j++)
        if (!started[j]) mkv_shard_thread(&sh[j]);
    for (int j = 0; j < nth; j++) {
        WaitForSingleObject(th[j], INFINITE);
        CloseHandle(th[j]);
    }
    QueryPerformanceCounter(&t1);
    g_shard_info.scan_ms =
        (double)(t1.QuadPart - t0.QuadPart) * 1000.0 / (double)f.QuadPart;

    if (!mkv_shard_merge(trks, ntrk, sh, k)) {
        /* clean fallback: shards freed, the seeded main tables intact */
        for (int j = 0; j < k; j++) mkv_shard_free_tables(&sh[j]);
        free(sh); free(cls);
        memset(&g_shard_info, 0, sizeof g_shard_info);
        return 0;
    }
    g_shard_info.sharded = 1;
    g_shard_info.k = k;

    if (GetEnvironmentVariableA("BRAN_MKVSHARD_TABLECHECK", env, sizeof env)) {
        /* the exactness gate: a fresh serial walk into scratch tables,
         * compared against the merged result (rows, offsets, dts, pts,
         * deltas, keyframe marks, DiscardPadding cursor) */
        mkv_shard_t scratch;
        memset(&scratch, 0, sizeof scratch);
        scratch.data = data; scratch.ntrk = ntrk; scratch.ts_scale = ts_scale;
        mkv_shard_seed(&scratch, trks);
        mkv_scan(data, size, seg_pos, seg_end, scratch.trks, ntrk, ts_scale);
        for (int i = 0; i < ntrk; i++)
            scratch.trks[i].t.sample_count = scratch.trks[i].filled;
        for (int i = 0; i < ntrk; i++)
            if (trks[i].keep) trks[i].t.sample_count = trks[i].filled;
        g_shard_info.check = mkv_shard_tables_equal(
            trks, scratch.trks, ntrk,
            &g_shard_info.check_rows, &g_shard_info.check_kf) ? 1 : -1;
        if (g_shard_info.check < 0) {
            /* MISMATCH: the serial result is the source of truth --
             * swap it in (the merged tables are freed with the shard) */
            for (int i = 0; i < ntrk; i++) {
                if (!trks[i].keep) continue;
                mp4_track_t *t = &trks[i].t;
                free(t->sample_sizes); free(t->sample_offsets);
                free(t->sample_dts); free(t->sample_pts);
                free(t->sample_dts_delta); free(trks[i].kf);
                *t = scratch.trks[i].t;      /* tables move, config shared */
                trks[i].filled = scratch.trks[i].filled;
                trks[i].cap = scratch.trks[i].cap;
                trks[i].kf = scratch.trks[i].kf;
                trks[i].kf_n = scratch.trks[i].kf_n;
                trks[i].kf_cap = scratch.trks[i].kf_cap;
                trks[i].tail_discard_ns = scratch.trks[i].tail_discard_ns;
                trks[i].tail_discard_at = scratch.trks[i].tail_discard_at;
                memset(&scratch.trks[i].t, 0, sizeof(mp4_track_t));
                scratch.trks[i].kf = NULL;
            }
            g_shard_info.sharded = 0;   /* serial tables won */
        }
        mkv_shard_free_tables(&scratch);
    }
    for (int j = 0; j < k; j++) mkv_shard_free_tables(&sh[j]);
    free(sh); free(cls);
    return 1;
}

/* ---- TrackEntry parsing -------------------------------------------------- */
static void mkv_parse_trackentry(const uint8_t *data, size_t pos,
                                 size_t end, mkv_track_t *trk)
{
    mp4_track_t *t = &trk->t;
    char codec[64] = {0};
    const uint8_t *cpriv = NULL;
    size_t cpriv_sz = 0;
    while (pos < end) {
        mkv_elem_t e;
        if (mkv_elem(data, end, &pos, &e)) break;
        size_t n = e.end - e.pos;
        switch ((unsigned)e.id) {
        case ID_TRACKNUMBER: {
            if (n >= 1 && n <= 8) {
                uint64_t v = 0;
                for (size_t i = e.pos; i < e.end; i++)
                    v = (v << 8) | data[i];
                trk->number = v;
            }
            break;
        }
        case ID_TRACKTYPE: {
            if (n >= 1) {
                unsigned ty = data[e.pos];
                if (ty == 1)      t->type = MP4_TRACK_VIDEO;
                else if (ty == 2) t->type = MP4_TRACK_AUDIO;
                else if (ty == 17) t->type = MP4_TRACK_SUBTITLE;
            }
            break;
        }
        case ID_CODECID:
            if (n < sizeof codec) {
                memcpy(codec, data + e.pos, n);
                codec[n] = 0;
            }
            break;
        case ID_CODECPRIVATE:
            cpriv = data + e.pos;
            cpriv_sz = n;
            break;
        case ID_LANGUAGE:
            if (n > 0 && n < sizeof t->language) {
                memcpy(t->language, data + e.pos, n);
                t->language[n] = 0;
            }
            break;
        case ID_NAME:
            if (n > 0 && n < sizeof t->track_name) {
                memcpy(t->track_name, data + e.pos, n);
                t->track_name[n] = 0;
            }
            break;
        case ID_DEFAULTDUR: {
            if (n >= 1 && n <= 8) {
                uint64_t v = 0;
                for (size_t i = e.pos; i < e.end; i++)
                    v = (v << 8) | data[i];
                trk->def_dur_ns = v;
            }
            break;
        }
        case ID_CODECDELAY: {
            if (n >= 1 && n <= 8) {
                uint64_t v = 0;
                for (size_t i = e.pos; i < e.end; i++)
                    v = (v << 8) | data[i];
                trk->codec_delay_ns = v;
            }
            break;
        }
        case ID_VIDEO: {
            /* one walk collects both dimension pairs; DISPLAY wins when
             * present (aspect-corrected, the tkhd-equivalent the MP4
             * path exposes), PIXEL is the fallback (coded size) */
            uint32_t pw = 0, ph = 0, dw = 0, dh = 0;
            size_t vp = e.pos;
            while (vp < e.end) {
                mkv_elem_t v;
                if (mkv_elem(data, e.end, &vp, &v)) break;
                size_t vn = v.end - v.pos;
                if (vn >= 1 && vn <= 4) {
                    uint32_t val = 0;
                    for (size_t i = v.pos; i < v.end; i++)
                        val = (val << 8) | data[i];
                    if (v.id == ID_PIXELWIDTH)       pw = val;
                    else if (v.id == ID_PIXELHEIGHT)  ph = val;
                    else if (v.id == ID_DISPLAYWIDTH)  dw = val;
                    else if (v.id == ID_DISPLAYHEIGHT) dh = val;
                }
                vp = v.end;
            }
            if (dw && dh)      { t->width = (int)dw; t->height = (int)dh; }
            else if (pw && ph) { t->width = (int)pw; t->height = (int)ph; }
            break;
        }
        case ID_AUDIO: {
            size_t ap = e.pos;
            while (ap < e.end) {
                mkv_elem_t a;
                if (mkv_elem(data, e.end, &ap, &a)) break;
                size_t an = a.end - a.pos;
                if (a.id == ID_SAMPLINGFREQ && (an == 4 || an == 8)) {
                    double f = (an == 8) ? mkv_rd_f64(data + a.pos)
                                         : (double)mkv_rd_f32(data + a.pos);
                    if (f > 0 && f < 2000000) t->sample_rate = (int)(f + 0.5);
                } else if (a.id == ID_CHANNELS && an >= 1 && an <= 2) {
                    t->channels = data[a.pos];
                    if (an == 2) t->channels = mkv_rd16(data + a.pos);
                } else if (a.id == ID_BITDEPTH && an >= 1 && an <= 2) {
                    t->bits_per_sample = data[a.pos];
                    if (an == 2) t->bits_per_sample = mkv_rd16(data + a.pos);
                }
                ap = a.end;
            }
            break;
        }
        default:
            break;
        }
        pos = e.end;
    }

    /* codec decision -> the MP4 track shape the player already knows */
    t->timescale = 1000;               /* ms ticks, see header comment */
    if (t->type == MP4_TRACK_VIDEO) {
        if (!strcmp(codec, "V_AV1")) {
            memcpy(t->codec_fourcc, "av01", 4);
            trk->keep = 1;
        } else if (!strcmp(codec, "V_MPEG4/ISO/AVC") ||
                   !strcmp(codec, "V_MPEG4/ISO/AVC/h264")) {
            memcpy(t->codec_fourcc, "avc1", 4);
            trk->keep = 1;
        } else if (!strcmp(codec, "V_MJPEG")) {
            memcpy(t->codec_fourcc, "mjpg", 4);
            trk->keep = 1;
        } else {
            /* unknown MKV video codec. The track keeps its type
             * and codec NAME (metadata only; keep stays 0 so no sample
             * tables are built) so the player's open-time codec gate
             * can refuse the file naming the real codec instead of the
 * x behavior of silently dropping the video and
             * playing the file as audio-only. */
            strncpy(t->mkv_codec, codec, sizeof(t->mkv_codec) - 1);
        }
    } else if (t->type == MP4_TRACK_AUDIO) {
        if (!strncmp(codec, "A_AAC", 5)) {
            memcpy(t->audio_format, "mp4a", 4);
            trk->keep = 1;
        } else if (!strcmp(codec, "A_OPUS")) {
            /* Opus in Matroska. The CodecPrivate must be the
             * ID_HEADER (OpusHead) packet INCLUDING the 8-byte magic
             * (the Matroska codec-spec mapping); the branopus decoder
             * consumes exactly that shape.  Family 0, 1-2 ch are the
             * supported set (same as the Ogg path); multichannel
             * family-1 heads are refused here so the player's audio
             * pick skips the track instead of mis-decoding it. */
            if (cpriv_sz >= 19 && !memcmp(cpriv, "OpusHead", 8) &&
                cpriv[9] >= 1 && cpriv[9] <= 2 &&
                cpriv[18] == 0) {
                memcpy(t->audio_format, "Opus", 4);
                trk->keep = 1;
                /* the OUTPUT rate: Opus decodes to 48 kHz whatever the
                 * container's SamplingFrequency says (RFC 6716; the
                 * element carries the INPUT sample rate) */
                t->sample_rate = 48000;
                t->bits_per_sample = 16;   /* the PCM we hand the player */
                /* Pre-skip: the head's value wins; CodecDelay is only a
                 * fallback for muxers that zeroed the head field (the
                 * Matroska spec mandates they agree; 48 kHz -> ns). */
                unsigned hps = (unsigned)cpriv[10] |
                               ((unsigned)cpriv[11] << 8);
                if (hps == 0 && trk->codec_delay_ns > 0 &&
                    trk->codec_delay_ns < 1000000000ULL) {
                    unsigned d = (unsigned)((trk->codec_delay_ns *
                                             (uint64_t)48000 +
                                             500000000ULL) /
                                            1000000000ULL);
                    if (d > 0 && d <= 32767)
                        trk->opus_ps_patch = (int)d;
                }
            }
        } else if (!strcmp(codec, "A_PCM/INT/LIT") &&
                   t->bits_per_sample == 16 && t->channels >= 1 &&
                   t->channels <= 2) {
            memcpy(t->audio_format, "raw ", 4);
            trk->keep = 1;
        } else {
            /* unknown MKV audio codec -- same gate-visibility
             * treatment as the video branch above. */
            strncpy(t->mkv_codec, codec, sizeof(t->mkv_codec) - 1);
        }
    } else if (t->type == MP4_TRACK_SUBTITLE) {
        if (!strcmp(codec, "S_TEXT/UTF8")) {
            strcpy(t->sub_kind, "srt");
            trk->keep = 1;
        } else if (!strcmp(codec, "S_TEXT/SSA") ||
                   !strcmp(codec, "S_TEXT/ASS")) {
            strcpy(t->sub_kind, "ass");
            trk->keep = 1;
        } else if (!strcmp(codec, "S_TEXT/WEBVTT")) {
            strcpy(t->sub_kind, "vtt");
            trk->keep = 1;
        } else {
            t->type = MP4_TRACK_NONE;  /* PGS/VobSub/USF: bitmaps, skip */
        }
    } else {
        t->type = MP4_TRACK_NONE;
    }
    if (trk->keep && cpriv && cpriv_sz) {
        if (!strcmp(codec, "V_AV1") && cpriv_sz >= 2 &&
            (size_t)cpriv[0] + 1 == cpriv_sz) {
            /* Matroska V_AV1 CodecPrivate = [1-byte N][N bytes: the
             * av1C record's configOBUs].  The player-side decoder
             * wants the MP4 av1C shape ([marker/version][profile/level]
             * [chroma][delay] + configOBUs); only the marker/version
             * byte is validated (0x81), the rest is carried in-band by
             * the sequence header OBU itself.  Synthesize the 4-byte
             * header and keep the OBUs. */
            size_t obus = cpriv_sz - 1;
            t->codec_config = malloc(4 + obus);
            if (t->codec_config) {
                uint8_t *cc = t->codec_config;
                cc[0] = 0x81; cc[1] = 0; cc[2] = 0; cc[3] = 0;
                memcpy(cc + 4, cpriv + 1, obus);
                t->codec_config_size = (uint32_t)(4 + obus);
            }
        } else if (cpriv_sz > (1u << 20)) {
            t->type = MP4_TRACK_NONE;    /* insane private blob */
            trk->keep = 0;
        } else {
            t->codec_config = malloc(cpriv_sz);
            if (t->codec_config) {
                memcpy(t->codec_config, cpriv, cpriv_sz);
                t->codec_config_size = (uint32_t)cpriv_sz;
                /* a CodecDelay-only pre-skip patches the OpusHead
                 * COPY (never the mapped view) */
                if (trk->opus_ps_patch > 0 && cpriv_sz >= 19 &&
                    !memcmp(t->codec_config, "OpusHead", 8) &&
                    t->codec_config[10] == 0 && t->codec_config[11] == 0) {
                    t->codec_config[10] = (uint8_t)(trk->opus_ps_patch & 0xff);
                    t->codec_config[11] = (uint8_t)(trk->opus_ps_patch >> 8);
                }
            }
        }
    }
    if (t->language[0] == 0) strcpy(t->language, "und");
}

/* ---- open ---------------------------------------------------------------- */
mkv_t *mkv_open(const uint8_t *data, size_t size)
{
    if (!data || size < 16) return NULL;

    /* EBML header magic */
    int lid = 0;
    uint64_t head = mkv_vint(data, size, &lid, 1, NULL);
    if (lid != 4 || head != ID_EBML) return NULL;

    mkv_t *m = calloc(1, sizeof *m);
    if (!m) return NULL;

    uint64_t ts_scale = 1000000;      /* default TimestampScale (ns) */
    mkv_track_t trks[MKV_MAX_TRACKS];
    memset(trks, 0, sizeof trks);
    int ntrk = 0;
    size_t seg_pos = 0, seg_end = size;

    /* top-level walk: EBML header, then Segment (first one wins) */
    size_t pos = 0;
    while (pos < size) {
        mkv_elem_t e;
        if (mkv_elem(data, size, &pos, &e)) break;
        if (e.id == ID_EBML) {
            /* accept matroska / webm DocTypes */
            size_t p2 = e.pos;
            while (p2 < e.end) {
                mkv_elem_t d;
                if (mkv_elem(data, e.end, &p2, &d)) break;
                if (d.id == ID_DOCTYPE && d.end > d.pos) {
                    char dt[32] = {0};
                    mkv_copy_str(dt, sizeof dt, data + d.pos,
                                 d.end - d.pos);
                    if (strncmp(dt, "matroska", 8) != 0 &&
                        strncmp(dt, "webm", 4) != 0) {
                        /* still accept: be liberal, the structures
                         * decide (some muxers write odd doctypes) */
                    }
                }
                p2 = d.end;
            }
            pos = e.end;
        } else if (e.id == ID_SEGMENT) {
            seg_pos = e.pos;
            seg_end = e.end;
            break;
        } else {
            pos = e.end;
        }
    }
    if (seg_pos == 0) { free(m); return NULL; }

    /* Segment children: Info + Tracks (pass 0) */
    pos = seg_pos;
    while (pos < seg_end) {
        mkv_elem_t e;
        if (mkv_elem(data, seg_end, &pos, &e)) break;
        if (e.id == ID_INFO) {
            size_t p2 = e.pos;
            while (p2 < e.end) {
                mkv_elem_t d;
                if (mkv_elem(data, e.end, &p2, &d)) break;
                if (d.id == ID_TSCALE && d.end > d.pos &&
                    d.end - d.pos <= 8) {
                    uint64_t v = 0;
                    for (size_t i = d.pos; i < d.end; i++)
                        v = (v << 8) | data[i];
                    if (v >= 1000 && v <= 1000000000ULL) ts_scale = v;
                } else if (d.id == ID_TITLE && d.end > d.pos) {
                    mkv_copy_str(m->title, sizeof m->title, data + d.pos,
                                 d.end - d.pos);
                } else if (d.id == ID_MUXINGAPP && d.end > d.pos) {
                    mkv_copy_str(m->muxing_app, sizeof m->muxing_app,
                                 data + d.pos, d.end - d.pos);
                } else if (d.id == ID_WRITINGAPP && d.end > d.pos) {
                    mkv_copy_str(m->writing_app, sizeof m->writing_app,
                                 data + d.pos, d.end - d.pos);
                }
                p2 = d.end;
            }
            pos = e.end;
        } else if (e.id == ID_TRACKS) {
            size_t p2 = e.pos;
            while (p2 < e.end && ntrk < MKV_MAX_TRACKS) {
                mkv_elem_t d;
                if (mkv_elem(data, e.end, &p2, &d)) break;
                if (d.id == ID_TRACKENTRY) {
                    mkv_parse_trackentry(data, d.pos, d.end, &trks[ntrk]);
                    ntrk++;
                }
                p2 = d.end;
            }
            pos = e.end;
        } else if (e.id == ID_ATTACHMENTS) {
            /* AttachedFile walks -- fonts for the ASS engine
             * (FileName/FileMimeType/FileData; views, no copies) */
            size_t p2 = e.pos;
            while (p2 < e.end && m->n_att < MKV_MAX_ATTACH) {
                mkv_elem_t d;
                if (mkv_elem(data, e.end, &p2, &d)) break;
                if (d.id == ID_ATTACHEDFILE) {
                    size_t p3 = d.pos;
                    int slot = m->n_att;
                    while (p3 < d.end) {
                        mkv_elem_t f;
                        if (mkv_elem(data, d.end, &p3, &f)) break;
                        if (f.id == ID_FILENAME && f.end > f.pos) {
                            mkv_copy_str(m->att[slot].name,
                                         sizeof m->att[slot].name,
                                         data + f.pos, f.end - f.pos);
                        } else if (f.id == ID_FILEMIME && f.end > f.pos) {
                            mkv_copy_str(m->att[slot].mime,
                                         sizeof m->att[slot].mime,
                                         data + f.pos, f.end - f.pos);
                        } else if (f.id == ID_FILEDATA && f.end > f.pos) {
                            m->att[slot].data = data + f.pos;
                            m->att[slot].bytes = f.end - f.pos;
                        }
                        p3 = f.end;
                    }
                    /* only count entries that actually carry bytes */
                    if (m->att[slot].data && m->att[slot].bytes)
                        m->n_att++;
                }
                p2 = d.end;
            }
            pos = e.end;
        } else {
            pos = e.end;
        }
    }

    int nkeep = 0;
    for (int i = 0; i < ntrk; i++) {
        if (trks[i].keep) nkeep++;
        else if (trks[i].t.codec_config) {
            free(trks[i].t.codec_config);   /* dropped: config owned here */
            trks[i].t.codec_config = NULL;
        }
    }
    if (nkeep == 0) { free(m); return NULL; }

    /* seed small tables and fill them in ONE pass (the
 * count pass is gone).: prefetch the segment
     * range first so the walk's faults arrive as big sequential reads
     * instead of 4KB random ones (a no-op on warm caches and on OSes
     * without the API; BRAN_NOPREFETCH=1 disables). */
    for (int i = 0; i < ntrk; i++) {
        mkv_track_t *trk = &trks[i];
        if (!trk->keep) continue;
        mp4_track_t *t = &trk->t;
        t->sample_sizes    = malloc(1024 * sizeof(uint32_t));
        t->sample_offsets  = malloc(1024 * sizeof(uint64_t));
        /* fix kept: sample_dts is int64_t* (the first draft's
         * int32 slots corrupted every neighboring table) */
        t->sample_dts      = malloc(1024 * sizeof(int64_t));
        t->sample_pts      = malloc(1024 * sizeof(int32_t));
        t->sample_dts_delta = malloc(1024 * sizeof(int32_t));
        trk->kf_cap = (t->type == MP4_TRACK_VIDEO) ? 256 : 0;
        trk->kf = trk->kf_cap
            ? malloc((size_t)trk->kf_cap * sizeof(uint32_t)) : NULL;
        if (!t->sample_sizes || !t->sample_offsets || !t->sample_dts ||
            !t->sample_pts || !t->sample_dts_delta ||
            ((t->type == MP4_TRACK_VIDEO) && !trk->kf)) {
            trk->keep = 0; continue;
        }
        trk->cap = 1024;
    }
    mkv_prefetch_segment(data, seg_pos, seg_end);
    /* the sharded walk first (K workers over cluster
     * ranges, byte-identical merge); every failure mode -- the kill
     * switch, too few clusters, a spawn/alloc failure, a tablecheck
     * mismatch -- lands in the serial walk below with the seeded
     * tables untouched. */
    if (!mkv_scan_sharded(data, size, seg_pos, seg_end, trks, ntrk,
                          ts_scale))
        mkv_scan(data, size, seg_pos, seg_end, trks, ntrk, ts_scale);

    /* post: exact-size shrink + duration heuristics + sync assembly */
    for (int i = 0; i < ntrk; i++) {
        mkv_track_t *trk = &trks[i];
        if (!trk->keep) continue;
        mp4_track_t *t = &trk->t;
        if (trk->filled != trk->cap && trk->filled > 0) {
            /* shrink the growth slack away (power-of-two rounds left
             * up to 2x the exact size on dense tables); a shrink
             * failure keeps the larger table -- correctness is
             * unaffected either way. */
            uint32_t n = trk->filled;
            void *a = realloc(t->sample_sizes,   (size_t)n * sizeof(uint32_t));
            void *b = realloc(t->sample_offsets, (size_t)n * sizeof(uint64_t));
            void *c = realloc(t->sample_dts,     (size_t)n * sizeof(int64_t));
            void *d = realloc(t->sample_pts,     (size_t)n * sizeof(int32_t));
            void *e = realloc(t->sample_dts_delta,
                              (size_t)n * sizeof(int32_t));
            if (a) t->sample_sizes = (uint32_t *)a;
            if (b) t->sample_offsets = (uint64_t *)b;
            if (c) t->sample_dts = (int64_t *)c;
            if (d) t->sample_pts = (int32_t *)d;
            if (e) t->sample_dts_delta = (int32_t *)e;
            trk->cap = n;
        }
        if (trk->filled == 0) { trk->keep = 0; continue; }
        t->sample_count = trk->filled;
        /* duration fixups for tracks without explicit durations */
        int64_t last_end = 0;
        for (uint32_t s = 0; s < t->sample_count; s++) {
            int64_t d = t->sample_dts_delta[s];
            int64_t nxt = (s + 1 < t->sample_count)
                ? (int64_t)t->sample_pts[s + 1] : 0;
            if (d <= 0) {
                if (t->type == MP4_TRACK_VIDEO && s + 1 < t->sample_count)
                    d = nxt - t->sample_pts[s];
                else if (t->type == MP4_TRACK_SUBTITLE) d = 1500;
                else d = 21;
                if (d <= 0 || d > 10000) d = (t->type == MP4_TRACK_VIDEO)
                    ? 41 : (t->type == MP4_TRACK_SUBTITLE ? 1500 : 21);
                t->sample_dts_delta[s] = (int32_t)d;
            }
            int64_t end = (int64_t)t->sample_pts[s] + t->sample_dts_delta[s];
            if (end > last_end) last_end = end;
        }
        if (t->type == MP4_TRACK_AUDIO && t->bits_per_sample > 0 &&
            t->channels > 0)
            t->bytes_per_sample =
                (t->bits_per_sample / 8) * t->channels;
        /* the tail trim crosses to the player only when the
         * DiscardPadding block was the track's FINAL block. */
        t->tail_discard_ns =
            (trk->tail_discard_ns > 0 &&
             trk->tail_discard_at == t->sample_count)
                ? trk->tail_discard_ns : 0;
        t->duration = last_end;
        t->duration_sec = (double)last_end / 1000.0;
        if (t->type == MP4_TRACK_AUDIO && trk->codec_delay_ns > 0 &&
            !memcmp(t->audio_format, "mp4a", 4)) {
            /* AAC CodecDelay: the Matroska twin of the MP4 elst
             * media_time.  Rounded to the ms tick grid; the player's
             * existing priming trim (elst_media_time * rate /
             * timescale, timescale 1000) consumes it unchanged. */
            int64_t ms = ((int64_t)trk->codec_delay_ns + 500000) / 1000000;
            if (ms > 0) {
                t->has_elst = 1;
                t->elst_media_time = ms;
                t->elst_seg_duration = t->duration;
            }
        }
        if (trk->kf_n > 0 && t->type == MP4_TRACK_VIDEO) {
            /* video only: audio/sub tracks follow the MP4 convention of
             * NO sync table (= all-sync, which is what their seeking
             * and pacing paths expect) */
            t->sync_samples = malloc((size_t)trk->kf_n * sizeof(uint32_t));
            if (t->sync_samples) {
                memcpy(t->sync_samples, trk->kf,
                       (size_t)trk->kf_n * sizeof(uint32_t));
                t->sync_sample_count = (uint32_t)trk->kf_n;
            }
        }
        /* a keyframe-capable track that never flagged one (some muxers
         * write everything non-key): treat all sync so seeks still work */
        if (t->type == MP4_TRACK_VIDEO && t->sync_sample_count == 0) {
            t->sync_samples = NULL;      /* all-sync per mp4_is_keyframe */
        }
        /* the display-order index -- Matroska blocks
         * carry DISPLAY timestamps in DECODE order, so B-frame video
         * has non-monotonic sample_pts here (GREENFILE: 46% backward
         * steps, b-pyramid x264). Every display-time lookup must go
         * through the sorted index from now on. */
        if (t->type == MP4_TRACK_VIDEO)
            mp4_build_disp_order(t);   /* best-effort; NULL = legacy */
    }

    /* hand the kept tracks over to the mp4_t-shaped demux handle */
    {
        mp4_track_t kept[MKV_MAX_TRACKS];
        int nk = 0;
        for (int i = 0; i < ntrk; i++) {
            if (!trks[i].keep) {
                mp4_track_t *dt = &trks[i].t;
                int gate_visible = (dt->mkv_codec[0] != 0);   
                free(dt->sample_sizes);   free(dt->sample_offsets);
                free(dt->sample_dts);     free(dt->sample_pts);
                free(dt->sample_dts_delta);
                free(dt->sync_samples);   free(dt->codec_config);
                free(trks[i].kf);
                if (gate_visible) {
                    /* undecodable A/V track -- carry METADATA ONLY
                     * into the demux view (all pointers nulled, zero
                     * samples) so the codec gate sees the codec name.
                     * Playback never touches these tracks: the gate
                     * refuses the file before the deep open. */
                    dt->sample_sizes = NULL;   dt->sample_offsets = NULL;
                    dt->sample_dts = NULL;     dt->sample_pts = NULL;
                    dt->sample_dts_delta = NULL; dt->sync_samples = NULL;
                    dt->codec_config = NULL;   dt->codec_config_size = 0;
                    dt->sample_count = 0;
                    kept[nk++] = trks[i].t;
                    memset(&trks[i].t, 0, sizeof(mp4_track_t));
                    continue;
                }
                memset(dt, 0, sizeof *dt);
                continue;
            }
            free(trks[i].kf);
            trks[i].kf = NULL;
            kept[nk++] = trks[i].t;      /* struct copy: pointers move */
            memset(&trks[i].t, 0, sizeof(mp4_track_t));
        }
        if (nk == 0) { free(m); return NULL; }
        m->demux = mp4_from_tracks(data, size, kept, nk);
        if (!m->demux) { free(m); return NULL; }
    }
    return m;
}

void mkv_close(mkv_t *m)
{
    if (!m) return;
    /* NOTE: m->demux is deliberately NOT touched -- the player's normal
     * mp4_close() path owns the sample tables from mp4_from_tracks on. */
    free(m);
}

/* ---- the header-only codec probe ---------------------------
 * The pre-window codec gate (the Explorer-open refusal path) used to run
 * the FULL mkv_open: two whole-file cluster walks just to read two codec
 * ID strings.  On the 377MB field file that was ~925ms BEFORE the window
 * existed ("opening an MKV takes a long time because of how large the
 * file is").  The probe walks the Segment header ONLY -- EBML head,
 * Segment, its children up to and including Tracks (attachments and
 * other big elements are skipped by element SIZE without touching their
 * bytes; the walk stops the moment Tracks ends, so clusters are never
 * entered) -- and returns the first video + first audio track in the
 * exact mp4_track_t shape the gate's existing checks read, with real
 * CodecPrivate copies (the AAC config-less refusal needs config
 * presence).  Anything unparseable returns 0: the caller then falls
 * through to the deep open's own error reporting, exactly like a
 * mkv_open() NULL did -- the probe NEVER refuses on its own. */
int mkv_probe_header(const uint8_t *data, size_t size, mkv_probe_t *out)
{
    if (!data || !out || size < 16) return 0;
    memset(out, 0, sizeof *out);

    int lid = 0;
    uint64_t head = mkv_vint(data, size, &lid, 1, NULL);
    if (lid != 4 || head != ID_EBML) return 0;

    /* top-level walk to the first Segment (same shape as mkv_open) */
    size_t seg_pos = 0, seg_end = size, pos = 0;
    while (pos < size) {
        mkv_elem_t e;
        if (mkv_elem(data, size, &pos, &e)) break;
        if (e.id == ID_SEGMENT) {
            seg_pos = e.pos;
            seg_end = e.end;
            break;
        }
        pos = e.end;
    }
    if (seg_pos == 0) return 0;

    /* Segment children until Tracks is seen: Info/Attachments/Chapters
     * are skipped by size (their bytes are never touched); the walk
     * stops at Tracks' end -- everything after it in a well-formed file
     * is cluster data. */
    mkv_track_t trks[MKV_MAX_TRACKS];
    memset(trks, 0, sizeof trks);
    int ntrk = 0, saw_tracks = 0;
    pos = seg_pos;
    while (pos < seg_end) {
        mkv_elem_t e;
        if (mkv_elem(data, seg_end, &pos, &e)) break;
        if (e.id == ID_TRACKS) {
            size_t p2 = e.pos;
            while (p2 < e.end && ntrk < MKV_MAX_TRACKS) {
                mkv_elem_t d;
                if (mkv_elem(data, e.end, &p2, &d)) break;
                if (d.id == ID_TRACKENTRY) {
                    mkv_parse_trackentry(data, d.pos, d.end, &trks[ntrk]);
                    ntrk++;
                }
                p2 = d.end;
            }
            saw_tracks = 1;
            break;
        }
        pos = e.end;
    }
    if (!saw_tracks) {
        /* no Tracks before the walk gave up: undeterminable -- caller
         * falls back to the deep open (same as mkv_open == NULL) */
        for (int i = 0; i < ntrk; i++)
            free(trks[i].t.codec_config);
        return 0;
    }

    /* first video + first audio with SOMETHING to say (a codec ID or a
     * mapped fourcc).  A video/audio track with neither (no CodecID
     * element at all) is treated as absent -- parity with the deep
     * open, which drops those tracks from the demux view entirely and
     * let the file open audio-only. */
    for (int i = 0; i < ntrk; i++) {
        mp4_track_t *t = &trks[i].t;
        int known = t->codec_fourcc[0] || t->audio_format[0];
        int named = t->mkv_codec[0] != 0;
        if (t->type == MP4_TRACK_VIDEO && !out->has_video
            && (known || named)) {
            out->video = *t;              /* config ownership moves */
            memset(t, 0, sizeof *t);
            out->has_video = 1;
        } else if (t->type == MP4_TRACK_AUDIO && !out->has_audio
                   && (known || named)) {
            out->audio = *t;
            memset(t, 0, sizeof *t);
            out->has_audio = 1;
        } else {
            free(t->codec_config);       /* not taken: owned here */
            t->codec_config = NULL;
        }
    }
    return 1;
}

void mkv_probe_free(mkv_probe_t *p)
{
    if (!p) return;
    free(p->video.codec_config);  p->video.codec_config = NULL;
    free(p->audio.codec_config);  p->audio.codec_config = NULL;
}

mp4_t *mkv_demux_handle(mkv_t *m) { return m ? m->demux : NULL; }
const char *mkv_title(const mkv_t *m) { return m ? m->title : ""; }

/* attached files (font attachments). The data view stays
 * valid for the lifetime of the caller-owned file buffer. */
int mkv_attachment_count(const mkv_t *m)
{
    return m ? m->n_att : 0;
}
const char *mkv_attachment_name(const mkv_t *m, int i)
{
    return (m && i >= 0 && i < m->n_att) ? m->att[i].name : "";
}
const char *mkv_attachment_mime(const mkv_t *m, int i)
{
    return (m && i >= 0 && i < m->n_att) ? m->att[i].mime : "";
}
const uint8_t *mkv_attachment_data(const mkv_t *m, int i, size_t *bytes)
{
    if (bytes) *bytes = 0;
    if (!m || i < 0 || i >= m->n_att) return NULL;
    if (bytes) *bytes = m->att[i].bytes;
    return m->att[i].data;
}
const char *mkv_writing_app(const mkv_t *m) { return m ? m->writing_app : ""; }
const char *mkv_muxing_app(const mkv_t *m) { return m ? m->muxing_app : ""; }
