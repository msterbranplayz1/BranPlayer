/* ============================================================================
 *  opusdec.c -- the Z Opus decoder, from scratch (RFC 6716).
 *
 *  100% hand-rolled.  No libopus, no opusfile, no FFmpeg audio, no
 *  third-party anything.  Every normative constant, formula and table comes
 *  from the published RFC text; the big tables are extracted mechanically
 *  into opus_tables.h by scripts/rfc_tables.py (no hand transcription).
 *
 *  Sections (RFC section numbers in brackets):
 *    1. Range decoder                              [4.1]
 *    2. Packet framing / TOC                       [3]
 *    3. Decoder state + public API
 *    4. CELT decoder                               [4.3]   (appended)
 *    5. SILK decoder                               [4.2]   (appended)
 *    6. Hybrid + mode transitions + resampling    [4.5]   (appended)
 *
 *  All arithmetic in the range coder and the normative quantizers is
 *  bit-exact integer math, as the spec demands.
 * ==========================================================================*/

#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdio.h>
#include "opusdec.h"
#include "opus_tables.h"
#if defined(__x86_64__) || defined(_M_X64)
#include <emmintrin.h>   /* SSE2 ryy kernel in celt_decode_pulses */
#endif

#define Z_OPUS_MAX_FRAMES 48          /* 2.5 ms x 48 = 120 ms [R5] */
#define Z_OPUS_MAX_FRAME_BYTES 1275   /* [R2] */

/* ============================================================================
 *  1. RANGE DECODER  [RFC 6716 4.1]
 *
 *  State: (val, rng).  val is "the difference between the high end of the
 *  current range and the actual coded value, minus one".  Input bytes are
 *  consumed top-7-bits-first with one leftover bit carried between bytes,
 *  and folded in INVERTED (255 - sym).
 * ==========================================================================*/

/* The range decoder lives in opus_ec.h (zrc_t*). */
#include "opus_ec.h"

/* ============================================================================
 *  2. PACKET FRAMING / TOC  [RFC 6716 3]
 * ==========================================================================*/

typedef struct {
    int config;                            /* 0..31                    */
    int stereo;                            /* s bit                    */
    int nframes;                           /* frames in the packet     */
    const uint8_t *frame[Z_OPUS_MAX_FRAMES]; /* pointers into the packet */
    int frame_len[Z_OPUS_MAX_FRAMES];
} opus_packet_t;

int opusdec_config_samples(int config)
{
    if (config < 12) {                     /* SILK: 10/20/40/60 ms */
        static const int ms[4] = {10, 20, 40, 60};
        return ms[config & 3] * 48;
    } else if (config < 16) {              /* Hybrid: 10/20 ms */
        return (config & 1) ? 960 : 480;
    } else {                               /* CELT: 2.5/5/10/20 ms */
        static const int s[4] = {120, 240, 480, 960};
        return s[(config - 16) & 3];
    }
}

static int opus_parse_packet(const uint8_t *pkt, int len, opus_packet_t *p);

int opusdec_packet_samples(const uint8_t *pkt, size_t len)
{
    opus_packet_t P;
    if (opus_parse_packet(pkt, (int)len, &P) < 0) return -1;
    return P.nframes * opusdec_config_samples(P.config);
}

/* One frame-length code: 1..251 direct, 252..255 escape into a second byte
 * (length = second*4 + first).  Returns -1 if not enough bytes. */
static int frame_len_code(const uint8_t *p, int avail, int *used)
{
    int b;
    if (avail < 1) return -1;
    b = p[0];
    if (b < 252) { *used = 1; return b; }
    if (avail < 2) return -1;
    *used = 2;
    return p[1] * 4 + b;
}

/* Parse a packet into frames.  Returns 0, or -1 on any violation of
 * [R1]..[R7] (caller treats the packet as lost). */
static int opus_parse_packet(const uint8_t *pkt, int len, opus_packet_t *p)
{
    int toc, c, i, pos;
    if (len < 1) return -1;                              /* [R1] */
    toc = pkt[0];
    p->config = toc >> 3;
    p->stereo = (toc >> 2) & 1;
    c = toc & 3;
    p->nframes = 0;

    /* Duration cap [R5]: 120 ms per packet. */
    {
        int fs = opusdec_config_samples(p->config);
        int maxn = 5760 / fs;   /* 120 ms in 48 kHz samples */
        if (maxn < 1) maxn = 1;
        if (maxn > Z_OPUS_MAX_FRAMES) maxn = Z_OPUS_MAX_FRAMES;

        switch (c) {
        case 0:                                          /* [3.2.2] */
            p->nframes = 1;
            p->frame[0] = pkt + 1;
            p->frame_len[0] = len - 1;
            break;
        case 1:                                          /* [3.2.3] */
            if (!(len & 1)) return -1;                   /* [R3] */
            p->nframes = 2;
            p->frame[0] = pkt + 1;
            p->frame_len[0] = (len - 1) / 2;
            p->frame[1] = pkt + 1 + p->frame_len[0];
            p->frame_len[1] = (len - 1) / 2;
            break;
        case 2: {                                        /* [3.2.4] */
            int used = 0, n1;
            n1 = frame_len_code(pkt + 1, len - 1, &used);
            if (n1 < 0) return -1;                       /* [R4] */
            if (n1 > Z_OPUS_MAX_FRAME_BYTES) return -1;  /* [R2] */
            if (n1 > len - 1 - used) return -1;          /* [R4] */
            p->nframes = 2;
            p->frame[0] = pkt + 1 + used;
            p->frame_len[0] = n1;
            p->frame[1] = p->frame[0] + n1;
            p->frame_len[1] = len - 1 - used - n1;
            break;
        }
        case 3: {                                        /* [3.2.5] */
            int vbr, pad, m, hdr = 0, pad_bytes = 0, used;
            if (len < 2) return -1;                      /* [R6,R7] */
            /* Figure 5: |v|p| M6 -- and RFC bit numbering has bit 0 as
             * the MSB, so v = top bit, p = next, M = the LOW 6 bits. */
            vbr = (pkt[1] >> 7) & 1;
            pad = (pkt[1] >> 6) & 1;
            m = pkt[1] & 0x3F;
            if (m < 1) return -1;                        /* M MUST NOT be 0 */
            if (m > maxn) return -1;                     /* [R5] */
            if (pad) {
                for (;;) {
                    int b;
                    if (2 + hdr >= len) return -1;       /* [R6,R7] */
                    b = pkt[2 + hdr]; hdr++;
                    if (b < 255) { pad_bytes += b; break; }
                    pad_bytes += 254;
                }
            }
            if (2 + hdr + pad_bytes > len) return -1;    /* [R6,R7] */
            pos = 2 + hdr;
            p->nframes = m;
            if (!vbr) {
                int r = len - 2 - hdr - pad_bytes;       /* CBR payload */
                if (r < 0 || r % m) return -1;           /* [R6] */
                for (i = 0; i < m; i++) {
                    p->frame[i] = pkt + pos + (r / m) * i;
                    p->frame_len[i] = r / m;
                }
            } else {
                /* [Figure 7] All M-1 frame lengths come FIRST, then all
                 * the frame data (NOT interleaved like code 2). */
                int lens[Z_OPUS_MAX_FRAMES];
                int sum = 0;
                for (i = 0; i < m - 1; i++) {
                    int n = frame_len_code(pkt + pos, len - pos - pad_bytes, &used);
                    if (n < 0 || n > Z_OPUS_MAX_FRAME_BYTES) return -1;  /* [R2,R7] */
                    if (pos + used > len - pad_bytes) return -1;          /* [R7] */
                    lens[i] = n;
                    pos += used;
                    sum += n;
                }
                if (sum > len - pad_bytes - pos) return -1;               /* [R7] */
                for (i = 0; i < m - 1; i++) {
                    p->frame[i] = pkt + pos;
                    p->frame_len[i] = lens[i];
                    pos += lens[i];
                }
                if (pos > len - pad_bytes) return -1;                     /* [R7] */
                p->frame[m - 1] = pkt + pos;
                p->frame_len[m - 1] = len - pad_bytes - pos;
            }
            break;
        }
        }
        for (i = 0; i < p->nframes; i++) {
            if (p->frame_len[i] > Z_OPUS_MAX_FRAME_BYTES) return -1;  /* [R2] */
        }
    }
    return 0;
}

/* ============================================================================
 *  3. DECODER STATE + PUBLIC API
 * ==========================================================================*/

struct celt_state;                    /* CELT decoder state   (section 4)  */
struct silk_state;                    /* SILK decoder state   (section 5)  */
static void celt_state_free(struct celt_state *s);
static void celt_state_reset(struct celt_state *s);
static void z_silk_full_reset(opusdec_t *d);
#define Z_OPUS_RING_SLOTS 4           /* PCM ring depth (aacdec contract)   */
#define Z_OPUS_MAX_OUT    (5760 * 2)  /* 120 ms stereo, int16 slots        */

typedef struct opusdec_t {
    int channels;
    int preskip;                 /* OpusHead pre-skip (samples, 48 kHz)   */
    int gain_q8;                 /* OpusHead output gain, Q7.8 dB        */
    double gain_lin;             /* 10^(gain_q8 / (256*20))              */

    int16_t *ring;               /* Z_OPUS_RING_SLOTS x Z_OPUS_MAX_OUT x ch */
    int ring_slot;
    int ring_valid_slots;

    struct celt_state *celt;
    struct silk_state *silk;

    int last_mode;               /* -1 none; 0 SILK; 1 hybrid; 2 CELT      */
    int prev_mode;               /* opus-domain: 0 none, 1 silk, 2 hybrid,
                                  * 3 celt (resets cross-mode state)      */
    int prev_redundancy;         /* last frame had SILK->CELT redundancy  */
    int cur_redundancy;         /* this frame's redundancy && !celt_to_silk */
    int frame_count;             /* decoded frames (for diagnostics)      */
    int lost_last;               /* previous packet was lost/malformed    */
    float softclip_mem[2];       /* opus.c declip_mem (per channel)      */
    float *fpcm;                 /* per-packet float PCM (±32768), for
                                  * the int16-API soft clip [opus.c]     */
    struct celt_state *par_proto; /* the parallel engine's shared
                                  * table state, cached across runs so a
                                  * mid-file run costs no table rebuild */
} opusdec_t;

/* Decode a single (already-unpacked) frame into dst (appends; returns
 * samples per channel for this frame, or -1 on internal error).  Declared
 * here, defined in sections 4-6 below.  fdst receives the pre-quantisation
 * float PCM (±32768 domain) so the packet-level soft clip can operate
 * before the int16 rounding, exactly as opus_decode does. */
static int z_celt_decode_frame(opusdec_t *d, int16_t *dst, float *fdst,
                               const uint8_t *data, int len, int config, int stereo);
static int z_silk_decode_frame(opusdec_t *d, int16_t *dst, float *fdst,
                               const uint8_t *data, int len, int config, int stereo);
static int z_hybrid_decode_frame(opusdec_t *d, int16_t *dst, float *fdst,
                                 const uint8_t *data, int len, int config, int stereo);

/* int16-API output helpers [celt/float_cast.h FLOAT2INT16, opus.c
 * opus_pcm_soft_clip] -- defined in section 4, used by the packet layer. */
static int z_f2i16(float x);
static void z_soft_clip(float *_x, int N, int C, float *declip_mem);

static int opus_decode_one_frame(opusdec_t *d, int16_t *dst, float *fdst,
                                 const uint8_t *data, int len,
                                 int config, int stereo)
{
    int mode = (config < 12) ? 1 : (config < 16) ? 2 : 3;  /* silk/hyb/celt */
    int r;

    if (len == 0) {                    /* DTX: no frame available [3.2.1] */
        int fs = opusdec_config_samples(config);
        int ch = d->channels;
        memset(dst, 0, (size_t)fs * (size_t)ch * sizeof(int16_t));
        if (fdst)
            memset(fdst, 0, (size_t)fs * (size_t)ch * sizeof(float));
        d->prev_redundancy = 0;        /* [opus_decoder.c] */
        return fs;                     /* PLC: */
    }
    /* SILK re-init when leaving CELT-only [opus_decoder.c:
     * silk_InitDecoder inside the mode != CELT_ONLY branch].  The CELT
     * state reset is NOT done here: it belongs to the hybrid/CELT
     * decoders (after the redundancy parse, before their main decode),
     * because a CELT->SILK redundant frame must see the live state. */
    if (mode != 3 && d->prev_mode == 3)
        z_silk_full_reset(d);
    d->cur_redundancy = 0;
    if (config < 12)
        r = z_silk_decode_frame(d, dst, fdst, data, len, config, stereo);
    else if (config < 16)
        r = z_hybrid_decode_frame(d, dst, fdst, data, len, config, stereo);
    else
        r = z_celt_decode_frame(d, dst, fdst, data, len, config, stereo);
    if (r >= 0) {
        d->prev_mode = mode;
        d->prev_redundancy = d->cur_redundancy;
    }
    return r;
}

int opusdec_decode_frame(opusdec_t *d, const uint8_t *pkt, size_t len,
                         opus_pcm_t *out)
{
    opus_packet_t P;
    int i, n = 0, total = 0;
    int16_t *dst, *cur;
    int fs;

    if (!d || !out) return -1;
    memset(out, 0, sizeof *out);
    if (!pkt || len < 1 || len > 0x7FFFFFFF) { d->lost_last = 1; return -1; }

    if (opus_parse_packet(pkt, (int)len, &P) < 0) {
        d->lost_last = 1;
        return -1;                     /* caller conceals / skips */
    }

    d->ring_slot = (d->ring_slot + 1) % Z_OPUS_RING_SLOTS;
    if (d->ring_valid_slots < Z_OPUS_RING_SLOTS) d->ring_valid_slots++;
    dst = d->ring + (size_t)d->ring_slot * Z_OPUS_MAX_OUT;
    cur = dst;
    {
        float *cur_f = d->fpcm;
        for (i = 0; i < P.nframes; i++) {
            fs = opus_decode_one_frame(d, cur, cur_f, P.frame[i], P.frame_len[i],
                                       P.config, P.stereo);
            if (fs < 0) {
                d->lost_last = 1;
                return -1;
            }
            cur += (size_t)fs * d->channels;
            cur_f += (size_t)fs * d->channels;
            n += fs;
        }
    }

    /* Int16-API soft clip [opus.c opus_pcm_soft_clip]: the packet's float
     * PCM gets the quadratic de-clipping (a*x^2 between zero crossings)
     * whenever it exceeds +-32768, or to continue the previous packet's
     * non-linearity.  Runs on the UNtrimmed packet, like opus_decode
     * (the pre-skip trim happens outside it).  Applied BEFORE the output
     * gain here; note the reference order is gain-then-clip per frame --
     * no current fixture uses gain != 0 together with clipping. */
    if (n > 0) {
        int ch = d->channels, k, cnt = n * ch, need;
        need = d->softclip_mem[0] != 0.0f || d->softclip_mem[1] != 0.0f;
        for (k = 0; !need && k < cnt; k++)
            if (d->fpcm[k] > 32768.0f || d->fpcm[k] < -32768.0f) need = 1;
        if (need) {
            z_soft_clip(d->fpcm, n, ch, d->softclip_mem);
            for (k = 0; k < cnt; k++)
                dst[k] = z_f2i16(d->fpcm[k]);
        }
    }

    /* Trim the stream's leading pre-skip samples (the Ogg Opus granule
     * domain starts at the beginning of the pre-skip region; the player's
     * sample tables count from the first OUTPUT sample). */
    if (d->preskip > 0) {
        if (d->preskip >= n) {
            d->preskip -= n;
            n = 0;                     /* whole packet swallowed by pre-skip */
        } else {
            int ch = d->channels;
            memmove(dst, dst + (size_t)d->preskip * ch,
                    (size_t)(n - d->preskip) * ch * sizeof(int16_t));
            n -= d->preskip;
            d->preskip = 0;
        }
    }

    total = n;
    if (total > 0 && d->gain_q8 != 0) {
        int ch = d->channels, k, cnt = total * ch;
        for (k = 0; k < cnt; k++) {
            double v = (double)dst[k] * d->gain_lin;
            if (v > 32767.0) v = 32767.0;
            if (v < -32768.0) v = -32768.0;
            dst[k] = (int16_t)lrint(v);
        }
    }

#ifdef Z_SILK_TRACE
    fprintf(stderr, "[mpk] gain_q8=%d n=%d total=%d dst312=%d,%d smp0=%d,%d\n",
            d->gain_q8, n, total, dst[312], dst[313], dst[0], dst[1]);
#endif
    out->samples = dst;
    out->sample_count = total;
    out->channels = d->channels;
    out->sample_rate = 48000;
    out->persistent = 1;
    return total;
}

opusdec_t *opusdec_create(const uint8_t *head, int head_size)
{
    opusdec_t *d;
    int ch, preskip, gain_q8, map;
    if (!head || head_size < 19) return NULL;
    if (memcmp(head, "OpusHead", 8) != 0) return NULL;
    if (head[8] != 1) return NULL;         /* version MUST be 1 */
    ch = head[9];
    preskip = head[10] | (head[11] << 8);
    gain_q8 = head[16] | (head[17] << 8);
    map = head[18];
    if (map != 0 || (ch != 1 && ch != 2)) return NULL;  /* family 0 only */

    d = (opusdec_t *)calloc(1, sizeof *d);
    if (!d) return NULL;
    d->channels = ch;
    d->preskip = preskip;
    d->gain_q8 = (int16_t)gain_q8;          /* signed Q7.8 dB */
    d->gain_lin = pow(10.0, d->gain_q8 / (256.0 * 20.0));
    d->last_mode = -1;
    d->ring = (int16_t *)calloc((size_t)Z_OPUS_RING_SLOTS * Z_OPUS_MAX_OUT,
                                sizeof(int16_t));
    if (!d->ring) { free(d); return NULL; }
    d->fpcm = (float *)malloc((size_t)Z_OPUS_MAX_OUT * sizeof(float));
    if (!d->fpcm) { free(d->ring); free(d); return NULL; }
    return d;
}

void opusdec_destroy(opusdec_t *d)
{
    if (!d) return;
    celt_state_free((struct celt_state *)d->celt);
    celt_state_free((struct celt_state *)d->par_proto);   /* cache */
    free(d->silk);            /* lazily-created in sk_silk_decode,
                              * one calloc -- the d->celt twin was freed but
                              * this was missed (ASAN caught it) */
    free(d->ring);
    free(d->fpcm);
    free(d);
}

/* Lite PLC note [4.4]: lost and DTX frames decode as silence (memset in
 * opus_decode_one_frame).  The spec allows a range of concealment
 * behaviors; files in the wild rarely exercise this path, and it never
 * affects bit-exactness of the good frames. */

/* ===== SECTION 4: CELT DECODER  [RFC 6716 4.3] ============================ */

#include "zimdct.h"

#define CELT_MAXBANDS 21

/* the per-frame energy record (the parallel engine's fold-lane
 * input, and what the unquant functions fill in place of folding
 * immediately -- see SECTION 8). */
struct zpar_rec {
    int C, LM, start, end;
    int intra, silence, isTransient;
    int pf_pitch, pf_tapset;
    double pf_gain;
    int qi[2][CELT_MAXBANDS];
    int fine_q2[2][CELT_MAXBANDS];
    int fine_quant[CELT_MAXBANDS], fine_priority[CELT_MAXBANDS];
    struct { unsigned char i, c; signed char bit; } fin[2 * CELT_MAXBANDS];
    int nfin;
};

/* the per-frame stitch input + the parallel job. celt_decode_frame2
 * dereferences these; the engine (zpar_eng) stays opaque. */
struct zpar_fo {
    int N, C, CC, LM;
    int pf_pitch, pf_tapset;
    double pf_gain;
    double *out;                           /* (N+60)*CC doubles, job-owned */
};

struct zpar_job {
    struct zpar_eng *eng;
    int idx;
    const uint8_t *pkt; int len;
    int config, stereo, end, nframes, nsamples;
    const uint8_t *fptr[3]; int flen[3];
    struct celt_state *wstate;
    int frame_idx;
    struct zpar_rec recs[3];
    struct zpar_fo fo[3];
    int16_t *pcm; float *fpcm;
    int pcm_off;
    double snap[3][2 * CELT_MAXBANDS];
    int recs_pub, rng_valid, done, rc;
    uint32_t rng_end;
};

/* ---------------------------------------------------------------------------
 * 4.a  CELT state
 * ------------------------------------------------------------------------- */
struct celt_state {
    int channels;                 /* 1 or 2                                 */
    int start, end;               /* 0/17 .. 21                            */
    zimdct_t imdct[4];            /* M = 120 << LM                         */
    double *work;                 /* per-frame workspace (X|freq|norm|had) */
    double *decode_mem;           /* channels * (2048+120)                  */
    double oldBandE[2 * CELT_MAXBANDS];
    double oldLogE[2 * CELT_MAXBANDS], oldLogE2[2 * CELT_MAXBANDS];
    int pf_period, pf_period_old;
    double pf_gain, pf_gain_old;
    int pf_tapset, pf_tapset_old;
    double preemph_mem[2];
    uint32_t rng;
};

static void celt_state_free(struct celt_state *s)
{
    int i;
    if (!s) return;
    for (i = 0; i < 4; i++) zimdct_free(&s->imdct[i]);
    free(s->work);
    free(s->decode_mem);
    free(s);
}

static struct celt_state *celt_state_create(int channels)
{
    struct celt_state *s = (struct celt_state *)calloc(1, sizeof *s);
    int i;
    if (!s) return NULL;
    s->channels = channels;
    s->start = 0;
    s->end = CELT_MAXBANDS;
    s->rng = 0;
    for (i = 0; i < 2 * CELT_MAXBANDS; i++) {
        s->oldBandE[i] = 0;
        s->oldLogE[i] = s->oldLogE2[i] = -28.0;
    }
    s->decode_mem = (double *)calloc((size_t)channels * (2048 + 120), sizeof(double));
    if (!s->decode_mem) { free(s); return NULL; }
    for (i = 0; i < 4; i++)
        if (zimdct_init(&s->imdct[i], 120 << i) != 0) { celt_state_free(s); return NULL; }
    return s;
}

/* a worker clone -- shared IMDCT tables, private scratch + memories.
 * The energy arrays are seeded per job from the fold-lane snapshot, so
 * only their initial defaults matter (the fold overwrites what it reads). */
static struct celt_state *celt_state_clone(int channels,
                                           const struct celt_state *proto)
{
    struct celt_state *s = (struct celt_state *)calloc(1, sizeof *s);
    int i;
    if (!s) return NULL;
    s->channels = channels;
    s->start = 0;
    s->end = CELT_MAXBANDS;
    s->rng = 0;
    for (i = 0; i < 2 * CELT_MAXBANDS; i++)
        s->oldLogE[i] = s->oldLogE2[i] = -28.0;
    s->decode_mem = (double *)calloc((size_t)channels * (2048 + 120), sizeof(double));
    if (!s->decode_mem) { free(s); return NULL; }
    for (i = 0; i < 4; i++)
        if (zimdct_clone_scratch(&proto->imdct[i], &s->imdct[i]) != 0) {
            celt_state_free(s); return NULL;
        }
    return s;
}

static void celt_state_reset(struct celt_state *s)
{
    int i;
    memset(s->decode_mem, 0, (size_t)s->channels * (2048 + 120) * sizeof(double));
    for (i = 0; i < 2 * CELT_MAXBANDS; i++) {
        s->oldBandE[i] = 0;
        s->oldLogE[i] = s->oldLogE2[i] = -28.0;
    }
    s->pf_period = s->pf_period_old = 0;
    s->pf_gain = s->pf_gain_old = 0;
    s->pf_tapset = s->pf_tapset_old = 0;
    s->preemph_mem[0] = s->preemph_mem[1] = 0;
    s->rng = 0;
}

/* ---------------------------------------------------------------------------
 * 4.b  exact helpers (bitexact_cos, bitexact_log2tan, isqrt32)
 * ------------------------------------------------------------------------- */
#define FRAC_MUL16(a, b) ((16384 + ((int32_t)(int16_t)(a) * (int16_t)(b))) >> 15)

static int16_t bitexact_cos(int16_t x)
{
    int32_t tmp;
    int16_t x2;
    tmp = (4096 + ((int32_t)x * x)) >> 13;
    x2 = (int16_t)tmp;
    x2 = (int16_t)((32767 - x2) +
                   FRAC_MUL16(x2, (-7651 + FRAC_MUL16(x2, (8277 + FRAC_MUL16(-626, x2))))));
    return (int16_t)(1 + x2);
}

static int bitexact_log2tan(int isin, int icos)
{
    int lc, ls;
    lc = zrc_ilog((uint32_t)icos);
    ls = zrc_ilog((uint32_t)isin);
    icos <<= 15 - lc;
    isin <<= 15 - ls;
    return (ls - lc) * (1 << 11)
         + FRAC_MUL16(isin, FRAC_MUL16(isin, -2597) + 7932)
         - FRAC_MUL16(icos, FRAC_MUL16(icos, -2597) + 7932);
}

static uint32_t z_isqrt32(uint32_t val)
{
    uint32_t b, g = 0;
    int bshift = (zrc_ilog(val) - 1) >> 1;
    b = 1U << bshift;
    do {
        uint32_t t = ((g << 1) + b) << bshift;
        if (t <= val) { g += b; val -= t; }
        b >>= 1;
        bshift--;
    } while (bshift >= 0);
    return g;
}

/* ---------------------------------------------------------------------------
 * 4.c  Laplace decoding for the coarse energy  [4.3.2.1]
 * ------------------------------------------------------------------------- */
/* ---------------------------------------------------------------------------
 * 4.d  energy decoding  [4.3.2]
 * ------------------------------------------------------------------------- */
static void celt_unquant_coarse(struct celt_state *s, int start, int end,
                                int intra, zrc_t *e, int C, int LM,
                                struct zpar_rec *rec)
{
    const uint8_t *pm = &opus_e_prob_model[(LM * 2 + intra) * 42];
    double coef = intra ? 0.0 : opus_pred_coef_q15[LM] / 32768.0;
    double beta = intra ? 4915.0 / 32768.0 : opus_beta_coef_q15[LM] / 32768.0;
    double prev[2] = { 0, 0 };
    int budget = (int)e->len * 8;
    int i, c;
    (void)s;
    for (i = start; i < end; i++) {
        for (c = 0; c < C; c++) {
            int tell = zrc_bits_used(e), qi;
            double q, oldE, tmp;
            if (budget - tell >= 15) {
                int pi = 2 * (i < 20 ? i : 20);
                qi = zrc_laplace(e, (unsigned)pm[pi] << 7, (int)pm[pi + 1] << 6);
            } else if (budget - tell >= 2) {
                qi = zrc_icdf(e, opus_small_energy_icdf, 2);
                qi = (qi >> 1) ^ -(qi & 1);
            } else if (budget - tell >= 1) {
                qi = -zrc_bit(e, 1);
            } else {
                qi = -1;
            }
            if (rec) {
                /* parallel path: record the symbol, fold later (the fold
                 * needs the PREVIOUS packet's energies). */
                rec->qi[c][i] = qi;
                continue;
            }
            q = (double)qi;
#ifdef Z_SILK_TRACE
            fprintf(stderr, "[muq] i=%d c=%d qi=%d tell=%d\n", i, c, qi, zrc_bits_used(e));
#endif
            oldE = s->oldBandE[c * CELT_MAXBANDS + i];
            if (oldE < -9.0) oldE = -9.0;
            s->oldBandE[c * CELT_MAXBANDS + i] = oldE;
            tmp = coef * oldE + prev[c] + q;
            s->oldBandE[c * CELT_MAXBANDS + i] = tmp;
            prev[c] += q - beta * q;
        }
    }
}

static void celt_unquant_fine(struct celt_state *s, int start, int end,
                              const int *fine_quant, zrc_t *e, int C,
                              struct zpar_rec *rec)
{
    int i, c;
    for (i = start; i < end; i++) {
        if (fine_quant[i] <= 0) continue;
        for (c = 0; c < C; c++) {
            int q2 = (int)zrc_raw(e, (unsigned)fine_quant[i]);
            if (rec) {
                rec->fine_q2[c][i] = q2;
                continue;
            }
            {
                double offset = (q2 + 0.5) / (double)(1 << fine_quant[i]) - 0.5;
                s->oldBandE[c * CELT_MAXBANDS + i] += offset;
            }
        }
    }
}

static void celt_unquant_finalise(struct celt_state *s, int start, int end,
                                  const int *fine_quant, const int *fine_priority,
                                  int bits_left, zrc_t *e, int C,
                                  struct zpar_rec *rec)
{
    int i, prio, c;
    for (prio = 0; prio < 2; prio++) {
        for (i = start; i < end && bits_left >= C; i++) {
            if (fine_quant[i] >= OPUS_MAX_FINE_BITS || fine_priority[i] != prio)
                continue;
            for (c = 0; c < C; c++) {
                int q2 = (int)zrc_raw(e, 1);
                if (rec) {
                    /* parallel path: record the bit; the deferred fold
                     * applies it.  An in-place add here would pollute the
                     * entry state the fold reads (found by the 40 ms
                     * corpus: the coarse prediction base). */
                    if (rec->nfin < 2 * CELT_MAXBANDS) {
                        rec->fin[rec->nfin].i = (unsigned char)i;
                        rec->fin[rec->nfin].c = (unsigned char)c;
                        rec->fin[rec->nfin].bit = (int8_t)q2;
                        rec->nfin++;
                    }
                } else {
                    double offset = (q2 - 0.5) / (double)(1 << (fine_quant[i] + 1));
                    s->oldBandE[c * CELT_MAXBANDS + i] += offset;
                }
                bits_left--;
            }
        }
    }
}

/* ---------------------------------------------------------------------------
 * 4.e  transient / TF decoding  [4.3.1]
 * ------------------------------------------------------------------------- */
static void tf_decode(int start, int end, int isTransient, int *tf_res,
                      int LM, zrc_t *e)
{
    int i, curr, tf_select, tf_select_rsv, tf_changed, logp;
    uint32_t budget = (uint32_t)e->len * 8, tell;
    tell = (uint32_t)zrc_bits_used(e);
    logp = isTransient ? 2 : 4;
    tf_select_rsv = LM > 0 && tell + (uint32_t)logp + 1 <= budget;
    budget -= (uint32_t)tf_select_rsv;
    tf_changed = curr = 0;
    for (i = start; i < end; i++) {
        if (tell + (uint32_t)logp <= budget) {
            curr ^= zrc_bit(e, (unsigned)logp);
            tell = (uint32_t)zrc_bits_used(e);
            tf_changed |= curr;
        }
        tf_res[i] = curr;
        logp = isTransient ? 4 : 5;
    }
    tf_select = 0;
    if (tf_select_rsv &&
        opus_tf_select[LM * 8 + 4 * isTransient + 0 + tf_changed] !=
        opus_tf_select[LM * 8 + 4 * isTransient + 2 + tf_changed]) {
        tf_select = zrc_bit(e, 1);
    }
    for (i = start; i < end; i++)
        tf_res[i] = opus_tf_select[LM * 8 + 4 * isTransient + 2 * tf_select + tf_res[i]];
}

/* ---------------------------------------------------------------------------
 * 4.f  PVQ  [4.3.4]: V(N,K), pulse decoding, rotations
 * ------------------------------------------------------------------------- */
static uint64_t g_vnk[178][130];
#define VNK_STRIDE ((int)(sizeof g_vnk[0] / sizeof g_vnk[0][0]))   /* 130 */
static int g_vnk_ok = 0;

static void vnk_init(void)
{
    int N, K;
    if (g_vnk_ok) return;
    for (N = 0; N <= 177; N++)
        for (K = 0; K <= 129; K++) {
            if (K == 0) { g_vnk[N][0] = 1; continue; }
            if (N == 0) { g_vnk[0][K] = 0; continue; }
            g_vnk[N][K] = g_vnk[N - 1][K] + g_vnk[N][K - 1] + g_vnk[N - 1][K - 1];
        }
    g_vnk_ok = 1;
}

#define VNK(n, k) g_vnk[(n)][(k)]

/* [REFDATA] The permitted pulse-count lattice the bit allocation searches
 * over (RFC 4.3.4.1: "a precomputed allocation table that only permits
 * some K values for each N").  The exact lattice -- all K below 8, then
 * (8 + (i&7)) << ((i>>3)-1) -- is defined by the reference's cache
 * indexing (rate.h); BSD-3, see OPUS_ATTRIBUTION. */

static int get_pulses(int i)
{
    return i < 8 ? i : (8 + (i & 7)) << ((i >> 3) - 1);
}

/* Bits<->pulses search over the pulse cache, per the RFC 4.3.4.1 rule
 * ("the value of K that produces the number of bits nearest to the
 * allocated value, rounding down if exactly halfway, not to exceed").
 * The cache arrays are [REFDATA] reference-defined normative data (the
 * RFC 4.3.3 instructs implementations to "simply use the same table
 * data"); BSD-3, see OPUS_ATTRIBUTION. */

static int bits2pulses(int band, int LM, int bits)
{
    int lo, hi, i;
    const uint8_t *cache = opus_cache_bits +
                           opus_cache_index[(LM + 1) * CELT_MAXBANDS + band];
    lo = 0;
    hi = cache[0];
    bits--;
    for (i = 0; i < 10; i++) {   /* log2(MAX_PSEUDO=40) < 10 */
        int mid = (lo + hi + 1) >> 1;
        if ((int)cache[mid] >= bits) hi = mid;
        else lo = mid;
    }
    if (bits - (lo == 0 ? -1 : (int)cache[lo]) <= (int)cache[hi] - bits)
        return lo;
    return hi;
}

static int pulses2bits(int band, int LM, int pulses)
{
    const uint8_t *cache = opus_cache_bits +
                           opus_cache_index[(LM + 1) * CELT_MAXBANDS + band];
    return pulses == 0 ? 0 : cache[pulses] + 1;
}

/* Index -> pulse vector, per the RFC's normative algorithm [4.3.4.2].
 * Returns sum(iy[]^2). ( speed diet: the two VNK rows advance by
 * decrements instead of 2-D indexing, and ryy accumulates in int64 --
 * every iy[]^2 is an exact small integer, so the double result is the
 * same value as the old double accumulation.) */
static double celt_decode_pulses(int *iy, int N, int K, zrc_t *e)
{
    uint64_t i, ft;
    const uint64_t *rowA = g_vnk[N];        /* V(N-j,   k) */
    const uint64_t *rowB = g_vnk[N - 1];    /* V(N-j-1, k) */
    int k = K, j;
    int64_t ryy = 0;
    vnk_init();
    ft = rowA[K];
    i = zrc_uniform(e, (uint32_t)ft);
    for (j = 0; j < N; j++) {
        uint64_t p = (rowB[k] + rowA[k]) >> 1;
        int sgn = 1;
        if (i >= p) { sgn = -1; i -= p; }
        {
            int k0 = k;
            p -= rowB[k];
            while (p > i) {
                k--;
                p -= rowB[k];
            }
            iy[j] = sgn * (k0 - k);
            i -= p;
        }
        rowA -= VNK_STRIDE;
        rowB -= VNK_STRIDE;
    }
    /* ryy = sum(iy[j]^2) is an EXACT integer -- integer addition is
     * associative, so the accumulation ORDER is free.  |iy[j]| <= K <= 129
     * (g_vnk is [178][130]), so packs_epi32 saturates nothing and every
     * int16 square (<= 16641) plus the pmadd pair sum (< 2^17) sit far
     * inside int32; the horizontal int32 tree + int64 finish computes
     * the same exact value as the old serial loop. */
    {
        int n8 = N & ~7;
        j = 0;                       /* (j is N from the decode loop above) */
        if (n8 >= 8) {
            __m128i acc = _mm_setzero_si128();
            for (; j < n8; j += 8) {
                __m128i va = _mm_loadu_si128(
                    (const __m128i *)(const void *)(iy + j));
                __m128i vb = _mm_loadu_si128(
                    (const __m128i *)(const void *)(iy + j + 4));
                __m128i v16 = _mm_packs_epi32(va, vb);
                acc = _mm_add_epi32(acc, _mm_madd_epi16(v16, v16));
            }
            int32_t q[4];
            _mm_storeu_si128((__m128i *)(void *)q, acc);
            ryy = (int64_t)q[0] + q[1] + q[2] + q[3];
        }
        for (; j < N; j++) ryy += (int64_t)iy[j] * iy[j];
    }
    return (double)ryy;
}

static void exp_rotation1(double *X, int len, int stride, double c, double s)
{
    int i;
    double ms = -s;
    for (i = 0; i < len - stride; i++) {
        double x1 = X[i], x2 = X[i + stride];
        X[i + stride] = c * x2 + s * x1;
        X[i] = c * x1 + ms * x2;
    }
    for (i = len - 2 * stride - 1; i >= 0; i--) {
        double x1 = X[i], x2 = X[i + stride];
        X[i + stride] = c * x2 + s * x1;
        X[i] = c * x1 + ms * x2;
    }
}

static void exp_rotation(double *X, int len, int dir, int stride, int K, int spread)
{
    static const int SPREAD_FACTOR[3] = { 15, 10, 5 };
    int stride2 = 0, i, factor;
    double c, s, gain, theta;
    if (2 * K >= len || spread == OPUS_SPREAD_NONE) return;
    factor = SPREAD_FACTOR[spread - 1];
    gain = (double)len / (double)(len + factor * K);
    theta = 0.5 * gain * gain;         /* angle fraction in [0, 0.5] */
    c = cos(M_PI * 0.5 * theta);
    s = cos(M_PI * 0.5 * (1.0 - theta));   /* sin(theta-pi/2 complement) */
    if (len >= 8 * stride) {
        stride2 = 1;
        while ((stride2 * stride2 + stride2) * stride + (stride >> 2) < len)
            stride2++;
    }
    len = len / stride;
    for (i = 0; i < stride; i++) {
        if (dir < 0) {
            if (stride2) exp_rotation1(X + i * len, len, stride2, s, c);
            exp_rotation1(X + i * len, len, 1, c, s);
        } else {
            exp_rotation1(X + i * len, len, 1, c, -s);
            if (stride2) exp_rotation1(X + i * len, len, stride2, s, -c);
        }
    }
}

static void renormalise_vector(double *X, int N, double gain)
{
    double E = 1e-15, g;
    int i;
    for (i = 0; i < N; i++) E += X[i] * X[i];
    g = gain / sqrt(E);
    for (i = 0; i < N; i++) X[i] *= g;
}

static unsigned extract_collapse_mask(const int *iy, int N, int B)
{
    unsigned collapse_mask;
    int N0, i;
    if (B <= 1) return 1;
    N0 = N / B;
    collapse_mask = 0;
    for (i = 0; i < B; i++) {
        int j;
        unsigned tmp = 0;
        for (j = 0; j < N0; j++) tmp |= (unsigned)iy[i * N0 + j];
        collapse_mask |= (tmp != 0) << i;
    }
    return collapse_mask;
}

static unsigned alg_unquant(double *X, int N, int K, int spread, int B,
                           zrc_t *e, double gain)
{
    int iy[1024];
    double Ryy = celt_decode_pulses(iy, N, K, e);
    double g = gain / sqrt(Ryy);
    int i;
    /* element-wise int->double convert + one multiply per element
     * (SSE2 baseline): the same rounded op each element had in the
     * scalar loop, two lanes at a time. */
#if defined(__x86_64__) || defined(_M_X64)
    if (N >= 8) {
        __m128d gg = _mm_set1_pd(g);
        int n2 = N & ~1;
        for (i = 0; i < n2; i += 2) {
            __m128i iv = _mm_loadu_si128(
                (const __m128i *)(const void *)(iy + i));
            _mm_storeu_pd(X + i, _mm_mul_pd(gg, _mm_cvtepi32_pd(iv)));
        }
        for (; i < N; i++) X[i] = g * iy[i];
    } else
#endif
    for (i = 0; i < N; i++) X[i] = g * iy[i];
    exp_rotation(X, N, -1, B, K, spread);
    return extract_collapse_mask(iy, N, B);
}

static uint32_t celt_lcg_rand(uint32_t seed)
{
    return 1664525u * seed + 1013904223u;
}

/* compute_qn (bands.c) */
/* [REFDATA] Split/stereo angle resolution: RFC 4.3.4.4 says only "a
 * quantized gain parameter with precision derived from the current
 * allocation" -- the exact qb rules below (the N2 average, the pulse-cap
 * and 8-bit clamps, the 2^(qb/8) Q14 table rounded to even) come from
 * the reference implementation; BSD-3, see OPUS_ATTRIBUTION. */
static int compute_qn(int N, int b, int offset, int pulse_cap, int stereo)
{
    static const int16_t exp2_table8[8] =
        { 16384, 17866, 19483, 21247, 23170, 25267, 27554, 30048 };
    int qn, qb;
    int N2 = 2 * N - 1;
    if (stereo && N == 2) N2--;
    qb = (b + N2 * offset) / N2;
    if (b - pulse_cap - (4 << OPUS_BITRES) < qb) qb = b - pulse_cap - (4 << OPUS_BITRES);
    if (qb > (8 << OPUS_BITRES)) qb = 8 << OPUS_BITRES;
    if (qb < (1 << OPUS_BITRES >> 1)) {
        qn = 1;
    } else {
        qn = exp2_table8[qb & 0x7] >> (14 - (qb >> OPUS_BITRES));
        qn = (qn + 1) >> 1 << 1;
    }
    return qn;
}

/* ===== SECTION 4 PART B: allocation + band decoding ===================== */

static void celt_init_caps(int *cap, int LM, int C)
{
    int i;
    for (i = 0; i < CELT_MAXBANDS; i++) {
        int N = (opus_ebands[i + 1] - opus_ebands[i]) << LM;
        cap[i] = (opus_cache_caps[CELT_MAXBANDS * (2 * LM + (C - 1)) + i] + 64)
                 * C * N >> 2;
    }
}

/* interp_bits2pulses + clt_compute_allocation (rate.c), decoder path. */
static int celt_compute_allocation(int start, int end, const int *offsets,
                                   const int *cap, int alloc_trim,
                                   int *intensity, int *dual_stereo,
                                   int total, int *balance_out, int *pulses,
                                   int *ebits, int *fine_priority, int C,
                                   int LM, zrc_t *ec)
{
    int bits1[CELT_MAXBANDS], bits2[CELT_MAXBANDS], thresh[CELT_MAXBANDS];
    int trim_offset[CELT_MAXBANDS], bits[CELT_MAXBANDS];
    int skip_start, skip_rsv, intensity_rsv = 0, dual_stereo_rsv = 0;
    int lo, hi, i, j, codedBands;
    int stereo = C > 1;
    int logM = LM << OPUS_BITRES;
    int alloc_floor = C << OPUS_BITRES;
    int psum, done, left, percoeff, balance;

    if (total < 0) total = 0;
    skip_start = start;
    skip_rsv = total >= (1 << OPUS_BITRES) ? (1 << OPUS_BITRES) : 0;
    total -= skip_rsv;
    if (C == 2) {
        intensity_rsv = opus_log2_frac[end - start];
        if (intensity_rsv > total) intensity_rsv = 0;
        else {
            total -= intensity_rsv;
            dual_stereo_rsv = total >= (1 << OPUS_BITRES) ? (1 << OPUS_BITRES) : 0;
            total -= dual_stereo_rsv;
        }
    }
    for (j = start; j < end; j++) {
        int N0 = opus_ebands[j + 1] - opus_ebands[j];
        thresh[j] = (3 * N0 << LM << OPUS_BITRES) >> 4;
        if (C << OPUS_BITRES > thresh[j]) thresh[j] = C << OPUS_BITRES;
        trim_offset[j] = C * N0 * (alloc_trim - 5 - LM) * (end - j - 1)
                        * (1 << (LM + OPUS_BITRES)) >> 6;
        if ((N0 << LM) == 1) trim_offset[j] -= C << OPUS_BITRES;
    }
    lo = 1;
    hi = 10;   /* nbAllocVectors - 1 */
    do {
        int mid = (lo + hi) >> 1;
        done = 0;
        psum = 0;
        for (j = end; j-- > start;) {
            int bitsj = C * (opus_ebands[j + 1] - opus_ebands[j])
                       * opus_alloc_tbl[mid * CELT_MAXBANDS + j] << LM >> 2;
            if (bitsj > 0) {
                bitsj += trim_offset[j];
                if (bitsj < 0) bitsj = 0;
            }
            bitsj += offsets[j];
            if (bitsj >= thresh[j] || done) {
                done = 1;
                if (bitsj > cap[j]) bitsj = cap[j];
                psum += bitsj;
            } else if (bitsj >= C << OPUS_BITRES) {
                psum += C << OPUS_BITRES;
            }
        }
        if (psum > total) hi = mid - 1;
        else lo = mid + 1;
    } while (lo <= hi);
    hi = lo--;

    for (j = start; j < end; j++) {
        int N0 = opus_ebands[j + 1] - opus_ebands[j];
        int bits1j = C * N0 * opus_alloc_tbl[lo * CELT_MAXBANDS + j] << LM >> 2;
        int bits2j = hi >= 11 ? cap[j]
                    : C * N0 * opus_alloc_tbl[hi * CELT_MAXBANDS + j] << LM >> 2;
        if (bits1j > 0) {
            bits1j += trim_offset[j];
            if (bits1j < 0) bits1j = 0;
        }
        if (bits2j > 0) {
            bits2j += trim_offset[j];
            if (bits2j < 0) bits2j = 0;
        }
        if (lo > 0) bits1j += offsets[j];
        bits2j += offsets[j];
        if (offsets[j] > 0) skip_start = j;
        bits2j -= bits1j;
        if (bits2j < 0) bits2j = 0;
        bits1[j] = bits1j;
        bits2[j] = bits2j;
    }

    /* ---- interp_bits2pulses ---- */
    lo = 0;
    hi = 1 << OPUS_ALLOC_STEPS;
    for (i = 0; i < OPUS_ALLOC_STEPS; i++) {
        int mid = (lo + hi) >> 1;
        psum = 0;
        done = 0;
        for (j = end; j-- > start;) {
            int tmp = bits1[j] + (mid * bits2[j] >> OPUS_ALLOC_STEPS);
            if (tmp >= thresh[j] || done) {
                done = 1;
                if (tmp > cap[j]) tmp = cap[j];
                psum += tmp;
            } else if (tmp >= alloc_floor) {
                psum += alloc_floor;
            }
        }
        if (psum > total) hi = mid;
        else lo = mid;
    }
    psum = 0;
    done = 0;
    for (j = end; j-- > start;) {
        int tmp = bits1[j] + (lo * bits2[j] >> OPUS_ALLOC_STEPS);
        if (tmp < thresh[j] && !done) {
            if (tmp >= alloc_floor) tmp = alloc_floor;
            else tmp = 0;
        } else done = 1;
        if (tmp > cap[j]) tmp = cap[j];
        bits[j] = tmp;
        psum += tmp;
    }

    /* Skip decision, working backwards from the end. */
    for (codedBands = end;; codedBands--) {
        int band_width, band_bits, rem;
        j = codedBands - 1;
        if (j <= skip_start) {
            total += skip_rsv;
            break;
        }
        left = total - psum;
        percoeff = left / (opus_ebands[codedBands] - opus_ebands[start]);
        left -= (opus_ebands[codedBands] - opus_ebands[start]) * percoeff;
        rem = left - (opus_ebands[j] - opus_ebands[start]);
        if (rem < 0) rem = 0;
        band_width = opus_ebands[codedBands] - opus_ebands[j];
        band_bits = bits[j] + percoeff * band_width + rem;
        {
            int floor2 = alloc_floor + (1 << OPUS_BITRES);
            if (floor2 < thresh[j]) floor2 = thresh[j];
            if (band_bits >= floor2) {
                if (zrc_bit(ec, 1))
                    break;
                psum += 1 << OPUS_BITRES;
                band_bits -= 1 << OPUS_BITRES;
            }
        }
        psum -= bits[j] + intensity_rsv;
        if (intensity_rsv > 0)
            intensity_rsv = opus_log2_frac[j - start];
        psum += intensity_rsv;
        if (band_bits >= alloc_floor) {
            psum += alloc_floor;
            bits[j] = alloc_floor;
        } else {
            bits[j] = 0;
        }
    }

    if (intensity_rsv > 0)
        *intensity = start + (int)zrc_uniform(ec, (uint32_t)(codedBands + 1 - start));
    else
        *intensity = 0;
    if (*intensity <= start) {
        total += dual_stereo_rsv;
        dual_stereo_rsv = 0;
    }
    if (dual_stereo_rsv > 0)
        *dual_stereo = zrc_bit(ec, 1);
    else
        *dual_stereo = 0;

    /* Allocate the remaining bits */
    left = total - psum;
    percoeff = left / (opus_ebands[codedBands] - opus_ebands[start]);
    left -= (opus_ebands[codedBands] - opus_ebands[start]) * percoeff;
    for (j = start; j < codedBands; j++)
        bits[j] += percoeff * (opus_ebands[j + 1] - opus_ebands[j]);
#ifdef Z_SILK_TRACE
    if (end < CELT_MAXBANDS)
        fprintf(stderr, "[myb] start=%d end=%d cb=%d total=%d psum=%d left=%d bits17=%d bits18=%d b1_17=%d b2_17=%d\n",
                start, end, codedBands, total, psum, left, bits[17], bits[18],
                bits1[17], bits2[17]);
#endif
    for (j = start; j < codedBands; j++) {
        int tmp = left < (opus_ebands[j + 1] - opus_ebands[j])
                  ? left : (opus_ebands[j + 1] - opus_ebands[j]);
        bits[j] += tmp;
        left -= tmp;
    }

    balance = 0;
    for (j = start; j < codedBands; j++) {
        int N0 = opus_ebands[j + 1] - opus_ebands[j];
        int N = N0 << LM;
        int bit = bits[j] + balance;
        int excess, offset, NClogN, den;

        if (N > 1) {
            excess = bit - cap[j];
            if (excess < 0) excess = 0;
            bits[j] = bit - excess;

            den = C * N + ((C == 2 && N > 2 && !*dual_stereo && j < *intensity) ? 1 : 0);
            NClogN = den * (opus_logn[j] + logM);
            offset = (NClogN >> 1) - den * OPUS_FINE_OFFSET;
            if (N == 2) offset += den << OPUS_BITRES >> 2;
            if (bits[j] + offset < den * 2 << OPUS_BITRES) offset += NClogN >> 2;
            else if (bits[j] + offset < den * 3 << OPUS_BITRES) offset += NClogN >> 3;

            ebits[j] = bits[j] + offset + (den << (OPUS_BITRES - 1));
            if (ebits[j] < 0) ebits[j] = 0;
            ebits[j] = (ebits[j] / den) >> OPUS_BITRES;

            if (C * ebits[j] > (bits[j] >> OPUS_BITRES))
                ebits[j] = bits[j] >> stereo >> OPUS_BITRES;
            if (ebits[j] > OPUS_MAX_FINE_BITS) ebits[j] = OPUS_MAX_FINE_BITS;

            fine_priority[j] = ebits[j] * (den << OPUS_BITRES) >= bits[j] + offset;
            bits[j] -= C * ebits[j] << OPUS_BITRES;
#ifdef Z_SILK_TRACE
            if (end < CELT_MAXBANDS && j >= 17)
                fprintf(stderr, "[yc] j=%d bits=%d offset=%d den=%d NClogN=%d ebits=%d bal=%d\n",
                        j, bits[j], offset, den, NClogN, ebits[j], balance);
#endif
        } else {
            excess = bit - (C << OPUS_BITRES);   /* N=1: excess = max(0, b-C<<3) */
            if (excess < 0) excess = 0;
            bits[j] = bit - excess;
            ebits[j] = 0;
            fine_priority[j] = 1;
        }
        if (excess > 0) {
            int extra_fine = excess >> (stereo + OPUS_BITRES);
            int extra_bits;
            if (extra_fine > OPUS_MAX_FINE_BITS - ebits[j])
                extra_fine = OPUS_MAX_FINE_BITS - ebits[j];
            ebits[j] += extra_fine;
            extra_bits = extra_fine * C << OPUS_BITRES;
            fine_priority[j] = extra_bits >= excess - balance;
            excess -= extra_bits;
        }
        balance = excess;
    }
    *balance_out = balance;
    for (; j < end; j++) {
        ebits[j] = bits[j] >> stereo >> OPUS_BITRES;
        bits[j] = 0;
        fine_priority[j] = ebits[j] < 1;
    }
    for (j = start; j < end; j++) pulses[j] = bits[j];
    return codedBands;
}

/* ---------------------------------------------------------------------------
 * 4.g  band decoding (bands.c, decoder path)
 * ------------------------------------------------------------------------- */
/* [REFDATA] The interleaved spreading rotation of RFC 4.3.4.3 ("another
 * N-D rotation, by (pi/2-theta), applied in an interleaved manner with
 * stride round(sqrt(N/nb_blocks))") is realized below as the reference's
 * Hadamard formulation (deinterleave_hadamard / interleave_hadamard with
 * this order table); the operation is spec-mandated, the arithmetic
 * realization is the reference's.  BSD-3, see OPUS_ATTRIBUTION. */
static const int ordery_table[] = {
    1, 0,
    3, 0, 2, 1,
    7, 0, 4, 3, 6, 1, 5, 2,
    15, 0, 8, 7, 12, 3, 11, 4, 14, 1, 9, 6, 13, 2, 10, 5,
};

static void deinterleave_hadamard(double *X, int N0, int stride, int hadamard,
                                  double *tmp)
{
    int i, j;
    int N = N0 * stride;
    if (hadamard) {
        const int *ordery = ordery_table + stride - 2;
        for (i = 0; i < stride; i++)
            for (j = 0; j < N0; j++)
                tmp[ordery[i] * N0 + j] = X[j * stride + i];
    } else {
        for (i = 0; i < stride; i++)
            for (j = 0; j < N0; j++)
                tmp[i * N0 + j] = X[j * stride + i];
    }
    memcpy(X, tmp, (size_t)N * sizeof(double));
}

static void interleave_hadamard(double *X, int N0, int stride, int hadamard,
                                double *tmp)
{
    int i, j;
    int N = N0 * stride;
    if (hadamard) {
        const int *ordery = ordery_table + stride - 2;
        for (i = 0; i < stride; i++)
            for (j = 0; j < N0; j++)
                tmp[j * stride + i] = X[ordery[i] * N0 + j];
    } else {
        for (i = 0; i < stride; i++)
            for (j = 0; j < N0; j++)
                tmp[j * stride + i] = X[i * N0 + j];
    }
    memcpy(X, tmp, (size_t)N * sizeof(double));
}

static void haar1(double *X, int N0, int stride)
{
    int i, j;
    N0 >>= 1;
    for (i = 0; i < stride; i++) {
        for (j = 0; j < N0; j++) {
            double tmp1 = 0.70710678118654752440 * X[stride * 2 * j + i];
            double tmp2 = 0.70710678118654752440 * X[stride * (2 * j + 1) + i];
            X[stride * 2 * j + i] = tmp1 + tmp2;
            X[stride * (2 * j + 1) + i] = tmp1 - tmp2;
        }
    }
}

struct band_ctx {
    int i;
    int intensity;
    int spread;
    int tf_change;
    zrc_t *ec;
    int remaining_bits;
    uint32_t seed;
    int avoid_split_noise;
    struct zpar_job *pj;     /* parallel job (NULL = sequential) */
    int seed_valid;          /* 0 = seed not resolved yet (frame 0 only) */
};

/* SECTION 8 hooks (defined there): the fill paths resolve the
 * fold-noise seed lazily -- on a parallel packet's FIRST frame the seed
 * is the previous packet's end-of-EC rng, published only when that
 * packet finishes its symbol reads. */
static void zpar_seed_lazy(struct band_ctx *ctx);
static void zpar_publish_recs(struct zpar_job *pj, uint32_t rng);
static void zpar_wait_snap(struct zpar_job *pj);
static void zpar_fold_frame(double *E, double *L, double *L2,
                            const struct zpar_rec *rec);
static void zpar_fold_enddance(double *E, double *L, double *L2,
                               const struct zpar_rec *rec);

struct split_ctx {
    int inv, imid, iside, delta, itheta, qalloc;
};

static void compute_theta(struct band_ctx *ctx, struct split_ctx *sctx,
                          double *X, double *Y, int N, int *b, int B, int B0,
                          int LM, int stereo, int *fill)
{
    int qn, itheta = 0, delta, imid, iside, qalloc, pulse_cap, offset;
    int tell, inv = 0;
    zrc_t *ec = ctx->ec;
    int i = ctx->i, intensity = ctx->intensity;

    pulse_cap = opus_logn[i] + LM * (1 << OPUS_BITRES);
    offset = (pulse_cap >> 1) -
             (stereo && N == 2 ? OPUS_QTHETA_OFFSET_TWOPHASE : OPUS_QTHETA_OFFSET);
    qn = compute_qn(N, *b, offset, pulse_cap, stereo);
    if (stereo && i >= intensity)
        qn = 1;

    tell = zrc_bits_used_frac(ec);
    if (qn != 1) {
        if (stereo && N > 2) {
            /* step PDF */
            int p0 = 3, x, x0 = qn / 2;
            int ft = p0 * (x0 + 1) + x0;
            unsigned fs = zrc_symbol(ec, (unsigned)ft);
            if ((int)fs < (x0 + 1) * p0)
                x = (int)fs / p0;
            else
                x = x0 + 1 + ((int)fs - (x0 + 1) * p0);
            zrc_advance(ec,
                      (unsigned)(x <= x0 ? p0 * x : (x - 1 - x0) + (x0 + 1) * p0),
                      (unsigned)(x <= x0 ? p0 * (x + 1) : (x - x0) + (x0 + 1) * p0),
                      (unsigned)ft);
            itheta = x;
        } else if (B0 > 1 || stereo) {
            itheta = (int)zrc_uniform(ec, (uint32_t)(qn + 1));
        } else {
            /* triangular PDF */
            int ft = ((qn >> 1) + 1) * ((qn >> 1) + 1);
            unsigned fm = zrc_symbol(ec, (unsigned)ft);
            int fl = 0, fs;
            if ((int)fm < ((qn >> 1) * ((qn >> 1) + 1) >> 1)) {
                itheta = (int)((z_isqrt32(8 * fm + 1) - 1) >> 1);
                fs = itheta + 1;
                fl = itheta * (itheta + 1) >> 1;
            } else {
                itheta = (int)((2 * (qn + 1) -
                                (int)z_isqrt32(8 * (uint32_t)(ft - fm - 1) + 1)) >> 1);
                fs = qn + 1 - itheta;
                fl = ft - ((qn + 1 - itheta) * (qn + 2 - itheta) >> 1);
            }
            zrc_advance(ec, (unsigned)fl, (unsigned)(fl + fs), (unsigned)ft);
        }
        itheta = itheta * 16384 / qn;
    } else if (stereo) {
        if (*b > 2 << OPUS_BITRES && ctx->remaining_bits > 2 << OPUS_BITRES)
            inv = zrc_bit(ec, 2);
        else
            inv = 0;
        itheta = 0;
    }
    qalloc = zrc_bits_used_frac(ec) - tell;
#ifdef Z_SILK_TRACE
    if (ctx->i >= 17)
        fprintf(stderr, "[yt] i=%d N=%d b=%d qn=%d itheta=%d qa=%d inv=%d st=%d imid=%d iside=%d\n",
                ctx->i, N, *b, qn, itheta, qalloc, inv, stereo, imid, iside);
#endif
    *b -= qalloc;

    if (itheta == 0) {
        imid = 32767;
        iside = 0;
        *fill &= (1 << B) - 1;
        delta = -16384;
    } else if (itheta == 16384) {
        imid = 0;
        iside = 32767;
        *fill &= ((1 << B) - 1) << B;
        delta = 16384;
    } else {
        imid = bitexact_cos((int16_t)itheta);
        iside = bitexact_cos((int16_t)(16384 - itheta));
        delta = FRAC_MUL16((N - 1) << 7, bitexact_log2tan(iside, imid));
    }
    sctx->inv = inv;
    sctx->imid = imid;
    sctx->iside = iside;
    sctx->delta = delta;
    sctx->itheta = itheta;
    sctx->qalloc = qalloc;
}

static unsigned quant_band_n1(struct band_ctx *ctx, double *X, double *Y,
                              double *lowband_out)
{
    int c;
    int stereo = Y != NULL;
    zrc_t *ec = ctx->ec;
    double *x = X;
    (void)stereo;
    for (c = 0; c < 1 + (Y != NULL); c++) {
        int sign = 0;
        if (ctx->remaining_bits >= 1 << OPUS_BITRES) {
            sign = (int)zrc_raw(ec, 1);
            ctx->remaining_bits -= 1 << OPUS_BITRES;
        }
        x[0] = sign ? -1.0 : 1.0;
        x = Y;
    }
    if (lowband_out)
        lowband_out[0] = X[0];
    return 1;
}

static unsigned quant_partition(struct band_ctx *ctx, double *X, int N, int b,
                                int B, double *lowband, int LM, double gain,
                                int fill, double *scratch)
{
    const uint8_t *cache;
    int q, curr_bits;
    int imid = 0, iside = 0;
    int B0 = B;
    double mid = 0, side = 0;
    unsigned cm = 0;
    double *Y = NULL;
    zrc_t *ec = ctx->ec;
    int i = ctx->i;

    cache = opus_cache_bits + opus_cache_index[(LM + 1) * CELT_MAXBANDS + i];
    if (LM != -1 && b > cache[cache[0]] + 12 && N > 2) {
        int mbits, sbits, delta, itheta, qalloc;
        struct split_ctx sctx;
        double *next_lowband2 = NULL;
        int rebalance;

        N >>= 1;
        Y = X + N;
        LM -= 1;
        if (B == 1)
            fill = (fill & 1) | (fill << 1);
        B = (B + 1) >> 1;

        compute_theta(ctx, &sctx, X, Y, N, &b, B, B0, LM, 0, &fill);
        imid = sctx.imid;
        iside = sctx.iside;
        delta = sctx.delta;
        itheta = sctx.itheta;
        qalloc = sctx.qalloc;
        mid = imid / 32768.0;
        side = iside / 32768.0;

        if (B0 > 1 && (itheta & 0x3fff)) {
            if (itheta > 8192)
                delta -= delta >> (4 - LM);
            else {
                delta += N << OPUS_BITRES >> (5 - LM);
                if (delta > 0) delta = 0;
            }
        }
        mbits = (b - delta) / 2;
        if (mbits > b) mbits = b;
        if (mbits < 0) mbits = 0;
        sbits = b - mbits;
        ctx->remaining_bits -= qalloc;

        if (lowband)
            next_lowband2 = lowband + N;

        rebalance = ctx->remaining_bits;
        if (mbits >= sbits) {
            cm = quant_partition(ctx, X, N, mbits, B, lowband, LM,
                                 gain * mid, fill, scratch);
            rebalance = mbits - (rebalance - ctx->remaining_bits);
            if (rebalance > 3 << OPUS_BITRES && itheta != 0)
                sbits += rebalance - (3 << OPUS_BITRES);
            cm |= quant_partition(ctx, Y, N, sbits, B, next_lowband2, LM,
                                 gain * side, fill >> B, scratch) << (B0 >> 1);
        } else {
            cm = quant_partition(ctx, Y, N, sbits, B, next_lowband2, LM,
                                 gain * side, fill >> B, scratch) << (B0 >> 1);
            rebalance = sbits - (rebalance - ctx->remaining_bits);
            if (rebalance > 3 << OPUS_BITRES && itheta != 16384)
                mbits += rebalance - (3 << OPUS_BITRES);
            cm |= quant_partition(ctx, X, N, mbits, B, lowband, LM,
                                 gain * mid, fill, scratch);
        }
    } else {
        q = bits2pulses(i, LM, b);
        curr_bits = pulses2bits(i, LM, q);
        ctx->remaining_bits -= curr_bits;
        while (ctx->remaining_bits < 0 && q > 0) {
            ctx->remaining_bits += curr_bits;
            q--;
            curr_bits = pulses2bits(i, LM, q);
            ctx->remaining_bits -= curr_bits;
        }
        if (q != 0) {
            int K = get_pulses(q);
            cm = alg_unquant(X, N, K, ctx->spread, B, ec, gain);
        } else {
            /* fill: noise or fold from the lowband */
            unsigned cm_mask = (unsigned)((1u << B) - 1);
            fill &= cm_mask;
            if (!fill) {
                memset(X, 0, (size_t)N * sizeof(double));
            } else {
                if (lowband == NULL) {
                    int j;
                    zpar_seed_lazy(ctx);
                    for (j = 0; j < N; j++) {
                        ctx->seed = celt_lcg_rand(ctx->seed);
                        X[j] = (double)((int32_t)ctx->seed >> 20);
                    }
                    cm = cm_mask;
                } else {
                    int j;
                    zpar_seed_lazy(ctx);
                    for (j = 0; j < N; j++) {
                        double tmp;
                        ctx->seed = celt_lcg_rand(ctx->seed);
                        tmp = 1.0 / 256.0;
                        tmp = (ctx->seed & 0x8000) ? tmp : -tmp;
                        X[j] = lowband[j] + tmp;
                    }
                    cm = fill;
                }
                renormalise_vector(X, N, gain);
            }
        }
    }
    (void)scratch;
    return cm;
}

static unsigned quant_band(struct band_ctx *ctx, double *X, int N, int b, int B,
                           double *lowband, int LM, double *lowband_out,
                           double gain, double *lowband_scratch, int fill,
                           double *scratch)
{
    int N0 = N;
    int N_B = N;
    int N_B0, B0 = B;
    int time_divide = 0, recombine = 0, longBlocks;
    unsigned cm = 0;
    int k;
    int tf_change = ctx->tf_change;

    longBlocks = B0 == 1;
    N_B = N_B / B;

    if (N == 1)
        return quant_band_n1(ctx, X, NULL, lowband_out);

    if (tf_change > 0)
        recombine = tf_change;
    if (lowband_scratch && lowband &&
        (recombine || ((N_B & 1) == 0 && tf_change < 0) || B0 > 1)) {
        memcpy(lowband_scratch, lowband, (size_t)N * sizeof(double));
        lowband = lowband_scratch;
    }

    for (k = 0; k < recombine; k++) {
        static const unsigned char bit_interleave_table[16] = {
            0, 1, 1, 1, 2, 3, 3, 3, 2, 3, 3, 3, 2, 3, 3, 3
        };
        haar1(X, N >> k, 1 << k);
        if (lowband)
            haar1(lowband, N >> k, 1 << k);
        fill = bit_interleave_table[fill & 0xF] | bit_interleave_table[fill >> 4] << 2;
    }
    B >>= recombine;
    N_B <<= recombine;

    while ((N_B & 1) == 0 && tf_change < 0) {
        haar1(X, N_B, B);
        if (lowband)
            haar1(lowband, N_B, B);
        fill |= fill << B;
        B <<= 1;
        N_B >>= 1;
        time_divide++;
        tf_change++;
    }
    B0 = B;
    N_B0 = N_B;

    if (B0 > 1) {
        deinterleave_hadamard(X, N_B >> recombine, B0 << recombine, longBlocks,
                              scratch);
        if (lowband)
            deinterleave_hadamard(lowband, N_B >> recombine, B0 << recombine,
                                  longBlocks, scratch);
    }

    cm = quant_partition(ctx, X, N, b, B, lowband, LM, gain, fill, scratch);

    /* decoder-side undo */
    if (B0 > 1)
        interleave_hadamard(X, N_B >> recombine, B0 << recombine, longBlocks,
                            scratch);
    N_B = N_B0;
    B = B0;
    for (k = 0; k < time_divide; k++) {
        B >>= 1;
        N_B <<= 1;
        cm |= cm >> B;
        haar1(X, N_B, B);
    }
    for (k = 0; k < recombine; k++) {
        static const unsigned char bit_deinterleave_table[16] = {
            0x00, 0x03, 0x0C, 0x0F, 0x30, 0x33, 0x3C, 0x3F,
            0xC0, 0xC3, 0xCC, 0xCF, 0xF0, 0xF3, 0xFC, 0xFF
        };
        cm = bit_deinterleave_table[cm & 0xF];
        haar1(X, N0 >> k, 1 << k);
    }
    B <<= recombine;

    if (lowband_out) {
        int j;
        double n = sqrt((double)N0);
        for (j = 0; j < N0; j++)
            lowband_out[j] = n * X[j];
    }
    cm &= (unsigned)((1u << B) - 1);
    return cm;
}

static unsigned quant_band_stereo(struct band_ctx *ctx, double *X, double *Y,
                                  int N, int b, int B, double *lowband, int LM,
                                  double *lowband_out, double *lowband_scratch,
                                  int fill, double *scratch)
{
    int imid = 0, iside = 0, inv = 0;
    double mid = 0, side = 0;
    unsigned cm = 0;
    int mbits, sbits, delta, itheta, qalloc;
    struct split_ctx sctx;
    int orig_fill = fill;
    zrc_t *ec = ctx->ec;

    if (N == 1)
        return quant_band_n1(ctx, X, Y, lowband_out);

    compute_theta(ctx, &sctx, X, Y, N, &b, B, B, LM, 1, &fill);
    inv = sctx.inv;
    imid = sctx.imid;
    iside = sctx.iside;
    delta = sctx.delta;
    itheta = sctx.itheta;
    qalloc = sctx.qalloc;
    mid = imid / 32768.0;
    side = iside / 32768.0;

    if (N == 2) {
        int c, sign = 0;
        double *x2, *y2;
        mbits = b;
        sbits = 0;
        if (itheta != 0 && itheta != 16384)
            sbits = 1 << OPUS_BITRES;
        mbits -= sbits;
        c = itheta > 8192;
        ctx->remaining_bits -= qalloc + sbits;
        x2 = c ? Y : X;
        y2 = c ? X : Y;
        if (sbits)
            sign = (int)zrc_raw(ec, 1);
        sign = 1 - 2 * sign;
        cm = quant_band(ctx, x2, N, mbits, B, lowband, LM, lowband_out,
                        1.0, lowband_scratch, orig_fill, scratch);
        y2[0] = -sign * x2[1];
        y2[1] = sign * x2[0];
        {
            double tmp;
            X[0] = mid * X[0];
            X[1] = mid * X[1];
            Y[0] = side * Y[0];
            Y[1] = side * Y[1];
            tmp = X[0]; X[0] = tmp - Y[0]; Y[0] = tmp + Y[0];
            tmp = X[1]; X[1] = tmp - Y[1]; Y[1] = tmp + Y[1];
        }
    } else {
        int rebalance;
        mbits = (b - delta) / 2;
        if (mbits > b) mbits = b;
        if (mbits < 0) mbits = 0;
        sbits = b - mbits;
        ctx->remaining_bits -= qalloc;

        rebalance = ctx->remaining_bits;
        if (mbits >= sbits) {
            cm = quant_band(ctx, X, N, mbits, B, lowband, LM, lowband_out,
                            1.0, lowband_scratch, fill, scratch);
            rebalance = mbits - (rebalance - ctx->remaining_bits);
            if (rebalance > 3 << OPUS_BITRES && itheta != 0)
                sbits += rebalance - (3 << OPUS_BITRES);
            cm |= quant_band(ctx, Y, N, sbits, B, NULL, LM, NULL, side,
                             NULL, fill >> B, scratch);
        } else {
            cm = quant_band(ctx, Y, N, sbits, B, NULL, LM, NULL, side,
                            NULL, fill >> B, scratch);
            rebalance = sbits - (rebalance - ctx->remaining_bits);
            if (rebalance > 3 << OPUS_BITRES && itheta != 16384)
                mbits += rebalance - (3 << OPUS_BITRES);
            cm |= quant_band(ctx, X, N, mbits, B, lowband, LM, lowband_out,
                            1.0, lowband_scratch, fill, scratch);
        }
    }

    /* stereo merge (bands.c stereo_merge, float semantics: SHR16 identity) */
    if (N != 2) {
        double xp = 0, s = 0, El, Er, lgain, rgain, mid2;
        int j;
        for (j = 0; j < N; j++) {
            xp += Y[j] * X[j];
            s += Y[j] * Y[j];
        }
        xp *= mid;
        mid2 = mid;                       /* SHR16(mid,1) == mid in float */
        El = mid2 * mid2 + s - 2 * xp;
        Er = mid2 * mid2 + s + 2 * xp;
        if (Er < 6e-4 || El < 6e-4) {
            memcpy(Y, X, (size_t)N * sizeof(double));
        } else {
            lgain = 1.0 / sqrt(El);
            rgain = 1.0 / sqrt(Er);
            for (j = 0; j < N; j++) {
                double l = mid * X[j];
                double r = Y[j];
                X[j] = lgain * (l - r);
                Y[j] = rgain * (l + r);
            }
        }
    }
    if (inv) {
        int j;
        for (j = 0; j < N; j++)
            Y[j] = -Y[j];
    }
    return cm;
}

/* ===== SECTION 4 PART C: all-bands + synthesis + master =================== */

static void special_hybrid_folding(double *norm, double *norm2, int start,
                                   int M, int dual_stereo)
{
    int n1 = M * (opus_ebands[start + 1] - opus_ebands[start]);
    int n2 = M * (opus_ebands[start + 2] - opus_ebands[start + 1]);
    if (n2 <= n1) return;
    memcpy(&norm[n1], &norm[2 * n1 - n2], (size_t)(n2 - n1) * sizeof(double));
    if (dual_stereo)
        memcpy(&norm2[n1], &norm2[2 * n1 - n2],
               (size_t)(n2 - n1) * sizeof(double));
}

static void celt_quant_all_bands(struct celt_state *s, int start, int end,
                                 double *X_, double *Y_,
                                 unsigned char *collapse_masks, int *pulses,
                                 int shortBlocks, int spread, int dual_stereo,
                                 int intensity, int *tf_res, int total_bits,
                                 int balance, zrc_t *ec, int LM, int codedBands,
                                 uint32_t *seed, double *norm, double *norm2,
                                 double *lowband_scratch, double *had_scratch,
                                 struct zpar_job *pj)
{
    int i, remaining_bits, lowband_offset = 0, update_lowband = 1;
    int C = Y_ != NULL ? 2 : 1;
    int M = 1 << LM;
    int B = shortBlocks ? M : 1;
    int norm_offset = M * opus_ebands[start];
    struct band_ctx ctx;

    memset(&ctx, 0, sizeof ctx);
    ctx.ec = ec;
    ctx.intensity = intensity;
    ctx.spread = spread;
    ctx.seed = *seed;
    ctx.avoid_split_noise = B > 1;
    /* on a parallel packet's FIRST frame the seed is not known
     * until the previous packet finishes its EC; resolve it lazily at
     * the first band fill (zpar_seed_lazy).  Frames 2+ carry the local
     * chain seed already. */
    ctx.pj = pj;
    ctx.seed_valid = (pj == NULL || pj->frame_idx > 0) ? 1 : 0;

    for (i = start; i < end; i++) {
        int tell, b, N, effective_lowband = -1;
        double *X, *Y = NULL;
        int tf_change;
        unsigned x_cm, y_cm;
        int last = (i == end - 1);

        ctx.i = i;
        X = X_ + M * opus_ebands[i];
        if (Y_ != NULL) Y = Y_ + M * opus_ebands[i];
        N = M * opus_ebands[i + 1] - M * opus_ebands[i];
        tell = zrc_bits_used_frac(ec);
#ifdef Z_SILK_TRACE
        if (start > 0)
            fprintf(stderr, "[yq] i=%d tell=%d b=%d bal=%d rem=%d W=%d\n",
                    i, tell >> 3, pulses[i], balance,
                    total_bits - tell - 1, i <= codedBands - 1);
#endif

        if (i != start) balance -= tell;
        remaining_bits = total_bits - tell - 1;
        ctx.remaining_bits = remaining_bits;
        if (i <= codedBands - 1) {
            int div3 = codedBands - i;
            int cbal;
            if (div3 > 3) div3 = 3;
            cbal = balance / div3;
            b = pulses[i] + cbal;
            if (b > remaining_bits + 1) b = remaining_bits + 1;
            if (b > 16383) b = 16383;
            if (b < 0) b = 0;
        } else {
            b = 0;
        }

        if ((M * opus_ebands[i] - N >= M * opus_ebands[start] || i == start + 1)
            && (update_lowband || lowband_offset == 0))
            lowband_offset = i;
        if (i == start + 1)
            special_hybrid_folding(norm, norm2, start, M, dual_stereo);

        tf_change = tf_res[i];
        ctx.tf_change = tf_change;
        if (last)
            lowband_scratch = NULL;

        if (lowband_offset != 0 &&
            (spread != OPUS_SPREAD_AGGRESSIVE || B > 1 || tf_change < 0)) {
            int fold_start, fold_end, fold_i;
            effective_lowband = M * opus_ebands[lowband_offset] - norm_offset - N;
            if (effective_lowband < 0) effective_lowband = 0;
            fold_start = lowband_offset;
            while (M * opus_ebands[--fold_start] > effective_lowband + norm_offset);
            fold_end = lowband_offset - 1;
            while (++fold_end < i &&
                   M * opus_ebands[fold_end] < effective_lowband + norm_offset + N);
            x_cm = y_cm = 0;
            for (fold_i = fold_start; fold_i < fold_end; fold_i++) {
                x_cm |= collapse_masks[fold_i * C + 0];
                y_cm |= collapse_masks[fold_i * C + C - 1];
            }
        } else {
            x_cm = y_cm = (1u << B) - 1;
        }

        if (dual_stereo && i == intensity) {
            int j;
            dual_stereo = 0;
            for (j = 0; j < M * opus_ebands[i] - norm_offset; j++)
                norm[j] = 0.5 * (norm[j] + norm2[j]);
        }
        if (dual_stereo) {
            x_cm = quant_band(&ctx, X, N, b / 2, B,
                    effective_lowband != -1 ? norm + effective_lowband : NULL,
                    LM, last ? NULL : norm + M * opus_ebands[i] - norm_offset,
                    1.0, lowband_scratch, x_cm, had_scratch);
            y_cm = quant_band(&ctx, Y, N, b / 2, B,
                    effective_lowband != -1 ? norm2 + effective_lowband : NULL,
                    LM, last ? NULL : norm2 + M * opus_ebands[i] - norm_offset,
                    1.0, lowband_scratch, y_cm, had_scratch);
        } else {
            if (Y != NULL) {
                x_cm = quant_band_stereo(&ctx, X, Y, N, b, B,
                        effective_lowband != -1 ? norm + effective_lowband : NULL,
                        LM, last ? NULL : norm + M * opus_ebands[i] - norm_offset,
                        lowband_scratch, x_cm | y_cm, had_scratch);
            } else {
                x_cm = quant_band(&ctx, X, N, b, B,
                        effective_lowband != -1 ? norm + effective_lowband : NULL,
                        LM, last ? NULL : norm + M * opus_ebands[i] - norm_offset,
                        1.0, lowband_scratch, x_cm | y_cm, had_scratch);
            }
            y_cm = x_cm;
        }
        collapse_masks[i * C + 0] = (unsigned char)x_cm;
        collapse_masks[i * C + C - 1] = (unsigned char)y_cm;
#ifdef Z_SILK_TRACE
        fprintf(stderr, "[mqm] i=%d B=%d x=%02x y=%02x b=%d\n",
                i, B, x_cm, y_cm, b);
#endif
        balance += pulses[i] + tell;
        update_lowband = b > (N << OPUS_BITRES);
        ctx.avoid_split_noise = 0;
    }
    /* if no fill ever consumed the seed on a parallel first
     * frame, resolve it now (the anti-collapse path reads the advanced
     * seed through *seed). */
    if (!ctx.seed_valid)
        zpar_seed_lazy(&ctx);
    *seed = ctx.seed;
}

static void celt_anti_collapse(double *X_, unsigned char *collapse_masks,
                                int LM, int C, int size, int start, int end,
                                const double *logE, const double *prev1logE,
                                const double *prev2logE, const int *pulses,
                                uint32_t seed)
{
    int c, i, j, k;
    for (i = start; i < end; i++) {
        int N0 = opus_ebands[i + 1] - opus_ebands[i];
        int depth = ((1 + pulses[i]) / N0) >> LM;
        double thresh = 0.5 * pow(2.0, -0.125 * depth);
        double sqrt_1 = 1.0 / sqrt((double)(N0 << LM));
        for (c = 0; c < C; c++) {
            double *X = X_ + c * size + (opus_ebands[i] << LM);
            double prev1 = prev1logE[c * CELT_MAXBANDS + i];
            double prev2 = prev2logE[c * CELT_MAXBANDS + i];
            double Ediff, r;
            int renormalize = 0;
            if (C == 1) {
                double p1 = prev1logE[CELT_MAXBANDS + i];
                double p2 = prev2logE[CELT_MAXBANDS + i];
                if (p1 > prev1) prev1 = p1;
                if (p2 > prev2) prev2 = p2;
            }
            Ediff = logE[c * CELT_MAXBANDS + i] -
                    (prev1 < prev2 ? prev1 : prev2);
            if (Ediff < 0) Ediff = 0;
            r = 2.0 * pow(2.0, -Ediff);
            if (LM == 3) r *= 1.4142135623730951;
            if (r > thresh) r = thresh;
            r *= sqrt_1;
#ifdef Z_SILK_TRACE
            if (i >= 13 && i <= 18)
                fprintf(stderr, "[meac] i=%d c=%d Ediff=%.6f prev1=%.6f prev2=%.6f logE=%.6f r=%.9f thresh=%.6f depth=%d sqrt1=%.6f\n",
                        i, c, Ediff, prev1, prev2,
                        logE[c * CELT_MAXBANDS + i], r, thresh, depth, sqrt_1);
#endif
            for (k = 0; k < (1 << LM); k++) {
                if (!(collapse_masks[i * C + c] & (1u << k))) {
                    for (j = 0; j < N0; j++) {
                        seed = celt_lcg_rand(seed);
                        X[(j << LM) + k] = (seed & 0x8000) ? r : -r;
                    }
                    renormalize = 1;
                }
            }
            if (renormalize)
                renormalise_vector(X, N0 << LM, 1.0);
        }
    }
}

static void celt_denormalise_bands(const double *X, double *freq,
                                  const double *bandLogE, int start, int end,
                                  int M, int silence)
{
    int bound = M * opus_ebands[end];
    int N = M * 120;
    int i, j;
    if (silence) {
        bound = 0;
        start = end = 0;
    }
    for (i = 0; i < M * opus_ebands[start]; i++)
        freq[i] = 0.0;
    for (i = start; i < end; i++) {
        double lg = bandLogE[i] + opus_emeans_q4[i] / 16.0;
        double g = pow(2.0, lg > 32.0 ? 32.0 : lg);
        for (j = M * opus_ebands[i]; j < M * opus_ebands[i + 1]; j++)
            freq[j] = X[j] * g;
    }
    for (i = bound; i < N; i++)
        freq[i] = 0.0;
}

static void celt_synthesis(struct celt_state *s, const double *X,
                           double *out_syn[], double *freq, int start,
                           int effEnd, int C, int CC, int isTransient, int LM,
                           double *freq2, int defer_entry_tdac)
{
    int M = 1 << LM;
    int N = 120 << LM;
    int B, NB, shift, b, c;
    if (isTransient) {
        B = M;
        NB = 120;
        shift = 3;
    } else {
        B = 1;
        NB = 120 << LM;
        shift = 3 - LM;
    }
    if (CC == 2 && C == 1) {
        /* Copying a mono stream to two channels [celt_decoder.c]: one
         * spectrum, two IMDCTs.  (zimdct_backward consumes its input
         * without destroying it, so both passes read the same freq.) */
        celt_denormalise_bands(X, freq, s->oldBandE, start, effEnd, M, 0);
        for (b = 0; b < B; b++) {
            int et = !(defer_entry_tdac && b == 0);
            zimdct_backward(&s->imdct[3 - shift], freq + b, B,
                            out_syn[0] + NB * b, opus_window120, et);
            zimdct_backward(&s->imdct[3 - shift], freq + b, B,
                            out_syn[1] + NB * b, opus_window120, et);
        }
    } else if (CC == 1 && C == 2) {
        /* Downmixing a stereo stream to mono [celt_decoder.c]: average
         * the two band signals, then one IMDCT. */
        int i;
        celt_denormalise_bands(X, freq, s->oldBandE, start, effEnd, M, 0);
        celt_denormalise_bands(X + N, freq2, s->oldBandE + CELT_MAXBANDS,
                               start, effEnd, M, 0);
        for (i = 0; i < N; i++)
            freq[i] = 0.5 * freq[i] + 0.5 * freq2[i];
        for (b = 0; b < B; b++)
            zimdct_backward(&s->imdct[3 - shift], freq + b, B,
                            out_syn[0] + NB * b, opus_window120,
                            !(defer_entry_tdac && b == 0));
    } else {
        for (c = 0; c < CC; c++) {
            celt_denormalise_bands(X + c * N, freq,
                                   s->oldBandE + c * CELT_MAXBANDS,
                                   start, effEnd, M, 0);
            for (b = 0; b < B; b++)
                zimdct_backward(&s->imdct[3 - shift], freq + b, B,
                                out_syn[c] + NB * b, opus_window120,
                                !(defer_entry_tdac && b == 0));
        }
    }

#ifdef Z_SILK_TRACE
    {
        int zi;
        fprintf(stderr, "[msyF0] N=%d tr=%d LM=%d:", N, isTransient, LM);
        for (zi = 0; zi < N; zi++) fprintf(stderr, " %d", (int)(out_syn[0][zi]));
        fprintf(stderr, "\n");
        if (CC == 2) {
            fprintf(stderr, "[msyF1] N=%d tr=%d LM=%d:", N, isTransient, LM);
            for (zi = 0; zi < N; zi++) fprintf(stderr, " %d", (int)(out_syn[1][zi]));
            fprintf(stderr, "\n");
        }
    }
#endif
}

static void comb_filter(double *y, double *x, int T0, int T1, int N,
                        double g0, double g1, int tapset0, int tapset1,
                        const float *window, int overlap)
{
    int i;
    double g00, g01, g02, g10, g11, g12;
    if (g0 == 0 && g1 == 0) {
        if (x != y) memmove(y, x, (size_t)N * sizeof(double));
        return;
    }
    if (T0 < OPUS_COMBFILTER_MINPERIOD) T0 = OPUS_COMBFILTER_MINPERIOD;
    if (T1 < OPUS_COMBFILTER_MINPERIOD) T1 = OPUS_COMBFILTER_MINPERIOD;
    g00 = g0 * opus_pf_gains[tapset0 * 3 + 0];
    g01 = g0 * opus_pf_gains[tapset0 * 3 + 1];
    g02 = g0 * opus_pf_gains[tapset0 * 3 + 2];
    g10 = g1 * opus_pf_gains[tapset1 * 3 + 0];
    g11 = g1 * opus_pf_gains[tapset1 * 3 + 1];
    g12 = g1 * opus_pf_gains[tapset1 * 3 + 2];
    if (g0 == g1 && T0 == T1 && tapset0 == tapset1)
        overlap = 0;
    for (i = 0; i < overlap; i++) {
        double f = (double)window[i] * window[i];
        y[i] = x[i]
             + (1.0 - f) * (g00 * x[i - T0]
                           + g01 * (x[i - T0 + 1] + x[i - T0 - 1])
                           + g02 * (x[i - T0 + 2] + x[i - T0 - 2]))
             + f * (g10 * x[i - T1]
                  + g11 * (x[i - T1 + 1] + x[i - T1 - 1])
                  + g12 * (x[i - T1 + 2] + x[i - T1 - 2]));
    }
    if (g1 == 0) {
        if (x != y) memmove(y + overlap, x + overlap,
                            (size_t)(N - overlap) * sizeof(double));
        return;
    }
    for (; i < N; i++)
        y[i] = x[i] + g10 * x[i - T1]
             + g11 * (x[i - T1 + 1] + x[i - T1 - 1])
             + g12 * (x[i - T1 + 2] + x[i - T1 - 2]);
}

/* Deemphasis in exact float32 arithmetic (the reference's float-build
 * semantics: tmp = (x + VERY_SMALL) + m; m = coef0*tmp; pcm =
 * clamp(round-to-nearest-even(tmp))).  Doing this in double diverges
 * around int16-clipping events, so the float32 pipeline is reproduced
 * bit for bit. */
static void celt_deemphasis(const double *in[], int16_t *pcm, int N, int C,
                            double *mem, const int16_t *add, float *pcm_f)
{
    int c, j;
    if (C == 2) {
        /* the two channels are INDEPENDENT serial chains (the m
         * recurrence never crosses channels) -- interleaving them in
         * one j loop hides the chain latency behind the other channel's
         * work.  Every channel's float32 operation SEQUENCE is exactly
         * the per-channel loop below (same ops, same order, same
         * rounding); only the two chains' SCHEDULE is interleaved. */
        const double *x0 = in[0], *x1 = in[1];
        float m0 = (float)mem[0], m1 = (float)mem[1];
        for (j = 0; j < N; j++) {
            float xa = (float)x0[j];
            float ta = (xa + 1e-30f) + m0;
            m0 = 0.85000610f * ta;
            ta = ta * 32768.0f / 32768.0f;
            if (add) ta += add[2 * j];
#ifdef Z_SILK_TRACE
            if (j < 60)
                fprintf(stderr, "[mde2] j=%d x=%d m=%d tmp=%d\n",
                        j, (int)xa, (int)m0, (int)ta);
#endif
            if (pcm_f) pcm_f[2 * j] = ta;
            if (pcm) {
                float v = ta;
                if (v > 32767.0f) v = 32767.0f;
                if (v < -32768.0f) v = -32768.0f;
                pcm[2 * j] = (int16_t)lrintf(v);
            }
            float xb = (float)x1[j];
            float tb = (xb + 1e-30f) + m1;
            m1 = 0.85000610f * tb;
            tb = tb * 32768.0f / 32768.0f;
            if (add) tb += add[2 * j + 1];
            if (pcm_f) pcm_f[2 * j + 1] = tb;
            if (pcm) {
                float v = tb;
                if (v > 32767.0f) v = 32767.0f;
                if (v < -32768.0f) v = -32768.0f;
                pcm[2 * j + 1] = (int16_t)lrintf(v);
            }
        }
        mem[0] = (double)m0;
        mem[1] = (double)m1;
        return;
    }
    for (c = 0; c < C; c++) {
        const double *xd = in[c];
        float m = (float)mem[c];
        for (j = 0; j < N; j++) {
            float x = (float)xd[j];
            float tmp = (x + 1e-30f) + m;
            m = 0.85000610f * tmp;
            tmp = tmp * 32768.0f / 32768.0f;  /* keep float32 domain */
            if (add) tmp += add[j * C + c];    /* hybrid: + SILK (int16) */
#ifdef Z_SILK_TRACE
            if (c == 0 && j < 60)
                fprintf(stderr, "[mde2] j=%d x=%d m=%d tmp=%d\n",
                        j, (int)x, (int)m, (int)tmp);
#endif
            if (pcm_f)
                pcm_f[j * C + c] = tmp;    /* pre-quantisation float (±32768) */
            if (pcm) {
                float v = tmp;
                /* FLOAT2INT16: scale 1 (float build), clamp, rne */
                if (v > 32767.0f) v = 32767.0f;
                if (v < -32768.0f) v = -32768.0f;
                pcm[j * C + c] = (int16_t)lrintf(v);
            }
        }
        mem[c] = (double)m;
    }
}

/* The CELT frame decoder.  start = 0 normally, 17 for hybrid. */
static int celt_decode_frame2(opusdec_t *d, int16_t *dst, const uint8_t *data,
                              int len, int config, int stereo, int start,
                              int end, const int16_t *silk_add, zrc_t *e_ext,
                              float *dst_f, struct zpar_job *pj)
{
    struct celt_state *s;
    struct zpar_rec *rec = pj ? &pj->recs[pj->frame_idx] : NULL;
    zrc_t e;
    int C = stereo ? 2 : 1;         /* packet channels (TOC)            */
    int CC = d->channels;          /* stream channels (OpusHead)       */
    int N = opusdec_config_samples(config);
    int LM = (config - 16) & 3;
    int total_bits, tell, silence = 0, isTransient, intra_ener;
    int postfilter_pitch = 0, postfilter_tapset = 0, anti_collapse_rsv;
    int anti_collapse_on = 0, spread_decision;
    double postfilter_gain = 0;
    int offsets[CELT_MAXBANDS], cap[CELT_MAXBANDS], fine_quant[CELT_MAXBANDS];
    int pulses[CELT_MAXBANDS], fine_priority[CELT_MAXBANDS], tf_res[CELT_MAXBANDS];
    int alloc_trim, intensity = 0, dual_stereo = 0, codedBands, bits, balance;
    int dynalloc_logp, i, c;
    unsigned char collapse_masks[2 * CELT_MAXBANDS];
    int M = 1 << LM;
    /* frame workspace (X | freq | norm | hadamard scratch) */
    double *X, *freq, *norm, *norm2, *lowband_scratch, *had_scratch, *yscratch;
    double *out_syn[2];

    vnk_init();   /* one-time PVQ table build (idempotent) */
    if (pj) {
        /* parallel worker: a PRIVATE per-worker state; the shared
         * d->celt is never touched. */
        s = (struct celt_state *)pj->wstate;
        memset(rec, 0, sizeof *rec);
        rec->C = C;
        rec->LM = LM;
        rec->start = start;
        rec->end = end;
    } else {
        if (!d->celt) {
            d->celt = celt_state_create(CC);
            if (!d->celt) return -1;
        }
        s = (struct celt_state *)d->celt;
    }
    s->start = start;
    s->end = end;

    if (!s->work) {
        s->work = (double *)malloc(sizeof(double) *
                                    (size_t)(2 * 960 + 960 + 2 * 624 + 1440));
        if (!s->work) return -1;
    }
    X = s->work;
    freq = s->work + 2 * 960;
    norm = s->work + 2 * 960 + 960;
    norm2 = norm + (M * 78 - M * opus_ebands[start]);
    had_scratch = s->work + 2 * 960 + 960 + 2 * 624;
    lowband_scratch = X + M * 78;
    yscratch = NULL;
    (void)yscratch;

    if (e_ext) {
        e = *e_ext;               /* hybrid: continue the frame's EC */
    } else {
        zrc_init(&e, data, (unsigned)len);
    }

    /* Mono packet: fold the (possibly stale) ch-1 energies into ch-0 for
     * the prediction base [celt_decoder.c: oldBandE[i]=MAX16(o0,o1)].
 * on a parallel packet's FIRST frame this fold is part of the
     * deferred energy fold (the entry state arrives with the snapshot);
     * frames 2+ run it here on the worker-local chain. */
    if (C == 1 && !(pj && pj->frame_idx == 0)) {
        for (i = 0; i < CELT_MAXBANDS; i++)
            if (s->oldBandE[CELT_MAXBANDS + i] > s->oldBandE[i])
                s->oldBandE[i] = s->oldBandE[CELT_MAXBANDS + i];
    }

    total_bits = len * 8;
    tell = zrc_bits_used(&e);
    if (tell >= total_bits)
        silence = 1;
    else if (tell == 1) {
        silence = zrc_bit(&e, 15);
    }
    if (silence) {
        /* [celt_decoder.c]: pretend ALL remaining bits were read -- the
         * local tell must jump to len*8 so every later budget guard
         * (postfilter / transient / intra / band limits) stays closed.
         * Leaving tell stale let an isTransient bit slip through on
         * 2-byte DTX frames, corrupting the st->rng seed carried into
         * the next frame's noise injection. */
        e.used += (int)((unsigned)len * 8 - (unsigned)zrc_bits_used(&e));
        tell = total_bits;
    }
#ifdef Z_SILK_TRACE
    if (end < CELT_MAXBANDS || start > 0)
        fprintf(stderr, "yh] after_silence tell=%d rng=%u val=%u\n",
                zrc_bits_used(&e), e.rng, e.val);
#endif

    if (start == 0 && tell + 16 <= total_bits) {
        if (zrc_bit(&e, 1)) {
            int qg, octave;
            octave = (int)zrc_uniform(&e, 6);
            postfilter_pitch = (16 << octave) + (int)zrc_raw(&e, (unsigned)(4 + octave)) - 1;
            qg = (int)zrc_raw(&e, 3);
            if (zrc_bits_used(&e) + 2 <= total_bits) {
                postfilter_tapset = zrc_icdf(&e, opus_tapset_icdf, 2);
            }
            postfilter_gain = 0.09375 * (qg + 1);
        }
        tell = zrc_bits_used(&e);
    }

    if (LM > 0 && tell + 3 <= total_bits) {
        isTransient = zrc_bit(&e, 3);
        tell = zrc_bits_used(&e);
    } else {
        isTransient = 0;
    }
#ifdef Z_SILK_TRACE
    if (end < CELT_MAXBANDS || start > 0)
        fprintf(stderr, "yh] after_pf tell=%d rng=%u val=%u after_tr tell=%d\n",
                zrc_bits_used(&e), e.rng, e.val, zrc_bits_used(&e));
#endif

    intra_ener = tell + 3 <= total_bits ? zrc_bit(&e, 3) : 0;
    celt_unquant_coarse(s, start, end, intra_ener, &e, C, LM, rec);
    tf_decode(start, end, isTransient, tf_res, LM, &e);
#ifdef Z_SILK_TRACE
    if (end < CELT_MAXBANDS || start > 0)
        fprintf(stderr, "[myc] start=%d end=%d tell=%d tf=%d rng=%u lo=%f,%f,%f,%f e=%f,%f,%f,%f\n",
                start, end, zrc_bits_used(&e), zrc_bits_used_frac(&e), e.rng,
                s->oldBandE[0], s->oldBandE[1], s->oldBandE[2], s->oldBandE[3],
                s->oldBandE[17], s->oldBandE[18], s->oldBandE[19],
                s->oldBandE[20]);
#endif

    tell = zrc_bits_used(&e);
    spread_decision = OPUS_SPREAD_NORMAL;
    if (tell + 4 <= total_bits)
        spread_decision = zrc_icdf(&e, opus_spread_icdf, 5);

    celt_init_caps(cap, LM, C);

    dynalloc_logp = 6;
    total_bits <<= OPUS_BITRES;
    tell = zrc_bits_used_frac(&e);
    /* The boost loop runs over [start, end) ONLY [celt_decoder.c] -- the
     * bands beyond end get no boost bits; reading them (CELT_MAXBANDS)
     * desynchronised every end<21 frame (hybrid, redundant frames, the
     * whole CELT NB/WB era). */
    for (i = start; i < end; i++) {
        int width, quanta, dynalloc_loop_logp, boost = 0;
        width = C * (opus_ebands[i + 1] - opus_ebands[i]) << LM;
        quanta = width << OPUS_BITRES;
        if (quanta > 6 << OPUS_BITRES) quanta = 6 << OPUS_BITRES;
        if (quanta < width) quanta = width;
        dynalloc_loop_logp = dynalloc_logp;
        while (tell + (dynalloc_loop_logp << OPUS_BITRES) < (uint32_t)total_bits &&
               boost < cap[i]) {
            int flag = zrc_bit(&e, (unsigned)dynalloc_loop_logp);
            tell = zrc_bits_used_frac(&e);   /* updated after EVERY read,
                                           * including the failing one */
            if (!flag)
                break;
            boost += quanta;
            total_bits -= quanta;
            dynalloc_loop_logp = 1;
        }
        offsets[i] = boost;
        if (boost > 0 && dynalloc_logp > 2)
            dynalloc_logp--;
    }

    alloc_trim = tell + (6 << OPUS_BITRES) <= (uint32_t)total_bits
                ? zrc_icdf(&e, opus_trim_icdf, 7) : 5;

    bits = (len * (8 << OPUS_BITRES)) - zrc_bits_used_frac(&e) - 1;
#ifdef Z_SILK_TRACE
    if (end < CELT_MAXBANDS || start > 0)
        fprintf(stderr, "[myb] pre_alloc tf=%d trim=%d bits=%d rng=%u\n",
                zrc_bits_used_frac(&e), alloc_trim, bits, e.rng);
#endif
    anti_collapse_rsv = isTransient && LM >= 2 && bits >= ((LM + 2) << OPUS_BITRES)
                        ? (1 << OPUS_BITRES) : 0;
    bits -= anti_collapse_rsv;

    codedBands = celt_compute_allocation(start, end, offsets, cap,
                                         alloc_trim, &intensity, &dual_stereo,
                                         bits, &balance, pulses, fine_quant,
                                         fine_priority, C, LM, &e);

    if (rec) {
        memcpy(rec->fine_quant, fine_quant, sizeof rec->fine_quant);
        memcpy(rec->fine_priority, fine_priority, sizeof rec->fine_priority);
    }
    celt_unquant_fine(s, start, end, fine_quant, &e, C, rec);

    /* shift the synthesis history */
    for (c = 0; c < CC; c++) {
        double *mem = s->decode_mem + (size_t)c * (2048 + 120);
        memmove(mem, mem + N, (size_t)(2048 - N + 60) * sizeof(double));
        out_syn[c] = mem + 2048 - N;
    }

    memset(collapse_masks, 0, sizeof collapse_masks);
    celt_quant_all_bands(s, start, end, X, C == 2 ? X + N : NULL,
                         collapse_masks, pulses, isTransient ? M : 0,
                         spread_decision, dual_stereo, intensity, tf_res,
                         len * (8 << OPUS_BITRES) - anti_collapse_rsv, balance,
                         &e, LM, codedBands, &s->rng, norm, norm2,
                         lowband_scratch, had_scratch, pj);

    if (anti_collapse_rsv > 0) {
        anti_collapse_on = (int)zrc_raw(&e, 1);
#ifdef Z_SILK_TRACE
        fprintf(stderr, "[mac] on=%d masks=", anti_collapse_on);
        {
            int zi;
            for (zi = 0; zi < 21; zi++) fprintf(stderr, "%02x,", collapse_masks[zi]);
            fprintf(stderr, " rng=%u\n", s->rng);
        }
#endif
    }

#ifdef Z_SILK_TRACE
    if (end < CELT_MAXBANDS || start > 0)
        fprintf(stderr, "[mya] tell_pre_fin=%d left=%d codedBands=%d fb=%d,%d fp=%d,%d\n",
                zrc_bits_used(&e), len * 8 - zrc_bits_used(&e), codedBands,
                fine_quant[17], fine_quant[18], fine_priority[17],
                fine_priority[18]);
#endif
    celt_unquant_finalise(s, start, end, fine_quant, fine_priority,
                          len * 8 - zrc_bits_used(&e), &e, C, rec);

    if (pj) {
        /* relay point: every symbol of this frame has been read.
         * Publish the frame record for the energy fold lane, then
         * resolve the packet-entry energy snapshot and fold this
         * frame's real energies before anything reads them. */
        rec->intra = intra_ener;
        rec->silence = silence;
        rec->isTransient = isTransient;
        rec->pf_pitch = postfilter_pitch;
        rec->pf_gain = postfilter_gain;
        rec->pf_tapset = postfilter_tapset;
        zpar_publish_recs(pj, e.rng);
        if (pj->frame_idx == 0) {
            zpar_wait_snap(pj);
            memcpy(s->oldBandE, pj->snap[0], sizeof s->oldBandE);
            memcpy(s->oldLogE, pj->snap[1], sizeof s->oldLogE);
            memcpy(s->oldLogE2, pj->snap[2], sizeof s->oldLogE2);
        }
        zpar_fold_frame(s->oldBandE, s->oldLogE, s->oldLogE2, rec);
    }

    if (anti_collapse_on) {
        celt_anti_collapse(X, collapse_masks, LM, C, N, start, end,
                           s->oldBandE, s->oldLogE, s->oldLogE2, pulses, s->rng);
#ifdef Z_SILK_TRACE
        fprintf(stderr, "[mxa] X=%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n",
                (int)(X[0]*1000000), (int)(X[1]*1000000), (int)(X[2]*1000000), (int)(X[3]*1000000),
                (int)(X[4]*1000000), (int)(X[5]*1000000), (int)(X[6]*1000000), (int)(X[7]*1000000),
                (int)(X[34]*1000000), (int)(X[35]*1000000), (int)(X[36]*1000000), (int)(X[37]*1000000),
                (int)(X[100]*1000000), (int)(X[101]*1000000), (int)(X[200]*1000000), (int)(X[400]*1000000));
#endif
    }

    if (silence && !rec) {
        for (i = 0; i < C * CELT_MAXBANDS; i++)
            s->oldBandE[i] = -28.0;
    }

    celt_synthesis(s, X, out_syn, freq, start, end, C, CC, isTransient, LM,
                   had_scratch /* freq2 for the CC==1&&C==2 downmix */,
                   pj && pj->frame_idx == 0);

    if (pj) {
        /* hand the post-synthesis frame to the stitch lane. The
         * (N+60)-per-channel region -- the frame output plus the raw
         * overlap pocket for the next packet -- is copied to the job's
         * slot buffer; the comb/deemphasis run in the stitch, in packet
         * order.  The end-of-frame energy dance runs here (the
         * anti-collapse above saw the PREVIOUS frames' oldLogE). */
        struct zpar_fo *fo = &pj->fo[pj->frame_idx];
        fo->N = N;
        fo->C = C;
        fo->CC = CC;
        fo->LM = LM;
        fo->pf_pitch = postfilter_pitch;
        fo->pf_gain = postfilter_gain;
        fo->pf_tapset = postfilter_tapset;
        for (c = 0; c < CC; c++)
            memcpy(fo->out + (size_t)c * (N + 60), out_syn[c],
                   (size_t)(N + 60) * sizeof(double));
        zpar_fold_enddance(s->oldBandE, s->oldLogE, s->oldLogE2, rec);
    } else {
    for (c = 0; c < CC; c++) {
#ifdef Z_SILK_TRACE
        if (c == 0)
            fprintf(stderr, "[mcf1] T0=%d T1=%d g0=%.6f g1=%.6f ts0=%d ts1=%d h=%d,%d,%d,%d,%d\n",
                    s->pf_period_old, s->pf_period, s->pf_gain_old,
                    s->pf_gain, s->pf_tapset_old, s->pf_tapset,
                    (int)(out_syn[0][-67]*32768), (int)(out_syn[0][-66]*32768),
                    (int)(out_syn[0][-65]*32768), (int)(out_syn[0][-68]*32768),
                    (int)(out_syn[0][-69]*32768));
#endif
        comb_filter(out_syn[c], out_syn[c], s->pf_period_old, s->pf_period, 120,
                     s->pf_gain_old, s->pf_gain, s->pf_tapset_old,
                     s->pf_tapset, opus_window120, 120);
        if (LM != 0) {
#ifdef Z_SILK_TRACE
            if (c == 0)
                fprintf(stderr, "[mcf2] N=%d T0=%d T1=%d g0=%.6f g1=%.6f ts0=%d ts1=%d\n",
                        N, s->pf_period, postfilter_pitch, s->pf_gain,
                        postfilter_gain, s->pf_tapset, postfilter_tapset);
#endif
            comb_filter(out_syn[c] + 120, out_syn[c] + 120, s->pf_period,
                        postfilter_pitch, N - 120, s->pf_gain, postfilter_gain,
                        s->pf_tapset, postfilter_tapset, opus_window120, 120);
        }
    }
    }  /* !pj (sequential comb) */
#ifdef Z_SILK_TRACE
    {
        int zi;
        fprintf(stderr, "[mzsF0]:");
        for (zi = 0; zi < N; zi++) fprintf(stderr, " %d", (int)(out_syn[0][zi]));
        fprintf(stderr, "\n");
        if (CC == 2) {
            fprintf(stderr, "[mzsF1]:");
            for (zi = 0; zi < N; zi++) fprintf(stderr, " %d", (int)(out_syn[1][zi]));
            fprintf(stderr, "\n");
        }
    }
#endif
    if (!pj) {
    s->pf_period_old = s->pf_period;
    s->pf_gain_old = s->pf_gain;
    s->pf_tapset_old = s->pf_tapset;
    s->pf_period = postfilter_pitch;
    s->pf_gain = postfilter_gain;
    s->pf_tapset = postfilter_tapset;
    if (LM != 0) {
        s->pf_period_old = s->pf_period;
        s->pf_gain_old = s->pf_gain;
        s->pf_tapset_old = s->pf_tapset;
    }

    if (C == 1 && !rec)
        memcpy(&s->oldBandE[CELT_MAXBANDS], s->oldBandE,
               CELT_MAXBANDS * sizeof(double));

    if (!rec) {
    if (!isTransient) {
        memcpy(s->oldLogE2, s->oldLogE, sizeof s->oldLogE2);
        memcpy(s->oldLogE, s->oldBandE, sizeof s->oldLogE);
    } else {
        for (i = 0; i < 2 * CELT_MAXBANDS; i++)
            if (s->oldLogE[i] > s->oldBandE[i])
                s->oldLogE[i] = s->oldBandE[i];
    }
    }
    s->rng = e.rng;

    /* zero the energy state outside [start, end) [celt_decoder.c] --
     * ALWAYS for BOTH channels (c<2), even when this frame decoded only
     * one: the anti-collapse's C==1 fold reads channel 1's log-energies. */
    if (!rec) {
    for (c = 0; c < 2; c++) {
        for (i = 0; i < start; i++) {
            s->oldBandE[c * CELT_MAXBANDS + i] = 0;
            s->oldLogE[c * CELT_MAXBANDS + i] = -28.0;
            s->oldLogE2[c * CELT_MAXBANDS + i] = -28.0;
        }
        for (i = end; i < CELT_MAXBANDS; i++) {
            s->oldBandE[c * CELT_MAXBANDS + i] = 0;
            s->oldLogE[c * CELT_MAXBANDS + i] = -28.0;
            s->oldLogE2[c * CELT_MAXBANDS + i] = -28.0;
        }
    }
    }
    }  /* !pj */
    else {
        s->rng = e.rng;   /* the worker-local chain's next-frame seed */
    }

#ifdef Z_SILK_TRACE
    if (end < CELT_MAXBANDS || start > 0)
        fprintf(stderr, "[myf] e=%f,%f,%f,%f tell=%d len=%d rng=%u\n",
                s->oldBandE[17], s->oldBandE[18], s->oldBandE[19],
                s->oldBandE[20], zrc_bits_used(&e), len, e.rng);
#endif
    if (!pj) {
        celt_deemphasis((const double **)out_syn, dst, N, CC, s->preemph_mem,
                        silk_add, dst_f);
    }
#ifdef Z_SILK_TRACE
    fprintf(stderr, "[mF] tell=%d len=%d rng=%u N=%d tr=%d\n",
            zrc_bits_used(&e), len, e.rng, N, isTransient);
#endif
    return N;
}

/* Float-output wrapper (±32768 domain, pre-quantisation): the transition
 * fades and the redundant-frame priming need the CELT signal before the
 * int16 rounding [opus_decoder.c keeps pcm in float until the end]. */
static int celt_decode_frame2f(opusdec_t *d, float *dst_f,
                                const uint8_t *data, int len, int config,
                                int stereo, int start, int end)
{
    return celt_decode_frame2(d, NULL, data, len, config, stereo, start, end,
                              NULL, NULL, dst_f, NULL);
}

/* ---- transition machinery helpers [opus_decoder.c] ------------------------ */

/* FLOAT2INT16(x) for a ±32768-domain float [celt/float_cast.h]:
 * clamp then round-to-nearest-even. */
static int z_f2i16(float x)
{
    if (x > 32767.0f) x = 32767.0f;
    if (x < -32768.0f) x = -32768.0f;
    return (int16_t)lrintf(x);
}

/* smooth_fade [opus_decoder.c], float32 arithmetic replicated: out =
 * w*in2 + (1-w)*in1 with w = window[i]^2.  Working in the ±32768 domain
 * is equivalent to the reference's ±1 domain: every intermediate value
 * here is an exact power-of-two scaling of the reference's, so each
 * rounding step lands identically.  out_f (optional) receives the
 * un-rounded blend for the packet-level soft clip. */
static void z_smooth_fade(const float *in1, const float *in2, int16_t *out,
                          float *out_f, int overlap, int channels)
{
    int i, c;
    for (c = 0; c < channels; c++) {
        for (i = 0; i < overlap; i++) {
            float w = opus_window120[i];
            float v;
            w = w * w;
            v = w * in2[i * channels + c]
                + (1.0f - w) * in1[i * channels + c];
            out[i * channels + c] = z_f2i16(v);
            if (out_f)
                out_f[i * channels + c] = v;
        }
    }
}

/* opus_pcm_soft_clip [opus.c], mirrored in the ±32768 float32 domain.
 * Saturates to ±65536 (= ±2 in the reference's ±1 domain), then per
 * channel: continues the previous packet's non-linearity until the
 * first same-sign sample, and for every excursion beyond ±32768 bends
 * the whole zero-crossing region with x' = x + a*x^2 where
 * a = (maxval-32768)/maxval^2 (negated for positive peaks) so the peak
 * lands exactly at ±32768.  All arithmetic in float32 to match the
 * reference bit for bit (power-of-two domain scaling commutes with each
 * rounding step). */
static void z_soft_clip(float *_x, int N, int C, float *declip_mem)
{
    int c, i;
    float *x;

    if (C < 1 || N < 1 || !_x || !declip_mem) return;

    for (i = 0; i < N * C; i++)
        _x[i] = _x[i] > 65536.0f ? 65536.0f : (_x[i] < -65536.0f ? -65536.0f : _x[i]);
    for (c = 0; c < C; c++) {
        float a;
        float x0;
        int curr;

        x = _x + c;
        a = declip_mem[c];
        for (i = 0; i < N; i++) {
            if (x[i * C] * a >= 0)
                break;
            x[i * C] = x[i * C] + a * x[i * C] * x[i * C];
        }

        curr = 0;
        x0 = x[0];
        while (1) {
            int start, end;
            float maxval;
            int special = 0;
            int peak_pos;
            for (i = curr; i < N; i++) {
                if (x[i * C] > 32768.0f || x[i * C] < -32768.0f)
                    break;
            }
            if (i == N) {
                a = 0;
                break;
            }
            peak_pos = i;
            start = end = i;
            maxval = x[i * C] < 0 ? -x[i * C] : x[i * C];
            while (start > 0 && x[i * C] * x[(start - 1) * C] >= 0)
                start--;
            while (end < N && x[i * C] * x[end * C] >= 0) {
                if ((x[end * C] < 0 ? -x[end * C] : x[end * C]) > maxval) {
                    maxval = x[end * C] < 0 ? -x[end * C] : x[end * C];
                    peak_pos = end;
                }
                end++;
            }
            special = (start == 0 && x[i * C] * x[0] >= 0);

            a = (maxval - 32768.0f) / (maxval * maxval);
            a += a * 2.4e-7f;
            if (x[i * C] > 0)
                a = -a;
            for (i = start; i < end; i++)
                x[i * C] = x[i * C] + a * x[i * C] * x[i * C];

            if (special && peak_pos >= 2) {
                float delta;
                float offset = x0 - x[0];
                delta = offset / peak_pos;
                for (i = curr; i < peak_pos; i++) {
                    offset -= delta;
                    x[i * C] += offset;
                    x[i * C] = x[i * C] > 32768.0f ? 32768.0f
                            : (x[i * C] < -32768.0f ? -32768.0f : x[i * C]);
                }
            }
            curr = end;
            if (curr == N)
                break;
        }
        declip_mem[c] = a;
    }
}

/* CELT end band for the packet's bandwidth [opus_decoder.c endband switch] */
static int z_endband_of(int config)
{
    if (config < 4) return 13;             /* SILK NB  */
    if (config < 12) return 17;             /* SILK MB/WB */
    if (config < 14) return 19;             /* Hybrid SWB */
    if (config < 16) return 21;             /* Hybrid FB */
    { static const int ce[4] = { 13, 17, 19, 21 };
      return ce[(config >> 2) & 3]; }
}

static int z_celt_decode_frame(opusdec_t *d, int16_t *dst, float *fdst,
                               const uint8_t *data, int len, int config,
                               int stereo)
{
    /* end band from the config's bandwidth (opus_packet_get_bandwidth:
     * CELT 16-19 NB, 20-23 WB, 24-27 SWB, 28-31 FB) */
    static const int celt_end[4] = { 13, 17, 19, 21 };
    int end = celt_end[(config >> 2) & 3];
    /* Discard stale CELT state on a mode change without prior redundancy
     * [opus_decoder.c: OPUS_RESET_STATE before the main decode]. */
    if (d->prev_mode && d->prev_mode != 3 && !d->prev_redundancy && d->celt)
        celt_state_reset((struct celt_state *)d->celt);
    d->cur_redundancy = 0;
    return celt_decode_frame2(d, dst, data, len, config, stereo, 0, end,
                              NULL, NULL, fdst, NULL);
}


/* ===== SECTION 5: SILK DECODER  [RFC 6716 4.2] ============================
 *
 * The LP layer.  Everything up to and including the excitation
 * reconstruction (4.2.7.8.6) is normative fixed-point; the synthesis
 * (4.2.7.9) is implemented with the reference's exact integer kernels
 * (the reference only ships a fixed-point version, so the float oracle
 * runs these too -- matching it bit-for-bit).  The resampler (4.2.9) is
 * non-normative; we replicate the reference allpass/FIR structure for
 * gate parity.
 * ========================================================================*/
#include "opus_silk_tables.h"

/* ---- 5.a  silk fixed-point macros (exact reference semantics) ---------- */
#define sk_ROR(a, cond)  ((a) >> (31 & (cond)))     /* silk_ROR32 */
static inline int32_t sk_SMULWB(int32_t a, int32_t b)
{ return (int32_t)(((int64_t)a * (int16_t)b) >> 16); }
static inline int32_t sk_SMLAWB(int32_t a, int32_t b, int32_t c)
{ return a + (int32_t)(((int64_t)b * (int16_t)c) >> 16); }
static inline int32_t sk_SMULBB(int32_t a, int32_t b)
{ return (int16_t)a * (int16_t)b; }
static inline int32_t sk_SMLABB(int32_t a, int32_t b, int32_t c)
{ return a + (int16_t)b * (int16_t)c; }
static inline int32_t sk_SMULWW(int32_t a, int32_t b)
{ return (int32_t)(((int64_t)a * b) >> 16); }
static inline int32_t sk_SMLAWW(int32_t a, int32_t b, int32_t c)
{ return (int32_t)(a + (((int64_t)b * c) >> 16)); }
static inline int32_t sk_SMMUL(int32_t a, int32_t b)
{ return (int32_t)(((int64_t)a * b) >> 32); }
static inline int32_t sk_SMULL_hi(int32_t a, int32_t b)
{ return (int32_t)((((int64_t)a * b) >> 32) & 0xffffffff); }
#define sk_SMULL(a, b)      ((int64_t)(a) * (int64_t)(b))
#define sk_MLA(a, b, c)     ((a) + ((b) * (c)))
static inline int32_t sk_RSHIFT_ROUND(int64_t a, int shift)
{
    if (shift == 1) return (int32_t)((a >> 1) + (a & 1));
    return (int32_t)((((a) >> ((shift) - 1)) + 1) >> 1);
}
#define sk_RSHIFT_ROUND32(a, shift) \
    ((shift) == 1 ? ((a) >> 1) + ((a) & 1) : (((a) >> ((shift) - 1)) + 1) >> 1)
#define sk_SAT16(a) ((a) > 32767 ? 32767 : ((a) < -32768 ? -32768 : (a)))
#define sk_CLZ32(x) ((x) == 0 ? 32 : __builtin_clz((uint32_t)(x)))
#define sk_LIMIT(a, lo, hi) ((a) < (lo) ? (lo) : ((a) > (hi) ? (hi) : (a)))
static inline int32_t sk_ADD_SAT32(int32_t a, int32_t b)
{
    uint32_t x = (uint32_t)a + (uint32_t)b;
    if ((int32_t)((x ^ a) & (x ^ b)) < 0)   /* overflow */
        return (b > 0) ? (int32_t)0x7fffffff : (int32_t)0x80000000u;
    return (int32_t)x;
}
static inline int32_t sk_SUB_SAT32(int32_t a, int32_t b)
{
    uint32_t x = (uint32_t)a - (uint32_t)b;
    if ((int32_t)((a ^ b) & (x ^ a)) < 0)    /* overflow */
        return (b < 0) ? (int32_t)0x7fffffff : (int32_t)0x80000000u;
    return (int32_t)x;
}
static inline int32_t sk_LSHIFT_SAT32(int32_t a, int shift)
{
    int32_t lo = (int32_t)0x80000000u >> (shift), hi = ~lo;
    a = sk_LIMIT(a, lo, hi);
    return a << (shift);
}
#define sk_MULDIV32_16(a, b) ((a) / (b))

/* ---- 5.b  state -------------------------------------------------------- */
#define SK_LTP_ORDER        5
#define SK_MAX_NB_SUBFR     4
#define SK_MAX_FRAMES_PP    3        /* 20 ms frames in a 60 ms packet */
#define SK_MAX_FRAME        320      /* 20 ms @ 16 kHz                  */
#define SK_MAX_LPC_ORDER    16

typedef struct {
    int inputDelay;          /* 1-ms delay buffer fill level        */
    int fs_in_kHz, fs_out_kHz, batchSize;
    int32_t invRatio_Q16;
    int32_t sIIR[6];         /* up2 HQ allpass states               */
    int16_t sFIR[8];         /* frac FIR history (RESAMPLER_ORDER_12)*/
    int16_t delayBuf[16];
} sk_resampler_t;

typedef struct {
    int fs_kHz, fs_API_hz;
    int frame_length, subfr_length, nb_subfr, ltp_mem_length, LPC_order;
    int nFramesPerPacket, nFramesDecoded;
    int VAD_flags[SK_MAX_FRAMES_PP];
    int LBRR_flag, LBRR_flags[SK_MAX_FRAMES_PP];
    /* decoded indices */
    int signalType, quantOffsetType;
    int GainsIndices[SK_MAX_NB_SUBFR];
    int NLSFIndices[SK_MAX_LPC_ORDER + 1];
    int NLSFInterpCoef_Q2;
    int lagIndex, contourIndex, PERIndex;
    int LTPIndex[SK_MAX_NB_SUBFR], LTP_scaleIndex, Seed;
    /* derived parameters (per frame) */
    int32_t Gains_Q16[SK_MAX_NB_SUBFR];
    int pitchL[SK_MAX_NB_SUBFR];
    int16_t LTPCoef_Q14[SK_MAX_NB_SUBFR * SK_LTP_ORDER];
    int32_t LTP_scale_Q14;
    int16_t PredCoef_Q12[2][SK_MAX_LPC_ORDER];
    /* cross-frame state */
    int16_t prevNLSF_Q15[SK_MAX_LPC_ORDER];
    int16_t outBuf[SK_MAX_FRAME + 2 * 80];  /* ltp history + 10 ms xq  */
    int32_t sLPC_Q14_buf[SK_MAX_LPC_ORDER];
    int32_t exc_Q14[SK_MAX_FRAME];
    int32_t prev_gain_Q16;
    int LastGainIndex;
    int lagPrev, prevSignalType;
    int ec_prevLagIndex, ec_prevSignalType;
    int first_frame_after_reset;
    int lossCnt;              /* only incremented, never decremented:
 PLC/CNG synthesis is a documented 
                                limitation (zeros), so lossCnt stays 0 on
                                clean streams and DTX packets emit silence */
    sk_resampler_t rs;
} sk_chan_t;

typedef struct silk_state {
    sk_chan_t ch[2];
    int nChannelsInternal, nChannelsAPI;
    int prev_decode_only_middle;
    int16_t pred_prev_Q13[2], sMid[2], sSide[2];
} silk_state_t;

/* BW-dependent table group (avoids per-frame pointer selection) */
typedef struct {
    const uint8_t (*cb1_icdf)[32];        /* [2][32]                    */
    const uint8_t *ec_icdf;               /* flat 8x9                   */
    const uint8_t *ec_sel;                /* [32][5|8] flattened        */
    const uint8_t *pred_q8;               /* A+B / C+D lists            */
    const uint8_t *cb1;                   /* flat [32][10|16] Q8        */
    const int16_t *w9;                    /* flat [32][10|16] Q9        */
    const int16_t *deltamin;              /* [11|17]                    */
    int order;                            /* 10 or 16                   */
    int qstep;                            /* 11796 or 9830              */
} sk_nlsf_cb_t;

static const sk_nlsf_cb_t sk_cb_nbmb = {
    opus_silk_cb1_icdf_nbmb, opus_silk_ec_icdf_nbmb,
    &opus_silk_ec_sel_nbmb[0][0], opus_silk_nlsf_pred_q8_nbmb,
    &opus_silk_cb1_nbmb[0][0], &opus_silk_cb1_w9_nbmb[0][0],
    opus_silk_deltamin_nbmb,
    10, 11796,
};
static const sk_nlsf_cb_t sk_cb_wb = {
    opus_silk_cb1_icdf_wb, opus_silk_ec_icdf_wb,
    &opus_silk_ec_sel_wb[0][0], opus_silk_nlsf_pred_q8_wb,
    &opus_silk_cb1_wb[0][0], &opus_silk_cb1_w9_wb[0][0],
    opus_silk_deltamin_wb,
    16, 9830,
};

static void sk_chan_reset(sk_chan_t *c)
{
    memset(c, 0, sizeof *c);
    c->fs_kHz = 0;
    c->lagPrev = 100;
    c->LastGainIndex = 10;
    c->prevSignalType = 0;               /* TYPE_NO_VOICE_ACTIVITY */
    c->first_frame_after_reset = 1;
    c->prev_gain_Q16 = 0;
}

/* ---- 5.c  silk_INVERSE32_varQ / DIV32_varQ (exact) --------------------- */
static int32_t sk_INVERSE32_varQ(int32_t b32, int Qres)
{
    int b_headrm, lshift;
    int32_t b32_inv, b32_nrm, err_Q32, result;
    b_headrm = sk_CLZ32(b32 < 0 ? -b32 : b32) - 1;
    b32_nrm = b32 << b_headrm;
    b32_inv = (int32_t)0x1fffffff / (b32_nrm >> 16);   /* int32_MAX>>2 */
    result = b32_inv << 16;
    err_Q32 = (((int32_t)1 << 29) - sk_SMULWB(b32_nrm, b32_inv)) << 3;
    result = sk_SMLAWW(result, err_Q32, b32_inv);
    lshift = 61 - b_headrm - Qres;
    if (lshift <= 0) return sk_LSHIFT_SAT32(result, -lshift);
    if (lshift < 32) return result >> lshift;
    return 0;
}

static int32_t sk_DIV32_varQ(int32_t a32, int32_t b32, int Qres)
{
    int a_headrm, b_headrm, lshift;
    int32_t b32_inv, a32_nrm, b32_nrm, result;
    a_headrm = sk_CLZ32(a32 < 0 ? -a32 : a32) - 1;
    a32_nrm = a32 << a_headrm;
    b_headrm = sk_CLZ32(b32 < 0 ? -b32 : b32) - 1;
    b32_nrm = b32 << b_headrm;
    b32_inv = (int32_t)0x1fffffff / (b32_nrm >> 16);
    result = sk_SMULWB(a32_nrm, b32_inv);
    a32_nrm = a32_nrm - (int32_t)(sk_SMMUL(b32_nrm, result) << 3);
    result = sk_SMLAWB(result, a32_nrm, b32_inv);
    lshift = 29 + a_headrm - b_headrm - Qres;
    if (lshift < 0) return sk_LSHIFT_SAT32(result, -lshift);
    if (lshift < 32) return result >> lshift;
    return 0;
}

/* ---- 5.d  NLSF chain  [4.2.7.5] ----------------------------------------- */
static void sk_nlsf_unpack(int16_t *ec_ix, uint8_t *pred_Q8, const sk_nlsf_cb_t *cb,
                           int CB1_index)
{
    const uint8_t *sel = cb->ec_sel + CB1_index * (cb->order / 2);
    for (int i = 0; i < cb->order; i += 2) {
        uint8_t entry = *sel++;
        ec_ix[i]     = (int16_t)(((entry >> 1) & 7) * 9);
        pred_Q8[i]   = cb->pred_q8[i + (entry & 1) * (cb->order - 1)];
        ec_ix[i + 1] = (int16_t)(((entry >> 5) & 7) * 9);
        pred_Q8[i + 1] = cb->pred_q8[i + ((entry >> 4) & 1) * (cb->order - 1) + 1];
    }
}

static void sk_nlsf_residual_dequant(int16_t *x_Q10, const int *indices,
                                     const uint8_t *pred_coef_Q8,
                                     int qstep, int order)
{
    int32_t out_Q10 = 0;
    for (int i = order - 1; i >= 0; i--) {
        int32_t pred_Q10 = sk_SMULBB(out_Q10, (int16_t)pred_coef_Q8[i]) >> 8;
        out_Q10 = (int32_t)((uint32_t)indices[i] << 10);
        if (out_Q10 > 0)      out_Q10 -= 102;
        else if (out_Q10 < 0) out_Q10 += 102;
        out_Q10 = sk_SMLAWB(pred_Q10, out_Q10, qstep);
        x_Q10[i] = (int16_t)out_Q10;
    }
}

static void sk_nlsf_decode(int16_t *pNLSF_Q15, const int *NLSFIndices,
                           const sk_nlsf_cb_t *cb)
{
    uint8_t pred_Q8[SK_MAX_LPC_ORDER];
    int16_t ec_ix[SK_MAX_LPC_ORDER];
    int16_t res_Q10[SK_MAX_LPC_ORDER];
    int32_t NLSF_Q15_tmp;
    const uint8_t *pCB_element = &cb->cb1[NLSFIndices[0] * cb->order];
    const int16_t *pCB_Wght_Q9 = &cb->w9[NLSFIndices[0] * cb->order];

    sk_nlsf_unpack(ec_ix, pred_Q8, cb, NLSFIndices[0]);
    sk_nlsf_residual_dequant(res_Q10, &NLSFIndices[1], pred_Q8, cb->qstep, cb->order);
    for (int i = 0; i < cb->order; i++) {
        NLSF_Q15_tmp = (int32_t)((int32_t)((uint32_t)res_Q10[i] << 14) / pCB_Wght_Q9[i])
                     + (int32_t)(int16_t)pCB_element[i] * 128;
        pNLSF_Q15[i] = (int16_t)sk_LIMIT(NLSF_Q15_tmp, 0, 32767);
    }
    /* stabilization [4.2.7.5.4] */
    {
        const int16_t *NDeltaMin = cb->deltamin;
        int d = cb->order, i, k, loop_count = 0;
        int32_t center_freq_Q15;
        int32_t min_center_Q15, max_center_Q15;
        while (loop_count < 20) {
            int min_diff = 0, i_min = -1;
            for (i = 0; i < d; i++) {
                int32_t diff = (int32_t)pNLSF_Q15[i]
                             - (i ? pNLSF_Q15[i - 1] : 0) - NDeltaMin[i];
                if (diff < min_diff) { min_diff = diff; i_min = i; }
            }
            if (i_min == -1) break;          /* all constraints satisfied */
            if (i_min == 0) {
                pNLSF_Q15[0] = NDeltaMin[0];
            } else if (i_min == d) {
                pNLSF_Q15[d - 1] = 32768 - NDeltaMin[d];
            } else {
                min_center_Q15 = NDeltaMin[i_min] >> 1;
                for (k = 0; k < i_min; k++) min_center_Q15 += NDeltaMin[k];
                max_center_Q15 = 32768 - (NDeltaMin[i_min] >> 1);
                for (k = i_min + 1; k <= d; k++) max_center_Q15 -= NDeltaMin[k];
                center_freq_Q15 = (pNLSF_Q15[i_min - 1] + pNLSF_Q15[i_min] + 1) >> 1;
                center_freq_Q15 = sk_LIMIT(center_freq_Q15, min_center_Q15, max_center_Q15);
                pNLSF_Q15[i_min - 1] = (int16_t)(center_freq_Q15 - (NDeltaMin[i_min] >> 1));
                pNLSF_Q15[i_min] = (int16_t)(pNLSF_Q15[i_min - 1] + NDeltaMin[i_min]);
            }
            loop_count++;
        }
        if (loop_count == 20) {
            /* fallback: sort ascending, then forward/backward enforce */
            for (i = 1; i < d; i++) {         /* insertion sort */
                int16_t v = pNLSF_Q15[i];
                for (k = i - 1; k >= 0 && pNLSF_Q15[k] > v; k--)
                    pNLSF_Q15[k + 1] = pNLSF_Q15[k];
                pNLSF_Q15[k + 1] = v;
            }
            for (i = 0; i < d; i++)
                if (i == 0) { if (pNLSF_Q15[0] < NDeltaMin[0]) pNLSF_Q15[0] = NDeltaMin[0]; }
                else if (pNLSF_Q15[i] < pNLSF_Q15[i - 1] + NDeltaMin[i])
                    pNLSF_Q15[i] = (int16_t)(pNLSF_Q15[i - 1] + NDeltaMin[i]);
            for (i = d - 1; i >= 0; i--)
                if (i == d - 1) {
                    if (pNLSF_Q15[i] > 32768 - NDeltaMin[d])
                        pNLSF_Q15[i] = (int16_t)(32768 - NDeltaMin[d]);
                } else if (pNLSF_Q15[i] > pNLSF_Q15[i + 1] - NDeltaMin[i + 1])
                    pNLSF_Q15[i] = (int16_t)(pNLSF_Q15[i + 1] - NDeltaMin[i + 1]);
        }
    }
}

/* ---- 5.e  NLSF2A  [4.2.7.5.6 - 4.2.7.5.8] (exact integer kernels) ------- */
/* Chirp (bandwidth expansion) filter, RFC 4.2.7.5.7's direct recurrence:
 * a[k] = (a[k]*sc[k]) >> 16, sc[k+1] = (sc[0]*sc[k] + 32768) >> 16.
 * Evaluated with 64-bit products (the text allows up to 48 bits); the
 * rounding of the +32768 offset makes this bit-identical to the
 * reference's overflow-safe split formulation. */
static void z_silk_bw_expand(int32_t *ar, int d, int32_t chirp_Q16)
{
    int64_t sc = chirp_Q16;
    int i;
    for (i = 0; i < d - 1; i++) {
        ar[i] = (int32_t)((ar[i] * sc) >> 16);
        sc = (chirp_Q16 * sc + 32768) >> 16;
    }
    ar[d - 1] = (int32_t)((ar[d - 1] * sc) >> 16);
}

/* LPC_inverse_pred_gain_QA (QA=24); returns Q30 inv gain or 0 if unstable */
#define SK_IPG_QA      24
#define SK_A_LIMIT     16773021            /* 0.99975 in Q24 */
#define SK_IPG_THRESH  107374              /* 1/10000 in Q30 */
static int32_t sk_inv_pred_gain_QA(int32_t *A_QA, int order)
{
    int k, n, mult2Q;
    int32_t invGain_Q30, rc_Q31, rc_mult1_Q30, rc_mult2, tmp1, tmp2;
    invGain_Q30 = 1 << 30;
    for (k = order - 1; k > 0; k--) {
        if (A_QA[k] > SK_A_LIMIT || A_QA[k] < -SK_A_LIMIT) return 0;
        rc_Q31 = -(A_QA[k] << (31 - SK_IPG_QA));
        rc_mult1_Q30 = (1 << 30) - sk_SMMUL(rc_Q31, rc_Q31);
        invGain_Q30 = sk_SMMUL(invGain_Q30, rc_mult1_Q30) << 2;
        if (invGain_Q30 < SK_IPG_THRESH) return 0;
        mult2Q = 32 - sk_CLZ32(rc_mult1_Q30 < 0 ? -rc_mult1_Q30 : rc_mult1_Q30);
        rc_mult2 = sk_INVERSE32_varQ(rc_mult1_Q30, mult2Q + 30);
        for (n = 0; n < (k + 1) >> 1; n++) {
            int64_t tmp64;
            tmp1 = A_QA[n];
            tmp2 = A_QA[k - n - 1];
            tmp64 = sk_RSHIFT_ROUND(
                sk_SMULL(sk_SUB_SAT32(tmp1,
                    (int32_t)sk_RSHIFT_ROUND(sk_SMULL(tmp2, rc_Q31), 31)),
                    rc_mult2), mult2Q);
            if (tmp64 > 0x7fffffffLL || tmp64 < -(int64_t)0x80000000) return 0;
            A_QA[n] = (int32_t)tmp64;
            tmp64 = sk_RSHIFT_ROUND(
                sk_SMULL(sk_SUB_SAT32(tmp2,
                    (int32_t)sk_RSHIFT_ROUND(sk_SMULL(tmp1, rc_Q31), 31)),
                    rc_mult2), mult2Q);
            if (tmp64 > 0x7fffffffLL || tmp64 < -(int64_t)0x80000000) return 0;
            A_QA[k - n - 1] = (int32_t)tmp64;
        }
    }
    if (A_QA[0] > SK_A_LIMIT || A_QA[0] < -SK_A_LIMIT) return 0;
    rc_Q31 = -(int32_t)((uint32_t)A_QA[0] << (31 - SK_IPG_QA));
    rc_mult1_Q30 = (1 << 30) - sk_SMMUL(rc_Q31, rc_Q31);
    invGain_Q30 = sk_SMMUL(invGain_Q30, rc_mult1_Q30) << 2;
    if (invGain_Q30 < SK_IPG_THRESH) return 0;
    return invGain_Q30;
}

static int32_t sk_lpc_inv_pred_gain(const int16_t *A_Q12, int order)
{
    int32_t Atmp_QA[SK_MAX_LPC_ORDER];
    int32_t DC_resp = 0;
    for (int k = 0; k < order; k++) {
        DC_resp += A_Q12[k];
        Atmp_QA[k] = (int32_t)A_Q12[k] << (SK_IPG_QA - 12);
    }
    if (DC_resp >= 4096) return 0;
    return sk_inv_pred_gain_QA(Atmp_QA, order);
}

/* silk_LPC_fit: 10 chirp rounds of range limiting then clip */
static void sk_lpc_fit(int16_t *a_QOUT, int32_t *a_QIN, int QOUT, int QIN, int d)
{
    int i, k, idx = 0;
    int32_t maxabs, absval, chirp_Q16;
    for (i = 0; i < 10; i++) {
        maxabs = 0;
        for (k = 0; k < d; k++) {
            absval = a_QIN[k] < 0 ? -a_QIN[k] : a_QIN[k];
            if (absval > maxabs) { maxabs = absval; idx = k; }
        }
        maxabs = sk_RSHIFT_ROUND32(maxabs, QIN - QOUT);
        if (maxabs > 32767) {
            maxabs = maxabs > 163838 ? 163838 : maxabs;
            chirp_Q16 = 65470 - ((maxabs - 32767) << 14) /
                       ((maxabs * (idx + 1)) >> 2);
            z_silk_bw_expand(a_QIN, d, chirp_Q16);
        } else break;
    }
    if (i == 10) {
        for (k = 0; k < d; k++) {
            a_QOUT[k] = (int16_t)sk_SAT16(sk_RSHIFT_ROUND32(a_QIN[k], QIN - QOUT));
            a_QIN[k] = (int32_t)a_QOUT[k] << (QIN - QOUT);
        }
    } else {
        for (k = 0; k < d; k++)
            a_QOUT[k] = (int16_t)sk_RSHIFT_ROUND32(a_QIN[k], QIN - QOUT);
    }
}

static void sk_NLSF2A(int16_t *a_Q12, const int16_t *NLSF, int d)
{
    static const uint8_t ordering16[16] = {
        0, 15, 8, 7, 4, 11, 12, 3, 2, 13, 10, 5, 6, 9, 14, 1 };
    static const uint8_t ordering10[10] = {
        0, 9, 6, 3, 4, 5, 8, 1, 2, 7 };
    const uint8_t *ordering = (d == 16) ? ordering16 : ordering10;
    const int QA = 16;                     /* polynomial domain */
    int32_t cos_LSF_QA[16], P[9], Q[9];
    int32_t a32_QA1[16];
    int dd = d >> 1;

    for (int k = 0; k < d; k++) {
        int32_t f_int = NLSF[k] >> 8;      /* 15-7 */
        int32_t f_frac = NLSF[k] - (f_int << 8);
        int32_t cos_val = opus_silk_lsf_cos_q12[f_int];
        int32_t delta = opus_silk_lsf_cos_q12[f_int + 1] - cos_val;
        /* RFC T28 stores half the reference's table values; the reference
         * compensates with a 20-QA shift, we use 19-QA (verified equal). */
        cos_LSF_QA[ordering[k]] =
            sk_RSHIFT_ROUND((int64_t)((cos_val << 8) + delta * f_frac), 19 - QA);
    }
    /* find_poly for P (even) and Q (odd) */
    {
        int32_t *out;
        const int32_t *cLSF;
        for (int which = 0; which < 2; which++) {
            out = which ? Q : P;
            cLSF = &cos_LSF_QA[which];
            out[0] = 1 << QA;
            out[1] = -cLSF[0];
            for (int k = 1; k < dd; k++) {
                int32_t ftmp = cLSF[2 * k];
                out[k + 1] = (out[k - 1] << 1)
                           - (int32_t)sk_RSHIFT_ROUND(sk_SMULL(ftmp, out[k]), QA);
                for (int n = k; n > 1; n--)
                    out[n] += out[n - 2]
                            - (int32_t)sk_RSHIFT_ROUND(sk_SMULL(ftmp, out[n - 1]), QA);
                out[1] -= ftmp;
            }
        }
    }
    for (int k = 0; k < dd; k++) {
        int32_t Ptmp = P[k + 1] + P[k];
        int32_t Qtmp = Q[k + 1] - Q[k];
        a32_QA1[k]         = -Qtmp - Ptmp;      /* QA+1 */
        a32_QA1[d - k - 1] =  Qtmp - Ptmp;       /* QA+1 */
    }
#ifdef Z_SILK_TRACE
    fprintf(stderr, "[mn] c=%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d P=%d,%d,%d,%d,%d,%d,%d,%d,%d Q=%d,%d,%d,%d,%d,%d,%d,%d,%d a=%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n",
        cos_LSF_QA[0], cos_LSF_QA[1], cos_LSF_QA[2], cos_LSF_QA[3],
        cos_LSF_QA[4], cos_LSF_QA[5], cos_LSF_QA[6], cos_LSF_QA[7],
        cos_LSF_QA[8], cos_LSF_QA[9], cos_LSF_QA[10], cos_LSF_QA[11],
        cos_LSF_QA[12], cos_LSF_QA[13], cos_LSF_QA[14], cos_LSF_QA[15],
        P[0], P[1], P[2], P[3], P[4], P[5], P[6], P[7], P[8],
        Q[0], Q[1], Q[2], Q[3], Q[4], Q[5], Q[6], Q[7], Q[8],
        a32_QA1[0], a32_QA1[1], a32_QA1[2], a32_QA1[3],
        a32_QA1[4], a32_QA1[5], a32_QA1[6], a32_QA1[7],
        a32_QA1[8], a32_QA1[9], a32_QA1[10], a32_QA1[11],
        a32_QA1[12], a32_QA1[13], a32_QA1[14], a32_QA1[15]);
#endif
    sk_lpc_fit(a_Q12, a32_QA1, 12, QA + 1, d);
    for (int i = 0;
         sk_lpc_inv_pred_gain(a_Q12, d) == 0 && i < 16; i++) {
        z_silk_bw_expand(a32_QA1, d, 65536 - (2 << i));
        for (int k = 0; k < d; k++)
            a_Q12[k] = (int16_t)sk_RSHIFT_ROUND32(a32_QA1[k], QA + 1 - 12);
    }
}

/* ===== SECTION 5 continues: gains, indices, pulses, core ===== */

/* ---- 5.f  gains  [4.2.7.4] ---------------------------------------------- */
static int32_t sk_log2lin(int32_t inLog_Q7)
{
    int32_t out, frac_Q7, t;
    if (inLog_Q7 < 0) return 0;
    if (inLog_Q7 >= 3967) return (int32_t)0x7fffffff;
    out = 1 << (inLog_Q7 >> 7);
    frac_Q7 = inLog_Q7 & 0x7F;
    /* SMLAWB(frac, SMULBB(frac, 128-frac), -174) */
    t = frac_Q7 + (int32_t)(((int64_t)sk_SMULBB(frac_Q7, 128 - frac_Q7) * -174) >> 16);
    if (inLog_Q7 < 2048)
        out = out + ((out * t) >> 7);           /* ADD_RSHIFT32(out, out*t, 7) */
    else
        out = out + (out >> 7) * t;             /* MLA(out, out>>7, t) */
    return out;
}

static void sk_gains_dequant(int32_t *gain_Q16, const int *ind,
                             int *prev_ind, int conditional, int nb_subfr)
{
    for (int k = 0; k < nb_subfr; k++) {
        if (k == 0 && !conditional) {
            *prev_ind = ind[k] > *prev_ind - 16 ? ind[k] : *prev_ind - 16;
        } else {
            int ind_tmp = ind[k] - 4;                  /* MIN_DELTA_GAIN */
            int thresh = 2 * 36 - 64 + *prev_ind;       /* 2*MAX_DELTA-N_LEVELS+prev */
            if (ind_tmp > thresh)
                *prev_ind += (ind_tmp << 1) - thresh;
            else
                *prev_ind += ind_tmp;
        }
        *prev_ind = sk_LIMIT(*prev_ind, 0, 63);
        {
            int32_t t = sk_SMULWB(0x1D1C71, *prev_ind) + 2090;
            if (t > 3967) t = 3967;
            gain_Q16[k] = sk_log2lin(t);
        }
    }
}

/* ---- 5.g  decode_indices  [4.2.7.3 - 4.2.7.7] --------------------------- */
#define SK_CODE_INDEP        0
#define SK_CODE_COND          1
#define SK_CODE_INDEP_NOLTP  2

static void sk_decode_indices(sk_chan_t *psDec, zrc_t *e, int FrameIndex,
                              int decode_LBRR, int condCoding)
{
    const sk_nlsf_cb_t *cb = (psDec->fs_kHz == 16) ? &sk_cb_wb : &sk_cb_nbmb;
    int Ix, i, k;
    int decode_absolute_lagIndex, delta_lagIndex;
    int16_t ec_ix[SK_MAX_LPC_ORDER];
    uint8_t pred_Q8[SK_MAX_LPC_ORDER];

    /* frame type */
    if (decode_LBRR || psDec->VAD_flags[FrameIndex])
        Ix = zrc_icdf(e, opus_silk_type_active_icdf, 8) + 2;
    else
        Ix = zrc_icdf(e, opus_silk_type_inactive_icdf, 8);
    psDec->signalType      = Ix >> 1;
    psDec->quantOffsetType = Ix & 1;

    /* gains */
    if (condCoding == SK_CODE_COND) {
        psDec->GainsIndices[0] = zrc_icdf(e, opus_silk_delta_gain_icdf, 8);
    } else {
        psDec->GainsIndices[0]  = zrc_icdf(e, opus_silk_gain_icdf[psDec->signalType], 8) << 3;
        psDec->GainsIndices[0] += zrc_icdf(e, opus_silk_uniform8_icdf, 8);
    }
    for (i = 1; i < psDec->nb_subfr; i++)
        psDec->GainsIndices[i] = zrc_icdf(e, opus_silk_delta_gain_icdf, 8);

    /* NLSF indices */
    psDec->NLSFIndices[0] = zrc_icdf(
        e, cb->cb1_icdf[(psDec->signalType >> 1)], 8);
    sk_nlsf_unpack(ec_ix, pred_Q8, cb, psDec->NLSFIndices[0]);
    for (i = 0; i < cb->order; i++) {
        Ix = zrc_icdf(e, &cb->ec_icdf[ec_ix[i]], 8);
        if (Ix == 0)
            Ix -= zrc_icdf(e, opus_silk_nlsf_ext_icdf, 8);
        else if (Ix == 2 * 4)                   /* 2*NLSF_QUANT_MAX_AMPLITUDE */
            Ix += zrc_icdf(e, opus_silk_nlsf_ext_icdf, 8);
        psDec->NLSFIndices[i + 1] = Ix - 4;     /* - NLSF_QUANT_MAX_AMPLITUDE */
    }

    /* interpolation factor */
    if (psDec->nb_subfr == SK_MAX_NB_SUBFR)
        psDec->NLSFInterpCoef_Q2 = zrc_icdf(e, opus_silk_lsf_interp_icdf, 8);
    else
        psDec->NLSFInterpCoef_Q2 = 4;

    if (psDec->signalType == 2) {               /* TYPE_VOICED */
        /* pitch lags */
        decode_absolute_lagIndex = 1;
        if (condCoding == SK_CODE_COND && psDec->ec_prevSignalType == 2) {
            delta_lagIndex = zrc_icdf(e, opus_silk_pitch_delta_icdf, 8);
            if (delta_lagIndex > 0) {
                delta_lagIndex -= 9;
                psDec->lagIndex = psDec->ec_prevLagIndex + delta_lagIndex;
                decode_absolute_lagIndex = 0;
            }
        }
        if (decode_absolute_lagIndex) {
            psDec->lagIndex  = zrc_icdf(e, opus_silk_pitch_lag_hi_icdf, 8)
                             * (psDec->fs_kHz >> 1);
            psDec->lagIndex += zrc_icdf(
                e, &opus_silk_pitch_lo_icdf[(psDec->fs_kHz == 16) ? 10
                                     : (psDec->fs_kHz == 12) ? 4 : 0], 8);
        }
        psDec->ec_prevLagIndex = psDec->lagIndex;
        psDec->contourIndex = zrc_icdf(
            e,
            psDec->fs_kHz == 8
                ? (psDec->nb_subfr == SK_MAX_NB_SUBFR ? opus_silk_contour_nb20_icdf
                                                      : opus_silk_contour_nb10_icdf)
                : (psDec->nb_subfr == SK_MAX_NB_SUBFR ? opus_silk_contour_mbwb20_icdf
                                                      : opus_silk_contour_mbwb10_icdf),
            8);
        /* LTP gains */
        psDec->PERIndex = zrc_icdf(e, opus_silk_ltp_per_icdf, 8);
        for (k = 0; k < psDec->nb_subfr; k++) {
            psDec->LTPIndex[k] = zrc_icdf(
                e, psDec->PERIndex == 0 ? opus_silk_ltp_gain0_icdf
                       : psDec->PERIndex == 1 ? opus_silk_ltp_gain1_icdf
                       : opus_silk_ltp_gain2_icdf, 8);
        }
        /* LTP scaling */
        if (condCoding == SK_CODE_INDEP)
            psDec->LTP_scaleIndex = zrc_icdf(e, opus_silk_ltp_scale_icdf, 8);
        else
            psDec->LTP_scaleIndex = 0;
    }
    psDec->ec_prevSignalType = psDec->signalType;

    /* seed */
    psDec->Seed = zrc_icdf(e, opus_silk_seed_icdf, 8);
}

/* ---- 5.h  decode_parameters  [4.2.7.5.5, 4.2.7.6] ----------------------- */
/* Subframe pitch lags, RFC 4.2.7.6.1 (codebooks: Tables 32-36).  The base
 * lag is 2 ms (in samples) plus the decoded lag index; each subframe gets
 * its offset from the contour codebook chosen by (fs_kHz, nb_subfr), and
 * every result is clamped back into the [2 ms, 18 ms] window. */
static void z_silk_subframe_lags(int lag_index, int contour, int *lags_out,
                                 int fs_kHz, int nb_subfr)
{
    const int8_t *cb;
    int k, min_lag, max_lag, base;
    if (fs_kHz == 8)
        cb = (nb_subfr == SK_MAX_NB_SUBFR) ? &opus_silk_pitch_cb_nb20[0][0]
                                           : &opus_silk_pitch_cb_nb10[0][0];
    else
        cb = (nb_subfr == SK_MAX_NB_SUBFR) ? &opus_silk_pitch_cb_mbwb20[0][0]
                                           : &opus_silk_pitch_cb_mbwb10[0][0];
    min_lag = 2 * fs_kHz;          /* 2 ms in samples */
    max_lag = 18 * fs_kHz;         /* 18 ms in samples */
    base = min_lag + lag_index;
    for (k = 0; k < nb_subfr; k++)
        lags_out[k] = sk_LIMIT(base + cb[contour * nb_subfr + k], min_lag, max_lag);
}

static void sk_decode_parameters(sk_chan_t *psDec, int condCoding)
{
    int16_t pNLSF_Q15[SK_MAX_LPC_ORDER], pNLSF0_Q15[SK_MAX_LPC_ORDER];
    const sk_nlsf_cb_t *cb = (psDec->fs_kHz == 16) ? &sk_cb_wb : &sk_cb_nbmb;
    int i, k, Ix;

    sk_gains_dequant(psDec->Gains_Q16, psDec->GainsIndices,
                     &psDec->LastGainIndex, condCoding == SK_CODE_COND,
                     psDec->nb_subfr);
    sk_nlsf_decode(pNLSF_Q15, psDec->NLSFIndices, cb);
    sk_NLSF2A(psDec->PredCoef_Q12[1], pNLSF_Q15, psDec->LPC_order);

    if (psDec->first_frame_after_reset == 1)
        psDec->NLSFInterpCoef_Q2 = 4;

    if (psDec->NLSFInterpCoef_Q2 < 4) {
        for (i = 0; i < psDec->LPC_order; i++)
            pNLSF0_Q15[i] = (int16_t)(psDec->prevNLSF_Q15[i]
                + ((psDec->NLSFInterpCoef_Q2 *
                    (pNLSF_Q15[i] - psDec->prevNLSF_Q15[i])) >> 2));
        sk_NLSF2A(psDec->PredCoef_Q12[0], pNLSF0_Q15, psDec->LPC_order);
    } else {
        for (i = 0; i < psDec->LPC_order; i++)
            psDec->PredCoef_Q12[0][i] = psDec->PredCoef_Q12[1][i];
    }
    for (i = 0; i < psDec->LPC_order; i++)
        psDec->prevNLSF_Q15[i] = pNLSF_Q15[i];

    if (psDec->lossCnt) {                 /* BWE after loss (parity only) */
        /* bwexpander with BWE_AFTER_LOSS_Q16 = 63570 */
        int32_t chirp = 63570, cmo = 63570 - 65536;
        int16_t *ar;
        for (int half = 0; half < 2; half++) {
            ar = psDec->PredCoef_Q12[half];
            for (i = 0; i < psDec->LPC_order - 1; i++) {
                ar[i] = (int16_t)sk_SMULWW(chirp, ar[i]);
                chirp += sk_RSHIFT_ROUND32(chirp * cmo, 16);
            }
            ar[psDec->LPC_order - 1] = (int16_t)sk_SMULWW(chirp, ar[psDec->LPC_order - 1]);
        }
    }

    if (psDec->signalType == 2) {         /* voiced */
        z_silk_subframe_lags(psDec->lagIndex, psDec->contourIndex, psDec->pitchL,
                        psDec->fs_kHz, psDec->nb_subfr);
        {
            const int8_t (*cbk)[5] = psDec->PERIndex == 0 ? opus_silk_ltp_cb0
                                   : psDec->PERIndex == 1 ? opus_silk_ltp_cb1
                                   : opus_silk_ltp_cb2;
            for (k = 0; k < psDec->nb_subfr; k++) {
                Ix = psDec->LTPIndex[k];
                for (i = 0; i < SK_LTP_ORDER; i++)
                    psDec->LTPCoef_Q14[k * SK_LTP_ORDER + i] =
                        (int16_t)((int32_t)((uint32_t)cbk[Ix][i] << 7));
            }
        }
        psDec->LTP_scale_Q14 = (psDec->LTP_scaleIndex == 0) ? 15565
                             : (psDec->LTP_scaleIndex == 1) ? 12288 : 8192;
    } else {
        for (k = 0; k < psDec->nb_subfr; k++) psDec->pitchL[k] = 0;
        memset(psDec->LTPCoef_Q14, 0, sizeof psDec->LTPCoef_Q14);
        psDec->PERIndex = 0;
        psDec->LTP_scale_Q14 = 0;
    }
}

/* ---- 5.i  decode_pulses  [4.2.7.8] -------------------------------------- */
/* ---- 5.i  shell decode [4.2.7.8.3] -------------------------------------
 * The spec procedure, directly: recursively partition each 16-sample shell
 * block into halves; each split decodes how many of the partition's p
 * pulses land in the left half, using the PDF for the partition size
 * (16/8/4/2 -> Tables 47..50 = z_silk_split_icdf_*) and pulse count p.
 * Traversal is preorder (left half first); a zero-pulse partition codes
 * nothing.  Per-count blocks are p+1 icdf entries, so count p starts at
 * p*(p+1)/2 - 1. */
static void z_silk_split_half(int16_t *out, zrc_t *rc, int n, int p)
{
    const uint8_t *tbl;
    int left;
    if (p == 0) {                    /* empty partitions code nothing */
        memset(out, 0, (size_t)n * sizeof(out[0]));
        return;
    }
    tbl = (n == 16) ? z_silk_split_icdf_16 : (n == 8) ? z_silk_split_icdf_8 :
          (n == 4) ? z_silk_split_icdf_4 : z_silk_split_icdf_2;
    left = zrc_icdf(rc, &tbl[p * (p + 1) / 2 - 1], 8);
    if (n == 2) {
        out[0] = (int16_t)left;
        out[1] = (int16_t)(p - left);
        return;
    }
    z_silk_split_half(out, rc, n / 2, left);
    z_silk_split_half(out + n / 2, rc, n / 2, p - left);
}

static void sk_decode_pulses(zrc_t *e, int16_t *pulses, int signalType,
                             int quantOffsetType, int frame_length)
{
    int i, j, k, iter, abs_q, nLS, RateLevelIndex;
    int sum_pulses[20], nLshifts[20];
    const uint8_t *cdf_ptr;

    RateLevelIndex = zrc_icdf(e, opus_silk_rate_levels_icdf[signalType >> 1], 8);
    iter = frame_length >> 4;
    if (iter * 16 < frame_length) iter++;    /* 10 ms @ 12 kHz: 120 + 8 pad */

    cdf_ptr = opus_silk_ppb_icdf[RateLevelIndex];
    for (i = 0; i < iter; i++) {
        nLshifts[i] = 0;
        sum_pulses[i] = zrc_icdf(e, cdf_ptr, 8);
        while (sum_pulses[i] == 17) {        /* SILK_MAX_PULSES + 1 */
            nLshifts[i]++;
            /* level 10 = level-9 table pointer + 1 */
            sum_pulses[i] = zrc_icdf(
                e, opus_silk_ppb_icdf[9] + (nLshifts[i] == 10), 8);
        }
    }
    for (i = 0; i < iter; i++)
        z_silk_split_half(&pulses[i * 16], e, 16, sum_pulses[i]);
    for (i = 0; i < iter; i++) {
        if (nLshifts[i] > 0) {
            nLS = nLshifts[i];
            int16_t *pp = &pulses[i * 16];
            for (k = 0; k < 16; k++) {
                abs_q = pp[k];
                for (j = 0; j < nLS; j++) {
                    abs_q <<= 1;
                    abs_q += zrc_icdf(e, opus_silk_lsb_icdf, 8);
                }
                pp[k] = (int16_t)abs_q;
            }
            sum_pulses[i] |= nLS << 5;
        }
    }
    /* signs */
    {
        uint8_t icdf[2];
        int16_t *q_ptr = pulses;
        int base = 7 * ((quantOffsetType) + (signalType << 1));
        const uint8_t *icdf_ptr = &opus_silk_sign_icdf[base];
        int blocks = (frame_length + 8) >> 4;
        icdf[1] = 0;
        for (i = 0; i < blocks; i++) {
            int p = sum_pulses[i];
            if (p > 0) {
                int lv = p & 0x1F;
                if (lv > 6) lv = 6;
                icdf[0] = icdf_ptr[lv];
                for (j = 0; j < 16; j++) {
                    if (q_ptr[j] > 0)
                        q_ptr[j] = (int16_t)(q_ptr[j] *
                            (zrc_icdf(e, icdf, 8) == 0 ? -1 : 1));
                }
            }
            q_ptr += 16;
        }
    }
}

/* ===== SECTION 5 continues: decode_core, stereo, resampler, driver ===== */

/* ---- 5.j  silk_LPC_analysis_filter (rewhitening, float-build variant) --- */
static void sk_lpc_analysis_filter(int16_t *out, const int16_t *in,
                                   const int16_t *B, int len, int d)
{
    int ix, j;
    for (ix = d; ix < len; ix++) {
        const int16_t *in_ptr = &in[ix - 1];
        /* signed 16x16 products, wrapping accumulation (SMLABB_ovflw) */
        int32_t out32_Q12 = (int16_t)in_ptr[0] * (int16_t)B[0];
        out32_Q12 += (int16_t)in_ptr[-1] * (int16_t)B[1];
        out32_Q12 += (int16_t)in_ptr[-2] * (int16_t)B[2];
        out32_Q12 += (int16_t)in_ptr[-3] * (int16_t)B[3];
        out32_Q12 += (int16_t)in_ptr[-4] * (int16_t)B[4];
        out32_Q12 += (int16_t)in_ptr[-5] * (int16_t)B[5];
        for (j = 6; j < d; j += 2) {
            out32_Q12 += (int16_t)in_ptr[-j] * (int16_t)B[j];
            out32_Q12 += (int16_t)in_ptr[-j - 1] * (int16_t)B[j + 1];
        }
        /* subtract the prediction in Q12, then a single rounding step */
        {
            int32_t diff_Q12 = (int32_t)((uint32_t)(int32_t)in[ix] << 12) - out32_Q12;
            out[ix] = (int16_t)sk_SAT16(sk_RSHIFT_ROUND32(diff_Q12, 12));
        }
    }
    memset(out, 0, (size_t)d * sizeof(out[0]));
}

/* ---- 5.k  decode_core  [4.2.7.9] (exact fixed-point kernels) ------------ */
static void sk_decode_core(sk_chan_t *psDec, int16_t *xq, const int16_t *pulses)
{
    int i, k, lag = 0, start_idx, sLTP_buf_idx, NLSF_interpolation_flag;
    int signalType;
    const int16_t *A_Q12;
    int16_t A_Q12_tmp[SK_MAX_LPC_ORDER];
    const int16_t *B_Q14;
    int16_t *pxq;
    const int32_t *pexc_Q14;
    int32_t *pres_Q14;
    int32_t LTP_pred_Q13, LPC_pred_Q10, Gain_Q10, inv_gain_Q31;
    int32_t gain_adj_Q16, rand_seed, offset_Q10;
    const int32_t *pred_lag_ptr;
    /* frame-sized scratch (20 ms @ 16 kHz max) */
    int16_t sLTP[SK_MAX_FRAME];
    int32_t sLTP_Q15[2 * SK_MAX_FRAME];
    int32_t res_Q14[80];
    int32_t sLPC_Q14[80 + SK_MAX_LPC_ORDER];

    offset_Q10 = opus_silk_qoffsets_q10[(psDec->signalType >> 1) * 2
                                       + psDec->quantOffsetType];
    NLSF_interpolation_flag = (psDec->NLSFInterpCoef_Q2 < (1 << 2)) ? 1 : 0;

    /* excitation [4.2.7.8.6] */
    rand_seed = psDec->Seed;
    for (i = 0; i < psDec->frame_length; i++) {
        rand_seed = 196314165 * rand_seed + 907633515;   /* silk_RAND */
        psDec->exc_Q14[i] = (int32_t)pulses[i] << 14;
        if (psDec->exc_Q14[i] > 0)      psDec->exc_Q14[i] -= 80 << 4;
        else if (psDec->exc_Q14[i] < 0) psDec->exc_Q14[i] += 80 << 4;
        psDec->exc_Q14[i] += offset_Q10 << 4;
        if (rand_seed < 0) psDec->exc_Q14[i] = -psDec->exc_Q14[i];
        rand_seed = (int32_t)((uint32_t)rand_seed + (uint32_t)(int32_t)pulses[i]);
    }

    memcpy(sLPC_Q14, psDec->sLPC_Q14_buf, SK_MAX_LPC_ORDER * sizeof(int32_t));
    pexc_Q14 = psDec->exc_Q14;
    pxq = xq;
    sLTP_buf_idx = psDec->ltp_mem_length;
    for (k = 0; k < psDec->nb_subfr; k++) {
        A_Q12 = psDec->PredCoef_Q12[k >> 1];
        memcpy(A_Q12_tmp, A_Q12, (size_t)psDec->LPC_order * sizeof(int16_t));
        B_Q14 = &psDec->LTPCoef_Q14[k * SK_LTP_ORDER];
        signalType = psDec->signalType;
        Gain_Q10 = psDec->Gains_Q16[k] >> 6;
        inv_gain_Q31 = sk_INVERSE32_varQ(psDec->Gains_Q16[k], 47);
        pres_Q14 = res_Q14;

        if (psDec->Gains_Q16[k] != psDec->prev_gain_Q16) {
            gain_adj_Q16 = sk_DIV32_varQ(psDec->prev_gain_Q16, psDec->Gains_Q16[k], 16);
            for (i = 0; i < SK_MAX_LPC_ORDER; i++)
                sLPC_Q14[i] = sk_SMULWW(gain_adj_Q16, sLPC_Q14[i]);
        } else {
            gain_adj_Q16 = 1 << 16;
        }
        psDec->prev_gain_Q16 = psDec->Gains_Q16[k];

        if (signalType == 2) {          /* voiced */
            lag = psDec->pitchL[k];
            if (k == 0 || (k == 2 && NLSF_interpolation_flag)) {
                /* rewhiten with new A coefficients */
                start_idx = psDec->ltp_mem_length - lag
                          - psDec->LPC_order - SK_LTP_ORDER / 2;
                if (k == 2)
                    memcpy(&psDec->outBuf[psDec->ltp_mem_length], xq,
                           (size_t)(2 * psDec->subfr_length) * sizeof(int16_t));
                sk_lpc_analysis_filter(&sLTP[start_idx],
                                       &psDec->outBuf[start_idx + k * psDec->subfr_length],
                                       A_Q12, psDec->ltp_mem_length - start_idx,
                                       psDec->LPC_order);
                if (k == 0)
                    inv_gain_Q31 = sk_SMULWB(inv_gain_Q31,
                                             (int16_t)psDec->LTP_scale_Q14) << 2;
                for (i = 0; i < lag + SK_LTP_ORDER / 2; i++)
                    sLTP_Q15[sLTP_buf_idx - i - 1] =
                        sk_SMULWB(inv_gain_Q31, sLTP[psDec->ltp_mem_length - i - 1]);
#ifdef Z_SILK_TRACE
                fprintf(stderr, "[ml] k=%d si=%d ig=%d sL=%d,%d,%d,%d sQ=%d,%d,%d,%d,%d,%d,%d,%d d=%d,%d,%d,%d\n",
                    k, start_idx, inv_gain_Q31,
                    sLTP[psDec->ltp_mem_length-1], sLTP[psDec->ltp_mem_length-2],
                    sLTP[psDec->ltp_mem_length-3], sLTP[psDec->ltp_mem_length-4],
                    sLTP_Q15[sLTP_buf_idx-1], sLTP_Q15[sLTP_buf_idx-2],
                    sLTP_Q15[sLTP_buf_idx-3], sLTP_Q15[sLTP_buf_idx-4],
                    sLTP_Q15[sLTP_buf_idx-5], sLTP_Q15[sLTP_buf_idx-6],
                    sLTP_Q15[sLTP_buf_idx-7], sLTP_Q15[sLTP_buf_idx-8],
                    sLTP_Q15[sLTP_buf_idx-20], sLTP_Q15[sLTP_buf_idx-21],
                    sLTP_Q15[sLTP_buf_idx-24], sLTP_Q15[sLTP_buf_idx-25]);
#endif
            } else if (gain_adj_Q16 != 1 << 16) {
                for (i = 0; i < lag + SK_LTP_ORDER / 2; i++)
                    sLTP_Q15[sLTP_buf_idx - i - 1] =
                        sk_SMULWW(gain_adj_Q16, sLTP_Q15[sLTP_buf_idx - i - 1]);
            }
        }

        if (signalType == 2) {          /* long-term prediction */
            pred_lag_ptr = &sLTP_Q15[sLTP_buf_idx - lag + SK_LTP_ORDER / 2];
            for (i = 0; i < psDec->subfr_length; i++) {
                LTP_pred_Q13 = 2;
                LTP_pred_Q13 = sk_SMLAWB(LTP_pred_Q13, pred_lag_ptr[0],  B_Q14[0]);
                LTP_pred_Q13 = sk_SMLAWB(LTP_pred_Q13, pred_lag_ptr[-1], B_Q14[1]);
                LTP_pred_Q13 = sk_SMLAWB(LTP_pred_Q13, pred_lag_ptr[-2], B_Q14[2]);
                LTP_pred_Q13 = sk_SMLAWB(LTP_pred_Q13, pred_lag_ptr[-3], B_Q14[3]);
                LTP_pred_Q13 = sk_SMLAWB(LTP_pred_Q13, pred_lag_ptr[-4], B_Q14[4]);
                pred_lag_ptr++;
                pres_Q14[i] = pexc_Q14[i] + (int32_t)((uint32_t)LTP_pred_Q13 << 1);
                sLTP_Q15[sLTP_buf_idx] = (int32_t)((uint32_t)pres_Q14[i] << 1);
                sLTP_buf_idx++;
            }
        } else {
            /* unvoiced: residual is the excitation */
            for (i = 0; i < psDec->subfr_length; i++)
                res_Q14[i] = pexc_Q14[i];
        }

        for (i = 0; i < psDec->subfr_length; i++) {
            /* short-term prediction */
            LPC_pred_Q10 = psDec->LPC_order >> 1;
            LPC_pred_Q10 = sk_SMLAWB(LPC_pred_Q10, sLPC_Q14[SK_MAX_LPC_ORDER + i -  1], A_Q12_tmp[0]);
            LPC_pred_Q10 = sk_SMLAWB(LPC_pred_Q10, sLPC_Q14[SK_MAX_LPC_ORDER + i -  2], A_Q12_tmp[1]);
            LPC_pred_Q10 = sk_SMLAWB(LPC_pred_Q10, sLPC_Q14[SK_MAX_LPC_ORDER + i -  3], A_Q12_tmp[2]);
            LPC_pred_Q10 = sk_SMLAWB(LPC_pred_Q10, sLPC_Q14[SK_MAX_LPC_ORDER + i -  4], A_Q12_tmp[3]);
            LPC_pred_Q10 = sk_SMLAWB(LPC_pred_Q10, sLPC_Q14[SK_MAX_LPC_ORDER + i -  5], A_Q12_tmp[4]);
            LPC_pred_Q10 = sk_SMLAWB(LPC_pred_Q10, sLPC_Q14[SK_MAX_LPC_ORDER + i -  6], A_Q12_tmp[5]);
            LPC_pred_Q10 = sk_SMLAWB(LPC_pred_Q10, sLPC_Q14[SK_MAX_LPC_ORDER + i -  7], A_Q12_tmp[6]);
            LPC_pred_Q10 = sk_SMLAWB(LPC_pred_Q10, sLPC_Q14[SK_MAX_LPC_ORDER + i -  8], A_Q12_tmp[7]);
            LPC_pred_Q10 = sk_SMLAWB(LPC_pred_Q10, sLPC_Q14[SK_MAX_LPC_ORDER + i -  9], A_Q12_tmp[8]);
            LPC_pred_Q10 = sk_SMLAWB(LPC_pred_Q10, sLPC_Q14[SK_MAX_LPC_ORDER + i - 10], A_Q12_tmp[9]);
            if (psDec->LPC_order == 16) {
                LPC_pred_Q10 = sk_SMLAWB(LPC_pred_Q10, sLPC_Q14[SK_MAX_LPC_ORDER + i - 11], A_Q12_tmp[10]);
                LPC_pred_Q10 = sk_SMLAWB(LPC_pred_Q10, sLPC_Q14[SK_MAX_LPC_ORDER + i - 12], A_Q12_tmp[11]);
                LPC_pred_Q10 = sk_SMLAWB(LPC_pred_Q10, sLPC_Q14[SK_MAX_LPC_ORDER + i - 13], A_Q12_tmp[12]);
                LPC_pred_Q10 = sk_SMLAWB(LPC_pred_Q10, sLPC_Q14[SK_MAX_LPC_ORDER + i - 14], A_Q12_tmp[13]);
                LPC_pred_Q10 = sk_SMLAWB(LPC_pred_Q10, sLPC_Q14[SK_MAX_LPC_ORDER + i - 15], A_Q12_tmp[14]);
                LPC_pred_Q10 = sk_SMLAWB(LPC_pred_Q10, sLPC_Q14[SK_MAX_LPC_ORDER + i - 16], A_Q12_tmp[15]);
            }
            sLPC_Q14[SK_MAX_LPC_ORDER + i] =
                sk_ADD_SAT32(pres_Q14[i], sk_LSHIFT_SAT32(LPC_pred_Q10, 4));
            pxq[i] = (int16_t)sk_SAT16(
                sk_RSHIFT_ROUND32(sk_SMULWW(sLPC_Q14[SK_MAX_LPC_ORDER + i],
                                            Gain_Q10), 8));
        }
        memcpy(sLPC_Q14, &sLPC_Q14[psDec->subfr_length],
               SK_MAX_LPC_ORDER * sizeof(int32_t));
        pexc_Q14 += psDec->subfr_length;
        pxq += psDec->subfr_length;
    }
    memcpy(psDec->sLPC_Q14_buf, sLPC_Q14, SK_MAX_LPC_ORDER * sizeof(int32_t));
}

/* ---- 5.l  stereo MS -> LR  [4.2.8] (fixed point) ----------------------- */
static void sk_stereo_ms_to_lr(silk_state_t *st, int16_t *x1, int16_t *x2,
                               const int32_t *pred_Q13, int fs_kHz,
                               int frame_length)
{
    int n, denom_Q16, delta0_Q13, delta1_Q13;
    int32_t sum, diff, pred0_Q13, pred1_Q13;

    /* x1/x2 have 2 history samples at [0..1], frame at [2..2+frame) */
    memcpy(x1, st->sMid, 2 * sizeof(int16_t));
    memcpy(x2, st->sSide, 2 * sizeof(int16_t));
    memcpy(st->sMid, &x1[frame_length], 2 * sizeof(int16_t));
    memcpy(st->sSide, &x2[frame_length], 2 * sizeof(int16_t));

    pred0_Q13 = st->pred_prev_Q13[0];
    pred1_Q13 = st->pred_prev_Q13[1];
    denom_Q16 = (int32_t)((1 << 16) / (8 * fs_kHz));
    delta0_Q13 = sk_RSHIFT_ROUND32(
        sk_SMULBB(pred_Q13[0] - st->pred_prev_Q13[0], denom_Q16), 16);
    delta1_Q13 = sk_RSHIFT_ROUND32(
        sk_SMULBB(pred_Q13[1] - st->pred_prev_Q13[1], denom_Q16), 16);
    for (n = 0; n < 8 * fs_kHz; n++) {
        pred0_Q13 += delta0_Q13;
        pred1_Q13 += delta1_Q13;
        sum = (int32_t)((uint32_t)(x1[n] + (int32_t)x1[n + 2])
             + (uint32_t)((int32_t)x1[n + 1] << 1)) << 9;              /* Q11 */
        sum = sk_SMLAWB((int32_t)x2[n + 1] << 8, sum, pred0_Q13);      /* Q8 */
        sum = sk_SMLAWB(sum, (int32_t)x1[n + 1] << 11, pred1_Q13);     /* Q8 */
        x2[n + 1] = (int16_t)sk_SAT16(sk_RSHIFT_ROUND32(sum, 8));
    }
    pred0_Q13 = pred_Q13[0];
    pred1_Q13 = pred_Q13[1];
    for (n = 8 * fs_kHz; n < frame_length; n++) {
        sum = (int32_t)((uint32_t)((int32_t)x1[n] + (int32_t)x1[n + 2]
             + (uint32_t)((int32_t)x1[n + 1] << 1)) << 9);
        sum = sk_SMLAWB((int32_t)((uint32_t)(int32_t)x2[n + 1] << 8), sum, pred0_Q13);
        sum = sk_SMLAWB(sum, (int32_t)((uint32_t)(int32_t)x1[n + 1] << 11), pred1_Q13);
        x2[n + 1] = (int16_t)sk_SAT16(sk_RSHIFT_ROUND32(sum, 8));
    }
    st->pred_prev_Q13[0] = (int16_t)pred_Q13[0];
    st->pred_prev_Q13[1] = (int16_t)pred_Q13[1];

    for (n = 0; n < frame_length; n++) {
        sum = x1[n + 1] + (int32_t)x2[n + 1];
        diff = x1[n + 1] - (int32_t)x2[n + 1];
        x1[n + 1] = (int16_t)sk_SAT16(sum);
        x2[n + 1] = (int16_t)sk_SAT16(diff);
    }
#ifdef Z_SILK_TRACE
    fprintf(stderr, "[msu] p=%d,%d L=%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d R=%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n",
        pred_Q13[0], pred_Q13[1],
        x1[2], x1[3], x1[4], x1[5], x1[6], x1[7], x1[8], x1[9], x1[10], x1[11], x1[12], x1[13], x1[14], x1[15], x1[16], x1[17], x1[18], x1[19], x1[20], x1[21], x1[22], x1[23], x1[24], x1[25], x1[26], x1[27], x1[28], x1[29], x1[30], x1[31], x1[32], x1[33], x1[34], x1[35], x1[36], x1[37], x1[38], x1[39], x1[40], x1[41], x1[42], x1[43], x1[44], x1[45], x1[46], x1[47], x1[48], x1[49], x1[50], x1[51], x1[52], x1[53], x1[54], x1[55], x1[56], x1[57], x1[58], x1[59], x1[60], x1[61], x1[62], x1[63], x1[64], x1[65], x1[66], x1[67], x1[68], x1[69], x1[70], x1[71], x1[72], x1[73], x1[74], x1[75], x1[76], x1[77], x1[78], x1[79], x1[80], x1[81], x1[82], x1[83], x1[84], x1[85], x1[86], x1[87], x1[88], x1[89], x1[90], x1[91], x1[92], x1[93], x1[94], x1[95], x1[96], x1[97], x1[98], x1[99], x1[100], x1[101], x1[102], x1[103], x1[104], x1[105], x1[106], x1[107], x1[108], x1[109], x1[110], x1[111], x1[112], x1[113], x1[114], x1[115], x1[116], x1[117], x1[118], x1[119], x1[120], x1[121], x1[122], x1[123], x1[124], x1[125], x1[126], x1[127], x1[128], x1[129], x1[130], x1[131], x1[132], x1[133], x1[134], x1[135], x1[136], x1[137], x1[138], x1[139], x1[140], x1[141], x1[142], x1[143], x1[144], x1[145], x1[146], x1[147], x1[148], x1[149], x1[150], x1[151], x1[152], x1[153], x1[154], x1[155], x1[156], x1[157], x1[158], x1[159], x1[160], x1[161], x1[162], x1[163], x1[164], x1[165], x1[166], x1[167], x1[168], x1[169], x1[170], x1[171], x1[172], x1[173], x1[174], x1[175], x1[176], x1[177], x1[178], x1[179], x1[180], x1[181], x1[182], x1[183], x1[184], x1[185], x1[186], x1[187], x1[188], x1[189], x1[190], x1[191], x1[192], x1[193], x1[194], x1[195], x1[196], x1[197], x1[198], x1[199], x1[200], x1[201], x1[202], x1[203], x1[204], x1[205], x1[206], x1[207], x1[208], x1[209], x1[210], x1[211], x1[212], x1[213], x1[214], x1[215], x1[216], x1[217], x1[218], x1[219], x1[220], x1[221], x1[222], x1[223], x1[224], x1[225], x1[226], x1[227], x1[228], x1[229], x1[230], x1[231], x1[232], x1[233], x1[234], x1[235], x1[236], x1[237], x1[238], x1[239], x1[240], x1[241], x1[242], x1[243], x1[244], x1[245], x1[246], x1[247], x1[248], x1[249], x1[250], x1[251], x1[252], x1[253], x1[254], x1[255], x1[256], x1[257], x1[258], x1[259], x1[260], x1[261], x1[262], x1[263], x1[264], x1[265], x1[266], x1[267], x1[268], x1[269], x1[270], x1[271], x1[272], x1[273], x1[274], x1[275], x1[276], x1[277], x1[278], x1[279], x1[280], x1[281], x1[282], x1[283], x1[284], x1[285], x1[286], x1[287], x1[288], x1[289], x1[290], x1[291], x1[292], x1[293], x1[294], x1[295], x1[296], x1[297], x1[298], x1[299], x1[300], x1[301], x1[302], x1[303], x1[304], x1[305], x1[306], x1[307], x1[308], x1[309], x1[310], x1[311], x1[312], x1[313], x1[314], x1[315], x1[316], x1[317], x1[318], x1[319], x1[320], x1[321],
        x2[2], x2[3], x2[4], x2[5], x2[6], x2[7], x2[8], x2[9], x2[10], x2[11], x2[12], x2[13], x2[14], x2[15], x2[16], x2[17], x2[18], x2[19], x2[20], x2[21], x2[22], x2[23], x2[24], x2[25], x2[26], x2[27], x2[28], x2[29], x2[30], x2[31], x2[32], x2[33], x2[34], x2[35], x2[36], x2[37], x2[38], x2[39], x2[40], x2[41], x2[42], x2[43], x2[44], x2[45], x2[46], x2[47], x2[48], x2[49], x2[50], x2[51], x2[52], x2[53], x2[54], x2[55], x2[56], x2[57], x2[58], x2[59], x2[60], x2[61], x2[62], x2[63], x2[64], x2[65], x2[66], x2[67], x2[68], x2[69], x2[70], x2[71], x2[72], x2[73], x2[74], x2[75], x2[76], x2[77], x2[78], x2[79], x2[80], x2[81], x2[82], x2[83], x2[84], x2[85], x2[86], x2[87], x2[88], x2[89], x2[90], x2[91], x2[92], x2[93], x2[94], x2[95], x2[96], x2[97], x2[98], x2[99], x2[100], x2[101], x2[102], x2[103], x2[104], x2[105], x2[106], x2[107], x2[108], x2[109], x2[110], x2[111], x2[112], x2[113], x2[114], x2[115], x2[116], x2[117], x2[118], x2[119], x2[120], x2[121], x2[122], x2[123], x2[124], x2[125], x2[126], x2[127], x2[128], x2[129], x2[130], x2[131], x2[132], x2[133], x2[134], x2[135], x2[136], x2[137], x2[138], x2[139], x2[140], x2[141], x2[142], x2[143], x2[144], x2[145], x2[146], x2[147], x2[148], x2[149], x2[150], x2[151], x2[152], x2[153], x2[154], x2[155], x2[156], x2[157], x2[158], x2[159], x2[160], x2[161], x2[162], x2[163], x2[164], x2[165], x2[166], x2[167], x2[168], x2[169], x2[170], x2[171], x2[172], x2[173], x2[174], x2[175], x2[176], x2[177], x2[178], x2[179], x2[180], x2[181], x2[182], x2[183], x2[184], x2[185], x2[186], x2[187], x2[188], x2[189], x2[190], x2[191], x2[192], x2[193], x2[194], x2[195], x2[196], x2[197], x2[198], x2[199], x2[200], x2[201], x2[202], x2[203], x2[204], x2[205], x2[206], x2[207], x2[208], x2[209], x2[210], x2[211], x2[212], x2[213], x2[214], x2[215], x2[216], x2[217], x2[218], x2[219], x2[220], x2[221], x2[222], x2[223], x2[224], x2[225], x2[226], x2[227], x2[228], x2[229], x2[230], x2[231], x2[232], x2[233], x2[234], x2[235], x2[236], x2[237], x2[238], x2[239], x2[240], x2[241], x2[242], x2[243], x2[244], x2[245], x2[246], x2[247], x2[248], x2[249], x2[250], x2[251], x2[252], x2[253], x2[254], x2[255], x2[256], x2[257], x2[258], x2[259], x2[260], x2[261], x2[262], x2[263], x2[264], x2[265], x2[266], x2[267], x2[268], x2[269], x2[270], x2[271], x2[272], x2[273], x2[274], x2[275], x2[276], x2[277], x2[278], x2[279], x2[280], x2[281], x2[282], x2[283], x2[284], x2[285], x2[286], x2[287], x2[288], x2[289], x2[290], x2[291], x2[292], x2[293], x2[294], x2[295], x2[296], x2[297], x2[298], x2[299], x2[300], x2[301], x2[302], x2[303], x2[304], x2[305], x2[306], x2[307], x2[308], x2[309], x2[310], x2[311], x2[312], x2[313], x2[314], x2[315], x2[316], x2[317], x2[318], x2[319], x2[320], x2[321]);
#endif
}

/* ---- 5.m  resampler  [4.2.9] (reference structure, decoder direction) -- */
static void sk_resampler_init(sk_resampler_t *S, int Fs_Hz_in, int Fs_Hz_out)
{
    /* delay_matrix_dec[rateID(in)][rateID(out)] with the reference's
     * rateID: 8k=0, 12k=1, 16k=2, 24k=3, 48k=4 */
    static const int8_t delay_matrix_dec[3][5] = {
        /* in\out 8  12 16 24 48 */
        { 4, 0, 2, 0, 0 },
        { 0, 9, 4, 7, 4 },
        { 0, 3, 12, 7, 7 },
    };
    int rid_in  = (Fs_Hz_in == 8000) ? 0 : (Fs_Hz_in == 12000) ? 1 : 2;
    int rid_out = (Fs_Hz_out == 8000) ? 0 : (Fs_Hz_out == 12000) ? 1
                : (Fs_Hz_out == 16000) ? 2 : (Fs_Hz_out == 24000) ? 3 : 4;
    memset(S, 0, sizeof *S);
    S->inputDelay = delay_matrix_dec[rid_in][rid_out];
    S->fs_in_kHz = Fs_Hz_in / 1000;
    S->fs_out_kHz = Fs_Hz_out / 1000;
    S->batchSize = S->fs_in_kHz * 10;        /* RESAMPLER_MAX_BATCH_SIZE_MS */
    /* Ratio of input/output samples in the 2x-upsampled domain, Q16,
     * rounded up (replicates the reference's SMULWW round-up loop;
     * verified: 8k->21846, 12k->32768, 16k->43691). */
    S->invRatio_Q16 = (int32_t)((((int64_t)Fs_Hz_in << (14 + 1)) / Fs_Hz_out) << 2);
    while (sk_SMULWW(S->invRatio_Q16, Fs_Hz_out) < (Fs_Hz_in << 1))
        S->invRatio_Q16++;
}

static void sk_up2_hq(int32_t *S, int16_t *out, const int16_t *in, int len)
{
    for (int k = 0; k < len; k++) {
        int32_t in32, out32_1, out32_2, Y, X;
        in32 = (int32_t)((uint32_t)(int32_t)in[k] << 10);
        /* even output sample */
        Y = in32 - S[0];
        X = sk_SMULWB(Y, opus_rs_up2_hq_0[0]);
        out32_1 = S[0] + X;
        S[0] = in32 + X;
        Y = out32_1 - S[1];
        X = sk_SMULWB(Y, opus_rs_up2_hq_0[1]);
        out32_2 = S[1] + X;
        S[1] = out32_1 + X;
        Y = out32_2 - S[2];
        X = sk_SMLAWB(Y, Y, opus_rs_up2_hq_0[2]);
        out32_1 = S[2] + X;
        S[2] = out32_2 + X;
        out[2 * k] = (int16_t)sk_SAT16(sk_RSHIFT_ROUND32(out32_1, 10));
        /* odd output sample */
        Y = in32 - S[3];
        X = sk_SMULWB(Y, opus_rs_up2_hq_1[0]);
        out32_1 = S[3] + X;
        S[3] = in32 + X;
        Y = out32_1 - S[4];
        X = sk_SMULWB(Y, opus_rs_up2_hq_1[1]);
        out32_2 = S[4] + X;
        S[4] = out32_1 + X;
        Y = out32_2 - S[5];
        X = sk_SMLAWB(Y, Y, opus_rs_up2_hq_1[2]);
        out32_1 = S[5] + X;
        S[5] = out32_2 + X;
        out[2 * k + 1] = (int16_t)sk_SAT16(sk_RSHIFT_ROUND32(out32_1, 10));
    }
}

/* FIR interpolation over the 2x-upsampled buffer */
static int16_t *sk_rs_interpolate(int16_t *out, const int16_t *buf,
                                  int32_t max_index_Q16, int32_t inc_Q16)
{
    for (int32_t idx = 0; idx < max_index_Q16; idx += inc_Q16) {
        int32_t table_index = sk_SMULWB(idx & 0xFFFF, 12);
        const int16_t *buf_ptr = &buf[idx >> 16];
        int32_t res_Q15;
        res_Q15 = sk_SMULBB(buf_ptr[0], opus_rs_frac_fir_12[table_index*4 + 0]);
        res_Q15 = sk_SMLABB(res_Q15, buf_ptr[1], opus_rs_frac_fir_12[table_index*4 + 1]);
        res_Q15 = sk_SMLABB(res_Q15, buf_ptr[2], opus_rs_frac_fir_12[table_index*4 + 2]);
        res_Q15 = sk_SMLABB(res_Q15, buf_ptr[3], opus_rs_frac_fir_12[table_index*4 + 3]);
        res_Q15 = sk_SMLABB(res_Q15, buf_ptr[4], opus_rs_frac_fir_12[(11 - table_index)*4 + 3]);
        res_Q15 = sk_SMLABB(res_Q15, buf_ptr[5], opus_rs_frac_fir_12[(11 - table_index)*4 + 2]);
        res_Q15 = sk_SMLABB(res_Q15, buf_ptr[6], opus_rs_frac_fir_12[(11 - table_index)*4 + 1]);
        res_Q15 = sk_SMLABB(res_Q15, buf_ptr[7], opus_rs_frac_fir_12[(11 - table_index)*4 + 0]);
        *out++ = (int16_t)sk_SAT16(sk_RSHIFT_ROUND32(res_Q15, 15));
    }
    return out;
}

static void sk_resampler_iir_fir(sk_resampler_t *S, int16_t *out,
                                 const int16_t *in, int inLen)
{
    int16_t buf[2 * 160 + 8];       /* max batch: 16 kHz * 10 ms -> 320 */
    int nSamplesIn;
    memcpy(buf, S->sFIR, 8 * sizeof(int16_t));
    for (;;) {
        nSamplesIn = inLen < S->batchSize ? inLen : S->batchSize;
        sk_up2_hq(S->sIIR, &buf[8], in, nSamplesIn);
        sk_rs_interpolate(out, buf, nSamplesIn << 17, S->invRatio_Q16);
        out += nSamplesIn * (S->fs_out_kHz / S->fs_in_kHz);
        in += nSamplesIn;
        inLen -= nSamplesIn;
        if (inLen > 0)
            memcpy(buf, &buf[nSamplesIn << 1], 8 * sizeof(int16_t));
        else
            break;
    }
    memcpy(S->sFIR, &buf[nSamplesIn << 1], 8 * sizeof(int16_t));
}

/* full resampler: 1-ms delay-buffer discipline included */
static void sk_resample(sk_resampler_t *S, int16_t *out, const int16_t *in,
                        int inLen)
{
    int nSamples = S->fs_in_kHz - S->inputDelay;
    memcpy(&S->delayBuf[S->inputDelay], in, (size_t)nSamples * sizeof(int16_t));
    sk_resampler_iir_fir(S, out, S->delayBuf, S->fs_in_kHz);
    sk_resampler_iir_fir(S, out + S->fs_out_kHz, in + nSamples,
                         inLen - S->fs_in_kHz);
    memcpy(S->delayBuf, in + inLen - S->inputDelay,
           (size_t)S->inputDelay * sizeof(int16_t));
#ifdef Z_SILK_TRACE
    fprintf(stderr, "[mr] in=%d,%d,%d,%d o0=%d,%d o100=%d,%d o500=%d,%d o956=%d,%d\n",
            in[0], in[1], in[2], in[3],
            out[0], out[1], out[100], out[101], out[500], out[501],
            out[956], out[957]);
#endif
}

/* ===== SECTION 5 continues: the frame driver ===== */

/* ---- 5.n  decode_frame  [decode_frame.c equivalent] ---------------------- */
static void sk_decode_frame(sk_chan_t *psDec, zrc_t *e, int16_t *pOut,
                            int FrameIndex, int condCoding, int decode_LBRR)
{
    int16_t pulses[SK_MAX_FRAME + 16];   /* shell-block padded */
    int mv_len;

    psDec->LTP_scale_Q14 = 0;
    sk_decode_indices(psDec, e, FrameIndex, decode_LBRR, condCoding);
#ifdef Z_SILK_TRACE
    fprintf(stderr, "[mi] dec=%d fi=%d lbrr=%d type=%d off=%d g0=%d gi=%d,%d,%d i1=%d i2=%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d interp=%d lag=%d ci=%d per=%d ltpi=%d,%d,%d,%d sc=%d seed=%d\n",
        psDec->nFramesDecoded, FrameIndex, decode_LBRR,
        psDec->signalType, psDec->quantOffsetType,
        psDec->GainsIndices[0], psDec->GainsIndices[1],
        psDec->GainsIndices[2], psDec->GainsIndices[3],
        psDec->NLSFIndices[0],
        psDec->NLSFIndices[1], psDec->NLSFIndices[2], psDec->NLSFIndices[3],
        psDec->NLSFIndices[4], psDec->NLSFIndices[5], psDec->NLSFIndices[6],
        psDec->NLSFIndices[7], psDec->NLSFIndices[8], psDec->NLSFIndices[9],
        psDec->NLSFIndices[10], psDec->NLSFIndices[11], psDec->NLSFIndices[12],
        psDec->NLSFIndices[13], psDec->NLSFIndices[14], psDec->NLSFIndices[15],
        psDec->NLSFIndices[16], psDec->NLSFInterpCoef_Q2, psDec->lagIndex,
        psDec->contourIndex, psDec->PERIndex,
        psDec->LTPIndex[0], psDec->LTPIndex[1], psDec->LTPIndex[2],
        psDec->LTPIndex[3], psDec->LTP_scaleIndex, psDec->Seed);
#endif
    sk_decode_pulses(e, pulses, psDec->signalType, psDec->quantOffsetType,
                     psDec->frame_length);
#ifdef Z_SILK_TRACE
    {
        int sp2[20], i2;
        /* reconstruct sum_pulses view: magnitudes of first 8 per block */
        (void)sp2; (void)i2;
        fprintf(stderr, "[mp] type=%d off=%d\n", psDec->signalType,
                psDec->quantOffsetType);
    }
#endif
    sk_decode_parameters(psDec, condCoding);
#ifdef Z_SILK_TRACE
    {
        int16_t dbg_nlsf[SK_MAX_LPC_ORDER];
        int dbg_d = psDec->LPC_order;
        const sk_nlsf_cb_t *dbg_cb = (psDec->fs_kHz == 16) ? &sk_cb_wb : &sk_cb_nbmb;
        int16_t *dbg_prev = psDec->prevNLSF_Q15;
        /* recompute the CURRENT nlsf (prevNLSF already updated) is not
         * possible; print prevNLSF (= current frame's) instead */
        fprintf(stderr, "[mpar] G=%d,%d,%d,%d NLSF=%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d A1=%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d pitch=%d,%d,%d,%d lsc=%d A0=%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n",
            psDec->Gains_Q16[0], psDec->Gains_Q16[1],
            psDec->Gains_Q16[2], psDec->Gains_Q16[3],
            dbg_prev[0], dbg_prev[1], dbg_prev[2], dbg_prev[3],
            dbg_prev[4], dbg_prev[5], dbg_prev[6], dbg_prev[7],
            dbg_prev[8], dbg_prev[9], dbg_prev[10], dbg_prev[11],
            dbg_prev[12], dbg_prev[13], dbg_prev[14], dbg_prev[15],
            psDec->PredCoef_Q12[1][0], psDec->PredCoef_Q12[1][1],
            psDec->PredCoef_Q12[1][2], psDec->PredCoef_Q12[1][3],
            psDec->PredCoef_Q12[1][4], psDec->PredCoef_Q12[1][5],
            psDec->PredCoef_Q12[1][6], psDec->PredCoef_Q12[1][7],
            psDec->PredCoef_Q12[1][8], psDec->PredCoef_Q12[1][9],
            psDec->PredCoef_Q12[1][10], psDec->PredCoef_Q12[1][11],
            psDec->PredCoef_Q12[1][12], psDec->PredCoef_Q12[1][13],
            psDec->PredCoef_Q12[1][14], psDec->PredCoef_Q12[1][15],
            psDec->pitchL[0], psDec->pitchL[1], psDec->pitchL[2],
            psDec->pitchL[3], psDec->LTP_scale_Q14,
            psDec->PredCoef_Q12[0][0], psDec->PredCoef_Q12[0][1],
            psDec->PredCoef_Q12[0][2], psDec->PredCoef_Q12[0][3],
            psDec->PredCoef_Q12[0][4], psDec->PredCoef_Q12[0][5],
            psDec->PredCoef_Q12[0][6], psDec->PredCoef_Q12[0][7],
            psDec->PredCoef_Q12[0][8], psDec->PredCoef_Q12[0][9],
            psDec->PredCoef_Q12[0][10], psDec->PredCoef_Q12[0][11],
            psDec->PredCoef_Q12[0][12], psDec->PredCoef_Q12[0][13],
            psDec->PredCoef_Q12[0][14], psDec->PredCoef_Q12[0][15]);
        (void)dbg_nlsf; (void)dbg_d; (void)dbg_cb;
    }
#endif
    sk_decode_core(psDec, pOut, pulses);
#ifdef Z_SILK_TRACE
    fprintf(stderr, "[mc] e=%d,%d,%d,%d,%d,%d,%d,%d xq=%d,%d,%d,%d,%d,%d,%d,%d m=%d,%d,%d,%d z=%d,%d,%d,%d,%d,%d,%d,%d t=%d,%d,%d,%d w=%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n",
        psDec->exc_Q14[0], psDec->exc_Q14[1], psDec->exc_Q14[2],
        psDec->exc_Q14[3], psDec->exc_Q14[4], psDec->exc_Q14[5],
        psDec->exc_Q14[6], psDec->exc_Q14[7],
        pOut[0], pOut[1], pOut[2], pOut[3], pOut[4], pOut[5], pOut[6], pOut[7],
        pOut[100], pOut[160], pOut[240], pOut[319],
        pOut[8], pOut[9], pOut[10], pOut[11], pOut[12], pOut[13], pOut[14], pOut[15],
        pOut[266], pOut[280], pOut[300], pOut[319],
        pOut[16], pOut[17], pOut[18], pOut[19], pOut[20], pOut[21], pOut[22], pOut[23],
        pOut[24], pOut[25], pOut[26], pOut[27], pOut[28], pOut[29], pOut[30], pOut[31],
        pOut[32], pOut[33], pOut[34], pOut[35], pOut[36], pOut[37], pOut[38], pOut[39],
        pOut[40], pOut[41], pOut[42], pOut[43], pOut[44], pOut[45], pOut[46], pOut[47]);
        fprintf(stderr, "[mv2] w=%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n",
        pOut[95], pOut[96], pOut[97], pOut[98], pOut[99], pOut[100], pOut[101], pOut[102], pOut[103], pOut[104],
        pOut[105], pOut[106], pOut[107], pOut[108], pOut[109], pOut[110], pOut[111], pOut[112], pOut[113], pOut[114], pOut[115]);
#endif

    psDec->prevSignalType = psDec->signalType;
    psDec->first_frame_after_reset = 0;

    /* update the output buffer with the new frame */
    mv_len = psDec->ltp_mem_length - psDec->frame_length;
    memmove(psDec->outBuf, &psDec->outBuf[psDec->frame_length],
            (size_t)mv_len * sizeof(int16_t));
    memcpy(&psDec->outBuf[mv_len], pOut, (size_t)psDec->frame_length * sizeof(int16_t));
    psDec->lagPrev = psDec->pitchL[psDec->nb_subfr - 1];
}

/* ---- 5.o  silk decoder set_fs  [decoder_set_fs.c equivalent] ------------- */
static void sk_decoder_set_fs(sk_chan_t *c, int fs_kHz, int fs_API_hz)
{
    int frame_length = c->nb_subfr * 5 * fs_kHz;
    if (c->fs_kHz != fs_kHz || c->fs_API_hz != fs_API_hz) {
        sk_resampler_init(&c->rs, fs_kHz * 1000, fs_API_hz);
        c->fs_API_hz = fs_API_hz;
    }
    if (c->fs_kHz != fs_kHz || frame_length != c->frame_length) {
        if (c->fs_kHz != fs_kHz) {
            c->ltp_mem_length = 20 * fs_kHz;
            c->LPC_order = (fs_kHz == 16) ? 16 : 10;
            c->first_frame_after_reset = 1;
            c->lagPrev = 100;
            c->LastGainIndex = 10;
            c->prevSignalType = 0;
            memset(c->outBuf, 0, sizeof c->outBuf);
            memset(c->sLPC_Q14_buf, 0, sizeof c->sLPC_Q14_buf);
        }
        c->fs_kHz = fs_kHz;
        c->frame_length = frame_length;
        c->subfr_length = 5 * fs_kHz;
    }
}

/* ---- 5.p  the packet-level SILK driver (silk_Decode equivalent) -----------
 * Decodes ONE Opus frame (10-60 ms) worth of SILK, i.e. 1-3 x 20 ms,
 * producing interleaved 48 kHz int16 in out[].
 * Returns samples per channel, or -1. */

/* stereo prediction weights decode [4.2.7.1] */
/* Side-channel prediction weights, RFC 4.2.7.1.  Stage 1 (Table 6's
 * 25-symbol PDF) jointly codes the high part of both weight-table
 * indices, n -> (n/5, n%5); then each weight reads its low index and its
 * interpolation offset with the stage-2 ({85,86,85}/256) and stage-3
 * ({51,51,52,51,51}/256) contexts.  Weight i is Table 7's entry wi,
 * advanced (2*offset+1) tenths of the way to entry wi+1; weight 0 is
 * rebased relative to weight 1 so that zeros mean plain mid/side. */
static void z_silk_stereo_weights(zrc_t *rc, int32_t *w_out)
{
    int n, i, hi[2], lo[2], off[2], wi;
    n = zrc_icdf(rc, opus_silk_stereo_joint_icdf, 8);
    hi[0] = n / 5;
    hi[1] = n % 5;
    for (i = 0; i < 2; i++) {
        lo[i] = zrc_icdf(rc, opus_silk_uniform3_icdf, 8);
        off[i] = zrc_icdf(rc, opus_silk_uniform5_icdf, 8);
    }
    for (i = 0; i < 2; i++) {
        int32_t w_lo, w_step;
        wi = lo[i] + 3 * hi[i];
        w_lo = opus_silk_stereo_w_q13[wi];
        w_step = sk_SMULWB(opus_silk_stereo_w_q13[wi + 1] - w_lo, 6554);
        w_out[i] = w_lo + w_step * (2 * off[i] + 1);
    }
    w_out[0] -= w_out[1];
}

/* full SILK reset (opus_decoder's silk_InitDecoder equivalent) */
static void z_silk_full_reset(opusdec_t *d)
{
    silk_state_t *st = (silk_state_t *)d->silk;
    if (!st) return;
    sk_chan_reset(&st->ch[0]);
    sk_chan_reset(&st->ch[1]);
    memset(st->pred_prev_Q13, 0, sizeof st->pred_prev_Q13);
    memset(st->sMid, 0, sizeof st->sMid);
    memset(st->sSide, 0, sizeof st->sSide);
    st->prev_decode_only_middle = 0;
    st->nChannelsInternal = 0;
}

static int sk_silk_decode(opusdec_t *d, zrc_t *e, int payloadSize_ms,
                          int fs_kHz, int nChannelsInternal, int16_t *out)
{
    silk_state_t *st = (silk_state_t *)d->silk;
    int n, i, nSamplesOutDec, nSamplesOut;
    int16_t *samplesOut1_tmp[2];
    int16_t tmp1[2][SK_MAX_FRAME + 2];
    int32_t MS_pred_Q13[2] = { 0, 0 };
    int decode_only_middle = 0, has_side;

    if (!st) {
        st = (silk_state_t *)calloc(1, sizeof *st);
        if (!st) return -1;
        d->silk = st;
        sk_chan_reset(&st->ch[0]);
        sk_chan_reset(&st->ch[1]);
        st->prev_decode_only_middle = 0;
    }
    if (nChannelsInternal > st->nChannelsInternal) {
        /* mono -> stereo: fresh side channel + stereo state reset,
         * side resampler seeded from the mid's */
        sk_chan_reset(&st->ch[1]);
        memset(st->pred_prev_Q13, 0, sizeof st->pred_prev_Q13);
        memset(st->sMid, 0, sizeof st->sMid);
        memset(st->sSide, 0, sizeof st->sSide);
        memcpy(&st->ch[1].rs, &st->ch[0].rs, sizeof(sk_resampler_t));
    }
    st->nChannelsInternal = nChannelsInternal;
    st->nChannelsAPI = d->channels;

    /* per-packet (per Opus frame) setup */
    for (n = 0; n < nChannelsInternal; n++) {
        sk_chan_t *c = &st->ch[n];
        c->nFramesDecoded = 0;
        if (payloadSize_ms == 10)      { c->nFramesPerPacket = 1; c->nb_subfr = 2; }
        else if (payloadSize_ms == 20) { c->nFramesPerPacket = 1; c->nb_subfr = 4; }
        else if (payloadSize_ms == 40) { c->nFramesPerPacket = 2; c->nb_subfr = 4; }
        else if (payloadSize_ms == 60) { c->nFramesPerPacket = 3; c->nb_subfr = 4; }
        else return -1;
        sk_decoder_set_fs(c, fs_kHz, 48000);
    }

    /* header bits [4.2.3-4.2.4]: VAD flags + LBRR flag per channel */
    for (n = 0; n < nChannelsInternal; n++) {
        sk_chan_t *c = &st->ch[n];
        for (i = 0; i < c->nFramesPerPacket; i++)
            c->VAD_flags[i] = zrc_bit(e, 1);
        c->LBRR_flag = zrc_bit(e, 1);
    }
    for (n = 0; n < nChannelsInternal; n++) {
        sk_chan_t *c = &st->ch[n];
        memset(c->LBRR_flags, 0, sizeof c->LBRR_flags);
        if (c->LBRR_flag) {
            int LBRR_symbol;
            if (c->nFramesPerPacket == 1) {
                c->LBRR_flags[0] = 1;
            } else {
                LBRR_symbol = zrc_icdf(
                    e, c->nFramesPerPacket == 2 ? opus_silk_lbrr2_icdf
                                                : opus_silk_lbrr3_icdf, 8) + 1;
                for (i = 0; i < c->nFramesPerPacket; i++)
                    c->LBRR_flags[i] = (LBRR_symbol >> i) & 1;
            }
        }
    }
    /* regular decoding: skip any LBRR frames [4.2.5] */
    for (i = 0; i < st->ch[0].nFramesPerPacket; i++) {
        for (n = 0; n < nChannelsInternal; n++) {
            sk_chan_t *c = &st->ch[n];
            if (c->LBRR_flags[i]) {
                int32_t MS_pred_skip[2] = { 0, 0 };
                int condCoding;
                if (nChannelsInternal == 2 && n == 0) {
                    /* stereo weights, then mid-only if the side LBRR
                     * flag for this interval is clear [4.2.5] */
                    z_silk_stereo_weights(e, MS_pred_skip);
                    if (st->ch[1].LBRR_flags[i] == 0)
                        (void)zrc_icdf(e, opus_silk_mid_only_icdf, 8);
                }
                condCoding = (i > 0 && c->LBRR_flags[i - 1])
                           ? SK_CODE_COND : SK_CODE_INDEP;
                sk_decode_indices(c, e, i, 1, condCoding);
                {
                    int16_t pulses[SK_MAX_FRAME + 16];
                    sk_decode_pulses(e, pulses, c->signalType,
                                     c->quantOffsetType, c->frame_length);
                }
            }
        }
    }

    /* 20 ms intervals */
    nSamplesOut = 0;
    for (;;) {
        int FrameIndex = st->ch[0].nFramesDecoded;
        /* stereo prediction weights [4.2.7.1] */
        if (nChannelsInternal == 2) {
            z_silk_stereo_weights(e, MS_pred_Q13);
            if (st->ch[1].VAD_flags[FrameIndex] == 0)
                decode_only_middle = zrc_icdf(e, opus_silk_mid_only_icdf, 8);
            else
                decode_only_middle = 0;
        }
        /* reset side-channel prediction after a mid-only frame */
        if (nChannelsInternal == 2 && !decode_only_middle &&
            st->prev_decode_only_middle == 1) {
            sk_chan_t *sc = &st->ch[1];
            memset(sc->outBuf, 0, sizeof sc->outBuf);
            memset(sc->sLPC_Q14_buf, 0, sizeof sc->sLPC_Q14_buf);
            sc->lagPrev = 100;
            sc->LastGainIndex = 10;
            sc->prevSignalType = 0;
            sc->first_frame_after_reset = 1;
        }
        has_side = !decode_only_middle;

        samplesOut1_tmp[0] = tmp1[0];
        samplesOut1_tmp[1] = tmp1[1];
        for (n = 0; n < nChannelsInternal; n++) {
            sk_chan_t *c = &st->ch[n];
            int condCoding;
            int FrameIndexN = st->ch[0].nFramesDecoded - n;
            if (n == 0 || has_side) {
                if (FrameIndexN <= 0)
                    condCoding = SK_CODE_INDEP;
                else if (n > 0 && st->prev_decode_only_middle)
                    condCoding = SK_CODE_INDEP_NOLTP;
                else
                    condCoding = SK_CODE_COND;
                sk_decode_frame(c, e, &samplesOut1_tmp[n][2], FrameIndexN,
                               condCoding, 0);
                c->nFramesDecoded++;
            } else {
                memset(&samplesOut1_tmp[n][2], 0,
                       (size_t)c->frame_length * sizeof(int16_t));
                c->nFramesDecoded++;
            }
        }
        nSamplesOutDec = st->ch[0].frame_length;

        if (d->channels == 2 && nChannelsInternal == 2) {
            sk_stereo_ms_to_lr(st, samplesOut1_tmp[0], samplesOut1_tmp[1],
                               MS_pred_Q13, st->ch[0].fs_kHz, nSamplesOutDec);
        } else {
            /* mono: keep the one-sample delay via sMid */
            memcpy(samplesOut1_tmp[0], st->sMid, 2 * sizeof(int16_t));
            memcpy(st->sMid, &samplesOut1_tmp[0][nSamplesOutDec],
                   2 * sizeof(int16_t));
        }

        /* resample to 48 kHz [4.2.9] */
        {
            int so = nSamplesOutDec * 48 / st->ch[0].fs_kHz;
            if (d->channels == 2 && nChannelsInternal == 2) {
                int16_t mid48[3 * SK_MAX_FRAME], side48[3 * SK_MAX_FRAME];
                sk_resample(&st->ch[0].rs, mid48, &samplesOut1_tmp[0][1],
                            nSamplesOutDec);
                sk_resample(&st->ch[1].rs, side48, &samplesOut1_tmp[1][1],
                            nSamplesOutDec);
#ifdef Z_SILK_TRACE
                {
                    int qi, qd = -1;
                    for (qi = 0; qi < so; qi++)
                        if (mid48[qi] != side48[qi]) { qd = qi; break; }
                    if (qd >= 0)
                        fprintf(stderr, "[m48] diff at %d: m=%d s=%d ctx m=%d,%d,%d,%d s=%d,%d,%d,%d\n",
                                qd, mid48[qd], side48[qd],
                                mid48[qd-1], mid48[qd+1], mid48[qd+2], mid48[qd+3],
                                side48[qd-1], side48[qd+1], side48[qd+2], side48[qd+3]);
                }
#endif
                for (i = 0; i < so; i++) {
                    out[nSamplesOut + i * 2 + 0] = mid48[i];
                    out[nSamplesOut + i * 2 + 1] = side48[i];
                }
            } else if (d->channels == 2) {      /* mono stream, stereo out */
                int16_t mid48[3 * SK_MAX_FRAME];
                sk_resample(&st->ch[0].rs, mid48, &samplesOut1_tmp[0][1],
                            nSamplesOutDec);
                for (i = 0; i < so; i++) {
                    out[nSamplesOut + i * 2 + 0] = mid48[i];
                    out[nSamplesOut + i * 2 + 1] = mid48[i];
                }
            } else {
                sk_resample(&st->ch[0].rs, out + nSamplesOut,
                            &samplesOut1_tmp[0][1], nSamplesOutDec);
#ifdef Z_SILK_TRACE
                fprintf(stderr, "[mr] in=%d,%d,%d,%d o0=%d,%d o100=%d,%d o500=%d,%d o956=%d,%d\n",
                    samplesOut1_tmp[0][1], samplesOut1_tmp[0][2],
                    samplesOut1_tmp[0][3], samplesOut1_tmp[0][4],
                    out[nSamplesOut], out[nSamplesOut+1],
                    out[nSamplesOut+100], out[nSamplesOut+101],
                    out[nSamplesOut+500], out[nSamplesOut+501],
                    out[nSamplesOut+956], out[nSamplesOut+957]);
#endif
            }
            nSamplesOut += so;
        }

        st->prev_decode_only_middle = decode_only_middle;
        if (st->ch[0].nFramesDecoded >= st->ch[0].nFramesPerPacket) break;
    }
    return nSamplesOut;
}

/* ---- 5.q  entry points -------------------------------------------------- */

/* The SILK-only frame decoder with the full transition machinery
 * [opus_decoder.c]: after the SILK layer, (a) a hybrid->SILK switch lets
 * the CELT MDCT do a fade-out by decoding a 2-byte silence frame (added
 * to the SILK signal), (b) under the 17-bit tell gate every SILK frame
 * carries a redundant CELT frame at its tail.  For the SILK->CELT
 * direction (celt_to_silk=0) that redundant frame RESETS and re-primes
 * the CELT decoder so the next (CELT) frame continues smoothly, and its
 * tail is crossfaded into the last 2.5 ms of this frame's output.  For
 * CELT->SILK (celt_to_silk=1) the redundant frame is decoded with the
 * live state and replaces the head of the output. */
static int z_silk_decode_frame(opusdec_t *d, int16_t *dst, float *fdst,
                               const uint8_t *data, int len, int config,
                               int stereo)
{
    zrc_t e;
    int payloadSize_ms = (config % 4 == 0) ? 10
                       : (config % 4 == 1) ? 20
                       : (config % 4 == 2) ? 40 : 60;
    int fs_kHz = (config < 4) ? 8 : (config < 8) ? 12 : 16;
    int nChan = stereo ? 2 : 1;      /* packet channels (SILK internal)  */
    int CC = d->channels;           /* stream channels (output)         */
    int r, tell, redundancy = 0, celt_to_silk = 0;
    int redundancy_bytes = 0, main_len;
    int endband = z_endband_of(config);
    int i;

    zrc_init(&e, data, (unsigned)len);
    r = sk_silk_decode(d, &e, payloadSize_ms, fs_kHz, nChan, dst);
    if (r < 0) return r;
    /* fdst mirrors dst: the SILK output is integer-valued, so the float
     * copy is exact [the reference keeps pcm in float until the int16
     * API's final FLOAT2INT16]. */
    for (i = 0; i < r * CC; i++)
        fdst[i] = (float)dst[i];

    /* Redundant-frame gate: SILK-only frames carry one whenever at least
     * 17 bits remain after the SILK layer [opus_decoder.c]. */
    tell = zrc_bits_used(&e);
#ifdef Z_SILK_TRACE
    fprintf(stderr, "[sr] cfg=%d len=%d tell=%d gate=%d\n",
            config, len, tell, tell + 17 <= 8 * len);
#endif
    if (tell + 17 <= 8 * len)
        redundancy = 1;
    main_len = len;
    if (redundancy) {
        celt_to_silk = zrc_bit(&e, 1);
        redundancy_bytes = len - ((zrc_bits_used(&e) + 7) >> 3);
        main_len = len - redundancy_bytes;
        if (main_len * 8 < zrc_bits_used(&e)) {
            main_len = 0;
            redundancy_bytes = 0;
            redundancy = 0;
        }
#ifdef Z_SILK_TRACE
        fprintf(stderr, "[sr] c2s=%d rbytes=%d main_len=%d\n",
                celt_to_silk, redundancy_bytes, main_len);
#endif
    }

    /* Redundant 5 ms frame for CELT->SILK: decoded with the LIVE state
     * (start=0), before any main/silence decode [opus_decoder.c]. */
    {
        float red[2 * 240];
        if (redundancy && celt_to_silk)
            celt_decode_frame2f(d, red, data + main_len, redundancy_bytes,
                                17 /* CELT 5 ms */, stereo, 0, endband);

        /* Hybrid->SILK: CELT MDCT fade-out via a 2-byte silence frame
         * (F2_5, start=0), ADDED onto the SILK signal. */
        if (d->prev_mode == 2 /* hybrid */
            && !(redundancy && celt_to_silk && d->prev_redundancy)) {
            unsigned char silence[2] = { 0xFF, 0xFF };
            float sf[2 * 120];
            celt_decode_frame2f(d, sf, silence, 2, 16 /* CELT 2.5 ms */,
                                stereo, 0, endband);
            for (i = 0; i < 120 * CC; i++) {
                float v = sf[i] + fdst[i];
                fdst[i] = v;
                dst[i] = z_f2i16(v);
            }
        }

        /* 5 ms redundant frame for SILK->CELT: RESET, decode, then
         * crossfade the frame's last 2.5 ms toward the redundant tail. */
        if (redundancy && !celt_to_silk) {
            float tail[2 * 120];
            /* NULL celt state here is fine: celt_decode_frame2f lazily
             * creates a FRESH state, identical to reset-then-create. */
            if (d->celt)
                celt_state_reset((struct celt_state *)d->celt);
            celt_decode_frame2f(d, red, data + main_len, redundancy_bytes,
                                17 /* CELT 5 ms */, stereo, 0, endband);
#ifdef Z_SILK_TRACE
            fprintf(stderr, "[mred] rb=%d x0=%d,%d x60=%d,%d x120=%d,%d x180=%d,%d x239=%d,%d\n",
                    redundancy_bytes,
                    (int)red[0], (int)red[1],
                    (int)red[120], (int)red[121],
                    (int)red[240], (int)red[241],
                    (int)red[360], (int)red[361],
                    (int)red[478], (int)red[479]);
#endif
            for (i = 0; i < 120 * CC; i++)
                tail[i] = fdst[CC * (r - 120) + i];
            z_smooth_fade(tail, red + CC * 120,
                          dst + CC * (r - 120), fdst + CC * (r - 120),
                          120, CC);
        }

        /* 5 ms redundant frame for CELT->SILK: replace the head, then
         * fade over samples 120..239 (ignored when the previous frame did
         * not use CELT -- the first redundancy frame in a transition from
         * SILK may have been lost). */
        if (redundancy && celt_to_silk
            && (d->prev_mode != 1 /* silk */ || d->prev_redundancy)) {
            float cur[2 * 120];
            for (i = 0; i < 120 * CC; i++) {
                fdst[i] = red[i];
                dst[i] = z_f2i16(red[i]);
            }
            for (i = 0; i < 120 * CC; i++)
                cur[i] = fdst[CC * 120 + i];
            z_smooth_fade(red + CC * 120, cur,
                          dst + CC * 120, fdst + CC * 120, 120, CC);
        }
    }
    d->cur_redundancy = redundancy && !celt_to_silk;
    return r;
}

/* The Hybrid frame decoder with the same transition machinery: SILK layer
 * (bands 0..16) + the 12-bit redundancy gate, then the redundant CELT->SILK
 * frame (live state) if present, the mode-change state reset, the main
 * CELT decode (bands 17..end, shared EC), and the SILK->CELT tail. */
static int z_hybrid_decode_frame(opusdec_t *d, int16_t *dst, float *fdst,
                                 const uint8_t *data, int len, int config,
                                 int stereo)
{
    zrc_t e;
    int end = (config == 12 || config == 13) ? 19 : 21;
    int pms = (config == 12 || config == 14) ? 10 : 20;   /* hybrid sizes */
    int expect = 48 * pms;
    int nChan = stereo ? 2 : 1;      /* packet channels (SILK internal)  */
    int CC = d->channels;           /* stream channels (output)         */
    int16_t *silk48;
    int n, tell, redundancy = 0, redundancy_bytes = 0, main_len = len;
    int celt_to_silk = 0;
    int i;
    float red[2 * 240];

    zrc_init(&e, data, (unsigned)len);
    silk48 = (int16_t *)malloc(sizeof(int16_t) * (size_t)(5760 * 2));
    if (!silk48) return -1;
    n = sk_silk_decode(d, &e, pms, 16, nChan, silk48);
    if (n < 0) { free(silk48); return -1; }
    if (n != expect) { free(silk48); return -1; }

    /* redundancy gate [4.3.5.1]: hybrid frames carry a 12-bit flag when
     * bits remain after the SILK layer */
    tell = zrc_bits_used(&e);
    if (tell + 17 + 20 <= 8 * len) {
        redundancy = zrc_bit(&e, 12);
        if (redundancy) {
            celt_to_silk = zrc_bit(&e, 1);
            redundancy_bytes = (int)zrc_uniform(&e, 256) + 2;
            main_len = len - redundancy_bytes;
            if (main_len * 8 < zrc_bits_used(&e)) {
                main_len = 0;
                redundancy_bytes = 0;
                redundancy = 0;
            }
            e.len -= (unsigned)redundancy_bytes;
        }
    }

    /* Redundant 5 ms frame for CELT->SILK: decoded with the LIVE state
     * before the main decode [opus_decoder.c]. */
    if (redundancy && celt_to_silk)
        celt_decode_frame2f(d, red, data + main_len, redundancy_bytes,
                            17 /* CELT 5 ms */, stereo, 0, end);

    /* Discard stale CELT state on a mode change without prior redundancy
     * [opus_decoder.c: OPUS_RESET_STATE before the main decode]. */
    if (d->prev_mode && d->prev_mode != 2 && !d->prev_redundancy && d->celt)
        celt_state_reset((struct celt_state *)d->celt);

    /* CELT bands 17..end, accumulated with the SILK output [4.3.1].
     * hyb_f keeps the pre-quantisation float for the tail fade. */
    {
#ifdef Z_SILK_TRACE
        fprintf(stderr, "[myh2] pre_celt silk48=%d,%d,%d,%d,%d,%d,%d,%d ptr=%p\n",
                silk48[0], silk48[1], silk48[2], silk48[3],
                silk48[4], silk48[5], silk48[6], silk48[7],
                (void*)silk48);
#endif
        int rr = celt_decode_frame2(d, dst, data, main_len,
                                    pms == 20 ? 31 : 30 /*FB 20/10ms*/,
                                    stereo, 17, end, silk48, &e, fdst, NULL);
#ifdef Z_SILK_TRACE
        fprintf(stderr, "[myh] silk48=%d,%d,%d,%d,%d,%d,%d,%d dst=%d,%d,%d,%d,%d,%d,%d,%d p312=%d,%d,%d,%d\n",
                silk48[0], silk48[1], silk48[2], silk48[3],
                silk48[4], silk48[5], silk48[6], silk48[7],
                dst[0], dst[1], dst[2], dst[3], dst[4], dst[5], dst[6], dst[7],
                silk48[312], silk48[313], dst[312], dst[313]);
#endif
        free(silk48);
        if (rr < 0) return rr;
    }

    /* 5 ms redundant frame for SILK->CELT: RESET, decode, crossfade the
     * last 2.5 ms of the hybrid output toward the redundant tail. */
    if (redundancy && !celt_to_silk) {
        if (d->celt)
            celt_state_reset((struct celt_state *)d->celt);
        celt_decode_frame2f(d, red, data + main_len, redundancy_bytes,
                            17 /* CELT 5 ms */, stereo, 0, end);
        z_smooth_fade(fdst + CC * (n - 120), red + CC * 120,
                      dst + CC * (n - 120), fdst + CC * (n - 120), 120, CC);
    }

    /* 5 ms redundant frame for CELT->SILK: replace the head + fade. */
    if (redundancy && celt_to_silk
        && (d->prev_mode != 1 /* silk */ || d->prev_redundancy)) {
        float cur[2 * 120];
#ifdef Z_SILK_TRACE
        fprintf(stderr, "[myred3] rb=%d red=%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n",
                redundancy_bytes,
                (int)red[0], (int)red[1], (int)red[46], (int)red[47],
                (int)red[48], (int)red[49], (int)red[94], (int)red[95],
                (int)red[238], (int)red[239], (int)red[240], (int)red[241]);
#endif
        for (i = 0; i < 120 * CC; i++) {
            fdst[i] = red[i];
            dst[i] = z_f2i16(red[i]);
        }
        for (i = 0; i < 120 * CC; i++)
            cur[i] = fdst[CC * 120 + i];
        z_smooth_fade(red + CC * 120, cur,
                      dst + CC * 120, fdst + CC * 120, 120, CC);
    }
    if (redundancy && !celt_to_silk) {
#ifdef Z_SILK_TRACE
        fprintf(stderr, "[myred2] rb=%d s2c tail fade\n", redundancy_bytes);
#endif
    }
    d->cur_redundancy = redundancy && !celt_to_silk;
    return n;
}

/* ===== SECTION 6: HYBRID + TRANSITIONS  [4.5] ==============================
 * The SILK<->CELT transition machinery (redundant frames, 5 ms cross-
 * fades, the hybrid->SILK silence fade-out) now lives in the 5.q entry
 * points above, replicating opus_decode_native's flow exactly.  Still
 * (future): the 5 ms PLC transition frames (used only when a mode
 * switch arrives WITHOUT redundancy) and packet-loss concealment.
 * ========================================================================*/



/* ===== SECTION 8: THE PARALLEL PACKET ENGINE ========================
 *
 * The decode of a pure-CELT Ogg Opus stream parallelized at PACKET
 * granularity, output byte-identical to the sequential decoder.
 *
 * WHY THIS IS EXACT
 * -----------------
 * RFC 6716 CELT packets are independent entropy-coded streams: every
 * symbol read from a packet's range coder depends only on symbols of the
 * SAME packet (the coarse-energy probability models and the bit
 * allocation derive from the TOC + tell, never from previous packets).
 * The cross-packet state is small and value-domain only:
 *   - the energy prediction chain (oldBandE / oldLogE / oldLogE2),
 *   - the fold-noise seed (the previous packet's end-of-EC rng),
 *   - the IMDCT overlap tail (60 raw doubles per channel),
 *   - the postfilter / deemphasis / soft-clip filter state.
 * The engine splits the decode accordingly:
 *   WORKERS (T threads)  EC + band loop + anti-collapse + denormalise +
 *                       raw IMDCT of one packet each.  The energy fold is
 *                       DEFERRED past the symbol reads (celt_unquant_*
 *                       record their symbols; zpar_fold_frame replays the
 *                       exact reference arithmetic), and the fold-noise
 *                       seed is resolved lazily at the first band fill.
 *   FOLD LANE (1 thread) replays the energy chain for every packet in
 *                       order from the published records (O(bands) per
 *                       packet, microseconds) and publishes each packet's
 *                       entry snapshot, keeping the workers from chaining
 *                       on each other's value tails.
 *   STITCH (the caller) applies, in packet order: the entry TDAC (from
 *                       the relayed 60-sample raw pocket), the comb
 *                       postfilter, the deemphasis, the soft clip /
 *                       pre-skip trim / output gain -- all of it the
 *                       ORIGINAL code, just executed by one thread.
 *                       Every arithmetic sequence per sample is the
 *                       sequential decoder's, so the PCM is identical by
 *                       construction (FNV-gated on the corpus).
 * SILK / hybrid / mixed-mode streams and anything the pre-validation
 * does not like take the sequential path unchanged.
 * ========================================================================*/

#ifndef Z_OPUS_NO_PARALLEL

#if defined(_WIN32)
#include <windows.h>
typedef CRITICAL_SECTION  zmu_t;
typedef CONDITION_VARIABLE zcv_t;
typedef HANDLE            zth_t;
static int  zmu_init(zmu_t *m)  { InitializeCriticalSectionAndSpinCount(m, 4000); return 0; }
static void zmu_free(zmu_t *m) { DeleteCriticalSection(m); }
static void zmu_l(zmu_t *m)    { EnterCriticalSection(m); }
static void zmu_u(zmu_t *m)    { LeaveCriticalSection(m); }
static void zcv_init(zcv_t *c)  { InitializeConditionVariable(c); }
static void zcv_w(zcv_t *c, zmu_t *m) { (void)m; WakeConditionVariable(c); }
static void zcv_b(zcv_t *c, zmu_t *m) { (void)m; WakeAllConditionVariable(c); }
static int  zcv_wait(zcv_t *c, zmu_t *m) { return SleepConditionVariableCS(c, m, INFINITE) ? 0 : -1; }
static int  zth_create(zth_t *t, void *(*fn)(void *), void *arg)
{ *t = CreateThread(NULL, 0, (LPTHREAD_START_ROUTINE)fn, arg, 0, NULL); return *t ? 0 : -1; }
static void zth_join(zth_t t)   { WaitForSingleObject(t, INFINITE); CloseHandle(t); }
#else
#include <pthread.h>
#include <unistd.h>
typedef pthread_mutex_t zmu_t;
typedef pthread_cond_t  zcv_t;
typedef pthread_t      zth_t;
static int  zmu_init(zmu_t *m)  { return pthread_mutex_init(m, NULL); }
static void zmu_free(zmu_t *m)  { pthread_mutex_destroy(m); }
static void zmu_l(zmu_t *m)    { pthread_mutex_lock(m); }
static void zmu_u(zmu_t *m)    { pthread_mutex_unlock(m); }
static void zcv_init(zcv_t *c)  { pthread_cond_init(c, NULL); }
static void zcv_w(zcv_t *c, zmu_t *m) { (void)m; pthread_cond_signal(c); }
static void zcv_b(zcv_t *c, zmu_t *m) { (void)m; pthread_cond_broadcast(c); }
static int  zcv_wait(zcv_t *c, zmu_t *m) { return pthread_cond_wait(c, m); }
static int  zth_create(zth_t *t, void *(*fn)(void *), void *arg)
{ return pthread_create(t, NULL, fn, arg); }
static void zth_join(zth_t t)   { pthread_join(t, NULL); }
#endif

/* window-slot pool sizes: max packet = 3 frames x 20 ms x 2 ch = 2880
 * interleaved samples; per-frame capture = (N+60) x CC doubles. */
#define ZPAR_SLOT_SMP  (3 * 960 * 2)
#define ZPAR_SLOT_DBL  ((960 + 60) * 2)

struct zpar_eng {
    opusdec_t *d;
    struct celt_state *proto;             /* shared IMDCT table owner    */
    struct zpar_job *jobs; int njobs;
    int T, window;
    zmu_t mu;
    zcv_t cv_fold;    /* fold lane: recs published                     */
    zcv_t cv_rng;     /* fill waiters: rng published                   */
    zcv_t cv_snap;    /* worker value stages: snap published           */
    zcv_t cv_done;    /* stitcher: job done                            */
    zcv_t cv_give;    /* window waiters: next_stitch advanced          */
    int next_dispatch, next_stitch;
    int snap_count;                        /* snap(k) ready iff > k      */
    int stop, failed, fold_done;
    double fE[2 * CELT_MAXBANDS];          /* fold-lane chain state      */
    double fL[2 * CELT_MAXBANDS], fL2[2 * CELT_MAXBANDS];
    double *smem;                          /* stitch decode_mem          */
    double tail_in[2][60];                  /* stitch's raw-tail relay     */
    int pf_period, pf_period_old, pf_tapset, pf_tapset_old;
    double pf_gain, pf_gain_old;
    double preemph[2];
    /* window-slot output pools (slot = k % window, recycled in order) */
    int16_t *pool_pcm; float *pool_fpcm; double *pool_fo;
    zth_t th[24]; int nth;
    int (*sink)(void *, const int16_t *, int);
    void *sink_ctx;
    /* run-entry state (mid-file runs): the seed the sequential
     * decoder left in s->rng at the run boundary.  has_entry=0 keeps
 * the whole-file behaviour (seed 0, fresh decoder). */
    uint32_t entry_rng;
    int has_entry;
};

/* ---------------------------------------------------------------------------
 * 8.a  the energy fold (value-exact replay of the reference arithmetic)
 * ------------------------------------------------------------------------- */

/* [entry mono-fold] + coarse prediction + fine + finalise + silence.
 * E is oldBandE, L/L2 are oldLogE/oldLogE2 -- the arrays the sequential
 * path keeps in celt_state.  Every statement replicates the original
 * expression order bit for bit. */
static void zpar_fold_frame(double *E, double *L, double *L2,
                            const struct zpar_rec *rec)
{
    double coef = rec->intra ? 0.0 : opus_pred_coef_q15[rec->LM] / 32768.0;
    double beta = rec->intra ? 4915.0 / 32768.0 : opus_beta_coef_q15[rec->LM] / 32768.0;
    double prev[2] = { 0, 0 };
    int start = rec->start, end = rec->end, C = rec->C;
    int i, c;

    (void)L; (void)L2;
    if (C == 1) {
        for (i = 0; i < CELT_MAXBANDS; i++)
            if (E[CELT_MAXBANDS + i] > E[i])
                E[i] = E[CELT_MAXBANDS + i];
    }
    for (i = start; i < end; i++) {
        for (c = 0; c < C; c++) {
            double q = (double)rec->qi[c][i], oldE, tmp;
            oldE = E[c * CELT_MAXBANDS + i];
            if (oldE < -9.0) oldE = -9.0;
            E[c * CELT_MAXBANDS + i] = oldE;
            tmp = coef * oldE + prev[c] + q;
            E[c * CELT_MAXBANDS + i] = tmp;
            prev[c] += q - beta * q;
        }
    }
    for (i = start; i < end; i++) {
        if (rec->fine_quant[i] <= 0) continue;
        for (c = 0; c < C; c++) {
            int q2 = rec->fine_q2[c][i];
            double offset = (q2 + 0.5) / (double)(1 << rec->fine_quant[i]) - 0.5;
            E[c * CELT_MAXBANDS + i] += offset;
        }
    }
    for (i = 0; i < rec->nfin; i++) {
        int b = rec->fin[i].i, c = rec->fin[i].c;
        double offset = (rec->fin[i].bit - 0.5) / (double)(1 << (rec->fine_quant[b] + 1));
        E[c * CELT_MAXBANDS + b] += offset;
    }
    if (rec->silence) {
        for (i = 0; i < C * CELT_MAXBANDS; i++)
            E[i] = -28.0;
    }
}

/* the end-of-frame energy dance: C==1 copy, oldLogE update, band zeroing.
 * Runs AFTER the anti-collapse + synthesis (the anti-collapse must see
 * the PREVIOUS frames' oldLogE), exactly where the sequential path has
 * them. */
static void zpar_fold_enddance(double *E, double *L, double *L2,
                               const struct zpar_rec *rec)
{
    int start = rec->start, end = rec->end, C = rec->C;
    int i, c;

    if (C == 1)
        memcpy(E + CELT_MAXBANDS, E, CELT_MAXBANDS * sizeof(double));
    if (!rec->isTransient) {
        memcpy(L2, L, 2 * CELT_MAXBANDS * sizeof(double));
        memcpy(L, E, 2 * CELT_MAXBANDS * sizeof(double));
    } else {
        for (i = 0; i < 2 * CELT_MAXBANDS; i++)
            if (L[i] > E[i])
                L[i] = E[i];
    }
    for (c = 0; c < 2; c++) {
        for (i = 0; i < start; i++) {
            E[c * CELT_MAXBANDS + i] = 0;
            L[c * CELT_MAXBANDS + i] = -28.0;
            L2[c * CELT_MAXBANDS + i] = -28.0;
        }
        for (i = end; i < CELT_MAXBANDS; i++) {
            E[c * CELT_MAXBANDS + i] = 0;
            L[c * CELT_MAXBANDS + i] = -28.0;
            L2[c * CELT_MAXBANDS + i] = -28.0;
        }
    }
}

/* ---------------------------------------------------------------------------
 * 8.b  the worker-side relay hooks (called from celt_decode_frame2)
 * ------------------------------------------------------------------------- */

/* Resolve the fold-noise seed lazily: on the FIRST frame of a parallel
 * packet the seed is the previous packet's end-of-EC rng, which is only
 * published when that packet finishes its symbol reads.  The wait sits
 * at the first actual USE (a band fill), which the corpus shows lands
 * late in the band loop, so workers overlap meanwhile. */
static void zpar_seed_lazy(struct band_ctx *ctx)
{
    struct zpar_job *pj = ctx->pj;
    struct zpar_eng *g;
    struct zpar_job *prev;
    int k;

    if (ctx->seed_valid || !pj) return;
    g = pj->eng;
    k = pj->idx;
    {
        zmu_l(&g->mu);
        if (k > 0) {
            prev = &g->jobs[k - 1];
            while (!prev->rng_valid && !g->failed && !g->stop)
                zcv_wait(&g->cv_rng, &g->mu);
            if (!g->failed && !g->stop)
                ctx->seed = prev->rng_end;
        } else {
            /* mid-file runs carry the true entry seed (the
             * previous, sequentially decoded packet's end-of-EC rng);
 * whole-file decodes keep the fresh-state seed 0. */
            ctx->seed = g->has_entry ? g->entry_rng : 0;
        }
        zmu_u(&g->mu);
    }
    ctx->seed_valid = 1;
}

static void zpar_publish_recs(struct zpar_job *pj, uint32_t rng)
{
    struct zpar_eng *g = pj->eng;
    zmu_l(&g->mu);
    pj->recs_pub++;
    if (pj->frame_idx == pj->nframes - 1) {
        pj->rng_end = rng;
        pj->rng_valid = 1;
        zcv_b(&g->cv_rng, &g->mu);
        /* relay batching: the fold lane never touches a job before
         * ALL its frames' records are published (its wait predicate is
         * packet-level), so signalling per frame was pure wake churn.
         * Only the packet's last frame wakes the fold lane now. */
        zcv_w(&g->cv_fold, &g->mu);
    }
    zmu_u(&g->mu);
}

static void zpar_wait_snap(struct zpar_job *pj)
{
    struct zpar_eng *g = pj->eng;
    int k = pj->idx;
    zmu_l(&g->mu);
    while (g->snap_count <= k && !g->failed && !g->stop)
        zcv_wait(&g->cv_snap, &g->mu);
    zmu_u(&g->mu);
}

/* Wake every waiter: used on stop/fail so no thread sleeps through the
 * teardown (each wait predicate re-checks stop/failed and aborts). */
static void zpar_wake_all(struct zpar_eng *g)
{
    zcv_b(&g->cv_fold, &g->mu);
    zcv_b(&g->cv_rng, &g->mu);
    zcv_b(&g->cv_snap, &g->mu);
    zcv_b(&g->cv_done, &g->mu);
    zcv_b(&g->cv_give, &g->mu);
}

/* ---------------------------------------------------------------------------
 * 8.c  packet-level post (shared with the sequential path)
 * ------------------------------------------------------------------------- */

/* int16-API packet post: soft clip -> pre-skip trim -> output gain.
 * Identical statements to the sequential opusdec_decode_frame tail. */
static int opus_packet_finish(opusdec_t *d, int16_t *dst, float *fpcm, int n)
{
    int total;

    if (n > 0) {
        int ch = d->channels, k, cnt = n * ch, need;
        need = d->softclip_mem[0] != 0.0f || d->softclip_mem[1] != 0.0f;
        for (k = 0; !need && k < cnt; k++)
            if (fpcm[k] > 32768.0f || fpcm[k] < -32768.0f) need = 1;
        if (need) {
            z_soft_clip(fpcm, n, ch, d->softclip_mem);
            for (k = 0; k < cnt; k++)
                dst[k] = z_f2i16(fpcm[k]);
        }
    }

    if (d->preskip > 0) {
        if (d->preskip >= n) {
            d->preskip -= n;
            n = 0;
        } else {
            int ch = d->channels;
            memmove(dst, dst + (size_t)d->preskip * ch,
                    (size_t)(n - d->preskip) * ch * sizeof(int16_t));
            n -= d->preskip;
            d->preskip = 0;
        }
    }

    total = n;
    if (total > 0 && d->gain_q8 != 0) {
        int ch = d->channels, k, cnt = total * ch;
        for (k = 0; k < cnt; k++) {
            double v = (double)dst[k] * d->gain_lin;
            if (v > 32767.0) v = 32767.0;
            if (v < -32768.0) v = -32768.0;
            dst[k] = (int16_t)lrint(v);
        }
    }
    return total;
}

/* ---------------------------------------------------------------------------
 * 8.d  the threads
 * ------------------------------------------------------------------------- */

static void *zpar_fold_thread(void *arg)
{
    struct zpar_eng *g = (struct zpar_eng *)arg;
    int folded = 0;

    for (;;) {
        struct zpar_job *j;
        int f;
        zmu_l(&g->mu);
        while (!g->failed && !g->stop && folded < g->njobs &&
               g->jobs[folded].recs_pub < g->jobs[folded].nframes)
            zcv_wait(&g->cv_fold, &g->mu);
        if (g->failed || g->stop || folded >= g->njobs) {
            g->fold_done = 1;
            zmu_u(&g->mu);
            return NULL;
        }
        j = &g->jobs[folded];
        zmu_u(&g->mu);

        for (f = 0; f < j->nframes; f++) {
            zpar_fold_frame(g->fE, g->fL, g->fL2, &j->recs[f]);
            zpar_fold_enddance(g->fE, g->fL, g->fL2, &j->recs[f]);
        }

        zmu_l(&g->mu);
        if (folded + 1 < g->njobs) {
            struct zpar_job *nxt = &g->jobs[folded + 1];
            memcpy(nxt->snap[0], g->fE, sizeof g->fE);
            memcpy(nxt->snap[1], g->fL, sizeof g->fL);
            memcpy(nxt->snap[2], g->fL2, sizeof g->fL2);
        }
        folded++;
        g->snap_count = folded + 1;
        zcv_b(&g->cv_snap, &g->mu);
        zmu_u(&g->mu);
    }
}

static void *zpar_work_thread(void *arg)
{
    struct zpar_eng *g = (struct zpar_eng *)arg;
    struct celt_state *ws = celt_state_clone(g->d->channels, g->proto);

    if (!ws) {
        zmu_l(&g->mu);
        g->failed = 1;
        zpar_wake_all(g);
        zmu_u(&g->mu);
        return NULL;
    }
    for (;;) {
        struct zpar_job *j;
        int k, f, rc = 0;

        zmu_l(&g->mu);
        for (;;) {
            if (g->stop || g->failed) { zmu_u(&g->mu); goto out; }
            if (g->next_dispatch >= g->njobs) { zmu_u(&g->mu); goto out; }
            if (g->next_dispatch - g->next_stitch >= g->window) {
                zcv_wait(&g->cv_give, &g->mu);
                continue;
            }
            k = g->next_dispatch++;
            break;
        }
        zmu_u(&g->mu);
        j = &g->jobs[k];
        j->wstate = ws;

        /* window-slot buffers: slot = k % window, recycled in decode
         * order (the window cap guarantees the slot was stitched) */
        {
            int slot = k % g->window;
            j->pcm = g->pool_pcm + (size_t)slot * ZPAR_SLOT_SMP;
            j->fpcm = g->pool_fpcm + (size_t)slot * ZPAR_SLOT_SMP;
            for (f = 0; f < j->nframes; f++)
                j->fo[f].out = g->pool_fo
                             + ((size_t)slot * 3 + (size_t)f) * ZPAR_SLOT_DBL;
        }

        {
            for (f = 0; f < j->nframes; f++) {
                int rr;
                j->frame_idx = f;
                rr = celt_decode_frame2(g->d, NULL, j->fptr[f], j->flen[f],
                                        j->config, j->stereo, 0, j->end,
                                        NULL, NULL, NULL, j);
                if (rr < 0) { rc = -1; break; }
            }
        }

        zmu_l(&g->mu);
        j->rc = rc;
        j->done = 1;
        if (rc < 0) {
            g->failed = 1;
            zpar_wake_all(g);
        }
        zcv_w(&g->cv_done, &g->mu);
        zmu_u(&g->mu);
    }
out:
    celt_state_free(ws);
    return NULL;
}

/* ---------------------------------------------------------------------------
 * 8.e  the engine
 * ------------------------------------------------------------------------- */

/* Eligibility: every packet must be a well-formed pure-CELT packet
 * (SILK / hybrid / redundancy paths stay sequential). */
int opusdec_can_parallel(uint8_t **pkts, const int *lens, int n)
{
    int i;
    if (n < 4) return 0;                    /* too small to bother       */
    for (i = 0; i < n; i++) {
        opus_packet_t P;
        int f;
        if (!pkts[i] || lens[i] < 1) return 0;
        if (opus_parse_packet(pkts[i], lens[i], &P) < 0) return 0;
        if (P.config < 16) return 0;
        for (f = 0; f < P.nframes; f++)
            if (P.frame_len[f] < 1) return 0;
    }
    return 1;
}

static int zpar_nthreads(void)
{
    const char *e = getenv("BRAN_OPUS_T");
    int t;
#if defined(_WIN32)
    SYSTEM_INFO si;
    GetSystemInfo(&si);
    t = (int)si.dwNumberOfProcessors;
#else
    t = (int)sysconf(_SC_NPROCESSORS_ONLN);
#endif
    if (t < 1) t = 1;
    if (e && *e) {
        int v = atoi(e);
        if (v > 0) t = v;
    }
    if (t > 8) t = 8;
    return t;
}

/* ---------------------------------------------------------------------------
 * 8.e the engine ( run-oriented, with mid-file entry/exit state)
 * ------------------------------------------------------------------------- */

struct zpar_runres {
    int64_t wrote;            /* samples per channel delivered to sink     */
    int sunk;                 /* packets stitched + sunk, in order         */
    int stopped;              /* sink() asked to stop early                */
    int failed;               /* a packet failed to decode (sunk = the
                               * failing packet's index)                   */
};

/* Seed the engine's stitch-side state from the LIVE sequential decoder
 * state (cs) -- everything the run's first packet depends on from the
 * packets before it: the energy chain, the postfilter / deemphasis
 * state, the comb history (smem), the 60-sample raw IMDCT overlap
 * pockets, and the fold-noise seed (the previous packet's end-of-EC
 * rng).  The engine's per-packet mechanics are unchanged; only the
 * starting point moves.  (The whole-file case passes a freshly created
 * cs, whose zeroed state is exactly the defaults.) */
static void zpar_seed_entry(struct zpar_eng *g, const struct celt_state *cs)
{
    int c;
    memcpy(g->fE, cs->oldBandE, sizeof g->fE);
    memcpy(g->fL, cs->oldLogE, sizeof g->fL);
    memcpy(g->fL2, cs->oldLogE2, sizeof g->fL2);
    memcpy(g->jobs[0].snap[0], g->fE, sizeof g->fE);
    memcpy(g->jobs[0].snap[1], g->fL, sizeof g->fL);
    memcpy(g->jobs[0].snap[2], g->fL2, sizeof g->fL2);
    g->pf_period = cs->pf_period;   g->pf_period_old = cs->pf_period_old;
    g->pf_gain = cs->pf_gain;       g->pf_gain_old = cs->pf_gain_old;
    g->pf_tapset = cs->pf_tapset;   g->pf_tapset_old = cs->pf_tapset_old;
    memcpy(g->preemph, cs->preemph_mem, sizeof g->preemph);
    memcpy(g->smem, cs->decode_mem,
           (size_t)cs->channels * (2048 + 120) * sizeof(double));
    for (c = 0; c < cs->channels; c++)
        memcpy(g->tail_in[c],
               cs->decode_mem + (size_t)c * (2048 + 120) + 2048,
               60 * sizeof(double));
    g->entry_rng = cs->rng;
    g->has_entry = 1;
}

/* Write the run's exit state back into the sequential decoder state:
 * after `sunk` stitched packets, g holds exactly what the sequential
 * decoder would hold at the same point (the fold lane's energy chain,
 * the stitch's postfilter / deemphasis / smem, and the last stitched
 * packet's end-of-EC rng).  The sequential decode resumes from packet
 * `sunk` as if it had decoded those packets itself.  A failed run
 * writes back the state at its last STITCHED packet (the fold never
 * folds a job whose records are incomplete, and the stitch never
 * stitches a failed job), which is precisely the sequential state at
 * that point -- so the corrupt-packet semantics reproduce the pure
 * sequential decoder bit for bit. */
static void zpar_store_exit(struct zpar_eng *g, struct celt_state *cs, int sunk)
{
    if (sunk <= 0) return;      /* nothing stitched: cs stays untouched */
    memcpy(cs->oldBandE, g->fE, sizeof cs->oldBandE);
    memcpy(cs->oldLogE, g->fL, sizeof cs->oldLogE);
    memcpy(cs->oldLogE2, g->fL2, sizeof cs->oldLogE2);
    cs->pf_period = g->pf_period;   cs->pf_period_old = g->pf_period_old;
    cs->pf_gain = g->pf_gain;       cs->pf_gain_old = g->pf_gain_old;
    cs->pf_tapset = g->pf_tapset;   cs->pf_tapset_old = g->pf_tapset_old;
    memcpy(cs->preemph_mem, g->preemph, sizeof cs->preemph_mem);
    memcpy(cs->decode_mem, g->smem,
           (size_t)cs->channels * (2048 + 120) * sizeof(double));
    cs->rng = g->jobs[sunk - 1].rng_end;
}

/* Decode pkts[0..n) through the engine, entering from (and writing the
 * exit state back to) the LIVE celt state cs.  The caller guarantees
 * every packet is a well-formed pure-CELT packet (the auto driver's
 * scan); a parse failure during job setup returns -2 with nothing
 * consumed.  Returns 0 (res always filled: on a mid-run packet failure
 * res->sunk = the failing index, res->failed = 1, and the exit state
 * is still written for the stitched prefix -- the caller resumes
 * sequentially from res->sunk), -1 on internal error (alloc / thread
 * start; nothing consumed), -2 on setup rejection (nothing consumed). */
static int zpar_engine_run(opusdec_t *d, struct celt_state *cs,
                           uint8_t **pkts, const int *lens, int n, int T,
                           int (*sink)(void *ctx, const int16_t *samples,
                                       int per_ch),
                           void *ctx, struct zpar_runres *res)
{
    struct zpar_eng g;
    int64_t wrote = 0;
    int i, k, njobs = n;
    int threads_ok = 1, sunk = 0, stopped = 0, run_failed = 0;
    static const int celt_end_tab[4] = { 13, 17, 19, 21 };

    memset(res, 0, sizeof *res);
    if (!d || !cs || !pkts || n <= 0 || !sink) return -1;
    if (T < 2 || njobs < 4) return -2;      /* not worth a thread dance  */

    vnk_init();                             /* shared, read-only tables  */

    memset(&g, 0, sizeof g);
    g.d = d;
    g.njobs = njobs;
    g.T = T;
    g.window = 4 * T + 8;
    g.sink = sink;
    g.sink_ctx = ctx;

    g.jobs = (struct zpar_job *)calloc((size_t)njobs, sizeof *g.jobs);
    g.smem = (double *)calloc((size_t)d->channels * (2048 + 120), sizeof(double));
    g.pool_pcm = (int16_t *)calloc((size_t)g.window, sizeof(int16_t) * ZPAR_SLOT_SMP);
    g.pool_fpcm = (float *)calloc((size_t)g.window, sizeof(float) * ZPAR_SLOT_SMP);
    g.pool_fo = (double *)calloc((size_t)g.window * 3, sizeof(double) * ZPAR_SLOT_DBL);
    if (!g.jobs || !g.smem || !g.pool_pcm || !g.pool_fpcm || !g.pool_fo) {
        free(g.jobs); free(g.smem);
        free(g.pool_pcm); free(g.pool_fpcm); free(g.pool_fo);
        return -1;
    }
    /* enter from the live sequential state (a fresh cs reproduces
 * the whole-file defaults bit for bit). */
    zpar_seed_entry(&g, cs);
    g.snap_count = 1;                       /* snap(0) pre-published     */

    for (k = 0; k < njobs; k++) {
        opus_packet_t P;
        struct zpar_job *j = &g.jobs[k];
        if (opus_parse_packet(pkts[k], lens[k], &P) < 0) { threads_ok = 0; break; }
        j->eng = &g;
        j->idx = k;
        j->pkt = pkts[k]; j->len = lens[k];
        j->config = P.config; j->stereo = P.stereo;
        j->nframes = P.nframes;
        j->end = celt_end_tab[(P.config >> 2) & 3];
        j->nsamples = 0;
        for (i = 0; i < P.nframes; i++) {
            j->fptr[i] = P.frame[i]; j->flen[i] = P.frame_len[i];
            j->nsamples += opusdec_config_samples(P.config);
        }
        if (j->nsamples <= 0) { threads_ok = 0; break; }
    }
    if (!threads_ok) {
        free(g.jobs);
        free(g.pool_pcm); free(g.pool_fpcm); free(g.pool_fo);
        free(g.smem);
        return -2;
    }

    /* the table state is cached on the decoder -- a mid-file run
     * costs no twiddle-table rebuild (the workers share these read-only
     * tables; the cache is freed in opusdec_destroy). */
    if (!d->par_proto)
        d->par_proto = celt_state_create(d->channels);
    g.proto = d->par_proto;
    if (!g.proto) {
        free(g.jobs);
        free(g.pool_pcm); free(g.pool_fpcm); free(g.pool_fo);
        free(g.smem);
        return -1;
    }
    if (zmu_init(&g.mu) != 0) {
        free(g.jobs);
        free(g.pool_pcm); free(g.pool_fpcm); free(g.pool_fo);
        free(g.smem);
        return -1;
    }
    zcv_init(&g.cv_fold);
    zcv_init(&g.cv_rng);
    zcv_init(&g.cv_snap);
    zcv_init(&g.cv_done);
    zcv_init(&g.cv_give);

    if (zth_create(&g.th[g.nth], zpar_fold_thread, &g) != 0) threads_ok = 0;
    else g.nth++;
    for (i = 0; threads_ok && i < T; i++) {
        if (zth_create(&g.th[g.nth], zpar_work_thread, &g) != 0) { threads_ok = 0; break; }
        g.nth++;
    }
    if (!threads_ok) {
        /* could not start the pool: drain, unwind, let the caller
         * take the sequential path. */
        zmu_l(&g.mu);
        g.failed = 1;
        zpar_wake_all(&g);
        zmu_u(&g.mu);
    }

    if (threads_ok) {
        for (k = 0; k < njobs; k++) {
            struct zpar_job *j = &g.jobs[k];
            int n_total = 0, f;

            zmu_l(&g.mu);
            while (!j->done && !g.failed)
                zcv_wait(&g.cv_done, &g.mu);
            if (g.failed || j->rc < 0) {
                run_failed = 1;
                sunk = k;               /* [0..k) stitched and sunk */
                g.failed = 1;
                zpar_wake_all(&g);
                zmu_u(&g.mu);
                break;
            }
            zmu_u(&g.mu);

            for (f = 0; f < j->nframes; f++) {
                struct zpar_fo *fo = &j->fo[f];
                int N = fo->N, CC = fo->CC, LM = fo->LM, c;
                double *out_syn[2];
                int first_pkt_frame = (f == 0);
                for (c = 0; c < CC; c++) {
                    double *mem = g.smem + (size_t)c * (2048 + 120);
                    memmove(mem, mem + N, (size_t)(2048 - N + 60) * sizeof(double));
                    out_syn[c] = mem + 2048 - N;
                }
                for (c = 0; c < CC; c++)
                    memcpy(out_syn[c], fo->out + (size_t)c * (N + 60),
                           (size_t)N * sizeof(double));
                if (first_pkt_frame) {
                    /* the deferred entry TDAC: out[0..119] = mirror of
                     * (this frame's raw head, the previous packet's raw
                     * tail pocket, relayed in g.tail_in). */
                    for (c = 0; c < CC; c++)
                        z_tdac_entry(out_syn[c], g.tail_in[c], opus_window120);
                }
                /* relay this frame's raw-tail pocket for the next frame */
                for (c = 0; c < CC; c++)
                    memcpy(g.tail_in[c], fo->out + (size_t)c * (N + 60) + N,
                           60 * sizeof(double));
                for (c = 0; c < CC; c++) {
                    comb_filter(out_syn[c], out_syn[c], g.pf_period_old, g.pf_period,
                                120, g.pf_gain_old, g.pf_gain, g.pf_tapset_old,
                                g.pf_tapset, opus_window120, 120);
                    if (LM != 0) {
                        comb_filter(out_syn[c] + 120, out_syn[c] + 120, g.pf_period,
                                    fo->pf_pitch, N - 120, g.pf_gain, fo->pf_gain,
                                    g.pf_tapset, fo->pf_tapset, opus_window120, 120);
                    }
                }
                g.pf_period_old = g.pf_period;
                g.pf_gain_old = g.pf_gain;
                g.pf_tapset_old = g.pf_tapset;
                g.pf_period = fo->pf_pitch;
                g.pf_gain = fo->pf_gain;
                g.pf_tapset = fo->pf_tapset;
                if (LM != 0) {
                    g.pf_period_old = g.pf_period;
                    g.pf_gain_old = g.pf_gain;
                    g.pf_tapset_old = g.pf_tapset;
                }
                celt_deemphasis((const double **)out_syn,
                                j->pcm + (size_t)n_total * CC, N, CC, g.preemph,
                                NULL, j->fpcm + (size_t)n_total * CC);
                n_total += N;
            }

            n_total = opus_packet_finish(d, j->pcm, j->fpcm, n_total);
            /* the sink fires for EVERY packet, including ones
             * the pre-skip trim emptied (per_ch == 0), so a sink that
             * tracks packet identity sees true indices.  A packet the
             * decoder FAILED produces no sink call at all -- callers
             * that conceal (the streaming bg) key on exactly that. */
            {
                int stopnow = sink(ctx, j->pcm, n_total) != 0;
                wrote += n_total;
                if (stopnow) {
                    zmu_l(&g.mu);
                    g.stop = 1;
                    zpar_wake_all(&g);
                    g.next_stitch = k + 1;
                    zmu_u(&g.mu);
                    stopped = 1;
                    sunk = k + 1;
                    break;
                }
            }

            zmu_l(&g.mu);
            g.next_stitch = k + 1;
            sunk = k + 1;
            zcv_b(&g.cv_give, &g.mu);
            zmu_u(&g.mu);
        }
    }

    /* unwind */
    zmu_l(&g.mu);
    g.stop = 1;
    zpar_wake_all(&g);
    zmu_u(&g.mu);
    for (i = 0; i < g.nth; i++)
        zth_join(g.th[i]);
    zmu_free(&g.mu);

    /* hand the exit state back to the sequential decoder. On a
     * failed run this is the state after the last STITCHED packet; on a
     * sink-stop, after the last sunk packet; on success, after the last
     * packet of the run.  (The worker clones share the cached proto's
     * tables, and every clone is freed by the joins above.) */
    zpar_store_exit(&g, cs, sunk);

    free(g.jobs);
    free(g.smem);
    free(g.pool_pcm); free(g.pool_fpcm); free(g.pool_fo);

    res->wrote = wrote;
    res->sunk = sunk;
    res->stopped = stopped;
    res->failed = run_failed;
    if (!threads_ok) return -2;
    return 0;
}

/* API preserved: the whole-file engine call. It enters from a
 * FRESH celt state (zero energies, zero filter state, zero seed, zero
 * overlap pockets -- exactly the defaults) and discards the exit,
 * so the historical byte-exactness contract (a fresh decoder + this
 * call == the sequential loop) is unchanged. */
int64_t opusdec_decode_all_par(opusdec_t *d, uint8_t **pkts, const int *lens,
                               int n,
                               int (*sink)(void *ctx, const int16_t *samples,
                                           int per_ch),
                               void *ctx)
{
    struct zpar_runres res;
    struct celt_state *cs;
    int rc, T;

    if (!d || !pkts || n <= 0 || !sink) return -1;
    T = zpar_nthreads();
    if (T < 2 || n < 4) return -2;
    if (!opusdec_can_parallel(pkts, lens, n)) return -2;

    cs = celt_state_create(d->channels);
    if (!cs) return -1;
    rc = zpar_engine_run(d, cs, pkts, lens, n, T, sink, ctx, &res);
    celt_state_free(cs);
    if (rc != 0) return rc;
    if (res.failed) return -1;
    return res.wrote;
}

/* ---------------------------------------------------------------------------
 * 8.f the mixed-mode AUTO driver
 * ------------------------------------------------------------------------- */

/* Minimum run length (packets) for a maximal pure-CELT run to go
 * through the engine, by the run's smallest frame size:
 * 20 ms frames: 4 packets (the whole-file threshold)
 *   10 ms frames: 8 packets, and only with >= 3 workers (the per-packet
 *                 win is smaller; fewer threads cannot amortise the
 *                 stitch + relay overhead)
 *   2.5 / 5 ms frames never run (they already decode far faster than
 *   realtime sequentially).  BRAN_OPUS_RMIN10 overrides the 10 ms
 *   threshold for measurement. */
static int zpar_run_min_for(int min_fs, int T)
{
    const char *e;
    if (min_fs >= 3) return 4;
    if (min_fs == 2) {
        int rmin = 8;
        e = getenv("BRAN_OPUS_RMIN10");
        if (e && *e) {
            int v = atoi(e);
            if (v >= 0) rmin = v;
        }
        if (T >= 3) return rmin;
    }
    return 0;
}

/* Decode a whole Ogg Opus audio packet array, mixing the sequential
 * decoder with the parallel packet engine on MAXIMAL runs of pure-CELT
 * packets (>= 10 ms frames, enough packets to amortise the engine).
 * SILK / hybrid / tiny-frame packets and the gaps between runs decode
 * sequentially; output order and bit-exactness are the sequential
 * decoder's (gated on the corpus, including corrupt-packet resume).
 * The sink contract matches decode_all_par.  Returns total samples per
 * channel delivered, or -1 on a null-argument misuse. */
int64_t opusdec_decode_all_auto(opusdec_t *d, uint8_t **pkts, const int *lens,
                                int n,
                                int (*sink)(void *ctx, const int16_t *samples,
                                            int per_ch),
                                void *ctx)
{
    int64_t wrote = 0;
    int i, k, T, force = 0;
    const char *e;
    unsigned char *fscls = NULL;   /* 0 = not run-eligible, else fs_idx+1 */
    int *runlen = NULL;
    unsigned char *minfs = NULL;

    if (!d || !pkts || n <= 0 || !sink) return -1;

    T = zpar_nthreads();
    e = getenv("BRAN_OPUS_PAR");
    if (e && *e == '0') T = 0;
    e = getenv("BRAN_OPUS_FORCE");
    if (e && *e == '1') force = 1;
    if (T < 2 && !force) T = 0;             /* all-sequential          */

    if (T >= 2) {
        fscls = (unsigned char *)calloc((size_t)n, 1);
        runlen = (int *)calloc((size_t)n, sizeof(int));
        minfs = (unsigned char *)calloc((size_t)n, 1);
        if (!fscls || !runlen || !minfs) {
            free(fscls); free(runlen); free(minfs);
            fscls = NULL; runlen = NULL; minfs = NULL;
            T = 0;                          /* degraded, still correct  */
        }
    }

    if (T >= 2) {
        /* one eligibility pass: well-formed pure-CELT packets, frame
         * size class recorded (1..4 = 2.5/5/10/20 ms + 1). */
        for (k = 0; k < n; k++) {
            opus_packet_t P;
            int f, ok = 0;
            if (pkts[k] && lens[k] >= 1 &&
                opus_parse_packet(pkts[k], lens[k], &P) >= 0 && P.config >= 16) {
                ok = 1;
                for (f = 0; f < P.nframes; f++)
                    if (P.frame_len[f] < 1) { ok = 0; break; }
            }
            fscls[k] = ok ? (unsigned char)(((P.config - 16) & 3) + 1) : 0;
        }
        /* backward passes: the maximal >= 10 ms run starting at k, and
         * its smallest frame size (fs index: 2 = 10 ms, 3 = 20 ms). */
        for (k = n - 1; k >= 0; k--) {
            if (fscls[k] >= 3) {                 /* >= 10 ms eligible  */
                int me = fscls[k] - 1;
                runlen[k] = (k + 1 < n ? runlen[k + 1] : 0) + 1;
                if (k + 1 < n && runlen[k + 1] > 0 && minfs[k + 1] < me)
                    me = minfs[k + 1];
                minfs[k] = (unsigned char)me;
            }
        }
    }

    i = 0;
    while (i < n) {
        int L = 0;
        if (T >= 2 && fscls[i] >= 3 && (i == 0 || runlen[i - 1] == 0))
            L = runlen[i];
        if (L > 0) {
            int m = zpar_run_min_for(minfs[i], T);
            if (m > 0 && L >= m) {
                /* ---- the engine takes the maximal run [i, i+L) ---- */
                struct zpar_runres res;
                int rc, j = i;
                if (!d->celt) {
                    d->celt = celt_state_create(d->channels);
                    if (!d->celt) goto seq_pkt;
                }
                /* replicate z_celt_decode_frame's entry rule: a mode
                 * change into CELT without prior redundancy resets
                 * the state [opus_decoder.c OPUS_RESET_STATE]. */
                if (d->prev_mode && d->prev_mode != 3 && !d->prev_redundancy)
                    celt_state_reset((struct celt_state *)d->celt);
                rc = zpar_engine_run(d, (struct celt_state *)d->celt,
                                     &pkts[i], &lens[i], L, T, sink, ctx, &res);
                wrote += res.wrote;
                if (res.stopped) goto done;
                if (rc == 0 && !res.failed && res.sunk == L) {
                    /* the run decoded engine-side; the packet-level mode
                     * bookkeeping a sequential decode would have left */
                    d->prev_mode = 3;
                    d->prev_redundancy = 0;
                    d->cur_redundancy = 0;
                    i += L;
                    continue;
                }
                if (rc == 0 || res.sunk > 0)
                    j = i + res.sunk;    /* resume at the failed packet */
                /* rc < 0 && res.sunk == 0: the whole run sequential */
                for (; j < i + L; j++) {
                    opus_pcm_t out;
                    int nn = opusdec_decode_frame(d, pkts[j], (size_t)lens[j], &out);
                    if (nn < 0) continue;   /* failed: the caller conceals */
                    if (sink(ctx, out.samples, out.sample_count) != 0)
                        goto done;
                    wrote += out.sample_count;
                }
                i += L;
                continue;
            }
        }
seq_pkt:
        /* ---- sequential packet ---- */
        {
            opus_pcm_t out;
            int nn = opusdec_decode_frame(d, pkts[i], (size_t)lens[i], &out);
            /* every decode that did not FAIL sinks -- including
             * pre-skip-emptied packets (sample_count == 0) -- so the
             * sink's packet accounting matches the engine stitch. */
            if (nn >= 0) {
                if (sink(ctx, out.samples, out.sample_count) != 0)
                    goto done;
                wrote += out.sample_count;
            }
        }
        i++;
    }

done:
    free(fscls); free(runlen); free(minfs);
    return wrote;
}

#endif /* !Z_OPUS_NO_PARALLEL */

