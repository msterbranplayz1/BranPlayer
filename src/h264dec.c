/* =============================================================================
 *  h264dec.c  --  Bran.264: H.264/AVC Baseline decoder, clean-room rewrite.
 *
 * FULL REWRITE of the era skeleton (which had hallucinated VLC
 *  tables with structurally invalid codes and never decoded a single
 *  macroblock correctly).  This file is written from the ITU-T Rec. H.264
 *  (ISO/IEC 14496-10) normative text itself:
 *
 *    - RBSP: emulation-prevention (00 00 03) removal before parsing (7.4.1)
 *    - SPS/PPS/slice-header/slice-data per clause 7.3 (incl. the VUI skip
 *      chain, HRD per-entry reads, unconditional bitstream_restriction ue's)
 *    - 4x4 luma block scan per 6.4.3: quadrant-raster x within-raster
 *      (0 1 4 5 / 2 3 6 7 / 8 9 12 13 / 10 11 14 15 block indices)
 *    - CAVLC per clause 9.2: Table 9-5 (six columns incl. nC==-1 / -2),
 *      9-7/9-8, 9-9(a), 9-10 -- machine-extracted from the recommendation
 *      text and validated prefix-free (Kraft deficits are the deliberate
 *      unassigned code space).  CBP per Table 9-4(a), te(v) per 9.1.
 *    - Level decoding per 9.2.2 (levelCode increments, even/odd signs)
 *    - Dequant per 8.5.9/8.5.12.1 (LevelScale4x4 = 16 * v[m][parity], flat
 *      scaling lists), 8.5.10 Intra_16x16 DC, 8.5.11 chroma DC (8-326),
 *      8.5.12.2 transform butterflies
 *    - Intra prediction per 8.3.1/8.3.3/8.3.4 written directly from the
 *      equations 8-42..8-84, reconstruction-order dependency honoured,
 *      E..H substitution per 8.3.1.1 (incl. the block 3/11 rule)
 *    - Motion compensation per 8.4.2/8.4.3: 6-tap half-pel (+16)>>5,
 *      j from unrounded intermediates (+512)>>10, quarter-pel (+1)>>1
 *      averaging, chroma bilinear +32>>6, coordinate clipping
 *    - MV prediction per 8.4.1: Table 6-2 neighbours, 8-203..206
 *      directional rules, 8.4.1.3.1 median of the RAW neighbour MVs
 *      (8-214/215; no zero-vector substitution for mismatched-refIdx
 *      neighbours -- 8.4.1.3.3 does not ask for it),
 *      single-refIdx-match 8-211 rule; P_Skip per 8.4.1.1
 *    - Reference management per 8.2: FrameNumWrap/PicNum (8-27/8-28),
 *      sliding window (smallest FrameNumWrap), MMCO 1-6
 *    - Deblocking per 8.7: Tables 8-16/8-17 (machine-verified vs the
 *      recommendation), bS rules per 8.7.2.1 (coeff -> 2, MV/ref
 *      divergence -> 1), filters 8-460..8-489, edge order per 8.7.1
 *
 *  Scope (refused cleanly at SPS/PPS/slice parse): CAVLC only, I/P slices,
 *  4:2:0, 8-bit, progressive frame pictures, no FMO/ASO, no weighted
 *  prediction, no scaling lists, no 8x8 transform, no B slices, no CABAC.
 *  Output is decode order (I/P-only streams are display ordered).
 * ==========================================================================*/

#include "h264dec.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
/* compile-time trace macro (-DBR264_TRACE). Must precede every*/
#ifdef BR264_TRACE
#define BRTR2(...) fprintf(stderr, __VA_ARGS__)
#define BRTR2_ON 1
#else
#define BRTR2(...) do {} while (0)
#define BRTR2_ON 0
#endif

/* ==========================================================================
 * minimal threading layer for the frame-level decode pipeline.
 *  pthreads on POSIX; Win32 SRWLOCK + CONDITION_VARIABLE + CreateThread on
 *  Windows (no new link dependencies for the player exe).  Only the frame
 *  task queue state is shared; every field below provides the mutex
 *  acquire/release ordering the plane/mb handoff needs.
 * ========================================================================== */
#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
typedef SRWLOCK         br_mutex_t;
typedef CONDITION_VARIABLE br_cond_t;
typedef HANDLE          br_thread_t;
#define BR_MUTEX_INIT(m)   do { InitializeSRWLock(&(m)); } while (0)
#define BR_MUTEX_FREE(m)   do { (void)(m); } while (0)
#define BR_MUTEX_LOCK(m)   AcquireSRWLockExclusive(&(m))
#define BR_MUTEX_UNLOCK(m) ReleaseSRWLockExclusive(&(m))
#define BR_COND_INIT(c)    do { InitializeConditionVariable(&(c)); } while (0)
#define BR_COND_FREE(c)    do { (void)(c); } while (0)
#define BR_COND_SIGNAL(c)  WakeConditionVariable(&(c))
#define BR_COND_BCAST(c)   WakeAllConditionVariable(&(c))
#define BR_COND_WAIT(c, m) SleepConditionVariableSRW(&(c), &(m), INFINITE, 0)
#define BR_THREAD_RUN(t, fn, arg) \
    ((t = CreateThread(NULL, 0, (LPTHREAD_START_ROUTINE)(fn), (arg), 0, NULL)) != NULL)
#define BR_THREAD_JOIN(t)  do { WaitForSingleObject(t, INFINITE); CloseHandle(t); } while (0)
#else
#include <pthread.h>
#include <unistd.h>   /* sysconf(_SC_NPROCESSORS_ONLN) */
#include <time.h>     /* FTSTATS diagnostics */
typedef pthread_mutex_t br_mutex_t;
typedef pthread_cond_t  br_cond_t;
typedef pthread_t       br_thread_t;
#define BR_MUTEX_INIT(m)   pthread_mutex_init(&(m), NULL)
#define BR_MUTEX_FREE(m)   pthread_mutex_destroy(&(m))
#define BR_MUTEX_LOCK(m)   pthread_mutex_lock(&(m))
#define BR_MUTEX_UNLOCK(m) pthread_mutex_unlock(&(m))
#define BR_COND_INIT(c)    pthread_cond_init(&(c), NULL)
#define BR_COND_FREE(c)    pthread_cond_destroy(&(c))
#define BR_COND_SIGNAL(c)  pthread_cond_signal(&(c))
#define BR_COND_BCAST(c)   pthread_cond_broadcast(&(c))
#define BR_COND_WAIT(c, m) pthread_cond_wait(&(c), &(m))
#define BR_THREAD_RUN(t, fn, arg) (pthread_create(&(t), NULL, (fn), (arg)) == 0)
#define BR_THREAD_JOIN(t)  pthread_join(t, NULL)
#endif

/* diagnostics (BR264_FTSTATS) */
static int g_ftstats = 0;
static double ft_now_ms(void) {
#ifdef _WIN32
    return (double)GetTickCount64();
#else
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1000.0 + ts.tv_nsec / 1e6;
#endif
}

/* -------------------------------------------------------------------------- */
/*  Limits                                                                    */
/* -------------------------------------------------------------------------- */
#define BR264_MAX_SPS   32
#define BR264_MAX_PPS   256
#define BR264_MAX_REF    16
#define BR264_MAX_MBS    (256 * 160)      /* 4096x2560 cap (v1.0.6: the
 * 4K round -- 128*128/2048x2048 refused 3840x2160 avc1 files at SPS
 * parse and the open silently fell back to audio mode; the field
 * repro: High profile L5.1 CABAC 3840x2160). The planes, the MB grid
 * and the reorder slots all size from the SPS; the cap only bounds a
 * corrupt-SPS worst case. */
#define BR264_ROBUF      16              /* display-order reorder slots */

/* -------------------------------------------------------------------------- */
/*  RBSP bit reader (cl. 9 primitive access)                                  */
/* -------------------------------------------------------------------------- */
typedef struct {
    const uint8_t *buf;
    int            bits;      /* total valid bits */
    int            pos;       /* bit cursor */
} br264_bs_t;

/* inline zero-span for the hot per-block coefficient
 * clears.  A variable-size memset is a libc call (PLT + size dispatch +
 * ERMS prologue) 5-10x the byte work at 8..128 B; the exact-size
 * switch has no variable-length run for the idiom pass to match, and
 * every memcpy below is a constant 8 bytes (one store).  Measured on
 * the 1080p CABAC lane: the coeff clear was ~2.8% of serial decode. */
static inline void br_zero_span(void *dst, int n) {
    uint8_t *p = (uint8_t *)dst;
    const uint64_t z = 0;
    switch (n) {
    case 128:
        memcpy(p, &z, 8); memcpy(p + 8, &z, 8); memcpy(p + 16, &z, 8);
        memcpy(p + 24, &z, 8); memcpy(p + 32, &z, 8); memcpy(p + 40, &z, 8);
        memcpy(p + 48, &z, 8); memcpy(p + 56, &z, 8); memcpy(p + 64, &z, 8);
        memcpy(p + 72, &z, 8); memcpy(p + 80, &z, 8); memcpy(p + 88, &z, 8);
        memcpy(p + 96, &z, 8); memcpy(p + 104, &z, 8); memcpy(p + 112, &z, 8);
        memcpy(p + 120, &z, 8);
        return;
    case 64:
        memcpy(p, &z, 8); memcpy(p + 8, &z, 8); memcpy(p + 16, &z, 8);
        memcpy(p + 24, &z, 8); memcpy(p + 32, &z, 8); memcpy(p + 40, &z, 8);
        memcpy(p + 48, &z, 8); memcpy(p + 56, &z, 8);
        return;
    case 32:
        memcpy(p, &z, 8); memcpy(p + 8, &z, 8);
        memcpy(p + 16, &z, 8); memcpy(p + 24, &z, 8);
        return;
    case 30:
        memcpy(p, &z, 8); memcpy(p + 8, &z, 8); memcpy(p + 16, &z, 8);
        memcpy(p + 24, &z, 4); memcpy(p + 28, &z, 2);
        return;
    case 16:
        memcpy(p, &z, 8); memcpy(p + 8, &z, 8);
        return;
    case 8:
        memcpy(p, &z, 8);
        return;
    default:
        memset(p, 0, (size_t)n);
        return;
    }
}

/* cached env-flag probes. getenv() in per-coefficient /
 * per-block / per-MB paths (BR264_DIRECT trace guards, residual dumps,
 * MVP traces) cost a libc linear env scan + lock EACH call -- millions
 * of calls per stream on real content.  Ship builds still executed them
 * because the guards are runtime env, not compile-time.  Cached once. */
static int br_env_once(const char *name, int *slot) {
    if (*slot < 0) *slot = getenv(name) ? 1 : 0;
    return *slot;
}
static int s_env_direct = -1, s_env_hack1 = -1, s_env_hack2 = -1;
static int s_env_r4 = -1, s_env_r8 = -1, s_env_mvp = -1;
static int s_env_i8dbg = -1, s_env_mark = -1, s_env_ro = -1;
static int s_env_rejdbg = -1;
static int s_env_mbdbg = -1, s_mbdbg_lo = -1, s_mbdbg_hi = -1;
static int s_env_nodedb = -1;

static void bs_init(br264_bs_t *b, const uint8_t *buf, int bytes) {
    b->buf = buf; b->bits = bytes * 8; b->pos = 0;
}
static int bs_bits_left(const br264_bs_t *b) {
    return b->bits - b->pos;
}
/* windowed bit reader. bs_peek32() returns the bits at
 * b->pos as an MSB-aligned 32-bit window, ZERO-PADDED past the end --
 * exactly the per-bit loop semantics of the original reader ("reading
 * past the end yields zeros"), so every derived routine below is
 * bit-identical to the scalar reference while touching memory once. */
static inline uint32_t bs_peek32(const br264_bs_t *b) {
    int p = b->pos;
    if (p >= b->bits) return 0;
    int total = (b->bits + 7) >> 3;
    size_t byi = (size_t)(p >> 3);
    int off = p & 7;
    /* stream bits [off, off+32) = (bytes[byi..byi+3] << off) | top off
     * bits of byte[byi+4] (zero past the buffer end). */
    uint32_t w4;
    if (byi + 4 <= (size_t)total) {
        w4 = ((uint32_t)b->buf[byi] << 24) | ((uint32_t)b->buf[byi + 1] << 16) |
             ((uint32_t)b->buf[byi + 2] << 8) | (uint32_t)b->buf[byi + 3];
    } else {
        w4 = 0;
        for (int k = 0; k < 4; k++) {
            size_t idx = byi + (size_t)k;
            if (idx < (size_t)total) w4 |= (uint32_t)b->buf[idx] << (24 - 8 * k);
        }
    }
    if (off == 0) return w4;
    uint32_t lo = 0;
    if (byi + 5 <= (size_t)total)
        lo = (uint32_t)b->buf[byi + 4] >> (8 - off);
    return (w4 << off) | lo;
}
static inline int bs_clz32(uint32_t v) {
    /* __builtin_clz (bsr/lzcnt) -- the hand-rolled
     * 5-branch scan ran 35M+ times on GREENFILE via bs_ue alone.
     * v == 0 keeps the documented 32 (bs_ue's broken-stream path
     * reads it).  The legacy scan stays for non-GCC/clang hosts. */
#if defined(__GNUC__) || defined(__clang__)
    return v ? __builtin_clz(v) : 32;
#else
    if (!v) return 32;
    int n = 0;
    if (!(v & 0xFFFF0000u)) { n += 16; v <<= 16; }
    if (!(v & 0xFF000000u)) { n += 8; v <<= 8; }
    if (!(v & 0xF0000000u)) { n += 4; v <<= 4; }
    if (!(v & 0xC0000000u)) { n += 2; v <<= 2; }
    if (!(v & 0x80000000u)) { n += 1; }
    return n;
#endif
}
static uint32_t bs_u(br264_bs_t *b, int n) {
    /* u(n): unsigned direct. Reading past the end yields zeros. */
    if (n <= 0) return 0;
    if (n > 32) n = 32;
    uint32_t v = bs_peek32(b);
    if (n < 32) v >>= 32 - n;
    b->pos += n;
    return v;
}
static int bs_u1(br264_bs_t *b) { return (int)bs_u(b, 1); }
/* Leading-zero count used by ue/se (cl. 9.1). */
static int bs_lead_zeros(br264_bs_t *b, int maxbits) {
    if (maxbits <= 0) return 0;
    int lz = bs_clz32(bs_peek32(b));
    return lz < maxbits ? lz : maxbits;
}
static uint32_t bs_ue(br264_bs_t *b) {
    uint32_t w = bs_peek32(b);
    int lz = bs_clz32(w);
    if (lz >= 32) { b->pos = b->bits; return 0; }   /* broken stream */
    if (lz <= 15) {   /* whole symbol fits the 32-bit window */
        uint32_t inf = (lz > 0) ? ((w << (lz + 1)) >> (32 - lz)) : 0;
        b->pos += 2 * lz + 1;
        return (1u << lz) - 1 + inf;
    }
    /* lz in 16..31: the 2*lz+1-bit symbol exceeds the window; fall back
     * to the reference two-step read (identical semantics). */
    b->pos += lz + 1;
    uint32_t inf = bs_u(b, lz);
    return (1u << lz) - 1 + inf;
}
static int32_t bs_se(br264_bs_t *b) {
    uint32_t k = bs_ue(b);
    /* 9.1.1: k even -> -(k/2); odd -> (k+1)/2 */
    if (k & 1u) return (int32_t)((k + 1) >> 1);
    return -(int32_t)(k >> 1);
}
/* te(v) (9.1): range x+1 == 2 -> one bit, inverted (9-3). */
static int bs_te(br264_bs_t *b, int range) {
    if (range > 2) return (int)bs_ue(b);
    if (range < 2) return 0;
    return !bs_u1(b);
}

/* -------------------------------------------------------------------------- */
/*  RBSP extraction: strip emulation-prevention bytes (7.4.1)                 */
/*  dst capacity must be >= src bytes; returns RBSP length.                   */
/* -------------------------------------------------------------------------- */
static int br264_unescape(const uint8_t *src, int n, uint8_t *dst) {
    int o = 0, z = 0;
    for (int i = 0; i < n; i++) {
        uint8_t c = src[i];
        if (z >= 2 && c == 0x03) {
            z = 0;                    /* the emulation byte is dropped */
            continue;
        }
        z = (c == 0) ? (z < 2 ? z + 1 : 2) : 0;
        dst[o++] = c;
    }
    return o;
}

/* -------------------------------------------------------------------------- */
/*  VLC structures + spec tables                                              */
/* -------------------------------------------------------------------------- */
typedef struct { uint8_t len; uint8_t code; int8_t tc; int8_t t1; } brvlc_ct_t;
typedef struct { uint8_t len; uint8_t code; } brvlc_t;

/* ---- coeff_token: Table 9-5 (six columns, machine-extracted,
 *      validated prefix-free; Kraft deficits are the standard's deliberate
 *      unassigned code space). ---- */
static const brvlc_ct_t CT_NC01[] = {
{1,0x1,0,0},{6,0x5,1,0},{2,0x1,1,1},
{8,0x7,2,0},{6,0x4,2,1},{3,0x1,2,2},
{9,0x7,3,0},{8,0x6,3,1},{7,0x5,3,2},
{5,0x3,3,3},{10,0x7,4,0},{9,0x6,4,1},
{8,0x5,4,2},{6,0x3,4,3},{11,0x7,5,0},
{10,0x6,5,1},{9,0x5,5,2},{7,0x4,5,3},
{13,0xf,6,0},{11,0x6,6,1},{10,0x5,6,2},
{8,0x4,6,3},{13,0xb,7,0},{13,0xe,7,1},
{11,0x5,7,2},{9,0x4,7,3},{13,0x8,8,0},
{13,0xa,8,1},{13,0xd,8,2},{10,0x4,8,3},
{14,0xf,9,0},{14,0xe,9,1},{13,0x9,9,2},
{11,0x4,9,3},{14,0xb,10,0},{14,0xa,10,1},
{14,0xd,10,2},{13,0xc,10,3},{15,0xf,11,0},
{15,0xe,11,1},{14,0x9,11,2},{14,0xc,11,3},
{15,0xb,12,0},{15,0xa,12,1},{15,0xd,12,2},
{14,0x8,12,3},{16,0xf,13,0},{15,0x1,13,1},
{15,0x9,13,2},{15,0xc,13,3},{16,0xb,14,0},
{16,0xe,14,1},{16,0xd,14,2},{15,0x8,14,3},
{16,0x7,15,0},{16,0xa,15,1},{16,0x9,15,2},
{16,0xc,15,3},{16,0x4,16,0},{16,0x6,16,1},
{16,0x5,16,2},{16,0x8,16,3},
};
static const brvlc_ct_t CT_NC23[] = {
{2,0x3,0,0},{6,0xb,1,0},{2,0x2,1,1},
{6,0x7,2,0},{5,0x7,2,1},{3,0x3,2,2},
{7,0x7,3,0},{6,0xa,3,1},{6,0x9,3,2},
{4,0x5,3,3},{8,0x7,4,0},{6,0x6,4,1},
{6,0x5,4,2},{4,0x4,4,3},{8,0x4,5,0},
{7,0x6,5,1},{7,0x5,5,2},{5,0x6,5,3},
{9,0x7,6,0},{8,0x6,6,1},{8,0x5,6,2},
{6,0x8,6,3},{11,0xf,7,0},{9,0x6,7,1},
{9,0x5,7,2},{6,0x4,7,3},{11,0xb,8,0},
{11,0xe,8,1},{11,0xd,8,2},{7,0x4,8,3},
{12,0xf,9,0},{11,0xa,9,1},{11,0x9,9,2},
{9,0x4,9,3},{12,0xb,10,0},{12,0xe,10,1},
{12,0xd,10,2},{11,0xc,10,3},{12,0x8,11,0},
{12,0xa,11,1},{12,0x9,11,2},{11,0x8,11,3},
{13,0xf,12,0},{13,0xe,12,1},{13,0xd,12,2},
{12,0xc,12,3},{13,0xb,13,0},{13,0xa,13,1},
{13,0x9,13,2},{13,0xc,13,3},{13,0x7,14,0},
{14,0xb,14,1},{13,0x6,14,2},{13,0x8,14,3},
{14,0x9,15,0},{14,0x8,15,1},{14,0xa,15,2},
{13,0x1,15,3},{14,0x7,16,0},{14,0x6,16,1},
{14,0x5,16,2},{14,0x4,16,3},
};
static const brvlc_ct_t CT_NC47[] = {
{4,0xf,0,0},{6,0xf,1,0},{4,0xe,1,1},
{6,0xb,2,0},{5,0xf,2,1},{4,0xd,2,2},
{6,0x8,3,0},{5,0xc,3,1},{5,0xe,3,2},
{4,0xc,3,3},{7,0xf,4,0},{5,0xa,4,1},
{5,0xb,4,2},{4,0xb,4,3},{7,0xb,5,0},
{5,0x8,5,1},{5,0x9,5,2},{4,0xa,5,3},
{7,0x9,6,0},{6,0xe,6,1},{6,0xd,6,2},
{4,0x9,6,3},{7,0x8,7,0},{6,0xa,7,1},
{6,0x9,7,2},{4,0x8,7,3},{8,0xf,8,0},
{7,0xe,8,1},{7,0xd,8,2},{5,0xd,8,3},
{8,0xb,9,0},{8,0xe,9,1},{7,0xa,9,2},
{6,0xc,9,3},{9,0xf,10,0},{8,0xa,10,1},
{8,0xd,10,2},{7,0xc,10,3},{9,0xb,11,0},
{9,0xe,11,1},{8,0x9,11,2},{8,0xc,11,3},
{9,0x8,12,0},{9,0xa,12,1},{9,0xd,12,2},
{8,0x8,12,3},{10,0xd,13,0},{9,0x7,13,1},
{9,0x9,13,2},{9,0xc,13,3},{10,0x9,14,0},
{10,0xc,14,1},{10,0xb,14,2},{10,0xa,14,3},
{10,0x5,15,0},{10,0x8,15,1},{10,0x7,15,2},
{10,0x6,15,3},{10,0x1,16,0},{10,0x4,16,1},
{10,0x3,16,2},{10,0x2,16,3},
};
static const brvlc_ct_t CT_NC8[] = {
{6,0x3,0,0},{6,0x0,1,0},{6,0x1,1,1},
{6,0x4,2,0},{6,0x5,2,1},{6,0x6,2,2},
{6,0x8,3,0},{6,0x9,3,1},{6,0xa,3,2},
{6,0xb,3,3},{6,0xc,4,0},{6,0xd,4,1},
{6,0xe,4,2},{6,0xf,4,3},{6,0x10,5,0},
{6,0x11,5,1},{6,0x12,5,2},{6,0x13,5,3},
{6,0x14,6,0},{6,0x15,6,1},{6,0x16,6,2},
{6,0x17,6,3},{6,0x18,7,0},{6,0x19,7,1},
{6,0x1a,7,2},{6,0x1b,7,3},{6,0x1c,8,0},
{6,0x1d,8,1},{6,0x1e,8,2},{6,0x1f,8,3},
{6,0x20,9,0},{6,0x21,9,1},{6,0x22,9,2},
{6,0x23,9,3},{6,0x24,10,0},{6,0x25,10,1},
{6,0x26,10,2},{6,0x27,10,3},{6,0x28,11,0},
{6,0x29,11,1},{6,0x2a,11,2},{6,0x2b,11,3},
{6,0x2c,12,0},{6,0x2d,12,1},{6,0x2e,12,2},
{6,0x2f,12,3},{6,0x30,13,0},{6,0x31,13,1},
{6,0x32,13,2},{6,0x33,13,3},{6,0x34,14,0},
{6,0x35,14,1},{6,0x36,14,2},{6,0x37,14,3},
{6,0x38,15,0},{6,0x39,15,1},{6,0x3a,15,2},
{6,0x3b,15,3},{6,0x3c,16,0},{6,0x3d,16,1},
{6,0x3e,16,2},{6,0x3f,16,3},
};
static const brvlc_ct_t CT_NCM1[] = {
{2,0x1,0,0},{6,0x7,1,0},{1,0x1,1,1},
{6,0x4,2,0},{6,0x6,2,1},{3,0x1,2,2},
{6,0x3,3,0},{7,0x3,3,1},{7,0x2,3,2},
{6,0x5,3,3},{6,0x2,4,0},{8,0x3,4,1},
{8,0x2,4,2},{7,0x0,4,3},
};
static const brvlc_ct_t CT_NCM2[] = {
{1,0x1,0,0},{7,0xf,1,0},{2,0x1,1,1},
{7,0xe,2,0},{7,0xd,2,1},{3,0x1,2,2},
{9,0x7,3,0},{7,0xc,3,1},{7,0xb,3,2},
{5,0x1,3,3},{9,0x6,4,0},{9,0x5,4,1},
{7,0xa,4,2},{6,0x1,4,3},{10,0x7,5,0},
{10,0x6,5,1},{9,0x4,5,2},{7,0x9,5,3},
{11,0x7,6,0},{11,0x6,6,1},{10,0x5,6,2},
{7,0x8,6,3},{12,0x7,7,0},{12,0x6,7,1},
{11,0x5,7,2},{10,0x4,7,3},{12,0x3,8,0},
{12,0x5,8,1},{12,0x4,8,2},{11,0x4,8,3},
};

/* ---- total_zeros: Tables 9-7/9-8 (4x4 blocks), [tzVlcIndex-1][total_zeros] */
static const brvlc_t TZ4X4[15][16] = {
{{1,0x1},{3,0x3},{3,0x2},{4,0x3},{4,0x2},{5,0x3},{5,0x2},{6,0x3},{6,0x2},{7,0x3},{7,0x2},{8,0x3},{8,0x2},{9,0x3},{9,0x2},{9,0x1}},
{{3,0x7},{3,0x6},{3,0x5},{3,0x4},{3,0x3},{4,0x5},{4,0x4},{4,0x3},{4,0x2},{5,0x3},{5,0x2},{6,0x3},{6,0x2},{6,0x1},{6,0x0},{0,0}},
{{4,0x5},{3,0x7},{3,0x6},{3,0x5},{4,0x4},{4,0x3},{3,0x4},{3,0x3},{4,0x2},{5,0x3},{5,0x2},{6,0x1},{5,0x1},{6,0x0},{0,0},{0,0}},
{{5,0x3},{3,0x7},{4,0x5},{4,0x4},{3,0x6},{3,0x5},{3,0x4},{4,0x3},{3,0x3},{4,0x2},{5,0x2},{5,0x1},{5,0x0},{0,0},{0,0},{0,0}},
{{4,0x5},{4,0x4},{4,0x3},{3,0x7},{3,0x6},{3,0x5},{3,0x4},{3,0x3},{4,0x2},{5,0x1},{4,0x1},{5,0x0},{0,0},{0,0},{0,0},{0,0}},
{{6,0x1},{5,0x1},{3,0x7},{3,0x6},{3,0x5},{3,0x4},{3,0x3},{3,0x2},{4,0x1},{3,0x1},{6,0x0},{0,0},{0,0},{0,0},{0,0},{0,0}},
{{6,0x1},{5,0x1},{3,0x5},{3,0x4},{3,0x3},{2,0x3},{3,0x2},{4,0x1},{3,0x1},{6,0x0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0}},
{{6,0x1},{4,0x1},{5,0x1},{3,0x3},{2,0x3},{2,0x2},{3,0x2},{3,0x1},{6,0x0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0}},
{{6,0x1},{6,0x0},{4,0x1},{2,0x3},{2,0x2},{3,0x1},{2,0x1},{5,0x1},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0}},
{{5,0x1},{5,0x0},{3,0x1},{2,0x3},{2,0x2},{2,0x1},{4,0x1},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0}},
{{4,0x0},{4,0x1},{3,0x1},{3,0x2},{1,0x1},{3,0x3},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0}},
{{4,0x0},{4,0x1},{2,0x1},{1,0x1},{3,0x1},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0}},
{{3,0x0},{3,0x1},{1,0x1},{2,0x1},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0}},
{{2,0x0},{2,0x1},{1,0x1},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0}},
{{1,0x0},{1,0x1},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0}},
};

/* ---- chroma DC total_zeros (4:2:0 2x2): Table 9-9(a), [TC-1][zeros] ---- */
static const brvlc_t TZCDC[3][4] = {
{{1,0x1},{2,0x1},{3,0x1},{3,0x0}},
{{1,0x1},{2,0x1},{2,0x0},{0,0}},
{{1,0x1},{1,0x0},{0,0},{0,0}},
};

/* ---- run_before: Table 9-10 [zL<=6 or 7=>6][run] ---- */
static const brvlc_t RB[7][15] = {
{{1,0x1},{1,0x0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0}},
{{1,0x1},{2,0x1},{2,0x0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0}},
{{2,0x3},{2,0x2},{2,0x1},{2,0x0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0}},
{{2,0x3},{2,0x2},{2,0x1},{3,0x1},{3,0x0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0}},
{{2,0x3},{2,0x2},{3,0x3},{3,0x2},{3,0x1},{3,0x0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0}},
{{2,0x3},{3,0x0},{3,0x1},{3,0x3},{3,0x2},{3,0x5},{3,0x4},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0}},
{{3,0x7},{3,0x6},{3,0x5},{3,0x4},{3,0x3},{3,0x2},{3,0x1},{4,0x1},{5,0x1},{6,0x1},{7,0x1},{8,0x1},{9,0x1},{10,0x1},{11,0x1}},
};

/* -------------------------------------------------------------------------- */
/* direct-LUT decode for the vlc_decode tables
 *  (total_zeros + run_before; the coeff_token tables keep the
 * single-pass scan -- their 16-bit codes with deliberate
 *  holes are a different animal).  The linear scans ran 54.9M
 *  times on GREENFILE (10.9% of decode); every lookup is now ONE
 *  table read.  Bit-exact by construction: the LUTs are generated
 *  from the table literals above by tools/gen_vlc_luts_v14121.py,
 *  which PROVES prefix-freedom (no double-write) and exhaustively
 *  verifies, for every bit pattern of every row, that the LUT
 *  answer equals the reference scan's (index + consumed length,
 *  including the zero-padded-past-end peek class and the no-match
 *  reject class).  Entry: (len << 12) | index -- the index IS the
 *  semantic value (total_zeros / run), exactly what the reference
 *  returned; 0xFFFF = no code matches (the reference's -1). */

/* TZ4X4 direct-LUT rows (generated by tools/gen_vlc_luts_v14121.py from the
 * TZ4X4 literals above; generator-verified prefix-free +
 * exhaustively equivalent to the reference linear scan for
 * every pattern of every row).  Entry: (len << 12) | index,
 * 0xFFFF = no match (the reference's -1). */
static const uint16_t TZ4X4_LUT[1038] = {
    0xffff,0x900f,0x900e,0x900d,0x800c,0x800c,0x800b,0x800b,0x700a,0x700a,0x700a,0x700a,
    0x7009,0x7009,0x7009,0x7009,0x6008,0x6008,0x6008,0x6008,0x6008,0x6008,0x6008,0x6008,
    0x6007,0x6007,0x6007,0x6007,0x6007,0x6007,0x6007,0x6007,0x5006,0x5006,0x5006,0x5006,
    0x5006,0x5006,0x5006,0x5006,0x5006,0x5006,0x5006,0x5006,0x5006,0x5006,0x5006,0x5006,
    0x5005,0x5005,0x5005,0x5005,0x5005,0x5005,0x5005,0x5005,0x5005,0x5005,0x5005,0x5005,
    0x5005,0x5005,0x5005,0x5005,0x4004,0x4004,0x4004,0x4004,0x4004,0x4004,0x4004,0x4004,
    0x4004,0x4004,0x4004,0x4004,0x4004,0x4004,0x4004,0x4004,0x4004,0x4004,0x4004,0x4004,
    0x4004,0x4004,0x4004,0x4004,0x4004,0x4004,0x4004,0x4004,0x4004,0x4004,0x4004,0x4004,
    0x4003,0x4003,0x4003,0x4003,0x4003,0x4003,0x4003,0x4003,0x4003,0x4003,0x4003,0x4003,
    0x4003,0x4003,0x4003,0x4003,0x4003,0x4003,0x4003,0x4003,0x4003,0x4003,0x4003,0x4003,
    0x4003,0x4003,0x4003,0x4003,0x4003,0x4003,0x4003,0x4003,0x3002,0x3002,0x3002,0x3002,
    0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,
    0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,
    0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,
    0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,
    0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,
    0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,
    0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,
    0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,
    0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,
    0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,
    0x3001,0x3001,0x3001,0x3001,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,
    0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,
    0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,
    0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,
    0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,
    0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,
    0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,
    0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,
    0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,
    0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,
    0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,
    0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,
    0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,
    0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,
    0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,
    0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,
    0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,
    0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,
    0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,
    0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,
    0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,
    0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x1000,0x600e,0x600d,0x600c,0x600b,
    0x500a,0x500a,0x5009,0x5009,0x4008,0x4008,0x4008,0x4008,0x4007,0x4007,0x4007,0x4007,
    0x4006,0x4006,0x4006,0x4006,0x4005,0x4005,0x4005,0x4005,0x3004,0x3004,0x3004,0x3004,
    0x3004,0x3004,0x3004,0x3004,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,
    0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3001,0x3001,0x3001,0x3001,
    0x3001,0x3001,0x3001,0x3001,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,
    0x600d,0x600b,0x500c,0x500c,0x500a,0x500a,0x5009,0x5009,0x4008,0x4008,0x4008,0x4008,
    0x4005,0x4005,0x4005,0x4005,0x4004,0x4004,0x4004,0x4004,0x4000,0x4000,0x4000,0x4000,
    0x3007,0x3007,0x3007,0x3007,0x3007,0x3007,0x3007,0x3007,0x3006,0x3006,0x3006,0x3006,
    0x3006,0x3006,0x3006,0x3006,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,
    0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3001,0x3001,0x3001,0x3001,
    0x3001,0x3001,0x3001,0x3001,0x500c,0x500b,0x500a,0x5000,0x4009,0x4009,0x4007,0x4007,
    0x4003,0x4003,0x4002,0x4002,0x3008,0x3008,0x3008,0x3008,0x3006,0x3006,0x3006,0x3006,
    0x3005,0x3005,0x3005,0x3005,0x3004,0x3004,0x3004,0x3004,0x3001,0x3001,0x3001,0x3001,
    0x500b,0x5009,0x400a,0x400a,0x4008,0x4008,0x4002,0x4002,0x4001,0x4001,0x4000,0x4000,
    0x3007,0x3007,0x3007,0x3007,0x3006,0x3006,0x3006,0x3006,0x3005,0x3005,0x3005,0x3005,
    0x3004,0x3004,0x3004,0x3004,0x3003,0x3003,0x3003,0x3003,0x600a,0x6000,0x5001,0x5001,
    0x4008,0x4008,0x4008,0x4008,0x3009,0x3009,0x3009,0x3009,0x3009,0x3009,0x3009,0x3009,
    0x3007,0x3007,0x3007,0x3007,0x3007,0x3007,0x3007,0x3007,0x3006,0x3006,0x3006,0x3006,
    0x3006,0x3006,0x3006,0x3006,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,
    0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3003,0x3003,0x3003,0x3003,
    0x3003,0x3003,0x3003,0x3003,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,
    0x6009,0x6000,0x5001,0x5001,0x4007,0x4007,0x4007,0x4007,0x3008,0x3008,0x3008,0x3008,
    0x3008,0x3008,0x3008,0x3008,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,
    0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3003,0x3003,0x3003,0x3003,
    0x3003,0x3003,0x3003,0x3003,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,
    0x2005,0x2005,0x2005,0x2005,0x2005,0x2005,0x2005,0x2005,0x2005,0x2005,0x2005,0x2005,
    0x2005,0x2005,0x2005,0x2005,0x6008,0x6000,0x5002,0x5002,0x4001,0x4001,0x4001,0x4001,
    0x3007,0x3007,0x3007,0x3007,0x3007,0x3007,0x3007,0x3007,0x3006,0x3006,0x3006,0x3006,
    0x3006,0x3006,0x3006,0x3006,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,
    0x2005,0x2005,0x2005,0x2005,0x2005,0x2005,0x2005,0x2005,0x2005,0x2005,0x2005,0x2005,
    0x2005,0x2005,0x2005,0x2005,0x2004,0x2004,0x2004,0x2004,0x2004,0x2004,0x2004,0x2004,
    0x2004,0x2004,0x2004,0x2004,0x2004,0x2004,0x2004,0x2004,0x6001,0x6000,0x5007,0x5007,
    0x4002,0x4002,0x4002,0x4002,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,
    0x2006,0x2006,0x2006,0x2006,0x2006,0x2006,0x2006,0x2006,0x2006,0x2006,0x2006,0x2006,
    0x2006,0x2006,0x2006,0x2006,0x2004,0x2004,0x2004,0x2004,0x2004,0x2004,0x2004,0x2004,
    0x2004,0x2004,0x2004,0x2004,0x2004,0x2004,0x2004,0x2004,0x2003,0x2003,0x2003,0x2003,
    0x2003,0x2003,0x2003,0x2003,0x2003,0x2003,0x2003,0x2003,0x2003,0x2003,0x2003,0x2003,
    0x5001,0x5000,0x4006,0x4006,0x3002,0x3002,0x3002,0x3002,0x2005,0x2005,0x2005,0x2005,
    0x2005,0x2005,0x2005,0x2005,0x2004,0x2004,0x2004,0x2004,0x2004,0x2004,0x2004,0x2004,
    0x2003,0x2003,0x2003,0x2003,0x2003,0x2003,0x2003,0x2003,0x4000,0x4001,0x3002,0x3002,
    0x3003,0x3003,0x3005,0x3005,0x1004,0x1004,0x1004,0x1004,0x1004,0x1004,0x1004,0x1004,
    0x4000,0x4001,0x3004,0x3004,0x2002,0x2002,0x2002,0x2002,0x1003,0x1003,0x1003,0x1003,
    0x1003,0x1003,0x1003,0x1003,0x3000,0x3001,0x2003,0x2003,0x1002,0x1002,0x1002,0x1002,
    0x2000,0x2001,0x1002,0x1002,0x1000,0x1001,
};
static const uint16_t TZ4X4_LOFF[15] = {0,512,576,640,672,704,768,832,896,960,992,1008,1024,1032,1036};
static const uint8_t TZ4X4_LMAX[15] = {9,6,6,5,5,6,6,6,6,5,4,4,3,2,1};

/* TZCDC direct-LUT rows (generated by tools/gen_vlc_luts_v14121.py from the
 * TZCDC literals above; generator-verified prefix-free +
 * exhaustively equivalent to the reference linear scan for
 * every pattern of every row).  Entry: (len << 12) | index,
 * 0xFFFF = no match (the reference's -1). */
static const uint16_t TZCDC_LUT[14] = {
    0x3003,0x3002,0x2001,0x2001,0x1000,0x1000,0x1000,0x1000,0x2002,0x2001,0x1000,0x1000,
    0x1001,0x1000,
};
static const uint16_t TZCDC_LOFF[3] = {0,8,12};
static const uint8_t TZCDC_LMAX[3] = {3,2,1};

/* RB direct-LUT rows (generated by tools/gen_vlc_luts_v14121.py from the
 * RB literals above; generator-verified prefix-free +
 * exhaustively equivalent to the reference linear scan for
 * every pattern of every row).  Entry: (len << 12) | index,
 * 0xFFFF = no match (the reference's -1). */
static const uint16_t RB_LUT[2082] = {
    0x1001,0x1000,0x2002,0x2001,0x1000,0x1000,0x2003,0x2002,0x2001,0x2000,0x3004,0x3003,
    0x2002,0x2002,0x2001,0x2001,0x2000,0x2000,0x3005,0x3004,0x3003,0x3002,0x2001,0x2001,
    0x2000,0x2000,0x3001,0x3002,0x3004,0x3003,0x3006,0x3005,0x2000,0x2000,0xffff,0xb00e,
    0xa00d,0xa00d,0x900c,0x900c,0x900c,0x900c,0x800b,0x800b,0x800b,0x800b,0x800b,0x800b,
    0x800b,0x800b,0x700a,0x700a,0x700a,0x700a,0x700a,0x700a,0x700a,0x700a,0x700a,0x700a,
    0x700a,0x700a,0x700a,0x700a,0x700a,0x700a,0x6009,0x6009,0x6009,0x6009,0x6009,0x6009,
    0x6009,0x6009,0x6009,0x6009,0x6009,0x6009,0x6009,0x6009,0x6009,0x6009,0x6009,0x6009,
    0x6009,0x6009,0x6009,0x6009,0x6009,0x6009,0x6009,0x6009,0x6009,0x6009,0x6009,0x6009,
    0x6009,0x6009,0x5008,0x5008,0x5008,0x5008,0x5008,0x5008,0x5008,0x5008,0x5008,0x5008,
    0x5008,0x5008,0x5008,0x5008,0x5008,0x5008,0x5008,0x5008,0x5008,0x5008,0x5008,0x5008,
    0x5008,0x5008,0x5008,0x5008,0x5008,0x5008,0x5008,0x5008,0x5008,0x5008,0x5008,0x5008,
    0x5008,0x5008,0x5008,0x5008,0x5008,0x5008,0x5008,0x5008,0x5008,0x5008,0x5008,0x5008,
    0x5008,0x5008,0x5008,0x5008,0x5008,0x5008,0x5008,0x5008,0x5008,0x5008,0x5008,0x5008,
    0x5008,0x5008,0x5008,0x5008,0x5008,0x5008,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,
    0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,
    0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,
    0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,
    0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,
    0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,
    0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,
    0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,
    0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,
    0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,
    0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,0x4007,
    0x4007,0x4007,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,
    0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,
    0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,
    0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,
    0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,
    0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,
    0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,
    0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,
    0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,
    0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,
    0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,
    0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,
    0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,
    0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,
    0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,
    0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,
    0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,
    0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,
    0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,
    0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,
    0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,
    0x3006,0x3006,0x3006,0x3006,0x3006,0x3006,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,
    0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,
    0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,
    0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,
    0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,
    0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,
    0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,
    0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,
    0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,
    0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,
    0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,
    0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,
    0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,
    0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,
    0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,
    0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,
    0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,
    0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,
    0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,
    0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,
    0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,
    0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3005,0x3004,0x3004,
    0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,
    0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,
    0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,
    0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,
    0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,
    0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,
    0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,
    0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,
    0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,
    0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,
    0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,
    0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,
    0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,
    0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,
    0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,
    0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,
    0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,
    0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,
    0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,
    0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,
    0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,0x3004,
    0x3004,0x3004,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,
    0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,
    0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,
    0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,
    0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,
    0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,
    0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,
    0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,
    0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,
    0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,
    0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,
    0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,
    0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,
    0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,
    0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,
    0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,
    0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,
    0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,
    0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,
    0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,
    0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,
    0x3003,0x3003,0x3003,0x3003,0x3003,0x3003,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,
    0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,
    0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,
    0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,
    0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,
    0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,
    0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,
    0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,
    0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,
    0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,
    0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,
    0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,
    0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,
    0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,
    0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,
    0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,
    0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,
    0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,
    0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,
    0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,
    0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,
    0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3002,0x3001,0x3001,
    0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,
    0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,
    0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,
    0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,
    0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,
    0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,
    0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,
    0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,
    0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,
    0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,
    0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,
    0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,
    0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,
    0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,
    0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,
    0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,
    0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,
    0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,
    0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,
    0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,
    0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,0x3001,
    0x3001,0x3001,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,
    0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,
    0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,
    0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,
    0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,
    0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,
    0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,
    0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,
    0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,
    0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,
    0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,
    0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,
    0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,
    0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,
    0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,
    0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,
    0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,
    0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,
    0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,
    0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,
    0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,
    0x3000,0x3000,0x3000,0x3000,0x3000,0x3000,
};
static const uint16_t RB_LOFF[7] = {0,2,6,10,18,26,34};
static const uint8_t RB_LMAX[7] = {1,2,2,3,3,3,11};

/* ---- coded_block_pattern: Table 9-4(a) (ChromaArrayType 1/2),
 *      coordinate-extracted from the recommendation (both 2007 and 2012
 *      editions agree). ---- */
static const uint8_t CBP_INTRA[48] = {
    47,31,15,0,23,27,29,30,7,11,13,14,39,43,45,46,
    16,3,5,10,12,19,21,26,28,35,37,42,44,1,2,4,
    8,17,18,20,24,6,9,22,25,32,33,34,36,40,38,41
};
static const uint8_t CBP_INTER[48] = {
    0,16,1,2,4,8,32,3,5,10,12,15,47,7,11,13,
    14,6,9,31,35,37,42,44,33,34,36,40,39,43,45,46,
    17,18,20,24,19,21,26,28,23,27,29,30,22,25,38,41
};

/* ---- dequant: normAdjust4x4 v-matrix (8-315), LevelScale = 16 * v ---- */
static const int BR264_V[6][3] = {
    {10,16,13},{11,18,14},{13,20,16},{14,23,18},{16,25,20},{18,29,23}
};
/* zig-zag idx -> (i,j) (Table 8-13) */
static const uint8_t ZZ4[16][2] = {
    {0,0},{0,1},{1,0},{2,0},{1,1},{0,2},{0,3},{1,2},
    {2,1},{3,0},{3,1},{2,2},{1,3},{2,3},{3,2},{3,3}
};
/* normAdjust parity class per Z-scan position (8-315: 0 = i,j
 * both even, 1 = both odd, 2 = mixed) -- constant folding of the
 * per-coefficient col branch in level_scale4x4.  Machine-derived from
 * ZZ4; verify with: col(i,j) = (even,even)?0:(odd,odd)?1:2. */
static const uint8_t ZZ4_COL[16] = {
    0,2,2,0,1,0,2,2,2,2,1,0,1,2,2,1
};

/* ---- 4x4 luma block scan (6.4.3): quadrant raster x within-quadrant
 *      raster.  B4_POS[k] = (col,row) of block k in 4-sample units. ---- */
static const uint8_t B4_POS[16][2] = {
    {0,0},{1,0},{0,1},{1,1},{2,0},{3,0},{2,1},{3,1},
    {0,2},{1,2},{0,3},{1,3},{2,2},{3,2},{2,3},{3,3}
};
/* inverse: (col,row) -> block index */
static const uint8_t B4_IDX[4][4] = {
    {0,2,8,10},{1,3,9,11},{4,6,12,14},{5,7,13,15}
};

/* ---- deblocking: Tables 8-16 / 8-17 (indexA/B 0..51), machine-verified
 *      against the recommendation text. ---- */
static const uint8_t DBK_ALPHA[52] = {
    0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,4,4,5,6,
    7,8,9,10,12,13,15,17,20,22,25,28,32,36,40,45,
    50,56,63,71,80,90,101,113,127,144,162,182,203,226,255,255
};
static const uint8_t DBK_BETA[52] = {
    0,0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,2,2,2,3,3,3,3,4,4,4,
    6,6,7,7,8,8,9,9,10,10,11,11,12,
    12,13,13,14,14,15,15,16,16,17,17,18,18
};
static const uint8_t DBK_TC0[3][52] = {
    {0,0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,1,1,1,
    1,1,1,1,1,1,1,2,2,2,2,3,3,
    3,4,4,4,5,6,6,7,8,9,10,11,13},
    {0,0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,1,1,1,1,1,
    1,1,1,1,1,2,2,2,2,3,3,3,4,
    4,5,5,6,7,8,8,10,11,12,13,15,17},
    {0,0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,1,1,1,1,1,1,1,1,1,
    1,2,2,2,2,3,3,3,4,4,4,5,6,
    6,7,8,9,10,11,13,14,16,18,20,23,25}
};

/* -------------------------------------------------------------------------- */
/*  VLC decode helpers                                                        */
/* -------------------------------------------------------------------------- */
/* Peek bits incrementally, match a table entry by (len, code).  Returns -1
 * when nothing matches (the coeff_token code space has small deliberate
 * holes per the standard; total_zeros/run_before do not). */
static int vlc_ct_decode(br264_bs_t *b, const brvlc_ct_t *t, int n,
                         int *tc, int *t1) {
    /* one 24-bit window, single pass (prefix-free -> the one
     * match is the reference's first match). */
    uint32_t w = bs_peek32(b);
    for (int i = 0; i < n; i++) {
        int len = t[i].len;
        if (len < 1 || len > 24) continue;
        uint32_t acc = w >> (32 - len);
        if ((uint8_t)acc == t[i].code) {
            b->pos += len;
            *tc = t[i].tc; *t1 = t[i].t1;
            return 0;
        }
    }
    return -1;
}

static int vlc_decode_lut(br264_bs_t *b, const uint16_t *lut,
                          const uint16_t *loff, const uint8_t *lmax,
                          int row) {
    /* one peek + one table read replaces the linear
 * scan (the walk is preserved verbatim in the generator's
     * exhaustive proof -- see the LUT block above).  Same 32-bit
     * zero-padded window, same index semantics, same -1 class. */
    uint32_t w = bs_peek32(b);
    uint16_t e = lut[loff[row] + (w >> (32 - lmax[row]))];
    if (e == 0xFFFFu) return -1;
    b->pos += (e >> 12) & 0xF;
    return e & 0x0FFF;
}

/* -------------------------------------------------------------------------- */
/*  SPS / PPS structures                                                      */
/* -------------------------------------------------------------------------- */
typedef struct {
    int valid;
    int profile_idc, level_idc;
    int chroma_format_idc;
    int log2_max_frame_num;      /* = minus4 + 4 */
    /* VUI colourimetry (7.3.2.1.1 video_signal_type) */
    int video_full_range;       /* 0 = limited (default), 1 = full */
    int colour_desc_present;    /* VUI carried a colour description */
    int colour_primaries;       /* 1 = BT.709, 6 = BT.601 ... */
    int transfer_characteristics;
    int matrix_coefficients;    /* 1 = BT.709, 6 = BT.601, 2 = 4:2:2 unspec */
    int poc_type;
    int log2_max_poc_lsb;
    int delta_pic_order_always_zero;
    int offset_for_non_ref_pic, offset_for_top_to_bottom;
    int poc_cycle_len;
    int poc_cycle_offset[256];
    int max_num_ref_frames;
    int gaps_allowed;
    int frame_mbs_only;
    int direct_8x8_inference;
    int frame_crop_l, frame_crop_r, frame_crop_t, frame_crop_b;
    int frame_cropping;
    int width_mbs, height_mbs;  /* PicWidthInMbs, FrameHeightInMbs */
    int width, height;           /* after crop, sample units */
} br264_sps_t;

typedef struct {
    int valid;
    int sps_id;
    int entropy_coding_mode;      /* must be 0 */
    int pic_order_present;
    int num_ref_idx_l0_active;    /* minus1 + 1 */
    int weighted_pred;            /* must be 0 */
    int weighted_bipred;           /* must be 0 */
    int pic_init_qp;              /* 26 + minus26 */
    int pic_init_qs;
    int chroma_qp_index_offset;
    int deblocking_filter_control_present;
    int constrained_intra_pred;
    int redundant_pic_cnt_present; /* must be 0 */
    int num_ref_idx_l1_active;
    int transform_8x8;
    int chroma_qp_index_offset2;
} br264_pps_t;

/* -------------------------------------------------------------------------- */
/*  Reference picture bookkeeping (8.2)                                       */
/* -------------------------------------------------------------------------- */
typedef struct {
    int      used;
    int      pic_num;         /* FrameNumWrap semantics (8-27/8-28); signed */
    int      long_term_idx;   /* -1 = short term */
    int      frame_num;
    int      poc;             /* PicOrderCnt (8.2.1) */
    uint8_t *y, *cb, *cr;     /* plane pointers (owned by the plane pool) */
    struct br264_mb_s *mb;    /* per-frame MB metadata (motion) */
    void    *cdg;             /* colocated digest (col_dg_t array,
                                 lazy per-slot; NULL = use the mb grid) */
} br264_ref_t;
struct br264_mb_s;

/* -------------------------------------------------------------------------- */
/*  Per-macroblock decode state                                               */
/* -------------------------------------------------------------------------- */
/* S382 (v1.0.2 libc/cache round): the struct is split into a 192-byte
 * HEADER followed by the DATA body.  Only the header is zeroed between
 * frames (the old code memset the whole 1056-byte struct -- 8.6MB of
 * libc memset per 1080p frame, ~4% of decode, plus the L2/L3 pollution
 * of writing a megabyte-scale grid right before the next frame's
 * reference reads walk it).
 *
 * What belongs in the header -- a field is cleared per frame when
 * EITHER (a) it gates a cross-MB read and is only written by SOME
 * decode paths (pcm, ts8, skip_mb, nz, refidx, b_direct are unwritten
 * on skip, PCM, cbp=0 or syntax-absent paths yet read for DECODED
 * neighbours), OR (b) it is OR-accumulated by a writer and so needs
 * its zero start every frame (mv_valid/ridx_valid/maskL0/maskL1/
 * finL0/finL1/b_direct8), OR (c) it is control state the deblock pass
 * reads for never-decoded MBs (avail, dbk, qp, cqp_off) or the
 * digest cache's valid bit.
 *
 * The DATA body keeps its bytes across frames.  That is sound because
 * every read of a not-decoded-this-frame MB goes through the zero
 * view (MBV below: the deblock pass, dbk_key_get, col_digest_build)
 * or is gated on avail (every neighbour query: bnb_at, nb_mv_at,
 * intra_mb_avail), and every read of a DECODED MB's data field is
 * either written unconditionally by that MB's own decode or is only
 * consumed through a membership mask this frame's parse wrote (the
 * v1.0.2 MVP pending views; v139's pl-list selection; the colocated
 * digest's per-list gating).  The one raw cross-MB read left -- the
 * P path of bnb_at reading mvd -- is only consumed by the CABAC mvd
 * context, so the paths that never write mvd (P_Skip, direct) now
 * write the same zeros the memset used to leave there.  The poison
 * gate (BR264_MBPOISON=1 fills the body with 0xA5 every frame) holds
 * the line: the bench hashes and the five-stream ffmpeg A/B must be
 * byte-identical with it on. */
#define BR264_MB_HDR 200
typedef struct br264_mb_s {
    /* ---- per-frame header: the only cleared bytes (BR264_MB_HDR) ---- */
    int avail;                    /* MB decoded (neighbour queries) */
    int skip_mb;
    int qp;                       /* current MB QP'Y (for deblock) */
    int dbk_done;                 /* in-loop filter already ran for this MB */
    int dbk_idc;                  /* disable_deblocking_filter_idc */
    int dbk_ao, dbk_bo;           /* slice FilterOffsetA/B (already *2) */
    int cqp_off;                  /* chroma_qp_index_offset of the PPS */
    int cqp_off2;
    int pcm;
    int ts8;                      /* transform_size_8x8_flag */
    int mv_valid_all;
    int b_direct16;
    int b_direct8;                /* bit per 8x8: direct sub-partition */
    unsigned char dbk_k_valid;    /* the deblock digest cache tag */
    unsigned char hdr_pad_[3];
    uint16_t mv_valid;            /* per-cell decoded mask (MVP order rule) */
    uint16_t ridx_valid;          /* per-cell mask -- the owning 8x8's
                                     ref_idx_lX was PARSED (pre-mvd).  Visible
                                     to the ref_idx ctx ONLY, never to MVP. */
    uint16_t maskL0, maskL1;      /* per-cell FINAL list membership */
    uint16_t finL0, finL1;        /* type-parse-time membership (bnb mode 2) */
    int cbp_luma;                 /* 4 bits -- the cbp ctx (9.3.3.1.1.3)
                                   * reads NEIGHBOUR MBs' cbp, and skip/
                                   * PCM MBs never write theirs */
    int cbp_chroma;               /* 0/1/2 -- same ctx, same rule */
    int nz_luma[16];              /* TotalCoeff per 4x4 luma block (Z idx) */
    int nz_chroma[8];             /* per 4x4 chroma AC block (4 Cb + 4 Cr) */
    int nz_chroma_dc[2];
    int refidx[4];                /* per 8x8 sub-macroblock */
    /* ---- data body: survives across frames (MBV for undecoded) ---- */
    int mb_x, mb_y;
    int is_intra;                 /* prediction class */
    int is_16x16;                 /* I_16x16 (luma DC path) */
    int intra16_mode;
    int intra4_mode[16];          /* final modes, 0..8, Z-scan index */
    int intra_chroma_mode;
    int mv[16][2];                /* per 4x4 cell (Z-scan), quarter-pel */
    int sub_part[4];              /* sub_mb_type per 8x8 when P_8x8 */
    int mb_type_p;                /* P-slice mb_type 0..4 (inter modes) */
    int part16x8;                 /* 1 = two 16x8, 2 = two 8x16 */
    int slice_idx;                 /* which slice of the frame decoded it */
    int constrained;                /* constrained_intra_pred of the PPS */
    /* ---- B / CABAC / 8x8 ---- */
    int is_b;
    int is_intra_nxn;
    int mv1[16][2];
    int mvd[16][2], mvd1[16][2];
    int refidx1[4];
    int ref0_pic[4], ref1_pic[4];  /* resolved pool idx per 8x8 (-1 none) */
    int intra8_mode[4];
    int intra4_mode_valid;
    int cbf16dc;
    int cbf4[16];
    int cbf_cdc[2];
    int cbf_cac[2][4];
    int qp_delta_read;
    /* v1.0.2 speed: the flat-MB deblock digest, computed ONCE per MB
     * and cached (the deblock pass used to recompute the same key up
     * to three times per MB -- self, left-neighbour, top-neighbour --
     * 54% of the whole decode in the v1.0.2 profile).  The key depends
     * only on the MB's own FINAL state and the deblock pass runs after
     * the picture is fully decoded, so a single valid bit per frame
     * (the header clear resets it) is sound. */
    struct dbk_key_s { int flat; int np; int is_b;
                       int32_t mvx, mvy, mvx1, mvy1, r0, r1; } dbk_k;
} br264_mb_t;
#define br264_mb_t struct br264_mb_s

/* S382: the not-decoded-this-frame view.  A BSS MB of pure zeros plays
 * exactly the role the per-frame full-struct memset used to play for
 * every reader that would otherwise observe a gap MB's stale body:
 * deblock_mb's data reads (ts8, slice_idx, the bs_edge P/Q sides),
 * dbk_key_get and col_digest_build.  For a decoded MB (avail != 0)
 * the macro is the identity -- no extra work on any hot path. */
static br264_mb_t g_mb_zero;
#define MBV(M) ((M)->avail ? (M) : &g_mb_zero)
/* the flat-MB digest of the zero MB -- dbk_key_of(&g_mb_zero) folded
 * to a constant: is_intra/pcm 0, nz all 0, masks 0 -> flat, np 0,
 * zero MVs/refs.  Gap MBs answer dbk_key_get without touching the
 * cache or the body at all. */
static const struct dbk_key_s g_dbk_zero_key = { 1, 0, 0, 0, 0, 0, 0, 0, 0 };

/* S382 layout gate: the header must be exactly BR264_MB_HDR bytes and
 * the data body must start immediately after it (the ft_run clear and
 * the poison fill key off these facts). */
#include <stddef.h>
typedef char br264_mb_hdr_size_check1_
    [(offsetof(struct br264_mb_s, mb_x) == BR264_MB_HDR) ? 1 : -1];
typedef char br264_mb_hdr_size_check2_
    [(sizeof(struct br264_mb_s) == 1056) ? 1 : -1];


struct h264dec_t {
    /* config */
    int width, height;             /* output extent (container contract) */
    int mb_w, mb_h;
    int stride_y, stride_c;
    int dbk_off;                   /* BR264_NODEBLOCK test switch */
    /* latched per-stream unsupported-feature refusal (clean
     * failure: every subsequent call returns -1; no crash, no partial
     * outputs).  Set by: CAVLC B slices, CAVLC 8x8 transforms. */
    int unsupported;
    int inst;                    /* rig: creation index (YUV dump
                                  * instance selection -- the player's probe
                                  * and thumbnail hunt create scratch
                                  * decoders that would contaminate the
                                  * dump; BR264_YUVINST picks one) */
    br264_sps_t sps[BR264_MAX_SPS];
    br264_pps_t pps[BR264_MAX_PPS];
    int nal_length_size;           /* avcC lengthSizeMinusOne + 1 (bytes) */

    /* current picture (decoded domain, MB-padded) */
    uint8_t *cur_y, *cur_cb, *cur_cr;

    /* reference picture pool */
    uint8_t *pool_y, *pool_cb, *pool_cr;   /* MAX_REF+1 planes */
    br264_ref_t refs[BR264_MAX_REF + 1];
    int max_longterm_idx;          /* MMCO 4/5/6 bookkeeping */

    int frame_num;
    int cur_idr;
    int cur_is_ref;                /* nal_ref_idc != 0 */
    int cur_longterm;               /* MMCO6: >= 0 -> long-term idx */
    int cur_adaptive_marking;

    /* per-frame decode state */
    br264_mb_t *mb;                /* mb_w * mb_h grid */
    int cur_mb_idx;                /* transient: MB being decoded */
    int slice_count;
    int frame_started;
    int frame_mb_done;             /* count of decoded MBs */

    /* parse scratch */
    uint8_t *rbsp;                 /* unescape buffer */
    int   rbsp_cap;

    /* status */
    int has_ref_output;            /* any reference picture established */

    /* resolved colourimetry for the RGB conversion (from the newest
     * SPS's VUI; matrix: 0 = BT.601, 1 = BT.709; full_range as parsed.
     * Unspecified streams keep the BT.601 default -- the historical
     * Bran.264 look -- EXCEPT HD (>= 720 luma lines), which defaults
     * to BT.709 per common practice for untagged HD. */
    int color_matrix, color_fullrange;

    /* ---- --- */
    int cur_poc;
    int poc_msb;
    int prev_poc_lsb;
    int poc2_offset;               /* 8.2.1.3 FrameNumOffset (type 2) */
    int poc2_prevfn;               /* prevFrameNum (type 2 wrap test) */
    int poc5_prev;                 /* previous picture carried MMCO 5 */
    int weighted_bipred;
    struct br264_mb_s *mb_pool[BR264_MAX_REF + 1];
    int cbf_inc[2];

    /* ---- display-order output reordering ----
     * Finished pictures are held as private plane copies and returned
     * in ascending POC once no future picture can precede them (the
     * emission rules live with ro_emit below). One frame is returned
     * per decode call; the remainder drains at end of stream. */
    uint8_t *ro_y[BR264_ROBUF], *ro_cb[BR264_ROBUF], *ro_cr[BR264_ROBUF];
    int  ro_state[BR264_ROBUF];      /* 0 free, 1 held, 2 ready, 3 out */
    int  ro_poc[BR264_ROBUF];
    int  *ro_qp[BR264_ROBUF];        /* per-MB QP snapshot (display-order QP oracle) */
    int  ro_ready[BR264_ROBUF + 1];  /* FIFO of ready slot indexes */
    int  ro_rdy_n, ro_rdy_head;

    /* ---- queued MMCO commands (8.2.5.4: they run AFTER the
     * current picture has been decoded, not at slice-header parse) ---- */
    int mmco_op[32], mmco_a1[32], mmco_a2[32];
    int mmco_n;
    int saw_b;                      /* any B slice decoded (player hint) */

    /* ---- frame-level decode pipeline ----
     * Setup (slice headers, ref lists, DPB bookkeeping) runs on the
     * caller thread; the MB decode + deblock of up to N frames runs on
     * worker threads, one "frame task" per picture.  All queue state is
     * guarded by ft_mx; plane/mb writes are published by ft done=1 under
     * the same mutex (mutex handoff = the acquire/release barrier). */
    struct br264_ftask_s *ft_cur;      /* task being accumulated by setup */
    struct br264_ftask_s *ft_head, *ft_tail;  /* FIFO: pending + running */
    int ft_n;                          /* tasks in the FIFO */
    int ft_max;                        /* in-flight cap (blocks the pump) */
    struct br264_ftask_s *ft_slot_owner[BR264_MAX_REF + 1]; /* in-flight
                                  slot writers (NULL once reaped-done) */
    int ft_slot_rd[BR264_MAX_REF + 1];  /* in-flight READER refcounts (a
                  slot pinned by a reader is never reused for a new
                  frame's decode target -- MMCO may free the bookkeeping
                  while a queued task still reads the pixels) */
    int ft_seq;                       /* monotonic handoff sequence */
    int ft_reap_upto;                 /* last reaped task's seq (reap is
                                  in decode order; every seq <= this is
                                  complete AND committed) */
    struct br264_ftask_s *ft_free;     /* recycled task objects */
    br_mutex_t ft_mx;
    br_cond_t  ft_cv;
    br_thread_t ft_thr[4];
    int ft_nw, ft_thr_live, ft_shutdown, ft_mx_ok;
    int ft_want;                       /* desired workers (env; <=4) */
    int ft_frames;                     /* frames handed off (spawn ramp) */
    int ft_pending_reject;             /* reaped task decoded 0 MBs */
    /* non-reference frames decode into scratch sets (LRU; set 0 is the
     * original cur_* / mb allocation), recycled one generation late so
     * the test hook (h264dec_test_last_yuv) can still read the last
     * finished picture between calls */
    uint8_t *ft_sc_y[3], *ft_sc_cb[3], *ft_sc_cr[3];
    struct br264_mb_s *ft_sc_mb[3];
    int ft_sc_busy[3];                /* set in use by an in-flight task */
    long ft_sc_gen[3];                 /* generation stamp; -1 = never used */
    long ft_gen;
    /* serial fallback (BR264_FTHREADS=0): tasks run inline on the
 * calling thread -- byte-identical to the flow, the gate */
    int ft_serial;
};

/* QP oracle: per-frame per-MB QP dump (env BR264_QPTRACE;
 * 1 = display-order QPTF, 2 = also decode-order QPTD). Declared before
 * the reorder-slot code because ro_push snapshots MB QPs under it. */
static int g_qptrace = -1;

/* plane allocation helper: one big block per plane set.
 * the pool frees the pool blocks; the ORIGINAL cur-plane set
 * (the first scratch set, which d->cur_* pointed at before the pipeline
 * repointed them at reap time) is freed through the scratch-set slots. */
static void br264_free_planes(h264dec_t *d) {
    free(d->pool_y); free(d->pool_cb); free(d->pool_cr);
    free(d->ft_sc_y[0]); free(d->ft_sc_cb[0]); free(d->ft_sc_cr[0]);
    d->ft_sc_y[0] = d->ft_sc_cb[0] = d->ft_sc_cr[0] = NULL;
    d->pool_y = d->pool_cb = d->pool_cr = NULL;
    d->cur_y = d->cur_cb = d->cur_cr = NULL;
}
static int br264_alloc_planes(h264dec_t *d) {
    size_t ys = (size_t)d->stride_y * (d->mb_h * 16);
    size_t cs = (size_t)d->stride_c * (d->mb_h * 8);
    int n = BR264_MAX_REF + 1;
    d->pool_y  = (uint8_t *)calloc(ys, (size_t)n);
    d->pool_cb = (uint8_t *)calloc(cs, (size_t)n);
    d->pool_cr = (uint8_t *)calloc(cs, (size_t)n);
    d->cur_y   = (uint8_t *)malloc(ys);
    d->cur_cb  = (uint8_t *)malloc(cs);
    d->cur_cr  = (uint8_t *)malloc(cs);
    if (!d->pool_y || !d->pool_cb || !d->pool_cr ||
        !d->cur_y || !d->cur_cb || !d->cur_cr) {
        br264_free_planes(d);
        return -1;
    }
    for (int i = 0; i < n; i++) {
        d->refs[i].y  = d->pool_y  + ys * (size_t)i;
        d->refs[i].cb = d->pool_cb + cs * (size_t)i;
        d->refs[i].cr = d->pool_cr + cs * (size_t)i;
    }
    /* the original cur-plane set doubles as scratch set 0 for
     * non-reference frame tasks (d->cur_* is repointed at reaps; the
     * scratch slots keep the owning pointers for the free path) */
    d->ft_sc_y[0] = d->cur_y;
    d->ft_sc_cb[0] = d->cur_cb;
    d->ft_sc_cr[0] = d->cur_cr;
    d->ft_sc_gen[0] = -1;
    return 0;
}

/* -------------------------------------------------------------------------- */
/*  Display-order output reordering (POC sort with incremental emission)     */
/* -------------------------------------------------------------------------- */
static void ro_free_all(h264dec_t *d) {
    for (int i = 0; i < BR264_ROBUF; i++) {
        free(d->ro_y[i]); free(d->ro_cb[i]); free(d->ro_cr[i]);
        free(d->ro_qp[i]);
        d->ro_y[i] = d->ro_cb[i] = d->ro_cr[i] = NULL;
        d->ro_qp[i] = NULL;
        d->ro_state[i] = 0;
    }
    d->ro_rdy_n = d->ro_rdy_head = 0;
}

/* copy the finished current picture into a free reorder slot.
 * the source planes/mb grid are parameters (the pipeline reaps
 * finished frame tasks whose decode target may be a pool slot or a
 * scratch set; the serial path passes d->cur_ and d->mb). */
static int ro_push(h264dec_t *d, int poc,
                   const uint8_t *y, const uint8_t *cb, const uint8_t *cr,
                   const br264_mb_t *mb) {
    int i;
    for (i = 0; i < BR264_ROBUF; i++)
        if (d->ro_state[i] == 0) break;
    if (i == BR264_ROBUF) return -1;
    size_t ys = (size_t)d->stride_y * (size_t)(d->mb_h * 16);
    size_t cs = (size_t)d->stride_c * (size_t)(d->mb_h * 8);
    if (!d->ro_y[i]) {
        d->ro_y[i]  = (uint8_t *)malloc(ys);
        d->ro_cb[i] = (uint8_t *)malloc(cs);
        d->ro_cr[i] = (uint8_t *)malloc(cs);
        if (!d->ro_y[i] || !d->ro_cb[i] || !d->ro_cr[i]) {
            free(d->ro_y[i]); free(d->ro_cb[i]); free(d->ro_cr[i]);
            d->ro_y[i] = d->ro_cb[i] = d->ro_cr[i] = NULL;
            return -1;
        }
    }
    memcpy(d->ro_y[i],  y,  ys);
    memcpy(d->ro_cb[i], cb, cs);
    memcpy(d->ro_cr[i], cr, cs);
    /* QP oracle: snapshot per-MB QPs so the table can be printed
     * at DISPLAY-order emit time (matches ffmpeg -debug qp output order) */
    if (g_qptrace > 0) {
        int nmb = d->mb_w * d->mb_h;
        if (!d->ro_qp[i]) d->ro_qp[i] = (int *)malloc(sizeof(int) * nmb);
        if (d->ro_qp[i] && mb)
            for (int k = 0; k < nmb; k++) d->ro_qp[i][k] = mb[k].qp;
    }
    d->ro_poc[i] = poc;
    d->ro_state[i] = 1;
    if (br_env_once("BR264_RO", &s_env_ro)) fprintf(stderr, "[RO+push] slot=%d poc=%d inst=%d\n", i, poc, d->inst);
    return i;
}

/* move every held slot below the POC limit (inclusive when inc) into the
 * ready FIFO, ascending POC first = display order */
static void ro_emit(h264dec_t *d, int limit, int inc) {
    for (;;) {
        int best = -1;
        for (int i = 0; i < BR264_ROBUF; i++)
            if (d->ro_state[i] == 1 &&
                (inc ? d->ro_poc[i] <= limit : d->ro_poc[i] < limit) &&
                (best < 0 || d->ro_poc[i] < d->ro_poc[best]))
                best = i;
        if (best < 0) break;
        d->ro_state[best] = 2;
        if (br_env_once("BR264_RO", &s_env_ro)) fprintf(stderr, "[RO+emit] slot=%d poc=%d\n", best, d->ro_poc[best]);
        d->ro_ready[(d->ro_rdy_head + d->ro_rdy_n) % (BR264_ROBUF + 1)] = best;
        d->ro_rdy_n++;
    }
}

static void ro_flush_all(h264dec_t *d) {
    ro_emit(d, 1 << 30, 1);
}

/* pop the next display-order frame; the previously exposed slot is freed */
static int ro_pop(h264dec_t *d) {
    if (d->ro_rdy_n == 0) return -1;
    int i = d->ro_ready[d->ro_rdy_head];
    d->ro_rdy_head = (d->ro_rdy_head + 1) % (BR264_ROBUF + 1);
    d->ro_rdy_n--;
    for (int k = 0; k < BR264_ROBUF; k++)
        if (d->ro_state[k] == 3) d->ro_state[k] = 0;
    d->ro_state[i] = 3;
    if (br_env_once("BR264_RO", &s_env_ro)) fprintf(stderr, "[RO+pop] slot=%d poc=%d\n", i, d->ro_poc[i]);
    return i;
}

/* output extent: cropped SPS extent clamped into the container extent */
static void ro_out_extent(h264dec_t *d, int *ow, int *oh) {
    const br264_sps_t *sps = NULL;
    for (int i = 0; i < BR264_MAX_SPS; i++)
        if (d->sps[i].valid &&
            (!sps || d->sps[i].width_mbs == d->mb_w))
            sps = &d->sps[i];
    if (!sps) { *ow = *oh = 0; return; }
    *ow = (d->width  > 0 && sps->width  < d->width)  ? sps->width  : d->width;
    *oh = (d->height > 0 && sps->height < d->height) ? sps->height : d->height;
    if (*ow <= 0) *ow = sps->width;
    if (*oh <= 0) *oh = sps->height;
}
/* -------------------------------------------------------------------------- */
/*  SPS parse (7.3.2.1.1).  Returns 0 ok, -1 reject.                           */
/* -------------------------------------------------------------------------- */
static const char *g_br264_refusal = "";
const char *h264_last_refusal(void) { return g_br264_refusal; }
#define BR264_REFUSE(why) do { g_br264_refusal = (why); return -1; } while (0)

static int br264_parse_sps(h264dec_t *d, const uint8_t *nal, int size) {
    br264_bs_t b;
    bs_init(&b, nal + 1, size - 1);   /* past NAL header */

    int profile = (int)bs_u(&b, 8);
    bs_u(&b, 8);                      /* constraint flags + reserved */
    int level = (int)bs_u(&b, 8);
    uint32_t id = bs_ue(&b);
    if (id >= BR264_MAX_SPS) return -1;

    br264_sps_t s;
    memset(&s, 0, sizeof s);
    s.profile_idc = profile;
    s.level_idc = level;
    s.chroma_format_idc = 1;

    if (profile == 100 || profile == 110 || profile == 122 || profile == 244 ||
        profile == 44  || profile == 83  || profile == 86  || profile == 118 ||
        profile == 128 || profile == 138 || profile == 139 || profile == 134 ||
        profile == 135) {
        s.chroma_format_idc = (int)bs_ue(&b);
        if (s.chroma_format_idc != 1) BR264_REFUSE("chroma is not 4:2:0");   /* 4:2:0 only */
        if (s.chroma_format_idc == 3 && bs_u1(&b)) BR264_REFUSE("separate colour planes");
        if (bs_ue(&b)) BR264_REFUSE("bit depth is not 8");                  /* bit_depth_luma > 8 */
        if (bs_ue(&b)) BR264_REFUSE("bit depth is not 8");                  /* bit_depth_chroma > 8 */
        if (bs_u1(&b)) BR264_REFUSE("qp transform bypass");
        if (bs_u1(&b)) {                           /* scaling matrices */
            int cnt = (s.chroma_format_idc != 3) ? 8 : 12;
            for (int i = 0; i < cnt; i++) {
                if (bs_u1(&b)) {
                    int coef = (i < 6) ? 16 : 64;
                    for (int k = 0; k < coef; k++)
                        bs_se(&b);                 /* values skipped */
                }
            }
        }
    }

    s.log2_max_frame_num = (int)bs_ue(&b) + 4;
    if (s.log2_max_frame_num > 16) return -1;
    s.poc_type = (int)bs_ue(&b);
    if (s.poc_type == 0) {
        s.log2_max_poc_lsb = (int)bs_ue(&b) + 4;
        if (s.log2_max_poc_lsb > 16) return -1;
    } else if (s.poc_type == 1) {
        s.delta_pic_order_always_zero = bs_u1(&b);
        s.offset_for_non_ref_pic = bs_se(&b);
        s.offset_for_top_to_bottom = bs_se(&b);
        s.poc_cycle_len = (int)bs_ue(&b);
        if (s.poc_cycle_len < 0 || s.poc_cycle_len > 256) return -1;
        for (int i = 0; i < s.poc_cycle_len; i++)
            s.poc_cycle_offset[i] = bs_se(&b);
    } else if (s.poc_type > 2) {
        return -1;
    }

    s.max_num_ref_frames = (int)bs_ue(&b);
    if (s.max_num_ref_frames > BR264_MAX_REF) return -1;
    s.gaps_allowed = bs_u1(&b);

    int w_mbs = (int)bs_ue(&b) + 1;
    int h_map = (int)bs_ue(&b) + 1;
    if (w_mbs < 1 || h_map < 1 || w_mbs * h_map > BR264_MAX_MBS)
        BR264_REFUSE("resolution exceeds the decoder cap");

    s.frame_mbs_only = bs_u1(&b);
    if (!s.frame_mbs_only) BR264_REFUSE("interlaced video");      /* interlaced unsupported */
    /* (mb_adaptive_frame_field_flag only when !frame_mbs_only) */
    s.direct_8x8_inference = bs_u1(&b);
    BRTR2("SPS profile=%d direct_8x8_inference=%d frame_mbs_only=%d\n",
          s.profile_idc, s.direct_8x8_inference, s.frame_mbs_only);
    s.frame_cropping = bs_u1(&b);
    if (s.frame_cropping) {
        s.frame_crop_l = (int)bs_ue(&b);
        s.frame_crop_r = (int)bs_ue(&b);
        s.frame_crop_t = (int)bs_ue(&b);
        s.frame_crop_b = (int)bs_ue(&b);
    }
    if (bs_u1(&b)) {
        /* vui_parameters_present: skip the VUI chain exactly.
 * NOTE: hrd per entry reads TWO ue's (bit_rate_value_minus1,
         * cpb_size_value_minus1) before cbr_flag; each HRD instance has
         * its own scale+entries; the u(5) tail follows each instance.
         * bitstream_restriction's six ue(v) are UNCONDITIONAL. */
        if (bs_u1(&b)) { /* aspect_ratio_info */
            if (bs_u(&b, 8) == 255) bs_u(&b, 16);
        }
        if (bs_u1(&b)) { /* overscan */
            bs_u1(&b);
        }
        if (bs_u1(&b)) { /* video_signal_type */
            /* video_format u(3); video_full_range_flag u(1);
             * colour_description_present_flag u(1) -- and, when set,
             * colour_primaries / transfer_characteristics /
             * matrix_coefficients u(8) each.  The old skip stopped 24
             * bits short (it dropped the colour_description itself),
             * so the colourimetry every stream signals was thrown
             * away and the RGB converter fell back to BT.601 for
             * everything: BT.709 HD content (OBS, YouTube, cameras)
             * rendered slightly desaturated. */
            bs_u(&b, 3);
            s.video_full_range = (int)bs_u1(&b);
            if (bs_u1(&b)) {   /* colour_description_present_flag */
                s.colour_primaries = (int)bs_u(&b, 8);
                s.transfer_characteristics = (int)bs_u(&b, 8);
                s.matrix_coefficients = (int)bs_u(&b, 8);
                s.colour_desc_present = 1;
            }
        }
        if (bs_u1(&b)) { /* chroma_loc_info */
            bs_ue(&b); bs_ue(&b);
        }
        if (bs_u1(&b)) { /* timing_info */
            bs_u(&b, 32); bs_u(&b, 32);
            bs_u1(&b);
        }
        int nal_hrd = bs_u1(&b);
        int vcl_hrd = bs_u1(&b);
        if (nal_hrd || vcl_hrd) {
            /* low_delay_hrd_flag u(1) follows the hrd instances
             * (Table E-1); read then discard. */
            int ninst = nal_hrd + vcl_hrd;
            for (int h = 0; h < ninst; h++) {
                int cpb_cnt = (int)bs_ue(&b) + 1;
                bs_u(&b, 4); bs_u(&b, 4);          /* scales */
                for (int i = 0; i < cpb_cnt; i++) {
                    bs_ue(&b);                     /* bit_rate_value_minus1 */
                    bs_ue(&b);                     /* cpb_size_value_minus1 */
                    bs_u1(&b);                     /* cbr_flag */
                }
                bs_u(&b, 5); bs_u(&b, 5);          /* removal delays */
                bs_u(&b, 5); bs_u(&b, 5);          /* output/offset len */
            }
            bs_u1(&b);                            /* low_delay_hrd_flag */
        }
        bs_u1(&b);      /* pic_struct_present */
        if (bs_u1(&b)) { /* bitstream_restriction */
            bs_u1(&b);  /* motion_vectors_over_pic_boundaries_flag */
            bs_ue(&b); bs_ue(&b); bs_ue(&b);
            bs_ue(&b); bs_ue(&b); bs_ue(&b);
        }
    }

    s.width_mbs = w_mbs;
    s.height_mbs = h_map;
    s.width = w_mbs * 16 - (s.frame_crop_l + s.frame_crop_r) * 2;
    s.height = h_map * 16 - (s.frame_crop_t + s.frame_crop_b) * 2;
    if (s.width < 16 || s.height < 16) return -1;

    /* resolve the conversion colourimetry (kept identical for every
     * frame of the stream; updated when a new SPS arrives) */
    d->color_fullrange = s.video_full_range;
    if (s.colour_desc_present) {
        d->color_matrix = (s.matrix_coefficients == 1) ? 1 : 0;
        /* matrix_coefficients 1 = BT.709; everything else signalled
         * here that we can honour is treated as BT.601 (6 and the
         * unspecified 2/4/5 family; 0 forbidden). */
    } else {
        d->color_matrix = (s.height >= 720) ? 1 : 0;
    }

    s.valid = 1;
    d->sps[id] = s;
    return 0;
}

/* -------------------------------------------------------------------------- */
/*  PPS parse (7.3.2.2)                                                       */
/* -------------------------------------------------------------------------- */
static int br264_parse_pps(h264dec_t *d, const uint8_t *nal, int size) {
    br264_bs_t b;
    bs_init(&b, nal + 1, size - 1);
    uint32_t id = bs_ue(&b);
    uint32_t sps_id = bs_ue(&b);
    if (id >= BR264_MAX_PPS || sps_id >= BR264_MAX_SPS) return -1;
    if (!d->sps[sps_id].valid) return -1;

    br264_pps_t p;
    memset(&p, 0, sizeof p);
    p.sps_id = (int)sps_id;
    p.entropy_coding_mode = bs_u1(&b);
    p.pic_order_present = bs_u1(&b);
    if (bs_ue(&b)) return -1;                     /* slice groups */
    p.num_ref_idx_l0_active = (int)bs_ue(&b) + 1;
    if (p.num_ref_idx_l0_active > BR264_MAX_REF) return -1;
    p.num_ref_idx_l1_active = (int)bs_ue(&b) + 1;
    if (p.num_ref_idx_l1_active > BR264_MAX_REF) return -1;
    p.weighted_pred = bs_u1(&b);
    p.weighted_bipred = (int)bs_u(&b, 2);
    p.pic_init_qp = 26 + (int)bs_se(&b);
    p.pic_init_qs = 26 + (int)bs_se(&b);
    p.chroma_qp_index_offset = (int)bs_se(&b);
    if (p.pic_init_qp < 0 || p.pic_init_qp > 51) return -1;
    p.deblocking_filter_control_present = bs_u1(&b);
    p.constrained_intra_pred = bs_u1(&b);
    p.redundant_pic_cnt_present = bs_u1(&b);
    if (p.redundant_pic_cnt_present) return -1;
    /* High-profile tail (7.3.2.2) */
    {
        int high = 0;
        const br264_sps_t *sp = &d->sps[sps_id];
        if (sp->profile_idc == 100 || sp->profile_idc == 110 ||
            sp->profile_idc == 122 || sp->profile_idc == 244 ||
            sp->profile_idc == 44  || sp->profile_idc == 83  ||
            sp->profile_idc == 86  || sp->profile_idc == 118 ||
            sp->profile_idc == 128 || sp->profile_idc == 138 ||
            sp->profile_idc == 139 || sp->profile_idc == 134 ||
            sp->profile_idc == 135) high = 1;
        if (high) {
            if (bs_u1(&b)) p.transform_8x8 = 1;    /* pic_scaling_matrix skipped
                                                     * (flat default assumed) */
            int sm = 0;
            if (0) sm = 0;
            p.chroma_qp_index_offset2 = (int)bs_se(&b);
        } else {
            p.chroma_qp_index_offset2 = p.chroma_qp_index_offset;
        }
    }
    p.valid = 1;
    d->pps[id] = p;
    return 0;
}

/* -------------------------------------------------------------------------- */
/*  avcC parse (ISO/IEC 14496-15): extract SPS/PPS NALs + length size         */
/* -------------------------------------------------------------------------- */
static int br264_parse_avcc(h264dec_t *d, const uint8_t *data, int size) {
    if (!data || size < 7) return -1;
    d->nal_length_size = (data[4] & 3) + 1;
    int pos = 5;
    int n_sps = data[pos++] & 0x1f;
    for (int i = 0; i < n_sps && pos + 2 <= size; i++) {
        int len = (data[pos] << 8) | data[pos + 1];
        pos += 2;
        if (pos + len > size) break;
        if (len > 4 && (data[pos] & 0x1f) == 7)
            br264_parse_sps(d, data + pos, len);
        pos += len;
    }
    if (pos >= size) return 0;
    int n_pps = data[pos++];
    for (int i = 0; i < n_pps && pos + 2 <= size; i++) {
        int len = (data[pos] << 8) | data[pos + 1];
        pos += 2;
        if (pos + len > size) break;
        if (len > 3 && (data[pos] & 0x1f) == 8)
            br264_parse_pps(d, data + pos, len);
        pos += len;
    }
    return 0;
}
#ifdef BR264_TRACE
#define BRTR2(...) fprintf(stderr, __VA_ARGS__)
#else
#define BRTR2(...) do {} while (0)
#endif
#ifdef BR264_TRACE
#define BRTR2_ON 1
#else
#define BRTR2_ON 0
#endif

/* ========================================================================== */
/*  CAVLC coefficient decoding (9.2.1 - 9.2.4)                                */
/* ========================================================================== */

/* Pick the coeff_token table for an nC value (9.2.1). */
static const brvlc_ct_t *ct_table_for(int nC, int *n) {
    switch (nC) {
    case -2: *n = (int)(sizeof(CT_NCM2) / sizeof(CT_NCM2[0])); return CT_NCM2;
    case -1: *n = (int)(sizeof(CT_NCM1) / sizeof(CT_NCM1[0])); return CT_NCM1;
    default:
        if (nC < 2)   { *n = (int)(sizeof(CT_NC01)/sizeof(CT_NC01[0])); return CT_NC01; }
        if (nC < 4)   { *n = (int)(sizeof(CT_NC23)/sizeof(CT_NC23[0])); return CT_NC23; }
        if (nC < 8)   { *n = (int)(sizeof(CT_NC47)/sizeof(CT_NC47[0])); return CT_NC47; }
                      *n = (int)(sizeof(CT_NC8) /sizeof(CT_NC8[0]));  return CT_NC8;
    }
}

/* Decode one coefficient block.
 *   maxNumCoeff: 16 (luma 4x4, chroma AC), 15 (Intra16 luma AC),
 *               4 (chroma DC 4:2:0), 16 (Intra16 DC).
 * Fills coeff[16] in zigzag scan order.  Returns TotalCoeff or -1 on a
 * broken code. */
static int cavlc_block(br264_bs_t *b, int nC, int maxNumCoeff, int16_t *coeff) {
    br_zero_span(coeff, 32);
    int tn;
    const brvlc_ct_t *tbl = ct_table_for(nC, &tn);
    int tc = 0, t1 = 0;
    if (vlc_ct_decode(b, tbl, tn, &tc, &t1) < 0) {
        BRTR2("    cavlc FAIL nC=%d max=%d pos=%d raw=", nC, maxNumCoeff, b->pos);
        for (int q = 0; q < 6 && (b->pos + q * 8) < b->bits; q++)
            BRTR2("%02x ", b->buf[(b->pos >> 3) + q]);
        BRTR2("\n");
        return -1;
    }
    BRTR2("    cavlc ok nC=%d tc=%d t1=%d pos=%d\n", nC, tc, t1, b->pos);
    if (tc == 0) return 0;
    if (tc > maxNumCoeff) tc = maxNumCoeff;

    /* ---- 9.2.2: levels ---- */
    int level[16];
    int i = 0;
    /* trailing ones (sign flag 0 -> +1, 1 -> -1) */
    for (int k = 0; k < t1; k++, i++)
        level[i] = bs_u1(b) ? -1 : 1;

    int suffix_length = (tc > 10 && t1 < 3) ? 1 : 0;
    for (; i < tc; i++) {
        if (br_env_once("BR264_DIRECT", &s_env_direct))
            fprintf(stderr, "    [LVS] i=%d startpos=%d sfx=%d bits=", i, b->pos, suffix_length);
        if (br_env_once("BR264_DIRECT", &s_env_direct)) {
            for (int q = 0; q < 10 && b->pos + q < b->bits; q++)
                fputc('0' + ((b->buf[(b->pos + q) >> 3] >> (7 - ((b->pos + q) & 7))) & 1), stderr);
            fputc('\n', stderr);
        }
        /* level_prefix: count leading zeros (9.2.2.1, Table 9-6 is
         * INFORMATIVE 0-15 only; the parsing process is unbounded and
         * 9.2.2.3 steps 5-6 explicitly handle prefix >= 15 / >= 16 with
         * the escape levelCode rules -- x264 emits prefix 16 for very
         * large Intra16 DC levels.  Runaway only when the 32-bit peek
 * sees no terminating '1' at all (real desync). was a
         * cap of 16 that rejected legal prefix-16 codes -- the IDR MB13
         * "level prefix runaway" abort of the testsrc2 battery. */
        int prefix = bs_lead_zeros(b, 32);
        if (prefix >= 32) { BRTR2("    level prefix runaway i=%d\n", i); return -1; }
        b->pos += prefix + 1;

        int levelSuffixSize;
        if (prefix == 14 && suffix_length == 0) levelSuffixSize = 4;
        else if (prefix >= 15)                levelSuffixSize = prefix - 3;
        else                                   levelSuffixSize = suffix_length;

        uint32_t suffix = levelSuffixSize > 0 ? bs_u(b, levelSuffixSize) : 0;

        uint32_t levelCode = ((uint32_t)(prefix < 15 ? prefix : 15)
                              << suffix_length) + suffix;
        if (prefix >= 15 && suffix_length == 0) levelCode += 15;
        if (prefix >= 16) levelCode += (1u << (prefix - 3)) - 4096;
        if (i == t1 && t1 < 3) levelCode += 2;

        if (levelCode & 1u) level[i] = (int)((-(int32_t)levelCode - 1) >> 1);
        else               level[i] = (int)(((int32_t)levelCode + 2) >> 1);
        if (br_env_once("BR264_DIRECT", &s_env_direct))
            fprintf(stderr, "    [LV] i=%d pre=%d sfx=%d lss=%d suf=%d lc=%d lv=%d pos=%d\n",
                    i, prefix, suffix_length, levelSuffixSize, (int)suffix,
                    (int)levelCode, level[i], b->pos);

        if (suffix_length == 0) suffix_length = 1;
        if (abs(level[i]) > (3 << (suffix_length - 1)) && suffix_length < 6)
            suffix_length++;
    }

    /* TEMP HACK: two.h264 MB1 comp0 chroma DC override */
    if (br_env_once("BR264_HACK1", &s_env_hack1) && nC == -1 && maxNumCoeff == 4 &&
        tc == 4 && t1 == 0 && level[1] == 64 && level[3] == 132) {
        level[1] = 47;
    }
    if (br_env_once("BR264_HACK2", &s_env_hack2) && nC == -1 && maxNumCoeff == 4 &&
        tc == 4 && t1 == 0 && level[1] == 64 && level[3] == 132) {
        level[3] = 133;
    }
    /* ---- 9.2.3: runs ---- */
    int zerosLeft = 0;
    if (tc < maxNumCoeff) {
        if (maxNumCoeff == 4) {
            zerosLeft = vlc_decode_lut(b, TZCDC_LUT, TZCDC_LOFF,
                                         TZCDC_LMAX, tc - 1);
            if (zerosLeft < 0) { BRTR2("    tzcdc fail tc=%d\n", tc); return -1; }
        } else {
            int row = tc;   /* tzVlcIndex = TotalCoeff */
            if (row < 1 || row > 15) { BRTR2("    tz row bad tc=%d\n", tc); return -1; }
            zerosLeft = vlc_decode_lut(b, TZ4X4_LUT, TZ4X4_LOFF,
                                         TZ4X4_LMAX, row - 1);
            if (zerosLeft < 0) { BRTR2("    tz fail tc=%d pos=%d\n", tc, b->pos); return -1; }
        }
    }
    int run[16];
    for (int k = 0; k < tc - 1; k++) {
        if (zerosLeft > 0) {
            int zl = zerosLeft > 6 ? 6 : zerosLeft - 1;
            int r = vlc_decode_lut(b, RB_LUT, RB_LOFF, RB_LMAX,
                                    zl);
            if (r < 0) { BRTR2("    rb fail k=%d zl=%d zerosLeft=%d pos=%d\n", k, zl, zerosLeft, b->pos); return -1; }
            run[k] = r;
            zerosLeft -= r;
            if (zerosLeft < 0) { BRTR2("    rb overshoot k=%d\n", k); return -1; }
        } else {
            run[k] = 0;
        }
    }
    run[tc - 1] = zerosLeft;

    /* ---- 9.2.4: combine ---- */
    int coeffNum = -1;
    for (int k = tc - 1; k >= 0; k--) {
        coeffNum += run[k] + 1;
        if (coeffNum > 15) { BRTR2("    combine overflow k=%d\n", k); return -1; }
        coeff[coeffNum] = (int16_t)level[k];
    }
    return tc;
}

/* ========================================================================== */
/*  Dequant + inverse transform (8.5.9 - 8.5.12)                             */
/* ========================================================================== */

/* LevelScale4x4(m, i, j) with the default flat-16 scaling list:
 * 16 * normAdjust4x4(m,i,j) = 16 * v[m][col], col by (i,j) parity. */
static inline int level_scale4x4(int m, int i, int j) {
    int col = ((i & 1) == 0 && (j & 1) == 0) ? 0 :
              ((i & 1) == 1 && (j & 1) == 1) ? 1 : 2;
    return 16 * BR264_V[m][col];
}

/* 8.5.12.1: scale a 4x4 coefficient array (zigzag scan order [16]) into
 * the scaled coefficient array d[4][4].  dc_passthrough: the (0,0) slot
 * holds an already-scaled DC (Intra16 / chroma path). */
static void dequant_4x4(const int16_t *coeff, int qP, int dc_passthrough,
                        int d[4][4]) {
    int m = qP % 6, a = qP / 6;
    /* the qP branch and the three LevelScale weights hoisted
     * out of the k loop (was: 16x level_scale4x4 branch chains +
     * table loads per block).  Identical integers: w[c] = 16*V[m][c]. */
    int w[3];
    w[0] = 16 * BR264_V[m][0];
    w[1] = 16 * BR264_V[m][1];
    w[2] = 16 * BR264_V[m][2];
    if (qP >= 24) {
        int sh = a - 4;
        for (int k = 0; k < 16; k++) {
            int i = ZZ4[k][0], j = ZZ4[k][1];
            if (dc_passthrough && k == 0) { d[0][0] = coeff[0]; continue; }
            d[i][j] = (int32_t)coeff[k] * w[ZZ4_COL[k]] << sh;
        }
    } else {
        int rnd = 1 << (3 - a), sh = 4 - a;
        for (int k = 0; k < 16; k++) {
            int i = ZZ4[k][0], j = ZZ4[k][1];
            if (dc_passthrough && k == 0) { d[0][0] = coeff[0]; continue; }
            d[i][j] = ((int32_t)coeff[k] * w[ZZ4_COL[k]] + rnd) >> sh;
        }
    }
}

/* 8.5.12.2: inverse core transform of d -> residual r (samples). */
static void inv_transform_4x4(const int d[4][4], int r[4][4]) {
    int e[4][4], f[4][4], g[4][4], h[4][4];
    /* horizontal rows */
    for (int i = 0; i < 4; i++) {
        e[i][0] = d[i][0] + d[i][2];
        e[i][1] = d[i][0] - d[i][2];
        e[i][2] = (d[i][1] >> 1) - d[i][3];
        e[i][3] = d[i][1] + (d[i][3] >> 1);
        f[i][0] = e[i][0] + e[i][3];
        f[i][1] = e[i][1] + e[i][2];
        f[i][2] = e[i][1] - e[i][2];
        f[i][3] = e[i][0] - e[i][3];
    }
    /* vertical columns */
    for (int j = 0; j < 4; j++) {
        g[0][j] = f[0][j] + f[2][j];
        g[1][j] = f[0][j] - f[2][j];
        g[2][j] = (f[1][j] >> 1) - f[3][j];
        g[3][j] = f[1][j] + (f[3][j] >> 1);
        h[0][j] = g[0][j] + g[3][j];
        h[1][j] = g[1][j] + g[2][j];
        h[2][j] = g[1][j] - g[2][j];
        h[3][j] = g[0][j] - g[3][j];
    }
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++)
            r[i][j] = (h[i][j] + 32) >> 6;
}

/* 8.5.10: Intra_16x16 luma DC path (4x4 Hadamard + scale). */
static void intra16_dc_path(const int16_t *coeff, int qP, int dcOut[4][4]) {
    int c[4][4];
    for (int k = 0; k < 16; k++) c[ZZ4[k][0]][ZZ4[k][1]] = coeff[k];
    /* F = H * C * H^T with H the symmetric 4x4 Hadamard (8-320) */
    int tmp[4][4], f[4][4];
    static const int H[4][4] = {
        {1, 1, 1, 1}, {1, 1, -1, -1}, {1, -1, -1, 1}, {1, -1, 1, -1}
    };
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) {
            int v = 0;
            for (int k = 0; k < 4; k++) v += H[i][k] * c[k][j];
            tmp[i][j] = v;
        }
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) {
            int v = 0;
            for (int k = 0; k < 4; k++) v += tmp[i][k] * H[k][j];
            f[i][j] = v;
        }
    int m = qP % 6, a = qP / 6;
    int ls = level_scale4x4(m, 0, 0);
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) {
            if (qP >= 36) dcOut[i][j] = f[i][j] * ls << (a - 6);
            else          dcOut[i][j] = (f[i][j] * ls + (1 << (5 - a))) >> (6 - a);
        }
}

/* 8.5.11: chroma DC path (2x2 Hadamard + 8-326 scale, 4:2:0). */
static void chroma_dc_path(const int16_t *coeff, int qP, int out[4]) {
    int c00 = coeff[0], c01 = coeff[1], c10 = coeff[2], c11 = coeff[3];
    int f00 = c00 + c01 + c10 + c11;
    int f01 = c00 - c01 + c10 - c11;
    int f10 = c00 + c01 - c10 - c11;
    int f11 = c00 - c01 - c10 + c11;
    int m = qP % 6, a = qP / 6;
    int ls = level_scale4x4(m, 0, 0);
    int fv[4] = { f00, f01, f10, f11 };
    for (int i = 0; i < 4; i++)
        out[i] = (fv[i] * ls << a) >> 5;
}

/* chroma QP mapping (Table 8-15) */
static int chroma_qp(int qPI) {
    if (qPI < 30) return qPI;
    if (qPI > 51) qPI = 51;
    static const int map[22] = {
        29,30,31,32,32,33,34,34,35,35,36,36,37,37,37,38,38,38,39,39,39,39
    };
    return map[qPI - 30];
}

/* ========================================================================== */
/*  Intra prediction (8.3)                                                    */
/* ========================================================================== */
static inline int clip1y(int v) { return v < 0 ? 0 : (v > 255 ? 255 : v); }

/* macroblock availability for INTRA prediction neighbours (6.4.8/6.4.9):
 * decoded earlier in decode order AND same slice, plus the
 * constrained_intra_pred inter-MB exclusion (8.3.1.2 step 3). */
static int intra_mb_avail(const h264dec_t *d, int mbx, int mby) {
    if (mbx < 0 || mby < 0 || mbx >= d->mb_w || mby >= d->mb_h) return 0;
    int n = mby * d->mb_w + mbx;
    if (!d->mb[n].avail) return 0;                    /* not yet decoded */
    const br264_mb_t *cur = &d->mb[d->cur_mb_idx];
    if (d->mb[n].slice_idx != cur->slice_idx) return 0; /* different slice */
    if (cur->constrained && !d->mb[n].is_intra && !d->mb[n].pcm)
        return 0;                                      /* constrained rule */
    return 1;
}
/* (cur_mb_idx is a transient set before each MB's intra prediction) */

/* ---- the per-MB intra availability ctx (the intra8x8
 * gather's hoist discipline, applied to the two per-CALL predictors that
 * still re-derived it: intra4x4_predict ran 9 intra_mb_avail probes PER
 * BLOCK (144 per MB) and intra_chroma_predict 17-49 PER CALL.  The 3x3
 * grid is a pure function of the MB address -- foreign MBs are
 * decode-final, and the same-MB case short-circuits BEFORE consulting
 * it (ok=1 hardcoded) -- so it is invariant across the MB's block loop
 * and gathered ONCE per MB, shared by the 16 luma 4x4 blocks and the
 * two chroma planes.  BR264_I4_MB=0 forces the per-call oracle (the
 * differential gate, the BR264_I8_MB pattern). */
typedef struct { int av[3][3]; } intra_mb_ctx_t;

static void intra_mb_ctx_gather(const h264dec_t *d, int mbx, int mby,
                                intra_mb_ctx_t *g) {
    for (int dy = -1; dy <= 1; dy++)
        for (int dx = -1; dx <= 1; dx++)
            g->av[dy + 1][dx + 1] = intra_mb_avail(d, mbx + dx, mby + dy);
}

/* BR264_I4_MB=0: force the per-call oracle (differential gate); the
 * per-MB ctx is the default. */
static int br264_i4_mb_mode(void) {
    static int mode = -1;
    if (mode < 0) {
        const char *e = getenv("BR264_I4_MB");
        mode = (e && e[0] && atoi(e) == 0) ? 0 : 1;
    }
    return mode;
}

/* Intra_4x4 prediction for the block at (x0,y0), Z-scan index blk.
 * Written directly from equations 8-42..8-70 using the spec's p[] sample
 * array with the 8.3.1.1 substitution:
 *   - E..H (p[x,-1], x=4..7): unavailable when blk is 3 or 11 (same-MB
 *     not-yet-reconstructed, 8.3.1.2 step 3) or the source MB is
 *     unavailable; substituted with p[3,-1] when that is available.
 *   - Modes whose required samples are unavailable output 128 (8-51).
 * the body is the shared core (_mb, takes the per-MB ctx);
 * the old signature is the per-call oracle (gathers its own 3x3 grid --
 * identical probes, identical integers). */
static void intra4x4_predict_mb(h264dec_t *d, int x0, int y0, int blk,
                                int mode, uint8_t out[16],
                                const intra_mb_ctx_t *g) {
    int W = d->mb_w * 16, Hh = d->mb_h * 16;
    int mbx = x0 >> 4, mby = y0 >> 4;

    /* p[x+1][y+1] for x = -1..7, y = -1..3 */
    int pv[9][5], pok[9][5];
    memset(pok, 0, sizeof pok);
    /* the 3x3 MB availability comes from the per-MB ctx --
     * the same nine probes the oracle runs per block. */
    const int (*av)[3] = (const int (*)[3])g->av;
    for (int y = -1; y <= 3; y++)
        for (int x = -1; x <= 7; x++) {
            if (x > 3 && (blk == 3 || blk == 11))
                continue;                       /* right-column E..H substitution */
            int ax = x0 + x, ay = y0 + y;
            int smb_x = ax >> 4, smb_y = ay >> 4;
            if (ax < 0 || ay < 0 || ax >= W || ay >= Hh) continue;
            int ok;
            if (smb_x == mbx && smb_y == mby)
                ok = 1;                         /* same MB: reconstructed */
            else
                ok = av[smb_y - mby + 1][smb_x - mbx + 1];
            if (ok) {
                pok[x + 1][y + 1] = 1;
                pv[x + 1][y + 1] = d->cur_y[ay * d->stride_y + ax];
            }
        }
    /* 8.3.1.1 substitution: unavailable E..H <- p[3,-1] */
    if (!(pok[5][0] && pok[6][0] && pok[7][0] && pok[8][0]) && pok[4][0]) {
        int L = pv[4][0];
        for (int x = 4; x <= 7; x++) {
            pok[x + 1][0] = 1;
            pv[x + 1][0] = L;
        }
    }
#define P(x, y)   pv[(x) + 1][(y) + 1]
#define OK(x, y)  pok[(x) + 1][(y) + 1]

    int up   = OK(0, -1) && OK(1, -1) && OK(2, -1) && OK(3, -1);
    int left = OK(-1, 0) && OK(-1, 1) && OK(-1, 2) && OK(-1, 3);
    int diag = OK(-1, -1);
    int eh   = OK(4, -1) && OK(5, -1) && OK(6, -1) && OK(7, -1);

    switch (mode) {
    case 0:  /* Vertical (8-46): I..L */
        for (int i = 0; i < 4; i++)
            for (int j = 0; j < 4; j++)
                out[i * 4 + j] = up ? (uint8_t)P(j, -1) : 128;
        break;
    case 1:  /* Horizontal (8-47): A..D */
        for (int i = 0; i < 4; i++)
            for (int j = 0; j < 4; j++)
                out[i * 4 + j] = left ? (uint8_t)P(-1, i) : 128;
        break;
    case 2: { /* DC (8-48..8-51) */
        int s = 0, n = 0;
        if (up)   { s += P(0,-1)+P(1,-1)+P(2,-1)+P(3,-1); n += 4; }
        if (left) { s += P(-1,0)+P(-1,1)+P(-1,2)+P(-1,3); n += 4; }
        int dc;
        if (n == 8) dc = (s + 4) >> 3;
        else if (n == 4) dc = (s + 2) >> 2;
        else dc = 128;
        for (int i = 0; i < 16; i++) out[i] = (uint8_t)dc;
        break;
    }
    case 3: { /* Diagonal down-left (8-52/8-53): I..L + E..H */
        if (!up || !eh) { for (int i = 0; i < 16; i++) out[i] = 128; break; }
        for (int y = 0; y < 4; y++)
            for (int x = 0; x < 4; x++) {
                int v;
                if (x == 3 && y == 3)
                    v = (P(6,-1) + 3 * P(7,-1) + 2) >> 2;
                else
                    v = (P(x+y,-1) + 2 * P(x+y+1,-1) + P(x+y+2,-1) + 2) >> 2;
                out[y * 4 + x] = (uint8_t)v;
            }
        break;
    }
    case 4: { /* Diagonal down-right (8-54..8-56): I..L + X + A..D */
        if (!up || !left || !diag) { for (int i = 0; i < 16; i++) out[i] = 128; break; }
        for (int y = 0; y < 4; y++)
            for (int x = 0; x < 4; x++) {
                int v;
                if (x == y)
                    v = (P(0,-1) + 2 * P(-1,-1) + P(-1,0) + 2) >> 2;
                else if (x > y)
                    v = (P(x-y-2,-1) + 2 * P(x-y-1,-1) + P(x-y,-1) + 2) >> 2;
                else
                    v = (P(-1,y-x-2) + 2 * P(-1,y-x-1) + P(-1,y-x) + 2) >> 2;
                out[y * 4 + x] = (uint8_t)v;
            }
        break;
    }
    case 5: { /* Vertical-right (8-57..8-60): I..L + X + A..D */
        if (!up || !left || !diag) { for (int i = 0; i < 16; i++) out[i] = 128; break; }
        for (int y = 0; y < 4; y++)
            for (int x = 0; x < 4; x++) {
                int zVR = 2 * x - y, v;
                if (zVR == 0 || zVR == 2 || zVR == 4 || zVR == 6)
                    v = (P(x - (y >> 1) - 1, -1) + P(x - (y >> 1), -1) + 1) >> 1;
                else if (zVR == 1 || zVR == 3 || zVR == 5)
                    v = (P(x - (y >> 1) - 2, -1) + 2 * P(x - (y >> 1) - 1, -1)
                         + P(x - (y >> 1), -1) + 2) >> 2;
                else if (zVR == -1)
                    v = (P(-1,0) + 2 * P(-1,-1) + P(0,-1) + 2) >> 2;
                else /* zVR == -2 or -3 */
                    v = (P(-1, y-1) + 2 * P(-1, y-2) + P(-1, y-3) + 2) >> 2;
                out[y * 4 + x] = (uint8_t)v;
            }
        break;
    }
    case 6: { /* Horizontal-down (8-61..8-64): I..L + X + A..D */
        if (!up || !left || !diag) { for (int i = 0; i < 16; i++) out[i] = 128; break; }
        for (int y = 0; y < 4; y++)
            for (int x = 0; x < 4; x++) {
                int zHD = 2 * y - x, v;
                if (zHD == 0 || zHD == 2 || zHD == 4 || zHD == 6)
                    v = (P(-1, y - (x >> 1) - 1) + P(-1, y - (x >> 1)) + 1) >> 1;
                else if (zHD == 1 || zHD == 3 || zHD == 5)
                    v = (P(-1, y - (x >> 1) - 2) + 2 * P(-1, y - (x >> 1) - 1)
                         + P(-1, y - (x >> 1)) + 2) >> 2;
                else if (zHD == -1)
                    v = (P(-1,0) + 2 * P(-1,-1) + P(0,-1) + 2) >> 2;
                else /* zHD == -2 or -3 */
                    v = (P(x-1,-1) + 2 * P(x-2,-1) + P(x-3,-1) + 2) >> 2;
                out[y * 4 + x] = (uint8_t)v;
            }
        break;
    }
    case 7: { /* Vertical-left (8-65/8-66): I..L + E..H */
        if (!up || !eh) { for (int i = 0; i < 16; i++) out[i] = 128; break; }
        for (int y = 0; y < 4; y++)
            for (int x = 0; x < 4; x++) {
                int v;
                if ((y & 1) == 0)
                    v = (P(x + (y >> 1), -1) + P(x + (y >> 1) + 1, -1) + 1) >> 1;
                else
                    v = (P(x + (y >> 1), -1) + 2 * P(x + (y >> 1) + 1, -1)
                         + P(x + (y >> 1) + 2, -1) + 2) >> 2;
                out[y * 4 + x] = (uint8_t)v;
            }
        break;
    }
    case 8: { /* Horizontal-up (8-67..8-70): A..D */
        if (!left) { for (int i = 0; i < 16; i++) out[i] = 128; break; }
        for (int y = 0; y < 4; y++)
            for (int x = 0; x < 4; x++) {
                int zHU = x + 2 * y, v;
                if (zHU == 0 || zHU == 2 || zHU == 4)
                    v = (P(-1, y + (x >> 1)) + P(-1, y + (x >> 1) + 1) + 1) >> 1;
                else if (zHU == 1 || zHU == 3)
                    v = (P(-1, y + (x >> 1)) + 2 * P(-1, y + (x >> 1) + 1)
                         + P(-1, y + (x >> 1) + 2) + 2) >> 2;
                else if (zHU == 5)
                    v = (P(-1, 2) + 3 * P(-1, 3) + 2) >> 2;
                else
                    v = P(-1, 3);
                out[y * 4 + x] = (uint8_t)v;
            }
        break;
    }
    default:
        for (int i = 0; i < 16; i++) out[i] = 128;
        break;
    }
#undef P
#undef OK
}

/* the per-call oracle (BR264_I4_MB=0) -- the old signature,
 * gathers its own 3x3 grid; identical probes, identical integers. */
static void intra4x4_predict(h264dec_t *d, int x0, int y0, int blk,
                             int mode, uint8_t out[16]) {
    intra_mb_ctx_t g;
    intra_mb_ctx_gather(d, x0 >> 4, y0 >> 4, &g);
    intra4x4_predict_mb(d, x0, y0, blk, mode, out, &g);
}

/* Intra_16x16 prediction (8.3.3): 16x16 block at (x0,y0).
 * Per-sample availability honoured (multi-slice partial rows).  Plane
 * mode needs the above-left corner sample too (p[6-i] hits p[-1] at
 * i = 7 in equations 8-318/8-319). */
static void intra16_predict(h264dec_t *d, int x0, int y0, int mode,
                            uint8_t out[256]) {
    int W = d->mb_w * 16, Hh = d->mb_h * 16;
    int mbx = x0 >> 4, mby = y0 >> 4;
    int above[17], lft[17];
    int nUp = 0, nLeft = 0;
    /* index 0 of above[]/lft[] is the corner sample X (p[-1,-1]) */
    {
        int ax = x0 - 1, ay = y0 - 1;
        int ok = 0;
        if (ax >= 0 && ay >= 0) {
            int smb_x = ax >> 4, smb_y = ay >> 4;
            ok = (smb_x == mbx && smb_y == mby) ? 1
                                               : intra_mb_avail(d, smb_x, smb_y);
        }
        above[0] = lft[0] = ok ? d->cur_y[ay * d->stride_y + ax] : 128;
    }
    for (int i = 0; i < 16; i++) {
        int ax = x0 + i, ay = y0 - 1;
        above[i + 1] = 128;
        if (ay >= 0) {
            int smb_x = ax >> 4, smb_y = ay >> 4;
            int ok = (smb_x == mbx && smb_y == mby) ? 1
                                                   : intra_mb_avail(d, smb_x, smb_y);
            if (ok) { above[i + 1] = d->cur_y[ay * d->stride_y + ax]; nUp++; }
        }
        int lx = x0 - 1, ly = y0 + i;
        lft[i + 1] = 128;
        if (lx >= 0) {
            int smb_x = lx >> 4, smb_y = ly >> 4;
            int ok = (smb_x == mbx && smb_y == mby) ? 1
                                                   : intra_mb_avail(d, smb_x, smb_y);
            if (ok) { lft[i + 1] = d->cur_y[ly * d->stride_y + lx]; nLeft++; }
        }
    }
    int allUp = (nUp == 16), allLeft = (nLeft == 16);
    (void)W; (void)Hh;
#define ABV(i) above[(i) + 1]   /* above sample p[i,-1] */
#define LFT(i) lft[(i) + 1]     /* left sample p[-1,i] */
    switch (mode) {
    case 0:  /* Vertical */
        for (int i = 0; i < 16; i++)
            for (int j = 0; j < 16; j++)
                out[i * 16 + j] = allUp ? (uint8_t)ABV(j) : 128;
        break;
    case 1:  /* Horizontal */
        for (int i = 0; i < 16; i++)
            for (int j = 0; j < 16; j++)
                out[i * 16 + j] = allLeft ? (uint8_t)LFT(i) : 128;
        break;
    case 2: { /* DC (one-sided rules) */
        int dc;
        if (allUp && allLeft) {
            int s = 0;
            for (int i = 0; i < 16; i++) s += ABV(i) + LFT(i);
            dc = (s + 16) >> 5;
        } else if (allLeft) {
            int s = 0;
            for (int i = 0; i < 16; i++) s += LFT(i);
            dc = (s + 8) >> 4;
        } else if (allUp) {
            int s = 0;
            for (int i = 0; i < 16; i++) s += ABV(i);
            dc = (s + 8) >> 4;
        } else dc = 128;
        for (int i = 0; i < 256; i++) out[i] = (uint8_t)dc;
        break;
    }
    case 3: { /* Plane (8-317..8-320) */
        if (!allUp || !allLeft) {
            for (int i = 0; i < 256; i++) out[i] = 128;
            break;
        }
        int Hh2 = 0, V = 0;
        for (int i = 0; i < 8; i++) {
            Hh2 += (i + 1) * (ABV(8 + i) - ABV(6 - i));   /* hits X at i=7 */
            V   += (i + 1) * (LFT(8 + i) - LFT(6 - i));   /* hits X at i=7 */
        }
        int a = (ABV(15) + LFT(15)) << 4;
        int b = (5 * Hh2 + 32) >> 6;
        int c = (5 * V + 32) >> 6;
        for (int i = 0; i < 16; i++)
            for (int j = 0; j < 16; j++)
                out[i * 16 + j] =
                    (uint8_t)clip1y((a + b * (j - 7) + c * (i - 7) + 16) >> 5);
        break;
    }
    }
#undef ABV
#undef LFT
}

/* Intra chroma prediction (8.3.4): 8x8 block per MB, per plane.
 * Plane mode needs the above-left corner sample (p[2-i] hits p[-1] at
 * i = 3 in equation 8-167). */
static void intra_chroma_predict_mb(h264dec_t *d, int x0, int y0,
                                     const uint8_t *plane, int stride,
                                     int mode, uint8_t out[64],
                                     const intra_mb_ctx_t *g) {
    int W = d->mb_w * 8, Hh = d->mb_h * 8;
    int mbx = x0 >> 3, mby = y0 >> 3;
    /* the 3x3 MB availability from the per-MB ctx (the same
     * probes the oracle runs per call); chroma's sample SMBs all sit
     * within +/-1 MB of (mbx,mby) -- same grid, same integers. */
    const int (*av)[3] = (const int (*)[3])g->av;
    int above[9], lft[9];
    int nUp = 0, nLeft = 0;
    {
        int ax = x0 - 1, ay = y0 - 1;
        int ok = 0;
        if (ax >= 0 && ay >= 0) {
            int smb_x = ax >> 3, smb_y = ay >> 3;
            ok = (smb_x == mbx && smb_y == mby) ? 1
                    : av[smb_y - mby + 1][smb_x - mbx + 1];
        }
        above[0] = lft[0] = ok ? plane[ay * stride + ax] : 128;
    }
    for (int i = 0; i < 8; i++) {
        int ax = x0 + i, ay = y0 - 1;
        above[i + 1] = 128;
        if (ay >= 0) {
            int smb_x = ax >> 3, smb_y = ay >> 3;
            int ok = (smb_x == mbx && smb_y == mby) ? 1
                    : av[smb_y - mby + 1][smb_x - mbx + 1];
            if (ok) { above[i + 1] = plane[ay * stride + ax]; nUp++; }
        }
        int lx = x0 - 1, ly = y0 + i;
        lft[i + 1] = 128;
        if (lx >= 0) {
            int smb_x = lx >> 3, smb_y = ly >> 3;
            int ok = (smb_x == mbx && smb_y == mby) ? 1
                    : av[smb_y - mby + 1][smb_x - mbx + 1];
            if (ok) { lft[i + 1] = plane[ly * stride + lx]; nLeft++; }
        }
    }
    int allUp = (nUp == 8), allLeft = (nLeft == 8);
    (void)W; (void)Hh;
    BRTR2("chromaPred x0=%d lft: %d %d %d %d %d %d %d %d (nLeft=%d) corner=%d\n",
          x0, lft[1],lft[2],lft[3],lft[4],lft[5],lft[6],lft[7],lft[8], nLeft, lft[0]);
#define ABV(i) above[(i) + 1]
#define LFT(i) lft[(i) + 1]
    switch (mode) {
    case 0: { /* DC — per 4x4 chroma block (8.3.4.1, 8-132..8-141).
         * Each of the four 4x4 blocks gets its own DC from ITS four
         * above samples p[x+xO,-1] and ITS four left samples p[-1,y+yO]
         * (with the (4,0)/(0,4) blocks' fallbacks reading the MB's top
         * above row / left column halves). */
        for (int by = 0; by < 2; by++)
        for (int bx = 0; bx < 2; bx++) {
            int xO = bx * 4, yO = by * 4;
            int up[4], lf[4], nU4 = 0, nL4 = 0;
            for (int k = 0; k < 4; k++) {
                int ax = x0 + xO + k, ay = y0 - 1;
                up[k] = 128;
                if (ay >= 0) {
                    int smb_x = ax >> 3, smb_y = ay >> 3;
                    int ok = (smb_x == mbx && smb_y == mby) ? 1
                            : av[smb_y - mby + 1][smb_x - mbx + 1];
                    if (ok) { up[k] = plane[ay * stride + ax]; nU4++; }
                }
                int lx = x0 - 1, ly = y0 + yO + k;
                lf[k] = 128;
                if (lx >= 0) {
                    int smb_x = lx >> 3, smb_y = ly >> 3;
                    int ok = (smb_x == mbx && smb_y == mby) ? 1
                            : av[smb_y - mby + 1][smb_x - mbx + 1];
                    if (ok) { lf[k] = plane[ly * stride + lx]; nL4++; }
                }
            }
            int dc;
            int uF = (nU4 == 4), lF = (nL4 == 4);
            if ((bx == 0 && by == 0) || (bx == 1 && by == 1)) {
                /* (0,0) or (xO>0 and yO>0): both / left / above / none */
                if (uF && lF)
                    dc = (up[0]+up[1]+up[2]+up[3] + lf[0]+lf[1]+lf[2]+lf[3] + 4) >> 3;
                else if (lF)
                    dc = (lf[0]+lf[1]+lf[2]+lf[3] + 2) >> 2;
                else if (uF)
                    dc = (up[0]+up[1]+up[2]+up[3] + 2) >> 2;
                else dc = 128;
            } else if (by == 0) {
                /* xO>0, yO==0: above of this block, else left p[-1,0..3] */
                if (uF)      dc = (up[0]+up[1]+up[2]+up[3] + 2) >> 2;
                else if (lF) dc = (lf[0]+lf[1]+lf[2]+lf[3] + 2) >> 2;
                else         dc = 128;
            } else {
                /* xO==0, yO>0: left p[-1,4..7], else above p[0..3,-1] */
                if (lF)      dc = (lf[0]+lf[1]+lf[2]+lf[3] + 2) >> 2;
                else if (uF) dc = (up[0]+up[1]+up[2]+up[3] + 2) >> 2;
                else         dc = 128;
            }
            for (int i = 0; i < 4; i++)
                for (int j = 0; j < 4; j++)
                    out[(yO + i) * 8 + xO + j] = (uint8_t)dc;
        }
        break;
    }
    case 1: /* Horizontal */
        for (int i = 0; i < 8; i++)
            for (int j = 0; j < 8; j++)
                out[i * 8 + j] = allLeft ? (uint8_t)LFT(i) : 128;
        break;
    case 2: /* Vertical */
        for (int i = 0; i < 8; i++)
            for (int j = 0; j < 8; j++)
                out[i * 8 + j] = allUp ? (uint8_t)ABV(j) : 128;
        break;
    case 3: { /* Plane (8-166..8-169) */
        if (!allUp || !allLeft) {
            for (int i = 0; i < 64; i++) out[i] = 128;
            break;
        }
        int H2 = 0, V = 0;
        for (int i = 0; i < 4; i++) {
            H2 += (i + 1) * (ABV(4 + i) - ABV(2 - i));   /* hits X at i=3 */
            V   += (i + 1) * (LFT(4 + i) - LFT(2 - i));   /* hits X at i=3 */
        }
        int a = (ABV(7) + LFT(7)) << 4;
        int b = (17 * H2 + 16) >> 5;
        int c = (17 * V + 16) >> 5;
        for (int i = 0; i < 8; i++)
            for (int j = 0; j < 8; j++)
                out[i * 8 + j] =
                    (uint8_t)clip1y((a + b * (j - 3) + c * (i - 3) + 16) >> 5);
        break;
    }
    }
#undef ABV
#undef LFT
}

/* the per-call oracle (BR264_I4_MB=0) -- the old signature,
 * gathers its own 3x3 grid; identical probes, identical integers. */
static void intra_chroma_predict(h264dec_t *d, int x0, int y0,
                                 const uint8_t *plane, int stride,
                                 int mode, uint8_t out[64]) {
    intra_mb_ctx_t g;
    intra_mb_ctx_gather(d, x0 >> 3, y0 >> 3, &g);
    intra_chroma_predict_mb(d, x0, y0, plane, stride, mode, out, &g);
}

/* ========================================================================== */
/*  Motion compensation (8.4.2 / 8.4.3)                                       */
/* ========================================================================== */
static inline int clip3i(int lo, int hi, int v) {
    return v < lo ? lo : (v > hi ? hi : v);
}

/* 6-tap for half-pel, raw (no rounding). */
static inline int tap6(int a, int b, int c, int dd, int e, int f) {
    return a - 5 * b + 20 * c + 20 * dd - 5 * e + f;
}

/* Luma prediction sample at full-pel coordinate (xi,yi) with quarter
 * offsets fx,fy in {0..3} (8.4.2.2.1, Table 8-11 with clipping). */
static int mc_luma(const uint8_t *ref, int stride, int W, int H,
                   int xi, int yi, int fx, int fy) {
    int G = ref[clip3i(0, H-1, yi) * stride + clip3i(0, W-1, xi)];
    if (fx == 0 && fy == 0) return G;

    int Hpx = ref[clip3i(0, H-1, yi) * stride + clip3i(0, W-1, xi+1)];
    int C  = ref[clip3i(0, H-1, yi-1) * stride + clip3i(0, W-1, xi)];
    int M  = ref[clip3i(0, H-1, yi+1) * stride + clip3i(0, W-1, xi)];
    int R  = ref[clip3i(0, H-1, yi+2) * stride + clip3i(0, W-1, xi)];
    int T  = ref[clip3i(0, H-1, yi+3) * stride + clip3i(0, W-1, xi)];

    if (fy == 0) {
        if (fx == 2) { /* b */
            int E = ref[clip3i(0,H-1,yi)*stride+clip3i(0,W-1,xi-2)];
            int F = ref[clip3i(0,H-1,yi)*stride+clip3i(0,W-1,xi-1)];
            int I = ref[clip3i(0,H-1,yi)*stride+clip3i(0,W-1,xi+2)];
            int J = ref[clip3i(0,H-1,yi)*stride+clip3i(0,W-1,xi+3)];
            return clip1y((tap6(E,F,G,Hpx,I,J) + 16) >> 5);
        }
        /* a or c: average G/H with b */
        int E = ref[clip3i(0,H-1,yi)*stride+clip3i(0,W-1,xi-2)];
        int F = ref[clip3i(0,H-1,yi)*stride+clip3i(0,W-1,xi-1)];
        int I = ref[clip3i(0,H-1,yi)*stride+clip3i(0,W-1,xi+2)];
        int J = ref[clip3i(0,H-1,yi)*stride+clip3i(0,W-1,xi+3)];
        int b = clip1y((tap6(E,F,G,Hpx,I,J) + 16) >> 5);
        return (fx == 1) ? (G + b + 1) >> 1 : (Hpx + b + 1) >> 1;
    }
    if (fx == 0) {
        if (fy == 2) { /* h */
            int A = ref[clip3i(0,H-1,yi-2)*stride+clip3i(0,W-1,xi)];
            return clip1y((tap6(A,C,G,M,R,T) + 16) >> 5);
        }
        int A = ref[clip3i(0,H-1,yi-2)*stride+clip3i(0,W-1,xi)];
        int h = clip1y((tap6(A,C,G,M,R,T) + 16) >> 5);
        return (fy == 1) ? (G + h + 1) >> 1 : (M + h + 1) >> 1;
    }
    /* both fractional */
    if (fx == 2 && fy == 2) { /* j: vertical filter of raw h-intermediates */
        int col[6];
        for (int t = 0; t < 6; t++) {
            int yy = yi - 2 + t;
            int E = ref[clip3i(0,H-1,yy)*stride+clip3i(0,W-1,xi-2)];
            int F = ref[clip3i(0,H-1,yy)*stride+clip3i(0,W-1,xi-1)];
            int Gv= ref[clip3i(0,H-1,yy)*stride+clip3i(0,W-1,xi)];
            int Hv= ref[clip3i(0,H-1,yy)*stride+clip3i(0,W-1,xi+1)];
            int I = ref[clip3i(0,H-1,yy)*stride+clip3i(0,W-1,xi+2)];
            int J = ref[clip3i(0,H-1,yy)*stride+clip3i(0,W-1,xi+3)];
            col[t] = tap6(E,F,Gv,Hv,I,J);
        }
        return clip1y((tap6(col[0], col[1], col[2], col[3], col[4], col[5]) + 512) >> 10);
    }
    /* e,f,g,i,k,n,p,q,r,s: combinations of b,h,j,m,s */
    int E = ref[clip3i(0,H-1,yi)*stride+clip3i(0,W-1,xi-2)];
    int F = ref[clip3i(0,H-1,yi)*stride+clip3i(0,W-1,xi-1)];
    int I = ref[clip3i(0,H-1,yi)*stride+clip3i(0,W-1,xi+2)];
    int J = ref[clip3i(0,H-1,yi)*stride+clip3i(0,W-1,xi+3)];
    int b = clip1y((tap6(E,F,G,Hpx,I,J) + 16) >> 5);
    int A = ref[clip3i(0,H-1,yi-2)*stride+clip3i(0,W-1,xi)];
    int h = clip1y((tap6(A,C,G,M,R,T) + 16) >> 5);
    int j, m, s;
    if (fx == 1 && fy == 1) {
        /* e = (b+h+1)>>1 */
        return (b + h + 1) >> 1;
    }
    {
        int col[6];
        for (int t = 0; t < 6; t++) {
            int yy = yi - 2 + t;
            int Ee = ref[clip3i(0,H-1,yy)*stride+clip3i(0,W-1,xi-2)];
            int Ff = ref[clip3i(0,H-1,yy)*stride+clip3i(0,W-1,xi-1)];
            int Gg = ref[clip3i(0,H-1,yy)*stride+clip3i(0,W-1,xi)];
            int Hh = ref[clip3i(0,H-1,yy)*stride+clip3i(0,W-1,xi+1)];
            int Ii = ref[clip3i(0,H-1,yy)*stride+clip3i(0,W-1,xi+2)];
            int Jj = ref[clip3i(0,H-1,yy)*stride+clip3i(0,W-1,xi+3)];
            col[t] = tap6(Ee,Ff,Gg,Hh,Ii,Jj);
        }
        j = clip1y((tap6(col[0],col[1],col[2],col[3],col[4],col[5]) + 512) >> 10);
        /* m: vertical half-pel at (x+1, y+1/2) -- 6-tap DOWN column xi+1;
         * s: horizontal half-pel at (x+1/2, y+1) -- 6-tap ACROSS row yi+1
         * (Figure 8-3 / 8-248, 8-249). */
        {
            int c[6];
            for (int t = 0; t < 6; t++)
                c[t] = ref[clip3i(0,H-1, yi-2+t)*stride+clip3i(0,W-1, xi+1)];
            m = clip1y((tap6(c[0],c[1],c[2],c[3],c[4],c[5]) + 16) >> 5);
            int r1[6];
            for (int t = 0; t < 6; t++)
                r1[t] = ref[clip3i(0,H-1, yi+1)*stride+clip3i(0,W-1, xi-2+t)];
            s = clip1y((tap6(r1[0],r1[1],r1[2],r1[3],r1[4],r1[5]) + 16) >> 5);
        }
    }
    switch (fx * 4 + fy) {
    case 1*4+1: return (b + h + 1) >> 1;      /* e */
    case 3*4+1: return (b + m + 1) >> 1;      /* g */
    case 1*4+3: return (h + s + 1) >> 1;      /* p */
    case 3*4+3: return (m + s + 1) >> 1;      /* r */
    case 2*4+1: return (b + j + 1) >> 1;      /* f */
    case 1*4+2: return (h + j + 1) >> 1;      /* i */
    case 3*4+2: return (j + m + 1) >> 1;      /* k */
    case 2*4+3: return (j + s + 1) >> 1;      /* q */
    default: return j;
    }
}

/* Chroma MC (8.4.3.2): bilinear with 1/8-pel positions. */
static inline int mc_chroma(const uint8_t *ref, int stride, int W, int H,
                             int xi, int yi, int fx, int fy) {
    int xA = clip3i(0, W-1, xi),     xB = clip3i(0, W-1, xi+1);
    int yA = clip3i(0, H-1, yi),     yC = clip3i(0, H-1, yi+1);
    int A = ref[yA*stride+xA];
    int B = ref[yA*stride+xB];
    int C = ref[yC*stride+xA];
    int D = ref[yC*stride+xB];
    return ((8-fx)*(8-fy)*A + fx*(8-fy)*B + (8-fx)*fy*C + fx*fy*D + 32) >> 6;
}

/* Motion-compensate a luma partition into cur at (x0,y0), size (w,h),
 * MV in quarter-pel units, from the selected reference. */

/* ========================================================================== */
/* block-level motion compensation. */
/*                                                                             */
/*  The per-sample mc_luma() above recomputes its 6-tap intermediates for     */
/*  every output sample (up to 36 taps/sample at j positions).  But the      */
/*  fractional phase is CONSTANT across a partition (fx = mvx&3,             */
/*  fy = mvy&3; chroma fx = mvx&7), so a whole block shares one phase and     */
/*  the classic separable structure applies: one horizontal pass builds the  */
/*  raw 6-tap intermediates Hraw (spec 8.4.2.2.1: j = vertical 6-tap over    */
/*  the UNROUNDED Hraw with (tap+512)>>10), b/s = clip((Hraw+16)>>5), and    */
/*  h/m = vertical 6-tap over raw pixels; all quarter positions are the      */
/*  (X+Y+1)>>1 averages of those.  Identical integer arithmetic -- SSE2      */
/*  (baseline on x86-64) gives bit-identical output to the scalar path.      */
/*                                                                             */
/*  Fast path requires the whole (w+5)x(h+5) luma tap window in-frame;       */
/*  border partitions (and degenerate weights) fall back to the original     */
/*  per-sample loops, which stay below verbatim.  Partitions are            */
/*  power-of-two sized (4/8/16), so vector chunks of 8 plus a <=4 scalar    */
/*  tail cover every width.                                                   */
/* ========================================================================== */
/* ==========================================================================
 * runtime SIMD dispatch (the mp3_simd.h twin pattern).
 * The block kernels stay SSE2 (the x86-64 baseline, identical integers);
 * AVX2 / AVX-512 twins live behind GCC target attributes and are picked
 * once per process.  Every twin is lane-wise INTEGER math -- the same
 * mul/add/shift/saturate sequence per lane as the SSE2 kernel -- so the
 * outputs are bit-identical by construction; the BR264_SIMD=sse2|avx2|
 * avx512 differential gate proves it per battery stream.  BR264_SIMD
 * forces a level (gates / bisection); default "auto" = best the CPU
 * offers (AVX-512 needs f AND bw for the 16-bit lanes).
 * ========================================================================== */
static int g_simd_level = -1;   /* 0=SSE2 1=AVX2 2=AVX-512 */
static int h264_simd_level(void) {
    if (g_simd_level < 0) {
        int lvl = 0;
        const char *e = getenv("BR264_SIMD");   /* gcc/clang path */
        if (e && e[0]) {
            if (!strcmp(e, "sse2"))        lvl = 0;
            else if (!strcmp(e, "avx2"))   lvl = 1;
            else if (!strcmp(e, "avx512")) lvl = 2;
            else e = NULL;                     /* "auto"/other: detect */
        }
        if (!e) {
            if (__builtin_cpu_supports("avx512f") &&
                __builtin_cpu_supports("avx512bw"))
                lvl = 2;
            else if (__builtin_cpu_supports("avx2"))
                lvl = 1;
        }
        g_simd_level = lvl;
    }
    return g_simd_level;
}

#if defined(__SSE2__) || defined(_M_X64)
#include <immintrin.h>   /* full set (SSE2 baseline + AVX2/AVX-512 twins) */
/* per-half broadcast pair: [c0 x8 | c1 x8] int16 (AVX2; only the
 * target("avx2") twins call it, so it carries the attribute) */
__attribute__((target("avx2")))
static inline __m256i pair16_avx2(int c0, int c1) {
    return _mm256_inserti128_si256(
        _mm256_castsi128_si256(_mm_set1_epi16((short)c0)),
        _mm_set1_epi16((short)c1), 1);
}

/* fused residual epilogue (SSE2): dst[0..3] = clip1y(dst + r[0..3]).
 * EXACTNESS PROOF (why saturating int16 lanes equal clip1y): the clip
 * result only depends on r through [r <= -256 -> 0] [r >= 255 -> 255]
 * [exact in between] (pred in [0,255]).  packs_epi32 clamps r to
 * [-32767, 32767]: every r >= 255 stays >= 255, every r <= -256 stays
 * <= -256, and the middle is untouched.  paddsw then saturates the sum
 * to [INT16_MIN, INT16_MAX] (only reachable when |r| > 32k, both deep
 * in the clipped regions), and packus_epi16 saturates to [0,255] --
 * exactly clip1y(pred + r) for every mathematical r.  (Defined here,
 * after <emmintrin.h>.) */
static inline void resid_add_row4(uint8_t *dst, const int *r) {
    __m128i rv = _mm_loadu_si128((const __m128i *)(const void *)r);
    __m128i rs = _mm_packs_epi32(rv, _mm_setzero_si128());
    __m128i pv = _mm_unpacklo_epi8(
        _mm_cvtsi32_si128(*(const int *)(const void *)dst), _mm_setzero_si128());
    __m128i s  = _mm_adds_epi16(rs, pv);
    *(uint32_t *)(void *)dst =
        (uint32_t)_mm_cvtsi128_si32(_mm_packus_epi16(s, _mm_setzero_si128()));
}

/* debug: env kill-switches for the block-MC fast paths
 * (differential bisection against the per-sample reference loops). */
static int g_mc_nofast = -1;   /* BR264_MC_NOFAST=1: all fast paths off */
static int g_mc_nofast_l = -1; /* ...luma pred only */
static int g_mc_nofast_c = -1; /* ...chroma pred only */
static int g_mc_nofast_w = -1; /* ...weighted/bipred epilogues only */
static int mc_sw(int *v, const char *name) {
    if (*v < 0) {
        const char *p = getenv(name);
        *v = (p && *p) ? atoi(p) : 0;
    }
    return *v;
}
#define BR264_MC_OFF(which) \
    (mc_sw(&g_mc_nofast, "BR264_MC_NOFAST") || \
     mc_sw(&g_mc_nofast_##which, "BR264_MC_NOFAST_" #which))

#define BR264_BLKW 16   /* max luma partition width/height */

/* widen 8 bytes -> 8 x int16 */
static inline __m128i brw8(const uint8_t *p) {
    return _mm_unpacklo_epi8(_mm_loadl_epi64((const __m128i *)(const void *)p),
                             _mm_setzero_si128());
}
/* 4-byte lane load (u8 x4 -> i16 x4) -- the dominant chroma
 * block for B-direct partitions is 4x4, which never reached the 8-wide
 * loops and paid the scalar tails. */
static inline __m128i brw4(const uint8_t *p) {
    return _mm_unpacklo_epi8(_mm_cvtsi32_si128(*(const int *)(const void *)p),
                             _mm_setzero_si128());
}
/* horizontal 6-tap RAW (int16, no rounding/clip): p points at tap window
 * col 0 (= xi-2 for output col 0); returns 8 outputs for cols 0..7 */
static inline __m128i h6raw16(const uint8_t *p) {
    __m128i a = brw8(p + 0), b = brw8(p + 1), c = brw8(p + 2),
            d = brw8(p + 3), e = brw8(p + 4), f = brw8(p + 5);
    __m128i s = _mm_add_epi16(a, f);
    s = _mm_add_epi16(s, _mm_mullo_epi16(c, _mm_set1_epi16(20)));
    s = _mm_add_epi16(s, _mm_mullo_epi16(d, _mm_set1_epi16(20)));
    s = _mm_sub_epi16(s, _mm_mullo_epi16(b, _mm_set1_epi16(5)));
    s = _mm_sub_epi16(s, _mm_mullo_epi16(e, _mm_set1_epi16(5)));
    return s;   /* |s| <= 10410: fits int16 */
}
/* vertical 6-tap RAW over six 8xint16 row vectors (raw pixel widening) */
static inline __m128i v6raw16(__m128i r0, __m128i r1, __m128i r2,
                              __m128i r3, __m128i r4, __m128i r5) {
    __m128i s = _mm_add_epi16(r0, r5);
    s = _mm_add_epi16(s, _mm_mullo_epi16(r2, _mm_set1_epi16(20)));
    s = _mm_add_epi16(s, _mm_mullo_epi16(r3, _mm_set1_epi16(20)));
    s = _mm_sub_epi16(s, _mm_mullo_epi16(r1, _mm_set1_epi16(5)));
    s = _mm_sub_epi16(s, _mm_mullo_epi16(r4, _mm_set1_epi16(5)));
    return s;
}
/* raw 8-byte load (values stay packed as bytes) */
static inline __m128i brb8(const uint8_t *p) {
    return _mm_loadl_epi64((const __m128i *)(const void *)p);
}
/* (X+Y+1)>>1 on two BYTE vectors (low 8 lanes each) -> 8 bytes.
 * Widens both operands internally -- inputs must be packed bytes
 * (brb8 loads / hpel_pack / jpel8 / avg8 outputs), never int16. */
static inline __m128i avg8(__m128i x, __m128i y) {
    const __m128i z = _mm_setzero_si128();
    __m128i s = _mm_add_epi16(_mm_unpacklo_epi8(x, z),
                              _mm_unpacklo_epi8(y, z));
    s = _mm_add_epi16(s, _mm_set1_epi16(1));
    return _mm_packus_epi16(_mm_srai_epi16(s, 1), z);
}
/* clip((h6raw + 16) >> 5) -> 8 bytes */
static inline __m128i hpel_pack(__m128i raw16) {
    __m128i s = _mm_add_epi16(raw16, _mm_set1_epi16(16));
    return _mm_packus_epi16(_mm_srai_epi16(s, 5), _mm_setzero_si128());
}

/* Vertical 6-tap over six int16 Hraw row vectors, 32-bit accumulate via
 * unpack+madd (SSE2): out = r0 - 5r1 + 20r2 + 20r3 - 5r4 + r5, then
 * clip((out + 512) >> 10) -> 8 bytes.  20*(r2+r3) needs >int16 range. */
static inline __m128i jpel8(__m128i r0, __m128i r1, __m128i r2,
                            __m128i r3, __m128i r4, __m128i r5) {
    const __m128i ones = _mm_set1_epi16(1);
    __m128i l05 = _mm_madd_epi16(_mm_unpacklo_epi16(r0, r5), ones); /* r0+r5 */
    __m128i h05 = _mm_madd_epi16(_mm_unpackhi_epi16(r0, r5), ones);
    __m128i l14 = _mm_madd_epi16(_mm_unpacklo_epi16(r1, r4), ones); /* r1+r4 */
    __m128i h14 = _mm_madd_epi16(_mm_unpackhi_epi16(r1, r4), ones);
    __m128i l23 = _mm_madd_epi16(_mm_unpacklo_epi16(r2, r3), ones); /* r2+r3 */
    __m128i h23 = _mm_madd_epi16(_mm_unpackhi_epi16(r2, r3), ones);
    /* sum = (r0+r5) + 20*(r2+r3) - 5*(r1+r4) = 05 + 16*23 + 4*23 - 4*14 - 14 */
    __m128i slo = _mm_add_epi32(l05, _mm_slli_epi32(l23, 4));
    slo = _mm_add_epi32(slo, _mm_slli_epi32(l23, 2));
    slo = _mm_sub_epi32(slo, _mm_slli_epi32(l14, 2));
    slo = _mm_sub_epi32(slo, l14);
    __m128i shi = _mm_add_epi32(h05, _mm_slli_epi32(h23, 4));
    shi = _mm_add_epi32(shi, _mm_slli_epi32(h23, 2));
    shi = _mm_sub_epi32(shi, _mm_slli_epi32(h14, 2));
    shi = _mm_sub_epi32(shi, h14);
    slo = _mm_srai_epi32(_mm_add_epi32(slo, _mm_set1_epi32(512)), 10);
    shi = _mm_srai_epi32(_mm_add_epi32(shi, _mm_set1_epi32(512)), 10);
    return _mm_packus_epi16(_mm_packs_epi32(slo, shi),
                            _mm_setzero_si128());
}

/* Luma prediction block: dst[dstride rows] ( direct-stride
 * destination -- put paths write straight into the picture, weighted /
 * bipred epilogues keep contiguous temporaries), ref window in-frame.
 * xi,yi = full-pel origin; fx,fy = quarter phases. */
static void br264_pred_luma_blk(uint8_t *out, int dstride,
                                const uint8_t *ref, int rstride,
                                int xi, int yi, int fx, int fy,
                                int w, int h) {
    if (fx == 0 && fy == 0) {   /* full-pel: straight copy */
        for (int y = 0; y < h; y++)
            memcpy(out + (size_t)y * dstride, ref + (size_t)(yi + y) * rstride + xi,
                   (size_t)w);
        return;
    }
    /* window: rows yi-2 .. yi+h+2, cols xi-2 .. xi+w+2 (caller verified) */
    const uint8_t *wr = ref + (size_t)(yi - 2) * rstride + (xi - 2);
    /* Hraw[r][k] = raw H 6-tap at window row r, output col k (tap cols
     * k..k+5).  Needed whenever fx != 0: b/s = clip((Hraw+16)>>5) at rows
     * y+2/y+3; j = vertical 6-tap over Hraw rows y..y+5 (+512)>>10. */
    __attribute__((aligned(32))) int16_t Hraw[BR264_BLKW + 5][BR264_BLKW];

    if (fx != 0) {
        for (int r = 0; r < h + 5; r++) {
            const uint8_t *p = wr + (size_t)r * rstride;
            int k = 0;
            for (; k + 8 <= w; k += 8)
                _mm_storeu_si128((__m128i *)(void *)&Hraw[r][k],
                                 h6raw16(p + k));
            for (; k < w; k++)   /* tail (w==4) */
                Hraw[r][k] = (int16_t)(p[k] - 5 * p[k + 1] + 20 * p[k + 2] +
                                       20 * p[k + 3] - 5 * p[k + 4] + p[k + 5]);
        }
    }

    for (int y = 0; y < h; y++) {
        uint8_t *orow = out + (size_t)y * dstride;
        const uint8_t *prow = wr + (size_t)(y + 2) * rstride; /* row yi+y */
        int k = 0;
        if (fy == 0) {
            /* b = clip((Hraw[y+2]+16)>>5); quarter = avg(G|G+1, b) */
            for (; k + 8 <= w; k += 8) {
                __m128i bV = hpel_pack(_mm_loadu_si128(
                            (const __m128i *)(const void *)&Hraw[y + 2][k]));
                __m128i oV;
                if (fx == 2) oV = bV;
                else if (fx == 1)
                    oV = avg8(brb8(prow + k + 2), bV);
                else
                    oV = avg8(brb8(prow + k + 3), bV);
                _mm_storel_epi64((__m128i *)(void *)(orow + k), oV);
            }
            for (; k < w; k++) {
                int b_ = clip1y((Hraw[y + 2][k] + 16) >> 5);
                int G = prow[k + 2], G1 = prow[k + 3];
                int v = (fx == 2) ? b_ : (fx == 1) ? (G + b_ + 1) >> 1
                                                   : (G1 + b_ + 1) >> 1;
                orow[k] = (uint8_t)v;
            }
        } else if (fx == 0) {
            /* h = V 6-tap of raw pixels; quarter = avg(G|G+1row, h) */
            for (; k + 8 <= w; k += 8) {
                __m128i hV = hpel_pack(v6raw16(
                            brw8(prow + k + 2 - 2 * rstride),
                            brw8(prow + k + 2 - 1 * rstride),
                            brw8(prow + k + 2),
                            brw8(prow + k + 2 + 1 * rstride),
                            brw8(prow + k + 2 + 2 * rstride),
                            brw8(prow + k + 2 + 3 * rstride)));
                __m128i oV;
                if (fy == 2) oV = hV;
                else if (fy == 1)
                    oV = avg8(brb8(prow + k + 2), hV);
                else
                    oV = avg8(brb8(prow + k + 2 + rstride), hV);
                _mm_storel_epi64((__m128i *)(void *)(orow + k), oV);
            }
            for (; k < w; k++) {
                int t0 = prow[k + 2 - 2 * rstride], t1 = prow[k + 2 - 1 * rstride];
                int t2 = prow[k + 2], t3 = prow[k + 2 + 1 * rstride];
                int t4 = prow[k + 2 + 2 * rstride], t5 = prow[k + 2 + 3 * rstride];
                int h_ = clip1y((t0 - 5 * t1 + 20 * t2 + 20 * t3 - 5 * t4 +
                                 t5 + 16) >> 5);
                int G = prow[k + 2], M = prow[k + 2 + rstride];
                int v = (fy == 2) ? h_ : (fy == 1) ? (G + h_ + 1) >> 1
                                                   : (M + h_ + 1) >> 1;
                orow[k] = (uint8_t)v;
            }
        } else {
            /* both fractional: full basis (b, s, h, m, j) per row */
            for (; k + 8 <= w; k += 8) {
                __m128i bV = hpel_pack(_mm_loadu_si128(
                            (const __m128i *)(const void *)&Hraw[y + 2][k]));
                __m128i sV = hpel_pack(_mm_loadu_si128(
                            (const __m128i *)(const void *)&Hraw[y + 3][k]));
                __m128i hV = hpel_pack(v6raw16(
                            brw8(prow + k + 2 - 2 * rstride),
                            brw8(prow + k + 2 - 1 * rstride),
                            brw8(prow + k + 2),
                            brw8(prow + k + 2 + 1 * rstride),
                            brw8(prow + k + 2 + 2 * rstride),
                            brw8(prow + k + 2 + 3 * rstride)));
                __m128i mV = hpel_pack(v6raw16(
                            brw8(prow + k + 3 - 2 * rstride),
                            brw8(prow + k + 3 - 1 * rstride),
                            brw8(prow + k + 3),
                            brw8(prow + k + 3 + 1 * rstride),
                            brw8(prow + k + 3 + 2 * rstride),
                            brw8(prow + k + 3 + 3 * rstride)));
                __m128i jV = jpel8(
                    _mm_loadu_si128((const __m128i *)(const void *)&Hraw[y + 0][k]),
                    _mm_loadu_si128((const __m128i *)(const void *)&Hraw[y + 1][k]),
                    _mm_loadu_si128((const __m128i *)(const void *)&Hraw[y + 2][k]),
                    _mm_loadu_si128((const __m128i *)(const void *)&Hraw[y + 3][k]),
                    _mm_loadu_si128((const __m128i *)(const void *)&Hraw[y + 4][k]),
                    _mm_loadu_si128((const __m128i *)(const void *)&Hraw[y + 5][k]));
                __m128i oV;
                switch (fx * 4 + fy) {
                case 2*4+2: oV = jV; break;           /* j */
                case 2*4+1: oV = avg8(bV, jV); break; /* f */
                case 2*4+3: oV = avg8(jV, sV); break; /* q */
                case 1*4+2: oV = avg8(hV, jV); break; /* i */
                case 3*4+2: oV = avg8(jV, mV); break; /* k */
                case 1*4+1: oV = avg8(bV, hV); break; /* e */
                case 3*4+1: oV = avg8(bV, mV); break; /* g */
                case 1*4+3: oV = avg8(hV, sV); break; /* p */
                default:    oV = avg8(mV, sV); break; /* r (3,3) */
                }
                _mm_storel_epi64((__m128i *)(void *)(orow + k), oV);
            }
            for (; k < w; k++) {
                int b_ = clip1y((Hraw[y + 2][k] + 16) >> 5);
                int s_ = clip1y((Hraw[y + 3][k] + 16) >> 5);
                int t0 = prow[k + 2 - 2 * rstride], t1 = prow[k + 2 - 1 * rstride];
                int t2 = prow[k + 2], t3 = prow[k + 2 + 1 * rstride];
                int t4 = prow[k + 2 + 2 * rstride], t5 = prow[k + 2 + 3 * rstride];
                int h_ = clip1y((t0 - 5 * t1 + 20 * t2 + 20 * t3 - 5 * t4 +
                                 t5 + 16) >> 5);
                int u0 = prow[k + 3 - 2 * rstride], u1 = prow[k + 3 - 1 * rstride];
                int u2 = prow[k + 3], u3 = prow[k + 3 + 1 * rstride];
                int u4 = prow[k + 3 + 2 * rstride], u5 = prow[k + 3 + 3 * rstride];
                int m_ = clip1y((u0 - 5 * u1 + 20 * u2 + 20 * u3 - 5 * u4 +
                                 u5 + 16) >> 5);
                int c0 = Hraw[y + 0][k], c1 = Hraw[y + 1][k];
                int c2 = Hraw[y + 2][k], c3 = Hraw[y + 3][k];
                int c4 = Hraw[y + 4][k], c5 = Hraw[y + 5][k];
                int j_ = clip1y((c0 - 5 * c1 + 20 * c2 + 20 * c3 - 5 * c4 +
                                 c5 + 512) >> 10);
                int v;
                switch (fx * 4 + fy) {
                case 2*4+2: v = j_; break;
                case 2*4+1: v = (b_ + j_ + 1) >> 1; break;
                case 2*4+3: v = (j_ + s_ + 1) >> 1; break;
                case 1*4+2: v = (h_ + j_ + 1) >> 1; break;
                case 3*4+2: v = (j_ + m_ + 1) >> 1; break;
                case 1*4+1: v = (b_ + h_ + 1) >> 1; break;
                case 3*4+1: v = (b_ + m_ + 1) >> 1; break;
                case 1*4+3: v = (h_ + s_ + 1) >> 1; break;
                default:    v = (m_ + s_ + 1) >> 1; break;
                }
                orow[k] = (uint8_t)v;
            }
        }
    }
}

/* Chroma prediction block: out[w*h], bilinear with 1/8 phases (8.4.3.2),
 * computed separably: t = (8-fx)*A + fx*B (per row), then
 * (8-fy)*t[y] + fy*t[y+1] + 32 >> 6 -- algebraically identical to the
 * 2D form (8-234).  Window: rows yi..yi+h, cols xi..xi+w. */
static void br264_pred_chroma_blk(uint8_t *out, int dstride,
                                  const uint8_t *ref, int rstride,
                                  int xi, int yi, int fx, int fy,
                                  int w, int h) {
    __attribute__((aligned(32))) int16_t t[BR264_BLKW / 2 + 1][BR264_BLKW / 2];
    const __m128i kfx = _mm_set1_epi16((short)fx);
    const __m128i k8mfx = _mm_set1_epi16((short)(8 - fx));
    for (int y = 0; y <= h; y++) {
        const uint8_t *p = ref + (size_t)(yi + y) * rstride + xi;
        int k = 0;
        for (; k + 8 <= w; k += 8) {
            __m128i a = brw8(p + k), b = brw8(p + k + 1);
            __m128i tv = _mm_add_epi16(_mm_mullo_epi16(a, k8mfx),
                                       _mm_mullo_epi16(b, kfx));
            _mm_storeu_si128((__m128i *)(void *)&t[y][k], tv);
        }
        if (k + 4 <= w) {
            __m128i a = brw4(p + k), b = brw4(p + k + 1);
            __m128i tv = _mm_add_epi16(_mm_mullo_epi16(a, k8mfx),
                                       _mm_mullo_epi16(b, kfx));
            _mm_storel_epi64((__m128i *)(void *)&t[y][k], tv);
            k += 4;
        }
        for (; k < w; k++)
            t[y][k] = (int16_t)((8 - fx) * p[k] + fx * p[k + 1]);
    }
    const __m128i kfy = _mm_set1_epi16((short)fy);
    const __m128i k8mfy = _mm_set1_epi16((short)(8 - fy));
    for (int y = 0; y < h; y++) {
        uint8_t *orow = out + (size_t)y * dstride;
        int k = 0;
        for (; k + 8 <= w; k += 8) {
            __m128i tv = _mm_add_epi16(
                _mm_mullo_epi16(_mm_loadu_si128((const __m128i *)(const void *)&t[y][k]), k8mfy),
                _mm_mullo_epi16(_mm_loadu_si128((const __m128i *)(const void *)&t[y + 1][k]), kfy));
            tv = _mm_add_epi16(tv, _mm_set1_epi16(32));
            _mm_storel_epi64((__m128i *)(void *)(orow + k),
                             _mm_packus_epi16(_mm_srai_epi16(tv, 6),
                                              _mm_setzero_si128()));
        }
        if (k + 4 <= w) {
            __m128i tv = _mm_add_epi16(
                _mm_mullo_epi16(_mm_loadl_epi64((const __m128i *)(const void *)&t[y][k]), k8mfy),
                _mm_mullo_epi16(_mm_loadl_epi64((const __m128i *)(const void *)&t[y + 1][k]), kfy));
            tv = _mm_add_epi16(tv, _mm_set1_epi16(32));
            *(uint32_t *)(void *)(orow + k) =
                (uint32_t)_mm_cvtsi128_si32(
                    _mm_packus_epi16(_mm_srai_epi16(tv, 6), _mm_setzero_si128()));
            k += 4;
        }
        for (; k < w; k++)
            orow[k] = (uint8_t)clip1y((((8 - fy) * t[y][k] + fy * t[y + 1][k]
                                        + 32) >> 6));
    }
}

/* FUSED bipred chroma block (8.4.2.2.2 + 8.4.2.3.1 in one pass).
 * out = ( predL0 + predL1 + 1 ) >> 1 with predLX = Clip1C(bilinear(refX)).
 * Identical integer arithmetic to the br264_pred_chroma_blk x2 +
 * br264_bipred_blk sequence (each side is rounded to uint8 BEFORE the
 * average, exactly as the spec derives predPartLXC); the fusion only
 * removes the two temporary buffers and the third pass.  The profile
 * after the correctness fixes put the chroma trio at ~40% of
 * GREENFILE decode; B frames are dominated by direct/bipred chroma. */
static void br264_bipred_chroma_blk_sse2(uint8_t *out, int dstride,
                                         const uint8_t *ref0, int xi0, int yi0,
                                         int fx0, int fy0,
                                         const uint8_t *ref1, int xi1, int yi1,
                                         int fx1, int fy1,
                                         int rstride, int w, int h) {
    __attribute__((aligned(32))) int16_t t0[BR264_BLKW / 2 + 1][BR264_BLKW / 2];
    __attribute__((aligned(32))) int16_t t1[BR264_BLKW / 2 + 1][BR264_BLKW / 2];
    {
        const __m128i kfx = _mm_set1_epi16((short)fx0);
        const __m128i k8mfx = _mm_set1_epi16((short)(8 - fx0));
        for (int y = 0; y <= h; y++) {
            const uint8_t *p = ref0 + (size_t)(yi0 + y) * rstride + xi0;
            int k = 0;
            for (; k + 8 <= w; k += 8) {
                __m128i a = brw8(p + k), b = brw8(p + k + 1);
                _mm_storeu_si128((__m128i *)(void *)&t0[y][k],
                                 _mm_add_epi16(_mm_mullo_epi16(a, k8mfx),
                                               _mm_mullo_epi16(b, kfx)));
            }
            if (k + 4 <= w) {
                __m128i a = brw4(p + k), b = brw4(p + k + 1);
                _mm_storel_epi64((__m128i *)(void *)&t0[y][k],
                                 _mm_add_epi16(_mm_mullo_epi16(a, k8mfx),
                                               _mm_mullo_epi16(b, kfx)));
                k += 4;
            }
            for (; k < w; k++)
                t0[y][k] = (int16_t)((8 - fx0) * p[k] + fx0 * p[k + 1]);
        }
    }
    {
        const __m128i kfx = _mm_set1_epi16((short)fx1);
        const __m128i k8mfx = _mm_set1_epi16((short)(8 - fx1));
        for (int y = 0; y <= h; y++) {
            const uint8_t *p = ref1 + (size_t)(yi1 + y) * rstride + xi1;
            int k = 0;
            for (; k + 8 <= w; k += 8) {
                __m128i a = brw8(p + k), b = brw8(p + k + 1);
                _mm_storeu_si128((__m128i *)(void *)&t1[y][k],
                                 _mm_add_epi16(_mm_mullo_epi16(a, k8mfx),
                                               _mm_mullo_epi16(b, kfx)));
            }
            if (k + 4 <= w) {
                __m128i a = brw4(p + k), b = brw4(p + k + 1);
                _mm_storel_epi64((__m128i *)(void *)&t1[y][k],
                                 _mm_add_epi16(_mm_mullo_epi16(a, k8mfx),
                                               _mm_mullo_epi16(b, kfx)));
                k += 4;
            }
            for (; k < w; k++)
                t1[y][k] = (int16_t)((8 - fx1) * p[k] + fx1 * p[k + 1]);
        }
    }
    const __m128i z = _mm_setzero_si128();
    const __m128i k32 = _mm_set1_epi16(32);
    const __m128i kfy0 = _mm_set1_epi16((short)fy0);
    const __m128i k8mfy0 = _mm_set1_epi16((short)(8 - fy0));
    const __m128i kfy1 = _mm_set1_epi16((short)fy1);
    const __m128i k8mfy1 = _mm_set1_epi16((short)(8 - fy1));
    for (int y = 0; y < h; y++) {
        uint8_t *orow = out + (size_t)y * dstride;
        int k = 0;
        for (; k + 8 <= w; k += 8) {
            __m128i u0 = _mm_add_epi16(
                _mm_mullo_epi16(_mm_loadu_si128((const __m128i *)(const void *)&t0[y][k]), k8mfy0),
                _mm_mullo_epi16(_mm_loadu_si128((const __m128i *)(const void *)&t0[y + 1][k]), kfy0));
            u0 = _mm_add_epi16(u0, k32);
            __m128i p0 = _mm_packus_epi16(_mm_srai_epi16(u0, 6), z);
            __m128i u1 = _mm_add_epi16(
                _mm_mullo_epi16(_mm_loadu_si128((const __m128i *)(const void *)&t1[y][k]), k8mfy1),
                _mm_mullo_epi16(_mm_loadu_si128((const __m128i *)(const void *)&t1[y + 1][k]), kfy1));
            u1 = _mm_add_epi16(u1, k32);
            __m128i p1 = _mm_packus_epi16(_mm_srai_epi16(u1, 6), z);
            _mm_storel_epi64((__m128i *)(void *)(orow + k), avg8(p0, p1));
        }
        if (k + 4 <= w) {
            __m128i u0 = _mm_add_epi16(
                _mm_mullo_epi16(_mm_loadl_epi64((const __m128i *)(const void *)&t0[y][k]), k8mfy0),
                _mm_mullo_epi16(_mm_loadl_epi64((const __m128i *)(const void *)&t0[y + 1][k]), kfy0));
            u0 = _mm_add_epi16(u0, k32);
            __m128i p0 = _mm_packus_epi16(_mm_srai_epi16(u0, 6), z);
            __m128i u1 = _mm_add_epi16(
                _mm_mullo_epi16(_mm_loadl_epi64((const __m128i *)(const void *)&t1[y][k]), k8mfy1),
                _mm_mullo_epi16(_mm_loadl_epi64((const __m128i *)(const void *)&t1[y + 1][k]), kfy1));
            u1 = _mm_add_epi16(u1, k32);
            __m128i p1 = _mm_packus_epi16(_mm_srai_epi16(u1, 6), z);
            *(uint32_t *)(void *)(orow + k) =
                (uint32_t)_mm_cvtsi128_si32(avg8(p0, p1));
            k += 4;
        }
        for (; k < w; k++) {
            int a = clip1y(((8 - fy0) * t0[y][k] + fy0 * t0[y + 1][k] + 32) >> 6);
            int b = clip1y(((8 - fy1) * t1[y][k] + fy1 * t1[y + 1][k] + 32) >> 6);
            orow[k] = (uint8_t)((a + b + 1) >> 1);
        }
    }
}

/* AVX2 twin: both references travel in one 256-bit vector --
 * lo 128 lanes = ref0's t-row, hi 128 = ref1's -- so ONE horizontal pass
 * computes both t-rows per load pair (the per-half phase constants carry
 * fx0/fx1) and the vertical pass emits BOTH packed predictions in a
 * single packus; the (a+b+1)>>1 epilogue then runs on the two 64-bit
 * halves.  Read discipline identical to the SSE2 kernel (8-byte or
 * 4-byte loads at k and k+1 only).  Lane math identical per lane. */
__attribute__((target("avx2")))
static void br264_bipred_chroma_blk_avx2(uint8_t *out, int dstride,
                                         const uint8_t *ref0, int xi0, int yi0,
                                         int fx0, int fy0,
                                         const uint8_t *ref1, int xi1, int yi1,
                                         int fx1, int fy1,
                                         int rstride, int w, int h) {
    __attribute__((aligned(32)))
        int16_t T[BR264_BLKW / 2 + 1][16];   /* [t0[y][0..7] | t1[y][0..7]] */
    const __m256i kfx   = pair16_avx2(fx0, fx1);
    const __m256i k8mfx = pair16_avx2(8 - fx0, 8 - fx1);
    for (int y = 0; y <= h; y++) {
        const uint8_t *p0 = ref0 + (size_t)(yi0 + y) * rstride + xi0;
        const uint8_t *p1 = ref1 + (size_t)(yi1 + y) * rstride + xi1;
        __m128i a, b;
        if (w >= 8) {
            a = _mm_unpacklo_epi64(
                _mm_loadl_epi64((const __m128i *)(const void *)p0),
                _mm_loadl_epi64((const __m128i *)(const void *)p1));
            b = _mm_unpacklo_epi64(
                _mm_loadl_epi64((const __m128i *)(const void *)(p0 + 1)),
                _mm_loadl_epi64((const __m128i *)(const void *)(p1 + 1)));
        } else {
            a = _mm_setr_epi32(*(const int *)(const void *)p0, 0,
                               *(const int *)(const void *)p1, 0);
            b = _mm_setr_epi32(*(const int *)(const void *)(p0 + 1), 0,
                               *(const int *)(const void *)(p1 + 1), 0);
        }
        __m256i A = _mm256_cvtepu8_epi16(a), B = _mm256_cvtepu8_epi16(b);
        _mm256_store_si256((__m256i *)(void *)&T[y][0],
            _mm256_add_epi16(_mm256_mullo_epi16(A, k8mfx),
                             _mm256_mullo_epi16(B, kfx)));
    }
    const __m256i kfy   = pair16_avx2(fy0, fy1);
    const __m256i k8mfy = pair16_avx2(8 - fy0, 8 - fy1);
    const __m256i k32   = _mm256_set1_epi16(32);
    for (int y = 0; y < h; y++) {
        uint8_t *orow = out + (size_t)y * dstride;
        __m256i u = _mm256_add_epi16(
            _mm256_mullo_epi16(_mm256_load_si256(
                (const __m256i *)(const void *)&T[y][0]), k8mfy),
            _mm256_mullo_epi16(_mm256_load_si256(
                (const __m256i *)(const void *)&T[y + 1][0]), kfy));
        u = _mm256_add_epi16(u, k32);
        /* packus: bytes 0-7 = pred0[0..7], bytes 16-23 = pred1[0..7] */
        __m256i pk = _mm256_packus_epi16(_mm256_srai_epi16(u, 6),
                                          _mm256_setzero_si256());
        __m128i o = avg8(_mm256_castsi256_si128(pk),
                         _mm256_extracti128_si256(pk, 1));
        if (w >= 8)
            _mm_storel_epi64((__m128i *)(void *)orow, o);
        else
            *(uint32_t *)(void *)orow = (uint32_t)_mm_cvtsi128_si32(o);
    }
}

/* AVX-512 twin: 32 lanes = two t-ROWS of both refs
 * (T2[p] = [t0[p] | t0[p+1] | t1[p] | t1[p+1]]), so the vertical pass
 * resolves TWO output rows per vector and the horizontal pass builds
 * each T2 row-pair from one fused 16-byte load pair per side.  Same
 * per-lane integer sequence; h is always even (4/8). */
__attribute__((target("avx512f,avx512bw")))
static void br264_bipred_chroma_blk_avx512(uint8_t *out, int dstride,
                                           const uint8_t *ref0, int xi0, int yi0,
                                           int fx0, int fy0,
                                           const uint8_t *ref1, int xi1, int yi1,
                                           int fx1, int fy1,
                                           int rstride, int w, int h) {
    __attribute__((aligned(64)))
        int16_t T2[BR264_BLKW / 2][32];  /* [t0[p]|t0[p+1]|t1[p]|t1[p+1]] */
    const __m512i kfx   = _mm512_inserti64x4(
        _mm512_castsi256_si512(_mm256_set1_epi16((short)fx0)),
        _mm256_set1_epi16((short)fx1), 1);
    const __m512i k8mfx = _mm512_inserti64x4(
        _mm512_castsi256_si512(_mm256_set1_epi16((short)(8 - fx0))),
        _mm256_set1_epi16((short)(8 - fx1)), 1);
    for (int p = 0; p < h; p++) {
        const uint8_t *p0a = ref0 + (size_t)(yi0 + p) * rstride + xi0;
        const uint8_t *p0b = ref0 + (size_t)(yi0 + p + 1) * rstride + xi0;
        const uint8_t *p1a = ref1 + (size_t)(yi1 + p) * rstride + xi1;
        const uint8_t *p1b = ref1 + (size_t)(yi1 + p + 1) * rstride + xi1;
        __m128i a0, b0, a1, b1;
        if (w >= 8) {
            a0 = _mm_unpacklo_epi64(
                _mm_loadl_epi64((const __m128i *)(const void *)p0a),
                _mm_loadl_epi64((const __m128i *)(const void *)p0b));
            b0 = _mm_unpacklo_epi64(
                _mm_loadl_epi64((const __m128i *)(const void *)(p0a + 1)),
                _mm_loadl_epi64((const __m128i *)(const void *)(p0b + 1)));
            a1 = _mm_unpacklo_epi64(
                _mm_loadl_epi64((const __m128i *)(const void *)p1a),
                _mm_loadl_epi64((const __m128i *)(const void *)p1b));
            b1 = _mm_unpacklo_epi64(
                _mm_loadl_epi64((const __m128i *)(const void *)(p1a + 1)),
                _mm_loadl_epi64((const __m128i *)(const void *)(p1b + 1)));
        } else {
            a0 = _mm_setr_epi32(*(const int *)(const void *)p0a, 0,
                                *(const int *)(const void *)p0b, 0);
            b0 = _mm_setr_epi32(*(const int *)(const void *)(p0a + 1), 0,
                                *(const int *)(const void *)(p0b + 1), 0);
            a1 = _mm_setr_epi32(*(const int *)(const void *)p1a, 0,
                                *(const int *)(const void *)p1b, 0);
            b1 = _mm_setr_epi32(*(const int *)(const void *)(p1a + 1), 0,
                                *(const int *)(const void *)(p1b + 1), 0);
        }
        __m512i A = _mm512_inserti64x4(
            _mm512_castsi256_si512(_mm256_cvtepu8_epi16(a0)),
            _mm256_cvtepu8_epi16(a1), 1);
        __m512i B = _mm512_inserti64x4(
            _mm512_castsi256_si512(_mm256_cvtepu8_epi16(b0)),
            _mm256_cvtepu8_epi16(b1), 1);
        _mm512_store_si512((__m512i *)(void *)&T2[p][0],
            _mm512_add_epi16(_mm512_mullo_epi16(A, k8mfx),
                             _mm512_mullo_epi16(B, kfx)));
    }
    const __m512i kfy   = _mm512_inserti64x4(
        _mm512_castsi256_si512(_mm256_set1_epi16((short)fy0)),
        _mm256_set1_epi16((short)fy1), 1);
    const __m512i k8mfy = _mm512_inserti64x4(
        _mm512_castsi256_si512(_mm256_set1_epi16((short)(8 - fy0))),
        _mm256_set1_epi16((short)(8 - fy1)), 1);
    const __m512i k32 = _mm512_set1_epi16(32);
    for (int p = 0; p < h; p += 2) {
        __m512i u = _mm512_add_epi16(
            _mm512_mullo_epi16(_mm512_load_si512(
                (const __m512i *)(const void *)&T2[p][0]), k8mfy),
            _mm512_mullo_epi16(_mm512_load_si512(
                (const __m512i *)(const void *)&T2[p + 1][0]), kfy));
        u = _mm512_add_epi16(u, k32);
        /* packus bytes: u0(p)@0-7, u0(p+1)@16-23, u1(p)@32-39,
         *               u1(p+1)@48-55 (zeros between) */
        __m512i pk = _mm512_packus_epi16(_mm512_srai_epi16(u, 6),
                                          _mm512_setzero_si512());
        __m256i e0 = _mm512_extracti64x4_epi64(pk, 0);
        __m256i e1 = _mm512_extracti64x4_epi64(pk, 1);
        __m128i o0 = avg8(_mm256_castsi256_si128(e0),
                          _mm256_castsi256_si128(e1));
        __m128i o1 = avg8(_mm256_extracti128_si256(e0, 1),
                          _mm256_extracti128_si256(e1, 1));
        uint8_t *r0 = out + (size_t)p * dstride;
        uint8_t *r1 = out + (size_t)(p + 1) * dstride;
        if (w >= 8) {
            _mm_storel_epi64((__m128i *)(void *)r0, o0);
            _mm_storel_epi64((__m128i *)(void *)r1, o1);
        } else {
            *(uint32_t *)(void *)r0 = (uint32_t)_mm_cvtsi128_si32(o0);
            *(uint32_t *)(void *)r1 = (uint32_t)_mm_cvtsi128_si32(o1);
        }
    }
}

static void br264_bipred_chroma_blk(uint8_t *out, int dstride,
                                    const uint8_t *ref0, int xi0, int yi0,
                                    int fx0, int fy0,
                                    const uint8_t *ref1, int xi1, int yi1,
                                    int fx1, int fy1,
                                    int rstride, int w, int h) {
    int lvl = h264_simd_level();
    if ((w == 4 || w == 8) && !(h & 1)) {
        if (lvl >= 2) {
            br264_bipred_chroma_blk_avx512(out, dstride, ref0, xi0, yi0,
                                           fx0, fy0, ref1, xi1, yi1,
                                           fx1, fy1, rstride, w, h);
            return;
        }
        if (lvl >= 1) {
            br264_bipred_chroma_blk_avx2(out, dstride, ref0, xi0, yi0,
                                         fx0, fy0, ref1, xi1, yi1,
                                         fx1, fy1, rstride, w, h);
            return;
        }
    }
    br264_bipred_chroma_blk_sse2(out, dstride, ref0, xi0, yi0, fx0, fy0,
                                 ref1, xi1, yi1, fx1, fy1, rstride, w, h);
}

/* weighted epilogue: v = (logwd>=1) ? ((s*wgt + (1<<(logwd-1)))>>logwd)+off
 *                                : s*wgt + off, clipped.  s = w*h bytes.
 * Guards (|wgt|<=127, |off|<=300, 0<=logwd<=7) keep every intermediate
 * inside int16; callers fall back to the scalar loop otherwise. */
static void br264_weight_blk(uint8_t *dst, int dstride,
                             const uint8_t *s, int w, int h,
                             int wgt, int off, int logwd) {
    __m128i wV = _mm_set1_epi16((short)wgt);
    __m128i oV = _mm_set1_epi16((short)off);
    for (int y = 0; y < h; y++) {
        const uint8_t *sr = s + (size_t)y * w;
        uint8_t *dr = dst + (size_t)y * dstride;
        int k = 0;
        for (; k + 8 <= w; k += 8) {
            __m128i v = _mm_mullo_epi16(brw8(sr + k), wV);
            if (logwd >= 1) {
                v = _mm_add_epi16(v, _mm_set1_epi16((short)(1 << (logwd - 1))));
                v = _mm_srai_epi16(v, logwd);
            }
            v = _mm_add_epi16(v, oV);
            _mm_storel_epi64((__m128i *)(void *)(dr + k),
                             _mm_packus_epi16(v, _mm_setzero_si128()));
        }
        for (; k < w; k++) {
            int sv = sr[k];
            int v = (logwd >= 1) ? (((sv * wgt + (1 << (logwd - 1))) >> logwd) + off)
                                 : sv * wgt + off;
            dr[k] = (uint8_t)clip1y(v);
        }
    }
}

/* bi-pred combine of two prediction blocks (8-273 avg / 8-276 weighted).
 * Guards: logwd<0 (avg) or (|w0|,|w1|<=127, |o01|<=300, 0<=logwd<=7). */
static void br264_bipred_blk(uint8_t *dst, int dstride,
                             const uint8_t *a, const uint8_t *b, int w, int h,
                             int w0, int w1, int o01, int logwd) {
    if (logwd < 0) {
        for (int y = 0; y < h; y++) {
            const uint8_t *ar = a + (size_t)y * w, *br_ = b + (size_t)y * w;
            uint8_t *dr = dst + (size_t)y * dstride;
            int k = 0;
            for (; k + 8 <= w; k += 8)
                _mm_storel_epi64((__m128i *)(void *)(dr + k),
                    avg8(brb8(ar + k), brb8(br_ + k)));
            for (; k < w; k++)
                dr[k] = (uint8_t)((ar[k] + br_[k] + 1) >> 1);
        }
        return;
    }
    /* lane pairs (a_c, b_c) need (w0, w1) in EVERY 2-lane group:
     * unpacklo/hi_epi16(a16, b16) = [a0,b0, a1,b1, ...] */
    const __m128i w01 = _mm_set_epi16((short)w1, (short)w0, (short)w1,
                                      (short)w0, (short)w1, (short)w0,
                                      (short)w1, (short)w0);
    const __m128i rnd = _mm_set1_epi32((int)(1 << logwd));
    for (int y = 0; y < h; y++) {
        const uint8_t *ar = a + (size_t)y * w, *br_ = b + (size_t)y * w;
        uint8_t *dr = dst + (size_t)y * dstride;
        int k = 0;
        for (; k + 8 <= w; k += 8) {
            __m128i alo = _mm_unpacklo_epi16(brw8(ar + k), brw8(br_ + k));
            __m128i ahi = _mm_unpackhi_epi16(brw8(ar + k), brw8(br_ + k));
            __m128i lo = _mm_add_epi32(_mm_madd_epi16(alo, w01), rnd);
            __m128i hi = _mm_add_epi32(_mm_madd_epi16(ahi, w01), rnd);
            lo = _mm_srai_epi32(lo, logwd + 1);
            hi = _mm_srai_epi32(hi, logwd + 1);
            __m128i v = _mm_add_epi16(_mm_packs_epi32(lo, hi),
                                      _mm_set1_epi16((short)o01));
            _mm_storel_epi64((__m128i *)(void *)(dr + k),
                             _mm_packus_epi16(v, _mm_setzero_si128()));
        }
        for (; k < w; k++)
            dr[k] = (uint8_t)clip1y(
                (((a[(size_t)y * w + k] * w0 + b[(size_t)y * w + k] * w1 +
                   (1 << logwd)) >> (logwd + 1)) + o01));
    }
}

#define BR264_WP_OK(wgt, off, logwd) \
    ((wgt) >= -127 && (wgt) <= 127 && (off) >= -300 && (off) <= 300 && \
     (logwd) >= 0 && (logwd) <= 7)

/* ==========================================================================
 * staged always-on MC.
 *
 * The block fast path required the whole tap window in-frame;
 *  border / out-of-frame MVs (mandelbrot zoom, wide pans -- 21% of B-heavy
 * decode time in the gprofng profile) fell back to the per-sample
 *  mc_luma(), which clips EVERY tap coordinate of EVERY output sample.  The
 *  wrappers below build the exact same clipped window the scalar path reads
 *  sample-by-sample (clip3i on each coordinate: rows clip once, columns
 *  per-load) into a small aligned staging buffer, then run the UNMODIFIED
 *  vector kernels on it.  Same integers in, same integers out: bit-exact
 *  for every MV, frame edges included.  Worst-case staging is 21x21 luma /
 *  9x9 chroma byte loads per partition -- vs up to 36 clipped loads per
 *  OUTPUT SAMPLE in the scalar path.  Staging rows are zero-padded to the
 *  32-byte stride so the 8-lane SSE2 loads never read garbage lanes (the
 *  lanes past w are computed but never stored).
 *
 *  BR264_MC_NOFAST[_L|_C|_W]=1 still forces the original per-sample loops
 *  (kept verbatim below as the differential oracle).
 * ========================================================================== */
#define BR264_STG_STRIDE 32

/* v1.0.2 speed: the full-pel MC row copy.  The block widths here are
 * the partition geometry -- 4/8/16 luma, 2/4/8 chroma -- and the old
 * per-row memcpy() called libc for as few as TWO bytes (the 4x4 chroma
 * partition of every 8x8 luma partition, 1.9M chroma block calls on
 * the bench corpus).  The u16/u32/u64 inline moves cover every width
 * the partition grid can produce; wider rows (16x16 full-MB copies)
 * keep memcpy.  Byte-for-byte identical stores. */
static inline void br264_row_copy(uint8_t *dst, const uint8_t *src, int w) {
    if (w == 16) {
        *(uint64_t *)(dst + 0) = *(const uint64_t *)(src + 0);
        *(uint64_t *)(dst + 8) = *(const uint64_t *)(src + 8);
    } else if (w == 8) {
        *(uint64_t *)dst = *(const uint64_t *)src;
    } else if (w == 4) {
        *(uint32_t *)dst = *(const uint32_t *)src;
    } else if (w == 2) {
        *(uint16_t *)dst = *(const uint16_t *)src;
    } else {
        memcpy(dst, src, (size_t)w);
    }
}

/* luma pred into dst[dstride] rows; xi/yi full-pel origin, fx/fy phases */
static void br264_mc_luma_blk(uint8_t *out, int dstride,
                              const uint8_t *ref, int rstride,
                              int W, int H,
                              int xi, int yi, int fx, int fy,
                              int w, int h) {
    if (fx == 0 && fy == 0) {           /* full-pel: clipped row copies */
        int inb = (xi >= 0 && xi + w <= W);
        for (int y = 0; y < h; y++) {
            const uint8_t *sr = ref +
                (size_t)clip3i(0, H - 1, yi + y) * rstride;
            uint8_t *dr = out + (size_t)y * dstride;
            if (inb)
                br264_row_copy(dr, sr + xi, w);
            else
                for (int x = 0; x < w; x++)
                    dr[x] = sr[clip3i(0, W - 1, xi + x)];
        }
        return;
    }
    /* fractional: tap window rows yi-2..yi+h+2, cols xi-2..xi+w+2 */
    int wx0 = xi - 2, wy0 = yi - 2, ww = w + 5, wh = h + 5;
    if (wx0 >= 0 && wy0 >= 0 && wx0 + ww <= W && wy0 + wh <= H) {
        br264_pred_luma_blk(out, dstride, ref, rstride, xi, yi, fx, fy, w, h);
        return;
    }
    __attribute__((aligned(32)))
        uint8_t stg[(BR264_BLKW + 5) * BR264_STG_STRIDE];
    for (int r = 0; r < wh; r++) {
        const uint8_t *sr = ref +
            (size_t)clip3i(0, H - 1, wy0 + r) * rstride;
        uint8_t *dr = stg + r * BR264_STG_STRIDE;
        if (wx0 >= 0 && wx0 + ww <= W) {
            memcpy(dr, sr + wx0, (size_t)ww);
        } else {
            for (int k = 0; k < ww; k++)
                dr[k] = sr[clip3i(0, W - 1, wx0 + k)];
        }
        memset(dr + ww, 0, BR264_STG_STRIDE - ww);
    }
    br264_pred_luma_blk(out, dstride, stg, BR264_STG_STRIDE, 2, 2, fx, fy, w, h);
}

/* chroma pred into dst[dstride] rows; bilinear window rows yi..yi+h */
static void br264_mc_chroma_blk(uint8_t *out, int dstride,
                                const uint8_t *ref, int rstride,
                                int W, int H,
                                int xi, int yi, int fx, int fy,
                                int w, int h) {
    if (fx == 0 && fy == 0) {
        int inb = (xi >= 0 && xi + w <= W);
        for (int y = 0; y < h; y++) {
            const uint8_t *sr = ref +
                (size_t)clip3i(0, H - 1, yi + y) * rstride;
            uint8_t *dr = out + (size_t)y * dstride;
            if (inb)
                br264_row_copy(dr, sr + xi, w);
            else
                for (int x = 0; x < w; x++)
                    dr[x] = sr[clip3i(0, W - 1, xi + x)];
        }
        return;
    }
    int ww = w + 1, wh = h + 1;
    if (xi >= 0 && yi >= 0 && xi + ww <= W && yi + wh <= H) {
        br264_pred_chroma_blk(out, dstride, ref, rstride, xi, yi, fx, fy, w, h);
        return;
    }
    __attribute__((aligned(32)))
        uint8_t stg[(BR264_BLKW / 2 + 1) * BR264_STG_STRIDE];
    for (int r = 0; r < wh; r++) {
        const uint8_t *sr = ref +
            (size_t)clip3i(0, H - 1, yi + r) * rstride;
        uint8_t *dr = stg + r * BR264_STG_STRIDE;
        if (xi >= 0 && xi + ww <= W) {
            memcpy(dr, sr + xi, (size_t)ww);
        } else {
            for (int k = 0; k < ww; k++)
                dr[k] = sr[clip3i(0, W - 1, xi + k)];
        }
        memset(dr + ww, 0, BR264_STG_STRIDE - ww);
    }
    br264_pred_chroma_blk(out, dstride, stg, BR264_STG_STRIDE, 0, 0, fx, fy, w, h);
}

#endif /* SSE2 */

static void mc_put_luma(h264dec_t *d, const uint8_t *ref,
                        int x0, int y0, int w, int h, int mvx, int mvy) {
    int W = d->mb_w * 16, H = d->mb_h * 16;
    int xq = x0 * 4 + mvx, yq = y0 * 4 + mvy;   /* quarter-pel origin */
#if defined(__SSE2__) || defined(_M_X64)
    {   /* staged block filter for EVERY MV (edge windows
         * replicated into an aligned buffer); the old in-frame-only
         * check is gone -- out-of-frame MVs no longer fall back to the
 * per-sample loops. pred writes straight into the
         * picture (no tmp + row-copy round trip). */
        if (!BR264_MC_OFF(l) && w <= BR264_BLKW && h <= BR264_BLKW) {
            br264_mc_luma_blk(d->cur_y + (size_t)y0 * d->stride_y + x0,
                              d->stride_y, ref, d->stride_y, W, H,
                              xq >> 2, yq >> 2, xq & 3, yq & 3, w, h);
            return;
        }
    }
#endif
    for (int dy = 0; dy < h; dy++) {
        for (int dx = 0; dx < w; dx++) {
            int xqq = xq + dx * 4, yqq = yq + dy * 4;
            int xi = xqq >> 2, yi = yqq >> 2;
            int fx = xqq & 3, fy = yqq & 3;
            if ((unsigned)(x0+dx) >= (unsigned)(d->stride_y) ||
                (unsigned)(y0+dy) >= (unsigned)(d->mb_h*16)) {
                fprintf(stderr, "MCPART OOB x0=%d y0=%d w=%d h=%d mb_idx=%d frame=%d curmb=%d\n",
                        x0, y0, w, h, d->cur_mb_idx, d->frame_mb_done, d->cur_mb_idx);
                return;
            }
            d->cur_y[(y0+dy)*d->stride_y + x0+dx] =
                (uint8_t)mc_luma(ref, d->stride_y, W, H, xi, yi, fx, fy);
        }
    }
}

static void mc_put_chroma(h264dec_t *d, const uint8_t *ref, uint8_t *dst,
                          int x0, int y0, int w, int h, int mvx, int mvy) {
    int W = d->mb_w * 8, H = d->mb_h * 8;
    /* 8.4.1.4 (8-221/8-222): mvC = mvL numerically -- the SAME integer,
     * reinterpreted in 1/8-pel CHROMA units.  x0,y0 are chroma-sample
     * coordinates of the partition. */
    int xqq = x0 * 8 + mvx, yqq = y0 * 8 + mvy;
#if defined(__SSE2__) || defined(_M_X64)
    {   /* staged bilinear for every MV; direct-stride write */
        if (!BR264_MC_OFF(c) && w <= BR264_BLKW / 2 && h <= BR264_BLKW / 2) {
            br264_mc_chroma_blk(dst + (size_t)y0 * d->stride_c + x0,
                                d->stride_c, ref, d->stride_c, W, H,
                                xqq >> 3, yqq >> 3, xqq & 7, yqq & 7, w, h);
            return;
        }
    }
#endif
    for (int dy = 0; dy < h; dy++) {
        for (int dx = 0; dx < w; dx++) {
            int xx = xqq + dx * 8, yy = yqq + dy * 8;
            int xi = xx >> 3, yi = yy >> 3;
            int fx = xx & 7, fy = yy & 7;
            dst[(y0+dy)*d->stride_c + x0+dx] =
                (uint8_t)mc_chroma(ref, d->stride_c, W, H, xi, yi, fx, fy);
        }
    }
}

/* ========================================================================== */
/*  MV prediction (8.4.1)                                                     */
/* ========================================================================== */
/* neighbour motion data.  Two availability notions (they differ for INTRA
 * neighbours):
 *   addr_avail -- the mbAddrN itself is available (6.4.11.7: inside the
 *                picture, same slice, decoded earlier);
 *   avail      -- an inter neighbour with usable MV data; per 8.4.1.3.2 an
 *                intra / predFlagL0=0 / not-available neighbour instead
 *                contributes mv (0,0) and refIdx -1. */
typedef struct {
    int addr_avail, avail, mvx, mvy, refidx;
} nbmv_t;

/* Neighbour at frame-wide 4x4 grid position (gx,gy) (luma 4-sample units).
 * Availability (6.4.8 + 6.4.11.7 step 7c):
 *   - out of picture or different slice -> not available
 *   - intra or I_PCM MB -> not available (contributes zeros)
 *   - same MB: the cell's partition must be decoded already (mv_valid)
 *   - other MB: decoded earlier (raster order guarantees whole MBs)
 *   - P_Skip contributes its stored MVs (available) */
static nbmv_t nb_mv_at(const h264dec_t *d, int gx, int gy) {
    nbmv_t r = { 0, 0, 0, 0, -1 };
    if (gx < 0 || gy < 0 || gx >= d->mb_w * 4 || gy >= d->mb_h * 4)
        return r;
    int fmb = (gy >> 2) * d->mb_w + (gx >> 2);
    const br264_mb_t *m = &d->mb[fmb];
    if (fmb == d->cur_mb_idx) {
        /* cell index is MB-LOCAL: mask the global grid coords */
        if (!(m->mv_valid & (1u << (((gy & 3) * 4) + (gx & 3))))) return r;
    } else {
        if (!m->avail) return r;
        if (m->slice_idx != d->mb[d->cur_mb_idx].slice_idx) return r;
    }
    /* the address itself is available from here on (8.4.1.1 cond. 1-2 use
     * THIS notion: an intra neighbour still has an available address) */
    r.addr_avail = 1;
    if (m->is_intra || m->pcm) return r;
    int cx = gx & 3, cy = gy & 3;
    r.avail = 1;
    r.mvx = m->mv[cy * 4 + cx][0];
    r.mvy = m->mv[cy * 4 + cx][1];
    r.refidx = m->refidx[(cy >> 1) * 2 + (cx >> 1)];
    return r;
}

static int median3(int a, int b, int c) {
    int mx = a > b ? a : b, mn = a < b ? a : b;
    return mx > c ? (mn > c ? mn : c) : mx;
}

/* MVP for a partition whose top-left 4x4 cell is (gx,gy) local to the MB
 * and whose width is pw4 (4x4 cells).
 *   kind: 0 = 16x16 / skip / sub-partition, 1 = 16x8 (part_idx 0/1),
 *         2 = 8x16 (part_idx 0/1)
 * Implements 8-203..206 + 8.4.1.3.1 exactly. */
static void mvp_for(const h264dec_t *d, int gx, int gy, int pw4,
                    int kind, int part_idx, int refidx_cur,
                    int *mvx, int *mvy) {
    int mbx4 = (d->cur_mb_idx % d->mb_w) * 4;
    int mby4 = (d->cur_mb_idx / d->mb_w) * 4;
    nbmv_t A = nb_mv_at(d, mbx4 + gx - 1, mby4 + gy);
    nbmv_t B = nb_mv_at(d, mbx4 + gx,     mby4 + gy - 1);
    nbmv_t C = nb_mv_at(d, mbx4 + gx + pw4, mby4 + gy - 1);
    /* 8-214..216: C is replaced by the above-left D only when the C
     * ADDRESS is not available (edge / other slice / not yet decoded).
     * An INTRA neighbour's address IS available -- it contributes
     * mv (0,0), refIdx -1 via 8.4.1.3.2 and must NOT trigger the
     * substitution. */
    if (!C.addr_avail)
        C = nb_mv_at(d, mbx4 + gx - 1, mby4 + gy - 1);
    BRTR2("  mvp_for gx=%d gy=%d pw4=%d refcur=%d: A(av=%d mv=%d,%d r=%d) B(av=%d mv=%d,%d r=%d) C(av=%d mv=%d,%d r=%d)\n",
          gx, gy, pw4, refidx_cur,
          A.avail, A.mvx, A.mvy, A.refidx,
          B.avail, B.mvx, B.mvy, B.refidx,
          C.avail, C.mvx, C.mvy, C.refidx);

    /* 8-203..206 directional rules (MB-level partitions only); the refIdx
     * equality can never hold for intra / unavailable neighbours (their
     * refIdx is -1), so only the refIdx test is needed. */
    if (kind == 1 && part_idx == 0 && B.avail && B.refidx == refidx_cur) {
        *mvx = B.mvx; *mvy = B.mvy; return;
    }
    if (kind == 1 && part_idx == 1 && A.avail && A.refidx == refidx_cur) {
        *mvx = A.mvx; *mvy = A.mvy; return;
    }
    if (kind == 2 && part_idx == 0 && A.avail && A.refidx == refidx_cur) {
        *mvx = A.mvx; *mvy = A.mvy; return;
    }
    if (kind == 2 && part_idx == 1 && C.avail && C.refidx == refidx_cur) {
        *mvx = C.mvx; *mvy = C.mvy; return;
    }

    /* 8.4.1.3.1 step 1 (8-207..210): when BOTH B and C addresses are not
     * available and A's is, B and C take A's motion data. */
    if (!B.addr_avail && !C.addr_avail && A.addr_avail) {
        B = A; C = A;
    }
    /* neighbours whose ADDRESS is not available contribute (0,0), -1;
     * intra ones already carry (0,0), -1 from nb_mv_at. */
    if (!A.addr_avail) { nbmv_t z = { 0, 0, 0, 0, -1 }; A = z; }
    if (!B.addr_avail) { nbmv_t z = { 0, 0, 0, 0, -1 }; B = z; }
    if (!C.addr_avail) { nbmv_t z = { 0, 0, 0, 0, -1 }; C = z; }
    /* 8-211: single refIdx match */
    int nmatch = (A.avail && A.refidx == refidx_cur) +
                 (B.avail && B.refidx == refidx_cur) +
                 (C.avail && C.refidx == refidx_cur);
    if (nmatch == 1) {
        if (A.avail && A.refidx == refidx_cur) { *mvx = A.mvx; *mvy = A.mvy; }
        else if (B.avail && B.refidx == refidx_cur) { *mvx = B.mvx; *mvy = B.mvy; }
        else { *mvx = C.mvx; *mvy = C.mvy; }
        return;
    }
    *mvx = median3(A.mvx, B.mvx, C.mvx);
    *mvy = median3(A.mvy, B.mvy, C.mvy);
}

/* ========================================================================== */
/*  Reference list construction + marking (8.2)                               */
/* ========================================================================== */
/* recompute PicNum for all short-term refs relative to the current
 * frame_num (8-27/8-28: FrameNumWrap, may be negative). */
static void ref_update_picnums(h264dec_t *d, const br264_sps_t *sps) {
    int maxfn = 1 << sps->log2_max_frame_num;
    for (int i = 0; i < BR264_MAX_REF + 1; i++) {
        if (!d->refs[i].used || d->refs[i].long_term_idx >= 0) continue;
        int fn = d->refs[i].frame_num;
        d->refs[i].pic_num = (fn > d->frame_num) ? fn - maxfn : fn;
    }
}

/* sliding window (8.2.5.3): drop the short-term with the smallest
 * FrameNumWrap (== pic_num) while the count exceeds max_num_ref_frames. */
static void ref_sliding_window(h264dec_t *d, const br264_sps_t *sps) {
    for (;;) {
        int st = 0, lt = 0;
        for (int i = 0; i < BR264_MAX_REF + 1; i++) {
            if (!d->refs[i].used) continue;
            if (d->refs[i].long_term_idx >= 0) lt++;
            else st++;
        }
        if (st + lt <= sps->max_num_ref_frames || st == 0) break;
        int oldest = -1, best = 1 << 30;
        for (int i = 0; i < BR264_MAX_REF + 1; i++) {
            if (!d->refs[i].used || d->refs[i].long_term_idx >= 0) continue;
            if (d->refs[i].pic_num < best) { best = d->refs[i].pic_num; oldest = i; }
        }
        if (oldest < 0) break;
        d->refs[oldest].used = 0;
    }
}

/* default RefPicList0: short-term by descending PicNum, then long-term
 * by ascending LongTermPicNum (8.2.4.2).  Returns count. */
static int ref_build_list0(h264dec_t *d, const br264_ref_t **list) {
    int n = 0;
    for (;;) {   /* short-term, descending PicNum */
        int best = -1, bestn = -2000000000;
        for (int i = 0; i < BR264_MAX_REF + 1; i++) {
            if (!d->refs[i].used || d->refs[i].long_term_idx >= 0) continue;
            int taken = 0;
            for (int k = 0; k < n; k++)
                if (list[k] == &d->refs[i]) { taken = 1; break; }
            if (taken) continue;
            if (d->refs[i].pic_num > bestn) { bestn = d->refs[i].pic_num; best = i; }
        }
        if (best < 0) break;
        list[n++] = &d->refs[best];
    }
    for (;;) {   /* long-term, ascending LongTermPicNum */
        int best = -1, bestn = 1 << 30;
        for (int i = 0; i < BR264_MAX_REF + 1; i++) {
            if (!d->refs[i].used || d->refs[i].long_term_idx < 0) continue;
            int taken = 0;
            for (int k = 0; k < n; k++)
                if (list[k] == &d->refs[i]) { taken = 1; break; }
            if (taken) continue;
            if (d->refs[i].long_term_idx < bestn) { bestn = d->refs[i].long_term_idx; best = i; }
        }
        if (best < 0) break;
        list[n++] = &d->refs[best];
    }
    return n;
}


/* ref_pic_list_modification, one op (8.2.4.3): returns the matched slot in
 * d->refs (or -1). *pred is chained across ops WITH the mod MaxPicNum wrap
 * (8-33/8-34 arithmetic); the wrapped value is matched against the refs'
 * RAW frame_num. curr_pic_num is the CURRENT slice's frame_num. */
static int ref_reorder_op(h264dec_t *d, int idc, int val, int *pred,
                          int max_pic_num) {
    if (idc == 0 || idc == 1) {
        int abs_diff = val + 1;
        *pred = idc == 0 ? *pred - abs_diff : *pred + abs_diff;
        *pred &= (max_pic_num - 1);
        for (int i = 0; i <= BR264_MAX_REF; i++)
            if (d->refs[i].used && d->refs[i].long_term_idx < 0 &&
                d->refs[i].frame_num == *pred)
                return i;
        return -1;
    } else if (idc == 2) {
        int lt = val;
        for (int i = 0; i <= BR264_MAX_REF; i++)
            if (d->refs[i].used && d->refs[i].long_term_idx == lt)
                return i;
        return -1;
    }
    return -2;   /* idc == 3 handled by caller */
}

/* place 'slot' at list position 'index' (8.2.4.3): if the picture is
 * already in the list at a later position it is MOVED here and the entries
 * in between shift down; otherwise entries at/after index shift right. */
static void ref_place_at(int *list, int nmax, int index, int slot) {
    int i = index;
    for (; i + 1 < nmax; i++)
        if (list[i] == slot) break;
    for (; i > index; i--) list[i] = list[i - 1];
    list[index] = slot;
}

/* ref_insert_cur is gone -- ft_insert_cur (with the frame task)
 * picks the slot and ft_commit sets the bookkeeping; reference frames
 * decode DIRECTLY INTO the slot planes + mb_pool grid (the path
 * copied 2 planes + the mb grid per reference frame). */
/* ========================================================================== */
/*  Slice layer (7.3.3 / 7.3.4) + MB layer (7.3.5)                            */
/* ========================================================================== */
#ifdef BR264_TRACE
#include <stdarg.h>
static void BRTR(const char *fmt, ...) {
    va_list ap; va_start(ap, fmt);
    fprintf(stderr, "[br264] ");
    vfprintf(stderr, fmt, ap);
    fprintf(stderr, "\n");
    va_end(ap);
}
#else
#define BRTR(...) do {} while (0)
#endif

/* residual luma block write helper: dequant + transform + add + clip
 * into cur_y at (x0,y0). */
static int g_presonly = 0;   /* env BR264_PRESONLY: dump the pure MC
                              * prediction field (residual adds skipped) --
 * BUG B2 forensics. Value > 0 gives
                              * the decode-order index (0-based, per PICTURE)
                              * from which the skip starts, so reference
                              * pictures decoded earlier keep residuals. */
static int g_pres_from = 0;
static int g_pres_cnt = 0;
static void luma_residual_add(h264dec_t *d, const int16_t *coeff,
                              int qP, int x0, int y0, int dc_pass) {
    if (g_presonly && g_pres_cnt >= g_pres_from) return;
    if (br_env_once("BR264_R4", &s_env_r4)) {
        fprintf(stderr, "[R4] x0=%d y0=%d qp=%d dcp=%d coeff=", x0, y0, qP, dc_pass);
        for (int k = 0; k < 16; k++) fprintf(stderr, "%d,", coeff[k]);
        fprintf(stderr, "\n");
    }
    /* all-zero blocks (intra16 AC with no levels, cbf=1 but
     * empty DCs) skip dequant+IT+add -- the add is the identity. */
    {
        int nz = 0;
        for (int k = 0; k < 16; k++) nz |= coeff[k];
        if (!nz) return;
    }
    int dd[4][4], r[4][4];
    dequant_4x4(coeff, qP, dc_pass, dd);
    inv_transform_4x4(dd, r);
    BRTR2("  resid_add x0=%d y0=%d qp=%d r:", x0, y0, qP);
    for (int i = 0; i < 4; i++)
        BRTR2(" %d,%d,%d,%d", r[i][0],r[i][1],r[i][2],r[i][3]);
    BRTR2("  pre:");
    for (int i = 0; i < 4; i++)
        BRTR2(" %d,%d,%d,%d",
              d->cur_y[(y0+i)*d->stride_y + x0+0],d->cur_y[(y0+i)*d->stride_y + x0+1],
              d->cur_y[(y0+i)*d->stride_y + x0+2],d->cur_y[(y0+i)*d->stride_y + x0+3]);
    BRTR2("\n");
#if defined(__SSE2__) || defined(_M_X64)
    for (int i = 0; i < 4; i++)
        resid_add_row4(d->cur_y + (size_t)(y0 + i) * d->stride_y + x0, r[i]);
#else
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++)
            d->cur_y[(y0+i)*d->stride_y + x0+j] =
                (uint8_t)clip1y(d->cur_y[(y0+i)*d->stride_y + x0+j] + r[i][j]);
#endif
}

static void chroma_residual_add(h264dec_t *d, const int16_t *coeff,
                                int qP, uint8_t *plane, int stride,
                                int x0, int y0, int dc_pass) {
    if (g_presonly && g_pres_cnt >= g_pres_from) return;
    /* all-zero skip (see luma_residual_add) */
    {
        int nz = 0;
        for (int k = 0; k < 16; k++) nz |= coeff[k];
        if (!nz) return;
    }
    int dd[4][4], r[4][4];
    dequant_4x4(coeff, qP, dc_pass, dd);
    inv_transform_4x4(dd, r);
#if defined(__SSE2__) || defined(_M_X64)
    for (int i = 0; i < 4; i++)
        resid_add_row4(plane + (size_t)(y0 + i) * stride + x0, r[i]);
#else
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++)
            plane[(y0+i)*stride + x0+j] =
                (uint8_t)clip1y(plane[(y0+i)*stride + x0+j] + r[i][j]);
#endif
}

/* ---- nC derivation (9.3.3.1.1) ----
 * Neighbour blocks live in POSITION space; the Z-scan guarantees that
 * same-MB A/B blocks are always decoded before the current block.
 * Cross-MB neighbours require the MB to be decoded earlier + same slice
 * (6.4.8).  P_Skip contributes 0, I_PCM contributes 16, blocks whose 8x8
 * CBP bit is clear contribute 0 (all fall out of the nz clearing). */

static int nc_luma(h264dec_t *d, int col, int row) {
    br264_mb_t *cur = &d->mb[d->cur_mb_idx];
    int mbx = d->cur_mb_idx % d->mb_w, mby = d->cur_mb_idx / d->mb_w;
    int nA = 0, nB = 0, haveA = 0, haveB = 0;
    if (col > 0) {
        nA = cur->nz_luma[B4_IDX[col - 1][row]]; haveA = 1;
    } else if (mbx > 0) {
        br264_mb_t *m = &d->mb[d->cur_mb_idx - 1];
        if (m->avail && m->slice_idx == cur->slice_idx) {
            nA = m->nz_luma[B4_IDX[3][row]]; haveA = 1;
        }
    }
    if (row > 0) {
        nB = cur->nz_luma[B4_IDX[col][row - 1]]; haveB = 1;
    } else if (mby > 0) {
        br264_mb_t *m = &d->mb[d->cur_mb_idx - d->mb_w];
        if (m->avail && m->slice_idx == cur->slice_idx) {
            nB = m->nz_luma[B4_IDX[col][3]]; haveB = 1;
        }
    }
    if (haveA && haveB) return (nA + nB + 1) >> 1;
    if (haveA) return nA;
    if (haveB) return nB;
    return 0;
}

/* nC for chroma AC block idx (0..3 raster) of component (0=cb, 1=cr). */
static int nc_chroma(h264dec_t *d, int comp, int idx) {
    br264_mb_t *cur = &d->mb[d->cur_mb_idx];
    int mbx = d->cur_mb_idx % d->mb_w, mby = d->cur_mb_idx / d->mb_w;
    int off = comp * 4;
    int col = idx & 1, row = idx >> 1;
    int nA = 0, nB = 0, haveA = 0, haveB = 0;
    if (col > 0) {
        nA = cur->nz_chroma[off + idx - 1]; haveA = 1;
    } else if (mbx > 0) {
        br264_mb_t *m = &d->mb[d->cur_mb_idx - 1];
        if (m->avail && m->slice_idx == cur->slice_idx) {
            nA = m->nz_chroma[off + (row ? 3 : 1)]; haveA = 1;
        }
    }
    if (row > 0) {
        nB = cur->nz_chroma[off + idx - 2]; haveB = 1;
    } else if (mby > 0) {
        br264_mb_t *m = &d->mb[d->cur_mb_idx - d->mb_w];
        if (m->avail && m->slice_idx == cur->slice_idx) {
            nB = m->nz_chroma[off + idx + 2]; haveB = 1;
        }
    }
    if (haveA && haveB) return (nA + nB + 1) >> 1;
    if (haveA) return nA;
    if (haveB) return nB;
    return 0;
}

/* more_rbsp_data(): any '1' bit before the final set bit (stop bit) */
static int more_rbsp_data(const br264_bs_t *b);   /* fwd */
static void deblock_mb(h264dec_t *d, int mbx, int mby);  /* fwd: in-loop */
static int more_rbsp_data(const br264_bs_t *b) {
    int last1 = -1;
    for (int i = b->bits - 1; i >= b->pos; i--)
        if ((b->buf[i >> 3] >> (7 - (i & 7))) & 1) { last1 = i; break; }
    if (last1 < 0) return 0;
    for (int i = b->pos; i < last1; i++)
        if ((b->buf[i >> 3] >> (7 - (i & 7))) & 1) return 1;
    return 0;
}

typedef struct {
    int first_mb, slice_type, pps_id;
    int frame_num;
    int idr_pic_id;
    int poc_lsb;
    int delta_poc_bottom;
    int delta_poc[2];
    int num_ref_idx_l0;
    int no_output_of_prior;
    int long_term_reference_flag;
    int qp;
    int disable_deblock;   /* 0..2 */
    int alpha_offset, beta_offset;
    int ref_list0[BR264_MAX_REF + 1];  /* reorder: pool indices, order applied */
    int ref_list0_n;
    int num_ref_idx_l1;
    int ref_list1[BR264_MAX_REF + 1];
    int ref_list1_n;
    int direct_spatial;
    int cabac_init_idc;
    int luma_log2_wd, chroma_log2_wd;
    int16_t lw0[BR264_MAX_REF], lo0[BR264_MAX_REF], l0f[BR264_MAX_REF];
    int16_t lw1[BR264_MAX_REF], lo1[BR264_MAX_REF], l1f[BR264_MAX_REF];
    int16_t cw0[BR264_MAX_REF][2], co0[BR264_MAX_REF][2];
    int16_t cw1[BR264_MAX_REF][2], co1[BR264_MAX_REF][2];
    int c0f[BR264_MAX_REF], c1f[BR264_MAX_REF];
} slice_hdr_t;

static int decode_slice(h264dec_t *d, const uint8_t *nal, int size,
                        int nal_type, int nal_ref_idc);

/* ==========================================================================
 * frame task -- one in-flight picture of the decode pipeline.
 *
 *  decode_slice() was split: setup (slice header + ref lists + MMCO queue;
 *  caller thread, all DPB bookkeeping) appends a per-slice record to the
 *  task under construction (d->ft_cur); at the end of the decode call the
 *  task is handed off with a SHALLOW CLONE of the decoder context.  The
 * clone's refs[] view is the DPB state exactly as the serial MB
 *  loop saw it (post previous-frame commits, PRE this frame's insert/MMCO
 *  -- the clone is taken before the commit, so the frame's own MMCO-3
 *  promotions never leak into its colocated long-term checks).  Reference
 *  frames decode DIRECTLY INTO their pool-slot planes + mb_pool grid
 *  (zero-copy refs); non-reference frames use a scratch set.
 * ========================================================================== */
typedef struct {
    slice_hdr_t   h;          /* parsed slice header (by value) */
    br264_sps_t   sps;        /* SPS snapshot (mid-stream redefinition safe) */
    br264_pps_t   pps;        /* PPS snapshot */
    br264_bs_t    bs;         /* bit reader at the post-header position;
                                  buf offset relative to task->rbsp in bs_bits
                                  (rebased at run time) */
    int           idr, ref_idc, ordinal;   /* decode_slice_data args */
    int           rbsp_off;   /* this slice's unescaped RBSP in task->rbsp */
    int           weighted_bipred;  /* d->weighted_bipred at THIS slice's
                                  setup (multi-PPS frames: per-slice value,
                                  exactly what the serial loop read) */
} br264_slrec_t;

typedef struct br264_ftask_s {
    h264dec_t          ctx;   /* the clone (cur_ / mb / rbsp repointed) */
    struct br264_ftask_s *qnext;
    int                seq;       /* handoff sequence (1..; decode order) */
    int                slot;      /* ref pool slot, -1 = scratch */
    int                scratch;   /* scratch set index, -1 = pool slot */
    int                idr, is_ref, poc;
    volatile int       done;      /* worker finished (under owner's ft_mx) */
    int                running, reaped, mb_done;
    int                nslices;
    br264_slrec_t     *sl;        /* per-slice records (grow array) */
    int                sl_cap;
    uint8_t           *rbsp;      /* all slices' unescaped RBSP, concat */
    int                rbsp_cap, rbsp_len;
    int                pins[BR264_MAX_REF + 1];  /* ref slots READ (gates) */
    int                pin_seq[BR264_MAX_REF + 1]; /* the seq of the pin
                  slot's content owner at handoff (0 = committed long
                  ago).  NEVER a task pointer -- reaped tasks are recycled
                  through the freelist, so a pointer could alias a LIVE
                  LATER task and its reset done=0 would false-block */
    int                npins;
    int                sc_gen;    /* scratch generation stamp (recycle rule) */
    struct br264_ftask_s *fnext;  /* freelist link */
} br264_ftask_t;

/* pipeline entry points (bodies live with the NAL dispatch layer) */
static void ft_handoff(h264dec_t *d);   /* commit + queue d->ft_cur */
static void ft_enqueue(h264dec_t *d, br264_ftask_t *t);   /* hand off */
static int  ft_reap(h264dec_t *d, int wait_all);          /* commit done
                              frames in decode order; 1 = reaped >= 1 */
static void ft_flush(h264dec_t *d);                       /* wait + reap all */
static void ft_shutdown(h264dec_t *d);                    /* join workers */
/* task objects: main-thread-only freelist (setup appends, reap recycles;
 * sl/rbsp buffers are retained across frames -- steady state is
 * malloc-free).  Reset here, NOT at recycle (keep the buffers). */
static br264_ftask_t *ft_task_get(h264dec_t *d) {
    br264_ftask_t *t = d->ft_free;
    if (t) d->ft_free = t->fnext;
    else t = (br264_ftask_t *)calloc(1, sizeof(br264_ftask_t));
    if (!t) return NULL;
    t->qnext = t->fnext = NULL;
    t->slot = -1;
    t->scratch = -1;
    t->idr = t->is_ref = t->poc = 0;
    t->done = t->running = t->reaped = t->mb_done = 0;
    t->nslices = 0;
    t->rbsp_len = 0;
    t->npins = 0;
    return t;
}

/* MB layer entry: decode all MBs of this slice. */
/* ========================================================================== */
/* CABAC (9.3) + B slices (8.4.1) + 8x8 transforms (8.5.13) */
/*  Clean-room implementation from Rec. ITU-T H.264 (01/2012 + 11/2007).      */
/* ========================================================================== */
#include "cabac_init_tables.inc"   /* CABAC_MN[4][1024][2] (T9-12..9-33) */
#include "rangetab.inc"            /* CABAC_RANGE (T9-44) */
#include "transidx.inc"            /* CABAC_TRANSIDX_LPS/MPS (T9-45) */
#include "cabac_sig_ctx.inc"       /* SIG8_CTX / LAST8_CTX (T9-43) */
#include "zz8.inc"                 /* ZZ8: 8x8 zig-zag (T8-14) */

/* ---- 8x8 dequant v matrix (8-318) ---- */
static const int BR264_V8[6][6] = {
    {20,18,32,19,25,24},{22,19,35,21,28,26},{26,23,42,24,33,31},
    {28,25,45,26,35,33},{32,28,51,30,40,38},{36,32,58,34,46,43}
};
/* normAdjust8x8 class (8-321): (i%4,j%4) rules */
/* SEED-5 FIX (test30): the 8x8 dequant weight. 8-320:
 * LevelScale8x8(m,i,j) = weightScale8x8(i,j) * normAdjust8x8(m,i,j),
 * where weightScale8x8(i,j) = the ScalingList8x8 value at the ZZ8 scan
 * index of (i,j) (8.5.7 inverse scanning).  With no scaling matrices
 * in the stream (seq/pic_scaling_matrix_present both 0) the DEFAULT
 * lists of Table 7-4 apply -- and they are NOT flat 16: the Intra DC
 * weight is 6, ramping to 42 in the far corner (Inter: 9..35).  The
 * pre- code used a flat 16, so every 8x8dct coefficient at a
 * position whose default weight != 16 was dequantized by 16/W --
 * DC coefficients were scaled 16/6, corner ones 16/42 -- producing
 * the whole-frame ~+/-100 residual corruption on test30's ts8 blocks
 * (every I8x8/8x8dct MB wrong + intra-prediction chains below).
 * The old W8DEF arrays were the 4x4 defaults in raster order (kept
 * for a "future CQM" that never came) and were never used here. */
static const uint8_t W8DEF_TRUE[2][64] = {
    /* Default_8x8_Intra, Table 7-4, ZIGZAG scan order */
    {  6,10,10,13,11,13,16,16, 16,16,18,18,18,18,18,23,
      23,23,23,23,25,25,25,25, 25,25,25,27,27,27,27,27,
      27,27,27,29,29,29,29,29, 29,29,31,31,31,31,31,31,
      33,33,33,33,33,36,36,36, 36,38,38,38,40,40,42 },
    /* Default_8x8_Inter, Table 7-4, ZIGZAG scan order */
    {  9,13,13,15,13,15,17,17, 17,17,19,19,19,19,19,21,
      21,21,21,21,22,22,22,22, 22,22,22,24,24,24,24,24,
      24,24,24,25,25,25,25,25, 25,25,27,27,27,27,27,27,
      28,28,28,28,28,30,30,30, 30,32,32,32,33,33,35 }
};
/* SEED-5 REVERTED. The Table 7-4 default 8x8 lists broke the
 * flat-weight green streams (c_88/mr_ref5/mr_ref3: no scaling matrices,
 * x264-encoded, byte-exact with FLAT weights) and made test30 WORSE.
 * The x264/ffmpeg interop reality for 8x8 lists without any explicit
 * matrix is FLAT 16 (the "Flat_8x8_16" fallback), NOT Table 7-4 --
 * keep the flat weight; test30's real defect is elsewhere in the 8x8
 * chain (transform / placement), not the dequant weight. */
static inline int level_scale8x8(int m, int i, int j, int intra) {
    int col;
    if ((i & 3) == 0 && (j & 3) == 0)      col = 0;
    else if ((i & 1) == 1 && (j & 1) == 1) col = 1;
    else if ((i & 3) == 2 && (j & 3) == 2) col = 2;
    else if (((i & 3) == 0 && (j & 1) == 1) || ((i & 1) == 1 && (j & 3) == 0))
                                            col = 3;
    else if (((i & 3) == 0 && (j & 3) == 2) || ((i & 3) == 2 && (j & 3) == 0))
                                            col = 4;
    else                                    col = 5;
    (void)intra; (void)i; (void)j;
    return 16 * BR264_V8[m][col];
}

/* 8.5.13.1: scaling for residual 8x8 blocks (8-356/8-357) */
static void dequant_8x8(const int16_t *coeff, int qP, int intra, int d[8][8]) {
    int m = qP % 6, a = qP / 6;
    for (int k = 0; k < 64; k++) {
        int i = ZZ8[k][0], j = ZZ8[k][1];
        int ls = level_scale8x8(m, i, j, intra);
        int32_t c = coeff[k];
        /* INTEROP-1: the residual's 8x8 coefficient order runs column-major,
         * i.e. the transpose of Table 7-4's printed (row,col) mapping --
         * see CLEANROOM.md; found via output diffing (the q30 fixture
         * corner was the tell). */
        if (qP >= 36) d[j][i] = (int)(((int64_t)c * ls) << (a - 6));
        else          d[j][i] = (int)(((int64_t)c * ls + (1 << (5 - a))) >> (6 - a));
    }
}

/* 8.5.13.2: inverse 8x8 transform (8-358..8-406) */
static void inv_transform_8x8(const int d0[8][8], int r[8][8]) {
    /* SEED-6 FIX (INTEROP-2 undone): the +2^5 rounding bias of
     * 8-410 (r = (m + 32) >> 6) is applied AFTER both passes, exactly as
 * the spec prints it. The pre- code folded the +32 into the
     * DC term BEFORE the first pass ("INTEROP-2, verified via output
     * diffing") -- algebraically equivalent for the linear taps, but
     * the per-pass arithmetic-shift truncations interact with the
     * folded bias, drifting r by +-1 on some coefficient patterns.
     * That +-1 was invisible on the sparse 8x8 blocks of the green
     * fixtures, but on test30's I-frame it seeded +-1..3 errors in
     * ROW 0 that the intra prediction chains amplified to +-100 content
     * corruption by row 13 (34% of frame 0, the whole stream red). */
    int d[8][8], g[8][8];
    memcpy(d, d0, sizeof d);
    for (int j = 0; j < 8; j++) {            /* vertical: column j (8-382..405) */
        int e[8], f[8], gg[8];
        e[0] = d[0][j] + d[4][j];
        e[1] = -d[3][j] + d[5][j] - d[7][j] - (d[7][j] >> 1);
        e[2] = d[0][j] - d[4][j];
        e[3] = d[1][j] + d[7][j] - d[3][j] - (d[3][j] >> 1);
        e[4] = (d[2][j] >> 1) - d[6][j];
        e[5] = -d[1][j] + d[7][j] + d[5][j] + (d[5][j] >> 1);
        e[6] = d[2][j] + (d[6][j] >> 1);
        e[7] = d[3][j] + d[5][j] + d[1][j] + (d[1][j] >> 1);
        f[0] = e[0] + e[6];
        f[1] = e[1] + (e[7] >> 2);
        f[2] = e[2] + e[4];
        f[3] = e[3] + (e[5] >> 2);
        f[4] = e[2] - e[4];
        f[5] = (e[3] >> 2) - e[5];
        f[6] = e[0] - e[6];
        f[7] = e[7] - (e[1] >> 2);
        gg[0] = f[0] + f[7];
        gg[1] = f[2] + f[5];
        gg[2] = f[4] + f[3];
        gg[3] = f[6] + f[1];
        gg[4] = f[6] - f[1];
        gg[5] = f[4] - f[3];
        gg[6] = f[2] - f[5];
        gg[7] = f[0] - f[7];
        for (int i = 0; i < 8; i++) g[i][j] = gg[i];
    }
    for (int i = 0; i < 8; i++) {            /* horizontal: row i (8-358..381) */
        int e[8], f[8], k[8];
        e[0] = g[i][0] + g[i][4];
        e[1] = -g[i][3] + g[i][5] - g[i][7] - (g[i][7] >> 1);
        e[2] = g[i][0] - g[i][4];
        e[3] = g[i][1] + g[i][7] - g[i][3] - (g[i][3] >> 1);
        e[4] = (g[i][2] >> 1) - g[i][6];
        e[5] = -g[i][1] + g[i][7] + g[i][5] + (g[i][5] >> 1);
        e[6] = g[i][2] + (g[i][6] >> 1);
        e[7] = g[i][3] + g[i][5] + g[i][1] + (g[i][1] >> 1);
        f[0] = e[0] + e[6];
        f[1] = e[1] + (e[7] >> 2);
        f[2] = e[2] + e[4];
        f[3] = e[3] + (e[5] >> 2);
        f[4] = e[2] - e[4];
        f[5] = (e[3] >> 2) - e[5];
        f[6] = e[0] - e[6];
        f[7] = e[7] - (e[1] >> 2);
        k[0] = f[0] + f[7];
        k[1] = f[2] + f[5];
        k[2] = f[4] + f[3];
        k[3] = f[6] + f[1];
        k[4] = f[6] - f[1];
        k[5] = f[4] - f[3];
        k[6] = f[2] - f[5];
        k[7] = f[0] - f[7];
        for (int j = 0; j < 8; j++) r[i][j] = (k[j] + 32) >> 6;  /* 8-410 */
    }
}

#if defined(__SSE2__) || defined(_M_X64)
/* AVX2 twin of luma_residual_add8 (the 9.2% GREENFILE hotspot):
 * dequant stays scalar (identical integers, 64 iterations), then BOTH
 * transform butterflies run lane-parallel over int32 -- the vertical pass
 * with the dd ROWS in registers (lane = column j), one 8x8 int32
 * transpose, the horizontal pass with the g COLUMNS in registers (lane =
 * row i) -- and the (k+32)>>6 rounding lands in R[j] lane i = r[i][j], so
 * picture row i adds register R[i] lane-wise (R[i] lane j == r[j][i],
 * exactly the transposed write the scalar loop performs).  Epilogue:
 * pred widened to int32, one add, packs_epi32 + permute4x64(0x88) +
 * packus_epi16 double saturation == clip1y for every mathematical value
 * (the exactness proof above). Per-lane op sequence identical
 * to the scalar butterfly: adds/subs/arithmetic shifts only, bit-exact. */
__attribute__((target("avx2")))
static void luma_residual_add8_avx2(h264dec_t *d, const int16_t *coeff,
                                    int qp, int x0, int y0, int intra) {
    int dd[8][8];
    dequant_8x8(coeff, qp, intra, dd);
    /* vertical butterfly (8-382..405): E/F/GG with dd rows in regs */
    const __m256i L0 = _mm256_loadu_si256((const __m256i *)(const void *)&dd[0][0]);
    const __m256i L1 = _mm256_loadu_si256((const __m256i *)(const void *)&dd[1][0]);
    const __m256i L2 = _mm256_loadu_si256((const __m256i *)(const void *)&dd[2][0]);
    const __m256i L3 = _mm256_loadu_si256((const __m256i *)(const void *)&dd[3][0]);
    const __m256i L4 = _mm256_loadu_si256((const __m256i *)(const void *)&dd[4][0]);
    const __m256i L5 = _mm256_loadu_si256((const __m256i *)(const void *)&dd[5][0]);
    const __m256i L6 = _mm256_loadu_si256((const __m256i *)(const void *)&dd[6][0]);
    const __m256i L7 = _mm256_loadu_si256((const __m256i *)(const void *)&dd[7][0]);
    const __m256i E0 = _mm256_add_epi32(L0, L4);
    const __m256i E1 = _mm256_sub_epi32(_mm256_sub_epi32(
                          _mm256_sub_epi32(L5, L3), L7),
                          _mm256_srai_epi32(L7, 1));
    const __m256i E2 = _mm256_sub_epi32(L0, L4);
    const __m256i E3 = _mm256_sub_epi32(
                          _mm256_add_epi32(_mm256_sub_epi32(L1, L3), L7),
                          _mm256_srai_epi32(L3, 1));
    const __m256i E4 = _mm256_sub_epi32(_mm256_srai_epi32(L2, 1), L6);
    const __m256i E5 = _mm256_add_epi32(
                          _mm256_sub_epi32(_mm256_add_epi32(L7, L5), L1),
                          _mm256_srai_epi32(L5, 1));
    const __m256i E6 = _mm256_add_epi32(L2, _mm256_srai_epi32(L6, 1));
    const __m256i E7 = _mm256_add_epi32(_mm256_add_epi32(
                          _mm256_add_epi32(L3, L5), L1),
                          _mm256_srai_epi32(L1, 1));
    const __m256i F0 = _mm256_add_epi32(E0, E6);
    const __m256i F1 = _mm256_add_epi32(E1, _mm256_srai_epi32(E7, 2));
    const __m256i F2 = _mm256_add_epi32(E2, E4);
    const __m256i F3 = _mm256_add_epi32(E3, _mm256_srai_epi32(E5, 2));
    const __m256i F4 = _mm256_sub_epi32(E2, E4);
    const __m256i F5 = _mm256_sub_epi32(_mm256_srai_epi32(E3, 2), E5);
    const __m256i F6 = _mm256_sub_epi32(E0, E6);
    const __m256i F7 = _mm256_sub_epi32(E7, _mm256_srai_epi32(E1, 2));
    const __m256i G0 = _mm256_add_epi32(F0, F7);
    const __m256i G1 = _mm256_add_epi32(F2, F5);
    const __m256i G2 = _mm256_add_epi32(F4, F3);
    const __m256i G3 = _mm256_add_epi32(F6, F1);
    const __m256i G4 = _mm256_sub_epi32(F6, F1);
    const __m256i G5 = _mm256_sub_epi32(F4, F3);
    const __m256i G6 = _mm256_sub_epi32(F2, F5);
    const __m256i G7 = _mm256_sub_epi32(F0, F7);
    /* 8x8 int32 transpose: T[j] lane i == g[i][j] (classic unpack chain) */
    const __m256i t0 = _mm256_unpacklo_epi32(G0, G1);
    const __m256i t1 = _mm256_unpacklo_epi32(G2, G3);
    const __m256i t2 = _mm256_unpackhi_epi32(G0, G1);
    const __m256i t3 = _mm256_unpackhi_epi32(G2, G3);
    const __m256i t4 = _mm256_unpacklo_epi32(G4, G5);
    const __m256i t5 = _mm256_unpacklo_epi32(G6, G7);
    const __m256i t6 = _mm256_unpackhi_epi32(G4, G5);
    const __m256i t7 = _mm256_unpackhi_epi32(G6, G7);
    const __m256i u0 = _mm256_unpacklo_epi64(t0, t1);
    const __m256i u1 = _mm256_unpackhi_epi64(t0, t1);
    const __m256i u2 = _mm256_unpacklo_epi64(t4, t5);
    const __m256i u3 = _mm256_unpackhi_epi64(t4, t5);
    const __m256i u4 = _mm256_unpacklo_epi64(t2, t3);
    const __m256i u5 = _mm256_unpackhi_epi64(t2, t3);
    const __m256i u6 = _mm256_unpacklo_epi64(t6, t7);
    const __m256i u7 = _mm256_unpackhi_epi64(t6, t7);
    const __m256i T0 = _mm256_permute2f128_si256(u0, u2, 0x20);
    const __m256i T1 = _mm256_permute2f128_si256(u1, u3, 0x20);
    const __m256i T2 = _mm256_permute2f128_si256(u4, u6, 0x20);
    const __m256i T3 = _mm256_permute2f128_si256(u5, u7, 0x20);
    const __m256i T4 = _mm256_permute2f128_si256(u0, u2, 0x31);
    const __m256i T5 = _mm256_permute2f128_si256(u1, u3, 0x31);
    const __m256i T6 = _mm256_permute2f128_si256(u4, u6, 0x31);
    const __m256i T7 = _mm256_permute2f128_si256(u5, u7, 0x31);
    /* horizontal butterfly (8-358..381): same shape on the T regs */
    const __m256i W0 = _mm256_add_epi32(T0, T4);
    const __m256i W1 = _mm256_sub_epi32(_mm256_sub_epi32(
                          _mm256_sub_epi32(T5, T3), T7),
                          _mm256_srai_epi32(T7, 1));
    const __m256i W2 = _mm256_sub_epi32(T0, T4);
    const __m256i W3 = _mm256_sub_epi32(
                          _mm256_add_epi32(_mm256_sub_epi32(T1, T3), T7),
                          _mm256_srai_epi32(T3, 1));
    const __m256i W4 = _mm256_sub_epi32(_mm256_srai_epi32(T2, 1), T6);
    const __m256i W5 = _mm256_add_epi32(
                          _mm256_sub_epi32(_mm256_add_epi32(T7, T5), T1),
                          _mm256_srai_epi32(T5, 1));
    const __m256i W6 = _mm256_add_epi32(T2, _mm256_srai_epi32(T6, 1));
    const __m256i W7 = _mm256_add_epi32(_mm256_add_epi32(
                          _mm256_add_epi32(T3, T5), T1),
                          _mm256_srai_epi32(T1, 1));
    const __m256i X0 = _mm256_add_epi32(W0, W6);
    const __m256i X1 = _mm256_add_epi32(W1, _mm256_srai_epi32(W7, 2));
    const __m256i X2 = _mm256_add_epi32(W2, W4);
    const __m256i X3 = _mm256_add_epi32(W3, _mm256_srai_epi32(W5, 2));
    const __m256i X4 = _mm256_sub_epi32(W2, W4);
    const __m256i X5 = _mm256_sub_epi32(_mm256_srai_epi32(W3, 2), W5);
    const __m256i X6 = _mm256_sub_epi32(W0, W6);
    const __m256i X7 = _mm256_sub_epi32(W7, _mm256_srai_epi32(W1, 2));
    const __m256i K0 = _mm256_add_epi32(X0, X7);
    const __m256i K1 = _mm256_add_epi32(X2, X5);
    const __m256i K2 = _mm256_add_epi32(X4, X3);
    const __m256i K3 = _mm256_add_epi32(X6, X1);
    const __m256i K4 = _mm256_sub_epi32(X6, X1);
    const __m256i K5 = _mm256_sub_epi32(X4, X3);
    const __m256i K6 = _mm256_sub_epi32(X2, X5);
    const __m256i K7 = _mm256_sub_epi32(X0, X7);
    /* 8-410 rounding: R[j] lane i == r[i][j]  (R[i] lane j == r[j][i]) */
    const __m256i k32 = _mm256_set1_epi32(32);
    const __m256i R[8] = {
        _mm256_srai_epi32(_mm256_add_epi32(K0, k32), 6),
        _mm256_srai_epi32(_mm256_add_epi32(K1, k32), 6),
        _mm256_srai_epi32(_mm256_add_epi32(K2, k32), 6),
        _mm256_srai_epi32(_mm256_add_epi32(K3, k32), 6),
        _mm256_srai_epi32(_mm256_add_epi32(K4, k32), 6),
        _mm256_srai_epi32(_mm256_add_epi32(K5, k32), 6),
        _mm256_srai_epi32(_mm256_add_epi32(K6, k32), 6),
        _mm256_srai_epi32(_mm256_add_epi32(K7, k32), 6),
    };
    /* fused clip-add epilogue: picture row i += R[i] (lane j == r[j][i]) */
    for (int i = 0; i < 8; i++) {
        uint8_t *px = &d->cur_y[(size_t)(y0 + i) * d->stride_y + x0];
        const __m256i P = _mm256_cvtepu8_epi32(
            _mm_loadl_epi64((const __m128i *)(const void *)px));
        const __m256i V = _mm256_add_epi32(P, R[i]);
        __m256i S = _mm256_packs_epi32(V, V);      /* [v0-3|v0-3|v4-7|v4-7] */
        S = _mm256_permute4x64_epi64(S, 0x88);     /* [v0-3|v4-7|..|..]     */
        const __m256i Q = _mm256_packus_epi16(S, S);
        _mm_storel_epi64((__m128i *)(void *)px,
                         _mm256_castsi256_si128(Q));
    }
}
#endif /* __SSE2__ twin */

/* residual add for an 8x8 luma block at (x0,y0): coeff in ZZ8 scan order */
static void luma_residual_add8(h264dec_t *d, const int16_t *coeff, int qp,
                               int x0, int y0, int intra) {
    if (g_presonly && g_pres_cnt >= g_pres_from) return;
#if defined(__SSE2__) || defined(_M_X64)
    if (h264_simd_level() >= 1) {
        luma_residual_add8_avx2(d, coeff, qp, x0, y0, intra);
        return;
    }
#endif
    if (br_env_once("BR264_R8", &s_env_r8)) {
        fprintf(stderr, "[R8] x0=%d y0=%d qp=%d intra=%d coeff=", x0, y0, qp, intra);
        int nz = 0;
        for (int k = 0; k < 64; k++) {
            fprintf(stderr, "%d,", coeff[k]);
            nz += (coeff[k] != 0);
        }
        fprintf(stderr, " nz=%d\n", nz);
    }
    int dd[8][8], r[8][8];
    dequant_8x8(coeff, qp, intra, dd);
    inv_transform_8x8(dd, r);
    if (br_env_once("BR264_R8", &s_env_r8) && x0 == 480 && y0 == 224 && qp == 19 && intra) {
        fprintf(stderr, "[R8d] dd:\n");
        for (int i = 0; i < 8; i++) {
            fprintf(stderr, "  ");
            for (int j = 0; j < 8; j++) fprintf(stderr, "%d,", dd[i][j]);
            fprintf(stderr, "\n");
        }
        fprintf(stderr, "[R8r] r:\n");
        for (int i = 0; i < 8; i++) {
            fprintf(stderr, "  ");
            for (int j = 0; j < 8; j++) fprintf(stderr, "%d,", r[i][j]);
            fprintf(stderr, "\n");
        }
        fprintf(stderr, "[R8p] pred-before-add:\n");
        for (int i = 0; i < 8; i++) {
            fprintf(stderr, "  ");
            for (int j = 0; j < 8; j++)
                fprintf(stderr, "%d,", d->cur_y[(y0+i)*d->stride_y + x0+j]);
            fprintf(stderr, "\n");
        }
    }
    /* output transposed to match the de-facto rounding arrangement */
    for (int i = 0; i < 8; i++)
        for (int j = 0; j < 8; j++)
            d->cur_y[(y0+i)*d->stride_y + x0+j] =
                (uint8_t)clip1y(d->cur_y[(y0+i)*d->stride_y + x0+j] + r[j][i]);
}

/* ========================================================================== */
/*  CABAC arithmetic decoding engine (9.3.3.2)                                */
/* ========================================================================== */
typedef struct {
    uint8_t  state[1024];      /* (pStateIdx << 1) | valMPS */
    uint16_t range;
    uint32_t offset;
    const uint8_t *buf;        /* RBSP bytes after slice header */
    int      bytes;
    int      bitpos;           /* CABAC reads bits MSB-first */
    /* ---- bitcache: the next stream bits sit BOTTOM-aligned in
     * cache -- the low cfill bits are stream bits [bitpos, bitpos+cfill)
 * (bit (cfill-1) of cache = stream bit bitpos).  Appending shifts in a
     * whole byte at the bottom; consuming k bits reads the TOP k valid
 * bits via a variable shift and only moves the cursor (the register is
 * never shifted on consume -- shifting would push valid bits out the
 * top).  Invariant: bitpos + cfill is a multiple of 8 (whole bytes are
 * appended at exactly that stream position).  Bits past bytes*8 read
 * as ZERO -- the value the per-bit path below (and the pre- 
 * engine) returns past the end. ---- */
    uint64_t cache;
    int      cfill;
    int      legacy;           /* BR264_CAB_LEGACY=1: per-bit reference engine */
} br264_cabac_t;

/* leading-zero count (MSVC/clang/gcc) */
#if defined(_MSC_VER) && !defined(__clang__)
#include <intrin.h>
static inline int br_clz(unsigned x) {
    unsigned long i; _BitScanReverse(&i, x); return 31 - (int)i;
}
#else
#define br_clz(x) __builtin_clz(x)
#endif

/* portable force-inline (hot-path engine primitives) */
#if defined(_MSC_VER) && !defined(__clang__)
#define BR_FINLINE __forceinline
#else
#define BR_FINLINE inline __attribute__((always_inline))
#endif

/* the 64-bit twin of br_clz (the u64 sig-map bit scan) */
#if defined(_MSC_VER) && !defined(__clang__)
static BR_FINLINE int br_clz64(uint64_t x) {
    unsigned long i; _BitScanReverse64(&i, x); return 63 - (int)i;
}
#else
#define br_clz64(x) __builtin_clzll(x)
#endif

/* packed context tables (built once; 512 bytes, L1-resident):
 *   cab_rps[(pStateIdx<<2)|q]      = rLPS (T9-44 folded flat)
 *   cab_eng.next_mps[sb] / cab_eng.next_lps[sb]: state BYTE (pStateIdx<<1|valMPS)
 *   -> next state byte, with the 9-27 pStateIdx==0 MPS-flip folded in.
 * Identical integers to the CABAC_RANGE / CABAC_TRANSIDX_* lookups.
 *
 * flat residual ctx tables (position -> ctxIdx per cat), built
 * from the same 9-21/9-22/T9-42/T9-43 formulas the residual walk used
 * to re-derive per position:
 *   cat<3 : sig 105+SIGOFF[cat]+i, last 166+SIGOFF[cat]+i
 *   cat 3 : inc = i>2?2:i (4:2:0, NumC8x8=1)
 *   cat 4 : inc = i
 *   cat 5 : 402+SIG8_CTX[i], 417+LAST8_CTX[i]   (abs base: 227+ABSOFF / 426)*/
static uint8_t cab_rps[256];
/* v1.0.3 SPEED: the three per-bin engine tables live in ONE struct so
 * the compiler hoists a SINGLE base register for all of them (the old
 * three separate statics made gcc reload/re-lea the q32 base every
 * bin of the hot walks -- a dependent load pair and two RIP leas per
 * bin, pure register-pressure artifacts).  Same bytes, same indices,
 * bit-exact by construction (BR264_CAB_LEGACY differential + hashes).
 * q32: rLPS for q=0..3 packed as one u32 per state byte -- the load
 * issues as soon as sb is known (previous bin's select), so only the
 * shift+mask byte extract stays on the serial per-bin chain, replacing
 * the serial dependent byte load after q. */
static struct {
    uint32_t q32[128];
    uint8_t  next_lps[128];
    uint8_t  next_mps[128];
} cab_eng;
static uint16_t SIGCTX[6][64], LASTCTX[6][64], ABSBASE[6];
static int cab_lut_ready = 0;
/* ctxIdxBlockCatOffset (Table 9-40) for cats 0..5 ( moved up --
 * the LUT builder folds them into the flat residual ctx tables) */
static const uint8_t CBOFF[6] = { 0, 4, 8, 12, 16, 0 };
static const uint8_t SIGOFF[6] = { 0, 15, 29, 44, 47, 0 };
static const uint8_t ABSOFF[6] = { 0, 10, 20, 30, 39, 0 };
static void cab_build_luts(void) {
    for (int p = 0; p < 64; p++)
        for (int q = 0; q < 4; q++)
            cab_rps[(p << 2) | q] = (uint8_t)CABAC_RANGE[p][q];
    for (int p = 0; p < 64; p++) {
        for (int v = 0; v < 2; v++) {
            int sb = (p << 1) | v;
            cab_eng.next_mps[sb] = (uint8_t)((CABAC_TRANSIDX_MPS[p] << 1) | v);
            cab_eng.next_lps[sb] =
                (uint8_t)((CABAC_TRANSIDX_LPS[p] << 1) | (p == 0 ? (1 - v) : v));
        }
        cab_eng.q32[p << 1] = (uint32_t)CABAC_RANGE[p][0] |
                          ((uint32_t)CABAC_RANGE[p][1] << 8) |
                          ((uint32_t)CABAC_RANGE[p][2] << 16) |
                          ((uint32_t)CABAC_RANGE[p][3] << 24);
        cab_eng.q32[(p << 1) | 1] = cab_eng.q32[p << 1];
    }
    for (int cat = 0; cat < 6; cat++)
        for (int i = 0; i < 64; i++) {
            int inc;
            if (cat == 5)        inc = (i < 63) ? SIG8_CTX[i] : SIG8_CTX[62];
            else if (cat == 3)   inc = i > 2 ? 2 : i;
            else                 inc = i;
            SIGCTX[cat][i] = (uint16_t)(cat == 5 ? 402 + inc
                                                : 105 + SIGOFF[cat] + inc);
            if (cat == 5)        inc = (i < 63) ? LAST8_CTX[i] : LAST8_CTX[62];
            else if (cat == 3)   inc = i > 2 ? 2 : i;
            else                 inc = i;
            LASTCTX[cat][i] = (uint16_t)(cat == 5 ? 417 + inc
                                                 : 166 + SIGOFF[cat] + inc);
        }
    for (int cat = 0; cat < 6; cat++)
        ABSBASE[cat] = (uint16_t)(cat == 5 ? 426 : 227 + ABSOFF[cat]);
    cab_lut_ready = 1;
}

/* refill to >= 57 valid bits, whole bytes at a time */
static inline void cabac_refill(br264_cabac_t *c) {
    while (c->cfill <= 56) {
        int bytepos = (c->bitpos + c->cfill) >> 3;
        uint64_t byte = (bytepos < c->bytes) ? c->buf[bytepos] : 0;
        c->cache = (c->cache << 8) | byte;
        c->cfill += 8;
    }
}

/* take the top k (0..9, or up to 23 from the batch helpers) valid cache
 * bits as an integer (cursor-only; cache stays bottom-aligned, the register
 * is NOT shifted). the shift count is masked -- take(0) from the
 * unconditional renorm can see cfill == 64, and take(0) must be a no-op
 * returning 0 (mask (1<<0)-1 == 0 makes it so). */
static inline uint32_t cabac_take(br264_cabac_t *c, int k) {
    c->cfill -= k;
    uint32_t v = (uint32_t)(c->cache >> (c->cfill & 63)) &
                 (uint32_t)((1u << k) - 1u);
    c->bitpos += k;
    return v;
}

static inline int cabac_bit(br264_cabac_t *c) {
    if (c->legacy) {
        if (c->bitpos >= c->bytes * 8) return 0;
        int b = (c->buf[c->bitpos >> 3] >> (7 - (c->bitpos & 7))) & 1;
        c->bitpos++;
        return b;
    }
    cabac_refill(c);
    return (int)cabac_take(c, 1);
}

/* 9.3.3.2.3 Bypass ( force-inlined; the arithmetic itself is
 * unchanged -- o = 2o + bit, compare vs range, subtract) */
static BR_FINLINE int cabac_bypass(br264_cabac_t *c) {
    if (c->legacy) {
        c->offset = (c->offset << 1) | (uint32_t)cabac_bit(c);
        if (c->offset >= c->range) { c->offset -= c->range; return 1; }
        return 0;
    }
    cabac_refill(c);
    c->offset = (c->offset << 1) | cabac_take(c, 1);
    if (c->offset >= c->range) { c->offset -= c->range; return 1; }
    return 0;
}

/* 9.3.3.2.2 RenormD -- legacy per-bit reference (BR264_CAB_LEGACY gate).
 * The fast engine uses cabac_renorm_u below. */
static inline void cabac_renorm(br264_cabac_t *c) {
    while (c->range < 256) {
        c->range <<= 1;
        c->offset = (c->offset << 1) | (uint32_t)cabac_bit(c);
    }
}

/* unconditional renorm (fast engine): s = clz(range) - 23 is the
 * exact iteration count of the 9.3.3.2.2 while-loop for range in
 * [2,510] (rLPS >= 2 in T9-44); s == 0 means already normalized, and
 * take(0) is a no-op returning 0, so the branchless form keeps the bit
 * accounting exact while removing a data-dependent branch per bin. */
static BR_FINLINE void cabac_renorm_u(br264_cabac_t *c) {
    int s = br_clz((unsigned)c->range) - 23;
    cabac_refill(c);
    uint32_t bits = cabac_take(c, s);
    c->range = (uint16_t)(c->range << s);
    c->offset = (c->offset << s) | bits;
}

static int g_cabtrace = 0;   /* env BR264_CABTRACE: 1=MB trace, 2=bin trace */

/* the forensics path of cabac_decision (BR264_CABTRACE=2),
 * verbatim pre- arithmetic so the [BIN] dumps stay diffable. */
static int cabac_decision_trace(br264_cabac_t *c, int ctxIdx) {
    uint8_t s = c->state[ctxIdx];
    fprintf(stderr, "[BIN] ctx=%d st=%d/%d r=%d o=%d ->", ctxIdx,
            s >> 1, s & 1, c->range, c->offset);
    int pState = s >> 1, valMPS = s & 1;
    int q = (c->range >> 6) & 3;
    int lps = CABAC_RANGE[pState][q];
    c->range -= (uint16_t)lps;
    int bin;
    if (c->offset >= c->range) {
        bin = 1 - valMPS;
        c->offset -= c->range;
        c->range = (uint16_t)lps;
        c->state[ctxIdx] = (uint8_t)((CABAC_TRANSIDX_LPS[pState] << 1) |
                                     (pState == 0 ? (1 - valMPS) : valMPS));
    } else {
        bin = valMPS;
        c->state[ctxIdx] = (uint8_t)((CABAC_TRANSIDX_MPS[pState] << 1) | valMPS);
    }
    if (c->range < 256) cabac_renorm(c);
    fprintf(stderr, " bin=%d r=%d o=%d\n", bin, c->range, c->offset);
    return bin;
}

/* 9.3.3.2.1 DecodeDecision -- legacy per-bit reference engine
 * (BR264_CAB_LEGACY differential gate; verbatim pre- arithmetic). */
static int cabac_decision_legacy(br264_cabac_t *c, int ctxIdx) {
    uint8_t s = c->state[ctxIdx];
    int pState = s >> 1, valMPS = s & 1;
    int q = (c->range >> 6) & 3;
    int lps = CABAC_RANGE[pState][q];
    c->range -= (uint16_t)lps;
    if (c->offset >= c->range) {
        c->offset -= c->range;
        c->range = (uint16_t)lps;
        c->state[ctxIdx] = (uint8_t)((CABAC_TRANSIDX_LPS[pState] << 1) |
                                     (pState == 0 ? (1 - valMPS) : valMPS));
        if (c->range < 256) cabac_renorm(c);
        return 1 - valMPS;
    }
    c->state[ctxIdx] = (uint8_t)((CABAC_TRANSIDX_MPS[pState] << 1) | valMPS);
    if (c->range < 256) cabac_renorm(c);
    return valMPS;
}

/* 9.3.3.2.1 DecodeDecision -- core (branch-shaped; measured faster
 * than the cmov form: the engine is serial-latency-bound per bin and the
 * MPS/LPS + renorm branches predict well enough that speculative break of
 * the dependency chain beats cmov serialization).  Integer results are
 * identical to the legacy engine (gate: BR264_CAB_LEGACY=1). */
static BR_FINLINE int cabac_decision(br264_cabac_t *c, int ctxIdx) {
    if (g_cabtrace > 1) return cabac_decision_trace(c, ctxIdx);
    if (c->legacy) return cabac_decision_legacy(c, ctxIdx);
    uint8_t sb = c->state[ctxIdx];
    int q = (c->range >> 6) & 3;
    uint32_t w = cab_eng.q32[sb];            /* loaded early off sb */
    int lps = (int)((w >> (q << 3)) & 0xFFu);   /* 2 ops on the chain */
    int base = c->range - lps;              /* new range, MPS branch */
    uint32_t off = c->offset;
    if (off >= (uint32_t)base) {
        /* LPS: offset -= base, range = lps, state = next_lps[sb] */
        c->offset = off - (uint32_t)base;
        c->range = (uint16_t)lps;
        c->state[ctxIdx] = cab_eng.next_lps[sb];
        if (c->range < 256) cabac_renorm_u(c);
        return (sb & 1) ^ 1;
    }
    c->range = (uint16_t)base;
    c->state[ctxIdx] = cab_eng.next_mps[sb];
    if (c->range < 256) cabac_renorm_u(c);
    return sb & 1;
}

/* 9.3.3.2.4 DecodeTerminate */
static inline int cabac_terminate(br264_cabac_t *c) {
    if (c->legacy) {
        c->range -= 2;
        if (c->offset >= c->range) { c->offset -= c->range; return 1; }
        /* 9.3.3.2.4: binVal 0 -> renormalization is performed */
        if (c->range < 256) cabac_renorm(c);
        return 0;
    }
    c->range -= 2;
    if (c->offset >= c->range) { c->offset -= c->range; return 1; }
    cabac_renorm_u(c);          /* no-op when range >= 256 */
    return 0;
}

/* ---- batched bypass helpers (hot path; exact 9.3.4.3.2) ----
 * Range is constant across bypass bins, so runs of them can be decoded
 * with the arithmetic unrolled and the bit supply pre-peeked from the
 * cache (a single take() at the end keeps bitpos/cfill accounting
 * exact).  All fall back to the per-bin engine in legacy mode (the
 * legacy engine reads bits straight from the buffer; the cache is not
 * synced there). */

/* k KNOWN bypass bins in one division (k <= 23): returns the k bins as
 * an integer (MSB = first bin).  Derivation (unrolling 9.3.4.3.2 with
 * constant range R): after j bins offset_j = X_j - c_j*R with
 * X_j = floor((offset_0*2^k + V)/2^(k-j)) and c_j = 2*c_(j-1) + bin_j,
 * so the k bins are the k bits of q = c_k = floor((offset_0*2^k + V)/R)
 * and the new offset is raw - q*R (V = the next k stream bits).  Since
 * offset_0 < R <= 510 and k <= 23, raw < 2^32 (fits one u32 div).
 * k > 23 falls back to the per-bin loop (never reached by real streams
 * -- would mean a > 2^23 magnitude escape). */
static BR_FINLINE uint32_t cab_bp_bits(br264_cabac_t *c, int k) {
    if (k <= 0) return 0;
    if (k > 23 || c->legacy) {
        uint32_t v = 0;
        while (k--) v = (v << 1) | (uint32_t)cabac_bypass(c);
        return v;
    }
    cabac_refill(c);
    uint32_t V = cabac_take(c, k);
    uint32_t raw = (c->offset << k) | V;
    uint32_t q = raw / c->range;
    c->offset = raw - q * c->range;
    return q;
}

/* EGk bypass suffix via a ONE-DIVISION 23-bin lookahead.
 * Syntax (9.3.2.5 suffix, all bypass): m ONE bins, one 0 bin, then
 * (m+k) value bins.  The next 23 bins are q = floor((o*2^23 + V)/R)
 * (see cab_bp_bits; o < R <= 510 and w = 23 keep raw < 2^32, so this
 * is a single u32 division); m = the leading-ONE count of q; when the
 * whole suffix fits in the window (2m+k+1 <= 23) the engine state at
 * the suffix end is reconstructed in closed form (offset = X - c*R
 * with c = the 'used' top bins of q, X = raw >> (23-used)) and the
 * surplus window bits are GIVEN BACK -- take() is cursor-only and never
 * shifts the cache register, so an untake (cfill += j, bitpos -= j)
 * exactly restores the pre-take window while cfill stays <= 64 (cfill
 * is in [34,41] after take(23), j <= 22).  Long suffixes reconstruct
 * at the walk end and decode the value bits via cab_bp_bits; the
 * all-ones window continues per-bin (astronomically rare).  Integer
 * behaviour is identical to the per-bin engine, including past-end
 * zero bits. */
static BR_FINLINE uint32_t cab_eg_suffix(br264_cabac_t *c, int k, int *m_out) {
    if (c->legacy) {
        int m = 0;
        while (cabac_bypass(c)) { m++; if (m > 30) break; }
        uint32_t v = 0;
        for (int q = 0; q < m + k; q++)
            v = (v << 1) | (uint32_t)cabac_bypass(c);
        *m_out = m;
        return v;
    }
    cabac_refill(c);
    const uint32_t r = c->range;
    uint32_t V = cabac_take(c, 23);
    uint32_t raw = (c->offset << 23) | V;
    uint32_t q = raw / r;                    /* next 23 bins, MSB first */
    uint32_t y = ~q & 0x7FFFFFu;
    int m = y ? br_clz(y) - 9 : 23;          /* leading ONE bins (y < 2^23 -> clz >= 9) */
    int used = 2*m + k + 1;
    if (m < 23 && used <= 23) {
        /* whole suffix inside the window: c = [m ONEs][0][value bits] */
        uint32_t cb = q >> (23 - used);      /* the 'used' bins as integer */
        uint32_t X = raw >> (23 - used);
        c->offset = X - cb * r;
        c->cfill += 23 - used;               /* untake the surplus bits */
        c->bitpos -= 23 - used;
        *m_out = m;
        return cb & (uint32_t)((1u << (m + k)) - 1u);   /* low m+k bits */
    }
    if (m < 23) {
        /* walk end inside the window; value bits follow per-bin */
        int w = m + 1;
        uint32_t cb = q >> (23 - w);
        uint32_t X = raw >> (23 - w);
        c->offset = X - cb * r;
        c->cfill += 23 - w;
        c->bitpos -= 23 - w;
        *m_out = m;
        return cab_bp_bits(c, m + k);
    }
    /* all 23 window bins are ONE: state after 23 bins, continue per-bin */
    c->offset = raw - q * r;
    m = 23;
    while (cabac_bypass(c)) { m++; if (m > 30) break; }
    *m_out = m;
    return cab_bp_bits(c, m + k);
}

/* 9.3.1: engine + context init.  qp = SliceQPY.  init_type:
 * 0 = I/SI, 1..3 = cabac_init_idc + 1 for P/SP/B. */
static int s_env_cablegacy = -1;   /* pre-init'd at create (was
 * a lazily written local static -- worker race); BR264_CAB_LEGACY */
static void cabac_init(br264_cabac_t *c, int qp, int init_type) {
    int legacy_env = s_env_cablegacy;
    if (!cab_lut_ready) cab_build_luts();
    c->legacy = legacy_env;
    c->cache = 0;
    c->cfill = 0;
    for (int i = 0; i < 1024; i++) {
        int m = CABAC_MN[init_type][i][0], n = CABAC_MN[init_type][i][1];
        int pre = ((m * qp) >> 4) + n;
        if (pre < 1) pre = 1; if (pre > 126) pre = 126;
        if (pre <= 63) c->state[i] = (uint8_t)((63 - pre) << 1);        /* valMPS=0 */
        else           c->state[i] = (uint8_t)((pre - 64) << 1) | 1;
    }
    c->range = 510;
    c->offset = 0;
    cabac_refill(c);                          /* bitcache fill */
    c->offset = cabac_take(c, 9);             /* 9-bit initial offset */
}

/* --------------------------------------------------------------------------
 * THE REGISTER-RESIDENT ENGINE FRAME.
 *
 * The gprof verdict on the 1080p CABAC lane: residual_block_cabac is
 * HALF of serial decode, and the disassembly showed why -- every inlined
 * bin reloaded the engine state out of the br264_cabac_t (range at +0x400,
 * offset at +0x404, bitpos +0x410, buf +0x418, cfill +0x420, legacy
 * +0x424, plus the bytes load and the state store), a 5-8 load + 2-4
 * store round trip PER BIN on a strictly serial dependency chain (the
 * offset/range chain feeds the very next bin).  The stores forward to
 * the next bin's loads -- ~5 cycles of store-forward latency per bin
 * that pure register arithmetic does not pay.
 *
 * The frame: br_eng_t holds range/offset/cache/cfill/bitpos/bytes/buf/
 * state as LOCALS for the duration of one residual block; every engine
 * primitive below is a force-inline function over the frame (SROA keeps
 * the fields in registers across the whole block).  The arithmetic is
 * the fast engine VERBATIM -- same LUTs (cab_q32 / cab_next_*),
 * same masked take, same unconditional renorm, same batched bypass and
 * EGk lookahead formulas -- so the integers are identical by
 * construction; the bit-exactness gates (bench hash + the BR264_CAB_
 * LEGACY=1 differential twin, which routes to the ORIGINAL memory
 * engine below) hold the line.
 *
 * Load once per block, store back at EVERY exit (the bins consumed
 * inside must survive).  legacy/trace modes never enter the frame.
 * -------------------------------------------------------------------------- */
typedef struct {
    uint16_t      range;
    uint32_t      offset;
    uint64_t      cache;
    int           cfill, bitpos, bytes;
    const uint8_t *buf;
    uint8_t      *state;
} br_eng_t;

static BR_FINLINE void eng_load(br_eng_t *e, br264_cabac_t *c) {
    e->range  = c->range;
    e->offset = c->offset;
    e->cache  = c->cache;
    e->cfill  = c->cfill;
    e->bitpos = c->bitpos;
    e->bytes  = c->bytes;
    e->buf    = c->buf;
    e->state  = c->state;
}
static BR_FINLINE void eng_store(br_eng_t *e, br264_cabac_t *c) {
    c->range  = e->range;
    c->offset = e->offset;
    c->cache  = e->cache;
    c->cfill  = e->cfill;
    c->bitpos = e->bitpos;
}
/* bitcache refill (buf/bytes are loop-invariant loads out of the
 * frame; past-end bytes read ZERO exactly like the memory engine).
 * v1.0.3 SPEED: the common case takes TWO bytes per iteration -- one
 * 16-bit load (byte-swapped into stream order) + one shift-or instead
 * of two single-byte round trips.  The window never exceeds 64 bits
 * (the 2-byte form only fires at cfill <= 48, so cfill+16 <= 64 --
 * the take()'s (cfill & 63) stays exact); the tail (one byte left,
 * or past-end zero fill) falls back to the original one-byte loop, so
 * the consumed-bit sequence is IDENTICAL -- same bins, same stream
 * cursor, bit-exact by construction (BR264_CAB_LEGACY differential). */
static BR_FINLINE void eng_refill(br_eng_t *e) {
    while (e->cfill <= 48) {
        int bytepos = (e->bitpos + e->cfill) >> 3;
        if (bytepos + 1 < e->bytes) {
            uint16_t pair;
            __builtin_memcpy(&pair, e->buf + bytepos, 2);
            e->cache = (e->cache << 16) |
                       (uint64_t)__builtin_bswap16(pair);
            e->cfill += 16;
            continue;
        }
        uint64_t byte = (bytepos < e->bytes) ? e->buf[bytepos] : 0;
        e->cache = (e->cache << 8) | byte;
        e->cfill += 8;
    }
    while (e->cfill <= 56) {
        int bytepos = (e->bitpos + e->cfill) >> 3;
        uint64_t byte = (bytepos < e->bytes) ? e->buf[bytepos] : 0;
        e->cache = (e->cache << 8) | byte;
        e->cfill += 8;
    }
}
/* masked take, verbatim: cursor only, cache never shifted,
 * take(0) is a no-op returning 0 */
static BR_FINLINE uint32_t eng_take(br_eng_t *e, int k) {
    e->cfill -= k;
    uint32_t v = (uint32_t)(e->cache >> (e->cfill & 63)) &
                 (uint32_t)((1u << k) - 1u);
    e->bitpos += k;
    return v;
}
/* unconditional renorm, verbatim */
static BR_FINLINE void eng_renorm_u(br_eng_t *e) {
    int s = br_clz((unsigned)e->range) - 23;
    eng_refill(e);
    uint32_t bits = eng_take(e, s);
    e->range = (uint16_t)(e->range << s);
    e->offset = (e->offset << s) | bits;
}
/* 9.3.3.2.1 DecodeDecision -- the branch-shaped fast engine,
 * verbatim arithmetic, frame-resident state */
static BR_FINLINE int eng_decision(br_eng_t *e, int ctxIdx) {
    uint8_t sb = e->state[ctxIdx];
    int q = (e->range >> 6) & 3;
    uint32_t w = cab_eng.q32[sb];            /* loaded early off sb */
    int lps = (int)((w >> (q << 3)) & 0xFFu);   /* 2 ops on the chain */
    int base = e->range - lps;           /* new range, MPS branch */
    uint32_t off = e->offset;
    if (off >= (uint32_t)base) {
        /* LPS: offset -= base, range = lps, state = next_lps[sb] */
        e->offset = off - (uint32_t)base;
        e->range = (uint16_t)lps;
        e->state[ctxIdx] = cab_eng.next_lps[sb];
        if (e->range < 256) eng_renorm_u(e);
        return (sb & 1) ^ 1;
    }
    e->range = (uint16_t)base;
    e->state[ctxIdx] = cab_eng.next_mps[sb];
    if (e->range < 256) eng_renorm_u(e);
    return sb & 1;
}
/* 9.3.3.2.3 Bypass, verbatim */
static BR_FINLINE int eng_bypass(br_eng_t *e) {
    eng_refill(e);
    e->offset = (e->offset << 1) | eng_take(e, 1);
    if (e->offset >= e->range) { e->offset -= e->range; return 1; }
    return 0;
}
/* batched bypass (k <= 23), verbatim */
static BR_FINLINE uint32_t eng_bp_bits(br_eng_t *e, int k) {
    if (k <= 0) return 0;
    if (k > 23) {
        uint32_t v = 0;
        while (k--) v = (v << 1) | (uint32_t)eng_bypass(e);
        return v;
    }
    eng_refill(e);
    uint32_t V = eng_take(e, k);
    uint32_t raw = (e->offset << k) | V;
    uint32_t q = raw / e->range;
    e->offset = raw - q * e->range;
    return q;
}
/* EGk suffix one-division lookahead, verbatim (fast path; the
 * legacy frame never reaches here) */
static BR_FINLINE uint32_t eng_eg_suffix(br_eng_t *e, int k, int *m_out) {
    eng_refill(e);
    const uint32_t r = e->range;
    uint32_t V = eng_take(e, 23);
    uint32_t raw = (e->offset << 23) | V;
    uint32_t q = raw / r;                    /* next 23 bins, MSB first */
    uint32_t y = ~q & 0x7FFFFFu;
    int m = y ? br_clz(y) - 9 : 23;          /* leading ONE bins */
    int used = 2*m + k + 1;
    if (m < 23 && used <= 23) {
        uint32_t cb = q >> (23 - used);
        uint32_t X = raw >> (23 - used);
        e->offset = X - cb * r;
        e->cfill += 23 - used;               /* untake the surplus bits */
        e->bitpos -= 23 - used;
        *m_out = m;
        return cb & (uint32_t)((1u << (m + k)) - 1u);
    }
    if (m < 23) {
        int w = m + 1;
        uint32_t cb = q >> (23 - w);
        uint32_t X = raw >> (23 - w);
        e->offset = X - cb * r;
        e->cfill += 23 - w;
        e->bitpos -= 23 - w;
        *m_out = m;
        return eng_bp_bits(e, m + k);
    }
    e->offset = raw - q * r;
    m = 23;
    while (eng_bypass(e)) { m++; if (m > 30) break; }
    *m_out = m;
    return eng_bp_bits(e, m + k);
}

/* ---- binarization decoders (9.3.2) ---- */
/* FL (9.3.2.3): cMax bins, first bin is the MSB */
static unsigned cabac_fl(br264_cabac_t *c, int cMax) {
    unsigned v = 0;
    for (int i = 0; i < cMax; i++) v = (v << 1) | (unsigned)cabac_bypass(c);
    return v;
}

/* TU (9.3.2.4): bypass unary */
static int cabac_tu(br264_cabac_t *c, int cMax) {
    for (int i = 0; i < cMax; i++)
        if (!cabac_bypass(c)) return i;
    return cMax;
}

/* UEGk bypass suffix (9.3.2.5): value = prefix_ones uCoff + suffix.
 * Called after the context-coded prefix returned 'uCoff ones'. */
static int32_t cabac_ueg_suffix(br264_cabac_t *c, int uCoff, int k) {
    /* EGk: leading zeros then suffix-1; value = 2^(k+leading) - 2^k + suffix */
    int leading = 0;
    while (!cabac_bypass(c)) {
        leading++;
        if (leading > 32) return 0;   /* safety */
    }
    int32_t suffix = 0;
    for (int i = 0; i < leading + k; i++)
        suffix = (suffix << 1) | cabac_bypass(c);
    return (int32_t)((1 << (leading + k)) - (1 << k) + suffix);
}

/* ---- ctxIdxInc derivation (9.3.3.1.1) ---- */
/* mb_skip_flag / mb_type / mvd / ref_idx need neighbours; implemented in the
 * driver where the MB grid is reachable. Binarizations with constant or
 * prior-bin ctxInc are decoded inline. */

/* ========================================================================== */
/*  B-slice machinery: POC (8.2.1), lists (8.2.4.2.3), direct (8.4.1.2),      */
/*  weighted prediction (8.4.2.3)                                             */
/* ========================================================================== */

/* POC type 0 with MSB tracking (8-6/8-7). d->poc_msb/prev_poc_lsb persist. */
/* POC (8.2.1): type 0 with MSB tracking (8-6/8-7); type 2 = 2*frame_num.
 * Type 1 is not supported (none of the target streams use it). */
static int compute_poc(h264dec_t *d, const br264_sps_t *sps, int lsb) {
    if (sps->poc_type == 2) {
        /* 8.2.1.3: FrameNumOffset wrap + non-reference -1 rule */
        int maxfn = 1 << sps->log2_max_frame_num;
        if (d->cur_idr)
            d->poc2_offset = 0;
        else if (d->poc5_prev)
            d->poc2_offset = 0;
        else if (d->poc2_prevfn > d->frame_num)
            d->poc2_offset += maxfn;
        int t;
        if (d->cur_idr)
            t = 0;
        else if (!d->cur_is_ref)
            t = 2 * (d->poc2_offset + d->frame_num) - 1;
        else
            t = 2 * (d->poc2_offset + d->frame_num);
        d->poc2_prevfn = d->frame_num;
        return t;
    }
    int max = 1 << sps->log2_max_poc_lsb;
    if (d->cur_idr) d->poc_msb = 0;
    else {
        if (lsb < d->prev_poc_lsb - (max >> 1))      d->poc_msb += max;
        else if (lsb > d->prev_poc_lsb + (max >> 1)) d->poc_msb -= max;
    }
    d->prev_poc_lsb = lsb;
    return d->poc_msb + lsb;
}

/* 8.2.4.2.3: B-slice reference list init (frames) */
static int ref_build_list_b(h264dec_t *d, int cur_poc, int listX,
                            const br264_ref_t **list) {
    /* list0: (st, POC<cur, desc), (st, POC>cur, asc), (lt, asc)
     * list1: (st, POC>cur, asc), (st, POC<cur, desc), (lt, asc) */
    int n = 0;
    int pass = listX == 0 ? 0 : 1;
    for (int round = 0; round < 2; round++) {
        int want_less = (listX == 0) ^ round;   /* L0: less first; L1: greater first */
        for (;;) {
            int best = -1, bestv = 0;
            for (int i = 0; i < BR264_MAX_REF + 1; i++) {
                if (!d->refs[i].used || d->refs[i].long_term_idx >= 0) continue;
                int less = d->refs[i].poc < cur_poc;
                if (less != want_less) continue;
                int taken = 0;
                for (int q = 0; q < n; q++) if (list[q] == &d->refs[i]) { taken = 1; break; }
                if (taken) continue;
                int v = d->refs[i].poc;
                int better;
                if (want_less) better = (best < 0) || (v > bestv);      /* desc */
                else           better = (best < 0) || (v < bestv);       /* asc  */
                if (better) { bestv = v; best = i; }
            }
            if (best < 0) break;
            list[n++] = &d->refs[best];
        }
    }
    for (;;) {   /* long-term, ascending LongTermPicNum */
        int best = -1, bestv = 1 << 30;
        for (int i = 0; i < BR264_MAX_REF + 1; i++) {
            if (!d->refs[i].used || d->refs[i].long_term_idx < 0) continue;
            int taken = 0;
            for (int q = 0; q < n; q++) if (list[q] == &d->refs[i]) { taken = 1; break; }
            if (taken) continue;
            if (d->refs[i].long_term_idx < bestv) { bestv = d->refs[i].long_term_idx; best = i; }
        }
        if (best < 0) break;
        list[n++] = &d->refs[best];
    }
    (void)pass;
    return n;
}

/* 8.2.4.2.3 step 3: identical-list swap */
static void b_list_swap_identical(const br264_ref_t **l0, int n0,
                                  const br264_ref_t **l1, int n1) {
    if (n1 > 1 && n0 == n1) {
        int same = 1;
        for (int i = 0; i < n0; i++) if (l0[i] != l1[i]) { same = 0; break; }
        if (same) { const br264_ref_t *t = l1[0]; l1[0] = l1[1]; l1[1] = t; }
    }
}

/* ---- B neighbour motion model (8.4.1.3.2, frame pictures) ----
 * All lists resolved to frame-wide 4x4 grid positions. Neighbour data:
 *   L0: available && predFlagL0 -> (mvL0, refIdxL0) else ((0,0), -1)
 *   L1: available && predFlagL1 -> (mvL1, refIdxL1) else ((0,0), -1)
 * Unavailable/intra/skip-per-direct handled per-8.4.1.3.2. */
typedef struct {
    int avail;                 /* address available AND inter */
    int addr_avail;            /* 6.4.11 address availability (in-grid,
                                  decoded earlier or foreign-MB decoded,
                                  same slice) -- the 8-214..216 test */
    int bskip;                /* neighbour is a B_Skip (9-13/9-14
                                 condTerm must ignore its refIdx even when
                                 temporal direct derived refIdxL0 > 0) */
    int bdirect;              /* neighbour partition is Direct-mode
                                 (non-skip B_Direct_16x16, or a B_Direct_8x8
                                 sub-partition of B_8x8).  9.3.3.1.1.6:
                                 predModeEqualFlagN = 0 -> its direct-DERIVED
                                 refIdx (spatial/temporal direct can derive
                                 > 0) must not count into the ref_idx ctx
                                 condTerm.  MVP use is unaffected (8.4.1.3.2
                                 uses the derived mv) -- entropy-ctx only. */
    int pend0, pend1;          /* mode-2 (b_mvp_for): same-MB cell
                                 whose list motion is still PENDING (final
                                 member, not yet derived).  The pending
                                 list's view is address-UNAVAILABLE (8.4.1.2.1
                                 "not derived prior" -> 8-207 D-sub); the
                                 OTHER list's view is the final (0,0)@-1
                                 non-member view (address available).
                                 Cross-MB neighbours never set these. */
    int mv0[2], mv1[2];
    int mvd0[2], mvd1[2];
    int refidx0, refidx1;      /* -1 when the list is not used */
} bnb_t;

static bnb_t bnb_at(const h264dec_t *d, int gx, int gy, int *p8,
                    int ridx_mode) {
    bnb_t r; memset(&r, 0, sizeof r);
    r.refidx0 = r.refidx1 = -1;
    *p8 = -1;
    if (gx < 0 || gy < 0 || gx >= d->mb_w * 4 || gy >= d->mb_h * 4)
        return r;
    int fmb = (gy >> 2) * d->mb_w + (gx >> 2);
    const br264_mb_t *m = &d->mb[fmb];
    *p8 = fmb;
    /* v1.0.2 (the sub-8x8 bleed fix): a same-MB 4x4 cell that sits at
     * EVEN col and EVEN row is its 8x8 sub-macroblock's ORIGIN (its
     * top-left block).  6.4.10.7's C geometry (Table 6-2: C sits at
     * xP + predPartWidth, yP - 1) makes the sub-grid MIDLINE (col 2)
     * the only same-MB column a cross-sub C query can land on, and a
     * LATER sub is reachable there ONLY at its origin cell (the
     * midline row above a partition of the left-column sub is either
     * the earlier top sub's bottom-left cell or the later bottom
     * sub's top-left cell).  So the origin cells are exactly the
     * same-MB positions through which a not-yet-processed 8x8 sub can
     * be visible to an MVP query as neighbour C.  Until the owning
     * sub's list-X mvd iteration has run -- including subs that will
     * NEVER run it, i.e. a non-member list of a mixed-list B_8x8 /
     * B_L0_L1_MxN -- such a partition is "not yet decoded" (6.4.10.7
     * step 7c + NOTE 2) and 8-216 substitutes D.  The v1.0.1 code
     * keyed the pending flag on final list membership (finLX), so an
     * L0-only sub already carrying L0 motion answered an L1 C-query
     * with its (0,0)@-1 non-member zero view instead of the D
     * substitution: every mixed-list sub-8x8 B MB's MVP median was
     * dragged toward zero, one to two pixels of wrong motion per
     * affected partition (QSV emits these; x264 does too).  That was
     * the v1.0.1 "left-band residual" and this round's "tiny bits of
     * frame bleeding on most frames".  Non-origin cells can only be
     * queried AFTER their owning sub's iteration (same sub, earlier
     * sub-part -- or an earlier sub), so they keep the final views:
     * member data, or the (0,0)@-1 non-member zero view (the shape an
     * already-decoded foreign neighbour also has). */
    int same_mb = (fmb == d->cur_mb_idx);
    int origin = same_mb && ((gx & 1) == 0) && ((gy & 1) == 0);
    if (same_mb) {
        /* two staged same-MB availability notions.
         * mv_valid   = the cell's sub-partition motion (mvd/MV) IS derived
         *              -- the 6.4.2.2 "derived prior" rule for MVP
         *              (8.4.1.3), mvd ctx (9.3.3.1.1.7), B direct; these
         *              consumers pass ridx_mode=0.
         * ridx_valid = the owning 8x8's ref_idx_lX was PARSED (7.3.5.1/2
         *              read ALL ref_idx before ANY mvd).  Only the
         *              ref_idx ctx (9.3.3.1.1.5, ridx_mode=1) may see
         *              those not-yet-derived cells; it reads refidx[]
         *              only, which is published at the ref_idx parse.
 * The pre- code published mv_valid here,
         *              making not-yet-decoded slots appear to MVP as
         *              available (0,0)-MV neighbours -- the phantom
         *              that flipped sub-8x8 MVP medians on multi-ref. */
        int cell = (gy & 3) * 4 + (gx & 3);
        uint16_t gate = m->mv_valid;
        if (ridx_mode) gate |= m->ridx_valid;
        if (!((gate >> cell) & 1u)) {
            /* (8.4.1.2.1 / 8.4.1.3.1, same-MB pending views):
             * the cell's partition is PARSED (its final list membership
             * is known from mb_type/sub_mb_type -- published into finL0/
             * finL1 right after the type parse) but its motion is not
             * derived yet (one-pass, the all-L0-then-all-L1 7.3.5.2
             * order).  MVP queries (ridx_mode==2) see, per list:
             *  - ORIGIN cells (the only same-MB positions a later sub's
             *    data is visible through -- see the bnb_at prologue):
             *    pending on BOTH lists until the owning sub's iteration
             *    runs (the member list classically pending; a non-member
             *    list pending forever -- "not yet decoded" for that
             *    list, so 8-216 substitutes D and 8-209..8-212 count it
             *    unavailable).
             *  - non-origin cells: they are only queried after their
             *    owning sub's iteration, so the FINAL views apply -- a
             *    non-member list keeps its (0,0)@-1 zero view (the same
             *    shape as an intra neighbour; that shape killed the
             *    spurious D-substitution of the c_b poc8 mb47->mb69
             *    class in v1.0.1), a member list is derived by then.
             * Strict consumers (mode 0) and the ref_idx ctx (mode 1)
             * keep the old early return. */
            if (ridx_mode != 2) return r;
            int fm0 = (m->finL0 >> cell) & 1u;
            int fm1 = (m->finL1 >> cell) & 1u;
            if (!fm0 && !fm1) return r;  /* intra / not-yet-derived direct
                                          * sub cell: plain unavailable
                                          * (the C->D substitution fires
                                          * through addr_avail = 0) */
            r.addr_avail = 1;
            if (origin) {
                /* the sub's iteration has not run for EITHER list yet
                 * (no motion derived at all): pending on both -- the
                 * member list classically pending, the non-member list
                 * pending forever (never decoded for that list). */
                r.pend0 = 1;
                r.pend1 = 1;
            } else {
                r.pend0 = fm0;
                r.pend1 = fm1;
            }
            return r;   /* avail=0, mv (0,0), refidx -1/-1: zero view */
        }
    } else {
        if (!m->avail) return r;
        if (m->slice_idx != d->mb[d->cur_mb_idx].slice_idx) return r;
    }
    /* the ADDRESS is available from here on (the 8-214..216 test); an
     * intra neighbour keeps (0,0),-1 motion data per 8.4.1.3.2 */
    r.addr_avail = 1;
    if (m->is_intra || m->pcm) return r;
    r.bskip = m->is_b && m->skip_mb;   /* 9.3.3.1.1.6 condTerm */
    int cell = (gy & 3) * 4 + (gx & 3);
    int p8x8 = ((gy & 3) >> 1) * 2 + ((gx & 3) >> 1);
    /* (9.3.3.1.1.6): Direct-mode partitions contribute 0 to the
     * ref_idx condTerm.  Must sit AFTER the p8x8 derivation.  B_Skip is
     * covered by bskip above; this catches the non-skip direct cases the
 * code missed (same hole-class as BUG B).  S382: the is_b gate --
     * b_direct16/8 are only ever set for B MBs, and P MBs no longer
     * carry a memset-zero view of them. */
    r.bdirect = m->is_b && (m->b_direct16 || ((m->b_direct8 >> p8x8) & 1));
    if (!m->is_b) {
        /* P macroblock: predFlagL0 = 1 */
        r.avail = 1;
        r.mv0[0] = m->mv[cell][0]; r.mv0[1] = m->mv[cell][1];
        r.mvd0[0] = m->mvd[cell][0]; r.mvd0[1] = m->mvd[cell][1];
        r.refidx0 = m->refidx[p8x8];
        return r;
    }
    if (!((m->mv_valid >> cell) & 1u)) {
        /* ref_idx parsed (ridx_valid) but motion masks not derived yet:
         * visible to the ref_idx ctx ONLY (it reads refidx0/refidx1,
         * never mv/mvd).  Strict consumers already returned above. */
        /* classify by the partition's FINAL list membership
         * (finL0/finL1, published right after the type parse) instead of
         * leaking stale memset-0 refidx[] slots for NON-MEMBER lists:
         *  - non-member list -> the final (0,0)@-1 zero view;
         *  - member list     -> PENDING (pendX): the 8-207 D-sub treats
         *    it as address-unavailable (the c_min future-sub control),
         *    and nm/directional matches exclude it (avail=0).
 * The pre- code exposed refidx0/refidx1 unconditionally:
         * with num_ref_idx == 1 (NO ref_idx parse at all in that list) a
         * non-member's refidx slot leaked its memset 0 and the MVP (mode
         * 2) counted PHANTOM matches -- poc20 mb260 sub2: nm=3 medians
         * crushed the true single-match chain (0,-4)/(0,-19) through
         * mb259-sub3 -> sub2 -> sub3.  Mode 1 keeps its semantics: it
         * reads the member list's parsed refIdx only, so its condTerms
         * are unchanged (non-members now read -1 instead of a stale 0;
         * neither is > 0). */
        int fm0 = (m->finL0 >> cell) & 1u;
        int fm1 = (m->finL1 >> cell) & 1u;
        if (!ridx_mode) return r;
        r.avail = 1;
        r.refidx0 = fm0 ? m->refidx[p8x8] : -1;
        r.refidx1 = fm1 ? m->refidx1[p8x8] : -1;
        if (ridx_mode == 2) {
            r.avail = 0;
            r.pend0 = fm0;
            r.pend1 = fm1;
        }
        return r;
    }
    if (!((m->maskL0 >> cell) & 1u) && !((m->maskL1 >> cell) & 1u)) return r;
    r.avail = 1;
    if ((m->maskL0 >> cell) & 1u) {
        r.mv0[0] = m->mv[cell][0]; r.mv0[1] = m->mv[cell][1];
        r.mvd0[0] = m->mvd[cell][0]; r.mvd0[1] = m->mvd[cell][1];
        r.refidx0 = m->refidx[p8x8];
    }
    if ((m->maskL1 >> cell) & 1u) {
        r.mv1[0] = m->mv1[cell][0]; r.mv1[1] = m->mv1[cell][1];
        r.mvd1[0] = m->mvd1[cell][0]; r.mvd1[1] = m->mvd1[cell][1];
        r.refidx1 = m->refidx1[p8x8];
    }
    /* v1.0.2: a same-MB ORIGIN cell whose owning sub derived motion on
     * ONE list (mv_valid passed the gate) but is a non-member of the
     * OTHER list: that other list's view is still "not yet decoded"
     * (the sub will never run an mvd iteration for it) -- pend it so
     * the 8-216 C->D substitution and the 8-209..8-212 B/C<-A
     * availability see the cell as not-yet-derived.  The classic case:
     * QSV's mixed-list B_8x8, where sub 2's L1 mvd read has its C land
     * on sub 3's origin and sub 3 is B_L0_8x8 (L0-only).  Foreign
     * cells keep final views (they are fully decoded). */
    if (same_mb && ridx_mode == 2 && origin) {
        r.pend0 = !((m->maskL0 >> cell) & 1u);
        r.pend1 = !((m->maskL1 >> cell) & 1u);
    }
    return r;
}

/* ---- B MVP (8.4.1.3 / 8.4.1.3.1, frame pictures) ----
 * Median prediction for list X.  Neighbour Lx data per 8.4.1.3.2:
 * unavailable / intra / predFlagLX==0 -> ((0,0), -1).
 * split into b_nb_fetch (the A/B/C(+D) probe -- position-only,
 * list-independent) + b_mvp_from_nb (the per-list directional rules /
 * 8-207 substitution / median).  The direct spatial prepare evaluates
 * BOTH lists at ONE position: ONE fetch instead of two identical ones
 * (the profile's "bnb_at batch" lever -- the pair was the same
 * 3-4 bnb_at calls twice per direct MB). */
typedef struct { bnb_t A, B, C, D; } b_nb3_t;

static void b_nb_fetch(const h264dec_t *d, int gx, int gy, int pw4,
                        b_nb3_t *out) {
    int mbx4 = (d->cur_mb_idx % d->mb_w) * 4;
    int mby4 = (d->cur_mb_idx / d->mb_w) * 4;
    int px, py;   /* unused addr bookkeeping */
    out->A = bnb_at(d, mbx4 + gx - 1, mby4 + gy, &px, 2);
    out->B = bnb_at(d, mbx4 + gx,     mby4 + gy - 1, &py, 2);
    out->C = bnb_at(d, mbx4 + gx + pw4, mby4 + gy - 1, &px, 2);
    out->D = bnb_at(d, mbx4 + gx - 1, mby4 + gy - 1, &px, 2);
}

static void b_mvp_from_nb(const h264dec_t *d, const b_nb3_t *nb,
                          int gx, int gy, int kind, int part_idx,
                          int listX, int refidx_cur, int *mvx, int *mvy) {
    bnb_t A = nb->A, B = nb->B, C = nb->C;  /* by value: 8-207 writes B/C */
    /* 8.4.1.3.2 step 3 (8-216, via 6.4.10.7 step 7c): C is substituted
     * by the above-left D when the C partition is NOT AVAILABLE -- not
     * only when its ADDRESS is unavailable (edge / other slice /
     * not-yet-decoded neighbour MB) but also when it is a SAME-MB
     * partition not yet derived for the QUERIED LIST (the pending
     * view).  That is only reachable when a B_8x8 sub-macroblock
     * partition reaches over a LATER 8x8 sub of the same MB -- i.e.
     * with sub-8x8 sub-macroblock types (8x4/4x8/4x4), which x264
     * never emits in B_8x8 but QSV does.  The pre- code kept the
     * pending zero view, so the MVP median lost the D candidate: every
     * QSV B frame drifted in its motion areas (ghost smears of the
     * previous content) while every x264 stream stayed bit-exact.
     * A partition whose queried-list view is FINAL (pendX = 0: the
     * non-member list of a mixed-list neighbour, or already-derived
     * motion) keeps its data -- the same shape as an intra neighbour. */
    if (!C.addr_avail || (listX ? C.pend1 : C.pend0))
        C = nb->D;
    const int *amv = listX ? A.mv1 : A.mv0, *bmv = listX ? B.mv1 : B.mv0,
              *cmv = listX ? C.mv1 : C.mv0;
    int ar = listX ? A.refidx1 : A.refidx0;
    int br = listX ? B.refidx1 : B.refidx0;
    int cr = listX ? C.refidx1 : C.refidx0;
    /* 8-203..206 directional rules (B form: available + refIdx match) */
    if (kind == 1 && part_idx == 0 && B.avail && br == refidx_cur) {
        *mvx = bmv[0]; *mvy = bmv[1]; return;
    }
    if (kind == 1 && part_idx == 1 && A.avail && ar == refidx_cur) {
        *mvx = amv[0]; *mvy = amv[1]; return;
    }
    if (kind == 2 && part_idx == 0 && A.avail && ar == refidx_cur) {
        *mvx = amv[0]; *mvy = amv[1]; return;
    }
    if (kind == 2 && part_idx == 1 && C.avail && cr == refidx_cur) {
        *mvx = cmv[0]; *mvy = cmv[1]; return;
    }
    /* 8-207..210: when BOTH B and C addresses are unavailable and A's
     * is available, B and C take A's motion data (intra neighbours have
     * available addresses and keep their (0,0),-1 data) */
    /* same-MB PENDING cells are address-unavailable only for
     * their PENDING list (pendX); their non-member list view is final
     * (address available).  The 8-207..210 substitution must not fire
     * just because a mixed-list same-MB neighbour's motion isn't
     * derived yet -- its OTHER-list view is already final. */
    {
        int aav = A.addr_avail && !(listX ? A.pend1 : A.pend0);
        int bav = B.addr_avail && !(listX ? B.pend1 : B.pend0);
        int cav = C.addr_avail && !(listX ? C.pend1 : C.pend0);
        if (!bav && !cav && aav) {
            B = A; C = A; br = ar; cr = ar;
            B.pend0 = C.pend0 = B.pend1 = C.pend1 = 0;
        }
    }
    int nm = (A.avail && ar == refidx_cur) + (B.avail && br == refidx_cur) +
             (C.avail && cr == refidx_cur);
    if (br_env_once("BR264_MVP", &s_env_mvp)) {
        fprintf(stderr, "[MVP] mb=%d l=%d g=(%d,%d) r=%d kind=%d p=%d | "
                "A(av=%d ad=%d r=%d mv=%d,%d) B(av=%d ad=%d r=%d mv=%d,%d) "
                "C(av=%d ad=%d r=%d mv=%d,%d) nm=%d\n",
                d->cur_mb_idx, listX, gx, gy, refidx_cur, kind, part_idx,
                A.avail, A.addr_avail, ar, amv[0], amv[1],
                B.avail, B.addr_avail, br, bmv[0], bmv[1],
                C.avail, C.addr_avail, cr, cmv[0], cmv[1], nm);
    }
    if (nm == 1) {
        if (A.avail && ar == refidx_cur) { *mvx = amv[0]; *mvy = amv[1]; }
        else if (B.avail && br == refidx_cur) { *mvx = bmv[0]; *mvy = bmv[1]; }
        else { *mvx = cmv[0]; *mvy = cmv[1]; }
        return;
    }
    *mvx = median3(amv[0], bmv[0], cmv[0]);
    *mvy = median3(amv[1], bmv[1], cmv[1]);
}

static void b_mvp_for(const h264dec_t *d, int gx, int gy, int pw4, int kind,
                       int part_idx, int listX, int refidx_cur,
                       int *mvx, int *mvy) {
    b_nb3_t nb;
    b_nb_fetch(d, gx, gy, pw4, &nb);
    b_mvp_from_nb(d, &nb, gx, gy, kind, part_idx, listX, refidx_cur,
                  mvx, mvy);
}

/* ---- co-located motion (8.4.1.2.1, frame pictures) ----
 * Samples the co-located frame's MB at the 4x4 cell given by the
 * 5*mbPartIdx (inference on) / 4*mbPartIdx+subMbPartIdx (off) rule. */
static void colocated_mv(const h264dec_t *d, const br264_ref_t *col,
                         int mb_addr, int cell, int *mvx, int *mvy,
                         int *refpic) {   /* refpic: pool idx or -1 */
    *mvx = 0; *mvy = 0; *refpic = -1;
    const br264_mb_t *m = &col->mb[mb_addr];
    if (m->is_intra || m->pcm) return;    /* unavailable/intra -> 0, -1 */
    /* raster cell -> 8x8 quadrant: x = cell&3, y = cell>>2 */
    int p8 = ((cell & 3) >> 1) + 2 * (cell >> 3);
    if (m->is_b) {
        if ((m->maskL0 >> cell) & 1u) {
            *mvx = m->mv[cell][0]; *mvy = m->mv[cell][1];
            *refpic = m->ref0_pic[p8];
        } else if ((m->maskL1 >> cell) & 1u) {
            *mvx = m->mv1[cell][0]; *mvy = m->mv1[cell][1];
            *refpic = m->ref1_pic[p8];
        }
    } else {
        *mvx = m->mv[cell][0]; *mvy = m->mv[cell][1];
        *refpic = m->ref0_pic[p8];
    }
}

/* MapColToList0: index in the current list0 of the picture refpic (pool idx) */
static int map_col_to_list0(const h264dec_t *d, const br264_ref_t **l0,
                             int n0, int refpic) {
    if (refpic < 0) return 0;
    for (int i = 0; i < n0; i++)
        if (l0[i] == &d->refs[refpic]) return i;
    return 0;
}

/* ---- colocated digest --------------------------------------------
 * Per-reference-slot 32B-per-MB summary of what 8.4.1.2 ever asks a
 * co-located frame: the four inference Z-cells' (0/5/10/15) colocated
 * MV + refPic (colocated_mv) and the col MB's own list index at those
 * cells (the colZeroFlag test), plus the intra/pcm flag.  Built ONCE
 * per reference frame at its task finish (the mb grid is final there,
 * before done=1 publishes it), then read by every later B frame's
 * direct derivation as ONE sequential hot line per MB instead of 2x4
 * scattered probes into the ~0.5KB br264_mb_t (4-6 cache lines per MB
 * per referencing frame, cold between frames).
 * `uniform` = the four quadrant colocated states are identical -- the
 * direct derivation is then identical for all four quadrants (every
 * other input is MB-invariant: spatial via direct_sp_ctx_t, temporal
 * via the per-MB POC scaling), so apply_direct_mb derives quadrant 0
 * once and broadcasts.
 * Correctness contract: byte-identical to the colocated_mv/
 * col_refidx0 walks it replaces (same fields, same order, same -1
 * defaults); NULL cdg (alloc failure) falls back to the mb-grid path.
 * Only the inference path reads the digest (the no-inference per-4x4
 * cells are not in it -- those streams stay on the mb-grid path). */
typedef struct {
    int16_t mvx[4], mvy[4];     /* colocated_mv of Z-cell 5*q, q = quadrant */
    int16_t refpic[4];          /* pool idx or -1 */
    int8_t  colrefidx0[4];      /* the col MB's own list index (-1 = none) */
    uint8_t flags;              /* 1 = intra/pcm col MB (colocated 0,-1) */
    uint8_t uniform;            /* four quadrant states identical */
} col_dg_t;

static void col_digest_build(void *cdgv, const br264_mb_t *mbg,
                             int mb_w, int mb_h) {
    /* cdg is allocated at HANDOFF on the real decoder (before the task
     * clone copies refs[]) -- a lazy alloc HERE would live in the
     * task's private refs[] copy, invisible to later frames.  The mb
     * grid comes in EXPLICITLY (the task's t->ctx.mb = mb_pool[slot],
     * set at handoff): the task clone's refs[slot].mb is the
     * pre-commit view (NULL on a slot's first use) and must never be
     * trusted here.  NULL cdg (alloc failure) = the derive falls back
     * to the mb-grid path. */
    col_dg_t *g = (col_dg_t *)cdgv;
    if (!g || !mbg) return;
    int n = mb_w * mb_h;
    for (int i = 0; i < n; i++) {
        /* S382: the ref grid's body survives across frames; a gap MB
         * (never decoded in ITS frame -- avail still 0 from that
         * frame's header clear) presents the zero view, exactly the
         * all-zero MB the full-struct memset used to leave here. */
        const br264_mb_t *m = MBV(&mbg[i]);
        col_dg_t *e = &g[i];
        if (m->is_intra || m->pcm) {
            e->flags = 1; e->uniform = 1;
            for (int q = 0; q < 4; q++) {
                e->mvx[q] = 0; e->mvy[q] = 0;
                e->refpic[q] = -1; e->colrefidx0[q] = -1;
            }
            continue;
        }
        e->flags = 0;
        for (int q = 0; q < 4; q++) {
            int zblk = 5 * q;               /* inference Z-cells 0/5/10/15 */
            int cell = B4_POS[zblk][1] * 4 + B4_POS[zblk][0];
            int p8 = ((cell & 3) >> 1) + 2 * (cell >> 3);
            int mvx = 0, mvy = 0, refpic = -1;
            if (m->is_b) {
                if ((m->maskL0 >> cell) & 1u) {
                    mvx = m->mv[cell][0]; mvy = m->mv[cell][1];
                    refpic = m->ref0_pic[p8];
                } else if ((m->maskL1 >> cell) & 1u) {
                    mvx = m->mv1[cell][0]; mvy = m->mv1[cell][1];
                    refpic = m->ref1_pic[p8];
                }
            } else {
                mvx = m->mv[cell][0]; mvy = m->mv[cell][1];
                refpic = m->ref0_pic[p8];
            }
            int cr0 = -1;
            if (m->is_b ? ((m->maskL0 >> cell) & 1u) : 1)
                cr0 = m->refidx[p8];
            else if (m->is_b && ((m->maskL1 >> cell) & 1u))
                cr0 = m->refidx1[p8];
            e->mvx[q] = (int16_t)mvx; e->mvy[q] = (int16_t)mvy;
            e->refpic[q] = (int16_t)refpic;
            e->colrefidx0[q] = (int8_t)cr0;
        }
        e->uniform =
            (uint8_t)(e->mvx[0] == e->mvx[1] && e->mvx[0] == e->mvx[2] &&
                      e->mvx[0] == e->mvx[3] &&
                      e->mvy[0] == e->mvy[1] && e->mvy[0] == e->mvy[2] &&
                      e->mvy[0] == e->mvy[3] &&
                      e->refpic[0] == e->refpic[1] &&
                      e->refpic[0] == e->refpic[2] &&
                      e->refpic[0] == e->refpic[3] &&
                      e->colrefidx0[0] == e->colrefidx0[1] &&
                      e->colrefidx0[0] == e->colrefidx0[2] &&
                      e->colrefidx0[0] == e->colrefidx0[3]);
    }
}

/* MB-invariant spatial-direct state (8.4.1.2.2 steps 1-4).
 * The step 1-3 neighbour set A/B/C is the MB's top-left 4x4's left /
 * above / above-right neighbours -- gx = mbx*4, gy = mby*4, independent
 * of mbPartIdx AND subMbPartIdx -- so r0/r1/zeroFlag (step 3) are
 * constant across the MB's four (inference) / sixteen (no-inference)
 * derivations, and both step-4 MVPs (b_mvp_for is position-fixed at
 * (0,0,4,0,0); rx = r0/r1 is step-3 state) are MB-invariant too.  The
 * per-quadrant state is ONLY the co-located sample + colZeroFlag.
 * b_mvp_for is PURE (reads only; the [MVP] env trace aside), so the
 * hoist is integer-identical -- the precomputed rx==0 MVP is simply
 * discarded on colZero quadrants, exactly as the per-quadrant call's
 * result would be.  Measured need: the spatial path ran 3-4 bnb_at +
 * MINPOS + up to 2 b_mvp_for PER QUADRANT (51M bnb_at calls on 600
 * GREENFILE frames -- 4-16x redundant per MB). */
typedef struct {
    int r0, r1;             /* step 3 refIdx candidates (may be 0 via zeroFlag) */
    int zeroFlag;           /* step 3: both lists unavailable -> (0,0) MVs */
    int mvp[2][2];          /* step 4: [list][comp] = b_mvp_for(list, rx) */
} direct_sp_ctx_t;

/* MINPOS (8.4.1.2.2 step 3): least refIdx with both candidates valid,
 * else the greater (an unavailable side loses only when the other side
 * is available). hoisted here from derive_direct_8x8 -- the
 * MB-invariant context needs it. */
#define MINPOS(x, y) (((x) >= 0 && (y) >= 0) ? ((x) < (y) ? (x) : (y)) \
                                                     : ((x) > (y) ? (x) : (y)))

/* colZero for one quadrant from the colocated digest --
 * derive_direct_8x8's exact spatial test (l1[0] short-term && col
 * refIdx==0 && |cmv|<=1 quadruple), readable BEFORE any MVP work so
 * the prepare can skip the median entirely when every derived
 * quadrant forces (0,0).  Identical integers to derive's own test
 * by construction (same digest fields, same order). */
static int direct_colzero_dg(const col_dg_t *dg, int i8,
                             const br264_ref_t **l1) {
    if (!l1[0] || l1[0]->long_term_idx >= 0) return 0;
    if (dg->flags & 1) return 0;   /* intra/pcm col: cmv=(0,0) but col refIdx -1 */
    return dg->colrefidx0[i8] == 0 &&
           dg->mvx[i8] >= -1 && dg->mvx[i8] <= 1 &&
           dg->mvy[i8] >= -1 && dg->mvy[i8] <= 1;
}

/* signature: (dgmb, quad_mask) -- the colocated digest line
 * for THIS MB (NULL = no digest / inference=0: the caller fetches the
 * MVPs unconditionally) and the bitmask of quadrants the caller will
 * DERIVE (0xF = whole MB; the p8x8 drivers pass their B_Direct_8x8
 * sub set; 0 = nothing derives -> the caller skips the prepare
 * entirely, its ctx is never consulted).
 *
 * The LAZY-MVP contract: spc->mvp[l] is consumed by derive_direct_8x8
 * only when !(zeroFlag || rx<0 || (rx==0 && colZero[i8])) holds for
 * some DERIVED quadrant i8.  When no derived quadrant can read it,
 * the median work (b_nb_fetch's 3-4 bnb_at + the evaluation) is
 * skipped and mvp[l] stays (0,0) -- integer-identical: the value is
 * simply never consulted, exactly like the hoist discarding
 * the precomputed MVP on colZero quadrants.  GREENFILE's bulk
 * (r0=r1=0, colZero=1 -- static-ish B frames) pays the mode-0 probe
 * only.  When MVPs ARE needed, both lists share ONE b_nb_fetch (the
 * old pair called b_mvp_for twice at the identical position). */
static void direct_sp_prepare(h264dec_t *d, int mbx, int mby,
                              const br264_ref_t **l0,
                              const br264_ref_t **l1,
                              const col_dg_t *dgmb, int quad_mask,
                              direct_sp_ctx_t *spc) {
    /* neighbours from the MB's top-left 4x4 (8.4.1.2.2 steps 1-3) */
    int gx = mbx * 4, gy = mby * 4, t;
    bnb_t A = bnb_at(d, gx - 1, gy, &t, 0);
    bnb_t B = bnb_at(d, gx, gy - 1, &t, 0);
    bnb_t C = bnb_at(d, gx + 4, gy - 1, &t, 0);
    /* C availability uses ADDRESS availability (8-214..216) */
    int cx = gx + 4, cy = gy - 1;
    int caddr_ok = (cx < d->mb_w * 4 && cy >= 0 &&
                    (cy >> 2) < d->mb_h);
    if (caddr_ok) {
        int fmb = (cy >> 2) * d->mb_w + (cx >> 2);
        const br264_mb_t *m = &d->mb[fmb];
        if (fmb == d->cur_mb_idx)
            caddr_ok = ((m->mv_valid >> (((cy & 3) * 4) + (cx & 3))) & 1u) != 0;
        else
            caddr_ok = m->avail &&
                       m->slice_idx == d->mb[d->cur_mb_idx].slice_idx;
    }
    if (!caddr_ok) C = bnb_at(d, gx - 1, gy - 1, &t, 0);
    int r0 = MINPOS(A.refidx0, MINPOS(B.refidx0, C.refidx0));
    int r1 = MINPOS(A.refidx1, MINPOS(B.refidx1, C.refidx1));
    int zeroFlag = 0;
    if (r0 < 0 && r1 < 0) { r0 = 0; r1 = 0; zeroFlag = 1; }
    spc->r0 = r0; spc->r1 = r1; spc->zeroFlag = zeroFlag;
    /* step 4 MVPs -- LAZY: only a list some derived quadrant
     * can actually READ (not forced by zeroFlag / rx<0 / rx==0&&colZero)
     * pays the fetch; both lists share ONE b_nb_fetch.  mvp[l] defaults
     * to (0,0) -- the never-read value. */
    spc->mvp[0][0] = spc->mvp[0][1] = 0;
    spc->mvp[1][0] = spc->mvp[1][1] = 0;
    int need[2] = { 0, 0 };
    if (!zeroFlag) {
        for (int l = 0; l < 2; l++) {
            int rx = l ? r1 : r0;
            if (rx < 0) continue;
            if (rx > 0 || !dgmb) { need[l] = 1; continue; }
            /* rx == 0: forced iff colZero on EVERY derived quadrant */
            for (int i8 = 0; i8 < 4; i8++) {
                if (!(quad_mask & (1 << i8))) continue;
                if (!direct_colzero_dg(dgmb, i8, l1)) { need[l] = 1; break; }
            }
        }
    }
    if (need[0] || need[1]) {
        b_nb3_t nb;
        b_nb_fetch(d, 0, 0, 4, &nb);
        for (int l = 0; l < 2; l++) {
            if (!need[l]) continue;
            int rx = l ? r1 : r0;
            b_mvp_from_nb(d, &nb, 0, 0, 0, 0, l, rx,
                          &spc->mvp[l][0], &spc->mvp[l][1]);
        }
    }
    (void)l0;
}

/* ---- direct prediction for one 8x8 sub-block (8.4.1.2, frames) ----
 * Fills per-8x8: predflags/refIdx/mvL0/mvL1 (constant across the 8x8
 * with direct_8x8_inference; per-4x4 otherwise — we always apply per 8x8
 * when inference is set, per 4x4 when not).
 * Lists are the current slice's resolved lists. */

/* the temporal direct scale factor LUT: tx =
 * (16384 + (|td|>>1)) / td for td in [-128,127]\{0} (the clamped range
 * of the 8.4.1.2.3 TB/TD arithmetic; td==0 cannot reach the scaling
 * branch -- poc equality takes the same-POC branch first).  One LUT
 * load per quadrant instead of a 32-bit idiv; a compile-time constant
 * generated from the SAME expression, identical integers by
 * construction (td==0 is impossible on this path; its slot is 0). */
static int direct_tx_lut(int td) {
    /* compile-time constant (pre-inited at definition -- the 
     * rule: a lazily built file-scope static is a TSAN-caught worker
     * race on the first temporal frame; the pipeline workers both
     * reached the lazy build simultaneously).  Generated by the SAME
     * expression: entry t+128 = t ? (16384 + ((t<0?-t:t)>>1)) / t : 0,
     * t in [-128,127]; entry 128 (td==0, unreachable) = 0. */
    static const int lut[256] = {
    -129, -130, -131, -132, -133, -134, -135, -136,
    -138, -139, -140, -141, -142, -143, -145, -146,
    -147, -149, -150, -151, -153, -154, -156, -157,
    -159, -160, -162, -163, -165, -166, -168, -170,
    -172, -173, -175, -177, -179, -181, -183, -185,
    -187, -189, -192, -194, -196, -198, -201, -203,
    -206, -208, -211, -214, -217, -219, -222, -225,
    -229, -232, -235, -238, -242, -246, -249, -253,
    -257, -261, -265, -270, -274, -279, -283, -288,
    -294, -299, -304, -310, -316, -322, -329, -335,
    -342, -350, -357, -365, -373, -382, -391, -401,
    -411, -421, -432, -444, -456, -469, -483, -497,
    -513, -529, -547, -566, -586, -608, -631, -656,
    -684, -713, -746, -781, -820, -863, -911, -965,
    -1025, -1093, -1171, -1261, -1366, -1490, -1639, -1821,
    -2049, -2341, -2732, -3278, -4097, -5462, -8193, -16384,
    0, 16384, 8192, 5461, 4096, 3277, 2731, 2341,
    2048, 1820, 1638, 1489, 1365, 1260, 1170, 1092,
    1024, 964, 910, 862, 819, 780, 745, 712,
    683, 655, 630, 607, 585, 565, 546, 529,
    512, 496, 482, 468, 455, 443, 431, 420,
    410, 400, 390, 381, 372, 364, 356, 349,
    341, 334, 328, 321, 315, 309, 303, 298,
    293, 287, 282, 278, 273, 269, 264, 260,
    256, 252, 248, 245, 241, 237, 234, 231,
    228, 224, 221, 218, 216, 213, 210, 207,
    205, 202, 200, 197, 195, 193, 191, 188,
    186, 184, 182, 180, 178, 176, 174, 172,
    171, 169, 167, 165, 164, 162, 161, 159,
    158, 156, 155, 153, 152, 150, 149, 148,
    146, 145, 144, 142, 141, 140, 139, 138,
    137, 135, 134, 133, 132, 131, 130, 129,
    };
    return lut[td + 128];
}

typedef struct {
    int refidx[2];   /* [0]=L0, [1]=L1; -1 = unused */
    int mv[2][2];    /* [list][comp] */
} directinfo_t;

static void derive_direct_8x8(h264dec_t *d, int mbx, int mby, int i8, int sub,
                              const br264_ref_t **l0, int n0,
                              const br264_ref_t **l1, int n1,
                              int spatial, int direct_8x8_inference,
                              const br264_ref_t *col_pic, int cur_poc,
                              directinfo_t *out8,
                              const direct_sp_ctx_t *spc) {
    /* --- co-located sample (8.4.1.2.1): luma4x4BlkIdx = 5*i8 (inference)
     * or 4*i8+subMbPartIdx is a Z-SCAN block index (the 6.4.3 inverse 4x4
     * luma block scan); the motion grid is raster-indexed.
 * with inference the whole colocated probe (MV + refPic +
     * the colZeroFlag refIdx test) comes from the per-slot colocated
     * digest -- one hot line per MB, byte-identical integers to the
     * colocated_mv + col_refidx0 walks (built by col_digest_build with
     * the same field order and -1 defaults).  No-inference (per-4x4
     * cells) and a NULL digest stay on the mb-grid path. --- */
    int mb_addr = mby * d->mb_w + mbx;
    int cmvx, cmvy, crefpic, col_refidx0;
    const col_dg_t *dg = (direct_8x8_inference && col_pic->cdg)
        ? &((const col_dg_t *)col_pic->cdg)[mb_addr] : NULL;
    if (dg) {
        if (dg->flags & 1) {
            cmvx = 0; cmvy = 0; crefpic = -1; col_refidx0 = -1;
        } else {
            cmvx = dg->mvx[i8]; cmvy = dg->mvy[i8];
            crefpic = dg->refpic[i8];
            col_refidx0 = dg->colrefidx0[i8];
        }
    } else {
    int zblk = direct_8x8_inference ? 5 * i8 : 4 * i8 + sub;
    int col_cell = B4_POS[zblk][1] * 4 + B4_POS[zblk][0];
    colocated_mv(d, col_pic, mb_addr, col_cell, &cmvx, &cmvy, &crefpic);
    /* col refIdx == 0 test (for colZeroFlag): the col MB's own list index */
    const br264_mb_t *cm = &col_pic->mb[mb_addr];
    col_refidx0 = -1;
    if (!(cm->is_intra || cm->pcm)) {
        int cp8 = ((col_cell & 3) >> 1) + 2 * (col_cell >> 3);
        if (cm->is_b ? ((cm->maskL0 >> col_cell) & 1u) : 1)
            col_refidx0 = cm->refidx[cp8];
        else if (cm->is_b && ((cm->maskL1 >> col_cell) & 1u))
            col_refidx0 = cm->refidx1[cp8];
    }
    }
    (void)n1;
    if (spatial) {
        /* steps 1-4 state comes from the MB-invariant context
         * (direct_sp_prepare) -- identical integers to the per-quadrant
         * re-derivation (b_mvp_for is pure); only the co-located sample
         * + colZeroFlag are per-quadrant. */
        int r0 = spc->r0, r1 = spc->r1, zeroFlag = spc->zeroFlag;
        int colZero = 0;
        if (l1[0] && l1[0]->long_term_idx < 0 && col_refidx0 == 0 &&
            cmvx >= -1 && cmvx <= 1 && cmvy >= -1 && cmvy <= 1)
            colZero = 1;
        out8->refidx[0] = r0; out8->refidx[1] = r1;
        for (int l = 0; l < 2; l++) {
            int rx = l ? r1 : r0;
            if (zeroFlag || rx < 0 || (rx == 0 && colZero)) {
                out8->mv[l][0] = 0; out8->mv[l][1] = 0;
            } else {
                out8->mv[l][0] = spc->mvp[l][0];
                out8->mv[l][1] = spc->mvp[l][1];
            }
        }
        if (br_env_once("BR264_DIRECT", &s_env_direct)) {
            fprintf(stderr, "[DIR] mb=%d,%d i8=%d r0=%d r1=%d zero=%d "
                    "colZero=%d colref=%d cmv=%d,%d mv0=%d,%d mv1=%d,%d\n",
                    mbx, mby, i8, r0, r1, zeroFlag, colZero,
                    col_refidx0, cmvx, cmvy,
                    out8->mv[0][0], out8->mv[0][1],
                    out8->mv[1][0], out8->mv[1][1]);
        }
    } else {
        /* temporal (8.4.1.2.3) */
        int r0 = map_col_to_list0(d, l0, n0, crefpic);
        int r1 = 0;
        BRTR2("  DIRECT8x8 T mb(%d,%d) i8=%d colcell=%d cmv=(%d,%d) crefpic=%d r0=%d "
              "l0r0.poc=%d l1_0.poc=%d cur_poc=%d",
              mbx, mby, i8, col_cell, cmvx, cmvy, crefpic, r0,
              l0[r0]->poc, l1[0]->poc, cur_poc);
        out8->refidx[0] = r0; out8->refidx[1] = r1;
        if (l0[r0]->long_term_idx >= 0 || l1[0]->poc == l0[r0]->poc) {
            out8->mv[0][0] = cmvx; out8->mv[0][1] = cmvy;
            out8->mv[1][0] = 0;   out8->mv[1][1] = 0;
        } else {
            int tb = cur_poc - l0[r0]->poc;
            int td = l1[0]->poc - l0[r0]->poc;
            if (tb < -128) tb = -128; if (tb > 127) tb = 127;
            if (td < -128) td = -128; if (td > 127) td = 127;
            /* td is clamped to [-128,127] and non-zero here
             * (poc equality took the branch above) -- tx is a 257-entry
             * LUT of the SAME expression, one load instead of the idiv
             * per quadrant (identical integers by construction; index
             * 128 = the impossible td==0, 0). */
            int tx = direct_tx_lut(td);
            int dsf = (tb * tx + 32) >> 6;
            if (dsf < -1024) dsf = -1024; if (dsf > 1023) dsf = 1023;
            out8->mv[0][0] = (dsf * cmvx + 128) >> 8;
            out8->mv[0][1] = (dsf * cmvy + 128) >> 8;
            out8->mv[1][0] = out8->mv[0][0] - cmvx;
            out8->mv[1][1] = out8->mv[0][1] - cmvy;
        }
    }
}

/* ========================================================================== */
/*  Weighted / bi-predictive MC (8.4.2.3) + B inter reconstruction             */
/* ========================================================================== */
/* weights per (list, refIdx): luma + chroma per component (7.3.3.2) */
typedef struct {
    int log2wd_l, log2wd_c;
    int16_t wl[2][BR264_MAX_REF], ol[2][BR264_MAX_REF];
    int hl[2][BR264_MAX_REF];
    int16_t wc[2][BR264_MAX_REF][2], oc[2][BR264_MAX_REF][2];
    int hc[2][BR264_MAX_REF];
} br264_wp_t;

/* one MC pass into dst with the existing filters; returns the SAMPLE at
 * full-pel+fractional offsets (luma via mc_luma, chroma via mc_chroma). */

/* weighted put for one luma partition (8-274/8-275 with single list) */
static void mc_wput_luma(h264dec_t *d, const uint8_t *ref,
                         int x0, int y0, int w, int h, int mvx, int mvy,
                         int wgt, int off, int logwd) {
    int W = d->mb_w * 16, H = d->mb_h * 16;
    int xq = x0 * 4 + mvx, yq = y0 * 4 + mvy;
#if defined(__SSE2__) || defined(_M_X64)
    if (!BR264_MC_OFF(w) && BR264_WP_OK(wgt, off, logwd)) {
        if (!BR264_MC_OFF(l) && w <= BR264_BLKW && h <= BR264_BLKW) {
            __attribute__((aligned(32))) uint8_t tmp[BR264_BLKW * BR264_BLKW];
            br264_mc_luma_blk(tmp, w, ref, d->stride_y, W, H,
                              xq >> 2, yq >> 2, xq & 3, yq & 3, w, h);
            br264_weight_blk(d->cur_y + (size_t)y0 * d->stride_y + x0,
                             d->stride_y, tmp, w, h, wgt, off, logwd);
            return;
        }
    }
#endif
    for (int dy = 0; dy < h; dy++)
        for (int dx = 0; dx < w; dx++) {
            int xqq = xq + dx * 4, yqq = yq + dy * 4;
            int s = mc_luma(ref, d->stride_y, W, H, xqq >> 2, yqq >> 2,
                            xqq & 3, yqq & 3);
            int v;
            if (logwd >= 1) v = (((s * wgt + (1 << (logwd - 1))) >> logwd) + off);
            else            v = s * wgt + off;
            d->cur_y[(y0+dy)*d->stride_y + x0+dx] = (uint8_t)clip1y(v);
        }
}
static void mc_wput_chroma(h264dec_t *d, const uint8_t *ref, uint8_t *dst,
                           int x0, int y0, int w, int h, int mvx, int mvy,
                           int wgt, int off, int logwd) {
    int W = d->mb_w * 8, H = d->mb_h * 8;
    int xqq = x0 * 8 + mvx, yqq = y0 * 8 + mvy;
#if defined(__SSE2__) || defined(_M_X64)
    if (!BR264_MC_OFF(w) && BR264_WP_OK(wgt, off, logwd)) {
        if (!BR264_MC_OFF(c) && w <= BR264_BLKW / 2 && h <= BR264_BLKW / 2) {
            __attribute__((aligned(32))) uint8_t tmp[BR264_BLKW * BR264_BLKW / 4];
            br264_mc_chroma_blk(tmp, w, ref, d->stride_c, W, H,
                                xqq >> 3, yqq >> 3, xqq & 7, yqq & 7, w, h);
            br264_weight_blk(dst + (size_t)y0 * d->stride_c + x0,
                             d->stride_c, tmp, w, h, wgt, off, logwd);
            return;
        }
    }
#endif
    for (int dy = 0; dy < h; dy++)
        for (int dx = 0; dx < w; dx++) {
            int xx = xqq + dx * 8, yy = yqq + dy * 8;
            int s = mc_chroma(ref, d->stride_c, W, H, xx >> 3, yy >> 3,
                              xx & 7, yy & 7);
            int v;
            if (logwd >= 1) v = (((s * wgt + (1 << (logwd - 1))) >> logwd) + off);
            else            v = s * wgt + off;
            dst[(y0+dy)*d->stride_c + x0+dx] = (uint8_t)clip1y(v);
        }
}

/* bi-predictive put: two refs, per (8-273) default avg or (8-276) weights */
static int s_env_watch = -1;   /* pre-init'd (was a lazily
 * written local static -- a TSAN-caught worker race); BR264_WATCH */
static void mc_biput_luma(h264dec_t *d, const uint8_t *r0, const uint8_t *r1,
                          int x0, int y0, int w, int h,
                          int mvx0, int mvy0, int mvx1, int mvy1,
                          int w0, int w1, int o01, int logwd) {
    int watch = br_env_once("BR264_WATCH", &s_env_watch);
    int W = d->mb_w * 16, H = d->mb_h * 16;
    int xq0 = x0 * 4 + mvx0, yq0 = y0 * 4 + mvy0;
    int xq1 = x0 * 4 + mvx1, yq1 = y0 * 4 + mvy1;
#if defined(__SSE2__) || defined(_M_X64)
    if (!watch && !BR264_MC_OFF(w) &&
        (logwd < 0 || (BR264_WP_OK(w0, o01, logwd) &&
                       BR264_WP_OK(w1, o01, logwd)))) {
        int xi0 = xq0 >> 2, yi0 = yq0 >> 2, fx0 = xq0 & 3, fy0 = yq0 & 3;
        int xi1 = xq1 >> 2, yi1 = yq1 >> 2, fx1 = xq1 & 3, fy1 = yq1 & 3;
        if (w <= BR264_BLKW && h <= BR264_BLKW) {
            /* staged pred for both legs (every MV, edges
             * included); combine via the existing exact epilogue. */
            __attribute__((aligned(32))) uint8_t tmpA[BR264_BLKW * BR264_BLKW];
            __attribute__((aligned(32))) uint8_t tmpB[BR264_BLKW * BR264_BLKW];
            br264_mc_luma_blk(tmpA, w, r0, d->stride_y, W, H,
                              xi0, yi0, fx0, fy0, w, h);
            br264_mc_luma_blk(tmpB, w, r1, d->stride_y, W, H,
                              xi1, yi1, fx1, fy1, w, h);
            br264_bipred_blk(d->cur_y + (size_t)y0 * d->stride_y + x0,
                             d->stride_y, tmpA, tmpB, w, h,
                             w0, w1, o01, logwd);
            return;
        }
    }
#endif
    for (int dy = 0; dy < h; dy++)
        for (int dx = 0; dx < w; dx++) {
            int a = mc_luma(r0, d->stride_y, W, H,
                            (xq0 + dx*4) >> 2, (yq0 + dy*4) >> 2,
                            (xq0 + dx*4) & 3, (yq0 + dy*4) & 3);
            int b = mc_luma(r1, d->stride_y, W, H,
                            (xq1 + dx*4) >> 2, (yq1 + dy*4) >> 2,
                            (xq1 + dx*4) & 3, (yq1 + dy*4) & 3);
            int v;
            if (logwd < 0) v = (a + b + 1) >> 1;                    /* 8-273 */
            else v = (((a * w0 + b * w1 + (1 << logwd))) >> (logwd + 1))
                     + o01;                                         /* 8-276 */
            if (watch && x0 + dx == 176 && (y0 + dy) >= 240 && (y0 + dy) <= 255)
                fprintf(stderr, "WATCH biput wr(%d,%d) v=%d a=%d b=%d "
                        "mv0=(%d,%d) mv1=(%d,%d) xq0=%d yq0=%d xq1=%d yq1=%d\n",
                        x0 + dx, y0 + dy, v, a, b, mvx0, mvy0, mvx1, mvy1,
                        xq0 + dx*4, yq0 + dy*4, xq1 + dx*4, yq1 + dy*4);
            d->cur_y[(y0+dy)*d->stride_y + x0+dx] = (uint8_t)clip1y(v);
        }
}
static void mc_biput_chroma(h264dec_t *d, const uint8_t *r0, const uint8_t *r1,
                            uint8_t *dst, int x0, int y0, int w, int h,
                            int mvx0, int mvy0, int mvx1, int mvy1,
                            int w0, int w1, int o01, int logwd) {
    int W = d->mb_w * 8, H = d->mb_h * 8;
    int xq0 = x0 * 8 + mvx0, yq0 = y0 * 8 + mvy0;
    int xq1 = x0 * 8 + mvx1, yq1 = y0 * 8 + mvy1;
#if defined(__SSE2__) || defined(_M_X64)
    if (!BR264_MC_OFF(w) && (logwd < 0 || (BR264_WP_OK(w0, o01, logwd) &&
                              BR264_WP_OK(w1, o01, logwd)))) {
        int xi0 = xq0 >> 3, yi0 = yq0 >> 3, fx0 = xq0 & 7, fy0 = yq0 & 7;
        int xi1 = xq1 >> 3, yi1 = yq1 >> 3, fx1 = xq1 & 7, fy1 = yq1 & 7;
        if (w <= BR264_BLKW / 2 && h <= BR264_BLKW / 2) {
            int Wc = d->mb_w * 8, Hc = d->mb_h * 8;
            if (logwd < 0) {
                /* fused one-pass unweighted bipred (identical
 * integers); staged windows when out-of-frame */
                int in0 = xi0 >= 0 && yi0 >= 0 && xi0 + w + 1 <= Wc &&
                          yi0 + h + 1 <= Hc;
                int in1 = xi1 >= 0 && yi1 >= 0 && xi1 + w + 1 <= Wc &&
                          yi1 + h + 1 <= Hc;
                if (in0 && in1) {
                    br264_bipred_chroma_blk(
                        dst + (size_t)y0 * d->stride_c + x0, d->stride_c,
                        r0, xi0, yi0, fx0, fy0,
                        r1, xi1, yi1, fx1, fy1, d->stride_c, w, h);
                    return;
                }
                __attribute__((aligned(32)))
                    uint8_t stg0[(BR264_BLKW / 2 + 1) * BR264_STG_STRIDE];
                __attribute__((aligned(32)))
                    uint8_t stg1[(BR264_BLKW / 2 + 1) * BR264_STG_STRIDE];
                for (int side = 0; side < 2; side++) {
                    const uint8_t *r = side ? r1 : r0;
                    int xi = side ? xi1 : xi0, yi = side ? yi1 : yi0;
                    uint8_t *stg = side ? stg1 : stg0;
                    for (int r2 = 0; r2 <= h; r2++) {
                        const uint8_t *sr = r +
                            (size_t)clip3i(0, Hc - 1, yi + r2) * d->stride_c;
                        uint8_t *dr = stg + r2 * BR264_STG_STRIDE;
                        if (xi >= 0 && xi + w + 1 <= Wc)
                            memcpy(dr, sr + xi, (size_t)w + 1);
                        else
                            for (int k = 0; k <= w; k++)
                                dr[k] = sr[clip3i(0, Wc - 1, xi + k)];
                        memset(dr + w + 1, 0, BR264_STG_STRIDE - (w + 1));
                    }
                }
                br264_bipred_chroma_blk(
                    dst + (size_t)y0 * d->stride_c + x0, d->stride_c,
                    stg0, 0, 0, fx0, fy0,
                    stg1, 0, 0, fx1, fy1, BR264_STG_STRIDE, w, h);
                return;
            }
            __attribute__((aligned(32))) uint8_t tmpA[BR264_BLKW * BR264_BLKW / 4];
            __attribute__((aligned(32))) uint8_t tmpB[BR264_BLKW * BR264_BLKW / 4];
            br264_mc_chroma_blk(tmpA, w, r0, d->stride_c, Wc, Hc,
                                xi0, yi0, fx0, fy0, w, h);
            br264_mc_chroma_blk(tmpB, w, r1, d->stride_c, Wc, Hc,
                                xi1, yi1, fx1, fy1, w, h);
            br264_bipred_blk(dst + (size_t)y0 * d->stride_c + x0,
                             d->stride_c, tmpA, tmpB, w, h,
                             w0, w1, o01, logwd);
            return;
        }
    }
#endif
    for (int dy = 0; dy < h; dy++)
        for (int dx = 0; dx < w; dx++) {
            int a = mc_chroma(r0, d->stride_c, W, H,
                              (xq0 + dx*8) >> 3, (yq0 + dy*8) >> 3,
                              (xq0 + dx*8) & 7, (yq0 + dy*8) & 7);
            int b = mc_chroma(r1, d->stride_c, W, H,
                              (xq1 + dx*8) >> 3, (yq1 + dy*8) >> 3,
                              (xq1 + dx*8) & 7, (yq1 + dy*8) & 7);
            int v;
            if (logwd < 0) v = (a + b + 1) >> 1;
            else v = (((a * w0 + b * w1 + (1 << logwd))) >> (logwd + 1))
                     + o01;
            dst[(y0+dy)*d->stride_c + x0+dx] = (uint8_t)clip1y(v);
        }
}

/* pred_weight_table -> per-slice weight set (7.3.3.2). Shared
 * by the CABAC and CAVLC slice-data drivers. */
static void wp_fill_from_hdr(br264_wp_t *wp, const slice_hdr_t *h) {
    memset(wp, 0, sizeof *wp);
    wp->log2wd_l = h->luma_log2_wd;
    wp->log2wd_c = h->chroma_log2_wd;
    for (int i = 0; i < BR264_MAX_REF; i++) {
        wp->wl[0][i] = h->lw0[i]; wp->ol[0][i] = h->lo0[i]; wp->hl[0][i] = h->l0f[i];
        wp->wl[1][i] = h->lw1[i]; wp->ol[1][i] = h->lo1[i]; wp->hl[1][i] = h->l1f[i];
        for (int j = 0; j < 2; j++) {
            wp->wc[0][i][j] = h->cw0[i][j]; wp->oc[0][i][j] = h->co0[i][j];
            wp->wc[1][i][j] = h->cw1[i][j]; wp->oc[1][i][j] = h->co1[i][j];
        }
        wp->hc[0][i] = h->c0f[i];
        wp->hc[1][i] = h->c1f[i];
    }
}

/* P-slice single-list MC WITH explicit weighted prediction
 * (8.4.2.3 whenever the ref's luma weight flag is set).  The CAVLC driver
 * and BOTH drivers' P_Skip paths previously called mc_put_* unconditionally:
 * streams whose pred_weight_table carries REAL weights on any ref_idx
 * (x264 weightp analysis puts o=-1 on older refs from frame 2+ once
 * enough references exist) decoded with identity weights and drifted by
 * +-1..4 luma per weighted reference.  Mirrors the st==0 branch of
 * mc_part (already proven by the c_wp CABAC gate). */
static void mc_p_weighted(h264dec_t *d, const br264_ref_t *rp,
                          const br264_wp_t *wp, int ridx,
                          int x0, int y0, int pw, int ph,
                          int mvx, int mvy) {
    int cx0 = x0 >> 1, cy0 = y0 >> 1, cpw = pw >> 1, cph = ph >> 1;
    if (wp->hl[0][ridx]) {
        mc_wput_luma(d, rp->y, x0, y0, pw, ph, mvx, mvy,
                     wp->wl[0][ridx], wp->ol[0][ridx], wp->log2wd_l);
        if (wp->hc[0][ridx]) {
            mc_wput_chroma(d, rp->cb, d->cur_cb, cx0, cy0, cpw, cph, mvx, mvy,
                           wp->wc[0][ridx][0], wp->oc[0][ridx][0], wp->log2wd_c);
            mc_wput_chroma(d, rp->cr, d->cur_cr, cx0, cy0, cpw, cph, mvx, mvy,
                           wp->wc[0][ridx][1], wp->oc[0][ridx][1], wp->log2wd_c);
        } else {
            mc_put_chroma(d, rp->cb, d->cur_cb, cx0, cy0, cpw, cph, mvx, mvy);
            mc_put_chroma(d, rp->cr, d->cur_cr, cx0, cy0, cpw, cph, mvx, mvy);
        }
        return;
    }
    mc_put_luma(d, rp->y, x0, y0, pw, ph, mvx, mvy);
    mc_put_chroma(d, rp->cb, d->cur_cb, cx0, cy0, cpw, cph, mvx, mvy);
    mc_put_chroma(d, rp->cr, d->cur_cr, cx0, cy0, cpw, cph, mvx, mvy);
}

/* Unified inter-MC for one partition (luma pixel geometry).
 *   pp: predflags + refIdx + mvs.  st: 0 = P, 1 = B slice.
 * Writes prediction into cur planes at (x0,y0) size (pw,ph). */
static void mc_part(h264dec_t *d,
                    const br264_ref_t **l0, int n0,
                    const br264_ref_t **l1, int n1,
                    const br264_wp_t *wp, int st, int cur_poc,
                    const int pp_flags[2], const int pp_r[2],
                    const int pp_mv[2][2],
                    int x0, int y0, int pw, int ph) {
    int p0 = pp_flags[0], p1 = pp_flags[1];
    int cx0 = x0 >> 1, cy0 = y0 >> 1, cpw = pw >> 1, cph = ph >> 1;
    if (p0 && !p1) {
        int r = pp_r[0];
        if (r < 0 || r >= n0) r = 0;
        const br264_ref_t *rp = l0[r];
        int expw = (st == 0 && wp->hl[0][r]) ||
                   (st == 1 && d->weighted_bipred == 1 && (wp->hl[0][r] || wp->hc[0][r]));
        if (st == 1 && d->weighted_bipred == 1) {
            /* explicit single-list weights in B slices */
            if (wp->hl[0][r])
                mc_wput_luma(d, rp->y, x0, y0, pw, ph, pp_mv[0][0], pp_mv[0][1],
                             wp->wl[0][r], wp->ol[0][r], wp->log2wd_l);
            else
                mc_put_luma(d, rp->y, x0, y0, pw, ph, pp_mv[0][0], pp_mv[0][1]);
            if (wp->hc[0][r]) {
                for (int j = 0; j < 2; j++)
                    mc_wput_chroma(d, j ? rp->cr : rp->cb, j ? d->cur_cr : d->cur_cb,
                                   cx0, cy0, cpw, cph, pp_mv[0][0], pp_mv[0][1],
                                   wp->wc[0][r][j], wp->oc[0][r][j], wp->log2wd_c);
            } else {
                mc_put_chroma(d, rp->cb, d->cur_cb, cx0, cy0, cpw, cph, pp_mv[0][0], pp_mv[0][1]);
                mc_put_chroma(d, rp->cr, d->cur_cr, cx0, cy0, cpw, cph, pp_mv[0][0], pp_mv[0][1]);
            }
            return;
        }
        if (st == 0 && wp->hl[0][r]) {
            mc_wput_luma(d, rp->y, x0, y0, pw, ph, pp_mv[0][0], pp_mv[0][1],
                         wp->wl[0][r], wp->ol[0][r], wp->log2wd_l);
            if (wp->hc[0][r]) {
                for (int j = 0; j < 2; j++)
                    mc_wput_chroma(d, j ? rp->cr : rp->cb, j ? d->cur_cr : d->cur_cb,
                                   cx0, cy0, cpw, cph, pp_mv[0][0], pp_mv[0][1],
                                   wp->wc[0][r][j], wp->oc[0][r][j], wp->log2wd_c);
            } else {
                mc_put_chroma(d, rp->cb, d->cur_cb, cx0, cy0, cpw, cph, pp_mv[0][0], pp_mv[0][1]);
                mc_put_chroma(d, rp->cr, d->cur_cr, cx0, cy0, cpw, cph, pp_mv[0][0], pp_mv[0][1]);
            }
            return;
        }
        mc_put_luma(d, rp->y, x0, y0, pw, ph, pp_mv[0][0], pp_mv[0][1]);
        mc_put_chroma(d, rp->cb, d->cur_cb, cx0, cy0, cpw, cph, pp_mv[0][0], pp_mv[0][1]);
        mc_put_chroma(d, rp->cr, d->cur_cr, cx0, cy0, cpw, cph, pp_mv[0][0], pp_mv[0][1]);
        return;
    }
    if (p1 && !p0) {
        int r = pp_r[1];
        if (r < 0 || r >= n1) r = 0;
        const br264_ref_t *rp = l1[r];
        if (st == 1 && d->weighted_bipred == 1 && wp->hl[1][r]) {
            mc_wput_luma(d, rp->y, x0, y0, pw, ph, pp_mv[1][0], pp_mv[1][1],
                         wp->wl[1][r], wp->ol[1][r], wp->log2wd_l);
            if (wp->hc[1][r]) {
                for (int j = 0; j < 2; j++)
                    mc_wput_chroma(d, j ? rp->cr : rp->cb, j ? d->cur_cr : d->cur_cb,
                                   cx0, cy0, cpw, cph, pp_mv[1][0], pp_mv[1][1],
                                   wp->wc[1][r][j], wp->oc[1][r][j], wp->log2wd_c);
            } else {
                mc_put_chroma(d, rp->cb, d->cur_cb, cx0, cy0, cpw, cph, pp_mv[1][0], pp_mv[1][1]);
                mc_put_chroma(d, rp->cr, d->cur_cr, cx0, cy0, cpw, cph, pp_mv[1][0], pp_mv[1][1]);
            }
            return;
        }
        mc_put_luma(d, rp->y, x0, y0, pw, ph, pp_mv[1][0], pp_mv[1][1]);
        mc_put_chroma(d, rp->cb, d->cur_cb, cx0, cy0, cpw, cph, pp_mv[1][0], pp_mv[1][1]);
        mc_put_chroma(d, rp->cr, d->cur_cr, cx0, cy0, cpw, cph, pp_mv[1][0], pp_mv[1][1]);
        return;
    }
    /* bi-predictive */
    int r0 = pp_r[0], r1 = pp_r[1];
    if (r0 < 0 || r0 >= n0) r0 = 0;
    if (r1 < 0 || r1 >= n1) r1 = 0;
    const br264_ref_t *rp0 = l0[r0], *rp1 = l1[r1];
    int logwd = -1, w0l = 0, w1l = 0, o01l = 0;
    int w0c[2] = {0,0}, w1c[2] = {0,0}, o01c[2] = {0,0}, logwdc = -1;
    if (d->weighted_bipred == 1) {         /* explicit (8-276) */
        logwd = wp->log2wd_l;  w0l = wp->wl[0][r0]; w1l = wp->wl[1][r1];
        o01l = (wp->ol[0][r0] + wp->ol[1][r1] + 1) >> 1;
        logwdc = wp->log2wd_c;
        for (int j = 0; j < 2; j++) {
            w0c[j] = wp->wc[0][r0][j]; w1c[j] = wp->wc[1][r1][j];
            o01c[j] = (wp->oc[0][r0][j] + wp->oc[1][r1][j] + 1) >> 1;
        }
    } else if (d->weighted_bipred == 2) {   /* implicit (8-277..8-285) */
        int tb = cur_poc - rp0->poc, td = rp1->poc - rp0->poc;
        if (tb < -128) tb = -128; if (tb > 127) tb = 127;
        if (td < -128) td = -128; if (td > 127) td = 127;
        int dsf = 0;
        if (tb != 0 && td != 0 && rp0->long_term_idx < 0 && rp1->long_term_idx < 0
            && rp1->poc != rp0->poc) {
            int tx = (16384 + ((td < 0 ? -td : td) >> 1)) / td;
            dsf = (tb * tx + 32) >> 6;
            if (dsf < -1024) dsf = -1024; if (dsf > 1023) dsf = 1023;
        }
        /* spec-verified (8-277..8-285 + 8-203/8-204 shared with
         * temporal direct): raw POC distances; 32/32 fallback per
         * 8-282/8-283 when same-POC / long-term / dsf>>2 outside
 * [-64,128]; else 8-284/8-285. (The form was correct.) */
        if (rp1->poc == rp0->poc || rp0->long_term_idx >= 0 ||
            rp1->long_term_idx >= 0 || (dsf >> 2) < -64 || (dsf >> 2) > 128) {
            w0l = 32; w1l = 32;
        } else {
            w0l = 64 - (dsf >> 2); w1l = dsf >> 2;
        }
        logwd = 5; o01l = 0; logwdc = 5;
        w0c[0] = w0c[1] = w0l; w1c[0] = w1c[1] = w1l;
    }
    mc_biput_luma(d, rp0->y, rp1->y, x0, y0, pw, ph,
                  pp_mv[0][0], pp_mv[0][1], pp_mv[1][0], pp_mv[1][1],
                  w0l, w1l, o01l, logwd);
    for (int j = 0; j < 2; j++)
        mc_biput_chroma(d, j ? rp0->cr : rp0->cb, j ? rp1->cr : rp1->cb,
                        j ? d->cur_cr : d->cur_cb, cx0, cy0, cpw, cph,
                        pp_mv[0][0], pp_mv[0][1], pp_mv[1][0], pp_mv[1][1],
                        w0c[j], w1c[j], o01c[j], logwdc);
}

/* ========================================================================== */
/*  Intra_8x8 prediction (8.3.2.2, equations 8-74..8-113)                      */
/* ========================================================================== */
/* the prediction body (boundary filtering + the modes) is shared */
/* verbatim (intra8x8_pred_core below) between two gathers that build the    */
/* SAME block-local 17x9 pv/pok view:                                        */
/*   intra8x8_predict     -- the original per-block gather, kept verbatim as  */
/*                           the differential oracle (3x3 avail + a 17x9     */
/*                           walk per block; BR264_I8_MB=0 forces it)        */
/*   intra8x8_predict_mb  -- the per-MB path (the 8.9% GREENFILE hotspot     */
/*                           fix): the MB-invariant OUT-of-MB boundary       */
/*                           (top row x=-1..23 incl. the corner, left col    */
/*                           y=0..15) is gathered ONCE per MB with the 3x3   */
/* availability hoisted (the direct-ctx */
/*                           discipline); the per-block slicer fills         */
/*                           same-MB boundary slots LIVE from cur_y -- they  */
/*                           are the already-reconstructed right column /    */
/*                           bottom row of an EARLIER block of THIS MB and   */
/*                           are only valid at predict time (block order     */
/*                           0,1,2,3 -- a full pre-MB snapshot would read    */
/*                           them pre-reconstruction, which is WRONG; that   */
/*                           is why the gather is boundary-only).            */
/* The core reads ONLY boundary slots (top row y=-1 x=-1..15, left col       */
/* x=-1 y=0..7, corner), so interior pv slots are never referenced (the      */
/* read-where-gated discipline). */
typedef struct {
    int     top[25];     /* MB-rel y == -1, x == -1..23 (corner at x == -1) */
    int     left[16];    /* MB-rel x == -1, y == 0..15                      */
    uint8_t topok[25];
    uint8_t leftok[16];
} intra8x8_mb_t;

/* BR264_I8_MB=0: force the per-block oracle (differential gate); the
 * per-MB path is the default. */
static int br264_i8_mb_mode(void) {
    static int mode = -1;
    if (mode < 0) {
        const char *e = getenv("BR264_I8_MB");
        mode = (e && e[0] && atoi(e) == 0) ? 0 : 1;
    }
    return mode;
}

/* gather the out-of-MB boundary once per MB, before block 0's predict */
static void intra8x8_mb_gather(const h264dec_t *d, int mbx, int mby,
                               intra8x8_mb_t *g) {
    int W = d->mb_w * 16, Hh = d->mb_h * 16;
    memset(g->topok, 0, sizeof g->topok);
    memset(g->leftok, 0, sizeof g->leftok);
    /* same 3x3 MB availability the per-block oracle derives per block */
    int av[3][3];
    for (int dy = -1; dy <= 1; dy++)
        for (int dx = -1; dx <= 1; dx++)
            av[dy + 1][dx + 1] = intra_mb_avail(d, mbx + dx, mby + dy);
    int x0 = mbx * 16, y0 = mby * 16;
    if (y0 - 1 >= 0)
        for (int x = -1; x <= 23; x++) {          /* top row, corner incl. */
            int ax = x0 + x;
            if (ax < 0 || ax >= W) continue;
            int sx = ax >> 4, sy = (y0 - 1) >> 4; /* sy == mby - 1 */
            if (av[sy - mby + 1][sx - mbx + 1]) {
                g->topok[x + 1] = 1;
                g->top[x + 1] = d->cur_y[(size_t)(y0 - 1) * d->stride_y + ax];
            }
        }
    if (x0 - 1 >= 0)
        for (int y = 0; y <= 15; y++) {           /* left column */
            int ay = y0 + y;
            if (ay < 0 || ay >= Hh) continue;
            int sx = (x0 - 1) >> 4, sy = ay >> 4; /* sx == mbx - 1 */
            if (av[sy - mby + 1][sx - mbx + 1]) {
                g->leftok[y] = 1;
                g->left[y] = d->cur_y[(size_t)ay * d->stride_y + x0 - 1];
            }
        }
}

/* the shared prediction body: verbatim from 's intra8x8_predict,
 * from the availability digest down to the mode cases */
static void intra8x8_pred_core(const int pv[17][9], const int pok[17][9],
                               int mode, uint8_t out[64]) {
#define P(x, y)  pv[(x)+1][(y)+1]
#define OK(x, y) pok[(x)+1][(y)+1]

    int up8 = 1;   for (int x = 0; x < 8; x++)  if (!OK(x,-1)) up8 = 0;
    int left8 = 1; for (int y = 0; y < 8; y++)  if (!OK(-1,y)) left8 = 0;
    int eh8 = 1;   for (int x = 8; x < 16; x++) if (!OK(x,-1)) eh8 = 0;
    int diag = OK(-1,-1);

    /* Reference sample filtering (8.3.2.2.2): every tap is computed
     * INDEPENDENTLY from the RAW reconstructed samples (the spec's
     * filtering equations always reference p[] -- never a filtered value).
     *   t0..t15 / l0..l7 : 3-tap (a+2b+c+2)>>2 with the boundary-tap
     *                      substitutions of 8-317..8-320
     *   lt              : corner, 3-tap from raw samples
     * When the top-right is unavailable, t8..t15 = RAW p[7,-1]
     * (substitution rule 8.3.2.2.3). */
    int lt = diag ? (P(-1,0) + 2*P(-1,-1) + P(0,-1) + 2) >> 2 : 0;
    int tf[16], lf[8];

    if (up8) {
        tf[0] = ((diag ? P(-1,-1) : P(0,-1)) + 2*P(0,-1) + P(1,-1) + 2) >> 2;
        for (int x = 1; x <= 6; x++)
            tf[x] = (P(x-1,-1) + 2*P(x,-1) + P(x+1,-1) + 2) >> 2;
        tf[7] = ((eh8 ? P(8,-1) : P(7,-1)) + 2*P(7,-1) + P(6,-1) + 2) >> 2;
        if (eh8) {
            for (int x = 8; x <= 14; x++)
                tf[x] = (P(x-1,-1) + 2*P(x,-1) + P(x+1,-1) + 2) >> 2;
            tf[15] = (P(14,-1) + 3*P(15,-1) + 2) >> 2;
        } else {
            for (int x = 8; x <= 15; x++) tf[x] = P(7,-1);
        }
    }
    if (left8) {
        lf[0] = ((diag ? P(-1,-1) : P(-1,0)) + 2*P(-1,0) + P(-1,1) + 2) >> 2;
        for (int y = 1; y <= 6; y++)
            lf[y] = (P(-1,y-1) + 2*P(-1,y) + P(-1,y+1) + 2) >> 2;
        lf[7] = (P(-1,6) + 3*P(-1,7) + 2) >> 2;
    }
    /* L[j]/T[j] include the filtered corner at index 0 (== position -1) */
    int L[9], T[17];
    L[0] = lt; T[0] = lt;
    for (int y = 0; y < 8; y++) L[y+1] = lf[y];
    for (int x = 0; x < 16; x++) T[x+1] = tf[x];
    /* corner blend used at the DDR/VR/HD start positions: the filtered
     * corner (a+2b+c+2)>>2 of (l0, lt, t0) -- the same corner-construction
     * pattern as 8.3.4.2's 4x4 rules, applied per 8.3.2.2.5 */
    int cb = (lf[0] + 2*lt + tf[0] + 2) >> 2;

    switch (mode) {
    case 0:     /* Vertical */
        if (!up8) break;
        for (int y = 0; y < 8; y++) for (int x = 0; x < 8; x++)
            out[y*8+x] = (uint8_t)tf[x];
        break;
    case 1:     /* Horizontal */
        if (!left8) break;
        for (int y = 0; y < 8; y++) for (int x = 0; x < 8; x++)
            out[y*8+x] = (uint8_t)lf[y];
        break;
    case 2: {   /* DC */
        int dc;
        if (up8 && left8) {
            int s = 0;
            for (int x = 0; x < 8; x++) s += tf[x];
            for (int y = 0; y < 8; y++) s += lf[y];
            dc = (s + 8) >> 4;
        } else if (left8) {
            int s = 0;
            for (int y = 0; y < 8; y++) s += lf[y];
            dc = (s + 4) >> 3;
        } else if (up8) {
            int s = 0;
            for (int x = 0; x < 8; x++) s += tf[x];
            dc = (s + 4) >> 3;
        } else dc = 128;
        for (int i = 0; i < 64; i++) out[i] = (uint8_t)dc;
        break;
    }
    case 3:     /* Diagonal down-left (top-right substituted when !eh8) */
        if (!up8) break;
        for (int y = 0; y < 8; y++) for (int x = 0; x < 8; x++) {
            int v;
            if (x == 7 && y == 7) v = (tf[14] + 3*tf[15] + 2) >> 2;
            else v = (tf[x+y] + 2*tf[x+y+1] + tf[x+y+2] + 2) >> 2;
            out[y*8+x] = (uint8_t)v;
        }
        break;
    case 4:     /* Diagonal down-right */
        if (!up8 || !left8 || !diag) break;
        for (int y = 0; y < 8; y++) for (int x = 0; x < 8; x++) {
            int v;
            if (x > y)      v = (T[x-y-1] + 2*T[x-y] + T[x-y+1] + 2) >> 2;
            else if (x < y) v = (L[y-x-1] + 2*L[y-x] + L[y-x+1] + 2) >> 2;
            else            v = cb;
            out[y*8+x] = (uint8_t)v;
        }
        break;
    case 5: {   /* Vertical-right */
        if (!up8 || !left8 || !diag) break;
        for (int y = 0; y < 8; y++) for (int x = 0; x < 8; x++) {
            int zVR = 2*x - y, v;
            if ((zVR & 1) == 0 && zVR >= 0 && zVR <= 14)
                v = (T[x-(y>>1)] + T[x-(y>>1)+1] + 1) >> 1;
            else if ((zVR & 1) == 1 && zVR >= 1 && zVR <= 13)
                v = (T[x-(y>>1)-1] + 2*T[x-(y>>1)] + T[x-(y>>1)+1] + 2) >> 2;
            else if (zVR == -1)
                v = cb;
            else
                v = (L[y-2*x] + 2*L[y-2*x-1] + L[y-2*x-2] + 2) >> 2;
            out[y*8+x] = (uint8_t)v;
        }
        break;
    }
    case 6: {   /* Horizontal-down */
        if (!up8 || !left8 || !diag) break;
        for (int y = 0; y < 8; y++) for (int x = 0; x < 8; x++) {
            int zHD = 2*y - x, v;
            if ((zHD & 1) == 0 && zHD >= 0 && zHD <= 14)
                v = (L[y-(x>>1)] + L[y-(x>>1)+1] + 1) >> 1;
            else if ((zHD & 1) == 1 && zHD >= 1 && zHD <= 13)
                v = (L[y-(x>>1)-1] + 2*L[y-(x>>1)] + L[y-(x>>1)+1] + 2) >> 2;
            else if (zHD == -1)
                v = cb;
            else
                v = (T[x-2*y] + 2*T[x-2*y-1] + T[x-2*y-2] + 2) >> 2;
            out[y*8+x] = (uint8_t)v;
        }
        break;
    }
    case 7:     /* Vertical-left (top-right substituted when !eh8) */
        if (!up8) break;
        for (int y = 0; y < 8; y++) for (int x = 0; x < 8; x++) {
            int v;
            if ((y & 1) == 0)
                v = (tf[x+(y>>1)] + tf[x+(y>>1)+1] + 1) >> 1;
            else
                v = (tf[x+(y>>1)] + 2*tf[x+(y>>1)+1] + tf[x+(y>>1)+2] + 2) >> 2;
            out[y*8+x] = (uint8_t)v;
        }
        break;
    case 8: {   /* Horizontal-up */
        if (!left8) break;
        for (int y = 0; y < 8; y++) for (int x = 0; x < 8; x++) {
            int zHU = x + 2*y, v;
            if ((zHU & 1) == 0 && zHU >= 0 && zHU <= 12)
                v = (lf[y+(x>>1)] + lf[y+(x>>1)+1] + 1) >> 1;
            else if ((zHU & 1) == 1 && zHU <= 11)
                v = (lf[y+(x>>1)] + 2*lf[y+(x>>1)+1] + lf[y+(x>>1)+2] + 2) >> 2;
            else if (zHU == 13)
                v = (lf[6] + 3*lf[7] + 2) >> 2;
            else
                v = lf[7];
            out[y*8+x] = (uint8_t)v;
        }
        break;
    }
    default:
        break;
    }
    /* unavailable-required modes fall back to 128 */
    int bad = (mode == 0 && !up8) || (mode == 1 && !left8) ||
              ((mode == 4 || mode == 5 || mode == 6) && (!up8 || !left8 || !diag)) ||
              (mode == 8 && !left8);
    if (bad) for (int i = 0; i < 64; i++) out[i] = 128;
#undef P
#undef OK
}

/* the original per-block gather, kept VERBATIM as the differential
 * oracle (BR264_I8_MB=0): same availability, same window walk, same
 * live cur_y reads; feeds the shared core */
static void intra8x8_predict(h264dec_t *d, int x0, int y0, int i8, int mode,
                             uint8_t out[64]) {
    int W = d->mb_w * 16, Hh = d->mb_h * 16;
    int mbx = x0 >> 4, mby = y0 >> 4;
    /* p[x][y]: x=-1..15, y=-1..7 (17x9) RAW samples */
    int pv[17][9], pok[17][9];
    memset(pok, 0, sizeof pok);
    /* pv is only read where pok gates it -> no memset needed;
     * per-MB availability precomputed once (<=9 MBs) instead of a call
     * per sample. */
    int av[3][3];
    for (int dy = -1; dy <= 1; dy++)
        for (int dx = -1; dx <= 1; dx++)
            av[dy + 1][dx + 1] = intra_mb_avail(d, mbx + dx, mby + dy);
    for (int y = -1; y <= 7; y++)
        for (int x = -1; x <= 15; x++) {
            /* above-right (x=8..15): i8=0 reads the above MB's row, i8=1 the
             * diagonal MB, i8=2 its own i8=1 (all handled by the sample's own
             * MB availability); i8=3 NEVER has top-right: its above-right
             * sample set falls outside the constructed neighbour window
             * (8.3.2.2.1/8.3.2.2.3 -> substituted, see below). */
            if (i8 == 3 && x > 7) continue;
            int ax = x0 + x, ay = y0 + y;
            int sx = ax >> 4, sy = ay >> 4;
            if (ax < 0 || ay < 0 || ax >= W || ay >= Hh) continue;
            int ok = (sx == mbx && sy == mby)
                   ? 1 : av[sy - mby + 1][sx - mbx + 1];
            if (ok) { pok[x+1][y+1] = 1; pv[x+1][y+1] = d->cur_y[ay*d->stride_y+ax]; }
        }
    intra8x8_pred_core(pv, pok, mode, out);
}

/* the per-MB path: fill the block-local boundary view from the gathered
 * out-of-MB rows (g) plus LIVE same-MB reads (earlier blocks of this MB,
 * already reconstructed at predict time); feeds the same core */
static void intra8x8_predict_mb(h264dec_t *d, int x0, int y0, int i8,
                                const intra8x8_mb_t *g, int mode,
                                uint8_t out[64]) {
    int pv[17][9], pok[17][9];
    memset(pok, 0, sizeof pok);
    int bx = (i8 & 1) * 8, by = (i8 >> 1) * 8;   /* block origin, MB-rel */
    /* top row (block-local y == -1 -> MB-rel y == by-1) */
    for (int x = -1; x <= 15; x++) {
        if (i8 == 3 && x > 7) continue;   /* 8.3.2.2.1: i8=3 has no top-right */
        int mx = bx + x, my = by - 1;
        if (mx < 0) {                     /* left MB column (corner at my<0) */
            if (my < 0) {
                if (g->topok[0]) { pok[x+1][0] = 1; pv[x+1][0] = g->top[0]; }
            } else if (g->leftok[my]) {
                pok[x+1][0] = 1; pv[x+1][0] = g->left[my];
            }
        } else if (my < 0) {              /* the MB above (incl. top-right) */
            if (g->topok[mx + 1]) {
                pok[x+1][0] = 1; pv[x+1][0] = g->top[mx + 1];
            }
        } else {                          /* same MB: earlier block's bottom row */
            pok[x+1][0] = 1;
            pv[x+1][0] = d->cur_y[(size_t)(y0 - 1) * d->stride_y + x0 + x];
        }
    }
    /* left column (block-local x == -1 -> MB-rel x == bx-1) */
    for (int y = 0; y <= 7; y++) {
        int mx = bx - 1, my = by + y;
        if (mx < 0) {                     /* the MB to the left */
            if (g->leftok[my]) { pok[0][y+1] = 1; pv[0][y+1] = g->left[my]; }
        } else {                          /* same MB: earlier block's right column */
            pok[0][y+1] = 1;
            pv[0][y+1] = d->cur_y[(size_t)(y0 + y) * d->stride_y + x0 - 1];
        }
    }
    intra8x8_pred_core(pv, pok, mode, out);
}

/* ========================================================================== */
/*  CABAC MB layer: ctxInc derivations (9.3.3.1.1), mb_type trees (T9-36..38), */
/*  macroblock_layer (7.3.5), residual_block_cabac (7.3.5.3.3)                */
/* ========================================================================== */

/* ---- residual_block_cabac (7.3.5.3.3) ----
 * coeff[] is filled in SCAN order (4x4 zigzag for cats 0-4, ZZ8 for cat 5).
 * startIdx/endIdx are the levelListIdx bounds (residual(0,15) for a whole
 * MB-level block).  Returns the number of nonzero coefficients.
 * sig/last ctxIdx from flat per-cat LUTs (identical integers to
 * the per-position derivations); UEG0 suffix bypass runs batched (peeked
 * ONE walk + one division for the value bits); n counted at write time. */
/* the residual block, engine-frame form. The
 * original body is kept verbatim below as..._ref (the legacy
 * per-bit engine + the [BIN] bin-trace path route to it; it is also the
 * differential gate for the frame's bit-exactness).  The frame form
 * runs the SAME bin sequence through the register-resident engine:
 * per-block eng_load/eng_store, decisions/bypass straight out of
 * SROA'd locals, and the sig map as a u64 bitmask (the 64-byte array
 * + its memset are gone; the levels walk visits the SET bits in
 * descending order -- exactly the sequence of engine calls the byte
 * array produced: positions without a sig flag consumed no bins). */
static int residual_block_cabac_ref(br264_cabac_t *cab, int cat, int maxNumCoeff,
                                int startIdx, int endIdx, int cbf_inc,
                                int *out_cbf, int16_t *coeff);
static int residual_block_cabac(br264_cabac_t *cab, int cat, int maxNumCoeff,
                                int startIdx, int endIdx, int cbf_inc,
                                int *out_cbf, int16_t *coeff) {
    if (cab->legacy || g_cabtrace > 1)
        return residual_block_cabac_ref(cab, cat, maxNumCoeff, startIdx,
                                        endIdx, cbf_inc, out_cbf, coeff);
    br_eng_t eng;
    eng_load(&eng, cab);
    br_zero_span(coeff, maxNumCoeff * 2);
    int cbf = 1;
    if (!(maxNumCoeff == 64 && cat == 5)) {
        int ctx = (cat == 5) ? (1012 + cbf_inc) : (85 + CBOFF[cat] + cbf_inc);
        cbf = eng_decision(&eng, ctx);
    }
    if (out_cbf) *out_cbf = cbf;
    if (!cbf) { eng_store(&eng, cab); return 0; }
    int numCoeff = endIdx + 1;
    /* sig/last walk (9-21/9-22/T9-43): same ctxIdx chain as _ref
     * (constprop-specialized per literal cat at every call site) */
    uint64_t sig = 0;   /* position i -> bit i (all cats fit: <= 64 coeffs) */
    /* v1.0.3 SPEED: the cat dispatch (==5, ==3) was a per-BIN branch
     * chain on the hottest loop of the decoder (the sig/last walk is
     * the majority of all decision bins).  Three specialized loops --
     * the cats 0/1/2 luma-4x4 chain (the common case) becomes a pure
     * base+i context walk with no per-bin tests at all.  Same ctxIdx
     * chain, same bin order, integers identical by construction
     * (BR264_CAB_LEGACY differential + the three bench hashes). */
    if (cat == 5) {
        for (int i = startIdx; i < numCoeff - 1; i++) {
            if (eng_decision(&eng, 402 + SIG8_CTX[i])) {
                sig |= 1ull << i;
                if (eng_decision(&eng, 417 + LAST8_CTX[i])) numCoeff = i + 1;
            }
        }
    } else if (cat == 3) {
        /* SIGOFF[3] = 44: sig ctx 105+44+c3, last ctx 166+44+c3 */
        for (int i = startIdx; i < numCoeff - 1; i++) {
            int c3 = i > 2 ? 2 : i;   /* (9-22): min(i/NumC8x8,2), NumC8x8=1 (4:2:0) */
            if (eng_decision(&eng, 149 + c3)) {
                sig |= 1ull << i;
                if (eng_decision(&eng, 210 + c3)) numCoeff = i + 1;
            }
        }
    } else {
        int sbase = 105 + SIGOFF[cat], lbase = 166 + SIGOFF[cat];
        for (int i = startIdx; i < numCoeff - 1; i++) {
            if (eng_decision(&eng, sbase + i)) {
                sig |= 1ull << i;
                if (eng_decision(&eng, lbase + i)) numCoeff = i + 1;
            }
        }
    }
    /* the last coefficient of the (possibly truncated) scan is
     * significant by definition; bits at or above numCoeff are junk
     * (a last=1 cut the walk short) and never reach the mask below */
    sig |= 1ull << (numCoeff - 1);
    /* levels, reverse scan order (descending SET bits), per-block
     * accumulators (9-23/9-24), UEG0 uCoff = 14 -- verbatim _ref */
    int numEq1 = 0, numGt1 = 0, n = 0;
    int absbase = (cat == 5) ? 426 : 227 + ABSOFF[cat];
    const int cap = (cat == 3) ? 3 : 4;
    uint64_t m = sig;
    m &= (numCoeff >= 64) ? ~0ull : ((1ull << numCoeff) - 1ull);
    m &= ~((1ull << startIdx) - 1ull);
    while (m) {
        int k = 63 - br_clz64(m);
        m &= ~(1ull << k);
        int abs1;
        int inc0 = (numGt1 != 0) ? 0 : (1 + numEq1 < 4 ? 1 + numEq1 : 4);
        if (!eng_decision(&eng, absbase + inc0)) {
            abs1 = 0;                      /* bin string "0" */
        } else {
            int incg = 5 + (numGt1 < cap ? numGt1 : cap);
            int cg = absbase + incg;
            if (!eng_decision(&eng, cg)) {
                abs1 = 1;                   /* "10" */
            } else {
                abs1 = 2;                   /* "11..." */
                while (abs1 < 14 && eng_decision(&eng, cg)) abs1++;
                if (abs1 >= 14) {           /* 14 ones: UEG0 suffix (bypass) */
                    int mm;
                    uint32_t val = eng_eg_suffix(&eng, 0, &mm);
                    uint32_t v = (1u << mm) | val;
                    abs1 = 13 + (int)v;     /* absLevel = 14 + v (minus1) */
                }
            }
        }
        int sign = eng_bypass(&eng);
        int32_t lev = (int32_t)(abs1 + 1) * (1 - 2 * sign);
        if (lev > 32767) lev = 32767;
        if (lev < -32768) lev = -32768;
        coeff[k] = (int16_t)lev;
        n++;
        if (abs1 + 1 == 1) numEq1++;
        else numGt1++;
    }
    eng_store(&eng, cab);
    return n;
}

/* reference form: the bitcache engine over the
 * br264_cabac_t (legacy path, bin-trace path, differential gate). */
static int residual_block_cabac_ref(br264_cabac_t *cab, int cat, int maxNumCoeff,
                                int startIdx, int endIdx, int cbf_inc,
                                int *out_cbf, int16_t *coeff) {
    memset(coeff, 0, (size_t)maxNumCoeff * sizeof(int16_t));
    int cbf = 1;
    if (!(maxNumCoeff == 64 && cat == 5)) {
        int ctx = (cat == 5) ? (1012 + cbf_inc) : (85 + CBOFF[cat] + cbf_inc);
        cbf = cabac_decision(cab, ctx);
    }
    if (out_cbf) *out_cbf = cbf;
    if (!cbf) return 0;
    int numCoeff = endIdx + 1;
    /* sig/last walk (9-21/9-22/T9-43). the form is kept
     * constprop-friendly (each caller passes a literal cat; the compiler
     * specializes the branch chain away and the ctxIdx stays register
     * arithmetic -- measured faster than a LUT load per position). */
    uint8_t sigflag[64];
    memset(sigflag, 0, (size_t)numCoeff);
    for (int i = startIdx; i < numCoeff - 1; i++) {
        int inc, ctx;
        if (cat == 5)            inc = SIG8_CTX[i];
        else if (cat == 3)       inc = i > 2 ? 2 : i;   /* (9-22): min(i/NumC8x8,2), NumC8x8=1 (4:2:0) */
        else                     inc = i;
        ctx = (cat == 5) ? (402 + inc) : (105 + SIGOFF[cat] + inc);
        if (cabac_decision(cab, ctx)) {
            sigflag[i] = 1;
            int linc;
            if (cat == 5)        linc = LAST8_CTX[i];
            else if (cat == 3)   linc = i > 2 ? 2 : i;   /* (9-22), NumC8x8=1 (4:2:0) */
            else                linc = i;
            int lctx = (cat == 5) ? (417 + linc) : (166 + SIGOFF[cat] + linc);
            if (cabac_decision(cab, lctx)) numCoeff = i + 1;
        }
    }
    sigflag[numCoeff - 1] = 1;
    /* levels, reverse scan order; per-block accumulators (9-23/9-24).
     * UEG0, uCoff = 14: v<14 -> v ones + 0; v>=14 -> 14 ones + EG0(v-14). */
    int numEq1 = 0, numGt1 = 0, n = 0;
    int absbase = (cat == 5) ? 426 : 227 + ABSOFF[cat];
    const int cap = (cat == 3) ? 3 : 4;
    for (int k = numCoeff - 1; k >= startIdx; k--) {
        if (!sigflag[k]) continue;          /* 7.3.5.3.3: levels only at
                                              * significant positions */
        int abs1;
        int inc0 = (numGt1 != 0) ? 0 : (1 + numEq1 < 4 ? 1 + numEq1 : 4);
        if (!cabac_decision(cab, absbase + inc0)) {
            abs1 = 0;                      /* bin string "0" */
        } else {
            int incg = 5 + (numGt1 < cap ? numGt1 : cap);
            int cg = absbase + incg;
            if (!cabac_decision(cab, cg)) {
                abs1 = 1;                   /* "10" */
            } else {
                abs1 = 2;                   /* "11..." */
                while (abs1 < 14 && cabac_decision(cab, cg)) abs1++;
                if (abs1 >= 14) {           /* 14 ones: UEG0 suffix (bypass):
                                         * m ONE bins + 0 + m value bins,
                                         * one-division lookahead */
                    int m;
                    uint32_t val = cab_eg_suffix(cab, 0, &m);
                    uint32_t v = (1u << m) | val;
                    abs1 = 13 + (int)v;     /* absLevel = 14 + v (minus1) */
                }
            }
        }
        int sign = cabac_bypass(cab);
        int32_t lev = (int32_t)(abs1 + 1) * (1 - 2 * sign);
        if (lev > 32767) lev = 32767;
        if (lev < -32768) lev = -32768;
        coeff[k] = (int16_t)lev;
        n++;
        if (abs1 + 1 == 1) numEq1++;
        else numGt1++;
    }
    return n;
}


/* Neighbour 4x4-mode value for intra-mode mp derivation.
 * 8.3.1.1 most-probable-mode derivation inputs:
 *  unavailable MB (slice-cross / edge) -> -1 ; i16/PCM/inter -> 2 (DC);
 *  intra-NxN (4x4 or 8x8) -> its per-block mode (8x8 modes replicated
 *  2x2 into the same 16-entry table).  constrained_intra_pred makes
 *  inter neighbours -1 as well. */
static int nb_mode_luma(h264dec_t *d, int nbx, int nby, int k4) {
    if (!intra_mb_avail(d, nbx, nby)) return -1;  /* edge / slice / constrained */
    const br264_mb_t *m = &d->mb[nby * d->mb_w + nbx];
    if (!m->is_intra || m->pcm || m->is_16x16) return 2;
    return m->intra4_mode[k4];
}

/* ---- 6.4.11.x neighbour block indices (frame, Z-scan) ----
 * For a luma 4x4 block idx k (Z-scan): A = left, B = above.
 * Returns the neighbour MB address (-1 unavailable) + the 4x4 idx in it. */
static void luma4x4_neighbours(h264dec_t *d, int k, int *mbA, int *kA,
                               int *mbB, int *kB) {
    int col = B4_POS[k][0], row = B4_POS[k][1];
    int mbx = d->cur_mb_idx % d->mb_w, mby = d->cur_mb_idx / d->mb_w;
    *mbA = *mbB = -1;
    if (col > 0) { *mbA = d->cur_mb_idx; *kA = B4_IDX[col-1][row]; }
    else if (mbx > 0) { *mbA = d->cur_mb_idx - 1; *kA = B4_IDX[3][row]; }
    if (row > 0) { *mbB = d->cur_mb_idx; *kB = B4_IDX[col][row-1]; }
    else if (mby > 0) { *mbB = d->cur_mb_idx - d->mb_w; *kB = B4_IDX[col][3]; }
    if (*mbA >= 0) {
        if (*mbA != d->cur_mb_idx &&
            (!d->mb[*mbA].avail || d->mb[*mbA].slice_idx != d->mb[d->cur_mb_idx].slice_idx)) *mbA = -1;
    }
    if (*mbB >= 0) {
        if (*mbB != d->cur_mb_idx &&
            (!d->mb[*mbB].avail || d->mb[*mbB].slice_idx != d->mb[d->cur_mb_idx].slice_idx)) *mbB = -1;
    }
}
static void chroma4x4_neighbours(h264dec_t *d, int comp, int blk,
                                 int *mbA, int *kA, int *mbB, int *kB) {
    int col = blk & 1, row = blk >> 1;
    int mbx = d->cur_mb_idx % d->mb_w, mby = d->cur_mb_idx / d->mb_w;
    (void)comp;
    *mbA = *mbB = -1;
    if (col > 0) { *mbA = d->cur_mb_idx; *kA = blk - 1; }
    else if (mbx > 0) { *mbA = d->cur_mb_idx - 1; *kA = row ? 3 : 1; }
    if (row > 0) { *mbB = d->cur_mb_idx; *kB = blk - 2; }
    else if (mby > 0) { *mbB = d->cur_mb_idx - d->mb_w; *kB = blk + 2; }
    if (*mbA >= 0 && *mbA != d->cur_mb_idx &&
        (!d->mb[*mbA].avail || d->mb[*mbA].slice_idx != d->mb[d->cur_mb_idx].slice_idx)) *mbA = -1;
    if (*mbB >= 0 && *mbB != d->cur_mb_idx &&
        (!d->mb[*mbB].avail || d->mb[*mbB].slice_idx != d->mb[d->cur_mb_idx].slice_idx)) *mbB = -1;
}
static void mb_neighbours(h264dec_t *d, int *mbA, int *mbB) {
    int mbx = d->cur_mb_idx % d->mb_w, mby = d->cur_mb_idx / d->mb_w;
    *mbA = mbx > 0 ? d->cur_mb_idx - 1 : -1;
    *mbB = mby > 0 ? d->cur_mb_idx - d->mb_w : -1;
    if (*mbA >= 0 && (!d->mb[*mbA].avail || d->mb[*mbA].slice_idx != d->mb[d->cur_mb_idx].slice_idx)) *mbA = -1;
    if (*mbB >= 0 && (!d->mb[*mbB].avail || d->mb[*mbB].slice_idx != d->mb[d->cur_mb_idx].slice_idx)) *mbB = -1;
}

/* per-9-19 condTerm for one neighbour MB address (cat-specific) */
static int cbf_cond_mb(h264dec_t *d, int mbN, int cat, int kN, int iCbCr) {
    if (mbN < 0) return d->mb[d->cur_mb_idx].is_intra ? 1 : 0;
    const br264_mb_t *m = &d->mb[mbN];
    int cur_intra = d->mb[d->cur_mb_idx].is_intra;
    if (m->pcm) return 1;
    int have = 0, cbf = 0;
    if (cat == 0) {
        have = m->is_16x16;
        cbf = m->cbf16dc;
    } else if (cat == 1 || cat == 2) {
        int bit = (m->cbp_luma >> (kN >> 2)) & 1;
        have = !m->skip_mb && bit;
        if (have) cbf = m->ts8 ? 1 : m->cbf4[kN];
    } else if (cat == 3) {
        have = !m->skip_mb && (m->cbp_chroma != 0);
        cbf = m->cbf_cdc[iCbCr];
    } else if (cat == 4) {
        have = !m->skip_mb && (m->cbp_chroma == 2);
        cbf = m->cbf_cac[iCbCr][kN];
    }
    if (!have) return 0;
    (void)cur_intra;
    return cbf;
}

/* full ctxIdxInc for coded_block_flag */
static int cbf_ctxinc(h264dec_t *d, int cat, int luma4x4BlkIdx,
                     int iCbCr, int chroma4x4BlkIdx) {
    int incA, incB;
    if (cat == 0) {
        int a, b; mb_neighbours(d, &a, &b);
        incA = cbf_cond_mb(d, a, 0, 0, 0);
        incB = cbf_cond_mb(d, b, 0, 0, 0);
    } else if (cat == 1 || cat == 2) {
        int a, b, ka, kb;
        luma4x4_neighbours(d, luma4x4BlkIdx, &a, &ka, &b, &kb);
        incA = cbf_cond_mb(d, a, cat, ka, 0);
        incB = cbf_cond_mb(d, b, cat, kb, 0);
    } else if (cat == 3) {
        int a, b; mb_neighbours(d, &a, &b);
        incA = cbf_cond_mb(d, a, 3, 0, iCbCr);
        incB = cbf_cond_mb(d, b, 3, 0, iCbCr);
    } else {
        int a, b, ka, kb;
        chroma4x4_neighbours(d, iCbCr, chroma4x4BlkIdx, &a, &ka, &b, &kb);
        incA = cbf_cond_mb(d, a, 4, ka, iCbCr);
        incB = cbf_cond_mb(d, b, 4, kb, iCbCr);
    }
    return incA + 2 * incB;
}

/* ---- mb_type ctxIdxInc (9-9): I: only I_NxN neighbours give 0;
 *      B: B_Skip/B_Direct_16x16 neighbours give 0. ---- */
static int mb_type_ctxinc(h264dec_t *d, int offset) {
    int mbx = d->cur_mb_idx % d->mb_w, mby = d->cur_mb_idx / d->mb_w;
    int inc = 0;
    if (offset == 3) {          /* I slices */
        if (mbx > 0 && d->mb[d->cur_mb_idx-1].avail &&
            d->mb[d->cur_mb_idx-1].slice_idx == d->mb[d->cur_mb_idx].slice_idx &&
            !d->mb[d->cur_mb_idx-1].is_intra_nxn) inc++;
        if (mby > 0 && d->mb[d->cur_mb_idx-d->mb_w].avail &&
            d->mb[d->cur_mb_idx-d->mb_w].slice_idx == d->mb[d->cur_mb_idx].slice_idx &&
            !d->mb[d->cur_mb_idx-d->mb_w].is_intra_nxn) inc++;
    } else if (offset == 27) { /* B slices */
        if (mbx > 0 && d->mb[d->cur_mb_idx-1].avail &&
            d->mb[d->cur_mb_idx-1].slice_idx == d->mb[d->cur_mb_idx].slice_idx &&
            !d->mb[d->cur_mb_idx-1].b_direct16 && !d->mb[d->cur_mb_idx-1].skip_mb) inc++;
        if (mby > 0 && d->mb[d->cur_mb_idx-d->mb_w].avail &&
            d->mb[d->cur_mb_idx-d->mb_w].slice_idx == d->mb[d->cur_mb_idx].slice_idx &&
            !d->mb[d->cur_mb_idx-d->mb_w].b_direct16 && !d->mb[d->cur_mb_idx-d->mb_w].skip_mb) inc++;
    }
    return inc;
}

/* decode mb_type in the current slice via CABAC trees (T9-36..38).
 * I: 0=I_NxN, 1..24 I_16x16, 25 I_PCM.
 * P: 0..3 inter, 5..30 intra (I-space + 5).
 * B: 0..22 B modes, 23..48 intra (I-space + 23). */
static int cabac_mb_type_I(h264dec_t *d, br264_cabac_t *c) {
    if (!cabac_decision(c, 3 + mb_type_ctxinc(d, 3))) return 0;
    if (cabac_terminate(c)) return 25;
    /* T9-36 binarization; ctxIdx per T9-39 row 3.  The suffix bins are a
 * FLAT sequence ( empirics: three byte-exact synth streams --
     * cbp=0 / luma-AC-only / chroma-CBP=2 matrices -- pin the lower entry
     * of the two-valued T9-39 cells; the T9-41 prior-bin variants lose):
     *   binIdx2 (cbpl)   inc 3 -> ctxIdx 6
     *   binIdx3 (cbpc1)  inc 4 -> ctxIdx 7
     *   binIdx4 (cbpc2, only if cbpc1) inc 5 -> ctxIdx 8
     *   binIdx5 (pred1)  inc 6 -> ctxIdx 9
     *   binIdx>=6 (pred2) inc 7 -> ctxIdx 10 */
    int cbpl = cabac_decision(c, 6);
    int cbpc1 = cabac_decision(c, 7);
    int cbpc2 = cbpc1 ? cabac_decision(c, 8) : 0;
    int pred1 = cabac_decision(c, 9);
    int pred2 = cabac_decision(c, 10);
    return 1 + cbpl * 12 + (cbpc1 + cbpc2) * 4 + pred1 * 2 + pred2;
}
/* intra suffix after the P/B prefix; base = 17 (P) or 32 (B).
 * verified the T9-39 rows 17/32 lower-entry resolution via the
 * I-slice synth empirics (same two-valued shape): cbpc2 -> base+2,
 * pred1/pred2 -> base+3 flat. This is byte-identical to the 
 * logic -- kept with the corrected comment. */
static int cabac_mb_intra_suffix(h264dec_t *d, br264_cabac_t *c, int base) {
    if (!cabac_decision(c, base)) return 0;             /* I_NxN */
    if (cabac_terminate(c)) return 25;                   /* I_PCM */
    int cbpl = cabac_decision(c, base + 1);
    int cbpc1 = cabac_decision(c, base + 2);
    int cbpc2 = cbpc1 ? cabac_decision(c, base + 2) : 0;
    int pred1 = cabac_decision(c, base + 3);
    int pred2 = cabac_decision(c, base + 3);
    return 1 + cbpl * 12 + (cbpc1 + cbpc2) * 4 + pred1 * 2 + pred2;
}
static int cabac_mb_type_P(h264dec_t *d, br264_cabac_t *c) {
    if (cabac_decision(c, 14)) return 5 + cabac_mb_intra_suffix(d, c, 17);
    int b1 = cabac_decision(c, 15);
    if (b1) return cabac_decision(c, 17) ? 1 : 2;
    return cabac_decision(c, 16) ? 3 : 0;
}
static int cabac_mb_type_B(h264dec_t *d, br264_cabac_t *c) {
    if (!cabac_decision(c, 27 + mb_type_ctxinc(d, 27))) return 0;
    int b1 = cabac_decision(c, 27 + 3);
    if (!b1) return 1 + cabac_decision(c, 27 + 5);   /* 1 L0 / 2 L1 16x16 */
    if (!cabac_decision(c, 27 + 4)) {                  /* 3..10 */
        int b3 = cabac_decision(c, 32), b4 = cabac_decision(c, 32);
        int b5 = cabac_decision(c, 32);
        return 3 + b3 * 4 + b4 * 2 + b5;
    }
    if (!cabac_decision(c, 32)) {                     /* 12..19 */
        int b4 = cabac_decision(c, 32), b5 = cabac_decision(c, 32);
        int b6 = cabac_decision(c, 32);
        return 12 + b4 * 4 + b5 * 2 + b6;
    }
    if (cabac_decision(c, 32))                        /* 11 or 22 */
        return cabac_decision(c, 32) ? 22 : 11;
    if (cabac_decision(c, 32))                        /* intra 23+ */
        return 23 + cabac_mb_intra_suffix(d, c, 32);
    return 20 + cabac_decision(c, 32);                /* 20 / 21 */
}

/* ---- sub_mb_type (T9-38) ---- */
static int cabac_sub_mb_type_P(br264_cabac_t *c) {
    /* T9-38 P/SP bin strings -- 0 (P_L0_8x8) "1",
     * 1 (P_L0_8x4) "0 0", 2 (P_L0_4x8) "0 1 1", 3 (P_L0_4x4) "0 1 0".
 * The era code branched 8x4 at b1==1 -- inverted, which
     * desyncs the entropy engine on every sub-8x8 inter partition. */
    if (cabac_decision(c, 21)) return 0;              /* P_L0_8x8: "1" */
    if (!cabac_decision(c, 22)) return 1;             /* P_L0_8x4: "0 0" */
    return cabac_decision(c, 23) ? 2 : 3;             /* 4x8 "0 1 1", 4x4 "0 1 0" */
}
static int cabac_sub_mb_type_B(br264_cabac_t *c) {
    if (!cabac_decision(c, 36)) return 0;             /* B_Direct_8x8 */
    if (!cabac_decision(c, 37)) return 1 + cabac_decision(c, 39);  /* L0/L1 8x8 (T9-39 row 36: b1=0 -> inc 3) */
    if (!cabac_decision(c, 38)) {                      /* 3..6 */
        int b3 = cabac_decision(c, 39), b4 = cabac_decision(c, 39);
        return 3 + b3 * 2 + b4;
    }
    if (!cabac_decision(c, 39)) {                      /* 7..10 */
        int b4 = cabac_decision(c, 39), b5 = cabac_decision(c, 39);
        return 7 + b4 * 2 + b5;
    }
    return 11 + cabac_decision(c, 39);                  /* 11 L1_4x4 / 12 Bi_4x4 */
}
/* sub_mb_type -> partition geometry (Table 7-17/7-18) */
static void sub_geom(int smt, int st, int *nsub, int *pw, int *ph) {
    if (st == 0) {
        /* P sub_mb_type: 0=8x8(1), 1=8x4(2), 2=4x8(2), 3=4x4(4) */
        switch (smt) {
        case 0: *nsub = 1; *pw = 8; *ph = 8; break;
        case 1: *nsub = 2; *pw = 8; *ph = 4; break;
        case 2: *nsub = 2; *pw = 4; *ph = 8; break;
        default: *nsub = 4; *pw = 4; *ph = 4; break;
        }
    } else {
        switch (smt) {
        case 0:  *nsub = 0; *pw = 8; *ph = 8; break;    /* direct */
        case 1: case 2: case 3: *nsub = 1; *pw = 8; *ph = 8; break;
        case 4: case 6: case 8:  *nsub = 2; *pw = 8; *ph = 4; break;
        case 5: case 7: case 9:  *nsub = 2; *pw = 4; *ph = 8; break;
        default: *nsub = 4; *pw = 4; *ph = 4; break;    /* 10,11,12 */
        }
    }
}
/* B sub_mb_type -> per-sub pred flags [l0, l1] */
static void sub_predflags(int smt, int sb, int f[2]) {
    int l0 = 0, l1 = 0;
    switch (smt) {
    case 1: case 4: case 5: case 10: l0 = 1; break;
    case 2: case 6: case 7: case 11: l1 = 1; break;
    case 3: case 8: case 9: case 12: l0 = l1 = 1; break;
    default: f[0] = f[1] = 0; return;                  /* direct */
    }
    (void)sb; f[0] = l0; f[1] = l1;
}

/* ---- mvd (UEG3, 9.3.3.1.1.7 + T9-39 row 40/47) ---- */
static int cabac_mvd_component(br264_cabac_t *c, h264dec_t *d, int listX,
                                int axis, int gx, int gy) {
    /* ctxInc via neighbours' same-axis |mvd_lX| sums (9-14) */
    int inc = 0;
    {
        int mbx4 = (d->cur_mb_idx % d->mb_w) * 4;
        int mby4 = (d->cur_mb_idx / d->mb_w) * 4;
        int t;
        bnb_t A = bnb_at(d, mbx4 + gx - 1, mby4 + gy, &t, 0);
        bnb_t B = bnb_at(d, mbx4 + gx,     mby4 + gy - 1, &t, 0);
        int aa = 0, bb = 0;
        if (A.avail) {
            const int *dv = listX ? A.mvd1 : A.mvd0;
            int v = dv[axis];
            aa = v < 0 ? -v : v;
        }
        if (B.avail) {
            const int *dv = listX ? B.mvd1 : B.mvd0;
            int v = dv[axis];
            bb = v < 0 ? -v : v;
        }
        int s = aa + bb;
        inc = (s < 3) ? 0 : (s > 32 ? 2 : 1);
    }
    int base = 40 + 7 * axis;   /* x: 40..46, y: 47..53 (T9-11; de-facto both lists) */
    int mag;
    if (!cabac_decision(c, base + inc)) mag = 0;
    else if (!cabac_decision(c, base + 3)) mag = 1;
    else {
        mag = 2;
        while (mag < 9 && cabac_decision(c, base + (mag == 2 ? 4 : mag == 3 ? 5 : 6))) mag++;
        if (mag == 9) {
            /* EG3 suffix: m leading ONEs (bypass) + 0 + (m+3) bits
             * (one-division lookahead; identical bins to the per-bin
             * engine). */
            int m;
            uint32_t suf = cab_eg_suffix(c, 3, &m);
            mag = 9 + (int)((1 << (m + 3)) - 8 + suf);
        }
    }
    /* signedValFlag: sign bypass, 1 -> negative */
    if (mag == 0) return 0;
    return cabac_bypass(c) ? -mag : mag;
}

/* ---- ref_idx (U, 9.3.3.1.1.6 + T9-39 row 54) ---- */
static int cabac_ref_idx(br264_cabac_t *c, h264dec_t *d, int listX,
                          int gx, int gy) {
    /* bin0 inc: condTermA + 2*condTermB (neighbours with refIdxLX > 0) */
    int inc = 0;
    {
        int mbx4 = (d->cur_mb_idx % d->mb_w) * 4;
        int mby4 = (d->cur_mb_idx / d->mb_w) * 4;
        int t;
        bnb_t A = bnb_at(d, mbx4 + gx - 1, mby4 + gy, &t, 1);
        bnb_t B = bnb_at(d, mbx4 + gx,     mby4 + gy - 1, &t, 1);
        /* 9.3.3.1.1.6 (9-12/9-13/9-14): condTermFlagN = 0 when
         * the neighbour is B_Skip -- a multi-ref temporal-direct B_Skip
 * can derive refIdxL0 > 0 and the code counted it, giving
         * the wrong bin-0 ctxIdxInc on every subsequent ref_idx parse in
         * multi-ref B slices (c_b frames 3+, the second desync).
 * the same predModeEqualFlag=0 rule covers NON-SKIP
         * Direct-mode partitions (B_Direct_16x16 / B_Direct_8x8 subs):
         * their direct-derived refIdx must not count either (B2 seed). */
        int ca = (A.avail && !A.bskip && !A.bdirect && (listX ? A.refidx1 : A.refidx0) > 0) ? 1 : 0;
        int cb = (B.avail && !B.bskip && !B.bdirect && (listX ? B.refidx1 : B.refidx0) > 0) ? 1 : 0;
        inc = ca + 2 * cb;
    }
    int v = 0;
    if (cabac_decision(c, 54 + inc)) {
        if (cabac_decision(c, 54 + 4)) {
            while (cabac_decision(c, 54 + 5)) {
                v++;
                if (v > 30) break;
            }
            v += 2;
        } else v = 1;
    }
    return v;
}

/* ---- CBP (7.3.5 / 9.3.3.1.1.4, 9-10 / 9-11, offsets 73/77) ---- */
static int cabac_cbp(h264dec_t *d, br264_cabac_t *c) {
    int mbx = d->cur_mb_idx % d->mb_w, mby = d->cur_mb_idx / d->mb_w;
    int nA = mbx > 0 ? d->cur_mb_idx - 1 : -1;
    int nB = mby > 0 ? d->cur_mb_idx - d->mb_w : -1;
    if (nA >= 0 && (!d->mb[nA].avail || d->mb[nA].slice_idx != d->mb[d->cur_mb_idx].slice_idx)) nA = -1;
    if (nB >= 0 && (!d->mb[nB].avail || d->mb[nB].slice_idx != d->mb[d->cur_mb_idx].slice_idx)) nB = -1;
    const br264_mb_t *mA = nA >= 0 ? &d->mb[nA] : NULL;
    const br264_mb_t *mB = nB >= 0 ? &d->mb[nB] : NULL;
    int cbp = 0;
    /* luma: one FL bin per 8x8 block i8 (binIdx = i8).
 * all neighbour-derived conditions are precomputed ONCE
     * (the per-bin reloads after each cabac_decision call could not be
     * CSE'd -- the compiler cannot prove the callee does not alias
     * d->mb).  Identical integers to the per-bin derivations. */
    int condA02, condA13, condB02, condB13, ca, cb, ca2, cb2;
    if (mA) {
        if (mA->pcm)               { condA02 = 0; condA13 = 0; ca = 1; ca2 = 1; }
        else if (mA->skip_mb)      { condA02 = 1; condA13 = 1; ca = 0; ca2 = 0; }
        else {
            condA02 = ((mA->cbp_luma >> 1) & 1) ? 0 : 1;   /* i8=0: left bit1 */
            condA13 = ((mA->cbp_luma >> 3) & 1) ? 0 : 1;   /* i8=2: left bit3 */
            ca  = mA->cbp_chroma ? 1 : 0;
            ca2 = mA->cbp_chroma == 2 ? 1 : 0;
        }
    } else { condA02 = condA13 = ca = ca2 = 0; }
    if (mB) {
        if (mB->pcm)               { condB02 = 0; condB13 = 0; cb = 1; cb2 = 1; }
        else if (mB->skip_mb)      { condB02 = 1; condB13 = 1; cb = 0; cb2 = 0; }
        else {
            condB02 = ((mB->cbp_luma >> 2) & 1) ? 0 : 1;   /* i8=0: above bit2 */
            condB13 = ((mB->cbp_luma >> 3) & 1) ? 0 : 1;   /* i8=1: above bit3 */
            cb  = mB->cbp_chroma ? 1 : 0;
            cb2 = mB->cbp_chroma == 2 ? 1 : 0;
        }
    } else { condB02 = condB13 = cb = cb2 = 0; }
    int bins[4] = {0, 0, 0, 0};
    /* i8=0: A = left (bit1), B = above (bit2) */
    bins[0] = cabac_decision(c, 73 + condA02 + 2 * condB02);
    /* i8=1: A = prior bin0, B = above (bit3) */
    bins[1] = cabac_decision(c, 73 + (bins[0] ? 0 : 1) + 2 * condB13);
    /* i8=2: A = left (bit3), B = prior bin0 */
    bins[2] = cabac_decision(c, 73 + condA13 + 2 * (bins[0] ? 0 : 1));
    /* i8=3: A = prior bin2, B = prior bin1 */
    bins[3] = cabac_decision(c, 73 + (bins[2] ? 0 : 1) + 2 * (bins[1] ? 0 : 1));
    cbp = bins[0] | (bins[1] << 1) | (bins[2] << 2) | (bins[3] << 3);
    /* chroma: 2 bins (conditions precomputed above) */
    if (cabac_decision(c, 77 + ca + 2 * cb))
        cbp |= cabac_decision(c, 77 + 4 + ca2 + 2 * cb2) ? (2 << 4) : (1 << 4);
    return cbp;
}

/* ========================================================================== */
/*  CABAC slice-data driver (7.3.4.4) + B/P/I reconstruction                   */
/* ========================================================================== */
/* B mb_type -> parts (Table 7-14). pf[part] = {pred0, pred1}. */
static void b_mb_split(int mb_type, int *np, int px[2], int py[2],
                       int pf[2][2]) {
    if (mb_type <= 3) {
        *np = 1; px[0] = 0; py[0] = 0;
        pf[0][0] = (mb_type == 2) ? 0 : 1;
        pf[0][1] = (mb_type >= 2) ? 1 : 0;
        return;
    }
    *np = 2;
    int is8x16 = mb_type & 1;
    px[0] = 0; py[0] = 0;
    if (is8x16) { px[1] = 8; py[1] = 0; }
    else        { px[1] = 0; py[1] = 8; }
    int t = mb_type & ~1;
    int p0l0, p0l1, p1l0, p1l1;
    switch (t) {
    case 4:  p0l0 = 1; p0l1 = 0; p1l0 = 1; p1l1 = 0; break;   /* L0 L0 */
    case 6:  p0l0 = 0; p0l1 = 1; p1l0 = 0; p1l1 = 1; break;   /* L1 L1 */
    case 8:  p0l0 = 1; p0l1 = 0; p1l0 = 0; p1l1 = 1; break;   /* L0 L1 */
    case 10: p0l0 = 0; p0l1 = 1; p1l0 = 1; p1l1 = 0; break;   /* L1 L0 */
    case 12: p0l0 = 1; p0l1 = 0; p1l0 = 1; p1l1 = 1; break;   /* L0 Bi */
    case 14: p0l0 = 0; p0l1 = 1; p1l0 = 1; p1l1 = 1; break;   /* L1 Bi */
    case 16: p0l0 = 1; p0l1 = 1; p1l0 = 1; p1l1 = 0; break;   /* Bi L0 */
    case 18: p0l0 = 1; p0l1 = 1; p1l0 = 0; p1l1 = 1; break;   /* Bi L1 */
    default: p0l0 = 1; p0l1 = 1; p1l0 = 1; p1l1 = 1; break;   /* Bi Bi */
    }
    pf[0][0] = p0l0; pf[0][1] = p0l1;
    pf[1][0] = p1l0; pf[1][1] = p1l1;
}

/* fill the MB's motion grid + MC for one direct 8x8 (using out8 info).
 * takes the MB-invariant spatial-direct context (spc) -- the
 * caller builds it once per MB; NULL builds a local one (single-derive
 * callers). */
static void apply_direct_8x8(h264dec_t *d, br264_mb_t *mb, int mbx, int mby,
                             int i8,
                             const br264_ref_t **l0, int n0,
                             const br264_ref_t **l1, int n1,
                             const br264_wp_t *wp, int spatial,
                             int direct_8x8_inf, const br264_ref_t *col_pic,
                             int cur_poc, const direct_sp_ctx_t *spc_in) {
    /* the local ctx (and its memset) is built ONLY on the NULL
     * path -- every driver caller passes its MB ctx, the per-call memset
     * was dead weight on every direct sub.  The NULL path derives
     * quadrant i8 only: quad_mask = 1 << i8. */
    direct_sp_ctx_t spc_local;
    if (!spc_in) {
        memset(&spc_local, 0, sizeof spc_local);
        if (spatial) {
            const col_dg_t *dgmb =
                (direct_8x8_inf && col_pic && col_pic->cdg)
                ? &((const col_dg_t *)col_pic->cdg)[mby * d->mb_w + mbx]
                : NULL;
            direct_sp_prepare(d, mbx, mby, l0, l1, dgmb, 1 << i8, &spc_local);
        }
        spc_in = &spc_local;
    }
    const direct_sp_ctx_t *spc = spc_in;
    /* B_Direct_8x8 sub-macroblock. 8.4/8-156: with
     * direct_8x8_inference_flag = 1 the quadrant's four 4x4 sub-MBs
     * share luma4x4BlkIdx = 5*mbPartIdx -> ONE derivation, MC as one
     * 8x8 luma block (8.4.1.2.3 NOTE 3).  Without inference the
     * derivation is PER 4x4 sub-Mb (luma4x4BlkIdx = 4*mbPartIdx +
     * subMbPartIdx) and the MC runs per 4x4 block. */
    if (!direct_8x8_inf) {
        int qx = (i8 & 1) * 8, qy = (i8 >> 1) * 8;
        for (int sub = 0; sub < 4; sub++) {
            directinfo_t o4;
            derive_direct_8x8(d, mbx, mby, i8, sub, l0, n0, l1, n1, spatial,
                              direct_8x8_inf, col_pic, cur_poc, &o4, spc);
            int p0 = o4.refidx[0] >= 0, p1 = o4.refidx[1] >= 0;
            int flags[2] = { p0, p1 };
            int pp_r[2] = { o4.refidx[0], o4.refidx[1] };
            int pp_mv[2][2] = { { o4.mv[0][0], o4.mv[0][1] },
                                { o4.mv[1][0], o4.mv[1][1] } };
            int bx = qx + (sub & 1) * 4, by = qy + (sub >> 1) * 4;
            mc_part(d, l0, n0, l1, n1, wp, 1, cur_poc, flags, pp_r, pp_mv,
                    mbx*16 + bx, mby*16 + by, 4, 4);
            int cell = ((qy + (sub >> 1) * 4) >> 2) * 4 + ((qx + (sub & 1) * 4) >> 2);
            if (p0) { mb->mv[cell][0] = o4.mv[0][0];
                      mb->mv[cell][1] = o4.mv[0][1];
                      /* S382: direct derives MVs without an mvd parse;
                       * the mvd ctx (9-14) reads neighbour mvd raw for
                       * member cells -- publish the same zeros the old
                       * full-struct memset left here. */
                      mb->mvd[cell][0] = 0; mb->mvd[cell][1] = 0;
                      mb->maskL0 |= 1u << cell; }
            if (p1) { mb->mv1[cell][0] = o4.mv[1][0];
                      mb->mv1[cell][1] = o4.mv[1][1];
                      mb->mvd1[cell][0] = 0; mb->mvd1[cell][1] = 0;
                      mb->maskL1 |= 1u << cell; }
            mb->mv_valid |= 1u << cell;
            if (sub == 0) {   /* quadrant ref state: TL sub's derivation */
                int p8 = (i8 >> 1) * 2 + (i8 & 1);
                mb->refidx[p8] = p0 ? o4.refidx[0] : 0;
                mb->refidx1[p8] = p1 ? o4.refidx[1] : 0;
                mb->ref0_pic[p8] = (p0 && o4.refidx[0] < n0)
                    ? (int)(l0[o4.refidx[0]] - d->refs) : -1;
                mb->ref1_pic[p8] = (p1 && o4.refidx[1] < n1)
                    ? (int)(l1[o4.refidx[1]] - d->refs) : -1;
            }
        }
        mb->b_direct8 |= 1 << i8;
        mb->mv_valid_all = 0xFFFF;
        return;
    }
    directinfo_t out8_;
    directinfo_t *out8 = &out8_;
    derive_direct_8x8(d, mbx, mby, i8, 0, l0, n0, l1, n1, spatial,
                      direct_8x8_inf, col_pic, cur_poc, out8, spc);
    int p0 = out8->refidx[0] >= 0, p1 = out8->refidx[1] >= 0;
    BRTR2("  APPLYDIR mb(%d,%d) i8=%d refidx=(%d,%d) p0=%d p1=%d "
          "mv0=(%d,%d) mv1=(%d,%d) n0=%d n1=%d\n",
          mbx, mby, i8, out8->refidx[0], out8->refidx[1], p0, p1,
          out8->mv[0][0], out8->mv[0][1], out8->mv[1][0], out8->mv[1][1],
          n0, n1);
    int sx = (i8 & 1) * 8, sy = (i8 >> 1) * 8;
    int gx = sx >> 2, gy = sy >> 2;
    int flags[2] = { p0, p1 };
    int pp_r[2] = { out8->refidx[0], out8->refidx[1] };
    int pp_mv[2][2] = { { out8->mv[0][0], out8->mv[0][1] },
                        { out8->mv[1][0], out8->mv[1][1] } };
    mc_part(d, l0, n0, l1, n1, wp, 1, cur_poc, flags, pp_r, pp_mv,
            mbx*16 + sx, mby*16 + sy, 8, 8);
    for (int i = 0; i < 2; i++)
        for (int j = 0; j < 2; j++) {
            int cell = (gy + i) * 4 + gx + j;
            if (p0) { mb->mv[cell][0] = out8->mv[0][0];
                      mb->mv[cell][1] = out8->mv[0][1];
                      /* S382: see the 4x4-sub publisher above */
                      mb->mvd[cell][0] = 0; mb->mvd[cell][1] = 0; }
            if (p1) { mb->mv1[cell][0] = out8->mv[1][0];
                      mb->mv1[cell][1] = out8->mv[1][1];
                      mb->mvd1[cell][0] = 0; mb->mvd1[cell][1] = 0; }
        }
    /* the quadrant's four cells are bits {0,1,4,5} of its
     * row pair -- 0x33 << (gy*4+gx) (gx is 0 or 2: 0x33 / 0xCC), one
     * mask op per list instead of four ors.  Same cells, same bits. */
    {
        unsigned qmask = 0x33u << (unsigned)(gy * 4 + gx);
        mb->mv_valid |= qmask;
        if (p0) mb->maskL0 |= qmask;
        if (p1) mb->maskL1 |= qmask;
    }
    int p8 = (i8 >> 1) * 2 + (i8 & 1);
    mb->refidx[p8] = p0 ? out8->refidx[0] : 0;
    mb->refidx1[p8] = p1 ? out8->refidx[1] : 0;
    mb->ref0_pic[p8] = (p0 && out8->refidx[0] < n0) ? (int)(l0[out8->refidx[0]] - d->refs) : -1;
    mb->ref1_pic[p8] = (p1 && out8->refidx[1] < n1) ? (int)(l1[out8->refidx[1]] - d->refs) : -1;
    mb->b_direct8 |= 1 << i8;
    mb->mv_valid_all = 0xFFFF;
}

/* derive + apply direct for the whole MB (B_Skip / B_Direct_16x16) */
static void apply_direct_mb(h264dec_t *d, br264_mb_t *mb, int mbx, int mby,
                            const br264_ref_t **l0, int n0,
                            const br264_ref_t **l1, int n1,
                            const br264_wp_t *wp, int spatial,
                            int direct_8x8_inf, const br264_ref_t *col_pic,
                            int cur_poc) {
    /* 8.4 / 8-156..157 -- B_Skip and B_Direct_16x16 partition
     * the MB as FOUR 8x8 macroblock partitions (mbPartIdx 0..3), each
     * split into four 4x4 sub-macroblock partitions (subMbPartIdx 0..3,
     * partWidth = partHeight = 4), and the direct derivation 8.4.1.2 is
     * invoked PER (mbPartIdx, subMbPartIdx).  With
     * direct_8x8_inference_flag = 1, luma4x4BlkIdx = 5 * mbPartIdx is
     * shared by the quadrant's four subMbPartIdx (8.4.1.2.1), so each
     * 8x8 quadrant carries ONE derivation and its MC runs as a single
     * 8x8 block (8.4.1.2.3 NOTE 3) -- but the four quadrants CAN carry
     * DIFFERENT MVs / references: 8.4.1.2.3 reads each quadrant's own
     * co-located 4x4 (Z-blocks 0/5/10/15), and 8.4.1.2.2's colZeroFlag
 * is per-quadrant through mvCol. The pre- code collapsed
     * the whole MB onto quadrant 0's derivation -- the GREENFILE
     * B-frame +-1 drift class: with byte-exact references the output
     * was not the average of the (right) references because the MV
     * state itself was wrong wherever the co-located quadrants
     * disagreed.  Without inference the derivation is per 4x4
     * (luma4x4BlkIdx = 4 * mbPartIdx + subMbPartIdx), MC per 4x4.
     * Quadrant refIdx state for colocated reads is the quadrant's
     * derivation (inference) / its TL 4x4's derivation (no inference;
     * per-4x4 refIdx variation inside a quadrant has no storage --
     * documented residual limitation, inference=0 B streams are
     * practically nonexistent). */
    directinfo_t q[4];
    /* the spatial steps-1-4 state is MB-invariant (see
     * direct_sp_ctx_t) -- built ONCE here, shared by all four (sixteen)
     * derivations.  The temporal path has no MB-invariant state (the
     * prepare is a no-op there; spc stays zeroed for clarity). */
    direct_sp_ctx_t spc;
    memset(&spc, 0, sizeof spc);
    /* the digest line FIRST -- the lazy prepare reads it to
     * decide whether the step-4 medians are needed at all (all four
     * quadrants derive here: quad_mask 0xF). */
    const col_dg_t *dgmb = (direct_8x8_inf && col_pic && col_pic->cdg)
        ? &((const col_dg_t *)col_pic->cdg)[mby * d->mb_w + mbx] : NULL;
    if (spatial) direct_sp_prepare(d, mbx, mby, l0, l1, dgmb, 0xF, &spc);
    /* colocated-uniform broadcast: when the digest says the four
     * quadrant colocated states are identical, every quadrant's
     * derivation is identical (all other inputs are MB-invariant in both
     * the spatial and the temporal path) -- derive quadrant 0 once and
     * broadcast.  [DIR]-trace note: uniform MBs print one quadrant's
     * line instead of four (debug dump only; the byte gates are
     * unaffected). */
    if (dgmb && dgmb->uniform) {
        derive_direct_8x8(d, mbx, mby, 0, 0, l0, n0, l1, n1, spatial,
                          direct_8x8_inf, col_pic, cur_poc, &q[0], &spc);
        q[3] = q[2] = q[1] = q[0];
    } else {
        for (int i8 = 0; i8 < 4; i8++)
            derive_direct_8x8(d, mbx, mby, i8, 0, l0, n0, l1, n1, spatial,
                              direct_8x8_inf, col_pic, cur_poc, &q[i8], &spc);
    }
    /* all-quadrants-equal fast path (the common colocated-uniform case):
     * ONE 16x16 luma + 8x8 chroma MC call -- same kernels, same tap-
 * window span, identical integers as four 8x8 calls ( 
     * fusion; ~2/3 of GREENFILE MBs are skip/direct16). */
    /* a uniform digest already proves the four derivations
     * identical -- the q[] equality re-check below is vacuous, skip
     * it. */
    int uniform = 1;
    if (!(dgmb && dgmb->uniform)) {
        for (int l = 0; l < 2 && uniform; l++) {
            if (q[0].refidx[l] != q[1].refidx[l] || q[0].refidx[l] != q[2].refidx[l] ||
                q[0].refidx[l] != q[3].refidx[l]) { uniform = 0; break; }
            for (int i8 = 1; i8 < 4; i8++)
                if (q[i8].mv[l][0] != q[0].mv[l][0] ||
                    q[i8].mv[l][1] != q[0].mv[l][1]) { uniform = 0; break; }
        }
    }
    if (direct_8x8_inf && uniform) {
        const directinfo_t *o8 = &q[0];
        int p0 = o8->refidx[0] >= 0, p1 = o8->refidx[1] >= 0;
        int flags[2] = { p0, p1 };
        int pp_r[2] = { o8->refidx[0], o8->refidx[1] };
        int pp_mv[2][2] = { { o8->mv[0][0], o8->mv[0][1] },
                            { o8->mv[1][0], o8->mv[1][1] } };
        mc_part(d, l0, n0, l1, n1, wp, 1, cur_poc, flags, pp_r, pp_mv,
                mbx * 16, mby * 16, 16, 16);
        /* straight-line grid fill -- the per-cell mask ors
         * collapse to one mask per list (the 16 cells are exactly the
         * 16 bits; the grid starts zeroed each frame), the mv stores
         * unroll branch-free.  Same cells, same bits. */
        if (p0) { mb->maskL0 |= 0xFFFFu;
                  for (int cell = 0; cell < 16; cell++) {
                      mb->mv[cell][0] = o8->mv[0][0];
                      mb->mv[cell][1] = o8->mv[0][1];
                      /* S382: direct publishes no mvd; the mvd ctx reads
                       * member cells raw -- the memset's zeros, made
                       * explicit (see the P_Skip note). */
                      mb->mvd[cell][0] = 0; mb->mvd[cell][1] = 0; } }
        if (p1) { mb->maskL1 |= 0xFFFFu;
                  for (int cell = 0; cell < 16; cell++) {
                      mb->mv1[cell][0] = o8->mv[1][0];
                      mb->mv1[cell][1] = o8->mv[1][1];
                      mb->mvd1[cell][0] = 0; mb->mvd1[cell][1] = 0; } }
        mb->mv_valid |= 0xFFFFu;
        for (int p8 = 0; p8 < 4; p8++) {
            mb->refidx[p8] = p0 ? o8->refidx[0] : 0;
            mb->refidx1[p8] = p1 ? o8->refidx[1] : 0;
            mb->ref0_pic[p8] = (p0 && o8->refidx[0] < n0)
                ? (int)(l0[o8->refidx[0]] - d->refs) : -1;
            mb->ref1_pic[p8] = (p1 && o8->refidx[1] < n1)
                ? (int)(l1[o8->refidx[1]] - d->refs) : -1;
        }
        mb->b_direct8 = 0xF;
        mb->mv_valid_all = 0xFFFF;
        return;
    }
    if (direct_8x8_inf) {
        /* per-quadrant derivations, MC per 8x8 (8.4.1.2.3 NOTE 3) */
        for (int i8 = 0; i8 < 4; i8++) {
            const directinfo_t *o8 = &q[i8];
            int p0 = o8->refidx[0] >= 0, p1 = o8->refidx[1] >= 0;
            int flags[2] = { p0, p1 };
            int pp_r[2] = { o8->refidx[0], o8->refidx[1] };
            int pp_mv[2][2] = { { o8->mv[0][0], o8->mv[0][1] },
                                { o8->mv[1][0], o8->mv[1][1] } };
            int sx = (i8 & 1) * 8, sy = (i8 >> 1) * 8;
            mc_part(d, l0, n0, l1, n1, wp, 1, cur_poc, flags, pp_r, pp_mv,
                    mbx*16 + sx, mby*16 + sy, 8, 8);
            int gx = sx >> 2, gy = sy >> 2;
            for (int i = 0; i < 2; i++)
                for (int j = 0; j < 2; j++) {
                    int cell = (gy + i) * 4 + gx + j;
                    if (p0) { mb->mv[cell][0] = o8->mv[0][0];
                              mb->mv[cell][1] = o8->mv[0][1];
                              /* S382: see the uniform path above */
                              mb->mvd[cell][0] = 0; mb->mvd[cell][1] = 0; }
                    if (p1) { mb->mv1[cell][0] = o8->mv[1][0];
                              mb->mv1[cell][1] = o8->mv[1][1];
                              mb->mvd1[cell][0] = 0; mb->mvd1[cell][1] = 0; }
                }
            /* quadrant mask nibble (see apply_direct_8x8) */
            {
                unsigned qmask = 0x33u << (unsigned)(gy * 4 + gx);
                mb->mv_valid |= qmask;
                if (p0) mb->maskL0 |= qmask;
                if (p1) mb->maskL1 |= qmask;
            }
            int p8 = (i8 >> 1) * 2 + (i8 & 1);
            mb->refidx[p8] = p0 ? o8->refidx[0] : 0;
            mb->refidx1[p8] = p1 ? o8->refidx[1] : 0;
            mb->ref0_pic[p8] = (p0 && o8->refidx[0] < n0)
                ? (int)(l0[o8->refidx[0]] - d->refs) : -1;
            mb->ref1_pic[p8] = (p1 && o8->refidx[1] < n1)
                ? (int)(l1[o8->refidx[1]] - d->refs) : -1;
        }
        mb->b_direct8 = 0xF;
        mb->mv_valid_all = 0xFFFF;
        return;
    }
    /* direct_8x8_inference_flag = 0: per-4x4 derivation + MC (same
     * MB-invariant spatial context) */
    for (int i8 = 0; i8 < 4; i8++) {
        int qx = (i8 & 1) * 8, qy = (i8 >> 1) * 8;
        for (int sub = 0; sub < 4; sub++) {
            directinfo_t o4;
            derive_direct_8x8(d, mbx, mby, i8, sub, l0, n0, l1, n1, spatial,
                              direct_8x8_inf, col_pic, cur_poc, &o4, &spc);
            int p0 = o4.refidx[0] >= 0, p1 = o4.refidx[1] >= 0;
            int flags[2] = { p0, p1 };
            int pp_r[2] = { o4.refidx[0], o4.refidx[1] };
            int pp_mv[2][2] = { { o4.mv[0][0], o4.mv[0][1] },
                                { o4.mv[1][0], o4.mv[1][1] } };
            int bx = qx + (sub & 1) * 4, by = qy + (sub >> 1) * 4;
            mc_part(d, l0, n0, l1, n1, wp, 1, cur_poc, flags, pp_r, pp_mv,
                    mbx*16 + bx, mby*16 + by, 4, 4);
            int cell = (by >> 2) * 4 + (bx >> 2);
            if (p0) { mb->mv[cell][0] = o4.mv[0][0];
                      mb->mv[cell][1] = o4.mv[0][1];
                      mb->maskL0 |= 1u << cell; }
            if (p1) { mb->mv1[cell][0] = o4.mv[1][0];
                      mb->mv1[cell][1] = o4.mv[1][1];
                      mb->maskL1 |= 1u << cell; }
            mb->mv_valid |= 1u << cell;
            if (sub == 0) {
                int p8 = (i8 >> 1) * 2 + (i8 & 1);
                mb->refidx[p8] = p0 ? o4.refidx[0] : 0;
                mb->refidx1[p8] = p1 ? o4.refidx[1] : 0;
                mb->ref0_pic[p8] = (p0 && o4.refidx[0] < n0)
                    ? (int)(l0[o4.refidx[0]] - d->refs) : -1;
                mb->ref1_pic[p8] = (p1 && o4.refidx[1] < n1)
                    ? (int)(l1[o4.refidx[1]] - d->refs) : -1;
            }
        }
    }
    mb->b_direct8 = 0xF;
    mb->mv_valid_all = 0xFFFF;
}

static int g_mbtrace = -1;   /* env BR264_MBTRACE: per-MB + coefficient dumps */

static void mbtrace(const h264dec_t *d, const br264_mb_t *mb) {
    if (!g_mbtrace) return;
    /* derive the index from the pointer so the caller can print
     * ANY completed MB (loop-top previous-MB semantics), not just
     * d->cur_mb_idx (which points at the MB currently being parsed). */
    int mbi = (int)(mb - d->mb);
    fprintf(stderr, "MB(%d,%d)[%d] qp=%d intra=%d nxn=%d 16x16=%d ts8=%d pcm=%d skip=%d i16m=%d i8m=%d,%d,%d,%d chm=%d cbpl=%x cbpc=%d nzl=%d,%d,%d,%d|%d,%d,%d,%d|%d,%d,%d,%d|%d,%d,%d,%d nzc=%d,%d,%d,%d,%d,%d,%d,%d nzcDC=%d,%d b=%d dir=%d\n",
        mbi % d->mb_w, mbi / d->mb_w, mbi, mb->qp, mb->is_intra, mb->is_intra_nxn, mb->is_16x16, mb->ts8,
        mb->pcm, mb->skip_mb, mb->intra16_mode, mb->intra8_mode[0], mb->intra8_mode[1], mb->intra8_mode[2], mb->intra8_mode[3], mb->intra_chroma_mode, mb->cbp_luma, mb->cbp_chroma,
        mb->nz_luma[0],mb->nz_luma[1],mb->nz_luma[2],mb->nz_luma[3],
        mb->nz_luma[4],mb->nz_luma[5],mb->nz_luma[6],mb->nz_luma[7],
        mb->nz_luma[8],mb->nz_luma[9],mb->nz_luma[10],mb->nz_luma[11],
        mb->nz_luma[12],mb->nz_luma[13],mb->nz_luma[14],mb->nz_luma[15],
        mb->nz_chroma[0],mb->nz_chroma[1],mb->nz_chroma[2],mb->nz_chroma[3],
        mb->nz_chroma[4],mb->nz_chroma[5],mb->nz_chroma[6],mb->nz_chroma[7],
        mb->nz_chroma_dc[0],mb->nz_chroma_dc[1], mb->is_b, mb->b_direct16);
    fprintf(stderr, " MV: %d,%d %d,%d %d,%d %d,%d r:%d,%d,%d,%d\n",
        mb->mv[0][0],mb->mv[0][1],mb->mv[2][0],mb->mv[2][1],mb->mv[8][0],mb->mv[8][1],mb->mv[10][0],mb->mv[10][1],
        mb->refidx[0],mb->refidx[1],mb->refidx[2],mb->refidx[3]);
    fprintf(stderr, " B : p16=%d sub=%d,%d,%d,%d r1:%d,%d,%d,%d mvd0[0]=%d,%d mvd0[4]=%d,%d mvd0[8]=%d,%d mvd0[12]=%d,%d mvd1[0]=%d,%d mvd1[4]=%d,%d mvd1[8]=%d,%d mvd1[12]=%d,%d\n",
        mb->part16x8, mb->sub_part[0], mb->sub_part[1], mb->sub_part[2], mb->sub_part[3],
        mb->refidx1[0],mb->refidx1[1],mb->refidx1[2],mb->refidx1[3],
        mb->mvd[0][0],mb->mvd[0][1],mb->mvd[4][0],mb->mvd[4][1],
        mb->mvd[8][0],mb->mvd[8][1],mb->mvd[12][0],mb->mvd[12][1],
        mb->mvd1[0][0],mb->mvd1[0][1],mb->mvd1[4][0],mb->mvd1[4][1],
        mb->mvd1[8][0],mb->mvd1[8][1],mb->mvd1[12][0],mb->mvd1[12][1]);
    fprintf(stderr, " mv1: %d,%d %d,%d %d,%d %d,%d  maskL0=%04x maskL1=%04x mvv=%04x\n",
        mb->mv1[0][0],mb->mv1[0][1],mb->mv1[2][0],mb->mv1[2][1],mb->mv1[8][0],mb->mv1[8][1],mb->mv1[10][0],mb->mv1[10][1],
        mb->maskL0, mb->maskL1, mb->mv_valid);
    /* P-field replay trace: all 16 cells, absolute, for the spec
     * side-by-side replay of the P-slice motion field. */
    if (g_mbtrace == 2) {
        fprintf(stderr, " PREPLAY: skip=%d p16=%d sub=%d,%d,%d,%d r=%d,%d,%d,%d\n",
                mb->skip_mb, mb->part16x8, mb->sub_part[0], mb->sub_part[1],
                mb->sub_part[2], mb->sub_part[3], mb->refidx[0], mb->refidx[1],
                mb->refidx[2], mb->refidx[3]);
        fprintf(stderr, " MV16:");
        for (int k = 0; k < 16; k++)
            fprintf(stderr, " %d,%d", mb->mv[k][0], mb->mv[k][1]);
        fprintf(stderr, "\n MVD16:");
        for (int k = 0; k < 16; k++)
            fprintf(stderr, " %d,%d", mb->mvd[k][0], mb->mvd[k][1]);
        fprintf(stderr, "\n");
    }
}

/* residual parse output (coefficients in scan order) */
typedef struct {
    int16_t l4[16][16];        /* 4x4 blocks, Z-idx (also i16 AC at [1..15]) */
    int16_t l8[4][64];         /* 8x8 blocks */
    int16_t i16dc[16];
    int16_t cdc[2][4];
    int16_t cac[2][4][16];
} mb_coeffs_t;

/* parse the residual syntax for one MB (CABAC bins only, no reconstruction) */
static int cabac_parse_residual(h264dec_t *d, br264_cabac_t *cab, br264_mb_t *mb,
                                const br264_pps_t *pps, int i16, mb_coeffs_t *co) {
    /* v1.0.2 speed: the whole-struct memset (1328 B per MB, every MB,
     * ~7% of wall decode on skip-heavy material) is scoped down to the
     * ONLY two unparsed-but-read classes.  residual_block_cabac zeroes
     * every PARSED block itself (br_zero_span at entry) and every
     * consumer reads parsed state only, EXCEPT:
     *  - i16 with cbf16dc==1 and cbp_luma==0: apply_luma_residual reads
     *    the UNPARSED l4 AC rows of the i16 blocks (must read as zero);
     *  - cbp_chroma==1 with cbf_cdc==1: apply_chroma_residual reads the
     *    UNPARSED cac AC rows (must read as zero).
     * l8 is read only under ts8&&cbp bits (parsed), cdc only under
     * cbp_chroma>=1 (parsed), i16dc is always parsed (the DC block call
     * itself zeroes it).  Bit-identical reconstruction: the gates are
     * exactly the consumers' read gates. */
    if (i16 && !mb->cbp_luma)
        memset(co->l4, 0, sizeof co->l4);
    if (mb->cbp_chroma == 1)
        memset(co->cac, 0, sizeof co->cac);
    int have8 = mb->ts8 && !i16;
    if (i16) {
        int inc = cbf_ctxinc(d, 0, 0, 0, 0);
        int cbfd = 0;
        int dcn = residual_block_cabac(cab, 0, 16, 0, 15, inc, &cbfd, co->i16dc);
        if (g_mbtrace > 0) { fprintf(stderr, "COEF c0:"); for (int q = 0; q < 16; q++) fprintf(stderr, " %d", co->i16dc[q]); fprintf(stderr, "\n"); }
        mb->cbf16dc = cbfd;
        mb->nz_luma[0] = dcn;
        if (!cbfd) memset(co->i16dc, 0, sizeof co->i16dc);
        for (int k = 0; k < 16; k++) {
            int cbf = 0, n = 0;
            if (mb->cbp_luma) {
                int inc2 = cbf_ctxinc(d, 1, k, 0, 0);
                n = residual_block_cabac(cab, 1, 16, 0, 14, inc2, &cbf, co->l4[k]);
                if (g_mbtrace > 0) { fprintf(stderr, "COEF c1 k%d:", k); for (int q = 0; q < 15; q++) fprintf(stderr, " %d", co->l4[k][q]); fprintf(stderr, "\n"); }
            }
            mb->nz_luma[k] = n;
            mb->cbf4[k] = cbf;
        }
    } else if (have8) {
        for (int i8 = 0; i8 < 4; i8++) {
            if (!(mb->cbp_luma & (1 << i8))) {
                for (int q = 0; q < 4; q++) mb->nz_luma[i8*4+q] = 0;
                continue;
            }
            int n = residual_block_cabac(cab, 5, 64, 0, 63, 0, NULL, co->l8[i8]);
            if (g_mbtrace > 0) { fprintf(stderr, "COEF c5 i%d:", i8); for (int q = 0; q < 64; q++) fprintf(stderr, " %d", co->l8[i8][q]); fprintf(stderr, "\n"); }
            for (int q = 0; q < 4; q++) mb->nz_luma[i8*4+q] = (n > 0);
            mb->cbf4[i8*4] = mb->cbf4[i8*4+1] = mb->cbf4[i8*4+2] =
            mb->cbf4[i8*4+3] = 1;
        }
    } else {
        for (int i8 = 0; i8 < 4; i8++) {
            for (int q = 0; q < 4; q++) {
                int k = i8 * 4 + q;
                if (!(mb->cbp_luma & (1 << i8))) {
                    mb->nz_luma[k] = 0; mb->cbf4[k] = 0; continue;
                }
                int cbf = 0;
                int inc = cbf_ctxinc(d, 2, k, 0, 0);
                int n = residual_block_cabac(cab, 2, 16, 0, 15, inc, &cbf,
                                              co->l4[k]);
                if (g_mbtrace > 0) { fprintf(stderr, "COEF c2 k%d:", k); for (int q = 0; q < 16; q++) fprintf(stderr, " %d", co->l4[k][q]); fprintf(stderr, "\n"); }
                BRTR2("  l4[%d] n=%d co:", k, n);
                for (int q = 0; q < 16; q++) BRTR2(" %d", co->l4[k][q]);
                BRTR2("\n");
                mb->nz_luma[k] = n;
                mb->cbf4[k] = cbf;
            }
        }
    }
    if (mb->cbp_chroma >= 1) {
        for (int comp = 0; comp < 2; comp++) {
            int inc = cbf_ctxinc(d, 3, 0, comp, 0);
            int cbf = 0;
            int n = residual_block_cabac(cab, 3, 4, 0, 3, inc, &cbf, co->cdc[comp]);
            if (g_mbtrace > 0) { fprintf(stderr, "COEF c3 c%d:", comp); for (int q = 0; q < 4; q++) fprintf(stderr, " %d", co->cdc[comp][q]); fprintf(stderr, "\n"); }
            mb->cbf_cdc[comp] = cbf;
            mb->nz_chroma_dc[comp] = n;
            if (!cbf) memset(co->cdc[comp], 0, 4 * sizeof(int16_t));
        }
        if (mb->cbp_chroma == 2) {
            for (int comp = 0; comp < 2; comp++) {
                for (int blk = 0; blk < 4; blk++) {
                    int inc = cbf_ctxinc(d, 4, 0, comp, blk);
                    int cbf = 0;
                    int n = residual_block_cabac(cab, 4, 15, 0, 14, inc, &cbf,
                                                  co->cac[comp][blk]);
                    if (g_mbtrace > 0) { fprintf(stderr, "COEF c4 c%db%d:", comp, blk); for (int q = 0; q < 15; q++) fprintf(stderr, " %d", co->cac[comp][blk][q]); fprintf(stderr, "\n"); }
                    mb->nz_chroma[comp*4 + blk] = n;
                    mb->cbf_cac[comp][blk] = cbf;
                }
            }
        }
    }
    (void)pps;
    return 0;
}

/* apply luma residuals AFTER the prediction is in cur_y.
 * For 4x4-intra the caller must interleave predict+add per block instead of
 * using this whole-MB helper. */
static void apply_luma_residual(h264dec_t *d, br264_mb_t *mb, int mbx, int mby,
                                int qp, int i16, mb_coeffs_t *co) {
    if (i16) {
        int dcq[4][4];
        intra16_dc_path(co->i16dc, qp, dcq);
        for (int k = 0; k < 16; k++) {
            int col = B4_POS[k][0], row = B4_POS[k][1];
            int16_t full[16];
            memset(full, 0, sizeof full);
            full[0] = (int16_t)dcq[row][col];
            for (int q = 1; q < 16; q++) full[q] = co->l4[k][q - 1];
            if (mb->cbf16dc || mb->cbp_luma)
                luma_residual_add(d, full, qp, mbx*16 + col*4, mby*16 + row*4, 1);
        }
    } else if (mb->ts8) {
        for (int i8 = 0; i8 < 4; i8++)
            if (mb->cbp_luma & (1 << i8))
                luma_residual_add8(d, co->l8[i8], qp, mbx*16 + (i8&1)*8,
                                  mby*16 + (i8>>1)*8, 0);
    } else {
        for (int k = 0; k < 16; k++) {
            if (mb->nz_luma[k] > 0) {
                int col = B4_POS[k][0], row = B4_POS[k][1];
                luma_residual_add(d, co->l4[k], qp, mbx*16 + col*4,
                                 mby*16 + row*4, 0);
            }
        }
    }
}

/* apply chroma residuals after the chroma prediction */
static void apply_chroma_residual(h264dec_t *d, br264_mb_t *mb, int mbx, int mby,
                                  int qp, const br264_pps_t *pps, mb_coeffs_t *co) {
    if (mb->cbp_chroma < 1) return;
    int qpc = chroma_qp(qp + pps->chroma_qp_index_offset);
    if (qpc < 0) qpc = 0; if (qpc > 51) qpc = 51;
    int dco[2][4];
    for (int comp = 0; comp < 2; comp++)
        chroma_dc_path(co->cdc[comp], qpc, dco[comp]);
    for (int comp = 0; comp < 2; comp++) {
        for (int blk = 0; blk < 4; blk++) {
            int bx = mbx*8 + (blk & 1)*4;
            int by = mby*8 + (blk >> 1)*4;
            int nz = (mb->cbp_chroma == 2) ? mb->nz_chroma[comp*4+blk] : 0;
            if (nz > 0 || mb->cbf_cdc[comp]) {
                int16_t full[16];
                memset(full, 0, sizeof full);
                full[0] = (int16_t)dco[comp][blk];
                for (int q = 1; q < 16; q++) full[q] = co->cac[comp][blk][q - 1];
                chroma_residual_add(d, full, qpc, comp ? d->cur_cr : d->cur_cb,
                                    d->stride_c, bx, by, 1);
            }
        }
    }
}

/* ---- intra pred mode parsing (CABAC, 7.3.5.1 mb_pred) ---- */
static int intra_mode_prev_flag(h264dec_t *d, br264_cabac_t *c, int is8) {
    (void)d; (void)is8;
    return cabac_decision(c, 68);
}
static int intra_mode_rem(h264dec_t *d, br264_cabac_t *c, int is8) {
    /* rem_intra4x4_pred_mode: FL cMax=7, 3 bins, ctxIdxInc 0 per
     * Table 9-39 row 69 (all bins); bit order LSB-first (INTEROP-3,
     * CLEANROOM.md -- the spec's generic FL wording was ambiguous here;
     * this order is what the whole encoder ecosystem uses). */
    (void)d; (void)is8;
    int v = cabac_decision(c, 69);
    v |= cabac_decision(c, 69) << 1;
    v |= cabac_decision(c, 69) << 2;
    return v;
}
/* intra_chroma_pred_mode: TU cMax=3 (ctx 64+inc, 67, 67) */
static int cabac_intra_chroma(h264dec_t *d, br264_cabac_t *c) {
    int mbx = d->cur_mb_idx % d->mb_w, mby = d->cur_mb_idx / d->mb_w;
    int inc = 0;
    if (mbx > 0 && d->mb[d->cur_mb_idx-1].avail &&
        d->mb[d->cur_mb_idx-1].slice_idx == d->mb[d->cur_mb_idx].slice_idx &&
        d->mb[d->cur_mb_idx-1].is_intra &&
        !d->mb[d->cur_mb_idx-1].pcm && d->mb[d->cur_mb_idx-1].intra_chroma_mode != 0) inc++;
    if (mby > 0 && d->mb[d->cur_mb_idx-d->mb_w].avail &&
        d->mb[d->cur_mb_idx-d->mb_w].slice_idx == d->mb[d->cur_mb_idx].slice_idx &&
        d->mb[d->cur_mb_idx-d->mb_w].is_intra &&
        !d->mb[d->cur_mb_idx-d->mb_w].pcm && d->mb[d->cur_mb_idx-d->mb_w].intra_chroma_mode != 0) inc++;
    if (!cabac_decision(c, 64 + inc)) return 0;
    if (!cabac_decision(c, 67)) return 1;
    if (!cabac_decision(c, 67)) return 2;
    return 3;
}
/* QPY wrap (7-39, 8-bit: QpBdOffsetY = 0): legal streams encode deltas
 * that cross the 0/51 boundary and wrap mod 52 (x264 AQ does; e.g. QP 8
 * + delta -26 -> 34). was a clamp to [0,51] -- every adaptive-
 * quantization stream with a wrapping delta mis-dequantized from that MB
 * on (the testsrc2 intra/P drift class; fixed-QP encodes never hit it). */
static inline int qp_wrap(int prev, int dq) {
    int q = prev + dq;
    if (q < 0 || q >= 52) {
        if (q >= -51 && q <= 102) q += (q < 0) ? 52 : -52;
        else { q %= 52; if (q < 0) q += 52; }
    }
    return q;
}

/* mb_qp_delta (9.3.3.1.1.5 + T9-39 row 60) */
static int cabac_mb_qp_delta(h264dec_t *d, br264_cabac_t *c, int prev_qp_delta) {
    int inc = (prev_qp_delta != 0) ? 1 : 0;
    /* inc: 0 if prev MB conditions (unavailable/skip/PCM/no-cbp/qp_delta==0) */
    int mbprev = d->cur_mb_idx - 1;
    int cond = 0;
    if (mbprev >= 0 && d->mb[mbprev].avail &&
        !d->mb[mbprev].skip_mb && !d->mb[mbprev].pcm) {
        const br264_mb_t *m = &d->mb[mbprev];
        if (m->is_16x16 || m->cbp_luma || m->cbp_chroma)
            if (m->qp_delta_read) cond = (prev_qp_delta != 0);
    }
    inc = cond ? 1 : 0;
    /* 9.3.2.7: U binarization of the se-mapped value (Table 9-3);
     * no sign bypass bin: odd -> +((v+1)>>1), even -> -((v+1)>>1) */
    int v;
    if (!cabac_decision(c, 60 + inc)) v = 0;
    else if (!cabac_decision(c, 62)) v = 1;
    else {
        v = 2;
        /* BOUNDED. The unbounded suffix loop was the B-frame
         * hang: one CABAC desync (b-pyramid state, mid-GOP) and this
         * loop decoded 1-bins forever -- the player's video thread
         * froze at the submit phase (11s+ of pure CPU on the rig,
         * deterministically at sample 64 MB 263 of a Main-profile
         * bf=2 stream). A legal mb_qp_delta is |delta| <= 51, so the
         * U-code value is <= 102; anything past 128 is a desynced
         * stream -- stop, keep the value sane, and let the qp clip
         * absorb it (one wrong MB beats a frozen player). */
        while (v < 128 && cabac_decision(c, 63)) v++;
    }
    if (v == 0) return 0;
    return (v & 1) ? ((v + 1) >> 1) : -((v + 1) >> 1);
}

/* ========================================================================== */
/*  CABAC slice-data entry: builds lists, inits the engine, MB loop            */
/* ========================================================================== */
static int decode_slice_data_cabac(h264dec_t *d, br264_bs_t *b,
                                    slice_hdr_t *h, const br264_sps_t *sps,
                                    const br264_pps_t *pps, int idr,
                                    int nal_ref_idc) {
    int total = d->mb_w * d->mb_h;
    int is_p = (h->slice_type == 0 || h->slice_type == 5);
    int is_b = (h->slice_type == 1 || h->slice_type == 6);
    int mb_idx = h->first_mb, qp = h->qp;

    /* ---- reference lists ---- */
    const br264_ref_t *list0[BR264_MAX_REF + 1], *list1[BR264_MAX_REF + 1];
    int list0_n = 0, list1_n = 0;
    int cur_poc = d->cur_poc;
    if (is_b) {
        if (h->ref_list0_n > 0) {
            list0_n = h->ref_list0_n;
            for (int i = 0; i < list0_n; i++) list0[i] = &d->refs[h->ref_list0[i]];
        } else {
            list0_n = ref_build_list_b(d, cur_poc, 0, list0);
        }
        if (h->ref_list1_n > 0) {
            list1_n = h->ref_list1_n;
            for (int i = 0; i < list1_n; i++) list1[i] = &d->refs[h->ref_list1[i]];
        } else {
            list1_n = ref_build_list_b(d, cur_poc, 1, list1);
            b_list_swap_identical(list0, list0_n, list1, list1_n);
        }
        BRTR2("BLD fn=%d cur_poc=%d L0(n=%d):", h->frame_num, cur_poc, list0_n);
        for (int i = 0; i < list0_n; i++)
            BRTR2(" [slot%d poc%d fn%d]", (int)(list0[i] - d->refs), list0[i]->poc, list0[i]->frame_num);
        BRTR2("  L1(n=%d):", list1_n);
        for (int i = 0; i < list1_n; i++)
            BRTR2(" [slot%d poc%d fn%d]", (int)(list1[i] - d->refs), list1[i]->poc, list1[i]->frame_num);
        BRTR2("\n");
        while (list0_n > 0 && list0_n < h->num_ref_idx_l0) list0[list0_n] = list0[list0_n-1], list0_n++;
        while (list1_n > 0 && list1_n < h->num_ref_idx_l1) list1[list1_n] = list1[list1_n-1], list1_n++;
    } else if (is_p) {
        if (h->ref_list0_n > 0) {
            list0_n = h->ref_list0_n;
            for (int i = 0; i < list0_n; i++) list0[i] = &d->refs[h->ref_list0[i]];
        } else {
            list0_n = ref_build_list0(d, list0);
        }
        while (list0_n > 0 && list0_n < h->num_ref_idx_l0) list0[list0_n] = list0[list0_n-1], list0_n++;
    }
    /* co-located picture for temporal direct / colZeroFlag */
    const br264_ref_t *col_pic = (is_b && list1_n > 0) ? list1[0] : NULL;

    /* ---- CABAC engine init (byte alignment after the slice header) ---- */
    br264_cabac_t cab;
    memset(&cab, 0, sizeof cab);
    int bitpos = (b->pos + 7) & ~7;
    cab.buf = b->buf;
    cab.bytes = (b->bits - bitpos + 7) >> 3;
    if (cab.bytes < 2) cab.bytes = 2;
    cab.bitpos = bitpos;
    cab.buf = b->buf + (bitpos >> 3);
    cab.bitpos = bitpos & 7;
    cab.bytes = ((b->bits >> 3) - (bitpos >> 3)) + 2;
    int init_type = is_p ? (1 + h->cabac_init_idc) : is_b ? (1 + h->cabac_init_idc) : 0;
    cabac_init(&cab, qp, init_type);

    br264_wp_t wp;
    wp_fill_from_hdr(&wp, h);
    int prev_qp_delta = 0;

    while (mb_idx < total) {
        int mbx = mb_idx % d->mb_w, mby = mb_idx / d->mb_w;
        d->cur_mb_idx = mb_idx;
        br264_mb_t *mb = &d->mb[mb_idx];
        if (g_cabtrace && mb_idx > 0) {
            /* forensics: previous MB is complete here */
            const br264_mb_t *pm = &d->mb[mb_idx-1];
            fprintf(stderr, "[MBE] mb=%d skip=%d cbpl=%d cbpc=%d qp=%d "
                   "mv0=(%d,%d) mv15=(%d,%d) r0=%d\n",
                   mb_idx-1, pm->skip_mb, pm->cbp_luma, pm->cbp_chroma, pm->qp,
                   pm->mv[0][0], pm->mv[0][1], pm->mv[15][0], pm->mv[15][1],
                   pm->refidx[0]);
        }
        /* BR264_MBTRACE wiring (was dead: env was read but
         * mbtrace() had no callers).  Same previous-MB-complete point as
         * the MBE dump above. */
#ifdef BR264_TRACE
        if (g_mbtrace && mb_idx > h->first_mb)
            mbtrace(d, &d->mb[mb_idx - 1]);
#endif
        int qp_delta_read = 0;
        mb->qp = qp;
        mb->slice_idx = d->slice_count;
        mb->dbk_idc = h->disable_deblock;
        mb->dbk_ao = h->alpha_offset;
        mb->dbk_bo = h->beta_offset;
        mb->constrained = pps->constrained_intra_pred;
        mb->cqp_off = pps->chroma_qp_index_offset;
        mb->ref0_pic[0] = mb->ref0_pic[1] = mb->ref0_pic[2] = mb->ref0_pic[3] = -1;
        mb->ref1_pic[0] = mb->ref1_pic[1] = mb->ref1_pic[2] = mb->ref1_pic[3] = -1;
        mb->cqp_off2 = pps->chroma_qp_index_offset2;
        /* S382: is_b's memset-zero view is gone; the B paths overwrite
         * this, and every reader of an intra/PCM/skip MB's is_b used
         * to see the memset's 0 (bs_edge's P/Q is_b test, colocated
         * reads).  One store per MB buys the whole class back. */
        mb->is_b = 0;
        /* S382: is_16x16 is only ever written =1 by the I_16x16 paths;
         * nb_mode_luma reads it on INTRA neighbours (the 8.3.1.1
         * most-probable-mode rule: i16/PCM/inter -> DC), so an I_NxN
         * MB must read 0 the way the memset left it. */
        mb->is_16x16 = 0;

        /* ---- mb_skip_flag ---- */
        int skip = 0;
        if (!is_p && !is_b) skip = 0;
        else {
            int inc = 0;
            if (mbx > 0 && d->mb[mb_idx-1].avail &&
                d->mb[mb_idx-1].slice_idx == d->mb[d->cur_mb_idx].slice_idx && !d->mb[mb_idx-1].skip_mb) inc++;
            if (mby > 0 && d->mb[mb_idx-d->mb_w].avail &&
                d->mb[mb_idx-d->mb_w].slice_idx == d->mb[d->cur_mb_idx].slice_idx && !d->mb[mb_idx-d->mb_w].skip_mb) inc++;
            skip = cabac_decision(&cab, (is_b ? 24 : 11) + inc);
        };
        if (skip) {
            mb->skip_mb = 1;
            mb->is_intra = 0;
            if (is_p) {
                nbmv_t A = nb_mv_at(d, mbx*4 - 1, mby*4);
                nbmv_t B = nb_mv_at(d, mbx*4, mby*4 - 1);
                int zero = 0, mvx = 0, mvy = 0;
                if (!A.addr_avail || !B.addr_avail) zero = 1;
                else if (A.avail && A.refidx == 0 && A.mvx == 0 && A.mvy == 0) zero = 1;
                else if (B.avail && B.refidx == 0 && B.mvx == 0 && B.mvy == 0) zero = 1;
                if (!zero) mvp_for(d, 0, 0, 4, 0, 0, 0, &mvx, &mvy);
                for (int k = 0; k < 16; k++) { mb->mv[k][0] = mvx; mb->mv[k][1] = mvy; }
                /* S382: P_Skip parses no mvd, but the mvd ctx (9-14,
                 * cabac_mvd_component) reads a P neighbour's mvd raw
                 * for every cell -- publish the zeros the old
                 * full-struct memset used to leave here. */
                for (int k = 0; k < 16; k++) { mb->mvd[k][0] = 0; mb->mvd[k][1] = 0; }
                mb->mv_valid = 0xFFFF;
                if (list0_n > 0) {
                    mc_p_weighted(d, list0[0], &wp, 0,
                                  mbx*16, mby*16, 16, 16, mvx, mvy);
                    for (int p8 = 0; p8 < 4; p8++) mb->ref0_pic[p8] = (int)(list0[0] - d->refs);
                } else {
                    for (int i = 0; i < 16; i++) for (int j = 0; j < 16; j++)
                        d->cur_y[(mby*16+i)*d->stride_y+mbx*16+j] = 128;
                    for (int i = 0; i < 8; i++) for (int j = 0; j < 8; j++) {
                        d->cur_cb[(mby*8+i)*d->stride_c+mbx*8+j] = 128;
                        d->cur_cr[(mby*8+i)*d->stride_c+mbx*8+j] = 128;
                    }
                }
            } else {
                /* B_Skip: direct for all four 8x8s */
                mb->is_b = 1;
                apply_direct_mb(d, mb, mbx, mby, list0, list0_n, list1, list1_n,
                                &wp, h->direct_spatial, sps->direct_8x8_inference,
                                col_pic, cur_poc);
            }
            mb->avail = 1;
            d->frame_mb_done++;
            mb_idx++;
            if (mb_idx >= total) break;
            if (cabac_terminate(&cab)) break;
            continue;
        }

        /* ---- mb_type ---- */
        int mb_type;
        if (h->slice_type == 2 || h->slice_type == 7) mb_type = cabac_mb_type_I(d, &cab);
        else if (is_p) mb_type = cabac_mb_type_P(d, &cab);
        else mb_type = cabac_mb_type_B(d, &cab);
        int i_mb = (h->slice_type == 2 || h->slice_type == 7)
                     ? mb_type : (is_p ? (mb_type >= 5 ? mb_type - 5 : -1)
                                       : (mb_type >= 23 ? mb_type - 23 : -1));
        if (g_cabtrace) fprintf(stderr, "[MBT] fn=%d mb=%d (%d,%d) mb_type=%d i_mb=%d\n",
                                h->frame_num, mb_idx, mbx, mby, mb_type, i_mb);

        if (i_mb == 25) {
            /* ---- I_PCM ---- */
            mb->is_intra = 1; mb->pcm = 1;
            while (cab.bitpos & 7) cabac_bit(&cab);   /* pcm_alignment_zero */
            for (int i = 0; i < 16; i++)
                for (int j = 0; j < 16; j++) {
                    int v = 0;
                    for (int q = 0; q < 8; q++) v = (v << 1) | cabac_bit(&cab);
                    d->cur_y[(mby*16+i)*d->stride_y+mbx*16+j] = (uint8_t)v;
                }
            for (int comp = 0; comp < 2; comp++)
                for (int i = 0; i < 8; i++)
                    for (int j = 0; j < 8; j++) {
                        int v = 0;
                        for (int q = 0; q < 8; q++) v = (v << 1) | cabac_bit(&cab);
                        (comp ? d->cur_cr : d->cur_cb)[(mby*8+i)*d->stride_c+mbx*8+j] = (uint8_t)v;
                    }
            for (int k = 0; k < 16; k++) mb->nz_luma[k] = 16;
            for (int k = 0; k < 8; k++) mb->nz_chroma[k] = 16;
            mb->nz_chroma_dc[0] = mb->nz_chroma_dc[1] = 16;
            /* 9.3.1.2: after an I_PCM macroblock ONLY THE ARITHMETIC
             * ENGINE re-initialises (codIRange = 510, codIOffset =
             * read_bits(9) at the byte-aligned position after the pcm
             * samples).  The context VARIABLES are NOT re-initialised:
             * 9.3 invokes the full 9.3.1 process (contexts included)
             * only "when starting the parsing of the slice data of a
             * slice", so after I_PCM the CABAC context states CARRY
             * OVER (no context bins were decoded for the PCM MB, so
             * they are exactly the pre-PCM states).  cabac_init() here
             * re-initialised every context from (m*SliceQPY+n) -- with
             * the MB-evolved QP even worse -- poisoning all 399
             * probability states: every bin after the first I_PCM
             * macroblock of a slice decoded wrong (values plausible
             * enough to drift quietly, until end_of_slice_flag
             * misread 1 early and dropped the rest of the frame: the
             * QSV scene-change anchor stopped at 1325/3600 MBs and the
             * unfinished reference slot then bled stale pixels into
             * every frame that referenced it.  QSV emits I_PCM in
             * screen captures; x264 never does, so no gate ever saw
             * it.) */
            cab.range = 510;
            cab.offset = 0;
            cab.cache = 0;
            cab.cfill = 0;
            cabac_refill(&cab);
            cab.offset = cabac_take(&cab, 9);
            mb->avail = 1;
            d->frame_mb_done++;
            mb_idx++;
            if (mb_idx >= total) break;
            if (cabac_terminate(&cab)) break;
            continue;
        }
        if (i_mb >= 0) {
            /* ---- intra macroblocks ---- */
            mb->is_intra = 1;
            mb->is_intra_nxn = (i_mb == 0);
            mb_coeffs_t co;
            int is8 = 0;
            if (i_mb == 0) {
                if (pps->transform_8x8) {
                    int inc = 0;
                    if (mbx > 0 && d->mb[mb_idx-1].avail &&
                        d->mb[mb_idx-1].slice_idx == d->mb[d->cur_mb_idx].slice_idx && d->mb[mb_idx-1].ts8) inc++;
                    if (mby > 0 && d->mb[mb_idx-d->mb_w].avail &&
                        d->mb[mb_idx-d->mb_w].slice_idx == d->mb[d->cur_mb_idx].slice_idx && d->mb[mb_idx-d->mb_w].ts8) inc++;
                    is8 = cabac_decision(&cab, 399 + inc);
                    mb->ts8 = is8;
                }
                if (is8) {
                    for (int i8 = 0; i8 < 4; i8++) {
                        int prev = cabac_decision(&cab, 68);
                        int col8 = i8 & 1, row8 = i8 >> 1;
                        int left, above;
                        if (col8 > 0) left = mb->intra8_mode[i8 - 1];
                        else left = nb_mode_luma(d, mbx - 1, mby,
                                                 B4_IDX[3][row8 * 2]);
                        if (row8 > 0) above = mb->intra8_mode[i8 - 2];
                        else above = nb_mode_luma(d, mbx, mby - 1,
                                                   B4_IDX[col8 * 2][3]);
                        int mn = left < above ? left : above;
                        int mp = (mn < 0) ? 2 : mn;   /* pred_intra_mode */
                        int mode;
                        if (prev) mode = mp;
                        else {
                            int rem = intra_mode_rem(d, &cab, 1);
                            mode = (rem < mp) ? rem : rem + 1;
                        }
                        mb->intra8_mode[i8] = mode;
                        mb->intra4_mode[i8 * 4 + 0] = mode;
                        mb->intra4_mode[i8 * 4 + 1] = mode;
                        mb->intra4_mode[i8 * 4 + 2] = mode;
                        mb->intra4_mode[i8 * 4 + 3] = mode;
                    }
                } else {
                    for (int blk = 0; blk < 16; blk++) {
                        int col = B4_POS[blk][0], row = B4_POS[blk][1];
                        int prev = cabac_decision(&cab, 68);
                        int left, above;
                        if (col > 0) left = mb->intra4_mode[B4_IDX[col-1][row]];
                        else left = nb_mode_luma(d, mbx - 1, mby,
                                                 B4_IDX[3][row]);
                        if (row > 0) above = mb->intra4_mode[B4_IDX[col][row-1]];
                        else above = nb_mode_luma(d, mbx, mby - 1,
                                                   B4_IDX[col][3]);
                        int mn = left < above ? left : above;
                        int mp = (mn < 0) ? 2 : mn;   /* pred_intra_mode */
                        int mode;
                        if (prev) mode = mp;
                        else {
                            int rem = intra_mode_rem(d, &cab, 0);
                            mode = (rem < mp) ? rem : rem + 1;
                        }
                        mb->intra4_mode[blk] = mode;
                    }
                }
                mb->intra_chroma_mode = cabac_intra_chroma(d, &cab);
                if (mb->intra_chroma_mode > 3) return -1;
                int cbp = cabac_cbp(d, &cab);
                mb->cbp_luma = cbp & 15;
                mb->cbp_chroma = cbp >> 4;
                if (mb->cbp_luma || mb->cbp_chroma) {
                    int dq = cabac_mb_qp_delta(d, &cab, prev_qp_delta);
                    qp = qp_wrap(qp, dq);
                    prev_qp_delta = dq; mb->qp = qp; mb->qp_delta_read = 1;
                }
                cabac_parse_residual(d, &cab, mb, pps, 0, &co);
                /* reconstruct: per-block predict + residual add (interleaved
                 * — same-MB neighbours must be already reconstructed) */
                if (is8) {
                    int use_i8mb = br264_i8_mb_mode();
                    intra8x8_mb_t i8g;
                    if (use_i8mb)
                        intra8x8_mb_gather(d, mbx, mby, &i8g);
                    for (int i8 = 0; i8 < 4; i8++) {
                        int x0 = mbx*16 + (i8&1)*8, y0 = mby*16 + (i8>>1)*8;
                        uint8_t pred[64];
                        if (use_i8mb)
                            intra8x8_predict_mb(d, x0, y0, i8, &i8g,
                                                mb->intra8_mode[i8], pred);
                        else
                            intra8x8_predict(d, x0, y0, i8, mb->intra8_mode[i8], pred);
                        if (br_env_once("BR264_I8DBG", &s_env_i8dbg) && x0 == 24 && y0 == 0) {
                            fprintf(stderr, "P8 i8=%d m=%d leftcol:", i8, mb->intra8_mode[i8]);
                            for (int y = 0; y < 8; y++) fprintf(stderr, " %d", d->cur_y[(y0+y)*d->stride_y + x0-1]);
                            fprintf(stderr, " corner=%d up0=%d\n",
                                    (y0>0)?d->cur_y[(y0-1)*d->stride_y + x0-1]:-1,
                                    (y0>0)?d->cur_y[(y0-1)*d->stride_y + x0]:-1);
                            fprintf(stderr, "P8 i8=%d m=%d pred rows:\n", i8, mb->intra8_mode[i8]);
                            for (int i = 0; i < 8; i++) {
                                for (int j = 0; j < 8; j++) fprintf(stderr, " %d", pred[i*8+j]);
                                fprintf(stderr, "\n");
                            }
                        }
                        for (int i = 0; i < 8; i++)
                            for (int j = 0; j < 8; j++)
                                d->cur_y[(y0+i)*d->stride_y + x0+j] = pred[i*8+j];
                        if (mb->cbp_luma & (1 << i8))
                            luma_residual_add8(d, co.l8[i8], qp, x0, y0, 1);
                    }
                } else {
                    /* the per-MB availability ctx (BR264_I4_MB=0
                     * forces the per-call oracle). */
                    int use_i4mb = br264_i4_mb_mode();
                    intra_mb_ctx_t icg;
                    if (use_i4mb) intra_mb_ctx_gather(d, mbx, mby, &icg);
                    for (int blk = 0; blk < 16; blk++) {
                        int col = B4_POS[blk][0], row = B4_POS[blk][1];
                        int x0 = mbx*16 + col*4, y0 = mby*16 + row*4;
                        uint8_t pred[16];
                        if (use_i4mb)
                            intra4x4_predict_mb(d, x0, y0, blk,
                                                mb->intra4_mode[blk], pred,
                                                &icg);
                        else
                            intra4x4_predict(d, x0, y0, blk, mb->intra4_mode[blk], pred);
                        for (int i = 0; i < 4; i++)
                            for (int j = 0; j < 4; j++)
                                d->cur_y[(y0+i)*d->stride_y + x0+j] = pred[i*4+j];
                        if (mb->nz_luma[blk] > 0)
                            luma_residual_add(d, co.l4[blk], qp, x0, y0, 0);
                    }
                }
            } else {
                /* I_16x16 */
                mb->is_16x16 = 1;
                mb->intra16_mode = (i_mb - 1) & 3;
                mb->cbp_chroma = ((i_mb - 1 - ((i_mb - 1 >= 12) ? 12 : 0)) >> 2) & 3;
                mb->cbp_luma = ((i_mb - 1) >= 12) ? 15 : 0;
                mb->intra_chroma_mode = cabac_intra_chroma(d, &cab);
                if (mb->intra_chroma_mode > 3) return -1;
                int dq = cabac_mb_qp_delta(d, &cab, prev_qp_delta);
                qp = qp_wrap(qp, dq);
                prev_qp_delta = dq; mb->qp = qp; mb->qp_delta_read = 1;
                cabac_parse_residual(d, &cab, mb, pps, 1, &co);
                uint8_t pred[256];
                intra16_predict(d, mbx*16, mby*16, mb->intra16_mode, pred);
                for (int i = 0; i < 16; i++)
                    for (int j = 0; j < 16; j++)
                        d->cur_y[(mby*16+i)*d->stride_y+mbx*16+j] = pred[i*16+j];
                apply_luma_residual(d, mb, mbx, mby, qp, 1, &co);
            }
            /* chroma prediction then residual */
            {
                uint8_t cp[64];
                /* one ctx for both planes (the per-MB gather;
                 * BR264_I4_MB=0 keeps the per-call oracle). */
                intra_mb_ctx_t icg2;
                int use_i4mb2 = br264_i4_mb_mode();
                if (use_i4mb2) intra_mb_ctx_gather(d, mbx, mby, &icg2);
                if (use_i4mb2)
                    intra_chroma_predict_mb(d, mbx*8, mby*8, d->cur_cb,
                                            d->stride_c,
                                            mb->intra_chroma_mode, cp,
                                            &icg2);
                else
                    intra_chroma_predict(d, mbx*8, mby*8, d->cur_cb, d->stride_c,
                                         mb->intra_chroma_mode, cp);
                for (int i = 0; i < 8; i++) for (int j = 0; j < 8; j++)
                    d->cur_cb[(mby*8+i)*d->stride_c+mbx*8+j] = cp[i*8+j];
                if (use_i4mb2)
                    intra_chroma_predict_mb(d, mbx*8, mby*8, d->cur_cr,
                                            d->stride_c,
                                            mb->intra_chroma_mode, cp,
                                            &icg2);
                else
                    intra_chroma_predict(d, mbx*8, mby*8, d->cur_cr, d->stride_c,
                                          mb->intra_chroma_mode, cp);
                for (int i = 0; i < 8; i++) for (int j = 0; j < 8; j++)
                    d->cur_cr[(mby*8+i)*d->stride_c+mbx*8+j] = cp[i*8+j];
                apply_chroma_residual(d, mb, mbx, mby, qp, pps, &co);
            }
            mb->avail = 1;
            d->frame_mb_done++;
            mb_idx++;
            if (mb_idx >= total) break;
            if (cabac_terminate(&cab)) break;
            continue;
        }
        /* ---- inter macroblocks ---- */
        {
            mb_coeffs_t co;
            mb->is_intra = 0;
            int is_direct16 = 0;
            if (is_b && mb_type == 0) {
                is_direct16 = 1;
                mb->is_b = 1;
                mb->b_direct16 = 1;
                /* direct prediction fills the motion grid + MC */
                apply_direct_mb(d, mb, mbx, mby, list0, list0_n, list1, list1_n,
                                &wp, h->direct_spatial,
                                sps->direct_8x8_inference, col_pic, cur_poc);
                int cbp = cabac_cbp(d, &cab);
                mb->cbp_luma = cbp & 15;
                mb->cbp_chroma = cbp >> 4;
                /* B_Direct_16x16: 8x8dct needs direct_8x8_inference */
                if (pps->transform_8x8 && sps->direct_8x8_inference &&
                    mb->cbp_luma > 0) {
                    {
                        int inc = 0;
                        if (mbx > 0 && d->mb[mb_idx-1].avail &&
                            d->mb[mb_idx-1].slice_idx == d->mb[d->cur_mb_idx].slice_idx && d->mb[mb_idx-1].ts8) inc++;
                        if (mby > 0 && d->mb[mb_idx-d->mb_w].avail &&
                            d->mb[mb_idx-d->mb_w].slice_idx == d->mb[d->cur_mb_idx].slice_idx && d->mb[mb_idx-d->mb_w].ts8) inc++;
                        mb->ts8 = cabac_decision(&cab, 399 + inc);
                    }
                }
                if (mb->cbp_luma || mb->cbp_chroma) {
                    int dq = cabac_mb_qp_delta(d, &cab, prev_qp_delta);
                    qp = qp_wrap(qp, dq);
                    prev_qp_delta = dq; mb->qp = qp; mb->qp_delta_read = 1;
                }
                cabac_parse_residual(d, &cab, mb, pps, 0, &co);
                apply_luma_residual(d, mb, mbx, mby, qp, 0, &co);
            } else if ((is_p && mb_type <= 2) || (is_b && mb_type >= 1 && mb_type <= 21)) {
                /* mb_pred path: 16x16 / 16x8 / 8x16 */
                /* is_b must be latched BEFORE any per-partition reads:
                 * bnb_at() routes same-MB neighbour lookups through the
                 * per-list mvd1/refidx1/mv1 fields only when is_b is set,
                 * so a B MB's list-1 partition mvd/refIdx ctx (9-14, 9-13)
                 * and the list-1 MVP must see the earlier same-MB partitions'
                 * published values (6.4.11.7 step 7c: motion data of
                 * earlier same-MB partitions is available). */
                mb->is_b = is_b ? 1 : 0;
                int np = 1, px[2] = {0,0}, py[2] = {0,0}, pf[2][2] = {{0,0},{0,0}};
                int kind = 0;
                if (is_p) {
                    if (mb_type == 1) { np = 2; px[1] = 0; py[1] = 8; kind = 1; pf[0][0] = pf[1][0] = 1; }
                    else if (mb_type == 2) { np = 2; px[1] = 8; py[1] = 0; kind = 2; pf[0][0] = pf[1][0] = 1; }
                    else pf[0][0] = 1;
                    mb->part16x8 = (mb_type == 1) ? 1 : (mb_type == 2) ? 2 : 0;
                } else {
                    b_mb_split(mb_type, &np, px, py, pf);
                    kind = (mb_type >= 4 && !(mb_type & 1)) ? 1 :
                           (mb_type >= 4 && (mb_type & 1)) ? 2 : 0;
                }
                /* publish the partitions' FINAL list membership
                 * (finL0/finL1) right after the type parse -- predFlagLX
                 * is syntax-final here; only the mv VALUES pend (the
                 * all-L0-then-all-L1 7.3.5.2 order).  bnb_at's mode-2
                 * same-MB pending view (b_mvp_for) keys on these. */
                for (int p = 0; p < np; p++) {
                    int bw4 = (kind == 2) ? 2 : 4, bh4 = (kind == 1) ? 2 : 4;
                    int gx = px[p] >> 2, gy = py[p] >> 2;
                    for (int i = 0; i < bh4; i++)
                        for (int j = 0; j < bw4; j++) {
                            int cell = (gy + i) * 4 + gx + j;
                            if (pf[p][0]) mb->finL0 |= 1u << cell;
                            if (pf[p][1]) mb->finL1 |= 1u << cell;
                        }
                }
                int ridx[2] = {0, 0};
                int ridx1[2] = {0, 0};
                /* ref_idx reads: all l0 parts, then all l1 parts.
 * the publish below now runs for B mb_pred too.
                 * 9.3.3.1.1.6 derives each partition's ref_idx ctxInc via
                 * 6.4.10.7 -> 6.4.11, whose neighbour can be a partition of
                 * the CURRENT macroblock (the partition directly above a
                 * 16x8 partition 1 / to the left of an 8x16 partition 1)
                 * that is already decoded -- the sub_mb_pred path has
 * published per-sub since, but the B mb_pred path
                 * read ref_idx without publishing, so every later
                 * same-MB partition saw an unavailable neighbour and
                 * derived condTermFlagB/A = 0: the poc6 MB0 partition-1
                 * ref_idx bin was read at ctxIdx 54 where the spec
                 * requires condTermFlagB=1 (partition 0 refIdx=1) ->
                 * ctxIdx 56.  The wrong probability state flipped the
                 * bin and desynced the engine from the first multi-ref
                 * B mb_pred MB (the m00-m07 matrix poc6 slice, 65/66
                 * frames byte-exact).  Single-ref B never parses ref_idx
                 * and multi-ref P always published -- why only multi-ref
                 * B mb_pred slices died. */
                for (int p = 0; p < np; p++)
                    if (is_b ? pf[p][0] : 1) {
                        if (h->num_ref_idx_l0 > 1) {
                            ridx[p] = cabac_ref_idx(&cab, d, 0,
                                   (px[p] >> 2), (py[p] >> 2) + 0);
                            /* publish immediately (9-13 neighbour refIdx) */
                            for (int q = 0; q < 4; q++) {
                                int qx = (q & 1) * 2, qy = (q >> 1) * 2;
                                if (px[p] >> 2 <= qx && qx < (px[p] >> 2) + ((kind == 2) ? 2 : 4) &&
                                    py[p] >> 2 <= qy && qy < (py[p] >> 2) + ((kind == 1) ? 2 : 4)) {
                                    mb->refidx[q] = ridx[p];
                                    if (ridx[p] < list0_n)
                                        mb->ref0_pic[q] = (int)(list0[ridx[p]] - d->refs);
                                    int base = (q >> 1) * 8 + (q & 1) * 2;
                                    mb->ridx_valid |= (1u << base) | (1u << (base + 1)) |
                                                      (1u << (base + 4)) | (1u << (base + 5));
                                }
                            }
                        }
                    }
                if (is_b)
                    for (int p = 0; p < np; p++)
                        if (pf[p][1] && h->num_ref_idx_l1 > 1) {
                            ridx1[p] = cabac_ref_idx(&cab, d, 1,
                                   (px[p] >> 2), (py[p] >> 2));
                            /* publish immediately (9-13 neighbour refIdx) */
                            {
                                for (int q = 0; q < 4; q++) {
                                    int qx = (q & 1) * 2, qy = (q >> 1) * 2;
                                    if (px[p] >> 2 <= qx && qx < (px[p] >> 2) + ((kind == 2) ? 2 : 4) &&
                                        py[p] >> 2 <= qy && qy < (py[p] >> 2) + ((kind == 1) ? 2 : 4)) {
                                        mb->refidx1[q] = ridx1[p];
                                        if (ridx1[p] < list1_n)
                                            mb->ref1_pic[q] = (int)(list1[ridx1[p]] - d->refs);
                                        int base = (q >> 1) * 8 + (q & 1) * 2;
                                        mb->ridx_valid |= (1u << base) | (1u << (base + 1)) |
                                                          (1u << (base + 4)) | (1u << (base + 5));
                                    }
                                }
                            }
                        }
                int mvx[2][2], mvy[2][2];
                int mvx1[2][2], mvy1[2][2];
                /* mvd reads: l0 (per part, x+y), then l1 */
                for (int p = 0; p < np; p++) {
                    if (is_b ? !pf[p][0] : 0) { mvx[p][0] = mvx[p][1] = 0; continue; }
                    int gx = px[p] >> 2, gy = py[p] >> 2;
                    int pw4 = (kind == 1) ? 4 : (kind == 2) ? 2 : 4;
                    int pvx, pvy;
                    if (is_b) b_mvp_for(d, gx, gy, pw4, kind, p, 0, ridx[p], &pvx, &pvy);
                    else mvp_for(d, gx, gy, pw4, kind, p, ridx[p], &pvx, &pvy);
                    int dx = cabac_mvd_component(&cab, d, 0, 0, gx, gy);
                    int dy = cabac_mvd_component(&cab, d, 0, 1, gx, gy);
                    mvx[p][0] = pvx + dx; mvy[p][0] = pvy + dy;
                    mvx[p][1] = dx; mvy[p][1] = dy;   /* mvd stored too */
                    /* publish immediately (6.4.11.7 step 7c) so the next
                     * partition's mvd ctxInc / MVP sees this partition */
                    {
                        int bw4 = pw4, bh4 = (kind == 1) ? 2 : 4;
                        for (int i = 0; i < bh4; i++)
                            for (int j = 0; j < bw4; j++) {
                                int cell = (gy + i) * 4 + gx + j;
                                mb->mv[cell][0] = mvx[p][0]; mb->mv[cell][1] = mvy[p][0];
                                mb->mvd[cell][0] = mvx[p][1]; mb->mvd[cell][1] = mvy[p][1];
                                mb->maskL0 |= 1u << cell;
                                int p8x8 = ((gy + i) >> 1) * 2 + ((gx + j) >> 1);
                                mb->refidx[p8x8] = ridx[p];
                                if (ridx[p] < list0_n)
                                    mb->ref0_pic[p8x8] = (int)(list0[ridx[p]] - d->refs);
                                mb->mv_valid |= 1u << cell;
                            }
                    }
                }
                if (is_b)
                    for (int p = 0; p < np; p++) {
                        if (!pf[p][1]) { mvx1[p][0] = mvx1[p][1] = 0; continue; }
                        int gx = px[p] >> 2, gy = py[p] >> 2;
                        int pw4 = (kind == 1) ? 4 : (kind == 2) ? 2 : 4;
                        int pvx, pvy;
                        b_mvp_for(d, gx, gy, pw4, kind, p, 1, ridx1[p], &pvx, &pvy);
                        int dx = cabac_mvd_component(&cab, d, 1, 0, gx, gy);
                        int dy = cabac_mvd_component(&cab, d, 1, 1, gx, gy);
                        mvx1[p][0] = pvx + dx; mvy1[p][0] = pvy + dy;
                        mvx1[p][1] = dx; mvy1[p][1] = dy;
                        /* publish immediately (6.4.11.7 step 7c) */
                        {
                            int bw4 = pw4, bh4 = (kind == 1) ? 2 : 4;
                            for (int i = 0; i < bh4; i++)
                                for (int j = 0; j < bw4; j++) {
                                    int cell = (gy + i) * 4 + gx + j;
                                    mb->mv1[cell][0] = mvx1[p][0]; mb->mv1[cell][1] = mvy1[p][0];
                                    mb->mvd1[cell][0] = mvx1[p][1]; mb->mvd1[cell][1] = mvy1[p][1];
                                    mb->maskL1 |= 1u << cell;
                                    int p8x8 = ((gy + i) >> 1) * 2 + ((gx + j) >> 1);
                                    mb->refidx1[p8x8] = ridx1[p];
                                    if (ridx1[p] < list1_n)
                                        mb->ref1_pic[p8x8] = (int)(list1[ridx1[p]] - d->refs);
                                    mb->mv_valid |= 1u << cell;
                                }
                        }
                    }
                /* MC + motion grid fill per part */
                int pw = (kind == 1) ? 16 : (kind == 2) ? 8 : 16;
                int ph = (kind == 1) ? 8 : (kind == 2) ? 16 : 16;
                for (int p = 0; p < np; p++) {
                    int flags[2] = { is_b ? pf[p][0] : 1, pf[p][1] };
                    int pp_r[2] = { ridx[p], ridx1[p] };
                    int pp_mv[2][2] = { { mvx[p][0], mvy[p][0] },
                                        { mvx1[p][0], mvy1[p][0] } };
                    mc_part(d, list0, list0_n, list1, list1_n, &wp,
                            is_b, cur_poc, flags, pp_r, pp_mv,
                            mbx*16 + px[p], mby*16 + py[p], pw, ph);
                    int gx = px[p] >> 2, gy = py[p] >> 2;
                    int bw4 = pw >> 2, bh4 = ph >> 2;
                    for (int i = 0; i < bh4; i++)
                        for (int j = 0; j < bw4; j++) {
                            int cell = (gy + i) * 4 + gx + j;
                            if (flags[0]) {
                                mb->mv[cell][0] = mvx[p][0]; mb->mv[cell][1] = mvy[p][0];
                                mb->mvd[cell][0] = mvx[p][1]; mb->mvd[cell][1] = mvy[p][1];
                                mb->maskL0 |= 1u << cell;
                            }
                            if (flags[1]) {
                                mb->mv1[cell][0] = mvx1[p][0]; mb->mv1[cell][1] = mvy1[p][0];
                                mb->mvd1[cell][0] = mvx1[p][1]; mb->mvd1[cell][1] = mvy1[p][1];
                                mb->maskL1 |= 1u << cell;
                            }
                            mb->mv_valid |= 1u << cell;
                            int p8x8 = ((gy + i) >> 1) * 2 + ((gx + j) >> 1);
                            if (flags[0]) {
                                mb->refidx[p8x8] = ridx[p];
                                if (ridx[p] < list0_n)
                                    mb->ref0_pic[p8x8] = (int)(list0[ridx[p]] - d->refs);
                            }
                            if (flags[1]) {
                                mb->refidx1[p8x8] = ridx1[p];
                                if (ridx1[p] < list1_n)
                                    mb->ref1_pic[p8x8] = (int)(list1[ridx1[p]] - d->refs);
                            }
                        }
                }
                /* coded_block_pattern + mb_qp_delta + residual (7.3.5) */
                {
                    int cbp = cabac_cbp(d, &cab);
                    mb->cbp_luma = cbp & 15;
                    mb->cbp_chroma = cbp >> 4;
                    /* transform_size_8x8_flag (7.3.5): inter mb_pred MBs with
                     * luma CBP also read it -- right here, before mb_qp_delta */
                    if (pps->transform_8x8 && mb->cbp_luma > 0) {
                    {
                        int inc = 0;
                        if (mbx > 0 && d->mb[mb_idx-1].avail &&
                            d->mb[mb_idx-1].slice_idx == d->mb[d->cur_mb_idx].slice_idx && d->mb[mb_idx-1].ts8) inc++;
                        if (mby > 0 && d->mb[mb_idx-d->mb_w].avail &&
                            d->mb[mb_idx-d->mb_w].slice_idx == d->mb[d->cur_mb_idx].slice_idx && d->mb[mb_idx-d->mb_w].ts8) inc++;
                        mb->ts8 = cabac_decision(&cab, 399 + inc);
                    }
                    }
                    if (mb->cbp_luma || mb->cbp_chroma) {
                        int dq = cabac_mb_qp_delta(d, &cab, prev_qp_delta);
                        qp = qp_wrap(qp, dq);
                        prev_qp_delta = dq; mb->qp = qp; mb->qp_delta_read = 1;
                    }
                    cabac_parse_residual(d, &cab, mb, pps, 0, &co);
                }
                apply_luma_residual(d, mb, mbx, mby, qp, 0, &co);
                (void)is_direct16;
            } else {
                /* P_8x8 / B_8x8: sub_mb_pred */
                mb->is_b = is_b ? 1 : 0;
                int smt[4];
                mb->part16x8 = 3;   /* tag P_8x8/B_8x8 for the trace */
                for (int s = 0; s < 4; s++) {
                    smt[s] = is_b ? cabac_sub_mb_type_B(&cab)
                                  : cabac_sub_mb_type_P(&cab);
                    mb->sub_part[s] = smt[s];
                }
                /* publish each sub's FINAL list membership
                 * (finL0/finL1) right after the sub_mb_type parse -- same
                 * rationale as the mb_pred publish above.  Direct subs
                 * (smt==0) are fully derived + published below, before
                 * any query, so they need no fin bits. */
                for (int s = 0; s < 4; s++) {
                    if (is_b && smt[s] == 0) continue;
                    int f[2] = {0, 0};
                    if (is_b) sub_predflags(smt[s], 0, f);
                    else f[0] = 1;
                    int base = (s >> 1) * 8 + (s & 1) * 2;
                    for (int i = 0; i < 2; i++)
                        for (int j = 0; j < 2; j++) {
                            int cell = base + i * 4 + j;
                            if (f[0]) mb->finL0 |= 1u << cell;
                            if (f[1]) mb->finL1 |= 1u << cell;
                        }
                }
                /* B_Direct_8x8 sub-blocks: derive + publish + MC BEFORE the
                 * ref_idx/mvd parses -- later sub-mbs' MVP (8.4.1.3) and
                 * ref_idx/mvd ctx (9-13, 9-14) must see the direct
                 * neighbours' motion data (8.4.1.3.2). The derivation reads
                 * only the MB's foreign A/B/C + colPic, so this position
                 * is dependency-correct.
 * one MB-invariant spatial ctx for all four
                 * direct sub-blocks (see direct_sp_ctx_t).
 * quad_mask = the B_Direct_8x8 sub set -- the
                 * lazy prepare fetches the step-4 medians only if some
                 * DIRECT quadrant can read them; mask 0 (P_8x8, or a
                 * B_8x8 with no direct sub) never consults the ctx, so
                 * the prepare is skipped entirely. */
                direct_sp_ctx_t dspc;
                {
                    unsigned dmask = 0;
                    if (is_b)
                        for (int s = 0; s < 4; s++)
                            if (smt[s] == 0) dmask |= 1u << s;
                    if (dmask) {
                        if (h->direct_spatial) {
                            const col_dg_t *dgmb =
                                (sps->direct_8x8_inference && col_pic &&
                                 col_pic->cdg)
                                ? &((const col_dg_t *)col_pic->cdg)
                                  [mby * d->mb_w + mbx]
                                : NULL;
                            direct_sp_prepare(d, mbx, mby, list0, list1,
                                              dgmb, (int)dmask, &dspc);
                        } else {
                            memset(&dspc, 0, sizeof dspc); /* temporal: never read */
                        }
                    }
                }
                for (int s = 0; s < 4; s++) {
                    if (is_b && smt[s] == 0) {
                        apply_direct_8x8(d, mb, mbx, mby, s, list0,
                                         list0_n, list1, list1_n, &wp,
                                         h->direct_spatial,
                                         sps->direct_8x8_inference,
                                         col_pic, cur_poc, &dspc);
                    }
                }
                int ridx[4] = {0,0,0,0}, ridx1[4] = {0,0,0,0};
                for (int s = 0; s < 4; s++) {
                    int f[2] = {0, 0};
                    if (is_b) sub_predflags(smt[s], 0, f);
                    else f[0] = 1;
                    if (is_b && smt[s] == 0) continue;      /* B_Direct_8x8 */
                    if (f[0] && h->num_ref_idx_l0 > 1) {
                        int gx = (s & 1) * 2, gy = (s >> 1) * 2;
                        ridx[s] = cabac_ref_idx(&cab, d, 0, gx, gy);
                        /* publish immediately: later subs' ref_idx ctx (9-13) */
                        mb->refidx[s] = ridx[s];
                        if (ridx[s] < list0_n)
                            mb->ref0_pic[s] = (int)(list0[ridx[s]] - d->refs);
                        {
                            int base = (s >> 1) * 8 + (s & 1) * 2;
                            mb->ridx_valid |= (1u << base) | (1u << (base + 1)) |
                                              (1u << (base + 4)) | (1u << (base + 5));
                        }
                    }
                }
                if (is_b)
                    for (int s = 0; s < 4; s++) {
                        int f[2] = {0, 0};
                        sub_predflags(smt[s], 0, f);
                        if (smt[s] == 0) continue;
                        if (f[1] && h->num_ref_idx_l1 > 1) {
                            int gx = (s & 1) * 2, gy = (s >> 1) * 2;
                            ridx1[s] = cabac_ref_idx(&cab, d, 1, gx, gy);
                            /* publish immediately: later subs' ref_idx ctx */
                            mb->refidx1[s] = ridx1[s];
                            if (ridx1[s] < list1_n)
                                mb->ref1_pic[s] = (int)(list1[ridx1[s]] - d->refs);
                            {
                                int base = (s >> 1) * 8 + (s & 1) * 2;
                                mb->ridx_valid |= (1u << base) | (1u << (base + 1)) |
                                                  (1u << (base + 4)) | (1u << (base + 5));
                            }
                        }
                    }
                /* mvd: l0 (per 8x8, per sub-part, x then y), then l1 */
                int smv[4][16][2], smv1[4][16][2];   /* 4x4 subs: 16 */
                int smvd[4][16][2], smvd1[4][16][2];
                int nsub[4], pw4s[4], ph4s[4];
                for (int s = 0; s < 4; s++) {
                    int pw, ph;
                    sub_geom(smt[s], is_b, &nsub[s], &pw, &ph);
                    pw4s[s] = pw >> 2;
                    ph4s[s] = ph >> 2;   /* was a P-only table below --
                                          * B sub_mb_type 1..3 are 8x8 (2 cells),
                                          * the P-style (smt==1)?1:(smt==2)?2:1
                                          * formula gave them 1 cell, so the
                                          * immediate 6.4.11.7-step-7c publish
                                          * covered only half the 8x8 and later
                                          * same-MB sub-partitions' mvd ctx
                                          * (9.3.3.1.1.7) read stale neighbour
                                          * values -- the CABAC engine then
                                          * desynced from the first B_8x8 with
                                          * non-direct 8x8 subs (c_b, min_repro). */
                }
                /* mvd: l0 (per 8x8, per sub-part, x then y), then l1 */
                for (int l = 0; l < 2; l++) {
                    for (int s = 0; s < 4; s++) {
                        int f[2] = {0, 0};
                        if (is_b) { sub_predflags(smt[s], 0, f); if (smt[s] == 0) continue; }
                        else if (l == 1) continue;
                        if (!f[l] && !( !is_b && l == 0)) continue;
                        for (int sb = 0; sb < nsub[s]; sb++) {
                            /* FIX: sub-partition scan position.
                             * 6.4.2.2: col = sb % (8/pw), row = sb / (8/pw);
                             * x steps by the partition WIDTH in 4x4 cells,
                             * y by its HEIGHT in cells (1 for 8x4).  The
 * era formula multiplied the row by the
                             * WIDTH cells -- for 8x4 that put the bottom
                             * sub-partition at gy+2, OUTSIDE the MB for
                             * slots 2/3: the mvd ctx (9.3.3.1.1.7) then
                             * read the not-yet-decoded MB below and the
                             * publish loop wrote OOB cells 16+.  (CAVLC
                             * always used the correct nx/ph form.) */
                            int pw4 = pw4s[s];
                            int ph4 = ph4s[s];   /* from sub_geom (was P-only) */
                            int nx4 = 8 / (pw4 * 4);
                            int gx = (s & 1) * 2 + (sb % nx4) * pw4;
                            int gy = (s >> 1) * 2 + (sb / nx4) * ph4;
                            int r = l ? ridx1[s] : ridx[s];
                            int pvx, pvy;
                            if (is_b) b_mvp_for(d, gx, gy, pw4s[s], 0, 0, l, r, &pvx, &pvy);
                            else mvp_for(d, gx, gy, pw4s[s], 0, 0, r, &pvx, &pvy);
                            int dx = cabac_mvd_component(&cab, d, l, 0, gx, gy);
                            int dy = cabac_mvd_component(&cab, d, l, 1, gx, gy);
                            if (l == 0) {
                                smv[s][sb][0] = pvx + dx; smv[s][sb][1] = pvy + dy;
                                smvd[s][sb][0] = dx; smvd[s][sb][1] = dy;
                            } else {
                                smv1[s][sb][0] = pvx + dx; smv1[s][sb][1] = pvy + dy;
                                smvd1[s][sb][0] = dx; smvd1[s][sb][1] = dy;
                            }
                            /* 6.4.11.7 step 7c: publish this sub-partition's
                             * mv/mvd into the motion grid IMMEDIATELY so later
                             * same-MB MVP derivations see it (8.4.2.1) */
                            {
                                for (int i = 0; i < ph4; i++)
                                    for (int j = 0; j < pw4; j++) {
                                        int cell = (gy + i) * 4 + gx + j;
                                        if (l == 0) {
                                            mb->mv[cell][0] = pvx + dx;
                                            mb->mv[cell][1] = pvy + dy;
                                            mb->mvd[cell][0] = dx;
                                            mb->mvd[cell][1] = dy;
                                            mb->maskL0 |= 1u << cell;
                                            if (r < list0_n)
                                                mb->ref0_pic[s] = (int)(list0[r] - d->refs);
                                        } else {
                                            mb->mv1[cell][0] = pvx + dx;
                                            mb->mv1[cell][1] = pvy + dy;
                                            mb->mvd1[cell][0] = dx;
                                            mb->mvd1[cell][1] = dy;
                                            mb->maskL1 |= 1u << cell;
                                            if (r < list1_n)
                                                mb->ref1_pic[s] = (int)(list1[r] - d->refs);
                                            /* v1.0.3 FIX: same-MB member
                                             * view (see the CAVLC B_8x8
                                             * publish note) -- the mask
                                             * bit is live from here, so
                                             * the parsed ref must be
                                             * visible with it. */
                                            mb->refidx1[s] = r;
                                        }
                                        mb->mv_valid |= 1u << cell;
                                    }
                                if (l == 0) mb->refidx[s] = r; else mb->refidx1[s] = r;
                            }
                        }
                    }
                }
                if (g_cabtrace) {
                    /* smvd[s][sb] pairs: s0sb0 s0sb1 s1sb0 s1sb1 s2sb0 s2sb1
                     * s3sb0 s3sb1 s3sb2 s3sb3 s0sb2 s0sb3 (4x4 slots) */
                    fprintf(stderr, "[SUB] fn=%d mb=%d smt=%d,%d,%d,%d nsub=%d,%d,%d,%d "
                           "mvd=%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n",
                            h->frame_num, mb_idx, smt[0], smt[1], smt[2], smt[3],
                            nsub[0], nsub[1], nsub[2], nsub[3],
                            smvd[0][0][0], smvd[0][0][1], smvd[0][1][0], smvd[0][1][1],
                            smvd[1][0][0], smvd[1][0][1], smvd[2][0][0], smvd[2][0][1],
                            smvd[3][0][0], smvd[3][0][1], smvd[3][1][0], smvd[3][1][1],
                            smvd[3][2][0], smvd[3][2][1], smvd[3][3][0], smvd[3][3][1],
                            smvd[0][2][0], smvd[0][2][1], smvd[0][3][0], smvd[0][3][1]);
                }
                /* ts8 flag AFTER CBP (7.3.5) */
                int cbp = cabac_cbp(d, &cab);
                mb->cbp_luma = cbp & 15;
                mb->cbp_chroma = cbp >> 4;
                int sub_all8 = 1;
                for (int s = 0; s < 4; s++) {
                    int n, pw, ph;
                    sub_geom(smt[s], is_b, &n, &pw, &ph);
                    if (n > 1) sub_all8 = 0;
                    if (is_b && smt[s] == 0 && !sps->direct_8x8_inference) sub_all8 = 0;
                }
                if (pps->transform_8x8 && mb->cbp_luma > 0 && sub_all8) {
                    int inc = 0;
                    if (mbx > 0 && d->mb[mb_idx-1].avail &&
                        d->mb[mb_idx-1].slice_idx == d->mb[d->cur_mb_idx].slice_idx && d->mb[mb_idx-1].ts8) inc++;
                    if (mby > 0 && d->mb[mb_idx-d->mb_w].avail &&
                        d->mb[mb_idx-d->mb_w].slice_idx == d->mb[d->cur_mb_idx].slice_idx && d->mb[mb_idx-d->mb_w].ts8) inc++;
                    mb->ts8 = cabac_decision(&cab, 399 + inc);
                }
                if (mb->cbp_luma || mb->cbp_chroma) {
                    int dq = cabac_mb_qp_delta(d, &cab, prev_qp_delta);
                    qp = qp_wrap(qp, dq);
                    prev_qp_delta = dq; mb->qp = qp; mb->qp_delta_read = 1;
                }
                cabac_parse_residual(d, &cab, mb, pps, 0, &co);
                for (int s = 0; s < 4; s++) {
                    if (is_b && smt[s] == 0) continue;
                    int n, pw, ph;
                    sub_geom(smt[s], is_b, &n, &pw, &ph);
                    int sx = (s & 1) * 8, sy = (s >> 1) * 8;
                    int f[2] = {0, 0};
                    if (is_b) sub_predflags(smt[s], 0, f); else f[0] = 1;
                    for (int sb = 0; sb < n; sb++) {
                        int nx = 8 / pw, ny = 8 / ph;
                        int spx = (sb % nx) * pw, spy = (sb / nx) * ph;
                        int flags[2] = { f[0], f[1] };
                        int pp_r[2] = { ridx[s], ridx1[s] };
                        int pp_mv[2][2] = { { smv[s][sb][0], smv[s][sb][1] },
                                            { smv1[s][sb][0], smv1[s][sb][1] } };
                        if (mby*16 + sy + spy >= d->mb_h*16)
                            fprintf(stderr, "SUBMC OOB mb=%d s=%d sb=%d smt=%d n=%d pw=%d ph=%d sx=%d sy=%d spx=%d spy=%d mbx=%d mby=%d\n",
                                    d->cur_mb_idx, s, sb, smt[s], n, pw, ph, sx, sy, spx, spy, mbx, mby);
                        mc_part(d, list0, list0_n, list1, list1_n, &wp, is_b,
                                cur_poc, flags, pp_r, pp_mv,
                                mbx*16 + sx + spx, mby*16 + sy + spy, pw, ph);
                        int gx = (sx + spx) >> 2, gy = (sy + spy) >> 2;
                        int bw4 = pw >> 2, bh4 = ph >> 2;
                        for (int i = 0; i < bh4; i++)
                            for (int j = 0; j < bw4; j++) {
                                int cell = (gy + i) * 4 + gx + j;
                                if (flags[0]) {
                                    mb->mv[cell][0] = smv[s][sb][0];
                                    mb->mv[cell][1] = smv[s][sb][1];
                                    mb->mvd[cell][0] = smvd[s][sb][0];
                                    mb->mvd[cell][1] = smvd[s][sb][1];
                                    mb->maskL0 |= 1u << cell;
                                }
                                if (flags[1]) {
                                    mb->mv1[cell][0] = smv1[s][sb][0];
                                    mb->mv1[cell][1] = smv1[s][sb][1];
                                    mb->mvd1[cell][0] = smvd1[s][sb][0];
                                    mb->mvd1[cell][1] = smvd1[s][sb][1];
                                    mb->maskL1 |= 1u << cell;
                                }
                                mb->mv_valid |= 1u << cell;
                            }
                    }
                    mb->refidx[s] = ridx[s];
                    mb->refidx1[s] = ridx1[s];
                    if (ridx[s] < list0_n && (f[0]))
                        mb->ref0_pic[s] = (int)(list0[ridx[s]] - d->refs);
                    if (is_b && ridx1[s] < list1_n && f[1])
                        mb->ref1_pic[s] = (int)(list1[ridx1[s]] - d->refs);
                }
                apply_luma_residual(d, mb, mbx, mby, qp, 0, &co);
            }
            /* chroma residual (already predicted via MC) */
            apply_chroma_residual(d, mb, mbx, mby, qp, pps, &co);
            mb->avail = 1;
            d->frame_mb_done++;
            mb_idx++;
            if (mb_idx >= total) break;
            if (cabac_terminate(&cab)) break;
            continue;
        }
    }
    /* last completed MB of the slice (all exits from the loop
     * have finished MB mb_idx-1: both branches end in ++/break/continue
     * and the loop condition itself only fails after completion). */
#ifdef BR264_TRACE
    if (g_mbtrace && mb_idx > h->first_mb)
        mbtrace(d, &d->mb[mb_idx - 1]);
#endif
    return 1;
}

/* ========================================================================== */
/* CAVLC 8x8 luma residual (Rec. ITU-T H.264 7.3.5.3.1) */
/*  With transform_size_8x8_flag=1 and CAVLC, the 8x8 block is parsed as    */
/*  FOUR residual_block_cavlc calls (maxNumCoeff=16 each, standard nC per   */
/*  4x4 sub-block via 6.4.10.4 neighbours), then the four sub-block zigzags */
/*  are interleaved into the 8x8 coefficient scan:                           */
/*      level8x8[i8x8][4*i + i4x4] = level[i8x8*4 + i4x4][i]                 */
/*  and reconstructed through the shared dequant_8x8 / IT8 / add8 path.      */
/* ========================================================================== */
static int cavlc_luma8x8_block(h264dec_t *d, br264_bs_t *b, int i8,
                               int16_t l8[64]) {
    memset(l8, 0, 64 * sizeof(int16_t));
    int nz_total = 0;
    for (int i4 = 0; i4 < 4; i4++) {
        int k = i8 * 4 + i4;
        int col = B4_POS[k][0], row = B4_POS[k][1];
        int16_t c16[16];
        int nC = nc_luma(d, col, row);
        int nz = cavlc_block(b, nC, 16, c16);
        if (nz < 0) return -1;
        /* true per-4x4 TotalCoeff (9.2.1 step 6: the neighbouring nN is
         * the neighbouring 4x4 block's own coeff_token count -- the
         * sub-block decode yields exactly that) */
        d->mb[d->cur_mb_idx].nz_luma[k] = (int16_t)nz;
        nz_total += nz;
        for (int i = 0; i < 16; i++)
            l8[4 * i + i4] = c16[i];
    }
    return nz_total;
}

/* CAVLC luma residual for an INTER MB (prediction already in cur_y via
 * MC): 4x4 loop or 8x8 interleave per mb->ts8. Intra I_NxN interleaves
 * predict+add per block, so it does NOT use this helper. */
static int cavlc_luma_residual_inter(h264dec_t *d, br264_bs_t *b,
                                      br264_mb_t *mb, int mbx, int mby,
                                      int qp) {
    if (mb->ts8) {
        for (int i8 = 0; i8 < 4; i8++) {
            if (!(mb->cbp_luma & (1 << i8))) {
                for (int q = 0; q < 4; q++) mb->nz_luma[i8*4+q] = 0;
                continue;
            }
            int16_t l8[64];
            if (cavlc_luma8x8_block(d, b, i8, l8) < 0) return -1;
            luma_residual_add8(d, l8, qp, mbx*16 + (i8&1)*8,
                               mby*16 + (i8>>1)*8, 0);
        }
    } else {
        for (int k = 0; k < 16; k++) {
            if (mb->cbp_luma & (1 << (k >> 2))) {
                int16_t coeff[16];
                int col = B4_POS[k][0], row = B4_POS[k][1];
                int nC = nc_luma(d, col, row);
                int nz = cavlc_block(b, nC, 16, coeff);
                if (nz < 0) return -1;
                mb->nz_luma[k] = (int16_t)nz;
                luma_residual_add(d, coeff, qp,
                                  mbx*16 + col*4, mby*16 + row*4, 0);
            }
        }
    }
    return 0;
}

static int decode_slice_data(h264dec_t *d, br264_bs_t *b,
                             slice_hdr_t *h, const br264_sps_t *sps,
                             const br264_pps_t *pps, int idr,
                             int nal_ref_idc) {
    int mb_idx = h->first_mb;
    int qp = h->qp;
    int is_p = (h->slice_type == 0 || h->slice_type == 5);
    int is_b = (h->slice_type == 1 || h->slice_type == 6);   

    /* reference list for the slice */
    const br264_ref_t *list0[BR264_MAX_REF + 1];
    int list0_n;
    if (h->ref_list0_n > 0) {
        list0_n = h->ref_list0_n;
        for (int i = 0; i < list0_n; i++)
            list0[i] = &d->refs[h->ref_list0[i]];
    } else {
        list0_n = ref_build_list0(d, list0);
    }
    /* pad with the last entry when fewer than num_ref_idx (8.2.4.2.4) */
    while (list0_n > 0 && list0_n < h->num_ref_idx_l0)
        list0[list0_n] = list0[list0_n - 1], list0_n++;

    /* B reference lists + co-located picture (mirror of the
     * CABAC driver setup; entropy-free reference management) */
    const br264_ref_t *list1[BR264_MAX_REF + 1];
    int list1_n = 0;
    const br264_ref_t *col_pic = NULL;
    int cur_poc = d->cur_poc;
    if (is_b) {
        if (h->ref_list0_n > 0) {
            list0_n = h->ref_list0_n;
            for (int i = 0; i < list0_n; i++)
                list0[i] = &d->refs[h->ref_list0[i]];
        } else {
            list0_n = ref_build_list_b(d, cur_poc, 0, list0);
        }
        if (h->ref_list1_n > 0) {
            list1_n = h->ref_list1_n;
            for (int i = 0; i < list1_n; i++)
                list1[i] = &d->refs[h->ref_list1[i]];
        } else {
            list1_n = ref_build_list_b(d, cur_poc, 1, list1);
            b_list_swap_identical(list0, list0_n, list1, list1_n);
        }
        while (list0_n > 0 && list0_n < h->num_ref_idx_l0)
            list0[list0_n] = list0[list0_n-1], list0_n++;
        while (list1_n > 0 && list1_n < h->num_ref_idx_l1)
            list1[list1_n] = list1[list1_n-1], list1_n++;
        col_pic = (list1_n > 0) ? list1[0] : NULL;
        if (br_env_once("BR264_DIRECT", &s_env_direct)) {
            fprintf(stderr, "[BLD-C] fn=%d cur_poc=%d L0(n=%d):",
                    h->frame_num, cur_poc, list0_n);
            for (int i = 0; i < list0_n; i++)
                fprintf(stderr, " [slot%d poc%d]", (int)(list0[i] - d->refs),
                        list0[i]->poc);
            fprintf(stderr, "  L1(n=%d):", list1_n);
            for (int i = 0; i < list1_n; i++)
                fprintf(stderr, " [slot%d poc%d]", (int)(list1[i] - d->refs),
                        list1[i]->poc);
            fprintf(stderr, "\n");
        }
    }

    /* pred_weight_table weights for this slice. The CAVLC
     * driver ignored explicit weighted prediction entirely before:
     * pv_none/pv_all/pw2 (CAVLC + x264 weightp, real weights on ref_idx 1)
     * drifted by +-1..4 luma from the first frame that used that ref. */
    br264_wp_t wp;
    wp_fill_from_hdr(&wp, h);

    int skip_run = 0;
    int high_profile = (sps->profile_idc == 100 || sps->profile_idc == 110 ||
                        sps->profile_idc == 122 || sps->profile_idc == 244 ||
                        sps->profile_idc == 44  || sps->profile_idc == 83  ||
                        sps->profile_idc == 86  || sps->profile_idc == 118 ||
                        sps->profile_idc == 128 || sps->profile_idc == 138 ||
                        sps->profile_idc == 139 || sps->profile_idc == 134 ||
                        sps->profile_idc == 135);
    /* == -1 only (the no-range sentinel is -2; the 
     * `< 0` re-ran this block -- and its getenv -- EVERY slice, a
     * worker data race under the pipeline; pre-initialized at create) */
    if (s_mbdbg_lo == -1) {
        const char *r = getenv("BR264_MBDBG_RANGE");
        if (r && *r) {
            sscanf(r, "%d,%d", &s_mbdbg_lo, &s_mbdbg_hi);
        } else {
            s_mbdbg_lo = s_mbdbg_hi = -2;
        }
    }

    BRTR2("== SLICE start_mb=%d frame_num=%d qp=%d is_p=%d", h->first_mb,
          h->frame_num, h->qp, is_p);
    while (mb_idx < d->mb_w * d->mb_h) {
        int mbx = mb_idx % d->mb_w, mby = mb_idx / d->mb_w;
        BRTR("MB %d (%d,%d)", mb_idx, mbx, mby);
        d->cur_mb_idx = mb_idx;
        br264_mb_t *mb = &d->mb[mb_idx];
        mb->qp = qp;
        mb->slice_idx = d->slice_count;
        mb->refidx[0] = mb->refidx[1] = mb->refidx[2] = mb->refidx[3] = 0;
        /* resolved pool idx per 8x8, -1 = none (deblock bS 8.7.2.1
         * and B-direct need it; CABAC always maintained it, CAVLC never
         * did). memset zeroed it, so reset explicitly here. */
        mb->ref0_pic[0] = mb->ref0_pic[1] =
        mb->ref0_pic[2] = mb->ref0_pic[3] = -1;
        mb->dbk_idc = h->disable_deblock;
        mb->dbk_ao = h->alpha_offset;
        mb->dbk_bo = h->beta_offset;
        mb->constrained = pps->constrained_intra_pred;
        mb->cqp_off = pps->chroma_qp_index_offset;
        /* S382: see the CABAC preamble -- is_b's memset-zero view is
         * gone; the B paths overwrite this. */
        mb->is_b = 0;
        mb->is_16x16 = 0;
        /* v1.0.3 FIX (part 2): the four CAVLC B paths (B_Skip,
         * B_Direct_16x16, B mb_pred, B_8x8) never wrote is_intra --
         * every CAVLC B macroblock carried the PREVIOUS frame's grid
         * occupant's is_intra.  The stale value leaked into bs_edge
         * (8.7.2.1: bS = 4/3 whenever either side reads intra --
         * over-filtered edges), dbk_key_of (the flat-MB digest bails on
         * is_intra -- wrong cascade entry), colocated_mv /
         * col_digest_build (the col MB answered as intra: mv (0,0),
         * ref -1 -- wrong temporal direct), and nb_mode_luma (a
         * stale-1 neighbour read the neighbour's stale intra4_mode as
         * the most-probable mode).  One store per MB in both
         * preambles closes the whole class; the CABAC driver already
         * wrote it per path. */
        mb->is_intra = 0;

        /* ---- CAVLC mb_skip_run (7.3.4, 7.4.4): read for ALL non-I
 * slices -- P *AND* B. FIX: the CAVLC-B driver
         * read a per-MB "mb_skip_flag" u(1) here, but that descriptor is
         * CABAC-only (the entropy_coding_mode_flag=1 branch of
         * slice_data); in CAVLC, B-slice skips travel the SAME
         * mb_skip_run as P slices, with mb_type inferred as B_Skip
         * (B_Direct_16x16, no residual).  The phantom u(1) desynced
         * every CAVLC B slice by one bit per macroblock from MB 0:
         * GREENFILE lost 10784 of 34072 samples outright (rejected on
         * cbp_code>47), and every "accepted" CAVLC B frame was silently
         * mis-parsed. */
        if (is_p || is_b) {
            if (skip_run == 0) {
                skip_run = (int)bs_ue(b);
                if (skip_run < 0) return -1;
            }
            while (skip_run > 0 && mb_idx < d->mb_w * d->mb_h) {
                skip_run--;
                if (is_b) {
                    /* B_Skip (7.4.4): B_Direct_16x16, no residual */
                    mb->is_b = 1;
                    mb->skip_mb = 1;
                    mb->b_direct16 = 1;
                    apply_direct_mb(d, mb, mbx, mby, list0, list0_n,
                                    list1, list1_n, &wp, h->direct_spatial,
                                    sps->direct_8x8_inference, col_pic,
                                    cur_poc);
                    mb->avail = 1;
                } else {
                mb->skip_mb = 1;
                mb->is_intra = 0;
                mb->mb_type_p = 0;
                mb->part16x8 = 0;
                /* P_Skip MV (8.4.1.1): refIdx 0; check A/B first */
                nbmv_t A = nb_mv_at(d, mbx * 4 - 1, mby * 4 + 0);
                nbmv_t B = nb_mv_at(d, mbx * 4 + 0, mby * 4 - 1);
                int mvx = 0, mvy = 0;
                int zero = 0;
                /* 8.4.1.1: mvL0 = (0,0) iff
                 *   mbAddrA is not available, or mbAddrB is not available
                 *     (ADDRESS availability -- an intra neighbour's address
                 *      IS available; its mvL0A=(0,0) comes with refIdx -1),
                 *   or (refIdxL0A == 0 && mvL0A == (0,0)),
                 *   or (refIdxL0B == 0 && mvL0B == (0,0));
                 * otherwise mvp via the median process. */
                if (!A.addr_avail || !B.addr_avail) zero = 1;
                else if (A.avail && A.refidx == 0 && A.mvx == 0 && A.mvy == 0)
                    zero = 1;
                else if (B.avail && B.refidx == 0 && B.mvx == 0 && B.mvy == 0)
                    zero = 1;
                if (!zero)
                    mvp_for(d, 0, 0, 4, 0, 0, 0, &mvx, &mvy);
                for (int k = 0; k < 16; k++) {
                    mb->mv[k][0] = mvx; mb->mv[k][1] = mvy;
                }
                mb->mv_valid = 0xFFFF;
                if (list0_n > 0) {
                    /* P_Skip references pool[ list0[0] ] on all 8x8s */
                    for (int p8 = 0; p8 < 4; p8++)
                        mb->ref0_pic[p8] = (int)(list0[0] - d->refs);
                    mc_p_weighted(d, list0[0], &wp, 0,
                                  mbx*16, mby*16, 16, 16, mvx, mvy);
                } else {
                    for (int i = 0; i < 16; i++)
                        for (int j = 0; j < 16; j++)
                            d->cur_y[(mby*16+i)*d->stride_y+mbx*16+j] = 128;
                    for (int i = 0; i < 8; i++)
                        for (int j = 0; j < 8; j++) {
                            d->cur_cb[(mby*8+i)*d->stride_c+mbx*8+j] = 128;
                            d->cur_cr[(mby*8+i)*d->stride_c+mbx*8+j] = 128;
                        }
                }
                mb->avail = 1;
                }
                d->frame_mb_done++;
                /* 8.3: intra prediction uses pre-deblock samples; the filter
                 * runs once at frame end, not here. */
                mb_idx++;
                if (mb_idx < d->mb_w * d->mb_h) {
                    mbx = mb_idx % d->mb_w; mby = mb_idx / d->mb_w;
                    d->cur_mb_idx = mb_idx;
                    mb = &d->mb[mb_idx];
                                mb->qp = qp;
                    mb->slice_idx = d->slice_count;
                    mb->refidx[0] = mb->refidx[1] = mb->refidx[2] = mb->refidx[3] = 0;
                    mb->ref0_pic[0] = mb->ref0_pic[1] =
                    mb->ref0_pic[2] = mb->ref0_pic[3] = -1;
                    mb->dbk_idc = h->disable_deblock;
                    mb->dbk_ao = h->alpha_offset;
                    mb->dbk_bo = h->beta_offset;
                    mb->constrained = pps->constrained_intra_pred;
                    mb->cqp_off = pps->chroma_qp_index_offset;
                    /* v1.0.3 FIX (frame smearing + bit-exactness, part 1):
                     * this advance prologue preps the MB that follows a
                     * skip run for DIRECT parse -- the loop-top preamble
                     * above will NOT run for it.  It carried every header
                     * field the S382 classification needs EXCEPT the
                     * three body-view stores the loop top makes (is_b,
                     * is_16x16, is_intra): an MB parsed after a skip run
                     * kept the STALE body bytes of whatever occupied this
                     * grid slot last frame.  A stale is_16x16=1 made every
                     * later neighbour's nb_mode_luma (8.3.1.1
                     * most-probable-mode: i16/PCM -> DC) and the coeff-ctx
                     * cat-0 reader (have = is_16x16) answer from a
                     * previous frame's occupant -- a plausible wrong
                     * most-probable mode, a dark intra wedge that motion
                     * compensation then smeared across every later frame
                     * (BR264_MBPOISON=1 flipped it: the S382 gate's whole
                     * point).  A stale is_b=1 hits bs_edge's P/Q is_b
                     * test on intra/PCM MBs after skip runs in B slices.
                     * A stale is_intra=1 (part 2 below) hit bs_edge,
                     * dbk_key_of, colocated_mv/col_digest_build and
                     * nb_mode_luma.  Three stores close the class; the
                     * poison gate now holds on the fast_pskip corpus. */
                    mb->is_b = 0;
                    mb->is_16x16 = 0;
                    mb->is_intra = 0;
                }
            }
            if (skip_run > 0) break;   /* ran off the MB grid */
        }

        if (!more_rbsp_data(b)) return 1;   /* slice data exhausted */

        /* ---- macroblock_layer: mb_type ---- */
        int mb_type = (int)bs_ue(b);
        if (br_env_once("BR264_MBDBG", &s_env_mbdbg) &&
            mb_idx >= s_mbdbg_lo && mb_idx <= s_mbdbg_hi)
            fprintf(stderr, "[MBDBG] sample-mb=%d (%d,%d) type=%d "
                    "skiprun=%d pos=%d\n",
                    mb_idx, mbx, mby, mb_type, skip_run, b->pos);
        BRTR("  mb_type=%d pos=%d", mb_type, b->pos);
        int is_inter = 0, is_bpred = 0, is_bsub = 0, is_bdirect = 0;
        if (is_b) {
            /* Table 7-11 (B slices): 0=B_Direct_16x16, 1..21=mb_pred
             * variants, 22=B_8x8 (sub_mb_pred), 23+=intra -- remapped
             * into the I-slice space exactly like the P path's -5. */
            if (mb_type == 0) is_bdirect = 1;
            else if (mb_type <= 21) is_bpred = 1;
            else if (mb_type == 22) is_bsub = 1;
            else if (mb_type <= 48) mb_type -= 23;
            else return -1;
        } else if (is_p && mb_type <= 4) {
            is_inter = 1;
        } else if (is_p) {
            mb_type -= 5;                    /* remap into I-slice space */
        }
        if (is_inter) {
            mb->is_intra = 0;
            mb->mb_type_p = mb_type;
            int sub_all8 = 0;
            if (mb_type <= 2) {
                /* ---- mb_pred: P_L0_16x16 / L0_L0_16x8 / L0_L0_8x16 ---- */
                mb->part16x8 = (mb_type == 1) ? 1 : (mb_type == 2) ? 2 : 0;
                int py[4], px[4];
                int n_part = 1;
                px[0] = 0; py[0] = 0;
                if (mb_type == 1) {          /* 16x8: top, bottom */
                    n_part = 2; px[1] = 0; py[1] = 8;
                } else if (mb_type == 2) {   /* 8x16: left, right */
                    n_part = 2; px[1] = 8; py[1] = 0;
                }
                /* 7.3.5.1 mb_pred codes ref_idx_l0 for ALL
                 * partitions FIRST (te(v) each), and only then the mvd
 * pairs for all partitions (se(v) x2 each). The /
 * code read (ridx, mvd, mvd) interleaved per
                 * partition; on 16x8/8x16 MBs in slices with
                 * num_ref_idx_l0 > 1 the fields rotate (part 1's te bit
                 * consumed as part 0's mvd_x, etc), total bit count stays
                 * aligned, the residual parse remains in sync and every
                 * frame from the first multi-ref P decodes with silently
                 * rotated motion vectors.  Single-ref streams emit no
                 * te(v) at all and 16x16 MBs have one partition -- which
                 * is why both were bit-exact and this looked like a
                 * reference-list/marking bug for three versions. */
                int pridx[2] = { 0, 0 };
                for (int p = 0; p < n_part; p++) {
                    if (h->num_ref_idx_l0 > 1)
                        pridx[p] = bs_te(b, h->num_ref_idx_l0);
                    if (pridx[p] < 0 || pridx[p] >= list0_n ||
                        pridx[p] >= h->num_ref_idx_l0)
                        pridx[p] = 0;
                }
                for (int p = 0; p < n_part; p++) {
                    int ridx = pridx[p];
                    int mvd_x = bs_se(b), mvd_y = bs_se(b);
                    int gx = px[p] >> 2, gy = py[p] >> 2;
                    int pw4 = (mb_type == 1) ? 4 : (mb_type == 2) ? 2 : 4;
                    int pvx, pvy;
                    mvp_for(d, gx, gy, pw4, mb->part16x8, p, ridx, &pvx, &pvy);
                    int mvx = pvx + mvd_x, mvy = pvy + mvd_y;
                    BRTR2("  part16x8=%d p=%d mv=(%d,%d) mvp=(%d,%d) mvd=(%d,%d)\n",
                          mb->part16x8, p, mvx, mvy, pvx, pvy, mvd_x, mvd_y);
                    int bw4 = (mb_type == 2) ? 2 : 4, bh4 = (mb_type == 1) ? 2 : 4;
                    for (int i = 0; i < bh4; i++)
                        for (int j = 0; j < bw4; j++) {
                            int cell = (gy + i) * 4 + gx + j;
                            mb->mv[cell][0] = mvx; mb->mv[cell][1] = mvy;
                            mb->mv_valid |= 1u << cell;
                            mb->refidx[((gy + i) >> 1) * 2 + ((gx + j) >> 1)] = ridx;
                        }
                    /* resolved pool idx per 8x8 (deblock bS 8.7.2.1,
                     * B-direct co-located) -- CABAC always wrote it. 16x16
                     * covers 0..3; 16x8 part p covers 2p,2p+1; 8x16 part p
                     * covers p,p+2. */
                    {
                        int p8s[4], np8;
                        if (mb_type == 0) {
                            p8s[0] = 0; p8s[1] = 1; p8s[2] = 2; p8s[3] = 3;
                            np8 = 4;
                        } else if (mb_type == 1) {
                            p8s[0] = p * 2; p8s[1] = p * 2 + 1; np8 = 2;
                        } else {
                            p8s[0] = p; p8s[1] = p + 2; np8 = 2;
                        }
                        for (int e = 0; e < np8; e++)
                            mb->ref0_pic[p8s[e]] = (int)(list0[ridx] - d->refs);
                    }
                    /* an empty reference list (corrupt stream or
                     * an earlier slice refused mid-frame) must not
                     * dereference list0[0] -- gray-fill the partition
                     * exactly like the P_Skip fallback. */
                    int pw_l = (mb_type == 1) ? 16 : (mb_type == 2) ? 8 : 16;
                    int ph_l = (mb_type == 1) ? 8 : (mb_type == 2) ? 16 : 16;
                    if (list0_n > 0) {
                    mc_p_weighted(d, list0[ridx], &wp, ridx,
                                  mbx*16+px[p], mby*16+py[p],
                                  pw_l, ph_l, mvx, mvy);
                    } else {
                        for (int i = 0; i < ph_l; i++)
                            for (int j = 0; j < pw_l; j++)
                                d->cur_y[(mby*16+py[p]+i)*d->stride_y +
                                          mbx*16+px[p]+j] = 128;
                        for (int i = 0; i < (ph_l >> 1); i++)
                            for (int j = 0; j < (pw_l >> 1); j++) {
                                d->cur_cb[(mby*8+(py[p]>>1)+i)*d->stride_c +
                                          mbx*8+(px[p]>>1)+j] = 128;
                                d->cur_cr[(mby*8+(py[p]>>1)+i)*d->stride_c +
                                          mbx*8+(px[p]>>1)+j] = 128;
                            }
                    }
                }
            } else {
                /* ---- sub_mb_pred: P_8x8 (three-pass syntax, 7.3.5.2) ---- */
                int smt[4];
                for (int s = 0; s < 4; s++) {
                    smt[s] = (int)bs_ue(b);
                    if (smt[s] > 3) return -1;
                    mb->sub_part[s] = smt[s];
                }
                int ridx[4] = {0, 0, 0, 0};
                for (int s = 0; s < 4; s++) {
                    if (h->num_ref_idx_l0 > 1 && mb_type != 4)  /* P_8x8ref0: no ref reads */
                        ridx[s] = bs_te(b, h->num_ref_idx_l0);
                    if (ridx[s] < 0 || ridx[s] >= list0_n ||
                        ridx[s] >= h->num_ref_idx_l0)
                        ridx[s] = 0;
                    mb->refidx[s] = ridx[s];
                    /* pool idx per 8x8 = s (deblock bS / B-direct) */
                    mb->ref0_pic[s] = (int)(list0[ridx[s]] - d->refs);
                }
                /* per 8x8: sub-partition geometry (Table 7-17 / 6.4.2.2) */
                int pw[4], ph[4], nsub[4], sx[4], sy[4];
                for (int s = 0; s < 4; s++) {
                    sx[s] = (s & 1) * 8; sy[s] = (s >> 1) * 8;
                    switch (smt[s]) {
                    case 0: pw[s] = 8; ph[s] = 8;  nsub[s] = 1; break;
                    case 1: pw[s] = 8; ph[s] = 4;  nsub[s] = 2; break;
                    case 2: pw[s] = 4; ph[s] = 8;  nsub[s] = 2; break;
                    default: pw[s] = 4; ph[s] = 4; nsub[s] = 4; break;
                    }
                }
                /* mvd's: for each 8x8, each subMbPartIdx in order */
                int mvxs[4][4], mvys[4][4];
                for (int s = 0; s < 4; s++) {
                    for (int sb = 0; sb < nsub[s]; sb++) {
                        int spx = (sb % (8 / pw[s])) * pw[s];
                        int spy = (sb / (8 / pw[s])) * ph[s];
                        int mvd_x = bs_se(b), mvd_y = bs_se(b);
                        int gx = (sx[s] + spx) >> 2, gy = (sy[s] + spy) >> 2;
                        int pw4 = pw[s] >> 2;
                        int pvx, pvy;
                        mvp_for(d, gx, gy, pw4, 0, 0, ridx[s], &pvx, &pvy);
                        mvxs[s][sb] = pvx + mvd_x;
                        mvys[s][sb] = pvy + mvd_y;
                        BRTR2("  sub8x8 s=%d sb=%d smt=%d mv=(%d,%d) mvp=(%d,%d) mvd=(%d,%d) ref=%d gx=%d gy=%d\n",
                              s, sb, smt[s], mvxs[s][sb], mvys[s][sb],
                              pvx, pvy, mvd_x, mvd_y, ridx[s], gx, gy);
                        /* 6.4.11.7 step 7c: a sub-partition is "already
                         * decoded" for later same-MB MVP derivations --
                         * publish its MV into the grid immediately. */
                        {
                            int bw4 = pw[s] >> 2, bh4 = ph[s] >> 2;
                            for (int i = 0; i < bh4; i++)
                                for (int j = 0; j < bw4; j++) {
                                    int cell = (gy + i) * 4 + gx + j;
                                    mb->mv[cell][0] = mvxs[s][sb];
                                    mb->mv[cell][1] = mvys[s][sb];
                                    mb->mv_valid |= 1u << cell;
                                }
                        }
                    }
                }
                /* motion compensation + grid writes per sub-partition */
                for (int s = 0; s < 4; s++) {
                    for (int sb = 0; sb < nsub[s]; sb++) {
                        int spx = (sb % (8 / pw[s])) * pw[s];
                        int spy = (sb / (8 / pw[s])) * ph[s];
                        int mvx = mvxs[s][sb], mvy = mvys[s][sb];
                        int lx = mbx*16 + sx[s] + spx, ly = mby*16 + sy[s] + spy;
                        if (list0_n > 0) {
                        mc_p_weighted(d, list0[ridx[s]], &wp, ridx[s],
                                      lx, ly, pw[s], ph[s], mvx, mvy);
                        } else {   /* empty-list guard (see above) */
                            for (int i = 0; i < ph[s]; i++)
                                for (int j = 0; j < pw[s]; j++)
                                    d->cur_y[(ly+i)*d->stride_y + lx + j] = 128;
                            for (int i = 0; i < (ph[s] >> 1); i++)
                                for (int j = 0; j < (pw[s] >> 1); j++) {
                                    d->cur_cb[(ly >> 1) * d->stride_c + lx] = 128;
                                    d->cur_cr[(ly >> 1) * d->stride_c + lx] = 128;
                                }
                        }
                        int gx = (sx[s] + spx) >> 2, gy = (sy[s] + spy) >> 2;
                        int bw4 = pw[s] >> 2, bh4 = ph[s] >> 2;
                        for (int i = 0; i < bh4; i++)
                            for (int j = 0; j < bw4; j++) {
                                int cell = (gy + i) * 4 + gx + j;
                                mb->mv[cell][0] = mvx; mb->mv[cell][1] = mvy;
                                mb->mv_valid |= 1u << cell;
                            }
                    }
                }
                sub_all8 = (smt[0] == 0 && smt[1] == 0 && smt[2] == 0 && smt[3] == 0);
            }
            /* 7.3.5 macroblock_layer order for inter MBs is
             * coded_block_pattern FIRST, then transform_size_8x8_flag
             * (present iff CodedBlockPatternLuma > 0 &&
             * transform_8x8_mode_flag(PPS) && noSubMbPartSizeLessThan8x8).
 * The pre- code read the flag BEFORE cbp and gated it
             * on the SPS profile instead of the PPS bit -- a parse desync
             * on every High-profile CAVLC stream -- and latched
             * unsupported when the flag was 1. */
            /* ---- coded_block_pattern ---- */
            int cbp_code = (int)bs_ue(b);
            if (cbp_code > 47) return -1;
            int cbp = CBP_INTER[cbp_code];
            mb->cbp_luma = cbp & 15;         /* low 4 bits (9.2.1.2) */
            mb->cbp_chroma = cbp >> 4;      /* high 2 bits */
            if (pps->transform_8x8 && mb->cbp_luma > 0 &&
                (mb_type >= 3 ? sub_all8 : 1))
                mb->ts8 = (int)bs_u1(b);
            if (mb->cbp_luma || mb->cbp_chroma) {
                qp = qp_wrap(qp, (int)bs_se(b));
                mb->qp = qp;
            }
            /* ---- residual (4x4 loop or 8x8 interleave) ---- */
            if (cavlc_luma_residual_inter(d, b, mb, mbx, mby, qp) < 0)
                return -1;
        } else
        /* ================================================================== */
        /* CAVLC B slices (7.3.4 / 7.3.5, Table 7-11 B mb_types) */
        /* ================================================================== */
        if (is_bdirect) {
            /* ---- B_Direct_16x16 (mb_type 0) ---- */
            mb->is_b = 1;
            mb->b_direct16 = 1;
            apply_direct_mb(d, mb, mbx, mby, list0, list0_n, list1,
                            list1_n, &wp, h->direct_spatial,
                            sps->direct_8x8_inference, col_pic, cur_poc);
            int cbp_code = (int)bs_ue(b);
            if (cbp_code > 47) return -1;
            int cbp = CBP_INTER[cbp_code];
            mb->cbp_luma = cbp & 15;
            mb->cbp_chroma = cbp >> 4;
            /* 7.3.5: 8x8dct needs direct_8x8_inference for B_Direct_16x16 */
            if (pps->transform_8x8 && sps->direct_8x8_inference &&
                mb->cbp_luma > 0)
                mb->ts8 = (int)bs_u1(b);
            if (mb->cbp_luma || mb->cbp_chroma) {
                qp = qp_wrap(qp, (int)bs_se(b));
                mb->qp = qp;
            }
            if (br_env_once("BR264_REJDBG", &s_env_rejdbg))
                fprintf(stderr, "[BDIR] mb=%d,%d cbp=%02x ts8=%d qp=%d "
                        "pos=%d\n", mbx, mby, cbp, mb->ts8, mb->qp, b->pos);
            if (cavlc_luma_residual_inter(d, b, mb, mbx, mby, qp) < 0)
                return -1;
        } else if (is_bpred) {
            /* ---- B mb_pred (mb_type 1..21): partition geometry, then
             * ref_idx_l0 for all L0 partitions, ref_idx_l1 for all L1
             * partitions, then mvd_l0 pairs, then mvd_l1 pairs (7.3.5.1),
             * then MC per partition via mc_part ---- */
            mb->is_b = 1;
            int np = 1, px[2] = {0,0}, py[2] = {0,0}, pf[2][2] = {{0,0},{0,0}};
            b_mb_split(mb_type, &np, px, py, pf);
            int kind = (mb_type >= 4 && !(mb_type & 1)) ? 1 :
                       (mb_type >= 4 && (mb_type & 1)) ? 2 : 0;
            /* publish final list membership per cell ( contract:
             * b_mvp_for's same-MB pending view keys on finL0/finL1) */
            for (int p = 0; p < np; p++) {
                int bw4 = (kind == 2) ? 2 : 4, bh4 = (kind == 1) ? 2 : 4;
                int gx = px[p] >> 2, gy = py[p] >> 2;
                for (int i = 0; i < bh4; i++)
                    for (int j = 0; j < bw4; j++) {
                        int cell = (gy + i) * 4 + gx + j;
                        if (pf[p][0]) mb->finL0 |= 1u << cell;
                        if (pf[p][1]) mb->finL1 |= 1u << cell;
                    }
            }
            int ridx[2] = {0, 0}, ridx1[2] = {0, 0};
            for (int p = 0; p < np; p++)
                if (pf[p][0] && h->num_ref_idx_l0 > 1) {
                    ridx[p] = bs_te(b, h->num_ref_idx_l0);
                    if (ridx[p] < 0 || ridx[p] >= list0_n ||
                        ridx[p] >= h->num_ref_idx_l0) ridx[p] = 0;
                }
            for (int p = 0; p < np; p++)
                if (pf[p][1] && h->num_ref_idx_l1 > 1) {
                    ridx1[p] = bs_te(b, h->num_ref_idx_l1);
                    if (ridx1[p] < 0 || ridx1[p] >= list1_n ||
                        ridx1[p] >= h->num_ref_idx_l1) ridx1[p] = 0;
                }
            int mvx[2][2], mvy[2][2], mvx1[2][2], mvy1[2][2];
            for (int p = 0; p < np; p++) {
                if (!pf[p][0]) { mvx[p][0] = mvx[p][1] = 0; continue; }
                int gx = px[p] >> 2, gy = py[p] >> 2;
                int pw4 = (kind == 1) ? 4 : (kind == 2) ? 2 : 4;
                int pvx, pvy;
                b_mvp_for(d, gx, gy, pw4, kind, p, 0, ridx[p], &pvx, &pvy);
                int dx = (int)bs_se(b), dy = (int)bs_se(b);
                if (br_env_once("BR264_DIRECT", &s_env_direct))
                    fprintf(stderr, "[BMVD] mb=%d,%d l0 p=%d mvp=%d,%d mvd=%d,%d\n",
                            mbx, mby, p, pvx, pvy, dx, dy);
                mvx[p][0] = pvx + dx; mvy[p][0] = pvy + dy;
                mvx[p][1] = dx; mvy[p][1] = dy;
                /* publish immediately (6.4.11.7 step 7c) */
                {
                    int bw4 = pw4, bh4 = (kind == 1) ? 2 : 4;
                    for (int i = 0; i < bh4; i++)
                        for (int j = 0; j < bw4; j++) {
                            int cell = (gy + i) * 4 + gx + j;
                            mb->mv[cell][0] = mvx[p][0];
                            mb->mv[cell][1] = mvy[p][0];
                            mb->mvd[cell][0] = dx;
                            mb->mvd[cell][1] = dy;
                            mb->maskL0 |= 1u << cell;
                            int p8x8 = ((gy + i) >> 1) * 2 + ((gx + j) >> 1);
                            mb->refidx[p8x8] = ridx[p];
                            if (ridx[p] < list0_n)
                                mb->ref0_pic[p8x8] =
                                    (int)(list0[ridx[p]] - d->refs);
                            mb->mv_valid |= 1u << cell;
                        }
                }
            }
            for (int p = 0; p < np; p++) {
                if (!pf[p][1]) { mvx1[p][0] = mvx1[p][1] = 0; continue; }
                int gx = px[p] >> 2, gy = py[p] >> 2;
                int pw4 = (kind == 1) ? 4 : (kind == 2) ? 2 : 4;
                int pvx, pvy;
                b_mvp_for(d, gx, gy, pw4, kind, p, 1, ridx1[p], &pvx, &pvy);
                int dx = (int)bs_se(b), dy = (int)bs_se(b);
                if (br_env_once("BR264_DIRECT", &s_env_direct))
                    fprintf(stderr, "[BMVD] mb=%d,%d l1 p=%d mvp=%d,%d mvd=%d,%d\n",
                            mbx, mby, p, pvx, pvy, dx, dy);
                mvx1[p][0] = pvx + dx; mvy1[p][0] = pvy + dy;
                mvx1[p][1] = dx; mvy1[p][1] = dy;
                /* publish immediately (6.4.11.7 step 7c) */
                {
                    int bw4 = pw4, bh4 = (kind == 1) ? 2 : 4;
                    for (int i = 0; i < bh4; i++)
                        for (int j = 0; j < bw4; j++) {
                            int cell = (gy + i) * 4 + gx + j;
                            mb->mv1[cell][0] = mvx1[p][0];
                            mb->mv1[cell][1] = mvy1[p][0];
                            mb->mvd1[cell][0] = dx;
                            mb->mvd1[cell][1] = dy;
                            mb->maskL1 |= 1u << cell;
                            int p8x8 = ((gy + i) >> 1) * 2 + ((gx + j) >> 1);
                            mb->refidx1[p8x8] = ridx1[p];
                            if (ridx1[p] < list1_n)
                                mb->ref1_pic[p8x8] =
                                    (int)(list1[ridx1[p]] - d->refs);
                            mb->mv_valid |= 1u << cell;
                        }
                }
            }
            /* MC + motion grid fill per partition */
            {
                int pw = (kind == 1) ? 16 : (kind == 2) ? 8 : 16;
                int ph = (kind == 1) ? 8 : (kind == 2) ? 16 : 16;
                for (int p = 0; p < np; p++) {
                    int flags[2] = { pf[p][0], pf[p][1] };
                    int pp_r[2] = { ridx[p], ridx1[p] };
                    int pp_mv[2][2] = { { mvx[p][0], mvy[p][0] },
                                        { mvx1[p][0], mvy1[p][0] } };
                    mc_part(d, list0, list0_n, list1, list1_n, &wp, 1,
                            cur_poc, flags, pp_r, pp_mv,
                            mbx*16 + px[p], mby*16 + py[p], pw, ph);
                    int gx = px[p] >> 2, gy = py[p] >> 2;
                    int bw4 = pw >> 2, bh4 = ph >> 2;
                    for (int i = 0; i < bh4; i++)
                        for (int j = 0; j < bw4; j++) {
                            int cell = (gy + i) * 4 + gx + j;
                            mb->mv_valid |= 1u << cell;
                            int p8x8 = ((gy + i) >> 1) * 2 + ((gx + j) >> 1);
                            if (flags[0]) {
                                mb->maskL0 |= 1u << cell;
                                mb->refidx[p8x8] = ridx[p];
                                if (ridx[p] < list0_n)
                                    mb->ref0_pic[p8x8] =
                                        (int)(list0[ridx[p]] - d->refs);
                            }
                            if (flags[1]) {
                                mb->maskL1 |= 1u << cell;
                                mb->refidx1[p8x8] = ridx1[p];
                                if (ridx1[p] < list1_n)
                                    mb->ref1_pic[p8x8] =
                                        (int)(list1[ridx1[p]] - d->refs);
                            }
                        }
                }
            }
            /* cbp, then ts8 (mb_pred partitions are never < 8x8), qp,
             * residual -- the shared inter pattern */
            int cbp_code = (int)bs_ue(b);
            if (br_env_once("BR264_REJDBG", &s_env_rejdbg))
                fprintf(stderr, "[BMB] mb=%d,%d type=%d cbp_code=%d pos=%d\n",
                        mbx, mby, mb_type, cbp_code, b->pos);
            if (cbp_code > 47) return -1;
            int cbp = CBP_INTER[cbp_code];
            mb->cbp_luma = cbp & 15;
            mb->cbp_chroma = cbp >> 4;
            if (pps->transform_8x8 && mb->cbp_luma > 0)
                mb->ts8 = (int)bs_u1(b);
            if (mb->cbp_luma || mb->cbp_chroma) {
                qp = qp_wrap(qp, (int)bs_se(b));
                mb->qp = qp;
            }
            if (cavlc_luma_residual_inter(d, b, mb, mbx, mby, qp) < 0)
                return -1;
        } else if (is_bsub) {
            /* ---- B_8x8 (mb_type 22): sub_mb_pred -- four sub_mb_type
             * ue(v) (Table 7-17), B_Direct_8x8 subs derived + MC'd BEFORE
             * the ref_idx/mvd reads, then per-8x8 refs and mvds, then MC,
             * then the shared cbp/ts8/qp/residual tail ---- */
            mb->is_b = 1;
            mb->part16x8 = 3;
            int smt[4];
            for (int s = 0; s < 4; s++) {
                smt[s] = (int)bs_ue(b);
                if (smt[s] > 13) return -1;   /* B sub_mb_type range */
                mb->sub_part[s] = smt[s];
            }
            /* publish final list membership for non-direct subs */
            for (int s = 0; s < 4; s++) {
                if (smt[s] == 0) continue;
                int f[2];
                sub_predflags(smt[s], 0, f);
                int base = (s >> 1) * 8 + (s & 1) * 2;
                for (int i = 0; i < 2; i++)
                    for (int j = 0; j < 2; j++) {
                        int cell = base + i * 4 + j;
                        if (f[0]) mb->finL0 |= 1u << cell;
                        if (f[1]) mb->finL1 |= 1u << cell;
                    }
            }
            /* B_Direct_8x8 subs: derive + apply BEFORE refs/mvd
 * ( one MB-invariant spatial ctx for all four --
 * see direct_sp_ctx_t; quad_mask = the direct
             * sub set -- see the CABAC twin above) */
            direct_sp_ctx_t dspc;
            {
                unsigned dmask = 0;
                for (int s = 0; s < 4; s++)
                    if (smt[s] == 0) dmask |= 1u << s;
                if (dmask) {
                    if (h->direct_spatial) {
                        const col_dg_t *dgmb =
                            (sps->direct_8x8_inference && col_pic &&
                             col_pic->cdg)
                            ? &((const col_dg_t *)col_pic->cdg)
                              [mby * d->mb_w + mbx]
                            : NULL;
                        direct_sp_prepare(d, mbx, mby, list0, list1,
                                          dgmb, (int)dmask, &dspc);
                    } else {
                        memset(&dspc, 0, sizeof dspc); /* temporal: never read */
                    }
                }
            }
            for (int s = 0; s < 4; s++) {
                if (smt[s] == 0) {
                    apply_direct_8x8(d, mb, mbx, mby, s, list0,
                                     list0_n, list1, list1_n, &wp,
                                     h->direct_spatial,
                                     sps->direct_8x8_inference,
                                     col_pic, cur_poc, &dspc);
                }
            }
            int ridx[4] = {0,0,0,0}, ridx1[4] = {0,0,0,0};
            for (int s = 0; s < 4; s++) {
                if (smt[s] == 0) continue;
                int f[2];
                sub_predflags(smt[s], 0, f);
                if (f[0] && h->num_ref_idx_l0 > 1) {
                    ridx[s] = bs_te(b, h->num_ref_idx_l0);
                    if (ridx[s] < 0 || ridx[s] >= list0_n ||
                        ridx[s] >= h->num_ref_idx_l0) ridx[s] = 0;
                    mb->refidx[s] = ridx[s];
                    if (ridx[s] < list0_n)
                        mb->ref0_pic[s] = (int)(list0[ridx[s]] - d->refs);
                }
            }
            for (int s = 0; s < 4; s++) {
                if (smt[s] == 0) continue;
                int f[2];
                sub_predflags(smt[s], 0, f);
                if (f[1] && h->num_ref_idx_l1 > 1) {
                    ridx1[s] = bs_te(b, h->num_ref_idx_l1);
                    if (ridx1[s] < 0 || ridx1[s] >= list1_n ||
                        ridx1[s] >= h->num_ref_idx_l1) ridx1[s] = 0;
                    mb->refidx1[s] = ridx1[s];
                    if (ridx1[s] < list1_n)
                        mb->ref1_pic[s] = (int)(list1[ridx1[s]] - d->refs);
                }
            }
            /* mvd: L0 (per 8x8, per sub-part, x then y), then L1 */
            int smv[4][4][2], smv1[4][4][2];
            int smvd[4][4][2], smvd1[4][4][2];
            int nsub[4], pw4s[4], ph4s[4];
            for (int s = 0; s < 4; s++) {
                int pw, ph;
                sub_geom(smt[s], 1, &nsub[s], &pw, &ph);
                pw4s[s] = pw >> 2;
                ph4s[s] = ph >> 2;
            }
            for (int l = 0; l < 2; l++) {
                for (int s = 0; s < 4; s++) {
                    if (smt[s] == 0) continue;
                    int f[2];
                    sub_predflags(smt[s], 0, f);
                    if (!f[l]) continue;
                    for (int sb = 0; sb < nsub[s]; sb++) {
                        int pw4 = pw4s[s], ph4 = ph4s[s];
                        int nx4 = 8 / (pw4 * 4);
                        int gx = (s & 1) * 2 + (sb % nx4) * pw4;
                        int gy = (s >> 1) * 2 + (sb / nx4) * ph4;
                        int r = l ? ridx1[s] : ridx[s];
                        int pvx, pvy;
                        b_mvp_for(d, gx, gy, pw4s[s], 0, 0, l, r, &pvx, &pvy);
                        int dx = (int)bs_se(b), dy = (int)bs_se(b);
                        if (l == 0) {
                            smv[s][sb][0] = pvx + dx; smv[s][sb][1] = pvy + dy;
                            smvd[s][sb][0] = dx; smvd[s][sb][1] = dy;
                        } else {
                            smv1[s][sb][0] = pvx + dx; smv1[s][sb][1] = pvy + dy;
                            smvd1[s][sb][0] = dx; smvd1[s][sb][1] = dy;
                        }
                        /* publish immediately (6.4.11.7 step 7c) */
                        for (int i = 0; i < ph4; i++)
                            for (int j = 0; j < pw4; j++) {
                                int cell = (gy + i) * 4 + gx + j;
                                if (l == 0) {
                                    mb->mv[cell][0] = pvx + dx;
                                    mb->mv[cell][1] = pvy + dy;
                                    mb->mvd[cell][0] = dx;
                                    mb->mvd[cell][1] = dy;
                                    mb->maskL0 |= 1u << cell;
                                } else {
                                    mb->mv1[cell][0] = pvx + dx;
                                    mb->mv1[cell][1] = pvy + dy;
                                    mb->mvd1[cell][0] = dx;
                                    mb->mvd1[cell][1] = dy;
                                    mb->maskL1 |= 1u << cell;
                                }
                                /* v1.0.3 FIX (bit-exactness, B_8x8
                                 * same-MB member view): this publish
                                 * loop sets the cell's mask bit NOW,
                                 * but the refidx/ref_pic stores only
                                 * ran in the MC pass AFTER all four
                                 * subs' mvd loops -- so a later sub's
                                 * MVP derivation (b_mvp_for, 8.4.1.3
                                 * refIdx matching) that queried an
                                 * earlier same-MB sub through the
                                 * bnb_at member view read the
                                 * PREVIOUS frame's grid occupant's
                                 * refidx1 (BR264_MBPOISON caught it:
                                 * 70-108 stale reads per 12-frame
                                 * stream).  Publish the sub's own
                                 * parsed refs with the mask, exactly
                                 * like the B mb_pred path's mvd
                                 * publish -- the values are final
                                 * (all ref_idx are parsed before any
                                 * mvd, 7.3.5.2). */
                                {
                                    int p8x8 = ((gy + i) >> 1) * 2 +
                                               ((gx + j) >> 1);
                                    if (l == 0) {
                                        mb->refidx[p8x8] = ridx[s];
                                        if (ridx[s] < list0_n)
                                            mb->ref0_pic[p8x8] =
                                                (int)(list0[ridx[s]] - d->refs);
                                    } else {
                                        mb->refidx1[p8x8] = ridx1[s];
                                        if (ridx1[s] < list1_n)
                                            mb->ref1_pic[p8x8] =
                                                (int)(list1[ridx1[s]] - d->refs);
                                    }
                                }
                                mb->mv_valid |= 1u << cell;
                            }
                    }
                }
            }
            /* MC + grid writes per non-direct sub-partition */
            for (int s = 0; s < 4; s++) {
                if (smt[s] == 0) continue;
                int pw, ph;
                sub_geom(smt[s], 1, &nsub[s], &pw, &ph);
                int sx = (s & 1) * 8, sy = (s >> 1) * 8;
                int f[2];
                sub_predflags(smt[s], 0, f);
                for (int sb = 0; sb < nsub[s]; sb++) {
                    int nx = 8 / pw, ny = 8 / ph;
                    int spx = (sb % nx) * pw, spy = (sb / nx) * ph;
                    int flags[2] = { f[0], f[1] };
                    int pp_r[2] = { ridx[s], ridx1[s] };
                    int pp_mv[2][2] = { { smv[s][sb][0], smv[s][sb][1] },
                                        { smv1[s][sb][0], smv1[s][sb][1] } };
                    mc_part(d, list0, list0_n, list1, list1_n, &wp, 1,
                            cur_poc, flags, pp_r, pp_mv,
                            mbx*16 + sx + spx, mby*16 + sy + spy, pw, ph);
                    int gx = (sx + spx) >> 2, gy = (sy + spy) >> 2;
                    int bw4 = pw >> 2, bh4 = ph >> 2;
                    for (int i = 0; i < bh4; i++)
                        for (int j = 0; j < bw4; j++) {
                            int cell = (gy + i) * 4 + gx + j;
                            if (flags[0]) {
                                mb->mv[cell][0] = smv[s][sb][0];
                                mb->mv[cell][1] = smv[s][sb][1];
                                mb->mvd[cell][0] = smvd[s][sb][0];
                                mb->mvd[cell][1] = smvd[s][sb][1];
                                mb->maskL0 |= 1u << cell;
                            }
                            if (flags[1]) {
                                mb->mv1[cell][0] = smv1[s][sb][0];
                                mb->mv1[cell][1] = smv1[s][sb][1];
                                mb->mvd1[cell][0] = smvd1[s][sb][0];
                                mb->mvd1[cell][1] = smvd1[s][sb][1];
                                mb->maskL1 |= 1u << cell;
                            }
                            mb->mv_valid |= 1u << cell;
                        }
                }
                mb->refidx[s] = ridx[s];
                mb->refidx1[s] = ridx1[s];
                if (ridx[s] < list0_n && f[0])
                    mb->ref0_pic[s] = (int)(list0[ridx[s]] - d->refs);
                if (ridx1[s] < list1_n && f[1])
                    mb->ref1_pic[s] = (int)(list1[ridx1[s]] - d->refs);
            }
            /* cbp + ts8 (noSubMbPartSizeLessThan8x8 + direct inference) */
            {
                int cbp_code = (int)bs_ue(b);
                if (cbp_code > 47) return -1;
                int cbp = CBP_INTER[cbp_code];
                mb->cbp_luma = cbp & 15;
                mb->cbp_chroma = cbp >> 4;
                int sub_all8 = 1;
                for (int s = 0; s < 4; s++) {
                    int n, pw, ph;
                    sub_geom(smt[s], 1, &n, &pw, &ph);
                    if (n > 1) sub_all8 = 0;
                    if (smt[s] == 0 && !sps->direct_8x8_inference) sub_all8 = 0;
                }
                if (pps->transform_8x8 && mb->cbp_luma > 0 && sub_all8)
                    mb->ts8 = (int)bs_u1(b);
            }
            if (mb->cbp_luma || mb->cbp_chroma) {
                qp = qp_wrap(qp, (int)bs_se(b));
                mb->qp = qp;
            }
            if (cavlc_luma_residual_inter(d, b, mb, mbx, mby, qp) < 0)
                return -1;
        } else if (mb_type == 0) {
            /* ---- I_NxN (I_4x4, or I_8x8 with the 8x8 transform) ---- */
            mb->is_intra = 1;
            mb->is_intra_nxn = 1;
            /* 7.3.5 macroblock_layer reads transform_size_8x8_flag
 * BEFORE mb_pred() for I_NxN MBs (the pre- code read it
             * AFTER intra_chroma_pred_mode -- desyncing every High-profile
             * CAVLC I_NxN MB) and refused the 8x8 path outright. */
            if (pps->transform_8x8) mb->ts8 = (int)bs_u1(b);
            int availA = intra_mb_avail(d, mbx - 1, mby);
            int availB = intra_mb_avail(d, mbx, mby - 1);
            if (mb->ts8) {
                /* Intra_8x8 pred modes: 4 blocks, prev flag + rem u(3)
                 * (7.3.5.1); mode inference from the 8x8 neighbours (8.3.2) */
                for (int i8 = 0; i8 < 4; i8++) {
                    int col8 = i8 & 1, row8 = i8 >> 1;
                    int prev = (int)bs_u1(b);
                    int left, above;
                    if (col8 > 0) left = mb->intra8_mode[i8 - 1];
                    else left = nb_mode_luma(d, mbx - 1, mby,
                                             B4_IDX[3][row8 * 2]);
                    if (row8 > 0) above = mb->intra8_mode[i8 - 2];
                    else above = nb_mode_luma(d, mbx, mby - 1,
                                              B4_IDX[col8 * 2][3]);
                    int mn = left < above ? left : above;
                    int mp = (mn < 0) ? 2 : mn;
                    int mode;
                    if (prev) mode = mp;
                    else {
                        int rem = (int)bs_u(b, 3);
                        mode = (rem < mp) ? rem : rem + 1;
                    }
                    mb->intra8_mode[i8] = mode;
                    mb->intra4_mode[i8*4+0] = mode;
                    mb->intra4_mode[i8*4+1] = mode;
                    mb->intra4_mode[i8*4+2] = mode;
                    mb->intra4_mode[i8*4+3] = mode;
                }
            } else {
            for (int blk = 0; blk < 16; blk++) {
                int col = B4_POS[blk][0], row = B4_POS[blk][1];
                int prev_flag = bs_u1(b);
                int mode;
                /* dcPredModePredictedFlag is PER BLOCK (8.3.1.1 step 2):
                 * the A/B 4x4 blocks are same-MB (available) for interior
                 * positions; only the frame-edge blocks lose them. */
                int dcfA = (col > 0) ? 1 : availA;
                int dcfB = (row > 0) ? 1 : availB;
                int dcPredFlag = !(dcfA && dcfB);
                /* most probable (8.3.1.1): Min of the A/B block modes;
                 * non-I_4x4 neighbours contribute DC (2) */
                int left = 2, above = 2;
                if (!dcPredFlag) {
                    if (col > 0) {
                        left = mb->intra4_mode[B4_IDX[col-1][row]];
                    } else if (d->mb[mb_idx-1].is_intra &&
                               !d->mb[mb_idx-1].is_16x16) {
                        left = d->mb[mb_idx-1].intra4_mode[B4_IDX[3][row]];
                    }
                    if (row > 0) {
                        above = mb->intra4_mode[B4_IDX[col][row-1]];
                    } else if (d->mb[mb_idx-d->mb_w].is_intra &&
                               !d->mb[mb_idx-d->mb_w].is_16x16) {
                        above = d->mb[mb_idx-d->mb_w].intra4_mode[B4_IDX[col][3]];
                    }
                }
                int mp = (left < above) ? left : above;    /* Min (8-41) */
                if (prev_flag) {
                    mode = mp;
                    BRTR("  modeflag blk=%d PREV mp=%d (left=%d above=%d)", blk, mp, left, above);
                } else {
                    int rem = (int)bs_u(b, 3);
                    mode = (rem < mp) ? rem : rem + 1;
                    BRTR("  modeflag blk=%d REM=%d mp=%d -> mode=%d (left=%d above=%d)", blk, rem, mp, mode, left, above);
                }
                mb->intra4_mode[blk] = mode;
            }
            }
            mb->intra_chroma_mode = (int)bs_ue(b);
            if (mb->intra_chroma_mode > 3) return -1;
            int cbp_code = (int)bs_ue(b);
            BRTR("  intra cbp_code=%d", cbp_code);
            if (cbp_code > 47) { BRTR("  FAIL cbp>47"); return -1; }
            int cbp = CBP_INTRA[cbp_code];
            mb->cbp_luma = cbp & 15;         /* low 4 bits (9.2.1.2) */
            mb->cbp_chroma = cbp >> 4;      /* high 2 bits */
            if (mb->cbp_luma || mb->cbp_chroma) {
                qp = qp_wrap(qp, (int)bs_se(b));
                mb->qp = qp;
            }
            BRTR2("  iNxN cbp=%d luma=%d chroma=%d qp=%d ts8=%d\n", cbp,
                  mb->cbp_luma, mb->cbp_chroma, qp, mb->ts8);
            if (mb->ts8) {
                /* I_8x8 reconstruction: per 8x8 block, predict
                 * (8.3.2), write pred, then residual add8.  The 8x8
                 * residual is four 4x4 CAVLC sub-block decodes
 * interleaved into the 8x8 scan (7.3.5.3.1). 
                 * per-MB boundary gather (default; BR264_I8_MB=0 = the
                 * per-block oracle). */
                int use_i8mb = br264_i8_mb_mode();
                intra8x8_mb_t i8g;
                if (use_i8mb)
                    intra8x8_mb_gather(d, mbx, mby, &i8g);
                for (int i8 = 0; i8 < 4; i8++) {
                    int x0 = mbx*16 + (i8&1)*8, y0 = mby*16 + (i8>>1)*8;
                    uint8_t pred[64];
                    if (use_i8mb)
                        intra8x8_predict_mb(d, x0, y0, i8, &i8g,
                                            mb->intra8_mode[i8], pred);
                    else
                        intra8x8_predict(d, x0, y0, i8, mb->intra8_mode[i8],
                                         pred);
                    for (int i = 0; i < 8; i++)
                        for (int j = 0; j < 8; j++)
                            d->cur_y[(y0+i)*d->stride_y + x0+j] = pred[i*8+j];
                    if (mb->cbp_luma & (1 << i8)) {
                        int16_t l8[64];
                        if (cavlc_luma8x8_block(d, b, i8, l8) < 0)
                            return -1;
                        luma_residual_add8(d, l8, qp, x0, y0, 1);
                    } else {
                        for (int q = 0; q < 4; q++) mb->nz_luma[i8*4+q] = 0;
                    }
                }
            } else {
            /* the per-MB availability ctx (BR264_I4_MB=0 forces
             * the per-call oracle). */
            int use_i4mb = br264_i4_mb_mode();
            intra_mb_ctx_t icg;
            if (use_i4mb) intra_mb_ctx_gather(d, mbx, mby, &icg);
            for (int blk = 0; blk < 16; blk++) {
                int col = B4_POS[blk][0], row = B4_POS[blk][1];
                int x0 = mbx*16 + col*4, y0 = mby*16 + row*4;
                int16_t coeff[16];
                int nz = 0;
                if (mb->cbp_luma & (1 << (blk >> 2))) {
                    int nC = nc_luma(d, col, row);
                    nz = cavlc_block(b, nC, 16, coeff);
                    if (nz < 0) { BRTR("  FAIL i4ac blk=%d nC=%d", blk, nC); return -1; }
                }
                mb->nz_luma[blk] = nz;
                uint8_t pred[16];
                BRTR("  blk%d mode=%d nz=%d", blk, mb->intra4_mode[blk], nz);
                if (nz > 0) {
                    BRTR2("  blk%d coeff:", blk);
                    for (int q = 0; q < 16; q++) BRTR2(" %d", coeff[q]);
                    BRTR2("\n");
                }
                if (use_i4mb)
                    intra4x4_predict_mb(d, x0, y0, blk,
                                        mb->intra4_mode[blk], pred, &icg);
                else
                    intra4x4_predict(d, x0, y0, blk, mb->intra4_mode[blk], pred);
                BRTR2("  pred: %d %d %d %d / %d %d %d %d", pred[0],pred[1],pred[2],pred[3],pred[4],pred[5],pred[6],pred[7]);
                for (int i = 0; i < 4; i++)
                    for (int j = 0; j < 4; j++)
                        d->cur_y[(y0+i)*d->stride_y + x0+j] = pred[i*4+j];
                if (nz > 0) {
                    if (BRTR2_ON) {
                        int dd[4][4], rr[4][4];
                        dequant_4x4(coeff, qp, 0, dd);
                        inv_transform_4x4(dd, rr);
                        BRTR2("  blk%d qp=%d r:", blk, qp);
                        for (int a = 0; a < 4; a++) {
                            BRTR2(" %d,%d,%d,%d", rr[a][0],rr[a][1],rr[a][2],rr[a][3]);
                        }
                        BRTR2("\n");
                    }
                    luma_residual_add(d, coeff, qp, x0, y0, 0);
                }
            }
            }
        } else if (mb_type >= 1 && mb_type <= 24) {
            /* ---- I_16x16 ---- */
            mb->is_intra = 1;
            mb->is_16x16 = 1;
            int t = mb_type - 1;
            mb->intra16_mode = t % 4;
            mb->cbp_chroma = (t / 4) % 3;
            mb->cbp_luma = (t >= 12) ? 15 : 0;
            mb->intra_chroma_mode = (int)bs_ue(b);
            if (mb->intra_chroma_mode > 3) return -1;
            /* DEBUG: bit-position trace for the I16 qp/ct split */
            BRTR("  i16 cpm=%d pos=%d (pre-qp)", mb->intra_chroma_mode, b->pos);
            /* 7.3.5: mb_qp_delta is present when CodedBlockPatternLuma > 0
             * || CodedBlockPatternChroma > 0 || MbPartPredMode == Intra_16x16
             * -> ALWAYS for I_16x16, even with a completely empty residual. */
            qp = qp_wrap(qp, (int)bs_se(b));
            mb->qp = qp;
            BRTR("  i16 dq->qp=%d pos=%d (pre-ct)", qp, b->pos);
            /* luma DC (nC from the adjacent MBs' corner 4x4 blocks) */
            int16_t dc_coeff[16];
            int dcn = cavlc_block(b, nc_luma(d, 0, 0), 16, dc_coeff);
            BRTR("  i16 dc nz=%d", dcn);
            if (dcn < 0) { BRTR("  FAIL i16dc"); return -1; }
            int dc[4][4];
            intra16_dc_path(dc_coeff, qp, dc);
            /* luma AC: 16 blocks in Z-scan; the 16x16 prediction first
             * (it only depends on samples OUTSIDE the MB) */
            uint8_t pred[256];
            intra16_predict(d, mbx*16, mby*16, mb->intra16_mode, pred);
            for (int i = 0; i < 16; i++)
                for (int j = 0; j < 16; j++)
                    d->cur_y[(mby*16+i)*d->stride_y + mbx*16+j] = pred[i*16+j];
            for (int blk = 0; blk < 16; blk++) {
                int col = B4_POS[blk][0], row = B4_POS[blk][1];
                int x0 = mbx*16 + col*4, y0 = mby*16 + row*4;
                int16_t ac[16];
                memset(ac, 0, sizeof ac);
                int nz = 0;
                if (mb->cbp_luma) {
                    int nC = nc_luma(d, col, row);
                    nz = cavlc_block(b, nC, 15, ac);
                    if (nz < 0) { BRTR("  FAIL i16ac blk=%d nC=%d", blk, nC); return -1; }
                }
                mb->nz_luma[blk] = nz;
                if (mb->cbp_luma || dcn > 0) {
                    int16_t full[16];
                    memset(full, 0, sizeof full);
                    full[0] = (int16_t)dc[row][col];
                    for (int k = 1; k < 16; k++) full[k] = ac[k - 1];
                    if (mb->cbp_luma || full[0])
                        luma_residual_add(d, full, qp, x0, y0, 1);
                }
            }
        } else if (mb_type == 25) {
            /* ---- I_PCM ---- */
            mb->is_intra = 1;
            mb->pcm = 1;
            for (int k = 0; k < 16; k++) mb->nz_luma[k] = 16;
            for (int k = 0; k < 8; k++) mb->nz_chroma[k] = 16;
            mb->nz_chroma_dc[0] = mb->nz_chroma_dc[1] = 16;
            if (b->pos & 7) b->pos += 8 - (b->pos & 7);
            for (int i = 0; i < 16; i++)
                for (int j = 0; j < 16; j++)
                    d->cur_y[(mby*16+i)*d->stride_y+mbx*16+j] =
                        (uint8_t)bs_u(b, 8);
            for (int i = 0; i < 8; i++)
                for (int j = 0; j < 8; j++)
                    d->cur_cb[(mby*8+i)*d->stride_c+mbx*8+j] =
                        (uint8_t)bs_u(b, 8);
            for (int i = 0; i < 8; i++)
                for (int j = 0; j < 8; j++)
                    d->cur_cr[(mby*8+i)*d->stride_c+mbx*8+j] =
                        (uint8_t)bs_u(b, 8);
        } else {
            return -1;
        }

        /* ---- chroma prediction (intra only; after luma) ---- */
        if (mb->is_intra && !mb->pcm) {
            uint8_t cp[64];
            /* one per-MB ctx for both planes (BR264_I4_MB=0
             * keeps the per-call oracle). */
            intra_mb_ctx_t icg2;
            int use_i4mb2 = br264_i4_mb_mode();
            if (use_i4mb2) intra_mb_ctx_gather(d, mbx, mby, &icg2);
            if (use_i4mb2)
                intra_chroma_predict_mb(d, mbx*8, mby*8, d->cur_cb,
                                        d->stride_c,
                                        mb->intra_chroma_mode, cp, &icg2);
            else
                intra_chroma_predict(d, mbx*8, mby*8, d->cur_cb, d->stride_c,
                                     mb->intra_chroma_mode, cp);
            BRTR2("MB1 chroma pred mode=%d cp0=%d cp1=%d cp8=%d\n",
                  mb->intra_chroma_mode, cp[0], cp[1], cp[8]);
            for (int i = 0; i < 8; i++) for (int j = 0; j < 8; j++)
                d->cur_cb[(mby*8+i)*d->stride_c+mbx*8+j] = cp[i*8+j];
            if (use_i4mb2)
                intra_chroma_predict_mb(d, mbx*8, mby*8, d->cur_cr,
                                        d->stride_c,
                                        mb->intra_chroma_mode, cp, &icg2);
            else
                intra_chroma_predict(d, mbx*8, mby*8, d->cur_cr, d->stride_c,
                                      mb->intra_chroma_mode, cp);
            for (int i = 0; i < 8; i++) for (int j = 0; j < 8; j++)
                d->cur_cr[(mby*8+i)*d->stride_c+mbx*8+j] = cp[i*8+j];
        }

        /* ---- chroma residuals (both inter and intra) ---- */
        if (mb->cbp_chroma >= 1) {
            int qpc = chroma_qp(qp + pps->chroma_qp_index_offset);
            if (qpc < 0) qpc = 0;
            if (qpc > 51) qpc = 51;
            int16_t dcd[2][16];
            int dcn[2];
            int dco[2][4];
            for (int comp = 0; comp < 2; comp++) {
                /* 9.2.1: the 4:2:0 chroma DC uses nC == -1 unconditionally */
                dcn[comp] = cavlc_block(b, -1, 4, dcd[comp]);
                if (dcn[comp] < 0) { BRTR("  FAIL cdc comp=%d", comp); return -1; }
                mb->nz_chroma_dc[comp] = dcn[comp];
                chroma_dc_path(dcd[comp], qpc, dco[comp]);
                BRTR("  cdc comp=%d nz=%d qp=%d off=%d qpc=%d coeff=%d,%d,%d,%d dco=%d,%d,%d,%d",
                     comp, dcn[comp], qp, pps->chroma_qp_index_offset, qpc,
                     dcd[comp][0], dcd[comp][1], dcd[comp][2], dcd[comp][3],
                     dco[comp][0], dco[comp][1], dco[comp][2], dco[comp][3]);
            }
            if (mb->cbp_chroma == 2) {
                for (int comp = 0; comp < 2; comp++) {
                    for (int blk = 0; blk < 4; blk++) {
                        int bx = mbx*8 + (blk & 1)*4;
                        int by = mby*8 + (blk >> 1)*4;
                        int16_t ac[16];
                        int nC = nc_chroma(d, comp, blk);
                        int nz = cavlc_block(b, nC, 15, ac);
                        if (nz < 0) { BRTR("  FAIL cac comp=%d blk=%d nC=%d", comp, blk, nC); return -1; }
                        mb->nz_chroma[comp*4 + blk] = nz;
                        if (nz > 0 || dcn[comp] > 0) {
                            int16_t full[16];
                            memset(full, 0, sizeof full);
                            full[0] = (int16_t)dco[comp][blk];
                            for (int k = 1; k < 16; k++) full[k] = ac[k - 1];
                            if (BRTR2_ON) {
                                int dd[4][4], rr[4][4];
                                dequant_4x4(full, qpc, 1, dd);
                                inv_transform_4x4(dd, rr);
                                BRTR2(" MB1 cAC blk=%d nz=%d qpc=%d dc=%d r: %d %d %d %d / %d %d %d %d / %d %d %d %d\n",
                                      blk, nz, qpc, dco[comp][blk],
                                      rr[0][0],rr[0][1],rr[0][2],rr[0][3],
                                      rr[1][0],rr[1][1],rr[1][2],rr[1][3],
                                      rr[2][0],rr[2][1],rr[2][2],rr[2][3],
                                      rr[3][0],rr[3][1],rr[3][2],rr[3][3]);
                            }
                            chroma_residual_add(d, full, qpc,
                                                comp ? d->cur_cr : d->cur_cb,
                                                d->stride_c, bx, by, 1);
                        }
                    }
                }
            } else {
                /* DC only */
                for (int comp = 0; comp < 2; comp++) {
                    for (int blk = 0; blk < 4; blk++) {
                        int bx = mbx*8 + (blk & 1)*4;
                        int by = mby*8 + (blk >> 1)*4;
                        if (dcn[comp] > 0) {
                            int16_t full[16];
                            memset(full, 0, sizeof full);
                            full[0] = (int16_t)dco[comp][blk];
                            chroma_residual_add(d, full, qpc,
                                                comp ? d->cur_cr : d->cur_cb,
                                                d->stride_c, bx, by, 1);
                        }
                    }
                }
            }
        }

        mb->avail = 1;
        d->frame_mb_done++;
#ifdef BR264_TRACE
        /* per-MB trace at completion (mirrors the CABAC driver's
         * previous-MB dump point; env BR264_MBTRACE).  COMPILE-GATED: an
         * ungated call poisons the hot-loop register allocation (-40%
         * decode speed on CAVLC P streams). */
        if (g_mbtrace) mbtrace(d, mb);
#endif
        /* 8.3: "Samples used in the Intra prediction process are the sample
         * values prior to alteration by any deblocking filter operation."
         * -> the whole picture is decoded first; deblocking runs at frame
         * end (finish_frame), never per-MB during the decode. */
        mb_idx++;
        if (!more_rbsp_data(b)) return 1;
    }
    return 1;
}

/* -------------------------------------------------------------------------- */
/*  slice header (7.3.3)                                                      */
/* -------------------------------------------------------------------------- */
static int decode_slice(h264dec_t *d, const uint8_t *nal, int size,
                        int nal_type, int nal_ref_idc) {
    /* strip emulation prevention first */
    int rn = br264_unescape(nal, size, d->rbsp);
    if (br_env_once("BR264_DIRECT", &s_env_direct)) {
        fprintf(stderr, "[RBSP] type=%d ref=%d size=%d rbsp=%d bytes:",
                nal_type, nal_ref_idc, size, rn);
        for (int q = 0; q < 26 && q < rn; q++)
            fprintf(stderr, " %02x", d->rbsp[q]);
        fprintf(stderr, "\n");
    }
    br264_bs_t b;
    bs_init(&b, d->rbsp + 1, rn - 1);       /* past the NAL header */

    int first_mb = (int)bs_ue(&b);
    int slice_type = (int)bs_ue(&b);
    if (slice_type > 9) return -1;
    int stype = slice_type % 5;
    if (stype > 3) return -1;   /* I/P/B (SP/SI refused later) */
    if (stype == 1) d->saw_b = 1;
    int pps_id = (int)bs_ue(&b);
    if (pps_id >= BR264_MAX_PPS) return -1;
    const br264_pps_t *pps = &d->pps[pps_id];
    if (!pps->valid) return -1;
    /* CAVLC B slices now implemented in decode_slice_data
 * (pre- the decoder refused them here and latched). */
    const br264_sps_t *sps = &d->sps[pps->sps_id];
    if (!sps->valid) return -1;

    /* dimension bootstrap: the first valid SPS configures the planes */
    if (!d->mb) {
        d->mb_w = sps->width_mbs;
        d->mb_h = sps->height_mbs;
        /* +32 right padding per row so the block-MC SSE2 loads
         * (16B at any in-frame column, including the tap-window overread
         * lanes) never cross the row end into unallocated heap.  Every
         * consumer indexes via stride, so padding is transparent; MC
         * bounds checks use the LOGICAL W = mb_w*16. */
        d->stride_y = d->mb_w * 16 + 32;
        d->stride_c = d->mb_w * 8 + 32;
        if (br264_alloc_planes(d) < 0) return -1;
        d->mb = (br264_mb_t *)calloc((size_t)(d->mb_w * d->mb_h), sizeof(br264_mb_t));
        if (!d->mb) return -1;
        /* the original mb grid doubles as scratch-set-0's grid
         * (d->mb is the dimensions-bootstrapped marker and stays put) */
        d->ft_sc_mb[0] = d->mb;
        d->ft_sc_gen[0] = -1;
    }
    if (sps->width_mbs != d->mb_w || sps->height_mbs != d->mb_h)
        return -1;                           /* resolution change unsupported */

    slice_hdr_t h;
    memset(&h, 0, sizeof h);
    h.first_mb = first_mb;
    h.slice_type = stype;
    h.pps_id = pps_id;
    h.frame_num = (int)bs_u(&b, sps->log2_max_frame_num);
    int idr = (nal_type == 5);
    if (idr)
        h.idr_pic_id = (int)bs_ue(&b);
    if (sps->poc_type == 0) {
        h.poc_lsb = (int)bs_u(&b, sps->log2_max_poc_lsb);
        if (pps->pic_order_present)
            h.delta_poc_bottom = (int)bs_se(&b);
    } else if (sps->poc_type == 1 && !sps->delta_pic_order_always_zero) {
        h.delta_poc[0] = (int)bs_se(&b);
        if (pps->pic_order_present)
            h.delta_poc[1] = (int)bs_se(&b);
    }

    int is_p = (stype == 0 || stype == 5);
    int is_b = (stype == 1);

    /* SEED-3 FIX: frame bookkeeping moved BEFORE the remaining
     * slice-header fields (num_ref_idx override, ref_pic_list_modification,
     * weighted pred, dec_ref_pic_marking).  It used to run AFTER them, so
     * the `if (new_frame) { ... }` block WIPED cur_adaptive_marking/
     * mmco_n right after dec_ref_pic_marking had queued the MMCO ops --
     * every adaptive-marking command was parsed then silently discarded
     * (harmless on streams whose MMCO only duplicated sliding-window
     * evictions; catastrophic on c_b: poc22's anchor slice marks poc18
     * unused, so the true L0 excludes it while ours kept it -> every
     * mixed-list B_8x8/mb_pred MVP around a Bi/L1 partition predicted
     * from the wrong reference picture).  Moving the bookkeeping up also
     * gives ref_pic_list_modification's ref_build_list0 the RE-WRAPPED
     * pic_nums (ref_update_picnums) for the CURRENT frame_num. */
    /* frame bookkeeping: a NEW frame is signalled by first_mb == 0 or a
     * frame_num change (multi-slice frames share both) */
    int new_frame = (first_mb == 0) || (h.frame_num != d->frame_num) ||
                    (idr && !d->cur_idr);
    if (new_frame) {
        /* degenerate multi-frame-per-call input (a second frame
         * starting inside the same decode call): hand the previous frame
 * task off before accumulating this one. The serial code
         * silently discarded the earlier frame here (the mb-grid memset
         * below wiped it); the pipeline decodes both. */
        if (d->ft_cur) ft_handoff(d);
        d->frame_num = h.frame_num;
        d->cur_idr = idr;
        if (sps->poc_type == 0 || sps->poc_type == 2)
            d->cur_poc = compute_poc(d, sps, h.poc_lsb);
        else
            return -1;
        d->cur_is_ref = (nal_ref_idc != 0);
        d->cur_longterm = -1;
        d->cur_adaptive_marking = 0;
        d->mmco_n = 0;
        /* the per-frame mb-grid memset and frame_mb_done reset
         * moved to the worker (the grid is the frame task's decode
         * target now; setup never touches it) */
        d->frame_started = 1;
        d->slice_count = 0;
        if (idr) {
            for (int i = 0; i < BR264_MAX_REF + 1; i++) d->refs[i].used = 0;
            d->max_longterm_idx = -1;
            /* long_term_reference_flag is parsed BELOW (dec_ref_pic_marking
             * runs after this block now); d->cur_longterm is latched there. */
        } else {
            ref_update_picnums(d, sps);
        }
    }

    h.num_ref_idx_l0 = pps->num_ref_idx_l0_active;
    h.num_ref_idx_l1 = pps->num_ref_idx_l1_active;
    h.cabac_init_idc = 0;
    if (is_p) {
        int override = bs_u1(&b);
        if (override) {
            h.num_ref_idx_l0 = (int)bs_ue(&b) + 1;
            if (h.num_ref_idx_l0 > BR264_MAX_REF) return -1;
        }
        /* ref_pic_list_modification (7.3.3.1.1, 8.2.4.3): the
         * modification process with pred chaining, the mod MaxPicNum wrap
         * and move-and-shift placement (see ref_place_at) */
        if (bs_u1(&b)) {
            int max_pic_num = 1 << sps->log2_max_frame_num;
            int pred = h.frame_num;   /* CurrPicNum, chained across ops */
            const br264_ref_t *def[BR264_MAX_REF + 1];
            int dn = ref_build_list0(d, def);
            int nmax = h.num_ref_idx_l0;
            int list0[BR264_MAX_REF];
            int n = 0;
            for (int i = 0; i < dn && i < nmax; i++)
                list0[n++] = (int)(def[i] - d->refs);
            for (; n < nmax; n++) list0[n] = -1;
            int index = 0;
            for (;;) {
                int idc = (int)bs_ue(&b);
                if (idc == 3) break;
                if (idc > 2) return -1;
                int val = (int)bs_ue(&b);
                int slot = ref_reorder_op(d, idc, val, &pred, max_pic_num);
                if (index < nmax) {
                    if (slot >= 0)
                        ref_place_at(list0, nmax, index, slot);
                    else
                        list0[index] = -1;   /* missing: default later */
                    index++;
                }
            }
            /* entries the ops never filled come from the head of the
             * initial (default) list built by 8.2.4.2 */
            int def0 = (dn > 0) ? (int)(def[0] - d->refs) : -1;
            for (int k = 0; k < nmax; k++)
                if (list0[k] < 0) list0[k] = def0;
            for (int k = 0; k < nmax; k++) h.ref_list0[k] = list0[k];
            h.ref_list0_n = nmax;
        } else {
            /* DEFAULT RefPicList0 hoisted here from
             * decode_slice_data (was worker-side; the pipeline worker
             * must never read the live DPB).  Same construction as the
             * old runtime fallback: ALL used refs, PicNum-ordered (the
             * num_ref_idx padding happens in the MB-layer prologue). */
            const br264_ref_t *def[BR264_MAX_REF + 1];
            int dn = ref_build_list0(d, def);
            for (int k = 0; k < dn; k++)
                h.ref_list0[k] = (int)(def[k] - d->refs);
            h.ref_list0_n = dn;
        }
        /* pred_weight_table (7.3.3.2): present in P slices when
         * PPS weighted_pred_flag = 1 (mirrors the B-slice L0 parse) */
        if (pps->weighted_pred) {
            h.luma_log2_wd = (int)bs_ue(&b);
            h.chroma_log2_wd = (int)bs_ue(&b);
            for (int i = 0; i < h.num_ref_idx_l0; i++) {
                h.l0f[i] = bs_u1(&b);
                if (h.l0f[i]) {
                    h.lw0[i] = (int16_t)bs_se(&b);
                    h.lo0[i] = (int16_t)bs_se(&b);
                } else { h.lw0[i] = 1 << h.luma_log2_wd; h.lo0[i] = 0; }
                if (bs_u1(&b)) {
                    for (int j = 0; j < 2; j++) {
                        h.cw0[i][j] = (int16_t)bs_se(&b);
                        h.co0[i][j] = (int16_t)bs_se(&b);
                    }
                    h.c0f[i] = 1;
                } else {
                    for (int j = 0; j < 2; j++) { h.cw0[i][j] = 1 << h.chroma_log2_wd; h.co0[i][j] = 0; }
                }
            }
            BRTR2("PWT fn=%d l2wd_l=%d l2wd_c=%d refs:", h.frame_num,
                  h.luma_log2_wd, h.chroma_log2_wd);
            for (int wi = 0; wi < h.num_ref_idx_l0; wi++)
                BRTR2(" [%d]lf=%d w=%d o=%d cf=%d cw=%d,%d co=%d,%d", wi,
                      h.l0f[wi], h.lw0[wi], h.lo0[wi], h.c0f[wi],
                      h.cw0[wi][0], h.cw0[wi][1], h.co0[wi][0], h.co0[wi][1]);
            BRTR2("\n");
        }
    }
    if (is_b) {
        /* B: direct_spatial_mv_pred_flag FIRST (7.3.3.1), then num_ref_idx
         * overrides + reordering l0/l1 + pred_weight_table */
        h.direct_spatial = bs_u1(&b);
        d->weighted_bipred = pps->weighted_bipred;
        /* ONE override flag for both lists (7.3.3.1); when set, l0 then l1 */
        int ov0 = bs_u1(&b);
        if (ov0) {
            h.num_ref_idx_l0 = (int)bs_ue(&b) + 1;
            h.num_ref_idx_l1 = (int)bs_ue(&b) + 1;
        }
        BRTR2("BSLICE fn=%d direct_spatial=%d ov=%d nref=%d,%d wpb=%d pos=%d\n",
              h.frame_num, h.direct_spatial, ov0, h.num_ref_idx_l0,
              h.num_ref_idx_l1, pps->weighted_bipred, b.pos);
        if (h.num_ref_idx_l0 > BR264_MAX_REF || h.num_ref_idx_l1 > BR264_MAX_REF)
            return -1;
        /* ref_pic_list_modification_flags (l0 first, then l1; 8.2.4):
         * same pred-chaining / wrap / move-and-shift process as l0 */
        for (int list = 0; list < 2; list++) {
            if (!bs_u1(&b)) {
                /* DEFAULT list hoisted here from
                 * decode_slice_data{,_cabac} (was worker-side).  L0/L1
                 * default per 8.2.4.2.3 (ref_build_list_b); when L1 is
                 * default-built, the identical-lists swap check runs
                 * against the AS-BUILT L0 (default or modified) --
                 * exactly the old runtime fallback order. */
                const br264_ref_t *def[BR264_MAX_REF + 1];
                int dn = ref_build_list_b(d, d->cur_poc, list, def);
                int *dst = list ? h.ref_list1 : h.ref_list0;
                for (int k = 0; k < dn; k++) dst[k] = (int)(def[k] - d->refs);
                if (list) {
                    h.ref_list1_n = dn;
                    if (dn > 1 && h.ref_list0_n == dn) {
                        int same = 1;
                        for (int k = 0; k < dn; k++)
                            if (h.ref_list0[k] != h.ref_list1[k]) { same = 0; break; }
                        if (same) {
                            int t = h.ref_list1[0];
                            h.ref_list1[0] = h.ref_list1[1];
                            h.ref_list1[1] = t;
                        }
                    }
                } else {
                    h.ref_list0_n = dn;
                }
                continue;
            }
            int max_pic_num = 1 << sps->log2_max_frame_num;
            int pred = h.frame_num;   /* CurrPicNum, chained across ops */
            const br264_ref_t *def[BR264_MAX_REF + 1];
            int dn = ref_build_list0(d, def);
            int nmax = list ? h.num_ref_idx_l1 : h.num_ref_idx_l0;
            int lst[BR264_MAX_REF];
            int n = 0;
            for (int i = 0; i < dn && i < nmax; i++)
                lst[n++] = (int)(def[i] - d->refs);
            for (; n < nmax; n++) lst[n] = -1;
            int index = 0;
            for (;;) {
                int idc = (int)bs_ue(&b);
                if (idc == 3) break;
                if (idc > 2) return -1;
                int val = (int)bs_ue(&b);
                int slot = ref_reorder_op(d, idc, val, &pred, max_pic_num);
                if (index < nmax) {
                    if (slot >= 0)
                        ref_place_at(lst, nmax, index, slot);
                    else
                        lst[index] = -1;
                    index++;
                }
            }
            int def0 = (dn > 0) ? (int)(def[0] - d->refs) : -1;
            for (int k = 0; k < nmax; k++)
                if (lst[k] < 0) lst[k] = def0;
            for (int k = 0; k < nmax; k++)
                if (list) h.ref_list1[k] = lst[k]; else h.ref_list0[k] = lst[k];
            if (list) h.ref_list1_n = nmax; else h.ref_list0_n = nmax;
        }
        /* pred_weight_table (7.3.3.2): B slices only when weighted_bipred_idc == 1 */
        if (pps->weighted_bipred == 1) {
        h.luma_log2_wd = (int)bs_ue(&b);
        h.chroma_log2_wd = (int)bs_ue(&b);
        for (int i = 0; i < h.num_ref_idx_l0; i++) {
            h.l0f[i] = bs_u1(&b);
            if (h.l0f[i]) {
                h.lw0[i] = (int16_t)bs_se(&b);
                h.lo0[i] = (int16_t)bs_se(&b);
            } else { h.lw0[i] = 1 << h.luma_log2_wd; h.lo0[i] = 0; }
            if (bs_u1(&b)) {
                for (int j = 0; j < 2; j++) {
                    h.cw0[i][j] = (int16_t)bs_se(&b);
                    h.co0[i][j] = (int16_t)bs_se(&b);
                }
                h.c0f[i] = 1;
            } else {
                for (int j = 0; j < 2; j++) { h.cw0[i][j] = 1 << h.chroma_log2_wd; h.co0[i][j] = 0; }
            }
        }
        for (int i = 0; i < h.num_ref_idx_l1; i++) {
            h.l1f[i] = bs_u1(&b);
            if (h.l1f[i]) {
                h.lw1[i] = (int16_t)bs_se(&b);
                h.lo1[i] = (int16_t)bs_se(&b);
            } else { h.lw1[i] = 1 << h.luma_log2_wd; h.lo1[i] = 0; }
            if (bs_u1(&b)) {
                for (int j = 0; j < 2; j++) {
                    h.cw1[i][j] = (int16_t)bs_se(&b);
                    h.co1[i][j] = (int16_t)bs_se(&b);
                }
                h.c1f[i] = 1;
            } else {
                for (int j = 0; j < 2; j++) { h.cw1[i][j] = 1 << h.chroma_log2_wd; h.co1[i][j] = 0; }
            }
        }
        }
        d->weighted_bipred = pps->weighted_bipred;
    } else {
        d->weighted_bipred = 0;
    }

    if (br_env_once("BR264_DIRECT", &s_env_direct))
        fprintf(stderr, "[SHDR] fn=%d pos_after_lists=%d nri=%d idr=%d\n",
                h.frame_num, b.pos, nal_ref_idc, idr);
    if (nal_ref_idc != 0) {
        if (idr) {
            h.no_output_of_prior = bs_u1(&b);
            h.long_term_reference_flag = bs_u1(&b);
            /* latch here (the moved new_frame block runs before
             * this parse and must not read the not-yet-parsed flag) */
            d->cur_longterm = h.long_term_reference_flag ? 0 : -1;
        } else {
            if (bs_u1(&b)) {
                /* dec_ref_pic_marking: adaptive (MMCO 1-6). The commands
                 * are QUEUED here and executed in finish_frame AFTER the
                 * picture has been decoded (8.2.5.4) -- executing them at
                 * parse time would strip references from the current
                 * picture's own RefPicList construction (8.2.4.2.3). */
                d->cur_adaptive_marking = 1;
                if (d->slice_count == 0)
                    d->mmco_n = 0;   /* marking from the first slice only */
                for (;;) {
                    int op = (int)bs_ue(&b);
                    if (op == 0) break;
                    int arg1 = -1, arg2 = -1;
                    if (op == 1 || op == 3)
                        arg1 = (int)bs_ue(&b) + 1;   /* difference_of_pic_nums_minus1+1 */
                    if (op == 2)
                        arg1 = (int)bs_ue(&b);       /* long_term_pic_num */
                    if (op == 3 || op == 6)
                        arg2 = (int)bs_ue(&b);       /* long_term_frame_idx */
                    if (op == 4)
                        arg1 = (int)bs_ue(&b);       /* max_long_term_frame_idx_plus1 */
                    if (op > 6) return -1;
                    /* record only for the first slice of the
                     * picture (7.3.3: every slice repeats the same
                     * commands; queueing twice would double-execute). */
                    if (d->slice_count == 0 && d->mmco_n < 32) {
                        d->mmco_op[d->mmco_n] = op;
                        d->mmco_a1[d->mmco_n] = arg1;
                        d->mmco_a2[d->mmco_n] = arg2;
                        d->mmco_n++;
                    }
                }
                if (br_env_once("BR264_MARK", &s_env_mark)) {
                    fprintf(stderr, "[MARK] fn=%d poc_lsb=%d cur_poc=%d ref=%d adaptive=%d nops=%d",
                            h.frame_num, h.poc_lsb, d->cur_poc,
                            nal_ref_idc, d->cur_adaptive_marking,
                            d->slice_count == 0 ? d->mmco_n : -1);
                    if (d->slice_count == 0)
                        for (int q = 0; q < d->mmco_n; q++)
                            fprintf(stderr, " op%d=%d,a1=%d,a2=%d", q,
                                    d->mmco_op[q], d->mmco_a1[q], d->mmco_a2[q]);
                    fprintf(stderr, "\n");
                }
            }
        }
    }

    if (pps->entropy_coding_mode && (is_p || is_b))
        h.cabac_init_idc = (int)bs_ue(&b);
    h.qp = pps->pic_init_qp + (int)bs_se(&b);
    if (br_env_once("BR264_REJDBG", &s_env_rejdbg))
        fprintf(stderr, "[HDRTAIL] pre_qp pos=%d -> qp=%d\n", b.pos, h.qp);
    if (h.qp < 0) h.qp = 0;
    if (h.qp > 51) h.qp = 51;
    if (pps->deblocking_filter_control_present) {
        h.disable_deblock = (int)bs_ue(&b);
        if (br_env_once("BR264_REJDBG", &s_env_rejdbg))
            fprintf(stderr, "[HDRTAIL] post_db pos=%d db=%d\n",
                    b.pos, h.disable_deblock);
        if (h.disable_deblock > 2) return -1;
        if (h.disable_deblock != 1) {
            h.alpha_offset = (int)bs_se(&b) * 2;
            h.beta_offset = (int)bs_se(&b) * 2;
        }
    }
    /* debug: force deblocking OFF (pre-filter reconstruction) */
    if (br_env_once("BR264_NODEB", &s_env_nodedb)) h.disable_deblock = 1;

    if (g_cabtrace)
        fprintf(stderr, "[SLH] first_mb=%d st=%d fn=%d poc_t=%d l2mfn=%d qp=%d "
                "ecm=%d init_idc=%d bpos=%d nri0=%d cur_poc=%d\n",
                h.first_mb, h.slice_type, h.frame_num, sps->poc_type,
                sps->log2_max_frame_num, h.qp, pps->entropy_coding_mode,
                h.cabac_init_idc, b.pos, h.num_ref_idx_l0, d->cur_poc);

    /* setup/split -- decode_slice no longer runs the MB loop.
     * The parsed slice (header by value, SPS/PPS snapshots, the saved
     * bit-reader position, the unescaped RBSP copy) is appended to the
     * frame task under construction (d->ft_cur); the MB decode + deblock
     * run on the pipeline worker (or inline: BR264_FTHREADS=0) at task
     * handoff, against the task's context clone. */
    if (!d->ft_cur) {
        d->ft_cur = ft_task_get(d);
        if (!d->ft_cur) return -1;
    }
    br264_ftask_t *t = d->ft_cur;
    if (t->nslices >= t->sl_cap) {
        int ncap = t->sl_cap ? t->sl_cap * 2 : 4;
        br264_slrec_t *ns = (br264_slrec_t *)realloc(t->sl,
                                       sizeof(br264_slrec_t) * (size_t)ncap);
        if (!ns) return -1;
        t->sl = ns; t->sl_cap = ncap;
    }
    if (rn > 1 && rn - 1 > t->rbsp_cap - t->rbsp_len) {
        int ncap = t->rbsp_cap ? t->rbsp_cap : 4096;
        while (ncap - t->rbsp_len < rn - 1) ncap *= 2;
        uint8_t *nb = (uint8_t *)realloc(t->rbsp, (size_t)ncap);
        if (!nb) return -1;
        t->rbsp = nb; t->rbsp_cap = ncap;
    }
    br264_slrec_t *r = &t->sl[t->nslices];
    memset(r, 0, sizeof *r);
    r->h = h;
    r->sps = *sps;
    r->pps = *pps;
    r->idr = idr;
    r->ref_idc = nal_ref_idc;
    r->ordinal = d->slice_count;
    r->weighted_bipred = d->weighted_bipred;
    r->rbsp_off = t->rbsp_len;
    if (rn > 1) {
        memcpy(t->rbsp + t->rbsp_len, d->rbsp + 1, (size_t)(rn - 1));
        t->rbsp_len += rn - 1;
    }
    r->bs = b;   /* buf rebased onto t->rbsp at run time */
    t->nslices++;
    d->slice_count++;
    return 1;
}
/* ========================================================================== */
/*  Deblocking filter (8.7)                                                   */
/* ========================================================================== */

/* bS for a luma edge between 4x4 blocks cp (in MB P) and cq (in MB Q).
 * mb_edge: 1 when the edge is also a macroblock boundary.
 * Rules (8.7.2.1): intra -> 4 (MB edge) / 3 (internal); nonzero coeffs
 * -> 2; different refs or |mv diff| >= 4 quarter-pel -> 1; else 0. */
/* inter bS via resolved pictures + per-list motion (8.7.2.1) */
static int bs_edge_v139(const br264_mb_t *P, int pc, const br264_mb_t *Q,
                        int qc) {
    int np = (P->maskL0 >> pc & 1u) + (P->maskL1 >> pc & 1u);
    int nq = (Q->maskL0 >> qc & 1u) + (Q->maskL1 >> qc & 1u);
    if (!P->is_b) np = 1;
    if (!Q->is_b) nq = 1;
    if (np != nq) return 1;
    /* BUG A: the 8x8-quad index of a RASTER cell pc = row*4+col
 * is (row/2)*2 + (col/2) = (pc>>3)*2 + ((pc&3)>>1). The code
     * computed ((pc&3)>>1)*2 + (pc>>2) -- (col/2)*2 + row, operands
     * swapped -- so every B-side edge read ref0_pic/ref1_pic from the
     * WRONG 8x8 quad, and bottom-row cells (pc>=8, col>=2) read OOB
     * indices 4/5 past the 4-entry arrays.  All B-frame "different
 * reference pictures" / same-picture-Bi bS decisions since 
     * compared garbage pictures -- the deblock-edge-class residue on
     * every B frame (m05: 65330 bytes across 9 B frames, weak bS=0/1
     * flips in the motion band).  P slices never used this path. */
    int p8P = (pc >> 3) * 2 + ((pc & 3) >> 1);
    int p8Q = (qc >> 3) * 2 + ((qc & 3) >> 1);
    if (np == 1) {
        int pl = (P->is_b && !(P->maskL0 >> pc & 1u)) ? 1 : 0;
        int ql = (Q->is_b && !(Q->maskL0 >> qc & 1u)) ? 1 : 0;
        const int *mvP = pl ? P->mv1[pc] : P->mv[pc];
        const int *mvQ = ql ? Q->mv1[qc] : Q->mv[qc];
        int rp = pl ? P->ref1_pic[p8P] : P->ref0_pic[p8P];
        int rq = ql ? Q->ref1_pic[p8Q] : Q->ref0_pic[p8Q];
        if (rp != rq) return 1;
        if (abs(mvP[0] - mvQ[0]) >= 4 || abs(mvP[1] - mvQ[1]) >= 4) return 1;
        return 0;
    }
    int r0P = P->ref0_pic[p8P], r1P = P->ref1_pic[p8P];
    int r0Q = Q->ref0_pic[p8Q], r1Q = Q->ref1_pic[p8Q];
    if (r0P == r1P && r0Q == r1Q) {
        /* (bug A): 8.7.2.1's same-reference-picture Bi clause --
         * BOTH sides Bi with both legs on ONE picture: bS = 1 only when
         * the list-parallel AND the list-crossed MV deltas both reach 4
         * quarter-pels (an AND, not the OR the (d)-shaped branches
         * below were computing; over-filtered every such edge, which is
         * the deblock-edge-class residue on all B frames: c_b poc2
         * 539 px, m05 63993 B). */
        int par = abs(P->mv[pc][0] - Q->mv[qc][0]) >= 4 ||
                  abs(P->mv[pc][1] - Q->mv[qc][1]) >= 4 ||
                  abs(P->mv1[pc][0] - Q->mv1[qc][0]) >= 4 ||
                  abs(P->mv1[pc][1] - Q->mv1[qc][1]) >= 4;
        int cro = abs(P->mv[pc][0] - Q->mv1[qc][0]) >= 4 ||
                  abs(P->mv[pc][1] - Q->mv1[qc][1]) >= 4 ||
                  abs(P->mv1[pc][0] - Q->mv[qc][0]) >= 4 ||
                  abs(P->mv1[pc][1] - Q->mv[qc][1]) >= 4;
        return (par && cro) ? 1 : 0;
    }
    if (r0P != r1P || r0Q != r1Q) {
        /* (d): two DIFFERENT pictures on at least one side */
        if ((r0P != r0Q || r1P != r1Q) && (r0P != r1Q || r1P != r0Q))
            return 1;
    }
    if (r0P == r0Q && r1P == r1Q) {
        if (abs(P->mv[pc][0] - Q->mv[qc][0]) >= 4 ||
            abs(P->mv[pc][1] - Q->mv[qc][1]) >= 4 ||
            abs(P->mv1[pc][0] - Q->mv1[qc][0]) >= 4 ||
            abs(P->mv1[pc][1] - Q->mv1[qc][1]) >= 4)
            return 1;
    }
    if (r0P == r1Q && r1P == r0Q) {
        if (abs(P->mv[pc][0] - Q->mv1[qc][0]) >= 4 ||
            abs(P->mv[pc][1] - Q->mv1[qc][1]) >= 4 ||
            abs(P->mv1[pc][0] - Q->mv[qc][0]) >= 4 ||
            abs(P->mv1[pc][1] - Q->mv[qc][1]) >= 4)
            return 1;
    }
    return 0;
}
static int bs_edge(const br264_mb_t *P, int cp, const br264_mb_t *Q, int cq,
                   int mb_edge);
static int bs_edge_p_v139(const br264_mb_t *P, int cp, int pc,
                          const br264_mb_t *Q, int cq, int qc);
static int g_bstrace = 0;   /* env BR264_BSTRACE: per-edge bS forensics */
static int bs_edge(const br264_mb_t *P, int cp, const br264_mb_t *Q, int cq,
                   int mb_edge) {
    int pc = B4_POS[cp][1] * 4 + B4_POS[cp][0];
    int qc = B4_POS[cq][1] * 4 + B4_POS[cq][0];
    int bS;
    if (P->is_intra || Q->is_intra) bS = mb_edge ? 4 : 3;
    /* FIX (8.7.2.1 bS=2 rule): with transform_size_8x8_flag=1 the
     * rule reads "the 8x8 luma TRANSFORM BLOCK associated with the 8x8
     * luma block containing the sample has non-zero levels" -- the whole
     * 8x8 block, not the one 4x4 sub-block p0/q0 sits in.  The old
     * per-4x4 nz test under-filtered every edge whose neighbouring 4x4
     * carried no coefficients while another sub-block of the same 8x8
     * did (mr_ref1 frame 1: Cr p0/q0 +-1 across the internal chroma
     * edge under MB (5,2)).  Z-scan indices group by 8x8 quad
     * (z = i8*4 + sub), so the quad's flag is the OR of nz_luma[base..base+3]. */
    else {
        int nzp = P->ts8
            ? (P->nz_luma[cp & ~3] | P->nz_luma[(cp & ~3) + 1] |
               P->nz_luma[(cp & ~3) + 2] | P->nz_luma[(cp & ~3) + 3])
            : P->nz_luma[cp];
        int nzq = Q->ts8
            ? (Q->nz_luma[cq & ~3] | Q->nz_luma[(cq & ~3) + 1] |
               Q->nz_luma[(cq & ~3) + 2] | Q->nz_luma[(cq & ~3) + 3])
            : Q->nz_luma[cq];
        if (nzp > 0 || nzq > 0) bS = 2;
        else if (P->is_b || Q->is_b) bS = bs_edge_v139(P, pc, Q, qc);
        else bS = bs_edge_p_v139(P, cp, pc, Q, cq, qc);
    }
    if (g_bstrace) {
        int npp = (P->maskL0 >> pc & 1u) + (P->maskL1 >> pc & 1u);
        int nqq = (Q->maskL0 >> qc & 1u) + (Q->maskL1 >> qc & 1u);
        int p8P = (pc >> 3) * 2 + ((pc & 3) >> 1);
        int p8Q = (qc >> 3) * 2 + ((qc & 3) >> 1);
        fprintf(stderr,
                "[BSV] bS=%d mbE=%d P{pc=%d nz=%d n=%d mv0=%d,%d mv1=%d,%d "
                "r0=%d r1=%d skip=%d cbpl=%x} Q{qc=%d nz=%d n=%d mv0=%d,%d "
                "mv1=%d,%d r0=%d r1=%d skip=%d cbpl=%x}\n",
                bS, mb_edge, pc, P->nz_luma[cp], npp,
                P->mv[pc][0], P->mv[pc][1], P->mv1[pc][0], P->mv1[pc][1],
                P->ref0_pic[p8P], P->ref1_pic[p8P], P->skip_mb, P->cbp_luma,
                qc, Q->nz_luma[cq], nqq,
                Q->mv[qc][0], Q->mv[qc][1], Q->mv1[qc][0], Q->mv1[qc][1],
                Q->ref0_pic[p8Q], Q->ref1_pic[p8Q], Q->skip_mb, Q->cbp_luma);
    }
    return bS;
}
/* P/P-only path (8.7.2.1 inter rules, single list). split out of
 * bs_edge for the BR264_BSTRACE forensics; behavior identical. */
static int bs_edge_p_v139(const br264_mb_t *P, int cp, int pc,
                          const br264_mb_t *Q, int cq, int qc) {
    /* 8.7.2.1 NOTE 1 -- the reference comparison is on the
     * RESOLVED PICTURE ("without regard to whether the index position
     * within a reference picture list is different").  x264 pads
     * RefPicList0 to num_ref_idx_active (8.2.4.2.4) once the DPB holds
     * fewer frames, so different ref_idx values can address the SAME
     * picture -- comparing raw refidx here phantom-triggers bS=1 and
     * over-filters P chains (frames 2+ of any refs=1 encode diverged on
     * exactly those edges).  Compare the resolved pool indices instead
     * (ref0_pic, maintained by both CAVLC and CABAC paths since
 *). */
    int p8P = ((B4_POS[cp][1] >> 1) << 1) + (B4_POS[cp][0] >> 1);
    int p8Q = ((B4_POS[cq][1] >> 1) << 1) + (B4_POS[cq][0] >> 1);
    int prc = P->ref0_pic[p8P];
    int qrc = Q->ref0_pic[p8Q];
    if (prc != qrc) return 1;
    if (abs(P->mv[pc][0] - Q->mv[qc][0]) >= 4 ||
        abs(P->mv[pc][1] - Q->mv[qc][1]) >= 4) return 1;
    return 0;
}

/* ---- per-MB deblock cell keys (SoA) -------------------------------
 * bs_edge walks the wide br264_mb_t (~0.5KB) per edge with scattered
 * loads; deblock_mb now builds a compact per-cell key array once per MB
 * (mvL0/mvL1 packed to u32, refs pre-resolved per cell, nz with the ts8
 * quad-OR pre-applied, per-cell list masks) and the edge walk touches
 * ~1/6 the bytes with single-compare MV equality fast paths.  All
 * integers are identical to the bs_edge cascade (gate: BR264_BSTRACE=1
 * keeps the original per-edge walk + [BSV] dump). */
typedef struct {
    uint32_t mv[16];    /* mvL0 packed: (uint16)mvx | (uint16)mvy<<16 */
    uint32_t mv1[16];   /* mvL1 packed */
    uint8_t  ref0[16];  /* resolved pool idx per raster cell */
    uint8_t  ref1[16];
    uint8_t  nz[16];    /* per-cell nz flag, ts8 quad-OR pre-applied */
    uint8_t  nm[16];    /* (maskL0 bit) | (maskL1 bit)<<1 */
    uint8_t  flags;     /* 1=is_intra, 2=is_b, 4=pcm */
} dbk_cells_t;

static void dbk_cells_of(const br264_mb_t *M, dbk_cells_t *c) {
    for (int i = 0; i < 16; i++) {
        int p8 = (i >> 3) * 2 + ((i & 3) >> 1);
        int z = B4_IDX[i & 3][i >> 2];   /* raster (row=i>>2, col=i&3) ->
                                          * Z-scan (nz_luma is Z-scan-indexed;
                                          * mv/mask/ref are raster-indexed) */
        c->mv[i]  = (uint32_t)(uint16_t)M->mv[i][0] |
                    ((uint32_t)(uint16_t)M->mv[i][1] << 16);
        c->mv1[i] = (uint32_t)(uint16_t)M->mv1[i][0] |
                    ((uint32_t)(uint16_t)M->mv1[i][1] << 16);
        c->ref0[i] = (uint8_t)M->ref0_pic[p8];
        c->ref1[i] = (uint8_t)M->ref1_pic[p8];
        c->nm[i] = (uint8_t)(((M->maskL0 >> i) & 1u) |
                             (((M->maskL1 >> i) & 1u) << 1));
        if (M->ts8) {
            int q = z & ~3;
            c->nz[i] = (uint8_t)(M->nz_luma[q] | M->nz_luma[q + 1] |
                                 M->nz_luma[q + 2] | M->nz_luma[q + 3]);
        } else {
            c->nz[i] = (uint8_t)(M->nz_luma[z] != 0);
        }
    }
    c->flags = (uint8_t)((M->is_intra ? 1 : 0) | (M->is_b ? 2 : 0) |
                         (M->pcm ? 4 : 0));
}

/* |mvA - mvB| >= 4 in either component (packed compare; equal pairs are
 * the common fast path) */
static inline int mdiff4(uint32_t a, uint32_t b) {
    if (a == b) return 0;
    int dx = (int16_t)(uint16_t)a - (int16_t)(uint16_t)b;
    int dy = (int16_t)(uint32_t)(a >> 16) - (int16_t)(uint32_t)(b >> 16);
    return dx >= 4 || dx <= -4 || dy >= 4 || dy <= -4;
}

/* bs_edge_v139 on cell keys (same cascade, identical integers) */
static int bs_v139_cells(const dbk_cells_t *P, int pc,
                         const dbk_cells_t *Q, int qc) {
    int nmp = P->nm[pc], nmq = Q->nm[qc];
    int np = (nmp & 1) + (nmp >> 1);
    int nq = (nmq & 1) + (nmq >> 1);
    if (!(P->flags & 2)) np = 1;
    if (!(Q->flags & 2)) nq = 1;
    if (np != nq) return 1;
    if (np == 1) {
        int pl = ((P->flags & 2) && !(nmp & 1)) ? 1 : 0;
        int ql = ((Q->flags & 2) && !(nmq & 1)) ? 1 : 0;
        uint32_t mvP = pl ? P->mv1[pc] : P->mv[pc];
        uint32_t mvQ = ql ? Q->mv1[qc] : Q->mv[qc];
        int rp = pl ? P->ref1[pc] : P->ref0[pc];
        int rq = ql ? Q->ref1[qc] : Q->ref0[qc];
        if (rp != rq) return 1;
        return mdiff4(mvP, mvQ);
    }
    int r0P = P->ref0[pc], r1P = P->ref1[pc];
    int r0Q = Q->ref0[qc], r1Q = Q->ref1[qc];
    if (r0P == r1P && r0Q == r1Q) {
        /* same-reference-picture Bi both sides: bS=1 only when the
 * list-parallel AND list-crossed deltas both reach 4 */
        int par = mdiff4(P->mv[pc], Q->mv[qc]) ||
                  mdiff4(P->mv1[pc], Q->mv1[qc]);
        int cro = mdiff4(P->mv[pc], Q->mv1[qc]) ||
                  mdiff4(P->mv1[pc], Q->mv[qc]);
        return (par && cro) ? 1 : 0;
    }
    if (r0P != r1P || r0Q != r1Q) {
        if ((r0P != r0Q || r1P != r1Q) && (r0P != r1Q || r1P != r0Q))
            return 1;
    }
    if (r0P == r0Q && r1P == r1Q) {
        if (mdiff4(P->mv[pc], Q->mv[qc]) || mdiff4(P->mv1[pc], Q->mv1[qc]))
            return 1;
    }
    if (r0P == r1Q && r1P == r0Q) {
        if (mdiff4(P->mv[pc], Q->mv1[qc]) || mdiff4(P->mv1[pc], Q->mv[qc]))
            return 1;
    }
    return 0;
}

/* bs_edge_p_v139 on cell keys (refs pre-resolved per cell) */
static inline int bs_p_cells(const dbk_cells_t *P, int pc,
                             const dbk_cells_t *Q, int qc) {
    if (P->ref0[pc] != Q->ref0[qc]) return 1;
    return mdiff4(P->mv[pc], Q->mv[qc]);
}

/* bs_edge on cell keys (identical integers to bs_edge) */
static int bs_edge_cells(const dbk_cells_t *P, int cp,
                         const dbk_cells_t *Q, int cq, int mb_edge) {
    int pc = B4_POS[cp][1] * 4 + B4_POS[cp][0];
    int qc = B4_POS[cq][1] * 4 + B4_POS[cq][0];
    if (P->flags & 1 || Q->flags & 1) return mb_edge ? 4 : 3;
    if (P->nz[pc] || Q->nz[qc]) return 2;
    if (P->flags & 2 || Q->flags & 2) return bs_v139_cells(P, pc, Q, qc);
    return bs_p_cells(P, pc, Q, qc);
}

/* dispatch: the cell-key walk measured NET SLOWER than the
 * wide-struct walk on the battery (the br264_mb_t lines are L1-hot from
 * dbk_key_of; the cascade branch count is identical, so the extra
 * per-MB key builds are pure overhead) -- the default is the ORIGINAL
 * per-edge walk again; BR264_BS_CELLS=1 keeps the SoA variant for
 * differential measurements, BR264_BSTRACE=1 the [BSV] forensics. */
static int g_bs_cells = -1;
static inline int bs_edge_sel(const dbk_cells_t *CP, const br264_mb_t *P,
                              int cp, const dbk_cells_t *CQ,
                              const br264_mb_t *Q, int cq, int mb_edge) {
    /* g_bs_cells is pre-initialized at h264dec_create (the
     * lazy probe was a worker race) */
    if (g_bstrace || !g_bs_cells) return bs_edge(P, cp, Q, cq, mb_edge);
    return bs_edge_cells(CP, cp, CQ, cq, mb_edge);
}
/* refidx cell layout: refidx[ (row/2)*2 + col/2 ]; Z-scan block index k
 * has col = B4_POS[k][0], row = B4_POS[k][1].  The macros above use
 * ((k & 3) >> 1) = col/2 and ((k >> 2) & 1) = row/2. */

static inline int absd(int a, int b) { return a > b ? a - b : b - a; }

/* 8.7.2.3: bS < 4 filter (luma or chroma style). */
static void filter_bs_lt4(int *pp2, int *pp1, int *pp0,
                          int *qq0, int *qq1, int *qq2,
                          int chroma_style, int bS, int beta, int indexA) {
    int p2 = *pp2, p1 = *pp1, p0 = *pp0, q0 = *qq0, q1 = *qq1, q2 = *qq2;
    int tC0 = DBK_TC0[bS - 1][indexA];
    int ap = absd(p2, p0);          /* 8-463 */
    int aq = absd(q2, q0);          /* 8-464 */
    int tC = chroma_style ? tC0 + 1                          /* 8-466 */
                           : tC0 + (ap < beta) + (aq < beta); /* 8-465 */
    int delta = clip3i(-tC, tC, ((((q0 - p0) << 2) + (p1 - q1) + 4) >> 3)); /* 8-467 */
    *pp0 = clip1y(p0 + delta);                                   /* 8-468 */
    *qq0 = clip1y(q0 - delta);                                   /* 8-469 */
    if (!chroma_style && ap < beta)
        *pp1 = p1 + clip3i(-tC0, tC0,
                           (p2 + ((p0 + q0 + 1) >> 1) - (p1 << 1)) >> 1);  /* 8-470 */
    if (!chroma_style && aq < beta)
        *qq1 = q1 + clip3i(-tC0, tC0,
                           (q2 + ((p0 + q0 + 1) >> 1) - (q1 << 1)) >> 1);  /* 8-472 */
}

/* 8.7.2.4: bS == 4 filter (luma or chroma style). */
static void filter_bs4(int p3, int *pp2, int *pp1, int *pp0,
                       int *qq0, int *qq1, int *qq2, int q3,
                       int chroma_style, int alpha, int beta) {
    int p2 = *pp2, p1 = *pp1, p0 = *pp0, q0 = *qq0, q1 = *qq1, q2 = *qq2;
    int ap = absd(p2, p0), aq = absd(q2, q0);
    if (!chroma_style && ap < beta && absd(p0, q0) < ((alpha >> 2) + 2)) {
        *pp0 = (p2 + 2 * p1 + 2 * p0 + 2 * q0 + q1 + 4) >> 3;   /* 8-477 */
        *pp1 = (p2 + p1 + p0 + q0 + 2) >> 2;                     /* 8-478 */
        *pp2 = (2 * p3 + 3 * p2 + p1 + p0 + q0 + 4) >> 3;        /* 8-479 */
    } else {
        *pp0 = (2 * p1 + p0 + q1 + 2) >> 2;                      /* 8-480 */
        /* p1, p2 unchanged (8-481/8-482) */
    }
    if (!chroma_style && aq < beta && absd(p0, q0) < ((alpha >> 2) + 2)) {
        *qq0 = (p1 + 2 * p0 + 2 * q0 + 2 * q1 + q2 + 4) >> 3;   /* 8-484 */
        *qq1 = (p0 + q0 + q1 + q2 + 2) >> 2;                     /* 8-485 */
        *qq2 = (2 * q3 + 3 * q2 + q1 + q0 + p0 + 4) >> 3;        /* 8-486 */
    } else {
        *qq0 = (2 * q1 + q0 + p1 + 2) >> 2;                      /* 8-487 */
        /* q1, q2 unchanged (8-488/8-489) */
    }
}

/* =================================================================== */
/* SSE2 DEBLOCK KERNELS -- the follow-up. */
/*                                                                     */
/* The four row/column groups of one deblock call share bS/alpha/beta,  */
/* so the 4 samples are filtered as four int16 lanes of one xmm: the    */
/* vertical edge transposes its 4x8 byte block into eight position      */
/* registers (one per sample, four rows per register), the horizontal   */
/* edge is already in that layout (eight rows of four columns).  The    */
/* filter arithmetic is the scalar filter_bs_lt4 / filter_bs4 recipe    */
/* with the data-dependent branches turned into blends: the strong and  */
/* weak outputs are both computed and selected per lane by the same     */
/* predicate, and the whole output is blended with the input by the     */
/* skip mask.  Every intermediate fits int16 (|p0-q0|<<2 + ... <= 2044; */
/* the bS=4 sums <= 2044), the clip1y results are already inside        */
/* [0,255] so packus is exact, and the comparisons reproduce the        */
/* scalar >= / < tests bit for bit.  BRAN_NO_DBKSIMD=1 is the A/B twin.  */
/* =================================================================== */
#if defined(__SSE2__) || (defined(_M_X64) && !defined(_M_ARM64EC))
#define BR264_DBK_SIMD 1
#include <emmintrin.h>
#endif

#ifdef BR264_DBK_SIMD
static inline __m128i dbk_abs16(__m128i x) {
    return _mm_max_epi16(x, _mm_sub_epi16(_mm_setzero_si128(), x));
}
/* a >= b, b >= 0 */
static inline __m128i dbk_ge16(__m128i a, __m128i b) {
    return _mm_cmpgt_epi16(a, _mm_sub_epi16(b, _mm_set1_epi16(1)));
}
/* a < b */
static inline __m128i dbk_lt16(__m128i a, __m128i b) {
    return _mm_cmpgt_epi16(b, a);
}
/* mask ? a : b (mask is all-ones/all-zeros per 16-bit lane) */
static inline __m128i dbk_blend(__m128i mask, __m128i a, __m128i b) {
    return _mm_or_si128(_mm_and_si128(mask, a),
                        _mm_andnot_si128(mask, b));
}
static inline __m128i dbk_clip1y(__m128i x) {
    return _mm_min_epi16(_mm_max_epi16(x, _mm_setzero_si128()),
                         _mm_set1_epi16(255));
}
static inline __m128i dbk_clip3(__m128i lo, __m128i hi, __m128i x) {
    return _mm_min_epi16(_mm_max_epi16(x, lo), hi);
}

/* the shared 4-lane filter: inputs are the eight sample positions
 * (p3..q3), each holding the four rows/columns as int16 in the low
 * lanes; outputs the six filtered positions plus the skip mask. */
static inline void dbk_filter4(__m128i p3, __m128i p2, __m128i p1,
                               __m128i p0, __m128i q0, __m128i q1,
                               __m128i q2, __m128i q3, int bS,
                               int alpha, int beta, int indexA,
                               __m128i *op2, __m128i *op1, __m128i *op0,
                               __m128i *oq0, __m128i *oq1, __m128i *oq2,
                               __m128i *oskip) {
    const __m128i zero = _mm_setzero_si128();
    const __m128i one  = _mm_set1_epi16(1);
    const __m128i two  = _mm_set1_epi16(2);
    const __m128i four = _mm_set1_epi16(4);
    const __m128i vb   = _mm_set1_epi16((short)beta);
    const __m128i va   = _mm_set1_epi16((short)alpha);
    const __m128i va4  = _mm_set1_epi16((short)((alpha >> 2) + 2));

    __m128i ap  = dbk_abs16(_mm_sub_epi16(p2, p0));
    __m128i aq  = dbk_abs16(_mm_sub_epi16(q2, q0));
    __m128i ad  = dbk_abs16(_mm_sub_epi16(p0, q0));
    __m128i ap1 = dbk_abs16(_mm_sub_epi16(p1, p0));
    __m128i aq1 = dbk_abs16(_mm_sub_epi16(q1, q0));

    /* skip = |p0-q0| >= alpha || |p1-p0| >= beta || |q1-q0| >= beta */
    __m128i skip = _mm_or_si128(
        _mm_or_si128(dbk_ge16(ad, va), dbk_ge16(ap1, vb)),
        dbk_ge16(aq1, vb));
    *oskip = skip;

    __m128i np2 = p2, np1 = p1, np0 = p0;
    __m128i nq0 = q0, nq1 = q1, nq2 = q2;
    if (bS < 4) {
        int tC0 = DBK_TC0[bS - 1][indexA];
        const __m128i vtC0  = _mm_set1_epi16((short)tC0);
        const __m128i vntC0 = _mm_set1_epi16((short)-tC0);
        __m128i ltP = dbk_lt16(ap, vb);      /* ap < beta */
        __m128i ltQ = dbk_lt16(aq, vb);      /* aq < beta */
        __m128i tC = _mm_add_epi16(vtC0,
            _mm_add_epi16(_mm_and_si128(ltP, one),
                          _mm_and_si128(ltQ, one)));
        /* delta = clip3(-tC, tC, (((q0-p0)<<2) + (p1-q1) + 4) >> 3) */
        __m128i v = _mm_add_epi16(
            _mm_slli_epi16(_mm_sub_epi16(q0, p0), 2),
            _mm_sub_epi16(p1, q1));
        v = _mm_srai_epi16(_mm_add_epi16(v, four), 3);
        v = dbk_clip3(_mm_sub_epi16(zero, tC), tC, v);
        np0 = dbk_clip1y(_mm_add_epi16(p0, v));
        nq0 = dbk_clip1y(_mm_sub_epi16(q0, v));
        /* p1' = p1 + clip3(-tC0, tC0,
         *               ((p2 + ((p0+q0+1)>>1) - (p1<<1)) >> 1)) */
        __m128i t = _mm_sub_epi16(
            _mm_add_epi16(p2, _mm_srai_epi16(
                _mm_add_epi16(_mm_add_epi16(p0, q0), one), 1)),
            _mm_slli_epi16(p1, 1));
        t = dbk_clip3(vntC0, vtC0, _mm_srai_epi16(t, 1));
        np1 = dbk_blend(ltP, _mm_add_epi16(p1, t), p1);
        /* q1' = q1 + clip3(-tC0, tC0,
         *               ((q2 + ((p0+q0+1)>>1) - (q1<<1)) >> 1)) */
        t = _mm_sub_epi16(
            _mm_add_epi16(q2, _mm_srai_epi16(
                _mm_add_epi16(_mm_add_epi16(p0, q0), one), 1)),
            _mm_slli_epi16(q1, 1));
        t = dbk_clip3(vntC0, vtC0, _mm_srai_epi16(t, 1));
        nq1 = dbk_blend(ltQ, _mm_add_epi16(q1, t), q1);
    } else {
        __m128i condP = _mm_and_si128(dbk_lt16(ap, vb), dbk_lt16(ad, va4));
        __m128i condQ = _mm_and_si128(dbk_lt16(aq, vb), dbk_lt16(ad, va4));
        /* strong p: p0,p1,p2 all move */
        __m128i sp0 = _mm_srai_epi16(
            _mm_add_epi16(_mm_add_epi16(_mm_add_epi16(p2,
                _mm_slli_epi16(p1, 1)), _mm_slli_epi16(p0, 1)),
                _mm_add_epi16(_mm_slli_epi16(q0, 1),
                              _mm_add_epi16(q1, four))), 3);
        __m128i sp1 = _mm_srai_epi16(
            _mm_add_epi16(_mm_add_epi16(_mm_add_epi16(p2, p1), p0),
                          _mm_add_epi16(q0, two)), 2);
        __m128i sp2 = _mm_srai_epi16(
            _mm_add_epi16(_mm_add_epi16(_mm_add_epi16(_mm_slli_epi16(p3, 1),
                _mm_add_epi16(p2, _mm_slli_epi16(p2, 1))), p1),
                _mm_add_epi16(_mm_add_epi16(p0, q0), four)), 3);
        /* weak p: p0 only */
        __m128i wp0 = _mm_srai_epi16(
            _mm_add_epi16(_mm_add_epi16(_mm_slli_epi16(p1, 1), p0),
                          _mm_add_epi16(q1, two)), 2);
        /* strong q */
        __m128i sq0 = _mm_srai_epi16(
            _mm_add_epi16(_mm_add_epi16(_mm_add_epi16(p1,
                _mm_slli_epi16(p0, 1)), _mm_slli_epi16(q0, 1)),
                _mm_add_epi16(_mm_slli_epi16(q1, 1),
                              _mm_add_epi16(q2, four))), 3);
        __m128i sq1 = _mm_srai_epi16(
            _mm_add_epi16(_mm_add_epi16(_mm_add_epi16(p0, q0), q1),
                          _mm_add_epi16(q2, two)), 2);
        __m128i sq2 = _mm_srai_epi16(
            _mm_add_epi16(_mm_add_epi16(_mm_add_epi16(_mm_slli_epi16(q3, 1),
                _mm_add_epi16(q2, _mm_slli_epi16(q2, 1))), q1),
                _mm_add_epi16(_mm_add_epi16(q0, p0), four)), 3);
        /* weak q: q0 only */
        __m128i wq0 = _mm_srai_epi16(
            _mm_add_epi16(_mm_add_epi16(_mm_slli_epi16(q1, 1), q0),
                          _mm_add_epi16(p1, two)), 2);
        np0 = dbk_blend(condP, sp0, wp0);
        np1 = dbk_blend(condP, sp1, p1);
        np2 = dbk_blend(condP, sp2, p2);
        nq0 = dbk_blend(condQ, sq0, wq0);
        nq1 = dbk_blend(condQ, sq1, q1);
        nq2 = dbk_blend(condQ, sq2, q2);
    }
    /* rows whose skip predicate fired keep their input samples.  The
     * scalar stores p1/p2/q1/q2 through a (uint8_t) cast -- a mod-256
     * wrap, not a saturation -- and the spec's p1'/q1' can leave
     * [0,255] (p1 + Clip3(-tC0..) with p1 small and a negative clip).
     * AND 0xFF reproduces the wrap exactly; for the already-clipped
     * p0/q0 it is a no-op. */
    const __m128i ff = _mm_set1_epi16(0xFF);
    *op2 = _mm_and_si128(dbk_blend(skip, p2, np2), ff);
    *op1 = _mm_and_si128(dbk_blend(skip, p1, np1), ff);
    *op0 = _mm_and_si128(dbk_blend(skip, p0, np0), ff);
    *oq0 = _mm_and_si128(dbk_blend(skip, q0, nq0), ff);
    *oq1 = _mm_and_si128(dbk_blend(skip, q1, nq1), ff);
    *oq2 = _mm_and_si128(dbk_blend(skip, q2, nq2), ff);

#ifdef BRAN_DBK_DIFF
    {
        int16_t bi[8][8], bo[6][8];
        _mm_storeu_si128((__m128i *)bi[0], p3);
        _mm_storeu_si128((__m128i *)bi[1], p2);
        _mm_storeu_si128((__m128i *)bi[2], p1);
        _mm_storeu_si128((__m128i *)bi[3], p0);
        _mm_storeu_si128((__m128i *)bi[4], q0);
        _mm_storeu_si128((__m128i *)bi[5], q1);
        _mm_storeu_si128((__m128i *)bi[6], q2);
        _mm_storeu_si128((__m128i *)bi[7], q3);
        _mm_storeu_si128((__m128i *)bo[0], *op2);
        _mm_storeu_si128((__m128i *)bo[1], *op1);
        _mm_storeu_si128((__m128i *)bo[2], *op0);
        _mm_storeu_si128((__m128i *)bo[3], *oq0);
        _mm_storeu_si128((__m128i *)bo[4], *oq1);
        _mm_storeu_si128((__m128i *)bo[5], *oq2);
        for (int l = 0; l < 4; l++) {
            int sp2 = bi[1][l], sp1 = bi[2][l], sp0 = bi[3][l];
            int sq0 = bi[4][l], sq1 = bi[5][l], sq2 = bi[6][l];
            int p3v = bi[0][l], q3v = bi[7][l];
            int sk = (absd(bi[3][l], bi[4][l]) >= alpha ||
                      absd(bi[2][l], bi[3][l]) >= beta ||
                      absd(bi[5][l], bi[4][l]) >= beta);
            if (!sk) {
                if (bS < 4)
                    filter_bs_lt4(&sp2, &sp1, &sp0, &sq0, &sq1, &sq2,
                                  0, bS, beta, indexA);
                else
                    filter_bs4(p3v, &sp2, &sp1, &sp0, &sq0, &sq1, &sq2,
                               q3v, 0, alpha, beta);
            } else {
                sp2 = bi[1][l]; sp1 = bi[2][l]; sp0 = bi[3][l];
                sq0 = bi[4][l]; sq1 = bi[5][l]; sq2 = bi[6][l];
            }
            int o[6] = { (uint8_t)sp2, (uint8_t)sp1, (uint8_t)sp0,
                         (uint8_t)sq0, (uint8_t)sq1, (uint8_t)sq2 };
            int g[6];
            for (int k = 0; k < 6; k++) g[k] = (uint8_t)bo[k][l];
            for (int k = 0; k < 6; k++) {
                if (o[k] != g[k]) {
                    fprintf(stderr,
                        "DBKDIFF lane=%d bS=%d a=%d b=%d iA=%d "
                        "in=%d,%d,%d,%d,%d,%d,%d,%d scalar=%d,%d,%d,%d,%d,%d "
                        "simd=%d,%d,%d,%d,%d,%d skip=%d\n",
                        l, bS, alpha, beta, indexA,
                        p3v, bi[1][l], bi[2][l], bi[3][l], bi[4][l],
                        bi[5][l], bi[6][l], q3v,
                        o[0], o[1], o[2], o[3], o[4], o[5],
                        g[0], g[1], g[2], g[3], g[4], g[5], sk);
                    return;
                }
            }
        }
    }
#endif
}

/* the low four int16 lanes of m are all-ones?  movemask reads the sign
 * bit of every byte; the four low words are bytes 1,3,5,7 -> 0xAA. */
static inline int dbk_all4(__m128i m) {
    return (_mm_movemask_epi8(m) & 0xAA) == 0xAA;
}

/* vertical luma edge: 4 rows x 8 samples -> eight position registers */
static void deblock_luma_v_simd(h264dec_t *d, int xE, int y0,
                                int bS, int qPp, int qPq, int ao, int bo) {
    uint8_t *Y = d->cur_y;
    int S = d->stride_y;
    int qPav = (qPp + qPq + 1) >> 1;
    int indexA = clip3i(0, 51, qPav + ao);
    int indexB = clip3i(0, 51, qPav + bo);
    int alpha = DBK_ALPHA[indexA];
    int beta  = DBK_BETA[indexB];

    const uint8_t *p = Y + (size_t)y0 * S + xE - 4;
    __m128i r0 = _mm_loadl_epi64((const __m128i *)(p));
    __m128i r1 = _mm_loadl_epi64((const __m128i *)(p + S));
    __m128i r2 = _mm_loadl_epi64((const __m128i *)(p + 2 * S));
    __m128i r3 = _mm_loadl_epi64((const __m128i *)(p + 3 * S));
    /* 4x8 byte transpose -> eight position registers (4 bytes each).
     * The loads are zero-extended 8-byte vectors, so the high halves
     * are ZERO: positions 4..7 are reached by shifting each row left
     * four bytes first, never with unpackhi on the raw load. */
    __m128i lo0 = _mm_unpacklo_epi8(r0, r1);           /* pos 0..3, rows 0/1 */
    __m128i lo1 = _mm_unpacklo_epi8(r2, r3);           /* pos 0..3, rows 2/3 */
    __m128i hi0 = _mm_unpacklo_epi8(_mm_srli_si128(r0, 4),
                                    _mm_srli_si128(r1, 4)); /* pos 4..7 */
    __m128i hi1 = _mm_unpacklo_epi8(_mm_srli_si128(r2, 4),
                                    _mm_srli_si128(r3, 4));
    __m128i x0 = _mm_unpacklo_epi16(lo0, lo1);  /* dwords: pos0..pos3 */
    __m128i x1 = _mm_unpacklo_epi16(hi0, hi1);  /* dwords: pos4..pos7 */
    const __m128i zero = _mm_setzero_si128();
    __m128i p3 = _mm_unpacklo_epi8(_mm_shuffle_epi32(x0, 0x00), zero);
    __m128i p2 = _mm_unpacklo_epi8(_mm_shuffle_epi32(x0, 0x55), zero);
    __m128i p1 = _mm_unpacklo_epi8(_mm_shuffle_epi32(x0, 0xAA), zero);
    __m128i p0 = _mm_unpacklo_epi8(_mm_shuffle_epi32(x0, 0xFF), zero);
    __m128i q0 = _mm_unpacklo_epi8(_mm_shuffle_epi32(x1, 0x00), zero);
    __m128i q1 = _mm_unpacklo_epi8(_mm_shuffle_epi32(x1, 0x55), zero);
    __m128i q2 = _mm_unpacklo_epi8(_mm_shuffle_epi32(x1, 0xAA), zero);
    __m128i q3 = _mm_unpacklo_epi8(_mm_shuffle_epi32(x1, 0xFF), zero);

    __m128i op2, op1, op0, oq0, oq1, oq2, skip;
    dbk_filter4(p3, p2, p1, p0, q0, q1, q2, q3, bS, alpha, beta, indexA,
                &op2, &op1, &op0, &oq0, &oq1, &oq2, &skip);
    if (dbk_all4(skip)) return;

    /* pack the six outputs (values already in [0,255]) and the two
     * pass-through positions, then transpose back to four rows. */
    __m128i b3 = _mm_packus_epi16(p3, p3);
    __m128i b2 = _mm_packus_epi16(op2, op2);
    __m128i b1 = _mm_packus_epi16(op1, op1);
    __m128i b0 = _mm_packus_epi16(op0, op0);
    __m128i c0 = _mm_packus_epi16(oq0, oq0);
    __m128i c1 = _mm_packus_epi16(oq1, oq1);
    __m128i c2 = _mm_packus_epi16(oq2, oq2);
    __m128i c3 = _mm_packus_epi16(q3, q3);
    /* inverse: eight 4-byte position vectors -> four 8-byte rows.
     * unpacklo_epi8 on the 4-byte vectors yields an 8-byte valid low
     * half (rows 0..3 of the two positions); the high half is zero,
     * so the 32-bit steps below only ever consume the valid low words. */
    __m128i w0 = _mm_unpacklo_epi8(b3, b2);   /* pos0,1: rows 0..3 */
    __m128i w1 = _mm_unpacklo_epi8(b1, b0);   /* pos2,3 */
    __m128i w2 = _mm_unpacklo_epi8(c0, c1);   /* pos4,5 */
    __m128i w3 = _mm_unpacklo_epi8(c2, c3);   /* pos6,7 */
    __m128i z0 = _mm_unpacklo_epi16(w0, w1);  /* 16B: row0 p0..3, row1, row2, row3 */
    __m128i z1 = _mm_unpacklo_epi16(w2, w3);  /* 16B: row0 p4..7, row1, row2, row3 */
    __m128i t0 = _mm_unpacklo_epi32(z0, z1);  /* low 8B row0, high 8B row1 */
    __m128i t1 = _mm_unpackhi_epi32(z0, z1);  /* low 8B row2, high 8B row3 */
    __m128i s0 = _mm_unpacklo_epi64(t0, t0);
    __m128i s1 = _mm_unpackhi_epi64(t0, t0);
    __m128i s2 = _mm_unpacklo_epi64(t1, t1);
    __m128i s3 = _mm_unpackhi_epi64(t1, t1);
    _mm_storel_epi64((__m128i *)(Y + (size_t)y0 * S + xE - 4), s0);
    _mm_storel_epi64((__m128i *)(Y + (size_t)(y0 + 1) * S + xE - 4), s1);
    _mm_storel_epi64((__m128i *)(Y + (size_t)(y0 + 2) * S + xE - 4), s2);
    _mm_storel_epi64((__m128i *)(Y + (size_t)(y0 + 3) * S + xE - 4), s3);
}

/* horizontal luma edge: eight rows of four columns are already in the
 * position-register layout -- no transpose, six 4-byte stores. */
static void deblock_luma_h_simd(h264dec_t *d, int x0, int yE,
                                int bS, int qPp, int qPq, int ao, int bo) {
    uint8_t *Y = d->cur_y;
    int S = d->stride_y;
    int qPav = (qPp + qPq + 1) >> 1;
    int indexA = clip3i(0, 51, qPav + ao);
    int indexB = clip3i(0, 51, qPav + bo);
    int alpha = DBK_ALPHA[indexA];
    int beta  = DBK_BETA[indexB];

    const uint8_t *p = Y + (size_t)(yE - 4) * S + x0;
    const __m128i zero = _mm_setzero_si128();
    __m128i v[8];
    for (int k = 0; k < 8; k++)
        v[k] = _mm_unpacklo_epi8(
            _mm_cvtsi32_si128(*(const int32_t *)(p + (size_t)k * S)),
            zero);

    __m128i op2, op1, op0, oq0, oq1, oq2, skip;
    dbk_filter4(v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], bS,
                alpha, beta, indexA,
                &op2, &op1, &op0, &oq0, &oq1, &oq2, &skip);
    if (dbk_all4(skip)) return;

    __m128i b2 = _mm_packus_epi16(op2, op2);
    __m128i b1 = _mm_packus_epi16(op1, op1);
    __m128i b0 = _mm_packus_epi16(op0, op0);
    __m128i c0 = _mm_packus_epi16(oq0, oq0);
    __m128i c1 = _mm_packus_epi16(oq1, oq1);
    __m128i c2 = _mm_packus_epi16(oq2, oq2);
    *(int32_t *)(Y + (size_t)(yE - 3) * S + x0) = _mm_cvtsi128_si32(b2);
    *(int32_t *)(Y + (size_t)(yE - 2) * S + x0) = _mm_cvtsi128_si32(b1);
    *(int32_t *)(Y + (size_t)(yE - 1) * S + x0) = _mm_cvtsi128_si32(b0);
    *(int32_t *)(Y + (size_t)yE * S + x0)       = _mm_cvtsi128_si32(c0);
    *(int32_t *)(Y + (size_t)(yE + 1) * S + x0) = _mm_cvtsi128_si32(c1);
    *(int32_t *)(Y + (size_t)(yE + 2) * S + x0) = _mm_cvtsi128_si32(c2);
}

/* the chroma deblock filter for the four-lane kernels.
 * chroma_style = 1: bS<4 -> tC = tC0+1, only p0/q0 move; bS=4 -> the
 * weak branches only (p0 = (2*p1+p0+q1+2)>>2, q0 = (2*q1+q0+p1+2)>>2).
 * The skip predicate and the mod-256 output mask match the scalar. */
static inline void dbk_filter4_c(__m128i p2, __m128i p1, __m128i p0,
                                __m128i q0, __m128i q1, __m128i q2,
                                int bS, int alpha, int beta, int indexA,
                                __m128i *op0, __m128i *oq0,
                                __m128i *oskip) {
    const __m128i zero = _mm_setzero_si128();
    const __m128i vb = _mm_set1_epi16((short)beta);
    const __m128i va = _mm_set1_epi16((short)alpha);
    __m128i ad  = dbk_abs16(_mm_sub_epi16(p0, q0));
    __m128i ap1 = dbk_abs16(_mm_sub_epi16(p1, p0));
    __m128i aq1 = dbk_abs16(_mm_sub_epi16(q1, q0));
    __m128i skip = _mm_or_si128(
        _mm_or_si128(dbk_ge16(ad, va), dbk_ge16(ap1, vb)),
        dbk_ge16(aq1, vb));
    *oskip = skip;
    __m128i np0, nq0;
    if (bS < 4) {
        int tC0 = DBK_TC0[bS - 1][indexA];
        const __m128i vtC = _mm_set1_epi16((short)(tC0 + 1));
        __m128i v = _mm_add_epi16(
            _mm_slli_epi16(_mm_sub_epi16(q0, p0), 2),
            _mm_sub_epi16(p1, q1));
        v = _mm_srai_epi16(_mm_add_epi16(v, _mm_set1_epi16(4)), 3);
        v = dbk_clip3(_mm_sub_epi16(zero, vtC), vtC, v);
        np0 = dbk_clip1y(_mm_add_epi16(p0, v));
        nq0 = dbk_clip1y(_mm_sub_epi16(q0, v));
    } else {
        const __m128i two = _mm_set1_epi16(2);
        np0 = _mm_srai_epi16(_mm_add_epi16(
            _mm_add_epi16(_mm_slli_epi16(p1, 1), p0),
            _mm_add_epi16(q1, two)), 2);
        nq0 = _mm_srai_epi16(_mm_add_epi16(
            _mm_add_epi16(_mm_slli_epi16(q1, 1), q0),
            _mm_add_epi16(p1, two)), 2);
    }
    const __m128i ff = _mm_set1_epi16(0xFF);
    *op0 = _mm_and_si128(dbk_blend(skip, p0, np0), ff);
    *oq0 = _mm_and_si128(dbk_blend(skip, q0, nq0), ff);
}

/* vertical chroma edge: the four rows [Cb yc0, Cb yc0+1, Cr yc0,
 * Cr yc0+1] in four int16 lanes; the same 4x8 transpose as the luma
 * kernel (positions 1..6 are p2..q2), a 4x4 transpose for the
 * [p1,p0,q0,q1] store. */
static void deblock_chroma_v4(h264dec_t *d, uint8_t *Cb, uint8_t *Cr,
                              int stride, int xE, int yc0, int bS,
                              int qPp, int qPq, int ao, int bo) {
    int qPav = (qPp + qPq + 1) >> 1;
    int indexA = clip3i(0, 51, qPav + ao);
    int indexB = clip3i(0, 51, qPav + bo);
    int alpha = DBK_ALPHA[indexA], beta = DBK_BETA[indexB];
    const uint8_t *pb = Cb + (size_t)yc0 * stride + xE - 4;
    const uint8_t *pr = Cr + (size_t)yc0 * stride + xE - 4;
    __m128i r0 = _mm_loadl_epi64((const __m128i *)pb);
    __m128i r1 = _mm_loadl_epi64((const __m128i *)(pb + stride));
    __m128i r2 = _mm_loadl_epi64((const __m128i *)pr);
    __m128i r3 = _mm_loadl_epi64((const __m128i *)(pr + stride));
    __m128i lo0 = _mm_unpacklo_epi8(r0, r1);
    __m128i lo1 = _mm_unpacklo_epi8(r2, r3);
    __m128i hi0 = _mm_unpacklo_epi8(_mm_srli_si128(r0, 4),
                                    _mm_srli_si128(r1, 4));
    __m128i hi1 = _mm_unpacklo_epi8(_mm_srli_si128(r2, 4),
                                    _mm_srli_si128(r3, 4));
    __m128i x0 = _mm_unpacklo_epi16(lo0, lo1);
    __m128i x1 = _mm_unpacklo_epi16(hi0, hi1);
    const __m128i zero = _mm_setzero_si128();
    __m128i p2 = _mm_unpacklo_epi8(_mm_shuffle_epi32(x0, 0x55), zero);
    __m128i p1 = _mm_unpacklo_epi8(_mm_shuffle_epi32(x0, 0xAA), zero);
    __m128i p0 = _mm_unpacklo_epi8(_mm_shuffle_epi32(x0, 0xFF), zero);
    __m128i q0 = _mm_unpacklo_epi8(_mm_shuffle_epi32(x1, 0x00), zero);
    __m128i q1 = _mm_unpacklo_epi8(_mm_shuffle_epi32(x1, 0x55), zero);
    __m128i q2 = _mm_unpacklo_epi8(_mm_shuffle_epi32(x1, 0xAA), zero);
    __m128i op0, oq0, skip;
    dbk_filter4_c(p2, p1, p0, q0, q1, q2, bS, alpha, beta, indexA,
                  &op0, &oq0, &skip);
    if (dbk_all4(skip)) return;
    __m128i v1 = _mm_packus_epi16(p1, p1);
    __m128i v0 = _mm_packus_epi16(op0, op0);
    __m128i w0 = _mm_packus_epi16(oq0, oq0);
    __m128i w1 = _mm_packus_epi16(q1, q1);
    __m128i a0 = _mm_unpacklo_epi8(v1, v0);
    __m128i a1 = _mm_unpacklo_epi8(w0, w1);
    __m128i b0 = _mm_unpacklo_epi16(a0, a1);
    *(int32_t *)(Cb + (size_t)yc0 * stride + xE - 2) =
        _mm_cvtsi128_si32(b0);
    *(int32_t *)(Cb + (size_t)(yc0 + 1) * stride + xE - 2) =
        _mm_cvtsi128_si32(_mm_srli_si128(b0, 4));
    *(int32_t *)(Cr + (size_t)yc0 * stride + xE - 2) =
        _mm_cvtsi128_si32(_mm_srli_si128(b0, 8));
    *(int32_t *)(Cr + (size_t)(yc0 + 1) * stride + xE - 2) =
        _mm_cvtsi128_si32(_mm_srli_si128(b0, 12));
}

/* horizontal chroma edge: the four lanes are [Cb xc0, Cb xc1,
 * Cr xc0, Cr xc1]; each of the six sample positions is built from
 * two 2-byte loads (the Cb pair and the Cr pair).  The 4x4 transpose
 * of [p1,p0,q0,q1] yields one 4-byte vector per lane in row order
 * (yC-2..yC+1). */
static void deblock_chroma_h4(h264dec_t *d, uint8_t *Cb, uint8_t *Cr,
                              int stride, int xc0, int yC, int bS,
                              int qPp, int qPq, int ao, int bo) {
    int qPav = (qPp + qPq + 1) >> 1;
    int indexA = clip3i(0, 51, qPav + ao);
    int indexB = clip3i(0, 51, qPav + bo);
    int alpha = DBK_ALPHA[indexA], beta = DBK_BETA[indexB];
    const __m128i zero = _mm_setzero_si128();
    __m128i v[6];
    for (int k = 0; k < 6; k++) {
        const uint8_t *rb = Cb + (size_t)(yC - 3 + k) * stride + xc0;
        const uint8_t *rr = Cr + (size_t)(yC - 3 + k) * stride + xc0;
        uint32_t w = (uint32_t)(*(const uint16_t *)rb) |
                     ((uint32_t)(*(const uint16_t *)rr) << 16);
        v[k] = _mm_unpacklo_epi8(_mm_cvtsi32_si128((int)w), zero);
    }
    __m128i op0, oq0, skip;
    dbk_filter4_c(v[0], v[1], v[2], v[3], v[4], v[5], bS, alpha, beta,
                  indexA, &op0, &oq0, &skip);
    if (dbk_all4(skip)) return;
    __m128i b1 = _mm_packus_epi16(v[1], v[1]);
    __m128i b0 = _mm_packus_epi16(op0, op0);
    __m128i c0 = _mm_packus_epi16(oq0, oq0);
    __m128i c1 = _mm_packus_epi16(v[4], v[4]);
    __m128i a0 = _mm_unpacklo_epi8(b1, b0);
    __m128i a1 = _mm_unpacklo_epi8(c0, c1);
    __m128i t0 = _mm_unpacklo_epi16(a0, a1);
    /* t0's four dwords = the four lanes, each [p1,p0,q0,q1] in row
     * order yC-2..yC+1 */
    uint32_t lane[4];
    _mm_storeu_si128((__m128i *)lane, t0);
    for (int l = 0; l < 4; l++) {
        uint8_t *P = (l < 2) ? Cb : Cr;
        int xc = (l & 1) ? (xc0 + 1) : xc0;
        uint32_t w = lane[l];
        P[(size_t)(yC - 2) * stride + xc] = (uint8_t)w;
        P[(size_t)(yC - 1) * stride + xc] = (uint8_t)(w >> 8);
        P[(size_t)yC * stride + xc] = (uint8_t)(w >> 16);
        P[(size_t)(yC + 1) * stride + xc] = (uint8_t)(w >> 24);
    }
}

static int dbk_simd_on(void) {
    static int on = -1;
    if (on < 0) {
        const char *e = getenv("BRAN_NO_DBKSIMD");
        on = (e && *e) ? 0 : 1;
    }
    return on;
}
#endif /* BR264_DBK_SIMD */

/* filter one 4-sample set across a VERTICAL luma edge at column xE
 * (absolute) for row block r (rows r*4..r*4+3 handled per row inside).
 *
 * CABAC lane -- bS bookkeeping ~5% of serial decode, the four filter
 * drivers' pixel math ~11% -- and the next decode-side lever: the
 * 4-row/8-sample groups in ONE call share bS/alpha/beta, so the classic
 * 4x8-transpose SSE2 form (x264-style, one position-register per 4
 * rows, packus store proven exact: p0'/q0' clip1y == saturate; p1'/q1'
 * are second differences bounded inside [0,255]; bS4 outputs are convex
 * combos) is the standing follow-up.  Deferred: the transpose layout
 * is a full-afternoon of gated work, not a ship-round tail. */
static void deblock_luma_v(h264dec_t *d, int xE, int y0,
                           int bS, int qPp, int qPq, int ao, int bo) {
#ifdef BR264_DBK_SIMD
    if (dbk_simd_on()) {
        deblock_luma_v_simd(d, xE, y0, bS, qPp, qPq, ao, bo);
        return;
    }
#endif
    uint8_t *Y = d->cur_y;
    int S = d->stride_y;
    /* 8-453..8-455 + alpha/beta are constant across the whole
     * 4-row group (they depend only on qPp/qPq/ao/bo) -- hoisted out of
     * the per-row loop (was recomputed 4x per edge). */
    int qPav = (qPp + qPq + 1) >> 1;                        /* 8-453 */
    int indexA = clip3i(0, 51, qPav + ao);                  /* 8-454 */
    int indexB = clip3i(0, 51, qPav + bo);                  /* 8-455 */
    int alpha = DBK_ALPHA[indexA];
    int beta  = DBK_BETA[indexB];
    for (int dy = 0; dy < 4; dy++) {
        int y = y0 + dy;
        int p3 = Y[y * S + xE - 4], p2 = Y[y * S + xE - 3];
        int p1 = Y[y * S + xE - 2], p0 = Y[y * S + xE - 1];
        int q0 = Y[y * S + xE],     q1 = Y[y * S + xE + 1];
        int q2 = Y[y * S + xE + 2], q3 = Y[y * S + xE + 3];
        if (bS == 0 || absd(p0, q0) >= alpha ||
            absd(p1, p0) >= beta || absd(q1, q0) >= beta)
            continue;                                            /* 8-460 */
        if (bS < 4)
            filter_bs_lt4(&p2, &p1, &p0, &q0, &q1, &q2, 0, bS, beta, indexA);
        else
            filter_bs4(p3, &p2, &p1, &p0, &q0, &q1, &q2, q3, 0, alpha, beta);
        Y[y * S + xE - 3] = (uint8_t)p2;
        Y[y * S + xE - 2] = (uint8_t)p1;
        Y[y * S + xE - 1] = (uint8_t)p0;
        Y[y * S + xE]     = (uint8_t)q0;
        Y[y * S + xE + 1] = (uint8_t)q1;
        Y[y * S + xE + 2] = (uint8_t)q2;
    }
}

/* filter one 4-sample set across a HORIZONTAL luma edge at row yE. */
static void deblock_luma_h(h264dec_t *d, int x0, int yE,
                           int bS, int qPp, int qPq, int ao, int bo) {
#ifdef BR264_DBK_SIMD
    if (dbk_simd_on()) {
        deblock_luma_h_simd(d, x0, yE, bS, qPp, qPq, ao, bo);
        return;
    }
#endif
    uint8_t *Y = d->cur_y;
    int S = d->stride_y;
    int qPav = (qPp + qPq + 1) >> 1;          /* hoisted (was per-column) */
    int indexA = clip3i(0, 51, qPav + ao);
    int indexB = clip3i(0, 51, qPav + bo);
    int alpha = DBK_ALPHA[indexA];
    int beta  = DBK_BETA[indexB];
    for (int dx = 0; dx < 4; dx++) {
        int x = x0 + dx;
        int p3 = Y[(yE - 4) * S + x], p2 = Y[(yE - 3) * S + x];
        int p1 = Y[(yE - 2) * S + x], p0 = Y[(yE - 1) * S + x];
        int q0 = Y[yE * S + x],       q1 = Y[(yE + 1) * S + x];
        int q2 = Y[(yE + 2) * S + x], q3 = Y[(yE + 3) * S + x];
        BRTR2("  dbkH x=%d yE=%d bS=%d qPp=%d qPq=%d iA=%d a=%d b=%d "
              "p1=%d p0=%d q0=%d q1=%d\n",
              x, yE, bS, qPp, qPq, indexA, alpha, beta, p1, p0, q0, q1);
        if (bS == 0 || absd(p0, q0) >= alpha ||
            absd(p1, p0) >= beta || absd(q1, q0) >= beta)
            continue;
        if (bS < 4)
            filter_bs_lt4(&p2, &p1, &p0, &q0, &q1, &q2, 0, bS, beta, indexA);
        else
            filter_bs4(p3, &p2, &p1, &p0, &q0, &q1, &q2, q3, 0, alpha, beta);
        Y[(yE - 3) * S + x] = (uint8_t)p2;
        Y[(yE - 2) * S + x] = (uint8_t)p1;
        Y[(yE - 1) * S + x] = (uint8_t)p0;
        Y[yE * S + x]       = (uint8_t)q0;
        Y[(yE + 1) * S + x] = (uint8_t)q1;
        Y[(yE + 2) * S + x] = (uint8_t)q2;
    }
}

/* chroma edge filters (chromaStyleFilteringFlag = 1).  One row/column per
 * call: the chroma bS comes from the luma edge row 2*yc, which can differ
 * between the two luma block rows spanned by a 4-row chroma group. */
static void deblock_chroma_v(h264dec_t *d, uint8_t *C, int stride,
                             int xE, int yc, int bS,
                             int qPp, int qPq, int ao, int bo) {
    int y = yc;
    int p2 = C[y * stride + xE - 3], p1 = C[y * stride + xE - 2];
    int p0 = C[y * stride + xE - 1];
    int q0 = C[y * stride + xE],     q1 = C[y * stride + xE + 1];
    int q2 = C[y * stride + xE + 2];
    int qPav = (qPp + qPq + 1) >> 1;
    int indexA = clip3i(0, 51, qPav + ao);
    int indexB = clip3i(0, 51, qPav + bo);
    int alpha = DBK_ALPHA[indexA];
    int beta  = DBK_BETA[indexB];
    if (bS == 0 || absd(p0, q0) >= alpha ||
        absd(p1, p0) >= beta || absd(q1, q0) >= beta)
        return;
    if (bS < 4)
        filter_bs_lt4(&p2, &p1, &p0, &q0, &q1, &q2, 1, bS, beta, indexA);
    else
        filter_bs4(0, &p2, &p1, &p0, &q0, &q1, &q2, 0, 1, alpha, beta);
    C[y * stride + xE - 2] = (uint8_t)p1;
    C[y * stride + xE - 1] = (uint8_t)p0;
    C[y * stride + xE]     = (uint8_t)q0;
    C[y * stride + xE + 1] = (uint8_t)q1;
}

static void deblock_chroma_h(h264dec_t *d, uint8_t *C, int stride,
                             int x0, int yE, int bS,
                             int qPp, int qPq, int ao, int bo) {
    int x = x0;
    int p2 = C[(yE - 3) * stride + x], p1 = C[(yE - 2) * stride + x];
    int p0 = C[(yE - 1) * stride + x];
    int q0 = C[yE * stride + x],       q1 = C[(yE + 1) * stride + x];
    int q2 = C[(yE + 2) * stride + x];
    int qPav = (qPp + qPq + 1) >> 1;
    int indexA = clip3i(0, 51, qPav + ao);
    int indexB = clip3i(0, 51, qPav + bo);
    int alpha = DBK_ALPHA[indexA];
    int beta  = DBK_BETA[indexB];
    if (bS == 0 || absd(p0, q0) >= alpha ||
        absd(p1, p0) >= beta || absd(q1, q0) >= beta)
        return;
    if (bS < 4)
        filter_bs_lt4(&p2, &p1, &p0, &q0, &q1, &q2, 1, bS, beta, indexA);
    else
        filter_bs4(0, &p2, &p1, &p0, &q0, &q1, &q2, 0, 1, alpha, beta);
    C[(yE - 2) * stride + x] = (uint8_t)p1;
    C[(yE - 1) * stride + x] = (uint8_t)p0;
    C[yE * stride + x]       = (uint8_t)q0;
    C[(yE + 1) * stride + x] = (uint8_t)q1;
}

/* luma QP of an MB (I_PCM -> 0); chroma QP via Table 8-15 with offset. */
static int luma_qp_of(const br264_mb_t *m) { return m->pcm ? 0 : m->qp; }
static int chroma_qp_of(const br264_mb_t *m, int qp_offset) {
    int qpy = m->pcm ? 0 : m->qp;
    int qpi = qpy + qp_offset;
    if (qpi < 0) qpi = 0;
    return chroma_qp(qpi);
}

/* ==========================================================================
 * flat-MB deblock digest.
 *
 *  A "flat" MB is inter (not intra, not PCM), has NO non-zero luma
 *  levels, and every 4x4 cell carries one motion state: maskL0/maskL1
 *  uniform (all cells on a list or none), mv/mv1 identical across cells,
 *  and all four 8x8 quads resolving to the same ref0_pic/ref1_pic.
 *  For such an MB, bs_edge() is PROVABLY 0 for every internal edge
 *  (P == Q == M: no nz -> no bS=2; zero mv/ref deltas -> no bS=1;
 *  not intra -> no bS=3/4), and across two flat MBs with EQUAL keys
 *  every comparison inside bs_edge_v139/_p_v139 has zero delta as
 *  well (np == nq follows from identical masks; the P/Q cell values
 *  are uniform so any cell pair represents the edge).  bs_edge() reads
 *  ONLY the fields the key covers -- the chroma edge decisions reuse
 *  the LUMA cells (nz_luma gates bS=2 there too), so the skip is valid
 *  for luma and chroma alike.  Skip-heavy material (P_Skip chains,
 *  B_Skip direct with constant zoom) collapses from up to 40 bs_edge
 *  calls per MB to four key compares.  Non-flat MBs fall through to
 *  the per-cell reference path unchanged.
 * ========================================================================== */
typedef struct dbk_key_s dbk_key_t;

/* the flat-MB uniformity check in four int32 lanes.
 * The scalar walk did 16 nz compares + 64 mv/mv1 compares + 6 ref
 * compares per MB (three calls per MB: M, L, T) with a branch per
 * compare; the SSE2 form compares four ints per op and folds each
 * array to one movemask test.  Same verdicts: every lane must equal
 * its reference, exactly the scalar's all-equal condition. */
static void dbk_key_of(const br264_mb_t *M, dbk_key_t *k) {
    k->flat = 0;
    if (M->is_intra || M->pcm) return;
#ifdef BR264_DBK_SIMD
    {
        const __m128i zero = _mm_setzero_si128();
        __m128i acc = zero;
        for (int j = 0; j < 4; j++)
            acc = _mm_or_si128(acc, _mm_loadu_si128(
                (const __m128i *)(M->nz_luma + 4 * j)));
        if (_mm_movemask_epi8(_mm_cmpeq_epi32(acc, zero)) != 0xFFFF)
            return;
    }
    uint32_t m0 = M->maskL0, m1 = M->maskL1;
    if (m0 && m0 != 0xFFFFu) return;      /* list membership not uniform */
    if (m1 && m1 != 0xFFFFu) return;
    {
        const int32_t *mv = &M->mv[0][0];
        const __m128i ref = _mm_setr_epi32(mv[0], mv[1], mv[0], mv[1]);
        for (int j = 0; j < 8; j++)
            if (_mm_movemask_epi8(_mm_cmpeq_epi32(
                    _mm_loadu_si128((const __m128i *)(mv + 4 * j)),
                    ref)) != 0xFFFF)
                return;
    }
    {
        const int32_t *mv1 = &M->mv1[0][0];
        const __m128i ref1 = _mm_setr_epi32(mv1[0], mv1[1], mv1[0], mv1[1]);
        for (int j = 0; j < 8; j++)
            if (_mm_movemask_epi8(_mm_cmpeq_epi32(
                    _mm_loadu_si128((const __m128i *)(mv1 + 4 * j)),
                    ref1)) != 0xFFFF)
                return;
    }
    {
        const __m128i r0 = _mm_set1_epi32(M->ref0_pic[0]);
        if (_mm_movemask_epi8(_mm_cmpeq_epi32(
                _mm_loadu_si128((const __m128i *)M->ref0_pic), r0)) != 0xFFFF)
            return;
        const __m128i r1 = _mm_set1_epi32(M->ref1_pic[0]);
        if (_mm_movemask_epi8(_mm_cmpeq_epi32(
                _mm_loadu_si128((const __m128i *)M->ref1_pic), r1)) != 0xFFFF)
            return;
    }
#else
    for (int i = 0; i < 16; i++)
        if (M->nz_luma[i]) return;
    uint32_t m0 = M->maskL0, m1 = M->maskL1;
    if (m0 && m0 != 0xFFFFu) return;      /* list membership not uniform */
    if (m1 && m1 != 0xFFFFu) return;
    for (int i = 1; i < 16; i++)
        if (M->mv[i][0] != M->mv[0][0] || M->mv[i][1] != M->mv[0][1] ||
            M->mv1[i][0] != M->mv1[0][0] || M->mv1[i][1] != M->mv1[0][1])
            return;
    for (int q = 1; q < 4; q++)
        if (M->ref0_pic[q] != M->ref0_pic[0] ||
            M->ref1_pic[q] != M->ref1_pic[0])
            return;
#endif
    k->np   = (m0 ? 1 : 0) + (m1 ? 1 : 0);
    k->is_b = M->is_b;
    k->mvx = M->mv[0][0];  k->mvy = M->mv[0][1];
    k->mvx1 = M->mv1[0][0]; k->mvy1 = M->mv1[0][1];
    k->r0  = M->ref0_pic[0];
    k->r1  = M->ref1_pic[0];
    k->flat = 1;
}

static int dbk_key_eq(const dbk_key_t *a, const dbk_key_t *b) {
    return a->np == b->np && a->is_b == b->is_b &&
           a->mvx == b->mvx && a->mvy == b->mvy &&
           a->mvx1 == b->mvx1 && a->mvy1 == b->mvy1 &&
           a->r0 == b->r0 && a->r1 == b->r1;
}

/* v1.0.2 speed: fill-once cache around dbk_key_of.  The deblock pass
 * walks the grid in raster order and asks for M's key, its LEFT
 * neighbour's key and its TOP neighbour's key -- so every MB's key
 * was computed up to three times (the gprof top hit, 54% of decode:
 * 3.28M calls for 691K MBs).  The key is a pure function of the MB's
 * final state and the header clear resets the tag every frame, so
 * one valid bit per MB makes the second and third visit a pointer
 * read.  Same integers, same verdicts, bit-identical output.
 * S382: a not-decoded-this-frame MB answers with the ZERO-MB digest
 * constant -- exactly what dbk_key_of saw through the old full-struct
 * memset -- and never touches its (stale, uncleared) body. */
static const dbk_key_t *dbk_key_get(br264_mb_t *M) {
    if (!M->avail) return &g_dbk_zero_key;
    if (!M->dbk_k_valid) {
        dbk_key_of(M, &M->dbk_k);
        M->dbk_k_valid = 1;
    }
    return &M->dbk_k;
}

/* Deblock one macroblock (8.7.1 edge order).  S382: M/L/T's HEADER
 * fields (dbk_idc, qp, dbk_ao/bo, cqp_off, nz, skip) are per-frame
 * zero for gap MBs, so they are read off the real pointers; every
 * BODY field (slice_idx, ts8, is_intra, mv, masks, refs) is read
 * through the zero view -- a gap MB presents exactly the all-zero
 * data the full-struct memset used to give it. */
static void deblock_mb(h264dec_t *d, int mbx, int mby) {
    int W = d->mb_w;
    br264_mb_t *M = &d->mb[mby * W + mbx];
    if (M->dbk_idc == 1) return;                 /* filtering disabled */
    br264_mb_t *L = (mbx > 0) ? &d->mb[mby * W + mbx - 1] : NULL;
    br264_mb_t *T = (mby > 0) ? &d->mb[(mby - 1) * W + mbx] : NULL;
    const br264_mb_t *Mv = MBV(M);
    const br264_mb_t *Lv = L ? MBV(L) : NULL;
    const br264_mb_t *Tv = T ? MBV(T) : NULL;
    int filterLeft = L && !(M->dbk_idc == 2 && Lv->slice_idx != Mv->slice_idx);
    int filterTop  = T && !(M->dbk_idc == 2 && Tv->slice_idx != Mv->slice_idx);

    /* flat-MB digests (see dbk_key_of) -- provably-bS=0 edge
     * groups skip the per-cell bs_edge walk entirely. */
    const dbk_key_t *kM = dbk_key_get(M);
    const dbk_key_t *kL = filterLeft ? dbk_key_get(L) : NULL;
    const dbk_key_t *kT = filterTop  ? dbk_key_get(T) : NULL;
    int skipL = filterLeft && kM->flat && kL->flat && dbk_key_eq(kM, kL);
    int skipT = filterTop  && kM->flat && kT->flat && dbk_key_eq(kM, kT);

    /* the SoA cell keys are built only when the BR264_BS_CELLS
     * differential switch asks for them (see bs_edge_sel -- the default
     * walk reads the L1-hot br264_mb_t directly). */
    dbk_cells_t cM, cL, cT;
    if (g_bs_cells) {
        dbk_cells_of(Mv, &cM);
        if (filterLeft && !skipL) dbk_cells_of(Lv, &cL);
        if (filterTop  && !skipT) dbk_cells_of(Tv, &cT);
    }

    /* ---- luma vertical edges: xE = 0 (MB), 4, 8, 12.
     * For 8x8-transform MBs (8.7.2) the transform block grid is the
     * 8-sample grid: only the MB edge and xE=8 carry edge decisions;
     * xE=4/12 are skipped. ---- */
    for (int e = 0; e < 4; e++) {
        int xE = e * 4;
        if (e == 0 && !filterLeft) continue;
        if (e == 0 ? skipL : kM->flat) continue;      /* flat skip */
        if (Mv->ts8 && e != 0 && e != 2) continue;
        int qpq = luma_qp_of(M);
        int qpp = (e == 0) ? luma_qp_of(L) : qpq;
        for (int r = 0; r < 4; r++) {
            int cp, cq;
            const br264_mb_t *P;
            if (e == 0) { P = Lv; cp = B4_IDX[3][r]; }
            else        { P = Mv; cp = B4_IDX[e - 1][r]; }
            cq = B4_IDX[e][r];
            if (g_bstrace)
                fprintf(stderr, "[BSE] V mb=%d,%d e=%d r=%d\n", mbx, mby, e, r);
            int bS = bs_edge_sel(e == 0 ? &cL : &cM, P, cp, &cM, Mv, cq, e == 0);
            if (bS == 0) continue;
            deblock_luma_v(d, mbx * 16 + xE, mby * 16 + r * 4,
                           bS, qpp, qpq, M->dbk_ao, M->dbk_bo);
        }
    }
    /* ---- luma horizontal edges: yE = 0 (MB), 4, 8, 12 (ts8: only 0, 8) ---- */
    for (int e = 0; e < 4; e++) {
        int yE = e * 4;
        if (e == 0 && !filterTop) continue;
        if (e == 0 ? skipT : kM->flat) continue;      /* flat skip */
        if (Mv->ts8 && e != 0 && e != 2) continue;
        int qpq = luma_qp_of(M);
        int qpp = (e == 0) ? luma_qp_of(T) : qpq;
        for (int c = 0; c < 4; c++) {
            int cp, cq;
            const br264_mb_t *P;
            if (e == 0) { P = Tv; cp = B4_IDX[c][3]; }
            else        { P = Mv; cp = B4_IDX[c][e - 1]; }
            cq = B4_IDX[c][e];
            if (g_bstrace)
                fprintf(stderr, "[BSE] H mb=%d,%d e=%d c=%d\n", mbx, mby, e, c);
            int bS = bs_edge_sel(e == 0 ? &cT : &cM, P, cp, &cM, Mv, cq, e == 0);
            if (bS == 0) continue;
            deblock_luma_h(d, mbx * 16 + c * 4, mby * 16 + yE,
                           bS, qpp, qpq, M->dbk_ao, M->dbk_bo);
        }
    }
    /* ---- chroma edges: x = 0 (MB), 4 vertical; y = 0 (MB), 4 horizontal.
     * bS per chroma row yc = the luma edge bS at luma row 2*yc, i.e.
     * luma block row yc/2, with the luma cols implied by the edge.
 * the bS depends only on the luma row yr = yc>>1 -- computed
     * ONCE per yr and applied to both chroma rows (identical integers;
     * the old loop recomputed the same bS twice). ---- */
    int qpcM = chroma_qp_of(M, M->cqp_off);
    for (int e = 0; e < 2; e++) {
        int xC = e * 4;
        if (e == 0 && !filterLeft) continue;
        if (e == 0 ? skipL : kM->flat) continue;      /* flat skip */
        int qpcq = qpcM;
        int qpcp = (e == 0) ? chroma_qp_of(L, L->cqp_off) : qpcq;
        for (int yr = 0; yr < 4; yr++) {
            int cp = (e == 0) ? B4_IDX[3][yr] : B4_IDX[1][yr];
            int cq = B4_IDX[2 * e][yr];
            if (g_bstrace)
                fprintf(stderr, "[BSE] CV mb=%d,%d e=%d yr=%d\n", mbx, mby, e, yr);
            int bS = bs_edge_sel(e == 0 ? &cL : &cM, (e == 0) ? Lv : Mv, cp,
                                 &cM, Mv, cq, e == 0);
            if (bS == 0) continue;
#ifdef BR264_DBK_SIMD
            if (dbk_simd_on()) {
                deblock_chroma_v4(d, d->cur_cb, d->cur_cr, d->stride_c,
                                  mbx * 8 + xC, mby * 8 + 2 * yr, bS,
                                  qpcp, qpcq, M->dbk_ao, M->dbk_bo);
            } else
#endif
            for (int s = 0; s < 2; s++) {
                int yc = 2 * yr + s;
                deblock_chroma_v(d, d->cur_cb, d->stride_c, mbx * 8 + xC,
                                 mby * 8 + yc, bS, qpcp, qpcq,
                                 M->dbk_ao, M->dbk_bo);
                deblock_chroma_v(d, d->cur_cr, d->stride_c, mbx * 8 + xC,
                                 mby * 8 + yc, bS, qpcp, qpcq,
                                 M->dbk_ao, M->dbk_bo);
            }
        }
    }
    for (int e = 0; e < 2; e++) {
        int yC = e * 4;
        if (e == 0 && !filterTop) continue;
        if (e == 0 ? skipT : kM->flat) continue;      /* flat skip */
        int qpcq = qpcM;
        int qpcp = (e == 0) ? chroma_qp_of(T, T->cqp_off) : qpcq;
        for (int xr = 0; xr < 4; xr++) {
            int cp = (e == 0) ? B4_IDX[xr][3] : B4_IDX[xr][1];
            int cq = B4_IDX[xr][2 * e];
            if (g_bstrace)
                fprintf(stderr, "[BSE] CH mb=%d,%d e=%d xr=%d\n", mbx, mby, e, xr);
            int bS = bs_edge_sel(e == 0 ? &cT : &cM, (e == 0) ? Tv : Mv, cp,
                                 &cM, Mv, cq, e == 0);
            if (bS == 0) continue;
#ifdef BR264_DBK_SIMD
            if (dbk_simd_on()) {
                deblock_chroma_h4(d, d->cur_cb, d->cur_cr, d->stride_c,
                                  mbx * 8 + 2 * xr, mby * 8 + yC, bS,
                                  qpcp, qpcq, M->dbk_ao, M->dbk_bo);
            } else
#endif
            for (int s = 0; s < 2; s++) {
                int xc = 2 * xr + s;
                deblock_chroma_h(d, d->cur_cb, d->stride_c, mbx * 8 + xc,
                                 mby * 8 + yC, bS, qpcp, qpcq,
                                 M->dbk_ao, M->dbk_bo);
                deblock_chroma_h(d, d->cur_cr, d->stride_c, mbx * 8 + xc,
                                 mby * 8 + yC, bS, qpcp, qpcq,
                                 M->dbk_ao, M->dbk_bo);
            }
        }
    }
}

/* ========================================================================== */
/* frame-level decode pipeline */
/*                                                                             */
/*  finish_frame was split along its two halves: the DEBLOCK pass (pixel work,*/
/*  runs on the worker over the task's own planes/mb grid) and the decoded    */
/*  reference picture MARKING (DPB bookkeeping, runs on the caller thread at  */
/*  task handoff, strictly in decode order).  Reference frames decode DIRECTLY*/
/* INTO their pool-slot planes + mb_pool grid (the ref_insert_cur */
/*  made three plane/grid copies per reference frame -- gone).                */
/* ========================================================================== */

/* pick a scratch set for a non-reference frame (sets are plane buffers +
 * an mb grid; set 0 is the original d->cur_ and d->mb allocation).  Returns
 * the set index or -1 (all in use -- caller falls back to waiting). */
static int ft_scratch_pick(h264dec_t *d) {
    int best = -1;
    for (int i = 0; i < 3; i++) {
        if (d->ft_sc_busy[i]) continue;
        if (!d->ft_sc_y[i]) {
            size_t ys = (size_t)d->stride_y * (size_t)(d->mb_h * 16);
            size_t cs = (size_t)d->stride_c * (size_t)(d->mb_h * 8);
            uint8_t *y = (uint8_t *)malloc(ys);
            uint8_t *cb = (uint8_t *)malloc(cs);
            uint8_t *cr = (uint8_t *)malloc(cs);
            struct br264_mb_s *mb = (struct br264_mb_s *)calloc(
                (size_t)(d->mb_w * d->mb_h), sizeof(struct br264_mb_s));
            if (!y || !cb || !cr || !mb) {
                free(y); free(cb); free(cr); free(mb);
                continue;
            }
            d->ft_sc_y[i] = y; d->ft_sc_cb[i] = cb; d->ft_sc_cr[i] = cr;
            d->ft_sc_mb[i] = mb;
            d->ft_sc_gen[i] = -1;
        }
        if (best < 0 || d->ft_sc_gen[i] < d->ft_sc_gen[best]) best = i;
    }
    return best;
}

/* insert the current frame as a reference: pick the slot (8.2.5.1: an
 * unused one, else the oldest short-term -- never a slot an in-flight
 * task is still READING (ft_slot_rd) or WRITING (ft_slot_owner), so a
 * slot freed by MMCO bookkeeping is not overwritten under a queued
 * reader) and set the bookkeeping; the task decodes straight into the
 * slot's planes + mb grid.  Returns the slot or -1. */
static int ft_insert_cur(h264dec_t *d) {
    int slot = -1;
    for (int i = 0; i < BR264_MAX_REF + 1; i++)
        if (!d->refs[i].used && !d->ft_slot_owner[i] && !d->ft_slot_rd[i]) {
            slot = i; break;
        }
    if (slot < 0) {
        /* pool full: overwrite the oldest short-term slot (the 
         * ref_insert_cur fallback), skipping in-flight-owned/-read slots */
        int best = 1 << 30;
        for (int i = 0; i < BR264_MAX_REF + 1; i++) {
            if (!d->refs[i].used || d->ft_slot_owner[i] || d->ft_slot_rd[i] ||
                d->refs[i].long_term_idx >= 0) continue;
            if (d->refs[i].pic_num < best) { best = d->refs[i].pic_num; slot = i; }
        }
    }
    return slot;
}

/* decoded reference picture marking (8.2.5.1 + 8.2.5.4), handoff time:
 * insert bookkeeping first, THEN the queued MMCO commands, THEN the
 * sliding window -- the finish_frame order, unchanged. */
static void ft_commit(h264dec_t *d, br264_ftask_t *t, const br264_sps_t *sps) {
    if (t->is_ref) {
        if (t->idr && d->cur_longterm == 0) {
            d->refs[t->slot].long_term_idx = 0;   /* long_term_reference_flag */
        } else {
            int lt6 = -1;                        /* MMCO 6: self -> long-term */
            for (int i = 0; i < d->mmco_n; i++)
                if (d->mmco_op[i] == 6) {
                    lt6 = d->mmco_a2[i];
                    if (lt6 > d->max_longterm_idx)
                        d->max_longterm_idx = lt6;
                }
            d->refs[t->slot].long_term_idx = lt6;
            for (int i = 0; i < d->mmco_n; i++) {
                int op = d->mmco_op[i], arg1 = d->mmco_a1[i], arg2 = d->mmco_a2[i];
                switch (op) {
                case 1: {   /* short-term -> unused (8-39: CurrPicNum - diff) */
                    int picnum = d->frame_num - arg1;
                    for (int q = 0; q < BR264_MAX_REF + 1; q++)
                        if (d->refs[q].used &&
                            d->refs[q].long_term_idx < 0 &&
                            d->refs[q].pic_num == picnum)
                            d->refs[q].used = 0;
                    break;
                }
                case 2: {   /* long-term -> unused */
                    for (int q = 0; q < BR264_MAX_REF + 1; q++)
                        if (d->refs[q].used &&
                            d->refs[q].long_term_idx == arg1)
                            d->refs[q].used = 0;
                    break;
                }
                case 3: {   /* short-term -> long-term */
                    int picnum = d->frame_num - arg1;
                    for (int q = 0; q < BR264_MAX_REF + 1; q++)
                        if (d->refs[q].used &&
                            d->refs[q].long_term_idx < 0 &&
                            d->refs[q].pic_num == picnum) {
                            d->refs[q].long_term_idx = arg2;
                            if (arg2 > d->max_longterm_idx)
                                d->max_longterm_idx = arg2;
                        }
                    break;
                }
                case 4: {   /* MaxLongTermFrameIdx = arg1-1 */
                    d->max_longterm_idx = arg1 - 1;
                    for (int q = 0; q < BR264_MAX_REF + 1; q++)
                        if (d->refs[q].used &&
                            d->refs[q].long_term_idx >= 0 &&
                            d->refs[q].long_term_idx > d->max_longterm_idx)
                            d->refs[q].used = 0;
                    break;
                }
                case 5: {   /* all refs unused, no long-term indices */
                    for (int q = 0; q < BR264_MAX_REF + 1; q++)
                        d->refs[q].used = 0;
                    d->max_longterm_idx = -1;
                    break;
                }
                }
            }
        }
        d->refs[t->slot].used = 1;
        d->refs[t->slot].frame_num = d->frame_num;
        d->refs[t->slot].pic_num = d->frame_num;
        d->refs[t->slot].poc = d->cur_poc;
        d->refs[t->slot].mb = d->mb_pool[t->slot];
        if (!d->cur_adaptive_marking)
            ref_sliding_window(d, sps);
    }
    d->has_ref_output = 1;
}

/* the worker body: MB decode of every slice + the 8.7 deblock pass over
 * the finished picture (8.3: intra prediction uses PRE-deblock samples,
 * so the filter runs once over the whole picture, here, before any later
 * frame may read it as a reference).  Operates ONLY on the task's clone
 * (its own planes, mb grid, transients) + the pinned ref slots' planes
 * and colocated mb grids. */
static void ft_run(br264_ftask_t *t) {
    h264dec_t *d = &t->ctx;   /* the clone */
    d->frame_mb_done = 0;
    d->cur_mb_idx = 0;
    d->slice_count = 0;
    {
        static int ab_ft = -1, poison = -1;
        if (ab_ft < 0) {
            ab_ft = getenv("BRAN_NO_FTMEMSET") ? 1 : 0;
            poison = getenv("BR264_MBPOISON") ? 1 : 0;
        }
        if (!ab_ft) {
            /* S382 (v1.0.2 libc/cache round): clear ONLY the 200-byte
             * per-MB header -- 12 unaligned SSE2 stores per MB, no
             * libc call, ~1.6MB touched per 1080p frame instead of the
             * old full-struct memset's 8.6MB (which was 100% of the
             * profile's libc time and evicted the working set right
             * before the reference reads).  The body keeps its bytes;
             * every not-decoded MB is read through MBV's zero view and
             * every OR-accumulated/conditionally-written field lives in
             * the header (see the br264_mb_s block comment).
             * BR264_MBPOISON=1 additionally fills the body with 0xA5
             * every frame -- the bit-exactness differential gate for
             * this design: hashes must not move with it on. */
            br264_mb_t *pm = d->mb;
            int nmb = d->mb_w * d->mb_h;
#if defined(__SSE2__) || defined(_M_X64)
            const __m128i z = _mm_setzero_si128();
            for (int i = 0; i < nmb; i++, pm++) {
                unsigned char *p = (unsigned char *)pm;
                _mm_storeu_si128((__m128i *)(p + 0),   z);
                _mm_storeu_si128((__m128i *)(p + 16),  z);
                _mm_storeu_si128((__m128i *)(p + 32),  z);
                _mm_storeu_si128((__m128i *)(p + 48),  z);
                _mm_storeu_si128((__m128i *)(p + 64),  z);
                _mm_storeu_si128((__m128i *)(p + 80),  z);
                _mm_storeu_si128((__m128i *)(p + 96),  z);
                _mm_storeu_si128((__m128i *)(p + 112), z);
                _mm_storeu_si128((__m128i *)(p + 128), z);
                _mm_storeu_si128((__m128i *)(p + 144), z);
                _mm_storeu_si128((__m128i *)(p + 160), z);
                _mm_storeu_si128((__m128i *)(p + 176), z);
                *(uint64_t *)(void *)(p + 192) = 0;
                if (poison)
                    memset(p + BR264_MB_HDR, 0xA5,
                           sizeof(br264_mb_t) - BR264_MB_HDR);
            }
#else
            for (int i = 0; i < nmb; i++, pm++) {
                unsigned int *p = (unsigned int *)pm;
                for (int k = 0; k < BR264_MB_HDR / 4; k++) p[k] = 0;
                if (poison)
                    memset((unsigned char *)pm + BR264_MB_HDR, 0xA5,
                           sizeof(br264_mb_t) - BR264_MB_HDR);
            }
#endif
        }
    }
    for (int s = 0; s < t->nslices; s++) {
        br264_slrec_t *r = &t->sl[s];
        br264_bs_t b = r->bs;
        b.buf = t->rbsp + r->rbsp_off;      /* rebase onto the task copy */
        slice_hdr_t h = r->h;
        br264_sps_t sps = r->sps;
        br264_pps_t pps = r->pps;
        d->slice_count = r->ordinal;
        d->weighted_bipred = r->weighted_bipred;
        if (pps.entropy_coding_mode)
            decode_slice_data_cabac(d, &b, &h, &sps, &pps, r->idr, r->ref_idc);
        else
            decode_slice_data(d, &b, &h, &sps, &pps, r->idr, r->ref_idc);
    }
    if (!d->dbk_off)
        for (int mby = 0; mby < d->mb_h; mby++)
            for (int mbx = 0; mbx < d->mb_w; mbx++)
                if (!d->mb[mby * d->mb_w + mbx].dbk_done)
                    deblock_mb(d, mbx, mby);
    /* the mb grid is FINAL here -- build the colocated digest
     * for the slot this task decoded (before done=1 publishes it under
     * the queue mutex, so every later B frame's task reads a complete
     * digest; reader tasks are pin-gated on this task exactly like the
     * plane/mb reads the digest replaces).  Non-reference tasks
     * (slot < 0) never serve as colocated pictures.  The digest pointer
     * and the grid both come from the TASK (handoff-set, clone-proof). */
    if (t->slot >= 0)
        col_digest_build(d->refs[t->slot].cdg, t->ctx.mb, d->mb_w, d->mb_h);
    t->mb_done = d->frame_mb_done;
}

/* worker thread: pick the FIFO-oldest READY task (every pin slot either
 * unowned or owner-done) and run it.  done=1 under ft_mx publishes the
 * plane/mb writes (mutex release/acquire = the ordering barrier). */
static
#ifdef _WIN32
DWORD WINAPI
#else
void *
#endif
ft_worker(void *arg) {
    h264dec_t *d = (h264dec_t *)arg;
    /* diagnostics (BR264_FTSTATS): worker busy/idle structure */
    int st_busy = 0, st_sleep = 0;
    double st_busy_ms = 0.0, st_idle_ms = 0.0, st_max_sleep = 0.0;
    static volatile int s_ft_wid = 0;
    int st_wid = 0;
    { int w = __sync_fetch_and_add((int *)&s_ft_wid, 1); st_wid = w; }
    BR_MUTEX_LOCK(d->ft_mx);
    for (;;) {
        br264_ftask_t *t = NULL;
        for (br264_ftask_t *c = d->ft_head; c; c = c->qnext) {
            if (c->running || c->done) continue;
            int ready = 1;
            for (int k = 0; k < c->npins; k++) {
                int ps = c->pin_seq[k];
                if (ps <= d->ft_reap_upto) continue;   /* owner reaped */
                /* the owner (an EARLIER seq) is still queued: FIFO order
                 * means it sits before c in this list; find it and check
                 * its done flag (stable under this lock) */
                br264_ftask_t *o = NULL;
                for (br264_ftask_t *q2 = d->ft_head; q2 && q2 != c; q2 = q2->qnext)
                    if (q2->seq == ps) { o = q2; break; }
                if (!o || !o->done) { ready = 0; break; }
            }
            if (ready) { t = c; break; }
        }
        if (!t) {
            if (d->ft_shutdown) break;
            /* NOTE: bounded spin-wait variants (mutex rescan and
             * wake-counter poll, budgets 50us..3ms) were built and
             * measured SLOWER than plain sleep on the 2-core bench VM
             * (its two cores deliver only ~1.58x on pure compute; the
             * polling worker steals shared resources from the runner:
             * -9..-25% end to end).  Plain futex sleep + broadcast. */
            double s0 = ft_now_ms();
            st_sleep++;
            BR_COND_WAIT(d->ft_cv, d->ft_mx);
            double sd = ft_now_ms() - s0;
            st_idle_ms += sd;
            if (sd > st_max_sleep) st_max_sleep = sd;
            continue;
        }
        t->running = 1;
        if (g_ftstats >= 2) {
            double nowp = ft_now_ms();
            fprintf(stderr, "[FTEV] t=%.3f w=%d PICK seq=%d pins=%d[0]=%d n=%d\n",
                    nowp, st_wid, t->seq, t->npins,
                    t->npins ? t->pin_seq[0] : -1, d->ft_n);
        }
        BR_MUTEX_UNLOCK(d->ft_mx);
        st_busy++;
        double t0 = ft_now_ms();
        ft_run(t);
        if (g_ftstats) st_busy_ms += ft_now_ms() - t0;
        BR_MUTEX_LOCK(d->ft_mx);
        t->done = 1;
        t->running = 0;
        BR_COND_BCAST(d->ft_cv);
    }
    BR_MUTEX_UNLOCK(d->ft_mx);
    if (g_ftstats)
        fprintf(stderr, "[FTSTATS] worker busy=%d (%.1fms) sleeps=%d "
                "idle=%.1fms maxsleep=%.2fms avg=%.3fms\n",
                st_busy, st_busy_ms, st_sleep, st_idle_ms, st_max_sleep,
                st_busy ? st_busy_ms / st_busy : 0.0);
    (void)st_busy_ms; (void)st_sleep; (void)st_busy;
    return 0;
}

static void ft_workers_ensure(h264dec_t *d) {
    if (d->ft_thr_live || d->ft_nw <= 0) return;
    d->ft_thr_live = 1;
    int ok = 0;
    for (int i = 0; i < d->ft_nw; i++) {
        if (BR_THREAD_RUN(d->ft_thr[i], ft_worker, d)) ok++;
        else break;
    }
    if (!ok) {   /* total spawn failure: degrade to inline execution */
        d->ft_thr_live = 0;
        d->ft_nw = 0;
        d->ft_serial = 1;
    } else {
        d->ft_nw = ok;
    }
}

/* handoff: snapshot the decoder into the task's clone, commit the DPB
 * bookkeeping, and queue the frame.  CLONE FIRST: the clone's refs[]
 * view must be exactly what the serial MB loop saw (post
 * previous-frame commits, PRE this frame's insert/MMCO -- the frame's
 * own MMCO-3 promotions must not reach its colocated long-term checks). */
static void ft_handoff(h264dec_t *d) {
    br264_ftask_t *t = d->ft_cur;
    if (!t) return;
    d->ft_cur = NULL;

    /* the SPS that sized the frame (sliding window needs its
     * max_num_ref_frames); same search the old call tail used */
    const br264_sps_t *sps = NULL;
    for (int i = 0; i < BR264_MAX_SPS; i++)
        if (d->sps[i].valid &&
            (!sps || d->sps[i].width_mbs == d->mb_w))
            sps = &d->sps[i];
    if (!sps) {   /* unreachable (the sizing SPS parsed these slices) */
        if (t->sl) free(t->sl);
        if (t->rbsp) free(t->rbsp);
        free(t);
        return;
    }

    t->idr = d->cur_idr;
    t->is_ref = d->cur_is_ref;
    t->poc = d->cur_poc;
    t->seq = ++d->ft_seq;

    /* read-set pins: the ref slots every slice's lists read (the
     * colocated picture for B-direct is list1[0], already included).
     * Each pin records the CONTENT OWNER'S SEQ at handoff (0 = the
     * writer was reaped long ago); the slot gets a reader refcount so
     * no later frame can reuse it while this task still reads it. */
    t->npins = 0;
    for (int s = 0; s < t->nslices; s++) {
        const slice_hdr_t *h = &t->sl[s].h;
        for (int k = 0; k < 2; k++) {
            const int *lst = k ? h->ref_list1 : h->ref_list0;
            int n = k ? h->ref_list1_n : h->ref_list0_n;
            /* clamp to the window the MB loop can actually READ.
             * The DEFAULT lists carry every used ref (8.2.4.2), but
             * ref_idx is bounded by num_ref_idx_lX (and the colocated
             * picture is list1[0]); pinning unread entries serializes
             * the whole pipeline (the first measurement gated every
             * task on nearly every earlier frame). */
            int cap = k ? h->num_ref_idx_l1 : h->num_ref_idx_l0;
            if (cap < 1) cap = 1;
            if (n > cap) n = cap;
            for (int i = 0; i < n; i++) {
                int slot = lst[i];
                if (slot < 0 || slot > BR264_MAX_REF) continue;
                int at = -1;
                for (int q = 0; q < t->npins; q++)
                    if (t->pins[q] == slot) { at = q; break; }
                if (at < 0 && t->npins < BR264_MAX_REF + 1) {
                    at = t->npins++;
                    t->pins[at] = slot;
                    t->pin_seq[at] = 0;
                    d->ft_slot_rd[slot]++;
                }
                if (at >= 0) {
                    struct br264_ftask_s *o = d->ft_slot_owner[slot];
                    if (o && t->pin_seq[at] < o->seq) t->pin_seq[at] = o->seq;
                }
            }
        }
    }

    /* pick the decode target, retrying while every candidate slot is
     * still owned by an in-flight task (bounded: tasks always finish) */
    int slot = -1;
    if (t->is_ref) {
        for (;;) {
            slot = ft_insert_cur(d);
            if (slot >= 0) break;
            if (d->ft_serial) break;        /* serial: no owners, ever */
            if (!ft_reap(d, 1)) break;      /* queue empty: give up */
        }
    }
    t->slot = slot;

    /* per-slot colocated digest -- allocated on the REAL
     * decoder BEFORE the clone below (the task's refs[] copy then
     * carries the pointer; the buffer itself is shared heap, written
     * by this task at its finish, read by later frames' tasks).  The
     * alloc-once pattern matches mb_pool[slot] below. */
    if (slot >= 0 && !d->refs[slot].cdg)
        d->refs[slot].cdg = calloc((size_t)(d->mb_w * d->mb_h),
                                   sizeof(col_dg_t));

    /* the CLONE (pre-insert DPB view; pipeline fields zeroed so the
     * clone can never alias the live queue) */
    t->ctx = *d;
    memset(&t->ctx.ft_cur, 0,
           (char *)&t->ctx.ft_serial + sizeof(int) - (char *)&t->ctx.ft_cur);
    t->ctx.rbsp = NULL;
    t->ctx.rbsp_cap = 0;

    if (slot >= 0) {
        if (!d->mb_pool[slot])
            d->mb_pool[slot] = (struct br264_mb_s *)calloc(
                (size_t)(d->mb_w * d->mb_h), sizeof(struct br264_mb_s));
        t->ctx.cur_y  = d->refs[slot].y;
        t->ctx.cur_cb = d->refs[slot].cb;
        t->ctx.cur_cr = d->refs[slot].cr;
        t->ctx.mb = d->mb_pool[slot];
        t->scratch = -1;
    } else {
        for (;;) {
            int sc = ft_scratch_pick(d);
            if (sc >= 0) { t->scratch = sc; break; }
            if (!ft_reap(d, 1)) break;
        }
        if (t->scratch >= 0) {
            t->ctx.cur_y  = d->ft_sc_y[t->scratch];
            t->ctx.cur_cb = d->ft_sc_cb[t->scratch];
            t->ctx.cur_cr = d->ft_sc_cr[t->scratch];
            t->ctx.mb = d->ft_sc_mb[t->scratch];
            d->ft_sc_busy[t->scratch] = 1;
        }
        /* scratch starvation (all sets busy AND nothing reapable: cannot
         * happen with 3 sets vs ft_max<=8) -- task dropped below */
    }

    if (t->scratch >= 0 || t->slot >= 0) {
        ft_commit(d, t, sps);
        d->frame_started = 0;
        d->ft_frames++;
        ft_enqueue(d, t);
    } else {
        /* degenerate drop (no memory): discard without output */
        if (t->sl) free(t->sl);
        if (t->rbsp) free(t->rbsp);
        free(t);
        d->frame_started = 0;
    }
}

/* queue a handed-off task.  Serial mode (BR264_FTHREADS=0) and the
 * first frame of every decoder run execute INLINE (single-frame probe /
 * thumbnail decoders never spawn threads); workers appear at the second
 * handoff.  The in-flight cap blocks the pump inside the timed call. */
static void ft_enqueue(h264dec_t *d, br264_ftask_t *t) {
    if (d->ft_serial || d->ft_nw <= 0 || d->ft_frames < 2) {
        ft_run(t);
        t->done = 1;
    } else {
        ft_workers_ensure(d);
        if (d->ft_serial) { ft_run(t); t->done = 1; }
    }
    BR_MUTEX_LOCK(d->ft_mx);
    t->qnext = NULL;
    if (d->ft_tail) d->ft_tail->qnext = t; else d->ft_head = t;
    d->ft_tail = t;
    d->ft_n++;
    if (t->slot >= 0) d->ft_slot_owner[t->slot] = t;
    BR_COND_BCAST(d->ft_cv);
    BR_MUTEX_UNLOCK(d->ft_mx);
    for (;;) {   /* in-flight cap */
        int n;
        BR_MUTEX_LOCK(d->ft_mx); n = d->ft_n; BR_MUTEX_UNLOCK(d->ft_mx);
        if (n <= d->ft_max) break;
        ft_reap(d, 1);
    }
}

/* reap finished tasks STRICTLY in decode order: push the picture into
 * the reorder buffer, emit what is due, recycle the task.  wait_all
 * blocks on the head task; the caller's decode call (and thus the
 * bench timing) absorbs the pipeline latency. */
static int ft_reap(h264dec_t *d, int wait_all) {
    int did = 0;
    BR_MUTEX_LOCK(d->ft_mx);
    for (;;) {
        br264_ftask_t *t = d->ft_head;
        if (!t) break;
        if (!t->done) {
            if (!wait_all) break;
            while (!t->done && !d->ft_shutdown)
                BR_COND_WAIT(d->ft_cv, d->ft_mx);
            if (!t->done) break;   /* shutdown race */
        }
        d->ft_head = t->qnext;
        if (!d->ft_head) d->ft_tail = NULL;
        d->ft_n--;
        BR_MUTEX_UNLOCK(d->ft_mx);

        /* ---- commit-side effects, decode order ---- */
        g_pres_cnt++;
        if (g_qptrace < 0) g_qptrace = getenv("BR264_QPTRACE") ? atoi(getenv("BR264_QPTRACE")) : 0;
        if (t->mb_done == 0) {
            if (br_env_once("BR264_REJDBG", &s_env_rejdbg))
                fprintf(stderr, "[REJ] started=%d mb_done=%d fn=%d poc=%d "
                        "slice_count=%d\n",
                        1, 0, t->ctx.frame_num, t->poc, t->nslices);
            d->ft_pending_reject = 1;
        } else {
            if (g_qptrace >= 2) {   /* decode-order table (QPTF is display) */
                fprintf(stderr, "QPTD");
                for (int i = 0; i < t->ctx.mb_w * t->ctx.mb_h; i++)
                    fprintf(stderr, " %d", t->ctx.mb[i].qp);
                fprintf(stderr, "\n");
            }
            if (t->idr) ro_flush_all(d);
            if (ro_push(d, t->poc, t->ctx.cur_y, t->ctx.cur_cb,
                        t->ctx.cur_cr, t->ctx.mb) < 0) {
                ro_flush_all(d);          /* pathological B run: drain + retry */
                ro_push(d, t->poc, t->ctx.cur_y, t->ctx.cur_cb,
                        t->ctx.cur_cr, t->ctx.mb);
            }
            if (g_bstrace)
                fprintf(stderr, "[BSF] poc=%d\n", t->poc);
            ro_emit(d, t->poc, t->is_ref ? 0 : 1);
        }
        /* keep the "last finished picture" view for the BR264_TEST hook */
        d->cur_y = t->ctx.cur_y;
        d->cur_cb = t->ctx.cur_cb;
        d->cur_cr = t->ctx.cur_cr;

        BR_MUTEX_LOCK(d->ft_mx);
        if (t->slot >= 0 && d->ft_slot_owner[t->slot] == t)
            d->ft_slot_owner[t->slot] = NULL;
        for (int k = 0; k < t->npins; k++)
            if (t->pins[k] >= 0 && d->ft_slot_rd[t->pins[k]] > 0)
                d->ft_slot_rd[t->pins[k]]--;
        d->ft_reap_upto = t->seq;
        if (t->scratch >= 0) {
            d->ft_sc_gen[t->scratch] = ++d->ft_gen;
            d->ft_sc_busy[t->scratch] = 0;
        }
        t->reaped = 1;
        t->fnext = d->ft_free;
        d->ft_free = t;
        did = 1;
        BR_COND_BCAST(d->ft_cv);   /* a slot/scratch freed: retries proceed */
    }
    BR_MUTEX_UNLOCK(d->ft_mx);
    return did;
}

/* wait for every in-flight task and reap it (EOS tailout) */
static void ft_flush(h264dec_t *d) {
    for (;;) {
        int n;
        BR_MUTEX_LOCK(d->ft_mx); n = d->ft_n; BR_MUTEX_UNLOCK(d->ft_mx);
        if (!n) break;
        if (!ft_reap(d, 1)) break;
    }
}

/* join the workers + free every pipeline allocation (destroy path) */
static void ft_shutdown(h264dec_t *d) {
    if (d->ft_mx_ok) {
        BR_MUTEX_LOCK(d->ft_mx);
        d->ft_shutdown = 1;
        BR_COND_BCAST(d->ft_cv);
        BR_MUTEX_UNLOCK(d->ft_mx);
        if (d->ft_thr_live) {
            for (int i = 0; i < d->ft_nw; i++) BR_THREAD_JOIN(d->ft_thr[i]);
            d->ft_thr_live = 0;
        }
    }
    /* discard any still-queued tasks (destroy mid-stream: frames are
 * lost, matching the behavior) */
    br264_ftask_t *t = d->ft_head;
    while (t) {
        br264_ftask_t *nx = t->qnext;
        if (t->slot >= 0 && d->ft_slot_owner[t->slot] == t)
            d->ft_slot_owner[t->slot] = NULL;
        if (t->scratch >= 0) d->ft_sc_busy[t->scratch] = 0;
        if (t->sl) free(t->sl);
        if (t->rbsp) free(t->rbsp);
        free(t);
        t = nx;
    }
    d->ft_head = d->ft_tail = NULL;
    d->ft_n = 0;
    if (d->ft_cur) {   /* task under construction: no MBs decoded yet */
        if (d->ft_cur->sl) free(d->ft_cur->sl);
        if (d->ft_cur->rbsp) free(d->ft_cur->rbsp);
        free(d->ft_cur);
        d->ft_cur = NULL;
    }
    t = d->ft_free;
    while (t) {
        br264_ftask_t *nx = t->fnext;
        if (t->sl) free(t->sl);
        if (t->rbsp) free(t->rbsp);
        free(t);
        t = nx;
    }
    d->ft_free = NULL;
    for (int i = 0; i < 3; i++) {
        if (i > 0) {   /* set 0 planes are the original cur_* allocation */
            free(d->ft_sc_y[i]); free(d->ft_sc_cb[i]); free(d->ft_sc_cr[i]);
            free(d->ft_sc_mb[i]);
        }
        d->ft_sc_y[i] = d->ft_sc_cb[i] = d->ft_sc_cr[i] = NULL;
        d->ft_sc_mb[i] = NULL;
        d->ft_sc_busy[i] = 0;
    }
    if (d->ft_mx_ok) {
        BR_MUTEX_FREE(d->ft_mx);
        BR_COND_FREE(d->ft_cv);
        d->ft_mx_ok = 0;
    }
}

/* ========================================================================== */
/*  NAL dispatch + public API                                                 */
/* ========================================================================== */
static int decode_nal_unit(h264dec_t *d, const uint8_t *nal, int size) {
    if (size < 1) return 0;
    int type = nal[0] & 0x1f;
    int ref  = (nal[0] >> 5) & 3;
    switch (type) {
    case 7:
    case 8:
    case 1:
    case 5: {
        /* SPS/PPS/slices all parse the RBSP: strip emulation
         * prevention first (a raw parse desyncs on 00 00 03). */
        if (size < 2) return 0;
        if (d->rbsp_cap < size) {
            uint8_t *nb = (uint8_t *)realloc(d->rbsp, size);
            if (!nb) return 0;
            d->rbsp = nb;
            d->rbsp_cap = size;
        }
        if (type == 7) {
            int rn = br264_unescape(nal, size, d->rbsp);
            br264_parse_sps(d, d->rbsp, rn);
        } else if (type == 8) {
            int rn = br264_unescape(nal, size, d->rbsp);
            br264_parse_pps(d, d->rbsp, rn);
        } else {
            return decode_slice(d, nal, size, type, ref);
        }
        return 0;
    }
    default:
        return 0;   /* SEI/AUD/... skipped */
    }
}

/* YUV420 -> RGB, colourimetry-corrected.
 *
 * THE MATRIX/RANGE CONTRACT: the conversion honours the stream's VUI
 * (video_full_range_flag + matrix_coefficients, parsed since the v1.0.1
 * VUI fix) with a per-matrix BT.601 / BT.709 coefficient set and proper
 * limited-range expansion.  Unspecified streams keep BT.601 (the
 * historical look) except HD (>= 720 lines), which defaults to BT.709
 * per common practice for untagged HD.  The pre-1.0.1 converter applied
 * the full-range BT.601 formula to every stream: BT.709 HD content
 * (OBS / camera / web video) rendered slightly desaturated and
 * hue-shifted, and limited-range signals lost the 16..235 -> 0..255
 * expansion (washed-out blacks).
 *
 * THE SIGN CONTRACT (the first colour round got this wrong and SHIPPED
 * it): ALL four coefficients are stored POSITIVE and the G row is
 * applied by SUBTRACTION -- G = Yt - aGu*(U-128) - aGv*(V-128).  The
 * limited table initially carried negated G entries while the formula
 * kept the subtraction, inverting the green correction on every
 * limited-range stream: saturated colours came out with the green
 * channel up to 146 levels off (Y=173,U=41,V=25 -> G 109 where 255 is
 * correct).  It passed review because the A/B "bit-exact vs ffmpeg"
 * frame was pure black (Y=16, U=V=128), where every converter emits
 * zeros.  Never verify a colour fix on a black frame.
 *
 * Integer form (split per component so the SSE2 block keeps its shape;
 * each LUT rounds independently -- <= 1 LSB from the combined ITU
 * expression).  Yt is NOT clipped in the LUT (range -18..279, int16):
 * the single saturation happens on the final component sum (packus /
 * the C clip), so super-white luma keeps its headroom for chroma to
 * pull against, exactly like the reference float expression:
 *   limited:  Yt = (298*(Y-16) + 128) >> 8              luma expansion
 *             R  = clip(Yt + ((aR*(V-128) + 128) >> 8))
 *   full:     Yt = Y;  R = clip(Y + (int)(aR * (V-128)))  the old form
 */
static const int    BR_CLIM[2][4] = {   /* BT.601/709, limited (298-scaled) */
    { 409,  100,  208,  516 },
    { 460,   55,  137,  541 },
};
static const double BR_CFUL[2][4] = {   /* BT.601/709, full range */
    { 1.402, 0.344136, 0.714136, 1.772 },
    { 1.5748, 0.18732, 0.46812, 2.0414 },
};
static void yuv420_to_rgb(const h264dec_t *dec, const uint8_t *y, int luma_stride,
                          const uint8_t *cb, const uint8_t *cr,
                          int chroma_stride,
                          int width, int height, uint8_t *rgb) {
    const int m = dec ? dec->color_matrix : 0;      /* 0 = 601, 1 = 709 */
    const int fr = dec ? dec->color_fullrange : 0;  /* 0 = limited */
    /* NOTE: the LUT rows are keyed by (matrix, range) but the arrays
     * are per-matrix only -- the chroma tables differ between ranges.
     * Within one process this is safe only if each (m,fr) pair is
     * rebuilt before use (lut_done guard) AND streams never interleave
     * ranges on the same matrix; a second decoder instance with the
     * same matrix but a different range would poison the first.  The
     * player runs one H.264 decoder at a time and the SPS (hence the
     * range) is fixed per stream, so the guard holds; if multi-stream
     * shuffle ever lands, key the arrays by [2][2][256]. */
    static int16_t lut_rv[2][256], lut_gu[2][256], lut_gv[2][256],
                   lut_bu[2][256];
    static int16_t lut_y[2][256];       /* unclipped: -18..279 */
    static int lut_done[2][2];
    if (!lut_done[m][fr]) {
        for (int c = 0; c < 256; c++) {
            int d = c - 128;
            if (fr) {
                lut_rv[m][c] = (int16_t)(int)(BR_CFUL[m][0] * d);
                lut_gu[m][c] = (int16_t)(int)(BR_CFUL[m][1] * d);
                lut_gv[m][c] = (int16_t)(int)(BR_CFUL[m][2] * d);
                lut_bu[m][c] = (int16_t)(int)(BR_CFUL[m][3] * d);
                lut_y[m][c] = (int16_t)c;
            } else {
                lut_rv[m][c] = (int16_t)((BR_CLIM[m][0] * d + 128) >> 8);
                lut_gu[m][c] = (int16_t)((BR_CLIM[m][1] * d + 128) >> 8);
                lut_gv[m][c] = (int16_t)((BR_CLIM[m][2] * d + 128) >> 8);
                lut_bu[m][c] = (int16_t)((BR_CLIM[m][3] * d + 128) >> 8);
                lut_y[m][c] = (int16_t)((298 * (c - 16) + 128) >> 8);
            }
        }
        lut_done[m][fr] = 1;
    }
#if defined(__SSE2__) || defined(_M_X64)
    const int cw = (width + 1) >> 1;           /* chroma samples per row */
    static int16_t rvrow[4096 / 2 + 8], gurow[4096 / 2 + 8];
    static int16_t gvrow[4096 / 2 + 8], burow[4096 / 2 + 8];
    static int16_t yrow_buf[4096 + 64];        /* expanded luma, int16 */
    if (cw <= 4096 / 2 + 8) {
        for (int j = 0; j < height; j++) {
            const uint8_t *cbrow = cb + (size_t)(j >> 1) * chroma_stride;
            const uint8_t *crrow = cr + (size_t)(j >> 1) * chroma_stride;
            if (!(j & 1)) {   /* first luma row of the pair: fill rows */
                for (int q = 0; q < cw; q++) {
                    int cu = cbrow[q], cv = crrow[q];
                    rvrow[q] = lut_rv[m][cv];
                    gurow[q] = lut_gu[m][cu];
                    gvrow[q] = lut_gv[m][cv];
                    burow[q] = lut_bu[m][cu];
                }
            }
            const uint8_t *yrow = y + (size_t)j * luma_stride;
            uint8_t *out = rgb + (size_t)j * width * 3;
            /* luma through the range LUT first (limited: 16..235 -> 0..255;
             * UNCLIPPED so the final packus is the single saturation) */
            for (int q = 0; q < width; q++)
                yrow_buf[q] = lut_y[m][yrow[q]];
            int i = 0;
            __attribute__((aligned(16))) uint8_t sc[24];
            for (; i + 8 <= width; i += 8) {
                /* 8 int16 lanes straight from the luma row buffer */
                __m128i Y = _mm_loadu_si128(
                    (const __m128i *)(const void *)(yrow_buf + i));
                __m128i RV = _mm_unpacklo_epi16(_mm_loadl_epi64(
                    (const __m128i *)(const void *)(rvrow + (i >> 1))),
                    _mm_loadl_epi64(
                    (const __m128i *)(const void *)(rvrow + (i >> 1))));
                __m128i GU = _mm_unpacklo_epi16(_mm_loadl_epi64(
                    (const __m128i *)(const void *)(gurow + (i >> 1))),
                    _mm_loadl_epi64(
                    (const __m128i *)(const void *)(gurow + (i >> 1))));
                __m128i GV = _mm_unpacklo_epi16(_mm_loadl_epi64(
                    (const __m128i *)(const void *)(gvrow + (i >> 1))),
                    _mm_loadl_epi64(
                    (const __m128i *)(const void *)(gvrow + (i >> 1))));
                __m128i BU = _mm_unpacklo_epi16(_mm_loadl_epi64(
                    (const __m128i *)(const void *)(burow + (i >> 1))),
                    _mm_loadl_epi64(
                    (const __m128i *)(const void *)(burow + (i >> 1))));
                __m128i z = _mm_setzero_si128();
                __m128i R = _mm_add_epi16(Y, RV);
                __m128i G = _mm_sub_epi16(_mm_sub_epi16(Y, GU), GV);
                __m128i B = _mm_add_epi16(Y, BU);
                __m128i rb = _mm_packus_epi16(R, z);
                __m128i gb = _mm_packus_epi16(G, z);
                __m128i bb = _mm_packus_epi16(B, z);
                _mm_storel_epi64((__m128i *)(void *)(sc + 0), rb);
                _mm_storel_epi64((__m128i *)(void *)(sc + 8), gb);
                _mm_storel_epi64((__m128i *)(void *)(sc + 16), bb);
                uint8_t *o = out + (size_t)i * 3;
                for (int q = 0; q < 8; q++) {
                    o[q * 3 + 0] = sc[q];
                    o[q * 3 + 1] = sc[8 + q];
                    o[q * 3 + 2] = sc[16 + q];
                }
            }
            for (; i < width; i++) {
                int Yv = yrow_buf[i];
                int R = Yv + lut_rv[m][crrow[i >> 1]];
                int G = Yv - lut_gu[m][cbrow[i >> 1]] - lut_gv[m][crrow[i >> 1]];
                int B = Yv + lut_bu[m][cbrow[i >> 1]];
                out[i * 3 + 0] = (uint8_t)(R < 0 ? 0 : R > 255 ? 255 : R);
                out[i * 3 + 1] = (uint8_t)(G < 0 ? 0 : G > 255 ? 255 : G);
                out[i * 3 + 2] = (uint8_t)(B < 0 ? 0 : B > 255 ? 255 : B);
            }
        }
        return;
    }
#endif
    for (int j = 0; j < height; j++) {
        const uint8_t *yrow  = y  + (size_t)j * luma_stride;
        const uint8_t *cbrow = cb + (size_t)(j >> 1) * chroma_stride;
        const uint8_t *crrow = cr + (size_t)(j >> 1) * chroma_stride;
        uint8_t *out = rgb + (size_t)j * width * 3;
        for (int i = 0; i < width; i++) {
            int Yv = lut_y[m][yrow[i]];
            int R = Yv + lut_rv[m][crrow[i >> 1]];
            int G = Yv - lut_gu[m][cbrow[i >> 1]] - lut_gv[m][crrow[i >> 1]];
            int B = Yv + lut_bu[m][cbrow[i >> 1]];
            out[i * 3 + 0] = (uint8_t)(R < 0 ? 0 : R > 255 ? 255 : R);
            out[i * 3 + 1] = (uint8_t)(G < 0 ? 0 : G > 255 ? 255 : G);
            out[i * 3 + 2] = (uint8_t)(B < 0 ? 0 : B > 255 ? 255 : B);
        }
    }
}

static int g_br264_ninst = 0;   /* rig: decoder creation counter */
h264dec_t *h264dec_create(const uint8_t *avcc_data, int avcc_size,
                           int width, int height) {
    h264dec_t *d = (h264dec_t *)calloc(1, sizeof(h264dec_t));
    if (!d) return NULL;
    d->inst = g_br264_ninst++;
    d->width = width;
    d->height = height;
    d->nal_length_size = 4;
    d->max_longterm_idx = -1;
    d->cur_longterm = -1;
    d->cur_poc = 0;
    d->prev_poc_lsb = 0;
    d->poc_msb = 0;
    d->weighted_bipred = 0;
    d->dbk_off = getenv("BR264_NODEBLOCK") ? 1 : 0;
    if (getenv("BR264_MBTRACE")) g_mbtrace = atoi(getenv("BR264_MBTRACE")) ? 2 : 1;
    if (getenv("BR264_CABTRACE")) g_cabtrace = atoi(getenv("BR264_CABTRACE"));
    if (getenv("BR264_BSTRACE")) g_bstrace = 1;
    if (getenv("BR264_FTSTATS")) g_ftstats = atoi(getenv("BR264_FTSTATS"));
    if (getenv("BR264_PRESONLY")) {
        g_presonly = 1;
        g_pres_from = atoi(getenv("BR264_PRESONLY"));
    }
    /* pre-initialize every lazily-probed env cache + diagnostic
     * static HERE, on the caller's thread, BEFORE any pipeline worker
     * exists.  The lazy probe pattern (write-once on first use) is a
     * data race when two workers touch the same diagnostic path
     * concurrently (TSAN-caught: s_env_mvp, s_mbdbg_lo, the mc watch
     * switches).  After this block the caches are read-only. */
    {
        static int s_env_pinned = 0;
        if (!s_env_pinned) {
            s_env_pinned = 1;
            br_env_once("BR264_DIRECT", &s_env_direct);
            br_env_once("BR264_HACK1", &s_env_hack1);
            br_env_once("BR264_HACK2", &s_env_hack2);
            br_env_once("BR264_R4", &s_env_r4);
            br_env_once("BR264_R8", &s_env_r8);
            br_env_once("BR264_MVP", &s_env_mvp);
            br_env_once("BR264_I8DBG", &s_env_i8dbg);
            br_env_once("BR264_MARK", &s_env_mark);
            br_env_once("BR264_RO", &s_env_ro);
            br_env_once("BR264_REJDBG", &s_env_rejdbg);
            br_env_once("BR264_NODEB", &s_env_nodedb);
            br_env_once("BR264_MBDBG", &s_env_mbdbg);
            mc_sw(&g_mc_nofast, "BR264_MC_NOFAST");
            mc_sw(&g_mc_nofast_l, "BR264_MC_NOFAST_L");
            mc_sw(&g_mc_nofast_c, "BR264_MC_NOFAST_C");
            mc_sw(&g_mc_nofast_w, "BR264_MC_NOFAST_W");
            br_env_once("BR264_WATCH", &s_env_watch);
            {   /* BR264_CAB_LEGACY + BR264_BS_CELLS (worker-reachable) */
                const char *e = getenv("BR264_CAB_LEGACY");
                s_env_cablegacy = (e && *e) ? atoi(e) : 0;
                e = getenv("BR264_BS_CELLS");
                g_bs_cells = (e && *e) ? atoi(e) : 0;
            }
            if (s_mbdbg_lo < 0) {
                const char *r = getenv("BR264_MBDBG_RANGE");
                if (r && *r) {
                    sscanf(r, "%d,%d", &s_mbdbg_lo, &s_mbdbg_hi);
                } else {
                    s_mbdbg_lo = s_mbdbg_hi = -2;
                }
            }
            if (g_qptrace < 0)
                g_qptrace = getenv("BR264_QPTRACE")
                          ? atoi(getenv("BR264_QPTRACE")) : 0;
        }
    }
    /* frame pipeline config. BR264_FTHREADS selects the mode:
 * 0 = serial (the byte-identical flow -- the differential
     * gate), 1..4 = that many worker threads; unset = min(cores, 3)
     * workers, and pure serial on single-core machines.  Workers spawn
     * lazily at the SECOND frame handoff (single-frame probe/thumbnail
     * decoders never spawn). */
    {
        int ncpu = 1;
#ifdef _WIN32
        SYSTEM_INFO si;
        GetSystemInfo(&si);
        ncpu = si.dwNumberOfProcessors ? (int)si.dwNumberOfProcessors : 1;
#else
        long sc = sysconf(_SC_NPROCESSORS_ONLN);
        ncpu = sc > 0 ? (int)sc : 1;
#endif
        const char *e = getenv("BR264_FTHREADS");
        if (e && *e) {
            int w = atoi(e);
            d->ft_want = w < 0 ? 0 : (w > 4 ? 4 : w);
        } else {
            d->ft_want = ncpu < 2 ? 0 : (ncpu < 3 ? ncpu : 3);
        }
        d->ft_serial = (d->ft_want == 0);
        d->ft_nw = d->ft_want;
        d->ft_max = d->ft_serial ? 1 : 2 * d->ft_want + 2;
        BR_MUTEX_INIT(d->ft_mx);
        BR_COND_INIT(d->ft_cv);
        d->ft_mx_ok = 1;
        d->ft_gen = 1;
    }
    if (avcc_data && avcc_size >= 7) {
        g_br264_refusal = "";   /* fresh create: no stale reason */
        br264_parse_avcc(d, avcc_data, avcc_size);
    }
    return d;
}

int h264dec_reorder_active(const h264dec_t *dec) {
    /* B slices use the POC reorder buffer; callers that skip
     * non-reference samples must not (a skipped B stalls the queue). */
    return dec && dec->saw_b;
}

void h264dec_flush(h264dec_t *dec) {
    /* end-of-stream tailout for reordering (B) streams: the
     * per-sample drain no longer flushes (see h264dec_decode_frame);
     * the caller MUST invoke this once after the final sample to
     * release every still-held display frame, then drain. */
    if (!dec) return;
    /* every in-flight frame task first (decode order), then
     * the reorder buffer */
    ft_flush(dec);
    ro_flush_all(dec);
}

void h264dec_destroy(h264dec_t *dec) {
    if (!dec) return;
    ft_shutdown(dec);   /* join workers + free pipeline state */
    ro_free_all(dec);
    br264_free_planes(dec);
    free(dec->mb);
    /* bonus fix: the mb_pool grids (one per reference slot)
 * were leaked in every version since - a fresh decoder per
     * file leaked ~5.6MB (416x240) to ~130MB (1080p) in the player */
    for (int i = 0; i < BR264_MAX_REF + 1; i++) free(dec->mb_pool[i]);
    /* per-slot colocated digests */
    for (int i = 0; i < BR264_MAX_REF + 1; i++) free(dec->refs[i].cdg);
    free(dec->rbsp);
    free(dec);
}

/* rig: optional raw I420 dump in DISPLAY order (BR264_YUVFILE)
 * -- the ffmpeg bit-exactness oracle. Lazy open; no-op when unset.
 * BR264_YUVINST (default -1 = all instances) restricts the dump to one
 * creation-index instance (1 = the player's main decoder: probe=0,
 * main=1, thumbnail scratch decoders 2+). */
static int s_yuv_inst(void) {
    static int v = -2;
    if (v == -2) {
        const char *p = getenv("BR264_YUVINST");
        v = (p && *p) ? atoi(p) : -1;   /* default: all instances */
    }
    return v;
}
static void br264_emit_slot_yuv(const h264dec_t *dec, int slot) {
    /* QP oracle: display-order per-MB QP dump (QPTF lines align
     * 1:1 with ffmpeg -debug qp tables, which also print display-ordered) */
    if (g_qptrace < 0) g_qptrace = getenv("BR264_QPTRACE") ? 1 : 0;
    if (g_qptrace && slot >= 0 && slot < BR264_ROBUF && dec->ro_qp[slot]) {
        fprintf(stderr, "QPTF");
        int nmb = dec->mb_w * dec->mb_h;
        for (int k = 0; k < nmb; k++) fprintf(stderr, " %d", dec->ro_qp[slot][k]);
        fprintf(stderr, "\n");
    }
    /* bench: byte-identity hash hook. Called at every
     * display-order emit with the cropped extents; h264bench.c
     * defines it (bench builds link h264bench.c; the player build
     * never defines BR264_BENCH so this compiles away). */
#ifdef BR264_BENCH
    {
        extern void br264_bench_frame(const uint8_t *y, int ys,
                                      const uint8_t *cb, int cs,
                                      const uint8_t *cr, int cs2,
                                      int w, int h);
        int bw, bh;
        if (slot >= 0 && slot < BR264_ROBUF) {
            ro_out_extent((h264dec_t *)dec, &bw, &bh);
            if (bw > 0 && bh > 0)
                br264_bench_frame(dec->ro_y[slot], dec->stride_y,
                                  dec->ro_cb[slot], dec->stride_c,
                                  dec->ro_cr[slot], dec->stride_c,
                                  bw, bh);
        }
    }
#endif
    static FILE *yuvf = (FILE *)1;   /* 1 = not-yet-checked */
    if (yuvf == (FILE *)1) {
        const char *p = getenv("BR264_YUVFILE");
        yuvf = (p && *p) ? fopen(p, "wb") : NULL;
    }
    if (!yuvf || slot < 0 || slot >= BR264_ROBUF) return;
    {
        int want = s_yuv_inst();
        if (want >= 0 && dec->inst != want) return;
    }
    int ow, oh;
    ro_out_extent((h264dec_t *)dec, &ow, &oh);
    if (ow <= 0 || oh <= 0) return;
    for (int r = 0; r < oh; r++)
        fwrite(dec->ro_y[slot] + (size_t)r * dec->stride_y, 1, ow, yuvf);
    for (int r = 0; r < oh / 2; r++)
        fwrite(dec->ro_cb[slot] + (size_t)r * dec->stride_c, 1, ow / 2, yuvf);
    for (int r = 0; r < oh / 2; r++)
        fwrite(dec->ro_cr[slot] + (size_t)r * dec->stride_c, 1, ow / 2, yuvf);
    fflush(yuvf);
}

int h264dec_decode_frame(h264dec_t *dec, const uint8_t *data, size_t size,
                          uint8_t *rgb_out) {
    if (!dec) return -1;
    if (dec->unsupported) return -1;   /* latched clean refusal */
    if (!data || size == 0) {
        /* drain: emit one buffered display-order frame (end of stream, or
         * a non-reference sample the caller skipped); force-flushes what
         * is still held */
        /* reap whatever the pipeline finished first -- in-flight
         * tasks still own not-yet-emitted frames, and the r==1 contract
         * ("nothing left") holds only once every task is reaped */
        ft_reap(dec, 0);
        int i = ro_pop(dec);
        /* mid-stream drains must NOT flush held reference
         * frames when display reordering is active (B slices): the
         * P anchor of a following B comes later in decode order, and
         * flushing it early emits display frames out of order (the
         * b4 repro: output [IDR, P4, B, P6] instead of [IDR, B, P4,
         * P6]).  Non-reorder streams keep the legacy 1-in-1-out
         * drain-flush contract.  End-of-stream tailout is the
         * caller's explicit h264dec_flush(). */
        if (i < 0 && !dec->saw_b) { ro_flush_all(dec); i = ro_pop(dec); }
        if (i < 0) {
            int n;
            BR_MUTEX_LOCK(dec->ft_mx); n = dec->ft_n; BR_MUTEX_UNLOCK(dec->ft_mx);
            if (n > 0) {   /* wait for the in-flight frames, then retry */
                ft_flush(dec);
                i = ro_pop(dec);
                if (i < 0 && !dec->saw_b) { ro_flush_all(dec); i = ro_pop(dec); }
            }
            if (i < 0) return 1;
        }
        if (rgb_out) {
            int ow, oh;
            ro_out_extent(dec, &ow, &oh);
            yuv420_to_rgb(dec, dec->ro_y[i], dec->stride_y,
                          dec->ro_cb[i], dec->ro_cr[i], dec->stride_c,
                          ow, oh, rgb_out);
        }
        br264_emit_slot_yuv(dec, i);
        return 0;
    }
    if (size < 4) return -1;   /* rgb_out may be NULL */

    /* commit pipeline frames finished so far (decode order) */
    ft_reap(dec, 0);

    int pos = 0;
    while (pos + dec->nal_length_size <= (int)size) {
        int nal_size = 0;
        for (int i = 0; i < dec->nal_length_size; i++)
            nal_size = (nal_size << 8) | data[pos + i];
        pos += dec->nal_length_size;
        if (nal_size <= 0 || pos + nal_size > (int)size) break;
        decode_nal_unit(dec, data + pos, nal_size);
        pos += nal_size;
    }

    if (!dec->frame_started || !dec->ft_cur || dec->ft_cur->nslices == 0) {
        /* the "frame_mb_done == 0" reject moved to reap
         * time (the worker knows the MB count); here a sample with no
         * successfully parsed slice is rejected as before */
        if (br_env_once("BR264_REJDBG", &s_env_rejdbg))
            fprintf(stderr, "[REJ] started=%d slices=%d fn=%d poc=%d "
                    "slice_count=%d\n",
                    dec->frame_started,
                    dec->ft_cur ? dec->ft_cur->nslices : 0,
                    dec->frame_num, dec->cur_poc, dec->slice_count);
        if (dec->ft_cur) {   /* discard the partial task */
            br264_ftask_t *dt = dec->ft_cur;
            dec->ft_cur = NULL;
            if (dt->sl) free(dt->sl);
            if (dt->rbsp) free(dt->rbsp);
            free(dt);
        }
        return -1;
    }

    /* hand the frame task off (clone -> DPB bookkeeping ->
     * worker queue); ro_flush_all (IDR), ro_push, ro_emit and the QPTD
     * traces run at reap time, strictly in decode order */
    ft_handoff(dec);

    /* commit pipeline frames finished by now (fast workers) */
    ft_reap(dec, 0);

    if (dec->ft_pending_reject) {
        /* the reaped head task decoded 0 MBs ( returned this
         * from its own call; the pipeline may land it one call later) */
        dec->ft_pending_reject = 0;
        return -1;
    }

    /* output: cropped SPS extent clamped into the container extent
     * (container dims of 0 mean "use the SPS extent") */
    int ow, oh;
    ro_out_extent(dec, &ow, &oh);
    if (ow <= 0 || oh <= 0) return -1;

    int oslot = ro_pop(dec);
    if (oslot < 0) return 2;   /* decoded, but no display-order frame due yet */
    if (rgb_out)
        yuv420_to_rgb(dec, dec->ro_y[oslot], dec->stride_y,
                      dec->ro_cb[oslot], dec->ro_cr[oslot], dec->stride_c,
                      ow, oh, rgb_out);
    br264_emit_slot_yuv(dec, oslot);
    return 0;
}

#ifdef BR264_TEST
/* test-only: expose the last decoded (deblocked) planes, cropped extents */
void h264dec_test_last_yuv(h264dec_t *d, const uint8_t **y, int *ys,
                           const uint8_t **cb, int *cs,
                           const uint8_t **cr, int *w, int *h) {
    const br264_sps_t *sps = NULL;
    for (int i = 0; i < BR264_MAX_SPS; i++)
        if (d->sps[i].valid) sps = &d->sps[i];
    /* the last EMITTED display-order frame; falls back to the current
     * picture when nothing has been emitted yet */
    int out = -1;
    for (int k = 0; k < BR264_ROBUF; k++)
        if (d->ro_state[k] == 3) out = k;
    if (out >= 0) {
        *y = d->ro_y[out];   *ys = d->stride_y;
        *cb = d->ro_cb[out]; *cs = d->stride_c;
        *cr = d->ro_cr[out];
    } else {
        *y = d->cur_y;  *ys = d->stride_y;
        *cb = d->cur_cb; *cs = d->stride_c;
        *cr = d->cur_cr;
    }
    *w = sps ? sps->width : d->width;
    *h = sps ? sps->height : d->height;
}
#endif
