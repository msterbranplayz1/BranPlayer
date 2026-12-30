/* av1_tile.c -- AV1 tile group decoding.
 *
 * Implementation of the AV1 Bitstream & Decoding Process Specification
 * v1.0.0 with Errata 1: tile group OBU syntax (5.11.1), decode tile
 * (5.11.2), partition (5.11.4), block (5.11.5), mode info (5.11.6-47),
 * tx size (5.11.15-17), residual (5.11.34), transform tree/block
 * (5.11.35-36), coefficients (5.11.39), transform type (5.11.47-48),
 * and the CDF selection derivations of section 8.3.2.
 * Clean-room: written from the spec text only.*/
#include "av1_tile.h"
#include "av1_smallxfer.h"   /* sx_fill/sx_copy inline spans */

/* the n4 adaptation's SWAR twin knob -- see the
 * derivation in av1_tile.h (cur_symbol_n4). 1 = SWAR forms for the
 * constant-mask shapes (symbol 0 / symbol >= 3 = 93% of campaign
 * traffic); BRAN_NOSWAR=1 pins 0 at decoder create for the A/B. */
/* r25 -- the unit's absolute-deadline verdict, shared by every
 * in-tile spin.  TRUE when the tile's wall-clock budget is spent
 * (the global progress clock alone cannot bound a partial wedge:
 * other nodes keep stamping it alive).  unit_t0==0 (never stamped,
 * or force-cleared by the join's active quiesce) answers TRUE --
 * the safe direction: the spin bails, the tile ERRs, the node
 * completes, the lane reaches its stop check.  Defined here, at
 * the top, so every spin site (the coefficient loop, the task
 * replay, the partition walk, the row watchdog) can call it. */
static int av1_tile_unit_dead(const av1_tile_t *t) {
    extern long long av1_progress_now_ms(void);
    if (t->unit_t0 == 0) return 1;
    return av1_progress_now_ms() - t->unit_t0 > 10000;
}

int av1_klvl_swar = 1;

#ifdef AV1_CENSUS
/* symbol census storage (see av1_tile.h). */
unsigned long long av1i_census[8][24];
void av1_census_report(void) {
    static const char *kind[8] = { "symN", "symval", "bool", "litbit",
                                   "ns", "searchit", "tu/eob", "br/gol" };
    unsigned long long tot = 0, sit = 0;
    for (int b = 0; b < 24; b++) tot += av1i_census[0][b];
    for (int b = 0; b < 24; b++) sit += av1i_census[5][b];
    fprintf(stderr, "CENSUS totalsym=%llu searchiters=%llu (%.2f/sym)\n",
            tot, sit, tot ? (double)sit / (double)tot : 0.0);
    for (int k = 0; k < 8; k++) {
        int any = 0;
        for (int b = 0; b < 24; b++) if (av1i_census[k][b]) { any = 1; break; }
        if (!any) continue;
        fprintf(stderr, "CENSUS %s:", kind[k]);
        for (int b = 0; b < 24; b++)
            if (av1i_census[k][b])
                fprintf(stderr, " %d=%llu", b, av1i_census[k][b]);
        fprintf(stderr, "\n");
    }
    /* MC path census (av1_inter.c __thread counters; sequential decode
     * = one thread, so the values are the run totals). */
    {
        extern __thread long av1_mc_path[4];
        fprintf(stderr, "CENSUS mcpath: copy=%ld interior=%ld edge=%ld "
                "scaled=%ld\n", av1_mc_path[0], av1_mc_path[1],
                av1_mc_path[2], av1_mc_path[3]);
    }
    /* blend-path census (same contract as mcpath). */
    {
        extern __thread long av1_blend_path[6];
        fprintf(stderr, "CENSUS blendpath: avg=%ld dist=%ld wedge=%ld "
                "diffwtd=%ld interintra=%ld copyout=%ld\n",
                av1_blend_path[0], av1_blend_path[1], av1_blend_path[2],
                av1_blend_path[3], av1_blend_path[4], av1_blend_path[5]);
    }
    /* MC size census (av1_mc_size decl in av1_inter.c): w-major
     * 6x6 grid, rows = w in {4,8,16,32,64,*}, cols = h same order. */
    {
        extern __thread unsigned long long av1_mc_size[36];
        static const int szv_[6] = {4, 8, 16, 32, 64, -1};
        for (int wi = 0; wi < 6; wi++) {
            int any = 0;
            for (int hi = 0; hi < 6; hi++) if (av1_mc_size[wi*6+hi]) any = 1;
            if (!any) continue;
            fprintf(stderr, "CENSUS mcsize w=%d:", szv_[wi]);
            for (int hi = 0; hi < 6; hi++)
                if (av1_mc_size[wi*6+hi])
                    fprintf(stderr, " h%d=%llu", szv_[hi], av1_mc_size[wi*6+hi]);
            fprintf(stderr, "\n");
        }
    }
    /* tu/eob + br/gol kinds print raw counts (no percent base) */
}
#endif /* AV1_CENSUS */

/* Tile threading: plain OS threads (Win32 on the shipped player build,
 * pthreads everywhere else). No condition variables or persistent pool
 * are needed: tiles within one tile group are fully independent (see
 * the design note above av1_tp_run_tiles), so each parallel tile group
 * spawns worker threads, they drain a shared ticket, and the caller
 * joins them before any loop filter / output / reference update runs. */
#if defined(_WIN32)
#include <windows.h>
#include <intrin.h>   /* __cpuid/__cpuidex: topo CPUID fallback */
#else
#include <pthread.h>
#include <semaphore.h>   /* persistent tile pool (LF-pool twin) */
#include <unistd.h>   /* sysconf(_SC_NPROCESSORS_ONLN) */
#include <sched.h>    /* sched_yield for the adaptive backoff twin */
#endif

#if defined(__SSE2__) && (defined(__x86_64__) || defined(__i386__))
#include <emmintrin.h>
#include <immintrin.h>   /* AVX2 intrinsics used via target("avx2") twins */
/* 4-byte unaligned-safe load/store helpers. */
static inline __attribute__((always_inline)) int ld4(const uint8_t *p) {
    int v;
    memcpy(&v, p, 4);
    return v;
}
static inline __attribute__((always_inline)) void st4(uint8_t *p, int v) {
    memcpy(p, &v, 4);
}

/* AVX2 capability probe for the reconstruction add (twin-gated):
 * BRAN_NO_AVX2RECON=1 forces the SSE2 path on AVX2-capable CI boxes. */
static int recon_have_avx2(void) {
    static _Thread_local int cached = -1;
    if (cached < 0) {
        cached = __builtin_cpu_supports("avx2") ? 1 : 0;
        if (cached && getenv && getenv("BRAN_NO_AVX2RECON")) cached = 0;
    }
    return cached;
}

/* DFD SPEED ROUND -- the 2x2 residual fold-add's AVX2 twin + probe
 * (definitions below, ahead of the palette section; the declaration
 * here sits in front of recon_add_tu's fit branch, the first user).
 * BRAN_NO_AVX2FOLD=1 pins the scalar fold for the gates' hash A/B
 * (the same env pins av1_pred.c's fold-store twin). */
static int fold_have_avx2(void);
__attribute__((target("avx2")))
static void recon_fold_add_avx2(uint8_t *rowp, int stride,
                                const int32_t *res, int w, int h);

/* 8-pixel/row twin of the SSE2 reconstruction add. Per-pixel op
 * sequence is IDENTICAL to the 4-wide kernel: packs_epi32 (signed
 * saturate int32->int16), add_epi16 (same possible wraparound),
 * packus_epi16 (== clip_pix8 for the same reason the SSE2 twin is:
 * both saturate to [0,255]). The 256-bit packs/packus forms leave
 * the wanted values in the low 8 output bytes (qword 0 after the
 * 0xD8 qword permute for the int32 narrowing, since packus's low
 * qword is already s0..7); byte results are therefore bit-exact
 * with the SSE2 kernel for every input. */
__attribute__((target("avx2")))
static void recon_add_tu_avx2(uint8_t *rowp, int stride, const int32_t *res,
                              int w, int h) {
    /* per-TU batch: row loop inside the avx2 function (was 23.5M
     * per-row calls/300f). Per-element op sequence and order are the
     * row twin's, rows walked top to bottom exactly as the old caller
     * loop did. */
    for (int i = 0; i < h; i++, rowp += stride, res += w) {
        int j = 0;
        for (; j + 8 <= w; j += 8) {
            __m256i r = _mm256_loadu_si256((const __m256i *)(res + j));
            __m256i r16 = _mm256_packs_epi32(r, r);
            r16 = _mm256_permute4x64_epi64(r16, 0xD8);
            __m256i d16 = _mm256_cvtepu8_epi16(
                _mm_loadl_epi64((const __m128i *)(rowp + j)));
            __m256i s16 = _mm256_add_epi16(d16, r16);
            __m256i pk = _mm256_packus_epi16(s16, s16);
            _mm_storel_epi64((__m128i *)(rowp + j),
                             _mm256_castsi256_si128(pk));
        }
        for (; j + 4 <= w; j += 4) {
            __m128i r = _mm_loadu_si128((const __m128i *)(res + j));
            __m128i r16 = _mm_packs_epi32(r, r);
            __m128i d16 = _mm_unpacklo_epi8(
                _mm_cvtsi32_si128(ld4(rowp + j)), _mm_setzero_si128());
            __m128i s16 = _mm_add_epi16(d16, r16);
            __m128i pk = _mm_packus_epi16(s16, s16);
            st4(rowp + j, _mm_cvtsi128_si32(pk));
        }
        for (; j < w; j++) {
            int v = rowp[j] + res[j];
            rowp[j] = (uint8_t)av1_clip_pix8(v);
        }
    }
}

/* ===== THE R18 WRITEBACK TWINS (fold_have_avx2 family) =====
 * The v10 exact-luma writeback's six scalar hot loops (the inter and
 * intra exact folds + the odd/even-row shadow mirrors in
 * nec_write_recon) were the recon stage's largest scalar block left
 * (the r17 S4 profile: nec_write_recon 3.0s self + the intra fold's
 * share of reconstruct's 1.7s self, ~12% of the v10 thread budget).
 * Every op is integer and SIMD-exact:
 *   row add:  cv = clip8(pred[c] + res[c])  -- widen, add, min/max,
 *             the same packs/packus narrowing recipe as
 *             recon_add_tu_avx2 (bit-exact for all inputs).
 *   exact fold: clip each of the quad's 4 samples, box-sum, then
 *             v = (s+2)>>2 with the half-to-even demotion
 *             (tie==2 && v odd -> v--): all bitwise on epi32; v in
 *             [0,255] makes packus safe, s-4v in [-2,2] makes the
 *             signed packs safe.
 * Flipped transforms (FLIPADST) and sub-width tails keep the scalar
 * path -- the flip mirrors are shuffles the rare path should pay
 * for, and the tails are <=3 lanes. BRAN_NO_AVX2FOLD=1 pins every
 * twin off (the gates' hash A/B). */
__attribute__((target("avx2")))
static void nec_row_sp_avx2(uint8_t *dst, uint8_t *dst2,
                            const uint8_t *prow, const int32_t *rrow,
                            int n) {
    const __m256i HI = _mm256_set1_epi32(255);
    int j = 0;
    for (; j + 8 <= n; j += 8) {
        __m256i p = _mm256_cvtepu8_epi32(
            _mm_loadl_epi64((const __m128i *)(prow + j)));
        __m256i r = _mm256_loadu_si256((const __m256i *)(rrow + j));
        __m256i v = _mm256_add_epi32(p, r);
        v = _mm256_min_epi32(_mm256_max_epi32(v, _mm256_setzero_si256()),
                             HI);
        __m256i v16 = _mm256_permute4x64_epi64(
            _mm256_packs_epi32(v, v), 0xD8);
        __m256i v8 = _mm256_packus_epi16(v16, v16);
        _mm_storel_epi64((__m128i *)(dst + j),
                         _mm256_castsi256_si128(v8));
        if (dst2) _mm_storel_epi64((__m128i *)(dst2 + j),
                                   _mm256_castsi256_si128(v8));
    }
    for (; j < n; j++) {
        int v = prow[j] + rrow[j];
        dst[j] = (uint8_t)(v < 0 ? 0 : (v > 255 ? 255 : v));
        if (dst2) dst2[j] = dst[j];
    }
}
/* same, pred row = int16 pred_buf samples (the intra path) */
__attribute__((target("avx2")))
static void nec_row_pb_avx2(uint8_t *dst, uint8_t *dst2,
                            const int16_t *prow, const int32_t *rrow,
                            int n) {
    const __m256i HI = _mm256_set1_epi32(255);
    int j = 0;
    for (; j + 8 <= n; j += 8) {
        __m256i p = _mm256_cvtepi16_epi32(
            _mm_loadu_si128((const __m128i *)(prow + j)));
        __m256i r = _mm256_loadu_si256((const __m256i *)(rrow + j));
        __m256i v = _mm256_add_epi32(p, r);
        v = _mm256_min_epi32(_mm256_max_epi32(v, _mm256_setzero_si256()),
                             HI);
        __m256i v16 = _mm256_permute4x64_epi64(
            _mm256_packs_epi32(v, v), 0xD8);
        __m256i v8 = _mm256_packus_epi16(v16, v16);
        _mm_storel_epi64((__m128i *)(dst + j),
                         _mm256_castsi256_si128(v8));
        if (dst2) _mm_storel_epi64((__m128i *)(dst2 + j),
                                   _mm256_castsi256_si128(v8));
    }
    for (; j < n; j++) {
        int v = prow[j] + rrow[j];
        dst[j] = (uint8_t)(v < 0 ? 0 : (v > 255 ? 255 : v));
        if (dst2) dst2[j] = dst[j];
    }
}
/* the exact fold, pred rows = uint8 (the inter v3/v10 MC scratch).
 * cells = w>>1 output cells; writes out[0..cells) and, when rq !=
 * NULL, the int8 residue row rq[0..cells). */
__attribute__((target("avx2")))
static void nec_fold_sp_avx2(uint8_t *out, const uint8_t *p0,
                             const uint8_t *p1, const int32_t *r0,
                             const int32_t *r1, int cells, int8_t *rq) {
    const __m256i HI = _mm256_set1_epi32(255);
    const __m256i TWO = _mm256_set1_epi32(2);
    const __m256i THREE = _mm256_set1_epi32(3);
    const __m256i PERM = _mm256_setr_epi32(0, 1, 4, 5, 6, 7, 6, 7);
    int j = 0;
    for (; j + 4 <= cells; j += 4) {
        __m256i a = _mm256_cvtepu8_epi32(
            _mm_loadl_epi64((const __m128i *)(p0 + 2 * j)));
        __m256i b = _mm256_cvtepu8_epi32(
            _mm_loadl_epi64((const __m128i *)(p1 + 2 * j)));
        __m256i ra = _mm256_loadu_si256((const __m256i *)(r0 + 2 * j));
        __m256i rb = _mm256_loadu_si256((const __m256i *)(r1 + 2 * j));
        a = _mm256_min_epi32(
            _mm256_max_epi32(_mm256_add_epi32(a, ra),
                             _mm256_setzero_si256()), HI);
        b = _mm256_min_epi32(
            _mm256_max_epi32(_mm256_add_epi32(b, rb),
                             _mm256_setzero_si256()), HI);
        /* per-cell sums: hadd pairs the quad columns, PERM gathers
         * the 4 cell sums into lanes 0..3 */
        __m256i s = _mm256_permutevar8x32_epi32(
            _mm256_hadd_epi32(_mm256_add_epi32(a, b),
                              _mm256_add_epi32(a, b)), PERM);
        __m256i v = _mm256_srai_epi32(_mm256_add_epi32(s, TWO), 2);
        __m256i tie = _mm256_cmpeq_epi32(
            _mm256_and_si256(s, THREE), TWO);
        __m256i fix = _mm256_and_si256(tie, _mm256_and_si256(
            v, _mm256_set1_epi32(1)));
        v = _mm256_sub_epi32(v, fix);
        __m256i v16 = _mm256_permute4x64_epi64(
            _mm256_packs_epi32(v, v), 0xD8);
        *(uint32_t *)(out + j) = (uint32_t)_mm_cvtsi128_si32(
            _mm256_castsi256_si128(
                _mm256_packus_epi16(v16, v16)));
        if (rq) {
            __m256i res = _mm256_sub_epi32(
                s, _mm256_slli_epi32(v, 2));
            __m256i r16 = _mm256_permute4x64_epi64(
                _mm256_packs_epi32(res, res), 0xD8);
            *(int32_t *)(rq + j) = _mm_cvtsi128_si32(
                _mm256_castsi256_si128(
                    _mm256_packs_epi16(r16, r16)));
        }
    }
    for (; j < cells; j++) {
        int dX0 = 2 * j, dX1 = 2 * j + 1;
        int a = p0[dX0] + r0[dX0];
        int b = p0[dX1] + r0[dX1];
        int c = p1[dX0] + r1[dX0];
        int e = p1[dX1] + r1[dX1];
        a = a < 0 ? 0 : (a > 255 ? 255 : a);
        b = b < 0 ? 0 : (b > 255 ? 255 : b);
        c = c < 0 ? 0 : (c > 255 ? 255 : c);
        e = e < 0 ? 0 : (e > 255 ? 255 : e);
        int s2 = a + b + c + e;
        int v = (s2 + 2) >> 2;
        if ((s2 & 3) == 2 && (v & 1)) v--;
        out[j] = (uint8_t)v;
        if (rq) rq[j] = (int8_t)(s2 - 4 * v);
    }
}
/* the exact fold, pred rows = int16 pred_buf (the intra path) */
__attribute__((target("avx2")))
static void nec_fold_pb_avx2(uint8_t *out, const int16_t *p0,
                             const int16_t *p1, const int32_t *r0,
                             const int32_t *r1, int cells, int8_t *rq) {
    const __m256i HI = _mm256_set1_epi32(255);
    const __m256i TWO = _mm256_set1_epi32(2);
    const __m256i THREE = _mm256_set1_epi32(3);
    const __m256i PERM = _mm256_setr_epi32(0, 1, 4, 5, 6, 7, 6, 7);
    int j = 0;
    for (; j + 4 <= cells; j += 4) {
        __m256i a = _mm256_cvtepi16_epi32(
            _mm_loadu_si128((const __m128i *)(p0 + 2 * j)));
        __m256i b = _mm256_cvtepi16_epi32(
            _mm_loadu_si128((const __m128i *)(p1 + 2 * j)));
        __m256i ra = _mm256_loadu_si256((const __m256i *)(r0 + 2 * j));
        __m256i rb = _mm256_loadu_si256((const __m256i *)(r1 + 2 * j));
        a = _mm256_min_epi32(
            _mm256_max_epi32(_mm256_add_epi32(a, ra),
                             _mm256_setzero_si256()), HI);
        b = _mm256_min_epi32(
            _mm256_max_epi32(_mm256_add_epi32(b, rb),
                             _mm256_setzero_si256()), HI);
        __m256i s = _mm256_permutevar8x32_epi32(
            _mm256_hadd_epi32(_mm256_add_epi32(a, b),
                              _mm256_add_epi32(a, b)), PERM);
        __m256i v = _mm256_srai_epi32(_mm256_add_epi32(s, TWO), 2);
        __m256i tie = _mm256_cmpeq_epi32(
            _mm256_and_si256(s, THREE), TWO);
        __m256i fix = _mm256_and_si256(tie, _mm256_and_si256(
            v, _mm256_set1_epi32(1)));
        v = _mm256_sub_epi32(v, fix);
        __m256i v16 = _mm256_permute4x64_epi64(
            _mm256_packs_epi32(v, v), 0xD8);
        *(uint32_t *)(out + j) = (uint32_t)_mm_cvtsi128_si32(
            _mm256_castsi256_si128(
                _mm256_packus_epi16(v16, v16)));
        if (rq) {
            __m256i res = _mm256_sub_epi32(
                s, _mm256_slli_epi32(v, 2));
            __m256i r16 = _mm256_permute4x64_epi64(
                _mm256_packs_epi32(res, res), 0xD8);
            *(int32_t *)(rq + j) = _mm_cvtsi128_si32(
                _mm256_castsi256_si128(
                    _mm256_packs_epi16(r16, r16)));
        }
    }
    for (; j < cells; j++) {
        int dX0 = 2 * j, dX1 = 2 * j + 1;
        int a = p0[dX0] + r0[dX0];
        int b = p0[dX1] + r0[dX1];
        int c = p1[dX0] + r1[dX0];
        int e = p1[dX1] + r1[dX1];
        a = a < 0 ? 0 : (a > 255 ? 255 : a);
        b = b < 0 ? 0 : (b > 255 ? 255 : b);
        c = c < 0 ? 0 : (c > 255 ? 255 : c);
        e = e < 0 ? 0 : (e > 255 ? 255 : e);
        int s2 = a + b + c + e;
        int v = (s2 + 2) >> 2;
        if ((s2 & 3) == 2 && (v & 1)) v--;
        out[j] = (uint8_t)v;
        if (rq) rq[j] = (int8_t)(s2 - 4 * v);
    }
}

/* AVX2 capability probe for the dequant stage (twin gate:
 * BRAN_NO_AVX2DEQ=1 forces the scalar loop). */
static int deq_have_avx2(void) {
    static _Thread_local int cached = -1;
    if (cached < 0) {
        cached = __builtin_cpu_supports("avx2") ? 1 : 0;
        if (cached && getenv && getenv("BRAN_NO_AVX2DEQ")) cached = 0;
    }
    return cached;
}

/* eob-bounded dequant A/B twin. BRAN_NO_DQBOUND=1
 * dequantizes the full tw x th of every TU again (the walk);
 * the Dequant zero watermark is maintained on both sides. */
#define AV1_DQ_MAGIC 0x53373730u   /* " " */
static int dq_bound_off(void) {
    static _Thread_local int cached = -1;
    if (cached < 0) cached = getenv("BRAN_NO_DQBOUND") ? 1 : 0;
    return cached;
}

/* AVX2 dequant twin: 8 coefficients per iteration.
 * Scalar per entry (q != 0):
 *   dq = q * acq;  sign = dq<0?-1:1;  a = |dq|;
 *   out = clip(sign * ((a & 0xFFFFFF) >> sh), -lim, lim-1)
 * Vector lane sequence: vpmulld (same 32-bit product bits as the
 * scalar's int32 multiply), vpabsd, and-mask 0xFFFFFF, vpsrlvd (the
 * same variable shift amount), sign restoration with vpsignd(s, dq)
 * -- vpsignd(s,0)=0 matches the scalar's dq==0 case because s is
 * already 0 there; min/max epi32 = clip for the exact [-lim, lim-1]
 * bounds. q==0 lanes: dq=0 -> a=0 -> s=0 -> 0, identical to the
 * scalar's Dequant=0 store. */
__attribute__((target("avx2")))
static void dequant_row_avx2(const int32_t *q, int32_t *out, int n,
                             int acq, int sh, int lim) {
    const __m256i ACQ = _mm256_set1_epi32(acq);
    const __m256i MASK = _mm256_set1_epi32((int32_t)0xFFFFFF);
    const __m256i SH = _mm256_set1_epi32(sh);
    const __m256i LO = _mm256_set1_epi32(-lim);
    const __m256i HI = _mm256_set1_epi32(lim - 1);
    int j = 0;
    for (; j + 8 <= n; j += 8) {
        __m256i v = _mm256_loadu_si256((const __m256i *)(q + j));
        __m256i dq = _mm256_mullo_epi32(v, ACQ);
        __m256i a = _mm256_abs_epi32(dq);
        __m256i m = _mm256_and_si256(a, MASK);
        __m256i s = _mm256_srlv_epi32(m, SH);
        __m256i signedv = _mm256_sign_epi32(s, dq);   /* 0/neg/pos as scalar */
        __m256i r = _mm256_max_epi32(signedv, LO);
        r = _mm256_min_epi32(r, HI);
        _mm256_storeu_si256((__m256i *)(out + j), r);
    }
    for (; j < n; j++) {
        int32_t qv = q[j];
        if (!qv) { out[j] = 0; continue; }
        int32_t dqv = qv * (int32_t)acq;
        int sign = dqv < 0 ? -1 : 1;
        int32_t av = dqv < 0 ? -dqv : dqv;
        out[j] = av1_clip(sign * (int32_t)((av & 0xFFFFFF) >> sh),
                          -lim, lim - 1);
    }
}

/* quantization-matrix twin. Identical lane sequence to
 * dequant_row_avx2, but the per-coefficient quantizer q2[0..n) is
 * LOADED instead of broadcast: q2[j] = Round2(acq * W[pos], 5) with
 * W the normative Quantizer_Matrix row (spec 7.12.3 step 1b). Same
 * vpmulld/vpabsd/and/srlv/sign/min-max bit recipe, so the QM path
 * stays bit-identical to its scalar twin below (BRAN_NO_AVX2DEQ
 * forces that one for the twin gate). */
__attribute__((target("avx2")))
static void dequant_row_avx2_qm(const int32_t *q, int32_t *out, int n,
                                const int32_t *q2, int sh, int lim) {
    const __m256i MASK = _mm256_set1_epi32((int32_t)0xFFFFFF);
    const __m256i SH = _mm256_set1_epi32(sh);
    const __m256i LO = _mm256_set1_epi32(-lim);
    const __m256i HI = _mm256_set1_epi32(lim - 1);
    int j = 0;
    for (; j + 8 <= n; j += 8) {
        __m256i v = _mm256_loadu_si256((const __m256i *)(q + j));
        __m256i Q2 = _mm256_loadu_si256((const __m256i *)(q2 + j));
        __m256i dq = _mm256_mullo_epi32(v, Q2);
        __m256i a = _mm256_abs_epi32(dq);
        __m256i m = _mm256_and_si256(a, MASK);
        __m256i s = _mm256_srlv_epi32(m, SH);
        __m256i signedv = _mm256_sign_epi32(s, dq);
        __m256i r = _mm256_max_epi32(signedv, LO);
        r = _mm256_min_epi32(r, HI);
        _mm256_storeu_si256((__m256i *)(out + j), r);
    }
    for (; j < n; j++) {
        int32_t qv = q[j];
        if (!qv) { out[j] = 0; continue; }
        int32_t dqv = qv * q2[j];
        int sign = dqv < 0 ? -1 : 1;
        int32_t av = dqv < 0 ? -dqv : dqv;
        out[j] = av1_clip(sign * (int32_t)((av & 0xFFFFFF) >> sh),
                          -lim, lim - 1);
    }
}
#endif
#include "av1_scan.h"
#include "av1_qm_spec.h"   /* normative QM weight matrices */
#include "av1_profile.h"

/* ------------------------------------------------------------------ */
/* Coeff_Base_Ctx_Offset (spec 8.3.2)                                  */
/* ------------------------------------------------------------------ */
static const uint8_t coeff_base_ctx_offset[AV1_TX_SIZES_ALL][5][5] = {
    { { 0, 1, 6, 6, 0 },   { 1, 6, 6, 21, 0 },  { 6, 6, 21, 21, 0 },
      { 6, 21, 21, 21, 0 }, { 0, 0, 0, 0, 0 } },
    { { 0, 1, 6, 6, 21 },  { 1, 6, 6, 21, 21 }, { 6, 6, 21, 21, 21 },
      { 6, 21, 21, 21, 21 }, { 21, 21, 21, 21, 21 } },
    { { 0, 1, 6, 6, 21 },  { 1, 6, 6, 21, 21 }, { 6, 6, 21, 21, 21 },
      { 6, 21, 21, 21, 21 }, { 21, 21, 21, 21, 21 } },
    { { 0, 1, 6, 6, 21 },  { 1, 6, 6, 21, 21 }, { 6, 6, 21, 21, 21 },
      { 6, 21, 21, 21, 21 }, { 21, 21, 21, 21, 21 } },
    { { 0, 1, 6, 6, 21 },  { 1, 6, 6, 21, 21 }, { 6, 6, 21, 21, 21 },
      { 6, 21, 21, 21, 21 }, { 21, 21, 21, 21, 21 } },
    { { 0, 11, 11, 11, 0 }, { 11, 11, 11, 11, 0 }, { 6, 6, 21, 21, 0 },
      { 6, 21, 21, 21, 0 }, { 21, 21, 21, 21, 0 } },
    { { 0, 16, 6, 6, 21 }, { 16, 16, 6, 21, 21 }, { 16, 16, 21, 21, 21 },
      { 16, 16, 21, 21, 21 }, { 0, 0, 0, 0, 0 } },
    { { 0, 11, 11, 11, 11 }, { 11, 11, 11, 11, 11 }, { 6, 6, 21, 21, 21 },
      { 6, 21, 21, 21, 21 }, { 21, 21, 21, 21, 21 } },
    { { 0, 16, 6, 6, 21 }, { 16, 16, 6, 21, 21 }, { 16, 16, 21, 21, 21 },
      { 16, 16, 21, 21, 21 }, { 16, 16, 21, 21, 21 } },
    { { 0, 11, 11, 11, 11 }, { 11, 11, 11, 11, 11 }, { 6, 6, 21, 21, 21 },
      { 6, 21, 21, 21, 21 }, { 21, 21, 21, 21, 21 } },
    { { 0, 16, 6, 6, 21 }, { 16, 16, 6, 21, 21 }, { 16, 16, 21, 21, 21 },
      { 16, 16, 21, 21, 21 }, { 16, 16, 21, 21, 21 } },
    { { 0, 11, 11, 11, 11 }, { 11, 11, 11, 11, 11 }, { 6, 6, 21, 21, 21 },
      { 6, 21, 21, 21, 21 }, { 21, 21, 21, 21, 21 } },
    { { 0, 16, 6, 6, 21 }, { 16, 16, 6, 21, 21 }, { 16, 16, 21, 21, 21 },
      { 16, 16, 21, 21, 21 }, { 16, 16, 21, 21, 21 } },
    { { 0, 11, 11, 11, 0 }, { 11, 11, 11, 11, 0 }, { 6, 6, 21, 21, 0 },
      { 6, 21, 21, 21, 0 }, { 21, 21, 21, 21, 0 } },
    { { 0, 16, 6, 6, 21 }, { 16, 16, 6, 21, 21 }, { 16, 16, 21, 21, 21 },
      { 16, 16, 21, 21, 21 }, { 0, 0, 0, 0, 0 } },
    { { 0, 11, 11, 11, 11 }, { 11, 11, 11, 11, 11 }, { 6, 6, 21, 21, 21 },
      { 6, 21, 21, 21, 21 }, { 21, 21, 21, 21, 21 } },
    { { 0, 16, 6, 6, 21 }, { 16, 16, 6, 21, 21 }, { 16, 16, 21, 21, 21 },
      { 16, 16, 21, 21, 21 }, { 16, 16, 21, 21, 21 } },
    { { 0, 11, 11, 11, 11 }, { 11, 11, 11, 11, 11 }, { 6, 6, 21, 21, 21 },
      { 6, 21, 21, 21, 21 }, { 21, 21, 21, 21, 21 } },
    { { 0, 16, 6, 6, 21 }, { 16, 16, 6, 21, 21 }, { 16, 16, 21, 21, 21 },
      { 16, 16, 21, 21, 21 }, { 16, 16, 21, 21, 21 } }
};
static const int coeff_base_pos_ctx_offset[3] = {
    AV1_SIG_COEF_CONTEXTS_2D, AV1_SIG_COEF_CONTEXTS_2D + 5,
    AV1_SIG_COEF_CONTEXTS_2D + 10
};

/* Compound_Mode_Ctx_Map (spec 8.3.2) */
static const uint8_t compound_mode_ctx_map[3][AV1_COMP_NEWMV_CTXS] = {
    { 0, 1, 1, 1, 1 },
    { 1, 2, 3, 4, 4 },
    { 4, 4, 5, 6, 7 }
};

/* ------------------------------------------------------------------ */
/* Small helpers                                                       */
/* ------------------------------------------------------------------ */
/* mode-tree symbol reads decode through the per-SB msac cursor when
 * AV1_MSAC_CURSOR is on (av1_tile.h), else straight from t->msac */
#define SYM(cdf, n) AV1_TSYM(t, (cdf), (n))
#ifdef AV1_TRACE_LABELS
extern const char *av1_sym_label;
#define SYM(cdf, n) (av1_sym_label = __func__, AV1_TSYM(t, (cdf), (n)))
#endif
#define BOOL()      AV1_TBOOL(t)
#define LIT(n)      AV1_TLIT(t, (n))
#define NSYM(n)     AV1_TNS(t, (n))
/* binary symbols (31% of all reads on symbol-heavy content)
 * take the always-inline closed-form twin in cursor mode; the
 * compile twin and debug builds keep the generic reader. */
#ifdef AV1_MSAC_CURSOR
#define SYM2(cdf)   cur_symbol_n2((av1_cur_t *)(t)->curp, (cdf))
#else
#define SYM2(cdf)   AV1_MSAC_SYM(&(t)->msac, (cdf), 2)
#endif

static inline int is_inside(av1_tile_t *t, int r, int c) {
    return c >= t->MiColStart && c < t->MiColEnd &&
           r >= t->MiRowStart && r < t->MiRowEnd;
}

static inline size_t mi_idx(av1_tile_t *t, int r, int c) {
    return (size_t)r * t->d->mi.mi_stride + c;
}

static int seg_feature_active_idx(av1dec_t *d, int idx, int feature) {
    return d->fr.segmentation_enabled && d->fr.feature_enabled[idx][feature];
}
static int seg_feature_active(av1_tile_t *t, int feature) {
    return seg_feature_active_idx(t->d, t->segment_id, feature);
}

/* get_qindex (spec 7.12.2) */
static int get_qindex(av1_tile_t *t, int ignoreDeltaQ, int segmentId) {
    av1dec_t *d = t->d;
    if (seg_feature_active_idx(d, segmentId, AV1_SEG_LVL_ALT_Q)) {
        int data = d->fr.feature_data[segmentId][AV1_SEG_LVL_ALT_Q];
        int qindex = d->fr.base_q_idx + data;
        if (!ignoreDeltaQ && d->fr.delta_q_present)
            qindex = t->CurrentQIndex + data;
        return av1_clip(qindex, 0, 255);
    }
    if (!ignoreDeltaQ && d->fr.delta_q_present)
        return t->CurrentQIndex;
    return d->fr.base_q_idx;
}

static int is_directional_mode(int mode) {
    return mode >= AV1_V_PRED && mode <= AV1_D67_PRED;
}

/* neg_deinterleave (spec 5.11.9) */
static int neg_deinterleave(int diff, int ref, int max) {
    if (!ref) return diff;
    if (ref >= max - 1) return max - diff - 1;
    if (2 * ref < max) {
        if (diff <= 2 * ref) {
            if (diff & 1) return ref + ((diff + 1) >> 1);
            else return ref - (diff >> 1);
        }
        return diff;
    } else {
        if (diff <= 2 * (max - ref - 1)) {
            if (diff & 1) return ref + ((diff + 1) >> 1);
            else return ref - (diff >> 1);
        }
        return max - (diff + 1);
    }
}

/* get_relative_dist (spec 5.9.3) */
static int get_relative_dist(av1dec_t *d, int a, int b) {
    if (!d->seq.enable_order_hint) return 0;
    int diff = a - b;
    int m = 1 << (d->seq.order_hint_bits - 1);
    diff = (diff & (m - 1)) - (diff & m);
    return diff;
}

/* ------------------------------------------------------------------ */
/* Segmentation / skip / cdef / deltas                                 */
/* ------------------------------------------------------------------ */
static void read_segment_id(av1_tile_t *t) {
    av1dec_t *d = t->d;
    av1_mi_grid_t *g = &d->mi;
    int prevUL = -1, prevU = -1, prevL = -1;
    if (t->AvailU && t->AvailL)
        prevUL = g->segmentids[mi_idx(t, t->MiRow - 1, t->MiCol - 1)];
    if (t->AvailU)
        prevU = g->segmentids[mi_idx(t, t->MiRow - 1, t->MiCol)];
    if (t->AvailL)
        prevL = g->segmentids[mi_idx(t, t->MiRow, t->MiCol - 1)];
    int pred;
    if (prevU == -1) pred = (prevL == -1) ? 0 : prevL;
    else if (prevL == -1) pred = prevU;
    else pred = (prevUL == prevU) ? prevU : prevL;

    if (t->skip) {
        t->segment_id = pred;
    } else {
        int ctx;
        if (prevUL < 0) ctx = 0;
        else if (prevUL == prevU && prevUL == prevL) ctx = 2;
        else if (prevUL == prevU || prevUL == prevL || prevU == prevL) ctx = 1;
        else ctx = 0;
        /* The segment_id symbol is ALWAYS read over the full
         * MAX_SEGMENTS (8) alphabet: the CDF table is 8 entries wide
         * and the msac interval partition over 8 symbols is what
         * encoders write against. LastActiveSegId bounds only the
         * postprocessed value (neg_deinterleave's max, spec 6.10.8
         * conformance: the deinterleaved id is 0..LastActiveSegId) --
         * the v1.0.0 decoder read last_active+1 symbols instead, and
         * on streams with fewer than 8 active segments (rav1e's
         * 6-segment AQ: SEG_LVL_ALT_Q on ids 0..5) every segment_id
         * symbol misread and desynced the whole symbol stream: the
         * entire file decoded to grey mush (dav1d decodes it fine;
         * x264/SVT/aom files never exercised the path -- SVT does AQ
         * via delta_q, aom via 8-active or no segments, so every
         * standing gate stayed green). Verified bit-exact vs dav1d
         * on a rav1e speed-10 stream: 1350/1350 frames with the
         * full-alphabet read. */
        int diff = SYM(t->cdf->segment_id_cdf[ctx], AV1_MAX_SEGMENTS);
        t->segment_id = neg_deinterleave(diff, pred,
                                         d->fr.last_active_seg_id + 1);
    }
}

static void read_skip(av1_tile_t *t) {
    av1dec_t *d = t->d;
    av1_mi_grid_t *g = &d->mi;
    if (d->fr.seg_id_pre_skip && seg_feature_active(t, AV1_SEG_LVL_SKIP)) {
        t->skip = 1;
        return;
    }
    int ctx = 0;
    if (t->AvailU) ctx += g->skips[mi_idx(t, t->MiRow - 1, t->MiCol)];
    if (t->AvailL) ctx += g->skips[mi_idx(t, t->MiRow, t->MiCol - 1)];
    t->skip = SYM2(t->cdf->skip_cdf[ctx]);
}

static void read_skip_mode(av1_tile_t *t) {
    av1dec_t *d = t->d;
    av1_mi_grid_t *g = &d->mi;
    if (seg_feature_active(t, AV1_SEG_LVL_SKIP) ||
        seg_feature_active(t, AV1_SEG_LVL_REF_FRAME) ||
        seg_feature_active(t, AV1_SEG_LVL_GLOBALMV) ||
        !d->fr.skip_mode_present ||
        4 * av1_num_4x4_wide[t->MiSize] < 8 ||
        4 * av1_num_4x4_high[t->MiSize] < 8) {
        t->skip_mode = 0;
        return;
    }
    int ctx = 0;
    if (t->AvailU) ctx += g->skipmodes[mi_idx(t, t->MiRow - 1, t->MiCol)];
    if (t->AvailL) ctx += g->skipmodes[mi_idx(t, t->MiRow, t->MiCol - 1)];
    t->skip_mode = SYM2(t->cdf->skip_mode_cdf[ctx]);
}

static void read_cdef(av1_tile_t *t) {
    av1dec_t *d = t->d;
    if (t->skip || d->fr.coded_lossless || !d->seq.enable_cdef ||
        d->fr.allow_intrabc)
        return;
    int cdefSize4 = 16;   /* Num_4x4_Blocks_Wide[BLOCK_64X64] */
    int r = t->MiRow & ~(cdefSize4 - 1);
    int c = t->MiCol & ~(cdefSize4 - 1);
    av1_mi_grid_t *g = &d->mi;
    if (g->cdef_idx[(size_t)r * g->mi_stride + c] == (int8_t)-1) {
        int idx = (int)LIT(d->fr.cdef_bits);
        g->cdef_idx[(size_t)r * g->mi_stride + c] = (int8_t)idx;
        int w4 = av1_num_4x4_wide[t->MiSize];
        int h4 = av1_num_4x4_high[t->MiSize];
        for (int i = r; i < r + h4; i += cdefSize4)
            for (int j = c; j < c + w4; j += cdefSize4)
                g->cdef_idx[(size_t)i * g->mi_stride + j] = (int8_t)idx;
    }
}

static void read_delta_qindex(av1_tile_t *t) {
    av1dec_t *d = t->d;
    int sbSize = d->seq.use_128x128_superblock ? AV1_BLOCK_128X128
                                               : AV1_BLOCK_64X64;
    if (t->MiSize == sbSize && t->skip) return;
    if (t->ReadDeltas) {
        int delta_q_abs = SYM(t->cdf->delta_q_cdf, 4);
#ifdef AV1_BLOCK_STATS
        {
            extern int av1_dump_tx_blocks;
            if (av1_dump_tx_blocks && d->frame_counter == 1)
                fprintf(stderr, "DQ blk(%d,%d) abs=%d cur=%d res=%d\n", t->MiRow,
                        t->MiCol, delta_q_abs, t->CurrentQIndex,
                        d->fr.delta_q_res);
        }
#endif
        if (delta_q_abs == AV1_DELTA_Q_SMALL) {
            int rem_bits = (int)LIT(3);
            rem_bits++;
            int abs_bits = (int)LIT(rem_bits);
            delta_q_abs = abs_bits + (1 << rem_bits) + 1;
        }
        if (delta_q_abs) {
            int sign = (int)LIT(1);
            int reduced = sign ? -delta_q_abs : delta_q_abs;
            t->CurrentQIndex = av1_clip(
                t->CurrentQIndex + reduced * (1 << d->fr.delta_q_res), 1, 255);
        }
    }
}

static void read_delta_lf(av1_tile_t *t) {
    av1dec_t *d = t->d;
    int sbSize = d->seq.use_128x128_superblock ? AV1_BLOCK_128X128
                                               : AV1_BLOCK_64X64;
    if (t->MiSize == sbSize && t->skip) return;
    if (t->ReadDeltas && d->fr.delta_lf_present) {
        int frameLfCount = 1;
        if (d->fr.delta_lf_multi)
            frameLfCount = d->planes > 1 ? AV1_FRAME_LF_COUNT
                                         : (AV1_FRAME_LF_COUNT - 2);
        for (int i = 0; i < frameLfCount; i++) {
            int delta_lf_abs = SYM(t->cdf->delta_lf_cdf, 4);
            int deltaLfAbs;
            if (delta_lf_abs == AV1_DELTA_LF_SMALL) {
                int rem_bits = (int)LIT(3);
                int n = rem_bits + 1;
                int abs_bits = (int)LIT(n);
                deltaLfAbs = abs_bits + (1 << n) + 1;
            } else {
                deltaLfAbs = delta_lf_abs;
            }
            if (deltaLfAbs) {
                int sign = (int)LIT(1);
                int reduced = sign ? -deltaLfAbs : deltaLfAbs;
                t->DeltaLF[i] = av1_clip(t->DeltaLF[i] +
                                         (reduced << d->fr.delta_lf_res),
                                         -AV1_MAX_LOOP_FILTER,
                                         AV1_MAX_LOOP_FILTER);
            }
        }
    }
}

/* ------------------------------------------------------------------ */
/* Intra mode info                                                     */
/* ------------------------------------------------------------------ */
static void intra_segment_id(av1_tile_t *t) {
    av1dec_t *d = t->d;
    if (d->fr.segmentation_enabled) read_segment_id(t);
    else t->segment_id = 0;
    t->Lossless = 0;
    int q = get_qindex(t, 1, t->segment_id);
    if (q == 0 && d->fr.delta_q_y_dc == 0 && d->fr.delta_q_u_dc == 0 &&
        d->fr.delta_q_u_ac == 0 && d->fr.delta_q_v_dc == 0 &&
        d->fr.delta_q_v_ac == 0)
        t->Lossless = 1;
}

static void intra_angle_info_y(av1_tile_t *t) {
    t->AngleDeltaY = 0;
    if (t->MiSize >= AV1_BLOCK_8X8 && is_directional_mode(t->YMode)) {
        int d = SYM(t->cdf->angle_delta_cdf[t->YMode - AV1_V_PRED], 7);
        t->AngleDeltaY = d - AV1_MAX_ANGLE_DELTA;
    }
}

static void intra_angle_info_uv(av1_tile_t *t) {
    t->AngleDeltaUV = 0;
    if (t->MiSize >= AV1_BLOCK_8X8 && is_directional_mode(t->UVMode)) {
        int d = SYM(t->cdf->angle_delta_cdf[t->UVMode - AV1_V_PRED], 7);
        t->AngleDeltaUV = d - AV1_MAX_ANGLE_DELTA;
    }
}

static void read_cfl_alphas(av1_tile_t *t) {
    int signs = SYM(t->cdf->cfl_sign_cdf, 8);
    int signU = (signs + 1) / 3;
    int signV = (signs + 1) % 3;
    if (signU != AV1_CFL_SIGN_ZERO) {
        int u = SYM(t->cdf->cfl_alpha_cdf[(signU - 1) * 3 + signV], 16);
        t->CflAlphaU = 1 + u;
        if (signU == AV1_CFL_SIGN_NEG) t->CflAlphaU = -t->CflAlphaU;
    } else {
        t->CflAlphaU = 0;
    }
    if (signV != AV1_CFL_SIGN_ZERO) {
        int v = SYM(t->cdf->cfl_alpha_cdf[(signV - 1) * 3 + signU], 16);
        t->CflAlphaV = 1 + v;
        if (signV == AV1_CFL_SIGN_NEG) t->CflAlphaV = -t->CflAlphaV;
    } else {
        t->CflAlphaV = 0;
    }
}

static void filter_intra_mode_info(av1_tile_t *t) {
    av1dec_t *d = t->d;
    t->use_filter_intra = 0;
    int w = 4 * av1_num_4x4_wide[t->MiSize];
    int h = 4 * av1_num_4x4_high[t->MiSize];
    int mx = w > h ? w : h;
    if (d->seq.enable_filter_intra && t->YMode == AV1_DC_PRED &&
        t->PaletteSizeY == 0 && mx <= 32) {
        t->use_filter_intra = SYM(
            t->cdf->filter_intra_cdf[t->MiSize], 2);
        if (t->use_filter_intra)
            t->filter_intra_mode = SYM(t->cdf->filter_intra_mode_cdf, 5);
    }
}

/* get_palette_cache (spec 5.11.46) */
static int get_palette_cache(av1_tile_t *t, int plane, int *cache) {
    av1dec_t *d = t->d;
    av1_mi_grid_t *g = &d->mi;
    int aboveN = 0;
    if ((t->MiRow * AV1_MI_SIZE) % 64)
        aboveN = g->palette_sizes[plane][mi_idx(t, t->MiRow - 1, t->MiCol)];
    int leftN = 0;
    if (t->AvailL)
        leftN = g->palette_sizes[plane][mi_idx(t, t->MiRow, t->MiCol - 1)];
    int aboveIdx = 0, leftIdx = 0, n = 0;
    int *aboveColors = NULL, *leftColors = NULL;
    int aboveBuf[8], leftBuf[8];
    if (aboveN) {
        uint8_t *pc = g->palette_colors[plane];
        size_t base = mi_idx(t, t->MiRow - 1, t->MiCol) * AV1_PALETTE_COLORS;
        for (int i = 0; i < aboveN; i++)
            aboveBuf[i] = plane ? pc[base + i] : pc[base + i];
        /* for UV we stored only u colors in [0..7]; v colors unused here */
        aboveColors = aboveBuf;
    }
    if (leftN) {
        uint8_t *pc = g->palette_colors[plane];
        size_t base = mi_idx(t, t->MiRow, t->MiCol - 1) * AV1_PALETTE_COLORS;
        for (int i = 0; i < leftN; i++)
            leftBuf[i] = pc[base + i];
        leftColors = leftBuf;
    }
    if (!aboveColors && aboveN) aboveColors = aboveBuf;
    while (aboveIdx < aboveN && leftIdx < leftN) {
        int aboveC = aboveColors[aboveIdx];
        int leftC = leftColors[leftIdx];
        if (leftC < aboveC) {
            if (n == 0 || leftC != cache[n - 1]) cache[n++] = leftC;
            leftIdx++;
        } else {
            if (n == 0 || aboveC != cache[n - 1]) cache[n++] = aboveC;
            aboveIdx++;
            if (leftC == aboveC) leftIdx++;
        }
    }
    while (aboveIdx < aboveN) {
        int v = aboveColors[aboveIdx++];
        if (n == 0 || v != cache[n - 1]) cache[n++] = v;
    }
    while (leftIdx < leftN) {
        int v = leftColors[leftIdx++];
        if (n == 0 || v != cache[n - 1]) cache[n++] = v;
    }
    return n;
}

static void palette_mode_info(av1_tile_t *t) {
    av1dec_t *d = t->d;
    av1_mi_grid_t *g = &d->mi;
    int bsizeCtx = av1_mi_width_log2[t->MiSize] +
                   av1_mi_height_log2[t->MiSize] - 2;
    if (t->YMode == AV1_DC_PRED) {
        int pctx = 0;
        if (t->AvailU && g->palette_sizes[0][mi_idx(t, t->MiRow - 1,
                                                    t->MiCol)] > 0)
            pctx += 1;
        if (t->AvailL && g->palette_sizes[0][mi_idx(t, t->MiRow,
                                                    t->MiCol - 1)] > 0)
            pctx += 1;
        int has = SYM2(t->cdf->palette_y_mode_cdf[bsizeCtx][pctx]);
        if (has) {
            int sz = SYM(t->cdf->palette_y_size_cdf[bsizeCtx], 7);
            t->PaletteSizeY = sz + 2;
            int cache[16], cacheN = get_palette_cache(t, 0, cache);
            int idx = 0;
            for (int i = 0; i < cacheN && idx < t->PaletteSizeY; i++) {
                if (LIT(1)) t->palette_colors_y[idx++] = cache[i];
            }
            if (idx < t->PaletteSizeY)
                t->palette_colors_y[idx++] = (int)LIT(8);
            int paletteBits = 8;
            if (idx < t->PaletteSizeY) {
                int extra = (int)LIT(2);
                paletteBits = 5 + extra;
            }
            while (idx < t->PaletteSizeY) {
                int delta = (int)LIT(paletteBits);
                delta++;
                t->palette_colors_y[idx] = av1_clip_pix8(
                    t->palette_colors_y[idx - 1] + delta);
                /* Spec 5.11.46 (Y): range = (1<<BitDepth) - color - 1;
                 * paletteBits = Min(paletteBits, CeilLog2(range)). */
                int range = 256 - t->palette_colors_y[idx] - 1;
                int cb = av1_ceil_log2i((uint32_t)range);
                if (cb < paletteBits) paletteBits = cb;
                idx++;
            }
            /* insertion sort ascending */
            for (int i = 1; i < t->PaletteSizeY; i++) {
                int v = t->palette_colors_y[i], j = i - 1;
                while (j >= 0 && t->palette_colors_y[j] > v) {
                    t->palette_colors_y[j + 1] = t->palette_colors_y[j];
                    j--;
                }
                t->palette_colors_y[j + 1] = v;
            }
        }
    }
    if (t->HasChroma && t->UVMode == AV1_DC_PRED) {
        int has = SYM2(t->cdf->palette_uv_mode_cdf[t->PaletteSizeY > 0]);
        if (has) {
            int sz = SYM(t->cdf->palette_uv_size_cdf[bsizeCtx], 7);
            t->PaletteSizeUV = sz + 2;
            int cache[16], cacheN = get_palette_cache(t, 1, cache);
            int idx = 0;
            for (int i = 0; i < cacheN && idx < t->PaletteSizeUV; i++) {
                if (LIT(1)) t->palette_colors_u[idx++] = cache[i];
            }
            if (idx < t->PaletteSizeUV)
                t->palette_colors_u[idx++] = (int)LIT(8);
            int paletteBits = 8;
            if (idx < t->PaletteSizeUV) {
                int extra = (int)LIT(2);
                paletteBits = 5 + extra;
            }
            while (idx < t->PaletteSizeUV) {
                /* Spec 5.11.46 (U): palette_delta_u is NOT incremented
                 * (unlike the Y plane) and range has no -1. */
                int delta = (int)LIT(paletteBits);
                t->palette_colors_u[idx] = av1_clip_pix8(
                    t->palette_colors_u[idx - 1] + delta);
                int range = 256 - t->palette_colors_u[idx];
                int cb = av1_ceil_log2i((uint32_t)range);
                if (cb < paletteBits) paletteBits = cb;
                idx++;
            }
            for (int i = 1; i < t->PaletteSizeUV; i++) {
                int v = t->palette_colors_u[i], j = i - 1;
                while (j >= 0 && t->palette_colors_u[j] > v) {
                    t->palette_colors_u[j + 1] = t->palette_colors_u[j];
                    j--;
                }
                t->palette_colors_u[j + 1] = v;
            }
            int delta_encode_v = (int)LIT(1);
            if (delta_encode_v) {
                int extra = (int)LIT(2);
                int paletteBitsV = 4 + extra;
                t->palette_colors_v[0] = (int)LIT(8);
                for (idx = 1; idx < t->PaletteSizeUV; idx++) {
                    int delta = (int)LIT(paletteBitsV);
                    if (delta) {
                        if (LIT(1)) delta = -delta;
                    }
                    int val = t->palette_colors_v[idx - 1] + delta;
                    if (val < 0) val += 256;
                    if (val >= 256) val -= 256;
                    t->palette_colors_v[idx] = av1_clip_pix8(val);
                }
            } else {
                for (idx = 0; idx < t->PaletteSizeUV; idx++)
                    t->palette_colors_v[idx] = (int)LIT(8);
            }
        }
    }
}

static void intra_frame_mode_info(av1_tile_t *t) {
    av1dec_t *d = t->d;
    av1_mi_grid_t *g = &d->mi;
    t->skip = 0;
    if (d->fr.seg_id_pre_skip) intra_segment_id(t);
    t->skip_mode = 0;
    read_skip(t);
    if (!d->fr.seg_id_pre_skip) intra_segment_id(t);
    read_cdef(t);
    read_delta_qindex(t);
    read_delta_lf(t);
    t->ReadDeltas = 0;
    t->RefFrame[0] = AV1_INTRA_FRAME;
    t->RefFrame[1] = AV1_NONE_FRAME;
    if (d->fr.allow_intrabc) {
        t->use_intrabc = SYM2(t->cdf->intrabc_cdf);
    } else {
        t->use_intrabc = 0;
    }
    if (t->use_intrabc) {
        t->is_inter = 1;
        t->YMode = AV1_DC_PRED;
        t->UVMode = AV1_DC_PRED;
        t->motion_mode = 0;
        t->compound_type = 0;
        t->PaletteSizeY = 0;
        t->PaletteSizeUV = 0;
        t->interp_filter[0] = AV1_BILINEAR;
        t->interp_filter[1] = AV1_BILINEAR;
        AV1_PROF_ENTER(AV1_PROF_MVSTACK);
        av1_find_mv_stack(t, 0);
        AV1_PROF_LEAVE();
        av1_assign_mv(t, 0);
    } else {
        t->is_inter = 0;
        /* intra_frame_y_mode: ctx from above/left modes (8.3.2) */
        int abovemode = AV1_DC_PRED, leftmode = AV1_DC_PRED;
        if (t->AvailU)
            abovemode = g->ymodes[mi_idx(t, t->MiRow - 1, t->MiCol)];
        if (t->AvailL)
            leftmode = g->ymodes[mi_idx(t, t->MiRow, t->MiCol - 1)];
        int actx = av1_intra_mode_context[abovemode];
        int lctx = av1_intra_mode_context[leftmode];
#ifdef AV1_BLOCK_STATS
        {
            extern int av1_trace_syms;
            if (av1_trace_syms)
                fprintf(stderr, "MK ymode blk(%d,%d) above%d left%d actx%d lctx%d\n",
                        t->MiRow, t->MiCol, abovemode, leftmode, actx, lctx);
        }
#endif
        t->YMode = SYM(t->cdf->intra_frame_y_mode_cdf[actx][lctx], 13);
        intra_angle_info_y(t);
        if (t->HasChroma) {
            int useCfl;
            int mx = av1_num_4x4_wide[t->MiSize] > av1_num_4x4_high[t->MiSize]
                     ? av1_num_4x4_wide[t->MiSize]
                     : av1_num_4x4_high[t->MiSize];
            int maxwh = 4 * mx;
#ifdef AV1_BLOCK_STATS
            { extern int av1_trace_syms;
              if (av1_trace_syms)
                fprintf(stderr, "UVMODE blk(%d,%d) sz%d mx%d maxwh%d lossless%d\n",
                        t->MiRow, t->MiCol, t->MiSize, mx, maxwh, t->Lossless); }
#endif
            int cflAllowed = (t->Lossless &&
                              av1_subsampled_size[t->MiSize]
                                  [d->seq.subsampling_x][d->seq.subsampling_y]
                                  == AV1_BLOCK_4X4) ||
                             (!t->Lossless && maxwh <= 32);
            if (cflAllowed)
                t->UVMode = SYM(t->cdf->uv_mode_cfl_allowed_cdf[t->YMode], 14);
            else
                t->UVMode = SYM(t->cdf->uv_mode_cfl_not_allowed_cdf[t->YMode], 13);
            (void)useCfl;
            if (t->UVMode == AV1_UV_CFL_PRED) read_cfl_alphas(t);
            intra_angle_info_uv(t);
        }
        t->PaletteSizeY = 0;
        t->PaletteSizeUV = 0;
        if (t->MiSize >= AV1_BLOCK_8X8 &&
            4 * av1_num_4x4_wide[t->MiSize] <= 64 &&
            4 * av1_num_4x4_high[t->MiSize] <= 64 &&
            d->fr.allow_screen_content_tools) {
            palette_mode_info(t);
        }
        filter_intra_mode_info(t);
    }
}

/* ------------------------------------------------------------------ */
/* Inter mode info                                                     */
/* ------------------------------------------------------------------ */
static void inter_segment_id(av1_tile_t *t, int preSkip) {
    av1dec_t *d = t->d;
    av1_mi_grid_t *g = &d->mi;
    if (d->fr.segmentation_enabled) {
        /* predictedSegmentId = get_segment_id (5.11.21) */
        int bw4 = av1_num_4x4_wide[t->MiSize];
        int bh4 = av1_num_4x4_high[t->MiSize];
        int xMis = d->mi.mi_cols - t->MiCol; if (xMis > bw4) xMis = bw4;
        int yMis = d->mi.mi_rows - t->MiRow; if (yMis > bh4) yMis = bh4;
        int seg = 7;
        for (int y = 0; y < yMis; y++)
            for (int x = 0; x < xMis; x++) {
                int s = d->prev_segment_ids[mi_idx(t, t->MiRow + y,
                                                   t->MiCol + x)];
                if (s < seg) seg = s;
            }
        int predictedSegmentId = seg;
        if (d->fr.segmentation_update_map) {
            if (preSkip && !d->fr.seg_id_pre_skip) {
                t->segment_id = 0;
                return;
            }
            if (!preSkip && t->skip) {
                int seg_id_predicted = 0;
                for (int i = 0; i < bw4; i++)
                    t->above_seg[t->MiCol + i] = (uint8_t)seg_id_predicted;
                for (int i = 0; i < bh4; i++)
                    t->left_seg[t->MiRow + i] = (uint8_t)seg_id_predicted;
                read_segment_id(t);
                return;
            }
            if (d->fr.segmentation_temporal_update) {
                int ctx = t->above_seg[t->MiCol] +
                          t->left_seg[t->MiRow];
                int seg_id_predicted = SYM(
                    t->cdf->segment_id_predicted_cdf[ctx], 2);
                if (seg_id_predicted) t->segment_id = predictedSegmentId;
                else read_segment_id(t);
                for (int i = 0; i < bw4; i++)
                    t->above_seg[t->MiCol + i] = (uint8_t)seg_id_predicted;
                for (int i = 0; i < bh4; i++)
                    t->left_seg[t->MiRow + i] = (uint8_t)seg_id_predicted;
            } else {
                read_segment_id(t);
            }
        } else {
            t->segment_id = predictedSegmentId;
        }
    } else {
        t->segment_id = 0;
    }
}

static void read_is_inter(av1_tile_t *t) {
    av1dec_t *d = t->d;
    av1_mi_grid_t *g = &d->mi;
    if (t->skip_mode) {
        t->is_inter = 1;
    } else if (seg_feature_active(t, AV1_SEG_LVL_REF_FRAME)) {
        t->is_inter = d->fr.feature_data[t->segment_id][AV1_SEG_LVL_REF_FRAME]
                      != AV1_INTRA_FRAME;
    } else if (seg_feature_active(t, AV1_SEG_LVL_GLOBALMV)) {
        t->is_inter = 1;
    } else {
        int aboveIntra = 1, leftIntra = 1;
        int aboveSingle = 1, leftSingle = 1;
        int AboveRefFrame[2], LeftRefFrame[2];
        AboveRefFrame[0] = t->AvailU
            ? g->refframes[mi_idx(t, t->MiRow - 1, t->MiCol) * 2]
            : AV1_INTRA_FRAME;
        LeftRefFrame[0] = t->AvailL
            ? g->refframes[mi_idx(t, t->MiRow, t->MiCol - 1) * 2]
            : AV1_INTRA_FRAME;
        AboveRefFrame[1] = t->AvailU
            ? g->refframes[mi_idx(t, t->MiRow - 1, t->MiCol) * 2 + 1]
            : AV1_NONE_FRAME;
        LeftRefFrame[1] = t->AvailL
            ? g->refframes[mi_idx(t, t->MiRow, t->MiCol - 1) * 2 + 1]
            : AV1_NONE_FRAME;
        aboveIntra = AboveRefFrame[0] <= AV1_INTRA_FRAME;
        leftIntra = LeftRefFrame[0] <= AV1_INTRA_FRAME;
        aboveSingle = AboveRefFrame[1] <= AV1_INTRA_FRAME;
        leftSingle = LeftRefFrame[1] <= AV1_INTRA_FRAME;
        int ctx;
        if (t->AvailU && t->AvailL)
            ctx = (leftIntra && aboveIntra) ? 3 : (leftIntra || aboveIntra);
        else if (t->AvailU || t->AvailL)
            ctx = 2 * (t->AvailU ? aboveIntra : leftIntra);
        else
            ctx = 0;
        (void)aboveSingle; (void)leftSingle;
        t->is_inter = SYM2(t->cdf->is_inter_cdf[ctx]);
    }
}

static int check_backward(int refFrame) {
    return refFrame >= AV1_BWDREF_FRAME && refFrame <= AV1_ALTREF_FRAME;
}

static int count_refs(av1_tile_t *t, int AboveRefFrame[2],
                      int LeftRefFrame[2], int frameType) {
    int c = 0;
    if (t->AvailU) {
        if (AboveRefFrame[0] == frameType) c++;
        if (AboveRefFrame[1] == frameType) c++;
    }
    if (t->AvailL) {
        if (LeftRefFrame[0] == frameType) c++;
        if (LeftRefFrame[1] == frameType) c++;
    }
    return c;
}
static int ref_count_ctx(int counts0, int counts1) {
    if (counts0 < counts1) return 0;
    if (counts0 == counts1) return 1;
    return 2;
}

static void read_ref_frames(av1_tile_t *t) {
    av1dec_t *d = t->d;
    av1_mi_grid_t *g = &d->mi;
    int AboveRefFrame[2], LeftRefFrame[2];
    AboveRefFrame[0] = t->AvailU
        ? g->refframes[mi_idx(t, t->MiRow - 1, t->MiCol) * 2]
        : AV1_INTRA_FRAME;
    LeftRefFrame[0] = t->AvailL
        ? g->refframes[mi_idx(t, t->MiRow, t->MiCol - 1) * 2]
        : AV1_INTRA_FRAME;
    AboveRefFrame[1] = t->AvailU
        ? g->refframes[mi_idx(t, t->MiRow - 1, t->MiCol) * 2 + 1]
        : AV1_NONE_FRAME;
    LeftRefFrame[1] = t->AvailL
        ? g->refframes[mi_idx(t, t->MiRow, t->MiCol - 1) * 2 + 1]
        : AV1_NONE_FRAME;
    int AboveIntra = AboveRefFrame[0] <= AV1_INTRA_FRAME;
    int LeftIntra = LeftRefFrame[0] <= AV1_INTRA_FRAME;
    int AboveSingle = AboveRefFrame[1] <= AV1_INTRA_FRAME;
    int LeftSingle = LeftRefFrame[1] <= AV1_INTRA_FRAME;

    if (t->skip_mode) {
        t->RefFrame[0] = d->fr.skip_mode_frame[0];
        t->RefFrame[1] = d->fr.skip_mode_frame[1];
    } else if (seg_feature_active(t, AV1_SEG_LVL_REF_FRAME)) {
        t->RefFrame[0] = d->fr.feature_data[t->segment_id][AV1_SEG_LVL_REF_FRAME];
        t->RefFrame[1] = AV1_NONE_FRAME;
    } else if (seg_feature_active(t, AV1_SEG_LVL_SKIP) ||
               seg_feature_active(t, AV1_SEG_LVL_GLOBALMV)) {
        t->RefFrame[0] = AV1_LAST_FRAME;
        t->RefFrame[1] = AV1_NONE_FRAME;
    } else {
        int bw4 = av1_num_4x4_wide[t->MiSize];
        int bh4 = av1_num_4x4_high[t->MiSize];
        int comp_mode = 0;
        if (d->fr.reference_select && ((bw4 < bh4 ? bw4 : bh4) >= 2)) {
            /* comp_mode ctx (8.3.2) */
            int ctx;
            if (t->AvailU && t->AvailL) {
                if (AboveSingle && LeftSingle)
                    ctx = check_backward(AboveRefFrame[0]) ^
                          check_backward(LeftRefFrame[0]);
                else if (AboveSingle)
                    ctx = 2 + (check_backward(AboveRefFrame[0]) || AboveIntra);
                else if (LeftSingle)
                    ctx = 2 + (check_backward(LeftRefFrame[0]) || LeftIntra);
                else
                    ctx = 4;
            } else if (t->AvailU) {
                if (AboveSingle) ctx = check_backward(AboveRefFrame[0]);
                else ctx = 3;
            } else if (t->AvailL) {
                if (LeftSingle) ctx = check_backward(LeftRefFrame[0]);
                else ctx = 3;
            } else {
                ctx = 1;
            }
            comp_mode = SYM2(t->cdf->comp_mode_cdf[ctx]);
        }
        if (comp_mode) {
            int comp_ref_type = 0;
            /* Spec 5.11.20 (read_ref_frames): comp_ref_type S() is read
             * for EVERY compound block -- NOT gated on
             * enable_masked_compound (that flag only gates comp_group_idx
             * in read_compound_type). Gating it here desynced the parse
             * on masked_compound=0 streams with compound blocks
             * (lr_crf* family: oh8+ frames read one bool fewer than the
             * bitstream has, truncating the tile decode). */
            if (1) {
                /* comp_ref_type ctx (spec 8.3.2) */
                int above0 = AboveRefFrame[0], above1 = AboveRefFrame[1];
                int left0 = LeftRefFrame[0], left1 = LeftRefFrame[1];
                int aboveCompInter =
                    t->AvailU && !AboveIntra && !AboveSingle;
                int leftCompInter = t->AvailL && !LeftIntra && !LeftSingle;
                int ctx;
#define IS_SAMEDIR(r0, r1) \
    ((r0) >= AV1_BWDREF_FRAME) == ((r1) >= AV1_BWDREF_FRAME)
                int aboveUniComp =
                    aboveCompInter && IS_SAMEDIR(above0, above1);
                int leftUniComp = leftCompInter && IS_SAMEDIR(left0, left1);
                if (t->AvailU && !AboveIntra && t->AvailL && !LeftIntra) {
                    int samedir = IS_SAMEDIR(above0, left0);
                    if (!aboveCompInter && !leftCompInter) {
                        ctx = 1 + 2 * samedir;
                    } else if (!aboveCompInter) {
                        ctx = !leftUniComp ? 1 : 3 + samedir;
                    } else if (!leftCompInter) {
                        ctx = !aboveUniComp ? 1 : 3 + samedir;
                    } else {
                        if (!aboveUniComp && !leftUniComp)
                            ctx = 0;
                        else if (!aboveUniComp || !leftUniComp)
                            ctx = 2;
                        else
                            ctx = 3 + ((above0 == AV1_BWDREF_FRAME) ==
                                       (left0 == AV1_BWDREF_FRAME));
                    }
                } else if (t->AvailU && t->AvailL) {
                    if (aboveCompInter)
                        ctx = 1 + 2 * aboveUniComp;
                    else if (leftCompInter)
                        ctx = 1 + 2 * leftUniComp;
                    else
                        ctx = 2;
                } else if (aboveCompInter) {
                    ctx = 4 * aboveUniComp;
                } else if (leftCompInter) {
                    ctx = 4 * leftUniComp;
                } else {
                    ctx = 2;
                }
#undef IS_SAMEDIR
#ifdef AV1_BLOCK_STATS
                if (getenv("AV1_DBG_CRTCTX"))
                    fprintf(stderr, "CRTCTX f%d.%d PRE-ctx=%d rows: %d %d %d %d %d\n",
                            d->frame_counter, d->obu_seq, ctx,
                            t->cdf->comp_ref_type_cdf[0][0],
                            t->cdf->comp_ref_type_cdf[1][0],
                            t->cdf->comp_ref_type_cdf[2][0],
                            t->cdf->comp_ref_type_cdf[3][0],
                            t->cdf->comp_ref_type_cdf[4][0]);
#endif
                comp_ref_type = SYM2(t->cdf->comp_ref_type_cdf[ctx]);
#ifdef AV1_BLOCK_STATS
                if (getenv("AV1_DBG_CRTCTX"))
                    fprintf(stderr, "CRTCTX f%d.%d POST ctx=%d val=%d\n",
                            d->frame_counter, d->obu_seq, ctx, comp_ref_type);
#endif
            }
            /* Spec 5.11.20: comp_ref_type == UNIDIR_COMP_REFERENCE (0)
             * reads the uni_comp_ref chain; BIDIR (1) reads comp_ref/
             * comp_bwdref. (Previously inverted - root cause of the
             * compound-ref desync on subB/subC.) */
            if (comp_ref_type == 0) {
                int uni_comp_ref = SYM(t->cdf->uni_comp_ref_cdf[
                    ref_count_ctx(
                        count_refs(t, AboveRefFrame, LeftRefFrame,
                                   AV1_LAST_FRAME) +
                        count_refs(t, AboveRefFrame, LeftRefFrame,
                                   AV1_LAST2_FRAME) +
                        count_refs(t, AboveRefFrame, LeftRefFrame,
                                   AV1_LAST3_FRAME) +
                        count_refs(t, AboveRefFrame, LeftRefFrame,
                                   AV1_GOLDEN_FRAME),
                        count_refs(t, AboveRefFrame, LeftRefFrame,
                                   AV1_BWDREF_FRAME) +
                        count_refs(t, AboveRefFrame, LeftRefFrame,
                                   AV1_ALTREF2_FRAME) +
                        count_refs(t, AboveRefFrame, LeftRefFrame,
                                   AV1_ALTREF_FRAME))][0], 2);
                if (uni_comp_ref) {
                    t->RefFrame[0] = AV1_BWDREF_FRAME;
                    t->RefFrame[1] = AV1_ALTREF_FRAME;
                } else {
                    int p1 = SYM(t->cdf->uni_comp_ref_cdf[ref_count_ctx(
                        count_refs(t, AboveRefFrame, LeftRefFrame,
                                   AV1_LAST2_FRAME),
                        count_refs(t, AboveRefFrame, LeftRefFrame,
                                   AV1_LAST3_FRAME) +
                        count_refs(t, AboveRefFrame, LeftRefFrame,
                                   AV1_GOLDEN_FRAME))][1], 2);
                    if (p1) {
                        int p2 = SYM(t->cdf->uni_comp_ref_cdf[ref_count_ctx(
                            count_refs(t, AboveRefFrame, LeftRefFrame,
                                       AV1_LAST3_FRAME),
                            count_refs(t, AboveRefFrame, LeftRefFrame,
                                       AV1_GOLDEN_FRAME))][2], 2);
                        if (p2) {
                            t->RefFrame[0] = AV1_LAST_FRAME;
                            t->RefFrame[1] = AV1_GOLDEN_FRAME;
                        } else {
                            t->RefFrame[0] = AV1_LAST_FRAME;
                            t->RefFrame[1] = AV1_LAST3_FRAME;
                        }
                    } else {
                        t->RefFrame[0] = AV1_LAST_FRAME;
                        t->RefFrame[1] = AV1_LAST2_FRAME;
                    }
                }
            } else {
                int comp_ref = SYM(t->cdf->comp_ref_cdf[ref_count_ctx(
                    count_refs(t, AboveRefFrame, LeftRefFrame, AV1_LAST_FRAME) +
                    count_refs(t, AboveRefFrame, LeftRefFrame, AV1_LAST2_FRAME),
                    count_refs(t, AboveRefFrame, LeftRefFrame, AV1_LAST3_FRAME) +
                    count_refs(t, AboveRefFrame, LeftRefFrame,
                               AV1_GOLDEN_FRAME))][0], 2);
                if (comp_ref == 0) {
                    int p1 = SYM(t->cdf->comp_ref_cdf[ref_count_ctx(
                        count_refs(t, AboveRefFrame, LeftRefFrame,
                                   AV1_LAST_FRAME),
                        count_refs(t, AboveRefFrame, LeftRefFrame,
                                   AV1_LAST2_FRAME))][1], 2);
                    t->RefFrame[0] = p1 ? AV1_LAST2_FRAME : AV1_LAST_FRAME;
                } else {
                    int p2 = SYM(t->cdf->comp_ref_cdf[ref_count_ctx(
                        count_refs(t, AboveRefFrame, LeftRefFrame,
                                   AV1_LAST3_FRAME),
                        count_refs(t, AboveRefFrame, LeftRefFrame,
                                   AV1_GOLDEN_FRAME))][2], 2);
                    t->RefFrame[0] = p2 ? AV1_GOLDEN_FRAME : AV1_LAST3_FRAME;
                }
                int comp_bwdref = SYM(t->cdf->comp_bwd_ref_cdf[ref_count_ctx(
                    count_refs(t, AboveRefFrame, LeftRefFrame,
                               AV1_BWDREF_FRAME) +
                    count_refs(t, AboveRefFrame, LeftRefFrame,
                               AV1_ALTREF2_FRAME),
                    count_refs(t, AboveRefFrame, LeftRefFrame,
                               AV1_ALTREF_FRAME))][0], 2);
                if (comp_bwdref == 0) {
                    int p1 = SYM(t->cdf->comp_bwd_ref_cdf[ref_count_ctx(
                        count_refs(t, AboveRefFrame, LeftRefFrame,
                                   AV1_BWDREF_FRAME),
                        count_refs(t, AboveRefFrame, LeftRefFrame,
                                   AV1_ALTREF2_FRAME))][1], 2);
                    t->RefFrame[1] = p1 ? AV1_ALTREF2_FRAME : AV1_BWDREF_FRAME;
                } else {
                    t->RefFrame[1] = AV1_ALTREF_FRAME;
                }
            }
        } else {
            int p1 = SYM(t->cdf->single_ref_cdf[ref_count_ctx(
                count_refs(t, AboveRefFrame, LeftRefFrame, AV1_LAST_FRAME) +
                count_refs(t, AboveRefFrame, LeftRefFrame, AV1_LAST2_FRAME) +
                count_refs(t, AboveRefFrame, LeftRefFrame, AV1_LAST3_FRAME) +
                count_refs(t, AboveRefFrame, LeftRefFrame, AV1_GOLDEN_FRAME),
                count_refs(t, AboveRefFrame, LeftRefFrame, AV1_BWDREF_FRAME) +
                count_refs(t, AboveRefFrame, LeftRefFrame, AV1_ALTREF2_FRAME) +
                count_refs(t, AboveRefFrame, LeftRefFrame,
                           AV1_ALTREF_FRAME))][0], 2);
            if (p1) {
                int p2 = SYM(t->cdf->single_ref_cdf[ref_count_ctx(
                    count_refs(t, AboveRefFrame, LeftRefFrame,
                               AV1_BWDREF_FRAME) +
                    count_refs(t, AboveRefFrame, LeftRefFrame,
                               AV1_ALTREF2_FRAME),
                    count_refs(t, AboveRefFrame, LeftRefFrame,
                               AV1_ALTREF_FRAME))][1], 2);
                if (p2 == 0) {
                    int p6 = SYM(t->cdf->single_ref_cdf[ref_count_ctx(
                        count_refs(t, AboveRefFrame, LeftRefFrame,
                                   AV1_BWDREF_FRAME),
                        count_refs(t, AboveRefFrame, LeftRefFrame,
                                   AV1_ALTREF2_FRAME))][5], 2);
                    t->RefFrame[0] = p6 ? AV1_ALTREF2_FRAME : AV1_BWDREF_FRAME;
                } else {
                    t->RefFrame[0] = AV1_ALTREF_FRAME;
                }
            } else {
                int p3 = SYM(t->cdf->single_ref_cdf[ref_count_ctx(
                    count_refs(t, AboveRefFrame, LeftRefFrame, AV1_LAST_FRAME) +
                    count_refs(t, AboveRefFrame, LeftRefFrame, AV1_LAST2_FRAME),
                    count_refs(t, AboveRefFrame, LeftRefFrame, AV1_LAST3_FRAME) +
                    count_refs(t, AboveRefFrame, LeftRefFrame,
                               AV1_GOLDEN_FRAME))][2], 2);
                if (p3) {
                    int p5 = SYM(t->cdf->single_ref_cdf[ref_count_ctx(
                        count_refs(t, AboveRefFrame, LeftRefFrame,
                                   AV1_LAST3_FRAME),
                        count_refs(t, AboveRefFrame, LeftRefFrame,
                                   AV1_GOLDEN_FRAME))][4], 2);
                    t->RefFrame[0] = p5 ? AV1_GOLDEN_FRAME : AV1_LAST3_FRAME;
                } else {
                    int p4 = SYM(t->cdf->single_ref_cdf[ref_count_ctx(
                        count_refs(t, AboveRefFrame, LeftRefFrame,
                                   AV1_LAST_FRAME),
                        count_refs(t, AboveRefFrame, LeftRefFrame,
                                   AV1_LAST2_FRAME))][3], 2);
                    t->RefFrame[0] = p4 ? AV1_LAST2_FRAME : AV1_LAST_FRAME;
                }
            }
            t->RefFrame[1] = AV1_NONE_FRAME;
        }
    }
}

static int has_nearmv(int YMode) {
    /* Spec 5.11.23: NEARMV || NEAR_NEARMV || NEAR_NEWMV || NEW_NEARMV.
     * Internal YMode numbering (5.11.30 with 8+compound_mode base):
     * single 0=NEWMV 1=NEARESTMV 2=NEARMV 3=GLOBALMV;
     * compound 8=NEAREST_NEARESTMV 9=NEAR_NEARMV 10=NEAREST_NEWMV
     * 11=NEW_NEARESTMV 12=NEAR_NEWMV 13=NEW_NEARMV 14=GLOBAL_GLOBALMV
     * 15=NEW_NEWMV. So the NEAR set is {2, 9, 12, 13}. */
    return YMode == 2 || YMode == 9 || YMode == 12 || YMode == 13;
}
static int get_mode(int YMode, int refList) {
    /* 5.11.30 get_mode: single modes 0..3 (NEWMV, NEARESTMV, NEARMV,
     * GLOBALMV); compound 8=NEAREST_NEARESTMV 9=NEAR_NEARMV
     * 10=NEAREST_NEWMV 11=NEW_NEARESTMV 12=NEAR_NEWMV 13=NEW_NEARMV
     * 14=GLOBAL_GLOBALMV 15=NEW_NEWMV. */
    if (refList == 0) {
        if (YMode < 8) return YMode;
        if (YMode == 15 || YMode == 11 || YMode == 13) return 0; /* NEWMV */
        if (YMode == 8 || YMode == 10) return 1;                 /* NEARESTMV */
        if (YMode == 9 || YMode == 12) return 2;                 /* NEARMV */
        return 3;                                                /* GLOBALMV */
    } else {
        if (YMode == 15 || YMode == 10 || YMode == 12) return 0; /* NEWMV */
        if (YMode == 8 || YMode == 11) return 1;                 /* NEARESTMV */
        if (YMode == 9 || YMode == 13) return 2;                 /* NEARMV */
        return 3;                                                /* GLOBALMV */
    }
}

static void read_motion_mode(av1_tile_t *t, int isCompound) {
    av1dec_t *d = t->d;
    if (t->skip_mode) { t->motion_mode = 0; return; }
    if (!d->fr.is_motion_mode_switchable) { t->motion_mode = 0; return; }
    int w = 4 * av1_num_4x4_wide[t->MiSize];
    int h = 4 * av1_num_4x4_high[t->MiSize];
    int mn = w < h ? w : h;
    if (mn < 8) { t->motion_mode = 0; return; }
    if (!d->fr.force_integer_mv &&
        (t->YMode == 3 /* GLOBALMV */ || t->YMode == 14 /* GLOBAL_GLOBALMV */)) {
        if (d->fr.gm_type[t->RefFrame[0]] > 1 /* TRANSLATION */) {
            t->motion_mode = 0;
            return;
        }
    }
    if (isCompound || t->RefFrame[1] == AV1_INTRA_FRAME ||
        !av1_has_overlappable_candidates(t)) {
        t->motion_mode = 0;
        return;
    }
    /* reorder (value-identical): the spec condition
     *   force_integer_mv || NumSamples == 0 || !allow_warped_motion || is_scaled
     * is true whenever ANY term is true, and NumSamples is consumed
     * ONLY by (a) that condition and (b) the LOCALWARP projection in
     * the ternary arm (motion_mode == 2 -- unreachable when the
     * condition is true). So when force_integer_mv, !allow_warped_
     * motion, or is_scaled already decides it, the sample search is
     * unobservable and can be skipped entirely. Order swapped: cheap
     * frame-constant flags first, the is_scaled ref-size loads next,
     * the find_warp_samples walk only on the still-undecided path.
     * Same symbol sequence for every stream (the arm chosen and the
     * symbols read depend only on the condition's value, which is
     * unchanged). */
    int num_samples = 0;
    int cond_true;
    if (d->fr.force_integer_mv || !d->fr.allow_warped_motion) {
        cond_true = 1;
    } else {
        /* is_scaled (5.11.27) */
        int scaled = 0;
        {
            /* DFD: both sides of the ratio are pixel-domain (the ref
             * metadata is stored >>fit_sh at the wrapup; the current
             * frame's side must shift with it or every ref reads as
             * "scaled 2:1" while armed). */
            int refIdx = d->fr.ref_frame_idx[t->RefFrame[0] - AV1_LAST_FRAME];
            int fw = d->fr.frame_width >> d->fit_sh;
            int fh = d->fr.frame_height >> d->fit_sh;
            int xScale = ((d->ref_upscaled_w[refIdx] << 14) + (fw / 2)) / fw;
            int yScale = ((d->ref_h[refIdx] << 14) + (fh / 2)) / fh;
            scaled = (xScale != (1 << 14)) || (yScale != (1 << 14));
        }
        if (scaled) {
            cond_true = 1;
        } else {
            av1_find_warp_samples(t, &num_samples);
            cond_true = (num_samples == 0);
        }
    }
    if (cond_true) {
        int use_obmc = SYM2(t->cdf->use_obmc_cdf[t->MiSize]);
        t->motion_mode = use_obmc ? 1 : 0;
    } else {
        /* SIMPLE / OBMC / LOCALWARP */
        t->motion_mode = SYM(t->cdf->motion_mode_cdf[t->MiSize], 3);
#ifdef AV1_BLOCK_STATS
        {
            extern int av1_trace_syms;
            if (av1_trace_syms && t->motion_mode == 2)
                fprintf(stderr, "MMWARP r%d c%d sz%d ns%d\n", t->MiRow,
                        t->MiCol, t->MiSize, num_samples);
        }
#endif
    }
}

static void read_interintra_mode(av1_tile_t *t, int isCompound) {
    av1dec_t *d = t->d;
    if (!t->skip_mode && d->seq.enable_interintra_compound && !isCompound &&
        t->MiSize >= AV1_BLOCK_8X8 && t->MiSize <= AV1_BLOCK_32X32) {
        int sg = av1_size_group[t->MiSize] - 1;
        t->interintra = SYM2(t->cdf->inter_intra_cdf[sg]);
        if (t->interintra) {
            t->interintra_mode = SYM(t->cdf->inter_intra_mode_cdf[sg], 4);
            t->RefFrame[1] = AV1_INTRA_FRAME;
            t->AngleDeltaY = 0;
            t->AngleDeltaUV = 0;
            t->use_filter_intra = 0;
            t->wedge_interintra = SYM2(t->cdf->wedge_inter_intra_cdf[t->MiSize]);
            if (t->wedge_interintra) {
                t->wedge_index = SYM(t->cdf->wedge_index_cdf[t->MiSize], 16);
                t->wedge_sign = 0;
            }
        }
    } else {
        t->interintra = 0;
    }
}

static void read_compound_type(av1_tile_t *t, int isCompound) {
    av1dec_t *d = t->d;
    av1_mi_grid_t *g = &d->mi;
    t->comp_group_idx = 0;
    t->compound_idx = 1;
    if (t->skip_mode) { t->compound_type = 0; return; }
    if (isCompound) {
        /* Above/Left ref frames + compound state for contexts */
        int AboveRefFrame[2], LeftRefFrame[2];
        AboveRefFrame[0] = t->AvailU
            ? g->refframes[mi_idx(t, t->MiRow - 1, t->MiCol) * 2]
            : AV1_INTRA_FRAME;
        LeftRefFrame[0] = t->AvailL
            ? g->refframes[mi_idx(t, t->MiRow, t->MiCol - 1) * 2]
            : AV1_INTRA_FRAME;
        AboveRefFrame[1] = t->AvailU
            ? g->refframes[mi_idx(t, t->MiRow - 1, t->MiCol) * 2 + 1]
            : AV1_NONE_FRAME;
        LeftRefFrame[1] = t->AvailL
            ? g->refframes[mi_idx(t, t->MiRow, t->MiCol - 1) * 2 + 1]
            : AV1_NONE_FRAME;
        int AboveSingle = AboveRefFrame[1] <= AV1_INTRA_FRAME;
        int LeftSingle = LeftRefFrame[1] <= AV1_INTRA_FRAME;

        if (d->seq.enable_masked_compound) {
            int ctx = 0;
            if (t->AvailU) {
                if (!AboveSingle)
                    ctx += g->comp_group_idxs[mi_idx(t, t->MiRow - 1, t->MiCol)];
                else if (AboveRefFrame[0] == AV1_ALTREF_FRAME)
                    ctx += 3;
            }
            if (t->AvailL) {
                if (!LeftSingle)
                    ctx += g->comp_group_idxs[mi_idx(t, t->MiRow, t->MiCol - 1)];
                else if (LeftRefFrame[0] == AV1_ALTREF_FRAME)
                    ctx += 3;
            }
            if (ctx > 5) ctx = 5;
            t->comp_group_idx = SYM2(t->cdf->comp_group_idx_cdf[ctx]);
        }
        if (t->comp_group_idx == 0) {
            if (d->seq.enable_jnt_comp) {
                int fwd = get_relative_dist(
                    d, d->ref_order_hint[
                        d->fr.ref_frame_idx[t->RefFrame[0] - AV1_LAST_FRAME]],
                    d->order_hint);
                int bck = get_relative_dist(
                    d, d->ref_order_hint[
                        d->fr.ref_frame_idx[t->RefFrame[1] - AV1_LAST_FRAME]],
                    d->order_hint);
                if (fwd < 0) fwd = -fwd;
                if (bck < 0) bck = -bck;
                int ctx = (fwd == bck) ? 3 : 0;
                if (t->AvailU) {
                    if (!AboveSingle)
                        ctx += g->compound_idxs[mi_idx(t, t->MiRow - 1,
                                                       t->MiCol)];
                    else if (AboveRefFrame[0] == AV1_ALTREF_FRAME)
                        ctx++;
                }
                if (t->AvailL) {
                    if (!LeftSingle)
                        ctx += g->compound_idxs[mi_idx(t, t->MiRow,
                                                       t->MiCol - 1)];
                    else if (LeftRefFrame[0] == AV1_ALTREF_FRAME)
                        ctx++;
                }
                t->compound_idx = SYM2(t->cdf->compound_idx_cdf[ctx]);
                t->compound_type = t->compound_idx ? 0 : 1;
            } else {
                t->compound_type = 0;
            }
        } else {
            int n = av1_wedge_bits[t->MiSize];
            if (n == 0) {
                t->compound_type = 3;   /* COMPOUND_DIFFWTD */
            } else {
                /* spec 5.11.29: compound_type S() is a TWO-symbol CDF
                 * (Default_Compound_Type_Cdf rows are [p0, 32768, cnt];
                 * symbol 0 = COMPOUND_WEDGE, 1 = COMPOUND_DIFFWTD).
                 * Reading N=3 consumed the count slot as a probability
                 * and the adapt corrupted the NEXT row's p0. */
                int ct = SYM2(t->cdf->compound_type_cdf[t->MiSize]);
                t->compound_type = ct ? 3 : 2;
            }
        }
        if (t->compound_type == 2) {
            t->wedge_index = SYM(t->cdf->wedge_index_cdf[t->MiSize], 16);
            t->wedge_sign = (int)LIT(1);
        } else if (t->compound_type == 3) {
            t->mask_type = (int)LIT(1);
        }
    } else {
        if (t->interintra) {
            /* spec 5.11.30: wedge_interintra ? COMPOUND_WEDGE : COMPOUND_INTRA */
            t->compound_type = t->wedge_interintra ? 2 : 4;
        } else {
            t->compound_type = 0;
        }
    }
}

static void inter_block_mode_info(av1_tile_t *t) {
    av1dec_t *d = t->d;
    av1_mi_grid_t *g = &d->mi;
    t->PaletteSizeY = 0;
    t->PaletteSizeUV = 0;
    AV1_PROF_ENTER(AV1_PROF_MI_REF);
    read_ref_frames(t);
    AV1_PROF_LEAVE();
    int isCompound = t->RefFrame[1] > AV1_INTRA_FRAME;
    AV1_PROF_ENTER(AV1_PROF_MVSTACK);
    av1_find_mv_stack(t, isCompound);
    AV1_PROF_LEAVE();
    if (t->skip_mode) {
        t->YMode = 8;   /* NEAREST_NEARESTMV */
    } else if (seg_feature_active(t, AV1_SEG_LVL_SKIP) ||
               seg_feature_active(t, AV1_SEG_LVL_GLOBALMV)) {
        t->YMode = 3;   /* GLOBALMV */
    } else if (isCompound) {
        int ctx = compound_mode_ctx_map[t->ref_mv_ctx >> 1][
            t->new_mv_ctx < AV1_COMP_NEWMV_CTXS ? t->new_mv_ctx
                                                : AV1_COMP_NEWMV_CTXS - 1];
        int compound_mode = SYM(t->cdf->compound_mode_cdf[ctx], 8);
        t->YMode = 8 + compound_mode;
    } else {
        int new_mv = SYM2(t->cdf->new_mv_cdf[t->new_mv_ctx]);
        if (new_mv == 0) {
            t->YMode = 0;   /* NEWMV */
        } else {
            int zero_mv = SYM2(t->cdf->zero_mv_cdf[t->zero_mv_ctx]);
            if (zero_mv == 0) {
                t->YMode = 3;   /* GLOBALMV */
            } else {
                int ref_mv = SYM2(t->cdf->ref_mv_cdf[t->ref_mv_ctx]);
                t->YMode = ref_mv == 0 ? 1 : 2;   /* NEARESTMV : NEARMV */
            }
        }
    }
    t->RefMvIdx = 0;
    if (t->YMode == 0 /* NEWMV */ || t->YMode == 15 /* NEW_NEWMV */) {
        for (int idx = 0; idx < 2; idx++) {
            if (t->NumMvFound > idx + 1) {
                int drl = SYM2(t->cdf->drl_mode_cdf[t->drl_ctx_stack[idx]]);
                if (drl == 0) { t->RefMvIdx = idx; break; }
                t->RefMvIdx = idx + 1;
            }
        }
    } else if (has_nearmv(t->YMode)) {
        t->RefMvIdx = 1;
        for (int idx = 1; idx < 3; idx++) {
            if (t->NumMvFound > idx + 1) {
                int drl = SYM2(t->cdf->drl_mode_cdf[t->drl_ctx_stack[idx]]);
                if (drl == 0) { t->RefMvIdx = idx; break; }
                t->RefMvIdx = idx + 1;
            }
        }
    }
    AV1_PROF_ENTER(AV1_PROF_MI_MV);
    av1_assign_mv(t, isCompound);
    AV1_PROF_LEAVE();
    AV1_PROF_ENTER(AV1_PROF_MI_AUX);
    read_interintra_mode(t, isCompound);
    read_motion_mode(t, isCompound);
    read_compound_type(t, isCompound);
    if (d->fr.interpolation_filter == 4 /* SWITCHABLE */) {
        int large = (4 * (av1_num_4x4_wide[t->MiSize] <
                          av1_num_4x4_high[t->MiSize]
                          ? av1_num_4x4_wide[t->MiSize]
                          : av1_num_4x4_high[t->MiSize])) >= 8;
        int ndir = d->seq.enable_dual_filter ? 2 : 1;
        for (int dir = 0; dir < ndir; dir++) {
            int needs;
            if (t->skip_mode || t->motion_mode == 2) {
                needs = 0;
            } else if (large && t->YMode == 3) {
                needs = d->fr.gm_type[t->RefFrame[0]] == 1;
            } else if (large && t->YMode == 14) {
                needs = d->fr.gm_type[t->RefFrame[0]] == 1 ||
                        d->fr.gm_type[t->RefFrame[1]] == 1;
            } else {
                needs = 1;
            }
            if (needs) {
                int ctx = ((dir & 1) * 2 +
                           (t->RefFrame[1] > AV1_INTRA_FRAME)) * 4;
                int leftType = 3, aboveType = 3;
                if (t->AvailL) {
                    size_t i = mi_idx(t, t->MiRow, t->MiCol - 1);
                    if (g->refframes[i * 2] == t->RefFrame[0] ||
                        g->refframes[i * 2 + 1] == t->RefFrame[0])
                        leftType = g->interp_filters[i * 2 + dir];
                }
                if (t->AvailU) {
                    size_t i = mi_idx(t, t->MiRow - 1, t->MiCol);
                    if (g->refframes[i * 2] == t->RefFrame[0] ||
                        g->refframes[i * 2 + 1] == t->RefFrame[0])
                        aboveType = g->interp_filters[i * 2 + dir];
                }
                if (leftType == aboveType) ctx += leftType;
                else if (leftType == 3) ctx += aboveType;
                else if (aboveType == 3) ctx += leftType;
                else ctx += 3;
                t->interp_filter[dir] = SYM(t->cdf->interp_filter_cdf[ctx], 3);
            } else {
                t->interp_filter[dir] = AV1_EIGHTTAP;
            }
        }
        if (!d->seq.enable_dual_filter)
            t->interp_filter[1] = t->interp_filter[0];
    } else {
        t->interp_filter[0] = d->fr.interpolation_filter;
        t->interp_filter[1] = d->fr.interpolation_filter;
    }
    AV1_PROF_LEAVE();
}

static void inter_frame_mode_info(av1_tile_t *t) {
    av1dec_t *d = t->d;
    t->use_intrabc = 0;
    t->skip = 0;
    AV1_PROF_ENTER(AV1_PROF_MI_HEAD);
    inter_segment_id(t, 1);
    read_skip_mode(t);
    if (t->skip_mode) t->skip = 1;
    else read_skip(t);
    if (!d->fr.seg_id_pre_skip) inter_segment_id(t, 0);
    t->Lossless = 0;
    {
        int q = get_qindex(t, 1, t->segment_id);
        if (q == 0 && d->fr.delta_q_y_dc == 0 && d->fr.delta_q_u_dc == 0 &&
            d->fr.delta_q_u_ac == 0 && d->fr.delta_q_v_dc == 0 &&
            d->fr.delta_q_v_ac == 0)
            t->Lossless = 1;
    }
    read_cdef(t);
    read_delta_qindex(t);
    read_delta_lf(t);
    t->ReadDeltas = 0;
    read_is_inter(t);
    AV1_PROF_LEAVE();
    if (t->is_inter) inter_block_mode_info(t);
    else {
        AV1_PROF_ENTER(AV1_PROF_MI_INTRA);
        /* intra_block_mode_info (5.11.22) */
        t->RefFrame[0] = AV1_INTRA_FRAME;
        t->RefFrame[1] = AV1_NONE_FRAME;
        int ctx = av1_size_group[t->MiSize];
        t->YMode = SYM(t->cdf->y_mode_cdf[ctx], 13);
        intra_angle_info_y(t);
        if (t->HasChroma) {
            int mx = av1_num_4x4_wide[t->MiSize] > av1_num_4x4_high[t->MiSize]
                     ? av1_num_4x4_wide[t->MiSize]
                     : av1_num_4x4_high[t->MiSize];
            int maxwh = 4 * mx;
            int cflAllowed = (t->Lossless &&
                              av1_subsampled_size[t->MiSize]
                                  [d->seq.subsampling_x][d->seq.subsampling_y]
                                  == AV1_BLOCK_4X4) ||
                             (!t->Lossless && maxwh <= 32);
            if (cflAllowed)
                t->UVMode = SYM(t->cdf->uv_mode_cfl_allowed_cdf[t->YMode], 14);
            else
                t->UVMode = SYM(t->cdf->uv_mode_cfl_not_allowed_cdf[t->YMode], 13);
            if (t->UVMode == AV1_UV_CFL_PRED) read_cfl_alphas(t);
            intra_angle_info_uv(t);
        }
        t->PaletteSizeY = 0;
        t->PaletteSizeUV = 0;
        if (t->MiSize >= AV1_BLOCK_8X8 &&
            4 * av1_num_4x4_wide[t->MiSize] <= 64 &&
            4 * av1_num_4x4_high[t->MiSize] <= 64 &&
            d->fr.allow_screen_content_tools) {
            palette_mode_info(t);
        }
        filter_intra_mode_info(t);
        AV1_PROF_LEAVE();
    }
}

static void mode_info(av1_tile_t *t) {
    if (t->d->fr.FrameIsIntra) intra_frame_mode_info(t);
    else inter_frame_mode_info(t);
}

/* ------------------------------------------------------------------ */
/* Palette tokens (5.11.49 / 5.11.50)                                  */
/* ------------------------------------------------------------------ */
static void get_palette_color_context(uint8_t colorMap[64][64], int r, int c,
                                      int n, int *ColorOrder,
                                      int *ctx_out) {
    int scores[AV1_PALETTE_COLORS];
    for (int i = 0; i < AV1_PALETTE_COLORS; i++) {
        scores[i] = 0;
        ColorOrder[i] = i;
    }
    if (c > 0) {
        int neighbor = colorMap[r][c - 1];
        scores[neighbor] += 2;
    }
    if (r > 0 && c > 0) {
        int neighbor = colorMap[r - 1][c - 1];
        scores[neighbor] += 1;
    }
    if (r > 0) {
        int neighbor = colorMap[r - 1][c];
        scores[neighbor] += 2;
    }
    for (int i = 0; i < AV1_PALETTE_NUM_NEIGHBORS; i++) {
        int maxScore = scores[i];
        int maxIdx = i;
        for (int j = i + 1; j < n; j++) {
            if (scores[j] > maxScore) {
                maxScore = scores[j];
                maxIdx = j;
            }
        }
        if (maxIdx != i) {
            int maxColorOrder = ColorOrder[maxIdx];
            /* traffic strike: GCC 14 -O3 re-emitted these two
             * element-shift loops as libc memmove (603 calls per 4K
             * frame, 6 bytes each). Exact-size constant-index stores
             * in a size switch are the shape it never matches (the
 * round 3 / lesson). Cases fall through in
             * DESCENDING index order: each a[i+k] = a[i+k-1] reads
             * an element that only a LATER case overwrites, so the
             * sequence is in-place safe and byte-identical to the
             * old k loop. maxIdx - i is in 1..7 (n <= 8). */
            switch (maxIdx - i) {
            case 7:
                scores[i + 7] = scores[i + 6];
                ColorOrder[i + 7] = ColorOrder[i + 6];
                /* fall through */
            case 6:
                scores[i + 6] = scores[i + 5];
                ColorOrder[i + 6] = ColorOrder[i + 5];
                /* fall through */
            case 5:
                scores[i + 5] = scores[i + 4];
                ColorOrder[i + 5] = ColorOrder[i + 4];
                /* fall through */
            case 4:
                scores[i + 4] = scores[i + 3];
                ColorOrder[i + 4] = ColorOrder[i + 3];
                /* fall through */
            case 3:
                scores[i + 3] = scores[i + 2];
                ColorOrder[i + 3] = ColorOrder[i + 2];
                /* fall through */
            case 2:
                scores[i + 2] = scores[i + 1];
                ColorOrder[i + 2] = ColorOrder[i + 1];
                /* fall through */
            case 1:
                scores[i + 1] = scores[i];
                ColorOrder[i + 1] = ColorOrder[i];
                break;
            default:
                break;
            }
            scores[i] = maxScore;
            ColorOrder[i] = maxColorOrder;
        }
    }
    int hash = 0;
    for (int i = 0; i < AV1_PALETTE_NUM_NEIGHBORS; i++)
        hash += scores[i] * av1_palette_color_hash_mult[i];
    *ctx_out = av1_palette_color_context[hash];
}

static void palette_tokens(av1_tile_t *t) {
    av1dec_t *d = t->d;
    int blockHeight = 4 * av1_num_4x4_high[t->MiSize];
    int blockWidth = 4 * av1_num_4x4_wide[t->MiSize];
    int onscreenHeight = d->mi.mi_rows - t->MiRow;
    onscreenHeight *= AV1_MI_SIZE;
    if (onscreenHeight > blockHeight) onscreenHeight = blockHeight;
    int onscreenWidth = d->mi.mi_cols - t->MiCol;
    onscreenWidth *= AV1_MI_SIZE;
    if (onscreenWidth > blockWidth) onscreenWidth = blockWidth;

    if (t->PaletteSizeY) {
        int color_index_map_y = (int)NSYM(t->PaletteSizeY);
        t->ColorMapY[0][0] = (uint8_t)color_index_map_y;
        for (int i = 1; i < onscreenHeight + onscreenWidth - 1; i++) {
            int j0 = i < onscreenWidth - 1 ? i : onscreenWidth - 1;
            int j1 = 0 > (i - onscreenHeight + 1) ? 0 : (i - onscreenHeight + 1);
            for (int j = j0; j >= j1; j--) {
                int ColorOrder[8], ctx;
                get_palette_color_context(t->ColorMapY, i - j, j,
                                          t->PaletteSizeY, ColorOrder, &ctx);
#ifdef AV1_BLOCK_STATS
                {
                    extern int av1_trace_syms;
                    if (av1_trace_syms)
                    fprintf(stderr, "PALY i%d j%d ctx%d nbrs %d %d %d n%d\n",
                            i, j, ctx,
                            (j > 0) ? t->ColorMapY[i - j][j - 1] : -1,
                            (i - j > 0 && j > 0)
                                ? t->ColorMapY[i - j - 1][j - 1] : -1,
                            (i - j > 0) ? t->ColorMapY[i - j - 1][j] : -1,
                            t->PaletteSizeY);
                }
#endif
                /* palette_color_idx_y cdf depends on size */
                int v;
                switch (t->PaletteSizeY) {
                case 2: v = SYM2(t->cdf->palette_size_2_y_color_cdf[ctx]); break;
                case 3: v = SYM(t->cdf->palette_size_3_y_color_cdf[ctx], 3); break;
                case 4: v = SYM(t->cdf->palette_size_4_y_color_cdf[ctx], 4); break;
                case 5: v = SYM(t->cdf->palette_size_5_y_color_cdf[ctx], 5); break;
                case 6: v = SYM(t->cdf->palette_size_6_y_color_cdf[ctx], 6); break;
                case 7: v = SYM(t->cdf->palette_size_7_y_color_cdf[ctx], 7); break;
                default: v = SYM(t->cdf->palette_size_8_y_color_cdf[ctx], 8); break;
                }
                t->ColorMapY[i - j][j] = (uint8_t)ColorOrder[v];
            }
        }
        for (int i = 0; i < onscreenHeight; i++)
            for (int j = onscreenWidth; j < blockWidth; j++)
                t->ColorMapY[i][j] = t->ColorMapY[i][onscreenWidth - 1];
        for (int i = onscreenHeight; i < blockHeight; i++)
            for (int j = 0; j < blockWidth; j++)
                t->ColorMapY[i][j] = t->ColorMapY[onscreenHeight - 1][j];
    }
    if (t->PaletteSizeUV) {
        int color_index_map_uv = (int)NSYM(t->PaletteSizeUV);
        t->ColorMapUV[0][0] = (uint8_t)color_index_map_uv;
        blockHeight >>= d->seq.subsampling_y;
        blockWidth >>= d->seq.subsampling_x;
        onscreenHeight >>= d->seq.subsampling_y;
        onscreenWidth >>= d->seq.subsampling_x;
        if (blockWidth < 4) { blockWidth += 2; onscreenWidth += 2; }
        if (blockHeight < 4) { blockHeight += 2; onscreenHeight += 2; }
        for (int i = 1; i < onscreenHeight + onscreenWidth - 1; i++) {
            int j0 = i < onscreenWidth - 1 ? i : onscreenWidth - 1;
            int j1 = 0 > (i - onscreenHeight + 1) ? 0 : (i - onscreenHeight + 1);
            for (int j = j0; j >= j1; j--) {
                int ColorOrder[8], ctx;
                get_palette_color_context(t->ColorMapUV, i - j, j,
                                          t->PaletteSizeUV, ColorOrder, &ctx);
                int v;
                switch (t->PaletteSizeUV) {
                case 2: v = SYM2(t->cdf->palette_size_2_uv_color_cdf[ctx]); break;
                case 3: v = SYM(t->cdf->palette_size_3_uv_color_cdf[ctx], 3); break;
                case 4: v = SYM(t->cdf->palette_size_4_uv_color_cdf[ctx], 4); break;
                case 5: v = SYM(t->cdf->palette_size_5_uv_color_cdf[ctx], 5); break;
                case 6: v = SYM(t->cdf->palette_size_6_uv_color_cdf[ctx], 6); break;
                case 7: v = SYM(t->cdf->palette_size_7_uv_color_cdf[ctx], 7); break;
                default: v = SYM(t->cdf->palette_size_8_uv_color_cdf[ctx], 8); break;
                }
                t->ColorMapUV[i - j][j] = (uint8_t)ColorOrder[v];
            }
        }
        for (int i = 0; i < onscreenHeight; i++)
            for (int j = onscreenWidth; j < blockWidth; j++)
                t->ColorMapUV[i][j] = t->ColorMapUV[i][onscreenWidth - 1];
        for (int i = onscreenHeight; i < blockHeight; i++)
            for (int j = 0; j < blockWidth; j++)
                t->ColorMapUV[i][j] = t->ColorMapUV[onscreenHeight - 1][j];
    }
}

/* fill_bytes/fill_cells16 are RETIRED -- every call site is now
 * an sx_fill_rect/sx_fill16_rect (av1_smallxfer.h), which folds the
 * per-row loops into one always_inline rect fill per array (the
 * bit-exactness proofs carry over: same cells, same values,
 * same row order). */

/* ------------------------------------------------------------------ */
/* TX sizes                                                            */
/* ------------------------------------------------------------------ */
static int get_above_tx_width(av1_tile_t *t, int row, int col);
static int get_left_tx_height(av1_tile_t *t, int row, int col);
static void read_tx_size(av1_tile_t *t, int allowSelect) {
    { extern volatile int g_av1_site; g_av1_site = 34; }
    av1dec_t *d = t->d;
    av1_mi_grid_t *g = &d->mi;
    if (t->Lossless) { t->TxSize = AV1_TX_4X4; return; }
    int maxRectTxSize = av1_max_tx_size_rect[t->MiSize];
    int maxTxDepth = av1_max_tx_depth[t->MiSize];
    t->TxSize = maxRectTxSize;
    if (t->MiSize > AV1_BLOCK_4X4 && allowSelect &&
        d->fr.tx_mode == AV1_TX_MODE_SELECT) {
        /* tx_depth ctx (spec 8.3.2) */
        int maxTxWidth = av1_tx_width[maxRectTxSize];
        int maxTxHeight = av1_tx_height[maxRectTxSize];
        int aboveW = 0, leftH = 0;
        if (t->AvailU && g->isinters[mi_idx(t, t->MiRow - 1, t->MiCol)]) {
            int bs = g->misizes[mi_idx(t, t->MiRow - 1, t->MiCol)];
            aboveW = 4 * av1_num_4x4_wide[bs];
        } else if (t->AvailU) {
            aboveW = get_above_tx_width(t, t->MiRow, t->MiCol);
        }
        if (t->AvailL && g->isinters[mi_idx(t, t->MiRow, t->MiCol - 1)]) {
            int bs = g->misizes[mi_idx(t, t->MiRow, t->MiCol - 1)];
            leftH = 4 * av1_num_4x4_high[bs];
        } else if (t->AvailL) {
            leftH = get_left_tx_height(t, t->MiRow, t->MiCol);
        }
        int ctx = (aboveW >= maxTxWidth) + (leftH >= maxTxHeight);
#ifdef AV1_BLOCK_STATS
        {
            extern int av1_trace_syms;
            if (av1_trace_syms)
                fprintf(stderr, "TXDEPTH r%d c%d ctx%d aw%d lh%d mtw%d mth%d\n",
                        t->MiRow, t->MiCol, ctx, aboveW, leftH, maxTxWidth,
                        maxTxHeight);
        }
#endif
        int tx_depth;
        if (maxTxDepth == 4) tx_depth = SYM(t->cdf->tx_64x64_cdf[ctx], 3);
        else if (maxTxDepth == 3) tx_depth = SYM(t->cdf->tx_32x32_cdf[ctx], 3);
        else if (maxTxDepth == 2) tx_depth = SYM(t->cdf->tx_16x16_cdf[ctx], 3);
        else tx_depth = SYM2(t->cdf->tx_8x8_cdf[ctx]);
        for (int i = 0; i < tx_depth; i++)
            t->TxSize = av1_split_tx_size[t->TxSize];
    }
}

static void read_var_tx_size(av1_tile_t *t, int row, int col, int txSz,
                             int depth);

static int get_above_tx_width(av1_tile_t *t, int row, int col) {
    av1dec_t *d = t->d;
    av1_mi_grid_t *g = &d->mi;
    if (row == t->MiRow) {
        if (!t->AvailU) return 64;
        else if (g->skips[mi_idx(t, row - 1, col)] &&
                 g->isinters[mi_idx(t, row - 1, col)]) {
            int bs = g->misizes[mi_idx(t, row - 1, col)];
            return 4 * av1_num_4x4_wide[bs];
        }
    }
    return av1_tx_width[g->intxtxsizes[mi_idx(t, row - 1, col)]];
}

static int get_left_tx_height(av1_tile_t *t, int row, int col) {
    av1dec_t *d = t->d;
    av1_mi_grid_t *g = &d->mi;
    if (col == t->MiCol) {
        if (!t->AvailL) return 64;
        else if (g->skips[mi_idx(t, row, col - 1)] &&
                 g->isinters[mi_idx(t, row, col - 1)]) {
            int bs = g->misizes[mi_idx(t, row, col - 1)];
            return 4 * av1_num_4x4_high[bs];
        }
    }
    return av1_tx_height[g->intxtxsizes[mi_idx(t, row, col - 1)]];
}

static int find_tx_size_for(int w, int h) {
    for (int i = 0; i < AV1_TX_SIZES_ALL; i++)
        if (av1_tx_width[i] == w && av1_tx_height[i] == h) return i;
    return AV1_TX_32X32;
}

static void read_var_tx_size(av1_tile_t *t, int row, int col, int txSz,
                             int depth) {
    av1dec_t *d = t->d;
    av1_mi_grid_t *g = &d->mi;
    if (row >= d->mi.mi_rows || col >= d->mi.mi_cols) return;
    int txfm_split = 0;
    if (!(txSz == AV1_TX_4X4 || depth == AV1_MAX_VARTX_DEPTH)) {
        int above = get_above_tx_width(t, row, col) < av1_tx_width[txSz];
        int left = get_left_tx_height(t, row, col) < av1_tx_height[txSz];
        int size = 4 * av1_num_4x4_wide[t->MiSize];
        {
            int hh = 4 * av1_num_4x4_high[t->MiSize];
            if (hh > size) size = hh;
        }
        if (size > 64) size = 64;
        int maxTxSz = find_tx_size_for(size, size);
        int txSzSqrUp = av1_tx_size_sqr_up[txSz];
        /* Spec 8.2.6 (txfm_split cdf): ctx = (txSzSqrUp != maxTxSz)*3 +
         * (TX_SIZES - 1 - maxTxSz)*6 + above + left, with TX_SIZES = 5. */
        int ctx = (txSzSqrUp != maxTxSz) * 3 +
                  (AV1_TX_SIZES - 1 - maxTxSz) * 6 + above + left;
        txfm_split = SYM2(t->cdf->txfm_split_cdf[ctx]);
    }
    int w4 = av1_tx_width[txSz] / AV1_MI_SIZE;
    int h4 = av1_tx_height[txSz] / AV1_MI_SIZE;
    if (txfm_split) {
        int subTxSz = av1_split_tx_size[txSz];
        int stepW = av1_tx_width[subTxSz] / AV1_MI_SIZE;
        int stepH = av1_tx_height[subTxSz] / AV1_MI_SIZE;
        for (int i = 0; i < h4; i += stepH)
            for (int j = 0; j < w4; j += stepW)
                read_var_tx_size(t, row + i, col + j, subTxSz, depth + 1);
    } else {
        /* > constant-value row spans -- one RECT fill (same
         * bytes, same row order; the h4 row loop folded into the
         * helper, proof shape identical to migrid) */
        sx_fill_rect(&g->intxtxsizes[mi_idx(t, row, col)], g->mi_stride,
                     (uint8_t)txSz, w4, h4);
        t->TxSize = txSz;
    }
}

static void read_block_tx_size(av1_tile_t *t) {
    av1dec_t *d = t->d;
    av1_mi_grid_t *g = &d->mi;
    int bw4 = av1_num_4x4_wide[t->MiSize];
    int bh4 = av1_num_4x4_high[t->MiSize];
    if (d->fr.tx_mode == AV1_TX_MODE_SELECT &&
        t->MiSize > AV1_BLOCK_4X4 && t->is_inter && !t->skip && !t->Lossless) {
        int maxTxSz = av1_max_tx_size_rect[t->MiSize];
        int txW4 = av1_tx_width[maxTxSz] / AV1_MI_SIZE;
        int txH4 = av1_tx_height[maxTxSz] / AV1_MI_SIZE;
        for (int row = t->MiRow; row < t->MiRow + bh4; row += txH4)
            for (int col = t->MiCol; col < t->MiCol + bw4; col += txW4)
                read_var_tx_size(t, row, col, maxTxSz, 0);
    } else {
        read_tx_size(t, !t->skip || !t->is_inter);
        /* lesson (keep for the record): this fill is NOT dead for
         * skip-inter blocks -- residual() calls transform_tree for
         * EVERY inter block (skip included), and transform_tree reads
         * intxtxsizes[own cell] to shape its recursion + the LF
         * tx-grid tail fills. Deleting it broke perf_1080/sosorry/
         * fx_* (battery-caught). Unconditional fill restored. */
        /* > one rect fill (see read_var_tx_size note) */
        sx_fill_rect(&g->intxtxsizes[mi_idx(t, t->MiRow, t->MiCol)],
                     g->mi_stride, (uint8_t)t->TxSize, bw4, bh4);
    }
}

/* ------------------------------------------------------------------ */
/* Transform type / scan                                               */
/* ------------------------------------------------------------------ */
static int get_tx_set(av1_tile_t *t, int txSz) {
    av1dec_t *d = t->d;
    int txSzSqr = av1_tx_size_sqr[txSz];
    int txSzSqrUp = av1_tx_size_sqr_up[txSz];
    if (txSzSqrUp > AV1_TX_32X32) return AV1_TX_SET_DCTONLY;
    if (t->is_inter) {
        if (d->fr.reduced_tx_set || txSzSqrUp == AV1_TX_32X32)
            return AV1_TX_SET_INTER_3;
        else if (txSzSqr == AV1_TX_16X16)
            return AV1_TX_SET_INTER_2;
        return AV1_TX_SET_INTER_1;
    } else {
        if (txSzSqrUp == AV1_TX_32X32) return AV1_TX_SET_DCTONLY;
        else if (d->fr.reduced_tx_set) return AV1_TX_SET_INTRA_2;
        else if (txSzSqr == AV1_TX_16X16) return AV1_TX_SET_INTRA_2;
        return AV1_TX_SET_INTRA_1;
    }
}

/* S378 note: transform_type is called ONLY from coeffs(), inside the
 * TU register frame -- it receives coeffs' live cursor explicitly so
 * its tx-type symbol reads hit the register frame, NOT the SB cursor
 * slot (which is stale for the TU's duration). This was the second
 * half of the v143.04 S371 divergence: txb_skip was rerouted but the
 * tx-type tree read through the slot, desyncing every intra TU with
 * real coefficients (inter frames signal no tx type, which is why
 * S371 passed 8 frames and died on the first real keyframe). */
static inline __attribute__((always_inline))
void transform_type(av1_tile_t *t, int x4, int y4, int txSz
#ifdef AV1_MSAC_CURSOR
                           , av1_cur_t *k
#endif
                           ) {
    av1dec_t *d = t->d;
    av1_mi_grid_t *g = &d->mi;
    int set = get_tx_set(t, txSz);
    int qindex = d->fr.segmentation_enabled ? get_qindex(t, 1, t->segment_id)
                                            : d->fr.base_q_idx;
    int TxType = AV1_DCT_DCT;
#ifdef AV1_MSAC_CURSOR
#define TTSYM(cdf, n)  cur_symbol(k, (cdf), (n))
#define TTSYM2(cdf)    cur_symbol_n2(k, (cdf))
#else
#define TTSYM(cdf, n)  AV1_MSAC_SYM(&t->msac, (cdf), (n))
#define TTSYM2(cdf)    AV1_MSAC_SYM(&t->msac, (cdf), 2)
#endif
#ifdef AV1_BLKDBG
    {
        /* test-only: force the MAPPED tx type for one block (symbol is
         * still read normally, keeping entropy state identical) */
        static int ft_on = -1, ft_x = -1, ft_y = -1, ft_tt = -1;
        if (ft_on < 0) {
            const char *e = getenv("AV1_FORCE_TT");
            ft_on = 0;
            if (e && *e) {
                sscanf(e, "%d,%d,%d", &ft_x, &ft_y, &ft_tt);
                ft_on = 1;
            }
            fprintf(stderr, "FORCETT init: env=%s on=%d x=%d y=%d tt=%d\n",
                    e ? e : "(null)", ft_on, ft_x, ft_y, ft_tt);
        }
        t->ForceTT = (ft_on && x4 == ft_x && y4 == ft_y) ? ft_tt : -1;
        if (ft_on && (x4 == ft_x && y4 == ft_y))
            fprintf(stderr, "FORCETT applied x%d y%d -> %d\n", x4, y4, ft_tt);
        if (ft_on && x4 == 240 && y4 == 8)
            fprintf(stderr, "FORCETT nearby x%d y%d (target %d,%d)\n", x4, y4, ft_x, ft_y);
    }
#endif
    if (set > 0 && qindex > 0) {
        if (t->is_inter) {
            int inter_tx_type;
            if (set == AV1_TX_SET_INTER_1) {
                int sqr = av1_tx_size_sqr[txSz];
                inter_tx_type = TTSYM(t->cdf->inter_tx_type_set1_cdf[sqr], 16);
                TxType = av1_tx_type_inter_inv_set1[inter_tx_type];
            } else if (set == AV1_TX_SET_INTER_2) {
                inter_tx_type = TTSYM(t->cdf->inter_tx_type_set2_cdf, 12);
                TxType = av1_tx_type_inter_inv_set2[inter_tx_type];
            } else {
                int sqr = av1_tx_size_sqr[txSz];
                inter_tx_type = TTSYM2(t->cdf->inter_tx_type_set3_cdf[sqr]);
                TxType = av1_tx_type_inter_inv_set3[inter_tx_type];
            }
        } else {
            int intraDir = t->use_filter_intra
                ? av1_filter_intra_mode_to_intra_dir[t->filter_intra_mode]
                : t->YMode;
            int intra_tx_type;
            if (set == AV1_TX_SET_INTRA_1) {
                int sqr = av1_tx_size_sqr[txSz];
                intra_tx_type = TTSYM(t->cdf->intra_tx_type_set1_cdf[sqr][intraDir], 7);
                TxType = av1_tx_type_intra_inv_set1[intra_tx_type];
            } else {
                int sqr = av1_tx_size_sqr[txSz];
                intra_tx_type = TTSYM(t->cdf->intra_tx_type_set2_cdf[sqr][intraDir], 5);
                TxType = av1_tx_type_intra_inv_set2[intra_tx_type];
            }
        }
    } else {
        TxType = AV1_DCT_DCT;
    }
#ifdef AV1_BLKDBG
    if (t->ForceTT >= 0) TxType = t->ForceTT;
#endif
    /* > the (y4+j) row spans of the tx block are one RECT
     * fill -- same cells, same value, row-major layout makes the i
     * span contiguous (identical final bytes). */
    sx_fill_rect(&g->txfm_types[(size_t)y4 * g->mi_stride + x4],
                 g->mi_stride, (uint8_t)TxType,
                 av1_tx_width[txSz] >> 2, av1_tx_height[txSz] >> 2);
#undef TTSYM
#undef TTSYM2
}

static int get_tx_class(int txType) {
#ifdef AV1_BLKDBG
    {
        /* debug flip: AV1_CLASS_SWAP=1 swaps VERT<->HORIZ classes */
        static int cs = -1;
        if (cs < 0) cs = getenv("AV1_CLASS_SWAP") ? 1 : 0;
        if (cs) {
            if (txType == AV1_V_DCT) return AV1_TX_CLASS_HORIZ;
            if (txType == AV1_V_ADST) return AV1_TX_CLASS_HORIZ;
            if (txType == AV1_V_FLIPADST) return AV1_TX_CLASS_HORIZ;
            if (txType == AV1_H_DCT) return AV1_TX_CLASS_VERT;
            if (txType == AV1_H_ADST) return AV1_TX_CLASS_VERT;
            if (txType == AV1_H_FLIPADST) return AV1_TX_CLASS_VERT;
            return AV1_TX_CLASS_2D;
        }
    }
#endif
    if (txType == AV1_V_DCT || txType == AV1_V_ADST ||
        txType == AV1_V_FLIPADST)
        return AV1_TX_CLASS_VERT;
    if (txType == AV1_H_DCT || txType == AV1_H_ADST ||
        txType == AV1_H_FLIPADST)
        return AV1_TX_CLASS_HORIZ;
    return AV1_TX_CLASS_2D;
}

static int compute_tx_type(av1_tile_t *t, int plane, int txSz, int x4, int y4) {
    av1dec_t *d = t->d;
    av1_mi_grid_t *g = &d->mi;
    int txSzSqrUp = av1_tx_size_sqr_up[txSz];
    if (t->Lossless || txSzSqrUp > AV1_TX_32X32) return AV1_DCT_DCT;
    int txSet = get_tx_set(t, txSz);
    if (plane == 0) return g->txfm_types[(size_t)y4 * g->mi_stride + x4];
    if (t->is_inter) {
        int x4a = t->MiCol > (x4 << d->seq.subsampling_x)
                  ? t->MiCol : (x4 << d->seq.subsampling_x);
        int y4a = t->MiRow > (y4 << d->seq.subsampling_y)
                  ? t->MiRow : (y4 << d->seq.subsampling_y);
        int txType = g->txfm_types[(size_t)y4a * g->mi_stride + x4a];
        if (!av1_tx_type_in_set_inter[txSet][txType]) return AV1_DCT_DCT;
        return txType;
    }
    int txType = av1_mode_to_txfm[t->UVMode];
    if (!av1_tx_type_in_set_intra[txSet][txType]) return AV1_DCT_DCT;
    return txType;
}

static const uint16_t *get_scan(int txSz, int PlaneTxType) {
    if (txSz == AV1_TX_16X64) return Default_Scan_16x32;
    if (txSz == AV1_TX_64X16) return Default_Scan_32x16;
    if (av1_tx_size_sqr_up[txSz] == AV1_TX_64X64) return Default_Scan_32x32;
    if (PlaneTxType == AV1_IDTX) {
        switch (txSz) {
        case AV1_TX_4X4: return Default_Scan_4x4;
        case AV1_TX_4X8: return Default_Scan_4x8;
        case AV1_TX_8X4: return Default_Scan_8x4;
        case AV1_TX_8X8: return Default_Scan_8x8;
        case AV1_TX_8X16: return Default_Scan_8x16;
        case AV1_TX_16X8: return Default_Scan_16x8;
        case AV1_TX_16X16: return Default_Scan_16x16;
        case AV1_TX_16X32: return Default_Scan_16x32;
        case AV1_TX_32X16: return Default_Scan_32x16;
        case AV1_TX_4X16: return Default_Scan_4x16;
        case AV1_TX_16X4: return Default_Scan_16x4;
        case AV1_TX_8X32: return Default_Scan_8x32;
        case AV1_TX_32X8: return Default_Scan_32x8;
        default: return Default_Scan_32x32;
        }
    }
    int preferRow = PlaneTxType == AV1_V_DCT || PlaneTxType == AV1_V_ADST ||
                    PlaneTxType == AV1_V_FLIPADST;
    int preferCol = PlaneTxType == AV1_H_DCT || PlaneTxType == AV1_H_ADST ||
                    PlaneTxType == AV1_H_FLIPADST;
#ifdef AV1_BLKDBG
    {
        /* debug flips: AV1_SCAN_SWAP=1 swaps Mrow<->Mcol selection */
        static int sw = -1;
        if (sw < 0) sw = getenv("AV1_SCAN_SWAP") ? 1 : 0;
        if (sw) { int tmp_ = preferRow; preferRow = preferCol; preferCol = tmp_; }
    }
#endif
    if (preferRow) {
        switch (txSz) {
        case AV1_TX_4X4: return Mrow_Scan_4x4;
        case AV1_TX_4X8: return Mrow_Scan_4x8;
        case AV1_TX_8X4: return Mrow_Scan_8x4;
        case AV1_TX_8X8: return Mrow_Scan_8x8;
        case AV1_TX_8X16: return Mrow_Scan_8x16;
        case AV1_TX_16X8: return Mrow_Scan_16x8;
        case AV1_TX_16X16: return Mrow_Scan_16x16;
        case AV1_TX_4X16: return Mrow_Scan_4x16;
        default: return Mrow_Scan_16x4;
        }
    } else if (preferCol) {
        switch (txSz) {
        case AV1_TX_4X4: return Mcol_Scan_4x4;
        case AV1_TX_4X8: return Mcol_Scan_4x8;
        case AV1_TX_8X4: return Mcol_Scan_8x4;
        case AV1_TX_8X8: return Mcol_Scan_8x8;
        case AV1_TX_8X16: return Mcol_Scan_8x16;
        case AV1_TX_16X8: return Mcol_Scan_16x8;
        case AV1_TX_16X16: return Mcol_Scan_16x16;
        case AV1_TX_4X16: return Mcol_Scan_4x16;
        default: return Mcol_Scan_16x4;
        }
    }
    switch (txSz) {
    case AV1_TX_4X4: return Default_Scan_4x4;
    case AV1_TX_4X8: return Default_Scan_4x8;
    case AV1_TX_8X4: return Default_Scan_8x4;
    case AV1_TX_8X8: return Default_Scan_8x8;
    case AV1_TX_8X16: return Default_Scan_8x16;
    case AV1_TX_16X8: return Default_Scan_16x8;
    case AV1_TX_16X16: return Default_Scan_16x16;
    case AV1_TX_16X32: return Default_Scan_16x32;
    case AV1_TX_32X16: return Default_Scan_32x16;
    case AV1_TX_4X16: return Default_Scan_4x16;
    case AV1_TX_16X4: return Default_Scan_16x4;
    case AV1_TX_8X32: return Default_Scan_8x32;
    case AV1_TX_32X8: return Default_Scan_32x8;
    default: return Default_Scan_32x32;
    }
}

/* ------------------------------------------------------------------ */
/* Coefficients (5.11.39 + 8.3.2 contexts)                             */
/* ------------------------------------------------------------------ */
static void coeffs_release(av1_tile_t *t, int txSz, int eob);
/* get_coeff_base_ctx (8.3.2) now lives inline in coeffs(): every
 * quantity it recomputed per coefficient (adjusted tx size, bwl,
 * adjusted dims, tx class, eob scan-index thresholds) is TU-invariant
 * and hoisted; the neighbor-magnitude sum reads the zero-padded
 * MagCache instead of 5 bounds-checked Quant loads (a skipped
 * neighbor contributed 0 -- the padding is 0 -- so the sums and the
 * resulting ctx indices are identical). The AV1_IDX_SWAP debug flip
 * is preserved below. */
#ifdef AV1_BLKDBG
/* env AV1_COEF_TRACE=1 AV1_CTR_POS=<frame>x<plane>x<x>,<y> gates symbol traces */
static int ctr_pos_match(int plane, int startX, int startY) {
    static int on = -1, fno = 1, pl = 0, cx = 28, cy = 20;
    if (on < 0) {
        const char *e = getenv("AV1_COEF_TRACE");
        on = (e && *e) ? 1 : 0;
        if (on) {
            const char *p = getenv("AV1_CTR_POS");
            if (p) sscanf(p, "%dx%dx%d,%d", &fno, &pl, &cx, &cy);
        }
    }
    return on && plane == pl && startX == cx && startY == cy &&
           /* frame compare done by caller via frame_counter */
           1;
}
static int ctr_frame_no(void) {
    const char *p = getenv("AV1_CTR_POS");
    int fno = 1;
    if (p) sscanf(p, "%dx", &fno);
    return fno;
}
#endif

#ifdef AV1_BLOCK_STATS
/* tile decode statistics for desync diagnosis (test builds only) */
unsigned long long av1_stat_txb, av1_stat_allzero, av1_stat_eobsum;
unsigned long long av1_stat_coeffsum;
unsigned long long av1_stat_eobhist[16];
#endif

/* ------------------------------------------------------------------ */
/* Dual-mode symbol plumbing for coeffs(): cursor mode shares the     */
/* per-SB register-resident cursor installed by decode_tile (the     */
/* cursor spans the whole superblock, so coefficients, mode info, MV  */
/* and palette reads all stay in one cursor object). The compile      */
/* twin (-DAV1_MSAC_NO_CURSOR and all debug builds) decodes from      */
/* t->msac exactly as before. The ctx arithmetic around the calls is  */
/* IDENTICAL source in both modes.                                    */
/*                                                                    */
/* S378 (v1.0.2 AV1 round): coeffs() runs the cursor through a        */
/* TU-SCOPED REGISTER FRAME (the H.264 S362 shape). kreg is a coeffs  */
/* local; the K-macros below read/write it directly, so after the     */
/* always_inline symbol readers are inlined no outlined callee ever   */
/* holds &kreg and GCC SROAs the hot fields (val/range/cnt/buf/pos/   */
/* syms/maxbits/err) into registers for the whole TU. The frame is    */
/* copied in from the SB cursor slot at entry and written back at     */
/* EVERY exit (KEXIT). The v143.04 S371 attempt diverged because      */
/* txb_skip's SYM2 read at the top of coeffs still updated the SB     */
/* slot while the copy-back restored the stale local -- here that     */
/* read is KSYM2 (the local), and the frame covers every symbol       */
/* coeffs decodes: txb_skip, eob_pt/eob_extra, base, br, dc_sign,     */
/* golomb literals. Nothing else in coeffs touches the cursor: the    */
/* K-macro family is coeffs-only, rt_log_tu/coeffs_release run in the */
/* caller after the write-back, and the SB slot's other readers       */
/* (decode_partition's mode tree etc.) run outside coeffs.           */
/* ------------------------------------------------------------------ */
#ifdef AV1_MSAC_CURSOR
#define KSYM(cdf, n)  cur_symbol(&kreg, (cdf), (n))
#define KSYM2(cdf)    cur_symbol_n2(&kreg, (cdf))
#define KSYM4(cdf)    cur_symbol_n4(&kreg, (cdf))
#define KLIT1()       cur_bool(&kreg)
#define KERR          (kreg.err)
#define KERRSET()     (kreg.err = 1)
#define KFLUSH()      ((void)0)
#define KEXIT(v)      do { *ksb = kreg; return (v); } while (0)
#else
#define KSYM(cdf, n)  AV1_MSAC_SYM(&t->msac, (cdf), (n))
#define KSYM2(cdf)    AV1_MSAC_SYM(&t->msac, (cdf), 2)
#define KSYM4(cdf)    AV1_MSAC_SYM(&t->msac, (cdf), 4)
#define KLIT1()       AV1_MSAC_BOOL(&t->msac)
#define KERR          t->msac.error
#define KERRSET()     (t->msac.error = 1)
#define KFLUSH()      ((void)0)
#define KEXIT(v)      return (v)
#endif

/* LOG2: one plain add per TU (telem builds only) -- eob is the
 * count of scan positions the level/sign passes visited, nz the
 * nonzero list length. Non-telem builds compile to nothing.
 * (defined before coeffs(), its only caller) */
#ifdef BRAN_TELEM
#define AV1_CEN_TU(t_, eob_, nz_) do {          \
    (t_)->cen_eob += (uint32_t)(eob_);          \
    (t_)->cen_nz += (uint32_t)(nz_);            \
} while (0)
#else
#define AV1_CEN_TU(t_, eob_, nz_) ((void)0)
#endif

static int coeffs(av1_tile_t *t, int plane, int startX, int startY, int txSz) {
    /* the wedge bisection probe -- which decode site the
     * stuck SB sits in (read by av1ff_dbg_state). */
    { extern volatile int g_av1_site; g_av1_site = 30; }
#ifdef AV1_MSAC_CURSOR
    /* S378: the TU-scoped register frame (see the macro block above).
     * ksb is the SB cursor slot decode_tile installed; kreg is the
     * working copy the K-macros decode through. Every exit runs
     * KEXIT (the write-back); the copy-in below is the only read of
     * the slot inside coeffs. */
    av1_cur_t *const ksb = (av1_cur_t *)t->curp;
    av1_cur_t kreg = *ksb;
#endif
    av1dec_t *d = t->d;
    av1_mi_grid_t *g = &d->mi;
    int x4 = startX >> 2;
    int y4 = startY >> 2;
    int w4 = av1_tx_width[txSz] >> 2;
    int h4 = av1_tx_height[txSz] >> 2;
    int txSzCtx = (av1_tx_size_sqr[txSz] + av1_tx_size_sqr_up[txSz] + 1) >> 1;
    int ptype = plane > 0;
    int segEob = (txSz == AV1_TX_16X64 || txSz == AV1_TX_64X16)
                     ? 512
                     : (1024 < av1_tx_width[txSz] * av1_tx_height[txSz]
                            ? 1024
                            : av1_tx_width[txSz] * av1_tx_height[txSz]);
    /* Quant is zero by invariant (tile memset + coeffs_release after
     * the previous TU); only the scan[0..eob) slots ever get written,
     * and reconstruct() consumes them before the release. The previous
     * full segEob clear here is gone: it cost O(TU area) per TU while
     * the touched set is only O(eob). */
    int eob = 0, culLevel = 0, dcCategory = 0;
    int culLevelRaw = 0; (void)culLevelRaw;
    /* nonzero list: klvl records every position whose decoded
     * level is nonzero (in REVERSE scan order, its loop direction);
     * the ksign pass then visits exactly those positions in forward
     * scan order (walking the list backward). Zero positions consume
     * no entropy symbols in ksign (their sign/golomb arms are gated
     * on Quant[pos] != 0), add 0 to both culLevel accumulators, and
     * the & 0xFFFFF is a no-op on 0 -- so skipping them outright is
     * value- and symbol-identical while dropping the per-zero scan +
     * Quant loads that dominated the pass (66% of slots are zero by
     * census). adjW*adjH <= 1024 bounds the list.
 * the list lives in the tile context (t->nzlist),
     * not on the stack -- rt_log_tu() and coeffs_release() consume it
     * after this returns (same TU, no intervening coeffs() call); nz
     * is published to t->nz right after klvl so the ksign error
     * paths' coeffs_release() sees the full list. */
    uint16_t *nzlist = t->nzlist;
    int nz = 0, firstIsC0 = 0;
    /* OR of every nonzero raster position. pos >> log2(tw) of
     * the OR is >= the same shift of the max position (monotonic for a
     * power-of-two divisor), so it bounds the last Dequant row the TU
     * can touch without a per-coefficient compare. */
    uint32_t nzor = 0;
    t->nz = 0;
    t->mcrows = 0;   /* round 7: TU-scoped dirty-row bitmaps (see
                      * av1_tile.h and coeffs_release) */
    t->qrows = 0;
    const uint16_t *scan = NULL; (void)scan;
    AV1_CENSUS_INC(6, 0);   /* TU entered */
#ifdef AV1_PROFILE
    { extern unsigned long long av1_prof_tus; av1_prof_tus++; }
#endif

    AV1_PROF_ENTER(AV1_PROF_COEF_CTX);
    int maxX4 = d->mi.mi_cols, maxY4 = d->mi.mi_rows;
    if (plane > 0) {
        maxX4 >>= d->seq.subsampling_x;
        maxY4 >>= d->seq.subsampling_y;
    }
    int w = av1_tx_width[txSz], h = av1_tx_height[txSz];
    int bsize = av1_subsampled_size[t->MiSize][plane ? d->seq.subsampling_x : 0]
                                    [plane ? d->seq.subsampling_y : 0];
    int bw = 4 * av1_num_4x4_wide[bsize];
    int bh = 4 * av1_num_4x4_high[bsize];

    /* all_zero ctx (8.3.2) */
    int ctx;
    {
        if (plane == 0) {
            int top = 0, left = 0;
            for (int k = 0; k < w4; k++)
                if (x4 + k < maxX4) {
                    int v = t->above_level[plane][x4 + k];
                    if (v > top) top = v;
                }
            for (int k = 0; k < h4; k++)
                if (y4 + k < maxY4) {
                    int v = t->left_level[plane][y4 + k];
                    if (v > left) left = v;
                }
            if (top > 255) top = 255;
            if (left > 255) left = 255;
            if (bw == w && bh == h) ctx = 0;
            else if (top == 0 && left == 0) ctx = 1;
            else if (top == 0 || left == 0) {
                int mx = top > left ? top : left;
                ctx = 2 + (mx > 3);
            } else if ((top > left ? top : left) <= 3) ctx = 4;
            else if ((top < left ? top : left) <= 3) ctx = 5;
            else ctx = 6;
        } else {
            int above = 0, left = 0;
            for (int i = 0; i < w4; i++)
                if (x4 + i < maxX4) {
                    above |= t->above_level[plane][x4 + i];
                    above |= t->above_dc[plane][x4 + i];
                }
            for (int i = 0; i < h4; i++)
                if (y4 + i < maxY4) {
                    left |= t->left_level[plane][y4 + i];
                    left |= t->left_dc[plane][y4 + i];
                }
            ctx = (above != 0) + (left != 0);
            ctx += 7;
            if (bw * bh > w * h) ctx += 3;
        }
    }
    int all_zero;
    int dbg_top = -1, dbg_left = -1;
#ifdef AV1_BLOCK_STATS
    /* debug-only recomputation of the ctx scans (production never reads
     * dbg_top/dbg_left; the duplicate loops were pure waste) */
    if (plane == 0) {
        int tv = 0, lv = 0;
        for (int k = 0; k < w4; k++) if (x4+k < maxX4) { int v = t->above_level[plane][x4+k]; if (v > tv) tv = v; }
        for (int k = 0; k < h4; k++) if (y4+k < maxY4) { int v = t->left_level[plane][y4+k]; if (v > lv) lv = v; }
        dbg_top = tv; dbg_left = lv;
    }
#endif
#ifdef AV1_BLKDBG
    {
        /* debug: AV1_FORCE_SYM="plane,x,y,val" forces the txb_skip symbol
         * of the TXB at plane/pixel (x,y) to val (state as-if encoded) */
        static int fs_on = -1, fs_pl = -1, fs_x = -1, fs_y = -1, fs_v = -1;
        if (fs_on < 0) {
            const char *e = getenv("AV1_FORCE_SYM");
            fs_on = 0;
            if (e && *e) {
                sscanf(e, "%d,%d,%d,%d", &fs_pl, &fs_x, &fs_y, &fs_v);
                fs_on = 1;
            }
        }
        if (fs_on && plane == fs_pl && startX == fs_x && startY == fs_y &&
            d->frame_counter == 1) {
            extern int av1_msac_force_next;
            av1_msac_force_next = fs_v;
            fprintf(stderr, "FORCESYM armed p%d (%d,%d) -> %d\n", plane, startX, startY, fs_v);
        }
        all_zero = 0;
    }
#else
    all_zero = 0;
#endif
    all_zero = KSYM2(t->cdf->txb_skip_cdf[txSzCtx][ctx]);
    if (all_zero) AV1_CENSUS_INC(6, 1);
    AV1_PROF_LEAVE();   /* kctx */
#ifdef AV1_BLOCK_STATS
    {
        extern int av1_trace_syms;
        static int trace_txb = -1;
        if (trace_txb < 0) trace_txb = getenv("AV1_TRACE_TXB") ? 1 : 0;
        if (av1_trace_syms && trace_txb) {
            fprintf(stderr,
                    "CTXB sym%llu p%d (%d,%d) txSz%d txSzCtx%d ctx%d cnt%d "
                    "top%d left%d cul%d bw%d bh%d w%d h%d blk(%d,%d,%d)\n",
                    (unsigned long long)t->msac.symbols, plane, startX, startY,
                    txSz, txSzCtx, ctx, t->cdf->txb_skip_cdf[txSzCtx][ctx][2],
                    dbg_top, dbg_left, culLevel,
                    bw, bh, w, h, t->MiRow, t->MiCol, t->MiSize);
        }
    }
#endif
#ifdef AV1_BLOCK_STATS
    av1_stat_txb++;
    if (all_zero) av1_stat_allzero++;
#endif
#ifdef AV1_BLOCK_STATS
    {
        extern int av1_trace_syms;
        if (av1_trace_syms)
            { int tv = 0, lv = 0;
              for (int k = 0; k < w4; k++) if (x4+k < maxX4) { int v = t->above_level[plane][x4+k]; if (v > tv) tv = v; }
              for (int k = 0; k < h4; k++) if (y4+k < maxY4) { int v = t->left_level[plane][y4+k]; if (v > lv) lv = v; }
              fprintf(stderr, "TXBSKIP p%d x%d y%d txsz%d tsc%d ctx%d q%d top%d left%d sym=%d fc=%d obu=%d\n",
                    plane, x4, y4, txSz, txSzCtx, ctx, t->CurrentQIndex, tv, lv,
                    t->msac.symbols, d->frame_counter, d->obu_seq); }
    }
#endif

    if (all_zero) {
        if (plane == 0) {
            /* AV1_DCT_DCT == 0: byte-identical fill, one sx_fill per
 * row ( no libc memset call for the 1..16-byte rows) */
            for (int j = 0; j < h4; j++)
                sx_fill(&g->txfm_types[(size_t)(y4 + j) * g->mi_stride + x4],
                        0, w4);
        }
    } else {
        AV1_PROF_ENTER(AV1_PROF_COEF_EOB);
        if (plane == 0)
#ifdef AV1_MSAC_CURSOR
            transform_type(t, x4, y4, txSz, &kreg);
#else
            transform_type(t, x4, y4, txSz);
#endif
        t->PlaneTxType = compute_tx_type(t, plane, txSz, x4, y4);
        scan = get_scan(txSz, t->PlaneTxType);
        /* S378: the tx-type reads above run through the TU register
         * frame (kreg), like every other coefficient symbol; the SB
         * cursor slot is untouched for the whole TU. */
        int eobMultisize =
            (av1_tx_width_log2[txSz] < 5 ? av1_tx_width_log2[txSz] : 5) +
            (av1_tx_height_log2[txSz] < 5 ? av1_tx_height_log2[txSz] : 5) - 4;
        int eobPt;
        int txclass = get_tx_class(t->PlaneTxType);
        int ectx = txclass == AV1_TX_CLASS_2D ? 0 : 1;
        switch (eobMultisize) {
        case 0: eobPt = 1 + KSYM(t->cdf->eob_pt_16_cdf[ptype][ectx], 5); break;
        case 1: eobPt = 1 + KSYM(t->cdf->eob_pt_32_cdf[ptype][ectx], 6); break;
        case 2: eobPt = 1 + KSYM(t->cdf->eob_pt_64_cdf[ptype][ectx], 7); break;
        case 3: eobPt = 1 + KSYM(t->cdf->eob_pt_128_cdf[ptype][ectx], 8); break;
        case 4: eobPt = 1 + KSYM(t->cdf->eob_pt_256_cdf[ptype][ectx], 9); break;
        case 5: eobPt = 1 + KSYM(t->cdf->eob_pt_512_cdf[ptype], 10); break;
        default: eobPt = 1 + KSYM(t->cdf->eob_pt_1024_cdf[ptype], 11); break;
        }
        eob = (eobPt < 2) ? eobPt : ((1 << (eobPt - 2)) + 1);
        int eobShift = eobPt - 3;
        if (eobShift < -1) eobShift = -1;
#ifdef AV1_BLKDBG
        if (ctr_pos_match(plane, startX, startY) && d->frame_counter == ctr_frame_no())
            fprintf(stderr, "CTR eobPt=%d eob=%d ectx=%d\n", eobPt, eob, ectx);
#endif
        if (eobShift >= 0) {
            if (KSYM2(t->cdf->eob_extra_cdf[txSzCtx][ptype][eobPt - 3]))
                eob += (1 << eobShift);
        }
        int lim = eobPt - 2;
        if (lim < 0) lim = 0;
        for (int i = 1; i < lim; i++) {
            eobShift = lim - 1 - i;
            if (KLIT1()) eob += (1 << eobShift);
        }
        AV1_PROF_LEAVE();   /* keob */
        AV1_CENSUS_INC(6, eob);
#ifdef AV1_PROFILE
        { extern unsigned long long av1_prof_eobsum; av1_prof_eobsum += eob; }
#endif

        /* coefficient levels */
        int ctr_on = -1;
#ifdef AV1_BLKDBG
        ctr_on = ctr_pos_match(plane, startX, startY) && d->frame_counter == ctr_frame_no() ? 1 : 0;
        if (ctr_on)
            fprintf(stderr, "CTR final eob=%d scan0=%d scan1=%d\n", eob,
                    scan[0], scan[1]);
#endif
        /* TU-invariant coefficient-context state (all the quantities
         * get_coeff_base_ctx recomputed per coefficient). Neighbors the
         * base-ctx mag reads sit at HIGHER scan indices than the
         * current coefficient, and the level loop runs in reverse scan
         * order, so every MagCache entry is final before it is read. */
        int adjTxSz = av1_adjusted_tx_size[txSz];
        int bwl = av1_tx_width_log2[adjTxSz];
        int qwl = av1_tx_width_log2[txSz];   /* full-width rows (Quant) */
        int adjW = 1 << bwl;
        int adjH = av1_tx_height[adjTxSz];
        int cw = adjW + 5;      /* +5 covers the (0,4)/(4,0) sig refs */
        uint8_t *mc = t->MagCache;
        int txClass = txclass;  /* get_tx_class(PlaneTxType), above */
        int eobThr1 = (adjH << bwl) >> 3;
        int eobThr2 = (adjH << bwl) >> 2;
        int brCap = AV1_COEFF_BASE_RANGE + AV1_NUM_BASE_LEVELS + 1;
        int brSz = txSzCtx < 3 ? txSzCtx : 3;
        /* TU-hoisted cdf family bases (identical addresses to the
         * per-call t->cdf->...[txSzCtx][ptype] chains; restrict keeps
         * them hoisted across the adaptation stores). coeff_base_cdf
         * entries are [4]+counter = 5 uint16 stride; br the same;
         * dc_sign [2]+counter = 3. */
        /* /br-mag byte cache (see struct comment) + the three
         * class-dependent neighbor offsets (hoisted like o0..o4). */
        uint8_t *qc = t->BrCache;
        int q1, q2, q3;
        if (txClass == AV1_TX_CLASS_2D) {
            q1 = 1; q2 = cw; q3 = cw + 1;
        } else if (txClass == AV1_TX_CLASS_HORIZ) {
            q1 = 1; q2 = cw; q3 = 2;
        } else {
            q1 = 1; q2 = cw; q3 = 2 * cw;
        }
        av1_cdf_ctx_t *cdfp = t->cdf;
        uint16_t * restrict cbb = &cdfp->coeff_base_cdf[txSzCtx][ptype][0][0];
        uint16_t * restrict cbr = &cdfp->coeff_br_cdf[brSz][ptype][0][0];
        uint16_t * restrict cds = &cdfp->dc_sign_cdf[ptype][0][0];
        uint16_t * restrict cbe = &cdfp->coeff_base_eob_cdf[txSzCtx][ptype][0][0];
        /* interior fast path note: the old 3-arm branch tree
         * (row==0&&col==0 / row>=4&&col>=4 / clamp+table) collapsed to
         * the single table load below -- every arm equals
         * ctx + table[min(row,4)][min(col,4)]: arm 1 because
         * table[txSz][0][0]==0 for every txSz row, arm 2 because that
         * load IS the [4][4] entry, arm 3 by construction. Same values,
         * two branches gone. */
        size_t pipe_pMp = 0;
        int pipe_pWrote = 0, pipe_pVal = 0;
        (void)pipe_pMp; (void)pipe_pWrote; (void)pipe_pVal;
        AV1_PROF_ENTER(AV1_PROF_COEF_LVL);
        /* restructure (bit-exact, gate-proven):
         *  - The EOB coefficient (c == eob-1) is PEELED: the per-
         *    iteration `c == eob-1` test and its threshold tree run
         *    once instead of per coefficient.
         *  - The base-ctx 5-neighbor mag is OFFSET-INDEXED: the three
         *    tx classes differ only in which five MagCache bytes they
         *    sum, so the per-coefficient class branch tree becomes
         *    five TU-hoisted byte offsets (o0..o4). The row >= adjH
         *    guard is subsumed: MagCache rows past the adjusted TU
         *    bottom hold zeros by the coeffs_release invariant, which
         *    is exactly what the guard returned (translated 16x64/
         *    64x16 scan slots land on those zero rows either way).
         *  - The br mag keeps its bounds checks but drops the dead
         *    `if (q < 0) q = -q;`: during this loop Quant holds only
         *    THIS TU's levels (all >= 1) plus zeros (coeffs_release
         *    between TUs + tile memset) -- signs are applied in the
         *    sign loop below, after every klvl mag read. Value-
         *    identical: min(q, brCap) == min(|q|, brCap) when q >= 0.
         *  - bctx: one TU-invariant branch (2D table vs H/V pos
         *    offset); the DC special case stays inside the 2D arm.
         * Same symbol sequence, same cdf indices, same stores. */
        {
            int o0, o1, o2, o3, o4;
            const uint8_t (*btab)[5];
            int is2d = (txClass == AV1_TX_CLASS_2D);
            if (is2d) {
                /* right, right2, down, down-right, down2 */
                o0 = 1; o1 = 2; o2 = cw; o3 = cw + 1; o4 = 2 * cw;
                btab = coeff_base_ctx_offset[txSz];
            } else if (txClass == AV1_TX_CLASS_HORIZ) {
                /* right, right2, right3, right4, down */
                o0 = 1; o1 = 2; o2 = 3; o3 = 4; o4 = cw;
                btab = 0;
            } else {
                /* right, down, down2, down3, down4 */
                o0 = 1; o1 = cw; o2 = 2 * cw; o3 = 3 * cw; o4 = 4 * cw;
                btab = 0;
            }
            int c = eob - 1;
            /* ---- peeled EOB coefficient ---- */
            {
                int pos = scan[c];
                int level = 0;
                int bctx;
                if (c == 0) bctx = AV1_SIG_COEF_CONTEXTS - 4;
                else if (c <= eobThr1) bctx = AV1_SIG_COEF_CONTEXTS - 3;
                else if (c <= eobThr2) bctx = AV1_SIG_COEF_CONTEXTS - 2;
                else bctx = AV1_SIG_COEF_CONTEXTS - 1;
                bctx = bctx - AV1_SIG_COEF_CONTEXTS +
                       AV1_SIG_COEF_CONTEXTS_EOB;
#ifdef AV1_BLKDBG
                if (ctr_on)
                    fprintf(stderr, "CTRST v=%u r=%u bp=%d\n",
                            t->msac.sym_val, t->msac.sym_range,
                            t->msac.bitpos);
#endif
                int cb = KSYM(&cbe[bctx * 4], 3);
#ifdef AV1_BLKDBG
                if (ctr_on)
                    fprintf(stderr, "CTR c=%d pos=%d EOBbase bctx=%d cb=%d\n",
                            c, pos, bctx, cb);
#endif
                level = 1 + cb;
                if (level > AV1_NUM_BASE_LEVELS) {
                    AV1_CENSUS_INC(7, 0);
                    int mag;
                    {
                        /* /three BrCache byte loads (padded
                         * zeros == the old bounds checks; stored
                         * values == the old clamped Q reads) */
                        int row = pos >> bwl;
                        int col = pos - (row << bwl);
                        size_t mp = (size_t)row * cw + col;
                        mag = qc[mp + q1] + qc[mp + q2] + qc[mp + q3];
                    }
                    mag = (mag + 1) >> 1;
                    if (mag > 6) mag = 6;
                    int brctx;
                    if (pos == 0) brctx = mag;
                    else if (txClass == 0)
                        brctx = ((pos >> bwl) < 2 &&
                                 (pos - ((pos >> bwl) << bwl)) < 2)
                                    ? mag + 7 : mag + 14;
                    else if (txClass == 1)
                        brctx = ((pos - ((pos >> bwl) << bwl)) == 0)
                                    ? mag + 7 : mag + 14;
                    else
                        brctx = ((pos >> bwl) == 0) ? mag + 7 : mag + 14;
                    for (int idx = 0; idx < AV1_COEFF_BASE_RANGE /
                                            (AV1_BR_CDF_SIZE - 1); idx++) {
                        int br = KSYM4(&cbr[brctx * 5]);
                        level += br;
#ifdef AV1_BLKDBG
                        if (ctr_on)
                            fprintf(stderr,
                                    "CTR c=%d pos=%d brctx=%d br=%d level=%d\n",
                                    c, pos, brctx, br, level);
#endif
                        if (br < (AV1_BR_CDF_SIZE - 1)) break;
                    }
                }
                if (level) {
                    int row = pos >> bwl;
                    int col = pos - (row << bwl);
                    t->Quant[pos] = level;
                    t->qrows |= 1ull << (pos >> qwl);
                    if (row < adjH) {
                        mc[(size_t)row * cw + col] = level < 3 ? level : 3;
                        qc[(size_t)row * cw + col] =
                            level < brCap ? level : brCap;
                        t->mcrows |= 1u << row;
                    }
                    nzlist[nz++] = (uint16_t)pos;
                    nzor |= (uint32_t)pos;
                    if (c == 0) firstIsC0 = 1;
                }
                c--;            /* advance past the peeled EOB slot */
            }
            /* ---- interior coefficients (reverse scan), software
             * pipelined ----
             * VALUE-IDENTITY PROOF vs the scalar 5-load loop:
             * - scan[] is a permutation of the TU's raster positions,
             *   so mc[mp_i] is written by at most ONE iteration (i)
             *   and is zero before it (inter-TU all-zero invariant;
             *   coeffs_release restores it after every TU).
             * - Slot c-1's 5-neighbor sum: bytes at addresses other
             *   than mp_c are final before iteration c runs (written
             *   by iterations with higher scan index, already done).
             *   The only pending byte is the one at mp_c, stored at
             *   the END of iteration c -- its value is EXACTLY
             *   min(level_c,3) when the store fires (level_c > 0 and
             *   row_c < adjH), else the byte is still 0.
             * - Therefore partial(c-1) [4 stable loads, issued BEFORE
             *   slot c's symbol decode so their L1 latency hides
             *   under the serial msac chain] + pendv(c-1) [the
             *   register-carried pending byte] == the original
             *   mc[mp+o0..o4] five-load sum, bit for bit.
             * - The bctx table term for slot c-1 is prefetched with
             *   the partial (independent of every symbol).
             * - At most one of the five offsets can hit mp_c: the
             *   class offset sets are pairwise distinct addresses
             *   ({1,2,cw,cw+1,2cw} / {1,2,3,4,cw} / {1,cw,2cw,3cw,
             *   4cw}, cw >= 6). */
            int Ppos = 0, Prow = 0, Pcol = 0, Pbtterm = 0;
            size_t Pmp = 0;
            int Ppartial = 0, Ppendv = 0;
            /* prime slot c (= eob-2): every neighbour byte is FINAL
             * here.  The peel's store (if it fired) landed before
             * this block ran, so the old compare-substitute against
             * pipe_pMp re-delivered exactly the value a plain load
             * reads: (pipe_pWrote ? pipe_pVal : 0) == mc[pipe_pMp]
             * by the store-then-read order and the TU-entry zero
             * invariant.  round 7: the five loads are plain -- no
             * compare, no branch, no pending state carried. */
            if (c >= 0) {
                int posN = scan[c];
                int rowN = posN >> bwl;
                int colN = posN - (rowN << bwl);
                size_t mpN = (size_t)rowN * cw + colN;
                int partialN = 0;
                partialN += mc[mpN + o0];
                partialN += mc[mpN + o1];
                partialN += mc[mpN + o2];
                partialN += mc[mpN + o3];
                partialN += mc[mpN + o4];
                Ppos = posN; Prow = rowN; Pcol = colN; Pmp = mpN;
                Ppartial = partialN;
                Ppendv = 0;
                if (is2d)
                    Pbtterm = btab[rowN < 4 ? rowN : 4][colN < 4 ? colN : 4];
                else {
                    int idxN = (txClass == AV1_TX_CLASS_VERT) ? rowN : colN;
                    if (idxN > 2) idxN = 2;
                    Pbtterm = coeff_base_pos_ctx_offset[idxN];
                }
            }
            for (; c >= 0; c--) {
                /* coefficient-loop watchdog (the eob can be
                 * garbage on a desynced stream; per-64 check is free).
                 * Bail through the exact golomb-error exit: release,
                 * zero invariant, tile error.  (r25: + the unit's
                 * ABSOLUTE deadline -- a partial wedge keeps the
                 * global progress clock alive; the wall-clock leg
                 * cannot be kept alive.) */
                if ((c & 63) == 63 &&
                    (av1_progress_dead() || av1_tile_unit_dead(t))) {
                    t->error = 1;
                    t->d->err = 1;
                    coeffs_release(t, txSz, eob);
                    KEXIT(0);
                }
                /* prefetch slot c-1: loads issue NOW, overlapping
                 * slot c's serial symbol chain.  round 7: the five
                 * neighbour loads are PLAIN (no compare/branch per
                 * offset): the byte at mp_c is STILL ZERO at this
                 * point -- slot c's store has not fired yet (it fires
                 * at the END of this iteration, after the symbol),
                 * the TU-entry invariant zeroes the cache, and scan[]
                 * is a permutation so no other iteration can ever
                 * touch it -- so loading it unconditionally delivers
                 * the same 0 the old compare-SKIP excluded, and the
                 * pending value rides in Ppendv exactly as before.
                 * The hit DETECTION is one branchless 5-way
                 * equality test (the offsets are TU-constants):
                 * setcc/or, no mispredictable branch ladder.
                 * mag = Ppartial + Ppendv stays bit-identical:
                 * partial now includes the zero byte where the old
                 * form skipped its load, and Ppendv still adds
                 * (hit && wrote) ? min(level,3) : 0. */
                int posN = 0, rowN = 0, colN = 0, bttermN = 0;
                size_t mpN = 0;
                int partialN = 0, hitN = 0;
                if (c >= 1) {
                    posN = scan[c - 1];
                    rowN = posN >> bwl;
                    colN = posN - (rowN << bwl);
                    mpN = (size_t)rowN * cw + colN;
                    partialN = mc[mpN + o0] + mc[mpN + o1]
                             + mc[mpN + o2] + mc[mpN + o3]
                             + mc[mpN + o4];
                    {
                        size_t dd = Pmp - mpN;   /* slot c's byte is the
                                                 * pending one iff its
                                                 * address is exactly
                                                 * one of the five
                                                 * neighbour offsets
                                                 * above slot c-1's */
                        hitN = (dd == (size_t)o0) | (dd == (size_t)o1)
                             | (dd == (size_t)o2) | (dd == (size_t)o3)
                             | (dd == (size_t)o4);
                    }
                    if (is2d)
                        bttermN = btab[rowN < 4 ? rowN : 4]
                                        [colN < 4 ? colN : 4];
                    else {
                        int idxN = (txClass == AV1_TX_CLASS_VERT) ? rowN : colN;
                        if (idxN > 2) idxN = 2;
                        bttermN = coeff_base_pos_ctx_offset[idxN];
                    }
                }
                /* finish slot c from carried state */
                int pos = Ppos, row = Prow, col = Pcol;
                int mag = Ppartial + Ppendv;
                int ctx = (mag + 1) >> 1;
                if (ctx > 4) ctx = 4;
                int bctx;
                if (is2d) {
                    if (pos == 0) bctx = 0;
                    else bctx = ctx + Pbtterm;
                } else {
                    bctx = ctx + Pbtterm;
                }
#ifdef AV1_BLOCK_STATS
                if (getenv("AV1_COEFCTX_DUMP") && plane == 0 && x4 == 0 &&
                    y4 == 0 && txSz == 4)
                    fprintf(stderr, "COEFCTX c=%d pos=%d bctx=%d\n", c,
                            pos, bctx);
#endif
#ifdef AV1_BLKDBG
                if (ctr_on)
                    fprintf(stderr,
                            "CTRST v=%u r=%u bp=%d row39=%d,%d,%d,%d\n",
                            t->msac.sym_val, t->msac.sym_range, t->msac.bitpos,
                            t->cdf->coeff_base_cdf[txSzCtx][ptype][39][0],
                            t->cdf->coeff_base_cdf[txSzCtx][ptype][39][1],
                            t->cdf->coeff_base_cdf[txSzCtx][ptype][39][2],
                            t->cdf->coeff_base_cdf[txSzCtx][ptype][39][3]);
#endif
                int level = KSYM4(&cbb[bctx * 5]);
#ifdef AV1_BLKDBG
                if (ctr_on)
                    fprintf(stderr, "CTR c=%d pos=%d base bctx=%d cb=%d\n",
                            c, pos, bctx, level);
#endif
                if (level > AV1_NUM_BASE_LEVELS) {
                    AV1_CENSUS_INC(7, 0);   /* br loop entered */
                    /* /BrCache byte loads (same values as the
                     * old bounds-checked clamped Quant reads; reads
                     * are final -- reverse scan, same argument as
                     * MagCache) */
                    int mag2;
                    {
                        size_t mp = (size_t)row * cw + col;
                        mag2 = qc[mp + q1] + qc[mp + q2] + qc[mp + q3];
                    }
                    mag2 = (mag2 + 1) >> 1;
                    if (mag2 > 6) mag2 = 6;
                    int brctx;
                    if (pos == 0) brctx = mag2;
                    else if (txClass == 0) {
                        brctx = (row < 2 && col < 2) ? mag2 + 7 : mag2 + 14;
                    } else if (txClass == 1) {
                        brctx = (col == 0) ? mag2 + 7 : mag2 + 14;
                    } else {
                        brctx = (row == 0) ? mag2 + 7 : mag2 + 14;
                    }
                    for (int idx = 0; idx < AV1_COEFF_BASE_RANGE /
                                            (AV1_BR_CDF_SIZE - 1); idx++) {
                        int br = KSYM4(&cbr[brctx * 5]);
                        level += br;
#ifdef AV1_BLKDBG
                        if (ctr_on)
                            fprintf(stderr,
                                    "CTR c=%d pos=%d brctx=%d br=%d"
                                    " level=%d\n",
                                    c, pos, brctx, br, level);
#endif
                        if (br < (AV1_BR_CDF_SIZE - 1)) break;
                    }
                }
                /* zero-store skip (invariant note above) */
                if (level) {
                    t->Quant[pos] = level;
                    t->qrows |= 1ull << (pos >> qwl);
                    if (row < adjH) {
                        mc[(size_t)row * cw + col] = level < 3 ? level : 3;
                        qc[(size_t)row * cw + col] =
                            level < brCap ? level : brCap;
                        t->mcrows |= 1u << row;
                    }
                    nzlist[nz++] = (uint16_t)pos;
                    nzor |= (uint32_t)pos;
                    if (c == 0) firstIsC0 = 1;
                }
                /* register join + rotate (level just resolved) */
                if (c >= 1) {
                    int wrote = (level > 0 && row < adjH) ? 1 : 0;
                    int pv = level < 3 ? level : 3;
                    Ppos = posN; Prow = rowN; Pcol = colN; Pmp = mpN;
                    Pbtterm = bttermN; Ppartial = partialN;
                    Ppendv = (hitN && wrote) ? pv : 0;
                }
            }
        }
        AV1_PROF_LEAVE();   /* klvl */
        /* publish the nonzero count to the tile context BEFORE
         * the ksign pass -- the error paths below call coeffs_release
         * before this function returns, and the release walks the
         * same list (klvl is complete here; ksign only reads). */
        t->nz = nz;
        /* rows of tw the nonzero positions can reach (>= 1). The
         * 64-wide transforms dequantize in a 32-wide adjusted layout,
         * so the shift saturates at 5. */
        {
            int ltw = av1_tx_width_log2[txSz];
            if (ltw > 5) ltw = 5;
            t->dq_rows = (int)(nzor >> ltw) + 1;
        }

        /* signs and golomb */
        AV1_PROF_ENTER(AV1_PROF_COEF_SIGN);
        /* Nonzero-list walk: klvl recorded the nonzero positions
         * in reverse scan order; walking the list backward reproduces
         * the original forward-scan visit order of exactly the
         * positions whose Quant != 0. The c == 0 dc-sign arm fires
         * only when scan index 0 held a nonzero level (firstIsC0),
         * which is the only case the original ever entered it. */
        for (int i = nz - 1; i >= 0; i--) {
            int pos = nzlist[i];
            int sign = 0;
            {
                if (i == nz - 1 && firstIsC0) {
                    int dcSign = 0;
                    for (int k = 0; k < w4; k++)
                        if (x4 + k < maxX4)
                            dcSign -= (t->above_dc[plane][x4 + k] == 1) ?
                                      1 : 0;
                    for (int k = 0; k < w4; k++)
                        if (x4 + k < maxX4)
                            dcSign += (t->above_dc[plane][x4 + k] == 2) ?
                                      1 : 0;
                    for (int k = 0; k < h4; k++)
                        if (y4 + k < maxY4)
                            dcSign -= (t->left_dc[plane][y4 + k] == 1) ?
                                      1 : 0;
                    for (int k = 0; k < h4; k++)
                        if (y4 + k < maxY4)
                            dcSign += (t->left_dc[plane][y4 + k] == 2) ?
                                      1 : 0;
                    int sctx = dcSign < 0 ? 1 : (dcSign > 0 ? 2 : 0);
                    sign = KSYM2(&cds[sctx * 3]);
                } else {
                    sign = KLIT1();
                }
            }
            if (t->Quant[pos] >
                (AV1_NUM_BASE_LEVELS + AV1_COEFF_BASE_RANGE)) {
                AV1_CENSUS_INC(7, 1);   /* golomb entered */
                /* Golomb-style escape (spec 5.11.39 / coeff_remaining):
                 * unbounded zero-run terminated by a 1. Bounded here so a
                 * desynced/corrupt stream can never spin forever: valid
                 * data has length <= ~16; the msac error state also
                 * terminates the loop. */
                int length = 0;
                do {
                    { extern volatile int g_av1_site; g_av1_site = 31; }
                    length++;
                    if (KLIT1()) break;
                    if (KERR || length > 64) {
                        KERRSET();
                        break;
                    }
                } while (1);
                /* Valid streams: length <= ~16 (20-bit coefficient). A
                 * longer run means entropy desync -> error out instead of
                 * shifting an int out of range (UB). */
                if (length > 24 || KERR) {
                    KERRSET();
                    KFLUSH();
                    AV1_PROF_LEAVE();   /* ksign error path */
                    /* restore the zero invariant the next TU depends on
                     * (the old code re-cleared the whole array per TU) */
                    coeffs_release(t, txSz, eob);
                    KEXIT(0);
                }
                int x = 1;
                for (int i2 = length - 2; i2 >= 0; i2--)
                    x = (x << 1) | KLIT1();
                t->Quant[pos] = x + AV1_COEFF_BASE_RANGE + AV1_NUM_BASE_LEVELS;
                if (KERR) {
                    KFLUSH();
                    AV1_PROF_LEAVE();   /* ksign error path */
                    coeffs_release(t, txSz, eob);
                    KEXIT(0);
                }
            }
            /* K-D: the original tail's three loads of
             * t->Quant[pos] (dcCategory check, mask, accumulate)
             * collapse to ONE -- the value rides a register through
             * the check, the 20-bit mask (an identity off the golomb
             * arm, where levels are <= NUM_BASE_LEVELS+
             * COEFF_BASE_RANGE), both accumulators, and the sign
             * negate. Store stays unconditional (bit-for-bit the
             * original's final buffer state: masked value, negated
             * iff sign). The dcCategory comparison deliberately
             * happens on the PRE-MASK value, exactly as the original
             * ordered it (a golomb-escaped level that wraps the
             * 20-bit mask must still read as > 0 here). */
            {
                int q = t->Quant[pos];
                if (pos == 0 && q > 0) dcCategory = sign ? 1 : 2;
                q = q & 0xFFFFF;
                culLevel += q;
                culLevelRaw += q;
                if (sign) q = -q;
                t->Quant[pos] = q;
            }
        }
        AV1_PROF_LEAVE();   /* ksign */
        KFLUSH();
        if (culLevel > 63) culLevel = 63;
#ifdef AV1_BLOCK_STATS
        av1_stat_eobsum += (unsigned long long)eob;
        av1_stat_coeffsum += culLevel;
        {
            extern int av1_trace_syms;
            static int trace_rawcul = -1;
            if (trace_rawcul < 0)
                trace_rawcul = getenv("AV1_TRACE_TXB") ? 1 : 0;
            if (av1_trace_syms && trace_rawcul)
                fprintf(stderr, "RAWCUL sym%llu p%d (%d,%d) rawcul=%d eob=%d\n",
                        (unsigned long long)t->msac.symbols, plane, startX,
                        startY, culLevelRaw, eob);
        }
        {
            int b = eob >= 1 ? (eob > 2 ? (eob > 4 ? (eob > 8 ? (eob > 16 ?
                (eob > 32 ? (eob > 64 ? (eob > 128 ? 15 : 14) :
                (eob > 256 ? 13 : 12)) : (eob > 64 ? 11 : 10)) :
                (eob > 16 ? 9 : 8)) : 7) : 6) : 5) : 4;
            av1_stat_eobhist[b]++;
        }
#endif
    }

    /* culLevel/dcCategory are per-TU constants: the per-element loops
     * are byte-identical to constant fills (memset with the byte value) */
    AV1_PROF_ENTER(AV1_PROF_COEF_TAIL);
    /* sx_fill (av1_smallxfer.h) -- same bytes, same spans, no
     * libc memset call for the 1..16-byte per-TU rows. */
    if (culLevel || dcCategory) {
        sx_fill(&t->above_level[plane][x4], (uint32_t)(uint8_t)culLevel, w4);
        sx_fill(&t->above_dc[plane][x4], (uint32_t)(uint8_t)dcCategory, w4);
        sx_fill(&t->left_level[plane][y4], (uint32_t)(uint8_t)culLevel, h4);
        sx_fill(&t->left_dc[plane][y4], (uint32_t)(uint8_t)dcCategory, h4);
    } else {
        sx_fill(&t->above_level[plane][x4], 0, w4);
        sx_fill(&t->above_dc[plane][x4], 0, w4);
        sx_fill(&t->left_level[plane][y4], 0, h4);
        sx_fill(&t->left_dc[plane][y4], 0, h4);
    }
    AV1_PROF_LEAVE();   /* ktail */
#ifdef AV1_BLOCK_STATS
    {
        extern int av1_trace_syms;
        static int trace_wcul = -1;
        if (trace_wcul < 0) trace_wcul = getenv("AV1_TRACE_TXB") ? 1 : 0;
        if (av1_trace_syms && trace_wcul)
            fprintf(stderr, "WCUL sym%llu p%d (%d,%d) cul=%d eob=%d dccat=%d ptx=%d\n",
                    (unsigned long long)t->msac.symbols, plane, startX, startY,
                    culLevel, eob, dcCategory, t->PlaneTxType);
    }
#endif
#ifdef AV1_BLOCK_STATS
    {
        static int qd = -1;
        if (qd < 0) qd = getenv("AV1_QUANT_DUMP") ? 1 : 0;
        if (qd) {
            fprintf(stderr, "QUANT p%d x%d y%d txsz%d eob=%d: ", plane, x4,
                    y4, txSz, eob);
            int nzc = 0;
            for (int c = 0; c < segEob; c++)
                if (t->Quant[c]) nzc++;
            fprintf(stderr, "nz=%d Q0=%d Q1=%d Q32=%d |", nzc,
                    (int)t->Quant[0], (int)t->Quant[1], (int)t->Quant[32]);
            for (int c = 0; c < eob && c < 300; c++) {
                int pos = scan ? scan[c] : c;
                if (t->Quant[pos])
                    fprintf(stderr, " c%d@%d(row%d,col%d)", c, pos,
                            pos >> 5, pos & 31);
            }
            fprintf(stderr, "\n");
        }
    }
#endif
    AV1_CEN_TU(t, eob, nz);
    KEXIT(eob);
}

/* Restore the Quant/MagCache all-zero invariant after a TU's
 * coefficients have been consumed (reconstruct reads the dequant
 * raster = exactly the slots scan[] addresses). O(eob) instead of
 * the old O(segEob) per-TU clear. Error paths skip this, but an msac
 * error aborts the tile, so the dirty state is never read.
 * round 7 (seek speed): the clear is now ROW-BATCHED off the two
 * dirty-row bitmaps coeffs() accumulated beside nzlist -- one
 * memset per dirty row instead of three scattered byte stores per
 * nonzero position.  VALUE-IDENTICAL by the nzlist invariants:
 * (a) every byte klvl ever stores nonzero (Quant, MagCache,
 * BrCache) sits at an nzlist position -- the ONLY Quant writers are
 * the two klvl store blocks plus the ksign pass's in-place
 * sign/golomb rewrites of the same nzlist positions, and the caches
 * are written nowhere else (rt_log_tu reads; the recon replay owns
 * its own template tile and zeroes its own Quant); (b) the cache
 * stores fire only at row < adjH, which is exactly the old clear's
 * guard; (c) a row-memset writes 0 over a superset of the row's
 * bytes, and every byte outside the nzlist positions was already 0
 * by the same invariant the old clear maintained -- so the
 * post-state is identical byte for byte.  Dense TUs (hundreds of
 * nonzeros spread over <= 64 rows) drop from ~3*nz scattered byte
 * stores to rows*3 short memsets (SSE); sparse TUs pay the same
 * order of stores they always did.  The eob>0 guard stays (it gates
 * the whole call at the sites; an all_zero TU has nz == 0 and both
 * bitmaps 0 anyway). */
static void coeffs_release(av1_tile_t *t, int txSz, int eob) {
    if (eob <= 0) { t->mcrows = 0; t->qrows = 0; return; }
    int adjTxSz = av1_adjusted_tx_size[txSz];
    int adjW = 1 << av1_tx_width_log2[adjTxSz];
    int cw = adjW + 5;
    uint8_t *mc = t->MagCache;
    uint8_t *qc = t->BrCache;   /* /same cells as MagCache */
    uint32_t mr = t->mcrows;
    t->mcrows = 0;
    while (mr) {
        int row = __builtin_ctz(mr);
        mr &= mr - 1;
        memset(mc + (size_t)row * cw, 0, (size_t)cw);
        memset(qc + (size_t)row * cw, 0, (size_t)cw);
    }
    {
        int W = av1_tx_width[txSz];   /* full-width raster rows */
        uint64_t qr = t->qrows;
        t->qrows = 0;
        int32_t *Q = t->Quant;
        while (qr) {
            int row = __builtin_ctzll(qr);
            qr &= qr - 1;
            memset(Q + (size_t)row * W, 0, (size_t)W * sizeof *Q);
        }
    }
}

/* ------------------------------------------------------------------ */
/* Reconstruct (7.12.3)                                                */
/* ------------------------------------------------------------------ */
/* DFD exact-edge cache -- the recon-side cache writes (the v1.0.6
 * bleed round; the design lives in the ec_row field block in
 * av1_tile.h and the ec_shadow/ec_colsh field blocks in
 * av1_internal.h).
 *
 * Three write sites keep the cache exact for every decode path:
 *   1. THIS one (reconstruct): pred + residual, once each non-skip
 *      TU completes. Intra TUs read the TU's native-dims prediction
 *      (pred_buf, still live in av1_pred.c's TLS for this TU) plus
 *      this TU's Residual; inter TUs have no native recon under
 *      DFD, so the just-folded plane value is replicated to the
 *      two native rows/cols of its quad.
 *   2. av1_pred.c's fold-store (skip / eob-0 intra TUs: pred only).
 *   3. av1_inter.c's predict_inter tail (inter pred before any
 *      residual; overwritten here when the residual exists).
 * COVERAGE (round 13 -- THE STRIP-WRITE REDUCTION, take 2): every
 * TU writes the odd native rows <r % 4 == 3> of its footprint
 * (one per 4 native rows) and its ENTIRE right column (both
 * parities). THE STRUCTURAL FACT that makes this the exact
 * minimal set: every reader of ec_shadow reads at native row
 * 2y-1 where 2y is the READER's top row -- and every TU top is
 * 4-aligned (the TX grid steps by 4), so every read lands on a
 * row == 3 (mod 4). The round-12 posture (ALL odd rows) paid
 * ~9-12ms/frame for coverage the reads never touch; the round-12
 * bottom-row-only attempt (this round's take 1, reproduced its
 * 4.3-MAD keyframe regression to the byte) broke on the reads
 * whose owning block is TALLER than the reader's distance to it:
 * the CORNER (2y-1, 2x-1) and the above-right reach beyond the
 * reader's span sit on INTERIOR rows of the above-left /
 * upper-right blocks (forensics: the first divergent TU
 * (864,24,16x16) read the corner at (23,863) -- the 128 alloc
 * fill instead of the true 17; its owner spans across the
 * reader's boundary). Rows == 3 (mod 4) covers every read BY
 * CONSTRUCTION (the reader's row is in the set), at half the
 * full-coverage write count. The left-col gather reads down the
 * odd column 2x-1 over BOTH parities of row, so the right-column
 * store stays full-height. Direct-mapped, one owner per (row,
 * col): order-independent, band-parallel safe. Raster order
 * guarantees every read is preceded by its owner's write. */
static void nec_write_recon(av1_tile_t *t, int plane, int x, int y,
                            int w, int h, int flipUD, int flipLR) {
    av1dec_t *d = t->d;
    if (!av1_pfit(d, plane) || !d->ec_colsh[plane] || !d->ec_shadow[plane])
        return;   /* round-12: per-plane gate -- the v6/v7 chroma is
         * native geometry and must keep the native plane as its edge
         * source (the shadow machinery is the folded-plane design) */
    /* Edge TUs legally extend past the frame; the caches only cover
     * the real plane dims (see av1_pred_ec_strips for the argument). */
    int subXN = plane ? d->seq.subsampling_x : 0;
    int subYN = plane ? d->seq.subsampling_y : 0;
    int pw = (d->mi.mi_cols * AV1_MI_SIZE) >> subXN;
    int ph = (d->mi.mi_rows * AV1_MI_SIZE) >> subYN;
    if (t->is_inter) {
        /* DFD v3 (the inter-bleed final round): the inter TU's TRUE
         * native samples -- the live v3 native-geometry pred (this
         * block's MC/blend output, bit-identical to the native lane)
         * plus this TU's Residual with the full flip mirror -- so
         * the quad-phase maps (and thus the native reference slot
         * rebuilt from them at the refresh) are EXACT for inter
         * regions too. The old lane (the fold-replicate below) is
         * the BRAN_DFDV2 fallback.
         * DFD v10 (the fifteenth round): the LUMA takes the same
         * exact-native path (the v10 inter MC runs the native
         * kernels into the same scratch) PLUS the EXACT FOLD: the
         * native recon samples are in hand here, so the fit cell is
         * written as fold(native recon) DIRECTLY (round-half-even of
         * the clipped box sum) with the ec_qres residue -- replacing
         * both the pred tail's provisional fold(pred) and the
         * historical fold-add decomposition (fold(pred)+fold(res)
         * != fold(pred+res) under the tie; the v3 lane carried that
         * +-0.5-level error). The inter recon is thereby the EXACT
         * fold of the native recon and the CfL walk reads true box
         * sums on every frame. */
        if (d->dfd_v3 || (d->dfd_v10 && plane == 0)) {
            int bx, by, bw, bh;
            const uint8_t *sp =
                av1_inter_v3_pred(plane, &bx, &by, &bw, &bh);
            if (sp && x >= bx && y >= by && x + w <= bx + bw &&
                y + h <= by + bh) {
                const int32_t *res = t->Residual;
                int sx = x - bx, sy = y - by;
                if (d->dfd_v10 && plane == 0) {
                    /* THE EXACT INTER FOLD (v10): same per-sample
                     * clip + box sum + half-to-even + residue as the
                     * exact INTRA fold above; the residual's flip
                     * mirror follows the same mapping. */
                    uint8_t *fb = d->cur[0];
                    int fstride = d->y_stride;
                    int xh = x >> 1, yh = y >> 1;
                    int8_t *rqp = d->ec_qres
                        ? d->ec_qres + (size_t)yh * d->ec_qres_stride
                          + xh
                        : NULL;
                    int use_avx2 = !flipUD && !flipLR
                        && (w >> 1) >= 4 && fold_have_avx2();
                    for (int i = 0; i < (h >> 1); i++) {
                        uint8_t *rp =
                            fb + (size_t)(yh + i) * fstride + xh;
                        int8_t *rq2 = rqp
                            ? rqp + (size_t)i * d->ec_qres_stride : NULL;
                        const uint8_t *p0 =
                            sp + (size_t)(sy + 2 * i) * bw + sx;
                        const uint8_t *p1 = p0 + bw;
                        const int32_t *r0 =
                            res + (size_t)(flipUD ? (h - 1 - 2 * i)
                                                  : 2 * i) * w;
                        const int32_t *r1 =
                            res + (size_t)(flipUD ? (h - 2 - 2 * i)
                                                  : 2 * i + 1) * w;
                        if (use_avx2) {
                            nec_fold_sp_avx2(rp, p0, p1, r0, r1,
                                             w >> 1, rq2);
                            continue;
                        }
                        for (int j = 0; j < (w >> 1); j++) {
                            int dX0 = 2 * j, dX1 = 2 * j + 1;
                            int c0 = flipLR ? (w - 1 - dX0) : dX0;
                            int c1 = flipLR ? (w - 1 - dX1) : dX1;
                            int a = p0[dX0] + r0[c0];
                            int b = p0[dX1] + r0[c1];
                            int c = p1[dX0] + r1[c0];
                            int e = p1[dX1] + r1[c1];
                            a = a < 0 ? 0 : (a > 255 ? 255 : a);
                            b = b < 0 ? 0 : (b > 255 ? 255 : b);
                            c = c < 0 ? 0 : (c > 255 ? 255 : c);
                            e = e < 0 ? 0 : (e > 255 ? 255 : e);
                            int s2 = a + b + c + e;
                            int v = (s2 + 2) >> 2;
                            if ((s2 & 3) == 2 && (v & 1)) v--;
                            rp[j] = (uint8_t)v;
                            if (rq2) rq2[j] = (int8_t)(s2 - 4 * v);
                        }
                    }
                }
                int ds3 = 0;
                uint8_t *dsBase = NULL;
                if (av1_v3ds_live(d)) {
                    ds3 = plane ? d->v3_dstride / 2 : d->v3_dstride;
                    dsBase = d->v3_dslot[plane];
                }
                /* every odd native row (the direct-slot mirror) */
                int row_sp_vec = !flipUD && !flipLR
                    && fold_have_avx2();
                for (int r = 1; r < h; r += 2) {
                    if (y + r >= ph) break;
                    uint8_t *rowc = d->ec_shadow[plane]
                        + (size_t)((y + r) >> 1) * d->ec_sstride[plane];
                    uint8_t *drow = dsBase
                        ? dsBase + (size_t)(y + r) * ds3 + x : NULL;
                    const uint8_t *prow = sp + (size_t)(sy + r) * bw + sx;
                    const int32_t *rrow =
                        res + (size_t)(flipUD ? (h - 1 - r) : r) * w;
                    if (row_sp_vec) {
                        int n = w;
                        if (x + n > pw) n = pw - x;
                        if (n > 0) nec_row_sp_avx2(rowc + x, drow,
                                                  prow, rrow, n);
                        continue;
                    }
                    for (int c = 0; c < w && x + c < pw; c++) {
                        int cc = flipLR ? (w - 1 - c) : c;
                        int v = prow[c] + rrow[cc];
                        uint8_t cv = (uint8_t)(v < 0 ? 0 : (v > 255 ? 255 : v));
                        rowc[x + c] = cv;
                        if (drow) drow[c] = cv;
                    }
                }
                if (x + w - 1 < pw) {
                    uint8_t *colp = d->ec_colsh[plane] +
                        (size_t)((x + w - 1) >> 1);
                    int cc0 = flipLR ? 0 : (w - 1);
                    const int32_t *rcol = res + cc0;
                    for (int r = 0; r < h && y + r < ph; r++) {
                        int rr = flipUD ? (h - 1 - r) : r;
                        int pv = sp[(size_t)(sy + r) * bw + sx + (w - 1)];
                        int rv = rcol[(size_t)rr * w];
                        int v = pv + rv;
                        colp[(size_t)(y + r) * d->ec_csstride[plane]] =
                            (uint8_t)(v < 0 ? 0 : (v > 255 ? 255 : v));
                    }
                }
                if (dsBase) {
                    for (int r = 0; r < h; r += 2) {
                        if (y + r >= ph) break;
                        uint8_t *rr = dsBase + (size_t)(y + r) * ds3 + x;
                        const uint8_t *prow =
                            sp + (size_t)(sy + r) * bw + sx;
                        const int32_t *rrow =
                            res + (size_t)(flipUD ? (h - 1 - r) : r) * w;
                        if (row_sp_vec) {
                            int n = w;
                            if (x + n > pw) n = pw - x;
                            if (n > 0) nec_row_sp_avx2(rr, NULL,
                                                      prow, rrow, n);
                            continue;
                        }
                        for (int c = 0; c < w && x + c < pw; c++) {
                            int cc = flipLR ? (w - 1 - c) : c;
                            int v = prow[c] + rrow[cc];
                            rr[c] =
                                (uint8_t)(v < 0 ? 0 : (v > 255 ? 255 : v));
                        }
                    }
                } else if (d->ec_row2[plane]) {
                    for (int r = 0; r < h; r += 2) {
                        if (y + r >= ph) break;
                        uint8_t *rr = d->ec_row2[plane] +
                            (size_t)((y + r) >> 1) * d->ec_r2stride[plane];
                        const uint8_t *prow =
                            sp + (size_t)(sy + r) * bw + sx;
                        const int32_t *rrow =
                            res + (size_t)(flipUD ? (h - 1 - r) : r) * w;
                        if (row_sp_vec) {
                            int n = w;
                            if (x + n > pw) n = pw - x;
                            if (n > 0) nec_row_sp_avx2(rr + x, NULL,
                                                      prow, rrow, n);
                            continue;
                        }
                        for (int c = 0; c < w && x + c < pw; c++) {
                            int cc = flipLR ? (w - 1 - c) : c;
                            int v = prow[c] + rrow[cc];
                            rr[x + c] =
                                (uint8_t)(v < 0 ? 0 : (v > 255 ? 255 : v));
                        }
                    }
                }
                return;
            }
        }
        /* the fold-add has already written the TU's half plane
         * (geometric positions -- the flip is baked in), so every
         * folded sample IS the recon; replicate each to the two
         * native rows/cols of its quad. ROUND-13 STRIP-WRITE
         * REDUCTION: only rows <r % 4 == 3> of the native extent
         * are written -- every ec_shadow read lands on such a row
         * (the reader's top is 4-aligned), which the bottom-row-
         * only attempt (reverted in-round) missed on the corner /
         * above-right reach of taller neighbors. */
        int stride = plane ? d->c_stride : d->y_stride;
        const uint8_t *src = d->cur[plane];
        int xh = x >> 1, yh = y >> 1;
        for (int r = 3; r < h; r += 4) {
            if (y + r >= ph) break;
            uint8_t *rowc = d->ec_shadow[plane]
                + (size_t)((y + r) >> 1) * d->ec_sstride[plane];
            const uint8_t *fr =
                src + (size_t)(yh + (r >> 1)) * stride + xh;
            for (int j = 0; j < (w >> 1) && x + 2 * j < pw; j++) {
                rowc[x + 2 * j] = fr[j];
                if (x + 2 * j + 1 < pw) rowc[x + 2 * j + 1] = fr[j];
            }
        }

        if (x + w - 1 < pw) {
            uint8_t *colp =
                d->ec_colsh[plane] + (size_t)((x + w - 1) >> 1);
            const uint8_t *fc =
                src + (size_t)yh * stride + (xh + (w >> 1) - 1);
            for (int r = 0; r < h && y + r < ph; r++)
                colp[(size_t)(y + r) * d->ec_csstride[plane]] =
                    fc[(size_t)(r >> 1) * stride];
        }
        return;
    }
    /* intra: pred_buf (native dims, this TU's prediction, includes
     * any CfL AC that av1_predict_chroma_from_luma folded in) plus
     * this TU's Residual. THE MAPPING: the Residual array holds the
     * RAW itx output -- for a flipped transform (FLIPADST), array
     * row r carries the residual of PLANE row h-1-r (the fold-add
     * compensates by mirroring the destination fit cell, which is
     * exact for group SUMS but says nothing per-sample). The single
     * native sample at TU-relative (dX, dY) therefore reads
     * Residual[(flipUD ? h-1-dY : dY)*w + (flipLR ? w-1-dX : dX)]
     * -- the PLAIN FULL MIRROR. The old group-index mirror
     * (rr = 2*(hh-1-gr)+gd) kept the within-group parity bit
     * unmirrored, reading the ADJACENT row/col's residual for every
     * flipped TU: at ringing edges that adjacent sample differs by
     * tens of levels, seeding flat-DC cache patches that the causal
     * intra chain amplified into the field's bleed. */
    int16_t *pb = av1_pred_buf();
    const int32_t *res = t->Residual;
    /* ROUND-13 STRIP-WRITE REDUCTION (take 2): the odd native rows
     * <r % 4 == 3> -- every ec_shadow read lands on such a row (the
     * reader's top row is 4-aligned), covering the corner and the
     * above-right reach that the bottom-row-only attempt missed on
     * taller neighbors (their interior rows own the reader's
     * boundary row). The right column below stays full-height (the
     * below-left reach reads down it, both parities). */
    int ds3 = plane ? 0 : 0;
    uint8_t *dsBase = NULL;
    if (av1_v3ds_live(d)) {
        ds3 = plane ? d->v3_dstride / 2 : d->v3_dstride;
        dsBase = d->v3_dslot[plane];
    }
    /* ROUND-15 (the v10 lesson): the r%4==3 reduction serves ONLY
     * the intra edge gathers (every read lands on such a row). The
     * REBUILD lanes (v3 / v10) read EVERY odd native row at the
     * slot refresh (dfdv3/dfdv10_slot_store) -- under them the
     * shadow writes must cover ALL odd rows or the rebuilt native
     * reference carries stale rows (the first v10 cut's 23-80 MAD
     * luma corruption, 3 of every 4 odd rows reading the 128 fill
     * or the previous frame's strips). */
    int rfull = d->dfd_v3 || d->dfd_v10;
    int row_pb_vec = !flipUD && !flipLR && fold_have_avx2();
    for (int r = rfull ? 1 : 3; r < h; r += rfull ? 2 : 4) {
        if (y + r >= ph) break;
        uint8_t *rowc = d->ec_shadow[plane]
            + (size_t)((y + r) >> 1) * d->ec_sstride[plane];
        uint8_t *drow = dsBase
            ? dsBase + (size_t)(y + r) * ds3 + x : NULL;
        const int16_t *prow = pb + (size_t)r * w;
        const int32_t *rrow =
            res + (size_t)(flipUD ? (h - 1 - r) : r) * w;
        if (row_pb_vec) {
            int n = w;
            if (x + n > pw) n = pw - x;
            if (n > 0) nec_row_pb_avx2(rowc + x, drow, prow, rrow, n);
            continue;
        }
        for (int dX = 0; dX < w && x + dX < pw; dX++) {
            int cc = flipLR ? (w - 1 - dX) : dX;
            int v = prow[dX] + rrow[cc];
            uint8_t cv = (uint8_t)(v < 0 ? 0 : (v > 255 ? 255 : v));
            rowc[x + dX] = cv;
            if (drow) drow[dX] = cv;
        }
    }
    /* the full right column, both parities (the left-col reads) */
    if (x + w - 1 < pw) {
        uint8_t *colp = d->ec_colsh[plane] + (size_t)((x + w - 1) >> 1);
        int cc0 = flipLR ? 0 : (w - 1);
        const int32_t *rcol = res + cc0;
        for (int r = 0; r < h && y + r < ph; r++) {
            int rr = flipUD ? (h - 1 - r) : r;
            int pv = pb[(size_t)r * w + (w - 1)];
            int rv = rcol[(size_t)rr * w];
            int v = pv + rv;
            colp[(size_t)(y + r) * d->ec_csstride[plane]] =
                (uint8_t)(v < 0 ? 0 : (v > 255 ? 255 : v));
        }
    }
    /* DFD v3: the even rows -- DIRECT into the live slot when the
     * single-slot mode is armed, else the even-row plane. ROUND-13:
     * the even-row plane's writes are now dfd_v3-gated (mirroring
     * av1_pred.c's strips fix): nothing on the v2/v6/v7 pins reads
     * ec_row2 (the sole reader is dfdv3_slot_store, the v3 quad-
     * phase rebuild), so the writes were pure dead work there. */
    if (dsBase) {
        for (int r = 0; r < h; r += 2) {
            if (y + r >= ph) break;
            uint8_t *rr = dsBase + (size_t)(y + r) * ds3 + x;
            const int16_t *prow = pb + (size_t)r * w;
            const int32_t *rrow =
                res + (size_t)(flipUD ? (h - 1 - r) : r) * w;
            if (row_pb_vec) {
                int n = w;
                if (x + n > pw) n = pw - x;
                if (n > 0) nec_row_pb_avx2(rr, NULL, prow, rrow, n);
                continue;
            }
            for (int c = 0; c < w && x + c < pw; c++) {
                int cc = flipLR ? (w - 1 - c) : c;
                int v = prow[c] + rrow[cc];
                rr[c] = (uint8_t)(v < 0 ? 0 : (v > 255 ? 255 : v));
            }
        }
    } else if ((d->dfd_v3 || d->dfd_v10) && d->ec_row2[plane]) {
        /* DFD v10: the intra TUs' even rows feed the same rebuild
         * (the v10 slot store reads ec_row2 exactly as the v3 one) */
        for (int r = 0; r < h; r += 2) {
            if (y + r >= ph) break;
            uint8_t *rr = d->ec_row2[plane] +
                (size_t)((y + r) >> 1) * d->ec_r2stride[plane];
            const int16_t *prow = pb + (size_t)r * w;
            const int32_t *rrow =
                res + (size_t)(flipUD ? (h - 1 - r) : r) * w;
            if (row_pb_vec) {
                int n = w;
                if (x + n > pw) n = pw - x;
                if (n > 0) nec_row_pb_avx2(rr + x, NULL, prow, rrow, n);
                continue;
            }
            for (int c = 0; c < w && x + c < pw; c++) {
                int cc = flipLR ? (w - 1 - c) : c;
                int v = prow[c] + rrow[cc];
                rr[x + c] = (uint8_t)(v < 0 ? 0 : (v > 255 ? 255 : v));
            }
        }
    }
}

static void reconstruct(av1_tile_t *t, int plane, int x, int y, int txSz) {
    av1dec_t *d = t->d;
    int log2w = av1_tx_width_log2[txSz];
    int log2h = av1_tx_height_log2[txSz];
    int w = 1 << log2w, h = 1 << log2h;
    int tw = w < 32 ? w : 32;
    int th = h < 32 ? h : 32;
    int dqDenom = 1;
    if (txSz == AV1_TX_32X32 || txSz == AV1_TX_16X32 || txSz == AV1_TX_32X16 ||
        txSz == AV1_TX_16X64 || txSz == AV1_TX_64X16)
        dqDenom = 2;
    else if (txSz == AV1_TX_64X64 || txSz == AV1_TX_32X64 ||
             txSz == AV1_TX_64X32)
        dqDenom = 4;
    int bitdepth = d->seq.bit_depth;
    int flipUD = t->PlaneTxType == AV1_FLIPADST_DCT ||
                 t->PlaneTxType == AV1_FLIPADST_ADST ||
                 t->PlaneTxType == AV1_V_FLIPADST ||
                 t->PlaneTxType == AV1_FLIPADST_FLIPADST;
    int flipLR = t->PlaneTxType == AV1_DCT_FLIPADST ||
                 t->PlaneTxType == AV1_ADST_FLIPADST ||
                 t->PlaneTxType == AV1_H_FLIPADST ||
                 t->PlaneTxType == AV1_FLIPADST_FLIPADST;

    int qindex = get_qindex(t, 0, t->segment_id);
#ifdef AV1_BLOCK_STATS
    {
        static int lastfr = -1;
        static long txh[19];
        if (d->frame_counter != lastfr) {
            if (lastfr >= 0) {
                fprintf(stderr, "TXHIST f%d:", lastfr);
                for (int i = 0; i < 19; i++)
                    if (txh[i]) fprintf(stderr, " %d:%ld", i, txh[i]);
                fprintf(stderr, "\n");
            }
            memset(txh, 0, sizeof txh);
            lastfr = d->frame_counter;
        }
        if (txSz >= 0 && txSz < 19) txh[txSz]++;
    }
#endif
    int dcq, acq;
    if (plane == 0) {
        dcq = av1_dc_q(qindex + d->fr.delta_q_y_dc, bitdepth);
        acq = av1_ac_q(qindex, bitdepth);
    } else if (plane == 1) {
        dcq = av1_dc_q(qindex + d->fr.delta_q_u_dc, bitdepth);
        acq = av1_ac_q(qindex + d->fr.delta_q_u_ac, bitdepth);
    } else {
        dcq = av1_dc_q(qindex + d->fr.delta_q_v_dc, bitdepth);
        acq = av1_ac_q(qindex + d->fr.delta_q_v_ac, bitdepth);
    }

    /* quantization matrices (spec 7.12.3 step 1b). When
     * using_qmatrix is 1, the plane transform type is strictly less
     * than IDTX (spec Tx_Type order: DCT_DCT=0 .. FLIPADST_ADST=8,
     * IDTX=9, V_DCT=10 .. H_FLIPADST=15 -- so IDTX and every V_/H_
     * combo are EXCLUDED), and the block's segment is not lossless
     * (lossless segments resolve to qm level 15 = no matrix), each
     * coefficient's quantizer is scaled by the normative weight
     * matrix:
     *     q2 = Round2( q * W, 5 ),
     *     W = Quantizer_Matrix[level][plane > 0][Qm_Offset[txSz]
     *                                + i * tw + j]
     * (tw = Min(32,w), th = Min(32,h); 64-wide blocks reuse the 32x32
     * weights). q itself is the SAME dc/ac lookup as above, so the
     * non-QM path (qm_on == 0) keeps its exact arithmetic -- the
     * frozen battery must not move by a single bit. */
    int qm_on = 0;
    const uint16_t *qm_w = NULL;
    if (d->fr.using_qmatrix && !t->Lossless &&
        t->PlaneTxType < AV1_IDTX) {
        int qm_lvl = plane == 0 ? d->fr.qm_y
                   : (plane == 1 ? d->fr.qm_u : d->fr.qm_v);
        if (qm_lvl >= 0 && qm_lvl < AV1_QM_MAX_LEVEL) {
            qm_on = 1;
            qm_w = av1_qm_matrix[qm_lvl][plane > 0] +
                   av1_qm_offset[txSz];
        }
    }
    int32_t dcq_eff = dcq;
    if (qm_on) dcq_eff = (dcq * (int32_t)qm_w[0] + 16) >> 5;

    int32_t lim = (int32_t)1 << (7 + bitdepth);
#ifdef AV1_BLOCK_STATS
    if (plane == 0 && x == 0 && y == 0) {
        extern int av1_dump_tx_blocks;
        if (av1_dump_tx_blocks)
            fprintf(stderr, "DEQ qidx=%d dcq=%d acq=%d dqydc=%d\n", qindex,
                    dcq, acq, d->fr.delta_q_y_dc);
    }
#endif
    /* dqDenom is a power of two (1/2/4): division == right shift on the
     * non-negative magnitude -- identical results, no div instruction.
     * The DC coefficient is handled separately so the bulk loop has a
     * constant quantizer and can vectorize. */
    {
        const int sh = dqDenom == 1 ? 0 : (dqDenom == 2 ? 1 : 2);
        const uint32_t mask = 0xFFFFFF;
        const int nt = tw * th;
        int rows = t->dq_rows;
        if (dq_bound_off()) rows = th;
        if (rows < 1) rows = 1;
        if (rows > th) rows = th;
        const int need = rows * tw;
        /* Fresh / poisoned scratch: establish the zero invariant BEFORE
         * the DC store below -- this memset covers Dequant[0] too. */
        if (t->dq_magic != AV1_DQ_MAGIC) {
            memset(t->Dequant, 0, sizeof t->Dequant);
            t->dq_hwm = 0;
            t->dq_magic = AV1_DQ_MAGIC;
        }
        int32_t hwm = t->dq_hwm;
        if (hwm < 0 || hwm > 1024) hwm = 1024;   /* treat as all dirty */
        int32_t dq0 = t->Quant[0] * dcq_eff;
        int sign0 = dq0 < 0 ? -1 : 1;
        int32_t a0 = dq0 < 0 ? -dq0 : dq0;
        t->Dequant[0] = av1_clip(sign0 * (int32_t)((a0 & mask) >> sh),
                                 -lim, lim - 1);
        /* AC bulk: one constant quantizer, 8 lanes/iter (AVX2 twin,
         * dispatch + BRAN_NO_AVX2DEQ above). Row 0 skips the DC entry
         * (computed above with dcq); all other entries get the acq
         * path, identical to the scalar loop below.
 * QM path: the per-row quantizer vector q2row[j] =
         * Round2(acq * W[i*tw+j], 5) is precomputed per row, then the
         * same lane recipe runs against it (dequant_row_avx2_qm /
         * scalar lookup below). */
        int32_t q2row[36];
        if (qm_on) {
            for (int j = 0; j < tw; j++)
                q2row[j] = (acq * (int32_t)qm_w[j] + 16) >> 5;  /* row 0 */
        }
        /* eob-bounded dequant. Quant is zero outside
         * the TU's nonzero list (zero invariant), so dequantizing rows
         * [0, rows) -- rows = t->dq_rows, derived from that list --
         * covers every entry that can come out nonzero.  Rows [rows, th)
         * must still READ as zero for the transform, and Dequant is
         * dirty scratch the tile / band zero does not clear: the tail
         * is restored with one memset of exactly the entries the
         * watermark (av1_tile.h: dq_magic / dq_hwm) says are dirty,
         * instead of arithmetic over all tw x th entries of every TU.
         * Value-identical: a skipped lane would evaluate q == 0 -> 0.
         * The non-QM AVX2 path also runs as ONE call over [1, need):
         * the per-row split exists only for the QM path's per-row
         * quantizer, and it cost a call plus a scalar tail (< 8 lanes)
         * per row -- four scalar calls for every 4x4 TU.
         * BRAN_NO_DQBOUND=1 is the A/B twin (full tw x th dequant, the
         * watermark kept consistent, so the twin stays switchable). */
#if defined(__SSE2__) && (defined(__x86_64__) || defined(__i386__))
        if (deq_have_avx2()) {
            if (!qm_on) {
                dequant_row_avx2(&t->Quant[1], &t->Dequant[1], need - 1,
                                 acq, sh, lim);
            } else {
                for (int i = 0; i < rows; i++) {
                    const int rowbase = i * tw;
                    int n = (i == 0) ? tw - 1 : tw;   /* DC handled separately */
                    const int32_t *qsrc = (i == 0) ? &t->Quant[1] : &t->Quant[rowbase];
                    if (i > 0)
                        for (int j = 0; j < tw; j++)
                            q2row[j] =
                                (acq * (int32_t)qm_w[rowbase + j] + 16) >> 5;
                    dequant_row_avx2_qm(
                        qsrc, &t->Dequant[rowbase + (i == 0 ? 1 : 0)], n,
                        &q2row[(i == 0) ? 1 : 0], sh, lim);
                }
            }
        } else
#endif
        for (int i = 0; i < rows; i++) {
            const int rowbase = i * tw;
            if (qm_on)
                for (int j = 0; j < tw; j++)
                    q2row[j] =
                        (acq * (int32_t)qm_w[rowbase + j] + 16) >> 5;
            for (int j = (i == 0) ? 1 : 0; j < tw; j++) {
                int32_t q = t->Quant[rowbase + j];
                if (!q) { t->Dequant[rowbase + j] = 0; continue; }
                int32_t q2 = qm_on ? q2row[j] : (int32_t)acq;
                int32_t dq = q * q2;
                int sign = dq < 0 ? -1 : 1;
                int32_t a = dq < 0 ? -dq : dq;
                t->Dequant[rowbase + j] =
                    av1_clip(sign * (int32_t)((a & mask) >> sh), -lim, lim - 1);
            }
        }
        /* tail: [need, min(hwm, nt)) may still hold an older TU's
         * values; beyond hwm the buffer is zero by invariant.  A dirty
         * prefix reaching past this TU (hwm > nt) is left as is. */
        {
            int32_t zlim = hwm < nt ? hwm : nt;
            if (zlim > need)
                memset(&t->Dequant[need], 0,
                       (size_t)(zlim - need) * sizeof(int32_t));
            t->dq_hwm = (hwm > nt) ? hwm : (int32_t)need;
        }
    }

#ifdef AV1_BLOCK_STATS
    if (getenv("AV1_RECON_DUMP") && d->frame_counter == atoi(getenv("AV1_RECON_DUMP")) &&
        plane == 0) {
        fprintf(stderr, "RDUMP x=%d y=%d txSz=%d ptt=%d qidx=%d dcq=%d acq=%d"
                " dqn=%d Q0=%d D0=%d seg=%d loss=%d\n",
                x, y, txSz, t->PlaneTxType, qindex, dcq, acq, dqDenom,
                (int)t->Quant[0], (int)t->Dequant[0], t->segment_id, t->Lossless);
    }
#endif
    AV1_PROF_ENTER(AV1_PROF_ITX);
    av1_inverse_transform(txSz, t->PlaneTxType, t->Lossless, bitdepth,
                          t->Dequant, t->Residual);
    AV1_PROF_LEAVE();
#ifdef AV1_BLOCK_STATS
    if (plane == 0 && x == 0 && y == 0 && d->frame_counter == 2 &&
        d->obu_seq == 1) {
        fprintf(stderr, "RECON0 txSz=%d ptt=%d Q0=%d D0=%d R0=%d R1=%d\n",
                txSz, t->PlaneTxType, (int)t->Quant[0], (int)t->Dequant[0],
                (int)t->Residual[0], (int)t->Residual[1]);
    }
#endif
#ifdef AV1_BLKDBG
    {
        static int dq_on = -1, dq_frame = -1;
        if (dq_on < 0) {
            const char *e = getenv("AV1_BLKDBG");
            dq_on = (e && *e) ? 1 : 0;
            dq_frame = e ? atoi(e) : 0;
        }
        if (dq_on && d->frame_counter == dq_frame) {
            int tw = av1_tx_width[txSz] < 32 ? av1_tx_width[txSz] : 32;
            int th = av1_tx_height[txSz] < 32 ? av1_tx_height[txSz] : 32;
            fprintf(stderr, "BLKQ o%d p%d %d %d txSz=%d ptt=%d dcq=%d acq=%d\n",
                    d->obu_seq, plane,
                    x, y, txSz, t->PlaneTxType, dcq, acq);
            fprintf(stderr, "BLKC");
            for (int i = 0; i < th * tw; i++)
                fprintf(stderr, " %d", t->Dequant[i]);
            fprintf(stderr, "\n");
        }
    }
#endif
#ifdef AV1_PRED_DUMP
    if (plane == 0 && getenv("AV1_DBG_RESID") &&
        d->frame_counter == atoi(getenv("AV1_DBG_RESID"))) {
        static int dumped = 0;
        static int dump_fr = -1;
        int lim = atoi(getenv("AV1_DBG_RESID_LIM") ?: "40");
        if (dump_fr != d->frame_counter) { dumped = 0; dump_fr = d->frame_counter; }
        if (dumped < lim) {
            dumped++;
            int nz = 0, sum = 0, mx = 0;
            for (int i = 0; i < th * tw; i++)
                if (t->Quant[i]) { nz++; sum += t->Quant[i]; if (abs(t->Quant[i]) > mx) mx = abs(t->Quant[i]); }
            int rnz = 0, rmx = 0, rsum = 0;
            for (int i = 0; i < h * w; i++)
                if (t->Residual[i]) { rnz++; rsum += t->Residual[i]; if (abs(t->Residual[i]) > rmx) rmx = abs(t->Residual[i]); }
            /* prediction stats: what does d->cur hold BEFORE residual add? */
            {
                const uint8_t *base_ = d->cur[0];
                int stride_ = d->y_stride;
                int pmin = 255, pmax = 0; long psum = 0; int pvar = 0;
                for (int i = 0; i < h; i++) {
                    const uint8_t *rp = base_ + (size_t)(y + i) * stride_ + x;
                    for (int j = 0; j < w; j++) {
                        int v = rp[j];
                        if (v < pmin) pmin = v;
                        if (v > pmax) pmax = v;
                        psum += v;
                    }
                }
                pvar = (int)(psum / (w * h));
                fprintf(stderr,
                        "PRED blk(%d,%d) w=%d h=%d pred min/max/mean=%d/%d/%d"
                        " | RESID txSz=%d txType=%d qidx=%d nzq=%d maxq=%d sumq=%d"
                        " | resid nz=%d max=%d sum=%d\n",
                        y, x, w, h, pmin, pmax, pvar,
                        txSz, t->PlaneTxType, qindex, nz, mx, sum, rnz, rmx, rsum);
            }
        }
    }
    /* scan ALL blocks for non-flat prediction on the chosen frame */
    if (plane == 0 && getenv("AV1_DBG_ZERO") &&
        d->frame_counter == atoi(getenv("AV1_DBG_ZERO"))) {
        const char *ose = getenv("AV1_DBG_ZERO_OBUSEQ");
        if (!ose || d->obu_seq == atoi(ose)) {
        const uint8_t *base_ = d->cur[0];
        int stride_ = d->y_stride;
        int pmin = 255, pmax = 0; long psum = 0;
        for (int i = 0; i < h; i++) {
            const uint8_t *rp = base_ + (size_t)(y + i) * stride_ + x;
            for (int j = 0; j < w; j++) {
                int v = rp[j];
                if (v < pmin) pmin = v;
                if (v > pmax) pmax = v;
                psum += v;
            }
        }
        if (pmin != 16 || pmax != 16)
            fprintf(stderr,
                    "ZPRED f%d.%d blk(y=%d,x=%d) w=%d h=%d pred=%d/%d/%ld "
                    "txSz=%d txType=%d\n",
                    d->frame_counter, d->obu_seq, y, x, w, h, pmin, pmax,
                    psum / (w * h), txSz, t->PlaneTxType);
        }
    }
#endif
#ifdef AV1_BLOCK_STATS
    {
        extern int av1_dump_tx_blocks;
        if (av1_dump_tx_blocks && plane == 0 && y == 0 && x == 192) {
            fprintf(stderr, "RESID32:");
            for (int i = 0; i < 32; i++)
                for (int j = 0; j < 32; j += 8)
                    fprintf(stderr, " %d", t->Residual[i * w + j]);
            fprintf(stderr, "\nDEQ32:");
            for (int i = 0; i < 2; i++)
                for (int j = 0; j < 32; j++)
                    fprintf(stderr, " %d", t->Dequant[i * tw + j]);
            fprintf(stderr, "\n");
        }
    }
#endif

#ifdef AV1_BLOCK_STATS
    {
        extern int av1_dump_tx_blocks;
        if (av1_dump_tx_blocks)
            fprintf(stderr, "TXB %d %d %d %d %d %d\n", x, y,
                    txSz, t->PlaneTxType, (int)t->Lossless, plane);
        if (av1_dump_tx_blocks && plane == 0 && y < 32 && x >= 192 && x < 224) {
            int tw2 = av1_tx_width[txSz], th2 = av1_tx_height[txSz];
            fprintf(stderr, "QUANT %d %d sz%d type%d:", x, y, txSz, t->PlaneTxType);
            for (int i = 0; i < tw2 * th2; i++)
                fprintf(stderr, " %d", t->Quant[i]);
            fprintf(stderr, "\n");
            if (t->PaletteSizeY) {
                int bw2 = 4 * av1_num_4x4_wide[t->MiSize];
                int bh2 = 4 * av1_num_4x4_high[t->MiSize];
                fprintf(stderr, "PALMAP %dx%d:", bw2, bh2);
                for (int i = 0; i < bh2; i++)
                    for (int j = 0; j < bw2; j++)
                        fprintf(stderr, " %d", t->ColorMapY[i][j]);
                fprintf(stderr, "\n");
            }
        }
    }
#endif

    int stride = plane == 0 ? d->y_stride : d->c_stride;
    uint8_t *base = plane == 0 ? d->cur[0] : d->cur[plane];
    {
        /* cleanup: thread-local probe (tile workers race the old
         * shared cache; same value stored by every writer, but TLS
         * removes the race class entirely) */
        static _Thread_local int po = -1;
        if (po < 0) po = getenv("BRAN_PRED_ONLY") ? 1 : 0;
        if (po) return;   /* pred-only: leave prediction untouched */
    }
#ifdef AV1_BLOCK_STATS
    if (plane == 0 && x == 0 && y == 0 && d->frame_counter == 2 &&
        d->obu_seq == 1) {
        fprintf(stderr, "PRE-ADD cur[0,0]=%d cur[0,1]=%d res0=%d res1=%d "
                "stride=%d flipUD=%d flipLR=%d\n", base[0], base[1],
                (int)t->Residual[0], (int)t->Residual[1], stride, flipUD,
                flipLR);
    }
#endif
#ifdef AV1_PRED_DUMP
    if (getenv("AV1_DBG_TU2")) {
        /* env-windowed (round 12 forensics): AV1_DBG_TU2_X/Y/W/H bound
         * the dump (native coords); unset = the old top-left window. */
        static _Thread_local int wx0 = -1, wy0 = -1, ww = 640, wh = 128;
        if (wx0 < 0) {
            const char *e;
            wx0 = 0; wy0 = 0;
            if ((e = getenv("AV1_DBG_TU2_X"))) wx0 = atoi(e);
            if ((e = getenv("AV1_DBG_TU2_Y"))) wy0 = atoi(e);
            if ((e = getenv("AV1_DBG_TU2_W"))) ww = atoi(e);
            if ((e = getenv("AV1_DBG_TU2_H"))) wh = atoi(e);
        }
        if (plane == 0 && x >= wx0 && y >= wy0 && x < wx0 + ww &&
            y < wy0 + wh) {
        fprintf(stderr, "TU2 %s x=%d y=%d %dx%d ptt=%d q0=%d d0=%d d1=%d r0=%d c0=%d\n",
                t->rlog ? "TASK" : "INLINE", x, y, w, h, t->PlaneTxType,
                (int)t->Quant[0], (int)t->Dequant[0], (int)t->Dequant[1],
                (int)t->Residual[0], (int)d->cur[0][(size_t)y * d->y_stride + x]);
        unsigned long long _hd = 1469598103934665603ULL;
        unsigned long long _hr = 1469598103934665603ULL;
        for (int _i = 0; _i < w * h; _i++) {
            _hd ^= (unsigned)t->Dequant[_i]; _hd *= 1099511628211ULL;
            _hr ^= (unsigned)t->Residual[_i]; _hr *= 1099511628211ULL;
        }
        fprintf(stderr, " dqh=%016llx rh=%016llx\n", _hd, _hr);
        }
    }
#endif
#ifdef AV1_PRED_DUMP
    {   /* round-12 quiet TU collector: in-memory per-TU hashes, dumped
         * once at destroy (no hot-path I/O -- the fprintf forensics
         * perturbed the very scheduling under investigation). Env:
         * AV1_QUIET_TULOG (1 = collect luma TUs of frame 1). */
        static int qt_on = -1;
        if (qt_on < 0) qt_on = getenv("AV1_QUIET_TULOG") ? 1 : 0;
        if (qt_on && plane == 0 && d->frame_counter == 1) {
            extern void av1_qt_log(int x, int y, int w, int h,
                                   unsigned long long rh,
                                   unsigned long long ph);
            unsigned long long ph = 1469598103934665603ULL;
            const int16_t *pb2 = av1_pred_buf();
            for (int i = 0; i < w * h; i++) {
                ph ^= (unsigned)(int16_t)pb2[i]; ph *= 1099511628211ULL;
            }
            unsigned long long rh2 = 1469598103934665603ULL;
            for (int i = 0; i < w * h; i++) {
                rh2 ^= (unsigned)t->Residual[i];
                rh2 *= 1099511628211ULL;
            }
            av1_qt_log(x, y, w, h, rh2, ph);
        }
    }
#endif
    AV1_PROF_ENTER(AV1_PROF_ADD);
    if (av1_pfit(d, plane)) {
        /* DFD fold-add: the TU's full-res residual folds 2x2 (with
         * ROUND-HALF-TO-EVEN rounding) into the half-res plane. TX
         * grids are >=4-aligned in both axes, so every 2x2 fold group
         * lies inside this TU. The fold is exact linear math
         * (fold(a+b) == fold(a)+fold(b)), so flipUD/flipLR only mirror
         * WHICH half-cell a residual group lands in -- the folded value
         * is the same sum either way.
         *
         * THE ROUNDING (the v1.0.6 bleed round): the old (+2)>>2
         * round-half-up carries a +0.125 MEAN DC bias per fold op on
         * mod-4-uniform residual sums -- and the DFD lane CHAINS the
         * bias: through the intra edge chain within every keyframe
         * (+0.11 per causal block-row: the measured keyframe U error
         * climbed 0 -> +15 top-to-bottom) and through the reference
         * frames across the GOP (+0.03/frame: the simulated +0.125/op
         * drift on sparse inter residuals). The accumulated wash --
         * measured +12.5 U / +6.5 V DC bias with the chroma GAIN
         * contracted to 0.75-0.93 -- is the field's "color bleeding
         * with 4K on a 1080p monitor". Round-half-to-even breaks the
         * tie toward the even quotient, making the per-op bias ZERO
         * (simulated 200-generation drift: +5.97 -> -0.13) and keeping
         * every deterministic bit-exactness contract: the AVX2 twin
         * below mirrors the adjustment exactly, so BRAN_NO_AVX2FOLD
         * hash A/B still holds; the native lane never enters this
         * branch (fit_sh == 0).
         * DFD SPEED ROUND: the no-flip case runs the AVX2 twin
         * (16 int32 per iteration, bit-exact by construction -- the
         * gates hash-compare against BRAN_NO_AVX2FOLD=1); flips keep
         * the scalar loop (the mirror-charged destination cannot be
         * vectorized without per-group reversal). */
        int hw = w >> 1, hh = h >> 1;
        int xh = x >> 1, yh = y >> 1;
        /* DFD v8 (the twelfth round -- THE REAL DISPLAYFIT): INTRA
         * TUs fold the CLIPPED NATIVE RECON, not fold(pred)+fold(res).
         * The twelfth-round forensics (frame 0, zero references,
         * edges 0/36570 mismatches + residuals 0/502 hash
         * mismatches vs the native pre-LF reference) isolated the
         * folded lane's whole luma deviation to the FOLD
         * COMPOSITION: the old path stored fold(pred) then added
         * fold(res), but the native lane clips PER SAMPLE before
         * its emit fold -- and clip and fold do NOT commute when
         * the residual swings within a 2x2 quad (sharp-edge quads:
         * fold collapses a +/-100 swing to ~0 while the native
         * clip-then-fold keeps the extremes; measured seeds -11..-27
         * at the keyframe's detailed regions, ~18 MAD plane wash).
         * That luma wash is exactly what the CHROMA CfL walk reads
         * (av1_predict_chroma_from_luma's co-site identity: the fit
         * sample IS the CfL luma input), injecting the error the
         * chroma reference chain compounds into the deep-GOP drift
         * (slope +0.134, U 2.67->11.16) the eleventh round gated.
         * THE FIX: for !is_inter TUs pred_buf still holds the
         * NATIVE-dims prediction (every intra kernel clips its
         * output to [0,255]; predict_palette fills the same buffer
         * with its uint8 colors; the RT path predicts and
         * reconstructs in the same loop iteration), so the exact
         * native recon per sample is
         *    clip8(pred_buf[dY][dX] +
         *          Residual[flipUD? h-1-dY : dY][flipLR? w-1-dX : dX])
         * (the same mapping nec_write_recon uses for the exact-edge
         * shadows); folding THE CLIPPED SAMPLES with the emit fold's
         * round-half-even kernel makes the fit cell BYTE-IDENTICAL
         * to fold(native recon) -- the v4 lane's own emit value --
         * for every intra/palette TU, so the CfL input at intra-luma
         * footprints is exact BY CONSTRUCTION and the keyframe
         * chroma chain cannot drift. Skip/eob-0 TUs never reach
         * reconstruct: their fold-store(pred) is already exact
         * (pred in [0,255]; fold of in-range values is in-range).
         * INTER TUs keep the old fold-add (the folded-MC
         * approximation tier -- achromatic, and the accepted
         * DisplayFit work reduction). */
        if (d->fit_sh && d->dfd_v10 && plane == 0 && t->is_inter) {
            /* DFD v10 (the fifteenth round): the inter LUMA recon is
             * nec_write_recon's EXACT fold (the native scratch + this
             * Residual, clipped per sample, boxed and folded once
             * with the ec_qres residue). The fold-add below must NOT
             * run: it would decompose the fold (fold(pred) +
             * fold(res) != fold(pred+res) under the half-to-even
             * tie) on top of the pred tail's provisional value.
             * Coverage-guarded exactly like nec's own branch: a TU
             * outside the live pred (the defensive fallback) keeps
             * the legacy fold-add path. */
            int bx2, by2, bw2, bh2;
            const uint8_t *sp2 =
                av1_inter_v3_pred(plane, &bx2, &by2, &bw2, &bh2);
            if (sp2 && x >= bx2 && y >= by2 && x + w <= bx2 + bw2 &&
                y + h <= by2 + bh2) {
                nec_write_recon(t, plane, x, y, w, h, flipUD, flipLR);
                AV1_PROF_LEAVE();
                return;
            }
        }
        {
            static _Thread_local int no_exactfold = -1;
            if (no_exactfold < 0)
                no_exactfold = getenv("BRAN_NO_EXACTFOLD") ? 1 : 0;
            if (!no_exactfold && !t->is_inter) {
            const int16_t *pb = av1_pred_buf();
            const int32_t *res = t->Residual;
            /* DFD v9: the residue row base -- same fit coords the
             * value store uses (see the ec_qres field block); the
             * exact fold's quad sum s IS the native CfL walk's box
             * sum, so delta = s - 4*v makes the co-site walk's L
             * bit-identical to the native lane's. */
            int8_t *rqp = (plane == 0 && d->ec_qres)
                ? d->ec_qres + (size_t)yh * d->ec_qres_stride + xh
                : NULL;
            int fold_pb_vec = !flipUD && !flipLR
                && hw >= 4 && fold_have_avx2();
            for (int i = 0; i < hh; i++) {
                uint8_t *rowp = base + (size_t)(yh + i) * stride + xh;
                int8_t *rq2 = rqp
                    ? rqp + (size_t)i * d->ec_qres_stride : NULL;
                const int16_t *p0 = pb + (size_t)(2 * i) * w;
                const int16_t *p1 = p0 + w;
                const int32_t *r0 =
                    res + (size_t)(flipUD ? (h - 1 - 2 * i) : 2 * i) * w;
                const int32_t *r1 =
                    res + (size_t)(flipUD ? (h - 2 - 2 * i) : 2 * i + 1) * w;
                if (fold_pb_vec) {
                    nec_fold_pb_avx2(rowp, p0, p1, r0, r1, hw, rq2);
                    continue;
                }
                for (int j = 0; j < hw; j++) {
                    int dX0 = 2 * j, dX1 = 2 * j + 1;
                    int c0 = flipLR ? (w - 1 - dX0) : dX0;
                    int c1 = flipLR ? (w - 1 - dX1) : dX1;
                    int a = p0[dX0] + r0[c0];
                    int b = p0[dX1] + r0[c1];
                    int c = p1[dX0] + r1[c0];
                    int e = p1[dX1] + r1[c1];
                    a = a < 0 ? 0 : (a > 255 ? 255 : a);
                    b = b < 0 ? 0 : (b > 255 ? 255 : b);
                    c = c < 0 ? 0 : (c > 255 ? 255 : c);
                    e = e < 0 ? 0 : (e > 255 ? 255 : e);
                    int s = a + b + c + e;
                    int v = (s + 2) >> 2;
                    if ((s & 3) == 2 && (v & 1)) v--;   /* half-to-even */
                    rowp[j] = (uint8_t)v;
                    if (rq2) rq2[j] = (int8_t)(s - 4 * v);
                }
            }
            nec_write_recon(t, plane, x, y, w, h, flipUD, flipLR);
            AV1_PROF_LEAVE();
            return;
            }
        }
#if defined(__SSE2__) && (defined(__x86_64__) || defined(__i386__))
        if (!flipUD && !flipLR && hw >= 8 && fold_have_avx2()) {
            recon_fold_add_avx2(
                base + (size_t)yh * stride + xh, stride,
                &t->Residual[0], w, h);
            nec_write_recon(t, plane, x, y, w, h, flipUD, flipLR);
            AV1_PROF_LEAVE();
            return;
        }
#endif
        for (int i = 0; i < hh; i++) {
            const int32_t *r0 = &t->Residual[(size_t)(2 * i) * w];
            const int32_t *r1 = &t->Residual[(size_t)(2 * i + 1) * w];
            int fi = flipUD ? (hh - 1 - i) : i;
            uint8_t *rowp = base + (size_t)(yh + fi) * stride + xh;
            for (int j = 0; j < hw; j++) {
                int s = r0[2 * j] + r0[2 * j + 1]
                      + r1[2 * j] + r1[2 * j + 1];
                int v = (s + 2) >> 2;
                if ((s & 3) == 2 && (v & 1)) v--;   /* half-to-even */
                int fj = flipLR ? (hw - 1 - j) : j;
                int ov = rowp[fj] + v;
                rowp[fj] = (uint8_t)av1_clip_pix8(ov);
            }
        }
        nec_write_recon(t, plane, x, y, w, h, flipUD, flipLR);
        AV1_PROF_LEAVE();
        return;
    }
    /* DFD v6 note: the chroma planes reach this point (the native
     * add below) -- av1_pfit(d,plane)==0 for chroma under v6, so the
     * native residual add runs at the CODED chroma geometry exactly
     * as the native lane. */
    if (!flipUD && !flipLR) {
        /* common case: no flips -- straight rows. SSE2: the per-pixel
         * clip_pix8(dst + res) is 16-bit add + unsigned saturation
         * (packus_epi16). At 8-bit depth |res| < 2^15 and dst <= 255,
         * so the int16 add cannot overflow; packus reproduces
         * clip_pix8 exactly (both saturate to [0,255]). AVX2 twin: 8
         * pixels/iter with the identical per-pixel instruction
         * semantics (see recon_add_tu_avx2). */
#if defined(__SSE2__) && (defined(__x86_64__) || defined(__i386__))
        if (recon_have_avx2()) {
            recon_add_tu_avx2(base + (size_t)y * stride + x, stride,
                              t->Residual, w, h);
        } else
        for (int i = 0; i < h; i++) {
            uint8_t *rowp = base + (size_t)(y + i) * stride + x;
            const int32_t *res = &t->Residual[(size_t)i * w];
            int j = 0;
            for (; j + 4 <= w; j += 4) {
                __m128i r = _mm_loadu_si128((const __m128i *)(res + j));
                /* narrow 4x int32 -> 4x int16 (signed saturation, same
                 * as the scalar clip range; low 4 lanes are the values) */
                __m128i r16 = _mm_packs_epi32(r, r);
                __m128i d16 = _mm_unpacklo_epi8(
                    _mm_cvtsi32_si128(ld4(rowp + j)), _mm_setzero_si128());
                __m128i s16 = _mm_add_epi16(d16, r16);
                __m128i pk = _mm_packus_epi16(s16, s16);
                st4(rowp + j, _mm_cvtsi128_si32(pk));
            }
            for (; j < w; j++) {
                int v = rowp[j] + res[j];
                rowp[j] = (uint8_t)av1_clip_pix8(v);
            }
        }
#else
        for (int i = 0; i < h; i++) {
            uint8_t *rowp = base + (size_t)(y + i) * stride + x;
            const int32_t *res = &t->Residual[(size_t)i * w];
            for (int j = 0; j < w; j++) {
                int v = rowp[j] + res[j];
                rowp[j] = (uint8_t)av1_clip_pix8(v);
            }
        }
#endif
#ifdef AV1_BLOCK_STATS
        if (plane == 0 && x == 0 && y == 0 && d->frame_counter == 2 &&
            d->obu_seq == 1) {
            fprintf(stderr, "POST-ADD cur[0,0]=%d cur[0,1]=%d\n", base[0],
                    base[1]);
        }
#endif
    } else {
        for (int i = 0; i < h; i++) {
            int yy = flipUD ? (h - i - 1) : i;
            uint8_t *rowp = base + (size_t)(y + yy) * stride + x;
            for (int j = 0; j < w; j++) {
                int xx = flipLR ? (w - j - 1) : j;
                int v = rowp[xx] + t->Residual[i * w + j];
                rowp[xx] = (uint8_t)av1_clip_pix8(v);
            }
        }
    }
    AV1_PROF_LEAVE();
}

/* AVX2 capability probe for the DFD fold-add (twin-gated):
 * BRAN_NO_AVX2FOLD=1 forces the scalar fold on AVX2-capable boxes
 * (the A/B twin the gates hash-compare). */
static int fold_have_avx2(void) {
    static _Thread_local int cached = -1;
    if (cached < 0) {
        cached = __builtin_cpu_supports("avx2") ? 1 : 0;
        if (cached && getenv && getenv("BRAN_NO_AVX2FOLD")) cached = 0;
    }
    return cached;
}

/* DFD SPEED ROUND -- the AVX2 twin of the 2x2 residual fold-add.
 * 4 fold groups per iteration (8 int32 per source row pair). The
 * per-group op sequence is the scalar fold's EXACTLY:
 *   s = r0[2j] + r0[2j+1] + r1[2j] + r1[2j+1]
 *   v = (s + 2) >> 2; if ((s&3)==2 && (v&1)) v--   (half-to-even)
 *   out = clip_pix8(rowp[j] + v)
 * (the half-to-even tie adjustment kills the chained +0.125/op DC
 * bias -- the v1.0.6 bleed round; see the scalar fold's note. The
 * tie/odd tests below are the two's-complement EXACT of the scalar
 * bit tests, so negative residual sums round identically.)
 * Lane choreography (a = r0[2j..2j+7] = 4 interleaved groups, c the
 * r1 twin):
 *   t = hadd_epi32(a, c)   ->  low128 [r0g0, r0g1, r1g0, r1g1],
 *                              high128 [r0g2, r0g3, r1g2, r1g3]
 *   perm_cross (0,2,1,3|4,6,5,7) -> [r0g0, r1g0, r0g1, r1g1|...]
 *   hadd with itself       -> low [g0sum, g1sum, d, d],
 *                             high [g2sum, g3sum, d, d]
 *   perm_pack (0,1,4,5|.)  -> lanes 0..3 = the 4 group sums s
 *   q = srai_epi32(s + 2, 2), then the half-to-even adjustment:
 *   tie = (s&3)==2, odd = q&1, q -= tie&odd; packs_epi32 (int16
 *   signed saturation: |fold| < 2^15 by the dequant clip bound),
 *   cvtepu8_epi16 (dest) + add_epi16 (same documented wraparound
 *   semantics as the native add twin), packus_epi16 (== clip_pix8),
 *   store 4 bytes. Bit-exact with the scalar fold for every input --
 *   the gates hash-compare the two lanes frame by frame
 *   (BRAN_NO_AVX2FOLD). */
__attribute__((target("avx2")))
static void recon_fold_add_avx2(uint8_t *rowp, int stride,
                                const int32_t *res, int w, int h) {
    int hw = w >> 1, hh = h >> 1;
    for (int i = 0; i < hh; i++, res += 2 * w, rowp += stride) {
        const int32_t *r0 = res, *r1 = res + w;
        int j = 0;
        static const int perm_cross[8] = { 0, 2, 1, 3, 4, 6, 5, 7 };
        static const int perm_pack[8] = { 0, 1, 4, 5, 0, 1, 4, 5 };
        const __m256i pcross = _mm256_loadu_si256(
            (const __m256i *)perm_cross);
        const __m256i ppack = _mm256_loadu_si256(
            (const __m256i *)perm_pack);
        for (; j + 4 <= hw; j += 4) {
            __m256i a = _mm256_loadu_si256((const __m256i *)(r0 + 2 * j));
            __m256i c = _mm256_loadu_si256((const __m256i *)(r1 + 2 * j));
            __m256i t = _mm256_hadd_epi32(a, c);
            __m256i tc = _mm256_permutevar8x32_epi32(t, pcross);
            __m256i s = _mm256_hadd_epi32(tc, tc);
            __m256i g = _mm256_permutevar8x32_epi32(s, ppack);
            __m256i q = _mm256_srai_epi32(
                _mm256_add_epi32(g, _mm256_set1_epi32(2)), 2);
            __m256i tie = _mm256_cmpeq_epi32(
                _mm256_and_si256(g, _mm256_set1_epi32(3)),
                _mm256_set1_epi32(2));
            __m256i adj = _mm256_and_si256(
                tie, _mm256_and_si256(q, _mm256_set1_epi32(1)));
            q = _mm256_sub_epi32(q, adj);
            __m256i f16 = _mm256_packs_epi32(q, q);
            f16 = _mm256_permute4x64_epi64(f16, 0xD8);
            __m256i d16 = _mm256_cvtepu8_epi16(
                _mm_cvtsi32_si128(ld4(rowp + j)));
            __m256i o16 = _mm256_add_epi16(d16, f16);
            __m256i pk = _mm256_packus_epi16(o16, o16);
            st4(rowp + j, _mm_cvtsi128_si32(
                    _mm256_castsi256_si128(pk)));
        }
        for (; j < hw; j++) {
            int s = r0[2 * j] + r0[2 * j + 1] + r1[2 * j] + r1[2 * j + 1];
            int v = (s + 2) >> 2;
            if ((s & 3) == 2 && (v & 1)) v--;   /* half-to-even */
            int ov = rowp[j] + v;
            rowp[j] = (uint8_t)av1_clip_pix8(ov);
        }
    }
}

/* ------------------------------------------------------------------ */
/* Palette prediction (7.11.4)                                         */
/* ------------------------------------------------------------------ */
static void predict_palette(av1_tile_t *t, int plane, int startX, int startY,
                            int x, int y, int txSz) {
    av1dec_t *d = t->d;
#ifdef AV1_BLOCK_STATS
    if (plane == 0 && getenv("AV1_PALPOS")) {
        static int pp_fc = -1;
        if (pp_fc < 0) pp_fc = atoi(getenv("AV1_PALPOS"));
        if (d->frame_counter == pp_fc)
            fprintf(stderr, "PALPOS xy=(%d,%d) tx=%dx%d nY=%d\n", startX,
                    startY, 4 * av1_tx_width[txSz] >> 0, 0, t->PaletteSizeY),
            fprintf(stderr, "PALPOS xy=(%d,%d) wh=%dx%d nY=%d\n", startX,
                    startY, av1_tx_width[txSz], av1_tx_height[txSz],
                    t->PaletteSizeY);
    }
#endif
    int stride = plane == 0 ? d->y_stride : d->c_stride;
    uint8_t *base = plane == 0 ? d->cur[0] : d->cur[plane];
    uint8_t (*map)[64] = plane == 0 ? t->ColorMapY : t->ColorMapUV;
    const int *colors = plane == 1 ? t->palette_colors_u :
                        plane == 2 ? t->palette_colors_v : t->palette_colors_y;
    int subX = plane ? d->seq.subsampling_x : 0;
    int subY = plane ? d->seq.subsampling_y : 0;
    (void)subX; (void)subY;
    /* Spec 7.11.4: CurrFrame[plane][startY+i][startX+j] =
     * palette[ map[ y*4 + i ][ x*4 + j ] ] -- x,y are the transform
     * block position in 4x4 units relative to the block top-left.
     * DFD: the map traversal stays full-res (symbol domain); the
     * writes land on the half-res grid -- every even source pixel
     * writes its half-pixel (runs duplicate harmlessly, boundaries
     * resolve to the even sample). */
    int w = av1_tx_width[txSz], h = av1_tx_height[txSz];
    /* round-12: per-plane fold -- the v6/v7 CHROMA runs at its CODED
     * (native) geometry; keying this on the lane's fit_sh sent the
     * chroma palette prediction through the half-res writes (both
     * the position and the values wrong for a native chroma plane).
     * Luma (the plane that folds) keeps the folded palette store. */
    int sh = av1_pfit(d, plane);
    int startXh = startX >> sh, startYh = startY >> sh;
    if (!sh) {
        for (int i = 0; i < h; i++) {
            uint8_t *rp = base + (size_t)(startY + i) * stride + startX;
            for (int j = 0; j < w; j++) {
                rp[j] = (uint8_t)colors[map[y * 4 + i][x * 4 + j]];
            }
        }
    } else {
        /* DFD v8 (the twelfth round): fold the palette prediction's
         * 2x2 quads (round-half-even), not the even-sample
         * replicate. The replicate deviated from fold(native
         * palette pred) by half the odd-even palette color delta
         * wherever a palette edge crosses a quad (the same class of
         * fit-luma wash the exact intra fold kills -- palette
         * colors are uint8/in-range, so the quad average IS the
         * exact fold). The pred_buf fill below (the exact-edge
         * cache's native view) is unchanged; palette TUs WITH a
         * residual are overwritten by reconstruct's exact intra
         * fold (clip per native sample, then fold). */
        for (int i = 0; i < h; i += 2) {
            uint8_t *rp =
                base + (size_t)(startYh + (i >> 1)) * stride + startXh;
            int8_t *rq2 = (plane == 0 && d->ec_qres)
                ? d->ec_qres
                      + (size_t)(startYh + (i >> 1)) * d->ec_qres_stride
                      + startXh
                : NULL;
            for (int j = 0; j < w; j += 2) {
                int s = colors[map[y * 4 + i][x * 4 + j]] +
                        colors[map[y * 4 + i][x * 4 + j + 1]] +
                        colors[map[y * 4 + i + 1][x * 4 + j]] +
                        colors[map[y * 4 + i + 1][x * 4 + j + 1]];
                int v = (s + 2) >> 2;
                if ((s & 3) == 2 && (v & 1)) v--;   /* half-to-even */
                rp[j >> 1] = (uint8_t)v;
                /* DFD v9: the palette quads' residue (skip palette
                 * TUs stop here; a residual routes through
                 * reconstruct's exact fold, which overwrites it). */
                if (rq2) rq2[j >> 1] = (int8_t)(s - 4 * v);
            }
        }
        /* exact-edge cache: the palette pred at native dims. The
         * palette path bypasses av1_predict_intra's pred_buf, so
         * fill it here (nec_write_recon reads pred_buf for the
         * recon strips; the values match the map exactly), then
         * record the pred-only boundary strips for skip/eob-0 TUs. */
        {
            int16_t *pb = av1_pred_buf();
            for (int i = 0; i < h; i++)
                for (int j = 0; j < w; j++)
                    pb[(size_t)i * w + j] =
                        (int16_t)colors[map[y * 4 + i][x * 4 + j]];
            av1_pred_ec_strips(t, plane, startX, startY, w, h);
        }
    }
}

/* ------------------------------------------------------------------ */
/* Transform block / tree / residual                                   */
/* ------------------------------------------------------------------ */
static int get_plane_residual_size(av1dec_t *d, int subsize, int plane) {
    int subx = plane > 0 ? d->seq.subsampling_x : 0;
    int suby = plane > 0 ? d->seq.subsampling_y : 0;
    return av1_subsampled_size[subsize][subx][suby];
}

static int get_tx_size_uv(av1_tile_t *t, int plane, int txSz) {
    if (plane == 0) return txSz;
    av1dec_t *d = t->d;
    int uvTx = av1_max_tx_size_rect[
        get_plane_residual_size(d, t->MiSize, plane)];
    if (av1_tx_width[uvTx] == 64 || av1_tx_height[uvTx] == 64) {
        if (av1_tx_width[uvTx] == 16) return AV1_TX_16X32;
        if (av1_tx_height[uvTx] == 16) return AV1_TX_32X16;
        return AV1_TX_32X32;
    }
    return uvTx;
}

/* per-thread: staged intra context for av1_predict_intra (tile-parallel
 * decoding gives each worker thread its own copy) */
static _Thread_local av1_intra_ctx_t g_ictx;

/* task-split logging (definitions + proofs after residual()) */
struct rt_tile_s;
typedef struct recon_task_s recon_task_t;
static int rt_enabled(void);
static recon_task_t *rt_task_begin(av1_tile_t *t);
static void rt_task_end(av1_tile_t *t, recon_task_t *rt);
static void rt_log_tu(av1_tile_t *t, int plane, int startX, int startY,
                      int x, int y, int txSz, int pal, int eob, int skip);

static void transform_block(av1_tile_t *t, int plane, int baseX, int baseY,
                            int txSz, int x, int y) {
    av1dec_t *d = t->d;
    av1_mi_grid_t *g = &d->mi;
    int startX = baseX + 4 * x;
    int startY = baseY + 4 * y;
#ifdef AV1_TRACE_LABELS
    { extern int av1_dbg_coeffctx;
      if (av1_dbg_coeffctx && plane == 0 && startX >= 16 && startX < 32)
          fprintf(stderr, "TXBLK %d %d palY=%d isinter=%d\n", startX, startY,
                  t->PaletteSizeY, t->is_inter); }
#endif
    int subX = (plane > 0) ? d->seq.subsampling_x : 0;
    int subY = (plane > 0) ? d->seq.subsampling_y : 0;
    int row = (startY << subY) >> AV1_MI_SIZE_LOG2;
    int col = (startX << subX) >> AV1_MI_SIZE_LOG2;
    int sbMask = d->seq.use_128x128_superblock ? 31 : 15;
    int subBlockMiRow = row & sbMask;
    int subBlockMiCol = col & sbMask;
    int stepX = av1_tx_width[txSz] >> AV1_MI_SIZE_LOG2;
    int stepY = av1_tx_height[txSz] >> AV1_MI_SIZE_LOG2;
    int maxX = (d->mi.mi_cols * AV1_MI_SIZE) >> subX;
    int maxY = (d->mi.mi_rows * AV1_MI_SIZE) >> subY;
    if (startX >= maxX || startY >= maxY) return;
#ifdef AV1_PRED_DUMP
    if (getenv("RT_TBTRACE") && startX >= 1370 && startX < 1380 &&
        startY >= 90 && startY < 100)
        fprintf(stderr, "TBTRACE x=%d y=%d rlog=%d is_inter=%d plane=%d "
                "txSz=%d\n", startX, startY, t->rlog != 0, t->is_inter,
                plane, txSz);
#endif

    /* task mode: the prediction half below is LOGGED for the recon
     * replay (compute_prediction runs on the worker; per-TU palette /
     * intra / CFL prediction replays from the TU record). Everything
     * else in this function (read_tx_type, coeffs, the grid/BD fills)
     * still runs here on the entropy thread. */
    int rt_pal = 0;
    if (t->rlog) {
        rt_pal = !t->is_inter &&
                 ((plane == 0 && t->PaletteSizeY) ||
                  (plane != 0 && t->PaletteSizeUV));
        /* skip blocks never enter the coeffs section below, so their
         * per-TU intra/palette prediction would otherwise never be
         * replayed. Log the TU with eob=0 + the skip flag (inline
         * skip TUs fill NO lftxsizes/BlockDecoded bits -- the replay
         * mirrors that via tu->skip). Inter skip blocks need nothing
         * (their prediction is compute_prediction, already
         * task-level). */
        if (t->skip && (!t->is_inter || rt_pal))
            rt_log_tu(t, plane, startX, startY, x, y, txSz, rt_pal, 0, 1);
    }

    if (!t->is_inter && !t->rlog) {
        if ((plane == 0 && t->PaletteSizeY) ||
            (plane != 0 && t->PaletteSizeUV)) {
            predict_palette(t, plane, startX, startY, x, y, txSz);
#ifdef AV1_TRACE_LABELS
            { extern int av1_dbg_coeffctx;
              if (av1_dbg_coeffctx && plane == 0 && startX >= 16 && startX < 32) {
                int s2 = d->y_stride;
                fprintf(stderr, "PALPRED16_8 (after palette, before residual):\n");
                for (int i = 0; i < 8; i++) {
                    for (int j = 0; j < 8; j++)
                        fprintf(stderr, "%d ",
                                d->cur[0][(size_t)(startY+i)*s2 + startX+j]);
                    fprintf(stderr, "\n");
                }
                fprintf(stderr, "MAP rows 8..15 cols 0..7:\n");
                for (int i = 8; i < 16; i++) {
                    for (int j = 0; j < 8; j++)
                        fprintf(stderr, "%d ", t->ColorMapY[i][j]);
                    fprintf(stderr, "\n");
                }
                fprintf(stderr, "PALCOLORS:");
                for (int i = 0; i < t->PaletteSizeY; i++)
                    fprintf(stderr, " %d", t->palette_colors_y[i]);
                fprintf(stderr, "\n");
              }
            }
#endif
#ifdef AV1_BLOCK_STATS
            if (plane == 0 && startX == 0 && startY == 0) {
                extern int av1_dump_tx_blocks;
                if (av1_dump_tx_blocks) {
                    int s2 = d->y_stride;
                    fprintf(stderr, "AFTER_PALPRED:");
                    for (int i = 0; i < 8; i++)
                        for (int j = 0; j < 8; j++)
                            fprintf(stderr, " %d",
                                    d->cur[0][(size_t)i * s2 + j]);
                    fprintf(stderr, "\n");
                }
            }
#endif
        } else if (!t->rlog) {
            int isCfl = (plane > 0 && t->UVMode == AV1_UV_CFL_PRED);
            int mode;
            if (plane == 0) mode = t->YMode;
            else mode = isCfl ? AV1_DC_PRED : t->UVMode;
            int log2W = av1_tx_width_log2[txSz];
            int log2H = av1_tx_height_log2[txSz];
            g_ictx.angle_delta_y = t->AngleDeltaY;
            g_ictx.angle_delta_uv = t->AngleDeltaUV;
            g_ictx.use_filter_intra = t->use_filter_intra;
            g_ictx.filter_intra_mode = t->filter_intra_mode;
            g_ictx.mi_row = t->MiRow;
            g_ictx.mi_col = t->MiCol;
            g_ictx.avail_u = t->AvailU;
            g_ictx.avail_l = t->AvailL;
            g_ictx.avail_u_chroma = t->AvailUChroma;
            g_ictx.avail_l_chroma = t->AvailLChroma;
            int haveLeft = (plane == 0 ? t->AvailL : t->AvailLChroma) || x > 0;
            int haveAbove = (plane == 0 ? t->AvailU : t->AvailUChroma) || y > 0;
            int haveAboveRight =
                t->BlockDecoded[plane][(subBlockMiRow >> subY) - 1 + 1]
                                  [(subBlockMiCol >> subX) + stepX + 1];
            int haveBelowLeft =
                t->BlockDecoded[plane][(subBlockMiRow >> subY) + stepY + 1]
                                  [(subBlockMiCol >> subX) - 1 + 1];
#ifdef AV1_BLKDBG
            {   /* hunt: per-TU intra availability gates */
                static int g_on = -1;
                if (g_on < 0) g_on = getenv("AV1_GATES") ? 1 : 0;
                if (g_on)
                    fprintf(stderr, "GATES P%d %d %d L=%d A=%d AR=%d BL=%d "
                            "AvailU=%d AvailL=%d xy=%d,%d mR=%d mC=%d\n",
                            plane, startX, startY, haveLeft, haveAbove,
                            haveAboveRight, haveBelowLeft, t->AvailU,
                            t->AvailL, x, y, t->MiRow, t->MiCol);
            }
#endif
#ifdef AV1_PRED_DUMP
            if (getenv("RT_GATES") && t->MiRow == 24 && t->MiCol == 344 &&
                plane == 0 && !t->rlog)
                fprintf(stderr, "GATE I tu %d,%d gates=%d%d%d%d\n",
                        x, y, haveLeft, haveAbove, haveAboveRight,
                        haveBelowLeft);
#endif
            AV1_PROF_ENTER(AV1_PROF_INTRA);
            av1_predict_intra(t, plane, startX, startY, haveLeft, haveAbove,
                              haveAboveRight, haveBelowLeft, mode,
                              log2W, log2H, &g_ictx);
            AV1_PROF_LEAVE();
            if (isCfl) {
                AV1_PROF_ENTER(AV1_PROF_CFL);
                av1_predict_chroma_from_luma(
                    t, plane, startX, startY, txSz,
                    plane == 1 ? t->CflAlphaU : t->CflAlphaV,
                    t->MaxLumaW, t->MaxLumaH);
                AV1_PROF_LEAVE();
            }
        }
        if (plane == 0 && !t->rlog) {
            t->MaxLumaW = startX + stepX * 4;
            t->MaxLumaH = startY + stepY * 4;
        }
    }
#ifdef AV1_BLKDBG
    {
        static int bd_on = -1, bd_frame = -1, bd_cnt = 0;
        if (bd_on < 0) {
            const char *e = getenv("AV1_BLKDBG");
            bd_on = (e && *e) ? 1 : 0;
            bd_frame = e ? atoi(e) : 0;
        }
        if (bd_on && d->frame_counter == bd_frame && bd_cnt < 400000) {
            bd_cnt++;
            int bw = av1_tx_width[txSz], bh = av1_tx_height[txSz];
            int st = plane == 0 ? d->y_stride : d->c_stride;
            fprintf(stderr,
                    "BLKD P%d %d %d %dx%d mode=%d uv=%d fi=%d fim=%d "
                    "adY=%d adUV=%d cfl=%d aU=%d aV=%d skip=%d ptt=%d "
                    "palY=%d palUV=%d rlog=%d MiR=%d MiC=%d ibc=%d mv=(%d,%d) "
                    "refs=(%d,%d) inter=%d\n",
                    plane, startX, startY, bw, bh, t->YMode, t->UVMode,
                    t->use_filter_intra, t->filter_intra_mode,
                    t->AngleDeltaY, t->AngleDeltaUV,
                    plane == 1 ? t->CflAlphaU : t->CflAlphaV,
                    t->CflAlphaU, t->CflAlphaV, t->skip, t->PlaneTxType,
                    t->PaletteSizeY, t->PaletteSizeUV, t->rlog != 0,
                    t->MiRow, t->MiCol, t->use_intrabc,
                    t->Mv[0].row, t->Mv[0].col,
                    t->RefFrame[0], t->RefFrame[1], t->is_inter);
            int mr = bh < 16 ? bh : 16, mc = bw < 16 ? bw : 16;
            fprintf(stderr, "BLKP");
            for (int i = 0; i < mr; i++)
                for (int j = 0; j < mc; j++)
                    fprintf(stderr, " %d",
                            d->cur[plane][(size_t)(startY + i) * st +
                                          startX + j]);
            fprintf(stderr, "\n");
        }
    }
#endif
    if (!t->skip) {
#ifdef AV1_BLKDBG
        {
            static int ms_on = -1;
            if (ms_on < 0) ms_on = getenv("AV1_MSAC_DUMP") ? 1 : 0;
            if (ms_on && ctr_pos_match(plane, startX, startY) &&
                d->frame_counter == ctr_frame_no()) {
                fprintf(stderr,
                        "MSAC_STATE bitpos=%d val=%u rng=%u maxbits=%d "
                        "symbols=%llu qidx=%d\n",
                        t->msac.bitpos, t->msac.sym_val, t->msac.sym_range,
                        t->msac.sym_max_bits,
                        (unsigned long long)t->msac.symbols,
                        d->fr.base_q_idx);
                int _txsc = (av1_tx_size_sqr[txSz] +
                             av1_tx_size_sqr_up[txSz] + 1) >> 1;
                int _tctx = (t->above_level[plane][startX >> 2] > 0) +
                            (t->left_level[plane][startY >> 2] > 0);
                fprintf(stderr, "CDFDUMP txb_skip %d %d:", _txsc, _tctx);
                for (int _i = 0; _i < 3; _i++)
                    fprintf(stderr, " %d",
                            t->cdf->txb_skip_cdf[_txsc][_tctx][_i]);
                fprintf(stderr, "\nCDFDUMP intra_tx_type:");
                for (int _i = 0; _i < 8; _i++)
                    fprintf(stderr, " %d",
                            t->cdf->intra_tx_type_set1_cdf
                                [av1_tx_size_sqr[txSz]][t->YMode][_i]);
                fprintf(stderr, "\nCDFDUMP eob_pt16:");
                for (int _i = 0; _i < 6; _i++)
                    fprintf(stderr, " %d", t->cdf->eob_pt_16_cdf[0][1][_i]);
                fprintf(stderr, "\nCDFDUMP coeff_base_eob:");
                for (int _i = 0; _i < 4; _i++)
                    fprintf(stderr, " %d",
                            t->cdf->coeff_base_eob_cdf[0][0][3][_i]);
                fprintf(stderr, "\nCDFDUMP br14:");
                for (int _i = 0; _i < 5; _i++)
                    fprintf(stderr, " %d", t->cdf->coeff_br_cdf[0][0][14][_i]);
                fprintf(stderr, "\nCDFDUMP br16:");
                for (int _i = 0; _i < 5; _i++)
                    fprintf(stderr, " %d", t->cdf->coeff_br_cdf[0][0][16][_i]);
                fprintf(stderr, "\nCDFDUMP cb38:");
                for (int _i = 0; _i < 5; _i++)
                    fprintf(stderr, " %d", t->cdf->coeff_base_cdf[0][0][38][_i]);
                fprintf(stderr, "\nCDFDUMP cb39:");
                for (int _i = 0; _i < 5; _i++)
                    fprintf(stderr, " %d", t->cdf->coeff_base_cdf[0][0][39][_i]);
                fprintf(stderr, "\nCDFDUMP eob_extra:");
                for (int _i = 0; _i < 3; _i++)
                    fprintf(stderr, " %d",
                            t->cdf->eob_extra_cdf[0][0][2][_i]);
            }
        }
#endif
        AV1_PROF_ENTER(AV1_PROF_COEF);
        int eob = coeffs(t, plane, startX, startY, txSz);
        AV1_PROF_LEAVE();
        if (t->rlog) {
#ifdef AV1_PRED_DUMP
            if (getenv("RT_TBTRACE") && startX >= 1370 && startX < 1380 &&
                startY >= 90 && startY < 100)
                fprintf(stderr, "TBTRACE2 x=%d y=%d eob=%d is_inter=%d\n",
                        startX, startY, eob, t->is_inter);
#endif
            /* task mode: capture the TU whenever the REPLAY has work:
             * every intra TU predicts (even at eob 0), palette TUs
             * re-predict, and any eob>0 TU reconstructs. Inter TUs
             * with eob 0 do nothing in the replay (their prediction
             * lives in compute_prediction, already task-level). Then
             * release the coefficient buffers on the entropy side --
             * the inline path releases after reconstruct, but the
             * release only restores the zero invariant, so its
             * position within the TU is free. The tail fills below
             * still run (later blocks' BD snapshots read these bits). */
            if (!t->is_inter || rt_pal || eob > 0) {
                rt_log_tu(t, plane, startX, startY, x, y, txSz, rt_pal, eob,
                          0);
                if (eob > 0) coeffs_release(t, txSz, eob);
            }
        } else if (eob > 0) {
#ifdef AV1_PRED_DUMP
            if (getenv("RT_COEFFDUMP") && startX < 640 && startY < 128) {
                const uint16_t *scan2 = get_scan(txSz, t->PlaneTxType);
                fprintf(stderr, "COEFF I x=%d y=%d eob=%d q0=%d q1=%d q2=%d "
                        "q3=%d ptt=%d\n", startX, startY, eob,
                        (int)t->Quant[0], (int)t->Quant[scan2[1]],
                        (int)t->Quant[scan2[2]], (int)t->Quant[scan2[3]],
                        t->PlaneTxType);
            }
#endif
            AV1_PROF_ENTER(AV1_PROF_RECON);
            /* entropy-grind skips the pixel side of the TU (the
             * dequant+itx+add); coeffs_release still runs -- it
             * restores the Quant scratch's zero invariant the next
             * block's context reads depend on. */
            if (!t->d->entropy_only)
                reconstruct(t, plane, startX, startY, txSz);
            coeffs_release(t, txSz, eob);
            AV1_PROF_LEAVE();
        }
#ifdef AV1_BLOCK_STATS
        {
            static int pd = -1, pc = 0;
            if (pd < 0) pd = getenv("AV1_PREDMEAN") ? 1 : 0;
            if (pd && pc < 6) {
                pc++;
                int st = plane == 0 ? d->y_stride : d->c_stride;
                long s = 0;
                int bw = av1_tx_width[txSz] < 16 ? av1_tx_width[txSz] : 16;
                int bh = av1_tx_height[txSz] < 16 ? av1_tx_height[txSz] : 16;
                for (int i = 0; i < bh; i++)
                    for (int j = 0; j < bw; j++)
                        s += d->cur[plane][(size_t)(startY + i) * st + startX + j];
                fprintf(stderr,
                        "PREDMEAN p%d (%d,%d) txsz%d: mean=%.2f q0=%d eob=%d\n",
                        plane, startX, startY, txSz,
                        (double)s / (bw * bh), t->Quant ? t->Quant[0] : -999,
                        eob);
            }
        }
#endif
        /* (task mode handled above; inline reconstruct ran there) */
#ifdef AV1_BLKDBG
        {
            static int bd2_on = -1, bd2_frame = -1, bd2_cnt = 0;
            if (bd2_on < 0) {
                const char *e = getenv("AV1_BLKDBG");
                bd2_on = (e && *e) ? 1 : 0;
                bd2_frame = e ? atoi(e) : 0;
            }
            if (bd2_on && d->frame_counter == bd2_frame && bd2_cnt < 4000) {
                bd2_cnt++;
                int bw = av1_tx_width[txSz], bh = av1_tx_height[txSz];
                int st = plane == 0 ? d->y_stride : d->c_stride;
                int mr = bh < 16 ? bh : 16, mc = bw < 16 ? bw : 16;
                fprintf(stderr, "BLKR");
                for (int i = 0; i < mr; i++)
                    for (int j = 0; j < mc; j++)
                        fprintf(stderr, " %d",
                                d->cur[plane][(size_t)(startY + i) * st +
                                              startX + j]);
                fprintf(stderr, "\n");
            }
        }
#endif
    }
    /* > both writes are constant-per-rect (txSz / 1) over the
     * contiguous j dimension -- one rect fill each, identical final
     * bytes. BlockDecoded rows are [3][35][35]: 35-byte row stride. */
    sx_fill_rect(&g->lftxsizes[plane][mi_idx(t, row >> subY, col >> subX)],
                 g->mi_stride, (uint8_t)txSz, stepX, stepY);
    sx_fill_rect(&t->BlockDecoded[plane][(subBlockMiRow >> subY) + 1]
                                [(subBlockMiCol >> subX) + 1],
                 sizeof t->BlockDecoded[0][0], 1, stepX, stepY);
}

static void transform_tree(av1_tile_t *t, int startX, int startY, int w, int h) {
    av1dec_t *d = t->d;
    av1_mi_grid_t *g = &d->mi;
    int maxX = d->mi.mi_cols * AV1_MI_SIZE;
    int maxY = d->mi.mi_rows * AV1_MI_SIZE;
    if (startX >= maxX || startY >= maxY) return;
    int row = startY >> AV1_MI_SIZE_LOG2;
    int col = startX >> AV1_MI_SIZE_LOG2;
    int lumaTxSz = g->intxtxsizes[mi_idx(t, row, col)];
    int lumaW = av1_tx_width[lumaTxSz];
    int lumaH = av1_tx_height[lumaTxSz];
    if (w <= lumaW && h <= lumaH) {
        int txSz = find_tx_size_for(w, h);
        transform_block(t, 0, startX, startY, txSz, 0, 0);
    } else {
        if (w > h) {
            transform_tree(t, startX, startY, w / 2, h);
            transform_tree(t, startX + w / 2, startY, w / 2, h);
        } else if (w < h) {
            transform_tree(t, startX, startY, w, h / 2);
            transform_tree(t, startX, startY + h / 2, w, h / 2);
        } else {
            transform_tree(t, startX, startY, w / 2, h / 2);
            transform_tree(t, startX + w / 2, startY, w / 2, h / 2);
            transform_tree(t, startX, startY + h / 2, w / 2, h / 2);
            transform_tree(t, startX + w / 2, startY + h / 2, w / 2, h / 2);
        }
    }
}

static void residual(av1_tile_t *t) {
    av1dec_t *d = t->d;
    int sbMask = d->seq.use_128x128_superblock ? 31 : 15;
    int blockW = 4 * av1_num_4x4_wide[t->MiSize];
    int blockH = 4 * av1_num_4x4_high[t->MiSize];
    int widthChunks = blockW >> 6;
    if (widthChunks < 1) widthChunks = 1;
    int heightChunks = blockH >> 6;
    if (heightChunks < 1) heightChunks = 1;
    int miSizeChunk = (widthChunks > 1 || heightChunks > 1) ? AV1_BLOCK_64X64
                                                            : t->MiSize;
    for (int chunkY = 0; chunkY < heightChunks; chunkY++) {
        for (int chunkX = 0; chunkX < widthChunks; chunkX++) {
            int miRowChunk = t->MiRow + (chunkY << 4);
            int miColChunk = t->MiCol + (chunkX << 4);
            int subBlockMiRow = miRowChunk & sbMask;
            int subBlockMiCol = miColChunk & sbMask;
            int nplanes = 1 + t->HasChroma * 2;
            for (int plane = 0; plane < nplanes; plane++) {
                int txSz = t->Lossless ? AV1_TX_4X4
                                       : get_tx_size_uv(t, plane, t->TxSize);
                int stepX = av1_tx_width[txSz] >> 2;
                int stepY = av1_tx_height[txSz] >> 2;
                int planeSz = get_plane_residual_size(d, miSizeChunk, plane);
                int num4x4W = av1_num_4x4_wide[planeSz];
                int num4x4H = av1_num_4x4_high[planeSz];
                int subX = (plane > 0) ? d->seq.subsampling_x : 0;
                int subY = (plane > 0) ? d->seq.subsampling_y : 0;
                int baseX = (miColChunk >> subX) * AV1_MI_SIZE;
                int baseY = (miRowChunk >> subY) * AV1_MI_SIZE;
                if (t->is_inter && !t->Lossless && !plane) {
                    transform_tree(t, baseX, baseY, num4x4W * 4, num4x4H * 4);
                } else {
                    int baseXBlock = (t->MiCol >> subX) * AV1_MI_SIZE;
                    int baseYBlock = (t->MiRow >> subY) * AV1_MI_SIZE;
                    for (int y = 0; y < num4x4H; y += stepY)
                        for (int x = 0; x < num4x4W; x += stepX)
                            transform_block(t, plane, baseXBlock, baseYBlock,
                                            txSz,
                                            x + ((chunkX << 4) >> subX),
                                            y + ((chunkY << 4) >> subY));
                }
            }
        }
    }
}

/* =================================================================== */
/* entropy/recon task split */
/*                                                                      */
/* Two-phase tile decode: the entropy thread (the tile's usual worker)  */
/* runs the full symbol pipeline and LOGS one recon task per block      */
/* (scalars + palette maps + a BlockDecoded snapshot + per-TU records   */
/* with the nonzero coefficients); recon workers then replay the        */
/* tasks. Bands = SB rows, processed strictly in order within a tile    */
/* (in-order bands satisfy every intra/obmc/intrabc pixel dependency   */
/* -- all readers reference raster-earlier regions; see the audit      */
/* comment in recon_task_t), while multiple tiles pipeline freely, so  */
/* the entropy chain of one tile overlaps the recon chain of another.  */
/*                                                                      */
/* BIT-EXACTNESS CONTRACT: the replay reproduces transform_block's      */
/* recon half op-for-op (same prediction calls, same haveAboveRight/   */
/* haveBelowLeft expressions against the snapshot, same reconstruct),  */
/* and compute_prediction runs unchanged against a template tile       */
/* context whose scalars were snapshotted at entropy time. The twin    */
/* gate is BRAN_NO_RECONTASKS=1 (inline pred+resid exactly as before). */
/* =================================================================== */

/* one nonzero coefficient: raster position within the TU + value */
typedef struct {
    uint16_t pos;
    int32_t val;
} recon_coeff_t;

/* one transform-unit record: enough to replay predict + reconstruct */
typedef struct {
    uint16_t startX, startY;      /* pixel coords (baseX + 4*x etc.) */
    uint8_t x, y;                 /* sub-block offsets (palette + edges) */
    uint8_t plane, txSz, pal, skip;
    uint8_t planeTxType;
    uint16_t eob;                 /* entropy eob (debug/observability) */
    uint16_t nrec;                /* nonzero coeff records that
                                    follow (zeros are implicit: the
                                    template Quant is zero-invariant,
                                    the scatter writes only nonzeros) */
    uint32_t coeffOff;            /* first coeff record (log arena) */
} recon_tu_t;

/* one block's recon task */
struct recon_task_s {
    /* geometry + entropy outputs the recon half reads (audit: every
     * t-> field referenced by compute_prediction, transform_block's
     * pred/recon halves and their callees; anything NOT here is
     * entropy-only or per-task scratch). */
    int32_t MiRow, MiCol, MiSize, bw4, bh4;
    int32_t HasChroma, AvailU, AvailL, AvailUChroma, AvailLChroma;
    int32_t YMode, UVMode, AngleDeltaY, AngleDeltaUV;
    int32_t use_filter_intra, filter_intra_mode;
    int32_t is_inter, skip, segment_id, Lossless, TxSize;
    int32_t CurrentQIndex;   /* running delta-q state (get_qindex) */
    int32_t RefFrame[2];
    av1_mv_t Mv[2];
    int32_t PaletteSizeY, PaletteSizeUV;
    /* palette COLORS and the warp candidate list moved to the
     * payload arena (palette blocks are <1% of tasks but the inline
     * arrays cost 768B + 128B per task = 70% of the record; the
     * 64-slot board retention measured 2.1GB on LOVELYCAVITY --
     * OOM class). 1-based offsets, 0 = absent, same scheme as
     * mapOff/bdOff. Values byte-identical, layout only. */
    uint32_t palColorsOff, warpOff;
    int32_t CflAlphaU, CflAlphaV;
    int32_t motion_mode, interintra, interintra_mode;
    int32_t wedge_interintra, wedge_index, wedge_sign;
    int32_t compound_type, comp_group_idx, compound_idx, mask_type;
    int32_t interp_filter[2];
    int32_t use_intrabc;
    int32_t warp_num_samples;
    int32_t LocalWarpParams[6];
    /* per-task mutable scratch the recon fills (chroma reuses the
     * plane-0 results, exactly like the inline path) */
    int32_t MaxLumaW, MaxLumaH, LocalValid;
    int32_t warp_alpha, warp_beta, warp_gamma, warp_delta;
    /* payloads in the tile arena (0 = absent): palette run maps,
     * BlockDecoded snapshot (intra/interintra tasks only) */
    uint32_t mapOff, bdOff;
    uint32_t tuFirst, tuCount;
};

#define RT_MAX_TILES 64
#define RT_MAX_BANDS 128  /* 8K-64px bands ~68; headroom to 128 */

typedef struct rt_board_s rt_board_t;
typedef struct rt_tile_s {
    /* phase-1 log (single writer: the tile's entropy worker) */
    recon_task_t *tasks;
    uint32_t nTasks, capTasks;
    recon_tu_t *tus;
    uint32_t nTus, capTus;
    recon_coeff_t *coeffs;
    uint32_t nCoeffs, capCoeffs;
    uint8_t *payload;
    uint32_t nPayload, capPayload;
    rt_board_t *rb;        /* owner board (retired-arena list
                            * is per-board; drain at board_begin /
                            * foundry node recycle) */
    /* band bookkeeping (published prefix-wise; store-release).
     * NOT volatile: every cross-thread access goes through __atomic /
     * __sync builtins (volatile + __atomic operands is a known race-
     * detector blind spot -- TSan credits release/acquire pairs far
 * more reliably on plain scalars). The hardening pass made
     * every such access atomic; values and ordering are unchanged. */
    uint32_t bandFirst[RT_MAX_BANDS];   /* first task of each band */
    int nBands;
    uint32_t produced;   /* bands fully logged */
    uint32_t done;       /* bands fully reconstructed */
    uint32_t cursor;     /* next band to claim (CAS) */
    int published;       /* phase 1 finished (or errored) */
    int error;
    /* geometry the recon template needs */
    int MiRowStart, MiRowEnd, MiColStart, MiColEnd;
    /* DFD exact-edge cache: GONE in the v1.0.6 final round -- both
     * halves are decoder-global direct-mapped shadows
     * (av1dec_t's ec_shadow / ec_colsh), written at
     * tile-column-disjoint positions, so the band-parallel recon
     * needs no per-tile cache state. */
    /* region-gated recon (the v1.0.6 pipeline round): the per-band
     * per-slot reference READ EXTENT (luma rows, exclusive, clamped
     * to the frame), built ONCE by the tile's phase-1 worker at
     * rt_tile_end (before the `produced` release store -- every
     * band claimer then reads it behind the same acquire). Row 0 of
     * the fence math: MC's (w+7)-window reads [y-3, y+h+3] around
     * the MV-displaced block; +8 covers the chroma co-site mapping
     * and the mv_scaling rounding (the fence is in LUMA rows and a
     * chroma read at chroma row c needs the frontier past 2c+2);
     * WARP adds 32 (the projection's displacement around the
     * MV-translation estimate); OBMC applies the WINDOW'S worst MV
     * at the band's bottom (the above/left neighbors' predictions
     * overlap the block's top/left 16-32px, displaced by the
     * NEIGHBOR's mv -- the neighbors are raster-earlier, i.e. band
     * b-1 at the worst). All bounds are over-estimates by design:
     * a late fence costs a little overlap, an early one would cost
     * bit-exactness. */
    uint16_t needRow[RT_MAX_BANDS][AV1_NUM_REF_FRAMES];
} rt_tile_t;

#define RTB_GARBAGE_MAX 256  /* capacities are retained across groups, so
                              * per-group growth is a handful of doublings;
                              * board_begin drains between groups. 256 is
                              * sized to never overflow in practice; the
                              * group-tagged eviction keeps even the
                              * pathological case correct. */
struct rt_board_s {
    rt_tile_t tile[RT_MAX_TILES];
    int nTiles;                  /* tiles in the current group */
    volatile int nPublished;     /* tiles whose phase 1 ended */
    int allow;                   /* task split active for this group */
    /* retired arena buffers of THIS instance's growth history.
 * The global hold (rt_garbage_hold) pinned up to 512 retired
 * arenas process-wide until foundry STOP -- the on-box log
     * measured a 2.4GB working set / 2.4M page faults from exactly
     * that. Per-board scoping + drain at node recycle (all band
     * readers done there) bounds retention to one growth history
     * per in-flight instance. Entries carry the group serial they
     * were retired in: an entry from an EARLIER group is
     * reader-free once the current group began (board_begin joins
     * the previous group), which is the overflow-eviction rule. */
    void *garbage[RTB_GARBAGE_MAX];
    unsigned garbage_grp[RTB_GARBAGE_MAX];
    int nGarbage;
    unsigned grp_serial;         /* board_begin increments */
};
/* the board lives on the decoder (d->rtboard) so multiple
 * frame instances can be in flight under the foundry. Allocated
 * in av1dec_create / node creation via av1_rt_board_alloc(). */
int av1_rt_dont_hash = 0;

/* Task-split control:
 *   BRAN_NO_RECONTASKS=1  -> always off (the twin gate)
 *   BRAN_RECONTASKS=1     -> always on (test tooling / forced)
 * default -> OFF ( steady-lanes).
 *
 * DEFAULT FLIP -- the evidence that killed AUTO: the on-box
 * log (bran_stats.log, 6C/8T laptop, only Brave running)
 * measured the AUTO-armed 8-lane row-band split at 58.63 ms/frame
 * effective vs 's 38.65 with the same kernel -- pyramid
 * packets (2f-6f alt-ref bursts) collapsed from ~69ms windows to
 * a 408ms MEAN (p99 519ms): 8 scattered lanes (4 of them E-cores,
 * the topo class guard being dead code -- see tp_topo_scan)
 * each sync at the SLOWEST lane, at escalating ladder priorities,
 * while fighting the browser for cores. The split only ever paid
 * on boxes with MORE real cores than lanes; AUTO armed it based on
 * worker COUNT, not core budget, which is exactly backwards on a
 * power-limited hybrid laptop. BRAN_RECONTASKS=1 stays for the
 * forced/experiment path (desktop boxes, A/B twins). */
static int rt_enabled(void) {
    /* 0 = off, 1 = on, 2 = auto (legacy value, no longer default) */
    static int cached = -1;
    if (cached < 0) {
        if (getenv("BRAN_NO_RECONTASKS")) cached = 0;
        else if (getenv("BRAN_RECONTASKS")) cached = 1;
        else if (getenv("BRAN_TP_SPLIT") &&
                 !strcmp(getenv("BRAN_TP_SPLIT"), "auto")) cached = 2;
        else cached = av1_rt_split_default();   /* topo-aware */
    }
    return cached;
}

/* Retired log buffers. Growth NEVER frees the old buffer in place:
 * concurrent recon workers may still be reading published bands
 * through the old pointer. Published entries are identical in the old
 * and new copies (phase 1 only APPENDS), so a reader that loaded the
 * old pointer mid-band keeps seeing valid, immutable data; readers
 * that reload see the new one. The retired buffers are freed at the
 * next board reset, when every worker of the previous group has been
 * joined (dispatcher wait + sequential call order). */
#define RT_GARBAGE_MAX 512
static void *g_rt_garbage[RT_GARBAGE_MAX];
static int g_rt_n_garbage;

/* the retirement list moved ONTO the board (rt_board_s.garbage).
 * The global list and its process-wide spinlock remain ONLY as the
 * sink for growth that happens with no board reachable -- which is
 * the empty set today (every rt_grow caller holds a tile whose board
 * exists); the foundry hold flag that used to pin 512 retired arenas
 * until stop (the on-box 2.2GB working set) is gone. Kept as
 * dead-simple push/free so the sync path's semantics are unchanged
 * where it still applies (it does not). */
static volatile int g_rt_garbage_lock = 0;

/* per-board retirement: the board is per-INSTANCE, so "readers still
 * mid-band" can only mean readers of THIS instance's previous group.
 * board_begin (next group of the same instance) and the foundry's
 * node-recycle drain are the two reader-free points. */
static void rtb_garbage_push(rt_board_t *rb, void *p) {
    if (!rb) {
        /* unreachable today; conservative sink */
        free(p);
        return;
    }
    while (__sync_lock_test_and_set(&g_rt_garbage_lock, 1)) {
#if defined(__x86_64__) || defined(__i386__)
        __builtin_ia32_pause();
#endif
    }
    if (rb->nGarbage < RTB_GARBAGE_MAX) {
        rb->garbage[rb->nGarbage] = p;
        rb->garbage_grp[rb->nGarbage] = rb->grp_serial;
        rb->nGarbage++;
    } else {
        /* overflow: evict the oldest entry from an EARLIER group (its
         * readers were joined when the current group began). All
         * current-group entries with a full list is a sizing bug we
         * cannot resolve safely here -- drop the oldest anyway (the
         * alternative is an unbounded leak); the counter makes it
         * visible in telemetry if it ever fires. */
        for (int i = 0; i < rb->nGarbage; i++) {
            if (rb->garbage_grp[i] != rb->grp_serial || i == rb->nGarbage - 1) {
                free(rb->garbage[i]);
                memmove(&rb->garbage[i], &rb->garbage[i + 1],
                        (size_t)(rb->nGarbage - 1 - i) * sizeof(void *));
                memmove(&rb->garbage_grp[i], &rb->garbage_grp[i + 1],
                        (size_t)(rb->nGarbage - 1 - i) * sizeof(unsigned));
                rb->nGarbage--;
                break;
            }
        }
        rb->garbage[rb->nGarbage] = p;
        rb->garbage_grp[rb->nGarbage] = rb->grp_serial;
        rb->nGarbage++;
    }
    __sync_lock_release(&g_rt_garbage_lock);
}

/* ---- RT-STATS (temporary diagnostic, BRAN_RT_STATS=1) ---- */
#ifdef BRAN_RT_STATS
#include <stdatomic.h>
#include <malloc.h>
static _Atomic unsigned long long rtst_alloc = 0, rtst_free = 0;
static _Atomic unsigned long long rtst_grows = 0, rtst_drains = 0;
static _Atomic unsigned long long rtst_pushes = 0, rtst_evict = 0;
static int rtst_on = -1;
static int rtst_enabled(void) {
    if (rtst_on < 0) rtst_on = getenv("BRAN_RT_STATS") ? 1 : 0;
    return rtst_on;
}
static void rtst_report_begin(rt_board_t *rb, int nt) {
    if (!rtst_enabled()) return;
    unsigned long long a = atomic_load(&rtst_alloc);
    unsigned long long f = atomic_load(&rtst_free);
    size_t caps = 0;
    for (int i = 0; i < nt && i < RT_MAX_TILES; i++) {
        rt_tile_t *L = &rb->tile[i];
        caps += (size_t)L->capTasks * sizeof(recon_task_t)
              + (size_t)L->capCoeffs * sizeof(recon_coeff_t)
              + (size_t)L->capTus * sizeof(recon_tu_t) + L->capPayload;
    }
    fprintf(stderr, "RTST begin grp=%u nt=%d arenaCaps=%zu liveMB=%.1f "
            "(allocMB=%.1f grows=%llu drains=%llu nGarbage=%d)\n",
            rb->grp_serial, nt, caps, (a - f) / 1048576.0, a / 1048576.0,
            atomic_load(&rtst_grows), atomic_load(&rtst_drains),
            rb->nGarbage);
}
#endif

/* release every tile log's arenas at the foundry node recycle
 * (reader-free point: all band readers joined). Bounds the board
 * retention to in-flight nodes -- the "capacities are retained
 * across groups" policy was sized for ONE instance; under the foundry
 * it multiplied to 64 slots x ~30MB = 2.1GB on LOVELYCAVITY (OOM).
 * The regrow cost after release is ~2 doublings per arena per tile
 * (records shrank 5x in palette colors + warp list moved to the
 * payload), measured noise vs the per-tile entropy wall. */
/* ---- shared rt-arena set pool -----------------
 * The recycle-time release left every BANKED (READY, awaiting
 * collect) node's task/coeff/payload arenas live: with a 24-deep
 * banking ring that is ~24 x ~9MB = ~220MB at 1080p (the measured
 * heap overage), scaling 4x at 4K -- the "910MB" field report.
 * Reader-free analysis (identical to the recycle point's): every
 * band reader of the node finished before its loop filters did, and
 * READY happens after filters + pixel commit, so the FFN_READY
 * transition gives the board's arena sets to THIS bounded pool
 * (foundry ff_arena_release, mirroring ff_grid_release). board_begin
 * rebinds fitting sets, so per-frame regrowth churn (the 
 * 2.4M-soft-fault class) is avoided for the live pipeline depth.
 * Pool policy: byte-capped (default 48MB, BRAN_ARENAPOOL_MB); LIFO
 * so the hottest sets reuse first. Single lock, contention nil. */
typedef struct {
    recon_task_t *tasks;    uint32_t capTasks;
    recon_tu_t   *tus;      uint32_t capTus;
    recon_coeff_t *coeffs;  uint32_t capCoeffs;
    uint8_t *payload;       uint32_t capPayload;
    size_t bytes;
} rt_arena_set_t;
#define RT_ARENA_POOL_MAX 64
static rt_arena_set_t g_arena_pool[RT_ARENA_POOL_MAX];
static int g_arena_pool_n;
static volatile int g_arena_pool_lock;
static size_t g_arena_pool_bytes;  /* bytes held by pooled sets */
static size_t arena_set_bytes(const rt_tile_t *L) {
    return (size_t)L->capTasks * sizeof(recon_task_t)
         + (size_t)L->capTus * sizeof(recon_tu_t)
         + (size_t)L->capCoeffs * sizeof(recon_coeff_t)
         + (size_t)L->capPayload;
}
static long rt_arena_pool_budget(void) {
    /* default 48 -> 192 -> 96MB. The foundry's node ring
     * rotates one instance per sample (FF_MAX_NODES deep); with a
     * ~10MB 4K arena set per instance the 48MB budget freed the
     * give-side of the rotation and the miss side re-grew from the
 * 1024 seed every sample -- the census measured ~12
     * rt_grow mallocs + ~12MB copy traffic per boss frame (default
     * sync-drain pattern). 192MB covered the rotation window so
     * steady state hits the pool; still byte-capped (hard bound),
     * still emptied at foundry stop / destroy, and BRAN_ARENAPOOL_MB
     * remains the override. THE PACK-DOWN ROUND'S CUT to 96MB: the
     * r16 host probe measured the pool's PEAK at 46.8MB over a
     * 417-frame lead-22 pipe pass (the READY-transition gives moved
     * the rotation to the pool and the takes come right back); 96
     * keeps 2x margin over the measured peak while halving the
     * worst-case idle bound -- the RAM round's budget math. */
    static long cap = -1;
    if (cap < 0) {
        long mb = 96;
        const char *e = getenv("BRAN_ARENAPOOL_MB");
        if (e && atol(e) >= 0) mb = atol(e);
        cap = mb * 1024L * 1024L;
    }
    return cap;
}
static void rt_arena_pool_lock_take(void) {
    while (__sync_lock_test_and_set(&g_arena_pool_lock, 1)) {
#if defined(__x86_64__) || defined(__i386__)
        __builtin_ia32_pause();
#endif
    }
}
static void rt_arena_pool_lock_give(void) {
    __sync_lock_release(&g_arena_pool_lock);
}
static int rt_arena_set_has(const rt_arena_set_t *s) {
    return s->tasks || s->tus || s->coeffs || s->payload;
}
/* one tile's arena arrays + caps -> pool (LIFO) or free. The tile's
 * live counts are NOT carried: board_begin resets them. */
static void rt_arena_set_deposit(const rt_arena_set_t *s) {
    int pooled = 0;
    rt_arena_pool_lock_take();
    if (g_arena_pool_n < RT_ARENA_POOL_MAX
        && g_arena_pool_bytes + s->bytes
               <= (size_t)rt_arena_pool_budget()) {
        g_arena_pool[g_arena_pool_n++] = *s;
        g_arena_pool_bytes += s->bytes;
        pooled = 1;
    }
    rt_arena_pool_lock_give();
    if (!pooled) {
        free(s->tasks); free(s->tus); free(s->coeffs); free(s->payload);
    }
}
/* take the largest-cap fitting set for a tile that expects `need`
 * coefficients (the dominant array); NULL caps mean miss. */
static int rt_arena_set_withdraw(rt_arena_set_t *s) {
    int hit = -1;
    rt_arena_pool_lock_take();
    for (int i = g_arena_pool_n - 1; i >= 0; i--) {
        if (rt_arena_set_has(&g_arena_pool[i])) { hit = i; break; }
    }
    if (hit >= 0) {
        *s = g_arena_pool[hit];
        g_arena_pool_bytes -= s->bytes;
        g_arena_pool[hit] = g_arena_pool[--g_arena_pool_n];
    }
    rt_arena_pool_lock_give();
    return hit >= 0;
}
/* public: give every tile's arenas of this board to the pool.
 * Reader-free contract: FFN_READY (bands + filters + pixel commit
 * all done) or recycle. Idempotent (arrays detached to NULL). */
void av1_rt_board_arena_give(rt_board_t *rb) {
    if (!rb) return;
    for (int i = 0; i < RT_MAX_TILES; i++) {
        rt_tile_t *L = &rb->tile[i];
        if (!L->tasks && !L->tus && !L->coeffs && !L->payload)
            continue;
        rt_arena_set_t s;
        s.tasks = L->tasks;   s.capTasks = L->capTasks;
        s.tus = L->tus;       s.capTus = L->capTus;
        s.coeffs = L->coeffs; s.capCoeffs = L->capCoeffs;
        s.payload = L->payload; s.capPayload = L->capPayload;
        s.bytes = arena_set_bytes(L);
        L->tasks = NULL; L->capTasks = 0;
        L->tus = NULL;   L->capTus = 0;
        L->coeffs = NULL; L->capCoeffs = 0;
        L->payload = NULL; L->capPayload = 0;
        __atomic_store_n(&L->nTasks, 0, __ATOMIC_RELAXED);
        __atomic_store_n(&L->nTus, 0, __ATOMIC_RELAXED);
        __atomic_store_n(&L->nCoeffs, 0, __ATOMIC_RELAXED);
        __atomic_store_n(&L->nPayload, 0, __ATOMIC_RELAXED);
        rt_arena_set_deposit(&s);
    }
}
/* public: rebind pooled sets to this board's tiles at group
 * begin (chain thread, pre-dispatch). Miss leaves the calloc path
 * (rt_grow seeds at 1024). */
void av1_rt_board_arena_take(rt_board_t *rb, int nt) {
    if (!rb) return;
    if (nt > RT_MAX_TILES) nt = RT_MAX_TILES;
    for (int i = 0; i < nt; i++) {
        rt_tile_t *L = &rb->tile[i];
        if (L->tasks || L->tus || L->coeffs || L->payload) continue;
        rt_arena_set_t s;
        memset(&s, 0, sizeof s);
        if (rt_arena_set_withdraw(&s)) {
            L->tasks = s.tasks;   L->capTasks = s.capTasks;
            L->tus = s.tus;       L->capTus = s.capTus;
            L->coeffs = s.coeffs; L->capCoeffs = s.capCoeffs;
            L->payload = s.payload; L->capPayload = s.capPayload;
        }
    }
}
/* census: pooled set bytes + count */
long av1_rt_arena_pool_bytes(void) {
    return (long)g_arena_pool_bytes;
}
int av1_rt_arena_pool_count(void) {
    return g_arena_pool_n;
}
/* teardown: free every pooled set (foundry stop / decoder destroy) */
void av1_rt_arena_pool_flush(void) {
    rt_arena_pool_lock_take();
    for (int i = 0; i < g_arena_pool_n; i++) {
        rt_arena_set_t *s = &g_arena_pool[i];
        free(s->tasks); free(s->tus); free(s->coeffs); free(s->payload);
    }
    g_arena_pool_n = 0;
    g_arena_pool_bytes = 0;
    rt_arena_pool_lock_give();
}

void av1_rt_board_release_arenas(rt_board_t *rb) {
    if (!rb) return;
    for (int i = 0; i < RT_MAX_TILES; i++) {
        rt_tile_t *L = &rb->tile[i];
        /* guard the frees -- 64 tiles x 4 arrays, nearly always
         * NULL, was ~120K free(NULL) PLT calls per 300 4K frames.
         * The state stores stay unconditional (identical reset). */
        if (L->tasks) free(L->tasks);
        L->tasks = NULL;   L->capTasks = 0;
        if (L->tus) free(L->tus);
        L->tus = NULL;     L->capTus = 0;
        if (L->coeffs) free(L->coeffs);
        L->coeffs = NULL;  L->capCoeffs = 0;
        if (L->payload) free(L->payload);
        L->payload = NULL; L->capPayload = 0;
        __atomic_store_n(&L->nTasks, 0, __ATOMIC_RELAXED);
        __atomic_store_n(&L->nTus, 0, __ATOMIC_RELAXED);
        __atomic_store_n(&L->nCoeffs, 0, __ATOMIC_RELAXED);
        __atomic_store_n(&L->nPayload, 0, __ATOMIC_RELAXED);
    }
}

/* r25 -- force-error every tile on the board (the foundry teardown's
 * active quiesce): the recon band runners, the replay loop and the
 * rt_help claimers all poll their tile's error flag, so erroring
 * every tile unparks any lane waiting on this board regardless of
 * what kept it waiting.  Idempotent, lock-free, safe under the
 * foundry's life lock. */
void av1_rt_board_error_all(rt_board_t *rb) {
    if (!rb) return;
    int nt = rb->nTiles;
    if (nt < 0) nt = 0;
    if (nt > RT_MAX_TILES) nt = RT_MAX_TILES;
    for (int i = 0; i < nt; i++) {
        __atomic_store_n(&rb->tile[i].error, 1, __ATOMIC_RELAXED);
    }
}

/* drain a board's retired arenas (reader-free points only: next
 * board_begin of the same instance, or the foundry node recycle) */
void av1_rt_board_garbage_drain(rt_board_t *rb) {
    if (!rb || !rb->nGarbage) return;
    while (__sync_lock_test_and_set(&g_rt_garbage_lock, 1)) {
#if defined(__x86_64__) || defined(__i386__)
        __builtin_ia32_pause();
#endif
    }
#ifdef BRAN_RT_STATS
    if (rtst_enabled()) {
        size_t freed = 0;
        for (int i = 0; i < rb->nGarbage; i++) {
            freed += malloc_usable_size(rb->garbage[i]);
            free(rb->garbage[i]);
        }
        atomic_fetch_add(&rtst_free, freed);
        atomic_fetch_add(&rtst_drains, 1);
        rb->nGarbage = 0;
    } else
#endif
    {
    for (int i = 0; i < rb->nGarbage; i++) free(rb->garbage[i]);
    rb->nGarbage = 0;
    }
    __sync_lock_release(&g_rt_garbage_lock);
}

/* foundry retirement-list hold -- REMOVED in (per-board
 * scoping replaces it; av1_rt_garbage_hold stays as a compat no-op
 * so the foundry's call sites compile unchanged). */
static int rt_garbage_hold_v52;

/* board reset for a new tile group (nt tiles expected) */
static void rt_board_begin(av1dec_t *d, int nt, int allow) {
    /* sync-lane decoders never arm the board (bit-exactness lane) */
    if (d->sync_no_board) allow = 0;
#ifdef Z_DEBUG
    /* the /11 lottery crash landed EXACTLY here -- a
     * stale (freed) instance pointer reaching the board reset. The
     * poison registry turns that into a logged, distinctive exit
     * instead of a wild write through garbage->rtboard. */
    if (av1ff_poison_hit(d)) av1ff_dbg_trap("rt_board_begin", d);
#endif
    if (!d->rtboard) return;
    if (nt > RT_MAX_TILES) nt = RT_MAX_TILES;
    /* this instance's previous group is fully joined here (the
     * dispatcher wait + sequential call order contract) -- drain its
     * retired arenas before the new group can add more. */
#ifdef BRAN_RT_STATS
    rtst_report_begin(d->rtboard, nt);
#endif
    av1_rt_board_garbage_drain(d->rtboard);
    /* rebind pooled arena sets (the READY-transition
     * give keeps the live pipeline depth churn-free) */
    av1_rt_board_arena_take(d->rtboard, nt);
    d->rtboard->grp_serial++;
    __atomic_store_n(&d->rtboard->allow, allow, __ATOMIC_RELAXED);
    for (int i = 0; i < nt; i++) {
        rt_tile_t *L = &d->rtboard->tile[i];
        L->rb = d->rtboard;   /* per-board retirement owner */
        /* the resets are RELAXED-ATOMIC, not plain stores. Every
         * field below is also accessed cross-thread with atomics
         * (produced/done: release/acquire; cursor: CAS; nTasks:
         * fetch_add); a plain store to the same address corrupts the
         * atomic shadow chain race detectors keep for the
         * synchronization contract, so the produced release/acquire
         * edge can silently degrade IN THE DETECTOR'S VIEW and
 * surface as bogus task-log race reports (bisect-proven 
         * an unrelated yield in the garbage lock flipped the
         * manifestation on/off; values and machine code here are
         * identical either way -- relaxed stores of 0 compile to the
         * same mov). The trailing fence + the dispatch semaphores
         * publish the reset to the workers exactly as before. */
        __atomic_store_n(&L->nTasks, 0, __ATOMIC_RELAXED);
        __atomic_store_n(&L->nTus, 0, __ATOMIC_RELAXED);
        __atomic_store_n(&L->nCoeffs, 0, __ATOMIC_RELAXED);
        __atomic_store_n(&L->nPayload, 0, __ATOMIC_RELAXED);
        __atomic_store_n(&L->nBands, 0, __ATOMIC_RELAXED);
        __atomic_store_n(&L->produced, 0, __ATOMIC_RELAXED);
        __atomic_store_n(&L->done, 0, __ATOMIC_RELAXED);
        __atomic_store_n(&L->cursor, 0, __ATOMIC_RELAXED);
        __atomic_store_n(&L->published, 0, __ATOMIC_RELAXED);
        __atomic_store_n(&L->error, 0, __ATOMIC_RELAXED);
        for (int b = 0; b < (int)(sizeof L->bandFirst /
                                  sizeof L->bandFirst[0]); b++)
            __atomic_store_n(&L->bandFirst[b], 0, __ATOMIC_RELAXED);
    }
    __atomic_store_n(&d->rtboard->nTiles, nt, __ATOMIC_RELAXED);
    __atomic_store_n(&d->rtboard->nPublished, 0, __ATOMIC_RELAXED);
    __sync_synchronize();
}

/* attach a tile context to board slot i (phase 1 starts) */
static void rt_tile_begin(av1_tile_t *t, int slot) {
    if (!t->d->rtboard) { t->rlog = NULL; return; }
    rt_tile_t *L = &t->d->rtboard->tile[slot];
    t->rlog = L;
    /* exact-edge cache: the v1.0.6 final round moved BOTH halves
     * into decoder-global direct-mapped shadows (ec_shadow /
     * ec_colsh in av1dec_t) -- tiles write tile-column-disjoint
     * positions, so the band-parallel recon needs NO per-tile
     * cache plumbing here anymore. */
    /* relaxed stores (rt_run_band / av1_rt_rows_done readers) */
    __atomic_store_n(&L->MiRowStart, t->MiRowStart, __ATOMIC_RELAXED);
    __atomic_store_n(&L->MiRowEnd, t->MiRowEnd, __ATOMIC_RELAXED);
    __atomic_store_n(&L->MiColStart, t->MiColStart, __ATOMIC_RELAXED);
    __atomic_store_n(&L->MiColEnd, t->MiColEnd, __ATOMIC_RELAXED);
}

/* phase 1 finished (error or not): publish + mark */
/* region-gated recon: build the tile's needRow table from the
 * task log (the log is final here; the caller publishes it with the
 * produced release store right after). Over-estimating bounds by
 * construction -- see the needRow comment above. */
static void rt_fence_build(av1dec_t *d, rt_tile_t *L) {
    av1_frame_t *fr = &d->fr;
    const int H = d->h > 0 ? d->h : fr->frame_height;
    int nb = L->nBands;
    if (nb > RT_MAX_BANDS) nb = RT_MAX_BANDS;
    for (int b = 0; b < nb; b++)
        for (int s = 0; s < AV1_NUM_REF_FRAMES; s++)
            L->needRow[b][s] = 0;
    if (!L->tasks || !L->nBands) return;
    for (int b = 0; b < nb; b++) {
        uint32_t t0 = L->bandFirst[b];
        uint32_t t1 = (b + 1 < (uint32_t)L->nBands)
                          ? L->bandFirst[b + 1]
                          : L->nTasks;
        if (t1 > L->nTasks) t1 = L->nTasks;
        if (t0 > t1) t0 = t1;
        /* the OBMC window: this band + the previous one (the above
         * neighbors of the band's top rows live in band b-1); the
         * left neighbors are same-band. */
        uint32_t w0 = b > 0 ? L->bandFirst[b - 1] : t0;
        if (w0 > t1) w0 = t0;
        int wmax = 0;               /* window's worst |mv| in px */
        int wslots = 0;             /* every slot the window reads */
        int have_obmc = 0;
        for (uint32_t i = w0; i < t1; i++) {
            recon_task_t *t = &L->tasks[i];
            for (int k = 0; k < 2; k++) {
                int rf = t->RefFrame[k];
                if (rf < AV1_LAST_FRAME) continue;
                int slot = fr->ref_frame_idx[rf - AV1_LAST_FRAME];
                if (slot < 0 || slot >= AV1_NUM_REF_FRAMES) continue;
                wslots |= 1 << slot;
                int mvy = t->Mv[k].row >> 3;
                if (mvy < 0) mvy = -mvy;
                if (mvy > wmax) wmax = mvy;
            }
            if (t->is_inter && t->motion_mode == 1) have_obmc = 1;
        }
        int sbMi = d->seq.use_128x128_superblock ? 32 : 16;
        int band_bot = (b + 1) * sbMi * AV1_MI_SIZE;
        if (band_bot > H) band_bot = H;
        for (uint32_t i = t0; i < t1; i++) {
            recon_task_t *t = &L->tasks[i];
            if (!t->is_inter) continue;
            for (int k = 0; k < 2; k++) {
                int rf = t->RefFrame[k];
                if (rf < AV1_LAST_FRAME) continue;
                int slot = fr->ref_frame_idx[rf - AV1_LAST_FRAME];
                if (slot < 0 || slot >= AV1_NUM_REF_FRAMES) continue;
                int bot = t->MiRow * AV1_MI_SIZE + t->bh4 * AV1_MI_SIZE
                          + (t->Mv[k].row >> 3) + 3 + 8;
                if (t->motion_mode == 2) bot += 32;   /* WARP */
                if (bot < 0) bot = 0;
                if (bot > H) bot = H;
                if ((int)L->needRow[b][slot] < bot)
                    L->needRow[b][slot] = (uint16_t)bot;
            }
        }
        if (have_obmc && wslots) {
            /* the OBMC overlap prediction reads at the CURRENT
             * band's rows displaced by the NEIGHBOR's mv (worst of
             * the window) with the subpel taps: bound every slot
             * the window references. */
            int ob = band_bot + wmax + 3 + 8;
            if (ob > H) ob = H;
            if (ob < 0) ob = 0;
            for (int s = 0; s < AV1_NUM_REF_FRAMES; s++)
                if ((wslots >> s) & 1)
                    if ((int)L->needRow[b][s] < ob)
                        L->needRow[b][s] = (uint16_t)ob;
        }
    }
}

static void rt_tile_end(av1_tile_t *t, int error) {
    rt_tile_t *L = t->rlog;
    if (!L) return;
    if (error) {
        /* leave `produced` at the last complete band: the trailing
         * band's task range may be partial (error mid-SB-row) and the
         * frame is dead anyway; the help loop skips errored tiles */
        __atomic_store_n(&L->error, 1, __ATOMIC_RELAXED);
        __atomic_store_n(&L->published, 1, __ATOMIC_RELEASE);
    } else {
        /* region-gated recon: the fence table rides the same
         * release (the task log is final at this point) */
        rt_fence_build(t->d, L);
        /* release-store: publishes this tile's bands (bandFirst /
         * nTasks / the task+TU+coeff logs were written before) */
        __atomic_store_n(&L->produced, (uint32_t)L->nBands,
                         __ATOMIC_RELEASE);
        __atomic_store_n(&L->published, 1, __ATOMIC_RELEASE);
    }
    __sync_fetch_and_add(&t->d->rtboard->nPublished, 1);
    if (getenv("FF_LOGHASH")) {
        unsigned long long h = 1469598103934665603ULL;
        const unsigned char *b = (const unsigned char *)L->tasks;
        size_t n = (size_t)L->nTasks * sizeof(recon_task_t);
        for (size_t i = 0; b && i < n; i++) { h ^= b[i]; h *= 1099511628211ULL; }
        b = (const unsigned char *)L->coeffs;
        n = (size_t)L->nCoeffs * sizeof(recon_coeff_t);
        for (size_t i = 0; b && i < n; i++) { h ^= b[i]; h *= 1099511628211ULL; }
        b = (const unsigned char *)L->tus;
        n = (size_t)L->nTus * sizeof(recon_tu_t);
        for (size_t i = 0; b && i < n; i++) { h ^= b[i]; h *= 1099511628211ULL; }
        unsigned long long ch = 1469598103934665603ULL;
        if (t->cdf) {
            const unsigned char *cb = (const unsigned char *)t->cdf;
            for (size_t i = 0; i < sizeof(av1_cdf_ctx_t); i++) {
                ch ^= cb[i]; ch *= 1099511628211ULL;
            }
        }
        fprintf(stderr, "LOGHASH f=%d.%d slot=%d mi=[%d,%d)x[%d,%d) "
                "tasks=%u coeffs=%u tus=%u h=%016llx cdfh=%016llx "
                "t0=[%d %d %d %d %d %d] c0=[%u %d] c1=[%u %d]\n",
                t->d->frame_counter, t->d->obu_seq,
                (int)(L - t->d->rtboard->tile),
                t->MiRowStart, t->MiRowEnd, t->MiColStart, t->MiColEnd,
                L->nTasks, L->nCoeffs, L->nTus, h, ch,
                L->nTasks ? L->tasks[0].MiRow : -1,
                L->nTasks ? L->tasks[0].MiCol : -1,
                L->nTasks ? L->tasks[0].YMode : -1,
                L->nTasks ? L->tasks[0].RefFrame[0] : -1,
                L->nTasks ? L->tasks[0].Mv[0].row : -1,
                L->nTasks ? L->tasks[0].Mv[0].col : -1,
                L->nCoeffs ? L->coeffs[0].pos : 0,
                L->nCoeffs ? L->coeffs[0].val : 0,
                L->nCoeffs > 1 ? L->coeffs[1].pos : 0,
                L->nCoeffs > 1 ? L->coeffs[1].val : 0);
    }
    if (getenv("RT_DEBUG"))
        fprintf(stderr, "RTEND slot tasks=%u tus=%u coeffs=%u bands=%d "
                "produced=%u first=[%u %u %u]\n",
                L->nTasks, L->nTus, L->nCoeffs, L->nBands, L->produced,
                L->bandFirst[0], L->bandFirst[1], L->bandFirst[2]);
    t->rlog = NULL;
}

/* relaxed-atomic arena block copies. Every byte a helper thread
 * can read was written by rt_xput (or the per-field relaxed stores
 * below); every arena read a helper makes goes through rt_xget (or
 * per-field relaxed loads). Atomic-vs-atomic pairs are never data
 * races by construction, so the produced release/acquire contract is
 * now detector-proof regardless of instrumentation shape (the 
 * annotation pattern, applied to the records themselves). Relaxed
 * loads/stores at natural alignment compile to the same mov
 * instructions as plain accesses; the copy loops are per-element but
 * run only on rare growth events and per-record handoffs (~236B). */
static void rt_xput(void *dst, const void *src, size_t n) {
    size_t n4 = n >> 2;
    uint32_t *d = (uint32_t *)dst;
    const uint32_t *s = (const uint32_t *)src;
    for (size_t i = 0; i < n4; i++)
        __atomic_store_n(&d[i], s[i], __ATOMIC_RELAXED);
    uint8_t *d8 = (uint8_t *)dst + (n4 << 2);
    const uint8_t *s8 = (const uint8_t *)src + (n4 << 2);
    for (size_t i = 0, t = n & 3; i < t; i++)
        __atomic_store_n(&d8[i], s8[i], __ATOMIC_RELAXED);
}
static void rt_xget(void *dst, const void *src, size_t n) {
    size_t n4 = n >> 2;
    uint32_t *d = (uint32_t *)dst;
    const uint32_t *s = (const uint32_t *)src;
    for (size_t i = 0; i < n4; i++)
        d[i] = __atomic_load_n(&s[i], __ATOMIC_RELAXED);
    uint8_t *d8 = (uint8_t *)dst + (n4 << 2);
    const uint8_t *s8 = (const uint8_t *)src + (n4 << 2);
    for (size_t i = 0, t = n & 3; i < t; i++)
        d8[i] = __atomic_load_n(&s8[i], __ATOMIC_RELAXED);
}

/* growth retires onto the OWNING board's list (see
 * rtb_garbage_push) -- the retirement is scoped to the instance,
 * so the free happens at that instance's next board_begin or node
 * recycle, never process-wide stop. */
static int rt_grow(rt_board_t *rb, void **arr, uint32_t *cap,
                   uint32_t need, uint32_t elem) {
    if (need <= *cap) return 1;
    uint32_t nc = *cap ? *cap : 1024;
    while (nc < need) nc *= 2;
    void *p = malloc((size_t)nc * elem);
    if (!p) return 0;
#ifdef BRAN_RT_STATS
    atomic_fetch_add(&rtst_alloc, (unsigned long long)nc * elem);
    atomic_fetch_add(&rtst_grows, 1);
#endif
    if (*arr) {
        /* atomic copy -- helpers read the new arena after the
         * produced release; the old bytes were xput by this thread */
        rt_xput(p, *arr, (size_t)*cap * elem);
        rtb_garbage_push(rb, *arr);
    }
    /* atomic-relaxed: recon readers load these pointers post-produced
     * (the release/acquire pair on `produced` is the ordering
     * contract); the atomics keep race detectors from flagging the
     * plain cross-thread accesses. Values identical. */
    __atomic_store_n((void *volatile *)arr, p, __ATOMIC_RELAXED);
    __atomic_store_n(cap, nc, __ATOMIC_RELAXED);
    return 1;
}

/* current tile's log = t->rlog points here during phase 1 */
static recon_task_t *rt_task_begin(av1_tile_t *t) {
    rt_tile_t *L = t->rlog;
    if (!rt_grow(L->rb, (void **)&L->tasks, &L->capTasks, L->nTasks + 1,
                 sizeof(recon_task_t)))
        return NULL;
    /* fill the arena slot DIRECTLY (plain stores) and
     * drop the scratch + the 59-op rt_xput round-trip. Safe for the
     * same reasons the TU record's plain put is safe (see the note
     * in rt_log_tu): this thread writes every field before any
     * publication edge, the readers snapshot post-acquire, and an
     * early return below (payload grow failure) leaves the slot
     * UNPUBLISHED -- nTasks is only incremented by rt_task_end, so
     * the partial bytes are never read and the next task's fill
     * overwrites them. memset first: recon_task_t has reserved
     * fields that must read 0 on the replay side. */
    recon_task_t *rt = &L->tasks[L->nTasks];
    memset(rt, 0, sizeof *rt);
    rt->MiRow = t->MiRow; rt->MiCol = t->MiCol; rt->MiSize = t->MiSize;
    rt->bw4 = t->bw4; rt->bh4 = t->bh4;
    rt->HasChroma = t->HasChroma;
    rt->AvailU = t->AvailU; rt->AvailL = t->AvailL;
    rt->AvailUChroma = t->AvailUChroma; rt->AvailLChroma = t->AvailLChroma;
    rt->YMode = t->YMode; rt->UVMode = t->UVMode;
    rt->AngleDeltaY = t->AngleDeltaY; rt->AngleDeltaUV = t->AngleDeltaUV;
    rt->use_filter_intra = t->use_filter_intra;
    rt->filter_intra_mode = t->filter_intra_mode;
    rt->is_inter = t->is_inter; rt->skip = t->skip;
    rt->segment_id = t->segment_id; rt->Lossless = t->Lossless;
    rt->TxSize = t->TxSize;
    rt->CurrentQIndex = t->CurrentQIndex;
    rt->RefFrame[0] = t->RefFrame[0]; rt->RefFrame[1] = t->RefFrame[1];
    rt->Mv[0] = t->Mv[0]; rt->Mv[1] = t->Mv[1];
    rt->PaletteSizeY = t->PaletteSizeY; rt->PaletteSizeUV = t->PaletteSizeUV;
    rt->palColorsOff = 0; rt->warpOff = 0;
    if (t->PaletteSizeY > 0 || t->PaletteSizeUV > 0) {
        size_t csz = (t->PaletteSizeY > 0 ? sizeof t->palette_colors_y : 0) +
                     (t->PaletteSizeUV > 0
                          ? sizeof t->palette_colors_u + sizeof t->palette_colors_v
                          : 0);
        if (!rt_grow(L->rb, (void **)&L->payload, &L->capPayload,
                     L->nPayload + csz, 1))
            return NULL;
        rt->palColorsOff = L->nPayload + 1;
        if (t->PaletteSizeY > 0) {
            rt_xput(L->payload + L->nPayload, t->palette_colors_y,
                    sizeof t->palette_colors_y);
            __atomic_fetch_add(&L->nPayload,
                               (uint32_t)sizeof t->palette_colors_y,
                               __ATOMIC_RELAXED);
        }
        if (t->PaletteSizeUV > 0) {
            rt_xput(L->payload + L->nPayload, t->palette_colors_u,
                    sizeof t->palette_colors_u);
            __atomic_fetch_add(&L->nPayload,
                               (uint32_t)sizeof t->palette_colors_u,
                               __ATOMIC_RELAXED);
            rt_xput(L->payload + L->nPayload, t->palette_colors_v,
                    sizeof t->palette_colors_v);
            __atomic_fetch_add(&L->nPayload,
                               (uint32_t)sizeof t->palette_colors_v,
                               __ATOMIC_RELAXED);
        }
    }
    rt->CflAlphaU = t->CflAlphaU; rt->CflAlphaV = t->CflAlphaV;
    rt->motion_mode = t->motion_mode;
    rt->interintra = t->interintra;
    rt->interintra_mode = t->interintra_mode;
    rt->wedge_interintra = t->wedge_interintra;
    rt->wedge_index = t->wedge_index; rt->wedge_sign = t->wedge_sign;
    rt->compound_type = t->compound_type;
    rt->comp_group_idx = t->comp_group_idx;
    rt->compound_idx = t->compound_idx; rt->mask_type = t->mask_type;
    rt->interp_filter[0] = t->interp_filter[0];
    rt->interp_filter[1] = t->interp_filter[1];
    rt->use_intrabc = t->use_intrabc;
    rt->warp_num_samples = t->warp_num_samples;
    if (t->warp_num_samples > 0) {
        if (!rt_grow(L->rb, (void **)&L->payload, &L->capPayload,
                     L->nPayload + sizeof t->warp_cand_list, 1))
            return NULL;
        rt->warpOff = L->nPayload + 1;
        rt_xput(L->payload + L->nPayload, t->warp_cand_list,
                sizeof t->warp_cand_list);
        __atomic_fetch_add(&L->nPayload,
                           (uint32_t)sizeof t->warp_cand_list,
                           __ATOMIC_RELAXED);
    }
    memcpy(rt->LocalWarpParams, t->LocalWarpParams,
           sizeof rt->LocalWarpParams);
    rt->MaxLumaW = t->MaxLumaW; rt->MaxLumaH = t->MaxLumaH;
    rt->tuFirst = L->nTus;
    /* BlockDecoded snapshot BEFORE this block's own TU fills (the
     * inline path predicts with own cells still 0; the replay also
     * mutates its template copy per TU, so same-block later TUs see
     * earlier TUs' bits exactly like the inline path). Needed when
     * any TU can take the intra-pred branch: !is_inter blocks (all
     * planes) and interintra (the compute_prediction intra arm). */
    int isII = t->is_inter && t->RefFrame[1] == AV1_INTRA_FRAME;
    if (!t->is_inter || isII) {
        /* windowed BlockDecoded snapshot. The replay only ever
         * reads this block's bordered per-plane window:
         *   rows [rowp-1 .. rowp+h4p] x cols [colp-1 .. colp+w4p],
         * rowp = (MiRow&sbMask)>>subY, colp = (MiCol&sbMask)>>subX,
         * w4p/h4p = av1_num_4x4_{wide,high}[plane residual size].
         * (TU-level haveAboveRight/haveBelowLeft and the block-level
         * pair compute_prediction passes to av1_predict_intra both
         * sit inside it: TU rows/cols + step <= block footprint; the
         * -1/+1 fringe is exactly the border.) The old full-array
         * copy moved 3675B per intra block -- on 4K screen content
         * (~350k 4x4 blocks/frame) that was >1GB of arena traffic
         * and ~1/4 of every monster frame. Cells outside the window
         * are never read by this task's replay (every read site is
         * the bordered window; the TU fills stay inside it), so the
         * produced bytes are identical for everything the replay can
         * observe. Layout: plane-major rows of (w4p+2) bytes, the
         * geometry re-derived on both sides from the task record. */
        {
            av1dec_t *dd = t->d;
            int sbM = dd->seq.use_128x128_superblock ? 31 : 15;
            int subBMiR = t->MiRow & sbM, subBMiC = t->MiCol & sbM;
            int npl = 1 + t->HasChroma * 2;
            uint32_t csz = 0;
            int pw[3], ph[3];
            for (int plane = 0; plane < npl; plane++) {
                int planeSz = get_plane_residual_size(dd, t->MiSize, plane);
                pw[plane] = av1_num_4x4_wide[planeSz] + 2;
                ph[plane] = av1_num_4x4_high[planeSz] + 2;
                csz += (uint32_t)(pw[plane] * ph[plane]);
            }
            if (!rt_grow(L->rb, (void **)&L->payload, &L->capPayload,
                         L->nPayload + csz, 1))
                return NULL;
            rt->bdOff = L->nPayload + 1;   /* 1-based; 0 = absent */
            uint8_t *dst = L->payload + L->nPayload;
            for (int plane = 0; plane < npl; plane++) {
                int subX = (plane > 0) ? dd->seq.subsampling_x : 0;
                int subY = (plane > 0) ? dd->seq.subsampling_y : 0;
                int r0 = (subBMiR >> subY) - 1;
                int c0 = (subBMiC >> subX) - 1;
                const uint8_t *src =
                    &t->BlockDecoded[plane][r0 + 1][c0 + 1];
                for (int dy = 0; dy < ph[plane]; dy++) {
                    rt_xput(dst, src, (size_t)pw[plane]);
                    dst += pw[plane];
                    src += sizeof t->BlockDecoded[0][0];
                }
            }
            __atomic_fetch_add(&L->nPayload, csz, __ATOMIC_RELAXED);
        }
    }
    /* palette run maps (rare; entropy-built in palette_tokens) */
    if (t->PaletteSizeY > 0 || t->PaletteSizeUV > 0) {
        size_t sz = (t->PaletteSizeY > 0 ? sizeof t->ColorMapY : 0) +
                    (t->PaletteSizeUV > 0 ? sizeof t->ColorMapUV : 0);
        if (!rt_grow(L->rb, (void **)&L->payload, &L->capPayload,
                     L->nPayload + sz, 1))
            return NULL;
        rt->mapOff = L->nPayload + 1;
        if (t->PaletteSizeY > 0) {
            rt_xput(L->payload + L->nPayload, t->ColorMapY,
                    sizeof t->ColorMapY);
            __atomic_fetch_add(&L->nPayload,
                               (uint32_t)sizeof t->ColorMapY,
                               __ATOMIC_RELAXED);
        }
        if (t->PaletteSizeUV > 0) {
            rt_xput(L->payload + L->nPayload, t->ColorMapUV,
                    sizeof t->ColorMapUV);
            __atomic_fetch_add(&L->nPayload,
                               (uint32_t)sizeof t->ColorMapUV,
                               __ATOMIC_RELAXED);
        }
    }
    recon_task_t *slot = rt;   /* the arena slot itself */
    return slot;
}

static void rt_task_end(av1_tile_t *t, recon_task_t *rt) {
    rt_tile_t *L = t->rlog;
    (void)L;
    /* relaxed store (helpers read it post-produced); same thread
     * wrote tuFirst, so the read side needs no annotation */
    __atomic_store_n(&rt->tuCount, L->nTus - rt->tuFirst,
                     __ATOMIC_RELAXED);
    /* v1.0.4-reship: the publication is a single-writer RELEASE
     * STORE, not a locked RMW. Proof through the foundry live-band
     * model, which this change keeps intact end to end:
     *   (1) SINGLE WRITER: nTasks is incremented ONLY here, on this
     *       tile's entropy lane (every call site of rt_task_end is
     *       the producing thread; helpers/rt_run_band/rt_help only
     *       ever LOAD it -- see 5491, 5631, 8849, 9751). No other
     *       thread can interleave an update, so old+1 via a relaxed
     *       load + release store produces the identical monotonic
     *       value stream the fetch_add produced.
     *   (2) ORDERING: the record stores (rt_task_begin's plain
     *       field fills, this tuCount store) must be visible before
     *       the counter value that bounds them. A release store
     *       orders ALL prior stores before itself -- the same edge
     *       the old fence(RELEASE)+RMW pair provided (on x86-TSO the
     *       RMW was also a full barrier; the release store is the
     *       minimal sufficient form, and compiles to a plain mov).
     *   (3) READER SIDE unchanged: live-band readers bound their
     *       walks by RELAXED loads of this counter followed by the
     *       ACQUIRE fence at rt_run_band (5498), which orders their
     *       plain record reads after the bound load. A reader that
     *       observes counter == N thereby observes every record
     *       store sequenced before the N-publication.
     *   (4) RACE DETECTORS: both sides remain __atomic accesses, so
     *       the C11 contract (no data race on the counter itself)
     *       is untouched; the records' plain accesses stay covered
     *       by the produced/published synchronizes-with edges and
     *       the live-band fence pair exactly as before.
     * The locked RMW cost ~20-40 serialized cycles per task on the
     * producer's critical path (1.37% of the i3 sync window); the
     * release store is free. Same published bytes, same values. */
    __atomic_store_n(&L->nTasks,
                     __atomic_load_n(&L->nTasks, __ATOMIC_RELAXED) + 1,
                     __ATOMIC_RELEASE);
}

/* transform_block entropy half: log one TU (called with eob known;
 * pal TUs log even at eob 0 because the replay must re-predict) */
static void rt_log_tu(av1_tile_t *t, int plane, int startX, int startY,
                      int x, int y, int txSz, int pal, int eob, int skip) {
    rt_tile_t *L = t->rlog;
    if (!rt_grow(L->rb, (void **)&L->tus, &L->capTus, L->nTus + 1,
                 sizeof(recon_tu_t)))
        return;
    /* v1.0.4-reship: fill the ARENA SLOT directly -- no 20-byte
     * stack scratch + struct copy. The slot pointer is taken AFTER
     * the rt_grow above (same pattern rt_task_begin uses for the
     * task record), so a realloc of L->tus cannot move it under us;
     * the coeffs/payload rt_grows below touch other arrays. The
     * fill is plain stores by the producing thread, published by
     * the nTus release store at the bottom (same memory-model
     * contract as before: readers pass produced/published ACQUIRE
     * or the live-band bound-load + ACQUIRE fence). Published bytes
     * identical field for field, including the memset zeros. */
    recon_tu_t *tu = &L->tus[L->nTus];
    memset(tu, 0, sizeof *tu);
    tu->startX = (uint16_t)startX;
    tu->startY = (uint16_t)startY;
    tu->x = (uint8_t)x;
    tu->y = (uint8_t)y;
    tu->plane = (uint8_t)plane;
    tu->txSz = (uint8_t)txSz;
    tu->pal = (uint8_t)pal;
    tu->skip = (uint8_t)skip;
    tu->planeTxType = (uint8_t)t->PlaneTxType;
    tu->eob = (uint16_t)eob;
    tu->nrec = 0;                 /* filled below */
    tu->coeffOff = L->nCoeffs;   /* writer-side; ordered by produced */
    if (eob > 0) {
        const uint16_t *scan = get_scan(txSz, t->PlaneTxType);
        if (!rt_grow(L->rb, (void **)&L->coeffs, &L->capCoeffs, L->nCoeffs + eob,
                     sizeof(recon_coeff_t)))
            return;
#ifdef AV1_PRED_DUMP
        if (getenv("RT_COEFFDUMP") && startX < 640 && startY < 128)
            fprintf(stderr, "COEFF T x=%d y=%d eob=%d q0=%d q1=%d q2=%d "
                    "q3=%d ptt=%d\n", startX, startY, eob,
                    (int)t->Quant[0], (int)t->Quant[scan[1]],
                    (int)t->Quant[scan[2]], (int)t->Quant[scan[3]],
                    t->PlaneTxType);
#endif
        /* the counter accumulates in a register and the
         * atomic add happens ONCE per TU, not once per coefficient --
         * the boss census paid a locked RMW per coeff (~250K/frame)
         * for a counter only this lane ever writes mid-production.
         * Same cells, same store order, same final nCoeffs; reads of
 * un-produced records stay gated by the produced/published
         * pair exactly as before (the per-element value only ever
         * became visible under the same publication). */
        uint32_t nc = L->nCoeffs;
        /* walk the coeffs() nonzero list backward --
         * that IS forward scan order -- instead of re-walking
         * scan[0..eob) and re-testing Quant. The records are the
 * same (pos, val) pairs in the same order produced:
         * nzlist holds exactly the positions whose level decoded
         * nonzero, and their Quant cells still hold the signed
         * values (the release has not run yet at this site --
         * transform_block calls rt_log_tu BEFORE coeffs_release).
         * The pval==0 belt stays for the 20-bit-mask golomb wrap
         * corner (a masked level of 0 on a corrupt stream), which
         * the old walk would also have skipped. */
        for (int i = t->nz - 1; i >= 0; i--) {
            int ppos = t->nzlist[i];
            int pval = t->Quant[ppos];
            if (pval == 0) continue;
            L->coeffs[nc].pos = (uint16_t)ppos;
            L->coeffs[nc].val = pval;
            nc++;
        }
        tu->nrec = (uint16_t)(nc - L->nCoeffs);
        /* fix: the plain record stores above must be ordered
         * before this publication RMW. The old relaxed-atomic
         * record stores were compiler barriers in practice; plain
         * stores are not, and the foundry's live-band readers bound
         * their walks by these counters (the boss native run
         * segfaulted without this fence -- a torn record reached
         * recon_block). RELEASE fence: orders all prior stores,
         * compiles to nothing on x86 (TSO already orders stores;
         * only the compiler was free to sink them). */
        /* v1.0.4-reship: single-writer release store (see the
         * proof in rt_task_end): nCoeffs is updated ONLY on this
         * lane (the register `nc` already holds the post-count),
         * the record stores above are ordered by the release, and
         * the live-band readers' bound loads + ACQUIRE fence see
         * them no later than the counter. Replaces the locked RMW
         * (~20-40 serialized cycles per TU with coefficients). */
        __atomic_store_n(&L->nCoeffs, nc, __ATOMIC_RELEASE);
    }
    /* memory model: the record stores above (coeff pairs
     * and this slot's field fills) are PLAIN accesses on this thread, made
     * before rt_tile_end()'s produced/published RELEASE stores; every
     * replay reader passes the produced/published ACQUIRE loads
     * (rt_run_band / rt_help's claim path) before touching any record
     * -- a C11 synchronizes-with edge that orders them, so the plain
 * accesses are race-free. The per-element relaxed atomics the 
     * pass used annotate the same edge for race detectors but forbid
     * the compiler from fusing the (pos,val) pair into one 8-byte
     * store or the 20-byte TU record into SSE copies; the cold
     * payload paths (palette/warp/BlockDecoded) keep rt_xput/rt_xget.
     * Published bytes are identical, field for field. */
    /* v1.0.4-reship: single-writer release store for nTus (the
     * full proof is in rt_task_end's comment; same shape as the
     * nCoeffs publication above). No struct copy: the slot was
     * filled in place by the direct-fill change at the top. Frees
     * one locked RMW per TU on the producer's critical path. */
    __atomic_store_n(&L->nTus,
                     __atomic_load_n(&L->nTus, __ATOMIC_RELAXED) + 1,
                     __ATOMIC_RELEASE);
}

/* ---------------- recon replay ---------------- */

static void compute_prediction(av1_tile_t *t);

/* Load the task's scalars + payloads into the worker's template tile
 * context, run compute_prediction, then replay the TUs. The template
 * is a persistent per-thread av1_tile_t: its scratch arrays (Quant /
 * Dequant / Residual / CmpMask / ColorMap / BlockDecoded) are owned
 * by this thread; the Quant zero-invariant is maintained by zeroing
 * the scattered slots after each TU (same invariant coeffs_release
 * maintains on the entropy side). */
#ifdef AV1_PRED_DUMP
/* debug: hash the seed region (x 1830..1870, y 636..648) */
static unsigned long long rt_seed_hash(av1dec_t *d) {
    unsigned long long h = 1469598103934665603ULL;
    for (int y = 636; y < 648; y++)
        for (int x = 1830; x < 1870; x++) {
            h ^= d->cur[0][(size_t)y * d->y_stride + x];
            h *= 1099511628211ULL;
        }
    return h;
}
#endif

static void recon_block(av1_tile_t *wt, const recon_task_t *rt_in,
                        rt_tile_t *L) {
    /* snapshot the arena record into thread-private storage
     * (the body below reads the private copy -- the arena record is
     * strictly read-only in the replay, verified by audit, so a lost
 * write-back is impossible by construction). plain
     * struct copy -- this reader runs post-acquire (rt_run_band /
     * rt_help's produced/published gates), so the copy is ordered
     * against the writer's plain stores; the per-u32 atomic loads
     * forbade the SSE copies the ~236-byte snapshot wants. */
    recon_task_t rt_snap_;
    rt_snap_ = *rt_in;
    const recon_task_t *rt = &rt_snap_;
#ifdef AV1_PRED_DUMP
    unsigned long long seed_before = 0;
    int seed_watch = 0;
    if (getenv("RT_SEEDWATCH") && wt->d->frame_counter == 17) {
        seed_before = rt_seed_hash(wt->d);
        seed_watch = 1;
    }
#endif
    wt->MiRow = rt->MiRow; wt->MiCol = rt->MiCol; wt->MiSize = rt->MiSize;
    wt->bw4 = rt->bw4; wt->bh4 = rt->bh4;
    wt->HasChroma = rt->HasChroma;
    wt->AvailU = rt->AvailU; wt->AvailL = rt->AvailL;
    wt->AvailUChroma = rt->AvailUChroma; wt->AvailLChroma = rt->AvailLChroma;
    wt->YMode = rt->YMode; wt->UVMode = rt->UVMode;
    wt->AngleDeltaY = rt->AngleDeltaY; wt->AngleDeltaUV = rt->AngleDeltaUV;
    wt->use_filter_intra = rt->use_filter_intra;
    wt->filter_intra_mode = rt->filter_intra_mode;
    wt->is_inter = rt->is_inter; wt->skip = rt->skip;
    wt->segment_id = rt->segment_id; wt->Lossless = rt->Lossless;
    wt->TxSize = rt->TxSize;
    wt->CurrentQIndex = rt->CurrentQIndex;
    wt->RefFrame[0] = rt->RefFrame[0]; wt->RefFrame[1] = rt->RefFrame[1];
    wt->Mv[0] = rt->Mv[0]; wt->Mv[1] = rt->Mv[1];
    wt->PaletteSizeY = rt->PaletteSizeY; wt->PaletteSizeUV = rt->PaletteSizeUV;
    if (rt->palColorsOff) {
        const uint8_t *pc =
            __atomic_load_n(&L->payload, __ATOMIC_RELAXED)
                + rt->palColorsOff - 1;
        if (rt->PaletteSizeY > 0) {
            rt_xget(wt->palette_colors_y, pc, sizeof wt->palette_colors_y);
            pc += sizeof wt->palette_colors_y;
        }
        if (rt->PaletteSizeUV > 0) {
            rt_xget(wt->palette_colors_u, pc, sizeof wt->palette_colors_u);
            pc += sizeof wt->palette_colors_u;
            rt_xget(wt->palette_colors_v, pc, sizeof wt->palette_colors_v);
        }
    }
    wt->CflAlphaU = rt->CflAlphaU; wt->CflAlphaV = rt->CflAlphaV;
    wt->motion_mode = rt->motion_mode;
    wt->interintra = rt->interintra;
    wt->interintra_mode = rt->interintra_mode;
    wt->wedge_interintra = rt->wedge_interintra;
    wt->wedge_index = rt->wedge_index; wt->wedge_sign = rt->wedge_sign;
    wt->compound_type = rt->compound_type;
    wt->comp_group_idx = rt->comp_group_idx;
    wt->compound_idx = rt->compound_idx; wt->mask_type = rt->mask_type;
    wt->interp_filter[0] = rt->interp_filter[0];
    wt->interp_filter[1] = rt->interp_filter[1];
    wt->use_intrabc = rt->use_intrabc;
    wt->warp_num_samples = rt->warp_num_samples;
    if (rt->warpOff)
        rt_xget(wt->warp_cand_list,
                __atomic_load_n(&L->payload, __ATOMIC_RELAXED)
                    + rt->warpOff - 1,
                sizeof wt->warp_cand_list);
    memcpy(wt->LocalWarpParams, rt->LocalWarpParams,
           sizeof wt->LocalWarpParams);
    wt->MaxLumaW = rt->MaxLumaW; wt->MaxLumaH = rt->MaxLumaH;
    wt->LocalValid = 0;
    if (rt->bdOff) {
        /* windowed BlockDecoded restore (see rt_task_begin).
         * Row copies into the bordered window; every cell this task's
         * replay can read is overwritten, stale bits from a previous
         * task outside the window are never read (read sites are
         * confined to the window by construction). */
        const uint8_t *src =
            __atomic_load_n(&L->payload, __ATOMIC_RELAXED) + rt->bdOff - 1;
        int sbM = wt->d->seq.use_128x128_superblock ? 31 : 15;
        int subBMiR = rt->MiRow & sbM, subBMiC = rt->MiCol & sbM;
        int npl = 1 + rt->HasChroma * 2;
        for (int plane = 0; plane < npl; plane++) {
            int planeSz = get_plane_residual_size(wt->d, rt->MiSize, plane);
            int pw = av1_num_4x4_wide[planeSz] + 2;
            int ph = av1_num_4x4_high[planeSz] + 2;
            int subX = (plane > 0) ? wt->d->seq.subsampling_x : 0;
            int subY = (plane > 0) ? wt->d->seq.subsampling_y : 0;
            int r0 = (subBMiR >> subY) - 1;
            int c0 = (subBMiC >> subX) - 1;
            uint8_t *dst = &wt->BlockDecoded[plane][r0 + 1][c0 + 1];
            for (int dy = 0; dy < ph; dy++) {
                rt_xget(dst, src, (size_t)pw);
                src += pw;
                dst += sizeof wt->BlockDecoded[0][0];
            }
        }
    }
    if (rt->mapOff) {
        const uint8_t *p =
            __atomic_load_n(&L->payload, __ATOMIC_RELAXED)
                + rt->mapOff - 1;
        if (rt->PaletteSizeY > 0) {
            rt_xget(wt->ColorMapY, p, sizeof wt->ColorMapY);
            p += sizeof wt->ColorMapY;
        }
        if (rt->PaletteSizeUV > 0)
            rt_xget(wt->ColorMapUV, p, sizeof wt->ColorMapUV);
    }

    /* inter/interintra prediction (intra is per-TU below) */
    compute_prediction(wt);
#ifdef AV1_PRED_DUMP
    if (getenv("RT_BLK") && wt->d->frame_counter == 17 && rt->MiRow == 0 &&
        rt->MiCol == 128) {
        fprintf(stderr, "BLKDUMP T mv=(%d,%d) rf=%d,%d ifil=%d,%d pred:\n",
                rt->Mv[0].row, rt->Mv[0].col, rt->RefFrame[0],
                rt->RefFrame[1], rt->interp_filter[0], rt->interp_filter[1]);
        for (int y = 0; y < 4; y++) {
            for (int x = 0; x < 16; x++)
                fprintf(stderr, " %d", wt->d->cur[0][(size_t)y *
                                      wt->d->y_stride + 512 + x]);
            fprintf(stderr, "\n");
        }
        unsigned long long _h = 1469598103934665603ULL;
        for (int y = 0; y < 128; y++)
            for (int x = 0; x < 128; x++) {
                _h ^= wt->d->cur[0][(size_t)y * wt->d->y_stride + 512 + x];
                _h *= 1099511628211ULL;
            }
        fprintf(stderr, " FULLHASH=%016llx\n", _h);
    }
#endif

    /* TU replay: mirrors transform_block's recon half op-for-op */
    av1dec_t *d = wt->d;
    int sbMask = d->seq.use_128x128_superblock ? 31 : 15;
    for (uint32_t k = 0; k < rt->tuCount; k++) {
        recon_tu_t tu_snap_;
        /* plain 20-byte copy (post-acquire; see recon_block) */
        tu_snap_ = __atomic_load_n(&L->tus, __ATOMIC_RELAXED)
                     [rt->tuFirst + k];
        const recon_tu_t *tu = &tu_snap_;
        int plane = tu->plane, txSz = tu->txSz;
        int startX = tu->startX, startY = tu->startY;
        int subX = (plane > 0) ? d->seq.subsampling_x : 0;
        int subY = (plane > 0) ? d->seq.subsampling_y : 0;
        int row = (startY << subY) >> AV1_MI_SIZE_LOG2;
        int col = (startX << subX) >> AV1_MI_SIZE_LOG2;
        int subBlockMiRow = row & sbMask;
        int subBlockMiCol = col & sbMask;
        int stepX = av1_tx_width[txSz] >> AV1_MI_SIZE_LOG2;
        int stepY = av1_tx_height[txSz] >> AV1_MI_SIZE_LOG2;
        wt->PlaneTxType = tu->planeTxType;
        /* transform_block's pred section runs ONLY for !is_inter
         * blocks (inter prediction already ran in compute_prediction;
         * re-predicting inter TUs with the intra path would overwrite
 * the MC prediction -- the seed-region bug). */
        if (!rt->is_inter) {
        if (tu->pal) {
            predict_palette(wt, plane, startX, startY, tu->x, tu->y, txSz);
        } else {
            int isCfl = (plane > 0 && wt->UVMode == AV1_UV_CFL_PRED);
            int mode;
            if (plane == 0) mode = wt->YMode;
            else mode = isCfl ? AV1_DC_PRED : wt->UVMode;
            int log2W = av1_tx_width_log2[txSz];
            int log2H = av1_tx_height_log2[txSz];
            g_ictx.angle_delta_y = wt->AngleDeltaY;
            g_ictx.angle_delta_uv = wt->AngleDeltaUV;
            g_ictx.use_filter_intra = wt->use_filter_intra;
            g_ictx.filter_intra_mode = wt->filter_intra_mode;
            g_ictx.mi_row = wt->MiRow;
            g_ictx.mi_col = wt->MiCol;
            g_ictx.avail_u = wt->AvailU;
            g_ictx.avail_l = wt->AvailL;
            g_ictx.avail_u_chroma = wt->AvailUChroma;
            g_ictx.avail_l_chroma = wt->AvailLChroma;
            int haveLeft = (plane == 0 ? wt->AvailL : wt->AvailLChroma) ||
                           tu->x > 0;
            int haveAbove = (plane == 0 ? wt->AvailU : wt->AvailUChroma) ||
                            tu->y > 0;
            int haveAboveRight =
                wt->BlockDecoded[plane][(subBlockMiRow >> subY) - 1 + 1]
                                  [(subBlockMiCol >> subX) + stepX + 1];
            int haveBelowLeft =
                wt->BlockDecoded[plane][(subBlockMiRow >> subY) + stepY + 1]
                                  [(subBlockMiCol >> subX) - 1 + 1];
#ifdef AV1_PRED_DUMP
            if (getenv("RT_GATES") && wt->MiRow == 24 && wt->MiCol == 344 &&
                plane == 0)
                fprintf(stderr, "GATE T tu %d,%d gates=%d%d%d%d\n",
                        tu->x, tu->y, haveLeft, haveAbove, haveAboveRight,
                        haveBelowLeft);
#endif
            AV1_PROF_ENTER(AV1_PROF_INTRA);
            av1_predict_intra(wt, plane, startX, startY, haveLeft, haveAbove,
                              haveAboveRight, haveBelowLeft, mode,
                              log2W, log2H, &g_ictx);
            AV1_PROF_LEAVE();
            if (isCfl) {
                AV1_PROF_ENTER(AV1_PROF_CFL);
                av1_predict_chroma_from_luma(
                    wt, plane, startX, startY, txSz,
                    plane == 1 ? wt->CflAlphaU : wt->CflAlphaV,
                    wt->MaxLumaW, wt->MaxLumaH);
                AV1_PROF_LEAVE();
            }
        }
        if (plane == 0) {
            wt->MaxLumaW = startX + stepX * 4;
            wt->MaxLumaH = startY + stepY * 4;
        }
        }
        if (tu->nrec > 0) {
            /* scatter the captured NONZERO coefficients into the
             * (zeroed) Quant scratch, reconstruct, zero the slots
 * back ( the record count is nrec; the implicit
             * zeros need no records -- the scratch is zero-invariant
             * outside the scattered slots) */
            const recon_coeff_t *cf =
                __atomic_load_n(&L->coeffs, __ATOMIC_RELAXED)
                    + tu->coeffOff;
            /* plain loads -- post-acquire (see recon_block);
            * the pair often fuses into one 8-byte load */
            uint32_t orpos = 0;
            for (int c = 0; c < tu->nrec; c++) {
                wt->Quant[cf[c].pos] = cf[c].val;
                orpos |= (uint32_t)cf[c].pos;
            }
            /* same row bound as coeffs() publishes for the
             * inline path (OR of the positions, shifted by log2 tw) */
            {
                int ltw = av1_tx_width_log2[txSz];
                if (ltw > 5) ltw = 5;
                wt->dq_rows = (int)(orpos >> ltw) + 1;
            }
            AV1_PROF_ENTER(AV1_PROF_RECON);
            reconstruct(wt, plane, startX, startY, txSz);
            AV1_PROF_LEAVE();
            for (int c = 0; c < tu->nrec; c++)
                wt->Quant[cf[c].pos] = 0;
        }
        /* template BlockDecoded: same-block later TUs must see this
         * TU's bit (the inline path fills it at transform_block's
         * tail before the next TU of the same block predicts).
 * the fill is UNCONDITIONAL -- the inline tail
         * sits OUTSIDE the !skip region (it is the last statement of
         * transform_block), so inline skip TUs DO set their BD bits,
         * and any later TU whose haveAboveRight/haveBelowLeft window
         * reaches a same-block skip TU's cells must see the bit set.
         * The old `if (!tu->skip)` mirror of a stale comment left
         * those bits clear in the replay -> deterministic prediction
         * divergence (the LOVELYCAVITY f~1381 deblock-stage,
         * band-boundary signature). Skip TUs have eob=0, so the
         * coeffs scatter/reconstruct above stays a no-op for them;
         * the fill below is the only extra work. */
        sx_fill_rect(&wt->BlockDecoded[plane][(subBlockMiRow >> subY) + 1]
                                    [(subBlockMiCol >> subX) + 1],
                     sizeof wt->BlockDecoded[0][0], 1, stepX, stepY);
    }
#ifdef AV1_PRED_DUMP
    if (seed_watch) {
        unsigned long long seed_after = rt_seed_hash(d);
        if (seed_after != seed_before)
            fprintf(stderr, "SEEDWRITE r=%d c=%d inter=%d mm=%d ibc=%d "
                    "pal=%d warp=%d sz=%d\n", rt->MiRow, rt->MiCol,
                    rt->is_inter, rt->motion_mode, rt->use_intrabc,
                    rt->PaletteSizeY, rt->motion_mode == 2, rt->MiSize);
    }
    if (getenv("RT_TASKHASH") && d->frame_counter == atoi(getenv("RT_FC") ?: "17")) {
        int bw = 4 * rt->bw4, bh = 4 * rt->bh4;
        int bx = rt->MiCol * AV1_MI_SIZE, by = rt->MiRow * AV1_MI_SIZE;
        unsigned long long h = 1469598103934665603ULL;
        for (int y = 0; y < bh; y++)
            for (int x = 0; x < bw; x++) {
                h ^= d->cur[0][(size_t)(by + y) * d->y_stride + bx + x];
                h *= 1099511628211ULL;
            }
        fprintf(stderr, "TASKHASH T r=%d c=%d inter=%d ymode=%d comp=%d "
                "ctype=%d mm=%d ii=%d pal=%d ibc=%d warp=%d sz=%d h=%016llx "
                "tu=%d p0=%d,%d,%d p32=%d,%d,%d p64=%d,%d,%d p96=%d,%d,%d\n",
                rt->MiRow, rt->MiCol, rt->is_inter, rt->YMode,
                rt->RefFrame[1] > 0, rt->compound_type, rt->motion_mode,
                rt->interintra, rt->PaletteSizeY, rt->use_intrabc,
                rt->motion_mode == 2, rt->MiSize, h, (int)rt->tuCount,
                d->cur[0][bx], d->cur[0][bx+32], d->cur[0][bx+64],
                d->cur[0][(size_t)32*d->y_stride+bx],
                d->cur[0][(size_t)32*d->y_stride+bx+32],
                d->cur[0][(size_t)32*d->y_stride+bx+64],
                d->cur[0][(size_t)64*d->y_stride+bx],
                d->cur[0][(size_t)64*d->y_stride+bx+32],
                d->cur[0][(size_t)64*d->y_stride+bx+64],
                d->cur[0][(size_t)96*d->y_stride+bx],
                d->cur[0][(size_t)96*d->y_stride+bx+32],
                d->cur[0][(size_t)96*d->y_stride+bx+64]);
    }
#endif
}

/* process one claimed band of one tile */
static void rt_run_band(av1_tile_t *wt, rt_tile_t *L, int band) {
    /* reader-side loads are atomic-relaxed: the entropy writer's
     * appends are ordered by the produced release-store (rt_tile_end)
     * against the claim path's acquire-load; the atomics annotate the
     * cross-thread accesses so race detectors see the contract.
     * Values identical. */
    uint32_t b0 = __atomic_load_n(&L->bandFirst[band],
                                  __ATOMIC_RELAXED);
    uint32_t prod = __atomic_load_n(&L->produced, __ATOMIC_ACQUIRE);
    uint32_t b1 = (band + 1 < prod)
                      ? __atomic_load_n(&L->bandFirst[band + 1],
                                        __ATOMIC_RELAXED)
                      : __atomic_load_n(&L->nTasks, __ATOMIC_RELAXED);
    /* fix (reader side): the records this loop reads are now
     * written with PLAIN stores on the entropy thread (published by
     * the release-fence + RMW pairs above). This acquire fence
     * keeps the compiler from hoisting those plain record loads
     * above the bound loads -- the mirror of the writer-side
     * fences, free on x86. */
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    /* template bounds: compute_prediction's is_inside checks and the
     * mi-grid neighbor reads are tile-relative */
    wt->MiRowStart = __atomic_load_n(&L->MiRowStart, __ATOMIC_RELAXED);
    wt->MiRowEnd = __atomic_load_n(&L->MiRowEnd, __ATOMIC_RELAXED);
    wt->MiColStart = __atomic_load_n(&L->MiColStart, __ATOMIC_RELAXED);
    wt->MiColEnd = __atomic_load_n(&L->MiColEnd, __ATOMIC_RELAXED);
    /* exact-edge cache: nothing to rebind in the final round -- the
     * shadows are decoder-global direct-mapped buffers. */
    recon_task_t *tasks = __atomic_load_n(&L->tasks, __ATOMIC_RELAXED);
    /* r25 -- this band's ABSOLUTE wall deadline: a LOCAL stamp (NOT
     * the tile's unit_t0, which the entropy phase stamped and which
     * may be arbitrarily stale by recon time on a gated node).  A
     * band is a bounded task set; ten seconds of wall time is a
     * wedge by definition, whatever the global progress clock says
     * (the partial-wedge shape keeps it alive). */
    long long band_t0 = av1_progress_now_ms();
    for (uint32_t i = b0; i < b1; i++) {
        /* the replay can wedge on garbage task records (the
         * post-jump desync class). Stamped per task; a wedged replay
         * drains out through the watchdog with the tile errored. */
        if ((i & 63) == 0) {
            extern int av1_progress_dead(void);
            if (av1_progress_dead() ||
                av1_progress_now_ms() - band_t0 > 10000) {
                __atomic_store_n(&L->error, 1, __ATOMIC_RELAXED);
                wt->d->err = 1;
                return;
            }
        }
        recon_block(wt, &tasks[i], L);
    }
    av1_progress_stamp();   /* band completed = progress */
#ifdef AV1_PRED_DUMP
    if (getenv("RT_BANDHASH")) {
        extern int av1_rt_dont_hash;   /* set by the caller to skip the
                                        * placeholder pass */
        if (!av1_rt_dont_hash) {
            av1dec_t *d = wt->d;
            int r = L->MiRowStart + band *
                    ((d->seq.use_128x128_superblock ? 32 : 16));
            int sbp4 = d->seq.use_128x128_superblock ? 32 : 16;
            unsigned long long h = 1469598103934665603ULL;
            int y0 = r * AV1_MI_SIZE, y1 = y0 + sbp4 * AV1_MI_SIZE;
            if (y1 > d->h) y1 = d->h;   /* DFD: pixel-domain clamp */
            int x0 = L->MiColStart * AV1_MI_SIZE,
                x1 = L->MiColEnd * AV1_MI_SIZE;
            for (int y = y0; y < y1; y++)
                for (int x = x0; x < x1; x++) {
                    h ^= d->cur[0][(size_t)y * d->y_stride + x];
                    h *= 1099511628211ULL;
                }
            fprintf(stderr, "BANDHASH T fc=%d obu=%d tile=[%d,%d) r=%d "
                    "h=%016llx\n", d->frame_counter, d->obu_seq,
                    L->MiColStart, L->MiColEnd, r, h);
        }
    }
#endif
    /* release-store: band+1 done; orders this band's pixel writes for
     * the next band's intra-edge reads (and the group's completion) */
    __atomic_store_n(&L->done, (uint32_t)band + 1, __ATOMIC_RELEASE);
}

/* help loop: claim claimable bands of any published tile until every
 * band of every tile of the group is done. `nt` = tiles in the group
 * (the caller passes how many exist so far; sequential callers pass
 * the count that can grow -- the loop exits when all CURRENT tiles'
 * bands are done AND those tiles are published).
 *
 * GROUP PHASE FENCE (fence != 0): recon band claims wait until EVERY
 * tile of the current group has finished phase 1 (nPublished ==
 * nTiles). The task-split's original overlap -- replaying published
 * tiles' bands while other tiles of the SAME group are still in
 * phase 1 -- left a narrow window where a replay's mi-grid reads
 * (compute_prediction's candidate scan) and arena snapshots could
 * interleave with a concurrent tile's phase-1 grid fills / task
 * appends (TSan-proven on the multi-tile corpus; the field read:
 * nondeterministic seek-landing corruption, "parts of the frame as
 * white/black static", unreproducible on a quiet box, ~2/6 under
 * contention). With the fence, no phase-1 write is live while any
 * replay runs, by construction -- the class dies. Sequential callers
 * pass fence=0: one thread means phase 1 and replay cannot interleave
 * anyway, and the tile-by-tile replay locality is kept. */
static void rt_help(av1_tile_t *wt, int nt, int fence);
/* ---- good-citizen adaptive backoff policy ----
 * The spin loop absorbs producer jitter at zero syscall cost,
 * but a helper that stays claim-starved for many rounds is dead
 * weight at ITS LADDER PRIORITY: during CRIT/EMERG (ABOVE_NORMAL /
 * HIGHEST) a pause-spinning worker steals a whole core from the
 * foreground app -- the exact anti-citizenship the ladder exists to
 * prevent -- while the spin buys nothing (the bands it waits for are
 * produced by another thread that now has FEWER cycles). After
 * TP_SPIN_WAKE barren scan rounds the helper yields the core instead
 * (SwitchToThread / sched_yield: reschedules any ready thread on this
 * core, returns immediately when nothing is runnable -- wake latency
 * when a band appears stays scheduler-speed, never a timer tick).
 * Any claim resets the counter, so an idle box (claims arrive within
 * a round or two) never pays a syscall. Knobs: unset = adaptive;
 * BRAN_TP_SPIN=0 = pure spin ( twin); 2 = yield every round
 * (stress twin). Init is OWNER-side before the dispatch posts; the
 * semaphore hand-off publishes the value to the workers (no worker
 * ever writes it -- the lazy-getenv TSan lesson). */
#define TP_SPIN_WAKE 4
static int tp_spin_mode_v = 1;   /* 0 spin-only, 1 adaptive, 2 yield-always */
static void tp_spin_mode_init(void) {
    /* owner thread only (dispatch paths below); idempotent */
    static int done;
    if (done) return;
    done = 1;
    const char *e = getenv("BRAN_TP_SPIN");
    if (e && *e) {
        int v = atoi(e);
        if (v == 0 || v == 2) tp_spin_mode_v = v;
    }
}

/* ---- backoff policy (EXTRACT-MARK BEGIN) ---- */
/* barren = consecutive scan rounds with no claimable work.
 * Returns 1 when this round should yield the core, 0 when it should
 * pause-spin. Pure function of (mode, barren) for the host twin. */
static int tp_backoff_yield(int barren) {
    if (tp_spin_mode_v == 0) return 0;   /* twin: pure spin */
    if (tp_spin_mode_v == 2) return 1;   /* twin: yield every round */
    return barren >= TP_SPIN_WAKE;       /* adaptive */
}
/* ---- backoff policy (EXTRACT-MARK END) ---- */

static void rt_help(av1_tile_t *wt, int nt, int fence) {
    int barren = 0;   /* rounds since the last successful claim */
    { extern volatile int g_av1_site; g_av1_site = 40; }
    if (!wt->d->rtboard || wt->d->rtboard->nTiles == 0) return;
    /* ABSOLUTE wait cap in addition to the progress watchdog --
     * a livelock (filter jobs completing forever while a desynced
     * board's all_done can never satisfy) keeps the progress clock
     * alive, so progress alone cannot bound this loop. A legit drain
     * is ms-scale; ten seconds is a wedge by definition. */
    long long t_enter = av1_progress_now_ms();
    for (;;) {
        if (barren > 4096) {
            if (av1_progress_dead() ||
                av1_progress_now_ms() - t_enter > 10000) {
                for (int i = 0; i < nt; i++) {
                    rt_tile_t *L = &wt->d->rtboard->tile[i];
                    if (!__atomic_load_n(&L->error, __ATOMIC_RELAXED))
                        __atomic_store_n(&L->error, 1,
                                         __ATOMIC_RELAXED);
                }
                wt->d->err = 1;
                break;
            }
            barren = 0;
        }
        /* the group phase fence, re-evaluated EVERY round: while any
         * tile of the current group is still in phase 1, recon claims
         * are closed and the group cannot read all-done (a helper
         * that exits early would leave bands unreplayed -- the
         * deterministic-corruption shape). */
        int fence_closed =
            fence &&
            __atomic_load_n(&wt->d->rtboard->nPublished,
                            __ATOMIC_ACQUIRE) < wt->d->rtboard->nTiles;
        int all_done = !fence_closed;
        int progressed = 0;   /* any claim this scan round */
        if (!fence_closed)
        for (int i = 0; i < nt; i++) {
            rt_tile_t *L = &wt->d->rtboard->tile[i];
            if (__atomic_load_n(&L->error, __ATOMIC_RELAXED)) continue;
            int pub = __atomic_load_n(&L->published, __ATOMIC_ACQUIRE);
            uint32_t prod = __atomic_load_n(&L->produced, __ATOMIC_ACQUIRE);
            /* nBands/bandFirst/nTasks are ordered by the produced /
             * published acquire loads above (phase-1 release-stores);
             * a stale nBands is safe: claims are bounded by produced,
             * and termination is guarded by published) */
            uint32_t nb = (uint32_t)__atomic_load_n(
                &L->nBands, __ATOMIC_RELAXED);
            uint32_t dn = __atomic_load_n(&L->done, __ATOMIC_ACQUIRE);
            if (dn < nb || !pub) all_done = 0;
            for (;;) {
                uint32_t b = __atomic_load_n(&L->cursor, __ATOMIC_ACQUIRE);
                if (b >= prod || b >= nb) break;
                if (b > 0) {
                    uint32_t dprev =
                        __atomic_load_n(&L->done, __ATOMIC_ACQUIRE);
                    if (dprev < b) break;
                }
                if (__sync_bool_compare_and_swap(&L->cursor, b, b + 1)) {
                    rt_run_band(wt, L, (int)b);
                    progressed = 1;
                    /* re-read produced: the phase-1 worker may have
                     * published more bands while we were busy */
                    prod = __atomic_load_n(&L->produced, __ATOMIC_ACQUIRE);
                }
            }
        }
        /* LF pipeline bands interleave with recon claims; the
         * hook is armed only while a split-enabled group is in flight.
         * nt bounds both the board scan and the LF band relevance:
         * sequential callers reach here with fewer tiles than the
         * group holds (decoded so far), and bands over the remaining
         * tiles' rows must neither block the exit nor be claimed. */
        if (av1_rt_lfhook) av1_rt_lfhook(wt->d, nt);
        if (all_done &&
            (!av1_rt_lfhook || !av1_lfpipe_pending(wt->d, nt))) break;
        /* nothing claimable right now. adaptive backoff: a short
         * pause-spin absorbs producer jitter; a claim-starved helper
         * yields the core instead of burning it at ladder priority
         * (see the policy block above). */
        if (progressed) barren = 0;
        else barren++;
        if (tp_backoff_yield(barren)) {
#ifdef _WIN32
            SwitchToThread();
#else
            sched_yield();
#endif
        } else {
            for (volatile int spin = 0; spin < 64; spin++) {
#if defined(__x86_64__) || defined(__i386__)
                __builtin_ia32_pause();
#endif
            }
        }
    }
}

/* rows [r0,r1) reconstructed per the CURRENT board: every tile
 * whose row range intersects must have its covering bands done
 * (done is a per-tile prefix counter over SB-row bands). Tiles not
 * yet claimed by a worker carry dispatch-initialized geometry with
 * done == 0, so their rows correctly read as not-ready.
 *
 * lag: extra recon bands that must ALSO be done beyond the covering
 * band. The LF pipeline's pass0 needs lag=1: recon band b+1 READS
 * band b's bottom rows (intra above-neighbors of its top blocks)
 * while they are still unfiltered, so filtering them under a live
 * recon reader corrupts the prediction input (the frame-27 sosorry
 * pooled divergence). The lag is capped at the tile's band count
 * (the last band has no successor). */
int av1_rt_rows_done(av1dec_t *d, int r0, int r1, int nt, int lag) {
    if (!d->rtboard) return 0;
    if (nt > d->rtboard->nTiles) nt = d->rtboard->nTiles;
    int sbMi = d->seq.use_128x128_superblock ? 32 : 16;
    for (int i = 0; i < nt; i++) {
        rt_tile_t *L = &d->rtboard->tile[i];
        if (__atomic_load_n(&L->error, __ATOMIC_RELAXED)) continue;
        if (L->MiRowStart >= r1 || L->MiRowEnd <= r0) continue;
        int hi = L->MiRowEnd < r1 ? L->MiRowEnd : r1;
        int nbTile = (L->MiRowEnd - L->MiRowStart + sbMi - 1) / sbMi;
        int need = (hi - L->MiRowStart + sbMi - 1) / sbMi + lag;
        if (need > nbTile) need = nbTile;
        if ((int)__atomic_load_n(&L->done, __ATOMIC_ACQUIRE) < need)
            return 0;
    }
    return 1;
}

/* ------------------------------------------------------------------ */
/* Compute prediction (5.11.33)                                        */
/* ------------------------------------------------------------------ */
static void compute_prediction(av1_tile_t *t) {
    av1dec_t *d = t->d;
    int sbMask = d->seq.use_128x128_superblock ? 31 : 15;
    int subBlockMiRow = t->MiRow & sbMask;
    int subBlockMiCol = t->MiCol & sbMask;
    int nplanes = 1 + t->HasChroma * 2;
    for (int plane = 0; plane < nplanes; plane++) {
        int planeSz = get_plane_residual_size(d, t->MiSize, plane);
        int num4x4W = av1_num_4x4_wide[planeSz];
        int num4x4H = av1_num_4x4_high[planeSz];
        int subX = (plane > 0) ? d->seq.subsampling_x : 0;
        int subY = (plane > 0) ? d->seq.subsampling_y : 0;
        int baseX = (t->MiCol >> subX) * AV1_MI_SIZE;
        int baseY = (t->MiRow >> subY) * AV1_MI_SIZE;
        int candRow = (t->MiRow >> subY) << subY;
        int candCol = (t->MiCol >> subX) << subX;

        int IsInterIntra = (t->is_inter && t->RefFrame[1] == AV1_INTRA_FRAME);
        if (IsInterIntra) {
            int mode;
            switch (t->interintra_mode) {
            case 0: mode = AV1_DC_PRED; break;
            case 1: mode = AV1_V_PRED; break;
            case 2: mode = AV1_H_PRED; break;
            default: mode = AV1_SMOOTH_PRED; break;
            }
            int log2W = AV1_MI_SIZE_LOG2 + av1_mi_width_log2[planeSz];
            int log2H = AV1_MI_SIZE_LOG2 + av1_mi_height_log2[planeSz];
            g_ictx.angle_delta_y = 0;
            g_ictx.angle_delta_uv = 0;
            g_ictx.use_filter_intra = 0;
            g_ictx.mi_row = t->MiRow;
            g_ictx.mi_col = t->MiCol;
            g_ictx.avail_u = t->AvailU;
            g_ictx.avail_l = t->AvailL;
            g_ictx.avail_u_chroma = t->AvailUChroma;
            g_ictx.avail_l_chroma = t->AvailLChroma;
            AV1_PROF_ENTER(AV1_PROF_INTRA);
            /* DFD v3: predict at the block's NATIVE geometry,
             * pred-only (no plane fold / strips); preload the v3
             * scratch so the inter blend reads the true native
             * intra pred as pred1. */
            int v3ii = (d->fit_sh && d->dfd_v3)
                     || av1_dfd_v10_plane(d, plane);
            if (v3ii) d->dfd3_nostore = 1;
            av1_predict_intra(t, plane, baseX, baseY,
                              plane == 0 ? t->AvailL : t->AvailLChroma,
                              plane == 0 ? t->AvailU : t->AvailUChroma,
                              t->BlockDecoded[plane]
                                  [(subBlockMiRow >> subY) - 1 + 1]
                                  [(subBlockMiCol >> subX) + num4x4W + 1],
                              t->BlockDecoded[plane]
                                  [(subBlockMiRow >> subY) + num4x4H + 1]
                                  [(subBlockMiCol >> subX) - 1 + 1],
                              mode, log2W, log2H, &g_ictx);
            if (v3ii) {
                d->dfd3_nostore = 0;
                av1_inter_v3_preset(plane, baseX, baseY,
                                    1 << log2W, 1 << log2H,
                                    av1_pred_buf());
            }
            AV1_PROF_LEAVE();
        }
        if (t->is_inter) {
            int predW = (4 * av1_num_4x4_wide[t->MiSize]) >> subX;
            int predH = (4 * av1_num_4x4_high[t->MiSize]) >> subY;
            int someUseIntra = 0;
            av1_mi_grid_t *g = &d->mi;
#ifdef AV1_PRED_DUMP
            if (plane == 0 && getenv("AV1_DBG_PRED") &&
                d->frame_counter == atoi(getenv("AV1_DBG_PRED")) &&
                d->obu_seq == atoi(getenv("AV1_DBG_OBUSEQ") ?: "0")) {
                size_t mi2 = (size_t)candRow * g->mi_stride + candCol;
                fprintf(stderr,
                        "PRED f%d.%d mi(%d,%d) sz=%d inter=%d skip=%d "
                        "ref=%d/%d mv0=(%d,%d) mv1=(%d,%d) filt=%d,%d\n",
                        d->frame_counter, d->obu_seq,
                        t->MiRow, t->MiCol, t->MiSize, t->is_inter, t->skip,
                        g->refframes[mi2 * 2], g->refframes[mi2 * 2 + 1],
                        g->mvs[mi2 * 4], g->mvs[mi2 * 4 + 1],
                        g->mvs[mi2 * 4 + 2], g->mvs[mi2 * 4 + 3],
                        g->interp_filters[mi2 * 2], g->interp_filters[mi2 * 2 + 1]);
            }
#endif
            for (int r = 0; r < (num4x4H << subY); r++)
                for (int c = 0; c < (num4x4W << subX); c++)
                    if (g->refframes[mi_idx(t, candRow + r, candCol + c) * 2]
                        == AV1_INTRA_FRAME)
                        someUseIntra = 1;
            if (someUseIntra) {
                predW = num4x4W * 4;
                predH = num4x4H * 4;
                candRow = t->MiRow;
                candCol = t->MiCol;
            }
            int r = 0;
            for (int y = 0; y < num4x4H * 4; y += predH) {
                int c = 0;
                for (int x = 0; x < num4x4W * 4; x += predW) {
                    av1_predict_inter(t, plane, baseX + x, baseY + y,
                                      predW, predH, candRow + r, candCol + c);
                    c++;
                }
                r++;
            }
        }
    }
}

/* ------------------------------------------------------------------ */
/* decode_block / decode_partition (5.11.4 / 5.11.5)                   */
/* ------------------------------------------------------------------ */
static void reset_block_context(av1_tile_t *t, int bw4, int bh4) {
    av1dec_t *d = t->d;
    av1_mi_grid_t *g = &d->mi;
    for (int plane = 0; plane < 1 + 2 * t->HasChroma; plane++) {
        int subX = (plane > 0) ? d->seq.subsampling_x : 0;
        int subY = (plane > 0) ? d->seq.subsampling_y : 0;
        /* + the four zero spans are contiguous uint8_t rows;
         * sx_fill stores them with constant-width stores (no libc
         * memset call for the 1..32-byte spans). */
        int x0 = t->MiCol >> subX;
        int nx = ((t->MiCol + bw4) >> subX) - x0;
        if (nx > 0) {
            sx_fill(&t->above_level[plane][x0], 0, nx);
            sx_fill(&t->above_dc[plane][x0], 0, nx);
        }
        int y0 = t->MiRow >> subY;
        int ny = ((t->MiRow + bh4) >> subY) - y0;
        if (ny > 0) {
            sx_fill(&t->left_level[plane][y0], 0, ny);
            sx_fill(&t->left_dc[plane][y0], 0, ny);
        }
    }
}

/* > history: decode_block's per-mi grid store loop became
 * word-parallel row fills (byte cells 8/store, 2-byte cells 4/store),
 * then rotated the loops to row spans, and folds them into
 * per-ARRAY rect fills (sx_fill_rect/sx_fill16_rect). Every mi cell
 * of a block receives the SAME per-block values under the SAME
 * conditions as the scalar fan-out loop all three steps replaced
 * (final memory state byte-identical at every step). */
static void decode_block(av1_tile_t *t, int r, int c, int subSize) {
    av1dec_t *d = t->d;
    av1_mi_grid_t *g = &d->mi;
    AV1_PROF_ENTER(AV1_PROF_ENTROPY);   /* mode/mv symbol decoding */
    t->MiRow = r;
    t->MiCol = c;
    t->MiSize = subSize;
    t->bw4 = av1_num_4x4_wide[subSize];
    t->bh4 = av1_num_4x4_high[subSize];
    if (t->bh4 == 1 && d->seq.subsampling_y && ((t->MiRow & 1) == 0))
        t->HasChroma = 0;
    else if (t->bw4 == 1 && d->seq.subsampling_x && ((t->MiCol & 1) == 0))
        t->HasChroma = 0;
    else
        t->HasChroma = d->planes > 1;
    t->AvailU = is_inside(t, r - 1, c);
    t->AvailL = is_inside(t, r, c - 1);
    t->AvailUChroma = t->AvailU;
    t->AvailLChroma = t->AvailL;
    if (t->HasChroma) {
        if (d->seq.subsampling_y && t->bh4 == 1)
            t->AvailUChroma = is_inside(t, r - 2, c);
        if (d->seq.subsampling_x && t->bw4 == 1)
            t->AvailLChroma = is_inside(t, r, c - 2);
    } else {
        t->AvailUChroma = 0;
        t->AvailLChroma = 0;
    }

    AV1_PROF_ENTER(AV1_PROF_MODEINFO);
    mode_info(t);
    AV1_PROF_LEAVE();
    AV1_PROF_ENTER(AV1_PROF_PALETTE);
    palette_tokens(t);
    AV1_PROF_LEAVE();
    AV1_PROF_ENTER(AV1_PROF_TXSZ);
    read_block_tx_size(t);
    AV1_PROF_LEAVE();
#ifdef AV1_BLOCK_STATS
    if (getenv("AV1_BLKMAP") && d->frame_counter == atoi(getenv("AV1_BLKMAP")))
        fprintf(stderr, "BLKMAP r%d c%d sz%d inter%d ymode%d skip%d pal%d mm%d"
                " tx%d\n", t->MiRow, t->MiCol, t->MiSize, t->is_inter,
                t->YMode, t->skip, t->PaletteSizeY, t->motion_mode, t->TxSize);
#endif

#ifdef AV1_BLOCK_STATS
    {
        extern long av1_stat_blocks, av1_stat_inter, av1_stat_skip;
        extern long av1_stat_comp, av1_stat_obmc, av1_stat_warp;
        extern long av1_stat_ii, av1_stat_wedge_ii, av1_stat_wedge;
        extern long av1_stat_palette, av1_stat_cfl, av1_stat_intrabc;
        extern long av1_stat_seg, av1_stat_filament;
        extern int av1_dump_tx_blocks;
        av1_stat_blocks++;
        if (t->is_inter) av1_stat_inter++;
        if (t->skip) av1_stat_skip++;
        if (t->RefFrame[1] > AV1_INTRA_FRAME) av1_stat_comp++;
        if (t->is_inter && !t->use_intrabc) {
            if (t->motion_mode == 1) av1_stat_obmc++;
            if (t->motion_mode == 2) av1_stat_warp++;
        }
        if (t->interintra) av1_stat_ii++;
        if (t->interintra && t->wedge_interintra) av1_stat_wedge_ii++;
        if (!t->is_inter && t->RefFrame[0] > AV1_INTRA_FRAME) av1_stat_wedge++;
        if (t->PaletteSizeY || t->PaletteSizeUV) av1_stat_palette++;
        if (t->UVMode == AV1_UV_CFL_PRED) av1_stat_cfl++;
        if (t->use_intrabc) av1_stat_intrabc++;
        if (d->fr.segmentation_enabled) av1_stat_seg++;
        if (av1_dump_tx_blocks) {
            fprintf(stderr, "BLK r%d c%d sz%d ymode%d uv%d pal%d skip%d inter%d tx%d",
                    t->MiRow, t->MiCol, t->MiSize, t->YMode, t->UVMode,
                    t->PaletteSizeY, t->skip, t->is_inter, t->TxSize);
            if (t->PaletteSizeY) {
                fprintf(stderr, " colorsY=");
                for (int i = 0; i < t->PaletteSizeY; i++)
                    fprintf(stderr, "%d,", t->palette_colors_y[i]);
            }
            fprintf(stderr, "\n");
            fprintf(stderr,
                    "MBX f%d.%d r%d c%d sz%d inter%d ref%d,%d mv%d,%d,%d,%d "
                    "ii%d wi%d iiw%d mm%d interp%d,%d seg%d dq%d adY%d uvad%d "
                    "cfl%d fi%d fim%d ibc%d tx%d ptx%d\n",
                    d->frame_counter, d->obu_seq, t->MiRow, t->MiCol, t->MiSize,
                    t->is_inter, t->RefFrame[0], t->RefFrame[1],
                    t->Mv[0].row, t->Mv[0].col, t->Mv[1].row, t->Mv[1].col,
                    t->interintra, t->wedge_interintra, t->wedge_index,
                    t->motion_mode, t->interp_filter[0], t->interp_filter[1],
                    t->segment_id, t->CurrentQIndex, t->AngleDeltaY,
                    t->AngleDeltaUV,
                    (t->HasChroma && t->UVMode == AV1_UV_CFL_PRED),
                    t->use_filter_intra, t->filter_intra_mode, t->use_intrabc,
                    t->TxSize, t->PlaneTxType);
        }
    }
#endif

    if (t->skip) {
        AV1_PROF_ENTER(AV1_PROF_RESETCTX);
        reset_block_context(t, t->bw4, t->bh4);
        AV1_PROF_LEAVE();
    }

    int isCompound = t->RefFrame[1] > AV1_INTRA_FRAME;
    /* per-mi array updates before prediction -- word-parallel
     * fills (see fill_bytes header comment): identical bytes, cells
     * and conditions as the scalar per-cell loop it replaced. */
    AV1_PROF_ENTER(AV1_PROF_MIGRID);
    {
        /* the per-row fill loop is now per-ARRAY rect fills --
         * value and stride are row-invariant, conditions hoist, and
         * the mvs records keep their per-cell loops (SPARSE stores,
 * the proof). Same cells, same values, same final bytes. */
        int intra_uv = (t->RefFrame[0] == AV1_INTRA_FRAME && t->HasChroma);
        uint16_t rf = (uint16_t)((uint8_t)t->RefFrame[0] |
                                 ((uint16_t)(uint8_t)t->RefFrame[1] << 8));
        size_t idx0 = mi_idx(t, r, c);
        size_t mstr = (size_t)g->mi_stride;
        sx_fill_rect(&g->ymodes[idx0], mstr, (uint8_t)t->YMode,
                     t->bw4, t->bh4);
        if (intra_uv)
            sx_fill_rect(&g->uvmodes[idx0], mstr, (uint8_t)t->UVMode,
                         t->bw4, t->bh4);
        sx_fill16_rect(&g->refframes[idx0 * 2], mstr * 2, rf,
                       t->bw4, t->bh4);
        if (t->is_inter) {
            if (!t->use_intrabc) {
                sx_fill_rect(&g->comp_group_idxs[idx0], mstr,
                             (uint8_t)t->comp_group_idx, t->bw4, t->bh4);
                sx_fill_rect(&g->compound_idxs[idx0], mstr,
                             (uint8_t)t->compound_idx, t->bw4, t->bh4);
            }
            uint16_t ifil =
                (uint16_t)((uint8_t)t->interp_filter[0] |
                           ((uint16_t)(uint8_t)t->interp_filter[1] << 8));
            sx_fill16_rect(&g->interp_filters[idx0 * 2], mstr * 2, ifil,
                           t->bw4, t->bh4);
            if (isCompound) {
                /* both lists: the full 8-byte per-cell record */
                uint64_t mv2 =
                    (uint64_t)(uint16_t)t->Mv[0].row |
                    ((uint64_t)(uint16_t)t->Mv[0].col << 16) |
                    ((uint64_t)(uint16_t)t->Mv[1].row << 32) |
                    ((uint64_t)(uint16_t)t->Mv[1].col << 48);
                /* dense record fill, broadcast wide (same
                 * cells, same bytes -- see sx_fill64) */
                for (int y = 0; y < t->bh4; y++)
                    sx_fill64(&g->mvs[mi_idx(t, r + y, c) * 4], mv2,
                              t->bw4);
            } else {
                /* single list: SPARSE 4 bytes per 8-byte record.
                 * The list-1 slots [i*4+2..3] are deliberately
                 * left stale (previous block's bytes) -- exactly
                 * what the scalar loop did -- and downstream
                 * readers consume that staleness (mv-stack,
                 * obmc). A dense fill_cells32 here stomps them
 * and shifts stream hashes: proven by the 
                 * bisect (v4/v5). One 4-byte store per cell
                 * still halves the scalar store count. */
                uint32_t mv1 = (uint32_t)(uint16_t)t->Mv[0].row |
                               ((uint32_t)(uint16_t)t->Mv[0].col << 16);
                /* sparse record fill, blend wide (the stale
                 * high dwords round-trip unchanged -- see
                 * sx_fill32_sparse) */
                for (int y = 0; y < t->bh4; y++)
                    sx_fill32_sparse(&g->mvs[mi_idx(t, r + y, c) * 4],
                                     mv1, t->bw4);
            }
        }
    }
    AV1_PROF_LEAVE();   /* migrid */

    AV1_PROF_LEAVE();   /* end block entropy */
    recon_task_t *rt = NULL;
    if (t->rlog) {
        /* task mode: snapshot the recon state (scalars, palette
         * maps, BlockDecoded BEFORE this block's own TU fills), run
         * the entropy half of the residual (coeffs -> TU log), and
         * defer compute_prediction + the reconstruct replay to the
         * recon workers. Alloc failure falls back to the inline path
         * (same values, just slower). */
        rt = rt_task_begin(t);
    }
    if (rt) {
        AV1_PROF_ENTER(AV1_PROF_RESID);
        residual(t);
        AV1_PROF_LEAVE();
    } else if (d->entropy_only) {
        /* entropy-grind block -- symbols only. compute_prediction
         * (the pixel predictor: inter MC, intra, palette, intrabc) and
         * reconstruct's itx+add write only d->cur; skipping them leaves
         * every mi-grid context (modes, coefficients' eob context,
         * partition, tx sizes, MVs, seg ids) exactly as a full decode
         * wrote it, which is all the state the pass exists to build. */
        AV1_PROF_ENTER(AV1_PROF_RESID);
        residual(t);
        AV1_PROF_LEAVE();
    } else {
        AV1_PROF_ENTER(AV1_PROF_PRED);
        compute_prediction(t);
        AV1_PROF_LEAVE();
#ifdef AV1_PRED_DUMP
        if (getenv("RT_BLK") && d->frame_counter == 17 && t->MiRow == 0 &&
            t->MiCol == 128) {
            fprintf(stderr, "BLKDUMP I mv=(%d,%d) rf=%d,%d ifil=%d,%d pred:\n",
                    t->Mv[0].row, t->Mv[0].col, t->RefFrame[0],
                    t->RefFrame[1], t->interp_filter[0], t->interp_filter[1]);
            for (int y = 0; y < 4; y++) {
                for (int x = 0; x < 16; x++)
                    fprintf(stderr, " %d", d->cur[0][(size_t)y * d->y_stride +
                                                      512 + x]);
                fprintf(stderr, "\n");
            }
            unsigned long long _h = 1469598103934665603ULL;
            for (int y = 0; y < 128; y++)
                for (int x = 0; x < 128; x++) {
                    _h ^= d->cur[0][(size_t)y * d->y_stride + 512 + x];
                    _h *= 1099511628211ULL;
                }
            fprintf(stderr, " FULLHASH=%016llx\n", _h);
        }
#endif
        AV1_PROF_ENTER(AV1_PROF_RESID);
        residual(t);
        AV1_PROF_LEAVE();
    }
    /* getenv was per-block here (14k calls on a heavy keyframe);
     * the env is fixed for the process lifetime, so cache the probe
     * exactly like the msacdbg/sbdump patterns above. */
    {
        static _Thread_local int gt_on = -1;
        static _Thread_local int gt_from = -999, gt_to = -999;
        if (gt_on < 0) {
            gt_on = (getenv("AV1_GRIDTRACE") != NULL);
            const char *a = getenv("AV1_GRIDTRACE_FROM");
            const char *b = getenv("AV1_GRIDTRACE_TO");
            if (a) gt_from = atoi(a);
            if (b) gt_to = atoi(b);
        }
        if (gt_on) {
        int oh = d->fr.order_hint;
        if (oh >= gt_from && oh <= gt_to) {
            int sub8x8 = (t->bw4 <= 1 && t->bh4 <= 1);
            fprintf(stderr,
                "GT oh=%d fc=%d r=%d c=%d sz=%d inter=%d comp=%d "
                "ymode=%d ref0=%d ref1=%d sub8=%d mv0=(%d,%d) mv1=(%d,%d) "
                "fi=%d fim=%d adY=%d uvm=%d cfl=%d,%d tx=%d skip=%d\n",
                oh, d->frame_counter, r, c, t->MiSize, t->is_inter,
                isCompound, t->YMode, t->RefFrame[0], t->RefFrame[1],
                sub8x8, t->Mv[0].row, t->Mv[0].col,
                t->Mv[1].row, t->Mv[1].col,
                t->use_filter_intra, t->filter_intra_mode, t->AngleDeltaY,
                t->UVMode, t->CflAlphaU, t->CflAlphaV, t->TxSize, t->skip);
        }
        }
    }

    /* > the 12-per-cell scattered byte stores (8 grid arrays
     * + 4 deltalf features) are per-ARRAY rect fills -- every value is
     * per-block constant and mi_idx is row-major, so each array's
     * block footprint is one rect. Same cells, same conditions, same
 * final bytes as the scalar fan-out loop the conversion proved
 * ( migrid proof; the row loop just folded). palette_colors
     * entries are SPARSE within each 8-byte cell record, so they stay
     * scalar -- but the size>0 guards hoist out of the cell loop
     * (identical stores, zero iterations when the palette is absent). */
    AV1_PROF_ENTER(AV1_PROF_MITAIL);
    {
        size_t idx0 = mi_idx(t, r, c);
        size_t mstr = (size_t)g->mi_stride;
        sx_fill_rect(&g->isinters[idx0], mstr, (uint8_t)t->is_inter,
                     t->bw4, t->bh4);
        /* mitail gating (see av1dec_t.mitail_clean): the
         * feature-gated arrays whose filled value is 0 skip the
         * fill while the grid is known-clean -- VALUE-equality
         * bit-exactness: the skipped write is exactly 0 over 0, so
         * every reader (skip-mode ctx, seg temporal prediction, LF
         * levels, palette neighbors) sees identical bytes. A nonzero
         * value always fills (and dirties the bit for next frame).
         * All four paths run this block (inline, entropy-grind, and
         * the forced-split replay's worker tile ctx), so the replay
         * decides identically on the same instance flags. */
        if (t->skip_mode || !(g->mitail_clean & 0x01)) {
            sx_fill_rect(&g->skipmodes[idx0], mstr, (uint8_t)t->skip_mode,
                         t->bw4, t->bh4);
            if (t->skip_mode)
                __atomic_fetch_or(&g->mitail_dirt, 0x01, __ATOMIC_RELAXED);
        }
        sx_fill_rect(&g->skips[idx0], mstr, (uint8_t)t->skip,
                     t->bw4, t->bh4);
        sx_fill_rect(&g->txsizes[idx0], mstr, (uint8_t)t->TxSize,
                     t->bw4, t->bh4);
        sx_fill_rect(&g->misizes[idx0], mstr, (uint8_t)t->MiSize,
                     t->bw4, t->bh4);
        /* the packed decision cell -- same rect, same cells
         * as the three fills above (misizes/skips/refframes); the LF
         * decision paths read this ONE stream instead of three. */
        sx_fill16_rect(&g->lfdec[idx0], mstr * 2,
                       (uint32_t)((unsigned)t->MiSize |
                                  ((unsigned)(t->skip & 1) << 5) |
                                  ((unsigned)(t->RefFrame[0] & 7) << 6)),
                       t->bw4, t->bh4);
        if (t->segment_id || !(g->mitail_clean & 0x02)) {
            sx_fill_rect(&g->segmentids[idx0], mstr,
                         (uint8_t)t->segment_id, t->bw4, t->bh4);
            if (t->segment_id)
                __atomic_fetch_or(&g->mitail_dirt, 0x02, __ATOMIC_RELAXED);
        }
        if (t->PaletteSizeY || !(g->mitail_clean & 0x04)) {
            sx_fill_rect(&g->palette_sizes[0][idx0], mstr,
                         (uint8_t)t->PaletteSizeY, t->bw4, t->bh4);
            if (t->PaletteSizeY)
                __atomic_fetch_or(&g->mitail_dirt, 0x04, __ATOMIC_RELAXED);
        }
        if (t->PaletteSizeUV || !(g->mitail_clean & 0x08)) {
            sx_fill_rect(&g->palette_sizes[1][idx0], mstr,
                         (uint8_t)t->PaletteSizeUV, t->bw4, t->bh4);
            if (t->PaletteSizeUV)
                __atomic_fetch_or(&g->mitail_dirt, 0x08, __ATOMIC_RELAXED);
        }
        if (!(g->mitail_clean & 0xF0)) {
            for (int i = 0; i < AV1_FRAME_LF_COUNT; i++)
                sx_fill_rect(&g->deltalf[i][idx0], mstr,
                             (uint8_t)t->DeltaLF[i], t->bw4, t->bh4);
            for (int i = 0; i < AV1_FRAME_LF_COUNT; i++)
                if (t->DeltaLF[i])
                    __atomic_fetch_or(&g->mitail_dirt,
                                      0x10u << i, __ATOMIC_RELAXED);
        } else {
            /* clean per-array: gate each deltalf plane on its own bit
             * (a frame can dirty plane 0 while 1..3 stay clean) */
            for (int i = 0; i < AV1_FRAME_LF_COUNT; i++) {
                if (t->DeltaLF[i] || !(g->mitail_clean & (0x10u << i))) {
                    sx_fill_rect(&g->deltalf[i][idx0], mstr,
                                 (uint8_t)t->DeltaLF[i], t->bw4, t->bh4);
                    if (t->DeltaLF[i])
                        __atomic_fetch_or(&g->mitail_dirt,
                                          0x10u << i, __ATOMIC_RELAXED);
                }
            }
        }
    }
    /* palette_colors: SPARSE per-cell records (size bytes of each
     * 8-byte cell record) -- MUST stay per-cell: hoisting without
 * the x loop was the battery-caught bug (first cell of each
     * row only; sosorry diverged from frame 39). */
    if (t->PaletteSizeY) {
        uint8_t *pc = g->palette_colors[0];
        for (int y = 0; y < t->bh4; y++) {
            for (int x = 0; x < t->bw4; x++) {
                size_t base = mi_idx(t, r + y, c + x) * AV1_PALETTE_COLORS;
                for (int i = 0; i < t->PaletteSizeY; i++)
                    pc[base + i] = (uint8_t)t->palette_colors_y[i];
            }
        }
    }
    if (t->PaletteSizeUV) {
        uint8_t *pc = g->palette_colors[1];
        for (int y = 0; y < t->bh4; y++) {
            for (int x = 0; x < t->bw4; x++) {
                size_t base = mi_idx(t, r + y, c + x) * AV1_PALETTE_COLORS;
                for (int i = 0; i < t->PaletteSizeUV; i++)
                    pc[base + i] = (uint8_t)t->palette_colors_u[i];
            }
        }
    }
    AV1_PROF_LEAVE();
    if (rt) rt_task_end(t, rt);
#ifdef AV1_PRED_DUMP
    if (getenv("RT_TASKHASH") && !rt && d->frame_counter == atoi(getenv("RT_FC") ?: "17")) {
        int bw = 4 * t->bw4, bh = 4 * t->bh4;
        int bx = t->MiCol * AV1_MI_SIZE, by = t->MiRow * AV1_MI_SIZE;
        unsigned long long h = 1469598103934665603ULL;
        for (int y = 0; y < bh; y++)
            for (int x = 0; x < bw; x++) {
                h ^= d->cur[0][(size_t)(by + y) * d->y_stride + bx + x];
                h *= 1099511628211ULL;
            }
        fprintf(stderr, "TASKHASH I r=%d c=%d inter=%d ymode=%d comp=%d "
                "ctype=%d mm=%d ii=%d pal=%d ibc=%d warp=%d sz=%d h=%016llx "
                "tu=%d p0=%d,%d,%d p32=%d,%d,%d p64=%d,%d,%d p96=%d,%d,%d\n",
                t->MiRow, t->MiCol, t->is_inter, t->YMode,
                t->RefFrame[1] > 0, t->compound_type, t->motion_mode,
                t->interintra, t->PaletteSizeY, t->use_intrabc,
                t->motion_mode == 2, t->MiSize, h,
                d->cur[0][bx], d->cur[0][bx+32], d->cur[0][bx+64],
                d->cur[0][(size_t)32*d->y_stride+bx],
                d->cur[0][(size_t)32*d->y_stride+bx+32],
                d->cur[0][(size_t)32*d->y_stride+bx+64],
                d->cur[0][(size_t)64*d->y_stride+bx],
                d->cur[0][(size_t)64*d->y_stride+bx+32],
                d->cur[0][(size_t)64*d->y_stride+bx+64],
                d->cur[0][(size_t)96*d->y_stride+bx],
                d->cur[0][(size_t)96*d->y_stride+bx+32],
                d->cur[0][(size_t)96*d->y_stride+bx+64]);
    }
#endif
}

/* r25 -- the unit's absolute-deadline verdict lives at the top of
 * this file (av1_tile_unit_dead): every in-tile spin calls it in
 * addition to the global progress clock. */
static void decode_partition(av1_tile_t *t, int r, int c, int bSize) {
    { extern volatile int g_av1_site; g_av1_site = 33; }
    /* per-block watchdog stamp (the wedge lives INSIDE one SB --
     * a per-block stamp+check converts any block-level runaway into
     * the tile-error exit). Every 16 blocks: the stamp only feeds a
     * 2.5-10s budget, so the granularity is free.  (r25: the check
     * is progress-dead OR unit-dead -- the absolute leg survives a
     * partial wedge that keeps the global clock alive.) */
    {
        static unsigned s246_ctr;
        if ((++s246_ctr & 15) == 0) {
            if (av1_progress_dead() || av1_tile_unit_dead(t)) {
                t->error = 1;
                t->d->err = 1;
                return;
            }
            av1_progress_stamp();
        }
    }
    av1dec_t *d = t->d;
    av1_mi_grid_t *g = &d->mi;
    if (r >= d->mi.mi_rows || c >= d->mi.mi_cols) return;
    int AvailU = is_inside(t, r - 1, c);
    int AvailL = is_inside(t, r, c - 1);
    int num4x4 = av1_num_4x4_wide[bSize];
    int halfBlock4x4 = num4x4 >> 1;
    int quarterBlock4x4 = halfBlock4x4 >> 1;
    int hasRows = (r + halfBlock4x4) < d->mi.mi_rows;
    int hasCols = (c + halfBlock4x4) < d->mi.mi_cols;

    int partition;
    if (bSize < AV1_BLOCK_8X8) {
        partition = AV1_PARTITION_NONE;
    } else if (hasRows && hasCols) {
        /* partition ctx (8.3.2) */
        int bsl = av1_mi_width_log2[bSize];
        int above = 0, left = 0;
        if (AvailU)
            above = av1_mi_width_log2[g->misizes[mi_idx(t, r - 1, c)]] < bsl;
        if (AvailL)
            left = av1_mi_height_log2[g->misizes[mi_idx(t, r, c - 1)]] < bsl;
        int ctx = left * 2 + above;
        uint16_t *pcdf;
        int n;
        #ifdef AV1_BLOCK_STATS
        {
            extern int av1_trace_syms;
            if (av1_trace_syms)
                fprintf(stderr, "MK partition r%d c%d bsz%d ctx%d\n", r, c, bSize, ctx);
        }
#endif
        if (bsl == 1) { pcdf = t->cdf->partition_w8_cdf[ctx]; n = 4; }
        else if (bsl == 2) { pcdf = t->cdf->partition_w16_cdf[ctx]; n = 10; }
        else if (bsl == 3) { pcdf = t->cdf->partition_w32_cdf[ctx]; n = 10; }
        else if (bsl == 4) { pcdf = t->cdf->partition_w64_cdf[ctx]; n = 10; }
        else { pcdf = t->cdf->partition_w128_cdf[ctx]; n = 8; }
        partition = SYM(pcdf, n);
    } else if (hasCols) {
        /* split_or_horz: constructed cdf of 2 symbols */
        int bsl = av1_mi_width_log2[bSize];
        int above = 0, left = 0;
        if (AvailU)
            above = av1_mi_width_log2[g->misizes[mi_idx(t, r - 1, c)]] < bsl;
        if (AvailL)
            left = av1_mi_height_log2[g->misizes[mi_idx(t, r, c - 1)]] < bsl;
        int ctx = left * 2 + above;
        uint16_t *pcdf;
        if (bsl == 2) pcdf = t->cdf->partition_w16_cdf[ctx];
        else if (bsl == 3) pcdf = t->cdf->partition_w32_cdf[ctx];
        else if (bsl == 4) pcdf = t->cdf->partition_w64_cdf[ctx];
        else pcdf = t->cdf->partition_w128_cdf[ctx];
        int psum = (pcdf[AV1_PARTITION_VERT] - pcdf[AV1_PARTITION_VERT - 1] +
                    pcdf[AV1_PARTITION_SPLIT] - pcdf[AV1_PARTITION_SPLIT - 1] +
                    pcdf[AV1_PARTITION_HORZ_A] - pcdf[AV1_PARTITION_HORZ_A - 1] +
                    pcdf[AV1_PARTITION_VERT_A] - pcdf[AV1_PARTITION_VERT_A - 1] +
                    pcdf[AV1_PARTITION_VERT_B] - pcdf[AV1_PARTITION_VERT_B - 1]);
        if (bSize != AV1_BLOCK_128X128)
            psum += pcdf[AV1_PARTITION_VERT_4] -
                    pcdf[AV1_PARTITION_VERT_4 - 1];
        uint16_t cdf2[3];
        cdf2[0] = (uint16_t)((1 << 15) - psum);
        cdf2[1] = 1 << 15;
        cdf2[2] = 0;
        int v = SYM2(cdf2);
        partition = v ? AV1_PARTITION_SPLIT : AV1_PARTITION_HORZ;
    } else if (hasRows) {
        int bsl = av1_mi_width_log2[bSize];
        int above = 0, left = 0;
        if (AvailU)
            above = av1_mi_width_log2[g->misizes[mi_idx(t, r - 1, c)]] < bsl;
        if (AvailL)
            left = av1_mi_height_log2[g->misizes[mi_idx(t, r, c - 1)]] < bsl;
        int ctx = left * 2 + above;
        uint16_t *pcdf;
        if (bsl == 2) pcdf = t->cdf->partition_w16_cdf[ctx];
        else if (bsl == 3) pcdf = t->cdf->partition_w32_cdf[ctx];
        else if (bsl == 4) pcdf = t->cdf->partition_w64_cdf[ctx];
        else pcdf = t->cdf->partition_w128_cdf[ctx];
        int psum = (pcdf[AV1_PARTITION_HORZ] - pcdf[AV1_PARTITION_HORZ - 1] +
                    pcdf[AV1_PARTITION_SPLIT] - pcdf[AV1_PARTITION_SPLIT - 1] +
                    pcdf[AV1_PARTITION_HORZ_A] - pcdf[AV1_PARTITION_HORZ_A - 1] +
                    pcdf[AV1_PARTITION_HORZ_B] - pcdf[AV1_PARTITION_HORZ_B - 1] +
                    pcdf[AV1_PARTITION_VERT_A] - pcdf[AV1_PARTITION_VERT_A - 1]);
        if (bSize != AV1_BLOCK_128X128)
            psum += pcdf[AV1_PARTITION_HORZ_4] -
                    pcdf[AV1_PARTITION_HORZ_4 - 1];
        uint16_t cdf2[3];
        cdf2[0] = (uint16_t)((1 << 15) - psum);
        cdf2[1] = 1 << 15;
        cdf2[2] = 0;
        int v = SYM2(cdf2);
        partition = v ? AV1_PARTITION_SPLIT : AV1_PARTITION_VERT;
    } else {
        partition = AV1_PARTITION_SPLIT;
    }

    int subSize = av1_partition_subsize[partition][bSize];
    int splitSize = av1_partition_subsize[AV1_PARTITION_SPLIT][bSize];

    switch (partition) {
    case AV1_PARTITION_NONE:
        decode_block(t, r, c, subSize);
        break;
    case AV1_PARTITION_HORZ:
        decode_block(t, r, c, subSize);
        if (hasRows) decode_block(t, r + halfBlock4x4, c, subSize);
        break;
    case AV1_PARTITION_VERT:
        decode_block(t, r, c, subSize);
        if (hasCols) decode_block(t, r, c + halfBlock4x4, subSize);
        break;
    case AV1_PARTITION_SPLIT:
        decode_partition(t, r, c, subSize);
        decode_partition(t, r, c + halfBlock4x4, subSize);
        decode_partition(t, r + halfBlock4x4, c, subSize);
        decode_partition(t, r + halfBlock4x4, c + halfBlock4x4, subSize);
        break;
    case AV1_PARTITION_HORZ_A:
        decode_block(t, r, c, splitSize);
        decode_block(t, r, c + halfBlock4x4, splitSize);
        decode_block(t, r + halfBlock4x4, c, subSize);
        break;
    case AV1_PARTITION_HORZ_B:
        decode_block(t, r, c, subSize);
        decode_block(t, r + halfBlock4x4, c, splitSize);
        decode_block(t, r + halfBlock4x4, c + halfBlock4x4, splitSize);
        break;
    case AV1_PARTITION_VERT_A:
        decode_block(t, r, c, splitSize);
        decode_block(t, r + halfBlock4x4, c, splitSize);
        decode_block(t, r, c + halfBlock4x4, subSize);
        break;
    case AV1_PARTITION_VERT_B:
        decode_block(t, r, c, subSize);
        decode_block(t, r, c + halfBlock4x4, splitSize);
        decode_block(t, r + halfBlock4x4, c + halfBlock4x4, splitSize);
        break;
    case AV1_PARTITION_HORZ_4:
        for (int i = 0; i < 3; i++)
            decode_block(t, r + quarterBlock4x4 * i, c, subSize);
        if (r + quarterBlock4x4 * 3 < d->mi.mi_rows)
            decode_block(t, r + quarterBlock4x4 * 3, c, subSize);
        break;
    default: /* VERT_4 */
        for (int i = 0; i < 3; i++)
            decode_block(t, r, c + quarterBlock4x4 * i, subSize);
        if (c + quarterBlock4x4 * 3 < d->mi.mi_cols)
            decode_block(t, r, c + quarterBlock4x4 * 3, subSize);
        break;
    }
}

/* ------------------------------------------------------------------ */
/* Tile decode (5.11.2) and tile group OBU (5.11.1)                    */
/* ------------------------------------------------------------------ */
/* Reset of the above entropy contexts (spec 6.4 resets them at tile
 * start) on the tile's PRIVATE scratch. NOTE: the level/dc
 * coefficient-context arrays are indexed in PER-PLANE SUBSAMPLED mi
 * units (chroma index = luma mi >> subsampling for 4:2:0/4:2:2), so
 * the cleared range must be shifted by the plane's subsampling; the
 * seg-pred arrays stay in luma mi units. Tile bounds are SB-aligned
 * (even in mi units), so the shifted ranges are exact. Every read of
 * these arrays during tile decode is indexed by the current block /
 * TU position, and blocks never cross tile boundaries. */
static void clear_above_context(av1_tile_t *t) {
    av1dec_t *d = t->d;
    sx_fill_x(t->above_seg + t->MiColStart, 0,
              (size_t)(t->MiColEnd - t->MiColStart));
    for (int plane = 0; plane < 3; plane++) {
        int subX = (plane > 0) ? d->seq.subsampling_x : 0;
        int c0 = t->MiColStart >> subX, cn = t->MiColEnd >> subX;
        sx_fill_x(t->above_level[plane] + c0, 0, (size_t)(cn - c0));
        sx_fill_x(t->above_dc[plane] + c0, 0, (size_t)(cn - c0));
    }
}

/* Reset of the left entropy contexts at each SB row / tile start; as
 * with clear_above_context, on the tile's private scratch and only
 * this tile's (plane-subsampled) row range. */
static void clear_left_context(av1_tile_t *t) {
    av1dec_t *d = t->d;
    sx_fill_x(t->left_seg + t->MiRowStart, 0,
              (size_t)(t->MiRowEnd - t->MiRowStart));
    for (int plane = 0; plane < 3; plane++) {
        int subY = (plane > 0) ? d->seq.subsampling_y : 0;
        int r0 = t->MiRowStart >> subY, rn = t->MiRowEnd >> subY;
        sx_fill_x(t->left_level[plane] + r0, 0, (size_t)(rn - r0));
        sx_fill_x(t->left_dc[plane] + r0, 0, (size_t)(rn - r0));
    }
}

static void clear_block_decoded_flags(av1_tile_t *t, int r, int c) {
    av1dec_t *d = t->d;
    int sbSize4 = t->sbSize4;
    for (int plane = 0; plane < d->planes; plane++) {
        int subX = (plane > 0) ? d->seq.subsampling_x : 0;
        int subY = (plane > 0) ? d->seq.subsampling_y : 0;
        int sbWidth4 = (t->MiColEnd - c) >> subX;
        int sbHeight4 = (t->MiRowEnd - r) >> subY;
        /* libc cut: the interior zero runs of the old double
         * loop were loop-idiom-lowered to libc memset (~40K calls
         * per 4K frame -- the #2 census site, inside decode_tile).
         * Same cells, same values, same row order; the runs now go
         * through the idiom-opaque sx_fill switch -- bit-exact by
         * construction. Geometry mapping preserved exactly:
         *   y=-1 row: 1 where x < sbWidth4, else 0
         *   x=-1 col: 1 where y < sbHeight4, else 0
         *   interior: 0; corner [H+1][0] forced 0 (line below). */
        int W = sbSize4 >> subX, H = sbSize4 >> subY;
        int ones = W + 2;
        if (sbWidth4 <= W) ones = sbWidth4 + 1;
        uint8_t *top = t->BlockDecoded[plane][0];
        sx_fill(top, 1, ones);
        sx_fill(top + ones, 0, (W + 2) - ones);
        for (int y = 0; y <= H; y++) {
            uint8_t *row = t->BlockDecoded[plane][y + 1];
            row[0] = (y < sbHeight4) ? 1 : 0;
            sx_fill(row + 1, 0, W + 1);
        }
        t->BlockDecoded[plane][H + 1][0] = 0;
    }
}

static void clear_cdef(av1_tile_t *t, int r, int c) {
    av1dec_t *d = t->d;
    av1_mi_grid_t *g = &d->mi;
    g->cdef_idx[(size_t)r * g->mi_stride + c] = -1;
    if (d->seq.use_128x128_superblock) {
        int cdefSize4 = 16;
        g->cdef_idx[(size_t)r * g->mi_stride + c + cdefSize4] = -1;
        g->cdef_idx[(size_t)(r + cdefSize4) * g->mi_stride + c] = -1;
        g->cdef_idx[(size_t)(r + cdefSize4) * g->mi_stride + c + cdefSize4] = -1;
    }
}

/* read_lr stubs: loop restoration syntax is parsed by av1dec.c header
 * path only when enabled; per-SB read_lr is implemented here. */
static void read_lr_unit(av1_tile_t *t, int plane, int unitRow, int unitCol);
static void read_lr(av1_tile_t *t, int r, int c, int bSize) {
    av1dec_t *d = t->d;
    av1_frame_t *fr = &d->fr;
    if (fr->allow_intrabc) return;
    int w = av1_num_4x4_wide[bSize];
    int h = av1_num_4x4_high[bSize];
    for (int plane = 0; plane < d->planes; plane++) {
        if (fr->lr_type[plane] == 0 /* RESTORE_NONE */) continue;
        int subX = (plane == 0) ? 0 : d->seq.subsampling_x;
        int subY = (plane == 0) ? 0 : d->seq.subsampling_y;
        int unitSize = fr->lr_size[plane];
        int frameH = (d->fr.frame_height + (1 << subY) - 1) >> subY;
        int frameW = (d->fr.upscaled_width + (1 << subX) - 1) >> subX;
        int unitRows = (frameH + (unitSize >> 1)) / unitSize;
        if (unitRows < 1) unitRows = 1;
        int unitCols = (frameW + (unitSize >> 1)) / unitSize;
        if (unitCols < 1) unitCols = 1;
        int unitRowStart = (r * (AV1_MI_SIZE >> subY) + unitSize - 1) / unitSize;
        int unitRowEnd = ((r + h) * (AV1_MI_SIZE >> subY) + unitSize - 1) / unitSize;
        if (unitRowEnd > unitRows) unitRowEnd = unitRows;
        int num, den;
        if (fr->use_superres) {
            num = (AV1_MI_SIZE >> subX) * fr->superres_denom;
            den = unitSize * AV1_SUPERRES_NUM;
        } else {
            num = AV1_MI_SIZE >> subX;
            den = unitSize;
        }
        int unitColStart = (c * num + den - 1) / den;
        int unitColEnd = ((c + w) * num + den - 1) / den;
        if (unitColEnd > unitCols) unitColEnd = unitCols;
        for (int unitRow = unitRowStart; unitRow < unitRowEnd; unitRow++)
            for (int unitCol = unitColStart; unitCol < unitColEnd; unitCol++)
                read_lr_unit(t, plane, unitRow, unitCol);
    }
}

/* Wiener/Sgrproj tap reference state: reset at the START OF EACH TILE
 * (spec 5.11.2 decode_tile: RefLrWiener/RefSgrXqd = Mid tables).
 * Per-thread so parallel tile workers keep independent copies. */
static _Thread_local int g_ref_lr_wiener[3][2][3];
static _Thread_local int g_ref_sgr_xqd[3][2];

static void lr_ref_reset(void) {
    static const int Wiener_Taps_Mid[3] = { 3, -7, 15 };
    static const int Sgrproj_Xqd_Mid[2] = { -32, 31 };
    for (int p = 0; p < 3; p++)
        for (int pass = 0; pass < 2; pass++) {
            for (int i = 0; i < 3; i++)
                g_ref_lr_wiener[p][pass][i] = Wiener_Taps_Mid[i];
            g_ref_sgr_xqd[p][pass] = Sgrproj_Xqd_Mid[pass];
        }
}

/* decode_unsigned_subexp_with_ref_bool (spec 5.11.58) */
static int inverse_recenter(int r, int v) {
    if (v > 2 * r) return v;
    else if (v & 1) return r - ((v + 1) >> 1);
    else return r + (v >> 1);
}
static int decode_subexp_bool(av1_tile_t *t, int numSyms, int k) {
    int i = 0, mk = 0;
    for (;;) {
        { extern volatile int g_av1_site; g_av1_site = 32; }
        int b2 = i ? k + i - 1 : k;
        int a = 1 << b2;
        if (numSyms <= mk + 3 * a) {
            int v = (int)NSYM(numSyms - mk);
            return v + mk;
        }
        int more = BOOL();
        if (more) {
            i++;
            mk += a;
        } else {
            int v = (int)LIT(b2);
            return v + mk;
        }
    }
}
static int decode_unsigned_subexp_with_ref_bool(av1_tile_t *t, int mx, int k,
                                                 int r) {
    int v = decode_subexp_bool(t, mx, k);
    if ((r << 1) <= mx) return inverse_recenter(r, v);
    return mx - 1 - inverse_recenter(mx - 1 - r, v);
}
static int decode_signed_subexp_with_ref_bool(av1_tile_t *t, int low, int high,
                                               int k, int r) {
    return decode_unsigned_subexp_with_ref_bool(t, high - low, k, r - low) + low;
}

static void read_lr_unit(av1_tile_t *t, int plane, int unitRow, int unitCol) {
    av1dec_t *d = t->d;
    av1_frame_t *fr = &d->fr;
    int restoration_type;
    if (fr->lr_type[plane] == 3 /* RESTORE_WIENER */) {
        int use_wiener = SYM2(t->cdf->use_wiener_cdf);
        restoration_type = use_wiener ? 3 : 0;
    } else if (fr->lr_type[plane] == 4 /* RESTORE_SGRPROJ */) {
        int use_sgrproj = SYM2(t->cdf->use_sgrproj_cdf);
        restoration_type = use_sgrproj ? 4 : 0;
    } else {
        /* RESTORE_SWITCHABLE: spec symbol 0/1/2 = NONE/WIENER/SGRPROJ
         * (spec 6.10.41: "same interpretation as FrameRestorationType",
         * with the spec enum RESTORE_NONE=0/WIENER=1/SGRPROJ=2).
         * Our internal values: NONE=0, WIENER=3, SGRPROJ=4. */
        int sym = SYM(t->cdf->restoration_type_cdf, 3);
        restoration_type = (sym == 0) ? 0 : (sym == 1) ? 3 : 4;
    }
    /* locate the storage slot (clamped defensively: read_lr's unit ranges
     * are derived from the same geometry as lr_units_frame_init) */
    av1_lr_unit_t *u = NULL;
    if (d->lr_units[plane] && unitRow >= 0 && unitCol >= 0 &&
        unitRow < d->lr_unit_rows[plane] && unitCol < d->lr_unit_cols[plane])
        u = &d->lr_units[plane][unitRow * d->lr_unit_cols[plane] + unitCol];
    if (u) {
        u->type = (uint8_t)restoration_type;
        u->sgr_set = 0;
        u->xqd[0] = u->xqd[1] = 0;
        memset(u->wiener, 0, sizeof(u->wiener));
    }
#ifdef AV1_BLOCK_STATS
    {
        extern int av1_trace_syms;
        if (av1_trace_syms)
            fprintf(stderr, "ULRU p%d r%d c%d type%d\n", plane, unitRow,
                    unitCol, restoration_type);
    }
#endif
    if (restoration_type == 3) {
        static const int Wiener_Taps_Min[3] = { -5, -23, -17 };
        static const int Wiener_Taps_Max[3] = { 10, 8, 46 };
        static const int Wiener_Taps_K[3] = { 1, 2, 3 };
        for (int pass = 0; pass < 2; pass++) {
            int firstCoeff = plane ? 1 : 0;
            for (int j = firstCoeff; j < 3; j++) {
                int v = decode_signed_subexp_with_ref_bool(
                    t, Wiener_Taps_Min[j], Wiener_Taps_Max[j] + 1,
                    Wiener_Taps_K[j], g_ref_lr_wiener[plane][pass][j]);
                g_ref_lr_wiener[plane][pass][j] = v;
                if (u) u->wiener[pass][j] = (int8_t)v;
            }
        }
#ifdef AV1_BLOCK_STATS
        {
            extern int av1_trace_syms;
            if (av1_trace_syms && u)
                fprintf(stderr, "ULRW p%d r%d c%d v[%d,%d,%d] h[%d,%d,%d]\n",
                        plane, unitRow, unitCol,
                        u->wiener[0][0], u->wiener[0][1], u->wiener[0][2],
                        u->wiener[1][0], u->wiener[1][1], u->wiener[1][2]);
        }
#endif
    } else if (restoration_type == 4) {
        static const int Sgrproj_Xqd_Min[2] = { -96, -32 };
        static const int Sgrproj_Xqd_Max[2] = { 31, 95 };
        /* Spec 7.17.3: Sgr_Params[16][4] = { r0, e0, r1, e1 } per set. */
        static const int Sgr_Params[16][4] = {
            { 2, 12, 1, 4 }, { 2, 15, 1, 6 }, { 2, 18, 1, 8 },
            { 2, 21, 1, 9 }, { 2, 24, 1, 10 }, { 2, 29, 1, 11 },
            { 2, 36, 1, 12 }, { 2, 45, 1, 13 }, { 2, 56, 1, 14 },
            { 2, 68, 1, 15 }, { 0, 0, 1, 5 }, { 0, 0, 1, 8 },
            { 0, 0, 1, 11 }, { 0, 0, 1, 14 }, { 2, 30, 0, 0 },
            { 2, 75, 0, 0 }
        };
        int lr_sgr_set = (int)LIT(4);
        if (u) u->sgr_set = (uint8_t)lr_sgr_set;
        for (int i = 0; i < 2; i++) {
            int radius = Sgr_Params[lr_sgr_set][i * 2];
            int v;
            if (radius) {
                v = decode_signed_subexp_with_ref_bool(
                    t, Sgrproj_Xqd_Min[i], Sgrproj_Xqd_Max[i] + 1,
                    4 /* SGRPROJ_PRJ_SUBEXP_K */, g_ref_sgr_xqd[plane][i]);
            } else {
                v = 0;
                if (i == 1) {
                    v = av1_clip((1 << 7) - g_ref_sgr_xqd[plane][0],
                                 Sgrproj_Xqd_Min[1], Sgrproj_Xqd_Max[1]);
                }
            }
            g_ref_sgr_xqd[plane][i] = v;
            if (u) u->xqd[i] = (int16_t)v;
        }
    }
}


#ifdef AV1_CANARY
void av1_tile_canary_init(av1_tile_t *t);
void av1_tile_canary_check(av1_tile_t *t, int r, int c);
extern int av1i_can_check(int *idx);
extern int av1p_can_check(int *idx);
#else
static inline void av1_tile_canary_init(av1_tile_t *t) { (void)t; }
static inline void av1_tile_canary_check(av1_tile_t *t, int r, int c) { (void)t; (void)r; (void)c; }
#endif

/* traffic diet: zero the prefix that is read-before-write;
 * the dirty tail (Dequant/Residual/CmpMask/ColorMap, see av1_tile.h)
 * is only touched read-after-write. Poison builds fill the tail with
 * 0xA5 so any violation shows up as a battery hash divergence. */
static void av1_tile_diet_zero(av1_tile_t *t) {
    memset(t, 0, AV1_TILE_DIET_OFF);
#ifdef AV1_TILE_POISON
    memset((unsigned char *)t + AV1_TILE_DIET_OFF,
           (int)(AV1_TILE_POISON), sizeof(*t) - AV1_TILE_DIET_OFF);
#endif
}

#ifdef AV1_CANARY
#define AV1_CANMAGIC 0xC0FFEE11u
void av1_tile_canary_init(av1_tile_t *t) {
    t->can_palette_colors_y = AV1_CANMAGIC; t->can_palette_colors_u = AV1_CANMAGIC;
    t->can_palette_colors_v = AV1_CANMAGIC; t->can_RefStackMv = AV1_CANMAGIC;
    t->can_warp_cand_list = AV1_CANMAGIC; t->can_CmpMask = AV1_CANMAGIC;
    t->can_ColorMapY = AV1_CANMAGIC; t->can_ColorMapUV = AV1_CANMAGIC;
    t->can_BlockDecoded = AV1_CANMAGIC; t->can_Quant = AV1_CANMAGIC;
    t->can_Dequant = AV1_CANMAGIC; t->can_Residual = AV1_CANMAGIC;
}
void av1_tile_canary_check(av1_tile_t *t, int r, int c) {
    static const struct { uint32_t *p; const char *n; } f[] = {
        {0,"palette_colors_y"}, {0,"palette_colors_u"}, {0,"palette_colors_v"},
        {0,"RefStackMv"}, {0,"warp_cand_list"}, {0,"CmpMask"}, {0,"ColorMapY"},
        {0,"ColorMapUV"}, {0,"BlockDecoded"}, {0,"Quant"}, {0,"Dequant"},
        {0,"Residual"}
    };
    (void)f;
    const char *names[] = {"palette_colors_y","palette_colors_u","palette_colors_v",
        "RefStackMv","warp_cand_list","CmpMask","ColorMapY","ColorMapUV",
        "BlockDecoded","Quant","Dequant","Residual"};
    uint32_t *vals[] = {&t->can_palette_colors_y,&t->can_palette_colors_u,
        &t->can_palette_colors_v,&t->can_RefStackMv,&t->can_warp_cand_list,
        &t->can_CmpMask,&t->can_ColorMapY,&t->can_ColorMapUV,&t->can_BlockDecoded,
        &t->can_Quant,&t->can_Dequant,&t->can_Residual};
    for (int i = 0; i < 12; i++) {
        if (vals[i] == NULL) continue;
        if (*vals[i] != AV1_CANMAGIC) {
            fprintf(stderr, "CANARY f=%d SB(r=%d,c=%d) tile.%s = %08x\n",
                    t->d->frame_counter, r, c, names[i], (unsigned)*vals[i]);
            *vals[i] = AV1_CANMAGIC;
        }
    }
}
#endif

/* ------------------------------------------------------------------ */
/* per-tile grid-zero wavefront. */
/*                                                                     */
/* Replaces av1_grid_reset's frame-wide memsets (7.3 MB/frame of */
/* chain-lane-serialized memset that evicted every lane's L2 right     */
/* before the decode wavefront). Each lane zeroes its OWN tile's       */
/* column span in row blocks kept ahead of the decode:                 */
/*                                                                     */
/* PROOF (read-set vs zero-order). Every reader of the four arrays     */
/* (mvs, refframes, isinters, misizes) satisfies exactly one of:       */
/*  (a) tile-clamped: the find_mv_stack family (scan_row/scan_col/     */
/*      scan_point, the DR_SAVE macros, warp/obmc/comp neighbor        */
/*      probes) tests is_inside(t, r, c) == [MiRowStart,MiRowEnd) x    */
/*      [MiColStart,MiColEnd) BEFORE the load, so reads never leave    */
/*      this tile;                                                     */
/*  (b) decoded cells: above/left neighbors in raster order --         */
/*      written this frame before any read (the writer is an earlier   */
/*      block of THIS tile, i.e. after the tile-start zero below);     */
/*  (c) the below-left window: scan_col walks mvRow = MiRow + d + i    */
/*      with i < end4 <= 16 (a bound on the 4x4-row offset that no    */
/*      len-skip can exceed: i advances by len >= 1 per iteration      */
/*      and the loop exits at i >= end4), and the y4|1 / x4|1 probes   */
/*      reach +-1. So an undecoded read's row is < current row + 17.   */
/*      The wavefront zeroes [r, r+64) at SB-row r (32 rows max per    */
/*      SB): when a block at row m decodes, every row it can read     */
/*      (m+17 at most) was zeroed at the latest when the SB row       */
/*      floor(m/32)*32 started -- 47 rows ahead of m+17 in the worst   */
/*      case (m = SBrow+31). All such rows are inside THIS tile       */
/*      (is_inside), hence zeroed by THIS lane before its own decode.  */
/*  (d) post-frame: the mfwalk (7.19) reads [0, stride*mi_rows) only;  */
/*      every interior cell belongs to exactly one tile row/col span,  */
/*      is written by that tile's decode or zeroed by its wavefront,   */
/*      and the wavefront's terminal state covers [MiRowStart,         */
/*      MiRowEnd) fully (the last advance clamps to MiRowEnd).         */
/* Guard rows [mi_rows, +8) and rpad cols [mi_cols, stride) are never  */
/* read (is_inside clamps; mfwalk is interior-only) and stay zero via  */
/* GRD_ONE's border fills in av1_grid_reset, unchanged.                */
/* cdef_idx anchors (-1): readers are the 16-mi-grid anchors only      */
/* (read_cdef's r&~15/c&~15 check, cdef_row's baseR/baseC). Every      */
/* anchor reachable by cdef_row lies in some tile's span and is        */
/* clear_cdef-reset to -1 before any reader in non-error paths; the    */
/* tile-start anchor fill below reproduces the old full -1 for tiles   */
/* that error out before reaching their SBs. Values identical, the    */
/* A/B hash gate is the referee.                                       */
/*                                                                     */
/* Poison mode (AV1_GRID_POISON): the wavefront fills 0xAA instead of  */
/* 0 -- the proof tool's semantics (unwritten-cell reads move hashes)  */
/* are preserved per-tile.                                             */
/* ------------------------------------------------------------------ */
static void grid_zero_advance(av1_tile_t *t, int r) {
    av1dec_t *d = t->d;
    av1_mi_grid_t *g = &d->mi;
    int z = t->gridZeroTo;
    int r1 = t->MiRowEnd;
    int top = r + 64;   /* 2 SB rows: >= 47 ahead of the +17 reach */
    if (top > r1) top = r1;
    if (z >= top) return;
    const int c0 = t->MiColStart, c1 = t->MiColEnd;
    const size_t stride = (size_t)g->mi_stride;
    const size_t cspan = (size_t)(c1 - c0);
    const int poi = av1i_grid_poison_on();
    const uint8_t b8 = poi ? 0xAA : 0x00;
#ifdef Z_DEBUG
    if ((uintptr_t)g->mvs < 0x10000 || (uintptr_t)g->isinters < 0x10000 ||
        (uintptr_t)g->misizes < 0x10000 || (uintptr_t)g->refframes < 0x10000 ||
        (uintptr_t)g->cdef_idx < 0x10000) {
        fprintf(stderr, "S125GUARD d=%p mvs=%p isint=%p misz=%p rf=%p cdef=%p "
                "tile r=[%d,%d) c=[%d,%d)\n",
                (void *)d, (void *)g->mvs, (void *)g->isinters,
                (void *)g->misizes, (void *)g->refframes, (void *)g->cdef_idx,
                r, r1, c0, c1);
    }
#endif
    for (int rr = z; rr < top; rr++) {
        size_t base = (size_t)rr * stride + (size_t)c0;
        /* every strip goes through the in-house fill
         * ladder now (sx_fill_wide: barrier-chunked ymm for the
         * KB-scale mvs/refframes spans, sx_fill_x for the small
         * arrays). The boss census measured 2,286 libc memset calls
         * per frame at this site -- 99.2% of the decoder's memset
         * call count -- for 1.9KB 4-tile strips where the call setup
         * is a third of the fill. Same bytes either way. */
        sx_fill_wide(g->mvs + base * 4, b8, cspan * 8);
        sx_fill_x(g->isinters + base, b8, cspan);
        sx_fill_x(g->misizes + base, b8, cspan);
        sx_fill_wide(g->refframes + base * 2, b8, cspan * 2);
        /* cdef anchors: 16-mi grid rows/cols (tile starts are
         * sbSize4-aligned: 16 or 32, so c0/r are 16-aligned) */
        if (!(rr & 15)) {
            int8_t *crow = g->cdef_idx + (size_t)rr * stride;
            for (int cc = c0; cc < c1; cc += 16) crow[cc] = -1;
        }
    }
    t->gridZeroTo = top;
}

static void decode_tile(av1_tile_t *t) {
    av1dec_t *d = t->d;
    av1_mi_grid_t *g = &d->mi;
    /* r25 -- the unit's absolute-entry stamp: every in-tile spin
     * below reads this (via av1_tile_unit_dead) so a partial wedge
     * (the global progress clock kept alive by OTHER nodes) cannot
     * keep a garbage-state tile looping forever.  Ten seconds of
     * WALL time per tile is two orders past the heaviest legit tile
     * (a 4K keyframe tile is ~100-200ms); the deadline only ever
     * fires on the wedge class. */
    t->unit_t0 = av1_progress_now_ms();
#ifdef BRAN_TELEM
    /* LOG2: census zeroed per tile (plain fields, owning lane
     * writes; decode_tile exit flushes them + the tile P1 wall into
     * the sample slot -- two atomic adds per tile total). */
    t->cen_eob = 0;
    t->cen_nz = 0;
    t->cen_mv = 0;
    const int64_t bt_t0 = av1_bt_now_us();
#endif
    /* env probes cached once (per-SB getenv measured ~1.5% of
     * decode CPU on-box + latency spikes; first-use read, identical
     * behavior for a fixed environment). */
    static int msacdbg_on = -1;
    if (msacdbg_on < 0) msacdbg_on = (getenv("FF_MSACDEBUG") != NULL);
    if (msacdbg_on) {
        unsigned long long ch = 1469598103934665603ULL;
        const unsigned char *cb = (const unsigned char *)t->cdf;
        if (cb)
            for (size_t i = 0; i < sizeof(av1_cdf_ctx_t); i++) {
                ch ^= cb[i]; ch *= 1099511628211ULL;
            }
        fprintf(stderr, "MSAC f=%d.%d mi=[%d,%d)x[%d,%d) size=%d "
                "ctxh=%016llx dq=%d dlf=%d dqres=%d\n",
                d->frame_counter, d->obu_seq,
                t->MiRowStart, t->MiRowEnd, t->MiColStart, t->MiColEnd,
                t->msac.size, ch,
                d->fr.delta_q_present, d->fr.delta_lf_present,
                d->fr.delta_q_res);
    }
    clear_above_context(t);
    for (int i = 0; i < AV1_FRAME_LF_COUNT; i++) t->DeltaLF[i] = 0;
    lr_ref_reset();   /* RefLrWiener/RefSgrXqd = Mid (spec 5.11.2) */
    /* wedge watchdog -- the SB row the tile decode sits
     * on (av1dec.c's g_av1_* block). Plain volatile stores, read by
     * the audio thread's 1Hz dump; the video thread is the writer. */
    {
        extern volatile int g_av1_row;
        extern volatile long g_av1_progress;
        g_av1_row = t->MiRowStart;
    }
    int sbSize = d->seq.use_128x128_superblock ? AV1_BLOCK_128X128
                                               : AV1_BLOCK_64X64;
    int sbSize4 = av1_num_4x4_wide[sbSize];
    t->sbSize4 = sbSize4;
    t->gridZeroTo = t->MiRowStart;   /* wavefront reset */
    for (int r = t->MiRowStart; r < t->MiRowEnd; r += sbSize4) {
        grid_zero_advance(t, r);   /* own-tile rows [z, r+64) */
        {
            extern volatile int g_av1_row;
            extern volatile long g_av1_progress;
            g_av1_row = r;
        }
        /* the watchdog -- a decode that makes no progress for
         * the whole budget is wedged on garbage state (the wedge
         * class); ERR the tile and drain out through the error
         * semantics instead of spinning forever.  (r25: + the
         * unit's ABSOLUTE wall deadline -- the partial-wedge
         * shape keeps the global clock alive.) */
        {
            extern int av1_progress_dead(void);
            extern void av1_progress_stamp(void);
            if (av1_progress_dead() || av1_tile_unit_dead(t)) {
                t->error = 1;
                t->d->err = 1;
                break;
            }
            av1_progress_stamp();
        }
        clear_left_context(t);
        if (t->rlog && t->rlog->nBands < RT_MAX_BANDS) {
            /* SB row = recon band; record its first task. nBands
             * via atomic RMW: helpers load it concurrently (relaxed --
             * the ordering contract is the produced/published
             * release/acquire pair, which orders the band data). */
            __atomic_store_n(&t->rlog->bandFirst[t->rlog->nBands],
                             __atomic_load_n(&t->rlog->nTasks,
                                             __ATOMIC_RELAXED),
                             __ATOMIC_RELAXED);
            __atomic_fetch_add(&t->rlog->nBands, 1, __ATOMIC_RELAXED);
        }
        for (int c = t->MiColStart; c < t->MiColEnd; c += sbSize4) {
            t->ReadDeltas = d->fr.delta_q_present;
            clear_cdef(t, r, c);
            clear_block_decoded_flags(t, r, c);
#ifdef AV1_MSAC_CURSOR
            /* per-SB register-resident cursor: every symbol read in
             * read_lr + decode_partition (mode tree, MV, palette,
             * tx size, coeffs) decodes through this stack struct;
             * flushed before the per-SB error check below reads
             * t->msac.error. */
            av1_cur_t cur;
            cur_load(&cur, &t->msac);
            t->curp = &cur;
#endif
            read_lr(t, r, c, sbSize);
            decode_partition(t, r, c, sbSize);
            {
                extern volatile long g_av1_progress;
                g_av1_progress++;
            }
            static int sbdump_on = -1;
            if (sbdump_on < 0) sbdump_on = (getenv("FF_SBDUMP") != NULL);
            if (sbdump_on && !t->rlog) {
                /* fused/inline path: hash this SB's pixels */
                unsigned long long h = 1469598103934665603ULL;
                int px0 = c * AV1_MI_SIZE, py0 = r * AV1_MI_SIZE;
                int sbp = d->seq.use_128x128_superblock ? 128 : 64;
                for (int y = py0; y < py0 + sbp && y < d->h; y++)   /* DFD: pixel domain */
                    for (int x = px0; x < px0 + sbp && x < d->w; x++) {
                        h ^= d->cur[0][(size_t)y * d->y_stride + x];
                        h *= 1099511628211ULL;
                    }
                fprintf(stderr, "SB f=%d.%d r=%d c=%d h=%016llx\n",
                        d->frame_counter, d->obu_seq, r, c, h);
            }
#ifdef AV1_MSAC_CURSOR
            t->curp = NULL;
            cur_flush(&t->msac, &cur);
#endif
#ifdef AV1_CANARY
            {
                int bidx = -1;
                if (av1i_can_check(&bidx))
                    fprintf(stderr, "CANARY f=%d SB(r=%d,c=%d) av1_inter static #%d\n",
                            d->frame_counter, r, c, bidx);
                bidx = -1;
                if (av1p_can_check(&bidx))
                    fprintf(stderr, "CANARY f=%d SB(r=%d,c=%d) av1_pred static #%d\n",
                            d->frame_counter, r, c, bidx);
                av1_tile_canary_check(t, r, c);
            }
            if (t->sbSize4 != sbSize4) {
                fprintf(stderr, "CANARY f=%d tile=[%d,%d) SB(r=%d,c=%d)"
                        " sbSize4=%08x (want %d)\n",
                        d->frame_counter, t->MiRowStart, t->MiColStart, r, c,
                        (unsigned)t->sbSize4, sbSize4);
                t->sbSize4 = sbSize4;
            }
#endif
            if (t->error || t->msac.error) {
                /* error tiles abort the SB loop BEFORE the
                 * wavefront reached [gridZeroTo, MiRowEnd) -- complete
                 * the tile's zeroing so any post-frame reader of the
 * mvs-family arrays sees the semantics
                 * (undecoded cells read as zero) instead of stale
                 * previous-frame bytes. */
                grid_zero_advance(t, t->MiRowEnd);
                return;
            }
        }
#ifdef AV1_PRED_DUMP
        if (getenv("RT_BANDHASH") && !t->rlog) {
            /* inline mode: the SB row strip is final right here */
            unsigned long long h = 1469598103934665603ULL;
            int y0 = r * AV1_MI_SIZE, y1 = y0 + sbSize4 * AV1_MI_SIZE;
            if (y1 > d->h) y1 = d->h;   /* DFD: pixel-domain clamp */
            int x0 = t->MiColStart * AV1_MI_SIZE,
                x1 = t->MiColEnd * AV1_MI_SIZE;
            for (int y = y0; y < y1; y++)
                for (int x = x0; x < x1; x++) {
                    h ^= d->cur[0][(size_t)y * d->y_stride + x];
                    h *= 1099511628211ULL;
                }
            fprintf(stderr, "BANDHASH I fc=%d obu=%d tile=[%d,%d) r=%d "
                    "h=%016llx\n", d->frame_counter, d->obu_seq,
                    t->MiColStart, t->MiColEnd, r, h);
        }
#endif
        if (t->rlog) {
            /* SB row's tasks are all logged -- publish the band
             * (release-store; recon workers acquire-load `produced`,
             * which orders the band's task/TU/coeff log entries) */
            __atomic_store_n(&t->rlog->produced,
                             (uint32_t)t->rlog->nBands, __ATOMIC_RELEASE);
        }
    }
#ifdef AV1_PROFILE
    {
        extern unsigned long long av1_prof_symbols;
        av1_prof_symbols += t->msac.symbols;
    }
#endif
#ifdef AV1_BLOCK_STATS
    {
        extern int av1_trace_syms;
        if (av1_trace_syms)
            fprintf(stderr, "TILEEND fc=%d obu=%d bitpos=%d tilebits=%d "
                    "maxbits=%d syms=%llu\n", d->frame_counter, d->obu_seq,
                    t->msac.bitpos, t->msac.size * 8, t->msac.sym_max_bits,
                    (unsigned long long)t->msac.symbols);
    }
#endif
#ifdef BRAN_TELEM
    /* LOG2: flush the tile census + per-tile P1 wall into the
     * sample slot (d->bt_sample is set by the chain step / sync
     * entry before any tile runs). smp_us[BT_P1] is NOT touched --
     * the foundry already times the whole p1 phase; tp1_sum/max is
     * the per-tile split of that same window (serialization view). */
    if (d->bt_sample >= 0) {
        av1_bt_census(d->bt_sample, t->cen_eob, t->cen_nz, t->cen_mv);
        av1_bt_tilep1(d->bt_sample, av1_bt_now_us() - bt_t0);
    }
#endif
}

/* ------------------------------------------------------------------ */
/* Tile threading (parallel decode of independent tiles)               */
/* ------------------------------------------------------------------ */
/* AV1 tiles are independent decoding units BY SPECIFICATION:
 *  - entropy: each tile starts from a fresh copy of the frame CDFs
 *    (init_symbol, spec 8.2.2) and resets its above/left entropy
 *    contexts (clear_above_context / clear_left_context above);
 *  - prediction: neighbor availability is confined to the tile
 *    (is_inside), so intra edges, MV stack candidates and OBMC
 *    overlaps never cross tile boundaries; inter prediction reads
 *    reference frames, which are never written during tile decode;
 *  - LR units: read_lr() derives its unit ranges with ceil() math
 *    that selects exactly the superblock containing each unit's
 *    top-left corner, so every loop-restoration unit is parsed and
 *    written by exactly one tile;
 *  - loop filters, film grain and output run after the tile group
 *    on the calling thread.
 * The calling thread parses every tile_size field BEFORE dispatching,
 * so workers never touch the tile group header. Frames using
 * allow_intrabc motion-compensate from the partially decoded current
 * frame and stay on the sequential path. Debug builds (AV1_BLKDBG /
 * AV1_CANARY) also stay sequential: their instrumentation globals are
 * plain statics.*/
#define AV1_TP_MAXW 8

/* Per-worker above/left context scratch: frame-sized buffers, reused
 * across frames, realloc'd when the frame grows (stream reconfig). */
typedef struct {
    uint8_t *above_level[3], *above_dc[3], *above_seg;
    uint8_t *left_level[3], *left_dc[3], *left_seg;
    /* exact-edge cache: NO per-worker state in the v1.0.6 final
     * round -- both halves are decoder-global direct-mapped
     * shadows (av1dec_t's ec_shadow / ec_colsh). */
    int cols, rows;   /* allocated mi dims (mi_cols+16 / mi_rows+16) */
} av1_tile_scratch_t;

/* Ensure worker `slot`'s scratch exists and is large enough for the
 * current frame, then point tile t at it. Returns 0 on allocation
 * failure. Only called from the thread that owns the decoder (worker
 * slots are assigned exclusively). */
static int av1_tp_scratch(av1dec_t *d, int slot, av1_tile_t *t) {
    av1_tile_scratch_t *s = (av1_tile_scratch_t *)d->tp_sc[slot];
    int cols = d->mi.mi_cols + 16, rows = d->mi.mi_rows + 16;
    if (!s || s->cols < cols || s->rows < rows) {
        if (!s) {
            s = (av1_tile_scratch_t *)calloc(1, sizeof(*s));
            if (!s) return 0;
            d->tp_sc[slot] = s;
        }
        for (int p = 0; p < 3; p++) {
            free(s->above_level[p]); free(s->above_dc[p]);
            free(s->left_level[p]); free(s->left_dc[p]);
            /* zeroed scratch (foundry instances are fresh each
 * use; relied on clear_above_context + reuse, which
             * left first-use garbage in never-cleared tail entries) */
            s->above_level[p] = (uint8_t *)calloc((size_t)cols, 1);
            s->above_dc[p] = (uint8_t *)calloc((size_t)cols, 1);
            s->left_level[p] = (uint8_t *)calloc((size_t)rows, 1);
            s->left_dc[p] = (uint8_t *)calloc((size_t)rows, 1);
        }
        free(s->above_seg); s->above_seg = (uint8_t *)calloc((size_t)cols, 1);
        free(s->left_seg); s->left_seg = (uint8_t *)calloc((size_t)rows, 1);
        s->cols = s->rows = 0;
        if (s->above_seg && s->left_seg) {
            for (int p = 0; p < 3; p++)
                if (!s->above_level[p] || !s->above_dc[p] ||
                    !s->left_level[p] || !s->left_dc[p])
                    { s->cols = s->rows = 0; return 0; }
            s->cols = cols; s->rows = rows;
        } else return 0;
    }
    for (int p = 0; p < 3; p++) {
        t->above_level[p] = s->above_level[p];
        t->above_dc[p] = s->above_dc[p];
        t->left_level[p] = s->left_level[p];
        t->left_dc[p] = s->left_dc[p];
    }
    t->above_seg = s->above_seg;
    t->left_seg = s->left_seg;
    return 1;
}

/* Scratch teardown for av1dec_destroy. */
void av1_tp_scratch_free(void *p) {
    av1_tile_scratch_t *s = (av1_tile_scratch_t *)p;
    if (!s) return;
    for (int p = 0; p < 3; p++) {
        free(s->above_level[p]); free(s->above_dc[p]);
        free(s->left_level[p]); free(s->left_dc[p]);
    }
    free(s->above_seg); free(s->left_seg);
    free(s);
}

/* BRAN_TILETIME=1 diagnostic: per-tile decode wall time (ms), printed
 * after each parallel tile-group join. One writer per slot (each
 * tile_num is decoded exactly once per frame), read by the joining
 * thread only, so no locking is needed. */
#define AV1_TP_TMAX 64
static double av1_tp_tile_ms[AV1_TP_TMAX];
static int av1_tp_tiletime_on = -1;   /* init from dispatch (main thread) */
#if defined(_WIN32)
static double av1_tp_now_ms(void) {
    LARGE_INTEGER c, f;
    QueryPerformanceCounter(&c);
    QueryPerformanceFrequency(&f);
    return (double)c.QuadPart * 1000.0 / (double)f.QuadPart;
}
#else
static double av1_tp_now_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1000.0 + ts.tv_nsec / 1e6;
}
#endif

typedef struct {
    av1dec_t *d;
    const av1_tp_desc_t *descs;
    int ndesc;
    long *ticket;      /* next descriptor index (atomic) */
    int *abort;        /* set by the first worker that hits a tile
                        * error; later tiles never start, matching the
                        * sequential loop's stop-at-first-error rule
                        * for everything except a tile already in
                        * flight when the error lands. */
    int worker_id;     /* index into d->tp_t / d->tp_cdf */
    int first_err;     /* lowest TILE NUMBER that errored (sequential
                        * tile order -- independent of the LPT dispatch
                        * order, which reorders descriptors by size) */
} av1_tp_worker_t;

static void av1_tp_run_tiles(av1_tp_worker_t *w) {
    av1dec_t *d = w->d;
    av1_frame_t *fr = &d->fr;
    av1_tile_t *t = NULL;
    int rt_on = d->rtboard && d->rtboard->allow &&
                w->ndesc <= RT_MAX_TILES;
    for (;;) {
        if (*w->abort) break;   /* a tile errored: stop starting new ones */
        long i = __sync_fetch_and_add(w->ticket, 1);
        if (i >= w->ndesc) break;
        const av1_tp_desc_t *ds = &w->descs[i];
        t = (av1_tile_t *)d->tp_t[w->worker_id];
        av1_cdf_ctx_t *tc = (av1_cdf_ctx_t *)d->tp_cdf[w->worker_id];
        av1_tile_diet_zero(t);
        av1_tile_canary_init(t);
        t->d = d;
        t->MiRowStart = fr->mi_row_starts[ds->tile_row];
        t->MiRowEnd = fr->mi_row_starts[ds->tile_row + 1];
        t->MiColStart = fr->mi_col_starts[ds->tile_col];
        t->MiColEnd = fr->mi_col_starts[ds->tile_col + 1];
        t->CurrentQIndex = fr->base_q_idx;
        if (!av1_tp_scratch(d, w->worker_id, t)) {
            if (ds->tile_num < w->first_err) w->first_err = ds->tile_num;
            break;
        }
        *tc = d->ctx;   /* init_symbol: Tile CDFs = frame CDFs (8.2.2) */
        t->cdf = tc;
        av1_msac_init(&t->msac, ds->tdata, ds->tile_size,
                      fr->disable_cdf_update);
        if (rt_on) rt_tile_begin(t, (int)i);
        double tt0 = av1_tp_tiletime_on > 0 ? av1_tp_now_ms() : 0.0;
        decode_tile(t);
        if (av1_tp_tiletime_on > 0 && ds->tile_num < AV1_TP_TMAX)
            av1_tp_tile_ms[ds->tile_num] = av1_tp_now_ms() - tt0;
        /* exit_symbol (8.2.4): the context update tile's adapted CDFs.
         * Exactly one descriptor can match context_update_tile_id, so
         * the worker copies it to a single-writer candidate slot; the
         * calling thread applies the sequential capture rule after the
         * join (a tile group that stops at the first error never
         * reaches later tiles, so their captures must not happen). */
        if (!fr->disable_frame_end_update_cdf &&
            ds->tile_num == fr->context_update_tile_id && d->tp_upd) {
            *(av1_cdf_ctx_t *)d->tp_upd = *tc;
        }
        if (t->error || t->msac.error) {
            *w->abort = 1;
            if (ds->tile_num < w->first_err) w->first_err = ds->tile_num;
        }
        /* phase 1 done for this tile -- publish it, then keep
         * helping recon below (or claim another tile if any remain) */
        if (rt_on) rt_tile_end(t, t->error || t->msac.error);
    }
    if (rt_on) {
        /* recon phase: drain every band of every tile of the group on
         * this thread's tile context as the template. Workers that
         * never claimed a tile enter here immediately (t == NULL --
         * prep the template from this worker's scratch struct). */
        if (!t) t = (av1_tile_t *)d->tp_t[w->worker_id];
        av1_tile_diet_zero(t);
        av1_tile_canary_init(t);
        t->d = d;
        rt_help(t, w->ndesc, 1);
    }
}

/* ------------------------------------------------------------------ */
/* Persistent tile worker pool (; blueprint = the LF/CDEF pool).*/
/*                                                                     */
/* The spawn-per-dispatch model created (workers-1) threads EVERY     */
/* tile group and joined+closed them right after -- on IOD-class      */
/* files that is up to 5 tile groups per MP4 sample, i.e. ~70         */
/* CreateThread+CloseHandle round trips per sample. On Linux          */
/* on Windows under real background load (Defender/EDR thread-        */
/* creation hooks, busy cores) each create can cost milliseconds,     */
/* which the on-box [DECODE] log exposed: 8-lane frames running at    */
/* entirely on thread churn. The persistent pool spawns workers once  */
/* (lazily, growing to the max lane count ever requested, reused      */
/* across frames and decoder instances) with the same semaphore       */
/* hand-off protocol as the LF/CDEF pool:                             */
/*   dispatcher: fill job slots; ticket=0; abort=0; post(start) x N;  */
/*               run worker 0 inline; wait(done) x N                  */
/*   worker:     wait(start) -> run tickets on my slot -> post(done)  */
/* Semaphore post/wait pairs are full memory barriers, so workers     */
/* observe the job slots written before the posts; tokens are never   */
/* lost, every consumed token is answered by exactly one done, and    */
/* the dispatcher cannot return while a worker still holds tickets.   */
/* Job sets and order are IDENTICAL to the spawn model (same ticket   */
/* protocol, same LPT descriptor order), so the parallel result      */
/* stays bit-identical. Only ONE thread may own a decoder at a time   */
/* and dispatches never overlap, so the global pool needs no extra    */
/* locking beyond the semaphores (same contract as the LF pool).      */
/* ------------------------------------------------------------------ */
#ifdef _WIN32
typedef HANDLE tp_th_t;
typedef HANDLE tp_sem_t;
#define TP_SEM_INIT(s)   (*(s) = CreateSemaphore(NULL, 0, 1 << 30, NULL))
#define TP_SEM_POST(s)   ReleaseSemaphore(*(s), 1, NULL)
#define TP_SEM_WAIT(s)   WaitForSingleObject(*(s), INFINITE)
#else
typedef pthread_t tp_th_t;
typedef sem_t tp_sem_t;
#define TP_SEM_INIT(s)   sem_init((s), 0, 0)
#define TP_SEM_POST(s)   sem_post(s)
#define TP_SEM_WAIT(s)   sem_wait(s)
#endif

typedef struct {
    tp_th_t th[AV1_TP_MAXW - 1];
    int nth;              /* workers spawned so far (persistent) */
    tp_sem_t start, done;
    volatile int stop;
    int lanes;            /* pool workers participating in the CURRENT
                           * dispatch (jobs[0..lanes) valid) */
    long ticket;          /* shared ticket counter (reset pre-dispatch) */
    int abort;            /* shared abort flag (reset pre-dispatch) */
    av1_tp_worker_t jobs[AV1_TP_MAXW - 1];  /* slot i = worker i+1 */
} tp_pool_t;
static tp_pool_t g_tppool;
/* pool ownership trylock: the fill+dispatch section in
 * av1_decode_tile_group (static descs + job slots + ticket) is a
 * single-owner critical section shared across decode THREADS (the
 * seek-grind thread, UI thumbnails, the video thread's sync
 * decodes). Holders set 1 for the section; a contender's try-lock
 * fails and that frame decodes sequentially. */
static volatile int g_tp_dispatch_busy;

/* ---- background-load immunity (pool side) ----
 * Three scheduling-only mechanisms, all output-neutral by
 * construction (the ticket protocol is schedule-independent,
 * TSan-proven):
 *
 * 1. MMCSS "Playback" profile (avrt.dll, runtime-resolved): the
 *    OS-native mechanism browsers / WASAPI players use for exactly
 *    load-proportional priority boost when the box is busy, so
 *    decode keeps its CPU share against background apps without
 *    permanently hoarding priority when idle. Microsoft's guidance
 *    is to NOT call SetThreadPriority on an MMCSS thread (it fights
 *    the service's own management), so bound workers take ladder
 *    updates through AvSetMmThreadPriority instead -- applied by
 *    the worker itself at each dispatch wakeup (the API is
 *    own-thread-only; the semaphore hand-off orders the published
 *    mode). Unbound (avrt missing / service off / wine stub) falls
 * back to the exact SetThreadPriority ladder.
 *
 * 2. EcoQoS opt-out (SetThreadInformation/ThreadPowerThrottling,
 *    runtime-resolved): tells the power manager these threads must
 *    never be efficiency-throttled (E-core parking / frequency
 *    clamping) -- the Win10-1709+ background-process tax.
 *
 * 3. The EMERG rung: tp_prio_for(3) = THREAD_PRIORITY_HIGHEST,
 *    requested by the player when the cushion is within one frame
 *    of underrun (see tp_ladder_decide in player_win32.c). Workers
 *    at HIGHEST outrank every ordinary app thread including other
 *    players' ABOVE_NORMAL decoders; the rung exits at a 500ms
 *    cushion, so it is a burst, not a squathog.
 *
 * Knobs: BRAN_TP_MMCSS=0 disables binding ( behavior); any
 * BRAN_TP_PRIO pin or BRAN_TP_ADAPT=0 keeps the whole adaptive
 * stack off (manual control wins, house rule). POSIX oracle: the
 * entire block compiles out. */
#ifdef _WIN32
static HMODULE g_avrt;
/* NOTE: the AV1 entropy layer's BOOL() macro (line ~269) shadows
 * the Win32 BOOL type in this file -- the avrt signatures use
 * plain int instead (identical ABI). */
typedef HANDLE (WINAPI *tp_AvSet_t)(LPCWSTR, LPDWORD);
typedef int (WINAPI *tp_AvRevert_t)(HANDLE);
typedef int (WINAPI *tp_AvSetPrio_t)(HANDLE, int);
static tp_AvSet_t tp_av_set;
static tp_AvRevert_t tp_av_revert;
static tp_AvSetPrio_t tp_av_prio;
static int tp_mmcss_state = -1;      /* -1 unknown, 0 off, 1 on */
/* per-worker MMCSS handles + bound flags (slot-indexed; written by
 * the worker itself before it can be dispatched -- the grow path
 * blocks the first post until tp_pool_grow returns, and binding
 * happens before the start-semaphore wait -- and read by the owner
 * from av1_tp_set_urgency; flag store is release, load acquire) */
static HANDLE tp_mm_h[AV1_TP_MAXW - 1];
static int tp_mm_on[AV1_TP_MAXW - 1];
static volatile int tp_urg_pub;      /* published ladder mode + 1 */
/* the video thread's own binding (it is the pool owner/dispatcher,
 * never a pool worker; single video thread at a time = one slot) */
static HANDLE tp_self_mm;
/* avrt priority values (own definitions; no avrt.h dependency) */
#define TP_AVRT_LOW      (-1)
#define TP_AVRT_NORMAL   0
#define TP_AVRT_HIGH     1
#define TP_AVRT_CRITICAL 2

/* ---- the EcoQoS perf-guard is DELETED ----
 * log (the process-level call used a garbage
 * 3-arg ABI + the wrong information class; the thread-level
 * retry still reads perf=0 in the log). Dead API games on a
 * stack that needs FEWER moving parts, not more. */

static int tp_mmcss_enabled(void) {
    if (tp_mmcss_state < 0) {
        /* DEFAULT FLIP: OFF. "Playback" is an audio-render
         * profile -- low-CPU, latency-tolerated, and on hybrid
         * Windows 11 boxes MMCSS Medium-category threads lean
         * EFFICIENCY-core for placement. Binding our compute lanes
         * (video thread + pool workers) to it handed the OS a tag
         * that says "this thread prefers E-cores", while avrt also
         * took over priority management (avrt NORMAL ~= plain 8, so
         * the ladder's manual sets were skipped for nothing). The
 * on-box evidence: (no MMCSS, plain SetThreadPriority)
 * measured 21.6ms/frame on the same box where 
         * (MMCSS on) sit at 37.9-38.7ms with every other cause
 * fixed. Decode lanes go back to the mechanism: plain
         * SetThreadPriority + (new) P-class affinity. BRAN_TP_MMCSS=1
         * opts back in for A/B; the avrt plumbing stays. */
        tp_mmcss_state = 0;
        const char *me = getenv("BRAN_TP_MMCSS");
        if (me && *me && (!strcmp(me, "1") || !strcmp(me, "on"))) {
            g_avrt = LoadLibraryA("avrt.dll");
            if (g_avrt) {
                tp_av_set = (tp_AvSet_t)(void (*)(void))
                    GetProcAddress(g_avrt, "AvSetMmThreadCharacteristicsW");
                tp_av_revert = (tp_AvRevert_t)(void (*)(void))
                    GetProcAddress(g_avrt, "AvRevertMmThreadCharacteristics");
                tp_av_prio = (tp_AvSetPrio_t)(void (*)(void))
                    GetProcAddress(g_avrt, "AvSetMmThreadPriority");
                if (tp_av_set && tp_av_revert && tp_av_prio)
                    tp_mmcss_state = 1;
            }
        }
    }
    return tp_mmcss_state;
}

/* Map a ladder mode to the avrt priority the service applies on
 * top of the "Playback" profile base. */
static int tp_avrt_for(int mode) {
    switch (mode) {
    case 3:  return TP_AVRT_CRITICAL;   /* EMERG  */
    case 0:  return TP_AVRT_HIGH;       /* CRIT   */
    case 2:  return TP_AVRT_LOW;        /* ECO    */
    default: return TP_AVRT_NORMAL;     /* NORMAL */
    }
}

/* Worker-side: bind this thread to "Playback" when MMCSS is
 * explicitly opted in. Called once, first thing in the worker's
 * life, BEFORE the start semaphore wait. */
static void tp_mm_bind_worker(int slot) {
    if (!tp_mmcss_enabled()) return;
    DWORD idx = 0;
    HANDLE h = tp_av_set(L"Playback", &idx);
    if (h) {
        tp_mm_h[slot] = h;
        __atomic_store_n(&tp_mm_on[slot], 1, __ATOMIC_RELEASE);
    }
}

/* Worker-side, each dispatch wakeup: apply a changed published
 * ladder mode through the service (own thread = the only legal
 * caller of AvSetMmThreadPriority). */
static void tp_mm_apply(int slot, int *last) {
    if (!tp_mm_h[slot]) return;
    int want = __atomic_load_n(&tp_urg_pub, __ATOMIC_ACQUIRE);
    if (want && want != *last) {
        tp_av_prio(tp_mm_h[slot], tp_avrt_for(want - 1));
        *last = want;
    }
}

/* ---- Player-facing exports (called by the video thread) ----
 * The video thread is the pool owner/dispatcher (inline worker 0)
 * and runs presentation too, so it binds the same "Playback"
 * profile for itself and takes ladder transitions through the
 * service instead of SetThreadPriority, exactly like a bound
 * worker. */
int av1_sched_mmcss_self(void) {
    if (!tp_mmcss_enabled()) return 0;
    DWORD idx = 0;
    HANDLE h = tp_av_set(L"Playback", &idx);
    if (!h) return 0;
    tp_self_mm = h;
    return 1;
}

void av1_sched_mmcss_revert(void) {
    if (tp_self_mm && tp_av_revert) tp_av_revert(tp_self_mm);
    tp_self_mm = 0;
}

/* Apply `mode` to the CALLING thread's MMCSS registration. Returns
 * 1 when this thread is MMCSS-owned (the caller must then skip its
 * manual SetThreadPriority), 0 otherwise (caller falls back). */
int av1_sched_mmcss_prio(int mode) {
    if (!tp_self_mm || !tp_av_prio) return 0;
    if (mode >= 0 && mode <= 3)
        tp_av_prio(tp_self_mm, tp_avrt_for(mode));
    return 1;
}

int av1_sched_mmcss_active(void) {
    return tp_mmcss_enabled();
}

/* ---- hybrid-topology placement (P/E-core awareness) ----
 * The gap the stack leaves open: on a hybrid CPU (Intel 12th
 * gen+ P+E cores, AMD hybrid, Win-on-ARM performance classes) the
 * OS picks a core CLASS for each thread by policy, and our own ECO
 * rung parks decode workers at BELOW_NORMAL -- the scheduler's
 * favorite placement for a BELOW_NORMAL thread is an E-core, where
 * an entropy worker runs 2-4x slower. Tile decode waits for the
 * SLOWEST tile, so ONE worker parked on an E-core drags the whole
 * frame at exactly the moment the deep cushion is supposed to be
 * refilling quietly; the slope controller then escalates to
 * CRIT/EMERG and the ladder ends up fighting the foreground app
 * for P-cores it could have had all along. Fix: query the topology
 * ONCE (GetLogicalProcessorInformationEx, runtime-resolved; the
 * 2023 mingw headers predate EfficiencyClass) and when the box is
 * hybrid, restrict every decode lane (pool workers + the owner /
 * video thread) to the performance-class logical-processor set.
 * Within that set the scheduler still load-balances freely -- this
 * is a CLASS guard, not a per-core pin (a hard pin would starve a
 * worker whenever the game lands on the same core; the affinity
 * mask leaves every P-core as a candidate). SMT spreading is left
 * to the OS: Windows already assigns ideal processors across
 * physical cores. No-affinity paths: uniform boxes, multi-group
 * boxes (>64 CPUs: affinity would need per-group sets; the pool
 * caps at 8 workers), API missing (older wine), process affinity
 * already restricted (SetThreadAffinityMask fails -> default),
 * BRAN_TP_TOPO=0, or the adaptive stack off -- exactly 
 * behavior. All failures silent, per house rule.
 * Telemetry: av1_sched_topo_desc() -> "P6+E8" / "uni8" / "off"
 * in the [DECODE] start header. */
/* GLPIEx layout (own definitions, documented ABI):
 * SYSTEM_LOGICAL_PROCESSOR_INFORMATION_EX {
 *   DWORD Relationship; DWORD Size; union at +8 {
 *     PROCESSOR_RELATIONSHIP {
 *       BYTE  Flags;               +8: LTP_PC_SMT (SMT core)
 *       BYTE  EfficiencyClass;     +9: HIGHER = more performant
 *       WORD  RelativePerformance; +10
 *       WORD  RelativeEfficiency;  +12
 *       BYTE  Reserved[16];        +14..29
 *       WORD  GroupCount;          +30
 *       GROUP_AFFINITY GroupMask[1]; +32 (8-aligned) } } }
 * GROUP_AFFINITY { ULONG_PTR Mask; WORD Group; WORD Reserved[3]; }
 *
 * ABI FIX -- two bugs made every topo scan misparse
 * or reject the real Windows records:
 *   (1) TP_REL_PROC_CORE was 3 = RelationProcessorPACKAGE -- the
 *       scan never requested core records at all; one record per
 *       SOCKET is what GLPIEx returned, so even a correct parser
 *       would have seen "1 core" on a 1-socket box.
 *   (2) The layout above had a phantom Flags byte (that field is
 *       the OLD non-Ex API's LTP_PC_SMT) and a 20-byte Reserved,
 *       putting GroupCount at +30 and GroupMask at +32 -- vs the
 *       real +12/+16. Real core records are exactly
 *       sizeof(TP_SLPIEX)=32 bytes, so the old >=48 threshold
 *       rejected every record on every real box (topo=off), and
 * the "fix" shipped after testing only against a stub
 *       built from these same wrong structs (the twin could not
 * see the ABI error). The on-box log's "topo=uni1" was
 *       this parser accepting garbage. The definitions below now
 *       match the documented Windows ABI exactly.
 * - THE LAYOUT WAS STILL WRONG, AND
 * THE HEAL CLASSIFIED BY THE WRONG BYTE. Field truth (MSDN
 * PROCESSOR_RELATIONSHIP, Intel's 12th-gen guide, wine's own
 * record builder, and an on-wine GLPIEx hex dump taken this round
 * -- scripts/topo_dump.c): Flags@+8 (the SMT flag), EC@+9,
 * RelativePerformance@+10, RelativeEfficiency@+12, Reserved[16],
 * had EC@+8/GroupCount@+12/GA@+16, so the walk read the SMT flag
 * as the class byte: on the field i3-1215U (2 SMT P-cores + 4
 * non-SMT E-cores) the SMT flag reads 1 on exactly the two P-core
 * desc=P4+E2p np=4 ne=2 pw=4 is the INVERSION FINGERPRINT: the
 * "P class" was the four E-cores. Every pin landed backwards: the
 * video thread (entropy spine lane 0 + the clock/paint path),
 * foundry lanes 1..pw-1 and the LF thread pinned to Gracemont
 * E-cores while the two Golden Cove P-cores idled -- which is why
 * stayed "present-stall: frames WERE queued" (the clock/paint
 * thread is the same E-cored video thread, starved by its own
 * decode lanes).
 * also fixes the CLASS POLARITY: "A core with a higher value
 * for the efficiency class has intrinsically greater performance
 * and less efficiency" (MSDN, same sentence in Intel's guide;
 * wine sets EC=1 for its performance cluster; field reports on
 * Core Ultra 255H / Meteor Lake boxes: P-cores EfficiencyClass 1+,
 * E-cores 0). The era mapping "EC==0 = P, EC!=0 = E" was
 * backwards: the PERFORMANCE class is the HIGHEST EC value, and
 * everything else is E. The scan now classifies max-EC-wins (all
 * records equal EC = uniform, no split, exactly the "EfficiencyClass
 * is only nonzero on heterogeneous systems" contract). */
/* ---- topo scan (EXTRACT-MARK BEGIN) ----
 * (extracted verbatim into persist scripts/s91_topo_test.c, whose
 * stub GLPIEx emits REAL-ABI records -- core records built with
 * this exact layout, not the parser's own structs in a circle) */
#define TP_REL_PROC_CORE 0    /* RelationProcessorCore (the enum's
                               * first member; 3 was Package) */
typedef struct _TP_GA {
    ULONG_PTR Mask;
    USHORT Group;
    USHORT Reserved[3];
} TP_GA;
typedef struct _TP_PROC_REL {
    BYTE Flags;              /* +8 on the record: LTP_PC_SMT */
    BYTE EfficiencyClass;    /* +9: HIGHER = more performant */
    WORD RelativePerformance;/* +10 */
    WORD RelativeEfficiency; /* +12 */
    BYTE Reserved[16];       /* +14..29 */
    WORD GroupCount;         /* +30..31 */
    TP_GA GroupMask[1];      /* +32 (8-aligned) */
} TP_PROC_REL;
typedef struct _TP_SLPIEX {
    DWORD Relationship;
    DWORD Size;
    TP_PROC_REL Processor;
} TP_SLPIEX;   /* sizeof = 48: the real single-GA core record */
typedef int (WINAPI *tp_GLPIEx_t)(DWORD, void *, DWORD *);

/* ---- topo policy (EXTRACT-MARK BEGIN) ---- */
typedef struct { int cls; uint64_t mask; int smt; } tp_topo_scan_t;
/* /: the policy below is UNCHANGED and correct; the
 * ABI structs/constants in tp_topo_scan were the broken part. */
/* cores[0..n): one entry per physical core: cls = efficiency class
 * (0 = performance, >0 = efficiency), mask = that core's logical
 * processors (single group). Returns 1 when the box is HYBRID and
 * the class guard is warranted; *pmask then holds the
 * performance-class logical set. 0 = uniform/empty/malformed:
 * leave affinity untouched. np/ne always filled (core counts by
 * class; telemetry uses them on the uniform path too). */
static int tp_topo_policy(const tp_topo_scan_t *cores, int n,
                          uint64_t *pmask, uint64_t *emask,
                          int *np, int *ne) {
    uint64_t pm = 0, em = 0;
    int p = 0, e = 0;
    *pmask = 0;
    *emask = 0;
    *np = 0;
    *ne = 0;
    if (n <= 0 || n > 256) return 0;
    for (int i = 0; i < n; i++) {
        if (cores[i].mask == 0) return 0;   /* malformed scan */
        if (cores[i].cls == 0) { pm |= cores[i].mask; p++; }
        else { em |= cores[i].mask; e++; }
    }
    *np = p;
    *ne = e;
    if (p == 0 || e == 0) return 0;   /* uniform (or degenerate) box */
    *pmask = pm;
    *emask = em;
    return 1;
}
/* ---- topo policy (EXTRACT-MARK END) ---- */

static uint64_t tp_topo_pmask;     /* 0 = not pinning */
static uint64_t tp_topo_emask;     /* /A1: E-class logical mask */
static int tp_topo_state = -1;     /* -1 unknown, 0 off, 1 pinning */
static int tp_topo_np, tp_topo_ne; /* telemetry core counts */
static int tp_topo_pw = 0;         /* P-lane width = P-CORE
                                      count (+1 caller HT slot when the
                                      P class has SMT); 0 = not pinning */
/* diagnostics: why the scans decided what they did (the on-box
 * log showed topo=off on a hybrid i3 with no way to tell which
 * leg failed). scan: 0=ok, -1=resolve failed, -2=probe/need failed,
 * -3=second call failed, -4=layout bad, -5=no core records;
 * cpuid: 0=not attempted, >0=records, -1=no leaf 0x1A,
 * -2=not hybrid (uniform/empty/hint), -3=ncpu out of range,
 * -4=affinity switch failed, 2=mixed classes with hint clear. */
static int tp_topo_diag_scan;
static int tp_topo_diag_cpuid;
static int tp_topo_diag_trip;     /* WHICH strict-walk check
                                   * tripped (1=Size<32 2=overrun
                                   * 3=GroupCount!=1 4=Group!=0
 * 5=overflow) -- the on-box
                                   * line said glpi=-4 with no way to
                                   * tell which leg failed. */
static unsigned tp_topo_diag_raw; /* offending record's
                                   * Size | GroupCount<<12 |
                                   * EfficiencyClass<<28 (raw, for
                                   * the [TOPO] line). */
static unsigned tp_topo_diag_1a;  /* packed leaf-0x1A type
                                   * census (up to 4 distinct types,
                                   * nibble-packed, hex) so a masked
                                   * or quirky firmware is visible. */
static int tp_topo_diag_ff;       /* foundry-leg outcome
                                   * (0=not tried, >0 = hybrid+used,
                                   * -1 = not hybrid, -2 = no P/E
                                   * split) */
static int tp_topo_ec_max;        /* the highest raw
                                   * EfficiencyClass the GLPIEx walk
                                   * observed = the P class's value
                                   * (0 = uniform box / GLPI leg did
                                   * not run; visible in the [TOPO]
                                   * line as ecmax=, the on-box
                                   * fingerprint of the class split:
                                   * Alder Lake hybrids show
                                   * ecmax=1 with np P-cores) */
static int tp_topo_env_out;        /* BRAN_TP_TOPO=0/off seen */

/* Fill the scan array; -1 on any query/layout surprise (the caller
 * takes the no-affinity path). Single group only.
 * the walk KEEPS its strict per-record checks (a partial core
 * set would pin the caller to an incomplete P mask -- pinning safety
 * beats engagement), but every trip now lands in tp_topo_diag_trip
 * with the offending record's raw header fields so the [TOPO] line
 * is self-diagnosing. The on-box log (real Windows, i3-1215U)
 * showed glpi=-4 with no further detail; the rig repro (wine) trips
 * the GroupCount!=1 check (wine emits union-padded core records:
 * Size=48, GroupCount=0). The next on-box [TOPO] line names its own
 * trip.
 * THE HARD ABORT WAS THE BUG. The 
 * on-box log (real Windows 11, i3-1215U) finally named its trip:
 * glpi=-4 trip=3 raw=10000030 = Size=48, "GroupCount" reads 0,
 * "EfficiencyClass"=1 -- the SAME shape wine emits. THE HEALED
 * WALK: never abort on one record's shape. For each core record it
 * tries the GA candidates at the 8-aligned offsets, takes every
 * group-0 nonzero mask, and ORs the masks of one record into ONE
 * scan entry (a record IS one physical core). Records that yield no
 * mask are SKIPPED (diag trip recorded, walk continues); a record
 * whose mask overlaps a previous record is a malformed set -- bail
 * THEN (a double-counted logical would corrupt every derived mask).
 * GroupCount is used only as a hint: a nonzero GroupCount bounds
 * the candidate scan. This accepted the on-box record shape and
 * glpi=6 (six records parsed) with a clean, non-overlapping P/E
 * mask set. 's read of the raw= fields was wrong, though: it
 * assumed the on-box record keeps the layout with 16 bytes of
 * padding before a GA@+32 and EfficiencyClass at +8 -- see 
 * THE FIELDS WERE NEVER AT +8/+12/+16.
 * The real record (MSDN PROCESSOR_RELATIONSHIP + an on-wine GLPIEx
 * hex dump, scripts/topo_dump.c) is Flags@+8, EfficiencyClass@+9,
 * RelativePerformance@+10, RelativeEfficiency@+12, Reserved[16],
 * GroupCount@+30, GroupMask@+32, Size=48: the "GroupCount reads 0"
 * walk stumbled on via candidates is the DOCUMENTED position. The
 * Flags (+8) = LTP_PC_SMT, so on the i3-1215U the 2 SMT P-cores
 * read "E" and the 4 non-SMT E-cores read "P" -- desc=P4+E2p,
 * every pin backwards (see the note at the struct). GroupCount
 * now reads +30; the +16/+24 GA candidates stay as lenient extras
 * (their Group/Mask/Reserved guards reject them on real records). */
static uint64_t tp_record_ga_extract(const BYTE *rec, DWORD size)
{
    /* Collect group-0 masks from the 8-aligned GA candidate slots in
     * a core record. The documented ABI puts the single-group GA at
 * +32; +16/+24 are the lenient fallbacks for record
     * shapes the strict layout does not cover. A candidate counts
     * iff its Group word is 0 and its Mask is nonzero. Return the OR
     * of all accepted masks (0 = nothing). */
    uint64_t acc = 0;
    if (size < 24) return 0;         /* not even header + one GA */
    /* GroupCount at +30 (needs 32 bytes of record). The value
     * is only a HINT (a nonzero GC bounds the candidate scan); a
     * short record or a zero GC scans every 8-aligned slot. */
    DWORD ngc = size >= 32 ? (DWORD)*(const WORD *)(rec + 30) : 0;
    DWORD last = size - sizeof(TP_GA);   /* last full GA slot */
    for (DWORD at = 16; at + sizeof(TP_GA) <= size; at += 8) {
        if (ngc && at >= 16 + ngc * sizeof(TP_GA) && at > 32)
            break;                    /* doc-ABI bound: past GroupCount GAs */
        const TP_GA *ga = (const TP_GA *)(const void *)(rec + at);
        if (ga->Group != 0) continue;
        if (ga->Mask == 0) continue;
        /* guard: a Group word is 2 bytes at +8 of the GA; a real GA
         * has Reserved[3]=0 -- a nonzero reserved blob means this
         * 8-aligned slot is padding, not a GA */
        if (ga->Reserved[0] | ga->Reserved[1] | ga->Reserved[2]) {
            /* wine's shape: GA@+32 with zero Reserved passes; the
             * doc-ABI GA@+16 on wine reads Mask=0 and is skipped by
             * the Mask==0 test above. A reserved-blob slot is junk
             * unless it is the ONLY candidate left (pure padding
             * rows are skipped conservatively). */
            continue;
        }
        acc |= (uint64_t)ga->Mask;
        if (at >= last) break;
        (void)last;
    }
    return acc;
}

static int tp_topo_scan(tp_topo_scan_t *out, int max) {
    static tp_GLPIEx_t pGLPI;
    static int resolved;
    if (!resolved) {
        resolved = 1;
        HMODULE k32 = GetModuleHandleA("kernel32.dll");
        if (k32)
            pGLPI = (tp_GLPIEx_t)(void (*)(void))GetProcAddress(
                k32, "GetLogicalProcessorInformationEx");
    }
    if (!pGLPI) { tp_topo_diag_scan = -1; return -1; }
    /* PROBE FIX: the documented GLPIEx size query is a FAILING
     * call -- Buffer=NULL returns FALSE with ERROR_INSUFFICIENT_BUFFER
 * and writes the required size to *need. The probe treated
     * that expected FALSE as a hard failure, so tp_topo_scan bailed
     * on EVERY box (hybrid or not) and topo=off was universal: the
     * P/E class guard, the spawn-time affinity, and the video-thread
     * self-pin were all dead code since the day they shipped -- the
 * on-box log (topo=off on a 2P+4E machine, workers scattered
     * across E-cores) is the direct fingerprint. New contract: the
     * probe succeeds iff `need` comes back plausible; a hard API
     * failure leaves need=0 and still bails. */
    DWORD need = 0;
    pGLPI(TP_REL_PROC_CORE, NULL, &need);
    if (need < sizeof(TP_SLPIEX)) { tp_topo_diag_scan = -2; return -1; }
    BYTE *buf = (BYTE *)malloc(need ? need : 1);
    if (!buf) { tp_topo_diag_scan = -2; return -1; }
    if (!pGLPI(TP_REL_PROC_CORE, buf, &need)) {
        free(buf);
        tp_topo_diag_scan = -3;
        return -1;
    }
    int n = 0;
    uint64_t seen = 0;   /* every logical claimed so far -- the
                          * overlap guard (a double-counted logical
                          * means the record set is corrupt: bail) */
    DWORD off = 0;
    while (off + sizeof(TP_SLPIEX) <= need) {
        TP_SLPIEX *e = (TP_SLPIEX *)(void *)(buf + off);
        if (e->Size < 8 || e->Size > need - off) {
            /* header itself is untrustworthy (a Size that cannot
             * advance the walk or overruns the buffer) */
            tp_topo_diag_trip = e->Size < sizeof(TP_SLPIEX) ? 1 : 2;
            tp_topo_diag_raw = (unsigned)e->Size
                | ((unsigned)e->Processor.GroupCount << 12)
                | ((unsigned)e->Processor.EfficiencyClass << 28);
            free(buf);
            tp_topo_diag_scan = -4;
            return -1;
        }
        if (e->Size < sizeof(TP_SLPIEX)) {
            /* a record shorter than the real 48-byte core
             * shape (pre-Win10 legacy or garbage). SKIP it and keep
             * walking instead of aborting the whole scan: a box
             * whose records are all short degrades to "no records"
             * (uniform / no pinning), never to a corrupt mask. */
            off += e->Size;
            continue;
        }
        if (e->Relationship == TP_REL_PROC_CORE) {
            /* healed extraction: GA candidates at the 8-aligned
             * slots; GroupCount is a hint, not a gate */
            uint64_t m = tp_record_ga_extract(buf + off, e->Size);
            int ec = e->Processor.EfficiencyClass;
            if (m == 0 || n >= max || ec > 7) {
                /* EC > 7 is beyond any shipping silicon
                 * (Alder/Raptor/Meteor/Strix use 0..2) -- a garbage
                 * EC would win the max-EC classification and pin
                 * the whole pool to a one-record mask, so those
                 * records are skipped like any other odd shape. */
                tp_topo_diag_trip = m == 0 ? 3 : (ec > 7 ? 6 : 5);
                tp_topo_diag_raw = (unsigned)e->Size
                    | ((unsigned)e->Processor.GroupCount << 12)
                    | ((unsigned)e->Processor.EfficiencyClass << 28);
                if (m == 0 || ec > 7) {
                    off += e->Size;   /* SKIP the odd record, keep walking */
                    continue;
                }
                free(buf);
                tp_topo_diag_scan = -4;
                return -1;
            }
            if (m & seen) {
                /* two records claim the same logical: corrupt set */
                tp_topo_diag_trip = 4;
                tp_topo_diag_raw = (unsigned)e->Size
                    | ((unsigned)e->Processor.GroupCount << 12)
                    | ((unsigned)e->Processor.EfficiencyClass << 28);
                free(buf);
                tp_topo_diag_scan = -4;
                return -1;
            }
            seen |= m;
            out[n].cls = ec;   /* raw EC; normalized below */
            out[n].mask = m;
            out[n].smt = __builtin_popcountll(m);
            n++;
        }
        off += e->Size;
    }
    free(buf);
    /* max-EC-wins. The performance class is the HIGHEST
     * EfficiencyClass observed (MSDN: "a core with a higher value ...
     * has intrinsically greater performance"; Intel's 12th-gen guide
     * says the same; wine sets EC=1 on its performance cluster; field
     * reports on hybrid parts: P EC>=1, E 0). Every other class is E.
     * All records equal (uniform box) -> a single class -> the policy
     * below sees e==0 and reports no split, which is exactly the
     * documented "EfficiencyClass is only nonzero on heterogeneous
     * systems" contract. Normalized to the cls 0=P/1=E contract that
     * tp_topo_policy and the CPUID-fallback entries already use. */
    if (n > 0) {
        int ecmax = 0;
        for (int i = 0; i < n; i++)
            if (out[i].cls > ecmax) ecmax = out[i].cls;
        tp_topo_ec_max = ecmax;
        for (int i = 0; i < n; i++)
            out[i].cls = (out[i].cls == ecmax) ? 0 : 1;
    }
    tp_topo_diag_scan = n;
    return n;
}
/* ---- topo scan (EXTRACT-MARK END) ---- */

/* Owner-thread-only lazy init (the spawn path and the video-thread
 * self-pin both run on the thread that owns the decoder -- the same
 * documented single-writer class as the tp_* statics).
 *
 * CONTRACT: hybrid P-class pinning is ON BY DEFAULT. The 
 * opt-in made the whole stack dead code on the one hybrid box we
 * actually target (on-box log: topo=off on an i3-1215U -- either
 * the GLPIEx scan still fails on real Win11 or a stale
 * environment), while the on-box heavy-keyframe entropy stage runs
 * exactly the fingerprint of the serial 2-tile entropy chain
 * landing on Gracemont E-cores while P-cores idle. NORMAL-priority
 * pinned lanes are the classic media-player placement (affinity
 * chooses WHERE, priority still yields); the browser keeps the
 * E-cores plus every P-cycle we sleep. BRAN_TP_TOPO=0/off opts out
 * (manual kill switch), =1/on is the explicit old opt-in. The scan
 * order is GLPIEx first, then the CPUID leaf-0x1A fallback for boxes
 * where the Ex API refuses. */
static int tp_topo_pin;   /* hybrid pinning engaged ( default 1) */
static int tp_topo_via_cpuid;   /* fallback path won (telemetry) */

/* CPUID hybrid fallback: leaf 0x1A EAX[31:24] = native model id of
 * the core the CURRENT logical CPU belongs to (Intel-documented:
 * 0x40 = performance-core hybrid part, 0x20 = efficient-core).
 * FIX: the gate read CPUID.(7,0).EDX[19] as "hybrid" --
 * the documented hybrid-part bit is EDX[15] (leaf 7 subleaf 0), and
 * 19 is not it, so the fallback was dead code wherever EDX[19] is
 * clear (diffed against this line is unchanged since the
 * era -- it only ever won on boxes that happened to set bit 19).
 * New contract: the leaf-7 bit is a HINT, not a gate -- the per-logical
 * leaf-0x1A types are ground truth, so the scan always runs when
 * leaf 0x1A exists and a MIXED 0x40/0x20 classification is accepted
 * even with the hint bit clear (some virtualizers mask it); a uniform
 * or empty classification still exits "not a hybrid part". */
static int tp_topo_scan_cpuid(tp_topo_scan_t *out, int max) {
    int info[4];
    __cpuid(info, 0);
    if (info[0] < 0x1A) { tp_topo_diag_cpuid = -1; return 0; }
    __cpuidex(info, 7, 0);
    int hyb = (info[3] >> 15) & 1;   /* EDX[15] = hybrid part */
    if (!hyb) tp_topo_diag_cpuid = -2;
    SYSTEM_INFO si;
    GetSystemInfo(&si);
    int ncpu = (int)si.dwNumberOfProcessors;
    if (ncpu < 2 || ncpu > 64 || ncpu > max) {
        if (!tp_topo_diag_cpuid) tp_topo_diag_cpuid = -3;
        return 0;
    }
    HANDLE self = GetCurrentThread();
    DWORD_PTR oldmask = SetThreadAffinityMask(self, (DWORD_PTR)1);
    if (!oldmask) { tp_topo_diag_cpuid = -4; return 0; }
    int n = 0;
    /* type census -- remember up to 4 distinct observed
     * leaf-0x1A types (nibble-packed into tp_topo_diag_1a) so a
     * firmware that reports anything other than the documented
 * 0x40/0x20 pair is VISIBLE in the [TOPO] line. The 
     * on-box log showed cpuid=0 (the only silent exit: hint set,
     * zero recognizable types) with no way to see what the leaf
     * actually returned. */
    int types[4] = {0, 0, 0, 0}, ntypes = 0;
    for (int i = 0; i < ncpu; i++) {
        if (!SetThreadAffinityMask(self, (DWORD_PTR)1 << i)) continue;
        Sleep(1);   /* Sleep(0) does not deschedule a running
                     * thread on real Windows when no equal-priority
                     * thread is ready -- the read could land on the
                     * cpu we never left. One-time startup cost. */
        __cpuid(info, 0);            /* serialize after migration */
        __cpuid(info, 0x1A);
        int type = (info[0] >> 24) & 0xFF;
        {
            int seen = 0;
            for (int t = 0; t < ntypes; t++) seen |= (types[t] == type);
            if (!seen && ntypes < 4) types[ntypes++] = type;
        }
        /* leaf 0xB sublevel 0 EBX[15:0] = logical processors
         * at the SMT level of THIS cpu (2 on a hyperthreaded P, 1 on
         * an E / non-SMT P). The per-logical entries this scan emits
         * need it to group P-logicals into P-CORES for the lane
         * width (see tp_topo_init). Leaf unavailable (EBX=0) or
         * nonsense -> 1 = "no SMT information", the conservative
         * P-logical width. */
        int smtw = 1;
        {
            int binfo[4];
            __cpuidex(binfo, 0xB, 0);
            if (binfo[0] != 0 || binfo[1] != 0) {
                int w = binfo[1] & 0xFFFF;
                if (w >= 1 && w <= 64) smtw = w;
            }
        }
        if (type == 0x40) {          /* performance core */
            out[n].cls = 0;
            out[n].mask = (uint64_t)1 << i;
            out[n].smt = smtw;
            n++;
        } else if (type == 0x20) {  /* efficient core */
            out[n].cls = 1;
            out[n].mask = (uint64_t)1 << i;
            out[n].smt = smtw;
            n++;
        }
        /* other values (0x00/0x10/0x30): reserved classes -- skip
         * the CPU entirely rather than guess */
    }
    SetThreadAffinityMask(self, oldmask);
    for (int t = 0; t < ntypes; t++)
        tp_topo_diag_1a |= ((unsigned)(types[t] & 0xF) << (t * 4));
    /* TWO-VALUE HEURISTIC: some hybrid firmwares/BIOSes report
     * non-standard core-type ids (or the values are masked). If the
     * census found EXACTLY TWO distinct non-zero types, classify the
     * numerically LARGER as the performance class (the documented
     * pair 0x40/0x20 has Core > Atom, and every hybrid generation
     * since keeps that ordering). This is only consulted when the
     * strict 0x40/0x20 read produced nothing -- never overrides a
     * recognized classification. */
    if (n == 0 && ntypes == 2 && types[0] && types[1]) {
        int hi = types[0] > types[1] ? types[0] : types[1];
        int lo = types[0] > types[1] ? types[1] : types[0];
        if (hi != lo) {
            int per[64];
            int ok = 1;
            for (int i = 0; i < ncpu && i < 64; i++) per[i] = -1;
            DWORD_PTR om = SetThreadAffinityMask(self, (DWORD_PTR)1);
            if (om) {
                for (int i = 0; i < ncpu && i < 64; i++) {
                    if (!SetThreadAffinityMask(self, (DWORD_PTR)1 << i)) {
                        ok = 0; break;
                    }
                    Sleep(1);
                    __cpuid(info, 0);
                    __cpuid(info, 0x1A);
                    int type = (info[0] >> 24) & 0xFF;
                    per[i] = (type == hi) ? 0 : (type == lo) ? 1 : -1;
                    /* leaf 0xB SMT width for the pw derivation,
                     * exactly like the main loop's entries */
                    if (per[i] >= 0 && n < max) {
                        int smtw = 1;
                        int binfo[4];
                        __cpuidex(binfo, 0xB, 0);
                        if (binfo[0] != 0 || binfo[1] != 0) {
                            int w = binfo[1] & 0xFFFF;
                            if (w >= 1 && w <= 64) smtw = w;
                        }
                        out[n].cls = per[i];
                        out[n].mask = (uint64_t)1 << i;
                        out[n].smt = smtw;
                        n++;
                    }
                }
                SetThreadAffinityMask(self, om);
            } else ok = 0;
            if (ok) {
                int p = 0, e = 0;
                for (int i = 0; i < ncpu && i < 64; i++) {
                    if (per[i] == 0) p++;
                    else if (per[i] == 1) e++;
                }
                if (p > 0 && e > 0) {
                    tp_topo_diag_cpuid = 3;  /* heuristic split won */
                    return n;
                }
                n = 0;   /* no split after all: fall through */
            }
        }
    }
    /* accept mixed-class results with the leaf-7 hint clear
     * (the types are the ground truth); uniform/empty + hint clear
     * stays the "not a hybrid part" exit. */
    if (n > 0 && !hyb) {
        int p = 0, e = 0;
        for (int i = 0; i < n; i++) { if (out[i].cls == 0) p++; else e++; }
        if (p > 0 && e > 0)
            tp_topo_diag_cpuid = 2;   /* mixed classes, hint masked */
        else {
            tp_topo_diag_cpuid = -2;
            return 0;
        }
    } else if (n == 0 && !tp_topo_diag_cpuid) {
        /* the old code's ONLY silent exit -- hint set, zero
         * recognizable types, census now visible in the [TOPO] line */
        tp_topo_diag_cpuid = -5;
    }
    return n;
}

static void tp_topo_init(void) {
    if (tp_topo_state >= 0) return;
    tp_topo_state = 0;
    tp_topo_pin = 0;
    tp_topo_via_cpuid = 0;
    tp_topo_np = tp_topo_ne = 0;
    const char *te = getenv("BRAN_TP_TOPO");
    if (te && *te && (!strcmp(te, "0") || !strcmp(te, "off"))) {
        tp_topo_env_out = 1;   /* visible in the [TOPO] line --
 * a stale opt-out from the 
                                * experiments silently disabled ALL
                                * pinning on hybrid laptops */
        return;                    /* explicit opt-out */
    }
    tp_topo_pin = 1;               /* default on for hybrid boxes */
    tp_topo_scan_t sc[256];
    int n = tp_topo_scan(sc, 256);
    uint64_t pm = 0;
    int have = 0, via_ff = 0;
    if (n > 0 &&
        tp_topo_policy(sc, n, &pm, &tp_topo_emask,
                       &tp_topo_np, &tp_topo_ne)) {
        have = 1;                    /* source 1: strict GLPI */
    } else {
        /* run the CPUID leg even when GLPI PARSED but said
         * "uniform" (n > 0, no E cores) -- a cross-check, because
         * some hybrid firmwares report EfficiencyClass=0 for every
         * core through the Ex API while the per-logical leaf-0x1A
 * types still split. The on-box line (glpi=-4,
         * cpuid=0, np=0 ne=0 on a real i3-1215U) proves the old
         * two-leg stack can end up with NOTHING pinning on a hybrid
         * box; the leaf walk is cheap (one-time startup) and only a
         * genuine 0x40/0x20 (or two-value heuristic) split can win.
         * On uniform boxes it exits -2 and changes nothing. */
        int nc = tp_topo_scan_cpuid(sc, 256);
        if (nc > 0 &&
            tp_topo_policy(sc, nc, &pm, &tp_topo_emask,
                           &tp_topo_np, &tp_topo_ne)) {
            have = 1;
            tp_topo_via_cpuid = 1;
            n = nc;
        }
    }
    if (!have) {
        /* source 3: the foundry's LENIENT GLPI parse. It
         * accepts any record Size >= the mirror and loops every
         * GroupCount entry, so it survives record shapes the strict
         * walk rejects. Returns group-0 per-CORE class counts, so
         * the pw derivation below uses np as the P-core count
         * exactly like the strict-GLPI branch. */
        uint64_t fpm = 0, fem = 0;
        int fpc = 0, fec = 0;
        int ffr = av1ff_topo_masks(&fpm, &fem, &fpc, &fec);
        if (ffr == 1) {
            pm = fpm;
            tp_topo_emask = fem;
            tp_topo_np = fpc;
            tp_topo_ne = fec;
            have = 1;
            via_ff = 1;
            tp_topo_diag_ff = 1;
        } else if (ffr == 2) {
            tp_topo_diag_ff = -2;   /* scanned: uniform, no P/E split */
        } else {
            tp_topo_diag_ff = -3;   /* scan itself failed (no records) */
        }
    } else if (tp_topo_diag_ff == 0) {
        tp_topo_diag_ff = -1;        /* not needed: an earlier leg won */
    }
    if (!have) { tp_topo_pin = 0; return; }
    if (1) {
        tp_topo_pmask = pm;
        tp_topo_state = 1;
        /* ( A1 width fix): the P-lane width is the
         * P-CORE count (plus the caller lane's HT slot when the P
 * class has SMT), NOT the P-LOGICAL count. A1 pinned
         * pw=popcount(pmask) worker lanes to the P set: on a
         * 2P(HT)+4E box that stacked 3 entropy lanes + the video
         * thread onto the 2 P-cores' HT halves while 2 of 4 E-cores
 * never received a lane -- the on-box log ran
         * decode-bound at 4.06 cores avg with E-cores idle. The
         * corrected split: one worker lane per P-CORE, the video
         * thread (lane 0) on the P HT siblings, one lane per
         * E-core. GLPI records are per-core, so np IS the P-core
         * count; the CPUID fallback emits per-logical entries, so
         * the P SMT width is sampled per-logical via leaf 0xB
         * (out[].smt) and pcores = P-logical / SMT. BRAN_TP_PW=N
         * pins the width manually; BRAN_TP_PW=logical restores the
 * behavior for on-box A/B. */
        int plogical = __builtin_popcountll(pm);
        int pcores = tp_topo_np;
        if (tp_topo_via_cpuid && !via_ff) {
            int smtP = 0;
            for (int i = 0; i < n; i++)
                if (sc[i].cls == 0 && sc[i].smt > smtP) smtP = sc[i].smt;
            if (smtP >= 1 && plogical >= smtP && (plogical % smtP) == 0)
                pcores = plogical / smtP;
            else
                pcores = plogical;   /* no trustworthy SMT info */
        } else if (via_ff) {
            /* the foundry source reports PER-CORE counts; the
             * foundry's records do not carry per-core masks here,
             * so the conservative HT-slot rule applies via the
             * plogical > pcores test below (a 2P(HT)+4E box: 4
             * P-logicals / 2 P-cores -> pw 3 = 2 P-lanes + the
             * caller's HT slot -- the same shape as the GLPI leg). */
        }
        int pw = (plogical > pcores) ? pcores + 1 : pcores;
        {
            const char *pe = getenv("BRAN_TP_PW");
            if (pe && *pe) {
                if (!strcmp(pe, "logical"))
                    pw = plogical;               /* A/B twin */
                else {
                    int pv = atoi(pe);
                    if (pv >= 1 && pv <= 16) pw = pv;
                }
            }
        }
        if (pw < 1) pw = 1;
        tp_topo_pw = pw;
    }
}

/* Player-facing: restrict the CALLING thread (the video thread /
 * pool owner: entropy lane 0 + presentation) to the P-class set.
 * inert unless BRAN_TP_TOPO=1 opted in. */
int av1_sched_topo_pin_self(void) {
    tp_topo_init();
    if (!tp_topo_pin || tp_topo_state != 1) return 0;
    return SetThreadAffinityMask(GetCurrentThread(),
                                 (ULONG_PTR)tp_topo_pmask) != 0;
}

/* the P-lane width for lane-placement splits (pool spawn,
 * foundry spawn, worker budget): P-CORE count + the caller's HT
 * slot when the P class is hyperthreaded. 0 = no pinning / not
 * hybrid. See the tp_topo_init block for the derivation and the
 * BRAN_TP_PW override. */
int av1_tp_pw_lanes(void) {
#ifdef _WIN32
    tp_topo_init();
    if (tp_topo_pin && tp_topo_state == 1 && tp_topo_pw >= 1)
        return tp_topo_pw;
#endif
    return 0;
}

/* Telemetry for the [DECODE] start header. 'p' = pinning engaged,
 * 'c' = won via the CPUID fallback (logical-core counts). */
const char *av1_sched_topo_desc(void) {
    tp_topo_init();
    static char buf[24];
    if (tp_topo_state == 1)
        snprintf(buf, sizeof buf, "P%d+E%d%s%s", tp_topo_np,
                 tp_topo_ne, tp_topo_pin ? "p" : "",
                 tp_topo_via_cpuid ? "c" : "");
    else if (tp_topo_np > 0)
        snprintf(buf, sizeof buf, "uni%d", tp_topo_np);
    else
        snprintf(buf, sizeof buf, "off");
    return buf;
}

/* one self-diagnosing line for the [TOPO] banner -- the
 * on-box log showed topo=off on a hybrid i3-1215U with NO way to
 * tell which leg failed (GLPIEx? the CPUID bit? a stale env opt-out?).
 * Codes: glpi 0=ok(>0=records), -1=resolve, -2=probe/need, -3=call2,
 * -4=layout; cpuid 0=not attempted, >0=records, -1=no leaf 0x1A,
 * -2=not hybrid, -3=ncpu range, -4=affinity, 2=mixed+hint-masked,
 * 3=two-value heuristic split, -5=hint set but no recognized
 * types (; see t1a=);
 * env_out=1 => BRAN_TP_TOPO=0/off is set in the environment (remove it
 * to re-enable hybrid pinning).
 * adds: trip= WHICH strict-walk check tripped (1=Size<32
 * 2=overrun 3=GroupCount!=1 4=Group!=0 5=overflow); raw= the offending
 * GLPI record's Size | GroupCount<<12 | EffClass<<28 (hex); t1a= the
 * leaf-0x1A type census, up to 4 distinct types nibble-packed (hex;
 * e.g. t1a=0420 = the documented 0x40/0x20 pair); ff= the foundry-leg
 * outcome (1=hybrid masks borrowed, -1=not needed, -2=scanned:
 * uniform/no P-E split, -3=scan failed, 0=not tried).
 * adds ecmax= (the highest EfficiencyClass the
 * GLPIEx walk observed = the P class's raw value; 0 = uniform box or
 * the GLPI leg never classified) and trip=6 (EfficiencyClass > 7 --
 * the garbage guard). The healthy hybrid line reads
 * desc=P2+E4p ... np=2 ne=4 pw=3 ecmax=1; a line reading
 * desc=P4+E2p np=4 ne=2 is the class-inversion fingerprint (the
 * walk is classifying by the wrong byte again). */
const char *av1_sched_topo_diag(void) {
    tp_topo_init();
    static char buf[288];
    snprintf(buf, sizeof buf,
             "[TOPO] desc=%s pin=%d env_out=%d glpi=%d cpuid=%d "
             "via_cpuid=%d np=%d ne=%d pw=%d ecmax=%d trip=%d raw=%x "
             "t1a=%x ff=%d",
             av1_sched_topo_desc(), tp_topo_pin, tp_topo_env_out,
             tp_topo_diag_scan, tp_topo_diag_cpuid, tp_topo_via_cpuid,
             tp_topo_np, tp_topo_ne, tp_topo_pw, tp_topo_ec_max,
             tp_topo_diag_trip, tp_topo_diag_raw, tp_topo_diag_1a,
             tp_topo_diag_ff);
    return buf;
}
#endif /* _WIN32 */

/* topology-aware TASK-SPLIT default. The OFF
 * default punished every box for the hybrid-laptop AUTO disaster
 * (8 scattered lanes syncing at the slowest E-core, no pinning).
 * That scatter is fixed (the GLPIEx probe + the A1 P-lane
 * width + spawn-time pinning), and with the split+lfpipe pair
 * is bit-exact -- measured +6.5% wall on a 2-real-core box over
 * rule: arm when the box has >= 2 P-class cores of lane budget
 * (REAL cores, not worker count); stay fused on E-starved hybrids
 * and single-cores. BRAN_NO_RECONTASKS / BRAN_RECONTASKS stay the
 * hard overrides (the twin gates). */
int av1_rt_split_default(void) {
#ifdef _WIN32
    tp_topo_init();
    if (tp_topo_state == 1 && tp_topo_pw >= 2)
        return 1;                     /* hybrid with >=2 P lanes */
    if (tp_topo_state == 1)
        return 0;                     /* hybrid, E-starved */
    SYSTEM_INFO si;
    GetSystemInfo(&si);
    return si.dwNumberOfProcessors >= 2 ? 1 : 0;   /* uniform box */
#else
    long ln = sysconf(_SC_NPROCESSORS_ONLN);
    return (ln >= 2) ? 1 : 0;
#endif
}

/* ---- warm-pool stack note -----------------------------------------
 * The tile pool workers are PERSISTENT threads; a decoder
 * destroy/create cycle (the player's reset-seek) re-dispatches the
 * SAME warm workers for the NEW decoder. The suspected class here
 * (a decode-path cell read before it is written, seeded by the
 * previous decoder's stack locals) was TESTED and ELIMINATED with a
 * dispatch-time stack scrub pinned to 0xAA: a poisoned warm stack
 * flaked at exactly the same rate as a zeroed one, which means the
 * corruption was a genuine cross-thread data race (phase-1 writes
 * vs phase-2 replay reads -- closed by the group phase fence in
 * rt_help / av1ff_recon_once), not stale stack bytes. The scrub
 * itself was removed: it fixed nothing and cost a memset per
 * dispatch. Fresh-page semantics still hold for any genuinely
 * un-written cell (a cold pool decoded bit-exact for hundreds of
 * runs), and the exactness battery gates regressions. */
static void tp_pool_worker_body(int slot) {
    AV1_PROF_OFF();   /* keep the owning thread's prof stack exact */
#ifdef _WIN32
    int mm_last = 0;
    tp_mm_bind_worker(slot);   /* MMCSS bind + EcoQoS guard */
#endif
    for (;;) {
        TP_SEM_WAIT(&g_tppool.start);
#ifdef _WIN32
        tp_mm_apply(slot, &mm_last);   /* ladder -> avrt prio */
#endif
        if (g_tppool.stop) break;
        if (slot < g_tppool.lanes) {
            /* entropy-grind dispatch: this worker's decode stamps
             * must not feed the display pipeline's wedge watchdog
             * (the grind's liveness is the pass deadline's business,
             * not the watchdog's -- a healthy grind must never mask a
             * wedged video thread). The calling thread (the grind
             * thread) already carries the flag; the POOL workers take
             * it for this dispatch and restore after. */
            extern _Thread_local int av1_ent_tls_no_stamp;
            int prev_stamp = av1_ent_tls_no_stamp;
            if (g_tppool.jobs[slot].d && g_tppool.jobs[slot].d->entropy_only)
                av1_ent_tls_no_stamp = 1;
            av1_tp_run_tiles(&g_tppool.jobs[slot]);
            av1_ent_tls_no_stamp = prev_stamp;
        }
        TP_SEM_POST(&g_tppool.done);
    }
}
#ifdef _WIN32
static DWORD WINAPI tp_pool_thread(LPVOID arg) {
    tp_pool_worker_body((int)(intptr_t)arg);
    return 0;
}
#else
static void *tp_pool_thread(void *arg) {
    tp_pool_worker_body((int)(intptr_t)arg);
    return NULL;
}
#endif

/* Grow the pool to `want` extra workers (bounded by AV1_TP_MAXW-1).
 * Returns the number of pool workers available. First call also
 * initializes the semaphores. Spawn failure degrades the lane count,
 * never the job set (the inline worker 0 drains all tickets). */
static int tp_pool_grow(int want) {
    if (want > AV1_TP_MAXW - 1) want = AV1_TP_MAXW - 1;
    if (want < 0) want = 0;
    if (g_tppool.nth == 0 && want > 0) {
        TP_SEM_INIT(&g_tppool.start);
        TP_SEM_INIT(&g_tppool.done);
        g_tppool.stop = 0;
        g_tppool.lanes = 0;
    }
    while (g_tppool.nth < want) {
#ifdef _WIN32
        /* CREATE_SUSPENDED so the topology class guard and the
         * spawn-time priority land BEFORE the thread can run (no
         * first-dispatch window on an E-core or at the wrong
         * priority); ResumeThread publishes it to the pool below. */
        tp_th_t t = CreateThread(NULL, 0, tp_pool_thread,
                                 (LPVOID)(intptr_t)g_tppool.nth,
                                 CREATE_SUSPENDED, NULL);
        if (!t) break;
        tp_topo_init();
        if (tp_topo_pin && tp_topo_state == 1) {
            /* A1: split pinning. Pool slot i is lane i+1: the
             * first P lanes get the P set (serial spine), lanes past
             * the P width get one dedicated E-core each (parallel
             * tile work); overflow lanes stay unpinned (OS balances).
             * pw==0 cannot happen here (state==1 implies a P mask),
             * but the guard keeps the degenerate case safe.
 * pw is the P-CORE width (av1_tp_pw_lanes),
             * not the P-logical count -- see tp_topo_init. */
            int pw = av1_tp_pw_lanes();
            int lane = g_tppool.nth + 1;
            if (pw >= 1 && lane < pw) {
                SetThreadAffinityMask(t, (ULONG_PTR)tp_topo_pmask);
            } else {
                uint64_t em = tp_topo_emask;
                uint64_t bit = 0;
                int idx = lane - (pw >= 1 ? pw : 1);
                while (em && idx >= 0) {
                    bit = em & (~em + 1);
                    if (idx == 0) break;
                    em ^= bit;
                    idx--;
                }
                if (bit)
                    SetThreadAffinityMask(t, (ULONG_PTR)bit);
            }
        }
        /* priority hardening: the on-box log proved tile
         * threading delivers ~zero speedup on spike frames while the
         * box has background load -- workers at NORMAL priority
         * timeslice as equals with every background app and the
         * frame waits for the SLOWEST tile. ABOVE_NORMAL puts the
         * decode lanes ahead of normal-priority noise (the classic
         * media-player ladder: audio TIME_CRITICAL, orchestrator
         * ABOVE_NORMAL, now the actual workhorses too). Workers
         * sleep on the start semaphore between dispatches, so idle
         * cost is zero. BRAN_TP_PRIO=0 keeps the old NORMAL behavior
         * (A/B knob), 2 = HIGHEST for hostile boxes. */
        {
            /* steady-lanes: workers are plain NORMAL priority
 * by default. The ABOVE_NORMAL default and the 
             * ladder that followed it were two of the five changes
 * that made every post- version slower on the real
             * box: a priority-boosted decode lane timeslices
             * WORSE under a browser + DWM + audio mix (the on-box
 * log: EMERG-mode samples averaged 68ms vs
             * NORMAL's 39ms -- escalation is the disease, not the
             * cure). BRAN_TP_PRIO=1/2 stays as the manual A/B pin
             * (0/absent = NORMAL). */
            static int tp_prio = -1;   /* benign lazy init: all
                writers store the same value (documented class, same
                as lf_sse2_ok); spawn path only, never per-symbol. */
            if (tp_prio < 0) {
                tp_prio = 0;
                const char *pe = getenv("BRAN_TP_PRIO");
                if (pe && *pe) {
                    int pv = atoi(pe);
                    if (pv >= 0 && pv <= 2) tp_prio = pv;
                }
            }
            if (tp_prio == 1)
                SetThreadPriority(t, THREAD_PRIORITY_ABOVE_NORMAL);
            else if (tp_prio == 2)
                SetThreadPriority(t, THREAD_PRIORITY_HIGHEST);
            /* default 0: leave the OS default (NORMAL) in place */
        }
        ResumeThread(t);   /* affinity + priority applied; run */
#else
        tp_th_t t;
        if (pthread_create(&t, NULL, tp_pool_thread,
                           (void *)(intptr_t)g_tppool.nth) != 0) break;
#endif
        g_tppool.th[g_tppool.nth] = t;
        g_tppool.nth++;
    }
    return g_tppool.nth;
}

/* Player-facing telemetry: lanes the pool will use (0 when
 * BRAN_NO_TPTHREAD=1). Printed in the [DECODE] start header so the
 * on-box log is self-describing about the parallel configuration. */
static int av1_tp_worker_count(void);
int av1_tp_pool_workers(void) {
    return av1_tp_worker_count();
}

/* S-LANE: PHYSICAL core count (Windows only). Worker lanes
 * beyond the physical core count land on SMT siblings of cores that
 * are already running a lane: the decode's tile/entropy/LF phases are
 * L1/L2/L3-bound, so sibling lanes mostly contend for the same core
 * caches and INFLATE total CPU time (Task-Manager %) while buying
 * little wall time -- the ladder history ("8-lane burst torches
 * the shared power budget, mean sample time EMERG 68ms > NORMAL 39ms")
 * and the 15-strip measurement ("L3 churn leaks into the next
 * frame's tile decode, +15%") are both this effect measured. GLPI's
 * RelationProcessorCore entries count physical cores exactly (an
 * entry's mask carries that core's SMT bits); hybrid P+E parts count
 * P and E cores as distinct entries, which matches the A1 P+E
 * budget. GLPI failure or non-Windows: 0 (caller keeps the logical*/
int av1_phys_cpus(void) {
    static int cached = -1;
    if (cached < 0) {
        cached = 0;
#ifdef _WIN32
        DWORD need = 0;
        if (!GetLogicalProcessorInformation(NULL, &need)
            && GetLastError() == ERROR_INSUFFICIENT_BUFFER && need) {
            PSYSTEM_LOGICAL_PROCESSOR_INFORMATION buf =
                (PSYSTEM_LOGICAL_PROCESSOR_INFORMATION)malloc(need);
            if (buf) {
                DWORD got = need;
                if (GetLogicalProcessorInformation(buf, &got)) {
                    DWORD cnt = got
                        / sizeof(SYSTEM_LOGICAL_PROCESSOR_INFORMATION);
                    DWORD cores = 0;
                    for (DWORD i = 0; i < cnt; i++)
                        if (buf[i].Relationship == RelationProcessorCore)
                            cores++;
                    if (cores) cached = (int)cores;
                }
                free(buf);
            }
        }
#endif
    }
    return cached;
}

/* S-LANE: the lane budget = min(logical, physical) -- never
 * grows past the logical count, only shrinks off the SMT siblings.
 * BRAN_PHYSLANES=0 is the A/B twin: keeps the logical-count
 * budget for on-box comparison. Result feeds the existing per-pool
 * caps (AV1_TP_MAXW / LF_MAXW) unchanged. */
int av1_lane_budget(int logical) {
    if (logical < 1) logical = 1;
    int pc = av1_phys_cpus();
    if (pc < 1 || pc >= logical) return logical;
    const char *e = getenv("BRAN_PHYSLANES");
    if (e && *e && !strcmp(e, "0")) return logical;
    return pc;
}

/* A1 telemetry: the P-lane width of the current budget (0 when
 * not hybrid-pinned). Lanes >= pw are E-lanes. Printed in the player
 * banners so the on-box log shows the split (nw=8(p4) = 4 P-lanes +
 * 4 E-lanes). */
int av1_tp_pwidth(void) {
#ifdef _WIN32
    tp_topo_init();
    if (tp_topo_pin && tp_topo_state == 1)
        return tp_topo_pw >= 1 ? tp_topo_pw
                               : __builtin_popcountll(tp_topo_pmask);
#endif
    return 0;
}

/* A1b: hand the foundry the class masks (GLPIEx or the CPUID
 * leaf-0x1A fallback -- whichever won). The foundry's own GLPIEx
 * probe fails on boxes where the fallback succeeded (the on-box i3),
 * so it borrows these for its per-lane pinning. Single group only,
 * matching every other pin site. */
int av1_tp_topo_masks(uint64_t *pmask, uint64_t *emask) {
#ifdef _WIN32
    tp_topo_init();
    if (tp_topo_pin && tp_topo_state == 1) {
        *pmask = tp_topo_pmask;
        *emask = tp_topo_emask;
        return 1;
    }
#endif
    *pmask = 0;
    *emask = 0;
    return 0;
}

/*: the recon-task split mode that will govern this
 * playback ("off" / "auto" / "on"). With auto, the split arms for
 * tile groups whose count is below the worker budget -- i.e. 2-tile
 * streams on any box with >=3 workers, the configuration the on-box
 * log ran without it. */
const char *av1_tp_split_desc(void) {
    int r = rt_enabled();
    return r == 0 ? "off" : r == 1 ? "on" : "auto";
}

/* ---- the ladder is DELETED (both sides) ----
 * Five sessions of on-box evidence (, each log worse than
 * the last while every synthetic gate said "improved"):
 * 37.90 -> 38.65 -> 58.63 ms/frame effective on the
 * ended here. The log proved the ladder actively harms: mean
 * sample time EMERG 68ms > CRIT 61ms > NORMAL 39ms -- every
 * escalation bought the decode LESS CPU, not more (a HIGHEST-
 * priority 8-lane burst fights DWM + the browser's UI threads,
 * thrashes the scheduler, and torches the shared power budget).
 * What replaces it is nothing: plain NORMAL priorities, a small
 * lane count, semaphore-blocking workers, and the ring as the only
 * citizenship mechanism (ring full = decode sleeps; the OS gives
 * every core to whatever else is running). The exports below stay
 * for link compatibility and report the inert state honestly
 * (adapt=0 in the [DECODE] header). */
void av1_tp_set_urgency(int mode) {
    (void)mode;   /* inert -- tp_urg_pub stays 0, so any
                   * MMCSS-bound worker also never re-applies */
}

/* Player telemetry: is the adaptive ladder armed? (start-header
 * field adapt=; answer is always 0 -- the ladder is gone.) */
int av1_tp_adapt_active(void) {
    return 0;
}

/* Worker count: BRAN_NO_TPTHREAD=1 disables (twin gate for bit-exact
 * A/B), BRAN_THREADS=N pins a count, otherwise CPU count capped at 8.
 * Only ever called from the thread that owns the decoder. */
static int av1_tp_worker_count(void) {
    static int cached = -1;
    if (cached < 0) {
        int n = 1;
        const char *e = getenv("BRAN_NO_TPTHREAD");
        if (e && *e && strcmp(e, "0")) {
            cached = 0;
            return cached;
        }
        e = getenv("BRAN_THREADS");
        if (e && *e) {
            n = atoi(e);
        } else {
#ifdef _WIN32
            SYSTEM_INFO si;
            GetSystemInfo(&si);
            int nlogical = (int)si.dwNumberOfProcessors;
            n = nlogical;
            /* S-LANE: budget from physical cores (no SMT-sibling
             * lanes) on UNIFORM boxes. The hybrid branch below sets
             * its own budget (P-worker lanes + one E lane per core +
             * the caller's HT slot), which legitimately exceeds the
             * physical count by exactly the caller: the S-LANE cap
             * must not clip it, so the hybrid branch caps against
             * nlogical instead of the S-LANE result. */
            n = av1_lane_budget(n);
            /* idea: the P-class width is only the right budget
 * when the pool is actually P-PINNED -- which since 
             * is the default on hybrid boxes (BRAN_TP_TOPO=0 opts
             * out). On a uniform box (or opt-out) the OS balances
             * placement and nw must NOT shrink away from tiles on
             * many-tile content. */
            tp_topo_init();
            if (tp_topo_pin && tp_topo_state == 1) {
                int pw = av1_tp_pw_lanes();
                /* A1: the P-width cap left every E-core idle
 * while decode starved (on-box lanes 1-3 at 87%
                 * duty, 4 E-cores at 0%, every freeze decode-behind).
                 * Budget = P-width + E-count: P lanes carry the serial
                 * spine, E lanes add parallel tile/entropy throughput
                 * (one E-core each, dedicated). BRAN_TP_ELANES=0
 * restores the P-width cap (A/B twin). */
                int elanes = 1;
                const char *ee = getenv("BRAN_TP_ELANES");
                if (ee && *ee && !strcmp(ee, "0")) elanes = 0;
                int ne = elanes
                    ? __builtin_popcountll(tp_topo_emask) : 0;
                if (ne > 0 && pw >= 1) {
                    /* C1 FIX. The code kept the leftover
                     * `else if (pw < n) n = pw;` -- but the class
                     * masks PARTITION the logical cpus, so budget
                     * (pw+ne) == ncpus on every hybrid box, the
                     * `budget < n` guard never fired, and the else-if
                     * shrank the pool right back to the P width: the
 * on-box log ran nw=4(p4) with topo=P4+E4pc
                     * -- detection worked, budget did not, four
                     * E-cores idle through every decode-behind
                     * freeze. The budget now IS the lane count.
 * pw = P-CORE width, so budget =
                     * P-workers + every E-core + the caller lane:
                     * 7 lanes on a 2P(HT)+4E box (6 physical), the
                     * caller riding the P HT slot. Capped at the
                     * LOGICAL cpu count (the S-LANE physical cap
                     * does not apply -- see the S-LANE comment). */
                    int budget = pw + ne;
                    if (budget > AV1_TP_MAXW) budget = AV1_TP_MAXW;
                    if (budget > nlogical) budget = nlogical;
                    if (budget < pw) budget = pw; /* degenerate guard */
                    n = budget;
                } else if (pw >= 1 && pw < n) {
                    n = pw;   /* BRAN_TP_ELANES=0: the cap, exact */
                }
            }
#else
            n = (int)sysconf(_SC_NPROCESSORS_ONLN);
#endif
        }
        if (n < 1) n = 1;
        if (n > AV1_TP_MAXW) n = AV1_TP_MAXW;
        cached = n;
    }
    return cached;
}

/* Decode nt tiles in descs[] using up to nworkers lanes; worker 0 runs
 * inline on the calling thread, the rest are OS threads that drain the
 * same ticket. Tile context + CDF slot memory is cached in the decoder
 * and reused across frames. Returns 0 ok, -1 tile error, 2 alloc
 * failure (caller falls back to the sequential loop). */
static void *tp_bank_alloc(void **raw, size_t n);   /* (below) */

static int av1_tp_dispatch(av1dec_t *d, const av1_tp_desc_t *descs,
                           int nt, int nworkers) {
    int i, first_err = 0x7fffffff;
    /* tile rects (group-begin/end brackets + board geometry) */
    int rs[RT_MAX_TILES], re_[RT_MAX_TILES];
    int cs[RT_MAX_TILES], ce[RT_MAX_TILES];
    int nL;

    if (av1_tp_tiletime_on < 0)
        av1_tp_tiletime_on = getenv("BRAN_TILETIME") ? 1 : 0;

    for (i = 0; i < nworkers; i++) {
        if (!d->tp_t[i]) {
            d->tp_t[i] = tp_bank_alloc(&d->tp_t_raw[i],
                                       sizeof(av1_tile_t));
        }
        if (!d->tp_cdf[i]) {
            d->tp_cdf[i] = tp_bank_alloc(&d->tp_cdf_raw[i],
                                         sizeof(av1_cdf_ctx_t));
        }
        if (!d->tp_t[i] || !d->tp_cdf[i]) return 2;
    }
    if (!d->tp_upd) {
        d->tp_upd = malloc(sizeof(av1_cdf_ctx_t));
        if (!d->tp_upd) return 2;
    }
    /* Persistent-pool dispatch (see the pool block above): worker 0
     * runs inline on the calling thread; pool workers 1..extra run
     * on persistent threads. Job slots are written BEFORE the start
     * posts and the semaphore hand-off orders memory. Spawn shortfall
     * (extra < nworkers-1) just degrades lanes, never the job set.
 * `nworkers` is now the FULL worker budget (the call site
     * no longer pre-caps it at the tile count) -- grow the pool to
     * it; sizing happens below. */
    int extra = tp_pool_grow(nworkers - 1);
    /* SPLIT FIX: the AUTO gate compared nworkers -- which the
     * call site had already capped at the tile count -- against nt,
     * so "workers outnumber tiles" could never hold and AUTO never
     * armed: the row-band split was dead code in every default-config
     * run (BRAN_RECONTASKS=1 could force the board on, but the posts
     * below still woke only min(pool,nt)-1 workers, so a 2-tile
     * frame never got more than 2 lanes out of it either). The gate
     * now sees the real budget; the wake-up below opens every lane
     * when the split is armed, and stays tile-sized when it is not
     * (surplus workers that can neither claim a ticket nor help on
     * the board are pure wake/spin cost). */
    int rt_allow = nt <= RT_MAX_TILES && !d->sync_no_board &&
                   !d->entropy_only &&
                   (rt_enabled() == 1 ||
                    (rt_enabled() == 2 && nworkers > nt));
    int lanes = nworkers < nt ? nworkers : nt;
    int wake = extra;
    if (!rt_allow && wake > lanes - 1) wake = lanes - 1;
    if (nt <= RT_MAX_TILES)
        rt_board_begin(d, nt, rt_allow);
    /* board tile geometry BEFORE the posts (av1_rt_rows_done
     * needs it for not-yet-claimed tiles) + LF pipeline group begin.
     * Groups too large for the board still report to lfpipe with
     * rtAllowed=0 so the pipeline bails instead of consulting a
     * stale board. */
    {
        av1_frame_t *frL = &d->fr;
        nL = nt < RT_MAX_TILES ? nt : RT_MAX_TILES;
        for (i = 0; i < nL; i++) {
            int tr = descs[i].tile_row, tc = descs[i].tile_col;
            rs[i] = frL->mi_row_starts[tr];
            re_[i] = frL->mi_row_starts[tr + 1];
            cs[i] = frL->mi_col_starts[tc];
            ce[i] = frL->mi_col_starts[tc + 1];
            d->rtboard->tile[i].MiRowStart = rs[i];
            d->rtboard->tile[i].MiRowEnd = re_[i];
            d->rtboard->tile[i].MiColStart = cs[i];
            d->rtboard->tile[i].MiColEnd = ce[i];
        }
        av1_lfpipe_group_begin(d, rt_allow, rs, re_, cs, ce, nL, 1);
    }
    av1_tp_worker_t w0;
    w0.d = d;
    w0.descs = descs;
    w0.ndesc = nt;
    w0.worker_id = 0;
    w0.first_err = 0x7fffffff;
    if (extra > 0) {
        g_tppool.ticket = 0;
        g_tppool.abort = 0;
        g_tppool.lanes = wake;
        for (i = 0; i < wake; i++) {
            av1_tp_worker_t *w = &g_tppool.jobs[i];
            w->d = d;
            w->descs = descs;
            w->ndesc = nt;
            w->ticket = &g_tppool.ticket;
            w->abort = &g_tppool.abort;
            w->worker_id = i + 1;
            w->first_err = 0x7fffffff;
        }
        w0.ticket = &g_tppool.ticket;
        w0.abort = &g_tppool.abort;
        /* owner-side backoff-mode init BEFORE the posts; the
         * semaphore hand-off publishes it to every worker (workers
         * only ever read tp_spin_mode_v -- no lazy-getenv race) */
        tp_spin_mode_init();
        for (i = 0; i < wake; i++) TP_SEM_POST(&g_tppool.start);
        av1_tp_run_tiles(&w0);   /* calling thread is worker 0 */
        for (i = 0; i < wake; i++) TP_SEM_WAIT(&g_tppool.done);
        for (i = 0; i < wake; i++)
            if (g_tppool.jobs[i].first_err < first_err)
                first_err = g_tppool.jobs[i].first_err;
    } else {
        /* No pool workers available (spawn failed): inline worker 0
         * drains every ticket -- same job order, one lane. */
        long ticket = 0;
        int abort = 0;
        w0.ticket = &ticket;
        w0.abort = &abort;
        av1_tp_run_tiles(&w0);
    }
    if (w0.first_err < first_err) first_err = w0.first_err;
    if (av1_tp_tiletime_on > 0) {
        double mx = 0, sum = 0;
        fprintf(stderr, "TILETIME f=%d nw=%d nt=%d:", d->frame_counter,
                nworkers, nt);
        for (int k = 0; k < nt; k++) {
            int tn = descs[k].tile_num;
            double v = tn < AV1_TP_TMAX ? av1_tp_tile_ms[tn] : 0.0;
            fprintf(stderr, " %.1f", v);
            if (v > mx) mx = v;
            sum += v;
        }
        fprintf(stderr, " | sum=%.1f max=%.1f imb=%.2f\n", sum, mx,
                nt > 1 ? mx / (sum / nt) : 1.0);
    }
    /* exit_symbol capture (8.2.4) with the sequential ordering rule:
     * the tile group that stops at the first erroring tile only ever
     * reaches tiles [tg_start, first_err]; the context update tile's
     * CDFs are applied only when the sequential loop would have
     * reached it. first_err and context_update_tile_id are both
     * absolute tile numbers, so the rule is order-independent under
     * the LPT size-sorted dispatch. */
    if (!d->fr.disable_frame_end_update_cdf) {
        int tlo = 0x7fffffff;
        for (i = 0; i < nt; i++)
            if (descs[i].tile_num < tlo) tlo = descs[i].tile_num;
        int u = d->fr.context_update_tile_id - tlo;
        if (u >= 0 && u < nt && d->fr.context_update_tile_id <= first_err) {
            d->update_ctx = *(av1_cdf_ctx_t *)d->tp_upd;
            d->have_update_ctx = 1;
        }
        /* TPHASH probe (TPHASH=1, diagnostic): the dispatch's
         * first_err + the applied update context hash -- a pass-vs-
         * fail diff here pins the divergence at the frame-end CDF
         * hand-off (the tile workers' adapted context). */
        if (getenv("TPHASH")) {
            unsigned long long hh = 1469598103934665603ULL;
            const unsigned char *pb = (const unsigned char *)&d->update_ctx;
            for (size_t ii = 0; ii < sizeof d->update_ctx; ii++) {
                hh ^= pb[ii]; hh *= 1099511628211ULL;
            }
            fprintf(stderr, "TPDISP f=%d.%d nt=%d ferr=%d cu=%d "
                    "have=%d updh=%016llx\n", d->frame_counter,
                    d->obu_seq, nt, first_err,
                    d->fr.context_update_tile_id, d->have_update_ctx, hh);
        }
    }
    if (first_err < 0x7fffffff) {
        d->err = 1;
        av1_lfpipe_abort(d);   /* dead frame, unblock rt_help */
        return -1;
    }
    /* group joined -- its rows are recon-complete for the LF
     * pipeline's cross-group bookkeeping */
    av1_lfpipe_group_end(d, rs, re_, cs, ce, nL);
    return 0;
}

static int rd_le(const uint8_t *p, int n);   /* defined below the
                                             * group parser */

/* =================================================================== */
/* frame-foundry hooks (driven from av1_foundry.c) */
/*                                                                      */
/* The foundry decodes MULTIPLE frame instances concurrently: the       */
/* entropy chain (header -> tile phase 1 -> metadata commit) is serial  */
/* in decode order, while recon bands and loop filters of earlier       */
/* frames drain on every remaining lane. The hooks below expose the     */
/* per-instance pieces the foundry scheduler needs:                     */
/*   av1ff_lane_ctx        per-lane tile ctx allocation                 */
/*   av1ff_tilegroup_parse tile sizes + board geometry (chain time)     */
/*   av1ff_p1_tile         one tile's phase 1 (or fused inline decode)  */
/*   av1ff_recon_once      claim+replay claimable bands, return count   */
/*   av1ff_bands_pending   board completion probe                       */
/*   av1ff_update_ctx      exit_symbol capture rule at commit           */
/* The paths above are untouched; every hook is foundry-only. */
/* =================================================================== */

/* Retirement-list hold -- OBSOLETE. Retirement is now scoped
 * to the OWNING BOARD (rt_board_s.garbage): a retired arena's only
 * possible readers are the same instance's band workers, and both
 * reader-free points (that instance's next board_begin, or the
 * foundry's node recycle via av1_rt_board_garbage_drain) are
 * per-instance events. The API stays (foundry call sites unchanged)
 * as a no-op; the global hold it used to arm pinned up to 512
 * retired arenas -- MB-class each -- until foundry STOP, which the
 * on-box log caught as a 2.4GB working set / 2.4M page faults. */
void av1_rt_garbage_hold(int on) {
    (void)on;
    rt_garbage_hold_v52 = 0;
}

void av1_rt_board_alloc(av1dec_t *d) {
    if (!d->rtboard)
        d->rtboard = (rt_board_t *)calloc(1, sizeof(rt_board_t));
}

/* telemetry: task/coeff/TU census of the first `nt` board tiles
 * (the symbol counts of one frame unit's phase-1). Atomic loads --
 * phase 1 has fully published by the time the foundry calls this
 * (the p1_left == 0 commit path). */
void av1_rt_board_census(rt_board_t *rb, int nt,
                         int64_t *tasks, int64_t *coeffs, int64_t *tus) {
    int64_t tk = 0, cf = 0, tu = 0;
    if (rb) {
        if (nt > RT_MAX_TILES) nt = RT_MAX_TILES;
        for (int i = 0; i < nt; i++) {
            tk += __atomic_load_n(&rb->tile[i].nTasks,
                                  __ATOMIC_RELAXED);
            cf += __atomic_load_n(&rb->tile[i].nCoeffs,
                                  __ATOMIC_RELAXED);
            tu += __atomic_load_n(&rb->tile[i].nTus,
                                  __ATOMIC_RELAXED);
        }
    }
    *tasks = tk; *coeffs = cf; *tus = tu;
}

/* Frees the board AND its current arenas. Only legal once every task
 * of the decoder's last group has completed (node recycle / destroy). */
void av1_rt_board_free(av1dec_t *d) {
    if (!d->rtboard) return;
    rt_board_t *RB = d->rtboard;
    for (int i = 0; i < RT_MAX_TILES; i++) {
        /* NULL-guarded (the release_arenas twin) */
        if (RB->tile[i].tasks) free(RB->tile[i].tasks);
        if (RB->tile[i].tus) free(RB->tile[i].tus);
        if (RB->tile[i].coeffs) free(RB->tile[i].coeffs);
        if (RB->tile[i].payload) free(RB->tile[i].payload);
        /* DFD exact-edge cache: decoder-global shadows, freed with
         * the decoder (av1dec_destroy) -- nothing per-tile here. */
    }
    /* retired arenas are per-board now -- free them here too
     * (destroy-time: every reader of this instance is joined) */
    for (int i = 0; i < RB->nGarbage; i++) free(RB->garbage[i]);
    RB->nGarbage = 0;
    free(RB);
    d->rtboard = NULL;
}

/* Per-lane tile/CDF context (the dispatch allocates lazily; so does
 * this). Returns 0 on success. */
/* the lazy per-lane context mallocs are guarded -- under the
 * foundry two threads can reach the same (decoder, lane) slot's
 * check-then-act window at once (the TSan catch: 185KB-class heap
 * leaks per race, plus torn pointer publishes). The guard is a
 * process-wide spinlock: contention is nil (the branches only fire
 * once per slot). */
static volatile int g_lane_ctx_lock;

/* 64B-aligned lane bank. Consecutive plain mallocs of
 * the 15730-byte CDF bank (or the av1_tile_t struct) land 16B apart,
 * so bank i's LAST line (coeff_br tail, adaptation-hot every TU)
 * shares a 64B line with bank i+1's FIRST line (txb_skip head, read
 * every TU): with the banks owned by different cores that line
 * ping-pongs for the whole tile. Over-allocate 64B, align down to
 * the line grid, keep the raw pointer for free(). av1_tile_t gets
 * the same treatment (its atomic rlog fields are cross-lane).
 * Layout-only: same bytes, same arithmetic, same hashes. */
static void *tp_bank_alloc(void **raw, size_t n) {
    void *p = malloc(n + 64);
    if (!p) { *raw = NULL; return NULL; }
    *raw = p;
    /* TPBANK_POISON (diagnostic): pattern-fill the bank so any
     * read-before-write in the tile/CDF context becomes visible
     * (fresh-process malloc gives zeros; a codec-reset decoder
     * reuses the previous decoder's freed banks -- the flake). */
    {
        const char *e = getenv("TPBANK_POISON");
        if (e && *e)
            memset(p, (int)strtol(e, NULL, 0), n + 64);
    }
    uintptr_t a = (uintptr_t)p;
    a = (a + 63) & ~(uintptr_t)63;
    return (void *)a;
}

int av1ff_lane_ctx(av1dec_t *d, int lane) {
    if (lane < 0 || lane >= AV1_TP_MAXW) return -1;
    if (av1_tp_tiletime_on < 0)
        __sync_val_compare_and_swap(
            &av1_tp_tiletime_on, -1,
            getenv("BRAN_TILETIME") ? 1 : 0);
    if (!__atomic_load_n(&d->tp_t[lane], __ATOMIC_ACQUIRE) ||
        !__atomic_load_n(&d->tp_cdf[lane], __ATOMIC_ACQUIRE) ||
        !__atomic_load_n(&d->tp_upd, __ATOMIC_ACQUIRE)) {
        while (__sync_lock_test_and_set(&g_lane_ctx_lock, 1))
            __builtin_ia32_pause();
        if (!__atomic_load_n(&d->tp_t[lane], __ATOMIC_ACQUIRE)) {
            void *raw = NULL;
            av1_tile_t *a = (av1_tile_t *)tp_bank_alloc(
                &raw, sizeof(av1_tile_t));
            __atomic_store_n(&d->tp_t_raw[lane], raw,
                             __ATOMIC_RELAXED);
            __atomic_store_n(&d->tp_t[lane], a, __ATOMIC_RELEASE);
        }
        if (!__atomic_load_n(&d->tp_cdf[lane], __ATOMIC_ACQUIRE)) {
            void *raw = NULL;
            av1_cdf_ctx_t *a = (av1_cdf_ctx_t *)tp_bank_alloc(
                &raw, sizeof(av1_cdf_ctx_t));
            __atomic_store_n(&d->tp_cdf_raw[lane], raw,
                             __ATOMIC_RELAXED);
            __atomic_store_n(&d->tp_cdf[lane], a, __ATOMIC_RELEASE);
        }
        if (!__atomic_load_n(&d->tp_upd, __ATOMIC_ACQUIRE)) {
            av1_cdf_ctx_t *u = malloc(sizeof(av1_cdf_ctx_t));
            if (u) memset(u, 0, sizeof(av1_cdf_ctx_t));
            __atomic_store_n(&d->tp_upd, u, __ATOMIC_RELEASE);
        }
        __sync_lock_release(&g_lane_ctx_lock);
    }
    return (__atomic_load_n(&d->tp_t[lane], __ATOMIC_ACQUIRE) &&
            __atomic_load_n(&d->tp_cdf[lane], __ATOMIC_ACQUIRE) &&
            __atomic_load_n(&d->tp_upd, __ATOMIC_ACQUIRE)) ? 0 : -1;
}

/* Parse the tile group payload into descs[] (stream order) and arm the
 * board + geometry for this instance. `split` = board armed (task
 * logging on); 0 = fused inline decode (intrabc / debug / twin).
 * Returns nt (>=1) or -1 on the same guards the group parser enforces
 * (bad range / no data / corrupt size fields: the caller mirrors the
 * sequential error semantics). */
int av1ff_tilegroup_parse(av1dec_t *d, const uint8_t *data, int size,
                          av1_tp_desc_t *descs, int maxt, int *nt_out) {
    av1_frame_t *fr = &d->fr;
    int NumTiles = fr->tile_cols * fr->tile_rows;
    int bitpos = 0;
    int tile_start_and_end_present_flag = 0;
    if (NumTiles > 1) {
        tile_start_and_end_present_flag = (data[0] >> 7) & 1;
        bitpos = 1;
    }
    int tg_start = 0, tg_end = NumTiles - 1;
    if (NumTiles > 1 && tile_start_and_end_present_flag) {
        int tileBits = fr->tile_cols_log2 + fr->tile_rows_log2;
        tg_start = 0;
        tg_end = 0;
        for (int i = 0; i < tileBits; i++) {
            int byte = bitpos >> 3;
            uint32_t bit = byte < size ? (data[byte] >> (7 - (bitpos & 7))) & 1 : 0;
            tg_start = (tg_start << 1) | bit;
            bitpos++;
        }
        for (int i = 0; i < tileBits; i++) {
            int byte = bitpos >> 3;
            uint32_t bit = byte < size ? (data[byte] >> (7 - (bitpos & 7))) & 1 : 0;
            tg_end = (tg_end << 1) | bit;
            bitpos++;
        }
    }
    int data_offset = (bitpos + 7) / 8;
    if (getenv("FF_TGDEBUG"))
        fprintf(stderr, "TGP f=%d.%d NumTiles=%d(%dx%d) tg=%d..%d off=%d "
                "sz=%d starts=%d,%d,%d,%d,%d,%d mi=%dx%d\n",
                d->frame_counter, d->obu_seq, NumTiles, fr->tile_cols,
                fr->tile_rows, tg_start, tg_end, data_offset, size,
                fr->mi_col_starts[0], fr->mi_col_starts[1],
                fr->mi_col_starts[2], fr->mi_col_starts[3],
                fr->mi_col_starts[4], fr->mi_col_starts[5],
                fr->mi_cols, fr->mi_rows);
    if (tg_start < 0 || tg_end >= NumTiles || tg_start > tg_end) {
        if (getenv("FF_TGDEBUG"))
            fprintf(stderr, "TGP FAIL range\n");
        return -1;
    }
    int sz = size - data_offset;
    const uint8_t *p = data + data_offset;
    if (sz <= 0) {
        if (getenv("FF_TGDEBUG"))
            fprintf(stderr, "TGP FAIL nosize\n");
        return -1;
    }

    int nt = tg_end - tg_start + 1;
    if (nt > maxt || nt > RT_MAX_TILES) {
        if (getenv("FF_TGDEBUG"))
            fprintf(stderr, "TGP FAIL nt=%d maxt=%d\n", nt, maxt);
        return -1;
    }
    const uint8_t *q = p;
    int rem = sz, k = 0, bad = 0;
    for (int TileNum = tg_start; TileNum <= tg_end; TileNum++, k++) {
        int last = TileNum == tg_end;
        int tsize;
        if (last) {
            tsize = rem;
        } else {
            if (rem < fr->tile_size_bytes) { bad = 1; break; }
            int avail = rem - fr->tile_size_bytes;
            tsize = rd_le(q, fr->tile_size_bytes) + 1;
            if (tsize > avail) tsize = avail;
            if (tsize < 0) { bad = 1; break; }
            rem = avail - tsize;
        }
        if (getenv("FF_TGDEBUG"))
            fprintf(stderr, "  tile %d last=%d tsize=%d rem=%d qoff=%ld\n",
                    TileNum, last, tsize, rem, (long)(q - data));
        descs[k].tile_num = TileNum;
        descs[k].tile_row = TileNum / fr->tile_cols;
        descs[k].tile_col = TileNum % fr->tile_cols;
        descs[k].tdata = last ? q : (q + fr->tile_size_bytes);
        descs[k].tile_size = tsize;
        if (!last) q += tsize + fr->tile_size_bytes;
    }
    if (bad) {
        if (getenv("FF_TGDEBUG"))
            fprintf(stderr, "TGP f=%d BAD size walk\n", d->frame_counter);
        return -1;
    }

    /* Board arming -- the chain step may pre-decide via
     * av1_rt_arm_next (the hybrid: split only when a gate writer is
     * still in flight, so pyramid entropy starts immediately instead
     * of serializing behind the writer's post-processing). The env
     * remains the explicit override for twins/tooling. */
    int split;
    if (av1_rt_arm_next >= 0) {
        split = av1_rt_arm_next;
        av1_rt_arm_next = -1;
    } else {
        split = getenv("BRAN_RECONTASKS") ? 1 : 0;
    }
    rt_board_begin(d, nt, split && nt <= RT_MAX_TILES);
    {
        /* bracket the foundry's tile group with the LF
         * pipeline -- same contract as the pool/sequential brackets,
         * minus the CDEF bands (cdef_pipe=0: the scratch triple would
         * be pinned chain->filter, and the ring holds ten-plus nodes
         * in flight; deblock bands need no scratch). The chain thread
         * runs this BEFORE any lane decodes a tile, so the arm /
         * luts / band-state writes are published by the node-state
         * release that starts P1. Bands are then claimed from
         * av1ff_recon_once (the foundry's band-replay hook point,
 * added in) as recon rows complete, and the remainder
         * drains in av1_loop_filter_frame's lfpipe_finish_deblock at
 * the node's filter stage -- exactly the finished
         * machine, now finally reachable from the foundry path
 * ( log: lf_serial == deblock+cdef => the LF stage ran
         * at parallelism ~1, 14ms of the ~30ms frame wall).
         *
 * the bracket now ENGAGES ONLY ON NARROW
 * FOUNDRIES (lanes <= 4). The on-box log (i3-1215U,
 * nw=6, saturated lanes) frame-matched the baseline and
         * measured the overlap as a LOSS there: recon stage 87.3 ->
         * 112.8ms (+33%) while lf only 22.6 -> 21.4 (-5%) -- at
         * wide-lane saturation every deblock band competes with
         * another frame's recon for the same lanes, so the band work
         * never lands "free" and the claim machinery is a pure tax.
         * The 2-lane rig shows the opposite sign (lf stage -47%,
         * small net win): overlap pays where lanes are scarce.
         * Wide foundries keep the classic post-recon filter stage
 * (the shape, bit-exact either way -- both paths are
 * the battery-proven twins). BRAN_FF_LFPIPE=0 forces
         * classic everywhere, =1 forces overlap everywhere; absent
         * = the lane-count auto rule. */
        static int s172_env = -1;   /* chain thread: single writer */
        int ff_lfpipe;
        if (s172_env < 0) {
            s172_env = 0;
            const char *e = getenv("BRAN_FF_LFPIPE");
            if (e && *e && !strcmp(e, "0")) s172_env = 1;
            else if (e && *e && !strcmp(e, "1")) s172_env = 2;
        }
        if (s172_env == 1) ff_lfpipe = 0;
        else if (s172_env == 2) ff_lfpipe = 1;
        else ff_lfpipe = av1ff_lane_count() <= 4 &&
                         !av1ff_lf_thread_active();
        /* the LF thread (wide foundries) replaces this
         * bracket's overlap when forced via BRAN_LFLANE=1 -- the two
         * strategies stay orthogonal twins, never mixed. Default
 * shapes unchanged: narrow = lfpipe, wide =
         * classic post-recon LF on the dedicated thread. */
        if (ff_lfpipe) {
            int rs[RT_MAX_TILES], re_[RT_MAX_TILES];
            int cs[RT_MAX_TILES], ce[RT_MAX_TILES];
            int nL = nt < RT_MAX_TILES ? nt : RT_MAX_TILES;
            for (int i = 0; i < nL; i++) {
                rs[i] = fr->mi_row_starts[descs[i].tile_row];
                re_[i] = fr->mi_row_starts[descs[i].tile_row + 1];
                cs[i] = fr->mi_col_starts[descs[i].tile_col];
                ce[i] = fr->mi_col_starts[descs[i].tile_col + 1];
            }
            av1_lfpipe_group_begin(d, split && nt <= RT_MAX_TILES,
                                   rs, re_, cs, ce, nL, 0);
        }
    }
    for (int i = 0; i < nt; i++) {
        rt_tile_t *L = &d->rtboard->tile[i];
        L->MiRowStart = fr->mi_row_starts[descs[i].tile_row];
        L->MiRowEnd = fr->mi_row_starts[descs[i].tile_row + 1];
        L->MiColStart = fr->mi_col_starts[descs[i].tile_col];
        L->MiColEnd = fr->mi_col_starts[descs[i].tile_col + 1];
    }
    *nt_out = nt;
    return 0;
}

/* One tile's phase 1 on `lane`'s context. board_slot >= 0 -> task
 * logging (bands replay later); board_slot < 0 -> fused inline decode
 * (intrabc / debug builds / the NO_RECONTASKS twin). Returns 0 ok,
 * -1 tile error (error aggregation is the caller's job). */
unsigned long long av1_ff_refhash(const uint8_t *p, int n) {
    unsigned long long h = 1469598103934665603ULL;
    if (!p) return 0;
    for (int i = 0; i < n; i += 97) { h ^= p[i]; h *= 1099511628211ULL; }
    return h;
}
/* hybrid split-arm: av1_rt_arm_next is set by the foundry chain
 * step (single chain thread) right before av1ff_tilegroup_parse and
 * consumed there. -1 = env decides (compat: the sequential forced
 * split battery + BRAN_RECONTASKS twins); 0/1 = the chain step's
 * hybrid decision (split only while a reference writer is still in
 * flight). */
int av1_rt_arm_next = -1;

int av1ff_p1_tile(av1dec_t *d, int lane, const av1_tp_desc_t *ds,
                  int board_slot) {
    av1_frame_t *fr = &d->fr;
    /* atomic lazy-init -- every caller stores the SAME value
     * (benign class), but the plain read/write raced with the
     * foundry lanes and TSAN now catches it deterministically (the
     * C1 code shift moved it into the reporting window). Both sides
     * atomic = formally clean. */
    static int refdbg_on = -1;
    int refdbg = __atomic_load_n(&refdbg_on, __ATOMIC_ACQUIRE);
    if (refdbg < 0) {
        refdbg = (getenv("FF_REFDEBUG") != NULL);
        __atomic_store_n(&refdbg_on, refdbg, __ATOMIC_RELEASE);
    }
    if (refdbg)
        fprintf(stderr, "REF f=%d.%d lane=%d refs=%llx,%llx,%llx,%llx,"
                "%llx,%llx,%llx,%llx cur=%llx\n", d->frame_counter,
                d->obu_seq, lane,
                av1_ff_refhash(d->ref[0][0], 4096), av1_ff_refhash(d->ref[1][0], 4096),
                av1_ff_refhash(d->ref[2][0], 4096), av1_ff_refhash(d->ref[3][0], 4096),
                av1_ff_refhash(d->ref[4][0], 4096), av1_ff_refhash(d->ref[5][0], 4096),
                av1_ff_refhash(d->ref[6][0], 4096), av1_ff_refhash(d->ref[7][0], 4096),
                av1_ff_refhash(d->cur[0], 4096));
    if (av1ff_lane_ctx(d, lane) != 0) return -1;
    av1_tile_t *t = (av1_tile_t *)d->tp_t[lane];
    av1_cdf_ctx_t *tc = (av1_cdf_ctx_t *)d->tp_cdf[lane];
    int rt_on = board_slot >= 0 && d->rtboard && d->rtboard->allow;
    av1_tile_diet_zero(t);
    av1_tile_canary_init(t);
    t->d = d;
    t->MiRowStart = fr->mi_row_starts[ds->tile_row];
    t->MiRowEnd = fr->mi_row_starts[ds->tile_row + 1];
    t->MiColStart = fr->mi_col_starts[ds->tile_col];
    t->MiColEnd = fr->mi_col_starts[ds->tile_col + 1];
    t->CurrentQIndex = fr->base_q_idx;
    if (!av1_tp_scratch(d, lane, t)) return -1;
    /* init_symbol (8.2.2). With adaptation on, every tile
     * must start from the pristine frame CDFs (the adapt branch
     * dirties tc in place). With adaptation OFF the tile decode
     * never writes tc -- restore only when this lane buffer's stamp
     * does not already match (instance, frame); the stamp is global
     * per lane because the scratch pool can hand the buffer to
     * another instance between our tiles. Single writer per lane. */
    {
        static int tcd_pin = -1;
        if (tcd_pin < 0) {
            const char *e = getenv("BRAN_TILECDF");
            tcd_pin = (e && *e && strcmp(e, "0")) ? 1 : 0;
        }
        static struct { const void *d; const void *tc;
                       unsigned long long gen; } stamp[8];
        if (!fr->disable_cdf_update || tcd_pin ||
            stamp[lane].d != (const void *)d ||
            stamp[lane].tc != (const void *)tc ||
            stamp[lane].gen != d->cdf_gen) {
            *tc = d->ctx;
            stamp[lane].d = (const void *)d;
            stamp[lane].tc = (const void *)tc;
            stamp[lane].gen = d->cdf_gen;
        }
    }
    t->cdf = tc;
    av1_msac_init(&t->msac, ds->tdata, ds->tile_size,
                  fr->disable_cdf_update);
    if (rt_on) rt_tile_begin(t, board_slot);
    double tt0 = av1_tp_tiletime_on > 0 ? av1_tp_now_ms() : 0.0;
    decode_tile(t);
#ifdef BRAN_TELEM
    /* true symbol census (msac counter) -- reported per-sample by
     * the foundry's p1 last-finisher in BOTH decode classes */
    __sync_fetch_and_add(&d->bt_syms, (int64_t)t->msac.symbols);
#endif
    if (av1_tp_tiletime_on > 0 && ds->tile_num < AV1_TP_TMAX)
        av1_tp_tile_ms[ds->tile_num] = av1_tp_now_ms() - tt0;
    /* exit_symbol capture (8.2.4): single-writer candidate slot; the
     * caller applies the sequential capture rule at commit. */
    if (!fr->disable_frame_end_update_cdf &&
        ds->tile_num == fr->context_update_tile_id && d->tp_upd) {
        *(av1_cdf_ctx_t *)d->tp_upd = *tc;
    }
    int err = (t->error || t->msac.error) ? -1 : 0;
    if (getenv("FF_TILEHASH") && ds->tile_num < 2)
        fprintf(stderr, "TILE f=%d.%d t=%d sz=%d h=%llu err=%d/%d\n",
                d->frame_counter, d->obu_seq, ds->tile_num,
                ds->tile_size,
                av1_ff_refhash(ds->tdata,
                               ds->tile_size < 512 ? ds->tile_size
                                                   : 512),
                t->error, t->msac.error);
    if (rt_on) rt_tile_end(t, err);
    return err;
}

/* Claim and replay claimable bands of this instance's board. Returns
 * the number of bands completed (0 = nothing claimable right now).
 * `lane` supplies the template tile context (its geometry is set per
 * band from the board). */
/* region-gated recon: is band `b` of tile L allowed to run now?
 * Every slot this band READS must have its writer's filtered
 * frontier past the band's read extent. Non-blocking: 0 = not yet
 * (the scan moves on; the LF thread's per-band publishes re-wake
 * the lanes). Only consulted when d->rgate_on (the foundry's
 * region-gated nodes; the bind seeded fence_seq per slot). */
static int rt_band_fence_ok(av1dec_t *d, rt_tile_t *L, int b) {
    static long rg_blocks = 0;
    if (b < 0 || b >= RT_MAX_BANDS) return 1;
    for (int s = 0; s < AV1_NUM_REF_FRAMES; s++) {
        int need = L->needRow[b][s];
        if (!need) continue;
        int ws = d->fence_seq[s];
        if (ws < 0) continue;      /* slot bound from the bank: final */
        int fr = av1ff_frontier_rows(ws);
        if (fr >= 0 && fr < need) {
            if ((++rg_blocks & 0xFFFF) == 1) {
                static int dbg = -1;
                if (dbg < 0) dbg = getenv("RGATE_DEBUG") ? 1 : 0;
                if (dbg)
                    fprintf(stderr, "RGATE block #%ld band=%d "
                            "slot=%d need=%d fr=%d\n",
                            rg_blocks, b, s, need, fr);
            }
            return 0;
        }
    }
    return 1;
}

int av1ff_recon_once(av1dec_t *d, int lane) {
    rt_board_t *RB = d->rtboard;
    /* this runs on EVERY foundry scan pass (thousands/sec) --
     * the getenv was pure per-pass overhead. */
    static int refdbg2_on = -1;
    if (refdbg2_on < 0) refdbg2_on = (getenv("FF_REFDEBUG") != NULL);
    if (refdbg2_on) {
        size_t rys = (size_t)d->y_stride * d->buf_h;
        fprintf(stderr, "BANDREF f=%d.%d r0=%llx r1=%llx r2=%llx r3=%llx "
                "st=%d/%d\n", d->frame_counter, d->obu_seq,
                av1_ff_refhash(d->ref[0][0], (int)rys),
                av1_ff_refhash(d->ref[1][0], (int)rys),
                av1_ff_refhash(d->ref[2][0], (int)rys),
                av1_ff_refhash(d->ref[3][0], (int)rys),
                d->ref_y_stride[0], d->ref_c_stride[0]);
    }
    if (!RB || !RB->allow) return 0;
    if (av1ff_lane_ctx(d, lane) != 0) return 0;
    /* the group phase fence (see rt_help): the foundry's lanes run
     * phase 1 concurrently -- a lane's recon claims wait until every
     * tile of the current group published. */
    if (__atomic_load_n(&RB->nPublished, __ATOMIC_ACQUIRE) < RB->nTiles)
        return 0;
    int nt = RB->nTiles;
    av1_tile_t *wt = (av1_tile_t *)d->tp_t[lane];
    int did = 0;
    for (int i = 0; i < nt; i++) {
        rt_tile_t *L = &RB->tile[i];
        if (__atomic_load_n(&L->error, __ATOMIC_RELAXED)) continue;
        int pub = __atomic_load_n(&L->published, __ATOMIC_ACQUIRE);
        uint32_t prod = __atomic_load_n(&L->produced, __ATOMIC_ACQUIRE);
        uint32_t nb = (uint32_t)__atomic_load_n(&L->nBands,
                                                __ATOMIC_RELAXED);
        for (;;) {
            uint32_t b = __atomic_load_n(&L->cursor, __ATOMIC_ACQUIRE);
            if (b >= prod || b >= nb) break;
            if (b > 0) {
                uint32_t dprev =
                    __atomic_load_n(&L->done, __ATOMIC_ACQUIRE);
                if (dprev < b) break;
            }
            /* region-gated recon: the band's reference fence (the
             * writer's filtered frontier past the band's read
             * extent). Break (not spin): the claiming lane moves on
             * to other work; the LF thread's per-band publishes
             * re-wake the scan. */
            if (d->rgate_on && !rt_band_fence_ok(d, L, (int)b))
                break;
            if (__sync_bool_compare_and_swap(&L->cursor, b, b + 1)) {
                /* prep the template (per-band geometry comes from the
                 * board inside rt_run_band; scratch must be clean) */
                av1_tile_diet_zero(wt);
                av1_tile_canary_init(wt);
                wt->d = d;
                rt_run_band(wt, L, (int)b);
                /* RTBHASH (diagnostic only, env-gated): the recon-side
                 * band hash at completion, before the done store --
                 * names the first divergent (tile, band) on a failing
                 * run and splits a decode-side race from an LF-stage
                 * one. Cached flag (the claim loop runs thousands of
                 * times per second -- no per-claim getenv). */
                {
                    static int rtbhash_on = -1;
                    if (rtbhash_on < 0)
                        rtbhash_on = getenv("RTBHASH") ? 1 : 0;
                    if (rtbhash_on) {
                    int sbMi2 = d->seq.use_128x128_superblock ? 32 : 16;
                    int hr0 = (int)b * sbMi2, hr1 = hr0 + sbMi2;
                    if (hr0 < L->MiRowStart) hr0 = L->MiRowStart;
                    if (hr1 > L->MiRowEnd) hr1 = L->MiRowEnd;
                    int y0 = hr0 * AV1_MI_SIZE, y1 = hr1 * AV1_MI_SIZE;
                    if (y1 > d->h)
                        y1 = d->h;   /* DFD: pixel-domain clamp */
                    int x0 = L->MiColStart * AV1_MI_SIZE;
                    int x1 = L->MiColEnd * AV1_MI_SIZE;
                    if (x1 > d->w)
                        x1 = d->w;   /* DFD: pixel-domain clamp */
                    unsigned long long rh = 1469598103934665603ULL;
                    for (int y = y0; y < y1; y++)
                        for (const uint8_t *p = d->cur[0] +
                             (size_t)y * d->y_stride + x0,
                             *e = p + (x1 - x0); p < e; p++) {
                            rh ^= *p; rh *= 1099511628211ULL;
                        }
                    fprintf(stderr,
                            "RTBHASH t=%d b=%d f=%d.%d h=%016llx\n",
                            (int)(L - RB->tile), (int)b,
                            d->frame_counter, d->obu_seq,
                            (unsigned long long)rh);
                    }
                }
                did++;
                prod = __atomic_load_n(&L->produced, __ATOMIC_ACQUIRE);
            }
        }
        (void)pub;
    }
    /* the foundry's LF-band hook point. The pool path
     * drives lfpipe from rt_help between recon claims; the foundry's
     * recon_once is that loop's twin, so the same hook fires here:
     * after this round's band claims, drain whatever LF bands of THIS
     * instance are now ready (deblock rows whose recon completed with
     * the pass0 lag). help_impl is claim-based (CAS states, never
     * blocks) and bails in two loads on !armed instances, so unarmed
     * fused/colordinator nodes pay ~nothing. Ordering: the hook's
     * band claims are safe from any lane -- they only run after the
     * band's rows read recon-done off this board (acquire on the
     * per-tile done counters), and the filter-stage finisher at LF
     * claim time claims through the same CAS states, so a late
     * helper and the finisher can never double-filter a band. */
    if (av1_rt_lfhook) av1_rt_lfhook(d, nt);
    return did;
}

/* group_end from the foundry's filter claim -- builds
 * the tile-rect arrays from the instance's own board (the chain-time
 * parse filled it) and marks the group's rows recon-complete. At the
 * LF claim every band is done by definition (bands_pending == 0 is
 * the claim gate), so this is the exact "dispatch joined" point the
 * pool bracket uses. rowDone only feeds multi-group coverage checks;
 * single-group nodes are covered by grpRowFull from group_begin. */
void av1ff_lfpipe_group_end_board(av1dec_t *d) {
    rt_board_t *RB = d->rtboard;
    if (!RB) return;
    int rs[RT_MAX_TILES], re_[RT_MAX_TILES];
    int cs[RT_MAX_TILES], ce[RT_MAX_TILES];
    int nt = RB->nTiles;
    if (nt > RT_MAX_TILES) nt = RT_MAX_TILES;
    for (int i = 0; i < nt; i++) {
        rs[i] = RB->tile[i].MiRowStart;
        re_[i] = RB->tile[i].MiRowEnd;
        cs[i] = RB->tile[i].MiColStart;
        ce[i] = RB->tile[i].MiColEnd;
    }
    av1_lfpipe_group_end(d, rs, re_, cs, ce, nt);
}

/* 1 while any tile of the group has bands left to replay (or is not
 * yet published). 0 = recon complete (or board not armed). */
int av1ff_bands_pending(av1dec_t *d) {
    rt_board_t *RB = d->rtboard;
    if (!RB || !RB->allow) return 0;
    int nt = RB->nTiles;
    for (int i = 0; i < nt; i++) {
        rt_tile_t *L = &RB->tile[i];
        if (__atomic_load_n(&L->error, __ATOMIC_RELAXED)) continue;
        int pub = __atomic_load_n(&L->published, __ATOMIC_ACQUIRE);
        uint32_t nb = (uint32_t)__atomic_load_n(&L->nBands,
                                                __ATOMIC_RELAXED);
        uint32_t dn = __atomic_load_n(&L->done, __ATOMIC_ACQUIRE);
        if (!pub || dn < nb) return 1;
    }
    return 0;
}

/* is this decoder's board armed for the current group? (foundry:
 * drives the fused-vs-split decision) */
int av1ff_board_armed(av1dec_t *d) {
    return d->rtboard && __atomic_load_n(&d->rtboard->allow,
                                         __ATOMIC_RELAXED);
}

/* disarm the board (foundry fused frames: intrabc decodes inline, no
 * bands are ever produced -- a live-but-idle board would read as
 * 'pending' forever and stall the filter stage). Tile workers of the
 * current group have not been dispatched at this point (chain time).*/
void av1ff_board_disarm(av1dec_t *d) {
    if (d->rtboard)
        __atomic_store_n(&d->rtboard->allow, 0, __ATOMIC_RELAXED);
}

/* exit_symbol application (the dispatch's post-join rule, applied at
 * the foundry's metadata commit): the context update tile's CDFs
 * reach the frame context only when the sequential loop would have
 * gotten there (context_update_tile_id <= first_err). tg_start is the
 * group's first absolute tile number; first_err the lowest errored
 * tile number (INT_MAX when none). */
int av1ff_update_ctx(av1dec_t *d, int tg_start, int first_err) {
    if (d->fr.disable_frame_end_update_cdf) return 0;
    int u = d->fr.context_update_tile_id - tg_start;
    if (u >= 0 && d->fr.context_update_tile_id <= first_err) {
        d->update_ctx = *(av1_cdf_ctx_t *)d->tp_upd;
        d->have_update_ctx = 1;
        return 1;
    }
    return 0;
}

/* ---------------- tile group OBU (5.11.1) ---------------- */
static int rd_le(const uint8_t *p, int n) {
    int v = 0;
    for (int i = n - 1; i >= 0; i--) v = (v << 8) | p[i];
    return v;
}

int av1_decode_tile_group(av1dec_t *d, const uint8_t *data, int size) {
    av1_frame_t *fr = &d->fr;
    av1_mi_grid_t *g = &d->mi;
    if (getenv("FF_TGDEBUG"))
        fprintf(stderr, "SEQ f=%d.%d NumTiles=%dx%d tsb=%d sz=%d "
                "intrabc=%d\n", d->frame_counter, d->obu_seq,
                fr->tile_cols, fr->tile_rows, fr->tile_size_bytes,
                size, fr->allow_intrabc);
    tp_spin_mode_init();   /* sequential rt_help also reads the
                           * backoff mode; owner thread, idempotent */
    int NumTiles = fr->tile_cols * fr->tile_rows;
    int bitpos = 0;
    int tile_start_and_end_present_flag = 0;
    if (NumTiles > 1) {
        tile_start_and_end_present_flag = (data[0] >> 7) & 1;
        bitpos = 1;
    }
    int tg_start = 0, tg_end = NumTiles - 1;
    if (NumTiles > 1 && tile_start_and_end_present_flag) {
        int tileBits = fr->tile_cols_log2 + fr->tile_rows_log2;
        tg_start = 0;
        tg_end = 0;
        for (int i = 0; i < tileBits; i++) {
            int byte = bitpos >> 3;
            uint32_t bit = byte < size ? (data[byte] >> (7 - (bitpos & 7))) & 1 : 0;
            tg_start = (tg_start << 1) | bit;
            bitpos++;
        }
        for (int i = 0; i < tileBits; i++) {
            int byte = bitpos >> 3;
            uint32_t bit = byte < size ? (data[byte] >> (7 - (bitpos & 7))) & 1 : 0;
            tg_end = (tg_end << 1) | bit;
            bitpos++;
        }
    }
    int data_offset = (bitpos + 7) / 8;   /* byte_alignment() */
    /* Desync guard: tile start/end must address a real tile. */
    if (tg_start < 0 || tg_end >= NumTiles || tg_start > tg_end) {
#ifdef AV1_PRED_DUMP
        fprintf(stderr, "TGERR pkt=%d.%d range guard tg_start=%d tg_end=%d "
                "NumTiles=%d sz=%d\n", d->frame_counter, d->obu_seq,
                tg_start, tg_end, NumTiles, size);
#endif
        return -1;
    }
    int sz = size - data_offset;
    const uint8_t *p = data + data_offset;
    if (sz <= 0) {
#ifdef AV1_PRED_DUMP
        fprintf(stderr, "TGERR pkt=%d.%d no tile data sz=%d off=%d\n",
                d->frame_counter, d->obu_seq, sz, data_offset);
#endif
        return -1;
    }

    /* ---- parallel tile path ----
     * Parse every tile_size first (same math and desync guards as the
     * sequential loop below), then dispatch decode_tile() calls to
     * worker threads. Any guard failure here returns exactly like the
     * sequential loop would. Debug builds and allow_intrabc frames use
     * the sequential loop. */
#if !defined(AV1_BLKDBG) && !defined(AV1_CANARY)
    if (getenv("BRAN_TILES_PRINT") && NumTiles > 1)
        fprintf(stderr, "TILES f=%d %dx%d\n", d->frame_counter,
                fr->tile_cols, fr->tile_rows);
    {
        int nt = tg_end - tg_start + 1;
        /* entropy-grind frames CAN take the tile pool now: the grind
         * decoder (the player's seek pass) runs on its own thread while
         * the video thread's decode work rides the foundry lanes
         * (which never touch this pool) -- during a seek pass the pool
         * is otherwise idle, and an 8-tile frame's entropy stage is
         * embarrassingly parallel (each tile starts from the frame
         * CDFs; symbols adapt per-lane banks exactly as a full decode
         * would). SAFETY: dispatches from two threads must never
         * overlap (the pool protocol is single-owner), so every
         * dispatch takes the ownership trylock below -- a busy pool
         * (a UI thumbnail mid-decode) degrades THIS frame to the
         * sequential loop, never blocks, never corrupts. The grind's
         * pool workers carry the no-stamp TLS (the wedge watchdog must
         * not be fed by grind work -- see av1_ent_tls_no_stamp). */
        if (nt >= 2 && !fr->allow_intrabc) {
            int nw = av1_tp_worker_count();
            /* pass the FULL worker budget. The old nw=min(nw,nt)
             * pre-cap starved the dispatcher of every lane beyond the
             * tile count (and, chained with the capped AUTO gate,
             * kept the recon-task split disarmed). av1_tp_dispatch
             * sizes tile lanes itself and wakes the surplus only when
             * the split is armed. */
            if (nw >= 2) {
                /* POOL OWNERSHIP TRYLOCK: the pool protocol is
                 * single-owner -- job slots, the ticket, and the
                 * static descriptor buffer below are shared globals,
                 * so the FILL and the DISPATCH must be one atomic
                 * section. A concurrent pool user (the seek-grind
                 * thread vs a UI thumbnail decode) must never
                 * interleave with it. Try-lock: the loser falls to
                 * the sequential loop for THIS frame -- identical
                 * output, no blocking either way. */
                if (!__sync_lock_test_and_set(&g_tp_dispatch_busy, 1)) {
                /* libc-cut: the tile-group descriptor array was a
                 * per-frame malloc/free pair on the decode thread
                 * (every multi-tile tile group). AV1 caps NumTiles at
                 * 256 (TileColsLog2/RowsLog2 <= 6 each); a static
                 * max-spec buffer covers every legal frame with zero
                 * allocator traffic. Overflow (a stream claiming more
                 * than 256 tiles -- the tile parser's guards reject
                 * far earlier, but defensively) keeps the old malloc
                 * path. av1_tp_dispatch JOINS before returning, so
                 * the buffer is dead by the end of this block -- no
                 * lifetime beyond the call, and this dispatch path is
                 * owned by one decode thread at a time (the foundry
                 * chain thread has its own persistent descs array,
                 * FF_MAX_TILES, and never runs through here). */
                static av1_tp_desc_t tp_descs_static[256];
                av1_tp_desc_t *descs;
                int static_ok = nt <= 256;
                int pool_rc = 2;   /* 2 = fall to sequential */
                if (static_ok) {
                    descs = tp_descs_static;
                } else {
                    descs = (av1_tp_desc_t *)
                        malloc((size_t)nt * sizeof(*descs));
                }
                if (descs) {
                    const uint8_t *q = p;
                    int rem = sz, k = 0, bad = 0;
                    for (int TileNum = tg_start; TileNum <= tg_end;
                         TileNum++, k++) {
                        int last = TileNum == tg_end;
                        int tsize;
                        if (last) {
                            tsize = rem;
                        } else {
                            if (rem < fr->tile_size_bytes) { bad = 1; break; }
                            int avail = rem - fr->tile_size_bytes;
                            tsize = rd_le(q, fr->tile_size_bytes) + 1;
                            if (tsize > avail) tsize = avail;
                            if (tsize < 0) { bad = 1; break; }
                            rem = avail - tsize;
                        }
                        descs[k].tile_num = TileNum;
                        descs[k].tile_row = TileNum / fr->tile_cols;
                        descs[k].tile_col = TileNum % fr->tile_cols;
                        descs[k].tdata = last ? q : (q + fr->tile_size_bytes);
                        descs[k].tile_size = tsize;
                        if (!last) q += tsize + fr->tile_size_bytes;
                    }
                    if (bad) {
                        /* Corrupt tile size field: do NOT dispatch.
                         * Fall through to the sequential loop, which
                         * re-parses and decodes tiles one at a time and
                         * stops exactly where the guard trips -- the
                         * sequential corrupt-frame semantics (tiles
                         * before the failure stay decoded, later ones
                         * are never touched). */
                        if (!static_ok) free(descs);   /* static buffer persists */
                    } else {
                        /* LPT (longest-processing-time-first) dispatch:
                         * when the tile count exceeds the worker count,
                         * tickets are taken in stream order and the
                         * light tiles can pile onto a lane while the
                         * heavy ones (real-movie content concentrates
                         * in 2 of 8 tiles; IOD slow sections measure
                         * imbalance ~3x) decide the makespan late.
                         * Sorting by payload size (a good decode-time
                         * proxy) descending lets each lane grab a heavy
                         * tile first -- classic LPT list scheduling,
                         * measurably tighter makespan when nt > nw.
                         * Tiles are independent (private CDF + scratch;
                         * twin-gate proven), so order changes nothing
                         * about the decoded result; error aggregation
                         * is by absolute tile number in dispatch. Only
                         * sort when nt > nw: at nt <= nw every tile
                         * starts on its own lane simultaneously and the
                         * stream order (identical to the historical
                         * dispatch) is kept. */
                        if (nt > nw) {
                            for (int a = 1; a < nt; a++) {
                                av1_tp_desc_t key = descs[a];
                                int b = a - 1;
                                while (b >= 0 &&
                                       descs[b].tile_size < key.tile_size) {
                                    descs[b + 1] = descs[b];
                                    b--;
                                }
                                descs[b + 1] = key;
                            }
                        }
                        int rc = av1_tp_dispatch(d, descs, nt, nw);
                        if (!static_ok) free(descs);   /* see above */
                        pool_rc = rc;
                    }
                }
                /* SINGLE release point: every path through the locked
                 * section (corrupt-size bail, malloc failure, dispatch
                 * done) lands here exactly once */
                __sync_lock_release(&g_tp_dispatch_busy);
                if (pool_rc != 2) return pool_rc;  /* 0 ok / -1 err */
                }   /* the ownership trylock */
            }
        }
    }
#endif /* !AV1_BLKDBG && !AV1_CANARY */

    /* sequential task mode -- the board indexes tiles by their
     * order within the group (slot = TileNum - tg_start), same as the
     * pool path indexes by descriptor. Single thread: phase 1 of one
     * tile, then its bands drain in order before the next tile.
 * entropy-grind frames never arm the board (no recon work
     * exists to log, and no helper ever drains it). */
    int rt_seq = !d->entropy_only && !d->sync_no_board &&
                 rt_enabled() &&
                 (tg_end - tg_start + 1) <= RT_MAX_TILES;
    int rt_slot = 0;
    int rt_seq_board = (tg_end - tg_start + 1) <= RT_MAX_TILES;
    if (rt_seq_board)
        rt_board_begin(d, tg_end - tg_start + 1,
                      rt_seq && rt_enabled() == 1);
    rt_seq = rt_seq && rt_enabled() == 1;   /* sequential: no
        * idle pool workers exist; only a forced split runs (test
        * tooling -- the battery forces it via av1_fastgate.sh) */
    /* board geometry + LF pipeline group bracket (sequential:
     * the forced-split battery path runs LF bands between tiles) */
    int srs[RT_MAX_TILES], sre[RT_MAX_TILES];
    int scs[RT_MAX_TILES], sce[RT_MAX_TILES];
    int snL = tg_end - tg_start + 1;
    if (snL > RT_MAX_TILES) snL = RT_MAX_TILES;
    for (int si = 0; si < snL; si++) {
        int tn = tg_start + si;
        int tr = tn / fr->tile_cols, tc = tn % fr->tile_cols;
        srs[si] = fr->mi_row_starts[tr];
        sre[si] = fr->mi_row_starts[tr + 1];
        scs[si] = fr->mi_col_starts[tc];
        sce[si] = fr->mi_col_starts[tc + 1];
        if (rt_seq_board) {
            d->rtboard->tile[si].MiRowStart = srs[si];
            d->rtboard->tile[si].MiRowEnd = sre[si];
            d->rtboard->tile[si].MiColStart = scs[si];
            d->rtboard->tile[si].MiColEnd = sce[si];
        }
    }
    av1_lfpipe_group_begin(d, rt_seq && rt_seq_board, srs, sre, scs, sce,
                           snL, 1);
    for (int TileNum = tg_start; TileNum <= tg_end; TileNum++) {
        int tileRow = TileNum / fr->tile_cols;
        int tileCol = TileNum % fr->tile_cols;
        int lastTile = TileNum == tg_end;
        int tileSize;
        if (lastTile) {
            tileSize = sz;
        } else {
            if (sz < fr->tile_size_bytes) {
#ifdef AV1_PRED_DUMP
                fprintf(stderr, "TGERR pkt=%d.%d tile=%d/%d short size field "
                        "sz=%d tsb=%d tg_start=%d tg_end=%d\n",
                        d->frame_counter, d->obu_seq, TileNum, NumTiles, sz,
                        fr->tile_size_bytes, tg_start, tg_end);
#endif
                av1_lfpipe_abort(d);
                return -1;
            }
            int avail = sz - fr->tile_size_bytes;  /* bytes after size field */
            tileSize = rd_le(p, fr->tile_size_bytes) + 1;
#ifdef AV1_PRED_DUMP
            if (getenv("AV1_DBG_TILESZ"))
                fprintf(stderr, "TSZ pkt=%d.%d tile %d/%d raw=%d dec=%d "
                        "avail=%d\n", d->frame_counter, d->obu_seq, TileNum,
                        NumTiles, rd_le(p, fr->tile_size_bytes), tileSize, avail);
#endif
            /* Desync guard: a corrupt/desynced tile_size_minus_1 may claim
             * more bytes than remain. Clamp to what is actually there so
             * the entropy decoder can never read past the buffer. */
            if (tileSize > avail) tileSize = avail;
            if (tileSize < 0) { av1_lfpipe_abort(d); return -1; }
            sz = avail - tileSize;
        }
        av1_tile_t tbuf, *t = &tbuf;
        av1_tile_diet_zero(t);
        av1_tile_canary_init(t);
        t->d = d;
#ifdef AV1_BLKDBG
        {   /* current force scope: (frame_counter-1, obu_seq) as in
             * sub-frame dump names */
            extern int av1_msac_cur_frame, av1_msac_cur_obu;
            av1_msac_cur_frame = d->frame_counter - 1;
            av1_msac_cur_obu = d->obu_seq;
        }
#endif
        t->MiRowStart = fr->mi_row_starts[tileRow];
        t->MiRowEnd = fr->mi_row_starts[tileRow + 1];
        t->MiColStart = fr->mi_col_starts[tileCol];
        t->MiColEnd = fr->mi_col_starts[tileCol + 1];
        t->CurrentQIndex = fr->base_q_idx;
        /* private above/left scratch: slot 0 = the calling thread */
        if (!av1_tp_scratch(d, 0, t)) {
            d->err = 1; av1_lfpipe_abort(d); return -1;
        }

        /* init_symbol: Tile CDFs = copy of frame working CDFs (8.2.2).
         * Non-last tiles are preceded by a tile_size_bytes size field. */
        const uint8_t *tdata = lastTile ? p : (p + fr->tile_size_bytes);

        /* init_symbol: Tile CDFs = copy of frame working CDFs (8.2.2) */
        d->tile_ctx = d->ctx;
        t->cdf = &d->tile_ctx;
        av1_msac_init(&t->msac, tdata, tileSize,
                      fr->disable_cdf_update);
#ifdef AV1_BLKDBG
        {   /* expose current frame/obu to the AV1_FORCE_SYMIDX scoper */
            extern int av1_msac_cur_frame, av1_msac_cur_obu;
            av1_msac_cur_frame = d->frame_counter;
            av1_msac_cur_obu = d->obu_seq;
        }
#endif
#ifdef AV1_BLOCK_STATS
        {   /* dump raw tile data + frame params for the Python spec walk */
            const char *dp = getenv("AV1_DUMP_TILE");
            if (dp) {
                char tname[512];
                snprintf(tname, sizeof tname, "%s_%d_%d.bin", dp,
                         d->frame_counter, d->obu_seq);
                FILE *tf = fopen(tname, "wb");
                if (tf) {
                    fwrite(tdata, 1, tileSize, tf);
                    fclose(tf);
                }
                fprintf(stderr,
                        "TILEDUMP %s %d bytes qidx=%d dq_present=%d "
                        "dq_res=%d dlf_present=%d tx_mode=%d intrabc=%d "
                        "seg=%d lossless=%d cdef_bits=%d mibw4=%d mih4=%d "
                        "dqy_dc=%d dqu_dc=%d dqu_ac=%d dqv_dc=%d dqv_ac=%d "
                        "sc_tools=%d filter_intra=%d rtxset=%d sb128=%d "
                        "mono=%d ssx=%d ssy=%d\n",
                        dp, tileSize, fr->base_q_idx, fr->delta_q_present,
                        fr->delta_q_res, fr->delta_lf_present, fr->tx_mode,
                        fr->allow_intrabc, fr->segmentation_enabled,
                        fr->coded_lossless, fr->cdef_bits, d->mi.mi_cols,
                        d->mi.mi_rows, fr->delta_q_y_dc, fr->delta_q_u_dc,
                        fr->delta_q_u_ac, fr->delta_q_v_dc, fr->delta_q_v_ac,
                        fr->allow_screen_content_tools,
                        d->seq.enable_filter_intra, fr->reduced_tx_set,
                        d->seq.use_128x128_superblock, d->seq.monochrome,
                        d->seq.subsampling_x, d->seq.subsampling_y);
                fprintf(stderr,
                        "HDR2 lf=%d,%d,%d,%d sharp=%d lfd=%d cdef_damp=%d "
                        "cdef_bits=%d lr=%d,%d,%d txmode=%d rtx=%d "
                        "dfeuc=%d err=%d\n",
                        fr->loop_filter_level[0], fr->loop_filter_level[1],
                        fr->loop_filter_level[2], fr->loop_filter_level[3],
                        fr->loop_filter_sharpness,
                        fr->loop_filter_delta_enabled, fr->cdef_damping,
                        fr->cdef_bits, fr->lr_type[0], fr->lr_type[1],
                        fr->lr_type[2], fr->tx_mode, fr->reduced_tx_set,
                        fr->disable_frame_end_update_cdf,
                        fr->error_resilient_mode);
                fprintf(stderr,
                        "HDR3 ftype=%d show=%d refsel=%d skipp=%d ahp=%d "
                        "fim=%d interp=%d mms=%d urm=%d prim=%d ewm=%d "
                        "gm=%d,%d,%d,%d,%d,%d,%d,%d oh=%d "
                        "ref_oh=%d,%d,%d,%d,%d,%d,%d,%d cdef_str=%d,%d,%d\n",
                        fr->frame_type, fr->show_frame,
                        fr->reference_select, fr->skip_mode_present,
                        fr->allow_high_precision_mv, fr->force_integer_mv,
                        fr->interpolation_filter,
                        fr->is_motion_mode_switchable, fr->use_ref_frame_mvs,
                        fr->primary_ref_frame, fr->allow_warped_motion,
                        fr->gm_type[0], fr->gm_type[1], fr->gm_type[2],
                        fr->gm_type[3], fr->gm_type[4], fr->gm_type[5],
                        fr->gm_type[6], fr->gm_type[7], fr->order_hint,
                        d->ref_order_hint[0], d->ref_order_hint[1],
                        d->ref_order_hint[2], d->ref_order_hint[3],
                        d->ref_order_hint[4], d->ref_order_hint[5],
                        d->ref_order_hint[6], d->ref_order_hint[7],
                        fr->cdef_y_pri[0], fr->cdef_y_sec[0], 0);
            }
        }
#endif
        if (rt_seq) rt_tile_begin(t, rt_slot);
        decode_tile(t);
        if (rt_seq) {
            rt_tile_end(t, t->error || t->msac.error);
            rt_help(t, rt_slot + 1, 0);
            if (getenv("RT_DEBUG"))
                fprintf(stderr, "RTHELP slot=%d done=%u nBands=%d tasks=%u\n",
                        rt_slot, d->rtboard->tile[rt_slot].done,
                        d->rtboard->tile[rt_slot].nBands,
                        d->rtboard->tile[rt_slot].nTasks);
            rt_slot++;
        }
#ifdef AV1_BLOCK_STATS
        {
            extern int av1_dump_tx_blocks;
            if (av1_dump_tx_blocks)
                fprintf(stderr, "TILEEND bits=%d size=%d err=%d syms=%llu\n",
                        t->msac.bitpos, tileSize, t->msac.error,
                        (unsigned long long)t->msac.symbols);
            fprintf(stderr,
                    "STATS txb=%llu allzero=%llu eobsum=%llu coeffsum=%llu "
                    "golomb_n/a\n",
                    av1_stat_txb, av1_stat_allzero, av1_stat_eobsum,
                    av1_stat_coeffsum);
            fprintf(stderr,
                    "EOBHIST >0:%llu 1-2:%llu 3-4:%llu 5-8:%llu 9-16:%llu "
                    "17-32:%llu 33-64:%llu 65-128:%llu >128:%llu\n",
                    av1_stat_eobhist[4], av1_stat_eobhist[5],
                    av1_stat_eobhist[6], av1_stat_eobhist[7],
                    av1_stat_eobhist[8], av1_stat_eobhist[9],
                    av1_stat_eobhist[10], av1_stat_eobhist[14],
                    av1_stat_eobhist[15]);
        }
#endif

        /* exit_symbol: context update tile writes back (8.2.4) */
        if (!fr->disable_frame_end_update_cdf &&
            TileNum == fr->context_update_tile_id) {
            d->update_ctx = d->tile_ctx;
            d->have_update_ctx = 1;
        }
        if (t->error) {
            d->err = 1; av1_lfpipe_abort(d); return -1;
        }
        if (!lastTile) p += tileSize + fr->tile_size_bytes;
    }

    /* group decoded -- rows recon-complete for the LF pipeline */
    av1_lfpipe_group_end(d, srs, sre, scs, sce, snL);

    /* frame_end_update_cdf + wrapup handled by av1dec.c after this call */
    return 0;
}

/* Loop filter invocation after full frame decode */
void av1_apply_loop_filters(av1dec_t *d) {
    extern void av1_loop_filter_frame(av1dec_t *d);
    if (getenv("AV1_NO_LF")) return;   /* diagnostic: disable in-loop filters */
    /* DFD: the in-loop filters are display-justified SKIPPED on the
     * folded lanes -- at >=2x monitor downscale the deblock/CDEF
     * deltas (1..4-pel-scale corrections) average out under the
     * present-side 2x2 fold, and the half-res pixel grid makes their
     * full-res edge walks meaningless anyway. The filter-stage node
     * still completes (instantly) so the foundry state machine is
     * untouched. THE V6 FAMILY OVERRIDES THE SKIP (the seventh
     * field report): the v4 round proved the chroma LF-skip is a
     * compounding prediction delta (the field's bleed) -- the v6
     * lane runs the LUMA filters folded at fit geometry and the
     * CHROMA filters at their coded/native size, and DFD v7 (the
     * eleventh round) runs CHROMA-ONLY (the luma deblock/CDEF/LR
     * are keyed off by av1_lf_luma_off: the tenth round's full-clip
     * gate measured the chroma LF-skip compounding through the deep
     * GOPs -- U MAD 2.67 -> 11.16 at +0.13/frame -- while the v6
     * round measured the FOLDED LUMA filters as MAD 0.20 of picture
     * movement for 3x the native filter cost; v7 keeps the v2-class
     * speed by skipping exactly the part that buys nothing and runs
     * the part the chroma reference chain needs).
     * ROUND 13 (the v2-v3 speed round): the chroma-only LF at CODED
     * geometry cost ~11ms/frame on the 2-core box (deblock ~645 +
     * cdef ~1520ms per 168 frames -- 25% of the v7 pipe wall; v2
     * pays ZERO: this gate returns before it). THE ROUND'S A/B
     * MEASUREMENT (120-frame sync differential vs the v4 reference,
     * sealed clip): NOCLF Y=1.55 U=4.16 V=2.19 vs CLF Y=1.55
     * U=4.11 V=2.12 -- the chroma filters move the picture by
     * ~0.05 MAD chroma (the 11th round's 0.0006-slope finding holds
     * on the round-12 fixed lane), nowhere near worth 25% of the
     * wall. THE DEFAULT IS NOW THE V2-CLASS WHOLE-FRAME SKIP under
     * v7 (the field's directive: DisplayFit at v2-v3 speed);
     * BRAN_V7CLF=1 restores the chroma-only filter lane as the A/B
     * twin. */
    if (d->fit_sh && !d->dfd_v6) return;
    /* THE R16 CHROMA-DEBLOCK ARM: under the v10 lane the chroma
     * DEBLOCK runs in-chain (the tail closure -- the filtered chroma
     * enters the reference slots at the pixel commit, killing the
     * +0.0003..0.0009/frame compounding slope the field reported as
     * the remaining "very slight color bleeding"; +3.9ms/4K-frame
     * measured, the CDEF + LR stay skipped). The arm takes
     * precedence over the v7 whole-frame skip below; BRAN_NOV10DB=1
     * restores the fifteenth-round posture; BRAN_V7CLF=1 (the full
     * chroma-LF twin) still selects its own path for A/B. Falls
     * through to av1_loop_filter_frame: the deblock block runs
     * chroma-only (av1_lf_luma_off keys the luma off) and the
     * CDEF/LR sections carry the arm's own skip. */
    if (d->fit_sh && d->dfd_v7 && !d->dfd_v3 && !d->lf_clf_db) {
        /* v7: the round-13 default skips the whole frame (the v2
         * LF posture); BRAN_V7CLF=1 runs the chroma-only filters */
        static int v7clf = -1;
        if (v7clf < 0)
            v7clf = getenv("BRAN_V7CLF") ? 1 : 0;
        if (!v7clf) return;
    }
    if (getenv("AV1_DUMP_PRELF")) {
        /* dump the pre-filter reconstruction for filter-vs-recon triage */
        char nm[128];
        const int w = d->fr.upscaled_width, h = d->fr.frame_height;
        const size_t fsz = (size_t)w * h * 3 / 2;
        FILE *f;
        snprintf(nm, sizeof nm, "%s/prelf_%04d_%d.yuv", getenv("AV1_DUMP_PRELF"),
                 d->frame_counter, d->obu_seq);
        f = fopen(nm, "wb");
        if (f) {
            for (int i = 0; i < h; i++)
                fwrite(d->cur[0] + (size_t)i * d->y_stride, 1, w, f);
            for (int p = 1; p < 3; p++)
                for (int i = 0; i < (h + 1) / 2; i++)
                    fwrite(d->cur[p] + (size_t)i * d->c_stride, 1,
                           (w + 1) / 2, f);
            fclose(f);
            (void)fsz;
        }
    }
    av1_loop_filter_frame(d);
}

