/* ============================================================================
 *  zimdct.h -- the Z inverse MDCT (for the CELT decoder, RFC 6716 4.3.3).
 *
 *  Mirrors the reference's clt_mdct_backward structure exactly, in double
 *  precision: pre-rotation with the cos(2*pi*(i+.125)/N) table, a size-N/4
 *  complex FFT (the reference uses an FFT in place of an IFFT and swaps
 *  real/imag on both ends), post-rotation de-shuffle from both buffer ends,
 *  and the TDAC windowing/mirroring over the 120-sample overlap.
 *
 * SPEED LAYOUT: the recursive DFT used to re-derive its smallest
 *  prime factor and every (j*k)%n twiddle index at every call.  The split
 *  plan is a pure function of N4, so zimdct_init now precomputes a LEVEL
 *  PLAN -- one zlvl_t per recursion size holding n, p, m and a twiddle
 *  table with the EXACT same double values the old indexing produced
 *  (twr[q*((j*k)%n)] slots of the root table, copies made at init).
 *  zfft_rec is unchanged arithmetic: same sub-DFT split, same j-ascending
 *  accumulation order per output, same rounded operands; only the index
 *  arithmetic (mod/factor search) is gone and the size-2 levels run as
 *  split butterflies.  The m==1 tail levels read their inputs directly
 *  instead of recursing into 1-point copies.
 * ==========================================================================*/
#ifndef Z_IMDCT_H
#define Z_IMDCT_H

#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <math.h>
#include <emmintrin.h>   /* SSE2 kernels in zfft_exec (x86-64 baseline) */

/* ---- AVX2 4-wide size-2 combine kernel ------------------------------
 * BIT-EXACT by construction: element-wise mul/add/sub intrinsics only (the
 * compiler maps them to discrete vmulpd/vaddpd/vsubpd -- NO fma contraction),
 * the same rounded operation per output element as the SSE2 2-wide and the
 * scalar tail below; the 4 lanes are four INDEPENDENT outputs of the same
 * expression tree, so the results are identical to the 2-wide/serial forms.
 * Runtime-dispatched via CPUID (pre-Haswell/x86-64 boxes keep the SSE2
 * kernel; the AVX2 path never executes without the flag). */
#if (defined(__x86_64__) || defined(_M_X64)) && \
    (defined(__GNUC__) || defined(__clang__))
#define ZFFT_AVX2 1
#else
#define ZFFT_AVX2 0
#endif

#if ZFFT_AVX2
#include <immintrin.h>
static int zfft_avx2_ok(void)
{
    /* benign race: idempotent store, both writers store the same value */
    static volatile int cached;
    int c = cached;
    if (!c) {
        __builtin_cpu_init();
        c = __builtin_cpu_supports("avx2") ? 1 : -1;
        cached = c;
    }
    return c > 0;
}

__attribute__((target("avx2")))
static void zfft_c2_avx2(const double *A0r, const double *A0i,
                         const double *A1r, const double *A1i,
                         const double *twR, const double *twI,
                         double *Dr, double *Di, int m)
{
    int k = 0;
    for (; k + 3 < m; k += 4) {
        __m256d a0r = _mm256_loadu_pd(A0r + k);
        __m256d a0i = _mm256_loadu_pd(A0i + k);
        __m256d a1r = _mm256_loadu_pd(A1r + k);
        __m256d a1i = _mm256_loadu_pd(A1i + k);
        __m256d wrA = _mm256_loadu_pd(twR + k);
        __m256d wiA = _mm256_loadu_pd(twI + k);
        __m256d wrB = _mm256_loadu_pd(twR + k + m);
        __m256d wiB = _mm256_loadu_pd(twI + k + m);
        __m256d reA = _mm256_sub_pd(_mm256_mul_pd(a1r, wrA),
                                     _mm256_mul_pd(a1i, wiA));
        __m256d imA = _mm256_add_pd(_mm256_mul_pd(a1r, wiA),
                                     _mm256_mul_pd(a1i, wrA));
        __m256d reB = _mm256_sub_pd(_mm256_mul_pd(a1r, wrB),
                                     _mm256_mul_pd(a1i, wiB));
        __m256d imB = _mm256_add_pd(_mm256_mul_pd(a1r, wiB),
                                     _mm256_mul_pd(a1i, wrB));
        _mm256_storeu_pd(Dr + k,         _mm256_add_pd(a0r, reA));
        _mm256_storeu_pd(Di + k,         _mm256_add_pd(a0i, imA));
        _mm256_storeu_pd(Dr + k + m,     _mm256_add_pd(a0r, reB));
        _mm256_storeu_pd(Di + k + m,     _mm256_add_pd(a0i, imB));
    }
    /* remainder falls through to the caller's SSE2/scalar tail */
}
#endif /* ZFFT_AVX2 */

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

typedef struct {
    int n;             /* DFT size at this level (n = p*m)                     */
    int p;             /* smallest prime factor of n                            */
    int m;             /* n / p                                                  */
    const double *tw;  /* twiddles for the combine stage:
                          p == 2: twR[k], twI[k] SPLIT arrays of n entries
                                  (tw + 0 / tw + n) = (twr[qk], twi[qk])
                          p >  2: [k][j][2] pairs (k in [0,n), j in [0,p))
                                   = (twr[q*((j*k)%n)], twi[q*((j*k)%n)])        */
    double rt[16];     /* LEAF levels only (m == 1): the p roots
                          rt[2*i] = twr[q*i], rt[2*i+1] = twi[q*i], i in [0,p).
                          At a leaf the twiddles are p-th roots of unity, so
                          tw[k][j] == rt[(j*k)%p].                               */
} zlvl_t;

typedef struct {
    int NB;            /* block size; MDCT length N = 2*NB; FFT size NB/2 */
    int N4;            /* NB/2 */
    double *trig;      /* [NB]: cos(2*pi*(i+.125)/(2*NB))                    */
    double *twr;       /* [N4]: e^{-2*pi*i*k/N4} twiddles, real part         */
    double *twi;       /* [N4]: ...imag part                                 */
    double *copy;      /* [4*N4]: xr/xi/Xr/Xi de-interleave copies            */
    double *buf;       /* [2*N4]: the FFT in/out buffer                      */
    double *rec;       /* [4*N4]: recursion work area                         */
    zlvl_t lv[16];     /* the recursion plan: sizes N4, N4/2, ... (prime)    */
    int nlv;
    double *lvbuf;     /* backing store for the per-level twiddle tables      */
    int own_tables;    /* 0 = tables shared (clone), free skips them */
    double *own_scratch; /* clone's private copy/buf/rec backing */
} zimdct_t;

static inline int zimdct_init(zimdct_t *m, int NB)
{
    int i, n, nlv;
    size_t twneed, off;
    double *cur;
    m->nlv = 0;
    m->lvbuf = NULL;
    m->own_tables = 1;
    m->own_scratch = NULL;
    m->trig = (double *)malloc(sizeof(double)
                               * (size_t)(NB + 2 * (NB / 2) + 4 * (NB / 2)
                                          + 2 * (NB / 2) + 4 * (NB / 2)));
    if (!m->trig) { memset(m, 0, sizeof *m); return -1; }
    m->N4 = n = NB / 2;
    m->twr = m->trig + NB;
    m->twi = m->twr + n;
    m->copy = m->twi + n;
    m->buf = m->copy + 4 * n;
    m->rec = m->buf + 2 * n;
    m->NB = NB;
    for (i = 0; i < NB; i++)
        m->trig[i] = cos(2.0 * M_PI * (i + 0.125) / (2.0 * NB));
    for (i = 0; i < n; i++) {
        double ph = -2.0 * M_PI * i / n;
        m->twr[i] = cos(ph);
        m->twi[i] = sin(ph);
    }

    /* ---- build the recursion level plan + twiddle copies (init-time only).
     * Twiddle VALUES are copies of the root table slots the old runtime
     * indexing (idx = q * ((j*k)%n)) selected -- bit-identical doubles. */
    nlv = 0;
    twneed = 0;
    {
        int s = n;
        while (s > 1) {
            int p = 2, mm;
            while (s % p) p++;
            mm = s / p;
            m->lv[nlv].n = s;
            m->lv[nlv].p = p;
            m->lv[nlv].m = mm;
            m->lv[nlv].tw = NULL;
            memset(m->lv[nlv].rt, 0, sizeof m->lv[nlv].rt);
            twneed += (size_t)s * (size_t)(p == 2 ? 2 : 2 * p);
            nlv++;
            s = mm;
        }
    }
    m->nlv = nlv;
    m->lvbuf = NULL;
    if (nlv) {
        m->lvbuf = (double *)malloc(twneed * sizeof(double));
        if (!m->lvbuf) {
            free(m->trig);
            memset(m, 0, sizeof *m);
            return -1;
        }
        cur = m->lvbuf;
        off = 0;
        {
            int li, s = n;
            for (li = 0; li < nlv; li++) {
                int p = m->lv[li].p;
                int q = n / s;      /* root-table stride for this size */
                int k, j;
                m->lv[li].tw = cur + off;
                if (m->lv[li].m == 1) {
                    /* leaf: the p roots of unity from this level's stride */
                    for (j = 0; j < p && j < 8; j++) {
                        m->lv[li].rt[2 * j]     = m->twr[(size_t)q * j];
                        m->lv[li].rt[2 * j + 1] = m->twi[(size_t)q * j];
                    }
                }
                if (p == 2) {
                    /* SPLIT twR[]/twI[] of n entries -- (twr[q*k], twi[q*k]),
                     * (1*k)%n == k, k<n.  Split (not interleaved) so the
                     * butterfly streams are linear and element-wise. */
                    double *tR = cur + off;
                    double *tI = cur + off + (size_t)s;
                    for (k = 0; k < s; k++) {
                        tR[k] = m->twr[(size_t)q * k];
                        tI[k] = m->twi[(size_t)q * k];
                    }
                    off += (size_t)s * 2;
                } else {
                    /* [k][j][2]: (twr[q*((j*k)%s)], twi[q*((j*k)%s)]) */
                    for (k = 0; k < s; k++)
                        for (j = 0; j < p; j++) {
                            int a = (int)((unsigned)j * (unsigned)k % (unsigned)s);
                            int idx = q * a;
                            cur[off + ((size_t)k * p + j) * 2]     = m->twr[idx];
                            cur[off + ((size_t)k * p + j) * 2 + 1] = m->twi[idx];
                        }
                    off += (size_t)s * 2 * p;
                }
                s /= p;
            }
        }
    }
    return 0;
}

static inline void zimdct_free(zimdct_t *m)
{
    if (m->own_tables) {
        free(m->lvbuf);
        free(m->trig);
    }
    free(m->own_scratch);
    memset(m, 0, sizeof *m);
}

/* clone for a parallel worker -- the read-only tables (trig/twiddles
 * and the level plan) are SHARED with src; only the per-call scratch
 * (copy/buf/rec) is private.  Cuts the per-worker hot cache footprint. */
static inline int zimdct_clone_scratch(const zimdct_t *src, zimdct_t *dst)
{
    *dst = *src;
    dst->own_tables = 0;
    dst->own_scratch = (double *)malloc(sizeof(double) * (size_t)(10 * src->N4));
    if (!dst->own_scratch) { memset(dst, 0, sizeof *dst); return -1; }
    dst->copy = dst->own_scratch;
    dst->buf  = dst->own_scratch + 4 * src->N4;
    dst->rec  = dst->own_scratch + 6 * src->N4;
    return 0;
}

/* ---- size-N4 forward DFT (X = sum x e^{-2 pi i jk/n}), iterative
 * plan-driven mixed radix.  Arithmetic per output matches the original
 * recursive implementation exactly: same sub-DFT split (smallest prime
 * factor per level), same j-ascending accumulation order, same twiddle
 * double values.  The execution order is breadth-first instead of
 * depth-first, which is legal because every output depends only on its
 * own subtree -- outputs never interact across the combine.
 *
 * Level plan (lv[0] = root N4 ... lv[nlv-1] = prime leaf level):
 *   leaf node v (level nlv-1, size p) reads x[(v + (N4/p)*j)*s], j in [0,p)
 *   level li (size n = p*m) has N4/n nodes; node v's child j is the
 *   level-(li+1) node with address v + (N4/n)*j.
 * Level buffers are PLANAR (all re, then all im) and ping-pong between
 * scratch[0..N4)+scratch[N4..2*N4) and scratch[2*N4..3*N4)+scratch[3*N4..4*N4);
 * the root writes Xr/Xi.  The size-2 combine runs as explicit SSE2
 * kernels -- element-wise mul/add/sub with no contraction, i.e. the
 * same rounded operations as the scalar form. */
static void zfft_exec(const double *xr, const double *xi,
                      double *Xr, double *Xi, int s,
                      const zlvl_t *lv, int nlv, double *scratch)
{
    int N4 = lv[0].n;
    double *b0r = scratch,        *b0i = scratch + N4;
    double *b1r = scratch + 2*N4, *b1i = scratch + 3*N4;
    double *cur_r, *cur_i;
    int li;

    if (nlv < 1) return;

    /* ---- phase 1: the prime-size leaves (m == 1) -------------------- */
    {
        const zlvl_t *L = &lv[nlv - 1];
        int p = L->p;                    /* == L->n (m == 1) */
        int nodes = N4 / p;
        size_t jstride = (size_t)nodes * (size_t)s;   /* = nodes*s element stride */
        const double *rt = L->rt;        /* p roots of unity (from this level) */
        int v, k, j;
        int leaf_is_root = (nlv == 1);
        if (p > 16) {                    /* unreachable for CELT sizes */
            for (k = 0; k < N4; k++) { Xr[k] = 0; Xi[k] = 0; }
            return;
        }
        if (p == 5) {
            /* Unrolled 5-point DFT.  The j=0 term is the identity
             * (root 1 + a -0.0 imag), accumulated first in the reference
             * order -- hoisted here as the seed value (the +/-0-only
             * difference is invisible through the add/mult pipeline and
             * in the int16 PCM).  X[k] = A0 + sum_{j=1..4} A_j r_{(jk)%5}. */
            const double r1r = rt[2], r1i = rt[3];
            const double r2r = rt[4], r2i = rt[5];
            const double r3r = rt[6], r3i = rt[7];
            const double r4r = rt[8], r4i = rt[9];
            for (v = 0; v < nodes; v++) {
                const double *ax = xr + (size_t)v * s;
                const double *ai = xi + (size_t)v * s;
                double *outr = leaf_is_root ? NULL : b0r + (size_t)v * 5;
                double *outi = leaf_is_root ? NULL : b0i + (size_t)v * 5;
                double a0r = ax[0],           a0i = ai[0];
                double a1r = ax[jstride],     a1i = ai[jstride];
                double a2r = ax[2*jstride],   a2i = ai[2*jstride];
                double a3r = ax[3*jstride],   a3i = ai[3*jstride];
                double a4r = ax[4*jstride],   a4i = ai[4*jstride];
                double sr, si;
                /* k=0: every root is r0 = 1 -> plain j-ordered sum */
                sr = a0r + a1r + a2r + a3r + a4r;
                si = a0i + a1i + a2i + a3i + a4i;
                if (leaf_is_root) { Xr[v*5] = sr; Xi[v*5] = si; }
                else { outr[0] = sr; outi[0] = si; }
                /* k=1: roots r1 r2 r3 r4 */
                sr = a0r; si = a0i;
                sr += a1r*r1r - a1i*r1i; si += a1r*r1i + a1i*r1r;
                sr += a2r*r2r - a2i*r2i; si += a2r*r2i + a2i*r2r;
                sr += a3r*r3r - a3i*r3i; si += a3r*r3i + a3i*r3r;
                sr += a4r*r4r - a4i*r4i; si += a4r*r4i + a4i*r4r;
                if (leaf_is_root) { Xr[v*5+1] = sr; Xi[v*5+1] = si; }
                else { outr[1] = sr; outi[1] = si; }
                /* k=2: roots r2 r4 r1 r3 */
                sr = a0r; si = a0i;
                sr += a1r*r2r - a1i*r2i; si += a1r*r2i + a1i*r2r;
                sr += a2r*r4r - a2i*r4i; si += a2r*r4i + a2i*r4r;
                sr += a3r*r1r - a3i*r1i; si += a3r*r1i + a3i*r1r;
                sr += a4r*r3r - a4i*r3i; si += a4r*r3i + a4i*r3r;
                if (leaf_is_root) { Xr[v*5+2] = sr; Xi[v*5+2] = si; }
                else { outr[2] = sr; outi[2] = si; }
                /* k=3: roots r3 r1 r4 r2 */
                sr = a0r; si = a0i;
                sr += a1r*r3r - a1i*r3i; si += a1r*r3i + a1i*r3r;
                sr += a2r*r1r - a2i*r1i; si += a2r*r1i + a2i*r1r;
                sr += a3r*r4r - a3i*r4i; si += a3r*r4i + a3i*r4r;
                sr += a4r*r2r - a4i*r2i; si += a4r*r2i + a4i*r2r;
                if (leaf_is_root) { Xr[v*5+3] = sr; Xi[v*5+3] = si; }
                else { outr[3] = sr; outi[3] = si; }
                /* k=4: roots r4 r3 r2 r1 */
                sr = a0r; si = a0i;
                sr += a1r*r4r - a1i*r4i; si += a1r*r4i + a1i*r4r;
                sr += a2r*r3r - a2i*r3i; si += a2r*r3i + a2i*r3r;
                sr += a3r*r2r - a3i*r2i; si += a3r*r2i + a3i*r2r;
                sr += a4r*r1r - a4i*r1i; si += a4r*r1i + a4i*r1r;
                if (leaf_is_root) { Xr[v*5+4] = sr; Xi[v*5+4] = si; }
                else { outr[4] = sr; outi[4] = si; }
            }
        } else {
            double Ar[16], Ai[16];       /* p <= 16 */
            for (v = 0; v < nodes; v++) {
                const double *ax = xr + (size_t)v * s;
                const double *ai = xi + (size_t)v * s;
                double *outr = leaf_is_root ? NULL : b0r + (size_t)v * p;
                double *outi = leaf_is_root ? NULL : b0i + (size_t)v * p;
                for (j = 0; j < p; j++) {
                    Ar[j] = ax[(size_t)j * jstride];
                    Ai[j] = ai[(size_t)j * jstride];
                }
                for (k = 0; k < p; k++) {
                    double sr = Ar[0], si = Ai[0];   /* j = 0: identity seed */
                    for (j = 1; j < p; j++) {
                        int m2 = (int)((unsigned)j * (unsigned)k % (unsigned)p);
                        double wr = rt[2 * m2], wi = rt[2 * m2 + 1];
                        sr += Ar[j] * wr - Ai[j] * wi;
                        si += Ar[j] * wi + Ai[j] * wr;
                    }
                    if (leaf_is_root) { Xr[v * p + k] = sr; Xi[v * p + k] = si; }
                    else { outr[k] = sr; outi[k] = si; }
                }
            }
        }
        cur_r = b0r; cur_i = b0i;
    }

    /* ---- phases 2+3: combine levels, smallest to largest ------------ */
    for (li = nlv - 2; li >= 0; li--) {
        const zlvl_t *L = &lv[li];
        int n = L->n, p = L->p, m = L->m;
        int nodes = N4 / n;
        double *dst_r = NULL, *dst_i = NULL;
        int v, k, j;

        if (li != 0) {
            dst_r = (cur_r == b0r) ? b1r : b0r;
            dst_i = (cur_i == b0i) ? b1i : b0i;
        }

        if (p == 2) {
            /* node v: A0 = cur + v*m, A1 = A0 + N4/2 (element offset).
             * X[k]   = A0[k] + w^k     * A1[k]   (j order 0, 1)
             * X[k+m] = A0[k] + w^{k+m} * A1[k]                                        */
            const double *twR = L->tw, *twI = L->tw + n;
#if ZFFT_AVX2
            /* the 4-wide AVX2 kernel (runtime-dispatched); the node
             * loop stays here so the tail/remainder path below is the
             * untouched SSE2+scalar body. */
            int use_avx2 = zfft_avx2_ok();
            for (v = 0; use_avx2 && v < nodes; v++) {
                const double *A0r = cur_r + (size_t)v * m;
                const double *A0i = cur_i + (size_t)v * m;
                double *Dr = (li == 0) ? Xr : dst_r + (size_t)v * n;
                double *Di = (li == 0) ? Xi : dst_i + (size_t)v * n;
                zfft_c2_avx2(A0r, A0i, A0r + (N4 >> 1), A0i + (N4 >> 1),
                             twR, twI, Dr, Di, m);
                /* the kernel covered [0, m & ~3); the SSE2/scalar tail
                 * below finishes the remainder (m % 4 in {0,1,2,3}) */
                k = m & ~3;
                {
                    const double *A1r = A0r + (N4 >> 1);
                    const double *A1i = A0i + (N4 >> 1);
                    for (; k + 1 < m; k += 2) {
                        __m128d a0r = _mm_loadu_pd(A0r + k);
                        __m128d a0i = _mm_loadu_pd(A0i + k);
                        __m128d a1r = _mm_loadu_pd(A1r + k);
                        __m128d a1i = _mm_loadu_pd(A1i + k);
                        __m128d wrA = _mm_loadu_pd(twR + k);
                        __m128d wiA = _mm_loadu_pd(twI + k);
                        __m128d wrB = _mm_loadu_pd(twR + k + m);
                        __m128d wiB = _mm_loadu_pd(twI + k + m);
                        __m128d reA = _mm_sub_pd(_mm_mul_pd(a1r, wrA),
                                                 _mm_mul_pd(a1i, wiA));
                        __m128d imA = _mm_add_pd(_mm_mul_pd(a1r, wiA),
                                                 _mm_mul_pd(a1i, wrA));
                        __m128d reB = _mm_sub_pd(_mm_mul_pd(a1r, wrB),
                                                 _mm_mul_pd(a1i, wiB));
                        __m128d imB = _mm_add_pd(_mm_mul_pd(a1r, wiB),
                                                 _mm_mul_pd(a1i, wrB));
                        _mm_storeu_pd(Dr + k,         _mm_add_pd(a0r, reA));
                        _mm_storeu_pd(Di + k,         _mm_add_pd(a0i, imA));
                        _mm_storeu_pd(Dr + k + m,     _mm_add_pd(a0r, reB));
                        _mm_storeu_pd(Di + k + m,     _mm_add_pd(a0i, imB));
                    }
                    for (; k < m; k++) {
                        double wrA = twR[k], wiA = twI[k];
                        double wrB = twR[k + m], wiB = twI[k + m];
                        double a0r = A0r[k], a0i = A0i[k];
                        double a1r = A1r[k], a1i = A1i[k];
                        Dr[k]         = a0r + (a1r * wrA - a1i * wiA);
                        Di[k]         = a0i + (a1r * wiA + a1i * wrA);
                        Dr[k + m]     = a0r + (a1r * wrB - a1i * wiB);
                        Di[k + m]     = a0i + (a1r * wiB + a1i * wrB);
                    }
                }
            }
            for (v = 0; !use_avx2 && v < nodes; v++) {
#else
            for (v = 0; v < nodes; v++) {
#endif
                const double *A0r = cur_r + (size_t)v * m;
                const double *A0i = cur_i + (size_t)v * m;
                const double *A1r = A0r + (N4 >> 1);
                const double *A1i = A0i + (N4 >> 1);
                double *Dr = (li == 0) ? Xr : dst_r + (size_t)v * n;
                double *Di = (li == 0) ? Xi : dst_i + (size_t)v * n;
                k = 0;
                for (; k + 1 < m; k += 2) {
                    __m128d a0r = _mm_loadu_pd(A0r + k);
                    __m128d a0i = _mm_loadu_pd(A0i + k);
                    __m128d a1r = _mm_loadu_pd(A1r + k);
                    __m128d a1i = _mm_loadu_pd(A1i + k);
                    __m128d wrA = _mm_loadu_pd(twR + k);
                    __m128d wiA = _mm_loadu_pd(twI + k);
                    __m128d wrB = _mm_loadu_pd(twR + k + m);
                    __m128d wiB = _mm_loadu_pd(twI + k + m);
                    __m128d reA = _mm_sub_pd(_mm_mul_pd(a1r, wrA),
                                             _mm_mul_pd(a1i, wiA));
                    __m128d imA = _mm_add_pd(_mm_mul_pd(a1r, wiA),
                                             _mm_mul_pd(a1i, wrA));
                    __m128d reB = _mm_sub_pd(_mm_mul_pd(a1r, wrB),
                                             _mm_mul_pd(a1i, wiB));
                    __m128d imB = _mm_add_pd(_mm_mul_pd(a1r, wiB),
                                             _mm_mul_pd(a1i, wrB));
                    _mm_storeu_pd(Dr + k,         _mm_add_pd(a0r, reA));
                    _mm_storeu_pd(Di + k,         _mm_add_pd(a0i, imA));
                    _mm_storeu_pd(Dr + k + m,     _mm_add_pd(a0r, reB));
                    _mm_storeu_pd(Di + k + m,     _mm_add_pd(a0i, imB));
                }
                for (; k < m; k++) {
                    double wrA = twR[k], wiA = twI[k];
                    double wrB = twR[k + m], wiB = twI[k + m];
                    double a0r = A0r[k], a0i = A0i[k];
                    double a1r = A1r[k], a1i = A1i[k];
                    Dr[k]         = a0r + (a1r * wrA - a1i * wiA);
                    Di[k]         = a0i + (a1r * wiA + a1i * wrA);
                    Dr[k + m]     = a0r + (a1r * wrB - a1i * wiB);
                    Di[k + m]     = a0i + (a1r * wiB + a1i * wrB);
                }
            }
        } else {
            /* general radix-p combine, j-ascending accumulation per output;
             * k is walked as r + m*b so no division is needed (each output
             * is independent, so the visit order is free).  The j=0 term is
             * the identity (its twiddle is root 1) and seeds the sum,
             * matching the reference accumulation sequence. */
            const double *tw = L->tw;    /* [k][j][2] */
            int b, r;
            for (v = 0; v < nodes; v++) {
                double *Dr = (li == 0) ? Xr : dst_r + (size_t)v * n;
                double *Di = (li == 0) ? Xi : dst_i + (size_t)v * n;
                const double *A0r = cur_r + (size_t)v * m;
                const double *A0i = cur_i + (size_t)v * m;
                for (b = 0; b < p; b++) {
                    for (r = 0; r < m; r++) {
                        const double *tp = tw + (size_t)(r + m * b) * (2 * p);
                        double sr = A0r[r];
                        double si = A0i[r];
                        for (j = 1; j < p; j++) {
                            const double *Ajr = cur_r + (size_t)(v + nodes * j) * m + r;
                            const double *Aji = cur_i + (size_t)(v + nodes * j) * m + r;
                            double wr = tp[2 * j], wi = tp[2 * j + 1];
                            double ar = Ajr[0], ai = Aji[0];
                            sr += ar * wr - ai * wi;
                            si += ar * wi + ai * wr;
                        }
                        Dr[r + m * b] = sr;
                        Di[r + m * b] = si;
                    }
                }
            }
        }
        if (li != 0) { cur_r = dst_r; cur_i = dst_i; }
    }
}

/* the parallel engine defers the ENTRY TDAC mirror (the only
 * cross-packet part of the synthesis) to the stitch lane.  When
 * entry_tdac == 0 the final mirror is skipped and the raw head stays in
 * out[60..119] -- the stitch applies z_tdac_entry() later with the true
 * incoming tail.  All arithmetic is unchanged. */
static void z_tdac_entry(double *out, const double *tail, const float *window)
{
    static const double zeros[60] = {0};
    int i;
    if (!tail) tail = zeros;
    for (i = 0; i < 60; i++) {
        double x1 = out[120 - 1 - i];
        double x2 = tail[i];
        out[i] = (double)window[120 - 1 - i] * x2 - (double)window[i] * x1;
        out[120 - 1 - i] = (double)window[i] * x2
                         + (double)window[120 - 1 - i] * x1;
    }
}

static inline void zimdct_backward(zimdct_t *m, double *in, int stride,
                                    double *out, const float *window,
                                    int entry_tdac)
{
    const int NB = m->NB, N2 = NB, N4 = m->N4;
    const int overlap = 120;               /* CELT constant */
    const double *t = m->trig;
    double *xr = m->copy, *xi = m->copy + N4;
    double *Xr = m->copy + 2 * N4, *Xi = m->copy + 3 * N4;
    int i;

    /* Pre-rotation: read the block's NB/2-bin spectrum (stride-interleaved),
     * store complex (re=yi, im=yr) -- the reference's FFT-for-IFFT swap.
 * ( written straight into the de-interleaved FFT input arrays --
     * the values are identical to the old two-step buf->copy route.) */
    for (i = 0; i < N4; i++) {
        double x1 = in[(size_t)stride * 2 * i];
        double x2 = in[(size_t)stride * (N2 - 1 - 2 * i)];
        xr[i] = x1 * t[i] - x2 * t[N4 + i];     /* yi */
        xi[i] = x2 * t[i] + x1 * t[N4 + i];     /* yr */
    }

    /* FFT of size N4 (unscaled, natural in/out). */
    zfft_exec(xr, xi, Xr, Xi, 1, m->lv, m->nlv, m->rec);

    /* Post-rotate and de-shuffle from both ends at once, writing the raw
 * NB time samples straight to the output frame position ( the
     * old version staged through buf + memcpy; same values, same slots).
     * re0/im0 pair = (Xi[i],   Xr[i]);  re1/im1 = (Xi[N4-1-i], Xr[N4-1-i]). */
    {
        int ov2 = overlap >> 1;
        double *d0 = out + ov2;
        double *d1 = out + ov2 + N2 - 2;
        for (i = 0; i < (N4 + 1) >> 1; i++) {
            double re0 = Xi[i], im0 = Xr[i];
            double re1 = Xi[N4 - 1 - i], im1 = Xr[N4 - 1 - i];
            double t0 = t[i], t1 = t[N4 + i];
            double yr0 = re0 * t0 + im0 * t1;
            double yi0 = re0 * t1 - im0 * t0;
            double t0b = t[N4 - i - 1], t1b = t[N2 - i - 1];
            double yr1 = re1 * t0b + im1 * t1b;
            double yi1 = re1 * t1b - im1 * t0b;
            d0[0] = yr0;
            d1[1] = yi0;
            d1[0] = yr1;
            d0[1] = yi1;
            d0 += 2;
            d1 -= 2;
        }
    }

    /* Mirror on both sides for TDAC: combine this block's head with the
     * previous block's raw tail (still sitting at out[0..59]).
 * [ ] skipped for the first block of a parallel packet's first
     * frame -- the stitch lane runs z_tdac_entry() with the true tail. */
    if (entry_tdac) {
        int ov2 = overlap / 2;
        for (i = 0; i < ov2; i++) {
            double x1 = out[overlap - 1 - i];
            double x2 = out[i];
            out[i] = (double)window[overlap - 1 - i] * x2
                   - (double)window[i] * x1;
            out[overlap - 1 - i] = (double)window[i] * x2
                                 + (double)window[overlap - 1 - i] * x1;
        }
    }
}

#endif
