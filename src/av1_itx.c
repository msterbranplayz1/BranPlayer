/* av1_itx.c -- AV1 inverse transforms.
 *
 * Direct implementation of the AV1 Bitstream & Decoding Process
 * Specification v1.0.0 with Errata 1, section 7.13 (Inverse transform
 * process): butterfly functions B/H (7.13.2.1), inverse DCT (7.13.2.3),
 * inverse ADST4/8/16 (7.13.2.6-7.13.2.8) with input/output permutations
 * (7.13.2.4/5), inverse WHT (7.13.2.10), identity transforms
 * (7.13.2.11-7.13.2.15), and the 2D inverse transform (7.13.3).
 * Clean-room: written from the spec text only.*/
#include "av1_internal.h"
#include "av1_smallxfer.h"   /* sx_fill inline spans */

#ifdef AV1_PROFILE
/* prof-build-only TX-size histogram (never compiled into ship/dbg):
 * counts av1_inverse_transform entries per AV1_TX_SIZES_ALL index, so
 * the AVX2 coverage question (which sizes miss the w,h>=8 batch) is
 * answered with data instead of guesses. */
#include <stdio.h>
static unsigned long long g_itx_hist[AV1_TX_SIZES_ALL];
static int g_itx_hist_reg;
static void g_itx_hist_dump(void) {
    fprintf(stderr, "ITXHIST");
    for (int i = 0; i < AV1_TX_SIZES_ALL; i++)
        fprintf(stderr, " %llu", g_itx_hist[i]);
    fprintf(stderr, "\n");
}
#endif

/* Cos128_Lookup[65] (spec 7.13.2.1) */
static const int cos128_lookup[65] = {
    4096, 4095, 4091, 4085, 4076, 4065, 4052, 4036,
    4017, 3996, 3973, 3948, 3920, 3889, 3857, 3822,
    3784, 3745, 3703, 3659, 3612, 3564, 3513, 3461,
    3406, 3349, 3290, 3229, 3166, 3102, 3035, 2967,
    2896, 2824, 2751, 2675, 2598, 2520, 2440, 2359,
    2276, 2191, 2106, 2019, 1931, 1842, 1751, 1660,
    1567, 1474, 1380, 1285, 1189, 1092, 995, 897,
    799, 700, 601, 501, 401, 301, 201, 101, 0
};

#define SINPI_1_9 1321
#define SINPI_2_9 2482
#define SINPI_3_9 3344
#define SINPI_4_9 3803

/* per-thread butterfly working array (tile-parallel decoding) */
static _Thread_local int32_t T[64];

/* Performance: B/H/cos128/sin128/brev are force-inlined so the global
 * T[] working array can be promoted to registers inside each transform
 * (74M+17M calls/frame-scale workloads). Identical integer operations
 * and evaluation order to the spec pseudo-code -- bit-exact. */
static inline __attribute__((always_inline)) int cos128(int angle) {
    int a2 = angle & 255;
    if (a2 >= 0 && a2 <= 64) return cos128_lookup[a2];
    if (a2 > 64 && a2 <= 128) return -cos128_lookup[128 - a2];
    if (a2 > 128 && a2 <= 192) return -cos128_lookup[a2 - 128];
    return cos128_lookup[256 - a2];
}
static inline __attribute__((always_inline)) int sin128(int angle) {
    return cos128(angle - 64);
}

static inline __attribute__((always_inline)) int brev(int numBits, int x) {
    int t = 0;
    for (int i = 0; i < numBits; i++) {
        int bit = (x >> i) & 1;
        t += bit << (numBits - 1 - i);
    }
    return t;
}

/* B(a, b, angle, flip, r) -- butterfly rotation (spec 7.13.2.1) */
static inline __attribute__((always_inline)) void B(int a, int b, int angle,
                                                    int flip, int r) {
    int c = cos128(angle), s = sin128(angle);
    int32_t x = T[a] * (int32_t)c - T[b] * (int32_t)s;
    int32_t y = T[a] * (int32_t)s + T[b] * (int32_t)c;
    int32_t lim = (int32_t)1 << (r - 1);
    T[a] = av1_clip(av1_round2(x, 12), -lim, lim - 1);
    T[b] = av1_clip(av1_round2(y, 12), -lim, lim - 1);
    if (flip) {
        int32_t tmp = T[a];
        T[a] = T[b];
        T[b] = tmp;
    }
}

/* H(a, b, flip, r) -- Hadamard rotation (spec 7.13.2.1) */
static inline __attribute__((always_inline)) void H(int a, int b, int flip,
                                                    int r) {
    if (flip) { int t = a; a = b; b = t; }
    int32_t x = T[a], y = T[b];
    int32_t lim = (int32_t)1 << (r - 1);
    T[a] = av1_clip(x + y, -lim, lim - 1);
    T[b] = av1_clip(x - y, -lim, lim - 1);
}

/* Inverse DCT array permutation (7.13.2.2) */
static inline __attribute__((always_inline)) void idct_permute(int n) {
    int32_t copyT[64];
    memcpy(copyT, T, sizeof(int32_t) * (1 << n));
    for (int i = 0; i < (1 << n); i++)
        T[i] = copyT[brev(n, i)];
}

/* Inverse DCT (7.13.2.3) -- steps transcribed verbatim.
 * Dispatch below passes compile-time n so every loop trip count, brev()
 * value and cos/sin angle const-folds after full unrolling. The emitted
 * arithmetic is identical to the generic form -- bit-exact. */
static inline __attribute__((always_inline)) void inverse_dct_impl(int n, int r) {
    idct_permute(n);
    int i, j;
    if (n == 6) for (i = 0; i <= 15; i++) B(32 + i, 63 - i, 63 - 4 * brev(4, i), 0, r);
    if (n >= 5) for (i = 0; i <= 7; i++) B(16 + i, 31 - i, 6 + (brev(3, 7 - i) << 3), 0, r);
    if (n == 6) for (i = 0; i <= 15; i++) H(32 + i * 2, 33 + i * 2, i & 1, r);
    if (n >= 4) for (i = 0; i <= 3; i++) B(8 + i, 15 - i, 12 + (brev(2, 3 - i) << 4), 0, r);
    if (n >= 5) for (i = 0; i <= 7; i++) H(16 + 2 * i, 17 + 2 * i, i & 1, r);
    if (n == 6) for (i = 0; i <= 3; i++) for (j = 0; j <= 1; j++)
        B(62 - i * 4 - j, 33 + i * 4 + j, 60 - 16 * brev(2, i) + 64 * j, 1, r);
    if (n >= 3) for (i = 0; i <= 1; i++) B(4 + i, 7 - i, 56 - 32 * i, 0, r);
    if (n >= 4) for (i = 0; i <= 3; i++) H(8 + 2 * i, 9 + 2 * i, i & 1, r);
    if (n >= 5) for (i = 0; i <= 1; i++) for (j = 0; j <= 1; j++)
        B(30 - 4 * i - j, 17 + 4 * i + j, 24 + (j << 6) + ((1 - i) << 5), 1, r);
    if (n == 6) for (i = 0; i <= 7; i++) for (j = 0; j <= 1; j++)
        H(32 + i * 4 + j, 35 + i * 4 - j, i & 1, r);
    for (i = 0; i <= 1; i++) B(2 * i, 2 * i + 1, 32 + 16 * i, 1 - i, r);
    if (n >= 3) for (i = 0; i <= 1; i++) H(4 + 2 * i, 5 + 2 * i, i, r);
    if (n >= 4) for (i = 0; i <= 1; i++) B(14 - i, 9 + i, 48 + 64 * i, 1, r);
    if (n >= 5) for (i = 0; i <= 3; i++) for (j = 0; j <= 1; j++)
        H(16 + 4 * i + j, 19 + 4 * i - j, i & 1, r);
    if (n == 6) for (i = 0; i <= 1; i++) for (j = 0; j <= 3; j++)
        B(61 - i * 8 - j, 34 + i * 8 + j, 56 - i * 32 + (j >> 1) * 64, 1, r);
    for (i = 0; i <= 1; i++) H(i, 3 - i, 0, r);
    if (n >= 3) B(6, 5, 32, 1, r);
    if (n >= 4) for (i = 0; i <= 1; i++) for (j = 0; j <= 1; j++)
        H(8 + 4 * i + j, 11 + 4 * i - j, i, r);
    if (n >= 5) for (i = 0; i <= 3; i++) B(29 - i, 18 + i, 48 + (i >> 1) * 64, 1, r);
    if (n == 6) for (i = 0; i <= 3; i++) for (j = 0; j <= 3; j++)
        H(32 + 8 * i + j, 39 + 8 * i - j, i & 1, r);
    if (n >= 3) for (i = 0; i <= 3; i++) H(i, 7 - i, 0, r);
    if (n >= 4) for (i = 0; i <= 1; i++) B(13 - i, 10 + i, 32, 1, r);
    if (n >= 5) for (i = 0; i <= 1; i++) for (j = 0; j <= 3; j++)
        H(16 + i * 8 + j, 23 + i * 8 - j, i, r);
    if (n == 6) for (i = 0; i <= 7; i++) B(59 - i, 36 + i, i < 4 ? 48 : 112, 1, r);
    if (n >= 4) for (i = 0; i <= 7; i++) H(i, 15 - i, 0, r);
    if (n >= 5) for (i = 0; i <= 3; i++) B(27 - i, 20 + i, 32, 1, r);
    if (n == 6) for (i = 0; i <= 7; i++) {
        H(32 + i, 47 - i, 0, r);
        H(48 + i, 63 - i, 1, r);
    }
    if (n >= 5) for (i = 0; i <= 15; i++) H(i, 31 - i, 0, r);
    if (n == 6) for (i = 0; i <= 7; i++) B(55 - i, 40 + i, 32, 1, r);
    if (n == 6) for (i = 0; i <= 31; i++) H(i, 63 - i, 0, r);
}

static void inverse_dct(int n, int r) {
    switch (n) {
    case 2: inverse_dct_impl(2, r); break;
    case 3: inverse_dct_impl(3, r); break;
    case 4: inverse_dct_impl(4, r); break;
    case 5: inverse_dct_impl(5, r); break;
    default: inverse_dct_impl(6, r); break;
    }
}

/* Inverse ADST input permutation (7.13.2.4) */
static inline __attribute__((always_inline)) void adst_permute_in(int n) {
    int n0 = 1 << n;
    int32_t copyT[16];
    memcpy(copyT, T, sizeof(int32_t) * n0);
    for (int i = 0; i < n0; i++) {
        int idx = (i & 1) ? (i - 1) : (n0 - i - 1);
        T[i] = copyT[idx];
    }
}

/* Inverse ADST output permutation (7.13.2.5) */
static inline __attribute__((always_inline)) void adst_permute_out(int n) {
    int n0 = 1 << n;
    int32_t copyT[16];
    memcpy(copyT, T, sizeof(int32_t) * n0);
    for (int i = 0; i < n0; i++) {
        int a = (i >> 3) & 1;
        int b = ((i >> 2) & 1) ^ ((i >> 3) & 1);
        int c = ((i >> 1) & 1) ^ ((i >> 2) & 1);
        int d = (i & 1) ^ ((i >> 1) & 1);
        int idx = ((d << 3) | (c << 2) | (b << 1) | a) >> (4 - n);
        T[i] = (i & 1) ? -copyT[idx] : copyT[idx];
    }
}

/* Inverse ADST4 (7.13.2.6) */
static void iadst4(int r) {
    (void)r;
    int32_t s[7], x[4];
    int32_t a7 = T[0] - T[2];
    int32_t b7 = a7 + T[3];
    s[0] = SINPI_1_9 * T[0];
    s[1] = SINPI_2_9 * T[0];
    s[2] = SINPI_3_9 * T[1];
    s[3] = SINPI_4_9 * T[2];
    s[4] = SINPI_1_9 * T[2];
    s[5] = SINPI_2_9 * T[3];
    s[6] = SINPI_4_9 * T[3];
    s[0] = s[0] + s[3];
    s[1] = s[1] - s[4];
    s[3] = s[2];
    s[2] = SINPI_3_9 * b7;
    s[0] = s[0] + s[5];
    s[1] = s[1] - s[6];
    x[0] = s[0] + s[3];
    x[1] = s[1] + s[3];
    x[2] = s[2];
    x[3] = s[0] + s[1];
    x[3] = x[3] - s[3];
    T[0] = av1_round2(x[0], 12);
    T[1] = av1_round2(x[1], 12);
    T[2] = av1_round2(x[2], 12);
    T[3] = av1_round2(x[3], 12);
}

/* Inverse ADST8 (7.13.2.7) */
static void iadst8(int r) {
    adst_permute_in(3);
    for (int i = 0; i <= 3; i++) B(2 * i, 2 * i + 1, 60 - 16 * i, 1, r);
    for (int i = 0; i <= 3; i++) H(i, 4 + i, 0, r);
    for (int i = 0; i <= 1; i++) B(4 + 3 * i, 5 + i, 48 - 32 * i, 1, r);
    for (int j = 0; j <= 1; j++) for (int i = 0; i <= 1; i++)
        H(4 * j + i, 2 + 4 * j + i, 0, r);
    for (int i = 0; i <= 1; i++) B(2 + 4 * i, 3 + 4 * i, 32, 1, r);
    adst_permute_out(3);
}

/* Inverse ADST16 (7.13.2.8) */
static void iadst16(int r) {
    adst_permute_in(4);
    for (int i = 0; i <= 7; i++) B(2 * i, 2 * i + 1, 62 - 8 * i, 1, r);
    for (int i = 0; i <= 7; i++) H(i, 8 + i, 0, r);
    for (int i = 0; i <= 1; i++) {
        B(8 + 2 * i, 9 + 2 * i, 56 - 32 * i, 1, r);
        B(13 + 2 * i, 12 + 2 * i, 8 + 32 * i, 1, r);
    }
    for (int j = 0; j <= 1; j++) for (int i = 0; i <= 3; i++)
        H(8 * j + i, 4 + 8 * j + i, 0, r);
    for (int j = 0; j <= 1; j++) for (int i = 0; i <= 1; i++)
        B(4 + 8 * j + 3 * i, 5 + 8 * j + i, 48 - 32 * i, 1, r);
    for (int j = 0; j <= 3; j++) for (int i = 0; i <= 1; i++)
        H(4 * j + i, 2 + 4 * j + i, 0, r);
    for (int i = 0; i <= 3; i++) B(2 + 4 * i, 3 + 4 * i, 32, 1, r);
    adst_permute_out(4);
}

static void iadst(int n, int r) {
    if (n == 2) iadst4(r);
    else if (n == 3) iadst8(r);
    else iadst16(r);
}

/* Inverse WHT (7.13.2.10) */
static void iwht(int shift) {
    int32_t a = T[0] >> shift;
    int32_t c = T[1] >> shift;
    int32_t d = T[2] >> shift;
    int32_t b = T[3] >> shift;
    a += c;
    d -= b;
    int32_t e = (a - d) >> 1;
    b = e - b;
    c = e - c;
    a -= b;
    d += c;
    T[0] = a; T[1] = b; T[2] = c; T[3] = d;
}

/* Inverse identity transforms (7.13.2.11 - 7.13.2.15) */
static void identity_tx(int n) {
    if (n == 2) {
        for (int i = 0; i < 4; i++) T[i] = av1_round2(T[i] * 5793, 12);
    } else if (n == 3) {
        for (int i = 0; i < 8; i++) T[i] = T[i] * 2;
    } else if (n == 4) {
        for (int i = 0; i < 16; i++) T[i] = av1_round2(T[i] * 11586, 12);
    } else {
        for (int i = 0; i < 32; i++) T[i] = T[i] * 4;
    }
}

#if defined(__SSE2__) && (defined(__x86_64__) || defined(__i386__))
#include <emmintrin.h>
#include <immintrin.h>
/* =====================================================================
 * AVX2 batch transform ( speed campaign).
 *
 * The profiling that motivated this (IOD 1440p, worst frames):
 * itx = ~80% of the residual stage (dequant 15%, add 4% - the add is
 * already AVX2), and DCT-DCT at 16x16/32x32/64x64 = ~90% of itx time.
 *
 * Strategy: the scalar row loop runs the SAME 1D butterfly network
 * once per row (and once per column in the column pass). Rows are
 * independent, columns are independent -> process EIGHT at once, one
 * per 256-bit lane. Every lane performs the identical integer
 * operation sequence as the scalar code (same multiplies, same
 * av1_round2 (add + arithmetic shift), same clip, same evaluation
 * order), so the output is bit-identical for any worker count; the
 * scalar path stays as the exact twin (BRAN_NO_ITXAVX=1) and runs on
 * non-AVX2 hardware.
 *
 *   Row pass: batches of 8 rows; V[j] holds element j of rows r..r+7
 *   (strided loads from dequant, strided stores to residual - the
 *   dequant/residual blocks are small and L1-resident).
 *   Column pass: batches of 8 columns; C[i] holds residual[i*w+c..c+8]
 *   (contiguous loads/stores).
 * Zero-row / zero-column skips keep the scalar semantics per batch:
 * an all-zero input row/column transforms to all-zero output
 * (butterflies of zeros stay zero, round2(0,k)==0, clip(0)==0), so
 * processing a batch that contains zero lines alongside active ones
 * is bit-exact, and fully-dead batches are memset/skipped exactly
 * like the scalar code.
 * Only bitdepth-8-representable arithmetic matters here: |T| stays
 * below 2^(r-1) with r <= bitdepth+8, so the 32-bit vpmulld products
 * cannot wrap before the >>12 rounding - identical to the scalar
 * int32 math.
 * Gate: w >= 8 and h >= 8 (every such tx size has w,h in
 * {8,16,32,64}, multiples of 8) and !lossless. 4-wide/4-high rects
 * and WHT/ADST4 stay on the scalar path (they are ~7% of itx time).
 * ===================================================================== */

/* AVX2 capability probe (twin-gated like the recon add). */
static int itx_have_avx2(void) {
    static _Thread_local int cached = -1;
    if (cached < 0) {
        cached = __builtin_cpu_supports("avx2") ? 1 : 0;
        if (cached && getenv && getenv("BRAN_NO_ITXAVX")) cached = 0;
    }
    return cached;
}

/* /IDTX elementwise fast-path probe (BRAN_NO_ITXIDTX=1 twin). */
static int itx_idtx_fast(void) {
    static _Thread_local int cached = -1;
    if (cached < 0) {
        cached = itx_have_avx2() ? 1 : 0;
        if (cached && getenv && getenv("BRAN_NO_ITXIDTX")) cached = 0;
    }
    return cached;
}

#define ITX_R2_12 2048   /* round2(x, 12) bias */

/* Vector butterfly twins of B/H (spec 7.13.2.1). Per-lane op sequence
 * is IDENTICAL to the scalar butterflies: 32-bit multiply-low (the
 * products cannot wrap, see the header comment), subtract/add, round2
 * via add + arithmetic shift right 12, clip via min/max. flip swaps
 * the outputs exactly like the scalar. */
#define VB(a, b, angle, flip) do {                                       \
    __m256i _c = _mm256_set1_epi32(cos128(angle));                       \
    __m256i _s = _mm256_set1_epi32(sin128(angle));                       \
    __m256i _x = _mm256_sub_epi32(_mm256_mullo_epi32(V[a], _c),          \
                                  _mm256_mullo_epi32(V[b], _s));          \
    __m256i _y = _mm256_add_epi32(_mm256_mullo_epi32(V[a], _s),          \
                                  _mm256_mullo_epi32(V[b], _c));          \
    _x = _mm256_srai_epi32(_mm256_add_epi32(_x, _mm256_set1_epi32(ITX_R2_12)), 12); \
    _y = _mm256_srai_epi32(_mm256_add_epi32(_y, _mm256_set1_epi32(ITX_R2_12)), 12); \
    _x = _mm256_max_epi32(_mm256_min_epi32(_x, limhi), limlo);         \
    _y = _mm256_max_epi32(_mm256_min_epi32(_y, limhi), limlo);         \
    if (flip) { V[a] = _y; V[b] = _x; } else { V[a] = _x; V[b] = _y; }   \
} while (0)

#define VH(a, b, flip) do {                                              \
    __m256i _x, _y;                                                      \
    if (flip) { _x = V[b]; _y = V[a]; } else { _x = V[a]; _y = V[b]; }   \
    __m256i _s0 = _mm256_add_epi32(_x, _y);                              \
    __m256i _s1 = _mm256_sub_epi32(_x, _y);                              \
    _s0 = _mm256_max_epi32(_mm256_min_epi32(_s0, limhi), limlo);       \
    _s1 = _mm256_max_epi32(_mm256_min_epi32(_s1, limhi), limlo);       \
    /* scalar H swaps the INDICES before writing: with flip the sum   \
     * lands in T[b] and the (sign-correct) difference in T[a] */      \
    if (flip) { V[b] = _s0; V[a] = _s1; } else { V[a] = _s0; V[b] = _s1; } \
} while (0)

/* 8x8 int32 transpose (self-inverse): in x[8] lane j = column j of
 * row i... in X[i] = row i (lanes = columns), out Y[j] = column j
 * (lanes = rows). Canonical 3-stage unpack/permute network. */
__attribute__((target("avx2")))
static void transpose8x8_epi32(const __m256i *x, __m256i *y) {
    __m256i t0 = _mm256_unpacklo_epi32(x[0], x[1]);
    __m256i t1 = _mm256_unpackhi_epi32(x[0], x[1]);
    __m256i t2 = _mm256_unpacklo_epi32(x[2], x[3]);
    __m256i t3 = _mm256_unpackhi_epi32(x[2], x[3]);
    __m256i t4 = _mm256_unpacklo_epi32(x[4], x[5]);
    __m256i t5 = _mm256_unpackhi_epi32(x[4], x[5]);
    __m256i t6 = _mm256_unpacklo_epi32(x[6], x[7]);
    __m256i t7 = _mm256_unpackhi_epi32(x[6], x[7]);
    __m256i u0 = _mm256_unpacklo_epi64(t0, t2);
    __m256i u1 = _mm256_unpackhi_epi64(t0, t2);
    __m256i u2 = _mm256_unpacklo_epi64(t1, t3);
    __m256i u3 = _mm256_unpackhi_epi64(t1, t3);
    __m256i u4 = _mm256_unpacklo_epi64(t4, t6);
    __m256i u5 = _mm256_unpackhi_epi64(t4, t6);
    __m256i u6 = _mm256_unpacklo_epi64(t5, t7);
    __m256i u7 = _mm256_unpackhi_epi64(t5, t7);
    y[0] = _mm256_permute2x128_si256(u0, u4, 0x20);
    y[1] = _mm256_permute2x128_si256(u1, u5, 0x20);
    y[2] = _mm256_permute2x128_si256(u2, u6, 0x20);
    y[3] = _mm256_permute2x128_si256(u3, u7, 0x20);
    y[4] = _mm256_permute2x128_si256(u0, u4, 0x31);
    y[5] = _mm256_permute2x128_si256(u1, u5, 0x31);
    y[6] = _mm256_permute2x128_si256(u2, u6, 0x31);
    y[7] = _mm256_permute2x128_si256(u3, u7, 0x31);
}

/* round2(x * k, 12) elementwise (rect-scale + identity taps). */
static inline __attribute__((target("avx2"), always_inline))
__m256i vround2_mul12(__m256i x, int k) {
    return _mm256_srai_epi32(
        _mm256_add_epi32(_mm256_mullo_epi32(x, _mm256_set1_epi32(k)),
                         _mm256_set1_epi32(ITX_R2_12)), 12);
}

/* ---- inverse DCT, vector twin (7.13.2.3). Same stage order, same
 * butterfly index patterns as inverse_dct_impl; the brev()
 * permutations become register copies (each T[i] is one vector).
 * The brev index sets are compile-time constants (n <= 6), so the
 * permutation is a table walk instead of 64 per-element bit-reversal
 * loops (the loops ran 2.1M times/frame on 1440p keyframes). */
static const uint8_t brev_tab[2][64] = {
    /* n = 4 (16 entries used) and n = 5 (32 used) share this row;
     * values = bit-reversal of the index in the low bits */
    { 0, 8, 4, 12, 2, 10, 6, 14, 1, 9, 5, 13, 3, 11, 7, 15,
      0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
      0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
      0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 },
    /* n = 6: bit-reversal of 6-bit indices */
    { 0, 32, 16, 48, 8, 40, 24, 56, 4, 36, 20, 52, 12, 44, 28, 60,
      2, 34, 18, 50, 10, 42, 26, 58, 6, 38, 22, 54, 14, 46, 30, 62,
      1, 33, 17, 49, 9, 41, 25, 57, 5, 37, 21, 53, 13, 45, 29, 61,
      3, 35, 19, 51, 11, 43, 27, 59, 7, 39, 23, 55, 15, 47, 31, 63 }
};
static const uint8_t *brev_table_for_n[7] = {
    NULL, NULL, NULL, NULL,
    brev_tab[0],   /* n=4 -> 16 entries (row shared with n=5) */
    brev_tab[0],   /* n=5 -> 32 entries: index-reversal of 5 bits is the
                      same table restricted (low-5-bit reversal == low-6
                      reversal of idx<<1); indices are masked below */
    brev_tab[1]    /* n=6 */
};

/* r2: permute copy-back NV -> V. The plain element loop (and
 * round 1's loadu/storeu loop!) were idiom-matched by GCC 14 -O3
 * into one libc memcpy per permute (5.37M calls / 300 4K frames);
 * the exact-size switch has no variable-length run to match. */
__attribute__((target("avx2")))
static inline void sx_ymm_copyback(__m256i *V, const __m256i *NV,
                                   int n0) {
#define SXYA1(o) _mm256_storeu_si256(&V[o], \
                                     _mm256_loadu_si256(&NV[o]))
#define SXYA2(o) SXYA1(o); SXYA1((o) + 1)
#define SXYA4(o) SXYA2(o); SXYA2((o) + 2)
#define SXYA8(o) SXYA4(o); SXYA4((o) + 4)
#define SXYA16(o) SXYA8(o); SXYA8((o) + 8)
#define SXYA32(o) SXYA16(o); SXYA16((o) + 16)
#define SXYA64(o) SXYA32(o); SXYA32((o) + 32)
    switch (n0) {
    case 64: SXYA64(0); return;
    case 32: SXYA32(0); return;
    case 16: SXYA16(0); return;
    case 8:  SXYA8(0);  return;
    case 4:  SXYA4(0);  return;
    default: break;   /* n0 in {1,2}: unreachable in practice */
    }
    for (int i = 0; i < n0; i++) V[i] = NV[i];
#undef SXYA64
#undef SXYA32
#undef SXYA16
#undef SXYA8
#undef SXYA4
#undef SXYA2
#undef SXYA1
}

__attribute__((target("avx2")))
static void idct_permute_v(__m256i *V, int n) {
    /* n in {3,4,5,6} in practice (n=3 handled by the shared 16-entry
     * row too: 3-bit reversal is the 4-bit table's even entries --
     * simpler to keep the generic tiny loop for n<4). */
    if (n >= 4) {
        const uint8_t *bt = brev_table_for_n[n];
        int n0 = 1 << n;
        __m256i NV[64];
        if (n == 5) {
            /* 5-bit reversal: brev5(i) = brev6(i) >> 1 (i fits in 5
             * bits, so its 6-bit reversal has a zero LSB) */
            for (int i = 0; i < n0; i++)
                NV[i] = V[brev_tab[1][i] >> 1];
        } else {
            for (int i = 0; i < n0; i++)
                NV[i] = V[bt[i]];
        }
        sx_ymm_copyback(V, NV, n0);
        return;
    }
    __m256i NV[64];
    for (int i = 0; i < (1 << n); i++)
        NV[i] = V[brev(n, i)];
    sx_ymm_copyback(V, NV, 1 << n);
}

__attribute__((target("avx2")))
static void inverse_dct_v(int n, int r, __m256i *V,
                          __m256i limlo, __m256i limhi) {
    (void)r;
    int i, j;
    if (n == 6) for (i = 0; i <= 15; i++) VB(32 + i, 63 - i, 63 - 4 * brev(4, i), 0);
    if (n >= 5) for (i = 0; i <= 7; i++) VB(16 + i, 31 - i, 6 + (brev(3, 7 - i) << 3), 0);
    if (n == 6) for (i = 0; i <= 15; i++) VH(32 + i * 2, 33 + i * 2, i & 1);
    if (n >= 4) for (i = 0; i <= 3; i++) VB(8 + i, 15 - i, 12 + (brev(2, 3 - i) << 4), 0);
    if (n >= 5) for (i = 0; i <= 7; i++) VH(16 + 2 * i, 17 + 2 * i, i & 1);
    if (n == 6) for (i = 0; i <= 3; i++) for (j = 0; j <= 1; j++)
        VB(62 - i * 4 - j, 33 + i * 4 + j, 60 - 16 * brev(2, i) + 64 * j, 1);
    if (n >= 3) for (i = 0; i <= 1; i++) VB(4 + i, 7 - i, 56 - 32 * i, 0);
    if (n >= 4) for (i = 0; i <= 3; i++) VH(8 + 2 * i, 9 + 2 * i, i & 1);
    if (n >= 5) for (i = 0; i <= 1; i++) for (j = 0; j <= 1; j++)
        VB(30 - 4 * i - j, 17 + 4 * i + j, 24 + (j << 6) + ((1 - i) << 5), 1);
    if (n == 6) for (i = 0; i <= 7; i++) for (j = 0; j <= 1; j++)
        VH(32 + i * 4 + j, 35 + i * 4 - j, i & 1);
    for (i = 0; i <= 1; i++) VB(2 * i, 2 * i + 1, 32 + 16 * i, 1 - i);
    if (n >= 3) for (i = 0; i <= 1; i++) VH(4 + 2 * i, 5 + 2 * i, i);
    if (n >= 4) for (i = 0; i <= 1; i++) VB(14 - i, 9 + i, 48 + 64 * i, 1);
    if (n >= 5) for (i = 0; i <= 3; i++) for (j = 0; j <= 1; j++)
        VH(16 + 4 * i + j, 19 + 4 * i - j, i & 1);
    if (n == 6) for (i = 0; i <= 1; i++) for (j = 0; j <= 3; j++)
        VB(61 - i * 8 - j, 34 + i * 8 + j, 56 - i * 32 + (j >> 1) * 64, 1);
    for (i = 0; i <= 1; i++) VH(i, 3 - i, 0);
    if (n >= 3) VB(6, 5, 32, 1);
    if (n >= 4) for (i = 0; i <= 1; i++) for (j = 0; j <= 1; j++)
        VH(8 + 4 * i + j, 11 + 4 * i - j, i);
    if (n >= 5) for (i = 0; i <= 3; i++) VB(29 - i, 18 + i, 48 + (i >> 1) * 64, 1);
    if (n == 6) for (i = 0; i <= 3; i++) for (j = 0; j <= 3; j++)
        VH(32 + 8 * i + j, 39 + 8 * i - j, i & 1);
    if (n >= 3) for (i = 0; i <= 3; i++) VH(i, 7 - i, 0);
    if (n >= 4) for (i = 0; i <= 1; i++) VB(13 - i, 10 + i, 32, 1);
    if (n >= 5) for (i = 0; i <= 1; i++) for (j = 0; j <= 3; j++)
        VH(16 + i * 8 + j, 23 + i * 8 - j, i);
    if (n == 6) for (i = 0; i <= 7; i++) VB(59 - i, 36 + i, i < 4 ? 48 : 112, 1);
    if (n >= 4) for (i = 0; i <= 7; i++) VH(i, 15 - i, 0);
    if (n >= 5) for (i = 0; i <= 3; i++) VB(27 - i, 20 + i, 32, 1);
    if (n == 6) for (i = 0; i <= 7; i++) {
        VH(32 + i, 47 - i, 0);
        VH(48 + i, 63 - i, 1);
    }
    if (n >= 5) for (i = 0; i <= 15; i++) VH(i, 31 - i, 0);
    if (n == 6) for (i = 0; i <= 7; i++) VB(55 - i, 40 + i, 32, 1);
    if (n == 6) for (i = 0; i <= 31; i++) VH(i, 63 - i, 0);
    (void)j;
}

/* ---- inverse ADST8/16, vector twins (7.13.2.7/7.13.2.8). */
__attribute__((target("avx2")))
static void adst_permute_in_v(__m256i *V, int n) {
    int n0 = 1 << n;
    __m256i NV[16];
    for (int i = 0; i < n0; i++) {
        int idx = (i & 1) ? (i - 1) : (n0 - i - 1);
        NV[i] = V[idx];
    }
    sx_ymm_copyback(V, NV, n0);
}

__attribute__((target("avx2")))
static void adst_permute_out_v(__m256i *V, int n) {
    int n0 = 1 << n;
    __m256i NV[16];
    for (int i = 0; i < n0; i++) {
        int a = (i >> 3) & 1;
        int b = ((i >> 2) & 1) ^ ((i >> 3) & 1);
        int c = ((i >> 1) & 1) ^ ((i >> 2) & 1);
        int d = (i & 1) ^ ((i >> 1) & 1);
        int idx = ((d << 3) | (c << 2) | (b << 1) | a) >> (4 - n);
        NV[i] = (i & 1) ? _mm256_sub_epi32(_mm256_setzero_si256(), V[idx])
                        : V[idx];
    }
    sx_ymm_copyback(V, NV, n0);
}

__attribute__((target("avx2")))
static void iadst8_v(__m256i *V, __m256i limlo, __m256i limhi) {
    adst_permute_in_v(V, 3);
    for (int i = 0; i <= 3; i++) VB(2 * i, 2 * i + 1, 60 - 16 * i, 1);
    for (int i = 0; i <= 3; i++) VH(i, 4 + i, 0);
    for (int i = 0; i <= 1; i++) VB(4 + 3 * i, 5 + i, 48 - 32 * i, 1);
    for (int j = 0; j <= 1; j++) for (int i = 0; i <= 1; i++)
        VH(4 * j + i, 2 + 4 * j + i, 0);
    for (int i = 0; i <= 1; i++) VB(2 + 4 * i, 3 + 4 * i, 32, 1);
    adst_permute_out_v(V, 3);
}

__attribute__((target("avx2")))
static void iadst16_v(__m256i *V, __m256i limlo, __m256i limhi) {
    adst_permute_in_v(V, 4);
    for (int i = 0; i <= 7; i++) VB(2 * i, 2 * i + 1, 62 - 8 * i, 1);
    for (int i = 0; i <= 7; i++) VH(i, 8 + i, 0);
    for (int i = 0; i <= 1; i++) {
        VB(8 + 2 * i, 9 + 2 * i, 56 - 32 * i, 1);
        VB(13 + 2 * i, 12 + 2 * i, 8 + 32 * i, 1);
    }
    for (int j = 0; j <= 1; j++) for (int i = 0; i <= 3; i++)
        VH(8 * j + i, 4 + 8 * j + i, 0);
    for (int j = 0; j <= 1; j++) for (int i = 0; i <= 1; i++)
        VB(4 + 8 * j + 3 * i, 5 + 8 * j + i, 48 - 32 * i, 1);
    for (int j = 0; j <= 3; j++) for (int i = 0; i <= 1; i++)
        VH(4 * j + i, 2 + 4 * j + i, 0);
    for (int i = 0; i <= 3; i++) VB(2 + 4 * i, 3 + 4 * i, 32, 1);
    adst_permute_out_v(V, 4);
}

__attribute__((target("avx2")))
static void iadst_v(int n, __m256i *V, __m256i limlo, __m256i limhi) {
    if (n == 3) iadst8_v(V, limlo, limhi);
    else iadst16_v(V, limlo, limhi);
}

/* identity taps (7.13.2.11-15), elementwise */
__attribute__((target("avx2")))
static void identity_tx_v(int n, __m256i *V) {
    if (n == 3) {
        for (int i = 0; i < 8; i++) V[i] = _mm256_add_epi32(V[i], V[i]);
    } else if (n == 4) {
        for (int i = 0; i < 16; i++) V[i] = vround2_mul12(V[i], 11586);
    } else {
        /* n == 5 or 6: x * 4 (and n==2, unreachable under the w>=8
         * gate, uses 5793 - kept for completeness) */
        if (n == 2) for (int i = 0; i < 4; i++) V[i] = vround2_mul12(V[i], 5793);
        else for (int i = 0; i < (1 << n); i++)
            V[i] = _mm256_slli_epi32(V[i], 2);
    }
}

/* One 1D transform dispatch for a vector set V[0..1<<n): mirrors the
 * scalar per-pass txType dispatch. `rowpass` selects the row-type
 * mapping, else the column mapping. */
/* ( audit I2): class LUT replaces the 9-compare dispatch
 * (51K+ calls per 4K frame). 1 = dct, 2 = adst, 0 = identity, in the
 * enum order DCT_DCT, ADST_DCT, DCT_ADST, ADST_ADST, FLIPADST_DCT,
 * DCT_FLIPADST, FLIPADST_FLIPADST, ADST_FLIPADST, FLIPADST_ADST,
 * IDTX, V_DCT, H_DCT, V_ADST, H_ADST, V_FLIPADST, H_FLIPADST.
 * Row-pass dct = {0,1,4,11}, adst = {2,3,5,6,7,8,13,15};
 * col-pass dct = {0,2,5,10}, adst = {1,3,4,6,7,8,12,14}. */
static const uint8_t itx1d_class_lut[2][16] = {
    /* col pass (rowpass == 0) */
    {1, 2, 1, 2, 2, 1, 2, 2, 2, 0, 1, 0, 2, 0, 2, 0},
    /* row pass (rowpass == 1) */
    {1, 1, 2, 2, 1, 2, 2, 2, 2, 0, 0, 1, 0, 2, 0, 2},
};

__attribute__((target("avx2")))
static void itx1d_v(int n, int txType, int rowpass, __m256i *V,
                    __m256i limlo, __m256i limhi) {
    unsigned cls = itx1d_class_lut[rowpass != 0][txType & 15];
    if (cls == 1) {
        idct_permute_v(V, n);
        inverse_dct_v(n, 0, V, limlo, limhi);
    } else if (cls == 2) {
        iadst_v(n, V, limlo, limhi);
    } else {
        identity_tx_v(n, V);
    }
}

/* AVX2 twin of av1_inverse_transform (w,h >= 8, !lossless only). */
__attribute__((target("avx2")))
static void av1_inverse_transform_avx2(int txSz, int txType, int bitdepth,
                                       const int32_t *dequant,
                                       int32_t *residual) {
    int log2w = av1_tx_width_log2[txSz];
    int log2h = av1_tx_height_log2[txSz];
    int w = 1 << log2w, h = 1 << log2h;
    int tw = w < 32 ? w : 32;
    int rowShift = av1_transform_row_shift[txSz];
    int colShift = 4;
    int rowClampRange = bitdepth + 8;
    int colClampRange = (bitdepth + 6) > 16 ? (bitdepth + 6) : 16;
    int rectScale = (log2w - log2h > 0) ? (log2w - log2h) : (log2h - log2w);
    __m256i limrow_lo = _mm256_set1_epi32(-(int)((int32_t)1 << (rowClampRange - 1)));
    __m256i limrow_hi = _mm256_set1_epi32((int)((int32_t)1 << (rowClampRange - 1)) - 1);
    __m256i limcol_lo = _mm256_set1_epi32(-(int)((int32_t)1 << (colClampRange - 1)));
    __m256i limcol_hi = _mm256_set1_epi32((int)((int32_t)1 << (colClampRange - 1)) - 1);

    /* /identity x identity collapses to an elementwise pass
     * (see the S21 block comment above the file's AVX2 section: same
     * per-element op sequence as both batch passes in order, zero
     * regions proven identical). Streaming loads/stores only -- no
     * transposes, no strided column pass, no batch dispatch. */
    if (txType == AV1_IDTX && itx_idtx_fast()) {
        int th_ = h < 32 ? h : 32;
        int tw_ = w < 32 ? w : 32;
        /* input-based active rectangle (superset of the batch code's
         * output-based skips -- stored values agree, see proof) */
        int lastNzRow = -1, lastNzCol = -1;
        for (int i = 0; i < h && i < th_; i++) {
            const int32_t *dq = &dequant[(size_t)i * tw_];
            for (int j = 0; j < tw_; j++)
                if (dq[j]) { if (i > lastNzRow) lastNzRow = i; break; }
            for (int j = tw_ - 1; j > lastNzCol; j--)
                if (dq[j]) { lastNzCol = j; break; }
        }
        if (lastNzRow < 0) {
            sx_fill_x(residual, 0, sizeof(int32_t) * (size_t)w * (size_t)h);
            return;
        }
        /* zero-fill everything outside the active rectangle in ONE
         * pass: dead rows full-width, then dead tails of live rows */
        for (int i = lastNzRow + 1; i < h; i++)
            sx_fill_x(&residual[(size_t)i * w], 0,
                      sizeof(int32_t) * (size_t)w);
        for (int i = 0; i <= lastNzRow; i++)
            sx_fill_x(&residual[(size_t)i * w + (lastNzCol + 1)], 0,
                      sizeof(int32_t) * (size_t)(w - (lastNzCol + 1)));
        /* hoisted elementwise ops: rect pre-scale, per-pass identity
         * scales, row round2 + col clamp, col round2(4) */
        const int idw2 = (log2w == 3), idw4 = (log2w == 4);
        const int idh2 = (log2h == 3), idh4 = (log2h == 4);
        const __m256i rrow = _mm256_set1_epi32(
            rowShift > 0 ? 1 << (rowShift - 1) : 0);
        const __m256i rcol = _mm256_set1_epi32(1 << 3);
        for (int i = 0; i <= lastNzRow; i++) {
            const int32_t *dq = &dequant[(size_t)i * tw_];
            int32_t *out = &residual[(size_t)i * w];
            for (int j = 0; j <= lastNzCol; j += 8) {
                __m256i v = _mm256_loadu_si256((const __m256i *)&dq[j]);
                if (rectScale == 1) v = vround2_mul12(v, 2896);
                if (idw2) v = _mm256_add_epi32(v, v);
                else if (idw4) v = vround2_mul12(v, 11586);
                else v = _mm256_slli_epi32(v, 2);
                if (rowShift > 0)
                    v = _mm256_srai_epi32(_mm256_add_epi32(v, rrow),
                                          rowShift);
                v = _mm256_max_epi32(_mm256_min_epi32(v, limcol_hi),
                                     limcol_lo);
                if (idh2) v = _mm256_add_epi32(v, v);
                else if (idh4) v = vround2_mul12(v, 11586);
                else v = _mm256_slli_epi32(v, 2);
                v = _mm256_srai_epi32(_mm256_add_epi32(v, rcol), 4);
                _mm256_storeu_si256((__m256i *)&out[j], v);
            }
        }
        return;
    }

    /* ---- Row pass (8 rows per batch) ----
 * lastNzRow scan runs DOWNWARD with 8-wide vector row
     * tests (OR-accumulate + testz). The first non-zero row from the
     * top IS the last non-zero row -- the value is bit-identical to
     * the scalar upward scan; only the search got faster. Dense
     * blocks (the common case) hit on the first row test; sparse
     * blocks test mostly-zero rows at 8 int32s per compare. tw is a
     * multiple of 8 under the w>=8 gate ({8,16,32}). */
    int th = h < 32 ? h : 32;
    int lastNzRow = -1;
    for (int i = th - 1; i >= 0; i--) {
        const int32_t *dq = &dequant[(size_t)i * tw];
        __m256i acc = _mm256_setzero_si256();
        for (int j = 0; j < tw; j += 8)
            acc = _mm256_or_si256(acc,
                _mm256_loadu_si256((const __m256i *)&dq[j]));
        if (!_mm256_testz_si256(acc, acc)) { lastNzRow = i; break; }
    }
    for (int r = 0; r < h; r += 8) {
        if (r > lastNzRow) {
            /* dead batch: rows are zero (scalar memsets them); the
             * span is 32*w = 256..2048 bytes, above sx_fill's 128B
 * switch -- sx_fill_n keeps it inline ( was 8.1K
             * libc memset calls per 4K frame) */
            sx_fill_x(&residual[(size_t)r * w], 0,
                      sizeof(int32_t) * (size_t)w * 8);
            continue;
        }
        __m256i V[64];
        /* Tile loads + transpose: 8 contiguous row loads per 8-column
         * tile, one 8x8 transpose -> V[j] = element j of rows r..r+7.
         * (The strided gather/scatter this replaces measured 2.4x;
         * the tiles make every access contiguous.) tw and w are
         * multiples of 8 under the w>=8 gate. */
        for (int tc = 0; tc < tw; tc += 8) {
            __m256i Xr[8], Yc[8];
            if (r + 8 <= th) {
                for (int i2 = 0; i2 < 8; i2++)
                    Xr[i2] = _mm256_loadu_si256(
                        (const __m256i *)&dequant[(size_t)(r + i2) * tw + tc]);
            } else {
                /* rows >= th have no dequant data (64-point transforms
                 * carry only 32 rows): the scalar loop reads them as 0 */
                for (int i2 = 0; i2 < 8; i2++) {
                    if (r + i2 < th)
                        Xr[i2] = _mm256_loadu_si256(
                            (const __m256i *)&dequant[(size_t)(r + i2) * tw + tc]);
                    else
                        Xr[i2] = _mm256_setzero_si256();
                }
            }
            transpose8x8_epi32(Xr, Yc);
            for (int j = 0; j < 8; j++) V[tc + j] = Yc[j];
        }
        /* r2: the plain zero loop (and round 1's storeu loop)
         * was idiom-matched into one libc memset call of (w-tw)*32
         * bytes -- exact-size switch instead */
        if (w > tw)
            sx_fill_x(&V[tw], 0, sizeof(__m256i) * (size_t)(w - tw));
        if (rectScale == 1)
            for (int j = 0; j < w; j++)
                V[j] = vround2_mul12(V[j], 2896);
        itx1d_v(log2w, txType, 1, V, limrow_lo, limrow_hi);
        /* round2(rowShift) + the between-passes clamp (identical to
         * the scalar: clip to the column clamp range) */
        for (int j = 0; j < w; j++) {
            __m256i x = V[j];
            if (rowShift > 0)
                x = _mm256_srai_epi32(
                    _mm256_add_epi32(x,
                                     _mm256_set1_epi32(1 << (rowShift - 1))),
                    rowShift);
            V[j] = _mm256_max_epi32(_mm256_min_epi32(x, limcol_hi), limcol_lo);
        }
        /* transpose back + contiguous row stores (the transpose is
         * self-inverse) */
        for (int tc = 0; tc < w; tc += 8) {
            __m256i Yc[8], Xr[8];
            for (int j = 0; j < 8; j++) Yc[j] = V[tc + j];
            transpose8x8_epi32(Yc, Xr);
            for (int i2 = 0; i2 < 8; i2++)
                _mm256_storeu_si256(
                    (__m256i *)&residual[(size_t)(r + i2) * w + tc], Xr[i2]);
        }
    }

    /* ---- Column pass (8 columns per batch) ----
     * lastNzCol scan identical to the scalar code. */
    int lastNzCol = -1;
    {
        int nRows = lastNzRow + 1 < h ? lastNzRow + 1 : h;
        for (int i = 0; i < nRows; i++) {
            const int32_t *rr = &residual[(size_t)i * w];
            for (int j = w - 1; j > lastNzCol; j--)
                if (rr[j]) { lastNzCol = j; break; }
        }
    }
    for (int c = 0; c < w; c += 8) {
        if (c > lastNzCol) break;   /* all remaining columns are zero */
        __m256i C[64];
        for (int i = 0; i < h; i++)
            C[i] = _mm256_loadu_si256(
                (const __m256i *)&residual[(size_t)i * w + c]);
        itx1d_v(log2h, txType, 0, C, limcol_lo, limcol_hi);
        for (int i = 0; i < h; i++) {
            __m256i x = _mm256_srai_epi32(
                _mm256_add_epi32(C[i], _mm256_set1_epi32(1 << (colShift - 1))),
                colShift);
            _mm256_storeu_si256((__m256i *)&residual[(size_t)i * w + c], x);
        }
    }
}
#endif /* SSE2/x86 */

/* 2D inverse transform (7.13.3).
 * dequant: tw*th coefficients (row-major, [i*tw+j]).
 * residual: w*h output samples (row-major, [i*w+j]). */
/* Scalar reference implementation (also the non-AVX2 path and the
 * BRAN_NO_ITXAVX=1 twin). */
static void av1_inverse_transform_scalar(int txSz, int txType, int lossless,
                                         int bitdepth, const int32_t *dequant,
                                         int32_t *residual) {
    int log2w = av1_tx_width_log2[txSz];
    int log2h = av1_tx_height_log2[txSz];
    int w = 1 << log2w, h = 1 << log2h;
    int tw = w < 32 ? w : 32;
    int th = h < 32 ? h : 32;
    int rowShift = lossless ? 0 : av1_transform_row_shift[txSz];
    int colShift = lossless ? 0 : 4;
    int rowClampRange = bitdepth + 8;
    int colClampRange = (bitdepth + 6) > 16 ? (bitdepth + 6) : 16;
    int rectScale = (log2w - log2h > 0) ? (log2w - log2h) : (log2h - log2w);

    /* Row transforms. Zero-row skip (bit-exact): every 1D transform here
     * is linear with integer-only steps; an all-zero input row produces
     * an all-zero output row (butterflies/rotations of zeros stay zero,
     * round2(0,k)==0, clip(0)==0). Rows whose dequant entries are all
     * zero (including rows >= th, padded zero in the original loop) are
     * replaced by a zero fill. */
    int lastNzRow = -1;
    for (int i = 0; i < h && i < th; i++) {
        const int32_t *dq = &dequant[(size_t)i * tw];
        for (int j = 0; j < tw; j++)
            if (dq[j]) { lastNzRow = i; break; }
    }
    for (int i = 0; i <= lastNzRow; i++) {
        for (int j = 0; j < w; j++)
            T[j] = (i < 32 && j < 32) ? dequant[i * tw + j] : 0;
        if (rectScale == 1)
            for (int j = 0; j < w; j++)
                T[j] = av1_round2(T[j] * 2896, 12);
        if (lossless) {
            iwht(2);
        } else if (txType == AV1_DCT_DCT || txType == AV1_ADST_DCT ||
                   txType == AV1_FLIPADST_DCT || txType == AV1_H_DCT) {
            inverse_dct(log2w, rowClampRange);
        } else if (txType == AV1_DCT_ADST || txType == AV1_ADST_ADST ||
                   txType == AV1_DCT_FLIPADST || txType == AV1_FLIPADST_FLIPADST ||
                   txType == AV1_ADST_FLIPADST || txType == AV1_FLIPADST_ADST ||
                   txType == AV1_H_ADST || txType == AV1_H_FLIPADST) {
            iadst(log2w, rowClampRange);
        } else {
            identity_tx(log2w);
        }
        for (int j = 0; j < w; j++)
            residual[i * w + j] = av1_round2(T[j], rowShift);
    }

    /* Zero-fill the skipped rows (their transform output is zero). */
    for (int i = lastNzRow + 1; i < h; i++)
        sx_fill(&residual[(size_t)i * w], 0, (int)(sizeof(int32_t) * (size_t)w));

    /* Clamp between row and column transforms. Rows beyond lastNzRow
     * are already zero and clip(0) == 0, so only clamp the active rows. */
    {
        int32_t lim = (int32_t)1 << (colClampRange - 1);
        int nRows = lastNzRow + 1 < h ? lastNzRow + 1 : h;
        for (int i = 0; i < nRows; i++)
            for (int j = 0; j < w; j++)
                residual[i * w + j] = av1_clip(residual[i * w + j], -lim, lim - 1);
    }

    /* Column transforms. Zero-column skip (bit-exact): a column that is
     * zero after the row pass stays zero through the 1D transform and
     * round2(0, colShift) == 0, so the read-transform-write collapses to
     * nothing. Track the last nonzero column during the row pass. */
    int lastNzCol = -1;
    for (int i = 0; i <= lastNzRow && i < h; i++) {
        const int32_t *rr = &residual[(size_t)i * w];
        for (int j = w - 1; j > lastNzCol; j--)
            if (rr[j]) { lastNzCol = j; break; }
    }
    for (int j = 0; j <= lastNzCol; j++) {
        for (int i = 0; i < h; i++)
            T[i] = residual[i * w + j];
        if (lossless) {
            iwht(0);
        } else if (txType == AV1_DCT_DCT || txType == AV1_DCT_ADST ||
                   txType == AV1_DCT_FLIPADST || txType == AV1_V_DCT) {
            inverse_dct(log2h, colClampRange);
        } else if (txType == AV1_ADST_DCT || txType == AV1_ADST_ADST ||
                   txType == AV1_FLIPADST_DCT || txType == AV1_FLIPADST_FLIPADST ||
                   txType == AV1_ADST_FLIPADST || txType == AV1_FLIPADST_ADST ||
                   txType == AV1_V_ADST || txType == AV1_V_FLIPADST) {
            iadst(log2h, colClampRange);
        } else {
            identity_tx(log2h);
        }
        for (int i = 0; i < h; i++)
            residual[i * w + j] = av1_round2(T[i], colShift);
    }
}

/* Public entry: AVX2 batch transform for the common sizes (w,h >= 8,
 * !lossless), scalar twin otherwise. Bit-exact by construction: the
 * vector lanes run the identical per-element integer sequences. */
void av1_inverse_transform(int txSz, int txType, int lossless, int bitdepth,
                           const int32_t *dequant, int32_t *residual) {
#ifdef AV1_PROFILE
    {
        if (!g_itx_hist_reg) {
            g_itx_hist_reg = 1;
            atexit(g_itx_hist_dump);
        }
        g_itx_hist[txSz]++;
    }
#endif
#if defined(__SSE2__) && (defined(__x86_64__) || defined(__i386__))
    if (!lossless) {
        int w = 1 << av1_tx_width_log2[txSz];
        int h = 1 << av1_tx_height_log2[txSz];
        if (w >= 8 && h >= 8 && itx_have_avx2()) {
            av1_inverse_transform_avx2(txSz, txType, bitdepth, dequant,
                                       residual);
            return;
        }
    }
#endif
    av1_inverse_transform_scalar(txSz, txType, lossless, bitdepth, dequant,
                                 residual);
}
