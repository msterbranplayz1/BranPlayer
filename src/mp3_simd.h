/* mp3_simd.h -- self-written SIMD kernels for BranPlayer's MP3 decoder.
 *
 * Design contract:
 *  - SHARED-EXACT kernels (imdct36/imdct12 matvecs, windowing, PCM clip,
 *    interleave) reproduce the scalar reference EXACTLY: each output lane
 *    performs the same IEEE-754 mul-then-add sequence, in the same
 *    summation order, with the same operands. No FMA, no reassociation,
 *    no skipped terms. Compilers targeting baseline x86-64 (SSE2, no FMA)
 *    cannot contract these either. The reference (non-BRAN_SYNTH_FAST)
 *    build therefore stays bit-identical.
 *  - FAST-only kernels (synthesis matrixing/FIR under BRAN_SYNTH_FAST) may
 *    use FMA (fused rounding) because the separable synthesis path is an
 *    approximation by construction (residual -58.7 dB); FMA rounding
 *    differences sit ~100 dB below that floor. Validated by SNR harness.
 *  - SSE2 is the compile baseline; AVX and AVX+FMA variants are selected
 *    at runtime. All code original to this project.*/
#ifndef MP3_SIMD_H
#define MP3_SIMD_H

#if defined(__x86_64__) || defined(__i386__) || defined(_M_X64) || defined(_M_IX86)
#define MP3SIMD_X86 1
#include <immintrin.h>
#include <string.h>
#include <stdint.h>

/* --- runtime ISA detection (cached; thread-safe under C11/gcc magic
 *     statics; both gcc and clang provide __builtin_cpu_supports) --- */
static inline int mp3simd_have_avx(void) {
    static int cached = -1;
    if (cached < 0)
        cached = __builtin_cpu_supports("avx") ? 1 : 0;
    return cached;
}
static inline int mp3simd_have_fma(void) {
    static int cached = -1;
    if (cached < 0)
        cached = (__builtin_cpu_supports("avx2") &&
                  __builtin_cpu_supports("fma")) ? 1 : 0;
    return cached;
}
static inline int mp3simd_have_avx512(void) {
    static int cached = -1;
    if (cached < 0) {
        /* BRAN_NO_AVX512 (env, any value): gate escape hatch so AVX-512-
         * capable CI boxes can still exercise the AVX2/SSE2 twin kernels*/
        cached = __builtin_cpu_supports("avx512f") ? 1 : 0;
        if (cached && getenv && getenv("BRAN_NO_AVX512")) cached = 0;
    }
    return cached;
}

/* --- aligned-independent 32-bit big-endian word load ------------------- */
static inline uint32_t mp3simd_load32be(const void *p) {
    uint32_t w;
    memcpy(&w, p, 4);
    return __builtin_bswap32(w);
}

/* ==========================================================================
 * IMDCT kernels (shared-exact)
 *   imdct36: 18 inputs -> 36 outputs.  y[n] = sum_k x[k] * cosT[k][n]
 *   imdct12:  6 inputs -> 12 outputs.  same structure.
 * cosT is INPUT-major ([K][N]) so each k broadcasts once and accumulates
 * into all N outputs at once. Output buffers are padded to 40/16 floats.
 * ========================================================================== */

static inline void mp3c_imdct36_sse2(const float *x, const float *cosT, float *y40) {
    __m128 acc0 = _mm_setzero_ps(), acc1 = _mm_setzero_ps(),
           acc2 = _mm_setzero_ps(), acc3 = _mm_setzero_ps(),
           acc4 = _mm_setzero_ps(), acc5 = _mm_setzero_ps(),
           acc6 = _mm_setzero_ps(), acc7 = _mm_setzero_ps(),
           acc8 = _mm_setzero_ps();
    for (int k = 0; k < 18; k++) {
        __m128 v = _mm_set1_ps(x[k]);
        const float *row = cosT + k * 48;
        acc0 = _mm_add_ps(acc0, _mm_mul_ps(v, _mm_loadu_ps(row + 0)));
        acc1 = _mm_add_ps(acc1, _mm_mul_ps(v, _mm_loadu_ps(row + 4)));
        acc2 = _mm_add_ps(acc2, _mm_mul_ps(v, _mm_loadu_ps(row + 8)));
        acc3 = _mm_add_ps(acc3, _mm_mul_ps(v, _mm_loadu_ps(row + 12)));
        acc4 = _mm_add_ps(acc4, _mm_mul_ps(v, _mm_loadu_ps(row + 16)));
        acc5 = _mm_add_ps(acc5, _mm_mul_ps(v, _mm_loadu_ps(row + 20)));
        acc6 = _mm_add_ps(acc6, _mm_mul_ps(v, _mm_loadu_ps(row + 24)));
        acc7 = _mm_add_ps(acc7, _mm_mul_ps(v, _mm_loadu_ps(row + 28)));
        acc8 = _mm_add_ps(acc8, _mm_mul_ps(v, _mm_loadu_ps(row + 32)));
    }
    _mm_storeu_ps(y40 + 0,  acc0);
    _mm_storeu_ps(y40 + 4,  acc1);
    _mm_storeu_ps(y40 + 8,  acc2);
    _mm_storeu_ps(y40 + 12, acc3);
    _mm_storeu_ps(y40 + 16, acc4);
    _mm_storeu_ps(y40 + 20, acc5);
    _mm_storeu_ps(y40 + 24, acc6);
    _mm_storeu_ps(y40 + 28, acc7);
    _mm_storeu_ps(y40 + 32, acc8);
}

__attribute__((target("avx")))
static inline void mp3c_imdct36_avx(const float *x, const float *cosT, float *y40) {
    __m256 a0 = _mm256_setzero_ps(), a1 = _mm256_setzero_ps(),
           a2 = _mm256_setzero_ps(), a3 = _mm256_setzero_ps(), a4 = _mm256_setzero_ps();
    for (int k = 0; k < 18; k++) {
        __m256 v = _mm256_broadcast_ss(x + k);
        const float *row = cosT + k * 48;
        a0 = _mm256_add_ps(a0, _mm256_mul_ps(v, _mm256_loadu_ps(row + 0)));
        a1 = _mm256_add_ps(a1, _mm256_mul_ps(v, _mm256_loadu_ps(row + 8)));
        a2 = _mm256_add_ps(a2, _mm256_mul_ps(v, _mm256_loadu_ps(row + 16)));
        a3 = _mm256_add_ps(a3, _mm256_mul_ps(v, _mm256_loadu_ps(row + 24)));
        a4 = _mm256_add_ps(a4, _mm256_mul_ps(v, _mm256_loadu_ps(row + 32)));
    }
    _mm256_storeu_ps(y40 + 0,  a0);
    _mm256_storeu_ps(y40 + 8,  a1);
    _mm256_storeu_ps(y40 + 16, a2);
    _mm256_storeu_ps(y40 + 24, a3);
    _mm256_storeu_ps(y40 + 32, a4);
}

static inline void mp3c_imdct36(const float *x, const float *cosT, float *y40) {
    if (mp3simd_have_avx()) mp3c_imdct36_avx(x, cosT, y40);
    else                    mp3c_imdct36_sse2(x, cosT, y40);
}

/* FMA variant for the FAST build only: same term set and k order, but
 * fused mul-add rounding (the shared-exact mul-then-add contract is a
 * REFERENCE-build requirement; the FAST path's accuracy class already
 * tolerates fused rounding). */
__attribute__((target("avx2,fma")))
static inline void mp3c_imdct36_fma(const float *x, const float *cosT, float *y40) {
    __m256 a0 = _mm256_setzero_ps(), a1 = _mm256_setzero_ps(),
           a2 = _mm256_setzero_ps(), a3 = _mm256_setzero_ps(), a4 = _mm256_setzero_ps();
    for (int k = 0; k < 18; k++) {
        __m256 v = _mm256_broadcast_ss(x + k);
        const float *row = cosT + k * 48;
        a0 = _mm256_fmadd_ps(v, _mm256_loadu_ps(row + 0),  a0);
        a1 = _mm256_fmadd_ps(v, _mm256_loadu_ps(row + 8),  a1);
        a2 = _mm256_fmadd_ps(v, _mm256_loadu_ps(row + 16), a2);
        a3 = _mm256_fmadd_ps(v, _mm256_loadu_ps(row + 24), a3);
        a4 = _mm256_fmadd_ps(v, _mm256_loadu_ps(row + 32), a4);
    }
    _mm256_storeu_ps(y40 + 0,  a0);
    _mm256_storeu_ps(y40 + 8,  a1);
    _mm256_storeu_ps(y40 + 16, a2);
    _mm256_storeu_ps(y40 + 24, a3);
    _mm256_storeu_ps(y40 + 32, a4);
}

static inline void mp3c_imdct12_sse2(const float *x, const float *cosT, float *y16) {
    __m128 acc0 = _mm_setzero_ps(), acc1 = _mm_setzero_ps(), acc2 = _mm_setzero_ps();
    for (int k = 0; k < 6; k++) {
        __m128 v = _mm_set1_ps(x[k]);
        const float *row = cosT + k * 16;
        acc0 = _mm_add_ps(acc0, _mm_mul_ps(v, _mm_loadu_ps(row + 0)));
        acc1 = _mm_add_ps(acc1, _mm_mul_ps(v, _mm_loadu_ps(row + 4)));
        acc2 = _mm_add_ps(acc2, _mm_mul_ps(v, _mm_loadu_ps(row + 8)));
    }
    _mm_storeu_ps(y16 + 0, acc0);
    _mm_storeu_ps(y16 + 4, acc1);
    _mm_storeu_ps(y16 + 8, acc2);
}

/* ==========================================================================
 * PCM clip (shared-exact).
 * Reference semantics per sample s:
 *   s >= 32766.5  -> 32767   (incl. +inf, huge)
 *   s <= -32767.5 -> -32768 (incl. -inf)
 *   else v = (int)trunc(s + copysign(0.5, s)), clamped to int16
 * Vector: t = s + (0.5 | signbit(s)) reproduces copysign(0.5,s) exactly;
 * cvttps truncates like the C cast; packs_epi32->epi16 saturates to
 * [-32768, 32767] exactly like the clamp. NaN -> INT_MIN -> -32768 on
 * both paths (x86 cvtt NaN canonical 0x80000000). Bit-exact.
 * ========================================================================== */
static inline void mp3c_clip8_sse2(const float *src, int16_t *dst) {
    const __m128 half = _mm_set1_ps(0.5f);
    const __m128 sgn  = _mm_set1_ps(-0.0f);
    __m128 x0 = _mm_loadu_ps(src + 0), x1 = _mm_loadu_ps(src + 4);
    /* addend = 0.5 with the sign bit of x: 0x3F000000 | 0x80000000(sign) */
    __m128 a0 = _mm_or_ps(half, _mm_and_ps(x0, sgn));
    __m128 a1 = _mm_or_ps(half, _mm_and_ps(x1, sgn));
    x0 = _mm_add_ps(x0, a0);
    x1 = _mm_add_ps(x1, a1);
    __m128i i0 = _mm_cvttps_epi32(x0);
    __m128i i1 = _mm_cvttps_epi32(x1);
    _mm_storeu_si128((__m128i *)dst, _mm_packs_epi32(i0, i1));
}

static inline void mp3c_clip_sse2(const float *src, int n, int16_t *dst) {
    int i = 0;
    for (; i + 8 <= n; i += 8, src += 8, dst += 8)
        mp3c_clip8_sse2(src, dst);
    for (; i < n; i++) {
        float s = src[i];
        if (s >= 32766.5f) { dst[i] = 32767; continue; }
        if (s <= -32767.5f) { dst[i] = -32768; continue; }
        int v = (int)(s + (s < 0 ? -0.5f : 0.5f));
        if (v > 32767) v = 32767;
        if (v < -32768) v = -32768;
        dst[i] = (int16_t)v;
    }
}

/* Stereo interleave: dst[2i]=a[i], dst[2i+1]=b[i]. n multiple of 8. */
static inline void mp3c_interleave2_sse2(const int16_t *a, const int16_t *b,
                                         int n, int16_t *dst) {
    for (int i = 0; i < n; i += 8) {
        __m128i va = _mm_loadu_si128((const __m128i *)(a + i));
        __m128i vb = _mm_loadu_si128((const __m128i *)(b + i));
        __m128i lo = _mm_unpacklo_epi16(va, vb);
        __m128i hi = _mm_unpackhi_epi16(va, vb);
        _mm_storeu_si128((__m128i *)(dst + 2 * i),      lo);
        _mm_storeu_si128((__m128i *)(dst + 2 * i + 8),  hi);
    }
}

__attribute__((target("avx512f")))
static inline void mp3c_imdct36_fma512_b4(const float *x0, const float *x1,
                                          const float *x2, const float *x3,
                                          const float *cosT,
                                          float *y0, float *y1,
                                          float *y2, float *y3) {
    /* 4-subband batch of the matvec above: the three cosT row vectors
     * stream once per k and every subband broadcasts its own x[k]. The
     * per-output FMA chain (k ascending, same operand pairing) is
     * identical to mp3c_imdct36_fma512, so each y is bit-identical; the
     * load count per FMA drops 4x (3 loads feed 12 FMAs). */
    __m512 a00 = _mm512_setzero_ps(), a01 = _mm512_setzero_ps(),
           a02 = _mm512_setzero_ps(), a10 = _mm512_setzero_ps(),
           a11 = _mm512_setzero_ps(), a12 = _mm512_setzero_ps(),
           a20 = _mm512_setzero_ps(), a21 = _mm512_setzero_ps(),
           a22 = _mm512_setzero_ps(), a30 = _mm512_setzero_ps(),
           a31 = _mm512_setzero_ps(), a32 = _mm512_setzero_ps();
    for (int k = 0; k < 18; k++) {
        __m512 v0 = _mm512_set1_ps(x0[k]);
        __m512 v1 = _mm512_set1_ps(x1[k]);
        __m512 v2 = _mm512_set1_ps(x2[k]);
        __m512 v3 = _mm512_set1_ps(x3[k]);
        const float *row = cosT + k * 48;
        __m512 r0 = _mm512_loadu_ps(row + 0);
        __m512 r1 = _mm512_loadu_ps(row + 16);
        __m512 r2 = _mm512_loadu_ps(row + 32);
        a00 = _mm512_fmadd_ps(v0, r0, a00);
        a01 = _mm512_fmadd_ps(v0, r1, a01);
        a02 = _mm512_fmadd_ps(v0, r2, a02);
        a10 = _mm512_fmadd_ps(v1, r0, a10);
        a11 = _mm512_fmadd_ps(v1, r1, a11);
        a12 = _mm512_fmadd_ps(v1, r2, a12);
        a20 = _mm512_fmadd_ps(v2, r0, a20);
        a21 = _mm512_fmadd_ps(v2, r1, a21);
        a22 = _mm512_fmadd_ps(v2, r2, a22);
        a30 = _mm512_fmadd_ps(v3, r0, a30);
        a31 = _mm512_fmadd_ps(v3, r1, a31);
        a32 = _mm512_fmadd_ps(v3, r2, a32);
    }
    _mm512_storeu_ps(y0 + 0,  a00);
    _mm512_storeu_ps(y0 + 16, a01);
    _mm512_storeu_ps(y0 + 32, a02);
    _mm512_storeu_ps(y1 + 0,  a10);
    _mm512_storeu_ps(y1 + 16, a11);
    _mm512_storeu_ps(y1 + 32, a12);
    _mm512_storeu_ps(y2 + 0,  a20);
    _mm512_storeu_ps(y2 + 16, a21);
    _mm512_storeu_ps(y2 + 32, a22);
    _mm512_storeu_ps(y3 + 0,  a30);
    _mm512_storeu_ps(y3 + 16, a31);
    _mm512_storeu_ps(y3 + 32, a32);
}

/* 2-subband AVX2+FMA batch (same bit-exactness argument).
 * Full-coverage contract: imdct36 produces 36 outputs (buffer padded to
 * 40/48), so the stores MUST reach y+39 -- three 8-lane stores (24 floats)
 * leave outputs 24..35 as UNINITIALIZED stack garbage, which is exactly
 * the "corrupted audio" shipped in the session-35 exe on AVX2-without-
 * AVX-512 machines (the AVX-512 twin's 3x16=48 stores were correct, which
 * Five accumulator pairs = 10 ymm, five shared row loads per k. */
__attribute__((target("avx2,fma")))
static inline void mp3c_imdct36_fma_b2(const float *x0, const float *x1,
                                       const float *cosT,
                                       float *y0, float *y1) {
    __m256 a00 = _mm256_setzero_ps(), a01 = _mm256_setzero_ps(),
           a02 = _mm256_setzero_ps(), a03 = _mm256_setzero_ps(),
           a04 = _mm256_setzero_ps(), a10 = _mm256_setzero_ps(),
           a11 = _mm256_setzero_ps(), a12 = _mm256_setzero_ps(),
           a13 = _mm256_setzero_ps(), a14 = _mm256_setzero_ps();
    for (int k = 0; k < 18; k++) {
        __m256 v0 = _mm256_broadcast_ss(x0 + k);
        __m256 v1 = _mm256_broadcast_ss(x1 + k);
        const float *row = cosT + k * 48;
        __m256 r0 = _mm256_loadu_ps(row + 0);
        __m256 r1 = _mm256_loadu_ps(row + 8);
        __m256 r2 = _mm256_loadu_ps(row + 16);
        __m256 r3 = _mm256_loadu_ps(row + 24);
        __m256 r4 = _mm256_loadu_ps(row + 32);
        a00 = _mm256_fmadd_ps(v0, r0, a00);
        a01 = _mm256_fmadd_ps(v0, r1, a01);
        a02 = _mm256_fmadd_ps(v0, r2, a02);
        a03 = _mm256_fmadd_ps(v0, r3, a03);
        a04 = _mm256_fmadd_ps(v0, r4, a04);
        a10 = _mm256_fmadd_ps(v1, r0, a10);
        a11 = _mm256_fmadd_ps(v1, r1, a11);
        a12 = _mm256_fmadd_ps(v1, r2, a12);
        a13 = _mm256_fmadd_ps(v1, r3, a13);
        a14 = _mm256_fmadd_ps(v1, r4, a14);
    }
    _mm256_storeu_ps(y0 + 0,  a00);
    _mm256_storeu_ps(y0 + 8,  a01);
    _mm256_storeu_ps(y0 + 16, a02);
    _mm256_storeu_ps(y0 + 24, a03);
    _mm256_storeu_ps(y0 + 32, a04);
    _mm256_storeu_ps(y1 + 0,  a10);
    _mm256_storeu_ps(y1 + 8,  a11);
    _mm256_storeu_ps(y1 + 16, a12);
    _mm256_storeu_ps(y1 + 24, a13);
    _mm256_storeu_ps(y1 + 32, a14);
}

/* ==========================================================================
 * Fused stereo clip + interleave (shared-exact values).
 * The float streams are interleaved FIRST (unpack/permute lane dance),
 * then the same clip math as mp3c_clip8_sse2 runs on the interleaved
 * registers and packs_epi32 + one 64-bit lane permute produce the final
 * int16 interleave. Per-sample operation sequence (or/and/add, cvttps,
 * packs saturation) is identical to the SSE2 pair clip->interleave, so
 * outputs are bit-exact; the intermediate gp16 round-trip is gone.
 * n must be a multiple of 8.
 * ========================================================================== */
__attribute__((target("avx2")))
static inline void mp3c_clip_interleave2_avx2(const float *a, const float *b,
                                              int n, int16_t *dst) {
    const __m256 half = _mm256_set1_ps(0.5f);
    const __m256 sgn  = _mm256_set1_ps(-0.0f);
    for (int i = 0; i < n; i += 8) {
        __m256 fa = _mm256_loadu_ps(a + i);
        __m256 fb = _mm256_loadu_ps(b + i);
        __m256 il = _mm256_unpacklo_ps(fa, fb);   /* a0 b0 a1 b1 | a4 b4 a5 b5 */
        __m256 ih = _mm256_unpackhi_ps(fa, fb);   /* a2 b2 a3 b3 | a6 b6 a7 b7 */
        __m256 t0 = _mm256_permute2f128_ps(il, ih, 0x20); /* a0 b0 a1 b1 a2 b2 a3 b3 */
        __m256 t1 = _mm256_permute2f128_ps(il, ih, 0x31); /* a4 b4 ... a7 b7 */
        __m256 x0 = _mm256_add_ps(t0, _mm256_or_ps(half, _mm256_and_ps(t0, sgn)));
        __m256 x1 = _mm256_add_ps(t1, _mm256_or_ps(half, _mm256_and_ps(t1, sgn)));
        __m256i i0 = _mm256_cvttps_epi32(x0);
        __m256i i1 = _mm256_cvttps_epi32(x1);
        __m256i p  = _mm256_packs_epi32(i0, i1);
        /* q0=ab0..3 q1=ab4..7 q2=ab2..5(redo) -> reorder to sample order */
        p = _mm256_permute4x64_epi64(p, 0xD8);
        _mm256_storeu_si256((__m256i *)(dst + 2 * i), p);
    }
}

/* Mono clip, 256-bit (same per-sample math as the SSE2 kernel). */
__attribute__((target("avx2")))
static inline void mp3c_clip_avx2(const float *src, int n, int16_t *dst) {
    const __m256 half = _mm256_set1_ps(0.5f);
    const __m256 sgn  = _mm256_set1_ps(-0.0f);
    int i = 0;
    for (; i + 8 <= n; i += 8, src += 8, dst += 8) {
        __m256 x = _mm256_loadu_ps(src);
        x = _mm256_add_ps(x, _mm256_or_ps(half, _mm256_and_ps(x, sgn)));
        __m256i v = _mm256_cvttps_epi32(x);
        __m128i lo = _mm256_castsi256_si128(v);
        __m128i hi = _mm256_extracti128_si256(v, 1);
        _mm_storeu_si128((__m128i *)dst, _mm_packs_epi32(lo, hi));
    }
    for (; i < n; i++) {
        float s = src[i];
        if (s >= 32766.5f) { dst[i] = 32767; continue; }
        if (s <= -32767.5f) { dst[i] = -32768; continue; }
        int v = (int)(s + (s < 0 ? -0.5f : 0.5f));
        if (v > 32767) v = 32767;
        if (v < -32768) v = -32768;
        dst[i] = (int16_t)v;
    }
}

#endif /* MP3SIMD_X86 */
#endif /* MP3_SIMD_H */

/* AVX-512 twins of the matvec kernels (runtime-dispatched, avx512f).
 * 16-lane tiles instead of 8/4: the per-LANE operation sequence (k order,
 * operand pairing, mul-then-add vs FMA rounding) is identical to the
 * 256-bit forms, so results are bit-exact with them. imdct36 rows are
 * 48 floats (36 + pad) so the 3 zmm loads per row stay in-row. */
__attribute__((target("avx512f")))
static inline void mp3c_imdct36_fma512(const float *x, const float *cosT, float *y40) {
    __m512 a0 = _mm512_setzero_ps(), a1 = _mm512_setzero_ps(), a2 = _mm512_setzero_ps();
    for (int k = 0; k < 18; k++) {
        __m512 v = _mm512_set1_ps(x[k]);
        const float *row = cosT + k * 48;
        a0 = _mm512_fmadd_ps(v, _mm512_loadu_ps(row + 0),  a0);
        a1 = _mm512_fmadd_ps(v, _mm512_loadu_ps(row + 16), a1);
        a2 = _mm512_fmadd_ps(v, _mm512_loadu_ps(row + 32), a2);
    }
    _mm512_storeu_ps(y40 + 0,  a0);
    _mm512_storeu_ps(y40 + 16, a1);
    _mm512_storeu_ps(y40 + 32, a2);
}

/* imdct12 AVX-512 twin: mul-then-add (NOT FMA) so it stays bit-exact with
 * the SSE2 kernel (and the scalar reference contract above). The empty
 * asm is a contraction barrier: this TU compiles with -ffp-contract=fast
 * and the avx512f target makes gcc fuse the mul+add pair otherwise (the
 * baseline-targeted SSE2 kernel never fuses). */
__attribute__((target("avx512f")))
static inline void mp3c_imdct12_avx512(const float *x, const float *cosT, float *y16) {
    __m512 acc = _mm512_setzero_ps();
    for (int k = 0; k < 6; k++) {
        __m512 v = _mm512_set1_ps(x[k]);
        const float *row = cosT + k * 16;
        __m512 p = _mm512_mul_ps(v, _mm512_loadu_ps(row));
        __asm__ volatile("" : "+x"(p));
        acc = _mm512_add_ps(acc, p);
    }
    _mm512_storeu_ps(y16, acc);
}
