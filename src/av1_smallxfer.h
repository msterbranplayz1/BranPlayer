/* av1_smallxfer.h -- inline small-span fill/copy helpers.
 *
 * The heavy-frame war sampler put ~3% of heavy-frame CPU inside
 * libc: the decode path issued ~24M small memset/memcpy CALLS per
 * 300 LC frames (LD_PRELOAD interposer), nearly all 3..230 bytes
 * where PLT + glibc size dispatch + ERMS prologue costs 5-10x the
 * byte work. Two war lessons baked into this design:
 *
 *  1. GCC 14 -O3 idiom recognition defeats "clever" fill ladders:
 *     it lowers _mm_storeu_si128 loops AND branchy 8/4/2/1 tails
 *     back into variable-size libc memset calls (it silently did
 * the same to the old fill_bytes -- 4.1M calls, the #1
 *     site). What it CANNOT touch: a switch on the exact size whose
 *     cases are constant-size memcpy stores (each case is a fixed
 *     unrolled store sequence; there is no variable-length run for
 *     any pass to match). sx_fill is built that way; the honest
 *     libc memset default stays for rare big/odd spans, where the
 *     call cost is amortized.
 *  2. Copy loops of loadu+storeu vector pairs are NOT idiom-matched
 *     (verified empirically: all converted memcpy sites vanished
 *     from the interposer trace), so sx_copy keeps the loop+ladder
 *     shape.
 *
 * sx_fill covers every hot span: mi/tx context rows 1..32, itx dead
 * rows 16/32/64/128. sx_copy covers any n (loop handles multiples of
 * 16, ladder the tail). Byte-for-byte identical to the libc calls
 * they replace: bit-exact by construction.
 *
 * SSE2 only (x86-64 baseline: the Windows ship build has no -march
 * and the Linux A/B builds are plain -O3). In target("avx2")
 * functions the same intrinsics compile to VEX forms.*/
#ifndef AV1_SMALLXFER_H
#define AV1_SMALLXFER_H

#include <stdint.h>
#include <string.h>
#include <emmintrin.h>
#if defined(__x86_64__) || defined(_M_X64)
#include <immintrin.h>

/* AVX2 wide-span fill kernel. Out-of-line target("avx2")
 * function, the same shape as blend_mask_sh10_avx2 / mfp_walk_avx2
 * (the house pattern: GCC will not always_inline a target function
 * into a plain caller, and the ~6-cycle call is amortized by the
 * span -- sx_fill_x's callers are 256B..7.7KB: itx dead batches,
 * grid-reset row strips, the constant 32 diff-mask fills). Same
 * barrier discipline as the SSE2 SXQ128 ladder (no mergeable store
 * run, no variable-length run for an idiom pass to match): 32B
 * stores, barrier every 128B. Stores only -- same bytes over the
 * same span, bit-exact by construction. BRAN_NO_SXAVX2=1 is the
 * A/B twin. */
static int sx_avx2_ok(void) {
    static int cached = -1;
    if (cached < 0) {
        const char *e = getenv("BRAN_NO_SXAVX2");
        cached = (e && *e && strcmp(e, "0"))
                     ? 0
                     : (__builtin_cpu_supports("avx2") ? 1 : 0);
    }
    return cached;
}

/* forward decl -- sx_fill's default routes odd 17..127
 * byte spans here (the any128 bit-ladder, defined below) instead of
 * libc memset (mi-grid border strips / subsampled context runs were
 * millions of libc calls per 4K frame). */
static inline __attribute__((always_inline)) void
sx_fill_any128(void *dst, uint32_t v, int n);

static __attribute__((target("avx2"))) void
sx_fill_x_avx2(void *dst, uint32_t v, size_t n);
static __attribute__((target("avx2"))) void
sx_fill_x_avx2(void *dst, uint32_t v, size_t n) {
    uint8_t *p = (uint8_t *)dst;
    const __m256i vv = _mm256_set1_epi8((int8_t)(uint8_t)v);
#define SXQA(o) do { \
    _mm256_storeu_si256((__m256i *)(p + (o)),      vv); \
    _mm256_storeu_si256((__m256i *)(p + (o) + 32), vv); \
    _mm256_storeu_si256((__m256i *)(p + (o) + 64), vv); \
    _mm256_storeu_si256((__m256i *)(p + (o) + 96), vv); \
} while (0)
#define SXQA_B(o) do { SXQA(o); __asm__ volatile("" ::: "memory"); } while (0)
    while ((long)n >= 1024) {
        SXQA_B(0); SXQA_B(128); SXQA_B(256); SXQA_B(384);
        SXQA_B(512); SXQA_B(640); SXQA_B(768); SXQA_B(896);
        p += 1024; n -= 1024;
    }
    if (n & 512)  { SXQA_B(0); SXQA_B(128); SXQA_B(256); SXQA_B(384);
                    p += 512; }
    if (n & 256)  { SXQA_B(0); SXQA_B(128); p += 256; }
    if (n & 128)  { SXQA(0);   p += 128; }
    if (n & 127)  sx_fill_any128(p, v, (int)(n & 127));
#undef SXQA_B
#undef SXQA
}
#endif

/* fill n bytes with the byte value v (v <= 0xFF) */
static inline __attribute__((always_inline)) void sx_fill(void *dst,
                                                          uint32_t v,
                                                          int n) {
    uint8_t *p = (uint8_t *)dst;
    const uint64_t w8 = (uint64_t)0x0101010101010101ULL * v;
    const uint32_t w4 = (uint32_t)0x01010101u * v;
    const uint16_t w2 = (uint16_t)(0x0101u * (uint16_t)v);
    const uint8_t b = (uint8_t)v;
    switch (n) {
    case 128:
        memcpy(p,       &w8, 8); memcpy(p + 8,   &w8, 8);
        memcpy(p + 16,  &w8, 8); memcpy(p + 24,  &w8, 8);
        memcpy(p + 32,  &w8, 8); memcpy(p + 40,  &w8, 8);
        memcpy(p + 48,  &w8, 8); memcpy(p + 56,  &w8, 8);
        memcpy(p + 64,  &w8, 8); memcpy(p + 72,  &w8, 8);
        memcpy(p + 80,  &w8, 8); memcpy(p + 88,  &w8, 8);
        memcpy(p + 96,  &w8, 8); memcpy(p + 104, &w8, 8);
        memcpy(p + 112, &w8, 8); memcpy(p + 120, &w8, 8);
        return;
    case 64:
        memcpy(p,      &w8, 8); memcpy(p + 8,  &w8, 8);
        memcpy(p + 16, &w8, 8); memcpy(p + 24, &w8, 8);
        memcpy(p + 32, &w8, 8); memcpy(p + 40, &w8, 8);
        memcpy(p + 48, &w8, 8); memcpy(p + 56, &w8, 8);
        return;
    case 32:
        memcpy(p,      &w8, 8); memcpy(p + 8,  &w8, 8);
        memcpy(p + 16, &w8, 8); memcpy(p + 24, &w8, 8);
        return;
    case 16:
        memcpy(p,     &w8, 8); memcpy(p + 8, &w8, 8);
        return;
    case 15: memcpy(p, &w8, 8); memcpy(p + 8, &w4, 4);
             memcpy(p + 12, &w2, 2); p[14] = b; return;
    case 14: memcpy(p, &w8, 8); memcpy(p + 8, &w4, 4);
             memcpy(p + 12, &w2, 2); return;
    case 13: memcpy(p, &w8, 8); memcpy(p + 8, &w4, 4); p[12] = b; return;
    case 12: memcpy(p, &w8, 8); memcpy(p + 8, &w4, 4); return;
    case 11: memcpy(p, &w8, 8); memcpy(p + 8, &w2, 2); p[10] = b; return;
    case 10: memcpy(p, &w8, 8); memcpy(p + 8, &w2, 2); return;
    case 9:  memcpy(p, &w8, 8); p[8] = b; return;
    case 8:  memcpy(p, &w8, 8); return;
    case 7:  memcpy(p, &w4, 4); memcpy(p + 4, &w2, 2); p[6] = b; return;
    case 6:  memcpy(p, &w4, 4); memcpy(p + 4, &w2, 2); return;
    case 5:  memcpy(p, &w4, 4); p[4] = b; return;
    case 4:  memcpy(p, &w4, 4); return;
    case 3:  memcpy(p, &w2, 2); p[2] = b; return;
    case 2:  memcpy(p, &w2, 2); return;
    case 1:  p[0] = b; return;
    default:
        if (n <= 0) return;
        /* libc cut: odd sizes 17..127 -> any128 ladder
         * (idiom-opaque); libc stays only for rare big/odd spans. */
        if (n < 128) { sx_fill_any128(p, v, n); return; }
        memset(p, (int)b, (size_t)n);
        return;
    }
}

/* dense fill of n u64 cells with a 64-bit pattern (the mvs
 * two-list record). Same cells, same bytes as the per-cell 8-byte
 * memcpy loop it replaces -- the stores are non-overlapping and
 * every cell receives the identical pattern, so widening the store
 * width cannot change the final memory state. SSE2 only (baseline
 * contract of this header). */
static inline __attribute__((always_inline)) void
sx_fill64(void *dst, uint64_t v, int n) {
    uint64_t *p = (uint64_t *)dst;
    if (n >= 8) {
        const __m128i vv = _mm_set_epi64x((long long)v, (long long)v);
        do {
            _mm_storeu_si128((__m128i *)p, vv);
            _mm_storeu_si128((__m128i *)(p + 2), vv);
            _mm_storeu_si128((__m128i *)(p + 4), vv);
            _mm_storeu_si128((__m128i *)(p + 6), vv);
            p += 8; n -= 8;
        } while (n >= 8);
    }
    if (n & 4) {
        const __m128i vv = _mm_set_epi64x((long long)v, (long long)v);
        _mm_storeu_si128((__m128i *)p, vv);
        _mm_storeu_si128((__m128i *)(p + 2), vv);
        p += 4;
    }
    if (n & 2) {
        const __m128i vv = _mm_set_epi64x((long long)v, (long long)v);
        _mm_storeu_si128((__m128i *)p, vv);
        p += 2;
    }
    if (n & 1) memcpy(p, &v, 8);
}

/* sparse 4-byte record fill -- write v into the LOW dword of
 * each 8-byte cell, preserving the high dword (stale bytes). The
 * per-cell scalar loop stored 4 bytes and never touched the high
 * dword; this load-blend-store round-trips the stale dwords
 * unchanged and writes the broadcast record dwords, so the final
 * memory state is identical. SSE2 only. */
static inline __attribute__((always_inline)) void
sx_fill32_sparse(void *dst, uint32_t v, int n) {
    uint64_t *p = (uint64_t *)dst;
    const __m128i vv = _mm_set1_epi32((int)v);
    const __m128i keep = _mm_set_epi32(-1, 0, -1, 0); /* high dwords */
    while (n >= 2) {
        __m128i x = _mm_loadu_si128((const __m128i *)p);
        x = _mm_or_si128(_mm_and_si128(x, keep),
                         _mm_andnot_si128(keep, vv));
        _mm_storeu_si128((__m128i *)p, x);
        p += 2; n -= 2;
    }
    if (n) {
        uint64_t x;
        memcpy(&x, p, 8);
        x = (x & 0xFFFFFFFF00000000ULL) | v;
        memcpy(p, &x, 8);
    }
}

/* fill n uint16 cells with the 16-bit pattern v */
static inline __attribute__((always_inline)) void sx_fill16(void *dst,
                                                            uint32_t v,
                                                            int n) {
    uint8_t *p = (uint8_t *)dst;
    const __m128i vv = _mm_set1_epi16((short)(int16_t)v);
    /* libc cut: the old do-while (one constant 16B store per
     * 8 cells per iteration -- a single-store-per-iteration loop)
     * was loop-idiom-lowered by clang into libc memset calls: the
     * mi-grid refframes/interp_filters row fills at n in {16,32}
     * cells emitted millions of 32/64B libc calls per 4K frame. The
     * bit-ladder below has no variable-length run for any idiom
     * pass to match. Callers guarantee n <= 64 cells (block mi
     * extents and the sx_fill16x row widths). Same cells, same
     * values -- bit-exact by construction. */
    if (n & 64) {   /* 64 cells = 128B = 8 stores */
        _mm_storeu_si128((__m128i *)(p),      vv);
        _mm_storeu_si128((__m128i *)(p + 16), vv);
        _mm_storeu_si128((__m128i *)(p + 32), vv);
        _mm_storeu_si128((__m128i *)(p + 48), vv);
        _mm_storeu_si128((__m128i *)(p + 64), vv);
        _mm_storeu_si128((__m128i *)(p + 80), vv);
        _mm_storeu_si128((__m128i *)(p + 96), vv);
        _mm_storeu_si128((__m128i *)(p + 112), vv);
        p += 128;
    }
    if (n & 32) {   /* 32 cells = 64B = 4 stores */
        _mm_storeu_si128((__m128i *)(p),      vv);
        _mm_storeu_si128((__m128i *)(p + 16), vv);
        _mm_storeu_si128((__m128i *)(p + 32), vv);
        _mm_storeu_si128((__m128i *)(p + 48), vv);
        p += 64;
    }
    if (n & 16) {   /* 16 cells = 32B = 2 stores */
        _mm_storeu_si128((__m128i *)(p),      vv);
        _mm_storeu_si128((__m128i *)(p + 16), vv);
        p += 32;
    }
    if (n & 8) {    /* 8 cells = 16B = 1 store */
        _mm_storeu_si128((__m128i *)p, vv);
        p += 16;
    }
    /* remaining 0..7 cells decompose 4+2+1: 4 cells = 8 bytes,
     * 2 cells = 4 bytes, 1 cell = 2 bytes. */
    if (n & 4) {
        uint64_t w = (uint64_t)0x0001000100010001ULL * v;
        memcpy(p, &w, 8); p += 8;
    }
    if (n & 2) {
        uint32_t w = (uint32_t)0x00010001u * v;
        memcpy(p, &w, 4); p += 4;
    }
    if (n & 1) {
        uint16_t w = (uint16_t)v;
        memcpy(p, &w, 2);
    }
}

/* copy n bytes, any n >= 0, no alignment requirements */
static inline __attribute__((always_inline)) void sx_copy(void *dst,
                                                          const void *src,
                                                          int n) {
    uint8_t *d = (uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    if (n >= 16) {
        do {
            _mm_storeu_si128((__m128i *)d,
                             _mm_loadu_si128((const __m128i *)s));
            d += 16; s += 16; n -= 16;
        } while (n >= 16);
    }
    if (n & 8) { uint64_t w; memcpy(&w, s, 8); memcpy(d, &w, 8); d += 8; s += 8; }
    if (n & 4) { uint32_t w; memcpy(&w, s, 4); memcpy(d, &w, 4); d += 4; s += 4; }
    if (n & 2) { uint16_t w; memcpy(&w, s, 2); memcpy(d, &w, 2); d += 2; s += 2; }
    if (n & 1) d[0] = s[0];
}


/* round 2: the 4K census found the hot libc-call traffic ABOVE
 * sx_fill's 128-byte switch (itx dead batches 256..2048B, grid-reset
 * border strips, tile entropy-context rows) -- but round 1's
 * variable-length intrinsic loops (sx_fill_n do-while, sx_copy /
 * sx_fill16 loops in new contexts) were EATEN by GCC 14 -O3
 * loop-distribute-patterns and re-emitted as libc calls. The only
 * shape that has survived every compiler and context since is
 * the exact-size switch whose cases are constant-offset stores:
 * there is no variable-length run for any pass to match. All three
 * helpers below are that shape; odd/large sizes fall to the honest
 * libc default where the call is amortized. SSE2 throughout
 * (VEX-encoded inside target("avx2") functions). */
/* arbitrary n in 0..128: straight-line bit decomposition. Every
 * branch is constant-offset stores -- there is no loop, and (unlike
 * the fill_bytes the idiom pass ate in) no branchy tail
 * attached to a loop. Same shape as sx_fill16's surviving tail. */
static inline __attribute__((always_inline)) void
sx_fill_any128(void *dst, uint32_t v, int n) {
    uint8_t *p = (uint8_t *)dst;
    const __m128i vv = _mm_set1_epi8((int8_t)(uint8_t)v);
    if (n & 128) {   /* n == 128 exactly (caller guarantees n <= 128;
                      * bit 7 is outside the 64/32/16/.. ladder) */
        _mm_storeu_si128((__m128i *)(p),      vv);
        _mm_storeu_si128((__m128i *)(p + 16), vv);
        _mm_storeu_si128((__m128i *)(p + 32), vv);
        _mm_storeu_si128((__m128i *)(p + 48), vv);
        _mm_storeu_si128((__m128i *)(p + 64), vv);
        _mm_storeu_si128((__m128i *)(p + 80), vv);
        _mm_storeu_si128((__m128i *)(p + 96), vv);
        _mm_storeu_si128((__m128i *)(p + 112), vv);
        return;
    }
    if (n & 64) {
        _mm_storeu_si128((__m128i *)(p),      vv);
        _mm_storeu_si128((__m128i *)(p + 16), vv);
        _mm_storeu_si128((__m128i *)(p + 32), vv);
        _mm_storeu_si128((__m128i *)(p + 48), vv);
        p += 64;
    }
    if (n & 32) {
        _mm_storeu_si128((__m128i *)(p),      vv);
        _mm_storeu_si128((__m128i *)(p + 16), vv);
        p += 32;
    }
    if (n & 16) { _mm_storeu_si128((__m128i *)p, vv); p += 16; }
    if (n & 8) {
        uint64_t w8 = (uint64_t)0x0101010101010101ULL * v;
        memcpy(p, &w8, 8); p += 8;
    }
    if (n & 4) {
        uint32_t w4 = (uint32_t)0x01010101u * v;
        memcpy(p, &w4, 4); p += 4;
    }
    if (n & 2) {
        uint16_t w2 = (uint16_t)(0x0101u * (uint16_t)v);
        memcpy(p, &w2, 2); p += 2;
    }
    if (n & 1) p[0] = (uint8_t)v;
}

static inline void sx_fill_x(void *dst, uint32_t v, size_t n) {
    uint8_t *p = (uint8_t *)dst;
    if (n <= 128) { sx_fill_any128(p, v, (int)n); return; }
#if defined(__x86_64__) || defined(_M_X64)
    if (n > 128 && sx_avx2_ok()) { sx_fill_x_avx2(p, v, n); return; }
#endif
    const __m128i vv = _mm_set1_epi8((int8_t)(uint8_t)v);
    /* libc cut, round 4: clang's x86 DAG merges runs of ~32+
     * consecutive same-value splat stores into a libc memset call (it
     * silently ate SXFA32/64/128 AND the first ladder's 512/1024-bit
     * blocks -- the 512..2048B itx dead-batch fills stayed libc
     * calls). SXQ128 chunks the stores into 8-store (128B) groups
     * separated by an empty compiler memory barrier: no mergeable
     * run can form, the stores stay inline. Same bytes over the same
     * span -- bit-exact by construction.
 * / RE-LAND: the barrier was proven NOT the UB cause
 * (removing it did not stop the crashes; the foundry
     * life lock is the actual fix) and the barrier-less patch state
     * left 3.06M memset calls/200 4K frames at this single site
     * (ms_site census 0x14004EA3E = call sx_fill_x, 208ms TSC).
     * Barrier re-armed below: validated 2.1M -> 1.1K calls. */
#define SXQ128(o) do { \
    _mm_storeu_si128((__m128i *)(p + (o) + 0),   vv); \
    _mm_storeu_si128((__m128i *)(p + (o) + 16),  vv); \
    _mm_storeu_si128((__m128i *)(p + (o) + 32),  vv); \
    _mm_storeu_si128((__m128i *)(p + (o) + 48),  vv); \
    __asm__ volatile("" ::: "memory"); \
    _mm_storeu_si128((__m128i *)(p + (o) + 64),  vv); \
    _mm_storeu_si128((__m128i *)(p + (o) + 80),  vv); \
    _mm_storeu_si128((__m128i *)(p + (o) + 96),  vv); \
    _mm_storeu_si128((__m128i *)(p + (o) + 112), vv); \
    __asm__ volatile("" ::: "memory"); \
} while (0)
    switch (n) {
    case 256:  SXQ128(0);   SXQ128(128);  return;   /*  256B */
    case 512:  SXQ128(0);   SXQ128(128);  SXQ128(256);  SXQ128(384);  return;
    case 1024: SXQ128(0);   SXQ128(128);  SXQ128(256);  SXQ128(384);
               SXQ128(512); SXQ128(640);  SXQ128(768);  SXQ128(896);
               return;
    case 2048: SXQ128(0);   SXQ128(128);  SXQ128(256);  SXQ128(384);
               SXQ128(512); SXQ128(640);  SXQ128(768);  SXQ128(896);
               SXQ128(1024); SXQ128(1152); SXQ128(1280); SXQ128(1408);
               SXQ128(1536); SXQ128(1664); SXQ128(1792); SXQ128(1920);
               return;
    default:
        if (n <= 256) {
            sx_fill_any128(p, v, 128);
            sx_fill_any128(p + 128, v, (int)n - 128);
            return;
        }
        if (n <= 2048) {
            /* bit-ladder for the 257..2047 non-power spans (itx dead
             * batches, partial coefficient rows) -- barrier-chunked
             * blocks, idiom- and merge-opaque. */
            if (n & 1024) {
                SXQ128(0);    SXQ128(128);  SXQ128(256);  SXQ128(384);
                SXQ128(512);  SXQ128(640);  SXQ128(768);  SXQ128(896);
                p += 1024;
            }
            if (n & 512) {
                SXQ128(0);    SXQ128(128);  SXQ128(256);  SXQ128(384);
                p += 512;
            }
            if (n & 256) {
                SXQ128(0);    SXQ128(128);
                p += 256;
            }
            sx_fill_any128(p, v, (int)(n & 255));
            return;
        }
        memset(p, (int)(uint8_t)v, n);
        return;
    }
#undef SXQ128
}

/* the >2048B in-house fill -- grid_zero_advance's mvs /
 * refframes row strips (1.9KB at 4 tile-columns on the 4K boss,
 * 7.7KB single-tile; the header's "2-8us of fill" was measured
 * on 7.7KB single-tile strips, where the 25ns call was noise -- at
 * 1.9KB it is a third of the work). Same barrier-chunk discipline
 * and baseline-SSE2 register class as sx_fill_x's SXQ128 ladder
 * ( round 4: clang merges runs of ~32+ consecutive
 * same-splat stores into a libc memset call -- the empty compiler
 * memory barrier every 8 stores makes the runs unmergeable); the
 * 2048B block repeats in a loop. Same bytes over the same span --
 * bit-exact by construction. */
static inline __attribute__((always_inline)) void
sx_fill_wide(void *dst, uint32_t v, size_t n) {
    uint8_t *p = (uint8_t *)dst;
    if (n <= 2048) { sx_fill_x(p, v, n); return; }
#if defined(__x86_64__) || defined(_M_X64)
    if (sx_avx2_ok()) { sx_fill_x_avx2(p, v, n); return; }
#endif
    const __m128i vv = _mm_set1_epi8((int8_t)(uint8_t)v);
#define SXW128(o) do { \
    _mm_storeu_si128((__m128i *)(p + (o) + 0),   vv); \
    _mm_storeu_si128((__m128i *)(p + (o) + 16),  vv); \
    _mm_storeu_si128((__m128i *)(p + (o) + 32),  vv); \
    _mm_storeu_si128((__m128i *)(p + (o) + 48),  vv); \
    __asm__ volatile("" ::: "memory"); \
    _mm_storeu_si128((__m128i *)(p + (o) + 64),  vv); \
    _mm_storeu_si128((__m128i *)(p + (o) + 80),  vv); \
    _mm_storeu_si128((__m128i *)(p + (o) + 96),  vv); \
    _mm_storeu_si128((__m128i *)(p + (o) + 112), vv); \
    __asm__ volatile("" ::: "memory"); \
} while (0)
    while (n >= 2048) {
        SXW128(0);    SXW128(128); SXW128(256); SXW128(384);
        SXW128(512);  SXW128(640); SXW128(768); SXW128(896);
        SXW128(1024); SXW128(1152); SXW128(1280); SXW128(1408);
        SXW128(1536); SXW128(1664); SXW128(1792); SXW128(1920);
        p += 2048; n -= 2048;
    }
#undef SXW128
    if (n) sx_fill_x(p, v, n);   /* < 2048 tail: the ladder owns it */
}

/* exact-size row copy for the directional 90-degree rows (2*w bytes,
 * w in {4,8,16,32,64} exactly) */
static inline __attribute__((always_inline)) void
sx_copy_x(void *dst, const void *src, int n) {
    uint8_t *d = (uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
#define SXCB1(o) _mm_storeu_si128((__m128i *)(d + (o)), \
                                   _mm_loadu_si128((const __m128i *)(s + (o))))
#define SXCB2(o) SXCB1(o); SXCB1((o) + 16)
#define SXCB4(o) SXCB2(o); SXCB2((o) + 32)
#define SXCB8(o) SXCB4(o); SXCB4((o) + 64)
    switch (n) {
    case 128: SXCB8(0); return;       /* 8 stores = 128B */
    case 64:  SXCB4(0); return;       /* 4 stores =  64B */
    case 32:  SXCB2(0); return;       /* 2 stores =  32B */
    case 16:  SXCB1(0); return;       /* 1 store  =  16B */
    case 8: { uint64_t w; memcpy(&w, s, 8); memcpy(d, &w, 8); return; }
    default:  sx_copy(dst, src, n); return;
    }
#undef SXCB8
#undef SXCB4
#undef SXCB2
#undef SXCB1
}

/* exact-size 16-bit cell fill for the directional 180-degree rows
 * (w cells of one int16 pixel value, w in {4,8,16,32,64} exactly;
 * 1 store = 16B = 8 cells) */
static inline __attribute__((always_inline)) void
sx_fill16x(void *dst, uint32_t v, int n) {
    uint8_t *p = (uint8_t *)dst;
    const __m128i vv = _mm_set1_epi16((short)(int16_t)v);
#define SXWC1(o) _mm_storeu_si128((__m128i *)(p + (o)), vv)
#define SXWC2(o) SXWC1(o); SXWC1((o) + 16)
#define SXWC4(o) SXWC2(o); SXWC2((o) + 32)
#define SXWC8(o) SXWC4(o); SXWC4((o) + 64)
    switch (n) {
    case 64: SXWC8(0); return;        /* 8 stores = 128B = 64 cells */
    case 32: SXWC4(0); return;        /* 4 stores =  64B = 32 cells */
    case 16: SXWC2(0); return;        /* 2 stores =  32B = 16 cells */
    case 8:  SXWC1(0); return;        /* 1 store  =  16B =  8 cells */
    case 4: {
        uint64_t w = (uint64_t)0x0001000100010001ULL * v;
        memcpy(p, &w, 8);             /* 8B = 4 cells */
        return;
    }
    default: sx_fill16(dst, v, n); return;
    }
#undef SXWC8
#undef SXWC4
#undef SXWC2
#undef SXWC1
}

/* rect fills -- h row-spans of w bytes (or w uint16 cells) at a
 * fixed byte stride. Replaces the per-row fill_bytes/fill_cells16
 * loops over the mi/tx grids: the value and stride are row-invariant
 * so they hoist, the per-row call round-trips disappear (the 4K
 * stress census put fill_bytes at 209.9M calls / 300 frames = 700K
 * per frame, nearly all from these tails), and each row's span store
 * is still the idiom-opaque sx_fill/sx_fill16 switch. Same cells,
 * same values, same row order -- bit-exact by the same argument as
 * the row-span conversion (the row loop just folded into the
 * helper). */
static inline __attribute__((always_inline)) void
sx_fill_rect(void *dst, size_t stride, uint32_t v, int w, int h) {
    uint8_t *p = (uint8_t *)dst;
    for (int i = 0; i < h; i++, p += stride)
        sx_fill(p, v, w);
}

static inline __attribute__((always_inline)) void
sx_fill16_rect(void *dst, size_t stride, uint32_t v, int w, int h) {
    uint8_t *p = (uint8_t *)dst;
    for (int i = 0; i < h; i++, p += stride)
        sx_fill16(p, v, w);
}

#endif /* AV1_SMALLXFER_H */
