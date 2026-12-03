/* assr_s359_kernels.inc -- the SSE4.1 compose
 * kernels.  INCLUDED exactly once, directly above compose_pass2 in
 * assr.c (plain #include of a .inc keeps the diff surgical).
 *
 * The YAIAPO-ED freeze profile (host rig, 14-16s window): the pass ran
 * 11.6ms mean, and an A/B with compose_pass2 disabled ran 5.8ms --
 * the per-pixel compose math IS half the pass.  On this content the
 * movers (60-130 \move-flying syllable events, the sub-pixel
 * translation loop) and the snapped identity loop (the \pos signs)
 * burn scalar per-pixel source-over over ~700K px per 20ms tick.
 *
 * THE MATH UNIFICATION the kernels exploit: for every active lane
 * (alpha > 0), the C loops' three branches (opaque / partial / skip)
 * are the SAME arithmetic,
 *     D' = (S*e256 + 128) >> 8  +  (D*inv + 127) / 255,
 * with inv = 255 - A', A' = (S_a*e256 + 128) >> 8:
 *   opaque (env=255): e256=256 -> v=S, inv=0 -> o=0 -> D'=S, and
 *     D'_a = S_a + 0 = 255 (exactly the C opaque branch);
 *   partial: v = env-scaled rgb, o = the source-over tail, and on
 *     the ALPHA lane v_a = A' so D'_a = A' + (D_a*inv+127)/255 --
 *     the C branch's own formula, lane for lane;
 *   skip (A'<=0): masked out, D untouched.
 * The /255 tail is the exact identity floor(y/255) == (y*257+255)>>16
 * (verified exhaustively for y <= 65152, scripts/assr_exact_gate.c),
 * so the whole lane runs in SSE u16/u32 with no per-px division.
 * Byte-exact against the C loops by construction; the exactness gate
 * memcmps a whole dense window with the kernels on and off
 * (BRAN_ASS_SSE2=0).
 *
 * GATE: __builtin_cpu_supports("sse4.1") at first use (the ship build
 * already requires AVX2 process-wide per, so this is a strictly
 * weaker gate; the kernels fall back to the original C loops on any
 * pre-SSE4.1 box or BRAN_ASS_SSE2=0).*/
#if defined(__SSE2__) && defined(__x86_64__)
#pragma GCC push_options
#pragma GCC target("sse4.1")
#include <emmintrin.h>
#include <tmmintrin.h>
#include <smmintrin.h>

static int assr_sse41_on(void)
{
    static int st = -1;
    if (st < 0) {
        st = 1;
        const char *e = getenv("BRAN_ASS_SSE2");
        if (e && !strcmp(e, "0")) st = 0;
        else if (!__builtin_cpu_supports("sse4.1")) st = 0;
    }
    return st;
}

/* the shared epilogue: one 4-px group of the unified source-over.
 * the 16 source bytes; e256x: broadcast e256; Dptr: the 16
 * destination bytes.  Byte-exact twin of the C loops (see the header
 * comment for the unification proof). */
#define S359_OVER16(S16, e256x, Dptr) do {                              \
        __m128i a_ = _mm_shuffle_epi8(S16, _mm_set_epi8(                \
            -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1, 15, 11, 7, 3));       \
        __m128i a16_ = _mm_unpacklo_epi8(a_, _mm_setzero_si128());      \
        __m128i ap_ = _mm_srli_epi16(_mm_add_epi16(                     \
            _mm_mullo_epi16(a16_, (e256x)), _mm_set1_epi16(128)), 8);   \
        __m128i inv_ = _mm_sub_epi16(_mm_set1_epi16(255), ap_);         \
        __m128i invb_ = _mm_shuffle_epi8(_mm_packus_epi16(inv_,         \
            _mm_setzero_si128()), _mm_set_epi8(                         \
            3,3,3,3, 2,2,2,2, 1,1,1,1, 0,0,0,0));                       \
        __m128i invlo_ = _mm_unpacklo_epi8(invb_, _mm_setzero_si128()); \
        __m128i invhi_ = _mm_unpackhi_epi8(invb_, _mm_setzero_si128()); \
        __m128i slo_ = _mm_unpacklo_epi8(S16, _mm_setzero_si128());    \
        __m128i shi_ = _mm_unpackhi_epi8(S16, _mm_setzero_si128());    \
        __m128i vlo_ = _mm_srli_epi16(_mm_add_epi16(                    \
            _mm_mullo_epi16(slo_, (e256x)), _mm_set1_epi16(128)), 8);   \
        __m128i vhi_ = _mm_srli_epi16(_mm_add_epi16(                    \
            _mm_mullo_epi16(shi_, (e256x)), _mm_set1_epi16(128)), 8);   \
        __m128i d_ = _mm_loadu_si128((const __m128i *)(Dptr));          \
        __m128i dlo_ = _mm_unpacklo_epi8(d_, _mm_setzero_si128());      \
        __m128i dhi_ = _mm_unpackhi_epi8(d_, _mm_setzero_si128());      \
        __m128i tlo_ = _mm_add_epi16(_mm_mullo_epi16(dlo_, invlo_),    \
            _mm_set1_epi16(127));                                        \
        __m128i thi_ = _mm_add_epi16(_mm_mullo_epi16(dhi_, invhi_),    \
            _mm_set1_epi16(127));                                        \
        /* o = (t*257 + 255) >> 16, u32 lanes */                         \
        __m128i ta_ = _mm_unpacklo_epi16(tlo_, _mm_setzero_si128());    \
        __m128i tb_ = _mm_unpackhi_epi16(tlo_, _mm_setzero_si128());    \
        ta_ = _mm_srli_epi32(_mm_add_epi32(_mm_mullo_epi32(ta_,         \
            _mm_set1_epi32(257)), _mm_set1_epi32(255)), 16);            \
        tb_ = _mm_srli_epi32(_mm_add_epi32(_mm_mullo_epi32(tb_,         \
            _mm_set1_epi32(257)), _mm_set1_epi32(255)), 16);            \
        __m128i olo_ = _mm_packus_epi32(ta_, tb_);                       \
        ta_ = _mm_unpacklo_epi16(thi_, _mm_setzero_si128());            \
        tb_ = _mm_unpackhi_epi16(thi_, _mm_setzero_si128());            \
        ta_ = _mm_srli_epi32(_mm_add_epi32(_mm_mullo_epi32(ta_,         \
            _mm_set1_epi32(257)), _mm_set1_epi32(255)), 16);            \
        tb_ = _mm_srli_epi32(_mm_add_epi32(_mm_mullo_epi32(tb_,         \
            _mm_set1_epi32(257)), _mm_set1_epi32(255)), 16);            \
        __m128i ohi_ = _mm_packus_epi32(ta_, tb_);                      \
        __m128i nlo_ = _mm_add_epi16(vlo_, olo_);                        \
        __m128i nhi_ = _mm_add_epi16(vhi_, ohi_);                        \
        __m128i n_ = _mm_packus_epi16(nlo_, nhi_);                       \
        __m128i m_ = _mm_cmpgt_epi16(ap_, _mm_setzero_si128());         \
        m_ = _mm_shuffle_epi8(_mm_packs_epi16(m_,                       \
            _mm_setzero_si128()), _mm_set_epi8(                         \
            3,3,3,3, 2,2,2,2, 1,1,1,1, 0,0,0,0));                       \
        __m128i res_ = _mm_or_si128(_mm_and_si128(m_, n_),              \
                                     _mm_andnot_si128(m_, d_));          \
        _mm_storeu_si128((__m128i *)(Dptr), res_);                       \
    } while (0)

/* ---- the snapped identity row ---------------------------------------
 * Covers x in [xb, xe) (the valid source run, already clamped by the
 * caller): full 4-px groups SIMD, the <4 tail in the exact scalar C.
 * (Both kernels live inside the push_options sse4.1 region; the
 * attribute is kept for documentation -- the pragma already grants
 * the whole region the ISA.) */
static void assr_snap_row(const uint8_t *S, size_t roff, int sy,
                          int bwq, int iwq, int sdx,
                          int xb, int xe, uint8_t *Drow, int e256,
                          int env_c)
{
    __m128i e256x = _mm_set1_epi16((short)e256);
    const uint8_t *R = S + roff + (size_t)sy * bwq * 4;
    int x = xb;
    for (; x + 4 <= xe; x += 4) {
        __m128i S16 = _mm_loadu_si128(
            (const __m128i *)(R + (size_t)(x - sdx) * 4));
        S359_OVER16(S16, e256x, Drow + (size_t)x * 4);
    }
    for (; x < xe; x++) {
        int sx = x - sdx;
        const uint8_t *P = R + (size_t)sx * 4;
        uint8_t *D = Drow + (size_t)x * 4;
        int A = P[3];
        if (A <= 0) continue;
        if (env_c < 255)
            A = (A * e256 + 128) >> 8;
        if (A >= 255) {
            D[0] = (uint8_t)((P[0] * e256 + 128) >> 8);
            D[1] = (uint8_t)((P[1] * e256 + 128) >> 8);
            D[2] = (uint8_t)((P[2] * e256 + 128) >> 8);
            D[3] = 255;
            continue;
        }
        int inv = 255 - A;
        int p0 = (P[0] * e256 + 128) >> 8;
        int p1 = (P[1] * e256 + 128) >> 8;
        int p2 = (P[2] * e256 + 128) >> 8;
        D[0] = (uint8_t)(p0 + (D[0] * inv + 127) / 255);
        D[1] = (uint8_t)(p1 + (D[1] * inv + 127) / 255);
        D[2] = (uint8_t)(p2 + (D[2] * inv + 127) / 255);
        D[3] = (uint8_t)(A + (D[3] * inv + 127) / 255);
    }
}

/* ---- the sub-pixel translation row ------------------------------
 * Covers the bulk x in [xb, xe) (every 4-px group loads the taps
 * sx..sx+4 of both rows, blends horizontally in u16 -- exact, ux+fx
 * = 256 so each row sum <= 255*256 -- then vertically in u32 with the
 * C form's exact >> 16).  The <4 tail and the two clamp-duplicate
 * edge pixels run the exact scalar C below. */
static void assr_subpix_row(const uint8_t *S, size_t roff,
                            int sy, int bwq, int iwq, int sdx,
                            int wfx, int wfy, int xb, int xe,
                            uint8_t *Drow, int e256, int env_c)
{
    __m128i e256x = _mm_set1_epi16((short)e256);
    __m128i fxx = _mm_set1_epi16((short)wfx);
    __m128i uxx = _mm_set1_epi16((short)(256 - wfx));
    __m128i uyy32 = _mm_set1_epi32(256 - wfy);
    __m128i fyy32 = _mm_set1_epi32(wfy);
    const uint8_t *r0 = S + roff + (size_t)sy * bwq * 4;
    const uint8_t *r1 = S + roff + (size_t)(sy + 1) * bwq * 4;
    int x = xb;
    for (; x + 4 <= xe; x += 4) {
        int sx = x - sdx;
        __m128i A0 = _mm_loadu_si128(
            (const __m128i *)(r0 + (size_t)sx * 4));
        __m128i B0 = _mm_loadu_si128(
            (const __m128i *)(r0 + (size_t)(sx + 1) * 4));
        __m128i A1 = _mm_loadu_si128(
            (const __m128i *)(r1 + (size_t)sx * 4));
        __m128i B1 = _mm_loadu_si128(
            (const __m128i *)(r1 + (size_t)(sx + 1) * 4));
        __m128i a0l = _mm_unpacklo_epi8(A0, _mm_setzero_si128());
        __m128i a0h = _mm_unpackhi_epi8(A0, _mm_setzero_si128());
        __m128i b0l = _mm_unpacklo_epi8(B0, _mm_setzero_si128());
        __m128i b0h = _mm_unpackhi_epi8(B0, _mm_setzero_si128());
        __m128i a1l = _mm_unpacklo_epi8(A1, _mm_setzero_si128());
        __m128i a1h = _mm_unpackhi_epi8(A1, _mm_setzero_si128());
        __m128i b1l = _mm_unpacklo_epi8(B1, _mm_setzero_si128());
        __m128i b1h = _mm_unpackhi_epi8(B1, _mm_setzero_si128());
        __m128i h0l = _mm_add_epi16(
            _mm_mullo_epi16(a0l, uxx), _mm_mullo_epi16(b0l, fxx));
        __m128i h0h = _mm_add_epi16(
            _mm_mullo_epi16(a0h, uxx), _mm_mullo_epi16(b0h, fxx));
        __m128i h1l = _mm_add_epi16(
            _mm_mullo_epi16(a1l, uxx), _mm_mullo_epi16(b1l, fxx));
        __m128i h1h = _mm_add_epi16(
            _mm_mullo_epi16(a1h, uxx), _mm_mullo_epi16(b1h, fxx));
        /* vertical: (h0*uy + h1*fy) >> 16, u32 lanes, both halves */
        __m128i t0 = _mm_unpacklo_epi16(h0l, _mm_setzero_si128());
        __m128i t1 = _mm_unpacklo_epi16(h1l, _mm_setzero_si128());
        __m128i t2 = _mm_unpackhi_epi16(h0l, _mm_setzero_si128());
        __m128i t3 = _mm_unpackhi_epi16(h1l, _mm_setzero_si128());
        t0 = _mm_add_epi32(_mm_mullo_epi32(t0, uyy32),
                           _mm_mullo_epi32(t1, fyy32));
        t2 = _mm_add_epi32(_mm_mullo_epi32(t2, uyy32),
                           _mm_mullo_epi32(t3, fyy32));
        __m128i vl_ = _mm_packus_epi32(_mm_srli_epi32(t0, 16),
                                       _mm_srli_epi32(t2, 16));
        t0 = _mm_unpacklo_epi16(h0h, _mm_setzero_si128());
        t1 = _mm_unpacklo_epi16(h1h, _mm_setzero_si128());
        t2 = _mm_unpackhi_epi16(h0h, _mm_setzero_si128());
        t3 = _mm_unpackhi_epi16(h1h, _mm_setzero_si128());
        t0 = _mm_add_epi32(_mm_mullo_epi32(t0, uyy32),
                           _mm_mullo_epi32(t1, fyy32));
        t2 = _mm_add_epi32(_mm_mullo_epi32(t2, uyy32),
                           _mm_mullo_epi32(t3, fyy32));
        __m128i vh_ = _mm_packus_epi32(_mm_srli_epi32(t0, 16),
                                       _mm_srli_epi32(t2, 16));
        __m128i S16 = _mm_packus_epi16(vl_, vh_);
        S359_OVER16(S16, e256x, Drow + (size_t)x * 4);
    }
    /* scalar tail: the <4 group remainder plus the C clamp-duplicate
     * edge pixels the bulk range excludes (x = sdx-1 / sdx+iwq-1) */
    for (; x < xe; x++) {
        int sx = x - sdx;
        if (sx < -1 || sx + 1 > iwq) continue;
        if (sx < 0) sx = 0;                 /* the C clamp */
        if (sx + 1 > iwq - 1) sx = iwq - 2;
        const uint8_t *q00 = r0 + (size_t)sx * 4;
        const uint8_t *q01 = r1 + (size_t)sx * 4;
        uint8_t *D = Drow + (size_t)x * 4;
        int c, A;
        int a00 = q00[3], a10 = q00[7], a01 = q01[3], a11 = q01[7];
        A = ((a00 * (256 - wfx) + a10 * wfx) * (256 - wfy)
           + (a01 * (256 - wfx) + a11 * wfx) * wfy) >> 16;
        if (A <= 0) continue;
        if (env_c < 255)
            A = (A * e256 + 128) >> 8;
        if (A >= 255) {
            for (c = 0; c < 3; c++) {
                int v00 = q00[c], v10 = q00[c + 4];
                int v01 = q01[c], v11 = q01[c + 4];
                D[c] = (uint8_t)(
                    (((v00 * (256 - wfx) + v10 * wfx)
                      * (256 - wfy)
                      + (v01 * (256 - wfx) + v11 * wfx)
                      * wfy) >> 16));
            }
            D[3] = 255;
            continue;
        }
        int inv = 255 - A;
        for (c = 0; c < 3; c++) {
            int v00 = q00[c], v10 = q00[c + 4];
            int v01 = q01[c], v11 = q01[c + 4];
            int v = (((v00 * (256 - wfx) + v10 * wfx)
                      * (256 - wfy)
                      + (v01 * (256 - wfx) + v11 * wfx)
                      * wfy) >> 16);
            v = (v * e256 + 128) >> 8;
            D[c] = (uint8_t)(v + (D[c] * inv + 127) / 255);
        }
        D[3] = (uint8_t)(A + (D[3] * inv + 127) / 255);
    }
}

#undef S359_OVER16
#pragma GCC pop_options
#endif /* __SSE2__ && x86_64 */
