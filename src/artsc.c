/* artsc.c -- the album-art scaler (v1.0.2 resolution round).
 * ---------------------------------------------------------------------------
 * The player used to build its album-art bitmap at a fixed 300x300 and
 * stretch it to the layout's art rect (up to 380px): a visible upscale
 * blur on every large window, plus bilinear downsampling that skipped
 * source pixels.  This scaler replaces both halves:
 *
 *   - the caller sizes the bitmap for the actual display (see
 *     build_album_art in player_win32.c), and
 *   - downscaling is an exact integer area average (box resampler):
 *     the footprint of output pixel (x, y) is the half-open source
 *     rectangle [x0 + floor(x*S/T), x0 + floor((x+1)*S/T)) x [..], and
 *     every source pixel in it contributes 1 to each channel sum.  At
 *     exact integer ratios this is the classic box average; at any
 *     other ratio the footprints tile the source exactly (each source
 *     pixel is counted exactly once across the row), so there is no
 *     aliasing and no dropped detail.
 *
 * Upscaling (a cover smaller than the target) stays bilinear.
 * All math is integer except the bilinear branch.
 *
 * v1.0.2 speed addendum: same outputs, a fraction of the cycles.
 *
 *   - box downscale: the exact 2D footprint sums are now accumulated
 *     SEPARABLY.  For each source row j the horizontal sums
 *     hsum[j][x] = sum_i src[j][i] * wx(i,x) are computed once (cached
 *     in a small ring -- each source row serves at most a couple of
 *     output rows), and each output row accumulates
 *     racc[x] += wy(j,y) * hsum[j][x].  Integer arithmetic is exact
 *     and associative, so racc equals the direct 2D sum
 *     sum_ij p * wx * wy term for term -- the per-pixel output
 *     racc / (S*S) is bit-identical to the retired per-pixel form,
 *     which recomputed both footprint bounds and both weights for
 *     every output pixel.
 *   - the final division by tot = S*S (three per output pixel) is an
 *     exact multiply-shift: m = floor(2^53/tot)+1 with the shift 53
 *     is exact for every n <= 255*tot while 255*tot*tot <= 2^53 (all
 *     album art; larger images take the plain division), verified at
 *     setup against the boundaries k*tot-1 .. k*tot+1 for every k.
 *   - bilinear upscale: SSE2, four pixels per group.  The source
 *     windows of four neighbouring output pixels fit one 16-byte
 *     unaligned load per row per channel, and the per-lane byte
 *     offsets are precomputed pshufb controls (built from the same
 *     sx0 table the scalar path uses); the four taps, the weight
 *     products and the +0.5 rounding run as the SAME float ops in the
 *     SAME order as the scalar expression, so every output byte is
 *     bit-identical.  The last group before the right edge (where the
 *     window would overread the row) and the tw % 4 tail stay scalar.
 */
#include "artsc.h"
#include <string.h>
#include <stdlib.h>
#if defined(__SSE2__) || defined(_M_X64)
#include <immintrin.h>   /* SSE2 baseline + the SSSE3 twin below */
#define ARTSC_SSE2 1
#endif

/* exact floor(n/tot) for 0 <= n <= n_max = 255*tot via multiply-shift */
typedef struct { unsigned long long m; int sh; int ok; } adiv_t;

static void adiv_init(adiv_t *d, unsigned long long tot)
{
        unsigned long long nmax = 255ULL * tot;
        d->ok = 0; d->m = 0; d->sh = 53;
        if (tot == 0 || tot == 1) { d->ok = 1; return; }   /* n/1 = n */
        /* sufficient condition (round-up magic): 2^sh >= nmax * tot */
        if (nmax > (1ULL << 53) / tot) return;             /* too big: caller divides */
        d->m = ((1ULL << 53) / tot) + 1;
        /* self-check at the exact quotient boundaries: for every k the
         * values k*tot-1, k*tot, k*tot+1 must round-trip */
        {
                unsigned long long k;
                for (k = 0; k <= 255; k++) {
                        unsigned long long n;
                        int i;
                        for (i = -1; i <= 1; i++) {
                                if (k == 0 && i < 0) continue;
                                n = k * tot + (unsigned long long)i;
                                if (n > nmax) break;
                                if ((unsigned long long)(((__uint128_t)n * d->m) >> 53)
                                    != n / tot)
                                        return;             /* construction failed */
                        }
                }
        }
        d->ok = 1;
}

static inline unsigned adiv_apply(const adiv_t *d, unsigned long long n)
{
        if (d->m == 0 && d->ok) return (unsigned)n;        /* tot == 1 */
        return (unsigned)(((__uint128_t)n * d->m) >> 53);
}

/* ---- exact area-average downscale (separable, bit-identical sums) -------
 * racc[x] = sum_j wy(j,y) * hsum[j][x] equals the retired per-pixel 2D
 * sum sum_ij p * wx * wy term for term (integer arithmetic is exact and
 * associative), so racc / (S*S) is bit-identical to the direct form. */
static int box_scale(const uint8_t *rgb, int w, int side, int x0, int y0,
                     int tw, int th, uint8_t *out)
{
        int maxhv = (side + th - 1) / th + 1;   /* max vertical rows per output row */
        unsigned long long tot = (unsigned long long)side * side;
        int32_t *hw = NULL, *hi = NULL;         /* [maxw][tw] */
        int32_t *hsum = NULL;                   /* ring [RING][3][tw] */
        int *hrow = NULL;                       /* ring: cached source row */
        int32_t *racc = NULL;                   /* [3][tw] */
        unsigned long long magic_m;
        int magic_ok;
        int RING = maxhv + 2 > 8 ? maxhv + 2 : 8;
        int x, y, k, j, r, rc = -1;
        int maxw = 1;

        hw = (int32_t *)malloc((size_t)((side + tw - 1) / tw + 1) * tw * sizeof(int32_t) * 2);
        hi = hw ? hw + (size_t)((side + tw - 1) / tw + 1) * tw : NULL;
        hsum = (int32_t *)malloc((size_t)RING * 3 * tw * sizeof(int32_t));
        hrow = (int *)malloc((size_t)RING * sizeof(int));
        racc = (int32_t *)malloc((size_t)3 * tw * sizeof(int32_t));
        if (!hw || !hsum || !hrow || !racc) goto done;
        /* zero the whole weight table first: the (at most maxw) real
         * taps overwrite their slots, and every unused slot must read
         * weight 0 so the two-tap fast path never touches an
         * unwritten index */
        memset(hw, 0, (size_t)((side + tw - 1) / tw + 1) * tw * sizeof(int32_t));

        /* horizontal footprints: for output x, tap k covers source col
         * hi[k][x] with weight hw[k][x]; maxw tracks the true maximum
         * (for ratio < 2 every footprint touches at most 2 adjacent
         * columns, and the taps are always neighbouring pixels) */
        for (x = 0; x < tw; x++) {
                int fx0n = x * side, fx1n = fx0n + side;
                int i0 = fx0n / tw, i1 = (fx1n + tw - 1) / tw;
                k = 0;
                for (j = i0; j < i1; j++) {
                        int wx0 = fx0n > j * tw ? fx0n : j * tw;
                        int wx1 = fx1n < (j + 1) * tw ? fx1n : (j + 1) * tw;
                        int wx = wx1 - wx0;
                        if (wx <= 0) continue;
                        hw[k * tw + x] = wx;
                        hi[k * tw + x] = j;
                        k++;
                }
                if (k > maxw) maxw = k;
        }

        /* exact division by tot via a 64-bit multiply-shift:
         * m = floor(2^55/tot)+1, exact for every n <= 255*tot while
         * 255*tot*tot <= 2^55 (true for side <= 2895), and the product
         * n*m < 2^64 always; verified against the quotient boundaries */
        magic_ok = 0; magic_m = 0;
        if (255ULL * tot * tot <= (1ULL << 55)) {
                magic_m = ((1ULL << 55) / tot) + 1;
                magic_ok = 1;
                for (j = 0; j <= 255 && magic_ok; j++) {
                        int i;
                        for (i = -1; i <= 1; i++) {
                                unsigned long long n, q;
                                if (j == 0 && i < 0) continue;
                                n = (unsigned long long)j * tot + (unsigned long long)i;
                                if (n > 255ULL * tot) break;
                                q = (n * magic_m) >> 55;
                                if (q != n / tot) { magic_ok = 0; break; }
                        }
                }
        }

        for (r = 0; r < RING; r++) hrow[r] = -1;

        for (y = 0; y < th; y++) {
                int fy0n = y * side, fy1n = fy0n + side;
                int jy0 = fy0n / th, jy1 = (fy1n + th - 1) / th;
                uint8_t *dst = out + (size_t)y * tw * 4;
                int c, first = 1;
                for (j = jy0; j < jy1; j++) {
                        int wy0 = fy0n > j * th ? fy0n : j * th;
                        int wy1 = fy1n < (j + 1) * th ? fy1n : (j + 1) * th;
                        int wy = wy1 - wy0;
                        int32_t *hs = NULL;
                        const uint8_t *srow;
                        if (wy <= 0) continue;
                        for (r = 0; r < RING; r++)
                                if (hrow[r] == j) { hs = hsum + r * 3 * tw; break; }
                        if (!hs) {
                                r = j % RING;
                                hs = hsum + r * 3 * tw;
                                hrow[r] = j;
                                srow = rgb + ((size_t)(y0 + j) * w + x0) * 3;
                                for (c = 0; c < 3; c++) {
                                        int32_t *h = hs + c * tw;
                                        for (x = 0; x < tw; x++) h[x] = 0;
                                }
                                if (maxw <= 2) {
                                        /* ratio < 2: the (at most two) taps
                                         * are neighbouring columns -- both
                                         * taps per pixel in one pass */
                                        const int32_t *w0 = hw, *i0r = hi;
                                        const int32_t *w1 = hw + tw, *i1r = hi + tw;
                                        for (x = 0; x < tw; x++) {
                                                const uint8_t *p = srow + (size_t)i0r[x] * 3;
                                                int a = w0[x], b = w1[x];
                                                hs[0 * tw + x] = p[0] * a + p[3] * b;
                                                hs[1 * tw + x] = p[1] * a + p[4] * b;
                                                hs[2 * tw + x] = p[2] * a + p[5] * b;
                                        }
                                } else {
                                        for (k = 0; k < maxw; k++) {
                                                const int32_t *wrow = hw + k * tw;
                                                const int32_t *irow = hi + k * tw;
                                                for (x = 0; x < tw; x++) {
                                                        int wv = wrow[x];
                                                        if (!wv) continue;
                                                        {
                                                                const uint8_t *p = srow + (size_t)irow[x] * 3;
                                                                hs[0 * tw + x] += p[0] * wv;
                                                                hs[1 * tw + x] += p[1] * wv;
                                                                hs[2 * tw + x] += p[2] * wv;
                                                        }
                                                }
                                        }
                                }
                        }
                        /* racc: first row overwrites (no zero pass), the
                         * rest accumulate; racc fits int32 because
                         * 255*tot < 2^31 for side <= 2895 */
                        if (first) {
                                if (wy == th && jy1 - jy0 == 1) {
                                        /* racc is still zero: racc = wy*h */
                                        for (c = 0; c < 3; c++) {
                                                int32_t *ra = racc + c * tw;
                                                const int32_t *h = hs + c * tw;
                                                for (x = 0; x < tw; x++) ra[x] = h[x] * wy;
                                        }
                                } else {
                                        for (c = 0; c < 3; c++) {
                                                int32_t *ra = racc + c * tw;
                                                const int32_t *h = hs + c * tw;
                                                for (x = 0; x < tw; x++) ra[x] = h[x] * wy;
                                        }
                                }
                                first = 0;
                        } else {
                                for (c = 0; c < 3; c++) {
                                        int32_t *ra = racc + c * tw;
                                        const int32_t *h = hs + c * tw;
                                        for (x = 0; x < tw; x++) ra[x] += h[x] * wy;
                                }
                        }
                }
                if (first) continue;                 /* no source row (degenerate) */
                for (x = 0; x < tw; x++) {
                        unsigned long long n0 = (unsigned long long)(uint32_t)racc[0 * tw + x];
                        unsigned long long n1 = (unsigned long long)(uint32_t)racc[1 * tw + x];
                        unsigned long long n2 = (unsigned long long)(uint32_t)racc[2 * tw + x];
                        unsigned long long q0, q1, q2;
                        if (magic_ok) {
                                q0 = (n0 * magic_m) >> 55;
                                q1 = (n1 * magic_m) >> 55;
                                q2 = (n2 * magic_m) >> 55;
                        } else {
                                q0 = n0 / tot; q1 = n1 / tot; q2 = n2 / tot;
                        }
                        dst[x * 4]     = (uint8_t)(q2 > 255 ? 255 : q2);
                        dst[x * 4 + 1] = (uint8_t)(q1 > 255 ? 255 : q1);
                        dst[x * 4 + 2] = (uint8_t)(q0 > 255 ? 255 : q0);
                        dst[x * 4 + 3] = 255;
                }
        }
        rc = 0;
done:
        free(hw); free(hsum); free(hrow); free(racc);
        return rc;
}

/* ---- bilinear upscale (SSSE3 twin, bit-identical float op order) --------
 * pshufb is SSSE3: the kernel is a runtime-dispatched twin (the h264/
 * jpegdec lane's pattern); every x86-64 CPU since 2007 has it, and the
 * scalar path stays as the reference. */
#if defined(ARTSC_SSE2)
static int artsc_has_ssse3(void)
{
        static int lvl = -1;
        if (lvl < 0)
                lvl = __builtin_cpu_supports("ssse3") ? 1 : 0;
        return lvl;
}
__attribute__((target("ssse3")))
static int bilin_scale(const uint8_t *rgb, int w, int side, int x0, int y0,
                       int tw, int th, uint8_t *out)
{
        /* per-output-x tables: sx0 (int), fx (float, the same expression
         * the scalar path evaluates); per-group pshufb controls */
        int *sx0t = malloc((size_t)tw * sizeof(int));
        float *fxt = malloc((size_t)tw * sizeof(float));
        unsigned char *ctl = malloc((size_t)(tw / 4 + 1) * 16 * 2);
        int x, y, c, g, ng = tw / 4;
        int last = x0 + side - 1;
        int rc = -1;
        if (!sx0t || !fxt || !ctl) goto done;
        for (x = 0; x < tw; x++) {
                float sxf = x0 + (float)x * side / tw;
                int s0 = (int)sxf, s1 = s0 + 1;
                if (s1 > last) s1 = last;
                sx0t[x] = s0;
                fxt[x] = sxf - s0;
                (void)s1;
        }
        for (g = 0; g < ng; g++) {
                unsigned char *c0 = ctl + g * 32;
                int base = sx0t[g * 4];
                for (c = 0; c < 4; c++) {
                        int off = (sx0t[g * 4 + c] - base) * 3;
                        if (off < 0 || off > 15) { rc = -2; goto done; }
                        c0[c] = (unsigned char)off;          /* tap A (sx0) */
                        c0[16 + c] = (unsigned char)(off + 3); /* tap B (sx1 = sx0+1) */
                }
        }
        for (y = 0; y < th; y++) {
                float syf = y0 + (float)y * side / th;
                int sy0 = (int)syf, sy1 = sy0 + 1;
                float fy = syf - sy0;
                const uint8_t *r0, *r1;
                uint8_t *dst = out + (size_t)y * tw * 4;
                if (sy1 > y0 + side - 1) sy1 = y0 + side - 1;
                r0 = rgb + (size_t)sy0 * w * 3;
                r1 = rgb + (size_t)sy1 * w * 3;
                for (g = 0; g < ng; g++) {
                        int base = sx0t[g * 4];
                        /* window safety: the 16-byte loads at base*3+c
                         * (c = 0..2) must stay inside the row; the
                         * right-edge groups and the tail go scalar */
                        if ((size_t)base * 3 + 18 > (size_t)w * 3) {
                                /* fall through to scalar for this group */
                                int xx;
                                for (xx = 0; xx < 4; xx++) {
                                        int xi = g * 4 + xx;
                                        float fx = fxt[xi];
                                        int s0 = sx0t[xi], s1 = s0 + 1;
                                        float w00, w01, w10, w11;
                                        int v[3], cc;
                                        if (s1 > last) s1 = last;
                                        w00 = (1 - fx) * (1 - fy); w01 = fx * (1 - fy);
                                        w10 = (1 - fx) * fy;       w11 = fx * fy;
                                        for (cc = 0; cc < 3; cc++) {
                                                v[cc] = (int)(rgb[((size_t)sy0 * w + s0) * 3 + cc] * w00
                                                          + rgb[((size_t)sy0 * w + s1) * 3 + cc] * w01
                                                          + rgb[((size_t)sy1 * w + s0) * 3 + cc] * w10
                                                          + rgb[((size_t)sy1 * w + s1) * 3 + cc] * w11 + 0.5f);
                                                if (v[cc] < 0) v[cc] = 0;
                                                if (v[cc] > 255) v[cc] = 255;
                                        }
                                        dst[xi * 4] = (uint8_t)v[2];
                                        dst[xi * 4 + 1] = (uint8_t)v[1];
                                        dst[xi * 4 + 2] = (uint8_t)v[0];
                                        dst[xi * 4 + 3] = 255;
                                }
                                continue;
                        }
                        {
                                const __m128i *K0 = (const __m128i *)(ctl + g * 32);
                                const __m128i *K1 = (const __m128i *)(ctl + g * 32 + 16);
                                const __m128i zero = _mm_setzero_si128();
                                const __m128 fv = _mm_loadu_ps(fxt + g * 4);
                                const __m128 one = _mm_set1_ps(1.0f);
                                const __m128 fyv = _mm_set1_ps(fy);
                                const __m128 omfx = _mm_sub_ps(one, fv);
                                const __m128 omfy = _mm_sub_ps(one, fyv);
                                const __m128 w00 = _mm_mul_ps(omfx, omfy);
                                const __m128 w01 = _mm_mul_ps(fv, omfy);
                                const __m128 w10 = _mm_mul_ps(omfx, fyv);
                                const __m128 w11 = _mm_mul_ps(fv, fyv);
                                const __m128 half = _mm_set1_ps(0.5f);
                                __m128i win00, win01, win10, win11;
                                __m128 p00, p01, p10, p11, t;
                                __m128i pk;
                                int e;
                                /* channel c: p0c/p1c byte of source px */
                                for (c = 0; c < 3; c++) {
                                        const uint8_t *q0 = r0 + (size_t)base * 3 + c;
                                        const uint8_t *q1 = r1 + (size_t)base * 3 + c;
                                        win00 = _mm_shuffle_epi8(_mm_loadu_si128((const __m128i *)q0), *K0);
                                        win01 = _mm_shuffle_epi8(_mm_loadu_si128((const __m128i *)q0), *K1);
                                        win10 = _mm_shuffle_epi8(_mm_loadu_si128((const __m128i *)q1), *K0);
                                        win11 = _mm_shuffle_epi8(_mm_loadu_si128((const __m128i *)q1), *K1);
                                        p00 = _mm_cvtepi32_ps(_mm_unpacklo_epi16(_mm_unpacklo_epi8(win00, zero), zero));
                                        p01 = _mm_cvtepi32_ps(_mm_unpacklo_epi16(_mm_unpacklo_epi8(win01, zero), zero));
                                        p10 = _mm_cvtepi32_ps(_mm_unpacklo_epi16(_mm_unpacklo_epi8(win10, zero), zero));
                                        p11 = _mm_cvtepi32_ps(_mm_unpacklo_epi16(_mm_unpacklo_epi8(win11, zero), zero));
                                        /* the scalar expression is
                                         * (((p00*w00 + p01*w01) + p10*w10) + p11*w11) + 0.5f
                                         * (left-assoc); reproduce the exact order */
                                        t = _mm_add_ps(_mm_add_ps(
                                                        _mm_add_ps(_mm_mul_ps(p00, w00),
                                                                   _mm_mul_ps(p01, w01)),
                                                        _mm_mul_ps(p10, w10)),
                                                       _mm_mul_ps(p11, w11));
                                        t = _mm_add_ps(t, half);
                                        pk = _mm_cvttps_epi32(t);
                                        pk = _mm_packs_epi32(pk, pk);
                                        pk = _mm_packus_epi16(pk, pk);
                                        /* lanes 0..3 = the four pixels */
                                        e = _mm_cvtsi128_si32(pk);
                                        dst[(g * 4 + 0) * 4 + (2 - c)] = (uint8_t)e;
                                        dst[(g * 4 + 1) * 4 + (2 - c)] = (uint8_t)(e >> 8);
                                        dst[(g * 4 + 2) * 4 + (2 - c)] = (uint8_t)(e >> 16);
                                        dst[(g * 4 + 3) * 4 + (2 - c)] = (uint8_t)(e >> 24);
                                }
                                dst[(g * 4 + 0) * 4 + 3] = 255;
                                dst[(g * 4 + 1) * 4 + 3] = 255;
                                dst[(g * 4 + 2) * 4 + 3] = 255;
                                dst[(g * 4 + 3) * 4 + 3] = 255;
                        }
                }
                /* tail: tw % 4 pixels */
                for (x = ng * 4; x < tw; x++) {
                        float fx = fxt[x];
                        int s0 = sx0t[x], s1 = s0 + 1;
                        float w00, w01, w10, w11;
                        int v[3], cc;
                        if (s1 > last) s1 = last;
                        w00 = (1 - fx) * (1 - fy); w01 = fx * (1 - fy);
                        w10 = (1 - fx) * fy;       w11 = fx * fy;
                        for (cc = 0; cc < 3; cc++) {
                                v[cc] = (int)(rgb[((size_t)sy0 * w + s0) * 3 + cc] * w00
                                          + rgb[((size_t)sy0 * w + s1) * 3 + cc] * w01
                                          + rgb[((size_t)sy1 * w + s0) * 3 + cc] * w10
                                          + rgb[((size_t)sy1 * w + s1) * 3 + cc] * w11 + 0.5f);
                                if (v[cc] < 0) v[cc] = 0;
                                if (v[cc] > 255) v[cc] = 255;
                        }
                        dst[x * 4] = (uint8_t)v[2];
                        dst[x * 4 + 1] = (uint8_t)v[1];
                        dst[x * 4 + 2] = (uint8_t)v[0];
                        dst[x * 4 + 3] = 255;
                }
        }
        rc = 0;
done:
        free(sx0t); free(fxt); free(ctl);
        return rc;
}
#endif /* ARTSC_SSE2 */

/* ---- scalar fallbacks (the retired per-pixel forms, verbatim) ----------- */
static int box_scale_ref(const uint8_t *rgb, int w, int side, int x0, int y0,
                         int tw, int th, uint8_t *out)
{
        int64_t tot = (int64_t)side * side;
        int x, y;
        for (y = 0; y < th; y++) {
                int fy0n = y * side, fy1n = fy0n + side;
                int sy0 = fy0n / th, sy1 = (fy1n + th - 1) / th;
                uint8_t *dst = out + (size_t)y * tw * 4;
                for (x = 0; x < tw; x++) {
                        int fx0n = x * side, fx1n = fx0n + side;
                        int sx0 = fx0n / tw, sx1 = (fx1n + tw - 1) / tw;
                        int64_t sr = 0, sg = 0, sb = 0;
                        int i, j;
                        for (j = sy0; j < sy1; j++) {
                                int wy0 = fy0n > j * th ? fy0n : j * th;
                                int wy1 = fy1n < (j + 1) * th ? fy1n : (j + 1) * th;
                                int64_t wy = wy1 - wy0;
                                const uint8_t *p = rgb
                                                 + ((size_t)(y0 + j) * w + x0 + sx0) * 3;
                                for (i = sx0; i < sx1; i++, p += 3) {
                                        int wx0 = fx0n > i * tw ? fx0n : i * tw;
                                        int wx1 = fx1n < (i + 1) * tw ? fx1n : (i + 1) * tw;
                                        int64_t wgt = (int64_t)(wx1 - wx0) * wy;
                                        sr += p[0] * wgt;
                                        sg += p[1] * wgt;
                                        sb += p[2] * wgt;
                                }
                        }
                        dst[x * 4]     = (uint8_t)(sb / tot);
                        dst[x * 4 + 1] = (uint8_t)(sg / tot);
                        dst[x * 4 + 2] = (uint8_t)(sr / tot);
                        dst[x * 4 + 3] = 255;
                }
        }
        return 0;
}

static int bilin_scale_ref(const uint8_t *rgb, int w, int side, int x0, int y0,
                           int tw, int th, uint8_t *out)
{
        int x, y;
        for (y = 0; y < th; y++) {
                float syf = y0 + (float)y * side / th;
                int sy0 = (int)syf, sy1 = sy0 + 1;
                float fy = syf - sy0;
                uint8_t *dst = out + (size_t)y * tw * 4;
                if (sy1 > y0 + side - 1) sy1 = y0 + side - 1;
                for (x = 0; x < tw; x++) {
                        float sxf = x0 + (float)x * side / tw;
                        int sx0 = (int)sxf, sx1 = sx0 + 1;
                        float fx = sxf - sx0, w00, w01, w10, w11;
                        int c, v[3];
                        if (sx1 > x0 + side - 1) sx1 = x0 + side - 1;
                        w00 = (1 - fx) * (1 - fy); w01 = fx * (1 - fy);
                        w10 = (1 - fx) * fy;       w11 = fx * fy;
                        for (c = 0; c < 3; c++) {
                                v[c] = (int)(rgb[((size_t)sy0 * w + sx0) * 3 + c] * w00
                                          + rgb[((size_t)sy0 * w + sx1) * 3 + c] * w01
                                          + rgb[((size_t)sy1 * w + sx0) * 3 + c] * w10
                                          + rgb[((size_t)sy1 * w + sx1) * 3 + c] * w11 + 0.5f);
                                if (v[c] < 0) v[c] = 0;
                                if (v[c] > 255) v[c] = 255;
                        }
                        dst[x * 4]     = (uint8_t)v[2];
                        dst[x * 4 + 1] = (uint8_t)v[1];
                        dst[x * 4 + 2] = (uint8_t)v[0];
                        dst[x * 4 + 3] = 255;
                }
        }
        return 0;
}

int artsc_scale(const uint8_t *rgb, int w, int h, int tw, int th, uint8_t *out)
{
        int side, x0, y0;

        if (!rgb || !out || w <= 0 || h <= 0 || tw <= 0 || th <= 0)
                return -1;

        /* center-crop to square */
        side = w < h ? w : h;
        x0 = (w - side) / 2;
        y0 = (h - side) / 2;

        if (side >= tw && side >= th) {
                /* separable path: racc fits int32 while 255*side^2 < 2^31
                 * (side <= 2895, every real cover); larger uses the direct
                 * form (also the malloc-failure fallback) */
                if (side <= 2895) {
                        int r = box_scale(rgb, w, side, x0, y0, tw, th, out);
                        if (r == 0) return 0;
                }
                return box_scale_ref(rgb, w, side, x0, y0, tw, th, out);
        }
#if defined(ARTSC_SSE2)
        if (artsc_has_ssse3()) {
                int r = bilin_scale(rgb, w, side, x0, y0, tw, th, out);
                if (r == 0) return 0;
        }
#endif
        return bilin_scale_ref(rgb, w, side, x0, y0, tw, th, out);
}
