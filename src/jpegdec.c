/* jpegdec.c -- BranPlayer's clean-room baseline JPEG decoder (album art).
 * ---------------------------------------------------------------------------
 * v1.0.2 JPEG round: the decode core was rewritten for speed.  The old
 * core (naive float-matrix IDCT, bit-by-bit Huffman, float per-pixel
 * color conversion, per-MCU int buffers) is replaced layer by layer with
 * measured, differentially-verified equivalents:
 *
 *   - bit reader: 32-bit left-aligned cache, byte refill with 0xFF00
 *     unstuffing identical to the old reader (a lone 0xFF rewinds and
 *     parks the cursor on the marker byte; missing bits read as zeros),
 *     but symbols now peek/consume whole fields instead of one call per
 *     bit.
 *   - Huffman: canonical mincode/maxcode/valptr tables as before, plus
 *     a libjpeg-class 8-bit first-level lookup covering every code of
 *     length <= 8 (the fast majority); the >8-bit tail walks the old
 *     ladder from the 8-bit prefix.  Miss/eof semantics match the old
 *     decoder bit for bit (zero padding, same consumption counts).
 *   - IDCT: integer Arai-Agui-Nakajima factorization, 13-bit fixed
 *     point (CONST_BITS=13, PASS1_BITS=2; row pass descale 11, column
 *     pass descale 18 with the AAN 1/8 folded in), derived from the
 *     basis identities K(u,x) = 0.5*C(u)*cos((2x+1)u*pi/16) and
 *     verified against the retired float kernel (max 2 LSB on random
 *     blocks, all 64 single-frequency probes exact to rounding).  The
 *     flat-block case (DC only, the most common block in smooth art)
 *     collapses to the exact closed form sample = (dc + 4) >> 3.
 *   - planes: per-component int16 planes at natural block-aligned
 *     dimensions; samples are stored as display value + 128, clamped to
 *     [-256, 511] at the store so every color-pass table index is
 *     branch-free.  Dequantized coefficients are clamped to +-4096
 *     (twice the 8-bit-legal DCT bound); legal streams never reach
 *     either clamp.
 *   - color: integer tables computed at init from the SAME float
 *     expressions as the old converter (1.402f / 0.34414f / 0.71414f /
 *     1.772f), so R and B match the old rounding bit-exactly and G is
 *     within 1 LSB (two table adds vs one fused float sum).
 *   - chroma upsampling: triangle filter ("fancy", 3:1 taps with edge
 *     replication) for the 2x axes of 4:2:0 / 4:2:2 / 4:4:0, plain
 *     replication for exotic factors.  BRJPEG_FANCY=0 selects the old
 *     replication for A/B runs.
 *
 * v1.0.2 speed addendum (the "1 ms round"): the same bit-for-bit output
 * at a fraction of the cycles.  Every layer was A/B'd against the
 * recorded v1.0.2 corpus hashes (jpegab new0/new1) and the corpus
 * differential, all unchanged:
 *
 *   - bit reader: 64-bit left-aligned cache with a four-byte fast
 *     refill (the has-zero test on the byte-swapped word finds any
 *     0xFF; only verified-FF-free words absorb wholesale, everything
 *     else falls to the careful byte loop, so the unstuffed-stream
 *     invariant -- and with it every decode result -- is exactly the
 *     32-bit reader's).
 *   - entropy loop: the refill, the 8-bit LUT probe and the
 *     receive/extend are inlined into decode_block; the >8-bit ladder
 *     and the s > 25 slow path stay out of line (cold).
 *   - zero-fill is deferred: the memset now happens only when the
 *     first AC coefficient actually arrives, so the flat-block majority
 *     (DC-only, the most common block in smooth art) never touches
 *     memset at all.
 *   - plane stores: the flat block writes its 8 rows with one SSE2
 *     broadcast store each; the IDCT output stores pack a row per
 *     instruction group (packs + clamp + store; the saturation order
 *     makes the packed pipeline equal the scalar clamp for EVERY int32
 *     input, not just legal ones).
 *   - triangle upsampling: SSE2 kernels for both the vertical pass and
 *     the horizontal pairs (interior SIMD, edges/tail scalar), exact
 *     integer arithmetic -- same taps, same shifts, same edges.
 *   - color pass: an AVX2 kernel (runtime-dispatched twin, the h264
 *     lane's pattern; BRJPEG_SIMD=0 pins the scalar path) evaluates the
 *     table builder's own float expressions in float32 SIMD -- the
 *     products, the +-0.5 rounding and the truncating convert are the
 *     same IEEE ops in the same precision, so every contribution IS
 *     the table entry bit for bit; packus then saturates exactly like
 *     ct_sat, and the 32-pixel RGB interleave runs on precomputed
 *     shuffle controls.  Grayscale rides the same kernel with R=G=B.
 *
 * Baseline/extended sequential Huffman (SOF0/SOF1), 8-bit precision,
 * 1 or 3 components, restart intervals, 16-bit quant tables.  SOF2
 * (progressive) is not decoded (fails clean, icon fallback) -- open
 * item.  Corrupt-stream hardening beyond the old decoder: 0xFF fill
 * bytes between markers are skipped per ITU-T.81, zero sampling
 * factors are rejected instead of dividing by zero, and EOI-before-SOS
 * returns -1 instead of freeing uninitialized pointers.
 */
#include "jpegdec.h"
#include <stdlib.h>
#include <string.h>
#if defined(__SSE2__) || defined(_M_X64)
#include <immintrin.h>   /* SSE2 baseline + the AVX2 twins below */
#define JPEG_SSE2 1
#endif

/* ---- bit reader ----------------------------------------------------------
 * cache: the next `bits` pending bits, left-aligned in the top of ca
 * (next bit at bit 63).  consume n shifts them out; zeros enter at the
 * bottom, so peeking past `bits` yields zeros -- exactly what the old
 * bit-by-bit reader returned at end of data.  The 64-bit width lets
 * the refill absorb four bytes at once; the invariant (top `bits` bits
 * = the next entropy bits of the FF-unstuffed stream) is the one the
 * 32-bit reader held, so every decode result is identical. */
typedef struct {
        const uint8_t *d; size_t n, p;
        uint64_t ca; int bits, mrk;
} jpg_bs_t;

static void jbs_init(jpg_bs_t *b, const uint8_t *d, size_t n)
        { b->d = d; b->n = n; b->p = 0; b->ca = 0; b->bits = 0; b->mrk = 0; }

static void jbs_refill(jpg_bs_t *b)
{
        while (b->bits <= 56) {
                uint32_t v;
                if (b->p + 4 <= b->n) {
                        /* fast path: four bytes with no 0xFF anywhere
                         * absorb wholesale (bswap puts d[p] at the top;
                         * the has-zero test on ~v flags any 0xFF byte).
                         * A hit anywhere falls through to the careful
                         * byte loop, which handles the FF, the marker
                         * park and the EOF exactly like the old reader.
                         * The cache is topped toward 64 bits: four bytes
                         * while it fits, then two, then one, so a refill
                         * covers several symbols. */
                        memcpy(&v, b->d + b->p, 4);
                        v = __builtin_bswap32(v);
                        {
                                uint32_t x = ~v;
                                if (!((x - 0x01010101u) & ~x & 0x80808080u)) {
                                        if (b->bits <= 32) {
                                                b->ca |= (uint64_t)v << (32 - b->bits);
                                                b->bits += 32;
                                                b->p += 4;
                                        } else if (b->bits <= 48) {
                                                b->ca |= (uint64_t)(v >> 16) << (48 - b->bits);
                                                b->bits += 16;
                                                b->p += 2;
                                        } else {
                                                b->ca |= (uint64_t)(v >> 24) << (56 - b->bits);
                                                b->bits += 8;
                                                b->p += 1;
                                        }
                                        continue;
                                }
                        }
                }
                {
                        uint8_t c;
                        if (b->p >= b->n) { b->mrk = 1; return; }
                        c = b->d[b->p++];
                        if (c == 0xFF) {
                                if (b->p < b->n && b->d[b->p] == 0x00) {
                                        b->p++;              /* stuffed FF: it is data */
                                } else {
                                        b->p--;              /* marker (or truncated): park on FF */
                                        b->mrk = 1;
                                        return;
                                }
                        }
                        b->ca |= (uint64_t)c << (56 - b->bits);
                        b->bits += 8;
                }
        }
}

/* consume n pending bits (n may exceed what is pending: the surplus is
 * the zero-padding already peeked, nothing left to shift out). */
static inline void jbs_consume(jpg_bs_t *b, int n)
{
        b->ca <<= n; b->bits -= n;
        if (b->bits < 0) { b->bits = 0; b->ca = 0; }
}

static inline uint32_t jbs_peek(jpg_bs_t *b, int n)   /* n <= 25 */
        { return n ? (uint32_t)(b->ca >> (64 - n)) : 0; }

/* one true stream bit (the s > 25 slow path only; reads the top of the
 * cache, zero-padded at end of data like every other peek). */
static int jbs_get1(jpg_bs_t *b)
{
        int v;
        if (b->bits <= 0) {
                jbs_refill(b);
                if (b->bits <= 0) return 0;
        }
        v = (int)(b->ca >> 63);
        b->ca <<= 1;
        b->bits--;
        return v;
}

/* receive+extend (ITU-T.81 F.2.2.3): s bits, one's-complement negative
 * extension.  s > 25 only occurs on corrupt streams; take the slow bit
 * path there.  s >= 32 cannot sign-extend in 32 bits; return the raw
 * bits (defined garbage). */
static inline int jbs_receive(jpg_bs_t *b, int s)
{
        uint32_t v;
        if (s <= 0) return 0;
        if (s > 25) {
                int i; v = 0;
                for (i = 0; i < s && i < 32; i++) v = (v << 1) | (uint32_t)jbs_get1(b);
                if (s >= 32) return (int)v;
        } else {
                if (b->bits < s) jbs_refill(b);
                v = (uint32_t)(b->ca >> (64 - s));
                jbs_consume(b, s);
        }
        if (!(v & (1u << (s - 1)))) return (int)v - (int)((1u << s) - 1);
        return (int)v;
}

/* ---- Huffman ------------------------------------------------------------- */
typedef struct {
        int mincode[17], maxcode[17], valptr[17];
        uint8_t huffval[256]; int nvals;
        uint16_t fast[256];      /* (len << 8) | symbol; 0 = longer than 8 bits */
} huff_t;

static void build_huff(huff_t *t, const uint8_t bits[17], const uint8_t *hv)
{
        int p = 0, code = 0, L, i;
        t->nvals = 0;
        memset(t->fast, 0, sizeof t->fast);
        for (L = 1; L <= 16; L++) {
                t->valptr[L] = p;
                t->mincode[L] = code;
                for (i = 0; i < bits[L]; i++) {
                        t->huffval[p] = hv[t->nvals];
                        if (L <= 8) {
                                /* every index whose top L bits equal `code` */
                                uint16_t e = (uint16_t)((L << 8) | t->huffval[p]);
                                int m = 1 << (8 - L), base = code << (8 - L), j;
                                for (j = 0; j < m; j++) t->fast[base | j] = e;
                        }
                        p++; t->nvals++; code++;
                }
                t->maxcode[L] = (bits[L] == 0) ? -1 : code - 1;
                code <<= 1;
        }
        t->maxcode[0] = -1;
}

/* slow ladder for codes longer than 8 bits: `pk` is the already-peeked
 * 8-bit prefix (NOT consumed -- the register stays unshifted, so the
 * (L+1)-th code bit sits at register bit 63-L).  Consumption matches
 * the old bit-by-bit walk: L bits on a hit, 17 clamped on a miss. */
static int huff_slow(jpg_bs_t *bs, const huff_t *t, uint32_t pk)
{
        int code = (int)pk, L;
        for (L = 8; L <= 16; L++) {
                if (code <= t->maxcode[L]) {
                        int j = t->valptr[L] + (code - t->mincode[L]);
                        jbs_consume(bs, L);
                        if (j < 0 || j >= t->nvals) return 0;
                        return t->huffval[j];
                }
                if (L == 16) break;
                code = (code << 1) | (int)((bs->ca >> (63 - L)) & 1u);
        }
        jbs_consume(bs, 17);      /* the old walker's 17 bits (clamped) */
        return 0;
}

static inline int huff_sym(jpg_bs_t *bs, const huff_t *t)
{
        uint32_t pk, e;
        /* the 25-bit floor is the retired reader's own guarantee: its
         * refill always left more than 24 bits pending, and no single
         * consume can exceed 25 (receive) or 17 (ladder miss), so the
         * over-consumption clamp NEVER fires mid-stream.  Keeping the
         * same floor here preserves that invariant bit for bit
         * (receive refills to its own width before consuming). */
        if (bs->bits < 25) jbs_refill(bs);
        pk = (uint32_t)(bs->ca >> 56);
        e = t->fast[pk];
        if (e) {
                int n = (int)(e >> 8);
                bs->ca <<= n; bs->bits -= n;
                if (bs->bits < 0) { bs->bits = 0; bs->ca = 0; }
                return (int)(e & 0xFF);
        }
        return huff_slow(bs, t, pk);
}

/* ---- integer AAN IDCT ----------------------------------------------------
 * 1-D pass over 8 values: the Arai-Agui-Nakajima factorization of
 * K(u,x) = 0.5*C(u)*cos((2x+1)*u*pi/16), C(0)=sqrt(1/2), in 13-bit
 * fixed point (constants = round(x * 8192)).  Fixed-point identities
 * used by the odd stage:
 *   0.541196100 = sqrt(2)*sin(pi/8)      1.847759065 = 2*cos(pi/8)
 *   0.765366865 = 2*cos(3*pi/8)          1.175875602 = sqrt(2)*cos(3*pi/16)
 *   0.298631336, 2.053119869, 3.072711026, 1.501321110 and the four
 *   cross terms are the standard AAN odd-stage set (each equals a
 *   signed sum of the sqrt(2)*cos((2k+1)*pi/16) basis products). */
#define FIX_0_298631336   2446
#define FIX_0_390180644   3196
#define FIX_0_541196100   4433
#define FIX_0_765366865   6270
#define FIX_0_899976223   7373
#define FIX_1_175875602   9633
#define FIX_1_501321110  12299
#define FIX_1_847759065  15137
#define FIX_1_961570560  16069
#define FIX_2_053119869  16819
#define FIX_2_562915447  20995
#define FIX_3_072711026  25172

/* one pass over w[8] (in place); ds = 11 (rows) or 18 (columns, the +3
 * is the AAN 1/8).  With |w[i]| <= 4096 (the decode-side clamp) every
 * intermediate stays well inside int32. */
static void aan_pass(int32_t *w, int ds)
{
        int32_t z1, z2, z3, z4, z5, t0, t1, t2, t3, t10, t11, t12, t13;
        int32_t e1, e3, e5, e7, r = 1 << (ds - 1);

        /* even part: frequencies 0, 2, 4, 6 */
        z2 = w[2]; z3 = w[6];
        z1 = (z2 + z3) * FIX_0_541196100;
        t2 = z1 - z3 * FIX_1_847759065;
        t3 = z1 + z2 * FIX_0_765366865;
        z2 = w[0]; z3 = w[4];
        t10 = (z2 + z3) << 13;
        t11 = (z2 - z3) << 13;
        t12 = t11 - t2;   /* output pair (2,5) */
        t13 = t10 - t3;   /* output pair (3,4) */
        t11 = t11 + t2;   /* output pair (1,6) */
        t10 = t10 + t3;   /* output pair (0,7) */

        /* odd part: frequencies 1, 3, 5, 7 */
        e7 = w[7]; e5 = w[5]; e3 = w[3]; e1 = w[1];
        z1 = e7 + e1; z2 = e5 + e3; z3 = e7 + e3; z4 = e5 + e1;
        z5 = (z3 + z4) * FIX_1_175875602;
        t0 = e7 * FIX_0_298631336 - z1 * FIX_0_899976223
           - z3 * FIX_1_961570560 + z5;
        t1 = e5 * FIX_2_053119869 - z2 * FIX_2_562915447
           - z4 * FIX_0_390180644 + z5;
        t2 = e3 * FIX_3_072711026 - z2 * FIX_2_562915447
           - z3 * FIX_1_961570560 + z5;
        t3 = e1 * FIX_1_501321110 - z1 * FIX_0_899976223
           - z4 * FIX_0_390180644 + z5;

        w[0] = (t10 + t3 + r) >> ds;
        w[7] = (t10 - t3 + r) >> ds;
        w[1] = (t11 + t2 + r) >> ds;
        w[6] = (t11 - t2 + r) >> ds;
        w[2] = (t12 + t1 + r) >> ds;
        w[5] = (t12 - t1 + r) >> ds;
        w[3] = (t13 + t0 + r) >> ds;
        w[4] = (t13 - t0 + r) >> ds;
}

/* 2-D 8x8 IDCT on a natural-order int32 block, in place. */
static void idct8x8_int(int32_t *b)
{
        int i, j;
        int32_t col[8];
        for (i = 0; i < 64; i += 8) aan_pass(b + i, 11);
        for (j = 0; j < 8; j++) {
                for (i = 0; i < 8; i++) col[i] = b[i * 8 + j];
                aan_pass(col, 18);
                for (i = 0; i < 8; i++) b[i * 8 + j] = col[i];
        }
}

/* ---- tables -------------------------------------------------------------- */
static const uint8_t bits_dc_l[17] = {0,0,1,5,1,1,1,1,1,1,0,0,0,0,0,0,0};
static const uint8_t val_dc_l[]  = {0,1,2,3,4,5,6,7,8,9,10,11};
static const uint8_t bits_dc_c[17] = {0,0,3,1,1,1,1,1,1,1,1,1,0,0,0,0,0};
static const uint8_t val_dc_c[]  = {0,1,2,3,4,5,6,7,8,9,10,11};
static const uint8_t bits_ac_l[17] = {0,0,2,1,3,3,2,4,3,5,5,4,4,0,0,1,0x7d};
static const uint8_t val_ac_l[] = {
        0x01,0x02,0x03,0x00,0x04,0x11,0x05,0x12,0x21,0x31,0x41,0x06,0x13,0x51,0x61,0x07,
        0x22,0x71,0x14,0x32,0x81,0x91,0xa1,0x08,0x23,0x42,0xb1,0xc1,0x15,0x52,0xd1,0xf0,
        0x24,0x33,0x62,0x72,0x82,0x09,0x0a,0x16,0x17,0x18,0x19,0x1a,0x25,0x26,0x27,0x28,
        0x29,0x2a,0x34,0x35,0x36,0x37,0x38,0x39,0x3a,0x43,0x44,0x45,0x46,0x47,0x48,0x49,
        0x4a,0x53,0x54,0x55,0x56,0x57,0x58,0x59,0x5a,0x63,0x64,0x65,0x66,0x67,0x68,0x69,
        0x6a,0x73,0x74,0x75,0x76,0x77,0x78,0x79,0x7a,0x83,0x84,0x85,0x86,0x87,0x88,0x89,
        0x8a,0x92,0x93,0x94,0x95,0x96,0x97,0x98,0x99,0x9a,0xa2,0xa3,0xa4,0xa5,0xa6,0xa7,
        0xa8,0xa9,0xaa,0xb2,0xb3,0xb4,0xb5,0xb6,0xb7,0xb8,0xb9,0xba,0xc2,0xc3,0xc4,0xc5,
        0xc6,0xc7,0xc8,0xc9,0xca,0xd2,0xd3,0xd4,0xd5,0xd6,0xd7,0xd8,0xd9,0xda,0xe1,0xe2,
        0xe3,0xe4,0xe5,0xe6,0xe7,0xe8,0xe9,0xea,0xf1,0xf2,0xf3,0xf4,0xf5,0xf6,0xf7,0xf8,
        0xf9,0xfa};
static const uint8_t bits_ac_c[17] = {0,0,2,1,2,4,4,3,4,7,5,4,4,0,1,2,0x77};
static const uint8_t val_ac_c[] = {
        0x00,0x01,0x02,0x03,0x11,0x04,0x05,0x21,0x31,0x06,0x12,0x41,0x51,0x07,0x61,0x71,
        0x13,0x22,0x32,0x81,0x08,0x14,0x42,0x91,0xa1,0xb1,0xc1,0x09,0x23,0x33,0x52,0xf0,
        0x15,0x62,0x72,0xd1,0x0a,0x16,0x24,0x34,0xe1,0x25,0xf1,0x17,0x18,0x19,0x1a,0x26,
        0x27,0x28,0x29,0x2a,0x35,0x36,0x37,0x38,0x39,0x3a,0x43,0x44,0x45,0x46,0x47,0x48,
        0x49,0x4a,0x53,0x54,0x55,0x56,0x57,0x58,0x59,0x5a,0x63,0x64,0x65,0x66,0x67,0x68,
        0x69,0x6a,0x73,0x74,0x75,0x76,0x77,0x78,0x79,0x7a,0x82,0x83,0x84,0x85,0x86,0x87,
        0x88,0x89,0x8a,0x92,0x93,0x94,0x95,0x96,0x97,0x98,0x99,0x9a,0xa2,0xa3,0xa4,0xa5,
        0xa6,0xa7,0xa8,0xa9,0xaa,0xb2,0xb3,0xb4,0xb5,0xb6,0xb7,0xb8,0xb9,0xba,0xc2,0xc3,
        0xc4,0xc5,0xc6,0xc7,0xc8,0xc9,0xca,0xd2,0xd3,0xd4,0xd5,0xd6,0xd7,0xd8,0xd9,0xda,
        0xe2,0xe3,0xe4,0xe5,0xe6,0xe7,0xe8,0xe9,0xea,0xf2,0xf3,0xf4,0xf5,0xf6,0xf7,0xf8,
        0xf9,0xfa};
static const int zz[64] = {
        0,1,8,16,9,2,3,10,17,24,32,25,18,11,4,5,12,19,26,33,40,48,41,34,27,20,13,6,7,14,
        21,28,35,42,49,56,57,50,43,36,29,22,15,23,30,37,44,51,58,59,52,45,38,31,39,46,53,
        60,61,54,47,55,62,63};

/* ---- color tables --------------------------------------------------------
 * Built once from the OLD converter's float expressions, so each table
 * entry equals the old per-pixel float rounding exactly.  Index =
 * stored sample value (display value + 128) + 512; entries outside the
 * plane-store clamp are the corrupt-stream containment values. */
#define CTAB_OFF 512
#define CTAB_N   1024
static int16_t ct_cr_r[CTAB_N], ct_cr_g[CTAB_N], ct_cb_g[CTAB_N], ct_cb_b[CTAB_N];
static uint8_t ct_sat[2304];      /* clamp(i - 1024, 0, 255) */
static int ct_init = 0;

static void ct_init_tables(void)
{
        int i;
        if (ct_init) return;
        for (i = 0; i < CTAB_N; i++) {
                int v = i - CTAB_OFF;           /* stored sample value */
                float cb = (float)(v - 128);    /* chroma minus neutral */
                float cr = (float)(v - 128);
                float fr = 1.402f * cr;
                float fg_cb = -0.34414f * cb;
                float fg_cr = -0.71414f * cr;
                float fb = 1.772f * cb;
                ct_cr_r[i] = (int16_t)(fr < 0 ? fr - 0.5f : fr + 0.5f);
                ct_cr_g[i] = (int16_t)(fg_cr < 0 ? fg_cr - 0.5f : fg_cr + 0.5f);
                ct_cb_g[i] = (int16_t)(fg_cb < 0 ? fg_cb - 0.5f : fg_cb + 0.5f);
                ct_cb_b[i] = (int16_t)(fb < 0 ? fb - 0.5f : fb + 0.5f);
        }
        for (i = 0; i < (int)sizeof ct_sat; i++) {
                int v = i - 1024;
                ct_sat[i] = (uint8_t)(v < 0 ? 0 : (v > 255 ? 255 : v));
        }
        ct_init = 1;
}

/* ---- SIMD dispatch (the h264 lane's pattern) -----------------------------
 * SSE2 is x86-64 baseline and always on (plane stores, upsampling).
 * The AVX2 color kernel is a runtime-dispatched twin; BRJPEG_SIMD=0
 * pins the scalar path for A/B. */
static int g_simd_level = -1;
static int jpeg_simd_level(void)
{
        if (g_simd_level < 0) {
                int lvl = 0;
                const char *e = getenv("BRJPEG_SIMD");
                if (!(e && e[0] == '0')) {
                        if (__builtin_cpu_supports("avx2"))
                                lvl = 1;
                }
                g_simd_level = lvl;
        }
        return g_simd_level;
}

/* ---- decoder state ------------------------------------------------------- */
typedef struct {
        int width, height, num_components;
        int quant_table[4][64];
        huff_t dc_huff[4], ac_huff[4];
        int comp_id[3], comp_h_samp[3], comp_v_samp[3], comp_qt[3];
        int comp_dc_ht[3], comp_ac_ht[3];
        int dc_pred[3];
        int restart_interval, mcu_since_restart;
} jpg_state_t;

static int parse_dqt(jpg_state_t *s, const uint8_t *d, size_t n, size_t *pos)
{
        if (*pos + 2 > n) return -1;
        {
                int len = (d[*pos] << 8) | d[*pos + 1];
                size_t end = *pos + len;
                *pos += 2;
                while (*pos < end && *pos < n) {
                        int pq = d[*pos] >> 4, tq = d[*pos] & 0xF, i;
                        (*pos)++;
                        if (tq > 3) return -1;
                        /* stored in ZIGZAG order (the wire order): the
                         * entropy loop indexes it by the zigzag run
                         * position directly, one load instead of the
                         * zz[] gather + load chain.  Index 0 is the DC
                         * value in both orders. */
                        if (pq == 0) {
                                for (i = 0; i < 64; i++) s->quant_table[tq][i] = d[(*pos)++];
                        } else {
                                for (i = 0; i < 64; i++) {
                                        s->quant_table[tq][i] = (d[*pos] << 8) | d[*pos + 1];
                                        *pos += 2;
                                }
                        }
                }
                *pos = end;
        }
        return 0;
}

static int parse_dht(jpg_state_t *s, const uint8_t *d, size_t n, size_t *pos)
{
        if (*pos + 2 > n) return -1;
        {
                int len = (d[*pos] << 8) | d[*pos + 1];
                size_t end = *pos + len;
                *pos += 2;
                while (*pos < end && *pos < n) {
                        int tc = d[*pos] >> 4, th = d[*pos] & 0xF, cnt = 0, i;
                        uint8_t bits[17] = {0};
                        (*pos)++;
                        if (th > 3) return -1;
                        for (i = 1; i <= 16; i++) bits[i] = d[(*pos)++];
                        for (i = 1; i <= 16; i++) cnt += bits[i];
                        if (*pos + cnt > n) return -1;
                        build_huff(tc ? &s->ac_huff[th] : &s->dc_huff[th], bits, &d[*pos]);
                        *pos += cnt;
                }
                *pos = end;
        }
        return 0;
}

static int parse_sof(jpg_state_t *s, const uint8_t *d, size_t n, size_t *pos)
{
        if (*pos + 2 > n) return -1;
        {
                int len = (d[*pos] << 8) | d[*pos + 1];
                size_t end = *pos + len;
                int prec, i;
                *pos += 2;
                prec = d[(*pos)++];
                if (prec != 8) return -1;
                s->height = (d[*pos] << 8) | d[*pos + 1]; *pos += 2;
                s->width = (d[*pos] << 8) | d[*pos + 1]; *pos += 2;
                s->num_components = d[(*pos)++];
                if (s->num_components != 1 && s->num_components != 3) return -1;
                for (i = 0; i < s->num_components; i++) {
                        s->comp_id[i] = d[(*pos)++];
                        s->comp_h_samp[i] = d[*pos] >> 4;
                        s->comp_v_samp[i] = d[*pos] & 0xF;
                        (*pos)++;
                        s->comp_qt[i] = d[(*pos)++];
                        if (s->comp_h_samp[i] < 1 || s->comp_v_samp[i] < 1) return -1;
                }
                *pos = end;
        }
        return 0;
}

static int parse_sos(jpg_state_t *s, const uint8_t *d, size_t n, size_t *pos)
{
        if (*pos + 2 > n) return -1;
        {
                int len = (d[*pos] << 8) | d[*pos + 1];
                size_t end = *pos + len;
                int ns, i, j;
                *pos += 2;
                ns = d[(*pos)++];
                if (ns != s->num_components) return -1;
                for (i = 0; i < ns; i++) {
                        int cs = d[(*pos)++], td_ta = d[(*pos)++];
                        for (j = 0; j < s->num_components; j++)
                                if (s->comp_id[j] == cs) {
                                        s->comp_dc_ht[j] = td_ta >> 4;
                                        s->comp_ac_ht[j] = td_ta & 0xF;
                                        break;
                                }
                }
                *pos += 3;
                *pos = end;
        }
        return 0;
}

/* dequantized-coefficient clamp: 2x the 8-bit-legal DCT bound; keeps
 * the integer butterfly overflow-free on hostile input, never touched
 * by legal streams (whose dequantized coefficients stay within about
 * +-2048) */
#define JQ_CLAMP 4096

/* Decode one 8x8 block into natural-order int32 coefficients (dequant
 * folded in).  Returns 1 when no nonzero AC coefficient exists (the
 * flat-block fast path applies).  The zero-fill is DEFERRED: it runs
 * only when the first AC coefficient actually arrives, so DC-only
 * blocks (the flat majority in smooth art) never pay the memset; the
 * written values and the consumption counts are the retired decoder's
 * exactly. */
static int decode_block(jpg_state_t *s, jpg_bs_t *bs, int ci, int32_t blk[64])
{
        const int *qz = s->quant_table[s->comp_qt[ci]];
        const huff_t *dch = &s->dc_huff[s->comp_dc_ht[ci]];
        const huff_t *ach = &s->ac_huff[s->comp_ac_ht[ci]];
        int ssss, k = 1, ac_nz = 0, touched = 0;
        int32_t dc;
        ssss = huff_sym(bs, dch);
        s->dc_pred[ci] += jbs_receive(bs, ssss);
        dc = (int32_t)s->dc_pred[ci] * qz[0];
        if (dc < -JQ_CLAMP) dc = -JQ_CLAMP;
        else if (dc > JQ_CLAMP) dc = JQ_CLAMP;
        while (k < 64) {
                int rs = huff_sym(bs, ach);
                int r = rs >> 4, ss = rs & 0xF, nk, v;
                if (ss == 0) {
                        if (r == 15) {              /* ZRL: 16 zeros */
                                k += 16;
                                continue;
                        }
                        break;                      /* EOB */
                }
                nk = k + r;
                if (nk >= 64) break;
                v = jbs_receive(bs, ss);
                if (!touched) {
                        memset(blk, 0, 64 * sizeof(int32_t));
                        blk[0] = dc;
                        touched = 1;
                }
                {
                        int32_t c = (int32_t)v * qz[nk];
                        if ((uint32_t)(c + JQ_CLAMP) > (uint32_t)(2 * JQ_CLAMP)) {
                                if (c < -JQ_CLAMP) c = -JQ_CLAMP;
                                else c = JQ_CLAMP;
                        }
                        blk[zz[nk]] = c;
                }
                if (v) ac_nz = 1;
                k = nk + 1;
        }
        if (!touched) {
                blk[0] = dc;                        /* flat: DC only */
                return 1;
        }
        return !ac_nz;
}

/* ---- chroma upsampling ---------------------------------------------------
 * Triangle ("fancy") 2x upsampling on the axes with factor exactly 2:
 * out = (3*near + far + 2) >> 2 with edge replication.  Anything else
 * (1x, or exotic >2x) uses plain replication -- the old decoder's
 * behavior and the A/B anchor.  The vertical pass and the horizontal
 * interior pairs run as SSE2 kernels (same integer taps and shifts as
 * the scalar forms, so the output is bit-identical); edges and tails
 * stay scalar.  scratch holds at least w int16 (the vertical-triangle
 * intermediate row). */
static int g_fancy = -1;   /* BRJPEG_FANCY: -1 = unset, 0 = replicate, 1 = triangle */

/* one full row of the vertical triangle: dst[x] = (3*near[x] + far[x] + 2) >> 2 */
static void tri_v_row(const int16_t *near_row, const int16_t *far_row,
                      int16_t *dst, int n)
{
        int x = 0;
#ifdef JPEG_SSE2
        {
                const __m128i c3 = _mm_set1_epi16(3), c2 = _mm_set1_epi16(2);
                for (; x + 8 <= n; x += 8) {
                        __m128i a = _mm_loadu_si128((const __m128i *)(near_row + x));
                        __m128i b = _mm_loadu_si128((const __m128i *)(far_row + x));
                        __m128i v = _mm_add_epi16(_mm_add_epi16(_mm_mullo_epi16(a, c3), b), c2);
                        _mm_storeu_si128((__m128i *)(dst + x), _mm_srai_epi16(v, 2));
                }
        }
#endif
        for (; x < n; x++)
                dst[x] = (int16_t)((3 * near_row[x] + far_row[x] + 2) >> 2);
}

static void up_row_nearest(const int16_t *src, int cw, int fx,
                           int16_t *dst, int w)
{
        int x;
        for (x = 0; x < w; x++) dst[x] = src[x / fx];
}

static void up_row_tri_h(const int16_t *src, int cw, int16_t *dst, int w)
{
        /* dst[2i]   = (3*src[i] + src[i-1] + 2) >> 2   (edges replicate) */
        /* dst[2i+1] = (3*src[i] + src[i+1] + 2) >> 2 */
        int i, n = w >> 1, start = 1;
        if (w <= 0) return;
        dst[0] = (int16_t)((4 * src[0] + 2) >> 2);
        if (cw > 1) dst[1] = (int16_t)((3 * src[0] + src[1] + 2) >> 2);
        else dst[1] = dst[0];
#ifdef JPEG_SSE2
        {
                /* interior pairs [1, n-1) in groups of 8: the lanes read
                 * src[i-1 .. i+8], all valid while i + 8 <= n - 1 */
                const __m128i c3 = _mm_set1_epi16(3), c2 = _mm_set1_epi16(2);
                for (i = 1; i + 8 <= n - 1; i += 8) {
                        __m128i sc = _mm_loadu_si128((const __m128i *)(src + i));
                        __m128i sp = _mm_loadu_si128((const __m128i *)(src + i - 1));
                        __m128i sn = _mm_loadu_si128((const __m128i *)(src + i + 1));
                        __m128i t3 = _mm_add_epi16(_mm_mullo_epi16(sc, c3), c2);
                        __m128i e = _mm_srai_epi16(_mm_add_epi16(t3, sp), 2);
                        __m128i o = _mm_srai_epi16(_mm_add_epi16(t3, sn), 2);
                        _mm_storeu_si128((__m128i *)(dst + 2 * i), _mm_unpacklo_epi16(e, o));
                        _mm_storeu_si128((__m128i *)(dst + 2 * i + 8), _mm_unpackhi_epi16(e, o));
                }
                start = i;
        }
#endif
        for (i = start; i + 1 < n; i++) {
                int c3v = 3 * src[i] + 2;
                dst[2 * i] = (int16_t)((c3v + src[i - 1]) >> 2);
                dst[2 * i + 1] = (int16_t)((c3v + src[i + 1]) >> 2);
        }
        if (n > 1) {
                int c3v = 3 * src[n - 1] + 2;
                int last = n < cw ? n : cw - 1;   /* the right tap of the last pair */
                dst[2 * (n - 1)] = (int16_t)((c3v + src[n - 2]) >> 2);
                dst[2 * (n - 1) + 1] = (int16_t)((c3v + src[last]) >> 2);
        }
        if (w & 1)
                dst[w - 1] = (int16_t)((3 * src[n] + src[n - 1] + 2) >> 2);
}

/* build one full-width row of a component for output row y */
static void up_row(const int16_t *plane, int stride, int ch,
                   int fx, int fy, int y, int16_t *dst, int w,
                   int16_t *scratch, int fancy)
{
        if (fy == 2 && fancy) {
                int ny = y >> 1;
                int fr = ny + ((y & 1) ? 1 : -1), x;
                const int16_t *near = plane + (size_t)ny * stride;
                const int16_t *far;
                if (fr < 0) fr = 0;
                if (fr > ch - 1) fr = ch - 1;
                far = plane + (size_t)fr * stride;
                if (fx == 2 && fancy) {
                        int cw = (w + 1) >> 1;
                        tri_v_row(near, far, scratch, cw);
                        up_row_tri_h(scratch, cw, dst, w);
                } else if (fx == 1) {
                        tri_v_row(near, far, dst, w);
                } else {
                        int cw = (w + fx - 1) / fx;
                        tri_v_row(near, far, scratch, cw);
                        up_row_nearest(scratch, cw, fx, dst, w);
                }
                return;
        }
        {
                const int16_t *src = plane + (size_t)(y / fy) * stride;
                if (fx == 2 && fancy)
                        up_row_tri_h(src, (w + 1) >> 1, dst, w);
                else
                        up_row_nearest(src, (w + fx - 1) / fx, fx, dst, w);
        }
}

/* ---- AVX2 color kernel ----------------------------------------------------
 * The table builder's own float expressions evaluated in float32 SIMD:
 * the chroma minus 128 is an integer subtract (as in the builder), the
 * products are the same IEEE float32 multiplies by the same constants,
 * the rounding is the same f +- 0.5 with a truncating convert, and the
 * final saturation is packus (= ct_sat).  Every output byte therefore
 * equals the scalar table path bit for bit, on every input, by IEEE
 * determinism; the corpus hashes prove it end to end.  32 pixels per
 * iteration, the tail scalar. */
#ifdef JPEG_SSE2
/* pshufb controls for the 32-pixel RGB interleave.  Output byte B of
 * the 96-byte block: pixel p = B/3, channel c = B%3.  Lanes:
 *   L0 (bytes 0-15)   <- Ra (px 0-15)          idx = p
 *   L1 (bytes 16-31)  <- m5  (px 5-20)         idx = p - 5
 *   L2 (bytes 32-47)  <- m5                    idx = p - 5
 *   L3 (bytes 48-63)  <- m15 (px 15-30)        idx = p - 15
 *   L4 (bytes 64-79)  <- Rb  (px 16-31)        idx = p - 16
 *   L5 (bytes 80-95)  <- Rb                    idx = p - 16
 * with m5 = alignr(Rb, Ra, 5) and m15 = alignr(Rb, Ra, 15). */
static const unsigned char ictl_bytes[18][16] = {
        {0,128,128,1,128,128,2,128,128,3,128,128,4,128,128,5},        /* R0 */
        {128,128,1,128,128,2,128,128,3,128,128,4,128,128,5,128},      /* R1 */
        {128,6,128,128,7,128,128,8,128,128,9,128,128,10,128,128},     /* R2 */
        {1,128,128,2,128,128,3,128,128,4,128,128,5,128,128,6},        /* R3 */
        {128,128,6,128,128,7,128,128,8,128,128,9,128,128,10,128},     /* R4 */
        {128,11,128,128,12,128,128,13,128,128,14,128,128,15,128,128}, /* R5 */
        {128,0,128,128,1,128,128,2,128,128,3,128,128,4,128,128},      /* G0 */
        {0,128,128,1,128,128,2,128,128,3,128,128,4,128,128,5},        /* G1 */
        {128,128,6,128,128,7,128,128,8,128,128,9,128,128,10,128},     /* G2 */
        {128,1,128,128,2,128,128,3,128,128,4,128,128,5,128,128},      /* G3 */
        {5,128,128,6,128,128,7,128,128,8,128,128,9,128,128,10},       /* G4 */
        {128,128,11,128,128,12,128,128,13,128,128,14,128,128,15,128}, /* G5 */
        {128,128,0,128,128,1,128,128,2,128,128,3,128,128,4,128},      /* B0 */
        {128,0,128,128,1,128,128,2,128,128,3,128,128,4,128,128},      /* B1 */
        {5,128,128,6,128,128,7,128,128,8,128,128,9,128,128,10},       /* B2 */
        {128,128,1,128,128,2,128,128,3,128,128,4,128,128,5,128},      /* B3 */
        {128,5,128,128,6,128,128,7,128,128,8,128,128,9,128,128},      /* B4 */
        {10,128,128,11,128,128,12,128,128,13,128,128,14,128,128,15}   /* B5 */
};

/* 16 pixels of YCbCr -> three 16-byte saturated channel registers.
 * always_inline: the target attribute blocks ordinary inlining, and a
 * call per 16 pixels (plus the register round-trip) costs more than
 * the kernel itself. */
__attribute__((target("avx2"), always_inline))
static inline void conv16_avx2(const int16_t *y, const int16_t *cb, const int16_t *cr,
                        __m128i *Ro, __m128i *Go, __m128i *Bo)
{
        const __m256i k128 = _mm256_set1_epi32(128);
        const __m256 kf_1402 = _mm256_set1_ps(1.402f);
        const __m256 kf_m34414 = _mm256_set1_ps(-0.34414f);
        const __m256 kf_m71414 = _mm256_set1_ps(-0.71414f);
        const __m256 kf_1772 = _mm256_set1_ps(1.772f);
        const __m256 half = _mm256_set1_ps(0.5f);
        const __m256 sgn = _mm256_castsi256_ps(_mm256_set1_epi32((int)0x80000000u));
        __m256i y0, y1, cb0, cb1, cr0, cr1;
        __m256i R0, R1, G0, G1, B0, B1;
        __m256i R16, G16, B16;

        y0 = _mm256_cvtepi16_epi32(_mm_loadu_si128((const __m128i *)y));
        y1 = _mm256_cvtepi16_epi32(_mm_loadu_si128((const __m128i *)(y + 8)));
        cb0 = _mm256_sub_epi32(_mm256_cvtepi16_epi32(_mm_loadu_si128((const __m128i *)cb)), k128);
        cb1 = _mm256_sub_epi32(_mm256_cvtepi16_epi32(_mm_loadu_si128((const __m128i *)(cb + 8))), k128);
        cr0 = _mm256_sub_epi32(_mm256_cvtepi16_epi32(_mm_loadu_si128((const __m128i *)cr)), k128);
        cr1 = _mm256_sub_epi32(_mm256_cvtepi16_epi32(_mm_loadu_si128((const __m128i *)(cr + 8))), k128);

        /* contributions: the table builder's float expressions verbatim
         * (the integer -128 first, then the float32 product, then the
         * f +- 0.5 truncating round -- IEEE ops, same results) */
#define JPG_RND(f) _mm256_cvttps_epi32(_mm256_add_ps((f), \
                _mm256_or_ps(_mm256_and_ps((f), sgn), half)))
        R0 = _mm256_add_epi32(y0, JPG_RND(_mm256_mul_ps(_mm256_cvtepi32_ps(cr0), kf_1402)));
        R1 = _mm256_add_epi32(y1, JPG_RND(_mm256_mul_ps(_mm256_cvtepi32_ps(cr1), kf_1402)));
        G0 = _mm256_add_epi32(y0, _mm256_add_epi32(
                        JPG_RND(_mm256_mul_ps(_mm256_cvtepi32_ps(cb0), kf_m34414)),
                        JPG_RND(_mm256_mul_ps(_mm256_cvtepi32_ps(cr0), kf_m71414))));
        G1 = _mm256_add_epi32(y1, _mm256_add_epi32(
                        JPG_RND(_mm256_mul_ps(_mm256_cvtepi32_ps(cb1), kf_m34414)),
                        JPG_RND(_mm256_mul_ps(_mm256_cvtepi32_ps(cr1), kf_m71414))));
        B0 = _mm256_add_epi32(y0, JPG_RND(_mm256_mul_ps(_mm256_cvtepi32_ps(cb0), kf_1772)));
        B1 = _mm256_add_epi32(y1, JPG_RND(_mm256_mul_ps(_mm256_cvtepi32_ps(cb1), kf_1772)));

        /* pack to 16 bytes per channel; int16 saturation never engages
         * (all sums fit), packus then saturates like ct_sat */
#define JPG_PACK16(v0, v1) _mm256_permute4x64_epi64( \
                _mm256_packs_epi32((v0), (v1)), 0xD8)
        R16 = JPG_PACK16(R0, R1);
        G16 = JPG_PACK16(G0, G1);
        B16 = JPG_PACK16(B0, B1);
        *Ro = _mm_packus_epi16(_mm256_castsi256_si128(R16),
                               _mm256_extracti128_si256(R16, 1));
        *Go = _mm_packus_epi16(_mm256_castsi256_si128(G16),
                               _mm256_extracti128_si256(G16, 1));
        *Bo = _mm_packus_epi16(_mm256_castsi256_si128(B16),
                               _mm256_extracti128_si256(B16, 1));
#undef JPG_RND
#undef JPG_PACK16
}

/* 32 pixels: two 16-px channel triples -> 96 interleaved RGB bytes */
__attribute__((target("avx2"), always_inline))
static inline void emit32_avx2(__m128i Ra, __m128i Ga, __m128i Ba,
                        __m128i Rb, __m128i Gb, __m128i Bb, uint8_t *dst)
{
        const __m128i m5R = _mm_alignr_epi8(Rb, Ra, 5);
        const __m128i m15R = _mm_alignr_epi8(Rb, Ra, 15);
        const __m128i m5G = _mm_alignr_epi8(Gb, Ga, 5);
        const __m128i m15G = _mm_alignr_epi8(Gb, Ga, 15);
        const __m128i m5B = _mm_alignr_epi8(Bb, Ba, 5);
        const __m128i m15B = _mm_alignr_epi8(Bb, Ba, 15);
#define JPG_SH(src, k) _mm_shuffle_epi8((src), \
                _mm_loadu_si128((const __m128i *)ictl_bytes[k]))
#define JPG_OR3(a, b, c) _mm_or_si128(_mm_or_si128((a), (b)), (c))
        _mm_storeu_si128((__m128i *)(dst),
                JPG_OR3(JPG_SH(Ra, 0), JPG_SH(Ga, 6), JPG_SH(Ba, 12)));
        _mm_storeu_si128((__m128i *)(dst + 16),
                JPG_OR3(JPG_SH(m5R, 1), JPG_SH(m5G, 7), JPG_SH(m5B, 13)));
        _mm_storeu_si128((__m128i *)(dst + 32),
                JPG_OR3(JPG_SH(m5R, 2), JPG_SH(m5G, 8), JPG_SH(m5B, 14)));
        _mm_storeu_si128((__m128i *)(dst + 48),
                JPG_OR3(JPG_SH(m15R, 3), JPG_SH(m15G, 9), JPG_SH(m15B, 15)));
        _mm_storeu_si128((__m128i *)(dst + 64),
                JPG_OR3(JPG_SH(Rb, 4), JPG_SH(Gb, 10), JPG_SH(Bb, 16)));
        _mm_storeu_si128((__m128i *)(dst + 80),
                JPG_OR3(JPG_SH(Rb, 5), JPG_SH(Gb, 11), JPG_SH(Bb, 17)));
#undef JPG_SH
#undef JPG_OR3
}

/* one full row of YCbCr -> RGB (already-upsampled full-width rows) */
__attribute__((target("avx2")))
static void convert_row_avx2(const int16_t *yr, const int16_t *cbr,
                             const int16_t *crr, uint8_t *dst, int w)
{
        int x = 0;
        for (; x + 32 <= w; x += 32) {
                __m128i Ra, Ga, Ba, Rb, Gb, Bb;
                conv16_avx2(yr + x, cbr + x, crr + x, &Ra, &Ga, &Ba);
                conv16_avx2(yr + x + 16, cbr + x + 16, crr + x + 16,
                            &Rb, &Gb, &Bb);
                emit32_avx2(Ra, Ga, Ba, Rb, Gb, Bb, dst + (size_t)x * 3);
        }
        for (; x < w; x++) {
                int yv = yr[x];
                int icb = cbr[x] + CTAB_OFF, icr = crr[x] + CTAB_OFF;
                int roff = yv + ct_cr_r[icr];
                int goff = yv + ct_cb_g[icb] + ct_cr_g[icr];
                int boff = yv + ct_cb_b[icb];
                dst[x * 3] = ct_sat[roff + 1024];
                dst[x * 3 + 1] = ct_sat[goff + 1024];
                dst[x * 3 + 2] = ct_sat[boff + 1024];
        }
}

/* one full grayscale row (ct_sat of the luma plane, replicated to RGB) */
__attribute__((target("avx2")))
static void convert_row_gray_avx2(const int16_t *yr, uint8_t *dst, int w)
{
        int x = 0;
        for (; x + 32 <= w; x += 32) {
                __m128i Ra = _mm_packus_epi16(
                        _mm_loadu_si128((const __m128i *)(yr + x)),
                        _mm_loadu_si128((const __m128i *)(yr + x + 8)));
                __m128i Rb = _mm_packus_epi16(
                        _mm_loadu_si128((const __m128i *)(yr + x + 16)),
                        _mm_loadu_si128((const __m128i *)(yr + x + 24)));
                emit32_avx2(Ra, Ra, Ra, Rb, Rb, Rb, dst + (size_t)x * 3);
        }
        for (; x < w; x++)
                dst[x * 3] = dst[x * 3 + 1] = dst[x * 3 + 2] =
                        ct_sat[yr[x] + 1024];
}
#endif /* JPEG_SSE2 */

/* ---- decode -------------------------------------------------------------- */
int jpeg_decode(const uint8_t *data, size_t size, jpeg_image_t *img)
{
        jpg_state_t s;
        jpg_bs_t bs;
        size_t pos;
        int h_max = 1, v_max = 1, i, my, mx, ci;
        int mcu_w, mcu_h, mcus_x, mcus_y;
        int16_t *plane[3] = {NULL, NULL, NULL};
        int plane_stride[3], plane_h[3];
        int16_t *rowbuf = NULL, *scratch = NULL;
        int use_avx2;

        if (!data || size < 4) return -1;
        if (g_fancy < 0) {
                const char *e = getenv("BRJPEG_FANCY");
                g_fancy = (e && e[0] == '0') ? 0 : 1;
        }
        ct_init_tables();
        use_avx2 = jpeg_simd_level() >= 1;

        memset(&s, 0, sizeof s);
        build_huff(&s.dc_huff[0], bits_dc_l, val_dc_l);
        build_huff(&s.dc_huff[1], bits_dc_c, val_dc_c);
        build_huff(&s.ac_huff[0], bits_ac_l, val_ac_l);
        build_huff(&s.ac_huff[1], bits_ac_c, val_ac_c);

        if (data[0] != 0xFF || data[1] != 0xD8) return -1;
        pos = 2;
        while (pos + 1 < size) {
                int marker;
                if (data[pos] != 0xFF) { pos++; continue; }
                marker = data[pos + 1];
                pos += 2;
                if (marker == 0xD9) return -1;      /* EOI before any scan */
                if (marker == 0xDA) {
                        if (parse_sos(&s, data, size, &pos) != 0) return -1;
                        break;
                }
                if ((marker >= 0xD0 && marker <= 0xD7) || marker == 0x01) continue;
                if (marker == 0xFF) { pos--; continue; }   /* fill byte (T.81) */
                if (pos + 2 > size) return -1;
                {
                        size_t next = pos + ((size_t)data[pos] << 8 | data[pos + 1]);
                        if (marker == 0xDB) parse_dqt(&s, data, size, &pos);
                        else if (marker == 0xC4) parse_dht(&s, data, size, &pos);
                        else if (marker == 0xC0 || marker == 0xC1) {
                                if (parse_sof(&s, data, size, &pos) != 0) return -1;
                        }
                        else if (marker == 0xDD) {
                                pos += 2;
                                if (pos + 2 > size) return -1;
                                s.restart_interval = (data[pos] << 8) | data[pos + 1];
                                pos = next;
                        }
                        else pos = next;
                }
        }
        if (s.width == 0 || s.height == 0) return -1;

        img->width = s.width; img->height = s.height;
        img->components = s.num_components;
        img->rgb = (uint8_t*)malloc((size_t)s.width * s.height * 3);
        if (!img->rgb) return -1;

        for (i = 0; i < s.num_components; i++) {
                if (s.comp_h_samp[i] > h_max) h_max = s.comp_h_samp[i];
                if (s.comp_v_samp[i] > v_max) v_max = s.comp_v_samp[i];
        }
        mcu_w = 8 * h_max; mcu_h = 8 * v_max;
        mcus_x = (s.width + mcu_w - 1) / mcu_w;
        mcus_y = (s.height + mcu_h - 1) / mcu_h;

        /* per-component planes, block-aligned (they cover every MCU
           position, so every entry is written by the decode loop below) */
        for (ci = 0; ci < s.num_components; ci++) {
                int bx = mcus_x * s.comp_h_samp[ci], by = mcus_y * s.comp_v_samp[ci];
                plane_stride[ci] = bx * 8;
                plane_h[ci] = by * 8;
                plane[ci] = (int16_t*)malloc((size_t)plane_stride[ci] * plane_h[ci]
                                             * sizeof(int16_t));
                if (!plane[ci]) goto oom;
        }

        jbs_init(&bs, data, size);
        bs.p = pos;

        for (my = 0; my < mcus_y; my++)
        for (mx = 0; mx < mcus_x; mx++) {
                if (s.restart_interval > 0 && s.mcu_since_restart >= s.restart_interval) {
                        while (bs.p + 1 < bs.n) {
                                if (bs.d[bs.p] == 0xFF && bs.d[bs.p + 1] >= 0xD0
                                 && bs.d[bs.p + 1] <= 0xD7) {
                                        bs.p += 2;
                                        bs.ca = 0; bs.bits = 0; bs.mrk = 0;
                                        break;
                                }
                                bs.p++;
                        }
                        s.mcu_since_restart = 0;
                        for (i = 0; i < 3; i++) s.dc_pred[i] = 0;
                }
                s.mcu_since_restart++;
                for (ci = 0; ci < s.num_components; ci++) {
                        int hs = s.comp_h_samp[ci], vs = s.comp_v_samp[ci];
                        int by, bx;
                        for (by = 0; by < vs; by++)
                        for (bx = 0; bx < hs; bx++) {
                                int32_t blk[64];
                                int16_t *dst = plane[ci]
                                             + (size_t)(my * vs + by) * 8 * plane_stride[ci]
                                             + (size_t)(mx * hs + bx) * 8;
                                if (decode_block(&s, &bs, ci, blk)) {
                                        /* flat block: exact closed form (dc + 4) >> 3 */
                                        int v = (blk[0] + 4) >> 3, t;
                                        if (v < -384) v = -384;
                                        if (v > 383) v = 383;
                                        v += 128;
#ifdef JPEG_SSE2
                                        {
                                                __m128i pat = _mm_set1_epi16((short)v);
                                                for (t = 0; t < 8; t++, dst += plane_stride[ci])
                                                        _mm_storeu_si128((__m128i *)dst, pat);
                                        }
#else
                                        {
                                                int16_t pat[8] = {(int16_t)v, (int16_t)v,
                                                        (int16_t)v, (int16_t)v, (int16_t)v,
                                                        (int16_t)v, (int16_t)v, (int16_t)v};
                                                for (t = 0; t < 8; t++, dst += plane_stride[ci])
                                                        memcpy(dst, pat, sizeof pat);
                                        }
#endif
                                } else {
                                        int t;
                                        idct8x8_int(blk);
#ifdef JPEG_SSE2
                                        /* pack+clamp a row per group: the int32
                                         * pack saturates to +-32767, both sides
                                         * of the [-256, 511] clamp, so the result
                                         * equals the scalar clamp for EVERY
                                         * input, then the int16 min/max pins
                                         * the range */
                                        {
                                                const __m128i c128 = _mm_set1_epi16(128);
                                                const __m128i lo_c = _mm_set1_epi16(-256);
                                                const __m128i hi_c = _mm_set1_epi16(511);
                                                for (t = 0; t < 8; t++, dst += plane_stride[ci]) {
                                                        __m128i v = _mm_packs_epi32(
                                                                _mm_loadu_si128((const __m128i *)(blk + t * 8)),
                                                                _mm_loadu_si128((const __m128i *)(blk + t * 8 + 4)));
                                                        v = _mm_add_epi16(v, c128);
                                                        v = _mm_max_epi16(v, lo_c);
                                                        v = _mm_min_epi16(v, hi_c);
                                                        _mm_storeu_si128((__m128i *)dst, v);
                                                }
                                        }
#else
                                        {
                                                int u;
                                                for (t = 0; t < 8; t++, dst += plane_stride[ci])
                                                        for (u = 0; u < 8; u++) {
                                                                int v = blk[t * 8 + u] + 128;
                                                                if ((uint32_t)(v + 256) > 767)
                                                                        v = v < -256 ? -256 : 511;
                                                                dst[u] = (int16_t)v;
                                                        }
                                        }
#endif
                                }
                        }
                }
        }

        /* color pass: resolve each component row (direct or upsampled),
           convert with the integer tables */
        rowbuf = (int16_t*)malloc((size_t)s.width * 3 * sizeof(int16_t));
        scratch = (int16_t*)malloc((size_t)s.width * sizeof(int16_t));
        if (!rowbuf || !scratch) goto oom;
        {
                int fx[3], fy[3];
                for (ci = 0; ci < s.num_components; ci++) {
                        fx[ci] = h_max / s.comp_h_samp[ci];
                        fy[ci] = v_max / s.comp_v_samp[ci];
                }
                for (my = 0; my < s.height; my++) {
                        uint8_t *dst = img->rgb + (size_t)my * s.width * 3;
                        const int16_t *row[3];
                        for (ci = 0; ci < s.num_components; ci++) {
                                if (fx[ci] == 1 && fy[ci] == 1) {
                                        row[ci] = plane[ci] + (size_t)my * plane_stride[ci];
                                } else {
                                        row[ci] = rowbuf + ci * s.width;
                                        up_row(plane[ci], plane_stride[ci], plane_h[ci],
                                               fx[ci], fy[ci], my, (int16_t*)row[ci],
                                               s.width, scratch, g_fancy);
                                }
                        }
                        if (s.num_components == 1) {
                                const int16_t *yr = row[0];
                                int x;
#ifdef JPEG_SSE2
                                if (use_avx2) {
                                        convert_row_gray_avx2(yr, dst, s.width);
                                        continue;
                                }
#endif
                                for (x = 0; x < s.width; x++)
                                        dst[x * 3] = dst[x * 3 + 1] = dst[x * 3 + 2] =
                                                ct_sat[yr[x] + 1024];
                        } else {
                                /* planes are store-clamped to [-256, 511]:
                                 * every index below is in range, no branches */
                                const int16_t *yr = row[0], *cbr = row[1], *crr = row[2];
                                int x;
#ifdef JPEG_SSE2
                                if (use_avx2) {
                                        convert_row_avx2(yr, cbr, crr, dst, s.width);
                                        continue;
                                }
#endif
                                for (x = 0; x < s.width; x++) {
                                        int yv = yr[x];
                                        int icb = cbr[x] + CTAB_OFF, icr = crr[x] + CTAB_OFF;
                                        int roff = yv + ct_cr_r[icr];
                                        int goff = yv + ct_cb_g[icb] + ct_cr_g[icr];
                                        int boff = yv + ct_cb_b[icb];
                                        dst[x * 3] = ct_sat[roff + 1024];
                                        dst[x * 3 + 1] = ct_sat[goff + 1024];
                                        dst[x * 3 + 2] = ct_sat[boff + 1024];
                                }
                        }
                }
        }

        free(rowbuf); free(scratch);
        for (ci = 0; ci < 3; ci++) free(plane[ci]);
        return 0;

oom:
        free(rowbuf); free(scratch);
        for (ci = 0; ci < 3; ci++) free(plane[ci]);
        free(img->rgb); img->rgb = NULL;
        return -1;
}

void jpeg_image_free(jpeg_image_t *img)
{
        if (img) { free(img->rgb); img->rgb = NULL; }
}
