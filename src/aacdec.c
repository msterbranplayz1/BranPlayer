/* aacdec.c - AAC-LC decoder, clean-room implementation from ISO/IEC
 * 14496-3:2009 (MPEG-4 Audio, Subpart 4 General Audio). No code derived
 * from any other implementation; the only normative data embedded are:
 *   - Huffman codebooks: aac_tables.h, verified byte-identical to the
 *     spec's Tables 4.A.1 - 4.A.12 (scalefactor book + 11 spectral books)
 *   - scalefactor band tables: spec Tables 4.129 - 4.141
 *   - TNS limits: spec Tables 4.156 / 4.157
 * Kaiser-Bessel-derived windows are COMPUTED at init from the spec formula
 * (4.6.11.3.2), not embedded.
 *
 * Tools implemented (all per spec syntax + decode pseudo-code):
 *   SCE / CPE (common_window, ms_mask) / LFE / DSE / FIL / END elements,
 *   section_data, scale_factor_data (three independent DPCM chains; the
 *   first noise energy of a channel is 9-bit PCM per Table 4.53),
 *   spectral_data (mixed-radix tuple mapping, sign bits, cb11 escapes),
 *   pulse_data, TNS (Levinson lattice + all-pole filter), PNS (spec-free
 *   RNG choice: 16-bit xorshift), M/S stereo, intensity stereo,
 *   filterbank with all four window sequences (EIGHT_SHORT composite
 *   anchored at (N_l-N_s)/4 = 448 within the 2048 frame, per 4.6.11.3.3),
 *   per-window 2/N IMDCT normalization, output scale 1/32768.
 *
 * IMDCT engine: the naive cos-matrix form (O(N^2) MACs, an 8 MiB table
 * streamed once per channel-frame) is replaced by an FFT factorization
 * derived from the SAME spec kernel via Euler's identity:
 *   y[n] = Re{ e^{j(pi/N)(n+n0)} * sum_k X[k] e^{j(2pi/N)(n+n0)k} },
 *   n0 = N/4 + 1/2;  with m = (n + N/4) mod N, u = n+n0 = m + 1/2:
 *   sum_k X[k] e^{j(2pi/N) u k} = (length-N DFT, + sign, no 1/N)
 *       of the pre-twiddled zero-padded sequence X[k]*e^{j pi k/N},
 *   post-twiddle e^{j(pi(n+1/2)/N + pi/4)}.
 * Verified against the naive kernel in float64 to 5.6e-13 relative
 * (scripts/aac_imdct_proto.py) and in float32 by the C unit test
 * (scripts/aac_imdct_test.c). BRAN_NO_AACFFT=1 selects the original
 * naive twin (its 8 MiB table is then built lazily). The iterative
 * radix-2 FFT below is written from the DFT definition only.
 *
 * Frame layout notes (all derived from the spec text):
 *   EIGHT_SHORT: short j covers z[448+128j, 448+128j+256).
 *   LONG_START : [left(prev shape) 1024 | unity 448 | short-right 128 | 0 448]
 *   LONG_STOP  : [0 448 | short-left 128 | unity 448 | long-right 1024]
 *   Output = z[0:1024) + previous frame's z[1024:2048).*/
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdint.h>
#include "aacdec.h"
#include "aac_tables.h"

#define AAC_MAX_CHANNELS 8
#define AAC_MAX_SFB      64
#define AAC_MAX_GROUPS   8
#define AAC_SF_OFFSET    100
#define AAC_NOISE_OFFSET 90
#define AAC_OUT_SCALE    (1.0f / 32768.0f)

/* ------------------------------------------------------------------ */
/* spec Tables 4.129-4.141: scalefactor band offsets                    */
/* index by sampling-frequency index (0=96000 ... 11=8000)             */
static const uint16_t sfb_long_96k[]  = {0,4,8,12,16,20,24,28,32,36,40,44,48,52,56,64,72,80,88,96,108,120,132,144,156,172,188,212,240,276,320,384,448,512,576,640,704,768,832,896,960,1024};
static const uint16_t sfb_long_88k[]  = {0,4,8,12,16,20,24,28,32,36,40,44,48,52,56,64,72,80,88,96,108,120,132,144,156,172,188,212,240,276,320,384,448,512,576,640,704,768,832,896,960,1024};
static const uint16_t sfb_long_64k[]  = {0,4,8,12,16,20,24,28,32,36,40,44,48,52,56,64,72,80,88,100,112,124,140,156,172,192,216,240,268,304,344,384,424,464,504,544,584,624,664,704,744,784,824,864,904,944,984,1024};
static const uint16_t sfb_long_48k[]  = {0,4,8,12,16,20,24,28,32,36,40,48,56,64,72,80,88,96,108,120,132,144,160,176,196,216,240,264,292,320,352,384,416,448,480,512,544,576,608,640,672,704,736,768,800,832,864,896,928,1024};
static const uint16_t sfb_long_44k[]  = {0,4,8,12,16,20,24,28,32,36,40,48,56,64,72,80,88,96,108,120,132,144,160,176,196,216,240,264,292,320,352,384,416,448,480,512,544,576,608,640,672,704,736,768,800,832,864,896,928,1024};
static const uint16_t sfb_long_32k[]  = {0,4,8,12,16,20,24,28,32,36,40,48,56,64,72,80,88,96,108,120,132,144,160,176,196,216,240,264,292,320,352,384,416,448,480,512,544,576,608,640,672,704,736,768,800,832,864,896,928,960,992,1024};
static const uint16_t sfb_long_24k[]  = {0,4,8,12,16,20,24,28,32,36,40,44,52,60,68,76,84,92,100,108,116,124,136,148,160,172,188,204,220,240,260,284,308,336,364,396,432,468,508,552,600,652,704,768,832,896,960,1024};
static const uint16_t sfb_long_22k[]  = {0,4,8,12,16,20,24,28,32,36,40,44,52,60,68,76,84,92,100,108,116,124,136,148,160,172,188,204,220,240,260,284,308,336,364,396,432,468,508,552,600,652,704,768,832,896,960,1024};
static const uint16_t sfb_long_16k[]  = {0,8,16,24,32,40,48,56,64,72,80,88,100,112,124,136,148,160,172,184,196,212,228,244,260,280,300,320,344,368,396,424,456,492,532,572,616,664,716,772,832,896,960,1024};
static const uint16_t sfb_long_12k[]  = {0,8,16,24,32,40,48,56,64,72,80,88,100,112,124,136,148,160,172,184,196,212,228,244,260,280,300,320,344,368,396,424,456,492,532,572,616,664,716,772,832,896,960,1024};
static const uint16_t sfb_long_11k[]  = {0,8,16,24,32,40,48,56,64,72,80,88,100,112,124,136,148,160,172,184,196,212,228,244,260,280,300,320,344,368,396,424,456,492,532,572,616,664,716,772,832,896,960,1024};
static const uint16_t sfb_long_8k[]   = {0,12,24,36,48,60,72,84,96,108,120,132,144,156,172,188,204,220,236,252,268,288,308,328,348,372,396,420,448,476,508,544,580,620,664,712,764,820,880,944,1024};

static const uint16_t sfb_short_96k[] = {0,4,8,12,16,20,24,32,40,48,64,92,128};
static const uint16_t sfb_short_88k[] = {0,4,8,12,16,20,24,32,40,48,64,92,128};
static const uint16_t sfb_short_64k[] = {0,4,8,12,16,20,24,32,40,48,64,92,128};
static const uint16_t sfb_short_48k[] = {0,4,8,12,16,20,28,36,44,56,68,80,96,112,128};
static const uint16_t sfb_short_44k[] = {0,4,8,12,16,20,28,36,44,56,68,80,96,112,128};
static const uint16_t sfb_short_32k[] = {0,4,8,12,16,20,28,36,44,56,68,80,96,112,128};
static const uint16_t sfb_short_24k[] = {0,4,8,12,16,20,24,28,36,44,52,64,76,92,108,128};
static const uint16_t sfb_short_22k[] = {0,4,8,12,16,20,24,28,36,44,52,64,76,92,108,128};
static const uint16_t sfb_short_16k[] = {0,4,8,12,16,20,24,28,32,40,48,60,72,88,108,128};
static const uint16_t sfb_short_12k[] = {0,4,8,12,16,20,24,28,32,40,48,60,72,88,108,128};
static const uint16_t sfb_short_11k[] = {0,4,8,12,16,20,24,28,32,40,48,60,72,88,108,128};
static const uint16_t sfb_short_8k[]  = {0,4,8,12,16,20,24,28,36,44,52,60,72,88,108,128};

static const uint16_t *sfb_long_tab[12]  = {sfb_long_96k,sfb_long_88k,sfb_long_64k,sfb_long_48k,sfb_long_44k,sfb_long_32k,sfb_long_24k,sfb_long_22k,sfb_long_16k,sfb_long_12k,sfb_long_11k,sfb_long_8k};
static const uint16_t *sfb_short_tab[12] = {sfb_short_96k,sfb_short_88k,sfb_short_64k,sfb_short_48k,sfb_short_44k,sfb_short_32k,sfb_short_24k,sfb_short_22k,sfb_short_16k,sfb_short_12k,sfb_short_11k,sfb_short_8k};
static const int sfb_long_bands[12]  = {41,41,47,49,49,51,47,47,43,43,43,40};
static const int sfb_short_bands[12] = {12,12,12,14,14,14,15,15,15,15,15,15};

/* spec Table 4.157 (AAC-LC, no PQF filterbank) */
static const uint8_t tns_max_bands_long[12]  = {31,31,34,40,42,51,46,46,42,42,42,39};
static const uint8_t tns_max_bands_short[12] = {9,9,10,14,14,14,14,14,14,14,14,14};
#define TNS_MAX_ORDER_LONG  12
#define TNS_MAX_ORDER_SHORT 7

/* spec Table 4.151 codebook parameters */
static const struct { int u, dim, lav; } cb_param[12] = {
    {0,0,0},
    {0,4,1},{0,4,1},{1,4,2},{1,4,2},{0,2,4},{0,2,4},
    {1,2,7},{1,2,7},{1,2,12},{1,2,12},{1,2,16},
};

static const int sr_from_index[16] = {
    96000,88200,64000,48000,44100,32000,24000,22050,
    16000,12000,11025,8000,7350,0,0,0
};

/* ------------------------------------------------------------------ */
/* Huffman decode trees (built once from the spec-verified tables)     */
typedef struct {
    int16_t left[8192];   /* child on 0 bit (-1 = none) */
    int16_t right[8192];  /* child on 1 bit */
    int16_t sym[8192];    /* symbol if leaf (-1 = internal) */
    int nnode;
} huff_tree_t;

static huff_tree_t huff_trees[12]; /* [0]=sf book, [1..11]=spectral books */
static int huff_ready = 0;

static uint32_t book_code(int b, int i) {
    switch (b) {
    case 0:  return aac_sf_codes[i];
    case 1:  return aac_codes1[i];  case 2:  return aac_codes2[i];
    case 3:  return aac_codes3[i];  case 4:  return aac_codes4[i];
    case 5:  return aac_codes5[i];  case 6:  return aac_codes6[i];
    case 7:  return aac_codes7[i];  case 8:  return aac_codes8[i];
    case 9:  return aac_codes9[i];  case 10: return aac_codes10[i];
    case 11: return aac_codes11[i];
    }
    return 0;
}
static const uint8_t *book_bits(int b) {
    switch (b) {
    case 0: return aac_sf_bits;
    case 1: return aac_bits1; case 2: return aac_bits2; case 3: return aac_bits3;
    case 4: return aac_bits4; case 5: return aac_bits5; case 6: return aac_bits6;
    case 7: return aac_bits7; case 8: return aac_bits8; case 9: return aac_bits9;
    case 10: return aac_bits10; case 11: return aac_bits11;
    }
    return 0;
}
static int book_size(int b) {
    switch (b) {
    case 0: return 121;
    case 1: case 2: case 3: case 4: case 5: case 6: return 81;
    case 7: case 8: return 64;
    case 9: case 10: return 169;
    case 11: return 289;
    }
    return 0;
}

static void huff_build(void) {
    for (int b = 0; b < 12; b++) {
        huff_tree_t *t = &huff_trees[b];
        const uint8_t *bits = book_bits(b);
        int n = book_size(b);
        memset(t->left, -1, sizeof t->left);
        memset(t->right, -1, sizeof t->right);
        memset(t->sym, -1, sizeof t->sym);
        t->nnode = 1;              /* node 0 = root */
        for (int i = 0; i < n; i++) {
            int cur = 0;
            for (int k = bits[i] - 1; k >= 0; k--) {
                int bit = (int)((book_code(b, i) >> k) & 1);
                int16_t *child = bit ? &t->right[cur] : &t->left[cur];
                if (*child < 0) {
                    *child = (int16_t)t->nnode;
                    t->nnode++;
                }
                cur = *child;
            }
            t->sym[cur] = (int16_t)i;
        }
    }
    huff_ready = 1;
}

/* ------------------------------------------------------------------ */
/* bit reader                                                          */
typedef struct {
    const uint8_t *d;
    size_t size;
    size_t pos;      /* bit position */
} br_t;

static void br_init(br_t *b, const uint8_t *d, size_t n) { b->d = d; b->size = n; b->pos = 0; }
static int br_bit(br_t *b) {
    if (b->pos >= b->size * 8) return 0;
    int v = (b->d[b->pos >> 3] >> (7 - (b->pos & 7))) & 1;
    b->pos++;
    return v;
}
static uint32_t br_get(br_t *b, int n) {
    uint32_t v = 0;
    while (n--) v = (v << 1) | (uint32_t)br_bit(b);
    return v;
}
static size_t br_left(const br_t *b) {
    size_t total = b->size * 8;
    return b->pos < total ? total - b->pos : 0;
}
static void br_align(br_t *b) {
    if (b->pos & 7) b->pos += 8 - (b->pos & 7);
}
static int br_huff(br_t *b, int book) {
    const huff_tree_t *t = &huff_trees[book];
    int cur = 0;
    while (br_left(b)) {
        cur = br_bit(b) ? t->right[cur] : t->left[cur];
        if (cur < 0) return -1;
        if (t->sym[cur] >= 0) return t->sym[cur];
    }
    return -1;
}

/* ------------------------------------------------------------------ */
/* windows + IMDCT tables                                              */
static float kbd_long[2048], kbd_short[256];
static float win_sine_long[2048], win_sine_short[256];
static float *imdtc_long = NULL;   /* [n][k], 2048x1024 (naive twin only) */
static float *imdct_short = NULL;  /* [n][k], 256x128   (naive twin only) */

/* ------------------------------------------------------------------ */
/* FFT-based IMDCT (default engine). One plan per transform size.      */
typedef struct {
    int    N;
    float *tw_re, *tw_im;     /* [N/2] e^{+j 2pi t / N} */
    float *pre_re, *pre_im;  /* [N/2] e^{+j pi k / N} */
    float *post_re, *post_im;/* [N] e^{+j (pi(n+1/2)/N + pi/4)} */
} aac_fft_t;
static aac_fft_t fft_long, fft_short;  /* N = 2048 / 256 */
static int aac_use_fft = -1;           /* -1 = env not probed yet */

static int aac_fft_enabled(void) {
    if (aac_use_fft < 0)
        aac_use_fft = getenv("BRAN_NO_AACFFT") ? 0 : 1;
    return aac_use_fft;
}

/* iterative radix-2 DFT with + sign (sum a_k e^{+j 2pi m k / N}),
 * in place, natural output order; twiddles e^{+j2pi t / N} shared
 * across stages via W_ln^t = tw[t * (N/ln)]. Written from the DFT
 * definition (Gauss Cooley-Tukey factorization). */
static void fft_pos(float *re, float *im, const aac_fft_t *F) {
    int N = F->N;
    for (int i = 1, j = 0; i < N; i++) {   /* bit-reversal permutation */
        int bit = N >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j |= bit;
        if (i < j) {
            float t;
            t = re[i]; re[i] = re[j]; re[j] = t;
            t = im[i]; im[i] = im[j]; im[j] = t;
        }
    }
    for (int ln = 2; ln <= N; ln <<= 1) {
        int half = ln >> 1, step = N / ln;
        for (int s = 0; s < N; s += ln) {
            const float *twr = F->tw_re, *twi = F->tw_im;
            for (int t = 0; t < half; t++) {
                int ti = t * step;
                float wr = twr[ti], wi = twi[ti];
                int a = s + t, b = a + half;
                float vr = re[b] * wr - im[b] * wi;
                float vi = re[b] * wi + im[b] * wr;
                re[b] = re[a] - vr;
                im[b] = im[a] - vi;
                re[a] += vr;
                im[a] += vi;
            }
        }
    }
}

static void fft_plan_init(aac_fft_t *F, int N) {
    F->N = N;
    F->tw_re = malloc(sizeof(float) * (N / 2));
    F->tw_im = malloc(sizeof(float) * (N / 2));
    F->pre_re = malloc(sizeof(float) * (N / 2));
    F->pre_im = malloc(sizeof(float) * (N / 2));
    F->post_re = malloc(sizeof(float) * N);
    F->post_im = malloc(sizeof(float) * N);
    for (int t = 0; t < N / 2; t++) {
        double a = 2.0 * M_PI * t / N;
        F->tw_re[t] = (float)cos(a);
        F->tw_im[t] = (float)sin(a);
    }
    for (int k = 0; k < N / 2; k++) {
        double a = M_PI * k / N;
        F->pre_re[k] = (float)cos(a);
        F->pre_im[k] = (float)sin(a);
    }
    for (int n = 0; n < N; n++) {
        double a = M_PI * (2.0 * n + 1.0) / (2.0 * N) + M_PI / 4.0;
        F->post_re[n] = (float)cos(a);
        F->post_im[n] = (float)sin(a);
    }
}

/* fast IMDCT, N-point: X has N/2 coefficients, y gets N samples,
 * scaled by 2/N exactly like the naive kernel. */
static void imdct_fast(const float *X, float *y, const aac_fft_t *F) {
    int N = F->N, M = N / 2;
    float re[2048], im[2048];
    for (int k = 0; k < M; k++) {
        re[k] = X[k] * F->pre_re[k];
        im[k] = X[k] * F->pre_im[k];
    }
    memset(re + M, 0, sizeof(float) * (N - M));
    memset(im + M, 0, sizeof(float) * (N - M));
    fft_pos(re, im, F);
    for (int n = 0; n < N; n++) {
        int m = (n + N / 4) & (N - 1);
        y[n] = (re[m] * F->post_re[n] - im[m] * F->post_im[n])
               * (2.0f / (float)N);
    }
}

/* modified Bessel I0 by series (spec 4.6.11.3.2 definition) */
static double bessel_i0(double x) {
    /* I0(x) = sum_{k>=0} (x^2/4)^k / (k!)^2  (spec 4.6.11.3.2) */
    double sum = 1.0, term = 1.0, xx = x * x / 4.0;
    for (int k = 1; k < 200; k++) {
        term *= xx / ((double)k * (double)k);
        sum += term;
        if (term < 1e-18 * sum) break;
    }
    return sum;
}

/* KBD window (spec 4.6.11.3.2): W'(n) = I0(pi*a*sqrt(1-((n-N/4)/(N/4))^2)),
 * left half = sqrt(cumsum(W')/sum(W')), window = [left, left reversed]. */
static void kbd_make(float *w, int N, double alpha) {
    int half = N / 2, quarter = N / 4;
    double *wp = malloc(sizeof(double) * half);
    double csum = 0.0;
    for (int n = 0; n < half; n++) {
        double t = (double)(n - quarter) / (double)quarter;
        double arg = 1.0 - t * t;
        wp[n] = (arg > 0.0) ? bessel_i0(M_PI * alpha * sqrt(arg)) : 1.0;
        csum += wp[n];
    }
    double run = 0.0;
    for (int n = 0; n < half; n++) {
        run += wp[n];
        w[n] = (float)sqrt(run / csum);
        w[N - 1 - n] = w[n];
    }
    free(wp);
}

static float *pow4_3 = NULL;   /* [0..POW4_3_MAX] (float)pow(|q|,4/3) */
#define POW4_3_MAX 8206        /* 8191 (cb11 escape max) + 15 (pulse amp) */

/* naive cos-matrix tables (8 MiB) -- only for the BRAN_NO_AACFFT twin */
static void ensure_naive_tables(void) {
    if (imdtc_long) return;
    imdtc_long = malloc(sizeof(float) * 2048 * 1024);
    imdct_short = malloc(sizeof(float) * 256 * 128);
    /* spec 4.6.11.3.1: x_n = sum_k X_k cos(2*pi/N*(n+n0)*(k+0.5)),
     * n0 = (N/2+1)/2 */
    for (int n = 0; n < 2048; n++)
        for (int k = 0; k < 1024; k++)
            imdtc_long[n * 1024 + k] =
                (float)cos(2.0 * M_PI / 2048.0 * (n + 512.5) * (k + 0.5));
    for (int n = 0; n < 256; n++)
        for (int k = 0; k < 128; k++)
            imdct_short[n * 128 + k] =
                (float)cos(2.0 * M_PI / 256.0 * (n + 64.5) * (k + 0.5));
}

static void tables_init(void) {
    if (fft_long.tw_re) {                 /* already initialized */
        if (!aac_fft_enabled()) ensure_naive_tables();
        return;
    }
    for (int n = 0; n < 2048; n++) win_sine_long[n] = (float)sin(M_PI * (2.0 * n + 1.0) / 4096.0);
    for (int n = 0; n < 256; n++)  win_sine_short[n] = (float)sin(M_PI * (2.0 * n + 1.0) / 512.0);
    kbd_make(kbd_long, 2048, 4.0);
    kbd_make(kbd_short, 256, 6.0);

    /* inverse-quant power table: same doubles, same casts as the
     * per-coefficient pow() it replaces -> bit-identical results */
    pow4_3 = malloc(sizeof(float) * (POW4_3_MAX + 1));
    for (int q = 0; q <= POW4_3_MAX; q++)
        pow4_3[q] = (float)pow((double)q, 4.0 / 3.0);

    fft_plan_init(&fft_long, 2048);
    fft_plan_init(&fft_short, 256);
    if (!aac_fft_enabled()) ensure_naive_tables();
}

/* ------------------------------------------------------------------ */
/* decoder state                                                       */
typedef struct {
    float prev_tail[1024];   /* z[1024:2048] of previous frame */
    int  prev_tail_valid;
    int  prev_shape;         /* window_shape of previous frame */
    int  first;
} chan_synth_t;

struct aacdec_t {
    int sr_index;
    int sample_rate;
    int channels;            /* from ASC channelConfiguration (informational) */
    chan_synth_t synth[AAC_MAX_CHANNELS];
    int out_ch;              /* channels produced by last frame */
    uint32_t rng;            /* PNS stream state (shared, one
                                * chain for the whole decoder; see
                                * pns_rand) */
    /* PNS unit-vector store (left channel of a CPE), for coupled noise */
    float pns_unit[8][64][128];
    int   pns_unit_len[8][64];
    /* libc-cut: persistent per-frame scratch. The old path did a
     * 32KB float malloc + a per-frame output malloc + 2 frees EVERY
     * frame (43/s on the audio thread / the whole-file bg predecode
     * at open = thousands of alloc pairs; pure heap churn). Both
     * buffers live here now: chbuf is the float channel scratch,
     * pcmring is a 4-deep output ring (all current consumers copy or
     * fwrite the PCM synchronously before the next decode -- depth 4
     * gives 3 frames of slack for any future lookahead; callers that
     * free see persistent=1 and skip the free). One decoder = one
     * owning thread (bg decode / export each own theirs), so no
     * cross-thread hazard. */
    float chbuf[AAC_MAX_CHANNELS * 1024];
    int16_t pcmring[4][AAC_MAX_CHANNELS * 1024];
    unsigned pcmring_next;
};

/* PNS RNG (spec 4.6.13.3: "a suitable random number generator" --
 * non-normative). the stream the reference decoder family
 * produces, derived clean-room from its DECODE OUTPUT (forward-MDCT
 * recovery of every PNS band: 1166/1166 bands reproduced exactly):
 * one shared uint32 chain, s = s*1664525 + 1013904223 (mod 2^32),
 * element value (int32)s >> 20 (integers in [-2048, 2047]), consumed
 * per element in decode order. The / clean-room xorshift
 * produced an equally valid but different noise realization -- the
 * residual 0.998-0.99998 correlations on PNS-bearing files. */
static inline float pns_rand(aacdec_t *d) {
    d->rng = d->rng * 1664525u + 1013904223u;
    return (float)((int32_t)d->rng >> 20);
}

/* ------------------------------------------------------------------ */
/* per-channel element data                                            */
typedef struct {
    int wseq, shape, max_sfb;
    int sr_hint;              /* sampling-rate index for band tables */
    int num_groups;
    int groups[8][8];        /* window indices per group */
    int group_len[8];
    int sfb_cb[8][AAC_MAX_SFB];   /* [group][sfb] */
    int sf[8][AAC_MAX_SFB];       /* scalefactor (raw) */
    int noise_nrg[8][AAC_MAX_SFB];
    int is_pos[8][AAC_MAX_SFB];
    int pulse_present;
    int pulse_start_sfb;
    int pulse_off[4], pulse_amp[4];
    int pulse_num;
    int tns_present;
    int tns_n_filt[8];
    int tns_filt_len[8][4], tns_order[8][4], tns_dir[8][4];
    int tns_cres[8], tns_ccomp[8][4];
    int tns_coef[8][4][20];
} ics_t;

static int read_ics_info(br_t *br, ics_t *c, int sr_index) {
    br_get(br, 1);              /* ics_reserved */
    c->wseq = (int)br_get(br, 2);
    c->shape = (int)br_get(br, 1);
    if (c->wseq == 2) {
        c->max_sfb = (int)br_get(br, 4);
        uint32_t grp = br_get(br, 7);
        c->num_groups = 1;
        c->groups[0][0] = 0;
        c->group_len[0] = 1;
        for (int i = 0; i < 7; i++) {
            int bit = (int)((grp >> (6 - i)) & 1);
            if (bit) { c->groups[c->num_groups - 1][c->group_len[c->num_groups - 1]++] = i + 1; }
            else { c->num_groups++; c->group_len[c->num_groups - 1] = 1; c->groups[c->num_groups - 1][0] = i + 1; }
        }
    } else {
        c->max_sfb = (int)br_get(br, 6);
        if (br_get(br, 1)) return -1;   /* predictor data: not in LC */
        c->num_groups = 1;
        c->groups[0][0] = 0;
        c->group_len[0] = 1;
    }
    (void)sr_index;
    return 0;
}

/* section_data (spec Table 4.52) */
static int read_sections(br_t *br, ics_t *c) {
    int esc = (c->wseq == 2) ? 7 : 31;
    int lbits = (c->wseq == 2) ? 3 : 5;
    for (int g = 0; g < c->num_groups; g++) {
        int band = 0;
        while (band < c->max_sfb) {
            int cb = (int)br_get(br, 4);
            if (cb == 12) return -1;
            int len = 0;
            do {
                int incr = (int)br_get(br, lbits);
                len += incr;
                if (incr != esc) break;
            } while (1);
            if (band + len > c->max_sfb) return -1;
            for (int i = band; i < band + len; i++) c->sfb_cb[g][i] = cb;
            band += len;
        }
    }
    return 0;
}

/* scale_factor_data (spec Table 4.53): three DPCM chains; the FIRST
 * noise energy of the channel is 9-bit PCM. */
static void read_scalefactors(br_t *br, ics_t *c, int global_gain) {
    /* the noise DPCM chain is anchored at the channel's
     * global_gain: first = P9 + gg - 346 (derived clean-room from the
     * reference decode output: per-band level regression over 1166
     * bands, exact to 0.01 quarter-bit steps; the earlier -256 anchor
 * under-shifted every chain by gg-90 and the "+5 level
     * calibration" was absorbing part of that error); later values
     * are DPCM on that. */
    int sf = global_gain, noise = 0, ispos = 0;
    int noise_pcm = 1;
    for (int g = 0; g < c->num_groups; g++) {
        for (int sfb = 0; sfb < c->max_sfb; sfb++) {
            int cb = c->sfb_cb[g][sfb];
            c->sf[g][sfb] = 0;
            c->noise_nrg[g][sfb] = 0;
            c->is_pos[g][sfb] = 0;
            if (cb == 0) continue;
            if (cb == 14 || cb == 15) {
                ispos += br_huff(br, 0) - 60;
                c->is_pos[g][sfb] = ispos;
            } else if (cb == 13) {
                if (noise_pcm) { noise_pcm = 0;
                    noise = (int)br_get(br, 9) + global_gain - 346; }
                else noise += br_huff(br, 0) - 60;
                c->noise_nrg[g][sfb] = noise;
            } else {
                sf += br_huff(br, 0) - 60;
                c->sf[g][sfb] = sf;
            }
        }
    }
}

/* tns_data (spec Table 4.54 + 4.155) */
static void read_tns(br_t *br, ics_t *c) {
    int shortwin = (c->wseq == 2);
    int nfb = shortwin ? 1 : 2, lb = shortwin ? 4 : 6, ob = shortwin ? 3 : 5;
    int nw = shortwin ? 8 : 1;
    for (int w = 0; w < nw; w++) {
        c->tns_n_filt[w] = (int)br_get(br, nfb);
        int cres = 0;
        if (c->tns_n_filt[w]) cres = (int)br_get(br, 1);
        c->tns_cres[w] = cres;
        for (int f = 0; f < c->tns_n_filt[w]; f++) {
            c->tns_filt_len[w][f] = (int)br_get(br, lb);
            c->tns_order[w][f] = (int)br_get(br, ob);
            c->tns_dir[w][f] = 0;
            c->tns_ccomp[w][f] = 0;
            if (c->tns_order[w][f]) {
                c->tns_dir[w][f] = (int)br_get(br, 1);
                c->tns_ccomp[w][f] = (int)br_get(br, 1);
                int width = cres + 3 - c->tns_ccomp[w][f];
                for (int i = 0; i < c->tns_order[w][f]; i++)
                    c->tns_coef[w][f][i] = (int)br_get(br, width);
            }
        }
    }
}

/* mixed-radix index -> tuple (spec 4.6.1.3.2) */
static void idx_to_tuple(int idx, int cb, int *out) {
    int u = cb_param[cb].u, dim = cb_param[cb].dim, lav = cb_param[cb].lav;
    int mod = u ? lav + 1 : 2 * lav + 1;
    int off = u ? 0 : lav;
    if (dim == 4) {
        out[0] = idx / (mod * mod * mod) - off; idx -= (out[0] + off) * mod * mod * mod;
        out[1] = idx / (mod * mod) - off;       idx -= (out[1] + off) * mod * mod;
        out[2] = idx / mod - off;               idx -= (out[2] + off) * mod;
        out[3] = idx - off;
    } else {
        out[0] = idx / mod - off; idx -= (out[0] + off) * mod;
        out[1] = idx - off;
    }
}

/* spectral_data (spec Table 4.56): order (group, sfb, window, bin) */
static int read_spectral(br_t *br, ics_t *c, int sr_index, int16_t xq[8][1024]) {
    const uint16_t *sfb = (c->wseq == 2) ? sfb_short_tab[sr_index] : sfb_long_tab[sr_index];
    int width = (c->wseq == 2) ? 128 : 1024;
    for (int g = 0; g < c->num_groups; g++) {
        for (int sfb_i = 0; sfb_i < c->max_sfb; sfb_i++) {
            int cb = c->sfb_cb[g][sfb_i];
            if (cb == 0 || cb >= 13) continue;   /* zero / noise / intensity */
            int u = cb_param[cb].u, dim = cb_param[cb].dim;
            int lo = sfb[sfb_i], hi = sfb[sfb_i + 1];
            for (int wi = 0; wi < c->group_len[g]; wi++) {
                int w = c->groups[g][wi];
                int pos = lo;
                while (pos < hi) {
                    int idx = br_huff(br, cb);
                    if (idx < 0) return -1;
                    int v[4];
                    idx_to_tuple(idx, cb, v);
                    int sign[4] = {0, 0, 0, 0};
                    if (u)
                        for (int j = 0; j < dim; j++)
                            if (v[j] != 0) sign[j] = br_bit(br);
                    if (cb == 11)
                        for (int j = 0; j < dim; j++)
                            if (v[j] == 16) {
                                int nesc = 0;
                                while (br_bit(br)) nesc++;
                                uint32_t word = br_get(br, nesc + 4);
                                v[j] = (int)((1u << (nesc + 4)) + word);
                            }
                    for (int j = 0; j < dim; j++) {
                        if (sign[j]) v[j] = -v[j];
                        if (pos < hi) { xq[w][pos] = (int16_t)v[j]; pos++; }
                    }
                }
            }
        }
    }
    (void)width;
    return 0;
}

/* ------------------------------------------------------------------ */
/* tools                                                               */

/* pulse_data (spec 4.6.2.3.2): adjust quantized coefficients, long
 * windows only, first group/window. */
static void apply_pulse(ics_t *c, int sr_index, int16_t xq[8][1024]) {
    if (!c->pulse_present) return;
    const uint16_t *sfb = sfb_long_tab[sr_index];
    int nsfb = sfb_long_bands[sr_index];
    int start = c->pulse_start_sfb < nsfb ? c->pulse_start_sfb : 0;
    int k = sfb[start];
    for (int j = 0; j <= c->pulse_num; j++) {
        k += c->pulse_off[j];
        if (k < 0 || k >= 1024) continue;
        if (xq[0][k] > 0)      xq[0][k] = (int16_t)(xq[0][k] + c->pulse_amp[j]);
        else if (xq[0][k] < 0) xq[0][k] = (int16_t)(xq[0][k] - c->pulse_amp[j]);
    }
}

/* inverse quantization + rescale + PNS fill.
 * x = sign(q)*|q|^(4/3) * 2^((sf-100)/4);  PNS bands get a unit random
 * vector scaled by 2^(0.25*noise_nrg). store_units: remember unit vectors
 * (CPE left channel); use_stored: reuse stored vectors where couple_mask
 * is set (spec 4.6.13.3: same random vector in both channels when both
 * use PNS in a band and ms_used is set). */
static void dequant_pns(aacdec_t *d, ics_t *c, int sr_index,
                        int16_t xq[8][1024], float spec[8][1024],
                        int store_units, const int *couple_mask) {
    const uint16_t *sfb = (c->wseq == 2) ? sfb_short_tab[sr_index] : sfb_long_tab[sr_index];
    int width = (c->wseq == 2) ? 128 : 1024;
    int nwin = (c->wseq == 2) ? 8 : 1;
    for (int w = 0; w < nwin; w++) memset(spec[w], 0, sizeof(float) * width);
    if (store_units)
        memset(d->pns_unit_len, 0, sizeof d->pns_unit_len);
    for (int g = 0; g < c->num_groups; g++) {
        for (int sfb_i = 0; sfb_i < c->max_sfb; sfb_i++) {
            int cb = c->sfb_cb[g][sfb_i];
            int lo = sfb[sfb_i], hi = sfb[sfb_i + 1];
            if (cb == 0) continue;
            if (cb == 13) {
                /* oracle-exact PNS. The transmitted noise energy
                 * (first = P9 + gg - 346, then DPCM -- see
                 * read_scalefactors) gives the per-band amplitude
                 * 2^(0.25*nrg); the element values are the shared
                 * stream's (pns_rand), and the band is normalized to
                 * the amplitude: v *= amp / sqrt(sum(v^2) + 1e-15f).
                 * Coupled bands (both channels PNS + ms_used) reuse
                 * the partner channel's FINAL band values plus a
                 * +-1/256 dither (bit 15 of the stream state) and
                 * re-normalize to their own amplitude. Every constant
                 * derived clean-room from the reference decode output
                 * (1166/1166 bands exact). */
                float amp =
                    (float)pow(2.0, 0.25 * (double)c->noise_nrg[g][sfb_i]);
                int n = hi - lo;
                if (n > 1024) n = 1024;   /* any scalefactor band */
                for (int wi = 0; wi < c->group_len[g]; wi++) {
                    int w = c->groups[g][wi];
                    int couple = couple_mask && couple_mask[w * 64 + sfb_i];
                    if (couple && d->pns_unit_len[w][sfb_i] > 0) {
                        /* partner values (final, amplitude-scaled) */
                        int m = d->pns_unit_len[w][sfb_i];
                        float dest[128];
                        float e = 1e-15f;
                        for (int i = 0; i < n; i++) {
                            float dv = pns_rand(d);   /* stream advances */
                            float dth = ((int32_t)d->rng >> 15 & 1)
                                            ? (1.0f / 256.0f)
                                            : -(1.0f / 256.0f);
                            dest[i] = d->pns_unit[w][sfb_i][i < m ? i : m - 1]
                                      + dth;
                            e += dest[i] * dest[i];
                            (void)dv;
                        }
                        float norm = (float)sqrt((double)e);
                        for (int i = 0; i < n; i++)
                            spec[w][lo + i] = dest[i] * (amp / norm);
                        continue;
                    }
                    float vec[1024];
                    float e = 1e-15f;
                    for (int i = 0; i < n; i++) {
                        vec[i] = pns_rand(d);
                        e += vec[i] * vec[i];
                    }
                    float norm = (float)sqrt((double)e);
                    if (norm < 1e-20f) {
                        for (int i = 0; i < n; i++) vec[i] = 1.0f;
                        norm = (float)sqrt((double)n);
                    }
                    float sc = amp / norm;
                    for (int i = 0; i < n; i++)
                        spec[w][lo + i] = vec[i] * sc;
                    if (store_units) {
                        int m = n > 128 ? 128 : n;
                        d->pns_unit_len[w][sfb_i] = m;
                        for (int i = 0; i < m; i++)
                            d->pns_unit[w][sfb_i][i] = vec[i] * sc;
                    }
                }
                continue;
            }
            if (cb >= 14) continue;
            float gain = (float)pow(2.0, (c->sf[g][sfb_i] - AAC_SF_OFFSET) / 4.0);
            for (int wi = 0; wi < c->group_len[g]; wi++) {
                int w = c->groups[g][wi];
                for (int i = lo; i < hi; i++) {
                    int q = xq[w][i];
                    /* pow4_3 table holds the exact same (float)pow values
                     * as the per-coefficient call it replaces */
                    float mag = (q >= 0)
                        ? (q <= POW4_3_MAX ? pow4_3[q]
                                           : (float)pow((double)q, 4.0 / 3.0))
                        : (q >= -POW4_3_MAX ? pow4_3[-q]
                                            : (float)pow(-(double)q, 4.0 / 3.0));
                    spec[w][i] = (q < 0 ? -mag : mag) * gain;
                }
            }
        }
    }
}

/* M/S stereo (spec 4.6.8.1.3): L' = L+R, R' = L-R (unnormalized). */
static void apply_ms(ics_t *cl, ics_t *cr, float sl[8][1024], float sr_[8][1024],
                     int ms_mask_present, int ms_used[8][AAC_MAX_SFB]) {
    ics_t *c = cl;
    /* band table follows the window sequence (EIGHT_SHORT
     * walks the short bands, width 128 per window). */
    const uint16_t *sfb = (c->wseq == 2) ? sfb_short_tab[c->sr_hint]
                                         : sfb_long_tab[c->sr_hint];
    for (int g = 0; g < c->num_groups; g++)
        for (int sfb_i = 0; sfb_i < c->max_sfb; sfb_i++) {
            int cbl = cl->sfb_cb[g][sfb_i], cbr = cr->sfb_cb[g][sfb_i];
            if (cbr == 14 || cbr == 15) continue;       /* intensity */
            if (cbl == 13 || cbr == 13) continue;       /* PNS */
            /* ms_mask_present 0 = NO M/S ANYWHERE (the encoder sent
             * true L/R). The old code fell through to the sum/diff
             * here, "reconstructing" L+R / L-R from true L/R -- every
             * band ~doubled and cross-mixed (the audio-cuts-in-and-out
             * class: files whose encoder picks mask 0 on frames where
             * M/S gives no coding gain; every earlier calibration file
             * used mask 1, so the path sat latent). */
            if (ms_mask_present == 0) continue;
            if (ms_mask_present == 1 && !ms_used[g][sfb_i]) continue;
            int lo = sfb[sfb_i], hi = sfb[sfb_i + 1];
            for (int wi = 0; wi < c->group_len[g]; wi++) {
                int w = c->groups[g][wi];
                for (int i = lo; i < hi; i++) {
                    float l = sl[w][i], r = sr_[w][i];
                    sl[w][i] = l + r;
                    sr_[w][i] = l - r;
                }
            }
        }
}

/* intensity stereo (spec 4.6.8.2.3): r = scale * l. */
static void apply_intensity(ics_t *cl, ics_t *cr, float sl[8][1024], float sr_[8][1024],
                            int ms_mask_present, int ms_used[8][AAC_MAX_SFB]) {
    ics_t *c = cl;
    /* band table follows the window sequence (short frames
     * use the short bands). */
    const uint16_t *sfb = (c->wseq == 2) ? sfb_short_tab[c->sr_hint]
                                         : sfb_long_tab[c->sr_hint];
    for (int g = 0; g < c->num_groups; g++)
        for (int sfb_i = 0; sfb_i < c->max_sfb; sfb_i++) {
            int cbr = cr->sfb_cb[g][sfb_i];
            if (cbr != 14 && cbr != 15) continue;
            int is_sign = (cbr == 15) ? 1 : -1;
            int invert = 1;
            if (ms_mask_present == 1 && ms_used[g][sfb_i]) invert = -1;
            float scale = is_sign * invert *
                (float)pow(0.5, 0.25 * cr->is_pos[g][sfb_i]);
            int lo = sfb[sfb_i], hi = sfb[sfb_i + 1];
            for (int wi = 0; wi < c->group_len[g]; wi++) {
                int w = c->groups[g][wi];
                for (int i = lo; i < hi; i++) sr_[w][i] = scale * sl[w][i];
            }
        }
}

/* TNS (spec 4.6.9.3): decode filter coefficients and apply all-pole
 * filtering to the target band region of each window. */
static void tns_decode_coef(const int *coef, int cres, int ccomp, int order,
                            float lpc[21]) {
    int bits = cres + 3;
    int res2 = bits - ccomp;
    int s_mask = (res2 == 2) ? 0x2 : (res2 == 3) ? 0x4 : 0x8;
    int n_mask = (res2 == 2) ? ~0x3 : (res2 == 3) ? ~0x7 : ~0xf;
    float k[20];
    double iqfac = ((1 << (bits - 1)) - 0.5) / (M_PI / 2.0);
    double iqfac_m = ((1 << (bits - 1)) + 0.5) / (M_PI / 2.0);
    for (int i = 0; i < order; i++) {
        int t = (coef[i] & s_mask) ? (coef[i] | n_mask) : coef[i];
        k[i] = (float)sin(t / (t >= 0 ? iqfac : iqfac_m));
    }
    float a[21], b[21];
    a[0] = 1.0f;
    for (int m = 1; m <= order; m++) {
        for (int i = 1; i < m; i++) b[i] = a[i] + k[m - 1] * a[m - i];
        for (int i = 1; i < m; i++) a[i] = b[i];
        a[m] = k[m - 1];
    }
    lpc[0] = 1.0f;
    for (int i = 1; i <= order; i++) lpc[i] = a[i];
}

static void apply_tns(ics_t *c, int sr_index, float spec[8][1024]) {
    if (!c->tns_present) return;
    int shortwin = (c->wseq == 2);
    const uint16_t *sfb = shortwin ? sfb_short_tab[sr_index] : sfb_long_tab[sr_index];
    int nsfb = shortwin ? sfb_short_bands[sr_index] : sfb_long_bands[sr_index];
    int max_bands = shortwin ? tns_max_bands_short[sr_index] : tns_max_bands_long[sr_index];
    int max_order = shortwin ? TNS_MAX_ORDER_SHORT : TNS_MAX_ORDER_LONG;
    int nw = shortwin ? 8 : 1;
    for (int w = 0; w < nw; w++) {
        int bottom = nsfb;
        for (int f = 0; f < c->tns_n_filt[w]; f++) {
            int top = bottom;
            bottom = top - c->tns_filt_len[w][f];
            if (bottom < 0) bottom = 0;
            int order = c->tns_order[w][f];
            if (order > max_order) order = max_order;
            if (!order) continue;
            float lpc[21];
            tns_decode_coef(c->tns_coef[w][f], c->tns_cres[w], c->tns_ccomp[w][f],
                            order, lpc);
            int bi = bottom; if (bi > max_bands) bi = max_bands; if (bi > c->max_sfb) bi = c->max_sfb;
            int ti = top;    if (ti > max_bands) ti = max_bands; if (ti > c->max_sfb) ti = c->max_sfb;
            int start = sfb[bi], end = sfb[ti];
            int size = end - start;
            if (size <= 0) continue;
            float *sp = spec[w];
            if (c->tns_dir[w][f]) {
                for (int j = size - 1; j >= 0; j--) {
                    float y = sp[start + j];
                    for (int i = 1; i <= order; i++) {
                        int jj = j + i;
                        if (jj < size) y -= lpc[i] * sp[start + jj];
                    }
                    sp[start + j] = y;
                }
            } else {
                for (int j = 0; j < size; j++) {
                    float y = sp[start + j];
                    for (int i = 1; i <= order; i++) {
                        int jj = j - i;
                        if (jj >= 0) y -= lpc[i] * sp[start + jj];
                    }
                    sp[start + j] = y;
                }
            }
        }
    }
}

/* ------------------------------------------------------------------ */
/* filterbank (spec 4.6.11.3)                                          */
static void synth_frame(chan_synth_t *st, int wseq, int shape,
                        float spec[8][1024], float out[1024]) {
    float z[2048];
    const float *wl_prev_l, *wr_l, *wl_s, *wr_s;
    memset(z, 0, sizeof z);
    int shape_prev = st->first ? shape : st->prev_shape;
    const float *wlong_prev = shape_prev ? kbd_long : win_sine_long;
    const float *wlong_cur  = shape      ? kbd_long : win_sine_long;
    const float *wshort_prev = shape_prev ? kbd_short : win_sine_short;
    const float *wshort_cur  = shape      ? kbd_short : win_sine_short;
    (void)wl_prev_l; (void)wr_l; (void)wl_s; (void)wr_s;

    if (wseq == 2) {
        /* EIGHT_SHORT: short j spans z[448+128j, 448+128j+256) */
        for (int j = 0; j < 8; j++) {
            float y[256];
            if (aac_fft_enabled()) {
                imdct_fast(spec[j], y, &fft_short);
            } else {
                for (int n = 0; n < 256; n++) {
                    float acc = 0;
                    const float *row = &imdct_short[n * 128];
                    for (int k = 0; k < 128; k++) acc += row[k] * spec[j][k];
                    y[n] = acc * (2.0f / 256.0f);
                }
            }
            const float *wl = (j == 0) ? wshort_prev : wshort_cur;
            int base = 448 + 128 * j;
            for (int n = 0; n < 256; n++)
                z[base + n] += y[n] * (n < 128 ? wl[n] : wshort_cur[n]);
        }
    } else {
        float y[2048];
        if (aac_fft_enabled()) {
            imdct_fast(spec[0], y, &fft_long);
        } else {
            for (int n = 0; n < 2048; n++) {
                float acc = 0;
                const float *row = &imdtc_long[n * 1024];
                for (int k = 0; k < 1024; k++) acc += row[k] * spec[0][k];
                y[n] = acc * (2.0f / 2048.0f);
            }
        }
        if (wseq == 0) {          /* ONLY_LONG */
            for (int n = 0; n < 1024; n++) z[n] = y[n] * wlong_prev[n];
            for (int n = 1024; n < 2048; n++) z[n] = y[n] * wlong_cur[n];
        } else if (wseq == 1) {   /* LONG_START */
            for (int n = 0; n < 1024; n++) z[n] = y[n] * wlong_prev[n];
            for (int n = 1024; n < 1472; n++) z[n] = y[n];
            for (int n = 1472; n < 1600; n++) z[n] = y[n] * wshort_cur[n - 1472 + 128];
            for (int n = 1600; n < 2048; n++) z[n] = 0;
        } else {                  /* LONG_STOP */
            for (int n = 0; n < 448; n++) z[n] = 0;
            for (int n = 448; n < 576; n++) z[n] = y[n] * wshort_prev[n - 448];
            for (int n = 576; n < 1024; n++) z[n] = y[n];
            for (int n = 1024; n < 2048; n++) z[n] = y[n] * wlong_cur[n];
        }
    }
    for (int n = 0; n < 1024; n++) {
        float v = z[n] + (st->prev_tail_valid ? st->prev_tail[n] : 0.0f);
        out[n] = v * AAC_OUT_SCALE;
    }
    for (int n = 0; n < 1024; n++) st->prev_tail[n] = z[1024 + n];
    st->prev_tail_valid = 1;
    st->prev_shape = shape;
    st->first = 0;
}

/* ------------------------------------------------------------------ */
/* element decode                                                      */
/* returns 0 ok; negative = error. ch_out: channel spectra appended.  */
static int read_ics_channel(br_t *br, ics_t *c, int sr_index, int global_gain_read,
                            int common_window, ics_t *shared,
                            int16_t xq[8][1024]) {
    memset(c, 0, sizeof *c);
    for (int g = 0; g < 8; g++)
        for (int s = 0; s < AAC_MAX_SFB; s++) c->sfb_cb[g][s] = 0;
    int global_gain = (int)br_get(br, 8);
    if (!global_gain_read) global_gain = global_gain; /* (kept for clarity) */
    if (!common_window) {
        if (read_ics_info(br, c, sr_index) < 0) return -1;
    } else {
        /* copy ics_info fields from the shared one */
        c->wseq = shared->wseq; c->shape = shared->shape;
        c->max_sfb = shared->max_sfb; c->num_groups = shared->num_groups;
        for (int g = 0; g < 8; g++) {
            c->group_len[g] = shared->group_len[g];
            for (int i = 0; i < 8; i++) c->groups[g][i] = shared->groups[g][i];
        }
    }
    c->sr_hint = sr_index;
    if (read_sections(br, c) < 0) return -2;
    read_scalefactors(br, c, global_gain);
    if (c->wseq != 2) {
        c->pulse_present = (int)br_get(br, 1);
        if (c->pulse_present) {
            c->pulse_num = (int)br_get(br, 2);
            c->pulse_start_sfb = (int)br_get(br, 6);
            for (int i = 0; i <= c->pulse_num; i++) {
                c->pulse_off[i] = (int)br_get(br, 5);
                c->pulse_amp[i] = (int)br_get(br, 4);
            }
        }
        c->tns_present = (int)br_get(br, 1);
        if (c->tns_present) read_tns(br, c);
        if (br_get(br, 1)) return -3;    /* gain control (SSR) */
    } else {
        br_get(br, 1);                   /* pulse not allowed */
        c->tns_present = (int)br_get(br, 1);
        if (c->tns_present) read_tns(br, c);
        br_get(br, 1);                   /* gain control not allowed */
    }
    memset(xq, 0, sizeof(int16_t) * 8 * 1024);
    if (read_spectral(br, c, sr_index, xq) < 0) return -4;
    return 0;
}

/* decode one full raw_data_block */
static int decode_block(aacdec_t *d, const uint8_t *data, size_t size,
                        float *chan_out[AAC_MAX_CHANNELS], int *nch_out) {
    br_t br;
    br_init(&br, data, size);
    int nch = 0;
    int16_t xq_l[8][1024], xq_r[8][1024];
    float spec_l[8][1024], spec_r[8][1024];
    ics_t ics_l, ics_r;
    int couple_mask[8 * 64];
    int ms_mask_present = 0;
    int ms_used[8][AAC_MAX_SFB];

    while (br_left(&br) > 3) {
        uint32_t eid = br_get(&br, 3);
        if (eid == 0 || eid == 3) {          /* SCE / LFE */
            br_get(&br, 4);                  /* element_instance_tag */
            if (read_ics_channel(&br, &ics_l, d->sr_index, 1, 0, NULL, xq_l) < 0)
                return -10;
            apply_pulse(&ics_l, d->sr_index, xq_l);
            dequant_pns(d, &ics_l, d->sr_index, xq_l, spec_l, 0, NULL);
            apply_tns(&ics_l, d->sr_index, spec_l);
            if (nch >= AAC_MAX_CHANNELS) return -11;
            synth_frame(&d->synth[nch], ics_l.wseq, ics_l.shape, spec_l, chan_out[nch]);
            nch++;
        } else if (eid == 1) {               /* CPE */
            br_get(&br, 4);                  /* tag */
            int common = (int)br_get(&br, 1);
            ics_t shared;
            memset(&shared, 0, sizeof shared);
            ms_mask_present = 0;
            memset(ms_used, 0, sizeof ms_used);
            if (common) {
                if (read_ics_info(&br, &shared, d->sr_index) < 0) return -12;
                shared.sr_hint = d->sr_index;
                ms_mask_present = (int)br_get(&br, 2);
                if (ms_mask_present == 1)
                    for (int g = 0; g < shared.num_groups; g++)
                        for (int s = 0; s < shared.max_sfb; s++)
                            ms_used[g][s] = (int)br_get(&br, 1);
            }
            if (read_ics_channel(&br, &ics_l, d->sr_index, 1, common, &shared, xq_l) < 0)
                return -13;
            if (read_ics_channel(&br, &ics_r, d->sr_index, 1, common, &shared, xq_r) < 0)
                return -14;
            apply_pulse(&ics_l, d->sr_index, xq_l);
            apply_pulse(&ics_r, d->sr_index, xq_r);
            dequant_pns(d, &ics_l, d->sr_index, xq_l, spec_l, 1, NULL);
            /* coupled PNS: both channels PNS in a band and ms_used set */
            memset(couple_mask, 0, sizeof couple_mask);
            if (common && ms_mask_present >= 1)
                for (int g = 0; g < ics_l.num_groups; g++)
                    for (int s = 0; s < ics_l.max_sfb; s++) {
                        int both = ics_l.sfb_cb[g][s] == 13 && ics_r.sfb_cb[g][s] == 13;
                        int ms = (ms_mask_present == 2) || ms_used[g][s];
                        for (int wi = 0; wi < ics_l.group_len[g]; wi++)
                            couple_mask[ics_l.groups[g][wi] * 64 + s] = both && ms;
                    }
            dequant_pns(d, &ics_r, d->sr_index, xq_r, spec_r, 0, couple_mask);
            if (common) {
                apply_ms(&ics_l, &ics_r, spec_l, spec_r, ms_mask_present, ms_used);
                apply_intensity(&ics_l, &ics_r, spec_l, spec_r, ms_mask_present, ms_used);
            }
            apply_tns(&ics_l, d->sr_index, spec_l);
            apply_tns(&ics_r, d->sr_index, spec_r);
            if (nch + 1 >= AAC_MAX_CHANNELS) return -15;
            synth_frame(&d->synth[nch], ics_l.wseq, ics_l.shape, spec_l, chan_out[nch]);
            nch++;
            synth_frame(&d->synth[nch], ics_r.wseq, ics_r.shape, spec_r, chan_out[nch]);
            nch++;
        } else if (eid == 4) {               /* DSE (spec Table 4.10) */
            br_get(&br, 4);
            int align = (int)br_get(&br, 1);
            int cnt = (int)br_get(&br, 8);
            if (cnt == 255) cnt += (int)br_get(&br, 8);
            if (align) br_align(&br);
            for (int i = 0; i < cnt; i++) br_get(&br, 8);
        } else if (eid == 6) {               /* FIL */
            int count = (int)br_get(&br, 4);
            if (count == 15) count += (int)br_get(&br, 8) - 1;
            /* NO byte_alignment here -- empirically verified against
             * the reference decode: real streams place the fill payload at
             * the current BIT position (no align); aligning desynced 35
             * FIL-bearing frames of LOVELYCAVITY (-17 unknown element). */
            for (int i = 0; i < count * 8; i++) br_bit(&br);
        } else if (eid == 7) {               /* END */
            break;
        } else if (eid == 5) {               /* PCE: not supported */
            return -16;
        } else {
            return -17;
        }
    }
    *nch_out = nch;
    return 0;
}

/* ------------------------------------------------------------------ */
/* public API                                                          */
aacdec_t *aacdec_create(const uint8_t *config, int config_size) {
    if (!config || config_size < 2) return NULL;
    if (!huff_ready) { huff_build(); tables_init(); }
    /* AudioSpecificConfig (spec 1.6.2.1):
     * audioObjectType(5), samplingFrequencyIndex(4), channelConfiguration(4) */
    br_t br;
    br_init(&br, config, config_size);
    int aot = (int)br_get(&br, 5);
    if (aot == 31) aot = 32 + (int)br_get(&br, 6);
    int sri = (int)br_get(&br, 4);
    int chcfg = (int)br_get(&br, 4);
    if (sri >= 12 || sr_from_index[sri] == 0) return NULL;
    if (aot != 2) return NULL;               /* AAC-LC only */
    aacdec_t *d = calloc(1, sizeof *d);
    if (!d) return NULL;
    d->sr_index = sri;
    d->sample_rate = sr_from_index[sri];
    d->channels = chcfg <= 6 ? chcfg : 0;
    d->rng = 0x1F2E3D4Cu;   /* the stream's initial state
                             * (derived from the reference decode
                             * output; see pns_rand) */
    for (int i = 0; i < AAC_MAX_CHANNELS; i++) {
        d->synth[i].first = 1;
        d->synth[i].prev_tail_valid = 0;
        d->synth[i].prev_shape = 0;
    }
    return d;
}

int aacdec_decode_frame(aacdec_t *dec, const uint8_t *data, size_t size,
                        aac_pcm_t *out) {
    if (!dec || !data || !out || size == 0) return -1;
    memset(out, 0, sizeof *out);
    /* libc-cut: persistent scratch (see the struct comment) --
     * the per-frame 32KB float malloc/free pair is gone. */
    float *buf = dec->chbuf;
    float *chp[AAC_MAX_CHANNELS];
    for (int i = 0; i < AAC_MAX_CHANNELS; i++) chp[i] = buf + i * 1024;
    int nch = 0;
    int rc = decode_block(dec, data, size, chp, &nch);
    if (rc < 0 || nch == 0) return rc ? rc : -3;
    dec->out_ch = nch;
    out->sample_count = 1024;
    out->channels = nch;
    out->sample_rate = dec->sample_rate;
    /* libc-cut: ring slot instead of a per-frame output malloc.
     * The values written are the identical int16 conversions; only
     * the buffer's home changed. persistent=1 tells the callers not
     * to free (see aac_pcm_t). */
    int16_t *pcm = dec->pcmring[dec->pcmring_next & 3];
    dec->pcmring_next++;
    out->samples = pcm;
    out->persistent = 1;
    for (int i = 0; i < 1024; i++)
        for (int c = 0; c < nch; c++) {
            float v = chp[c][i];
            int iv = (int)(v > 0 ? v * 32767.0f + 0.5f : v * 32767.0f - 0.5f);
            if (iv > 32767) iv = 32767;
            if (iv < -32768) iv = -32768;
            pcm[i * nch + c] = (int16_t)iv;
        }
    return 0;
}

int aacdec_decode(aacdec_t *dec, const uint8_t *data, size_t size,
                  aac_pcm_t *out) {
    /* whole-buffer decode is handled by the player frame by frame;
     * here we simply decode the first frame (the player never uses this). */
    return aacdec_decode_frame(dec, data, size, out);
}

void aacdec_destroy(aacdec_t *dec) {
    free(dec);
}
