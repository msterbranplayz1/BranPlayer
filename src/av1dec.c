/* av1dec.c -- AV1 decoder core: OBU parsing, headers, orchestration.
 *
 * Clean-room implementation written from the AV1 Bitstream & Decoding
 * Process Specification v1.0.0 with Errata 1 (aomediacodec.github.io):
 *   - OBU syntax (section 5.3)
 *   - sequence header (5.5)
 *   - uncompressed header (5.9.2) and all sub-syntaxes (5.9.3-5.9.30)
 *   - frame OBU / tile group OBU (5.11.1)
 *   - MSAC symbol decoder (8.2.2-8.2.6)
 *   - CDF context lifecycle (6.8.2 semantics: init/load/save,
 *     per-tile copies, frame_end_update_cdf, decode_frame_wrapup)
 *   - reference frame management (7.4 decode frame wrapup, 7.21)
 * All tables are transcriptions of normative spec DATA. No third-party
 * source code was consulted; ffmpeg is used only as a black-box oracle.*/
#include "av1_internal.h"
#include "av1_tile.h"
#include "av1_smallxfer.h"   /* sx_fill_n grid-reset border fills */

#ifdef BRAN_TELEM
/* deep telemetry: single global accumulator instance (see
 * bran_telem.h). Every full build compiles av1dec.c, so the foundry,
 * the filter stage marks and the player all link against this one
 * definition. Reset by the player between tracks (video thread,
 * before the first submit; lanes are joined/not-yet-spawned there). */
av1_bt_t g_av1_bt;
void av1_bt_reset(void) {
    /* nlanes is STRUCTURAL (set once by ff_spawn), not a
     * per-track stat. telem_track_start() can run AFTER the decoder
 * bound the foundry and spawned lanes (the on-box log: the
     * header printed lanes=4 from av1_tp_pool_workers, but the EOF
     * PIPE line printed lanes=0 because this memset had wiped it --
     * every lane-accounting field then read as zero). Keep it. */
    int keep_nlanes = g_av1_bt.nlanes;
    memset((void *)&g_av1_bt, 0, sizeof g_av1_bt);
    g_av1_bt.nlanes = keep_nlanes;
    __sync_synchronize();
}
int av1dec_ff_active(void) { return av1ff_enabled(); }
#else
int av1dec_ff_active(void) { return 0; }
#endif
#ifdef _WIN32
/* yield without pulling windows.h into every TU */
extern void Sleep(unsigned long);
static __inline void av1dec_yield_thread(void) { Sleep(0); }
#else
#include <sched.h>
static __inline void av1dec_yield_thread(void) { sched_yield(); }
#endif
#ifndef _WIN32
#include <sched.h>
#include <time.h>   /* av1_progress_now_ms needs clock_gettime
                     * in every non-Windows build (the old include was
                     * AV1_DBG_TIME-gated; a plain native build broke) */
#if defined(BRAN_BUF3_AUDIT)
#include <execinfo.h>   /* the audit's dump backtrace */
#endif
#endif
#include "av1_profile.h"
#if defined(AV1_DBG_TIME) || (defined(AV1_STAGETIME) && !defined(_WIN32))
#include <time.h>   /* clock_gettime for the OBU/FH/stage timing probes */
#endif
#if defined(AV1_STAGETIME) && defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>   /* QueryPerformanceCounter for the stage probes */
#endif

#ifdef AV1_PROFILE
double av1_prof_ms[AV1_PROF_COUNT];
unsigned long long av1_prof_eobsum, av1_prof_tus;
double av1_prof_child[AV1_PROF_COUNT];
unsigned long long av1_prof_symbols;
double av1_prof_start[AV1_PROF_MAX_DEPTH];
int av1_prof_idx[AV1_PROF_MAX_DEPTH];
int av1_prof_depth;
__thread int av1_prof_disabled;
void av1_prof_report(int frame) {
    static const char *names[AV1_PROF_COUNT] = {
        "alloc", "cdf", "grid", "tile", "deblock", "cdef", "lr",
        "wrapup", "output", "entropy", "mc", "pred", "resid", "coef",
        "recon", "cfl", "intra", "itx", "add",
        "kctx", "keob", "klvl", "ksign", "ktail",
        "modeinfo", "mvstack", "palette", "txsz", "migrid",
        "resetctx", "mitail",
        "mccopy", "mch0", "mcv0", "mch", "mcv", "mcscl", "mcfused", "lfinfo", "lfkern",
        "pwarp", "pobmc", "pblend",
        "mvscan1", "mvmid", "mvsort", "mvclamp",
        "mihead", "miref", "mimv", "miaux", "miintra"
    };
    /* frame phases (top level, disjoint) sum to the frame wall time */
    double tot = av1_prof_ms[AV1_PROF_ALLOC] + av1_prof_ms[AV1_PROF_CDF] +
                 av1_prof_ms[AV1_PROF_GRID] + av1_prof_ms[AV1_PROF_TILE] +
                 av1_prof_ms[AV1_PROF_DEBLOCK] + av1_prof_ms[AV1_PROF_CDEF] +
                 av1_prof_ms[AV1_PROF_LR] + av1_prof_ms[AV1_PROF_WRAPUP] +
                 av1_prof_ms[AV1_PROF_OUTPUT];
    fprintf(stderr, "PROF f%-4d tot %7.1f |", frame, tot);
    for (int i = 0; i < AV1_PROF_COUNT; i++)
        fprintf(stderr, " %s=%.1f", names[i], av1_prof_ms[i]);
    fprintf(stderr, "\n  self   :");
    for (int i = 0; i < AV1_PROF_COUNT; i++) {
        double s = av1_prof_ms[i] - av1_prof_child[i];
        if (s < 0) s = 0;
        fprintf(stderr, " %s=%.1f", names[i], s);
    }
    fprintf(stderr, "\n  symbols: %llu (%.0f ns/sym in entropy+coef) "
            "tus=%llu eobsum=%llu\n",
            av1_prof_symbols,
            1e6 * (av1_prof_ms[AV1_PROF_ENTROPY] + av1_prof_ms[AV1_PROF_COEF]) /
            (av1_prof_symbols ? (double)av1_prof_symbols : 1.0),
            av1_prof_tus, av1_prof_eobsum);
    av1_prof_symbols = 0;
    av1_prof_eobsum = 0;
    av1_prof_tus = 0;
    fflush(stderr);
    for (int i = 0; i < AV1_PROF_COUNT; i++) {
        av1_prof_ms[i] = 0;
        av1_prof_child[i] = 0;
    }
}
#endif

/* ------------------------------------------------------------------ */
/* Raw bit reader (f(n), uvlc, svlc, leb128)                           */
/* ------------------------------------------------------------------ */
typedef struct { const uint8_t *data; int size; int bitpos; } bs_t;
static void bs_init(bs_t *b, const uint8_t *d, int n) {
    b->data = d; b->size = n; b->bitpos = 0;
}
static uint32_t bs_get(bs_t *b, int n) {
    if (n <= 0) return 0;
    uint32_t v = 0;
    while (n > 0) {
        int byte = b->bitpos >> 3;
        if (byte >= b->size) { v <<= 1; b->bitpos++; n--; continue; }
        v = (v << 1) | ((b->data[byte] >> (7 - (b->bitpos & 7))) & 1);
        b->bitpos++; n--;
    }
    return v;
}
static uint32_t bs_get1(bs_t *b) { return bs_get(b, 1); }
static uint32_t bs_get_uvlc(bs_t *b) {
    int leading = 0;
    while (bs_get1(b) == 0 && leading < 32) leading++;
    if (leading == 0) return 0;
    if (leading >= 32) return 0xFFFFFFFFu;  /* desync guard: 1u<<32 is UB */
    return (1u << leading) - 1 + bs_get(b, leading);
}
static int32_t bs_get_svlc(bs_t *b) {
    uint32_t v = bs_get_uvlc(b);
    return (v & 1) ? (int32_t)((v + 1) >> 1) : -(int32_t)(v >> 1);
}
/* su(n) (spec 4.10.6) */
static int bs_get_su(bs_t *b, int n) {
    uint32_t value = bs_get(b, n);
    uint32_t signMask = 1u << (n - 1);
    if (value & signMask) value -= (1u << n);
    return (int)value;
}
/* ns(n) (spec 4.10.7) */
static int bs_get_ns(bs_t *b, int n) {
    int w = av1_floor_log2i((uint32_t)n) + 1;
    int m = (1 << w) - n;
    int v = (int)bs_get(b, w - 1);
    if (v < m) return v;
    int extra = (int)bs_get1(b);
    return (v << 1) - m + extra;
}
static uint64_t read_leb128(const uint8_t *data, int size, int *consumed) {
    uint64_t value = 0;
    int i = 0;
    for (; i < 8 && i < size; i++) {
        uint8_t byte = data[i];
        value |= (uint64_t)(byte & 0x7f) << (i * 7);
        if (!(byte & 0x80)) { i++; break; }
    }
    *consumed = i;
    return value;
}

/* ------------------------------------------------------------------ */
/* MSAC symbol decoder (spec 8.2.2 - 8.2.6), verified pseudo-code     */
/* ------------------------------------------------------------------ */
#define EC_PROB_SHIFT 6
#define EC_MIN_PROB   4

#ifdef AV1_BLKDBG
int av1_msac_force_next = -1;   /* debug: next symbol forced to this value */
int av1_msac_force_at = -1;     /* debug: force the symbol at this 1-based count */
int av1_msac_force_val = -1;
int av1_msac_force_frame = -1;  /* debug: scope force to packet frame_counter-1 */
int av1_msac_force_obu = -1;    /* debug: scope force to OBU index within packet */
int av1_msac_cur_frame = -1;
int av1_msac_cur_obu = -1;
#endif

/* Bit fetch with a byte-buffered cache (was: one shift/mask/bounds
 * check PER BIT). Bits are consumed MSB-first exactly as before;
 * past-end reads deliver zero bits; bitpos tracks bytes pulled into
 * the cache. n <= 15, bitcnt stays <= 22, bitbuf <= 22 bits. */
static uint32_t msac_f(av1_msac_t *m, int n) {
    while (m->bitcnt < n) {
        int byte = m->bitpos >> 3;
        uint32_t b = 0;
        if (byte < m->size)
            b = m->data[byte];
        m->bitbuf = (m->bitbuf << 8) | b;
        m->bitcnt += 8;
        m->bitpos += 8;
    }
    uint32_t v = (m->bitbuf >> (m->bitcnt - n)) & ((n < 32) ? ((1u << n) - 1u) : 0xffffffffu);
    m->bitcnt -= n;
    return v;
}

void av1_msac_init(av1_msac_t *m, const uint8_t *data, int size,
                   int disable_update) {
    m->data = data;
    m->size = size;
    m->bitpos = 0;
    m->bitbuf = 0;
    m->bitcnt = 0;
    m->allow_update = !disable_update;
    m->error = (size <= 0);
    m->symbols = 0;
    if (m->error) {
        m->sym_val = 0; m->sym_range = 32768; m->sym_max_bits = 0;
        return;
    }
    int numBits = size * 8 < 15 ? size * 8 : 15;
    uint32_t buf = msac_f(m, numBits);
    uint32_t paddedBuf = buf << (15 - numBits);
    m->sym_val = ((1u << 15) - 1u) ^ paddedBuf;
    m->sym_range = 1u << 15;
    m->sym_max_bits = 8 * size - 15;
}

int av1_msac_read_symbol(av1_msac_t *m, uint16_t *cdf, int N) {
    if (m->error) return 0;
    m->symbols++;

    if (m->symbols > (4u << 20)) { m->error = 1; return 0; }
#ifdef AV1_BLKDBG
    /* debug: force the NEXT symbol to a specific value (state update and
     * adaptation applied exactly as if the bitstream had encoded it) */
    {
        extern int av1_msac_force_at, av1_msac_force_val;
        extern int av1_msac_force_frame, av1_msac_force_obu;
        extern int av1_msac_cur_frame, av1_msac_cur_obu;
        static int fa_init = 0;
        if (!fa_init) {
            fa_init = 1;
            const char *e = getenv("AV1_FORCE_SYMIDX");
            if (e && *e) {
                int a = -1, v = -1;
                sscanf(e, "%d,%d", &a, &v);
                av1_msac_force_at = a;
                av1_msac_force_val = v;
            }
            const char *s = getenv("AV1_FORCE_SCOPE");
            if (s && *s) {
                int f = -1, o = -1;
                sscanf(s, "%d,%d", &f, &o);
                av1_msac_force_frame = f;
                av1_msac_force_obu = o;
            }
        }
        if (av1_msac_force_at == m->symbols &&
            (av1_msac_force_frame < 0 ||
             (av1_msac_force_frame == av1_msac_cur_frame &&
              (av1_msac_force_obu < 0 ||
               av1_msac_force_obu == av1_msac_cur_obu))))
            av1_msac_force_next = av1_msac_force_val;
    }
    if (av1_msac_force_next >= 0) {
        int forced = av1_msac_force_next;
        av1_msac_force_next = -1;
        if (forced < N) {
            uint32_t cur = m->sym_range;
            uint32_t prev;
            int symbol = -1;
            /* walk to the forced symbol to get its interval boundaries */
            do {
                symbol++;
                prev = cur;
                uint32_t f = (1u << 15) - cdf[symbol];
                cur = ((m->sym_range >> 8) * (f >> EC_PROB_SHIFT)) >>
                      (7 - EC_PROB_SHIFT);
                cur += EC_MIN_PROB * (uint32_t)(N - symbol - 1);
            } while (symbol < forced);
            m->sym_range = prev - cur;
            m->sym_val = m->sym_val - cur;
            int bits = 15 - av1_floor_log2i(m->sym_range ? m->sym_range : 1);
            if (bits > 0) {
                m->sym_range <<= bits;
                int cap = m->sym_max_bits > 0 ? m->sym_max_bits : 0;
                int numBits = bits < cap ? bits : cap;
                uint32_t newData = msac_f(m, numBits);
                uint32_t paddedData = newData << (bits - numBits);
                m->sym_val = paddedData ^ (((m->sym_val + 1u) << bits) - 1u);
            }
            m->sym_max_bits -= bits;
            if (m->allow_update) {
                int rate = 3 + (cdf[N] > 15) + (cdf[N] > 31) +
                           (av1_floor_log2i((uint32_t)N) < 2
                                ? av1_floor_log2i((uint32_t)N) : 2);
                uint32_t tmp = 0;
                for (int i = 0; i < N - 1; i++) {
                    if (i == forced) tmp = 1u << 15;
                    if (tmp < cdf[i]) cdf[i] -= (uint16_t)((cdf[i] - tmp) >> rate);
                    else              cdf[i] += (uint16_t)((tmp - cdf[i]) >> rate);
                }
                cdf[N] += (cdf[N] < 32);
            }
            return forced;
        }
    }
#endif
#ifdef AV1_BLOCK_STATS
    {
        extern int av1_dump_tx_blocks;
        extern int av1_trace_syms;
        if (av1_trace_syms && m->symbols <= 2000000000) {
            fprintf(stderr, "SYM#%llu N=%d cdf:", (unsigned long long)m->symbols, N);
#ifdef AV1_TRACE_LABELS
            { extern const char *av1_sym_label; fprintf(stderr, " [%s]", av1_sym_label ? av1_sym_label : "?"); }
#endif
            for (int i = 0; i <= N; i++) fprintf(stderr, " %d", cdf[i]);
            fprintf(stderr, "\n");
        }
    }
#endif
    const uint32_t rng8 = m->sym_range >> 8;   /* loop-invariant hoist */
    uint32_t cur = m->sym_range;
    int symbol = -1;
    uint32_t prev;
    do {
        symbol++;
        prev = cur;
        uint32_t f = (1u << 15) - cdf[symbol];
        cur = (rng8 * (f >> EC_PROB_SHIFT)) >> (7 - EC_PROB_SHIFT);
        cur += EC_MIN_PROB * (uint32_t)(N - symbol - 1);
        if (symbol > N + 2) { m->error = 1; return 0; }
    } while (m->sym_val < cur);

    m->sym_range = prev - cur;
    m->sym_val = m->sym_val - cur;

    int bits = 15 - av1_floor_log2i(m->sym_range ? m->sym_range : 1);
    if (bits > 0) {
        m->sym_range <<= bits;
        int cap = m->sym_max_bits > 0 ? m->sym_max_bits : 0;
        int numBits = bits < cap ? bits : cap;
        uint32_t newData = msac_f(m, numBits);
        uint32_t paddedData = newData << (bits - numBits);
        m->sym_val = paddedData ^ (((m->sym_val + 1u) << bits) - 1u);
    }
    m->sym_max_bits -= bits;

#ifdef AV1_BLOCK_STATS
    {
        extern int av1_trace_syms;
        if (av1_trace_syms && m->symbols <= 2000000000)
            fprintf(stderr, "RES#%llu %d\n", (unsigned long long)m->symbols,
                    symbol);
        {
            extern int av1_trace_state;
            if (av1_trace_state)
                fprintf(stderr, "ST#%llu %u %u %d\n",
                        (unsigned long long)m->symbols, m->sym_val,
                        m->sym_range, m->bitpos);
        }
    }
#endif
    if (m->allow_update) {
        int rate = 3 + (cdf[N] > 15) + (cdf[N] > 31) +
                   (av1_floor_log2i((uint32_t)N) < 2
                        ? av1_floor_log2i((uint32_t)N) : 2);
        uint32_t tmp = 0;
        for (int i = 0; i < N - 1; i++) {
            if (i == symbol) tmp = 1u << 15;
            if (tmp < cdf[i]) cdf[i] -= (uint16_t)((cdf[i] - tmp) >> rate);
            else              cdf[i] += (uint16_t)((tmp - cdf[i]) >> rate);
        }
        cdf[N] += (cdf[N] < 32);
    }
    return symbol;
}

int av1_msac_read_bool(av1_msac_t *m) {
    uint16_t cdf[3] = { 1u << 14, 1u << 15, 0 };
    return av1_msac_read_symbol(m, cdf, 2);
}

/* ------------------------------------------------------------------ */
/* AVX2 CDF adaptation twin (runtime-dispatched from the inline hot    */
/* path in av1_internal.h). Computes the same per-entry updates as the */
/* scalar split loops: entries below the symbol decay toward 0,       */
/* entries at/above it grow toward 32768, all in uint16 lanes:        */
/*   below: cdf[j] -= cdf[j] >> rate                                  */
/*   above: cdf[j] += (32768 - cdf[j]) >> rate                        */
/* Variable-rate right shift is mulhi_epu16(v, 1<<(16-rate)) == v>>rate */
/* for unsigned v (v*2^(16-rate) fits 32 bits, high half is v>>rate).  */
/* (32768 - v) is formed with sub_epi16((int16)32768, v): the two's-  */
/* complement bit pattern equals the unsigned difference mod 2^16, and */
/* mulhi_epu16/blendv operate on bit patterns, so the lane results    */
/* are identical to the scalar (uint16) expressions. Overflow: v+inc  */
/* <= 32768+4096 < 65536 and v-dec >= 0, so no lane wraps. Lanes at/  */
/* past N-1 are left to the scalar tail (cdf[N-1], cdf[N] are updated */
/* by the caller). BRAN_NO_MSACAVX=1 is the twin gate.                */
/* ------------------------------------------------------------------ */
#if defined(__x86_64__) || defined(__i386__)
#include <immintrin.h>

int av1_msac_have_avx2(void) {
    static _Thread_local int cached = -1;
    if (cached < 0) {
        cached = 0;
#if defined(__SSE2__)  /* x86-64 baseline; gate mirrors the other twins */
        if (__builtin_cpu_supports("avx2"))
            cached = 1;
#endif
        const char *e = getenv("BRAN_NO_MSACAVX");
        if (cached && e && *e) cached = 0;
    }
    return cached;
}

__attribute__((target("avx2"), noinline))
void av1_msac_adapt_avx2(uint16_t *cdf, int N, int symbol, int rate) {
    const __m256i HI = _mm256_set1_epi16((int16_t)32768);
    const __m256i K = _mm256_set1_epi16(
        (int16_t)(uint16_t)(1u << (16 - rate)));
    __m256i idx = _mm256_setr_epi16(0, 1, 2, 3, 4, 5, 6, 7,
                                    8, 9, 10, 11, 12, 13, 14, 15);
    /* FIX: the select is ABOVE iff i >= symbol, i.e.
 * idx > symbol-1. The kernel wrote idx > symbol, which
     * classifies the entry AT the symbol as BELOW -- diverging from
     * the scalar split loops (unit-proven: 409,600 mismatches over
     * 655k differential trials; sequential decode simulation showed
     * symbol-stream divergence within 500 symbols). It never shipped
     * live (the cursor-mode hot reader never dispatched it), but any
     * future dispatch would have silently corrupted every decode. */
    const __m256i SYMm1 = _mm256_set1_epi16((int16_t)(symbol - 1));
    const __m256i SIXTEEN = _mm256_set1_epi16(16);
    int base = 0;
    /* full 16-lane chunks strictly inside [0, N-1) */
    while (base + 16 <= N - 1) {
        __m256i v = _mm256_loadu_si256((const __m256i *)(cdf + base));
        __m256i dec = _mm256_mulhi_epu16(v, K);            /* v >> rate */
        __m256i inc = _mm256_mulhi_epu16(_mm256_sub_epi16(HI, v), K);
        __m256i newlo = _mm256_sub_epi16(v, dec);          /* below */
        __m256i newhi = _mm256_add_epi16(v, inc);          /* above */
        __m256i isabove = _mm256_cmpgt_epi16(idx, SYMm1);  /* idx >= symbol */
        __m256i r = _mm256_blendv_epi8(newlo, newhi, isabove);
        _mm256_storeu_si256((__m256i *)(cdf + base), r);
        idx = _mm256_add_epi16(idx, SIXTEEN);
        base += 16;
    }
    /* scalar tail: lanes [base, N-1) -- same split loops as the
     * inline fallback, so any N reaches the same values */
    int sn = symbol < N - 1 ? symbol : N - 1;
    for (int i = base; i < sn && i < N - 1; i++)
        cdf[i] -= (uint16_t)(cdf[i] >> rate);
    for (int i = (sn > base ? sn : base); i < N - 1; i++)
        cdf[i] += (uint16_t)((32768u - cdf[i]) >> rate);
}

/* ------------------------------------------------------------------ */
/* AVX2 CDF-walk twin ( CPU session). The scalar walk is */
/*   cur = ((rng8 * ((32768 - cdf[s]) >> 6)) >> 1) + 4*(N-1-s);        */
/* exit at the first s with val >= cur[s] (the loop's continue         */
/* condition is val < cur). The twin evaluates 8 entries per           */
/* iteration with EXACTLY that per-lane arithmetic (uint16 load ->     */
/* zero-extend to 32 -> 32768-x -> >>6 -> *rng8 -> >>1 -> +4*(N-1-s))  */
/* and selects the first lane whose continue bit is clear. Both        */
/* operands stay < 2^31 (rng8 <= 128, val < range <= 32768), so the    */
/* signed vector compare equals the unsigned scalar one. The exit     */
/* state (symbol, prev = cur[s-1] -- or the initial range when s==0 -- */
/* and cur[s]) is returned for the caller's interval update; ranges    */
/* where no lane exits within [0, N) return -1 and the caller runs     */
/* the UNMODIFIED scalar walk, so malformed-cdf error behavior (the    */
/* symbol > N+2 guard and its bounded reads) is bit-identical.         */
/* Well-formed cdfs always exit by s = N-1 (cdf[N-1] == 32768 makes    */
/* cur = 0 <= val), so the fallback is corruption-only. Dispatched     */
/* only for N >= 8: the census showed 84.6% of symbols are N=2/N=4 */
/* where the scalar early-exit already wins; the wide alphabets        */
/* (mode trees N<=16, eob_pt N<=11, partition 8, mv class 10) are the  */
/* deep walks this vectorizes. BRAN_NO_MSACAVX gates it (same env as   */
/* the adapt twin).                                                    */
/* ------------------------------------------------------------------ */
__attribute__((target("avx2"), noinline))
int av1_msac_walk_avx2(const uint16_t * restrict cdf, int N,
                       uint32_t val, uint32_t range,
                       uint32_t *prev_out, uint32_t *cur_out) {
    const uint32_t rng8 = range >> 8;
    const __m256i vrng = _mm256_set1_epi32((int)rng8);
    const __m256i vN1 = _mm256_set1_epi32(N - 1);
    const __m256i v4 = _mm256_set1_epi32(4);
    const __m256i v32k = _mm256_set1_epi32(32768);
    const __m256i vval = _mm256_set1_epi32((int)val);
    __m256i s = _mm256_setr_epi32(0, 1, 2, 3, 4, 5, 6, 7);
    const __m256i s8 = _mm256_set1_epi32(8);
    uint32_t last = range;   /* cur[s-1] at a window boundary */
    int base = 0;
    while (base + 8 <= N) {
        /* 8 uint16 cdf entries, zero-extended to 32-bit lanes */
        __m128i c16 = _mm_loadu_si128((const __m128i *)(cdf + base));
        __m256i c = _mm256_cvtepu16_epi32(c16);
        __m256i f = _mm256_srli_epi32(_mm256_sub_epi32(v32k, c), 6);
        __m256i cur = _mm256_srli_epi32(_mm256_mullo_epi32(vrng, f), 1);
        cur = _mm256_add_epi32(cur,
                 _mm256_mullo_epi32(v4, _mm256_sub_epi32(vN1, s)));
        /* continue mask: lane continues iff val < cur */
        int m = _mm256_movemask_ps((__m256)_mm256_cmpgt_epi32(cur, vval));
        int exitlanes = ~m & 0xFF;
        if (exitlanes) {
            int lane = __builtin_ctz((unsigned)exitlanes);
            /* runtime lane index: spill the window once (extract_epi32
             * demands a constant index; this is the one-per-symbol exit
             * path, not the loop body) */
            uint32_t tmpv[8] __attribute__((aligned(32)));
            _mm256_storeu_si256((__m256i *)tmpv, cur);
            *prev_out = lane ? tmpv[lane - 1] : last;
            *cur_out = tmpv[lane];
            return base + lane;
        }
        last = (uint32_t)_mm256_extract_epi32(cur, 7);
        s = _mm256_add_epi32(s, s8);
        base += 8;
    }
    return -1;
}
#else
int av1_msac_have_avx2(void) { return 0; }
void av1_msac_adapt_avx2(uint16_t *cdf, int N, int symbol, int rate) {
    (void)cdf; (void)N; (void)symbol; (void)rate;
}
int av1_msac_walk_avx2(const uint16_t *cdf, int N, uint32_t val,
                       uint32_t range, uint32_t *prev_out,
                       uint32_t *cur_out) {
    (void)cdf; (void)N; (void)val; (void)range;
    (void)prev_out; (void)cur_out;
    return -1;
}
#endif

uint32_t av1_msac_read_literal(av1_msac_t *m, int bits) {
    uint32_t x = 0;
#ifdef AV1_BLOCK_STATS
    {
        extern int av1_trace_literals;
        if (av1_trace_literals && bits > 0)
            fprintf(stderr, "LIT bits=%d sym#%llu\n", bits,
                    (unsigned long long)m->symbols + 1);
    }
#endif
    for (int i = 0; i < bits; i++)
        x = 2 * x + (uint32_t)av1_msac_read_bool(m);
#ifdef AV1_BLOCK_STATS
    {
        extern int av1_trace_literals;
        if (av1_trace_literals && bits > 0)
            fprintf(stderr, "LITRES %u\n", x);
    }
#endif
    return x;
}

/* NS(n) arithmetic-coded (spec 4.10.10) */
uint32_t av1_msac_ns_read(av1_msac_t *m, int n) {
    int w = av1_floor_log2i((uint32_t)n) + 1;
    int mm = (1 << w) - n;
    uint32_t v = av1_msac_read_literal(m, w - 1);
    if ((int)v < mm) return v;
    uint32_t extra = av1_msac_read_literal(m, 1);
    return (v << 1) - (uint32_t)mm + extra;
}

/* ------------------------------------------------------------------ */
/* OBU header (spec 5.3)                                               */
/* ------------------------------------------------------------------ */
typedef struct {
    int type;
    int temporal_id, spatial_id;
    const uint8_t *payload;
    int payload_size;
} obu_t;

static int parse_obu_header(const uint8_t *data, int size, obu_t *obu) {
    if (size < 1) return -1;
    bs_t bs; bs_init(&bs, data, size);
    int forbidden = bs_get1(&bs);
    if (forbidden) return -1;
    obu->type = bs_get(&bs, 4);
    int extension_flag = bs_get1(&bs);
    int has_size = bs_get1(&bs);
    bs_get1(&bs);   /* reserved */
    if (extension_flag) {
        obu->temporal_id = bs_get(&bs, 3);
        obu->spatial_id = bs_get(&bs, 2);
        bs_get(&bs, 3);
    } else {
        obu->temporal_id = 0;
        obu->spatial_id = 0;
    }
    int header_bytes = (bs.bitpos + 7) / 8;
    if (header_bytes >= size) return -1;
    if (has_size) {
        int leb_bytes;
        uint64_t obu_size = read_leb128(data + header_bytes,
                                        size - header_bytes, &leb_bytes);
        int total = header_bytes + leb_bytes + (int)obu_size;
        if (total > size) {
            obu_size = size - header_bytes - leb_bytes;
            total = size;
        }
        obu->payload = data + header_bytes + leb_bytes;
        obu->payload_size = (int)obu_size;
        if (obu->payload_size < 0) obu->payload_size = 0;
        return total;
    }
    obu->payload = data + header_bytes;
    obu->payload_size = size - header_bytes;
    if (obu->payload_size < 0) obu->payload_size = 0;
    return size;
}

/* ------------------------------------------------------------------ */
/* Sequence header (spec 5.5)                                          */
/* ------------------------------------------------------------------ */
static int parse_sequence_header(av1dec_t *d, const uint8_t *data, int size) {
    bs_t bs; bs_init(&bs, data, size);
    av1_seq_t *s = &d->seq;

    s->profile = bs_get(&bs, 3);
    s->still_picture = bs_get1(&bs);
    s->reduced_still_picture_header = bs_get1(&bs);

    if (s->reduced_still_picture_header) {
        bs_get(&bs, 5);   /* seq_level_idx */
        s->enable_order_hint = 0;
        /* spec 5.5.1 (reduced branch): seq_force_screen_content_tools =
         * SELECT_SCREEN_CONTENT_TOOLS and seq_force_integer_mv =
         * SELECT_INTEGER_MV -- i.e. BOTH are read per-frame in the
         * frame header (5.9.2), NOT forced here. */
        s->enable_screen_content_tools = 1;
        s->seq_choose_screen_content_tools = 1;   /* SELECT */
    } else {
        int timing_info_present = bs_get1(&bs);
        s->decoder_model_info_present = 0;
        if (timing_info_present) {
            bs_get(&bs, 32); /* num_units_in_display_tick */
            bs_get(&bs, 32); /* time_scale */
            s->equal_picture_interval = bs_get1(&bs);
            /* spec 5.5.3: uvlc() only when equal_picture_interval */
            if (s->equal_picture_interval)
                bs_get_uvlc(&bs);   /* num_ticks_per_picture_minus_1 */
            s->decoder_model_info_present = bs_get1(&bs);
            if (s->decoder_model_info_present) {
                s->buffer_delay_length = bs_get(&bs, 5) + 1;
                bs_get(&bs, 32);   /* num_units_in_decoding_tick */
                bs_get(&bs, 5);    /* buffer_removal_time_length_minus_1 */
                bs_get(&bs, 5);    /* frame_presentation_time_length_minus_1 */
            }
        }
        int initial_display_delay_present = bs_get1(&bs);
        int operating_points_cnt = bs_get(&bs, 5) + 1;
        s->operating_points_cnt = operating_points_cnt;
        for (int i = 0; i < operating_points_cnt; i++) {
            s->operating_point_idc[i] = bs_get(&bs, 12);
            int seq_level_idx = bs_get(&bs, 5);
            if (seq_level_idx > 7) bs_get1(&bs);   /* seq_tier */
            s->decoder_model_present[i] = 0;
            if (s->decoder_model_info_present) {
                s->decoder_model_present[i] = bs_get1(&bs);
                if (s->decoder_model_present[i]) {
                    /* operating_parameters_info: decoder/encoder delay f(n)
                     * + low_delay_mode_flag (spec 5.5.5) -- NO extra f(5) */
                    bs_get(&bs, s->buffer_delay_length);
                    bs_get(&bs, s->buffer_delay_length);
                    bs_get1(&bs);
                }
            }
            if (initial_display_delay_present) {
                if (bs_get1(&bs))       /* initial_display_delay_present_for_this_op */
                    bs_get(&bs, 4);     /* initial_display_delay_minus_1 */
            }
        }
    }

    int frame_width_bits = bs_get(&bs, 4) + 1;
    int frame_height_bits = bs_get(&bs, 4) + 1;
    int max_frame_width = bs_get(&bs, frame_width_bits) + 1;
    int max_frame_height = bs_get(&bs, frame_height_bits) + 1;
    s->frame_width_bits = frame_width_bits;
    s->frame_height_bits = frame_height_bits;
    if (!s->reduced_still_picture_header) {
        int frame_id_numbers_present = bs_get1(&bs);
        if (frame_id_numbers_present) {
            bs_get(&bs, 4);
            bs_get(&bs, 3);
        }
    }

    s->use_128x128_superblock = bs_get1(&bs);
    s->enable_filter_intra = bs_get1(&bs);
    s->enable_intra_edge_filter = bs_get1(&bs);

    if (!s->reduced_still_picture_header) {
        s->enable_interintra_compound = bs_get1(&bs);
        s->enable_masked_compound = bs_get1(&bs);
#ifdef AV1_BLOCK_STATS
    if (getenv("AV1_DBG_SEQFLAGS"))
        fprintf(stderr, "SEQFLAGS masked=%d jnt=%d warp=%d filterintra=%d ii=%d\n",
                s->enable_masked_compound, s->enable_jnt_comp,
                s->enable_warped_motion, s->enable_filter_intra,
                s->enable_interintra_compound);
#endif
        s->enable_warped_motion = bs_get1(&bs);
        s->enable_dual_filter = bs_get1(&bs);
        s->enable_order_hint = bs_get1(&bs);
        if (s->enable_order_hint) {
            s->enable_jnt_comp = bs_get1(&bs);
            s->enable_ref_frame_mvs = bs_get1(&bs);
        } else {
            s->enable_jnt_comp = 0;
            s->enable_ref_frame_mvs = 0;
        }
        s->seq_choose_screen_content_tools = bs_get1(&bs);
        if (s->seq_choose_screen_content_tools)
            s->enable_screen_content_tools = 1;
        else
            s->enable_screen_content_tools = bs_get1(&bs);
        if (s->enable_screen_content_tools) {
            s->seq_choose_integer_mv = bs_get1(&bs);
            if (!s->seq_choose_integer_mv)
                s->seq_force_integer_mv = bs_get1(&bs);
            else
                s->seq_force_integer_mv = -1;   /* SELECT */
        } else {
            s->seq_choose_integer_mv = 0;
            s->seq_force_integer_mv = 2;        /* force off: 0? see below */
        }
        if (s->enable_order_hint)
            s->order_hint_bits = bs_get(&bs, 3) + 1;
        else
            s->order_hint_bits = 0;
        s->enable_superres = bs_get1(&bs);
        s->enable_cdef = bs_get1(&bs);
        s->enable_restoration = bs_get1(&bs);
    } else {
        /* reduced_still_picture_header: the enable_* flags are all 0, but
         * spec 5.5.1 still reads enable_superres/enable_cdef/
         * enable_restoration AFTER the if/else -- in BOTH branches. */
        s->seq_choose_integer_mv = 1;   /* SELECT_INTEGER_MV: per-frame bit */
        s->seq_force_integer_mv = -1;   /* SELECT */
        s->order_hint_bits = 0;
        s->enable_superres = bs_get1(&bs);
        s->enable_cdef = bs_get1(&bs);
        s->enable_restoration = bs_get1(&bs);
    }

    /* color config (spec 5.5.2) */
    int high_bitdepth = bs_get1(&bs);
    int bit_depth = 8;
    int twelve_bit = 0;
    if (s->profile == 2 && high_bitdepth) {
        twelve_bit = bs_get1(&bs);
        bit_depth = twelve_bit ? 12 : 10;
    } else if (s->profile <= 2) {
        bit_depth = high_bitdepth ? 10 : 8;
    }
    s->bit_depth = bit_depth;
    if (s->profile == 1) {
        s->monochrome = 0;
    } else {
        s->monochrome = bs_get1(&bs);
    }
    int color_description_present = bs_get1(&bs);
    if (color_description_present) {
        s->color_primaries = bs_get(&bs, 8);
        s->transfer_characteristics = bs_get(&bs, 8);
        s->matrix_coefficients = bs_get(&bs, 8);
    } else {
        s->color_primaries = 2;
        s->transfer_characteristics = 2;
        s->matrix_coefficients = 2;
    }
    if (s->monochrome) {
        s->color_range = bs_get1(&bs);
        s->subsampling_x = 1;
        s->subsampling_y = 1;
        s->chroma_sample_position = 0;
        s->separate_uv_delta_q = 0;
    } else if (s->color_primaries == 1 &&   /* CP_BT_709 */
               s->transfer_characteristics == 13 &&  /* TC_SRGB */
               s->matrix_coefficients == 0) {  /* MC_IDENTITY */
        s->color_range = 1;
        s->subsampling_x = 0;
        s->subsampling_y = 0;
    } else {
        s->color_range = bs_get1(&bs);
        if (s->profile == 0) {
            s->subsampling_x = 1;
            s->subsampling_y = 1;
        } else if (s->profile == 1) {
            s->subsampling_x = 0;
            s->subsampling_y = 0;
        } else if (s->profile == 2) {
            if (bit_depth == 12) {
                s->subsampling_x = bs_get1(&bs);
                if (s->subsampling_x) s->subsampling_y = bs_get1(&bs);
                else s->subsampling_y = 0;
            } else {
                s->subsampling_x = 1;
                s->subsampling_y = 0;
            }
        }
        if (s->subsampling_x && s->subsampling_y)
            s->chroma_sample_position = bs_get(&bs, 2);
    }
    if (!s->monochrome)
        s->separate_uv_delta_q = bs_get1(&bs);
    s->film_grain_params_present = bs_get1(&bs);

    d->have_seq = 1;
    if (max_frame_width > 0) {
        s->max_frame_width = max_frame_width;
        s->max_frame_height = max_frame_height;
        if (d->width <= 0) d->width = max_frame_width;
        if (d->height <= 0) d->height = max_frame_height;
    }
    AV1LOG("  seq: profile=%d %dx%d bd=%d mono=%d ss=%d,%d sb128=%d "
           "ei=%d eief=%d eii=%d eem=%d emc=%d ewm=%d edf=%d eoh=%d ojb=%d "
           "ejc=%d erfm=%d scr=%d fgp=%d",
           s->profile, s->max_frame_width, s->max_frame_height, s->bit_depth,
           s->monochrome, s->subsampling_x, s->subsampling_y,
           s->use_128x128_superblock, s->enable_filter_intra,
           s->enable_intra_edge_filter, s->enable_interintra_compound,
           s->enable_masked_compound, s->enable_warped_motion,
           s->enable_dual_filter, s->enable_order_hint, s->order_hint_bits,
           s->enable_jnt_comp, s->enable_ref_frame_mvs,
           s->enable_screen_content_tools, s->film_grain_params_present);
    /* REFUSE unsupported chroma geometry + bit depths
     * CLEANLY. The whole decode below this point assumes 4:2:0 8-bit:
     * the plane-triple and legacy allocators always size chroma at
     * (bufW/2)x(bufH/2), the foundry instances hardcode
     * subsampling=(1,1)/bd=8, and the rgbconv present path is 4:2:0.
     * The parser used to ACCEPT 4:4:4 (profile 1), 4:2:2 (profile 2)
     * and 10/12-bit streams -- the first chroma TU then wrote at
     * 2x past the half-size plane (the deterministic pred_store page
     * fault on High-profile files; silent heap corruption when the
     * pages happened to stay mapped). Monochrome is 4:2:0-compatible
     * geometry (chroma planes exist unused) so it stays allowed. */
    if (s->bit_depth != 8 ||
        s->subsampling_x != 1 || s->subsampling_y != 1) {
        d->seq_unsupported = 1;
        AV1LOG("  seq: UNSUPPORTED geometry bd=%d ss=%d,%d "
               "(player is 4:2:0 8-bit) -- refusing\n",
               s->bit_depth, s->subsampling_x, s->subsampling_y);
    }
    return 0;
}

/* ------------------------------------------------------------------ */
/* Frame header (spec 5.9.2 and sub-syntaxes)                          */
/* ------------------------------------------------------------------ */
static int get_relative_dist_c(av1dec_t *d, int a, int b) {
    if (!d->seq.enable_order_hint) return 0;
    int diff = a - b;
    int m = 1 << (d->seq.order_hint_bits - 1);
    diff = (diff & (m - 1)) - (diff & m);
    return diff;
}

int av1_get_sign_bias(av1dec_t *d, int refFrame) {
    /* RefFrameSignBias[ref] = get_relative_dist(hint, OrderHint) > 0 */
    int refIdx = d->fr.ref_frame_idx[refFrame - AV1_LAST_FRAME];
    int hint = d->ref_order_hint[refIdx];
    return get_relative_dist_c(d, hint, d->order_hint) > 0;
}

static int read_delta_q(bs_t *bs) {
    int delta_coded = bs_get1(bs);
    if (!delta_coded) return 0;
    return bs_get_su(bs, 7);
}

/* superres_params (5.9.8) */
static void superres_params(av1dec_t *d, bs_t *bs) {
    av1_frame_t *f = &d->fr;
    int use_superres = 0;
    if (d->seq.enable_superres) use_superres = bs_get1(bs);
    if (use_superres) {
        int coded_denom = bs_get(bs, AV1_SUPERRES_DENOM_BITS);
        f->superres_denom = coded_denom + AV1_SUPERRES_DENOM_MIN;
    } else {
        f->superres_denom = AV1_SUPERRES_NUM;
    }
    f->use_superres = use_superres;
    f->upscaled_width = f->frame_width;
    if (use_superres) {
        f->frame_width = (f->upscaled_width * AV1_SUPERRES_NUM +
                          f->superres_denom / 2) / f->superres_denom;
    }
}

/* frame_size (5.9.5) */
static void frame_size(av1dec_t *d, bs_t *bs) {
    av1_frame_t *f = &d->fr;
    av1_seq_t *s = &d->seq;
    if (f->frame_size_override_flag) {
        f->frame_width = bs_get(bs, s->frame_width_bits) + 1;
        f->frame_height = bs_get(bs, s->frame_height_bits) + 1;
    } else {
        f->frame_width = s->max_frame_width;
        f->frame_height = s->max_frame_height;
    }
    superres_params(d, bs);
    /* compute_image_size (5.9.9); clamp to >=1 mi unit so that corrupt
     * or truncated headers cannot produce zero-size geometry (and a
     * divide-by-zero in tile_info). */
    f->mi_cols = 2 * ((f->frame_width + 7) >> 3);
    f->mi_rows = 2 * ((f->frame_height + 7) >> 3);
    if (f->mi_cols < 2) f->mi_cols = 2;
    if (f->mi_rows < 2) f->mi_rows = 2;
}

/* render_size (5.9.6) */
static void render_size(av1dec_t *d, bs_t *bs) {
    av1_frame_t *f = &d->fr;
    int diff = bs_get1(bs);
    if (diff) {
        f->render_width = bs_get(bs, 16) + 1;
        f->render_height = bs_get(bs, 16) + 1;
    } else {
        f->render_width = f->upscaled_width;
        f->render_height = f->frame_height;
    }
}

/* frame_size_with_refs (5.9.7) */
static void frame_size_with_refs(av1dec_t *d, bs_t *bs) {
    av1_frame_t *f = &d->fr;
    int found_ref = 0;
    for (int i = 0; i < AV1_REFS_PER_FRAME; i++) {
        found_ref = bs_get1(bs);
        if (found_ref) {
            int refIdx = f->ref_frame_idx[i];
            f->upscaled_width = d->ref_upscaled_w[refIdx];
            f->frame_width = f->upscaled_width;
            f->frame_height = d->ref_h[refIdx];
            f->render_width = d->ref_render_w[refIdx];
            f->render_height = d->ref_render_h[refIdx];
            break;
        }
    }
    if (!found_ref) {
        frame_size(d, bs);
        render_size(d, bs);
    } else {
        superres_params(d, bs);
        f->mi_cols = 2 * ((f->frame_width + 7) >> 3);
        f->mi_rows = 2 * ((f->frame_height + 7) >> 3);
    }
}

/* tile_info (5.9.15) */
static void tile_info(av1dec_t *d, bs_t *bs) {
    av1_frame_t *f = &d->fr;
    av1_seq_t *s = &d->seq;
    int sbShift = s->use_128x128_superblock ? 5 : 4;
    int sbSize = sbShift + 2;
    int sbCols = (f->mi_cols + (1 << sbShift) - 1) >> sbShift;
    int sbRows = (f->mi_rows + (1 << sbShift) - 1) >> sbShift;
    int maxTileWidthSb = AV1_MAX_TILE_WIDTH >> sbSize;
    int maxTileAreaSb = AV1_MAX_TILE_AREA >> (2 * sbSize);
    /* tile_log2: smallest k such that blkSize << k >= target */
    #define TILE_LOG2(blk, target) ({ int _k = 0; \
        while ((blk) << _k < (target)) _k++; _k; })
    int minLog2TileCols = TILE_LOG2(maxTileWidthSb, sbCols);
    int maxLog2TileCols = TILE_LOG2(1, sbCols < AV1_MAX_TILE_COLS
                                          ? sbCols : AV1_MAX_TILE_COLS);
    int maxLog2TileRows = TILE_LOG2(1, sbRows < AV1_MAX_TILE_ROWS
                                          ? sbRows : AV1_MAX_TILE_ROWS);
    int minLog2Tiles = minLog2TileCols >
        TILE_LOG2(maxTileAreaSb, sbRows * sbCols)
        ? minLog2TileCols
        : TILE_LOG2(maxTileAreaSb, sbRows * sbCols);
    #undef TILE_LOG2

    int uniform_tile_spacing_flag = bs_get1(bs);
    if (uniform_tile_spacing_flag) {
        f->tile_cols_log2 = minLog2TileCols;
        while (f->tile_cols_log2 < maxLog2TileCols) {
            if (bs_get1(bs)) f->tile_cols_log2++;
            else break;
        }
        int tileWidthSb = (sbCols + (1 << f->tile_cols_log2) - 1) >>
                          f->tile_cols_log2;
        int i = 0;
        for (int startSb = 0; startSb < sbCols; startSb += tileWidthSb) {
            f->mi_col_starts[i++] = startSb << sbShift;
        }
        f->mi_col_starts[i] = f->mi_cols;
        f->tile_cols = i;
        int minLog2TileRows = minLog2Tiles - f->tile_cols_log2;
        if (minLog2TileRows < 0) minLog2TileRows = 0;
        f->tile_rows_log2 = minLog2TileRows;
        while (f->tile_rows_log2 < maxLog2TileRows) {
            if (bs_get1(bs)) f->tile_rows_log2++;
            else break;
        }
        int tileHeightSb = (sbRows + (1 << f->tile_rows_log2) - 1) >>
                           f->tile_rows_log2;
        i = 0;
        for (int startSb = 0; startSb < sbRows; startSb += tileHeightSb)
            f->mi_row_starts[i++] = startSb << sbShift;
        f->mi_row_starts[i] = f->mi_rows;
        f->tile_rows = i;
    } else {
        int widestTileSb = 0, startSb = 0, i = 0;
        for (; startSb < sbCols; i++) {
            f->mi_col_starts[i] = startSb << sbShift;
            int maxWidth = sbCols - startSb < maxTileWidthSb
                           ? sbCols - startSb : maxTileWidthSb;
            int sizeSb = bs_get_ns(bs, maxWidth) + 1;
            widestTileSb = sizeSb > widestTileSb ? sizeSb : widestTileSb;
            startSb += sizeSb;
        }
        f->mi_col_starts[i] = f->mi_cols;
        f->tile_cols = i;
        f->tile_cols_log2 = av1_floor_log2i((uint32_t)f->tile_cols);
        int maxTileAreaSb2 = minLog2Tiles > 0
            ? (sbRows * sbCols) >> (minLog2Tiles + 1)
            : sbRows * sbCols;
        if (widestTileSb < 1) widestTileSb = 1;   /* corrupt-stream guard */
        int maxTileHeightSb = maxTileAreaSb2 / widestTileSb;
        if (maxTileHeightSb < 1) maxTileHeightSb = 1;
        startSb = 0;
        i = 0;
        for (; startSb < sbRows; i++) {
            f->mi_row_starts[i] = startSb << sbShift;
            int maxHeight = sbRows - startSb < maxTileHeightSb
                            ? sbRows - startSb : maxTileHeightSb;
            int sizeSb = bs_get_ns(bs, maxHeight) + 1;
            startSb += sizeSb;
        }
        f->mi_row_starts[i] = f->mi_rows;
        f->tile_rows = i;
        f->tile_rows_log2 = av1_floor_log2i((uint32_t)f->tile_rows);
    }
    if (f->tile_cols_log2 > 0 || f->tile_rows_log2 > 0) {
        int tileBits = f->tile_rows_log2 + f->tile_cols_log2;
        f->context_update_tile_id = bs_get(bs, tileBits);
        f->tile_size_bytes = bs_get(bs, 2) + 1;
    } else {
        f->context_update_tile_id = 0;
        f->tile_size_bytes = 1;
    }
    {
    static int ti_on = -1;
    if (ti_on < 0) ti_on = (getenv("BRAN_TITRACE") != NULL);
    if (ti_on)
        fprintf(stderr, "TILEINFO d=%p fc=%d tc=%d tr=%d tsb=%d\n",
                (void *)d, d->frame_counter, f->tile_cols, f->tile_rows,
                f->tile_size_bytes);
    }
}

/* quantization_params (5.9.12) */
static void quantization_params(av1dec_t *d, bs_t *bs) {
    av1_frame_t *f = &d->fr;
    int NumPlanes = d->planes;
    f->base_q_idx = bs_get(bs, 8);
    f->delta_q_y_dc = read_delta_q(bs);
    if (NumPlanes > 1) {
        int diff_uv_delta = 0;
        if (d->seq.separate_uv_delta_q) diff_uv_delta = bs_get1(bs);
        f->delta_q_u_dc = read_delta_q(bs);
        f->delta_q_u_ac = read_delta_q(bs);
        if (diff_uv_delta) {
            f->delta_q_v_dc = read_delta_q(bs);
            f->delta_q_v_ac = read_delta_q(bs);
        } else {
            f->delta_q_v_dc = f->delta_q_u_dc;
            f->delta_q_v_ac = f->delta_q_u_ac;
        }
    } else {
        f->delta_q_u_dc = 0; f->delta_q_u_ac = 0;
        f->delta_q_v_dc = 0; f->delta_q_v_ac = 0;
    }
    f->using_qmatrix = bs_get1(bs);
    if (f->using_qmatrix) {
        f->qm_y = bs_get(bs, 4);
        f->qm_u = bs_get(bs, 4);
        if (d->seq.separate_uv_delta_q) f->qm_v = bs_get(bs, 4);
        else f->qm_v = f->qm_u;
    }
}

/* segmentation_params (5.9.14) */
static void segmentation_params(av1dec_t *d, bs_t *bs) {
    av1_frame_t *f = &d->fr;
    f->segmentation_enabled = bs_get1(bs);
    if (f->segmentation_enabled) {
        if (f->primary_ref_frame == AV1_PRIMARY_REF_NONE) {
            f->segmentation_update_map = 1;
            f->segmentation_temporal_update = 0;
            f->segmentation_update_data = 1;
        } else {
            f->segmentation_update_map = bs_get1(bs);
            if (f->segmentation_update_map)
                f->segmentation_temporal_update = bs_get1(bs);
            else
                f->segmentation_temporal_update = 0;
            f->segmentation_update_data = bs_get1(bs);
        }
        if (f->segmentation_update_data) {
            for (int i = 0; i < AV1_MAX_SEGMENTS; i++) {
                for (int j = 0; j < AV1_SEG_LVL_MAX; j++) {
                    int feature_value = 0;
                    int feature_enabled = bs_get1(bs);
                    f->feature_enabled[i][j] = feature_enabled;
                    int clippedValue = 0;
                    if (feature_enabled) {
                        int bitsToRead = av1_seg_feature_bits[j];
                        int limit = av1_seg_feature_max[j];
                        if (av1_seg_feature_signed[j]) {
                            feature_value = bs_get_su(bs, 1 + bitsToRead);
                            clippedValue = av1_clip(feature_value, -limit,
                                                    limit);
                        } else {
                            feature_value = bs_get(bs, bitsToRead);
                            clippedValue = av1_clip(feature_value, 0, limit);
                        }
                    }
                    f->feature_data[i][j] = clippedValue;
                }
            }
        }
    } else {
        for (int i = 0; i < AV1_MAX_SEGMENTS; i++)
            for (int j = 0; j < AV1_SEG_LVL_MAX; j++) {
                f->feature_enabled[i][j] = 0;
                f->feature_data[i][j] = 0;
            }
    }
    f->seg_id_pre_skip = 0;
    f->last_active_seg_id = 0;
    for (int i = 0; i < AV1_MAX_SEGMENTS; i++)
        for (int j = 0; j < AV1_SEG_LVL_MAX; j++)
            if (f->feature_enabled[i][j]) {
                f->last_active_seg_id = i;
                if (j >= AV1_SEG_LVL_REF_FRAME) f->seg_id_pre_skip = 1;
            }
}

/* loop_filter_params (5.9.11) */
static void loop_filter_params(av1dec_t *d, bs_t *bs) {
    av1_frame_t *f = &d->fr;
    if (f->coded_lossless || f->allow_intrabc) {
        f->loop_filter_level[0] = 0;
        f->loop_filter_level[1] = 0;
        f->loop_filter_ref_deltas[AV1_INTRA_FRAME] = 1;
        f->loop_filter_ref_deltas[AV1_LAST_FRAME] = 0;
        f->loop_filter_ref_deltas[AV1_LAST2_FRAME] = 0;
        f->loop_filter_ref_deltas[AV1_LAST3_FRAME] = 0;
        f->loop_filter_ref_deltas[AV1_BWDREF_FRAME] = 0;
        f->loop_filter_ref_deltas[AV1_GOLDEN_FRAME] = -1;
        f->loop_filter_ref_deltas[AV1_ALTREF_FRAME] = -1;
        f->loop_filter_ref_deltas[AV1_ALTREF2_FRAME] = -1;
        f->loop_filter_mode_deltas[0] = 0;
        f->loop_filter_mode_deltas[1] = 0;
        return;
    }
    f->loop_filter_level[0] = bs_get(bs, 6);
    f->loop_filter_level[1] = bs_get(bs, 6);
    /* dav1d memsets the frame header before parsing, so fields that are
     * not read this frame are ZERO, not carried over (verified against
     * dav1d on lr_crf18: chroma-only levels after a luma-level-0 frame
     * must not resurrect the previous frame's stale chroma levels). */
    f->loop_filter_level[2] = 0;
    f->loop_filter_level[3] = 0;
    if (d->planes > 1) {
        if (f->loop_filter_level[0] || f->loop_filter_level[1]) {
            f->loop_filter_level[2] = bs_get(bs, 6);
            f->loop_filter_level[3] = bs_get(bs, 6);
        }
    }
    f->loop_filter_sharpness = bs_get(bs, 3);
    f->loop_filter_delta_enabled = bs_get1(bs);
    if (f->loop_filter_delta_enabled) {
        int loop_filter_delta_update = bs_get1(bs);
        if (loop_filter_delta_update) {
            for (int i = 0; i < AV1_TOTAL_REFS_PER_FRAME; i++) {
                if (bs_get1(bs))
                    /* spec 6.10.11: loop_filter_ref_deltas[i] su(1+6) --
                     * 7-bit two's complement (dav1d: get_sbits(gb,7)), NOT
                     * signed Exp-Golomb */
                    f->loop_filter_ref_deltas[i] = bs_get_su(bs, 7);
            }
            for (int i = 0; i < 2; i++) {
                if (bs_get1(bs))
                    f->loop_filter_mode_deltas[i] = bs_get_su(bs, 7);
            }
        }
    }
}

/* cdef_params (5.9.19) */
static void cdef_params(av1dec_t *d, bs_t *bs) {
    av1_frame_t *f = &d->fr;
    if (f->coded_lossless || f->allow_intrabc || !d->seq.enable_cdef) {
        f->cdef_bits = 0;
        f->cdef_y_pri[0] = 0;
        f->cdef_y_sec[0] = 0;
        f->cdef_uv_pri[0] = 0;
        f->cdef_uv_sec[0] = 0;
        f->cdef_damping = 3;
        f->cdef_zero[0] = 1;
        return;
    }
    f->cdef_damping = bs_get(bs, 2) + 3;
    f->cdef_bits = bs_get(bs, 2);
    for (int i = 0; i < (1 << f->cdef_bits); i++) {
        f->cdef_y_pri[i] = bs_get(bs, 4);
        f->cdef_y_sec[i] = bs_get(bs, 2);
        if (f->cdef_y_sec[i] == 3) f->cdef_y_sec[i] += 1;
        if (d->planes > 1) {
            f->cdef_uv_pri[i] = bs_get(bs, 4);
            f->cdef_uv_sec[i] = bs_get(bs, 2);
            if (f->cdef_uv_sec[i] == 3) f->cdef_uv_sec[i] += 1;
        }
    }
    /* frame-constant identity verdict per idx -- the walk's
     * (yP|yS|uP|uS)==0 test precomputed (same plane>1 mask). */
    for (int i = 0; i < (1 << f->cdef_bits); i++) {
        int uP = (d->planes > 1) ? f->cdef_uv_pri[i] : 0;
        int uS = (d->planes > 1) ? f->cdef_uv_sec[i] : 0;
        f->cdef_zero[i] =
            (f->cdef_y_pri[i] | f->cdef_y_sec[i] | uP | uS) ? 0 : 1;
    }
#ifdef AV1_BLKDBG
    if (getenv("AV1_DBG_CDEF")) {
        fprintf(stderr, "CDEFPARSE f%d.%d bitpos=%d bits=%d damp=%d",
                d->frame_counter, d->obu_seq, bs->bitpos, f->cdef_bits,
                f->cdef_damping);
        for (int i = 0; i < (1 << f->cdef_bits); i++)
            fprintf(stderr, " y%d=(%d,%d) uv%d=(%d,%d)", i,
                    f->cdef_y_pri[i], f->cdef_y_sec[i],
                    i, f->cdef_uv_pri[i], f->cdef_uv_sec[i]);
        fprintf(stderr, "\n");
    }
#endif
}

/* Allocate/reset the per-frame loop restoration unit arrays (spec 7.17).
 * Runs after lr_params (LoopRestorationSize final) and before any tile
 * decode (read_lr stores into these arrays). count_units_in_frame is
 * Max((frameSize + unitSize/2) / unitSize, 1) (spec 5.11.57). */
static int lr_units_frame_init(av1dec_t *d) {
    av1_frame_t *f = &d->fr;
    if (!f->uses_lr) {
        for (int p = 0; p < 3; p++)
            d->lr_unit_rows[p] = d->lr_unit_cols[p] = 0;
        return 0;
    }
    int maxEnt = 0;
#ifdef AV1_BLOCK_STATS
    {
        extern int av1_trace_syms;
        if (av1_trace_syms)
            fprintf(stderr, "LRGRID uses_lr=%d shift=%d uvshift=%d size0=%d "
                    "types=%d,%d,%d\n", f->uses_lr, f->lr_unit_shift,
                    f->lr_uv_shift, f->lr_size[0], f->lr_type[0],
                    f->lr_type[1], f->lr_type[2]);
    }
#endif
#ifdef AV1_BLOCK_STATS
    /* compact per-frame filter info (env: AV1_FRAMEINFO) */
    {
        static int fi_on = -1;
        if (fi_on < 0) fi_on = getenv("AV1_FRAMEINFO") ? 1 : 0;
        if (fi_on)
            fprintf(stderr, "FI fc=%d oh=%d uses_lr=%d lt=%d,%d,%d lrsh=%d,%d "
                    "cdefb=%d cdefd=%d dlf=%d,%d\n",
                    d->frame_counter, f->order_hint, f->uses_lr,
                    f->lr_type[0], f->lr_type[1], f->lr_type[2],
                    f->lr_unit_shift, f->lr_uv_shift, f->cdef_bits,
                    f->cdef_damping, f->delta_lf_present, f->delta_lf_multi);
    }
#endif
    for (int p = 0; p < 3; p++) {
        if (p >= d->planes || f->lr_type[p] == 0) {
            d->lr_unit_rows[p] = d->lr_unit_cols[p] = 0;
            continue;
        }
        int subX = p ? d->seq.subsampling_x : 0;
        int subY = p ? d->seq.subsampling_y : 0;
        int unitSize = f->lr_size[p];
        int planeW = (f->upscaled_width + subX) >> subX;
        int planeH = (f->frame_height + subY) >> subY;
        int rows = (planeH + (unitSize >> 1)) / unitSize;
        int cols = (planeW + (unitSize >> 1)) / unitSize;
        if (rows < 1) rows = 1;
        if (cols < 1) cols = 1;
        d->lr_unit_rows[p] = rows;
        d->lr_unit_cols[p] = cols;
        int ent = rows * cols;
        if (ent > maxEnt) maxEnt = ent;
    }
    if (maxEnt > d->lr_units_alloc) {
        for (int p = 0; p < 3; p++) {
            av1_lr_unit_t *nu =
                (av1_lr_unit_t *)realloc(d->lr_units[p],
                                          (size_t)maxEnt * sizeof(*nu));
            if (!nu) return -1;
            d->lr_units[p] = nu;
        }
        d->lr_units_alloc = maxEnt;
    }
    /* every unit starts as RESTORE_NONE; read_lr overwrites in parse order */
    for (int p = 0; p < 3; p++)
        if (d->lr_units[p])
            memset(d->lr_units[p], 0,
                   (size_t)d->lr_units_alloc * sizeof(av1_lr_unit_t));
    return 0;
}

/* lr_params (5.9.20) */
static void lr_params(av1dec_t *d, bs_t *bs) {
    av1_frame_t *f = &d->fr;
    static const int remap[4] = { 0, 2, 3, 4 };
    if (f->all_lossless || f->allow_intrabc || !d->seq.enable_restoration) {
        f->lr_type[0] = f->lr_type[1] = f->lr_type[2] = 0;
        f->uses_lr = 0;
        return;
    }
    f->uses_lr = 0;
    int usesChromaLr = 0;
    for (int i = 0; i < d->planes; i++) {
        int lr_type = bs_get(bs, 2);
        f->lr_type[i] = remap[lr_type];
        if (f->lr_type[i] != 0) {
            f->uses_lr = 1;
            if (i > 0) usesChromaLr = 1;
        }
    }
    if (f->uses_lr) {
        int lr_unit_shift;
        if (d->seq.use_128x128_superblock) {
            lr_unit_shift = bs_get1(bs);
            lr_unit_shift++;
        } else {
            lr_unit_shift = bs_get1(bs);
            if (lr_unit_shift) {
                int extra = bs_get1(bs);
                lr_unit_shift += extra;
            }
        }
        f->lr_unit_shift = lr_unit_shift;
        f->lr_size[0] = AV1_RESTORATION_TILESIZE_MAX >> (2 - lr_unit_shift);
        int lr_uv_shift = 0;
        if (d->seq.subsampling_x && d->seq.subsampling_y && usesChromaLr) {
            lr_uv_shift = bs_get1(bs);
        }
        f->lr_uv_shift = lr_uv_shift;
        f->lr_size[1] = f->lr_size[0] >> lr_uv_shift;
        f->lr_size[2] = f->lr_size[0] >> lr_uv_shift;
    }
}

/* skip_mode_params (5.9.22) */
static void skip_mode_params(av1dec_t *d, bs_t *bs) {
    av1_frame_t *f = &d->fr;
    int skipModeAllowed = 0;
    if (!(f->FrameIsIntra || !f->reference_select || !d->seq.enable_order_hint)) {
        int forwardIdx = -1, backwardIdx = -1;
        int forwardHint = 0, backwardHint = 0;
        for (int i = 0; i < AV1_REFS_PER_FRAME; i++) {
            int refHint = d->ref_order_hint[f->ref_frame_idx[i]];
            if (get_relative_dist_c(d, refHint, d->order_hint) < 0) {
                if (forwardIdx < 0 ||
                    get_relative_dist_c(d, refHint, forwardHint) > 0) {
                    forwardIdx = i;
                    forwardHint = refHint;
                }
            } else if (get_relative_dist_c(d, refHint, d->order_hint) > 0) {
                if (backwardIdx < 0 ||
                    get_relative_dist_c(d, refHint, backwardHint) < 0) {
                    backwardIdx = i;
                    backwardHint = refHint;
                }
            }
        }
        if (forwardIdx < 0) {
            skipModeAllowed = 0;
        } else if (backwardIdx >= 0) {
            skipModeAllowed = 1;
            f->skip_mode_frame[0] = AV1_LAST_FRAME +
                (forwardIdx < backwardIdx ? forwardIdx : backwardIdx);
            f->skip_mode_frame[1] = AV1_LAST_FRAME +
                (forwardIdx > backwardIdx ? forwardIdx : backwardIdx);
        } else {
            int secondForwardIdx = -1;
            int secondForwardHint = 0;
            for (int i = 0; i < AV1_REFS_PER_FRAME; i++) {
                int refHint = d->ref_order_hint[f->ref_frame_idx[i]];
                if (get_relative_dist_c(d, refHint, forwardHint) < 0) {
                    if (secondForwardIdx < 0 ||
                        get_relative_dist_c(d, refHint, secondForwardHint) > 0) {
                        secondForwardIdx = i;
                        secondForwardHint = refHint;
                    }
                }
            }
            if (secondForwardIdx < 0) {
                skipModeAllowed = 0;
            } else {
                skipModeAllowed = 1;
                f->skip_mode_frame[0] = AV1_LAST_FRAME +
                    (forwardIdx < secondForwardIdx ? forwardIdx
                                                   : secondForwardIdx);
                f->skip_mode_frame[1] = AV1_LAST_FRAME +
                    (forwardIdx > secondForwardIdx ? forwardIdx
                                                   : secondForwardIdx);
            }
        }
    }
    if (skipModeAllowed) f->skip_mode_present = bs_get1(bs);
    else f->skip_mode_present = 0;
}

/* read_global_param (5.9.25) */
#define GM_ABS_ALPHA_BITS 12
#define GM_ALPHA_PREC_BITS 15
#define GM_ABS_TRANS_BITS 12
#define GM_TRANS_PREC_BITS 6
#define GM_ABS_TRANS_ONLY_BITS 9
#define GM_TRANS_ONLY_PREC_BITS 3
#define WARPEDMODEL_PREC_BITS 16

static int decode_signed_subexp_with_ref(bs_t *bs, int low, int high, int r) {
    int mx = high - low;
    /* decode_subexp (5.9.28) */
    int i = 0, mk = 0, k = 3;
    int v;
    for (;;) {
        int b2 = i ? k + i - 1 : k;
        int a = 1 << b2;
        if (mx <= mk + 3 * a) {
            v = bs_get_ns(bs, mx - mk) + mk;
            break;
        } else {
            int more = bs_get1(bs);
            if (more) {
                i++;
                mk += a;
            } else {
                v = bs_get(bs, b2) + mk;
                break;
            }
        }
    }
    /* decode_unsigned_subexp_with_ref (5.9.27): the spec nests
     * signed( low, high, r ) -> unsigned( mx = high - low, r - low ).
     * The recenter reference is r - low, NOT r. (Previously the outer r
     * was passed straight through, so with r == 0 the recenter collapsed
     * to the identity and every global-motion param decoded wrong --
     * same bit consumption (the subexp bits precede the recenter), so
     * every bit-exactness gate stayed green while the VALUES diverged:
     * the first GM stream, sosorry f397+, decoded 11.5%-zoom garbage.) */
    int rr = r - low;
    int res;
    if ((rr << 1) <= mx) {
        /* inverse_recenter (5.9.29) */
        if (v > 2 * rr) res = v;
        else if (v & 1) res = rr - ((v + 1) >> 1);
        else res = rr + (v >> 1);
    } else {
        int rv = mx - 1 - rr;
        int iv;
        if (v > 2 * rv) iv = v;
        else if (v & 1) iv = rv - ((v + 1) >> 1);
        else iv = rv + (v >> 1);
        res = mx - 1 - iv;
    }
    return res + low;
}

static void read_global_param(av1dec_t *d, bs_t *bs, int type, int ref,
                              int idx, const int prev[AV1_TOTAL_REFS_PER_FRAME][6]) {
    av1_frame_t *f = &d->fr;
    int absBits = GM_ABS_ALPHA_BITS;
    int precBits = GM_ALPHA_PREC_BITS;
    if (idx < 2) {
        if (type == 1) {   /* TRANSLATION */
            absBits = GM_ABS_TRANS_ONLY_BITS -
                      (f->allow_high_precision_mv ? 0 : 1);
            precBits = GM_TRANS_ONLY_PREC_BITS -
                       (f->allow_high_precision_mv ? 0 : 1);
        } else {
            absBits = GM_ABS_TRANS_BITS;
            precBits = GM_TRANS_PREC_BITS;
        }
    }
    int precDiff = WARPEDMODEL_PREC_BITS - precBits;
    int round = (idx % 3) == 2 ? (1 << WARPEDMODEL_PREC_BITS) : 0;
    int sub = (idx % 3) == 2 ? (1 << precBits) : 0;
    int mx = 1 << absBits;
    /* spec 5.9.25: r is predicted from PrevGmParams -- the gm_params of
     * the primary reference slot (load_previous, 7.21), identity default
     * (setup_past_independence) when primary_ref_frame is NONE. */
    int r = (prev[ref][idx] >> precDiff) - sub;
#ifdef AV1_PRED_DUMP
    if (getenv("AV1_DBG_GM"))
        fprintf(stderr, "GMP ref%d idx%d type=%d start=%d r=%d\n",
                ref, idx, type, bs->bitpos, r);
#endif
    int32_t v32 = decode_signed_subexp_with_ref(bs, -mx, mx + 1, r);
#ifdef AV1_PRED_DUMP
    if (getenv("AV1_DBG_GM"))
        fprintf(stderr, "GMP ref%d idx%d end=%d v=%d\n", ref, idx, bs->bitpos,
                v32);
#endif
    /* spec writes v << precDiff; use 64-bit math so garbage/desynced
     * values can never overflow int (identical for valid ranges). */
    int64_t v64 = (int64_t)v32 * (1 << precDiff) + round;
    if (v64 > 2147483647) v64 = 2147483647;
    if (v64 < -2147483648LL) v64 = -2147483648LL;
    f->gm_params[ref][idx] = (int32_t)v64;
}

/* global_motion_params (5.9.24) */
static void global_motion_params(av1dec_t *d, bs_t *bs) {
    av1_frame_t *f = &d->fr;
    for (int ref = 0; ref < AV1_TOTAL_REFS_PER_FRAME; ref++) {
        f->gm_type[ref] = 0;
        for (int i = 0; i < 6; i++)
            f->gm_params[ref][i] = (i % 3 == 2) ? (1 << WARPEDMODEL_PREC_BITS)
                                                : 0;
    }
    f->no_global_motion = 1;   /* all IDENTITY until proven otherwise */
    if (f->FrameIsIntra) return;
    /* PrevGmParams: identity default (setup_past_independence); if
     * primary_ref_frame != NONE, load_previous (7.21) sets it to
     * SavedGmParams[ ref_frame_idx[primary_ref_frame] ]. */
    int prev[AV1_TOTAL_REFS_PER_FRAME][6];
    for (int ref = 0; ref < AV1_TOTAL_REFS_PER_FRAME; ref++)
        for (int i = 0; i < 6; i++)
            prev[ref][i] = (i % 3 == 2) ? (1 << WARPEDMODEL_PREC_BITS) : 0;
    if (f->primary_ref_frame != AV1_PRIMARY_REF_NONE) {
        int slot = f->ref_frame_idx[f->primary_ref_frame];
        if (slot >= 0 && slot < AV1_NUM_REF_FRAMES && d->ref_valid[slot])
            memcpy(prev, d->saved_gm_params[slot], sizeof prev);
    }
#ifdef AV1_PRED_DUMP
    int gm_dbg = getenv("AV1_DBG_GM") != NULL;
#endif
    for (int ref = AV1_LAST_FRAME; ref <= AV1_ALTREF_FRAME; ref++) {
        int is_global = bs_get1(bs);
        int type = 0;
        if (is_global) {
            int is_rot_zoom = bs_get1(bs);
            if (is_rot_zoom) {
                type = 2;   /* ROTZOOM (spec: IDENTITY=0, TRANSLATION=1,
                              ROTZOOM=2, AFFINE=3) */
            } else {
                int is_translation = bs_get1(bs);
                type = is_translation ? 1 : 3;   /* TRANSLATION / AFFINE */
            }
        }
#ifdef AV1_PRED_DUMP
        if (gm_dbg)
            fprintf(stderr, "GM ref%d type=%d bit=%d hp=%d\n", ref, type,
                    bs->bitpos, f->allow_high_precision_mv);
#endif
        f->gm_type[ref] = type;
        if (type >= 2) {   /* ROTZOOM or AFFINE */
            read_global_param(d, bs, type, ref, 2, prev);
            read_global_param(d, bs, type, ref, 3, prev);
            if (type == 3) {   /* AFFINE */
                read_global_param(d, bs, type, ref, 4, prev);
                read_global_param(d, bs, type, ref, 5, prev);
            } else {
                f->gm_params[ref][4] = -f->gm_params[ref][3];
                f->gm_params[ref][5] = f->gm_params[ref][2];
            }
        }
        if (type >= 1) {   /* TRANSLATION or above */
            read_global_param(d, bs, type, ref, 0, prev);
            read_global_param(d, bs, type, ref, 1, prev);
        }
    }
    /* no_global_motion flag (see av1_internal.h) */
    f->no_global_motion = 1;
    for (int ref = AV1_LAST_FRAME; ref <= AV1_ALTREF_FRAME; ref++)
        if (f->gm_type[ref]) { f->no_global_motion = 0; break; }
}

/* film_grain_params (5.9.30): parse AND store. The params are saved per
 * ref slot (save_grain_params, spec 7.20) and applied to the OUTPUT
 * planes by av1_film_grain_output (spec 7.18.3). */
static void av1_grain_reset(av1_grain_t *g) {
    memset(g, 0, sizeof *g);
    g->apply_grain = 0;
}

static void film_grain_params(av1dec_t *d, bs_t *bs) {
    av1_frame_t *f = &d->fr;
    av1_grain_t *g = &f->grain;
#ifdef AV1_PRED_DUMP
    int grain_dbg = getenv("AV1_DBG_GRAIN") != NULL;
    if (grain_dbg)
        fprintf(stderr, "GRAININ pkt=%d.%d seqfg=%d show=%d showable=%d\n",
                d->frame_counter, d->obu_seq, d->seq.film_grain_params_present,
                f->show_frame, f->showable_frame);
#endif
    if (!d->seq.film_grain_params_present ||
        (!f->show_frame && !f->showable_frame)) {
        av1_grain_reset(g);
        return;
    }
    g->apply_grain = bs_get1(bs);
#ifdef AV1_PRED_DUMP
    if (grain_dbg)
        fprintf(stderr, "GRAINAP pkt=%d.%d apply=%d\n", d->frame_counter,
                d->obu_seq, g->apply_grain);
#endif
    if (!g->apply_grain) {
        av1_grain_reset(g);
        return;
    }
    g->grain_seed = (int)bs_get(bs, 16);
    int update_grain;
    if (f->frame_type == AV1_INTER_FRAME) update_grain = bs_get1(bs);
    else update_grain = 1;
    if (!update_grain) {
        int ref_idx = (int)bs_get(bs, 3);
        /* tempGrainSeed = grain_seed; load all params from the saved slot;
         * then restore the freshly read seed (spec 5.9.30). */
        int temp_seed = g->grain_seed;
        if (ref_idx >= 0 && ref_idx < AV1_NUM_REF_FRAMES)
            *g = d->saved_grain[ref_idx];
        g->grain_seed = temp_seed;
        return;
    }
    /* fresh params: zero everything first so unparsed coefficient
     * arrays stay deterministic (spec note: values may be "unused";
     * determinism requires them defined). */
    {
        int keep_apply = 1;
        int keep_seed = g->grain_seed;
        memset(g, 0, sizeof *g);
        g->apply_grain = keep_apply;
        g->grain_seed = keep_seed;
    }
    g->num_y_points = (int)bs_get(bs, 4);
    for (int i = 0; i < g->num_y_points; i++) {
        g->point_y_value[i] = (int)bs_get(bs, 8);
        g->point_y_scaling[i] = (int)bs_get(bs, 8);
    }
    g->chroma_scaling_from_luma = 0;
    if (!d->seq.monochrome) g->chroma_scaling_from_luma = bs_get1(bs);
    g->num_cb_points = 0;
    g->num_cr_points = 0;
    if (d->seq.monochrome || g->chroma_scaling_from_luma ||
        (d->seq.subsampling_x == 1 && d->seq.subsampling_y == 1 &&
         g->num_y_points == 0)) {
        g->num_cb_points = 0;
        g->num_cr_points = 0;
    } else {
        g->num_cb_points = (int)bs_get(bs, 4);
        for (int i = 0; i < g->num_cb_points; i++) {
            g->point_cb_value[i] = (int)bs_get(bs, 8);
            g->point_cb_scaling[i] = (int)bs_get(bs, 8);
        }
        g->num_cr_points = (int)bs_get(bs, 4);
        for (int i = 0; i < g->num_cr_points; i++) {
            g->point_cr_value[i] = (int)bs_get(bs, 8);
            g->point_cr_scaling[i] = (int)bs_get(bs, 8);
        }
    }
    g->grain_scaling_minus_8 = (int)bs_get(bs, 2);
    g->ar_coeff_lag = (int)bs_get(bs, 2);
    int numPosLuma = 2 * g->ar_coeff_lag * (g->ar_coeff_lag + 1);
    int numPosChroma;
    if (g->num_y_points) {
        numPosChroma = numPosLuma + 1;
        for (int i = 0; i < numPosLuma; i++)
            g->ar_coeffs_y[i] = (int)bs_get(bs, 8);
    } else {
        numPosChroma = numPosLuma;
    }
    if (g->chroma_scaling_from_luma || g->num_cb_points)
        for (int i = 0; i < numPosChroma; i++)
            g->ar_coeffs_cb[i] = (int)bs_get(bs, 8);
    if (g->chroma_scaling_from_luma || g->num_cr_points)
        for (int i = 0; i < numPosChroma; i++)
            g->ar_coeffs_cr[i] = (int)bs_get(bs, 8);
    g->ar_coeff_shift_minus_6 = (int)bs_get(bs, 2);
    g->grain_scale_shift = (int)bs_get(bs, 2);
    if (g->num_cb_points) {
        g->cb_mult = (int)bs_get(bs, 8);
        g->cb_luma_mult = (int)bs_get(bs, 8);
        g->cb_offset = (int)bs_get(bs, 9);
    }
    if (g->num_cr_points) {
        g->cr_mult = (int)bs_get(bs, 8);
        g->cr_luma_mult = (int)bs_get(bs, 8);
        g->cr_offset = (int)bs_get(bs, 9);
    }
    g->overlap_flag = bs_get1(bs);
    g->clip_to_restricted_range = bs_get1(bs);
#ifdef AV1_PRED_DUMP
    if (getenv("AV1_DBG_GRAIN"))
        fprintf(stderr, "GRAIN pkt=%d.%d apply=%d seed=%d update=%d ny=%d "
                "ncb=%d ncr=%d cfl=%d lag=%d shift=%d,%d overlap=%d clip=%d\n",
                d->frame_counter, d->obu_seq, g->apply_grain, g->grain_seed,
                update_grain, g->num_y_points, g->num_cb_points,
                g->num_cr_points, g->chroma_scaling_from_luma, g->ar_coeff_lag,
                g->ar_coeff_shift_minus_6, g->grain_scale_shift,
                g->overlap_flag, g->clip_to_restricted_range);
#endif
}

/* set_frame_refs (7.8) - simplified: only used with short signaling */
static void set_frame_refs(av1dec_t *d, bs_t *bs) {
    (void)d; (void)bs;
    /* frame_refs_short_signaling is rare in practice; when present the
     * long-form indices are computed by this process. Not implemented. */
}

/* uncompressed_header (5.9.2) */
static int parse_frame_header(av1dec_t *d, const uint8_t *data, int size,
                              int *header_bits) {
    av1_frame_t *f = &d->fr;
    av1_seq_t *s = &d->seq;
    /* A frame header can only be interpreted after a sequence header;
     * without one the geometry fields are undefined (would FPE later).
     * Streams that start mid-GOP (e.g. IVF cut without seq OBU) are
     * rejected until the next sequence header arrives. */
    if (!d->have_seq) return -1;
    bs_t bs; bs_init(&bs, data, size);

    f->FrameIsIntra = 0;
    f->allow_intrabc = 0;

    if (s->reduced_still_picture_header) {
        f->frame_type = AV1_KEY_FRAME;
        f->FrameIsIntra = 1;
        f->show_frame = 1;
        f->showable_frame = 0;
        f->error_resilient_mode = 1;
    } else {
        int show_existing_frame = bs_get1(&bs);
        if (show_existing_frame) {
            int frame_to_show_map_idx = bs_get(&bs, 3);
            if (s->decoder_model_info_present && !s->equal_picture_interval) {
                /* temporal_point_info: assumes equal intervals unsupported */
                int n = s->buffer_delay_length;
                bs_get(&bs, n);   /* simplified */
            }
            f->refresh_frame_flags = 0;
            f->frame_type = d->ref_type[frame_to_show_map_idx];
            if (f->frame_type == AV1_KEY_FRAME)
                f->refresh_frame_flags = 255;
            /* load_grain_params(frame_to_show_map_idx) (spec 5.9.2):
             * the shown frame is output with the SLOT's grain params. */
            if (s->film_grain_params_present)
                f->grain = d->saved_grain[frame_to_show_map_idx];
            /* show the saved frame: handled by caller */
            f->show_existing_slot = frame_to_show_map_idx;
            *header_bits = bs.bitpos;
            return 1;   /* signal show-existing */
        }
        f->frame_type = bs_get(&bs, 2);
        f->FrameIsIntra = (f->frame_type == AV1_INTRA_ONLY_FRAME ||
                           f->frame_type == AV1_KEY_FRAME);
        f->show_frame = bs_get1(&bs);
        if (f->show_frame && s->decoder_model_info_present &&
            !s->equal_picture_interval) {
            int n = s->buffer_delay_length;
            bs_get(&bs, n);
        }
        if (f->show_frame) {
            f->showable_frame = f->frame_type != AV1_KEY_FRAME;
        } else {
            f->showable_frame = bs_get1(&bs);
        }
        if (f->frame_type == AV1_SWITCH_FRAME ||
            (f->frame_type == AV1_KEY_FRAME && f->show_frame)) {
            f->error_resilient_mode = 1;
        } else {
            f->error_resilient_mode = bs_get1(&bs);
        }
    }

    if (f->frame_type == AV1_KEY_FRAME && f->show_frame) {
        for (int i = 0; i < AV1_NUM_REF_FRAMES; i++) {
            d->ref_valid[i] = 0;
            d->ref_order_hint[i] = 0;
        }
    }

    f->disable_cdf_update = bs_get1(&bs);
    if (s->seq_choose_screen_content_tools) {
        f->allow_screen_content_tools = bs_get1(&bs);
    } else {
        f->allow_screen_content_tools = s->enable_screen_content_tools;
    }
    if (f->allow_screen_content_tools) {
        if (s->seq_choose_integer_mv) {
            f->force_integer_mv = bs_get1(&bs);
        } else {
            f->force_integer_mv = s->seq_force_integer_mv;
        }
    } else {
        f->force_integer_mv = 0;
    }
    if (f->FrameIsIntra) f->force_integer_mv = 1;

    /* frame_id_numbers_present not stored (unsupported stream feature) */

    if (f->frame_type == AV1_SWITCH_FRAME)
        f->frame_size_override_flag = 1;
    else if (s->reduced_still_picture_header)
        f->frame_size_override_flag = 0;
    else
        f->frame_size_override_flag = bs_get1(&bs);

    f->order_hint = 0;
    if (s->enable_order_hint)
        f->order_hint = bs_get(&bs, s->order_hint_bits);
    d->order_hint = f->order_hint;

    if (f->FrameIsIntra || f->error_resilient_mode) {
        f->primary_ref_frame = AV1_PRIMARY_REF_NONE;
    } else {
        f->primary_ref_frame = bs_get(&bs, 3);
    }

    if (s->decoder_model_info_present) {
        int br_present = bs_get1(&bs);
        if (br_present) {
            for (int op = 0; op < s->operating_points_cnt; op++) {
                if (s->decoder_model_present[op]) {
                    bs_get(&bs, s->buffer_delay_length);
                }
            }
        }
    }

    f->allow_high_precision_mv = 0;
    f->use_ref_frame_mvs = 0;
    if (f->frame_type == AV1_SWITCH_FRAME ||
        (f->frame_type == AV1_KEY_FRAME && f->show_frame)) {
        f->refresh_frame_flags = 255;
    } else {
        f->refresh_frame_flags = bs_get(&bs, 8);
    }

    if (!f->FrameIsIntra || f->refresh_frame_flags != 255) {
        if (f->error_resilient_mode && s->enable_order_hint) {
            for (int i = 0; i < AV1_NUM_REF_FRAMES; i++) {
                int ref_order_hint = bs_get(&bs, s->order_hint_bits);
                if (ref_order_hint != d->ref_order_hint[i])
                    d->ref_valid[i] = 0;
            }
        }
    }

    if (f->FrameIsIntra) {
        frame_size(d, &bs);
        render_size(d, &bs);
        if (f->allow_screen_content_tools &&
            f->upscaled_width == f->frame_width) {
            f->allow_intrabc = bs_get1(&bs);
        }
    } else {
        if (!s->enable_order_hint) {
            f->frame_refs_short_signaling = 0;
        } else {
            f->frame_refs_short_signaling = bs_get1(&bs);
            if (f->frame_refs_short_signaling) {
                int last_frame_idx = bs_get(&bs, 3);
                int gold_frame_idx = bs_get(&bs, 3);
                f->ref_frame_idx[0] = last_frame_idx;
                f->ref_frame_idx[4 - 1] = gold_frame_idx;
                set_frame_refs(d, &bs);
            }
        }
        for (int i = 0; i < AV1_REFS_PER_FRAME; i++) {
            if (!f->frame_refs_short_signaling)
                f->ref_frame_idx[i] = bs_get(&bs, 3);
        }
        if (f->frame_size_override_flag && !f->error_resilient_mode) {
            frame_size_with_refs(d, &bs);
        } else {
            frame_size(d, &bs);
            render_size(d, &bs);
        }
        if (f->force_integer_mv) {
            f->allow_high_precision_mv = 0;
        } else {
            f->allow_high_precision_mv = bs_get1(&bs);
        }
        /* read_interpolation_filter (5.9.10) */
        {
            int is_filter_switchable = bs_get1(&bs);
            if (is_filter_switchable)
                f->interpolation_filter = 4;   /* SWITCHABLE */
            else
                f->interpolation_filter = bs_get(&bs, 2);
        }
        f->is_motion_mode_switchable = bs_get1(&bs);
        if (f->error_resilient_mode || !s->enable_ref_frame_mvs) {
            f->use_ref_frame_mvs = 0;
        } else {
            f->use_ref_frame_mvs = bs_get1(&bs);
        }
        /* debug gate (default off): stop reading temporal candidates from
         * a given packet (frame_counter value) onward -- differential
         * diagnosis of the motion-field chain; no effect when unset */
        if (f->use_ref_frame_mvs) {
            static int mfmv_off_from = -1;
            if (mfmv_off_from < 0) {
                const char *e = getenv("AV1_MFMV_OFF_FROM");
                mfmv_off_from = e ? atoi(e) : (1 << 30);
            }
            if (d->frame_counter >= mfmv_off_from) f->use_ref_frame_mvs = 0;
        }
    }

    if (s->reduced_still_picture_header || f->disable_cdf_update)
        f->disable_frame_end_update_cdf = 1;
    else
        f->disable_frame_end_update_cdf = bs_get1(&bs);

    /* CDF selection (primary_ref_frame) */
    if (f->primary_ref_frame == AV1_PRIMARY_REF_NONE) {
        int qctx = f->base_q_idx <= 20 ? 0 :
                   f->base_q_idx <= 60 ? 1 :
                   f->base_q_idx <= 120 ? 2 : 3;
        (void)qctx;
        /* done later after quantization_params (needs base_q_idx) */
        f->need_cdf_init = 1;
        /* setup_past_independence (6.8.4): previous segment ids cleared.
         * prev_segment_ids may still be NULL before the first allocation
         * (mi grid not yet sized on frame 0). */
        if (d->prev_segment_ids && d->mi.mi_stride > 0)
            memset(d->prev_segment_ids, 0,
                   (size_t)d->mi.mi_stride * (d->mi.mi_rows + 16));
        for (int ref = 0; ref < AV1_TOTAL_REFS_PER_FRAME; ref++) {
            f->gm_type[ref] = 0;
            for (int i = 0; i < 6; i++)
                f->gm_params[ref][i] =
                    (i % 3 == 2) ? (1 << WARPEDMODEL_PREC_BITS) : 0;
        }
        f->no_global_motion = 1;   /* setup_past_independence: identity */
        f->loop_filter_delta_enabled = 1;
        f->loop_filter_ref_deltas[AV1_INTRA_FRAME] = 1;
        f->loop_filter_ref_deltas[AV1_LAST_FRAME] = 0;
        f->loop_filter_ref_deltas[AV1_LAST2_FRAME] = 0;
        f->loop_filter_ref_deltas[AV1_LAST3_FRAME] = 0;
        f->loop_filter_ref_deltas[AV1_BWDREF_FRAME] = 0;
        f->loop_filter_ref_deltas[AV1_GOLDEN_FRAME] = -1;
        f->loop_filter_ref_deltas[AV1_ALTREF_FRAME] = -1;
        f->loop_filter_ref_deltas[AV1_ALTREF2_FRAME] = -1;
        f->loop_filter_mode_deltas[0] = 0;
        f->loop_filter_mode_deltas[1] = 0;
    } else {
        f->need_cdf_init = 0;
        /* load_cdfs: done after header (frame geometry may change) */
    }

    tile_info(d, &bs);
    quantization_params(d, &bs);
#ifdef AV1_BLOCK_STATS
    if (getenv("AV1_HDRBITS")) fprintf(stderr, "HBITS after quant=%d\n", bs.bitpos);
#endif
    segmentation_params(d, &bs);
#ifdef AV1_BLOCK_STATS
    if (getenv("AV1_HDRBITS")) {
        fprintf(stderr, "HBITS after seg=%d seg_en=%d pre_skip=%d lastact=%d\n", bs.bitpos, d->fr.segmentation_enabled, d->fr.seg_id_pre_skip, d->fr.last_active_seg_id);
        if (getenv("AV1_SEGDBG")) {
            for (int i = 0; i < 8; i++) {
                fprintf(stderr, "SEGDUMP seg%d:", i);
                for (int j = 0; j < 8; j++)
                    fprintf(stderr, " %d/%d", d->fr.feature_enabled[i][j], d->fr.feature_data[i][j]);
                fprintf(stderr, "\n");
            }
        }
    }
#endif
    /* delta_q_params (5.9.17): delta_q_res is f(2) -- the raw 2-bit
     * value (the left shift applied to decoded deltas), NOT a scale. */
    f->delta_q_present = 0;
    f->delta_q_res = 0;
    if (f->base_q_idx > 0)
        f->delta_q_present = bs_get1(&bs);
    if (f->delta_q_present)
        f->delta_q_res = bs_get(&bs, 2);
    /* delta_lf_params (5.9.18): delta_lf_res is likewise f(2). */
    f->delta_lf_present = 0;
    f->delta_lf_res = 0;
    f->delta_lf_multi = 0;
    if (f->delta_q_present) {
        if (!f->allow_intrabc)
            f->delta_lf_present = bs_get1(&bs);
        if (f->delta_lf_present) {
            f->delta_lf_res = bs_get(&bs, 2);
            f->delta_lf_multi = bs_get1(&bs);
        }
    }

    /* init_coeff_cdfs / load_previous_segment_ids */
    if (f->primary_ref_frame == AV1_PRIMARY_REF_NONE) {
        f->need_cdf_init = 1;
    } else {
        int prevFrame = f->ref_frame_idx[f->primary_ref_frame];
        /* prev_segment_ids is read ONLY inside the tile decode's
         * segmentation_enabled block (av1_tile.c read_segment_seq /
         * predictedSegmentId walk), so a seg-off frame can skip the
         * load entirely -- 553KB of memcpy per 4K frame disappears.
         * Seg-on frames keep the spec load (saved array copy, or the
         * zero fallback on geometry mismatch / missing slot). */
        if (f->segmentation_enabled) {
            if (d->saved_segment_ids[prevFrame] &&
                d->ref_mi_cols[prevFrame] == f->mi_cols &&
                d->ref_mi_rows[prevFrame] == f->mi_rows) {
                memcpy(d->prev_segment_ids, d->saved_segment_ids[prevFrame],
                       (size_t)d->mi.mi_stride * d->mi.mi_rows);
            } else {
                memset(d->prev_segment_ids, 0,
                       (size_t)d->mi.mi_stride * (d->mi.mi_rows + 16));
            }
        }
    }

    /* CodedLossless / AllLossless */
    {
        int CodedLossless = 1;
        for (int segmentId = 0; segmentId < AV1_MAX_SEGMENTS; segmentId++) {
            int qindex;
            if (f->segmentation_enabled &&
                f->feature_enabled[segmentId][AV1_SEG_LVL_ALT_Q]) {
                qindex = f->base_q_idx +
                         f->feature_data[segmentId][AV1_SEG_LVL_ALT_Q];
                qindex = av1_clip(qindex, 0, 255);
            } else {
                qindex = f->base_q_idx;
            }
            int losslessArray = qindex == 0 && f->delta_q_y_dc == 0 &&
                                f->delta_q_u_ac == 0 &&
                                f->delta_q_u_dc == 0 &&
                                f->delta_q_v_ac == 0 &&
                                f->delta_q_v_dc == 0;
            if (!losslessArray) CodedLossless = 0;
        }
        f->coded_lossless = CodedLossless;
        f->all_lossless = CodedLossless && (f->frame_width == f->upscaled_width);
    }

#ifdef AV1_BLKDBG
    if (getenv("AV1_HDR_TRACE"))
        fprintf(stderr, "HDRTRACE pre_lf bit=%d qidx=%d dq=%d dlf=%d seg=%d "
                "lossless=%d intrabc=%d ftype=%d screen=%d\n",
                bs.bitpos, f->base_q_idx, f->delta_q_present, f->delta_lf_present,
                f->segmentation_enabled, f->coded_lossless, f->allow_intrabc,
                f->frame_type, f->allow_screen_content_tools);
#endif
#ifdef AV1_BLOCK_STATS
    if (getenv("AV1_HDRBITS")) fprintf(stderr, "HBITS pre_lf=%d\n", bs.bitpos);
#endif
    loop_filter_params(d, &bs);
#ifdef AV1_BLKDBG
    if (getenv("AV1_HDR_TRACE"))
        fprintf(stderr, "HDRTRACE post_lf bit=%d lf=%d,%d,%d,%d sh=%d\n",
                bs.bitpos, f->loop_filter_level[0], f->loop_filter_level[1],
                f->loop_filter_level[2], f->loop_filter_level[3],
                f->loop_filter_sharpness);
#endif
#ifdef AV1_BLOCK_STATS
    if (getenv("AV1_HDRBITS")) fprintf(stderr, "HBITS post_lf=%d lfdelta=%d\n", bs.bitpos, f->loop_filter_delta_enabled);
#endif
    cdef_params(d, &bs);
#ifdef AV1_BLOCK_STATS
    if (getenv("AV1_HDRBITS")) fprintf(stderr, "HBITS post_cdef=%d\n", bs.bitpos);
#endif
    lr_params(d, &bs);
#ifdef AV1_BLOCK_STATS
    if (getenv("AV1_HDRBITS")) fprintf(stderr, "HBITS post_lr=%d\n", bs.bitpos);
#endif
    if (lr_units_frame_init(d)) return -1;

#ifdef AV1_BLOCK_STATS
    if (getenv("AV1_HDRBITS")) fprintf(stderr, "HBITS after lr=%d\n", bs.bitpos);
#endif
    /* read_tx_mode (5.9.21) */
    if (f->coded_lossless) {
        f->tx_mode = AV1_ONLY_4X4;
    } else {
        int tx_mode_select = bs_get1(&bs);
        f->tx_mode = tx_mode_select ? AV1_TX_MODE_SELECT
                                    : AV1_TX_MODE_LARGEST;
    }
#ifdef AV1_BLOCK_STATS
    if (getenv("AV1_HDRBITS")) fprintf(stderr, "HBITS after txmode=%d\n", bs.bitpos);
#endif
    /* frame_reference_mode (5.9.23) */
    if (f->FrameIsIntra) {
        f->reference_select = 0;
    } else {
        f->reference_select = bs_get1(&bs);
    }
    skip_mode_params(d, &bs);
    if (f->FrameIsIntra || f->error_resilient_mode ||
        !s->enable_warped_motion) {
        f->allow_warped_motion = 0;
    } else {
        f->allow_warped_motion = bs_get1(&bs);
    }
    f->reduced_tx_set = bs_get1(&bs);
#ifdef AV1_BLOCK_STATS
    if (getenv("AV1_HDRBITS")) fprintf(stderr, "HBITS after rtx=%d\n", bs.bitpos);
#endif
    global_motion_params(d, &bs);
#ifdef AV1_BLOCK_STATS
    if (getenv("AV1_HDRBITS")) fprintf(stderr, "HBITS after gm=%d\n", bs.bitpos);
#endif
    film_grain_params(d, &bs);
#ifdef AV1_BLOCK_STATS
    if (getenv("AV1_HDRBITS")) fprintf(stderr, "HBITS after fg=%d fgpp=%d\n", bs.bitpos, s->film_grain_params_present);
#endif
#ifdef AV1_BLKDBG
    if (getenv("AV1_HDR_TRACE"))
        fprintf(stderr, "HDRTRACE end bit=%d txmode=%d rtx=%d\n", bs.bitpos,
                f->tx_mode, f->reduced_tx_set);
#endif

    *header_bits = bs.bitpos;
    AV1LOG("  fh: type=%d show=%d %dx%d (up %d) q=%d lossless=%d "
           "txmode=%d seg=%d dq=%d dlf=%d lf=%d,%d cdef=%d,%d lr=%d "
           "tiles=%dx%d prim=%d refs=%d,%d,%d,%d,%d,%d,%d oh=%d",
           f->frame_type, f->show_frame, f->frame_width, f->frame_height,
           f->upscaled_width, f->base_q_idx, f->coded_lossless, f->tx_mode,
           f->segmentation_enabled, f->delta_q_present, f->delta_lf_present,
           f->loop_filter_level[0], f->loop_filter_level[1],
           f->cdef_damping, f->cdef_bits, f->uses_lr,
           f->tile_cols, f->tile_rows, f->primary_ref_frame,
           f->ref_frame_idx[0], f->ref_frame_idx[1], f->ref_frame_idx[2],
           f->ref_frame_idx[3], f->ref_frame_idx[4], f->ref_frame_idx[5],
           f->ref_frame_idx[6], f->order_hint);
    return 0;
}

/* ------------------------------------------------------------------ */
/* Allocation                                                           */
/* ------------------------------------------------------------------ */
/* ---- plane-triple pool (buf3) ---- */
/* POOL OWNER. The pool is per-decoder, but under the foundry the
 * ~128 frame instances each releasing/acquiring through their OWN
 * pool multiplied the cap (128 x 28 triples x 3.2MB = 11.5GB worst
 * case -- the OOM the full-LC gate caught at frame ~3560). All
 * foundry instances now route pool ops through the COORDINATOR's
 * single pool via d->pool_owner; standalone decoders (sync path,
 * pool mode) keep their own. */
static av1dec_t *av1_buf3_pool_of(av1dec_t *d) {
    return d->pool_owner ? d->pool_owner : d;
}
/* the SHARED foundry pool is touched from two lock domains
 * (pix_lock: pixel commits + bind scans; chain_lock: recycle
 * releases + ungated binds) -- a tiny global spinlock guards the
 * pool array ops (scan/pop/push are a few instructions; contention
 * is nil). Standalone-decoder pools ride the same lock harmlessly. */
static volatile int g_buf3_pool_lock;
static void av1_buf3_pool_lock_take(void) {
    while (__sync_lock_test_and_set(&g_buf3_pool_lock, 1)) {
#if defined(__x86_64__) || defined(__i386__)
        __builtin_ia32_pause();
#endif
    }
}
static void av1_buf3_pool_lock_give(void) {
    __sync_lock_release(&g_buf3_pool_lock);
}
/* the COORDINATOR ref-bank lock. The foundry mutates
 * the shared co->ref_b[] bank from TWO lock domains -- ff_chain_duty
 * (chain_busy: ungated binds, the SEF-of-key slot replication, the
 * slot-bank geometry rebuild) and ff_pixel_duty (pix_lock: pixel
 * commits + the gated bind scan) -- plus the sync-decoder seeding on
 * the calling thread. A bind take-loop under one domain could read a
 * slot MID-RELEASE by a concurrent pixel commit under the other: the
 * take resurrected a pooled triple (rc undercounted), the NEXT
 * release dropped the still-bound triple back into the pool while
 * cur_b still pointed at it, and every later event on the recycled
 * slot delivered stale planes -- the Displayholic trace
 * (buf3-audit: 10 takes vs 11 releases on one serial; 730 of 912
 * pushed frames lost, screen frozen at dispd=0 while disp ran 27).
 * This LEAF lock serializes every coordinator-bank access. It is
 * taken INSIDE the existing domains (never across them -- no lock
 * order change anywhere) and is a true leaf: no foundry callback
 * runs under it, and the only lock it nests is the buf3 pool lock
 * (bank -> pool everywhere). */
static volatile int g_buf3_bank_lock;
static void av1_buf3_bank_lock_take(void) {
    while (__sync_lock_test_and_set(&g_buf3_bank_lock, 1)) {
#if defined(__x86_64__) || defined(__i386__)
        __builtin_ia32_pause();
#endif
    }
}
static void av1_buf3_bank_lock_give(void) {
    __sync_lock_release(&g_buf3_bank_lock);
}
#ifdef BRAN_BUF3_AUDIT
/* ---- debug-only refcount ledger (production compiles identical) ----
 * aud_state machine: alloc/live(1) -> pooled(2) -> live(1) ... -> dead(0).
 * Violations (release on dead/pooled, take on dead, pool duplicate,
 * acquire of a live triple) abort with the op ring printed; resolve the
 * return addresses with addr2line on the audited binary. */
static unsigned g_buf3_serial;
static void av1_buf3_aud(av1_buf3_t *b, char op, void *ra, int rc_after) {
    if (!b) return;
    b->aud_log[b->aud_n & 255].op = op;
    b->aud_log[b->aud_n & 255].ra = ra;
    b->aud_log[b->aud_n & 255].rc_after = rc_after;
    b->aud_n++;
}
void av1_buf3_take_dbg(av1_buf3_t *b, void *ra);   /* foundry hook */
static void av1_buf3_aud_dump(av1_buf3_t *b, const char *why, void *ra);
void av1_buf3_take_dbg(av1_buf3_t *b, void *ra) {
    if (!b) return;
    if (b->aud_state != 1) {
        fprintf(stderr, "BUF3AUDIT take-on-state%d ser=%u rc=%d ra=%p\n",
                b->aud_state, b->aud_serial, b->rc, ra);
#ifdef BRAN_BUF3_AUDIT
        {
            void *bt[28];
            int n = backtrace(bt, 28);
            backtrace_symbols_fd(bt, n, 2);
            av1_buf3_aud_dump(b, "take-on-bad-state", ra);
        }
#endif
        __builtin_trap();
    }
    int r = __sync_fetch_and_add(&b->rc, 1);
    av1_buf3_aud(b, 'K', ra, r + 1);
}
static void av1_buf3_aud_dump(av1_buf3_t *b, const char *why, void *ra) {
    fprintf(stderr, "BUF3AUDIT %s ser=%u state=%d rc=%d ra=%p n=%d\n",
            why, b->aud_serial, b->aud_state, b->rc, ra, b->aud_n);
    for (int i = 0; i < 256 && i < b->aud_n; i++) {
        int k = (b->aud_n - 1 - i) & 255;
        fprintf(stderr, "  [%d] op=%c ra=%p rc=%d\n", i,
                b->aud_log[k].op, b->aud_log[k].ra,
                b->aud_log[k].rc_after);
    }
}
#endif
/* ---- memory census counters (telemetry only) ----
 * Live plane-triple / mi-grid / instance bookkeeping so the player
 * can print an honest RAM census vs the BRAN_RAM_MB budget. */
static volatile long g_buf3_live_n, g_buf3_live_bytes;
static volatile long g_grid_live_n,  g_grid_live_bytes;
static volatile long g_av1_inst_n;
/* zero-perf proof counters for the RAM hunt:
 * pool take hits vs calloc fallbacks, per pool. ga flat after warmup
 * = the grid pool cap change never fires an allocation on the
 * steady decode path. */
static volatile long g_grid_pool_hits, g_grid_allocs;
static volatile long g_buf3_pool_hits, g_buf3_allocs;
static size_t buf3_bytes_of(int bufW, int bufH) {
    return (size_t)bufW * (size_t)bufH
         + 2 * (size_t)(bufW / 2) * (size_t)(bufH / 2) + 3 * 64;
}
static av1_buf3_t *av1_buf3_alloc(int bufW, int bufH) {
    __sync_fetch_and_add(&g_buf3_allocs, 1);   /* census */
    av1_buf3_t *b = (av1_buf3_t *)calloc(1, sizeof *b);
    if (!b) return NULL;
    /* +64 tail pad: the AVX2/SSE2 MC horizontal kernel may overread
     * up to ~16 bytes past the last column of the last row (same
     * contract as the legacy cur/ref allocations). */
    b->p[0] = (uint8_t *)calloc(1, (size_t)bufW * bufH + 64);
    b->p[1] = (uint8_t *)calloc(1, (size_t)(bufW / 2) * (bufH / 2) + 64);
    b->p[2] = (uint8_t *)calloc(1, (size_t)(bufW / 2) * (bufH / 2) + 64);
    if (!b->p[0] || !b->p[1] || !b->p[2]) {
        free(b->p[0]); free(b->p[1]); free(b->p[2]); free(b);
        return NULL;
    }
    __sync_fetch_and_add(&g_buf3_live_n, 1);
    __sync_fetch_and_add(&g_buf3_live_bytes,
                         (long)buf3_bytes_of(bufW, bufH));
    b->y_stride = bufW;
    b->c_stride = bufW / 2;
    b->buf_h = bufH;
    __atomic_store_n(&b->rc, 1, __ATOMIC_RELAXED);
#ifdef BRAN_BUF3_AUDIT
    b->aud_state = 1;
    b->aud_serial = ++g_buf3_serial;
    b->aud_n = 0;
    av1_buf3_aud(b, 'A', __builtin_return_address(0), 1);
#endif
    return b;
}

av1_buf3_t *av1_buf3_acquire(av1dec_t *d, int bufW, int bufH) {
    av1dec_t *P = av1_buf3_pool_of(d);
    /* LIFO scan: the most recently released triple is the hottest in
     * cache and the most likely to fit the current geometry. */
    av1_buf3_pool_lock_take();
    for (int i = P->bufpool_n - 1; i >= 0; i--) {
        av1_buf3_t *b = P->bufpool[i];
        if (b->y_stride >= bufW && b->buf_h >= bufH) {
#ifdef BRAN_BUF3_AUDIT
            if (b->aud_state != 2) {
                av1_buf3_pool_lock_give();
                av1_buf3_aud_dump(b, "ACQUIRE-NON-POOLED",
                                  __builtin_return_address(0));
                __builtin_trap();
            }
            if (b->rc != 0) {
                av1_buf3_pool_lock_give();
                av1_buf3_aud_dump(b, "ACQUIRE-RC!=0",
                                  __builtin_return_address(0));
                __builtin_trap();
            }
#endif
            P->bufpool_idle_bytes -= buf3_bytes_of(b->y_stride, b->buf_h);
            P->bufpool[i] = P->bufpool[--P->bufpool_n];
            av1_buf3_pool_lock_give();
            __sync_fetch_and_add(&g_buf3_pool_hits, 1);  
            __atomic_store_n(&b->rc, 1, __ATOMIC_RELAXED);
#ifdef BRAN_BUF3_AUDIT
            b->aud_state = 1;
            av1_buf3_aud(b, 'T', __builtin_return_address(0), 1);
#endif
            return b;
        }
    }
    av1_buf3_pool_lock_give();
    return av1_buf3_alloc(bufW, bufH);
}

/* Exact-stride acquire for the CDEF scratch: cdef_copy_run/cdef_block
 * lay g_cdef out at d->y_stride, so a triple with a LARGER stride
 * would put the bytes at different offsets and the raw-pointer swap
 * (cur <-> g_cdef) would hand d->cur a wrong-stride image. Stride must
 * match exactly; buf_h may exceed (capacity only). */
av1_buf3_t *av1_buf3_acquire_exact(av1dec_t *d, int bufW, int bufH) {
    av1dec_t *P = av1_buf3_pool_of(d);
    av1_buf3_pool_lock_take();
    for (int i = P->bufpool_n - 1; i >= 0; i--) {
        av1_buf3_t *b = P->bufpool[i];
        if (b->y_stride == bufW && b->buf_h >= bufH) {
#ifdef BRAN_BUF3_AUDIT
            if (b->aud_state != 2 || b->rc != 0) {
                av1_buf3_pool_lock_give();
                av1_buf3_aud_dump(b, "ACQUIRE-EXACT-BAD",
                                  __builtin_return_address(0));
                __builtin_trap();
            }
#endif
            P->bufpool[i] = P->bufpool[--P->bufpool_n];
            av1_buf3_pool_lock_give();
            __atomic_store_n(&b->rc, 1, __ATOMIC_RELAXED);
#ifdef BRAN_BUF3_AUDIT
            b->aud_state = 1;
            av1_buf3_aud(b, 'X', __builtin_return_address(0), 1);
#endif
            return b;
        }
    }
    av1_buf3_pool_lock_give();
    return av1_buf3_alloc(bufW, bufH);
}

#ifdef BRAN_BUF3_AUDIT
#define BUF3_AUD_TAKE(b_) \
    av1_buf3_take_dbg((b_), __builtin_return_address(0))
#define BUF3_AUD_RELCHK(b_) do { \
    if ((b_)->aud_state != 1) { \
        av1_buf3_aud_dump((b_), "release-on-state" #b_, \
                          __builtin_return_address(0)); \
        __builtin_trap(); \
    } \
} while (0)
#endif
void av1_buf3_release(av1dec_t *d, av1_buf3_t *b) {
    if (!b) return;
#ifdef BRAN_BUF3_AUDIT
    BUF3_AUD_RELCHK(b);
    if (b->rc < 1) {
        av1_buf3_aud_dump(b, "release-rc<1", __builtin_return_address(0));
        __builtin_trap();
    }
#endif
    /* FIX: rc updates must be ATOMIC. Under the foundry a triple
     * is released from two lock domains at once (pixel_commit drops
     * the coordinator slot share under pix_lock while a node recycle
 * drops the instance share under chain_lock): the plain
     * `--b->rc` lost updates, the count could reach zero with live
     * holders left, the triple returned to the pool and was
     * OVERWRITTEN mid-read (the on-box crash class: mc_fh_small
     * faulting on a recycled reference plane). */
    if (__sync_sub_and_fetch(&b->rc, 1) > 0) {
#ifdef BRAN_BUF3_AUDIT
        av1_buf3_aud(b, 'r', __builtin_return_address(0), b->rc);
#endif
        return;
    }
#ifdef BRAN_BUF3_AUDIT
    av1_buf3_aud(b, 'R', __builtin_return_address(0), 0);
#endif
    av1dec_t *P = av1_buf3_pool_of(d);   /* shared foundry pool */
    int pooled = 0;
    av1_buf3_pool_lock_take();
#ifdef BRAN_BUF3_AUDIT
    /* duplicate-pool detection: the same triple entering the pool
     * twice is the memory-collision blast radius of a double release */
    for (int i = 0; i < P->bufpool_n; i++)
        if (P->bufpool[i] == b) {
            av1_buf3_pool_lock_give();
            av1_buf3_aud_dump(b, "DUPLICATE-POOL-GIVE",
                              __builtin_return_address(0));
            __builtin_trap();
        }
#endif
    /* byte-capped LIFO (idle bytes <= ~12MB or 3 entries,
     * whichever first): the old count-only cap (24) could retain
     * 24 x 12.4MB = 288MB of idle triples at 4K after flush-seeks,
     * and the release-vs-acquire drift slowly grew the idle set over
     * minutes (the "RAM goes up and never comes down" creep). Live
     * triples bypass this cap; only the idle list is bounded. */
    if (P->bufpool_n < AV1_BUFPOOL_MAX
        && (P->bufpool_n < 8
            || P->bufpool_idle_bytes + buf3_bytes_of(b->y_stride, b->buf_h)
                   <= (size_t)64 << 20)) {
        P->bufpool[P->bufpool_n++] = b;
        P->bufpool_idle_bytes += buf3_bytes_of(b->y_stride, b->buf_h);
        pooled = 1;
    }
    av1_buf3_pool_lock_give();
#ifdef BRAN_BUF3_AUDIT
    if (pooled) { b->aud_state = 2; }
    else {
        b->aud_state = 0;
        b->rc = (int)0x7EADBEAF;
        av1_buf3_aud(b, 'F', __builtin_return_address(0), 0);
    }
#endif
    if (!pooled) {
        __sync_fetch_and_add(&g_buf3_live_n, -1);
        __sync_fetch_and_add(
            &g_buf3_live_bytes,
            -(long)buf3_bytes_of(b->y_stride,
                                 b->buf_h));
        free(b->p[0]); free(b->p[1]); free(b->p[2]); free(b);
    }
}

void av1_buf3_bind_ref(av1dec_t *d, int i, av1_buf3_t *b) {
    d->ref_b[i] = b;
    d->ref[i][0] = b->p[0];
    d->ref[i][1] = b->p[1];
    d->ref[i][2] = b->p[2];
    d->ref_y_stride[i] = b->y_stride;
    d->ref_c_stride[i] = b->c_stride;
}

void av1_buf3_bind_cur(av1dec_t *d) {
    av1_buf3_t *b = d->cur_b;
    d->cur[0] = b->p[0];
    d->cur[1] = b->p[1];
    d->cur[2] = b->p[2];
    d->y_stride = b->y_stride;
    d->c_stride = b->c_stride;
    d->buf_h = b->buf_h;
}

/* Detach: cur must be an EXCLUSIVE triple before any decode writes
 * into it. If the previous frame handed its triple to reference slots
 * (or show_existing pointed cur at a stored frame), drop our share and
 * pull a fresh exclusive triple from the pool. Geometry is checked at
 * the same time; pool triples that fit are reused as-is. */
static int av1_buf3_detach_cur(av1dec_t *d, int bufW, int bufH) {
    if (!d->cur_b) {
        d->cur_b = av1_buf3_acquire(d, bufW, bufH);
        if (!d->cur_b) return -1;
        av1_buf3_bind_cur(d);
        return 0;
    }
    int fits = d->cur_b->y_stride >= bufW && d->cur_b->buf_h >= bufH;
    if (__atomic_load_n(&d->cur_b->rc, __ATOMIC_ACQUIRE) == 1 && fits)
        return 0;
    if (!fits) {
        /* geometry growth: the old triple is exclusive here (it was
         * the decode target), so it can go straight to the pool. */
        av1_buf3_release(d, d->cur_b);   /* rc 1 -> 0 -> pool */
        d->cur_b = av1_buf3_acquire(d, bufW, bufH);
        if (!d->cur_b) return -1;
    } else {
        /* shared with ref slots: drop our share, keep them alive */
#ifdef BRAN_BUF3_AUDIT
        int rcd = __sync_sub_and_fetch(&d->cur_b->rc, 1);
        av1_buf3_aud(d->cur_b, 'd', __builtin_return_address(0), rcd);
#else
        __sync_sub_and_fetch(&d->cur_b->rc, 1);
#endif
        d->cur_b = av1_buf3_acquire(d, bufW, bufH);
        if (!d->cur_b) return -1;
    }
    av1_buf3_bind_cur(d);
    return 0;
}

static int av1_alloc_mi_grid(av1dec_t *d, int miCols, int miRows,
                             int miStride);
static int av1_alloc_frame(av1dec_t *d, int w, int h) {
    if (w <= 0 || h <= 0) return -1;
    int sb = 128;
    int bufW = (w + sb - 1) & ~(sb - 1);
    int bufH = (h + sb - 1) & ~(sb - 1);
    int miCols = 2 * ((w + 7) >> 3);
    int miRows = 2 * ((h + 7) >> 3);
    int miStride = (miCols + 64) & ~7;

    if (d->buf3_on) {
        if (av1_buf3_detach_cur(d, bufW, bufH) != 0) return -1;
        if (bufW <= d->y_stride && bufH <= d->buf_h && d->cur[0] &&
            miStride <= d->mi.mi_stride &&
            miRows <= d->mi_buf_rows && d->mi.ymodes) {
            /* existing allocation is large enough */
            d->w = w; d->h = h; d->upscaled_w = w;
            d->mi.mi_cols = miCols; d->mi.mi_rows = miRows;
            return 0;
        }
    } else
    if (bufW <= d->y_stride && bufH <= (d->buf_h ? d->buf_h : 0) &&
        d->cur[0] && miStride <= d->mi.mi_stride &&
        miRows <= d->mi_buf_rows && d->mi.ymodes) {
        /* existing allocation is large enough */
        d->w = w; d->h = h; d->upscaled_w = w;
        d->mi.mi_cols = miCols; d->mi.mi_rows = miRows;
        return 0;
    }

    /* +64 tail pad: the AVX2/SSE2 MC horizontal kernel may overread up
     * to ~16 bytes past the last column of the last row; lanes past the
     * block width are never stored, but the read must stay in bounds. */
    if (d->buf3_on) {
        /* detach_cur already grew/rebound the triple when needed; a
         * geometry mismatch here can only mean allocation failure. */
        if (d->y_stride < bufW || d->buf_h < bufH) return -1;
    } else {
    int ysize = bufW * bufH + 64;
    int csize = (bufW / 2) * (bufH / 2) + 64;
    uint8_t *y = (uint8_t *)calloc(1, ysize);
    uint8_t *cb = (uint8_t *)calloc(1, csize);
    uint8_t *cr = (uint8_t *)calloc(1, csize);
    if (!y || !cb || !cr) {
        free(y); free(cb); free(cr);
        return -1;
    }
    free(d->cur[0]); free(d->cur[1]); free(d->cur[2]);
    d->cur[0] = y; d->cur[1] = cb; d->cur[2] = cr;
    d->y_stride = bufW;
    d->c_stride = bufW / 2;
    d->buf_h = bufH;
    }
    d->w = w; d->h = h; d->upscaled_w = w;

    /* MI grid arrays */
    return av1_alloc_mi_grid(d, miCols, miRows, miStride);
}

static int av1_alloc_mi_grid(av1dec_t *d, int miCols, int miRows,
                             int miStride) {
    __sync_fetch_and_add(&g_grid_allocs, 1);   /* census */
    av1_mi_grid_t *g = &d->mi;
    size_t nmi = (size_t)miStride * (miRows + 16);
    /* foundry instances share ONE set of the 8-slot temporal-MV
     * arrays (7.5MB each if per-instance x 32 ring slots = 240MB):
     * every reader/writer of the snapshot-walk data is CURSOR-
     * ORDERED (chain step k+1 strictly after commit k), so a single
     * process-global scratch set is correct -- the instance's
     * saved_* pointers are re-bound to it at each chain step by
     * av1ff_saved_scratch_bind. */
    int shared_saved = d->pool_owner != NULL;
    free(g->ymodes); free(g->uvmodes); free(g->refframes);
    free(g->isinters); free(g->skips); free(g->skipmodes);
    free(g->txsizes); free(g->intxtxsizes); free(g->misizes);
    free(g->lfdec);
    free(g->segmentids); free(g->txfm_types);
    free(g->lftxsizes[0]); free(g->lftxsizes[1]); free(g->lftxsizes[2]);
    free(g->cdef_idx);
    for (int i = 0; i < 4; i++) free(g->deltalf[i]);
    free(g->mvs); free(g->interp_filters);
    free(g->comp_group_idxs); free(g->compound_idxs);
    free(g->palette_sizes[0]); free(g->palette_sizes[1]);
    free(g->palette_colors[0]); free(g->palette_colors[1]);
    free(d->prev_segment_ids);
    if (!shared_saved)
    for (int i = 0; i < AV1_NUM_REF_FRAMES; i++) {
        free(d->saved_segment_ids[i]);
        d->saved_segment_ids[i] = NULL;
        free(d->saved_mvs[i]);
        d->saved_mvs[i] = NULL;
        free(d->saved_ref_frames[i]);
        d->saved_ref_frames[i] = NULL;
    }

    g->mi_cols = miCols;
    g->mi_rows = miRows;
    /* mitail gating: fresh grid starts DIRTY (never-clean):
     * the first frame on this memory fills every gated cell, then
     * the flags describe reality. calloc'd or not, correctness does
     * not depend on the zeroed bytes. */
    g->mitail_clean = 0;
    g->mitail_dirt = 0;
    g->mi_stride = miStride;
    d->mi_buf_rows = miRows + 16;
    #define ALOC(p, type, cnt) \
        do { p = (type *)calloc(cnt, sizeof(type)); \
             if (!p) return -1; } while (0)
    ALOC(g->ymodes, uint8_t, nmi);
    ALOC(g->uvmodes, uint8_t, nmi);
    ALOC(g->refframes, int8_t, nmi * 2);
    ALOC(g->isinters, uint8_t, nmi);
    ALOC(g->skips, uint8_t, nmi);
    ALOC(g->skipmodes, uint8_t, nmi);
    ALOC(g->txsizes, uint8_t, nmi);
    ALOC(g->intxtxsizes, uint8_t, nmi);
    ALOC(g->misizes, uint8_t, nmi);
    ALOC(g->lfdec, uint16_t, nmi);
    ALOC(g->segmentids, uint8_t, nmi);
    ALOC(g->txfm_types, uint8_t, nmi);
    ALOC(g->lftxsizes[0], uint8_t, nmi);
    ALOC(g->lftxsizes[1], uint8_t, nmi);
    ALOC(g->lftxsizes[2], uint8_t, nmi);
    ALOC(g->cdef_idx, int8_t, nmi);
    memset(g->cdef_idx, -1, nmi);
    for (int i = 0; i < 4; i++) { ALOC(g->deltalf[i], int8_t, nmi); }
    ALOC(g->mvs, int16_t, nmi * 4);
    ALOC(g->interp_filters, uint8_t, nmi * 2);
    ALOC(g->comp_group_idxs, uint8_t, nmi);
    ALOC(g->compound_idxs, uint8_t, nmi);
    ALOC(g->palette_sizes[0], uint8_t, nmi);
    ALOC(g->palette_sizes[1], uint8_t, nmi);
    ALOC(g->palette_colors[0], uint8_t, nmi * AV1_PALETTE_COLORS);
    ALOC(g->palette_colors[1], uint8_t, nmi * AV1_PALETTE_COLORS);
    ALOC(d->prev_segment_ids, uint8_t, nmi);
    if (!shared_saved) {
    for (int i = 0; i < AV1_NUM_REF_FRAMES; i++)
        ALOC(d->saved_segment_ids[i], uint8_t, nmi);
    /* temporal MV state (spec 7.9 / 7.20) */
    for (int i = 0; i < AV1_NUM_REF_FRAMES; i++) {
        ALOC(d->saved_mvs[i], int16_t, nmi * 2);
        ALOC(d->saved_ref_frames[i], int8_t, nmi);
        memset(d->saved_ref_frames[i], -1, nmi);
    }
    /* own slots, freshly calloc'd (+ the -1 fill above) --
     * the whole allocations hold the constant fills. Instances with
     * borrowed scratch never have these flags read. */
    for (int i = 0; i < AV1_NUM_REF_FRAMES; i++) {
        d->saved_seg_zero[i] = 1;
        d->saved_mvs_zero[i] = 1;
        d->saved_rf_neg1[i] = 1;
    }
    }
    #undef ALOC
    __sync_fetch_and_add(&g_grid_live_n, 1);
    __sync_fetch_and_add(&g_grid_live_bytes, (long)(nmi * 54));
    return 0;
}

/* bind a foundry instance's temporal-MV pointers to the shared
 * scratch (grown to the instance's grid size). Called from the chain
 * step BEFORE the slot snapshot -- the subsequent
 * memcpy(inst->saved_* <- co->saved_*) then fills the scratch exactly
 * as it filled the per-instance arrays, and the commit walk writes
 * through the same pointers. Single-threaded by construction:
 * chain-duty steps and chain-lock commits are cursor-ordered. */
static uint8_t *g_scr_seg[AV1_NUM_REF_FRAMES];
static int16_t *g_scr_mv[AV1_NUM_REF_FRAMES];
static int8_t  *g_scr_rf[AV1_NUM_REF_FRAMES];
static size_t g_scr_nmi_cap;   /* entries per slot (mi cells) */
/* block BASES of the three shared scratch allocations.
 * g_scr_seg[i]/g_scr_mv[i]/g_scr_rf[i] are INTERIOR pointers
 * (slot i of one calloc block), so the growth path must free the
 * bases, never the slot pointers. and earlier freed the
 * per-slot pointers: the FIRST growth frees NULLs (harmless), but
 * any SECOND growth (smaller geometry bound first, then a larger
 * one -- e.g. open a 1080p file, then a 4K file in the same
 * process) freed old_block + i*nmi_old -> invalid free inside
 * RtlFreeHeap -> instant crash on open. Repro chain: OpenMediaFile
 * -> av1dec_decode_frame -> ff_find_work_ex -> here -> free(). */
static uint8_t *g_scr_seg_base;
static int16_t *g_scr_mv_base;
static int8_t  *g_scr_rf_base;
void av1ff_saved_scratch_bind(av1dec_t *inst) {
    /* hunt: is the COORDINATOR ever bound to the shared scratch?
 * the env probe is static-cached (this
     * bind runs per frame instance on the chain step; an uncached
     * getenv takes the libc env lock on EVERY frame's serial path --
 * the B5 experiment measured that lock traffic as a real
     * serial-chain cost and its scheduling jitter as a trigger
     * surface for the lfpipe sample-34 race; first-use semantics
     * are identical). */
    {
        extern av1dec_t *av1dbg_co(void);
        av1dec_t *co_ = av1dbg_co();
        static int scr_trip_on = -1;
        if (scr_trip_on < 0) scr_trip_on = (getenv("SCR_TRIP") != NULL);
        if (scr_trip_on && co_ && inst == co_)
            fprintf(stderr, "SCRTRIP: CO bound to g_scr!\n");
    }
    size_t nmi = (size_t)inst->mi.mi_stride * (inst->mi.mi_rows + 16);
    if (g_scr_nmi_cap < nmi) {
        /* 8 slots: seg = nmi bytes, mv = nmi*2 int16s, rf = nmi bytes */
        uint8_t *nb = (uint8_t *)calloc(
            (size_t)AV1_NUM_REF_FRAMES * nmi, 1);
        int16_t *nm = (int16_t *)calloc(
            (size_t)AV1_NUM_REF_FRAMES * nmi * 2, sizeof(int16_t));
        int8_t *nr = (int8_t *)calloc(
            (size_t)AV1_NUM_REF_FRAMES * nmi, 1);
        if (!nb || !nm || !nr) {
            free(nb); free(nm); free(nr);
            return;   /* OOM: keep the old binding */
        }
        for (int i = 0; i < AV1_NUM_REF_FRAMES; i++) {
            if (g_scr_seg[i]) {
                memcpy(nb + (size_t)i * nmi, g_scr_seg[i],
                       g_scr_nmi_cap);
                memcpy(nm + (size_t)i * nmi * 2, g_scr_mv[i],
                       g_scr_nmi_cap * 2 * sizeof(int16_t));
                memcpy(nr + (size_t)i * nmi, g_scr_rf[i],
                       g_scr_nmi_cap);
            }
        }
        /* free old blocks: every instance pointer is re-bound RIGHT
         * HERE (below), so no dangling references survive.
 * free the block BASES -- the g_scr_*[i] slot
         * pointers are interior offsets, freeing them is UB. */
        free(g_scr_seg_base); free(g_scr_mv_base); free(g_scr_rf_base);
        g_scr_seg_base = nb; g_scr_mv_base = nm; g_scr_rf_base = nr;
        for (int i = 0; i < AV1_NUM_REF_FRAMES; i++) {
            g_scr_seg[i] = nb + (size_t)i * nmi;
            g_scr_mv[i] = nm + (size_t)i * nmi * 2;
            g_scr_rf[i] = nr + (size_t)i * nmi;
        }
        g_scr_nmi_cap = nmi;
    }
    for (int i = 0; i < AV1_NUM_REF_FRAMES; i++) {
        inst->saved_segment_ids[i] = g_scr_seg[i];
        inst->saved_mvs[i] = g_scr_mv[i];
        inst->saved_ref_frames[i] = g_scr_rf[i];
    }
}

/* ---- foundry allocation split --------------------------------
 * The chain step allocates ONLY the mi grid + frame geometry
 * (av1ff_alloc_meta); the exclusive cur triple is acquired at BIND
 * time (av1ff_alloc_cur) and the instance's share released at node
 * recycle (av1ff_node_release_bindings). A GATED node therefore
 * holds NO plane memory, so the 64-deep node ring costs no buf3
 * triples. This directly fixes the on-box page-fault storm:
 * 16 instances each pinned a cur triple at chain time, the pool cap
 * (24) was exceeded by curs + refs, and every frame past the cap
 * malloc'd/freed a fresh 3.2MB triple (2.4M soft faults/session). */
int av1ff_alloc_meta(av1dec_t *d, int w, int h) {
    if (w <= 0 || h <= 0) return -1;
    int miCols = 2 * ((w + 7) >> 3);
    int miRows = 2 * ((h + 7) >> 3);
    int miStride = (miCols + 64) & ~7;
    if (miStride <= d->mi.mi_stride && miRows <= d->mi_buf_rows &&
        d->mi.ymodes) {
        /* existing grid is large enough (instances persist across
         * ring rotations; the arrays are re-zeroed by the chain
 * step's per-frame verbatim block) */
        d->w = w; d->h = h; d->upscaled_w = w;
        d->mi.mi_cols = miCols; d->mi.mi_rows = miRows;
        return 0;
    }
    if (d->pool_owner) {
        /* grid pool: hand the outgoing grid (absent after a
         * READY-transition release, or too small after a geometry
         * growth) to the pool, then rebind a fitting entry if one
         * is banked. Pool miss falls through to the calloc path. */
        if (d->mi.ymodes) av1ff_grid_pool_give(d);
        if (av1ff_grid_pool_take(d, miStride, miRows + 16)) {
            d->w = w; d->h = h; d->upscaled_w = w;
            d->mi.mi_cols = miCols; d->mi.mi_rows = miRows;
            return 0;
        }
    }
    if (av1_alloc_mi_grid(d, miCols, miRows, miStride) != 0) return -1;
    d->w = w; d->h = h; d->upscaled_w = w;
    return 0;
}

/* ---- foundry mi-grid pool --------------------------------------
 * measured at ~650MB steady) priced the ring architecture: every
 * foundry slot grows a full mi grid on first use -- ~7.9MB at 1080p
 * (155,584 mi cells x ~51 bytes across 24 parallel arrays, of which
 * palette colors alone are 16B/cell) -- and the grid stays pinned
 * until the slot's node is COLLECTED. During banking that is up to
 * lead+pipeline nodes of pure ballast: a READY node's grid has had
 * no readers since its own commit + loop filters finished.
 *
 * The pool flips the ownership model: ff_node_finish (the FFN_READY
 * transition) gives the finished node's grid back; the next chain
 * step that needs a grid takes the most recently given one. Live
 * grids then track the DECODE PIPELINE DEPTH (lanes + a few in
 * flight), not the banking depth. Determinism is unchanged: the
 * arrays carry stale data between uses in both directions (today
 * they persist FF_MAX_NODES seqs on one instance; pooled they
 * persist <= that), and the chain step's per-frame zeroing +
 * write-before-read invariants are identical.
 *
 * Single-lock LIFO, capacity FF_GRID_POOL_MAX: excess gives FREE the
 * arrays (a full pool means the pipeline is shallow anyway).
 * prev_segment_ids is allocated with the grid (av1_alloc_mi_grid)
 * and lives on the decoder, so it travels through the pool as a
 * sidecar field. Entries record their allocation geometry so a take
 * only rebinds a grid that fits (stride >= wanted stride, buf rows
 * >= wanted rows). */
#define FF_GRID_POOL_MAX 10
typedef struct {
    av1_mi_grid_t g;   /* array pointers + geometry as given */
    uint8_t *prev_seg; /* d->prev_segment_ids sidecar */
    int rows_cap;      /* mi_buf_rows of the allocation */
} av1ff_grid_ent_t;
static av1ff_grid_ent_t g_ff_grid_pool[FF_GRID_POOL_MAX];
static int g_ff_grid_pool_n;
static size_t g_ff_grid_pool_idle_bytes;  /* byte cap */
static volatile int g_ff_grid_pool_lock;

static void ff_grid_pool_lock_take(void) {
    while (__sync_lock_test_and_set(&g_ff_grid_pool_lock, 1)) {
#if defined(__x86_64__) || defined(__i386__)
        __builtin_ia32_pause();
#endif
    }
}
static void ff_grid_pool_lock_give(void) {
    __sync_lock_release(&g_ff_grid_pool_lock);
}

/* free one entry's arrays (pool-full give, or teardown flush) */
static void ff_grid_ent_free(av1ff_grid_ent_t *e) {
    av1_mi_grid_t *g = &e->g;
    if (g->ymodes) {
        size_t nmi = (size_t)g->mi_stride * (size_t)e->rows_cap;
        __sync_fetch_and_add(&g_grid_live_n, -1);
        __sync_fetch_and_add(&g_grid_live_bytes, -(long)(nmi * 54));
    }
    free(g->ymodes); free(g->uvmodes); free(g->refframes);
    free(g->isinters); free(g->skips); free(g->skipmodes);
    free(g->txsizes); free(g->intxtxsizes); free(g->misizes);
    free(g->lfdec);
    free(g->segmentids); free(g->txfm_types);
    free(g->lftxsizes[0]); free(g->lftxsizes[1]); free(g->lftxsizes[2]);
    free(g->cdef_idx);
    for (int i = 0; i < 4; i++) free(g->deltalf[i]);
    free(g->mvs); free(g->interp_filters);
    free(g->comp_group_idxs); free(g->compound_idxs);
    free(g->palette_sizes[0]); free(g->palette_sizes[1]);
    free(g->palette_colors[0]); free(g->palette_colors[1]);
    free(e->prev_seg);
    memset(e, 0, sizeof *e);
}

/* detach d's grid; returns 1 if pooled, 0 if freed (pool full).
 * Either way d->mi arrays + prev_segment_ids are detached/NULLed. */
int av1ff_grid_pool_give(av1dec_t *d) {
    if (!d || !d->pool_owner || !d->mi.ymodes) return 0;
    av1ff_grid_ent_t e;
    e.g = d->mi;
    e.prev_seg = d->prev_segment_ids;
    e.rows_cap = d->mi_buf_rows;
    int pooled = 0;
    ff_grid_pool_lock_take();
    /* byte-capped (idle bytes <= ~16MB or 2 entries): a 4K grid
     * is ~29MB, so the old count cap (10) could retain ~290MB idle.
 * TRIED 1 entry / 8MB here and REVERTED:
     * the pool ledger (av1bench POOLS line / [MEM] gh-ga counters)
     * measured the second idle entry as the rotation working set --
     * cap 1 turned ~17 of 134 grid takes per 173-frame pass into
     * 8MB callocs on chain steps (ga 2 -> 19), i.e. a real, if
     * noise-buried, decode-path cost. The 8MB stays: the RAM rule
     * loses to the zero-perf rule. The counters stay so the next
     * pool proposal carries its own ga evidence. */
    if (g_ff_grid_pool_n < FF_GRID_POOL_MAX
        && (g_ff_grid_pool_n < 2
            || g_ff_grid_pool_idle_bytes
                   + (size_t)e.g.mi_stride * e.rows_cap * 54
                   <= (size_t)16 << 20)) {
        g_ff_grid_pool[g_ff_grid_pool_n++] = e;
        g_ff_grid_pool_idle_bytes +=
            (size_t)e.g.mi_stride * e.rows_cap * 54;
        pooled = 1;
    }
    ff_grid_pool_lock_give();
    if (!pooled) ff_grid_ent_free(&e);
    /* detach from the instance either way */
    memset(&d->mi, 0, sizeof d->mi);
    d->mi_buf_rows = 0;
    d->prev_segment_ids = NULL;
    return pooled;
}

int av1ff_grid_pool_take(av1dec_t *d, int miStride, int miBufRows) {
    if (!d || !d->pool_owner) return 0;
    int hit = -1;
    ff_grid_pool_lock_take();
    for (int i = g_ff_grid_pool_n - 1; i >= 0; i--) {
        if (g_ff_grid_pool[i].g.mi_stride >= miStride &&
            g_ff_grid_pool[i].rows_cap >= miBufRows) {
            hit = i;
            break;
        }
    }
    av1ff_grid_ent_t e;
    memset(&e, 0, sizeof e);
    if (hit >= 0) {
        e = g_ff_grid_pool[hit];
        g_ff_grid_pool_idle_bytes -=
            (size_t)e.g.mi_stride * e.rows_cap * 54;
        g_ff_grid_pool[hit] = g_ff_grid_pool[--g_ff_grid_pool_n];
    }
    ff_grid_pool_lock_give();
    if (hit < 0) return 0;
    __sync_fetch_and_add(&g_grid_pool_hits, 1);
    d->mi = e.g;
    d->mi_buf_rows = e.rows_cap;
    d->prev_segment_ids = e.prev_seg;
    return 1;
}

void av1ff_grid_pool_flush(void) {
    ff_grid_pool_lock_take();
    for (int i = 0; i < g_ff_grid_pool_n; i++)
        ff_grid_ent_free(&g_ff_grid_pool[i]);
    g_ff_grid_pool_n = 0;
    ff_grid_pool_lock_give();
}

int av1ff_grid_pool_count(void) {
    return g_ff_grid_pool_n;
}

/* memory census accessors (telemetry only) */
long av1dec_buf3_live_n(void)    { return g_buf3_live_n; }
long av1dec_buf3_live_bytes(void){ return g_buf3_live_bytes; }
long av1dec_buf3_pool_hits(void) { return g_buf3_pool_hits; }
long av1dec_buf3_allocs(void)    { return g_buf3_allocs; }
long av1dec_grid_pool_hits(void) { return g_grid_pool_hits; }
long av1dec_grid_allocs(void)    { return g_grid_allocs; }
long av1dec_grid_live_n(void)    { return g_grid_live_n; }
long av1dec_grid_live_bytes(void){ return g_grid_live_bytes; }
long av1dec_inst_n(void)         { return g_av1_inst_n; }
void av1dec_inst_n_inc(void)     { __sync_fetch_and_add(&g_av1_inst_n, 1); }
size_t av1dec_t_size(void)        { return sizeof(av1dec_t); }
size_t av1dec_scratch_bytes(void){ return g_scr_nmi_cap
    ? (size_t)g_scr_nmi_cap * 8 * 4 : 0; }


size_t av1ff_grid_pool_bytes(void) {
    /* per-cell bytes: 51 (the av1_alloc_mi_grid ALOC table: 24 arrays
     * totalling ymodes..palette_colors) + prev_seg 1B + alignment
     * slack; telemetry only */
    ff_grid_pool_lock_take();
    size_t tot = 0;
    for (int i = 0; i < g_ff_grid_pool_n; i++) {
        size_t nmi = (size_t)g_ff_grid_pool[i].g.mi_stride *
                     (size_t)g_ff_grid_pool[i].rows_cap;
        tot += nmi * 54;   /* +2B/cell lfdec */
    }
    ff_grid_pool_lock_give();
    return tot;
}

/* public memory-ledger wrappers (av1dec.h) */
int av1dec_grid_pool_count(void) { return av1ff_grid_pool_count(); }
size_t av1dec_grid_pool_bytes(void) { return av1ff_grid_pool_bytes(); }
int av1dec_bufpool_count(av1dec_t *dec) {
    if (!dec) return 0;
    av1dec_t *P = av1_buf3_pool_of(dec);
    return P ? P->bufpool_n : 0;
}

int av1ff_alloc_cur(av1dec_t *d) {
    /* recompute the SB-aligned geometry from the instance's frame
     * header state (av1_alloc_frame's derivation, buf3 branch) */
    int sb = 128;
    int bufW = (d->w + sb - 1) & ~(sb - 1);
    int bufH = (d->h + sb - 1) & ~(sb - 1);
    if (!d->buf3_on) return 0;   /* foundry instances always buf3 */
    if (av1_buf3_detach_cur(d, bufW, bufH) != 0) return -1;
    return 0;
}

static int av1_alloc_refs(av1dec_t *d, int w, int h) {
    int sb = 128;
    int bufW = (w + sb - 1) & ~(sb - 1);
    int bufH = (h + sb - 1) & ~(sb - 1);
    if (d->buf3_on) {
        /* Legacy pre-allocates ZEROED planes for every slot so a
         * corrupt stream that references a never-refreshed slot
         * reads deterministic zeros (the frozen error-semantics
         * hashes depend on exactly that). Replicate: never-valid
         * slots (ref_valid==0) get a fresh zeroed triple at the
         * current geometry -- av1_buf3_alloc callocs, so the bytes
         * match the legacy path bit-for-bit. Slots WITH content keep
         * their own triples: MC clamps reads to the ref frame's own
         * dims (ref_w/ref_h), which stay inside that triple. */
        for (int i = 0; i < AV1_NUM_REF_FRAMES; i++) {
            if (d->ref_valid[i]) continue;
            if (d->ref_b[i] && d->ref_b[i]->y_stride >= bufW &&
                d->ref_b[i]->buf_h >= bufH)
                continue;   /* already zeroed and large enough */
            if (d->ref_b[i]) {
                av1_buf3_release(d, d->ref_b[i]);
                d->ref_b[i] = NULL;
            }
            av1_buf3_t *b = av1_buf3_alloc(bufW, bufH);
            if (!b) return -1;
            av1_buf3_bind_ref(d, i, b);
        }
        return 0;
    }
    if (bufW <= d->ref_alloc_w && bufH <= d->ref_alloc_h && d->ref[0][0])
        return 0;
    for (int i = 0; i < AV1_NUM_REF_FRAMES; i++) {
        free(d->ref[i][0]); free(d->ref[i][1]); free(d->ref[i][2]);
        d->ref[i][0] = (uint8_t *)calloc(1, (size_t)bufW * bufH + 64);
        d->ref[i][1] = (uint8_t *)calloc(1, (size_t)(bufW / 2) * (bufH / 2) + 64);
        d->ref[i][2] = (uint8_t *)calloc(1, (size_t)(bufW / 2) * (bufH / 2) + 64);
        if (!d->ref[i][0] || !d->ref[i][1] || !d->ref[i][2]) return -1;
        d->ref_y_stride[i] = bufW;
        d->ref_c_stride[i] = bufW / 2;
    }
    d->ref_alloc_w = bufW;
    d->ref_alloc_h = bufH;
    return 0;
}

/* ------------------------------------------------------------------ */
/* Frame end: CDF update, reference update (7.4 decode frame wrapup)   */
/* ------------------------------------------------------------------ */
#define AV1_REFMVS_LIMIT_SAVE ((1 << 12) - 1)

/* ---- motion-field storage walk (7.19) word-parallel twin ------
 * The wrapup profile (perf_1080, f20-290) charges 1.5 ms/frame to the
 * per-MI 7.19 walk -- 94% of the whole wrapup bucket -- a branchy
 * scalar map over mi_stride*mi_rows cells with no entropy dependency:
 * each cell's outputs (rf, mv) are a pure function of its own
 * refframes[2] / mvs[4] bytes and the PER-FRAME dist table (dist
 * depends only on the ref TYPE, never on the cell). So the walk is
 * word-parallelizable exactly like the migrid fills, with the
 * dist table hoisted to a 16-entry take[] lookup.
 *
 * STORED-DOMAIN PROOF (fills, av1_tile.c migrid block): refframes
 * bytes are written only by fill_cells16 with (uint8_t)RefFrame[0/1],
 * and RefFrame values are exactly {AV1_INTRA_FRAME=0, NONE=-1 (stored
 * as 255), LAST..ALTREF=1..7} -- so every byte is in {0..7, 255}.
 * take[16] is indexed by the byte's low nibble (pshufb semantics:
 * bit-7-set bytes return 0, which is exactly the scalar `rf > 0` skip
 * for -1), entries 0 and 8..15 are 0, entries 1..7 are 0xFF when that
 * ref type is a past reference (dist < 0). Corrupt tiles never reach
 * the walk: decode_one_frame returns -1 BEFORE wrapup on tile error.
 *
 * The AVX2 kernel maps 8 cells per pass at int32-lane granularity:
 *   - mvs pairs P0=(r0,c0), P1=(r1,c1) are int32 units; a
 *     permutevar8x32 + permute2x128 pair deinterleaves them into
 *     per-cell P0[8] / P1[8] vectors (no transpose network).
 *   - the |v| <= 4095 limit test runs as 16-bit compares on the
 *     packed pair (both halves must pass -> 32-bit lane all-ones).
 *   - take bits come from a pshufb of the 16-entry table against the
 *     zero-extended rf bytes, widened back to sign-valid masks.
 *   - selection: prefer list 1 (blendv), then list 0, else NONE /
 *     (0,0) -- the exact scalar if/else ladder, branch-free.
 *   - mf_rf bytes: packs_epi32 + permute4x64(0xD8) + packs_epi16
 *     compacts the 8 winners to 8 bytes (values -1..7 never saturate).
 * Tails (nmi & 7) and the AV1_DBG_SAVE trace run the scalar twin.
 * Twin gate: BRAN_NO_MFWALK=1 (and BRAN_NO_AVX2=1) -> scalar.
 * Randomized proof: scripts/s84_mfwalk_test.c.                      */

static void mfwalk_scalar(const av1_mi_grid_t *g, const uint8_t *take16,
                          const int *dtab16, size_t k0, size_t k1,
                          int8_t *mf_rf, int16_t *mf_mv,
                          int trace, int fc, int obu) {
    for (size_t k = k0; k < k1; k++) {
        int r = AV1_INTRA_FRAME - 1;   /* NONE */
        int16_t mr = 0, mc = 0;
        int dbg_rf[2] = { -9, -9 };
        int dbg_dist[2] = { 0, 0 };
        for (int list = 0; list < 2; list++) {
            int rf = g->refframes[k * 2 + list];
            dbg_rf[list] = rf;
            if (take16[rf & 15]) {   /* == rf > INTRA && dist[rf] < 0 */
                dbg_dist[list] = dtab16[rf & 15];
                int16_t row = g->mvs[k * 4 + list * 2];
                int16_t col = g->mvs[k * 4 + list * 2 + 1];
                if (row <= AV1_REFMVS_LIMIT_SAVE &&
                    row >= -AV1_REFMVS_LIMIT_SAVE &&
                    col <= AV1_REFMVS_LIMIT_SAVE &&
                    col >= -AV1_REFMVS_LIMIT_SAVE) {
                    r = rf;
                    mr = row;
                    mc = col;
                }
            }
        }
        if (trace && (dbg_rf[0] > 0 || dbg_rf[1] > 0)) {
            int row = (int)(k / g->mi_stride);
            int col = (int)(k % g->mi_stride);
            fprintf(stderr, "SAVE f%d.%d mi(%d,%d) "
                    "rf=%d,%d dist=%d,%d mv=(%d,%d)(%d,%d) "
                    "-> stored rf=%d mv=(%d,%d)\n",
                    fc, obu, row, col,
                    dbg_rf[0], dbg_rf[1], dbg_dist[0], dbg_dist[1],
                    g->mvs[k * 4], g->mvs[k * 4 + 1],
                    g->mvs[k * 4 + 2], g->mvs[k * 4 + 3],
                    r, mr, mc);
        }
        mf_rf[k] = (int8_t)r;
        mf_mv[k * 2] = mr;
        mf_mv[k * 2 + 1] = mc;
    }
}

#if defined(__x86_64__) || defined(__i386__)
__attribute__((target("avx2")))
static void mfwalk_avx2(const int8_t *refframes, const int16_t *mvs,
                        const uint8_t *take16, size_t k0, size_t k1,
                        int8_t *mf_rf, int16_t *mf_mv) {
    const __m256i tab = _mm256_broadcastsi128_si256(
        _mm_loadu_si128((const __m128i *)take16));
    const __m128i m00FF = _mm_set1_epi16(0x00FF);
    const __m256i lim_lo = _mm256_set1_epi16(-AV1_REFMVS_LIMIT_SAVE - 1);
    const __m256i lim_hi = _mm256_set1_epi16(AV1_REFMVS_LIMIT_SAVE + 1);
    const __m256i ones32 = _mm256_set1_epi32(-1);
    const __m256i none32 = _mm256_set1_epi32(-1);
    const __m256i zero = _mm256_setzero_si256();
    const __m256i idx0 = _mm256_setr_epi32(0, 2, 4, 6, 0, 2, 4, 6);
    const __m256i idx1 = _mm256_setr_epi32(1, 3, 5, 7, 1, 3, 5, 7);
    const __m256i rsel_idx = _mm256_setr_epi8(
        0, 4, 8, 12, 0, 4, 8, 12, 0, 4, 8, 12, 0, 4, 8, 12,
        0, 4, 8, 12, 0, 4, 8, 12, 0, 4, 8, 12, 0, 4, 8, 12);
    const int32_t *mvs32 = (const int32_t *)mvs;
    int32_t *mf_mv32 = (int32_t *)mf_mv;
    size_t k = k0;
    for (; k + 8 <= k1; k += 8) {
        /* P0/P1 deinterleave: A holds cells 0-3 as [P0,P1]x4 int32,
         * B holds cells 4-7; permutevar picks the even (P0) / odd (P1)
         * lanes of each half, permute2x128 stitches them into one
         * 8-lane per-cell vector. */
        const __m256i A = _mm256_loadu_si256(
            (const __m256i *)(mvs32 + k * 2));
        const __m256i B = _mm256_loadu_si256(
            (const __m256i *)(mvs32 + k * 2 + 8));
        const __m256i p0 = _mm256_permute2x128_si256(
            _mm256_permutevar8x32_epi32(A, idx0),
            _mm256_permutevar8x32_epi32(B, idx0), 0x20);
        const __m256i p1 = _mm256_permute2x128_si256(
            _mm256_permutevar8x32_epi32(A, idx1),
            _mm256_permutevar8x32_epi32(B, idx1), 0x20);
        /* pair limit test: 16-bit compares hit BOTH halves of each
         * int32 lane (row low, col high); the AND is per-half, so it
         * is 0xFFFFFFFF only when BOTH halves pass -- but a PARTIAL
         * pass (row ok, col out) leaves 0x0000FFFF, which is NOT a
         * valid blendv mask (blendv is per-BYTE sign: it would stitch
         * the row bytes of one operand to the col bytes of the
         * other). cmpeq_epi32 vs all-ones collapses the pair test to
         * a pure all-ones / all-zeros 32-bit mask. Twin-test caught. */
        const __m256i v0 = _mm256_and_si256(
            _mm256_cmpgt_epi16(p0, lim_lo),
            _mm256_cmpgt_epi16(lim_hi, p0));
        const __m256i mvok0 = _mm256_cmpeq_epi32(v0, ones32);
        const __m256i v1 = _mm256_and_si256(
            _mm256_cmpgt_epi16(p1, lim_lo),
            _mm256_cmpgt_epi16(lim_hi, p1));
        const __m256i mvok1 = _mm256_cmpeq_epi32(v1, ones32);
        /* rf bytes: 8 cells = 16 bytes; even bytes rf0, odd rf1 */
        const __m128i rx = _mm_loadu_si128(
            (const __m128i *)(refframes + k * 2));
        const __m128i rf0x = _mm_and_si128(rx, m00FF);
        const __m128i rf1x = _mm_srli_epi16(rx, 8);
        /* take lookup: pshufb of the 0xFF table; widen [t,0] lanes to
         * all-ones 16-bit masks, then sign-extend to 32-bit blend
         * masks (cvtepi16: 0xFFFF -> 0xFFFFFFFF, 0 -> 0). */
        const __m128i t0x = _mm_shuffle_epi8(
            _mm256_castsi256_si128(tab), rf0x);
        const __m128i t1x = _mm_shuffle_epi8(
            _mm256_castsi256_si128(tab), rf1x);
        const __m128i t0m = _mm_or_si128(t0x, _mm_slli_epi16(t0x, 8));
        const __m128i t1m = _mm_or_si128(t1x, _mm_slli_epi16(t1x, 8));
        const __m256i take0 = _mm256_cvtepi16_epi32(t0m);
        const __m256i take1 = _mm256_cvtepi16_epi32(t1m);
        const __m256i rf0v = _mm256_cvtepu16_epi32(rf0x);
        const __m256i rf1v = _mm256_cvtepu16_epi32(rf1x);
        /* accept ladder: list1 wins, then list0, else NONE/(0,0) --
         * the scalar if/else order, blendv per 32-bit lane */
        const __m256i acc0 = _mm256_and_si256(take0, mvok0);
        const __m256i acc1 = _mm256_and_si256(take1, mvok1);
        const __m256i neither = _mm256_andnot_si256(
            _mm256_or_si256(acc0, acc1), ones32);
        const __m256i mvsel = _mm256_blendv_epi8(
            _mm256_blendv_epi8(p0, p1, acc1), zero, neither);
        const __m256i rsel = _mm256_blendv_epi8(
            _mm256_blendv_epi8(rf0v, rf1v, acc1), none32, neither);
        _mm256_storeu_si256((__m256i *)(mf_mv32 + k), mvsel);
        /* rf bytes: extract BYTE 0 of each int32 lane (values -1..7
         * encode exactly in the low byte; pshufb compaction is
         * saturation-FREE, unlike the packs chain, which clamps the
 * NONE lane 0xFFFFFFFF to 0x7FFF/0x7F -- caught by the 
         * twin test). Per 128-half: [b0..b3, b0..b3]; unpacklo_epi32
         * of the two halves' low qwords stitches [b0..b7]. */
        const __m256i rb = _mm256_shuffle_epi8(rsel, rsel_idx);
        const __m128i rlo = _mm256_castsi256_si128(rb);
        const __m128i rhi = _mm256_extracti128_si256(rb, 1);
        _mm_storel_epi64((__m128i *)(mf_rf + k),
                         _mm_unpacklo_epi32(rlo, rhi));
    }
    /* scalar tail (k1 & 7 cells): the same expression, no trace */
    for (; k < k1; k++) {
        int r = AV1_INTRA_FRAME - 1;
        int16_t mr = 0, mc = 0;
        for (int list = 0; list < 2; list++) {
            int rf = refframes[k * 2 + list];
            if (take16[rf & 15]) {
                int16_t row = mvs[k * 4 + list * 2];
                int16_t col = mvs[k * 4 + list * 2 + 1];
                if (row <= AV1_REFMVS_LIMIT_SAVE &&
                    row >= -AV1_REFMVS_LIMIT_SAVE &&
                    col <= AV1_REFMVS_LIMIT_SAVE &&
                    col >= -AV1_REFMVS_LIMIT_SAVE) {
                    r = rf;
                    mr = row;
                    mc = col;
                }
            }
        }
        mf_rf[k] = (int8_t)r;
        mf_mv[k * 2] = mr;
        mf_mv[k * 2 + 1] = mc;
    }
}
#endif /* x86 */

/* Dispatch: 2 = AVX2 kernel, 0 = scalar twin. BRAN_NO_MFWALK pins the
 * scalar (A/B twin gate); BRAN_NO_AVX2 also drops to scalar (this
 * kernel has no SSE2 middle: the pshufb take-table lookup is the core
 * primitive, and anything older than SSSE3 cannot run this player's
 * AV1 streams at realtime anyway). Benign lazy init, same documented
 * class as tp_prio / lf_sse2_ok. */
static int av1_mfw_level(void) {
    static _Thread_local int cached = -1;
    if (cached < 0) {
        cached = 0;
#if defined(__x86_64__) || defined(__i386__)
        if (__builtin_cpu_supports("avx2")) cached = 2;
        if (getenv && getenv("BRAN_NO_AVX2") && cached == 2) cached = 0;
        if (getenv && getenv("BRAN_NO_MFWALK") && cached == 2) cached = 0;
#endif
    }
    return cached;
}

/* Per-frame dist table: dist(rf) for the 7 inter ref types (spec
 * 7.19 get_relative_dist against the OLD RefOrderHint values -- the
 * caller snapshots saved_oh BEFORE any slot updates). dtab16 feeds
 * only the AV1_DBG_SAVE trace text; take16 is the execution truth. */
static void mfwalk_build_tabs(const av1dec_t *d, uint8_t take16[16],
                              int dtab16[16]) {
    const av1_frame_t *f = &d->fr;
    for (int i = 0; i < 16; i++) { take16[i] = 0; dtab16[i] = 0; }
    for (int rf = AV1_LAST_FRAME; rf <= AV1_ALTREF_FRAME; rf++) {
        int refIdx = f->ref_frame_idx[rf - AV1_LAST_FRAME];
        int dist = 0;
        if (d->seq.enable_order_hint) {
            int diff = d->ref_order_hint[refIdx] - f->order_hint;
            int m = 1 << (d->seq.order_hint_bits - 1);
            dist = (diff & (m - 1)) - (diff & m);
        }
        dtab16[rf] = dist;
        take16[rf] = dist < 0 ? 0xFF : 0x00;
    }
}

static void decode_frame_wrapup(av1dec_t *d) {
    av1_frame_t *f = &d->fr;
    av1_mi_grid_t *g = &d->mi;
#ifdef AV1_DBG_TIME
    static int wu_on = -1;
    if (wu_on < 0) wu_on = getenv("AV1_DBG_TIME") ? 1 : 0;
    struct timespec wu_t0;
    if (wu_on) clock_gettime(CLOCK_MONOTONIC, &wu_t0);
    double wu_ms = 0;
#define WU_LAP(label) do { if (wu_on) { \
        struct timespec wu_t1; clock_gettime(CLOCK_MONOTONIC, &wu_t1); \
        wu_ms = (wu_t1.tv_sec - wu_t0.tv_sec) * 1000.0 \
              + (wu_t1.tv_nsec - wu_t0.tv_nsec) / 1e6; \
        if (wu_ms > 2.0) fprintf(stderr, "WUTIME pkt=%d %s=%.1f\n", \
                                 d->frame_counter, label, wu_ms); \
    } } while (0)
#endif

    /* frame_end_update_cdf: working ctx <- context_update tile's ctx */
    if (!f->disable_frame_end_update_cdf && d->have_update_ctx) {
        d->ctx = d->update_ctx;
        d->have_update_ctx = 0;
    }

    /* Spec 7.4 wrapup step 6: the motion field motion vector storage
     * process (7.19) runs BEFORE the reference frame update (7.20).
     * Both the 7.19 dist<0 tests and the 7.20 SavedOrderHints must read
     * the OLD RefOrderHint values via ref_frame_idx: a ref type may
     * point at a slot this frame refreshes (e.g. hidden pyramid frames
     * whose LAST2 is the keyframe sitting in the slot they overwrite),
     * and updating ref_order_hint[i] first made such refs read as
     * "current frame" (dist 0) so their list-1 MVs were wrongly
     * skipped from the stored motion field. */
    int saved_oh[AV1_REFS_PER_FRAME];
    for (int r = 0; r < AV1_REFS_PER_FRAME; r++)
        saved_oh[r] = d->ref_order_hint[f->ref_frame_idx[r]];
    size_t nmi = (size_t)g->mi_stride * g->mi_rows;
#ifdef S247_DBGWRAP
    {
        static int dw = -1;
        if (dw < 0) dw = getenv("S247DBG") ? 1 : 0;
        if (dw)
            fprintf(stderr,
                    "WRAP f=%d.%d type=%d refresh=%02x nmi=%zu mvs=%d "
                    "rf=%d show=%d ent=%d mi=%dx%d mfbuf=%d\n",
                    d->frame_counter, d->obu_seq, f->frame_type,
                    f->refresh_frame_flags, nmi,
                    g->mvs ? 1 : 0, g->refframes ? 1 : 0, f->show_frame,
                    d->entropy_only, g->mi_cols, g->mi_rows,
                    d->mf_cap >= nmi ? 1 : 0);
    }
#endif
    int8_t *mf_rf = NULL;
    int16_t *mf_mv = NULL;
    int mf_ok = 0;
    /* debug gate (default off): stop storing new motion fields into
     * refreshed slots from a given packet onward; slots keep their
     * previous fields. Differential diagnosis only, unset = normal. */
    {
        static int mf_save_off_from = -1;
        if (mf_save_off_from < 0) {
            const char *e = getenv("AV1_MFMV_SAVE_OFF_FROM");
            mf_save_off_from = e ? atoi(e) : (1 << 30);
        }
        if (d->frame_counter >= mf_save_off_from) nmi = 0;
    }
#ifdef AV1_DBG_TIME
    WU_LAP("pre-mf");
#endif
    /* refreshed-slot census -- the coordinator plan
     * ported to the sync wrapup. A sole refreshed inter slot gets the
     * motion field walked straight into its own arrays (no scratch
     * round-trip, no 2.75MB copy); key/intra frames fill each
     * refreshed slot directly in the loop below (flag-aware, the
     * constant -1/0 outcome); multi-slot inter frames keep
     * walk-once/copy-N (cheaper than N walks); nref == 0 frames skip
     * the walk entirely (it fed nothing but the copies). Identical
     * bytes land in the slots either way. */
    int mf_nref = 0, mf_sole = -1;
    for (int i = 0; i < AV1_NUM_REF_FRAMES; i++)
        if ((f->refresh_frame_flags >> i) & 1) { mf_nref++; mf_sole = i; }
    int mf_key_like = (f->frame_type == AV1_KEY_FRAME ||
                       f->frame_type == AV1_INTRA_ONLY_FRAME);
    int mf_direct = 0;   /* slots filled directly, no scratch copy */
    if (nmi && g->mvs && g->refframes && mf_nref > 0) {
        if (mf_key_like) {
            mf_direct = 1;   /* per-slot flag-aware fills below */
        } else if (mf_nref == 1 && d->saved_mvs[mf_sole] &&
                   d->saved_ref_frames[mf_sole]) {
            /* the walk reads only the live instance grid (g->mvs /
             * g->refframes) -- disjoint from the slot bank -- so
             * writing the destination arrays directly is the same
             * store sequence the scratch + memcpy produced. */
            mf_rf = d->saved_ref_frames[mf_sole];
            mf_mv = d->saved_mvs[mf_sole];
            mf_ok = 1;
            mf_direct = 1;
            uint8_t take16[16];
            int dtab16[16];
            mfwalk_build_tabs(d, take16, dtab16);
            if (av1_mfw_level() >= 2)
                mfwalk_avx2(g->refframes, g->mvs, take16, 0, nmi,
                            mf_rf, mf_mv);
            else
                mfwalk_scalar(g, take16, dtab16, 0, nmi, mf_rf, mf_mv,
                              0, 0, 0);
        } else {
        /* persistent scratch (grow-only; wrapup is single-threaded per
         * decoder and consumed within this call) -- avoids a
         * malloc/free pair per frame, which showed up in the keyframe
 * wrapup profile. the buffers moved from process
         * statics onto the decoder -- the grind thread's wrapup would
         * otherwise race the live coordinator's. */
        if (d->mf_cap < nmi) {
            size_t want = nmi * 2;   /* grow 2x so a late resize amortizes */
            int8_t *nr = (int8_t *)realloc(d->mf_rf_buf, want);
            int16_t *nm = (int16_t *)realloc(d->mf_mv_buf,
                                              want * 2 * sizeof(int16_t));
            if (nr && nm) {
                d->mf_rf_buf = nr; d->mf_mv_buf = nm; d->mf_cap = want;
            } else {
                free(nr); free(nm);
            }
        }
        mf_rf = (d->mf_cap >= nmi) ? d->mf_rf_buf : NULL;
        mf_mv = (d->mf_cap >= nmi) ? d->mf_mv_buf : NULL;
        if (mf_rf && mf_mv) {
            mf_ok = 1;
            /* the per-MI walk runs as the word-parallel twin (see
             * the mfwalk block above the wrapup). dist(rf) is hoisted
             * into take16/dtab16 -- same expression, same OLD
             * RefOrderHint reads, evaluated once per frame instead of
             * once per (cell, list). AV1_DBG_SAVE tracing pins the
 * scalar twin so the trace text is unchanged. (The 
 * direct path above passes 0,0,0 -- same as the 
             * coordinator port; the key/intra constant-fill memset
             * case now lives in the refresh loop.) */
            static int save_dbg = -1;
            if (save_dbg < 0) {
                const char *se = getenv("AV1_DBG_SAVE");
                save_dbg = se ? atoi(se) : 0;
            }
            uint8_t take16[16];
            int dtab16[16];
            mfwalk_build_tabs(d, take16, dtab16);
            if (av1_mfw_level() >= 2 && save_dbg != d->frame_counter)
                mfwalk_avx2(g->refframes, g->mvs, take16, 0, nmi,
                            mf_rf, mf_mv);
            else
                mfwalk_scalar(g, take16, dtab16, 0, nmi, mf_rf, mf_mv,
                              save_dbg == d->frame_counter,
                              d->frame_counter, d->obu_seq);
        }
        }   /* multi-slot / NULL-slot scratch path */
    }

#ifdef AV1_PRED_DUMP
    /* per-frame decode-order snapshot (final recon, tight YUV420) */
    if (getenv("AV1_DBG_FRSNAP")) {
        static FILE *snapf = NULL;
        if (!snapf) snapf = fopen(getenv("AV1_DBG_FRSNAP"), "wb");
        if (snapf) {
            int fw = d->fr.frame_width ? d->fr.frame_width : d->w;
            int fh_ = d->fr.frame_height ? d->fr.frame_height : d->h;
            int cw = (fw + d->seq.subsampling_x) >> d->seq.subsampling_x;
            int ch = (fh_ + d->seq.subsampling_y) >> d->seq.subsampling_y;
            fprintf(stderr, "FRSNAP pkt=%d obu=%d oh=%d w=%d h=%d\n",
                    d->frame_counter, d->obu_seq, f->order_hint, fw, fh_);
            for (int i = 0; i < fh_; i++)
                fwrite(d->cur[0] + (size_t)i * d->y_stride, 1, fw, snapf);
            for (int p = 1; p < 3; p++)
                for (int i = 0; i < ch; i++)
                    fwrite(d->cur[p] + (size_t)i * d->c_stride, 1, cw, snapf);
            fflush(snapf);
        }
    }
#endif

#ifdef AV1_DBG_TIME
    WU_LAP("pre-savecdfs");
#endif
    /* save_cdfs into refreshed slots */
    for (int i = 0; i < AV1_NUM_REF_FRAMES; i++) {
        if ((f->refresh_frame_flags >> i) & 1) {
#ifdef AV1_BLOCK_STATS
            if (getenv("AV1_DBG_SLOTS")) {
                fprintf(stderr, "SLOTUPD f%d.%d oh%d -> slot%d (refs: %d,%d,%d,%d,%d,%d,%d)\n",
                        d->frame_counter, d->obu_seq, f->order_hint, i,
                        f->ref_frame_idx[0], f->ref_frame_idx[1],
                        f->ref_frame_idx[2], f->ref_frame_idx[3],
                        f->ref_frame_idx[4], f->ref_frame_idx[5],
                        f->ref_frame_idx[6]);
            }
#endif
            d->frame_ctx[i] = d->ctx;
            d->ref_valid[i] = 1;
            d->ref_order_hint[i] = f->order_hint;
            d->ref_w[i] = f->frame_width;
            d->ref_h[i] = f->frame_height;
            d->ref_upscaled_w[i] = f->upscaled_width;
            d->ref_render_w[i] = f->render_width;
            d->ref_render_h[i] = f->render_height;
            d->ref_mi_cols[i] = f->mi_cols;
            d->ref_mi_rows[i] = f->mi_rows;
            d->ref_type[i] = f->frame_type;
            /* SavedGmType/SavedGmParams (spec 7.20) */
            memcpy(d->saved_gm_type[i], f->gm_type,
                   sizeof d->saved_gm_type[i]);
            memcpy(d->saved_gm_params[i], f->gm_params,
                   sizeof d->saved_gm_params[i]);
            /* save_grain_params(i) (spec 7.20) */
            if (d->seq.film_grain_params_present)
                d->saved_grain[i] = f->grain;
            /* SavedOrderHints (spec 7.20): this frame's per-ref-type
             * order hints (OrderHints[ref] = RefOrderHint[
             * ref_frame_idx[ref-LAST_FRAME]]), snapshotted BEFORE the
             * slot updates (see the 7.19/7.20 ordering note above). */
            for (int r = 0; r < AV1_REFS_PER_FRAME; r++)
                d->saved_order_hints[i][r] = saved_oh[r];
            if (g->segmentids && d->saved_segment_ids[i]) {
                /* ( sync port): a clean decode of a seg-off
                 * frame writes an all-zero map (intra/inter_segment_id
                 * both pin segment_id to 0, and every mi cell is covered
                 * by its block's sx_fill_rect); the sync wrapup only
                 * runs on clean decodes (tile errors return -1 before
                 * it), so a zero-marked slot already holds those exact
                 * bytes -- the copy disappears. Seg-on frames keep the
                 * verbatim grid copy. */
                if (!f->segmentation_enabled) {
                    if (!d->saved_seg_zero[i]) {
                        memset(d->saved_segment_ids[i], 0,
                               (size_t)g->mi_stride *
                               (g->mi_rows + 16));
                        d->saved_seg_zero[i] = 1;
                    }
                } else {
                    memcpy(d->saved_segment_ids[i], g->segmentids,
                           (size_t)g->mi_stride * g->mi_rows);
                    d->saved_seg_zero[i] = 0;
                }
            }
            /* SavedRefFrames / SavedMvs (spec 7.19+7.20): the motion
             * field computed before this loop (last valid list wins,
             * i.e. list 1 overwrites list 0 when both are past refs
 * with |mv| <= REFMVS_LIMIT). key-like frames fill
             * the slot's constant (-1/0) directly (flag-aware -- a
             * slot that already provably holds it is left untouched);
             * a sole refreshed inter slot was written by the walk
             * itself (mf_rf/mf_mv aliased its arrays); only multi-slot
             * inter frames still copy from the scratch.
 * FIX: the key-like fill is NOT gated on
             * mf_ok (that flag stays 0 for key-like frames -- the
 * walk never runs for them), so sync decodes
             * NEVER cleared the motion fields on a keyframe and the
             * slots kept whatever the pre-keyframe history left there.
             * The foundry's commit_meta has filled them all along
 * (the flag-aware memsets below are verbatim that
             * code); this now matches, so the entropy-grind decoder
             * (the sync path) lands in exactly the state the live
             * foundry coordinator expects at the seek keyframe. */
            if (mf_direct && mf_key_like &&
                d->saved_mvs[i] && d->saved_ref_frames[i]) {
                if (!d->saved_rf_neg1[i]) {
                    memset(d->saved_ref_frames[i], -1, nmi);
                    d->saved_rf_neg1[i] = 1;
                }
                if (!d->saved_mvs_zero[i]) {
                    memset(d->saved_mvs[i], 0,
                           nmi * 2 * sizeof(int16_t));
                    d->saved_mvs_zero[i] = 1;
                }
            } else if (mf_ok && d->saved_mvs[i] && d->saved_ref_frames[i]) {
                if (mf_direct) {
                    d->saved_rf_neg1[i] = 0;   /* same as above */
                    d->saved_mvs_zero[i] = 0;
                } else {
                    memcpy(d->saved_ref_frames[i], mf_rf, nmi);
                    memcpy(d->saved_mvs[i], mf_mv,
                           nmi * 2 * sizeof(int16_t));
                    d->saved_rf_neg1[i] = 0;   /* same as above */
                    d->saved_mvs_zero[i] = 0;
                }
            }
            /* copy current frame into the reference store -- or, with
             * the buf3 pool, hand the slot a SHARED triple: the bytes
             * are identical, and the writer is exclusive by the time
             * the next frame decodes (cur detaches in av1_alloc_frame).
             * Keyframes (all 8 slots) share ONE triple: 0 copies.
 * entropy-grind frames keep the slot's EXISTING
             * pixel binding (the seek keyframe's triple -- the ghost's
             * reference picture by design) and skip the copy/memcpy
             * entirely; the state that matters (CDFs, motion fields,
             * seg maps, slot metadata) was saved above. */
            if (!d->entropy_only) {
            if (d->buf3_on) {
                if (d->ref_b[i] != d->cur_b) {
                    av1_buf3_release(d, d->ref_b[i]);
                    __sync_fetch_and_add(&d->cur_b->rc, 1);
                    av1_buf3_bind_ref(d, i, d->cur_b);
                }
            } else {
            size_t ys = (size_t)d->y_stride * d->buf_h;
            size_t cs = (size_t)d->c_stride * (d->buf_h / 2);
            if (d->ref[i][0] && d->cur[0]) {
                memcpy(d->ref[i][0], d->cur[0], ys);
                memcpy(d->ref[i][1], d->cur[1], cs);
                memcpy(d->ref[i][2], d->cur[2], cs);
            }
            }
            }
        }
    }
#ifdef AV1_DBG_TIME
    WU_LAP("post-refs");
#endif
    /* mf_rf / mf_mv live in the persistent wrapup scratch now -- no
     * per-frame free. */

#ifdef AV1_BLOCK_STATS
    /* debug: per-mi block info dump for damage cross-tabulation.
     * AV1_MI_DUMP=path, AV1_MI_DUMP_FC=frame_counter gate,
     * AV1_MI_DUMP_OBU=obu_seq gate (0 = all). Binary record per mi:
     * ymode, ref0, ref1, comp_group, compound_idx, skip, misize,
     * mv0row, mv0col, mv1row, mv1col (int16 LE). */
    {
        static int mi_dump_inited = 0;
        static const char *mi_dump_path = NULL;
        static int mi_dump_fc = -1, mi_dump_obu = 0;
        if (!mi_dump_inited) {
            mi_dump_inited = 1;
            mi_dump_path = getenv("AV1_MI_DUMP");
            const char *fc = getenv("AV1_MI_DUMP_FC");
            mi_dump_fc = fc ? atoi(fc) : -1;
            const char *ob = getenv("AV1_MI_DUMP_OBU");
            mi_dump_obu = ob ? atoi(ob) : 0;
        }
        if (mi_dump_path && (mi_dump_fc < 0 ||
                             d->frame_counter == mi_dump_fc) &&
            (mi_dump_obu == 0 || d->obu_seq == mi_dump_obu) &&
            g->ymodes && g->refframes && g->mvs) {
            char pn[512];
            snprintf(pn, sizeof pn, "%s_f%d_%d.bin", mi_dump_path,
                     d->frame_counter, d->obu_seq);
            FILE *mf = fopen(pn, "wb");
            if (mf) {
                fprintf(mf, "GMP");
                for (int ref = 1; ref <= 7; ref++) {
                    fprintf(mf, " %d:", d->fr.gm_type[ref]);
                    for (int j = 0; j < 6; j++)
                        fprintf(mf, "%d,", d->fr.gm_params[ref][j]);
                }
                fprintf(mf, "\n");
                size_t nmi0 = (size_t)g->mi_stride * g->mi_rows;
                for (size_t k = 0; k < nmi0; k++) {
                    unsigned char rec[16];
                    memset(rec, 0, sizeof rec);
                    rec[0] = g->ymodes[k];
                    rec[1] = (unsigned char)(int8_t)g->refframes[k * 2];
                    rec[2] = (unsigned char)(int8_t)g->refframes[k * 2 + 1];
                    rec[3] = g->comp_group_idxs ? g->comp_group_idxs[k] : 0;
                    rec[4] = g->compound_idxs ? g->compound_idxs[k] : 1;
                    rec[5] = g->skips ? g->skips[k] : 0;
                    rec[6] = g->misizes ? g->misizes[k] : 0;
                    int16_t *mvp = (int16_t *)&rec[7];
                    mvp[0] = g->mvs[k * 4];
                    mvp[1] = g->mvs[k * 4 + 1];
                    mvp[2] = g->mvs[k * 4 + 2];
                    mvp[3] = g->mvs[k * 4 + 3];
                    fwrite(rec, 1, 16, mf);
                }
                fclose(mf);
            }
        }
    }
#endif
}

/* ------------------------------------------------------------------ */
/* Output conversion                                                    */
/* ------------------------------------------------------------------ */
#if defined(__x86_64__) || defined(_M_X64)
static int yuvrgb_have_ssse3(void);
static int yuvrgb_have_avx2(void);
static void yuv420_to_rgb_avx2(const uint8_t *y, const uint8_t *cb,
                               const uint8_t *cr, int y_stride,
                               int c_stride, int width, int height,
                               uint8_t *rgb);
static void yuv420_to_rgb_ssse3(const uint8_t *y, const uint8_t *cb,
                                const uint8_t *cr, int y_stride,
                                int c_stride, int width, int height,
                                uint8_t *rgb);
static void yuv420_to_bgra_avx2(const uint8_t *y, const uint8_t *cb,
                                const uint8_t *cr, int y_stride,
                                int c_stride, int width, int height,
                                uint8_t *bgra);
#endif
static void yuv420_to_rgb(const uint8_t *y, const uint8_t *cb,
                          const uint8_t *cr, int y_stride, int c_stride,
                          int width, int height, uint8_t *rgb) {
    /* per-frame speed harnesses pass NULL: decode output state is
     * fully updated by the callers; only the RGB write is skipped */
    if (!rgb) return;
#if defined(__x86_64__) || defined(_M_X64)
    if (yuvrgb_have_avx2()) {
        yuv420_to_rgb_avx2(y, cb, cr, y_stride, c_stride, width, height, rgb);
        return;
    }
    if (yuvrgb_have_ssse3()) {
        yuv420_to_rgb_ssse3(y, cb, cr, y_stride, c_stride, width, height, rgb);
        return;
    }
#endif
    /* The chroma terms depend only on (U,V) and are shared by the two
     * luma samples of each 4:2:0 pair -- computing them once per pair
     * is integer-exact and halves the multiplies. */
    for (int j = 0; j < height; j++) {
        const uint8_t *yrow = y + (size_t)j * y_stride;
        const uint8_t *urow = cb + (size_t)(j >> 1) * c_stride;
        const uint8_t *vrow = cr + (size_t)(j >> 1) * c_stride;
        uint8_t *out = rgb + (size_t)j * width * 3;
        int i = 0;
        for (; i + 1 < width; i += 2) {
            int U = urow[i >> 1] - 128;
            int V = vrow[i >> 1] - 128;
            int dR = (1402 * V + 512) >> 10;
            int dG = (344 * U + 714 * V + 512) >> 10;
            int dB = (1772 * U + 512) >> 10;
            for (int k = 0; k < 2; k++) {
                int Y = yrow[i + k];
                out[(i + k) * 3 + 0] = (uint8_t)av1_clip_pix8(Y + dR);
                out[(i + k) * 3 + 1] = (uint8_t)av1_clip_pix8(Y - dG);
                out[(i + k) * 3 + 2] = (uint8_t)av1_clip_pix8(Y + dB);
            }
        }
        for (; i < width; i++) {
            int Y = yrow[i];
            int U = urow[i >> 1] - 128;
            int V = vrow[i >> 1] - 128;
            int R = Y + ((1402 * V + 512) >> 10);
            int G = Y - ((344 * U + 714 * V + 512) >> 10);
            int B = Y + ((1772 * U + 512) >> 10);
            out[i * 3 + 0] = (uint8_t)av1_clip_pix8(R);
            out[i * 3 + 1] = (uint8_t)av1_clip_pix8(G);
            out[i * 3 + 2] = (uint8_t)av1_clip_pix8(B);
        }
    }
}

/* public export of the SAME converter (AVX2/SSSE3/scalar dispatch
 * unchanged) for the player's present-time YUV->RGB pass -- the YUV
 * video queue stores compact 4:2:0 triples and converts at display
 * time with the exact kernel the collect path used, so the presented
 * bytes are bit-identical to the RGB-ring pipeline. */
void av1dec_yuv420_to_rgb(const uint8_t *y, const uint8_t *cb,
                          const uint8_t *cr, int y_stride, int c_stride,
                          int width, int height, uint8_t *rgb) {
    yuv420_to_rgb(y, cb, cr, y_stride, c_stride, width, height, rgb);
}

/* scalar BGRA reference. Same integer math as the RGB
 * converter (same chroma deltas, same clip), one output pixel =
 * [B,G,R,255] -- byte-identical to bran_widen_rgb_bgra() applied to
 * the RGB24 converter's output. Gated against the AVX2 twin and the
 * composite by scripts/av1_yuvbgra_test.c. */
static void yuv420_to_bgra_c(const uint8_t *y, const uint8_t *cb,
                             const uint8_t *cr, int y_stride,
                             int c_stride, int width, int height,
                             uint8_t *bgra) {
    if (!bgra) return;
    for (int j = 0; j < height; j++) {
        const uint8_t *yrow = y + (size_t)j * y_stride;
        const uint8_t *urow = cb + (size_t)(j >> 1) * c_stride;
        const uint8_t *vrow = cr + (size_t)(j >> 1) * c_stride;
        uint8_t *out = bgra + (size_t)j * width * 4;
        int i = 0;
        for (; i + 1 < width; i += 2) {
            int U = urow[i >> 1] - 128;
            int V = vrow[i >> 1] - 128;
            int dR = (1402 * V + 512) >> 10;
            int dG = (344 * U + 714 * V + 512) >> 10;
            int dB = (1772 * U + 512) >> 10;
            for (int k = 0; k < 2; k++) {
                int Y = yrow[i + k];
                out[(i + k) * 4 + 0] = (uint8_t)av1_clip_pix8(Y + dB);
                out[(i + k) * 4 + 1] = (uint8_t)av1_clip_pix8(Y - dG);
                out[(i + k) * 4 + 2] = (uint8_t)av1_clip_pix8(Y + dR);
                out[(i + k) * 4 + 3] = 255;
            }
        }
        for (; i < width; i++) {
            int Y = yrow[i];
            int U = urow[i >> 1] - 128;
            int V = vrow[i >> 1] - 128;
            int R = Y + ((1402 * V + 512) >> 10);
            int G = Y - ((344 * U + 714 * V + 512) >> 10);
            int B = Y + ((1772 * U + 512) >> 10);
            out[i * 4 + 0] = (uint8_t)av1_clip_pix8(B);
            out[i * 4 + 1] = (uint8_t)av1_clip_pix8(G);
            out[i * 4 + 2] = (uint8_t)av1_clip_pix8(R);
            out[i * 4 + 3] = 255;
        }
    }
}

/* public BGRA export -- one pass replaces the present-path
 * YUV->RGB24 + widen composite (per painted 4K frame: ~95MB of
 * lock-held copies -> one ~45MB lock-free pass). */
void av1dec_yuv420_to_bgra(const uint8_t *y, const uint8_t *cb,
                           const uint8_t *cr, int y_stride, int c_stride,
                           int width, int height, uint8_t *bgra) {
    if (!bgra) return;
#if defined(__x86_64__) || defined(_M_X64)
    if (yuvrgb_have_avx2()) {
        yuv420_to_bgra_avx2(y, cb, cr, y_stride, c_stride,
                            width, height, bgra);
        return;
    }
#endif
    yuv420_to_bgra_c(y, cb, cr, y_stride, c_stride, width, height, bgra);
}

/* ================================================================== */
/* color-correct presentation conversion */
/*                                                                    */
/* The kernels above assume FULL-RANGE BT.601 (JPEG) input and point-  */
/* sample the 4:2:0 chroma; every file in the corpus signals           */
/* LIMITED-range BT.709, so the picture rendered with blacks at 16,    */
/* whites at 235, a 601-on-709 hue shift and blocky chroma (the        */
/* color description and converts with                                */
/*   R = ((Y-y_off)*y_mul + (Cr-128)*r_v      + 4096) >> 13           */
/*   G = ((Y-y_off)*y_mul - (Cb-128)*g_u - (Cr-128)*g_v + 4096) >> 13 */
/*   B = ((Y-y_off)*y_mul + (Cb-128)*b_u      + 4096) >> 13           */
/* (2^13 fixed point, round-half-up; coefficients derived exactly from */
/* the ITU-T H.273 forward definitions with rational arithmetic by     */
/* scripts/v996_cc_derive.py -- worst deviation from the exact         */
/* rational inverse over the whole legal input cube: 0.52 LSB).        */
/* Chroma 4:2:0 -> 4:4:4 is a separable quarter-bilinear respecting    */
/* chroma_sample_position:                                            */
/*   csp 0 (default, "between"): vertical first t=(3a+b+2)>>2, then    */
/*       horizontal out[2i]=(3t+t[i-1]+2)>>2, out[2i+1]=(3t+t[i+1]+2)>>2 */
/*   csp 1: horizontally centered, vertically co-sited (even row copy; */
/*       odd row (a+b+1)>>1)                                          */
/*   csp 2: co-sited on both axes                                     */
/* nearest (BRAN_CCNEAREST=1): point-sample geometry with the */
/*       CORRECT range/matrix -- isolates the upsample change          */
/* legacy (BRAN_CCLEGACY=1): the pixels byte-for-byte (the */
/*       kernels above) -- the on-box A/B twin                         */
/* The scalar reference and the AVX2 twin evaluate the SAME integer   */
/* expressions (proofs at the twin).                                  */
/* ================================================================== */

/* the chroma mix lines are x4/x16 EXACT integers (no
 * rounding in the upsampling) and the matrix is 2^20 with ONE final
 * round -- worst 0.5002 LSB from the exact rational inverse ( 's
 * two-stage 8-bit/2^13 rounding was ~2.1 LSB worst on chroma-heavy
 * pixels; that residual read as a slight per-frame color deviation vs
 * GPU/float reference players on motion frames).
 * [full][bt709]; scripts/s9992/s114_cc_derive.py output. Domains:
 * y_mul is 2^20 (luma), r_v/g_u/g_v/b_u are 2^16 for the x16-scaled
 * EXACT chroma mix; one final >>20 round (CC_RND). */
static const av1_cc_t av1_cc_tab_[2][2] = {
    { /* full = 0 (limited range) */
        /* bt601  */ { 16, 1220945, 104597, 25675, 53279, 132201, 0, 0, 0, 0 },
        /* bt709  */ { 16, 1220945, 117489, 13975, 34925, 138438, 0, 0, 0, 0 } },
    { /* full = 1 (full range) */
        /* bt601  */ { 0, 1048576, 91881, 22553, 46802, 116130, 0, 0, 0, 0 },
        /* bt709  */ { 0, 1048576, 103206, 12276, 30679, 121609, 0, 0, 0, 0 } }
};
enum { CC_RND = 1 << 19 };   /* single final round for >>20 */

#if defined(__x86_64__) || defined(_M_X64)
static int yuvrgb_have_avx2(void);   /* defined below (twin section) */
static void yuv420_to_rgb_cc_avx2(const uint8_t *y, const uint8_t *cb,
                                   const uint8_t *cr, int y_stride,
                                   int c_stride, int width, int height,
                                   uint8_t *rgb, const av1_cc_t *cc);
static void yuv420_to_bgra_cc_avx2(const uint8_t *y, const uint8_t *cb,
                                   const uint8_t *cr, int y_stride,
                                   int c_stride, int width, int height,
                                   uint8_t *bgra, const av1_cc_t *cc);
/* AVX-512 twins (defined in the twin section below) */
static int yuvrgb_have_avx512(void);
static void yuv420_to_rgb_cc_avx512(const uint8_t *y, const uint8_t *cb,
                                    const uint8_t *cr, int y_stride,
                                    int c_stride, int width, int height,
                                    uint8_t *rgb, const av1_cc_t *cc);
static void yuv420_to_bgra_cc_avx512(const uint8_t *y, const uint8_t *cb,
                                     const uint8_t *cr, int y_stride,
                                     int c_stride, int width, int height,
                                     uint8_t *bgra, const av1_cc_t *cc);
/* the v1.0.4 fused converters (twin section below): vmix+hmix+row
 * in one pass, no ul/vl/tbuf scratch round-trip.  BRAN_NO_CCFUSE=1
 * pins the old two-stage kernels (the A/B differential). */
static void yuv420_to_rgb_cc_fused_avx512(const uint8_t *y, const uint8_t *cb,
                                          const uint8_t *cr, int y_stride,
                                          int c_stride, int width, int height,
                                          uint8_t *rgb, const av1_cc_t *cc);
static void yuv420_to_bgra_cc_fused_avx512(const uint8_t *y, const uint8_t *cb,
                                           const uint8_t *cr, int y_stride,
                                           int c_stride, int width, int height,
                                           uint8_t *bgra, const av1_cc_t *cc);
static void yuv420_to_rgb_cc_fused_avx2(const uint8_t *y, const uint8_t *cb,
                                        const uint8_t *cr, int y_stride,
                                        int c_stride, int width, int height,
                                        uint8_t *rgb, const av1_cc_t *cc);
static void yuv420_to_bgra_cc_fused_avx2(const uint8_t *y, const uint8_t *cb,
                                         const uint8_t *cr, int y_stride,
                                         int c_stride, int width, int height,
                                         uint8_t *bgra, const av1_cc_t *cc);
static int cc_fuse_ok(void);
#endif

/* Resolve a parsed sequence header (plus the frame height, used only
 * to infer the matrix when the stream leaves it unspecified) into the
 * converter constants. matrix_coefficients: 1 = BT.709, 5/6 = the
 * BT.601 family, anything else (0/2/..) inferred: >=720 lines ->
 * BT.709, else BT.601 (the common broadcast convention). */
static void av1_cc_from_seq(av1_cc_t *cc, const av1_seq_t *s, int height) {
    static int mode = -1;   /* 0 default, 1 nearest twin, 2 legacy twin */
    if (mode < 0) {
        const char *e;
        mode = 0;
        if ((e = getenv("BRAN_CCNEAREST")) && *e && strcmp(e, "0"))
            mode = 1;
        else if ((e = getenv("BRAN_CCLEGACY")) && *e && strcmp(e, "0"))
            mode = 2;
    }
    memset(cc, 0, sizeof(*cc));
    if (mode == 2) { cc->legacy = 1; cc->nearest = 1; return; }
    int bt709;
    if (s->matrix_coefficients == 1) bt709 = 1;
    else if (s->matrix_coefficients == 5 || s->matrix_coefficients == 6)
        bt709 = 0;
    else bt709 = (height >= 720);
    *cc = av1_cc_tab_[s->color_range ? 1 : 0][bt709];
    if (mode == 1) cc->nearest = 1;
    cc->csp = (uint8_t)(s->chroma_sample_position & 3);
}

int av1dec_get_cc(const av1dec_t *dec, av1_cc_t *out) {
    if (!out) return 0;
    memset(out, 0, sizeof(*out));
    if (!dec || !dec->have_seq) {
        out->legacy = 1;   /* pre-seq: keep the look */
        out->nearest = 1;
        return 0;
    }
    av1_cc_from_seq(out, &dec->seq, dec->height);
    return 1;
}

/* ---- per-thread scratch: two full-width upsampled chroma lines +
 * two padded (chroma-width+2) vertical-mix rows.
 * grow-only TLS arena -- the old malloc/free pair per
 * conversion call was 2 libc calls + 25KB alloc churn per frame (the
 * replay thread converts every presented frame). TLS because the
 * replay/present path and an in-decoder emission (show_existing /
 * foundry event tail) can convert on different threads concurrently;
 * each keeps its own arena, no lock, no race. Growth keeps the old
 * bytes alive (they are overwritten in full before any read anyway;
 * the arena is recycled, never reallocated smaller). */
typedef struct {
    uint16_t *ul, *vl;   /* width each: x16 EXACT upsampled chroma */
    uint16_t *tu, *tv;   /* chroma-width + 2 each: x4 vertical mix */
} av1_cc_scratch;

static int cc_scratch_init(av1_cc_scratch *s, int width) {
    int cw = (width + 1) >> 1;
    size_t want = ((size_t)width * 2 + (size_t)(cw + 2)) * 2 * sizeof(uint16_t);
    static _Thread_local uint16_t *cc_arena;
    static _Thread_local size_t cc_arena_cap;
    if (cc_arena_cap < want) {
        /* 2x growth so a late width change amortizes */
        size_t gw = want * 2;
        uint16_t *nb = (uint16_t *)realloc(cc_arena, gw);
        if (!nb) {
            nb = (uint16_t *)realloc(cc_arena, want);
            if (!nb) return 0;
            gw = want;
        }
        cc_arena = nb;
        cc_arena_cap = gw;
    }
    s->ul = cc_arena;
    s->vl = s->ul + width;
    s->tu = s->vl + width;
    s->tv = s->tu + cw + 2;
    return 1;
}
static void cc_scratch_free(av1_cc_scratch *s) { (void)s; }

/* neighbor chroma row for luma row j (odd rows look down, even rows
 * look up -- the csp-0 "between" geometry; edge rows clamp) */
static const uint8_t *cc_neighbor_row(const uint8_t *c, int cs, int cj,
                                      int crows, int jodd) {
    int n = jodd ? cj + 1 : cj - 1;
    if (n < 0) n = 0;
    if (n > crows - 1) n = crows - 1;
    return c + (size_t)n * cs;
}

/* vertical mix into the padded row tbuf[0..cw+1] (t[0] at tbuf[1];
 * edges clamp to the interior). nearest = plain row copy (the 
 * geometry ignores the vertical position). */
static void cc_vmix_c(uint16_t *tbuf, int cw, const uint8_t *cj,
                      const uint8_t *cn, int csp, int jodd, int nearest) {
    /* the mix is EXACT (no rounding): x4 scale. nearest keeps
 * the geometry (plain sample), scaled x4. */
    if (nearest) {
        for (int i = 0; i < cw; i++) tbuf[1 + i] = (uint16_t)(4 * cj[i]);
    } else if (csp == 0) {
        for (int i = 0; i < cw; i++)
            tbuf[1 + i] = (uint16_t)(3 * cj[i] + cn[i]);
    } else if (!jodd) {           /* csp 1/2, even luma row: co-sited */
        for (int i = 0; i < cw; i++) tbuf[1 + i] = (uint16_t)(4 * cj[i]);
    } else {                      /* odd row: exact (cj + cn) / 2 */
        for (int i = 0; i < cw; i++)
            tbuf[1 + i] = (uint16_t)(2 * cj[i] + 2 * cn[i]);
    }
    tbuf[0] = tbuf[1];
    tbuf[cw + 1] = tbuf[cw];
}

/* horizontal mix of the padded row into the full-width line. */
static void cc_hmix_c(uint16_t *dst, int width, const uint16_t *tbuf,
                      int csp, int nearest) {
    /* EXACT x16-scale horizontal mix (input lines are x4). */
    if (nearest) {
        for (int x = 0; x < width; x++)
            dst[x] = (uint16_t)(4 * tbuf[1 + (x >> 1)]);
        return;
    }
    if (csp == 2) {               /* co-sited */
        for (int x = 0; x + 1 < width; x += 2) {
            int t = tbuf[1 + (x >> 1)];
            dst[x] = (uint16_t)(4 * t);
            dst[x + 1] = (uint16_t)(2 * t + 2 * tbuf[2 + (x >> 1)]);
        }
        if (width & 1)
            dst[width - 1] = (uint16_t)(4 * tbuf[1 + ((width - 1) >> 1)]);
        return;
    }
    /* csp 0/1: centered quarter-bilinear, EXACT */
    for (int x = 0; x + 1 < width; x += 2) {
        int i = x >> 1;
        int t = tbuf[1 + i];
        dst[x] = (uint16_t)(3 * t + tbuf[i]);
        dst[x + 1] = (uint16_t)(3 * t + tbuf[2 + i]);
    }
    if (width & 1) {
        int i = (width - 1) >> 1;
        int t = tbuf[1 + i];
        dst[width - 1] = (uint16_t)(3 * t + tbuf[i]);
    }
}

/* scalar kernels (the bit-exactness reference for the AVX2
 * twins; also the csp!=0 path and the no-AVX2 fallback). */
static void yuv420_to_rgb_cc_c(const uint8_t *y, const uint8_t *cb,
                               const uint8_t *cr, int y_stride,
                               int c_stride, int width, int height,
                               uint8_t *rgb, const av1_cc_t *cc) {
    if (!rgb) return;
    av1_cc_scratch sc;
    if (!cc_scratch_init(&sc, width)) {
        yuv420_to_rgb(y, cb, cr, y_stride, c_stride, width, height, rgb);
        return;
    }
    int cw = (width + 1) >> 1, crows = (height + 1) >> 1;
    for (int j = 0; j < height; j++) {
        int cj = j >> 1, jodd = j & 1;
        const uint8_t *un = cc_neighbor_row(cb, c_stride, cj, crows, jodd);
        const uint8_t *vn = cc_neighbor_row(cr, c_stride, cj, crows, jodd);
        cc_vmix_c(sc.tu, cw, cb + (size_t)cj * c_stride, un, cc->csp,
                  jodd, cc->nearest);
        cc_vmix_c(sc.tv, cw, cr + (size_t)cj * c_stride, vn, cc->csp,
                  jodd, cc->nearest);
        cc_hmix_c(sc.ul, width, sc.tu, cc->csp, cc->nearest);
        cc_hmix_c(sc.vl, width, sc.tv, cc->csp, cc->nearest);
        const uint8_t *yrow = y + (size_t)j * y_stride;
        uint8_t *out = rgb + (size_t)j * width * 3;
        for (int x = 0; x < width; x++) {
            /* x16 EXACT chroma, 2^20 luma, ONE final round */
            int Yt = (yrow[x] - cc->y_off) * cc->y_mul;
            int U = sc.ul[x] - 2048;
            int V = sc.vl[x] - 2048;
            int R = (Yt + V * cc->r_v + CC_RND) >> 20;
            int G = (Yt + CC_RND - U * cc->g_u - V * cc->g_v) >> 20;
            int B = (Yt + U * cc->b_u + CC_RND) >> 20;
            out[x * 3 + 0] = (uint8_t)av1_clip_pix8(R);
            out[x * 3 + 1] = (uint8_t)av1_clip_pix8(G);
            out[x * 3 + 2] = (uint8_t)av1_clip_pix8(B);
        }
    }
    cc_scratch_free(&sc);
}

static void yuv420_to_bgra_cc_c(const uint8_t *y, const uint8_t *cb,
                                const uint8_t *cr, int y_stride,
                                int c_stride, int width, int height,
                                uint8_t *bgra, const av1_cc_t *cc) {
    if (!bgra) return;
    av1_cc_scratch sc;
    if (!cc_scratch_init(&sc, width)) {
        yuv420_to_bgra_c(y, cb, cr, y_stride, c_stride, width, height,
                         bgra);
        return;
    }
    int cw = (width + 1) >> 1, crows = (height + 1) >> 1;
    for (int j = 0; j < height; j++) {
        int cj = j >> 1, jodd = j & 1;
        const uint8_t *un = cc_neighbor_row(cb, c_stride, cj, crows, jodd);
        const uint8_t *vn = cc_neighbor_row(cr, c_stride, cj, crows, jodd);
        cc_vmix_c(sc.tu, cw, cb + (size_t)cj * c_stride, un, cc->csp,
                  jodd, cc->nearest);
        cc_vmix_c(sc.tv, cw, cr + (size_t)cj * c_stride, vn, cc->csp,
                  jodd, cc->nearest);
        cc_hmix_c(sc.ul, width, sc.tu, cc->csp, cc->nearest);
        cc_hmix_c(sc.vl, width, sc.tv, cc->csp, cc->nearest);
        const uint8_t *yrow = y + (size_t)j * y_stride;
        uint8_t *out = bgra + (size_t)j * width * 4;
        for (int x = 0; x < width; x++) {
            /* x16 EXACT chroma, 2^20 luma, ONE final round */
            int Yt = (yrow[x] - cc->y_off) * cc->y_mul;
            int U = sc.ul[x] - 2048;
            int V = sc.vl[x] - 2048;
            int R = (Yt + V * cc->r_v + CC_RND) >> 20;
            int G = (Yt + CC_RND - U * cc->g_u - V * cc->g_v) >> 20;
            int B = (Yt + U * cc->b_u + CC_RND) >> 20;
            out[x * 4 + 0] = (uint8_t)av1_clip_pix8(B);
            out[x * 4 + 1] = (uint8_t)av1_clip_pix8(G);
            out[x * 4 + 2] = (uint8_t)av1_clip_pix8(R);
            out[x * 4 + 3] = 255;
        }
    }
    cc_scratch_free(&sc);
}

static int cc_fuse_ok(void) {
    static int cached = -1;
    if (cached < 0) cached = getenv("BRAN_NO_CCFUSE") ? 0 : 1;
    return cached;
}

void av1dec_yuv420_to_rgb_cc(const uint8_t *y, const uint8_t *cb,
                             const uint8_t *cr, int y_stride, int c_stride,
                             int width, int height, uint8_t *rgb,
                             const av1_cc_t *cc) {
    if (width <= 0 || height <= 0) return;
    if (!cc || cc->legacy) {
        yuv420_to_rgb(y, cb, cr, y_stride, c_stride, width, height, rgb);
        return;
    }
#if defined(__x86_64__) || defined(_M_X64)
    /* the v1.0.4 fused converters first (no scratch round-trip);
     * the width guards keep every vector load in-row */
    if (cc_fuse_ok() && (cc->nearest || cc->csp == 0)) {
        if (yuvrgb_have_avx512() && width >= 64) {
            yuv420_to_rgb_cc_fused_avx512(y, cb, cr, y_stride, c_stride,
                                          width, height, rgb, cc);
            return;
        }
        if (yuvrgb_have_avx2() && width >= 32) {
            yuv420_to_rgb_cc_fused_avx2(y, cb, cr, y_stride, c_stride,
                                        width, height, rgb, cc);
            return;
        }
    }
    if (yuvrgb_have_avx512() && (cc->nearest || cc->csp == 0)) {
        yuv420_to_rgb_cc_avx512(y, cb, cr, y_stride, c_stride, width,
                                height, rgb, cc);
        return;
    }
    if (yuvrgb_have_avx2() && (cc->nearest || cc->csp == 0)) {
        yuv420_to_rgb_cc_avx2(y, cb, cr, y_stride, c_stride, width,
                              height, rgb, cc);
        return;
    }
#endif
    yuv420_to_rgb_cc_c(y, cb, cr, y_stride, c_stride, width, height,
                       rgb, cc);
}

void av1dec_yuv420_to_bgra_cc(const uint8_t *y, const uint8_t *cb,
                              const uint8_t *cr, int y_stride, int c_stride,
                              int width, int height, uint8_t *bgra,
                              const av1_cc_t *cc) {
    if (width <= 0 || height <= 0) return;
    if (!cc || cc->legacy) {
        yuv420_to_bgra_c(y, cb, cr, y_stride, c_stride, width, height,
                         bgra);
        return;
    }
#if defined(__x86_64__) || defined(_M_X64)
    /* the v1.0.4 fused converters first (no scratch round-trip);
     * the width guards keep every vector load in-row */
    if (cc_fuse_ok() && (cc->nearest || cc->csp == 0)) {
        if (yuvrgb_have_avx512() && width >= 64) {
            yuv420_to_bgra_cc_fused_avx512(y, cb, cr, y_stride, c_stride,
                                           width, height, bgra, cc);
            return;
        }
        if (yuvrgb_have_avx2() && width >= 32) {
            yuv420_to_bgra_cc_fused_avx2(y, cb, cr, y_stride, c_stride,
                                         width, height, bgra, cc);
            return;
        }
    }
    if (yuvrgb_have_avx512() && (cc->nearest || cc->csp == 0)) {
        yuv420_to_bgra_cc_avx512(y, cb, cr, y_stride, c_stride, width,
                                 height, bgra, cc);
        return;
    }
    if (yuvrgb_have_avx2() && (cc->nearest || cc->csp == 0)) {
        yuv420_to_bgra_cc_avx2(y, cb, cr, y_stride, c_stride, width,
                               height, bgra, cc);
        return;
    }
#endif
    yuv420_to_bgra_cc_c(y, cb, cr, y_stride, c_stride, width, height,
                        bgra, cc);
}

/* internal: every in-decoder RGB emit resolves the decoder's own
 * color description (sync output, show_existing, foundry event tail).
 * rgb_out == NULL (speed harnesses) skips the write, same as always. */
static void yuv420_to_rgb_seq(const av1dec_t *d, const uint8_t *y,
                              const uint8_t *cb, const uint8_t *cr,
                              int y_stride, int c_stride, int width,
                              int height, uint8_t *rgb) {
    av1_cc_t cc;
    av1_cc_from_seq(&cc, &d->seq, d->height);
    av1dec_yuv420_to_rgb_cc(y, cb, cr, y_stride, c_stride, width, height,
                            rgb, &cc);
}

#if defined(__x86_64__) || defined(_M_X64)
#define AV1_YUVRGB_SIMD 1
#include <immintrin.h>

static int yuvrgb_have_ssse3(void) {
    static int cached = -1;
    if (cached < 0) {
        cached = __builtin_cpu_supports("ssse3") ? 1 : 0;
        if (cached && getenv("BRAN_NO_SSSE3")) cached = 0;
    }
    return cached;
}

/* SSSE3 fast path: 8 luma pixels per iteration.
 *
 * Bit-exactness vs the scalar loop above:
 *  - the chroma deltas dR/dG/dB are the SAME integer expressions
 *    ((1402*V + 512) >> 10 etc.) computed per (U,V) pair; each delta is
 *    duplicated to the pair's two luma lanes (unpacklo_epi16 of a
 *    4-lane vector), exactly like the scalar k-loop;
 *  - rows are processed in pairs so the chroma vectors are computed
 *    once for both rows -- urow/vrow depend on j>>1, so the values are
 *    identical (the scalar code recomputes them per row);
 *  - Y +/- delta stays within int16 (|delta| <= 183), and
 *    packus_epi16 saturation is identical to clip_pix8 on that range;
 *  - the 24 output bytes of 8 pixels are written with two pshufb-
 *    merged stores (16B + 8B) -- a pure byte permutation of the same
 *    values the scalar loop stores one by one.
 * Tail pixels (width % 8) and odd rows fall back to the scalar loops
 * verbatim. */
__attribute__((target("ssse3")))
static void yuv420_to_rgb_rowpair_ssse3(
        const uint8_t *yrow, const uint8_t *yrow2,
        const uint8_t *urow, const uint8_t *vrow, int width,
        uint8_t *out, uint8_t *out2) {
    /* out0 slots 0..15 = r0 g0 b0 r1 g1 b1 r2 g2 b2 r3 g3 b3 r4 g4 b4 r5
     * tRG = [r0 g0 r1 g1 r2 g2 r3 g3 r4 g4 r5 g5 r6 g6 r7 g7]
     * uB  = [b0 b0 b1 b1 b2 b2 b3 b3 b4 b4 b5 b5 b6 b6 b7 b7]  */
    const __m128i maskRG0 = _mm_setr_epi8(
        0, 1, -1, 2, 3, -1, 4, 5, -1, 6, 7, -1, 8, 9, -1, 10);
    const __m128i maskB0 = _mm_setr_epi8(
        -1, -1, 0, -1, -1, 2, -1, -1, 4, -1, -1, 6, -1, -1, 8, -1);
    /* out1 slots 16..23 (low 8 bytes) = g5 b5 r6 g6 b6 r7 g7 b7 */
    const __m128i maskRG1 = _mm_setr_epi8(
        11, -1, 12, 13, -1, 14, 15, -1, -1, -1, -1, -1, -1, -1, -1, -1);
    const __m128i maskB1 = _mm_setr_epi8(
        -1, 10, -1, -1, 12, -1, -1, 14, -1, -1, -1, -1, -1, -1, -1, -1);
    const __m128i zero = _mm_setzero_si128();
    const __m128i zero8 = zero;

    int i = 0;
    for (; i + 8 <= width; i += 8) {
        /* chroma deltas for the 4 pairs (scalar, exact) */
        int U0 = urow[(i >> 1) + 0] - 128, V0 = vrow[(i >> 1) + 0] - 128;
        int U1 = urow[(i >> 1) + 1] - 128, V1 = vrow[(i >> 1) + 1] - 128;
        int U2 = urow[(i >> 1) + 2] - 128, V2 = vrow[(i >> 1) + 2] - 128;
        int U3 = urow[(i >> 1) + 3] - 128, V3 = vrow[(i >> 1) + 3] - 128;
        int dR0 = (1402 * V0 + 512) >> 10;
        int dG0 = (344 * U0 + 714 * V0 + 512) >> 10;
        int dB0 = (1772 * U0 + 512) >> 10;
        int dR1 = (1402 * V1 + 512) >> 10;
        int dG1 = (344 * U1 + 714 * V1 + 512) >> 10;
        int dB1 = (1772 * U1 + 512) >> 10;
        int dR2 = (1402 * V2 + 512) >> 10;
        int dG2 = (344 * U2 + 714 * V2 + 512) >> 10;
        int dB2 = (1772 * U2 + 512) >> 10;
        int dR3 = (1402 * V3 + 512) >> 10;
        int dG3 = (344 * U3 + 714 * V3 + 512) >> 10;
        int dB3 = (1772 * U3 + 512) >> 10;
        __m128i dr4 = _mm_set_epi16(0, 0, 0, 0, (short)dR3, (short)dR2,
                                     (short)dR1, (short)dR0);
        __m128i dg4 = _mm_set_epi16(0, 0, 0, 0, (short)dG3, (short)dG2,
                                     (short)dG1, (short)dG0);
        __m128i db4 = _mm_set_epi16(0, 0, 0, 0, (short)dB3, (short)dB2,
                                     (short)dB1, (short)dB0);
        /* pair duplication: lane k -> lanes 2k, 2k+1 */
        __m128i dr8 = _mm_unpacklo_epi16(dr4, dr4);
        __m128i dg8 = _mm_unpacklo_epi16(dg4, dg4);
        __m128i db8 = _mm_unpacklo_epi16(db4, db4);

        __m128i ybytes = _mm_loadl_epi64((const __m128i *)(yrow + i));
        __m128i y16 = _mm_unpacklo_epi8(ybytes, zero);
        __m128i r16 = _mm_add_epi16(y16, dr8);
        __m128i g16 = _mm_sub_epi16(y16, dg8);
        __m128i b16 = _mm_add_epi16(y16, db8);
        __m128i r8 = _mm_packus_epi16(r16, r16);
        __m128i g8 = _mm_packus_epi16(g16, g16);
        __m128i b8 = _mm_packus_epi16(b16, b16);
        __m128i tRG = _mm_unpacklo_epi8(r8, g8);
        __m128i uB = _mm_unpacklo_epi8(b8, b8);
        __m128i o0 = _mm_or_si128(_mm_shuffle_epi8(tRG, maskRG0),
                                  _mm_shuffle_epi8(uB, maskB0));
        __m128i o1 = _mm_or_si128(_mm_shuffle_epi8(tRG, maskRG1),
                                  _mm_shuffle_epi8(uB, maskB1));
        _mm_storeu_si128((__m128i *)(out + (size_t)i * 3), o0);
        _mm_storel_epi64((__m128i *)(out + (size_t)i * 3 + 16), o1);
        if (yrow2) {
            __m128i y2bytes = _mm_loadl_epi64((const __m128i *)(yrow2 + i));
            __m128i y2_16 = _mm_unpacklo_epi8(y2bytes, zero);
            __m128i r2_16 = _mm_add_epi16(y2_16, dr8);
            __m128i g2_16 = _mm_sub_epi16(y2_16, dg8);
            __m128i b2_16 = _mm_add_epi16(y2_16, db8);
            __m128i r2_8 = _mm_packus_epi16(r2_16, r2_16);
            __m128i g2_8 = _mm_packus_epi16(g2_16, g2_16);
            __m128i b2_8 = _mm_packus_epi16(b2_16, b2_16);
            __m128i tRG2 = _mm_unpacklo_epi8(r2_8, g2_8);
            __m128i uB2 = _mm_unpacklo_epi8(b2_8, b2_8);
            __m128i p0 = _mm_or_si128(_mm_shuffle_epi8(tRG2, maskRG0),
                                      _mm_shuffle_epi8(uB2, maskB0));
            __m128i p1 = _mm_or_si128(_mm_shuffle_epi8(tRG2, maskRG1),
                                      _mm_shuffle_epi8(uB2, maskB1));
            _mm_storeu_si128((__m128i *)(out2 + (size_t)i * 3), p0);
            _mm_storel_epi64((__m128i *)(out2 + (size_t)i * 3 + 16), p1);
        }
    }
    /* scalar tail (odd width / last 0..7 columns): the original loops */
    for (; i + 1 < width; i += 2) {
        int U = urow[i >> 1] - 128;
        int V = vrow[i >> 1] - 128;
        int dR = (1402 * V + 512) >> 10;
        int dG = (344 * U + 714 * V + 512) >> 10;
        int dB = (1772 * U + 512) >> 10;
        for (int k = 0; k < 2; k++) {
            int Y = yrow[i + k];
            out[(i + k) * 3 + 0] = (uint8_t)av1_clip_pix8(Y + dR);
            out[(i + k) * 3 + 1] = (uint8_t)av1_clip_pix8(Y - dG);
            out[(i + k) * 3 + 2] = (uint8_t)av1_clip_pix8(Y + dB);
            if (yrow2) {
                int Y2 = yrow2[i + k];
                out2[(i + k) * 3 + 0] = (uint8_t)av1_clip_pix8(Y2 + dR);
                out2[(i + k) * 3 + 1] = (uint8_t)av1_clip_pix8(Y2 - dG);
                out2[(i + k) * 3 + 2] = (uint8_t)av1_clip_pix8(Y2 + dB);
            }
        }
    }
    for (; i < width; i++) {
        int Y = yrow[i];
        int U = urow[i >> 1] - 128;
        int V = vrow[i >> 1] - 128;
        out[i * 3 + 0] =
            (uint8_t)av1_clip_pix8(Y + ((1402 * V + 512) >> 10));
        out[i * 3 + 1] =
            (uint8_t)av1_clip_pix8(Y - ((344 * U + 714 * V + 512) >> 10));
        out[i * 3 + 2] =
            (uint8_t)av1_clip_pix8(Y + ((1772 * U + 512) >> 10));
        if (yrow2) {
            int Y2 = yrow2[i];
            out2[i * 3 + 0] =
                (uint8_t)av1_clip_pix8(Y2 + ((1402 * V + 512) >> 10));
            out2[i * 3 + 1] = (uint8_t)av1_clip_pix8(
                Y2 - ((344 * U + 714 * V + 512) >> 10));
            out2[i * 3 + 2] =
                (uint8_t)av1_clip_pix8(Y2 + ((1772 * U + 512) >> 10));
        }
    }
}

static void yuv420_to_rgb_ssse3(const uint8_t *y, const uint8_t *cb,
                                const uint8_t *cr, int y_stride,
                                int c_stride, int width, int height,
                                uint8_t *rgb) {
    int j = 0;
    for (; j + 1 < height; j += 2) {
        const uint8_t *yrow = y + (size_t)j * y_stride;
        yuv420_to_rgb_rowpair_ssse3(
            yrow, yrow + y_stride,
            cb + (size_t)(j >> 1) * c_stride, cr + (size_t)(j >> 1) * c_stride,
            width, rgb + (size_t)j * width * 3,
            rgb + (size_t)(j + 1) * width * 3);
    }
    for (; j < height; j++) {
        /* odd last row: same math solo (chroma identical, exact) */
        yuv420_to_rgb_rowpair_ssse3(
            y + (size_t)j * y_stride, NULL,
            cb + (size_t)(j >> 1) * c_stride, cr + (size_t)(j >> 1) * c_stride,
            width, rgb + (size_t)j * width * 3, NULL);
    }
}

/* AVX2 fast path: 16 luma pixels per iteration, rows in pairs.
 *
 * Bit-exactness vs the scalar loop (same argument as the SSSE3 twin,
 * extended):
 *  - the chroma deltas dR/dG/dB are the SAME integer expressions
 *    ((1402*V + 512) >> 10 etc.) computed per (U,V) pair; here they are
 *    evaluated with 32-bit vector integer arithmetic (mullo_epi32 /
 *    add_epi32 / srai_epi32), exact because the widest intermediate is
 *    344*127 + 714*127 + 512 = 134774 << 2^31;
 *  - deltas are packed to 16-bit exactly (|delta| <= 220 < 32768, no
 *    saturation) and duplicated to each pair's two luma lanes, exactly
 *    like the scalar k-loop;
 *  - rows processed in pairs share the chroma vectors (urow/vrow depend
 *    on j>>1, identical values);
 *  - Y +/- delta stays within int16, and packus_epi16 saturation is
 *    identical to clip_pix8 on that range;
 *  - the 48 output bytes of 16 pixels are assembled per 128-bit lane
 *    with the SAME pshufb permutation the SSSE3 twin uses for its 8
 *    pixels (pshufb on a ymm operates per 128-bit lane), so lane 0
 *    stores out bytes 0..15 + 16..23 and lane 1 stores bytes 24..39 +
 *    40..47 -- a pure byte permutation of the same values.
 * Tail pixels (width % 16) and odd rows fall back to the scalar loops
 * verbatim. */
static int yuvrgb_have_avx2(void) {
    static int cached = -1;
    if (cached < 0) {
        cached = __builtin_cpu_supports("avx2") ? 1 : 0;
        if (cached && getenv("BRAN_NO_AVX2RGB")) cached = 0;
    }
    return cached;
}

__attribute__((target("avx2")))
static void yuv420_to_rgb_rowpair_avx2(
        const uint8_t *yrow, const uint8_t *yrow2,
        const uint8_t *urow, const uint8_t *vrow, int width,
        uint8_t *out, uint8_t *out2) {
    /* per-lane (8-pixel) shuffle masks, identical to the SSSE3 twin's */
    const __m256i maskRG0 = _mm256_broadcastsi128_si256(_mm_setr_epi8(
        0, 1, -1, 2, 3, -1, 4, 5, -1, 6, 7, -1, 8, 9, -1, 10));
    const __m256i maskB0 = _mm256_broadcastsi128_si256(_mm_setr_epi8(
        -1, -1, 0, -1, -1, 2, -1, -1, 4, -1, -1, 6, -1, -1, 8, -1));
    const __m256i maskRG1 = _mm256_broadcastsi128_si256(_mm_setr_epi8(
        11, -1, 12, 13, -1, 14, 15, -1, -1, -1, -1, -1, -1, -1, -1, -1));
    const __m256i maskB1 = _mm256_broadcastsi128_si256(_mm_setr_epi8(
        -1, 10, -1, -1, 12, -1, -1, 14, -1, -1, -1, -1, -1, -1, -1, -1));
    const __m256i c128 = _mm256_set1_epi32(128);
    const __m256i c512 = _mm256_set1_epi32(512);
    const __m256i c1402 = _mm256_set1_epi32(1402);
    const __m256i c344 = _mm256_set1_epi32(344);
    const __m256i c714 = _mm256_set1_epi32(714);
    const __m256i c1772 = _mm256_set1_epi32(1772);

    int i = 0;
    for (; i + 16 <= width; i += 16) {
        /* 8 (U,V) pairs -> 8 exact 32-bit deltas */
        __m256i u32 = _mm256_cvtepu8_epi32(
            _mm_loadl_epi64((const __m128i *)(urow + (i >> 1))));
        __m256i v32 = _mm256_cvtepu8_epi32(
            _mm_loadl_epi64((const __m128i *)(vrow + (i >> 1))));
        u32 = _mm256_sub_epi32(u32, c128);
        v32 = _mm256_sub_epi32(v32, c128);
        __m256i dr32 = _mm256_srai_epi32(
            _mm256_add_epi32(_mm256_mullo_epi32(v32, c1402), c512), 10);
        __m256i dg32 = _mm256_srai_epi32(
            _mm256_add_epi32(_mm256_add_epi32(
                                 _mm256_mullo_epi32(u32, c344),
                                 _mm256_mullo_epi32(v32, c714)), c512), 10);
        __m256i db32 = _mm256_srai_epi32(
            _mm256_add_epi32(_mm256_mullo_epi32(u32, c1772), c512), 10);
        /* pack the 8 deltas per kind to 16-bit (exact, in-range),
         * then duplicate pair k to lanes 2k, 2k+1 */
        __m256i dr16 = _mm256_packs_epi32(dr32, dr32);
        __m256i dg16 = _mm256_packs_epi32(dg32, dg32);
        __m256i db16 = _mm256_packs_epi32(db32, db32);
        __m256i dr8 = _mm256_unpacklo_epi16(dr16, dr16);
        __m256i dg8 = _mm256_unpacklo_epi16(dg16, dg16);
        __m256i db8 = _mm256_unpacklo_epi16(db16, db16);

        __m256i y16 = _mm256_cvtepu8_epi16(
            _mm_loadu_si128((const __m128i *)(yrow + i)));
        __m256i r16 = _mm256_add_epi16(y16, dr8);
        __m256i g16 = _mm256_sub_epi16(y16, dg8);
        __m256i b16 = _mm256_add_epi16(y16, db8);
        __m256i r8 = _mm256_packus_epi16(r16, r16);
        __m256i g8 = _mm256_packus_epi16(g16, g16);
        __m256i b8 = _mm256_packus_epi16(b16, b16);
        __m256i tRG = _mm256_unpacklo_epi8(r8, g8);
        __m256i uB = _mm256_unpacklo_epi8(b8, b8);
        __m256i o0 = _mm256_or_si256(_mm256_shuffle_epi8(tRG, maskRG0),
                                      _mm256_shuffle_epi8(uB, maskB0));
        __m256i o1 = _mm256_or_si256(_mm256_shuffle_epi8(tRG, maskRG1),
                                      _mm256_shuffle_epi8(uB, maskB1));
        _mm_storeu_si128((__m128i *)(out + (size_t)i * 3),
                         _mm256_castsi256_si128(o0));
        _mm_storel_epi64((__m128i *)(out + (size_t)i * 3 + 16),
                         _mm256_castsi256_si128(o1));
        _mm_storeu_si128((__m128i *)(out + (size_t)i * 3 + 24),
                         _mm256_extracti128_si256(o0, 1));
        _mm_storel_epi64((__m128i *)(out + (size_t)i * 3 + 40),
                         _mm256_extracti128_si256(o1, 1));
        if (yrow2) {
            __m256i y2_16 = _mm256_cvtepu8_epi16(
                _mm_loadu_si128((const __m128i *)(yrow2 + i)));
            __m256i r2_16 = _mm256_add_epi16(y2_16, dr8);
            __m256i g2_16 = _mm256_sub_epi16(y2_16, dg8);
            __m256i b2_16 = _mm256_add_epi16(y2_16, db8);
            __m256i r2_8 = _mm256_packus_epi16(r2_16, r2_16);
            __m256i g2_8 = _mm256_packus_epi16(g2_16, g2_16);
            __m256i b2_8 = _mm256_packus_epi16(b2_16, b2_16);
            __m256i tRG2 = _mm256_unpacklo_epi8(r2_8, g2_8);
            __m256i uB2 = _mm256_unpacklo_epi8(b2_8, b2_8);
            __m256i p0 = _mm256_or_si256(
                _mm256_shuffle_epi8(tRG2, maskRG0),
                _mm256_shuffle_epi8(uB2, maskB0));
            __m256i p1 = _mm256_or_si256(
                _mm256_shuffle_epi8(tRG2, maskRG1),
                _mm256_shuffle_epi8(uB2, maskB1));
            _mm_storeu_si128((__m128i *)(out2 + (size_t)i * 3),
                             _mm256_castsi256_si128(p0));
            _mm_storel_epi64((__m128i *)(out2 + (size_t)i * 3 + 16),
                             _mm256_castsi256_si128(p1));
            _mm_storeu_si128((__m128i *)(out2 + (size_t)i * 3 + 24),
                             _mm256_extracti128_si256(p0, 1));
            _mm_storel_epi64((__m128i *)(out2 + (size_t)i * 3 + 40),
                             _mm256_extracti128_si256(p1, 1));
        }
    }
    /* scalar tail (odd width / last 0..15 columns): the original loops */
    for (; i + 1 < width; i += 2) {
        int U = urow[i >> 1] - 128;
        int V = vrow[i >> 1] - 128;
        int dR = (1402 * V + 512) >> 10;
        int dG = (344 * U + 714 * V + 512) >> 10;
        int dB = (1772 * U + 512) >> 10;
        for (int k = 0; k < 2; k++) {
            int Y = yrow[i + k];
            out[(i + k) * 3 + 0] = (uint8_t)av1_clip_pix8(Y + dR);
            out[(i + k) * 3 + 1] = (uint8_t)av1_clip_pix8(Y - dG);
            out[(i + k) * 3 + 2] = (uint8_t)av1_clip_pix8(Y + dB);
            if (yrow2) {
                int Y2 = yrow2[i + k];
                out2[(i + k) * 3 + 0] = (uint8_t)av1_clip_pix8(Y2 + dR);
                out2[(i + k) * 3 + 1] = (uint8_t)av1_clip_pix8(Y2 - dG);
                out2[(i + k) * 3 + 2] = (uint8_t)av1_clip_pix8(Y2 + dB);
            }
        }
    }
    for (; i < width; i++) {
        int Y = yrow[i];
        int U = urow[i >> 1] - 128;
        int V = vrow[i >> 1] - 128;
        out[i * 3 + 0] =
            (uint8_t)av1_clip_pix8(Y + ((1402 * V + 512) >> 10));
        out[i * 3 + 1] =
            (uint8_t)av1_clip_pix8(Y - ((344 * U + 714 * V + 512) >> 10));
        out[i * 3 + 2] =
            (uint8_t)av1_clip_pix8(Y + ((1772 * U + 512) >> 10));
        if (yrow2) {
            int Y2 = yrow2[i];
            out2[i * 3 + 0] =
                (uint8_t)av1_clip_pix8(Y2 + ((1402 * V + 512) >> 10));
            out2[i * 3 + 1] = (uint8_t)av1_clip_pix8(
                Y2 - ((344 * U + 714 * V + 512) >> 10));
            out2[i * 3 + 2] =
                (uint8_t)av1_clip_pix8(Y2 + ((1772 * U + 512) >> 10));
        }
    }
}

static void yuv420_to_rgb_avx2(const uint8_t *y, const uint8_t *cb,
                               const uint8_t *cr, int y_stride,
                               int c_stride, int width, int height,
                               uint8_t *rgb) {
    int j = 0;
    for (; j + 1 < height; j += 2) {
        const uint8_t *yrow = y + (size_t)j * y_stride;
        yuv420_to_rgb_rowpair_avx2(
            yrow, yrow + y_stride,
            cb + (size_t)(j >> 1) * c_stride, cr + (size_t)(j >> 1) * c_stride,
            width, rgb + (size_t)j * width * 3,
            rgb + (size_t)(j + 1) * width * 3);
    }
    for (; j < height; j++) {
        /* odd last row: same math solo (chroma identical, exact) */
        yuv420_to_rgb_rowpair_avx2(
            y + (size_t)j * y_stride, NULL,
            cb + (size_t)(j >> 1) * c_stride, cr + (size_t)(j >> 1) * c_stride,
            width, rgb + (size_t)j * width * 3, NULL);
    }
}

/* BGRA twin of the rowpair kernel. The delta math is the
 * RGB kernel verbatim (8 exact (U,V) pairs -> pair-duplicated 16-bit
 * deltas); only the output interleave differs: [B,G,R,255] per
 * pixel, one 32B store per 8 pixels (vs the RGB24 twin's four
 * pshufb-merged split stores -- the 4-byte pixel finally aligns).
 * Bit-exactness vs yuv420_to_bgra_c: same deltas, same packus
 * saturation range, pure byte permutation of the same values. */
__attribute__((target("avx2")))
static void yuv420_to_bgra_rowpair_avx2(
        const uint8_t *yrow, const uint8_t *yrow2,
        const uint8_t *urow, const uint8_t *vrow, int width,
        uint8_t *out, uint8_t *out2) {
    const __m256i c128 = _mm256_set1_epi32(128);
    const __m256i c512 = _mm256_set1_epi32(512);
    const __m256i c1402 = _mm256_set1_epi32(1402);
    const __m256i c344 = _mm256_set1_epi32(344);
    const __m256i c714 = _mm256_set1_epi32(714);
    const __m256i c1772 = _mm256_set1_epi32(1772);
    const __m256i c255 = _mm256_set1_epi8((char)0xFF);

    int i = 0;
    for (; i + 16 <= width; i += 16) {
        __m256i u32 = _mm256_cvtepu8_epi32(
            _mm_loadl_epi64((const __m128i *)(urow + (i >> 1))));
        __m256i v32 = _mm256_cvtepu8_epi32(
            _mm_loadl_epi64((const __m128i *)(vrow + (i >> 1))));
        u32 = _mm256_sub_epi32(u32, c128);
        v32 = _mm256_sub_epi32(v32, c128);
        __m256i dr32 = _mm256_srai_epi32(
            _mm256_add_epi32(_mm256_mullo_epi32(v32, c1402), c512), 10);
        __m256i dg32 = _mm256_srai_epi32(
            _mm256_add_epi32(_mm256_add_epi32(
                                 _mm256_mullo_epi32(u32, c344),
                                 _mm256_mullo_epi32(v32, c714)), c512), 10);
        __m256i db32 = _mm256_srai_epi32(
            _mm256_add_epi32(_mm256_mullo_epi32(u32, c1772), c512), 10);
        __m256i dr16 = _mm256_packs_epi32(dr32, dr32);
        __m256i dg16 = _mm256_packs_epi32(dg32, dg32);
        __m256i db16 = _mm256_packs_epi32(db32, db32);
        __m256i dr8 = _mm256_unpacklo_epi16(dr16, dr16);
        __m256i dg8 = _mm256_unpacklo_epi16(dg16, dg16);
        __m256i db8 = _mm256_unpacklo_epi16(db16, db16);

        __m256i y16 = _mm256_cvtepu8_epi16(
            _mm_loadu_si128((const __m128i *)(yrow + i)));
        __m256i r16 = _mm256_add_epi16(y16, dr8);
        __m256i g16 = _mm256_sub_epi16(y16, dg8);
        __m256i b16 = _mm256_add_epi16(y16, db8);
        __m256i r8 = _mm256_packus_epi16(r16, r16);
        __m256i g8 = _mm256_packus_epi16(g16, g16);
        __m256i b8 = _mm256_packus_epi16(b16, b16);
        /* r8/g8/b8 hold px0-15 one byte each (low lane px0-7, high
         * lane px8-15). Interleave to [B,G,R,255]: the 256-bit
         * unpacks do NOT cross lanes -- lo gives [px0-3|px8-11], hi
         * gives [px4-7|px12-15] -- so one permute2x128 per 8-px
         * half reassembles the order (the gate caught the
         * lane-blind first version at pix 4). */
        __m256i bg_lo = _mm256_unpacklo_epi8(b8, g8);
        __m256i ra_lo = _mm256_unpacklo_epi8(r8, c255);
        __m256i o_a = _mm256_unpacklo_epi16(bg_lo, ra_lo);
        __m256i o_b = _mm256_unpackhi_epi16(bg_lo, ra_lo);
        __m256i o_lo = _mm256_permute2x128_si256(o_a, o_b, 0x20);
        __m256i o_hi = _mm256_permute2x128_si256(o_a, o_b, 0x31);
        _mm256_storeu_si256((__m256i *)(out + (size_t)i * 4), o_lo);
        _mm256_storeu_si256((__m256i *)(out + (size_t)(i + 8) * 4), o_hi);
        if (yrow2) {
            __m256i y2_16 = _mm256_cvtepu8_epi16(
                _mm_loadu_si128((const __m128i *)(yrow2 + i)));
            __m256i r2_16 = _mm256_add_epi16(y2_16, dr8);
            __m256i g2_16 = _mm256_sub_epi16(y2_16, dg8);
            __m256i b2_16 = _mm256_add_epi16(y2_16, db8);
            __m256i r2_8 = _mm256_packus_epi16(r2_16, r2_16);
            __m256i g2_8 = _mm256_packus_epi16(g2_16, g2_16);
            __m256i b2_8 = _mm256_packus_epi16(b2_16, b2_16);
            __m256i bg2_lo = _mm256_unpacklo_epi8(b2_8, g2_8);
            __m256i ra2_lo = _mm256_unpacklo_epi8(r2_8, c255);
            __m256i p_a = _mm256_unpacklo_epi16(bg2_lo, ra2_lo);
            __m256i p_b = _mm256_unpackhi_epi16(bg2_lo, ra2_lo);
            __m256i p_lo = _mm256_permute2x128_si256(p_a, p_b, 0x20);
            __m256i p_hi = _mm256_permute2x128_si256(p_a, p_b, 0x31);
            _mm256_storeu_si256((__m256i *)(out2 + (size_t)i * 4), p_lo);
            _mm256_storeu_si256(
                (__m256i *)(out2 + (size_t)(i + 8) * 4), p_hi);
        }
    }
    /* scalar tails: pairs then the odd pixel (the reference loops) */
    for (; i + 1 < width; i += 2) {
        int U = urow[i >> 1] - 128;
        int V = vrow[i >> 1] - 128;
        int dR = (1402 * V + 512) >> 10;
        int dG = (344 * U + 714 * V + 512) >> 10;
        int dB = (1772 * U + 512) >> 10;
        for (int k = 0; k < 2; k++) {
            int Y = yrow[i + k];
            out[(i + k) * 4 + 0] = (uint8_t)av1_clip_pix8(Y + dB);
            out[(i + k) * 4 + 1] = (uint8_t)av1_clip_pix8(Y - dG);
            out[(i + k) * 4 + 2] = (uint8_t)av1_clip_pix8(Y + dR);
            out[(i + k) * 4 + 3] = 255;
            if (yrow2) {
                int Y2 = yrow2[i + k];
                out2[(i + k) * 4 + 0] = (uint8_t)av1_clip_pix8(Y2 + dB);
                out2[(i + k) * 4 + 1] = (uint8_t)av1_clip_pix8(Y2 - dG);
                out2[(i + k) * 4 + 2] = (uint8_t)av1_clip_pix8(Y2 + dR);
                out2[(i + k) * 4 + 3] = 255;
            }
        }
    }
    for (; i < width; i++) {
        int Y = yrow[i];
        int U = urow[i >> 1] - 128;
        int V = vrow[i >> 1] - 128;
        int R = Y + ((1402 * V + 512) >> 10);
        int G = Y - ((344 * U + 714 * V + 512) >> 10);
        int B = Y + ((1772 * U + 512) >> 10);
        out[i * 4 + 0] = (uint8_t)av1_clip_pix8(B);
        out[i * 4 + 1] = (uint8_t)av1_clip_pix8(G);
        out[i * 4 + 2] = (uint8_t)av1_clip_pix8(R);
        out[i * 4 + 3] = 255;
        if (yrow2) {
            int Y2 = yrow2[i];
            int R2 = Y2 + ((1402 * V + 512) >> 10);
            int G2 = Y2 - ((344 * U + 714 * V + 512) >> 10);
            int B2 = Y2 + ((1772 * U + 512) >> 10);
            out2[i * 4 + 0] = (uint8_t)av1_clip_pix8(B2);
            out2[i * 4 + 1] = (uint8_t)av1_clip_pix8(G2);
            out2[i * 4 + 2] = (uint8_t)av1_clip_pix8(R2);
            out2[i * 4 + 3] = 255;
        }
    }
}

__attribute__((target("avx2")))
static void yuv420_to_bgra_avx2(const uint8_t *y, const uint8_t *cb,
                                const uint8_t *cr, int y_stride,
                                int c_stride, int width, int height,
                                uint8_t *bgra) {
    int j = 0;
    for (; j + 1 < height; j += 2) {
        const uint8_t *yrow = y + (size_t)j * y_stride;
        yuv420_to_bgra_rowpair_avx2(
            yrow, yrow + y_stride,
            cb + (size_t)(j >> 1) * c_stride, cr + (size_t)(j >> 1) * c_stride,
            width, bgra + (size_t)j * width * 4,
            bgra + (size_t)(j + 1) * width * 4);
    }
    for (; j < height; j++) {
        yuv420_to_bgra_rowpair_avx2(
            y + (size_t)j * y_stride, NULL,
            cb + (size_t)(j >> 1) * c_stride, cr + (size_t)(j >> 1) * c_stride,
            width, bgra + (size_t)j * width * 4, NULL);
    }
}
/* ---- / AVX2 twins ----------------------------------------
 * Line building: the scalar vmix/hmix integer expressions evaluated
 * vectorially -- (3a+b+2)>>2 in epi16 is exact (max 3*255+255+2 = 1022
 * << 32767); the e/o interleave + packus is a pure permutation of the
 * scalar results. RGB stage: epi32 mullo/add/srai mirrors the scalar
 * exactly (max |term| 239*9539 + 128*17305 + 4096 < 2^26 << 2^31);
 * packs_epi32 -> packus_epi16 saturates [.., 600] to [0,255] ==
 * clip_pix8 on the post-shift range. csp != 0 && !nearest never
 * reaches these (dispatch contract); nearest uses the memcpy/copy
 * geometry and the vector RGB stage. */

/* ---- AVX-512 twins ---------------------------------------------
 * Same value discipline, 512 bits wide, same dispatch contract
 * (csp == 0 || nearest only; legacy never reaches these):
 *  - vertical mix: t = 3*cj + cn (or 4*cj nearest) in epi16 -- the
 *    SAME exact x4-scaled sums (max 3*255+255 = 1020), 32 chroma per
 *    step via one vpmovzxbw zmm,ymm per input row.
 *  - horizontal mix: out[2k]=3t[k]+t[k-1], out[2k+1]=3t[k]+t[k+1] --
 *    the same x16-scaled exact sums (max 3*1020+1020 = 4080), 32
 *    chroma -> 64 luma words per step; the e/o word interleave is
 *    vpermi2w reassembly of the same unpack pairs (pure permutation
 *    of the same sums, natural order restored).
 *  - RGB/BGRA stage: the same epi32 expressions (mullo/add/sub/srai,
 *    one final >>20 round), 16 pixels per pass; vpmovusdb does the
 *    [0,255] clamp in ONE op -- for the +-600 post-shift range it is
 *    value-identical to the ymm packs_epi32(->i16, no saturation in
 *    range)+packus_epi16(->[0,255]) chain (both clamp negatives to 0
 *    and >255 to 255). vpermb (VBMI) interleaves the planar R/G/B
 *    bytes into 3-byte (RGB) / 4-byte (BGRA) pixel order -- pure
 *    byte permutation of the same saturated bytes. Scalar tails are
 *    the scalar twin's own code (width % 16 pixels).
 * BRAN_NO_CC512=1 keeps the AVX2 twins (the A/B gate). */
__attribute__((aligned(64)))
static const unsigned short cc_h_lo_idx[32] = {
    0, 1, 2, 3, 4, 5, 6, 7,
    32, 33, 34, 35, 36, 37, 38, 39,
    8, 9, 10, 11, 12, 13, 14, 15,
    40, 41, 42, 43, 44, 45, 46, 47
};
__attribute__((aligned(64)))
static const unsigned short cc_h_hi_idx[32] = {
    16, 17, 18, 19, 20, 21, 22, 23,
    48, 49, 50, 51, 52, 53, 54, 55,
    24, 25, 26, 27, 28, 29, 30, 31,
    56, 57, 58, 59, 60, 61, 62, 63
};
/* vpermb indices over z = [R(16) | G(16) | B(16) | unused(16)] */
__attribute__((aligned(64)))
static const unsigned char cc_rgb_idx0[64] = {
    0, 16, 32, 1, 17, 33, 2, 18, 34, 3, 19, 35, 4, 20, 36, 5,
    0, 16, 32, 1, 17, 33, 2, 18, 34, 3, 19, 35, 4, 20, 36, 5,
    0, 16, 32, 1, 17, 33, 2, 18, 34, 3, 19, 35, 4, 20, 36, 5,
    0, 16, 32, 1, 17, 33, 2, 18, 34, 3, 19, 35, 4, 20, 36, 5
};
__attribute__((aligned(64)))
static const unsigned char cc_rgb_idx1[64] = {
    21, 37, 6, 22, 38, 7, 23, 39, 8, 24, 40, 9, 25, 41, 10, 26,
    21, 37, 6, 22, 38, 7, 23, 39, 8, 24, 40, 9, 25, 41, 10, 26,
    21, 37, 6, 22, 38, 7, 23, 39, 8, 24, 40, 9, 25, 41, 10, 26,
    21, 37, 6, 22, 38, 7, 23, 39, 8, 24, 40, 9, 25, 41, 10, 26
};
/* the v1.0.4 single-pass RGB24 table: 16 px = 48 bytes from z =
 * [R16|G16|B16|X16] in ONE vpermb; the store pair writes the low
 * 48 bytes (32B + 16B), the high 16 table lanes are never stored. */
__attribute__((aligned(64)))
static const unsigned char cc_rgb_idx48[64] = {
    0, 16, 32, 1, 17, 33, 2, 18, 34, 3, 19, 35, 4, 20, 36, 5,
    21, 37, 6, 22, 38, 7, 23, 39, 8, 24, 40, 9, 25, 41, 10, 26,
    42, 11, 27, 43, 12, 28, 44, 13, 29, 45, 14, 30, 46, 15, 31, 47,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
};
__attribute__((aligned(64)))
static const unsigned char cc_rgb_idx2[64] = {
    42, 11, 27, 43, 12, 28, 44, 13, 29, 45, 14, 30, 46, 15, 31, 47,
    42, 11, 27, 43, 12, 28, 44, 13, 29, 45, 14, 30, 46, 15, 31, 47,
    42, 11, 27, 43, 12, 28, 44, 13, 29, 45, 14, 30, 46, 15, 31, 47,
    42, 11, 27, 43, 12, 28, 44, 13, 29, 45, 14, 30, 46, 15, 31, 47
};
/* vpermb indices over z = [R(16) | G(16) | B(16) | FF(16)] */
__attribute__((aligned(64)))
static const unsigned char cc_bgra_idx0[64] = {
    32, 16, 0, 48, 33, 17, 1, 49, 34, 18, 2, 50, 35, 19, 3, 51,
    36, 20, 4, 52, 37, 21, 5, 53, 38, 22, 6, 54, 39, 23, 7, 55,
    32, 16, 0, 48, 33, 17, 1, 49, 34, 18, 2, 50, 35, 19, 3, 51,
    36, 20, 4, 52, 37, 21, 5, 53, 38, 22, 6, 54, 39, 23, 7, 55
};
/* the v1.0.4 single-pass table: 16 BGRA pixels from z = [R16|G16|
 * B16|FF16] in ONE vpermb + ONE 64B store (replaces the split
 * idx0/idx1 pair + two 32B stores; pure permutation, same bytes). */
__attribute__((aligned(64)))
static const unsigned char cc_bgra_idx64[64] = {
    32, 16, 0, 48, 33, 17, 1, 49, 34, 18, 2, 50, 35, 19, 3, 51,
    36, 20, 4, 52, 37, 21, 5, 53, 38, 22, 6, 54, 39, 23, 7, 55,
    40, 24, 8, 56, 41, 25, 9, 57, 42, 26, 10, 58, 43, 27, 11, 59,
    44, 28, 12, 60, 45, 29, 13, 61, 46, 30, 14, 62, 47, 31, 15, 63
};
__attribute__((aligned(64)))
static const unsigned char cc_bgra_idx1[64] = {
    40, 24, 8, 56, 41, 25, 9, 57, 42, 26, 10, 58, 43, 27, 11, 59,
    44, 28, 12, 60, 45, 29, 13, 61, 46, 30, 14, 62, 47, 31, 15, 63,
    40, 24, 8, 56, 41, 25, 9, 57, 42, 26, 10, 58, 43, 27, 11, 59,
    44, 28, 12, 60, 45, 29, 13, 61, 46, 30, 14, 62, 47, 31, 15, 63
};

static int yuvrgb_have_avx512(void) {
    static int cached = -1;
    if (cached < 0) {
        cached = (__builtin_cpu_supports("avx512f") &&
                  __builtin_cpu_supports("avx512bw") &&
                  __builtin_cpu_supports("avx512vbmi")) ? 1 : 0;
        if (cached && getenv("BRAN_NO_CC512")) cached = 0;
    }
    return cached;
}

typedef struct {
    __m512i yoff, ymul, rv, gu, gv, bu, rnd, c2048;
} cc_k512_t;

__attribute__((target("avx512f,avx512bw,avx512vbmi")))
static void cc_k512_init(cc_k512_t *k, const av1_cc_t *cc) {
    k->yoff = _mm512_set1_epi32(cc->y_off);
    k->ymul = _mm512_set1_epi32(cc->y_mul);
    k->rv = _mm512_set1_epi32(cc->r_v);
    k->gu = _mm512_set1_epi32(cc->g_u);
    k->gv = _mm512_set1_epi32(cc->g_v);
    k->bu = _mm512_set1_epi32(cc->b_u);
    k->rnd = _mm512_set1_epi32(1 << 19);
    k->c2048 = _mm512_set1_epi32(2048);   /* 128 x 16 */
}

__attribute__((target("avx512f,avx512bw,avx512vbmi")))
static void cc_lines_avx512(uint16_t *dst, uint16_t *tbuf,
                            const uint8_t *cj, const uint8_t *cn,
                            int cw, int width, int csp, int jodd,
                            int nearest) {
    (void)csp; (void)jodd;   /* dispatch contract: csp==0 or nearest */
    if (nearest) {
        int i = 0;
        for (; i + 32 <= cw; i += 32) {
            __m512i a = _mm512_cvtepu8_epi16(
                _mm256_loadu_si256((const __m256i *)(cj + i)));
            _mm512_storeu_si512((__m512i *)(tbuf + 1 + i),
                                _mm512_slli_epi16(a, 2));
        }
        for (; i < cw; i++) tbuf[1 + i] = (uint16_t)(4 * cj[i]);
    } else {
        /* csp == 0: t = 3*cj + cn (x4, exact) */
        int i = 0;
        for (; i + 32 <= cw; i += 32) {
            __m512i a = _mm512_cvtepu8_epi16(
                _mm256_loadu_si256((const __m256i *)(cj + i)));
            __m512i b = _mm512_cvtepu8_epi16(
                _mm256_loadu_si256((const __m256i *)(cn + i)));
            __m512i t = _mm512_add_epi16(
                _mm512_add_epi16(_mm512_add_epi16(a, a), a), b);
            _mm512_storeu_si512((__m512i *)(tbuf + 1 + i), t);
        }
        for (; i < cw; i++) tbuf[1 + i] = (uint16_t)(3 * cj[i] + cn[i]);
    }
    tbuf[0] = tbuf[1];
    tbuf[cw + 1] = tbuf[cw];
    /* horizontal: out[2k]=3t[k]+t[k-1], out[2k+1]=3t[k]+t[k+1] (x16) */
    if (nearest) {
        for (int x = 0; x < width; x++)
            dst[x] = (uint16_t)(4 * tbuf[1 + (x >> 1)]);
        return;
    }
    int k = 0;
    const __m512i ilo =
        _mm512_load_si512((const __m512i *)cc_h_lo_idx);
    const __m512i ihi =
        _mm512_load_si512((const __m512i *)cc_h_hi_idx);
    for (; k + 32 <= cw && 2 * k + 64 <= width; k += 32) {
        __m512i t = _mm512_loadu_si512((const __m512i *)(tbuf + 1 + k));
        __m512i tl = _mm512_loadu_si512((const __m512i *)(tbuf + k));
        __m512i tr = _mm512_loadu_si512((const __m512i *)(tbuf + 2 + k));
        __m512i t3 = _mm512_add_epi16(_mm512_add_epi16(t, t), t);
        __m512i e = _mm512_add_epi16(t3, tl);
        __m512i o = _mm512_add_epi16(t3, tr);
        __m512i lo = _mm512_unpacklo_epi16(e, o);
        __m512i hi = _mm512_unpackhi_epi16(e, o);
        _mm512_storeu_si512((__m512i *)(dst + 2 * k),
            _mm512_permutex2var_epi16(lo, ilo, hi));
        _mm512_storeu_si512((__m512i *)(dst + 2 * k + 32),
            _mm512_permutex2var_epi16(lo, ihi, hi));
    }
    for (int x = 2 * k; x < width; x++) {
        int i2 = x >> 1;
        int t = tbuf[1 + i2];
        int prev = (x & 1) ? tbuf[2 + i2] : tbuf[i2];
        dst[x] = (uint16_t)(3 * t + prev);
    }
}

__attribute__((target("avx512f,avx512bw,avx512vbmi")))
static void yuv420_to_rgb_cc_row_avx512(const uint8_t *yrow,
                                        const uint16_t *ul,
                                        const uint16_t *vl, int width,
                                        uint8_t *out, const av1_cc_t *cc,
                                        const cc_k512_t *k) {
    const __m512i i0 =
        _mm512_load_si512((const __m512i *)cc_rgb_idx0);
    const __m512i i1 =
        _mm512_load_si512((const __m512i *)cc_rgb_idx1);
    const __m512i i2 =
        _mm512_load_si512((const __m512i *)cc_rgb_idx2);
    const __m512i z0 = _mm512_setzero_si512();
    const __m512i z255 = _mm512_set1_epi32(255);
    int x = 0;
    for (; x + 16 <= width; x += 16) {
        __m512i Yi = _mm512_cvtepu8_epi32(
            _mm_loadu_si128((const __m128i *)(yrow + x)));
        __m512i Ui = _mm512_cvtepu16_epi32(
            _mm256_loadu_si256((const __m256i *)(ul + x)));
        __m512i Vi = _mm512_cvtepu16_epi32(
            _mm256_loadu_si256((const __m256i *)(vl + x)));
        Ui = _mm512_sub_epi32(Ui, k->c2048);
        Vi = _mm512_sub_epi32(Vi, k->c2048);
        __m512i Yt = _mm512_mullo_epi32(
            _mm512_sub_epi32(Yi, k->yoff), k->ymul);
        __m512i R = _mm512_srai_epi32(
            _mm512_add_epi32(_mm512_add_epi32(Yt,
                _mm512_mullo_epi32(Vi, k->rv)), k->rnd), 20);
        __m512i G = _mm512_srai_epi32(
            _mm512_sub_epi32(_mm512_sub_epi32(
                _mm512_add_epi32(Yt, k->rnd),
                _mm512_mullo_epi32(Ui, k->gu)),
                _mm512_mullo_epi32(Vi, k->gv)), 20);
        __m512i B = _mm512_srai_epi32(
            _mm512_add_epi32(_mm512_add_epi32(Yt,
                _mm512_mullo_epi32(Ui, k->bu)), k->rnd), 20);
        __m512i z = _mm512_inserti32x4(
            _mm512_inserti32x4(
                _mm512_castsi128_si512(_mm512_cvtepi32_epi8(_mm512_min_epi32(_mm512_max_epi32(R, z0), z255))),
                _mm512_cvtepi32_epi8(_mm512_min_epi32(_mm512_max_epi32(G, z0), z255)), 1),
            _mm512_cvtepi32_epi8(_mm512_min_epi32(_mm512_max_epi32(B, z0), z255)), 2);
        _mm_storeu_si128((__m128i *)(out + (size_t)x * 3),
            _mm512_castsi512_si128(_mm512_permutexvar_epi8(i0, z)));
        _mm_storeu_si128((__m128i *)(out + (size_t)x * 3 + 16),
            _mm512_castsi512_si128(_mm512_permutexvar_epi8(i1, z)));
        _mm_storeu_si128((__m128i *)(out + (size_t)x * 3 + 32),
            _mm512_castsi512_si128(_mm512_permutexvar_epi8(i2, z)));
    }
    for (; x < width; x++) {
        int Yt = (yrow[x] - cc->y_off) * cc->y_mul;
        int U = ul[x] - 2048;
        int V = vl[x] - 2048;
        out[x * 3 + 0] = (uint8_t)av1_clip_pix8(
            (Yt + V * cc->r_v + CC_RND) >> 20);
        out[x * 3 + 1] = (uint8_t)av1_clip_pix8(
            (Yt + CC_RND - U * cc->g_u - V * cc->g_v) >> 20);
        out[x * 3 + 2] = (uint8_t)av1_clip_pix8(
            (Yt + U * cc->b_u + CC_RND) >> 20);
    }
}

__attribute__((target("avx512f,avx512bw,avx512vbmi")))
static void yuv420_to_bgra_cc_row_avx512(const uint8_t *yrow,
                                         const uint16_t *ul,
                                         const uint16_t *vl, int width,
                                         uint8_t *out, const av1_cc_t *cc,
                                         const cc_k512_t *k) {
    const __m512i i0 =
        _mm512_load_si512((const __m512i *)cc_bgra_idx0);
    const __m512i i1 =
        _mm512_load_si512((const __m512i *)cc_bgra_idx1);
    const __m128i ff = _mm_set1_epi32(-1);
    const __m512i z0 = _mm512_setzero_si512();
    const __m512i z255 = _mm512_set1_epi32(255);
    int x = 0;
    for (; x + 16 <= width; x += 16) {
        __m512i Yi = _mm512_cvtepu8_epi32(
            _mm_loadu_si128((const __m128i *)(yrow + x)));
        __m512i Ui = _mm512_cvtepu16_epi32(
            _mm256_loadu_si256((const __m256i *)(ul + x)));
        __m512i Vi = _mm512_cvtepu16_epi32(
            _mm256_loadu_si256((const __m256i *)(vl + x)));
        Ui = _mm512_sub_epi32(Ui, k->c2048);
        Vi = _mm512_sub_epi32(Vi, k->c2048);
        __m512i Yt = _mm512_mullo_epi32(
            _mm512_sub_epi32(Yi, k->yoff), k->ymul);
        __m512i R = _mm512_srai_epi32(
            _mm512_add_epi32(_mm512_add_epi32(Yt,
                _mm512_mullo_epi32(Vi, k->rv)), k->rnd), 20);
        __m512i G = _mm512_srai_epi32(
            _mm512_sub_epi32(_mm512_sub_epi32(
                _mm512_add_epi32(Yt, k->rnd),
                _mm512_mullo_epi32(Ui, k->gu)),
                _mm512_mullo_epi32(Vi, k->gv)), 20);
        __m512i B = _mm512_srai_epi32(
            _mm512_add_epi32(_mm512_add_epi32(Yt,
                _mm512_mullo_epi32(Ui, k->bu)), k->rnd), 20);
        __m512i z = _mm512_inserti32x4(
            _mm512_inserti32x4(
                _mm512_inserti32x4(
                    _mm512_castsi128_si512(_mm512_cvtepi32_epi8(_mm512_min_epi32(_mm512_max_epi32(R, z0), z255))),
                    _mm512_cvtepi32_epi8(_mm512_min_epi32(_mm512_max_epi32(G, z0), z255)), 1),
                _mm512_cvtepi32_epi8(_mm512_min_epi32(_mm512_max_epi32(B, z0), z255)), 2), ff, 3);
        __m512i d0 = _mm512_permutexvar_epi8(i0, z);
        __m512i d1 = _mm512_permutexvar_epi8(i1, z);
        _mm256_storeu_si256((__m256i *)(out + (size_t)x * 4),
                            _mm512_castsi512_si256(d0));
        _mm256_storeu_si256((__m256i *)(out + (size_t)x * 4 + 32),
                             _mm512_extracti64x4_epi64(d1, 1));
    }
    for (; x < width; x++) {
        int Yt = (yrow[x] - cc->y_off) * cc->y_mul;
        int U = ul[x] - 2048;
        int V = vl[x] - 2048;
        out[x * 4 + 0] = (uint8_t)av1_clip_pix8(
            (Yt + U * cc->b_u + CC_RND) >> 20);
        out[x * 4 + 1] = (uint8_t)av1_clip_pix8(
            (Yt + CC_RND - U * cc->g_u - V * cc->g_v) >> 20);
        out[x * 4 + 2] = (uint8_t)av1_clip_pix8(
            (Yt + V * cc->r_v + CC_RND) >> 20);
        out[x * 4 + 3] = 255;
    }
}

__attribute__((target("avx512f,avx512bw,avx512vbmi")))
static void yuv420_to_rgb_cc_avx512(const uint8_t *y, const uint8_t *cb,
                                    const uint8_t *cr, int y_stride,
                                    int c_stride, int width, int height,
                                    uint8_t *rgb, const av1_cc_t *cc) {
    if (!rgb) return;
    av1_cc_scratch sc;
    if (!cc_scratch_init(&sc, width)) {
        yuv420_to_rgb_cc_c(y, cb, cr, y_stride, c_stride, width, height,
                           rgb, cc);
        return;
    }
    cc_k512_t k;
    cc_k512_init(&k, cc);
    int cw = (width + 1) >> 1, crows = (height + 1) >> 1;
    for (int j = 0; j < height; j++) {
        int cj = j >> 1, jodd = j & 1;
        const uint8_t *un = cc_neighbor_row(cb, c_stride, cj, crows, jodd);
        const uint8_t *vn = cc_neighbor_row(cr, c_stride, cj, crows, jodd);
        cc_lines_avx512(sc.ul, sc.tu, cb + (size_t)cj * c_stride, un, cw,
                        width, cc->csp, jodd, cc->nearest);
        cc_lines_avx512(sc.vl, sc.tv, cr + (size_t)cj * c_stride, vn, cw,
                        width, cc->csp, jodd, cc->nearest);
        yuv420_to_rgb_cc_row_avx512(y + (size_t)j * y_stride, sc.ul, sc.vl,
                                    width, rgb + (size_t)j * width * 3, cc,
                                    &k);
    }
    cc_scratch_free(&sc);
}

__attribute__((target("avx512f,avx512bw,avx512vbmi")))
static void yuv420_to_bgra_cc_avx512(const uint8_t *y, const uint8_t *cb,
                                     const uint8_t *cr, int y_stride,
                                     int c_stride, int width, int height,
                                     uint8_t *bgra, const av1_cc_t *cc) {
    if (!bgra) return;
    av1_cc_scratch sc;
    if (!cc_scratch_init(&sc, width)) {
        yuv420_to_bgra_cc_c(y, cb, cr, y_stride, c_stride, width, height,
                            bgra, cc);
        return;
    }
    cc_k512_t k;
    cc_k512_init(&k, cc);
    int cw = (width + 1) >> 1, crows = (height + 1) >> 1;
    for (int j = 0; j < height; j++) {
        int cj = j >> 1, jodd = j & 1;
        const uint8_t *un = cc_neighbor_row(cb, c_stride, cj, crows, jodd);
        const uint8_t *vn = cc_neighbor_row(cr, c_stride, cj, crows, jodd);
        cc_lines_avx512(sc.ul, sc.tu, cb + (size_t)cj * c_stride, un, cw,
                        width, cc->csp, jodd, cc->nearest);
        cc_lines_avx512(sc.vl, sc.tv, cr + (size_t)cj * c_stride, vn, cw,
                        width, cc->csp, jodd, cc->nearest);
        yuv420_to_bgra_cc_row_avx512(y + (size_t)j * y_stride, sc.ul, sc.vl,
                                     width, bgra + (size_t)j * width * 4,
                                     cc, &k);
    }
    cc_scratch_free(&sc);
}

/* ---- the v1.0.4 fused converters --------------------------------
 * The documented #1 AV1 lever (the v1.0.2 i3-class profile: the
 * cc_lines scratch round-trip class is 6.8-7.9% of the sync
 * window).  MEASURED SHAPE (this round's isolated A/B, 4K frames,
 * scripts/cc_fuse_bench.c): a full fusion that recomputes the
 * vertical mix from shifted chroma loads was SLOWER (avx2 +10%:
 * the recompute's deeper dependency chains cost more than the
 * round-trip they removed -- tbuf/ul/vl are L1-resident at these
 * sizes, not bandwidth-bound).  What DOES win: keep the small
 * padded tbuf (the vmix landing zone, cw+2 words, L1-hot, shallow
 * independent t/tl/tr load chains) and fuse the HORIZONTAL mix
 * into the row converter -- the full-width ul/vl lines (the
 * biggest scratch, 2*width words per row per plane) and the row
 * stage's per-chunk reload of them are GONE.  Every mixed word the
 * row stage consumes now comes from a register produced by the
 * same t3+tl / t3+tr adds the old hmix did, and the interleave is
 * one vpermi2w per 32 output words (permutex2var with the d0/d1
 * index tables) instead of unpack+permutex2var pairs.
 *
 * VALUE DISCIPLINE (bit-exact by construction; the C twin above is
 * the differential, BRAN_NO_CCFUSE=1 the old-kernel A/B): the
 * tbuf is built by the SAME vmix expressions (3*cj+cn x4 csp-0 /
 * 4*cj nearest, with the tbuf[0]/tbuf[cw+1] edge duplicates), the
 * e/o words are the SAME 3*T[i]+T[i-1] / 3*T[i]+T[i+1] epi16 sums
 * (max 4080) the old hmix computed from the same tbuf bytes, and
 * the RGB/BGRA algebra is the row kernels' verbatim epi32
 * expressions fed through register extracts.  The scalar tail is
 * the old tail verbatim (tbuf-based).  Dispatch contract
 * unchanged: csp==0 || nearest only, legacy never reaches these,
 * width >= 64. */

/* d0/d1: result[2j] = e[j], result[2j+1] = o[j] (32 chroma words
 * -> 64 luma words in natural pixel order). */
__attribute__((aligned(64)))
static const unsigned short cc_d0_idx[32] = {
    0, 32, 1, 33, 2, 34, 3, 35, 4, 36, 5, 37, 6, 38, 7, 39,
    8, 40, 9, 41, 10, 42, 11, 43, 12, 44, 13, 45, 14, 46, 15, 47
};
__attribute__((aligned(64)))
static const unsigned short cc_d1_idx[32] = {
    16, 48, 17, 49, 18, 50, 19, 51, 20, 52, 21, 53, 22, 54, 23, 55,
    24, 56, 25, 57, 26, 58, 27, 59, 28, 60, 29, 61, 30, 62, 31, 63
};

/* one padded tbuf row -> the 64 upsampled words of one plane
 * (d0 = luma px [2k, 2k+32), d1 = [2k+32, 2k+64)).  tbuf[0] and
 * tbuf[cw+1] carry the edge duplicates, so NO block needs a
 * special case: t/tl/tr are plain in-scratch loads. */
__attribute__((target("avx512f,avx512bw,avx512vbmi"),
               always_inline))
static inline void cc_fused_tblock_512(const uint16_t *tbuf,
                                       int k, int nearest,
                                       const __m512i *d0i,
                                       const __m512i *d1i,
                                       __m512i *d0, __m512i *d1) {
    const __m512i t = _mm512_loadu_si512((const __m512i *)(tbuf + 1 + k));
    __m512i e, o;
    if (nearest) {
        /* 4*T[i] for both pixels of the pair (the geometry's
         * plain-sample rule) */
        e = o = _mm512_slli_epi16(t, 2);
    } else {
        const __m512i tl = _mm512_loadu_si512((const __m512i *)(tbuf + k));
        const __m512i tr = _mm512_loadu_si512((const __m512i *)(tbuf + 2 + k));
        __m512i t3 = _mm512_add_epi16(_mm512_add_epi16(t, t), t);
        e = _mm512_add_epi16(t3, tl);
        o = _mm512_add_epi16(t3, tr);
    }
    *d0 = _mm512_permutex2var_epi16(e, *d0i, o);
    *d1 = _mm512_permutex2var_epi16(e, *d1i, o);
}

/* the vmix half of the old cc_lines (verbatim value expressions):
 * tbuf[1+i] = 3*cj[i] + cn[i] (csp 0, x4 exact) or 4*cj[i]
 * (nearest), plus the two edge duplicates.  32 chroma per step. */
__attribute__((target("avx512f,avx512bw,avx512vbmi"),
               always_inline))
static inline void cc_fused_vmix_512(uint16_t *tbuf,
                                     const uint8_t *cj,
                                     const uint8_t *cn, int cw,
                                     int nearest) {
    int i = 0;
    if (nearest) {
        for (; i + 32 <= cw; i += 32) {
            __m512i a = _mm512_cvtepu8_epi16(
                _mm256_loadu_si256((const __m256i *)(cj + i)));
            _mm512_storeu_si512((__m512i *)(tbuf + 1 + i),
                                _mm512_slli_epi16(a, 2));
        }
        for (; i < cw; i++) tbuf[1 + i] = (uint16_t)(4 * cj[i]);
    } else {
        for (; i + 32 <= cw; i += 32) {
            __m512i a = _mm512_cvtepu8_epi16(
                _mm256_loadu_si256((const __m256i *)(cj + i)));
            __m512i b = _mm512_cvtepu8_epi16(
                _mm256_loadu_si256((const __m256i *)(cn + i)));
            __m512i t = _mm512_add_epi16(
                _mm512_add_epi16(_mm512_add_epi16(a, a), a), b);
            _mm512_storeu_si512((__m512i *)(tbuf + 1 + i), t);
        }
        for (; i < cw; i++) tbuf[1 + i] = (uint16_t)(3 * cj[i] + cn[i]);
    }
    tbuf[0] = tbuf[1];
    tbuf[cw + 1] = tbuf[cw];
}

/* the 16-px RGB stage: yuv420_to_rgb_cc_row_avx512's body verbatim,
 * the ul/vl loads replaced by the in-register ymm halves. */
__attribute__((target("avx512f,avx512bw,avx512vbmi"),
               always_inline))
static inline void cc_fused_rgb16_512(const uint8_t *yrow, int x,
                                      __m256i uw, __m256i vw,
                                      uint8_t *out, const av1_cc_t *cc,
                                      const cc_k512_t *k,
                                      const __m512i *pi0,
                                      const __m512i *pi1,
                                      const __m512i *pi2) {
    __m512i Yi = _mm512_cvtepu8_epi32(
        _mm_loadu_si128((const __m128i *)(yrow + x)));
    __m512i Ui = _mm512_cvtepu16_epi32(uw);
    __m512i Vi = _mm512_cvtepu16_epi32(vw);
    Ui = _mm512_sub_epi32(Ui, k->c2048);
    Vi = _mm512_sub_epi32(Vi, k->c2048);
    __m512i Yt = _mm512_mullo_epi32(
        _mm512_sub_epi32(Yi, k->yoff), k->ymul);
    __m512i R = _mm512_srai_epi32(
        _mm512_add_epi32(_mm512_add_epi32(Yt,
            _mm512_mullo_epi32(Vi, k->rv)), k->rnd), 20);
    __m512i G = _mm512_srai_epi32(
        _mm512_sub_epi32(_mm512_sub_epi32(
            _mm512_add_epi32(Yt, k->rnd),
            _mm512_mullo_epi32(Ui, k->gu)),
            _mm512_mullo_epi32(Vi, k->gv)), 20);
    __m512i B = _mm512_srai_epi32(
        _mm512_add_epi32(_mm512_add_epi32(Yt,
            _mm512_mullo_epi32(Ui, k->bu)), k->rnd), 20);
    const __m512i z0 = _mm512_setzero_si512();
    const __m512i z255 = _mm512_set1_epi32(255);
    __m512i z = _mm512_inserti32x4(
        _mm512_inserti32x4(
            _mm512_castsi128_si512(_mm512_cvtepi32_epi8(_mm512_min_epi32(_mm512_max_epi32(R, z0), z255))),
            _mm512_cvtepi32_epi8(_mm512_min_epi32(_mm512_max_epi32(G, z0), z255)), 1),
        _mm512_cvtepi32_epi8(_mm512_min_epi32(_mm512_max_epi32(B, z0), z255)), 2);
    __m512i d = _mm512_permutexvar_epi8(*pi2, z);
    _mm256_storeu_si256((__m256i *)(out + (size_t)x * 3),
                        _mm512_castsi512_si256(d));
    _mm_storeu_si128((__m128i *)(out + (size_t)x * 3 + 32),
                     _mm512_extracti32x4_epi32(d, 2));
    (void)cc; (void)pi0; (void)pi1;
}

/* the 16-px BGRA stage (same discipline; pi2 unused -- the bgra
 * tables fit two vpermb passes). */
__attribute__((target("avx512f,avx512bw,avx512vbmi"),
               always_inline))
static inline void cc_fused_bgra16_512(const uint8_t *yrow, int x,
                                       __m256i uw, __m256i vw,
                                       uint8_t *out, const av1_cc_t *cc,
                                       const cc_k512_t *k,
                                       const __m512i *pi0,
                                       const __m512i *pi1,
                                       const __m512i *pi2) {
    __m512i Yi = _mm512_cvtepu8_epi32(
        _mm_loadu_si128((const __m128i *)(yrow + x)));
    __m512i Ui = _mm512_cvtepu16_epi32(uw);
    __m512i Vi = _mm512_cvtepu16_epi32(vw);
    Ui = _mm512_sub_epi32(Ui, k->c2048);
    Vi = _mm512_sub_epi32(Vi, k->c2048);
    __m512i Yt = _mm512_mullo_epi32(
        _mm512_sub_epi32(Yi, k->yoff), k->ymul);
    __m512i R = _mm512_srai_epi32(
        _mm512_add_epi32(_mm512_add_epi32(Yt,
            _mm512_mullo_epi32(Vi, k->rv)), k->rnd), 20);
    __m512i G = _mm512_srai_epi32(
        _mm512_sub_epi32(_mm512_sub_epi32(
            _mm512_add_epi32(Yt, k->rnd),
            _mm512_mullo_epi32(Ui, k->gu)),
            _mm512_mullo_epi32(Vi, k->gv)), 20);
    __m512i B = _mm512_srai_epi32(
        _mm512_add_epi32(_mm512_add_epi32(Yt,
            _mm512_mullo_epi32(Ui, k->bu)), k->rnd), 20);
    const __m512i z0 = _mm512_setzero_si512();
    const __m512i z255 = _mm512_set1_epi32(255);
    const __m128i ff = _mm_set1_epi32(-1);
    __m512i z = _mm512_inserti32x4(
        _mm512_inserti32x4(
            _mm512_inserti32x4(
                _mm512_castsi128_si512(_mm512_cvtepi32_epi8(_mm512_min_epi32(_mm512_max_epi32(R, z0), z255))),
                _mm512_cvtepi32_epi8(_mm512_min_epi32(_mm512_max_epi32(G, z0), z255)), 1),
            _mm512_cvtepi32_epi8(_mm512_min_epi32(_mm512_max_epi32(B, z0), z255)), 2), ff, 3);
    _mm512_storeu_si512((__m512i *)(out + (size_t)x * 4),
        _mm512_permutexvar_epi8(*pi2, z));
    (void)cc; (void)pi0; (void)pi1;
}

/* the shared fused row driver body (rgb | bgra via the stage
 * helper, 3 | 4 bytes per px): vmix into the padded tbuf, then the
 * horizontal mix + RGB stage in one pass -- emits whole 16-px
 * chunks while they fit, hands the remainder to the exact scalar
 * tail (the old tail, verbatim, tbuf-based). */
#define CC_FUSED_512_BODY(STAGE_, FALLBACK_, OUT_, PIX_)                   \
    av1_cc_scratch sc;                                                     \
    if (!cc_scratch_init(&sc, width)) {                                    \
        FALLBACK_(y, cb, cr, y_stride, c_stride, width, height,            \
                  OUT_, cc);                                               \
        return;                                                            \
    }                                                                      \
    int cw = (width + 1) >> 1, crows = (height + 1) >> 1;                  \
    cc_k512_t k;                                                           \
    cc_k512_init(&k, cc);                                                  \
    const __m512i d0i = _mm512_load_si512((const __m512i *)cc_d0_idx);     \
    const __m512i d1i = _mm512_load_si512((const __m512i *)cc_d1_idx);     \
    for (int j = 0; j < height; j++) {                                     \
        int cj = j >> 1, jodd = j & 1;                                     \
        const uint8_t *un = cc_neighbor_row(cb, c_stride, cj, crows, jodd);\
        const uint8_t *vn = cc_neighbor_row(cr, c_stride, cj, crows, jodd);\
        cc_fused_vmix_512(sc.tu, cb + (size_t)cj * c_stride, un, cw,       \
                          cc->nearest);                                    \
        cc_fused_vmix_512(sc.tv, cr + (size_t)cj * c_stride, vn, cw,       \
                          cc->nearest);                                    \
        const uint8_t *yrow = y + (size_t)j * y_stride;                    \
        uint8_t *out = OUT_ + (size_t)j * width * (PIX_);                  \
        int xe = 0;   /* first unemitted px */                             \
        for (int kb = 0; kb + 32 <= cw; kb += 32) {                        \
            __m512i ud0, ud1, vd0, vd1;                                    \
            cc_fused_tblock_512(sc.tu, kb, cc->nearest, &d0i, &d1i,        \
                                &ud0, &ud1);                               \
            cc_fused_tblock_512(sc.tv, kb, cc->nearest, &d0i, &d1i,        \
                                &vd0, &vd1);                               \
            /* 4 x 16-px chunks; stop at the row edge -- the scalar
             * tail finishes this block's remaining words */               \
            if (xe + 16 <= width) {                                        \
                STAGE_(yrow, xe, _mm512_castsi512_si256(ud0),              \
                      _mm512_castsi512_si256(vd0), out, cc, &k,            \
                      &i0, &i1, &i2);                                      \
                xe += 16;                                                  \
            }                                                              \
            if (xe + 16 <= width) {                                        \
                STAGE_(yrow, xe, _mm512_extracti64x4_epi64(ud0, 1),        \
                      _mm512_extracti64x4_epi64(vd0, 1), out, cc, &k,      \
                      &i0, &i1, &i2);                                      \
                xe += 16;                                                  \
            }                                                              \
            if (xe + 16 <= width) {                                        \
                STAGE_(yrow, xe, _mm512_castsi512_si256(ud1),              \
                      _mm512_castsi512_si256(vd1), out, cc, &k,            \
                      &i0, &i1, &i2);                                      \
                xe += 16;                                                  \
            }                                                              \
            if (xe + 16 <= width) {                                        \
                STAGE_(yrow, xe, _mm512_extracti64x4_epi64(ud1, 1),        \
                      _mm512_extracti64x4_epi64(vd1, 1), out, cc, &k,      \
                      &i0, &i1, &i2);                                      \
                xe += 16;                                                  \
            }                                                              \
        }                                                                  \
        for (; xe < width; xe++) {   /* the old tail, verbatim */          \
            int i2 = xe >> 1;                                              \
            int tu = sc.tu[1 + i2];                                        \
            int tv = sc.tv[1 + i2];                                        \
            int uw, vw;                                                    \
            if (cc->nearest) {                                             \
                uw = 4 * tu; vw = 4 * tv;                                  \
            } else {                                                       \
                int pu = (xe & 1) ? sc.tu[2 + i2] : sc.tu[i2];             \
                int pv = (xe & 1) ? sc.tv[2 + i2] : sc.tv[i2];             \
                uw = 3 * tu + pu; vw = 3 * tv + pv;                        \
            }                                                              \
            int Yt = (yrow[xe] - cc->y_off) * cc->y_mul;                   \
            int U = uw - 2048, V = vw - 2048;                              \
            int R = (Yt + V * cc->r_v + CC_RND) >> 20;                     \
            int G = (Yt + CC_RND - U * cc->g_u - V * cc->g_v) >> 20;      \
            int B = (Yt + U * cc->b_u + CC_RND) >> 20;                     \
            out[xe * (PIX_) + 0] =                                         \
                (uint8_t)av1_clip_pix8((PIX_) == 3 ? R : B);               \
            out[xe * (PIX_) + 1] = (uint8_t)av1_clip_pix8(G);              \
            out[xe * (PIX_) + 2] =                                         \
                (uint8_t)av1_clip_pix8((PIX_) == 3 ? B : R);               \
            if ((PIX_) == 4) out[xe * 4 + 3] = 255;                        \
        }                                                                  \
    }                                                                      \
    cc_scratch_free(&sc);

__attribute__((target("avx512f,avx512bw,avx512vbmi")))
static void yuv420_to_rgb_cc_fused_avx512(const uint8_t *y,
                                          const uint8_t *cb,
                                          const uint8_t *cr,
                                          int y_stride, int c_stride,
                                          int width, int height,
                                          uint8_t *rgb,
                                          const av1_cc_t *cc) {
    if (!rgb) return;
    const __m512i i0 =
        _mm512_load_si512((const __m512i *)cc_rgb_idx0);
    const __m512i i1 =
        _mm512_load_si512((const __m512i *)cc_rgb_idx1);
    const __m512i i2 =
        _mm512_load_si512((const __m512i *)cc_rgb_idx48);
    CC_FUSED_512_BODY(cc_fused_rgb16_512, yuv420_to_rgb_cc_c, rgb, 3);
}

__attribute__((target("avx512f,avx512bw,avx512vbmi")))
static void yuv420_to_bgra_cc_fused_avx512(const uint8_t *y,
                                           const uint8_t *cb,
                                           const uint8_t *cr,
                                           int y_stride, int c_stride,
                                           int width, int height,
                                           uint8_t *bgra,
                                           const av1_cc_t *cc) {
    if (!bgra) return;
    const __m512i i0 =
        _mm512_load_si512((const __m512i *)cc_bgra_idx0);
    const __m512i i1 =
        _mm512_load_si512((const __m512i *)cc_bgra_idx1);
    const __m512i i2 =
        _mm512_load_si512((const __m512i *)cc_bgra_idx64);
    CC_FUSED_512_BODY(cc_fused_bgra16_512, yuv420_to_bgra_cc_c, bgra, 4);
}

typedef struct {
    __m256i yoff, ymul, rv, gu, gv, bu, rnd, c2048;
} cc_k_t;

__attribute__((target("avx2")))
static void cc_k_init(cc_k_t *k, const av1_cc_t *cc) {
    k->yoff = _mm256_set1_epi32(cc->y_off);
    k->ymul = _mm256_set1_epi32(cc->y_mul);
    k->rv = _mm256_set1_epi32(cc->r_v);
    k->gu = _mm256_set1_epi32(cc->g_u);
    k->gv = _mm256_set1_epi32(cc->g_v);
    k->bu = _mm256_set1_epi32(cc->b_u);
    k->rnd = _mm256_set1_epi32(1 << 19);
    k->c2048 = _mm256_set1_epi32(2048);   /* 128 x 16 */
}

/* one chroma plane -> one padded vertical row + full-width line.
 * x4/x16 EXACT integer sums in epi16 (max 3*255+255 = 1020 and
 * 3*1020+1020 = 4080, both << 32767) -- no rounding anywhere in the
 * mix; the words are stored straight out (no packus). */
__attribute__((target("avx2")))
static void cc_lines_avx2(uint16_t *dst, uint16_t *tbuf,
                          const uint8_t *cj, const uint8_t *cn,
                          int cw, int width, int csp, int jodd,
                          int nearest) {
    if (nearest) {
        for (int i = 0; i < cw; i++) tbuf[1 + i] = (uint16_t)(4 * cj[i]);
    } else {
        /* csp == 0 (dispatch contract): t = 3*cj + cn (x4, exact).
         * 16 bytes per step via two SSE halves (unpack to epi16). */
        int i = 0;
        const __m128i zero128 = _mm_setzero_si128();
        for (; i + 16 <= cw; i += 16) {
            __m128i a8 = _mm_loadu_si128((const __m128i *)(cj + i));
            __m128i b8 = _mm_loadu_si128((const __m128i *)(cn + i));
            __m128i alo = _mm_unpacklo_epi8(a8, zero128);
            __m128i ahi = _mm_unpackhi_epi8(a8, zero128);
            __m128i blo = _mm_unpacklo_epi8(b8, zero128);
            __m128i bhi = _mm_unpackhi_epi8(b8, zero128);
            __m128i tlo = _mm_add_epi16(_mm_add_epi16(
                _mm_add_epi16(alo, alo), alo), blo);
            __m128i thi = _mm_add_epi16(_mm_add_epi16(
                _mm_add_epi16(ahi, ahi), ahi), bhi);
            _mm_storeu_si128((__m128i *)(tbuf + 1 + i), tlo);
            _mm_storeu_si128((__m128i *)(tbuf + 1 + i + 8), thi);
        }
        for (; i < cw; i++)
            tbuf[1 + i] = (uint16_t)(3 * cj[i] + cn[i]);
    }
    tbuf[0] = tbuf[1];
    tbuf[cw + 1] = tbuf[cw];
    /* horizontal: out[2k]=3t[k]+t[k-1], out[2k+1]=3t[k]+t[k+1] (x16,
     * exact). 16 chroma words -> 32 luma words: per-lane interleave
     * then lane concat (unpack lane semantics -- same discipline as
     * the old packus path, minus the saturation). */
    if (nearest) {
        for (int x = 0; x < width; x++)
            dst[x] = (uint16_t)(4 * tbuf[1 + (x >> 1)]);
        return;
    }
    int k = 0;
    for (; k + 16 <= cw; k += 16) {
        __m256i t = _mm256_loadu_si256((const __m256i *)(tbuf + 1 + k));
        __m256i tl = _mm256_loadu_si256((const __m256i *)(tbuf + k));
        __m256i tr = _mm256_loadu_si256((const __m256i *)(tbuf + 2 + k));
        __m256i t3 = _mm256_add_epi16(_mm256_add_epi16(t, t), t);
        __m256i e = _mm256_add_epi16(t3, tl);
        __m256i o = _mm256_add_epi16(t3, tr);
        __m256i lo = _mm256_unpacklo_epi16(e, o);
        __m256i hi = _mm256_unpackhi_epi16(e, o);
        __m256i d0 = _mm256_permute2x128_si256(lo, hi, 0x20);
        __m256i d1 = _mm256_permute2x128_si256(lo, hi, 0x31);
        if (2 * k + 32 <= width) {
            _mm256_storeu_si256((__m256i *)(dst + 2 * k), d0);
            _mm256_storeu_si256((__m256i *)(dst + 2 * k + 16), d1);
        } else {
            if (2 * k < width) memcpy(dst + 2 * k, &d0,
                (size_t)(width - 2 * k) * 2 > 32 ? 32
                : (size_t)(width - 2 * k) * 2);
            if (2 * k + 16 < width) {
                size_t nb = ((size_t)width - (2 * k + 16)) * 2;
                memcpy(dst + 2 * k + 16, &d1, nb > 32 ? 32 : nb);
            }
        }
    }
    for (int x = 2 * k; x < width; x++) {
        int i2 = x >> 1;
        int t = tbuf[1 + i2];
        int prev = (x & 1) ? tbuf[2 + i2] : tbuf[i2];
        dst[x] = (uint16_t)(3 * t + prev);
    }
}

/* epi32 (post >>13, range +-~600) -> 8 saturated bytes.
 * packs/packus operate per 128-bit lane, so the v0..v3 / v4..v7 words
 * must be gathered into lane 0 (permute4x64 0x08 selects qwords
 * [q0, q2] = [v0..v3, v4..v7]) before the byte pack -- the naive
 * packus(packs(v,v), ..) duplicates v0..v3 and loses v4..v7. */
#define CC_SAT8(v32_)                                                   \
    _mm256_castsi256_si128(_mm256_packus_epi16(                         \
        _mm256_permute4x64_epi64(_mm256_packs_epi32(v32_, v32_), 0x08), \
        _mm256_setzero_si256()))

/* the k==0 left-edge pshufb mask: b.lo.w7 = T[0] (bytes 0,1),
 * b.hi.w7 = T[7] (bytes 14,15 of the [Tu.lo|Tu.lo] duplicate);
 * 0x80 lanes are never read by the alignr. */
__attribute__((aligned(32)))
static const unsigned char cc_tl0_mask_256[32] = {
    0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80,
    0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0, 1,
    0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80,
    0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 14, 15
};

/* ---- the v1.0.4 fused converters, AVX2 twins ---------------------
 * Same Design-D discipline as the 512 section above: the padded
 * tbuf carries the edge duplicates (no block special cases), the
 * horizontal mix feeds the row stage in-register, and the ul/vl
 * round-trip is gone.  16 chroma words (32 luma px) per block;
 * the vmix uses one vpmovzxbw pair + one 32-byte store per 16
 * chroma (the old cc_lines_avx2 vmix walked SSE halves). */
__attribute__((target("avx2"), always_inline))
static inline void cc_fused_vmix_256(uint16_t *tbuf,
                                     const uint8_t *cj,
                                     const uint8_t *cn, int cw,
                                     int nearest) {
    int i = 0;
    if (nearest) {
        for (; i + 16 <= cw; i += 16) {
            __m256i a = _mm256_cvtepu8_epi16(
                _mm_loadu_si128((const __m128i *)(cj + i)));
            _mm256_storeu_si256((__m256i *)(tbuf + 1 + i),
                                _mm256_slli_epi16(a, 2));
        }
        for (; i < cw; i++) tbuf[1 + i] = (uint16_t)(4 * cj[i]);
    } else {
        for (; i + 16 <= cw; i += 16) {
            __m256i a = _mm256_cvtepu8_epi16(
                _mm_loadu_si128((const __m128i *)(cj + i)));
            __m256i b = _mm256_cvtepu8_epi16(
                _mm_loadu_si128((const __m128i *)(cn + i)));
            __m256i t = _mm256_add_epi16(
                _mm256_add_epi16(_mm256_add_epi16(a, a), a), b);
            _mm256_storeu_si256((__m256i *)(tbuf + 1 + i), t);
        }
        for (; i < cw; i++) tbuf[1 + i] = (uint16_t)(3 * cj[i] + cn[i]);
    }
    tbuf[0] = tbuf[1];
    tbuf[cw + 1] = tbuf[cw];
}

__attribute__((target("avx2"), always_inline))
static inline void cc_fused_tblock_256(const uint16_t *tbuf, int k,
                                       int nearest, __m256i *d0,
                                       __m256i *d1) {
    const __m256i t = _mm256_loadu_si256((const __m256i *)(tbuf + 1 + k));
    __m256i e, o;
    if (nearest) {
        e = o = _mm256_slli_epi16(t, 2);
    } else {
        const __m256i tl = _mm256_loadu_si256((const __m256i *)(tbuf + k));
        const __m256i tr = _mm256_loadu_si256((const __m256i *)(tbuf + 2 + k));
        __m256i t3 = _mm256_add_epi16(_mm256_add_epi16(t, t), t);
        e = _mm256_add_epi16(t3, tl);
        o = _mm256_add_epi16(t3, tr);
    }
    __m256i lo = _mm256_unpacklo_epi16(e, o);
    __m256i hi = _mm256_unpackhi_epi16(e, o);
    *d0 = _mm256_permute2x128_si256(lo, hi, 0x20);
    *d1 = _mm256_permute2x128_si256(lo, hi, 0x31);
}

/* the 8-px stages: the row kernels' math verbatim; the ul/vl
 * loads replaced by in-register xmm quarters and the saturation +
 * interleave tail replaced by the v1.0.4 packus chain (see the
 * comments inside; clip-exact by the cc_fuse_ab differential). */
__attribute__((target("avx2"), always_inline))
static inline void cc_fused_rgb8_256(const uint8_t *yrow, int x,
                                     __m128i uw, __m128i vw,
                                     uint8_t *out, const av1_cc_t *cc,
                                     const cc_k_t *k) {
    __m256i Yi = _mm256_cvtepu8_epi32(
        _mm_loadl_epi64((const __m128i *)(yrow + x)));
    __m256i Ui = _mm256_cvtepu16_epi32(uw);
    __m256i Vi = _mm256_cvtepu16_epi32(vw);
    Ui = _mm256_sub_epi32(Ui, k->c2048);
    Vi = _mm256_sub_epi32(Vi, k->c2048);
    __m256i Yt = _mm256_mullo_epi32(
        _mm256_sub_epi32(Yi, k->yoff), k->ymul);
    __m256i R = _mm256_srai_epi32(
        _mm256_add_epi32(_mm256_add_epi32(Yt,
            _mm256_mullo_epi32(Vi, k->rv)), k->rnd), 20);
    __m256i G = _mm256_srai_epi32(
        _mm256_sub_epi32(_mm256_sub_epi32(
            _mm256_add_epi32(Yt, k->rnd),
            _mm256_mullo_epi32(Ui, k->gu)),
            _mm256_mullo_epi32(Vi, k->gv)), 20);
    __m256i B = _mm256_srai_epi32(
        _mm256_add_epi32(_mm256_add_epi32(Yt,
            _mm256_mullo_epi32(Ui, k->bu)), k->rnd), 20);
    /* the v1.0.4 saturation chain: packus_epi32 x2 + packus_epi16
     * give the PLANAR bytes [r0-3 g0-3 b0-3 | r4-7 g4-7 b4-7] per
     * lane (clip-exact: negatives -> 0 at the word pack, >255 -> 255
     * at the byte pack -- the same final bytes CC_SAT8 produced,
     * scripts/cc_fuse_ab.c gate), then three pshufb + one blend
     * build the straddling RGB24 stores.  p5 pressure drops from
     * ~13 shuffles per 8 px to 7. */
    __m256i RG = _mm256_packus_epi32(R, G);
    __m256i Bf = _mm256_packus_epi32(B, B);
    __m256i by = _mm256_packus_epi16(RG, Bf);
    __m128i lo = _mm256_castsi256_si128(by);
    __m128i hi = _mm256_extracti128_si256(by, 1);
    const __m128i mA = _mm_setr_epi8(
        0, 4, 8, 1, 5, 9, 2, 6, 10, 3, 7, 11, -16, -16, -16, -16);
    const __m128i mB = _mm_setr_epi8(
        -16, -16, -16, -16, -16, -16, -16, -16, -16, -16, -16, -16,
        0, 4, 8, 1);
    const __m128i mC = _mm_setr_epi8(
        5, 9, 2, 6, 10, 3, 7, 11, -16, -16, -16, -16, -16, -16, -16, -16);
    __m128i A = _mm_blend_epi16(_mm_shuffle_epi8(lo, mA),
                                _mm_shuffle_epi8(hi, mB), 0xC0);
    _mm_storeu_si128((__m128i *)(out + (size_t)x * 3), A);
    _mm_storel_epi64((__m128i *)(out + (size_t)x * 3 + 16),
                     _mm_shuffle_epi8(hi, mC));
    (void)cc;
}

__attribute__((target("avx2"), always_inline))
static inline void cc_fused_bgra8_256(const uint8_t *yrow, int x,
                                      __m128i uw, __m128i vw,
                                      uint8_t *out, const av1_cc_t *cc,
                                      const cc_k_t *k) {
    __m256i Yi = _mm256_cvtepu8_epi32(
        _mm_loadl_epi64((const __m128i *)(yrow + x)));
    __m256i Ui = _mm256_cvtepu16_epi32(uw);
    __m256i Vi = _mm256_cvtepu16_epi32(vw);
    Ui = _mm256_sub_epi32(Ui, k->c2048);
    Vi = _mm256_sub_epi32(Vi, k->c2048);
    __m256i Yt = _mm256_mullo_epi32(
        _mm256_sub_epi32(Yi, k->yoff), k->ymul);
    __m256i R = _mm256_srai_epi32(
        _mm256_add_epi32(_mm256_add_epi32(Yt,
            _mm256_mullo_epi32(Vi, k->rv)), k->rnd), 20);
    __m256i G = _mm256_srai_epi32(
        _mm256_sub_epi32(_mm256_sub_epi32(
            _mm256_add_epi32(Yt, k->rnd),
            _mm256_mullo_epi32(Ui, k->gu)),
            _mm256_mullo_epi32(Vi, k->gv)), 20);
    __m256i B = _mm256_srai_epi32(
        _mm256_add_epi32(_mm256_add_epi32(Yt,
            _mm256_mullo_epi32(Ui, k->bu)), k->rnd), 20);
    /* the v1.0.4 saturation chain (verified clip-exact in
     * scripts/cc_fuse_ab.c + /tmp/sat_test.c): planar words ->
     * planar bytes -> ONE ymm pshufb interleave -> ONE 32B store.
     * p5 pressure drops from ~13 shuffles per 8 px to 3. */
    __m256i RG = _mm256_packus_epi32(R, G);
    __m256i Bf = _mm256_packus_epi32(B, _mm256_set1_epi32(255));
    __m256i by = _mm256_packus_epi16(RG, Bf);
    const __m128i m1 = _mm_setr_epi8(
        8, 4, 0, 12, 9, 5, 1, 12, 10, 6, 2, 12, 11, 7, 3, 12);
    __m256i px = _mm256_shuffle_epi8(by, _mm256_broadcastsi128_si256(m1));
    _mm256_storeu_si256((__m256i *)(out + (size_t)x * 4), px);
    (void)cc;
}

#define CC_FUSED_256_BODY(STAGE_, FALLBACK_, OUT_, PIX_)                   \
    av1_cc_scratch sc;                                                     \
    if (!cc_scratch_init(&sc, width)) {                                    \
        FALLBACK_(y, cb, cr, y_stride, c_stride, width, height,            \
                  OUT_, cc);                                               \
        return;                                                            \
    }                                                                      \
    int cw = (width + 1) >> 1, crows = (height + 1) >> 1;                  \
    cc_k_t k;                                                              \
    cc_k_init(&k, cc);                                                     \
    for (int j = 0; j < height; j++) {                                     \
        int cj = j >> 1, jodd = j & 1;                                     \
        const uint8_t *un = cc_neighbor_row(cb, c_stride, cj, crows, jodd);\
        const uint8_t *vn = cc_neighbor_row(cr, c_stride, cj, crows, jodd);\
        cc_fused_vmix_256(sc.tu, cb + (size_t)cj * c_stride, un, cw,       \
                          cc->nearest);                                    \
        cc_fused_vmix_256(sc.tv, cr + (size_t)cj * c_stride, vn, cw,       \
                          cc->nearest);                                    \
        const uint8_t *yrow = y + (size_t)j * y_stride;                    \
        uint8_t *out = OUT_ + (size_t)j * width * (PIX_);                  \
        int xe = 0;                                                        \
        for (int kb = 0; kb + 16 <= cw; kb += 16) {                        \
            __m256i ud0, ud1, vd0, vd1;                                    \
            cc_fused_tblock_256(sc.tu, kb, cc->nearest, &ud0, &ud1);       \
            cc_fused_tblock_256(sc.tv, kb, cc->nearest, &vd0, &vd1);       \
            if (xe + 8 <= width) {                                         \
                STAGE_(yrow, xe, _mm256_castsi256_si128(ud0),              \
                      _mm256_castsi256_si128(vd0), out, cc, &k);           \
                xe += 8;                                                   \
            }                                                              \
            if (xe + 8 <= width) {                                         \
                STAGE_(yrow, xe, _mm256_extracti128_si256(ud0, 1),         \
                      _mm256_extracti128_si256(vd0, 1), out, cc, &k);      \
                xe += 8;                                                   \
            }                                                              \
            if (xe + 8 <= width) {                                         \
                STAGE_(yrow, xe, _mm256_castsi256_si128(ud1),              \
                      _mm256_castsi256_si128(vd1), out, cc, &k);           \
                xe += 8;                                                   \
            }                                                              \
            if (xe + 8 <= width) {                                         \
                STAGE_(yrow, xe, _mm256_extracti128_si256(ud1, 1),         \
                      _mm256_extracti128_si256(vd1, 1), out, cc, &k);      \
                xe += 8;                                                   \
            }                                                              \
        }                                                                  \
        for (; xe < width; xe++) {   /* the old tail, verbatim */          \
            int i2 = xe >> 1;                                              \
            int tu = sc.tu[1 + i2];                                        \
            int tv = sc.tv[1 + i2];                                        \
            int uw, vw;                                                    \
            if (cc->nearest) {                                             \
                uw = 4 * tu; vw = 4 * tv;                                  \
            } else {                                                       \
                int pu = (xe & 1) ? sc.tu[2 + i2] : sc.tu[i2];             \
                int pv = (xe & 1) ? sc.tv[2 + i2] : sc.tv[i2];             \
                uw = 3 * tu + pu; vw = 3 * tv + pv;                        \
            }                                                              \
            int Yt = (yrow[xe] - cc->y_off) * cc->y_mul;                   \
            int U = uw - 2048, V = vw - 2048;                              \
            int R = (Yt + V * cc->r_v + CC_RND) >> 20;                     \
            int G = (Yt + CC_RND - U * cc->g_u - V * cc->g_v) >> 20;      \
            int B = (Yt + U * cc->b_u + CC_RND) >> 20;                     \
            out[xe * (PIX_) + 0] =                                         \
                (uint8_t)av1_clip_pix8((PIX_) == 3 ? R : B);               \
            out[xe * (PIX_) + 1] = (uint8_t)av1_clip_pix8(G);              \
            out[xe * (PIX_) + 2] =                                         \
                (uint8_t)av1_clip_pix8((PIX_) == 3 ? B : R);               \
            if ((PIX_) == 4) out[xe * 4 + 3] = 255;                        \
        }                                                                  \
    }                                                                      \
    cc_scratch_free(&sc);

__attribute__((target("avx2")))
static void yuv420_to_rgb_cc_fused_avx2(const uint8_t *y, const uint8_t *cb,
                                        const uint8_t *cr, int y_stride,
                                        int c_stride, int width, int height,
                                        uint8_t *rgb, const av1_cc_t *cc) {
    if (!rgb) return;
    CC_FUSED_256_BODY(cc_fused_rgb8_256, yuv420_to_rgb_cc_c, rgb, 3);
}

__attribute__((target("avx2")))
static void yuv420_to_bgra_cc_fused_avx2(const uint8_t *y, const uint8_t *cb,
                                         const uint8_t *cr, int y_stride,
                                         int c_stride, int width, int height,
                                         uint8_t *bgra, const av1_cc_t *cc) {
    if (!bgra) return;
    CC_FUSED_256_BODY(cc_fused_bgra8_256, yuv420_to_bgra_cc_c, bgra, 4);
}

__attribute__((target("avx2")))
static void yuv420_to_rgb_cc_row_avx2(const uint8_t *yrow,
                                      const uint16_t *ul,
                                      const uint16_t *vl, int width,
                                      uint8_t *out, const av1_cc_t *cc,
                                      const cc_k_t *k) {
    const __m128i maskRG0 = _mm_setr_epi8(
        0, 1, -1, 2, 3, -1, 4, 5, -1, 6, 7, -1, 8, 9, -1, 10);
    const __m128i maskB0 = _mm_setr_epi8(
        -1, -1, 0, -1, -1, 2, -1, -1, 4, -1, -1, 6, -1, -1, 8, -1);
    const __m128i maskRG1 = _mm_setr_epi8(
        11, -1, 12, 13, -1, 14, 15, -1, -1, -1, -1, -1, -1, -1, -1, -1);
    const __m128i maskB1 = _mm_setr_epi8(
        -1, 10, -1, -1, 12, -1, -1, 14, -1, -1, -1, -1, -1, -1, -1, -1);
    int x = 0;
    for (; x + 8 <= width; x += 8) {
        __m256i Yi = _mm256_cvtepu8_epi32(
            _mm_loadl_epi64((const __m128i *)(yrow + x)));
        __m256i Ui = _mm256_cvtepu16_epi32(
            _mm_loadu_si128((const __m128i *)(ul + x)));
        __m256i Vi = _mm256_cvtepu16_epi32(
            _mm_loadu_si128((const __m128i *)(vl + x)));
        Ui = _mm256_sub_epi32(Ui, k->c2048);
        Vi = _mm256_sub_epi32(Vi, k->c2048);
        __m256i Yt = _mm256_mullo_epi32(
            _mm256_sub_epi32(Yi, k->yoff), k->ymul);
        __m256i R = _mm256_srai_epi32(
            _mm256_add_epi32(_mm256_add_epi32(Yt,
                _mm256_mullo_epi32(Vi, k->rv)), k->rnd), 20);
        __m256i G = _mm256_srai_epi32(
            _mm256_sub_epi32(_mm256_sub_epi32(
                _mm256_add_epi32(Yt, k->rnd),
                _mm256_mullo_epi32(Ui, k->gu)),
                _mm256_mullo_epi32(Vi, k->gv)), 20);
        __m256i B = _mm256_srai_epi32(
            _mm256_add_epi32(_mm256_add_epi32(Yt,
                _mm256_mullo_epi32(Ui, k->bu)), k->rnd), 20);
        __m128i r8 = CC_SAT8(R), g8 = CC_SAT8(G), b8 = CC_SAT8(B);
        __m128i tRG = _mm_unpacklo_epi8(r8, g8);
        __m128i uB = _mm_unpacklo_epi8(b8, b8);
        _mm_storeu_si128((__m128i *)(out + (size_t)x * 3),
            _mm_or_si128(_mm_shuffle_epi8(tRG, maskRG0),
                         _mm_shuffle_epi8(uB, maskB0)));
        _mm_storel_epi64((__m128i *)(out + (size_t)x * 3 + 16),
            _mm_or_si128(_mm_shuffle_epi8(tRG, maskRG1),
                         _mm_shuffle_epi8(uB, maskB1)));
    }
    for (; x < width; x++) {
        int Yt = (yrow[x] - cc->y_off) * cc->y_mul;
        int U = ul[x] - 2048;
        int V = vl[x] - 2048;
        out[x * 3 + 0] = (uint8_t)av1_clip_pix8(
            (Yt + V * cc->r_v + CC_RND) >> 20);
        out[x * 3 + 1] = (uint8_t)av1_clip_pix8(
            (Yt + CC_RND - U * cc->g_u - V * cc->g_v) >> 20);
        out[x * 3 + 2] = (uint8_t)av1_clip_pix8(
            (Yt + U * cc->b_u + CC_RND) >> 20);
    }
}

__attribute__((target("avx2")))
static void yuv420_to_bgra_cc_row_avx2(const uint8_t *yrow,
                                       const uint16_t *ul,
                                       const uint16_t *vl, int width,
                                       uint8_t *out, const av1_cc_t *cc,
                                       const cc_k_t *k) {
    const __m128i ff = _mm_set1_epi8((char)0xFF);
    int x = 0;
    for (; x + 8 <= width; x += 8) {
        __m256i Yi = _mm256_cvtepu8_epi32(
            _mm_loadl_epi64((const __m128i *)(yrow + x)));
        __m256i Ui = _mm256_cvtepu16_epi32(
            _mm_loadu_si128((const __m128i *)(ul + x)));
        __m256i Vi = _mm256_cvtepu16_epi32(
            _mm_loadu_si128((const __m128i *)(vl + x)));
        Ui = _mm256_sub_epi32(Ui, k->c2048);
        Vi = _mm256_sub_epi32(Vi, k->c2048);
        __m256i Yt = _mm256_mullo_epi32(
            _mm256_sub_epi32(Yi, k->yoff), k->ymul);
        __m256i R = _mm256_srai_epi32(
            _mm256_add_epi32(_mm256_add_epi32(Yt,
                _mm256_mullo_epi32(Vi, k->rv)), k->rnd), 20);
        __m256i G = _mm256_srai_epi32(
            _mm256_sub_epi32(_mm256_sub_epi32(
                _mm256_add_epi32(Yt, k->rnd),
                _mm256_mullo_epi32(Ui, k->gu)),
                _mm256_mullo_epi32(Vi, k->gv)), 20);
        __m256i B = _mm256_srai_epi32(
            _mm256_add_epi32(_mm256_add_epi32(Yt,
                _mm256_mullo_epi32(Ui, k->bu)), k->rnd), 20);
        __m128i r8 = CC_SAT8(R), g8 = CC_SAT8(G), b8 = CC_SAT8(B);
        __m128i bg = _mm_unpacklo_epi8(b8, g8);
        __m128i ra = _mm_unpacklo_epi8(r8, ff);
        _mm_storeu_si128((__m128i *)(out + (size_t)x * 4),
                         _mm_unpacklo_epi16(bg, ra));
        _mm_storeu_si128((__m128i *)(out + (size_t)x * 4 + 16),
                         _mm_unpackhi_epi16(bg, ra));
    }
    for (; x < width; x++) {
        int Yt = (yrow[x] - cc->y_off) * cc->y_mul;
        int U = ul[x] - 2048;
        int V = vl[x] - 2048;
        out[x * 4 + 0] = (uint8_t)av1_clip_pix8(
            (Yt + U * cc->b_u + CC_RND) >> 20);
        out[x * 4 + 1] = (uint8_t)av1_clip_pix8(
            (Yt + CC_RND - U * cc->g_u - V * cc->g_v) >> 20);
        out[x * 4 + 2] = (uint8_t)av1_clip_pix8(
            (Yt + V * cc->r_v + CC_RND) >> 20);
        out[x * 4 + 3] = 255;
    }
}

__attribute__((target("avx2")))
static void yuv420_to_rgb_cc_avx2(const uint8_t *y, const uint8_t *cb,
                                  const uint8_t *cr, int y_stride,
                                  int c_stride, int width, int height,
                                  uint8_t *rgb, const av1_cc_t *cc) {
    if (!rgb) return;
    av1_cc_scratch sc;
    if (!cc_scratch_init(&sc, width)) {
        yuv420_to_rgb_cc_c(y, cb, cr, y_stride, c_stride, width, height,
                           rgb, cc);
        return;
    }
    cc_k_t k;
    cc_k_init(&k, cc);
    int cw = (width + 1) >> 1, crows = (height + 1) >> 1;
    for (int j = 0; j < height; j++) {
        int cj = j >> 1, jodd = j & 1;
        const uint8_t *un = cc_neighbor_row(cb, c_stride, cj, crows, jodd);
        const uint8_t *vn = cc_neighbor_row(cr, c_stride, cj, crows, jodd);
        cc_lines_avx2(sc.ul, sc.tu, cb + (size_t)cj * c_stride, un, cw,
                      width, cc->csp, jodd, cc->nearest);
        cc_lines_avx2(sc.vl, sc.tv, cr + (size_t)cj * c_stride, vn, cw,
                      width, cc->csp, jodd, cc->nearest);
        yuv420_to_rgb_cc_row_avx2(y + (size_t)j * y_stride, sc.ul, sc.vl,
                                  width, rgb + (size_t)j * width * 3, cc,
                                  &k);
    }
    cc_scratch_free(&sc);
}

__attribute__((target("avx2")))
static void yuv420_to_bgra_cc_avx2(const uint8_t *y, const uint8_t *cb,
                                   const uint8_t *cr, int y_stride,
                                   int c_stride, int width, int height,
                                   uint8_t *bgra, const av1_cc_t *cc) {
    if (!bgra) return;
    av1_cc_scratch sc;
    if (!cc_scratch_init(&sc, width)) {
        yuv420_to_bgra_cc_c(y, cb, cr, y_stride, c_stride, width, height,
                            bgra, cc);
        return;
    }
    cc_k_t k;
    cc_k_init(&k, cc);
    int cw = (width + 1) >> 1, crows = (height + 1) >> 1;
    for (int j = 0; j < height; j++) {
        int cj = j >> 1, jodd = j & 1;
        const uint8_t *un = cc_neighbor_row(cb, c_stride, cj, crows, jodd);
        const uint8_t *vn = cc_neighbor_row(cr, c_stride, cj, crows, jodd);
        cc_lines_avx2(sc.ul, sc.tu, cb + (size_t)cj * c_stride, un, cw,
                      width, cc->csp, jodd, cc->nearest);
        cc_lines_avx2(sc.vl, sc.tv, cr + (size_t)cj * c_stride, vn, cw,
                      width, cc->csp, jodd, cc->nearest);
        yuv420_to_bgra_cc_row_avx2(y + (size_t)j * y_stride, sc.ul, sc.vl,
                                   width, bgra + (size_t)j * width * 4,
                                   cc, &k);
    }
    cc_scratch_free(&sc);
}

#endif /* x86-64 */

/* ------------------------------------------------------------------ */
/* Public API                                                           */
/* ------------------------------------------------------------------ */
av1dec_t *av1dec_create(int width, int height) {
    return av1dec_create_ex(width, height, 0);
}

av1dec_t *av1dec_create_ex(int width, int height, int no_ff) {
    av1_tables_init();
    av1dec_t *d = (av1dec_t *)calloc(1, sizeof(*d));
    if (!d) return NULL;
#ifdef Z_DEBUG
    d->z_canary = Z_CANARY_LIVE;   /* poison-registry canary */
#endif
    d->width = width > 0 ? width : 1920;
    d->height = height > 0 ? height : 1080;
    /* sync-lane decoders (no_ff != 0) never arm the recon board --
     * see the field comment in av1_internal.h. The env override keeps
     * the A/B twin. */
    {
        static int sync_board = -1;
        if (sync_board < 0)
            sync_board = getenv("BRAN_SYNC_BOARD") ? 1 : 0;
        d->sync_no_board = (no_ff != 0) && !sync_board;
    }
    d->planes = 3;
    d->seq.bit_depth = 8;
    d->seq.subsampling_x = 1;
    d->seq.subsampling_y = 1;
    /* zero-copy reference handoff (pool of plane triples, refcounted
     * slot sharing); BRAN_NO_BUFPOOL=1 keeps the legacy memcpy path. */
    {
        static int buf3_mode = -1;
        if (buf3_mode < 0)
            buf3_mode = getenv("BRAN_NO_BUFPOOL") ? 0 : 1;
        d->buf3_on = buf3_mode;
    }
    /* per-decoder recon task board (the global, moved onto
     * the decoder so foundry frame instances each own one) */
    av1_rt_board_alloc(d);
    /* pin the n4 adaptation's SWAR twin from the
     * environment ONCE (A/B knob; default on). Plain store before
     * any lane can spawn (set_owner below) -- no fencing needed. */
    {
        extern int av1_klvl_swar;
        static int swar_mode = -1;
        if (swar_mode < 0)
            swar_mode = getenv("BRAN_NOSWAR") ? 0 : 1;
        av1_klvl_swar = swar_mode;
    }
    /* bind the frame foundry (BRAN_FOUNDRY=0 keeps the 
     * synchronous path; instances require buf3 plane sharing).
 * no_ff (the player's entropy-grind decoder) never binds --
     * claiming would tear the live pipeline's foundry session down
     * (see av1ff_set_owner) and its decode runs single-threaded on
 * the grind thread through the sync path. */
    if (!no_ff && av1ff_enabled())
        av1ff_set_owner(d, 1);
    /* allocate lazily at first frame header */
    return d;
}

void av1dec_set_entropy_only(av1dec_t *dec, int on) {
    if (dec) dec->entropy_only = !!on;
}

int av1dec_set_config(av1dec_t *d, const uint8_t *cfg, size_t size) {
    if (!d || !cfg || size < 5) return 0;
    /* av1C: [marker/version/profile (1)] [level/tier/depth (1)]
     * [subsampling/position (1)] [delay/reserved (1)] then configOBUs */
    if ((cfg[0] >> 7) != 1) return 0;         /* marker must be 1 */
    if (((cfg[0] >> 5) & 3) != 0) return 0;   /* version must be 0 */
    int pos = 4;
    int nseq = 0;
    while (pos < (int)size) {
        obu_t obu;
        int obu_total = parse_obu_header(cfg + pos, (int)size - pos, &obu);
        if (obu_total <= 0) break;
        if (obu.type == AV1_OBU_SEQUENCE_HEADER && obu.payload_size > 0) {
            parse_sequence_header(d, obu.payload, obu.payload_size);
            nseq++;
        }
        pos += obu_total;
    }
    return nseq;
}

/* ---- soft codec reset (the seek path's destroy+create, minus the
 * churn) ------------------------------------------------------------
 * Returns the decoder to the fresh-post-create DECODE state while
 * keeping every allocation: the buf3 plane pool, the mi grid, the
 * saved slot arrays, the per-lane tile scratch, the loop-filter
 * scratch. A destroy+create+set_config cycle spends nearly its
 * whole wall re-allocating exactly those (measured ~2x on the
 * first post-reset keyframe at 1080p, page faults included); this
 * call spends a lane respawn instead.
 *
 * Semantics: every SCALAR a calloc'd decoder holds is restored
 * (parse state, slot bank, CDF contexts -- zeros; the saved-slot
 * constant-fill flags -- 1, declaring the arrays hold their fresh
 * fills without writing nmi*8 cells). The sequence header is KEPT
 * (re-run av1dec_set_config afterwards anyway -- it is idempotent
 * and re-seeds the in-band case). If this decoder owns the frame
 * foundry, its session gets the light reset (av1ff_session_reset):
 * state and lanes reset, instance banks and work pools survive.
 *
 * The player calls this on the reset-seek path, whose first submit
 * is always the restart KEYFRAME: a keyframe is self-contained by
 * spec (need_cdf_init re-seeds the frame CDFs, refresh_frame_flags
 * 255 re-establishes every slot, its wrapup refills the saved
 * arrays' constant fills), so the zeroed bank can never be read
 * before it is rewritten. Gates: the exactness battery and the
 * reference-oracle runs cover this path end to end. */
int av1dec_reset(av1dec_t *d) {
    if (!d) return -1;
    /* the foundry session first (lanes joined; node bindings
     * released) -- the state clear below must not race lanes */
    if (d->ff_owner) {
        extern void av1ff_session_reset(void);
        av1ff_session_reset();
    }
    /* decode-state clear: post-create scalars */
    memset(&d->fr, 0, sizeof d->fr);
    d->last_frame_type = 0;
    d->order_hint = 0;
    d->seen_frame_header = 0;
    d->have_update_ctx = 0;
    d->err = 0;
    d->frame_counter = 0;
    d->obu_seq = 0;
    d->ent_geom_shift = 0;
    d->ff_bank_w = 0;
    d->ff_bank_h = 0;
    d->co_sef_out = 0;
    memset(d->global_mvs, 0, sizeof d->global_mvs);
    memset(&d->ctx, 0, sizeof d->ctx);
    memset(&d->tile_ctx, 0, sizeof d->tile_ctx);
    memset(&d->update_ctx, 0, sizeof d->update_ctx);
    memset(d->frame_ctx, 0, sizeof d->frame_ctx);
    memset(d->ref_valid, 0, sizeof d->ref_valid);
    memset(d->ref_order_hint, 0, sizeof d->ref_order_hint);
    memset(d->ref_w, 0, sizeof d->ref_w);
    memset(d->ref_h, 0, sizeof d->ref_h);
    memset(d->ref_upscaled_w, 0, sizeof d->ref_upscaled_w);
    memset(d->ref_render_w, 0, sizeof d->ref_render_w);
    memset(d->ref_render_h, 0, sizeof d->ref_render_h);
    memset(d->ref_mi_cols, 0, sizeof d->ref_mi_cols);
    memset(d->ref_mi_rows, 0, sizeof d->ref_mi_rows);
    memset(d->ref_type, 0, sizeof d->ref_type);
    memset(d->refid_saved, 0, sizeof d->refid_saved);
    memset(d->saved_order_hints, 0, sizeof d->saved_order_hints);
    memset(d->saved_gm_type, 0, sizeof d->saved_gm_type);
    memset(d->saved_gm_params, 0, sizeof d->saved_gm_params);
    memset(d->saved_grain, 0, sizeof d->saved_grain);
    /* the fresh constant-fill declarations (av1_alloc_mi_grid's
     * post-calloc state): the arrays physically keep stale bytes,
     * the flags declare them constant-filled -- readers honor the
     * flags, which is the same elision a fresh grid performs */
    for (int i = 0; i < AV1_NUM_REF_FRAMES; i++) {
        d->saved_seg_zero[i] = 1;
        d->saved_mvs_zero[i] = 1;
        d->saved_rf_neg1[i] = 1;
    }
    /* display pointers: re-established by the next frame's emit */
    d->out_y = NULL;
    d->out_u = NULL;
    d->out_v = NULL;
    return 0;
}

void av1dec_destroy(av1dec_t *d) {
    if (!d) return;
    if (d->ff_owner)
        av1ff_set_owner(d, 0);   /* join lanes before any frees */
    if (d->buf3_on) {
        /* all triples (roles + free list) are decoder-owned; release
         * each role once, then free every remaining allocation. */
        if (d->cur_b) __sync_sub_and_fetch(&d->cur_b->rc, 1);
        if (d->cdef_b) __sync_sub_and_fetch(&d->cdef_b->rc, 1);
        for (int i = 0; i < AV1_NUM_REF_FRAMES; i++)
            if (d->ref_b[i])
                __sync_sub_and_fetch(&d->ref_b[i]->rc, 1);
        for (int i = 0; i < d->bufpool_n; i++) {
            free(d->bufpool[i]->p[0]);
            free(d->bufpool[i]->p[1]);
            free(d->bufpool[i]->p[2]);
            free(d->bufpool[i]);
        }
        /* triples with rc>0 are still referenced by roles: the role
         * tags below cover each exactly once, so walk the distinct
         * set via a tiny de-dup over {cur,cdef,refs}.
 * SHARING FIX: under the frame foundry a triple can be
         * held by another decoder (coordinator <-> instances); only
         * the holder that drops the LAST reference frees it. In the
 * single-decoder case every role rc lands at 0 here
         * and the behavior is identical. */
        av1_buf3_t *live[10];
        int nl = 0;
        if (d->cur_b) live[nl++] = d->cur_b;
        if (d->cdef_b && d->cdef_b != d->cur_b) live[nl++] = d->cdef_b;
        for (int i = 0; i < AV1_NUM_REF_FRAMES; i++) {
            av1_buf3_t *b = d->ref_b[i];
            int dup = 0;
            for (int k = 0; k < nl && !dup; k++)
                if (live[k] == b) dup = 1;
            if (b && !dup) live[nl++] = b;
        }
        for (int i = 0; i < nl; i++) {
            if (__atomic_load_n(&live[i]->rc, __ATOMIC_ACQUIRE) > 0)
                continue;   /* someone still holds it */
            free(live[i]->p[0]);
            free(live[i]->p[1]);
            free(live[i]->p[2]);
            free(live[i]);
        }
    } else {
        free(d->cur[0]); free(d->cur[1]); free(d->cur[2]);
        for (int i = 0; i < AV1_NUM_REF_FRAMES; i++) {
            free(d->ref[i][0]); free(d->ref[i][1]); free(d->ref[i][2]);
        }
    }
    free(d->gout[0]); free(d->gout[1]); free(d->gout[2]);
    free(d->mf_rf_buf);   /* per-decoder wrapup scratch */
    free(d->mf_mv_buf);
    av1_mi_grid_t *g = &d->mi;
    free(g->ymodes); free(g->uvmodes); free(g->refframes);
    free(g->isinters); free(g->skips); free(g->skipmodes);
    free(g->txsizes); free(g->intxtxsizes); free(g->misizes);
    free(g->segmentids); free(g->txfm_types);
    free(g->lftxsizes[0]); free(g->lftxsizes[1]); free(g->lftxsizes[2]);
    free(g->cdef_idx);
    for (int i = 0; i < 4; i++) free(g->deltalf[i]);
    free(g->mvs); free(g->interp_filters);
    free(g->comp_group_idxs); free(g->compound_idxs);
    free(g->palette_sizes[0]); free(g->palette_sizes[1]);
    free(g->palette_colors[0]); free(g->palette_colors[1]);
    free(d->prev_segment_ids);
    if (!d->pool_owner)   /* shared scratch -- do not free */
    for (int i = 0; i < AV1_NUM_REF_FRAMES; i++) {
        free(d->saved_segment_ids[i]);
        free(d->saved_mvs[i]);
        free(d->saved_ref_frames[i]);
    }
    free(d->mfmv_raw);   /* mfmv is the 32B-aligned view */
    /* LFPACK scratch ( merged build, per-pass E arrays and
     * counters -- e/e1, cnt/cnt1, stage/stage1) */
    free(d->lfpack.stage);
    free(d->lfpack.stage1);
    for (int i = 0; i < 3; i++) {
        free(d->lfpack.e[i]);
        /* D3: e1[i] aliases the stage1 region (never allocated);
         * freeing it here would double-free stage1 */
        free(d->lfpack.b0[i]); free(d->lfpack.b1[i]);
        free(d->lfpack.cnt[i]);
        free(d->lfpack.cnt1[i]);
    }
    free(d->lfpack.curs);
    for (int p = 0; p < 3; p++) free(d->lr_units[p]);
    {   /* tile-thread worker state (incl. above/left ctx scratch) */
        extern void av1_tp_scratch_free(void *);
        for (int i = 0; i < 8; i++) {
            free(d->tp_t_raw[i] ? d->tp_t_raw[i] : d->tp_t[i]);
            free(d->tp_cdf_raw[i] ? d->tp_cdf_raw[i] : d->tp_cdf[i]);
            av1_tp_scratch_free(d->tp_sc[i]);
        }
        free(d->tp_upd);
        av1_rt_board_free(d);
    }
    /* the loop-restoration per-thread scratch registry. All LR
     * users (foundry lanes via the owner teardown above, this thread)
     * are quiet now; free the grown buffers and bump the epoch so any
     * surviving thread re-grows instead of touching freed memory.
 * This was the ~12MB-per-seek leak ( item). */
    {
        extern void av1_lf_scratch_free_all(void);
        av1_lf_scratch_free_all();
    }
#ifdef Z_DEBUG
    /* register the freed decoder in the foundry poison registry
     * and fill the dead struct with 0xE1 BEFORE the free (dbg builds
     * only) -- a stale pointer reaching ff_inst_for / rt_board_begin
     * then fails the live-canary test and traps with a distinctive
     * 0xE1 exit + stderr line instead of a wild write. */
    av1ff_poison_note(d);
    memset(d, 0xE1, sizeof *d);
#endif
    free(d);
}

/* register the between-OBUs progress hook (pure observer; see
 * av1dec.h). Called between OBUs of every av1dec_decode_frame call,
 * on the caller's thread. */
void av1dec_set_obu_hook(av1dec_t *d, void (*hook)(void *), void *ctx) {
    if (!d) return;
    d->obu_hook = hook;
    d->obu_hook_ctx = ctx;
}

/* ------------------------------------------------------------------ */
/* Frame decode driver                                                  */
/*                                                                      */
/* A single MP4 sample / IVF packet can carry MULTIPLE frames: the      */
/* altref pattern stacks hidden inter frames (show_frame=0) plus a      */
/* shown frame in one packet. Each OBU_FRAME is a complete frame        */
/* (header + tile group) and must be fully decoded -- tiles, loop       */
/* filters, reference update, CDF save -- before the next one starts,   */
/* or the later frames predict from stale/empty references.             */
/* ------------------------------------------------------------------ */

/* Output the current reconstructed frame as RGB (spec 7.18 output
 * process, simplified: no superres upscaling / film grain yet).
 *
 * API contract: the caller allocates rgb_out as width*height*3 using the
 * dimensions passed to av1dec_create (container-declared size). A stream
 * whose actual frame size exceeds the container size (SVT-AV1 resize
 * streams round 180 up to 184, e.g.) must never write past that buffer:
 * clip the output conversion to the create-time dimensions. Decode
 * geometry (references, MI grid) keeps the true frame size. */
/* ------------------------------------------------------------------ */
/* Film grain synthesis (spec 7.18.3), 8-bit path.                     */
/* Applies grain to a COPY of the frame (OutY/U/V per spec; the       */
/* reference planes stay pristine).                                    */
/* ------------------------------------------------------------------ */
#include "av1_gauss_table.h"

/* 7.18.3.2 random number process */
static int grain_get_random(int *rr, int bits) {
    int r = *rr;
    int bit = ((r >> 0) ^ (r >> 1) ^ (r >> 3) ^ (r >> 12)) & 1;
    r = (r >> 1) | (bit << 15);
    int result = (r >> (16 - bits)) & ((1 << bits) - 1);
    *rr = r;
    return result;
}

static int grain_clip3(int lo, int hi, int v) {
    return v < lo ? lo : (v > hi ? hi : v);
}

/* 7.18.3.4 scaling lookup initialization */
static void grain_init_scaling_lut(const av1_grain_t *g, int plane,
                                   int ScalingLut[256]) {
    int numPoints;
    if (plane == 0 || g->chroma_scaling_from_luma) numPoints = g->num_y_points;
    else if (plane == 1) numPoints = g->num_cb_points;
    else numPoints = g->num_cr_points;
    if (numPoints == 0) {
        for (int x = 0; x < 256; x++) ScalingLut[x] = 0;
        return;
    }
    const int *vx = (plane == 0 || g->chroma_scaling_from_luma)
                        ? g->point_y_value
                        : (plane == 1 ? g->point_cb_value : g->point_cr_value);
    const int *vy = (plane == 0 || g->chroma_scaling_from_luma)
                        ? g->point_y_scaling
                        : (plane == 1 ? g->point_cb_scaling : g->point_cr_scaling);
    for (int x = 0; x < vx[0]; x++) ScalingLut[x] = vy[0];
    for (int i = 0; i < numPoints - 1; i++) {
        int deltaY = vy[i + 1] - vy[i];
        int deltaX = vx[i + 1] - vx[i];
        int delta = deltaY * ((65536 + (deltaX >> 1)) / deltaX);
        for (int x = 0; x < deltaX; x++) {
            int v = vy[i] + ((x * delta + 32768) >> 16);
            ScalingLut[vx[i] + x] = v;
        }
    }
    for (int x = vx[numPoints - 1]; x < 256; x++)
        ScalingLut[x] = vy[numPoints - 1];
}

/* compatible entry: grain params from the decoder's own frame
 * header (the sync path). The foundry's show_existing output passes
 * its event snapshot instead (av1ff_emit_sef). */
static int av1_film_grain_output_g(av1dec_t *d, const av1_grain_t *g,
                                   const uint8_t *srcY,
                                   const uint8_t *srcU,
                                   const uint8_t *srcV,
                                   int ystride, int cstride,
                                   int w, int h);
static int av1_film_grain_output(av1dec_t *d, const uint8_t *srcY,
                                 const uint8_t *srcU, const uint8_t *srcV,
                                 int ystride, int cstride, int w, int h) {
    return av1_film_grain_output_g(d, &d->fr.grain, srcY, srcU, srcV,
                                   ystride, cstride, w, h);
}

/* 7.18.3: full synthesis onto dst planes. src = pristine frame.
 * w/h are the OUTPUT dimensions (upscaled). 8-bit only. */
static int av1_film_grain_output_g(av1dec_t *d, const av1_grain_t *g,
                                   const uint8_t *srcY,
                                   const uint8_t *srcU, const uint8_t *srcV,
                                   int ystride, int cstride, int w, int h) {
    const int subX = d->seq.subsampling_x, subY = d->seq.subsampling_y;
    const int mono = d->seq.monochrome;
    const int nplanes = mono ? 1 : 3;
    const int GrainCenter = 128;             /* 128 << (8-8) */
    const int GrainMin = -GrainCenter;
    const int GrainMax = (256 << 0) - 1 - GrainCenter;

    /* --- allocate the grain output buffer (gout) --- */
    if (d->gout_alloc_w < w || d->gout_alloc_h < h || !d->gout[0]) {
        int aw = (w + 127) & ~127, ah = (h + 127) & ~127;
        free(d->gout[0]); free(d->gout[1]); free(d->gout[2]);
        d->gout[0] = (uint8_t *)malloc((size_t)aw * ah);
        d->gout[1] = (uint8_t *)malloc((size_t)(aw / 2) * (ah / 2));
        d->gout[2] = (uint8_t *)malloc((size_t)(aw / 2) * (ah / 2));
        if (!d->gout[0] || (!mono && (!d->gout[1] || !d->gout[2]))) {
            free(d->gout[0]); free(d->gout[1]); free(d->gout[2]);
            d->gout[0] = d->gout[1] = d->gout[2] = NULL;
            d->gout_alloc_w = d->gout_alloc_h = 0;
            return -1;
        }
        d->gout_ystride = aw;
        d->gout_cstride = aw / 2;
        d->gout_alloc_w = aw;
        d->gout_alloc_h = ah;
    }
    uint8_t *dstY = d->gout[0], *dstU = d->gout[1], *dstV = d->gout[2];
    const int dstrideY = d->gout_ystride, dstrideC = d->gout_cstride;
    /* start from a copy of the pristine frame */
    for (int y = 0; y < h; y++)
        memcpy(dstY + (size_t)y * dstrideY, srcY + (size_t)y * ystride, w);
    int cw = (w + subX) >> subX, ch = (h + subY) >> subY;
    if (!mono) {
        for (int y = 0; y < ch; y++) {
            memcpy(dstU + (size_t)y * dstrideC, srcU + (size_t)y * cstride, cw);
            memcpy(dstV + (size_t)y * dstrideC, srcV + (size_t)y * cstride, cw);
        }
    }
    if (!g->apply_grain) return 0;   /* ungrained copy */

    /* --- 7.18.3.3 generate grain --- */
    static int16_t LumaGrain[73][82];
    static int16_t CbGrain[38][44], CrGrain[38][44];
    const int chromaW = subX ? 44 : 82;
    const int chromaH = subY ? 38 : 73;
    static int16_t CbG[73][82], CrG[73][82];  /* used when subX == 0 */

    int shift = 12 - 8 + g->grain_scale_shift;
    int rr = g->grain_seed;                    /* RandomRegister */
    for (int y = 0; y < 73; y++)
        for (int x = 0; x < 82; x++) {
            int gn = (g->num_y_points > 0)
                        ? av1_gaussian_sequence[grain_get_random(&rr, 11)]
                        : 0;
            LumaGrain[y][x] = (int16_t)av1_round2(gn, shift);
        }
    if (!mono) {
        int rr2 = g->grain_seed ^ 0xb524;
        for (int y = 0; y < chromaH; y++)
            for (int x = 0; x < chromaW; x++) {
                int gn = (g->num_cb_points > 0 || g->chroma_scaling_from_luma)
                            ? av1_gaussian_sequence[grain_get_random(&rr2, 11)]
                            : 0;
                if (chromaW == 82) CbG[y][x] = (int16_t)av1_round2(gn, shift);
                else CbGrain[y][x] = (int16_t)av1_round2(gn, shift);
            }
        int rr3 = g->grain_seed ^ 0x49d8;
        for (int y = 0; y < chromaH; y++)
            for (int x = 0; x < chromaW; x++) {
                int gn = (g->num_cr_points > 0 || g->chroma_scaling_from_luma)
                            ? av1_gaussian_sequence[grain_get_random(&rr3, 11)]
                            : 0;
                if (chromaW == 82) CrG[y][x] = (int16_t)av1_round2(gn, shift);
                else CrGrain[y][x] = (int16_t)av1_round2(gn, shift);
            }
    }

    /* auto-regressive filter, luma (7.18.3.3) */
    int ashift = g->ar_coeff_shift_minus_6 + 6;
    int lag = g->ar_coeff_lag;
    for (int y = 3; y < 73; y++)
        for (int x = 3; x < 82 - 3; x++) {
            int s = 0, pos = 0;
            for (int dr = -lag; dr <= 0; dr++)
                for (int dc = -lag; dc <= lag; dc++) {
                    if (dr == 0 && dc == 0) goto luma_center;
                    s += LumaGrain[y + dr][x + dc] * (g->ar_coeffs_y[pos] - 128);
                    pos++;
                }
        luma_center:
            LumaGrain[y][x] = (int16_t)grain_clip3(
                GrainMin, GrainMax, LumaGrain[y][x] + av1_round2(s, ashift));
        }

    /* auto-regressive filter, chroma (with luma-correlation center tap) */
    if (!mono) {
        for (int y = 3; y < chromaH; y++)
            for (int x = 3; x < chromaW - 3; x++) {
                int s0 = 0, s1 = 0, pos = 0;
                for (int dr = -lag; dr <= 0; dr++)
                    for (int dc = -lag; dc <= lag; dc++) {
                        int c0 = g->ar_coeffs_cb[pos] - 128;
                        int c1 = g->ar_coeffs_cr[pos] - 128;
                        if (dr == 0 && dc == 0) {
                            if (g->num_y_points > 0) {
                                int luma = 0;
                                int lumaX = ((x - 3) << subX) + 3;
                                int lumaY = ((y - 3) << subY) + 3;
                                for (int i = 0; i <= subY; i++)
                                    for (int j = 0; j <= subX; j++)
                                        luma += LumaGrain[lumaY + i][lumaX + j];
                                luma = av1_round2(luma, subX + subY);
                                s0 += luma * c0;
                                s1 += luma * c1;
                            }
                            goto chroma_center;
                        }
                        if (chromaW == 82) {
                            s0 += CbG[y + dr][x + dc] * c0;
                            s1 += CrG[y + dr][x + dc] * c1;
                        } else {
                            s0 += CbGrain[y + dr][x + dc] * c0;
                            s1 += CrGrain[y + dr][x + dc] * c1;
                        }
                        pos++;
                    }
            chroma_center:
                if (chromaW == 82) {
                    CbG[y][x] = (int16_t)grain_clip3(
                        GrainMin, GrainMax,
                        CbG[y][x] + av1_round2(s0, ashift));
                    CrG[y][x] = (int16_t)grain_clip3(
                        GrainMin, GrainMax,
                        CrG[y][x] + av1_round2(s1, ashift));
                } else {
                    CbGrain[y][x] = (int16_t)grain_clip3(
                        GrainMin, GrainMax,
                        CbGrain[y][x] + av1_round2(s0, ashift));
                    CrGrain[y][x] = (int16_t)grain_clip3(
                        GrainMin, GrainMax,
                        CrGrain[y][x] + av1_round2(s1, ashift));
                }
            }
    }

    /* --- 7.18.3.4 scaling luts --- */
    int ScalingLut[3][256];
    grain_init_scaling_lut(g, 0, ScalingLut[0]);
    if (!mono) {
        grain_init_scaling_lut(g, 1, ScalingLut[1]);
        grain_init_scaling_lut(g, 2, ScalingLut[2]);
    }

    /* --- 7.18.3.5 noiseStripe + noiseImage + application --- */
    int nstripes = (((h + 1) / 2) + 15) / 16;
    int stripeW = w + 40;                /* writes go a few past w (spec) */
    int stripeWC = cw + 40;
    size_t lsz = (size_t)nstripes * 34 * stripeW;
    size_t csz = (size_t)nstripes * (34 >> (subY ? 1 : 0)) * stripeWC;
    int16_t *stripe = (int16_t *)malloc((lsz + 2 * csz) * sizeof(int16_t));
    if (!stripe) return -1;
    int16_t *stripeL = stripe;
    int16_t *stripeU = stripe + lsz;
    int16_t *stripeV = stripeU + csz;

    /* stripe construction */
    int lumaNum = 0;
    for (int yy = 0; yy < (h + 1) / 2; yy += 16) {
        int rnd = g->grain_seed;
        rnd ^= ((lumaNum * 37 + 178) & 255) << 8;
        rnd ^= (lumaNum * 173 + 105) & 255;
        for (int x = 0; x < (w + 1) / 2; x += 16) {
            int rand8 = grain_get_random(&rnd, 8);
            int offsetX = rand8 >> 4;
            int offsetY = rand8 & 15;
            for (int plane = 0; plane < nplanes; plane++) {
                int planeSubX = plane ? subX : 0;
                int planeSubY = plane ? subY : 0;
                int planeOffsetX = planeSubX ? 6 + offsetX : 9 + offsetX * 2;
                int planeOffsetY = planeSubY ? 6 + offsetY : 9 + offsetY * 2;
                int16_t *base = plane == 0 ? stripeL
                                : plane == 1 ? stripeU : stripeV;
                int sw = plane ? stripeWC : stripeW;
                int rows = 34 >> planeSubY;
                int cols = 34 >> planeSubX;
                for (int i = 0; i < rows; i++) {
                    for (int j = 0; j < cols; j++) {
                        int gn;
                        if (plane == 0)
                            gn = LumaGrain[planeOffsetY + i][planeOffsetX + j];
                        else if (plane == 1)
                            gn = chromaW == 82
                                     ? CbG[planeOffsetY + i][planeOffsetX + j]
                                     : CbGrain[planeOffsetY + i]
                                              [planeOffsetX + j];
                        else
                            gn = chromaW == 82
                                     ? CrG[planeOffsetY + i][planeOffsetX + j]
                                     : CrGrain[planeOffsetY + i]
                                              [planeOffsetX + j];
                        int16_t *row = base +
                            ((size_t)lumaNum * rows + i) * sw;
                        if (planeSubX == 0) {
                            if (j < 2 && g->overlap_flag && x > 0) {
                                int old = row[x * 2 + j];
                                int gg = j == 0 ? old * 27 + gn * 17
                                                : old * 17 + gn * 27;
                                gg = grain_clip3(GrainMin, GrainMax,
                                                 av1_round2(gg, 5));
                                row[x * 2 + j] = (int16_t)gg;
                            } else {
                                row[x * 2 + j] = (int16_t)gn;
                            }
                        } else {
                            if (j == 0 && g->overlap_flag && x > 0) {
                                int old = row[x + j];
                                int gg = old * 23 + gn * 22;
                                gg = grain_clip3(GrainMin, GrainMax,
                                                 av1_round2(gg, 5));
                                row[x + j] = (int16_t)gg;
                            } else {
                                row[x + j] = (int16_t)gn;
                            }
                        }
                    }
                }
            }
        }
        lumaNum++;
    }

    /* noiseImage + application (fused per scanline, spec loops) */
    int minValue, maxLuma, maxChroma;
    if (g->clip_to_restricted_range) {
        minValue = 16;
        maxLuma = 235;
        maxChroma = (d->seq.matrix_coefficients == 0) ? maxLuma : 240;
    } else {
        minValue = 0;
        maxLuma = 255;
        maxChroma = 255;
    }
    int ScalingShift = g->grain_scaling_minus_8 + 8;
    int rowsL = 34, rowsC = 34 >> (subY ? 1 : 0);

    /* chroma planes first (they read the ORIGINAL luma for averageLuma) */
    if (!mono && (g->num_cb_points > 0 || g->chroma_scaling_from_luma ||
                  g->num_cr_points > 0 || g->chroma_scaling_from_luma)) {
        for (int y = 0; y < ch; y++) {
            int lNum = y >> (5 - subY);
            int ii = y - (lNum << (5 - subY));
            for (int x = 0; x < cw; x++) {
                int gU = stripeU[((size_t)lNum * rowsC + ii) * stripeWC + x];
                int gV = stripeV[((size_t)lNum * rowsC + ii) * stripeWC + x];
                if (subY == 0) {
                    if (ii < 2 && lNum > 0 && g->overlap_flag) {
                        int oldU = stripeU[
                            ((size_t)(lNum - 1) * rowsC + ii + 32) * stripeWC + x];
                        int oldV = stripeV[
                            ((size_t)(lNum - 1) * rowsC + ii + 32) * stripeWC + x];
                        int ggU = ii == 0 ? oldU * 27 + gU * 17
                                          : oldU * 17 + gU * 27;
                        int ggV = ii == 0 ? oldV * 27 + gV * 17
                                          : oldV * 17 + gV * 27;
                        gU = grain_clip3(GrainMin, GrainMax, av1_round2(ggU, 5));
                        gV = grain_clip3(GrainMin, GrainMax, av1_round2(ggV, 5));
                    }
                } else {
                    if (ii < 1 && lNum > 0 && g->overlap_flag) {
                        int oldU = stripeU[
                            ((size_t)(lNum - 1) * rowsC + ii + 16) * stripeWC + x];
                        int oldV = stripeV[
                            ((size_t)(lNum - 1) * rowsC + ii + 16) * stripeWC + x];
                        int ggU = oldU * 23 + gU * 22;
                        int ggV = oldV * 23 + gV * 22;
                        gU = grain_clip3(GrainMin, GrainMax, av1_round2(ggU, 5));
                        gV = grain_clip3(GrainMin, GrainMax, av1_round2(ggV, 5));
                    }
                }
                /* application */
                int lumaX = x << subX;
                int lumaY = y << subY;
                int lumaNextX = lumaX + 1 < w ? lumaX + 1 : w - 1;
                int averageLuma;
                if (subX)
                    averageLuma = av1_round2(
                        dstY[(size_t)lumaY * dstrideY + lumaX] +
                        dstY[(size_t)lumaY * dstrideY + lumaNextX], 1);
                else
                    averageLuma = dstY[(size_t)lumaY * dstrideY + lumaX];
                if (g->num_cb_points > 0 || g->chroma_scaling_from_luma) {
                    int orig = dstU[(size_t)y * dstrideC + x];
                    int merged;
                    if (g->chroma_scaling_from_luma) {
                        merged = averageLuma;
                    } else {
                        int combined = averageLuma * (g->cb_luma_mult - 128) +
                                       orig * (g->cb_mult - 128);
                        merged = av1_clip_pix8((combined >> 6) +
                                               (g->cb_offset - 256));
                    }
                    int noise = ScalingLut[1][merged] * gU;
                    noise = av1_round2(noise, ScalingShift);
                    dstU[(size_t)y * dstrideC + x] = (uint8_t)grain_clip3(
                        minValue, maxChroma, orig + noise);
                }
                if (g->num_cr_points > 0 || g->chroma_scaling_from_luma) {
                    int orig = dstV[(size_t)y * dstrideC + x];
                    int merged;
                    if (g->chroma_scaling_from_luma) {
                        merged = averageLuma;
                    } else {
                        int combined = averageLuma * (g->cr_luma_mult - 128) +
                                       orig * (g->cr_mult - 128);
                        merged = av1_clip_pix8((combined >> 6) +
                                               (g->cr_offset - 256));
                    }
                    int noise = ScalingLut[2][merged] * gV;
                    noise = av1_round2(noise, ScalingShift);
                    dstV[(size_t)y * dstrideC + x] = (uint8_t)grain_clip3(
                        minValue, maxChroma, orig + noise);
                }
            }
        }
    }

    /* luma plane */
    if (g->num_y_points > 0) {
        for (int y = 0; y < h; y++) {
            int lNum = y >> 5;
            int ii = y - (lNum << 5);
            for (int x = 0; x < w; x++) {
                int gn = stripeL[((size_t)lNum * rowsL + ii) * stripeW + x];
                if (ii < 2 && lNum > 0 && g->overlap_flag) {
                    int old = stripeL[
                        ((size_t)(lNum - 1) * rowsL + ii + 32) * stripeW + x];
                    int gg = ii == 0 ? old * 27 + gn * 17
                                     : old * 17 + gn * 27;
                    gn = grain_clip3(GrainMin, GrainMax, av1_round2(gg, 5));
                }
                int orig = dstY[(size_t)y * dstrideY + x];
                int noise = ScalingLut[0][orig] * gn;
                noise = av1_round2(noise, ScalingShift);
                dstY[(size_t)y * dstrideY + x] = (uint8_t)grain_clip3(
                    minValue, maxLuma, orig + noise);
            }
        }
    }
    free(stripe);
    return 0;
}

static void output_current_frame(av1dec_t *d, uint8_t *rgb_out) {
#ifdef BRAN_TELEM
    int64_t bt_t0 = av1_bt_now_us();
#endif
    int w = d->w, h = d->h;
    if (w > d->width) w = d->width;
    if (h > d->height) h = d->height;
#ifdef AV1_BLOCK_STATS
    fprintf(stderr, "OUT fc=%d obu=%d cur[0][0,0]=%d cur[0][0,1]=%d\n",
            d->frame_counter, d->obu_seq, d->cur[0][0], d->cur[0][1]);
#endif
    /* film grain (spec 7.18.3): applied to a COPY of the frame so the
     * reference planes stay pristine; the RGB conversion and the oracle
     * harness both see the grained output. */
    if (d->seq.film_grain_params_present &&
        (d->fr.grain.apply_grain || d->gout[0])) {
        if (av1_film_grain_output(d, d->cur[0], d->cur[1], d->cur[2],
                                  d->y_stride, d->c_stride, d->w, d->h) == 0) {
            if (rgb_out)
            yuv420_to_rgb_seq(d, d->gout[0], d->gout[1], d->gout[2],
                              d->gout_ystride, d->gout_cstride, w, h,
                              rgb_out);
            d->out_y = d->gout[0]; d->out_u = d->gout[1];
            d->out_v = d->gout[2];
            d->out_ystride = d->gout_ystride;
            d->out_cstride = d->gout_cstride;
            d->out_w = w; d->out_h = h;
            return;
        }
    }
    if (rgb_out)
    yuv420_to_rgb_seq(d, d->cur[0], d->cur[1], d->cur[2], d->y_stride,
                      d->c_stride, w, h, rgb_out);
    /* TEST-ONLY record for the oracle harness */
    d->out_y = d->cur[0]; d->out_u = d->cur[1]; d->out_v = d->cur[2];
    d->out_ystride = d->y_stride; d->out_cstride = d->c_stride;
    d->out_w = w; d->out_h = h;
#ifdef BRAN_TELEM
    av1_bt_add(BT_EMIT, av1_bt_now_us() - bt_t0, d->bt_sample);
#endif
}

/* plane-copy variant of output_current_frame. Copies the SAME
 * output pixels yuv420_to_rgb would read (grain applied first where
 * present -- identical gout path, identical clamping) into a compact
 * caller-owned 4:2:0 triple, deferring the RGB conversion to present
 * time (the YUV video queue). Bit-exactness contract: for identical
 * decoder state, output_current_frame_yuv(dst...) followed by
 * av1dec_yuv420_to_rgb(dst...) byte-quals output_current_frame(rgb),
 * because the copied bytes are exactly the converter's inputs and the
 * w/h clamps below are the ones output_current_frame applies. */
static void copy_yuv420_planes(uint8_t *dy, uint8_t *du, uint8_t *dv,
                               int dys, int dcs, int maxw, int maxh,
                               const uint8_t *sy, const uint8_t *su,
                               const uint8_t *sv, int sys, int scs,
                               int w, int h) {
    if (w > maxw) w = maxw;
    if (h > maxh) h = maxh;
    if (w <= 0 || h <= 0) return;
    for (int r = 0; r < h; r++)
        memcpy(dy + (size_t)r * dys, sy + (size_t)r * sys, (size_t)w);
    int cw = (w + 1) >> 1, ch = (h + 1) >> 1;
    for (int r = 0; r < ch; r++) {
        memcpy(du + (size_t)r * dcs, su + (size_t)r * scs, (size_t)cw);
        memcpy(dv + (size_t)r * dcs, sv + (size_t)r * scs, (size_t)cw);
    }
}

/* the w/h this frame's output occupies in the caller's buffer (the
 * clamps of output_current_frame, shared by both sinks) */
static void output_current_frame_yuv(av1dec_t *d, uint8_t *dy,
                                      uint8_t *du, uint8_t *dv,
                                      int dys, int dcs, int maxw,
                                      int maxh, int *ow, int *oh) {
#ifdef BRAN_TELEM
    int64_t bt_t0 = av1_bt_now_us();
#endif
    int w = d->w, h = d->h;
    if (w > d->width) w = d->width;
    if (h > d->height) h = d->height;
    /* film grain: same copy-then-output contract (spec 7.18.3) */
    if (d->seq.film_grain_params_present &&
        (d->fr.grain.apply_grain || d->gout[0])) {
        if (av1_film_grain_output(d, d->cur[0], d->cur[1], d->cur[2],
                                  d->y_stride, d->c_stride, d->w, d->h) == 0) {
            copy_yuv420_planes(dy, du, dv, dys, dcs, maxw, maxh,
                               d->gout[0], d->gout[1], d->gout[2],
                               d->gout_ystride, d->gout_cstride, w, h);
            d->out_y = d->gout[0]; d->out_u = d->gout[1];
            d->out_v = d->gout[2];
            d->out_ystride = d->gout_ystride;
            d->out_cstride = d->gout_cstride;
            d->out_w = w; d->out_h = h;
            if (ow) *ow = w;
            if (oh) *oh = h;
#ifdef BRAN_TELEM
            av1_bt_add(BT_EMIT, av1_bt_now_us() - bt_t0, d->bt_sample);
#endif
            return;
        }
    }
    copy_yuv420_planes(dy, du, dv, dys, dcs, maxw, maxh,
                       d->cur[0], d->cur[1], d->cur[2],
                       d->y_stride, d->c_stride, w, h);
    d->out_y = d->cur[0]; d->out_u = d->cur[1]; d->out_v = d->cur[2];
    d->out_ystride = d->y_stride; d->out_cstride = d->c_stride;
    d->out_w = w; d->out_h = h;
    if (ow) *ow = w;
    if (oh) *oh = h;
#ifdef BRAN_TELEM
    av1_bt_add(BT_EMIT, av1_bt_now_us() - bt_t0, d->bt_sample);
#endif
}

/* show_existing_frame (spec 7.4): output a stored frame; if the shown
 * frame is a keyframe, first run the reference frame loading process
 * (7.21) and then the reference frame update process (7.20) with
 * refresh_frame_flags = allFrames, replicating the keyframe state into
 * every reference slot. Returns 1 if a frame was output. */
static int show_existing_frame(av1dec_t *d, uint8_t *rgb_out) {
    int slot = d->fr.show_existing_slot;
#ifdef AV1_SLOTS_DUMP
    if (getenv("AV1_DBG_SLOTS")) {
        char pn[300];
        static int slots_at = -1;
        if (slots_at < 0) {
            const char *sa = getenv("AV1_DBG_SLOTS_AT");
            slots_at = sa ? atoi(sa) : -1;
        }
        int dump_now = getenv("AV1_DBG_SLOTS_DUMP") &&
                       (slots_at < 0 || d->frame_counter >= slots_at);
        for (int i = 0; i < 8 && dump_now; i++) {
            if (!d->ref[i][0] || !d->ref_valid[i]) continue;
            snprintf(pn, sizeof pn, "%s/slot_f%d.%d_%d.yuv",
                     getenv("AV1_DBG_SLOTS"), d->frame_counter, d->obu_seq, i);
            FILE *o = fopen(pn, "wb");
            if (o) {
                for (int y = 0; y < d->ref_h[i]; y++)
                    fwrite(d->ref[i][0] + (size_t)y * d->ref_y_stride[i], 1,
                           d->ref_upscaled_w[i], o);
                int cw = d->ref_upscaled_w[i] >> d->seq.subsampling_x;
                int ch = d->ref_h[i] >> d->seq.subsampling_y;
                for (int p = 1; p < 3; p++)
                    for (int y = 0; y < ch; y++)
                        fwrite(d->ref[i][p] + (size_t)y * d->ref_c_stride[i], 1,
                               cw, o);
                fclose(o);
            }
        }
        fprintf(stderr, "SLOTS f%d.%d show_existing=%d order_hints=[",
                d->frame_counter, d->obu_seq, slot);
        for (int i = 0; i < 8; i++)
            fprintf(stderr, "%s%d", i ? "," : "", d->ref_order_hint[i]);
        fprintf(stderr, "]\n");
    }
#endif
    if (slot < 0 || slot >= AV1_NUM_REF_FRAMES || !d->ref[slot][0]) return 0;

    if (d->fr.frame_type == AV1_KEY_FRAME) {
        /* load_cdfs(slot): current working ctx <- slot's saved ctx */
        d->ctx = d->frame_ctx[slot];
        av1_cdf_reset_counts(&d->ctx);
        d->order_hint = d->ref_order_hint[slot];
        /* spec 5.9.1/7.21 (show_existing of a key frame): restore the
         * current gm state from the shown slot so the 7.20 replication
         * below re-saves the correct SavedGmParams. */
        memcpy(d->fr.gm_type, d->saved_gm_type[slot],
               sizeof d->fr.gm_type);
        memcpy(d->fr.gm_params, d->saved_gm_params[slot],
               sizeof d->fr.gm_params);
        d->fr.no_global_motion = 1;
        for (int ref = AV1_LAST_FRAME; ref <= AV1_ALTREF_FRAME; ref++)
            if (d->fr.gm_type[ref]) { d->fr.no_global_motion = 0; break; }

        /* 7.20 update: replicate the shown keyframe into all refreshed
         * slots (refresh_frame_flags was set to allFrames at header
         * parse for shown keyframes). */
        for (int i = 0; i < AV1_NUM_REF_FRAMES; i++) {
            if (!((d->fr.refresh_frame_flags >> i) & 1)) continue;
            d->frame_ctx[i] = d->ctx;
            d->ref_valid[i] = 1;
            d->ref_order_hint[i] = d->ref_order_hint[slot];
            d->ref_w[i] = d->ref_w[slot];
            d->ref_h[i] = d->ref_h[slot];
            d->ref_upscaled_w[i] = d->ref_upscaled_w[slot];
            d->ref_render_w[i] = d->ref_render_w[slot];
            d->ref_render_h[i] = d->ref_render_h[slot];
            d->ref_mi_cols[i] = d->ref_mi_cols[slot];
            d->ref_mi_rows[i] = d->ref_mi_rows[slot];
            d->ref_type[i] = d->ref_type[slot];
            memcpy(d->saved_gm_type[i], d->saved_gm_type[slot],
                   sizeof d->saved_gm_type[i]);
            memcpy(d->saved_gm_params[i], d->saved_gm_params[slot],
                   sizeof d->saved_gm_params[i]);
            d->saved_grain[i] = d->saved_grain[slot];
            if (d->saved_segment_ids[i] && d->saved_segment_ids[slot]) {
                memcpy(d->saved_segment_ids[i], d->saved_segment_ids[slot],
                       (size_t)d->mi.mi_stride * d->mi.mi_rows);
                /* the copied bytes are the source's interior;
                 * tails are provably at the fill -- propagate the
                 * source's value-state mark (post-foundry-teardown
                 * decoders must not carry stale marks) */
                d->saved_seg_zero[i] = d->saved_seg_zero[slot];
            }
            if (d->buf3_on) {
                /* replicate by SHARING the shown frame's triple: the
                 * bytes are identical to the legacy slot->slot copy. */
                if (d->ref_b[i] != d->ref_b[slot]) {
                    av1_buf3_release(d, d->ref_b[i]);
                    __sync_fetch_and_add(&d->ref_b[slot]->rc, 1);
                    av1_buf3_bind_ref(d, i, d->ref_b[slot]);
                }
            } else
            if (d->ref[i][0] && d->ref[slot][0]) {
                size_t ys = (size_t)d->ref_y_stride[slot] * d->ref_alloc_h;
                size_t cs = (size_t)d->ref_c_stride[slot] * (d->ref_alloc_h / 2);
                memcpy(d->ref[i][0], d->ref[slot][0], ys);
                memcpy(d->ref[i][1], d->ref[slot][1], cs);
                memcpy(d->ref[i][2], d->ref[slot][2], cs);
            }
        }
    }

    /* Output at the STORED frame's dimensions (spec 7.18 via 7.4),
     * clipped to the caller's create-time buffer (same contract as
     * output_current_frame). */
    int w = d->ref_upscaled_w[slot];
    int h = d->ref_h[slot];
    if (w <= 0 || h <= 0) { w = d->w; h = d->h; }
    if (w > d->width) w = d->width;
    if (h > d->height) h = d->height;
    /* film grain on the shown frame: applied to a copy so the stored
     * reference planes stay pristine (spec 7.18.3 modifies OutY/U/V). */
    if (d->seq.film_grain_params_present &&
        (d->fr.grain.apply_grain || d->gout[0])) {
        if (av1_film_grain_output(d, d->ref[slot][0], d->ref[slot][1],
                                  d->ref[slot][2], d->ref_y_stride[slot],
                                  d->ref_c_stride[slot],
                                  d->ref_upscaled_w[slot],
                                  d->ref_h[slot]) == 0) {
            if (rgb_out)
            yuv420_to_rgb_seq(d, d->gout[0], d->gout[1], d->gout[2],
                              d->gout_ystride, d->gout_cstride, w, h,
                              rgb_out);
            d->out_y = d->gout[0]; d->out_u = d->gout[1];
            d->out_v = d->gout[2];
            d->out_ystride = d->gout_ystride;
            d->out_cstride = d->gout_cstride;
            d->out_w = w; d->out_h = h;
            d->last_frame_type = d->fr.frame_type;
#ifdef AV1_BLOCK_STATS
            {
                static int so_init = 0, so_at = -1;
                if (!so_init) {
                    so_init = 1;
                    const char *e = getenv("AV1_DBG_SEF_AT");
                    so_at = e ? atoi(e) : -1;
                }
                if (so_at >= 0 && d->frame_counter >= so_at)
                    fprintf(stderr, "SEFOUT fc=%d slot=%d GRAIN outY=%p "
                            "refY=%p goutY=%p\n", d->frame_counter, slot,
                            (void *)d->out_y, (void *)d->ref[slot][0],
                            (void *)d->gout[0]);
            }
#endif
            return 1;
        }
    }
    yuv420_to_rgb_seq(d, d->ref[slot][0], d->ref[slot][1],
                      d->ref[slot][2], d->ref_y_stride[slot],
                      d->ref_c_stride[slot], w, h, rgb_out);
    /* TEST-ONLY record for the oracle harness */
    d->out_y = d->ref[slot][0]; d->out_u = d->ref[slot][1];
    d->out_v = d->ref[slot][2];
    d->out_ystride = d->ref_y_stride[slot];
    d->out_cstride = d->ref_c_stride[slot];
    d->out_w = w; d->out_h = h;
    d->last_frame_type = d->fr.frame_type;
#ifdef AV1_BLOCK_STATS
    {
        static int so2_init = 0, so2_at = -1;
        if (!so2_init) {
            so2_init = 1;
            const char *e = getenv("AV1_DBG_SEF_AT");
            so2_at = e ? atoi(e) : -1;
        }
        if (so2_at >= 0 && d->frame_counter >= so2_at)
            fprintf(stderr, "SEFOUT fc=%d slot=%d DIRECT outY=%p refY=%p\n",
                    d->frame_counter, slot, (void *)d->out_y,
                    (void *)d->ref[slot][0]);
    }
#endif
    return 1;
}

/* Decode one complete frame whose header is in d->fr, from the given
 * tile-group payload. Returns 0 on success. */
#ifdef AV1_BLOCK_STATS
long av1_stat_blocks, av1_stat_inter, av1_stat_skip;
long av1_stat_comp, av1_stat_obmc, av1_stat_warp;
long av1_stat_ii, av1_stat_wedge_ii, av1_stat_wedge;
long av1_stat_palette, av1_stat_cfl, av1_stat_intrabc;
long av1_stat_seg, av1_stat_filament;
static void av1_stats_reset(void) {
    av1_stat_blocks = av1_stat_inter = av1_stat_skip = 0;
    av1_stat_comp = av1_stat_obmc = av1_stat_warp = 0;
    av1_stat_ii = av1_stat_wedge_ii = av1_stat_wedge = 0;
    av1_stat_palette = av1_stat_cfl = av1_stat_intrabc = 0;
    av1_stat_seg = av1_stat_filament = 0;
}
static void av1_stats_dump(const char *tag) {
    fprintf(stderr,
            "[stats %s] blocks=%ld inter=%ld skip=%ld comp=%ld obmc=%ld "
            "warp=%ld ii=%ld wedge_ii=%ld wedge=%ld palette=%ld cfl=%ld "
            "intrabc=%ld seg=%ld\n",
            tag, av1_stat_blocks, av1_stat_inter, av1_stat_skip,
            av1_stat_comp, av1_stat_obmc, av1_stat_warp, av1_stat_ii,
            av1_stat_wedge_ii, av1_stat_wedge, av1_stat_palette,
            av1_stat_cfl, av1_stat_intrabc, av1_stat_seg);
}
#else
static void av1_stats_reset(void) {}
static void av1_stats_dump(const char *tag) { (void)tag; }
#endif

/*: frames decoded inside the last av1dec_decode_frame
 * call (altref pyramids stack hidden frames in one mp4 sample).
 * See av1dec.h; pure observer, no decoder state touched. */
int av1dec_seq_unsupported(const av1dec_t *dec) {
    return dec ? dec->seq_unsupported : 0;
}

int av1dec_last_frames(const av1dec_t *dec) {
    return dec ? dec->frames_this_sample : 0;
}

/* ------------------------------------------------------------------ */
/* heavy-frame war: borders-only per-frame MI-grid reset. */
/*                                                                    */
/* The era reset zeroed ALL 13 mode arrays over */
/* mi_stride*(mi_rows+8) cells (~3.7MB at 1080p, every frame, on the  */
/* serial chain step). Readers audit (all sites, this tree):          */
/*  - fully written per frame before any read: ymodes, uvmodes,       */
/*    refframes, isinters, skips, skipmodes, txsizes, misizes,        */
/*    segmentids, mvs, interp_filters (every block writes its cells;  */
/*    neighbor readers are availability-gated to already-decoded      */
/*    cells inside the frame).                                        */
/*  - written only where read: intxtxsizes/txfm_types (skip-inter     */
/*    cells are never read: get_above_tx_width/height special-case    */
/*    skips&&isinters neighbors to misizes, and transform_tree runs   */
/*    only for blocks with residual -- see the read_block_tx_size     */
/*    dead-store gate in av1_tile.c), palette arrays (gated on        */
/*    palette mode), deltalf (gated on delta_lf_present).             */
/*  - cdef_idx: NOT fully rewritten per frame (only CDEF-applied      */
/*    SB quadrants); the CDEF walker must read -1 elsewhere -> its    */
/*    full -1 fill is kept.                                           */
/* The border strips (right pad columns [mi_cols,mi_stride) for all   */
/* rows, bottom rows [mi_rows,mi_rows+8)) stay zeroed: CDEF's         */
/* unguarded 2x2 skips reads at the last row/col reach them, and      */
/* they mirror the old zero's extent exactly.                         */
/* AV1_GRID_POISON=1 = proof mode: the interior is filled 0xAA        */
/* instead of being left stale -- if any never-written cell were      */
/* ever read, every gate hash moves. (cdef_idx keeps -1 either way.)  */
/* ------------------------------------------------------------------ */
int av1i_grid_poison_on(void) {
    static _Thread_local int on = -1;
    if (on < 0) on = getenv("AV1_GRID_POISON") ? 1 : 0;
    return on;
}

enum {
    GZ_YMODES = 1 << 0,  GZ_UVMODES = 1 << 1,  GZ_REFFRAMES = 1 << 2,
    GZ_ISINTERS = 1 << 3, GZ_SKIPS = 1 << 4,  GZ_SKIPMODES = 1 << 5,
    GZ_TXSIZES = 1 << 6, GZ_INTXTX = 1 << 7,  GZ_MISIZES = 1 << 8,
    GZ_SEGIDS = 1 << 9,  GZ_TXFMTYPES = 1 << 10, GZ_MVS = 1 << 11,
    GZ_INTERPF = 1 << 12, GZ_DELTALF = 1 << 13, GZ_LFDEC = 1 << 14
};

/* BISECT tool: bit set = that array KEEPS its full traditional zero
 * (bit order below). */
static unsigned av1_grid_zmask(void) {
    static _Thread_local unsigned m = 0xFFFFFFFFu;
    if (m == 0xFFFFFFFFu) {
        const char *e = getenv("AV1_GRID_ZERO_MASK");
        /* PRODUCTION DEFAULT = GZ_REFFRAMES again
 * (the discipline). 's all-per-tile default was
         * proven WRONG on the hidden-pyramid AAC repro file
         * (clean-room handle: T2; hidden pyramid frames,
         * one OBU per refresh slot): its motion-field walk reads
         * refframes cells whose wavefront zero had not landed in the
         * window between the previous frame's decode and the walk
 * -- 's frame-wide zero saw INTRA (0) there, 
         * saw the PREVIOUS frame's ref codes, and the saved motion
         * field diverged (display frame 36 onward, 63/100 frames
         * wrong; the mask bisect pinned it to refframes exactly:
         * AV1_GRID_ZERO_MASK=0x4 restores full bit-exactness). The
         * 1.12 MB/frame refframes memset returns to the chain lane;
 * mvs/isinters/misizes/cdef stay lane-parallel ( keeps
         * ~85% of its win). Bit set = that array KEEPS its full
         * traditional frame-wide zero (the bisect-tool semantics). */
        m = (e && *e) ? (unsigned)strtoul(e, NULL, 0) : GZ_REFFRAMES;
    }
    return m;
}
int av1i_mitail_want(void) {
    /* probe/A-B helper: which tail families may claim clean
     * (bit numbering matches av1dec_t.mitail_clean). Default: all.
     * BRAN_MITAIL_WANT=0x04 gates only palette_sizes[0], etc. */
    static int cached = -1;
    if (cached < 0) {
        const char *e = getenv("BRAN_MITAIL_WANT");
        cached = (e && *e) ? (int)strtoul(e, NULL, 0) : 0xFF;
    }
    return cached;
}

static void av1_grid_reset(av1_mi_grid_t *g) {
    const size_t stride = (size_t)g->mi_stride;
    const int cols = g->mi_cols, rows = g->mi_rows;
    const int rpad = g->mi_stride - g->mi_cols;
    const int poison = av1i_grid_poison_on();
    const unsigned zm = av1_grid_zmask();

    /* interior (proof mode only): rows [0,rows) full stride, 0xAA */
    if (poison) {
        #define GRD_POI(p, n) memset((p), 0xAA, (size_t)(n))
        GRD_POI(g->ymodes, stride * rows);
        GRD_POI(g->uvmodes, stride * rows);
        GRD_POI(g->refframes, stride * rows * 2);
        GRD_POI(g->isinters, stride * rows);
        GRD_POI(g->skips, stride * rows);
        GRD_POI(g->skipmodes, stride * rows);
        GRD_POI(g->txsizes, stride * rows);
        GRD_POI(g->intxtxsizes, stride * rows);
        GRD_POI(g->misizes, stride * rows);
        GRD_POI(g->lfdec, stride * rows * 2);
        GRD_POI(g->segmentids, stride * rows);
        GRD_POI(g->txfm_types, stride * rows);
        GRD_POI(g->mvs, stride * rows * 4 * sizeof(int16_t));
        GRD_POI(g->interp_filters, stride * rows * 2);
        for (int i = 0; i < 4; i++) GRD_POI(g->deltalf[i], stride * rows);
        #undef GRD_POI
    }
    /* full traditional zero for masked arrays (bisect tool); borders
     * only for the rest */
    #define GRD_ONE(p, cell, bit) do {                                    \
        uint8_t *p_ = (uint8_t *)(p);                                     \
        const size_t c_ = (size_t)cell;                                   \
        if (zm & (bit)) {                                                 \
            memset(p_, 0, stride * (size_t)(rows + 8) * c_);              \
        } else {                                                          \
            for (int r = 0; r < rows; r++)                                \
                sx_fill_x(p_ + (size_t)r * stride * c_ + (size_t)cols * c_,\
                          0, (size_t)rpad * c_);                             \
            for (int r = rows; r < rows + 8; r++)                         \
                sx_fill_x(p_ + (size_t)r * stride * c_, 0, stride * c_);     \
        }                                                                 \
    } while (0)
    GRD_ONE(g->ymodes, 1, GZ_YMODES);
    GRD_ONE(g->uvmodes, 1, GZ_UVMODES);
    GRD_ONE(g->skips, 1, GZ_SKIPS);
    GRD_ONE(g->skipmodes, 1, GZ_SKIPMODES);
    GRD_ONE(g->txsizes, 1, GZ_TXSIZES);
    GRD_ONE(g->intxtxsizes, 1, GZ_INTXTX);
    /* the arrays (refframes, isinters, misizes,
     * mvs) and the cdef anchors NO LONGER get a frame-wide zero here.
     * The 4K census put this block at ~7.3 MB of memset per frame,
     * ALL of it serialized on the chain lane before tile dispatch,
     * and it evicted every lane's freshly warmed L2 right before the
     * decode wavefront needed it. The zeroing now rides the tile's
     * decode wavefront (grid_zero_advance in av1_tile.c, called from
     * decode_tile's SB loop): each lane zeroes its OWN tile's span
     * in [r, r+64) row blocks that stay >= 48 rows ahead of the
 * scan_col below-left reach (bounded at +16 rows; see the 
     * proof in av1_tile.c). Equivalence: every within-frame reader
     * of these four arrays is either tile-clamped by is_inside,
     * reads cells already decoded this frame (raster order), or
     * reads the below-left window -- all strictly inside the current
     * tile, so a zero that lands before the tile's first reader of a
     * cell is indistinguishable from the old frame-wide zero; the
     * post-frame mfwalk reads only [0, stride*rows), whose every
     * cell is zeroed-or-written by exactly one tile's wavefront.
     * GRD_ONE below keeps the BORDER state (rpad + guard rows) as
     * zero for these arrays exactly as the full memsets left it.
     * cdef_idx anchors get their -1 at tile start in the same
     * wavefront (error-tile anchors see -1 either way). The bisect
     * zmask still forces the full traditional zero per-array. */
    GRD_ONE(g->refframes, 2, GZ_REFFRAMES);
    GRD_ONE(g->isinters, 1, GZ_ISINTERS);
    GRD_ONE(g->misizes, 1, GZ_MISIZES);
    GRD_ONE(g->lfdec, 2, GZ_LFDEC);
    GRD_ONE(g->segmentids, 1, GZ_SEGIDS);
    GRD_ONE(g->txfm_types, 1, GZ_TXFMTYPES);
    GRD_ONE(g->mvs, 4 * sizeof(int16_t), GZ_MVS);
    GRD_ONE(g->interp_filters, 2, GZ_INTERPF);
    for (int i = 0; i < 4; i++) GRD_ONE(g->deltalf[i], 1, GZ_DELTALF);
    #undef GRD_ONE
    /* cdef_idx: anchors filled -1 per-tile by the wavefront in
     * decode_tile (readers are anchor-only: read_cdef's -1 check and
     * cdef_row's baseR/baseC lookups, both on the 16-mi grid; every
     * reachable anchor is clear_cdef-reset before its reader in any
     * non-error path, and the tile-start fill reproduces the old
     * full -1 for error tiles). */
}

/* the wedge watchdog's decoder-side progress. Written
 * by decode_one_frame (stage) and decode_tile (SB counter + row);
 * read by av1ff_dbg_state (the audio thread's 1Hz FFSTATE line).
 * The / wedge: the post-jump coordinator decode never
 * returns; these tell WHICH stage and WHICH SB row it died in. */
volatile int g_av1_stage;      /* 1=alloc 2=precdf 3=tile 4=lf 5=wrapup */
volatile long g_av1_progress; /* SB decode counter (monotonic) */
volatile int g_av1_row;         /* current SB row (MiRow units) */
volatile int g_av1_pkt;        /* frame_counter.obu_seq at entry */
volatile int g_av1_site;        /* the inner decode site tag
                                 * (av1_tile.c: 30=coeffs 31=golomb
                                 * 32=subexp 33=partition 34=txsize
                                 * 40=rt_help 41=lf-claim 42=lf-quiesce
                                 * 43=lf-help) */
volatile long g_av1_tid;        /* the thread running the
                                 * (suspected-stuck) decode -- Win32 tid
                                 * via GetCurrentThreadId at entry */
/* THE WEDGE WATCHDOG. The / rapid-seek wedge is a
 * post-jump entropy desync: the coordinator fallback's decode (and the
 * recon/filter work its task logs feed) enters a state no bounded
 * loop ever exits -- observed live as two threads at 53% CPU inside
 * rt_help / av1_lf_board_help_all for minutes (all foundry locks
 * free, lane hearts frozen, the video thread never returning). No
 * single inner loop is provably the culprit; the CLASS is "garbage
 * state makes some loop spin forever". The kill is progress-based and
 * thread-agnostic: every decode work unit (SB row, replayed recon
 * task, completed filter job) stamps g_av1_progress_ms; the helper/
 * driver loops compare it against a wallclock deadline. Fifteen
 * seconds with ZERO progress from ANY thread is a wedge by
 * definition (legit 1080p units are ms-scale even on the wine rig;
 * 4K stress worst-cases ~2s) -- every instrumented loop then bails
 * through its error exit, the corrupt-packet semantics ERR the node,
 * and playback continues (the exact concealment class rides).
 * BRAN_AV1_DEADLINE_MS pins the budget; 0 disarms the watchdog (the
 * negative-control gate). */
volatile long long g_av1_progress_ms;  /* last progress stamp, ms */
volatile long long g_av1_deadline_ms = -1;   /* budget; -1 = env-lazy,
                                               * <=0 = disarmed */
/* set by the player's grind thread around its entropy decodes
 * (see av1_progress_stamp). */
_Thread_local int av1_ent_tls_no_stamp;
#ifdef _WIN32
/* same discipline as av1dec_yield_thread above -- no windows.h
 * in every TU; declare the two kernel32 calls. */
extern unsigned long long GetTickCount64(void);
extern unsigned long GetCurrentThreadId(void);
#endif

long long av1_progress_now_ms(void) {
#ifdef _WIN32
    /* GetTickCount64, not QPC -- this runs per decode work
     * unit; ms resolution is plenty for a 2.5-10s budget and the
     * tick read is a memory load (QPC + the frequency query are
     * far hotter in the block loop). */
    return (long long)GetTickCount64();
#else
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (long long)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
#endif
}

void av1_progress_stamp(void) {
    /* entropy-grind decodes run on the player's grind thread;
     * their stamps must not feed the display pipeline's wedge
     * watchdog (a stalled grind would keep the clock alive and mask
     * a real video-thread wedge, and a stalled VIDEO thread would be
     * masked by a healthy grind). The grind thread's liveness is
     * watched by the player's own pass deadline instead. */
    if (av1_ent_tls_no_stamp) return;
    g_av1_progress_ms = av1_progress_now_ms();
}

int av1_progress_dead(void) {
    if (g_av1_deadline_ms < 0) {
        const char *e = getenv("BRAN_AV1_DEADLINE_MS");
        g_av1_deadline_ms = (e && *e) ? atoll(e) : 10000;
    }
    if (g_av1_deadline_ms <= 0) return 0;   /* disarmed (neg control) */
    if (g_av1_progress_ms == 0) {   /* no unit ran yet: start the clock */
        g_av1_progress_ms = av1_progress_now_ms();
        return 0;
    }
    if (av1_progress_now_ms() - g_av1_progress_ms > g_av1_deadline_ms) {
        /* class field witness (bounded): a healthy stream never
         * fires this -- one line per process names the stall's age. */
        static volatile long fired_once;
        if (__sync_fetch_and_add(&fired_once, 1) == 0)
            fprintf(stderr, "FF WATCHDOG age=%lldms dl=%lld"
                    "(decode stall witness)\n",
                    (long long)(av1_progress_now_ms() - g_av1_progress_ms),
                    (long long)g_av1_deadline_ms);
        return 1;
    }
    return 0;
}

static int decode_one_frame(av1dec_t *d, const uint8_t *tg_data, int tg_size) {
    d->obu_seq++;
    d->frames_this_sample++;   /*: altref pyramids
     * pack multiple hidden frame decodes into ONE mp4 sample; the
     * on-box [DECODE] log prints this so a '284ms frame' can be
     * read as '5 frames x ~57ms' instead of one mystery spike. */
#ifdef _WIN32
    g_av1_tid = (long)GetCurrentThreadId();
#endif
#ifdef AV1_STAGETIME
    /* main-thread stage walls for this OBU ( overlap design
     * work): alloc / precdf / tile / postfilter / wrapup. Off by
     * default; AV1_STAGETIME=1 at runtime + compiled with
     * -DAV1_STAGETIME. */
    static int st_on = -1;
    if (st_on < 0) {
        const char *se = getenv("AV1_STAGETIME");
#ifdef BRAN_TELEM
        /* telemetry builds always take the marks (they feed the
         * stage buckets); the stderr STAGE line stays env-gated. */
        st_on = 1;
        (void)se;
#else
        st_on = se ? 1 : 0;
#endif
    }
    double st_mark[6] = { 0 };
#if defined(_WIN32)
    LARGE_INTEGER st_c, st_f;
    if (st_on) QueryPerformanceFrequency(&st_f);
#define ST_MARK(i) do { if (st_on) { \
    QueryPerformanceCounter(&st_c); \
    st_mark[i] = (double)st_c.QuadPart * 1000.0 / (double)st_f.QuadPart; } } while (0)
#else
    struct timespec st_ts;
#define ST_MARK(i) do { if (st_on) { \
    clock_gettime(CLOCK_MONOTONIC, &st_ts); \
    st_mark[i] = st_ts.tv_sec * 1000.0 + st_ts.tv_nsec / 1e6; } } while (0)
#endif
    ST_MARK(0);
#endif
#ifdef AV1_PRED_DUMP
    if (getenv("AV1_DBG_OBU")) {
        fprintf(stderr, "OBUFRAME pkt=%d.%d show=%d type=%d qidx=%d oh=%d "
                "refresh=%02x w=%d h=%d ducdf=%d dfeuc=%d prim=%d\n",
                d->frame_counter, d->obu_seq, d->fr.show_frame, d->fr.frame_type,
                d->fr.base_q_idx, d->fr.order_hint, d->fr.refresh_frame_flags,
                d->fr.frame_width, d->fr.frame_height, d->fr.disable_cdf_update,
                d->fr.disable_frame_end_update_cdf, d->fr.primary_ref_frame);
        if (d->fr.uses_lr) {
            for (int p = 0; p < 3; p++) {
                if (!d->lr_units[p] || !d->lr_unit_cols[p]) continue;
                int cnt[5] = { 0 };
                int firstw0[3] = { 0, 0, 0 }, firstset = -1,
                    firstxqd[2] = { 0, 0 };
                for (int r = 0; r < d->lr_unit_rows[p]; r++)
                    for (int c = 0; c < d->lr_unit_cols[p]; c++) {
                        av1_lr_unit_t *u = &d->lr_units[p][
                            r * d->lr_unit_cols[p] + c];
                        cnt[u->type]++;
                        if (u->type && firstset < 0) {
                            firstset = u->sgr_set;
                            firstxqd[0] = u->xqd[0];
                            firstxqd[1] = u->xqd[1];
                            firstw0[0] = u->wiener[0][0];
                            firstw0[1] = u->wiener[0][1];
                            firstw0[2] = u->wiener[0][2];
                        }
                    }
                fprintf(stderr, "  LR plane %d units %dx%d: NONE=%d "
                        "WIENER=%d SGR=%d first(set=%d xqd=%d,%d w=%d,%d,%d)"
                        "\n", p, d->lr_unit_rows[p], d->lr_unit_cols[p],
                        cnt[0], cnt[3], cnt[4], firstset, firstxqd[0],
                        firstxqd[1], firstw0[0], firstw0[1], firstw0[2]);
                if (getenv("AV1_DBG_LRU")) {
                    for (int r = 0; r < d->lr_unit_rows[p]; r++)
                        for (int c = 0; c < d->lr_unit_cols[p]; c++) {
                            av1_lr_unit_t *u = &d->lr_units[p][
                                r * d->lr_unit_cols[p] + c];
                            if (!u->type) continue;
                            fprintf(stderr, "LRU %d %d %d %d set=%d "
                                    "xqd=%d,%d w=%d,%d,%d|%d,%d,%d "
                                    "usize=%d\n", p, r, c, u->type,
                                    u->sgr_set, u->xqd[0], u->xqd[1],
                                    u->wiener[0][0], u->wiener[0][1],
                                    u->wiener[0][2], u->wiener[1][0],
                                    u->wiener[1][1], u->wiener[1][2],
                                    d->fr.lr_size[p]);
                        }
                }
            }
        }
        fprintf(stderr, "  CDEF damp=%d bits=%d yPri0=%d ySec0=%d "
                "uvPri0=%d uvSec0=%d lf=%d,%d,%d,%d\n",
                d->fr.cdef_damping, d->fr.cdef_bits,
                d->fr.cdef_y_pri[0], d->fr.cdef_y_sec[0],
                d->fr.cdef_uv_pri[0], d->fr.cdef_uv_sec[0],
                d->fr.loop_filter_level[0], d->fr.loop_filter_level[1],
                d->fr.loop_filter_level[2], d->fr.loop_filter_level[3]);
        fprintf(stderr, "  REFS orderHints:");
        for (int i = 0; i < 8; i++)
            fprintf(stderr, " s%d=%d", i, d->ref_order_hint[i]);
        fprintf(stderr, "\n  REFS frame_idx:");
        for (int i = 0; i < AV1_REFS_PER_FRAME; i++)
            fprintf(stderr, " L%d->s%d", i, d->fr.ref_frame_idx[i]);
        fprintf(stderr, "\n");
    }
#endif
    av1_stats_reset();
    /* geometry + allocation */
    AV1_PROF_ENTER(AV1_PROF_ALLOC);
    g_av1_stage = 1;
    g_av1_pkt = d->frame_counter * 16 + (d->obu_seq & 15);
    /* the grind pass tracks geometry drift -- an install into
     * the live bank is only meaningful if every frame of the pass
     * kept the anchor geometry (the saved arrays + strides are sized
     * for it; a shift means the caller must fall back to the exact
     * grind, which handles geometry changes natively through the
     * foundry flush path). ff_bank_w/h is the foundry coordinator's
     * field -- the grind decoder borrows it as its pass anchor (it
     * never runs a chain step). */
    if (d->entropy_only) {
        if (!d->ff_bank_w) {
            d->ff_bank_w = d->fr.frame_width;
            d->ff_bank_h = d->fr.frame_height;
        } else if (d->fr.frame_width != d->ff_bank_w ||
                   d->fr.frame_height != d->ff_bank_h) {
            d->ent_geom_shift = 1;
        }
    }
    if (av1_alloc_frame(d, d->fr.frame_width, d->fr.frame_height) != 0) {
#ifdef AV1_PRED_DUMP
        fprintf(stderr, "DBGFAIL pkt=%d.%d alloc_frame w=%d h=%d\n",
                d->frame_counter, d->obu_seq, d->fr.frame_width,
                d->fr.frame_height);
#endif
        return -1;
    }
    if (av1_alloc_refs(d, d->fr.frame_width, d->fr.frame_height) != 0) {
#ifdef AV1_PRED_DUMP
        fprintf(stderr, "DBGFAIL pkt=%d.%d alloc_refs\n",
                d->frame_counter, d->obu_seq);
#endif
        return -1;
    }
#ifdef AV1_STAGETIME
    ST_MARK(1);
#endif
    AV1_PROF_LEAVE();
    d->mi.mi_cols = d->fr.mi_cols;
    d->mi.mi_rows = d->fr.mi_rows;

    /* CDF setup for this frame */
    AV1_PROF_ENTER(AV1_PROF_CDF);
    g_av1_stage = 2;
    if (d->fr.need_cdf_init) {
        int qctx = d->fr.base_q_idx <= 20 ? 0 :
                   d->fr.base_q_idx <= 60 ? 1 :
                   d->fr.base_q_idx <= 120 ? 2 : 3;
        if (getenv("AV1_FORCE_QCTX")) qctx = atoi(getenv("AV1_FORCE_QCTX"));
        av1_cdf_init_defaults(&d->ctx, qctx);
    } else {
        int ctxSlot = d->fr.ref_frame_idx[d->fr.primary_ref_frame];
        d->ctx = d->frame_ctx[ctxSlot];
        av1_cdf_reset_counts(&d->ctx);
    }
    AV1_PROF_LEAVE();

    /* reset MI-grid per frame: borders-only (see av1_grid_reset) */
    AV1_PROF_ENTER(AV1_PROF_GRID);
    {
        d->lfpack.on = 0;   /* stale list guard (lfpipe reads during decode) */
        av1_grid_reset(&d->mi);
        /* mitail gating: fold the frame's dirt into the
         * clean mask for the NEXT frame (poison-proof mode keeps
 * clean=0 so the untouched-cell proof sees every fill;
         * the GZ bisect masks only re-zero, which re-fills are
         * always safe against). */
        {
            extern int av1i_mitail_want(void);
            d->mi.mitail_clean = av1i_grid_poison_on()
                                     ? 0
                                     : (uint8_t)(~d->mi.mitail_dirt &
                                                 av1i_mitail_want());
        }
        d->mi.mitail_dirt = 0;
    }
    AV1_PROF_LEAVE();

#ifdef AV1_BLOCK_STATS
    {
        extern int av1_trace_syms;
        if (av1_trace_syms) {
        fprintf(stderr,
            "HDRDUMP base_q=%d dqYdc=%d dqUdc=%d dqUac=%d dqVdc=%d dqVac=%d "
            "dq_pres=%d dq_res=%d dlf_pres=%d dlf_res=%d dlf_multi=%d "
            "cdef_bits=%d cdef_damp=%d intrabc=%d seg=%d segpre=%d segpreskip=%d "
            "txmode=%d redtx=%d lossless=%d alllossless=%d "
            "eief=%d efi=%d lfdelta=%d primref=%d screen=%d "
            "lfl0=%d lfl1=%d lfl2=%d lfl3=%d sharp=%d "
            "uses_lr=%d lr_type=%d,%d,%d lrshift=%d uvshift=%d "
            "w=%d h=%d orderhint=%d frametype=%d\n",
            d->fr.base_q_idx, d->fr.delta_q_y_dc, d->fr.delta_q_u_dc,
            d->fr.delta_q_u_ac, d->fr.delta_q_v_dc, d->fr.delta_q_v_ac,
            d->fr.delta_q_present, d->fr.delta_q_res,
            d->fr.delta_lf_present, d->fr.delta_lf_res, d->fr.delta_lf_multi,
            d->fr.cdef_bits, d->fr.cdef_damping, d->fr.allow_intrabc,
            d->fr.segmentation_enabled, 0, d->fr.seg_id_pre_skip,
            d->fr.tx_mode, d->fr.reduced_tx_set,
            d->fr.coded_lossless, d->fr.all_lossless,
            d->seq.enable_intra_edge_filter, d->seq.enable_filter_intra,
            d->fr.loop_filter_delta_enabled, d->fr.primary_ref_frame,
            d->fr.allow_screen_content_tools,
            d->fr.loop_filter_level[0], d->fr.loop_filter_level[1],
            d->fr.loop_filter_level[2], d->fr.loop_filter_level[3],
            d->fr.loop_filter_sharpness,
            d->fr.uses_lr, d->fr.lr_type[0], d->fr.lr_type[1],
            d->fr.lr_type[2], d->fr.lr_unit_shift, d->fr.lr_uv_shift,
            d->fr.frame_width, d->fr.frame_height, d->fr.order_hint,
            d->fr.frame_type);
        fprintf(stderr, "HPDUMP fc=%d obu=%d oh=%d hp=%d fimv=%d\n",
                d->frame_counter, d->obu_seq, d->fr.order_hint,
                d->fr.allow_high_precision_mv, d->fr.force_integer_mv);
        }
    }
#endif

    /* motion field estimation (spec 7.9, invoked after the uncompressed
     * header when use_ref_frame_mvs is read) */
#ifdef AV1_BLKDBG
    if (getenv("AV1_WALK_PARAMS"))
        fprintf(stderr,
                "WALKPARAMS mi=%dx%d sb128=%d ss=%d,%d baseq=%d "
                "dqy_dc=%d dqu_dc=%d dqu_ac=%d dqv_dc=%d dqv_ac=%d "
                "dqp=%d dqr=%d txmode=%d rtxset=%d refsel=%d "
                "emc=%d eii=%d edf=%d ewm=%d mms=%d ahp=%d fim=%d "
                "urm=%d interp=%d prim=%d dcdf=%d oh=%d dfeuc=%d "
                "slf=%d signbias=%d,%d,%d,%d,%d,%d,%d gmtype=%d,%d,%d,%d,%d,%d,%d\n",
                d->mi.mi_cols, d->mi.mi_rows, d->seq.use_128x128_superblock,
                d->seq.subsampling_x, d->seq.subsampling_y, d->fr.base_q_idx,
                d->fr.delta_q_y_dc, d->fr.delta_q_u_dc, d->fr.delta_q_u_ac,
                d->fr.delta_q_v_dc, d->fr.delta_q_v_ac, d->fr.delta_q_present,
                d->fr.delta_q_res, d->fr.tx_mode, d->fr.reduced_tx_set,
                d->fr.reference_select, d->seq.enable_masked_compound,
                d->seq.enable_interintra_compound, d->seq.enable_dual_filter,
                d->seq.enable_warped_motion, d->fr.is_motion_mode_switchable,
                d->fr.allow_high_precision_mv, d->fr.force_integer_mv,
                d->fr.use_ref_frame_mvs, d->fr.interpolation_filter,
                d->fr.primary_ref_frame, d->fr.disable_cdf_update, d->fr.order_hint,
                d->fr.disable_frame_end_update_cdf,
                d->fr.allow_screen_content_tools,
                av1_get_sign_bias(d,1), av1_get_sign_bias(d,2), av1_get_sign_bias(d,3),
                av1_get_sign_bias(d,4), av1_get_sign_bias(d,5), av1_get_sign_bias(d,6),
                av1_get_sign_bias(d,7),
                d->fr.gm_type[1], d->fr.gm_type[2], d->fr.gm_type[3], d->fr.gm_type[4],
                d->fr.gm_type[5], d->fr.gm_type[6], d->fr.gm_type[7]);
#endif
    if (d->fr.use_ref_frame_mvs) {
#ifdef BRAN_TELEM
        /* LOG2: est wall + mfmv cell census for the SYNC path
         * (the foundry chain step wraps its own copy below). */
        d->cen_mfmv = 0;
        int64_t bt_e0 = av1_bt_now_us();
        av1_motion_field_estimation(d);
        av1_bt_add(BT_EST, av1_bt_now_us() - bt_e0, d->bt_sample);
        if (d->bt_sample >= 0 && d->cen_mfmv)
            av1_bt_census(d->bt_sample, 0, 0, d->cen_mfmv);
#else
        av1_motion_field_estimation(d);
#endif
    }
#ifdef AV1_STAGETIME
    ST_MARK(2);
#endif

#ifdef AV1_BLOCK_STATS
    if (getenv("AV1_SLOTLIST_DUMP")) {
        static int sd_ctr = 0;
        static int sd_from = -1;
        if (sd_from < 0) {
            const char *sfs = getenv("AV1_SLOTS_FROM");
            sd_from = sfs ? atoi(sfs) : 0;
        }
        if (sd_ctr >= sd_from) {
            char pn[256];
            for (int sl = 0; sl < 8; sl++) {
                snprintf(pn, sizeof pn, "%s/slot_%03d_%d.yuv",
                         getenv("AV1_SLOTLIST_DUMP"), sd_ctr, sl);
                FILE *sf = fopen(pn, "wb");
                if (sf && d->ref_valid[sl]) {
                    int rw = d->ref_w[sl], rh = d->ref_h[sl];
                    for (int i = 0; i < rh; i++)
                        fwrite(d->ref[sl][0] + (size_t)i * d->ref_y_stride[sl],
                               1, rw, sf);
                }
                if (sf) fclose(sf);
            }
        }
        sd_ctr++;
    }
#endif
    d->have_update_ctx = 0;
    if (getenv("FF_CURHASH")) {
        extern unsigned long long av1_ff_refhash(const uint8_t *, int);
        size_t ys = (size_t)d->y_stride * d->buf_h;
        unsigned long long dh = 1469598103934665603ULL;
        for (size_t i = 0; i < ys; i++) {
            dh ^= d->cur[0][i]; dh *= 1099511628211ULL;
        }
        fprintf(stderr, "CURPRE f=%d.%d dense=%016llx fr=%016llx "
                "seq=%016llx prevseg=%016llx\n",
                d->frame_counter, d->obu_seq, dh,
                av1_ff_refhash((const uint8_t *)&d->fr, (int)sizeof(d->fr)),
                av1_ff_refhash((const uint8_t *)&d->seq, (int)sizeof(d->seq)),
                d->prev_segment_ids ?
                    av1_ff_refhash(d->prev_segment_ids, 4096) : 0);
    }
    if (getenv("FF_CURHASH")) {
        extern unsigned long long av1_ff_refhash(const uint8_t *, int);
        size_t nmi = (size_t)d->mi.mi_stride * (d->mi.mi_rows + 8);
        fprintf(stderr, "PRETILE f=%d.%d grid=%016llx mvs=%016llx "
                "ctx=%016llx tilectx=%016llx saved=%016llx mfmv=%016llx\n",
                d->frame_counter, d->obu_seq,
                av1_ff_refhash(d->mi.ymodes, (int)nmi),
                av1_ff_refhash((const uint8_t *)d->mi.mvs, (int)(nmi*8)),
                av1_ff_refhash((const uint8_t *)&d->ctx,
                               (int)sizeof(d->ctx)),
                av1_ff_refhash((const uint8_t *)&d->tile_ctx,
                               (int)sizeof(d->tile_ctx)),
                av1_ff_refhash((const uint8_t *)d->saved_segment_ids[0],
                               4096),
                d->mfmv ? av1_ff_refhash((const uint8_t *)d->mfmv,
                                         4096) : 0);
    }
    if (getenv("FF_ZEROCUR")) {
        size_t ys = (size_t)d->y_stride * d->buf_h;
        size_t cs = (size_t)d->c_stride * (d->buf_h / 2);
        if (d->cur[0]) memset(d->cur[0], 0, ys);
        if (d->cur[1]) memset(d->cur[1], 0, cs);
        if (d->cur[2]) memset(d->cur[2], 0, cs);
    }
    if (getenv("FF_REFDEBUG")) {
        extern unsigned long long av1_ff_refhash(const uint8_t *, int);
        fprintf(stderr, "TGHASH f=%d.%d sz=%d h=%016llx first=%02x%02x%02x%02x\n",
                d->frame_counter, d->obu_seq, tg_size,
                av1_ff_refhash(tg_data, tg_size),
                tg_data[0], tg_data[1], tg_data[2], tg_data[3]);
    }
    if (getenv("FF_REFDEBUG")) {
        extern unsigned long long av1_ff_refhash(const uint8_t *, int);
        size_t rys = (size_t)d->y_stride * d->buf_h;
        fprintf(stderr, "REF f=%d.%d r0=%llx r1=%llx r2=%llx r3=%llx "
                "st=%d/%d dim=%dx%d valid=%d%d%d%d%d%d%d%d\n",
                d->frame_counter, d->obu_seq,
                av1_ff_refhash(d->ref[0][0], (int)rys),
                av1_ff_refhash(d->ref[1][0], (int)rys),
                av1_ff_refhash(d->ref[2][0], (int)rys),
                av1_ff_refhash(d->ref[3][0], (int)rys),
                d->ref_y_stride[0], d->ref_c_stride[0],
                d->ref_w[0], d->ref_h[0],
                d->ref_valid[0], d->ref_valid[1], d->ref_valid[2],
                d->ref_valid[3], d->ref_valid[4], d->ref_valid[5],
                d->ref_valid[6], d->ref_valid[7]);
    }
    AV1_PROF_ENTER(AV1_PROF_TILE);
    g_av1_stage = 3;
    g_av1_row = -1;
    if (av1_decode_tile_group(d, tg_data, tg_size) != 0) {
#ifdef AV1_PRED_DUMP
        fprintf(stderr, "DBGFAIL pkt=%d.%d tile_group tg_size=%d oh=%d "
                "type=%d tiles=%dx%d\n", d->frame_counter, d->obu_seq,
                tg_size, d->fr.order_hint, d->fr.frame_type, d->fr.tile_cols,
                d->fr.tile_rows);
#endif
        return -1;
    }
    AV1_PROF_LEAVE();
#ifdef AV1_STAGETIME
    ST_MARK(3);
#endif
    if (getenv("FF_CURHASH")) {
        extern unsigned long long av1_ff_refhash(const uint8_t *, int);
        size_t ys = (size_t)d->y_stride * d->buf_h;
        fprintf(stderr, "CURTILE f=%d.%d h=%016llx\n",
                d->frame_counter, d->obu_seq,
                av1_ff_refhash(d->cur[0], (int)ys));
    }
#ifdef AV1_BLOCK_STATS
    {
        extern int av1_dump_tx_blocks;
        if (av1_dump_tx_blocks && d->frame_counter == 1) {
            FILE *df = fopen("/tmp/tile_real.bin", "wb");
            if (df) { fwrite(tg_data, 1, tg_size, df); fclose(df); }
            fprintf(stderr, "TILEDUMP tg_size=%d\n", tg_size);
        }
    }
#endif

    /* in-loop filters (deblock + CDEF) */
    g_av1_stage = 4;
#ifdef AV1_PREFILTER_DUMP
    if (getenv("AV1_PREFILTER_DUMP")) {
        char pn[256];
        snprintf(pn, sizeof pn, "%s/pref_%04d_%d.yuv", getenv("AV1_PREFILTER_DUMP"),
                 d->frame_counter - 1, d->obu_seq);
        FILE *pf = fopen(pn, "wb");
        if (pf) {
            for (int i = 0; i < d->fr.frame_height; i++)
                fwrite(d->cur[0] + (size_t)i * d->y_stride, 1,
                       d->fr.frame_width, pf);
            int cw = d->fr.frame_width >> d->seq.subsampling_x;
            int ch = d->fr.frame_height >> d->seq.subsampling_y;
            for (int p = 1; p < d->planes && p < 3; p++)
                for (int i = 0; i < ch; i++)
                    fwrite(d->cur[p] + (size_t)i * d->c_stride, 1, cw, pf);
            fclose(pf);
        }
    }
#endif
    /* entropy-grind frames skip every pixel-domain
     * filter -- deblock/CDEF/LR only touch d->cur (never read by a
     * symbol path), and the pass's output is the state, not the
     * picture. THE CRITICAL HALF of this gate: av1_apply_loop_filters
     * dispatches through the PROCESS-GLOBAL LF worker pool
     * (g_lfpool.cur points at a job descriptor on the CALLER's
     * stack), and the pool is single-dispatcher by design -- a
     * grind-thread dispatch concurrent with the video thread's
     * tore the two stack jobs through the same g_lfpool.cur and
     * produced the rapid-seek corruption + the foundry-off
     * post-reset crash (ASAN: stack-use-after-return in
     * lf_run_jobs_worker). */
    if (!d->entropy_only)
        av1_apply_loop_filters(d);
#ifdef AV1_STAGETIME
    ST_MARK(4);
#endif
#ifdef AV1_BLOCK_STATS
    if (getenv("AV1_DUMP_ALLFRAMES")) {
        char pn[128];
        static int allf_ctr = 0;
        snprintf(pn, sizeof pn, "%s/ourall_%04d.yuv", getenv("AV1_DUMP_ALLFRAMES"),
                 allf_ctr);
        allf_ctr++;
        FILE *fo = fopen(pn, "wb");
        if (fo) {
            const int w = d->fr.upscaled_width, hh = d->fr.frame_height;
            for (int i = 0; i < hh; i++)
                fwrite(d->cur[0] + (size_t)i * d->y_stride, 1, w, fo);
            for (int p = 1; p < 3; p++)
                for (int i = 0; i < (hh + 1) / 2; i++)
                    fwrite(d->cur[p] + (size_t)i * d->c_stride, 1, (w + 1) / 2, fo);
            fclose(fo);
        }
    }
#endif

    /* CDF end-of-frame update + reference store update (7.20) */
#ifdef AV1_PRED_DUMP
    if (getenv("AV1_DBG_FLAT") &&
        d->frame_counter <= atoi(getenv("AV1_DBG_FLAT"))) {
        /* per-frame output flatness (hidden frames should stay flat while
         * the SOSORRY lead-in is black) */
        int pmin = 255, pmax = 0; long psum = 0;
        for (int i = 0; i < d->fr.frame_height; i++) {
            const uint8_t *rp = d->cur[0] + (size_t)i * d->y_stride;
            for (int j = 0; j < d->fr.frame_width; j++) {
                int v = rp[j];
                if (v < pmin) pmin = v;
                if (v > pmax) pmax = v;
                psum += v;
            }
        }
        fprintf(stderr, "FLAT pkt=%d.%d oh=%d show=%d Y min/max/mean=%d/%d/%ld"
                " gm=%d,%d,%d,%d,%d,%d,%d urm=%d prim=%d\n",
                d->frame_counter, d->obu_seq, d->fr.order_hint, d->fr.show_frame,
                pmin, pmax, psum / ((long)d->fr.frame_width * d->fr.frame_height),
                d->fr.gm_type[1], d->fr.gm_type[2], d->fr.gm_type[3],
                d->fr.gm_type[4], d->fr.gm_type[5], d->fr.gm_type[6],
                d->fr.gm_type[7], d->fr.use_ref_frame_mvs,
                d->fr.primary_ref_frame);
        const char *tdd = getenv("AV1_DBG_TUDUMP");
        if (tdd) {
            char path[512];
            snprintf(path, sizeof path, "%s/tu_%d_%d_p%d_o%d.yuv", tdd,
                     d->frame_counter, d->obu_seq, d->fr.show_frame,
                     d->fr.order_hint);
            FILE *o = fopen(path, "wb");
            if (o) {
                int fw = d->fr.frame_width, fh_ = d->fr.frame_height;
                int cw = (fw + d->seq.subsampling_x) >> d->seq.subsampling_x;
                int ch = (fh_ + d->seq.subsampling_y) >> d->seq.subsampling_y;
                for (int i = 0; i < fh_; i++)
                    fwrite(d->cur[0] + (size_t)i * d->y_stride, 1, fw, o);
                for (int p = 1; p < 3; p++)
                    for (int i = 0; i < ch; i++)
                        fwrite(d->cur[p] + (size_t)i * d->c_stride, 1, cw, o);
                fclose(o);
            }
        }
    }
#endif
    AV1_PROF_ENTER(AV1_PROF_WRAPUP);
    g_av1_stage = 5;
    decode_frame_wrapup(d);
    AV1_PROF_LEAVE();
#ifdef AV1_STAGETIME
    ST_MARK(5);
#ifdef BRAN_TELEM
    /* feed the shared stage buckets. Mapping for the SYNC/
     * coordinator flows (the foundry pipeline times its own phases
     * at its call sites): alloc+precdf -> CHAIN (serial header work),
     * tile -> P1 (entropy+recon fused in the sequential flow),
     * wrap -> WRAP. `post` (loop filters) is measured precisely by
     * the av1_filter.c DEBLOCK/CDEF/LR sub-marks instead. */
    if (st_on) {
        int bt_s = d->bt_sample;
        av1_bt_add(BT_CHAIN, (int64_t)((st_mark[2] - st_mark[0]) * 1000.0),
                   bt_s);
        av1_bt_add(BT_P1, (int64_t)((st_mark[3] - st_mark[2]) * 1000.0),
                   bt_s);
        av1_bt_add(BT_WRAP, (int64_t)((st_mark[5] - st_mark[4]) * 1000.0),
                   bt_s);
    }
#endif
    if (st_on) {
        double alloc = st_mark[1] - st_mark[0], precdf = st_mark[2] - st_mark[1],
               tile = st_mark[3] - st_mark[2], post = st_mark[4] - st_mark[3],
               wrap = st_mark[5] - st_mark[4];
        if (getenv("AV1_STAGETIME"))
        fprintf(stderr,
                "STAGE pkt=%d.%d alloc=%.2f precdf=%.2f tile=%.2f "
                "post=%.2f wrap=%.2f tot=%.2f\n",
                d->frame_counter, d->obu_seq, alloc, precdf, tile, post,
                wrap, st_mark[5] - st_mark[0]);
    }
#endif
#ifdef AV1_SUBFRAME_DUMP
    if (getenv("AV1_SUBFRAME_DUMP")) {
        char pn[300];
        snprintf(pn, sizeof pn, "%s/sub_%04d_%d.yuv",
                 getenv("AV1_SUBFRAME_DUMP"), d->frame_counter - 1, d->obu_seq);
        FILE *sf = fopen(pn, "wb");
        if (sf) {
            for (int i = 0; i < d->fr.frame_height; i++)
                fwrite(d->cur[0] + (size_t)i * d->y_stride, 1,
                       d->fr.frame_width, sf);
            int cw = d->fr.frame_width >> d->seq.subsampling_x;
            int ch = d->fr.frame_height >> d->seq.subsampling_y;
            for (int p = 1; p < d->planes && p < 3; p++)
                for (int i = 0; i < ch; i++)
                    fwrite(d->cur[p] + (size_t)i * d->c_stride, 1, cw, sf);
            fclose(sf);
        }
    }
#endif

    {
        char tag[32];
        snprintf(tag, sizeof tag, "f%d t%d oh%d", d->frame_counter,
                 d->fr.frame_type, d->fr.order_hint);
        av1_stats_dump(tag);
    }
    d->last_frame_type = d->fr.frame_type;
    return 0;
}

/* =================================================================== */
/* frame-foundry stage hooks (scheduler: av1_foundry.c) */
/*                                                                      */
/* The chain step, metadata commit, pixel commit and output stages     */
/* below are the per-frame pipeline (parse_frame_header, */
/* decode_one_frame's setup prefix, decode_frame_wrapup's metadata     */
/* half, the buf3 slot handoff, output_current_frame /                 */
/* show_existing_frame), re-arranged to run per frame-instance with    */
/* the slot bank on the coordinator. The sync path above is untouched; */
/* every difference is ordering-only (proven by the twin gates).       */
/* =================================================================== */

/* scan one submitted packet into decodable units. SEQUENCE_HEADER
 * OBUs are ingested into the coordinator immediately (same position
 * as the OBU loop). Returns 0 with *nu units (possibly 0), -1
 * when the packet has no OBUs at all. */
int av1ff_scan_packet(av1dec_t *co, const uint8_t *data, size_t size,
                      ff_unit_t *units, int maxu, int *nu) {
    int pos = 0;
    *nu = 0;
    int have_pending = 0;
    ff_unit_t *pending = NULL;
    while (pos < (int)size) {
        obu_t obu;
        int obu_total = parse_obu_header(data + pos, (int)size - pos, &obu);
        if (obu_total <= 0) break;
        switch (obu.type) {
        case AV1_OBU_SEQUENCE_HEADER:
            parse_sequence_header(co, obu.payload, obu.payload_size);
            break;
        case AV1_OBU_FRAME:
            if (*nu < maxu) {
                units[*nu].split = 0;
                units[*nu].hdr = obu.payload;
                units[*nu].hdr_size = obu.payload_size;
                units[*nu].tg = NULL;
                units[*nu].tg_size = 0;
                (*nu)++;
            } else {
                /* more frame units than the node ring can ever
 * hold -- error the sample ( error semantics)
                 * instead of silently dropping the tail units. */
                return -1;
            }
            break;
        case AV1_OBU_FRAME_HEADER:
        case AV1_OBU_REDUNDANT_FRAME_HEADER:
            /* header-only OBU: becomes a unit now; a following
             * TILE_GROUP OBU fills its payload window. A header
             * with no tile group still chains (show_existing
             * frames arrive exactly this way). */
            if (!have_pending && *nu < maxu) {
                units[*nu].split = 1;
                units[*nu].hdr = obu.payload;
                units[*nu].hdr_size = obu.payload_size;
                units[*nu].tg = NULL;
                units[*nu].tg_size = 0;
                pending = &units[*nu];
                (*nu)++;
                have_pending = 1;
            }
            break;
        case AV1_OBU_TILE_GROUP:
            if (have_pending && pending) {
                pending->tg = obu.payload;
                pending->tg_size = obu.payload_size;
                pending = NULL;
                have_pending = 0;
            }
            break;
        default:
            break;
        }
        pos += obu_total;
    }
    return 0;
}

/* coordinator slot bank: the per-slot saved arrays + zeroed triples
 * for never-valid slots, at the current geometry (the 
 * av1_alloc_frame/av1_alloc_refs allocations, minus the planes the
 * coordinator never decodes into). Runs on the chain after every
 * geometry change (foundry flushes first). */
int av1ff_alloc_slot_bank(av1dec_t *co, int w, int h) {
    if (w <= 0 || h <= 0) return -1;
    int sb = 128;
    int bufW = (w + sb - 1) & ~(sb - 1);
    int bufH = (h + sb - 1) & ~(sb - 1);
    int miCols = 2 * ((w + 7) >> 3);
    int miRows = 2 * ((h + 7) >> 3);
    int miStride = (miCols + 64) & ~7;
    size_t nmi = (size_t)miStride * (miRows + 16);
    for (int i = 0; i < AV1_NUM_REF_FRAMES; i++) {
        free(co->saved_segment_ids[i]);
        free(co->saved_mvs[i]);
        free(co->saved_ref_frames[i]);
        co->saved_segment_ids[i] = (uint8_t *)calloc(nmi, 1);
        co->saved_mvs[i] = (int16_t *)calloc(nmi * 2, sizeof(int16_t));
        co->saved_ref_frames[i] = (int8_t *)calloc(nmi, 1);
        if (!co->saved_segment_ids[i] || !co->saved_mvs[i] ||
            !co->saved_ref_frames[i])
            return -1;
        memset(co->saved_ref_frames[i], -1, nmi);
        /* fresh bank slots hold the constant fills */
        co->saved_seg_zero[i] = 1;
        co->saved_mvs_zero[i] = 1;
        co->saved_rf_neg1[i] = 1;
    }
    free(co->prev_segment_ids);
    co->prev_segment_ids = (uint8_t *)calloc(nmi, 1);
    if (!co->prev_segment_ids) return -1;
    /* never-valid slots read deterministic zeros at this geometry
     * (the frozen error-semantics contract; see av1_alloc_refs) */
    if (co->buf3_on) {
        /* the geometry rebuild releases + NULLs + reallocs
         * never-valid slots on the shared bank (chain domain, but
         * foundry flushes only JOIN lanes -- the caller-side collect
         * path can still hold readers); serialize like every other
         * bank writer. */
        av1_buf3_bank_lock_take();
        for (int i = 0; i < AV1_NUM_REF_FRAMES; i++) {
            if (co->ref_valid[i]) continue;
            if (co->ref_b[i] && co->ref_b[i]->y_stride >= bufW &&
                co->ref_b[i]->buf_h >= bufH)
                continue;
            if (co->ref_b[i]) {
                av1_buf3_release(co, co->ref_b[i]);
                co->ref_b[i] = NULL;
            }
            av1_buf3_t *b = av1_buf3_alloc(bufW, bufH);
            if (!b) {
                av1_buf3_bank_lock_give();
                return -1;
            }
            av1_buf3_bind_ref(co, i, b);
        }
        av1_buf3_bank_lock_give();
    }
    co->ff_bank_w = w;
    co->ff_bank_h = h;
    co->ff_bank_nmi = nmi;
    return 0;
}

/* the entropy-grind state handoff, capture/restore form.
 *
 * WHAT THIS IS: the instant-seek landing must decode with the exact
 * symbol-domain state a sequential decode would have at that
 * position. What got catastrophically wrong was the ENTROPY
 * state: the landing decoded against the keyframe's CDF context,
 * but the encoder trained the chain through every skipped frame --
 * the arithmetic decoder misread the symbols and the whole landing
 * came out as block soup (s247sim: 28/48 landings with >=5% of
 * pixels wrong at max delta 255, 18/48 outright parse failures).
 * The grind thread replays the skipped span on a private sync-mode
 * decoder in ENTROPY-ONLY mode (symbols + CDF + saved motion
 * fields + seg maps + slot metadata, zero pixel work), and the
 * captured state installs into the live decoder so the next chain
 * step sources the exact context the symbols were coded against.
 *
 * (the no-ghost revision): the landing is now BIT-EXACT, not
 * the "coherent ghost": every sample whose slot PIXELS the
 * landing window reads is decoded WITH pixels by the LIVE foundry
 * (the pixel-closure set, bran_closure.h), and the captures below
 * bridge the live decoder across the pure-entropy stretches in
 * between. The grind parks a capture at every such boundary; the
 * video thread restores it (foundry idle) and then submits the
 * pixel-boundary sample.
 *
 * WHAT IS CAPTURED: the symbol-domain slot bank (frame_ctx, slot
 * metadata, saved motion fields, seg maps, gm/grain/order hints)
 * and the running parse state (fr, order_hint, last_frame_type).
 * WHAT IS NOT: any pixel plane, the foundry's node gating
 * (slot_writer_seq), the buf3 pool, and every output-side field.
 *
 * av1ff_install_seek_state(co, src) (single-thread convenience:
 * decode both, then install) is the composition of the two -- the
 * headless seek simulator drives the pair directly at boundaries.
 * Restore on the video thread with the foundry idle (post-drain,
 * pre-submit). Returns 0 on install, -1 on a geometry mismatch (the
 * caller falls back to the exact grind). */
typedef struct av1ff_seek_state {
    /* validation geometry (must match the restore dst's bank) */
    size_t nmi;
    /* running parse state */
    av1_frame_t fr;
    av1_seq_t seq;
    int have_seq, seq_unsupported, planes;
    int last_frame_type, order_hint, seen_frame_header;
    av1_mv_t global_mvs[AV1_TOTAL_REFS_PER_FRAME];
    /* working CDFs */
    av1_cdf_ctx_t ctx, tile_ctx, update_ctx;
    int have_update_ctx;
    /* slot bank: contexts + metadata */
    av1_cdf_ctx_t frame_ctx[AV1_NUM_REF_FRAMES];
    int ref_valid[AV1_NUM_REF_FRAMES];
    int ref_order_hint[AV1_NUM_REF_FRAMES];
    int ref_w[AV1_NUM_REF_FRAMES], ref_h[AV1_NUM_REF_FRAMES];
    int ref_upscaled_w[AV1_NUM_REF_FRAMES];
    int ref_render_w[AV1_NUM_REF_FRAMES], ref_render_h[AV1_NUM_REF_FRAMES];
    int ref_mi_cols[AV1_NUM_REF_FRAMES], ref_mi_rows[AV1_NUM_REF_FRAMES];
    int ref_type[AV1_NUM_REF_FRAMES];
    int refid_saved[AV1_NUM_REF_FRAMES];
    int saved_order_hints[AV1_NUM_REF_FRAMES][AV1_REFS_PER_FRAME];
    int saved_gm_type[AV1_NUM_REF_FRAMES];
    int saved_gm_params[AV1_NUM_REF_FRAMES][6];
    av1_grain_t saved_grain[AV1_NUM_REF_FRAMES];
    int saved_seg_zero[AV1_NUM_REF_FRAMES];
    int saved_mvs_zero[AV1_NUM_REF_FRAMES];
    int saved_rf_neg1[AV1_NUM_REF_FRAMES];
    /* the three per-slot big arrays follow inline as one tail block:
     * 8 slots x nmi cells, per slot: mvs(2 x int16) rf(int8) seg(u8) */
    unsigned char tail[];   /* 8 * nmi * (2*2 + 1 + 1) bytes */
} av1ff_seek_state_t;

#define S247_TAIL_STRIDE(nmi) ((size_t)(nmi) * (2 * 2 + 1 + 1))

av1ff_seek_state_t *av1ff_seek_state_capture(const av1dec_t *src) {
    if (!src) return NULL;
    if (src->ent_geom_shift) return NULL;
    size_t nmi = (size_t)src->mi.mi_stride * src->mi_buf_rows;
    if (!src->mi.ymodes || !nmi) return NULL;
    for (int i = 0; i < AV1_NUM_REF_FRAMES; i++)
        if (!src->saved_mvs[i] || !src->saved_segment_ids[i] ||
            !src->saved_ref_frames[i])
            return NULL;
    av1ff_seek_state_t *st = (av1ff_seek_state_t *)malloc(
        sizeof(av1ff_seek_state_t) + AV1_NUM_REF_FRAMES * S247_TAIL_STRIDE(nmi));
    if (!st) return NULL;
    st->nmi = nmi;
    st->fr = src->fr;
    st->seq = src->seq;
    st->have_seq = src->have_seq;
    st->seq_unsupported = src->seq_unsupported;
    st->planes = src->planes;
    st->last_frame_type = src->last_frame_type;
    st->order_hint = src->order_hint;
    st->seen_frame_header = src->seen_frame_header;
    memcpy(st->global_mvs, src->global_mvs, sizeof st->global_mvs);
    st->ctx = src->ctx;
    st->tile_ctx = src->tile_ctx;
    st->update_ctx = src->update_ctx;
    st->have_update_ctx = src->have_update_ctx;
    memcpy(st->frame_ctx, src->frame_ctx, sizeof st->frame_ctx);
    memcpy(st->ref_valid, src->ref_valid, sizeof st->ref_valid);
    memcpy(st->ref_order_hint, src->ref_order_hint,
           sizeof st->ref_order_hint);
    memcpy(st->ref_w, src->ref_w, sizeof st->ref_w);
    memcpy(st->ref_h, src->ref_h, sizeof st->ref_h);
    memcpy(st->ref_upscaled_w, src->ref_upscaled_w,
           sizeof st->ref_upscaled_w);
    memcpy(st->ref_render_w, src->ref_render_w, sizeof st->ref_render_w);
    memcpy(st->ref_render_h, src->ref_render_h, sizeof st->ref_render_h);
    memcpy(st->ref_mi_cols, src->ref_mi_cols, sizeof st->ref_mi_cols);
    memcpy(st->ref_mi_rows, src->ref_mi_rows, sizeof st->ref_mi_rows);
    memcpy(st->ref_type, src->ref_type, sizeof st->ref_type);
    memcpy(st->refid_saved, src->refid_saved, sizeof st->refid_saved);
    memcpy(st->saved_order_hints, src->saved_order_hints,
           sizeof st->saved_order_hints);
    memcpy(st->saved_gm_type, src->saved_gm_type, sizeof st->saved_gm_type);
    memcpy(st->saved_gm_params, src->saved_gm_params,
           sizeof st->saved_gm_params);
    memcpy(st->saved_grain, src->saved_grain, sizeof st->saved_grain);
    memcpy(st->saved_seg_zero, src->saved_seg_zero, sizeof st->saved_seg_zero);
    memcpy(st->saved_mvs_zero, src->saved_mvs_zero, sizeof st->saved_mvs_zero);
    memcpy(st->saved_rf_neg1, src->saved_rf_neg1, sizeof st->saved_rf_neg1);
    unsigned char *t = st->tail;
    size_t ts = S247_TAIL_STRIDE(nmi);
    for (int i = 0; i < AV1_NUM_REF_FRAMES; i++, t += ts) {
        /* mvs: nmi * 2 int16 first, then rf: nmi int8, then seg: nmi u8 */
        int16_t *mvs = (int16_t *)t;
        int8_t *rf = (int8_t *)(t + nmi * 2 * sizeof(int16_t));
        uint8_t *seg = t + nmi * (2 * sizeof(int16_t) + 1);
        memcpy(mvs, src->saved_mvs[i], nmi * 2 * sizeof(int16_t));
        memcpy(rf, src->saved_ref_frames[i], nmi);
        memcpy(seg, src->saved_segment_ids[i], nmi);
    }
    return st;
}

int av1ff_seek_state_install(av1dec_t *co, const av1ff_seek_state_t *st) {
    if (!co || !st) return -1;
    /* the arrays must be the dst's exact shape: same anchor geometry,
     * same miStride/(miRows+16) sizing both sides use (the foundry
     * coordinator sized by ff_bank_nmi; a plain sync decoder by its
     * own mi grid -- same formula) */
    size_t co_nmi = co->ff_bank_nmi ? co->ff_bank_nmi
                                    : (size_t)co->mi.mi_stride * co->mi_buf_rows;
    if (!co_nmi || st->nmi != co_nmi) return -1;
    for (int i = 0; i < AV1_NUM_REF_FRAMES; i++)
        if (!co->saved_mvs[i] || !co->saved_segment_ids[i] ||
            !co->saved_ref_frames[i])
            return -1;

    /* running parse state (the target's header parse reads these) */
    co->fr = st->fr;
    co->seq = st->seq;
    co->have_seq = st->have_seq;
    co->seq_unsupported = st->seq_unsupported;
    co->planes = st->planes;
    co->last_frame_type = st->last_frame_type;
    co->order_hint = st->order_hint;
    co->seen_frame_header = st->seen_frame_header;
    memcpy(co->global_mvs, st->global_mvs, sizeof co->global_mvs);

    /* working CDFs */
    co->ctx = st->ctx;
    co->tile_ctx = st->tile_ctx;
    co->update_ctx = st->update_ctx;
    co->have_update_ctx = st->have_update_ctx;

    /* the slot bank: contexts, validity, geometry, type, hints */
    memcpy(co->frame_ctx, st->frame_ctx, sizeof co->frame_ctx);
    memcpy(co->ref_valid, st->ref_valid, sizeof co->ref_valid);
    memcpy(co->ref_order_hint, st->ref_order_hint,
           sizeof co->ref_order_hint);
    memcpy(co->ref_w, st->ref_w, sizeof co->ref_w);
    memcpy(co->ref_h, st->ref_h, sizeof co->ref_h);
    memcpy(co->ref_upscaled_w, st->ref_upscaled_w,
           sizeof co->ref_upscaled_w);
    memcpy(co->ref_render_w, st->ref_render_w, sizeof co->ref_render_w);
    memcpy(co->ref_render_h, st->ref_render_h, sizeof co->ref_render_h);
    memcpy(co->ref_mi_cols, st->ref_mi_cols, sizeof co->ref_mi_cols);
    memcpy(co->ref_mi_rows, st->ref_mi_rows, sizeof co->ref_mi_rows);
    memcpy(co->ref_type, st->ref_type, sizeof co->ref_type);
    memcpy(co->refid_saved, st->refid_saved, sizeof co->refid_saved);
    memcpy(co->saved_order_hints, st->saved_order_hints,
           sizeof co->saved_order_hints);
    memcpy(co->saved_gm_type, st->saved_gm_type, sizeof co->saved_gm_type);
    memcpy(co->saved_gm_params, st->saved_gm_params,
           sizeof co->saved_gm_params);
    memcpy(co->saved_grain, st->saved_grain, sizeof co->saved_grain);

    /* saved arrays: motion fields, seg maps, ref maps (+ their
 * constant-fill flags, consulted by the / copy elisions --
     * the flags must match the copied bytes exactly) */
    const unsigned char *t = st->tail;
    size_t ts = S247_TAIL_STRIDE(st->nmi);
    for (int i = 0; i < AV1_NUM_REF_FRAMES; i++, t += ts) {
        const int16_t *mvs = (const int16_t *)t;
        const int8_t *rf = (const int8_t *)(t + st->nmi * 2 * sizeof(int16_t));
        const uint8_t *seg = t + st->nmi * (2 * sizeof(int16_t) + 1);
        memcpy(co->saved_mvs[i], mvs, co_nmi * 2 * sizeof(int16_t));
        memcpy(co->saved_ref_frames[i], rf, co_nmi);
        memcpy(co->saved_segment_ids[i], seg, co_nmi);
        co->saved_seg_zero[i] = st->saved_seg_zero[i];
        co->saved_mvs_zero[i] = st->saved_mvs_zero[i];
        co->saved_rf_neg1[i] = st->saved_rf_neg1[i];
    }
    /* ref_y_stride/ref_c_stride stay the dst's own (bank geometry ==
     * grind anchor geometry, verified by the nmi match above). */
    return 0;
}

void av1ff_seek_state_free(av1ff_seek_state_t *st) { free(st); }

int av1ff_install_seek_state(av1dec_t *co, av1dec_t *src) {
    if (!co || !src) return -1;
    av1ff_seek_state_t *st = av1ff_seek_state_capture(src);
    if (!st) return -1;
    int rc = av1ff_seek_state_install(co, st);
    av1ff_seek_state_free(st);
    return rc;
}

/* LPT tile-dispatch order twin knob. Default ON
 * (biggest-tile-first ticket order for the fused-split p1 path).
 * BRAN_NOLPT=1 restores the stream-order dispatch for A/B. */
static int av1ff_lpt_on(void) {
    static int on = -1;
    if (on < 0) {
        const char *e = getenv("BRAN_NOLPT");
        on = (e && *e && strcmp(e, "0")) ? 0 : 1;
    }
    return on;
}

/* chain step: header parse (against the live coordinator bank, in
 * decode order == the OBU order), instance setup, tile-group
 * parse. Returns 0 ok (node armed: P1 or ready), 1 = geometry change
 * (caller flushes + re-runs), -1 error. Also handles show_existing
 * units end-to-end (meta + output snapshot). */
/* walk a planned estimation to completion on
 * plan. Ends the borrow window (chain_lock is held by every caller). */
static void av1ff_est_finish_inline(ff_node_t *n, av1dec_t *inst) {
#ifdef BRAN_TELEM
    int64_t bt_e0 = av1_bt_now_us();
#endif
    av1_est_band(inst, &inst->est_plan, 0, inst->est_plan.h8);
    av1_est_end(inst);
#ifdef BRAN_TELEM
    av1_bt_add(BT_EST, av1_bt_now_us() - bt_e0, n->sample_idx);
    if (n->sample_idx >= 0 && inst->cen_mfmv)
        av1_bt_census(n->sample_idx, 0, 0, inst->cen_mfmv);
#endif
    av1ff_saved_scratch_bind(inst);
}

int av1ff_chain_step(ff_node_t *n, av1dec_t *co, int *slot_writer_seq) {
    av1dec_t *inst = n->inst;
    int hbits = 0;
#ifdef BRAN_TELEM
    /* instances + the coordinator carry the node's sample so
     * the deep stage marks (filter sub-marks, emit, sync fallback)
     * can stage per-sample without threading the node everywhere. */
    if (inst) inst->bt_sample = n->sample_idx;
    co->bt_sample = n->sample_idx;
#endif

    /* ---- header parse on the coordinator (chain-serialized) ---- */
    int rc = parse_frame_header(co, n->hdr, n->hdr_size, &hbits);
    if (getenv("FF_CHDEBUG"))
        fprintf(stderr,
                "CH seq=%d smp=%d split=%d hbits=%d hsz=%d ft=%d oh=%d "
                "prf=%d sf=%d rff=%02x w=%d h=%d q=%d "
                "roh=%d,%d,%d,%d tc=%d tr=%d tsb=%d\n",
                n->seq, n->sample_idx, n->split, hbits,
                (int)n->hdr_size, co->fr.frame_type,
                (int)co->order_hint, co->fr.primary_ref_frame,
                co->fr.show_frame, co->fr.refresh_frame_flags,
                co->fr.frame_width, co->fr.frame_height,
                co->fr.base_q_idx,
                (int)co->ref_order_hint[0], (int)co->ref_order_hint[1],
                (int)co->ref_order_hint[2],
                (int)co->ref_order_hint[3],
                co->fr.tile_cols, co->fr.tile_rows,
                co->fr.tile_size_bytes);
    if (rc < 0) return -1;
    if (rc == 1) {
        /* show_existing_frame: output the stored slot; keyframes
         * additionally run the 7.21 load + 7.20 replication. The
         * PLANE snapshot must wait until the slot's writer has
         * pixel-committed (the foundry may still be filtering it);
         * grain params and the key replication are decode-position
         * state and run right here. */
        int slot = co->fr.show_existing_slot;
        if (slot < 0 || slot >= AV1_NUM_REF_FRAMES || !co->ref[slot][0])
            return -1;
        n->is_sef = 1;
        n->sef_slot = slot;
        n->sef_is_key = (co->fr.frame_type == AV1_KEY_FRAME);
        n->show = 1;
        n->needs_collect = 1;
        n->ev.grain = co->fr.grain;
        n->ev.apply_grain = co->fr.grain.apply_grain;
        /* gate on the shown slot's writer (its pixels must be final
         * before the snapshot); -1 = no writer (stable bank triple) */
        n->gate_seq[0] = slot_writer_seq[slot];
        n->ngates = n->gate_seq[0] >= 0 ? 1 : 0;
        /* 7.20 replication for shown keyframes (spec 5.9.1/7.21):
         * restore ctx + gm from the slot, then save into every
         * refreshed slot (refresh_frame_flags = allFrames). */
        if (n->sef_is_key) {
            co->ctx = co->frame_ctx[slot];
            av1_cdf_reset_counts(&co->ctx);
            co->order_hint = co->ref_order_hint[slot];
            memcpy(co->fr.gm_type, co->saved_gm_type[slot],
                   sizeof co->fr.gm_type);
            memcpy(co->fr.gm_params, co->saved_gm_params[slot],
                   sizeof co->fr.gm_params);
            for (int i = 0; i < AV1_NUM_REF_FRAMES; i++) {
                if (!((co->fr.refresh_frame_flags >> i) & 1)) continue;
                co->frame_ctx[i] = co->ctx;
                co->ref_valid[i] = 1;
                co->ref_order_hint[i] = co->ref_order_hint[slot];
                co->ref_w[i] = co->ref_w[slot];
                co->ref_h[i] = co->ref_h[slot];
                co->ref_upscaled_w[i] = co->ref_upscaled_w[slot];
                co->ref_render_w[i] = co->ref_render_w[slot];
                co->ref_render_h[i] = co->ref_render_h[slot];
                co->ref_mi_cols[i] = co->ref_mi_cols[slot];
                co->ref_mi_rows[i] = co->ref_mi_rows[slot];
                co->ref_type[i] = co->ref_type[slot];
                memcpy(co->saved_gm_type[i], co->saved_gm_type[slot],
                       sizeof co->saved_gm_type[i]);
                memcpy(co->saved_gm_params[i],
                       co->saved_gm_params[slot],
                       sizeof co->saved_gm_params[i]);
                co->saved_grain[i] = co->saved_grain[slot];
                if (co->saved_segment_ids[i] && co->saved_segment_ids[slot]) {
                    /* the dup copies slot->i; when the source
                     * provably holds the constant fill, an
                     * equal-flagged destination already has the
                     * identical bytes (flag faithfully tracks the
                     * whole allocation, tails included -- only the
                     * bank calloc and this full-size dup ever write
                     * tails, and calloc starts them at the fill). */
                    if (co->saved_seg_zero[slot]) {
                        if (!co->saved_seg_zero[i])
                            memset(co->saved_segment_ids[i], 0,
                                   co->ff_bank_nmi);
                        co->saved_seg_zero[i] = 1;
                    } else {
                        memcpy(co->saved_segment_ids[i],
                               co->saved_segment_ids[slot],
                               co->ff_bank_nmi);
                        co->saved_seg_zero[i] = 0;
                    }
                }
                if (co->saved_mvs[i] && co->saved_mvs[slot] &&
                    co->saved_ref_frames[i] && co->saved_ref_frames[slot]) {
                    if (co->saved_rf_neg1[slot]) {
                        if (!co->saved_rf_neg1[i])
                            memset(co->saved_ref_frames[i], -1,
                                   co->ff_bank_nmi);
                        co->saved_rf_neg1[i] = 1;
                    } else {
                        memcpy(co->saved_ref_frames[i],
                               co->saved_ref_frames[slot],
                               co->ff_bank_nmi);
                        co->saved_rf_neg1[i] = 0;
                    }
                    if (co->saved_mvs_zero[slot]) {
                        if (!co->saved_mvs_zero[i])
                            memset(co->saved_mvs[i], 0,
                                   co->ff_bank_nmi * 2 * sizeof(int16_t));
                        co->saved_mvs_zero[i] = 1;
                    } else {
                        memcpy(co->saved_mvs[i], co->saved_mvs[slot],
                               co->ff_bank_nmi * 2 * sizeof(int16_t));
                        co->saved_mvs_zero[i] = 0;
                    }
                }
                /* the SEF-of-key replication runs at CHAIN time
                 * (chain_busy domain) and releases + takes + rebinds up
                 * to all eight bank slots -- a pixel_commit under
                 * pix_lock rewriting the same slot mid-sequence is the
                 * double-release that pooled a live triple. */
                av1_buf3_bank_lock_take();
                if (co->ref_b[i] != co->ref_b[slot]) {
                    av1_buf3_release(co, co->ref_b[i]);
#ifdef BRAN_BUF3_AUDIT
                    BUF3_AUD_TAKE(co->ref_b[slot]);
#else
                    __sync_fetch_and_add(&co->ref_b[slot]->rc, 1);
#endif
                    av1_buf3_bind_ref(co, i, co->ref_b[slot]);
                }
                av1_buf3_bank_lock_give();
                slot_writer_seq[i] = slot_writer_seq[slot];
            }
        }
        return 0;
    }

    /* ---- frame unit ---- */
    if (av1ff_co_mode()) {
        /* KEY / INTRA_ONLY frames HEAL the
 * coordinator-mode latch. The latch was permanent ("from
         * here on the whole stream stays in coordinator mode") --
         * one corrupt-packet parse failure degraded the foundry to
         * single-threaded sequential decode for the REST of the
         * session. That was the pause->unpause "freakout" engine,
         * reproduced 6/6 on the rig: a pause leaves the pipeline
         * state subtly stale, the first post-unpause altref pair
         * tile-errors (node ERR -> the sample's later units refused
 * by the error semantics), the lost tilegroup desyncs
         * the stream, a later frame hard-fails the tilegroup parse,
         * the latch fires -- and from that instant every frame
         * decodes on the caller's thread at a fraction of the
         * parallel rate (the rig: 12fps against 25; the field: the
         * same three frames over and over, then corruption, then
         * freeze). A keyframe is the clean re-entry: intra-only
         * (no reference state), CDF context reset by the frame
         * header, geometry re-negotiated by the bank flush -- the
         * lane instances need nothing from the diverged past. Clear
         * the latch and let THIS keyframe take the normal split
         * path; the corruption window is bounded to the current
         * GOP instead of the rest of the session. */
        if (co->fr.frame_type == AV1_KEY_FRAME ||
            co->fr.frame_type == AV1_INTRA_ONLY_FRAME) {
            av1ff_clear_co_mode();
            fprintf(stderr, "FF co-mode HEAL at key/intra seq=%d"
                    "f=%d\n", n->seq, co->frame_counter);
        } else {
        /* coordinator mode: 's decoder decodes this frame whole.
         * The header was parsed on the coordinator above; the tile
         * group window is recorded and decode_one_frame(co) runs at
         * gate-open (all earlier pixels committed). */
        const uint8_t *ctg;
        int ctsz;
        if (n->split) {
            ctg = n->tg;
            ctsz = n->tg_size;
        } else {
            int off = (hbits + 7) / 8;
            ctg = n->hdr + off;
            ctsz = n->hdr_size - off;
        }
        n->ftg = ctg;
        n->ftg_sz = ctsz;
        n->seq_fallback = 1;
        n->fused = 1;
        n->nt = 0;
        n->tg_start = 0;
        n->p1_tasks = 1;
        n->p1_left = 1;
        n->p1_ticket = 0;
        n->show = co->fr.show_frame;
        n->refresh = co->fr.refresh_frame_flags;
        n->needs_collect = n->show;
        return 0;
        }
    }
    int fw = co->fr.frame_width, fh = co->fr.frame_height;
    if (co->ff_bank_w != fw || co->ff_bank_h != fh) {
        n->flush_w = fw;
        n->flush_h = fh;
        return 1;   /* foundry flushes, rebuilds the bank, re-runs */
    }

    /* where does this frame's tile group live? */
    const uint8_t *tg;
    int tgsz;
    if (n->split) {
        tg = n->tg;
        tgsz = n->tg_size;
    } else {
        int off = (hbits + 7) / 8;
        tg = n->hdr + off;
        tgsz = n->hdr_size - off;
    }

    /* per-reference binding sources recorded BEFORE this frame's
     * commit updates the writers: a frame may read a slot it also
     * refreshes (hidden pyramid frames) -- it must bind the slot's
     * PREVIOUS content, exactly like the sequential decoder. */
    for (int s = 0; s < AV1_NUM_REF_FRAMES; s++)
        n->bind_src_seq[s] = slot_writer_seq[s];

    if (!tg || tgsz <= 0) {
        /* header with no tile group: nothing decodes, nothing
 * commits ( parses the header and moves on) */
        n->no_decode = 1;
        n->skip_p1 = 1;
        n->no_commit = 1;
        n->show = co->fr.show_frame;
        n->needs_collect = 0;
        return 0;
    }

    /* instance state from the coordinator's parse */
    inst->seq = co->seq;
    inst->have_seq = co->have_seq;
    inst->planes = co->planes;
    inst->last_frame_type = co->last_frame_type;
    memcpy(&inst->fr, &co->fr, sizeof inst->fr);
    /* process-unique frame generation (chain steps are
     * serialized, so a plain static counter suffices; the process-
     * unique property kills stamp false-matches across decoder
     * create/destroy + malloc address reuse) */
    {
        static unsigned long long s5_gen;
        inst->cdf_gen = ++s5_gen;
    }
    inst->order_hint = co->order_hint;
    memcpy(inst->global_mvs, co->global_mvs, sizeof inst->global_mvs);
    n->show = inst->fr.show_frame;
    n->refresh = inst->fr.refresh_frame_flags;
    n->needs_collect = n->show;

    /* mi grid + geometry only -- the cur triple is acquired at
     * BIND time (av1ff_alloc_cur), so this node holds no planes
     * while it waits GATED for reference pixels */
    if (av1ff_alloc_meta(inst, fw, fh) != 0) return -1;
    /* this node now owns its instance's grid until the READY
     * transition hands it back to the pool (see ff_grid_release) */
    n->grid_live = 1;
    av1ff_saved_scratch_bind(inst);   /* shared temporal-MV set */
#ifdef BRAN_TELEM
    inst->bt_syms = 0;   /* per-unit msac census (p1 adds tiles) */
#endif
    inst->mi.mi_cols = inst->fr.mi_cols;   /* header dims (SuperRes:
                                            * mi grid follows the
                                            * DOWNSCALED frame size,
                                            * not the container) */
    inst->mi.mi_rows = inst->fr.mi_rows;

    /* slot metadata snapshot (small arrays) */
    memcpy(inst->ref_valid, co->ref_valid, sizeof inst->ref_valid);
    memcpy(inst->ref_w, co->ref_w, sizeof inst->ref_w);
    memcpy(inst->ref_h, co->ref_h, sizeof inst->ref_h);
    memcpy(inst->ref_upscaled_w, co->ref_upscaled_w,
           sizeof inst->ref_upscaled_w);
    memcpy(inst->ref_render_w, co->ref_render_w,
           sizeof inst->ref_render_w);
    memcpy(inst->ref_render_h, co->ref_render_h,
           sizeof inst->ref_render_h);
    memcpy(inst->ref_mi_cols, co->ref_mi_cols, sizeof inst->ref_mi_cols);
    memcpy(inst->ref_mi_rows, co->ref_mi_rows, sizeof inst->ref_mi_rows);
    memcpy(inst->ref_y_stride, co->ref_y_stride,
           sizeof inst->ref_y_stride);
    memcpy(inst->ref_c_stride, co->ref_c_stride,
           sizeof inst->ref_c_stride);
    memcpy(inst->ref_order_hint, co->ref_order_hint,
           sizeof inst->ref_order_hint);
    memcpy(inst->ref_type, co->ref_type, sizeof inst->ref_type);
    memcpy(inst->saved_order_hints, co->saved_order_hints,
           sizeof inst->saved_order_hints);
    memcpy(inst->saved_gm_type, co->saved_gm_type,
           sizeof inst->saved_gm_type);
    memcpy(inst->saved_gm_params, co->saved_gm_params,
           sizeof inst->saved_gm_params);
    memcpy(inst->saved_grain, co->saved_grain, sizeof inst->saved_grain);
    /* saved motion fields / segment maps: CHAIN DIET -- the
 * per-node memcpy of all 8 slots (seg 1x + mv 4x + rf
     * 1x bytes per mi cell = ~7.5 MB per node at 1080p, ~52 GB per
     * LOVELYCAVITY playthrough) is GONE: the ONLY reader of these
     * arrays in the entire decode path is the motion field
     * estimation (av1_inter.c motion_field_projection --
     * grep-verified: no tile/LF/pred reader exists), which runs on
     * the chain right after this block and reads the coordinator's
     * arrays through a temporary BORROW (identical bytes: every
     * commit_meta writer is chain-lock ordered before this step by
 * the cursor contract; see the borrow at the estimation
     * call below). The instance keeps its inert g_scr binding. */
    {
        /* load_previous_segment_ids / setup_past_independence are
 * d-side effects of parse_frame_header ( runs them on the
         * decoding decoder); the foundry parses on the coordinator,
         * whose mi geometry is the bank's, so they are replicated
         * here on the instance, from the coordinator's slot bank */
        static int segcopy_pin = -1;
        if (segcopy_pin < 0) {
            const char *e = getenv("BRAN_SEGCOPY");
            segcopy_pin = (e && *e && strcmp(e, "0")) ? 1 : 0;
        }
        if (!inst->fr.segmentation_enabled && !segcopy_pin) {
            /* segments off -> prev_segment_ids has NO reader
             * (inter_segment_id is segmentation_enabled-gated; the
             * est projection reads the borrowed co arrays). Skip the
             * per-frame copy+memset (~0.5-1MB/f at 4K). */
        } else if (inst->fr.primary_ref_frame == AV1_PRIMARY_REF_NONE) {
            memset(inst->prev_segment_ids, 0,
                   (size_t)inst->mi.mi_stride *
                       (inst->mi.mi_rows + 16));
        } else {
            int prevFrame =
                inst->fr.ref_frame_idx[inst->fr.primary_ref_frame];
            if (co->saved_segment_ids[prevFrame] &&
                co->ref_mi_cols[prevFrame] == inst->fr.mi_cols &&
                co->ref_mi_rows[prevFrame] == inst->fr.mi_rows) {
                memcpy(inst->prev_segment_ids,
                       co->saved_segment_ids[prevFrame],
                       (size_t)inst->mi.mi_stride * inst->mi.mi_rows);
            } else {
                memset(inst->prev_segment_ids, 0,
                       (size_t)inst->mi.mi_stride *
                           (inst->mi.mi_rows + 16));
            }
        }
        /* LR unit arrays: sized/reset by the header parse on the
         * coordinator; the instance owns the ones read_lr fills */
        if (lr_units_frame_init(inst) != 0) return -1;
    }

    /* CDF setup ( verbatim, sourced from the coordinator) */
    if (inst->fr.need_cdf_init) {
        int qctx = inst->fr.base_q_idx <= 20 ? 0 :
                   inst->fr.base_q_idx <= 60 ? 1 :
                   inst->fr.base_q_idx <= 120 ? 2 : 3;
        if (getenv("AV1_FORCE_QCTX")) qctx = atoi(getenv("AV1_FORCE_QCTX"));
        av1_cdf_init_defaults(&inst->ctx, qctx);
    } else {
        int ctxSlot = inst->fr.ref_frame_idx[inst->fr.primary_ref_frame];
        inst->ctx = co->frame_ctx[ctxSlot];
        av1_cdf_reset_counts(&inst->ctx);
    }
    if (getenv("FF_CTXHASH")) {
        extern unsigned long long av1_ff_refhash(const uint8_t *, int);
        fprintf(stderr, "CTX seq=%d smp=%d cdf0=%llu "
                "fc0=%llu fc1=%llu roh=%d,%d\n",
                n->seq, n->sample_idx,
                av1_ff_refhash((const uint8_t *)&inst->ctx, 1024),
                av1_ff_refhash((const uint8_t *)&co->frame_ctx[0], 1024),
                av1_ff_refhash((const uint8_t *)&co->frame_ctx[1], 1024),
                (int)co->ref_order_hint[0],
                (int)co->ref_order_hint[1]);
    }
    inst->have_update_ctx = 0;

    /* reset MI-grid per frame: borders-only (see av1_grid_reset;
     * identical helper as the sync path -- the poison proof covers
     * both call sites) */
    av1_grid_reset(&inst->mi);
    {
        extern int av1i_mitail_want(void);
        inst->mi.mitail_clean = av1i_grid_poison_on()
                                    ? 0
                                    : (uint8_t)(~inst->mi.mitail_dirt &
                                                av1i_mitail_want());
    }
    inst->mi.mitail_dirt = 0;

    /* motion field estimation (spec 7.9) on the instance. the
     * estimation reads the coordinator's slot arrays through a
     * temporary BORROW (the only reader in the decode path -- see
     * the note at the setup block above; identical bytes to the
 * copy-in snapshot because every commit_meta writer is
 * chain-lock ordered before this chain step by the cursor
     * contract). The borrow window is exactly this call; the
     * idempotent av1ff_saved_scratch_bind restores the instance's
     * own inert bindings right after, so no later path (teardown,
     * rebind, error returns) ever sees a borrowed pointer. With the
 * task split armed (BRAN_RECONTASKS=1, off by default) an
     * earlier split node's commit could theoretically race this
 * read -- but that race predates this change (the copy read
     * the same arrays in the same window, torn reads included), so
     * the exposure class is unchanged. */
    /* the est runs on a LANE for the default fused path
     * (defer_est) -- see av1ff_node_run_est for the writer-stability
     * proof. Everything else (intrabc, task-split boards, corrupt
     * fallbacks, BRAN_EST_INLINE=1) keeps the inline block below,
 * byte-identical to */
    int defer_est = 0;
    if (av1ff_est_split_mode() == 0 && !inst->fr.allow_intrabc &&
        !n->is_sef && tg && tgsz > 0)
        defer_est = 1;
    int est_frontier = 0;
    if (inst->fr.use_ref_frame_mvs && !defer_est) {
        for (int s = 0; s < AV1_NUM_REF_FRAMES; s++) {
            inst->saved_mvs[s] = co->saved_mvs[s];
            inst->saved_segment_ids[s] = co->saved_segment_ids[s];
            inst->saved_ref_frames[s] = co->saved_ref_frames[s];
        }
#ifdef BRAN_TELEM
        /* LOG2: est wall (BT_EST) + mfmv cell census charged to
         * the node's sample. inst->cen_mfmv is plain (the chain step
         * is its only writer; the census adds happen at plan time). */
        inst->cen_mfmv = 0;
#endif
        if (av1ff_est_frontier_on() && !inst->fr.allow_intrabc &&
            tg && tgsz > 0) {
            /* PLAN only. The whole-frame est
             * (5 full-frame walks, ~3 ms of a 23 ms 4K frame on the
             * 2-core box) used to run inline HERE, on the one chain
             * lane, while every other lane had nothing to do. The
             * projection never writes outside its source row's 8-row
             * group (AV1_MAX_OFFSET_H == 0), so the grid is final
             * band by band: av1_est_begin records the walks, the
             * lanes replay them 8 rows at a time (ff_est_cont) and
             * publish a frontier (n->est_row); tiles are claimed as
             * soon as THEIR rows are final. The borrow window now
             * spans chain step .. last tile: writer-free by the same
             * cursor contract (no commit can run while this node is
             * uncommitted); it is closed under chain_lock by
             * ff_est_close / av1ff_est_finish_inline. */
            av1_est_begin(inst, &inst->est_plan);
            est_frontier = 1;
        } else {
#ifdef BRAN_TELEM
            int64_t bt_e0 = av1_bt_now_us();
            av1_motion_field_estimation(inst);
            av1_bt_add(BT_EST, av1_bt_now_us() - bt_e0, n->sample_idx);
            if (n->sample_idx >= 0 && inst->cen_mfmv)
                av1_bt_census(n->sample_idx, 0, 0, inst->cen_mfmv);
#else
            av1_motion_field_estimation(inst);
#endif
            av1ff_saved_scratch_bind(inst);
        }
    }

    /* tile-group parse + board arm */
    n->ftg = tg;
    n->ftg_sz = tgsz;
    int nt = 0;
    /* SPLIT DEFAULT REVERSAL (data-driven): the hybrid arm
     * ("split while a binding-source writer is in flight") was
     * adopted on theory, never A/B'd on-box. Measured on the 900-
     * frame LOVELYCAVITY heavy window (2-lane and 4-lane): hybrid
     * LOSES everywhere -- sub_sum 22709 vs 22321 (2-lane), wall
     * 23097 vs 22690, and the worst frame REGRESSES 25-33%
     * (f3908: 396.9ms hybrid vs 264.6ms off). The split's task-
 * log/replay costs ~2x lane-time per unit (the measurement:
     * 23.2 vs 12.6 ms/unit) and the recon offload only pays when
     * real idle cores exist to drain it -- the heavy-tile serial
     * entropy stays on the critical path either way.  Pure fused
 * see the block below for what changed and why the 
     * objection no longer holds (the 2x lane-time cost was measured
 * against the board as it existed in; the current board
     * + inline est measured +3-4% wall on 2 lanes and halves the
     * submit-FULL backpressure);
 * BRAN_FF_SPLIT=hybrid restores the arm on many-core
     *   boxes where the offload can pay (untested on 6c/8t:
     *   measure before trusting it);
     *   BRAN_FF_SPLIT=on   force split (A/B twin)
 * BRAN_FF_SPLIT=off force fused (mode 0: no split; the 
     *   re-arm covers only the default est mode 3 -- see below;
     *   BRAN_SPLIT_OFF=1 is the global kill switch) */
    {
        int sm = av1ff_est_split_mode();   /* hoisted (3=twin) */
        int arm = 0;
        if (sm == 2)
            arm = 1;
        else if (sm == 1 && !inst->fr.allow_intrabc)
            arm = av1ff_bind_writers_in_flight(n);
        /* THE ROW-BAND SPLIT RE-ARM. Since the
 * disable the board was reachable ONLY through the
         * deferred-est carriers (modes 1/2), so the DEFAULT est mode
         * 3 (inline est) never armed it -- the split was dead code in
         * every default run while the wide foundry idled behind the
         * are separable: arming the board while KEEPING the inline
         * battery re-ran it x3 + the fused control with the same
         * hash) and pays now: 22.1 -> 23.0-23.2 fps on 2 lanes,
         * submit-FULL backpressure halved, GATE 15% -> 0; on the
         * wide foundry the row bands fill the lanes the fused path
         * leaves idle (the tile count caps fused P1 parallelism at 4
         * fused behaviour (the A/B twin).  Modes 0/1/2 keep their
 * era arm semantics above. */
        if (sm == 3)
            arm = 1;
        if (getenv("BRAN_SPLIT_OFF") && strcmp(getenv("BRAN_SPLIT_OFF"), "0"))
            arm = 0;
        av1_rt_arm_next = arm;
    }
    if (av1ff_tilegroup_parse(inst, tg, tgsz, n->descs, FF_MAX_TILES,
                              &nt) != 0) {
        /* corrupt size fields / group too large: this node decodes
 * on the COORDINATOR ( 's own pipeline, bit-exact for the
         * error semantics). From here on the whole stream stays in
 * coordinator mode: 's decoder-state chain (the reused
         * cur triple above all) is position-dependent, and every
         * later frame must see exactly the sequential decoder's
         * state. */
        /* the latch witness. A healthy stream NEVER
 * lands here -- 's pause->unpause freakout entered
         * exactly this branch after the unpause's spurious seek
         * rewound the frontier over already-committed samples (the
         * double parse diverged the coordinator's position state).
         * If this line appears in a field log, something re-submitted
         * committed samples or fed a discontinuous span without a
         * codec reset: the seq/sample geometry below identifies the
         * offending node. */
        fprintf(stderr, "FF LATCH seq=%d sample=%d split=%d"
                "hbits=%d hdr_sz=%d tg_sz=%d NumTiles=%d tsb=%d\n",
                n->seq, n->sample_idx, n->split, hbits,
                n->split ? (int)n->tg_size : (int)n->hdr_size,
                n->split ? (int)n->tg_size
                         : (int)(n->hdr_size - (hbits + 7) / 8),
                inst->fr.tile_cols * inst->fr.tile_rows,
                inst->fr.tile_size_bytes);
        n->seq_fallback = 1;
        n->fused = 1;
        n->nt = 0;
        n->tg_start = 0;
        n->p1_tasks = 1;
        n->p1_left = 1;
        n->p1_ticket = 0;
        if (est_frontier) {   /* coordinator decode runs its own est */
            est_frontier = 0;
            av1ff_est_finish_inline(n, inst);
        }
        av1ff_set_co_mode();
        av1ff_board_disarm(inst);
        return 0;
    }
    n->nt = nt;
    n->tg_start = n->descs[0].tile_num;
    /* decode class:
     *   fused=1  whole frame inline on ONE task, post-bind: intrabc
     *            (cross-tile MC from the partially decoded frame --
     *            tiles are not independent) -- unchanged semantics.
 * fused=2 fused-split DEFAULT: one inline entropy+recon
 * task PER TILE, post-bind -- the kernel, 2x
 * cheaper in lane-time than the task split
     *            (measured 12.6 vs 23.2 ms/unit, hashes identical).
     *            Armed when the board did not arm (the default since
 * the flip; BRAN_RECONTASKS=1 keeps the split for
     *            the A/B twin and many-core boxes).
 * fused=0 the task-split (board armed). */
    if (inst->fr.allow_intrabc)
        n->fused = 1;
    else if (av1ff_board_armed(inst))
        n->fused = 0;
    else
        n->fused = 2;
    if (n->fused)
        av1ff_board_disarm(inst);   /* no bands will ever publish */
    n->p1_tasks = n->fused == 1 ? 1 : nt;
    n->p1_left = n->p1_tasks;
    n->p1_ticket = 0;
    /* LPT (longest-processing-time-first) claim
     * order for the fused-split tickets. The foundry's ff_try_p1
     * hands descs[t] to whichever lane takes ticket t, in STREAM
     * order -- the light tiles pile onto early tickets while the
     * heavy ones (real-movie content concentrates in a minority of
 * tiles; the on-box HEAVY anatomy reads size-skew factors
     * ser=15-35 = sum/max) decide the makespan late. Sorting by
     * payload size descending lets every lane grab a heavy tile
     * first -- the classic LPT list-scheduling 4/3-approx, the SAME
     * policy the sequential path's tile pool has shipped since the
     * v5x era (av1_tile.c's "LPT size-sorted dispatch"), so the
     * correctness argument is the proven one: tiles are independent
     * (private CDF + scratch; error aggregation and the
     * exit_symbol capture key on ABSOLUTE tile_num, not order),
     * n->tg_start was captured above in stream order, and the
 * board path (fused=0) and intrabc (fused=1, tiles NOT
     * independent) are excluded. Chain-thread cost: an insertion
     * sort over nt <= FF_MAX_TILES(64) descriptors -- nanoseconds
     * against the multi-ms tile decodes it orders.
 * BRAN_NOLPT=1 restores the stream-order twin. */
    if (n->fused == 2 && n->nt > 1 && av1ff_lpt_on()) {
        for (int a = 1; a < n->nt; a++) {
            av1_tp_desc_t key = n->descs[a];
            int b = a - 1;
            while (b >= 0 && n->descs[b].tile_size < key.tile_size) {
                n->descs[b + 1] = n->descs[b];
                b--;
            }
            n->descs[b + 1] = key;
        }
    }
    /* if the classification fell off the deferred path (the
     * corrupt-size coordinator fallback above, or an armed board),
     * run the est inline now -- same values, same fields, same
     * borrow window (still inside the chain step). */
    if (defer_est && n->fused != 2) {
        defer_est = 0;
        if (inst->fr.use_ref_frame_mvs) {
            for (int s = 0; s < AV1_NUM_REF_FRAMES; s++) {
                inst->saved_mvs[s] = co->saved_mvs[s];
                inst->saved_segment_ids[s] = co->saved_segment_ids[s];
                inst->saved_ref_frames[s] = co->saved_ref_frames[s];
            }
            av1_motion_field_estimation(inst);
            av1ff_saved_scratch_bind(inst);
        }
    }
    n->need_est = defer_est;
    /* the fused-split node keeps its planned est pending for the
     * lanes; every other outcome (intrabc, armed board, deferred
     * est, skip_p1) walks the whole grid right here, exactly as the*/
    if (est_frontier) {
        if (n->fused == 2 && !n->seq_fallback && !n->skip_p1) {
            n->est_rows = inst->est_plan.h8;
            n->est_row = 0;
        } else {
            av1ff_est_finish_inline(n, inst);
        }
    }
    return 0;
}

/* the chain step's split-mode classification, hoisted so the
 * defer decision (above the est block) sees the same mode the arm
 * block will use. BRAN_EST_INLINE=1 forces mode-0-never-defer (the
 * inline placement for every node -- the A/B twin). */
int av1ff_est_frontier_on(void) {
    static int on = -1;
    if (on < 0) {
        const char *e = getenv("BRAN_NOESTFRONTIER");
        on = (e && *e && strcmp(e, "0")) ? 0 : 1;
    }
    return on;
}

int av1ff_est_split_mode(void) {
    static int mode = -1;
    if (mode < 0) {
        const char *e = getenv("BRAN_FF_SPLIT");
        mode = 0;
        if (e && *e) {
            if (!strcmp(e, "off")) mode = 0;
            else if (!strcmp(e, "on")) mode = 2;
            else if (!strcmp(e, "hybrid")) mode = 1;
        } else if (getenv("BRAN_RECONTASKS")) {
            mode = 2;
        } else if (getenv("BRAN_NO_RECONTASKS")) {
            mode = 0;
        } else {
            /* the deferred est is DISABLED by default.
 * The lane-side est (mode 2, on since the 
             * topology-aware default) is the carrier of an ancient
             * pixel-corruption race: after a codec reset (a fresh
             * foundry session with a warm lane + pooled state), the
             * first inter frames of the new session decoded
             * symbol-exact but pixel-corrupt ~50% on a 2-core rig
             * (the detcheck harness: bank-hash identical, output
             * hashes wrong, a finite set of failure modes; BRAN_
             * THREADS=1 and BRAN_EST_INLINE=1 both clean -- the
 * lane-deferred est is the discriminator). / 
             * shipped this as "rapid seek sometimes corrupts": every
             * seek resets the codec, so every seek rolled the dice.
             * The inline est (mode 3 semantics) is byte-identical by
             * construction (same borrow window, same values -- the
             * deferral was a pure overlap optimization); it costs
             * the chain step the est wall (~1-3ms at 1080p) with no
             * output change. BRAN_FF_SPLIT=on / hybrid restores the
             * deferred path for A/B. */
            mode = 3;
        }
        if (getenv("BRAN_EST_INLINE") &&
            strcmp(getenv("BRAN_EST_INLINE"), "0"))
            mode = 3;   /* twin: never defer (inline est) */
    }
    return mode;
}

/* the deferred motion-field estimation -- the chain step's
 * block lifted VERBATIM (borrow + estimation + scratch re-bind).
 * Runs on any foundry lane via ff_est_duty. Writer-stability: the
 * slot arrays are mutated only by commit_meta(k), which needs p1(k)
 * complete; while this node is FFN_EST no p1 of this node exists and
 * the chain cursor parks here, so no later chain step (and thus no
 * commit) can run -- the borrow window is writer-free. */
void av1ff_node_run_est(ff_node_t *n, av1dec_t *co) {
    av1dec_t *inst = n->inst;
    if (!inst || !inst->fr.use_ref_frame_mvs) return;
    for (int s = 0; s < AV1_NUM_REF_FRAMES; s++) {
        inst->saved_mvs[s] = co->saved_mvs[s];
        inst->saved_segment_ids[s] = co->saved_segment_ids[s];
        inst->saved_ref_frames[s] = co->saved_ref_frames[s];
    }
#ifdef BRAN_TELEM
    inst->cen_mfmv = 0;
    int64_t bt_e0 = av1_bt_now_us();
    av1_motion_field_estimation(inst);
    av1_bt_add(BT_EST, av1_bt_now_us() - bt_e0, n->sample_idx);
    if (n->sample_idx >= 0 && inst->cen_mfmv)
        av1_bt_census(n->sample_idx, 0, 0, inst->cen_mfmv);
#else
    av1_motion_field_estimation(inst);
#endif
    av1ff_saved_scratch_bind(inst);
}

/* hunt: coordinator-state hash at each commit */
static unsigned long long av1dbg_bank_hash(av1dec_t *co) {
    unsigned long long h = 1469598103934665603ULL;
    for (int i = 0; i < AV1_NUM_REF_FRAMES; i++) {
        for (int j = 0; j < 64; j++) {
            h = (h ^ (unsigned)(co->ref_order_hint[i] + i*7 + j)) * 1099511628211ULL;
            h = (h ^ (unsigned char)co->ref_valid[i]) * 1099511628211ULL;
        }
        if (co->saved_mvs[i]) for (int k = 0; k < 4096; k++) {
            h = (h ^ (unsigned short)co->saved_mvs[i][k]) * 1099511628211ULL;
            h = (h ^ (unsigned char)co->saved_ref_frames[i][k]) * 1099511628211ULL;
        }
    }
    return h;
}

/* metadata commit (chain-serialized by the caller): the wrapup half
 * that needs no pixels -- CDF end update, motion-field storage walk,
 * and the 7.20 slot saves into the coordinator. */
void av1ff_commit_meta(ff_node_t *n, av1dec_t *co, int *slot_writer_seq) {
    av1dec_t *inst = n->inst;
    av1_frame_t *f = &inst->fr;
    av1_mi_grid_t *g = &inst->mi;
    {
    static int ct_on = -1;
    if (ct_on < 0) ct_on = (getenv("BRAN_CLSTRACE") != NULL);
    if (ct_on) {
        static int nc = 0;
        if (nc < 40)
            fprintf(stderr, "CLSMETA seq=%d smp=%d fused=%d sfb=%d "
                    "codecd=%d issef=%d intrabc=%d rff=%02x fw=%d\n",
                    n->seq, n->sample_idx, n->fused, n->seq_fallback,
                    n->co_decoded, n->is_sef,
                    inst->fr.allow_intrabc, inst->fr.refresh_frame_flags,
                    inst->fr.frame_width);
        nc++;
    }
    }

    /* frame_end_update_cdf ( wrapup head, same capture rule as
     * the pool dispatch's post-join block) */
    av1ff_update_ctx(inst, n->tg_start, n->first_err);
    if (!f->disable_frame_end_update_cdf && inst->have_update_ctx) {
        inst->ctx = inst->update_ctx;
        inst->have_update_ctx = 0;
    }

    /* 7.19 motion field storage: reads the OLD RefOrderHints via the
 * instance's snapshot ( 's ordering note preserved) */
    int saved_oh[AV1_REFS_PER_FRAME];
    for (int r = 0; r < AV1_REFS_PER_FRAME; r++)
        saved_oh[r] = inst->ref_order_hint[f->ref_frame_idx[r]];
    size_t nmi = (size_t)g->mi_stride * g->mi_rows;
    int8_t *mf_rf = NULL;
    int16_t *mf_mv = NULL;
    int mf_ok = 0;
    /* direct-to-slot: count the refreshed slots first. The
     * common 4K pattern (one refreshed inter slot) walks the motion
     * field straight into the coordinator's slot arrays -- the
     * 3.3MB scratch round-trip and both slot memcpys disappear;
     * identical bytes land in the slots (mfwalk reads only the
     * instance grid, disjoint from the coordinator bank). Key /
     * intra frames memset each refreshed slot directly in the
     * refresh loop below (same values the scratch copy produced).
     * Multi-slot inter frames keep walk-once/copy-N (cheaper than
     * N walks). nref == 0 frames skip the walk entirely (it fed
     * nothing but the copies). */
    int mf_nref = 0, mf_sole = -1;
    for (int i = 0; i < AV1_NUM_REF_FRAMES; i++)
        if ((f->refresh_frame_flags >> i) & 1) { mf_nref++; mf_sole = i; }
    int mf_key_like = (f->frame_type == AV1_KEY_FRAME ||
                       f->frame_type == AV1_INTRA_ONLY_FRAME);
    int mf_direct = 0;   /* slots filled directly, no scratch copy */
    if (nmi && g->mvs && g->refframes && mf_nref > 0) {
        if (mf_key_like) {
            mf_direct = 1;   /* per-slot memsets in the refresh loop */
        } else if (mf_nref == 1 && co->saved_mvs[mf_sole] &&
                   co->saved_ref_frames[mf_sole]) {
            uint8_t take16[16];
            int dtab16[16];
            mfwalk_build_tabs(inst, take16, dtab16);
            if (av1_mfw_level() >= 2)
                mfwalk_avx2(g->refframes, g->mvs, take16, 0, nmi,
                            co->saved_ref_frames[mf_sole],
                            co->saved_mvs[mf_sole]);
            else
                mfwalk_scalar(g, take16, dtab16, 0, nmi,
                              co->saved_ref_frames[mf_sole],
                              co->saved_mvs[mf_sole], 0, 0, 0);
            mf_direct = 1;
        } else {
        static int8_t *mf_rf_buf = NULL;    /* chain-serialized use */
        static int16_t *mf_mv_buf = NULL;
        static size_t mf_cap = 0;
        if (mf_cap < nmi) {
            size_t want = nmi * 2;
            int8_t *nr = (int8_t *)realloc(mf_rf_buf, want);
            int16_t *nm = (int16_t *)realloc(mf_mv_buf,
                                             want * 2 * sizeof(int16_t));
            if (nr && nm) {
                mf_rf_buf = nr; mf_mv_buf = nm; mf_cap = want;
            }
        }
        mf_rf = (mf_cap >= nmi) ? mf_rf_buf : NULL;
        mf_mv = (mf_cap >= nmi) ? mf_mv_buf : NULL;
        if (mf_rf && mf_mv) {
            mf_ok = 1;
            {
                uint8_t take16[16];
                int dtab16[16];
                mfwalk_build_tabs(inst, take16, dtab16);
                if (av1_mfw_level() >= 2)
                    mfwalk_avx2(g->refframes, g->mvs, take16, 0, nmi,
                                mf_rf, mf_mv);
                else
                    mfwalk_scalar(g, take16, dtab16, 0, nmi, mf_rf,
                                  mf_mv, 0, 0, 0);
            }
        }
        }
    }

    /* 7.20 reference update: save into refreshed slots ( wrapup
     * loop verbatim, coordinator-side) */
    for (int i = 0; i < AV1_NUM_REF_FRAMES; i++) {
        if (!((f->refresh_frame_flags >> i) & 1)) continue;
        co->frame_ctx[i] = inst->ctx;
        co->ref_valid[i] = 1;
        co->ref_order_hint[i] = f->order_hint;
        co->ref_w[i] = f->frame_width;
        co->ref_h[i] = f->frame_height;
        co->ref_upscaled_w[i] = f->upscaled_width;
        co->ref_render_w[i] = f->render_width;
        co->ref_render_h[i] = f->render_height;
        if (getenv("BRAN_SLOTTRACE"))
            fprintf(stderr, "SLOTCMT i=%d fw=%d fh=%d uw=%d rw=%d "
                    "rh=%d fc=%d\n", i, f->frame_width, f->frame_height,
                    f->upscaled_width, f->render_width, f->render_height,
                    inst->frame_counter);
        co->ref_mi_cols[i] = f->mi_cols;
        co->ref_mi_rows[i] = f->mi_rows;
        co->ref_type[i] = f->frame_type;
        memcpy(co->saved_gm_type[i], f->gm_type,
               sizeof co->saved_gm_type[i]);
        memcpy(co->saved_gm_params[i], f->gm_params,
               sizeof co->saved_gm_params[i]);
        if (co->seq.film_grain_params_present)
            co->saved_grain[i] = f->grain;
        for (int r = 0; r < AV1_REFS_PER_FRAME; r++)
            co->saved_order_hints[i][r] = saved_oh[r];
        if (g->segmentids && co->saved_segment_ids[i]) {
            /* a clean decode of a seg-off frame
             * writes an all-zero map (intra/inter_segment_id both
             * pin segment_id to 0, and every mi cell is covered by
             * its block's sx_fill_rect); a zero-marked slot already
             * holds those exact bytes -- skip. Error frames (and
             * seg-on frames) keep the verbatim grid copy, so stale
             * partial-coverage cells propagate exactly as before. */
            if (!f->segmentation_enabled &&
                n->first_err == 0x7fffffff) {
                if (!co->saved_seg_zero[i]) {
                    memset(co->saved_segment_ids[i], 0, nmi);
                    co->saved_seg_zero[i] = 1;
                }
            } else {
                memcpy(co->saved_segment_ids[i], g->segmentids,
                       (size_t)g->mi_stride * g->mi_rows);
                co->saved_seg_zero[i] = 0;
            }
        }
        if (mf_direct && mf_key_like) {
            /* key/intra -- the slot's motion field is the
             * constant fill; write it straight in (exactly the
             * bytes the old scratch memset + memcpy produced).
 * skip the fill when the slot already provably
             * holds it (fresh bank slot / key-only slot cycles). */
            if (co->saved_mvs[i] && co->saved_ref_frames[i]) {
                if (!co->saved_rf_neg1[i]) {
                    memset(co->saved_ref_frames[i], -1, nmi);
                    co->saved_rf_neg1[i] = 1;
                }
                if (!co->saved_mvs_zero[i]) {
                    memset(co->saved_mvs[i], 0, nmi * 2 * sizeof(int16_t));
                    co->saved_mvs_zero[i] = 1;
                }
            }
        } else if (mf_direct) {
            /* the sole refreshed inter slot -- mfwalk already
 * wrote these arrays directly; nothing to copy ( 
             * real data landed, the constant-fill marks are off) */
            co->saved_rf_neg1[i] = 0;
            co->saved_mvs_zero[i] = 0;
        } else if (mf_ok && co->saved_mvs[i] && co->saved_ref_frames[i]) {
            memcpy(co->saved_ref_frames[i], mf_rf, nmi);
            memcpy(co->saved_mvs[i], mf_mv,
                   nmi * 2 * sizeof(int16_t));
            co->saved_rf_neg1[i] = 0;
            co->saved_mvs_zero[i] = 0;
        }
        slot_writer_seq[i] = n->seq;
    }
    /* the collect-side emit writes this too (atomic both sides) */
    __atomic_store_n(&co->last_frame_type, f->frame_type,
                     __ATOMIC_RELAXED);

    /* (gate list construction lives in the foundry's chain duty:
     * it reads the step-recorded bind_src_seq values) */
}

/* loop filters (any lane, after the node's bands are done) */
void av1ff_filter_node(ff_node_t *n) {
    /* the foundry's "dispatch joined" point -- every
     * band of this node is reconstructed (bands_pending == 0 is the
     * claim gate in the lane loop), so mark the group's rows
     * recon-complete for the lfpipe's coverage bookkeeping before
     * av1_loop_filter_frame's finish path runs. Single-group nodes
     * are already covered by grpRowFull from group_begin; this is
     * the multi-group hygiene the pool bracket gets from its join. */
    av1ff_lfpipe_group_end_board(n->inst);
    av1_apply_loop_filters(n->inst);
}


/* pixel commit (decode-order chained by the caller): hand the final
 * (post-filter) cur_b triple to the refreshed slots ( wrapup). */
void av1ff_pixel_commit(ff_node_t *n, av1dec_t *co) {
    av1dec_t *inst = n->inst;
    av1_frame_t *f = &inst->fr;
    if (!inst->cur_b) return;
    /* the refresh loop releases the old slot triple, takes a
     * share of cur_b and rewrites the bank entry -- every step of
     * that sequence must be atomic against the OTHER domain's bank
     * readers (bind take-loops, SEF snapshots, the sync seed) or a
     * reader pairs its take with a release that already happened. */
    av1_buf3_bank_lock_take();
    for (int i = 0; i < AV1_NUM_REF_FRAMES; i++) {
        if (!((f->refresh_frame_flags >> i) & 1)) continue;
        if (co->ref_b[i] != inst->cur_b) {
            av1_buf3_release(co, co->ref_b[i]);
#ifdef BRAN_BUF3_AUDIT
            if (inst->cur_b->aud_state != 1) {
                fprintf(stderr, "PC-TRAP slot=%d inst=%p fc=%d flags=%x "
                        "cur_ser=%u cur_state=%d cur_rc=%d "
                        "co_ref_ser=%u node_seq?\n",
                        i, (void *)inst, inst->frame_counter,
                        f->refresh_frame_flags, inst->cur_b->aud_serial,
                        inst->cur_b->aud_state, inst->cur_b->rc,
                        co->ref_b[i] ? co->ref_b[i]->aud_serial : 0);
            }
            BUF3_AUD_TAKE(inst->cur_b);
#else
            __sync_fetch_and_add(&inst->cur_b->rc, 1);
#endif
            av1_buf3_bind_ref(co, i, inst->cur_b);
        }
    }

    if (getenv("BANKHASH")) {
        static int bh_n = 0;
        fprintf(stderr, "BANKHASH %d fc=%d type=%d refresh=%02x "
                "bank=%016llx\n", bh_n++, inst->frame_counter,
                f->frame_type, f->refresh_frame_flags,
                av1dbg_bank_hash(co));
    }
    av1_buf3_bank_lock_give();
}

/* gate-open: bind the reference planes (post-filter triples of the
 * recorded writers / the coordinator's stable bindings). */
int av1ff_bind_refs(ff_node_t *n, av1dec_t *co) {
    /* Coordinator bindings only -- NEVER writer-node pointers. The
     * caller guarantees the decode-position contract (pixel-commit
     * critical section, or the node's own ungated commit): every
     * writer preceding this node has already committed its final
     * triple into co->ref_b, and no later writer can have. */
    av1dec_t *inst = n->inst;
    /* this take-loop runs under EITHER domain (pix_lock via the
     * gated bind scan, chain_busy via the ungated chain-step bind);
     * a concurrent pixel_commit under the OTHER domain releases and
     * rewrites the same slots. The read of co->ref_b[s], the take,
     * and the bind into the instance must be one atomic step against
     * that rewrite or the take can pair with a pre-release pointer
     * (rc undercount -> pooled-while-live). */
    av1_buf3_bank_lock_take();
    for (int s = 0; s < AV1_NUM_REF_FRAMES; s++) {
        av1_buf3_t *b = co->ref_b[s];
        if (!b) {
            av1_buf3_bank_lock_give();
            return -1;
        }
#ifdef BRAN_BUF3_AUDIT
        BUF3_AUD_TAKE(b);
#else
        __sync_fetch_and_add(&b->rc, 1);
#endif
        av1_buf3_bind_ref(inst, s, b);
    }
    av1_buf3_bank_lock_give();
    return 0;
}

/* release the instance's slot bindings (node recycle) */
void av1ff_node_release_bindings(ff_node_t *n) {
    if (!n->inst) return;
    av1dec_t *inst = n->inst;
    for (int s = 0; s < AV1_NUM_REF_FRAMES; s++) {
        if (inst->ref_b[s]) {
            av1_buf3_release(inst, inst->ref_b[s]);
            inst->ref_b[s] = NULL;
        }
    }
    /* drop the instance's cur-triple share too. Safe here: the
     * emit (FFV_FRAME) reads the planes BEFORE the collector calls
     * recycle, and any refreshed slots hold their own shares from
     * pixel_commit, so the bytes outlive this node either way. With
     * this, an IDLE/GATED/collected instance holds ZERO plane memory
 * and the buf3 pool stops churning ( 16 instances pinned 16
     * triples + refs > the 24 pool cap). */
    if (inst->cur_b) {
        av1_buf3_release(inst, inst->cur_b);
        inst->cur_b = NULL;
        inst->cur[0] = inst->cur[1] = inst->cur[2] = NULL;
    }
    /* the CDEF scratch share too (acquired at filter time;
     * av1_apply_loop_filters re-acquires via cdef_scratch_setup).
     * Without this, every instance that ever filtered pinned a
 * triple forever ( 16 instances x cdef_b + curs + refs >
     * the 24 pool cap -> per-frame 3.2MB churn). */
    if (inst->cdef_b) {
        av1_buf3_release(inst, inst->cdef_b);
        inst->cdef_b = NULL;
        inst->cdef_p[0] = inst->cdef_p[1] = inst->cdef_p[2] = NULL;
    }
}

/* output: grain + RGB at collect time (video thread only) */
void av1ff_emit_frame(ff_node_t *n, av1dec_t *co, uint8_t *rgb_out) {
    output_current_frame(n->inst, rgb_out);
    co->out_y = n->inst->out_y;
    co->out_u = n->inst->out_u;
    co->out_v = n->inst->out_v;
    co->out_ystride = n->inst->out_ystride;
    co->out_cstride = n->inst->out_cstride;
    co->out_w = n->inst->out_w;
    co->out_h = n->inst->out_h;
    /* commit_meta (lanes) writes the same field at metadata
     * commit -- this collect-side telemetry write is atomic so the
     * two lock domains cannot tear it (TSan catch) */
    __atomic_store_n(&co->last_frame_type, n->inst->fr.frame_type,
                     __ATOMIC_RELAXED);
}

/* plane-sink variant of av1ff_emit_frame (the YUV video queue:
 * compact 4:2:0 copy now, RGB conversion at present time) */
void av1ff_emit_frame_yuv(ff_node_t *n, av1dec_t *co,
                          uint8_t *dy, uint8_t *du, uint8_t *dv,
                          int dys, int dcs, int maxw, int maxh,
                          int *ow, int *oh) {
    {
        static int et_on = -1;
        if (et_on < 0) et_on = (getenv("BRAN_EMITTRACE") != NULL);
        if (et_on && n->inst && n->inst->w == 0)
        fprintf(stderr, "EMIT0 seq=%d smp=%d is_sef=%d fused=%d "
                "sfb=%d inst=%p fc=%d w=%d width=%d\n",
                n->seq, n->sample_idx, n->is_sef, n->fused,
                n->seq_fallback, (void *)n->inst,
                n->inst->frame_counter, n->inst->w, n->inst->width);
    }
    output_current_frame_yuv(n->inst, dy, du, dv, dys, dcs,
                             maxw, maxh, ow, oh);
    co->out_y = n->inst->out_y;
    co->out_u = n->inst->out_u;
    co->out_v = n->inst->out_v;
    co->out_ystride = n->inst->out_ystride;
    co->out_cstride = n->inst->out_cstride;
    co->out_w = n->inst->out_w;
    co->out_h = n->inst->out_h;
    __atomic_store_n(&co->last_frame_type, n->inst->fr.frame_type,
                     __ATOMIC_RELAXED);
}

/* 's own per-frame pipeline, run on a DEDICATED sync decoder for
 * tile-group-parse failures (corrupt size fields / oversized
 * groups) and everything after them. A fresh av1dec_t seeded from
 * the coordinator's slot bank has 's exact allocation/cur-reuse
 * semantics -- the frozen error-semantics hashes are reproduced by
 * construction. The caller guarantees every earlier node has
 * pixel-committed before the first sync decode. */
static av1dec_t *g_ff_sync_dec;
/* the unit currently handed to av1ff_sync_decode (main thread only) */
static const uint8_t *co_pending_hdr;
static int co_pending_hsz, co_pending_split;
static const uint8_t *co_pending_tg;
static int co_pending_tgsz;

static void av1ff_sync_dec_free(void) {
    if (!g_ff_sync_dec) return;
    av1dec_destroy(g_ff_sync_dec);
    g_ff_sync_dec = NULL;
}

av1dec_t *av1ff_sync_decode(av1dec_t *co, const uint8_t *tg, int tgsz,
                            int *rc_out) {
    if (!g_ff_sync_dec) {
        /* fresh semantics decoder seeded from the bank */
        av1dec_t *sd = (av1dec_t *)calloc(1, sizeof(*sd));
        if (!sd) { *rc_out = -1; return NULL; }
#ifdef Z_DEBUG
        sd->z_canary = Z_CANARY_LIVE;   
#endif
        sd->width = co->width;
        sd->height = co->height;
        sd->planes = co->planes;
        sd->seq = co->seq;
        sd->have_seq = co->have_seq;
        sd->buf3_on = co->buf3_on;
        sd->last_frame_type = co->last_frame_type;
        sd->frame_counter = co->frame_counter;
        /* slot bank copy-in (the inverse of the foundry snapshot):
         * metadata + saved arrays + plane bindings */
        memcpy(sd->ref_valid, co->ref_valid, sizeof sd->ref_valid);
        memcpy(sd->ref_w, co->ref_w, sizeof sd->ref_w);
        memcpy(sd->ref_h, co->ref_h, sizeof sd->ref_h);
        memcpy(sd->ref_upscaled_w, co->ref_upscaled_w,
               sizeof sd->ref_upscaled_w);
        memcpy(sd->ref_render_w, co->ref_render_w,
               sizeof sd->ref_render_w);
        memcpy(sd->ref_render_h, co->ref_render_h,
               sizeof sd->ref_render_h);
        memcpy(sd->ref_mi_cols, co->ref_mi_cols,
               sizeof sd->ref_mi_cols);
        memcpy(sd->ref_mi_rows, co->ref_mi_rows,
               sizeof sd->ref_mi_rows);
        memcpy(sd->ref_y_stride, co->ref_y_stride,
               sizeof sd->ref_y_stride);
        memcpy(sd->ref_c_stride, co->ref_c_stride,
               sizeof sd->ref_c_stride);
        memcpy(sd->ref_order_hint, co->ref_order_hint,
               sizeof sd->ref_order_hint);
        memcpy(sd->ref_type, co->ref_type, sizeof sd->ref_type);
        memcpy(sd->saved_order_hints, co->saved_order_hints,
               sizeof sd->saved_order_hints);
        memcpy(sd->saved_gm_type, co->saved_gm_type,
               sizeof sd->saved_gm_type);
        memcpy(sd->saved_gm_params, co->saved_gm_params,
               sizeof sd->saved_gm_params);
        memcpy(sd->saved_grain, co->saved_grain, sizeof sd->saved_grain);
        memcpy(sd->frame_ctx, co->frame_ctx, sizeof sd->frame_ctx);
        {
            int sb = 128;
            int bufW = (co->ff_bank_w + sb - 1) & ~(sb - 1);
            int bufH = (co->ff_bank_h + sb - 1) & ~(sb - 1);
            int miCols = 2 * ((co->ff_bank_w + 7) >> 3);
            int miRows = 2 * ((co->ff_bank_h + 7) >> 3);
            int miStride = (miCols + 64) & ~7;
            size_t nmi = (size_t)miStride * (miRows + 16);
            for (int i = 0; i < AV1_NUM_REF_FRAMES; i++) {
                sd->saved_segment_ids[i] =
                    (uint8_t *)malloc(nmi ? nmi : 1);
                sd->saved_mvs[i] =
                    (int16_t *)malloc(nmi * 2 * sizeof(int16_t));
                sd->saved_ref_frames[i] = (int8_t *)malloc(nmi ? nmi : 1);
                if (sd->saved_segment_ids[i] && sd->saved_mvs[i] &&
                    sd->saved_ref_frames[i] && co->saved_segment_ids[i]) {
                    memcpy(sd->saved_segment_ids[i],
                           co->saved_segment_ids[i], nmi);
                    memcpy(sd->saved_mvs[i], co->saved_mvs[i],
                           nmi * 2 * sizeof(int16_t));
                    memcpy(sd->saved_ref_frames[i],
                           co->saved_ref_frames[i], nmi);
                }
                /* plane bindings: share the coordinator's triples.
 * the seed read + take runs on the calling
                 * thread OUTSIDE both foundry domains -- a concurrent
                 * pixel_commit can rewrite the slot between the read
                 * and the take; hold the bank lock for the pair. */
                av1_buf3_bank_lock_take();
                if (co->ref_b[i]) {
                    __sync_fetch_and_add(&co->ref_b[i]->rc, 1);
                    av1_buf3_bind_ref(sd, i, co->ref_b[i]);
                }
                av1_buf3_bank_lock_give();
            }
            sd->prev_segment_ids = (uint8_t *)malloc(nmi ? nmi : 1);
            if (sd->prev_segment_ids && co->prev_segment_ids)
                memcpy(sd->prev_segment_ids, co->prev_segment_ids, nmi);
            (void)bufW; (void)bufH;
        }
        av1_rt_board_alloc(sd);
        g_ff_sync_dec = sd;
    }
    /* 's OBU-loop sequence, on the sync decoder: parse THIS
     * frame's header into sd (its slot bank is the seeded + wrapup-
     * updated one -- exactly the sequential decoder's), then decode.
     * `tg`/`tgsz` arrive precomputed only for split units; inline
     * OBU_FRAME windows derive from sd's own header_bits. */
    av1dec_t *sd = g_ff_sync_dec;
#ifdef BRAN_TELEM
    sd->bt_sample = co->bt_sample;   /* stage under this node */
    __sync_fetch_and_add(&g_av1_bt.sync_decodes, 1);
#endif
    sd->err = 0;
    sd->obu_seq++;
    sd->frames_this_sample++;
    int hbits = 0;
    int prc = parse_frame_header(sd, co_pending_hdr, co_pending_hsz,
                                 &hbits);
    if (getenv("FF_SDDEBUG"))
        fprintf(stderr, "SD f=%d hsz=%d prc=%d haveseq=%d\n",
                sd->frame_counter, co_pending_hsz, prc, sd->have_seq);
    if (prc == 1) {
        /* show_existing on the sync decoder: 's own path; the
         * output planes are snapshotted by the caller from sd->out_*
         * (set by show_existing_frame) */
        uint8_t *scratch = (uint8_t *)malloc(
            (size_t)sd->width * sd->height * 3 + 1);
        int got = 0;
        if (scratch) {
            got = show_existing_frame(sd, scratch);
            free(scratch);
        }
        *rc_out = got ? 0 : -1;
        sd->co_sef_out = 1;
        return sd;
    }
    if (prc != 0) { *rc_out = -1; return sd; }
    {
        const uint8_t *ctg;
        int ctsz;
        if (co_pending_split) {
            ctg = co_pending_tg;
            ctsz = co_pending_tgsz;
        } else {
            int off = (hbits + 7) / 8;
            ctg = co_pending_hdr + off;
            ctsz = co_pending_hsz - off;
        }
        if (!ctg || ctsz <= 0) { *rc_out = -1; return sd; }
        int rc = decode_one_frame(sd, ctg, ctsz);
        *rc_out = rc;
    }
    return sd;
}

void av1ff_sync_dec_teardown(void) {
    av1ff_sync_dec_free();
}

av1dec_t *av1ff_last_sync_dec(void) {
    return g_ff_sync_dec;
}

/* show_existing on the sync decoder ( 's own path) */
int av1ff_sync_sef(av1dec_t *co, const uint8_t *hdr, int hdr_size,
                   uint8_t *rgb_scratch);

int av1ff_co_decode(ff_node_t *n, av1dec_t *co) {
    int rc;
    co_pending_hdr = n->hdr;
    co_pending_hsz = n->hdr_size;
    co_pending_split = n->split;
    co_pending_tg = n->tg;
    co_pending_tgsz = n->tg_size;
    /* the coordinator fallback is pathological BY DEFINITION
     * (it fires on a parse the split path rejected -- post-jump, that
     * is the desynced-state class the wedge lives in). Tighten the
     * watchdog for THIS decode so a garbage unit costs ~2.5s instead
     * of the general 10s budget; restored after. The env override
     * pins the general budget (0 = disarmed, the negative control);
     * the co-decode only tightens an ARMED watchdog. */
    {
        (void)av1_progress_dead();   /* lazy env init first (0=disarm
                                        * must survive the tightening) */
        long long save_dl = g_av1_deadline_ms;
        if (g_av1_deadline_ms > 2500) g_av1_deadline_ms = 2500;
        g_av1_progress_ms = av1_progress_now_ms();   /* fresh window */
        av1dec_t *sd = av1ff_sync_decode(co, n->ftg, n->ftg_sz, &rc);
        (void)sd;
        g_av1_deadline_ms = save_dl;
    }
    return rc;
}

/* output of a coordinator-decoded frame (grain + RGB from co->cur) */
void av1ff_emit_co_frame(av1dec_t *co, uint8_t *rgb_out) {
    output_current_frame(co, rgb_out);
}

/* SEF plane snapshot at gate-open: the shown slot's writer has
 * pixel-committed, so co->ref[slot] holds the final triple. */
int av1ff_sef_snapshot(ff_node_t *n, av1dec_t *co) {
    int slot = n->sef_slot;
    /* the snapshot runs from EITHER domain (the gated scan under
     * pix_lock, the ungated chain step under chain_busy) and pairs a
     * bank read with a take -- serialize against pixel_commit's
     * release+rebind of the same slot. The ev capture reads the
     * co->ref[] plane pointers that bind_ref publishes, so it rides
     * the same critical section for a consistent triple. */
    av1_buf3_bank_lock_take();
    av1_buf3_t *b = co->ref_b[slot];
    {
    static int st_on = -1;
    if (st_on < 0) st_on = (getenv("BRAN_SEFTRACE") != NULL);
    if (st_on)
        fprintf(stderr, "SEFSnap seq=%d smp=%d slot=%d b=%p ref0=%p "
                "uw=%d rh=%d rw=%d\n", n->seq, n->sample_idx, slot,
                (void*)b, (void*)co->ref[slot][0],
                co->ref_upscaled_w[slot], co->ref_h[slot],
                co->ref_w[slot]);
    }
    if (!b || !co->ref[slot][0]) {
        av1_buf3_bank_lock_give();
        return -1;
    }
    n->ev.y = co->ref[slot][0];
    n->ev.u = co->ref[slot][1];
    n->ev.v = co->ref[slot][2];
    n->ev.ys = co->ref_y_stride[slot];
    n->ev.cs = co->ref_c_stride[slot];
    n->ev.w = co->ref_upscaled_w[slot];
    n->ev.h = co->ref_h[slot];
    n->ev.hold = b;
#ifdef BRAN_BUF3_AUDIT
    BUF3_AUD_TAKE(b);
#else
    __sync_fetch_and_add(&b->rc, 1);
#endif
    av1_buf3_bank_lock_give();
    return 0;
}

/* show_existing output: the tail, driven by the event snapshot
 * (grain params + planes captured on the chain). */
void av1ff_emit_sef(const ff_event_t *ev, av1dec_t *co,
                    uint8_t *rgb_out) {
#ifdef BRAN_TELEM
    int64_t bt_t0 = av1_bt_now_us();
#endif
    int w = ev->w, h = ev->h;
    if (w <= 0 || h <= 0) { w = co->w; h = co->h; }
    /* the foundry coordinator never allocates frame
     * buffers itself (instances do), so co->w can be 0 on streams
     * whose SEF events carry no snapshot dims -- the old fallback
     * then emitted a 0x0 "write" (wrote=1, ow=0: the caller stages
     * nothing and the presentation drops the frame). The header's
     * parsed geometry is the correct fallback; frame_width is set
     * by every frame header parse on the coordinator. */
    if (w <= 0 || h <= 0) { w = co->fr.frame_width; h = co->fr.frame_height; }
    if (w > co->width) w = co->width;
    if (h > co->height) h = co->height;
    if (co->seq.film_grain_params_present &&
        (ev->apply_grain || co->gout[0])) {
        if (av1_film_grain_output_g(co, &ev->grain, ev->y, ev->u, ev->v,
                                    ev->ys, ev->cs, ev->w, ev->h) == 0) {
            yuv420_to_rgb_seq(co, co->gout[0], co->gout[1],
                              co->gout[2], co->gout_ystride,
                              co->gout_cstride, w, h, rgb_out);
            co->out_y = co->gout[0];
            co->out_u = co->gout[1];
            co->out_v = co->gout[2];
            co->out_ystride = co->gout_ystride;
            co->out_cstride = co->gout_cstride;
            co->out_w = w;
            co->out_h = h;
#ifdef BRAN_TELEM
            av1_bt_add(BT_EMIT, av1_bt_now_us() - bt_t0, ev->sample_idx);
#endif
            return;
        }
    }
    yuv420_to_rgb_seq(co, ev->y, ev->u, ev->v, ev->ys, ev->cs, w, h,
                      rgb_out);
#ifdef BRAN_TELEM
    av1_bt_add(BT_EMIT, av1_bt_now_us() - bt_t0, ev->sample_idx);
#endif
    co->out_y = ev->y;
    co->out_u = ev->u;
    co->out_v = ev->v;
    co->out_ystride = ev->ys;
    co->out_cstride = ev->cs;
    co->out_w = w;
    co->out_h = h;
}

/* plane-copy variant of av1ff_emit_sef (same grain decision tree,
 * same w/h clamps, sink = compact 4:2:0 triple instead of RGB) */
void av1ff_emit_sef_yuv(const ff_event_t *ev, av1dec_t *co,
                        uint8_t *dy, uint8_t *du, uint8_t *dv,
                        int dys, int dcs, int maxw, int maxh,
                        int *ow, int *oh) {
#ifdef BRAN_TELEM
    int64_t bt_t0 = av1_bt_now_us();
#endif
    int w = ev->w, h = ev->h;
    if (w <= 0 || h <= 0) { w = co->w; h = co->h; }
    /* the foundry coordinator never allocates frame
     * buffers itself (instances do), so co->w can be 0 on streams
     * whose SEF events carry no snapshot dims -- the old fallback
     * then emitted a 0x0 "write" (wrote=1, ow=0: the caller stages
     * nothing and the presentation drops the frame). The header's
     * parsed geometry is the correct fallback; frame_width is set
     * by every frame header parse on the coordinator. */
    if (w <= 0 || h <= 0) { w = co->fr.frame_width; h = co->fr.frame_height; }
    if (w > co->width) w = co->width;
    if (h > co->height) h = co->height;
    if (co->seq.film_grain_params_present &&
        (ev->apply_grain || co->gout[0])) {
        if (av1_film_grain_output_g(co, &ev->grain, ev->y, ev->u, ev->v,
                                    ev->ys, ev->cs, ev->w, ev->h) == 0) {
            copy_yuv420_planes(dy, du, dv, dys, dcs, maxw, maxh,
                               co->gout[0], co->gout[1], co->gout[2],
                               co->gout_ystride, co->gout_cstride, w, h);
            co->out_y = co->gout[0];
            co->out_u = co->gout[1];
            co->out_v = co->gout[2];
            co->out_ystride = co->gout_ystride;
            co->out_cstride = co->gout_cstride;
            co->out_w = w;
            co->out_h = h;
            if (ow) *ow = w;
            if (oh) *oh = h;
#ifdef BRAN_TELEM
            av1_bt_add(BT_EMIT, av1_bt_now_us() - bt_t0, ev->sample_idx);
#endif
            return;
        }
    }
    copy_yuv420_planes(dy, du, dv, dys, dcs, maxw, maxh,
                       ev->y, ev->u, ev->v, ev->ys, ev->cs, w, h);
#ifdef BRAN_TELEM
    av1_bt_add(BT_EMIT, av1_bt_now_us() - bt_t0, ev->sample_idx);
#endif
    co->out_y = ev->y;
    co->out_u = ev->u;
    co->out_v = ev->v;
    co->out_ystride = ev->ys;
    co->out_cstride = ev->cs;
    co->out_w = w;
    co->out_h = h;
    if (ow) *ow = w;
    if (oh) *oh = h;
}

/* player-side hold drop. The free list lives on the pool
 * owner (the foundry coordinator); the player's handle is the
 * ff_owner primary, so route through av1_buf3_pool_of exactly like
 * every in-tree release. */
void av1dec_hold_release(av1dec_t *d, av1dec_hold_t *h) {
    if (!d || !h) return;
    av1_buf3_release(av1_buf3_pool_of(d), (av1_buf3_t *)h);
}

/* hold variant of av1ff_emit_frame_yuv. The decision tree
 * mirrors output_current_frame_yuv EXACTLY: the film-grain branch
 * (grain try -> gout copy) and the unpooled/alloc-fail case take
 * the compact-copy fallback and report *hold = NULL; the clean
 * no-grain case hands the instance's cur triple out with one hold
 * (rc++ HERE, on the collect thread, BEFORE the node recycles and
 * drops the instance's own share -- the same pattern as the SEF
 * snapshot). out_w/out_h are the clamped dims in every branch. */
void av1ff_emit_frame_hold(ff_node_t *n, av1dec_t *co,
                           const uint8_t **py, const uint8_t **pu,
                           const uint8_t **pv, int *pys, int *pcs,
                           av1_buf3_t **phold,
                           uint8_t *dy, uint8_t *du, uint8_t *dv,
                           int dys, int dcs, int maxw, int maxh,
                           int *ow, int *oh) {
#ifdef BRAN_TELEM
    int64_t bt_t0 = av1_bt_now_us();
#endif
    av1dec_t *inst = n->inst;
    int w = inst->w, h = inst->h;
    if (w > inst->width) w = inst->width;
    if (h > inst->height) h = inst->height;
    if (ow) *ow = w;
    if (oh) *oh = h;
    if (inst->seq.film_grain_params_present &&
        (inst->fr.grain.apply_grain || inst->gout[0])) {
        /* grain tree, byte-for-byte the contract: try grain, copy
         * the grained gout; on grain failure plain-copy cur. Never
         * holds (the gout buffer is per-instance scratch reused by
         * the next grain frame on this instance). */
        int grained = 0;
        if (av1_film_grain_output(inst, inst->cur[0], inst->cur[1],
                                  inst->cur[2], inst->y_stride,
                                  inst->c_stride, inst->w, inst->h) == 0) {
            copy_yuv420_planes(dy, du, dv, dys, dcs, maxw, maxh,
                               inst->gout[0], inst->gout[1],
                               inst->gout[2], inst->gout_ystride,
                               inst->gout_cstride, w, h);
            inst->out_y = inst->gout[0];
            inst->out_u = inst->gout[1];
            inst->out_v = inst->gout[2];
            inst->out_ystride = inst->gout_ystride;
            inst->out_cstride = inst->gout_cstride;
            grained = 1;
        }
        if (!grained) {
            copy_yuv420_planes(dy, du, dv, dys, dcs, maxw, maxh,
                               inst->cur[0], inst->cur[1], inst->cur[2],
                               inst->y_stride, inst->c_stride, w, h);
            inst->out_y = inst->cur[0];
            inst->out_u = inst->cur[1];
            inst->out_v = inst->cur[2];
            inst->out_ystride = inst->y_stride;
            inst->out_cstride = inst->c_stride;
        }
        inst->out_w = w; inst->out_h = h;
        co->out_y = inst->out_y; co->out_u = inst->out_u;
        co->out_v = inst->out_v;
        co->out_ystride = inst->out_ystride;
        co->out_cstride = inst->out_cstride;
        co->out_w = w; co->out_h = h;
        __atomic_store_n(&co->last_frame_type, inst->fr.frame_type,
                         __ATOMIC_RELAXED);
        if (py) *py = NULL;
        if (pu) *pu = NULL;
        if (pv) *pv = NULL;
        if (phold) *phold = NULL;
#ifdef BRAN_TELEM
        av1_bt_add(BT_EMIT, av1_bt_now_us() - bt_t0, inst->frame_counter);
#endif
        return;
    }
    if (inst->cur_b && inst->cur[0]) {
        /* clean no-grain frame: hand the cur triple out + one hold */
        if (py) *py = inst->cur[0];
        if (pu) *pu = inst->cur[1];
        if (pv) *pv = inst->cur[2];
        if (pys) *pys = inst->y_stride;
        if (pcs) *pcs = inst->c_stride;
#ifdef BRAN_BUF3_AUDIT
        av1_buf3_take_dbg(inst->cur_b, __builtin_return_address(0));
#else
        __sync_fetch_and_add(&inst->cur_b->rc, 1);
#endif
        if (phold) *phold = inst->cur_b;
        inst->out_y = inst->cur[0];
        inst->out_u = inst->cur[1];
        inst->out_v = inst->cur[2];
        inst->out_ystride = inst->y_stride;
        inst->out_cstride = inst->c_stride;
    } else {
        /* unpooled legacy (BRAN_NO_BUFPOOL) or alloc failure: copy */
        copy_yuv420_planes(dy, du, dv, dys, dcs, maxw, maxh,
                           inst->cur[0], inst->cur[1], inst->cur[2],
                           inst->y_stride, inst->c_stride, w, h);
        if (py) *py = NULL;
        if (pu) *pu = NULL;
        if (pv) *pv = NULL;
        inst->out_y = inst->cur[0];
        inst->out_u = inst->cur[1];
        inst->out_v = inst->cur[2];
        inst->out_ystride = inst->y_stride;
        inst->out_cstride = inst->c_stride;
        if (phold) *phold = NULL;
    }
    inst->out_w = w; inst->out_h = h;
    co->out_y = inst->out_y; co->out_u = inst->out_u;
    co->out_v = inst->out_v;
    co->out_ystride = inst->out_ystride;
    co->out_cstride = inst->out_cstride;
    co->out_w = w; co->out_h = h;
    __atomic_store_n(&co->last_frame_type, inst->fr.frame_type,
                     __ATOMIC_RELAXED);
#ifdef BRAN_TELEM
    av1_bt_add(BT_EMIT, av1_bt_now_us() - bt_t0, inst->frame_counter);
#endif
}

int av1dec_decode_frame(av1dec_t *d, const uint8_t *data, size_t size,
                        uint8_t *rgb_out) {
    /* unsupported geometry (4:4:4 / 4:2:2 / 10+bit) refuses
     * EVERY decode -- both the sync and the foundry branches -- so
     * the player's open-probe marks the track unsupported instead of
     * writing chroma 2x past the half-size planes. */
    if (d && d->seq_unsupported) return -1;
    /* frame foundry: submit the packet and drain this sample's
 * events (the caller helps the lanes while waiting). the
     * submit tag is this decoder's own per-call counter (the sync
     * path has no mp4 index; any unique-per-submit tag works --
     * collect's close detection compares si == the returned tag). */
    if (d && d->ff_owner) {
        int sample;
        d->ff_sync_ctr++;
        for (;;) {
            sample = av1ff_submit(d, data, size, d->ff_sync_ctr - 1);
            if (sample != AV1SUBMIT_FULL) break;
            /* node ring saturated. This path drains every
             * sample to its close before returning, so earlier
             * nodes are all collected and FULL can only mean the
             * current packet's own units are still draining --
 * help the lanes and retry. (Never blocks: the 
             * infinite backpressure wait is what froze the player.) */
            av1ff_pump();
            av1dec_yield_thread();
        }
        if (sample < 0) return -1;
        int got = 0;
        long spins = 0;
        for (;;) {
            int rv, cv, closed = 0, si = 0, nf = 0;
            double wall = 0;
            av1ff_pump();
            rv = av1ff_collect(d, rgb_out, &cv, &closed, &si, &nf,
                               &wall);
            if (rv) {
                if (cv) got = 1;
                if (closed && si == sample) break;
            } else {
                av1ff_pump();
                /* the sync caller no longer burn-spins a core
                 * while the lanes decode. The pump above still runs
                 * every pass (the caller keeps its share of chain
                 * duty / P1 tickets); the wait is bounded so a
                 * theoretical missed token self-heals in <=2ms, and
                 * every state transition posts fresh tokens. FF_NOWAIT
 * =1 restores the yield spin (twin gate). */
                av1ff_wait_event(2000);
                av1dec_yield_thread();
                /* FIX: getenv was evaluated per spin iteration (env
                 * census: 50.4M calls on one LOVELYCAVITY pass). The
                 * spin loop is the sync path's only busy segment; an
                 * environ scan per iteration is pure poison (and on
                 * Windows each getenv takes the msvcrt environ lock).
                 * Latch once per thread. */
                static _Thread_local int sd_on = -1;
                if (sd_on < 0) sd_on = getenv("FF_STALLDUMP") ? 1 : 0;
                if (sd_on && (++spins & 0x3FFFF) == 0) {
                    extern void av1ff_stall_dump(void);
                    av1ff_stall_dump();
                }
            }
        }
        return got ? 0 : -1;
    }
#ifdef AV1_DBG_TIME
    /* OBU-level wall timing (finds work hiding outside the PROF buckets:
     * frame-header parsing, show_existing_frame grain/RGB, etc.) */
    static int dt_on = -1;
    if (dt_on < 0) dt_on = getenv("AV1_DBG_TIME") ? 1 : 0;
    struct timespec dt_ts0;
    clock_gettime(CLOCK_MONOTONIC, &dt_ts0);
    double dt_obu[32] = { 0 };
    int dt_any = 0;
#endif
    /* rgb_out may be NULL: speed harnesses decode without RGB output
     * (yuv420_to_rgb early-outs; all output-plane state still updates) */
    if (!d || !data || size < 1) return -1;
    d->frame_counter++;
#ifdef BRAN_TELEM
    /* one decode_frame call = one mp4 sample; open its staging
     * slot (the sync/coordinator flows stage here; the foundry flow
     * opens slots at av1ff_submit). */
    d->bt_sample = d->frame_counter - 1;
    av1_bt_sample_open(d->bt_sample);
    __sync_fetch_and_add(&g_av1_bt.samples, 1);
#endif
    d->obu_seq = 0;
    d->frames_this_sample = 0;   /* see decode_one_frame */
    int do_log = (d->frame_counter <= 5);
    if (do_log)
        AV1LOG("av1dec_decode_frame #%d: size=%zu", d->frame_counter, size);

    int pos = 0;
    int got_frame = 0;
    int have_pending_header = 0;  /* header parsed, awaiting tile group */

    while (pos < (int)size) {
        obu_t obu;
        int obu_total = parse_obu_header(data + pos, (int)size - pos, &obu);
        if (obu_total <= 0) break;
#ifdef AV1_DBG_TIME
        struct timespec dt_tsc;
        clock_gettime(CLOCK_MONOTONIC, &dt_tsc);
#define DT_NOW() (dt_tsc.tv_sec * 1000.0 + dt_tsc.tv_nsec / 1e6)
        double dt_c0 = DT_NOW();
        dt_any = 1;
#endif
        AV1LOG_IF(do_log, "  OBU: type=%d payload=%d", obu.type,
                  obu.payload_size);

        switch (obu.type) {
        case AV1_OBU_SEQUENCE_HEADER:
            parse_sequence_header(d, obu.payload, obu.payload_size);
            break;
        case AV1_OBU_TEMPORAL_DELIMITER:
            break;
        case AV1_OBU_FRAME_HEADER:
        case AV1_OBU_REDUNDANT_FRAME_HEADER: {
            /* Header-only OBU: the frame's tiles follow in one or more
             * tile group OBUs. */
            int header_bits = 0;
            int rc = parse_frame_header(d, obu.payload, obu.payload_size,
                                        &header_bits);
            if (rc == 1) {
                got_frame |= show_existing_frame(d, rgb_out);
            } else if (rc == 0) {
                have_pending_header = 1;
            }
            break;
        }
        case AV1_OBU_FRAME: {
            /* Complete frame (header + tile group). Packets may stack
             * several frames; decode each fully, in order. */
            int header_bits = 0;
#ifdef AV1_DBG_TIME
            struct timespec dt_fh0;
            clock_gettime(CLOCK_MONOTONIC, &dt_fh0);
#endif
            int rc = parse_frame_header(d, obu.payload, obu.payload_size,
                                        &header_bits);
#ifdef AV1_DBG_TIME
            if (dt_on) {
                struct timespec dt_fh1;
                clock_gettime(CLOCK_MONOTONIC, &dt_fh1);
                double fhm = (dt_fh1.tv_sec - dt_fh0.tv_sec) * 1000.0
                           + (dt_fh1.tv_nsec - dt_fh0.tv_nsec) / 1e6;
                if (fhm > 1.0)
                    fprintf(stderr, "FHTIME pkt=%d.%d hdr=%.1f ms rc=%d\n",
                            d->frame_counter, d->obu_seq, fhm, rc);
            }
#endif
#ifdef AV1_PRED_DUMP
            if (getenv("AV1_DBG_FHDR"))
                fprintf(stderr, "FHDBG pkt=%d obu_seq=%d payload=%d rc=%d "
                        "hbits=%d show=%d type=%d uses_lr=%d lr=%d,%d,%d\n",
                        d->frame_counter, d->obu_seq, obu.payload_size, rc,
                        header_bits, d->fr.show_frame, d->fr.frame_type,
                        d->fr.uses_lr, d->fr.lr_type[0], d->fr.lr_type[1],
                        d->fr.lr_type[2]);
#endif
            if (rc == 1) {
                /* conformance: show_existing must be 0 in OBU_FRAME */
                got_frame |= show_existing_frame(d, rgb_out);
            } else if (rc == 0) {
                int tg_offset = (header_bits + 7) / 8;
#ifdef AV1_PRED_DUMP
                if (getenv("AV1_DBG_TGOFF"))
                    fprintf(stderr, "TGOFF pkt=%d hbits=%d off=%d payload=%d "
                            "tg_size=%d show=%d oh=%d\n", d->frame_counter,
                            header_bits, tg_offset, obu.payload_size,
                            obu.payload_size - tg_offset, d->fr.show_frame,
                            d->fr.order_hint);
#endif
#ifdef AV1_BLKDBG
                {
                    static int tgs_on = -1;
                    if (tgs_on < 0)
                        tgs_on = getenv("AV1_TG_SKIP") ? atoi(getenv("AV1_TG_SKIP")) : 0;
                    tg_offset += tgs_on;
                }
#endif
                if (tg_offset < obu.payload_size) {
#ifdef AV1_DBG_TIME
                    struct timespec dt_do0;
                    clock_gettime(CLOCK_MONOTONIC, &dt_do0);
#endif
                    if (decode_one_frame(d, obu.payload + tg_offset,
                                         obu.payload_size - tg_offset) != 0) {
                        AV1LOG_IF(do_log, "  frame decode FAILED");
                        return -1;
                    }
#ifdef AV1_DBG_TIME
                    if (dt_on) {
                        struct timespec dt_do1;
                        clock_gettime(CLOCK_MONOTONIC, &dt_do1);
                        double dom = (dt_do1.tv_sec - dt_do0.tv_sec) * 1000.0
                                   + (dt_do1.tv_nsec - dt_do0.tv_nsec) / 1e6;
                        if (dom > 1.0)
                            fprintf(stderr, "DOTIME pkt=%d.%d decode=%.1f ms\n",
                                    d->frame_counter, d->obu_seq, dom);
                    }
#endif
                    if (d->fr.show_frame) {
#ifdef AV1_DBG_TIME
                        struct timespec dt_oc0;
                        clock_gettime(CLOCK_MONOTONIC, &dt_oc0);
#endif
                        AV1_PROF_ENTER(AV1_PROF_OUTPUT);
                        output_current_frame(d, rgb_out);
                        AV1_PROF_LEAVE();
#ifdef AV1_DBG_TIME
                        if (dt_on) {
                            struct timespec dt_oc1;
                            clock_gettime(CLOCK_MONOTONIC, &dt_oc1);
                            double ocm = (dt_oc1.tv_sec - dt_oc0.tv_sec) * 1000.0
                                       + (dt_oc1.tv_nsec - dt_oc0.tv_nsec) / 1e6;
                            if (ocm > 1.0)
                                fprintf(stderr, "OCTIME pkt=%d.%d output=%.1f ms\n",
                                        d->frame_counter, d->obu_seq, ocm);
                        }
#endif
                        got_frame = 1;
                    }
#ifdef AV1_PROFILE
                    av1_prof_report(d->frame_counter);
#endif
                }
            }
            break;
        }
        case AV1_OBU_TILE_GROUP:
            if (have_pending_header) {
                if (decode_one_frame(d, obu.payload, obu.payload_size) != 0) {
                    AV1LOG_IF(do_log, "  tile group decode FAILED");
                    return -1;
                }
                have_pending_header = 0;
                if (d->fr.show_frame) {
                    AV1_PROF_ENTER(AV1_PROF_OUTPUT);
                    output_current_frame(d, rgb_out);
                    AV1_PROF_LEAVE();
                    got_frame = 1;
                }
#ifdef AV1_PROFILE
                av1_prof_report(d->frame_counter);
#endif
            }
            break;
        default:
            break;
        }
#ifdef AV1_DBG_TIME
        if (dt_on && obu.type < 32) {
            clock_gettime(CLOCK_MONOTONIC, &dt_tsc);
            dt_obu[obu.type] += DT_NOW() - dt_c0;
        }
#undef DT_NOW
#endif
        pos += obu_total;
        /* between-OBUs progress hook - observer only, fires on
         * this thread; lets the player present frames while a long
         * multi-OBU altref pyramid is still decoding. */
        if (d->obu_hook) d->obu_hook(d->obu_hook_ctx);
    }
#ifdef AV1_DBG_TIME
    if (dt_on && dt_any) {
        struct timespec dt_ts1;
        clock_gettime(CLOCK_MONOTONIC, &dt_ts1);
        double wall = (dt_ts1.tv_sec - dt_ts0.tv_sec) * 1000.0
                    + (dt_ts1.tv_nsec - dt_ts0.tv_nsec) / 1e6;
        if (wall > 1.0)
            fprintf(stderr, "DTIME pkt=%d wall=%.1f SEQ=%.1f FH=%.1f "
                    "FR=%.1f TG=%.1f META=%.1f TD=%.1f other=%.1f\n",
                    d->frame_counter, wall,
                    dt_obu[1], dt_obu[3] + dt_obu[25], dt_obu[6],
                    dt_obu[4], dt_obu[5], dt_obu[2],
                    wall - dt_obu[1] - dt_obu[3] - dt_obu[25] - dt_obu[6]
                    - dt_obu[4] - dt_obu[5] - dt_obu[2]);
    }
#endif
    return got_frame ? 0 : -1;
}

/* ---- twin-test hooks (scripts/s84_mfwalk_test.c) ----
 * Non-static aliases so the randomized equivalence harness can drive
 * BOTH walk twins on shared grids without duplicating kernel source.
 * Compile-time only (-DAV1_MFWALK_TEST); never in player builds. */
#ifdef AV1_MFWALK_TEST
void mfwalk_scalar_t(const av1_mi_grid_t *g, const uint8_t *take16,
                     const int *dtab16, size_t k0, size_t k1,
                     int8_t *mf_rf, int16_t *mf_mv) {
    mfwalk_scalar(g, take16, dtab16, k0, k1, mf_rf, mf_mv, 0, 0, 0);
}
void mfwalk_avx2_t(const int8_t *refframes, const int16_t *mvs,
                   const uint8_t *take16, size_t k0, size_t k1,
                   int8_t *mf_rf, int16_t *mf_mv) {
    mfwalk_avx2(refframes, mvs, take16, k0, k1, mf_rf, mf_mv);
}
int mfwalk_level_t(void) { return av1_mfw_level(); }
#endif

/* ---- header-only seek-planner scanner ----------------
 * See av1dec.h for the API contract. Everything below reuses the
 * decoder's own parsers verbatim (parse_obu_header / parse_sequence_
 * header / parse_frame_header) so the planner can never drift from
 * the decode path's reading of a sample. The context is a plain
 * zeroed av1dec_t: parse_frame_header only ever writes scalar fields
 * (f->*, d->ref_type/ref_valid/ref_order_hint/saved_grain), so no
 * frame buffers are needed and a struct copy is a complete snapshot.
 * The decode path itself is NOT touched by any of this. */
typedef struct {
    av1dec_t d;          /* scalar parse state only */
    int have_cfg;
} av1scan_ctx_t;

void *av1scan_create(const uint8_t *av1c, size_t size) {
    if (!av1c || size < 5) return NULL;
    av1scan_ctx_t *c = (av1scan_ctx_t *)calloc(1, sizeof *c);
    if (!c) return NULL;
    /* av1C walker = av1dec_set_config on the zeroed parse context:
     * it only calls parse_obu_header + parse_sequence_header. */
    if (av1dec_set_config(&c->d, av1c, size) <= 0) {
        free(c);
        return NULL;
    }
    c->have_cfg = 1;
    return c;
}

void av1scan_reset(void *ctx) {
    av1scan_ctx_t *c = (av1scan_ctx_t *)ctx;
    if (!c) return;
    /* mirror "decoder destroyed + recreated + set_config": sequence
     * header kept, every reference-slot field cleared (a fresh
     * av1dec_t has ref_type[] zeroed = KEY, ref_valid[] = 0). */
    av1_seq_t keep_seq = c->d.seq;
    int keep_have = c->d.have_seq;
    memset(&c->d, 0, sizeof c->d);
    c->d.seq = keep_seq;
    c->d.have_seq = keep_have;
}

void av1scan_destroy(void *ctx) {
    free(ctx);
}

void av1scan_snapshot(void *dst, const void *src) {
    av1scan_ctx_t *d = (av1scan_ctx_t *)dst;
    const av1scan_ctx_t *s = (const av1scan_ctx_t *)src;
    if (!d || !s) return;
    /* struct copy: the context owns no allocations, so the copy is a
     * complete, independent snapshot of the scalar parse state. */
    *d = *s;
}

int av1scan_sample(void *ctx, const uint8_t *sample, size_t size,
                   av1_scan_hdr_t *out, int max_out) {
    av1scan_ctx_t *c = (av1scan_ctx_t *)ctx;
    if (!c || !c->have_cfg || !sample || !out || max_out <= 0) return -1;
    av1dec_t *d = &c->d;
    int pos = 0, n = 0;
    while (pos < (int)size) {
        obu_t obu;
        int total = parse_obu_header(sample + pos, (int)size - pos, &obu);
        if (total <= 0) return -1;
        if (obu.type == AV1_OBU_FRAME ||
            obu.type == AV1_OBU_FRAME_HEADER ||
            obu.type == AV1_OBU_REDUNDANT_FRAME_HEADER) {
            if (n >= max_out) return -1;
            int hbits = 0;
            int rc = parse_frame_header(d, obu.payload, obu.payload_size,
                                        &hbits);
            if (rc < 0) return -1;
            av1_scan_hdr_t *o = &out[n++];
            memset(o, 0, sizeof *o);
            o->show_existing = (rc == 1);
            o->frame_type = d->fr.frame_type;
            o->show_frame = d->fr.show_frame;
            if (rc == 1) {
                o->sef_slot = d->fr.show_existing_slot;
                o->refresh = d->fr.refresh_frame_flags;  /* 0 or 255 */
                o->sef_of_key = (o->refresh == 255);
            } else {
                o->refresh = d->fr.refresh_frame_flags;
                o->has_refs = (d->fr.frame_type == AV1_INTER_FRAME ||
                               d->fr.frame_type == AV1_SWITCH_FRAME);
                if (o->has_refs) {
                    /* the decoder does not implement short signaling
                     * either (set_frame_refs is a no-op) -- a stream
                     * using it would not decode right, so the planner
                     * must not skip anything in it. */
                    if (d->fr.frame_refs_short_signaling) return -1;
                    for (int i = 0; i < 7; i++)
                        o->refs[i] = d->fr.ref_frame_idx[i];
                    /* the mfmv chain flag: this frame reads temporal
                     * candidates at decode AND runs the motion-field
                     * estimation at its end (the same flag gates both).
                     * The closure must model the chain or its skips
                     * corrupt every TMVP read above them. */
                    o->umv = d->fr.use_ref_frame_mvs;
                } else {
                    for (int i = 0; i < 7; i++) o->refs[i] = -1;
                }
            }
            /* advance the shadow slot map EXACTLY like the decode path
             * (end-of-frame ref_type updates + the SEF-of-key copy) --
             * per frame, immediately: a stacked sample may carry
             * [altref (refreshes slot), SEF (reads that slot)]. */
            if (o->show_existing) {
                if (o->sef_of_key) {
                    for (int sl = 0; sl < AV1_NUM_REF_FRAMES; sl++)
                        d->ref_type[sl] = d->ref_type[o->sef_slot];
                }
            } else {
                for (int sl = 0; sl < AV1_NUM_REF_FRAMES; sl++)
                    if ((o->refresh >> sl) & 1)
                        d->ref_type[sl] = o->frame_type;
            }
        } else if (obu.type == AV1_OBU_SEQUENCE_HEADER &&
                   obu.payload_size > 0) {
            /* in-band sequence refresh: keep the shadow current, same
             * as the decode path would. */
            parse_sequence_header(d, obu.payload, obu.payload_size);
        }
        pos += total;
    }
    return n;
}

/* debug: scratch poisoning probe (the churn-corruption hunt) */
av1dec_t *av1dbg_co(void);
av1dec_t *av1dbg_co(void) { extern av1dec_t *av1ff_co_dbg(void);
    return av1ff_co_dbg(); }
void av1dbg_scr_poison(void);
void av1dbg_scr_poison(void) {
    for (int i = 0; i < AV1_NUM_REF_FRAMES; i++) {
        if (g_scr_mv[i]) memset(g_scr_mv[i], 0x55, g_scr_nmi_cap * 2);
        if (g_scr_rf[i]) memset(g_scr_rf[i], 0x55, g_scr_nmi_cap);
        if (g_scr_seg[i]) memset(g_scr_seg[i], 0x55, g_scr_nmi_cap);
    }
}
