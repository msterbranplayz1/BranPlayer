/* av1_tile.h -- tile decode context shared between av1_tile.c and
 * av1_inter.c. Internal to the AV1 decoder.*/
#ifndef AV1_TILE_H
#define AV1_TILE_H
#include "av1_internal.h"

/* S-LANE: worker-lane budget from the PHYSICAL core count.
 * Both live in av1_tile.c; see the implementation comment there. */
int av1_phys_cpus(void);
int av1_lane_budget(int logical);

#ifdef AV1_CANARY
#define AV1_CANFIELD(name) uint32_t can_##name;
#else
#define AV1_CANFIELD(name)
#endif

/* symbol census: -DAV1_PROFILE -DAV1_CENSUS builds only (the
 * counters sit inside cur_symbol, so timing drills must NOT define
 * AV1_CENSUS -- prof_drill measures a census-free build). Counts
 * symbols by alphabet size, decoded value and search-loop iterations
 * so the entropy campaign can target the actual distribution.
 * Production builds compile none of this. */
#if defined(AV1_CENSUS)
extern unsigned long long av1i_census[8][24]; /* [kind][bucket] */
/* kinds: 0=sym-N 1=sym-val 2=bool 3=lit-bit 4=ns 5=search-iter
 * 6=coeffs(): 0=TU entered 1=all_zero eob=eob histogram
 * 7=coeffs(): 0=br-loop entered 1=golomb entered 2=sign bools */
#define AV1_CENSUS_INC(k, b) \
    av1i_census[(k)][(b) < 24 ? (b) : 23]++
void av1_census_report(void);
#else
#define AV1_CENSUS_INC(k, b) ((void)0)
#endif /* census */

/* ------------------------------------------------------------------ */
/* MSAC register-resident cursor (, extended to the */
/* whole superblock). The full symbol-decoder state lives in a        */
/* stack-local struct for the duration of one superblock: every      */
/* SYM/BOOL/LIT/NS read (mode tree, MV, palette, LR params, coeffs)  */
/* decodes from registers instead of round-tripping t->msac through  */
/* L1 per symbol (~8 mem ops saved per symbol). load at SB start,    */
/* flush at SB end (decode_tile). Compile twin: -DAV1_MSAC_NO_CURSOR */
/* (and all debug builds) decode from t->msac exactly as before --   */
/* identical source at the call sites in both modes.                  */
/* ------------------------------------------------------------------ */
#if !defined(AV1_BLKDBG) && !defined(AV1_BLOCK_STATS) && \
    !defined(AV1_TRACE_LABELS) && !defined(AV1_MSAC_NO_FAST) && \
    !defined(AV1_MSAC_NO_CURSOR)
#define AV1_MSAC_CURSOR 1
#endif

#ifdef AV1_MSAC_CURSOR

#include <emmintrin.h>   /* SSE2: n4 cdf adaptation (baseline x86-64) */

typedef struct {
    const uint8_t *data;
    int size;
    uint64_t buf;         /* bitbuf */
    int cnt;              /* bitcnt */
    int pos;              /* bitpos */
    uint32_t val;         /* sym_val */
    uint32_t range;       /* sym_range */
    int maxbits;          /* sym_max_bits */
    uint64_t syms;        /* symbols (budget counter) */
    int err;              /* error */
    int upd;              /* allow_update (tile-constant, never flushed) */
} av1_cur_t;

static inline void cur_load(av1_cur_t *k, av1_msac_t *m) {
    k->data = m->data; k->size = m->size;
    k->buf = m->bitbuf; k->cnt = m->bitcnt; k->pos = m->bitpos;
    k->val = m->sym_val; k->range = m->sym_range;
    k->maxbits = m->sym_max_bits;
    k->syms = m->symbols; k->err = m->error;
    k->upd = m->allow_update;
}
static inline void cur_flush(av1_msac_t *m, av1_cur_t *k) {
    m->bitbuf = k->buf; m->bitcnt = k->cnt; m->bitpos = k->pos;
    m->sym_val = k->val; m->sym_range = k->range;
    m->sym_max_bits = k->maxbits;
    m->symbols = k->syms; m->error = k->err;
}
/* batched refill: 48 bits per memcpy while >= 6 bytes remain; the
 * byte-loop tail matches the reference's zero-past-end semantics. */
static inline uint32_t cur_bits(av1_cur_t *k, int numBits) {
    if (k->cnt < 15) {
        int left = k->size - (k->pos >> 3);
        if (left >= 6) {
            uint64_t w;
            memcpy(&w, k->data + (k->pos >> 3), 6);
            w = __builtin_bswap64(w) >> 16;
            k->buf = (k->buf << 48) | w;
            k->cnt += 48;
            k->pos += 48;
        } else {
            while (k->cnt < 15) {
                uint32_t b = 0;
                if (left > 0) { b = k->data[k->pos >> 3]; left--; }
                k->buf = (k->buf << 8) | b;
                k->cnt += 8;
                k->pos += 8;
            }
        }
    }
    uint32_t v = (uint32_t)((k->buf >> (k->cnt - numBits)) &
                            ((1u << numBits) - 1u));
    k->cnt -= numBits;
    return v;
}
/*: a branch-free small-alphabet twin of this loop (N<=4 with
 * parallel cur_s evaluation + cmov select) measured EQUAL to this loop
 * in isolation (2.8 ns/sym both, 20M-symbol replay) and only bloated
 * the body past GCC's inline threshold -- the outlined call cost more
 * than the loop ever did. The original loop IS the fast path; the
 * census counters below stay (profile+census builds only). */
/* the generic reader now carries always_inline. kept it
 * outlined because GCC's inline heuristics refused at 19 sites and
 * the call round-trip was measured at ~5-8ns/symbol in context; with
 * the n2/n4 twins pulling the two hottest alphabets out, what remains
 * through this body (eob_pt N=5..11 once per TU, mode-tree N=3..16,
 * av1_inter MV reads) is still ~0.5M outlined calls on a heavy frame.
 * N is a literal at every call site, so the compiler constant-folds
 * the adaptation-rate flags and loop bounds per site. The klvl loop
 * is untouched (KSYM4/KSYM2 go to the dedicated twins). If a site
 * regresses from register pressure, give it a twin like n2/n4. */
static inline __attribute__((always_inline)) int cur_symbol(av1_cur_t *k,
                                                            uint16_t *cdf,
                                                            int N) {
    if (k->err) return 0;
    k->syms++;
    /* budget check at 4096-symbol granularity (the latch
     * point moves to the first boundary past 4M; corrupt-stream
     * semantics gated by the kbisect battery) */
    if ((k->syms & 4095u) == 0 && k->syms > (4u << 20)) {
        k->err = 1;
        return 0;
    }

    const uint32_t val = k->val;
    uint32_t range = k->range;
    const uint32_t rng8 = range >> 8;
    uint32_t cur = range;
    int symbol = -1;
    uint32_t prev;
    /* wide alphabets (mode trees N<=16, eob_pt N<=11,
     * partition 8, mv class 10) walk 8 lanes at a time through the
 * AVX2 twin; small alphabets keep the scalar early-exit (the 
     * census: 84.6% of symbols are N=2/N=4). Fallback -1 = malformed
     * cdf -> the unmodified scalar walk handles the error path. */
    if (N >= 8 && av1_msac_have_avx2()) {
        uint32_t wp, wc;
        int wsym = av1_msac_walk_avx2(cdf, N, val, range, &wp, &wc);
        if (wsym >= 0) { symbol = wsym; prev = wp; cur = wc; }
    }
    if (symbol < 0) {
        do {
            symbol++;
            prev = cur;
            uint32_t f = (1u << 15) - cdf[symbol];
            cur = (rng8 * (f >> EC_PROB_SHIFT_I)) >> (7 - EC_PROB_SHIFT_I);
            cur += EC_MIN_PROB_I * (uint32_t)(N - symbol - 1);
            if (symbol > N + 2) { k->err = 1; return 0; }
        } while (val < cur);
    }
    AV1_CENSUS_INC(0, N);
    AV1_CENSUS_INC(1, symbol);
    AV1_CENSUS_INC(5, symbol + 1);

    range = prev - cur;
    uint32_t nval = val - cur;
    int bits = 15 - av1_floor_log2i(range ? range : 1);
    if (bits > 0) {
        range <<= bits;
        int cap = k->maxbits > 0 ? k->maxbits : 0;
        int numBits = bits < cap ? bits : cap;
        uint32_t newData = cur_bits(k, numBits);
        nval = (newData << (bits - numBits)) ^ (((nval + 1u) << bits) - 1u);
    }
    k->range = range;
    k->val = nval;
    k->maxbits -= bits;

    if (k->upd) {
        int rate = 3 + (cdf[N] > 15) + (cdf[N] > 31) +
                   ((N >= 2) + (N >= 4));
        /* NOTE: an env-gated rewrite of this adaptation
         * (branchless single loop + unrolled N=2/3/4 + the fixed AVX2
         * twin at N >= 12) was bit-exact and A/B'd interleaved over
         * 5 x 200 samples on APG 4K60: 18.23 vs 18.12 ms/frame --
         * neutral-to-negative. The generic reader's N=2/4 traffic is
         * the tail; the volume flows through cur_symbol_n2/_n4
 * below, whose / adaptations are already vectorized.
         * The split loops stay. (The first A/B of this idea was taken
         * against a STALE object -- the header-only edit never
         * recompiled; the bench build script is header-aware now.)
 * The FIX to av1_msac_adapt_avx2's off-by-one (in
         * av1dec.c) stands: the twin was wrong-at-i==symbol since
 *, dead code in cursor builds but a loaded gun. */
        int sn = symbol < N - 1 ? symbol : N - 1;
        int i;
        for (i = 0; i < sn; i++)
            cdf[i] -= (uint16_t)(cdf[i] >> rate);
        for (; i < N - 1; i++)
            cdf[i] += (uint16_t)((32768u - cdf[i]) >> rate);
        cdf[N] += (cdf[N] < 32);
    }
    return symbol;
}

/* hot-site twin: cur_symbol with N fixed to 4 (the coefficient
 * base/br alphabets -- 84.6% of all symbols by census), small enough
 * to survive always_inline into the coeffs() level loop where the
 * generic version is outlined (19 call sites share it; GCC refuses to
 * inline the shared body, and the call+prologue cost ~5-8ns/symbol in
 * context vs 2.8ns measured for the loop itself). Arithmetic is the
 * generic function's with N=4 constant-folded:
 *   - search correction EC_MIN_PROB_I*(N-symbol-1) -> 4*(3-symbol)
 *   - corruption guard symbol > N+2 -> symbol > 6
 *   - adaptation rate flags (N>=2)+(N>=4) -> 2, sn clamp N-1 -> 3
 * Every other line is copied verbatim; the compile twin maps KSYM4 to
 * the generic reader so -DAV1_MSAC_NO_CURSOR builds keep one code path.*/
/* the n4 adaptation's SWAR twin knob (1 = on).
 * BRAN_NOSWAR=1 pins it off at decoder create for A/B. Defined in
 * av1_tile.c; written once before any lane spawns. */
extern int av1_klvl_swar;

static inline __attribute__((always_inline)) int cur_symbol_n4(
    av1_cur_t * restrict k, uint16_t * restrict cdf) {
    if (k->err) return 0;
    k->syms++;
    /* budget check at 4096-symbol granularity (the latch
     * point moves to the first boundary past 4M; corrupt-stream
     * semantics gated by the kbisect battery) */
    if ((k->syms & 4095u) == 0 && k->syms > (4u << 20)) {
        k->err = 1;
        return 0;
    }

    /*: a parallel-search twin (4 concurrent bound multiplies
     * + a count-select + a verbatim serial fallback for the corrupt
     * tail) was proven symbol/state/cdf-identical over 4M randomized
     * states (scripts/n4_twin_test.c) and passed the 69-stream gate,
     * but measured SLOWER in situ (klvl 3.57 -> 3.90ms -O3, stable
     * over interleaved reps): the 4 bounds + select tree bloated the
     * always-inline body past the klvl loop's register budget and
     * GCC turned the select into a branch ladder, costing more than
     * the do-while's mispredicts saved. The serial loop below IS the
     * fast path; register pressure, not the search, is the lever
     * (see the klvl_run leaf in av1_tile.c). */
    const uint32_t val = k->val;
    uint32_t range = k->range;
    const uint32_t rng8 = range >> 8;
    uint32_t cur = range;
    uint32_t prev = range;
    int symbol;
    /* bound ladder: cdf[0..3] pre-extracted with ONE unaligned
     * u64 load, the four bounds unrolled. Entry-for-entry identical
     * to the serial do-while: cur_i = ((rng8 * ((32768-cdf_i) >> 6))
     * >> 1) + 4*(3-i), prev = cur_{i-1}, cur_{-1} = range, found iff
     * val >= cur_i. The per-iteration cdf[symbol] dependent load is
     * off the critical path (the chain per step is now imul->cmp).
     * A stream that falls past symbol 3 (valid n=4 cdfs never do)
     * continues in the VERBATIM serial walk from symbol 4 -- the
     * corrupt-tail path reads cdf[4]=count, cdf[5], ... and hits the
     * same symbol>6 error with the same state (err set, range/val
     * untouched), bit for bit. */
    {
        uint64_t c4;
        memcpy(&c4, cdf, 8);
        uint32_t f = (1u << 15) - (uint32_t)(c4 & 0xFFFFu);
        cur = (rng8 * (f >> EC_PROB_SHIFT_I)) >> (7 - EC_PROB_SHIFT_I);
        cur += EC_MIN_PROB_I * 3u;
        if (val >= cur) { symbol = 0; goto found; }
        prev = cur;
        f = (1u << 15) - (uint32_t)((c4 >> 16) & 0xFFFFu);
        cur = (rng8 * (f >> EC_PROB_SHIFT_I)) >> (7 - EC_PROB_SHIFT_I);
        cur += EC_MIN_PROB_I * 2u;
        if (val >= cur) { symbol = 1; goto found; }
        prev = cur;
        f = (1u << 15) - (uint32_t)((c4 >> 32) & 0xFFFFu);
        cur = (rng8 * (f >> EC_PROB_SHIFT_I)) >> (7 - EC_PROB_SHIFT_I);
        cur += EC_MIN_PROB_I * 1u;
        if (val >= cur) { symbol = 2; goto found; }
        prev = cur;
        f = (1u << 15) - (uint32_t)(c4 >> 48);
        cur = (rng8 * (f >> EC_PROB_SHIFT_I)) >> (7 - EC_PROB_SHIFT_I);
        if (val >= cur) { symbol = 3; goto found; }
        symbol = 3;
        do {
            symbol++;
            prev = cur;
            uint32_t f2 = (1u << 15) - cdf[symbol];
            cur = (rng8 * (f2 >> EC_PROB_SHIFT_I)) >> (7 - EC_PROB_SHIFT_I);
            cur += EC_MIN_PROB_I * (uint32_t)(3 - symbol);
            if (symbol > 6) { k->err = 1; return 0; }
        } while (val < cur);
    }
found:
    AV1_CENSUS_INC(0, 4);
    AV1_CENSUS_INC(1, symbol);
    AV1_CENSUS_INC(5, symbol + 1);

    range = prev - cur;
    uint32_t nval = val - cur;
    int bits = 15 - av1_floor_log2i(range ? range : 1);
    if (bits > 0) {
        range <<= bits;
        int cap = k->maxbits > 0 ? k->maxbits : 0;
        int numBits = bits < cap ? bits : cap;
        uint32_t newData = cur_bits(k, numBits);
        nval = (newData << (bits - numBits)) ^ (((nval + 1u) << bits) - 1u);
    }
    k->range = range;
    k->val = nval;
    k->maxbits -= bits;

    if (k->upd) {
        /* SSE2 adapt. The scalar reader only ever touched lanes
         * 0..2 (cdf[3] is never adapted in the n4 reader; cdf[4] is
         * the count). dec lanes (i < sn): v - (v >> rate); inc lanes
         * (sn <= i < 3): v + ((32768 - v) >> rate); lane 3: kept.
         * Lane arithmetic is exact u16 for every reachable cdf
         * value: entries are <= 32768 by invariant (spec-table init
         * and both adaptation directions preserve the bound), so
         * v - (v>>rate) >= 0 and v + ((32768-v)>>rate) <= 32768 --
         * no wrap, and the 16-bit lane math equals the 32-bit-then-
         * truncate scalar math bit for bit. Masks are computed
         * arithmetically (cmpgt vs the lane ramp) so nothing on the
         * symbol->store chain is a dependent memory load.
         *
 * SWAR specialization for the two CONSTANT-mask
         * shapes. The census on the 4K60 campaign file: symbol 0 is
         * 76.5% of all n4 symbols and symbol >= 3 is 16.6% -- sn=0
         * (pure inc on lanes 0..2) and sn=3 (pure dec) are the ONLY
         * shapes those symbols produce, so the generic SSE2's
         * variable-mask construction (2x set1 + 2x cmpgt + 3x logic)
         * is dead weight for 93% of the traffic. The SWAR forms do
         * the same per-lane u16 math on ONE u64: the packed
         * subtraction 0x8000.. - v never borrows across lanes (every
         * v_i <= 32768 by the invariant above), the packed >> rate
         * is isolated per lane by ANDing the per-lane mask
         * rep16(0xFFFF >> rate) (clean value <= 2^(15-rate) bits;
         * cross-lane contamination starts at bit 16-rate -- the mask
         * kills exactly those), v+inc never carries (sum <= 32768),
         * v-dec never borrows (dec_i <= v_i). Bit-for-bit equal to
         * the SSE2 result for both shapes (proved by the hash gate:
         * A/B twin, output byte-identical). BRAN_NOSWAR=1 restores
         * the pure-SSE2 form (the A/B twin knob). */
        const uint16_t cnt = cdf[4];
        const int rate = 5 + (cnt > 15) + (cnt > 31);
        if (av1_klvl_swar && (symbol == 0 || symbol >= 3)) {
            /* rate is 5..7; three precomputed lane masks with lane 3
             * already zeroed: rep16(0xFFFF>>rate) & ~lane3 */
            static const uint64_t lm3[3] = {
                0x000007FF07FF07FFULL,   /* rate 5 */
                0x000003FF03FF03FFULL,   /* rate 6 */
                0x000001FF01FF01FFULL    /* rate 7 */
            };
            uint64_t c4;
            memcpy(&c4, cdf, 8);
            const uint64_t v = c4 & 0x0000FFFFFFFFFFFFULL;
            uint64_t nv;
            if (symbol == 0) {
                /* sn=0: lanes 0..2 inc, lane 3 kept */
                const uint64_t inc =
                    ((0x8000800080008000ULL - v) >> rate)
                    & lm3[rate - 5];
                nv = (v + inc) | (c4 & 0xFFFF000000000000ULL);
            } else {
                /* sn=3: lanes 0..2 dec, lane 3 kept */
                const uint64_t dec = (v >> rate) & lm3[rate - 5];
                nv = (v - dec) | (c4 & 0xFFFF000000000000ULL);
            }
            memcpy(cdf, &nv, 8);
        } else {
        const int sn = symbol < 3 ? symbol : 3;
        const __m128i ramp = _mm_setr_epi16(0, 1, 2, 3, 0, 0, 0, 0);
        const __m128i decM =
            _mm_cmpgt_epi16(_mm_set1_epi16((short)sn), ramp);  /* i < sn */
        const __m128i part =
            _mm_cmpgt_epi16(_mm_set1_epi16(3), ramp);          /* i < 3 */
        const __m128i incM = _mm_andnot_si128(decM, part);
        const __m128i keepM = _mm_andnot_si128(part, _mm_set1_epi16(-1));
        const __m128i v = _mm_loadl_epi64((const __m128i *)cdf);
        const __m128i dec = _mm_srli_epi16(v, rate);
        const __m128i inc = _mm_srli_epi16(
            _mm_sub_epi16(_mm_set1_epi16((short)32768), v), rate);
        const __m128i nv =
            _mm_or_si128(
                _mm_or_si128(
                    _mm_and_si128(decM, _mm_sub_epi16(v, dec)),
                    _mm_and_si128(incM, _mm_add_epi16(v, inc))),
                _mm_and_si128(keepM, v));
        _mm_storel_epi64((__m128i *)cdf, nv);
        }
        cdf[4] = (uint16_t)(cnt + (cnt < 32));
    }
    return symbol;
}
/* hot-site twin: cur_symbol with N fixed to 2. The mode trees and
 * coefficient paths read binary symbols through the generic outlined
 * reader -- on the LOVELYCAVITY heavy frames N=2 is 31% of all
 * cur_symbol calls (skip/is_inter/intrabc per block, txb_skip per TU,
 * sign per coefficient, eob_extra, drl/MV binaries), so the call
 * round-trip dominates those reads. Closed form: every 2-entry cdf
 * row is [p, 32768, count] -- the terminal entry cdf[1] is 32768 by
 * init (32768-complement storage, real CDF tail = 0) and is never
 * touched by the adaptation loop (both scalar loops stop before
 * N-1=1), so f1 = 0 and cur1 = 0 for every reachable state. The
 * do-while therefore exits at symbol 1 exactly when val < cur0:
 *   f0 = 32768 - cdf[0]
 *   cur0 = (rng8 * (f0 >> 6)) >> 1 + 4*(2-0-1) = ... + 4
 *   symbol = (val < cur0)   [loop continues past s=0 iff val < cur0]
 * Interval update/renorm replicate cur_bool's proven closed form
 * verbatim (same arithmetic the generic loop computes at its exit
 * state); the adaptation is the generic N=2 specialization:
 *   rate = 3 + (cdf[2]>15) + (cdf[2]>31) + (1 + 0)
 *   sn = min(symbol, 1): symbol=1 -> cdf[0] -= cdf[0]>>rate
 *                         symbol=0 -> cdf[0] += (32768-cdf[0])>>rate
 *   cdf[2] += (cdf[2] < 32)
 * Compile twin: -DAV1_MSAC_NO_CURSOR keeps the generic path. */
static inline __attribute__((always_inline)) int cur_symbol_n2(
    av1_cur_t *k, uint16_t *cdf) {
    if (k->err) return 0;
    k->syms++;
    /* budget check at 4096-symbol granularity (the latch
     * point moves to the first boundary past 4M; corrupt-stream
     * semantics gated by the kbisect battery) */
    if ((k->syms & 4095u) == 0 && k->syms > (4u << 20)) {
        k->err = 1;
        return 0;
    }

    /* branchless interval select (same mask construction as
     * cur_bool; N=2 is 25% of stress4k symbols -- skip/is_inter/
     * txb_skip/drl binaries). c0 rides a register through the
     * adaptation below (cdf[0] is not re-read; nothing stores to it
     * in between -- identical value). m1 = all-ones iff val < cur0. */
    const uint32_t c0 = cdf[0];
    const uint32_t cur0 =
        (((k->range >> 8) * ((32768 - c0) >> 6)) >> 1) + 4;
    const uint32_t v2 = k->val;
    const uint32_t r2 = k->range;
    const uint32_t m1 = -(uint32_t)(v2 < cur0);
    int symbol = (int)(m1 & 1u);
    k->range = (m1 & cur0) | (~m1 & (r2 - cur0));
    k->val = v2 - (cur0 & ~m1);
    AV1_CENSUS_INC(0, 2);
    AV1_CENSUS_INC(1, symbol);
    AV1_CENSUS_INC(5, symbol + 1);
    int bits = 15 - av1_floor_log2i(k->range ? k->range : 1);
    if (bits > 0) {
        k->range <<= bits;
        int cap = k->maxbits > 0 ? k->maxbits : 0;
        int numBits = bits < cap ? bits : cap;
        uint32_t newData = cur_bits(k, numBits);
        k->val = (newData << (bits - numBits)) ^
                 (((k->val + 1u) << bits) - 1u);
    }
    k->maxbits -= bits;

    if (k->upd) {
        int rate = 4 + (cdf[2] > 15) + (cdf[2] > 31);
        /* mask-select adaptation, same m1 --
         * sym1: c0 - (c0 >> rate); sym0: c0 + ((32768-c0) >> rate).
         * Both arms are exact u16 range (invariant: 0 <= c0 <= 32768). */
        const uint32_t dec = c0 >> rate;
        const uint32_t inc = (32768u - c0) >> rate;
        cdf[0] = (uint16_t)(c0 + (inc & ~m1) - (dec & m1));
        cdf[2] += (cdf[2] < 32);
    }
    return symbol;
}
/* specialized bool: closed form of the reference's constant local cdf
 * {16384, 32768} walk (same derivation as av1_msac_read_bool_fast) */
static inline int cur_bool(av1_cur_t *k) {
    if (k->err) return 0;
    k->syms++;
    /* budget check at 4096-symbol granularity (the latch
     * point moves to the first boundary past 4M; corrupt-stream
     * semantics gated by the kbisect battery) */
    if ((k->syms & 4095u) == 0 && k->syms > (4u << 20)) {
        k->err = 1;
        return 0;
    }

    const uint32_t cur = ((k->range >> 8) << 7) + 4;
    /* branchless interval select: the bool bit is the most
     * random bit in the stream (adaptive p ~ 1/2; the stress4k
     * census counts 16.1M bools per 120 frames -- signs, drl,
     * golomb bits), so the data-dependent if/else it replaces
     * mispredicted ~half the time. Boolean-mask arithmetic only
     * (no ternary, no if) -- GCC cannot lower this to a branch
 * ladder (the lesson). m1 = all-ones iff val < cur:
     *   sym1: range = cur,         val unchanged
     *   sym0: range = range - cur, val = val - cur
     * Entry-for-entry identical to the closed form it replaces. */
    const uint32_t bv = k->val;
    const uint32_t m1 = -(uint32_t)(bv < cur);
    int symbol = (int)(m1 & 1u);
    k->range = (m1 & cur) | (~m1 & (k->range - cur));
    k->val = bv - (cur & ~m1);
    AV1_CENSUS_INC(2, 0);
    int bits = 15 - av1_floor_log2i(k->range ? k->range : 1);
    if (bits > 0) {
        k->range <<= bits;
        int cap = k->maxbits > 0 ? k->maxbits : 0;
        int numBits = bits < cap ? bits : cap;
        uint32_t newData = cur_bits(k, numBits);
        k->val = (newData << (bits - numBits)) ^
                 (((k->val + 1u) << bits) - 1u);
    }
    k->maxbits -= bits;
    return symbol;
}
/* literal: bit loop of cur_bool, bit-identical to the reference
 * av1_msac_read_literal (bool_fast == bool bit-for-bit, proof) */
static inline uint32_t cur_lit(av1_cur_t *k, int bits) {
    uint32_t x = 0;
    AV1_CENSUS_INC(3, bits);
    for (int i = 0; i < bits; i++)
        x = 2 * x + (uint32_t)cur_bool(k);
    return x;
}
/* NS(n) arithmetic (spec 4.10.10), same structure as av1_msac_ns_read */
static inline uint32_t cur_ns(av1_cur_t *k, int n) {
    AV1_CENSUS_INC(4, n);
    int w = av1_floor_log2i((uint32_t)n) + 1;
    int mm = (1 << w) - n;
    uint32_t v = cur_lit(k, w - 1);
    if ((int)v < mm) return v;
    uint32_t extra = cur_lit(k, 1);
    return (v << 1) - (uint32_t)mm + extra;
}
#endif /* AV1_MSAC_CURSOR */

/* Dual-mode per-tile symbol plumbing: cursor mode decodes from the
 * per-SB register-resident cursor installed by decode_tile (t->curp);
 * the compile twin and all debug builds decode from t->msac exactly
 * as before. Shared by av1_tile.c AND av1_inter.c (MV reads). */
#ifdef AV1_MSAC_CURSOR
#define AV1_TSYM(t, cdf, n)  cur_symbol((av1_cur_t *)(t)->curp, (cdf), (n))
#define AV1_TBOOL(t)         cur_bool((av1_cur_t *)(t)->curp)
#define AV1_TLIT(t, n)       cur_lit((av1_cur_t *)(t)->curp, (n))
#define AV1_TNS(t, n)        cur_ns((av1_cur_t *)(t)->curp, (n))
#else
#define AV1_TSYM(t, cdf, n)  AV1_MSAC_SYM(&(t)->msac, (cdf), (n))
#define AV1_TBOOL(t)         AV1_MSAC_BOOL(&(t)->msac)
#define AV1_TLIT(t, n)       AV1_MSAC_LIT(&(t)->msac, (n))
#define AV1_TNS(t, n)        av1_msac_ns_read(&(t)->msac, (n))
#endif

typedef struct {
    av1dec_t *d;
    av1_msac_t msac;
    av1_cdf_ctx_t *cdf;      /* points at d->tile_ctx during decode */
    void *curp;              /* live av1_cur_t* during SB decode (cursor mode) */

    /* tile bounds (mi units) */
    int MiRowStart, MiRowEnd, MiColStart, MiColEnd;
    int CurrentQIndex;
    int DeltaLF[AV1_FRAME_LF_COUNT];
    int ReadDeltas;
    int gridZeroTo;   /* rows of this tile already zeroed by the
                       * wavefront (rows [gridZeroTo, r+64) pending) */

    /* current block state */
    int MiRow, MiCol, MiSize, bw4, bh4;
    int HasChroma, AvailU, AvailL, AvailUChroma, AvailLChroma;
    int YMode, UVMode, AngleDeltaY, AngleDeltaUV;
    int use_filter_intra, filter_intra_mode;
    int skip, skip_mode, is_inter, segment_id, Lossless;
    int RefFrame[2];
    int PaletteSizeY, PaletteSizeUV;
    int palette_colors_y[AV1_PALETTE_COLORS];
    AV1_CANFIELD(palette_colors_y)
    int palette_colors_u[AV1_PALETTE_COLORS];
    AV1_CANFIELD(palette_colors_u)
    int palette_colors_v[AV1_PALETTE_COLORS];
    AV1_CANFIELD(palette_colors_v)
    int CflAlphaU, CflAlphaV;
    int TxSize, PlaneTxType;
    int ForceTT;   /* test-only tx type override (AV1_BLKDBG builds) */
    av1_mv_t Mv[2];
    int use_intrabc;
    int MaxLumaW, MaxLumaH;

    /* inter state */
    int NumMvFound;
    av1_mv_t RefStackMv[8][2];
    AV1_CANFIELD(RefStackMv)
    int RefMvIdx;
    int new_mv_ctx, zero_mv_ctx, ref_mv_ctx;
    int drl_ctx_stack[3];
    int compound_type, comp_group_idx, compound_idx;
    /* compound_type: 0 COMPOUND_AVERAGE, 1 COMPOUND_DISTANCE,
     * 2 COMPOUND_WEDGE (also wedge_interintra per spec 5.11.30),
     * 3 COMPOUND_DIFFWTD, 4 COMPOUND_INTRA (interintra; blended with
     * the intra mode variant mask, spec 7.11.3.13/7.11.3.14). */
    int motion_mode;         /* 0 SIMPLE, 1 OBMC, 2 LOCALWARP */
    int interintra, interintra_mode, wedge_interintra, wedge_index, wedge_sign;
    int mask_type;           /* COMPOUND_DIFFWTD mask inversion (7.11.3.12) */
    int interp_filter[2];
    av1_mv_t GlobalMvs[2];
    /* perf: per-(frame,ref) affine-GM coefficient cache for
     * setup_global_mv -- the six gm_params and the MV precision are
     * frame constants; this stops the ~3.3k-calls/frame path from
     * re-deriving them (arithmetic identical, A/B-hash gated). */
    int   gmv_cache_frame;
    void *gmv_cache_dec;      /* pool workers reuse tiles across decoders */
    int   gmv_cache_ref[2];
    int   gmv_cache_hp;
    int64_t gmv_c[2][6];
    /* perf: per-(frame,ref) shear cache for the GLOBALMV warp arm --
     * av1_setup_shear over gm_params[refFrame] is a pure function of
     * FRAME constants, but the warp path called it per block (~1.6M
     * times on the seek corpus). Same key discipline as gmv_cache
     * (frame_counter + ref + decoder identity; lives in the zeroed
     * prefix so a fresh tile always starts cold). The cached quadruple
     * IS the function's output for these exact inputs -- bit-exact by
     * construction. */
    int   gshear_cache_frame;
    void *gshear_cache_dec;
    int   gshear_cache_ref;
    int   gshear_cache_valid;
    int   gshear_a, gshear_b, gshear_g, gshear_d;
    int weight[2];

    /* LOCALWARP state (spec 7.11.3.1 steps 2-3; filled by the plane-0
     * invocation of av1_predict_inter, reused by chroma planes).
     * warp_cand_list/warp_num_samples are the find_warp_samples cache
     * filled at parse time (read_motion_mode always runs it before any
     * LOCALWARP block can be selected). */
    int warp_num_samples;
    AV1_CANFIELD(warp_cand_list)
    int warp_cand_list[8][4];
    int LocalWarpParams[6];
    int LocalValid;
    int warp_alpha, warp_beta, warp_gamma, warp_delta;

    /* TRAFFIC DIET: this struct is 55,032 bytes and every tile
     * start used to memset all of it (32.5 calls + 1.8MB of zeroing
     * per 4K frame). Only the PREFIX up to AV1_TILE_DIET_OFF needs
     * zero-init: the scalars (read-before-write by design; rlog must
     * start NULL), Quant + MagCache (the 5-neighbor cache's zero-pad
     * invariant, see below) and BlockDecoded (its [0] row/col
     * borders are read for the first SB row/col before any write;
     * sx_fill_rect only covers the current SB's interior). The DIRTY
     * TAIL (Dequant, Residual, CmpMask, ColorMapY/UV) is proven
     * read-after-write by the AV1_TILE_POISON battery: the recon add
     * only reads Dequant/Residual entries the same TU's dequant/itx
     * stage wrote, CmpMask is only read when the zeroed CmpMaskW/H
     * scalars say a mask was cached this tile, and the ColorMaps are
     * only read inside the palette fill loops that wrote them.
     * Poison bytes in the tail change NO decoded bit on the full
     * battery + stress4k + sosorry + the twins. */
    int CmpMaskW, CmpMaskH;  /* luma dims of the cached mask */
    int sbSize4;

    /* Per-tile above/left entropy context scratch (spec 6.4). These
     * arrays are indexed by frame mi column / row (plane-subsampled for
     * the level/dc arrays), but they are logically PER-TILE state: the
     * reset happens at tile start and no tile ever reads another tile's
     * entries. Tiles in the same tile row (row-indexed left arrays) or
     * same tile column (column-indexed above arrays) would race on a
     * shared buffer, so each decoding tile points at its worker's
     * private copy. Buffers are frame-sized, allocated lazily by the
     * decoder and reused. */
    uint8_t *above_level[3], *above_dc[3], *above_seg;
    uint8_t *left_level[3], *left_dc[3], *left_seg;

    /* coeff buffers. layout note: the klvl hot pair MUST stay
     * adjacent at the head of this group -- MagCache used to sit past
     * Dequant+Residual (20KB away) and the per-TU recon writes (16KB
     * Residual sweep between coefficient loops) evicted its lines, so
     * every TU's level loop re-fetched the 5-neighbor mag bytes from
     * L2. Quant+MagCache together are ~5.4KB; the recon operands
 * follow ( past BlockDecoded -- 3.7KB, not the 20KB that
 * broke). */
    int32_t Quant[1024];
    /* clipped-level cache for coefficient base contexts (8.3.2):
     * zero-padded (adjusted TU dims + 5) grid so the 5-neighbor
     * magnitude sum needs no bounds checks; entries past the TU
     * bottom/right stay zero, which is exactly what the bounds-
     * checked loop skipped. Invariant: all-zero between TUs
     * (diet prefix zero at tile start, coeffs_release() after each
     * TU). */
    uint8_t MagCache[37 * 37];
    /* /br-context magnitude cache, same shape/stride/zero
     * padding as MagCache; holds min(level, brCap) per cell (u8:
     * brCap = 15). Written/cleared at the exact MagCache sites. */
    uint8_t BrCache[37 * 37];

    /* per-SB BlockDecoded[plane][y+1][x+1], y,x in -1..sbSize4 */
    uint8_t BlockDecoded[3][35][35];

    int error;

    /* r25 -- THE ABSOLUTE UNIT DEADLINE.  decode_tile stamps this
     * at entry; every in-tile spin (the coefficient loop, the
     * partition walk, the row watchdog, the task replay) checks it
     * IN ADDITION to the global progress clock.  Why both: the
     * progress clock is GLOBAL -- a partial wedge (one node's
     * dependency graph dead while OTHER nodes keep decoding and
     * stamping) keeps the clock alive forever, so a progress-only
     * bound never fires (the exact failure the LF-drain loop's own
     * absolute cap documents).  A tile that runs longer than the
     * deadline in WALL TIME is a wedge by definition, whatever the
     * rest of the process is doing.  Plain long long, no atomics:
     * written once by the owning lane at unit entry, read back by
     * the same lane (or, at teardown, force-bumped to 0 by the
     * join's active quiesce -- a torn read there only flips the
     * verdict to "wedged", the safe direction). */
    long long unit_t0;

    /* LOG2 census (BRAN_TELEM builds only; plain stores, no
     * atomics -- the owning lane is the only writer and the flush
     * to the sample slot is one atomic add per TILE at exit):
     *   cen_eob += eob of every TU (scan positions visited)
     *   cen_nz  += nonzero coefficients decoded
     *   cen_mv  += mvstack family calls (add_ref_mv_candidate,
     *             add_tpl_ref_mv)
     * reset in clear_above_context (tile start) so every decode_tile
     * pass starts from zero regardless of tile reuse. */
#ifdef BRAN_TELEM
    uint32_t cen_eob, cen_nz, cen_mv;
#endif

    /* recon-task logging: when non-NULL, this tile context is in
     * phase 1 (entropy) of the task split -- transform_block logs TUs
     * instead of predicting/reconstructing, and decode_block defers
     * compute_prediction to the recon workers. NULL = inline mode. */
    struct rt_tile_s *rlog;

    /* eob-bounded dequant bookkeeping (reconstruct()).
     * dq_rows = number of tw-wide Dequant rows the TU's nonzero
     * coefficients can reach (>= 1: row 0 holds the DC); coeffs()
     * derives it from the nonzero list for the inline path, the rt
     * replay's scatter loop from its captured records -- both before
     * reconstruct().  In the prefix, so the per-tile zero clears it. */
    int32_t dq_rows;

    /* ---- DFD exact-edge cache (the v1.0.6 bleed round) --------------
     * DisplayFit decodes the pixel domain at half res, but AV1's
     * intra prediction reads BOUNDARY rows/cols of the reconstructed
     * neighborhood at FULL res. The half plane only stores the 2x2
     * area-average of each native sample quad, so an edge gathered
     * from it mixes the boundary-adjacent native row (2y-1 / col
     * 2x-1) 50/50 with the one-farther row/col (2y-2 / 2x-2). With
     * residual-bearing recon those two native rows differ by the
     * residual's per-sample AC, so every intra block's prediction DC
     * inherited half of it -- and the causal DC_PRED chain
     * accumulated the error into the per-region DC drift the field
     * reported as color bleeding (keyframe luma MAD 14 with a
     * -16 top-to-bottom DC drift; the same frame with TRUE native
     * edges measures 0.15).
     *
     * THE ROW HALF lives in the decoder: av1dec_t's ec_shadow
     * (the ODD-ROW SHADOW -- every odd native row, direct-mapped,
     * written span-wise by each TU's FULL odd-row strips: the corner
     * sample (2x-1, 2y-1) and the above-right reach read INTERIOR
     * rows of taller above/above-left neighbors, so a
     * bottom-row-only store left them at the 128 alloc fill and every
     * mixed-height partition poisoned its downstream chain).
     *
     * THE COL HALF lives in the decoder too (the v1.0.6 final
     * round): av1dec_t's ec_colsh (the ODD-COL SHADOW -- every odd
     * native col at EVERY native row, direct-mapped, written full-
     * height by each TU's right-col strip). The per-tile rolling
     * single-column cache it replaced served FOREIGN values
     * whenever the raster Z-order (TL,TR,BL,BR) or a mixed-height
     * band separated a left col from its last write -- the BL/BR
     * blocks read whole-parent-widths-stale columns. Direct mapping
     * has no such class, and being decoder-global it carries NO
     * per-tile plumbing: tiles write tile-column-disjoint positions,
     * so band-parallel stores are race-free. NULL = the legacy
     * half-plane gather (the whole story for the native lane,
     * byte-identical). */

    /* ---- diet boundary: everything below is NOT zeroed at tile
     * start (AV1_TILE_POISON battery proven read-after-write). The
     * canary fields stay adjacent to their arrays (they are set
     * explicitly by av1_tile_canary_init after the diet zero). ---- */
    int32_t Dequant[32 * 32];
    AV1_CANFIELD(Dequant)
    /* Dequant zero watermark -- Dequant[dq_hwm.. 1024) is all
     * zero.  This is a property of the buffer CONTENTS, which the
     * per-tile / per-band prefix zero (av1_tile_diet_zero) leaves
     * alone, so it lives in the dirty tail right behind its buffer and
     * survives tile and frame changes.  reconstruct() dequantizes rows
     * [0, dq_rows), zeroes [need, min(dq_hwm, tw*th)) and re-arms the
     * watermark.  dq_magic re-establishes the invariant on the first
     * TU of a context whose scratch is fresh (malloc'd bank, stack
     * tile) or poisoned: the bank allocator does not clear memory. */
    uint32_t dq_magic;
    int32_t dq_hwm;
    int32_t Residual[64 * 64];
    AV1_CANFIELD(Residual)

    /* compound mask cache (spec 7.11.3.1: the mask processes run for
     * plane == 0 only; 7.11.3.14 subsamples the LUMA mask for chroma).
     * Stores the LUMA-resolution DIFFWTD mask (WEDGE reads the
     * av1_wedge_masks table directly). The diff-weighted mask process
     * (7.11.3.12) fills Mask[i][j] for the FULL block dims with no
     * 64x64 cap -- a 128x128 compound-diffwtd block writes 16384
     * entries (sosorry f27 crash: mask bytes 0x27272727 overrunning
     * ColorMap/BlockDecoded/sbSize4/Quant). Buffer sized for the
     * largest luma block. */
    uint8_t CmpMask[128 * 128];
    AV1_CANFIELD(Quant)
    AV1_CANFIELD(BlockDecoded)
    AV1_CANFIELD(CmpMask)

    /* palette color maps */
    uint8_t ColorMapY[64][64];
    AV1_CANFIELD(ColorMapY)
    uint8_t ColorMapUV[64][64];
    AV1_CANFIELD(ColorMapUV)

    /* the coefficient nonzero list, hoisted out of
     * coeffs()'s stack frame. coeffs() appends every position whose
     * decoded level is nonzero (reverse scan order, its loop
     * direction); rt_log_tu() and coeffs_release() -- both invoked
     * within the same TU, before any nested coeffs() call -- walk it
     * backward to visit exactly those positions in forward scan
     * order. The zero positions of scan[0..eob) hold Quant 0 /
     * MagCache 0 / BrCache 0 by the inter-TU zero invariant, so
     * skipping them outright is value-identical while dropping the
     * per-zero scan+Quant loads (~2/3 of the walk on dense screen
     * content). adjW*adjH <= 1024 bounds the list.
     * Dirty-tail placement: nz is assigned at every coeffs() entry
     * before any read; the list content is only read under nz. */
    uint16_t nzlist[1024];
    int nz;
    /* round 7 (seek speed, the release row-batch): the dirty-row
     * bitmaps coeffs() accumulates beside nzlist.  mcrows bit r:
     * MagCache/BrCache adjusted row r holds at least one stored
     * byte (the nzlist positions with row < adjH); qrows bit r:
     * Quant full-width row r holds at least one nonzero.  Written
     * only at the two klvl store blocks, cleared at every coeffs()
     * entry, consumed + cleared by coeffs_release() -- the same
     * TU-scoped lifetime nz/nzlist have (before any nested coeffs
     * call, after rt_log_tu).  Per-tile scratch, beyond the
     * AV1_TILE_DIET_OFF boundary, per-thread by construction. */
    uint32_t mcrows;
    uint64_t qrows;
} av1_tile_t;

/* byte offset of the traffic-diet boundary (see the struct
 * note above). Everything from Dequant on is dirty scratch. */
#define AV1_TILE_DIET_OFF ((size_t)&((av1_tile_t *)0)->Dequant)

/* av1_inter.c */
void av1_find_mv_stack(av1_tile_t *t, int isCompound);
void av1_assign_mv(av1_tile_t *t, int isCompound);

void av1_predict_inter(av1_tile_t *t, int plane, int x, int y,
                       int w, int h, int cand_row, int cand_col);
int av1_has_overlappable_candidates(av1_tile_t *t);
void av1_find_warp_samples(av1_tile_t *t, int *num_samples);

/* av1_pred.c -- the intra entries take the tile context for the DFD
 * exact-edge cache (the v1.0.6 bleed round; see the ec_row field
 * block above). av1_rt_split_default stays here too (it was
 * declared from av1_internal.h before the move). */
void av1_predict_intra(av1_tile_t *t, int plane, int x, int y,
                       int have_left, int have_above,
                       int have_above_right, int have_below_left,
                       int mode, int log2w, int log2h,
                       const av1_intra_ctx_t *ictx);
int av1_rt_split_default(void);
void av1_predict_chroma_from_luma(av1_tile_t *t, int plane,
                                  int start_x, int start_y, int tx_sz,
                                  int alpha, int max_luma_w,
                                  int max_luma_h);
/* DFD exact-edge cache: the current thread's TU prediction buffer
 * (av1_tile.c's recon-side strip write reads it while the TU's
 * prediction is still live), the pred-side boundary strip write used
 * by the fold-store, the CfL amendment, and the palette path, and
 * the row-slot helpers every row-cache writer/read goes through (the
 * two-slot tagged design lives in the ec_row field block above). */
int16_t *av1_pred_buf(void);
/* DFD v3: the live native-geometry inter pred (nec_write_recon's
 * true-odd inter writes) + the interintra scratch preload. */
const uint8_t *av1_inter_v3_pred(int plane, int *x, int *y, int *w,
                                 int *h);
void av1_inter_v3_preset(int plane, int x, int y, int w, int h,
                         const int16_t *pred_native);
void av1_pred_ec_strips(av1_tile_t *t, int plane, int x, int y,
                        int w, int h);
/* the odd-row shadow accessors (direct-mapped; NULL when the fit
 * lane is off or the row is out of the shadow's range) */
const uint8_t *av1_pred_ec_row_find(av1dec_t *d, int plane, int rowY);
uint8_t *av1_pred_ec_row_slot(av1dec_t *d, int plane, int rowY);

#endif
