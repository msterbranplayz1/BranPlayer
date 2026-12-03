/* ============================================================================
 *  opus_ec.h -- the BranOpus entropy decoder, written from RFC 6716.
 *
 *  PROVENANCE: every operation below transcribes the normative text of
 *  RFC 6716 sections 4.1.1 through 4.1.6.2: the (val, rng) state
 *  definition, the initialization constants, the symbol decode/update
 *  rules including the fl==0 special case, the renormalization byte
 *  pipeline with its single carried bit, the raw-bit packing at the
 *  frame tail, the uniform-integer split, and the bit-usage estimators
 *  (implemented as the spec's own r_Q15 iteration, not as a lookup
 *  table).  No reference-implementation code is reproduced; the section
 *  number each constant or rule comes from is cited at the point of use.
 *
 *  ONE EXCEPTION -- the Laplace context (zrc_laplace): RFC 6716 4.3.2.1
 *  defines the coarse-energy error distribution only by name and
 *  delegates the exact symbol layout to the reference implementation's
 *  laplace.c.  The layout marked [REFDATA] below is reference-defined
 *  normative data, reproduced bit-exactly under the BSD-3-Clause grant
 *  from the libopus rightsholders (see OPUS_ATTRIBUTION in the source
 *  root): P(0)=fs/32768, a magnitude ladder in steps of 2*fs filtered by
 *  decay, a flat 1/32768 tail, and the sign folded below the magnitude.
 * ==========================================================================*/
#ifndef Z_OPUS_EC_H
#define Z_OPUS_EC_H

#include <stdint.h>

/* ---- constants, all from the RFC text ------------------------------------ */
#define ZRC_RENORM_W    8        /* bits folded in per renorm step (4.1.2.1) */
#define ZRC_VAL_MASK    0x7FFFFFFFu /* val < 2^31 (4.1.2.1)                  */
#define ZRC_RNG_FLOOR   (1u << 23)  /* invariant: rng > 2^23 (4.1.2.1)       */
#define ZRC_LAP_TOTAL   32768u   /* Laplace context total (4.3.2.1)          */
#define ZRC_LAP_NMIN    16       /* [REFDATA] ladder constant, laplace.c     */
#define ZRC_LAP_MINP    1        /* [REFDATA] tail probability, laplace.c    */

/* Range decoder state.  RFC 6716 4.1: (val, rng) where "val represents the
 * difference between the high end of the current range and the actual coded
 * value, minus one, and rng represents the size of the current range";
 * `used` is the whole-bit counter of 4.1.6; the front and tail cursors
 * implement the two-ended packing of Figure 12. */
typedef struct {
    const uint8_t *buf;   /* the whole frame                                */
    uint32_t len;         /* frame size in bytes                            */
    uint32_t front;       /* next byte the range coder consumes             */
    uint32_t tail_bits;   /* raw bits consumed so far, from the frame end   */
    unsigned carry;       /* the one bit carried between input bytes        */
    uint32_t rng;         /* current range width                            */
    uint32_t val;         /* high end minus actual minus one                */
    uint32_t share;       /* rng/ft of the pending symbol (update scratch)  */
    int used;             /* whole bits consumed (tell bookkeeping, 4.1.6)  */
    int bad;              /* nonzero once the stream left the model         */
} zrc_t;

/* 1-based index of the highest set bit; zrc_ilog(0) == 0 (RFC "ilog"). */
static inline int zrc_ilog(uint32_t v)
{
    return v ? 32 - __builtin_clz(v) : 0;
}

/* ---- renormalization (RFC 6716 4.1.2.1) ----------------------------------
 * "sets rng to (rng<<8)", reads the next byte, forms the 8-bit sym from the
 * carried bit (high) plus the top 7 bits of the new byte, buffers the low
 * bit, and sets val = ((val<<8) + (255-sym)) & 0x7FFFFFFF.  Missing input
 * bytes contribute zero (4.1.2.1 last paragraph). */
static inline void zrc_renorm(zrc_t *rc)
{
    while (rc->rng <= ZRC_RNG_FLOOR) {
        unsigned b = (rc->front < rc->len) ? rc->buf[rc->front++] : 0;
        unsigned sym = (rc->carry << 7) | (b >> 1);
        rc->carry = b & 1;
        rc->rng <<= ZRC_RENORM_W;
        rc->val = ((rc->val << ZRC_RENORM_W) + (255u - sym)) & ZRC_VAL_MASK;
        rc->used += ZRC_RENORM_W;
    }
}

/* ---- initialization (RFC 6716 4.1.1) --------------------------------------
 * rng = 128, val = 127 - (b0>>1), the low bit of b0 is carried into the
 * first renormalization, which runs immediately.  The bit counter starts
 * at 9 "just before the initial renormalization completes" (4.1.6), i.e.
 * it reaches 33 after the three renorm steps. */
static inline void zrc_init(zrc_t *rc, const uint8_t *buf, unsigned len)
{
    rc->buf = buf;
    rc->len = len;
    rc->front = 0;
    rc->tail_bits = 0;
    rc->carry = 0;
    rc->used = 9;
    rc->bad = 0;
    rc->share = 0;
    unsigned b0 = len ? buf[0] : 0;
    rc->front = 1;
    rc->rng = 128;
    rc->val = 127 - (b0 >> 1);
    rc->carry = b0 & 1;
    zrc_renorm(rc);
}

/* ---- symbol decode, first step (RFC 6716 4.1.2) ---------------------------
 * fs = ft - min(val/(rng/ft) + 1, ft), integer division. */
static inline unsigned zrc_symbol(zrc_t *rc, unsigned ft)
{
    unsigned q;
    rc->share = rc->rng / ft;
    q = rc->val / rc->share;
    return ft - (q + 1 < ft ? q + 1 : ft);
}

/* Power-of-two-total variant (RFC 6716 4.1.3.1: equivalent to zrc_symbol
 * with ft = 1<<ftb, with the rng/ft division replaced by a shift). */
static inline unsigned zrc_symbol_bin(zrc_t *rc, unsigned ftb)
{
    unsigned ft = 1u << ftb;
    unsigned q;
    rc->share = rc->rng >> ftb;
    q = rc->val / rc->share;
    return ft - (q + 1 < ft ? q + 1 : ft);
}

/* ---- symbol decode, second step (RFC 6716 4.1.2) --------------------------
 * val -= (rng/ft)*(ft - fh);  rng = (rng/ft)*(fh - fl) when fl > 0, else
 * rng -= (rng/ft)*(ft - fh)  (the special first-symbol case that parks all
 * truncation error on symbol 0). */
static inline void zrc_advance(zrc_t *rc, unsigned fl, unsigned fh, unsigned ft)
{
    uint32_t low = rc->share * (ft - fh);
    rc->val -= low;
    rc->rng = fl ? rc->share * (fh - fl) : rc->rng - low;
    zrc_renorm(rc);
}

/* ---- binary symbol (RFC 6716 4.1.3.2) --------------------------------------
 * P(1) = 1/2^logp.  Spelling out the stated equivalence: the "1" occupies
 * the val interval [0, rng/ft) of the total rng, so one bit decides it and
 * the losing side shrinks rng by exactly rng/ft. */
static inline int zrc_bit(zrc_t *rc, unsigned logp)
{
    uint32_t s = rc->rng >> logp;
    int one = rc->val < s;
    if (!one)
        rc->val -= s;
    rc->rng = one ? s : rc->rng - s;
    zrc_renorm(rc);
    return one;
}

/* ---- inverse-CDF table symbol (RFC 6716 4.1.3.3) ---------------------------
 * ft = 1<<ftb.  icdf[k] stores ft - fh[k], fl[0] is 0, and the table ends
 * with a 0 entry (fh == ft).  Spec form: decode fs, scan for the first k
 * with fs < ft - icdf[k], then advance with (fl, fh).  The scan is bound to
 * terminate at the final entry because fs < ft always holds. */
static inline int zrc_icdf(zrc_t *rc, const uint8_t *icdf, unsigned ftb)
{
    unsigned ft = 1u << ftb;
    unsigned fs = zrc_symbol_bin(rc, ftb);
    int k;
    unsigned fh;
    for (k = 0; ; k++) {
        fh = ft - icdf[k];
        if (fs < fh)
            break;
    }
    zrc_advance(rc, k ? ft - icdf[k - 1] : 0, fh, ft);
    return k;
}

/* ---- raw bits (RFC 6716 4.1.4) ---------------------------------------------
 * Packed backwards from the end of the frame: the first bit read is the LSB
 * of the last byte, then upward within that byte, then the LSB of the
 * penultimate byte, and so on.  Overlap with bytes the range coder has
 * consumed is expected and allowed (4.1.4, Figure 13). */
static inline uint32_t zrc_raw(zrc_t *rc, unsigned nbits)
{
    uint32_t v = 0;
    unsigned i;
    for (i = 0; i < nbits; i++) {
        uint32_t g = rc->tail_bits;
        uint8_t byte = (g >> 3) < rc->len ? rc->buf[rc->len - 1 - (g >> 3)] : 0;
        v |= (uint32_t)((byte >> (g & 7)) & 1) << i;
        rc->tail_bits++;
    }
    rc->used += (int)nbits;
    return v;
}

/* ---- uniformly distributed integer (RFC 6716 4.1.5) ------------------------
 * One of ft equiprobable values 0..ft-1.  ftb = ilog(ft-1); if ftb <= 8 the
 * whole value is one range symbol; otherwise the top 8 bits are a range
 * symbol over ((ft-1)>>(ftb-8))+1 values and the rest are raw bits.  A
 * result >= ft means the frame is corrupt: saturate to ft-1 and flag it
 * (4.1.5, last paragraph). */
static inline uint32_t zrc_uniform(zrc_t *rc, uint32_t ft)
{
    uint32_t t;
    int ftb = zrc_ilog(ft - 1);
    if (ftb > 8) {
        uint32_t hi_ft = ((ft - 1) >> (ftb - 8)) + 1;
        unsigned hi = zrc_symbol(rc, (unsigned)hi_ft);
        zrc_advance(rc, hi, hi + 1, (unsigned)hi_ft);
        t = ((uint32_t)hi << (ftb - 8)) | zrc_raw(rc, (unsigned)(ftb - 8));
        if (t >= ft) {
            rc->bad = 1;
            t = ft - 1;
        }
        return t;
    }
    t = zrc_symbol(rc, (unsigned)ft);
    zrc_advance(rc, (unsigned)t, (unsigned)t + 1, (unsigned)ft);
    return t;
}

/* ---- bit usage, whole bits (RFC 6716 4.1.6.1) -------------------------------
 * (used - ilog(rng)); a fresh decoder reports 1 bit, reserved for encoder
 * termination. */
static inline int zrc_bits_used(zrc_t *rc)
{
    return rc->used - zrc_ilog(rc->rng);
}

/* ---- bit usage, 1/8-bit precision (RFC 6716 4.1.6.2) ------------------------
 * The spec's own procedure: r_Q15 = rng >> (lg-16) lands in [32768,65536);
 * each of three rounds squares r (dropping 15 fraction bits), appends the
 * new integer bit to lg, and halves r if that bit was set.  Returns
 * used*8 - lg. */
static inline uint32_t zrc_bits_used_frac(zrc_t *rc)
{
    int lg = zrc_ilog(rc->rng);
    uint32_t r = rc->rng >> (lg - 16);
    int i;
    for (i = 0; i < 3; i++) {
        r = (r * r) >> 15;
        if (r >> 16) {
            lg = 2 * lg + 1;
            r >>= 1;
        } else {
            lg = 2 * lg;
        }
    }
    return (uint32_t)(rc->used * 8) - (uint32_t)lg;
}

/* ---- Laplace context for the coarse energies [REFDATA] ---------------------
 * RFC 6716 4.3.2.1 names the distribution and its (fs, decay) parameters
 * (from the e_prob_model table) but delegates the symbol layout to the
 * reference laplace.c.  Layout, bit-exact: P(0) = fs/32768; each magnitude
 * level m >= 1 costs 2*fs_m with fs_{m+1} = decay-filtered 2*fs_m; once the
 * ladder width falls to the 1/32768 floor the remaining interval is spent
 * in (sign, +1 magnitude) pairs; the sign occupies the lower half of the
 * magnitude's interval. */
static inline uint32_t zrc_laplace_next_fs(uint32_t fs, int decay)
{
    uint32_t span = ZRC_LAP_TOTAL - 2 * ZRC_LAP_NMIN - fs;
    return (span * (uint32_t)(16384 - decay)) >> 15;
}

static inline int zrc_laplace(zrc_t *rc, uint32_t fs0, int decay)
{
    uint32_t fm = zrc_symbol_bin(rc, 15);
    int mag = 0;
    uint32_t lo = 0;                 /* low edge of the pending interval    */
    uint32_t step = fs0;             /* width of the pending interval       */
    if (fm >= fs0) {
        mag = 1;
        lo = fs0;
        step = zrc_laplace_next_fs(fs0, decay) + 1;
        while (step > 1 && fm >= lo + 2 * step) {
            step *= 2;
            lo += step;
            step = ((step - 2 * ZRC_LAP_MINP) * (uint32_t)decay) >> 15;
            step += ZRC_LAP_MINP;
            mag++;
        }
        if (step <= 1) {             /* flat tail: 1/32768 per outcome      */
            uint32_t pairs = (fm - lo) >> 1;
            mag += (int)pairs;
            lo += 2 * pairs;
        }
        if (fm < lo + step)
            mag = -mag;              /* sign sits below the magnitude       */
        else
            lo += step;
    }
    zrc_advance(rc, lo, (lo + step < ZRC_LAP_TOTAL) ? lo + step : ZRC_LAP_TOTAL,
                ZRC_LAP_TOTAL);
    return mag;
}

#endif /* Z_OPUS_EC_H */
