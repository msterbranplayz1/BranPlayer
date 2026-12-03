/* ==========================================================================
 * bran_speed.h - the playback-speed engine
 * --------------------------------------------------------------------------
 * WHY THIS FILE EXISTS
 *
 * Through the player had exactly two speeds (1x and a hold-Space 2x)
 * and the 2x was broken for video: the master clock read
 *
 *     clock = wave_clock_base + waveOutGetPosition(device)
 *
 * but the device word counts OUTPUT samples while the audio thread consumes
 * speed-times as many CONTENT samples (2x decimation reads 2*src per output).
 * At 2x the video clock therefore ran at HALF the content rate: video fell
 * further behind audio every second, the progress estimate
 * (current_sample - queued*spb) drifted a full queue-depth ahead, and when
 * the audio track hit EOS the video was only halfway through its frames.
 *
 * The fix is structural, not a x2 patch: every buffer handed to waveOut is
 * now LEDGERED with the exact content span it carries, and the master clock
 * maps the device word through that ledger piecewise-linearly. Because each
 * buffer records its own span, speeds can change at any buffer boundary (the
 * speed-change trim, the momentary Space boost, mid-queue preset picks) with
 * zero re-anchor bookkeeping on the mapping side - a buffer filled at 1.5x
 * simply says so in its entry.
 *
 * Everything here is pure, portable C (no Windows types) so the gate
 * (speed_gate.c) exercises the EXACT code the player runs:
 *
 *   sl_reset      - start a new device-timeline generation (after every
 *                   waveOutReset / speed trim; the lazy origin re-anchors
 *                   the dev axis at the live device word)
 *   sl_submit     - ledger one waveOut buffer: [dev_a,dev_b) device samples
 *                   carrying [con_a,con_b) content samples
 *   sl_map        - device word -> content sample (lerp inside an entry,
 *                   clamp at the generation frontier, miss before the
 *                   window so the caller can fall back)
 *   sl_resample   - phase-continuous linear resampler for one output
 *                   buffer; bit-identical to memcpy at 1x and to the
 *                   classic every-2nd-sample decimation at 2x
 *   sl_presets    - the UI preset ladder (0.25x .. 4x)
 *
 * Threading contract: the ledger is NOT internally locked. The player wraps
 * every call in one critical section (g_sl_cs); the gate is single-threaded.
 * The resampler state (g_rs_phase) is audio-thread private.
 * ========================================================================== */
#ifndef BRAN_SPEED_H
#define BRAN_SPEED_H

/* ---- speed range + the 5-option preset ladder -----------------------
 * 2x, 1.5x, 1x, 0.5x, 0.25x - stored ASCENDING (index 0 = 0.25x).
 * The ENGINE range stays 0.25..4.0 (the clamp is domain knowledge,
 * not UI policy; the hold-Space boost pins at 2.0, the ladder max). */
#define SL_SPD_MIN 0.25
#define SL_SPD_MAX 4.0

static const double sl_presets[] = {
    0.25, 0.5, 1.0, 1.5, 2.0
};
#define SL_NPRESETS ((int)(sizeof(sl_presets) / sizeof(sl_presets[0])))

/* Menu ROW mapping: row 0 is the TOP row = the FASTEST option (2x),
 * row SL_NPRESETS-1 the bottom (0.25x). Shared by the player's
 * speech-bubble menu and the gate, so the on-screen order and the
 * hit-test order can never drift apart. */
static inline double sl_row_preset(int row) {
    int i = SL_NPRESETS - 1 - row;
    if (i < 0) i = 0;
    if (i > SL_NPRESETS - 1) i = SL_NPRESETS - 1;
    return sl_presets[i];
}

static inline double sl_clamp_speed(double s) {
    if (!(s >= SL_SPD_MIN)) s = SL_SPD_MIN;   /* also catches NaN */
    if (s > SL_SPD_MAX) s = SL_SPD_MAX;
    return s;
}

/* Nearest preset index for an arbitrary speed (round to closest). */
static inline int sl_preset_index(double s) {
    s = sl_clamp_speed(s);
    int best = 0;
    double bd = 1e9;
    for (int i = 0; i < SL_NPRESETS; i++) {
        double d = sl_presets[i] > s ? sl_presets[i] - s : s - sl_presets[i];
        if (d < bd) { bd = d; best = i; }
    }
    return best;
}

/* "1x" / "1.5x" / "0.25x" for the badge + panel pills. */
static inline void sl_format_speed(char *buf, int bufsz, double s) {
    if (!buf || bufsz < 8) return;
    if (s >= 0.9995 && s <= 1.0005)
        snprintf(buf, (size_t)bufsz, "1x");
    else if (s >= 9.995)
        snprintf(buf, (size_t)bufsz, "%.0fx", s + 0.0);
    else {
        double v = s * 100.0;
        long iv = (long)(v + (v >= 0 ? 0.5 : -0.5));
        if (iv % 100 == 0) snprintf(buf, (size_t)bufsz, "%dx", (int)(iv / 100));
        else if (iv % 10 == 0) snprintf(buf, (size_t)bufsz, "%.1fx", s);
        else snprintf(buf, (size_t)bufsz, "%.2fx", s);
    }
}

/* ---- the device->content ledger ---------------------------------------- */
#define SL_N 16          /* one entry per waveOut buffer slot */

typedef struct {
    int64_t dev_a, dev_b;   /* device-sample span [a, b) of one buffer  */
    int64_t con_a, con_b;   /* content-sample span it carries            */
} sl_ent_t;

typedef struct {
    sl_ent_t ent[SL_N];
    int      head;          /* slot of the newest entry, -1 = empty      */
    int      count;         /* live entries, 0..SL_N                     */
    int64_t  dev_total;     /* device samples covered this generation    */
    int64_t  dev_origin;    /* device word this generation started at    */
} sl_t;

static inline void sl_reset(sl_t *sl) {
    sl->head = -1;
    sl->count = 0;
    sl->dev_total = 0;
    sl->dev_origin = -1;
}

/* sl_submit: ledger one buffer.
 *  slot     - waveOut buffer index (0..SL_N-1); slots are handed out in
 *             submit order, so walking head backwards walks time backwards
 *  dev_hint - the device word NOW; used as this generation's dev origin on
 *             the FIRST submit after a reset only (post-waveOutReset that
 *             is 0; after a quirk-driver rebase it is the live word, which
 *             re-anchors the axis exactly where playback resumes)
 *  dev_n    - output samples this buffer advances the device
 *             (dwBufferLength / blockalign)
 *  con_a    - content sample the buffer starts at (current_sample at fill)
 *  con_n    - content samples it consumes (src_n; may be 0 for a pure
 *             silence buffer, which maps flat - the clock crawls through
 * it, matching the pre- silence-guard semantics) */
static inline void sl_submit(sl_t *sl, int slot, int64_t dev_hint,
                             int64_t dev_n, int64_t con_a, int64_t con_n) {
    if (!sl || slot < 0 || slot >= SL_N || dev_n <= 0) return;
    if (sl->count == 0) {
        sl->dev_origin = dev_hint >= 0 ? dev_hint : 0;
        sl->dev_total  = sl->dev_origin;
    }
    sl_ent_t *e = &sl->ent[slot];
    e->dev_a = sl->dev_total;
    e->dev_b = sl->dev_total + dev_n;
    e->con_a = con_a;
    e->con_b = con_a + con_n;
    sl->dev_total = e->dev_b;
    sl->head = slot;
    if (sl->count < SL_N) sl->count++;
}

/* sl_map: device word -> content sample.
 * Returns 1 with *out set when the word is inside the live window (lerp
 * inside the playing buffer's entry - exact even when neighbours were
 * filled at different speeds) or at/past the generation frontier (clamp to
 * the newest entry's end = the fill frontier: the honest position when the
 * queue ran dry). Returns 0 when nothing can be said (empty generation, or
 * the word predates the window) so the caller falls back to its estimate. */
static inline int sl_map(const sl_t *sl, int64_t dev_pos, int64_t *out) {
    if (!sl || !out || sl->count <= 0 || sl->head < 0) return 0;
    if (dev_pos >= sl->dev_total) {
        *out = sl->ent[sl->head].con_b;      /* at the frontier */
        return 1;
    }
    int idx = sl->head;
    for (int k = 0; k < sl->count; k++) {
        const sl_ent_t *e = &sl->ent[idx];
        if (dev_pos >= e->dev_a) {
            /* inside this entry (or exactly at its end) */
            int64_t span = e->dev_b - e->dev_a;
            int64_t off  = dev_pos - e->dev_a;
            int64_t cs   = e->con_b - e->con_a;
            if (span <= 0 || off < 0) { *out = e->con_a; return 1; }
            if (off >= span)          { *out = e->con_b; return 1; }
            *out = e->con_a + (off * cs) / span;   /* int64: <= 12000*192000 */
            return 1;
        }
        idx = (idx - 1 + SL_N) % SL_N;
    }
    return 0;   /* before the live window */
}

/* ---- phase-continuous linear resampler ---------------------------------
 * Produces n output samples starting at exact content position pos0,
 * stepping spd content samples per output sample. The caller carries the
 * fractional remainder between buffers (pos0_next = cur_next + phase), so
 * there is no per-buffer phase reset and no seam artifact at any speed.
 *
 * Bit-exactness guarantees (relied upon by the gate AND by the MP3
 * enhancement chain, which is defined for 1x only):
 *   spd == 1.0, phase == 0  ->  output[i] == src[i]                (memcpy)
 *   spd == 2.0, phase == 0  ->  output[i] == src[2i]            (decimation)
 *
 * dst must be pre-zeroed by the caller (the EOF tail stays silent, the
 * same contract the pre- fill loop had with its leading memset).
 * ring_mask < 0 selects the linear buffer; >= 0 selects ring addressing
 * (slot = pos & mask) with a lower-bound guard at the fill frontier.     */
static inline int16_t sl_fetch(const int16_t *s, int ch, int64_t i, int c,
                               int ring_mask) {
    if (ring_mask >= 0)
        return s[(size_t)(((size_t)(i & ring_mask)) * (size_t)ch + (size_t)c)];
    return s[(size_t)(i * ch + c)];
}

static inline void sl_resample(int16_t *dst, int n, int ch, double pos0,
                               double spd, const int16_t *src,
                               int64_t content_hi, int ring_mask,
                               int64_t ring_filled) {
    if (!dst || !src || n <= 0 || ch <= 0) return;
    for (int j = 0; j < n; j++) {
        double sp = pos0 + (double)j * spd;
        int64_t i0 = (int64_t)sp;
        double  f  = sp - (double)i0;
        if (i0 < 0) { i0 = 0; f = 0.0; }
        if (i0 >= content_hi) break;          /* rest of dst stays zeroed */
        if (ring_mask >= 0 && ring_filled > 0) {
            int64_t lo = ring_filled - (int64_t)ring_mask - 1;
            if (i0 < lo) { i0 = lo; f = 0.0; } /* below window: oldest */
        }
        int64_t i1 = i0 + 1;
        int edge = (i1 >= content_hi);
        for (int c = 0; c < ch; c++) {
            int16_t s0 = sl_fetch(src, ch, i0, c, ring_mask);
            int16_t s1 = edge ? s0 : sl_fetch(src, ch, i1, c, ring_mask);
            int32_t v;
            if (f <= 0.0)        v = s0;      /* exact at integer steps:  */
            else if (f >= 1.0)   v = s1;      /* keeps 1x/2x bit-exact    */
            else v = (int32_t)floor((double)s0 + ((double)s1 - (double)s0) * f + 0.5);
            dst[(size_t)j * (size_t)ch + (size_t)c] = (int16_t)v;
        }
    }
}

/* Advance math for one output buffer: given the content cursor, the phase
 * carry, n output samples and the speed, produce the integer content
 * advance and the next phase. Clamped at `left` (content remaining; a
 * negative left means no content at all) so the cursor never runs past
 * EOF; a clamped buffer pins phase to 0 (the next fill's discontinuity
 * detector re-zeroes state anyway).                                  */
static inline void sl_advance(int64_t cur, double phase, int n, double spd,
                              int64_t left, int *src_n, double *next_phase) {
    double pos0 = (double)cur + (phase > 0.0 ? phase : 0.0);
    int64_t want = (int64_t)(pos0 + (double)n * spd);
    int64_t adv = want - cur;
    if (adv < 0) adv = 0;
    if (left < 0) left = 0;
    if (adv > left) adv = left;
    *src_n = (int)adv;
    double pe = pos0 + (double)n * spd - (double)(cur + adv);
    if (!(pe >= 0.0 && pe < 1.0)) pe = 0.0;   /* clamped/NaN: re-zero */
    *next_phase = pe;
}

/* ==========================================================================
 * ---- pitch-preserving time stretch -------------------------
 * --------------------------------------------------------------------------
 * WHY: sl_resample changes the pitch with the speed (2x = chipmunk,
 * 0.5x = deep drone) because it maps output samples onto a faster/slower
 * CONTENT step. The engine below keeps the pitch: it assembles the
 * output from SHORT, OVERLAPPING windows of the input read (mostly) at
 * 1x, re-aligning each window against the tail of the previous one
 * (a waveform-similarity splice search). Time is squeezed by how far
 * each successive read window ADVANCES, not by how fast it is played.
 *
 * THE DUAL-CURSOR DESIGN (the part that keeps the clock exact):
 *   nominal cursor  (double nom_pos) - advances EXACTLY H*spd content
 *                    samples per H output samples. This is the LEDGER /
 *                    master-clock domain: the fill loop's con_a/con_n and
 *                    g_app.current_sample stay exact at every speed, so
 * the clock guarantees survive unchanged.
 *   play cursor     (int64_t q)      - where the audio actually reads.
 *                    Each chunk searches q in [nominal - D, nominal + D]
 *                    for the best waveform match and is bounded so it
 *                    can never drift more than STX_DRIFT content samples
 *                    from the nominal position (bounded local time
 *                    distortion, zero long-term drift).
 *
 * SCORING: normalized cross-correlation between the previous frame's
 * natural tail (pend) and each candidate head. A raw dot product lets a
 * LOUDER period-shifted segment beat the quiet true continuation (the
 * AM-source trap); normalizing by both energies makes the score a true
 * similarity in [-1, 1].
 *
 * SPLICE GEOMETRY (per chunk, output-domain hops of H):
 *   read frame  [q, q + H + W)      - W = crossfade width
 *   emit        out[0..W)  = pend*(1-w) + new*w     (linear crossfade)
 *               out[W..H)  = new[W..H)              (raw pass-through)
 *   next pend   = new[H .. H+W)      - the frame tail = the natural
 *                                       continuation of what was emitted
 * The chunk grid is anchored to ABSOLUTE output position (chunk k covers
 * output [k*H, (k+1)*H)), so the produced waveform is IDENTICAL for any
 * way the caller splits the stream into buffers - per-buffer seams cannot
 * move a crossfade (the property the gate's split-invariance test pins).
 *
 * 1x: spd == 1.0 exactly bypasses everything (straight memcpy, no
 * search, no crossfade) - bit-identical to the pre- 1x path.
 *
 * EOF: a truncated frame crossfades what is there and fades the pend
 * tail out (no full-amplitude stack at the buffer end); the nominal
 * cursor clamps at content_hi so the fill loop's EOS math lands exactly.
 *
 * Everything is integer/double-deterministic: same input + speed +
 * split => same output, every time (no RNG, no time, no outside state).
 * ========================================================================== */
#define STX_H      1024   /* synthesis hop: output samples per chunk  */
#define STX_W      512    /* crossfade width (samples)                */
#define STX_D      256    /* splice search radius (samples)           */
#define STX_DRIFT  1024   /* max |play - nominal| (samples)           */
#define STX_L      (STX_H + STX_W)   /* frame length read per chunk   */
#define STX_CH     2      /* max channels                             */

typedef struct {
    int      ch;             /* 1 or 2 (interleaved)                     */
    double   spd;            /* active speed (live-changable)            */
    int      primed;         /* 0 until the first rebase                  */
    double   base0;          /* content position at out_pos == 0 (fixed
                             * at rebase: the ABSOLUTE consumption map
                             * is content(t) = base0 + t*spd)           */
    double   nom_pos;        /* nominal cursor (search-center domain;
                             * chunk-quantized = base0 + k*H*spd)       */
    int64_t  out_pos;        /* absolute output position emitted so far   */
    int      pend_n;         /* 0 or STX_W (valid samples in pend)        */
    int64_t  pend_pos;       /* content position of pend[0] (flush base)  */
    int16_t  pend[STX_W * STX_CH];
    /* FIFO of chunk output not yet handed to the caller (the chunk grid
     * is absolute; buffers are arbitrary) */
    int      hold_n;
    int16_t  hold[STX_H * STX_CH];
    int      eof;            /* nominal hit content_hi: only fades left  */
    double   map_spd;        /* the speed the base0 map is sloped at      */
} stx_t;

static inline void stx_reset(stx_t *s) {
    memset(s, 0, sizeof *s);
    s->ch = 0;
    s->spd = 1.0;
}

/* Rebase at a content position (track start, seek, trim, ring re-anchor).
 * Also primes the engine; a speed-only change does NOT need a rebase
 * (set s->spd directly - the splice continues seamlessly; the absolute
 * consumption map re-slopes from the CURRENT position because produce()
 * re-derives it, see the speed-change note there). */
static inline void stx_rebase(stx_t *s, int64_t content_pos, double spd,
                              int ch) {
    int keep_ch = s->ch;
    double keep_spd = s->spd;
    memset(s, 0, sizeof *s);
    s->ch = (ch >= 1 && ch <= STX_CH) ? ch : keep_ch;
    if (s->ch < 1) s->ch = 1;
    s->spd = (spd > 0.0) ? spd : keep_spd;
    s->base0 = (double)(content_pos > 0 ? content_pos : 0);
    s->nom_pos = s->base0;
    s->primed = 1;
}

/* ring-aware fetch of one interleaved sample (mirrors sl_fetch) */
static inline int16_t stx_fetch(const int16_t *s, int ch, int64_t i, int c,
                                int ring_mask) {
    if (ring_mask >= 0)
        return s[(size_t)(((size_t)(i & ring_mask)) * (size_t)ch + (size_t)c)];
    return s[(size_t)(i * ch + c)];
}

/* One chunk: read a frame at/near the nominal position, splice it onto
 * pend, append H samples to the FIFO, update pend + the nominal cursor.
 * State-only; called only when primed. */
static inline void stx_chunk(stx_t *s, const int16_t *src,
                             int64_t content_hi, int ring_mask) {
    int ch = s->ch;
    int16_t *fifo = s->hold + s->hold_n * ch;   /* append to the FIFO */
    int64_t nom_i = (int64_t)s->nom_pos;
    int64_t center = nom_i;      /* search center: the nominal position */
    int64_t q_lo = center - STX_D, q_hi = center + STX_D;
    if (q_lo < nom_i - STX_DRIFT) q_lo = nom_i - STX_DRIFT;
    if (q_hi > nom_i + STX_DRIFT) q_hi = nom_i + STX_DRIFT;
    if (q_lo < 0) q_lo = 0;
    if (ring_mask >= 0) {   /* never read overwritten ring samples */
        int64_t ring = (int64_t)ring_mask + 1;
        int64_t lo_ok = content_hi - ring;
        if (lo_ok < 0) lo_ok = 0;
        if (q_lo < lo_ok) q_lo = lo_ok;
        if (q_hi < lo_ok) q_hi = lo_ok;
    }
    int64_t q = center;
    int have_pend = (s->pend_n == STX_W);
    int64_t avail = content_hi > center ? content_hi - center : 0;
    int full = (avail >= STX_L + STX_D);

    /* ---- EOF FLUSH: not enough content for a full frame -> play the
     * remaining tail RAW from the pend's continuation point (seamless:
     * it IS the natural continuation of the last emitted raw region;
     * no blend = no half-crossfaded hard cut), pad the chunk with
     * silence, drain. The caller only lets this happen at true EOF. */
    if (avail < STX_L) {
        int64_t fq = have_pend ? s->pend_pos : center;
        if (fq > content_hi) fq = content_hi;
        if (fq < 0) fq = 0;
        int Mf = (int)(content_hi - fq);
        if (Mf > STX_H) Mf = STX_H;
        if (Mf < 0) Mf = 0;
        int i2;
        for (i2 = 0; i2 < Mf; i2++)
            for (int c = 0; c < ch; c++)
                fifo[i2 * ch + c] = stx_fetch(src, ch, fq + i2, c, ring_mask);
        for (; i2 < STX_H; i2++)
            for (int c = 0; c < ch; c++)
                fifo[i2 * ch + c] = 0;
        s->hold_n += STX_H;
        s->pend_n = 0;
        s->nom_pos += (double)STX_H * s->spd;
        if (s->nom_pos > (double)content_hi) {
            s->nom_pos = (double)content_hi;
            s->eof = 1;
        }
        s->eof = 1;   /* the tail is flushed: nothing more to say */
        return;
    }

    if (have_pend && full && s->spd != 1.0) {
        /* ---- the splice search: normalized cross-correlation ---- */
        double best = -2.0;
        int64_t best_q = center;
        double e_p = 0.0;   /* pend energy (once) */
        for (int i = 0; i < STX_W; i++)
            for (int c = 0; c < ch; c++) {
                double v = (double)s->pend[i * ch + c];
                e_p += v * v;
            }
        /* coarse step 4 over the window, then refine +-3 around the
         * coarse winner (the true peak is smooth at sample scale) */
        for (int pass = 0; pass < 2; pass++) {
            int64_t it, it_end;
            if (pass == 0) { it = q_lo; it_end = q_hi; }
            else {
                it = best_q - 3; it_end = best_q + 3;
                if (it < q_lo) it = q_lo;
                if (it_end > q_hi) it_end = q_hi;
            }
            for (; it <= it_end; it += (pass == 0 ? 4 : 1)) {
                if (pass == 1 && it > best_q + 3) break;
                if (it < q_lo || it > q_hi) continue;
                if (it + STX_L > content_hi) break;
                double num = 0.0, e_x = 0.0;
                for (int i = 0; i < STX_W; i++)
                    for (int c = 0; c < ch; c++) {
                        double p = (double)s->pend[i * ch + c];
                        double x = (double)stx_fetch(src, ch, it + i, c,
                                                     ring_mask);
                        num += p * x;
                        e_x += x * x;
                    }
                double sc = (e_p > 0.0 || e_x > 0.0)
                          ? num / sqrt(e_p * e_x + 1e-9) : 0.0;
                /* tie bias: prefer the nominal center (small |delta|) */
                int64_t ad = it > center ? it - center : center - it;
                sc -= (double)ad * 1e-7;
                if (sc > best) { best = sc; best_q = it; }
            }
        }
        q = best_q;
    } else if (!have_pend) {
        q = center;   /* first chunk: no tail to align against */
    }
    if (q + STX_L > content_hi) {
        /* near EOF: clamp the read so the frame truncates cleanly */
        if (q > content_hi - 1) q = content_hi - 1;
        if (q < 0) q = 0;
    }

    /* ---- read the frame head + crossfade against pend ---- */
    int M = (int)(content_hi - q);
    if (M > STX_L) M = STX_L;
    if (M < 0) M = 0;
    int fade_w = STX_W < M ? STX_W : M;   /* blend width this chunk */
    int i;
    for (i = 0; i < fade_w; i++) {
        int wv = ((i + 1) * 256) / (STX_W + 1);   /* 1..255 linear ramp */
        for (int c = 0; c < ch; c++) {
            int32_t nv = (int32_t)stx_fetch(src, ch, q + i, c, ring_mask);
            int32_t v;
            if (have_pend) {
                int32_t pv = (int32_t)s->pend[i * ch + c];
                v = pv + (int32_t)(((int64_t)(nv - pv) * wv) / 256);
            } else {
                /* cold start: fade the head in (a hard cut after a
                 * rebase would pop against the previous buffer) */
                v = (int32_t)(((int64_t)nv * wv) / 256);
            }
            fifo[i * ch + c] = (int16_t)v;
        }
    }
    /* past the blend width (or past EOF): raw pass-through, then the
     * pend tail fades out alone when the frame ran dry mid-blend */
    for (; i < STX_H; i++) {
        int in_frame = (i < M);
        int wv = (i < STX_W) ? ((i + 1) * 256) / (STX_W + 1) : 256;
        for (int c = 0; c < ch; c++) {
            int32_t v;
            if (in_frame) {
                v = (int32_t)stx_fetch(src, ch, q + i, c, ring_mask);
            } else if (have_pend && i < STX_W) {
                int32_t pv = (int32_t)s->pend[i * ch + c];
                v = (int32_t)(((int64_t)pv * (256 - wv)) / 256);
            } else {
                v = 0;
            }
            fifo[i * ch + c] = (int16_t)v;
        }
    }
    /* the frame's natural tail becomes the next pend (zeros past EOF) */
    {
        int tn = M - STX_H;
        if (tn < 0) tn = 0;
        if (tn > STX_W) tn = STX_W;
        for (int t = 0; t < STX_W; t++) {
            int fi = STX_H + t;
            for (int c = 0; c < ch; c++) {
                if (t < tn)
                    s->pend[t * ch + c] =
                        stx_fetch(src, ch, q + fi, c, ring_mask);
                else
                    s->pend[t * ch + c] = 0;
            }
        }
        s->pend_n = (tn > 0) ? STX_W : 0;
        s->pend_pos = q + STX_H;
    }
    s->hold_n += STX_H;
    /* the nominal cursor advances EXACTLY H*spd (the clock domain) */
    s->nom_pos += (double)STX_H * s->spd;
    if (s->nom_pos > (double)content_hi) {
        s->nom_pos = (double)content_hi;
        s->eof = 1;
    }
}

/* Produce n_out interleaved samples into dst. Returns the NOMINAL content
 * advance for exactly those samples (the floor-discipline keeps the
 * caller's current_sample the floor of the true fractional cursor).
 * The caller guarantees the ring/buffer holds content through
 * nominal + n_out*spd + STX_L + STX_D (or content_hi - whichever comes
 * first); a mid-stream shortage must be waited on OUTSIDE (only a true
 * EOF may truncate). */
static inline int64_t stx_produce(stx_t *s, int16_t *dst, int n_out,
                                  const int16_t *src, int64_t content_hi,
                                  int ring_mask, int64_t ring_filled) {
    (void)ring_filled;
    if (!s->primed || !dst || n_out <= 0 || !src) return 0;
    int ch = s->ch;
    int64_t out_start = s->out_pos;

    /* live speed change (no rebase): re-slope the ABSOLUTE map from the
     * current floor position so no content is double-billed or skipped */
    if (s->spd != s->map_spd) {
        int64_t pin = (int64_t)(s->base0 + (double)s->out_pos * s->map_spd);
        s->base0 = (double)pin - (double)s->out_pos * s->spd;
        s->map_spd = s->spd;
        /* keep the search cursor on the re-sloped map */
        s->nom_pos = s->base0 + (double)s->out_pos * s->spd;
    }
    int64_t con_start = (int64_t)(s->base0 + (double)out_start * s->spd);

    /* exact 1x: bit-identical copy, no state, no search, no crossfade */
    if (s->spd == 1.0 && s->hold_n == 0 && !s->eof) {
        for (int j = 0; j < n_out; j++) {
            int64_t i = con_start + j;
            if (i >= content_hi) {
                for (int k = j; k < n_out; k++)
                    for (int c = 0; c < ch; c++)
                        dst[k * ch + c] = 0;
                s->nom_pos = (double)content_hi;
                s->out_pos += j;
                s->eof = 1;
                s->pend_n = 0;
                return content_hi > con_start ? content_hi - con_start : 0;
            }
            for (int c = 0; c < ch; c++)
                dst[j * ch + c] = stx_fetch(src, ch, i, c, ring_mask);
        }
        s->nom_pos = (double)(con_start + n_out);
        s->out_pos += n_out;
        return n_out;
    }

    /* stretched path: keep the FIFO fed, drain exactly n_out */
    int done = 0;
    while (done < n_out) {
        if (s->hold_n == 0) {
            if (s->eof && s->pend_n == 0) {
                for (int k = done; k < n_out; k++)
                    for (int c = 0; c < ch; c++)
                        dst[k * ch + c] = 0;
                done = n_out;
                break;
            }
            stx_chunk(s, src, content_hi, ring_mask);
            if (s->hold_n == 0) {
                for (int k = done; k < n_out; k++)
                    for (int c = 0; c < ch; c++)
                        dst[k * ch + c] = 0;
                done = n_out;
                break;
            }
        }
        int take = n_out - done;
        if (take > s->hold_n) take = s->hold_n;
        memcpy(dst + (size_t)done * ch, s->hold,
               (size_t)take * ch * sizeof(int16_t));
        s->hold_n -= take;
        if (s->hold_n > 0)
            memmove(s->hold, s->hold + (size_t)take * ch,
                    (size_t)s->hold_n * ch * sizeof(int16_t));
        done += take;
    }
    s->out_pos += n_out;
    /* consumption: floor(base0 + out_end*spd) - floor(base0 + out_start*spd)
     * from the ABSOLUTE map fixed at rebase (split-invariant, independent
     * of the chunk-quantized nom_pos: the FIFO hold never charges the
     * caller before it is emitted, and con_start of one produce is
     * EXACTLY con_end of the previous). */
    int64_t con_end = (int64_t)(s->base0 + (double)s->out_pos * s->spd);
    if (con_end > content_hi) con_end = content_hi;
    if (con_end < con_start) con_end = con_start;
    return con_end - con_start;
}

#endif /* BRAN_SPEED_H */
