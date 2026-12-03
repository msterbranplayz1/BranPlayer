/* bran_vqcore.h -- pure A/V seek & resync decision core.
 *
 * Extracted from player_win32.c's VideoThreadProc so the exact decision
 * logic can be driven headlessly by scripts/vqseek_sim2.c against real
 * demuxer data and real decode times (the seek bugs of / were
 * decision bugs: the waveOut clock resets to 0 on waveOutReset, the
 * resync only handled BACKWARD jumps, and mid-file codec resets had no
 * sequence-header bootstrap). This header holds NO Win32 and NO global
 * state - everything arrives as parameters, everything is `static
 * inline` so player and harness compile the SAME code.
 *
 * EXACT-FRAME seeking. The core snapped every out-of-window
 * seek to the keyframe at/before the request ("only skips to keyframes").
 * anchors the clock at the REQUESTED position; the decode pointer
 * restarts at the previous keyframe and GRINDS forward to the target:
 * - catch-up grind never forward-jumps-and-holds (the "losing"
 *    skip produced multi-second frozen holds whenever decode could not
 *    beat realtime; now the grind shows fast-forward previews and, on
 *    genuinely hopeless hardware, re-locks BOUNDED at the keyframe at/
 *    before the clock instead of waiting for the clock to catch up).
 *  - the player holds the audio clock at the seek target until the
 *    video lands (see clock_hold in player_win32.c) so the landing is
 *    the exact requested frame; the harness replicates that model.
 * Ownership contract:
 *  - vq_resync() owns m->decode_idx / m->last_disp / m->prev_gap /
 *    m->catchup / m->grace_left.
 *  - On VQ_SYNC_RESET the caller must (a) recreate the codec if
 *    plan->codec_reset, (b) flush the frame queue, then decode from
 *    m->decode_idx (== plan->start).*/
#ifndef BRAN_VQCORE_H
#define BRAN_VQCORE_H

/* Clock discontinuity detection (frames, single loop pass). */
#define VQ_JUMP_BACK_FRAMES 2   /* clock moved back > this = seek back */
#define VQ_JUMP_FWD_FRAMES  8   /* clock leapt forward > this = seek fwd */
#define VQ_RESYNC_FRAMES   12   /* clock-lead that constitutes real lag */
#define VQ_DECIMATE_FRAMES  3   /* clock-lead that arms decimated catch-up
                                 * presentation (above the late valve's 2):
                                 * the video keeps moving instead of
                                 * freezing in the 2..12 dead zone */
#define VQ_GRACE_GAP       30   /* gap growth beyond the reset point that
                                 * marks a hopeless grind (~1s at 30fps;
                                 * healthy grinds SHRINK the gap) */
#define VQ_RELOCK_MIN      12   /* a re-lock keyframe must be at least
                                 * this far ahead of the decode pointer
                                 * to be worth a codec reset */
#define VQ_REDIRECT_MAX   240  /* a scrub tick / rapid re-seek whose
                                * target lies within this many frames
                                * AHEAD of the in-flight seek grind's
                                * decode pointer EXTENDS the grind (no
                                * codec reset, no ring flush, no restart
                                * from the keyframe): seek grinds never
                                * re-lock mid-flight, so the references
                                * are intact and the decoder is already
                                * walking toward the new target. Beyond
                                * the window the plain keyframe restart
                                * is cheaper (it skips the frames in
                                * between). */

/* freeze policy: the on-box log (bran_stats_v55.log, 4209
 * samples, LOVELYCAVITY 1080p) proved the minute-freeze mechanism:
 * a 600-frame GOP (24s keyint) x a 73ms/frame decoder = a 44s serial
 * grind to the seek target; previews at 0.5-0.7x realtime read as a
 * frozen picture. The grind is only affordable when it finishes
 * inside this wall-time budget; otherwise the clock snaps so
 * playback resumes instantly. */
#define VQ_GRIND_BUDGET_MS 2000.0 /* max affordable exact-seek grind */
#define VQ_SKIP_MAX_GAP    2     /* forward skip allowed while its distance
                                  * stays under this multiple of the lag */

typedef struct {
    int decode_idx;   /* next frame to decode; -1 = not started */
    int last_disp;    /* display target of the previous pass */
    int prev_gap;     /* clock-lead (disp - decode_idx) of prev pass */
    int catchup;      /* 1 = grinding toward the clock after a reset */
    int gap0;         /* gap at catch-up arm (hopeless = grew from here) */
    int last_gen;     /* seek generation seen last pass (-1 = none yet) */
    int final_drain;  /* hopeless-lag latch. Once the lag policy
                       * decided the only options were "rewind the audio
 * clock" ( / reanchor) or "skip content
                       * forward", and neither keyframe path was
                       * affordable, the audio clock goes MONOTONIC for
                       * the rest of the stream: decode grinds on with
                       * decimated presentation and the audio-tail drain
                       * lands the ending. Only an explicit seek (gen
                       * change -> the seek case) clears the latch. */
    int seek_grind;   /* this catch-up grind was armed by a
                       * the present step paints NOTHING until the
                       * landing frame (the exact requested frame)
                       * reaches the clock - no landing-keyframe flash,
                       * no fast-forward previews. Cleared on landing. */
    int grind_wend;   /* exclusive end of the landing
                       * window this grind was armed with (the first
                       * keyframe strictly after the arm target; 0 =
                       * unbounded/none). A scrub tick / rapid re-seek
                       * may only EXTEND the in-flight grind while its
 * target stays below this bound: the 
                       * closure plan (and the coherency of everything
                       * the post-landing continuation references) is
                       * only guaranteed inside the armed window. */
} vq_core_t;

typedef enum {
    VQ_SYNC_OK = 0,   /* in-window: decode/present normally */
    VQ_SYNC_RESET,    /* discontinuity: restart decode at plan->start */
    VQ_SYNC_SKIP      /* semantics, no longer returned by vq_resync
                       * (kept so old callers fail to compile loudly if
                       * they still expect hold-jumps) */
} vq_sync_t;

typedef struct {
    int start;        /* RESET: decode restart point */
    int codec_reset;  /* RESET: decoder is live and start != old idx ->
                       * caller must recreate the codec (references) */
    int clock_snap;   /* >= 0: re-anchor the master clock at this sample
 * AND make it the display target ( freeze
                       * policy). Seek case: the grind to the requested
                       * frame costs more than VQ_GRIND_BUDGET_MS at the
                       * measured pace -- play from the keyframe instead
                       * finer). Lag case: decode cannot beat realtime --
                       * skip forward with the clock to the next
                       * keyframe (bounded content skip) or, with no
                       * keyframe ahead, pull the clock back to the
                       * decode position (bounded end-of-file drift).
                       * Either way the picture never freezes past the
                       * hold cap. -1 = no snap (exact-frame seek). */
    int flush_ring;   /* RESET + 1 = the decode position jumped for
                       * a SEEK (or device back-jump): the caller must
                       * queued frames are arbitrary content. 0 = an
                       * ORGANIC relock (sustained overload: the decode
                       * pointer jumped to the keyframe covering the
                       * CLOCK, the clock did NOT move): every queued
                       * frame is still upcoming-or-passed clock content
                       * the present valve consumes naturally, so
                       * KEEPING them paints through the reset instead
 * of freezing on an empty ring (the flush
                       * threw away up to a full cushion right when the
                       * machine was already behind -- the "reset makes
                       * it worse" amplification). */
} vq_plan_t;

/* Enter catch-up mode bookkeeping after a reset at `start`. */
static inline void vq_catchup_arm(vq_core_t *m, int start, int disp) {
    m->catchup = (start < disp);
    m->gap0 = disp - start;
}
/* One resync decision per loop pass.
 *  disp       - display target (frame covering the master clock)
 *  gen        - seek generation (bumped by every seek entry point).
 *               Clock DISCONTINUITIES are identified by generation:
 *               organic drift (a slow decode advancing the clock 9+
 *               frames in one pass) must never look like a seek - the
 * pre- "disp jumped forward" detector misfired there
 *               and re-locked to the same keyframe in a churn loop.
 *  prev_kf    - keyframe at/before disp (demuxer sync table; -1 none)
 *  next_kf    - first keyframe >= disp; -1 = none ahead (unused since
 * removed hold-jumps; kept for harness compatibility)
 *  ring_lo/hi - frame index range actually present in the decode
 *               queue (-1/-1 when empty). A discontinuity landing
 *               INSIDE the queued range needs no reset: those frames
 *               are decoded and presentable right now.
 * budget_ms - the stream's real-time frame budget
 * (1000/fps; 0 = unknown -> pre- behavior). The
 *               organic snap gate uses it with pace_ms (the
 *               SUSTAINED decode-bound collect rate when the player
 *               has one, else the work-EMA): a decoder that sustains
 *               UNDER the budget closes any gap by construction,
 *               so snapping (the audio-jumping content skip) is
 *               never correct there no matter how large est_ms
 * reads -- the on-box log snapped 36x on a box
 *               whose decoder averaged 34fps against a 22.25fps
 *               budget (the pace EMA read the CONGESTED per-frame
 *               work, ~100-160ms, and the est_ms math turned every
 *               transient gap into a "hopeless" verdict; each snap
 *               then re-grinded a 110-frame GOP keyframe, re-opened
 *               the gap, and re-armed the next snap -- the entire
 *               skip storm was self-inflicted). */
static inline vq_sync_t vq_resync(vq_core_t *m, int disp, int prev_kf,
                                  int next_kf, int ring_lo, int ring_hi,
                                  int gen, double pace_ms,
                                  double budget_ms, vq_plan_t *plan) {
    plan->start = -1;
    plan->codec_reset = 0;
    plan->clock_snap = -1;
    plan->flush_ring = 0;
    int gap = disp - m->decode_idx;
    int seek = (m->last_gen >= 0 && gen != m->last_gen);
    int back = (m->last_disp >= 0 &&
                disp + VQ_JUMP_BACK_FRAMES < m->last_disp);
    int in_ring = (ring_lo >= 0 && disp >= ring_lo && disp <= ring_hi);

    if (m->decode_idx < 0 || ((seek || back) && !in_ring)) {
        /* init / seek (generation change): restart at the keyframe
         * at/before the target. The clock is at the REQUESTED position
 * ( no snap), so the grind that follows lands on the exact
         * requested frame. Backward jumps without a generation change
         * (device quirks) also re-lock; organic forward drift never
         * does - the decimated catch-up path handles it instead. */
        m->final_drain = 0;   /* a real (re)seek re-arms the
                              * snap policies */
        /* forward REDIRECT of an in-flight seek grind (scrub
         * ticks, rapid re-seeks). The grind has decoded continuously
         * from its keyframe -- seek grinds never re-lock mid-flight,
         * see the !seek_grind guards below -- so the references are
         * intact and the decoder can simply keep walking to the NEW
         * target: no codec reset, no ring flush, no grind restart.
 * the extension is only valid while the new target
         * stays inside the armed grind window (grind_wend, set when
         * this grind was armed) AND does not move the target BACKWARD
 * (disp >= m->last_disp): the closure plan may have
         * skipped frames below the decode frontier that a LOWER
         * target's continuation window could still reference -- a
         * backward tick must take the full keyframe restart, which
         * re-decodes everything and is sound by construction.
         * Backward targets whose frames were already consumed, and
         * far-forward jumps, likewise restart. */
        if (seek && !in_ring && m->seek_grind && m->catchup &&
            disp >= m->decode_idx &&
            disp >= m->last_disp &&
            disp - m->decode_idx <= VQ_REDIRECT_MAX &&
            m->grind_wend > 0 && disp < m->grind_wend) {
            m->last_disp = disp;
            m->prev_gap = disp - m->decode_idx;
            m->gap0 = disp - m->decode_idx;   /* re-baseline */
            m->last_gen = gen;                /* consume the gen */
            return VQ_SYNC_OK;                /* the grind continues */
        }
        /* a fresh FORWARD seek whose target lies at/
         * after the decode frontier does NOT restart at the keyframe:
         * the live codec is sequentially coherent at m->decode_idx
         * (every submit since the last reset was in order -- the
         * caller only ever recreates the codec when a plan said
         * codec_reset), so the grind simply CONTINUES from the
         * frontier: zero codec churn, zero re-decode of everything
         * between the keyframe and the current position. This is the
         * "immediately decode the frame I am supposed to land on"
         * fast path for the common forward nudge / scrub-ahead: the
         * wait shrinks from (target - keyframe) to (target - now).
         * A keyframe strictly between the frontier and the target
         * still takes the plain restart below -- it skips the whole
         * [decode_idx, prev_kf) span, which continuing would decode
         * for nothing. While a seek grind is already in flight the
         * continuation is additionally forward-only (disp >=
         * m->last_disp): a lower target's window may reference frames
 * the in-flight closure skipped below the frontier, so
         * backward ticks must rebuild from the keyframe. */
        if (seek && !in_ring && m->decode_idx >= 0 && disp >= m->decode_idx &&
            prev_kf <= m->decode_idx &&
            (!m->seek_grind || disp >= m->last_disp)) {
            vq_catchup_arm(m, m->decode_idx, disp);
            m->last_disp = disp;
            m->prev_gap = disp - m->decode_idx;
            m->last_gen = gen;
            m->seek_grind = 1;
            m->grind_wend = (next_kf > disp) ? next_kf : 0;
            /* plan stays all-clear: no codec reset, no ring flush --
             * the queued pre-target frames are consumed silently
 * behind the land latch, and the grind refills the
             * ring from the current frontier. */
            return VQ_SYNC_OK;
        }
        int start = (prev_kf >= 0 && prev_kf <= disp) ? prev_kf : disp;
        plan->start = start;
        plan->codec_reset = (m->decode_idx >= 0 && start != m->decode_idx);
        plan->flush_ring = 1;   
        m->decode_idx = start;
        vq_catchup_arm(m, start, disp);
        m->last_disp = disp;
        m->prev_gap = disp - start;
        m->last_gen = gen;
        /*         * directive: the EXACT frame, always - the snap was the "just
         * entirely skips to the keyframe" complaint). The clock stays
         * at the requested position; the grind is silent (see
         * seek_grind / vq_present_decide); the generous player-side
         * hold budget (BRAN_VQHOLD, default 30s) keeps audio waiting
         * for the landing instead of snapping the timeline. A new
         * seek (gen bump) re-arms everything at any time. */
        m->seek_grind = seek;
        m->grind_wend = (seek && next_kf > disp) ? next_kf : 0;
        return VQ_SYNC_RESET;
    }

    if (m->catchup && m->decode_idx <= disp) {
        /* Catch-up grind: decode toward the clock, never jump ahead
 * and hold. the organic BACKWARD re-lock that
         * lived here (restart at the keyframe at/before the clock
         * once the gap grew past VQ_GRACE_GAP) is DELETED. On a box
         * that decodes below realtime it was a freeze machine: every
         * re-lock re-decoded up to a whole GOP (257 frames on the
         * boss file = 4.3s of content) at sub-realtime speed while
         * the clock ran on, so the gap re-grew and it re-locked
 * again -- the on-box log (1123 freeze events, the
         * strobe, and the relock's own "reset makes it worse"
 * amplification documented at the flush rule). The ONLY
         * organic resolution now is the bounded FORWARD snap below
         * (jump clock + decode to the next keyframe, the standard
         * player content skip) and, with no keyframe ahead at all,
 * the final-GOP drain. !seek_grind -- a grind armed
         * never snaps, never latches final_drain. The exact-landing
         * latch (vq_present_decide's seek_land) and the player's
         * clock hold own the landing; after it, normal playback
         * policies resume. */
        /* freeze policy (lag case), revised: when the grind
         * is hopeless at the measured pace, jump the clock AND the
         * decode pointer to the next keyframe AHEAD (bounded content
 * skip, the standard player behavior). The change: a
         * keyframe that exists ahead but sits OUTSIDE the
         * VQ_SKIP_MAX_GAP bound NO LONGER latches final_drain -- the
         * grind keeps going with decimated frame-drop presentation
         * and the snap fires when the bound admits the keyframe (the
         * gap grows ~25f/s on a half-realtime box, so the wait is
         * bounded by the GOP length). final_drain is now reserved
         * for its honest case: NO keyframe ahead at all (the final
         * GOP of the stream), where the mpv-style late finish is the
         * only option left. */
        if (!m->final_drain && !m->seek_grind &&
            gap - m->gap0 > VQ_GRACE_GAP && pace_ms > 0.0) {
            double est_ms = (double)gap * pace_ms;
            /* never snap a recoverable grind. The est
             * math above is "decode every backlogged frame at the
             * measured pace" -- it ignores that the CLOCK keeps
             * advancing during the grind. When the sustained pace
             * beats the real-time budget, the gap closes at
             * (1 - pace/budget) frames per decoded frame: a 10-frame
             * gap at pace 35ms/budget 44.9ms is a ~4s silent
             * recovery, NOT a "hopeless" grind. Snapping there
             * jumped the audio forward 5+ seconds per event (the
 * skip storm: 36 snaps, 66s of content lost on a
             * box decoding 34fps average against a 22.25fps
 * stream). budget_ms <= 0 keeps the verdict. */
            if (budget_ms > 0.0 && pace_ms < budget_ms) {
                /* recoverable at the measured pace: keep grinding,
                 * decimated presentation absorbs the backlog */
            } else if (est_ms > VQ_GRIND_BUDGET_MS) {
                if (next_kf > disp &&
                    next_kf - disp <= VQ_SKIP_MAX_GAP * gap) {
                    plan->start = next_kf;
                    plan->codec_reset = (next_kf != m->decode_idx);
                    plan->clock_snap = next_kf;
                    m->decode_idx = next_kf;
                    vq_catchup_arm(m, next_kf, next_kf);
                    m->last_disp = next_kf;
                    m->prev_gap = 0;
                    m->last_gen = gen + 1;   /* player bumps gen once
                                              * for the snap */
                    return VQ_SYNC_RESET;
                }
                if (next_kf == disp) {
                    /* all-sync stream (no stss): every frame is a
                     * keyframe, so re-lock AT the clock itself --
                     * zero content skipped, the gap just resets. */
                    plan->start = disp;
                    plan->codec_reset = (disp != m->decode_idx);
                    m->decode_idx = disp;
                    vq_catchup_arm(m, disp, disp);
                    m->last_disp = disp;
                    m->prev_gap = 0;
                    m->last_gen = gen;
                    return VQ_SYNC_RESET;
                }
                if (next_kf < 0) {
                    /* no keyframe ahead (final GOP): latch the
                     * mpv-style late finish -- sequential decode with
                     * decimated presentation, the audio-tail drain
                     * lands the ending. */
                    plan->clock_snap = -1;
                    vq_catchup_arm(m, m->decode_idx, m->decode_idx);
                    m->last_disp = m->decode_idx;
                    m->prev_gap = 0;
                    m->final_drain = 1;
                    m->last_gen = gen;
                    return VQ_SYNC_OK;
                }
                /* keyframe ahead but outside the skip bound: keep
                 * grinding with frame-drop presentation until the
 * growing gap admits it --, see above. */
            }
        }
        m->prev_gap = gap;
        m->last_disp = disp;
        m->last_gen = gen;
        return VQ_SYNC_OK;
    }
    m->catchup = 0;   /* landed: decode pointer at/behind the clock */
    m->seek_grind = 0; /* the seek grind is over (or was organic) */

    /* Sustained overload during normal playback: the gap is past
     * VQ_DECIMATE_FRAMES and not shrinking (decode below realtime).
 * jumped to the NEXT keyframe ahead of the clock and held the
     * picture until the clock got there (multi-second freeze); the
 * pre- "growing by 2 per pass" detector never fired on 1.5x-slow
     * machines (growth ~0.6/pass), leaving the late valve to freeze
 * the picture in the 2..12 gap dead zone instead. arms
 * decimated presentation as soon as drift is established. 
 * removed the deep-gap BACKWARD re-lock that used to live
     * here (restart at the keyframe at/before the clock once the gap
     * passed VQ_RESYNC_FRAMES) -- on sub-realtime boxes it was a
     * freeze machine (re-decode a whole GOP while the clock runs on,
     * then re-lock again; see the catch-up block above for the full
     * post-mortem). The sustained overload now resolves inside the
     * catch-up block: frame-drop presentation while the gap grows,
     * then the bounded FORWARD snap at the next keyframe. */
    int drifting = (m->prev_gap >= 0 && gap >= m->prev_gap);
    if (drifting && gap > VQ_DECIMATE_FRAMES) {
        /* keep decoding sequentially but ARM catch-up presentation -
         * decimated previews instead of the late valve's frozen hold.
         * (Arm once: re-arming every pass would keep re-baselining
         * gap0 and the hopeless check could never fire.) */
        if (!m->catchup) {
            m->catchup = 1;
            m->gap0 = gap;
            m->seek_grind = 0;   /* organic overload: previews apply */
        }
    }
    m->prev_gap = gap;
    m->last_disp = disp;
    m->last_gen = gen;
    return VQ_SYNC_OK;
}

/* Seek snap decision ( semantics, kept for the BRAN_VQSNAP=1 legacy
 * path and the simulator's -- counterfactual). anchors the
 * clock at the REQUESTED frame and grinds to it exactly; see
 * player_win32.c VideoSnapSeek. */
static inline int vq_snap_target(int req_frame, int kf, int win_lo, int win_hi) {
    if (win_lo >= 0 && req_frame >= win_lo && req_frame <= win_hi)
        return req_frame;
    if (kf >= 0 && kf <= req_frame) return kf;
    return req_frame;
}

/* ---- Present-step decision --------------------------------
 * Pure decision twin of the player's vq_present(): given the queue
 * state and the clock, decide HOLD / PAINT / SILENT and mutate the
 * queue bookkeeping exactly like the player. The player then does the
 * Win32 blit for PAINT; the simulator counts a painted frame.
 *  grinding       - catch-up grind active (fast-forward previews)
 *  preview_stride - paint every stride-th stale frame while grinding
 *                   (1 = every frame); the frame that reaches the
 *                   clock ALWAYS paints (it is the landing).
 *                   NOTHING until the landing frame (the exact
 *                   requested frame) reaches the clock - the screen
 *                   holds the pre-seek picture (no keyframe flash, no
 *                   fast-forward). Organic overload keeps previews.
 * seek_land - the seek's exact target frame (sample
 *                   index), or -1. While a landing is pending it
 *                   REPLACES the clock as the consume/paint
 *                   threshold: the requested frame is painted even
 *                   when the hold cap expired and the clock moved
 *                   past it (sub-realtime grinds land late but
 *                   EXACT; post-landing catch-up consumes to the
 *                   moving clock organically). With the clock held
 *                   (the normal case) land == disp and the behavior
 * is bit-for-bit the one.
 * chase - DECODE-BOUND CHASE MODE. Armed by
 *                   the player when the decode frontier has been
 *                   falling behind the audio clock faster than the
 *                   ring can absorb (sustained lag over the arm
 *                   threshold); the player then PAUSES audio (the
 *                   waveOut position freezes, so the servo'd master
 *                   clock freezes with it within its 40ms stall
 *                   window). While armed the FRONTIER -- not the
 *                   frozen clock -- is the consume/paint threshold:
 *                   every newly-landed frame paints the moment it
 *                   closes, a steady live-edge presentation at the
 *                   decoder's own cadence instead of the late-valve
 * hold-drop-burst strobe (the on-box log:
 *                   1123 freeze events = 176.7s of a 192.8s video,
 *                   mean desync 40s). */
typedef struct {
    int head;        /* queue head slot (indices into smp[]) */
    int count;       /* queue entries */
    int displayed;   /* sample index on screen (-1 = none) */
    int last_preview;/* last sample painted as a grind preview */
} vq_present_t;

typedef enum {
    VQ_PRES_HOLD = 0,   /* nothing to show */
    VQ_PRES_PAINT = 1,  /* blit the queue head */
    VQ_PRES_SILENT = 2  /* consumed silently (late valve / preview gap) */
} vq_pres_t;

/* ---- the present glide --------------------------------
 * Post-spike catch-up PACING. When a decode stall (or any clock burst)
 * leaves the display more than one frame behind the target, the
 * valve consumed straight to the newest clock-covered frame:
 * every intermediate frame was silently skipped and the screen JUMPED
 * -- the "some frames are just essentially skipped randomly" report
 * on spike-prone boxes. The glide paces the catch-up instead: inside
 * a bounded window the effective target advances ONE frame at a time
 * at up to 2x realtime (each step held >= budget/2 ms), so every
 * frame paints (briefly fast) instead of vanishing. Deeper stalls
 * (lag past VQ_GLIDE_WIN) keep the legacy regime (late valve +
 * decimated grind) -- the glide is a smoothing window, not a
 * lag policy. Pure function of (disp, displayed, budget, now):
 * player and simulator drive the SAME code. */
#define VQ_GLIDE_WIN 24  /* max display lag the glide will pace through
                          * (~1s at 24fps). At 2x pacing a lag of L
                          * clears in L*budget/2 ms -- bounded for every
                          * window size; 24 covers the p99 spike class
                          * (881ms @ 24fps = 21 frames) while genuinely
 * hopeless stalls (the decimated-grind
                          * regime) stay on the legacy path. */
typedef struct {
    int     active;     /* glide currently pacing */
    int     tgt;        /* the paced target (rank space) */
    int64_t t0_ms;     /* when tgt was last advanced */
    int     saved;      /* diagnostics: frames paced (not skipped) */
} vq_glide_t;

static inline int vq_glide_step(vq_glide_t *g, int disp, int displayed,
                                double budget_ms, int64_t now_ms) {
    if (budget_ms <= 0.0) { g->active = 0; return disp; }
    if (displayed < 0)    { g->active = 0; return disp; }
    int lag = disp - displayed;
    if (lag <= 1 || lag > VQ_GLIDE_WIN) {
        g->active = 0;    /* healthy, or too deep: legacy regime */
        return disp;
    }
    if (!g->active || disp < g->tgt) {
        /* fresh engage (or the target moved back): the FIRST paced
         * step is immediate -- instant response -- and starts the
         * half-budget clock; every later step waits for it. (Steady
         * state micro-engages at lag 2 release the boundary frame
         * exactly as the legacy valve would -- no behavior change,
         * no counter: `saved` counts only PACED continuation steps,
 * the frames the valve would have eaten.) */
        g->active = 1;
        g->tgt = displayed + 1;
        g->t0_ms = now_ms;
    }
    /* the paced release: tgt only advances one frame per half-budget;
     * until then the target stays at the already-painted position so
     * the decide HOLDS (the ring keeps its backlog) instead of
 * consuming to the newest (the jump) */
    if (now_ms - g->t0_ms >= (int64_t)(budget_ms * 0.5)) {
        if (g->tgt < disp) {
            g->tgt++;
            g->t0_ms = now_ms;
            g->saved++;
        } else {
            g->active = 0;   /* caught up: hand back to the clock */
        }
    }
    if (g->tgt > disp) { g->tgt = disp; g->active = 0; }
    return g->tgt;
}

static inline vq_pres_t vq_present_decide(vq_present_t *ps, const int *smp,
                                          int cap, int disp, int late_drop,
                                          int grinding, int preview_stride,
                                          int seek_grind, int seek_land,
                                          int kf_paint, int seek_previews,
                                          int chase) {
    if (ps->count <= 0 || cap <= 0) return VQ_PRES_HOLD;
    if (chase) {
        /* consume to the newest and PAINT it -- the live edge.
         * No clock threshold, no late valve (the frozen clock sits
         * ahead of the frontier by construction), no stride, no
         * grind preview rules. The one paint per newly-landed frame
         * IS the presentation cadence. */
        int k = 1;
        while (k < ps->count) k++;
        if (k > 1) {
            ps->head = (ps->head + k - 1) % cap;
            ps->count -= k - 1;
        }
        int newest = smp[ps->head];
        if (newest == ps->displayed) return VQ_PRES_HOLD;
        ps->last_preview = newest;
        ps->displayed = newest;
        return VQ_PRES_PAINT;
    }
    /* while an exact landing is pending, the seek's TARGET
     * frame is the consume/paint threshold, not the moving clock. */
    int tgt = (seek_grind && seek_land >= 0) ? seek_land : disp;
    if (smp[ps->head] > tgt) return VQ_PRES_HOLD;  /* nothing at target yet */
    /* the KF-PAINT -- while the seek keyframe is still
     * the ring's head (before the stale-drop advances past it) and
     * nothing at/above it has painted yet, paint it ONCE: the
     * instant response (a REAL decoded frame at its true position --
     * never a ghost, never a cached picture) while the exact grind
     * cooks below the landing target. The consume threshold stays
 * the TARGET (the ring drains below it as always -- the 
     * first cut wrongly dropped tgt to the kf and deadlocked the
     * full node ring: nothing below the kf could ever be consumed). */
    if (kf_paint >= 0 && smp[ps->head] == kf_paint &&
        ps->displayed < kf_paint) {
        ps->last_preview = kf_paint;
        ps->displayed = kf_paint;
        return VQ_PRES_PAINT;
    }
    /* drop stale entries, keep the newest at/below the target.
 * the drop is PACED -- advance at most ONE entry
     * per decide call. The legacy jump-to-newest consumed every
     * middle entry invisibly whenever decode landed a burst (two
     * frames arriving between two clock ticks of a catch-up glide:
 * the Displayholic probe measured multi=1-8 per 8s window,
     * pairs like [66,67] where 66 painted and 67 vanished -- the
     * visible every-other-frame stutter of the start burst). One
     * entry per call keeps the consume cadence == the caller's pace
     * (the glide already releases one target per half-budget, and
     * non-glide callers tick at their own cadence), so a burst of N
     * landings drains in N calls -- each with its own paint chance.
     * Behavior outside bursts is IDENTICAL: single stale entry ->
     * k == 1 -> no change. The tgt bound is respected (entries
     * above tgt are never consumed); only the per-call stride is
     * bounded, so a genuinely late caller still catches up (the
     * count drains one per pass, and the late valve / glide / chase
     * paths above see the same states in the same order). */
    int k = 1;
    while (k < ps->count && smp[(ps->head + k) % cap] <= tgt) k++;
    if (k > 2) k = 2;   /* pace the stale-drop */
    if (k > 1) {
        ps->head = (ps->head + k - 1) % cap;
        ps->count -= k - 1;
    }
    int newest = smp[ps->head];
    if (newest == ps->displayed) return VQ_PRES_HOLD;
    if (grinding) {
        /* SEEK grind = silent until the exact landing. The
         * screen keeps the pre-seek picture; the ONLY paint is the
         * frame that reaches the clock (== the requested frame), and
         * the player releases the audio clock hold on that paint so
         * A/V resume together at the target. */
        if (seek_grind) {
            if (newest >= tgt) {
                ps->last_preview = newest;
                ps->displayed = newest;
                return VQ_PRES_PAINT;
            }
            /*             * of how modern media players do it - just paint the
             * frame and continue decoding after it"). The exact
             * landing stays sacred (the landing frame is still the
             * only frame that releases the audio clock hold, and the
             * latch keeps the landing exact); the freshly ground
             * frames now paint as fast-forward previews so a long
             * grind reads as a fast scrub instead of a frozen pre-seek
 * picture. seek_previews=0 keeps the silent grind
             * (the simulator's legacy scenarios). */
            if (seek_previews && preview_stride > 0 &&
                (ps->last_preview < 0 ||
                 newest - ps->last_preview >= preview_stride)) {
                ps->last_preview = newest;
                ps->displayed = newest;
                return VQ_PRES_PAINT;
            }
            ps->displayed = newest;
            return VQ_PRES_SILENT;
        }
        /* organic catch-up grind: first frame after the flush is the
         * landing keyframe (instant feedback); afterwards every
         * stride-th frame paints as a fast-forward preview; the frame
         * that reaches the clock is the LANDING and always paints. */
        if (ps->displayed < 0 || newest >= disp ||
            (preview_stride > 0 && newest - ps->last_preview >= preview_stride)) {
            ps->last_preview = newest;
            ps->displayed = newest;
            return VQ_PRES_PAINT;
        }
        ps->displayed = newest;
        return VQ_PRES_SILENT;
    }
    /* late-frame valve (normal playback): catch-up frames too far
     * behind the clock are consumed silently so the display never
     * sprints; the screen holds the last on-time frame. */
    if (ps->displayed >= 0 && disp - newest > late_drop) {
        ps->displayed = newest;
        return VQ_PRES_SILENT;
    }
    ps->displayed = newest;
    return VQ_PRES_PAINT;
}

#endif /* BRAN_VQCORE_H */
