/* bran_closure.h -- reference-closure seek-grind planner.
 *
 * Pyramid-encoded AV1 (altref hierarchies: ~40% of NJ.mp4's samples are
 * leaf P-frames that NOTHING ahead of them references) still forces the
 * exact-frame seek grind to decode the whole keyframe..target range.
 * This planner resolves, slot-wise, the minimal set of samples that must
 * actually be decoded so that (a) the landing sample's output is exact
 * and (b) every frame of the landing window [T, wend) -- up to the next
 * keyframe -- decodes bit-identically to a full sequential grind, so
 * playback simply continues after the landing.
 *
 * The walk is ONE backward pass over the frames of samples [lo, wend):
 *   - window frames (samples [T, wend)) are decoded unconditionally;
 *     their slot WRITES satisfy pending requirements (a requirement is
 *     "some decoded frame at a higher position reads slot s", resolved
 *     by the LAST writer of s below that reader -- which is exactly the
 *     first writer the backward pass meets);
 *   - candidate frames (samples (lo, T)) join the decode set only when
 *     they WRITE a pending slot; their own reads then become pending;
 *   - show-existing frames write nothing (skippable) EXCEPT
 *     show-existing-of-keyframe, which refreshes all 8 slots with the
 *     shown slot's content: every pending requirement redirects to the
 *     shown slot (pending = {k}) and the frame joins the decode set;
 *   - a shown KEY frame refreshes all slots: joins the set, clears all
 *     pending (this is the lo anchor's own rule);
 *   - the pass stops at the anchor sample lo (always decoded by the
 *     caller: either the restart keyframe, whose refresh-255 satisfies
 *     everything, or the current decode frontier, below which every
 *     frame is already decoded).
 *
 * Soundness contract (gated by scripts/s9994/closure_gate.c on the real
 * NJ.mp4): for every frame in [T, wend), decode-according-to-plan is
 * bit-identical to sequential decode. The gate must be re-run for any
 * change to this header or to av1scan_sample().
 *
 * Pure C, no Win32, no globals -- the player, the closure gate and the
 * seek simulator all compile this same file.*/
#ifndef BRAN_CLOSURE_H
#define BRAN_CLOSURE_H

#include "av1dec.h"   /* av1_scan_hdr_t, AV1SCAN_* */

/* Compute the closure decode set for a seek landing at sample T.
 *
 *   hdrs    -- frame headers of every frame of every sample in
 *              [lo, wend), in decode order (av1scan_sample output,
 *              concatenated sample by sample)
 *   fstart  -- (wend - lo + 1) entries: fstart[s - lo] = index of the
 *              first frame of sample s inside hdrs[]; fstart[wend - lo]
 *              = total frame count (samples with zero frames are legal:
 *              fstart[s-lo] == fstart[s-lo+1])
 *   lo      -- anchor sample (restart keyframe, or the current decode
 *              frontier in the continue case); ALWAYS decoded
 *              on); T > lo, T < wend
 *   wend    -- exclusive end of the continuation window: the next
 *              keyframe sample after T (or the sample count)
 *   dec     -- out: span = T - lo bytes; dec[s - lo] = 1 when sample
 *              (lo + s) must be decoded. dec[0] (the anchor) is left
 *              as-is -- the caller decodes it regardless.
 *
 * Returns the number of marked samples in (lo, T), or -1 on invalid
 * input. A return of 0 with span > 0 means every sample strictly
 * between lo and T is skippable.*/
static inline int bran_closure_plan(const av1_scan_hdr_t *hdrs,
                                    const int *fstart,
                                    int lo, int T, int wend,
                                    unsigned char *dec, int span) {
    if (!hdrs || !fstart || !dec) return -1;
    if (lo < 0 || T <= lo || wend <= T || span != T - lo) return -1;

    unsigned pending = 0;   /* bit s = slot s's content is required by
                             * some decoded frame at a higher position */
    /* THE MFMV CHAIN. A decoded frame with use_ref_frame_mvs reads the
     * same-precision motion field (TMVP candidates) at decode AND runs
     * the motion-field estimation at its end -- and each estimation
     * pass FULLY REPLACES the mfmv (the per-pass bitmap resets and the
     * sentinel pass fills every unwritten cell), so a reader consumes
     * EXACTLY the projection of the LAST estimator below it. A skipped
     * estimator leaves the reader's temporal candidates stale: its
     * blocks pick different MVs and every frame that samples its
     * slots (or projects its saved motion field) decodes wrong -- the
     * crafted-stream proof: a [SEF KF_copy SEF] splice after each
     * keyframe made seeksim's landing at kf+94 mismatch 117 window
     * frames while full sequential decode stayed exact. The sound rule
     * is the conservative chain: every use_ref_frame_mvs frame below a
     * DECODED use_ref_frame_mvs frame joins the decode set (its own
     * read pulls the estimator below it in turn), and its refs become
     * pending (the estimation projects the saved motion fields of its
     * REFERENCE slots -- their writers must decode so the arrays are
     * exact). The chain stops at the anchor: a keyframe cannot carry
     * the flag and the frames above it face zero-hint-distance refs,
     * which the temporal gates reject (the standing corpus's post-
     * keyframe groups carry no umv frames at all). */
    int need_mfmv = 0;
    int marked = 0;
    int s;
    for (s = wend - 1; s > lo; s--) {
        int in_window = (s >= T);
        int fe = fstart[s - lo + 1];   /* frame range end (exclusive) */
        int fb = fstart[s - lo];
        int f;
        for (f = fe - 1; f >= fb; f--) {
            const av1_scan_hdr_t *h = &hdrs[f];
            if (h->show_existing) {
                if (h->sef_of_key) {
                    /* refresh_frame_flags 255: every slot becomes the
                     * shown slot's content. All pending requirements
                     * (whose readers sit ABOVE this frame -- only the
                     * writer below can serve them now) redirect to the
                     * one surviving requirement: the shown slot. */
                    pending = 1u << h->sef_slot;
                    if (!in_window) {
                        dec[s - lo] = 1;   /* its writes matter */
                        marked++;
                    }
                } else if (in_window) {
                    /* plain SEF writes nothing, but the DISPLAYED frame
                     * it shows must be in a decoded slot: its read of
                     * sef_slot is a requirement. */
                    pending |= 1u << h->sef_slot;
                }
                /* a plain SEF outside the window is pure display output
                 * of an already-required slot: skippable, no reads. */
                continue;
            }
            unsigned writes = (unsigned)h->refresh & 0xFFu;
            if (h->frame_type == AV1SCAN_KEY_FRAME && h->show_frame) {
                /* shown key: refresh 255 (or the mask above), satisfies
                 * everything; in the candidate range this cannot happen
                 * (lo is the LAST keyframe at/before T), but treat it
                 * defensively: mark + clear. */
                if (!in_window && writes) {
                    if (!dec[s - lo]) { dec[s - lo] = 1; marked++; }
                }
                pending = 0;
                continue;
            }
            /* pre-clear capture: did this frame's slot writes serve a
             * read above? (the tail's mfmv chain test needs it) */
            int served = (writes & pending) != 0;
            if (in_window) {
                /* decoded unconditionally: its writes satisfy pending
                 * (the reader was above it; this is the last writer of
                 * those slots below that reader). */
                pending &= ~writes;
            } else if (served) {
                /* skippable UNLESS it provides content a decoded frame
                 * above actually reads. */
                if (!dec[s - lo]) { dec[s - lo] = 1; marked++; }
                pending &= ~writes;
            } else if (h->umv && need_mfmv) {
                /* THE ESTIMATOR (ctx half): the reader above consumes
                 * its projection; decode it so the grind's CDF chain
                 * replays its (bits-determined) adaptation and the
                 * live's full decode of it matches. Its own read is
                 * dead -- its slot saves are read by nothing -- so the
                 * chain STOPS here (the estimator below it serves
                 * nothing). Its refs become pending: the estimation
                 * projects the saved motion fields of its REF slots,
                 * so their writers must decode. */
                if (!dec[s - lo]) { dec[s - lo] = 1; marked++; }
                need_mfmv = 0;   /* consumed */
            } else {
                continue;   /* leaf: skip the whole sample */
            }
            /* this frame is decoded -> its own reads become pending */
            if (h->has_refs) {
                for (int i = 0; i < 7; i++)
                    if (h->refs[i] >= 0)
                        pending |= 1u << h->refs[i];
            }
            /* decoded umv frame whose reconstruction MATTERS (window
             * output, or its slot saves are read above): its own mfmv
             * read must be exact, so the last estimator below it joins
             * the set. (A chain-marked estimator consumed the flag at
             * itself: its wrong read only corrupts its own unread
             * saves.) */
            if (h->umv && (in_window || served))
                need_mfmv = 1;
        }
    }
    return marked;
}

/* the PIXEL half of the closure -- which of the
 * dec-needed samples must be decoded WITH pixels (by the live
 * foundry) so the landing and its continuation window are
 * bit-exact, versus which only carry the ctx chain (the background
 * entropy grind, zero pixel work).
 *
 * The walk above resolves "which samples decode at all" by
 * tracking every slot READ (CDF + pixels + motion fields alike) of
 * every decoded frame. This walk tracks only the slot reads that
 * need PIXEL content:
 *   - window frames (samples [T, wend)) are decoded by the LIVE
 *     decoder over installed symbol state: every mapped ref slot
 *     they name is a pixel read (inter prediction) or a displayed
 *     slot (show_existing);
 *   - a candidate below T joins the FULL set exactly when its
 *     refresh writes a slot whose pixels a frame above actually
 *     reads; only then do its own refs become pixel reads in turn;
 * - candidates the walk already skipped can never matter
 *     here (their writes are never read by anything above -- that
 * is what the walk proved);
 *   - entropy-only candidates read no pixels at all (no
 *     prediction, no output), so they never propagate.
 *
 * Output: full[s - lo] = 1 for samples that must decode WITH pixels.
 * Invariant: full[] ⊆ dec[] (a pixel-needed write always serves some
 * pending read, and pending_pix ⊆ the walk's pending at every
 * step, so dec[] was already set there). Soundness for the landing:
 * for every slot a window frame (or the landing T itself) reads, the
 * last writer below it is either the anchor (already decoded with
 * pixels), a FULL sample (decoded by the live decoder), or nothing
 * read pixels from it in between.
 *
 * Same inputs as bran_closure_plan (see its contract above). Returns
 * the number of FULL-marked samples, or -1 on invalid input. */
static inline int bran_pix_closure_plan(const av1_scan_hdr_t *hdrs,
                                        const int *fstart,
                                        int lo, int T, int wend,
                                        const unsigned char *dec, int span,
                                        unsigned char *full, int fspan) {
    if (!hdrs || !fstart || !dec || !full) return -1;
    if (lo < 0 || T <= lo || wend <= T) return -1;
    if (span != T - lo || fspan != span) return -1;

    unsigned pending = 0;   /* bit s = slot s's PIXELS are required by
                             * some decoded frame at a higher position */
    /* THE MFMV CHAIN, pixel half. A live-decoded umv frame reads the
     * motion field, which each estimation pass fully replaces -- so
     * the reader consumes EXACTLY the projection of the LAST estimator
     * below it, and that projection must have run ON THE LIVE decoder
     * (the grind's private mfmv never transfers). The last estimator
     * therefore decodes FULL (its estimation runs at its own position,
     * reading its REF slots' saved motion fields -- those writers are
     * pulled into the full set so the live's arrays are fresh), but
     * its OWN read is dead unless its slot saves are read above (the
     * writes & pending test) -- a refresh-0 estimator leaf decodes
     * wrong harmlessly. The recursion (reader -> estimator -> the
     * estimator's ref writers -> their estimators...) rides the
     * ordinary pending propagation: a writer whose saves an estimation
     * projects is marked by the refs below, and being decoded with
     * its saves read, ITS umv read matters, chaining to the estimator
     * below it. */
    int need_mfmv = 0;
    int marked = 0;
    int s;
    for (s = wend - 1; s > lo; s--) {
        int in_window = (s >= T);
        int fe = fstart[s - lo + 1];
        int fb = fstart[s - lo];
        int f;
        for (f = fe - 1; f >= fb; f--) {
            const av1_scan_hdr_t *h = &hdrs[f];
            if (h->show_existing) {
                if (h->sef_of_key) {
                    /* refresh 255 with the SHOWN slot's content: every
                     * pending pixel requirement redirects to the shown
                     * slot (all eight slots become its pixels). The
                     * redirection only matters when something is
                     * pending: a no-pending frame can stay entropy-only
                     * (its slot copies are pure pixel bookkeeping no
                     * reader above depends on). In the window the LIVE
                     * decoder runs the copy itself. */
                    if (pending) {
                        pending = 1u << h->sef_slot;
                        if (!in_window && !full[s - lo]) {
                            /* its slot-pixel copies must actually run
                             * (on the live decoder) so the redirected
                             * content reaches the readers above */
                            full[s - lo] = 1;
                            marked++;
                        }
                    }
                    /* the display itself reads the shown slot's pixels
                     * only in the window (candidate SEFs are hidden or
                     * their display is fed by the shown slot's own
                     * requirement chain) */
                    if (in_window) pending = 1u << h->sef_slot;
                } else if (in_window) {
                    /* plain SEF writes nothing; the DISPLAYED frame it
                     * shows must be pixel-correct in that slot */
                    pending |= 1u << h->sef_slot;
                }
                continue;
            }
            unsigned writes = (unsigned)h->refresh & 0xFFu;
            if (h->frame_type == AV1SCAN_KEY_FRAME && h->show_frame) {
                /* shown key: refresh 255 satisfies every pixel
                 * requirement the frames above still hold -- but
                 * "satisfies" means THIS frame's pixels land in those
                 * slots, so it must decode WITH PIXELS on the live
                 * foundry whenever anything is pending. The branch
                 * used to clear pending unmarked: a bitstream KEY
                 * frame that the container does NOT list in stss
                 * (mid-GOP recovery keys, remuxed open-GOP content --
                 * prev_kf stays the last SYNC key, so the planner
                 * treats it as an ordinary candidate) went
                 * dec=1/full=0 = entropy-only. The grind ingested it
                 * on its private decoder, the live never saw its
                 * pixels, and every window frame that sampled the
                 * post-key slots decoded against the ANCHOR's stale
                 * picture -- seeksim on the crafted [SEF KF_copy SEF]
                 * stream: the instant landing at kf=253/T=350
                 * mismatched 60 window frames while kf=0 targets
                 * passed (the copy equaled the anchor's own bytes).
                 * Mark full when pending & writes; the invariant
                 * full[] <= dec[] holds (the ctx walk marks every
                 * shown-key candidate dec=1 under the same writes
                 * test). */
                if ((pending & writes) && !in_window && dec[s - lo] &&
                    !full[s - lo]) {
                    full[s - lo] = 1;
                    marked++;
                }
                pending = 0;
                continue;
            }
            if (in_window) {
                /* decoded by the LIVE decoder: its refresh writes are
                 * real pixel writes (its own decode produces them), so
                 * they serve the pending reads of the frames ABOVE --
                 * apply them FIRST; its own refs then read the
                 * PRE-REFRESH content of those slots, which only the
                 * writers BELOW can provide. The order is the dec
                 * walk's order and it is load-bearing: a window frame
                 * that READS a slot it also REFRESHES (the rolling-
                 * slot pattern: altref chains that keep the slot they
                 * project from, low-latency P frames rolling LAST)
                 * must keep that requirement alive for the writer
                 * below it. The inverted order (reads then writes)
                 * cancelled the requirement at the frame itself, the
                 * true pixel provider below went entropy-only, and
                 * the landing window decoded against keyframe-stale
                 * reference pixels -- seeksim on av1_4k_grain: the
                 * T=32 landing corrupted samples 33..47 (14 frames),
                 * T=40 corrupted 41..47, while T=8/12/96 passed --
                 * the "sometimes a seek to a position I already
                 * played is not bit-exact" field report. */
                pending &= ~writes;
                if (h->has_refs) {
                    for (int i = 0; i < 7; i++)
                        if (h->refs[i] >= 0)
                            pending |= 1u << h->refs[i];
                }
                /* live-decoded umv reader: the last estimator below
                 * must have run its projection ON the live */
                if (h->umv) need_mfmv = 1;
                continue;
            }
            /* candidate below T */
            if (!dec[s - lo]) continue;   /* skipped: never read */
            if (writes & pending) {
                /* this sample's slot pixels are read by a decoded
                 * frame above: it must decode WITH pixels (on the
                 * live foundry), and its own refs become pixel reads */
                if (!full[s - lo]) { full[s - lo] = 1; marked++; }
                pending &= ~writes;
                if (h->has_refs) {
                    for (int i = 0; i < 7; i++)
                        if (h->refs[i] >= 0)
                            pending |= 1u << h->refs[i];
                }
                /* decoded with its saves read above: if it reads the
                 * motion field itself, the estimator below it must
                 * have projected on the live too */
                if (h->umv) need_mfmv = 1;
            } else if (h->umv && need_mfmv) {
                /* THE ESTIMATOR: no slot of its own is read, but the
                 * live-decoded reader directly above consumes its
                 * projection. Decode FULL on the live so the
                 * estimation runs at its own position; its REF slots'
                 * saved motion fields are the projection SOURCE, so
                 * their writers join the full set (the live's arrays
                 * must be fresh at this frame). Its own mfmv read is
                 * dead -- its saves are read by nothing -- so the
                 * chain does NOT continue through it. */
                if (!full[s - lo]) { full[s - lo] = 1; marked++; }
                if (h->has_refs) {
                    for (int i = 0; i < 7; i++)
                        if (h->refs[i] >= 0)
                            pending |= 1u << h->refs[i];
                }
                need_mfmv = 0;   /* consumed: the reader is served */
            }
            /* else: ctx-chain only -- the background entropy grind
             * carries it; its reads never touch pixels */
        }
    }
    return marked;
}

#endif /* BRAN_CLOSURE_H */
