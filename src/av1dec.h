#ifndef AV1DEC_H
#define AV1DEC_H
#include <stdint.h>
#include <stddef.h>
#include "bran_telem.h"   /* empty unless -DBRAN_TELEM (the
                           * player reads g_av1_bt + the reset/getter
                           * helpers directly from this header) */
#ifdef __cplusplus
extern "C" {
#endif

typedef struct av1dec_t av1dec_t;

/* Create AV1 decoder (no config needed - AV1 stores everything in-stream) */
av1dec_t *av1dec_create(int width, int height);

/* create with the frame foundry explicitly suppressed.
 * The player's instant-seek entropy grind runs on a private sync-mode
 * decoder on its own thread while the live decoder owns the foundry --
 * a plain av1dec_create there would CLAIM the global foundry and rip
 * its session out from under the playing pipeline (av1ff_set_owner
 * tears the previous owner down). no_ff != 0 never binds. The created
 * decoder is otherwise byte-identical (the sync path). */
av1dec_t *av1dec_create_ex(int width, int height, int no_ff);

/* entropy-grind mode. Set BEFORE the first decode of a
 * pass: every symbol + all state evolves exactly as a full decode,
 * every pixel-domain recon (prediction, itx, residual add, loop
 * filters, grain, reference pixel saves) is skipped, and the
 * reference slots keep their existing pixel bindings. rgb output is
 * never produced (pass NULL to av1dec_decode_frame). */
void av1dec_set_entropy_only(av1dec_t *dec, int on);

/* ---- DisplayFit Decode (DFD) -----------------------------------
 * Request that the engine emit its frames at (fit_w, fit_h) when the
 * coded stream is EXACTLY twice that size in BOTH dimensions and the
 * profile is DFD-safe (no superres, no screen-content tools, 4:2:0
 * 8-bit). The request latches (or is quietly refused) at the next
 * sequence-header parse, so call this BEFORE the first decode (or
 * before a seek-reset's set_config re-seed) and only for the YUV/hold
 * collect lanes -- the emitted frames are (fit_w, fit_h).
 *
 * DFD v4 (THE DEFAULT, restored by the eleventh round): the engine
 * decodes at FULL NATIVE geometry with the normative in-loop
 * filters (deblock + CDEF + LR) RUNNING -- the native lane
 * verbatim -- and the EMIT folds the finished, loop-filtered frame
 * 2x2 (round-half-even) to (fit_w, fit_h). The emitted frame is
 * bit-exact fold(native decode) by construction, which makes the
 * no-color-bleed guarantee an IDENTITY (gate-checkable against the
 * certified series) rather than a differential. The eleventh
 * round's full-clip verification gate measured that EVERY
 * folded-luma lane compounds chroma error through the reference
 * chain (the CfL prediction's spec input is the native luma
 * average; the folded lane's luma deviates and the chroma refs
 * carry it -- U MAD climbing 2.67 -> 11.16 over one deep GOP on
 * the sealed clip), so the pixel-lane "middle" is not reachable;
 * the speed comes from the PIPELINE (the P1 tile preemption + the
 * lane wakes + the tpw= telemetry that proves the entropy tiles
 * run wide).
 * The speed tiers remain pinned by env, each with its measured
 * posture: the DEFAULT (no pin, since round 14) = the v7
 * decode-1080p lane (luma at the fit grid, chroma at its coded
 * size, the whole-frame LF skipped; v2-v3-class decode work; the
 * round-14 chroma-exact fix -- the CfL co-site walk reads the true
 * native box sums through the ec_qres fold-residue plane with the
 * extent clamps repaired -- puts the keyframe chroma at the
 * loop-filter delta of the native fold, no deep-GOP drift),
 * BRAN_DFDV7=1 = the explicit form of the same lane, BRAN_DFDV4=1
 * = the bit-exact identity (native decode + the display fold),
 * BRAN_DFDV6=1 = the v6 folded-LF tier, BRAN_DFDV3=1 /
 * BRAN_DFDV2=1 = the history lanes (on this tree the v3 pin is
 * byte-identical to v2), and BRAN_DFD=0 = fully native (no emit
 * fold; present-side DisplayFit still fits the window).
 * Returns 1 if the request was accepted (pending eligibility), 0 if
 * refused (bad target or the env pin). */
int av1dec_set_fit(av1dec_t *dec, int fit_w, int fit_h);

/* 1 = the DFD lane is active (the emitted frames carry the fit
 * geometry -- v4 via the native decode + display fold, v3/v2 via the
 * half-res pixel domain). */
int av1dec_fit_active(const av1dec_t *dec);

/* is the DFD v6-family lane armed (luma-fit chroma-coded: v6 and
 * v7)? The foundry's SEF zero-copy gate reads it (these lanes' slot
 * planes carry CODED chroma, which the ring's 4:2:0 never accepts
 * zero-copy). */
int av1dec_dfv6_active(const av1dec_t *dec);

/* which DFD lane is armed: 4 = v4 native+fold (THE DEFAULT),
 * 7 = v7 decode-1080p speed pin (BRAN_DFDV7=1), 6 = the v6
 * luma-fold chroma-native pin, 3 = the v3 pin (byte-identical to
 * v2 on this tree), 2 = the older folded pin, 0 = not armed
 * (native). 10 = the v10 exact-inter tier (the fifteenth round;
 * v7's geometry + the native-luma refs, BRAN_DFDV10=1 or the
 * player's adaptive arm). For the field log's lane marker. */
int av1dec_fit_lane(const av1dec_t *dec);
/* DFD v10 (the fifteenth round -- the exact-inter tier): flip the
 * decoder's live lane at a KEYFRAME boundary (the player's adaptive
 * headroom arm; see the av1dec.c implementation note). Idempotent. */
void av1dec_set_v10(av1dec_t *dec, int on);
/* request the v10 flip at the next keyframe (the adaptive arm;
 * the headroom test's entry point). on=0 cancels. */
void av1dec_arm_v10_key(av1dec_t *dec, int on);
/* did the lane flip adaptively? (the banner/telemetry query) */
int av1dec_v10_adaptive(const av1dec_t *dec);
/* is the region-gated pipeline eligible in this session's shape?
 * (the v1.0.6 pipeline round: the foundry's LF-thread plan + the
 * native geometry + the split -- see av1_foundry.c). The [DECODE]
 * banner prints it as decode-fold(v4)+rgate. */
int av1ff_region_gated(void);

/* the most recently OUTPUT frame's dimensions (the DFD lane emits
 * (w/2, h/2); a cheap probe for benches and gates). */
void av1dec_last_out_dims(const av1dec_t *dec, int *w, int *h);

/* the most recently OUTPUT frame's planes + geometry (the decode
 * order view -- for benches that compare pixels between lanes).
 * Returns 0 with *y set (non-NULL) when a frame is available. */
int av1dec_last_planes(const av1dec_t *dec, const uint8_t **y,
                        const uint8_t **u, const uint8_t **v, int *ys,
                        int *cs, int *w, int *h);

/* install the entropy-grind decoder's post-(target-1)
 * symbol-domain state into the live decoder so the landing frame
 * decodes with the EXACT entropy state. the landing is
 * bit-exact (no ghost) -- see the capture/restore pair below; this
 * convenience form (capture + install + free in one) serves the
 * single-threaded seek simulator and the final post-grind handoff.
 * Returns 0 on install, -1 on a geometry mismatch. */
int av1ff_install_seek_state(av1dec_t *co, av1dec_t *src);

/* the state handoff as a snapshot object. The grind
 * thread parks a capture at every pixel-boundary inside the skipped
 * span (positions where the live decoder must resume FULL decoding
 * after an entropy-only stretch); the video thread restores it with
 * the foundry idle and submits that sample. av1ff_install_seek_state
 * above is the composition of the two calls. */
typedef struct av1ff_seek_state av1ff_seek_state_t;
av1ff_seek_state_t *av1ff_seek_state_capture(const av1dec_t *src);
int  av1ff_seek_state_install(av1dec_t *co,
                              const av1ff_seek_state_t *st);
void av1ff_seek_state_free(av1ff_seek_state_t *st);

/* Bootstrap a FRESH decoder from the MP4 av1C config box
 * (mp4_track_t::codec_config for av01 tracks). The av1C payload is a
 * 4-byte fixed header followed by configOBUs (normally the sequence
 * header OBU). In-band-only streams put the sequence header in sample
 * 0; after a seek reset (decoder destroyed + recreated mid-file) those
 * samples decode NOTHING without this bootstrap - the player held the
 * last frame forever after a seek. Idempotent and harmless when the
 * first sample also carries an (identical) sequence header OBU.
 * Returns the number of sequence headers ingested (0 = none found). */
int av1dec_set_config(av1dec_t *dec, const uint8_t *av1c_config,
                      size_t size);

/* Decode one frame (one MP4 sample = one or more OBUs).
 * Returns 0 on success, fills rgb_out with width*height*3 bytes of RGB. */
int av1dec_decode_frame(av1dec_t *dec, const uint8_t *data, size_t size,
                         uint8_t *rgb_out);

/*: frames decoded inside the LAST av1dec_decode_frame
 * call. Altref pyramids stack multiple hidden frame decodes into one
 * mp4 sample; the player logs this so an on-box '284ms frame' can be
 * read as '5 frames x ~57ms'. Call after av1dec_decode_frame. */
int av1dec_last_frames(const av1dec_t *dec);

/* frame foundry (async pipeline mode). When the decoder runs the
 * foundry (default on multi-core boxes; BRAN_FOUNDRY=0 disables):
 *   av1dec_submit   hands one MP4 sample to the pipeline. The
 *                   caller supplies the sample's mp4 index as the
 * tag ( FIX: assigned an internal
 *                   counter that reset to 0 on every codec
 *                   re-create, so after a mid-stream re-lock or
 *                   seek the player's ring held frames tagged
 *                   0,1,2,... against clock indices in the
 *                   thousands -- every frame was silently dropped
 *                   as "stale" and the screen froze). Returns the
 *                   tag back, or AV1SUBMIT_FULL when the node ring
 *                   is saturated: the caller must drain av1dec_collect
 *                   (which recycles finished nodes) and submit the
 *                   SAME sample again -- submit never blocks on
 *                   backpressure (the collector is the caller's own
 * thread; a blocking wait deadlocked the 
 *                   player after the first few frames).
 *   av1dec_collect  consumes the next output event IN ORDER (RGB
 *                   written when rgb_valid; a sample 'closes' on its
 *                   last event -- the caller logs (Nf) + wall then);
 *                   returns 1 = event consumed, 0 = none ready yet.
 *                   A sample's RGB can arrive on ANY of its events
 *                   (shown frame first, hidden pyramid frames after)
 *                   -- stage every rgb_valid event and present at the
 * sample's close ( semantics: the last shown
 *                   frame of the sample wins).
 *   av1dec_ff_done  1 when every submitted sample has closed (EOS
 *                   drain) */
#define AV1SUBMIT_FULL (-2)
/* r24: the foundry WEDGED (a dependency-stuck session -- lanes
 * idle, gates never open, submit would bounce FULL forever).  The
 * latch is process-global from this point: every decoder created
 * after runs the sequential lane, and the caller must recover by
 * recreating its decoder (the fresh one is foundry-less). */
#define AV1SUBMIT_WEDGED (-3)
int av1dec_submit(av1dec_t *dec, const uint8_t *data, size_t size,
                 int sample_idx);
int av1dec_collect(av1dec_t *dec, uint8_t *rgb_out, int *rgb_valid,
                   int *closed, int *sample_idx, int *nf,
                   double *wall_ms);
/* YUV-sink collect for the compact video queue. Same event
 * ordering / close semantics as av1dec_collect; copies the output
 * planes (grain applied where present) into the caller's tight
 * 4:2:0 triple (dst_ys = luma stride, dst_cs = chroma stride,
 * copy bounded to maxw x maxh) and reports the frame's out_w/out_h.
 * Present-time av1dec_yuv420_to_rgb() on that triple reproduces the
 * RGB pipeline byte-for-byte. */
int av1dec_collect_yuv(av1dec_t *dec, uint8_t *dy, uint8_t *du,
                       uint8_t *dv, int dst_ys, int dst_cs,
                       int maxw, int maxh, int *wrote, int *closed,
                       int *sample_idx, int *nf, double *wall_ms,
                       int *out_w, int *out_h);
int av1dec_ff_done(av1dec_t *dec);
/* pre-create the first foundry instances + pre-fault their
 * motion-field scratch at stream open (intro-stutter fix). Call
 * after av1dec_set_config with the video dimensions. */
void av1ff_pretouch(int width, int height);
/* A1/A2: bounded parallel help for the caller thread (see
 * av1_foundry.c); P-lane width for telemetry (0 = not hybrid).
 * av1ff_pump: the full-duty pump (chain + est + one parallel unit;
 * latched mode drives duties to quiescence). */
void av1ff_pump(void);
void av1ff_pump_light(void);
/* 1 = the lane safety latch is engaged -- the foundry
 * runs caller-only (no worker lanes; bit-exact by construction).
 * BRAN_FFLANES=1 re-enables the multi-lane pipeline. */
int  av1dec_ff_latched(void);
int  av1_tp_pwidth(void);
/* the P-lane width = P-CORE count (+1 caller HT slot when
 * the P class has SMT). Lanes >= pw are E-lanes (one E-core each).
 * 0 = not hybrid-pinned. BRAN_TP_PW overrides (see av1_tile.c). */
int  av1_tp_pw_lanes(void);
int  av1_tp_topo_masks(uint64_t *pmask, uint64_t *emask);
/* zero-copy YUV collect (frame-war emit strike). Same event
 * and close semantics as av1dec_collect_yuv; when the shown frame
 * needs no film grain, the decoder hands the caller the plane triple
 * DIRECTLY -- pointers, DECODER strides, out_w/out_h -- plus a hold
 * that keeps the triple alive after the node recycles. *hold != NULL
 * on return means zero-copy: the caller MUST av1dec_hold_release()
 * when done (present or drop), and always before av1dec_destroy.
 * *hold == NULL means the compact copy into dy/du/dv already
 * happened (film grain / unpooled fallback) -- use it exactly like
 * the av1dec_collect_yuv result. Bit-exact by construction: same
 * source planes, same converter at present time. */
typedef struct av1_buf3_t av1dec_hold_t;
int av1dec_collect_yuv_hold(av1dec_t *dec,
                            const uint8_t **py, const uint8_t **pu,
                            const uint8_t **pv, int *pys, int *pcs,
                            av1dec_hold_t **phold,
                            uint8_t *dy, uint8_t *du, uint8_t *dv,
                            int dst_ys, int dst_cs, int maxw, int maxh,
                            int *wrote, int *closed, int *sample_idx,
                            int *nf, double *wall_ms,
                            int *out_w, int *out_h);
/* drop one held plane triple (present, drop, seek flush, teardown) */
void av1dec_hold_release(av1dec_t *dec, av1dec_hold_t *h);

/* BGRA32 variant -- one pass, [B,G,R,255] per pixel,
 * byte-identical to bran_widen_rgb_bgra() applied to the RGB24
 * converter's output (the exact bytes the old two-pass composite
 * produced). AVX2 + scalar; the player's present path uses it to
 * publish straight into the UI-visible BGRA stages. */
void av1dec_yuv420_to_bgra(const uint8_t *y, const uint8_t *cb,
                           const uint8_t *cr, int y_stride, int c_stride,
                           int width, int height, uint8_t *bgra);

/* resolved presentation color description. The sequence
 * header's color_range / matrix_coefficients / chroma_sample_position
 * (parsed since v1, honored only since) resolve into these
 * integer constants -- see the section in av1dec.c for the
 * conversion contract and the coefficient derivation. */
typedef struct av1_cc_t {
    /* SINGLE-ROUNDING domains -- the chroma mix lines
     * are x16-scaled EXACT integers and the matrix rounds once:
     * R = ((Y-y_off)*y_mul + (C16-2048)*r_v + 2^19) >> 20. */
    int32_t y_off;    /* luma pre-offset: 16 (limited) / 0 (full)   */
    int32_t y_mul;    /* luma scale, 2^20 domain: 1220945 / 1048576 */
    int32_t r_v;      /* Cr -> R  coefficient, 2^16 (x16 chroma in) */
    int32_t g_u;      /* Cb -> G  coefficient, 2^16 (subtracted)    */
    int32_t g_v;      /* Cr -> G  coefficient, 2^16 (subtracted)    */
    int32_t b_u;      /* Cb -> B  coefficient, 2^16 (x16 chroma in) */
    uint8_t csp;      /* chroma_sample_position 0/1/2               */
    uint8_t nearest;  /* 1 = nearest-neighbor chroma (BRAN_CCNEAREST) */
    uint8_t legacy;   /* 1 = pixels exactly (BRAN_CCLEGACY) */
    uint8_t pad;
} av1_cc_t;

/* Resolve the decoder's CURRENT color description into *out (cheap;
 * call per frame if you like -- it reads only the parsed seq state).
 * Returns 1 when the sequence header is known, 0 (and the legacy
 * look) before the first frame. */
int av1dec_get_cc(const av1dec_t *dec, av1_cc_t *out);

/* color-correct converters: same plane geometry as the legacy
 * exports below, plus the resolved color description. cc == NULL or
 * cc->legacy selects the legacy pixels. */
void av1dec_yuv420_to_rgb_cc(const uint8_t *y, const uint8_t *cb,
                             const uint8_t *cr, int y_stride, int c_stride,
                             int width, int height, uint8_t *rgb,
                             const av1_cc_t *cc);
void av1dec_yuv420_to_bgra_cc(const uint8_t *y, const uint8_t *cb,
                              const uint8_t *cr, int y_stride, int c_stride,
                              int width, int height, uint8_t *bgra,
                              const av1_cc_t *cc);

/* THE R17 CHROMA PASSTHROUGH converters: chroma planes at the SAME
 * geometry as luma (c_stride is a full row stride; the DFD lanes'
 * coded chroma maps 1:1 onto the display grid). Same color algebra
 * as the cc twins -- the only difference is the chroma sample
 * source (no vmix/hmix upsample). */
void av1dec_yuv_cfull_to_rgb_cc(const uint8_t *y, const uint8_t *cb,
                                const uint8_t *cr, int y_stride,
                                int c_stride, int width, int height,
                                uint8_t *rgb, const av1_cc_t *cc);
void av1dec_yuv_cfull_to_bgra_cc(const uint8_t *y, const uint8_t *cb,
                                 const uint8_t *cr, int y_stride,
                                 int c_stride, int width, int height,
                                 uint8_t *bgra, const av1_cc_t *cc);
/* arm the emit-side passthrough on a decoder (the v6-family lanes;
 * BRAN_NOCHROMAPT=1 pins it off). The collect handoff then carries
 * (fit luma, coded chroma) with c_stride == y_stride; the caller
 * detects the shape from the strides. */
void av1dec_set_chroma_pt(av1dec_t *dec, int on);
int  av1dec_chroma_pt(const av1dec_t *dec);   /* the arm state */

/* DisplayFit present conversion (the v1.0.6 round): same planes, same
 * color description, but converts straight to a fit_w x fit_h BGRA
 * frame (a separable exact-area downscale folded into the same chroma
 * upsample + color math).  fit dims are clamped per axis to [2,
 * native] (never upscale an axis); when BOTH axes are native the call
 * DELEGATES to av1dec_yuv420_to_bgra_cc -- byte-identical to the
 * sealed kernel by construction, and the output is then the NATIVE
 * frame (the caller's buffer must be native-sized in that regime; the
 * player's governor guarantees it).  Any other fit writes exactly
 * fit_w*fit_h*4 bytes.  cc->legacy point-samples at fit coordinates
 * with the legacy delta math. */
void av1dec_yuv420_to_bgra_cc_fit(const uint8_t *y, const uint8_t *cb,
                                 const uint8_t *cr, int y_stride,
                                 int c_stride, int width, int height,
                                 int fit_w, int fit_h, uint8_t *bgra,
                                 const av1_cc_t *cc);

/* the fit kernel's lane-forcing twin (the ktest T7 differential):
 * force_c == 1 pins the scalar C kernel in-process; force_c == 0 is
 * the public dispatch (the AVX2 fold when the CPU + csp allow it).
 * Both lanes are bit-identical by construction -- the unit gate
 * memcmps them at every geometry. */
void av1dec_yuv420_to_bgra_cc_fit_lane(const uint8_t *y, const uint8_t *cb,
                                       const uint8_t *cr, int y_stride,
                                       int c_stride, int width, int height,
                                       int fit_w, int fit_h, uint8_t *bgra,
                                       const av1_cc_t *cc, int force_c);

/* the decoder's YUV->RGB24 converter (AVX2/SSSE3/scalar
 * dispatch), exported for the player's present-time conversion of
 * queued compact 4:2:0 triples. Identical kernel to the collect-path
 * conversion, so the deferred pipeline is bit-exact. */
void av1dec_yuv420_to_rgb(const uint8_t *y, const uint8_t *cb,
                          const uint8_t *cr, int y_stride, int c_stride,
                          int width, int height, uint8_t *rgb);

/* is the frame foundry active for this playback? (0 when
 * BRAN_FOUNDRY=0 / single-core / debug builds -- the player then
 * decodes through av1dec_decode_frame instead of submit/collect). */
int av1dec_ff_active(void);
/* r24 -- the wedge latch: 1 once a foundry session has wedged in
 * this process.  Fresh decoders are sequential from then on. */
int av1dec_ff_wedged(void);
/* r24 -- set the latch (once per process; captures the census for
 * the log).  Player-facing setter for the video thread's detector. */
void av1dec_ff_wedge_mark(const char *who);
/* r24 -- the one-line census captured at the mark (node states,
 * cursor gaps, lane/LF hearts); "" before any mark. */
const char *av1dec_ff_wedge_census(void);
/* r24 -- is THIS decoder bound to the foundry?  (The recovery
 * path's precondition: a foundry-bound decoder must be destroyed
 * + recreated, not reused.) */
int av1dec_ff_owner(const av1dec_t *dec);

/* memory ledger (implemented in av1dec.c): live counts for the
 * player's [RAM] telemetry -- pooled mi-grid entries + their bytes,
 * and idle pooled plane triples on this decoder's shared buf3 pool
 * (foundry: the coordinator's pool; sync: the decoder's own). */
int    av1dec_grid_pool_count(void);
size_t av1dec_grid_pool_bytes(void);
int    av1dec_bufpool_count(av1dec_t *dec);

/* memory census (telemetry only): live plane-triple
 * count/bytes (idle pool + every live holder), live mi-grid
 * count/bytes, live decoder instances, shared temporal-MV scratch.
 * pool take-hit vs calloc-fallback counters
 * per pool -- the evidence that pool caps trade RAM for decode-path
 * allocations (the 1-entry grid cap measured ga 2 -> 19 and was
 * reverted). */
long   av1dec_buf3_live_n(void);
long   av1dec_buf3_live_bytes(void);
long   av1dec_buf3_pool_hits(void);
long   av1dec_buf3_allocs(void);
long   av1dec_grid_pool_hits(void);
long   av1dec_grid_allocs(void);
long   av1dec_grid_live_n(void);
long   av1dec_grid_live_bytes(void);
long   av1dec_inst_n(void);
void   av1dec_inst_n_inc(void);
void   av1dec_inst_n_dec(void);   /* R17: the teardown payback */
size_t av1dec_t_size(void);
size_t av1dec_scratch_bytes(void);

/* nonzero when the sequence header declared geometry
 * the decoder cannot decode (4:4:4 / 4:2:2 / 10+bit). av1dec_decode_frame
 * refuses such streams; the player surfaces the reason at open. */
int av1dec_seq_unsupported(const av1dec_t *dec);

#ifdef BRAN_TELEM
/* deep telemetry (bran_telem.h): reset between tracks (video
 * thread, before the first submit; lanes joined or not spawned). */
void av1_bt_reset(void);
#endif

/*: tile-parallel worker lanes the decoder will use
 * (0 = sequential twin mode). Implemented in av1_tile.c. */
int av1_tp_pool_workers(void);

/*: recon-task split mode for this playback ("off" /
 * "auto" / "on"). the default is OFF (the on-box log
 * measured the auto-armed 8-lane split at 58.6 ms/frame vs 's
 * 38.7 with the same kernel); "on" via BRAN_RECONTASKS=1, "auto"
 * via BRAN_TP_SPLIT=auto. [DECODE] header field. */
const char *av1_tp_split_desc(void);

/* steady-lanes: the adaptive citizenship ladder is
 * DELETED on both sides (player + pool). av1_tp_set_urgency()
 * remains exported as an inert no-op for link compatibility;
 * av1_tp_adapt_active() always reports 0 (the [DECODE] header's
 * adapt= field reads 0 -- honest: no ladder exists).
 *
 * Remaining scheduling exports (av1_tile.c, Win32 only; POSIX
 * builds never reference them):
 *  av1_sched_mmcss_self()       OPT-IN MMCSS "Playback" bind
 * (BRAN_TP_MMCSS=1; default off). av1_sched_
 *      mmcss_revert() unbinds at thread exit.
 *  av1_sched_mmcss_prio(mode)   ladder-era leftover, kept for
 *      link compatibility; the ladder is gone so nothing calls
 *      it and it reports the unbound state.
 *  av1_sched_mmcss_active()     telemetry for the [DECODE] header. */
void av1_tp_set_urgency(int mode);
int av1_tp_adapt_active(void);
int av1_sched_mmcss_self(void);
void av1_sched_mmcss_revert(void);
int av1_sched_mmcss_prio(int mode);
int av1_sched_mmcss_active(void);
/* hybrid-topology placement. the GLPIEx scan uses the
 * REAL Windows ABI (see the notes in av1_tile.c) and runs
 * by default for TELEMETRY ONLY; av1_sched_topo_pin_self()
 * restricts the calling thread to the P-class core set ONLY when
 * BRAN_TP_TOPO=1 opted in. av1_sched_topo_desc() renders the
 * detection for the [DECODE] start header ("P2+E4" hybrid /
 * "uni6" uniform / "off"). Win32-only; POSIX builds never call. */
int av1_sched_topo_pin_self(void);
const char *av1_sched_topo_desc(void);
/* the self-diagnosing [TOPO] banner line (scan-path
 * outcome codes; see av1_tile.c). Win32-only. */
const char *av1_sched_topo_diag(void);
/* foundry-side P-class pin for the calling (video)
 * thread, used when the tile-side topo stack is off (stale env
 * opt-out / both scans failing). Win32-only; POSIX never calls. */
int av1ff_pin_caller(void);
/* is the foundry's dedicated LF thread engaged? (wide
 * foundries; BRAN_NO_LFLANE=1 opts out to the classic inline-LF
 * shape, BRAN_LFLANE=1 forces it at any lane count). Used by the
 * [DECODE] banner + the lfpipe bracket. */
int av1ff_lf_thread_active(void);
int av1ff_lf_thread_planned(void);   /* pre-spawn banner twin */
/* the LIVE foundry node-ring depth (BRAN_FFNODES
 * pin or FF_MAX_NODES) -- honest telemetry for the player's RAM
 * ledger (which had hardcoded 32 since). */
int av1ff_ring_depth(void);
/* the foundry's lenient GLPI P/E masks as the tile-side
 * topo stack's third source. 1 = hybrid box, group-0 masks valid with
 * per-core counts. Win32-only; POSIX never calls. */
int av1ff_topo_masks(uint64_t *mask_lo, uint64_t *emask_lo,
                     int *pcores, int *ecores);

/* optional between-OBUs progress callback. Fires on the CALLER'S
 * thread between OBUs while a multi-OBU sample decodes, letting the
 * host player run time-critical work (frame presentation) during long
 * altref pyramid packets. Pure observer: the callback must not touch
 * the decoder or decode again; NULL (default) is exactly the old
 * behavior. Registration is per-decoder, any time. */
void av1dec_set_obu_hook(av1dec_t *dec, void (*hook)(void *), void *ctx);

void av1dec_destroy(av1dec_t *dec);

/* soft codec reset: the decode state returns to fresh-post-create
 * (destroy + create + set_config semantics) while every allocation
 * survives -- the plane pool, the mi grid, the slot arrays, the
 * tile scratch, and (for a foundry owner) the foundry instance
 * banks and work pools. The caller re-runs av1dec_set_config after
 * (idempotent). Designed for the player's reset-seek, whose first
 * submit is the restart keyframe (self-contained by spec). Returns
 * 0 ok, -1 bad arg. */
int av1dec_reset(av1dec_t *dec);

/* ---- header-only seek-planner scanner ----------------
 * The exact-frame seek grind decodes the whole keyframe..target range
 * even though pyramid streams only need the frames the landing window
 * actually references. This scanner parses JUST the uncompressed
 * frame headers of a sample (the same parse_frame_header() the decode
 * path runs -- no tile data, no buffers, no entropy state) and keeps a
 * scalar shadow of the reference-slot map so callers can resolve, for
 * an arbitrary landing window, the minimal decode set. The context is
 * a plain calloc'd av1dec_t (parse-only fields; no frame buffers are
 * ever allocated), so it is cheap to snapshot (struct copy) and reuse.
 * AV1SCAN_* frame_type values match the internal enum order
 * (KEY, INTER, INTRA_ONLY, SWITCH). */
#define AV1SCAN_KEY_FRAME     0
#define AV1SCAN_INTER_FRAME   1
#define AV1SCAN_INTRA_ONLY    2
#define AV1SCAN_SWITCH_FRAME  3

typedef struct {
    int frame_type;      /* AV1SCAN_* (SEF: the shown slot's type) */
    int show_existing;   /* 1 = this header is a show-existing OBU */
    int sef_slot;        /* slot shown (valid when show_existing) */
    int sef_of_key;      /* SEF showing a KEY slot (refreshes all 8) */
    int show_frame;      /* 0 = hidden pyramid frame */
    int refresh;         /* refresh_frame_flags (SEF: 0, or 255 of-key) */
    int has_refs;        /* 1 = inter/switch (refs[] valid) */
    int refs[7];         /* ref_frame_idx[7]; -1 when !has_refs */
    int umv;             /* use_ref_frame_mvs: the frame READS the mfmv
                         * (TMVP) at decode AND runs the motion-field
                         * estimation at its end (the same flag gates
                         * both) -- the closure's mfmv chain seed */
} av1_scan_hdr_t;

/* Create a scanner seeded from the MP4 av1C box (codec_config).
 * Returns NULL when the box carries no sequence header (in-band-only
 * streams: the caller falls back to full grinds). */
void *av1scan_create(const uint8_t *av1c, size_t size);
/* Back to the fresh post-create state (mirrors a decoder destroy +
 * create + set_config on the decode side). Sequence header kept. */
void  av1scan_reset(void *ctx);
void  av1scan_destroy(void *ctx);
/* Snapshot src's scalar parse state into dst (dst created first, then
 * overwritten; mirrors "decoder mid-GOP" for continue-case planning). */
void  av1scan_snapshot(void *dst, const void *src);
/* Parse one MP4 sample (temporal unit). Fills out[0..max_out) with
 * EVERY frame header it contains, stacked pyramids included, in
 * decode order, and advances the shadow slot map exactly like the
 * decode path does. Returns the header count (0 = no frame OBU),
 * or -1 when the sample uses syntax the planner does not model
 * (short-signaled refs, >max_out stacked frames): the caller must
 * then fall back to the full sequential grind. */
int   av1scan_sample(void *ctx, const uint8_t *sample, size_t size,
                     av1_scan_hdr_t *out, int max_out);

#ifdef __cplusplus
}
#endif
#endif
