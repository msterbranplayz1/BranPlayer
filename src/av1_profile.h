/* av1_profile.h -- nested exclusive-time profiling instrumentation.
 * Compile decoder with -DAV1_PROFILE to enable. Zero cost otherwise.
 *
 * Model: AV1_PROF_ENTER(idx) ... AV1_PROF_LEAVE() pairs, strictly nested.
 * Each bucket accumulates INCLUSIVE time; the sum of immediate children
 * is tracked separately so the report can show SELF (exclusive) time per
 * bucket. This fixes the old single-clock TICK accounting where inner
 * ticks charged entropy time to mc/pred/coef buckets (the "stolen time"
 * bug): with ENTER/LEAVE a bucket only ever measures what actually runs
 * between its own pair.
 *
 * NOT derived from anywhere: plain clock_gettime accumulation. */
#ifndef AV1_PROFILE_H
#define AV1_PROFILE_H

#ifdef AV1_PROFILE
#include <time.h>

enum {
    AV1_PROF_ALLOC = 0,   /* frame + ref allocation        */
    AV1_PROF_CDF,         /* CDF setup / context load      */
    AV1_PROF_GRID,        /* MI grid zeroing               */
    AV1_PROF_TILE,        /* tile group decode (container) */
    AV1_PROF_DEBLOCK,     /* loop filter deblocking        */
    AV1_PROF_CDEF,        /* CDEF                          */
    AV1_PROF_LR,          /* loop restoration (7.17)       */
    AV1_PROF_WRAPUP,      /* CDF update + ref swap         */
    AV1_PROF_OUTPUT,      /* YUV->RGB output conversion    */
    AV1_PROF_ENTROPY,     /* per-block symbol decoding     */
    AV1_PROF_MC,          /* block_inter_predict inner MC  */
    AV1_PROF_PRED,        /* compute_prediction            */
    AV1_PROF_RESID,       /* residual (tokens+itx+add)     */
    AV1_PROF_COEF,        /* coeffs entropy decode         */
    AV1_PROF_RECON,       /* reconstruct: dequant+itx+add  */
    AV1_PROF_CFL,         /* chroma-from-luma (7.11.5)     */
    AV1_PROF_INTRA,       /* av1_predict_intra kernel      */
    AV1_PROF_ITX,         /* inverse transform alone       */
    AV1_PROF_ADD,         /* residual add to frame alone   */
    /* coeffs() sub-buckets (drill-down of the COEF phase) */
    AV1_PROF_COEF_CTX,    /* coeffs: above/left ctx scans  */
    AV1_PROF_COEF_EOB,    /* coeffs: eob_pt/extra/lim      */
    AV1_PROF_COEF_LVL,    /* coeffs: base+br level loop    */
    AV1_PROF_COEF_SIGN,   /* coeffs: sign + golomb pass    */
    AV1_PROF_COEF_TAIL,   /* coeffs: culLevel memsets      */
    /* decode_block sub-buckets (drill-down of ENTROPY) */
    AV1_PROF_MODEINFO,    /* mode_info: mode/mv/seg symbols */
    AV1_PROF_MVSTACK,     /* av1_find_mv_stack machinery    */
    AV1_PROF_PALETTE,     /* palette_tokens                 */
    AV1_PROF_TXSZ,        /* read_block_tx_size             */
    AV1_PROF_MIGRID,      /* per-mi grid store loop         */
    AV1_PROF_RESETCTX,    /* skip reset_block_context       */
    /* decode_block post-mode grid stores (isinters..deltalf) */
    AV1_PROF_MITAIL,      /* decode_block tail grid stores  */
    /* MC children (block_inter_predict_inner, inside MC) */
    AV1_PROF_MCCOPY,      /* unit-scale 0-phase copy path   */
    AV1_PROF_MCH0,        /* phase-zero horizontal shortcut */
    AV1_PROF_MCV0,        /* phase-zero vertical shortcut   */
    AV1_PROF_MCH,         /* 8-tap horizontal pass          */
    AV1_PROF_MCV,         /* 8-tap vertical pass            */
    AV1_PROF_MCSCL,       /* scaled (step != 1024) path     */
    /* fused single-pass MC (H+V in one call, register window) */
    AV1_PROF_MCFUSED,     /* fused w=4/8/16 unit-scale MC   */
    /* deblock drill-down (sequential profile runs only; LF pool
     * workers carry av1_prof_disabled, so these measure the serial
     * composition) */
    AV1_PROF_LFINFO,      /* lf_edge_info: grid loads + strength luts */
    AV1_PROF_LFKERN,      /* lf kernel dispatch (pair/quad/single)   */
    /* PRED children (av1_predict_inter, inside PRED) */
    AV1_PROF_PWARP,       /* av1_block_warp chunks          */
    AV1_PROF_POBMC,       /* av1_obmc blending              */
    AV1_PROF_PBLEND,      /* compound/interintra blend +    */
                          /* single-ref copy-out            */
    /* mvstack census (AV1_PROFILE builds only) */
    AV1_PROF_MVSCAN1,     /* scan_row/col(-1) + topright pt  */
    AV1_PROF_MVMID,       /* temporal + (-1,-1) + (-3)/(-5)  */
    AV1_PROF_MVSORT,      /* sort_stack x2 + extra_search    */
    AV1_PROF_MVCLAMP,     /* drl ctx + clamp loops           */
    /* modeinfo census */
    AV1_PROF_MI_HEAD,     /* seg/skip/q/cdef/dq/dlf/is_inter */
    AV1_PROF_MI_REF,      /* read_ref_frames                 */
    AV1_PROF_MI_MV,       /* av1_assign_mv                   */
    AV1_PROF_MI_AUX,      /* interintra/motion/compound/interp*/
    AV1_PROF_MI_INTRA,    /* intra branch of inter frames    */
    AV1_PROF_COUNT
};

#define AV1_PROF_MAX_DEPTH 14

extern double av1_prof_ms[AV1_PROF_COUNT];    /* inclusive total   */
extern double av1_prof_child[AV1_PROF_COUNT]; /* children subtotal */
extern double av1_prof_start[AV1_PROF_MAX_DEPTH];
extern int    av1_prof_idx[AV1_PROF_MAX_DEPTH];
extern int    av1_prof_depth;

/* Thread-safety: the ENTER/LEAVE stack + accumulators are plain shared
 * globals. Pool worker threads (tile pool, LF/CDEF pool) run ENTER/
 * LEAVE concurrently with the owning thread, which races the depth
 * stack and poisons every bucket (observed as ms values in the
 * millions on parallel-mode profiles). av1_prof_disabled is
 * THREAD-LOCAL: pool workers set it once at entry, so their ENTER/
 * LEAVE become no-ops on that thread only, the owning thread's stack
 * stays clean, and every top-level bucket it wraps -- including the
 * parallel dispatch wall times -- stays exact. Per-kernel drilldowns
 * run on sequential builds, where all children are measured. */
extern __thread int av1_prof_disabled;

static inline double av1_prof_now(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1000.0 + ts.tv_nsec / 1e6;
}

static inline void av1_prof_enter(int idx) {
    if (av1_prof_disabled) return;
    if (av1_prof_depth >= AV1_PROF_MAX_DEPTH) return; /* depth guard */
    av1_prof_start[av1_prof_depth] = av1_prof_now();
    av1_prof_idx[av1_prof_depth] = idx;
    av1_prof_depth++;
}

static inline void av1_prof_leave(void) {
    double n, t;
    int idx;
    if (av1_prof_disabled) return;
    if (av1_prof_depth <= 0) return;
    av1_prof_depth--;
    n = av1_prof_now();
    t = n - av1_prof_start[av1_prof_depth];
    idx = av1_prof_idx[av1_prof_depth];
    av1_prof_ms[idx] += t;
    if (av1_prof_depth > 0)
        av1_prof_child[av1_prof_idx[av1_prof_depth - 1]] += t;
}

#define AV1_PROF_ENTER(idx) av1_prof_enter(idx)
#define AV1_PROF_LEAVE()    av1_prof_leave()
#define AV1_PROF_OFF()      (av1_prof_disabled = 1)
void av1_prof_report(int frame);

#else
#define AV1_PROF_ENTER(idx) ((void)0)
#define AV1_PROF_LEAVE()    ((void)0)
#define AV1_PROF_OFF()      ((void)0)
#endif

#endif /* AV1_PROFILE_H */
