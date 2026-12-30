/* av1_filter.c -- AV1 in-loop filters.
 *
 * Implementation of the AV1 Bitstream & Decoding Process Specification
 * v1.0.0 with Errata 1: loop filter / deblocking process (7.14) with
 * edge loop filter (7.14.2), filter size (7.14.3), adaptive filter
 * strength (7.14.4/7.14.5), sample filtering (7.14.6 incl. filter mask,
 * narrow and wide filters); the CDEF process (7.15) with direction
 * detection (7.15.2) and the CDEF filter (7.15.3); and the loop
 * restoration process (7.17): loop restore block (7.17.1), self-guided
 * filter (7.17.2) + box filter (7.17.3), Wiener filter (7.17.4/7.17.5)
 * and get source sample (7.17.6).
 * Clean-room: written from the spec text only.
 *
 * The A/B box sums in 7.17.3 are computed with a separable sliding
 * window: the (2r+1)x(2r+1) box sum of c and of c*c equals the vertical
 * sum of horizontal strip sums. All intermediates are non-negative
 * integers bounded by 25*255^2, so the reassociation is bit-exact.
 * For pass 0 the spec notes only odd rows of A/B are ever read with a
 * nonzero weight (weight = 0 for even rows), so even rows are skipped.*/
#include "av1_internal.h"
#include "av1_smallxfer.h"   /* sx_fill/sx_copy inline spans */
#ifndef _WIN32
#include <sched.h>           /* sched_yield in the board wait */
#endif
#include "av1_tile.h"
#include "av1_profile.h"

/* Loop-filter threading: same plain-OS-thread pattern as the tile
 * decoder (design note in av1_tile.c): jobs are fully independent, so
 * each phase spawns worker threads, they drain a shared ticket, and
 * the caller joins them before the next phase starts.
 *
 * Parallelism structure (proved disjoint, so bit-exact by
 * construction):
 *   pass 0 (vertical edges)   -- the filtered lines of one edge are
 *       exactly rows [4r, 4r+3] (chroma: [4r>>subY, 4r+3>>subY] over
 *       the rowStep-strided walk), so edges in different MI-row bands
 *       touch disjoint pixels; within a band the walk stays
 *       row-ascending, col-ascending = the sequential order.
 *   pass 1 (horizontal edges) -- the filtered lines of one edge are
 *       exactly columns [4c, 4c+3] (chroma analog over colStep), so
 *       edges in different MI-col strips touch disjoint pixels;
 *       within a strip the walk stays row-ascending per column.
 *   pass 1 of a plane reads pass 0 output of the SAME plane only, so
 *   the two phases keep the per-plane pass0->pass1 dependency; the
 *   plane loop order changes to phase-parallel (all pass0s, then all
 *   pass1s), which is safe because planes are disjoint buffers and
 *   every other input (mi grid, strength LUTs) is read-only here.
 * g_lf_lim/blim/thr are rebuilt once per frame before any worker
 * starts and are only read afterwards. */
#if defined(_WIN32)
#include <windows.h>
#else
#include <pthread.h>
#include <semaphore.h>
#include <unistd.h>   /* sysconf(_SC_NPROCESSORS_ONLN) */
#endif

/* ------------------------------------------------------------------ */
/* BRAN_LF_CENSUS: throwaway call-census instrumentation (never ships;
 * compile with -DBRAN_LF_CENSUS). Counts deblock-front call traffic. */
#ifdef BRAN_LF_CENSUS
#include <stdio.h>
static unsigned long long cl_cand[3][2], cl_surv[3][2];
static unsigned long long cl_fb, cl_ksingle, cl_kpair, cl_kquad;
static unsigned long long cl_kern[4], cl_land[3], cl_sortn;
static unsigned long long cl_lvlmode[3], cl_frames;
static unsigned long long cl_knoq, cl_kq;   /* probe */
static unsigned long long cl_t_build, cl_t_sort, cl_t_walk;
static inline unsigned long long bran_tsc(void) {
    unsigned lo, hi; __asm__ __volatile__("rdtsc" : "=a"(lo), "=d"(hi));
    return ((unsigned long long)hi << 32) | lo;
}
static void bran_lfc_report(void) {
    fprintf(stderr, "\nLFCENSUS frames=%llu lvlmode(c0/c1/full)=%llu/%llu/%llu\n",
            cl_frames, cl_lvlmode[0], cl_lvlmode[1], cl_lvlmode[2]);
    for (int p = 0; p < 3; p++)
        fprintf(stderr, "  plane%d: landings=%llu p0cand=%llu p0surv=%llu "
                    "p1cand=%llu p1surv=%llu fb=%llu\n",
                    p, cl_land[p], cl_cand[p][0], cl_surv[p][0],
                    cl_cand[p][1], cl_surv[p][1], cl_fb);
    fprintf(stderr, "  kern: sse2_4line=%llu pair=%llu quad=%llu scalarfs=%llu "
                "sortn=%llu\n",
            cl_ksingle, cl_kpair, cl_kquad,
            cl_kern[0] + cl_kern[1] + cl_kern[2] + cl_kern[3], cl_sortn);
    fprintf(stderr, "probe: 256b kernel calls filter-off(all16)=%llu"
                "filter-on=%llu (%.1f%% off)\n",
            cl_knoq, cl_kq,
            (cl_knoq + cl_kq) ? 100.0 * (double)cl_knoq /
                (double)(cl_knoq + cl_kq) : 0.0);
    if (cl_frames)
        fprintf(stderr, "  phases cyc/f: build=%llu sort=%llu walk=%llu "
                    "(decisions ~= build - sort)\n",
                cl_t_build / cl_frames, cl_t_sort / cl_frames,
                cl_t_walk / cl_frames);
}
static void bran_lfc_init(void) {
    static int done = 0;
    if (!done) { done = 1; atexit(bran_lfc_report); }
}
#endif
/* ------------------------------------------------------------------ */

/* Div_Table (spec 7.15.2) */
static const int cdef_div_table[9] = {
    0, 840, 420, 280, 210, 168, 140, 120, 105
};
static const int cdef_directions[8][2][2] = {
    { { -1, 1 }, { -2, 2 } },
    { { 0, 1 }, { -1, 2 } },
    { { 0, 1 }, { 0, 2 } },
    { { 0, 1 }, { 1, 2 } },
    { { 1, 1 }, { 2, 2 } },
    { { 1, 0 }, { 2, 1 } },
    { { 1, 0 }, { 2, 0 } },
    { { 1, 0 }, { 2, -1 } }
};
static const int cdef_uv_dir[2][2][8] = {
    { { 0, 1, 2, 3, 4, 5, 6, 7 },
      { 1, 2, 2, 2, 3, 4, 6, 0 } },
    { { 7, 0, 2, 4, 5, 6, 6, 6 },
      { 0, 1, 2, 3, 4, 5, 6, 7 } }
};
static const int cdef_pri_taps[2][2] = { { 4, 2 }, { 3, 3 } };
static const int cdef_sec_taps[2][2] = { { 2, 1 }, { 2, 1 } };

/* ------------------------------------------------------------------ */
/* Deblocking (7.14)                                                   */
/* ------------------------------------------------------------------ */
static int seg_feature_active_idx(av1dec_t *d, int idx, int feature) {
    return d->fr.segmentation_enabled && d->fr.feature_enabled[idx][feature];
}

/* --- 64-entry strength LUTs (speed, bit-exact) -----------------------
 * limit/blimit/thresh are pure functions of (lvl, sharpness) and
 * sharpness is frame-constant, so the per-edge shift/clip math becomes
 * three byte loads. (The level-map experiment -- precomputing lvl per
 * mi cell in a frame sweep -- was bit-exact but measurably SLOWER:
 * the isTxEdge bail means lf_strength only runs on real edges, ~6x
 * fewer evaluations than the full-grid sweep; reverted.) */
static uint8_t g_lf_lim[64], g_lf_blim[64], g_lf_thr[64];

static uint8_t g_lf_bmask_w[AV1_BLOCK_SIZES][2][2];
static uint8_t g_lf_bmask_h[AV1_BLOCK_SIZES][2][2];
static uint8_t g_lf_txmask_w[AV1_TX_SIZES_ALL];
static uint8_t g_lf_txmask_h[AV1_TX_SIZES_ALL];

static void lf_build_luts(av1dec_t *d) {
    int shift;
    if (d->fr.loop_filter_sharpness > 4) shift = 2;
    else if (d->fr.loop_filter_sharpness > 0) shift = 1;
    else shift = 0;
    for (int lvl = 0; lvl < 64; lvl++) {
        int limit;
        if (d->fr.loop_filter_sharpness > 0)
            limit = av1_clip(lvl >> shift, 1,
                             9 - d->fr.loop_filter_sharpness);
        else
            limit = (lvl >> shift) > 1 ? (lvl >> shift) : 1;
        g_lf_lim[lvl] = (uint8_t)limit;
        g_lf_blim[lvl] = (uint8_t)(2 * (lvl + 2) + limit);
        g_lf_thr[lvl] = (uint8_t)(lvl >> 4);
    }
    /* power-of-two alignment masks for the edge tests below.
     * Every modulus the decision used -- 4*av1_num_4x4_wide/high of
     * the subsampled block size, and av1_tx_width/height -- is a
     * power of two (av1_tables.c), so (xP % m) == (xP & (m-1)) for
     * the non-negative xP/yP here: bit-exact, and replaces an idiv
     * (measured 4 idiv sites in the shipped decision core) with one
     * L1 LUT load + AND. */
    for (int m = 0; m < AV1_BLOCK_SIZES; m++)
        for (int sx = 0; sx < 2; sx++)
            for (int sy = 0; sy < 2; sy++) {
                int ps = av1_subsampled_size[m][sx][sy];
                g_lf_bmask_w[m][sx][sy] =
                    (uint8_t)(4 * av1_num_4x4_wide[ps] - 1);
                g_lf_bmask_h[m][sx][sy] =
                    (uint8_t)(4 * av1_num_4x4_high[ps] - 1);
            }
    for (int t = 0; t < AV1_TX_SIZES_ALL; t++) {
        g_lf_txmask_w[t] = (uint8_t)(av1_tx_width[t] - 1);
        g_lf_txmask_h[t] = (uint8_t)(av1_tx_height[t] - 1);
    }
    /* frame-level level-derivation tier. Census over the corpus
     * (71 streams): 77% of frames have nonzero REF deltas but ZERO
     * mode deltas, no per-mi delta LF and no segmentation LF
     * features -- for those, lf_level_sel needs exactly ONE grid
     * load (refframes, which lf_edge_info_inner already loads for
     * isIntra and passes down as refHint). 23% are fully constant.
     * Dead-load pruning is provably exact: deltalf[] is only ever
     * written by read_delta_lf (gated on delta_q_present AND
     * delta_lf_present) and zeroed at tile start; the seg branch is
     * gated on segmentation_enabled AND feature_enabled; the ref/mode
     * adds are gated on loop_filter_delta_enabled, and with all-zero
     * ref+mode deltas both adds are zero for every nShift. */
    {
        av1_lfpack_t *P = &d->lfpack;
        int dlfload = d->fr.delta_q_present && d->fr.delta_lf_present;
        int segload = 0;
        if (d->fr.segmentation_enabled) {
            for (int s = 0; s < 8 && !segload; s++)
                for (int f = 0; f < 4; f++)
                    if (d->fr.feature_enabled[s][AV1_SEG_LVL_ALT_LF_Y_V + f]) {
                        segload = 1;
                        break;
                    }
        }
        int zref = 1, zmd = 1;
        for (int k = 0; k < 8; k++)
            if (d->fr.loop_filter_ref_deltas[k]) zref = 0;
        for (int k = 0; k < 2; k++)
            if (d->fr.loop_filter_mode_deltas[k]) zmd = 0;
        for (int i = 0; i < 4; i++)
            P->lvl_const[i] = (uint8_t)d->fr.loop_filter_level[i];
        if (!dlfload && !segload && (!d->fr.loop_filter_delta_enabled ||
                                     (zref && zmd))) {
            P->lvl_mode = 0;          /* const: lvl = level[i] always */
        } else if (!dlfload && !segload && zmd &&
                   d->fr.loop_filter_delta_enabled) {
            P->lvl_mode = 1;          /* ref-only: lvl = clip(base+rd<<s) */
            for (int k = 0; k < 8; k++) {
                P->rd_tab[0][k] =
                    (int16_t)d->fr.loop_filter_ref_deltas[k];
                P->rd_tab[1][k] =
                    (int16_t)(d->fr.loop_filter_ref_deltas[k] << 1);
            }
        } else {
            P->lvl_mode = 2;          /* full per-mi path */
        }
        /* /materialize the frame-constant tuples for tiers
         * 0/1 (same expressions as lf_level_sel; the lim/blim/thr
         * entries are the same LUT loads lf_strength performs on the
         * returned level). */
        if (P->lvl_mode != 2) {
            for (int i = 0; i < 4; i++) {
                int base = P->lvl_const[i];
                int lv0 = base;
                if (lv0 > AV1_MAX_LOOP_FILTER)
                    lv0 = AV1_MAX_LOOP_FILTER;
                if (lv0 < 0) lv0 = 0;
                P->tup0[i][0] = (uint8_t)lv0;
                P->tup0[i][1] = g_lf_lim[lv0];
                P->tup0[i][2] = g_lf_blim[lv0];
                P->tup0[i][3] = g_lf_thr[lv0];
                for (int r = 0; r < 8; r++) {
                    int lv = base + P->rd_tab[base >> 5][r];
                    lv = av1_clip(lv, 0, AV1_MAX_LOOP_FILTER);
                    P->tup1[i][r][0] = (uint8_t)lv;
                    P->tup1[i][r][1] = g_lf_lim[lv];
                    P->tup1[i][r][2] = g_lf_blim[lv];
                    P->tup1[i][r][3] = g_lf_thr[lv];
                }
            }
        }
    }
}

/* Adaptive filter strength selection (spec 7.14.5).
 * tiered by the frame-level flags lf_build_luts computes.
 * refHint: the caller's already-loaded refframes[idx*2] for THIS
 * position (lf_edge_info_inner needs it for isIntra anyway), or -1
 * when the caller has no ref in hand (the lvl==0 fallback evaluates
 * the OTHER side of the edge). Modes 0/1 never read refHint < 0
 * wrongly: mode 0 ignores it, mode 1 is only entered when the frame
 * has no per-mi/seg/mode contributions, and callers that can be in
 * mode 1 with refHint < 0 (the fallback) load it below. */
static int lf_level_sel(av1dec_t *d, int row, int col, int plane, int pass,
                        int refHint) {
    av1_lfpack_t *P = &d->lfpack;
    int i = (plane == 0) ? pass : (plane + 1);
    if (P->lvl_mode == 0) return P->lvl_const[i];
    av1_mi_grid_t *g = &d->mi;
    size_t idx = (size_t)row * g->mi_stride + col;
    int ref = refHint >= 0 ? refHint : ((g->lfdec[idx] >> 6) & 7);
    if (P->lvl_mode == 1) {
        int base = P->lvl_const[i];
        int l = base + P->rd_tab[base >> 5][ref];
        return av1_clip(l, 0, AV1_MAX_LOOP_FILTER);
    }
    int segment = g->segmentids[idx];
    int mode = g->ymodes[idx];
    int modeType;
    if (mode >= 1 /* NEARESTMV */ && mode != 3 /* GLOBALMV */ &&
        mode != 15 /* GLOBAL_GLOBALMV */)
        modeType = 1;
    else
        modeType = 0;
    int deltaLF;
    if (!d->fr.delta_lf_multi) {
        deltaLF = g->deltalf[0][idx];
    } else {
        deltaLF = g->deltalf[i][idx];
    }
    int baseFilterLevel = av1_clip(deltaLF + d->fr.loop_filter_level[i],
                                    0, AV1_MAX_LOOP_FILTER);
    int lvlSeg = baseFilterLevel;
    int feature = AV1_SEG_LVL_ALT_LF_Y_V + i;
    if (seg_feature_active_idx(d, segment, feature)) {
        lvlSeg = d->fr.feature_data[segment][feature] + lvlSeg;
        lvlSeg = av1_clip(lvlSeg, 0, AV1_MAX_LOOP_FILTER);
    }
    if (d->fr.loop_filter_delta_enabled) {
        int nShift = lvlSeg >> 5;
        /* ref/mode deltas may be negative: spec's "<< nShift" is plain
         * arithmetic; use unsigned shifts to keep it well-defined. */
        if (ref == AV1_INTRA_FRAME) {
            lvlSeg += (int)((uint32_t)d->fr.loop_filter_ref_deltas[AV1_INTRA_FRAME]
                            << nShift);
        } else {
            lvlSeg += (int)((uint32_t)d->fr.loop_filter_ref_deltas[ref] << nShift) +
                      (int)((uint32_t)d->fr.loop_filter_mode_deltas[modeType]
                            << nShift);
        }
        lvlSeg = av1_clip(lvlSeg, 0, AV1_MAX_LOOP_FILTER);
    }
    return lvlSeg;
}

static void lf_strength(av1dec_t *d, int row, int col, int plane, int pass,
                        int *lvl, int *limit, int *blimit, int *thresh,
                        int refHint) {
    int lv = lf_level_sel(d, row, col, plane, pass, refHint);
    *lvl = lv;
    *limit = g_lf_lim[lv];
    *blimit = g_lf_blim[lv];
    *thresh = g_lf_thr[lv];
}

/* /inline tuple dispatcher for tiers 0/1 (see lf_build_luts).
 * Mode 2 falls through to the original outlined lf_strength, which
 * keeps the full per-mi derivation (segment/ymode/deltalf grid
 * loads) byte-for-byte. */
static inline __attribute__((always_inline)) void lf_strength_i(
    av1dec_t *d, int row, int col, int plane, int pass, int *lvl,
    int *limit, int *blimit, int *thresh, int refHint) {
    av1_lfpack_t *P = &d->lfpack;
    if (P->lvl_mode == 2) {
        lf_strength(d, row, col, plane, pass, lvl, limit, blimit,
                    thresh, refHint);
        return;
    }
    int i = (plane == 0) ? pass : (plane + 1);
    const uint8_t *tp;
    if (P->lvl_mode == 0) {
        tp = P->tup0[i];
    } else {
        int ref = refHint;
        if (ref < 0)
            ref = (int)((d->mi.lfdec[(size_t)row * d->mi.mi_stride +
                                     col] >> 6) & 7);
        tp = P->tup1[i][ref];
    }
    *lvl = tp[0];
    *limit = tp[1];
    *blimit = tp[2];
    *thresh = tp[3];
}

static uint8_t *lf_plane(av1dec_t *d, int plane, int x, int y, int *stride) {
    if (plane == 0) {
        /* THE R17 NATIVE-LUMA DEBLOCK WINDOW: while lf_ydb_p is set
         * (inside av1_loop_filter_frame's deblock block under the
         * lf_clf_ydb arm) the luma plane IS the v10 refresh triple's
         * rebuilt native luma -- lf_plane hands the window plane out
         * so every dispatch path (single/pair/quad, list and classic
         * walkers alike) filters the native plane. */
        if (d->lf_ydb_p) {
            *stride = d->lf_ydb_stride;
            return d->lf_ydb_p + (size_t)y * d->lf_ydb_stride + x;
        }
        *stride = d->y_stride;
        return d->cur[0] + (size_t)y * d->y_stride + x;
    }
    *stride = d->c_stride;
    return d->cur[plane] + (size_t)y * d->c_stride + x;
}

/* THE R17 WINDOW'S COORDINATE TWIN (see lf_plane above): during the
 * native-luma deblock window the luma plane runs at NATIVE geometry
 * -- the per-plane fold shift must not scale plane 0's coordinates
 * (the mi-grid walk is native; the identity's deblock is the exact
 * reference). Every deblock-path pfit site reads through this
 * helper; the CDEF/LR sites keep av1_pfit (those stages stay
 * skipped under the arm). */
static inline int lf_psh(const av1dec_t *d, int plane) {
    int p = av1_pfit(d, plane);
    if (p && plane == 0 && d->lf_ydb_p) return 0;
    return p;
}

/* Sample filtering (7.14.6) */
static void filter_samples(av1dec_t *d, int plane, int x, int y,
                           int limit, int blimit, int thresh, int dx, int dy,
                           int filterSize) {
    int stride;
    uint8_t *p = lf_plane(d, plane, x, y, &stride);
    int bd = d->seq.bit_depth;
    int bitd8 = bd - 8;

#ifdef AV1_LFDBG
    {
        static int lfpx = -1, lfpy = -1, lfpl = -1, lffr = -1;
        if (lfpx < 0) {
            const char *e = getenv("AV1_DBG_LFPIX");
            lfpx = lfpy = lfpl = lffr = -1;
            if (e) sscanf(e, "%d,%d,%d,%d", &lfpl, &lfpx, &lfpy, &lffr);
        }
        if (plane == lfpl && x == lfpx && y == lfpy &&
            d->frame_counter == lffr)
            fprintf(stderr, "LFPIX f%d.%d pl%d (%d,%d) dx%d dy%d fsz%d "
                    "limit%d blimit%d thresh%d\n",
                    d->frame_counter, d->obu_seq, plane, x, y, dx, dy,
                    filterSize, limit, blimit, thresh);
    }
#endif

    int filterLen;
#ifdef BRAN_LF_CENSUS
    cl_kern[filterSize == 4 ? 0 : filterSize == 8 ? 1 :
            filterSize == 14 ? 2 : 3]++;
#endif
    if (filterSize == 4) filterLen = 4;
    else if (plane != 0) filterLen = 6;
    else if (filterSize == 8) filterLen = 8;
    else filterLen = 16;

    /* load only the taps this filterSize actually consumes (the unused
     * taps' values never enter any decision or filter output; loading
     * them anyway reads past the plane at frame edges) */
    int q0 = p[0];
    int q1 = p[dy * stride + dx];
    int p0 = p[-dy * stride - dx];
    int p1 = p[-dy * 2 * stride - dx * 2];
    int q2 = 0, q3 = 0, p2 = 0, p3 = 0;
    int q4 = 0, q5 = 0, q6 = 0, p4 = 0, p5 = 0, p6 = 0;
    if (filterLen >= 6) {
        q2 = p[dy * 2 * stride + dx * 2];
        p2 = p[-dy * 3 * stride - dx * 3];
    }
    if (filterLen >= 8) {
        q3 = p[dy * 3 * stride + dx * 3];
        p3 = p[-dy * 4 * stride - dx * 4];
    }
    if (filterSize >= 16) {
        q4 = p[dy * 4 * stride + dx * 4];
        q5 = p[dy * 5 * stride + dx * 5];
        q6 = p[dy * 6 * stride + dx * 6];
        p4 = p[-dy * 5 * stride - dx * 5];
        p5 = p[-dy * 6 * stride - dx * 6];
        p6 = p[-dy * 7 * stride - dx * 7];
    }

    /* hev mask */
    int threshBd = thresh << bitd8;
    int hevMask = 0;
    hevMask |= (abs(p1 - p0) > threshBd);
    hevMask |= (abs(q1 - q0) > threshBd);

    int limitBd = limit << bitd8;
    int blimitBd = blimit << bitd8;
    int mask = 0;
    mask |= (abs(p1 - p0) > limitBd);
    mask |= (abs(q1 - q0) > limitBd);
    mask |= (abs(p0 - q0) * 2 + abs(p1 - q1) / 2 > blimitBd);
    if (filterLen >= 6) {
        mask |= (abs(p2 - p1) > limitBd);
        mask |= (abs(q2 - q1) > limitBd);
    }
    if (filterLen >= 8) {
        mask |= (abs(p3 - p2) > limitBd);
        mask |= (abs(q3 - q2) > limitBd);
    }
    int filterMask = (mask == 0);

    int flatMask = 0, flatMask2 = 0;
    if (filterSize >= 8) {
        int thresholdBd = 1 << bitd8;
        mask = 0;
        mask |= (abs(p1 - p0) > thresholdBd);
        mask |= (abs(q1 - q0) > thresholdBd);
        mask |= (abs(p2 - p0) > thresholdBd);
        mask |= (abs(q2 - q0) > thresholdBd);
        if (filterLen >= 8) {
            mask |= (abs(p3 - p0) > thresholdBd);
            mask |= (abs(q3 - q0) > thresholdBd);
        }
        flatMask = (mask == 0);
    }
    if (filterSize >= 16) {
        int thresholdBd = 1 << bitd8;
        mask = 0;
        mask |= (abs(p6 - p0) > thresholdBd);
        mask |= (abs(q6 - q0) > thresholdBd);
        mask |= (abs(p5 - p0) > thresholdBd);
        mask |= (abs(q5 - q0) > thresholdBd);
        mask |= (abs(p4 - p0) > thresholdBd);
        mask |= (abs(q4 - q0) > thresholdBd);
        flatMask2 = (mask == 0);
    }

    if (!filterMask) return;

#ifdef AV1_LFDBG
    {
        static int lfl_on = -1;
        if (lfl_on < 0) {
            const char *e = getenv("AV1_DBG_LFLINES");
            lfl_on = e ? atoi(e) : 0;
        }
        if (lfl_on && d->frame_counter == lfl_on) {
            int wd = (filterSize == 4) ? 4
                   : (plane != 0) ? 6
                   : (filterSize == 8) ? 8 : 16;
            fprintf(stderr,
                    "DLF pkt=%d obu=%d oh=%d pl=%d pass=%d row=%d col=%d "
                    "wd=%d E=%d I=%d H=%d\n",
                    d->frame_counter, d->obu_seq, d->fr.order_hint, plane,
                    (dx == 1) ? 0 : 1, y, x, wd, limit, blimit, thresh);
        }
    }
#endif

    if (filterSize == 4 || !flatMask) {
        /* narrow filter (7.14.6.3) */
        int mid = 0x80 << bitd8;
        int ps1 = p1 - mid, ps0 = p0 - mid, qs0 = q0 - mid, qs1 = q1 - mid;
        int half = 1 << (bd - 1);
        #define FC(v) av1_clip(v, -half, half - 1)
        int filter = hevMask ? FC(ps1 - qs1) : 0;
        filter = FC(filter + 3 * (qs0 - ps0));
        int filter1 = FC(filter + 4) >> 3;
        int filter2 = FC(filter + 3) >> 3;
        int oq0 = FC(qs0 - filter1) + mid;
        int op0 = FC(ps0 + filter2) + mid;
        p[0] = (uint8_t)oq0;
        p[-dy * stride - dx] = (uint8_t)op0;
        if (!hevMask) {
            filter = av1_round2(filter1, 1);
            int oq1 = FC(qs1 - filter) + mid;
            int op1 = FC(ps1 + filter) + mid;
            p[dy * stride + dx] = (uint8_t)oq1;
            p[-dy * 2 * stride - dx * 2] = (uint8_t)op1;
        }
        #undef FC
    } else {
        /* wide filter (7.14.6.4). Dispatch (7.14.6.1): filterSize == 8 or
         * flatMask2 == 0 -> log2Size 3 (8-tap); only filterSize == 16 with
         * flatMask2 == 1 -> log2Size 4 (14-tap). */
        int log2Size = (filterSize == 8 || !flatMask2) ? 3 : 4;
        int n, n2;
        if (log2Size == 4) n = 6;
        else if (plane == 0) n = 3;
        else n = 2;
        if (log2Size == 3 && plane == 0) n2 = 0;
        else n2 = 1;
        int F[14];
        for (int i = -n; i < n; i++) {
            int t = 0;
            for (int j = -n; j <= n; j++) {
                int pp = av1_clip(i + j, -(n + 1), n);
                int tap = (abs(j) <= n2) ? 2 : 1;
                t += p[pp * dy * stride + pp * dx] * tap;
            }
            F[i + 7] = av1_round2(t, log2Size);
        }
        for (int i = -n; i < n; i++)
            p[i * dy * stride + i * dx] = (uint8_t)F[i + 7];
    }
}


/* ------------------------------------------------------------------ */
/* SSE2 deblock kernel: filters all 4 lines of one edge per call.      */
/* Register layout: one XMM per pixel position (p6..q6 = X[0..13]),   */
/* each holding the 4 lines in its byte lanes. Mask decisions and     */
/* both filter results (narrow + wide) are computed per lane and      */
/* blended branchlessly. Validated bit-exact against the scalar       */
/* reference over 200k randomized cases (all sizes/planes/passes).    */
/* ------------------------------------------------------------------ */
#if defined(__x86_64__) || defined(__i386__)
#ifndef BRAN_LF_SSE2_H
#define BRAN_LF_SSE2_H
#include <emmintrin.h>
#define WIDEN(x) _mm_unpacklo_epi8((x), _mm_setzero_si128())
#define ONES128 _mm_set1_epi16(-1)

static inline __m128i absv16(__m128i a, __m128i b) {
    __m128i d = _mm_sub_epi16(a, b);
    __m128i n = _mm_cmpgt_epi16(_mm_setzero_si128(), d);   /* -1 if d<0 */
    return _mm_sub_epi16(_mm_xor_si128(d, n), n);          /* |d| = (d^n)-n */
}
static inline __m128i clipm(__m128i v, __m128i lo, __m128i hi) {
    return _mm_max_epi16(_mm_min_epi16(v, hi), lo);
}
static inline __m128i sel(__m128i m, __m128i a, __m128i b) {
    return _mm_or_si128(_mm_and_si128(m, a), _mm_andnot_si128(m, b));
}

/* The kernel. plane0: luma flag (affects wide tap counts).
 * filterSize: 4, 8 or 16 (chroma passes 8 as its max).
 * X[14]: pixel positions p6..q6 as 16-bit lanes (values 0..255).
 * lim/blim/thr are PRE-BUILT per-lane vectors: the single-edge caller
 * broadcasts one value; the dual-edge caller builds lanes 0-3 = edge A,
 * lanes 4-7 = edge B (_mm_set_epi16(b,b,b,b, a,a,a,a) -- set_epi16's
 * FIRST argument is the HIGHEST lane). Everything else in the kernel
 * is lane-wise, so two independent edges filter correctly in one
 * call. Returns the filtered positions in X, blended per lane. */
static void lf_kernel4(__m128i *X, int plane0, int filterSize,
                        __m128i lim, __m128i blim, __m128i thr) {
    /* indices: p6..p0 = 0..6, q0..q6 = 7..13 */
    const __m128i one = _mm_set1_epi16(1);

    /* ---- masks (per lane, 0xFFFF = condition TRUE) ---- */
    __m128i d10 = absv16(X[5], X[6]);      /* |p1-p0| */
    __m128i d01 = absv16(X[8], X[7]);      /* |q1-q0| */
    __m128i d00 = absv16(X[6], X[7]);      /* |p0-q0| */
    __m128i d11 = absv16(X[5], X[8]);      /* |p1-q1| */
    __m128i hev = _mm_or_si128(_mm_cmpgt_epi16(d10, thr),
                               _mm_cmpgt_epi16(d01, thr));
    int filterLen = (filterSize == 4) ? 4 : (plane0 ? filterSize : 6);
    __m128i m = _mm_or_si128(_mm_cmpgt_epi16(d10, lim),
                             _mm_cmpgt_epi16(d01, lim));
    /* 2*|p0-q0| + |p1-q1|/2 > blim  (integer ops) */
    __m128i t = _mm_add_epi16(_mm_add_epi16(d00, d00),
                              _mm_srli_epi16(d11, 1));
    m = _mm_or_si128(m, _mm_cmpgt_epi16(t, blim));
    if (filterLen >= 6) {
        m = _mm_or_si128(m, _mm_cmpgt_epi16(absv16(X[4], X[5]), lim)); /* |p2-p1| */
        m = _mm_or_si128(m, _mm_cmpgt_epi16(absv16(X[9], X[8]), lim)); /* |q2-q1| */
    }
    if (filterLen >= 8) {
        m = _mm_or_si128(m, _mm_cmpgt_epi16(absv16(X[3], X[4]), lim)); /* |p3-p2| */
        m = _mm_or_si128(m, _mm_cmpgt_epi16(absv16(X[10], X[9]), lim));/* |q3-q2| */
    }
    __m128i fmask = _mm_andnot_si128(m, ONES128);   /* filterMask (true = filter) */

    __m128i flat = _mm_setzero_si128(), flat2 = _mm_setzero_si128();
    if (filterSize >= 8) {
        m = _mm_or_si128(_mm_cmpgt_epi16(d10, one), _mm_cmpgt_epi16(d01, one));
        m = _mm_or_si128(m, _mm_cmpgt_epi16(absv16(X[4], X[6]), one)); /* |p2-p0| */
        m = _mm_or_si128(m, _mm_cmpgt_epi16(absv16(X[9], X[7]), one)); /* |q2-q0| */
        if (filterLen >= 8) {
            m = _mm_or_si128(m, _mm_cmpgt_epi16(absv16(X[3], X[6]), one)); /* |p3-p0| */
            m = _mm_or_si128(m, _mm_cmpgt_epi16(absv16(X[10], X[7]), one));/* |q3-q0| */
        }
        flat = _mm_andnot_si128(m, ONES128);
    }
    if (filterSize >= 16) {
        m = _mm_or_si128(_mm_cmpgt_epi16(absv16(X[0], X[6]), one),   /* |p6-p0| */
                         _mm_cmpgt_epi16(absv16(X[13], X[7]), one));  /* |q6-p0| */
        m = _mm_or_si128(m, _mm_cmpgt_epi16(absv16(X[1], X[6]), one));/* |p5-p0| */
        m = _mm_or_si128(m, _mm_cmpgt_epi16(absv16(X[12], X[7]), one));/*|q5-p0| */
        m = _mm_or_si128(m, _mm_cmpgt_epi16(absv16(X[2], X[6]), one));/* |p4-p0| */
        m = _mm_or_si128(m, _mm_cmpgt_epi16(absv16(X[11], X[7]), one));/*|q4-p0| */
        flat2 = _mm_andnot_si128(m, ONES128);
    }
    /* lanes that actually apply a filter: filterMask alone decides
     * WHETHER; flat decides narrow-vs-wide (not whether to filter) */
    __m128i dofilter = fmask;
    if (filterSize >= 8)
        dofilter = fmask;   /* (kept explicit: no flat gate here) */

    /* ---- narrow filter (7.14.6.3) ---- */
    {
        const __m128i lo = _mm_set1_epi16(-128), hi = _mm_set1_epi16(127);
        const __m128i mid = _mm_set1_epi16(128);
        __m128i ps1 = _mm_sub_epi16(X[5], mid), ps0 = _mm_sub_epi16(X[6], mid);
        __m128i qs0 = _mm_sub_epi16(X[7], mid), qs1 = _mm_sub_epi16(X[8], mid);
        __m128i f = sel(hev, clipm(_mm_sub_epi16(ps1, qs1), lo, hi),
                        _mm_setzero_si128());
        __m128i th3 = _mm_add_epi16(_mm_add_epi16(_mm_sub_epi16(qs0, ps0),
                                                  _mm_sub_epi16(qs0, ps0)),
                                    _mm_sub_epi16(qs0, ps0));   /* 3*(qs0-ps0) */
        f = clipm(_mm_add_epi16(f, th3), lo, hi);
        __m128i f1 = _mm_srai_epi16(clipm(_mm_add_epi16(f, _mm_set1_epi16(4)), lo, hi), 3);
        __m128i f2 = _mm_srai_epi16(clipm(_mm_add_epi16(f, _mm_set1_epi16(3)), lo, hi), 3);
        __m128i nq0 = _mm_add_epi16(clipm(_mm_sub_epi16(qs0, f1), lo, hi), mid);
        __m128i np0 = _mm_add_epi16(clipm(_mm_add_epi16(ps0, f2), lo, hi), mid);
        /* !hev: refine p1/q1 with round2(f1,1) = (f1+1)>>1 */
        __m128i fr = _mm_srai_epi16(_mm_add_epi16(f1, one), 1);
        __m128i nq1h = _mm_add_epi16(clipm(_mm_sub_epi16(qs1, fr), lo, hi), mid);
        __m128i np1h = _mm_add_epi16(clipm(_mm_add_epi16(ps1, fr), lo, hi), mid);
        __m128i nq1 = sel(hev, X[8], nq1h);
        __m128i np1 = sel(hev, X[5], np1h);
        /* blend: lanes where (size==4 || !flat) && filterMask */
        __m128i narrowSel = dofilter;
        if (filterSize >= 8)
            narrowSel = _mm_and_si128(narrowSel, _mm_andnot_si128(flat, ONES128));
        X[5] = sel(narrowSel, np1, X[5]);
        X[6] = sel(narrowSel, np0, X[6]);
        X[7] = sel(narrowSel, nq0, X[7]);
        X[8] = sel(narrowSel, nq1, X[8]);
    }

    /* ---- wide filter (7.14.6.4) ---- */
    if (filterSize >= 8) {
        /* sel8 = lanes using the 8-tap wide filter: filterMask && flat &&
         * !flat2 (flat2 is the all-zero mask when filterSize < 16) */
        const __m128i sel8 = _mm_and_si128(_mm_and_si128(fmask, flat),
                              _mm_andnot_si128(flat2, ONES128));
        int n = plane0 ? 3 : 2;
        int n2 = plane0 ? 0 : 1;
        __m128i F[6];
        for (int i = -n; i < n; i++) {
            __m128i acc = _mm_setzero_si128();
            for (int j = -n; j <= n; j++) {
                int pp = i + j;
                if (pp < -(n + 1)) pp = -(n + 1);
                if (pp > n) pp = n;
            __m128i v = X[7 + pp];
            /* tap = (abs(j) <= n2) ? 2 : 1 : n2==0 doubles only j=0,
             * n2>=1 doubles the |j|<=n2 band (center included) */
            int tap2 = (n2 == 0) ? (j == 0) : (-n2 <= j && j <= n2);
            acc = _mm_add_epi16(acc, v);
            if (tap2) acc = _mm_add_epi16(acc, v);
            }
            F[i + n] = _mm_srai_epi16(_mm_add_epi16(acc, _mm_set1_epi16(4)), 3);
        }
        for (int i = -n; i < n; i++)
            X[7 + i] = sel(sel8, F[i + n], X[7 + i]);

        if (filterSize >= 16) {
            /* 14-tap, log2Size=4, n=6, n2=1, only where filterMask && flat2 */
            const __m128i sel14 = _mm_and_si128(_mm_and_si128(fmask, flat), flat2);
            __m128i G[12];
            for (int i = -6; i < 6; i++) {
                __m128i acc = _mm_setzero_si128();
                for (int j = -6; j <= 6; j++) {
                    int pp = i + j;
                    if (pp < -7) pp = -7;
                    if (pp > 6) pp = 6;
                    __m128i v = X[7 + pp];
                    acc = _mm_add_epi16(acc, v);
                    if (-1 <= j && j <= 1) acc = _mm_add_epi16(acc, v);
                }
                G[i + 6] = _mm_srai_epi16(_mm_add_epi16(acc, _mm_set1_epi16(8)), 4);
            }
            for (int i = -6; i < 6; i++)
                X[7 + i] = sel(sel14, G[i + 6], X[7 + i]);
        }
    }
}

#undef WIDEN
#undef ONES128

/* Load/store wrapper around lf_kernel4: maps the 4 lines of one
 * loop_filter_edge invocation (positions along dx/dy) into the kernel
 * layout. p points at the edge (q0) of line 0. */
static void filter_samples4_sse2(uint8_t *p, int stride, int dx, int dy,
                                 int plane0, int filterSize,
                                 int limit, int blimit, int thresh) {
    __m128i X[14];
    /* Load ONLY the pixel positions this filterSize can actually read
     * (lf_kernel4's read set): fs=4: p1..q1; fs=8 chroma (filterLen 6):
     * p2..q2; fs=8 luma (filterLen 8): p3..q3; fs=16: p6..q6. Loading
     * all 14 unconditionally reads past the plane at frame edges
     * (e.g. the bottom 4-row edge: q6 = 6 rows below the edge) -- a
     * real heap overflow (ASan + SIGSEGV on page-boundary allocs). */
    int kmin, kmax;
    if (filterSize == 4) { kmin = 5; kmax = 8; }
    else if (filterSize >= 16) { kmin = 0; kmax = 13; }
    else if (plane0) { kmin = 3; kmax = 10; }
    else { kmin = 4; kmax = 9; }
    if (dy) {
        /* horizontal edge: the 4 lines are 4 CONTIGUOUS columns, so each
         * X[k] is one unaligned 32-bit load (was: 4 byte loads + 3
         * shifts + 3 ors); the store side mirrors it with one 32-bit
         * store. Same bytes in the same lanes -- bit-exact. Vertical
         * edges (dy == 0) keep the strided per-row loads (rows are
         * stride apart; no contiguous form exists). */
        /* libc cut: fixed-trip zero of all 14 slots BEFORE
         * the loads (idiom-opaque; the runtime-trip tail-zero loops
         * were loop-idiom-lowered to libc memset). Loads overwrite
         * [kmin..kmax]; the unloaded positions the kernel may still
         * test remain zero -- same semantics, bit-exact. */
        for (int k = 0; k < 14; k++) X[k] = _mm_setzero_si128();
        for (int k = kmin; k <= kmax; k++) {
            uint32_t u;
            memcpy(&u, p + (size_t)(k - 7) * stride, 4);
            X[k] = _mm_unpacklo_epi8(_mm_cvtsi32_si128((int)u),
                                     _mm_setzero_si128());
        }
    } else {
        for (int k = 0; k < 14; k++) {
            int off = k - 7;
            uint32_t u = 0;
            if (k >= kmin && k <= kmax) {
                /* vertical edge: the 4 lines are 4 rows (p row y..y+3) */
                for (int i = 0; i < 4; i++)
                    u |= (uint32_t)p[(size_t)i * stride + off] << (8 * i);
            }
            X[k] = _mm_unpacklo_epi8(_mm_cvtsi32_si128((int)u),
                                     _mm_setzero_si128());
        }
    }
    lf_kernel4(X, plane0, filterSize,
               _mm_set1_epi16(limit), _mm_set1_epi16(blimit),
               _mm_set1_epi16(thresh));
    /* store range = exactly the positions this filterSize modifies:
     * fs=4 narrow writes p1..q1 (k=5..8); fs=8 wide writes p2..q2
     * (k=4..9) -- for chroma the k=4/9 entries are input passthrough;
     * fs=16 14-tap writes p5..q5 (k=0..12) with k=0 passthrough. */
    int modmax = (filterSize >= 16) ? 12 : (filterSize >= 8 ? 9 : 8);
    int modmin = (filterSize >= 16) ? 0 : (filterSize >= 8 ? 4 : 5);
    if (dy) {
        for (int k = modmin; k <= modmax; k++) {
            uint32_t u = (uint32_t)_mm_cvtsi128_si32(
                _mm_packus_epi16(X[k], X[k]));
            memcpy(p + (size_t)(k - 7) * stride, &u, 4);
        }
    } else {
        for (int k = modmin; k <= modmax; k++) {
            uint32_t u = (uint32_t)_mm_cvtsi128_si32(
                _mm_packus_epi16(X[k], X[k]));
            int off = k - 7;
            for (int i = 0; i < 4; i++)
                p[(size_t)i * stride + off] = (uint8_t)(u >> (8 * i));
        }
    }
}

/* Dual-edge wrapper: filters TWO independent edges (8 lines total) in
 * one kernel call. Requirements (checked by the caller's walker):
 * same plane (=> same plane0), same filterSize, and DISJOINT pixel
 * footprints. p points at edge A's q0 of line 0; edge B's 8..4th lines
 * follow A's immediately:
 *   pass 1 (dy=1, horizontal edges, B = same row, next walk column):
 *       the 8 lines are 8 CONTIGUOUS columns, so each X[k] is one
 *       unaligned 64-bit load + one 64-bit store (two edges per
 *       load+store, halving the load/store instruction count).
 *   pass 0 (dy=0, vertical edges, B = next walk row, same column):
 *       the 8 lines are 8 rows; per tap, two 32-bit row groups are
 *       assembled byte-wise (as in the single wrapper) and combined
 *       with unpacklo_epi64 into lanes 0..7.
 * Lanes 0-3 = edge A (params limA/blimA/thrA), lanes 4-7 = edge B.
 * packus(X,X)'s low 64 bits hold s0..s7 = A's 4 results then B's 4. */
static void filter_samples_pair_sse2(uint8_t *p, int stride, int dx, int dy,
                                     int plane0, const av1_lfent_t *e) {
    /* lfent-pointer form: six register args, no stack spills.
     * lim/blim/thr unpack from the packed words with the exact
     * lfp_expand expressions (same values by construction). */
    const int filterSize = e->fs;
    const uint32_t pk2 =
        (uint32_t)e[0].pk | ((uint32_t)e[1].pk << 16);
    const int limA = (int)((pk2 >> 10) & 63),
              blimA = (int)((pk2 >> 2) & 255), thrA = (int)(pk2 & 3);
    const int limB = (int)((pk2 >> 26) & 63),
              blimB = (int)((pk2 >> 18) & 255),
              thrB = (int)((pk2 >> 16) & 3);
    __m128i X[14];
    int kmin, kmax;
    if (filterSize == 4) { kmin = 5; kmax = 8; }
    else if (filterSize >= 16) { kmin = 0; kmax = 13; }
    else if (plane0) { kmin = 3; kmax = 10; }
    else { kmin = 4; kmax = 9; }
    if (dy) {
        /* libc cut: fixed-trip zero before the loads
         * (idiom-opaque; the runtime-trip tail-zero loops were
         * loop-idiom-lowered to libc memset). */
        for (int k = 0; k < 14; k++) X[k] = _mm_setzero_si128();
        for (int k = kmin; k <= kmax; k++) {
            uint64_t u;
            memcpy(&u, p + (size_t)(k - 7) * stride, 8);
            __m128i lo = _mm_cvtsi32_si128((int)(uint32_t)u);
            __m128i hi = _mm_cvtsi32_si128((int)(uint32_t)(u >> 32));
            /* bytes b0..b3 -> 16-bit lanes 0..3; b4..b7 -> lanes 4..7 */
            X[k] = _mm_unpacklo_epi64(_mm_unpacklo_epi8(lo, _mm_setzero_si128()),
                                      _mm_unpacklo_epi8(hi, _mm_setzero_si128()));
        }
    } else {
        for (int k = 0; k < 14; k++) {
            int off = k - 7;
            uint32_t uA = 0, uB = 0;
            if (k >= kmin && k <= kmax) {
                /* vertical edges: A = rows 0..3, B = rows 4..7 */
                for (int i = 0; i < 4; i++)
                    uA |= (uint32_t)p[(size_t)i * stride + off] << (8 * i);
                for (int i = 0; i < 4; i++)
                    uB |= (uint32_t)p[(size_t)(i + 4) * stride + off] << (8 * i);
            }
            X[k] = _mm_unpacklo_epi64(
                _mm_unpacklo_epi8(_mm_cvtsi32_si128((int)uA), _mm_setzero_si128()),
                _mm_unpacklo_epi8(_mm_cvtsi32_si128((int)uB), _mm_setzero_si128()));
        }
    }
    /* lanes 0-3 = A, lanes 4-7 = B: set_epi16's FIRST arg is the
     * HIGHEST lane, so B's four values come first. */
    lf_kernel4(X, plane0, filterSize,
               _mm_set_epi16((short)limB, (short)limB, (short)limB, (short)limB,
                             (short)limA, (short)limA, (short)limA, (short)limA),
               _mm_set_epi16((short)blimB, (short)blimB, (short)blimB, (short)blimB,
                             (short)blimA, (short)blimA, (short)blimA, (short)blimA),
               _mm_set_epi16((short)thrB, (short)thrB, (short)thrB, (short)thrB,
                             (short)thrA, (short)thrA, (short)thrA, (short)thrA));
    int modmax = (filterSize >= 16) ? 12 : (filterSize >= 8 ? 9 : 8);
    int modmin = (filterSize >= 16) ? 0 : (filterSize >= 8 ? 4 : 5);
    if (dy) {
        for (int k = modmin; k <= modmax; k++) {
            uint64_t u = (uint64_t)_mm_cvtsi128_si64(
                _mm_packus_epi16(X[k], X[k]));
            memcpy(p + (size_t)(k - 7) * stride, &u, 8);
        }
    } else {
        for (int k = modmin; k <= modmax; k++) {
            uint64_t u = (uint64_t)_mm_cvtsi128_si64(
                _mm_packus_epi16(X[k], X[k]));
            uint32_t uA = (uint32_t)u, uB = (uint32_t)(u >> 32);
            int off = k - 7;
            for (int i = 0; i < 4; i++)
                p[(size_t)i * stride + off] = (uint8_t)(uA >> (8 * i));
            for (int i = 0; i < 4; i++)
                p[(size_t)(i + 4) * stride + off] = (uint8_t)(uB >> (8 * i));
        }
    }
}
#endif /* BRAN_LF_SSE2_H */

/* ------------------------------------------------------------------ */
/* AVX2 quad-edge twin: 16 lanes = 4 independent edges per kernel      */
/* call. Every kernel op is lane-wise (abs/cmp/add/sub/shifts/blend),  */
/* so the 256-bit forms compute the identical per-edge results in     */
/* lane groups 0-3 / 4-7 / 8-11 / 12-15 -- the same per-lane proof     */
/* as the dual-edge twin, extended to four edges. Params are           */
/* broadcast per lane group; loads/stores: pass 1 (dy=1) reads/writes  */
/* the 16 CONTIGUOUS bytes one row per tap (four walk columns of 4     */
/* pixels); pass 0 (dy=0) assembles the four 4-row groups with the     */
/* same byte assembly as the pair twin (load-neutral, kernel win).     */
/* Runtime cpuid dispatch, twin gate BRAN_NO_AVX2LF=1.                 */
/* ------------------------------------------------------------------ */
#if defined(__x86_64__) || defined(__i386__)
#include <immintrin.h>
__attribute__((target("avx2")))
static void lf_kernel8(__m256i *X, int plane0, int filterSize,
                       __m256i lim, __m256i blim, __m256i thr) {
    const __m256i one = _mm256_set1_epi16(1);
#define absv16q(a, b) _mm256_abs_epi16(_mm256_sub_epi16((a), (b)))
#define clipmq(v, lo, hi) _mm256_max_epi16(_mm256_min_epi16((v), (hi)), (lo))
#define selq(m, a, b) _mm256_blendv_epi8((b), (a), (m))
#define ONES256 _mm256_set1_epi16(-1)

    __m256i d10 = absv16q(X[5], X[6]);
    __m256i d01 = absv16q(X[8], X[7]);
    __m256i d00 = absv16q(X[6], X[7]);
    __m256i d11 = absv16q(X[5], X[8]);
    __m256i hev = _mm256_or_si256(_mm256_cmpgt_epi16(d10, thr),
                                  _mm256_cmpgt_epi16(d01, thr));
    int filterLen = (filterSize == 4) ? 4 : (plane0 ? filterSize : 6);
    __m256i m = _mm256_or_si256(_mm256_cmpgt_epi16(d10, lim),
                                _mm256_cmpgt_epi16(d01, lim));
    __m256i t = _mm256_add_epi16(_mm256_add_epi16(d00, d00),
                                 _mm256_srli_epi16(d11, 1));
    m = _mm256_or_si256(m, _mm256_cmpgt_epi16(t, blim));
    if (filterLen >= 6) {
        m = _mm256_or_si256(m, _mm256_cmpgt_epi16(absv16q(X[4], X[5]), lim));
        m = _mm256_or_si256(m, _mm256_cmpgt_epi16(absv16q(X[9], X[8]), lim));
    }
    if (filterLen >= 8) {
        m = _mm256_or_si256(m, _mm256_cmpgt_epi16(absv16q(X[3], X[4]), lim));
        m = _mm256_or_si256(m, _mm256_cmpgt_epi16(absv16q(X[10], X[9]), lim));
    }
    __m256i fmask = _mm256_andnot_si256(m, ONES256);
#ifdef BRAN_LF_CENSUS
    /* probe: all-lanes filter-off rate (store-elision case) */
    if (_mm256_testz_si256(fmask, fmask)) cl_knoq++; else cl_kq++;
#endif

    __m256i flat = _mm256_setzero_si256(), flat2 = _mm256_setzero_si256();
    if (filterSize >= 8) {
        m = _mm256_or_si256(_mm256_cmpgt_epi16(d10, one),
                            _mm256_cmpgt_epi16(d01, one));
        m = _mm256_or_si256(m, _mm256_cmpgt_epi16(absv16q(X[4], X[6]), one));
        m = _mm256_or_si256(m, _mm256_cmpgt_epi16(absv16q(X[9], X[7]), one));
        if (filterLen >= 8) {
            m = _mm256_or_si256(m, _mm256_cmpgt_epi16(absv16q(X[3], X[6]), one));
            m = _mm256_or_si256(m, _mm256_cmpgt_epi16(absv16q(X[10], X[7]), one));
        }
        flat = _mm256_andnot_si256(m, ONES256);
    }
    if (filterSize >= 16) {
        m = _mm256_or_si256(_mm256_cmpgt_epi16(absv16q(X[0], X[6]), one),
                            _mm256_cmpgt_epi16(absv16q(X[13], X[7]), one));
        m = _mm256_or_si256(m, _mm256_cmpgt_epi16(absv16q(X[1], X[6]), one));
        m = _mm256_or_si256(m, _mm256_cmpgt_epi16(absv16q(X[12], X[7]), one));
        m = _mm256_or_si256(m, _mm256_cmpgt_epi16(absv16q(X[2], X[6]), one));
        m = _mm256_or_si256(m, _mm256_cmpgt_epi16(absv16q(X[11], X[7]), one));
        flat2 = _mm256_andnot_si256(m, ONES256);
    }
    __m256i dofilter = fmask;

    /* narrow filter (7.14.6.3) */
    {
        const __m256i lo = _mm256_set1_epi16(-128), hi = _mm256_set1_epi16(127);
        const __m256i mid = _mm256_set1_epi16(128);
        __m256i ps1 = _mm256_sub_epi16(X[5], mid), ps0 = _mm256_sub_epi16(X[6], mid);
        __m256i qs0 = _mm256_sub_epi16(X[7], mid), qs1 = _mm256_sub_epi16(X[8], mid);
        __m256i f = selq(hev, clipmq(_mm256_sub_epi16(ps1, qs1), lo, hi),
                         _mm256_setzero_si256());
        __m256i th3 = _mm256_add_epi16(
            _mm256_add_epi16(_mm256_sub_epi16(qs0, ps0),
                             _mm256_sub_epi16(qs0, ps0)),
            _mm256_sub_epi16(qs0, ps0));
        f = clipmq(_mm256_add_epi16(f, th3), lo, hi);
        __m256i f1 = _mm256_srai_epi16(
            clipmq(_mm256_add_epi16(f, _mm256_set1_epi16(4)), lo, hi), 3);
        __m256i f2 = _mm256_srai_epi16(
            clipmq(_mm256_add_epi16(f, _mm256_set1_epi16(3)), lo, hi), 3);
        __m256i nq0 = _mm256_add_epi16(
            clipmq(_mm256_sub_epi16(qs0, f1), lo, hi), mid);
        __m256i np0 = _mm256_add_epi16(
            clipmq(_mm256_add_epi16(ps0, f2), lo, hi), mid);
        __m256i fr = _mm256_srai_epi16(_mm256_add_epi16(f1, one), 1);
        __m256i nq1h = _mm256_add_epi16(
            clipmq(_mm256_sub_epi16(qs1, fr), lo, hi), mid);
        __m256i np1h = _mm256_add_epi16(
            clipmq(_mm256_add_epi16(ps1, fr), lo, hi), mid);
        __m256i nq1 = selq(hev, X[8], nq1h);
        __m256i np1 = selq(hev, X[5], np1h);
        __m256i narrowSel = dofilter;
        if (filterSize >= 8)
            narrowSel = _mm256_and_si256(narrowSel,
                                          _mm256_andnot_si256(flat, ONES256));
        X[5] = selq(narrowSel, np1, X[5]);
        X[6] = selq(narrowSel, np0, X[6]);
        X[7] = selq(narrowSel, nq0, X[7]);
        X[8] = selq(narrowSel, nq1, X[8]);
    }

    /* wide filter (7.14.6.4) */
    if (filterSize >= 8) {
        const __m256i sel8 = _mm256_and_si256(
            _mm256_and_si256(fmask, flat),
            _mm256_andnot_si256(flat2, ONES256));
        /* sliding-window form. Luma (n=3): one doubled
         * center tap X[7+i]; chroma (n=2): triple C3(i). Window
 * slides between consecutive outputs (proofs in the 
         * header comment). */
        const int n = plane0 ? 3 : 2;
        __m256i F[6];
        if (plane0) {
            /* S7(-3) = 2*X[3] + sum_{k=3}^{7} X[k] */
            __m256i S7 = _mm256_add_epi16(X[3], X[3]);
            for (int k = 3; k <= 7; k++)
                S7 = _mm256_add_epi16(S7, X[k]);
            for (int i = -3; i <= 2; i++) {
                F[i + 3] = _mm256_srai_epi16(
                    _mm256_add_epi16(
                        _mm256_add_epi16(S7, X[7 + i]),
                        _mm256_set1_epi16(4)), 3);
                if (i <= -1) {
                    S7 = _mm256_add_epi16(
                        _mm256_sub_epi16(S7, X[3]), X[i + 11]);
                } else if (i <= 1) {
                    S7 = _mm256_add_epi16(
                        _mm256_sub_epi16(S7, X[i + 4]), X[10]);
                }
            }
        } else {
            /* S5(-2) = X[4] + sum_{k=4}^{7} X[k] */
            __m256i S5 = X[4];
            for (int k = 4; k <= 7; k++)
                S5 = _mm256_add_epi16(S5, X[k]);
            __m256i C3f = _mm256_add_epi16(
                _mm256_add_epi16(X[4], X[5]), X[6]);
            for (int i = -2; i <= 1; i++) {
                F[i + 2] = _mm256_srai_epi16(
                    _mm256_add_epi16(
                        _mm256_add_epi16(S5, C3f),
                        _mm256_set1_epi16(4)), 3);
                if (i <= -1) {
                    S5 = _mm256_add_epi16(
                        _mm256_sub_epi16(S5, X[4]), X[i + 10]);
                    C3f = _mm256_add_epi16(
                        _mm256_sub_epi16(C3f, X[7 + i - 1]),
                        X[7 + i + 2]);
                } else {   /* i = 0 -> S5(1), C3(1) for the last out */
                    S5 = _mm256_add_epi16(
                        _mm256_sub_epi16(S5, X[5]), X[9]);
                    C3f = _mm256_add_epi16(
                        _mm256_sub_epi16(C3f, X[6]), X[9]);
                }
            }
        }
        for (int i = -n; i < n; i++)
            X[7 + i] = selq(sel8, F[i + n], X[7 + i]);

        if (filterSize >= 16) {
            const __m256i sel14 = _mm256_and_si256(
                _mm256_and_si256(fmask, flat), flat2);
            /* sliding-window 14-tap (see the header
             * comment for the closed forms + slide proofs). The
             * accumulated tap values are identical to the original
             * per-output sums, so every output is bit-identical. */
            __m256i G[12];
            /* S13(-6) = 5*X[0] + sum_{k=0}^{7} X[k]
             * C3(-6)  = X[0] + X[1] + X[2]                    */
            __m256i S13 = _mm256_add_epi16(
                _mm256_slli_epi16(X[0], 2), X[0]);   /* 5*X[0] */
            for (int k = 0; k <= 7; k++)
                S13 = _mm256_add_epi16(S13, X[k]);
            /* 5*X[0] + sum_{k=0..7} = 6*X[0] + sum_{k=1..7} */
            __m256i C3 = _mm256_add_epi16(
                _mm256_add_epi16(X[0], X[1]), X[2]);
            int gi = 0;
            for (int i = -6; i <= -1; i++) {
                G[gi++] = _mm256_srai_epi16(
                    _mm256_add_epi16(_mm256_add_epi16(S13, C3),
                                     _mm256_set1_epi16(8)), 4);
                S13 = _mm256_add_epi16(
                    _mm256_sub_epi16(S13, X[0]), X[i + 14]);
                C3 = _mm256_add_epi16(
                    _mm256_sub_epi16(C3, X[7 + i - 1]), X[7 + i + 2]);
            }
            /* i = 0 reached: S13(0) = S13(-1) - X[0] + X[13] (the
             * last low-slide above produced it), C3(0) ready. */
            for (int i = 0; i <= 5; i++) {
                G[gi++] = _mm256_srai_epi16(
                    _mm256_add_epi16(_mm256_add_epi16(S13, C3),
                                     _mm256_set1_epi16(8)), 4);
                if (i < 5) {
                    /* the final iteration's S13/C3 slides
                     * are dead (the loop exits; nothing reads them
                     * after), and the C3 slide would index X[14] --
                     * one past the 14-slot register window. Skipping
                     * the dead updates keeps every G value identical
                     * while removing the stray stack read ASan flags
                     * (it read adjacent stack and discarded the
                     * value; output was always unaffected). */
                    S13 = _mm256_add_epi16(
                        _mm256_sub_epi16(S13, X[i + 1]), X[13]);
                    C3 = _mm256_add_epi16(
                        _mm256_sub_epi16(C3, X[7 + i - 1]),
                        X[7 + i + 2]);
                }
            }
            gi = 0;
            for (int i = -6; i < 6; i++)
                X[7 + i] = selq(sel14, G[gi++], X[7 + i]);
        }
    }
#undef absv16q
#undef clipmq
#undef selq
#undef ONES256
}

/* AVX2 deblock availability: 8-bit only, BRAN_NO_AVX2LF twin. */
static int lf_avx2_ok(av1dec_t *d) {
    static _Thread_local int no = -1;   /* cleanup: TLS, no init race */
    if (no < 0)
        no = (getenv("BRAN_NO_AVX2LF") != NULL) ||
             !__builtin_cpu_supports("avx2");
    return d->seq.bit_depth == 8 && !no;
}

/* 8x8 byte-granular transpose network (SSE2 intrinsics, no
 * lane-crossing). Input: eight "row" vectors, each holding its 8
 * source bytes in the LOW qword (high qword ignored). Output: four
 * pair registers, out[m] = [column 2m | column 2m+1], each column
 * being the 8 bytes of that column across the 8 input rows, in input
 * order. Network (verified lane-by-lane):
 *   stage 1  8-bit interleave of row pairs (0,1)(2,3)(4,5)(6,7)
 *   stage 2  16-bit interleave -> 4x4 byte blocks (col-group x rowgrp)
 *   stage 3  32-bit interleave -> 8-byte columns, two per register
 * The same network transposes in BOTH directions (the store path
 * feeds column vectors back in and gets row pairs out), which is how
 * the quad wrapper's dx arm uses it. */
#define LF_TP8_PARAMS __m128i r0, __m128i r1, __m128i r2, __m128i r3, \
                       __m128i r4, __m128i r5, __m128i r6, __m128i r7, \
                       __m128i out[4]
static inline void lf_tp8(LF_TP8_PARAMS) {
    __m128i a0 = _mm_unpacklo_epi8(r0, r1);
    __m128i a1 = _mm_unpacklo_epi8(r2, r3);
    __m128i a2 = _mm_unpacklo_epi8(r4, r5);
    __m128i a3 = _mm_unpacklo_epi8(r6, r7);
    __m128i b0 = _mm_unpacklo_epi16(a0, a1);   /* cols 0-3 x rows 0-3 */
    __m128i b1 = _mm_unpackhi_epi16(a0, a1);   /* cols 4-7 x rows 0-3 */
    __m128i b2 = _mm_unpacklo_epi16(a2, a3);   /* cols 0-3 x rows 4-7 */
    __m128i b3 = _mm_unpackhi_epi16(a2, a3);   /* cols 4-7 x rows 4-7 */
    out[0] = _mm_unpacklo_epi32(b0, b2);       /* col0 | col1 */
    out[1] = _mm_unpackhi_epi32(b0, b2);       /* col2 | col3 */
    out[2] = _mm_unpacklo_epi32(b1, b3);       /* col4 | col5 */
    out[3] = _mm_unpackhi_epi32(b1, b3);       /* col6 | col7 */
}

/* store one transposed-back row of NP modified bytes at q.
 * rowA holds modified columns 0-7 (low qword), rowB columns 8-12
 * (only used when NP == 13). NP in {4, 6, 13} by the kmin/kmax
 * taxonomy; stores never exceed the scalar path's write reach. */
static inline void lf_store_row(uint8_t *q, __m128i rowA,
                                __m128i rowB, int NP) {
    if (NP == 4) {
        *(uint32_t *)(uintptr_t)q = (uint32_t)_mm_cvtsi128_si32(rowA);
    } else if (NP == 6) {
        *(uint32_t *)(uintptr_t)q = (uint32_t)_mm_cvtsi128_si32(rowA);
        *(uint16_t *)(uintptr_t)(q + 4) =
            (uint16_t)(_mm_cvtsi128_si32(_mm_srli_si128(rowA, 4)) & 0xFFFF);
    } else {   /* NP == 13 */
        *(uint64_t *)(uintptr_t)q = (uint64_t)_mm_cvtsi128_si64(rowA);
        *(uint32_t *)(uintptr_t)(q + 8) = (uint32_t)_mm_cvtsi128_si32(rowB);
        q[12] = (uint8_t)(_mm_cvtsi128_si32(_mm_srli_si128(rowB, 4)) & 0xFF);
    }
}


/* per-lane (lim, blim, thr) vectors for a 4-edge chunk,
 * built from the four packed pk words with ONE unpack tree + three
 * lane-wise shift/and pairs. Proof of lane layout: pk4 holds
 * [pk0|pk1|pk2|pk3] as 16-bit words; set1_epi64x places that quad in
 * both 128-bit lanes, so per lane the words are [pk0,pk1,pk2,pk3];
 * unpacklo(t,t) then duplicates each word across a 4-lane group:
 * lo = [pk0 x4, pk1 x4] (per lane), hi = [pk2 x4, pk3 x4]; taking
 * low128(lo) as lanes 0-7 and high128(hi) as lanes 8-15 yields
 * W = [pk0 x4 | pk1 x4 | pk2 x4 | pk3 x4] -- exactly the lane groups
 * the three _mm256_set_epi16 builds used to materialize (edge A in
 * lanes 0-3 ... edge D in lanes 12-15). The pk bit layout
 * (lim<<10 | blim<<2 | thr, 6/8/2 bits) is the same packing
 * lf_pack_params wrote and lfp_expand reads, so
 *   lim  = (W >> 10) & 63
 *   blim = (W >> 2)  & 255
 *   thr  =  W        & 3
 * are the identical per-lane values. */
static inline __attribute__((target("avx2"))) __m256i
lf_pk4_words(uint64_t pk4) {
    const __m256i w = _mm256_set1_epi64x((int64_t)pk4);
    const __m256i t = _mm256_unpacklo_epi16(w, w);
    const __m256i lo = _mm256_unpacklo_epi16(t, t);
    const __m256i hi = _mm256_unpackhi_epi16(t, t);
    return _mm256_inserti128_si256(
        _mm256_castsi128_si256(_mm256_castsi256_si128(lo)),
        _mm256_extracti128_si256(hi, 1), 1);
}

/* Quad wrapper: filters FOUR independent edges (16 lines) in one
 * kernel call. Same requirements as the pair twin (same plane /
 * filterSize, disjoint footprints, decisions already made). p points
 * at edge A's q0 of line 0; the three other edges' line groups follow
 * contiguously for dy=1 (16 walk columns) / by 4-row groups for
 * dy=0 (4 consecutive walk rows). */
__attribute__((target("avx2")))
__attribute__((target("avx2")))
static void filter_samples_group_avx2(uint8_t *p, int stride, int dx,
                                      int dy, int plane0,
                                      const av1_lfent_t *e, int n) {
    /* B1 ( §2 D1): grouped deblock kernel -- ONE call for a
     * run of n consecutive equal-fs edges (n in [8,32], multiple of
     * 4; the walker builds runs only from real in-band edges with
     * the same adjacency the quad check used, extended to the run).
     * The run is processed in 4-edge chunks whose loads, lane math,
     * params and stores are IDENTICAL to the quad kernel's -- the
     * output is bit-identical by construction. The wins: one
     * prologue (kmin/kmax, filterSize unpack) per run instead of per
     * quad, and on the dy arm one 32-byte row load feeding TWO
     * chunks (chunk h+1's 16-byte span is contiguous with chunk h's:
     * pass-1 run entries are adjacent 4-plane-byte column groups of
     * the same 14 pixel rows). Load/store reach == two adjacent
     * quads, never more. */
    const int filterSize = e->fs;
    int kmin, kmax;
    if (filterSize == 4) { kmin = 5; kmax = 8; }
    else if (filterSize >= 16) { kmin = 0; kmax = 13; }
    else if (plane0) { kmin = 3; kmax = 10; }
    else { kmin = 4; kmax = 9; }
    const int modmax = (filterSize >= 16) ? 12 : (filterSize >= 8 ? 9 : 8);
    const int modmin = (filterSize >= 16) ? 0 : (filterSize >= 8 ? 4 : 5);
    int g = 0;
    if (dy) {
        /* B1 rev2: fixed-name XA/XB arrays (no dynamic chunk
         * index -- the X[2][14] form spilled the whole working set
         * to the stack and the kernel matched the quad's speed).
         * Chunk bodies are textual twins: load sharing stays (one
         * 32-byte row load feeds XA+XB), register residency returns
         * (the A/B perf probe found the spill). */
#define LF_GROUP_CHUNK(X_, ee_, q_) do {                                  \
            const uint64_t pk4_ = (uint64_t)(ee_)[0].pk |                 \
                ((uint64_t)(ee_)[1].pk << 16) |                           \
                ((uint64_t)(ee_)[2].pk << 32) |                           \
                ((uint64_t)(ee_)[3].pk << 48);                            \
            /* lane-wise param unpack (see lf_pk4_words) */     \
            const __m256i W_ = lf_pk4_words(pk4_);                        \
            lf_kernel8(X_, plane0, filterSize,                            \
                _mm256_and_si256(_mm256_srli_epi16(W_, 10),               \
                                 _mm256_set1_epi16(63)),                  \
                _mm256_and_si256(_mm256_srli_epi16(W_, 2),                \
                                 _mm256_set1_epi16(255)),                 \
                _mm256_and_si256(W_, _mm256_set1_epi16(3)));              \
            for (int k_ = modmin; k_ <= modmax; k_++) {                   \
                __m256i b_ = _mm256_permute4x64_epi64(                    \
                    _mm256_packus_epi16(X_[k_], X_[k_]), 0xD8);           \
                _mm_storeu_si128((__m128i *)((q_) +                       \
                                     (size_t)(k_ - 7) * stride),          \
                                 _mm256_castsi256_si128(b_));             \
            }                                                             \
        } while (0)
        while (g < n) {
            __m256i XA[14], XB[14];
            const int two = (n - g >= 8);
            /* libc cut: fixed-trip-count zero of ALL slots
             * first (a constant-trip loop of intrinsic stores is
             * idiom-opaque; the runtime-trip tail-zero loops here
             * were loop-idiom-lowered to libc memset -- the #1 libc
             * call site of the 4K census, ~2 calls per edge-run).
             * The load loops below overwrite [kmin..kmax]; every
             * slot ends with the identical value the tail-zeroing
             * produced -- bit-exact by construction. XB stores in
             * the !two path are dead (never read). */
            for (int k = 0; k < 14; k++) {
                XA[k] = _mm256_setzero_si256();
                XB[k] = _mm256_setzero_si256();
            }
            if (two) {
                for (int k = kmin; k <= kmax; k++) {
                    __m256i w = _mm256_loadu_si256(
                        (const __m256i *)(p + (size_t)(k - 7) * stride));
                    XA[k] = _mm256_cvtepu8_epi16(
                        _mm256_castsi256_si128(w));
                    XB[k] = _mm256_cvtepu8_epi16(
                        _mm256_extracti128_si256(w, 1));
                }
            } else {
                for (int k = kmin; k <= kmax; k++) {
                    XA[k] = _mm256_cvtepu8_epi16(_mm_loadu_si128(
                        (const __m128i *)(p + (size_t)(k - 7) * stride)));
                }
            }
            LF_GROUP_CHUNK(XA, e + g, p);
            if (two) LF_GROUP_CHUNK(XB, e + g + 4, p + 16);
            p += (size_t)(two ? 32 : 16);
            g += two ? 8 : 4;
        }
#undef LF_GROUP_CHUNK
        return;
    }
    /* dx arm: 4-edge chunks down the rows (chunk h at p+16*h*stride).
     * Loads cannot merge across chunks (disjoint rows) -- the win is
     * the amortized prologue and the single call. Chunk body = the
 * quad's transpose path, regrouped. */
    while (g < n) {
        const av1_lfent_t *ee = e + g;
        const int N = kmax - kmin + 1;
        __m128i r[16];
        for (int i = 0; i < 16; i++) {
            const uint8_t *q = p + (size_t)i * stride + (kmin - 7);
            if (N >= 14) {
                r[i] = _mm_loadu_si128((const __m128i *)q);
            } else if (N >= 6) {
                r[i] = _mm_loadl_epi64((const __m128i *)q);
            } else {
                uint32_t u;
                memcpy(&u, q, 4);
                r[i] = _mm_cvtsi32_si128((int)u);
            }
        }
        __m256i X[14];
        /* libc cut: fixed-trip zero (idiom-opaque) -- the
         * runtime-trip tail-zero loops were loop-idiom-lowered to
         * libc memset (4K census: top libc call site family).
         * Transpose inserts overwrite [kmin..kmax]; final values
         * identical -- bit-exact by construction. */
        for (int k = 0; k < 14; k++) X[k] = _mm256_setzero_si256();
        __m128i pa[4], qa[4];
        lf_tp8(r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7], pa);
        lf_tp8(r[8], r[9], r[10], r[11], r[12], r[13], r[14], r[15], qa);
        __m128i pb[4], qb[4];
        if (N > 8) {
            __m128i s[8];
            for (int i = 0; i < 8; i++)
                s[i] = _mm_srli_si128(r[i], 8);
            lf_tp8(s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7], pb);
            for (int i = 0; i < 8; i++)
                s[i] = _mm_srli_si128(r[i + 8], 8);
            lf_tp8(s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7], qb);
        }
        for (int j = 0; j < N; j++) {
            const int grp = j >> 3, j8 = j & 7;
            const __m128i *plo = grp ? pb : pa;
            const __m128i *phi = grp ? qb : qa;
            __m128i clo = (j8 & 1)
                ? _mm_unpackhi_epi64(plo[j8 >> 1], plo[j8 >> 1])
                : plo[j8 >> 1];
            __m128i chi = (j8 & 1)
                ? _mm_unpackhi_epi64(phi[j8 >> 1], phi[j8 >> 1])
                : phi[j8 >> 1];
            X[kmin + j] = _mm256_inserti128_si256(
                _mm256_castsi128_si256(_mm_cvtepu8_epi16(clo)),
                _mm_cvtepu8_epi16(chi), 1);
        }
        const uint64_t pk4 = (uint64_t)ee[0].pk |
            ((uint64_t)ee[1].pk << 16) |
            ((uint64_t)ee[2].pk << 32) |
            ((uint64_t)ee[3].pk << 48);
        /* lane-wise param unpack (see lf_pk4_words) */
        const __m256i W = lf_pk4_words(pk4);
        lf_kernel8(X, plane0, filterSize,
            _mm256_and_si256(_mm256_srli_epi16(W, 10),
                             _mm256_set1_epi16(63)),
            _mm256_and_si256(_mm256_srli_epi16(W, 2),
                             _mm256_set1_epi16(255)),
            _mm256_and_si256(W, _mm256_set1_epi16(3)));
        const int NP = modmax - modmin + 1;
        __m128i cv_lo[16], cv_hi[16];
        for (int j = 0; j < NP; j++) {
            __m256i b = _mm256_packus_epi16(X[modmin + j], X[modmin + j]);
            cv_lo[j] = _mm256_castsi256_si128(b);
            cv_hi[j] = _mm256_extracti128_si256(b, 1);
        }
        for (int j = NP; j < 8; j++) { cv_lo[j] = cv_lo[0]; cv_hi[j] = cv_hi[0]; }
        __m128i ra[4], ha[4];
        lf_tp8(cv_lo[0], cv_lo[1], cv_lo[2], cv_lo[3],
               cv_lo[4], cv_lo[5], cv_lo[6], cv_lo[7], ra);
        lf_tp8(cv_hi[0], cv_hi[1], cv_hi[2], cv_hi[3],
               cv_hi[4], cv_hi[5], cv_hi[6], cv_hi[7], ha);
        __m128i rb[4], hb[4];
        if (NP > 8) {
            __m128i bl[8], bh[8];
            for (int j = 0; j < 8; j++) {
                bl[j] = (8 + j < NP) ? cv_lo[8 + j] : cv_lo[0];
                bh[j] = (8 + j < NP) ? cv_hi[8 + j] : cv_hi[0];
            }
            lf_tp8(bl[0], bl[1], bl[2], bl[3], bl[4], bl[5], bl[6], bl[7], rb);
            lf_tp8(bh[0], bh[1], bh[2], bh[3], bh[4], bh[5], bh[6], bh[7], hb);
        }
        uint8_t *sb = p + (modmin - 7);
        for (int m = 0; m < 4; m++) {
            __m128i rA0 = ra[m];
            __m128i rA1 = _mm_unpackhi_epi64(ra[m], ra[m]);
            __m128i rB0 = ha[m];
            __m128i rB1 = _mm_unpackhi_epi64(ha[m], ha[m]);
            __m128i r2A0 = NP > 8 ? rb[m] : rA0;
            __m128i r2A1 = NP > 8 ? _mm_unpackhi_epi64(rb[m], rb[m]) : rA1;
            __m128i r2B0 = NP > 8 ? hb[m] : rB0;
            __m128i r2B1 = NP > 8 ? _mm_unpackhi_epi64(hb[m], hb[m]) : rB1;
            lf_store_row(sb + (size_t)(2 * m) * stride, rA0, r2A0, NP);
            lf_store_row(sb + (size_t)(2 * m + 1) * stride, rA1, r2A1, NP);
            lf_store_row(sb + (size_t)(2 * m + 8) * stride, rB0, r2B0, NP);
            lf_store_row(sb + (size_t)(2 * m + 9) * stride, rB1, r2B1, NP);
        }
        p += (size_t)16 * stride;
        g += 4;
    }
}

__attribute__((target("avx2")))
static void filter_samples_quad_avx2(uint8_t *p, int stride, int dx, int dy,
                                     int plane0, const av1_lfent_t *e) {
    /* lfent-pointer form: six register args, no stack spills
     * (the old 18-arg call spilled 12; the walk phase measured
     * ~655 cycles per quad dispatch). Params unpack from the packed
     * words with the exact lfp_expand expressions. */
    const int filterSize = e->fs;
    const uint64_t pk4 = (uint64_t)e[0].pk | ((uint64_t)e[1].pk << 16) |
                         ((uint64_t)e[2].pk << 32) |
                         ((uint64_t)e[3].pk << 48);
    /* lane-wise param unpack (see lf_pk4_words); the three
     * vectors carry the identical per-lane values the set_epi16
     * builds below used to materialize. */
    const __m256i Wq = lf_pk4_words(pk4);
    const __m256i limV =
        _mm256_and_si256(_mm256_srli_epi16(Wq, 10), _mm256_set1_epi16(63));
    const __m256i blimV =
        _mm256_and_si256(_mm256_srli_epi16(Wq, 2), _mm256_set1_epi16(255));
    const __m256i thrV = _mm256_and_si256(Wq, _mm256_set1_epi16(3));
    __m256i X[14];
    /* libc cut: fixed-trip zero of all 14 slots (idiom-
     * opaque; the runtime-trip tail-zero loops in BOTH arms were
     * loop-idiom-lowered to libc memset, the #1 4K-census site).
     * Both arms overwrite [kmin..kmax]; final values identical --
     * bit-exact by construction. */
    for (int k = 0; k < 14; k++) X[k] = _mm256_setzero_si256();
    int kmin, kmax;
    if (filterSize == 4) { kmin = 5; kmax = 8; }
    else if (filterSize >= 16) { kmin = 0; kmax = 13; }
    else if (plane0) { kmin = 3; kmax = 10; }
    else { kmin = 4; kmax = 9; }
    if (dy) {
        for (int k = kmin; k <= kmax; k++) {
            /* 16 contiguous pixels of row (k-7): lanes 0-15 in order */
            X[k] = _mm256_cvtepu8_epi16(
                _mm_loadu_si128((const __m128i *)(p + (size_t)(k - 7) * stride)));
        }
    } else {
        /* vertical edges via vector transpose. The old arm built
         * every X[k] from SIXTEEN scalar byte loads + shifts/ORs (224
         * scattered reads per 4-edge group) and stored 64-208 single
         * bytes; this arm loads the same byte spans contiguously (16
         * row loads, each 4/8/8/16 bytes = exactly the scalar path's
         * in-frame reach class), transposes with the lf_tp8 unpack
         * network, and stores per row. Lane semantics are IDENTICAL
         * to the old packing (lane i = row i of column k-7), so the
         * kernel and its parameters are untouched -- bit-exact by
         * construction, anchor-gated.
         *
         * Load-width safety (all bounds are the frame plane, never
         * padding): luma fs=8 edges sit at multiples of 8 with x in
         * [8, W-8] -> the 8-byte row load spans [x-3, x+4] in-frame;
         * chroma fs=8 loads exactly its 8-byte reach; fs=4 loads its
         * exact 4 bytes; fs>=16 edges sit at multiples of 32 with x
         * in [32, W-32] -> the 16-byte row load spans [x-7, x+8],
         * in-frame by 24 bytes on the right. */
        const int N = kmax - kmin + 1;
        __m128i r[16];
        for (int i = 0; i < 16; i++) {
            const uint8_t *q = p + (size_t)i * stride + (kmin - 7);
            if (N >= 14) {
                r[i] = _mm_loadu_si128((const __m128i *)q);
            } else if (N >= 6) {
                r[i] = _mm_loadl_epi64((const __m128i *)q);
            } else {
                uint32_t u;
                memcpy(&u, q, 4);
                r[i] = _mm_cvtsi32_si128((int)u);
            }
        }
        __m128i pa[4], qa[4];   /* group 0: rows 0-7 / 8-15, cols 0-7 */
        lf_tp8(r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7], pa);
        lf_tp8(r[8], r[9], r[10], r[11], r[12], r[13], r[14], r[15], qa);
        __m128i pb[4], qb[4];   /* group 1 (N > 8): cols 8-13 */
        if (N > 8) {
            __m128i s[8];
            for (int i = 0; i < 8; i++)
                s[i] = _mm_srli_si128(r[i], 8);
            lf_tp8(s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7], pb);
            for (int i = 0; i < 8; i++)
                s[i] = _mm_srli_si128(r[i + 8], 8);
            lf_tp8(s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7], qb);
        }
        for (int j = 0; j < N; j++) {
            const int grp = j >> 3, j8 = j & 7;
            const __m128i *plo = grp ? pb : pa;
            const __m128i *phi = grp ? qb : qa;
            __m128i clo = (j8 & 1)
                ? _mm_unpackhi_epi64(plo[j8 >> 1], plo[j8 >> 1])
                : plo[j8 >> 1];
            __m128i chi = (j8 & 1)
                ? _mm_unpackhi_epi64(phi[j8 >> 1], phi[j8 >> 1])
                : phi[j8 >> 1];
            X[kmin + j] = _mm256_inserti128_si256(
                _mm256_castsi128_si256(_mm_cvtepu8_epi16(clo)),
                _mm_cvtepu8_epi16(chi), 1);
        }
    }
    lf_kernel8(X, plane0, filterSize, limV, blimV, thrV);
    int modmax = (filterSize >= 16) ? 12 : (filterSize >= 8 ? 9 : 8);
    int modmin = (filterSize >= 16) ? 0 : (filterSize >= 8 ? 4 : 5);
    if (dy) {
        for (int k = modmin; k <= modmax; k++) {
            /* packus works per 128-bit lane (packing X with itself gives
             * [lanes 0-7, lanes 0-7 | lanes 8-15, lanes 8-15]); the 0xD8
             * qword permute selects [0, 2, 1, 3] -> low 128 bits hold
             * lanes 0-7 then 8-15 = the 16 filtered bytes in order */
            __m256i b = _mm256_permute4x64_epi64(
                _mm256_packus_epi16(X[k], X[k]), 0xD8);
            _mm_storeu_si128((__m128i *)(p + (size_t)(k - 7) * stride),
                             _mm256_castsi256_si128(b));
        }
    } else {
        /* transposed-back store. Each modified column packs to
         * [rows 0-7 | rows 8-15] in its two 128-bit halves; feeding
         * the columns through lf_tp8 again yields row pairs, which
         * store as 1-3 contiguous writes per row (vs 16 single-byte
         * stores per column before). Writes stay inside the scalar
         * path's [modmin-7, modmax-7] column reach: NP = 4 stores a
         * dword, NP = 6 a dword+word, NP = 13 a qword+dword+byte. */
        const int NP = modmax - modmin + 1;
        __m128i cv_lo[16], cv_hi[16];
        for (int j = 0; j < NP; j++) {
            __m256i b = _mm256_packus_epi16(X[modmin + j], X[modmin + j]);
            cv_lo[j] = _mm256_castsi256_si128(b);        /* rows 0-7 */
            cv_hi[j] = _mm256_extracti128_si256(b, 1);   /* rows 8-15 */
        }
        /* pad to 8 per group with column 0 (bytes past NP are never
         * stored) */
        for (int j = NP; j < 8; j++) { cv_lo[j] = cv_lo[0]; cv_hi[j] = cv_hi[0]; }
        __m128i ra[4], ha[4];
        lf_tp8(cv_lo[0], cv_lo[1], cv_lo[2], cv_lo[3],
               cv_lo[4], cv_lo[5], cv_lo[6], cv_lo[7], ra);
        lf_tp8(cv_hi[0], cv_hi[1], cv_hi[2], cv_hi[3],
               cv_hi[4], cv_hi[5], cv_hi[6], cv_hi[7], ha);
        __m128i rb[4], hb[4];
        if (NP > 8) {
            __m128i bl[8], bh[8];
            for (int j = 0; j < 8; j++) {
                bl[j] = (8 + j < NP) ? cv_lo[8 + j] : cv_lo[0];
                bh[j] = (8 + j < NP) ? cv_hi[8 + j] : cv_hi[0];
            }
            lf_tp8(bl[0], bl[1], bl[2], bl[3], bl[4], bl[5], bl[6], bl[7], rb);
            lf_tp8(bh[0], bh[1], bh[2], bh[3], bh[4], bh[5], bh[6], bh[7], hb);
        }
        uint8_t *base = p + (modmin - 7);
        for (int m = 0; m < 4; m++) {
            /* ra[m] = [row 2m | row 2m+1] (cols 0-7); *_b = cols 8-12 */
            __m128i rA0 = ra[m];
            __m128i rA1 = _mm_unpackhi_epi64(ra[m], ra[m]);
            __m128i rB0 = ha[m];
            __m128i rB1 = _mm_unpackhi_epi64(ha[m], ha[m]);
            __m128i r2A0 = NP > 8 ? rb[m] : rA0;
            __m128i r2A1 = NP > 8 ? _mm_unpackhi_epi64(rb[m], rb[m]) : rA1;
            __m128i r2B0 = NP > 8 ? hb[m] : rB0;
            __m128i r2B1 = NP > 8 ? _mm_unpackhi_epi64(hb[m], hb[m]) : rB1;
            lf_store_row(base + (size_t)(2 * m) * stride, rA0, r2A0, NP);
            lf_store_row(base + (size_t)(2 * m + 1) * stride, rA1, r2A1, NP);
            lf_store_row(base + (size_t)(2 * m + 8) * stride, rB0, r2B0, NP);
            lf_store_row(base + (size_t)(2 * m + 9) * stride, rB1, r2B1, NP);
        }
    }
}

/* GAP-RUN kernel -- n (4..32, mult of 4) edges of ONE
 * walk line (pass 0: one column bucket, rows ascending; pass 1: one
 * row bucket, cols ascending), same fs, positions NOT necessarily
 * rowStep/colStep-adjacent. Chunks of 4 with PER-GROUP base pointers.
 *
 * Bit-exactness proof: the 16 kernel lanes are INDEPENDENT scanlines
 * (pass 0: one 4-pixel-row group per edge, filter runs along the
 * columns of that row; pass 1: one 4-column group per edge, filter
 * runs along the rows of that column) -- lanes never exchange data,
 * so the packing geometry (which edge sits in which lane group) is
 * output-neutral. Per-lane params: lf_pk4_words maps pk[j] to lanes
 * 4j..4j+3 = chunk group j -- identical to the quad. Each group's
 * loads/stores stay inside its OWN edge's pixel window (the exact
 * window the single-edge kernel would touch: the quad's width
 * taxonomy per entry, per (r,c)) -- never wider. Entries are
 * consumed in list order, same as the single/pair/quad ladder, and
 * the edges of one bucket are mutually row/col-disjoint (stacked
 * pass-0 edges own disjoint 4-row bands; pass-1 lanes own disjoint
 * 4-column bands), so application order within the bucket is
 * output-neutral (the same independence the quad/group kernels
 * already rely on). Walker gate: same fs (L chain), same bucket,
 * ascending positions, all entries in [lo,hi) (band-safe). */
__attribute__((target("avx2")))
static void filter_samples_gapped_avx2(const uint8_t *base, int stride,
                                       int dx, int dy, int plane0,
                                       int subX, int subY,
                                       const av1_lfent_t *e, int n) {
    const int filterSize = e->fs;
    int kmin, kmax;
    if (filterSize == 4) { kmin = 5; kmax = 8; }
    else if (filterSize >= 16) { kmin = 0; kmax = 13; }
    else if (plane0) { kmin = 3; kmax = 10; }
    else { kmin = 4; kmax = 9; }
    const int modmax = (filterSize >= 16) ? 12 : (filterSize >= 8 ? 9 : 8);
    const int modmin = (filterSize >= 16) ? 0 : (filterSize >= 8 ? 4 : 5);
    int g = 0;
    /* (dy == 1 arm removed: the pass-1 walkers never dispatch gapped
     * runs -- their single kernel is already dword-contiguous and a
     * 4-group column gather measured regressive; see the luma pass-1
     * walker note. Callers pass dy == 0 only.) */
    /* pass 0: 16 loads = 4 rows x 4 groups, same widths as the
     * quad's r[i] loads, at per-group row bases. Transpose, X
     * build, kernel and pack identical to the quad's; only the
     * r[i]/store addressing is per-group. */
    while (g < n) {
        const av1_lfent_t *ee = e + g;
        const uint8_t *pb[4];
        for (int j = 0; j < 4; j++)
            pb[j] = base +
                (((size_t)ee[j].r * AV1_MI_SIZE) >> subY) * stride +
                (((size_t)ee[j].c * AV1_MI_SIZE) >> subX);
        const int N = kmax - kmin + 1;
        __m128i r[16];
        for (int i = 0; i < 16; i++) {
            const uint8_t *q =
                pb[i >> 2] + (size_t)(i & 3) * stride + (kmin - 7);
            if (N >= 14) {
                r[i] = _mm_loadu_si128((const __m128i *)q);
            } else if (N >= 6) {
                r[i] = _mm_loadl_epi64((const __m128i *)q);
            } else {
                uint32_t u;
                memcpy(&u, q, 4);
                r[i] = _mm_cvtsi32_si128((int)u);
            }
        }
        __m256i X[14];
        /* libc cut: fixed-trip zero (idiom-opaque) -- the
         * runtime-trip tail-zero loops were loop-idiom-lowered to
         * libc memset (4K census: top libc call site family).
         * Transpose inserts overwrite [kmin..kmax]; final values
         * identical -- bit-exact by construction. */
        for (int k = 0; k < 14; k++) X[k] = _mm256_setzero_si256();
        __m128i pa[4], qa[4];
        lf_tp8(r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7], pa);
        lf_tp8(r[8], r[9], r[10], r[11], r[12], r[13], r[14], r[15], qa);
        __m128i pb2[4], qb2[4];
        if (N > 8) {
            __m128i s[8];
            for (int i = 0; i < 8; i++)
                s[i] = _mm_srli_si128(r[i], 8);
            lf_tp8(s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7], pb2);
            for (int i = 0; i < 8; i++)
                s[i] = _mm_srli_si128(r[i + 8], 8);
            lf_tp8(s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7], qb2);
        }
        for (int j = 0; j < N; j++) {
            const int grp = j >> 3, j8 = j & 7;
            const __m128i *plo = grp ? pb2 : pa;
            const __m128i *phi = grp ? qb2 : qa;
            __m128i clo = (j8 & 1)
                ? _mm_unpackhi_epi64(plo[j8 >> 1], plo[j8 >> 1])
                : plo[j8 >> 1];
            __m128i chi = (j8 & 1)
                ? _mm_unpackhi_epi64(phi[j8 >> 1], phi[j8 >> 1])
                : phi[j8 >> 1];
            X[kmin + j] = _mm256_inserti128_si256(
                _mm256_castsi128_si256(_mm_cvtepu8_epi16(clo)),
                _mm_cvtepu8_epi16(chi), 1);
        }
        const uint64_t pk4 = (uint64_t)ee[0].pk |
            ((uint64_t)ee[1].pk << 16) |
            ((uint64_t)ee[2].pk << 32) |
            ((uint64_t)ee[3].pk << 48);
        const __m256i W = lf_pk4_words(pk4);
        lf_kernel8(X, plane0, filterSize,
            _mm256_and_si256(_mm256_srli_epi16(W, 10),
                             _mm256_set1_epi16(63)),
            _mm256_and_si256(_mm256_srli_epi16(W, 2),
                             _mm256_set1_epi16(255)),
            _mm256_and_si256(W, _mm256_set1_epi16(3)));
        const int NP = modmax - modmin + 1;
        __m128i cv_lo[16], cv_hi[16];
        for (int j = 0; j < NP; j++) {
            __m256i b = _mm256_packus_epi16(X[modmin + j], X[modmin + j]);
            cv_lo[j] = _mm256_castsi256_si128(b);        /* rows 0-7 */
            cv_hi[j] = _mm256_extracti128_si256(b, 1);   /* rows 8-15 */
        }
        for (int j = NP; j < 8; j++) { cv_lo[j] = cv_lo[0]; cv_hi[j] = cv_hi[0]; }
        __m128i ra[4], ha[4];
        lf_tp8(cv_lo[0], cv_lo[1], cv_lo[2], cv_lo[3],
               cv_lo[4], cv_lo[5], cv_lo[6], cv_lo[7], ra);
        lf_tp8(cv_hi[0], cv_hi[1], cv_hi[2], cv_hi[3],
               cv_hi[4], cv_hi[5], cv_hi[6], cv_hi[7], ha);
        __m128i rb[4], hb[4];
        if (NP > 8) {
            __m128i bl[8], bh[8];
            for (int j = 0; j < 8; j++) {
                bl[j] = (8 + j < NP) ? cv_lo[8 + j] : cv_lo[0];
                bh[j] = (8 + j < NP) ? cv_hi[8 + j] : cv_hi[0];
            }
            lf_tp8(bl[0], bl[1], bl[2], bl[3], bl[4], bl[5], bl[6], bl[7], rb);
            lf_tp8(bh[0], bh[1], bh[2], bh[3], bh[4], bh[5], bh[6], bh[7], hb);
        }
        /* per-group stores: group G owns rows 4G..4G+3. ra/rb hold
         * rows 0-7 (groups 0-1), ha/hb rows 8-15 (groups 2-3); pair m
         * = [row 2m | row 2m+1]. Rows 4G..4G+3 = A[2G'] / A[2G'+1]
         * with A = ra (G<2) / ha (G>=2), G' = G&1. */
        for (int G = 0; G < 4; G++) {
            const __m128i *A = (G < 2) ? ra : ha;
            const __m128i *B = (G < 2) ? rb : hb;
            const int m0 = 2 * (G & 1);
            uint8_t *qb = (uint8_t *)pb[G] + (modmin - 7);
            __m128i rA0 = A[m0], rA1 = _mm_unpackhi_epi64(A[m0], A[m0]);
            __m128i rA2 = A[m0 + 1],
                    rA3 = _mm_unpackhi_epi64(A[m0 + 1], A[m0 + 1]);
            __m128i rB0 = NP > 8 ? B[m0] : rA0;
            __m128i rB1 = NP > 8
                ? _mm_unpackhi_epi64(B[m0], B[m0]) : rA1;
            __m128i rB2 = NP > 8 ? B[m0 + 1] : rA2;
            __m128i rB3 = NP > 8
                ? _mm_unpackhi_epi64(B[m0 + 1], B[m0 + 1]) : rA3;
            lf_store_row(qb, rA0, rB0, NP);                    /* 4G+0 */
            lf_store_row(qb + stride, rA1, rB1, NP);           /* 4G+1 */
            lf_store_row(qb + (size_t)2 * stride, rA2, rB2, NP); /* 4G+2 */
            lf_store_row(qb + (size_t)3 * stride, rA3, rB3, NP); /* 4G+3 */
        }
        g += 4;
    }
}

#endif /* x86 */

/* SSE2 deblock path availability (8-bit only, BRAN_NO_SSE2LF twin).
 * Cached; read-only after first call (benign init race across the
 * deblock workers -- all writers store the same value). */
static int lf_sse2_ok(av1dec_t *d) {
    static _Thread_local int no = -1;   /* cleanup: TLS, no init race */
    if (no < 0) no = getenv("BRAN_NO_SSE2LF") ? 1 : 0;
    return d->seq.bit_depth == 8 && !no;
}
#endif /* x86 */

/* Edge loop filter (7.14.2).
 *
 * The decision half (geometry + strength derivation, everything up to
 * the "lvl > 0" test) is factored into lf_edge_info() so the scalar
 * per-edge path and the AVX2 batched pass-1 walker share ONE code path
 * for it -- bit-exactness by construction. */
typedef struct {
    int fs, lim, blim, thr;   /* filterSize + post-LUT thresholds */
    int lvl;                  /* pre-LUT level ( LFPACK packs it) */
} lf_params_t;

/* drill: the real decision machinery, timed via the shim below */
static int lf_edge_info_inner(av1dec_t *d, int plane, int pass, int row,
                              int col, lf_params_t *po, int txSzKnown) {
    av1_mi_grid_t *g = &d->mi;
    av1_frame_t *fr = &d->fr;
    av1_seq_t *s = &d->seq;
    int subX = plane ? s->subsampling_x : 0;
    int subY = plane ? s->subsampling_y : 0;
    int dx = pass == 0 ? 1 : 0;
    int dy = pass == 0 ? 0 : 1;
    int x = col * AV1_MI_SIZE;
    int y = row * AV1_MI_SIZE;
    row |= subY;
    col |= subX;
    int onScreen = 1;
    if (x >= fr->frame_width || y >= fr->frame_height) onScreen = 0;
    else if (pass == 0 && x == 0) onScreen = 0;
    else if (pass == 1 && y == 0) onScreen = 0;
    if (!onScreen) return 0;

    int xP = x >> subX;
    int yP = y >> subY;
    int prevRow = row - (dy << subY);
    int prevCol = col - (dx << subX);
    size_t idx = (size_t)row * g->mi_stride + col;
    /* one packed cell replaces the misizes/skips/refframes
     * triple (three cold streams -> one); decode_block wrote it with
     * exactly the values those arrays hold for this cell. */
    uint16_t dec = g->lfdec[idx];
    int MiSize = dec & 31;
    int txSz;
    if (txSzKnown >= 0) {
        /* sweep path: the LFPACK sweeps only call here at
         * positions their tx-jump enumeration already proved are
         * transform edges -- the same xP%TxW / yP%TxH test on the
         * same lftxsizes byte they loaded for the jump math -- so
         * the reload + re-derivation below is pure redundancy. */
        txSz = txSzKnown;
    } else {
        txSz = g->lftxsizes[plane][(size_t)(row >> subY) * g->mi_stride +
                                   (col >> subX)];
        int isTxEdge;
        if (pass == 0)
            isTxEdge = (xP & g_lf_txmask_w[txSz]) == 0;
        else
            isTxEdge = (yP & g_lf_txmask_h[txSz]) == 0;
        /* Performance: bail out before the (expensive) strength
         * derivation whenever this position holds no transform edge.
         * Reordering only skips work -- the filtered output is
         * identical. */
        if (!isTxEdge) return 0;
    }
    int prevTxSz = g->lftxsizes[plane][(size_t)(prevRow >> subY) *
                                       g->mi_stride + (prevCol >> subX)];
    int skip = (dec >> 5) & 1;
    int ref = (dec >> 6) & 7;
    int isIntra = ref <= AV1_INTRA_FRAME;

    /* mask form of the block-edge test (see lf_build_luts);
     * planeSize folds into the MiSize-indexed mask LUT. */
    int isBlockEdge;
    if (pass == 0)
        isBlockEdge = (xP & g_lf_bmask_w[MiSize][subX][subY]) == 0;
    else
        isBlockEdge = (yP & g_lf_bmask_h[MiSize][subX][subY]) == 0;
    int applyFilter;
    if (!skip || isIntra || isBlockEdge) applyFilter = 1;
    else applyFilter = 0;
    if (!applyFilter) return 0;

    /* filter size (7.14.3) */
    int baseSize = pass == 0
        ? (av1_tx_width[prevTxSz] < av1_tx_width[txSz]
               ? av1_tx_width[prevTxSz] : av1_tx_width[txSz])
        : (av1_tx_height[prevTxSz] < av1_tx_height[txSz]
               ? av1_tx_height[prevTxSz] : av1_tx_height[txSz]);
    int filterSize = plane == 0 ? (baseSize < 16 ? baseSize : 16)
                                : (baseSize < 8 ? baseSize : 8);

    int lvl, limit, blimit, thresh;
    /* the ref this position's isIntra came from is exactly the
     * ref the level derivation reads -- pass it down instead of
     * letting lf_level_sel load it a second time. */
    lf_strength_i(d, row, col, plane, pass, &lvl, &limit, &blimit,
                  &thresh, ref);
    /* lvl==0 fallback: take the level from the block across the
 * edge. In CONST mode ( tier 0) the level is frame-constant,
     * so the fallback is provably the same value -- skip the second
     * strength call entirely. */
    if (lvl == 0 && d->lfpack.lvl_mode != 0) {
#ifdef BRAN_LF_CENSUS
        cl_fb++;
#endif
        lf_strength_i(d, prevRow, prevCol, plane, pass, &lvl, &limit,
                      &blimit, &thresh, -1);
    }
#ifdef AV1_PRED_DUMP
    {
        static int lfd_on = -1, lfd_pl = -1, lfd_ps = -1;
        if (lfd_on < 0) {
            const char *e = getenv("AV1_DBG_LF");
            lfd_on = e ? 1 : 0;
            const char *e2 = getenv("AV1_DBG_LF_PL");
            lfd_pl = e2 ? atoi(e2) : 0;
            const char *e3 = getenv("AV1_DBG_LF_PASS");
            lfd_ps = e3 ? atoi(e3) : 0;
        }
        if (lfd_on && d->frame_counter == atoi(getenv("AV1_DBG_LF")) &&
            plane == lfd_pl && pass == lfd_ps) {
            int loY = atoi(getenv("AV1_DBG_LF_Y0") ?: "0");
            int hiY = atoi(getenv("AV1_DBG_LF_Y1") ?: "9999");
            int loX = atoi(getenv("AV1_DBG_LF_X0") ?: "0");
            int hiX = atoi(getenv("AV1_DBG_LF_X1") ?: "9999");
            if (y >= loY && y < hiY && x >= loX && x < hiX)
                fprintf(stderr,
                        "LFEDGE pl%d x=%d y=%d lvl=%d lim=%d blim=%d thr=%d "
                        "fs=%d txSz=%d prevTx=%d skip=%d intra=%d\n",
                        plane, x, y, lvl, limit, blimit, thresh, filterSize,
                        txSz, prevTxSz, skip, isIntra);
        }
    }
#endif
    if (lvl <= 0) return 0;
    po->fs = filterSize;
    po->lvl = lvl;
    po->lim = limit;
    po->blim = blimit;
    po->thr = thresh;
    return 1;
}

/* drill: timing shim around the decision machinery (multi-return
 * body, so wrap instead of instrumenting returns). */
static int lf_edge_info(av1dec_t *d, int plane, int pass, int row, int col,
                        lf_params_t *po) {
    AV1_PROF_ENTER(AV1_PROF_LFINFO);
    int r = lf_edge_info_inner(d, plane, pass, row, col, po, -1);
    AV1_PROF_LEAVE();
#ifdef AV1_LFDUMP
    if (r) fprintf(stderr, "E %d %d %d %d %d %d\n", plane, pass, row, col,
                   po->fs, po->lvl);
#endif
    return r;
}

/* LFPACK-sweep entry. Identical decision, but the caller's
 * enumeration guarantees isTxEdge and supplies the lftxsizes byte it
 * already loaded (see lf_edge_info_inner's txSzKnown note). Timed in
 * the same LFINFO bucket so the drill-down stays comparable. */
static int lf_edge_info_sweep(av1dec_t *d, int plane, int pass, int row,
                              int col, lf_params_t *po, int txSz) {
    AV1_PROF_ENTER(AV1_PROF_LFINFO);
#ifdef BRAN_LF_CENSUS
    cl_cand[plane][pass]++;
#endif
    int r = lf_edge_info_inner(d, plane, pass, row, col, po, txSz);
#ifdef BRAN_LF_CENSUS
    if (r) cl_surv[plane][pass]++;
#endif
    AV1_PROF_LEAVE();
    return r;
}

/* Dispatch: apply the filter to one edge whose decision (lf_edge_info)
 * already ran. This is the tail half of the old loop_filter_edge. */
volatile long g_lfd_cnt[3];
static void lf_edge_dispatch_inner(av1dec_t *d, int plane, int pass,
                                    int row, int col, const lf_params_t *pi) {
    __sync_fetch_and_add(&g_lfd_cnt[plane], 1);
    int filterSize = pi->fs, limit = pi->lim, blimit = pi->blim,
        thresh = pi->thr;
    int dx = pass == 0 ? 1 : 0;
    int dy = pass == 0 ? 0 : 1;
    int x = col * AV1_MI_SIZE;
    int y = row * AV1_MI_SIZE;
    int subX = plane ? d->seq.subsampling_x : 0;
    int subY = plane ? d->seq.subsampling_y : 0;
    /* DFD v6: the per-plane fold shift -- the luma plane folds to
     * fit geometry (the folded deblock: same edges, same decisions,
     * the taps run on the fit grid); the chroma plane is native. */
    int psh = lf_psh(d, plane);
    int xP = x >> (subX + psh);
    int yP = y >> (subY + psh);
#if defined(__x86_64__) || defined(__i386__)
    if (lf_sse2_ok(d)) {
        /* one vector call filters all 4 lines (bit-exact; see the
         * kernel block above) */
        int stride;
        uint8_t *p = lf_plane(d, plane, xP, yP, &stride);
#ifdef BRAN_LF_CENSUS
        cl_ksingle++;
#endif
        filter_samples4_sse2(p, stride, dx, dy, plane == 0, filterSize,
                             limit, blimit, thresh);
        return;
    }
#endif
    for (int i = 0; i < AV1_MI_SIZE; i++) {
        int fx = xP + dy * i;
        int fy = yP + dx * i;
        filter_samples(d, plane, fx, fy, limit, blimit, thresh, dx, dy,
                       filterSize);
    }
}

#if defined(__x86_64__) || defined(__i386__)
/* Pair dispatch: two independent edges, same plane + same filterSize
 * (checked by the walker), ONE kernel call. The two edges' 4-line
 * groups are laid out consecutively -- pass 1: B = same row, next
 * walk column (its 4 lines sit at plane x + 4..+7); pass 0: B = next
 * walk row (its 4 lines sit at plane rows +4..+7). Both edges'
 * decisions already ran; their pixel footprints are disjoint, so the
 * joint call is bit-exact (each lane group sees exactly the samples
 * and params the single-edge call would see). */
static void lf_edge_dispatch(av1dec_t *d, int plane, int pass, int row,
                             int col, const lf_params_t *pi) {
    AV1_PROF_ENTER(AV1_PROF_LFKERN);
#ifdef AV1_LFDUMP
    fprintf(stderr, "D %d %d %d %d %d %d %d %d %d\n", plane, pass, row, col,
            pi->fs, pi->lvl, pi->lim, pi->blim, pi->thr);
#endif
    lf_edge_dispatch_inner(d, plane, pass, row, col, pi);
    AV1_PROF_LEAVE();
}

static void lf_edge_dispatch_pair(av1dec_t *d, int plane, int pass,
                                   int rowA, int colA,
                                   const av1_lfent_t *e, int step) {
    AV1_PROF_ENTER(AV1_PROF_LFKERN);
#ifdef AV1_LFDUMP
    for (int q = 0; q < 2; q++) {
        int rw = pass == 0 ? rowA + q * step : rowA;
        int cl = pass == 0 ? colA : colA + q * step;
        fprintf(stderr, "D %d %d %d %d %d %d %d %d %d\n", plane, pass,
                rw, cl, e[q].fs, e[q].lvl,
                (int)((e[q].pk >> 10) & 63), (int)((e[q].pk >> 2) & 255),
                (int)(e[q].pk & 3));
    }
#endif
    int dx = pass == 0 ? 1 : 0;
    int dy = pass == 0 ? 0 : 1;
    int subX = plane ? d->seq.subsampling_x : 0;
    int subY = plane ? d->seq.subsampling_y : 0;
    int stride;
    /* DFD v6: per-plane fold shift on the pixel mapping (luma folds,
     * chroma native). */
    int pshp = lf_psh(d, plane);
    uint8_t *p = lf_plane(d, plane,
                          (colA * AV1_MI_SIZE) >> (subX + pshp),
                          (rowA * AV1_MI_SIZE) >> (subY + pshp), &stride);
#ifdef BRAN_LF_CENSUS
    cl_kpair++;
#endif
    filter_samples_pair_sse2(p, stride, dx, dy, plane == 0, e);
    AV1_PROF_LEAVE();
}


/* Quad dispatch: four independent edges, same plane + filterSize,
 * ONE kernel call; lanes 0-3/4-7/8-11/12-15 see exactly the samples
 * and params the single-edge calls would see (same proof as the pair
 * twin, four groups). */
static void lf_edge_dispatch_quad(av1dec_t *d, int plane, int pass,
                                   int rowA, int colA,
                                   const av1_lfent_t *e, int step) {
    AV1_PROF_ENTER(AV1_PROF_LFKERN);
#ifdef AV1_LFDUMP
    for (int q = 0; q < 4; q++) {
        int rw = pass == 0 ? rowA + q * step : rowA;
        int cl = pass == 0 ? colA : colA + q * step;
        fprintf(stderr, "D %d %d %d %d %d %d %d %d %d\n", plane, pass,
                rw, cl, e[q].fs, e[q].lvl,
                (int)((e[q].pk >> 10) & 63), (int)((e[q].pk >> 2) & 255),
                (int)(e[q].pk & 3));
    }
#endif
    int dx = pass == 0 ? 1 : 0;
    int dy = pass == 0 ? 0 : 1;
    int subX = plane ? d->seq.subsampling_x : 0;
    int subY = plane ? d->seq.subsampling_y : 0;
    int stride;
    /* DFD v6: per-plane fold shift on the pixel mapping. */
    int pshq = lf_psh(d, plane);
    uint8_t *p = lf_plane(d, plane,
                          (colA * AV1_MI_SIZE) >> (subX + pshq),
                          (rowA * AV1_MI_SIZE) >> (subY + pshq), &stride);
#ifdef BRAN_LF_CENSUS
    cl_kquad++;
#endif
    filter_samples_quad_avx2(p, stride, dx, dy, plane == 0, e);
    AV1_PROF_LEAVE();
}

/* legacy param-style wrappers: the classic (non-LFPACK)
 * walkers keep their lf_params_t flow; the wrappers stage local
 * lfents and forward to the lfent dispatchers. The pack expression
 * is lf_pack_params verbatim and the 6/8/2-bit layout is lossless
 * (see lfent), so the forwarded values are identical. step derives
 * from the passed B coordinate -- every classic caller passes
 * B = A + step in the varying axis (verified at all 12 sites). */
static void lf_edge_dispatch_pair_p(av1dec_t *d, int plane, int pass,
                                     int rowA, int colA,
                                     const lf_params_t *pa,
                                     int rowB, int colB,
                                     const lf_params_t *pb) {
    av1_lfent_t ep[2] = {
        {(uint16_t)rowA, (uint16_t)colA, (uint8_t)pa->fs,
         (uint8_t)pa->lvl,
         (uint16_t)((pa->lim << 10) | (pa->blim << 2) | pa->thr)},
        {(uint16_t)rowB, (uint16_t)colB, (uint8_t)pb->fs,
         (uint8_t)pb->lvl,
         (uint16_t)((pb->lim << 10) | (pb->blim << 2) | pb->thr)},
    };
    int step = pass == 0 ? rowB - rowA : colB - colA;
    lf_edge_dispatch_pair(d, plane, pass, rowA, colA, ep, step);
}

static void lf_edge_dispatch_quad_p(av1dec_t *d, int plane, int pass,
                                     int rowA, int colA,
                                     const lf_params_t *pa,
                                     int rowB, int colB,
                                     const lf_params_t *pb,
                                     int rowC, int colC,
                                     const lf_params_t *pc,
                                     int rowD, int colD,
                                     const lf_params_t *pd) {
    av1_lfent_t eq[4] = {
        {(uint16_t)rowA, (uint16_t)colA, (uint8_t)pa->fs,
         (uint8_t)pa->lvl,
         (uint16_t)((pa->lim << 10) | (pa->blim << 2) | pa->thr)},
        {(uint16_t)rowB, (uint16_t)colB, (uint8_t)pb->fs,
         (uint8_t)pb->lvl,
         (uint16_t)((pb->lim << 10) | (pb->blim << 2) | pb->thr)},
        {(uint16_t)rowC, (uint16_t)colC, (uint8_t)pc->fs,
         (uint8_t)pc->lvl,
         (uint16_t)((pc->lim << 10) | (pc->blim << 2) | pc->thr)},
        {(uint16_t)rowD, (uint16_t)colD, (uint8_t)pd->fs,
         (uint8_t)pd->lvl,
         (uint16_t)((pd->lim << 10) | (pd->blim << 2) | pd->thr)},
    };
    int step = pass == 0 ? rowB - rowA : colB - colA;
    lf_edge_dispatch_quad(d, plane, pass, rowA, colA, eq, step);
}

#endif

static void loop_filter_edge(av1dec_t *d, int plane, int pass, int row,
                             int col) {
    lf_params_t pi;
    if (!lf_edge_info(d, plane, pass, row, col, &pi)) return;
    lf_edge_dispatch(d, plane, pass, row, col, &pi);
}

/* ------------------------------------------------------------------ */
/* CDEF (7.15)                                                         */
/* ------------------------------------------------------------------ */
/* the CDEF scratch triple lives on the decoder (d->cdef_b with
 * view pointers d->cdef_p[], set by cdef_scratch_setup). The legacy
 * non-buf3 path (BRAN_NO_BUFPOOL twin, ONE decoder at a time) keeps
 * its process-global block below -- per-decoder pointers with global
 * caps would break on decoder recreation (fresh NULL pointers under
 * a stale cap), so that path keeps the exact shape. */
static uint8_t *g_cdef_leg[3];
static size_t g_cdef_cap_y, g_cdef_cap_c;

static int cdef_constrain(int diff, int threshold, int damping) {
    if (!threshold) return 0;
    int dampingAdj = damping - av1_floor_log2i((uint32_t)threshold);
    if (dampingAdj < 0) dampingAdj = 0;
    int sign = diff < 0 ? -1 : 1;
    int a = diff < 0 ? -diff : diff;
    return sign * av1_clip(threshold - (a >> dampingAdj), 0, a);
}

/* Shared 12-tap parameter view (spec 7.15.3): k = 0..1,
 * sign = -1/+1, one primary + two secondary taps each; tap order fixed:
 * for each k, for each sign: primary, sec(dir-2), sec(dir+2).
 *
 * decomposition: the 12 taps split into two independent
 * parts. dy/dx are pure functions of DIR ALONE (the cdef_directions
 * table entries signed by tap position) -- they live in the static
 * cdef_dy_tbl/cdef_dx_tbl rows, one per dir. w/thr/dAdj are pure
 * functions of the STRENGTH tuple (priStr, secStr, damping,
 * coeffShift) -- dir-blind, so ONE cached entry serves all 8 dirs of
 * the same strengths. cdef_taps_t is a VIEW: four pointers into the
 * two parts, assembled per call (5 TLS stores).
 *
 * Why not cache whole (strengths+dir) entries: each cdef_block call
 * fetches taps TWICE with different strength tuples (luma damping vs
 * chroma damping-1), and on textured content the var-scaled priStr
 * drifts per 8x8 block -- a dir-keyed cache thrashes on every block.
 * The decomposition makes dir changes FREE (static table) and
 * strength misses a 36-int rebuild. Four direct-mapped TLS slots hold
 * the live [luma, chroma, drift neighborhood] working set; the
 * luma/chroma alternation that thrashed the single-entry memo
 * fits in two slots. Same builder arithmetic, same values (the 
 * xcheck diffs this getter against the verbatim per-call builder). */
typedef struct {
    const int8_t *dy, *dx;      /* -> cdef_dy_tbl[dir] / cdef_dx_tbl[dir] */
    const int *w, *thr, *dAdj; /* -> the strength cache slot */
} cdef_taps_t;

/* Tap order t = 0..11: k = t/6, half = (t%6)/3 (0 = sign -1), kind =
 * t%3 (0 = primary, 1 = secondary (dir-2)&7, 2 = secondary (dir+2)&7);
 * dy/dx = sign * cdef_directions[dd][k]. Generated from the same
 * cdef_directions table + tap-order identity, byte-verified by the
 * xcheck against the verbatim builder for all 8 dirs. */
static const int8_t cdef_dy_tbl[8][12] = {
    {   1,  -1,   0,  -1,   1,   0,   2,  -2,   0,  -2,   2,   0 },
    {   0,  -1,   0,   0,   1,   0,   1,  -2,  -1,  -1,   2,   1 },
    {   0,   1,  -1,   0,  -1,   1,   0,   2,  -2,   0,  -2,   2 },
    {   0,   0,  -1,   0,   0,   1,  -1,   1,  -2,   1,  -1,   2 },
    {  -1,   0,  -1,   1,   0,   1,  -2,   0,  -2,   2,   0,   2 },
    {  -1,   0,  -1,   1,   0,   1,  -2,  -1,  -2,   2,   1,   2 },
    {  -1,  -1,   1,   1,   1,  -1,  -2,  -2,   2,   2,   2,  -2 },
    {  -1,  -1,   0,   1,   1,   0,  -2,  -2,   1,   2,   2,  -1 }
};
static const int8_t cdef_dx_tbl[8][12] = {
    {  -1,   0,  -1,   1,   0,   1,  -2,   0,  -2,   2,   0,   2 },
    {  -1,   0,  -1,   1,   0,   1,  -2,   1,  -2,   2,  -1,   2 },
    {  -1,  -1,  -1,   1,   1,   1,  -2,  -2,  -2,   2,   2,   2 },
    {  -1,  -1,   0,   1,   1,   0,  -2,  -2,  -1,   2,   2,   1 },
    {  -1,  -1,   0,   1,   1,   0,  -2,  -2,   0,   2,   2,   0 },
    {   0,  -1,   0,   0,   1,   0,  -1,  -2,   1,   1,   2,  -1 },
    {   0,  -1,  -1,   0,   1,   1,   0,  -2,  -2,   0,   2,   2 },
    {   0,   0,  -1,   0,   0,   1,   1,  -1,  -2,  -1,   1,   2 }
};

/* _Thread_local strength cache: row-band CDEF workers call this
 * concurrently with different strength tuples. Per-thread slots make
 * every call race-free; the cache only skips recomputation, never
 * changes results. Key packs (pri 8b | sec 8b | damp 8b | shift 3b):
 * the fields are u8-ranged (spec-bounded: pri <= 60 after the
 * var scaling, sec <= 16, damping <= 8, shift <= 2), so no field can
 * collide into another's bits. */
typedef struct { int w[12], thr[12], dAdj[12]; } cdef_str_t;
/* 32-entry strength memo (was 4). 's two-block
 * walk varies priStr per block (the var scaling), so the 4-slot
 * direct-mapped cache thrashed on real content; 32 slots hold the
 * per-frame tuple set.  Memo-only: a miss recomputes the same values,
 * so the filter output is unchanged. */
static _Thread_local cdef_str_t g_cdef_str[32];
static _Thread_local unsigned g_cdef_str_key[32];
static _Thread_local int g_cdef_str_ok[32];
static _Thread_local cdef_taps_t g_cdef_view;

static const cdef_taps_t *cdef_get_taps(int priStr, int secStr,
                                        int damping, int dir,
                                        int coeffShift) {
    unsigned key = (unsigned)priStr | ((unsigned)secStr << 8) |
                   ((unsigned)damping << 16) |
                   ((unsigned)coeffShift << 24);
    unsigned i = (key ^ (key >> 13)) & 31;
    if (!g_cdef_str_ok[i] || g_cdef_str_key[i] != key) {
        cdef_str_t *S = &g_cdef_str[i];
        int tapIdx = (priStr >> coeffShift) & 1;
        int pd = priStr ? (damping - av1_floor_log2i((uint32_t)priStr)) : 0;
        if (pd < 0) pd = 0;
        int sd = secStr ? (damping - av1_floor_log2i((uint32_t)secStr)) : 0;
        if (sd < 0) sd = 0;
        for (int k = 0; k < 2; k++) {
            int pw = cdef_pri_taps[tapIdx][k], sw = cdef_sec_taps[tapIdx][k];
            for (int half = 0; half < 2; half++) {
                int t = k * 6 + half * 3;
                S->w[t] = pw;   S->thr[t] = priStr;  S->dAdj[t] = pd;
                S->w[t + 1] = sw; S->thr[t + 1] = secStr; S->dAdj[t + 1] = sd;
                S->w[t + 2] = sw; S->thr[t + 2] = secStr; S->dAdj[t + 2] = sd;
            }
        }
        g_cdef_str_key[i] = key;
        g_cdef_str_ok[i] = 1;
    }
    dir &= 7;   /* every caller passes 0..7; the mask keeps the static
                 * table index in-bounds by construction */
    g_cdef_view.dy = cdef_dy_tbl[dir];
    g_cdef_view.dx = cdef_dx_tbl[dir];
    g_cdef_view.w = g_cdef_str[i].w;
    g_cdef_view.thr = g_cdef_str[i].thr;
    g_cdef_view.dAdj = g_cdef_str[i].dAdj;
    return &g_cdef_view;
}

/* CDEF direction (7.15.2) */
static void cdef_direction(av1dec_t *d, int r, int c, int *dir_out,
                           int *var_out) {
    uint8_t *y = d->cur[0];
    int stride = d->y_stride;
    /* DFD v6 (folded luma CDEF): the census window anchors at the
     * block's FIT origin and stays 8x8 in fit pixels (= a 16x16
     * native area -- the documented wider-window approximation,
     * which preserves the direction statistics; the window is
     * clamped inside the fit plane so edge blocks never read
     * past-the-frame rows). */
    int x0 = c << AV1_MI_SIZE_LOG2;
    int y0 = r << AV1_MI_SIZE_LOG2;
    if (d->fit_sh && d->dfd_v6 && !d->dfd_v3) {
        x0 >>= 1; y0 >>= 1;
        if (x0 > d->w - 8) x0 = d->w - 8;
        if (y0 > d->h - 8) y0 = d->h - 8;
    }
    int bitd8 = d->seq.bit_depth - 8;
    int partial[8][15];
    int cost[8];
    for (int i = 0; i < 8; i++) {
        cost[i] = 0;
        for (int j = 0; j < 15; j++) partial[i][j] = 0;
    }
    int bestCost = 0, yDir = 0;
    for (int i = 0; i < 8; i++) {
        for (int j = 0; j < 8; j++) {
            int x = (y[(size_t)(y0 + i) * stride + x0 + j] >> bitd8) - 128;
            partial[0][i + j] += x;
            partial[1][i + j / 2] += x;
            partial[2][i] += x;
            partial[3][3 + i - j / 2] += x;
            partial[4][7 + i - j] += x;
            partial[5][3 - i / 2 + j] += x;
            partial[6][j] += x;
            partial[7][i / 2 + j] += x;
        }
    }
    for (int i = 0; i < 8; i++) {
        cost[2] += partial[2][i] * partial[2][i];
        cost[6] += partial[6][i] * partial[6][i];
    }
    cost[2] *= cdef_div_table[8];
    cost[6] *= cdef_div_table[8];
    for (int i = 0; i < 7; i++) {
        cost[0] += (partial[0][i] * partial[0][i] +
                    partial[0][14 - i] * partial[0][14 - i]) *
                   cdef_div_table[i + 1];
        cost[4] += (partial[4][i] * partial[4][i] +
                    partial[4][14 - i] * partial[4][14 - i]) *
                   cdef_div_table[i + 1];
    }
    cost[0] += partial[0][7] * partial[0][7] * cdef_div_table[8];
    cost[4] += partial[4][7] * partial[4][7] * cdef_div_table[8];
    for (int i = 1; i < 8; i += 2) {
        for (int j = 0; j < 5; j++)
            cost[i] += partial[i][3 + j] * partial[i][3 + j];
        cost[i] *= cdef_div_table[8];
        for (int j = 0; j < 3; j++)
            cost[i] += (partial[i][j] * partial[i][j] +
                        partial[i][10 - j] * partial[i][10 - j]) *
                       cdef_div_table[2 * j + 2];
    }
    for (int i = 0; i < 8; i++) {
        if (cost[i] > bestCost) {
            bestCost = cost[i];
            yDir = i;
        }
    }
    *dir_out = yDir;
    *var_out = (bestCost - cost[(yDir + 4) & 7]) >> 10;
}

/* AVX2 twin of cdef_direction (7.15.2): identical integer arithmetic,
 * reassociated across lanes. Per row i the 8 samples enter the eight
 * partial accumulators as:
 *   d0: xv                  added at [i .. i+7]
 *   d1: pairs(xv) (4 lanes) added at [i .. i+3]
 *   d2: hsum(xv)            added at [i]
 *   d3: rev4(pairs(xv))     added at [i .. i+3]
 *   d4: rev8(xv)            added at [i .. i+7]
 *   d5: xv                  added at [3-(i>>1) .. +7]
 *   d6: xv                  added at [0 .. 7]
 *   d7: xv                  added at [i>>1 .. +7]
 * Each partial entry sums <= 8 samples of [-128,127] -> |v| <= 1016,
 * so int16 lanes hold every partial exactly ( proof). The cost
 * phase below then computes, in plain int, the same products/sums as
 * the scalar twin from identical partial values -- bit-exact.
 * Rides the BRAN_NO_AVX2CDEF toggle (same cdef_have_avx2() gate). */
#if defined(__x86_64__) || defined(_M_X64)
/* word-shift helper -- shift v LEFT by w words (0..7)
 * inside one xmm. When the caller's fixed-trip row loop unrolls (the
 * #pragma there makes both gcc and clang do it) every call folds to
 * a single pslldq; a compiler that keeps it dynamic still gets the
 * correct value through the fall-through chain. */
static inline __m128i cdef_shw_x(__m128i v, int w) {
    __m128i r = v;
    switch (w) {
    case 7: r = _mm_slli_si128(r, 2);
            /* fall through */
    case 6: r = _mm_slli_si128(r, 2);
            /* fall through */
    case 5: r = _mm_slli_si128(r, 2);
            /* fall through */
    case 4: r = _mm_slli_si128(r, 2);
            /* fall through */
    case 3: r = _mm_slli_si128(r, 2);
            /* fall through */
    case 2: r = _mm_slli_si128(r, 2);
            /* fall through */
    case 1: r = _mm_slli_si128(r, 2);
    default: break;
    }
    return r;
}
#define CDEF_SHW(v_, w_) ((w_) == 0 ? (v_) : cdef_shw_x(v_, w_))

/* word-shift helper -- shift v RIGHT by w words
 * (1..8) inside one xmm; w >= 8 yields zero (every word shifted
 * out). Same unroll-folding property as cdef_shw_x. This is the
 * "rotated block" half of the high-word repair: the scalar twin's
 * partial rows span 15 words (rows 0/4) and 11 words (odd rows),
 * but one 128-bit accumulator can only hold words 0..7 -- the 
 * register formulation simply TRUNCATED the rows there and relied
 * on a stack memset that had been dropped. The upper halves are
 * accumulated separately from the SAME row vectors, shifted right
 * so the words that fell off the left edge land in their true
 * positions. */
static inline __m128i cdef_shr_x(__m128i v, int w) {
    __m128i r = v;
    switch (w) {
    case 7: r = _mm_srli_si128(r, 2);
            /* fall through */
    case 6: r = _mm_srli_si128(r, 2);
            /* fall through */
    case 5: r = _mm_srli_si128(r, 2);
            /* fall through */
    case 4: r = _mm_srli_si128(r, 2);
            /* fall through */
    case 3: r = _mm_srli_si128(r, 2);
            /* fall through */
    case 2: r = _mm_srli_si128(r, 2);
            /* fall through */
    case 1: r = _mm_srli_si128(r, 2);
    default: break;
    }
    return (w >= 8) ? _mm_setzero_si128() : r;
}
#define CDEF_SHR(v_, w_) ((w_) == 0 ? (v_) : cdef_shr_x(v_, w_))

/* 8-lane int32 horizontal add (GCC 14 ships no
 * _mm256_reduce_add_epi32). Wrapping adds, any order is exact. */
/* four-direction horizontal-sum tree. Each input
 * is one direction's 8 weighted madd values; three vphadd + one
 * 128-bit-half fold put the four sums in lanes 0..3 (lanes 4..7
 * duplicate them).  Wrapping adds -> any order is exact. */
__attribute__((target("avx2"), always_inline))
static inline __m256i cdef_hsum4(__m256i a, __m256i b, __m256i c,
                                 __m256i d) {
    __m256i A = _mm256_hadd_epi32(a, b);
    __m256i B = _mm256_hadd_epi32(c, d);
    __m256i C = _mm256_hadd_epi32(A, B);
    __m256i D = _mm256_permute2x128_si256(C, C, 0x01);
    return _mm256_add_epi32(C, D);
}

__attribute__((target("avx2")))
static void cdef_direction_avx2(av1dec_t *d, int r, int c, int *dir_out,
                                int *var_out) {
    uint8_t *y = d->cur[0];
    int stride = d->y_stride;
    /* DFD v6: the fit-plane census anchor + the in-plane window
     * clamp (as the scalar twin). */
    int x0 = c << AV1_MI_SIZE_LOG2;
    int y0 = r << AV1_MI_SIZE_LOG2;
    if (d->fit_sh && d->dfd_v6 && !d->dfd_v3) {
        x0 >>= 1; y0 >>= 1;
        if (x0 > d->w - 8) x0 = d->w - 8;
        if (y0 > d->h - 8) y0 = d->h - 8;
    }
    int bitd8 = d->seq.bit_depth - 8;
    /* the partial sums live in 8 REGISTER-RESIDENT xmm
     * accumulators -- the old body round-tripped every row through
     * partial[8][16] memory (7 loadu/add/storeu RMW pairs + 2 masked
 * 4-lane RMWs per row = 14+ memory ops x 8 rows). The avx512
     * twin already proved the register formulation; this is the same
     * mapping restated for one 128-bit lane (every shift stays inside
     * the xmm, so no vpermd is needed).
     *
     * BIT-EXACTNESS: the accumulator word maps are the scalar's
     * exactly -- per row i, with xv = centered row (words 0..7),
     * p4 = its pair sums (words 0..3), rp4/r8 = shufb-reversed:
     *   acc0 += xv << i words        (partial[0][i+j])
     *   acc1 += p4 << i words        (partial[1][i+q], q=0..3)
     *   acc2[i] += hsum(xv)          (scalar row total, kept scalar)
     *   acc3 += rp4 << i words       (partial[3][i+q], q=0..3)
     *   acc4 += r8 << i words        (partial[4][i+j])
     *   acc5 += xv << (3-(i>>1))     (partial[5][3-(i>>1)+j])
     *   acc6 += xv                   (partial[6][j])
     *   acc7 += xv << (i>>1)         (partial[7][(i>>1)+j])
     * p4/rp4 are AND-masked to words 0..3 first (hadd(xv,xv) fills
     * words 4..7 with duplicates the scalar never adds -- the old
     * body's m4 masks; here the zeroed high words just add 0). All
     * adds are paddw on the same int16 values -> identical wrapping
     * and saturation behaviour.
     *
 * / - the two real bugs this body carried
 * since, found by valgrind on the AVX2-only path (the exact
     * kernel set an i3-1215U dispatches; every fast box here runs
     * the AVX512 twin and never executed this code):
     *
 * the scalar's partial rows span 15 words (rows 0/4:
     * partial[x][i+j], j=0..7 -> words 0..14) and 11 words (odd
     * rows), and the cost loops READ the high words (partial[0]
     * [14-i], partial[odd][10-j]). The 128-bit accumulators above
 * only ever produced words 0..7; the claim "words never
     * written hold 0 exactly like the old memset" was FALSE -- the
     * memset was dropped with the RMW body, so words 8..14 read
     * raw stack garbage: nondeterministic filter directions whenever
     * the stack residue's sign/magnitude crossed a cost margin.
     * Fix: a second set of U accumulators (u0/u1/u3/u4/u5/u7), fed
     * from the SAME buffered row vectors right-shifted so the words
     * that fell off each 128-bit left shift land in their true
     * positions (partial[0][8+p] = sum_i xv_i[8+p-i]: row i's
     * contribution is xv_i shifted RIGHT by 8-i words; the odd
     * rows' pair/reversed shifts follow the same algebra). Both
     * accumulator sets add in the same i-ascending order as the
     * scalar -> identical int16 wrapping -> bit-exact rows 0..14.
     *
 * rp4 was computed with the FULL 8-word reversal mask
     * (vrev), which places the 4 pair values in words 4..7 instead
     * of 0..3 -- every d3 contribution sat +4 words off the scalar
 * since (deterministically wrong direction on d3-favoring
     * blocks; the AVX512 twin always had the correct dedicated
     * mrev4). Fix: rev4 -- words 0..3 reversed, words 4..7 zeroed,
     * the mrev4 semantics. */
    static const uint8_t rev8[16] = { 14, 15, 12, 13, 10, 11, 8, 9,
                                       6, 7, 4, 5, 2, 3, 0, 1 };
    const __m128i vrev = _mm_loadu_si128((const __m128i *)rev8);
    /* the 4-word reversal (mrev4 semantics: words 0..3
     * reversed, words 4..7 zeroed) -- NOT the 8-word vrev. The
     * zero-fill entries must select the ALREADY-ZEROED high bytes
     * (8..15, cleared by mask4), never byte 0. */
    static const uint8_t rev4[16] = { 6, 7, 4, 5, 2, 3, 0, 1,
                                       8, 9, 10, 11, 12, 13, 14, 15 };
    const __m128i vrev4 = _mm_loadu_si128((const __m128i *)rev4);
    const __m128i c128 = _mm_set1_epi16(128);
    static const int16_t m4w[8] = { -1, -1, -1, -1, 0, 0, 0, 0 };
    const __m128i mask4 = _mm_loadu_si128((const __m128i *)m4w);

    __m128i a0 = _mm_setzero_si128(), a1 = _mm_setzero_si128();
    __m128i a3 = _mm_setzero_si128(), a4 = _mm_setzero_si128();
    __m128i a5 = _mm_setzero_si128(), a6 = _mm_setzero_si128();
    __m128i a7 = _mm_setzero_si128();
    /* the high-word (8..14) accumulators, words 8+p at
     * position p; u0/u4 span 7 live words, the odd-row uppers 3. */
    __m128i u0 = _mm_setzero_si128(), u1 = _mm_setzero_si128();
    __m128i u3 = _mm_setzero_si128(), u4 = _mm_setzero_si128();
    __m128i u5 = _mm_setzero_si128(), u7 = _mm_setzero_si128();
    int16_t rowtot[8];
#pragma GCC unroll 8
    for (int i = 0; i < 8; i++) {
        const uint8_t *row = y + (size_t)(y0 + i) * stride + x0;
        __m128i xv = _mm_cvtepu8_epi16(
            _mm_loadl_epi64((const __m128i *)row));
        if (bitd8) xv = _mm_srli_epi16(xv, bitd8);
        xv = _mm_sub_epi16(xv, c128);

        /* pairs: {x0+x1, x2+x3, x4+x5, x6+x7} in words 0..3 */
        __m128i p4 = _mm_and_si128(_mm_hadd_epi16(xv, xv), mask4);
        __m128i rp4 = _mm_shuffle_epi8(p4, vrev4);   
        __m128i r8 = _mm_shuffle_epi8(xv, vrev);

        a0 = _mm_add_epi16(a0, CDEF_SHW(xv, i));
        a1 = _mm_add_epi16(a1, CDEF_SHW(p4, i));
        a4 = _mm_add_epi16(a4, CDEF_SHW(r8, i));
        a5 = _mm_add_epi16(a5, CDEF_SHW(xv, 3 - (i >> 1)));
        a6 = _mm_add_epi16(a6, xv);
        a7 = _mm_add_epi16(a7, CDEF_SHW(xv, i >> 1));
        a3 = _mm_add_epi16(a3, CDEF_SHW(rp4, i));

        /* the same rows, rotated the other way -- the words
         * the 128-bit left shifts dropped (positions 8..14 of the
         * scalar's 15-word rows / 8..10 of the odd rows). Shift
         * algebra per row i (verified against the scalar maps):
         *   partial[0][8+p] <- xv_i[8+p-i]    => shr(xv, 8-i)
         *   partial[1][8+p] <- p4_i[8+p-i]    => shr(p4, 8-i)
         *   partial[3][8+p] <- p4_i[i-5-p]    => shr(rp4, 8-i)
         *   partial[4][8+p] <- xv_i[i-1-p]    => shr(r8, 8-i)
         *   partial[5][8+p] <- xv_i[5+p+i/2]  => shr(xv, 5+(i>>1))
         *   partial[7][8+p] <- xv_i[8+p-i/2]  => shr(xv, 8-(i>>1))
         * (shifts >= 8 words contribute zero, matching the scalar's
         * empty contribution windows). Same i-ascending paddw order
         * as the scalar loops -> identical int16 wrapping. */
        u0 = _mm_add_epi16(u0, CDEF_SHR(xv, 8 - i));
        u1 = _mm_add_epi16(u1, CDEF_SHR(p4, 8 - i));
        u3 = _mm_add_epi16(u3, CDEF_SHR(rp4, 8 - i));
        u4 = _mm_add_epi16(u4, CDEF_SHR(r8, 8 - i));
        u5 = _mm_add_epi16(u5, CDEF_SHR(xv, 5 + (i >> 1)));
        u7 = _mm_add_epi16(u7, CDEF_SHR(xv, 8 - (i >> 1)));

        /* d2: horizontal sum into partial[2][i] (kept scalar -- the
         * old body's hadd chain, values identical) */
        __m128i h = _mm_hadd_epi16(_mm_hadd_epi16(xv, xv), xv);
        rowtot[i] = (int16_t)(_mm_extract_epi16(h, 0) +
                              _mm_extract_epi16(h, 1));
    }
#undef CDEF_SHW
#undef CDEF_SHR

    int16_t partial[8][16] __attribute__((aligned(16)));
    int cost[8];
    static int cdef_cost_scalar = -1;
    if (cdef_cost_scalar < 0)
        cdef_cost_scalar = (getenv("BRAN_NO_CDEFCOST") != NULL);
    if (cdef_cost_scalar) {
    _mm_storeu_si128((__m128i *)&partial[0][0], a0);
    _mm_storeu_si128((__m128i *)&partial[1][0], a1);
    _mm_storeu_si128((__m128i *)&partial[3][0], a3);
    _mm_storeu_si128((__m128i *)&partial[4][0], a4);
    _mm_storeu_si128((__m128i *)&partial[5][0], a5);
    _mm_storeu_si128((__m128i *)&partial[6][0], a6);
    _mm_storeu_si128((__m128i *)&partial[7][0], a7);
    /* the high words (8..14 live, 15 zero by construction --
     * srli leaves zeros above the live words). Rows 0/4 span 15
     * words; odd rows read up to word 10 in the cost loops. */
    _mm_storeu_si128((__m128i *)&partial[0][8], u0);
    _mm_storeu_si128((__m128i *)&partial[1][8], u1);
    _mm_storeu_si128((__m128i *)&partial[3][8], u3);
    _mm_storeu_si128((__m128i *)&partial[4][8], u4);
    _mm_storeu_si128((__m128i *)&partial[5][8], u5);
    _mm_storeu_si128((__m128i *)&partial[7][8], u7);
    for (int i = 0; i < 8; i++) {
        partial[2][i] = rowtot[i];
        for (int j = 8; j < 16; j++) partial[2][j] = 0;
    }

    for (int i = 0; i < 8; i++) cost[i] = 0;
    for (int i = 0; i < 8; i++) {
        cost[2] += partial[2][i] * partial[2][i];
        cost[6] += partial[6][i] * partial[6][i];
    }
    cost[2] *= cdef_div_table[8];
    cost[6] *= cdef_div_table[8];
    for (int i = 0; i < 7; i++) {
        cost[0] += (partial[0][i] * partial[0][i] +
                    partial[0][14 - i] * partial[0][14 - i]) *
                   cdef_div_table[i + 1];
        cost[4] += (partial[4][i] * partial[4][i] +
                    partial[4][14 - i] * partial[4][14 - i]) *
                   cdef_div_table[i + 1];
    }
    cost[0] += partial[0][7] * partial[0][7] * cdef_div_table[8];
    cost[4] += partial[4][7] * partial[4][7] * cdef_div_table[8];
    for (int i = 1; i < 8; i += 2) {
        for (int j = 0; j < 5; j++)
            cost[i] += partial[i][3 + j] * partial[i][3 + j];
        cost[i] *= cdef_div_table[8];
        for (int j = 0; j < 3; j++)
            cost[i] += (partial[i][j] * partial[i][j] +
                        partial[i][10 - j] * partial[i][10 - j]) *
                       cdef_div_table[2 * j + 2];
    }
    } else {
        /* the AVX2 twin of the register-resident
         * cost phase. The div-table weights are symmetric around the
         * middle of each partial row (w0[k] == w0[14-k]; the odd rows
         * pair word k with word 10-k), so a few byte shuffles put
         * every EQUAL-WEIGHT pair adjacent in one 16-word ymm; one
         * vpmaddwd squares-and-sums the pair in int32 and one 8-lane
         * reduce finishes the direction. Per direction that is
         * 4-6 shuffles/blends + 1 madd + 1 mullo + 1 reduce, versus
         * the old scalar loops over a 512-byte partial[] round trip.
         * Weight vectors are the scalar's div-table products per pair
         * (bit-exactness: wrapping int32 arithmetic, order-free --
 * see the AVX-512 note). */
        static const uint8_t cdef_rev8[16] = {
            14, 15, 12, 13, 10, 11, 8, 9, 6, 7, 4, 5, 2, 3, 0, 1
        };
        static const uint8_t cdef_rot1[16] = {
            2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 0, 1
        };
        static const uint8_t cdef_loA[16] = {
            0, 1, 0, 0, 2, 3, 0, 0, 4, 5, 0, 0, 6, 7, 8, 9
        };
        static const uint8_t cdef_loU[16] = {
            0, 0, 4, 5, 0, 0, 2, 3, 0, 0, 0, 1, 0, 0, 0, 0
        };
        static const uint8_t cdef_hiA[16] = {
            10, 11, 12, 13, 14, 15, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1
        };
        static const uint8_t cdef_hiU[16] = {
            0, 0, 0, 0, 0, 0, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15
        };
        const __m128i mrev = _mm_loadu_si128((const __m128i *)cdef_rev8);
        const __m128i mrot = _mm_loadu_si128((const __m128i *)cdef_rot1);
        const __m128i mloA = _mm_loadu_si128((const __m128i *)cdef_loA);
        const __m128i mloU = _mm_loadu_si128((const __m128i *)cdef_loU);
        const __m128i mhiA = _mm_loadu_si128((const __m128i *)cdef_hiA);
        const __m128i mhiU = _mm_loadu_si128((const __m128i *)cdef_hiU);
        const __m256i w8even =
            _mm256_setr_epi32(840, 420, 280, 210, 168, 140, 120, 105);
        const __m256i w8odd =
            _mm256_setr_epi32(420, 210, 140, 105, 105, 105, 0, 0);
#define CDEF256_VEC_EVEN(a_, u_)                                          \
        ({                                                                 \
            __m128i r_ = _mm_shuffle_epi8((u_), mrev);                     \
            r_ = _mm_shuffle_epi8(r_, mrot);                               \
            __m128i lo_ = _mm_unpacklo_epi16((a_), r_);                    \
            __m128i hi_ = _mm_unpackhi_epi16((a_), r_);                    \
            __m256i v_ = _mm256_set_m128i(hi_, lo_);                       \
            __m256i m_ = _mm256_madd_epi16(v_, v_);                        \
            _mm256_mullo_epi32(m_, w8even);                                \
        })
#define CDEF256_VEC_ODD(a_, u_)                                           \
        ({                                                                 \
            __m128i la_ = _mm_shuffle_epi8((a_), mloA);                    \
            __m128i lu_ = _mm_shuffle_epi8((u_), mloU);                    \
            __m128i lo_ = _mm_blend_epi16(la_, lu_, 0x2A);                 \
            __m128i ha_ = _mm_shuffle_epi8((a_), mhiA);                    \
            __m128i hu_ = _mm_shuffle_epi8((u_), mhiU);                    \
            __m128i hi_ = _mm_blend_epi16(ha_, hu_, 0xF8);                 \
            __m256i v_ = _mm256_set_m128i(hi_, lo_);                       \
            __m256i m_ = _mm256_madd_epi16(v_, v_);                        \
            _mm256_mullo_epi32(m_, w8odd);                                 \
        })
#define CDEF256_COST_105(x_)                                               \
        ({                                                                 \
            __m128i m4_ = _mm_madd_epi16((x_), (x_));                      \
            m4_ = _mm_mullo_epi32(m4_, _mm_set1_epi32(105));               \
            m4_ = _mm_add_epi32(m4_, _mm_srli_si128(m4_, 8));              \
            m4_ = _mm_add_epi32(m4_, _mm_srli_si128(m4_, 4));              \
            _mm_cvtsi128_si32(m4_);                                        \
        })
        /* the eight weighted madd vectors are summed
         * by TWO four-direction hadd trees instead of six separate
         * reduce chains (the old form was latency-bound at ~12
         * ns/block in the micro-benchmark; the tree is ~2 ns).  Same
         * wrapping sums, same 32-bit costs. */
        __m256i m0_ = CDEF256_VEC_EVEN(a0, u0);
        __m256i m1_ = CDEF256_VEC_ODD(a1, u1);
        __m256i m2_ = _mm256_castsi128_si256(_mm_mullo_epi32(
            _mm_madd_epi16(_mm_loadu_si128((const __m128i *)rowtot),
                           _mm_loadu_si128((const __m128i *)rowtot)),
            _mm_set1_epi32(105)));
        __m256i m3_ = CDEF256_VEC_ODD(a3, u3);
        __m256i m4_ = CDEF256_VEC_EVEN(a4, u4);
        __m256i m5_ = CDEF256_VEC_ODD(a5, u5);
        __m256i m6_ = _mm256_castsi128_si256(_mm_mullo_epi32(
            _mm_madd_epi16(a6, a6), _mm_set1_epi32(105)));
        __m256i m7_ = CDEF256_VEC_ODD(a7, u7);
        __m256i rA_ = cdef_hsum4(m0_, m1_, m2_, m3_);
        __m256i rB_ = cdef_hsum4(m4_, m5_, m6_, m7_);
        int32_t t_[4];
        _mm_storeu_si128((__m128i *)t_, _mm256_castsi256_si128(rA_));
        cost[0] = t_[0]; cost[1] = t_[1]; cost[2] = t_[2]; cost[3] = t_[3];
        _mm_storeu_si128((__m128i *)t_, _mm256_castsi256_si128(rB_));
        cost[4] = t_[0]; cost[5] = t_[1]; cost[6] = t_[2]; cost[7] = t_[3];
#undef CDEF256_VEC_EVEN
#undef CDEF256_VEC_ODD
#undef CDEF256_COST_105
    }
    int bestCost = 0, yDir = 0;
    for (int i = 0; i < 8; i++) {
        if (cost[i] > bestCost) {
            bestCost = cost[i];
            yDir = i;
        }
    }
    *dir_out = yDir;
    *var_out = (bestCost - cost[(yDir + 4) & 7]) >> 10;
}

/* AVX-512 twin -- the same partial sums in 8 register-resident
 * zmm accumulators (the pre- ymm twin RMW'd partial[] through
 * memory; both twins are register-resident now -- vpermd handles the
 * cross-lane word shifts at 512 bits). Per row i, with xv = the centered row
 * (8 words in lanes 0-7, words 8-31 zero), p4 = hadd(xv,xv) pair sums
 * (words 0-3, duplicates ANDed off), rp4 = reversed p4 words, r8 =
 * the reversed row (words 0-7), all shifted left by i (or i>>1, or
 * 3-(i>>1)) words exactly where the scalar adds x:
 *   partial[0][i+j]  <- shift(xv, i)          (word i+j, j=0..7)
 *   partial[1][i+q]  <- shift(p4, i)          (pair q)
 *   partial[2][i]    <- masked add of the row total
 *   partial[3][3+i-q]<- shift(rp4, i)         (reversed pair q)
 *   partial[4][i..i+7]<- shift(r8, i)         (reversed row)
 *   partial[5][3-i/2+j]<- shift(xv, 3-(i>>1))
 *   partial[6][j]    <- xv                    (plain accumulate)
 *   partial[7][i/2+j]<- shift(xv, i>>1)
 * vpermd cross-lane word shifts (vpslldq is per-128-lane, which
 * the in-tree xcheck caught); every accumulator's
 * words 15..31 stay zero (xv is zero-widened, p4/rp4 AND-masked), so
 * the shifted adds never pollute a lane the cost phase reads. The
 * extracted partial[8][0..14] equal the scalar sums word-for-word;
 * the cost/dir/var code below is the scalar twin's own, verbatim. */
static int cdef_have_avx512(void) {
    static int cached = -1;
    if (cached < 0) {
        cached = (__builtin_cpu_supports("avx512f") &&
                  __builtin_cpu_supports("avx512bw")) ? 1 : 0;
        if (cached && getenv && getenv("BRAN_NO_CDEF512")) cached = 0;
    }
    return cached;
}

__attribute__((target("avx2,avx512f,avx512bw,avx512vl")))
static void cdef_direction_avx512(av1dec_t *d, int r, int c, int *dir_out,
                                  int *var_out) {
    uint8_t *y = d->cur[0];
    int stride = d->y_stride;
    /* DFD v6: the fit-plane census anchor + the in-plane window
     * clamp (as the scalar twin). */
    int x0 = c << AV1_MI_SIZE_LOG2;
    int y0 = r << AV1_MI_SIZE_LOG2;
    if (d->fit_sh && d->dfd_v6 && !d->dfd_v3) {
        x0 >>= 1; y0 >>= 1;
        if (x0 > d->w - 8) x0 = d->w - 8;
        if (y0 > d->h - 8) y0 = d->h - 8;
    }
    int bitd8 = d->seq.bit_depth - 8;
    /* 15 used + slack so the full-width zmm stores stay in-bounds */
    __attribute__((aligned(64))) int16_t partial[8][32];
    const __m512i c128 = _mm512_set1_epi16(128);
    /* per-lane vpshufb masks (AVX-512 has no horizontal adds):
     *  pack: even words 0,2,4,6 of s1 -> words 0-3, rest zeroed
     *        (s1 word 2q = xv[2q]+xv[2q+1] = pair q)
     *  rev4: words 0-3 reversed, words 4-7 zeroed
     *  rw8 : words 0-7 reversed (the reversed row) */
    __attribute__((aligned(64)))
    static const unsigned char mpack[64] = {
        0, 1, 4, 5, 8, 9, 12, 13, 0x80, 0x80, 0x80, 0x80,
        0x80, 0x80, 0x80, 0x80,
        0, 1, 4, 5, 8, 9, 12, 13, 0x80, 0x80, 0x80, 0x80,
        0x80, 0x80, 0x80, 0x80,
        0, 1, 4, 5, 8, 9, 12, 13, 0x80, 0x80, 0x80, 0x80,
        0x80, 0x80, 0x80, 0x80,
        0, 1, 4, 5, 8, 9, 12, 13, 0x80, 0x80, 0x80, 0x80,
        0x80, 0x80, 0x80, 0x80
    };
    __attribute__((aligned(64)))
    static const unsigned char mrev4[64] = {
        6, 7, 4, 5, 2, 3, 0, 1, 0x80, 0x80, 0x80, 0x80,
        0x80, 0x80, 0x80, 0x80,
        6, 7, 4, 5, 2, 3, 0, 1, 0x80, 0x80, 0x80, 0x80,
        0x80, 0x80, 0x80, 0x80,
        6, 7, 4, 5, 2, 3, 0, 1, 0x80, 0x80, 0x80, 0x80,
        0x80, 0x80, 0x80, 0x80,
        6, 7, 4, 5, 2, 3, 0, 1, 0x80, 0x80, 0x80, 0x80,
        0x80, 0x80, 0x80, 0x80
    };
    __attribute__((aligned(64)))
    static const unsigned char rw8[64] = {
        14, 15, 12, 13, 10, 11, 8, 9, 6, 7, 4, 5, 2, 3, 0, 1,
        14, 15, 12, 13, 10, 11, 8, 9, 6, 7, 4, 5, 2, 3, 0, 1,
        14, 15, 12, 13, 10, 11, 8, 9, 6, 7, 4, 5, 2, 3, 0, 1,
        14, 15, 12, 13, 10, 11, 8, 9, 6, 7, 4, 5, 2, 3, 0, 1
    };
    const __m512i vpack = _mm512_load_si512((const __m512i *)mpack);
    const __m512i vrev4 = _mm512_load_si512((const __m512i *)mrev4);
    const __m512i vrw = _mm512_load_si512((const __m512i *)rw8);
    const __m512i ones = _mm512_set1_epi32(0x00010001);
    /* cross-lane word shifts: vpslldq is PER 128-bit LANE (the
     * in-tree xcheck caught the trap), so the k-word left shift is a
     * word-indexed vpermw -- dst word w <- src word w-k, words below
     * k <- src word 8 (the zero region of every shifted input: xv is
     * zero-widened past word 7, p4r/rp4 past word 3). k = 0..7 words
     * covers every row's destination offsets. */
    __attribute__((aligned(64)))
    static const unsigned short shidx[8][32] = {
        { 0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,28,29,30,31 },
        { 8,0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,28,29,30 },
        { 8,8,0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,28,29 },
        { 8,8,8,0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,28 },
        { 8,8,8,8,0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27 },
        { 8,8,8,8,8,0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26 },
        { 8,8,8,8,8,8,0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25 },
        { 8,8,8,8,8,8,8,0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24 }
    };

    __m512i p0 = _mm512_setzero_si512(), p1 = _mm512_setzero_si512();
    __m512i p2 = _mm512_setzero_si512(), p3 = _mm512_setzero_si512();
    __m512i p4 = _mm512_setzero_si512(), p5 = _mm512_setzero_si512();
    __m512i p6 = _mm512_setzero_si512(), p7 = _mm512_setzero_si512();
    /* The 8-row loop is a literal unroll (constant shift amounts:
     * partial[0/1/3/4] at word i, partial[5] at word 3-(i>>1),
     * partial[7] at word i>>1, partial[2] at word i -- see shidx). */
#define CDEF512_ROW(i_) do {                                              \
        const uint8_t *row_ = y + (size_t)(y0 + (i_)) * stride + x0;     \
        /* xv: the row's 8 pixels zero-widened to 32 words (words      */\
        /* 8-31 zero, so the shifts never smear a real value)          */\
        __m256i y8_ = _mm256_inserti128_si256(_mm256_setzero_si256(),    \
            _mm_loadl_epi64((const __m128i *)row_), 0);                  \
        __m512i xv_ = _mm512_cvtepu8_epi16(y8_);                          \
        if (bitd8) xv_ = _mm512_srli_epi16(xv_, bitd8);                   \
        /* center ONLY words 0-7: words 8-31 are the shift/zero region */\
        xv_ = _mm512_mask_sub_epi16(xv_, (__mmask32)0xFF, xv_, c128);     \
        /* pair sums: s1 word 2q = xv[2q]+xv[2q+1]; vpshufb compacts  */\
        /* the even words into words 0-3, everything else zeroed      */\
        __m512i s1_ = _mm512_add_epi16(xv_, _mm512_bsrli_epi128(xv_, 2));\
        __m512i p4r_ = _mm512_shuffle_epi8(s1_, vpack);                   \
        __m512i rp4_ = _mm512_shuffle_epi8(p4r_, vrev4);                  \
        __m512i r8_ = _mm512_shuffle_epi8(xv_, vrw);                      \
        p0 = _mm512_add_epi16(p0, _mm512_permutexvar_epi16( \
            _mm512_load_si512((const __m512i *)shidx[i_]), xv_)); \
        p1 = _mm512_add_epi16(p1, _mm512_permutexvar_epi16( \
            _mm512_load_si512((const __m512i *)shidx[i_]), p4r_)); \
        p3 = _mm512_add_epi16(p3, _mm512_permutexvar_epi16( \
            _mm512_load_si512((const __m512i *)shidx[i_]), rp4_)); \
        p4 = _mm512_add_epi16(p4, _mm512_permutexvar_epi16( \
            _mm512_load_si512((const __m512i *)shidx[i_]), r8_)); \
        p5 = _mm512_add_epi16(p5, _mm512_permutexvar_epi16( \
            _mm512_load_si512( \
                (const __m512i *)shidx[3 - ((i_) >> 1)]), xv_)); \
        p6 = _mm512_add_epi16(p6, xv_); \
        p7 = _mm512_add_epi16(p7, _mm512_permutexvar_epi16( \
            _mm512_load_si512((const __m512i *)shidx[(i_) >> 1]), xv_)); \
        /* row total into word (i_): madd pairs the pair-sums into      */\
        /* dwords, one dword shift-add folds dword1 into dword0          */\
        __m512i t32_ = _mm512_add_epi32(                                  \
            _mm512_madd_epi16(p4r_, ones), _mm512_bsrli_epi128(            \
                _mm512_madd_epi16(p4r_, ones), 4));                        \
        __m512i tv_ = _mm512_set1_epi16(                                   \
            (short)_mm512_cvtsi512_si32(t32_));                           \
        p2 = _mm512_mask_add_epi16(p2, (__mmask32)(1u << (i_)), p2, tv_); \
    } while (0)
    CDEF512_ROW(0);
    CDEF512_ROW(1);
    CDEF512_ROW(2);
    CDEF512_ROW(3);
    CDEF512_ROW(4);
    CDEF512_ROW(5);
    CDEF512_ROW(6);
    CDEF512_ROW(7);
#undef CDEF512_ROW

    /* REGISTER-RESIDENT COST PHASE. The old body
     * stored all eight partial vectors to partial[8][32] (512 B per
     * 8x8 block) and walked the scalar cost loops over that memory
     * the single largest CDEF line item). The partials now stay in
     * the p0..p7 registers: each direction cost is a weighted sum of
     * squares of its 16 int16 words, computed as cvtepi16->epi32,
     * mullo square, mullo weight, one horizontal reduce_add.
     *
     * BIT-EXACTNESS: every partial is <= 8*|127| = 1016 in magnitude
     * (spec 7.15.2 partial sums of centered samples); the squares
     * and the weighted sums are int32 wrapping arithmetic, exactly
     * like the scalar loops. Wrapping addition/multiplication mod
     * 2^32 is associative/commutative and multiplication by a
     * constant distributes over it, so ANY summation order -- the
     * vector's lane-pair tree included -- yields the same 32-bit
     * cost as the scalar loop, even where an adversarial block
     * overflows (the reference wraps too). The weight vectors are
     * the scalar loop's own div-table products folded per word:
     *   w0[k]   = div[min(k,14-k)+1]        (k = 0..14)
     *   wodd[k] = 105            for k = 3..7   (the 5-term sum,
     *                                         scaled by div[8]=105
     *                                         AFTER the sum in the
     *                                         scalar twin)
     *           = div[2*min(k,10-k)+2] for k = 0..2 / 8..10
     *   w105[k] = 105            for k = 0..7
     * Words 15..31 are zero by construction (xv is zero-widened, the
     * pair sums are masked), so the extra lanes contribute 0 exactly
     * like the scalar's never-written cells.
     *
     * BRAN_NO_CDEFCOST=1 restores the partial[]-round-trip scalar
     * twin (the A/B gate). */
    int cost[8];
    static int cdef_cost_scalar = -1;
    if (cdef_cost_scalar < 0)
        cdef_cost_scalar = (getenv("BRAN_NO_CDEFCOST") != NULL);
    if (cdef_cost_scalar) {
        _mm512_storeu_si512((__m512i *)&partial[0][0], p0);
        _mm512_storeu_si512((__m512i *)&partial[1][0], p1);
        _mm512_storeu_si512((__m512i *)&partial[2][0], p2);
        _mm512_storeu_si512((__m512i *)&partial[3][0], p3);
        _mm512_storeu_si512((__m512i *)&partial[4][0], p4);
        _mm512_storeu_si512((__m512i *)&partial[5][0], p5);
        _mm512_storeu_si512((__m512i *)&partial[6][0], p6);
        _mm512_storeu_si512((__m512i *)&partial[7][0], p7);
        for (int i = 0; i < 8; i++) cost[i] = 0;
        for (int i = 0; i < 8; i++) {
            cost[2] += partial[2][i] * partial[2][i];
            cost[6] += partial[6][i] * partial[6][i];
        }
        cost[2] *= cdef_div_table[8];
        cost[6] *= cdef_div_table[8];
        for (int i = 0; i < 7; i++) {
            cost[0] += (partial[0][i] * partial[0][i] +
                        partial[0][14 - i] * partial[0][14 - i]) *
                       cdef_div_table[i + 1];
            cost[4] += (partial[4][i] * partial[4][i] +
                        partial[4][14 - i] * partial[4][14 - i]) *
                       cdef_div_table[i + 1];
        }
        cost[0] += partial[0][7] * partial[0][7] * cdef_div_table[8];
        cost[4] += partial[4][7] * partial[4][7] * cdef_div_table[8];
        for (int i = 1; i < 8; i += 2) {
            for (int j = 0; j < 5; j++)
                cost[i] += partial[i][3 + j] * partial[i][3 + j];
            cost[i] *= cdef_div_table[8];
            for (int j = 0; j < 3; j++)
                cost[i] += (partial[i][j] * partial[i][j] +
                            partial[i][10 - j] * partial[i][10 - j]) *
                           cdef_div_table[2 * j + 2];
        }
    } else {
        /* Weight-equal PAIRING: the div-table weights are symmetric
         * around the middle (w0[k] == w0[14-k]; the odd rows pair
         * 0..2 with 10..8), so one vpermw puts every equal-weight
         * pair adjacent and one vpmaddwd squares-and-sums the pair
         * in int32. One 8-lane reduce per direction replaces the
         * 16-lane tree (the pair sums already halved the lanes).
         * Order/weights (identical to the scalar products):
         *   even 0/4: (0,14) (1,13) (2,12) (3,11) (4,10) (5,9)
         *             (6,8) (7,15)  x {840,420,280,210,168,140,120,105}
         *   odd rows : (0,10) (1,9) (2,8) (3,4) (5,6) (7,11)
         *             (12,13)(14,15) x {420,210,140,105,105,105,0,0}
         *   d2/d6   : no permute, x 105
         * All pairs are disjoint and cover exactly the scalar's term
         * set; the zero words (11..15) fall into the zero-weight or
         * duplicate-zero pairs. Summation order is free (wrapping
 * mod 2^32, all terms non-negative -- see the note). */
        __attribute__((aligned(64)))
        static const int16_t cdef_perm_even[32] = {
            0, 14, 1, 13, 2, 12, 3, 11, 4, 10, 5, 9, 6, 8, 7, 15,
            8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8
        };
        __attribute__((aligned(64)))
        static const int16_t cdef_perm_odd[32] = {
            0, 10, 1, 9, 2, 8, 3, 4, 5, 6, 7, 11, 12, 13, 14, 15,
            8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8
        };
        const __m512i peven =
            _mm512_load_si512((const __m512i *)cdef_perm_even);
        const __m512i podd =
            _mm512_load_si512((const __m512i *)cdef_perm_odd);
        const __m256i w8even =
            _mm256_setr_epi32(840, 420, 280, 210, 168, 140, 120, 105);
        const __m256i w8odd =
            _mm256_setr_epi32(420, 210, 140, 105, 105, 105, 0, 0);
        const __m256i w8105 = _mm256_set1_epi32(105);
#define CDEF512_VEC(p_, perm_, w8_)                                       \
        ({                                                                 \
            __m256i v_ = _mm512_castsi512_si256(                          \
                _mm512_permutexvar_epi16((perm_), (p_)));                  \
            _mm256_mullo_epi32(_mm256_madd_epi16(v_, v_), (w8_));          \
        })
#define CDEF512_VEC105(p_)                                                \
        ({                                                                 \
            __m256i v_ = _mm512_castsi512_si256(p_);                       \
            _mm256_mullo_epi32(_mm256_madd_epi16(v_, v_), w8105);          \
        })
        /* the eight weighted madd vectors are summed
         * by TWO four-direction hadd trees instead of eight separate
         * reduce chains.  The old form paid ~12 ns/block in the cost
         * phase (micro-benchmark, same inputs); the tree is ~2 ns.
         * Same wrapping sums, same 32-bit costs. */
        __m256i m0_ = CDEF512_VEC(p0, peven, w8even);
        __m256i m1_ = CDEF512_VEC(p1, podd, w8odd);
        __m256i m2_ = CDEF512_VEC105(p2);
        __m256i m3_ = CDEF512_VEC(p3, podd, w8odd);
        __m256i m4_ = CDEF512_VEC(p4, peven, w8even);
        __m256i m5_ = CDEF512_VEC(p5, podd, w8odd);
        __m256i m6_ = CDEF512_VEC105(p6);
        __m256i m7_ = CDEF512_VEC(p7, podd, w8odd);
        __m256i rA_ = cdef_hsum4(m0_, m1_, m2_, m3_);
        __m256i rB_ = cdef_hsum4(m4_, m5_, m6_, m7_);
        int32_t t_[4];
        _mm_storeu_si128((__m128i *)t_, _mm256_castsi256_si128(rA_));
        cost[0] = t_[0]; cost[1] = t_[1]; cost[2] = t_[2]; cost[3] = t_[3];
        _mm_storeu_si128((__m128i *)t_, _mm256_castsi256_si128(rB_));
        cost[4] = t_[0]; cost[5] = t_[1]; cost[6] = t_[2]; cost[7] = t_[3];
#undef CDEF512_VEC
#undef CDEF512_VEC105
    }
    int bestCost = 0, yDir = 0;
    for (int i = 0; i < 8; i++) {
        if (cost[i] > bestCost) {
            bestCost = cost[i];
            yDir = i;
        }
    }
    *dir_out = yDir;
    *var_out = (bestCost - cost[(yDir + 4) & 7]) >> 10;
}

/* ------------------------------------------------------------------ */
/* two-block CDEF direction search */
/* ------------------------------------------------------------------ */
/* The 1-block twins above are shuffle-port bound: each row costs 12
 * word shifts (one per partial accumulator and half) and the 0:17-0:29
 * (1.15% in _mm_slli_si128 + 1.10% in _mm_srli_si128 alone; the AVX-512
 * share nothing but their row address, so two of them ride one register:
 * the row loop and the cost phase issue about half the instructions per
 * block and the shuffle-port traffic per block halves with them.
 *
 * A block's direction depends only on its own 8x8 samples (partials and
 * taps never cross blocks), so feeding PAIRS through these kernels and
 * everything else (copy-only neighbour, frame edge, no SIMD,
 * BRAN_NO_CDEFCOST=1) through the 1-block kernels leaves the output the
 * sequential result.  BRAN_NO_CDEFDIRX2=1 disables the pairing (A/B). */
static void cdef_pick8(const int cost[8], int *dir_out, int *var_out) {
    int bestCost = 0, yDir = 0;
    for (int i = 0; i < 8; i++) {
        if (cost[i] > bestCost) {
            bestCost = cost[i];
            yDir = i;
        }
    }
    *dir_out = yDir;
    *var_out = (bestCost - cost[(yDir + 4) & 7]) >> 10;
}

/* ---- AVX2 twin: block A in lane 0, block B (c+2) in lane 1 ---------- */
typedef struct { __m256i lo, hi; } cdef_pair256_t;

#ifdef CDEFX2_DEBUG
/* tools/cdefx2test.c hook: the last pair's partial vectors.
 * kind 2: [d][0..7] = a_d lane 0, [d][8..15] = a_d lane 1,
 *         [d][16..23] = u_d lane 0, [d][24..31] = u_d lane 1;
 * kind 512: [d][0..14] = block A, [d][16..30] = block B */
int16_t g_cdefx2_dbg[8][32];
int g_cdefx2_dbg_kind;
#endif

/* even rows: lo = pairs (p0,p14)(p1,p13)(p2,p12)(p3,p11),
 *            hi = pairs (p4,p10)(p5,p9)(p6,p8)(p7,p15)   */
__attribute__((target("avx2"), always_inline))
static inline cdef_pair256_t cdef_x2_even256(__m256i a, __m256i u, __m256i mrev,
                                              __m256i mrot, __m256i wlo,
                                              __m256i whi) {
    __m256i r = _mm256_shuffle_epi8(_mm256_shuffle_epi8(u, mrev), mrot);
    __m256i lo = _mm256_unpacklo_epi16(a, r);
    __m256i hi = _mm256_unpackhi_epi16(a, r);
    cdef_pair256_t o;
    o.lo = _mm256_mullo_epi32(_mm256_madd_epi16(lo, lo), wlo);
    o.hi = _mm256_mullo_epi32(_mm256_madd_epi16(hi, hi), whi);
    return o;
}

/* odd rows: lo = (p0,p10)(p1,p9)(p2,p8)(p3,p4), hi = (p5,p6)(p7,p11)
 *           (p12,p13)(p14,p15) -- same masks as CDEF256_VEC_ODD */
__attribute__((target("avx2"), always_inline))
static inline cdef_pair256_t cdef_x2_odd256(__m256i a, __m256i u, __m256i mloA,
                                             __m256i mloU, __m256i mhiA,
                                             __m256i mhiU, __m256i wlo,
                                             __m256i whi) {
    __m256i la = _mm256_shuffle_epi8(a, mloA);
    __m256i lu = _mm256_shuffle_epi8(u, mloU);
    __m256i ha = _mm256_shuffle_epi8(a, mhiA);
    __m256i hu = _mm256_shuffle_epi8(u, mhiU);
    __m256i lo = _mm256_blend_epi16(la, lu, 0x2A);
    __m256i hi = _mm256_blend_epi16(ha, hu, 0xF8);
    cdef_pair256_t o;
    o.lo = _mm256_mullo_epi32(_mm256_madd_epi16(lo, lo), wlo);
    o.hi = _mm256_mullo_epi32(_mm256_madd_epi16(hi, hi), whi);
    return o;
}

/* per lane: [sum a, sum b, sum c, sum d] over the lane's 4 dwords */
__attribute__((target("avx2"), always_inline))
static inline __m256i cdef_x2_hsum4(__m256i a, __m256i b, __m256i c, __m256i d) {
    __m256i A = _mm256_hadd_epi32(a, b);
    __m256i B = _mm256_hadd_epi32(c, d);
    return _mm256_hadd_epi32(A, B);
}

/* the AVX2 two-block kernel. Every accumulator is one ymm with
 * block A in lane 0 and block B in lane 1; a 16-byte load + cvtepu8
 * brings both rows in at once and every word shift (vpslldq/vpsrldq)
 * is lane-local, i.e. exactly the "shift by i words inside one block"
 * the partial rows need.  The 14 accumulators of the 1-block body do
 * not fit the ymm file next to the row temporaries, so the row loop
 * runs twice: pass 1 accumulates the even directions (a0/u0, a4/u4,
 * a6, a2 = 6 registers), pass 2 the odd ones (a1/u1, a3/u3, a5/u5,
 * a7/u7 = 8).  The rows are re-read from L1 and re-centred; each
 * direction still adds its rows in i order, every partial sums <= 8
 * samples of [-128,127] (int16 never wraps), so the partial words equal
 * the scalar's word for word and the / pairing tree -- restated
 * over both lanes, wrapping int32, order-free -- gives the same costs.
 * cdefx2test checks (dir, var) against the 1-block kernels. */
__attribute__((target("avx2")))
static void cdef_direction_avx2_x2(av1dec_t *d, int r, int c, int dir_out[2],
                                   int var_out[2]) {
    static int x2_cost_scalar = -1;
    if (x2_cost_scalar < 0)
        x2_cost_scalar = (getenv("BRAN_NO_CDEFCOST") != NULL);
    if (x2_cost_scalar) {   /* A/B gate: the 1-block kernels */
        cdef_direction_avx2(d, r, c, &dir_out[0], &var_out[0]);
        cdef_direction_avx2(d, r, c + 2, &dir_out[1], &var_out[1]);
        return;
    }
    uint8_t *y = d->cur[0];
    int stride = d->y_stride;
    int x0 = c << AV1_MI_SIZE_LOG2;
    int y0 = r << AV1_MI_SIZE_LOG2;
    int bitd8 = d->seq.bit_depth - 8;
    static const uint8_t rev8[32] = {
        14,15,12,13,10,11,8,9,6,7,4,5,2,3,0,1,
        14,15,12,13,10,11,8,9,6,7,4,5,2,3,0,1 };
    static const uint8_t rev4[32] = {
        6,7,4,5,2,3,0,1,8,9,10,11,12,13,14,15,
        6,7,4,5,2,3,0,1,8,9,10,11,12,13,14,15 };
    static const int16_t m4w[16] = { -1,-1,-1,-1,0,0,0,0,
                                     -1,-1,-1,-1,0,0,0,0 };
    /* row-total selector: word (i) of each lane <- h word 0, rest zero */
    static const uint8_t rtsel[8][32] = {
        {0,1,128,128,128,128,128,128,128,128,128,128,128,128,128,128,
         0,1,128,128,128,128,128,128,128,128,128,128,128,128,128,128},
        {128,128,0,1,128,128,128,128,128,128,128,128,128,128,128,128,
         128,128,0,1,128,128,128,128,128,128,128,128,128,128,128,128},
        {128,128,128,128,0,1,128,128,128,128,128,128,128,128,128,128,
         128,128,128,128,0,1,128,128,128,128,128,128,128,128,128,128},
        {128,128,128,128,128,128,0,1,128,128,128,128,128,128,128,128,
         128,128,128,128,128,128,0,1,128,128,128,128,128,128,128,128},
        {128,128,128,128,128,128,128,128,0,1,128,128,128,128,128,128,
         128,128,128,128,128,128,128,128,0,1,128,128,128,128,128,128},
        {128,128,128,128,128,128,128,128,128,128,0,1,128,128,128,128,
         128,128,128,128,128,128,128,128,128,128,0,1,128,128,128,128},
        {128,128,128,128,128,128,128,128,128,128,128,128,0,1,128,128,
         128,128,128,128,128,128,128,128,128,128,128,128,0,1,128,128},
        {128,128,128,128,128,128,128,128,128,128,128,128,128,128,0,1,
         128,128,128,128,128,128,128,128,128,128,128,128,128,128,0,1} };
    static const uint8_t mrev8[32] = {
        14,15,12,13,10,11,8,9,6,7,4,5,2,3,0,1,
        14,15,12,13,10,11,8,9,6,7,4,5,2,3,0,1 };
    static const uint8_t mrot1[32] = {
        2,3,4,5,6,7,8,9,10,11,12,13,14,15,0,1,
        2,3,4,5,6,7,8,9,10,11,12,13,14,15,0,1 };
    static const uint8_t mloA[32] = {
        0,1,0,0,2,3,0,0,4,5,0,0,6,7,8,9,
        0,1,0,0,2,3,0,0,4,5,0,0,6,7,8,9 };
    static const uint8_t mloU[32] = {
        0,0,4,5,0,0,2,3,0,0,0,1,0,0,0,0,
        0,0,4,5,0,0,2,3,0,0,0,1,0,0,0,0 };
    static const uint8_t mhiA[32] = {
        10,11,12,13,14,15,0,1,0,1,0,1,0,1,0,1,
        10,11,12,13,14,15,0,1,0,1,0,1,0,1,0,1 };
    static const uint8_t mhiU[32] = {
        0,0,0,0,0,0,6,7,8,9,10,11,12,13,14,15,
        0,0,0,0,0,0,6,7,8,9,10,11,12,13,14,15 };
    const __m256i c128 = _mm256_set1_epi16(128);
    const __m256i vrev = _mm256_loadu_si256((const __m256i *)rev8);
    const __m256i vrev4 = _mm256_loadu_si256((const __m256i *)rev4);
    const __m256i mask4 = _mm256_loadu_si256((const __m256i *)m4w);

    __m256i a0 = _mm256_setzero_si256(), u0 = _mm256_setzero_si256();
    __m256i a4 = _mm256_setzero_si256(), u4 = _mm256_setzero_si256();
    __m256i a6 = _mm256_setzero_si256(), a2 = _mm256_setzero_si256();
#define CDEF_X2_SHW(v_, w_) ((w_) == 0 ? (v_) : _mm256_slli_si256((v_), (w_) * 2))
#define CDEF_X2_SHR(v_, w_) \
    ((w_) >= 8 ? _mm256_setzero_si256() : _mm256_srli_si256((v_), (w_) * 2))
#define CDEF_X2_LOAD(i_, xv_)                                                 \
    do {                                                                       \
        const uint8_t *row_ = y + (size_t)(y0 + (i_)) * stride + x0;           \
        (xv_) = _mm256_cvtepu8_epi16(                                          \
            _mm_loadu_si128((const __m128i *)row_));                           \
        if (bitd8) (xv_) = _mm256_srli_epi16((xv_), bitd8);                    \
        (xv_) = _mm256_sub_epi16((xv_), c128);                                 \
    } while (0)
#define CDEF_X2_EVEN_ROW(i_) do {                                             \
        __m256i xv_, r8_, h_;                                                  \
        CDEF_X2_LOAD(i_, xv_);                                                 \
        r8_ = _mm256_shuffle_epi8(xv_, vrev);                                  \
        a0 = _mm256_add_epi16(a0, CDEF_X2_SHW(xv_, (i_)));                     \
        u0 = _mm256_add_epi16(u0, CDEF_X2_SHR(xv_, 8 - (i_)));                 \
        a4 = _mm256_add_epi16(a4, CDEF_X2_SHW(r8_, (i_)));                     \
        u4 = _mm256_add_epi16(u4, CDEF_X2_SHR(r8_, 8 - (i_)));                 \
        a6 = _mm256_add_epi16(a6, xv_);                                        \
        /* h words 0,1 of each lane = the lane's two half sums */             \
        h_ = _mm256_hadd_epi16(_mm256_hadd_epi16(xv_, xv_), xv_);              \
        h_ = _mm256_hadd_epi16(h_, h_);      /* word 0 = row total */         \
        a2 = _mm256_add_epi16(a2, _mm256_shuffle_epi8(                         \
            h_, _mm256_loadu_si256((const __m256i *)rtsel[i_])));              \
    } while (0)
#define CDEF_X2_ODD_ROW(i_) do {                                              \
        __m256i xv_, p4_, rp4_;                                                \
        CDEF_X2_LOAD(i_, xv_);                                                 \
        p4_ = _mm256_and_si256(_mm256_hadd_epi16(xv_, xv_), mask4);            \
        rp4_ = _mm256_shuffle_epi8(p4_, vrev4);                                \
        a1 = _mm256_add_epi16(a1, CDEF_X2_SHW(p4_, (i_)));                     \
        u1 = _mm256_add_epi16(u1, CDEF_X2_SHR(p4_, 8 - (i_)));                 \
        a3 = _mm256_add_epi16(a3, CDEF_X2_SHW(rp4_, (i_)));                    \
        u3 = _mm256_add_epi16(u3, CDEF_X2_SHR(rp4_, 8 - (i_)));                \
        a5 = _mm256_add_epi16(a5, CDEF_X2_SHW(xv_, 3 - ((i_) >> 1)));          \
        u5 = _mm256_add_epi16(u5, CDEF_X2_SHR(xv_, 5 + ((i_) >> 1)));          \
        a7 = _mm256_add_epi16(a7, CDEF_X2_SHW(xv_, (i_) >> 1));                \
        u7 = _mm256_add_epi16(u7, CDEF_X2_SHR(xv_, 8 - ((i_) >> 1)));          \
    } while (0)
    CDEF_X2_EVEN_ROW(0);
    CDEF_X2_EVEN_ROW(1);
    CDEF_X2_EVEN_ROW(2);
    CDEF_X2_EVEN_ROW(3);
    CDEF_X2_EVEN_ROW(4);
    CDEF_X2_EVEN_ROW(5);
    CDEF_X2_EVEN_ROW(6);
    CDEF_X2_EVEN_ROW(7);
    __m256i a1 = _mm256_setzero_si256(), u1 = _mm256_setzero_si256();
    __m256i a3 = _mm256_setzero_si256(), u3 = _mm256_setzero_si256();
    __m256i a5 = _mm256_setzero_si256(), u5 = _mm256_setzero_si256();
    __m256i a7 = _mm256_setzero_si256(), u7 = _mm256_setzero_si256();
    CDEF_X2_ODD_ROW(0);
    CDEF_X2_ODD_ROW(1);
    CDEF_X2_ODD_ROW(2);
    CDEF_X2_ODD_ROW(3);
    CDEF_X2_ODD_ROW(4);
    CDEF_X2_ODD_ROW(5);
    CDEF_X2_ODD_ROW(6);
    CDEF_X2_ODD_ROW(7);
#undef CDEF_X2_SHW
#undef CDEF_X2_SHR
#undef CDEF_X2_LOAD
#undef CDEF_X2_EVEN_ROW
#undef CDEF_X2_ODD_ROW

    /* cost phase: the / pairing over both lanes; lo/hi hold the
     * lane's dwords 0..3 / 4..7, so the two hadd trees stay lane-local
     * and land [cost d0..d3] of block A in lane 0, B in lane 1. */
    const __m256i mrev = _mm256_loadu_si256((const __m256i *)mrev8);
    const __m256i mrot = _mm256_loadu_si256((const __m256i *)mrot1);
    const __m256i mloA_ = _mm256_loadu_si256((const __m256i *)mloA);
    const __m256i mloU_ = _mm256_loadu_si256((const __m256i *)mloU);
    const __m256i mhiA_ = _mm256_loadu_si256((const __m256i *)mhiA);
    const __m256i mhiU_ = _mm256_loadu_si256((const __m256i *)mhiU);
    const __m256i welo = _mm256_setr_epi32(840,420,280,210,840,420,280,210);
    const __m256i wehi = _mm256_setr_epi32(168,140,120,105,168,140,120,105);
    const __m256i wolo = _mm256_setr_epi32(420,210,140,105,420,210,140,105);
    const __m256i wohi = _mm256_setr_epi32(105,105,0,0,105,105,0,0);
    const __m256i w105 = _mm256_set1_epi32(105);
    const __m256i zero = _mm256_setzero_si256();
    cdef_pair256_t m0 = cdef_x2_even256(a0, u0, mrev, mrot, welo, wehi);
    cdef_pair256_t m1 = cdef_x2_odd256(a1, u1, mloA_, mloU_, mhiA_, mhiU_,
                                        wolo, wohi);
    __m256i m2lo = _mm256_mullo_epi32(_mm256_madd_epi16(a2, a2), w105);
    cdef_pair256_t m3 = cdef_x2_odd256(a3, u3, mloA_, mloU_, mhiA_, mhiU_,
                                        wolo, wohi);
    cdef_pair256_t m4 = cdef_x2_even256(a4, u4, mrev, mrot, welo, wehi);
    cdef_pair256_t m5 = cdef_x2_odd256(a5, u5, mloA_, mloU_, mhiA_, mhiU_,
                                        wolo, wohi);
    __m256i m6lo = _mm256_mullo_epi32(_mm256_madd_epi16(a6, a6), w105);
    cdef_pair256_t m7 = cdef_x2_odd256(a7, u7, mloA_, mloU_, mhiA_, mhiU_,
                                        wolo, wohi);
    int32_t t_[8];
    int costA[8], costB[8];
    __m256i tlo = cdef_x2_hsum4(m0.lo, m1.lo, m2lo, m3.lo);
    __m256i thi = cdef_x2_hsum4(m0.hi, m1.hi, zero, m3.hi);
    _mm256_storeu_si256((__m256i *)t_, _mm256_add_epi32(tlo, thi));
    for (int k = 0; k < 4; k++) {
        costA[k] = t_[k];
        costB[k] = t_[4 + k];
    }
    tlo = cdef_x2_hsum4(m4.lo, m5.lo, m6lo, m7.lo);
    thi = cdef_x2_hsum4(m4.hi, m5.hi, zero, m7.hi);
    _mm256_storeu_si256((__m256i *)t_, _mm256_add_epi32(tlo, thi));
    for (int k = 0; k < 4; k++) {
        costA[4 + k] = t_[k];
        costB[4 + k] = t_[4 + k];
    }
    cdef_pick8(costA, &dir_out[0], &var_out[0]);
    cdef_pick8(costB, &dir_out[1], &var_out[1]);
#ifdef CDEFX2_DEBUG
    _mm256_storeu_si256((__m256i *)&g_cdefx2_dbg[0][0], a0);
    _mm256_storeu_si256((__m256i *)&g_cdefx2_dbg[0][16], u0);
    _mm256_storeu_si256((__m256i *)&g_cdefx2_dbg[1][0], a1);
    _mm256_storeu_si256((__m256i *)&g_cdefx2_dbg[1][16], u1);
    _mm256_storeu_si256((__m256i *)&g_cdefx2_dbg[2][0], a2);
    _mm256_storeu_si256((__m256i *)&g_cdefx2_dbg[3][0], a3);
    _mm256_storeu_si256((__m256i *)&g_cdefx2_dbg[3][16], u3);
    _mm256_storeu_si256((__m256i *)&g_cdefx2_dbg[4][0], a4);
    _mm256_storeu_si256((__m256i *)&g_cdefx2_dbg[4][16], u4);
    _mm256_storeu_si256((__m256i *)&g_cdefx2_dbg[5][0], a5);
    _mm256_storeu_si256((__m256i *)&g_cdefx2_dbg[5][16], u5);
    _mm256_storeu_si256((__m256i *)&g_cdefx2_dbg[6][0], a6);
    _mm256_storeu_si256((__m256i *)&g_cdefx2_dbg[7][0], a7);
    _mm256_storeu_si256((__m256i *)&g_cdefx2_dbg[7][16], u7);
    g_cdefx2_dbg_kind = 2;
#endif
}

/* ---- AVX-512 twin: [A words 0..15 | B words 16..31] per zmm --------- */
/* Same row macro as cdef_direction_avx512, both blocks in one register:
 * xv = [A0..A7 | zero | B0..B7 | zero] (one 16-byte load, cvtepu8, one
 * vpermw), the byte-shuffle masks (mpack/mrev4/rw8) are per 128-bit lane
 * and so serve both blocks unchanged, and shidx2[k] is the word-indexed
 * k-word shift with the zero source of each half (word 8 / word 24).
 * Row totals: p4r holds A's pairs in words 0..3 and B's in 16..19, so
 * the madd + fold puts A's total in dword 0 and B's in dword 8; one
 * vpermw copies them to words i / 16+i.  Cost phase: the pairing
 * permutes are doubled (A then B), the weighted madds run once over 16
 * dwords, and the two trees run per block on the halves. */
__attribute__((target("avx2,avx512f,avx512bw,avx512vl")))
static void cdef_direction_avx512_x2(av1dec_t *d, int r, int c,
                                      int dir_out[2], int var_out[2]) {
    static int x2_cost_scalar = -1;
    if (x2_cost_scalar < 0)
        x2_cost_scalar = (getenv("BRAN_NO_CDEFCOST") != NULL);
    if (x2_cost_scalar) {   /* A/B gate: the 1-block kernel */
        cdef_direction_avx512(d, r, c, &dir_out[0], &var_out[0]);
        cdef_direction_avx512(d, r, c + 2, &dir_out[1], &var_out[1]);
        return;
    }
    uint8_t *y = d->cur[0];
    int stride = d->y_stride;
    int x0 = c << AV1_MI_SIZE_LOG2;
    int y0 = r << AV1_MI_SIZE_LOG2;
    int bitd8 = d->seq.bit_depth - 8;
    const __m512i c128 = _mm512_set1_epi16(128);
    __attribute__((aligned(64)))
    static const unsigned char mpack[64] = {
        0, 1, 4, 5, 8, 9, 12, 13, 0x80, 0x80, 0x80, 0x80,
        0x80, 0x80, 0x80, 0x80,
        0, 1, 4, 5, 8, 9, 12, 13, 0x80, 0x80, 0x80, 0x80,
        0x80, 0x80, 0x80, 0x80,
        0, 1, 4, 5, 8, 9, 12, 13, 0x80, 0x80, 0x80, 0x80,
        0x80, 0x80, 0x80, 0x80,
        0, 1, 4, 5, 8, 9, 12, 13, 0x80, 0x80, 0x80, 0x80,
        0x80, 0x80, 0x80, 0x80
    };
    __attribute__((aligned(64)))
    static const unsigned char mrev4[64] = {
        6, 7, 4, 5, 2, 3, 0, 1, 0x80, 0x80, 0x80, 0x80,
        0x80, 0x80, 0x80, 0x80,
        6, 7, 4, 5, 2, 3, 0, 1, 0x80, 0x80, 0x80, 0x80,
        0x80, 0x80, 0x80, 0x80,
        6, 7, 4, 5, 2, 3, 0, 1, 0x80, 0x80, 0x80, 0x80,
        0x80, 0x80, 0x80, 0x80,
        6, 7, 4, 5, 2, 3, 0, 1, 0x80, 0x80, 0x80, 0x80,
        0x80, 0x80, 0x80, 0x80
    };
    __attribute__((aligned(64)))
    static const unsigned char rw8[64] = {
        14, 15, 12, 13, 10, 11, 8, 9, 6, 7, 4, 5, 2, 3, 0, 1,
        14, 15, 12, 13, 10, 11, 8, 9, 6, 7, 4, 5, 2, 3, 0, 1,
        14, 15, 12, 13, 10, 11, 8, 9, 6, 7, 4, 5, 2, 3, 0, 1,
        14, 15, 12, 13, 10, 11, 8, 9, 6, 7, 4, 5, 2, 3, 0, 1
    };
    __attribute__((aligned(64)))
    static const unsigned short packidx[32] = {
        0,1,2,3,4,5,6,7,24,24,24,24,24,24,24,24,
        8,9,10,11,12,13,14,15,24,24,24,24,24,24,24,24 };
    __attribute__((aligned(64)))
    static const unsigned short wtot[32] = {
        0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
        16,16,16,16,16,16,16,16,16,16,16,16,16,16,16,16 };
    /* word-indexed k-word shift, zero source word 8 (A) / 24 (B) */
    __attribute__((aligned(64)))
    static const unsigned short shidx2[8][32] = {
        { 0,1,2,3,4,5,6,7,15,15,15,15,15,15,15,15,16,17,18,19,20,21,22,23,31,31,31,31,31,31,31,31 },
        { 15,0,1,2,3,4,5,6,7,15,15,15,15,15,15,15,31,16,17,18,19,20,21,22,23,31,31,31,31,31,31,31 },
        { 15,15,0,1,2,3,4,5,6,7,15,15,15,15,15,15,31,31,16,17,18,19,20,21,22,23,31,31,31,31,31,31 },
        { 15,15,15,0,1,2,3,4,5,6,7,15,15,15,15,15,31,31,31,16,17,18,19,20,21,22,23,31,31,31,31,31 },
        { 15,15,15,15,0,1,2,3,4,5,6,7,15,15,15,15,31,31,31,31,16,17,18,19,20,21,22,23,31,31,31,31 },
        { 15,15,15,15,15,0,1,2,3,4,5,6,7,15,15,15,31,31,31,31,31,16,17,18,19,20,21,22,23,31,31,31 },
        { 15,15,15,15,15,15,0,1,2,3,4,5,6,7,15,15,31,31,31,31,31,31,16,17,18,19,20,21,22,23,31,31 },
        { 15,15,15,15,15,15,15,0,1,2,3,4,5,6,7,15,31,31,31,31,31,31,31,16,17,18,19,20,21,22,23,31 }
    };
    const __m512i vpack = _mm512_load_si512((const __m512i *)mpack);
    const __m512i vrev4 = _mm512_load_si512((const __m512i *)mrev4);
    const __m512i vrw = _mm512_load_si512((const __m512i *)rw8);
    const __m512i vpackidx = _mm512_load_si512((const __m512i *)packidx);
    const __m512i vwtot = _mm512_load_si512((const __m512i *)wtot);
    const __m512i ones = _mm512_set1_epi32(0x00010001);

    __m512i p0 = _mm512_setzero_si512(), p1 = _mm512_setzero_si512();
    __m512i p2 = _mm512_setzero_si512(), p3 = _mm512_setzero_si512();
    __m512i p4 = _mm512_setzero_si512(), p5 = _mm512_setzero_si512();
    __m512i p6 = _mm512_setzero_si512(), p7 = _mm512_setzero_si512();
#define CDEF512X2_ROW(i_) do {                                               \
        const uint8_t *row_ = y + (size_t)(y0 + (i_)) * stride + x0;          \
        __m512i xv_ = _mm512_cvtepu8_epi16(                                   \
            _mm256_inserti128_si256(_mm256_setzero_si256(),                    \
                _mm_loadu_si128((const __m128i *)row_), 0));                    \
        xv_ = _mm512_permutexvar_epi16(vpackidx, xv_);                         \
        if (bitd8) xv_ = _mm512_srli_epi16(xv_, bitd8);                        \
        xv_ = _mm512_mask_sub_epi16(xv_, (__mmask32)0x00FF00FFu, xv_, c128);   \
        __m512i s1_ = _mm512_add_epi16(xv_, _mm512_bsrli_epi128(xv_, 2));      \
        __m512i p4r_ = _mm512_shuffle_epi8(s1_, vpack);                        \
        __m512i rp4_ = _mm512_shuffle_epi8(p4r_, vrev4);                       \
        __m512i r8_ = _mm512_shuffle_epi8(xv_, vrw);                           \
        p0 = _mm512_add_epi16(p0, _mm512_permutexvar_epi16(                    \
            _mm512_load_si512((const __m512i *)shidx2[(i_)]), xv_));           \
        p1 = _mm512_add_epi16(p1, _mm512_permutexvar_epi16(                    \
            _mm512_load_si512((const __m512i *)shidx2[(i_)]), p4r_));          \
        p3 = _mm512_add_epi16(p3, _mm512_permutexvar_epi16(                    \
            _mm512_load_si512((const __m512i *)shidx2[(i_)]), rp4_));          \
        p4 = _mm512_add_epi16(p4, _mm512_permutexvar_epi16(                    \
            _mm512_load_si512((const __m512i *)shidx2[(i_)]), r8_));           \
        p5 = _mm512_add_epi16(p5, _mm512_permutexvar_epi16(                    \
            _mm512_load_si512(                                                 \
                (const __m512i *)shidx2[3 - ((i_) >> 1)]), xv_));              \
        p6 = _mm512_add_epi16(p6, xv_);                                        \
        p7 = _mm512_add_epi16(p7, _mm512_permutexvar_epi16(                    \
            _mm512_load_si512((const __m512i *)shidx2[(i_) >> 1]), xv_));      \
        __m512i t32_ = _mm512_add_epi32(                                       \
            _mm512_madd_epi16(p4r_, ones), _mm512_bsrli_epi128(                 \
                _mm512_madd_epi16(p4r_, ones), 4));                             \
        __m512i tv_ = _mm512_permutexvar_epi16(vwtot, t32_);                   \
        p2 = _mm512_mask_add_epi16(                                            \
            p2, (__mmask32)((1u << (i_)) | (1u << (16 + (i_)))), p2, tv_);     \
    } while (0)
    CDEF512X2_ROW(0);
    CDEF512X2_ROW(1);
    CDEF512X2_ROW(2);
    CDEF512X2_ROW(3);
    CDEF512X2_ROW(4);
    CDEF512X2_ROW(5);
    CDEF512X2_ROW(6);
    CDEF512X2_ROW(7);
#undef CDEF512X2_ROW
#ifdef CDEFX2_DEBUG
    _mm512_storeu_si512((__m512i *)&g_cdefx2_dbg[0][0], p0);
    _mm512_storeu_si512((__m512i *)&g_cdefx2_dbg[1][0], p1);
    _mm512_storeu_si512((__m512i *)&g_cdefx2_dbg[2][0], p2);
    _mm512_storeu_si512((__m512i *)&g_cdefx2_dbg[3][0], p3);
    _mm512_storeu_si512((__m512i *)&g_cdefx2_dbg[4][0], p4);
    _mm512_storeu_si512((__m512i *)&g_cdefx2_dbg[5][0], p5);
    _mm512_storeu_si512((__m512i *)&g_cdefx2_dbg[6][0], p6);
    _mm512_storeu_si512((__m512i *)&g_cdefx2_dbg[7][0], p7);
    g_cdefx2_dbg_kind = 512;
#endif

    __attribute__((aligned(64)))
    static const int16_t cdef_perm_even2[32] = {
        0,14,1,13,2,12,3,11,4,10,5,9,6,8,7,15,
        16,30,17,29,18,28,19,27,20,26,21,25,22,24,23,31 };
    __attribute__((aligned(64)))
    static const int16_t cdef_perm_odd2[32] = {
        0,10,1,9,2,8,3,4,5,6,7,11,12,13,14,15,
        16,26,17,25,18,24,19,20,21,22,23,27,28,29,30,31 };
    const __m512i peven2 = _mm512_load_si512((const __m512i *)cdef_perm_even2);
    const __m512i podd2 = _mm512_load_si512((const __m512i *)cdef_perm_odd2);
    const __m512i w16even = _mm512_setr_epi32(840,420,280,210,168,140,120,105,
                                              840,420,280,210,168,140,120,105);
    const __m512i w16odd = _mm512_setr_epi32(420,210,140,105,105,105,0,0,
                                             420,210,140,105,105,105,0,0);
    const __m512i w16105 = _mm512_set1_epi32(105);
#define CDEF512X2_VEC(p_, perm_, w_)                                        \
        ({                                                                   \
            __m512i v_ = _mm512_permutexvar_epi16((perm_), (p_));            \
            _mm512_mullo_epi32(_mm512_madd_epi16(v_, v_), (w_));             \
        })
    __m512i m0_ = CDEF512X2_VEC(p0, peven2, w16even);
    __m512i m1_ = CDEF512X2_VEC(p1, podd2, w16odd);
    __m512i m2_ = _mm512_mullo_epi32(_mm512_madd_epi16(p2, p2), w16105);
    __m512i m3_ = CDEF512X2_VEC(p3, podd2, w16odd);
    __m512i m4_ = CDEF512X2_VEC(p4, peven2, w16even);
    __m512i m5_ = CDEF512X2_VEC(p5, podd2, w16odd);
    __m512i m6_ = _mm512_mullo_epi32(_mm512_madd_epi16(p6, p6), w16105);
    __m512i m7_ = CDEF512X2_VEC(p7, podd2, w16odd);
#undef CDEF512X2_VEC
#define CDEF512X2_HALF(m_, h_)                                               \
        ((h_) ? _mm512_extracti64x4_epi64((m_), 1)                           \
              : _mm512_castsi512_si256((m_)))
    int cost4_[8];
    int32_t t_[8];
    __m256i rA_ = cdef_hsum4(CDEF512X2_HALF(m0_, 0), CDEF512X2_HALF(m1_, 0),
                             CDEF512X2_HALF(m2_, 0), CDEF512X2_HALF(m3_, 0));
    __m256i rB_ = cdef_hsum4(CDEF512X2_HALF(m4_, 0), CDEF512X2_HALF(m5_, 0),
                             CDEF512X2_HALF(m6_, 0), CDEF512X2_HALF(m7_, 0));
    _mm_storeu_si128((__m128i *)t_, _mm256_castsi256_si128(rA_));
    cost4_[0] = t_[0]; cost4_[1] = t_[1]; cost4_[2] = t_[2]; cost4_[3] = t_[3];
    _mm_storeu_si128((__m128i *)t_, _mm256_castsi256_si128(rB_));
    cost4_[4] = t_[0]; cost4_[5] = t_[1]; cost4_[6] = t_[2]; cost4_[7] = t_[3];
    cdef_pick8(cost4_, &dir_out[0], &var_out[0]);
    rA_ = cdef_hsum4(CDEF512X2_HALF(m0_, 1), CDEF512X2_HALF(m1_, 1),
                     CDEF512X2_HALF(m2_, 1), CDEF512X2_HALF(m3_, 1));
    rB_ = cdef_hsum4(CDEF512X2_HALF(m4_, 1), CDEF512X2_HALF(m5_, 1),
                     CDEF512X2_HALF(m6_, 1), CDEF512X2_HALF(m7_, 1));
    _mm_storeu_si128((__m128i *)t_, _mm256_castsi256_si128(rA_));
    cost4_[0] = t_[0]; cost4_[1] = t_[1]; cost4_[2] = t_[2]; cost4_[3] = t_[3];
    _mm_storeu_si128((__m128i *)t_, _mm256_castsi256_si128(rB_));
    cost4_[4] = t_[0]; cost4_[5] = t_[1]; cost4_[6] = t_[2]; cost4_[7] = t_[3];
    cdef_pick8(cost4_, &dir_out[1], &var_out[1]);
#undef CDEF512X2_HALF
}
#endif /* x86-64 */

#if defined(__SSE2__) && (defined(__x86_64__) || defined(__i386__))
#define BRAN_CDEF_SSE2 1
#include <emmintrin.h>
#include <immintrin.h>   /* AVX2 twin (cdef_filter_interior_avx8) */
/* 4-byte load/store through memcpy: unaligned-safe, no strict-aliasing
 * UB (the chroma rows are byte-aligned by construction). */
static inline __attribute__((always_inline)) int ld4(const uint8_t *p) {
    int v;
    memcpy(&v, p, 4);
    return v;
}
static inline __attribute__((always_inline)) void st4(uint8_t *p, int v) {
    memcpy(p, &v, 4);
}

/* SSE2 CDEF, one plane, 8x8 block (luma / 444-chroma). Bit-exact with
 * the scalar path: same 12 taps, same constrain/clip/min/max set, all
 * in 16-bit lanes (|sum| <= 12*4*31 < 32768; every intermediate fits
 * int16). Tap-major passes keep rows contiguous. */
static void cdef_filter_interior_sse8_core(av1dec_t *d, int plane, const uint8_t *src,
                           uint8_t *dst, int stride, int x0, int y0,
                           int priStr, int secStr, int damping, int dir) {
    int coeffShift = d->seq.bit_depth - 8;

    const cdef_taps_t *tp_ =
        cdef_get_taps(priStr, secStr, damping, dir, coeffShift);
    const int8_t *tapDy = tp_->dy, *tapDx = tp_->dx;
    const int *tapW = tp_->w, *tapThr = tp_->thr, *tapDAdj = tp_->dAdj;
    const int ntaps = 12;

    const __m128i zero = _mm_setzero_si128();
    /* Per-row accumulators: max8/min8 hold 8 uint8 lanes; sum16 8 int16. */
    __m128i max8[8], min8[8], sum16[8], cen16[8];
    for (int i = 0; i < 8; i++) {
        __m128i c8 = _mm_loadl_epi64(
            (const __m128i *)(src + (size_t)(y0 + i) * stride + x0));
        max8[i] = c8;
        min8[i] = c8;
        sum16[i] = zero;
        cen16[i] = _mm_unpacklo_epi8(c8, zero);
    }

    for (int t = 0; t < ntaps; t++) {
        const uint8_t *sp =
            src + (size_t)(y0 + tapDy[t]) * stride + x0 + tapDx[t];
        int thr = tapThr[t], dAdj = tapDAdj[t], wgt = tapW[t];
        __m128i thr16 = _mm_set1_epi16((short)thr);
        __m128i wgt16 = _mm_set1_epi16((short)wgt);
        for (int i = 0; i < 8; i++) {
            __m128i p8 = _mm_loadl_epi64(
                (const __m128i *)(sp + (size_t)i * stride));
            __m128i p16 = _mm_unpacklo_epi8(p8, zero);
            max8[i] = _mm_max_epu8(max8[i], p8);
            min8[i] = _mm_min_epu8(min8[i], p8);
            if (!thr) continue;
            __m128i diff = _mm_sub_epi16(p16, cen16[i]);
            __m128i neg = _mm_srai_epi16(diff, 15);
            /* |diff| = max(diff, -diff) (no int16 overflow: |d|<=255) */
            __m128i a = _mm_max_epi16(diff, _mm_sub_epi16(zero, diff));
            __m128i as = _mm_srli_epi16(a, dAdj);
            __m128i ct = _mm_sub_epi16(thr16, as);
            ct = _mm_min_epi16(ct, a);
            ct = _mm_max_epi16(ct, zero);
            /* negate where diff < 0: (ct ^ neg) - neg */
            __m128i cts = _mm_sub_epi16(_mm_xor_si128(ct, neg), neg);
            cts = _mm_mullo_epi16(cts, wgt16);
            sum16[i] = _mm_add_epi16(sum16[i], cts);
        }
    }

    for (int i = 0; i < 8; i++) {
        /* out = x + ((8 + sum - (sum<0)) >> 4), clipped to [min,max] */
        __m128i sm = sum16[i];
        __m128i neg = _mm_srai_epi16(sm, 15);
        __m128i one = _mm_and_si128(neg, _mm_set1_epi16(1));
        __m128i val = _mm_add_epi16(_mm_sub_epi16(sm, one),
                                     _mm_set1_epi16(8));
        __m128i out = _mm_add_epi16(cen16[i], _mm_srai_epi16(val, 4));
        out = _mm_min_epi16(out, _mm_unpacklo_epi8(max8[i], zero));
        out = _mm_max_epi16(out, _mm_unpacklo_epi8(min8[i], zero));
        __m128i pk = _mm_packus_epi16(out, out);
        _mm_storel_epi64((__m128i *)(dst + (size_t)(y0 + i) * stride + x0),
                         pk);
    }
}

/* AVX2 CDEF, one plane, 8x8 block (luma / 444-chroma): the SSE2 twin
 * with TWO ROWS per 256-bit register (lane 0 = row 2p, lane 1 = row
 * 2p+1). All per-lane ops (unpack/sub/srai/max/min/mullo/add/packus)
 * are independent per 128-bit lane, so every lane computes exactly the
 * SSE2 kernel's row arithmetic; loads combine the two rows' 8-byte
 * vectors with inserti128 (a pure lane placement); stores split them
 * back. Bit-exact with the scalar path by the same argument as the
 * SSE2 kernel (same 12 taps, same constrain/clip/min/max set, all
 * intermediates in int16). */
static int cdef_have_avx2(void) {
    static _Thread_local int cached = -1;   /* TLS: no init race */
    if (cached < 0) {
        cached = __builtin_cpu_supports("avx2") ? 1 : 0;
        if (cached && getenv("BRAN_NO_AVX2CDEF")) cached = 0;
    }
    return cached;
}

__attribute__((target("avx2")))
static void cdef_filter_interior_avx8_core(av1dec_t *d, int plane, const uint8_t *src,
                           uint8_t *dst, int stride, int x0, int y0,
                           int priStr, int secStr, int damping, int dir) {
    int coeffShift = d->seq.bit_depth - 8;

    const cdef_taps_t *tp_ =
        cdef_get_taps(priStr, secStr, damping, dir, coeffShift);
    const int8_t *tapDy = tp_->dy, *tapDx = tp_->dx;
    const int *tapW = tp_->w, *tapThr = tp_->thr, *tapDAdj = tp_->dAdj;

    const __m256i zero = _mm256_setzero_si256();
    /* Per-row-PAIR accumulators: max8/min8 hold 8 uint8 lanes per row;
     * sum16/cen16 8 int16 lanes per row. */
    __m256i max8[4], min8[4], sum16[4], cen16[4];
    for (int p = 0; p < 4; p++) {
        __m128i c0 = _mm_loadl_epi64(
            (const __m128i *)(src + (size_t)(y0 + 2 * p) * stride + x0));
        __m128i c1 = _mm_loadl_epi64(
            (const __m128i *)(src + (size_t)(y0 + 2 * p + 1) * stride +
                              x0));
        __m256i c8 = _mm256_inserti128_si256(
            _mm256_castsi128_si256(c0), c1, 1);
        max8[p] = c8;
        min8[p] = c8;
        sum16[p] = zero;
        cen16[p] = _mm256_unpacklo_epi8(c8, zero);
    }

    for (int t = 0; t < 12; t++) {
        const uint8_t *sp =
            src + (size_t)(y0 + tapDy[t]) * stride + x0 + tapDx[t];
        int thr = tapThr[t], dAdj = tapDAdj[t], wgt = tapW[t];
        __m256i thr16 = _mm256_set1_epi16((short)thr);
        __m256i wgt16 = _mm256_set1_epi16((short)wgt);
        for (int p = 0; p < 4; p++) {
            __m128i p0 = _mm_loadl_epi64(
                (const __m128i *)(sp + (size_t)(2 * p) * stride));
            __m128i p1 = _mm_loadl_epi64(
                (const __m128i *)(sp + (size_t)(2 * p + 1) * stride));
            __m256i p8 = _mm256_inserti128_si256(
                _mm256_castsi128_si256(p0), p1, 1);
            max8[p] = _mm256_max_epu8(max8[p], p8);
            min8[p] = _mm256_min_epu8(min8[p], p8);
            if (!thr) continue;
            __m256i p16 = _mm256_unpacklo_epi8(p8, zero);
            __m256i diff = _mm256_sub_epi16(p16, cen16[p]);
            /* vpabsw == max(diff, -diff) for every int16 (|d| <= 255
             * here, and -32768 maps to itself both ways); vpsignw is
             * ct * sign(diff) == the old (ct ^ neg) - neg, because the one
             * case where they differ on paper (diff == 0 -> 0) has
             * ct == min(max(thr - 0, 0), 0) == 0 anyway (thr >= 0).  Two
             * ops instead of five, same values. */
            __m256i a = _mm256_abs_epi16(diff);
            __m256i as = _mm256_srli_epi16(a, dAdj);
            __m256i ct = _mm256_sub_epi16(thr16, as);
            ct = _mm256_min_epi16(ct, a);
            ct = _mm256_max_epi16(ct, zero);
            __m256i cts = _mm256_sign_epi16(ct, diff);
            cts = _mm256_mullo_epi16(cts, wgt16);
            sum16[p] = _mm256_add_epi16(sum16[p], cts);
        }
    }

    for (int p = 0; p < 4; p++) {
        /* out = x + ((8 + sum - (sum<0)) >> 4), clipped to [min,max] */
        __m256i sm = sum16[p];
        __m256i neg = _mm256_srai_epi16(sm, 15);
        __m256i one = _mm256_and_si256(neg, _mm256_set1_epi16(1));
        __m256i val = _mm256_add_epi16(_mm256_sub_epi16(sm, one),
                                       _mm256_set1_epi16(8));
        __m256i out = _mm256_add_epi16(cen16[p], _mm256_srai_epi16(val, 4));
        out = _mm256_min_epi16(out, _mm256_unpacklo_epi8(max8[p], zero));
        out = _mm256_max_epi16(out, _mm256_unpacklo_epi8(min8[p], zero));
        __m256i pk = _mm256_packus_epi16(out, out);
        _mm_storel_epi64(
            (__m128i *)(dst + (size_t)(y0 + 2 * p) * stride + x0),
            _mm256_castsi256_si128(pk));
        _mm_storel_epi64(
            (__m128i *)(dst + (size_t)(y0 + 2 * p + 1) * stride + x0),
            _mm256_extracti128_si256(pk, 1));
    }
}

/* AVX2 twin for the 420-chroma interior path. Same packed-lane
 * arithmetic as the SSE2 kernel below -- each 128-bit lane holds one
 * row's [u0..u3, v0..v3] pair and every lane op (unpack/sub/srai/max/
 * min/mullo/add/packus) is independent per lane -- but TWO row-pairs
 * ride in one 256-bit register (lane 0 = rows 2p/2p+1 packed by
 * unpacklo_epi32, lane 1 = the same rows of V), halving the register
 * count and loop trips for identical results. Bit-exactness: same 12
 * taps, same constrain/clip/min/max set, all intermediates in int16
 * (identical bound to the SSE2 kernel's -- the per-lane math is the
 * SSE2 kernel's row math). Runtime twin: BRAN_NO_AVX2UV=1 pins SSE2. */
static int cdef_uv_avx2_enabled(void) {
    static _Thread_local int cached = -1;
    if (cached < 0)
        cached = (getenv("BRAN_NO_AVX2UV") &&
                  strcmp(getenv("BRAN_NO_AVX2UV"), "0")) ? 0 : 1;
    return cached;
}

__attribute__((target("avx2")))
static void cdef_filter_uv_interior_avx2(av1dec_t *d, int r, int c,
                                         int priStr, int secStr,
                                         int damping, int dir) {
    av1_seq_t *s = &d->seq;
    int coeffShift = d->seq.bit_depth - 8;
    int subX = s->subsampling_x, subY = s->subsampling_y;
    int x0 = (c * AV1_MI_SIZE) >> subX;
    int y0 = (r * AV1_MI_SIZE) >> subY;
    int stride = d->c_stride;
    const uint8_t *srcU = d->cur[1], *srcV = d->cur[2];
    uint8_t *dstU = d->cdef_p[1], *dstV = d->cdef_p[2];

    const cdef_taps_t *tp_ =
        cdef_get_taps(priStr, secStr, damping, dir, coeffShift);
    const int8_t *tapDy = tp_->dy, *tapDx = tp_->dx;
    const int *tapW = tp_->w, *tapThr = tp_->thr, *tapDAdj = tp_->dAdj;

    const __m256i zero = _mm256_setzero_si256();
    /* Two row-pair accumulators: lane 0 = [U rows 2p,2p+1], lane 1 =
     * [V rows 2p,2p+1] (8 bytes = two 4-byte rows per lane). */
    __m256i max8[2], min8[2], sum16[2], cen16[2];
    for (int p = 0; p < 2; p++) {
        __m128i u0 = _mm_cvtsi32_si128(
            ld4(srcU + (size_t)(y0 + 2 * p) * stride + x0));
        __m128i u1 = _mm_cvtsi32_si128(
            ld4(srcU + (size_t)(y0 + 2 * p + 1) * stride + x0));
        __m128i v0 = _mm_cvtsi32_si128(
            ld4(srcV + (size_t)(y0 + 2 * p) * stride + x0));
        __m128i v1 = _mm_cvtsi32_si128(
            ld4(srcV + (size_t)(y0 + 2 * p + 1) * stride + x0));
        __m128i r0 = _mm_unpacklo_epi32(u0, v0);   /* row 2p   [u|v] */
        __m128i r1 = _mm_unpacklo_epi32(u1, v1);   /* row 2p+1 [u|v] */
        __m256i c8 = _mm256_inserti128_si256(
            _mm256_castsi128_si256(r0), r1, 1);
        max8[p] = c8;
        min8[p] = c8;
        sum16[p] = zero;
        cen16[p] = _mm256_unpacklo_epi8(c8, zero);
    }

    for (int t = 0; t < 12; t++) {
        const uint8_t *spU =
            srcU + (size_t)(y0 + tapDy[t]) * stride + x0 + tapDx[t];
        const uint8_t *spV =
            srcV + (size_t)(y0 + tapDy[t]) * stride + x0 + tapDx[t];
        int thr = tapThr[t], dAdj = tapDAdj[t], wgt = tapW[t];
        __m256i thr16 = _mm256_set1_epi16((short)thr);
        __m256i wgt16 = _mm256_set1_epi16((short)wgt);
        for (int p = 0; p < 2; p++) {
            __m128i u0 = _mm_cvtsi32_si128(
                ld4(spU + (size_t)(2 * p) * stride));
            __m128i u1 = _mm_cvtsi32_si128(
                ld4(spU + (size_t)(2 * p + 1) * stride));
            __m128i v0 = _mm_cvtsi32_si128(
                ld4(spV + (size_t)(2 * p) * stride));
            __m128i v1 = _mm_cvtsi32_si128(
                ld4(spV + (size_t)(2 * p + 1) * stride));
            __m128i r0 = _mm_unpacklo_epi32(u0, v0);
            __m128i r1 = _mm_unpacklo_epi32(u1, v1);
            __m256i p8 = _mm256_inserti128_si256(
                _mm256_castsi128_si256(r0), r1, 1);
            max8[p] = _mm256_max_epu8(max8[p], p8);
            min8[p] = _mm256_min_epu8(min8[p], p8);
            if (!thr) continue;
            __m256i p16 = _mm256_unpacklo_epi8(p8, zero);
            __m256i diff = _mm256_sub_epi16(p16, cen16[p]);
            /* vpabsw / vpsignw for the abs and the sign apply (see
             * the luma core above for the exactness argument). */
            __m256i a = _mm256_abs_epi16(diff);
            __m256i as = _mm256_srli_epi16(a, dAdj);
            __m256i ct = _mm256_sub_epi16(thr16, as);
            ct = _mm256_min_epi16(ct, a);
            ct = _mm256_max_epi16(ct, zero);
            __m256i cts = _mm256_sign_epi16(ct, diff);
            cts = _mm256_mullo_epi16(cts, wgt16);
            sum16[p] = _mm256_add_epi16(sum16[p], cts);
        }
    }

    for (int p = 0; p < 2; p++) {
        __m256i sm = sum16[p];
        __m256i neg = _mm256_srai_epi16(sm, 15);
        __m256i one = _mm256_and_si256(neg, _mm256_set1_epi16(1));
        __m256i val = _mm256_add_epi16(_mm256_sub_epi16(sm, one),
                                       _mm256_set1_epi16(8));
        __m256i out = _mm256_add_epi16(cen16[p], _mm256_srai_epi16(val, 4));
        out = _mm256_min_epi16(out, _mm256_unpacklo_epi8(max8[p], zero));
        out = _mm256_max_epi16(out, _mm256_unpacklo_epi8(min8[p], zero));
        __m256i pk = _mm256_packus_epi16(out, out);
        __m128i lane0 = _mm256_castsi256_si128(pk);
        __m128i lane1 = _mm256_extracti128_si256(pk, 1);
        st4(dstU + (size_t)(y0 + 2 * p) * stride + x0,
            _mm_cvtsi128_si32(lane0));
        st4(dstV + (size_t)(y0 + 2 * p) * stride + x0,
            _mm_cvtsi128_si32(_mm_srli_si128(lane0, 4)));
        st4(dstU + (size_t)(y0 + 2 * p + 1) * stride + x0,
            _mm_cvtsi128_si32(lane1));
        st4(dstV + (size_t)(y0 + 2 * p + 1) * stride + x0,
            _mm_cvtsi128_si32(_mm_srli_si128(lane1, 4)));
    }
}

/* AVX-512 twin of cdef_filter_interior_sse8 -- one
 * plane, 8x8 block, FOUR rows per 512-bit register (one 128-bit lane
 * per row). Every per-lane op the filter needs (unpacklo_epi8,
 * sub/srai/srli/max/min/mullo/add on epi16, max/min on epu8,
 * packus_epi16) is independent per 128-bit lane on EVEX.512, so each
 * lane computes exactly the SSE2 kernel's row arithmetic; loads
 * combine the four rows' 8-byte vectors with vinserti32x4 (a pure
 * lane placement); stores split them back with vextracti32x4.
 * Bit-exact with the scalar path by the same argument as the AVX2
 * twin (same 12 taps, same constrain/clip/min/max set, all
 * intermediates in int16: |sum| <= 12*4*31 < 32768).
 * The 32-register file keeps both row quads' accumulators AND the
 * three constants live with no spills (the AVX2 twin's 16-register
 * file spilled). vpackus_epi16 saturates SIGNED i16 to [0,255] --
 * the ymm twin's own epilogue; no unsigned-saturating moves, no
 * byte-shift shuffles (the EVEX gotchas). */
__attribute__((target("avx512f,avx512bw")))
static void cdef_filter_interior_avx512_core(av1dec_t *d, int plane,
                                             const uint8_t *src,
                                             uint8_t *dst, int stride,
                                             int x0, int y0, int priStr,
                                             int secStr, int damping,
                                             int dir) {
    int coeffShift = d->seq.bit_depth - 8;

    const cdef_taps_t *tp_ =
        cdef_get_taps(priStr, secStr, damping, dir, coeffShift);
    const int8_t *tapDy = tp_->dy, *tapDx = tp_->dx;
    const int *tapW = tp_->w, *tapThr = tp_->thr, *tapDAdj = tp_->dAdj;

    const __m512i zero = _mm512_setzero_si512();
    const __m512i sgn16 = _mm512_set1_epi16((short)0x8000);   
    /* Row-quad accumulators: q = 0 (rows 0..3), q = 1 (rows 4..7);
     * lane L of each register holds row 4q+L's 8 u8 / 8 i16. */
    __m512i max8[2], min8[2], sum16[2], cen16[2];
    for (int q = 0; q < 2; q++) {
        const uint8_t *rp = src + (size_t)(y0 + 4 * q) * stride + x0;
        __m512i c8 = _mm512_inserti32x4(
            _mm512_inserti32x4(
                _mm512_inserti32x4(
                    _mm512_castsi128_si512(
                        _mm_loadl_epi64((const __m128i *)(rp))),
                    _mm_loadl_epi64(
                        (const __m128i *)(rp + (size_t)stride)), 1),
                _mm_loadl_epi64(
                    (const __m128i *)(rp + 2 * (size_t)stride)), 2),
            _mm_loadl_epi64(
                (const __m128i *)(rp + 3 * (size_t)stride)), 3);
        max8[q] = c8;
        min8[q] = c8;
        sum16[q] = zero;
        cen16[q] = _mm512_unpacklo_epi8(c8, zero);
    }

    for (int t = 0; t < 12; t++) {
        const uint8_t *sp =
            src + (size_t)(y0 + tapDy[t]) * stride + x0 + tapDx[t];
        int thr = tapThr[t], dAdj = tapDAdj[t], wgt = tapW[t];
        __m512i thr16 = _mm512_set1_epi16((short)thr);
        __m512i wgt16 = _mm512_set1_epi16((short)wgt);
        for (int q = 0; q < 2; q++) {
            const uint8_t *sq = sp + (size_t)(4 * q) * stride;
            __m512i p8 = _mm512_inserti32x4(
                _mm512_inserti32x4(
                    _mm512_inserti32x4(
                        _mm512_castsi128_si512(
                            _mm_loadl_epi64((const __m128i *)(sq))),
                        _mm_loadl_epi64(
                            (const __m128i *)(sq + (size_t)stride)), 1),
                    _mm_loadl_epi64(
                        (const __m128i *)(sq + 2 * (size_t)stride)), 2),
                _mm_loadl_epi64(
                    (const __m128i *)(sq + 3 * (size_t)stride)), 3);
            max8[q] = _mm512_max_epu8(max8[q], p8);
            min8[q] = _mm512_min_epu8(min8[q], p8);
            if (!thr) continue;
            __m512i p16 = _mm512_unpacklo_epi8(p8, zero);
            __m512i diff = _mm512_sub_epi16(p16, cen16[q]);
            /* vpabsw for |diff|; AVX-512 has no vpsignw, so the
             * sign apply is vptestmw (sign bits of diff) + one masked
             * vpsubw (0 - ct where diff < 0).  A zero diff never sets
             * the mask and ct is 0 there anyway (see the AVX2 core). */
            __mmask32 negm = _mm512_test_epi16_mask(diff, sgn16);
            __m512i a = _mm512_abs_epi16(diff);
            __m512i as = _mm512_srli_epi16(a, dAdj);
            __m512i ct = _mm512_sub_epi16(thr16, as);
            ct = _mm512_min_epi16(ct, a);
            ct = _mm512_max_epi16(ct, zero);
            __m512i cts = _mm512_mask_sub_epi16(ct, negm, zero, ct);
            cts = _mm512_mullo_epi16(cts, wgt16);
            sum16[q] = _mm512_add_epi16(sum16[q], cts);
        }
    }

    for (int q = 0; q < 2; q++) {
        /* out = x + ((8 + sum - (sum<0)) >> 4), clipped to [min,max] */
        __m512i sm = sum16[q];
        __m512i neg = _mm512_srai_epi16(sm, 15);
        __m512i one = _mm512_and_si512(neg, _mm512_set1_epi16(1));
        __m512i val = _mm512_add_epi16(_mm512_sub_epi16(sm, one),
                                        _mm512_set1_epi16(8));
        __m512i out = _mm512_add_epi16(cen16[q], _mm512_srai_epi16(val, 4));
        out = _mm512_min_epi16(out, _mm512_unpacklo_epi8(max8[q], zero));
        out = _mm512_max_epi16(out, _mm512_unpacklo_epi8(min8[q], zero));
        __m512i pk = _mm512_packus_epi16(out, out);
        /* imm-indexed extracts (compile-time constants) */
        {
            __m128i row;
            row = _mm512_extracti32x4_epi32(pk, 0);
            _mm_storel_epi64(
                (__m128i *)(dst + (size_t)(y0 + 4 * q) * stride + x0), row);
            row = _mm512_extracti32x4_epi32(pk, 1);
            _mm_storel_epi64(
                (__m128i *)(dst + (size_t)(y0 + 4 * q + 1) * stride + x0),
                row);
            row = _mm512_extracti32x4_epi32(pk, 2);
            _mm_storel_epi64(
                (__m128i *)(dst + (size_t)(y0 + 4 * q + 2) * stride + x0),
                row);
            row = _mm512_extracti32x4_epi32(pk, 3);
            _mm_storel_epi64(
                (__m128i *)(dst + (size_t)(y0 + 4 * q + 3) * stride + x0),
                row);
        }
    }
}

/* AVX-512 twin of cdef_filter_uv_interior_sse -- the
 * 420-chroma U+V pair in ONE accumulator set: the ymm twin's two
 * [U rowpair | V rowpair] registers ride as the low and high halves
 * of a single zmm, so all 4 chroma rows of both planes go through one
 * per-lane arithmetic sequence. Same packed-lane argument (each
 * 128-bit lane = one row's [u4|v4] pair; every lane op independent per
 * lane), same 12 taps, same int16 bounds. Lane k of every register =
 * chroma row k; the epilogue's extracti32x4 + st4 pair reproduces the
 * ymm twin's exact store pattern. */
__attribute__((target("avx512f,avx512bw")))
static void cdef_filter_uv_interior_avx512(av1dec_t *d, int r, int c,
                                           int priStr, int secStr,
                                           int damping, int dir) {
    av1_seq_t *s = &d->seq;
    int coeffShift = d->seq.bit_depth - 8;
    int subX = s->subsampling_x, subY = s->subsampling_y;
    int x0 = (c * AV1_MI_SIZE) >> subX;
    int y0 = (r * AV1_MI_SIZE) >> subY;
    int stride = d->c_stride;
    const uint8_t *srcU = d->cur[1], *srcV = d->cur[2];
    uint8_t *dstU = d->cdef_p[1], *dstV = d->cdef_p[2];

    const cdef_taps_t *tp_ =
        cdef_get_taps(priStr, secStr, damping, dir, coeffShift);
    const int8_t *tapDy = tp_->dy, *tapDx = tp_->dx;
    const int *tapW = tp_->w, *tapThr = tp_->thr, *tapDAdj = tp_->dAdj;

    const __m512i zero = _mm512_setzero_si512();
    const __m512i sgn16 = _mm512_set1_epi16((short)0x8000);   
    /* One accumulator set: lane pairs [rows 0,1 | rows 2,3] of the ymm
     * twin ride as [127:0]=ymm(p=0), [383:256]=ymm(p=1); lanes 1,3
     * hold rows 1,3 (the inserti128 halves). */
    __m512i max8, min8, sum16, cen16;
    {
        __m256i y0v = _mm256_undefined_si256(), y1v = y0v;
        for (int p = 0; p < 2; p++) {
            __m128i u0 = _mm_cvtsi32_si128(
                ld4(srcU + (size_t)(y0 + 2 * p) * stride + x0));
            __m128i u1 = _mm_cvtsi32_si128(
                ld4(srcU + (size_t)(y0 + 2 * p + 1) * stride + x0));
            __m128i v0 = _mm_cvtsi32_si128(
                ld4(srcV + (size_t)(y0 + 2 * p) * stride + x0));
            __m128i v1 = _mm_cvtsi32_si128(
                ld4(srcV + (size_t)(y0 + 2 * p + 1) * stride + x0));
            __m128i r0 = _mm_unpacklo_epi32(u0, v0);   /* row 2p   [u|v] */
            __m128i r1 = _mm_unpacklo_epi32(u1, v1);   /* row 2p+1 [u|v] */
            __m256i yv = _mm256_inserti128_si256(
                _mm256_castsi128_si256(r0), r1, 1);
            if (p == 0) y0v = yv; else y1v = yv;
        }
        __m512i c8 = _mm512_inserti64x4(
            _mm512_castsi256_si512(y0v), y1v, 1);
        max8 = c8;
        min8 = c8;
        sum16 = zero;
        cen16 = _mm512_unpacklo_epi8(c8, zero);
    }

    for (int t = 0; t < 12; t++) {
        const uint8_t *spU =
            srcU + (size_t)(y0 + tapDy[t]) * stride + x0 + tapDx[t];
        const uint8_t *spV =
            srcV + (size_t)(y0 + tapDy[t]) * stride + x0 + tapDx[t];
        int thr = tapThr[t], dAdj = tapDAdj[t], wgt = tapW[t];
        __m512i thr16 = _mm512_set1_epi16((short)thr);
        __m512i wgt16 = _mm512_set1_epi16((short)wgt);
        __m256i y0v = _mm256_undefined_si256(), y1v = y0v;
        for (int p = 0; p < 2; p++) {
            __m128i u0 = _mm_cvtsi32_si128(
                ld4(spU + (size_t)(2 * p) * stride));
            __m128i u1 = _mm_cvtsi32_si128(
                ld4(spU + (size_t)(2 * p + 1) * stride));
            __m128i v0 = _mm_cvtsi32_si128(
                ld4(spV + (size_t)(2 * p) * stride));
            __m128i v1 = _mm_cvtsi32_si128(
                ld4(spV + (size_t)(2 * p + 1) * stride));
            __m128i r0 = _mm_unpacklo_epi32(u0, v0);
            __m128i r1 = _mm_unpacklo_epi32(u1, v1);
            __m256i yv = _mm256_inserti128_si256(
                _mm256_castsi128_si256(r0), r1, 1);
            if (p == 0) y0v = yv; else y1v = yv;
        }
        __m512i p8 = _mm512_inserti64x4(
            _mm512_castsi256_si512(y0v), y1v, 1);
        max8 = _mm512_max_epu8(max8, p8);
        min8 = _mm512_min_epu8(min8, p8);
        if (!thr) continue;
        __m512i p16 = _mm512_unpacklo_epi8(p8, zero);
        __m512i diff = _mm512_sub_epi16(p16, cen16);
        /* vpabsw + vptestmw/vpsubw mask (see the AVX-512 luma core) */
        __mmask32 negm = _mm512_test_epi16_mask(diff, sgn16);
        __m512i a = _mm512_abs_epi16(diff);
        __m512i as = _mm512_srli_epi16(a, dAdj);
        __m512i ct = _mm512_sub_epi16(thr16, as);
        ct = _mm512_min_epi16(ct, a);
        ct = _mm512_max_epi16(ct, zero);
        __m512i cts = _mm512_mask_sub_epi16(ct, negm, zero, ct);
        cts = _mm512_mullo_epi16(cts, wgt16);
        sum16 = _mm512_add_epi16(sum16, cts);
    }

    /* out = x + ((8 + sum - (sum<0)) >> 4), clipped to [min,max] */
    {
        __m512i neg = _mm512_srai_epi16(sum16, 15);
        __m512i one = _mm512_and_si512(neg, _mm512_set1_epi16(1));
        __m512i val = _mm512_add_epi16(_mm512_sub_epi16(sum16, one),
                                        _mm512_set1_epi16(8));
        __m512i out = _mm512_add_epi16(cen16, _mm512_srai_epi16(val, 4));
        out = _mm512_min_epi16(out, _mm512_unpacklo_epi8(max8, zero));
        out = _mm512_max_epi16(out, _mm512_unpacklo_epi8(min8, zero));
        __m512i pk = _mm512_packus_epi16(out, out);
        /* imm-indexed extracts (compile-time constants) */
        {
            __m128i lane;
            lane = _mm512_extracti32x4_epi32(pk, 0);
            st4(dstU + (size_t)(y0) * stride + x0,
                _mm_cvtsi128_si32(lane));
            st4(dstV + (size_t)(y0) * stride + x0,
                _mm_cvtsi128_si32(_mm_srli_si128(lane, 4)));
            lane = _mm512_extracti32x4_epi32(pk, 1);
            st4(dstU + (size_t)(y0 + 1) * stride + x0,
                _mm_cvtsi128_si32(lane));
            st4(dstV + (size_t)(y0 + 1) * stride + x0,
                _mm_cvtsi128_si32(_mm_srli_si128(lane, 4)));
            lane = _mm512_extracti32x4_epi32(pk, 2);
            st4(dstU + (size_t)(y0 + 2) * stride + x0,
                _mm_cvtsi128_si32(lane));
            st4(dstV + (size_t)(y0 + 2) * stride + x0,
                _mm_cvtsi128_si32(_mm_srli_si128(lane, 4)));
            lane = _mm512_extracti32x4_epi32(pk, 3);
            st4(dstU + (size_t)(y0 + 3) * stride + x0,
                _mm_cvtsi128_si32(lane));
            st4(dstV + (size_t)(y0 + 3) * stride + x0,
                _mm_cvtsi128_si32(_mm_srli_si128(lane, 4)));
        }
    }
}

/* SSE2 CDEF for 420 chroma: 4x4 blocks of U and V packed into one
 * 8-lane vector (identical filter params, identical geometry). */
static void cdef_filter_uv_interior_sse(av1dec_t *d, int r, int c,
                                         int priStr, int secStr,
                                         int damping, int dir) {
    av1_seq_t *s = &d->seq;
    int coeffShift = d->seq.bit_depth - 8;
    int subX = s->subsampling_x, subY = s->subsampling_y;
    int x0 = (c * AV1_MI_SIZE) >> subX;
    int y0 = (r * AV1_MI_SIZE) >> subY;
    int stride = d->c_stride;
    const uint8_t *srcU = d->cur[1], *srcV = d->cur[2];
    uint8_t *dstU = d->cdef_p[1], *dstV = d->cdef_p[2];

    const cdef_taps_t *tp_ =
        cdef_get_taps(priStr, secStr, damping, dir, coeffShift);
    const int8_t *tapDy = tp_->dy, *tapDx = tp_->dx;
    const int *tapW = tp_->w, *tapThr = tp_->thr, *tapDAdj = tp_->dAdj;
    const int ntaps = 12;

    const __m128i zero = _mm_setzero_si128();
    __m128i max8[4], min8[4], sum16[4], cen16[4];
    for (int i = 0; i < 4; i++) {
        __m128i u8 = _mm_cvtsi32_si128(
            ld4(srcU + (size_t)(y0 + i) * stride + x0));
        __m128i v8 = _mm_cvtsi32_si128(
            ld4(srcV + (size_t)(y0 + i) * stride + x0));
        __m128i c8 = _mm_unpacklo_epi32(u8, v8);   /* [u0..u3, v0..v3] */
        max8[i] = c8;
        min8[i] = c8;
        sum16[i] = zero;
        cen16[i] = _mm_unpacklo_epi8(c8, zero);
    }

    for (int t = 0; t < ntaps; t++) {
        const uint8_t *spU =
            srcU + (size_t)(y0 + tapDy[t]) * stride + x0 + tapDx[t];
        const uint8_t *spV =
            srcV + (size_t)(y0 + tapDy[t]) * stride + x0 + tapDx[t];
        int thr = tapThr[t], dAdj = tapDAdj[t], wgt = tapW[t];
        __m128i thr16 = _mm_set1_epi16((short)thr);
        __m128i wgt16 = _mm_set1_epi16((short)wgt);
        for (int i = 0; i < 4; i++) {
            __m128i u8 = _mm_cvtsi32_si128(ld4(spU + (size_t)i * stride));
            __m128i v8 = _mm_cvtsi32_si128(ld4(spV + (size_t)i * stride));
            __m128i p8 = _mm_unpacklo_epi32(u8, v8);
            max8[i] = _mm_max_epu8(max8[i], p8);
            min8[i] = _mm_min_epu8(min8[i], p8);
            if (!thr) continue;
            __m128i p16 = _mm_unpacklo_epi8(p8, zero);
            __m128i diff = _mm_sub_epi16(p16, cen16[i]);
            __m128i neg = _mm_srai_epi16(diff, 15);
            __m128i a = _mm_max_epi16(diff, _mm_sub_epi16(zero, diff));
            __m128i as = _mm_srli_epi16(a, dAdj);
            __m128i ct = _mm_sub_epi16(thr16, as);
            ct = _mm_min_epi16(ct, a);
            ct = _mm_max_epi16(ct, zero);
            __m128i cts = _mm_sub_epi16(_mm_xor_si128(ct, neg), neg);
            cts = _mm_mullo_epi16(cts, wgt16);
            sum16[i] = _mm_add_epi16(sum16[i], cts);
        }
    }

    for (int i = 0; i < 4; i++) {
        __m128i sm = sum16[i];
        __m128i neg = _mm_srai_epi16(sm, 15);
        __m128i one = _mm_and_si128(neg, _mm_set1_epi16(1));
        __m128i val = _mm_add_epi16(_mm_sub_epi16(sm, one),
                                     _mm_set1_epi16(8));
        __m128i out = _mm_add_epi16(cen16[i], _mm_srai_epi16(val, 4));
        out = _mm_min_epi16(out, _mm_unpacklo_epi8(max8[i], zero));
        out = _mm_max_epi16(out, _mm_unpacklo_epi8(min8[i], zero));
        __m128i pk = _mm_packus_epi16(out, out);
        uint32_t uvp = (uint32_t)_mm_cvtsi128_si32(pk);
        uint32_t vvp = (uint32_t)_mm_cvtsi128_si32(
            _mm_srli_si128(pk, 4));
        st4(dstU + (size_t)(y0 + i) * stride + x0, (int)uvp);
        st4(dstV + (size_t)(y0 + i) * stride + x0, (int)vvp);
    }
}
#endif /* __SSE2__ */

/* Interior fast path, specialized on W x H (always_inline with literal
 * W/H so trip counts const-fold and rows vectorize). Bit-exact with the
 * edge path: all 12 taps in-bounds, same constrain/clip/min/max set. */
static inline __attribute__((always_inline)) void
cdef_filter_interior(av1dec_t *d, int plane, int r, int c, int priStr,
                     int secStr, int damping, int dir, int W, int H) {
    av1_seq_t *s = &d->seq;
    int subX = plane > 0 ? s->subsampling_x : 0;
    int subY = plane > 0 ? s->subsampling_y : 0;
    int coeffShift = d->seq.bit_depth - 8;
    /* DFD v6: the per-plane fold shift (the v6 luma block is a 4x4
     * fit block -- the W==4/H==4 specialization below it). */
    int pshI = av1_pfit(d, plane);
    int x0 = (c * AV1_MI_SIZE) >> (subX + pshI);
    int y0 = (r * AV1_MI_SIZE) >> (subY + pshI);
    int stride = plane ? d->c_stride : d->y_stride;
    const uint8_t *src = d->cur[plane];
    uint8_t *dst = d->cdef_p[plane];
    (void)coeffShift;

    /* Tap table (12 taps: k = 0..1, sign = -1/+1, one primary + two
     * secondary directions each). */
    const cdef_taps_t *tp_ =
        cdef_get_taps(priStr, secStr, damping, dir, coeffShift);
    const int8_t *tapDy = tp_->dy, *tapDx = tp_->dx;
    const int *tapW = tp_->w, *tapThr = tp_->thr, *tapDAdj = tp_->dAdj;
    const int ntaps = 12;

    int sum[H * W], mx[H * W], mn[H * W];
    for (int i = 0; i < H; i++) {
        const uint8_t *cr = src + (size_t)(y0 + i) * stride + x0;
        for (int j = 0; j < W; j++) {
            sum[i * W + j] = 0;
            mx[i * W + j] = cr[j];
            mn[i * W + j] = cr[j];
        }
    }
    for (int t = 0; t < ntaps; t++) {
        int dy = tapDy[t], dx = tapDx[t];
        const uint8_t *sp = src + (size_t)(y0 + dy) * stride + x0 + dx;
        if (tapThr[t] == 0) {
            for (int i = 0; i < H; i++) {
                const uint8_t *pr = sp + (size_t)i * stride;
                int *mi2 = &mn[i * W], *ma2 = &mx[i * W];
                for (int j = 0; j < W; j++) {
                    int p = pr[j];
                    if (p > ma2[j]) ma2[j] = p;
                    if (p < mi2[j]) mi2[j] = p;
                }
            }
        } else {
            int thr = tapThr[t], dAdj = tapDAdj[t], wgt = tapW[t];
            for (int i = 0; i < H; i++) {
                const uint8_t *pr = sp + (size_t)i * stride;
                const uint8_t *cr = src + (size_t)(y0 + i) * stride + x0;
                int *su = &sum[i * W], *mi2 = &mn[i * W], *ma2 = &mx[i * W];
                for (int j = 0; j < W; j++) {
                    int p = pr[j];
                    int diff = p - cr[j];
                    int a = diff < 0 ? -diff : diff;
                    int ct = thr - (a >> dAdj);
                    if (ct > a) ct = a;
                    if (ct < 0) ct = 0;
                    su[j] += wgt * (diff < 0 ? -ct : ct);
                    if (p > ma2[j]) ma2[j] = p;
                    if (p < mi2[j]) mi2[j] = p;
                }
            }
        }
    }
    for (int i = 0; i < H; i++) {
        uint8_t *dr = dst + (size_t)(y0 + i) * stride + x0;
        const uint8_t *cr = src + (size_t)(y0 + i) * stride + x0;
        for (int j = 0; j < W; j++) {
            int idx = i * W + j;
            int sm = sum[idx];
            int out = cr[j] + ((8 + sm - (sm < 0 ? 1 : 0)) >> 4);
            if (out < mn[idx]) out = mn[idx];
            if (out > mx[idx]) out = mx[idx];
            dr[j] = (uint8_t)out;
        }
    }
}

/* the plane-relative wrappers -- the interior kernels
 * now take explicit src/dst/stride/x0/y0 so the padded-window edge path
 * can run them on a 16x16 scratch without pointer swapping.  Same
 * values the old bodies computed themselves. */
static void cdef_filter_interior_sse8(av1dec_t *d, int plane, int r, int c,
                                      int priStr, int secStr, int damping,
                                      int dir) {
    int subX = plane > 0 ? d->seq.subsampling_x : 0;
    int subY = plane > 0 ? d->seq.subsampling_y : 0;
    int x0 = (c * AV1_MI_SIZE) >> subX;
    int y0 = (r * AV1_MI_SIZE) >> subY;
    int stride = plane ? d->c_stride : d->y_stride;
    cdef_filter_interior_sse8_core(d, plane, d->cur[plane],
                                   d->cdef_p[plane], stride, x0, y0,
                                   priStr, secStr, damping, dir);
}
static void cdef_filter_interior_avx8(av1dec_t *d, int plane, int r, int c,
                                      int priStr, int secStr, int damping,
                                      int dir) {
    int subX = plane > 0 ? d->seq.subsampling_x : 0;
    int subY = plane > 0 ? d->seq.subsampling_y : 0;
    int x0 = (c * AV1_MI_SIZE) >> subX;
    int y0 = (r * AV1_MI_SIZE) >> subY;
    int stride = plane ? d->c_stride : d->y_stride;
    cdef_filter_interior_avx8_core(d, plane, d->cur[plane],
                                   d->cdef_p[plane], stride, x0, y0,
                                   priStr, secStr, damping, dir);
}
static void cdef_filter_interior_avx512(av1dec_t *d, int plane, int r,
                                        int c, int priStr, int secStr,
                                        int damping, int dir) {
    int subX = plane > 0 ? d->seq.subsampling_x : 0;
    int subY = plane > 0 ? d->seq.subsampling_y : 0;
    int x0 = (c * AV1_MI_SIZE) >> subX;
    int y0 = (r * AV1_MI_SIZE) >> subY;
    int stride = plane ? d->c_stride : d->y_stride;
    cdef_filter_interior_avx512_core(d, plane, d->cur[plane],
                                     d->cdef_p[plane], stride, x0, y0,
                                     priStr, secStr, damping, dir);
}

/* the PADDED-WINDOW EDGE PATH for luma 8x8 blocks.
 * The old path ran the fully scalar 12-tap loop with four bounds
 * checks per tap per pixel (~1,900 cycles/block; 106k edge blocks on
 *
 * The filter reads a 12x12 neighbourhood (the 8x8 block plus a
 * 2-pixel border).  We copy that neighbourhood into a 16x16 scratch
 * with the frame-edge cells CLAMPED, run the same interior SIMD
 * kernel on the scratch (all 64 pixels), copy the 8x8 result out, and
 * then recompute ONLY the pixels whose taps can leave the frame -- the
 * <=2-pixel band along the frame edge -- with the exact scalar loop.
 * For every other pixel all 12 taps are in-bounds, so the clamped
 * cells are never read and the SIMD result is bit-identical to the
 * scalar loop.  The recomputed band is <=16 pixels for an edge block
 * (28 for a corner) instead of 64.
 *
 * BIT-EXACTNESS: the window's in-frame cells are copied verbatim; the
 * clamped cells are read only by the band pixels, whose results are
 * overwritten by the exact scalar loop (the same loop as before,
 * including its skip-OOB-tap semantics). */
static void cdef_filter_edge_luma(av1dec_t *d, int r, int c,
                                  int priStr, int secStr, int damping,
                                  int dir, int x0, int y0,
                                  int maxX, int maxY, int stride,
                                  const uint8_t *src, uint8_t *dst) {
    __attribute__((aligned(64))) uint8_t win[16 * 16];
    __attribute__((aligned(64))) uint8_t tmp[8 * 16];
    const int WS = 16;
    (void)r; (void)c;
    for (int dy = -2; dy < 10; dy++) {
        int sy = y0 + dy;
        if (sy < 0) sy = 0;
        else if (sy > maxY) sy = maxY;
        const uint8_t *srow = src + (size_t)sy * stride;
        /* the 12x12 neighbourhood occupies window rows/cols 0..11;
         * the block's top-left pixel sits at window (2,2) */
        uint8_t *wrow = win + (size_t)(dy + 2) * WS;
        int sx = x0 - 2;
        if (sx >= 0 && sx + 12 <= maxX + 1) {
            memcpy(wrow, srow + sx, 12);
        } else {
            for (int dx = 0; dx < 12; dx++) {
                int cx = sx + dx;
                if (cx < 0) cx = 0;
                else if (cx > maxX) cx = maxX;
                wrow[dx] = srow[cx];
            }
        }
    }
    const uint8_t *wsrc = win + 2 * WS + 2;
    if (cdef_have_avx512())
        cdef_filter_interior_avx512_core(d, 0, wsrc, tmp, WS, 0, 0,
                                         priStr, secStr, damping, dir);
    else if (cdef_have_avx2())
        cdef_filter_interior_avx8_core(d, 0, wsrc, tmp, WS, 0, 0,
                                       priStr, secStr, damping, dir);
    else
        cdef_filter_interior_sse8_core(d, 0, wsrc, tmp, WS, 0, 0,
                                       priStr, secStr, damping, dir);
    for (int i = 0; i < 8; i++)
        memcpy(dst + (size_t)(y0 + i) * stride + x0, tmp + i * WS, 8);

    const cdef_taps_t *tp_ = cdef_get_taps(priStr, secStr, damping, dir,
                                           d->seq.bit_depth - 8);
    const int8_t *tapDy = tp_->dy, *tapDx = tp_->dx;
    const int *tapW = tp_->w, *tapThr = tp_->thr, *tapDAdj = tp_->dAdj;

#ifdef BRAN_EDGE_CHECK
    if (getenv("BRAN_EDGE_CHECK")) {
        for (int i = 0; i < 8; i++)
            for (int j = 0; j < 8; j++) {
                int py = y0 + i, px = x0 + j;
                int sum = 0;
                int x = src[(size_t)py * stride + px];
                int mx = x, mn = x;
                for (int t = 0; t < 12; t++) {
                    int qy = py + tapDy[t], qx = px + tapDx[t];
                    if (qx < 0 || qx > maxX || qy < 0 || qy > maxY) continue;
                    int p = src[(size_t)qy * stride + qx];
                    if (tapThr[t]) {
                        int diff = p - x;
                        int a = diff < 0 ? -diff : diff;
                        int ct = tapThr[t] - (a >> tapDAdj[t]);
                        if (ct > a) ct = a;
                        if (ct < 0) ct = 0;
                        sum += tapW[t] * (diff < 0 ? -ct : ct);
                    }
                    if (p > mx) mx = p;
                    if (p < mn) mn = p;
                }
                int ref = (uint8_t)av1_clip(x + ((8 + sum - (sum < 0)) >> 4), mn, mx);
                int got = dst[(size_t)py * stride + px];
                if (ref != got)
                    fprintf(stderr, "EDGEDIFF x0=%d y0=%d i=%d j=%d ref=%d got=%d\n",
                            x0, y0, i, j, ref, got);
            }
    }
#endif

    /* exact fix-up band: the pixels whose 12-tap window can leave the
     * frame (the clamped cells would otherwise contribute).  This is
     * the old scalar loop, verbatim. */
    for (int i = 0; i < 8; i++) {
        int py = y0 + i;
        int pyEdge = (py < 2 || py > maxY - 2);
        for (int j = 0; j < 8; j++) {
            int px = x0 + j;
            if (!pyEdge && px >= 2 && px <= maxX - 2) continue;
            int sum = 0;
            int x = src[(size_t)py * stride + px];
            int mx = x, mn = x;
            for (int t = 0; t < 12; t++) {
                int qy = py + tapDy[t], qx = px + tapDx[t];
                if (qx < 0 || qx > maxX || qy < 0 || qy > maxY) continue;
                int p = src[(size_t)qy * stride + qx];
                if (tapThr[t]) {
                    int diff = p - x;
                    int a = diff < 0 ? -diff : diff;
                    int ct = tapThr[t] - (a >> tapDAdj[t]);
                    if (ct > a) ct = a;
                    if (ct < 0) ct = 0;
                    sum += tapW[t] * (diff < 0 ? -ct : ct);
                }
                if (p > mx) mx = p;
                if (p < mn) mn = p;
            }
            dst[(size_t)py * stride + px] =
                (uint8_t)av1_clip(x + ((8 + sum - (sum < 0)) >> 4), mn, mx);
        }
    }
}

/* CDEF filter (7.15.3)
 *
 * Optimized (bit-exact) form: the 12 tap offsets (2 primary x 2 signs,
 * 8 secondary x 2 signs x 2 dirOffsets), their weights, thresholds and
 * per-threshold damping adjustments are all CONSTANT within one 8x8
 * block -- precompute them once and run a flat 12-tap loop per pixel.
 * For blocks at least 2 samples from every frame edge all taps are
 * in-bounds, so the per-tap bounds checks drop out entirely. The
 * accumulate order differs from the nested-loop original, but integer
 * addition commutes: the accumulated SUM, the MIN/MAX set and the
 * final clip are identical (verified against the original output). */
static void cdef_filter_block(av1dec_t *d, int plane, int r, int c,
                              int priStr, int secStr, int damping, int dir) {
    av1_seq_t *s = &d->seq;
    int subX = plane > 0 ? s->subsampling_x : 0;
    int subY = plane > 0 ? s->subsampling_y : 0;
    int coeffShift = d->seq.bit_depth - 8;
    /* DFD v6: per-plane fold shift -- the luma block runs 4x4 on the
     * fit plane (same kernels as the chroma-sized path), the chroma
     * planes run native 4x4/4x4 at coded dims (unchanged). */
    int pshB = av1_pfit(d, plane);
    int x0 = (c * AV1_MI_SIZE) >> (subX + pshB);
    int y0 = (r * AV1_MI_SIZE) >> (subY + pshB);
    int w = 8 >> (subX + pshB);
    int h = 8 >> (subY + pshB);
    int stride = plane ? d->c_stride : d->y_stride;
    uint8_t *src = d->cur[plane];
    uint8_t *dst = d->cdef_p[plane];
    int maxX = ((d->mi.mi_cols * AV1_MI_SIZE) >> (subX + pshB)) - 1;
    int maxY = ((d->mi.mi_rows * AV1_MI_SIZE) >> (subY + pshB)) - 1;

    /* Both strengths zero: every cdef_constrain() returns 0, so
     * sum == 0 and dst == clip(x, min, max) == x (x is uint8 and is
     * its own min/max seed). dst already holds the verbatim copy made
     * by cdef_block() -- the filter is the identity here. */
    if (priStr == 0 && secStr == 0) return;

    /* Tap table (12 taps). Tap order matches the original loops:
     * k = 0..1, sign = -1,+1: primary tap (dir,k)*sign, then the two
     * secondary directions (dir-2)&7, (dir+2)&7 (dirOff -2, +2). */
    const cdef_taps_t *tp_ =
        cdef_get_taps(priStr, secStr, damping, dir, coeffShift);
    const int8_t *tapDy = tp_->dy, *tapDx = tp_->dx;
    const int *tapW = tp_->w, *tapThr = tp_->thr, *tapDAdj = tp_->dAdj;
    const int ntaps = 12;

    int interior = (x0 - 2 >= 0) && (y0 - 2 >= 0) &&
                   (x0 + w + 1 <= maxX) && (y0 + h + 1 <= maxY);

    if (interior) {
        /* Fast path: all taps in-bounds. AVX-512 first, AVX2
         * next, SSE2 twin (x86-64 baseline), scalar specializations as
         * fallback for exotic geometry. */
#ifdef BRAN_CDEF_SSE2
        if (w == 8 && h == 8) {
            if (cdef_have_avx512())
                cdef_filter_interior_avx512(d, plane, r, c, priStr, secStr,
                                            damping, dir);
            else if (cdef_have_avx2())
                cdef_filter_interior_avx8(d, plane, r, c, priStr, secStr,
                                          damping, dir);
            else
                cdef_filter_interior_sse8(d, plane, r, c, priStr, secStr,
                                          damping, dir);
            return;
        }
#endif
        if (w == 8 && h == 8)
            cdef_filter_interior(d, plane, r, c, priStr, secStr, damping,
                                 dir, 8, 8);
        else if (w == 4 && h == 4)
            cdef_filter_interior(d, plane, r, c, priStr, secStr, damping,
                                 dir, 4, 4);
        else {
            /* generic fallback (only for exotic subsampling) */
            int sum[8 * 8], mx[8 * 8], mn[8 * 8];
            for (int i = 0; i < h; i++) {
                const uint8_t *cr = src + (size_t)(y0 + i) * stride + x0;
                for (int j = 0; j < w; j++) {
                    sum[i * 8 + j] = 0;
                    mx[i * 8 + j] = cr[j];
                    mn[i * 8 + j] = cr[j];
                }
            }
            for (int t = 0; t < ntaps; t++) {
                int dy = tapDy[t], dx = tapDx[t];
                const uint8_t *sp =
                    src + (size_t)(y0 + dy) * stride + x0 + dx;
                int thr = tapThr[t], dAdj = tapDAdj[t], wgt = tapW[t];
                for (int i = 0; i < h; i++) {
                    const uint8_t *pr = sp + (size_t)i * stride;
                    const uint8_t *cr =
                        src + (size_t)(y0 + i) * stride + x0;
                    int *su = &sum[i * 8], *mi2 = &mn[i * 8],
                        *ma2 = &mx[i * 8];
                    for (int j = 0; j < w; j++) {
                        int p = pr[j];
                        if (thr) {
                            int diff = p - cr[j];
                            int a = diff < 0 ? -diff : diff;
                            int ct = thr - (a >> dAdj);
                            if (ct > a) ct = a;
                            if (ct < 0) ct = 0;
                            su[j] += wgt * (diff < 0 ? -ct : ct);
                        }
                        if (p > ma2[j]) ma2[j] = p;
                        if (p < mi2[j]) mi2[j] = p;
                    }
                }
            }
            for (int i = 0; i < h; i++) {
                uint8_t *dr = dst + (size_t)(y0 + i) * stride + x0;
                const uint8_t *cr = src + (size_t)(y0 + i) * stride + x0;
                for (int j = 0; j < w; j++) {
                    int idx = i * 8 + j;
                    int sm = sum[idx];
                    int out = cr[j] + ((8 + sm - (sm < 0 ? 1 : 0)) >> 4);
                    if (out < mn[idx]) out = mn[idx];
                    if (out > mx[idx]) out = mx[idx];
                    dr[j] = (uint8_t)out;
                }
            }
        }
        return;
    }

#ifdef BRAN_CDEF_SSE2
    /* luma 8x8 edge blocks run the padded-window SIMD path. */
    if (plane == 0 && w == 8 && h == 8) {
        cdef_filter_edge_luma(d, r, c, priStr, secStr, damping, dir,
                              x0, y0, maxX, maxY, stride, src, dst);
        return;
    }
#endif
    /* Edge path: per-tap bounds checks, spec-literal (unchanged
     * semantics; flat tap loop instead of nested k/sign loops). */
    for (int i = 0; i < h; i++) {
        for (int j = 0; j < w; j++) {
            int sum = 0;
            int x = src[(size_t)(y0 + i) * stride + x0 + j];
            int max = x, min = x;
            for (int t = 0; t < ntaps; t++) {
                int py = y0 + i + tapDy[t];
                int px = x0 + j + tapDx[t];
                if (px < 0 || px > maxX || py < 0 || py > maxY) continue;
                int p = src[(size_t)py * stride + px];
                if (tapThr[t]) {
                    int diff = p - x;
                    int a = diff < 0 ? -diff : diff;
                    int ct = tapThr[t] - (a >> tapDAdj[t]);
                    if (ct > a) ct = a;
                    if (ct < 0) ct = 0;
                    sum += tapW[t] * (diff < 0 ? -ct : ct);
                }
                if (p > max) max = p;
                if (p < min) min = p;
            }
            dst[(size_t)(y0 + i) * stride + x0 + j] =
                (uint8_t)av1_clip(x + ((8 + sum - (sum < 0)) >> 4), min, max);
        }
    }
}

/* CDEF block process (7.15.1) */
/* Merged copy for a RUN of consecutive copy-only 8x8 CDEF blocks
 * (idx < 0, or idx >= 0 with the 4-mi skip set). The byte ranges are
 * exactly those of nBlocks consecutive cdef_block(..., -1) calls --
 * luma rows [4r, 4r+8) x [4c0, 4c0 + 8*nBlocks), chroma the subsampled
 * same -- merged into one wide memcpy per row. Bit-identical output,
 * far less per-call overhead. */
static void cdef_copy_run(av1dec_t *d, int r, int c0, int nBlocks) {
    av1_seq_t *s = &d->seq;
    int ystride = d->y_stride, cstride = d->c_stride;
    int startY = r * AV1_MI_SIZE;
    int endY = startY + AV1_MI_SIZE * 2;
    int startX = c0 * AV1_MI_SIZE;
    int endX = startX + AV1_MI_SIZE * 2 * (nBlocks - 1) +
               AV1_MI_SIZE * 2;   /* = startX + 8*nBlocks */
    /* DFD v6: the LUMA copy runs on the fit plane (the block run
     * halves with it); the CHROMA copies stay native (the native
     * coords above). */
    int pshR = av1_pfit(d, 0);
    int startYf = startY >> pshR;
    int endYf = startYf + ((AV1_MI_SIZE * 2) >> pshR);
    int startXf = startX >> pshR;
    int endXf = startXf
        + (((AV1_MI_SIZE * 2) >> pshR) * nBlocks);
    for (int y = startYf; y < endYf; y++)
        sx_copy(d->cdef_p[0] + (size_t)y * ystride + startXf,
                  d->cur[0] + (size_t)y * ystride + startXf,
                  endXf - startXf);
    if (d->planes > 1) {
        int sy = s->subsampling_y, sx = s->subsampling_x;
        int cy0 = startY >> sy, cx0 = startX >> sx;
        int ch = (endY >> sy) - cy0, cw = (endX >> sx) - cx0;
        for (int y = 0; y < ch; y++) {
            sx_copy(d->cdef_p[1] + (size_t)(cy0 + y) * cstride + cx0,
                      d->cur[1] + (size_t)(cy0 + y) * cstride + cx0,
                      cw);
            sx_copy(d->cdef_p[2] + (size_t)(cy0 + y) * cstride + cx0,
                      d->cur[2] + (size_t)(cy0 + y) * cstride + cx0,
                      cw);
        }
    }
}

static void cdef_block_dv(av1dec_t *d, int r, int c, int idx, int yDir,
                          int var);
static void cdef_block(av1dec_t *d, int r, int c, int idx) {
    av1_mi_grid_t *g = &d->mi;
    av1_seq_t *s = &d->seq;
    int startY = r * AV1_MI_SIZE;
    int endY = startY + AV1_MI_SIZE * 2;
    int startX = c * AV1_MI_SIZE;
    int endX = startX + AV1_MI_SIZE * 2;
    /* DFD v6: the LUMA copies/dims use the fit geometry (the block
     * is 4x4 on the fit plane); the CHROMA derivations below keep
     * the NATIVE coords (the chroma plane is native under v6). */
    int pshK = av1_pfit(d, 0);
    int startYf = startY >> pshK;
    int endYf = startYf + ((AV1_MI_SIZE * 2) >> pshK);
    int startXf = startX >> pshK;
    int endXf = startXf + ((AV1_MI_SIZE * 2) >> pshK);
    int ystride = d->y_stride, cstride = d->c_stride;
    /* Row-wise copy (bit-identical to the per-pixel loop; memcpy
     * vectorizes). g_cdef must cover the full frame: LR and the final
     * plane swap consume it even for blocks whose filter is the
     * identity.
     *
     * Copy elision: when the filter actually RUNS it writes the full
     * block (both the interior SSE/scalar paths and the edge path loop
     * over every pixel of the block), which covers every byte the copy
     * would have written -- so the copy is performed only when the
     * corresponding filter is the identity (both strengths zero, its
     * documented early-return) or the block is copy-only (idx<0 / 4-mi
     * skip set). The written bytes are identical in every case. */
    if (idx == -1) {
        /* S380 (v1.0.2 AV1 round): the identity copies run sx_copy's
         * exact-width ladder instead of libc memcpy -- the widths here
         * are runtime values (8/4) the compiler cannot constant-fold,
         * so every row was a real call; sx_copy inlines to one move.
         * Same bytes, same stores. (v1.0.4-reship: an out-of-line
         * 32B ymm twin was measured here and REVERTED -- min-wall
         * A/B said +0.9-1.1% on the 4K window; the per-row call and
         * ladder cost more than the halved store count at these row
         * widths. The 16B inline ladder stays.) (DFD v6: the fit
         * geometry vars.) */
        for (int y = startYf; y < endYf; y++)
            sx_copy(d->cdef_p[0] + (size_t)y * ystride + startXf,
                      d->cur[0] + (size_t)y * ystride + startXf,
                      endXf - startXf);
        if (d->planes > 1) {
            int sy = s->subsampling_y, sx = s->subsampling_x;
            int cy0 = startY >> sy, cx0 = startX >> sx;
            int ch = (endY >> sy) - cy0, cw = (endX >> sx) - cx0;
            for (int y = 0; y < ch; y++) {
                sx_copy(d->cdef_p[1] + (size_t)(cy0 + y) * cstride + cx0,
                        d->cur[1] + (size_t)(cy0 + y) * cstride + cx0, cw);
                sx_copy(d->cdef_p[2] + (size_t)(cy0 + y) * cstride + cx0,
                        d->cur[2] + (size_t)(cy0 + y) * cstride + cx0, cw);
            }
        }
        return;
    }

    int coeffShift = d->seq.bit_depth - 8;
    size_t midx = (size_t)r * g->mi_stride + c;
    int skip = g->skips[midx] && g->skips[midx + 1] &&
               g->skips[(size_t)(r + 1) * g->mi_stride + c] &&
               g->skips[(size_t)(r + 1) * g->mi_stride + c + 1];
    if (skip) {
        for (int y = startYf; y < endYf; y++)
            sx_copy(d->cdef_p[0] + (size_t)y * ystride + startXf,
                      d->cur[0] + (size_t)y * ystride + startXf,
                      endXf - startXf);
        if (d->planes > 1) {
            int sy = s->subsampling_y, sx = s->subsampling_x;
            int cy0 = startY >> sy, cx0 = startX >> sx;
            int ch = (endY >> sy) - cy0, cw = (endX >> sx) - cx0;
            for (int y = 0; y < ch; y++) {
                sx_copy(d->cdef_p[1] + (size_t)(cy0 + y) * cstride + cx0,
                        d->cur[1] + (size_t)(cy0 + y) * cstride + cx0, cw);
                sx_copy(d->cdef_p[2] + (size_t)(cy0 + y) * cstride + cx0,
                        d->cur[2] + (size_t)(cy0 + y) * cstride + cx0, cw);
            }
        }
        return;
    }

    int yPriRaw = d->fr.cdef_y_pri[idx];
    int uvPriRaw = (d->planes > 1) ? d->fr.cdef_uv_pri[idx] : 0;
    int yDir = 0, var = 0;
    /* The direction search feeds priStr (dir + var scaling) for luma,
     * and -- via cdef_uv_dir[yDir] -- the CHROMA direction, which is
     * used whenever uv priStr != 0 even if the luma strength is 0.
     * Skip only when neither plane needs it. DFD v7: with the luma
     * filter OFF the search's only consumer is the chroma direction
     * -- skip it when the chroma primary strength is zero too. */
    if ((yPriRaw && !av1_lf_luma_off(d)) || uvPriRaw) {
#if defined(__x86_64__) || defined(_M_X64)
        if (cdef_have_avx512())
            cdef_direction_avx512(d, r, c, &yDir, &var);
        else if (cdef_have_avx2())
            cdef_direction_avx2(d, r, c, &yDir, &var);
        else
#endif
            cdef_direction(d, r, c, &yDir, &var);
    }
    cdef_block_dv(d, r, c, idx, yDir, var);
}

/* the filtered-block body of cdef_block with the
 * direction (yDir, var) already decided.  cdef_row decides it for two
 * adjacent blocks at once (cdef_direction_*_x2) when both need the
 * search; everything below depends only on this block's own idx, yDir
 * and var, so the output is the sequential one. */
static void cdef_block_dv(av1dec_t *d, int r, int c, int idx, int yDir,
                          int var) {
    av1_seq_t *s = &d->seq;
    int startY = r * AV1_MI_SIZE;
    int endY = startY + AV1_MI_SIZE * 2;
    int startX = c * AV1_MI_SIZE;
    int endX = startX + AV1_MI_SIZE * 2;
    /* DFD v6: the luma identity copy uses the fit geometry; the
     * chroma parts below keep the native coords. */
    int pshD = av1_pfit(d, 0);
    int startYf = startY >> pshD;
    int endYf = startYf + ((AV1_MI_SIZE * 2) >> pshD);
    int startXf = startX >> pshD;
    int endXf = startXf + ((AV1_MI_SIZE * 2) >> pshD);
    int ystride = d->y_stride, cstride = d->c_stride;
    int coeffShift = d->seq.bit_depth - 8;
    int yPriRaw = d->fr.cdef_y_pri[idx];
    int uvPriRaw = (d->planes > 1) ? d->fr.cdef_uv_pri[idx] : 0;

    int priStr = yPriRaw << coeffShift;
    int secStr = d->fr.cdef_y_sec[idx] << coeffShift;
    int dir = (priStr == 0) ? 0 : yDir;
    int varStr = (var >> 6) ?
        (av1_floor_log2i((uint32_t)(var >> 6)) < 12
             ? av1_floor_log2i((uint32_t)(var >> 6)) : 12) : 0;
    priStr = var ? ((priStr * (4 + varStr) + 8) >> 4) : 0;
    int damping = d->fr.cdef_damping + coeffShift;
    if (priStr == 0 && secStr == 0) {
        /* luma filter is the identity: keep the verbatim copy (S380:
         * sx_copy's exact-width ladder, not a libc call per row;
         * DFD v6: the fit geometry vars) */
        for (int y = startYf; y < endYf; y++)
            sx_copy_x(d->cdef_p[0] + (size_t)y * ystride + startXf,
                    d->cur[0] + (size_t)y * ystride + startXf,
                    endXf - startXf);
    } else if (av1_lf_luma_off(d)) {
        /* DFD v7 (the eleventh round): the luma CDEF is OFF on the
         * chroma-only filter lane -- the identity copy stands in for
         * the filter (the luma plane keeps the folded approximation
         * tier; the direction search above still ran when the CHROMA
         * needed it, feeding cdef_uv_dir). */
        for (int y = startYf; y < endYf; y++)
            sx_copy_x(d->cdef_p[0] + (size_t)y * ystride + startXf,
                    d->cur[0] + (size_t)y * ystride + startXf,
                    endXf - startXf);
    } else {
        cdef_filter_block(d, 0, r, c, priStr, secStr, damping, dir);
    }

    if (d->planes == 1) return;
    priStr = d->fr.cdef_uv_pri[idx] << coeffShift;
    secStr = d->fr.cdef_uv_sec[idx] << coeffShift;
    dir = (priStr == 0) ? 0
         : cdef_uv_dir[s->subsampling_x][s->subsampling_y][yDir];
    damping = d->fr.cdef_damping + coeffShift - 1;
    if (priStr == 0 && secStr == 0) {
        /* chroma filter is the identity: keep the verbatim copy */
        int sy = s->subsampling_y, sx = s->subsampling_x;
        int cy0 = startY >> sy, cx0 = startX >> sx;
        int ch = (endY >> sy) - cy0, cw = (endX >> sx) - cx0;
        for (int y = 0; y < ch; y++) {
            sx_copy_x(d->cdef_p[1] + (size_t)(cy0 + y) * cstride + cx0,
                    d->cur[1] + (size_t)(cy0 + y) * cstride + cx0,
                    cw);
            sx_copy_x(d->cdef_p[2] + (size_t)(cy0 + y) * cstride + cx0,
                    d->cur[2] + (size_t)(cy0 + y) * cstride + cx0,
                    cw);
        }
        return;
    }
#ifdef BRAN_CDEF_SSE2
    /* 420 chroma, both planes interior (same geometry): one packed
     * 8-lane pass covers U and V with their shared filter params. */
    if (s->subsampling_x == 1 && s->subsampling_y == 1) {
        int cx0 = (c * AV1_MI_SIZE) >> 1, cy0 = (r * AV1_MI_SIZE) >> 1;
        int maxX = ((d->mi.mi_cols * AV1_MI_SIZE) >> 1) - 1;
        int maxY = ((d->mi.mi_rows * AV1_MI_SIZE) >> 1) - 1;
        int interior = (cx0 - 2 >= 0) && (cy0 - 2 >= 0) &&
                       (cx0 + 4 + 1 <= maxX) && (cy0 + 4 + 1 <= maxY);
        if (interior) {
            if (cdef_have_avx512() && cdef_uv_avx2_enabled())
                cdef_filter_uv_interior_avx512(d, r, c, priStr, secStr,
                                               damping, dir);
            else if (cdef_have_avx2() && cdef_uv_avx2_enabled())
                cdef_filter_uv_interior_avx2(d, r, c, priStr, secStr,
                                             damping, dir);
            else
                cdef_filter_uv_interior_sse(d, r, c, priStr, secStr, damping,
                                            dir);
            return;
        }
    }
#endif
    cdef_filter_block(d, 1, r, c, priStr, secStr, damping, dir);
    cdef_filter_block(d, 2, r, c, priStr, secStr, damping, dir);
}

/* ------------------------------------------------------------------ */
/* Loop restoration (7.17)                                             */
/* ------------------------------------------------------------------ */
/* Constants (spec 5.x constants table):
 *   FILTER_BITS=7, SGRPROJ_PRJ_BITS=7, SGRPROJ_RST_BITS=4,
 *   SGRPROJ_MTABLE_BITS=20, SGRPROJ_RECIP_BITS=12, SGRPROJ_SGR_BITS=8.
 * InterRound0/InterRound1 with isCompound=0 are 3 and 11 (7.11.3.2). */
static const int lr_sgr_params[16][4] = {
    { 2, 12, 1, 4 }, { 2, 15, 1, 6 }, { 2, 18, 1, 8 }, { 2, 21, 1, 9 },
    { 2, 24, 1, 10 }, { 2, 29, 1, 11 }, { 2, 36, 1, 12 }, { 2, 45, 1, 13 },
    { 2, 56, 1, 14 }, { 2, 68, 1, 15 }, { 0, 0, 1, 5 }, { 0, 0, 1, 8 },
    { 0, 0, 1, 11 }, { 0, 0, 1, 14 }, { 2, 30, 0, 0 }, { 2, 75, 0, 0 }
};

/* LrFrame scratch (full plane, same layout as d->cur).
 * R28: PER-DECODER now (d->lrbuf[3] + d->lrbuf_cap_y/c, av1_internal.h)
 * -- the old d->lrbuf[3] global was realloc'd and stripe-written by
 * every LR user with no cross-decoder coordination: the thumbnail
 * hunt's sync lr_filter_frame raced the live foundry's banded-board
 * LR staging (a realloc freed the buffers under the pool's feet --
 * the heap-corruption crash class; and the two users' stripes
 * cross-contaminated -- corrupt landings persisting to the next
 * keyframe). Every site below carries the owning av1dec_t*. */

/* Per-rect scratch (grown on demand, THREAD lifetime).
 * _Thread_local: LR stripes run concurrently on the LF pool since
 * the stripe-band decomposition -- every rect's scratch is private
 * to the calling thread, so the persistent pool workers each grow
 * their own copies once and reuse them (same pattern as the cdef
 * taps memo + lr_pad below).
 *
 * R28 OWNERSHIP REWRITE (the free-all class, ROOT fix): the r26..r27
 * form kept every grown pointer in a GLOBAL registry that ANY
 * decoder's destroy freed (av1_lf_scratch_free_all) after "draining"
 * foreign threads -- first by an unbounded wait, then (r27/r28) by a
 * bounded one that "freed anyway". That design is unsound at the
 * root: a destroy cannot atomically quiesce threads it does not own.
 * Under load the drain either spun for seconds per destroy (every
 * seek-grind / thumbnail destroy stalls: the seek-spam hang class)
 * or freed under a live rect -- the use-after-free whose box-sum
 * rubble smashed the heap (the open-time and seek crash classes; a
 * calm-run drain-timeout witness proved the bound fires even with
 * no storm at all). Ownership is now PER THREAD: every grown pointer
 * is chained on its growing thread's list and freed by that thread's
 * EXIT destructor (FlsAlloc on Windows -- the callback fires for raw
 * CreateThread lanes too; pthread_key_create on POSIX). The lanes
 * are joined + respawned on every player seek, so the respawn leak
 * the global registry was built to close (~12MB per seek) is still
 * closed -- at lane exit, by the right owner -- and decoder destroys
 * no longer touch LR scratch AT ALL, so the thumbnail hunt's
 * destroys can never race the live session's rects. There is nothing
 * to drain: no global registry, no locks, no epoch, no in-flight
 * count, no free-all. */
static _Thread_local int16_t *lr_inter;   /* Wiener intermediate */
static _Thread_local size_t lr_inter_cap;
static _Thread_local int32_t *lr_A, *lr_B;  /* box filter A/B */
static _Thread_local int32_t *lr_P, *lr_Q; /* horizontal strip sums */
static _Thread_local size_t lr_A_cap, lr_B_cap, lr_P_cap, lr_Q_cap;
static _Thread_local int32_t *lr_flt[2];  /* box filter outputs F */
static _Thread_local size_t lr_flt_cap[2];
static _Thread_local uint8_t *lr_pad;    /* padded row (wiener avx2) */
static _Thread_local int lr_pad_cap;

/* ---- the per-thread ownership chain (see the block comment above) --
 * one node per grown pointer; the chain HEAD lives in the thread-exit
 * slot itself (FlsSetValue / pthread_setspecific), so the exit
 * callback never has to touch this thread's TLS. The chain is private
 * to its thread: append/replace are lock-free by construction. */
typedef struct lr_own_node {
    void *p;
    struct lr_own_node *next;
} lr_own_node_t;

#ifdef _WIN32
static volatile LONG g_lr_own_state;   /* 0=uninit 1=initializing 2=ready */
static DWORD g_lr_own_fls = FLS_OUT_OF_INDEXES;
static VOID CALLBACK lr_own_exit(PVOID v) {
    lr_own_node_t *n = (lr_own_node_t *)v;
    while (n) { lr_own_node_t *nx = n->next; free(n->p); free(n); n = nx; }
}
static lr_own_node_t *lr_own_head(void) {
    if (g_lr_own_state != 2) {
        if (InterlockedCompareExchange(&g_lr_own_state, 1, 0) == 0) {
            /* one FLS index for the whole process; the callback runs
             * at THIS thread's exit (works for raw CreateThread lanes:
             * FLS teardown is kernel32-level, not CRT-level). On the
             * (never-seen) FlsAlloc failure the chain head stays NULL
             * and scratch simply re-grows per realloc: a leak, never
             * a correctness fault. */
            g_lr_own_fls = FlsAlloc(lr_own_exit);
            InterlockedExchange(&g_lr_own_state, 2);
        } else {
            while (g_lr_own_state != 2) Sleep(0);
        }
    }
    return (lr_own_node_t *)FlsGetValue(g_lr_own_fls);
}
static void lr_own_set_head(lr_own_node_t *n) {
    FlsSetValue(g_lr_own_fls, n);
}
#else
static pthread_key_t g_lr_own_key;
static pthread_once_t g_lr_own_once = PTHREAD_ONCE_INIT;
static void lr_own_exit(void *v) {
    lr_own_node_t *n = (lr_own_node_t *)v;
    while (n) { lr_own_node_t *nx = n->next; free(n->p); free(n); n = nx; }
}
static void lr_own_key_init(void) { pthread_key_create(&g_lr_own_key, lr_own_exit); }
static lr_own_node_t *lr_own_head(void) {
    pthread_once(&g_lr_own_once, lr_own_key_init);
    return (lr_own_node_t *)pthread_getspecific(g_lr_own_key);
}
static void lr_own_set_head(lr_own_node_t *n) {
    pthread_setspecific(g_lr_own_key, n);
}
#endif

/* census only (telemetry; carries no synchronization semantics) */
static volatile long g_lr_own_nodes;

/* register a (re)grown pointer against THIS thread. oldp==NULL: first
 * grow of the slot (append a node). oldp!=NULL: realloc moved it --
 * swap the node's pointer in place. The chain is private to this
 * thread, so there is nothing to lock and nobody to race. */
static void lr_own_track(void *oldp, void *newp) {
    lr_own_node_t *ch = lr_own_head();
    if (oldp) {
        for (lr_own_node_t *n = ch; n; n = n->next) {
            if (n->p == oldp) { n->p = newp; return; }
        }
        /* oldp not on this thread's chain (a foreign pointer): fall
         * through and still register newp so the exit sweep frees
         * what this thread grew */
    }
    lr_own_node_t *n = (lr_own_node_t *)malloc(sizeof *n);
    if (!n) return;   /* node starvation: a leak, never a crash */
    n->p = newp;
    n->next = ch;
    lr_own_set_head(n);
    __sync_fetch_and_add(&g_lr_own_nodes, 1);
}

static int lr_grow_i16(int16_t **p, size_t *cap, size_t need) {
    if (need <= *cap) return 0;
    int16_t *np = (int16_t *)realloc(*p, need * sizeof(int16_t));
    if (!np) return -1;
    lr_own_track(*p, np);
    *p = np; *cap = need;
    return 0;
}
static int lr_grow_i32(int32_t **p, size_t *cap, size_t need) {
    if (need <= *cap) return 0;
    int32_t *np = (int32_t *)realloc(*p, need * sizeof(int32_t));
    if (!np) return -1;
    lr_own_track(*p, np);
    *p = np; *cap = need;
    return 0;
}

/* Source sample access (spec 7.17.6): samples inside the current stripe
 * come from UpscaledCdefFrame, samples above/below the stripe come from
 * UpscaledCurrFrame (deblocked, pre-CDEF), clamped to 2 rows outside the
 * stripe and to the plane extents. */
typedef struct {
    const uint8_t *cdef;      /* UpscaledCdefFrame[plane] */
    const uint8_t *curr;      /* UpscaledCurrFrame[plane] */
    int stride;
    int planeW, planeH;       /* Round2(UpscaledWidth,subX), Round2(FrameHeight,subY) */
    int stripeStartY, stripeEndY;   /* current stripe rows (plane units) */
} lr_src_t;

static inline int lr_source(const lr_src_t *S, int x, int y) {
    if (x < 0) x = 0;
    else if (x > S->planeW - 1) x = S->planeW - 1;
    if (y < 0) y = 0;
    else if (y > S->planeH - 1) y = S->planeH - 1;
    if (y < S->stripeStartY) {
        if (y < S->stripeStartY - 2) y = S->stripeStartY - 2;
        return S->curr[(size_t)y * S->stride + x];
    }
    if (y > S->stripeEndY) {
        if (y > S->stripeEndY + 2) y = S->stripeEndY + 2;
        return S->curr[(size_t)y * S->stride + x];
    }
    return S->cdef[(size_t)y * S->stride + x];
}

/* Wiener filter for one rectangle (spec 7.17.4). wtaps[0]=vfilter taps,
 * wtaps[1]=hfilter taps (LrWiener[plane][uRow][uCol][pass]). */
static void lr_wiener_rect(const lr_src_t *S, int x, int y, int w, int h,
                           const int8_t wtaps[2][3], uint8_t *dst,
                           int dstride) {
    int vfilter[7], hfilter[7];
    for (int pass = 0; pass < 2; pass++) {
        int *f = pass ? hfilter : vfilter;
        f[3] = 128;
        for (int i = 0; i < 3; i++) {
            int c = wtaps[pass][i];
            f[i] = c;
            f[6 - i] = c;
            f[3] -= 2 * c;
        }
    }
    /* bitDepth 8: offset = 1<<(8+7-3-1) = 2048, limit = (1<<13)-1 = 8191 */
    const int offset = 1 << (8 + 7 - 3 - 1);
    const int limit = (1 << (8 + 1 + 7 - 3)) - 1;
    if (lr_grow_i16(&lr_inter, &lr_inter_cap,
                    (size_t)(h + 6) * (size_t)w))
        return;
    /* horizontal pass: intermediate (h+6) rows; reads rows y-3 .. y+h+2 */
    for (int r = 0; r < h + 6; r++) {
        int16_t *out = &lr_inter[(size_t)r * w];
        for (int c = 0; c < w; c++) {
            int s = 0;
            for (int t = 0; t < 7; t++)
                s += hfilter[t] * lr_source(S, x + c + t - 3, y + r - 3);
            int v = av1_round2(s, 3);
            if (v < -offset) v = -offset;
            else if (v > limit - offset) v = limit - offset;
            out[c] = (int16_t)v;
        }
    }
    /* vertical pass */
    for (int r = 0; r < h; r++) {
        uint8_t *drow = dst + (size_t)(y + r) * dstride + x;
        for (int c = 0; c < w; c++) {
            int s = 0;
            for (int t = 0; t < 7; t++)
                s += vfilter[t] * lr_inter[(size_t)(r + t) * w + c];
            drow[c] = (uint8_t)av1_clip_pix8(av1_round2(s, 11));
        }
    }
}

#if defined(__x86_64__) || defined(_M_X64)
/* AVX2 wiener twin (spec 7.17.4), bit-exact by construction:
 *  - Horizontal: the scalar code called lr_source() per (x+c+t-3, y+r-3)
 *    sample -- 7 clamped loads per output. Here, per source ROW the
 *    y-logic (global planeH clamp, then stripe split with the +/-2
 *    clamp) is row-constant, and the x-clamp only touches the first/last
 *    3 columns; so a padded row buffer of exactly lr_source values is
 *    materialized per row (memcpy interior + <= 6 scalar edge bytes),
 *    then the 7-tap runs over it in 8-lane int32 arithmetic (7 widening
 *    loads from the L1-hot pad, mullo+add -- the same sum, reassociated
 *    across independent integer ops, exact).
 *  - round2(s,3) then clamp [-2048, 6143]: identical constants as the
 *    scalar twin (bitdepth 8); packs to the same int16 intermediates.
 *  - Vertical: same 7-tap in 8-lane int32 over the identical int16
 *    intermediate rows, round2(s,11) + clip_pix8 == packus after
 *    [0,255] clamp. Scalar tails for w%8 columns.
 * Rides the BRAN_NO_AVX2LR toggle; non-AVX2 falls back automatically. */
static int lr_have_avx2(void) {
    static _Thread_local int cached = -1;   /* pool-thread safe */
    if (cached < 0) {
        cached = __builtin_cpu_supports("avx2") ? 1 : 0;
        if (cached && getenv("BRAN_NO_AVX2LR")) cached = 0;
    }
    return cached;
}

__attribute__((target("avx2")))
static void lr_wiener_rect_avx2(const lr_src_t *S, int x, int y, int w, int h,
                                const int8_t wtaps[2][3], uint8_t *dst,
                                int dstride) {
    int vfilter[7], hfilter[7];
    for (int pass = 0; pass < 2; pass++) {
        int *f = pass ? hfilter : vfilter;
        f[3] = 128;
        for (int i = 0; i < 3; i++) {
            int c = wtaps[pass][i];
            f[i] = c;
            f[6 - i] = c;
            f[3] -= 2 * c;
        }
    }
    const int offset = 1 << (8 + 7 - 3 - 1);
    const int limit = (1 << (8 + 1 + 7 - 3)) - 1;
    if (lr_grow_i16(&lr_inter, &lr_inter_cap,
                    (size_t)(h + 6) * (size_t)w))
        return;

    /* int32 tap broadcast vectors (mullo_epi32 lanes) */
    __m256i fvh[7];
    for (int t = 0; t < 7; t++)
        fvh[t] = _mm256_set1_epi32(hfilter[t]);

    /* padded row: columns x-3 .. x+w+2 as EXACT lr_source values */
    uint8_t *pad = NULL;
    if (lr_pad_cap < w + 8) {
        int want = w + 64;
        uint8_t *np = (uint8_t *)realloc(lr_pad, (size_t)want);
        if (!np) return;
        lr_own_track(lr_pad, np);
        lr_pad = np;
        lr_pad_cap = want;
    }
    pad = lr_pad;

    for (int r = 0; r < h + 6; r++) {
        /* row-constant source selection, replicating lr_source's order:
         * x is NOT clamped here (per-column below); y clamps run first
         * in lr_source only because x was already clamped there -- the
         * VALUES are identical since the clamps are independent. */
        int sy = y + r - 3;
        if (sy < 0) sy = 0;
        else if (sy > S->planeH - 1) sy = S->planeH - 1;
        const uint8_t *rowp;
        if (sy < S->stripeStartY) {
            if (sy < S->stripeStartY - 2) sy = S->stripeStartY - 2;
            rowp = S->curr;
        } else if (sy > S->stripeEndY) {
            if (sy > S->stripeEndY + 2) sy = S->stripeEndY + 2;
            rowp = S->curr;
        } else {
            rowp = S->cdef;
        }
        rowp += (size_t)sy * S->stride;
        /* x-clamped pad build: interior memcpy, scalar edges */
        if (x >= 3 && x + w + 2 < S->planeW) {
            memcpy(pad + 3, rowp + x, (size_t)w);
            pad[0] = rowp[x - 3];
            pad[1] = rowp[x - 2];
            pad[2] = rowp[x - 1];
            pad[3 + w] = rowp[x + w];
            pad[3 + w + 1] = rowp[x + w + 1];
            pad[3 + w + 2] = rowp[x + w + 2];
        } else {
            for (int k = 0; k < w + 6; k++) {
                int sx = x - 3 + k;
                if (sx < 0) sx = 0;
                else if (sx > S->planeW - 1) sx = S->planeW - 1;
                pad[k] = rowp[sx];
            }
        }
        int16_t *out = &lr_inter[(size_t)r * w];
        int c = 0;
        for (; c + 8 <= w; c += 8) {
            __m256i acc = _mm256_setzero_si256();
            for (int t = 0; t < 7; t++) {
                __m128i b = _mm_loadl_epi64(
                    (const __m128i *)&pad[c + t]);
                acc = _mm256_add_epi32(acc,
                    _mm256_mullo_epi32(
                        _mm256_cvtepu16_epi32(_mm_cvtepu8_epi16(b)),
                        fvh[t]));
            }
            /* round2(acc, 3) then clamp [-offset, limit-offset] */
            acc = _mm256_srai_epi32(
                _mm256_add_epi32(acc, _mm256_set1_epi32(1 << 2)), 3);
            acc = _mm256_max_epi32(acc, _mm256_set1_epi32(-offset));
            acc = _mm256_min_epi32(acc, _mm256_set1_epi32(limit - offset));
            __m256i p = _mm256_permute4x64_epi64(
                _mm256_packs_epi32(acc, acc), 0xD8);
            _mm_storeu_si128((__m128i *)&out[c],
                             _mm256_castsi256_si128(p));
        }
        for (; c < w; c++) {
            int s = 0;
            for (int t = 0; t < 7; t++)
                s += hfilter[t] * pad[c + t];
            int v = av1_round2(s, 3);
            if (v < -offset) v = -offset;
            else if (v > limit - offset) v = limit - offset;
            out[c] = (int16_t)v;
        }
    }
    /* vertical pass: 8-lane int32 over int16 intermediates */
    {
        __m256i fvv[7];
        for (int t = 0; t < 7; t++)
            fvv[t] = _mm256_set1_epi32(vfilter[t]);
        const __m256i lo = _mm256_setzero_si256();
        const __m256i hi = _mm256_set1_epi32(255);
        for (int r = 0; r < h; r++) {
            uint8_t *drow = dst + (size_t)(y + r) * dstride + x;
            int c = 0;
            for (; c + 8 <= w; c += 8) {
                __m256i acc = _mm256_setzero_si256();
                for (int t = 0; t < 7; t++) {
                    __m128i row = _mm_loadu_si128(
                        (const __m128i *)&lr_inter[(size_t)(r + t) * w + c]);
                    acc = _mm256_add_epi32(acc,
                        _mm256_mullo_epi32(
                            _mm256_cvtepi16_epi32(row), fvv[t]));
                }
                /* round2(acc, 11) + clip_pix8 */
                acc = _mm256_srai_epi32(
                    _mm256_add_epi32(acc, _mm256_set1_epi32(1 << 10)), 11);
                acc = _mm256_max_epi32(acc, lo);
                acc = _mm256_min_epi32(acc, hi);
                __m256i p16 = _mm256_permute4x64_epi64(
                    _mm256_packus_epi32(acc, acc), 0xD8);
                __m128i b8 = _mm_packus_epi16(
                    _mm256_castsi256_si128(p16),
                    _mm256_castsi256_si128(p16));
                _mm_storel_epi64((__m128i *)&drow[c], b8);
            }
            for (; c < w; c++) {
                int s = 0;
                for (int t = 0; t < 7; t++)
                    s += vfilter[t] * lr_inter[(size_t)(r + t) * w + c];
                drow[c] = (uint8_t)av1_clip_pix8(av1_round2(s, 11));
            }
        }
    }
}
#endif /* x86-64 */

/* /a2 = f(z) LUT (z >= 0; entry 255 covers z >= 255).
 * Literals generated from the exact in-tree formula
 *   z==0 -> 1;  z<255 -> ((z<<8)+(z>>1))/(z+1);  z>=255 -> 256
 * (integer division replaced by a table load: same values, no div). */
static const uint16_t lr_sgr_a2_lut[258] = {   /* +2 pad: the AVX2 gather reads a dword at lut+2z (z<=255 touches lut[256]) */
    1, 128, 171, 192, 205, 213, 219, 224, 228, 230, 233, 235,
    236, 238, 239, 240, 241, 242, 243, 243, 244, 244, 245, 245,
    246, 246, 247, 247, 247, 247, 248, 248, 248, 248, 249, 249,
    249, 249, 249, 250, 250, 250, 250, 250, 250, 250, 251, 251,
    251, 251, 251, 251, 251, 251, 251, 251, 252, 252, 252, 252,
    252, 252, 252, 252, 252, 252, 252, 252, 252, 252, 252, 252,
    252, 253, 253, 253, 253, 253, 253, 253, 253, 253, 253, 253,
    253, 253, 253, 253, 253, 253, 253, 253, 253, 253, 253, 253,
    253, 253, 253, 253, 253, 253, 254, 254, 254, 254, 254, 254,
    254, 254, 254, 254, 254, 254, 254, 254, 254, 254, 254, 254,
    254, 254, 254, 254, 254, 254, 254, 254, 254, 254, 254, 254,
    254, 254, 254, 254, 254, 254, 254, 254, 254, 254, 254, 254,
    254, 254, 254, 254, 254, 254, 254, 254, 254, 254, 254, 254,
    254, 254, 254, 254, 254, 254, 254, 254, 254, 254, 254, 254,
    254, 254, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255,
    255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255,
    255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255,
    255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255,
    255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255,
    255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255,
    255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255,
    255, 255, 255, 256,
    256, 256,   /* pad lanes (masked out) */
};

#if defined(__x86_64__) || defined(__i386__)
/* /AVX2 SGR twins gate (F pass + projection). */
static int lr_sgr_avx2_ok(void) {
    static _Thread_local int cached = -1;
    if (cached < 0) {
        cached = __builtin_cpu_supports("avx2") ? 1 : 0;
        if (cached && getenv && getenv("BRAN_NO_AVX2SGR")) cached = 0;
    }
    return cached;
}

/* /one 8-wide F row (pass/parity weight shapes; identical
 * per-element integer sequence to the scalar 3x3 loop). */
__attribute__((target("avx2")))
static void lr_f_row_avx2(const int32_t *Ac, const int32_t *Bc, int AW,
                          int pass, int i, const uint8_t *srcrow,
                          int32_t *Frow, int w, int shift) {
    const int32_t *Au = Ac - AW, *Ad = Ac + AW;
    const int32_t *Bu = Bc - AW, *Bd = Bc + AW;
    const __m256i rnd = _mm256_set1_epi32(1 << (4 + shift - 1));
    for (int j = 0; j + 8 <= w; j += 8) {
        __m256i a, b;
        if (pass != 0) {
            /* a = 4*(C+U+D+CL+CR) + 3*(UL+UR+DL+DR) */
            __m256i c = _mm256_loadu_si256((const __m256i *)&Ac[j]);
            __m256i cl = _mm256_loadu_si256((const __m256i *)&Ac[j-1]);
            __m256i cr = _mm256_loadu_si256((const __m256i *)&Ac[j+1]);
            __m256i u = _mm256_loadu_si256((const __m256i *)&Au[j]);
            __m256i d = _mm256_loadu_si256((const __m256i *)&Ad[j]);
            __m256i ul = _mm256_loadu_si256((const __m256i *)&Au[j-1]);
            __m256i ur = _mm256_loadu_si256((const __m256i *)&Au[j+1]);
            __m256i dl = _mm256_loadu_si256((const __m256i *)&Ad[j-1]);
            __m256i dr = _mm256_loadu_si256((const __m256i *)&Ad[j+1]);
            __m256i cross = _mm256_add_epi32(
                _mm256_add_epi32(_mm256_add_epi32(c, u), d),
                _mm256_add_epi32(cl, cr));
            __m256i corn = _mm256_add_epi32(
                _mm256_add_epi32(ul, ur), _mm256_add_epi32(dl, dr));
            a = _mm256_add_epi32(_mm256_mullo_epi32(cross,
                                _mm256_set1_epi32(4)),
                                 _mm256_mullo_epi32(corn,
                                _mm256_set1_epi32(3)));
            c = _mm256_loadu_si256((const __m256i *)&Bc[j]);
            cl = _mm256_loadu_si256((const __m256i *)&Bc[j-1]);
            cr = _mm256_loadu_si256((const __m256i *)&Bc[j+1]);
            u = _mm256_loadu_si256((const __m256i *)&Bu[j]);
            d = _mm256_loadu_si256((const __m256i *)&Bd[j]);
            ul = _mm256_loadu_si256((const __m256i *)&Bu[j-1]);
            ur = _mm256_loadu_si256((const __m256i *)&Bu[j+1]);
            dl = _mm256_loadu_si256((const __m256i *)&Bd[j-1]);
            dr = _mm256_loadu_si256((const __m256i *)&Bd[j+1]);
            cross = _mm256_add_epi32(
                _mm256_add_epi32(_mm256_add_epi32(c, u), d),
                _mm256_add_epi32(cl, cr));
            corn = _mm256_add_epi32(
                _mm256_add_epi32(ul, ur), _mm256_add_epi32(dl, dr));
            b = _mm256_add_epi32(_mm256_mullo_epi32(cross,
                                _mm256_set1_epi32(4)),
                                 _mm256_mullo_epi32(corn,
                                _mm256_set1_epi32(3)));
        } else if (i & 1) {
            /* odd i: only the center (odd) row weighs: 6*C+5*(CL+CR) */
            __m256i c = _mm256_loadu_si256((const __m256i *)&Ac[j]);
            __m256i cl = _mm256_loadu_si256((const __m256i *)&Ac[j-1]);
            __m256i cr = _mm256_loadu_si256((const __m256i *)&Ac[j+1]);
            a = _mm256_add_epi32(
                _mm256_mullo_epi32(c, _mm256_set1_epi32(6)),
                _mm256_mullo_epi32(_mm256_add_epi32(cl, cr),
                                   _mm256_set1_epi32(5)));
            c = _mm256_loadu_si256((const __m256i *)&Bc[j]);
            cl = _mm256_loadu_si256((const __m256i *)&Bc[j-1]);
            cr = _mm256_loadu_si256((const __m256i *)&Bc[j+1]);
            b = _mm256_add_epi32(
                _mm256_mullo_epi32(c, _mm256_set1_epi32(6)),
                _mm256_mullo_epi32(_mm256_add_epi32(cl, cr),
                                   _mm256_set1_epi32(5)));
        } else {
            /* even i: only the odd neighbours: 6*(U+D)+5*(corners) */
            __m256i u = _mm256_loadu_si256((const __m256i *)&Au[j]);
            __m256i d = _mm256_loadu_si256((const __m256i *)&Ad[j]);
            __m256i ul = _mm256_loadu_si256((const __m256i *)&Au[j-1]);
            __m256i ur = _mm256_loadu_si256((const __m256i *)&Au[j+1]);
            __m256i dl = _mm256_loadu_si256((const __m256i *)&Ad[j-1]);
            __m256i dr = _mm256_loadu_si256((const __m256i *)&Ad[j+1]);
            __m256i corn = _mm256_add_epi32(
                _mm256_add_epi32(ul, ur), _mm256_add_epi32(dl, dr));
            a = _mm256_add_epi32(
                _mm256_mullo_epi32(_mm256_add_epi32(u, d),
                                   _mm256_set1_epi32(6)),
                _mm256_mullo_epi32(corn, _mm256_set1_epi32(5)));
            u = _mm256_loadu_si256((const __m256i *)&Bu[j]);
            d = _mm256_loadu_si256((const __m256i *)&Bd[j]);
            ul = _mm256_loadu_si256((const __m256i *)&Bu[j-1]);
            ur = _mm256_loadu_si256((const __m256i *)&Bu[j+1]);
            dl = _mm256_loadu_si256((const __m256i *)&Bd[j-1]);
            dr = _mm256_loadu_si256((const __m256i *)&Bd[j+1]);
            corn = _mm256_add_epi32(
                _mm256_add_epi32(ul, ur), _mm256_add_epi32(dl, dr));
            b = _mm256_add_epi32(
                _mm256_mullo_epi32(_mm256_add_epi32(u, d),
                                   _mm256_set1_epi32(6)),
                _mm256_mullo_epi32(corn, _mm256_set1_epi32(5)));
        }
        __m256i sv = _mm256_cvtepu8_epi32(
            _mm_loadl_epi64((const __m128i *)&srcrow[j]));
        __m256i v = _mm256_add_epi32(_mm256_mullo_epi32(a, sv), b);
        v = _mm256_srai_epi32(_mm256_add_epi32(v, rnd), 4 + shift);
        _mm256_storeu_si256((__m256i *)&Frow[j], v);
    }
}
#endif

/* /8-wide AVX2 A/B build rows (see patch_v95_s26.py's
 * design note: i32-exact a*n/b*b, saturating-pre-compare z with the
 * LUT gather, i32-exact b2; scalar loop in lr_box_rect stays as
 * the BRAN_NO_AVX2SGR twin). Lane range [0, w+2) == scalar j=-1..w
 * (A/B index j+1). */
#if defined(__x86_64__) || defined(__i386__)
__attribute__((target("avx2")))
static void lr_ab_rows_avx2(int h, int w, int r, int pass, int s, int n,
                            int oneOverN, int prow0) {
    const int AW = w + 2;
    const int n2_ = w + 2;
    const int64_t pBig64 = ((int64_t)509 << 19) / (s > 0 ? s : 1) + 1;
    const int pBig = pBig64 > 0x7FFFFFF0LL ? 0x7FFFFFF0 : (int)pBig64;
    const __m256i vn = _mm256_set1_epi32(n);
    const __m256i vs = _mm256_set1_epi32(s);
    const __m256i vpb = _mm256_set1_epi32(pBig);
    const __m256i voneOverN = _mm256_set1_epi32(oneOverN);
    const __m256i vzd = _mm256_set1_epi32(1 << 19);
    const __m256i vbd = _mm256_set1_epi32(1 << 11);
    const __m256i v256 = _mm256_set1_epi32(256);
    for (int i = -1; i <= h; i++) {
        if (pass == 0 && !(i & 1)) continue;
        const int32_t *Qr0 = &lr_Q[(size_t)(i - prow0) * (w + 2)];
        const int32_t *Pr0 = &lr_P[(size_t)(i - prow0) * (w + 2)];
        int32_t *A = &lr_A[(size_t)(i + 1) * AW];
        int32_t *B = &lr_B[(size_t)(i + 1) * AW];
        int k = 0;
        for (; k + 8 <= n2_; k += 8) {
            __m256i a = _mm256_loadu_si256((const __m256i *)&Qr0[k]);
            __m256i b = _mm256_loadu_si256((const __m256i *)&Pr0[k]);
            for (int dy = -r; dy < 0; dy++) {
                a = _mm256_add_epi32(a, _mm256_loadu_si256(
                    (const __m256i *)&Qr0[(size_t)dy * (w + 2) + k]));
                b = _mm256_add_epi32(b, _mm256_loadu_si256(
                    (const __m256i *)&Pr0[(size_t)dy * (w + 2) + k]));
            }
            for (int dy = 1; dy <= r; dy++) {
                a = _mm256_add_epi32(a, _mm256_loadu_si256(
                    (const __m256i *)&Qr0[(size_t)dy * (w + 2) + k]));
                b = _mm256_add_epi32(b, _mm256_loadu_si256(
                    (const __m256i *)&Pr0[(size_t)dy * (w + 2) + k]));
            }
            __m256i p = _mm256_sub_epi32(_mm256_mullo_epi32(a, vn),
                                         _mm256_mullo_epi32(b, b));
            p = _mm256_max_epi32(p, _mm256_setzero_si256());
            __m256i bigM = _mm256_cmpgt_epi32(p, vpb);
            __m256i psafe = _mm256_min_epi32(p, vpb);
            __m256i z = _mm256_srai_epi32(_mm256_add_epi32(
                _mm256_mullo_epi32(psafe, vs), vzd), 20);
            __m256i a2 = _mm256_i32gather_epi32(
                (const int *)lr_sgr_a2_lut, z, 2);
            /* dword gather over a u16 table: keep the low half */
            a2 = _mm256_and_si256(a2, _mm256_set1_epi32(0xFFFF));
            a2 = _mm256_blendv_epi8(a2, v256, bigM);
            __m256i b2 = _mm256_mullo_epi32(
                _mm256_mullo_epi32(_mm256_sub_epi32(v256, a2), b),
                voneOverN);
            __m256i Bv = _mm256_srai_epi32(_mm256_add_epi32(b2, vbd), 12);
            _mm256_storeu_si256((__m256i *)&A[k], a2);
            _mm256_storeu_si256((__m256i *)&B[k], Bv);
        }
        for (int j = k - 1; j <= w; j++) {
            int aa = 0, bb = 0;
            for (int dy = -r; dy <= r; dy++) {
                aa += Qr0[(size_t)dy * (w + 2) + (j + 1)];
                bb += Pr0[(size_t)dy * (w + 2) + (j + 1)];
            }
            int64_t p = (int64_t)aa * n - (int64_t)bb * bb;
            if (p < 0) p = 0;
            int64_t z = (p * s + (1LL << 19)) >> 20;
            int a2 = lr_sgr_a2_lut[z >= 255 ? 255 : (int)z];
            int64_t b2 = (int64_t)(256 - a2) * bb * oneOverN;
            A[j + 1] = a2;
            B[j + 1] = (int)((b2 + (1 << 11)) >> 12);
        }
    }
}
#endif

/* /staged-window P/Q row build (v1.0.5 seek-speed round): the scalar
 * sliding recurrence P[j+1] = P[j] + cin - cout is serial in j; the
 * staged form computes each output directly -- P[p] = the (2r+1)-wide
 * window sum at row[p] -- so 8 outputs at once gather their windows
 * with unaligned loads and integer adds. Integer addition is
 * associative/commutative, so the sums are bit-identical to the
 * recurrence's running totals regardless of accumulation order.
 * row is staged so output p maps to scalar j = p-1 (the caller passes
 * &rrow[x-1-r]); outs == w+2. BRAN_NO_AVX2SGR keeps the scalar loop
 * below as the twin (the gate is shared with the A/B and F rows). */
#if defined(__x86_64__) || defined(__i386__)
__attribute__((target("avx2")))
static void lr_pq_row_avx2(const uint8_t *row, int outs, int r,
                           int32_t *P, int32_t *Q) {
    int p = 0;
    for (; p + 8 <= outs; p += 8) {
        /* the first window load is at &row[p] (P[p] reads
         * row[p .. p+2r]); each d shifts one sample right */
        __m256i accP = _mm256_setzero_si256();
        __m256i accQ = _mm256_setzero_si256();
        for (int d = 0; d <= 2 * r; d++) {
            __m256i v = _mm256_cvtepu8_epi32(
                _mm_loadl_epi64((const __m128i *)&row[p + d]));
            accP = _mm256_add_epi32(accP, v);
            accQ = _mm256_add_epi32(accQ, _mm256_mullo_epi32(v, v));
        }
        _mm256_storeu_si256((__m256i *)&P[p], accP);
        _mm256_storeu_si256((__m256i *)&Q[p], accQ);
    }
    /* scalar tail (outs % 8): the same staged window, no recurrence */
    for (; p < outs; p++) {
        int ps = 0, qs = 0;
        for (int d = 0; d <= 2 * r; d++) {
            int c = row[p + d];
            ps += c;
            qs += c * c;
        }
        P[p] = ps;
        Q[p] = qs;
    }
}
#endif

/* Box filter for one rectangle and one pass (spec 7.17.3).
 * Writes F (w*h) = Round2(a*src + b, SGR_BITS + shift - RST_BITS).
 * BitDepth 8: the Round2(a, 0)/Round2(b, 0) steps are identities. */
static void lr_box_rect(const lr_src_t *S, int x, int y, int w, int h,
                        int r, int eps, int pass, int32_t *F) {
    const int n = (2 * r + 1) * (2 * r + 1);
    const int64_t n2e = (int64_t)n * n * eps;
    const int s = (int)(((1LL << 20) + n2e / 2) / n2e);
    const int oneOverN = ((1 << 12) + n / 2) / n;
    const int AW = w + 2;

    /* A/B rows i = -1 .. h  (plane rows). Horizontal strip sums P/Q are
     * needed for rows i-r .. i+r, i.e. -1-r .. h+r. */
    const int prow0 = -1 - r, prow1 = h + r;
    const int prows = prow1 - prow0 + 1;
    if (lr_grow_i32(&lr_P, &lr_P_cap, (size_t)prows * (w + 2)) ||
        lr_grow_i32(&lr_Q, &lr_Q_cap, (size_t)prows * (w + 2)) ||
        lr_grow_i32(&lr_A, &lr_A_cap, (size_t)(h + 2) * (w + 2)) ||
        lr_grow_i32(&lr_B, &lr_B_cap, (size_t)(h + 2) * (w + 2)))
        return;

    /* P[i][j] = sum_{dx=-r..r} c(x+j+dx, y+i+dy_row)  (horizontal strip)
     * Q[i][j] = same over c*c.  j = -1 .. w.
     * Sliding: P[j] = P[j-1] + c(j+r) - c(j-1-r). */
    for (int i = prow0; i <= prow1; i++) {
        int32_t *P = &lr_P[(size_t)(i - prow0) * (w + 2)];
        int32_t *Q = &lr_Q[(size_t)(i - prow0) * (w + 2)];
        int ps = 0, qs = 0;
        /* /the Y/stripe resolution of lr_source is constant
         * for the whole row -- resolve once; interior X ranges skip
         * the per-element clamp entirely (same clamped coordinates,
         * same loads, fewer branches). */
        int ry = y + i;
        const uint8_t *rowbase;
        if (ry < 0) ry = 0;
        else if (ry > S->planeH - 1) ry = S->planeH - 1;
        if (ry < S->stripeStartY) {
            if (ry < S->stripeStartY - 2) ry = S->stripeStartY - 2;
            rowbase = S->curr;
        } else if (ry > S->stripeEndY) {
            if (ry > S->stripeEndY + 2) ry = S->stripeEndY + 2;
            rowbase = S->curr;
        } else {
            rowbase = S->cdef;
        }
        const uint8_t *rrow = rowbase + (size_t)ry * S->stride;
        int xLo = x - 1 - r, xHi = x + w + r;
        if (xLo >= 0 && xHi <= S->planeW - 1) {
            /* /the staged-window AVX2 build (bit-identical sums, no
             * serial recurrence); the scalar loop stays as the
             * BRAN_NO_AVX2SGR twin and for narrow rects. */
#if defined(__x86_64__) || defined(__i386__)
            if (lr_sgr_avx2_ok() && w + 2 >= 8) {
                lr_pq_row_avx2(&rrow[x - 1 - r], w + 2, r, P, Q);
            } else
#endif
            {
                for (int dx = -r; dx <= r; dx++) {
                    int c = rrow[x - 1 + dx];
                    ps += c;
                    qs += c * c;
                }
                P[0] = ps;   /* j = -1 */
                Q[0] = qs;
                for (int j = 0; j <= w; j++) {
                    int cin = rrow[x + j + r];
                    int cout = rrow[x + j - 1 - r];
                    ps += cin - cout;
                    qs += cin * cin - cout * cout;
                    P[j + 1] = ps;
                    Q[j + 1] = qs;
                }
            }
        } else {
            for (int dx = -r; dx <= r; dx++) {
                int cx = x - 1 + dx;
                cx = cx < 0 ? 0 : (cx > S->planeW - 1 ? S->planeW - 1 : cx);
                int c = rrow[cx];
                ps += c;
                qs += c * c;
            }
            P[0] = ps;   /* j = -1 */
            Q[0] = qs;
            for (int j = 0; j <= w; j++) {
                int ax = x + j + r;
                ax = ax < 0 ? 0 : (ax > S->planeW - 1 ? S->planeW - 1 : ax);
                int bx = x + j - 1 - r;
                bx = bx < 0 ? 0 : (bx > S->planeW - 1 ? S->planeW - 1 : bx);
                int cin = rrow[ax];
                int cout = rrow[bx];
                ps += cin - cout;
                qs += cin * cin - cout * cout;
                P[j + 1] = ps;
                Q[j + 1] = qs;
            }
        }
    }

    /* A[i][j], B[i][j] for i = -1 .. h, j = -1 .. w:
     * a = sum over the vertical window (rows i-r .. i+r) of Q rows,
     * b = same over P. Q array row k holds plane row prow0 + k, so the
     * base for plane row i is array row (i - prow0). */
#if defined(__x86_64__) || defined(__i386__)
    if (lr_sgr_avx2_ok() && w + 2 >= 8) {
        lr_ab_rows_avx2(h, w, r, pass, s, n, oneOverN, prow0);
    } else
#endif
    for (int i = -1; i <= h; i++) {
        /* pass 0: only odd rows are ever read with nonzero weight */
        if (pass == 0 && !(i & 1)) continue;
        const int32_t *Qr0 = &lr_Q[(size_t)(i - prow0) * (w + 2)];
        const int32_t *Pr0 = &lr_P[(size_t)(i - prow0) * (w + 2)];
        int32_t *A = &lr_A[(size_t)(i + 1) * AW];
        int32_t *B = &lr_B[(size_t)(i + 1) * AW];
        for (int j = -1; j <= w; j++) {
            int a = 0, b = 0;
            for (int dy = -r; dy <= r; dy++) {
                a += Qr0[(size_t)dy * (w + 2) + (j + 1)];
                b += Pr0[(size_t)dy * (w + 2) + (j + 1)];
            }
            int64_t p = (int64_t)a * n - (int64_t)b * b;
            if (p < 0) p = 0;
            int64_t z = (p * s + (1LL << 19)) >> 20;   /* Round2(p*s, 20) */
            /* /table lookup == the exact branch/div above */
            int a2 = lr_sgr_a2_lut[z >= 255 ? 255 : (int)z];
            int64_t b2 = (int64_t)(256 - a2) * b * oneOverN;
            A[j + 1] = a2;
            B[j + 1] = (int)((b2 + (1 << 11)) >> 12);   /* Round2(b2, 12) */
        }
    }

    /* F: 3x3 weighted combination (spec 7.17.3 step 2) */
#if defined(__x86_64__) || defined(__i386__)
    /* /AVX2 rows + the original scalar tail per row (w % 8);
     * the full scalar loop below stays as the twin. */
    if (lr_sgr_avx2_ok() && w >= 8) {
        for (int i = 0; i < h; i++) {
            const int shift = (pass == 0 && (i & 1)) ? 4 : 5;
            const uint8_t *srcrow =
                S->cdef + (size_t)(y + i) * S->stride + x;
            int32_t *Frow = &F[(size_t)i * w];
            lr_f_row_avx2(&lr_A[(size_t)(i + 1) * AW + 1],
                          &lr_B[(size_t)(i + 1) * AW + 1], AW, pass, i,
                          srcrow, Frow, w, shift);
            for (int j = w & ~7; j < w; j++) {
                int aa = 0, bb = 0;
                for (int dy = -1; dy <= 1; dy++) {
                    const int32_t *A =
                        &lr_A[(size_t)(i + dy + 1) * AW + j + 1];
                    const int32_t *B =
                        &lr_B[(size_t)(i + dy + 1) * AW + j + 1];
                    for (int dx = -1; dx <= 1; dx++) {
                        int weight;
                        if (pass == 0)
                            weight = ((i + dy) & 1) ? (dx == 0 ? 6 : 5) : 0;
                        else
                            weight = (dx == 0 || dy == 0) ? 4 : 3;
                        if (!weight) continue;
                        aa += weight * A[dx];
                        bb += weight * B[dx];
                    }
                }
                int vv = aa * srcrow[j] + bb;
                Frow[j] = av1_round2(vv, 8 + shift - 4);
            }
        }
        return;
    }
#endif
    for (int i = 0; i < h; i++) {
        const int shift = (pass == 0 && (i & 1)) ? 4 : 5;
        const uint8_t *srcrow = S->cdef + (size_t)(y + i) * S->stride + x;
        int32_t *Frow = &F[(size_t)i * w];
        for (int j = 0; j < w; j++) {
            int a = 0, b = 0;
            for (int dy = -1; dy <= 1; dy++) {
                const int32_t *A = &lr_A[(size_t)(i + dy + 1) * AW + j + 1];
                const int32_t *B = &lr_B[(size_t)(i + dy + 1) * AW + j + 1];
                for (int dx = -1; dx <= 1; dx++) {
                    int weight;
                    if (pass == 0)
                        weight = ((i + dy) & 1) ? (dx == 0 ? 6 : 5) : 0;
                    else
                        weight = (dx == 0 || dy == 0) ? 4 : 3;
                    if (!weight) continue;
                    a += weight * A[dx];
                    b += weight * B[dx];
                }
            }
            int v = a * srcrow[j] + b;
            Frow[j] = av1_round2(v, 8 + shift - 4);
        }
    }
}

/* /S24b2: 8-wide projection twin (u = src<<4; v = w1*u +
 * w0*(F0|u) + w2*(F1|u); Round2(v,11); clip; u8 store; identical i32
 * sequence; narrow packs->packus->permute4x64(0xD8), the in-tree MC
 * pattern). Scalar loop in lr_sgr_rect stays as the twin. */
#if defined(__x86_64__) || defined(__i386__)
__attribute__((target("avx2")))
static void lr_sgr_proj_avx2(const lr_src_t *S, int x, int y, int w, int h,
                             const int32_t *f0, const int32_t *f1,
                             int w0, int w1, int w2, int r0, int r1,
                             uint8_t *dst, int dstride) {
    const __m256i vw0 = _mm256_set1_epi32(w0);
    const __m256i vw1 = _mm256_set1_epi32(w1);
    const __m256i vw2 = _mm256_set1_epi32(w2);
    const __m256i rnd = _mm256_set1_epi32(1 << 10);
    const __m256i lo = _mm256_setzero_si256();
    const __m256i hi = _mm256_set1_epi32(255);
    for (int i = 0; i < h; i++) {
        const uint8_t *srow = S->cdef + (size_t)(y + i) * S->stride + x;
        uint8_t *drow = dst + (size_t)(y + i) * dstride + x;
        const int32_t *f0r = &f0[(size_t)i * w];
        const int32_t *f1r = &f1[(size_t)i * w];
        int j = 0;
        for (; j + 8 <= w; j += 8) {
            __m256i u = _mm256_slli_epi32(_mm256_cvtepu8_epi32(
                _mm_loadl_epi64((const __m128i *)&srow[j])), 4);
            __m256i v = _mm256_mullo_epi32(vw1, u);
            v = _mm256_add_epi32(v, _mm256_mullo_epi32(vw0,
                r0 ? _mm256_loadu_si256((const __m256i *)&f0r[j]) : u));
            v = _mm256_add_epi32(v, _mm256_mullo_epi32(vw2,
                r1 ? _mm256_loadu_si256((const __m256i *)&f1r[j]) : u));
            v = _mm256_srai_epi32(_mm256_add_epi32(v, rnd), 11);
            v = _mm256_max_epi32(_mm256_min_epi32(v, hi), lo);
            /* narrowing: permute BETWEEN the packs (256-bit packs do
             * not cross 128-bit lanes -- low bytes would hold
             * [v0..3, v0..3] otherwise; see the S24b2 fix2 note) */
            __m256i p = _mm256_packs_epi32(v, v);
            p = _mm256_permute4x64_epi64(p, 0xD8);
            p = _mm256_packus_epi16(p, p);
            _mm_storel_epi64((__m128i *)&drow[j],
                             _mm256_castsi256_si128(p));
        }
        for (; j < w; j++) {
            int u = srow[j] << 4;
            int v = w1 * u;
            v += r0 ? w0 * f0r[j] : w0 * u;
            v += r1 ? w2 * f1r[j] : w2 * u;
            drow[j] = (uint8_t)av1_clip_pix8(av1_round2(v, 4 + 7));
        }
    }
}
#endif

/* Self-guided restoration projection for one rectangle (spec 7.17.2) */
static void lr_sgr_rect(const lr_src_t *S, int x, int y, int w, int h,
                        int set, const int16_t xqd[2], uint8_t *dst,
                        int dstride) {
    const int r0 = lr_sgr_params[set][0], e0 = lr_sgr_params[set][1];
    const int r1 = lr_sgr_params[set][2], e1 = lr_sgr_params[set][3];
    if (lr_grow_i32(&lr_flt[0], &lr_flt_cap[0], (size_t)w * h) ||
        lr_grow_i32(&lr_flt[1], &lr_flt_cap[1], (size_t)w * h))
        return;
    if (r0) lr_box_rect(S, x, y, w, h, r0, e0, 0, lr_flt[0]);
    if (r1) lr_box_rect(S, x, y, w, h, r1, e1, 1, lr_flt[1]);
    const int w0 = xqd[0], w1 = xqd[1];
    const int w2 = (1 << 7) - w0 - w1;
#if defined(__x86_64__) || defined(__i386__)
    /* /S24b2: 8-wide projection twin (see the helper above). */
    if (lr_sgr_avx2_ok() && w >= 8) {
        lr_sgr_proj_avx2(S, x, y, w, h, lr_flt[0], lr_flt[1], w0, w1, w2,
                         r0, r1, dst, dstride);
        return;
    }
#endif
    for (int i = 0; i < h; i++) {
        const uint8_t *srow = S->cdef + (size_t)(y + i) * S->stride + x;
        uint8_t *drow = dst + (size_t)(y + i) * dstride + x;
        for (int j = 0; j < w; j++) {
            int u = srow[j] << 4;   /* SGRPROJ_RST_BITS */
            int v = w1 * u;
            v += r0 ? w0 * lr_flt[0][(size_t)i * w + j] : w0 * u;
            v += r1 ? w2 * lr_flt[1][(size_t)i * w + j] : w2 * u;
            drow[j] = (uint8_t)av1_clip_pix8(av1_round2(v, 4 + 7));
        }
    }
}

/* One stripe of one plane: walk the stripe's unit columns; inactive
 * (type 0) units either keep the caller's pre-copied bytes
 * (copy_inactive == 0, the fallback path) or memcpy their rect from
 * the CDEF frame here (copy_inactive == 1, the stripe-parallel path,
 * which has no pre-copy); active units filter their rect (wiener
 * AVX2/scalar or sgr -- each writes the FULL rect, which is what makes
 * the pre-copy skippable). Unit rects tile [0, planeW) exactly (the
 * last unit extends to the plane edge, spec 7.17.1), so the union of
 * copy-or-filter rects covers every byte of the stripe's rows. */
static void lr_stripe(av1dec_t *d, int plane, const uint8_t *cdefP,
                      const uint8_t *currP, uint8_t *dstP, int k,
                      int copy_inactive) {
    av1_frame_t *fr = &d->fr;
    const int subX = plane ? d->seq.subsampling_x : 0;
    const int subY = plane ? d->seq.subsampling_y : 0;
    /* DFD v6: the per-plane fold shift -- the luma LR runs at fit
     * geometry (units + stripes halve with the plane); the chroma
     * LR is native (pfit == 0). */
    const int lsh = av1_pfit(d, plane);
    const int unitSize = fr->lr_size[plane] >> lsh;
    const int planeW =
        (fr->upscaled_width + subX) >> (subX + lsh);
    const int planeH =
        (fr->frame_height + subY) >> (subY + lsh);
    const int unitRows = d->lr_unit_rows[plane];
    const int unitCols = d->lr_unit_cols[plane];
    const int stride = plane ? d->c_stride : d->y_stride;

    const int ssY = (-8 + 64 * k) >> (subY + lsh);   /* StripeStartY */
    if (ssY >= planeH) return;
    const int seY = ssY + (64 >> (subY + lsh)) - 1; /* StripeEndY */
    const int y0 = ssY > 0 ? ssY : 0;
    const int y1 = seY < planeH - 1 ? seY : planeH - 1;
    if (y0 > y1) return;
        /* unitRow is constant across the stripe (see derivation
         * above) -- the stripe/unit arithmetic carries the same
         * per-plane shift (DFD v6). */
        const int unitRow = (unitRows - 1 <
                                ((64 * k) >> (subY + lsh)) / unitSize)
                                ? unitRows - 1
                                : ((64 * k) >> (subY + lsh)) / unitSize;
    const av1_lr_unit_t *urow =
        &d->lr_units[plane][unitRow * unitCols];

    lr_src_t S;
    S.cdef = cdefP;
    S.curr = currP;
    S.stride = stride;
    S.planeW = planeW;
    S.planeH = planeH;
    S.stripeStartY = ssY;
    S.stripeEndY = seY;

    for (int unitCol = 0; unitCol < unitCols; unitCol++) {
        const av1_lr_unit_t *u = &urow[unitCol];
        int x0 = unitCol * unitSize;
        /* Spec 7.17.1: each 4x4 block maps to unit
         * Min(unitCols-1, (col*4)/unitSize) -- the LAST unit column
         * extends past unitSize to the plane edge (e.g. a 320px
         * plane with a single 256px unit covers all 320 columns). */
        int x1 = (unitCol == unitCols - 1) ? planeW - 1
                                            : x0 + unitSize - 1;
        if (x1 > planeW - 1) x1 = planeW - 1;
        const int w = x1 - x0 + 1, h = y1 - y0 + 1;
        if (u->type == 0) {
            if (copy_inactive) {
                for (int i = 0; i < h; i++)
                    memcpy(dstP + (size_t)(y0 + i) * stride + x0,
                           cdefP + (size_t)(y0 + i) * stride + x0,
                           (size_t)w);
            }
            continue;
        }
#ifdef AV1_PRED_DUMP
        {
            static int lrd_on = -1, lrd_fc = -1;
            if (lrd_on < 0) {
                const char *e = getenv("AV1_DBG_LRDUMP");
                lrd_on = e ? 1 : 0;
                lrd_fc = e ? atoi(e) : -1;
            }
            if (lrd_on && d->frame_counter == lrd_fc)
                fprintf(stderr,
                        "LRU pl=%d ur=%d uc=%d type=%d set=%d "
                        "xqd=%d,%d\n",
                        plane, unitRow, unitCol, u->type, u->sgr_set,
                        u->xqd[0], u->xqd[1]);
        }
#endif
        if (u->type == 3) {
#if defined(__x86_64__) || defined(_M_X64)
            if (lr_have_avx2())
                lr_wiener_rect_avx2(&S, x0, y0, w, h, u->wiener, dstP,
                                    stride);
            else
#endif
                lr_wiener_rect(&S, x0, y0, w, h, u->wiener, dstP,
                               stride);
        } else
            lr_sgr_rect(&S, x0, y0, w, h, u->sgr_set, u->xqd, dstP,
                        stride);
    }
}

/* Loop restoration for one plane (spec 7.17 driver, decomposed into
 * (stripe x unit-column) rectangles -- mathematically identical to the
 * spec's per-4x4-block loop because:
 *  - every 4x4 block maps to the stripe containing its block-top row
 *    (stripes are 64 luma rows tall, offset -8), and the restoration
 *    unit ROW is constant within a stripe: the stripe's anchor window
 *    [64k, 64k+64) in luma always lies inside one unit (unitSize >= 64
 *    is a power of two), see 7.17.1 unitRow derivation;
 *  - the unit COLUMN of a block is col*4>>subX / unitSize, constant
 *    across a unit's column range;
 *  - the filters are per-pixel with all clamping done by the shared
 *    get_source_sample (7.17.6), so merging blocks that share
 *    (stripe, unit) changes nothing.
 * Fallback driver (hostile-geometry corner + AV1_PRED_DUMP builds):
 * full-plane pre-copy, then stripes in order with copy_inactive=0.
 * The stripe-parallel driver lives in lr_filter_frame. */
static void lr_filter_plane(av1dec_t *d, int plane, const uint8_t *cdefP,
                            const uint8_t *currP, uint8_t *dstP) {
    av1_frame_t *fr = &d->fr;
    const int subX = plane ? d->seq.subsampling_x : 0;
    const int subY = plane ? d->seq.subsampling_y : 0;
    const int planeW = (fr->upscaled_width + subX) >> subX;
    const int planeH = (fr->frame_height + subY) >> subY;
    const int stride = plane ? d->c_stride : d->y_stride;

    /* LrFrame = copy of UpscaledCdefFrame (spec 7.17 step 1) */
    for (int i = 0; i < planeH; i++)
        memcpy(dstP + (size_t)i * stride, cdefP + (size_t)i * stride,
               (size_t)planeW);

    for (int k = 0;; k++) {
        if ((-8 + 64 * k) >> subY >= planeH) break;
        lr_stripe(d, plane, cdefP, currP, dstP, k, 0);
    }
}

/* ------------------------------------------------------------------ */
/* Deblock walks, parameterized by band [row0,row1) / strip [col0,col1)
 * so the sequential loop and the parallel phase driver share ONE code
 * path (bit-exact by construction: full ranges reproduce the original
 * call sequence exactly; see the threading note at the top).        */
/* Luma pass 0: vertical edges. The per-row while-skip jumps straight
 * to the next tx-block boundary (positions interior to a transform
 * block hold no transform edge; the edge set is unchanged). */
/* pass0 tx-left-boundary test: a vertical edge exists at (row, col)
 * iff col is the left boundary of the transform block at (row, col). */
static inline int lf_p0_edge_at(av1_mi_grid_t *g, int row, int col) {
    int txM = av1_tx_width[g->lftxsizes[0][(size_t)row * g->mi_stride + col]]
              >> AV1_MI_SIZE_LOG2;
    return (col & (txM - 1)) == 0;
}

/* ------------------------------------------------------------------ */
/* LFPACK: packed edge lists. */
/*                                                                     */
/* The classic walkers pay, per mi position, a pre-test grid load (and */
/* pass 0's column-major SIMD walk strides mi_stride per step -- a     */
/* fresh cache line per position), then per surviving candidate the    */
/* full lf_edge_info decision (10-20 more scattered grid loads).  For  */
/* 1080p that is ~130k positions x 2 passes x 3 planes of strided      */
/* traffic per frame.  LFPACK collapses all of it into ONE row-major  */
/* sweep of the mi grid (pure streaming: every grid array read once,  */
/* in order), which runs the SAME lf_edge_info decision per candidate */
/* and packs the survivors as {r, c, fs, lvl} entries.  Counting sort  */
/* then lays each pass's entries out as buckets-by-walk-axis (pass 0   */
/* bucketed by col, entries row-sorted; pass 1 by row, col-sorted),    */
/* and the walkers below consume the buckets directly -- no grid       */
/* loads at all in the walk.                                           */
/*                                                                     */
/* Equivalence proofs:                                                 */
/*  (1) Edge set + params: the sweep calls the SAME lf_edge_info on    */
/*      the SAME (plane, pass, row, col) candidate domain the walkers */
/*      enumerate (their tx-mask pre-tests are a pure subset filter;   */
/*      the sweep's superset enumeration changes nothing because      */
/*      lf_edge_info re-derives and early-outs).  Entries carry lvl;  */
/*      lim/blim/thr re-expand from the same g_lf_* luts the decision */
/*      used -- identical values.                                      */
/*  (2) Visit ORDER: within one pass, two edges interact only when     */
/*      they are adjacent along the walk axis in the SAME cross line   */
/*      (vertical edges 4 px apart share samples across their facing   */
/*      halves; horizontal likewise across rows).  Both orderings that */
/*      keep, for every interacting pair, the lower-axis edge first    */
/*      are pixel-identical -- this is exactly the property the        */
/*      shipped BRAN_NO_LFPAIR twin already proves (column-major SIMD  */
/*      walk vs row-major scalar walk hash-identical on the full       */
/*      battery).  Bucket order (pass 0: all of col c ascending rows,  */
/*      then col c+1; pass 1: all of row r ascending cols, then r+1)  */
/*      preserves every interacting pair's relative order, so it is    */
/*      in the proven-equivalent class.  Band/strip jobs restrict the */
/*      buckets by the same [row0,row1)/[col0,col1) bounds the classic */
/*      band walkers use.                                              */
/*  (3) Kernel grouping: quad/pair/single formation uses the classic  */
/*      walkers' own rules (pass 0: consecutive rows, fs == 4 for      */
/*      quad AND pair; pass 1: consecutive cols/walk-steps, equal fs   */
/*      for quad and pair) -- the quad/pair/single equivalence is the  */
/*      existing pair-twin gate's territory.                           */
/* Fallbacks: BRAN_NO_LFPACK=1 forces the classic walkers (twin       */
/* gate); lfpipe-armed frames (bands run DURING decode, grid not yet   */
/* final below the band) and hostile geometries (> LFPACK_MAX_POS mi   */
/* positions, or allocation failure) also run classic.  d->lfpack.on  */
/* is cleared at frame start (grid zeroing) so lfpipe's during-decode  */
/* band reads can never see a stale list.                              */
/* ------------------------------------------------------------------ */
#define LFPACK_MAX_POS 1048576u

static int lf_nopack_env(void) {
    static int cached = -1;
    if (cached < 0) cached = getenv("BRAN_NO_LFPACK") ? 1 : 0;
    return cached;
}

/* ---- lfpack SET pool ---------------------------------
 * The per-instance lfpack arrays (stage/stage1/e[]/b0/b1/cnt/cnt1/
 * curs/lrun) ratchet their caps and are RETAINED until the node slot
 * recycles: with a 24-deep banking ring that measured 32 instances x
 * ~1.5MB = 113MB at 1080p (the [MEMSITE] census), scaling with mi
 * positions at 4K. Reader-free analysis: the walkers consume the
 * buckets during this frame's deblock passes, which all complete
 * before the node's pixel commit -> FFN_READY can hand the WHOLE set
 * (arrays + caps, aliased e1 included) to this bounded pool; the
 * next frame's lf_build_edge_lists rebinds a fitting set, so the
 * per-frame lfp_grow doubling churn (1024-seed reallocs of
 * multi-MB blocks on every frame) never happens in steady state.
 * e1[] ALIASES stage1's memory ( D3) -- entries keep the alias
 * and never free e1 directly. Byte-capped: BRAN_LFPOOL_MB (default
 * 40MB); overflow gives FREE. Single spinlock, LIFO reuse. */
#define LFP_POOL_MAX 12
typedef struct {
    void *p[30];
    unsigned cap[30];
    size_t bytes;
} lfp_ent_t;
static lfp_ent_t g_lfp_pool[LFP_POOL_MAX];
static int g_lfp_pool_n;
static size_t g_lfp_pool_bytes;
static volatile int g_lfp_pool_lock;
static long lfp_pool_budget(void) {
    static long cap = -1;
    if (cap < 0) {
        long mb = 40;
        const char *e = getenv("BRAN_LFPOOL_MB");
        if (e && atol(e) >= 0) mb = atol(e);
        cap = mb * 1024L * 1024L;
    }
    return cap;
}
static void lfp_pool_lock_take(void) {
    while (__sync_lock_test_and_set(&g_lfp_pool_lock, 1)) { }
}
static void lfp_pool_lock_give(void) {
    __sync_lock_release(&g_lfp_pool_lock);
}
/* ptr/cap layout (index order fixed; e1 indices never freed) */
static void lfp_fill_ent(lfp_ent_t *E, av1_lfpack_t *P) {
    E->p[0] = P->stage;          E->cap[0] = P->stage_cap;
    E->p[1] = P->stage1;         E->cap[1] = P->stage1_cap;
    for (int i = 0; i < 3; i++) {
        E->p[2 + i] = P->e[i];   E->cap[2 + i] = P->cap[i];
        E->p[5 + i] = P->e1[i];  E->cap[5 + i] = P->cap1[i];  /* alias */
        E->p[8 + i] = P->b0[i];  E->cap[8 + i] = P->bcap0[i];
        E->p[11 + i] = P->b1[i]; E->cap[11 + i] = P->bcap1[i];
        E->p[14 + i] = P->cnt[i]; E->cap[14 + i] = P->cnt_cap[i];
        E->p[17 + i] = P->cnt1[i]; E->cap[17 + i] = P->cnt1_cap[i];
        E->p[21 + i] = P->lrun[i];  E->cap[21 + i] = P->lrun_cap[i];
        E->p[24 + i] = P->lrun1[i]; E->cap[24 + i] = P->lrun1_cap[i];
        E->p[27 + i] = P->t1[i];    E->cap[27 + i] = P->t1_cap[i];
    }
    E->p[20] = P->curs;          E->cap[20] = P->curs_cap;
    E->bytes = 0;
    for (int i = 0; i < 30; i++) {
        if (i >= 5 && i <= 7) continue;   /* e1: alias of stage1 */
        size_t esz = 1;
        if (i == 0 || i == 1 || (i >= 2 && i <= 4)
            || (i >= 21 && i <= 26))
            esz = sizeof(av1_lfent_t);    /* stage/e/lrun arrays */
        else if ((i >= 8 && i <= 19) || i == 20)
            esz = 4;                       /* uint32 arrays */
        else if (i >= 27)
            esz = sizeof(av1_lftail_t);   /* pass-1 trackers */
        E->bytes += (size_t)E->cap[i] * esz;
    }
}
static void lfp_zero_pack(av1_lfpack_t *P) {
    P->stage = NULL; P->stage_cap = 0;
    P->stage1 = NULL; P->stage1_cap = 0;
    for (int i = 0; i < 3; i++) {
        P->e[i] = NULL; P->cap[i] = 0;
        P->e1[i] = NULL; P->cap1[i] = 0;
        P->b0[i] = NULL; P->bcap0[i] = 0;
        P->b1[i] = NULL; P->bcap1[i] = 0;
        P->cnt[i] = NULL; P->cnt_cap[i] = 0;
        P->cnt1[i] = NULL; P->cnt1_cap[i] = 0;
        P->lrun[i] = NULL; P->lrun_cap[i] = 0;
        P->lrun1[i] = NULL; P->lrun1_cap[i] = 0;
        P->t1[i] = NULL; P->t1_cap[i] = 0;
    }
    P->curs = NULL; P->curs_cap = 0;
    P->on = 0;
}
static void lfp_ent_free(lfp_ent_t *E) {
    for (int i = 0; i < 30; i++) {
        if (i >= 5 && i <= 7) continue;   /* alias: not owned */
        free(E->p[i]);
        E->p[i] = NULL;
    }
    E->bytes = 0;
}
/* public: give this decoder's lfpack set (FFN_READY / recycle) */
void av1_lfpack_pool_give(av1dec_t *d) {
    if (!d) return;
    av1_lfpack_t *P = &d->lfpack;
    if (!P->stage && !P->stage1 && !P->e[0] && !P->curs) return;
    lfp_ent_t E;
    memset(&E, 0, sizeof E);
    lfp_fill_ent(&E, P);
    lfp_zero_pack(P);
    int pooled = 0;
    lfp_pool_lock_take();
    if (g_lfp_pool_n < LFP_POOL_MAX
        && g_lfp_pool_bytes + E.bytes <= (size_t)lfp_pool_budget()) {
        g_lfp_pool[g_lfp_pool_n++] = E;
        g_lfp_pool_bytes += E.bytes;
        pooled = 1;
    }
    lfp_pool_lock_give();
    if (!pooled) lfp_ent_free(&E);
}
/* public: rebind a pooled set (lf_build_edge_lists entry; the grow
 * path still handles geometry changes + pool misses) */
void av1_lfpack_pool_take(av1dec_t *d) {
    if (!d) return;
    av1_lfpack_t *P = &d->lfpack;
    if (P->stage || P->stage1 || P->e[0] || P->curs) return; /* has set */
    lfp_ent_t E;
    memset(&E, 0, sizeof E);
    int hit = 0;
    lfp_pool_lock_take();
    if (g_lfp_pool_n > 0) {
        E = g_lfp_pool[--g_lfp_pool_n];
        g_lfp_pool_bytes -= E.bytes;
        hit = 1;
    }
    lfp_pool_lock_give();
    if (!hit) return;
    P->stage = (av1_lfent_t *)E.p[0];  P->stage_cap = E.cap[0];
    P->stage1 = (av1_lfent_t *)E.p[1]; P->stage1_cap = E.cap[1];
    for (int i = 0; i < 3; i++) {
        P->e[i] = (av1_lfent_t *)E.p[2 + i];  P->cap[i] = E.cap[2 + i];
        P->e1[i] = (av1_lfent_t *)E.p[5 + i]; P->cap1[i] = E.cap[5 + i];
        P->b0[i] = (uint32_t *)E.p[8 + i];    P->bcap0[i] = E.cap[8 + i];
        P->b1[i] = (uint32_t *)E.p[11 + i];   P->bcap1[i] = E.cap[11 + i];
        P->cnt[i] = (uint32_t *)E.p[14 + i];  P->cnt_cap[i] = E.cap[14 + i];
        P->cnt1[i] = (uint32_t *)E.p[17 + i]; P->cnt1_cap[i] = E.cap[17 + i];
        P->lrun[i] = (uint8_t *)E.p[21 + i];  P->lrun_cap[i] = E.cap[21 + i];
        P->lrun1[i] = (uint8_t *)E.p[24 + i]; P->lrun1_cap[i] = E.cap[24 + i];
        P->t1[i] = (av1_lftail_t *)E.p[27 + i]; P->t1_cap[i] = E.cap[27 + i];
    }
    P->curs = (uint32_t *)E.p[20]; P->curs_cap = E.cap[20];
}
/* teardown: free pooled sets (foundry stop / decoder destroy) */
void av1_lfpack_pool_flush(void) {
    lfp_pool_lock_take();
    for (int i = 0; i < g_lfp_pool_n; i++)
        lfp_ent_free(&g_lfp_pool[i]);
    g_lfp_pool_n = 0;
    g_lfp_pool_bytes = 0;
    lfp_pool_lock_give();
}
long av1_lfpack_pool_bytes(void) { return (long)g_lfp_pool_bytes; }
int av1_lfpack_pool_count(void) { return g_lfp_pool_n; }

static int lfp_grow(void **p, unsigned *cap, unsigned need, size_t esz) {
    if (need <= *cap) return 1;
    unsigned nc = *cap ? *cap : 1024;
    while (nc < need) {
        if (nc > ((unsigned)1 << 31)) return 0;
        nc *= 2;
    }
    void *np = realloc(*p, (size_t)nc * esz);
    if (!np) return 0;
    *p = np;
    *cap = nc;
    return 1;
}

/* MERGED pass-0+pass-1 staging + count-fused counting sort.
 * Direct bucket staging (emit straight into fixed-stride bucket
 * regions during the sweep) measured 4% SLOWER end-to-end: the
 * scattered stores interleaved with the decision's scattered loads
 * wreck the sweep's memory pipeline, so staging stays sequential
 * (two append streams: stage for pass 0, stage1 for pass 1) and the
 * scatter lives in the tight, read-prefetchable sort loop:
 * - ONE build call per FRAME ( built once per pass): each
 *     active plane is swept ONCE, emitting both passes' candidates
 *     -- halves the mi-grid streaming traffic (6 sweeps -> 3).
 *     Sound because lf_edge_info_inner is grid-pure (scanned: no
 *     plane/pixel reads), so pass-1 decisions may be staged before
 *     pass-0 filtering; per-plane pass0-before-pass1 PIXEL order is
 *     kept by the walkers (pass 0 fully, then pass 1).
 *   - both passes' staging + bucketed lists live simultaneously
 * ( 's e0+e1 scratch shape is back, built in half the sweeps):
 *     stage/stage1, e[]/e1[], cnt[]/cnt1[], nxs[]/nxs1[].
 *   - the sweeps call lf_edge_info_sweep (txSz preloaded, isTxEdge
 *     guaranteed by the enumeration; the per-pass call sequences are
 * identical to 's, only interleaved in time). */
static uint32_t *lf_lfp_cnt(av1dec_t *d, int plane, int pass,
                            int naxMax) {
    av1_lfpack_t *P = &d->lfpack;
    uint32_t **cp = pass == 0 ? &P->cnt[plane] : &P->cnt1[plane];
    unsigned *ccapp =
        pass == 0 ? &P->cnt_cap[plane] : &P->cnt1_cap[plane];
    if (!lfp_grow((void **)cp, ccapp, (unsigned)naxMax, sizeof(uint32_t)))
        return NULL;
    return *cp;
}

/* ------------------------------------------------------------------ */
/* run lengths without the walk-time backward chain. */
/*                                                                      */
/* The walkers used to re-derive, per bucket range [lo,hi), the forward */
/* run length of every entry with a BACKWARD chain (L[j] = match(L[j+1]) */
/* + 1, capped 32) -- a serial, loop-carried-dependency pass over e[] */
/* plus a full lrun[] write+read (~350KB/frame at 4K), re-run by every */
/* parallel band job over its slice. Two mechanisms replace it, both */
/* writing the value into the entry's lvl byte (debug-only field; see */
/* the av1_lfent_t note):                                              */
/*                                                                      */
/*  PASS 1 -- emission-time trackers. The stage1 region receives ONLY */
/* pass-1 emissions, in non-decreasing row order (the identity- */
/*  permutation property), so one row bucket's entries are CONSECUTIVE */
/*  in stage1 and a run's close may write st1[idx..idx+n) directly. */
/*  Predicates mirror the chain verbatim: fs equality AND walk-axis */
/*  adjacency of astep (1 luma, 1<<subX chroma). */
/*                                                                      */
/*  PASS 0 -- a sort-time in-place backward chain over the SCATTERED */
/*  e[] (lfp_chain_lens below). Pass-0 emissions interleave across */
/*  col buckets in the stage region, so bucket entries are only */
/*  contiguous AFTER the counting-sort scatter; the chain therefore */
/*  runs once per frame over the final layout (fs-only predicate), */
/*  replacing the per-band walk-time chains the parallel driver used */
/*  to re-run. The walkers' band slices read the lens with the same */
/*  32 cap and hi clamp the walk-time chain semantics forced. */
/*                                                                      */
/* Instrument builds (AV1_LFDUMP/BRAN_LF_CENSUS) keep lvl + the */
/* walk-time chains, so dumps/census stay byte-identical. */
/* ------------------------------------------------------------------ */
#if !defined(AV1_LFDUMP) && !defined(BRAN_LF_CENSUS)
#define LF_RUNTRACK 1

static inline void lf_tail_close(av1_lftail_t *t, av1_lfent_t *st) {
    if (!t->n) return;
    for (unsigned q = 0; q < t->n; q++)
        st[t->idx + q].lvl = (uint8_t)(t->n - q);
}

/* pass 1: fs + walk-axis adjacency chain, key = row.
 * astep = 1 (luma) or 1<<subX (chroma colStep).
 * A row bucket can hold up to mi_cols entries, so a run can exceed
 * the u8 len field: at 255 the run CLOSES and the next (matching)
 * emission starts a fresh run. Every entry therefore always carries
 * a valid forward length <= 255; the walker's 32 cap makes the
 * sub-run seams dispatch-equivalent (the group/quad/pair/single
 * classes are pixel-identical for any grouping of the same
 * ascending edge sequence -- the long-shipped BRAN_NO_LFPAIR twin
 * proof), and the >=32 region of each sub-run matches the chain's
 * capped value exactly. */
static inline void lf_tail1_track(av1_lftail_t *T, unsigned key,
                                   uint32_t n, uint16_t ax, uint8_t fs,
                                   int astep, av1_lfent_t *st) {
    av1_lftail_t *t = &T[key];
    if (t->n && t->n < 255 && t->fs == fs &&
        (unsigned)t->ax + (unsigned)astep == (unsigned)ax) {
        t->n++;
        t->ax = ax;
    } else {
        lf_tail_close(t, st);
        t->idx = n; t->ax = ax; t->fs = fs; t->n = 1;
    }
}

static void lf_tail_close_all(av1_lftail_t *T, int nkeys,
                               av1_lfent_t *st) {
    for (int k = 0; k < nkeys; k++) lf_tail_close(&T[k], st);
}

/* pass 0: in-place backward chain over the scattered e[], one bucket
 * at a time (entries contiguous in [B[k], B[k+1))). astep = 0 here:
 * the pass-0 chain is fs-only (gap-tolerant) for luma AND chroma. */
static void lfp_chain_lens(av1_lfent_t *E, const uint32_t *B, int nax) {
    for (int k = 0; k < nax; k++) {
        uint32_t lo = B[k], hi = B[k + 1];
        if (lo >= hi) continue;
        E[hi - 1].lvl = 1;
        for (uint32_t j = hi - 1; j-- > lo; ) {
            uint32_t c = j + 1;
            unsigned lk = E[c].lvl;
            E[j].lvl = (uint8_t)((E[j].fs == E[c].fs)
                                     ? (lk < 32 ? lk + 1 : 32) : 1);
        }
    }
}

#else
#define LF_RUNTRACK 0
#endif /* !AV1_LFDUMP && !BRAN_LF_CENSUS */

/* count-fused counting sort of the staged entries into the pass's
 * per-plane compact buckets ( pass 0 -> e[], pass 1 -> e1[];
 * both live simultaneously). pass 0: key = walk col, buckets
 * mi_cols+1.  pass 1: key = walk row, buckets mi_rows+1.  The staging
 * order is the sweep's row-major append order, so stability yields
 * row-sorted col-buckets (pass 0) and col-sorted row-buckets (pass 1). */
static int lfp_sort_impl(av1dec_t *d, int plane, int pass) {
    av1_lfpack_t *P = &d->lfpack;
    av1_mi_grid_t *g = &d->mi;
    unsigned n = pass == 0 ? P->nxs[plane] : P->nxs1[plane];
    int nax = (pass == 0 ? g->mi_cols : g->mi_rows) + 1;
    av1_lfent_t *src = (pass == 0 ? P->stage : P->stage1) +
                       (size_t)plane * P->stage_pos;
    if (pass == 1) {
        /* ( audit D3): the sweep emits pass-1 candidates in
         * non-decreasing row order, so the counting-sort scatter is
         * an identity permutation. Prefix-sum b1 and alias e1 at the
         * stage1 region; the scatter, its curs traffic and the e1
         * arrays vanish. The alias is refreshed every frame AFTER
         * pregrow (a stage1 realloc can move the base between
         * frames; nothing reads e1 in between). */
        uint32_t *b = P->b1[plane];
        const uint32_t *cnt = P->cnt1[plane];
        b[0] = 0;
        for (int k = 0; k < nax; k++) b[k + 1] = b[k] + cnt[k];
        P->e1[plane] = src;
        /* pass-1 run-length scratch (walkers fill per band) */
        if (n && !lfp_grow((void **)&P->lrun1[plane],
                           &P->lrun1_cap[plane], n, 1))
            return 0;
        return 1;
    }
#ifdef BRAN_LF_CENSUS
    cl_sortn += n;
#endif
    uint32_t **bp = pass == 0 ? &P->b0[plane] : &P->b1[plane];
    unsigned *bcapp = pass == 0 ? &P->bcap0[plane] : &P->bcap1[plane];
    av1_lfent_t **ep = pass == 0 ? &P->e[plane] : &P->e1[plane];
    unsigned *ecapp = pass == 0 ? &P->cap[plane] : &P->cap1[plane];
    if (!lfp_grow((void **)bp, bcapp, (unsigned)(nax + 1),
                  sizeof(uint32_t)))
        return 0;
    if (n && !lfp_grow((void **)ep, ecapp, n, sizeof(av1_lfent_t)))
        return 0;
    if (!lfp_grow((void **)&P->curs, &P->curs_cap, (unsigned)nax,
                  sizeof(uint32_t)))
        return 0;
    /* per-(plane,pass) curs region (parallel plane builds each
     * own one; the sequential path computes the identical layout). */
    uint32_t *curs = P->curs +
                     (size_t)(plane * 2 + pass) * P->curs_stride;
    uint32_t *b = *bp;
    const uint32_t *cnt = pass == 0 ? P->cnt[plane] : P->cnt1[plane];
    b[0] = 0;
    for (int k = 0; k < nax; k++) b[k + 1] = b[k] + cnt[k];
    memcpy(curs, b, (size_t)nax * sizeof(uint32_t));
    av1_lfent_t *out = *ep;
    for (unsigned i = 0; i < n; i++) {
        unsigned k = pass == 0 ? src[i].c : src[i].r;
        out[curs[k]++] = src[i];
    }
    /* pass-0 run-length scratch (walkers fill per band) */
    if (n && !lfp_grow((void **)&P->lrun[plane],
                       &P->lrun_cap[plane], n, 1))
        return 0;
#if LF_RUNTRACK
    /* pass-0 lens -- ONE in-place chain over the final
 * bucket layout (see the block note). The band walkers read
     * these with the 32 cap + hi clamp; instrument builds keep the
     * walk-time chain + the lrun scratch above. */
    lfp_chain_lens(out, b, nax);
#endif
    return 1;
}

/* MERGED edge-list staging -- ONE build call per frame. Each
 * active plane is swept ONCE (row-major); every tx-block landing emits
 * its pass-0 candidate (the block's left boundary -- the exact set of
 * 's tx-jump / ccol-jump enumeration, because tx block starts are
 * width-aligned: the classic walk's interior jump (col'+txM)&~(txM-1)
 * lands on block-start+txM) and, when the row is the block top, the
 * pass-1 run candidates. Halves the mi-grid streaming traffic (6 full
 * sweeps -> 3) and lets the two decisions at the same block share
 * their grid loads. Soundness: lf_edge_info_inner is grid-pure
 * (scanned: no plane/pixel reads), so staging pass-1 decisions before
 * pass-0 filtering changes nothing; per-plane pass0-then-pass1 PIXEL
 * order is unchanged (the walkers still run pass 0 fully first). */
#ifdef BRAN_LF_CENSUS
static int lfp_sort(av1dec_t *d, int plane, int pass) {
    unsigned long long t0 = bran_tsc();
    int r = lfp_sort_impl(d, plane, pass);
    cl_t_sort += bran_tsc() - t0;
    return r;
}
#else
/* lfp_sort_impl is DEFINED above this block, so a #define alias cannot
 * rename it (it would only affect later tokens). Ships call an inline
 * pass-through instead; the census build swaps in the timed wrapper. */
static inline int lfp_sort(av1dec_t *d, int plane, int pass) {
    return lfp_sort_impl(d, plane, pass);
}
#define lf_luma_pass0_list_impl lf_luma_pass0_list
#define lf_luma_pass1_list_impl lf_luma_pass1_list
#define lf_chroma_pass0_list_impl lf_chroma_pass0_list
#define lf_chroma_pass1_list_impl lf_chroma_pass1_list
#endif

static inline uint16_t lf_pack_params(const lf_params_t *pi) {
    return (uint16_t)((pi->lim << 10) | (pi->blim << 2) | pi->thr);
}

/* one plane's LFPACK build = sweep + both sorts, verbatim the
 * merged-staging logic, writing the plane-EXCLUSIVE stage region
 * (stage/stage1 + plane*stage_pos). Independent per plane by
 * construction: the grid is read-only, cnt/cnt1/b0/b1/e/e1 are
 * per-plane arrays, curs regions are disjoint (plane*2+pass). */
/* pass-1 run hoist (see lf_build_plane). Proven run-invariant:
 * a tx block never spans prediction blocks, so every grid array the
 * strength derivation reads is constant across the run; txSz arrives
 * as txSzKnown; the y onScreen tests are row-fixed. Per k only the x
 * onScreen test and prevTxSz (one byte) vary. lvl==0 falls back to
 * the original per-k sweep (the cross-edge fallback reads the row
 * ABOVE the run -- not run-uniform). Instrument builds compile the
 * original loop instead (debug output + census stay exact). */
#if !defined(AV1_LFDUMP) && !defined(BRAN_LF_CENSUS)
static int lf_run1_hoist_luma(av1dec_t *d, int row, int col, int txM,
                              int txSz, av1_lfent_t *st1, unsigned *n1p,
                              uint32_t *cnt1, av1_lftail_t *T1,
                              unsigned lim1) {
    av1_mi_grid_t *g = &d->mi;
    av1_frame_t *fr = &d->fr;
    /* run-invariant onScreen parts (y tests) */
    if (row == 0) return 1;
    if (row * AV1_MI_SIZE >= fr->frame_height) return 1;
    size_t idx = (size_t)row * g->mi_stride + col;
    uint16_t dec = g->lfdec[idx];   /* one stream (see inner) */
    int MiSize = dec & 31;
    int ref = (dec >> 6) & 7;
    int skip = (dec >> 5) & 1;
    int isIntra = ref <= AV1_INTRA_FRAME;
    int yP = row * AV1_MI_SIZE;
    int isBlockEdge = (yP & g_lf_bmask_h[MiSize][0][0]) == 0;
    if (skip && !isIntra && !isBlockEdge) return 1; /* every k bailed */
    lf_params_t pi;
    lf_strength_i(d, row, col, 0, 1, &pi.lvl, &pi.lim, &pi.blim,
                  &pi.thr, ref);
    /* register-local emission counters. From the compiler's
     * view the st1[] stores may alias *n1p and cnt1[row], so the
 * loop round-tripped BOTH counters through memory on every
     * emission (load+store *n1p, load+store cnt1[row] -- ~4 mem ops
     * of pure bookkeeping per record, ~118k records/frame on the MV
     * file). The counters accumulate in registers here and write
     * back once per call; cnt1[row] accumulates across the row's
     * runs, so the write-back is +=, not =. Same records, same
     * order, same counts (A/B hash gated). */
    unsigned n1 = *n1p;
    uint32_t rc = 0;
    if (pi.lvl == 0) {
        /* cold path: original per-k sweep (fallback semantics) */
        for (int k = 0; k < txM && col + k < g->mi_cols; k++) {
            lf_params_t pj;
            if (lf_edge_info_sweep(d, 0, 1, row, col + k, &pj, txSz)) {
                if (n1 >= lim1) {
                    *n1p = n1;
                    cnt1[row] += rc;
                    return 0;
                }
                av1_lfent_t e = {(uint16_t)row, (uint16_t)(col + k),
                                 (uint8_t)pj.fs, (uint8_t)pj.lvl,
                                 lf_pack_params(&pj)};
                lf_tail1_track(T1, (unsigned)row, n1,
                               (uint16_t)(col + k), (uint8_t)pj.fs, 1,
                               st1);
                st1[n1++] = e;
                rc++;
            }
        }
        *n1p = n1;
        cnt1[row] += rc;
        return 1;
    }
    AV1_PROF_ENTER(AV1_PROF_LFINFO);
    const uint8_t *prevTx =
        &g->lftxsizes[0][(size_t)(row - 1) * g->mi_stride];
    const int thiz = av1_tx_height[txSz];
    const int fw = fr->frame_width;
    const uint16_t pk = lf_pack_params(&pi);
    const uint8_t lv = (uint8_t)pi.lvl;
    for (int k = 0; k < txM && col + k < g->mi_cols; k++) {
        int x = (col + k) * AV1_MI_SIZE;
        if (x >= fw) continue;      /* per-k onScreen (right edge) */
        int baseSize = av1_tx_height[prevTx[col + k]];
        if (baseSize > thiz) baseSize = thiz;   /* min(prev, cur) */
        int fs = baseSize < 16 ? baseSize : 16;
        if (n1 >= lim1) {
            AV1_PROF_LEAVE();
            *n1p = n1;
            cnt1[row] += rc;
            return 0;
        }
        av1_lfent_t e = {(uint16_t)row, (uint16_t)(col + k),
                         (uint8_t)fs, lv, pk};
        lf_tail1_track(T1, (unsigned)row, n1, (uint16_t)(col + k),
                       (uint8_t)fs, 1, st1);
        st1[n1++] = e;
        rc++;
    }
    AV1_PROF_LEAVE();
    *n1p = n1;
    cnt1[row] += rc;
    return 1;
}

static int lf_run1_hoist_chroma(av1dec_t *d, int p, int row, int ccol,
                                 int txM, int txSz, av1_lfent_t *st1,
                                 unsigned *n1p, uint32_t *cnt1,
                                 av1_lftail_t *T1, int subX, int subY,
                                 unsigned lim1) {
    av1_mi_grid_t *g = &d->mi;
    av1_frame_t *fr = &d->fr;
    if (row == 0) return 1;
    if (row * AV1_MI_SIZE >= fr->frame_height) return 1;
    int crow = row >> subY;
    /* run-uniform state at the run's first position (block-uniform
     * grid arrays; lf_edge_info_inner's |= subX/subY folded in) */
    size_t idx = (size_t)(row | subY) * g->mi_stride +
                 ((ccol << subX) | subX);
    uint16_t dec = g->lfdec[idx];   /* one stream (see inner) */
    int MiSize = dec & 31;
    int ref = (dec >> 6) & 7;
    int skip = (dec >> 5) & 1;
    int isIntra = ref <= AV1_INTRA_FRAME;
    int yP = (row * AV1_MI_SIZE) >> subY;
    int isBlockEdge = (yP & g_lf_bmask_h[MiSize][subX][subY]) == 0;
    if (skip && !isIntra && !isBlockEdge) return 1;
    lf_params_t pi;
    lf_strength_i(d, row | subY, (ccol << subX) | subX, p, 1,
                  &pi.lvl, &pi.lim, &pi.blim, &pi.thr, ref);
    /* register-local emission counters (see the luma twin's
     * note: the may-alias st1 stores forced a 4-op memory round
     * trip per record; one write-back per call now). */
    unsigned n1 = *n1p;
    uint32_t rc = 0;
    if (pi.lvl == 0) {
        for (int k = 0; k < txM; k++) {
            int c = ccol + k;
            if ((c << subX) >= g->mi_cols) break;
            lf_params_t pj;
            if (lf_edge_info_sweep(d, p, 1, row, c << subX, &pj, txSz)) {
                if (n1 >= lim1) {
                    *n1p = n1;
                    cnt1[row] += rc;
                    return 0;
                }
                av1_lfent_t e = {(uint16_t)row, (uint16_t)(c << subX),
                                 (uint8_t)pj.fs, (uint8_t)pj.lvl,
                                 lf_pack_params(&pj)};
                lf_tail1_track(T1, (unsigned)row, n1,
                               (uint16_t)(c << subX), (uint8_t)pj.fs,
                               1 << subX, st1);
                st1[n1++] = e;
                rc++;
            }
        }
        *n1p = n1;
        cnt1[row] += rc;
        return 1;
    }
    AV1_PROF_ENTER(AV1_PROF_LFINFO);
    const uint8_t *prevTx =
        &g->lftxsizes[p][(size_t)(crow - 1) * g->mi_stride];
    const int thiz = av1_tx_height[txSz];
    const int fw = fr->frame_width;
    const uint16_t pk = lf_pack_params(&pi);
    const uint8_t lv = (uint8_t)pi.lvl;
    for (int k = 0; k < txM; k++) {
        int c = ccol + k;
        if ((c << subX) >= g->mi_cols) break;
        int x = (c << subX) * AV1_MI_SIZE;
        if (x >= fw) continue;      /* per-k onScreen (right edge) */
        int baseSize = av1_tx_height[prevTx[c]];
        if (baseSize > thiz) baseSize = thiz;   /* min(prev, cur) */
        int fs = baseSize < 8 ? baseSize : 8;
        if (n1 >= lim1) {
            AV1_PROF_LEAVE();
            *n1p = n1;
            cnt1[row] += rc;
            return 0;
        }
        av1_lfent_t e = {(uint16_t)row, (uint16_t)(c << subX),
                         (uint8_t)fs, lv, pk};
        lf_tail1_track(T1, (unsigned)row, n1, (uint16_t)(c << subX),
                       (uint8_t)fs, 1 << subX, st1);
        st1[n1++] = e;
        rc++;
    }
    AV1_PROF_LEAVE();
    *n1p = n1;
    cnt1[row] += rc;
    return 1;
}

/* the U/V twins of lf_edge_info_sweep and
 * lf_run1_hoist_chroma. The shared geometry runs ONCE per edge and
 * only the strength derivation (per-plane level LUT row) runs per
 * plane -- lftxsizes[1] == lftxsizes[2] byte-for-byte (verified:
 * get_tx_size_uv's plane dependence is get_plane_residual_size,
 * plane-symmetric for U/V) and lfdec is one shared grid. For each
 * plane the emitted record sequence is the identical per-plane
 * sweep's sequence: same walk, same expressions, same values.
 *
 * lf_edge_uv_sweep returns a 2-bit mask: 1 = U emits, 2 = V emits
 * (piU/piV filled only for the emitting plane). */
static int lf_edge_uv_sweep(av1dec_t *d, int pass, int row, int col,
                            lf_params_t *poU, lf_params_t *poV,
                            int txSzKnown) {
    AV1_PROF_ENTER(AV1_PROF_LFINFO);
    av1_mi_grid_t *g = &d->mi;
    av1_frame_t *fr = &d->fr;
    av1_seq_t *s = &d->seq;
    int subX = s->subsampling_x, subY = s->subsampling_y;
    int dx = pass == 0 ? 1 : 0;
    int dy = pass == 0 ? 0 : 1;
    int x = col * AV1_MI_SIZE;
    int y = row * AV1_MI_SIZE;
    row |= subY;
    col |= subX;
    int onScreen = 1;
    if (x >= fr->frame_width || y >= fr->frame_height) onScreen = 0;
    else if (pass == 0 && x == 0) onScreen = 0;
    else if (pass == 1 && y == 0) onScreen = 0;
    int r = 0;
    if (onScreen) {
        int xP = x >> subX;
        int yP = y >> subY;
        int prevRow = row - (dy << subY);
        int prevCol = col - (dx << subX);
        size_t idx = (size_t)row * g->mi_stride + col;
        uint16_t dec = g->lfdec[idx];
        int MiSize = dec & 31;
        int txSz = txSzKnown;   /* sweep contract (see inner) */
        int prevTxSz = g->lftxsizes[1][(size_t)(prevRow >> subY) *
                                       g->mi_stride + (prevCol >> subX)];
        int skip = (dec >> 5) & 1;
        int ref = (dec >> 6) & 7;
        int isIntra = ref <= AV1_INTRA_FRAME;
        int isBlockEdge;
        if (pass == 0)
            isBlockEdge = (xP & g_lf_bmask_w[MiSize][subX][subY]) == 0;
        else
            isBlockEdge = (yP & g_lf_bmask_h[MiSize][subX][subY]) == 0;
        if (!skip || isIntra || isBlockEdge) {
            int baseSize = pass == 0
                ? (av1_tx_width[prevTxSz] < av1_tx_width[txSz]
                       ? av1_tx_width[prevTxSz] : av1_tx_width[txSz])
                : (av1_tx_height[prevTxSz] < av1_tx_height[txSz]
                       ? av1_tx_height[prevTxSz] : av1_tx_height[txSz]);
            int filterSize = baseSize < 8 ? baseSize : 8;   /* chroma */
            for (int p = 1; p <= 2; p++) {
                lf_params_t *po = (p == 1) ? poU : poV;
                int lvl, limit, blimit, thresh;
                lf_strength_i(d, row, col, p, pass, &lvl, &limit,
                              &blimit, &thresh, ref);
                if (lvl == 0 && d->lfpack.lvl_mode != 0)
                    lf_strength_i(d, prevRow, prevCol, p, pass, &lvl,
                                  &limit, &blimit, &thresh, -1);
                if (lvl > 0) {
                    po->fs = filterSize;
                    po->lvl = lvl;
                    po->lim = limit;
                    po->blim = blimit;
                    po->thr = thresh;
                    r |= p;   /* 1 = U, 2 = V */
                }
            }
        }
    }
    AV1_PROF_LEAVE();
    return r;
}

/* the merged pass-1 run hoist. Run header + per-k geometry are
 * plane-shared; strengths are evaluated per plane. The four hot/cold
 * cases:
 *   both hot  -> one k loop, per-plane uniform emission;
 *   one hot   -> the hot plane emits uniformly AND the cold plane
 *                takes its per-k full sweep in the SAME k loop (the
 *                first-lineage cut 1 bug -- returning early when one
 *                plane was cold -- skipped the HOT plane's emission;
 *   both cold -> per-k full sweep for both planes. */
static int lf_run1_hoist_uv(av1dec_t *d, int row, int ccol, int txM,
                            int txSz, int subX, int subY,
                            av1_lfent_t *st1U, av1_lfent_t *st1V,
                            unsigned *n1Up, unsigned *n1Vp,
                            uint32_t *cnt1U, uint32_t *cnt1V,
                            av1_lftail_t *T1U, av1_lftail_t *T1V,
                            unsigned lim1) {
    av1_mi_grid_t *g = &d->mi;
    av1_frame_t *fr = &d->fr;
    if (row == 0) return 1;
    if (row * AV1_MI_SIZE >= fr->frame_height) return 1;
    int crow = row >> subY;
    size_t idx = (size_t)(row | subY) * g->mi_stride +
                 ((ccol << subX) | subX);
    uint16_t dec = g->lfdec[idx];   /* one stream */
    int MiSize = dec & 31;
    int ref = (dec >> 6) & 7;
    int skip = (dec >> 5) & 1;
    int isIntra = ref <= AV1_INTRA_FRAME;
    int yP = (row * AV1_MI_SIZE) >> subY;
    int isBlockEdge = (yP & g_lf_bmask_h[MiSize][subX][subY]) == 0;
    if (skip && !isIntra && !isBlockEdge) return 1;
    unsigned n1U = *n1Up, n1V = *n1Vp;
    uint32_t rcU = 0, rcV = 0;
    /* per-plane run-uniform strengths at the run's first position */
    int lvlU, limU, blU, thU, lvlV, limV, blV, thV;
    lf_strength_i(d, row | subY, (ccol << subX) | subX, 1, 1,
                  &lvlU, &limU, &blU, &thU, ref);
    lf_strength_i(d, row | subY, (ccol << subX) | subX, 2, 1,
                  &lvlV, &limV, &blV, &thV, ref);
    int hotU = lvlU > 0, hotV = lvlV > 0;
    if (!hotU && !hotV) {
        /* both cold: the original per-k full sweep, per plane, in the
         * per-plane k order (level may vary within the run). */
        for (int k = 0; k < txM; k++) {
            int c = ccol + k;
            if ((c << subX) >= g->mi_cols) break;
            for (int p = 1; p <= 2; p++) {
                lf_params_t pj;
                if (lf_edge_info_sweep(d, p, 1, row, c << subX, &pj,
                                       txSz)) {
                    if (p == 1) {
                        if (n1U >= lim1) {
                            *n1Up = n1U; *n1Vp = n1V;
                            cnt1U[row] += rcU; cnt1V[row] += rcV;
                            return 0;
                        }
                        av1_lfent_t e = {(uint16_t)row,
                                         (uint16_t)(c << subX),
                                         (uint8_t)pj.fs,
                                         (uint8_t)pj.lvl,
                                         lf_pack_params(&pj)};
                        lf_tail1_track(T1U, (unsigned)row, n1U,
                                       (uint16_t)(c << subX),
                                       (uint8_t)pj.fs, 1 << subX, st1U);
                        st1U[n1U++] = e;
                        rcU++;
                    } else {
                        if (n1V >= lim1) {
                            *n1Up = n1U; *n1Vp = n1V;
                            cnt1U[row] += rcU; cnt1V[row] += rcV;
                            return 0;
                        }
                        av1_lfent_t e = {(uint16_t)row,
                                         (uint16_t)(c << subX),
                                         (uint8_t)pj.fs,
                                         (uint8_t)pj.lvl,
                                         lf_pack_params(&pj)};
                        lf_tail1_track(T1V, (unsigned)row, n1V,
                                       (uint16_t)(c << subX),
                                       (uint8_t)pj.fs, 1 << subX, st1V);
                        st1V[n1V++] = e;
                        rcV++;
                    }
                }
            }
        }
        *n1Up = n1U; *n1Vp = n1V;
        cnt1U[row] += rcU; cnt1V[row] += rcV;
        return 1;
    }
    AV1_PROF_ENTER(AV1_PROF_LFINFO);
    const uint8_t *prevTx =
        &g->lftxsizes[1][(size_t)(crow - 1) * g->mi_stride];
    const int thiz = av1_tx_height[txSz];
    const int fw = fr->frame_width;
    lf_params_t pU = {0, limU, blU, thU, lvlU};
    lf_params_t pV = {0, limV, blV, thV, lvlV};
    const uint16_t pkU = lf_pack_params(&pU);
    const uint16_t pkV = lf_pack_params(&pV);
    const uint8_t lvU = (uint8_t)lvlU, lvV = (uint8_t)lvlV;
    for (int k = 0; k < txM; k++) {
        int c = ccol + k;
        if ((c << subX) >= g->mi_cols) break;
        int x = (c << subX) * AV1_MI_SIZE;
        if (x >= fw) continue;      /* per-k onScreen (right edge) */
        int baseSize = av1_tx_height[prevTx[c]];
        if (baseSize > thiz) baseSize = thiz;   /* min(prev, cur) */
        int fs = baseSize < 8 ? baseSize : 8;
        if (hotU) {
            if (n1U >= lim1) {
                AV1_PROF_LEAVE();
                *n1Up = n1U; *n1Vp = n1V;
                cnt1U[row] += rcU; cnt1V[row] += rcV;
                return 0;
            }
            av1_lfent_t e = {(uint16_t)row, (uint16_t)(c << subX),
                             (uint8_t)fs, lvU, pkU};
            lf_tail1_track(T1U, (unsigned)row, n1U,
                           (uint16_t)(c << subX), (uint8_t)fs,
                           1 << subX, st1U);
            st1U[n1U++] = e;
            rcU++;
        } else {
            /* cold U: per-k full sweep for U only */
            lf_params_t pj;
            if (lf_edge_info_sweep(d, 1, 1, row, c << subX, &pj,
                                   txSz)) {
                if (n1U >= lim1) {
                    AV1_PROF_LEAVE();
                    *n1Up = n1U; *n1Vp = n1V;
                    cnt1U[row] += rcU; cnt1V[row] += rcV;
                    return 0;
                }
                av1_lfent_t e = {(uint16_t)row, (uint16_t)(c << subX),
                                 (uint8_t)pj.fs, (uint8_t)pj.lvl,
                                 lf_pack_params(&pj)};
                lf_tail1_track(T1U, (unsigned)row, n1U,
                               (uint16_t)(c << subX), (uint8_t)pj.fs,
                               1 << subX, st1U);
                st1U[n1U++] = e;
                rcU++;
            }
        }
        if (hotV) {
            if (n1V >= lim1) {
                AV1_PROF_LEAVE();
                *n1Up = n1U; *n1Vp = n1V;
                cnt1U[row] += rcU; cnt1V[row] += rcV;
                return 0;
            }
            av1_lfent_t e = {(uint16_t)row, (uint16_t)(c << subX),
                             (uint8_t)fs, lvV, pkV};
            lf_tail1_track(T1V, (unsigned)row, n1V,
                           (uint16_t)(c << subX), (uint8_t)fs,
                           1 << subX, st1V);
            st1V[n1V++] = e;
            rcV++;
        } else {
            /* cold V: per-k full sweep for V only */
            lf_params_t pj;
            if (lf_edge_info_sweep(d, 2, 1, row, c << subX, &pj,
                                   txSz)) {
                if (n1V >= lim1) {
                    AV1_PROF_LEAVE();
                    *n1Up = n1U; *n1Vp = n1V;
                    cnt1U[row] += rcU; cnt1V[row] += rcV;
                    return 0;
                }
                av1_lfent_t e = {(uint16_t)row, (uint16_t)(c << subX),
                                 (uint8_t)pj.fs, (uint8_t)pj.lvl,
                                 lf_pack_params(&pj)};
                lf_tail1_track(T1V, (unsigned)row, n1V,
                               (uint16_t)(c << subX), (uint8_t)pj.fs,
                               1 << subX, st1V);
                st1V[n1V++] = e;
                rcV++;
            }
        }
    }
    AV1_PROF_LEAVE();
    *n1Up = n1U; *n1Vp = n1V;
    cnt1U[row] += rcU; cnt1V[row] += rcV;
    return 1;
}
#endif /* !AV1_LFDUMP && !BRAN_LF_CENSUS */

static int lf_build_plane(av1dec_t *d, int plane) {
    av1_lfpack_t *P = &d->lfpack;
    av1_mi_grid_t *g = &d->mi;
    av1_lfent_t *st = P->stage + (size_t)plane * P->stage_pos;
    av1_lfent_t *st1 = P->stage1 + (size_t)plane * P->stage_pos;
    int naxMax = (g->mi_cols > g->mi_rows ? g->mi_cols : g->mi_rows) + 1;
    /* pass-1 run trackers, reset for this sweep (pass-0 lens are
 * chained over the scattered e[] at sort time -- see the note) */
#if LF_RUNTRACK
    av1_lftail_t *T1 = P->t1[plane];
    if (!T1) return 0;   /* pregrow failure guard */
    memset(T1, 0, (size_t)naxMax * sizeof(av1_lftail_t));
#endif
    if (plane == 0) {
        /* luma: vertical edges -> pass-0 buckets (key col), horizontal
         * edges -> pass-1 buckets (key row); ONE grid sweep          */
        uint32_t *cnt = lf_lfp_cnt(d, 0, 0, naxMax);
        uint32_t *cnt1 = lf_lfp_cnt(d, 0, 1, naxMax);
        if (!cnt || !cnt1) return 0;
        memset(cnt, 0, (size_t)(g->mi_cols + 1) * sizeof(uint32_t));
        memset(cnt1, 0, (size_t)(g->mi_rows + 1) * sizeof(uint32_t));
        /* register-local emission counters (n0/n1). P->nxs[]
         * lives on one cache line shared by the parallel plane jobs;
         * per-emission RMWs from two cores bounce it ~245k times per
         * frame (measured: the parallel build ran 2x SLOWER than
         * sequential). One write-back per plane = zero contention. */
        unsigned n0 = 0, n1 = 0;
        for (int row = 0; row < g->mi_rows; row++) {
            const uint8_t *txrow =
                &g->lftxsizes[0][(size_t)row * g->mi_stride];
            int col = 0;
            while (col < g->mi_cols) {
#ifdef BRAN_LF_CENSUS
                cl_land[0]++;
#endif
                int txSz = txrow[col];
                int txM = av1_tx_width[txSz] >> AV1_MI_SIZE_LOG2;
                int txH = av1_tx_height[txSz] >> AV1_MI_SIZE_LOG2;
                /* pass-0 candidate: this landing IS the tx block's
                 * left boundary (walk invariant; same call sequence
 * as 's tx-jump enumeration) */
                {
                    lf_params_t pi;
                    if (lf_edge_info_sweep(d, 0, 0, row, col, &pi,
                                           txSz)) {
                        if (n0 >= P->stage_pos) {
                            if (P->hw[0] < 2 * n0) P->hw[0] = 2 * n0;
                            if (P->hw1[0] < n1) P->hw1[0] = n1;
                            return 0;
                        }
                        av1_lfent_t e = {(uint16_t)row, (uint16_t)col,
                                         (uint8_t)pi.fs,
                                         (uint8_t)pi.lvl,
                                         lf_pack_params(&pi)};
                        st[n0++] = e;
                        cnt[col]++;   /* pass-0 key = col */
                    }
                }
                /* pass-1 candidates: row is the tx top -> every col
                 * of the run (run members share txrow[col]).
 * production runs the hoisted path (one strength
                 * call per run, one prevTxSz byte per k); instrument
                 * builds keep the original per-k sweep. */
#if !defined(AV1_LFDUMP) && !defined(BRAN_LF_CENSUS)
                if ((row & (txH - 1)) == 0) {
                    if (!lf_run1_hoist_luma(d, row, col, txM, txSz, st1,
                                            &n1, cnt1, T1,
                                            P->stage_pos)) {
                        if (P->hw1[0] < 2 * n1) P->hw1[0] = 2 * n1;
                        if (P->hw[0] < n0) P->hw[0] = n0;
                        return 0;
                    }
                }
#else
                if ((row & (txH - 1)) == 0) {
                    for (int k = 0; k < txM && col + k < g->mi_cols;
                         k++) {
                        lf_params_t pi;
                        if (lf_edge_info_sweep(d, 0, 1, row, col + k,
                                               &pi, txSz)) {
                            if (n1 >= P->stage_pos) {
                                if (P->hw1[0] < 2 * n1)
                                    P->hw1[0] = 2 * n1;
                                if (P->hw[0] < n0) P->hw[0] = n0;
                                return 0;
                            }
                            av1_lfent_t e = {(uint16_t)row,
                                             (uint16_t)(col + k),
                                             (uint8_t)pi.fs,
                                             (uint8_t)pi.lvl,
                                             lf_pack_params(&pi)};
                            st1[n1++] = e;
                            cnt1[row]++;   /* pass-1 key = row */
                        }
                    }
                }
#endif
                col += txM;   /* next tx block in the row */
            }
        }
        if (P->hw[0] < n0) P->hw[0] = n0;
        if (P->hw1[0] < n1) P->hw1[0] = n1;
        P->nxs[0] = n0;
        P->nxs1[0] = n1;
#if LF_RUNTRACK
        /* close live pass-1 runs BEFORE the alias -- the len
         * bytes must be final when lfp_sort aliases e1 at stage1 */
        lf_tail_close_all(T1, g->mi_rows, st1);
#endif
        if (!lfp_sort(d, 0, 0)) return 0;
        if (!lfp_sort(d, 0, 1)) return 0;
    } else {
        int p = plane;
        uint32_t *cnt = lf_lfp_cnt(d, p, 0, naxMax);
        uint32_t *cnt1 = lf_lfp_cnt(d, p, 1, naxMax);
        if (!cnt || !cnt1) return 0;
        memset(cnt, 0, (size_t)(g->mi_cols + 1) * sizeof(uint32_t));
        memset(cnt1, 0, (size_t)(g->mi_rows + 1) * sizeof(uint32_t));
        unsigned n0 = 0, n1 = 0;   /* register-local (see luma note) */
        int subX = d->seq.subsampling_x, subY = d->seq.subsampling_y;
        int rowStep = 1 << subY;
        for (int row = 0; row < g->mi_rows; row += rowStep) {
            const uint8_t *txrow =
                &g->lftxsizes[p][(size_t)(row >> subY) * g->mi_stride];
            int crow = row >> subY;
            int col = 0;
            while (col < g->mi_cols) {
#ifdef BRAN_LF_CENSUS
                cl_land[p]++;
#endif
                int ccol = col >> subX;
                int txSz = txrow[ccol];
                int txM = av1_tx_width[txSz] >> 2;
                int txMh = av1_tx_height[txSz] >> 2;
                /* pass-0 candidate: ccol is the chroma tx left
 * boundary (same call sequence as 's ccol-jump) */
                {
                    lf_params_t pi;
                    if (lf_edge_info_sweep(d, p, 0, row, col, &pi,
                                           txSz)) {
                        if (n0 >= P->stage_pos) {
                            if (P->hw[p] < 2 * n0) P->hw[p] = 2 * n0;
                            if (P->hw1[p] < n1) P->hw1[p] = n1;
                            return 0;
                        }
                        av1_lfent_t e = {(uint16_t)row, (uint16_t)col,
                                         (uint8_t)pi.fs,
                                         (uint8_t)pi.lvl,
                                         lf_pack_params(&pi)};
                        st[n0++] = e;
                        cnt[col]++;   /* pass-0 key = col */
                    }
                }
                /* pass-1 candidates: crow is the chroma tx top ->
 * every chroma col of the run. production runs
                 * the hoisted path; instrument builds the original. */
#if !defined(AV1_LFDUMP) && !defined(BRAN_LF_CENSUS)
                if ((crow & (txMh - 1)) == 0) {
                    if (!lf_run1_hoist_chroma(d, p, row, ccol, txM, txSz,
                                              st1, &n1, cnt1, T1, subX,
                                              subY, P->stage_pos)) {
                        if (P->hw1[p] < 2 * n1) P->hw1[p] = 2 * n1;
                        if (P->hw[p] < n0) P->hw[p] = n0;
                        return 0;
                    }
                }
#else
                if ((crow & (txMh - 1)) == 0) {
                    for (int k = 0; k < txM; k++) {
                        int c = ccol + k;
                        if ((c << subX) >= g->mi_cols) break;
                        lf_params_t pi;
                        if (lf_edge_info_sweep(d, p, 1, row, c << subX,
                                               &pi, txSz)) {
                            if (n1 >= P->stage_pos) {
                                if (P->hw1[p] < 2 * n1)
                                    P->hw1[p] = 2 * n1;
                                if (P->hw[p] < n0) P->hw[p] = n0;
                                return 0;
                            }
                            av1_lfent_t e = {(uint16_t)row,
                                             (uint16_t)(c << subX),
                                             (uint8_t)pi.fs,
                                             (uint8_t)pi.lvl,
                                             lf_pack_params(&pi)};
                            st1[n1++] = e;
                            cnt1[row]++;   /* pass-1 key = row */
                        }
                    }
                }
#endif
                col = (ccol + txM) << subX; /* next chroma tx block */
            }
        }
        if (P->hw[p] < n0) P->hw[p] = n0;
        if (P->hw1[p] < n1) P->hw1[p] = n1;
        P->nxs[p] = n0;
        P->nxs1[p] = n1;
#if LF_RUNTRACK
        lf_tail_close_all(T1, g->mi_rows, st1);
#endif
        if (!lfp_sort(d, p, 0)) return 0;
        if (!lfp_sort(d, p, 1)) return 0;
    }
    return 1;
}

/* ONE chroma walk stages BOTH planes (U and V share the
 * walk geometry; see lf_edge_uv_sweep). Per-plane emission order,
 * per-plane counters/tails/sorts are byte-identical to the per-plane
 * sweeps this replaces. Sequential path only -- the parallel build
 * keeps per-plane jobs, instrument builds keep per-plane sweeps. */
static int lf_build_plane_uv(av1dec_t *d) {
#if !defined(AV1_LFDUMP) && !defined(BRAN_LF_CENSUS)
    av1_lfpack_t *P = &d->lfpack;
    av1_mi_grid_t *g = &d->mi;
    av1_lfent_t *stU = P->stage + (size_t)1 * P->stage_pos;
    av1_lfent_t *stV = P->stage + (size_t)2 * P->stage_pos;
    av1_lfent_t *st1U = P->stage1 + (size_t)1 * P->stage_pos;
    av1_lfent_t *st1V = P->stage1 + (size_t)2 * P->stage_pos;
    int naxMax = (g->mi_cols > g->mi_rows ? g->mi_cols : g->mi_rows) + 1;
# if LF_RUNTRACK
    av1_lftail_t *T1U = P->t1[1];
    av1_lftail_t *T1V = P->t1[2];
    if (!T1U || !T1V) return 0;   /* pregrow failure guard */
    memset(T1U, 0, (size_t)naxMax * sizeof(av1_lftail_t));
    memset(T1V, 0, (size_t)naxMax * sizeof(av1_lftail_t));
# endif
    uint32_t *cntU = lf_lfp_cnt(d, 1, 0, naxMax);
    uint32_t *cnt1U = lf_lfp_cnt(d, 1, 1, naxMax);
    uint32_t *cntV = lf_lfp_cnt(d, 2, 0, naxMax);
    uint32_t *cnt1V = lf_lfp_cnt(d, 2, 1, naxMax);
    if (!cntU || !cnt1U || !cntV || !cnt1V) return 0;
    memset(cntU, 0, (size_t)(g->mi_cols + 1) * sizeof(uint32_t));
    memset(cnt1U, 0, (size_t)(g->mi_rows + 1) * sizeof(uint32_t));
    memset(cntV, 0, (size_t)(g->mi_cols + 1) * sizeof(uint32_t));
    memset(cnt1V, 0, (size_t)(g->mi_rows + 1) * sizeof(uint32_t));
    unsigned n0U = 0, n1U = 0, n0V = 0, n1V = 0;
    int subX = d->seq.subsampling_x, subY = d->seq.subsampling_y;
    int rowStep = 1 << subY;
    for (int row = 0; row < g->mi_rows; row += rowStep) {
        const uint8_t *txrow =
            &g->lftxsizes[1][(size_t)(row >> subY) * g->mi_stride];
        int crow = row >> subY;
        int col = 0;
        while (col < g->mi_cols) {
            int ccol = col >> subX;
            int txSz = txrow[ccol];
            int txM = av1_tx_width[txSz] >> 2;
            int txMh = av1_tx_height[txSz] >> 2;
            /* pass-0 candidate: ccol is the chroma tx left boundary */
            {
                lf_params_t piU, piV;
                int m = lf_edge_uv_sweep(d, 0, row, col, &piU, &piV,
                                         txSz);
                if (m & 1) {
                    if (n0U >= P->stage_pos) {
                        if (P->hw[1] < 2 * n0U) P->hw[1] = 2 * n0U;
                        if (P->hw1[1] < n1U) P->hw1[1] = n1U;
                        return 0;
                    }
                    av1_lfent_t e = {(uint16_t)row, (uint16_t)col,
                                     (uint8_t)piU.fs,
                                     (uint8_t)piU.lvl,
                                     lf_pack_params(&piU)};
                    stU[n0U++] = e;
                    cntU[col]++;
                }
                if (m & 2) {
                    if (n0V >= P->stage_pos) {
                        if (P->hw[2] < 2 * n0V) P->hw[2] = 2 * n0V;
                        if (P->hw1[2] < n1V) P->hw1[2] = n1V;
                        return 0;
                    }
                    av1_lfent_t e = {(uint16_t)row, (uint16_t)col,
                                     (uint8_t)piV.fs,
                                     (uint8_t)piV.lvl,
                                     lf_pack_params(&piV)};
                    stV[n0V++] = e;
                    cntV[col]++;
                }
            }
            /* pass-1 candidates: crow is the chroma tx top */
            if ((crow & (txMh - 1)) == 0) {
                if (!lf_run1_hoist_uv(d, row, ccol, txM, txSz, subX,
                                      subY, st1U, st1V, &n1U, &n1V,
                                      cnt1U, cnt1V, T1U, T1V,
                                      P->stage_pos)) {
                    if (P->hw1[1] < 2 * n1U) P->hw1[1] = 2 * n1U;
                    if (P->hw[1] < n0U) P->hw[1] = n0U;
                    if (P->hw1[2] < 2 * n1V) P->hw1[2] = 2 * n1V;
                    if (P->hw[2] < n0V) P->hw[2] = n0V;
                    return 0;
                }
            }
            col = (ccol + txM) << subX; /* next chroma tx block */
        }
    }
    if (P->hw[1] < n0U) P->hw[1] = n0U;
    if (P->hw1[1] < n1U) P->hw1[1] = n1U;
    if (P->hw[2] < n0V) P->hw[2] = n0V;
    if (P->hw1[2] < n1V) P->hw1[2] = n1V;
    P->nxs[1] = n0U;
    P->nxs1[1] = n1U;
    P->nxs[2] = n0V;
    P->nxs1[2] = n1V;
# if LF_RUNTRACK
    lf_tail_close_all(T1U, g->mi_rows, st1U);
    lf_tail_close_all(T1V, g->mi_rows, st1V);
# endif
    if (!lfp_sort(d, 1, 0)) return 0;
    if (!lfp_sort(d, 1, 1)) return 0;
    if (!lfp_sort(d, 2, 0)) return 0;
    if (!lfp_sort(d, 2, 1)) return 0;
    return 1;
#else
    /* instrument builds keep the per-plane sweeps (census/dump) */
    if (!lf_build_plane(d, 1)) return 0;
    return lf_build_plane(d, 2);
#endif
}

typedef struct {
    int act[3];
    volatile int fail;
} lf_build_ctx_t;

static void lf_build_plane_job(av1dec_t *d, void *vctx, int i) {
    lf_build_ctx_t *ctx = (lf_build_ctx_t *)vctx;
    int a = ctx->act[i];
    /* sentinel 3 = the merged U+V chroma job */
    if (a == 3) {
        if (!lf_build_plane_uv(d)) ctx->fail = 1;
        return;
    }
    if (!lf_build_plane(d, a)) ctx->fail = 1;
}

/* Pre-grow every buffer the plane jobs touch, on the main thread, so
 * no lfp_grow (realloc) ever runs inside a worker. Failure declines
 * LFPACK (classic walkers) -- the standard safe fallback. */
static int lfp_pregrow(av1dec_t *d, const int *act, int nact,
                       size_t pos, int naxMax) {
    av1_lfpack_t *P = &d->lfpack;
    /* ( audit T1): region length R follows the observed
     * high-water instead of the pos worst case. Staged counts can
     * never exceed pos (at most one candidate per grid position per
     * pass per plane), so R = pos reproduces the old guarantee; R
     * below it trades a rare slower frame (bounds-check decline ->
     * classic walkers, bit-exact twin) for the footprint: 4K measured
     * ~68K actual vs 518K worst case per plane region, 32 foundry
     * instances x 56 MiB -> x ~5 MiB. */
    unsigned R = (unsigned)(pos >> 3);
    if (R < 32768) R = 32768;
    for (int i = 0; i < nact; i++) {
        int p = act[i];
        unsigned t;
        t = P->hw[p] + (P->hw[p] >> 2) + 8192;
        if (t > R) R = t;
        t = P->hw1[p] + (P->hw1[p] >> 2) + 8192;
        if (t > R) R = t;
    }
    if ((size_t)R > pos) R = (unsigned)pos;
    P->stage_pos = R;
    if (!lfp_grow((void **)&P->stage, &P->stage_cap,
                  R * 3, sizeof(av1_lfent_t)))
        return 0;
    if (!lfp_grow((void **)&P->stage1, &P->stage1_cap,
                  R * 3, sizeof(av1_lfent_t)))
        return 0;
    if (!lfp_grow((void **)&P->curs, &P->curs_cap,
                  (unsigned)naxMax * 6, sizeof(uint32_t)))
        return 0;
    for (int i = 0; i < nact; i++) {
        int p = act[i];
        if (!lf_lfp_cnt(d, p, 0, naxMax)) return 0;
        if (!lf_lfp_cnt(d, p, 1, naxMax)) return 0;
        if (!lfp_grow((void **)&P->b0[p], &P->bcap0[p],
                      (unsigned)naxMax + 1, sizeof(uint32_t)))
            return 0;
        if (!lfp_grow((void **)&P->b1[p], &P->bcap1[p],
                      (unsigned)naxMax + 1, sizeof(uint32_t)))
            return 0;
#if LF_RUNTRACK
        /* pass-1 run trackers, one entry per bucket key */
        if (!lfp_grow((void **)&P->t1[p], &P->t1_cap[p],
                      (unsigned)naxMax + 1, sizeof(av1_lftail_t)))
            return 0;
#endif
        if (!lfp_grow((void **)&P->e[p], &P->cap[p], R,
                      sizeof(av1_lfent_t)))
            return 0;
        /* D3: e1[plane] aliases the stage1 region (identity
         * permutation -- see lfp_sort_impl); never allocated. */
    }
    return 1;
}

static int lf_nolfbpar_env(void) {
    static int cached = -1;
    if (cached < 0) cached = getenv("BRAN_NO_LFBPAR") ? 1 : 0;
    return cached;
}

/* forward decls: pool dispatch lives below the sweep code */
static int lf_worker_count(void);
static void lf_run_jobs(av1dec_t *d, void (*fn)(av1dec_t *, void *, int),
                        void *ctx, int njobs, int nw);

static int lf_build_edge_lists(av1dec_t *d) {
    av1_lfpack_t *P = &d->lfpack;
    av1_mi_grid_t *g = &d->mi;
    av1_frame_t *fr = &d->fr;
#ifdef BRAN_LF_CENSUS
    bran_lfc_init();
    cl_frames++;
    cl_lvlmode[P->lvl_mode]++;
#endif
    P->on = 0;
    if (lf_nopack_env()) return 0;
    if (d->lfpipe.armed) return 0; /* lfpipe bands run during decode */
    /* rebind a pooled set (FFN_READY gives them back) */
    av1_lfpack_pool_take(d);
    int lumaOn = fr->loop_filter_level[0] || fr->loop_filter_level[1];
    int chOn[3] = {0, 0, 0};
    for (int p = 1; p < d->planes && p < 3; p++)
        chOn[p] = fr->loop_filter_level[1 + p] != 0;
    if (!lumaOn && !chOn[1] && !chOn[2]) return 0;
    size_t pos = (size_t)g->mi_rows * g->mi_cols;
    if (!pos || pos > LFPACK_MAX_POS) return 0;
    int naxMax = (g->mi_cols > g->mi_rows ? g->mi_cols : g->mi_rows) + 1;

    /* plane-parallel build. The per-plane sweeps + sorts are
     * fully independent: disjoint stage regions (stage + plane *
     * stage_pos), per-plane cnt/cnt1/b0/b1/e/e1, disjoint curs
     * regions, grid read-only. They run as jobs on the persistent LF
     * pool (worker 0 inline); the join's semaphores publish every
     * write before the walkers start, and P->on is set by the main
     * thread after the join. One active plane, no workers, or
     * BRAN_NO_LFBPAR=1 (twin gate) -> the identical sequential loop.
 * Per-plane staging order is the row-major order either way,
     * so buckets are byte-identical to the sequential build. */
    int act[3], nact = 0;
    if (lumaOn) act[nact++] = 0;
    for (int p = 1; p < d->planes && p < 3; p++)
        if (chOn[p]) act[nact++] = p;
    P->curs_stride = (unsigned)naxMax;
    if (!lfp_pregrow(d, act, nact, pos, naxMax)) return 0;
    int nw = lf_nolfbpar_env() ? 0 : lf_worker_count();
    /* nw >= 3: with two lanes the semaphore wake round-trip (~8-10ms
     * exceeds the parallel gain; three or more lanes amortize it (the
     * sequential twin by default; BRAN_THREADS=4 re-enables the
     * parallel path here for gating. */
    if (nact > 1 && nw >= 3) {
        lf_build_ctx_t ctx;
        /* pair the chroma planes into ONE merged job -- the
         * chroma walk runs once instead of twice (half the chroma
         * staging CPU; the wall stays luma-bound either way, and
         * the freed worker is idle, not contending). */
        int njobs = 0;
        for (int i = 0; i < nact; i++) {
            if (act[i] == 1 && i + 1 < nact && act[i + 1] == 2) {
                ctx.act[njobs++] = 3;   /* merged uv */
                i++;
            } else {
                ctx.act[njobs++] = act[i];
            }
        }
        ctx.fail = 0;
        lf_run_jobs(d, lf_build_plane_job, &ctx, njobs, nw);
        if (ctx.fail) return 0;
    } else {
        for (int i = 0; i < nact; i++) {
            /* both chroma planes active -> ONE merged sweep */
            if (act[i] == 1 && i + 1 < nact && act[i + 1] == 2) {
                if (!lf_build_plane_uv(d)) return 0;
                i++;
            } else if (!lf_build_plane(d, act[i])) {
                return 0;
            }
        }
    }
    P->on = 1;
    return 1;
}

static inline void lfp_expand(const av1_lfent_t *e, lf_params_t *pi) {
    pi->fs = e->fs;
    pi->lvl = e->lvl;
    /* unpack the staged params (identical values to the g_lf_*
     * LUTs -- packed at staging from those very LUTs; see lfent).
     * lim occupies bits 10-15 (6 bits): with loop_filter_sharpness
     * == 0 the spec's limit is max(lvl,1), i.e. up to 63 -- the fx_
     * film-grain streams exercise exactly that (found by the gate:
     * lim&15 truncated high levels; +-'1-3 pixel deltas). */
    pi->lim = (e->pk >> 10) & 63;
    pi->blim = (e->pk >> 2) & 255;
    pi->thr = e->pk & 3;
}

/* first bucket entry with r >= key (pass 0 buckets are row-sorted) */
static inline uint32_t lfp_bisect_r(const av1_lfent_t *E, uint32_t lo,
                                    uint32_t hi, int key) {
    if (key <= 0) return lo;
    while (lo < hi) {
        uint32_t mid = lo + ((hi - lo) >> 1);
        if (E[mid].r < (uint16_t)key) lo = mid + 1; else hi = mid;
    }
    return lo;
}

/* first bucket entry with c >= key (pass 1 buckets are col-sorted) */
static inline uint32_t lfp_bisect_c(const av1_lfent_t *E, uint32_t lo,
                                    uint32_t hi, int key) {
    if (key <= 0) return lo;
    while (lo < hi) {
        uint32_t mid = lo + ((hi - lo) >> 1);
        if (E[mid].c < (uint16_t)key) lo = mid + 1; else hi = mid;
    }
    return lo;
}

/* ---- list walkers (bucket consumers) ------------------------------ */

static void lf_luma_pass0_list_impl(av1dec_t *d, int row0, int row1) {
    const av1_lfpack_t *P = &d->lfpack;
    const av1_lfent_t *E = P->e[0];
    const uint32_t *B = P->b0[0];
    if (!E) return;
    static _Thread_local int no_group = -1;   /* B1 twin */
    if (no_group < 0)
        no_group = getenv("BRAN_NO_LFGROUP") ? 1 : 0;
    /* D2: plane base + stride hoisted (lf_plane is pure pointer
     * math; dx/dy/sub are walk-invariant). Batched arms call the
     * kernels directly; values and order identical to the wrappers. */
    uint8_t *base = d->cur[0];
    int stride = d->y_stride;
    lf_params_t pa;
#if defined(__x86_64__) || defined(__i386__)
    static _Thread_local int no_pair = -1;
    if (no_pair < 0) no_pair = getenv("BRAN_NO_LFPAIR") ? 1 : 0;
    static _Thread_local int no_lrunl = -1;   /* / twin */
    if (no_lrunl < 0) no_lrunl = getenv("BRAN_NO_LFRUNL") ? 1 : 0;
    static _Thread_local int no_gap = -1;     /* / twin */
    if (no_gap < 0) no_gap = getenv("BRAN_NO_LFGAP") ? 1 : 0;
    /* DFD v6 (folded luma deblock): the batched pair/quad/group
     * kernels assume the walk's 4-native-pixel edge spacing; on
     * the fit grid consecutive edges sit 2 pixels apart, so the
     * luma walk runs SINGLE-edge dispatch only (remapped through
     * lf_edge_dispatch's per-plane fold shift). The chroma walks
     * are native and keep their batching. THE R17 NATIVE WINDOW
     * (lf_psh) folds the gate the other way: while lf_ydb_p is set
     * the walk is native -- the batched kernels address the window
     * plane directly (base below), values identical to the
     * identity's native deblock. */
    if (d->lf_ydb_p) {
        base = d->lf_ydb_p;
        stride = d->lf_ydb_stride;
    }
    const int fold_l = lf_psh(d, 0);
    const int no_group_l = no_group | fold_l;
    const int no_pair_l = no_pair | fold_l;
    const int no_gap_l = no_gap | fold_l;
    if (!no_pair_l && lf_sse2_ok(d)) {
        const int quad_ok = lf_avx2_ok(d) && !no_pair_l;
        for (int col = 0; col < d->mi.mi_cols; col++) {
            uint32_t iend = B[col + 1];
            uint32_t lo = lfp_bisect_r(E, B[col], iend, row0);
            if (!no_lrunl) {
                /* / chain + / the chain is now
                 * fs-ONLY (gap-tolerant). The row adjacency the old
                 * chain encoded is re-derived at dispatch by the
                 * endpoint test: bucket rows are sorted distinct, so
                 * E[i].r + (m-1) == E[i+m-1].r proves the whole m-run
                 * is consecutive (no interior gaps). The ladder:
                 * contiguous group (>=8) / quad (4) / GAP-RUN kernel
                 * (4..32, any gaps, per-group addressing) / pair /
                 * single -- the gapped run replaces what used to be
                 * strands of singles on fs-uniform-but-gapped
                 * geometry (8x8+ tx ladders). Writes stay inside
                 * [lo,hi): parallel band jobs never overlap. */
                uint32_t hi = lfp_bisect_r(E, lo, iend, row1);
                if (lo < hi) {
#if LF_RUNTRACK
                    /* the run lengths came WITH the
 * entries (the lvl byte; see the emission
                     * note). The 32 cap + the hi clamp reproduce the
                     * chain's values exactly: a run crossing the
                     * band edge truncates the way the chain's
                     * L[hi-1]=1 forced, and mid-run entries past
                     * offset 223 of a saturated (>255) run still carry
                     * values >= 32 exactly like the capped chain. The
                     * backward chain + its lrun traffic are gone. */
                    for (uint32_t i = lo; i < hi;) {
                        unsigned n = E[i].lvl;
                        if (n == 0) n = 1;   /* belt-and-braces */
                        if (n > 32) n = 32;
                        if (i + n > hi) n = hi - i;
#else
                    uint8_t *L = P->lrun[0];
                    L[hi - 1] = 1;
                    for (uint32_t j = hi - 1; j-- > lo; ) {
                        uint32_t k = j + 1;
                        unsigned lk = L[k];
                    L[j] = (uint8_t)((E[j].fs == E[k].fs)
                                         ? (lk < 32 ? lk + 1 : 32) : 1);
                    }
                    for (uint32_t i = lo; i < hi;) {
                        unsigned n = L[i];
#endif
                        if (n >= 4 && quad_ok) {
                            int m = (n < 32 ? (int)n : 32) & ~3;
                            while (m >= 4) {
                                if ((unsigned)E[i].r + (unsigned)(m - 1) ==
                                    E[i + m - 1].r)
                                    break;
                                m -= 4;
                            }
                            if (m >= 8 && !no_group_l) {
                                AV1_PROF_ENTER(AV1_PROF_LFKERN);
                                filter_samples_group_avx2(
                                    base + (size_t)E[i].r * AV1_MI_SIZE *
                                               stride +
                                        (size_t)E[i].c * AV1_MI_SIZE,
                                    stride, 1, 0, 1, &E[i], m);
                                AV1_PROF_LEAVE();
                                i += (uint32_t)m;
                                continue;
                            }
                            if (m >= 4) {
                                AV1_PROF_ENTER(AV1_PROF_LFKERN);
                                filter_samples_quad_avx2(
                                    base + (size_t)E[i].r * AV1_MI_SIZE *
                                               stride +
                                        (size_t)E[i].c * AV1_MI_SIZE,
                                    stride, 1, 0, 1, &E[i]);
                                AV1_PROF_LEAVE();
                                i += 4;
                                continue;
                            }
                            if (!no_gap_l) {
                                int gm = (n < 32 ? (int)n : 32) & ~3;
                                AV1_PROF_ENTER(AV1_PROF_LFKERN);
                                filter_samples_gapped_avx2(
                                    base, stride, 1, 0, 1, 0, 0, &E[i],
                                    gm);
                                AV1_PROF_LEAVE();
                                i += (uint32_t)gm;
                                continue;
                            }
                        }
                        if (n >= 2 && (unsigned)E[i].r + 1u == E[i + 1].r) {
                            AV1_PROF_ENTER(AV1_PROF_LFKERN);
                            filter_samples_pair_sse2(
                                base + (size_t)E[i].r * AV1_MI_SIZE * stride +
                                (size_t)E[i].c * AV1_MI_SIZE,
                                stride, 1, 0, 1, &E[i]);
                            AV1_PROF_LEAVE();
                            i += 2;
                            continue;
                        }
                        lfp_expand(&E[i], &pa);
                        lf_edge_dispatch(d, 0, 0, E[i].r, col, &pa);
                        i++;
                    }
                }
                continue;
            }
            for (uint32_t i = lo; i < iend && E[i].r < row1;) {
                /* B1: RUN of 8..32 consecutive rows, equal fs --
                 * the grouped kernel (one dispatch per run; the dy
                 * arm's shared-load win does not apply here but the
                 * ~680-cyc per-quad dispatch overhead amortizes).
                 * Tail entries (mod 4) re-enter the checks below. */
                if (quad_ok && !no_group_l && i + 7 < iend &&
                    E[i].fs == E[i + 1].fs &&
                    E[i + 1].fs == E[i + 2].fs &&
                    E[i + 2].fs == E[i + 3].fs &&
                    E[i + 3].fs == E[i + 4].fs &&
                    E[i + 4].fs == E[i + 5].fs &&
                    E[i + 5].fs == E[i + 6].fs &&
                    E[i + 6].fs == E[i + 7].fs &&
                    (uint16_t)(E[i].r + 7) == E[i + 7].r &&
                    E[i + 7].r < row1) {
                    int n = 8;
                    while (n < 32 && i + n < iend &&
                           E[i + n].fs == E[i].fs &&
                           (uint16_t)(E[i].r + n) == E[i + n].r &&
                           E[i + n].r < row1)
                        n++;
                    n &= ~3;
                    AV1_PROF_ENTER(AV1_PROF_LFKERN);
                    filter_samples_group_avx2(
                        base + (size_t)E[i].r * AV1_MI_SIZE * stride +
                            (size_t)E[i].c * AV1_MI_SIZE,
                        stride, 1, 0, 1, &E[i], n);
                    AV1_PROF_LEAVE();
                    i += n;
                    continue;
                }
                /* quad: 4 consecutive rows, equal fs -- the pass-1
                 * quad's own rule (any fs; the AVX2 kernel's lane
                 * groups are fs-agnostic and that grouping is gated).
                 * Stacked same-col edges have disjoint 4-row groups for
                 * every fs (an edge's row extent belongs to its own mi
                 * row); never crosses the band top. */
                if (quad_ok && i + 3 < iend && E[i].fs == E[i + 1].fs &&
                    E[i + 1].fs == E[i + 2].fs &&
                    E[i + 2].fs == E[i + 3].fs &&
                    (uint16_t)(E[i].r + 3) == E[i + 3].r &&
                    E[i + 3].r < row1) {
                    AV1_PROF_ENTER(AV1_PROF_LFKERN);
                    filter_samples_quad_avx2(
                        base + (size_t)E[i].r * AV1_MI_SIZE * stride +
                            (size_t)E[i].c * AV1_MI_SIZE,
                        stride, 1, 0, 1, &E[i]);
                    AV1_PROF_LEAVE();
                    i += 4;
                    continue;
                }
                if (i + 1 < iend && E[i].fs == E[i + 1].fs &&
                    (uint16_t)(E[i].r + 1) == E[i + 1].r &&
                    E[i + 1].r < row1) {
                    AV1_PROF_ENTER(AV1_PROF_LFKERN);
                    filter_samples_pair_sse2(
                        base + (size_t)E[i].r * AV1_MI_SIZE * stride +
                            (size_t)E[i].c * AV1_MI_SIZE,
                        stride, 1, 0, 1, &E[i]);
                    AV1_PROF_LEAVE();
                    i += 2;
                    continue;
                }
                lfp_expand(&E[i], &pa);
                lf_edge_dispatch(d, 0, 0, E[i].r, col, &pa);
                i++;
            }
        }
        return;
    }
#endif
    for (int col = 0; col < d->mi.mi_cols; col++) {
        uint32_t iend = B[col + 1];
        uint32_t i = lfp_bisect_r(E, B[col], iend, row0);
        for (; i < iend && E[i].r < row1; i++) {
            lfp_expand(&E[i], &pa);
            lf_edge_dispatch(d, 0, 0, E[i].r, col, &pa);
        }
    }
}

static void lf_luma_pass1_list_impl(av1dec_t *d, int col0, int col1,
                                     int row0, int row1) {
    const av1_lfpack_t *P = &d->lfpack;
    const av1_lfent_t *E = P->e1[0];
    const uint32_t *B = P->b1[0];
    if (!E) return;
    static _Thread_local int no_group = -1;   /* B1 twin */
    if (no_group < 0)
        no_group = getenv("BRAN_NO_LFGROUP") ? 1 : 0;
    if (row1 > d->mi.mi_rows) row1 = d->mi.mi_rows;
    uint8_t *base = d->cur[0];   /* D2 (see pass 0) */
    int stride = d->y_stride;
    lf_params_t pa;
#if defined(__x86_64__) || defined(__i386__)
    static _Thread_local int no_pair = -1;
    if (no_pair < 0) no_pair = getenv("BRAN_NO_LFPAIR") ? 1 : 0;
    static _Thread_local int no_lrunl = -1;   /* / twin */
    if (no_lrunl < 0) no_lrunl = getenv("BRAN_NO_LFRUNL") ? 1 : 0;
    /* DFD v6 (folded luma deblock): the batched pair/quad/group
     * kernels assume the walk's 4-native-pixel edge spacing; on
     * the fit grid consecutive edges sit 2 pixels apart, so the
     * luma walk runs SINGLE-edge dispatch only (remapped through
     * lf_edge_dispatch's per-plane fold shift). The chroma walks
     * are native and keep their batching. THE R17 NATIVE WINDOW:
     * see the pass-0 twin. */
    if (d->lf_ydb_p) {
        base = d->lf_ydb_p;
        stride = d->lf_ydb_stride;
    }
    const int fold_l = lf_psh(d, 0);
    const int no_group_l = no_group | fold_l;
    const int no_pair_l = no_pair | fold_l;
    const int no_gap_l = fold_l;   /* the gap-run kernel is pass-0 only;
                                    * the folded-luma gate is just fold_l */
    if (!no_pair_l && lf_sse2_ok(d)) {
        const int quad_ok = lf_avx2_ok(d) && !no_pair_l;
        for (int row = row0; row < row1; row++) {
            uint32_t iend = B[row + 1];
            uint32_t lo = lfp_bisect_c(E, B[row], iend, col0);
            if (!no_lrunl) {
                /* backward run-length chain over the band's
                 * slice, then a branch-light greedy that provably
                 * reproduces the check-chain partition below (see the
                 * patch header). Writes stay inside [lo,hi): parallel
 * band jobs never overlap. ( / the gap-run
                 * arm is pass-0 ONLY -- the pass-1 single kernel is
                 * already dword-contiguous, and a 4-group column
                 * gather would touch 2-4x the cache lines; measured
                 * regressive.) */
                uint32_t hi = lfp_bisect_c(E, lo, iend, col1);
                if (lo < hi) {
#if LF_RUNTRACK
                    /* run lengths came with the entries
                     * (see the pass-0 twin's note; the fs+c-adjacency
                     * chain was reproduced at emission with astep=1). */
                    for (uint32_t i = lo; i < hi;) {
                        unsigned n = E[i].lvl;
                        if (n == 0) n = 1;   /* belt-and-braces */
                        if (n > 32) n = 32;
                        if (i + n > hi) n = hi - i;
#else
                    uint8_t *L = P->lrun1[0];
                    L[hi - 1] = 1;
                    for (uint32_t j = hi - 1; j-- > lo; ) {
                        uint32_t k = j + 1;
                        unsigned lk = L[k];
                    L[j] = (uint8_t)((E[j].fs == E[k].fs &&
                                      (unsigned)E[j].c + 1u == E[k].c)
                                         ? (lk < 32 ? lk + 1 : 32) : 1);
                    }
                    for (uint32_t i = lo; i < hi;) {
                        unsigned n = L[i];
#endif
                        if (n >= 8 && quad_ok && !no_group_l) {
                            n &= ~3u;
                            AV1_PROF_ENTER(AV1_PROF_LFKERN);
                            filter_samples_group_avx2(
                                base + (size_t)row * AV1_MI_SIZE * stride +
                                (size_t)E[i].c * AV1_MI_SIZE,
                                stride, 0, 1, 1, &E[i], (int)n);
                            AV1_PROF_LEAVE();
                            i += n;
                            continue;
                        }
                        if (n >= 4 && quad_ok) {
                            AV1_PROF_ENTER(AV1_PROF_LFKERN);
                            filter_samples_quad_avx2(
                                base + (size_t)row * AV1_MI_SIZE * stride +
                                (size_t)E[i].c * AV1_MI_SIZE,
                                stride, 0, 1, 1, &E[i]);
                            AV1_PROF_LEAVE();
                            i += 4;
                            continue;
                        }
                        if (n >= 2) {
                            AV1_PROF_ENTER(AV1_PROF_LFKERN);
                            filter_samples_pair_sse2(
                                base + (size_t)row * AV1_MI_SIZE * stride +
                                    (size_t)E[i].c * AV1_MI_SIZE,
                                stride, 0, 1, 1, &E[i]);
                            AV1_PROF_LEAVE();
                            i += 2;
                            continue;
                        }
                        lfp_expand(&E[i], &pa);
                        lf_edge_dispatch(d, 0, 1, row, E[i].c, &pa);
                        i++;
                    }
                }
                continue;
            }
            for (uint32_t i = lo; i < iend && E[i].c < col1;) {
                /* B1: RUN of 8..32 consecutive cols, equal fs --
                 * the grouped kernel WITH the 32-byte shared row load
                 * (one load feeds both 4-edge chunks: run entries are
                 * adjacent 4-byte column groups of the same 14 rows).
                 * Tail entries (mod 4) re-enter the checks below. */
                if (quad_ok && !no_group_l && i + 7 < iend &&
                    E[i].fs == E[i + 1].fs &&
                    E[i + 1].fs == E[i + 2].fs &&
                    E[i + 2].fs == E[i + 3].fs &&
                    E[i + 3].fs == E[i + 4].fs &&
                    E[i + 4].fs == E[i + 5].fs &&
                    E[i + 5].fs == E[i + 6].fs &&
                    E[i + 6].fs == E[i + 7].fs &&
                    (uint16_t)(E[i].c + 7) == E[i + 7].c &&
                    E[i + 7].c < col1) {
                    int n = 8;
                    while (n < 32 && i + n < iend &&
                           E[i + n].fs == E[i].fs &&
                           (uint16_t)(E[i].c + n) == E[i + n].c &&
                           E[i + n].c < col1)
                        n++;
                    n &= ~3;
                    AV1_PROF_ENTER(AV1_PROF_LFKERN);
                    filter_samples_group_avx2(
                        base + (size_t)row * AV1_MI_SIZE * stride +
                            (size_t)E[i].c * AV1_MI_SIZE,
                        stride, 0, 1, 1, &E[i], n);
                    AV1_PROF_LEAVE();
                    i += n;
                    continue;
                }
                /* quad: 4 consecutive cols, equal fs (classic pass-1
                 * rule: no fs==4 requirement); stays inside the strip */
                if (quad_ok && i + 3 < iend && E[i].fs == E[i + 1].fs &&
                    E[i + 1].fs == E[i + 2].fs &&
                    E[i + 2].fs == E[i + 3].fs &&
                    (uint16_t)(E[i].c + 3) == E[i + 3].c &&
                    E[i + 3].c < col1) {
                    AV1_PROF_ENTER(AV1_PROF_LFKERN);
                    filter_samples_quad_avx2(
                        base + (size_t)row * AV1_MI_SIZE * stride +
                            (size_t)E[i].c * AV1_MI_SIZE,
                        stride, 0, 1, 1, &E[i]);
                    AV1_PROF_LEAVE();
                    i += 4;
                    continue;
                }
                if (i + 1 < iend && E[i].fs == E[i + 1].fs &&
                    (uint16_t)(E[i].c + 1) == E[i + 1].c &&
                    E[i + 1].c < col1) {
                    AV1_PROF_ENTER(AV1_PROF_LFKERN);
                    filter_samples_pair_sse2(
                        base + (size_t)row * AV1_MI_SIZE * stride +
                            (size_t)E[i].c * AV1_MI_SIZE,
                        stride, 0, 1, 1, &E[i]);
                    AV1_PROF_LEAVE();
                    i += 2;
                    continue;
                }
                lfp_expand(&E[i], &pa);
                lf_edge_dispatch(d, 0, 1, row, E[i].c, &pa);
                i++;
            }
        }
        return;
    }
#endif
    for (int row = row0; row < row1; row++) {
        uint32_t iend = B[row + 1];
        uint32_t i = lfp_bisect_c(E, B[row], iend, col0);
        for (; i < iend && E[i].c < col1; i++) {
            lfp_expand(&E[i], &pa);
            lf_edge_dispatch(d, 0, 1, row, E[i].c, &pa);
        }
    }
}

static void lf_chroma_pass0_list_impl(av1dec_t *d, int plane, int row0,
                                 int row1) {
    const av1_lfpack_t *P = &d->lfpack;
    const av1_lfent_t *E = P->e[plane];
    const uint32_t *B = P->b0[plane];
    if (!E) return;
    static _Thread_local int no_group = -1;   /* B1 twin */
    if (no_group < 0)
        no_group = getenv("BRAN_NO_LFGROUP") ? 1 : 0;
    const int subX = d->seq.subsampling_x;   /* D2 (see luma p0) */
    const int subY = d->seq.subsampling_y;
    uint8_t *base = d->cur[plane];
    const int stride = d->c_stride;
    int colStep = 1 << subX;
    /* pass-0 pair/quad batching, the vertical-edge twin of
     * lf_chroma_pass1_list's.  Consecutive walk rows in a col bucket
     * are rowStep apart in mi units and EXACTLY 4 chroma-plane rows
     * apart for every subsampling (420: (4*2)>>1 = 4; 422/444: 4>>0),
     * which is the pair/quad kernels' dy==0 layout (A rows 0-3,
     * B rows 4-7, ... D rows 12-15) -- same per-lane proof as the
     * shipped chroma pass-1 pairing, rotated 90 degrees.  Staging
     * only emits rowStep-grid rows, so bucket-adjacent entries with
     * r + rowStep == r' are walk-adjacent; equal fs gives the kernel
     * one kmin/kmax window.  Pairs/quads never cross the [row0,row1)
     * band (LF pool threads own disjoint bands). */
    int rowStep = 1 << d->seq.subsampling_y;
    lf_params_t pa;
#if defined(__x86_64__) || defined(__i386__)
    static _Thread_local int no_pair = -1;
    if (no_pair < 0) no_pair = getenv("BRAN_NO_LFPAIR") ? 1 : 0;
    static _Thread_local int no_lrunl = -1;   /* / twin */
    if (no_lrunl < 0) no_lrunl = getenv("BRAN_NO_LFRUNL") ? 1 : 0;
    static _Thread_local int no_gap = -1;     /* / twin */
    if (no_gap < 0) no_gap = getenv("BRAN_NO_LFGAP") ? 1 : 0;
    if (!no_pair && lf_sse2_ok(d)) {
        const int quad_ok = lf_avx2_ok(d) && !no_pair;
        for (int col = 0; col < d->mi.mi_cols; col += colStep) {
            uint32_t iend = B[col + 1];
            uint32_t lo = lfp_bisect_r(E, B[col], iend, row0);
            if (!no_lrunl) {
                /* / chain + / fs-ONLY runs
                 * (gap-tolerant); adjacency re-derived at dispatch:
                 * bucket rows are sorted distinct on the rowStep grid,
                 * so E[i].r + (m-1)*rowStep == E[i+m-1].r proves the
                 * m-run walk-adjacent. Ladder: contiguous group/quad /
                 * GAP-RUN (per-group chroma bases) / pair / single.
                 * Writes stay inside [lo,hi). */
                uint32_t hi = lfp_bisect_r(E, lo, iend, row1);
                if (lo < hi) {
#if LF_RUNTRACK
                    /* emission-time run lengths (the
                     * chroma pass-0 tracker is fs-only, like the
                     * chain). See the luma pass-0 twin's note. */
                    for (uint32_t i = lo; i < hi;) {
                        unsigned n = E[i].lvl;
                        if (n == 0) n = 1;   /* belt-and-braces */
                        if (n > 32) n = 32;
                        if (i + n > hi) n = hi - i;
#else
                    uint8_t *L = P->lrun[plane];
                    L[hi - 1] = 1;
                    for (uint32_t j = hi - 1; j-- > lo; ) {
                        uint32_t k = j + 1;
                        unsigned lk = L[k];
                    L[j] = (uint8_t)((E[j].fs == E[k].fs)
                                         ? (lk < 32 ? lk + 1 : 32) : 1);
                    }
                    for (uint32_t i = lo; i < hi;) {
                        unsigned n = L[i];
#endif
                        if (n >= 4 && quad_ok) {
                            int m = (n < 32 ? (int)n : 32) & ~3;
                            while (m >= 4) {
                                if ((unsigned)E[i].r +
                                        (unsigned)(m - 1) *
                                            (unsigned)rowStep ==
                                    E[i + m - 1].r)
                                    break;
                                m -= 4;
                            }
                            if (m >= 8 && !no_group) {
                                AV1_PROF_ENTER(AV1_PROF_LFKERN);
                                filter_samples_group_avx2(
                                    base + (size_t)((E[i].r * AV1_MI_SIZE) >>
                                             subY) *
                                                stride +
                                        (size_t)((E[i].c * AV1_MI_SIZE) >>
                                             subX),
                                    stride, 1, 0, 0, &E[i], m);
                                AV1_PROF_LEAVE();
                                i += (uint32_t)m;
                                continue;
                            }
                            if (m >= 4) {
                                AV1_PROF_ENTER(AV1_PROF_LFKERN);
                                filter_samples_quad_avx2(
                                    base + (size_t)((E[i].r * AV1_MI_SIZE) >>
                                             subY) *
                                                stride +
                                        (size_t)((E[i].c * AV1_MI_SIZE) >>
                                             subX),
                                    stride, 1, 0, 0, &E[i]);
                                AV1_PROF_LEAVE();
                                i += 4;
                                continue;
                            }
                            if (!no_gap) {
                                int gm = (n < 32 ? (int)n : 32) & ~3;
                                AV1_PROF_ENTER(AV1_PROF_LFKERN);
                                filter_samples_gapped_avx2(
                                    base, stride, 1, 0, 0, subX, subY,
                                    &E[i], gm);
                                AV1_PROF_LEAVE();
                                i += (uint32_t)gm;
                                continue;
                            }
                        }
                        if (n >= 2 &&
                            (unsigned)E[i].r + (unsigned)rowStep ==
                                E[i + 1].r) {
                            AV1_PROF_ENTER(AV1_PROF_LFKERN);
                            filter_samples_pair_sse2(
                                base + (size_t)((E[i].r * AV1_MI_SIZE) >> subY) *
                                           stride +
                                    (size_t)((E[i].c * AV1_MI_SIZE) >> subX),
                                stride, 1, 0, 0, &E[i]);
                            AV1_PROF_LEAVE();
                            i += 2;
                            continue;
                        }
                        lfp_expand(&E[i], &pa);
                        lf_edge_dispatch(d, plane, 0, E[i].r, E[i].c, &pa);
                        i++;
                    }
                }
                continue;
            }
            for (uint32_t i = lo; i < iend && E[i].r < row1;) {
                /* B1: RUN of 8..32 consecutive WALK rows */
                if (quad_ok && !no_group && i + 7 < iend &&
                    E[i].fs == E[i + 1].fs &&
                    E[i + 1].fs == E[i + 2].fs &&
                    E[i + 2].fs == E[i + 3].fs &&
                    E[i + 3].fs == E[i + 4].fs &&
                    E[i + 4].fs == E[i + 5].fs &&
                    E[i + 5].fs == E[i + 6].fs &&
                    E[i + 6].fs == E[i + 7].fs &&
                    (unsigned)E[i].r + 7u * (unsigned)rowStep ==
                        E[i + 7].r &&
                    E[i + 7].r < row1) {
                    int n = 8;
                    while (n < 32 && i + n < iend &&
                           E[i + n].fs == E[i].fs &&
                           (unsigned)E[i].r +
                               (unsigned)n * (unsigned)rowStep ==
                               E[i + n].r &&
                           E[i + n].r < row1)
                        n++;
                    n &= ~3;
                    AV1_PROF_ENTER(AV1_PROF_LFKERN);
                    filter_samples_group_avx2(
                        base + (size_t)((E[i].r * AV1_MI_SIZE) >> subY) *
                                           stride +
                            (size_t)((E[i].c * AV1_MI_SIZE) >> subX),
                        stride, 1, 0, 0, &E[i], n);
                    AV1_PROF_LEAVE();
                    i += n;
                    continue;
                }
                /* quad: 4 consecutive WALK rows, equal fs */
                if (quad_ok && i + 3 < iend &&
                    E[i].fs == E[i + 1].fs &&
                    E[i + 1].fs == E[i + 2].fs &&
                    E[i + 2].fs == E[i + 3].fs &&
                    (unsigned)E[i].r + 3u * (unsigned)rowStep ==
                        E[i + 3].r &&
                    E[i + 3].r < row1) {
                    AV1_PROF_ENTER(AV1_PROF_LFKERN);
                    filter_samples_quad_avx2(
                        base + (size_t)((E[i].r * AV1_MI_SIZE) >> subY) *
                                           stride +
                            (size_t)((E[i].c * AV1_MI_SIZE) >> subX),
                        stride, 1, 0, 0, &E[i]);
                    AV1_PROF_LEAVE();
                    i += 4;
                    continue;
                }
                if (i + 1 < iend && E[i].fs == E[i + 1].fs &&
                    (unsigned)E[i].r + (unsigned)rowStep == E[i + 1].r &&
                    E[i + 1].r < row1) {
                    AV1_PROF_ENTER(AV1_PROF_LFKERN);
                    filter_samples_pair_sse2(
                        base + (size_t)((E[i].r * AV1_MI_SIZE) >> subY) *
                                           stride +
                            (size_t)((E[i].c * AV1_MI_SIZE) >> subX),
                        stride, 1, 0, 0, &E[i]);
                    AV1_PROF_LEAVE();
                    i += 2;
                    continue;
                }
                lfp_expand(&E[i], &pa);
                lf_edge_dispatch(d, plane, 0, E[i].r, E[i].c, &pa);
                i++;
            }
        }
        return;
    }
#endif
    for (int col = 0; col < d->mi.mi_cols; col += colStep) {
        uint32_t iend = B[col + 1];
        uint32_t i = lfp_bisect_r(E, B[col], iend, row0);
        for (; i < iend && E[i].r < row1; i++) {
            lfp_expand(&E[i], &pa);
            lf_edge_dispatch(d, plane, 0, E[i].r, E[i].c, &pa);
        }
    }
}

static void lf_chroma_pass1_list_impl(av1dec_t *d, int plane, int col0,
                                       int col1, int row0, int row1) {
    const av1_lfpack_t *P = &d->lfpack;
    const av1_lfent_t *E = P->e1[plane];
    const uint32_t *B = P->b1[plane];
    if (!E) return;
    static _Thread_local int no_group = -1;   /* B1 twin */
    if (no_group < 0)
        no_group = getenv("BRAN_NO_LFGROUP") ? 1 : 0;
    int subX = d->seq.subsampling_x;
    const int subY = d->seq.subsampling_y;   /* D2 (see luma p0) */
    uint8_t *base = d->cur[plane];
    const int stride = d->c_stride;
    int rowStep = 1 << d->seq.subsampling_y;
    int colStep = 1 << subX;
    if (row1 > d->mi.mi_rows) row1 = d->mi.mi_rows;
    row0 -= row0 % rowStep;
    lf_params_t pa;
#if defined(__x86_64__) || defined(__i386__)
    static _Thread_local int no_pair = -1;
    if (no_pair < 0) no_pair = getenv("BRAN_NO_LFPAIR") ? 1 : 0;
    static _Thread_local int no_lrunl = -1;   /* / twin */
    if (no_lrunl < 0) no_lrunl = getenv("BRAN_NO_LFRUNL") ? 1 : 0;
    if (!no_pair && lf_sse2_ok(d)) {
        const int quad_ok = lf_avx2_ok(d) && !no_pair;
        for (int row = row0; row < row1; row += rowStep) {
            uint32_t iend = B[row + 1];
            uint32_t lo = lfp_bisect_c(E, B[row], iend, col0);
            if (!no_lrunl) {
                /* backward run-length chain over the band's
                 * slice, then a branch-light greedy that provably
                 * reproduces the check-chain partition below (see the
                 * patch header). Writes stay inside [lo,hi): parallel
 * band jobs never overlap. ( / gap-run arm
                 * is pass-0 ONLY -- see the luma pass-1 note.) */
                uint32_t hi = lfp_bisect_c(E, lo, iend, col1);
                if (lo < hi) {
#if LF_RUNTRACK
                    /* emission-time run lengths (the
                     * chroma pass-1 tracker's adjacency used astep =
                     * 1<<subX = colStep, mirroring this chain). See
                     * the luma pass-0 twin's note. */
                    for (uint32_t i = lo; i < hi;) {
                        unsigned n = E[i].lvl;
                        if (n == 0) n = 1;   /* belt-and-braces */
                        if (n > 32) n = 32;
                        if (i + n > hi) n = hi - i;
#else
                    uint8_t *L = P->lrun1[plane];
                    L[hi - 1] = 1;
                    for (uint32_t j = hi - 1; j-- > lo; ) {
                        uint32_t k = j + 1;
                        unsigned lk = L[k];
                    L[j] = (uint8_t)((E[j].fs == E[k].fs &&
                                      (unsigned)E[j].c +
                                              (unsigned)colStep == E[k].c)
                                         ? (lk < 32 ? lk + 1 : 32) : 1);
                    }
                    for (uint32_t i = lo; i < hi;) {
                        unsigned n = L[i];
#endif
                        if (n >= 8 && quad_ok && !no_group) {
                            n &= ~3u;
                            AV1_PROF_ENTER(AV1_PROF_LFKERN);
                            filter_samples_group_avx2(
                                base + (size_t)((row * AV1_MI_SIZE) >> subY) *
                                           stride +
                            (size_t)((E[i].c * AV1_MI_SIZE) >> subX),
                                stride, 0, 1, 0, &E[i], (int)n);
                            AV1_PROF_LEAVE();
                            i += n;
                            continue;
                        }
                        if (n >= 4 && quad_ok) {
                            AV1_PROF_ENTER(AV1_PROF_LFKERN);
                            filter_samples_quad_avx2(
                                base + (size_t)((row * AV1_MI_SIZE) >> subY) *
                                           stride +
                            (size_t)((E[i].c * AV1_MI_SIZE) >> subX),
                                stride, 0, 1, 0, &E[i]);
                            AV1_PROF_LEAVE();
                            i += 4;
                            continue;
                        }
                        if (n >= 2) {
                            AV1_PROF_ENTER(AV1_PROF_LFKERN);
                            filter_samples_pair_sse2(
                                base + (size_t)((row * AV1_MI_SIZE) >> subY) *
                                           stride +
                            (size_t)((E[i].c * AV1_MI_SIZE) >> subX),
                                stride, 0, 1, 0, &E[i]);
                            AV1_PROF_LEAVE();
                            i += 2;
                            continue;
                        }
                        lfp_expand(&E[i], &pa);
                        lf_edge_dispatch(d, plane, 1, row, E[i].c, &pa);
                        i++;
                    }
                }
                continue;
            }
            for (uint32_t i = lo; i < iend && E[i].c < col1;) {
                /* B1: RUN of 8..32 consecutive WALK cols (32-byte
                 * shared row loads apply: chroma pass-1 run entries
                 * are adjacent 4-plane-byte column groups) */
                if (quad_ok && !no_group && i + 7 < iend &&
                    E[i].fs == E[i + 1].fs &&
                    E[i + 1].fs == E[i + 2].fs &&
                    E[i + 2].fs == E[i + 3].fs &&
                    E[i + 3].fs == E[i + 4].fs &&
                    E[i + 4].fs == E[i + 5].fs &&
                    E[i + 5].fs == E[i + 6].fs &&
                    E[i + 6].fs == E[i + 7].fs &&
                    (unsigned)E[i].c + 7u * (unsigned)colStep ==
                        E[i + 7].c &&
                    E[i + 7].c < col1) {
                    int n = 8;
                    while (n < 32 && i + n < iend &&
                           E[i + n].fs == E[i].fs &&
                           (unsigned)E[i].c +
                               (unsigned)n * (unsigned)colStep ==
                               E[i + n].c &&
                           E[i + n].c < col1)
                        n++;
                    n &= ~3;
                    AV1_PROF_ENTER(AV1_PROF_LFKERN);
                    filter_samples_group_avx2(
                        base + (size_t)((row * AV1_MI_SIZE) >> subY) *
                                           stride +
                            (size_t)((E[i].c * AV1_MI_SIZE) >> subX),
                        stride, 0, 1, 0, &E[i], n);
                    AV1_PROF_LEAVE();
                    i += n;
                    continue;
                }
                /* quad: 4 consecutive WALK cols (c, c+s, c+2s, c+3s),
                 * equal fs -- the classic chroma pass-1 rule */
                if (quad_ok && i + 3 < iend && E[i].fs == E[i + 1].fs &&
                    E[i + 1].fs == E[i + 2].fs &&
                    E[i + 2].fs == E[i + 3].fs &&
                    (unsigned)E[i].c + 3u * (unsigned)colStep ==
                        E[i + 3].c &&
                    E[i + 3].c < col1) {
                    AV1_PROF_ENTER(AV1_PROF_LFKERN);
                    filter_samples_quad_avx2(
                        base + (size_t)((row * AV1_MI_SIZE) >> subY) *
                                           stride +
                            (size_t)((E[i].c * AV1_MI_SIZE) >> subX),
                        stride, 0, 1, 0, &E[i]);
                    AV1_PROF_LEAVE();
                    i += 4;
                    continue;
                }
                if (i + 1 < iend && E[i].fs == E[i + 1].fs &&
                    (unsigned)E[i].c + (unsigned)colStep == E[i + 1].c &&
                    E[i + 1].c < col1) {
                    AV1_PROF_ENTER(AV1_PROF_LFKERN);
                    filter_samples_pair_sse2(
                        base + (size_t)((row * AV1_MI_SIZE) >> subY) *
                                           stride +
                            (size_t)((E[i].c * AV1_MI_SIZE) >> subX),
                        stride, 0, 1, 0, &E[i]);
                    AV1_PROF_LEAVE();
                    i += 2;
                    continue;
                }
                lfp_expand(&E[i], &pa);
                lf_edge_dispatch(d, plane, 1, row, E[i].c, &pa);
                i++;
            }
        }
        return;
    }
#endif
    for (int row = row0; row < row1; row += rowStep) {
        uint32_t iend = B[row + 1];
        uint32_t i = lfp_bisect_c(E, B[row], iend, col0);
        for (; i < iend && E[i].c < col1; i++) {
            lfp_expand(&E[i], &pa);
            lf_edge_dispatch(d, plane, 1, row, E[i].c, &pa);
        }
    }
}

#ifdef BRAN_LF_CENSUS
static void lf_luma_pass0_list(av1dec_t *d, int row0, int row1) {
    unsigned long long t0 = bran_tsc();
    lf_luma_pass0_list_impl(d, row0, row1);
    cl_t_walk += bran_tsc() - t0;
}
static void lf_luma_pass1_list(av1dec_t *d, int col0, int col1,
                               int row0, int row1) {
    unsigned long long t0 = bran_tsc();
    lf_luma_pass1_list_impl(d, col0, col1, row0, row1);
    cl_t_walk += bran_tsc() - t0;
}
static void lf_chroma_pass0_list(av1dec_t *d, int plane, int row0,
                                 int row1) {
    unsigned long long t0 = bran_tsc();
    lf_chroma_pass0_list_impl(d, plane, row0, row1);
    cl_t_walk += bran_tsc() - t0;
}
static void lf_chroma_pass1_list(av1dec_t *d, int plane, int col0,
                                 int col1, int row0, int row1) {
    unsigned long long t0 = bran_tsc();
    lf_chroma_pass1_list_impl(d, plane, col0, col1, row0, row1);
    cl_t_walk += bran_tsc() - t0;
}
#else
#endif

static void lf_luma_pass0(av1dec_t *d, int row0, int row1) {
    av1_mi_grid_t *g = &d->mi;
    if (d->lfpack.on) { lf_luma_pass0_list(d, row0, row1); return; }
#if defined(__x86_64__) || defined(__i386__)
    static _Thread_local int no_pair = -1;   /* TLS: no init race */
    if (no_pair < 0) no_pair = getenv("BRAN_NO_LFPAIR") ? 1 : 0;
if (!no_pair && !lf_psh(d, 0) && lf_sse2_ok(d)) {
        /* DFD v6: the folded luma never batches -- the pair/quad
         * kernels step B at +4 PLANE pixels, which is the native
         * luma/chroma edge spacing, not the fit grid's 2 (the
         * single-edge dispatch below maps per-edge and is
         * geometry-correct under av1_pfit). */
        /* pass0 quad/pair batching, the vertical-edge twin of
         * pass1's. The dy==0 kernels batch VERTICALLY-STACKED edges
         * (edge A rows y..y+3 in lanes 0-3, B in 4-7, etc. -- see the
         * gather in filter_samples_pair/quad), so this walk goes
         * COLUMN-major: same edge SET as the row-major walk below
         * (each edge once; stacked footprints are row-disjoint), same
         * values, better kernel utilization.
 * the stale fs==4 restriction is dropped -- the
         * pair/quad kernels are fs-generic (kmin/kmax/mod taxonomy,
         * same code paths the chroma pass-0 twin, the luma/chroma
         * pass-1 twins, and the LFPACK list walkers already use for
         * ANY equal fs; stacked pass-0 edges own disjoint 4-row bands
         * for every fs, so batching is output-neutral). Luma fs=8
         * edges -- the majority on typical content -- previously fell
         * to the byte-scalar single kernel. Quads and pairs never
         * cross the [row0,row1) job band (LF pool threads own
         * disjoint bands). */
        const int quad_ok = lf_avx2_ok(d) && !no_pair;
        for (int col = 0; col < d->mi.mi_cols; col++) {
            int row = row0;
            while (row < row1) {
                if (!lf_p0_edge_at(g, row, col)) { row++; continue; }
                if (quad_ok && row + 3 < row1 &&
                    lf_p0_edge_at(g, row + 1, col) &&
                    lf_p0_edge_at(g, row + 2, col) &&
                    lf_p0_edge_at(g, row + 3, col)) {
                    lf_params_t pa, pb, pc, pd;
                    int haveA = lf_edge_info(d, 0, 0, row, col, &pa);
                    int haveB = lf_edge_info(d, 0, 0, row + 1, col, &pb);
                    int haveC = lf_edge_info(d, 0, 0, row + 2, col, &pc);
                    int haveD = lf_edge_info(d, 0, 0, row + 3, col, &pd);
                    if (haveA && haveB && haveC && haveD &&
                        pa.fs == pb.fs && pa.fs == pc.fs &&
                        pa.fs == pd.fs) {
                        lf_edge_dispatch_quad_p(d, 0, 0, row, col, &pa,
                                              row + 1, col, &pb,
                                              row + 2, col, &pc,
                                              row + 3, col, &pd);
                    } else {
                        /* no quad: dispatch as two pair-or-single
                         * steps (decisions already made, no re-run) */
                        if (haveA && haveB && pa.fs == pb.fs)
                            lf_edge_dispatch_pair_p(d, 0, 0, row, col, &pa,
                                                  row + 1, col, &pb);
                        else {
                            if (haveA)
                                lf_edge_dispatch(d, 0, 0, row, col, &pa);
                            if (haveB)
                                lf_edge_dispatch(d, 0, 0, row + 1, col,
                                                 &pb);
                        }
                        if (haveC && haveD && pc.fs == pd.fs)
                            lf_edge_dispatch_pair_p(d, 0, 0, row + 2, col,
                                                  &pc, row + 3, col, &pd);
                        else {
                            if (haveC)
                                lf_edge_dispatch(d, 0, 0, row + 2, col,
                                                 &pc);
                            if (haveD)
                                lf_edge_dispatch(d, 0, 0, row + 3, col,
                                                 &pd);
                        }
                    }
                    row += 4;
                    continue;
                }
                if (row + 1 < row1 && lf_p0_edge_at(g, row + 1, col)) {
                    lf_params_t pa, pb;
                    int haveA = lf_edge_info(d, 0, 0, row, col, &pa);
                    int haveB = lf_edge_info(d, 0, 0, row + 1, col, &pb);
                    if (haveA && haveB && pa.fs == pb.fs) {
                        lf_edge_dispatch_pair_p(d, 0, 0, row, col, &pa,
                                              row + 1, col, &pb);
                    } else {
                        if (haveA)
                            lf_edge_dispatch(d, 0, 0, row, col, &pa);
                        if (haveB)
                            lf_edge_dispatch(d, 0, 0, row + 1, col, &pb);
                    }
                    row += 2;
                    continue;
                }
                loop_filter_edge(d, 0, 0, row, col);
                row++;
            }
        }
        return;
    }
#endif
    for (int row = row0; row < row1; row++) {
        const uint8_t *txrow =
            &g->lftxsizes[0][(size_t)row * g->mi_stride];
        int col = 0;
        while (col < d->mi.mi_cols) {
            /* txM is a power of two (tx widths are 4/8/16/32/64 px),
             * so % and the next-multiple jump are masks -- no div
             * instructions. Same values. */
            int txM = av1_tx_width[txrow[col]] >> AV1_MI_SIZE_LOG2;
            if ((col & (txM - 1)) == 0) {
                loop_filter_edge(d, 0, 0, row, col);
                col++;
            } else {
                col = (col + txM) & ~(txM - 1);
            }
        }
    }
}

/* Luma pass 1: horizontal edges, row-major with the tx-top test
 * inlined (edge exists at (row,col) iff row is the top row of the
 * transform block containing it). Sequential tx-map loads; same-col
 * edges stay row-ascending, different cols write disjoint x ranges.
 *
 * SSE2 dual-edge mode: adjacent-column edge pairs at the same row
 * have DISJOINT footprints (cols [x..x+3] and [x+4..x+7]), so two
 * edges filter in ONE kernel call with per-half-lane params --
 * u64 load/store per tap row instead of two u32s, half the kernel
 * invocations. Pairs only form inside the strip (never across
 * strip/job boundaries); any unpaired edge takes the single path.
 * BRAN_NO_LFPAIR=1 keeps the plain per-edge walk (twin gate). */
static void lf_luma_pass1(av1dec_t *d, int col0, int col1,
                           int row0, int row1) {
    av1_mi_grid_t *g = &d->mi;
    if (d->lfpack.on) { lf_luma_pass1_list(d, col0, col1, row0, row1); return; }
    if (row1 > d->mi.mi_rows) row1 = d->mi.mi_rows;
#if defined(__x86_64__) || defined(__i386__)
    static _Thread_local int no_pair = -1;   /* TLS: no init race */
    if (no_pair < 0) no_pair = getenv("BRAN_NO_LFPAIR") ? 1 : 0;
if (!no_pair && !lf_psh(d, 0) && lf_sse2_ok(d)) {
        /* DFD v6: the folded luma never batches -- the pair/quad
         * kernels step B at +4 PLANE pixels, which is the native
         * luma/chroma edge spacing, not the fit grid's 2 (the
         * single-edge dispatch below maps per-edge and is
         * geometry-correct under av1_pfit). */
        const int quad_ok = lf_avx2_ok(d) && !no_pair;
        for (int row = row0; row < row1; row++) {
            const uint8_t *txrow =
                &g->lftxsizes[0][(size_t)row * g->mi_stride];
            int col = col0;
            while (col < col1) {
                int txM0 = av1_tx_height[txrow[col]] >> AV1_MI_SIZE_LOG2;
                if ((row & (txM0 - 1)) != 0) { col++; continue; }
#if defined(__x86_64__) || defined(__i386__)
                if (quad_ok && col + 3 < col1 &&
                    (row & (av1_tx_height[txrow[col + 1]] >>
                            AV1_MI_SIZE_LOG2) - 1) == 0 &&
                    (row & (av1_tx_height[txrow[col + 2]] >>
                            AV1_MI_SIZE_LOG2) - 1) == 0 &&
                    (row & (av1_tx_height[txrow[col + 3]] >>
                            AV1_MI_SIZE_LOG2) - 1) == 0) {
                    lf_params_t pa, pb, pc, pd;
                    int haveA = lf_edge_info(d, 0, 1, row, col, &pa);
                    int haveB = lf_edge_info(d, 0, 1, row, col + 1, &pb);
                    int haveC = lf_edge_info(d, 0, 1, row, col + 2, &pc);
                    int haveD = lf_edge_info(d, 0, 1, row, col + 3, &pd);
                    if (haveA && haveB && haveC && haveD &&
                        pa.fs == pb.fs && pa.fs == pc.fs &&
                        pa.fs == pd.fs) {
                        lf_edge_dispatch_quad_p(d, 0, 1, row, col, &pa,
                                              row, col + 1, &pb,
                                              row, col + 2, &pc,
                                              row, col + 3, &pd);
                    } else {
                        /* no quad: dispatch as two pair-or-single steps
                         * (decisions already made, no re-run) */
                        if (haveA && haveB && pa.fs == pb.fs)
                            lf_edge_dispatch_pair_p(d, 0, 1, row, col, &pa,
                                                  row, col + 1, &pb);
                        else {
                            if (haveA)
                                lf_edge_dispatch(d, 0, 1, row, col, &pa);
                            if (haveB)
                                lf_edge_dispatch(d, 0, 1, row, col + 1,
                                                 &pb);
                        }
                        if (haveC && haveD && pc.fs == pd.fs)
                            lf_edge_dispatch_pair_p(d, 0, 1, row, col + 2,
                                                  &pc, row, col + 3, &pd);
                        else {
                            if (haveC)
                                lf_edge_dispatch(d, 0, 1, row, col + 2,
                                                 &pc);
                            if (haveD)
                                lf_edge_dispatch(d, 0, 1, row, col + 3,
                                                 &pd);
                        }
                    }
                    col += 4;
                    continue;
                }
#endif
                if (col + 1 < col1) {
                    int txM1 =
                        av1_tx_height[txrow[col + 1]] >> AV1_MI_SIZE_LOG2;
                    if ((row & (txM1 - 1)) == 0) {
                        /* both walk candidates: decide both, pair when
                         * the filter sizes match */
                        lf_params_t pa, pb;
                        int haveA = lf_edge_info(d, 0, 1, row, col, &pa);
                        int haveB = lf_edge_info(d, 0, 1, row, col + 1, &pb);
                        if (haveA && haveB && pa.fs == pb.fs) {
                            lf_edge_dispatch_pair_p(d, 0, 1, row, col, &pa,
                                                  row, col + 1, &pb);
                        } else {
                            if (haveA)
                                lf_edge_dispatch(d, 0, 1, row, col, &pa);
                            if (haveB)
                                lf_edge_dispatch(d, 0, 1, row, col + 1, &pb);
                        }
                        col += 2;
                        continue;
                    }
                }
                loop_filter_edge(d, 0, 1, row, col);
                col++;
            }
        }
        return;
    }
#endif
    for (int row = row0; row < row1; row++) {
        const uint8_t *txrow =
            &g->lftxsizes[0][(size_t)row * g->mi_stride];
        for (int col = col0; col < col1; col++) {
            int txM = av1_tx_height[txrow[col]] >> AV1_MI_SIZE_LOG2;
            if ((row & (txM - 1)) == 0)
                loop_filter_edge(d, 0, 1, row, col);
        }
    }
}

/* Chroma pass 0: vertical edges over the rowStep-strided walk. txM is
 * the chroma tx width in 4px units; the edge test and next-boundary
 * jump in chroma 4x4 units are the same masks as the original. */
static void lf_chroma_pass0(av1dec_t *d, int plane, int row0, int row1) {
    av1_mi_grid_t *g = &d->mi;
    if (d->lfpack.on) { lf_chroma_pass0_list(d, plane, row0, row1); return; }
    int subX = d->seq.subsampling_x;
    int subY = d->seq.subsampling_y;
    int colStep = (1 << subX);
    int rowStep = (1 << subY);
#if defined(__x86_64__) || defined(__i386__)
    static _Thread_local int no_pair = -1;   /* TLS: no init race */
    if (no_pair < 0) no_pair = getenv("BRAN_NO_LFPAIR") ? 1 : 0;
    if (!no_pair && lf_sse2_ok(d)) {
        /* pass-0 pair/quad batching, the chroma twin of luma
         * pass0's column-major SIMD walk.  Same edge SET as the
         * row-major walk below (the per-position candidate test is
         * order-independent; lf_edge_info re-derives everything).
         * Consecutive walk rows are rowStep apart in mi units and
         * exactly 4 chroma-plane rows apart for every subsampling
         * (420: (4*2)>>1=4; 422/444: 4>>0=4) -- the kernels' dy==0
         * 4-rows-per-lane-group layout.  Quads/pairs never cross
         * the [row0,row1) band (LF pool threads own disjoint
         * bands). */
        const int quad_ok = lf_avx2_ok(d) && !no_pair;
        for (int col = 0; col < d->mi.mi_cols; col += colStep) {
            int row = row0;
            while (row < row1) {
                int ccol = col >> subX;
                int txM = av1_tx_width[
                    g->lftxsizes[plane][(size_t)(row >> subY) *
                                        g->mi_stride + ccol]] >> 2;
                if ((ccol & (txM - 1)) != 0) { row += rowStep; continue; }
                int r1 = row + rowStep, r2 = row + 2 * rowStep,
                    r3 = row + 3 * rowStep;
                if (quad_ok && r3 < row1) {
                    /* all four rows must be candidates at this col */
                    int cand1 = 0, cand2 = 0, cand3 = 0;
                    {
                        int t1 = av1_tx_width[
                            g->lftxsizes[plane][(size_t)(r1 >> subY) *
                                                g->mi_stride + ccol]] >> 2;
                        cand1 = (ccol & (t1 - 1)) == 0;
                    }
                    if (cand1) {
                        int t2 = av1_tx_width[
                            g->lftxsizes[plane][(size_t)(r2 >> subY) *
                                                g->mi_stride + ccol]] >> 2;
                        cand2 = (ccol & (t2 - 1)) == 0;
                    }
                    if (cand2) {
                        int t3 = av1_tx_width[
                            g->lftxsizes[plane][(size_t)(r3 >> subY) *
                                                g->mi_stride + ccol]] >> 2;
                        cand3 = (ccol & (t3 - 1)) == 0;
                    }
                    if (cand3) {
                        lf_params_t pa, pb, pc, pd;
                        int haveA = lf_edge_info(d, plane, 0, row, col, &pa);
                        int haveB = lf_edge_info(d, plane, 0, r1, col, &pb);
                        int haveC = lf_edge_info(d, plane, 0, r2, col, &pc);
                        int haveD = lf_edge_info(d, plane, 0, r3, col, &pd);
                        if (haveA && haveB && haveC && haveD &&
                            pa.fs == pb.fs && pa.fs == pc.fs &&
                            pa.fs == pd.fs) {
                            lf_edge_dispatch_quad_p(d, plane, 0, row, col, &pa,
                                                  r1, col, &pb,
                                                  r2, col, &pc,
                                                  r3, col, &pd);
                            row = r3 + rowStep;
                            continue;
                        }
                        /* no quad: two pair-or-single steps (decisions
                         * already made, no re-run) */
                        if (haveA && haveB && pa.fs == pb.fs)
                            lf_edge_dispatch_pair_p(d, plane, 0, row, col, &pa,
                                                  r1, col, &pb);
                        else {
                            if (haveA)
                                lf_edge_dispatch(d, plane, 0, row, col, &pa);
                            if (haveB)
                                lf_edge_dispatch(d, plane, 0, r1, col, &pb);
                        }
                        if (haveC && haveD && pc.fs == pd.fs)
                            lf_edge_dispatch_pair_p(d, plane, 0, r2, col, &pc,
                                                  r3, col, &pd);
                        else {
                            if (haveC)
                                lf_edge_dispatch(d, plane, 0, r2, col, &pc);
                            if (haveD)
                                lf_edge_dispatch(d, plane, 0, r3, col, &pd);
                        }
                        row = r3 + rowStep;
                        continue;
                    }
                }
                if (r1 < row1) {
                    int cand1 = 0;
                    int t1 = av1_tx_width[
                        g->lftxsizes[plane][(size_t)(r1 >> subY) *
                                            g->mi_stride + ccol]] >> 2;
                    cand1 = (ccol & (t1 - 1)) == 0;
                    if (cand1) {
                        lf_params_t pa, pb;
                        int haveA = lf_edge_info(d, plane, 0, row, col, &pa);
                        int haveB = lf_edge_info(d, plane, 0, r1, col, &pb);
                        if (haveA && haveB && pa.fs == pb.fs) {
                            lf_edge_dispatch_pair_p(d, plane, 0, row, col, &pa,
                                                  r1, col, &pb);
                        } else {
                            if (haveA)
                                lf_edge_dispatch(d, plane, 0, row, col, &pa);
                            if (haveB)
                                lf_edge_dispatch(d, plane, 0, r1, col, &pb);
                        }
                        row = r1 + rowStep;
                        continue;
                    }
                }
                loop_filter_edge(d, plane, 0, row, col);
                row += rowStep;
            }
        }
        return;
    }
#endif
    for (int row = row0; row < row1; row += rowStep) {
        const uint8_t *txrow =
            &g->lftxsizes[plane][(size_t)(row >> subY) * g->mi_stride];
        int col = 0;
        while (col < d->mi.mi_cols) {
            int ccol = col >> subX;
            int txM = av1_tx_width[txrow[ccol]] >> 2;
            if ((ccol & (txM - 1)) == 0) {
                loop_filter_edge(d, plane, 0, row, col);
                col += colStep;
            } else {
                col = ((ccol + txM) & ~(txM - 1)) << subX;
            }
        }
    }
}

/* Chroma pass 1: horizontal edges, row-major, tx-top test inlined in
 * chroma 4x4 units (rrow = row>>subY). Same dual-edge pairing as the
 * luma pass-1 walker, at the chroma walk's colStep stride: edge pairs
 * (col, col+colStep) own chroma column ranges [2c..2c+3] and
 * [2c+4..2c+7] -- disjoint, and consecutive for the u64 taps. */
static void lf_chroma_pass1(av1dec_t *d, int plane, int col0, int col1,
                             int row0, int row1) {
    av1_mi_grid_t *g = &d->mi;
    if (d->lfpack.on) {
        lf_chroma_pass1_list(d, plane, col0, col1, row0, row1);
        return;
    }
    int subX = d->seq.subsampling_x;
    int subY = d->seq.subsampling_y;
    int colStep = (1 << subX);
    int rowStep = (1 << subY);
    if (row1 > d->mi.mi_rows) row1 = d->mi.mi_rows;
    /* keep the band top on the chroma walk grid (rowStep-aligned walk
     * starts at row0 rounded DOWN to a multiple of rowStep); the classic
     * full-range callers pass row0=0 so this changes nothing for them */
    row0 -= row0 % rowStep;
#if defined(__x86_64__) || defined(__i386__)
    static _Thread_local int no_pair = -1;   /* TLS: no init race */
    if (no_pair < 0) no_pair = getenv("BRAN_NO_LFPAIR") ? 1 : 0;
    if (!no_pair && lf_sse2_ok(d)) {
        const int quad_ok = lf_avx2_ok(d) && !no_pair;
        for (int row = row0; row < row1; row += rowStep) {
            const uint8_t *txrow =
                &g->lftxsizes[plane][
                    (size_t)(row >> subY) * g->mi_stride];
            int rrow = row >> subY;
            int col = col0;
            while (col < col1) {
                int txM0 =
                    av1_tx_height[txrow[col >> subX]] >> 2;
                if ((rrow & (txM0 - 1)) != 0) { col += colStep; continue; }
                /* quad attempt: 4 edges at walk cols col, +1, +2, +3
                 * steps = chroma columns 2c..2c+15 (16 contiguous) */
                int colN1 = col + colStep, colN2 = col + 2 * colStep,
                    colN3 = col + 3 * colStep;
                if (quad_ok && colN3 < col1 &&
                    (rrow & (av1_tx_height[txrow[colN1 >> subX]] >> 2) - 1) == 0 &&
                    (rrow & (av1_tx_height[txrow[colN2 >> subX]] >> 2) - 1) == 0 &&
                    (rrow & (av1_tx_height[txrow[colN3 >> subX]] >> 2) - 1) == 0) {
                    lf_params_t pa, pb, pc, pd;
                    int haveA = lf_edge_info(d, plane, 1, row, col, &pa);
                    int haveB = lf_edge_info(d, plane, 1, row, colN1, &pb);
                    int haveC = lf_edge_info(d, plane, 1, row, colN2, &pc);
                    int haveD = lf_edge_info(d, plane, 1, row, colN3, &pd);
                    if (haveA && haveB && haveC && haveD &&
                        pa.fs == pb.fs && pa.fs == pc.fs &&
                        pa.fs == pd.fs) {
                        lf_edge_dispatch_quad_p(d, plane, 1, row, col, &pa,
                                              row, colN1, &pb,
                                              row, colN2, &pc,
                                              row, colN3, &pd);
                    } else {
                        /* no quad: two pair-or-single steps, decisions
                         * already made (no re-run) */
                        if (haveA && haveB && pa.fs == pb.fs)
                            lf_edge_dispatch_pair_p(d, plane, 1, row, col,
                                                  &pa, row, colN1, &pb);
                        else {
                            if (haveA)
                                lf_edge_dispatch(d, plane, 1, row, col,
                                                 &pa);
                            if (haveB)
                                lf_edge_dispatch(d, plane, 1, row, colN1,
                                                 &pb);
                        }
                        if (haveC && haveD && pc.fs == pd.fs)
                            lf_edge_dispatch_pair_p(d, plane, 1, row, colN2,
                                                  &pc, row, colN3, &pd);
                        else {
                            if (haveC)
                                lf_edge_dispatch(d, plane, 1, row, colN2,
                                                 &pc);
                            if (haveD)
                                lf_edge_dispatch(d, plane, 1, row, colN3,
                                                 &pd);
                        }
                    }
                    col = colN3 + colStep;
                    continue;
                }
                if (colN1 < col1) {
                    int txM1 =
                        av1_tx_height[txrow[colN1 >> subX]] >> 2;
                    if ((rrow & (txM1 - 1)) == 0) {
                        lf_params_t pa, pb;
                        int haveA = lf_edge_info(d, plane, 1, row, col, &pa);
                        int haveB =
                            lf_edge_info(d, plane, 1, row, colN1, &pb);
                        if (haveA && haveB && pa.fs == pb.fs) {
                            lf_edge_dispatch_pair_p(d, plane, 1, row, col,
                                                  &pa, row, colN1, &pb);
                        } else {
                            if (haveA)
                                lf_edge_dispatch(d, plane, 1, row, col,
                                                 &pa);
                            if (haveB)
                                lf_edge_dispatch(d, plane, 1, row, colN1,
                                                 &pb);
                        }
                        col = colN1 + colStep;
                        continue;
                    }
                }
                loop_filter_edge(d, plane, 1, row, col);
                col += colStep;
            }
        }
        return;
    }
#endif
    for (int row = row0; row < row1; row += rowStep) {
        const uint8_t *txrow =
            &g->lftxsizes[plane][(size_t)(row >> subY) * g->mi_stride];
        int rrow = row >> subY;
        for (int col = col0; col < col1; col += colStep) {
            int txM = av1_tx_height[txrow[col >> subX]] >> 2;
            if ((rrow & (txM - 1)) == 0)
                loop_filter_edge(d, plane, 1, row, col);
        }
    }
}

/* --- thread runner (same pattern as the tile decoder) --------------- */
#define LF_MAXW 8

/* Worker count: BRAN_NO_LFPAR=1 disables (twin gate), BRAN_THREADS=N
 * pins (shared with the tile decoder), else CPU count capped at 8.
 * Only ever called from the thread that owns the decoder. */
static int lf_worker_count(void) {
    static int cached = -1;
    if (cached < 0) {
        int n = 1;
        const char *e = getenv("BRAN_NO_LFPAR");
        if (e && *e && strcmp(e, "0")) { cached = 0; return cached; }
        e = getenv("BRAN_THREADS");
        if (e && *e) {
            n = atoi(e);
        } else {
#ifdef _WIN32
            SYSTEM_INFO si;
            GetSystemInfo(&si);
            n = (int)si.dwNumberOfProcessors;
            n = av1_lane_budget(n);   /* S-LANE: physical cores */
#else
            n = (int)sysconf(_SC_NPROCESSORS_ONLN);
#endif
        }
        if (n < 1) n = 1;
        if (n > LF_MAXW) n = LF_MAXW;
        cached = n;
    }
    return cached;
}

typedef struct {
    av1dec_t *d;
    void (*fn)(av1dec_t *, void *, int);
    void *ctx;
    int njobs;
    long ticket;
} lf_jobs_t;

static void lf_run_jobs_worker(lf_jobs_t *j) {
    for (;;) {
        long i = __sync_fetch_and_add(&j->ticket, 1);
        if (i >= j->njobs) break;
        j->fn(j->d, j->ctx, (int)i);
    }
}

/* Run fn(d, ctx, job) for job in [0, njobs) on up to nw lanes (worker
 * 0 runs inline on the calling thread). Partial thread-spawn failure
 * degrades to fewer lanes, never to missed jobs: the inline worker
 * drains whatever the tickets leave. */
/* ------------------------------------------------------------------ */
/* Persistent LF/CDEF worker pool.                                     */
/*                                                                     */
/* The spawn-per-phase model cost 3 CreateThread/pthread_create       */
/* rounds per frame (deblock pass 0 + pass 1 + CDEF bands), each      */
/* round spawning (workers-1) threads: on Windows that is ~21 thread  */
/* creations + handle closes EVERY FRAME at 8 workers -- 1-3 ms of    */
/* pure overhead that the decode budget pays in full. The persistent  */
/* pool spawns workers once (lazily, on first parallel dispatch,      */
/* growing to the max lane count ever requested) and reuses them      */
/* across frames, phases and decoder instances via the same semaphore */
/* hand-off protocol as the tile pool:                                 */
/*   dispatcher: cur=&j; post(start) x (lanes-1); drain own tickets;  */
/*               wait(done) x (lanes-1)                                */
/*   worker:     wait(start) -> run tickets on cur -> post(done)      */
/* Semaphore post/wait pairs are full memory barriers, so every       */
/* worker observes the cur pointer set before the posts. Tokens are   */
/* never lost (the semaphore counts), exactly (lanes-1) workers       */
/* consume them per dispatch, and every consumed token is answered by */
/* exactly one done -- the dispatcher cannot return while any worker  */
/* still holds tickets. Job order/dispatch counts are IDENTICAL to    */
/* the spawn model, so the parallel result stays bit-identical.       */
/* ------------------------------------------------------------------ */
#ifdef _WIN32
typedef HANDLE lf_th_t;
typedef HANDLE lf_sem_t;
#define LF_SEM_INIT(s)   (*(s) = CreateSemaphore(NULL, 0, 1 << 30, NULL))
#define LF_SEM_POST(s)   ReleaseSemaphore(*(s), 1, NULL)
#define LF_SEM_WAIT(s)   WaitForSingleObject(*(s), INFINITE)
#else
typedef pthread_t lf_th_t;
typedef sem_t lf_sem_t;
#define LF_SEM_INIT(s)   sem_init((s), 0, 0)
#define LF_SEM_POST(s)   sem_post(s)
#define LF_SEM_WAIT(s)   sem_wait(s)
#endif

typedef struct {
    lf_th_t th[LF_MAXW - 1];
    int nth;              /* workers spawned so far (persistent) */
    lf_sem_t start, done;
    lf_jobs_t *cur;       /* current dispatch (set before posts) */
    volatile int stop;
} lf_pool_t;
static lf_pool_t g_lfpool;

static void lf_pool_worker_body(void) {
    AV1_PROF_OFF();   /* keep the owning thread's prof stack exact */
    for (;;) {
        LF_SEM_WAIT(&g_lfpool.start);
        if (g_lfpool.stop) break;
        lf_run_jobs_worker(g_lfpool.cur);
        LF_SEM_POST(&g_lfpool.done);
    }
}
#ifdef _WIN32
static DWORD WINAPI lf_pool_worker(LPVOID arg) {
    (void)arg; lf_pool_worker_body(); return 0;
}
#else
static void *lf_pool_worker(void *arg) {
    (void)arg; lf_pool_worker_body(); return NULL;
}
#endif

/* Grow the pool to `want` extra workers (bounded by LF_MAXW-1).
 * Returns the number of pool workers available. First call also
 * initializes the semaphores. Spawn failure degrades the lane count,
 * never the job set (the inline worker drains all tickets). */
static int lf_pool_grow(int want) {
    if (want > LF_MAXW - 1) want = LF_MAXW - 1;
    if (want < 0) want = 0;
    if (g_lfpool.nth == 0 && want > 0) {
        LF_SEM_INIT(&g_lfpool.start);
        LF_SEM_INIT(&g_lfpool.done);
        g_lfpool.stop = 0;
        g_lfpool.cur = NULL;
    }
    while (g_lfpool.nth < want) {
#ifdef _WIN32
        lf_th_t t = CreateThread(NULL, 0, lf_pool_worker, NULL, 0, NULL);
        if (!t) break;
#else
        lf_th_t t;
        if (pthread_create(&t, NULL, lf_pool_worker, NULL) != 0) break;
#endif
        g_lfpool.th[g_lfpool.nth] = t;
        g_lfpool.nth++;
    }
    return g_lfpool.nth;
}

/* ------------------------------------------------------------------ */
/* foundry-lane LF dispatch board. */
/*                                                                      */
/* When the foundry is active, LF/CDEF/LR band jobs run on the FOUNDRY */
/* LANES instead of the private pool: the claimer publishes the ticket */
/* machine BY VALUE into its per-lane slot, wakes the lanes, and       */
/* drains tickets itself while waiting; every lane's ff_find_work      */
/* step 0 drains any active board. Job sets and ticket order are       */
/* IDENTICAL to the pool dispatch -- bit-identical output, only the    */
/* worker set changes.                                                  */
/*                                                                      */
/* Lifetime: the board owns lf_jobs_t by value (no stack pointers).    */
/* done-counting pairs 1:1 with the ticket machine (exactly njobs      */
/* claims, exactly njobs increments), so the claimer cannot exit       */
/* before every runner finished, and a slot is only ever reused after  */
/* its machine fully drained (same-lane serial publishes). Stragglers  */
/* from an older machine can only touch a NEWER machine on the same    */
/* slot -- where they run and count a genuine new job (helping).       */
/* ------------------------------------------------------------------ */
typedef struct {
    lf_jobs_t jobs;        /* by value: board-owned */
    volatile int active;   /* 1 = published (slot owned by a claimer) */
    volatile int done;     /* completed jobs for the current machine */
    volatile int helpers;  /* threads inside this slot's ticket loop */
} lf_board_t;
#define LF_BOARD_N 17        /* slot 0 = off-lane; 1..16 = lanes 0..15 */

static lf_board_t g_lf_board[LF_BOARD_N];

/* twin: BRAN_LFPOOL=1 pins the private pool ( behavior) */
static int lf_pool_pinned(void) {
    static int cached = -1;
    if (cached < 0) {
        const char *e = getenv("BRAN_LFPOOL");
        cached = (e && *e && strcmp(e, "0")) ? 1 : 0;
    }
    return cached;
}

/* drain every active board (lane find_work step 0 + the claimer's
 * wait loop). Returns jobs completed. Quiescence contract: a helper
 * counts itself in (helpers++), RE-CHECKS active (a machine that
 * retired between the two loads is skipped -- its fields belong to a
 * claimer that already quiesced the slot), and counts itself out.
 * The claimer waits helpers==0 after retiring its machine, so the
 * next machine's field writes are exclusive to the claimer. */
int av1_lf_board_help_all(void) {
    int did = 0;
    { extern volatile int g_av1_site; g_av1_site = 43; }
    for (int k = 0; k < LF_BOARD_N; k++) {
        lf_board_t *bs = &g_lf_board[k];
        if (!__atomic_load_n(&bs->active, __ATOMIC_ACQUIRE)) continue;
        __sync_fetch_and_add(&bs->helpers, 1);
        if (__atomic_load_n(&bs->active, __ATOMIC_ACQUIRE)) {
            lf_jobs_t *j = &bs->jobs;
            for (;;) {
                long i = __sync_fetch_and_add(&j->ticket, 1);
                if (i >= j->njobs) break;
                j->fn(j->d, j->ctx, (int)i);
                __sync_fetch_and_add(&bs->done, 1);
                av1_progress_stamp();   /* job completed */
                did++;
            }
        }
        __sync_fetch_and_sub(&bs->helpers, 1);
    }
    return did;
}

/* claimer: publish, help, wait (helping ALL boards meanwhile so
 * progress never depends on lanes arriving). Returns 1 on dispatch. */
static int lf_run_jobs_board(av1dec_t *d,
                             void (*fn)(av1dec_t *, void *, int),
                             void *ctx, int njobs) {
    int lane = av1ff_lane_id();
    lf_board_t *bs = &g_lf_board[(lane >= 0 && lane < 16) ? lane + 1 : 0];
    if (__atomic_load_n(&bs->active, __ATOMIC_ACQUIRE)) return 0;
    bs->jobs.d = d; bs->jobs.fn = fn; bs->jobs.ctx = ctx;
    bs->jobs.njobs = njobs; bs->jobs.ticket = 0;
    __atomic_store_n(&bs->done, 0, __ATOMIC_RELAXED);
    __atomic_store_n(&bs->active, 1, __ATOMIC_RELEASE);   /* publish */
    av1ff_wake();               /* sleeping lanes -> find_work step 0 */
    /* r25 -- the claimer's ABSOLUTE wait cap (the rt_help pattern):
     * the progress watchdog alone cannot bound this wait when a
     * PARTIAL wedge keeps other nodes stamping the global clock;
     * LF jobs are ms-scale, so ten seconds of wall time is a wedge
     * by definition. */
    long long lf_t0 = av1_progress_now_ms();
    for (;;) {
        { extern volatile int g_av1_site; g_av1_site = 41; }
        av1_lf_board_help_all();   /* our own board included */
        if (__atomic_load_n(&bs->done, __ATOMIC_ACQUIRE) >= njobs)
            break;
        /* the claimer can always finish its own tickets, so this
         * wait is only unbounded if a job's fn wedged (the garbage-
         * state class). The watchdog bails; the frame is already dead
         * via the decoder's err flag in that scenario. */
        if (av1_progress_dead() ||
            av1_progress_now_ms() - lf_t0 > 10000) break;
#if defined(__x86_64__) || defined(__i386__)
        __builtin_ia32_pause();
#endif
        /* short wait (jobs are ms-scale): yield the core to helpers */
#ifdef _WIN32
        SwitchToThread();
#else
        sched_yield();
#endif
    }
    __atomic_store_n(&bs->active, 0, __ATOMIC_RELEASE);
    /* b: quiesce -- no straggler may be inside the ticket loop
     * when this slot's NEXT machine starts (the done-reset / field
     * rewrites must be exclusive). Bounded: helpers only run tickets
     * and exit, never block. */
    while (__atomic_load_n(&bs->helpers, __ATOMIC_ACQUIRE) != 0) {
        { extern volatile int g_av1_site; g_av1_site = 42; }
        if (av1_progress_dead()) break;   
#if defined(__x86_64__) || defined(__i386__)
        __builtin_ia32_pause();
#endif
#ifdef _WIN32
        SwitchToThread();
#else
        sched_yield();
#endif
    }
    return 1;
}

static void lf_run_jobs(av1dec_t *d, void (*fn)(av1dec_t *, void *, int),
                        void *ctx, int njobs, int nw) {
    lf_jobs_t j;
    j.d = d; j.fn = fn; j.ctx = ctx; j.njobs = njobs; j.ticket = 0;
    /* defense-in-depth: an entropy-grind decode NEVER
     * dispatches pool or board work. The private pool's job
     * descriptor lives on THIS thread's stack and g_lfpool.cur is
     * process-global single-dispatcher state -- a second concurrent
     * dispatcher (the grind thread racing the video thread) tears
     * the stack jobs through the same g_lfpool.cur and writes LF
     * output through stale pointers (the rapid-seek corruption
     * class). The caller-side gate (av1dec.c decode_one_frame)
     * already skips the whole filter stage; this is the belt to
     * that braces: any future pixel path on a grind decoder
     * degrades to the inline drain, bit-exact, zero contention. */
    if (njobs >= 2 && !d->entropy_only &&
        !lf_pool_pinned() && av1ff_running()
        && lf_run_jobs_board(d, fn, ctx, njobs))
        return;
    int extra = d->entropy_only ? 0 : lf_pool_grow(nw - 1);
    if (extra < 1) {              /* no workers: inline drains everything */
        lf_run_jobs_worker(&j);
        return;
    }
    g_lfpool.cur = &j;            /* stable until all dones are collected */
    for (int i = 0; i < extra; i++) LF_SEM_POST(&g_lfpool.start);
    lf_run_jobs_worker(&j);
    for (int i = 0; i < extra; i++) LF_SEM_WAIT(&g_lfpool.done);
}

/* LR worker count: BRAN_NO_LRPAR=1 disables (twin gate), BRAN_THREADS=N
 * pins (shared with the tile decoder + deblock), else CPU count capped
 * at LF_MAXW. Only ever called from the thread that owns the decoder. */
static int lr_worker_count(void) {
    static int cached = -1;
    if (cached < 0) {
        int n = 1;
        const char *e = getenv("BRAN_NO_LRPAR");
        if (e && *e && strcmp(e, "0")) { cached = 0; return cached; }
        e = getenv("BRAN_THREADS");
        if (e && *e) {
            n = atoi(e);
        } else {
#ifdef _WIN32
            SYSTEM_INFO si;
            GetSystemInfo(&si);
            n = (int)si.dwNumberOfProcessors;
            n = av1_lane_budget(n);   /* S-LANE: physical cores */
#else
            n = (int)sysconf(_SC_NPROCESSORS_ONLN);
#endif
        }
        if (n < 1) n = 1;
        if (n > LF_MAXW) n = LF_MAXW;
        cached = n;
    }
    return cached;
}

/* Stripe-parallel LR (LF pool).
 *
 * Independence proof (all per PLANE; planes are handled separately):
 *  - Filtering: every unit rect writes only its own rows of d->lrbuf[p]
 *    and reads only cdefP (UpscaledCdefFrame) / currP
 *    (UpscaledCurrFrame) via lr_source, which clamps out-of-stripe
 *    rows to currP and NEVER reads another unit's output -- so
 *    (stripe, unit-column) rects are mutually independent and the
 *    stripe jobs (one job per stripe, copy_inactive=1) write disjoint
 *    g_lrbuf row ranges with no ordering constraints.
 *  - The full-plane pre-copy is ELIMINATED in this path: unit rects
 *    tile [0, planeW) exactly, and active filters overwrite their
 *    whole rect, so per-unit copy-or-filter writes the identical
 *    bytes with half the bandwidth when units are active.
 *  - Unrestored planes copy cdefP -> d->cur[p] as their own phase-1
 *    jobs (disjoint plane buffers; skipped when cdefP == d->cur[p]).
 *  - Copy-back (d->lrbuf[p] -> d->cur[p]) is a SEPARATE phase after
 *    the join: stripe k's filtering reads currP rows up to 2 outside
 *    the stripe (stripe-boundary rows owned by the NEIGHBOUR
 *    stripes), so writing filtered rows into d->cur[p] before every
 *    stripe finished would race those reads. Row-band jobs.
 * BRAN_NO_LRPAR=1 drains the same jobs inline (sequential twin). */
#define LR_MAX_JOBS 400

typedef struct {
    int plane;
    int k;                      /* stripe index; < 0 = unrestored copy */
    const uint8_t *cdef, *curr;
    uint8_t *dst;
} lr_job_t;

static void lr_phase1_job(av1dec_t *d, void *ctx, int idx) {
    const lr_job_t *j = (const lr_job_t *)ctx + idx;
    if (j->k < 0) {
        /* unrestored plane: LrFrame[plane] = CdefFrame[plane] */
        av1_frame_t *fr = &d->fr;
        const int p = j->plane;
        const int stride = p ? d->c_stride : d->y_stride;
        const int subX = p ? d->seq.subsampling_x : 0;
        const int subY = p ? d->seq.subsampling_y : 0;
        const int planeW = (fr->upscaled_width + subX) >> subX;
        const int planeH = (fr->frame_height + subY) >> subY;
        for (int i = 0; i < planeH; i++)
            memcpy(d->cur[p] + (size_t)i * stride,
                   j->cdef + (size_t)i * stride, (size_t)planeW);
        return;
    }
    lr_stripe(d, j->plane, j->cdef, j->curr, j->dst, j->k, 1);
}

typedef struct {
    int plane, lo, hi;
} lr_copyjob_t;

static void lr_phase2_job(av1dec_t *d, void *ctx, int idx) {
    const lr_copyjob_t *j = (const lr_copyjob_t *)ctx + idx;
    av1_frame_t *fr = &d->fr;
    const int p = j->plane;
    const int stride = p ? d->c_stride : d->y_stride;
    const int subX = p ? d->seq.subsampling_x : 0;
    const int planeW = (fr->upscaled_width + subX) >> subX;
    for (int i = j->lo; i < j->hi; i++)
        memcpy(d->cur[p] + (size_t)i * stride,
               d->lrbuf[p] + (size_t)i * stride, (size_t)planeW);
}

/* Frame-level loop restoration (spec 7.17). cdefP = UpscaledCdefFrame,
 * currP = UpscaledCurrFrame (pre-CDEF, deblocked). The result replaces
 * the frame in d->cur. */
static void lr_filter_frame(av1dec_t *d, const uint8_t *cdefP[3],
                            const uint8_t *currP[3]) {
    av1_frame_t *fr = &d->fr;
    const size_t yb = (size_t)d->y_stride * d->buf_h;
    const size_t cb = (size_t)d->c_stride * (d->buf_h / 2);
    if (!d->lrbuf[0] || yb > d->lrbuf_cap_y) {
        uint8_t *np = (uint8_t *)realloc(d->lrbuf[0], yb);
        if (!np) return;
        d->lrbuf[0] = np;
        d->lrbuf_cap_y = yb;
    }
    if (d->planes > 1 && (!d->lrbuf[1] || cb > d->lrbuf_cap_c)) {
        uint8_t *n1 = (uint8_t *)realloc(d->lrbuf[1], cb);
        uint8_t *n2 = (uint8_t *)realloc(d->lrbuf[2], cb);
        if (!n1 || !n2) { free(n1); free(n2); return; }
        d->lrbuf[1] = n1;
        d->lrbuf[2] = n2;
        d->lrbuf_cap_c = cb;
    }
    int no_lr = getenv("BRAN_NO_LR") ? 1 : 0;

    /* ---- stripe-parallel path (see the threading note above) ---- */
#if !defined(AV1_BLKDBG) && !defined(AV1_CANARY) && !defined(AV1_PRED_DUMP)
    if (fr->frame_height <= 8192 && fr->upscaled_width <= 16384) {
        int nw = lr_worker_count();
        if (nw >= 2) {
            lr_job_t jobs[LR_MAX_JOBS];
            int nj = 0;
            int ok = 1;
            for (int p = 0; p < d->planes && ok; p++) {
                if (no_lr || fr->lr_type[p] == 0 || !d->lr_units[p]) {
                    if (cdefP[p] != d->cur[p] && nj < LR_MAX_JOBS) {
                        jobs[nj].plane = p;
                        jobs[nj].k = -1;
                        jobs[nj].cdef = cdefP[p];
                        jobs[nj].curr = currP[p];
                        jobs[nj].dst = d->cur[p];
                        nj++;
                    }
                    continue;
                }
                const int subY = p ? d->seq.subsampling_y : 0;
                const int planeH =
                    (fr->frame_height + subY)
                        >> (subY + av1_pfit(d, p));
                for (int k = 0;; k++) {
                    if ((-8 + 64 * k) >> (subY + av1_pfit(d, p))
                        >= planeH)
                        break;
                    if (nj >= LR_MAX_JOBS) { ok = 0; break; }
                    jobs[nj].plane = p;
                    jobs[nj].k = k;
                    jobs[nj].cdef = cdefP[p];
                    jobs[nj].curr = currP[p];
                    jobs[nj].dst = d->lrbuf[p];
                    nj++;
                }
            }
            if (ok) {
                lf_run_jobs(d, lr_phase1_job, jobs, nj, nw);

                /* phase 2: copy-back row bands per restored plane */
                lr_copyjob_t cjobs[3 * LF_MAXW];
                int nc = 0;
                for (int p = 0; p < d->planes; p++) {
                    if (no_lr || fr->lr_type[p] == 0 || !d->lr_units[p])
                        continue;
                    const int subY = p ? d->seq.subsampling_y : 0;
                    const int planeH =
                        (fr->frame_height + subY) >> subY;
                    int nb = nw;
                    if (nb > planeH) nb = planeH;
                    if (nb < 1) nb = 1;
                    for (int b = 0; b < nb && nc < 3 * LF_MAXW; b++) {
                        int lo = b * planeH / nb;
                        int hi = (b + 1) * planeH / nb;
                        if (b == nb - 1) hi = planeH;
                        if (hi <= lo) continue;
                        cjobs[nc].plane = p;
                        cjobs[nc].lo = lo;
                        cjobs[nc].hi = hi;
                        nc++;
                    }
                }
                if (nc) lf_run_jobs(d, lr_phase2_job, cjobs, nc, nw);
                return;
            }
            /* job cap blown (hostile geometry): fall through to the
             * sequential fallback below */
        }
    }
#endif

    /* ---- sequential fallback (also the BRAN_NO_LRPAR twin when the
     * pool is disabled): original per-plane driver + copy-back ---- */
    for (int p = 0; p < d->planes; p++) {
        if (no_lr || (p == 0 && av1_lf_luma_off(d)) ||
            fr->lr_type[p] == 0 || !d->lr_units[p]) {
            /* plane not restored: LrFrame[plane] = CdefFrame[plane];
             * copy the CDEF result into the current frame buffer */
            if (cdefP[p] != d->cur[p]) {
                const int stride = p ? d->c_stride : d->y_stride;
                const int subX = p ? d->seq.subsampling_x : 0;
                const int subY = p ? d->seq.subsampling_y : 0;
                const int planeW =
                    (fr->upscaled_width + subX)
                        >> (subX + av1_pfit(d, p));
                const int planeH =
                    (fr->frame_height + subY)
                        >> (subY + av1_pfit(d, p));
                for (int i = 0; i < planeH; i++)
                    memcpy(d->cur[p] + (size_t)i * stride,
                           cdefP[p] + (size_t)i * stride, (size_t)planeW);
            }
            continue;
        }
        lr_filter_plane(d, p, cdefP[p], currP[p], d->lrbuf[p]);
        /* move the restored plane back into the current frame buffer */
        uint8_t *dst = d->cur[p];
        const int stride = p ? d->c_stride : d->y_stride;
        const int subX = p ? d->seq.subsampling_x : 0;
        const int subY = p ? d->seq.subsampling_y : 0;
        const int planeW =
            (fr->upscaled_width + subX)
                >> (subX + av1_pfit(d, p));
        const int planeH =
            (fr->frame_height + subY)
                >> (subY + av1_pfit(d, p));
        for (int i = 0; i < planeH; i++)
            memcpy(dst + (size_t)i * stride, d->lrbuf[p] + (size_t)i * stride,
                   (size_t)planeW);
    }
}

/* One band job: pass 0 = MI row band [lo,hi) of one plane; pass 1 =
 * MI col strip [lo,hi) of one plane. plane 0 = luma. */
typedef struct {
    int plane;
    int lo, hi;
} lf_band_t;

static void lf_pass0_job(av1dec_t *d, void *ctx, int idx) {
    const lf_band_t *b = (const lf_band_t *)ctx + idx;
    if (b->plane == 0) lf_luma_pass0(d, b->lo, b->hi);
    else lf_chroma_pass0(d, b->plane, b->lo, b->hi);
}

static void lf_pass1_job(av1dec_t *d, void *ctx, int idx) {
    const lf_band_t *b = (const lf_band_t *)ctx + idx;
    if (b->plane == 0) lf_luma_pass1(d, b->lo, b->hi, 0, d->mi.mi_rows);
    else lf_chroma_pass1(d, b->plane, b->lo, b->hi, 0, d->mi.mi_rows);
}

/* Parallel deblock driver: phase A = pass 0 bands of every active
 * plane (row-parallel), join, phase B = pass 1 strips (col-parallel),
 * join. Band/strip bounds are multiples of the plane's row/colStep so
 * chroma walks stay aligned; every job's edge set + order equals the
 * sequential walk restricted to that range (proof at the top).
 *
 * Job sizing is a cache question, not just a balance question:
 * pass 1 jobs walk row-major inside their strip, so a strip's row
 * visit touches a CONTIGUOUS column range. Narrow strips (8 MI) make
 * every job stride the whole frame height one line per row -- no
 * spatial locality, and the L3 churn leaks into the next frame's
 * tile decode (measured: tile stage +15% with 15 narrow strips on
 * 2 cores). So pass 1 strips are ~one per worker (wide, contiguous);
 * pass 0 bands stay 8 MI tall (their rows are contiguous regardless
 * of band height). */
/* one pass per call, lists prebuilt for BOTH passes. had to
 * rebuild the shared E arrays between the phases (build(0) -> pass 0
 * -> build(1) -> pass 1); the merged staging builds the pass-0 and
 * pass-1 lists together before the first walker runs, so this driver
 * only consumes. Per-plane pass-0-before-pass-1 order is preserved
 * for any cross-plane interleaving (filtering never crosses planes),
 * so the output is unchanged. */
static void lf_deblock_parallel(av1dec_t *d, int nw, int pass) {
    av1_frame_t *fr = &d->fr;
    /* active planes: same gates as the sequential loop (incl. the
     * v7 chroma-only rule: the luma plane is excluded when
     * av1_lf_luma_off) */
    int act[3], nact = 0;
    if ((fr->loop_filter_level[0] || fr->loop_filter_level[1])
        && (!av1_lf_luma_off(d) || d->lf_ydb_p))
        act[nact++] = 0;
    for (int p = 1; p < d->planes && p < 3; p++)
        if (fr->loop_filter_level[1 + p]) act[nact++] = p;
    if (nact == 0) return;

    lf_band_t jobs[3 * ((1024 + 7) / 8)];   /* hard frame cap: 4096 MI */
    int nj = 0;

    if (pass == 0) {
        /* pass 0 bands, 8 MI tall (32 px luma) */
        for (int a = 0; a < nact; a++) {
            int plane = act[a];
            int step = plane ? (1 << d->seq.subsampling_y) : 1;
            /* 32-MI pass-0 bands (was 8). Band bounds only
             * gate which edges a job owns; vertically adjacent pass-0
             * edges never interact (disjoint 4-row groups), so any
             * band height is order-safe (the LFPACK equivalence class
             * is untouched -- bucket order within a band is what the
             * proof covers, and it is unchanged). 32 MI quarters the
             * per-(band,col) bucket bisects and gives quad/run
             * formation a full superblock column of headroom. Job
             * count bound: the 4096-MI frame cap gives 128 bands x 3
             * planes = 384 = jobs[] capacity exactly (8-MI bands
             * overflowed jobs[] for >= 1081-MI frames at 3 planes --
             * latent, now closed). */
            int bh = 32;
            while (bh % step) bh++;   /* keep band bounds on walk grid */
            for (int lo = 0; lo < d->mi.mi_rows; lo += bh) {
                int hi = lo + bh;
                if (hi > d->mi.mi_rows) hi = d->mi.mi_rows;
                jobs[nj].plane = plane;
                jobs[nj].lo = lo;
                jobs[nj].hi = hi;
                nj++;
            }
        }
        lf_run_jobs(d, lf_pass0_job, jobs, nj, nw);
    } else {
        /* pass 1 strips, ~nw wide strips per plane: each job's row
         * visit spans a contiguous half/eighth of the row. Round the
         * strip width up to the walk's colStep grid. */
        for (int a = 0; a < nact; a++) {
            int plane = act[a];
            int step = plane ? (1 << d->seq.subsampling_x) : 1;
            int miW = d->mi.mi_cols;
            int nstrip = nw > 0 ? nw : 1;
            if (nstrip > (miW + 7) / 8) nstrip = (miW + 7) / 8; /* cap */
            if (nstrip < 1) nstrip = 1;
            int sw = (miW + nstrip - 1) / nstrip;
            while (sw % step) sw++;
            for (int lo = 0; lo < miW; lo += sw) {
                int hi = lo + sw;
                if (hi > miW) hi = miW;
                jobs[nj].plane = plane;
                jobs[nj].lo = lo;
                jobs[nj].hi = hi;
                nj++;
            }
        }
        lf_run_jobs(d, lf_pass1_job, jobs, nj, nw);
    }
}

/* ------------------------------------------------------------------ */
/* CDEF row-band parallel driver                                       */
/* ------------------------------------------------------------------ */
/* CDEF worker count: same env contract as deblock (BRAN_THREADS pins,
 * CPU count capped at LF_MAXW) but gated separately so the twin gates
 * stay independent: BRAN_NO_CDEFPAR=1 forces the sequential walk. */
static int cdef_worker_count(void) {
    static int cached = -1;
    if (cached < 0) {
        int n = 1;
        const char *e = getenv("BRAN_NO_CDEFPAR");
        if (e && *e && strcmp(e, "0")) { cached = 0; return cached; }
        e = getenv("BRAN_THREADS");
        if (e && *e) {
            n = atoi(e);
        } else {
#ifdef _WIN32
            SYSTEM_INFO si;
            GetSystemInfo(&si);
            n = (int)si.dwNumberOfProcessors;
            n = av1_lane_budget(n);   /* S-LANE: physical cores */
#else
            n = (int)sysconf(_SC_NPROCESSORS_ONLN);
#endif
        }
        if (n < 1) n = 1;
        if (n > LF_MAXW) n = LF_MAXW;
        cached = n;
    }
    return cached;
}

/* the cdef_row copy-only test (idx<0 / 4-mi skip /
 * zero-strength index) as a predicate, shared by the walk and the
 * pair lookahead below. */
static inline int cdef_copy_only(av1dec_t *d, int r, int c, int idx) {
    av1_mi_grid_t *g = &d->mi;
    const uint8_t *czero = d->fr.cdef_zero;
    if (idx < 0) return 1;
    size_t m = (size_t)r * g->mi_stride + c;
    int copyOnly = g->skips[m] && g->skips[m + 1] &&
                   g->skips[m + g->mi_stride] &&
                   g->skips[m + g->mi_stride + 1];
    if (!copyOnly) copyOnly = czero[idx];
    return copyOnly;
}

/* does a filtered block with this index run the direction search? */
static inline int cdef_dir_needed(av1dec_t *d, int idx) {
    return d->fr.cdef_y_pri[idx] != 0 ||
           (d->planes > 1 && d->fr.cdef_uv_pri[idx] != 0);
}

/* pairing gate: ON by default. BRAN_NO_CDEFDIRX2=1 sends
 * every block through the 1-block kernels (A/B gate).  tools/cdefx2test.c
 * checks both x2 kernels against the scalar and the 1-block twins on
 * 18000 random/adversarial pairs at 8 and 10 bit (0 mismatches). */
static int cdef_dir_x2_enabled(void) {
    static _Thread_local int cached = -1;
    if (cached < 0) cached = (getenv("BRAN_NO_CDEFDIRX2") == NULL);
    return cached;
}

/* DFD v6: the paired direction kernels assume two 8-pixel-spaced
 * native blocks; under the folded luma the blocks sit 4 fit pixels
 * apart, so the x2 twins are WRONG there -- the v6 luma always takes
 * the single-block kernels (correct, slightly slower). */
static int cdef_dir_x2_ok(av1dec_t *d) {
    return cdef_dir_x2_enabled()
        && !(d->fit_sh && d->dfd_v6 && !d->dfd_v3);
}

#ifdef CDEFPAIR_CENSUS
/* sizing only (av1bench_census): how many pairs could also
 * share one chroma filter pass -- both chroma-filtered, same cdef_idx
 * (same uv strengths + damping), same direction, both chroma blocks
 * interior.  g_cpair[5] = filtered blocks that ran singly. */
static long g_cpair[6];
static void cpair_dump(void) {
    fprintf(stderr, "CPAIR dir-pairs=%ld both-chroma=%ld same-idx=%ld "
            "same-idx+dir=%ld interior=%ld  single-blocks=%ld\n",
            g_cpair[0], g_cpair[1], g_cpair[2], g_cpair[3], g_cpair[4],
            g_cpair[5]);
}
static void cpair_count(av1dec_t *d, int r, int c, int c2, int idx,
                        int idx2, int dirA, int dirB) {
    static int hooked = 0;
    if (!hooked) { hooked = 1; atexit(cpair_dump); }
    (void)c2;
    g_cpair[0]++;
    if ((d->fr.cdef_uv_pri[idx] | d->fr.cdef_uv_sec[idx]) &&
        (d->fr.cdef_uv_pri[idx2] | d->fr.cdef_uv_sec[idx2]))
        g_cpair[1]++;
    else
        return;
    if (idx == idx2) g_cpair[2]++; else return;
    if (dirA == dirB || (d->fr.cdef_uv_pri[idx] == 0)) g_cpair[3]++; else return;
    av1_seq_t *s = &d->seq;
    if (s->subsampling_x == 1 && s->subsampling_y == 1) {
        int cx0 = (c * AV1_MI_SIZE) >> 1, cy0 = (r * AV1_MI_SIZE) >> 1;
        int maxX = ((d->mi.mi_cols * AV1_MI_SIZE) >> 1) - 1;
        int maxY = ((d->mi.mi_rows * AV1_MI_SIZE) >> 1) - 1;
        if ((cx0 - 2 >= 0) && (cy0 - 2 >= 0) && (cx0 + 8 + 1 <= maxX) &&
            (cy0 + 4 + 1 <= maxY))
            g_cpair[4]++;
    }
}
#endif

/* One r step (8 luma rows) of the CDEF walk: exactly the old loop
 * body -- copy-only runs merged into one wide memcpy per row,
 * filtered blocks through cdef_block(). CDEF is uniquely parallel-
 * friendly: every 8x8 block READS the deblocked frame (d->cur; taps
 * may reach 2px outside the block) and WRITES only its own 8x8 into
 * the separate g_cdef scratch -- no block ever reads CDEF output --
 * so distinct r bands touch disjoint output rows and share only
 * read-only inputs. The per-band visit order equals the sequential
 * walk restricted to that band, so the result is bit-identical for
 * any worker count. (The taps memo cache is _Thread_local, see
 * cdef_get_taps.) */
static void cdef_row(av1dec_t *d, int r) {
    av1_mi_grid_t *g = &d->mi;
    const int step4 = 2;   /* 8x8 in 4x4 units */
    int runStart = -1;
    /* baseR is row-invariant; the SB-column cdef_idx read
     * runs once per 64px SB column (cdef_idx is constant across the
     * 8 block steps of one SB column -- the & ~15 grid cell is the
 * same for all of them); and the strength-index identity is
     * the precomputed fr.cdef_zero[idx] byte (built at cdef_params
     * with the same plane mask and the same four arrays -- identical
     * verdict, 1 load instead of 4 loads + 3 ORs per block). */
    const int baseR = r & ~15;
    int idx = -2;
    for (int c = 0; c < d->mi.mi_cols; c += step4) {
        if ((c & 15) == 0 || idx == -2) {
            int baseC = c & ~15;
            idx = g->cdef_idx[(size_t)baseR * g->mi_stride + baseC];
        }
        int copyOnly = cdef_copy_only(d, r, c, idx);
        if (copyOnly) {
            if (runStart < 0) runStart = c;
            continue;
        }
        if (runStart >= 0) {
            cdef_copy_run(d, r, runStart, (c - runStart) / step4);
            runStart = -1;
        }
#if defined(__x86_64__) || defined(_M_X64)
        /* two adjacent filtered blocks that both need
         * the direction search take it together -- one register set
         * for both (cdef_direction_*_x2).  The lookahead reads only
         * the neighbour's own cdef_idx / skips / strengths, so the
         * pairing decision is a pure function of the row and every
         * block still gets the direction its own 8x8 samples decide. */
        if (cdef_dir_x2_ok(d) && c + step4 < d->mi.mi_cols &&
            cdef_dir_needed(d, idx)) {
            int c2 = c + step4;
            int idx2 = idx;
            if ((c2 & 15) == 0)
                idx2 = g->cdef_idx[(size_t)baseR * g->mi_stride + (c2 & ~15)];
            if (idx2 >= 0 && cdef_dir_needed(d, idx2) &&
                !cdef_copy_only(d, r, c2, idx2)) {
                int dv[2], vv[2];
                if (cdef_have_avx512())
                    cdef_direction_avx512_x2(d, r, c, dv, vv);
                else if (cdef_have_avx2())
                    cdef_direction_avx2_x2(d, r, c, dv, vv);
                else
                    goto single;
                cdef_block_dv(d, r, c, idx, dv[0], vv[0]);
                cdef_block_dv(d, r, c2, idx2, dv[1], vv[1]);
#ifdef CDEFPAIR_CENSUS
                cpair_count(d, r, c, c2, idx, idx2, dv[0], dv[1]);
#endif
                idx = idx2;   /* B may have opened a new SB column */
                c += step4;   /* the for-increment steps past block B */
                continue;
            }
        }
    single:
#ifdef CDEFPAIR_CENSUS
        if (!cdef_copy_only(d, r, c, idx)) g_cpair[5]++;
#endif
#endif
        cdef_block(d, r, c, idx);
    }
    if (runStart >= 0) {
        /* flush the trailing run: number of loop steps from runStart
         * to mi_cols (exclusive), step 2 */
        int n = (d->mi.mi_cols - runStart + step4 - 1) / step4;
        cdef_copy_run(d, r, runStart, n);
    }
}

typedef struct { int lo, hi; } cdef_band_t;

static void cdef_band_job(av1dec_t *d, void *ctx, int idx) {
    const cdef_band_t *b = (const cdef_band_t *)ctx + idx;
    for (int r = b->lo; r < b->hi; r += 2) cdef_row(d, r);
}

/* Run the CDEF walk over all r in [0, mi_rows), step 2. Row-band
 * parallel when >1 worker; bands are 8 r-steps (64 luma rows) tall --
 * enough work per job at 1080p (~0.12ms/step full-filter) to amortize
 * spawn, small enough to balance; widened to ~one band per worker on
 * short frames. Hard cap 272 bands (4096-MI frames). */
static void cdef_run_rows(av1dec_t *d) {
    int nw = 0;
#if !defined(AV1_BLKDBG) && !defined(AV1_CANARY) && !defined(AV1_LFDBG)
    /* same contract as deblock: debug/canary builds stay sequential
     * (deterministic instrumentation); tiny frames are not worth the
     * thread spawns. jobs[] holds 272 bands: 16..4096 MI rows. */
    if (d->mi.mi_rows >= 16 && d->mi.mi_rows <= 4096)
        nw = cdef_worker_count();
#endif
    int rsteps = (d->mi.mi_rows + 1) / 2;
    if (nw <= 1 || rsteps <= 8) {
        for (int r = 0; r < d->mi.mi_rows; r += 2) cdef_row(d, r);
        return;
    }
    int bh = 8;
    int nband = (rsteps + bh - 1) / bh;
    if (nband > 272) { bh = (rsteps + 271) / 272; nband = (rsteps + bh - 1) / bh; }
    if (nband < nw) {
        bh = (rsteps + nw - 1) / nw;
        if (bh < 1) bh = 1;
        nband = (rsteps + bh - 1) / bh;
    }
    cdef_band_t jobs[272];
    int nj = 0;
    for (int lo = 0; lo < rsteps && nj < 272; lo += bh) {
        int hi = lo + bh;
        if (hi > rsteps) hi = rsteps;
        jobs[nj].lo = lo * 2;    /* band bounds back in r units (even) */
        jobs[nj].hi = hi * 2;
        nj++;
    }
    lf_run_jobs(d, cdef_band_job, jobs, nj, nw);
}

/* ------------------------------------------------------------------ */
/* Frame-level loop filter chain                                       */
/* ------------------------------------------------------------------ */
/* ------------------------------------------------------------------ */
/* per-band LF pipeline: deblock + CDEF overlapped with the tile */
/* stage.                                                             */
/*                                                                     */
/* With the entropy/recon task split, spare tile-pool workers */
/* drain recon bands via rt_help while entropy still decodes later    */
/* bands. The LF stage, however, waited for the WHOLE frame -- on     */
/* entire entropy window and then paid a full deblock+CDEF tail       */
/* after it. This module runs LF in the same window: rt_help now      */
/* also claims LF band work as its dependencies complete.             */
/*                                                                     */
/* Band = SB row (16 MI rows at 64px SB, 32 at 128px), matching the   */
/* recon band grid. Dependency chain (all proved write-disjoint or    */
/* order-preserving against the sequential walk):                      */
/*   pass0(b)  after recon(b)          [vertical edges, rows 4r..4r+3 */
/*                                      of band b only; bands run in  */
/*                                      any order]                     */
/*   pass1(b)  after pass0(b-1),pass0(b) [horizontal edges at mi rows */
/*                                      of band b read rows 4r-3..    */
/*                                      of band b-1; bands run in     */
/*                                      PREFIX order: band b's top    */
/*                                      edge writes rows overlapping  */
/*                                      band b-1's bottom edge]       */
/*   cdef(b)   after pass1 >= b+2      [cdef_row is 8px tall + 2px    */
/*                                      halo; the last row of band b  */
/*                                      reads 2px into band b+1]      */
/* Every band job uses the SAME walker functions the classic drivers  */
/* use (bounds-restricted), so the filtered output is the sequential  */
/* result by construction.                                            */
/*                                                                     */
/* Multi-tile-group frames: rows are only claimable when their tiles  */
/* are decodable -- the current group's board (live) or a COMPLETED   */
/* group (rowDone bitmap, marked at each group end). Bands whose rows */
/* are not fully covered by either (future groups) are not exit-      */
/* relevant, so rt_help can never deadlock waiting for them. A group  */
/* that runs without the task split disarms the pipeline (bail): the  */
/* frame-end finish path completes whatever is left, when every row   */
/* is trivially done.                                                 */
/* ------------------------------------------------------------------ */
/* lfpipe_t moved to av1_lfpipe_type.h (included by
 * av1_internal.h) and instantiated PER DECODER (d->lfpipe) -- the
 * foundry serialized loop filters only because g_lfpipe/g_cdef were
 * process-global; per-instance state lets the filters of independent
 * at 22% of the session on the post-flip critical path). */
/* ------------------------------------------------------------------ */
#include "av1_lfpipe_type.h"

/* race forensics (LFPIPE_LOG=1): ring of claim events -- stays
 * process-global (diagnostic only, env-gated, never in gates) */
#define LFLOG_N 4096
static struct { int f, kind, band, dep, th; } g_lflog[LFLOG_N];
static volatile int g_lflog_n;
static void lflog(int kind, int band, int dep) {
    if (getenv("LFPIPE_LOG")) {
        int i = __sync_fetch_and_add(&g_lflog_n, 1);
        if (i < LFLOG_N) {
            g_lflog[i].f = -1; g_lflog[i].kind = kind;
            g_lflog[i].band = band; g_lflog[i].dep = dep;
            g_lflog[i].th = 0;
        }
    }
}

/* LFHASH probe (LFHASH=1, diagnostic only): after each pipelined
 * band completes, hash that band's luma rows of the frame so a
 * failing run's first-divergent (stage, band) can be named against
 * a passing run. Runs on the claiming worker thread right after the
 * band's release-store -- the hash reflects the band's committed
 * pixels. */
static int lfhash_on = -1;
static long g_lfhash_seq;
static void lfhash_band(av1dec_t *d, int kind, int band, int r0, int r1) {
    if (lfhash_on < 0) lfhash_on = getenv("LFHASH") ? 1 : 0;
    if (!lfhash_on) return;
    if (r1 > d->mi.mi_rows) r1 = d->mi.mi_rows;
    if (r0 >= r1) return;
    int y0 = r0 * AV1_MI_SIZE, y1 = r1 * AV1_MI_SIZE;
    if (y1 > d->fr.frame_height) y1 = d->fr.frame_height;
    unsigned long long h = 1469598103934665603ULL;
    for (int y = y0; y < y1; y++)
        for (const uint8_t *p = d->cur[0] + (size_t)y * d->y_stride,
             *e = p + d->fr.frame_width; p < e; p++) {
            h ^= *p; h *= 1099511628211ULL;
        }
    long seq = __sync_fetch_and_add(&g_lfhash_seq, 1);
    fprintf(stderr, "LFHASH %ld kind=%d band=%d f=%d.%d r=[%d,%d) "
            "h=%016llx\n", seq, kind, band, d->frame_counter, d->obu_seq,
            r0, r1, h);
}

/* hook installed for rt_help (av1_tile.c); armed only while a group
 * with the task split is in flight */
static void av1_lfpipe_help_impl(av1dec_t *d, int nt);
void (*av1_rt_lfhook)(av1dec_t *d, int nt) = NULL;

static int lfpipe_env(void) {
    /* v1.0.5 ROUND 5 -- SHIP STATE: OFF by default. The pipeline was
     * ON since v1.0.4 (bit-exact on the gate battery after the
     * LOVELYCAVITY BlockDecoded fix), but a RESIDUAL band race
     * remained in the foundry lane: under a 2.4x-slowed instrumented
     * build the seekbench verify windows corrupted nondeterministically
     * (whole 6-frame windows, ~50-70% of runs; zero failures with the
     * pipeline off, 3/3 clean; the pristine v1.0.4/r4 sources flake
     * identically -- pre-existing, not a regression of this round).
     * The first divergent stage is a PASS0 band whose filtered output
     * differs with bit-identical recon input (the LFHASH/RTBHASH band
     * probes): a pipelined band's filter input (the band's rows and
     * the mi-grid-derived edge parameters of its full-width row walk)
     * raced concurrent decode state. With the stage twins
     * (LFPIPE_SER_CDEF / LFPIPE_NOSTAGE_DB) still flaking, the race
     * is in the shared band-claim machinery itself, so the class is
     * closed the only proven way: the pipeline stays off until each
     * claim gate is re-proven race-free. Cost on the seek benchmark:
     * ZERO (801.5 vs 808.1 ms/seek walk mean, 2-core -- the overlap
     * needs cores this class of box does not spare); the classic
     * frame-end LF stage is the battery-proven twin (BRAN_LFPIPE=0
     * shape). BRAN_LFPIPE=1 re-enables the pipeline for A/B. */
    static int cached = -1;
    if (cached < 0) {
        cached = 0;
        const char *e = getenv("BRAN_LFPIPE");
        if (e && *e && !strcmp(e, "1")) cached = 1;
    }
    return cached;
}

/* one pass0 band: vertical edges of luma (+ chroma when active) over
 * mi rows [r0, r1). Same walkers as the classic 8-MI-band driver.
 * The chroma diagnostic twins (BRAN_NO_LFCH_P0/P1) are initialized
 * once at group begin (owner thread) -- a lazy init here would race
 * between band workers. */
static int lfpipe_no_cp0 = -1, lfpipe_no_cp1 = -1;

static void lfpipe_pass0_band(av1dec_t *d, int r0, int r1) {
    av1_frame_t *fr = &d->fr;
    if (r1 > d->mi.mi_rows) r1 = d->mi.mi_rows;
    if (r0 >= r1) return;
    lf_luma_pass0(d, r0, r1);
    for (int p = 1; p < d->planes && p < 3; p++)
        if (fr->loop_filter_level[1 + p] && !lfpipe_no_cp0)
            lf_chroma_pass0(d, p, r0, r1);
    lfhash_band(d, 0, r0 / (d->seq.use_128x128_superblock ? 32 : 16),
                r0, r1);
}

/* one pass1 band: horizontal edges over mi rows [r0, r1), full width,
 * same row-major order as the sequential walk restricted to the band */
static void lfpipe_pass1_band(av1dec_t *d, int r0, int r1) {
    av1_frame_t *fr = &d->fr;
    if (r1 > d->mi.mi_rows) r1 = d->mi.mi_rows;
    if (r0 >= r1) return;
    lf_luma_pass1(d, 0, d->mi.mi_cols, r0, r1);
    for (int p = 1; p < d->planes && p < 3; p++)
        if (fr->loop_filter_level[1 + p] && !lfpipe_no_cp1)
            lf_chroma_pass1(d, p, 0, d->mi.mi_cols, r0, r1);
    lfhash_band(d, 1, r0 / (d->seq.use_128x128_superblock ? 32 : 16),
                r0, r1);
}

/* one cdef band: cdef_row over even r in [r0, r1) */
static void lfpipe_cdef_band(av1dec_t *d, int r0, int r1) {
    if (r1 > d->mi.mi_rows) r1 = d->mi.mi_rows;
    for (int r = r0; r < r1; r += 2)
        cdef_row(d, r);
    lfhash_band(d, 2, r0 / (d->seq.use_128x128_superblock ? 32 : 16),
                r0, r1);
}

/* rows [r0,r1) recon-done: every row either completed by an earlier
 * group, or fully covered by the current group's first nt slots AND
 * the board says those tiles' bands are reconstructed. */
int av1_rt_rows_done(av1dec_t *d, int r0, int r1, int nt, int lag);  /* av1_tile.c */

static int lfpipe_cov_k(av1dec_t *d, int nt) {
    lfpipe_t *P = &d->lfpipe;
    if (nt >= P->nGroupTiles) {
        int k = 0;
        int mr = d->mi.mi_rows;
        while (k < mr && (P->rowDone[k] || P->grpRowFull[k])) k++;
        return k;
    }
    if (nt < 0) nt = 0;
    if (nt > 64) nt = 64;
    return P->fullRow[nt];
}

static int lfpipe_rows_ready(av1dec_t *d, int r0, int r1, int nt, int lag) {
    lfpipe_t *P = &d->lfpipe;
    if (r1 > d->mi.mi_rows) r1 = d->mi.mi_rows;
    int k = lfpipe_cov_k(d, nt);
    for (int r = r0; r < r1; r++) {
        if (P->rowDone[r]) continue;
        if (r >= k) return 0;   /* not covered by slots [0,nt) yet */
    }
    /* lag=1 for pass0: recon band b+1 reads band b's bottom rows as
     * intra above-neighbors, so filtering must wait one extra band */
    return av1_rt_rows_done(d, r0, r1, nt, lag);
}


/* exit-relevance (deadlock freedom for rt_help): a work item only
 * blocks the exit when its OWN dependency chain can complete within
 * the current group. Band b is "relevant" when its rows are decoded
 * by an earlier group (rowDone) or fully covered by the current one.
 *   pass1(b)  also needs p0(b-1) completable -> rel(b-1)
 *   cdef(b)   needs pass1(b+1)          -> rel(b+1)
 * Future-group bands are neither pending-blocking nor claimable; they
 * complete in a later group or at the frame-end finish. */
static int lfpipe_rel(lfpipe_t *P, av1dec_t *d, int b, int k) {
    if (b < 0 || b >= P->nBands) return 1;   /* out of range: vacuous */
    int r0 = b * P->sbMi, r1 = r0 + P->sbMi;
    if (r1 > d->mi.mi_rows) r1 = d->mi.mi_rows;
    for (int r = r0; r < r1; r++)
        if (!P->rowDone[r] && r >= k) return 0;
    return 1;
}

int av1_lfpipe_pending(av1dec_t *d, int nt) {
    lfpipe_t *P = &d->lfpipe;
    if (!P->armed || P->bailed) return 0;
    int k = lfpipe_cov_k(d, nt);
    /* exit-blocking = the item's FULL transitive recon dependency
     * chain lies in decodable rows (rowDone or covered by slots
     * [0,nt)). The pass0 lag (recon band b+1 reads band b's rows)
     * ripples: p0(b) needs bands b..b+1; p1(b) needs b-1..b+1;
     * cdef(b) needs p1 through b+1, i.e. bands b..b+2. */
    if (P->deblockOn) {
        int b = __atomic_load_n(&P->p1done, __ATOMIC_ACQUIRE);
        if (b < P->nBands && lfpipe_rel(P, d, b, k) &&
            lfpipe_rel(P, d, b - 1, k) && lfpipe_rel(P, d, b + 1, k))
            return 1;
    }
    for (int b = 0; b < P->nBands; b++) {
        if (__atomic_load_n(&P->p0st[b],
                            __ATOMIC_RELAXED) != 2 &&
            lfpipe_rel(P, d, b, k) && lfpipe_rel(P, d, b + 1, k))
            return 1;
        if (P->cdefOn &&
            __atomic_load_n(&P->cdst[b],
                            __ATOMIC_RELAXED) != 2 &&
            lfpipe_rel(P, d, b, k) &&
            lfpipe_rel(P, d, b + 1, k) && lfpipe_rel(P, d, b + 2, k))
            return 1;
    }
    return 0;
}

/* foundry drain + quiesce. The pool/sequential brackets
 * quiesce their rt_help workers at the dispatch join before any
 * finisher runs; the foundry has no join -- the LF claim can fire
 * while another lane is still inside a claimed band of the same
 * node. Protocol (see av1_lfpipe_type.h): set drain (helpers stop
 * claiming new bands), then wait for inflight==0 -- every helper's
 * done-store precedes its inflight decrement, so a zero read
 * orders all completed band stores ahead of this thread's reads.
 * Bounded: every in-flight band is pure compute and its helper's
 * next loop iteration observes drain and returns. */
static void lfpipe_drain_wait(lfpipe_t *P) {
    __atomic_store_n(&P->drain, 1, __ATOMIC_RELEASE);
    while (__atomic_load_n(&P->inflight, __ATOMIC_ACQUIRE) != 0) {
#if defined(__x86_64__) || defined(__i386__)
        __builtin_ia32_pause();
#endif
#ifdef _WIN32
        SwitchToThread();
#else
        sched_yield();
#endif
    }
}

/* wait out a helper-owned band (state 1 -> 2). Rare by construction
 * (drain stopped new claims); bounded (the owner's band completes). */
static void lfpipe_wait_band(volatile uint8_t *st) {
    while (__atomic_load_n(st, __ATOMIC_ACQUIRE) != 2) {
#if defined(__x86_64__) || defined(__i386__)
        __builtin_ia32_pause();
#endif
#ifdef _WIN32
        SwitchToThread();
#else
        sched_yield();
#endif
    }
}

/* claim + run ready LF band work. Called from rt_help workers (tile
 * pool, incl. the owner as worker 0) between recon band claims. All
 * claims are CAS-guarded; pass1 claims are prefix-ordered (at most
 * one band in flight). */
/* the band-stage env twins were per-call getenv reads inside
 * the help loop -- fine on the single-decoder pool path, but the
 * foundry calls the hook per recon-claim round from every lane, and
 * getenv under concurrent readers is pure overhead (and formally
 * only safe because nothing setenvs mid-run). Cache them once; the
 * VALUES are identical, so behavior is unchanged. */
static int lfpipe_stage_db = -1, lfpipe_stage_cdef = -1,
           lfpipe_ser_cdef = -1;
static int lfpipe_nostage_db(void) {
    if (lfpipe_stage_db < 0)
        lfpipe_stage_db = getenv("LFPIPE_NOSTAGE_DB") ? 1 : 0;
    return lfpipe_stage_db;
}
static int lfpipe_nostage_cdef(void) {
    if (lfpipe_stage_cdef < 0)
        lfpipe_stage_cdef = getenv("LFPIPE_NOSTAGE_CDEF") ? 1 : 0;
    return lfpipe_stage_cdef;
}
static int lfpipe_serial_cdef(void) {
    if (lfpipe_ser_cdef < 0)
        lfpipe_ser_cdef = getenv("LFPIPE_SER_CDEF") ? 1 : 0;
    return lfpipe_ser_cdef;
}

static void av1_lfpipe_help_impl(av1dec_t *d, int nt) {
    lfpipe_t *P = &d->lfpipe;
    if (!P->armed || P->bailed) return;
    for (int spin = 0; spin < 64; spin++) {
        int progress = 0;
        /* a draining finisher owns the remainder -- stop
         * claiming (in-flight bands complete and publish normally). */
        if (__atomic_load_n(&P->drain, __ATOMIC_ACQUIRE)) return;
        /* 1. pass0 bands: independent, any order */
        if (P->deblockOn && !lfpipe_nostage_db()) {
            for (int b = 0; b < P->nBands; b++) {
                if (__atomic_load_n(&P->p0st[b],
                                    __ATOMIC_RELAXED) != 0) continue;
                int r0 = b * P->sbMi, r1 = r0 + P->sbMi;
                if (r1 > d->mi.mi_rows) r1 = d->mi.mi_rows;
                if (!lfpipe_rows_ready(d, r0, r1, nt, 1)) continue;
                /* count the attempt BEFORE the CAS so a
                 * finisher that sees inflight==0 has also seen every
                 * claim that could still win; on CAS loss the count
                 * unwinds. */
                __sync_fetch_and_add(&P->inflight, 1);
                if (__sync_bool_compare_and_swap(&P->p0st[b], 0, 1)) {
                    lflog(0, b, -1);
                    lfpipe_pass0_band(d, r0, r1);
                    __atomic_store_n(&P->p0st[b], 2,
                                     __ATOMIC_RELEASE);
                    __sync_fetch_and_sub(&P->inflight, 1);
                    progress = 1;
                } else {
                    __sync_fetch_and_sub(&P->inflight, 1);
                }
            }
            /* 2. pass1: prefix order, single flight */
            int b = __atomic_load_n(&P->p1done, __ATOMIC_ACQUIRE);
            (void)b;
            if (!lfpipe_nostage_db() &&
                b == __atomic_load_n(&P->p1claim, __ATOMIC_RELAXED) &&
                b < P->nBands &&
                __atomic_load_n(&P->p0st[b], __ATOMIC_ACQUIRE) == 2 &&
                (b == 0 ||
                 __atomic_load_n(&P->p0st[b - 1],
                                 __ATOMIC_ACQUIRE) == 2)) {
                __sync_fetch_and_add(&P->inflight, 1);   
                if (__sync_bool_compare_and_swap(&P->p1claim, b, b + 1)) {
                    lflog(1, b, b);
                    int r0 = b * P->sbMi, r1 = r0 + P->sbMi;
                    if (r1 > d->mi.mi_rows) r1 = d->mi.mi_rows;
                    lfpipe_pass1_band(d, r0, r1);
                    __atomic_store_n(&P->p1done, b + 1, __ATOMIC_RELEASE);
                    __sync_fetch_and_sub(&P->inflight, 1);
                    progress = 1;
                } else {
                    __sync_fetch_and_sub(&P->inflight, 1);
                }
            }
        } else if (P->p1done < P->nBands) {
            /* deblock off for this frame: complete the prefix trivially
             * (cdef alone needs no pass1 gating) */
            __atomic_store_n(&P->p1done, P->nBands, __ATOMIC_RELEASE);
            __atomic_store_n(&P->p1claim, P->nBands,
                             __ATOMIC_RELAXED);
        }
        /* 3. cdef bands: needs pass1 through b+2. Serialized variant
         * (LFPIPE_SER_CDEF): claims in ascending band order, single
 * flight -- the concurrency-isolation probe for the race. */
        if (P->cdefOn && !lfpipe_nostage_cdef()) {
            if (lfpipe_serial_cdef()) {
                int b = __atomic_load_n(&P->cdnext, __ATOMIC_ACQUIRE);
                if (b < P->nBands) {
                    int need = b + 2 < P->nBands ? b + 2 : P->nBands;
                    int r0g = b * P->sbMi, r1g = r0g + P->sbMi;
                    if (r1g > d->mi.mi_rows) r1g = d->mi.mi_rows;
                    /* NO-DEBLOCK GATE: with the deblock stages off
                     * (all loop-filter levels zero), p1done is
                     * completed trivially and carries no recon
                     * ordering -- gate on the recon rows directly
                     * (lag 2, the same b..b+2 dependency the p1done
                     * chain implies when deblock runs), or CDEF
                     * filters rows recon has not written (the
                     * deterministic no-deblock corruption). */
                    if (__atomic_load_n(&P->p1done,
                                        __ATOMIC_ACQUIRE) >= need &&
                        (P->deblockOn ||
                         lfpipe_rows_ready(d, r0g, r1g, nt, 2))) {
                        __sync_fetch_and_add(&P->inflight, 1); 
                        if (__sync_bool_compare_and_swap(&P->cdnext,
                                                         b, b + 1)) {
                            lflog(2, b, need);
                            int r0 = b * P->sbMi, r1 = r0 + P->sbMi;
                            if (r1 > d->mi.mi_rows) r1 = d->mi.mi_rows;
                            lfpipe_cdef_band(d, r0, r1);
                            __atomic_store_n(&P->cdst[b], 2,
                                             __ATOMIC_RELEASE);
                            __sync_fetch_and_sub(&P->inflight, 1);
                            progress = 1;
                        } else {
                            __sync_fetch_and_sub(&P->inflight, 1);
                        }
                    }
                }
            } else {
            for (int b = 0; b < P->nBands; b++) {
                if (__atomic_load_n(&P->cdst[b],
                                    __ATOMIC_RELAXED) != 0) continue;
                int need = b + 2 < P->nBands ? b + 2 : P->nBands;
                int r0g = b * P->sbMi, r1g = r0g + P->sbMi;
                if (r1g > d->mi.mi_rows) r1g = d->mi.mi_rows;
                if (__atomic_load_n(&P->p1done,
                                    __ATOMIC_ACQUIRE) < need ||
                    (!P->deblockOn &&
                     !lfpipe_rows_ready(d, r0g, r1g, nt, 2))) continue;
                __sync_fetch_and_add(&P->inflight, 1);   
                if (__sync_bool_compare_and_swap(&P->cdst[b], 0, 1)) {
                    lflog(2, b, __atomic_load_n(&P->p1done,
                                                __ATOMIC_ACQUIRE));
                    int r0 = b * P->sbMi, r1 = r0 + P->sbMi;
                    if (r1 > d->mi.mi_rows) r1 = d->mi.mi_rows;
                    lfpipe_cdef_band(d, r0, r1);
                    __atomic_store_n(&P->cdst[b], 2,
                                     __ATOMIC_RELEASE);
                    __sync_fetch_and_sub(&P->inflight, 1);
                    progress = 1;
                } else {
                    __sync_fetch_and_sub(&P->inflight, 1);
                }
            }
            }
        }
        if (!progress) return;
    }
}

/* CDEF scratch setup, shared by the pipeline begin and the classic
 * stage (extracted verbatim from av1_loop_filter_frame). Returns 1
 * when d->cdef_p[] is usable. */
static int cdef_scratch_setup(av1dec_t *d) {
    if (d->buf3_on) {
        if (!d->cdef_b || d->cdef_b->y_stride != d->y_stride ||
            d->cdef_b->buf_h < d->buf_h) {
            if (d->cdef_b) {
                av1_buf3_release(d, d->cdef_b);
                d->cdef_b = NULL;
            }
            d->cdef_b = av1_buf3_acquire_exact(d, d->y_stride, d->buf_h);
        }
        if (d->cdef_b) {
            d->cdef_p[0] = d->cdef_b->p[0];
            d->cdef_p[1] = d->cdef_b->p[1];
            d->cdef_p[2] = d->cdef_b->p[2];
        }
    } else {
        /* legacy twin path: process-global block, shape verbatim */
        size_t yb = (size_t)d->y_stride * d->buf_h;
        size_t cb = (size_t)d->c_stride * (d->buf_h / 2);
        if (yb > g_cdef_cap_y) {
            uint8_t *np = (uint8_t *)realloc(g_cdef_leg[0], yb);
            if (np) { g_cdef_leg[0] = np; g_cdef_cap_y = yb; }
        }
        if (d->planes > 1 && cb > g_cdef_cap_c) {
            uint8_t *n1 = (uint8_t *)realloc(g_cdef_leg[1], cb);
            uint8_t *n2 = (uint8_t *)realloc(g_cdef_leg[2], cb);
            if (n1 && n2) {
                g_cdef_leg[1] = n1;
                g_cdef_leg[2] = n2;
                g_cdef_cap_c = cb;
            }
        }
        d->cdef_p[0] = g_cdef_leg[0];
        d->cdef_p[1] = g_cdef_leg[1];
        d->cdef_p[2] = g_cdef_leg[2];
    }
    return d->cdef_p[0] && (d->planes == 1 || d->cdef_p[1]);
}

/* per-tile-group begin: called from the tile dispatcher (pool and
 * sequential) BEFORE any worker starts. rtAllowed = the task split is
 * active for this group. rects: the group's tile row/col bounds.
 * cdef_pipe selects whether CDEF bands may also run
 * during the tile stage. The pool/sequential brackets pass 1 (the
 * ship configuration). The FOUNDRY bracket passes 0: a foundry
 * node would otherwise pin its CDEF scratch triple (buf3, ~12.5MB at
 * 4K) from chain time until filter time, and with the ring's
 * in-flight window that is ten-plus pinned triples of pure pool
 * pressure. Deblock bands need no scratch (in-place on cur), so the
 * foundry pipelines DEBLOCK only and leaves CDEF to the classic
 * stage at filter time -- value-identical (both paths are 
 * battery-proven shapes), zero extra plane memory. */
void av1_lfpipe_group_begin(av1dec_t *d, int rtAllowed,
                            const int *rowStart, const int *rowEnd,
                            const int *colStart, const int *colEnd,
                            int nt, int cdef_pipe) {
    lfpipe_t *P = &d->lfpipe;
    /* DFD: the loop-filter pipeline is display-justified skipped (see
     * av1_apply_loop_filters) -- never arm the band machinery on the
     * half-res lane. */
    if (d->fit_sh) return;
    /* chroma diagnostic twins: owner-thread init BEFORE any worker
     * can enter the band functions (lazy init raced under TSan) */
    if (lfpipe_no_cp0 < 0) {
        lfpipe_no_cp0 = getenv("BRAN_NO_LFCH_P0") ? 1 : 0;
        lfpipe_no_cp1 = getenv("BRAN_NO_LFCH_P1") ? 1 : 0;
    }
    if (lfpipe_env() != 1) return;   /* experimental: off by default */

    /* stale-arm guard: a previous frame armed but never finished (error
     * path) -- reset before this frame's first group */
    if (P->armed && P->frameId != d->frame_counter) {
        P->armed = 0;
        /* while the foundry runs, the lfhook stays hot -- it
         * is a constant function gated per-instance by P->armed, and
         * another in-flight foundry node may still be mid-pipeline.
         * Classic (non-foundry) behavior is byte-identical: the
         * foundry is not running there. */
        if (!av1ff_running()) av1_rt_lfhook = NULL;
    }

    if (!P->armed) {
        /* first group of the frame: decide engagement */
        if (!rtAllowed) return;      /* split off: classic path */
        /* frame gates mirror av1_loop_filter_frame exactly */
        static int no_filters = -1, no_deblock = -1, no_cdef = -1,
                   no_lf = -1;
        if (no_filters < 0) {
            no_filters = getenv("BRAN_NO_FILTERS") ? 1 : 0;
            no_deblock = getenv("BRAN_NO_DEBLOCK") ? 1 : 0;
            no_cdef = getenv("BRAN_NO_CDEF") ? 1 : 0;
            no_lf = getenv("AV1_NO_LF") ? 1 : 0;
        }
        av1_frame_t *fr = &d->fr;
        if (no_filters || no_lf || fr->coded_lossless ||
            fr->allow_intrabc) return;
        int deblockOn = !no_deblock &&
            (fr->loop_filter_level[0] || fr->loop_filter_level[1] ||
             (d->planes > 1 && (fr->loop_filter_level[2] ||
                                fr->loop_filter_level[3])));
        int nIdx = 1 << fr->cdef_bits, anyStr = 0;
        for (int i = 0; i < nIdx && !anyStr; i++)
            if (fr->cdef_y_pri[i] || fr->cdef_y_sec[i] ||
                fr->cdef_uv_pri[i] || fr->cdef_uv_sec[i])
                anyStr = 1;
        int cdefOn = !no_cdef && d->seq.enable_cdef && anyStr;
        if (!cdef_pipe && !deblockOn)
            return;   /* foundry bracket pipes deblock only; a
                       * frame with nothing to deblock has nothing to
                       * overlap (CDEF stays with the classic stage) */
        if (!deblockOn && !cdefOn) return;   /* nothing to pipeline */

        P->frameId = d->frame_counter;
        P->d_log = d;
        g_lflog_n = 0;
        P->nGroupTiles = 0;
        P->fullRow[0] = 0;
        P->sbMi = d->seq.use_128x128_superblock ? 32 : 16;
        P->nBands = (d->mi.mi_rows + P->sbMi - 1) / P->sbMi;
        if (P->nBands > LFPIPE_MAX_BANDS) return;  /* hostile geometry */
        P->deblockOn = deblockOn;
        /* cdef_pipe=0 (foundry bracket) keeps the CDEF stage
         * classic -- no cdef bands, no scratch pin. */
        P->cdefOn = cdef_pipe ? cdefOn : 0;
        P->bailed = 0;
        memset((void *)P->p0st, 0, sizeof P->p0st);
        memset((void *)P->cdst, 0, sizeof P->cdst);
        if (!deblockOn) {
            /* pass0/pass1 vacuously complete: cdef-only frames */
            for (int b = 0; b < P->nBands; b++) P->p0st[b] = 2;
            P->p1done = P->nBands;
            P->p1claim = P->nBands;
        } else {
            P->p1done = 0;
            P->p1claim = 0;
        }
        P->cdnext = 0;
        memset(P->rowDone, 0, sizeof P->rowDone);
        memset(P->cumW, 0, sizeof P->cumW);
        /* fresh frame -- the previous finisher's drain flag
         * must not suppress this frame's helpers, and the protocol
         * left inflight at zero (drain waited it out). */
        __atomic_store_n(&P->drain, 0, __ATOMIC_RELAXED);
        __atomic_store_n(&P->inflight, 0, __ATOMIC_RELAXED);
        if (deblockOn) lf_build_luts(d);
        if (P->cdefOn && !cdef_scratch_setup(d)) {
            /* scratch unavailable: run deblock pipelined only */
            P->cdefOn = 0;
        }
        P->armed = 1;
        av1_rt_lfhook = av1_lfpipe_help_impl;
    } else if (!rtAllowed) {
        /* a LATER group of the same frame runs without the split:
         * stop claiming (its rows finish inside its own dispatch);
         * the frame-end finish path completes what is left */
        P->bailed = 1;
        /* keep the hook hot while the foundry runs (per-
         * instance P->bailed gates the claims; other in-flight foundry
         * nodes may still be mid-pipeline). */
        if (!av1ff_running()) av1_rt_lfhook = NULL;
        return;
    }

    /* coverage bookkeeping for THIS group's rows: per-row full-width
     * coverage by the whole group, plus the raster-prefix form
     * fullRow[i] = rows fully covered by slots [0,i) (sequential
     * rt_help passes a growing tile count; slot order is raster in
     * the sequential path, and the pool path only ever uses the
     * full-count value, which is order-independent). */
    {
        int mr = d->mi.mi_rows;
        if (mr > LFPIPE_MAX_ROWS) mr = LFPIPE_MAX_ROWS;
        for (int r = 0; r <= mr; r++) P->covW[r] = 0;
        P->nGroupTiles = nt;
        P->fullRow[0] = 0;
        for (int i = 0; i < nt; i++) {
            int rs = rowStart[i], re = rowEnd[i];
            int cs = colStart[i], ce = colEnd[i];
            if (re > mr) re = mr;
            for (int r = rs; r < re; r++)
                P->covW[r] = (int16_t)(P->covW[r] + (ce - cs));
        }
        for (int r = 0; r < mr; r++)
            P->grpRowFull[r] = (P->covW[r] == d->mi.mi_cols);
        /* raster-prefix pass: accumulate slot widths in order */
        {
            static int16_t pw[LFPIPE_MAX_ROWS + 1];
            int k = 0;
            for (int r = 0; r <= mr; r++) pw[r] = 0;
            for (int i = 0; i < nt && i < 64; i++) {
                int rs = rowStart[i], re = rowEnd[i];
                int cs = colStart[i], ce = colEnd[i];
                if (re > mr) re = mr;
                for (int r = rs; r < re; r++)
                    pw[r] = (int16_t)(pw[r] + (ce - cs));
                while (k < mr && pw[k] == d->mi.mi_cols) k++;
                P->fullRow[i + 1] = k;
            }
        }
    }
}

/* per-tile-group end: the dispatch joined -- this group's rows are
 * recon-complete (cumulative full coverage marks them done). */
void av1_lfpipe_group_end(av1dec_t *d, const int *rowStart,
                          const int *rowEnd, const int *colStart,
                          const int *colEnd, int nt) {
    lfpipe_t *P = &d->lfpipe;
    if (!P->armed) return;
    int mr = d->mi.mi_rows;
    if (mr > LFPIPE_MAX_ROWS) mr = LFPIPE_MAX_ROWS;
    for (int i = 0; i < nt; i++) {
        int rs = rowStart[i], re = rowEnd[i];
        int cs = colStart[i], ce = colEnd[i];
        if (re > mr) re = mr;
        for (int r = rs; r < re; r++)
            P->cumW[r] += (ce - cs);
    }
    for (int r = 0; r < mr; r++)
        P->rowDone[r] = (P->cumW[r] >= d->mi.mi_cols);
}

/* error abort: the frame is dead; unblock rt_help without filtering */
void av1_lfpipe_abort(av1dec_t *d) {
    /* drain before the state flips -- a foundry helper lane
     * may still be inside a claimed band of this node, and the ERR
     * paths release the node's grid + planes right after this. */
    lfpipe_drain_wait(&d->lfpipe);
    d->lfpipe.armed = 0;
    d->lfpipe.bailed = 0;
    /* keep the hook hot while the foundry runs (see
     * lfpipe_disarm). */
    if (!av1ff_running()) av1_rt_lfhook = NULL;
}

/* frame end inside av1_loop_filter_frame: TRUE when the pipeline was
 * armed (the caller must finish remaining bands instead of the classic
 * full-frame drivers). */
int av1_lfpipe_was_armed(av1dec_t *d) {
    return d->lfpipe.armed;
}

/* finish: complete remaining bands with the LF pool where the work is
 * independent (pass0/cdef), prefix-sequential for pass1 (column strips
 * per band). All rows are recon-done by now, so dep checks are vacuous */
typedef struct { int r0, r1; } lfpipe_job_t;

static void lfpipe_p0_job(av1dec_t *d, void *ctx, int idx) {
    const lfpipe_job_t *j = (const lfpipe_job_t *)ctx + idx;
    lfpipe_pass0_band(d, j->r0, j->r1);
}

/* one pass1 column chunk. plane 0 = luma, 1/2 = U/V
 * (chroma gating evaluated by the job builder, mirroring
 * lfpipe_pass1_band). The walkers keep every pair/quad batch and every
 * edge segment strictly inside [col0, col1), and horizontal-edge
 * filtering never reads or writes outside its segment's columns, so
 * disjoint column spans produce the identical edge set with the
 * identical per-edge values -- value-identical to the full-width
 * sequential call restricted to the same rows. */
typedef struct { int plane, col0, col1, r0, r1; } lfpipe_p1c_t;

static void lfpipe_p1c_job(av1dec_t *d, void *ctx, int idx) {
    const lfpipe_p1c_t *j = (const lfpipe_p1c_t *)ctx + idx;
    if (j->plane == 0)
        lf_luma_pass1(d, j->col0, j->col1, j->r0, j->r1);
    else
        lf_chroma_pass1(d, j->plane, j->col0, j->col1, j->r0, j->r1);
}

static void lfpipe_cd_job(av1dec_t *d, void *ctx, int idx) {
    const lfpipe_job_t *j = (const lfpipe_job_t *)ctx + idx;
    lfpipe_cdef_band(d, j->r0, j->r1);
}

static void lfpipe_dump_log(av1dec_t *d) {
    if (!getenv("LFPIPE_LOG")) return;
    fprintf(stderr, "LFLOG f=%d n=%d\n", d->frame_counter, g_lflog_n);
    for (int i = 0; i < g_lflog_n && i < LFLOG_N; i++)
        fprintf(stderr, "LFLOG %d kind=%d band=%d dep=%d\n", i,
                g_lflog[i].kind, g_lflog[i].band, g_lflog[i].dep);
    g_lflog_n = 0;
}

static void lfpipe_disarm(av1dec_t *d) {
    if (getenv("LFPIPE_LOG") && d->lfpipe.d_log)
        lfpipe_dump_log(d->lfpipe.d_log);
    d->lfpipe.armed = 0;
    d->lfpipe.bailed = 0;
    /* while the foundry runs, the lfhook stays hot across
     * nodes -- it is a constant function gated per-instance by
     * P->armed, and clearing it here would blind every other
     * in-flight foundry node's recon-phase help (their own finish
     * still completes them; the loss is overlap, but that overlap
     * is the whole point of the foundry wiring). Classic paths
 * (foundry off) keep the exact clear. */
    if (!av1ff_running()) av1_rt_lfhook = NULL;
}

/* deblock remainder at frame end: pass0 bands pooled (independent),
 * pass1 bands prefix-sequential (each band full-width row-major =
 * the sequential walk restricted to it). All rows are recon-done by
 * now, so dependency checks are vacuous. */
static void lfpipe_finish_deblock(av1dec_t *d) {
    lfpipe_t *P = &d->lfpipe;
    int nw = 0;
#if !defined(AV1_BLKDBG) && !defined(AV1_CANARY) && !defined(AV1_LFDBG)
    if (d->mi.mi_rows >= 16 && d->mi.mi_cols >= 16 &&
        d->mi.mi_rows <= 4096 && d->mi.mi_cols <= 4096)
        nw = lf_worker_count();
#endif
    lfpipe_drain_wait(P);   /* foundry stragglers out first */
    lfpipe_job_t jobs[LFPIPE_MAX_BANDS];
    int nj = 0;
    for (int b = 0; b < P->nBands; b++) {
        int st = __atomic_load_n(&P->p0st[b], __ATOMIC_ACQUIRE);
        if (st == 2) continue;
        if (st == 1) {   /* helper-owned mid-band; wait it out */
            lfpipe_wait_band(&P->p0st[b]);
            continue;
        }
        int r0 = b * P->sbMi, r1 = r0 + P->sbMi;
        if (r1 > d->mi.mi_rows) r1 = d->mi.mi_rows;
        /* CAS the force-claim so a straggler that slipped past
         * drain can still own the band exclusively (we wait it out). */
        if (!__sync_bool_compare_and_swap(&P->p0st[b], 0, 2)) {
            lfpipe_wait_band(&P->p0st[b]);
            continue;
        }
        jobs[nj].r0 = r0; jobs[nj].r1 = r1; nj++;
    }
    if (nj) {
        if (nw >= 2) lf_run_jobs(d, lfpipe_p0_job, jobs, nj, nw);
        else for (int i = 0; i < nj; i++) lfpipe_p0_job(d, jobs, i);
    }
    /* the pass1 remainder as ONE dispatch of full-height
     * column strips over rows [rStart, miRows) -- replacing the
     * per-band rounds (one lf_run_jobs publish/wake/quiesce cycle per
     * sbMi band: 17 rounds at 4K, each paying the lane wake + helper
     * arrival + quiesce latency on the frame-gating critical path --
     * the on-box 6-core log measured deblock wall 9.0 ms/f against
     * ~4.5 ms/f of actual filter work; the gap was per-round
     * scheduling).
     *
     * Equivalence: the strip decomposition is the exact shape the
     * CLASSIC parallel driver (lf_deblock_parallel, pass 1) has
 * shipped under since - one job per contiguous column strip,
     * each job walking its rows in ascending order (the walkers are
     * row-range-restricted); the column axis splits into write-disjoint
 * spans (the strip rule: strip bounds on the walkers' colStep
     * grid, so no edge segment straddles a boundary, and horizontal-edge
     * filtering never touches pixels outside its segment's columns).
     * Every INTERACTING pair of edges (overlapping write zones = rows
     * within the filter radius AND overlapping columns) lands in the
     * SAME strip, where the sequential walk keeps the lower row first;
     * pairs in different strips share no columns and cannot interact
     * -- the same equivalence class the BRAN_NO_LFPAIR twin gates and
 * the within-band chunk split prove. Rows below rStart were
     * already pass1-filtered (by the pipeline or a prior finisher
     * round); a strip's first edges read those rows exactly as the
     * band-ordered walk did. Value-identical, one dispatch.
     * Sequential fallback (nw < 2 / tiny grids): one full-width strip
     * per active plane, drained inline -- the same single ascending
     * walk the band loop performed, minus the band-boundary splits
     * (splits at any row boundary are order-irrelevant: rows are
     * visited ascending either way). */
    {
        /* claim the whole p1 prefix tail with one CAS. A
         * straggler helper may own band b0 (its claim preceded ours);
         * it publishes p1done and stops claiming, so the retry below
         * is bounded. Winning the tail-CAS means every remaining band
         * is exclusively ours. */
        int b0;
        for (;;) {
            b0 = __atomic_load_n(&P->p1done, __ATOMIC_ACQUIRE);
            if (b0 >= P->nBands) break;
            if (__sync_bool_compare_and_swap(&P->p1claim, b0,
                                             P->nBands))
                break;
#if defined(__x86_64__) || defined(__i386__)
            __builtin_ia32_pause();
#endif
#ifdef _WIN32
            SwitchToThread();
#else
            sched_yield();
#endif
        }
        int rStart = b0 * P->sbMi;
        if (rStart > d->mi.mi_rows) rStart = d->mi.mi_rows;
        if (b0 < P->nBands && rStart < d->mi.mi_rows) {
            av1_frame_t *fr = &d->fr;
            int mc = d->mi.mi_cols;
            int mr = d->mi.mi_rows;
            lfpipe_p1c_t pjobs[3 * LF_MAXW];
            int njp = 0;
            for (int a = 0; a < 3 && njp < 3 * LF_MAXW; a++) {
                int plane = a;
                if (plane && (plane >= d->planes ||
                    !(fr->loop_filter_level[1 + plane] && !lfpipe_no_cp1)))
                    continue;
                int step = plane ? (1 << d->seq.subsampling_x) : 1;
                int nstrip = nw > 0 ? nw : 1;
                if (nstrip > (mc + 7) / 8) nstrip = (mc + 7) / 8;
                if (nstrip < 1) nstrip = 1;
                int sw = (mc + nstrip - 1) / nstrip;
                while (sw % step) sw++;   /* strip rule */
                for (int lo = 0; lo < mc && njp < 3 * LF_MAXW; lo += sw) {
                    int hi = lo + sw;
                    if (hi > mc) hi = mc;
                    pjobs[njp].plane = plane;
                    pjobs[njp].col0 = lo;
                    pjobs[njp].col1 = hi;
                    pjobs[njp].r0 = rStart;
                    pjobs[njp].r1 = mr;
                    njp++;
                }
            }
            if (njp == 1)
                lfpipe_p1c_job(d, pjobs, 0);
            else if (njp > 1)
                lf_run_jobs(d, lfpipe_p1c_job, pjobs, njp, nw);
        }
    }
    __atomic_store_n(&P->p1done, P->nBands, __ATOMIC_RELEASE);
    __atomic_store_n(&P->p1claim, P->nBands, __ATOMIC_RELAXED);
    if (!P->cdefOn) lfpipe_disarm(d);
}

/* cdef remainder at frame end: independent bands pooled */
static void lfpipe_finish_cdef(av1dec_t *d) {
    lfpipe_t *P = &d->lfpipe;
    int nw = 0;
#if !defined(AV1_BLKDBG) && !defined(AV1_CANARY) && !defined(AV1_LFDBG)
    if (d->mi.mi_rows >= 16 && d->mi.mi_cols >= 16 &&
        d->mi.mi_rows <= 4096 && d->mi.mi_cols <= 4096)
        nw = lf_worker_count();
#endif
    lfpipe_drain_wait(P);   /* foundry stragglers out first */
    lfpipe_job_t jobs[LFPIPE_MAX_BANDS];
    int nj = 0;
    for (int b = 0; b < P->nBands; b++) {
        int st = __atomic_load_n(&P->cdst[b], __ATOMIC_ACQUIRE);
        if (st == 2) continue;
        if (st == 1) {   /* helper-owned mid-band; wait it out */
            lfpipe_wait_band(&P->cdst[b]);
            continue;
        }
        int r0 = b * P->sbMi, r1 = r0 + P->sbMi;
        if (r1 > d->mi.mi_rows) r1 = d->mi.mi_rows;
        if (!__sync_bool_compare_and_swap(&P->cdst[b], 0, 2)) {
            lfpipe_wait_band(&P->cdst[b]);
            continue;
        }
        jobs[nj].r0 = r0; jobs[nj].r1 = r1; nj++;
    }
    if (nj) {
        if (nw >= 2) lf_run_jobs(d, lfpipe_cd_job, jobs, nj, nw);
        else for (int i = 0; i < nj; i++) lfpipe_cd_job(d, jobs, i);
    }
    lfpipe_disarm(d);
}

void av1_loop_filter_frame(av1dec_t *d) {
#ifdef AV1_LFDBG
    {
        extern int av1_lfdbg_on;
        if (av1_lfdbg_on)
            fprintf(stderr, "LFDBG lvl=%d,%d,%d,%d sh=%d dEnabled=%d refD=[%d,%d,%d,%d,%d,%d,%d,%d] modeD=[%d,%d]\n",
                    d->fr.loop_filter_level[0], d->fr.loop_filter_level[1],
                    d->fr.loop_filter_level[2], d->fr.loop_filter_level[3],
                    d->fr.loop_filter_sharpness, d->fr.loop_filter_delta_enabled,
                    d->fr.loop_filter_ref_deltas[0], d->fr.loop_filter_ref_deltas[1],
                    d->fr.loop_filter_ref_deltas[2], d->fr.loop_filter_ref_deltas[3],
                    d->fr.loop_filter_ref_deltas[4], d->fr.loop_filter_ref_deltas[5],
                    d->fr.loop_filter_ref_deltas[6], d->fr.loop_filter_ref_deltas[7],
                    d->fr.loop_filter_mode_deltas[0], d->fr.loop_filter_mode_deltas[1]);
        if (av1_lfdbg_on) {
            int nb = 1 << d->fr.cdef_bits;
            fprintf(stderr, "LFDBG2 f%d.%o cdefBits=%d damp=%d yPri=",
                    d->frame_counter, d->obu_seq, d->fr.cdef_bits,
                    d->fr.cdef_damping);
            for (int i = 0; i < nb; i++)
                fprintf(stderr, "%d/%d,", d->fr.cdef_y_pri[i],
                        d->fr.cdef_y_sec[i]);
            fprintf(stderr, " uvPri=");
            for (int i = 0; i < nb; i++)
                fprintf(stderr, "%d/%d,", d->fr.cdef_uv_pri[i],
                        d->fr.cdef_uv_sec[i]);
            fprintf(stderr, " usesLR=%d lrType=%d,%d,%d lrUnits=%dx%d,%dx%d"
                    " sr=%d\n",
                    d->fr.uses_lr, d->fr.lr_type[0], d->fr.lr_type[1],
                    d->fr.lr_type[2],
                    d->lr_unit_cols[0], d->lr_unit_rows[0],
                    d->lr_unit_cols[1], d->lr_unit_rows[1],
                    d->fr.use_superres);
        }
    }
#endif
    av1_frame_t *fr = &d->fr;
    av1_seq_t *s = &d->seq;
    av1_mi_grid_t *g = &d->mi;
#ifdef BRAN_TELEM
    /* DEBLOCK / CDEF / LR wall split (us). Staged per-sample
     * via d->bt_sample (foundry chain step / sync entry set it). */
    int64_t bt_db0 = 0, bt_cd0 = 0, bt_lr0 = 0;
#endif

    /* debug kill switches: BRAN_NO_FILTERS skips deblock+CDEF entirely;
     * BRAN_NO_DEBLOCK / BRAN_NO_CDEF disable one stage */
    static int no_filters = -1, no_deblock = -1, no_cdef = -1;
    if (no_filters < 0) {
        no_filters = getenv("BRAN_NO_FILTERS") ? 1 : 0;
        no_deblock = getenv("BRAN_NO_DEBLOCK") ? 1 : 0;
        no_cdef = getenv("BRAN_NO_CDEF") ? 1 : 0;
    }
    if (no_filters) return;

    /* Deblocking (7.14) */
    AV1_PROF_ENTER(AV1_PROF_DEBLOCK);
#ifdef BRAN_TELEM
    bt_db0 = av1_bt_now_us();
#endif
    if (!no_deblock && !fr->coded_lossless && !fr->allow_intrabc) {
        lf_build_luts(d);
        /* when the LF pipeline ran bands during the tile stage,
         * finish the remainder instead of the classic full-frame
         * drivers (re-running pass0 on filtered rows would corrupt) */
        if (d->lfpipe.armed && d->lfpipe.deblockOn) {
            lfpipe_finish_deblock(d);
#ifdef BRAN_TELEM
            av1_bt_add(BT_DEBLOCK, av1_bt_now_us() - bt_db0,
                       d->bt_sample);
#endif
            AV1_PROF_LEAVE();
            goto lfpipe_cdef;
        }
        /* LFPACK pass-split: build(0) -> walk pass 0 -> build(1)
         * (overwrites the shared E arrays; metadata-only, so it may
         * run while pass-0-filtered pixels are irrelevant to it) ->
         * walk pass 1. The sweeps are pure functions of the mi grid,
         * which is final after decode; only the per-plane p0-before-p1
         * PIXEL order matters, and any cross-plane interleaving
         * preserves it (the parallel twin has shipped exactly this
 * order since). Walkers are the same wrappers as before:
         * they consult d->lfpack.on per plane, so a build failure
         * falls back to the classic walkers for BOTH passes. */
        int nw = 0;
#if !defined(AV1_BLKDBG) && !defined(AV1_CANARY) && !defined(AV1_LFDBG)
        /* jobs[] holds 3 * 128 bands: 16..4096 MI (64..16384 px) per
         * side keeps every stream in bounds; outside that range (only
         * possible for hostile headers) stay sequential. */
        if (d->mi.mi_rows >= 16 && d->mi.mi_cols >= 16 &&
            d->mi.mi_rows <= 4096 && d->mi.mi_cols <= 4096) {
            nw = lf_worker_count();
            if (nw < 2) nw = 0;
        }
#endif
        static int no_cp0 = -1, no_cp1 = -1;
        if (no_cp0 < 0) {
            no_cp0 = getenv("BRAN_NO_LFCH_P0") ? 1 : 0;
            no_cp1 = getenv("BRAN_NO_LFCH_P1") ? 1 : 0;
        }
        /* Empirical conformance rule (dav1d + libaom agree, verified
         * via bit-level tests): the loop filter deltas (e.g. the
         * INTRA_FRAME +1 default from setup_past_independence) can
         * lift a ZERO base level to 1 per the spec-literal 7.14.5
         * formula, but NO reference decoder filters in that case --
         * encoders never rely on it. Luma filtering only happens when
         * a luma base level is nonzero; chroma keeps the 7.14.1
         * per-plane gate. DFD v7: the luma deblock is OFF on the
         * chroma-only filter lane (av1_lf_luma_off) -- the luma plane
         * keeps the accepted folded approximation tier while the
         * chroma reference chain carries its filter deltas. */
        int lumaOn =
            (fr->loop_filter_level[0] || fr->loop_filter_level[1])
            && !av1_lf_luma_off(d);
#ifdef BRAN_LF_CENSUS
        { unsigned long long t0 = bran_tsc();
        lf_build_edge_lists(d);
        cl_t_build += bran_tsc() - t0; }
#else
        lf_build_edge_lists(d);   /* both passes staged at once */
#endif
        for (int pass = 0; pass < 2; pass++) {
            if (nw >= 2) {
                lf_deblock_parallel(d, nw, pass);
                continue;
            }
            if (lumaOn) {
                if (pass == 0)
                    lf_luma_pass0(d, 0, d->mi.mi_rows);
                else
                    lf_luma_pass1(d, 0, d->mi.mi_cols, 0, d->mi.mi_rows);
            }
            for (int p = 1; p < d->planes && p < 3; p++) {
                if (!fr->loop_filter_level[1 + p]) continue;
                if (pass == 0) {
                    if (!no_cp0)
                        lf_chroma_pass0(d, p, 0, d->mi.mi_rows);
                } else {
                    if (!no_cp1)
                        lf_chroma_pass1(d, p, 0, d->mi.mi_cols,
                                        0, d->mi.mi_rows);
                }
            }
        }
    }
#ifdef BRAN_TELEM
    av1_bt_add(BT_DEBLOCK, av1_bt_now_us() - bt_db0, d->bt_sample);
#endif
    AV1_PROF_LEAVE();

    /* pipeline-armed frames jump here after lfpipe_finish_deblock;
     * armed-but-deblock-off frames fall through naturally */
lfpipe_cdef: ;
    /* Loop restoration active? (spec 7.17; superres upscaling 7.16 not
     * implemented, LR requires the upscaled frame pair) */
    /* lrActive must hold when ANY plane is restored. lr_units_frame_init
     * zeroes lr_unit_cols[p] for planes with lr_type[p] == 0, so gating on
     * the LUMA grid alone silently skipped chroma-only restoration frames
     * luma bit-exact, chroma +-6, because the chroma SGR never ran. */
    int lrActive = fr->uses_lr && !fr->use_superres &&
                   ((d->lr_units[0] && d->lr_unit_cols[0] > 0) ||
                    (d->lr_unit_rows[1] && d->lr_units[1] &&
                     d->lr_unit_cols[1] > 0) ||
                    (d->lr_unit_rows[2] && d->lr_units[2] &&
                     d->lr_unit_cols[2] > 0));
    /* THE R16 CHROMA-DEBLOCK ARM: the CDEF and LR stay skipped under
     * the arm (the deblock-only closure -- the full CLF twin's CDEF
     * measured +10.6ms for U 0.24 -> 0.17 and the same residual
     * patch: not worth it; the LR measured zero on the corpus). */
    if (d->lf_clf_db) lrActive = 0;
    static int lr_superres_warned;
    if (fr->uses_lr && fr->use_superres && !lr_superres_warned) {
        lr_superres_warned = 1;
        fprintf(stderr, "av1: superres + loop restoration not supported, "
                        "restoration skipped\n");
    }

    /* CDEF (7.15) */
    AV1_PROF_ENTER(AV1_PROF_CDEF);
#ifdef BRAN_TELEM
    bt_cd0 = av1_bt_now_us();
#endif
    int cdef_ran = 0;
    if (!no_cdef && !d->lf_clf_db && s->enable_cdef && !fr->coded_lossless &&
        !fr->allow_intrabc) {
        /* Frame-level no-op gate: if every selectable strength pair is
         * (0,0), the filter is the identity for the entire frame and
         * CdefFrame == CurrFrame by construction. Skip the whole stage
         * (full-frame copy + plane swap) -- bit-identical, saves a
         * complete plane pass on clean/low-QP streams. */
        int nIdx = 1 << fr->cdef_bits;
        int anyStr = 0;
        for (int i = 0; i < nIdx && !anyStr; i++)
            if (fr->cdef_y_pri[i] || fr->cdef_y_sec[i] ||
                fr->cdef_uv_pri[i] || fr->cdef_uv_sec[i])
                anyStr = 1;
        if (!anyStr && !lrActive) {
            /* CDEF is a frame-wide identity and LR is off (or inactive):
             * nothing to do at all. */
        } else
        if (!anyStr && lrActive) {
            /* LR needs CdefFrame == CurrFrame: pass d->cur as cdefP. */
        } else {
        /* pipeline-armed frames already set the scratch up at
         * group begin (it must exist BEFORE the tile stage so bands
         * can filter into it); re-running the release/acquire dance
         * mid-frame would be wasted at best */
        int lfpipe_cdef_armed = d->lfpipe.armed && d->lfpipe.cdefOn;
        if (!lfpipe_cdef_armed) {
        /* full-frame scratch, capacity-checked per frame (grows with the
         * max geometry seen; fixes the old fixed 4096/2048-row guess).
         * buf3 mode: the scratch is a pool triple (cdef_b); d->cdef_p[]
         * is resynced from it every stage, so the raw-pointer swap
         * below stays consistent with the role tags. */
        if (d->buf3_on) {
            if (!d->cdef_b || d->cdef_b->y_stride != d->y_stride ||
                d->cdef_b->buf_h < d->buf_h) {
                if (d->cdef_b) {
                    /* release only what we own (rc counted), then
                     * acquire an exact-stride triple: g_cdef content
                     * is laid out at d->y_stride (see acquire_exact) */
                    av1_buf3_release(d, d->cdef_b);
                    d->cdef_b = NULL;
                }
                d->cdef_b = av1_buf3_acquire_exact(d, d->y_stride, d->buf_h);
            }
            if (d->cdef_b) {
                d->cdef_p[0] = d->cdef_b->p[0];
                d->cdef_p[1] = d->cdef_b->p[1];
                d->cdef_p[2] = d->cdef_b->p[2];
            }
        } else {
        size_t yb = (size_t)d->y_stride * d->buf_h;
        size_t cb = (size_t)d->c_stride * (d->buf_h / 2);
        if (yb > g_cdef_cap_y) {
            uint8_t *np = (uint8_t *)realloc(g_cdef_leg[0], yb);
            if (np) { g_cdef_leg[0] = np; g_cdef_cap_y = yb; }
        }
        if (d->planes > 1 && cb > g_cdef_cap_c) {
            uint8_t *n1 = (uint8_t *)realloc(g_cdef_leg[1], cb);
            uint8_t *n2 = (uint8_t *)realloc(g_cdef_leg[2], cb);
            if (n1 && n2) {
                g_cdef_leg[1] = n1;
                g_cdef_leg[2] = n2;
                g_cdef_cap_c = cb;
            }
        }
        d->cdef_p[0] = g_cdef_leg[0];
        d->cdef_p[1] = g_cdef_leg[1];
        d->cdef_p[2] = g_cdef_leg[2];
        }
        }   /* end !lfpipe_cdef_armed scratch setup */
        if (d->cdef_p[0] && (d->planes == 1 || d->cdef_p[1])) {
            if (lfpipe_cdef_armed)
                lfpipe_finish_cdef(d);   /* remainder only */
            else
                cdef_run_rows(d);
            cdef_ran = 1;
            if (lrActive) {
                /* keep d->cur = UpscaledCurrFrame (deblocked, pre-CDEF);
                 * g_cdef holds UpscaledCdefFrame for loop restoration */
            } else {
                /* CdefFrame becomes the new CurrFrame */
                uint8_t *tmp = d->cur[0];
                d->cur[0] = d->cdef_p[0];
                d->cdef_p[0] = tmp;
                if (d->planes > 1) {
                    tmp = d->cur[1];
                    d->cur[1] = d->cdef_p[1];
                    d->cdef_p[1] = tmp;
                    tmp = d->cur[2];
                    d->cur[2] = d->cdef_p[2];
                    d->cdef_p[2] = tmp;
                }
                if (d->buf3_on && d->cdef_b) {
                    /* exchange the role tags WITH the raw pointers, and
                     * resync d->cur/strides to the triple now backing
                     * them (identical bytes; the pool hands the final
                     * frame's triple to the ref slots at wrapup). */
                    av1_buf3_t *tb = d->cur_b;
                    d->cur_b = d->cdef_b;
                    d->cdef_b = tb;
                    av1_buf3_bind_cur(d);
                }
            }
        }
        }   /* end gate else: strengths present */
    }

    /* Loop restoration (7.17): takes UpscaledCurrFrame (d->cur, deblocked)
     * + UpscaledCdefFrame (g_cdef, or d->cur when CDEF did not run, in
     * which case CdefFrame == CurrFrame per spec 7.15) and writes LrFrame
     * back into d->cur. */
#ifdef BRAN_TELEM
    av1_bt_add(BT_CDEF, av1_bt_now_us() - bt_cd0, d->bt_sample);
#endif
    AV1_PROF_LEAVE();   /* end CDEF stage */
#ifdef BRAN_TELEM
    bt_lr0 = av1_bt_now_us();
#endif
    AV1_PROF_ENTER(AV1_PROF_LR);
    if (lrActive) {
        const uint8_t *cdefP[3], *currP[3];
        if (cdef_ran) {
            cdefP[0] = d->cdef_p[0];
            cdefP[1] = d->cdef_p[1];
            cdefP[2] = d->cdef_p[2];
        } else {
            cdefP[0] = d->cur[0];
            cdefP[1] = d->cur[1];
            cdefP[2] = d->cur[2];
        }
        currP[0] = d->cur[0];
        currP[1] = d->cur[1];
        currP[2] = d->cur[2];
        lr_filter_frame(d, cdefP, currP);
    }
#ifdef BRAN_TELEM
    av1_bt_add(BT_LR, av1_bt_now_us() - bt_lr0, d->bt_sample);
#endif
    AV1_PROF_LEAVE();
}

/* =================================================================== */
/* REGION-GATED RECON (the v1.0.6 pipeline round)                       */
/* =================================================================== */
/* The v4 lane decodes at native geometry with the normative loop      */
/* filters running (the field's certified "no color bleeding"          */
/* picture). The v6 round measured its cost shape: the per-frame       */
/* critical path is RECON(N) then LF(N) then READY(N), and only then   */
/* RECON(N+1) -- the serial floor ("5.45-6.14 cores busy while the     */
/* ring sat empty; the wall time does not follow the work"). The       */
/* designed fix (NEXT_SESSION_PLAN): region-gate the cross-frame       */
/* dependency -- frame N+1's recon bands for region R start once       */
/* frame N's filter stage has made region R final, so RECON(N+1)       */
/* overlaps all of LF(N) and the frame period collapses from           */
/* RECON+LF to ~max(RECON, LF) WITHOUT touching a single output bit.   */
/*                                                                     */
/* The writer side publishes a monotone FILTERED FRONTIER (luma rows   */
/* [0, filt_rows) final; the chroma co-site rows are final too -- the  */
/* per-band step completes both planes before publishing) from inside  */
/* the filter stage; the reader side (av1_tile.c's band claims)        */
/* fences each band on the frontier past the band's reference read     */
/* extent. The gate (ff_gates_open) opens as soon as the writers are   */
/* at FFN_LF with their FINAL TRIPLE published, and the bind takes     */
/* the writer's triple directly (its rows are not final yet -- the     */
/* fence covers the content).                                          */
/*                                                                     */
/* Every kernel call below is the whole-frame stage's own call with a  */
/* row-range restriction -- the output is the sequential result by     */
/* construction; only the ORDER of independent pieces differs, per     */
/* the lfpipe's own battery-proven band rules:                         */
/*   pass1(b) after pass0(b-1), pass0(b), pass1(b-1);                  */
/*   cdef(b)   after pass1 through b+1 (the 8px row + 2px halo);       */
/*   lr(k)     after cdef through the stripe's read margin.            */

/* The frame's LF stage plan, EXACTLY the gates av1_loop_filter_frame */
/* applies (env kills, lossless/intrabc, the levels, CDEF strengths,  */
/* LR activation). Shared by the foundry's LF arm (the final-triple   */
/* and frontier decision) and the banded driver so the two can never  */
/* drift.                                                              */
void av1_lf_stage_plan(av1dec_t *d, int *dbOn, int *cdefRun, int *lrRun) {
    av1_frame_t *fr = &d->fr;
    av1_seq_t *s = &d->seq;
    *dbOn = 0;
    *cdefRun = 0;
    *lrRun = 0;
    {
        static int head_kill = -1, no_filters = -1, no_deblock = -1,
                   no_cdef = -1;
        if (head_kill < 0) {
            head_kill = getenv("AV1_NO_LF") ? 1 : 0;
            no_filters = getenv("BRAN_NO_FILTERS") ? 1 : 0;
            no_deblock = getenv("BRAN_NO_DEBLOCK") ? 1 : 0;
            no_cdef = getenv("BRAN_NO_CDEF") ? 1 : 0;
        }
        if (head_kill || no_filters) return;
        /* deblock: edges exist only where a level is nonzero */
        if (!no_deblock && !fr->coded_lossless && !fr->allow_intrabc) {
            int lv = fr->loop_filter_level[0] || fr->loop_filter_level[1];
            for (int p = 1; p < d->planes && p < 3; p++)
                if (fr->loop_filter_level[1 + p]) lv = 1;
            if (lv) *dbOn = 1;
        }
        /* CDEF: any selectable strength pair nonzero */
        if (!no_cdef && s->enable_cdef && !fr->coded_lossless &&
            !fr->allow_intrabc) {
            int nIdx = 1 << fr->cdef_bits;
            int anyStr = 0;
            for (int i = 0; i < nIdx && !anyStr; i++)
                if (fr->cdef_y_pri[i] || fr->cdef_y_sec[i] ||
                    fr->cdef_uv_pri[i] || fr->cdef_uv_sec[i])
                    anyStr = 1;
            if (anyStr) *cdefRun = 1;
        }
        /* LR: the whole-frame lrActive gate (7.17) */
        if (fr->uses_lr && !fr->use_superres &&
            ((d->lr_units[0] && d->lr_unit_cols[0] > 0) ||
             (d->lr_unit_rows[1] && d->lr_units[1] &&
              d->lr_unit_cols[1] > 0) ||
             (d->lr_unit_rows[2] && d->lr_units[2] &&
              d->lr_unit_cols[2] > 0)))
            *lrRun = 1;
    }
}

/* ------------------------------------------------------------------ */
/* The banded LF board: PARALLEL execution of the skewed schedule.     */
/*                                                                     */
/* WHY: the region-gate round shipped the skewed schedule as a purely  */
/* SEQUENTIAL loop on the single LF thread. On the field box class     */
/* (wide foundry, 6+ cores) that made the loop-filter stage -- the     */
/* biggest per-frame stage at 4K -- SINGLE-THREADED while every recon  */
/* band of the next frames fenced on its frontier: the frontier        */
/* advanced at one thread's pace, the readers stacked up behind it     */
/* (the field log's 1-5s gate meters, 13fps sustained, and the RAM     */
/* spiral from convoy-inflated node liveness). The dependency graph    */
/* itself is parallel -- only the execution was not.                   */
/*                                                                     */
/* THE DAG (exactly the sequential driver's own step rules, lifted     */
/* from step offsets to per-band dependencies -- every pair of ops     */
/* that can touch the same pixels keeps its sequential order):         */
/*   P0(b)  [pass0 band b]  : no deps.  Vertical-edge filtering is     */
/*                             per-row separable, so vertically        */
/*                             adjacent bands never interact (the      */
/*                             classic path's own certified parallel   */
/*                             pass0-band proof).                      */
/*   P1(b)  [pass1 band b]  : P0 bands 0..b+1 done (sequential step    */
/*                             b+1 ran pass0(b+1) earlier in the same  */
/*                             step), AND P1 band b-1 done: adjacent   */
/*                             pass1 bands share the 4-row halo at     */
/*                             the boundary (the lower band's first    */
/*                             horizontal edge filters rows the upper  */
/*                             band's last edge also wrote), so bands  */
/*                             CHAIN. Within a band the walk is        */
/*                             per-column separable: the band splits   */
/*                             into column strips (the classic path's  */
/*                             certified strip decomposition, row-     */
/*                             restricted) and the strips run in       */
/*                             parallel.                               */
/*   CD(b)  [cdef band b]   : P1 bands 0..b+1 done (sequential step    */
/*                             b+2; the 2px halo reads band b+1's top  */
/*                             rows). CDEF units are 64x64 and bands   */
/*                             are 64px-aligned, so units never        */
/*                             straddle bands and adjacent band jobs   */
/*                             are write-disjoint (the classic path    */
/*                             runs its cdef band jobs in parallel     */
/*                             with the same per-band calls).          */
/*   LR(k)  [lr stripe k]   : CD bands 0..k+1 done (sequential step    */
/*                             k+3's conservative margin). Stripes are */
/*                             write-disjoint (reads only the cdef     */
/*                             source plane).                          */
/* The frontier publication stays EXACTLY the sequential driver's      */
/* rule set, keyed to the same completion events (see bb_publish):     */
/*   lr active:    pub = 64k + 56 after LR stripe k (copy-back done);  */
/*   cdef only:    pub = 64*(b+1) after CD band b;                     */
/*   deblock only: pub = 64*b after P1 band b;                         */
/*   end of stage: pub = h.  Monotone, atomic, wake-throttled.         */
/*                                                                     */
/* EXECUTION: one global board, single-dispatcher (the LF thread, or   */
/* the claiming lane when the thread is off -- ff_lf_duty's lf_claim   */
/* CAS already serializes filter-node ownership). The DRIVER appends   */
/* ready jobs to a fixed ring and always drains them itself, so the    */
/* stage can never stall for helpers (worst case = the sequential      */
/* skew, today's shipped shape); the foundry lanes help through        */
/* av1_bb_help_all() from ff_find_work step 0 -- the same help-first   */
/* contract as the classic LF board. Job order within a stage is       */
/* ascending band (the sequential order); between write-disjoint jobs  */
/* the interleaving is free (the classic path's parallelism proof      */
/* class -- same per-band calls, same values).                         */
/*                                                                     */
/* A/B twin: BRAN_BBSEQ=1 pins the sequential skewed loop (the shipped */
/* v1.0.6 region-gate shape) for the invariant battery.                */
/* ------------------------------------------------------------------ */
#define BB_MAXB 80        /* 16-MI bands; 4K = 34, 8K = 68 */
#define BB_MAXLR 140      /* 64px LR stripes; 8K = 128 + 3 */
#define BB_RING 1024      /* P0 + P1 strips + CD + LR job slots */

typedef struct bb_job_s {
    void (*fn)(void *ctx, struct bb_job_s *j);
    int band;                 /* band / stripe index */
    int plane;                /* pass1 strip plane */
    int c0, c1;               /* pass1 strip column range (mi cols) */
    volatile int32_t *counter;/* per-band completion counter to bump */
} bb_job_t;

typedef struct {
    av1dec_t *d;
    ff_node_t *n;
    /* the plan (setup once per node; read-only for the jobs) */
    int dbOn, cdefRun, lrRun, lumaOn;
    int nb, ns, mi_rows, mi_cols, h;
    int nplanes;              /* 1 or 3 (mono) */
    int p1_strips[BB_MAXB];   /* strip jobs per pass1 band */
    const uint8_t *cdefP[3];
    const uint8_t *currP[3];
    int no_lr;
    int lr_plane[3];         /* R26: per-plane restored predicate,
                              * latched at setup so the driver's
                              * deferred copy-back knows which planes
                              * staged their stripes in g_lrbuf */
    int chroma_lv[3];         /* loop_filter_level[1+p] snapshot */
    /* the ready ring */
    bb_job_t ring[BB_RING];
    volatile int njobs;       /* total jobs appended (fixed at setup+) */
    volatile int published;   /* jobs [0, published) are claimable */
    volatile long claim;      /* CAS ticket cursor */
    volatile int completed;   /* jobs fully run */
    /* per-band completion counters (release-stored by the runners) */
    volatile int32_t p0_done[BB_MAXB];
    volatile int32_t p1_done[BB_MAXB];
    volatile int32_t cd_done[BB_MAXB];
    volatile int32_t lr_done[BB_MAXLR];
    /* helper accounting (quiescence before the next node reuses) */
    volatile int helpers;
    volatile int active;
} bb_board_t;

static bb_board_t g_bb;

/* R27 -- THE BOARD ABORT: set by av1ff_wedge_mark (the join-leak
 * path -- the wedge latch), cleared by ff_spawn (a fresh session;
 * the latch guarantees no spawn happens while a leaked board thread
 * lives). A leaked LF thread / lane still inside the board must
 * STOP touching decoder state the reset is about to abandon: the
 * claimer skips every pending job's BODY (counters still complete,
 * so no waiter can hang) and the driver loop breaks at the flag,
 * publishes the full frontier, and retires -- the leaked thread
 * self-drains and exits at its stop check instead of writing into
 * cur[] planes the session reset released (the field seek crash:
 * bb_lr_fn's fallback memcpy to NULL+31*stride). */
static volatile int g_bb_abort = 0;
/* R29 census witness (telemetry only): board bodies currently
 * executing (claimed, past the abort check, inside j->fn). The leak
 * injector prints it at the teardown join -- the field crash needs a
 * body in flight across the release. */
static volatile int g_bb_inflight = 0;
int av1_bb_inflight(void) {
    return __atomic_load_n(&g_bb_inflight, __ATOMIC_ACQUIRE);
}
void av1_bb_abort_set(int on) {
    __atomic_store_n(&g_bb_abort, on ? 1 : 0, __ATOMIC_RELEASE);
}

/* the sequential twin pin (A/B: the shipped region-gate shape) */
static int bb_seq_pinned(void) {
    static int cached = -1;
    if (cached < 0) {
        const char *e = getenv("BRAN_BBSEQ");
        cached = (e && *e && strcmp(e, "0")) ? 1 : 0;
    }
    return cached;
}

/* THE R26 PLAN==SUBMIT INVARIANT: the strip width of a pass1 band's
 * column split for one plane. The PLAN (p1_strips[], the p1_done
 * counter target) and the SUBMISSION (the appended jobs) must agree
 * BY CONSTRUCTION: the old plan counted raw `nstrip` per plane while
 * the submit clamped ns2 by (mi_cols+7)/8 -- on a wide foundry any
 * frame narrower than ~64*nstrip px (a 320px-wide clip on the 7-lane
 * field box) planned strips that could never be submitted, p1_done
 * could never reach its target, the p1c cursor froze, and the driver
 * loop spun forever (the narrow-frame variant of the r26 freeze
 * class -- "lower resolution videos freeze too"). One shared formula
 * closes the whole class. */
static int bb_p1_strip_sw(int miW, int nstrip, int step) {
    int ns2 = nstrip;
    if (ns2 > (miW + 7) / 8) ns2 = (miW + 7) / 8;
    if (ns2 < 1) ns2 = 1;
    int sw = (miW + ns2 - 1) / ns2;
    while (sw % step) sw++;
    return sw;
}

/* ---- the job bodies: the sequential driver's own calls, verbatim,
 * restricted to one band / one pass1 strip ---- */
static void bb_p0_fn(void *ctx, bb_job_t *j) {
    bb_board_t *B = (bb_board_t *)ctx;
    av1dec_t *d = B->d;
    av1_frame_t *fr = &d->fr;
    int r0 = j->band * 16, r1 = r0 + 16;
    if (r1 > B->mi_rows) r1 = B->mi_rows;
    if (B->lumaOn) lf_luma_pass0(d, r0, r1);
    for (int p = 1; p < B->nplanes && p < 3; p++)
        if (fr->loop_filter_level[1 + p])
            lf_chroma_pass0(d, p, r0, r1);
}

static void bb_p1_fn(void *ctx, bb_job_t *j) {
    bb_board_t *B = (bb_board_t *)ctx;
    av1dec_t *d = B->d;
    int p0 = j->band * 16, p1 = p0 + 16;
    if (p1 > B->mi_rows) p1 = B->mi_rows;
    if (j->plane == 0) {
        if (B->lumaOn)
            lf_luma_pass1(d, j->c0, j->c1, p0, p1);
    } else {
        if (d->fr.loop_filter_level[1 + j->plane])
            lf_chroma_pass1(d, j->plane, j->c0, j->c1, p0, p1);
    }
}

static void bb_cd_fn(void *ctx, bb_job_t *j) {
    bb_board_t *B = (bb_board_t *)ctx;
    av1dec_t *d = B->d;
    int c0 = j->band * 16, c1 = c0 + 16;
    if (c1 > B->mi_rows) c1 = B->mi_rows;
    for (int r = c0; r < c1; r += 2) cdef_row(d, r);
}

static void bb_lr_fn(void *ctx, bb_job_t *j) {
    bb_board_t *B = (bb_board_t *)ctx;
    av1dec_t *d = B->d;
    av1_frame_t *fr = &d->fr;
    int k = j->band;
    /* R26: FILTER ONLY -- the stripe's rows land in the g_lrbuf
     * staging plane; the DRIVER copies them back into d->cur one
     * stripe behind (see bb_run_parallel's lcb cursor). The direct
     * copy-back this job used to do raced the NEIGHBOR stripes'
     * out-of-stripe reads (lr_source reads +-2 rows around the
     * stripe from UpscaledCurrFrame = d->cur -- spec 7.17.6), so a
     * boundary row could be read pre- or post-restoration depending
     * on scheduling: the run-to-run +-1 nondeterminism the t7
     * battery caught. Deferred by one stripe, every neighbor read
     * provably sees the pre-LR deblocked rows, and the stripe's OWN
     * in-stripe rows are never touched by another stripe's
     * copy-back (stripes tile [0,h) exactly), so the values are the
     * whole-frame phase structure's exact ones. */
    for (int p = 0; p < B->nplanes && p < 3; p++) {
        const int subY = p ? d->seq.subsampling_y : 0;
        const int subX = p ? d->seq.subsampling_x : 0;
        const int stride = p ? d->c_stride : d->y_stride;
        const int planeH = (fr->frame_height + subY) >> subY;
        const int pw = (fr->upscaled_width + subX) >> subX;
        if (planeH < 1 || pw < 1) continue;
        /* R29 PLANE-PARK fault injection (test knob, never in
         * field): parks the runner at the TOP of each plane's work
         * -- before the restored/fallback branch evaluates. The
         * r28 field crash shape is a body preempted mid-plane-loop
         * across an entire teardown (the wedge + the join leak +
         * the binding release all landed inside ONE body: the
         * resumed loop re-loaded d->cur[p], found it NULLed by
         * av1ff_node_release_bindings, and memcpy'd to NULL +
         * i*stride -- WRITE to 0x0, the field log). BRAN_FFBODYDELAY
         * =ms holds each plane's evaluation open so the
         * teardown-aimed leak injector (BRAN_FFLEAKINJECT=lf) can
         * land the release inside the park; the wake then evaluates
         * the fallback condition POST-release (captured cdefP vs
         * NULLed cur) and takes the memcpy -- the deterministic
         * bench twin of the field crash. Off by default. */
        {
            static int pp_delay_ms = -1;
            if (pp_delay_ms < 0) {
                const char *e = getenv("BRAN_FFBODYDELAY");
                pp_delay_ms = (e && *e) ? atoi(e) : 0;
            }
            if (pp_delay_ms > 0) {
#ifdef _WIN32
                Sleep(pp_delay_ms);
#else
                struct timespec req = { pp_delay_ms / 1000,
                                        (pp_delay_ms % 1000) * 1000000 };
                nanosleep(&req, NULL);
#endif
            }
        }
        /* R29 BB_TRACE witness (test knob): what the body actually
         * sees per plane -- the field crash needs plane>=1 with
         * lr_type==0 and cur[] NULLed by a teardown release. */
        {
            static int bb_trace = -1;
            if (bb_trace < 0)
                bb_trace = getenv("BB_TRACE") ? 1 : 0;
            if (bb_trace)
                fprintf(stderr, "BBLR k=%d p=%d lrtype=%d "
                        "cdefP_ne_cur=%d curNULL=%d\n",
                        k, p, fr->lr_type[p] ? 1 : 0,
                        B->cdefP[p] != d->cur[p] ? 1 : 0,
                        d->cur[p] == NULL ? 1 : 0);
        }
        int ssY = (-8 + 64 * k) >> subY;
        int seY = ssY + (64 >> subY) - 1;
        int y0 = ssY > 0 ? ssY : 0;
        int y1 = seY < planeH - 1 ? seY : planeH - 1;
        if (ssY >= planeH || y0 > y1) continue;
        int restored = !B->no_lr && fr->lr_type[p] &&
                       d->lr_units[p] && d->lrbuf[p];
        if (restored) {
            lr_stripe(d, p, B->cdefP[p], B->currP[p], d->lrbuf[p],
                      k, 1);
        } else if (B->cdefP[p] != d->cur[p]) {
            /* LrFrame[plane] = CdefFrame[plane] for this stripe's
             * rows (the whole-frame's per-plane copy, scoped to the
             * stripe; no LR filter of any other stripe reads a
             * not-restored plane, so the in-job copy is race-free) */
            for (int i = y0; i <= y1; i++)
                memcpy(d->cur[p] + (size_t)i * stride,
                       B->cdefP[p] + (size_t)i * stride,
                       (size_t)pw);
        }
    }
}

/* ---- claiming: the driver and every helper share the ticket space.
 * CAS-claim (no overshoot: a ticket >= published is never consumed),
 * run one job, bump its band counter + the completed tally. */
static int bb_claim_one(void) {
    for (;;) {
        long c = __atomic_load_n(&g_bb.claim, __ATOMIC_RELAXED);
        int pub = __atomic_load_n(&g_bb.published, __ATOMIC_ACQUIRE);
        if (c >= pub) return 0;
        if (__sync_bool_compare_and_swap(&g_bb.claim, c, c + 1)) {
            bb_job_t *j = &g_bb.ring[c];
            if (!__atomic_load_n(&g_bb_abort, __ATOMIC_ACQUIRE)) {
                __sync_fetch_and_add(&g_bb_inflight, 1);
                j->fn((void *)&g_bb, j);
                __sync_fetch_and_sub(&g_bb_inflight, 1);
            }
            /* aborted: the body is skipped but the counters still
             * complete -- no driver or helper can wait on it */
            __sync_fetch_and_add(j->counter, 1);
            __sync_fetch_and_add(&g_bb.completed, 1);
            av1_progress_stamp();
            return 1;
        }
    }
}

/* the lane help hook (ff_find_work step 0, next to the classic LF
 * board). Same in/out helper accounting as av1_lf_board_help_all: a
 * helper counts itself in, re-checks active (a board that retired
 * between the two loads is skipped -- its fields belong to a driver
 * that already quiesced the slot), counts itself out. */
int av1_bb_help_all(void) {
    int did = 0;
    /* R29 test knob: BRAN_NO_BBHELP=1 keeps helper LANES off the
     * banded board -- the r29 crash reproduction needs the LF
     * thread as the SOLE body runner (a helper lane finishing its
     * body lets the driver retire the board mid-body of another
     * runner, mutating B->nplanes under it). Never set in field. */
    {
        static int no_help = -1;
        if (no_help < 0) {
            const char *e = getenv("BRAN_NO_BBHELP");
            no_help = (e && *e && strcmp(e, "0")) ? 1 : 0;
        }
        if (no_help) return 0;
    }
    if (!__atomic_load_n(&g_bb.active, __ATOMIC_ACQUIRE)) return 0;
    __sync_fetch_and_add(&g_bb.helpers, 1);
    if (__atomic_load_n(&g_bb.active, __ATOMIC_ACQUIRE)) {
        while (bb_claim_one()) did++;
    }
    __sync_fetch_and_sub(&g_bb.helpers, 1);
    return did;
}

/* the frontier publication: the sequential driver's own rules, keyed
 * to contiguous completion cursors (a row range is FINAL only when
 * EVERY band/stripe below it completed -- the parallel completions
 * can finish out of order; the cursors restore the sequential
 * publication points exactly). pub values are identical to the skew's
 * own (s-offset) formulas at the same completion events. */
static void bb_publish(bb_board_t *B, int p1c, int cdc, int lrc,
                       int *cur_pub, int *last_wake) {
    int h = B->h;
    int pub;
    if (B->lrRun) {
        pub = (lrc >= B->ns) ? h : (lrc > 0 ? 64 * (lrc - 1) + 56 : 0);
    } else if (B->cdefRun) {
        pub = (cdc >= B->nb) ? h : 64 * cdc;
    } else {
        pub = (p1c >= B->nb) ? h : (p1c > 0 ? 64 * (p1c - 1) : 0);
    }
    if (pub < 0) pub = 0;
    if (pub > h) pub = h;
    if (pub > *cur_pub) {
        *cur_pub = pub;
        __atomic_store_n(&B->n->filt_rows, pub, __ATOMIC_RELEASE);
        if (pub - *last_wake >= RGATE_WAKE_STRIDE || pub >= h) {
            *last_wake = pub;
            av1ff_wake();
        }
    }
}

/* append one job to the ring (driver only). */
static int bb_append(void (*fn)(void *, bb_job_t *), int band, int plane,
                     int c0, int c1, volatile int32_t *counter) {
    if (g_bb.njobs >= BB_RING) return 0;
    bb_job_t *j = &g_bb.ring[g_bb.njobs];
    j->fn = fn;
    j->band = band;
    j->plane = plane;
    j->c0 = c0;
    j->c1 = c1;
    j->counter = counter;
    __atomic_store_n(&g_bb.published, g_bb.njobs + 1,
                     __ATOMIC_RELEASE);
    g_bb.njobs++;
    return 1;
}

/* The parallel driver. Returns 1 when the stage ran; 0 when the
 * caller must fall back to the sequential skew (ring overflow -- the
 * geometry classes are sized so this never fires in practice). */
static int bb_run_parallel(av1dec_t *d, ff_node_t *n,
                           int dbOn, int cdefRun, int lrRun,
                           const uint8_t *cdefP[3],
                           const uint8_t *currP[3],
                           int no_lr) {
    av1_frame_t *fr = &d->fr;
    const int h = d->h > 0 ? d->h : fr->frame_height;
    const int mi_rows = d->mi.mi_rows;
    const int bh = 16;
    int nb = (mi_rows + bh - 1) / bh;
    int ns = (h + 8 + 63) / 64;
    int nstrip = av1_tp_pool_workers();
    if (nstrip < 1) nstrip = 1;
    if (nstrip > 8) nstrip = 8;
    if (ns < 1) ns = 1;
    if (nb < 1) nb = 1;
    if (nb > BB_MAXB || ns > BB_MAXLR) return 0;   /* caller falls back */

    /* wait out any straggler helper from the previous node's board
     * before touching the fields (the previous driver already
     * quiesced; this closes the reuse window defensively) */
    while (__atomic_load_n(&g_bb.helpers, __ATOMIC_ACQUIRE) != 0) {
#if defined(__x86_64__) || defined(__i386__)
        __builtin_ia32_pause();
#endif
#ifdef _WIN32
        SwitchToThread();
#else
        sched_yield();
#endif
    }

    g_bb.d = d;
    g_bb.n = n;
    g_bb.dbOn = dbOn;
    g_bb.cdefRun = cdefRun;
    g_bb.lrRun = lrRun;
    g_bb.lumaOn = fr->loop_filter_level[0] || fr->loop_filter_level[1];
    g_bb.nb = nb;
    g_bb.ns = ns;
    g_bb.mi_rows = mi_rows;
    g_bb.mi_cols = d->mi.mi_cols;
    g_bb.h = h;
    g_bb.nplanes = d->seq.monochrome ? 1 : 3;
    g_bb.no_lr = no_lr;
    for (int p = 0; p < 3; p++) {
        g_bb.cdefP[p] = cdefP[p];
        g_bb.currP[p] = currP[p];
        g_bb.chroma_lv[p] = fr->loop_filter_level[1 + p];
        g_bb.lr_plane[p] = lrRun && !no_lr && fr->lr_type[p]
                           && d->lr_units[p] && d->lrbuf[p];
    }
    memset((void *)g_bb.p0_done, 0, sizeof g_bb.p0_done);
    memset((void *)g_bb.p1_done, 0, sizeof g_bb.p1_done);
    memset((void *)g_bb.cd_done, 0, sizeof g_bb.cd_done);
    memset((void *)g_bb.lr_done, 0, sizeof g_bb.lr_done);
    g_bb.njobs = 0;
    g_bb.published = 0;
    g_bb.claim = 0;
    g_bb.completed = 0;
    g_bb.helpers = 0;
    __atomic_store_n(&g_bb.active, 0, __ATOMIC_RELEASE);

    /* pass1 band strips: the classic path's strip math (per plane,
     * ~nstrip column strips rounded to the plane's walk grid), row-
     * restricted to the band. Strip count per band is fixed here so
     * the p1_done counter has a known target -- THE R26 RULE: the
     * count comes from the SAME shared strip-width formula the
     * submission below uses (see bb_p1_strip_sw), never from raw
     * nstrip, so plan and submit cannot disagree on any geometry. */
    int njobs_planned = 0;
    for (int b = 0; b < nb; b++) {
        int strips = 0;
        if (dbOn) {
            for (int a = 0; a < g_bb.nplanes; a++) {
                int plane = (a == 0) ? 0 : a;
                int act = (plane == 0) ? g_bb.lumaOn
                                       : g_bb.chroma_lv[plane];
                if (!act) continue;
                int step = plane ? (1 << d->seq.subsampling_x)
                                 : 1;
                int sw = bb_p1_strip_sw(g_bb.mi_cols, nstrip, step);
                strips += (g_bb.mi_cols + sw - 1) / sw;
            }
        }
        g_bb.p1_strips[b] = strips;
        njobs_planned += strips;
    }
    if (dbOn) njobs_planned += nb;            /* P0 bands */
    if (cdefRun) njobs_planned += nb;         /* CD bands */
    if (lrRun) njobs_planned += ns;           /* LR stripes */
    if (njobs_planned > BB_RING) return 0;    /* caller falls back */

    /* P0 bands have no dependencies: append them all upfront (the
     * sequential skew also ran pass0(band s) at step s, first). */
    if (dbOn)
        for (int b = 0; b < nb; b++)
            bb_append(bb_p0_fn, b, 0, 0, 0, &g_bb.p0_done[b]);

    /* publish the board (helpers may now claim) */
    __atomic_store_n(&g_bb.active, 1, __ATOMIC_RELEASE);
    av1ff_wake();

    /* the driver loop: advance cursors, unlock dependents, publish
     * the frontier, drain jobs. The driver can always run the
     * ready-most job itself (P0 is fully appended and every other
     * stage unlocks from completions the driver can cause), so the
     * loop is deadlock-free without any helper. */
    int p0c = 0, p1c = 0, cdc = 0, lrc = 0;   /* contig cursors */
    int lcb = 0;   /* R26: LR copy-back cursor (stripes [0,lcb) landed) */
    int p1_sub = 0, cd_sub = 0, lr_sub = 0;   /* submission cursors */
    int cur_pub = 0, last_wake = 0;
    int overflow = 0;   /* ring-full sentinel (unreachable by the
                         * precheck; drains instead of falling back) */
    int total = njobs_planned;
    int done = __atomic_load_n(&g_bb.completed, __ATOMIC_ACQUIRE);
    int aborted_board = 0;
    while (done < total) {
        if (__atomic_load_n(&g_bb_abort, __ATOMIC_ACQUIRE)) {
            aborted_board = 1;
            break;
        }
        int progressed = 0;
        /* advance the contiguity cursors */
        while (p0c < nb &&
               __atomic_load_n(&g_bb.p0_done[p0c], __ATOMIC_ACQUIRE) >= 1)
            { p0c++; progressed = 1; }
        while (p1c < nb &&
               __atomic_load_n(&g_bb.p1_done[p1c], __ATOMIC_ACQUIRE)
                   >= g_bb.p1_strips[p1c])
            { p1c++; progressed = 1; }
        while (cdc < nb &&
               __atomic_load_n(&g_bb.cd_done[cdc], __ATOMIC_ACQUIRE) >= 1)
            { cdc++; progressed = 1; }
        while (lrc < ns &&
               __atomic_load_n(&g_bb.lr_done[lrc], __ATOMIC_ACQUIRE) >= 1)
            { lrc++; progressed = 1; }
        /* unlock dependents (ascending band, the sequential order).
         *
         * THE R26 STAGE-PRECEDENCE FIX (the field's 1080p-native
         * freeze, root cause): every stage's unlock gate must key on
         * the stage that ACTUALLY PRECEDES it in the pixel chain,
         * not on the nominal schedule neighbor. The old gates
         * assumed the full db->cdef->lr chain: CD required P1
         * unconditionally (wrong when deblock is OFF -- CDEF then
         * reads the recon plane, which is final before the stage
         * starts), and LR required CDC unconditionally (FATAL when
         * CDEF is OFF: zero CD jobs exist, cdc can never advance,
         * and the driver loop spins forever waiting to submit LR
         * stripes that can never unlock -- the deterministic wide-
         * foundry deadlock the field hit at open on dbOn+cdefOff+
         * lrOn keyframes: the UI-thread probe parked in collect,
         * the 10s deadline wedged the foundry, the destroy burned
         * its whole 12s join budget leaking the LF thread, and the
         * file either never opened or played first-frame-only).
         * Correct precedence: LR reads the CDEF plane when CDEF
         * ran, else the deblocked plane when deblock ran, else
         * recon; CD reads the deblocked plane when deblock ran,
         * else recon. Recon-finality is the stage's own entry
         * contract (bands_pending==0), so those shapes carry no
         * gate at all. */
        if (overflow) break;
        if (dbOn)
            while (p1_sub < nb &&
                   p0c >= ((p1_sub + 2 > nb) ? nb : p1_sub + 2)) {
                int b = p1_sub;
                for (int a = 0; a < g_bb.nplanes; a++) {
                    int plane = (a == 0) ? 0 : a;
                    int act = (plane == 0) ? g_bb.lumaOn
                                           : g_bb.chroma_lv[plane];
                    if (!act) continue;
                    int step = plane ? (1 << d->seq.subsampling_x)
                                     : 1;
                    int miW = g_bb.mi_cols;
                    int sw = bb_p1_strip_sw(miW, nstrip, step);
                    for (int lo = 0; lo < miW; lo += sw) {
                        int hi = lo + sw;
                        if (hi > miW) hi = miW;
                        if (!bb_append(bb_p1_fn, b, plane, lo, hi,
                                       &g_bb.p1_done[b])) {
                            /* UNREACHABLE: the precheck proved
                             * njobs_planned <= BB_RING and this loop
                             * appends exactly the planned strips. If
                             * it ever fires anyway, stop submitting
                             * and drain what is live -- the fallback
                             * re-run below must NEVER double-filter
                             * already-written rows, so the board
                             * completes (possibly partial) instead. */
                            overflow = 1;
                            break;
                        }
                    }
                }
                p1_sub++;
                progressed = 1;
            }
        if (cdefRun)
            while (cd_sub < nb &&
                   (!dbOn ||
                    p1c >= ((cd_sub + 2 > nb) ? nb : cd_sub + 2))) {
                if (!bb_append(bb_cd_fn, cd_sub, 0, 0, 0,
                               &g_bb.cd_done[cd_sub])) {
                    overflow = 1;   /* unreachable; see the P1 note */
                    break;
                }
                cd_sub++;
                progressed = 1;
            }
        if (lrRun)
            while (lr_sub < ns &&
                   (cdefRun
                        ? cdc >= ((lr_sub + 2 > nb) ? nb : lr_sub + 2)
                        : (!dbOn ||
                           p1c >= ((lr_sub + 2 > nb) ? nb
                                                     : lr_sub + 2)))) {
                if (!bb_append(bb_lr_fn, lr_sub, 0, 0, 0,
                               &g_bb.lr_done[lr_sub])) {
                    overflow = 1;   /* unreachable; see the P1 note */
                    break;
                }
                lr_sub++;
                progressed = 1;
            }
        /* R26 -- THE DEFERRED LR COPY-BACK. The LR jobs stage their
         * stripes in g_lrbuf; the rows land in d->cur only after BOTH
         * neighboring stripes' filters completed (their out-of-stripe
         * reads -- lr_source's spec-7.17.6 +-2-row clamp -- must see
         * the PRE-restoration deblocked rows, exactly like the
         * whole-frame path's filter-then-copy phase structure).
         * Stripe lcb's copy-back is safe once lrc >= lcb+2 (both
         * neighbors done); the LAST stripe needs no successor. The
         * frontier publishes the copy-back cursor, so the rgate
         * readers still never see a row above its publication. */
        while (lrRun && lcb < ns &&
               (lcb + 1 >= ns ? lrc >= ns : lrc >= lcb + 2)) {
            int k2 = lcb;
            for (int p = 0; p < g_bb.nplanes && p < 3; p++) {
                if (!g_bb.lr_plane[p]) continue;
                const int subY = p ? d->seq.subsampling_y : 0;
                const int subX = p ? d->seq.subsampling_x : 0;
                const int stride = p ? d->c_stride : d->y_stride;
                const int planeH =
                    (fr->frame_height + subY) >> subY;
                const int pw = (fr->upscaled_width + subX) >> subX;
                if (planeH < 1 || pw < 1) continue;
                int ssY = (-8 + 64 * k2) >> subY;
                int seY = ssY + (64 >> subY) - 1;
                int y0 = ssY > 0 ? ssY : 0;
                int y1 = seY < planeH - 1 ? seY : planeH - 1;
                if (ssY >= planeH || y0 > y1) continue;
                for (int i = y0; i <= y1; i++)
                    memcpy(d->cur[p] + (size_t)i * stride,
                           d->lrbuf[p] + (size_t)i * stride,
                           (size_t)pw);
            }
            lcb++;
            progressed = 1;
        }
        /* the frontier (same publication points as the skew; the LR
         * leg keys on the COPY-BACK cursor -- rows are final in
         * d->cur only once they landed) */
        bb_publish(&g_bb, p1c, cdc, lrRun ? lcb : lrc,
                   &cur_pub, &last_wake);
        /* drain one job (the driver is also a worker) */
        if (bb_claim_one()) progressed = 1;
        done = __atomic_load_n(&g_bb.completed, __ATOMIC_ACQUIRE);
        if (done < total && !progressed) {
#if defined(__x86_64__) || defined(__i386__)
            __builtin_ia32_pause();
#endif
            /* helpers may be running jobs; yield the core to them */
#ifdef _WIN32
            SwitchToThread();
#else
            sched_yield();
#endif
        }
    }
    /* final publication (the end-of-stage value; the swap below is
     * the caller's, exactly as the sequential driver left it) */
    if (overflow)
        fprintf(stderr, "BB-OVERFLOW nb=%d ns=%d planned=%d "
                "(unreachable path -- stage drained partial)\n",
                nb, ns, njobs_planned);
    /* R26: drain any copy-backs the loop exit left staged (the last
     * two stripes; every filter is complete once done==total).
     * R27: an ABORTED board skips the drain -- the wedge path may
     * have already released the planes it would write (the frozen
     * detach guarantees the leak case never gets here with live
     * state; this is the belt-and-suspenders for the wedge-only
     * abort without a leak). */
    while (lrRun && !aborted_board && lcb < ns) {
        int k2 = lcb;
        for (int p = 0; p < g_bb.nplanes && p < 3; p++) {
            if (!g_bb.lr_plane[p]) continue;
            const int subY = p ? d->seq.subsampling_y : 0;
            const int subX = p ? d->seq.subsampling_x : 0;
            const int stride = p ? d->c_stride : d->y_stride;
            const int planeH = (fr->frame_height + subY) >> subY;
            const int pw = (fr->upscaled_width + subX) >> subX;
            if (planeH < 1 || pw < 1) continue;
            int ssY = (-8 + 64 * k2) >> subY;
            int seY = ssY + (64 >> subY) - 1;
            int y0 = ssY > 0 ? ssY : 0;
            int y1 = seY < planeH - 1 ? seY : planeH - 1;
            if (ssY >= planeH || y0 > y1) continue;
            for (int i = y0; i <= y1; i++)
                memcpy(d->cur[p] + (size_t)i * stride,
                       d->lrbuf[p] + (size_t)i * stride,
                       (size_t)pw);
        }
        lcb++;
    }
    if (aborted_board) {
        /* publish the FULL frontier so any rgate reader parked on
         * this node's publication unblocks into its own recovery;
         * the frame's pixels are dead (the session is wedged) */
        __atomic_store_n(&n->filt_rows, n->filt_h, __ATOMIC_RELEASE);
        av1ff_wake();
    } else {
        bb_publish(&g_bb, p1c, cdc, lrRun ? lcb : lrc,
                   &cur_pub, &last_wake);
    }
    __atomic_store_n(&g_bb.active, 0, __ATOMIC_RELEASE);
    /* quiesce: no straggler helper may be inside the claim loop when
     * the NEXT node's setup rewrites the fields */
    while (__atomic_load_n(&g_bb.helpers, __ATOMIC_ACQUIRE) != 0) {
#if defined(__x86_64__) || defined(__i386__)
        __builtin_ia32_pause();
#endif
#ifdef _WIN32
        SwitchToThread();
#else
        sched_yield();
#endif
    }
    return 1;
}

/* THE R17 NATIVE-LUMA DEBLOCK ARM (the v10 slot-luma tail closure;
 * see the lf_clf_ydb field block in av1_internal.h). Called from
 * av1dec.c's dfdv10_refresh_triple RIGHT AFTER the quad-phase
 * rebuild writes the native luma plane -- the SINGLE universal
 * point every lane funnels through (the sync wrapup, the foundry's
 * pixel commit, and the rgate path alike), so the deblocked plane
 * is what enters the reference slots everywhere. LUMA ONLY: the
 * chroma deblock already ran in-chain (the r16 lf_clf_db arm); the
 * CDEF and LR stay skipped. The window (lf_ydb_p/lf_ydb_stride)
 * redirects lf_plane + lf_psh + the LFPACK walkers' base/stride,
 * so the passes below run the SAME native kernels over the SAME
 * native mi-grid decisions the identity's deblock runs -- the
 * output is bit-exact the identity's post-deblock luma. Sequential
 * passes only (no band workers): the call sits inside the decode
 * chain's serialization points and the ~5ms at 4K buys the
 * reference-chain exactness the CfL coupling needs. */
void av1_lf_ydb_deblock(av1dec_t *d, uint8_t *plane, int stride) {
    av1_frame_t *fr = &d->fr;
    if (!d || !plane || stride <= 0) return;
    if (fr->coded_lossless || fr->allow_intrabc) return;
    if (!(fr->loop_filter_level[0] || fr->loop_filter_level[1]))
        return;
    /* the frame's edge lists: pure mi-grid functions (the filter
     * stage may already have built them; rebuilding is idempotent
     * and costs ~1ms at 4K -- correctness over micro-cost) */
    lf_build_luts(d);
    lf_build_edge_lists(d);
    d->lf_ydb_p = plane;
    d->lf_ydb_stride = stride;
    lf_luma_pass0(d, 0, d->mi.mi_rows);
    lf_luma_pass1(d, 0, d->mi.mi_cols, 0, d->mi.mi_rows);
    d->lf_ydb_p = NULL;
    d->lf_ydb_stride = 0;
}

/* The banded filter driver. Schedule (step s):
 *   pass0(band s); pass1(band s-1); cdef(band s-2); lr stripe s-3;
 *   publish.
 * Publication rules (rows [0, pub) FINAL post-LF, monotone):
 *   lr active:    pub = the bottom of the last completed LR stripe
 *                 (its copy-back into cur happened this step);
 *   cdef only:    pub = the bottom of the last cdef'd band;
 *   deblock only: pub = the bottom of the band below the last
 *                 pass1'd band (band b's bottom rows are last written
 *                 by band b+1's top edge -- the lfpipe's own rule). */
void av1_lf_run_banded(av1dec_t *d, ff_node_t *n) {
    av1_frame_t *fr = &d->fr;
    int dbOn, cdefRun, lrRun;
    if (!d || !n) return;
    if (!n->rgate || !n->inst || d->lfpipe.armed || !d->buf3_on) {
        /* not our shape (eligibility excludes it; defensive): the
         * classic whole-frame stage, frontier completes at once */
        av1_loop_filter_frame(d);
        if (n->rgate) {
            __atomic_store_n(&n->filt_rows, n->filt_h,
                             __ATOMIC_RELEASE);
            av1ff_wake();
        }
        return;
    }
    av1_lf_stage_plan(d, &dbOn, &cdefRun, &lrRun);
    if (!dbOn && !cdefRun && !lrRun) {
        /* nothing filters: recon is already final and the arm
         * published the full height; nothing to do at all */
        return;
    }
#ifdef BRAN_TELEM
    int64_t bt_db0 = av1_bt_now_us();
#endif
    /* ---- deblock prep (the whole-frame's own sequence) ---- */
    const int lumaOn =
        fr->loop_filter_level[0] || fr->loop_filter_level[1];
    if (dbOn) {
        lf_build_luts(d);
        lf_build_edge_lists(d);   /* both passes staged at once */
    }
    /* ---- CDEF scratch (the whole-frame's buf3 branch) ---- */
    const uint8_t *cdefP[3], *currP[3];
    if (cdefRun) {
        if (!d->cdef_b || d->cdef_b->y_stride != d->y_stride ||
            d->cdef_b->buf_h < d->buf_h) {
            if (d->cdef_b) av1_buf3_release(d, d->cdef_b);
            d->cdef_b = av1_buf3_acquire_exact(d, d->y_stride, d->buf_h);
        }
        if (d->cdef_b) {
            d->cdef_p[0] = d->cdef_b->p[0];
            d->cdef_p[1] = d->cdef_b->p[1];
            d->cdef_p[2] = d->cdef_b->p[2];
        }
        cdefP[0] = d->cdef_p[0] ? d->cdef_p[0] : d->cur[0];
        cdefP[1] = d->planes > 1 && d->cdef_p[1] ? d->cdef_p[1]
                                                 : d->cur[1];
        cdefP[2] = d->planes > 2 && d->cdef_p[2] ? d->cdef_p[2]
                                                 : d->cur[2];
    } else {
        cdefP[0] = d->cur[0];
        cdefP[1] = d->cur[1];
        cdefP[2] = d->cur[2];
    }
    currP[0] = d->cur[0];
    currP[1] = d->cur[1];
    currP[2] = d->cur[2];
    /* ---- LR scratch (the whole-frame's g_lrbuf ensure: the stripe
     * staging plane; the DRIVER's deferred copy-back moves the
     * restored rows into d->cur one stripe behind the filters --
     * see bb_lr_fn) ---- */
    static int no_lr = -1;
    if (no_lr < 0) no_lr = getenv("BRAN_NO_LR") ? 1 : 0;
    if (lrRun) {
        const size_t yb = (size_t)d->y_stride * d->buf_h;
        const size_t cb = (size_t)d->c_stride * (d->buf_h / 2);
        if (!d->lrbuf[0] || yb > d->lrbuf_cap_y) {
            uint8_t *np = (uint8_t *)realloc(d->lrbuf[0], yb);
            if (np) { d->lrbuf[0] = np; d->lrbuf_cap_y = yb; }
        }
        if (d->planes > 1 && (!d->lrbuf[1] || cb > d->lrbuf_cap_c)) {
            uint8_t *n1 = (uint8_t *)realloc(d->lrbuf[1], cb);
            uint8_t *n2 = (uint8_t *)realloc(d->lrbuf[2], cb);
            if (n1 && n2) {
                d->lrbuf[1] = n1; d->lrbuf[2] = n2; d->lrbuf_cap_c = cb;
            } else { free(n1); free(n2); }
        }
    }
    /* ---- the schedule ----
     * DEFAULT: the PARALLEL banded board (bb_run_parallel -- the
     * skewed DAG executed as dependency-tracked band jobs on the
     * LF thread + the foundry lanes; the frontier publication and
     * every kernel call identical to the sequential skew). The
     * sequential loop below is the A/B twin + fallback: BRAN_BBSEQ=1
     * pins it, and the board's geometry precheck falls back to it
     * BEFORE any job ever ran (nb/ns beyond the board's sizing --
     * never on any real geometry). */
    int ran_parallel = 0;
    if (!bb_seq_pinned()) {
        ran_parallel = bb_run_parallel(d, n, dbOn, cdefRun, lrRun,
                                       cdefP, currP, no_lr);
    }
    const int h = d->h > 0 ? d->h : fr->frame_height;
    const int mi_rows = d->mi.mi_rows;
    const int bh = 16;                       /* MI rows per LF band */
    int nb = (mi_rows + bh - 1) / bh;
    int ns = (h + 8 + 63) / 64;              /* LR stripes (k grid) */
    if (ns < 1) ns = 1;
    int nsteps = (nb > ns ? nb : ns) + 3;
    int cur_pub = 0, last_wake = 0;
    if (ran_parallel) {
        /* the board already published the frontier through the same
         * completion events; the end-of-stage swap + the final
         * filt_rows=filt_h store below close the stage exactly as
         * the sequential path does */
    } else
    for (int s = 0; s < nsteps; s++) {
        int r0 = s * bh, r1 = r0 + bh;
        if (r1 > mi_rows) r1 = mi_rows;
        if (dbOn) {
            /* pass0(band s): vertical edges of the band's rows */
            if (s < nb) {
                if (lumaOn) lf_luma_pass0(d, r0, r1);
                for (int p = 1; p < d->planes && p < 3; p++)
                    if (fr->loop_filter_level[1 + p])
                        lf_chroma_pass0(d, p, r0, r1);
            }
            /* pass1(band s-1): horizontal edges, full width */
            if (s >= 1 && s - 1 < nb) {
                int q = s - 1;
                int p0 = q * bh;
                int p1 = p0 + bh;
                if (p1 > mi_rows) p1 = mi_rows;
                if (lumaOn)
                    lf_luma_pass1(d, 0, d->mi.mi_cols, p0, p1);
                for (int p = 1; p < d->planes && p < 3; p++)
                    if (fr->loop_filter_level[1 + p])
                        lf_chroma_pass1(d, p, 0, d->mi.mi_cols,
                                        p0, p1);
            }
        }
        /* cdef(band s-2): 64px rows; the 2px halo reads are the
         * SOURCE (deblocked) plane's rows, never cdef output */
        if (cdefRun && s >= 2 && s - 2 < nb) {
            int q = s - 2;
            int c0 = q * bh;
            int c1 = c0 + bh;
            if (c1 > mi_rows) c1 = mi_rows;
            for (int r = c0; r < c1; r += 2) cdef_row(d, r);
        }
        /* lr stripe s-3 (+ per-plane unrestored copies). R26: the
         * filter STAGES into g_lrbuf and the copy-back runs one
         * stripe behind (the block below) -- the old same-step
         * copy-back let stripe k+1's out-of-stripe reads (lr_source's
         * spec-7.17.6 +-2-row clamp, S->curr = d->cur) observe
         * stripe k's ALREADY-RESTORED rows instead of the pre-LR
         * deblocked ones: deterministic here (strictly sequential)
         * but value-wrong at every 64k+56 boundary row -- the exact
         * residual the reference battery measured against ffmpeg.
         * Deferring the copy-back until both neighbors' filters ran
         * reproduces the whole-frame phase structure's values. */
        if (lrRun && s >= 3 && s - 3 < ns) {
            int k = s - 3;
            for (int p = 0; p < d->planes && p < 3; p++) {
                const int subY = p ? d->seq.subsampling_y : 0;
                const int subX = p ? d->seq.subsampling_x : 0;
                const int stride = p ? d->c_stride : d->y_stride;
                const int planeH =
                    (fr->frame_height + subY) >> subY;
                const int pw = (fr->upscaled_width + subX) >> subX;
                if (planeH < 1 || pw < 1) continue;
                int ssY = (-8 + 64 * k) >> subY;
                int seY = ssY + (64 >> subY) - 1;
                int y0 = ssY > 0 ? ssY : 0;
                int y1 = seY < planeH - 1 ? seY : planeH - 1;
                if (ssY >= planeH || y0 > y1) continue;
                int restored = !no_lr && fr->lr_type[p] &&
                               d->lr_units[p] && d->lrbuf[p];
                if (restored) {
                    lr_stripe(d, p, cdefP[p], currP[p], d->lrbuf[p],
                              k, 1);
                } else if (cdefP[p] != d->cur[p]) {
                    /* LrFrame[plane] = CdefFrame[plane] for this
                     * stripe's rows (the whole-frame's per-plane
                     * copy, scoped to the stripe) */
                    for (int i = y0; i <= y1; i++)
                        memcpy(d->cur[p] + (size_t)i * stride,
                               cdefP[p] + (size_t)i * stride,
                               (size_t)pw);
                }
            }
        }
        /* R26: the deferred copy-back -- stripe (s-4)'s rows are safe
         * to land now: its neighbors (s-5) and (s-3) both filtered
         * (the (s-3) filter ran in the block above), so nobody will
         * read those rows from d->cur again. One stripe behind the
         * filters, exactly like the parallel driver's lcb cursor. */
        if (lrRun && s >= 4 && s - 4 < ns) {
            int k = s - 4;
            for (int p = 0; p < d->planes && p < 3; p++) {
                if (no_lr || !fr->lr_type[p] || !d->lr_units[p]
                    || !d->lrbuf[p])
                    continue;
                const int subY = p ? d->seq.subsampling_y : 0;
                const int subX = p ? d->seq.subsampling_x : 0;
                const int stride = p ? d->c_stride : d->y_stride;
                const int planeH =
                    (fr->frame_height + subY) >> subY;
                const int pw = (fr->upscaled_width + subX) >> subX;
                if (planeH < 1 || pw < 1) continue;
                int ssY = (-8 + 64 * k) >> subY;
                int seY = ssY + (64 >> subY) - 1;
                int y0 = ssY > 0 ? ssY : 0;
                int y1 = seY < planeH - 1 ? seY : planeH - 1;
                if (ssY >= planeH || y0 > y1) continue;
                for (int i = y0; i <= y1; i++)
                    memcpy(d->cur[p] + (size_t)i * stride,
                           d->lrbuf[p] + (size_t)i * stride,
                           (size_t)pw);
            }
        }
        /* the publication: rows [0, pub) are FINAL post-LF now */
        {
            int pub;
            if (lrRun) {
                /* R26: the copy-back (not the filter) cursor -- rows
                 * are final in d->cur only once they landed (stripe
                 * s-4 copied back above; -1 = nothing landed yet) */
                pub = (s - 4 >= 0) ? (s - 4) * 64 + 56 : 0;
                if (s - 3 >= ns) pub = h;
            } else if (cdefRun) {
                /* band s-2 is the last cdef'd band and its bottom
                 * 8px were just written by pass1(s-1)'s top edge
                 * earlier in THIS step -- both are final: claim
                 * through band s-2's bottom. */
                pub = (s - 1) * 64;
                if (s - 1 >= nb) pub = h;
            } else {
                pub = (s - 1) * 64;           /* band s-1's bottom */
                if (s - 1 >= nb) pub = h;
            }
            if (pub < 0) pub = 0;
            if (pub > h) pub = h;
            if (pub > cur_pub) {
                cur_pub = pub;
                __atomic_store_n(&n->filt_rows, pub,
                                 __ATOMIC_RELEASE);
                /* wake at stride granularity: the frontier store is
                 * monotone so a waking lane always sees the newest
                 * value; the stride bounds the fence latency while
                 * cutting the wake storm (the final store below
                 * always wakes). */
                if (pub - last_wake >= RGATE_WAKE_STRIDE ||
                    pub >= h) {
                    last_wake = pub;
                    av1ff_wake();
                }
            }
        }
    }
#ifdef BRAN_TELEM
    /* the banded stage is ONE pipeline: the bucket carries the whole
     * stage wall (the skewed schedule interleaves the stages, so
     * per-stage split would double-count the overlap). */
    av1_bt_add(BT_DEBLOCK, av1_bt_now_us() - bt_db0, d->bt_sample);
#endif
    /* R26: the tail copy-backs -- the last two staged stripes (the
     * loop's final LR filter is stripe ns-1; its own rows and
     * stripe ns-2's land here, after every filter has read) */
    if (lrRun) {
        for (int k = ns - 2; k < ns; k++) {
            if (k < 0) continue;
            for (int p = 0; p < d->planes && p < 3; p++) {
                if (no_lr || !fr->lr_type[p] || !d->lr_units[p]
                    || !d->lrbuf[p])
                    continue;
                const int subY = p ? d->seq.subsampling_y : 0;
                const int subX = p ? d->seq.subsampling_x : 0;
                const int stride = p ? d->c_stride : d->y_stride;
                const int planeH =
                    (fr->frame_height + subY) >> subY;
                const int pw = (fr->upscaled_width + subX) >> subX;
                if (planeH < 1 || pw < 1) continue;
                int ssY = (-8 + 64 * k) >> subY;
                int seY = ssY + (64 >> subY) - 1;
                int y0 = ssY > 0 ? ssY : 0;
                int y1 = seY < planeH - 1 ? seY : planeH - 1;
                if (ssY >= planeH || y0 > y1) continue;
                for (int i = y0; i <= y1; i++)
                    memcpy(d->cur[p] + (size_t)i * stride,
                           d->lrbuf[p] + (size_t)i * stride,
                           (size_t)pw);
            }
        }
    }
    /* the end-of-stage swap for the cdef-no-LR case (the whole-frame
     * path's exact bookkeeping: pointer exchange + buf3 roles) */
    if (cdefRun && !lrRun && d->cdef_p[0]) {
        uint8_t *tmp = d->cur[0];
        d->cur[0] = d->cdef_p[0];
        d->cdef_p[0] = tmp;
        if (d->planes > 1) {
            tmp = d->cur[1]; d->cur[1] = d->cdef_p[1]; d->cdef_p[1] = tmp;
            tmp = d->cur[2]; d->cur[2] = d->cdef_p[2]; d->cdef_p[2] = tmp;
        }
        if (d->buf3_on && d->cdef_b) {
            av1_buf3_t *tb = d->cur_b;
            d->cur_b = d->cdef_b;
            d->cdef_b = tb;
            av1_buf3_bind_cur(d);
        }
    }
    __atomic_store_n(&n->filt_rows, n->filt_h, __ATOMIC_RELEASE);
    av1ff_wake();
}
