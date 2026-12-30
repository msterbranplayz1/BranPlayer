/* av1_inter.c -- AV1 inter prediction.
 *
 * Implementation of the AV1 Bitstream & Decoding Process Specification
 * v1.0.0 with Errata 1: Find MV stack process (7.10.2) and its
 * sub-processes (scan row/col/point, search stacks, sorting, extra
 * search, context and clamping), assign MV syntax support (5.11.26,
 * 5.11.31, 5.11.32), motion vector scaling (7.11.3.3), block inter
 * prediction (7.11.3.4), rounding variables (7.11.3.2) and distance
 * weights (7.11.3.15).
 * LOCALWARP + GLOBALMV warp prediction (7.11.3.5-.8) and OBMC
 * (7.11.3.9-.10) are implemented here as well.
 * WEDGE/DIFFWTD compound blending (7.11.3.11/12/14) implemented here
 * using the generated WedgeMasks table (av1_wedge_masks.h).
 * Clean-room: written from the spec text only.
 *
 * Not yet implemented (parsed correctly, predicted with fallback):
 *   - interintra compound blending (7.11.3.13/14 interintra branch)*/
#include "av1_tile.h"
#include "av1_subpel.h"
#include "av1_warp.h"
#include "av1_smallxfer.h"   /* sx_fill/sx_copy inline spans */
#include "av1_wedge_masks.h"
#include "av1_profile.h"

#define REF_CAT_LEVEL 255
#define MAX_REF_MV_STACK_SIZE 8
#define MAX_FRAME_DISTANCE 31

/* MV-stack construction debug (AV1_DBG_STACK=order_hint) */
static int av1_dbg_stack_on = 0;
static int av1_dbg_stack_fo = -1;
/* Quant_Dist tables (spec 7.11.3.15) */
static const int quant_dist_weight[4][2] = {
    { 2, 3 }, { 2, 5 }, { 2, 7 }, { 1, MAX_FRAME_DISTANCE }
};
static const int quant_dist_lookup[4][2] = {
    { 9, 7 }, { 11, 5 }, { 12, 4 }, { 13, 3 }
};

static inline size_t mi_idx(av1_tile_t *t, int r, int c) {
    return (size_t)r * t->d->mi.mi_stride + c;
}
static inline int is_inside(av1_tile_t *t, int r, int c) {
    return c >= t->MiColStart && c < t->MiColEnd &&
           r >= t->MiRowStart && r < t->MiRowEnd;
}

static int has_newmv(int mode) {
    /* Internal YMode numbering (see av1_tile.c get_mode): single 0=NEWMV
     * 1=NEARESTMV 2=NEARMV 3=GLOBALMV; compound 8=NEAREST_NEARESTMV
     * 9=NEAR_NEARMV 10=NEAREST_NEWMV 11=NEW_NEARESTMV 12=NEAR_NEWMV
     * 13=NEW_NEARMV 14=GLOBAL_GLOBALMV 15=NEW_NEWMV.
     * Spec has_newmv: NEWMV, NEW_NEWMV, NEAR_NEWMV, NEW_NEARMV,
     * NEAREST_NEWMV, NEW_NEARESTMV = {0, 15, 12, 13, 10, 11}.
     * (Bug fix: previously tested 14 (GLOBAL_GLOBALMV) instead of
     * 15 (NEW_NEWMV), corrupting NewMvCount -> NewMvContext -> the
     * new_mv and compound_mode cdf contexts.) */
    return mode == 0 /* NEWMV */ || mode == 15 /* NEW_NEWMV */ ||
           mode == 12 /* NEAR_NEWMV */ || mode == 13 /* NEW_NEARMV */ ||
           mode == 10 /* NEAREST_NEWMV */ || mode == 11 /* NEW_NEARESTMV */;
}

/* find_mv_stack scratch -- per-thread for tile-parallel decoding */
static _Thread_local av1_mv_t stack_mv[8][2];
static _Thread_local int weight_stack[8];
/* merge-key: packed mirror of stack_mv for the hot merge scans.
 * Single-list entries pack (row,col) into the low u32 (high half
 * zero); compound entries pack all four i16 into one u64. The two
 * classes never mix within one find_mv_stack call (isCompound is
 * fixed per call and the stack rebuilds from NumMvFound=0), so one
 * array serves both. Keys are written at the scan-phase pushes and
 * read ONLY by the scan-phase merge loops: sort_stack runs after the
 * last scan and no key compare follows it (extra_search and the
 * combined/zero/global fills compare via field loads exactly as
 * before), so the sort never needs to move keys. Equality of the
 * packed u64 is exactly equality of the 2 (or 4) i16 components --
 * same condition, same iteration order, same merge semantics. */
static _Thread_local uint64_t stack_key[8];
static inline __attribute__((always_inline)) uint64_t
mv_key2(int16_t r, int16_t c) {
    return (uint32_t)(uint16_t)r | ((uint64_t)(uint16_t)c << 16);
}
static inline __attribute__((always_inline)) uint64_t
mv_key4(int16_t r0, int16_t c0, int16_t r1, int16_t c1) {
    return (uint32_t)(uint16_t)r0 | ((uint64_t)(uint16_t)c0 << 16) |
           ((uint64_t)(uint16_t)r1 << 32) | ((uint64_t)(uint16_t)c1 << 48);
}
static _Thread_local int NumMvFound, NewMvCount, FoundMatch, ZeroMvContext;

/* lower precision process (spec 7.10.2.10) */
static void lower_mv_precision(av1_tile_t *t, av1_mv_t *mv) {
    av1dec_t *d = t->d;
    if (d->fr.allow_high_precision_mv) return;
    int16_t *c = &mv->row;
    for (int i = 0; i < 2; i++) {
        int16_t v = c[i];
        if (d->fr.force_integer_mv) {
            int a = v < 0 ? -v : v;
            int aInt = (a + 3) >> 3;
            c[i] = (int16_t)(v > 0 ? (aInt << 3) : -(aInt << 3));
        } else {
            if (v & 1) c[i] = (int16_t)(v > 0 ? v - 1 : v + 1);
        }
    }
}

/* clamp_mv_row / clamp_mv_col (spec 5.11.53 / 5.11.54) */
static int clamp_mv_row(av1_tile_t *t, int mvec, int border) {
    av1dec_t *d = t->d;
    int bh4 = av1_num_4x4_high[t->MiSize];
    int mbToTopEdge = -((t->MiRow * AV1_MI_SIZE) * 8);
    int mbToBottomEdge = ((d->mi.mi_rows - bh4 - t->MiRow) * AV1_MI_SIZE) * 8;
    return av1_clip(mvec, mbToTopEdge - border, mbToBottomEdge + border);
}
static int clamp_mv_col(av1_tile_t *t, int mvec, int border) {
    av1dec_t *d = t->d;
    int bw4 = av1_num_4x4_wide[t->MiSize];
    int mbToLeftEdge = -((t->MiCol * AV1_MI_SIZE) * 8);
    int mbToRightEdge = ((d->mi.mi_cols - bw4 - t->MiCol) * AV1_MI_SIZE) * 8;
    return av1_clip(mvec, mbToLeftEdge - border, mbToRightEdge + border);
}

/* setup global mv (spec 7.10.2.1).
 * perf: called ~3.3k times/frame at 1080p (1M+ per 300-frame
 * corpus run, 4.9% of decode in the gprof native profile). The affine
 * arm's six gm_params are FRAME constants -- hoist the ref-indexed
 * loads + the (1<<16) subtracts + the precision branch decision out
 * of the per-block path via a small per-frame cache, refreshed on
 * RefFrame change. Arithmetic and order inside the two multiply
 * expressions are UNCHANGED (same int64 ops on the same values), so
 * the computed MVs are bit-identical; the A/B hash gate proves it. */
static void setup_global_mv(av1_tile_t *t, int refList, av1_mv_t *mv) {
    av1dec_t *d = t->d;
    int ref = t->RefFrame[refList];
    if (ref == AV1_INTRA_FRAME || d->fr.gm_type[ref] == 0) {
        mv->row = 0; mv->col = 0;
    } else if (d->fr.gm_type[ref] == 1) {
        /* TRANSLATION: the spec text prints mv[0]=gm_params[0], but the
         * warp equations (7.11.3.5: dstX uses warpParams[0]) fix p0 as
         * the X translation, and the MV convention (mv[0]=row=vertical,
         * per origY/origY in 7.11.3.4 and the MV_JOINT table) fixes
         * mv[0] as the Y component -- so the row must take p1. The
         * printed form is an internal inconsistency (row/col swap). */
        mv->row = (int16_t)(d->fr.gm_params[ref][1] >> (16 - 3));
        mv->col = (int16_t)(d->fr.gm_params[ref][0] >> (16 - 3));
    } else {
        /* hoist: the affine coefficients + precision are frame
         * constants; cache them keyed by (frame_counter, ref) in the
         * tile so the 1M-call path stops re-deriving them. */
        int cc = d->frame_counter;
        if (t->gmv_cache_frame != cc || t->gmv_cache_ref[refList] != ref
            || t->gmv_cache_dec != d) {
            t->gmv_cache_frame = cc;
            t->gmv_cache_ref[refList] = ref;
            t->gmv_cache_dec = d;
            const int *p = d->fr.gm_params[ref];
            t->gmv_cache_hp = d->fr.allow_high_precision_mv;
            /* xc = A*x + B*y + C ; yc = D*x + E*y + F  (frame constants) */
            t->gmv_c[refList][0] = (int64_t)(p[2] - (1 << 16));
            t->gmv_c[refList][1] = (int64_t)p[3];
            t->gmv_c[refList][2] = (int64_t)p[0];
            t->gmv_c[refList][3] = (int64_t)p[4];
            t->gmv_c[refList][4] = (int64_t)(p[5] - (1 << 16));
            t->gmv_c[refList][5] = (int64_t)p[1];
        }
        int bw = 4 * av1_num_4x4_wide[t->MiSize];
        int bh = 4 * av1_num_4x4_high[t->MiSize];
        int x = t->MiCol * AV1_MI_SIZE + bw / 2 - 1;
        int y = t->MiRow * AV1_MI_SIZE + bh / 2 - 1;
        const int64_t *c = t->gmv_c[refList];
        int64_t xc = c[0] * x + c[1] * y + c[2];
        int64_t yc = c[3] * x + c[4] * y + c[5];
        if (t->gmv_cache_hp) {
            mv->row = (int16_t)av1_round2_signed((int)yc, 16 - 3);
            mv->col = (int16_t)av1_round2_signed((int)xc, 16 - 3);
        } else {
            mv->row = (int16_t)(av1_round2_signed((int)yc, 16 - 2) * 2);
            mv->col = (int16_t)(av1_round2_signed((int)xc, 16 - 2) * 2);
        }
    }
    lower_mv_precision(t, mv);
}

static _Thread_local int av1_dbg_stack_add = -1;
static void dbg_add(const char *kind, int r, int c, int row, int col,
                    int w, int merged) {
    if (av1_dbg_stack_add < 0)
        av1_dbg_stack_add = getenv("AV1_DBG_STACK") ? 1 : 0;
    if (av1_dbg_stack_add)
        fprintf(stderr, "ADD %s r%d c%d mv(%d,%d) w%d n%d merged%d\n",
                kind, r, c, row, col, w, NumMvFound, merged);
}

/* search stack process (spec 7.10.2.8) -- the whole scan/
 * candidate chain is always_inline and carries the grid index in
 * (idx) so mi_idx is computed once per candidate instead of 3-4x
 * (the old outlined chain recomputed it per array access and the
 * call round-trips defeated CSE). Loads, values, merge/append
 * order all identical. */
static inline __attribute__((always_inline)) void
search_stack(av1_tile_t *t, size_t idx, int mvRow, int mvCol, int weight,
             int candList) {
    av1dec_t *d = t->d;
    av1_mi_grid_t *g = &d->mi;
    int candMode = g->ymodes[idx];
    int candSize = g->misizes[idx];
    int large = (4 * (av1_num_4x4_wide[candSize] < av1_num_4x4_high[candSize]
                      ? av1_num_4x4_wide[candSize]
                      : av1_num_4x4_high[candSize])) >= 8;
    av1_mv_t candMv;
    if ((candMode == 3 /* GLOBALMV */ || candMode == 14 /* GLOBAL_GLOBALMV */) &&
        d->fr.gm_type[t->RefFrame[0]] > 1 && large) {
        candMv = t->GlobalMvs[0];
    } else {
        candMv.row = g->mvs[idx * 4 + candList * 2];
        candMv.col = g->mvs[idx * 4 + candList * 2 + 1];
    }
    lower_mv_precision(t, &candMv);
    if (has_newmv(candMode)) NewMvCount++;
    FoundMatch = 1;
    uint64_t key = mv_key2(candMv.row, candMv.col);
    for (int i = 0; i < NumMvFound; i++) {
        if (stack_key[i] == key) {
            weight_stack[i] += weight;
            dbg_add("search", mvRow, mvCol, candMv.row, candMv.col,
                    weight, 1);
            return;
        }
    }
    if (NumMvFound < MAX_REF_MV_STACK_SIZE) {
        stack_mv[NumMvFound][0] = candMv;
        weight_stack[NumMvFound] = weight;
        stack_key[NumMvFound] = mv_key2(candMv.row, candMv.col);
        NumMvFound++;
        dbg_add("search", mvRow, mvCol, candMv.row, candMv.col, weight, 0);
        if (av1_dbg_stack_on)
            fprintf(stderr, "  ADDS mi(%d,%d) mv=(%d,%d) w=%d NEW%d\n",
                    mvRow, mvCol, candMv.row, candMv.col, weight,
                    NumMvFound - 1);
    }
}

/* compound search stack process (spec 7.10.2.9) */
static inline __attribute__((always_inline)) void
compound_search_stack(av1_tile_t *t, size_t idx, int mvRow, int mvCol,
                       int weight) {
    av1dec_t *d = t->d;
    av1_mi_grid_t *g = &d->mi;
    av1_mv_t candMvs[2];
    candMvs[0].row = g->mvs[idx * 4];
    candMvs[0].col = g->mvs[idx * 4 + 1];
    candMvs[1].row = g->mvs[idx * 4 + 2];
    candMvs[1].col = g->mvs[idx * 4 + 3];
    int candMode = g->ymodes[idx];
    if (candMode == 14) {   /* GLOBAL_GLOBALMV (15 is NEW_NEWMV) */
        for (int refList = 0; refList < 2; refList++)
            if (d->fr.gm_type[t->RefFrame[refList]] > 1)
                candMvs[refList] = t->GlobalMvs[refList];
    }
    lower_mv_precision(t, &candMvs[0]);
    lower_mv_precision(t, &candMvs[1]);
    /* Spec 7.10.2.9: the has_newmv -> NewMvCount increment is stated
     * AFTER the merge/add/full branch list, i.e. it applies to ALL
     * branches (merge included -- "the process has no effect" refers
     * only to the stack update). Counting it before the early-return
     * merge path is required; the old placement (after the loop) skipped
     * merged compound candidates, corrupting NewMvContext -> the*/
    if (has_newmv(candMode)) NewMvCount++;
    FoundMatch = 1;
    uint64_t key = mv_key4(candMvs[0].row, candMvs[0].col,
                           candMvs[1].row, candMvs[1].col);
    for (int i = 0; i < NumMvFound; i++) {
        if (stack_key[i] == key) {
            weight_stack[i] += weight;
            if (av1_dbg_stack_on)
                fprintf(stderr, "  ADDC mi(%d,%d) mv=(%d,%d)(%d,%d) w+%d"
                        " MERGE->%d\n", mvRow, mvCol,
                        candMvs[0].row, candMvs[0].col,
                        candMvs[1].row, candMvs[1].col, weight, i);
            return;
        }
    }
    if (NumMvFound < MAX_REF_MV_STACK_SIZE) {
        stack_mv[NumMvFound][0] = candMvs[0];
        stack_mv[NumMvFound][1] = candMvs[1];
        weight_stack[NumMvFound] = weight;
        stack_key[NumMvFound] = mv_key4(candMvs[0].row, candMvs[0].col,
                                        candMvs[1].row, candMvs[1].col);
        if (av1_dbg_stack_on)
            fprintf(stderr, "  ADDC mi(%d,%d) mv=(%d,%d)(%d,%d) w=%d NEW%d"
                    " mode=%d\n", mvRow, mvCol,
                    candMvs[0].row, candMvs[0].col,
                    candMvs[1].row, candMvs[1].col, weight, NumMvFound,
                    candMode);
        NumMvFound++;
    }
}

/* add reference motion vector process (spec 7.10.2.7) */
static inline __attribute__((always_inline)) void
add_ref_mv_candidate(av1_tile_t *t, size_t idx, int mvRow, int mvCol,
                     int isCompound, int weight) {
    av1dec_t *d = t->d;
    av1_mi_grid_t *g = &d->mi;
#ifdef BRAN_TELEM
    t->cen_mv++;   /* LOG2: mvstack call census (plain add) */
#endif
    /* NOTE: a packed 16B candidate record (one load replacing the
     * isinters -> refframes -> ymodes/misizes -> mvs chain) was built,
     * hash-proven bit-exact, and REVERTED after honest A/B: -O2
     * heavy-window +1.8%, -O3 +0..2.4% -- the out-of-order engine
     * already hides the L1 chain, and the mirror writes in mitail
     * cost more than the loads saved. Lesson: the mvstack tree's cost
     * is NOT load latency; it is instruction volume + branches + the
 * per-call fixed work. Recorded for the queue. */
    if (!g->isinters[idx]) return;
    if (!isCompound) {
        if (g->refframes[idx * 2] == t->RefFrame[0])
            search_stack(t, idx, mvRow, mvCol, weight, 0);
        if (g->refframes[idx * 2 + 1] == t->RefFrame[0])
            search_stack(t, idx, mvRow, mvCol, weight, 1);
    } else {
        if (g->refframes[idx * 2] == t->RefFrame[0] &&
            g->refframes[idx * 2 + 1] == t->RefFrame[1]) {
            compound_search_stack(t, idx, mvRow, mvCol, weight);
        }
    }
}

/* scan row process (spec 7.10.2.2) */
static inline __attribute__((always_inline)) void
scan_row(av1_tile_t *t, int deltaRow, int isCompound) {
    av1dec_t *d = t->d;
    av1_mi_grid_t *g = &d->mi;
    int bw4 = av1_num_4x4_wide[t->MiSize];
    int end4 = bw4 < (d->mi.mi_cols - t->MiCol) ? bw4 : (d->mi.mi_cols - t->MiCol);
    if (end4 > 16) end4 = 16;
    int deltaCol = 0;
    int useStep16 = (bw4 >= 16);
    if (deltaRow < -1 || deltaRow > 1) {
        deltaRow += t->MiRow & 1;
        deltaCol = 1 - (t->MiCol & 1);
    }
    int i = 0;
    int mvRow = t->MiRow + deltaRow;   /* loop-invariant ( hoist) */
    size_t stride = d->mi.mi_stride;
    while (i < end4) {
        int mvCol = t->MiCol + deltaCol + i;
        if (!is_inside(t, mvRow, mvCol)) break;
        size_t idx = (size_t)mvRow * stride + mvCol;
        int len = av1_num_4x4_wide[g->misizes[idx]];
        if (len > bw4) len = bw4;
        if (deltaRow < -1 || deltaRow > 1) len = len < 2 ? 2 : len;
        if (useStep16) len = len < 4 ? 4 : len;
        int weight = len * 2;
        add_ref_mv_candidate(t, idx, mvRow, mvCol, isCompound, weight);
        i += len;
    }
}

/* scan col process (spec 7.10.2.3) */
static inline __attribute__((always_inline)) void
scan_col(av1_tile_t *t, int deltaCol, int isCompound) {
    av1dec_t *d = t->d;
    av1_mi_grid_t *g = &d->mi;
    int bh4 = av1_num_4x4_high[t->MiSize];
    int end4 = bh4 < (d->mi.mi_rows - t->MiRow) ? bh4 : (d->mi.mi_rows - t->MiRow);
    if (end4 > 16) end4 = 16;
    int deltaRow = 0;
    int useStep16 = (bh4 >= 16);
    if (deltaCol < -1 || deltaCol > 1) {
        deltaRow = 1 - (t->MiRow & 1);
        deltaCol += t->MiCol & 1;
    }
    int i = 0;
    int mvCol = t->MiCol + deltaCol;   /* loop-invariant ( hoist) */
    size_t stride = d->mi.mi_stride;
    while (i < end4) {
        int mvRow = t->MiRow + deltaRow + i;
        if (!is_inside(t, mvRow, mvCol)) break;
        size_t idx = (size_t)mvRow * stride + mvCol;
        int len = av1_num_4x4_high[g->misizes[idx]];
        if (len > bh4) len = bh4;
        if (deltaCol < -1 || deltaCol > 1) len = len < 2 ? 2 : len;
        if (useStep16) len = len < 4 ? 4 : len;
        int weight = len * 2;
        add_ref_mv_candidate(t, idx, mvRow, mvCol, isCompound, weight);
        i += len;
    }
}

/* scan point process (spec 7.10.2.4) */
static inline __attribute__((always_inline)) void
scan_point(av1_tile_t *t, int deltaRow, int deltaCol,
           int isCompound) {
    av1dec_t *d = t->d;
    int mvRow = t->MiRow + deltaRow;
    int mvCol = t->MiCol + deltaCol;
    int weight = 4;
    /* Spec 7.10.2.4: if (is_inside(row, col)) add_ref_mv_candidate(...).
     * The is_inter check lives inside add_ref_mv_candidate, exactly as
     * the spec defines it; undecoded cells are zero-initialized to
     * INTRA_FRAME and are filtered by that check. */
    if (is_inside(t, mvRow, mvCol)) {
        add_ref_mv_candidate(t, (size_t)mvRow * d->mi.mi_stride + mvCol,
                             mvRow, mvCol, isCompound, weight);
    }
}

/* sorting process (spec 7.10.2.11) */
/* K-C1: insertion sort, descending by weight, STABLE.
 * The old bubble implementation called swap_stack (an out-of-line
 * function) once per COMPARISON; NumMvFound <= 8 makes asymptotics
 * irrelevant, so the call overhead dominated (mvsort measured
 * 2.5ms/frame-OBU on the heavy window -- 150ms over 59 OBUs).
 * Equivalence proof: both algorithms are stable descending sorts
 * on identical input -- bubble swaps only on strict weight[i-1] <
 * weight[i] (equal keys never swap, keeping incoming order), and
 * this insertion loop shifts an element left past only STRICTLY
 * smaller weights (stops at equal, also keeping incoming order).
 * Two stable sorts produce the same permutation, so the final
 * stack_mv/weight_stack contents are bit-identical. */
static void sort_stack(int start, int end, int isCompound) {
    int nl = 1 + isCompound;
    for (int i = start + 1; i < end; i++) {
        int w = weight_stack[i];
        av1_mv_t mv[2];
        mv[0] = stack_mv[i][0];
        if (nl > 1) mv[1] = stack_mv[i][1];
        int j = i;
        while (j > start && weight_stack[j - 1] < w) {
            weight_stack[j] = weight_stack[j - 1];
            stack_mv[j][0] = stack_mv[j - 1][0];
            if (nl > 1) stack_mv[j][1] = stack_mv[j - 1][1];
            j--;
        }
        weight_stack[j] = w;
        stack_mv[j][0] = mv[0];
        if (nl > 1) stack_mv[j][1] = mv[1];
    }
}

/* add extra mv candidate (spec 7.10.2.13) */
static _Thread_local av1_mv_t RefIdMvs[2][2], RefDiffMvs[2][2];
static _Thread_local int RefIdCount[2], RefDiffCount[2];

static int get_relative_dist(av1dec_t *d, int a, int b) {
    if (!d->seq.enable_order_hint) return 0;
    int diff = a - b;
    int m = 1 << (d->seq.order_hint_bits - 1);
    diff = (diff & (m - 1)) - (diff & m);
    return diff;
}

/* ------------------------------------------------------------------ */
/* Temporal MV prediction (spec 7.9 motion field estimation)           */
/* ------------------------------------------------------------------ */
#define AV1_REFMVS_LIMIT   ((1 << 12) - 1)
#define AV1_MAX_OFFSET_W   8
#define AV1_MAX_OFFSET_H   0

/* Div_Mult table (spec 7.9.3) */
static const int av1_div_mult[32] = {
    0,
    16384, 8192, 5461, 4096, 3276, 2730, 2340, 2048, 1820, 1638,
    1489, 1365, 1260, 1170, 1092, 1024, 963, 910, 862, 819, 780,
    744, 712,
    682, 655, 630, 606, 585, 564, 546, 528
};

#ifdef AV1_BLOCK_STATS
/* debug-only: gate the (voluminous) MVS traces to a frame range so a
 * full-file run stays loggable (AV1_MVS_FROM / AV1_MVS_TO, inclusive) */
static int av1_mvs_from = -1, av1_mvs_to = -1;
static int av1_mvs_in_range(int fc) {
    if (av1_mvs_from < 0) {
        const char *s = getenv("AV1_MVS_FROM");
        const char *e = getenv("AV1_MVS_TO");
        av1_mvs_from = s ? atoi(s) : 0;
        av1_mvs_to = e ? atoi(e) : (1 << 30);
    }
    return fc >= av1_mvs_from && fc <= av1_mvs_to;
}
#endif

/* get mv projection (spec 7.9.3) */
static void get_mv_projection(const int16_t mv[2], int numerator,
                              int denominator, int16_t projMv[2]) {
    int clippedDen = denominator > 31 ? 31 : denominator;
    int clippedNum = av1_clip(numerator, -31, 31);
    for (int i = 0; i < 2; i++) {
        int scaled = av1_round2_signed((int)mv[i] * clippedNum *
                                       av1_div_mult[clippedDen], 14);
        projMv[i] = (int16_t)av1_clip(scaled, -(1 << 14) + 1, (1 << 14) - 1);
    }
}

/* get block position (spec 7.9.4): returns the projected 8x8 block
 * index and raises *fail on out-of-bounds ( the old
 * file-static av1_proj_valid global cost a store->load forwarding
 * stall on EVERY cell -- twice -- in the hot walk; the out-param
 * keeps the exact same values with a local. */
static int mfmv_project(int v8, int delta, int dstSign, int max8,
                        int maxOff8, int *fail) {
    int base8 = (v8 >> 3) << 3;
    int offset8;
    if (delta >= 0)
        offset8 = delta >> (3 + 1 + 2);          /* 3 subpel + 1 + MI_SIZE_LOG2=2 */
    else
        offset8 = -((-delta) >> (3 + 1 + 2));
    v8 += dstSign * offset8;
    if (v8 < 0 || v8 >= max8 || v8 < base8 - maxOff8 ||
        v8 >= base8 + 8 + maxOff8)
        *fail = 1;
    return v8;
}

/* mfmv storage layout: [y8][x8][ref] -- the 7 ref-slot MV pairs of one
 * 8x8 cell are CONTIGUOUS. The projection writer stores all 7 with a
 * single cache-line touch instead of 7 scattered read-for-ownership
 * writes across frame-sized planes, and the tile-stage readers
 * (add_tpl_ref_mv) pick their slot without striding. Pure data-layout
 * change: identical values are stored and loaded, so the decode is
 * bit-exact by construction. Cell stride is 16 int16 (32 B): the 7
 * slot pairs (14 int16) plus 2 never-read pad elements, so the AVX2
 * store below is one clean 32 B write (readers use element indices
 * <= 2*6+1 = 13; the pads at 14/15 are dead). */
/* also defined in av1_internal.h for av1dec.c's seek-state tail --
 * keep the two in lockstep (the 32 B AVX2 cell layout is frozen). */
#ifndef MFMV_CELL_STRIDE
#define MFMV_CELL_STRIDE 16
#endif
#define MFMV_CELL(d, y8, x8) \
    (&(d)->mfmv[((size_t)(y8) * (d)->mfmv_w8 + (x8)) * MFMV_CELL_STRIDE])
#define MFMV_SLOT(d, y8, x8, ref) \
    (MFMV_CELL(d, y8, x8) + 2 * ((ref) - AV1_LAST_FRAME))
/* bytemap base -- one 32 B never-read TRASH cell sits between
 * the cell grid (mfmv[0 .. mfmv_alloc)) and the bytemap, absorbing
 * suppressed 8-wide stores; the bytemap's byte [cells] is the same
 * kind of sink for suppressed marks. mfmv_alloc is always a whole
 * number of 16-int16 cells, so both are 32 B-aligned and the layout
 * holds for pooled caps too. */
#define MFMV_BMAP(d) \
    ((uint8_t *)((d)->mfmv + (size_t)(d)->mfmv_alloc + MFMV_CELL_STRIDE))

#if defined(__x86_64__) || defined(__i386__)
#include <immintrin.h>
/* AVX2 twin of the 7-slot projection store (BRAN_NO_MFMVAVX=1 keeps
 * the scalar loop; runtime CPUID probe like the msac AVX2 twin).
 * Lane-exactness vs the scalar get_mv_projection loop:
 *  - numerators are clipped to [-31,31] (scalar clippedNum); the 8th
 *    lane is a pad (num 0 -> result 0, lands in the dead elements);
 *  - mult = av1_div_mult[clippedDen], clippedDen = min(refOffset,31)
 *    (posValid already bounds refOffset to [1,31]);
 *  - the scalar product mv*num*mult reassociates to (mv*mult)*num with
 *    NO overflow: |mv| <= 4095 (AV1_REFMVS_LIMIT_SAVE at store time),
 *    |mult| <= 16384 -> |mv*mult| < 2^27; *31 < 2^31, so the int32
 *    lane product equals the scalar two's-complement result;
 *  - Round2Signed(p,14): s = p>>31 (arithmetic), |p| = (p^s)-s
 *    (p != INT_MIN), (|p|+8192)>>14 (logical shift, |p| >= 0), then
 *    re-sign with (r^s)-s -- identical to the scalar sign split
 *    (n>=0: (n+8192)>>14; n<0: -((-n+8192)>>14));
 *  - clip to +-(1<<14)-1: packs_epi32 saturates at +-32767 only where
 *    the scalar clip would clamp anyway (|scaled| can reach 126872);
 *    the int16 min/max restores the exact +-16383 bound.
 * Debug-trace note: AV1_BLOCK_STATS per-write MFMVW lines only print
 * on the scalar path (same policy as the msac AVX2 twin). */
static int mfmv_avx2_ok(void) {
    static int cached = -1;
    if (cached < 0) {
        const char *e = getenv("BRAN_NO_MFMVAVX");
        cached = (!e || !*e || !strcmp(e, "0")) &&
                 __builtin_cpu_supports("avx2") ? 1 : 0;
    }
    return cached;
}
/* non-temporal mfmv cell stores (AVX2 path only; the escape
 * hatch keeps the plain-store twin A/B-able). */
static int mfmv_nt_ok(void) {
    /* NT (WC) stores are RETIRED from the mfmv path.
 * The under-load A/B divergence was chased as a WC
     * visibility interaction; the grid is written ONCE per est and
     * read by the NEXT frame's tile decode, so plain stores (L2-
     * resident for those readers) are both faster and free of the
     * weak-ordering class entirely. BRAN_MFMVNT is now a no-op kept
     * only so old env scripts stay harmless. */
    (void)0;
    static int cached = 0;
    return cached;
}

#ifdef AV1_PROFILE
/* measurement-only drill-down (prof builds; env AV1_ESTPROF=1): per-call
 * projection wall + write census, and the sentinel-fill wall. Zero cost
 * when off; NEVER compiled into ship/dbg (no AV1_PROFILE there).
 * Declared BEFORE the AVX2 walk twin so the twin's census hook can use
 * ep_nvalid (both are prof-only). */
#include <time.h>
static double ep_now_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1000.0 + ts.tv_nsec / 1e6;
}
static int ep_on = -1;
static long ep_nvalid;
static int ep_meas(void) {
    if (ep_on < 0) ep_on = getenv("AV1_ESTPROF") ? 1 : 0;
    return ep_on;
}
#endif

/* the whole 8x8 projection walk as a BRANCHLESS 8-wide AVX2 twin.
 * Dispatched by motion_field_projection when mfmv_avx2_ok(); the scalar
 * twin below keeps BRAN_NO_MFMVAVX=1 + no-AVX2 boxes. Same math, same
 * iteration order, same writes.
 *
 * Why 8-wide: the disassembly showed the per-cell scalar loop
 * compiles to ~14 conditional jumps per valid cell (srcRef filter,
 * round2 sign split, 6 mfmv_project bounds tests) + a serial bitmap
 * RMW (adjacent cells share a bitmap byte -> store->load forwarding
 * chains). At ~50% validity the branches mispredict -- that, not call
 * overhead, was the 43-cycles-per-cell. Structure of the fix:
 *
 *  phase 1 (pure vector, zero branches): load 8 srcRef bytes with one
 *   16 B load + pshufb (odd columns), gather the per-srcRef mult and
 *   validity from two 8-entry fused tables (built once per call from
 *   refOffsetTable -- identical values to the scalar chain), gather
 *   the 8 mv pairs, then compute the positioning projection
 *   (get_mv_projection + mfmv_project) 8 lanes wide. All scalar
 *   control flow becomes lane masks:
 *    - srcRef > INTRA && posValid  -> valT[8] gathered mask;
 *    - round2_signed sign split    -> srai31/xor/sub (proven lane
 *                                     pattern from the 7-slot block);
 *    - offset8 = delta>=0 ? delta>>6 : -((-delta)>>6)
 *                                  -> the same sign-split trick on
 *                                     |delta|>>6 (exact: delta is the
 *                                     clipped +-16383 projMv, never
 *                                     INT_MIN);
 *    - the 4 mfmv_project bounds   -> 4 vector compares ORed per
 *      test per component            comp (integer-exact).
 *   Lanes that fail anything get their v8 CLAMPED into range -- the
 *   clamp only touches lanes whose store is suppressed below.
 *
 *  phase 2 (per cell, still zero branches): movmsk the 8-lane ok mask
 *   to one GP byte; spill the 8 lane ci values to the stack. Per
 *   lane k: cmov the store target to the REAL cell when lane k is
 *   ok, to the never-read TRASH cell (mfmv + mfmv_alloc, 32 B) when
 *   not; cmov the bytemap byte to ci when ok, to the trash byte
 *   bmap[cells] when not. Plain 1-stores (idempotent -- many source
 *   cells can project to one target cell; store-to-store, no RMW
 *   chain). The 7-slot value block is reload-driven (mv/mult from
 *   L1) and is IDENTICAL instruction-for-instruction to the S1xx
 *   cell writer (lane equivalence note above) -- its values for
 *   masked-out lanes are garbage by design and never stored to any
 *   real cell.
 *
 *  x8 tail (w8 % 8 cells/row): the old scalar per-cell body, exact
 *  same semantics, writing the same bytemap. 4K/1440p/1080p never
 *  hit it (mi_cols>>1 is a multiple of 8 there).
 *
 * Bytemap vs bitmap: 1 byte per cell (cells+40 B tail region) instead
 * of 1 bit -- plain byte stores, no RMW serialization, and the
 * sentinel pass tests one byte instead of shift/mask. The trash cell
 * lives at mfmv+mfmv_alloc (always 32 B-aligned: alloc is a whole
 * number of 16-int16 cells), the bytemap right after it; the trash
 * byte bmap[cells] absorbs suppressed bytemap stores. Neither is
 * ever read: the sentinel pass iterates ci < cells, readers stay in
 * the grid, and every alloc sizes cells+40 bytes of tail. */
#ifdef AV1_PROFILE
/* xcheck (prof builds only; env AV1_MFMVXCK=1): replay the exact
 * scalar per-cell walk into a scratch grid + bytemap, then diff the
 * twin's real-grid results. Logs the first divergent cells with full
 * inputs. Diagnostic ONLY -- never in ship/dbg builds. */
__attribute__((target("avx2"), noinline))
static void mfp_xcheck_scalar(const av1dec_t *d, int srcIdx, int dstSign,
                              int refToCur,
                              const int refToDst[AV1_REFS_PER_FRAME],
                              const int *refOffsetTable,
                              int w8, int y0, int y1, int16_t *gm,
                              uint8_t *gb, size_t cells) {
    const av1_frame_t *f = &d->fr;
    const size_t stride = (size_t)d->mi.mi_stride;
    const int mfw8 = d->mfmv_w8;
    const int8_t *const rfbase = d->saved_ref_frames[srcIdx];
    const int16_t *const mvbase = d->saved_mvs[srcIdx];
    const int gnum = av1_clip(refToCur * dstSign, -31, 31);
    const int maxH8 = f->mi_rows >> 1, maxW8 = f->mi_cols >> 1;
    const __m256i v_8192x = _mm256_set1_epi32(8192);
    const __m128i v_hix = _mm_set1_epi16(16383);
    const __m128i v_lox = _mm_set1_epi16(-16383);
    __m256i v_nx = _mm256_setr_epi32(
        refToDst[0], refToDst[1], refToDst[2], refToDst[3], refToDst[4],
        refToDst[5], refToDst[6], 0);
    v_nx = _mm256_min_epi32(v_nx, _mm256_set1_epi32(31));
    v_nx = _mm256_max_epi32(v_nx, _mm256_set1_epi32(-31));
    for (int y8 = y0; y8 < y1; y8++) {
        const int8_t *const rfrow = rfbase + (size_t)(2 * y8 + 1) * stride;
        const int16_t *const mvrow =
            mvbase + (size_t)(2 * y8 + 1) * stride * 2;
        for (int x8 = 0; x8 < w8; x8++) {
            int srcRef = rfrow[2 * x8 + 1];
            if (srcRef <= AV1_INTRA_FRAME) continue;
            int refOffset = refOffsetTable[srcRef - AV1_LAST_FRAME];
            if (!(refOffset <= 31 && refOffset >= -31 && refOffset > 0))
                continue;
            const int16_t *const mv = mvrow + (2 * x8 + 1) * 2;
            int16_t projMv[2];
            get_mv_projection(mv, gnum, refOffset, projMv);
            int fail = 0;
            int py8 = mfmv_project(y8, projMv[0], dstSign, maxH8,
                                   AV1_MAX_OFFSET_H, &fail);
            int px8 = mfmv_project(x8, projMv[1], dstSign, maxW8,
                                   AV1_MAX_OFFSET_W, &fail);
            if (fail) continue;
            size_t ci = (size_t)py8 * mfw8 + px8;
            gb[ci] = 1;
            int16_t *cell = gm + ci * MFMV_CELL_STRIDE;
            int mult = av1_div_mult[refOffset > 31 ? 31 : refOffset];
            __m128i w[2];
            for (int comp = 0; comp < 2; comp++) {
                __m256i p = _mm256_mullo_epi32(
                    _mm256_set1_epi32((int)mv[comp] * mult), v_nx);
                __m256i s = _mm256_srai_epi32(p, 31);
                __m256i a = _mm256_sub_epi32(_mm256_xor_si256(p, s), s);
                __m256i r = _mm256_srli_epi32(
                    _mm256_add_epi32(a, v_8192x), 14);
                __m256i res = _mm256_sub_epi32(_mm256_xor_si256(r, s), s);
                __m128i wq = _mm_packs_epi32(
                    _mm256_castsi256_si128(res),
                    _mm256_extracti128_si256(res, 1));
                wq = _mm_min_epi16(wq, v_hix);
                wq = _mm_max_epi16(wq, v_lox);
                w[comp] = wq;
            }
            __m128i lo128 = _mm_unpacklo_epi16(w[0], w[1]);
            __m128i hi128 = _mm_unpackhi_epi16(w[0], w[1]);
            __m256i out = _mm256_inserti128_si256(
                _mm256_castsi128_si256(lo128), hi128, 1);
            _mm256_storeu_si256((__m256i *)cell, out);
        }
    }
    (void)cells;
}
static int mfp_xck_on(void) {
    static int x = -1;
    if (x < 0) x = getenv("AV1_MFMVXCK") ? 1 : 0;
    return x;
}
#endif
/* one "to" slot for eight cells -- the
 * per-cell comp loop's arithmetic (p = t * n; |p| + 8192 >> 14 with the
 * sign restored; clamp to +-16383) with the cells in the lanes. */
__attribute__((target("avx2"), always_inline))
static inline __m256i mfp_slot_proj_avx2(__m256i t, __m256i v_nk,
                                         __m256i v_8192, __m256i v_16383,
                                         __m256i v_m16383) {
    __m256i p = _mm256_mullo_epi32(t, v_nk);
    __m256i s = _mm256_srai_epi32(p, 31);
    __m256i a = _mm256_sub_epi32(_mm256_xor_si256(p, s), s);
    __m256i r = _mm256_srli_epi32(_mm256_add_epi32(a, v_8192), 14);
    __m256i res = _mm256_sub_epi32(_mm256_xor_si256(r, s), s);
    res = _mm256_min_epi32(res, v_16383);
    return _mm256_max_epi32(res, v_m16383);
}
#ifdef AV1_PROFILE
static long mfp_s302_fast, mfp_s302_slow;   /* path census */
#endif
/* twin: BRAN_NOMFPFAST=1 keeps every group on the per-cell path */
static int mfp_s302_on(void) {
    static int on = -1;
    if (on < 0) {
        const char *e = getenv("BRAN_NOMFPFAST");
        on = (e && *e && strcmp(e, "0")) ? 0 : 1;
    }
    return on;
}
__attribute__((target("avx2"), noinline))
static int mfp_walk_avx2(const av1dec_t *d, int srcIdx, int dstSign,
                          int refToCur, const int refToDst[AV1_REFS_PER_FRAME],
                          const int *refOffsetTable, uint8_t *bmap,
                          int w8, int y0, int y1, int nt) {
    const av1_frame_t *f = &d->fr;
    const size_t stride = (size_t)d->mi.mi_stride;
    const int mfw8 = d->mfmv_w8;
    int16_t *const mfmv = d->mfmv;
    const int8_t *const rfbase = d->saved_ref_frames[srcIdx];
    const int16_t *const mvbase = d->saved_mvs[srcIdx];
    int16_t *const trash = mfmv + (size_t)d->mfmv_alloc;
    /* the trash byte sits right after the WHOLE grid's bytemap
     * (bmap[cells]), not after the band being walked -- the allocation
     * sizes that tail from the full grid. */
    const size_t cells = (size_t)w8 * (size_t)d->mfmv_h8;
    /* per-call hoists */
    const int gnum = av1_clip(refToCur * dstSign, -31, 31);
    const int maxH8 = f->mi_rows >> 1, maxW8 = f->mi_cols >> 1;
    /* fused per-srcRef tables (srcRef is 0..7): multT[k] =
     * div_mult[clip(refOffsetTable[k-1],1,31)] (garbage-safe index
     * for never-used entries), valT[k] = -1 iff k>0 && posValid. On
     * valid lanes the mult equals the scalar walk's
     * av1_div_mult[refOffset > 31 ? 31 : refOffset] exactly (posValid
     * bounds refOffset to [1,31]); on invalid lanes it feeds only
     * suppressed stores.
     *
 * the tables are 16 entries and the phase-1
     * gather index is masked to 4 bits. saved_ref_frames cells
     * legitimately hold -1 (0xFF: intra / never-written cells) --
     * the old 8-entry tables fed that byte STRAIGHT into
     * _mm256_i32gather_epi32, reading multT[255] / valT[255]: 248
     * ints past an 8-entry STACK array, i.e. the executing thread's
     * stack residue. A zero-garbage valT[OOB] read as "invalid"
     * (the -1 lane was correctly skipped -- the fresh-stack luck
     * that kept the foundry looking clean); a dirty-stack read with
     * its sign bit set marked the -1 cell VALID and stored a
     * garbage-multiplier projection into the mfmv grid -- the
 * bimodal symbol/pixel divergence the entire hunt chased
     * (identical hashed inputs, different est output; single-lane
     * runs clean; every instrument suppressing it by re-rolling the
     * stack layout; box-to-box variance with stack residue). The
     * masked index (0xFF & 15 = 15) lands on valT[15] = 0: the -1
     * cell is invalid exactly like the scalar walk's
     * srcRef <= AV1_INTRA_FRAME continue. Entries 8..14 are
     * unreachable (rf bytes are 0..7 or 0xFF) and carry the same
     * safe invalid semantics. */
    int multT[16], valT[16];
    for (int k = 0; k < 16; k++) {
        int roff = (k > 0 && k < 8) ? refOffsetTable[k - 1] : 0;
        int ok = (k > 0 && k < 8) &&
                 roff <= 31 && roff >= -31 && roff > 0;
        int cden = roff > 31 ? 31 : (roff < 1 ? 1 : roff);
        multT[k] = av1_div_mult[cden];
        valT[k] = ok ? -1 : 0;
    }
    __m256i v_n = _mm256_setr_epi32(refToDst[0], refToDst[1], refToDst[2],
                                     refToDst[3], refToDst[4], refToDst[5],
                                     refToDst[6], 0);
    v_n = _mm256_min_epi32(v_n, _mm256_set1_epi32(31));
    v_n = _mm256_max_epi32(v_n, _mm256_set1_epi32(-31));
    const __m256i v_8192 = _mm256_set1_epi32(8192);
    const __m128i v_hi = _mm_set1_epi16(16383);
    const __m128i v_lo = _mm_set1_epi16(-16383);
    const __m256i v_gnum = _mm256_set1_epi32(gnum);
    const __m256i v_sign = _mm256_set1_epi32(dstSign);
    const __m256i v_lanex = _mm256_setr_epi32(0, 1, 2, 3, 4, 5, 6, 7);
    const __m256i v_not7 = _mm256_set1_epi32(~7);
    const __m256i v_zero = _mm256_setzero_si256();
    const __m256i v_one = _mm256_set1_epi32(1);
    const __m256i v_seven = _mm256_set1_epi32(7);
    const __m256i v_eight = _mm256_set1_epi32(8);
    const __m256i v_sixteen = _mm256_set1_epi32(16);
    const __m256i v_16383 = _mm256_set1_epi32(16383);
    const __m256i v_m16383 = _mm256_set1_epi32(-16383);
    const __m256i v_maxHm1 = _mm256_set1_epi32(maxH8 - 1);
    const __m256i v_maxWm1 = _mm256_set1_epi32(maxW8 - 1);
    const __m256i v_mfw8 = _mm256_set1_epi32(mfw8);
    const __m256i v_m15 = _mm256_set1_epi32(15);   /* gather mask */
    const __m128i shuf_odd = _mm_setr_epi8(0, 2, 4, 6, 8, 10, 12, 14,
                                           -1, -1, -1, -1, -1, -1, -1, -1);
    int32_t ci_buf[8] __attribute__((aligned(32)));
    const int s302 = mfp_s302_on();
#ifdef AV1_PROFILE
    /* xcheck: scalar replay into a scratch grid, diffed after the walk */
    int16_t *xg = NULL;
    uint8_t *xb = NULL;
    const size_t xcells = (size_t)w8 * (size_t)d->mfmv_h8;
    const size_t xc0 = (size_t)y0 * (size_t)w8;   /* diff the band */
    const size_t xc1 = (size_t)y1 * (size_t)w8;
    if (mfp_xck_on() && xcells) {
        xg = (int16_t *)malloc((xcells + 2) * 32 + xcells + 64);
        if (xg) {
            xb = (uint8_t *)(xg + (xcells + 2) * 16);
            memset(xg, 0, (xcells + 2) * 32);
            memset(xb, 0, xcells + 2);
            mfp_xcheck_scalar(d, srcIdx, dstSign, refToCur, refToDst,
                              refOffsetTable, w8, y0, y1, xg, xb, xcells);
        }
    }
#endif
    for (int y8 = y0; y8 < y1; y8++) {
        const int8_t *const rfrow = rfbase + (size_t)(2 * y8 + 1) * stride;
        const int16_t *const mvrow =
            mvbase + (size_t)(2 * y8 + 1) * stride * 2;
        int x8 = 0;
        for (; x8 + 8 <= w8; x8 += 8) {
            /* ---- phase 1: filter + positioning, 8 lanes, no branches */
            __m128i raw = _mm_loadu_si128((const __m128i *)(rfrow + 2 * x8 + 1));
            __m256i vref = _mm256_cvtepu8_epi32(
                _mm_shuffle_epi8(raw, shuf_odd));
            /* mask the gather index into the 16-entry tables;
             * -1 cells (0xFF -> 15) read valT[15] = 0 = invalid. */
            __m256i vrefm = _mm256_and_si256(vref, v_m15);
            __m256i vmul = _mm256_i32gather_epi32(multT, vrefm, 4);
            __m256i vvalid = _mm256_i32gather_epi32(valT, vrefm, 4);
            /* mv pair for lane k: int16 idx 4*(x8+k)+2, +3 */
            __m256i vidx = _mm256_add_epi32(
                _mm256_set1_epi32(4 * x8 + 2),
                _mm256_slli_epi32(v_lanex, 2));
            __m256i vpair = _mm256_i32gather_epi32((const int *)mvrow, vidx, 2);
            __m256i vmv0 = _mm256_srai_epi32(_mm256_slli_epi32(vpair, 16), 16);
            __m256i vmv1 = _mm256_srai_epi32(vpair, 16);
            /* comp 0: projMv[0] -> row (v8 base = y8, maxOff = 0) */
            __m256i py, failm;
            {
                __m256i p = _mm256_mullo_epi32(
                    _mm256_mullo_epi32(vmv0, v_gnum), vmul);
                __m256i s = _mm256_srai_epi32(p, 31);
                __m256i a = _mm256_sub_epi32(_mm256_xor_si256(p, s), s);
                __m256i r = _mm256_srli_epi32(
                    _mm256_add_epi32(a, v_8192), 14);
                __m256i res = _mm256_sub_epi32(
                    _mm256_xor_si256(r, s), s);
                res = _mm256_min_epi32(res, v_16383);
                res = _mm256_max_epi32(res, v_m16383);
                /* offset8 sign-split shift (see the header note) */
                __m256i ss = _mm256_srai_epi32(res, 31);
                __m256i aa = _mm256_sub_epi32(_mm256_xor_si256(res, ss), ss);
                __m256i sh = _mm256_srli_epi32(aa, 6);
                __m256i off = _mm256_sub_epi32(_mm256_xor_si256(sh, ss), ss);
                __m256i v8c = _mm256_add_epi32(
                    _mm256_set1_epi32(y8), _mm256_mullo_epi32(v_sign, off));
                __m256i base = _mm256_and_si256(_mm256_set1_epi32(y8), v_not7);
                failm = _mm256_or_si256(
                    _mm256_or_si256(
                        _mm256_cmpgt_epi32(v_zero, v8c),
                        _mm256_cmpgt_epi32(v8c, v_maxHm1)),
                    _mm256_or_si256(
                        _mm256_cmpgt_epi32(base, v8c),
                        _mm256_cmpgt_epi32(
                            v8c, _mm256_add_epi32(base, v_seven))));
                py = _mm256_min_epi32(_mm256_max_epi32(v8c, v_zero),
                                      v_maxHm1);
            }
            /* comp 1: projMv[1] -> col (v8 base = x8+lane, maxOff = 8) */
            __m256i px, failx;
            {
                __m256i p = _mm256_mullo_epi32(
                    _mm256_mullo_epi32(vmv1, v_gnum), vmul);
                __m256i s = _mm256_srai_epi32(p, 31);
                __m256i a = _mm256_sub_epi32(_mm256_xor_si256(p, s), s);
                __m256i r = _mm256_srli_epi32(
                    _mm256_add_epi32(a, v_8192), 14);
                __m256i res = _mm256_sub_epi32(
                    _mm256_xor_si256(r, s), s);
                res = _mm256_min_epi32(res, v_16383);
                res = _mm256_max_epi32(res, v_m16383);
                __m256i ss = _mm256_srai_epi32(res, 31);
                __m256i aa = _mm256_sub_epi32(_mm256_xor_si256(res, ss), ss);
                __m256i sh = _mm256_srli_epi32(aa, 6);
                __m256i off = _mm256_sub_epi32(_mm256_xor_si256(sh, ss), ss);
                __m256i v_xin = _mm256_add_epi32(_mm256_set1_epi32(x8), v_lanex);
                __m256i v8c = _mm256_add_epi32(v_xin,
                                               _mm256_mullo_epi32(v_sign, off));
                __m256i base = _mm256_and_si256(v_xin, v_not7);
                failx = _mm256_or_si256(
                    _mm256_or_si256(
                        _mm256_cmpgt_epi32(v_zero, v8c),
                        _mm256_cmpgt_epi32(v8c, v_maxWm1)),
                    _mm256_or_si256(
                        _mm256_cmpgt_epi32(
                            _mm256_sub_epi32(base, v_eight), v8c),
                        _mm256_cmpgt_epi32(
                            v8c, _mm256_sub_epi32(
                                     _mm256_add_epi32(base, v_sixteen),
                                     v_one))));
                px = _mm256_min_epi32(_mm256_max_epi32(v8c, v_zero),
                                      v_maxWm1);
            }
            __m256i vok = _mm256_andnot_si256(
                _mm256_or_si256(failm, failx), vvalid);
            __m256i vci = _mm256_add_epi32(
                _mm256_mullo_epi32(py, v_mfw8), px);
            const int bits = _mm256_movemask_ps(_mm256_castsi256_ps(vok));
            _mm256_store_si256((__m256i *)ci_buf, vci);
#ifdef AV1_PROFILE
            ep_nvalid += __builtin_popcount((unsigned)bits);
#endif
            if (!bits) continue;
#ifdef AV1_PROFILE
            if (bits == 0xFF && s302) mfp_s302_fast++;
            else mfp_s302_slow++;
#endif
            /* ---- all eight lanes valid (the
             * common case on inter-heavy content).  The per-cell
             * phase below runs the projection for the seven "to" slots
             * as 8-lane vectors (lane 7 = pad), one scalar tail per
             * cell.  Transposed, the slots are the loop and the cells
             * are the lanes: each multiply covers eight cells, and the
             * eight 32-byte records fall out of an 8x8 dword transpose.
             * Every lane keeps the per-cell path's operation sequence
             * (mullo, sign-split, (|p| + 8192) >> 14, sign restore,
             * clamp to +-16383), so the stored words are identical;
             * the per-cell path's saturating pack cannot alter a value
             * that is clamped to +-16383 right after.  Slot 7 is the
             * zero pad, exactly as below (v_n lane 7 = 0). */
            if (bits == 0xFF && s302) {
                /* (mv * mult) per cell; v_n[k] = clamp(refToDst[k], 31) */
                __m256i p0 = _mm256_mullo_epi32(vmv0, vmul);
                __m256i p1 = _mm256_mullo_epi32(vmv1, vmul);
                __m256i A[8] __attribute__((aligned(32)));
                for (int k = 0; k < 7; k++) {
                    int nk = refToDst[k];
                    nk = nk < -31 ? -31 : nk;
                    nk = nk > 31 ? 31 : nk;
                    __m256i v_nk = _mm256_set1_epi32(nk);
                    __m256i x = _mm256_packs_epi32(
                        mfp_slot_proj_avx2(p0, v_nk, v_8192, v_16383,
                                           v_m16383),
                        mfp_slot_proj_avx2(p1, v_nk, v_8192, v_16383,
                                           v_m16383));
                    /* per cell i: dword i = [row_k(i), col_k(i)]: in
                     * each 128 lane x = [rows | cols] as 16-bit words,
                     * so interleave x's low qword with its high one */
                    A[k] = _mm256_unpacklo_epi16(
                        x, _mm256_permute4x64_epi64(x, 0xF9));
                }
                A[7] = v_zero;
                __m256i t0 = _mm256_unpacklo_epi32(A[0], A[1]);
                __m256i t1 = _mm256_unpackhi_epi32(A[0], A[1]);
                __m256i t2 = _mm256_unpacklo_epi32(A[2], A[3]);
                __m256i t3 = _mm256_unpackhi_epi32(A[2], A[3]);
                __m256i t4 = _mm256_unpacklo_epi32(A[4], A[5]);
                __m256i t5 = _mm256_unpackhi_epi32(A[4], A[5]);
                __m256i t6 = _mm256_unpacklo_epi32(A[6], A[7]);
                __m256i t7 = _mm256_unpackhi_epi32(A[6], A[7]);
                __m256i s0 = _mm256_unpacklo_epi64(t0, t2);
                __m256i s1 = _mm256_unpackhi_epi64(t0, t2);
                __m256i s2 = _mm256_unpacklo_epi64(t1, t3);
                __m256i s3 = _mm256_unpackhi_epi64(t1, t3);
                __m256i s4 = _mm256_unpacklo_epi64(t4, t6);
                __m256i s5 = _mm256_unpackhi_epi64(t4, t6);
                __m256i s6 = _mm256_unpacklo_epi64(t5, t7);
                __m256i s7 = _mm256_unpackhi_epi64(t5, t7);
                __m256i T[8];
                T[0] = _mm256_permute2f128_si256(s0, s4, 0x20);
                T[1] = _mm256_permute2f128_si256(s1, s5, 0x20);
                T[2] = _mm256_permute2f128_si256(s2, s6, 0x20);
                T[3] = _mm256_permute2f128_si256(s3, s7, 0x20);
                T[4] = _mm256_permute2f128_si256(s0, s4, 0x31);
                T[5] = _mm256_permute2f128_si256(s1, s5, 0x31);
                T[6] = _mm256_permute2f128_si256(s2, s6, 0x31);
                T[7] = _mm256_permute2f128_si256(s3, s7, 0x31);
                for (int k = 0; k < 8; k++) {
                    const int ci = ci_buf[k];
                    bmap[ci] = 1;
                    _mm256_storeu_si256(
                        (__m256i *)(mfmv + (size_t)ci * MFMV_CELL_STRIDE),
                        T[k]);
                }
                continue;
            }
            /* ---- phase 2: stores, cmov-redirected, no branches ---- */
            for (int k = 0; k < 8; k++) {
                const int okk = (bits >> k) & 1;
                const int ci = ci_buf[k];
                bmap[okk ? ci : (int)cells] = 1;
                int16_t *const cell =
                    okk ? mfmv + (size_t)ci * MFMV_CELL_STRIDE : trash;
                const int16_t *const mv =
                    mvrow + (size_t)(2 * (x8 + k) + 1) * 2;
                const int mult = multT[rfrow[2 * (x8 + k) + 1] & 7];
                __m128i w[2];
                for (int comp = 0; comp < 2; comp++) {
                    __m256i p = _mm256_mullo_epi32(
                        _mm256_set1_epi32((int)mv[comp] * mult), v_n);
                    __m256i s = _mm256_srai_epi32(p, 31);
                    __m256i a = _mm256_sub_epi32(_mm256_xor_si256(p, s), s);
                    __m256i r = _mm256_srli_epi32(
                        _mm256_add_epi32(a, v_8192), 14);
                    __m256i res = _mm256_sub_epi32(
                        _mm256_xor_si256(r, s), s);
                    __m128i wq = _mm_packs_epi32(
                        _mm256_castsi256_si128(res),
                        _mm256_extracti128_si256(res, 1));
                    wq = _mm_min_epi16(wq, v_hi);
                    wq = _mm_max_epi16(wq, v_lo);
                    w[comp] = wq;
                }
                /* interleave per-slot [row, col] pairs: one 32 B store
                 * covers all 7 slots + the 2 dead pads (lane 7 = pad). */
                __m128i lo128 = _mm_unpacklo_epi16(w[0], w[1]);
                __m128i hi128 = _mm_unpackhi_epi16(w[0], w[1]);
                __m256i out = _mm256_inserti128_si256(
                    _mm256_castsi128_si256(lo128), hi128, 1);
                if (nt) _mm256_stream_si256((__m256i *)cell, out);
                else    _mm256_storeu_si256((__m256i *)cell, out);
            }
        }
        /* ---- x8 tail (w8 % 8): the scalar per-cell body ---- */
        for (; x8 < w8; x8++) {
            int srcRef = rfrow[2 * x8 + 1];
            if (srcRef <= AV1_INTRA_FRAME) continue;
            int refOffset = refOffsetTable[srcRef - AV1_LAST_FRAME];
            if (!(refOffset <= 31 && refOffset >= -31 && refOffset > 0))
                continue;
            const int16_t *const mv = mvrow + (2 * x8 + 1) * 2;
            int16_t projMv[2];
            get_mv_projection(mv, gnum, refOffset, projMv);
            int fail = 0;
            int py8 = mfmv_project(y8, projMv[0], dstSign, maxH8,
                                   AV1_MAX_OFFSET_H, &fail);
            int px8 = mfmv_project(x8, projMv[1], dstSign, maxW8,
                                   AV1_MAX_OFFSET_W, &fail);
            if (fail) continue;
            const size_t ci = (size_t)py8 * mfw8 + px8;
            int16_t *const cell = mfmv + ci * MFMV_CELL_STRIDE;
            bmap[ci] = 1;
#ifdef AV1_PROFILE
            ep_nvalid++;
#endif
            const int mult =
                av1_div_mult[refOffset > 31 ? 31 : refOffset];
            __m128i w[2];
            for (int comp = 0; comp < 2; comp++) {
                __m256i p = _mm256_mullo_epi32(
                    _mm256_set1_epi32((int)mv[comp] * mult), v_n);
                __m256i s = _mm256_srai_epi32(p, 31);
                __m256i a = _mm256_sub_epi32(_mm256_xor_si256(p, s), s);
                __m256i r = _mm256_srli_epi32(
                    _mm256_add_epi32(a, v_8192), 14);
                __m256i res = _mm256_sub_epi32(
                    _mm256_xor_si256(r, s), s);
                __m128i wq = _mm_packs_epi32(
                    _mm256_castsi256_si128(res),
                    _mm256_extracti128_si256(res, 1));
                wq = _mm_min_epi16(wq, v_hi);
                wq = _mm_max_epi16(wq, v_lo);
                w[comp] = wq;
            }
            __m128i lo128 = _mm_unpacklo_epi16(w[0], w[1]);
            __m128i hi128 = _mm_unpackhi_epi16(w[0], w[1]);
            __m256i out = _mm256_inserti128_si256(
                _mm256_castsi128_si256(lo128), hi128, 1);
            if (nt) _mm256_stream_si256((__m256i *)cell, out);
            else    _mm256_storeu_si256((__m256i *)cell, out);
        }
    }
#ifdef AV1_PROFILE
    if (xg) {
        long diffs = 0;
        for (size_t ci = xc0; ci < xc1; ci++) {
            if (bmap[ci] != xb[ci] ||
                (bmap[ci] &&
                 memcmp(&mfmv[ci * MFMV_CELL_STRIDE],
                        &xg[ci * MFMV_CELL_STRIDE], 32) != 0)) {
                if (diffs < 10)
                    fprintf(stderr, "XCK fc=%d srcIdx=%d sign=%d ci=%zu "
                            "bmapV=%d bmapS=%d V0..3=%d,%d,%d,%d "
                            "S0..3=%d,%d,%d,%d\n", d->frame_counter,
                            srcIdx, dstSign, ci, bmap[ci], xb[ci],
                            mfmv[ci * 16], mfmv[ci * 16 + 1],
                            mfmv[ci * 16 + 2], mfmv[ci * 16 + 3],
                            xg[ci * 16], xg[ci * 16 + 1],
                            xg[ci * 16 + 2], xg[ci * 16 + 3]);
                diffs++;
            }
        }
        fprintf(stderr,
                "XCKSUM fc=%d srcIdx=%d sign=%d diffs=%ld/%zu "
                "s302fast=%ld s302slow=%ld\n",
                d->frame_counter, srcIdx, dstSign, diffs, xcells,
                mfp_s302_fast, mfp_s302_slow);
        free(xg);
    }
#endif
    return 1;
}
#else
static int mfmv_avx2_ok(void) { return 0; }
#endif

/* the 8-wide AVX2 walk selector (BRAN_NO_MFMVWALK2=1 opts out) --
 * so the band replay picks the same kernel the record pass would have. */
static int mfmv_walk2_ok(void) {
    static int ep_walk2 = -1;
    if (ep_walk2 < 0) {
        const char *e = getenv("BRAN_NO_MFMVWALK2");
        ep_walk2 = (e && *e && strcmp(e, "0")) ? 0 : 1;
    }
    return ep_walk2;
}

/* the scalar per-cell walk over 8x8 rows
 * motion_field_projection (no-AVX2 boxes; BRAN_NO_MFMVAVX=1 and
 * BRAN_NO_MFMVWALK2=1 twins). Every value it touches is either a
 * recorded walk constant or a function of the source row y8, and
 * mfmv_project confines the destination row to y8's own 8-row group
 * (AV1_MAX_OFFSET_H == 0), so the rows of one band never read or
 * write another band's rows. ep_go is the AV1_PROFILE census flag
 * (0 in every other build). */
static void mfp_walk_scalar(av1dec_t *d, const av1_est_walk_t *w, int y0,
                            int y1, uint8_t *ep_bmap, int ep_go) {
    av1_frame_t *f = &d->fr;
    const int src = w->src, dstSign = w->dstSign, srcIdx = w->srcIdx;
    const int refToCur = w->refToCur;
    const int *refToDst = w->refToDst, *refOffsetTable = w->refOffsetTable;
    const int w8 = f->mi_cols >> 1;
    const int refToCurOK = 1;   /* recorded walks passed the call-skip */
    int stride = d->mi.mi_stride;
    (void)src;
    for (int y8 = y0; y8 < y1; y8++) {
        for (int x8 = 0; x8 < w8; x8++) {
            int row = 2 * y8 + 1;
            int col = 2 * x8 + 1;
            int srcRef = d->saved_ref_frames[srcIdx][(size_t)row * stride + col];
            if (srcRef > AV1_INTRA_FRAME) {
                int refOffset =
                    refOffsetTable[srcRef - AV1_LAST_FRAME];
                int posValid = refToCurOK && refOffset <= 31 &&
                               refOffset >= -31 && refOffset > 0;
                if (posValid) {
                    const int16_t *mv = &d->saved_mvs[srcIdx]
                                              [((size_t)row * stride + col) * 2];
                    int16_t projMv[2];
                    get_mv_projection(mv, refToCur * dstSign, refOffset,
                                      projMv);
                    /* local sticky-fail replaces the file-static
                     * av1_proj_valid global (the pristine twin only
                     * ever CLEARED it on failure, so fail = py8 || px8
                     * -- same values, no store->load chain). */
                    int fail = 0;
                    int py8 = mfmv_project(y8, projMv[0], dstSign,
                                           f->mi_rows >> 1, AV1_MAX_OFFSET_H,
                                           &fail);
                    int px8 = mfmv_project(x8, projMv[1], dstSign,
                                           f->mi_cols >> 1, AV1_MAX_OFFSET_W,
                                           &fail);
                    if (!fail) {
                        int16_t *cell = MFMV_CELL(d, py8, px8);
#ifdef AV1_PROFILE
                        if (ep_go) ep_nvalid++;
#endif
                        {
                            size_t ci = (size_t)py8 * d->mfmv_w8 + px8;
                            ep_bmap[ci] = 1;   /* idempotent plain store */
                        }
                        for (int dst = 0; dst < AV1_REFS_PER_FRAME; dst++) {
                            get_mv_projection(mv, refToDst[dst], refOffset,
                                              projMv);
                            /* the 7 slot pairs live contiguously in the
                             * cell (see the layout note above the
                             * projection); element index is 2*slot. */
                            int16_t *slot = cell + 2 * dst;
#ifdef AV1_BLOCK_STATS
                            {
                                extern int av1_trace_mvstack;
                                if (av1_trace_mvstack &&
                                    av1_mvs_in_range(d->frame_counter))
                                    fprintf(stderr, "MFMVW dst%d py%d px%d "
                                            "mv(%d,%d) src%d y8_%d x8_%d "
                                            "srcRef%d rtc%d roff%d rtd%d\n",
                                            dst, py8, px8, projMv[0], projMv[1],
                                            src, y8, x8, srcRef, refToCur,
                                            refOffset, refToDst[dst]);
                            }
#endif
                            slot[0] = projMv[0];
                            slot[1] = projMv[1];
                        }
                    }
                }
            }
        }
    }
}

/* projection process (spec 7.9.2). with plan == NULL the call
 * with a plan it only RECORDS the walk -- the per-call projection
 * constants are pure functions of the frame header and the slot
 * snapshots, so recording them once and replaying per band yields the
 * identical writes -- and returns what the walk would return. */
static int motion_field_projection(av1dec_t *d, int src, int dstSign,
                                   av1_est_plan_t *plan, int y0, int y1) {
    av1_frame_t *f = &d->fr;
    int srcIdx = f->ref_frame_idx[src - AV1_LAST_FRAME];
    int w8 = f->mi_cols >> 1;
    int h8 = f->mi_rows >> 1;
#ifdef AV1_PROFILE
    double ep_t0 = 0;
    int ep_go = 0;
    if (ep_meas()) { ep_t0 = ep_now_ms(); ep_nvalid = 0; ep_go = 1; }
#define EP_RET(v) do { \
        if (ep_go) fprintf(stderr, "ESTPROJ fc=%d src=%d sign=%+d " \
                           "wall=%.3f valid=%ld/%d\n", d->frame_counter, \
                           src, dstSign, ep_now_ms() - ep_t0, ep_nvalid, \
                           w8 * h8); \
        return (v); \
    } while (0)
#else
#define EP_RET(v) return (v)
    const int ep_go = 0;   /* census flag off outside AV1_PROFILE */
#endif
    if (d->ref_mi_rows[srcIdx] != f->mi_rows ||
        d->ref_mi_cols[srcIdx] != f->mi_cols ||
        d->ref_type[srcIdx] == AV1_INTRA_ONLY_FRAME ||
        d->ref_type[srcIdx] == AV1_KEY_FRAME)
        EP_RET(0);
    /* OrderHints[ref] for the current frame */
    int orderHints[AV1_REFS_PER_FRAME];
    for (int i = 0; i < AV1_REFS_PER_FRAME; i++)
        orderHints[i] = d->ref_order_hint[f->ref_frame_idx[i]];
    (void)h8; (void)y1;   /* consumed by the profile / telem blocks only */
    int stride = d->mi.mi_stride;
    (void)stride;         /* read by mfp_walk_scalar */
    /* Call-invariants, hoisted out of the 8x8-block loop (get_relative_dist
     * is a pure function of its args, and none of these args vary with the
     * block): refToCur depends only on src; refToDst[dst] only on dst.
     * Identical values, computed once -- same control flow, same writes. */
    int refToCur = get_relative_dist(d, orderHints[src - 1], f->order_hint);
    int refToCurOK = refToCur <= 31 && refToCur >= -31;
    int refToDst[AV1_REFS_PER_FRAME];
    for (int dst = 0; dst < AV1_REFS_PER_FRAME; dst++)
        refToDst[dst] = get_relative_dist(d, f->order_hint, orderHints[dst]);
    /* refOffset depends on the per-block srcRef through the pure
     * function get_relative_dist(orderHints[src-1],
     * saved_order_hints[srcIdx][srcRef-LAST]) -- the only varying input
     * is srcRef, which indexes the 7 possible reference slots. Hoisting
     * the 7 results out of the block loop yields identical values. */
    int refOffsetTable[AV1_REFS_PER_FRAME];
    for (int k = 0; k < AV1_REFS_PER_FRAME; k++)
        refOffsetTable[k] = get_relative_dist(
            d, orderHints[src - 1], d->saved_order_hints[srcIdx][k]);
#ifdef BRAN_TELEM
    /* LOG2: the projection walks the FULL 8x8 cell grid (h8*w8
     * cells) once per call -- charge it as one flat count here (the
     * 155k/frame oracle number is the sum of these over the calls a
     * frame actually runs). Plain add, single writer. */
    d->cen_mfmv += (uint32_t)h8 * (uint32_t)w8;
#endif
    /* per-est cell-written bytemap (base = MFMV_BMAP(d), set
     * up by av1_motion_field_estimation before any projection call).
     * Byte ci is set by the FIRST writer and stays set: later calls
     * overwrite the same cell (last-writer-wins, exactly the old
     * sequential semantics) and the sentinel post-pass only fills
     * cells no call ever wrote. */
    uint8_t *ep_bmap = MFMV_BMAP(d);
    /* hoisted loop-invariants (mfmv_avx2_ok/nt are cached probes,
     * but the per-cell call + branch is 130K/call at 4K). */
    /* the 8-wide walk twin ships OFF the default
     * path. With the sentinel bug fixed it is bit-exact on an idle
     * rig, but under concurrent CPU load (player tests running
     * alongside) the A/B hashes still diverge -- a timing-sensitive
     * interaction in the twin's NT-store/visibility pattern that
 * needs its own root-cause session. Closed by the
     * twin is the default path (BRAN_NO_MFMVWALK2=1 opts out) and NT
     * stores are retired (plain stores only; see mfmv_nt_ok). The
 * SCALAR walk below carries the proven semantics: bytemap
     * marking, sticky-fail locals, the refToCurOK call-skip,
     * 7-slot stores, 32B-aligned cells. */
    /* > the 8-wide walk twin is now the DEFAULT
     * path. Its one open defect class -- under-load A/B divergence
     * attributed to the NT-store/WC visibility pattern -- is closed
     * by retiring NT entirely (see mfmv_nt_ok); what remained of the
 * era under-load flakes matches the LAYOUT-LOTTERY race
 * documented in CHANGES- (pre-existing, timing-dependent,
     * build-layout sensitive, NOT this code path). Idle + loaded A/B
     * hash gates x N repeats are the standing proof. The scalar
     * walk stays for no-AVX2 boxes and BRAN_NO_MFMVWALK2=1 twins. */
    const int ep_walk2 = mfmv_walk2_ok();
    const int ep_avx2 = ep_walk2 ? mfmv_avx2_ok() : 0;
    const int ep_nt = ep_avx2 && mfmv_nt_ok();
    /* with refToCur out of range every cell fails posValid --
     * the old walk would scan h8*w8 cells and write NOTHING. Skip the
     * scan: same memory state, same return value, same census. */
    if (!refToCurOK)
        EP_RET(1);
    /* the walk constants -- recorded for the bands, or walked
     * right here over rows [y0, y1). */
    av1_est_walk_t w;
    w.src = src; w.srcIdx = srcIdx; w.dstSign = dstSign; w.refToCur = refToCur;
    memcpy(w.refToDst, refToDst, sizeof w.refToDst);
    memcpy(w.refOffsetTable, refOffsetTable, sizeof w.refOffsetTable);
    if (plan) {
        if (plan->nwalk < AV1_EST_MAX_WALKS)
            plan->w[plan->nwalk++] = w;
        EP_RET(1);
    }
    /* whole-walk AVX2 twin -- per-cell math inlined, rows and
     * constants hoisted (the old noinline cell writer + file-global
     * valid flag made the walk latency-bound at ~55 cycles/cell:
     * two store->load forwarding stalls plus call overhead on each
     * of the 129,600 cells a 4K call visits). The scalar walk
     * (mfp_walk_scalar) only runs on no-AVX2 boxes / BRAN_NO_MFMVAVX=1
     * A/B twins; identical cells, identical write order (equivalence
     * notes above the twin). */
    if (ep_avx2) {
        mfp_walk_avx2(d, srcIdx, dstSign, refToCur, refToDst,
                      refOffsetTable, ep_bmap, w8, y0, y1, ep_nt);
        EP_RET(1);
    }
    mfp_walk_scalar(d, &w, y0, y1, ep_bmap, ep_go);
    EP_RET(1);
}

/* motion field estimation (spec 7.9.1) -- invoked from the frame header
 * path when use_ref_frame_mvs is 1. */
/* pre-fault the mfmv storage for one instance at stream
 * open (the intro frames otherwise pay the 4.4MB alloc + page-fault
 * inside the first est). Same alloc rule as the estimation head
 * (over-allocation is fine: est keeps the bigger buffer). */
/* ---- mfmv buffer pool ---------------------------------
 * d->mfmv is a per-frame TRANSIENT (the 7.9 estimation fills it with
 * -32768 sentinels + projections, the frame's inter decode reads it
 * as mvstack candidates) but lived PER-INSTANCE: 28 foundry
 * instances x 4.2MB = 118MB retained at 4K (the [MEMSITE] census),
 * ~34MB at 1080p. Same reader-free contract as the grid/arena/lfpack
 * pools: FFN_READY (est + recon both long done) hands the buffer to
 * this bounded pool; the next est/pretouch rebinds one. est's bytemap
 * + sentinel post-pass re-initializes every cell (written or -32768),
 * so pooled stale bytes are never read (write-before-read holds
 * exactly as with the per-instance retention the analysis
 * proved). */
#define MFMV_POOL_MAX 8  /* 6 -> 8; the node-ring rotation (one instance per sample) can hold more live mfmv grids than 6 before reuse -- misses re-malloc the 12.8MB grid per frame */
static int16_t *g_mfmv_pool[MFMV_POOL_MAX];
static int g_mfmv_pool_cap[MFMV_POOL_MAX];   /* elems (mfmv_alloc) */
static int16_t *g_mfmv_pool_raw[MFMV_POOL_MAX]; /* malloc bases */
static int g_mfmv_pool_n;
static volatile int g_mfmv_pool_lock;
void av1_mfmv_pool_give(av1dec_t *d) {
    if (!d || !d->mfmv) return;
    int16_t *p = d->mfmv;
    int16_t *praw = d->mfmv_raw;
    int cap = d->mfmv_alloc;
    d->mfmv = NULL;
    d->mfmv_raw = NULL;
    d->mfmv_alloc = 0;
    while (__sync_lock_test_and_set(&g_mfmv_pool_lock, 1)) { }
    if (g_mfmv_pool_n < MFMV_POOL_MAX) {
        g_mfmv_pool[g_mfmv_pool_n] = p;
        g_mfmv_pool_raw[g_mfmv_pool_n] = praw;
        g_mfmv_pool_cap[g_mfmv_pool_n] = cap;
        g_mfmv_pool_n++;
    } else {
        __sync_lock_release(&g_mfmv_pool_lock);
        free(praw);
        return;
    }
    __sync_lock_release(&g_mfmv_pool_lock);
}
/* takes a buffer with cap >= want_elems (LIFO); returns 0 on miss */
static int mfmv_pool_take(size_t want, int16_t **out, int *cap_out,
                          int16_t **raw_out) {
    int hit = 0;
    while (__sync_lock_test_and_set(&g_mfmv_pool_lock, 1)) { }
    for (int i = g_mfmv_pool_n - 1; i >= 0; i--) {
        if ((size_t)g_mfmv_pool_cap[i] >= want) {
            *out = g_mfmv_pool[i];
            *raw_out = g_mfmv_pool_raw[i];
            *cap_out = g_mfmv_pool_cap[i];
            g_mfmv_pool[i] = g_mfmv_pool[--g_mfmv_pool_n];
            g_mfmv_pool_raw[i] = g_mfmv_pool_raw[g_mfmv_pool_n];
            g_mfmv_pool_cap[i] = g_mfmv_pool_cap[g_mfmv_pool_n];
            hit = 1;
            break;
        }
    }
    __sync_lock_release(&g_mfmv_pool_lock);
    return hit;
}
void av1_mfmv_pool_flush(void) {
    while (__sync_lock_test_and_set(&g_mfmv_pool_lock, 1)) { }
    for (int i = 0; i < g_mfmv_pool_n; i++) free(g_mfmv_pool_raw[i]);
    g_mfmv_pool_n = 0;
    __sync_lock_release(&g_mfmv_pool_lock);
}

/* mfmv allocation with 32 B alignment + tail region. Every
 * cell is 32 B (16 int16), so an aligned base makes each cell a legal
 * _mm256_stream_si256 target; the tail is [trash cell (16 int16)]
 * [bytemap: cells + 40 bytes] and every allocation site sizes it in.
 * Pool reuse for a smaller grid needs fewer bytemap bytes than the
 * entry carries (the pooled cap is whole-cells, so the trash cell
 * stays 32 B-aligned too). mfmv_alloc stays in int16 units (pool
 * cap semantics unchanged); d->mfmv_raw keeps the malloc base for
 * free(). */
static int16_t *mfmv_alloc_new(av1dec_t *d, size_t elems) {
    size_t bbytes = (elems / MFMV_CELL_STRIDE) + 40;
    size_t want = 32 + (elems + MFMV_CELL_STRIDE) * sizeof(int16_t) +
                  bbytes;
    int16_t *raw = (int16_t *)malloc(want);
    if (!raw) { d->mfmv_raw = NULL; d->mfmv_alloc = 0; return NULL; }
    int16_t *al = (int16_t *)(((uintptr_t)raw + 31) & ~(uintptr_t)31);
    d->mfmv_raw = raw;
    d->mfmv_alloc = (int)elems;
    return al;
}

/* sentinel post-pass (AVX2 twin) -- fill every cell no projection
 * wrote with the -32768 pattern, as one 32 B store per cell. Bytemap
 * test is one byte (8-at-a-time movmsk skip). */
__attribute__((target("avx2"), noinline))
static void mfmv_sentinel_pass_avx2(int16_t *base, const uint8_t *bmap,
                                     size_t cells, int nt) {
    const __m256i sent = _mm256_set1_epi16(-32768);
    size_t ci = 0;
    for (; ci + 8 <= cells; ci += 8) {
        /* the bytemap holds 0/1 -- movemask_epi8 samples the
         * SIGN bit of each byte, which is 0 for both values (the
 * draft shipped this bug: the mask read as "nothing
         * marked", the pass filled EVERY cell, and the projections
         * were erased under all AVX2 configs). Compare against zero
         * instead: cmpeq sets all-ones on ZERO bytes, so a set bit
         * = that cell needs the sentinel fill. */
        __m128i v = _mm_loadl_epi64((const __m128i *)(bmap + ci));
        unsigned m = (unsigned)_mm_movemask_epi8(
                         _mm_cmpeq_epi8(v, _mm_setzero_si128())) &
                     0xFFu;
        if (m == 0u) continue;
        for (int k = 0; k < 8; k++) {
            if (!(m & (1u << k))) continue;
            int16_t *cell = base + (size_t)(ci + k) * MFMV_CELL_STRIDE;
            if (nt) _mm256_stream_si256((__m256i *)cell, sent);
            else    _mm256_storeu_si256((__m256i *)cell, sent);
        }
    }
    for (; ci < cells; ci++) {
        if (bmap[ci]) continue;
        int16_t *cell = base + ci * MFMV_CELL_STRIDE;
        if (nt) _mm256_stream_si256((__m256i *)cell, sent);
        else    _mm256_storeu_si256((__m256i *)cell, sent);
    }
}

/* scalar twin (no-AVX2 boxes; BRAN_NO_MFMVAVX=1). The pads of
 * scalar-written cells keep the pooled/stale bytes instead of the old
 * pre-fill's -32768 -- pads are never read (readers index <= 13). */
static void mfmv_sentinel_pass(int16_t *base, const uint8_t *bmap,
                                size_t cells) {
    for (size_t ci = 0; ci < cells; ci++) {
        if (bmap[ci]) continue;
        int16_t *cell = base + ci * MFMV_CELL_STRIDE;
        for (int k = 0; k < MFMV_CELL_STRIDE; k++) cell[k] = (int16_t)-32768;
    }
}

void av1_mfmv_pretouch(av1dec_t *d, int mi_cols, int mi_rows) {
    if (!d) return;
    int w8 = mi_cols >> 1, h8 = mi_rows >> 1;
    if (w8 < 1) w8 = 1;
    if (h8 < 1) h8 = 1;
    w8 += 2;   /* padding margin: est never needs to realloc up */
    h8 += 2;
    size_t elems = (size_t)h8 * w8 * MFMV_CELL_STRIDE;
    if ((size_t)d->mfmv_alloc >= elems && d->mfmv) {
        memset(d->mfmv, 0, elems * sizeof(int16_t));  /* warm pages */
        return;
    }
    if (!d->mfmv) {
        /* rebind a fitting pooled buffer (cap travels with it) */
        int16_t *pb = NULL; int pcap = 0; int16_t *praw = NULL;
        if (mfmv_pool_take(elems, &pb, &pcap, &praw)) {
            d->mfmv = pb;
            d->mfmv_raw = praw;
            d->mfmv_alloc = pcap;
        }
    }
    if (d->mfmv && (size_t)d->mfmv_alloc >= elems) {
        memset(d->mfmv, 0, elems * sizeof(int16_t));
        return;
    }
    free(d->mfmv_raw);
    d->mfmv = mfmv_alloc_new(d, elems);
    if (d->mfmv) {
        memset(d->mfmv, 0, elems * sizeof(int16_t));
    }
}

int av1_est_begin(av1dec_t *d, av1_est_plan_t *plan) {
    av1_frame_t *f = &d->fr;
    plan->w8 = 0;
    plan->h8 = 0;
    plan->nwalk = 0;
    /* hunt tripwire: the est must read the COORDINATOR bank via
     * the borrow; g_scr-bound reads are the corruption carrier.
 * the env probe is static-cached
     * (per-frame libc getenv on the serial chain step -- same lock-
     * traffic/jitter rationale as the av1dec.c twin; first-use
     * semantics identical). */
    static int scr_trip_on = -1;
    if (scr_trip_on < 0) scr_trip_on = (getenv("SCR_TRIP") != NULL);
    if (scr_trip_on && d->saved_ref_frames[0] &&
        d->saved_ref_frames[0][0] == 0x55)
        fprintf(stderr, "SCRTRIP: est reads POISONED g_scr! d=%p\n",
                (void *)d);
    int w8 = f->mi_cols >> 1;
    int h8 = f->mi_rows >> 1;
    if (w8 < 1) w8 = 1;
    if (h8 < 1) h8 = 1;
    size_t need = (size_t)AV1_REFS_PER_FRAME * h8 * w8;
    /* padded storage: cells of 16 int16 (7 slot pairs + 2 dead pads,
     * see the layout note at the projection) */
    size_t elems = (size_t)h8 * w8 * MFMV_CELL_STRIDE;
    if ((size_t)d->mfmv_alloc < elems) {
        free(d->mfmv_raw);
        d->mfmv = NULL;
        d->mfmv_raw = NULL;
        d->mfmv_alloc = 0;
        int16_t *pb = NULL; int pcap = 0; int16_t *praw = NULL;
        if (mfmv_pool_take(elems, &pb, &pcap, &praw)) {
            d->mfmv = pb;
            d->mfmv_raw = praw;
            d->mfmv_alloc = pcap;
        }
        if (!d->mfmv) {
            d->mfmv = mfmv_alloc_new(d, elems);
        }
    }
    d->mfmv_w8 = w8;
    d->mfmv_h8 = h8;
    if (!d->mfmv) return 0;
    /* the 4.1 MB-at-4K -32768 pre-fill is GONE. The projections
     * mark written cells in the tail bitmap; mfmv_sentinel_pass (after
     * the last call) fills exactly the cells no projection wrote, so
     * every cell ends either projected or sentinel -- the same final
     * bytes the pre-fill produced (the old fill's values were 100%
     * overwritten on motion-dense frames: the probe measured
     * 129600/129600 valid cells per call). Pooled stale bytes are
     * still never read: write-before-read now holds per-cell via the
     * bytemap rather than via the full-array fill. */
    plan->w8 = w8;
    plan->h8 = h8;
    size_t cells = (size_t)w8 * h8;   /* the reader-visible grid */
    uint8_t *bmap = MFMV_BMAP(d);
    memset(bmap, 0, cells + 1);   /* + the trash byte at bmap[cells] */
#ifdef AV1_PROFILE
    double ep_s0 = 0;
    int ep_sgo = 0;
    if (ep_meas()) { ep_s0 = ep_now_ms(); ep_sgo = 1; }
#endif
#ifdef AV1_PROFILE
    if (ep_sgo)
        fprintf(stderr, "ESTBMAP fc=%d wall=%.3f cells=%zu\n",
                d->frame_counter, ep_now_ms() - ep_s0, cells);
#endif
    (void)need;

    /* OrderHints[ref] for the current frame */
    int orderHints[AV1_REFS_PER_FRAME];
    for (int i = 0; i < AV1_REFS_PER_FRAME; i++)
        orderHints[i] = d->ref_order_hint[f->ref_frame_idx[i]];

    int lastIdx = f->ref_frame_idx[0];
#ifdef AV1_BLOCK_STATS
    {
        extern int av1_trace_mvstack;
        if (av1_trace_mvstack && av1_mvs_in_range(d->frame_counter)) {
            fprintf(stderr, "MFE fc=%d oh=%d: slots:", d->frame_counter, f->order_hint);
            for (int i = 0; i < AV1_REFS_PER_FRAME; i++) {
                int si = f->ref_frame_idx[i];
                fprintf(stderr, " [%d]idx%d type%d oh%d mi%dx%d", i, si,
                        d->ref_type[si], d->ref_order_hint[si],
                        d->ref_mi_rows[si], d->ref_mi_cols[si]);
            }
            fprintf(stderr, "\n");
        }
    }
#endif
    int curGoldOrderHint = orderHints[AV1_GOLDEN_FRAME - AV1_LAST_FRAME];
    int lastAltOrderHint =
        d->saved_order_hints[lastIdx][AV1_ALTREF_FRAME - AV1_LAST_FRAME];
    int useLast = lastAltOrderHint != curGoldOrderHint;
    /*     * RECORDED into the plan (same return value: the refStamp logic
     * below reads exactly what the walk-based call reported). */
    if (useLast)
        motion_field_projection(d, AV1_LAST_FRAME, -1, plan, 0, 0);
    int refStamp = 3 - 2;   /* MFMV_STACK_SIZE = 3 */
    int useBwd = get_relative_dist(
        d, orderHints[AV1_BWDREF_FRAME - AV1_LAST_FRAME], f->order_hint) > 0;
    if (useBwd) {
        if (motion_field_projection(d, AV1_BWDREF_FRAME, 1, plan, 0, 0)) refStamp--;
    }
    int useAlt2 = get_relative_dist(
        d, orderHints[AV1_ALTREF2_FRAME - AV1_LAST_FRAME], f->order_hint) > 0;
    if (useAlt2) {
        if (motion_field_projection(d, AV1_ALTREF2_FRAME, 1, plan, 0, 0)) refStamp--;
    }
    int useAlt = get_relative_dist(
        d, orderHints[AV1_ALTREF_FRAME - AV1_LAST_FRAME], f->order_hint) > 0;
    if (useAlt && refStamp >= 0) {
        if (motion_field_projection(d, AV1_ALTREF_FRAME, 1, plan, 0, 0)) refStamp--;
    }
    if (refStamp >= 0)
        motion_field_projection(d, AV1_LAST2_FRAME, -1, plan, 0, 0);
    return 1;
}

void av1_est_band(av1dec_t *d, const av1_est_plan_t *plan, int y0, int y1) {
    if (!d->mfmv) return;
    if (y0 < 0) y0 = 0;
    if (y1 > plan->h8) y1 = plan->h8;
    if (y0 >= y1) return;
    uint8_t *bmap = MFMV_BMAP(d);
    const int avx2 = mfmv_walk2_ok() ? mfmv_avx2_ok() : 0;
    const int nt = avx2 && mfmv_nt_ok();
    /* every planned walk over this band's rows, in the recorded order:
     * the writes the full pass makes to rows [y0, y1), in the same
     * sequence (a source row only writes its own 8-row group) */
    for (int i = 0; i < plan->nwalk; i++) {
        const av1_est_walk_t *w = &plan->w[i];
        if (avx2)
            mfp_walk_avx2(d, w->srcIdx, w->dstSign, w->refToCur,
                          w->refToDst, w->refOffsetTable, bmap, plan->w8,
                          y0, y1, nt);
        else
            mfp_walk_scalar(d, w, y0, y1, bmap, 0);
    }
    /* fill the band's never-written cells (see the head note) --
     * after the band's projections so their writes land first */
    size_t c0 = (size_t)y0 * (size_t)plan->w8;
    size_t c1 = (size_t)y1 * (size_t)plan->w8;
    if (mfmv_avx2_ok())
        mfmv_sentinel_pass_avx2(d->mfmv + c0 * MFMV_CELL_STRIDE, bmap + c0,
                                c1 - c0, mfmv_avx2_ok() && mfmv_nt_ok());
    else
        mfmv_sentinel_pass(d->mfmv + c0 * MFMV_CELL_STRIDE, bmap + c0,
                           c1 - c0);
}

void av1_est_end(av1dec_t *d) {
    (void)d;
#if defined(__x86_64__) || defined(__i386__)
    /* the NT (WC) stores above are weakly ordered; the foundry
     * publishes this array to other lanes via a release/acquire state
     * transition, which does NOT fence WC stores. Drain them here,
 * once per est, before the caller's state store. ( retired NT
     * stores, so this is a no-op today; it stays so a WC revival has
     * its fence.) */
    if (mfmv_avx2_ok() && mfmv_nt_ok())
        __asm__ __volatile__("sfence" ::: "memory");
#endif
}

void av1_motion_field_estimation(av1dec_t *d) {
    av1_est_plan_t plan;
    av1_est_begin(d, &plan);
    av1_est_band(d, &plan, 0, plan.h8);
    av1_est_end(d);
}

/* temporal sample process (spec 7.10.2.6) */
static void add_tpl_ref_mv(av1_tile_t *t, int deltaRow, int deltaCol,
                           int isCompound) {
    av1dec_t *d = t->d;
    av1_mi_grid_t *g = &d->mi;
#ifdef BRAN_TELEM
    t->cen_mv++;   /* LOG2: mvstack call census (plain add) */
#endif
    int mvRow = (t->MiRow + deltaRow) | 1;
    int mvCol = (t->MiCol + deltaCol) | 1;
    if (!is_inside(t, mvRow, mvCol)) return;
    int x8 = mvCol >> 1;
    int y8 = mvRow >> 1;
    /* Spec 7.10.2.6: the (0,0) sample sets ZeroMvContext=1 BEFORE the
     * empty-slot early return (kept as spec text; the "valid slot only"
     * variant was tested and decoded worse). */
    if (deltaRow == 0 && deltaCol == 0) ZeroMvContext = 1;
    if (!isCompound) {
        if (y8 >= d->mfmv_h8 || x8 >= d->mfmv_w8 || !d->mfmv) return;
        /* slot pair: element index = 2 * slot index (see layout note) */
        const int16_t *slot = MFMV_SLOT(d, y8, x8, t->RefFrame[0]);
        av1_mv_t candMv;
        candMv.row = slot[0];
        candMv.col = slot[1];
        if (candMv.row == (int16_t)-32768) return;
#ifdef AV1_BLOCK_STATS
        {
            extern int av1_trace_mvstack;
            if (av1_trace_mvstack &&
                av1_mvs_in_range(t->d->frame_counter))
                fprintf(stderr, "TPLADD f%d.%d r%d c%d ref%d y8_%d x8_%d mv(%d,%d) d%d,%d\n",
                        t->d->frame_counter, t->d->obu_seq, t->MiRow, t->MiCol,
                        t->RefFrame[0], y8, x8, candMv.row, candMv.col,
                        deltaRow, deltaCol);
        }
#endif
        lower_mv_precision(t, &candMv);
        if (deltaRow == 0 && deltaCol == 0) {
            if (abs(candMv.row - t->GlobalMvs[0].row) >= 16 ||
                abs(candMv.col - t->GlobalMvs[0].col) >= 16)
                ZeroMvContext = 1;
            else
                ZeroMvContext = 0;
        }
        int idx;
        uint64_t key = mv_key2(candMv.row, candMv.col);
        for (idx = 0; idx < NumMvFound; idx++) {
            if (stack_key[idx] == key)
                break;
        }
        if (idx < NumMvFound) {
            weight_stack[idx] += 2;
            dbg_add("tpl", t->MiRow, t->MiCol, candMv.row, candMv.col,
                    2, 1);
        } else if (NumMvFound < MAX_REF_MV_STACK_SIZE) {
            stack_mv[NumMvFound][0] = candMv;
            weight_stack[NumMvFound] = 2;
            stack_key[NumMvFound] = key;
            NumMvFound++;
            dbg_add("tpl", t->MiRow, t->MiCol, candMv.row, candMv.col,
                    2, 0);
        }
    } else {
        if (y8 >= d->mfmv_h8 || x8 >= d->mfmv_w8 || !d->mfmv) return;
        const int16_t *slot0 = MFMV_SLOT(d, y8, x8, t->RefFrame[0]);
        const int16_t *slot1 = MFMV_SLOT(d, y8, x8, t->RefFrame[1]);
        av1_mv_t candMv0, candMv1;
        candMv0.row = slot0[0]; candMv0.col = slot0[1];
        candMv1.row = slot1[0]; candMv1.col = slot1[1];
        if (candMv0.row == (int16_t)-32768) return;
        if (candMv1.row == (int16_t)-32768) return;
#ifdef AV1_BLOCK_STATS
        {
            extern int av1_trace_mvstack;
            if (av1_trace_mvstack &&
                av1_mvs_in_range(t->d->frame_counter))
                fprintf(stderr, "TPLADDC f%d.%d r%d c%d ref%d,%d y8_%d x8_%d "
                        "mv0(%d,%d) mv1(%d,%d) d%d,%d\n",
                        t->d->frame_counter, t->d->obu_seq,
                        t->MiRow, t->MiCol, t->RefFrame[0], t->RefFrame[1],
                        y8, x8, candMv0.row, candMv0.col,
                        candMv1.row, candMv1.col, deltaRow, deltaCol);
        }
#endif
        lower_mv_precision(t, &candMv0);
        lower_mv_precision(t, &candMv1);
        if (deltaRow == 0 && deltaCol == 0) {
            if (abs(candMv0.row - t->GlobalMvs[0].row) >= 16 ||
                abs(candMv0.col - t->GlobalMvs[0].col) >= 16 ||
                abs(candMv1.row - t->GlobalMvs[1].row) >= 16 ||
                abs(candMv1.col - t->GlobalMvs[1].col) >= 16)
                ZeroMvContext = 1;
            else
                ZeroMvContext = 0;
        }
        int idx;
        uint64_t key = mv_key4(candMv0.row, candMv0.col,
                               candMv1.row, candMv1.col);
        for (idx = 0; idx < NumMvFound; idx++) {
            if (stack_key[idx] == key)
                break;
        }
        if (idx < NumMvFound) {
            weight_stack[idx] += 2;
            if (av1_dbg_stack_on)
                fprintf(stderr, "  ADDT y8_%d x8_%d mv=(%d,%d)(%d,%d) w+2"
                        " MERGE->%d\n", y8, x8, candMv0.row, candMv0.col,
                        candMv1.row, candMv1.col, idx);
        } else if (NumMvFound < MAX_REF_MV_STACK_SIZE) {
            stack_mv[NumMvFound][0] = candMv0;
            stack_mv[NumMvFound][1] = candMv1;
            weight_stack[NumMvFound] = 2;
            stack_key[NumMvFound] = key;
            NumMvFound++;
            if (av1_dbg_stack_on)
                fprintf(stderr, "  ADDT y8_%d x8_%d mv=(%d,%d)(%d,%d) w=2"
                        " NEW%d\n", y8, x8, candMv0.row, candMv0.col,
                        candMv1.row, candMv1.col, NumMvFound - 1);
        }
    }
}

/* temporal scan process (spec 7.10.2.5) */
static void temporal_scan(av1_tile_t *t, int isCompound) {
    int bw4 = av1_num_4x4_wide[t->MiSize];
    int bh4 = av1_num_4x4_high[t->MiSize];
    int stepW4 = (bw4 >= 16) ? 4 : 2;
    int stepH4 = (bh4 >= 16) ? 4 : 2;
    int limR = bh4 < 16 ? bh4 : 16;
    int limC = bw4 < 16 ? bw4 : 16;
    for (int deltaRow = 0; deltaRow < limR; deltaRow += stepH4)
        for (int deltaCol = 0; deltaCol < limC; deltaCol += stepW4)
            add_tpl_ref_mv(t, deltaRow, deltaCol, isCompound);
    int allowExtension =
        (bh4 >= av1_num_4x4_high[AV1_BLOCK_8X8]) &&
        (bh4 < av1_num_4x4_high[AV1_BLOCK_64X64]) &&
        (bw4 >= av1_num_4x4_wide[AV1_BLOCK_8X8]) &&
        (bw4 < av1_num_4x4_wide[AV1_BLOCK_64X64]);
    if (allowExtension) {
        /* positions are {bh4,-2},{bh4,bw4},{bh4-2,bw4} relative to block */
        int tplSamplePos[3][2];
        tplSamplePos[0][0] = bh4; tplSamplePos[0][1] = -2;
        tplSamplePos[1][0] = bh4; tplSamplePos[1][1] = bw4;
        tplSamplePos[2][0] = bh4 - 2; tplSamplePos[2][1] = bw4;
        for (int i = 0; i < 3; i++) {
            int deltaRow = tplSamplePos[i][0];
            int deltaCol = tplSamplePos[i][1];
            int row = (t->MiRow & 15) + deltaRow;
            int col = (t->MiCol & 15) + deltaCol;
            if (row >= 0 && row < 16 && col >= 0 && col < 16)
                add_tpl_ref_mv(t, deltaRow, deltaCol, isCompound);
        }
    }
}

static int ref_frame_sign_bias(av1dec_t *d, int refFrame) {
    if (!d->seq.enable_order_hint) return 0;
    /* computed in the frame header: RefFrameSignBias[ref] */
    extern int av1_get_sign_bias(av1dec_t *d, int refFrame);
    return av1_get_sign_bias(d, refFrame);
}

static void add_extra_mv_candidate(av1_tile_t *t, int mvRow, int mvCol,
                                   int isCompound) {
    av1dec_t *d = t->d;
    av1_mi_grid_t *g = &d->mi;
    size_t idx = mi_idx(t, mvRow, mvCol);
    if (isCompound) {
        for (int candList = 0; candList < 2; candList++) {
            int candRef = g->refframes[idx * 2 + candList];
            if (candRef > AV1_INTRA_FRAME) {
                for (int list = 0; list < 2; list++) {
                    av1_mv_t candMv;
                    candMv.row = g->mvs[idx * 4 + candList * 2];
                    candMv.col = g->mvs[idx * 4 + candList * 2 + 1];
                    if (candRef == t->RefFrame[list] &&
                        RefIdCount[list] < 2) {
                        RefIdMvs[list][RefIdCount[list]++] = candMv;
                    } else if (RefDiffCount[list] < 2) {
                        if (ref_frame_sign_bias(d, candRef) !=
                            ref_frame_sign_bias(d, t->RefFrame[list])) {
                            candMv.row = (int16_t)-candMv.row;
                            candMv.col = (int16_t)-candMv.col;
                        }
                        RefDiffMvs[list][RefDiffCount[list]++] = candMv;
                    }
                }
            }
        }
    } else {
        for (int candList = 0; candList < 2; candList++) {
            int candRef = g->refframes[idx * 2 + candList];
            if (candRef > AV1_INTRA_FRAME) {
                av1_mv_t candMv;
                candMv.row = g->mvs[idx * 4 + candList * 2];
                candMv.col = g->mvs[idx * 4 + candList * 2 + 1];
                if (ref_frame_sign_bias(d, candRef) !=
                    ref_frame_sign_bias(d, t->RefFrame[0])) {
                    candMv.row = (int16_t)-candMv.row;
                    candMv.col = (int16_t)-candMv.col;
                }
                int i;
                for (i = 0; i < NumMvFound; i++) {
                    if (stack_mv[i][0].row == candMv.row &&
                        stack_mv[i][0].col == candMv.col)
                        break;
                }
                if (i == NumMvFound && NumMvFound < MAX_REF_MV_STACK_SIZE) {
                    stack_mv[i][0] = candMv;
                    weight_stack[i] = 2;
                    NumMvFound++;
                    dbg_add("extra", mvRow, mvCol, candMv.row, candMv.col,
                            2, 0);
                }
            }
        }
    }
}

/* extra search process (spec 7.10.2.12) */
static void extra_search(av1_tile_t *t, int isCompound) {
    av1dec_t *d = t->d;
    av1_mi_grid_t *g = &d->mi;
    for (int list = 0; list < 2; list++) {
        RefIdCount[list] = 0;
        RefDiffCount[list] = 0;
    }
    int w4 = 16 < av1_num_4x4_wide[t->MiSize] ? 16
             : av1_num_4x4_wide[t->MiSize];
    int h4 = 16 < av1_num_4x4_high[t->MiSize] ? 16
             : av1_num_4x4_high[t->MiSize];
    if (w4 > d->mi.mi_cols - t->MiCol) w4 = d->mi.mi_cols - t->MiCol;
    if (h4 > d->mi.mi_rows - t->MiRow) h4 = d->mi.mi_rows - t->MiRow;
    int num4x4 = w4 < h4 ? w4 : h4;
    for (int pass = 0; pass < 2; pass++) {
        int idx = 0;
        while (idx < num4x4 && NumMvFound < 2) {
            int mvRow, mvCol;
            if (pass == 0) {
                mvRow = t->MiRow - 1;
                mvCol = t->MiCol + idx;
            } else {
                mvRow = t->MiRow + idx;
                mvCol = t->MiCol - 1;
            }
            if (!is_inside(t, mvRow, mvCol)) break;
            add_extra_mv_candidate(t, mvRow, mvCol, isCompound);
            if (pass == 0)
                idx += av1_num_4x4_wide[g->misizes[mi_idx(t, mvRow, mvCol)]];
            else
                idx += av1_num_4x4_high[g->misizes[mi_idx(t, mvRow, mvCol)]];
        }
    }
    if (isCompound) {
        av1_mv_t combinedMvs[2][2];
        for (int list = 0; list < 2; list++) {
            int compCount = 0;
            for (int idx = 0; idx < RefIdCount[list]; idx++) {
                combinedMvs[compCount][list] = RefIdMvs[list][idx];
                compCount++;
            }
            for (int idx = 0; idx < RefDiffCount[list] && compCount < 2; idx++) {
                combinedMvs[compCount][list] = RefDiffMvs[list][idx];
                compCount++;
            }
            while (compCount < 2) {
                combinedMvs[compCount][list] = t->GlobalMvs[list];
                compCount++;
            }
        }
        if (av1_dbg_stack_on)
            fprintf(stderr, "  ADDEX combined0=(%d,%d)(%d,%d)"
                    " combined1=(%d,%d)(%d,%d) nfound=%d\n",
                    combinedMvs[0][0].row, combinedMvs[0][0].col,
                    combinedMvs[0][1].row, combinedMvs[0][1].col,
                    combinedMvs[1][0].row, combinedMvs[1][0].col,
                    combinedMvs[1][1].row, combinedMvs[1][1].col,
                    NumMvFound);
        if (NumMvFound == 1) {
            if (combinedMvs[0][0].row == stack_mv[0][0].row &&
                combinedMvs[0][0].col == stack_mv[0][0].col &&
                combinedMvs[0][1].row == stack_mv[0][1].row &&
                combinedMvs[0][1].col == stack_mv[0][1].col) {
                stack_mv[NumMvFound][0] = combinedMvs[1][0];
                stack_mv[NumMvFound][1] = combinedMvs[1][1];
            } else {
                stack_mv[NumMvFound][0] = combinedMvs[0][0];
                stack_mv[NumMvFound][1] = combinedMvs[0][1];
            }
            weight_stack[NumMvFound] = 2;
            NumMvFound++;
        } else {
            for (int idx = 0; idx < 2; idx++) {
                stack_mv[NumMvFound][0] = combinedMvs[idx][0];
                stack_mv[NumMvFound][1] = combinedMvs[idx][1];
                weight_stack[NumMvFound] = 2;
                NumMvFound++;
            }
        }
    } else {
        for (int idx = NumMvFound; idx < 2; idx++)
            stack_mv[idx][0] = t->GlobalMvs[0];
    }
}

/* find_mv_stack (spec 7.10.2) */
void av1_find_mv_stack(av1_tile_t *t, int isCompound) {
    av1dec_t *d = t->d;
    int bw4 = av1_num_4x4_wide[t->MiSize];
    int bh4 = av1_num_4x4_high[t->MiSize];
#if defined(__GNUC__) && (defined(__x86_64__) || defined(__i386__))
    /* prefetch the distant-scan grid lines. The (-3)/(-5) row
     * walks read misizes/isinters/refframes at rows MiRow-3+(MiRow&1)
     * and MiRow-5+(MiRow&1) (parity-adjusted, exactly as scan_row
     * computes them) over cols MiCol-1..MiCol+16 -- cold lines vs the
     * just-written (-1) neighborhood (census: distant walks ~0.4ms/
     * frame on LOVELYCAVITY). One prefetch per (array,row) at the
     * span start covers the first 64B of the span. Semantically
     * neutral: no load is removed or added. */
    {
        av1_mi_grid_t *g_ = &d->mi;
        int par_ = t->MiRow & 1;
        int c0_ = t->MiCol - 1;
        int rows_[2];
        rows_[0] = t->MiRow - 3 + par_;
        rows_[1] = t->MiRow - 5 + par_;
        for (int k = 0; k < 2; k++) {
            int rr = rows_[k];
            if (rr < t->MiRowStart) continue;
            size_t base = (size_t)rr * g_->mi_stride + c0_;
            __builtin_prefetch(&g_->misizes[base], 0, 1);
            __builtin_prefetch(&g_->isinters[base], 0, 1);
            __builtin_prefetch(&g_->refframes[base * 2], 0, 1);
        }
        /* temporal mfmv cells: the (0,0)-anchored sample grid reads up
         * to 16 cells (32B each) below/right of the block; the first is
         * consumed right after the (-1) scans -> ~200 cycles of
         * distance. Same sample grid temporal_scan walks (before its
         * parity |1). */
        if (d->fr.use_ref_frame_mvs && d->mfmv) {
            int stepW4_ = (bw4 >= 16) ? 4 : 2, stepH4_ = (bh4 >= 16) ? 4 : 2;
            int limR_ = bh4 < 16 ? bh4 : 16, limC_ = bw4 < 16 ? bw4 : 16;
            for (int dr = 0; dr < limR_; dr += stepH4_)
                for (int dc = 0; dc < limC_; dc += stepW4_) {
                    int mvRow_ = (t->MiRow + dr) | 1, mvCol_ = (t->MiCol + dc) | 1;
                    if (mvRow_ >= t->MiRowEnd || mvCol_ >= t->MiColEnd) continue;
                    int y8_ = mvRow_ >> 1, x8_ = mvCol_ >> 1;
                    if (y8_ >= d->mfmv_h8 || x8_ >= d->mfmv_w8) continue;
                    __builtin_prefetch(MFMV_CELL(d, y8_, x8_), 0, 1);
                }
        }
    }
#endif
#ifdef AV1_BLOCK_STATS
    int dbg_stack = getenv("AV1_DBG_STACK") &&
                    d->fr.order_hint == atoi(getenv("AV1_DBG_STACK")) &&
                    ((getenv("AV1_DBG_STACK_AT") &&
                      t->MiRow == atoi(strtok(getenv("AV1_DBG_STACK_AT"), ",")) &&
                      t->MiCol == atoi(strtok(NULL, ","))) ||
                     (!getenv("AV1_DBG_STACK_AT") &&
                      t->MiRow == 0 && t->MiCol == 20));
    av1_dbg_stack_on = dbg_stack;
    av1_dbg_stack_fo = d->fr.order_hint;
    int dbg_num0 = 0;
    int dbg_num1 = 0;
    int dbg_num2 = 0;
    int dbg_num3 = 0;
    int dbg_num4 = 0;
    int dbg_num5 = 0;
#endif
    NumMvFound = 0;
    NewMvCount = 0;
    /* GlobalMvs depends only on (gm_type[ref], gm_params, block
     * pos/size). On frames with NO global motion at all (gm_type[ref]
     * == 0 for every ref slot -- the common case) every call returns
     * (0,0) after lower_mv_precision: setup_global_mv's first arm
     * writes zeros, and lower_mv_precision(0) is 0 by identity. A
     * per-frame flag (computed once at frame start, see av1dec.c)
     * collapses the two calls to two constant stores on those frames
     * -- value-identical, just without the per-block call chain. */
    if (__builtin_expect(!d->fr.no_global_motion, 0)) {
        setup_global_mv(t, 0, &t->GlobalMvs[0]);
        if (isCompound) setup_global_mv(t, 1, &t->GlobalMvs[1]);
    } else {
        t->GlobalMvs[0].row = 0;
        t->GlobalMvs[0].col = 0;
        t->GlobalMvs[1].row = 0;
        t->GlobalMvs[1].col = 0;
    }
    FoundMatch = 0;
    AV1_PROF_ENTER(AV1_PROF_MVSCAN1);
    scan_row(t, -1, isCompound);
    int foundAboveMatch = FoundMatch;
    FoundMatch = 0;
    scan_col(t, -1, isCompound);
    int foundLeftMatch = FoundMatch;
    FoundMatch = 0;
    if ((bw4 > bh4 ? bw4 : bh4) <= 16)
        scan_point(t, -1, bw4, isCompound);
    AV1_PROF_LEAVE();
    if (FoundMatch) foundAboveMatch = 1;
    int CloseMatches = foundAboveMatch + foundLeftMatch;
    int numNearest = NumMvFound;
    int numNew = NewMvCount;
    if (numNearest > 0)
        for (int idx = 0; idx < numNearest; idx++)
            weight_stack[idx] += REF_CAT_LEVEL;
    ZeroMvContext = 0;
    /* temporal scan process (spec 7.10.2 step 17) */
    AV1_PROF_ENTER(AV1_PROF_MVMID);
    if (d->fr.use_ref_frame_mvs && d->mfmv) {
        AV1_PROF_ENTER(AV1_PROF_MVSORT);   /* census slot reuse: temporal */
        temporal_scan(t, isCompound);
        AV1_PROF_LEAVE();
    }
    scan_point(t, -1, -1, isCompound);
    if (FoundMatch) foundAboveMatch = 1;
    FoundMatch = 0;
    scan_row(t, -3, isCompound);
    if (FoundMatch) foundAboveMatch = 1;
    FoundMatch = 0;
    scan_col(t, -3, isCompound);
    if (FoundMatch) foundLeftMatch = 1;
    FoundMatch = 0;
    if (bh4 > 1) {
        scan_row(t, -5, isCompound);
        if (FoundMatch) foundAboveMatch = 1;
        FoundMatch = 0;
    }
    if (bw4 > 1) {
        scan_col(t, -5, isCompound);
        if (FoundMatch) foundLeftMatch = 1;
        FoundMatch = 0;
    }
    AV1_PROF_LEAVE();
    int TotalMatches = foundAboveMatch + foundLeftMatch;
    AV1_PROF_ENTER(AV1_PROF_MVSORT);
    sort_stack(0, numNearest, isCompound);
    sort_stack(numNearest, NumMvFound, isCompound);
    if (NumMvFound < 2) extra_search(t, isCompound);
    AV1_PROF_LEAVE();

    /* context and clamping (7.10.2.14) */
    AV1_PROF_ENTER(AV1_PROF_MVCLAMP);
    for (int idx = 0; idx < NumMvFound && idx < 3; idx++) {
        int z = 0;
        if (idx + 1 < NumMvFound) {
            int w0 = weight_stack[idx];
            int w1 = weight_stack[idx + 1];
            if (w0 >= REF_CAT_LEVEL) {
                if (w1 < REF_CAT_LEVEL) z = 1;
            } else {
                z = 2;
            }
        }
        t->drl_ctx_stack[idx] = z;
    }
    {
        int bw = 4 * av1_num_4x4_wide[t->MiSize];
        int bh = 4 * av1_num_4x4_high[t->MiSize];
        int numLists = isCompound ? 2 : 1;
        for (int list = 0; list < numLists; list++) {
            for (int idx = 0; idx < NumMvFound; idx++) {
                av1_mv_t refMv = stack_mv[idx][list];
                refMv.row = (int16_t)clamp_mv_row(t, refMv.row,
                                                  AV1_MV_BORDER + bh * 8);
                refMv.col = (int16_t)clamp_mv_col(t, refMv.col,
                                                  AV1_MV_BORDER + bw * 8);
                stack_mv[idx][list] = refMv;
            }
        }
    }
    AV1_PROF_LEAVE();
    int TotalMatchesC = foundAboveMatch + foundLeftMatch;
#ifdef AV1_BLOCK_STATS
    if (dbg_stack) {
        fprintf(stderr, "OURSTACK fo=%d mi(%d,%d) ic=%d NumMvFound=%d\n",
                d->fr.order_hint, t->MiRow, t->MiCol, isCompound, NumMvFound);
        for (int _i = 0; _i < NumMvFound && _i < 8; _i++)
            fprintf(stderr, "  OURST[%d] mv0=(%d,%d) mv1=(%d,%d) w=%d\n",
                    _i, stack_mv[_i][0].row, stack_mv[_i][0].col,
                    stack_mv[_i][1].row, stack_mv[_i][1].col,
                    weight_stack[_i]);
        (void)dbg_num0; (void)dbg_num1; (void)dbg_num2; (void)dbg_num3;
        (void)dbg_num4; (void)dbg_num5;
    }
#endif
    if (CloseMatches == 0) {
        t->new_mv_ctx = TotalMatchesC < 1 ? TotalMatchesC : 1;
        t->ref_mv_ctx = TotalMatchesC;
    } else if (CloseMatches == 1) {
        t->new_mv_ctx = 3 - (numNew < 1 ? numNew : 1);
        t->ref_mv_ctx = 2 + TotalMatchesC;
    } else {
        t->new_mv_ctx = 5 - (numNew < 1 ? numNew : 1);
        t->ref_mv_ctx = 5;
    }
    t->zero_mv_ctx = ZeroMvContext;
#ifdef AV1_BLOCK_STATS
    /* self-contained targeted ctx dump (no av1_dbg_stack_on interplay) */
    {
        static int cdbg_init = 0;
        static int cdbg_fo = -1, cdbg_r = -1, cdbg_c = -1;
        if (!cdbg_init) {
            cdbg_init = 1;
            const char *e1 = getenv("AV1_DBG_CTX_FO");
            const char *e2 = getenv("AV1_DBG_CTX_AT");
            if (e1) cdbg_fo = atoi(e1);
            if (e2) sscanf(e2, "%d,%d", &cdbg_r, &cdbg_c);
        }
        if (d->fr.order_hint == cdbg_fo && t->MiRow == cdbg_r &&
            t->MiCol == cdbg_c) {
            fprintf(stderr, "OURCTX fo=%d mi(%d,%d) ic=%d cl=%d tm=%d "
                    "nnew=%d rctx=%d nctx=%d ctxrow=%d NumMvFound=%d\n",
                    d->fr.order_hint, t->MiRow, t->MiCol, isCompound,
                    CloseMatches, TotalMatchesC, numNew, t->ref_mv_ctx,
                    t->new_mv_ctx, t->ref_mv_ctx >> 1, NumMvFound);
            for (int _i = 0; _i < NumMvFound && _i < 8; _i++)
                fprintf(stderr, "  OURCST[%d] mv0=(%d,%d) mv1=(%d,%d) w=%d\n",
                        _i, stack_mv[_i][0].row, stack_mv[_i][0].col,
                        stack_mv[_i][1].row, stack_mv[_i][1].col,
                        weight_stack[_i]);
        }
    }
#endif
    /* debug gate (default off): force ZeroMvContext from a given packet
     * onward to bisect the mode-context divergence.
 * FIX: the old guard was `if (zctx_force < 0)` with the unset
     * case storing -2 -- STILL < 0, so the cache never latched on the
     * default (unset) path and av1_find_mv_stack called getenv TWICE
     * per block for the whole file (env census: 20.25M calls each on
     * LOVELYCAVITY; msvcrt getenv also takes the environ lock, so 4
     * foundry lanes were serializing on a debug knob). Latch with a
     * done-flag; value semantics unchanged. */
    {
        static _Thread_local int zctx_done = 0;
        static _Thread_local int zctx_force = -1, zctx_from = -1;
        if (!zctx_done) {
            const char *v = getenv("AV1_ZCTX_FORCE");
            const char *vf = getenv("AV1_ZCTX_FROM");
            zctx_force = v ? atoi(v) : -2;
            zctx_from = vf ? atoi(vf) : (1 << 30);
            zctx_done = 1;
        }
        if (zctx_force >= 0 && d->frame_counter >= zctx_from)
            t->zero_mv_ctx = zctx_force;
    }

    t->NumMvFound = NumMvFound;
#ifdef AV1_BLOCK_STATS
    {
        extern int av1_trace_mvstack;
        if (av1_trace_mvstack)
            fprintf(stderr, "MVS f%d.%d r%d c%d n%d [(%d,%d)(%d,%d)(%d,%d)(%d,%d)] "
                    "zctx%d nctx%d rctx%d w[%d %d %d] drl[%d %d %d]\n",
                    t->d->frame_counter, t->d->obu_seq, t->MiRow, t->MiCol,
                    NumMvFound,
                    stack_mv[0][0].row, stack_mv[0][0].col,
                    stack_mv[1][0].row, stack_mv[1][0].col,
                    stack_mv[2][0].row, stack_mv[2][0].col,
                    stack_mv[3][0].row, stack_mv[3][0].col,
                    ZeroMvContext, t->new_mv_ctx, t->ref_mv_ctx,
                    weight_stack[0], weight_stack[1], weight_stack[2],
                    t->drl_ctx_stack[0], t->drl_ctx_stack[1],
                    t->drl_ctx_stack[2]);
    }
#endif
    /* Spec 7.10.2: RefStackMv is ONE persistent array. The extra search
     * (7.10.2.12, single prediction) fills entries [NumMvFound, 2) with
     * GlobalMvs WITHOUT incrementing NumMvFound, and NEARMV reads
     * RefStackMv[1] even when NumMvFound == 1. Copy the whole stack so
     * that fill survives (copying only idx < NumMvFound dropped it and
     * NEARMV blocks then read a stale MV from a previous block). */
    for (int idx = 0; idx < 8; idx++) {
        t->RefStackMv[idx][0] = stack_mv[idx][0];
        t->RefStackMv[idx][1] = stack_mv[idx][1];
    }
}

/* assign_mv (spec 5.11.26) */
/* get_mode / compMode (spec 5.11.30). Internal YMode numbering:
 * single 0=NEWMV 1=NEARESTMV 2=NEARMV 3=GLOBALMV;
 * compound 8=NEAREST_NEARESTMV 9=NEAR_NEARMV 10=NEAREST_NEWMV
 * 11=NEW_NEARESTMV 12=NEAR_NEWMV 13=NEW_NEARMV 14=GLOBAL_GLOBALMV
 * 15=NEW_NEWMV (YMode = 8 + compound_mode, symbol order per 6.10.22). */
static int get_mode_comp(int YMode, int refList) {
    if (refList == 0) {
        if (YMode < 8) return YMode;
        if (YMode == 15 || YMode == 11 || YMode == 13) return 0; /* NEWMV */
        if (YMode == 8 || YMode == 10) return 1;                 /* NEARESTMV */
        if (YMode == 9 || YMode == 12) return 2;                 /* NEARMV */
        return 3;                                                /* GLOBALMV */
    } else {
        if (YMode == 15 || YMode == 10 || YMode == 12) return 0; /* NEWMV */
        if (YMode == 8 || YMode == 11) return 1;                 /* NEARESTMV */
        if (YMode == 9 || YMode == 13) return 2;                 /* NEARMV */
        return 3;                                                /* GLOBALMV */
    }
}


/* read_mv_component (spec 5.11.32) */
static int mv_component(av1_tile_t *t, int comp, int MvCtx) {
    av1dec_t *d = t->d;
    int mv_sign = AV1_TSYM(t,
                                 t->cdf->mv_sign_cdf[MvCtx][comp], 2);
    int mv_class = AV1_TSYM(t,
                                  t->cdf->mv_class_cdf[MvCtx][comp], 11);
    int mag;
    if (mv_class == 0) {
        int mv_class0_bit = AV1_TSYM(t, t->cdf->mv_class0_bit_cdf[MvCtx][comp], 2);
        int mv_class0_fr;
        if (d->fr.force_integer_mv) mv_class0_fr = 3;
        else mv_class0_fr = AV1_TSYM(t, t->cdf->mv_class0_fr_cdf[MvCtx][comp][mv_class0_bit], 4);
        int mv_class0_hp;
        if (d->fr.allow_high_precision_mv)
            mv_class0_hp = AV1_TSYM(t, t->cdf->mv_class0_hp_cdf[MvCtx][comp], 2);
        else
            mv_class0_hp = 1;
        mag = ((mv_class0_bit << 3) | (mv_class0_fr << 1) | mv_class0_hp) + 1;
    } else {
        int dval = 0;
        for (int i = 0; i < mv_class; i++) {
            int mv_bit = AV1_TSYM(t, t->cdf->mv_bit_cdf[MvCtx][comp][i], 2);
            dval |= mv_bit << i;
        }
        mag = AV1_CLASS0_SIZE << (mv_class + 2);
        int mv_fr;
        if (d->fr.force_integer_mv) mv_fr = 3;
        else mv_fr = AV1_TSYM(t, t->cdf->mv_fr_cdf[MvCtx][comp], 4);
        int mv_hp;
        if (d->fr.allow_high_precision_mv)
            mv_hp = AV1_TSYM(t, t->cdf->mv_hp_cdf[MvCtx][comp], 2);
        else
            mv_hp = 1;
        mag += ((dval << 3) | (mv_fr << 1) | mv_hp) + 1;
    }
    return mv_sign ? -mag : mag;
}

/* read_mv (spec 5.11.31); pred is the predictor, returns final mv */
static av1_mv_t read_mv_with_pred(av1_tile_t *t, av1_mv_t pred) {
    av1_mv_t diffMv = { 0, 0 };
    av1_mv_t out = pred;
    int MvCtx = t->use_intrabc ? 1 : 0;
    int mv_joint = AV1_TSYM(t,
        t->cdf->mv_joint_cdf[MvCtx], 4);
    if (mv_joint == AV1_MV_JOINT_HZVNZ || mv_joint == AV1_MV_JOINT_HNZVNZ)
        diffMv.row = (int16_t)mv_component(t, 0, MvCtx);
    if (mv_joint == AV1_MV_JOINT_HNZVZ || mv_joint == AV1_MV_JOINT_HNZVNZ)
        diffMv.col = (int16_t)mv_component(t, 1, MvCtx);
    out.row = (int16_t)(pred.row + diffMv.row);
    out.col = (int16_t)(pred.col + diffMv.col);
    return out;
}

void av1_assign_mv(av1_tile_t *t, int isCompound) {
    for (int i = 0; i < 1 + isCompound; i++) {
        int compMode;
        if (t->use_intrabc) {
            compMode = 0;   /* NEWMV */
        } else {
            compMode = get_mode_comp(t->YMode, i);
        }
        av1_mv_t PredMv;
        if (t->use_intrabc) {
            PredMv = t->RefStackMv[0][0];
            if (PredMv.row == 0 && PredMv.col == 0)
                PredMv = t->RefStackMv[1][0];
            if (PredMv.row == 0 && PredMv.col == 0) {
                av1dec_t *d = t->d;
                int sbSize = d->seq.use_128x128_superblock
                             ? AV1_BLOCK_128X128 : AV1_BLOCK_64X64;
                int sbSize4 = av1_num_4x4_high[sbSize];
                if (t->MiRow - sbSize4 < t->MiRowStart) {
                    PredMv.row = 0;
                    /* INTRABC_DELAY_PIXELS = 256 (spec constants table):
                     * was wrongly 64 -- the shifted PredMv made the first
                     * intrabc blocks of a key frame copy not-yet-decoded
                     * pixels (sosorry f24+ damage; no entropy desync). */
                    PredMv.col = (int16_t)-((sbSize4 * AV1_MI_SIZE + 256) * 8);
                } else {
                    PredMv.row = (int16_t)-(sbSize4 * AV1_MI_SIZE * 8);
                    PredMv.col = 0;
                }
            }
        } else if (compMode == 3) {   /* GLOBALMV */
            PredMv = t->GlobalMvs[i];
        } else {
            int pos = (compMode == 1) ? 0 : t->RefMvIdx;
            if (compMode == 0 && t->NumMvFound <= 1) pos = 0;
            if (pos > 7) pos = 7;
            PredMv = t->RefStackMv[pos][i];
#ifdef AV1_BLOCK_STATS
            {
                extern int av1_trace_mvstack;
                if (av1_trace_mvstack)
                    fprintf(stderr, "AMV f%d.%d r%d c%d comp%d pos%d pred(%d,%d) "
                            "nmf%d ymode%d refmv%d\n",
                            t->d->frame_counter, t->d->obu_seq, t->MiRow,
                            t->MiCol, compMode, pos, PredMv.row, PredMv.col,
                            t->NumMvFound, t->YMode, t->RefMvIdx);
            }
#endif
        }
        if (compMode == 0) {
            t->Mv[i] = read_mv_with_pred(t, PredMv);
        } else {
            t->Mv[i] = PredMv;
        }
#ifdef AV1_BLOCK_STATS
        {
            extern int av1_trace_mvstack;
            if (av1_trace_mvstack && i == (int)(1 + isCompound) - 1)
                fprintf(stderr, "FINALMV f%d.%d r%d c%d ymode%d mv(%d,%d) ref%d,%d\n",
                        t->d->frame_counter, t->d->obu_seq, t->MiRow, t->MiCol,
                        t->YMode, t->Mv[i].row, t->Mv[i].col,
                        t->RefFrame[0], t->RefFrame[1]);
        }
#endif
    }
}

/* ------------------------------------------------------------------ */
/* Inter prediction (7.11.3)                                           */
/* ------------------------------------------------------------------ */
#define SUBPEL_BITS 4
#define SCALE_SUBPEL_BITS 10
#define REF_SCALE_SHIFT 14
#define FILTER_BITS 7
#define SUBPEL_MASK 15

/* Max inter prediction block: 128x128 luma (128x128 superblocks).
 * pred_tmp holds one prediction per ref list; intermediate holds the
 * horizontal-pass result: intermediateHeight rows x block width.
 * intermediateHeight (spec 7.11.3.4) = (((h-1)*stepY + 1023) >> 10) + 8,
 * which is h+7 at 1:1 scaling and up to ~246 for 128-tall blocks under
 * superres-style scaling (max ratio 15/8). Buffer 264 rows x 128 cols. */
static _Thread_local int16_t pred_tmp[2][128 * 128];
#ifdef AV1_CANARY
uint32_t av1i_can0 = 0xC0FFEE11u, av1i_can1 = 0xC0FFEE11u, av1i_can2 = 0xC0FFEE11u, av1i_can3 = 0xC0FFEE11u;
#endif
/* int16_t: the spec note (7.11.3.2) guarantees the horizontal filter
 * output fits in 16 bits -- worst case sum|f|*255/8 < 8K. Halves the
 * vertical-pass memory traffic vs int32. */
static _Thread_local int16_t intermediate[264 * 128];
#ifdef AV1_CANARY
uint32_t av1i_can4 = 0xC0FFEE11u, av1i_can5 = 0xC0FFEE11u;
#endif
/* path counters (profiling builds); per-thread so tile workers race-free */
__thread long av1_mc_path[4]; /* 0=copy 1=interior 2=edge 3=scaled */

/* blend-path census (mcpath pattern): which compound/interintra
 * finish ran. 0=avg 1=distance 2=wedge 3=diffwtd 4=interintra
 * 5=single-ref copy-out. Sequential decode = one thread, so the
 * counters are the run totals (same contract as av1_mc_path). */
__thread long av1_blend_path[6];

/* MC size census: (w,h) histogram of block_inter_predict_inner
 * calls, indexed szwh[w-k]*6 + szwh[h-k] with szwh mapping
 * {4,8,16,32,64}->0..4 and anything else ->5. Census builds only. */
__thread unsigned long long av1_mc_size[36];
/* ( ship: the TEMP separable-path census arrays + counter were
 * removed after the APG campaign -- the SEP histogram lives on only
 * in the prof/census builds of the archived bench sources.) */

/* ------------------------------------------------------------------ */
/* MC 8-tap SIMD kernels (spec 7.11.3.4, unit-scale fast path)         */
/*                                                                    */
/* Integer-exact reassociation: the madd pair-sums (s_t*h_t +         */
/* s_{t+1}*h_{t+1}) are partial sums of the 8-tap dot product;        */
/* integer addition is associative/commutative, so any grouping       */
/* gives bit-identical results to the scalar reference. Rounding is   */
/* the same (s + rnd) >> shift with an arithmetic shift (matches the  */
/* scalar >> on gcc/clang incl. negatives).                           */
/*                                                                    */
/* Horizontal (AVX2): per tap-pair, adjacent bytes (s[2j+t],          */
/* s[2j+t+1]) are one int16 lane-pair for madd -> even outputs from   */
/* the plain load, odd outputs from the +1 shifted load. 16 outputs   */
/* per chunk: low 128 = outputs 0-7, high 128 = outputs 8-15 (the     */
/* "two half-channels" of a 256-bit lane split).                      */
/* Vertical (AVX2): tap-pairs are two ROWS interleaved by             */
/* unpacklo/hi_epi16, so each madd lane is (row_t[c], row_{t+1}[c]);  */
/* accE holds columns 0-3+8-11, accH columns 4-7+12-15; the final     */
/* packs_epi32(vE, vH) yields the columns in order with no permute.   */
/* SSE2 twins process 8 outputs per chunk with the same algebra.      */
/* Loads may overread up to 31 bytes past the chunk (into row         */
/* padding / the next row / the +64 allocation tail); lanes past w    */
/* are never stored, and the frame/ref allocations carry a +64 byte  */
/* tail pad so the last-row overread stays in bounds.                  */
/* ------------------------------------------------------------------ */
#if defined(__x86_64__) || defined(_M_X64)
#define AV1_MC_SIMD 1
#include <immintrin.h>

static int av1_mc_have_avx2(void) {
    static _Thread_local int cached = -1;
    if (cached < 0) {
        cached = __builtin_cpu_supports("avx2") ? 1 : 0;
        if (cached && getenv && getenv("BRAN_NO_AVX2")) cached = 0;
    }
    return cached;
}

/* elementwise-pixel-kernel dispatch level (the four kernels below).
 * 0 = scalar twins, 1 = SSE2, 2 = AVX2. x86-64 guarantees SSE2, so 0 is
 * only reachable via BRAN_NO_MCPX (A/B twin gate, BRAN_NO_TPTHREAD
 * pattern). BRAN_NO_AVX2 drops 2 -> 1 but keeps SSE2 (same contract as
 * av1_mc_have_avx2). Benign lazy init: every writer stores the same
 * value (documented class, same as lf_sse2_ok / tp_prio). */
static int av1_px_level(void) {
    static _Thread_local int cached = -1;
    if (cached < 0) {
        cached = 1;
        if (__builtin_cpu_supports("avx2")) cached = 2;
        if (getenv && getenv("BRAN_NO_AVX2") && cached == 2) cached = 1;
        if (getenv && getenv("BRAN_NO_MCPX")) cached = 0;
    }
    return cached;
}

/* load two 16-byte vectors into one __m256i (low from lo, high from hi) */
__attribute__((target("avx2")))
static inline __m256i av1_loadu2_x86(const void *hi, const void *lo) {
    __m256i v = _mm256_castsi128_si256(
        _mm_loadu_si128((const __m128i *)lo));
    return _mm256_inserti128_si256(
        v, _mm_loadu_si128((const __m128i *)hi), 1);
}

/* Horizontal (AVX2): per tap-pair (t, t+1), first interleave the two
 * taps' bytes (unpacklo_epi8 of the two loads -- lane0 = outputs 0-7's
 * (s_t, s_t1) pairs, lane1 = outputs 8-15's), then widen by interleaving
 * with zero (unpacklo/hi_epi8), giving int16 lanes holding ONE sample
 * each; madd pairs adjacent lanes = (s_t[j], s_t1[j]) x (h_t, h_t1) =
 * output j's tap-pair partial dot. aE = outputs 0-3+8-11, aH = 4-7+
 * 12-15; the final packs_epi32(vE, vH) is in order with no permute. */
/* per-tap-pair byte masks for the w=16 H builders. Lane-local
 * closed form of unpacklo_epi8(st, st1): window bytes [2tp..2tp+8]
 * with interior bytes doubled (see mc_fh_w16). Aligned so the shuffle
 * can take the mask as a memory operand (no register spent, no
 * separate load uop on the critical path). */
__attribute__((aligned(32)))
static const unsigned char mc_h16_mask[4][32] = {
    { 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8,
      0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8 },
    { 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10,
      2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10 },
    { 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12,
      4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12 },
    { 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13, 14,
      6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13, 14 },
};

/* AVX-512 twin of the mask set -- the same 16-byte
 * lane-local pattern, replicated to all four 128-bit lanes of a
 * zmm so one vpshufb serves a 32-column H row (see mc_fh_w32). */
__attribute__((aligned(64)))
static const unsigned char mc_h32_mask[4][64] = {
    { 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8,
      0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8,
      0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8,
      0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8 },
    { 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10,
      2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10,
      2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10,
      2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10 },
    { 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12,
      4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12,
      4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12,
      4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12 },
    { 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13, 14,
      6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13, 14,
      6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13, 14,
      6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13, 14 },
};

/* ==================== batched MC kernels ====================
 * All rows of one TU per call: the tap-pair register setup is hoisted
 * out of the row loop, and small widths (4..15 outputs) use a single
 * 8-lane 128-bit madd compute instead of the scalar fallback that the
 * old 16-wide kernels dropped to. Integer-exact by the same proof as
 * the 16-wide path: madd computes each tap-pair partial dot exactly in
 * int32 and integer addition is associative/commutative, so any
 * grouping yields the identical exact sum; the final (s + rnd) >> shift
 * is applied once, exactly as the scalar loop does.
 *
 * Overstore/overread safety (proved per buffer):
 *  - horizontal: dst rows live in the static `intermediate` scratch;
 *    lanes >= w of row r land in row r+1's [w..8) region, which the
 *    vertical pass never reads (it reads cols < w only); the last
 *    row's overstore lands in unused scratch (buffer is 264x128, max
 *    use ~135x128). Lanes >= w are computed from real src bytes (the
 *    taps of nonexistent outputs) -- deterministic, never read.
 *  - vertical pred: same argument against the static pred_tmp scratch.
 *  - vertical dst8 (final frame pixels): EXACT-width stores only
 *    (4B / 8B / byte-mask), so no frame byte outside [0, w) is ever
 *    touched. */

__attribute__((target("avx2")))
static void mc_horiz_rows_avx2(const uint8_t *src, int srcStride,
                               int16_t *dst, int w, int h,
                               const int16_t fh[8], int rnd0) {
    __m256i hp[4];
    __m128i hq[4];
    for (int tp = 0; tp < 4; tp++) {
        uint32_t k = ((uint32_t)(uint16_t)fh[2 * tp + 1] << 16) |
                     (uint16_t)fh[2 * tp];
        hp[tp] = _mm256_set1_epi32((int)k);
        hq[tp] = _mm_set1_epi32((int)k);
    }
    const __m256i rnd = _mm256_set1_epi32(rnd0);
    const __m128i rndq = _mm_set1_epi32(rnd0);
    const __m128i zero = _mm_setzero_si128();
    for (int r = 0; r < h; r++, src += srcStride, dst += w) {
        int c = 0;
        if (w >= 16) {
            for (; c + 16 <= w; c += 16) {
                /* same byte-shuffle tap-pair construction as
                 * mc_fh_w16 (see the mask table's proof); the two
                 * strided loadu2 pairs per tap pair become one
                 * vpshufb over {src+c[0..15], src+c[8..23]}. */
                __m128i A = _mm_loadu_si128((const __m128i *)(src + c));
                __m128i B = _mm_loadu_si128((const __m128i *)(src + c + 8));
                __m256i AB = _mm256_inserti128_si256(
                    _mm256_castsi128_si256(A), B, 1);
                __m256i aE = _mm256_setzero_si256(), aH = _mm256_setzero_si256();
                for (int tp = 0; tp < 4; tp++) {
                    __m256i u = _mm256_shuffle_epi8(
                        AB, _mm256_load_si256(
                            (const __m256i *)mc_h16_mask[tp]));
                    __m256i dLo = _mm256_unpacklo_epi8(u, _mm256_setzero_si256());
                    __m256i dHi = _mm256_unpackhi_epi8(u, _mm256_setzero_si256());
                    aE = _mm256_add_epi32(aE, _mm256_madd_epi16(dLo, hp[tp]));
                    aH = _mm256_add_epi32(aH, _mm256_madd_epi16(dHi, hp[tp]));
                }
                aE = _mm256_srai_epi32(_mm256_add_epi32(aE, rnd), 3);
                aH = _mm256_srai_epi32(_mm256_add_epi32(aH, rnd), 3);
                __m256i p = _mm256_packs_epi32(aE, aH);
                _mm256_storeu_si256((__m256i *)(dst + c), p);
            }
        }
        if (w - c >= 4 && w - c < 16) {
            /* one 8-lane compute covering cols c..c+7 (overstore-safe) */
            __m128i aE = zero, aH = zero;
            for (int tp = 0; tp < 4; tp++) {
                __m128i st = _mm_loadl_epi64((const __m128i *)(src + c + 2 * tp));
                __m128i st1 = _mm_loadl_epi64((const __m128i *)(src + c + 2 * tp + 1));
                __m128i u = _mm_unpacklo_epi8(st, st1);
                __m128i dLo = _mm_unpacklo_epi8(u, zero);
                __m128i dHi = _mm_unpackhi_epi8(u, zero);
                aE = _mm_add_epi32(aE, _mm_madd_epi16(dLo, hq[tp]));
                aH = _mm_add_epi32(aH, _mm_madd_epi16(dHi, hq[tp]));
            }
            aE = _mm_srai_epi32(_mm_add_epi32(aE, rndq), 3);
            aH = _mm_srai_epi32(_mm_add_epi32(aH, rndq), 3);
            _mm_storeu_si128((__m128i *)(dst + c), _mm_packs_epi32(aE, aH));
            c += 8;
        }
        for (; c < w; c++) {
            int s = fh[0] * src[c + 0] + fh[1] * src[c + 1] +
                    fh[2] * src[c + 2] + fh[3] * src[c + 3] +
                    fh[4] * src[c + 4] + fh[5] * src[c + 5] +
                    fh[6] * src[c + 6] + fh[7] * src[c + 7];
            dst[c] = (int16_t)((s + rnd0) >> 3);
        }
    }
}

/* byte masks for exact-width dst8 stores when w-c is 5..7 */

__attribute__((target("avx2")))
static void mc_vert_rows_avx2(const int16_t *inter, int w, int h,
                              const int16_t fv[8], int rnd1, int r1,
                              uint8_t *dst8, int dst8_stride, int16_t *pred) {
    __m256i hp[4];
    __m128i hq[4];
    for (int tp = 0; tp < 4; tp++) {
        uint32_t k = ((uint32_t)(uint16_t)fv[2 * tp + 1] << 16) |
                     (uint16_t)fv[2 * tp];
        hp[tp] = _mm256_set1_epi32((int)k);
        hq[tp] = _mm_set1_epi32((int)k);
    }
    const __m256i rnd = _mm256_set1_epi32(rnd1);
    const __m128i rndq = _mm_set1_epi32(rnd1);
    for (int r = 0; r < h; r++) {
        uint8_t *d8 = dst8 ? dst8 + (size_t)r * dst8_stride : NULL;
        int16_t *pr = pred ? pred + (size_t)r * w : NULL;
        int c = 0;
        if (w >= 16) {
            for (; c + 16 <= w; c += 16) {
                __m256i aE = _mm256_setzero_si256(), aH = _mm256_setzero_si256();
                for (int tp = 0; tp < 4; tp++) {
                    __m256i rt = _mm256_loadu_si256(
                        (const __m256i *)(inter + (size_t)(r + 2 * tp) * w + c));
                    __m256i rt1 = _mm256_loadu_si256(
                        (const __m256i *)(inter + (size_t)(r + 2 * tp + 1) * w + c));
                    __m256i e = _mm256_unpacklo_epi16(rt, rt1);
                    __m256i hh = _mm256_unpackhi_epi16(rt, rt1);
                    aE = _mm256_add_epi32(aE, _mm256_madd_epi16(e, hp[tp]));
                    aH = _mm256_add_epi32(aH, _mm256_madd_epi16(hh, hp[tp]));
                }
                aE = _mm256_srai_epi32(_mm256_add_epi32(aE, rnd), r1);
                aH = _mm256_srai_epi32(_mm256_add_epi32(aH, rnd), r1);
                __m256i p = _mm256_packs_epi32(aE, aH);   /* cols 0-15 in order */
                if (dst8) {
                    __m256i b = _mm256_permute4x64_epi64(
                        _mm256_packus_epi16(p, p), 0xD8);
                    _mm_storeu_si128((__m128i *)(d8 + c),
                                     _mm256_castsi256_si128(b));
                } else {
                    _mm256_storeu_si256((__m256i *)(pr + c), p);
                }
            }
        }
        if (w - c >= 4 && w - c < 16) {
            /* one 8-lane compute covering cols c..c+7 */
            __m128i aE = _mm_setzero_si128(), aH = _mm_setzero_si128();
            for (int tp = 0; tp < 4; tp++) {
                __m128i rt = _mm_loadu_si128(
                    (const __m128i *)(inter + (size_t)(r + 2 * tp) * w + c));
                __m128i rt1 = _mm_loadu_si128(
                    (const __m128i *)(inter + (size_t)(r + 2 * tp + 1) * w + c));
                __m128i e = _mm_unpacklo_epi16(rt, rt1);
                __m128i hh = _mm_unpackhi_epi16(rt, rt1);
                aE = _mm_add_epi32(aE, _mm_madd_epi16(e, hq[tp]));
                aH = _mm_add_epi32(aH, _mm_madd_epi16(hh, hq[tp]));
            }
            aE = _mm_srai_epi32(_mm_add_epi32(aE, rndq), r1);
            aH = _mm_srai_epi32(_mm_add_epi32(aH, rndq), r1);
            __m128i p = _mm_packs_epi32(aE, aH);   /* 8 int16, cols c..c+7 */
            if (dst8) {
                __m128i b = _mm_packus_epi16(p, p);    /* 16 uint8 (dup) */
                int n = w - c;
                if (n >= 8) {
                    _mm_storel_epi64((__m128i *)(d8 + c), b);
                } else if (n == 4) {
                    *(uint32_t *)(d8 + c) = (uint32_t)_mm_cvtsi128_si32(b);
                } else {
                    /* n in 5..7: byte-masked store, no frame overstore */
                    __m128i mask = _mm_set_epi64x(
                        0, (int64_t)((1uLL << (8 * n)) - 1uLL));
                    _mm_maskmoveu_si128(b, mask, (char *)(d8 + c));
                }
            } else {
                _mm_storeu_si128((__m128i *)(pr + c), p);  /* overstore-safe */
            }
            c += 8;
        }
        for (; c < w; c++) {
            int s = 0;
            for (int t = 0; t < 8; t++)
                s += fv[t] * inter[(size_t)(r + t) * w + c];
            int v = (s + rnd1) >> r1;
            if (dst8)
                d8[c] = (uint8_t)av1_clip_pix8(v);
            else
                pr[c] = (int16_t)v;
        }
    }
}

/* ==================== fused single-pass MC ====================
 * One call computes H AND V for the small widths that dominate real
 * content (LOVELYCAVITY census: w=8 38.7%, w=16 22.7%, w=4 16.5% of
 * MC calls): the H-pass rows live in an 8-deep ROLLING REGISTER
 * window; the V pass consumes them without the intermediate[]
 * round-trip, the per-row branch tails and the second call.
 *
 * BIT-EXACTNESS: every per-row op sequence is IDENTICAL to the
 * two-pass kernels it replaces --
 *   - 8-tap H row == mc_horiz_rows_avx2's 128-bit arm (w<=8) /
 *     256-bit arm (w=16): same loadl/loadu2 pairs, same unpacklo_epi8
 *     interleave, same tap-pair madd grouping, same (a+rnd)>>sh and
 *     packs_epi32; integer addition is associative, so the fused
 *     grouping equals the two-pass grouping.
 *   - 8-tap V row == mc_vert_rows_avx2's arms: same unpacklo/hi_epi16
 *     of the (t, t+1) H rows (registers instead of loads), same
 *     madd/accumulate/shift/packs, same dst8 double-saturation
 *     (packs_epi32 then packus_epi16 == clip_pix8) and pred stores.
 *   - PHASE-ZERO arms: fh==NULL -> H row is the px_ph0_rows
 *     expression (128*src+rnd0)>>r0 elementwise (uint8 src: 128*src
 *     <= 32640 fits int16, so the int16-domain slli/add/srai equals
 *     the int32-domain reference exactly); fv==NULL -> V row is the
 *     px_pv0_rows expression (128*x+rnd1)>>r1 with x sign-extended
 *     from the int16 window row. These equal the 8-tap form with the
 *     {0,0,0,128,0,0,0,0} phase-0 tap set exactly (zero taps
 *     contribute 0*sample == 0 to the integer sum regardless of
 *     clamping), the in-tree phase-0 proof.
 *   - EDGE blocks: mc_preclamp_window builds the (w+7)x(h+7) window
 *     with position-determined clamping -- buf[j][i] =
 *     ref[clamp(rowLo+j)][clamp(colLo+i)] == the per-tap clamp of
 *     the scalar edge path (tap tt of output c reads position
 *     c+tt, and clamp is a pure function of position) -- then the
 *     same interior kernel runs on the buffer. V never re-clamps in
 *     either scheme (rows were clamped during H).
 * Window rows are produced exactly once (h+7 total) in the same
 * order as the two-pass H; outputs in raster order. */
static int mc_fuse_ok(void) {
    static _Thread_local int cached = -1;
    if (cached < 0) {
        cached = __builtin_cpu_supports("avx2") ? 1 : 0;
        if (cached && getenv && getenv("BRAN_NO_MCFUSE")) cached = 0;
    }
    return cached;
}

/* debug bisection knobs (not part of the shipped knob set): restrict
 * the fused path to ONE width so a divergence can be pinned to one
 * specialization. Unset = all widths eligible.
 * FIX: this fired PER MC DISPATCH -- uncached getenv in the
 * hottest block path (env census: 62.6M calls on LOVELYCAVITY, and
 * msvcrt getenv takes the environ lock). Cache the parsed value in
 * TLS; -999 = unqueried, -1 = unset/empty (all widths). Semantics
 * identical, including the ONLYW=0 edge (no real width is 0). */
static int mc_fuse_wsel(int w) {
    static _Thread_local int onlyw = -999;
    if (onlyw == -999) {
        const char *e = getenv("BRAN_MCFUSE_ONLYW");
        onlyw = (!e || !*e) ? -1 : atoi(e);
    }
    return onlyw < 0 ? 1 : onlyw == w;
}

/* Edge preclamp: (winW)x(winH) window at (rowLo,colLo) clamped into
 * buf (winW row stride). Column clamping is monotone -> per row a
 * left fill + contiguous middle copy + right fill; identical bytes
 * to per-position clamping. buf needs +16B slack past the last row
 * for the kernels' wide loads (bytes past the tap window feed
 * garbage lanes that are never stored -- same contract as the
 * interior kernel's overread into row padding). */
static void mc_preclamp_window(const uint8_t *refPlane, int refStride,
                               int rowLo, int colLo, int lastX, int lastY,
                               int winW, int winH, uint8_t *buf) {
    int cLo = colLo < 0 ? 0 : colLo;
    int cHi = colLo + winW - 1 > lastX ? lastX : colLo + winW - 1;
    for (int j = 0; j < winH; j++) {
        int ry = rowLo + j;
        ry = ry < 0 ? 0 : (ry > lastY ? lastY : ry);
        const uint8_t *src = refPlane + (size_t)ry * refStride;
        uint8_t *dst = buf + (size_t)j * winW;
        int i = 0;
        if (colLo < 0) {
            int n = -colLo < winW ? -colLo : winW;
            sx_fill(dst, src[cLo], n);
            i = n;
        }
        int midEnd = cHi - colLo + 1;
        if (midEnd > winW) midEnd = winW;
        if (midEnd > i) {
            sx_copy(dst + i, src + (colLo + i), midEnd - i);
            i = midEnd;
        }
        if (i < winW) sx_fill(dst + i, src[cHi], winW - i);
    }
}

/* --- per-width H row builders (one window row -> int16 vector) --- */

/* w=4 or w=8: 128-bit, identical op sequence to the existing small
 * arm (8B loads; only lanes < w are ever consumed downstream). */
static inline __attribute__((target("avx2"), always_inline)) __m128i
mc_fh_small(const uint8_t *p, const __m128i hq[4], __m128i rnd0, int sh) {
    const __m128i zero = _mm_setzero_si128();
    __m128i aE = zero, aH = zero;
    for (int tp = 0; tp < 4; tp++) {
        __m128i st = _mm_loadl_epi64((const __m128i *)(p + 2 * tp));
        __m128i st1 = _mm_loadl_epi64((const __m128i *)(p + 2 * tp + 1));
        __m128i u = _mm_unpacklo_epi8(st, st1);
        __m128i dL = _mm_unpacklo_epi8(u, zero);
        __m128i dH = _mm_unpackhi_epi8(u, zero);
        aE = _mm_add_epi32(aE, _mm_madd_epi16(dL, hq[tp]));
        aH = _mm_add_epi32(aH, _mm_madd_epi16(dH, hq[tp]));
    }
    aE = _mm_srai_epi32(_mm_add_epi32(aE, rnd0), sh);
    aH = _mm_srai_epi32(_mm_add_epi32(aH, rnd0), sh);
    return _mm_packs_epi32(aE, aH);
}

/* phase-0 H row (w=4/8): (128*src+rnd0)>>sh, int16 domain -- see the
 * exactness note above (128*uint8 + rnd fits int16; result <= 4092).
 * The caller passes p = window_row + 3: the live tap is tap 3, so
 * intermediate col c reads frame col xInt+c == window col c+3 (the
 * 8-tap arm encodes this offset implicitly in its tap structure; the
 * elementwise arm must add it explicitly). */
static inline __attribute__((target("avx2"), always_inline)) __m128i
mc_fh0_small(const uint8_t *p, __m128i rnd0, int sh) {
    __m128i s = _mm_loadl_epi64((const __m128i *)p);
    __m128i x = _mm_unpacklo_epi8(s, _mm_setzero_si128());
    x = _mm_add_epi16(_mm_slli_epi16(x, 7), rnd0);
    return _mm_srai_epi16(x, sh);
}


/* w=16: 256-bit. the tap-pair interleave is built with one
 * vpshufb per tap pair over the lane pair {A = p[0..15], B = p[8..23]}
 * (built once per row) instead of two strided loadu2 pairs (4 loads +
 * 2 inserts) per tap pair. u's per-lane bytes are the window slice
 * [2tp..2tp+8] with interior bytes doubled -- the constant masks
 * above reproduce them exactly, so every downstream value (and the
 * final packs) is identical: bit-exact. Load reach shrinks from
 * p[0..30] to p[0..23], strictly inside the old footprint. */
static inline __attribute__((target("avx2"), always_inline)) __m256i
mc_fh_w16(const uint8_t *p, const __m256i hp[4], __m256i rnd0, int sh) {
    const __m256i zero = _mm256_setzero_si256();
    __m128i A = _mm_loadu_si128((const __m128i *)p);
    __m128i B = _mm_loadu_si128((const __m128i *)(p + 8));
    __m256i AB = _mm256_inserti128_si256(
        _mm256_castsi128_si256(A), B, 1);
    __m256i aE = zero, aH = zero;
    for (int tp = 0; tp < 4; tp++) {
        __m256i u = _mm256_shuffle_epi8(
            AB, _mm256_load_si256(
                (const __m256i *)mc_h16_mask[tp]));
        __m256i dLo = _mm256_unpacklo_epi8(u, zero);
        __m256i dHi = _mm256_unpackhi_epi8(u, zero);
        aE = _mm256_add_epi32(aE, _mm256_madd_epi16(dLo, hp[tp]));
        aH = _mm256_add_epi32(aH, _mm256_madd_epi16(dHi, hp[tp]));
    }
    aE = _mm256_srai_epi32(_mm256_add_epi32(aE, rnd0), sh);
    aH = _mm256_srai_epi32(_mm256_add_epi32(aH, rnd0), sh);
    return _mm256_packs_epi32(aE, aH);
}

/* phase-0 H row (w=16): (128*src+rnd0)>>sh elementwise, 16 lanes.
 * Bytes must be zero-widened to int16 BEFORE the shift (slli on raw
 * byte lanes merges adjacent samples into one int16 -- the bug the
 * micro-test caught); 128*uint8 + rnd fits int16, result <= 4092. */
static inline __attribute__((target("avx2"), always_inline)) __m256i
mc_fh0_w16(const uint8_t *p, __m128i rnd0, int sh) {
    const __m128i zero = _mm_setzero_si128();
    __m128i s = _mm_loadu_si128((const __m128i *)p);
    __m128i lo = _mm_add_epi16(_mm_slli_epi16(_mm_unpacklo_epi8(s, zero), 7),
                               rnd0);
    __m128i hi = _mm_add_epi16(_mm_slli_epi16(_mm_unpackhi_epi8(s, zero), 7),
                               rnd0);
    lo = _mm_srai_epi16(lo, sh);
    hi = _mm_srai_epi16(hi, sh);
    return _mm256_setr_m128i(lo, hi);
}

__attribute__((target("avx2"), noinline))
static void mc_fused_avx2(const uint8_t *src, int srcStride, int w, int h,
                          const int16_t *fh, const int16_t *fv,
                          int r0, int rnd0, int r1, int rnd1,
                          uint8_t *dst8, int dst8Stride, int16_t *pred,
                          int predStride) {
    if (w == 8 || w == 4) {
        __m128i hq[4], vq[4];
        for (int tp = 0; tp < 4; tp++) {
            if (fh) {
                uint32_t k = ((uint32_t)(uint16_t)fh[2 * tp + 1] << 16) |
                             (uint16_t)fh[2 * tp];
                hq[tp] = _mm_set1_epi32((int)k);
            }
            if (fv) {
                uint32_t k = ((uint32_t)(uint16_t)fv[2 * tp + 1] << 16) |
                             (uint16_t)fv[2 * tp];
                vq[tp] = _mm_set1_epi32((int)k);
            }
        }
        const __m128i rndq0 = _mm_set1_epi32(rnd0);
        const __m128i rnd0_16 = _mm_set1_epi16((short)rnd0);
        const __m128i rndq1 = _mm_set1_epi32(rnd1);
        const __m128i zero = _mm_setzero_si128();
        __m128i W[10];
        if (fh)
            for (int i = 0; i < 8; i++)
                W[i] = mc_fh_small(src + (size_t)i * srcStride, hq, rndq0, r0);
        else
            for (int i = 0; i < 8; i++)
                W[i] = mc_fh0_small(src + (size_t)i * srcStride + 3, rnd0_16, r0);

        /* source-row prefetch: stage window rows 8..15 (the
         * W[7] producer's next loads) while the V pass consumes the
         * primed window. Two addresses cover the <= 2 cache lines of
         * the w+7-byte H window (any span <= 121B crosses at most one
         * 64B line boundary). PREFETCHh is a hint: never faults, no
         * ordering or value effects -- bit-exactness is free. */
        for (int i = 8; i < 16; i++) {
            const uint8_t *pf = src + (size_t)i * srcStride;
            _mm_prefetch((const char *)pf, _MM_HINT_T0);
            _mm_prefetch((const char *)(pf + w + 6), _MM_HINT_T0);
        }
        int r = 0;
        /* two output rows per iteration. The two V passes are
         * INDEPENDENT accumulator chains (the single-row loop's four
         * dependent adds serialised on madd latency); the two H
         * builders are load-bound and interleave with them. The window
         * rotates once per pair (8 moves instead of 14).
         * BIT-EXACTNESS: row r pairs (W0,W1)(W2,W3)(W4,W5)(W6,W7)
         * and row r+1 pairs (W1,W2)(W3,W4)(W5,W6)(W7,W8) -- exactly
         * the pair sets the sequential loop formed at its own
         * iterations r and r+1 (window rows r..r+7, then r+1..r+8);
         * every unpack/madd/add/shift/pack/store op per output row is
         * the identical sequence on identical values. */
        for (; r + 1 < h; r += 2) {
            const uint8_t *p8 = src + (size_t)(r + 8) * srcStride;
            const uint8_t *p9 = src + (size_t)(r + 9) * srcStride;
            W[8] = fh ? mc_fh_small(p8, hq, rndq0, r0)
                      : mc_fh0_small(p8 + 3, rnd0_16, r0);
            if (r + 2 < h)
                W[9] = fh ? mc_fh_small(p9, hq, rndq0, r0)
                          : mc_fh0_small(p9 + 3, rnd0_16, r0);
            else
                W[9] = zero;   /* never read (loop exits after rotate) */
            __m128i aE, aH, bE, bH;
            if (fv) {
                aE = zero; aH = zero; bE = zero; bH = zero;
                for (int tp = 0; tp < 4; tp++) {
                    __m128i e0 =
                        _mm_unpacklo_epi16(W[2 * tp], W[2 * tp + 1]);
                    __m128i h0 =
                        _mm_unpackhi_epi16(W[2 * tp], W[2 * tp + 1]);
                    aE = _mm_add_epi32(aE, _mm_madd_epi16(e0, vq[tp]));
                    aH = _mm_add_epi32(aH, _mm_madd_epi16(h0, vq[tp]));
                    __m128i e1 =
                        _mm_unpacklo_epi16(W[2 * tp + 1], W[2 * tp + 2]);
                    __m128i h1 =
                        _mm_unpackhi_epi16(W[2 * tp + 1], W[2 * tp + 2]);
                    bE = _mm_add_epi32(bE, _mm_madd_epi16(e1, vq[tp]));
                    bH = _mm_add_epi32(bH, _mm_madd_epi16(h1, vq[tp]));
                }
                aE = _mm_srai_epi32(_mm_add_epi32(aE, rndq1), r1);
                aH = _mm_srai_epi32(_mm_add_epi32(aH, rndq1), r1);
                bE = _mm_srai_epi32(_mm_add_epi32(bE, rndq1), r1);
                bH = _mm_srai_epi32(_mm_add_epi32(bH, rndq1), r1);
            } else {
                /* phase-0 V: window row r+3 == W[3]; row r+4 == W[4];
                 * (128*x+rnd1)>>r1 per column, sign-extended to int32 */
                __m128i x = W[3];
                __m128i xl = _mm_srai_epi32(_mm_unpacklo_epi16(x, x), 16);
                __m128i xh = _mm_srai_epi32(_mm_unpackhi_epi16(x, x), 16);
                aE = _mm_srai_epi32(
                    _mm_add_epi32(_mm_slli_epi32(xl, 7), rndq1), r1);
                aH = _mm_srai_epi32(
                    _mm_add_epi32(_mm_slli_epi32(xh, 7), rndq1), r1);
                __m128i y = W[4];
                __m128i yl = _mm_srai_epi32(_mm_unpacklo_epi16(y, y), 16);
                __m128i yh = _mm_srai_epi32(_mm_unpackhi_epi16(y, y), 16);
                bE = _mm_srai_epi32(
                    _mm_add_epi32(_mm_slli_epi32(yl, 7), rndq1), r1);
                bH = _mm_srai_epi32(
                    _mm_add_epi32(_mm_slli_epi32(yh, 7), rndq1), r1);
            }
            __m128i pa = _mm_packs_epi32(aE, aH);
            __m128i pb = _mm_packs_epi32(bE, bH);
            if (dst8) {
                __m128i ba = _mm_packus_epi16(pa, pa);
                __m128i bb = _mm_packus_epi16(pb, pb);
                if (w == 8) {
                    _mm_storel_epi64(
                        (__m128i *)(dst8 + (size_t)r * dst8Stride), ba);
                    _mm_storel_epi64(
                        (__m128i *)(dst8 + (size_t)(r + 1) * dst8Stride), bb);
                } else {
                    *(uint32_t *)(dst8 + (size_t)r * dst8Stride) =
                        (uint32_t)_mm_cvtsi128_si32(ba);
                    *(uint32_t *)(dst8 + (size_t)(r + 1) * dst8Stride) =
                        (uint32_t)_mm_cvtsi128_si32(bb);
                }
            } else if (w == 8) {
                _mm_storeu_si128(
                    (__m128i *)(pred + (size_t)r * predStride), pa);
                _mm_storeu_si128(
                    (__m128i *)(pred + (size_t)(r + 1) * predStride), pb);
            } else {
                _mm_storel_epi64(
                    (__m128i *)(pred + (size_t)r * predStride), pa);
                _mm_storel_epi64(
                    (__m128i *)(pred + (size_t)(r + 1) * predStride), pb);
            }
            W[0] = W[2]; W[1] = W[3]; W[2] = W[4]; W[3] = W[5];
            W[4] = W[6]; W[5] = W[7]; W[6] = W[8]; W[7] = W[9];
            /* v1.0.4-reship A/B: the runway prefetches were tried
             * CUT (store-port uop theory) and the min/p25 A/B could
             * not separate it from sandbox noise at the 1% level;
             * per the standing rule the original runway stays. */
            {
                const uint8_t *pf = src + (size_t)(r + 16) * srcStride;
                _mm_prefetch((const char *)pf, _MM_HINT_T0);
                _mm_prefetch((const char *)(pf + w + 6), _MM_HINT_T0);
                const uint8_t *pf2 = src + (size_t)(r + 17) * srcStride;
                _mm_prefetch((const char *)pf2, _MM_HINT_T0);
                _mm_prefetch((const char *)(pf2 + w + 6), _MM_HINT_T0);
            }
        }
        for (; r < h; r++) {
            __m128i aE, aH;
            if (fv) {
                aE = zero;
                aH = zero;
                for (int tp = 0; tp < 4; tp++) {
                    __m128i e = _mm_unpacklo_epi16(W[2 * tp], W[2 * tp + 1]);
                    __m128i hh = _mm_unpackhi_epi16(W[2 * tp], W[2 * tp + 1]);
                    aE = _mm_add_epi32(aE, _mm_madd_epi16(e, vq[tp]));
                    aH = _mm_add_epi32(aH, _mm_madd_epi16(hh, vq[tp]));
                }
                aE = _mm_srai_epi32(_mm_add_epi32(aE, rndq1), r1);
                aH = _mm_srai_epi32(_mm_add_epi32(aH, rndq1), r1);
            } else {
                /* phase-0 V: window row r+3 == W[3]; (128*x+rnd1)>>r1
                 * per column, sign-extended to int32 (the shift is
                 * applied here; no double-shift below). */
                __m128i x = W[3];
                __m128i xl = _mm_srai_epi32(_mm_unpacklo_epi16(x, x), 16);
                __m128i xh = _mm_srai_epi32(_mm_unpackhi_epi16(x, x), 16);
                aE = _mm_srai_epi32(
                    _mm_add_epi32(_mm_slli_epi32(xl, 7), rndq1), r1);
                aH = _mm_srai_epi32(
                    _mm_add_epi32(_mm_slli_epi32(xh, 7), rndq1), r1);
            }
            __m128i p = _mm_packs_epi32(aE, aH);
            if (dst8) {
                __m128i b = _mm_packus_epi16(p, p);
                if (w == 8)
                    _mm_storel_epi64(
                        (__m128i *)(dst8 + (size_t)r * dst8Stride), b);
                else
                    *(uint32_t *)(dst8 + (size_t)r * dst8Stride) =
                        (uint32_t)_mm_cvtsi128_si32(b);
            } else if (w == 8) {
                _mm_storeu_si128((__m128i *)(pred + (size_t)r * predStride), p);
            } else {
                _mm_storel_epi64((__m128i *)(pred + (size_t)r * predStride), p);
            }
            if (r + 1 < h) {
                W[0] = W[1]; W[1] = W[2]; W[2] = W[3]; W[3] = W[4];
                W[4] = W[5]; W[5] = W[6]; W[6] = W[7];
                const uint8_t *p2 = src + (size_t)(r + 8) * srcStride;
                W[7] = fh ? mc_fh_small(p2, hq, rndq0, r0)
                          : mc_fh0_small(p2 + 3, rnd0_16, r0);
                /* row r+16: runway (two window depths out; for short
                 * blocks it stages the vertical neighbour's top rows
                 * instead -- useful either way, dropped if cached). */
                {
                    const uint8_t *pf = src + (size_t)(r + 16) * srcStride;
                    _mm_prefetch((const char *)pf, _MM_HINT_T0);
                    _mm_prefetch((const char *)(pf + w + 6), _MM_HINT_T0);
                }
            }
        }
    } else {
        /* w == 16 */
        __m256i hp[4], vp[4];
        __m128i rnd0_16 = _mm_set1_epi16((short)rnd0);
        for (int tp = 0; tp < 4; tp++) {
            if (fh) {
                uint32_t k = ((uint32_t)(uint16_t)fh[2 * tp + 1] << 16) |
                             (uint16_t)fh[2 * tp];
                hp[tp] = _mm256_set1_epi32((int)k);
            }
            if (fv) {
                uint32_t k = ((uint32_t)(uint16_t)fv[2 * tp + 1] << 16) |
                             (uint16_t)fv[2 * tp];
                vp[tp] = _mm256_set1_epi32((int)k);
            }
        }
        const __m256i rndq0 = _mm256_set1_epi32(rnd0);
        const __m256i rndq1 = _mm256_set1_epi32(rnd1);
        const __m256i zero = _mm256_setzero_si256();
        __m256i W[10];
        if (fh)
            for (int i = 0; i < 8; i++)
                W[i] = mc_fh_w16(src + (size_t)i * srcStride, hp, rndq0, r0);
        else
            for (int i = 0; i < 8; i++)
                W[i] = mc_fh0_w16(src + (size_t)i * srcStride + 3, rnd0_16, r0);

        /* source-row prefetch: stage window rows 8..15 (the
         * W[7] producer's next loads) while the V pass consumes the
         * primed window. Two addresses cover the <= 2 cache lines of
         * the w+7-byte H window (any span <= 121B crosses at most one
         * 64B line boundary). PREFETCHh is a hint: never faults, no
         * ordering or value effects -- bit-exactness is free. */
        for (int i = 8; i < 16; i++) {
            const uint8_t *pf = src + (size_t)i * srcStride;
            _mm_prefetch((const char *)pf, _MM_HINT_T0);
            _mm_prefetch((const char *)(pf + w + 6), _MM_HINT_T0);
        }
        int r = 0;
        /* two output rows per iteration (see the w=4/8 arm's
         * note -- same ILP/rotation argument, same pair identity,
         * 256-bit lanes). */
        for (; r + 1 < h; r += 2) {
            const uint8_t *p8 = src + (size_t)(r + 8) * srcStride;
            const uint8_t *p9 = src + (size_t)(r + 9) * srcStride;
            W[8] = fh ? mc_fh_w16(p8, hp, rndq0, r0)
                      : mc_fh0_w16(p8 + 3, rnd0_16, r0);
            if (r + 2 < h)
                W[9] = fh ? mc_fh_w16(p9, hp, rndq0, r0)
                          : mc_fh0_w16(p9 + 3, rnd0_16, r0);
            else
                W[9] = zero;   /* never read (loop exits after rotate) */
            __m256i aE, aH, bE, bH;
            if (fv) {
                aE = zero; aH = zero; bE = zero; bH = zero;
                for (int tp = 0; tp < 4; tp++) {
                    __m256i e0 =
                        _mm256_unpacklo_epi16(W[2 * tp], W[2 * tp + 1]);
                    __m256i h0 =
                        _mm256_unpackhi_epi16(W[2 * tp], W[2 * tp + 1]);
                    aE = _mm256_add_epi32(aE, _mm256_madd_epi16(e0, vp[tp]));
                    aH = _mm256_add_epi32(aH, _mm256_madd_epi16(h0, vp[tp]));
                    __m256i e1 =
                        _mm256_unpacklo_epi16(W[2 * tp + 1], W[2 * tp + 2]);
                    __m256i h1 =
                        _mm256_unpackhi_epi16(W[2 * tp + 1], W[2 * tp + 2]);
                    bE = _mm256_add_epi32(bE, _mm256_madd_epi16(e1, vp[tp]));
                    bH = _mm256_add_epi32(bH, _mm256_madd_epi16(h1, vp[tp]));
                }
                aE = _mm256_srai_epi32(_mm256_add_epi32(aE, rndq1), r1);
                aH = _mm256_srai_epi32(_mm256_add_epi32(aH, rndq1), r1);
                bE = _mm256_srai_epi32(_mm256_add_epi32(bE, rndq1), r1);
                bH = _mm256_srai_epi32(_mm256_add_epi32(bH, rndq1), r1);
            } else {
                /* phase-0 V: window row r+3 == W[3]; row r+4 == W[4] */
                __m256i x = W[3];
                __m256i xl = _mm256_srai_epi32(
                    _mm256_unpacklo_epi16(x, x), 16);
                __m256i xh = _mm256_srai_epi32(
                    _mm256_unpackhi_epi16(x, x), 16);
                aE = _mm256_srai_epi32(
                    _mm256_add_epi32(_mm256_slli_epi32(xl, 7), rndq1), r1);
                aH = _mm256_srai_epi32(
                    _mm256_add_epi32(_mm256_slli_epi32(xh, 7), rndq1), r1);
                __m256i y = W[4];
                __m256i yl = _mm256_srai_epi32(
                    _mm256_unpacklo_epi16(y, y), 16);
                __m256i yh = _mm256_srai_epi32(
                    _mm256_unpackhi_epi16(y, y), 16);
                bE = _mm256_srai_epi32(
                    _mm256_add_epi32(_mm256_slli_epi32(yl, 7), rndq1), r1);
                bH = _mm256_srai_epi32(
                    _mm256_add_epi32(_mm256_slli_epi32(yh, 7), rndq1), r1);
            }
            __m256i pa = _mm256_packs_epi32(aE, aH);
            __m256i pb = _mm256_packs_epi32(bE, bH);
            if (dst8) {
                __m256i ba = _mm256_permute4x64_epi64(
                    _mm256_packus_epi16(pa, pa), 0xD8);
                __m256i bb = _mm256_permute4x64_epi64(
                    _mm256_packus_epi16(pb, pb), 0xD8);
                _mm_storeu_si128(
                    (__m128i *)(dst8 + (size_t)r * dst8Stride),
                    _mm256_castsi256_si128(ba));
                _mm_storeu_si128(
                    (__m128i *)(dst8 + (size_t)(r + 1) * dst8Stride),
                    _mm256_castsi256_si128(bb));
            } else {
                _mm256_storeu_si256(
                    (__m256i *)(pred + (size_t)r * predStride), pa);
                _mm256_storeu_si256(
                    (__m256i *)(pred + (size_t)(r + 1) * predStride), pb);
            }
            W[0] = W[2]; W[1] = W[3]; W[2] = W[4]; W[3] = W[5];
            W[4] = W[6]; W[5] = W[7]; W[6] = W[8]; W[7] = W[9];
            /* v1.0.4-reship A/B: tried cut, kept original (see the
             * w=4/8 arm's note). */
            {
                const uint8_t *pf = src + (size_t)(r + 16) * srcStride;
                _mm_prefetch((const char *)pf, _MM_HINT_T0);
                _mm_prefetch((const char *)(pf + w + 6), _MM_HINT_T0);
                const uint8_t *pf2 = src + (size_t)(r + 17) * srcStride;
                _mm_prefetch((const char *)pf2, _MM_HINT_T0);
                _mm_prefetch((const char *)(pf2 + w + 6), _MM_HINT_T0);
            }
        }
        for (; r < h; r++) {
            __m256i aE, aH;
            if (fv) {
                aE = zero;
                aH = zero;
                for (int tp = 0; tp < 4; tp++) {
                    __m256i e =
                        _mm256_unpacklo_epi16(W[2 * tp], W[2 * tp + 1]);
                    __m256i hh =
                        _mm256_unpackhi_epi16(W[2 * tp], W[2 * tp + 1]);
                    aE = _mm256_add_epi32(aE, _mm256_madd_epi16(e, vp[tp]));
                    aH = _mm256_add_epi32(aH, _mm256_madd_epi16(hh, vp[tp]));
                }
                aE = _mm256_srai_epi32(_mm256_add_epi32(aE, rndq1), r1);
                aH = _mm256_srai_epi32(_mm256_add_epi32(aH, rndq1), r1);
            } else {
                __m256i x = W[3];
                __m256i xl = _mm256_srai_epi32(
                    _mm256_unpacklo_epi16(x, x), 16);
                __m256i xh = _mm256_srai_epi32(
                    _mm256_unpackhi_epi16(x, x), 16);
                aE = _mm256_srai_epi32(
                    _mm256_add_epi32(_mm256_slli_epi32(xl, 7), rndq1), r1);
                aH = _mm256_srai_epi32(
                    _mm256_add_epi32(_mm256_slli_epi32(xh, 7), rndq1), r1);
            }
            __m256i p = _mm256_packs_epi32(aE, aH);   /* cols 0-15 in order */
            if (dst8) {
                __m256i b = _mm256_permute4x64_epi64(
                    _mm256_packus_epi16(p, p), 0xD8);
                _mm_storeu_si128(
                    (__m128i *)(dst8 + (size_t)r * dst8Stride),
                    _mm256_castsi256_si128(b));
            } else {
                _mm256_storeu_si256(
                    (__m256i *)(pred + (size_t)r * predStride), p);
            }
            if (r + 1 < h) {
                W[0] = W[1]; W[1] = W[2]; W[2] = W[3]; W[3] = W[4];
                W[4] = W[5]; W[5] = W[6]; W[6] = W[7];
                const uint8_t *p2 = src + (size_t)(r + 8) * srcStride;
                W[7] = fh ? mc_fh_w16(p2, hp, rndq0, r0)
                          : mc_fh0_w16(p2 + 3, rnd0_16, r0);
                /* row r+16 runway (see the w=4/8 arm). */
                {
                    const uint8_t *pf = src + (size_t)(r + 16) * srcStride;
                    _mm_prefetch((const char *)pf, _MM_HINT_T0);
                    _mm_prefetch((const char *)(pf + w + 6), _MM_HINT_T0);
                }
            }
        }
    }
}

/* ==================== AVX-512 32-column fused MC =================
 * zmm twin of the w=16 fused arm, called as 32-col strips for the
 * w in {32, 64} blocks (the strips path's 16-col strip count halves).
 * Same value discipline, one lane pair wider:
 *
 * H row (mc_fh_w32): the four 128-bit lanes of Z each hold one
 * 16-byte window slice -- L0 = p[0..15] (outputs 0..7's window),
 * L1 = p[8..23] (outputs 8..15), L2 = p[16..31] (outputs 16..23),
 * L3 = p[24..39] (outputs 24..31) -- exactly the overlapping-
 * slice arrangement one lane pair wider. The per-lane vpshufb mask
 * (mc_h32_mask) is byte-identical to mc_h16_mask's, so u's lanes are
 * the same tap-pair interleaves the ymm builder computes, for the
 * same window bytes; unpacklo/hi_epi8 + madd_epi16 then produce the
 * same tap-pair partial dots in int32 (exact), accumulated over the
 * same four tap pairs with the same (aE, aH) split:
 *   aE = outputs {0-3, 8-11, 16-19, 24-27}, aH = {4-7, 12-15, ...}.
 * _mm512_packs_epi32 pairs (aE, aH) WITHIN each lane -- lane k
 * becomes [aE.k | aH.k] = outputs 4k..4k+7 in natural order, so the
 * 32 int16 outputs come out in order with NO permute (the ymm arm's
 * final packs has the same per-lane argument).
 *
 * V row: per tap pair, vpunpcklwd/hwd interleave (W[2tp], W[2tp+1])
 * per lane so column c's two window rows sit adjacent; madd pairs
 * them with the SAME (fv[2tp], fv[2tp+1]) broadcast. Partial dots
 * accumulate in int32 exactly as the ymm arm does, same aE/aH
 * column pattern, same single (s + rnd1) >> r1, same packs.
 *
 * PHASE-ZERO arms mirror the ymm arms exactly:
 *   - H: (128*src + rnd0) >> r0 elementwise in int16 (domain: 128*u8
 *     + rnd0 <= 32640+256 < 32768; result <= 4092) via one 32-byte
 *     load + vpmovzxbw -- the same load offset (row + 3, tap 3 the
 *     only live tap) and the same adds/shifts as mc_fh0_w16.
 *   - V: sign-extend W[r+3] to int32 (unpack(x,x) + srai 16 per
 *     lane), (128*x + rnd1) >> r1, packs -- the same ops as the ymm
 *     fv==NULL arm, whose zero-tap proof is in-tree above.
 *
 * Stores: pred rows are exact-width 512-bit stores (32 int16). dst8
 * rows use vpmovuswb (unsigned saturation [0,255], the same clamp
 * the ymm packus+permute applies) into one 32-byte store.
 * Every per-output op sequence is value-identical to the shipped
 * ymm strip pair; only the vector width and lane layout differ. */

__attribute__((target("avx512f,avx512bw"), always_inline))
static inline __m512i
mc_fh_w32(const uint8_t *p, const __m512i hp[4], __m512i rnd0, int sh) {
    const __m512i zero = _mm512_setzero_si512();
    __m128i A = _mm_loadu_si128((const __m128i *)p);
    __m128i B = _mm_loadu_si128((const __m128i *)(p + 8));
    __m128i C = _mm_loadu_si128((const __m128i *)(p + 16));
    __m128i D = _mm_loadu_si128((const __m128i *)(p + 24));
    __m256i lo = _mm256_inserti128_si256(
        _mm256_castsi128_si256(A), B, 1);
    __m256i hi = _mm256_inserti128_si256(
        _mm256_castsi128_si256(C), D, 1);
    __m512i Z = _mm512_inserti64x4(_mm512_castsi256_si512(lo), hi, 1);
    __m512i aE = zero, aH = zero;
    for (int tp = 0; tp < 4; tp++) {
        __m512i u = _mm512_shuffle_epi8(
            Z, _mm512_load_si512((const __m512i *)mc_h32_mask[tp]));
        __m512i dLo = _mm512_unpacklo_epi8(u, zero);
        __m512i dHi = _mm512_unpackhi_epi8(u, zero);
        aE = _mm512_add_epi32(aE, _mm512_madd_epi16(dLo, hp[tp]));
        aH = _mm512_add_epi32(aH, _mm512_madd_epi16(dHi, hp[tp]));
    }
    aE = _mm512_srai_epi32(_mm512_add_epi32(aE, rnd0), sh);
    aH = _mm512_srai_epi32(_mm512_add_epi32(aH, rnd0), sh);
    return _mm512_packs_epi32(aE, aH);
}

__attribute__((target("avx512f,avx512bw"), always_inline))
static inline __m512i
mc_fh0_w32(const uint8_t *p, __m512i rnd0_16, int sh) {
    __m256i s = _mm256_loadu_si256((const __m256i *)p);
    __m512i x = _mm512_cvtepu8_epi16(s);
    x = _mm512_add_epi16(_mm512_slli_epi16(x, 7), rnd0_16);
    return _mm512_srai_epi16(x, sh);
}

__attribute__((target("avx512f,avx512bw"), noinline))
static void mc_fused_avx512(const uint8_t *src, int srcStride, int h,
                            const int16_t *fh, const int16_t *fv,
                            int r0, int rnd0, int r1, int rnd1,
                            uint8_t *dst8, int dst8Stride,
                            int16_t *pred, int predStride) {
    __m512i hp[4], vp[4];
    __m512i rnd0_16 = _mm512_set1_epi16((short)rnd0);
    for (int tp = 0; tp < 4; tp++) {
        if (fh) {
            uint32_t k = ((uint32_t)(uint16_t)fh[2 * tp + 1] << 16) |
                         (uint16_t)fh[2 * tp];
            hp[tp] = _mm512_set1_epi32((int)k);
        }
        if (fv) {
            uint32_t k = ((uint32_t)(uint16_t)fv[2 * tp + 1] << 16) |
                         (uint16_t)fv[2 * tp];
            vp[tp] = _mm512_set1_epi32((int)k);
        }
    }
    const __m512i rndq0 = _mm512_set1_epi32(rnd0);
    const __m512i rndq1 = _mm512_set1_epi32(rnd1);
    const __m512i zero = _mm512_setzero_si512();
    __m512i W[10];
    if (fh)
        for (int i = 0; i < 8; i++)
            W[i] = mc_fh_w32(src + (size_t)i * srcStride, hp, rndq0, r0);
    else
        for (int i = 0; i < 8; i++)
            W[i] = mc_fh0_w32(src + (size_t)i * srcStride + 3, rnd0_16, r0);

    /* source-row prefetch (see the ymm arm): stage window rows
     * 8..15 while the V pass consumes the primed window. A 39-byte
     * H window spans at most two 64B lines, so two addresses cover
     * it; a hint, never faults, no value effects. */
    for (int i = 8; i < 16; i++) {
        const uint8_t *pf = src + (size_t)i * srcStride;
        _mm_prefetch((const char *)pf, _MM_HINT_T0);
        _mm_prefetch((const char *)(pf + 32 + 6), _MM_HINT_T0);
    }
    int r = 0;
    /* two-rows-per-iteration (see the ymm arm): the two V
     * passes are independent accumulator chains; row r pairs
     * (W0,W1)(W2,W3)(W4,W5)(W6,W7), row r+1 pairs (W1,W2)(W3,W4)
     * (W5,W6)(W7,W8) -- exactly the pair sets the sequential loop
     * forms at iterations r and r+1, so every op per output row is
     * the identical sequence on identical values. */
    for (; r + 1 < h; r += 2) {
        const uint8_t *p8 = src + (size_t)(r + 8) * srcStride;
        const uint8_t *p9 = src + (size_t)(r + 9) * srcStride;
        W[8] = fh ? mc_fh_w32(p8, hp, rndq0, r0)
                  : mc_fh0_w32(p8 + 3, rnd0_16, r0);
        if (r + 2 < h)
            W[9] = fh ? mc_fh_w32(p9, hp, rndq0, r0)
                      : mc_fh0_w32(p9 + 3, rnd0_16, r0);
        else
            W[9] = zero;   /* never read (loop exits after rotate) */
        __m512i aE, aH, bE, bH;
        if (fv) {
            aE = zero; aH = zero; bE = zero; bH = zero;
            for (int tp = 0; tp < 4; tp++) {
                __m512i e0 =
                    _mm512_unpacklo_epi16(W[2 * tp], W[2 * tp + 1]);
                __m512i h0 =
                    _mm512_unpackhi_epi16(W[2 * tp], W[2 * tp + 1]);
                aE = _mm512_add_epi32(aE, _mm512_madd_epi16(e0, vp[tp]));
                aH = _mm512_add_epi32(aH, _mm512_madd_epi16(h0, vp[tp]));
                __m512i e1 =
                    _mm512_unpacklo_epi16(W[2 * tp + 1], W[2 * tp + 2]);
                __m512i h1 =
                    _mm512_unpackhi_epi16(W[2 * tp + 1], W[2 * tp + 2]);
                bE = _mm512_add_epi32(bE, _mm512_madd_epi16(e1, vp[tp]));
                bH = _mm512_add_epi32(bH, _mm512_madd_epi16(h1, vp[tp]));
            }
            aE = _mm512_srai_epi32(_mm512_add_epi32(aE, rndq1), r1);
            aH = _mm512_srai_epi32(_mm512_add_epi32(aH, rndq1), r1);
            bE = _mm512_srai_epi32(_mm512_add_epi32(bE, rndq1), r1);
            bH = _mm512_srai_epi32(_mm512_add_epi32(bH, rndq1), r1);
        } else {
            /* phase-0 V: window row r+3 == W[3]; row r+4 == W[4] */
            __m512i x = W[3];
            __m512i xl = _mm512_srai_epi32(
                _mm512_unpacklo_epi16(x, x), 16);
            __m512i xh = _mm512_srai_epi32(
                _mm512_unpackhi_epi16(x, x), 16);
            aE = _mm512_srai_epi32(
                _mm512_add_epi32(_mm512_slli_epi32(xl, 7), rndq1), r1);
            aH = _mm512_srai_epi32(
                _mm512_add_epi32(_mm512_slli_epi32(xh, 7), rndq1), r1);
            __m512i y = W[4];
            __m512i yl = _mm512_srai_epi32(
                _mm512_unpacklo_epi16(y, y), 16);
            __m512i yh = _mm512_srai_epi32(
                _mm512_unpackhi_epi16(y, y), 16);
            bE = _mm512_srai_epi32(
                _mm512_add_epi32(_mm512_slli_epi32(yl, 7), rndq1), r1);
            bH = _mm512_srai_epi32(
                _mm512_add_epi32(_mm512_slli_epi32(yh, 7), rndq1), r1);
        }
        __m512i pa = _mm512_packs_epi32(aE, aH);
        __m512i pb = _mm512_packs_epi32(bE, bH);
        if (dst8) {
            const __m512i v255 = _mm512_set1_epi16(255);
            const __m512i v0 = _mm512_setzero_si512();
            /* signed [0,255] clamp + truncate == packus_epi16's signed
             * saturation (vpmovuswb is UNSIGNED and would clamp negatives
             * to 255 -- wrong; the in-tree xcheck caught it). */
            _mm256_storeu_si256(
                (__m256i *)(dst8 + (size_t)r * dst8Stride),
                _mm512_cvtepi16_epi8(_mm512_max_epi16(
                    _mm512_min_epi16(pa, v255), v0)));
            _mm256_storeu_si256(
                (__m256i *)(dst8 + (size_t)(r + 1) * dst8Stride),
                _mm512_cvtepi16_epi8(_mm512_max_epi16(
                    _mm512_min_epi16(pb, v255), v0)));
        } else {
            _mm512_storeu_si512(
                (__m512i *)(pred + (size_t)r * predStride), pa);
            _mm512_storeu_si512(
                (__m512i *)(pred + (size_t)(r + 1) * predStride), pb);
        }
        W[0] = W[2]; W[1] = W[3]; W[2] = W[4]; W[3] = W[5];
        W[4] = W[6]; W[5] = W[7]; W[6] = W[8]; W[7] = W[9];
        /* runway (see the ymm arm) */
        const uint8_t *pf = src + (size_t)(r + 16) * srcStride;
        _mm_prefetch((const char *)pf, _MM_HINT_T0);
        _mm_prefetch((const char *)(pf + 32 + 6), _MM_HINT_T0);
        const uint8_t *pf2 = src + (size_t)(r + 17) * srcStride;
        _mm_prefetch((const char *)pf2, _MM_HINT_T0);
        _mm_prefetch((const char *)(pf2 + 32 + 6), _MM_HINT_T0);
    }
    for (; r < h; r++) {
        __m512i aE, aH;
        if (fv) {
            aE = zero;
            aH = zero;
            for (int tp = 0; tp < 4; tp++) {
                __m512i e =
                    _mm512_unpacklo_epi16(W[2 * tp], W[2 * tp + 1]);
                __m512i hh =
                    _mm512_unpackhi_epi16(W[2 * tp], W[2 * tp + 1]);
                aE = _mm512_add_epi32(aE, _mm512_madd_epi16(e, vp[tp]));
                aH = _mm512_add_epi32(aH, _mm512_madd_epi16(hh, vp[tp]));
            }
            aE = _mm512_srai_epi32(_mm512_add_epi32(aE, rndq1), r1);
            aH = _mm512_srai_epi32(_mm512_add_epi32(aH, rndq1), r1);
        } else {
            __m512i x = W[3];
            __m512i xl = _mm512_srai_epi32(
                _mm512_unpacklo_epi16(x, x), 16);
            __m512i xh = _mm512_srai_epi32(
                _mm512_unpackhi_epi16(x, x), 16);
            aE = _mm512_srai_epi32(
                _mm512_add_epi32(_mm512_slli_epi32(xl, 7), rndq1), r1);
            aH = _mm512_srai_epi32(
                _mm512_add_epi32(_mm512_slli_epi32(xh, 7), rndq1), r1);
        }
        __m512i p = _mm512_packs_epi32(aE, aH);   /* cols 0-31 in order */
        if (dst8) {
            const __m512i v255 = _mm512_set1_epi16(255);
            _mm256_storeu_si256(
                (__m256i *)(dst8 + (size_t)r * dst8Stride),
                _mm512_cvtepi16_epi8(_mm512_max_epi16(
                    _mm512_min_epi16(p, v255), _mm512_setzero_si512())));
        } else {
            _mm512_storeu_si512(
                (__m512i *)(pred + (size_t)r * predStride), p);
        }
        if (r + 1 < h) {
            W[0] = W[1]; W[1] = W[2]; W[2] = W[3]; W[3] = W[4];
            W[4] = W[5]; W[5] = W[6]; W[6] = W[7];
            const uint8_t *p2 = src + (size_t)(r + 8) * srcStride;
            W[7] = fh ? mc_fh_w32(p2, hp, rndq0, r0)
                      : mc_fh0_w32(p2 + 3, rnd0_16, r0);

            const uint8_t *pf = src + (size_t)(r + 16) * srcStride;
            _mm_prefetch((const char *)pf, _MM_HINT_T0);
            _mm_prefetch((const char *)(pf + 32 + 6), _MM_HINT_T0);
        }
    }
}

/* ==================== WIDE fused single-pass MC =================
 * w in {32, 64} (any h <= 64): the two remaining widths that still
 * round-trip through the static `intermediate` scratch. A register
 * window is impossible at these widths (32/64 int16 per H row), so
 * the H rows live in an 8-deep CIRCULAR STACK WINDOW (8 x 64 int16
 * = 1 KB, L1-resident) and the V pass consumes them in place.
 *
 * BIT-EXACTNESS: every per-output op sequence is IDENTICAL to the
 * two-pass kernels it replaces --
 *   - 8-tap H row per 16-col chunk == mc_fh_w16 / mc_fh0_w16 (the
 *     exact same inline builders the shipped w=16 fused arm calls,
 *     one call per 16-col chunk; the w>=16 arm of
 *     mc_horiz_rows_avx2 uses the same load/unpack/madd grouping,
 *     so the chunked values equal the unchunked row values).
 *   - 8-tap V row per 16-col chunk == mc_vert_rows_avx2's w>=16 arm:
 *     same loadu pairs of window rows (r+2tp, r+2tp+1), same
 *     unpacklo/hi_epi16, same madd/add/srai/packs, same dst8
 *     packus+permute4x64(0xD8)+128-bit store and pred 256-bit
 *     store. Only the ROW ADDRESSES differ (circular window slots
 *     instead of sequential scratch rows); the values in them are
 *     identical by the H argument above.
 *   - PHASE-ZERO V arm (fv == NULL) == the shipped w=16 fused
 *     fv==NULL arm, applied per 16-col chunk: sign-extend W[r+3]
 *     to int32, (128*x + rnd1) >> r1 -- value-equal to px_pv0_rows
 *     and to the 8-tap form with taps {0,0,0,128,0,0,0,0} (the
 *     in-tree phase-0 proof; zero taps contribute 0 regardless).
 *   - EDGE blocks: mc_preclamp_window (same builder the shipped
 *     fused edge path uses; window w up to 64+7) then the same
 *     interior kernel -- identical to the scalar edge path's
 *     per-tap clamping by the position-determined-clamp argument.
 * Window rows are produced exactly once (h+7 total) in the same
 * order as the two-pass H; outputs in raster order, exact-width
 * stores only (2/4 x 256-bit per row). */
static int mc_fuse_wide_ok(void) {
    static _Thread_local int cached = -1;
    if (cached < 0) {
        cached = mc_fuse_ok() ? 1 : 0;
        const char *e = getenv("BRAN_MCFUSE_WIDE");
        if (cached && e && *e && !strcmp(e, "0")) cached = 0;
    }
    return cached;
}

/* /strips-of-16 twin probe (BRAN_NO_MCSTRIPS=1 keeps the
 * circular-window wide kernel). */
static int mc_strips_ok(void) {
    static _Thread_local int cached = -1;
    if (cached < 0) {
        cached = mc_fuse_wide_ok() ? 1 : 0;
        const char *e = getenv("BRAN_NO_MCSTRIPS");
        if (cached && e && *e && !strcmp(e, "0")) cached = 0;
    }
    return cached;
}

/* AVX-512 32-column strip dispatch (BRAN_NO_MC512=1 keeps the
 * 16-column ymm strips -- the path non-AVX512 CPUs take, and the A/B
 * twin gate for this kernel). Same lazy-init contract as the knobs
 * above: every writer stores the same value. */
static int mc_fuse512_ok(void) {
    static _Thread_local int cached = -1;
    if (cached < 0) {
        cached = (__builtin_cpu_supports("avx512f") &&
                  __builtin_cpu_supports("avx512bw")) ? 1 : 0;
        if (cached && getenv && getenv("BRAN_NO_MC512")) cached = 0;
    }
    return cached;
}

__attribute__((target("avx2"), noinline))
static void mc_fused_wide_avx2(const uint8_t *src, int srcStride, int w, int h,
                               const int16_t *fh, const int16_t *fv,
                               int r0, int rnd0, int r1, int rnd1,
                               uint8_t *dst8, int dst8Stride, int16_t *pred) {
    /* circular window: slot (row & 7); 64 int16 per row + 8 slack */
    int16_t win[8][64 + 8];
    __m256i hp[4], vp[4];
    __m128i rnd0_16 = _mm_set1_epi16((short)rnd0);
    for (int tp = 0; tp < 4; tp++) {
        if (fh) {
            uint32_t k = ((uint32_t)(uint16_t)fh[2 * tp + 1] << 16) |
                         (uint16_t)fh[2 * tp];
            hp[tp] = _mm256_set1_epi32((int)k);
        }
        if (fv) {
            uint32_t k = ((uint32_t)(uint16_t)fv[2 * tp + 1] << 16) |
                         (uint16_t)fv[2 * tp];
            vp[tp] = _mm256_set1_epi32((int)k);
        }
    }
    const __m256i rndq0 = _mm256_set1_epi32(rnd0);
    const __m256i rndq1 = _mm256_set1_epi32(rnd1);
    /* build one H window row into its circular slot (16-col chunks) */
    #define MCFW_HROW(row, slot)                                          \
    do {                                                                  \
        const uint8_t *p_ = src + (size_t)(row) * srcStride;              \
        for (int c_ = 0; c_ < w; c_ += 16) {                              \
            __m256i v_ = fh ? mc_fh_w16(p_ + c_, hp, rndq0, r0)           \
                            : mc_fh0_w16(p_ + c_ + 3, rnd0_16, r0);       \
            _mm256_storeu_si256((__m256i *)&win[slot][c_], v_);           \
        }                                                                 \
    } while (0)

    for (int i = 0; i < 8; i++) MCFW_HROW(i, i);

    /* source-row prefetch: stage window rows 8..15 (the
     * W[7] producer's next loads) while the V pass consumes the
     * primed window. Two addresses cover the <= 2 cache lines of
     * the w+7-byte H window (any span <= 121B crosses at most one
     * 64B line boundary). PREFETCHh is a hint: never faults, no
     * ordering or value effects -- bit-exactness is free. */
    for (int i = 8; i < 16; i++) {
        const uint8_t *pf = src + (size_t)i * srcStride;
        _mm_prefetch((const char *)pf, _MM_HINT_T0);
        _mm_prefetch((const char *)(pf + w + 6), _MM_HINT_T0);
    }
    for (int r = 0; r < h; r++) {
        int s0 = r & 7;   /* slot of window row r */
        for (int c = 0; c < w; c += 16) {
            __m256i aE, aH;
            if (fv) {
                aE = _mm256_setzero_si256();
                aH = _mm256_setzero_si256();
                for (int tp = 0; tp < 4; tp++) {
                    __m256i rt = _mm256_loadu_si256(
                        (const __m256i *)&win[(s0 + 2 * tp) & 7][c]);
                    __m256i rt1 = _mm256_loadu_si256(
                        (const __m256i *)&win[(s0 + 2 * tp + 1) & 7][c]);
                    __m256i e = _mm256_unpacklo_epi16(rt, rt1);
                    __m256i hh = _mm256_unpackhi_epi16(rt, rt1);
                    aE = _mm256_add_epi32(aE, _mm256_madd_epi16(e, vp[tp]));
                    aH = _mm256_add_epi32(aH, _mm256_madd_epi16(hh, vp[tp]));
                }
                aE = _mm256_srai_epi32(_mm256_add_epi32(aE, rndq1), r1);
                aH = _mm256_srai_epi32(_mm256_add_epi32(aH, rndq1), r1);
            } else {
                /* phase-0 V: window row r+3 alone, sign-extended */
                __m256i x = _mm256_loadu_si256(
                    (const __m256i *)&win[(s0 + 3) & 7][c]);
                __m256i xl = _mm256_srai_epi32(
                    _mm256_unpacklo_epi16(x, x), 16);
                __m256i xh = _mm256_srai_epi32(
                    _mm256_unpackhi_epi16(x, x), 16);
                aE = _mm256_srai_epi32(
                    _mm256_add_epi32(_mm256_slli_epi32(xl, 7), rndq1), r1);
                aH = _mm256_srai_epi32(
                    _mm256_add_epi32(_mm256_slli_epi32(xh, 7), rndq1), r1);
            }
            __m256i p = _mm256_packs_epi32(aE, aH);   /* cols 0-15 in order */
            if (dst8) {
                __m256i b = _mm256_permute4x64_epi64(
                    _mm256_packus_epi16(p, p), 0xD8);
                _mm_storeu_si128((__m128i *)(dst8 + (size_t)r * dst8Stride + c),
                                 _mm256_castsi256_si128(b));
            } else {
                _mm256_storeu_si256((__m256i *)(pred + (size_t)r * w + c), p);
            }
        }
        if (r + 1 < h)
            MCFW_HROW(r + 8, (r + 8) & 7);   /* == r & 7: just consumed */
        {
            /* source-row prefetch (see the prime loop above) */
            const uint8_t *pf = src + (size_t)(r + 16) * srcStride;
            _mm_prefetch((const char *)pf, _MM_HINT_T0);
            _mm_prefetch((const char *)(pf + w + 6), _MM_HINT_T0);
        }
    }
    #undef MCFW_HROW
}


/* SSE2 twins: same batching, 8 lanes per chunk (byte-interleave,
 * widen, madd). Bit-identical to the AVX2 kernels and to the scalar
 * reference by the same integer-associativity argument. */
static void mc_horiz_rows_sse2(const uint8_t *src, int srcStride,
                               int16_t *dst, int w, int h,
                               const int16_t fh[8], int rnd0) {
    __m128i hp[4];
    for (int tp = 0; tp < 4; tp++)
        hp[tp] = _mm_set1_epi32(
            ((uint32_t)(uint16_t)fh[2 * tp + 1] << 16) |
            (uint16_t)fh[2 * tp]);
    const __m128i rnd = _mm_set1_epi32(rnd0);
    const __m128i zero = _mm_setzero_si128();
    for (int r = 0; r < h; r++, src += srcStride, dst += w) {
        int c = 0;
        for (; c + 8 <= w; c += 8) {
            __m128i aE = zero, aH = zero;
            for (int tp = 0; tp < 4; tp++) {
                __m128i st = _mm_loadl_epi64(
                    (const __m128i *)(src + c + 2 * tp));
                __m128i st1 = _mm_loadl_epi64(
                    (const __m128i *)(src + c + 2 * tp + 1));
                __m128i u = _mm_unpacklo_epi8(st, st1);
                __m128i dLo = _mm_unpacklo_epi8(u, zero);
                __m128i dHi = _mm_unpackhi_epi8(u, zero);
                aE = _mm_add_epi32(aE, _mm_madd_epi16(dLo, hp[tp]));
                aH = _mm_add_epi32(aH, _mm_madd_epi16(dHi, hp[tp]));
            }
            aE = _mm_srai_epi32(_mm_add_epi32(aE, rnd), 3);
            aH = _mm_srai_epi32(_mm_add_epi32(aH, rnd), 3);
            _mm_storeu_si128((__m128i *)(dst + c), _mm_packs_epi32(aE, aH));
        }
        if (w - c >= 4 && w - c < 8) {
            /* one 8-lane compute covering the final 4..7 cols */
            __m128i aE = zero, aH = zero;
            for (int tp = 0; tp < 4; tp++) {
                __m128i st = _mm_loadl_epi64(
                    (const __m128i *)(src + c + 2 * tp));
                __m128i st1 = _mm_loadl_epi64(
                    (const __m128i *)(src + c + 2 * tp + 1));
                __m128i u = _mm_unpacklo_epi8(st, st1);
                __m128i dLo = _mm_unpacklo_epi8(u, zero);
                __m128i dHi = _mm_unpackhi_epi8(u, zero);
                aE = _mm_add_epi32(aE, _mm_madd_epi16(dLo, hp[tp]));
                aH = _mm_add_epi32(aH, _mm_madd_epi16(dHi, hp[tp]));
            }
            aE = _mm_srai_epi32(_mm_add_epi32(aE, rnd), 3);
            aH = _mm_srai_epi32(_mm_add_epi32(aH, rnd), 3);
            _mm_storeu_si128((__m128i *)(dst + c), _mm_packs_epi32(aE, aH));
            c += 8;
        }
        for (; c < w; c++) {
            int s = fh[0] * src[c + 0] + fh[1] * src[c + 1] +
                    fh[2] * src[c + 2] + fh[3] * src[c + 3] +
                    fh[4] * src[c + 4] + fh[5] * src[c + 5] +
                    fh[6] * src[c + 6] + fh[7] * src[c + 7];
            dst[c] = (int16_t)((s + rnd0) >> 3);
        }
    }
}

static void mc_vert_rows_sse2(const int16_t *inter, int w, int h,
                              const int16_t fv[8], int rnd1, int r1,
                              uint8_t *dst8, int dst8_stride, int16_t *pred) {
    __m128i hp[4];
    for (int tp = 0; tp < 4; tp++)
        hp[tp] = _mm_set1_epi32(
            ((uint32_t)(uint16_t)fv[2 * tp + 1] << 16) |
            (uint16_t)fv[2 * tp]);
    const __m128i rnd = _mm_set1_epi32(rnd1);
    for (int r = 0; r < h; r++) {
        uint8_t *d8 = dst8 ? dst8 + (size_t)r * dst8_stride : NULL;
        int16_t *pr = pred ? pred + (size_t)r * w : NULL;
        int c = 0;
        for (; c + 8 <= w; c += 8) {
            __m128i aE = _mm_setzero_si128(), aH = _mm_setzero_si128();
            for (int tp = 0; tp < 4; tp++) {
                __m128i rt = _mm_loadu_si128(
                    (const __m128i *)(inter + (size_t)(r + 2 * tp) * w + c));
                __m128i rt1 = _mm_loadu_si128(
                    (const __m128i *)(inter + (size_t)(r + 2 * tp + 1) * w + c));
                __m128i e = _mm_unpacklo_epi16(rt, rt1);
                __m128i hh = _mm_unpackhi_epi16(rt, rt1);
                aE = _mm_add_epi32(aE, _mm_madd_epi16(e, hp[tp]));
                aH = _mm_add_epi32(aH, _mm_madd_epi16(hh, hp[tp]));
            }
            aE = _mm_srai_epi32(_mm_add_epi32(aE, rnd), r1);
            aH = _mm_srai_epi32(_mm_add_epi32(aH, rnd), r1);
            __m128i p = _mm_packs_epi32(aE, aH);
            if (dst8) {
                __m128i b = _mm_packus_epi16(p, p);
                _mm_storel_epi64((__m128i *)(d8 + c), b);
            } else {
                _mm_storeu_si128((__m128i *)(pr + c), p);
            }
        }
        if (w - c >= 4 && w - c < 8) {
            __m128i aE = _mm_setzero_si128(), aH = _mm_setzero_si128();
            for (int tp = 0; tp < 4; tp++) {
                __m128i rt = _mm_loadu_si128(
                    (const __m128i *)(inter + (size_t)(r + 2 * tp) * w + c));
                __m128i rt1 = _mm_loadu_si128(
                    (const __m128i *)(inter + (size_t)(r + 2 * tp + 1) * w + c));
                __m128i e = _mm_unpacklo_epi16(rt, rt1);
                __m128i hh = _mm_unpackhi_epi16(rt, rt1);
                aE = _mm_add_epi32(aE, _mm_madd_epi16(e, hp[tp]));
                aH = _mm_add_epi32(aH, _mm_madd_epi16(hh, hp[tp]));
            }
            aE = _mm_srai_epi32(_mm_add_epi32(aE, rnd), r1);
            aH = _mm_srai_epi32(_mm_add_epi32(aH, rnd), r1);
            __m128i p = _mm_packs_epi32(aE, aH);
            if (dst8) {
                __m128i b = _mm_packus_epi16(p, p);
                int n = w - c;
                if (n >= 8)
                    _mm_storel_epi64((__m128i *)(d8 + c), b);
                else if (n == 4)
                    *(uint32_t *)(d8 + c) = (uint32_t)_mm_cvtsi128_si32(b);
                else {
                    __m128i mask = _mm_set_epi64x(
                        0, (int64_t)((1uLL << (8 * n)) - 1uLL));
                    _mm_maskmoveu_si128(b, mask, (char *)(d8 + c));
                }
            } else {
                _mm_storeu_si128((__m128i *)(pr + c), p);
            }
            c += 8;
        }
        for (; c < w; c++) {
            int s = 0;
            for (int t = 0; t < 8; t++)
                s += fv[t] * inter[(size_t)(r + t) * w + c];
            int v = (s + rnd1) >> r1;
            if (dst8)
                d8[c] = (uint8_t)av1_clip_pix8(v);
            else
                pr[c] = (int16_t)v;
        }
    }
}

/* ================= elementwise pixel kernels ====================
 * Four scalar loops that the profile pinned at ~2.9 ms/frame in-tile
 * (mch0 0.69 + mcv0 0.51 + mccopy-widen 0.3 + pblend-avg 1.24 on
 * perf_1080): all are PURE elementwise integer ops (no reassociation,
 * no cross-lane math), so SIMD is bit-exact by construction -- each
 * output lane computes exactly the scalar expression for its pixel.
 * Corrupt-stream safety is proven per kernel for the FULL int16 input
 * range (not just valid-stream ranges), so a desynced stream produces
 * byte-identical garbage in scalar and SIMD:
 *
 * px_widen_rows  (copy fast path, pred dst): dst[c] = src[c], u8 -> i16
 *   zero-extend, no arithmetic at all.
 * px_ph0_rows    (phase-0 horizontal): dst[c] = (128*src[c] + rnd) >> sh
 *   src u8 in [0,255] -> 128*src + rnd <= 32655 < 32768: int16 lanes
 *   hold every intermediate exactly (slli 7, add, srai sh).
 * px_pv0_rows    (phase-0 vertical): v = (128*src[c] + rnd) >> sh with
 *   src = the int16 intermediate row (so |src| <= 32768 BY
 *   CONSTRUCTION -- the buffer IS int16, corrupt streams included).
 *   128*src+rnd is exact in int32 (|.| < 2^24); after >> sh with
 *   sh in {7,9,11}, |v| <= 32768 -- packs_epi32's saturation range
 *   is [-32768, 32767], and the two boundary values are reachable
 *   only as exactly -32768 (which fits unsaturated), so the narrow
 *   is EXACT for every possible int16 input. dst8 arm then applies
 *   packus_epi16 == clip_pix8. Full proof at the kernel.
 * px_blend_avg   (compound average): v = clip8((p0[c] + p1[c] + rnd)
 *   >> sh), p0/p1 int16 ANY values: sum exact in int32 (|sum| <=
 *   65534); sh in {3,5} -> |v| <= 8192 < 32768, so packs_epi32 never
 *   saturates and packus_epi16 == clip_pix8. Exact for ALL inputs.
 *
 * Dispatch: av1_px_level() (2=AVX2, 1=SSE2, 0=scalar via BRAN_NO_MCPX).
 * Tails (w & 7) run the scalar expression -- same value, same order. */

/* copy fast path, pred (int16) destination: u8 -> i16 zero-extend.
 * Rows are w-wide contiguous in both src (stride srcStride) and dst
 * (stride w). Interior blocks only (caller bounds-checked). */
static void px_widen_rows_scalar(const uint8_t *src, int srcStride,
                                 int16_t *dst, int w, int h) {
    for (int r = 0; r < h; r++, src += srcStride, dst += w)
        for (int c = 0; c < w; c++)
            dst[c] = src[c];
}
__attribute__((target("avx2")))
static void px_widen_rows_avx2(const uint8_t *src, int srcStride,
                               int16_t *dst, int w, int h) {
    for (int r = 0; r < h; r++, src += srcStride, dst += w) {
        int c = 0;
        for (; c + 16 <= w; c += 16) {
            /* cvtepu8_epi16: 16 u8 -> 16 i16 zero-extended, in order;
             * exact-width 32B store, no overstore, no garbage lanes */
            __m256i v = _mm256_cvtepu8_epi16(
                _mm_loadu_si128((const __m128i *)(src + c)));
            _mm256_storeu_si256((__m256i *)(dst + c), v);
        }
        for (; c < w; c++) dst[c] = src[c];
    }
}
static void px_widen_rows_sse2(const uint8_t *src, int srcStride,
                               int16_t *dst, int w, int h) {
    const __m128i zero = _mm_setzero_si128();
    for (int r = 0; r < h; r++, src += srcStride, dst += w) {
        int c = 0;
        for (; c + 8 <= w; c += 8) {
            __m128i s = _mm_loadl_epi64((const __m128i *)(src + c));
            _mm_storeu_si128((__m128i *)(dst + c),
                             _mm_unpacklo_epi8(s, zero));
        }
        for (; c < w; c++) dst[c] = src[c];
    }
}

/* phase-0 horizontal: dst[c] = (128*src[c] + rnd) >> sh (sh = r0 in
 * {3,5}). src u8 [0,255]: 128*src+rnd <= 32655 fits int16, so pure
 * 16-bit lanes are exact for ALL u8 inputs. dst stride w. */
static void px_ph0_rows_scalar(const uint8_t *src, int srcStride,
                               int16_t *dst, int w, int h,
                               int sh, int rnd) {
    for (int r = 0; r < h; r++, src += srcStride, dst += w)
        for (int c = 0; c < w; c++)
            dst[c] = (int16_t)((128 * src[c] + rnd) >> sh);
}
__attribute__((target("avx2")))
static void px_ph0_rows_avx2(const uint8_t *src, int srcStride,
                             int16_t *dst, int w, int h,
                             int sh, int rnd) {
    const __m256i r16 = _mm256_set1_epi16((short)rnd);
    for (int r = 0; r < h; r++, src += srcStride, dst += w) {
        int c = 0;
        for (; c + 16 <= w; c += 16) {
            /* cvtepu8_epi16 keeps 16 px in order; int16 range proof
             * (128*255 + 15 < 32768) makes the 16-bit lane math exact */
            __m256i v = _mm256_cvtepu8_epi16(
                _mm_loadu_si128((const __m128i *)(src + c)));
            v = _mm256_srai_epi16(_mm256_add_epi16(
                _mm256_slli_epi16(v, 7), r16), sh);
            _mm256_storeu_si256((__m256i *)(dst + c), v);
        }
        for (; c < w; c++) dst[c] = (int16_t)((128 * src[c] + rnd) >> sh);
    }
}
static void px_ph0_rows_sse2(const uint8_t *src, int srcStride,
                             int16_t *dst, int w, int h,
                             int sh, int rnd) {
    const __m128i zero = _mm_setzero_si128();
    const __m128i r16 = _mm_set1_epi16((short)rnd);
    for (int r = 0; r < h; r++, src += srcStride, dst += w) {
        int c = 0;
        for (; c + 8 <= w; c += 8) {
            __m128i s = _mm_loadl_epi64((const __m128i *)(src + c));
            __m128i v = _mm_unpacklo_epi8(s, zero);
            v = _mm_srai_epi16(_mm_add_epi16(_mm_slli_epi16(v, 7), r16), sh);
            _mm_storeu_si128((__m128i *)(dst + c), v);
        }
        for (; c < w; c++) dst[c] = (int16_t)((128 * src[c] + rnd) >> sh);
    }
}

/* phase-0 vertical: v = (128*src[c] + rnd) >> sh (sh = r1 in {7,9,11}),
 * src = the intermediate rows (int16, stride w). EXACTNESS PROOF
 * (covers corrupt-stream garbage, not just valid ranges):
 *  - src is int16, so |src| <= 32768 by construction; 128*src + rnd
 *    (rnd < 2^10) is exact in int32 with |.| < 2^24.
 *  - dst8 arm (single-ref direct store): scalar computes int v then
 *    clip_pix8. SIMD narrows int32 -> int16 with packs_epi32 then
 *    int16 -> uint8 with packus_epi16. For |v| <= 32767 the double
 *    saturation is inert and packus == clip_pix8. For |v| > 32767:
 *    |v| <= (2^24)>>7 = 2^17, packs yields 32767 (or -32768), and
 *    packus then clamps to 255 (or 0) -- exactly what scalar
 *    clip_pix8(v) returns for v > 255 / v < 0. IDENTICAL always.
 *  - pred arm (compound / intrabc / interintra): scalar stores
 *    (int16_t)v. The only divergence would be |v| > 32767 where
 *    scalar truncates modularly and packs saturates. With
 *    |src| <= 32768: sh = 7 -> |v| <= 32768, and +32768 is
 *    unreachable ((128*32767 + 64) >> 7 = 32767; the negative side
 *    bottoms at exactly -32768 which packs passes unsaturated);
 *    sh in {9,11} bounds |v| <= 2048. So the narrow is EXACT for
 *    every possible int16 input. (Fastgate corrupt streams exercise
 *    the garbage-input classes.) */
static void px_pv0_rows_scalar(const int16_t *src, int w, int h, int sh,
                               int rnd, uint8_t *dst8, int d8stride,
                               int16_t *pred) {
    for (int r = 0; r < h; r++, src += w) {
        if (dst8) {
            uint8_t *d = dst8 + (size_t)r * d8stride;
            for (int c = 0; c < w; c++)
                d[c] = (uint8_t)av1_clip_pix8((128 * src[c] + rnd) >> sh);
        } else {
            int16_t *p = pred + (size_t)r * w;
            for (int c = 0; c < w; c++)
                p[c] = (int16_t)((128 * src[c] + rnd) >> sh);
        }
    }
}
__attribute__((target("avx2")))
static void px_pv0_rows_avx2(const int16_t *src, int w, int h, int sh,
                             int rnd, uint8_t *dst8, int d8stride,
                             int16_t *pred) {
    const __m256i r32 = _mm256_set1_epi32(rnd);
    for (int r = 0; r < h; r++, src += w) {
        uint8_t *d8 = dst8 + (size_t)r * d8stride;
        int16_t *pr = pred ? pred + (size_t)r * w : NULL;
        int c = 0;
        for (; c + 16 <= w; c += 16) {
            __m256i s = _mm256_loadu_si256((const __m256i *)(src + c));
            /* SIGN-extend: unpack(s, s) puts s_i in both halfwords of
             * each dword; srai 16 keeps the sign. (unpack with zero
             * would ZERO-extend -- 0xFF9C becomes 65436, then <<7
             * overflows into packs saturation at 32767. Caught by the
 * kernel micro-test + stream bisect.) */
            __m256i lo = _mm256_srai_epi32(
                _mm256_unpacklo_epi16(s, s), 16); /* 0-3, 8-11 */
            __m256i hi = _mm256_srai_epi32(
                _mm256_unpackhi_epi16(s, s), 16); /* 4-7, 12-15 */
            lo = _mm256_srai_epi32(_mm256_add_epi32(
                _mm256_slli_epi32(lo, 7), r32), sh);
            hi = _mm256_srai_epi32(_mm256_add_epi32(
                _mm256_slli_epi32(hi, 7), r32), sh);
            /* packs per 128 lane: lane0 = px0-3,4-7; lane1 = 8-11,12-15
             * -> 16 int16 in order; packus -> 16 uint8 in order. */
            __m256i n = _mm256_packs_epi32(lo, hi);
            if (dst8) {
                /* EXACT-width stores: 8 bytes per half (storel). A
                 * storeu_si128 of the extracted lane would write 8
                 * bytes past the row into the next frame row (caught
 * by the micro-test guard band + 1080p streams). */
                __m256i u = _mm256_packus_epi16(n, n);
                _mm_storel_epi64((__m128i *)(d8 + c),
                                 _mm256_castsi256_si128(u));
                _mm_storel_epi64((__m128i *)(d8 + c + 8),
                                 _mm256_extracti128_si256(u, 1));
            } else {
                _mm256_storeu_si256((__m256i *)(pr + c), n);
            }
        }
        for (; c < w; c++) {
            int v = (128 * src[c] + rnd) >> sh;
            if (dst8) d8[c] = (uint8_t)av1_clip_pix8(v);
            else pr[c] = (int16_t)v;
        }
    }
}
static void px_pv0_rows_sse2(const int16_t *src, int w, int h, int sh,
                             int rnd, uint8_t *dst8, int d8stride,
                             int16_t *pred) {
    const __m128i r32 = _mm_set1_epi32(rnd);
    for (int r = 0; r < h; r++, src += w) {
        uint8_t *d8 = dst8 + (size_t)r * d8stride;
        int16_t *pr = pred ? pred + (size_t)r * w : NULL;
        int c = 0;
        for (; c + 8 <= w; c += 8) {
            __m128i s = _mm_loadu_si128((const __m128i *)(src + c));
            /* SIGN-extend (see the avx2 twin's comment: unpack with
             * zero would zero-extend negatives into saturation) */
            __m128i lo = _mm_srai_epi32(_mm_unpacklo_epi16(s, s), 16);
            __m128i hi = _mm_srai_epi32(_mm_unpackhi_epi16(s, s), 16);
            lo = _mm_srai_epi32(_mm_add_epi32(_mm_slli_epi32(lo, 7), r32), sh);
            hi = _mm_srai_epi32(_mm_add_epi32(_mm_slli_epi32(hi, 7), r32), sh);
            __m128i n = _mm_packs_epi32(lo, hi);
            if (dst8) {
                __m128i u = _mm_packus_epi16(n, n);
                _mm_storel_epi64((__m128i *)(d8 + c), u);
            } else {
                _mm_storeu_si128((__m128i *)(pr + c), n);
            }
        }
        for (; c < w; c++) {
            int v = (128 * src[c] + rnd) >> sh;
            if (dst8) d8[c] = (uint8_t)av1_clip_pix8(v);
            else pr[c] = (int16_t)v;
        }
    }
}

/* compound average finish: v = clip8((p0[c] + p1[c] + rnd) >> sh),
 * sh = 1 + InterPostRound in {3,5}. p0/p1 int16 ANY values: the int32
 * sum is exact (|sum| <= 65534), |v| <= (65534+16) >> 3 = 8193 fits
 * int16 unsaturated, so packs_epi32 is exact and packus_epi16 ==
 * clip_pix8. Bit-exact for ALL int16 inputs. p0/p1 stride w, dst
 * stride dststride. */
static void px_blend_avg_scalar(const int16_t *p0, const int16_t *p1,
                                uint8_t *dst, int w, int h,
                                int dststride, int sh, int rnd) {
    for (int r = 0; r < h; r++, p0 += w, p1 += w, dst += dststride)
        for (int c = 0; c < w; c++)
            dst[c] = (uint8_t)av1_clip_pix8((p0[c] + p1[c] + rnd) >> sh);
}
__attribute__((target("avx2")))
static void px_blend_avg_avx2(const int16_t *p0, const int16_t *p1,
                              uint8_t *dst, int w, int h,
                              int dststride, int sh, int rnd) {
    const __m256i r32 = _mm256_set1_epi32(rnd);
    for (int r = 0; r < h; r++, p0 += w, p1 += w, dst += dststride) {
        int c = 0;
        for (; c + 16 <= w; c += 16) {
            __m256i a = _mm256_loadu_si256((const __m256i *)(p0 + c));
            __m256i b = _mm256_loadu_si256((const __m256i *)(p1 + c));
            /* SIGN-extend both preds (negative int16 preds are normal
             * filter overshoot; see the pv0 zero-extend trap note) */
            __m256i alo = _mm256_srai_epi32(
                _mm256_unpacklo_epi16(a, a), 16);
            __m256i ahi = _mm256_srai_epi32(
                _mm256_unpackhi_epi16(a, a), 16);
            __m256i blo = _mm256_srai_epi32(
                _mm256_unpacklo_epi16(b, b), 16);
            __m256i bhi = _mm256_srai_epi32(
                _mm256_unpackhi_epi16(b, b), 16);
            __m256i lo = _mm256_srai_epi32(
                _mm256_add_epi32(_mm256_add_epi32(alo, blo), r32), sh);
            __m256i hi = _mm256_srai_epi32(
                _mm256_add_epi32(_mm256_add_epi32(ahi, bhi), r32), sh);
            __m256i n = _mm256_packs_epi32(lo, hi); /* in order (see
                                                     * pv0 comment) */
            /* EXACT-width stores: 8 bytes per half (storel) -- see
             * the pv0 overstore note. */
            __m256i u = _mm256_packus_epi16(n, n);
            _mm_storel_epi64((__m128i *)(dst + c),
                             _mm256_castsi256_si128(u));
            _mm_storel_epi64((__m128i *)(dst + c + 8),
                             _mm256_extracti128_si256(u, 1));
        }
        for (; c < w; c++)
            dst[c] = (uint8_t)av1_clip_pix8((p0[c] + p1[c] + rnd) >> sh);
    }
}
static void px_blend_avg_sse2(const int16_t *p0, const int16_t *p1,
                              uint8_t *dst, int w, int h,
                              int dststride, int sh, int rnd) {
    const __m128i r32 = _mm_set1_epi32(rnd);
    for (int r = 0; r < h; r++, p0 += w, p1 += w, dst += dststride) {
        int c = 0;
        for (; c + 8 <= w; c += 8) {
            __m128i a = _mm_loadu_si128((const __m128i *)(p0 + c));
            __m128i b = _mm_loadu_si128((const __m128i *)(p1 + c));
            __m128i lo = _mm_srai_epi32(
                _mm_add_epi32(_mm_add_epi32(
                                  _mm_srai_epi32(
                                      _mm_unpacklo_epi16(a, a), 16),
                                  _mm_srai_epi32(
                                      _mm_unpacklo_epi16(b, b), 16)),
                              r32),
                sh);
            __m128i hi = _mm_srai_epi32(
                _mm_add_epi32(_mm_add_epi32(
                                  _mm_srai_epi32(
                                      _mm_unpackhi_epi16(a, a), 16),
                                  _mm_srai_epi32(
                                      _mm_unpackhi_epi16(b, b), 16)),
                              r32),
                sh);
            __m128i n = _mm_packs_epi32(lo, hi);
            _mm_storel_epi64((__m128i *)(dst + c),
                             _mm_packus_epi16(n, n));
        }
        for (; c < w; c++)
            dst[c] = (uint8_t)av1_clip_pix8((p0[c] + p1[c] + rnd) >> sh);
    }
}

/* dispatch wrappers (level check hoisted out of the row loops) */
#ifdef BRAN_MC_GUARD
/* debug-only ASan-visible bounds probes: the SIMD kernels' loads/stores
 * are explicit intrinsics ASan cannot see; these C-level touches make a
 * bad geometry (or a freed plane) surface with a full call stack. */
static void mc_probe_ro8(const volatile uint8_t *p, size_t last) {
    (void)p[last];
}
static void mc_probe_ro16(const volatile int16_t *p, size_t last) {
    (void)p[last];
}
static void mc_probe_rw8(volatile uint8_t *p, size_t last) {
    p[last] = p[last];
}
static void mc_probe_rw16(volatile int16_t *p, size_t last) {
    p[last] = p[last];
}
#endif
static void px_widen_rows(const uint8_t *src, int srcStride,
                          int16_t *dst, int w, int h) {
#ifdef BRAN_MC_GUARD
    if (h > 0 && w > 0) {
        mc_probe_ro8(src, (size_t)(h - 1) * srcStride + (w - 1));
        mc_probe_rw16(dst, (size_t)(h - 1) * w + (w - 1));
    }
#endif
    int lv = av1_px_level();
    if (lv == 2) px_widen_rows_avx2(src, srcStride, dst, w, h);
    else if (lv == 1) px_widen_rows_sse2(src, srcStride, dst, w, h);
    else px_widen_rows_scalar(src, srcStride, dst, w, h);
}
static void px_ph0_rows(const uint8_t *src, int srcStride,
                        int16_t *dst, int w, int h, int sh, int rnd) {
#ifdef BRAN_MC_GUARD
    if (h > 0 && w > 0) {
        mc_probe_ro8(src, (size_t)(h - 1) * srcStride + (w - 1));
        mc_probe_rw16(dst, (size_t)(h - 1) * w + (w - 1));
    }
#endif
    int lv = av1_px_level();
    if (lv == 2) px_ph0_rows_avx2(src, srcStride, dst, w, h, sh, rnd);
    else if (lv == 1) px_ph0_rows_sse2(src, srcStride, dst, w, h, sh, rnd);
    else px_ph0_rows_scalar(src, srcStride, dst, w, h, sh, rnd);
}
static void px_pv0_rows(const int16_t *src, int w, int h, int sh, int rnd,
                        uint8_t *dst8, int d8stride, int16_t *pred) {
#ifdef BRAN_MC_GUARD
    if (h > 0 && w > 0) {
        mc_probe_ro16(src, (size_t)(h - 1) * w + (w - 1));
        if (dst8) mc_probe_rw8(dst8, (size_t)(h - 1) * d8stride + (w - 1));
        if (pred) mc_probe_rw16(pred, (size_t)(h - 1) * w + (w - 1));
    }
#endif
    int lv = av1_px_level();
    if (lv == 2)
        px_pv0_rows_avx2(src, w, h, sh, rnd, dst8, d8stride, pred);
    else if (lv == 1)
        px_pv0_rows_sse2(src, w, h, sh, rnd, dst8, d8stride, pred);
    else
        px_pv0_rows_scalar(src, w, h, sh, rnd, dst8, d8stride, pred);
}
static void px_blend_avg(const int16_t *p0, const int16_t *p1,
                         uint8_t *dst, int w, int h, int dststride,
                         int sh, int rnd) {
    int lv = av1_px_level();
    if (lv == 2) px_blend_avg_avx2(p0, p1, dst, w, h, dststride, sh, rnd);
    else if (lv == 1) px_blend_avg_sse2(p0, p1, dst, w, h, dststride, sh, rnd);
    else px_blend_avg_scalar(p0, p1, dst, w, h, dststride, sh, rnd);
}
#endif /* x86-64 */

/* forward decls: warp/OBMC machinery defined after predict_inter */
static int av1_setup_shear(const int wp[6], int *alpha_out, int *beta_out,
                           int *gamma_out, int *delta_out);
static int av1_warp_estimate(av1_tile_t *t, int wp[6]);
static void av1_block_warp(av1dec_t *d, int plane, int refIdx,
                           int x, int y, int i8, int j8, int w, int h,
                           const int wp[6],
                           int alpha, int beta, int gamma, int delta,
                           int interRound0, int interRound1,
                           uint8_t *dst8, int dst8_stride, int16_t *pred16);
static int av1_ref_is_scaled(av1dec_t *d, int refFrame);
static void av1_obmc(av1_tile_t *t, int plane, int w, int h,
                     int interRound0, int interRound1);

/* motion vector scaling process (spec 7.11.3.3) */
static void mv_scaling(av1dec_t *d, int plane, int refIdx, int x, int y,
                       av1_mv_t mv, int *startX, int *startY,
                       int *stepX, int *stepY) {
    /* DFD: every term of this ratio is pixel-domain. ref_* metadata
     * is stored >>fit_sh at the wrapup; the current frame's side
     * must shift with it or the scale reads as 2:1 while armed. In
     * native mode fit_sh == 0 and every expression is unchanged. */
    int fw = d->fr.frame_width >> d->fit_sh;
    int fh = d->fr.frame_height >> d->fit_sh;
    int refUW = refIdx < 0 ? (d->fr.upscaled_width >> d->fit_sh)
                           : d->ref_upscaled_w[refIdx];
    int refH = refIdx < 0 ? (d->fr.frame_height >> d->fit_sh)
                          : d->ref_h[refIdx];
    int refW = refIdx < 0 ? (d->fr.frame_width >> d->fit_sh)
                          : d->ref_w[refIdx];
    if (refIdx < 0) {
        /* intrabc: use current frame dims (set before scaling per spec) */
        refUW = fw;
        refH = fh;
    }
    int subX = plane ? d->seq.subsampling_x : 0;
    int subY = plane ? d->seq.subsampling_y : 0;
    int xScale = ((refUW << REF_SCALE_SHIFT) + (fw / 2)) / fw;
    int yScale = ((refH << REF_SCALE_SHIFT) + (fh / 2)) / fh;
    int halfSample = 1 << (SUBPEL_BITS - 1);
    int origX = ((x << SUBPEL_BITS) + ((2 * mv.col) >> subX) + halfSample);
    int origY = ((y << SUBPEL_BITS) + ((2 * mv.row) >> subY) + halfSample);
    int64_t baseX = (int64_t)origX * xScale - ((int64_t)halfSample << REF_SCALE_SHIFT);
    int64_t baseY = (int64_t)origY * yScale - ((int64_t)halfSample << REF_SCALE_SHIFT);
    int off = (1 << (SCALE_SUBPEL_BITS - SUBPEL_BITS)) / 2;
    *startX = av1_round2_signed((int)baseX,
        REF_SCALE_SHIFT + SUBPEL_BITS - SCALE_SUBPEL_BITS) + off;
    *startY = av1_round2_signed((int)baseY,
        REF_SCALE_SHIFT + SUBPEL_BITS - SCALE_SUBPEL_BITS) + off;
    *stepX = av1_round2_signed(xScale, REF_SCALE_SHIFT - SCALE_SUBPEL_BITS);
    *stepY = av1_round2_signed(yScale, REF_SCALE_SHIFT - SCALE_SUBPEL_BITS);
    (void)refW;
}

/* block inter prediction process (spec 7.11.3.4)
 *
 * Performance note (clean-room, first-principles): at unit scaling
 * (stepX == stepY == 1024) the spec formulas reduce exactly:
 *   p = x + 1024*c            => (p >> 10) == (x >> 10) + c,
 *                                (p >> 6) & 15 == (x >> 6) & 15  (constant)
 *   p = (y & 1023) + 1024*r   => (p >> 10) == r,
 *                                (p >> 6) & 15 == (y >> 6) & 15 (constant)
 * so the filter phase and tap set are constant across the whole block,
 * the window bounds can be checked once instead of per-tap, and both
 * passes become straight 8-tap convolutions over contiguous rows.
 * Integer addition is associative => bit-identical results to the
 * literal spec loop (verified against the dav1d oracle).
 * When both phases are zero the two filters degenerate to
 * round2(128*round2(128*v,3),r1) == v, i.e. an exact copy. */
static void block_inter_predict_inner(av1dec_t *d, av1_tile_t *t, int plane,
                                int refIdx, int startX, int startY,
                                int stepX, int stepY, int w, int h,
                                int candRow, int candCol,
                                int16_t *pred, int interRound0,
                                int interRound1,
                                uint8_t *dst8, int dst8_stride) {
    av1_mi_grid_t *g = &d->mi;
    const uint8_t *refPlane;
    int refStride, lastX, lastY;
    if (refIdx < 0) {
        refPlane = d->cur[plane];
        refStride = plane ? d->c_stride : d->y_stride;
        /* DFD: pixel-domain clamp (the mi grid stays full-res, so
         * the full-res product must shift; intrabc itself is outside
         * the DFD profile gate, this is belt-and-suspenders).
         * DFD v6: the shift is PER PLANE -- the luma plane folds,
         * the chroma plane is native (av1_pfit). */
        lastX = ((d->mi.mi_cols * AV1_MI_SIZE) >>
                 ((plane ? d->seq.subsampling_x : 0)
                  + av1_pfit(d, plane))) - 1;
        lastY = ((d->mi.mi_rows * AV1_MI_SIZE) >>
                 ((plane ? d->seq.subsampling_y : 0)
                  + av1_pfit(d, plane))) - 1;
    } else {
        refPlane = d->ref[refIdx][plane];
        refStride = plane ? d->ref_c_stride[refIdx] : d->ref_y_stride[refIdx];
        /* DFD v3: the slots hold the NATIVE recon; the stored
         * per-slot metadata is the fit view -- undo it here.
         * DFD v6: the same form covers the v6 CHROMA plane (its
         * geometry is native while the metadata is fit-shifted;
         * av1_pfit(d,plane)==0 there and the fsx shift turns on).
         * DFD v10: the LUMA refs are native too (the exact-inter
         * tier) -- the same undo applies. */
        int fsx = (d->fit_sh &&
                   (!av1_pfit(d, plane) ||
                    av1_dfd_v10_plane(d, plane))) ? d->fit_sh : 0;
        int refUW = (refIdx < 0 ? d->fr.upscaled_width
                                : d->ref_upscaled_w[refIdx]) << fsx;
        int refH = (refIdx < 0 ? d->fr.frame_height
                               : d->ref_h[refIdx]) << fsx;
        int subX = plane ? d->seq.subsampling_x : 0;
        int subY = plane ? d->seq.subsampling_y : 0;
        lastX = ((refUW + subX) >> subX) - 1;
        lastY = ((refH + subY) >> subY) - 1;
    }
    int intermediateHeight = (((h - 1) * stepY +
                               (1 << SCALE_SUBPEL_BITS) - 1) >>
                              SCALE_SUBPEL_BITS) + 8;
    /* defensive clamp to the static buffer height (264 rows); valid
     * streams never exceed ~246 (128-tall block at max 15/8 scaling) */
    if (intermediateHeight > 264) intermediateHeight = 264;
#ifdef AV1_CENSUS
    {
        /* size census (see av1_mc_size decl) */
        static const signed char sw_[6] = {0,1,2,3,4,5};
        #define SZIDX(v_) ((v_)==4?0:(v_)==8?1:(v_)==16?2:(v_)==32?3:(v_)==64?4:5)
        av1_mc_size[(size_t)sw_[SZIDX(w)] * 6 + sw_[SZIDX(h)]]++;
        #undef SZIDX
    }
#endif

    size_t midx = (size_t)candRow * g->mi_stride + candCol;
    int interpFilterH = g->interp_filters[midx * 2 + 1];
    int interpFilterV = g->interp_filters[midx * 2];
    /* DFD (the v1.0.6 inter-bleed fix): the small-block substitution
     * is a NATIVE-geometry rule -- the substitute filter sets apply
     * only to blocks <= 4 samples per axis in their own plane's
     * NATIVE geometry (spec 7.11.3.4's small-block case). Under the
     * fit lane the plane dims halve, so the test must run on the
     * NATIVE extent (w << fit_sh): a fit-4 block IS a native-8 block
     * and native-8 does NOT substitute. Testing the fit dims gave
     * every native-8 partition the substitute taps at fit -- at
     * sharp reference edges the wrong filter rings tens of levels
     * (the fit-only MC garbage patches), and the error chained
     * through the reference frames across the whole GOP (the field's
     * 4K DisplayFit color bleed that survived the intra-edge rounds).
     * The native lane (fit_sh == 0) is byte-identical: nw == w.
     * DFD v10: the luma coords are ALREADY native (the scratch
     * path), so the shift must not apply. */
    int v3sb = (d->fit_sh && d->dfd_v3) || av1_dfd_v10_plane(d, plane);
    int nw = v3sb ? w : (w << av1_pfit(d, plane));
    int nh = v3sb ? h : (h << av1_pfit(d, plane));
    if (nw <= 4) {
        if (interpFilterH == AV1_EIGHTTAP || interpFilterH == AV1_EIGHTTAP_SHARP)
            interpFilterH = 4;
        else if (interpFilterH == AV1_EIGHTTAP_SMOOTH)
            interpFilterH = 5;
    }
    if (nh <= 4) {
        if (interpFilterV == AV1_EIGHTTAP || interpFilterV == AV1_EIGHTTAP_SHARP)
            interpFilterV = 4;
        else if (interpFilterV == AV1_EIGHTTAP_SMOOTH)
            interpFilterV = 5;
    }

    if (stepX == 1024 && stepY == 1024) {
        /* ---- unit-scale fast path (bit-exact, see note above) ---- */
        int xInt = startX >> 10, yInt = startY >> 10;
        int phH = (startX >> 6) & 15;
        int phV = (startY >> 6) & 15;
#ifdef AV1_PRED_DUMP
        {
            static int mc_on = -1, mc_fc = -1, mc_os = -1, mc_r = -1, mc_c = -1;
            if (mc_on < 0) {
                const char *e = getenv("AV1_DBG_MCS");
                if (e)
                    mc_on = sscanf(e, "%d,%d,%d,%d", &mc_fc, &mc_os, &mc_r,
                                    &mc_c) == 4;
                else mc_on = 0;
            }
            if (mc_on && d->frame_counter == mc_fc && d->obu_seq == mc_os &&
                candRow == mc_r && candCol == mc_c)
                fprintf(stderr, "MCSDUMP pl%d mi(%d,%d) wh=%dx%d "
                        "startXY=%d,%d intXY=%d,%d ph=%d,%d w4=%d r0=%d r1=%d"
                        " lastXY=%d,%d filt=%d,%d\n",
                        plane, candRow, candCol, w, h, startX, startY, xInt,
                        yInt, phH, phV, w, interRound0, interRound1, lastX,
                        lastY, interpFilterH, interpFilterV);
        }
#endif
#ifdef AV1_PRED_DUMP
        {
            static int bp_on = -1;
            if (bp_on < 0) bp_on = getenv("AV1_DBG_BP") ? 1 : 0;
            if (bp_on && plane == 0 &&
                d->frame_counter == atoi(getenv("AV1_DBG_BP"))) {
                int rmin = 255, rmax = 0;
                for (int i = 0; i < 8; i++) {
                    int ry = av1_clip(yInt - 3 + i, 0, lastY);
                    const uint8_t *rp = refPlane + (size_t)ry * refStride;
                    for (int j = 0; j < 8; j++) {
                        int v = rp[av1_clip(xInt - 3 + j, 0, lastX)];
                        if (v < rmin) rmin = v;
                        if (v > rmax) rmax = v;
                    }
                }
                fprintf(stderr,
                        "BP f%d xy_src=(%d,%d) wh=(%d,%d) phase=(%d,%d)"
                        " refminmax=%d/%d dst8=%d lastXY=%d,%d\n",
                        d->frame_counter, xInt, yInt, w, h, phH, phV,
                        rmin, rmax, dst8 != NULL, lastX, lastY);
            }
        }
#endif

        /* cold-start prefetch: every MC path (copy, fused,
         * strips, two-pass) reads the (xInt-3, yInt-3) window; stage
         * its first 8 rows here, ahead of the dispatch branches, so
         * the kernel's prime loads find L1/L2 lines instead of cold
         * L3/DRAM. Interior blocks only (edge blocks clamp their
         * window; a prefetched out-of-range line is dropped, but the
         * address is not worth computing there). */
        if (xInt >= 3 && yInt >= 3 && xInt + w + 4 <= lastX) {
            const uint8_t *pf0 =
                refPlane + (size_t)(yInt - 3) * refStride + (xInt - 3);
            for (int i = 0; i < 8; i++) {
                const uint8_t *pf = pf0 + (size_t)i * refStride;
                _mm_prefetch((const char *)pf, _MM_HINT_T0);
                _mm_prefetch((const char *)(pf + w + 6), _MM_HINT_T0);
            }
        }
        if (phH == 0 && phV == 0 && interRound0 + interRound1 == 14) {
            AV1_PROF_ENTER(AV1_PROF_MCCOPY);
            /* both filters degenerate to identity AND InterPostRound == 0:
             * round2(128*round2(128*v,r0),r1) == 2^(r0+r1-14) * v == v.
             * (Compound modes keep the 2^InterPostRound scale and must
             * NOT take this path.) Plain (clipped) copy: */
            if (dst8) {
                /* direct store: source samples are already uint8, so the
                 * old path's clip_pix8 was the identity -- copy verbatim */
                for (int r = 0; r < h; r++) {
                    int ry = yInt + r;
                    ry = ry < 0 ? 0 : (ry > lastY ? lastY : ry);
                    const uint8_t *src = refPlane + (size_t)ry * refStride;
                    uint8_t *dst = dst8 + (size_t)r * dst8_stride;
                    if (xInt >= 0 && xInt + w - 1 <= lastX) {
                        sx_copy(dst, src + xInt, w);
                    } else {
                        for (int c = 0; c < w; c++) {
                            int cx = xInt + c;
                            cx = cx < 0 ? 0 : (cx > lastX ? lastX : cx);
                            dst[c] = src[cx];
                        }
                    }
                }
                av1_mc_path[0]++;
            AV1_PROF_LEAVE();
                return;
            }
            if (xInt >= 0 && xInt + w - 1 <= lastX) {
                /* interior-X rows are a pure u8->i16 widen (the
                 * per-pixel loop was 33% of mc); Y-edge clamps keep the
                 * per-row call shape. Bit-exact: see px_widen_rows. */
                if (yInt >= 0 && yInt + h - 1 <= lastY) {
                    px_widen_rows(refPlane + (size_t)yInt * refStride + xInt,
                                  refStride, pred, w, h);
                } else {
                    for (int r = 0; r < h; r++) {
                        int ry = yInt + r;
                        ry = ry < 0 ? 0 : (ry > lastY ? lastY : ry);
                        px_widen_rows(
                            refPlane + (size_t)ry * refStride + xInt,
                            refStride, pred + (size_t)r * w, w, 1);
                    }
                }
            } else {
                for (int r = 0; r < h; r++) {
                    int ry = yInt + r;
                    ry = ry < 0 ? 0 : (ry > lastY ? lastY : ry);
                    const uint8_t *src = refPlane + (size_t)ry * refStride;
                    int16_t *dst = pred + (size_t)r * w;
                    for (int c = 0; c < w; c++) {
                        int cx = xInt + c;
                        cx = cx < 0 ? 0 : (cx > lastX ? lastX : cx);
                        dst[c] = src[cx];
                    }
                }
            }
            av1_mc_path[0]++;
            AV1_PROF_LEAVE();
            return;
        }

        /* FUSED SINGLE-PASS PATH: w in {4,8,16} (any h) covers
         * ~77% of real-content MC calls. H and V run in one call with
         * the H rows in a rolling register window -- no intermediate[]
         * round-trip, no per-row branch tails. Phase-zero H/V take the
         * elementwise arms (fh/fv == NULL) which are value-identical
         * to the phase-0 tap set (in-tree proof at mc_fused_avx2).
         * Edge blocks pre-clamp the source window into a stack buffer
         * (position-determined clamping == the scalar edge path's
         * per-tap clamps) and run the same interior kernel.
         * BRAN_NO_MCFUSE=1 twin-gates back to the two-pass paths. */
        if ((w == 4 || w == 8 || w == 16) && mc_fuse_ok() &&
            mc_fuse_wsel(w)) {
            AV1_PROF_ENTER(AV1_PROF_MCFUSED);
            const int rnd0 = 1 << (interRound0 - 1);
            const int rnd1 = 1 << (interRound1 - 1);
            const int16_t *fh = phH ? av1_subpel_filters[interpFilterH][phH]
                                    : NULL;
            const int16_t *fv = phV ? av1_subpel_filters[interpFilterV][phV]
                                    : NULL;
            int rowLo = yInt - 3, rowHi = yInt + intermediateHeight - 4;
            int colLo = xInt - 3, colHi = xInt + w + 4;
            if (rowLo >= 0 && rowHi <= lastY && colLo >= 0 &&
                colHi <= lastX) {
                mc_fused_avx2(refPlane + (size_t)rowLo * refStride + colLo,
                              refStride, w, h, fh, fv, interRound0, rnd0,
                              interRound1, rnd1, dst8, dst8_stride, pred, w);
                av1_mc_path[1]++;
            } else {
                /* frame edge: pre-clamped window, same kernel */
                uint8_t buf[(16 + 7) * (128 + 7) + 16];
                int winW = w + 7, winH = intermediateHeight;
                mc_preclamp_window(refPlane, refStride, rowLo, colLo, lastX,
                                   lastY, winW, winH, buf);
                mc_fused_avx2(buf, winW, w, h, fh, fv, interRound0, rnd0,
                              interRound1, rnd1, dst8, dst8_stride, pred, w);
                av1_mc_path[2]++;
            }
            AV1_PROF_LEAVE();
            return;
        }

        /* WIDE fused path: w in {32, 64} -- the L1 circular-window
         * single-pass kernel (see mc_fused_wide_avx2). Covers the
         * wide-block MC that still round-tripped through the static
         * intermediate scratch (census: 14% of calls, ~70% of MC
         * pixels). BRAN_MCFUSE_WIDE=0 twin-gates back to the two-pass
         * paths; BRAN_NO_MCFUSE disables both fused arms. */
        if ((w == 32 || w == 64) && mc_fuse_wide_ok() &&
            mc_fuse_wsel(w)) {
            AV1_PROF_ENTER(AV1_PROF_MCFUSED);
            const int rnd0 = 1 << (interRound0 - 1);
            const int rnd1 = 1 << (interRound1 - 1);
            const int16_t *fh = phH ? av1_subpel_filters[interpFilterH][phH]
                                    : NULL;
            const int16_t *fv = phV ? av1_subpel_filters[interpFilterV][phV]
                                    : NULL;
            int rowLo = yInt - 3, rowHi = yInt + intermediateHeight - 4;
            int colLo = xInt - 3, colHi = xInt + w + 4;
            if (rowLo >= 0 && rowHi <= lastY && colLo >= 0 &&
                colHi <= lastX) {
                if (mc_strips_ok()) {
                    /* /2/4 register-resident 16-col strips
                     * (column-local taps -- see the S23 note above
 * mc_fuse_wide_ok); AVX-512 CPUs run the
                     * same strips 32 columns wide (one zmm strip
                     * covers two ymm strips; value proof at
                     * mc_fused_avx512). */
                    const uint8_t *srcP =
                        refPlane + (size_t)rowLo * refStride + colLo;
                    if (mc_fuse512_ok()) {
                        for (int st = 0; st < w; st += 32)
                            mc_fused_avx512(
                                srcP + st, refStride, h, fh, fv,
                                interRound0, rnd0, interRound1, rnd1,
                                dst8 ? dst8 + st : NULL, dst8_stride,
                                pred ? pred + st : NULL, w);
                    } else {
                        for (int st = 0; st < w; st += 16)
                            mc_fused_avx2(srcP + st, refStride, 16, h, fh, fv,
                                          interRound0, rnd0, interRound1, rnd1,
                                          dst8 ? dst8 + st : NULL, dst8_stride,
                                          pred ? pred + st : NULL, w);
                    }
                } else {
                    mc_fused_wide_avx2(
                        refPlane + (size_t)rowLo * refStride + colLo,
                        refStride, w, h, fh, fv, interRound0, rnd0,
                        interRound1, rnd1, dst8, dst8_stride, pred);
                }
                av1_mc_path[1]++;
            } else {
                /* frame edge: pre-clamped window, same kernel */
                uint8_t buf[(64 + 7) * (128 + 7) + 16];
                int winW = w + 7, winH = intermediateHeight;
                mc_preclamp_window(refPlane, refStride, rowLo, colLo, lastX,
                                   lastY, winW, winH, buf);
                if (mc_strips_ok()) {
                    if (mc_fuse512_ok()) {
                        for (int st = 0; st < w; st += 32)
                            mc_fused_avx512(
                                buf + st, winW, h, fh, fv, interRound0,
                                rnd0, interRound1, rnd1,
                                dst8 ? dst8 + st : NULL, dst8_stride,
                                pred ? pred + st : NULL, w);
                    } else {
                        for (int st = 0; st < w; st += 16)
                            mc_fused_avx2(buf + st, winW, 16, h, fh, fv,
                                          interRound0, rnd0, interRound1, rnd1,
                                          dst8 ? dst8 + st : NULL, dst8_stride,
                                          pred ? pred + st : NULL, w);
                    }
                } else {
                    mc_fused_wide_avx2(buf, winW, w, h, fh, fv, interRound0,
                                       rnd0, interRound1, rnd1, dst8,
                                       dst8_stride, pred);
                }
                av1_mc_path[2]++;
            }
            AV1_PROF_LEAVE();
            return;
        }

        const int16_t *fh = av1_subpel_filters[interpFilterH][phH];
        const int16_t *fv = av1_subpel_filters[interpFilterV][phV];
        const int h0 = fh[0], h1 = fh[1], h2 = fh[2], h3 = fh[3];
        const int h4 = fh[4], h5 = fh[5], h6 = fh[6], h7 = fh[7];
        const int rnd0 = 1 << (interRound0 - 1);
        const int rnd1 = 1 << (interRound1 - 1);

        /* horizontal pass: rows [yInt-3, yInt+ih-4], cols [xInt-3, xInt+w+4] */
        int rowLo = yInt - 3, rowHi = yInt + intermediateHeight - 4;
        int colLo = xInt - 3, colHi = xInt + w + 4;
        /* PHASE-ZERO HORIZONTAL (phH == 0, any phV/rounds): phase 0 of
         * every interp filter set is {0,0,0,128,0,0,0,0} (verified across
         * all 6 rows, incl. the w<=4 substitutions) -- tap 3 is the only
         * nonzero tap, so the 8-tap convolution collapses EXACTLY to
         * (128*src[xInt+c] + rnd0) >> r0: the seven zero taps contribute
         * 0*clamped_sample = 0 to the integer sum regardless of the
         * edge path's per-tap clamping, so this is bit-identical for
         * interior AND edge blocks (the X bounds here are the single
         * live tap's [xInt, xInt+w-1], not the 8-tap window). Integer
         * MV components are common (static/exact-pel motion); the
         * horizontal pass drops from 8 madds/px to 1 shift-scale. */
        if (phH == 0) {
            AV1_PROF_ENTER(AV1_PROF_MCH0);
            /* interior rows are elementwise (128*src+rnd)>>sh ->
             * px_ph0_rows (bit-exact: int16 range proof at the kernel);
             * X-edge rows keep the spec-literal clamp loop. */
            if (xInt >= 0 && xInt + w - 1 <= lastX) {
                if (rowLo >= 0 && rowLo + intermediateHeight - 1 <= lastY) {
                    px_ph0_rows(
                        refPlane + (size_t)rowLo * refStride + xInt,
                        refStride, &intermediate[0], w, intermediateHeight,
                        interRound0, rnd0);
                } else {
                    for (int r = 0; r < intermediateHeight; r++) {
                        int ry = rowLo + r;
                        ry = ry < 0 ? 0 : (ry > lastY ? lastY : ry);
                        px_ph0_rows(
                            refPlane + (size_t)ry * refStride + xInt,
                            refStride, &intermediate[(size_t)r * w], w, 1,
                            interRound0, rnd0);
                    }
                }
            } else {
                for (int r = 0; r < intermediateHeight; r++) {
                    int ry = rowLo + r;
                    ry = ry < 0 ? 0 : (ry > lastY ? lastY : ry);
                    const uint8_t *src = refPlane + (size_t)ry * refStride;
                    int16_t *dst = &intermediate[(size_t)r * w];
                    for (int c = 0; c < w; c++) {
                        int cx = xInt + c;
                        cx = cx < 0 ? 0 : (cx > lastX ? lastX : cx);
                        dst[c] = (int16_t)((128 * src[cx] + rnd0) >>
                                           interRound0);
                    }
                }
            }
            AV1_PROF_LEAVE();
        } else if (rowLo >= 0 && rowHi <= lastY && colLo >= 0 &&
                   colHi <= lastX) {
            AV1_PROF_ENTER(AV1_PROF_MCH);
            /* fully interior: no clipping anywhere. SIMD kernels
             * (AVX2/SSE2 madd twins, integer-exact) handle the bulk; the
             * kernels' loads may overread up to ~16 bytes past the tap
             * window into row padding / the next row / the plane's +64
             * tail pad -- lanes past w are never stored. */
#ifdef AV1_MC_SIMD
            if (av1_mc_have_avx2())
                mc_horiz_rows_avx2(
                    refPlane + (size_t)rowLo * refStride + colLo, refStride,
                    &intermediate[0], w, intermediateHeight, fh, rnd0);
            else
                mc_horiz_rows_sse2(
                    refPlane + (size_t)rowLo * refStride + colLo, refStride,
                    &intermediate[0], w, intermediateHeight, fh, rnd0);
#else
            for (int r = 0; r < intermediateHeight; r++) {
                const uint8_t *src =
                    refPlane + (size_t)(rowLo + r) * refStride + colLo;
                int16_t *dst = &intermediate[(size_t)r * w];
                for (int c = 0; c < w; c++) {
                    int s = h0 * src[c + 0] + h1 * src[c + 1] +
                            h2 * src[c + 2] + h3 * src[c + 3] +
                            h4 * src[c + 4] + h5 * src[c + 5] +
                            h6 * src[c + 6] + h7 * src[c + 7];
                    dst[c] = (int16_t)((s + rnd0) >> interRound0);
                }
            }
#endif
            AV1_PROF_LEAVE();
        } else {
            /* frame edge: per-sample clipped (spec-literal) */
            AV1_PROF_ENTER(AV1_PROF_MCH);
            for (int r = 0; r < intermediateHeight; r++) {
                int ry = rowLo + r;
                ry = ry < 0 ? 0 : (ry > lastY ? lastY : ry);
                const uint8_t *src = refPlane + (size_t)ry * refStride;
                int16_t *dst = &intermediate[(size_t)r * w];
                for (int c = 0; c < w; c++) {
                    int baseX = xInt + c - 3;
                    int s = 0;
                    for (int tt = 0; tt < 8; tt++) {
                        int cx = baseX + tt;
                        cx = cx < 0 ? 0 : (cx > lastX ? lastX : cx);
                        s += fh[tt] * src[cx];
                    }
                    dst[c] = (int16_t)((s + rnd0) >> interRound0);
                }
            }
            AV1_PROF_LEAVE();
        }

        /* vertical pass in axpy form: accumulate one contiguous
         * intermediate row at a time (exact integer reassociation of
         * sum_t f[t]*intermediate[r+t][c] -- addition commutes).
         * Each inner loop is a contiguous stride-1 axpy -> vectorizes.
         * Direct-store mode (single reference, InterPostRound == 0):
         * the final clipped uint8 value is written straight into the
         * frame plane, skipping the int16 pred round-trip entirely. */
#ifdef AV1_PRED_DUMP
        {
            static int vp_on = -1;
            if (vp_on < 0) vp_on = getenv("AV1_DBG_VP") ? 1 : 0;
            if (vp_on && plane == 0 &&
                d->frame_counter == atoi(getenv("AV1_DBG_VP")) &&
                xInt == atoi(getenv("AV1_DBG_VP_X") ?: "-99999")) {
                fprintf(stderr, "VP taps h=(%d,%d,%d,%d,%d,%d,%d,%d)"
                        " v=(%d,%d,%d,%d,%d,%d,%d,%d)"
                        " ih=%d interm0=(%d,%d,%d,%d) r0=%d r1=%d\n",
                        h0, h1, h2, h3, h4, h5, h6, h7,
                        fv[0], fv[1], fv[2], fv[3], fv[4], fv[5], fv[6], fv[7],
                        intermediateHeight,
                        intermediate[0], intermediate[1], intermediate[2],
                        intermediate[3], interRound0, interRound1);
            }
        }
#endif
        /* PHASE-ZERO VERTICAL (phV == 0): same argument -- fv[3] is the
         * only nonzero tap (128), so output row r is a shift-scale of
         * intermediate row r+3 alone; the other rows' contributions are
         * 0 exactly. Bit-identical for both dst8 (clip) and pred
         * (int16) destinations. */
        if (phV == 0) {
            AV1_PROF_ENTER(AV1_PROF_MCV0);
            /* elementwise (128*src+rnd)>>sh over rows 3..3+h-1 of
             * the intermediate (stride w); dst8 arm clips via the
             * packs+packus double saturation (== clip_pix8, proof at
             * px_pv0_rows). */
            px_pv0_rows(&intermediate[(size_t)3 * w], w, h, interRound1,
                        rnd1, dst8, dst8_stride, dst8 ? NULL : pred);
            AV1_PROF_LEAVE();
        } else if (dst8) {
            AV1_PROF_ENTER(AV1_PROF_MCV);
#ifdef AV1_MC_SIMD
            if (av1_mc_have_avx2())
                mc_vert_rows_avx2(intermediate, w, h, fv, rnd1,
                                  interRound1, dst8, dst8_stride, NULL);
            else
                mc_vert_rows_sse2(intermediate, w, h, fv, rnd1,
                                  interRound1, dst8, dst8_stride, NULL);
#else
            int32_t acc[128];
            for (int r = 0; r < h; r++) {
                for (int c = 0; c < w; c++) acc[c] = 0;
                for (int k = 0; k < 8; k++) {
                    const int16_t *src = &intermediate[(size_t)(r + k) * w];
                    const int fk = fv[k];
                    for (int c = 0; c < w; c++) acc[c] += fk * src[c];
                }
                uint8_t *dst = dst8 + (size_t)r * dst8_stride;
                for (int c = 0; c < w; c++)
                    dst[c] = (uint8_t)av1_clip_pix8(
                        (acc[c] + rnd1) >> interRound1);
            }
#endif
            AV1_PROF_LEAVE();
        } else {
            AV1_PROF_ENTER(AV1_PROF_MCV);
#ifdef AV1_MC_SIMD
            if (av1_mc_have_avx2())
                mc_vert_rows_avx2(intermediate, w, h, fv, rnd1,
                                  interRound1, NULL, 0, pred);
            else
                mc_vert_rows_sse2(intermediate, w, h, fv, rnd1,
                                  interRound1, NULL, 0, pred);
#else
            int32_t acc[128];
            for (int r = 0; r < h; r++) {
                for (int c = 0; c < w; c++) acc[c] = 0;
                for (int k = 0; k < 8; k++) {
                    const int16_t *src = &intermediate[(size_t)(r + k) * w];
                    const int fk = fv[k];
                    for (int c = 0; c < w; c++) acc[c] += fk * src[c];
                }
                int16_t *dst = pred + (size_t)r * w;
                for (int c = 0; c < w; c++)
                    dst[c] = (int16_t)((acc[c] + rnd1) >> interRound1);
            }
#endif
            AV1_PROF_LEAVE();
        }
        av1_mc_path[1 + (rowLo < 0 || rowHi > lastY || colLo < 0 || colHi > lastX)]++;
        return;
    }

    /* ---- general scaled path: spec-literal transcription ---- */
    AV1_PROF_ENTER(AV1_PROF_MCSCL);
    for (int r = 0; r < intermediateHeight; r++) {
        for (int c = 0; c < w; c++) {
            int s = 0;
            int p = startX + stepX * c;
            const int16_t *f = av1_subpel_filters[interpFilterH][(p >> 6) & SUBPEL_MASK];
            int baseY = (startY >> 10) + r - 3;
            int baseX = (p >> 10) - 3;
            const uint8_t *rp = refPlane + (size_t)av1_clip(baseY, 0, lastY) * refStride;
            for (int tt = 0; tt < 8; tt++)
                s += f[tt] * rp[av1_clip(baseX + tt, 0, lastX)];
            intermediate[r * w + c] = av1_round2(s, interRound0);
        }
    }
    for (int r = 0; r < h; r++) {
        if (dst8) {
            uint8_t *dst = dst8 + (size_t)r * dst8_stride;
            for (int c = 0; c < w; c++) {
                int s = 0;
                int p = (startY & 1023) + stepY * r;
                const int16_t *f = av1_subpel_filters[interpFilterV][(p >> 6) & SUBPEL_MASK];
                int base = (p >> 10);
                for (int tt = 0; tt < 8; tt++)
                    s += f[tt] * intermediate[(base + tt) * w + c];
                dst[c] = (uint8_t)av1_clip_pix8(av1_round2(s, interRound1));
            }
        } else {
            for (int c = 0; c < w; c++) {
                int s = 0;
                int p = (startY & 1023) + stepY * r;
                const int16_t *f = av1_subpel_filters[interpFilterV][(p >> 6) & SUBPEL_MASK];
                int base = (p >> 10);
                for (int tt = 0; tt < 8; tt++)
                    s += f[tt] * intermediate[(base + tt) * w + c];
                pred[r * w + c] = (int16_t)av1_round2(s, interRound1);
            }
        }
    }
    av1_mc_path[3]++;
    AV1_PROF_LEAVE();
}

static void block_inter_predict(av1dec_t *d, av1_tile_t *t, int plane,
                                int refIdx, int startX, int startY,
                                int stepX, int stepY, int w, int h,
                                int candRow, int candCol,
                                int16_t *pred, int interRound0,
                                int interRound1,
                                uint8_t *dst8, int dst8_stride) {
    AV1_PROF_ENTER(AV1_PROF_MC);
    block_inter_predict_inner(d, t, plane, refIdx, startX, startY, stepX,
                              stepY, w, h, candRow, candCol, pred,
                              interRound0, interRound1, dst8, dst8_stride);
    AV1_PROF_LEAVE();
}

/* distance weights process (spec 7.11.3.15) */
static void distance_weights(av1dec_t *d, av1_tile_t *t, int candRow,
                             int candCol, int *fwd, int *bck) {
    av1_mi_grid_t *g = &d->mi;
    size_t midx = (size_t)candRow * g->mi_stride + candCol;
    int dist[2];
    for (int refList = 0; refList < 2; refList++) {
        int rf = g->refframes[midx * 2 + refList];
        int h = d->ref_order_hint[d->fr.ref_frame_idx[rf - AV1_LAST_FRAME]];
        int dd = h - d->order_hint;
        if (dd < 0) dd = -dd;
        /* get_relative_dist */
        if (d->seq.enable_order_hint) {
            int m = 1 << (d->seq.order_hint_bits - 1);
            dd = ((h - d->order_hint) & (m - 1)) - ((h - d->order_hint) & m);
            if (dd < 0) dd = -dd;
        } else {
            dd = 0;
        }
        dist[refList] = av1_clip(dd, 0, MAX_FRAME_DISTANCE);
    }
    int d0 = dist[1], d1 = dist[0];
    int order = d0 <= d1;
    int FwdWeight, BckWeight;
    if (d0 == 0 || d1 == 0) {
        FwdWeight = quant_dist_lookup[3][order];
        BckWeight = quant_dist_lookup[3][1 - order];
    } else {
        int i;
        for (i = 0; i < 3; i++) {
            int c0 = quant_dist_weight[i][order];
            int c1 = quant_dist_weight[i][1 - order];
            if (order) {
                if (d0 * c0 > d1 * c1) break;
            } else {
                if (d0 * c0 < d1 * c1) break;
            }
        }
        if (i > 3) i = 3;
        FwdWeight = quant_dist_lookup[i][order];
        BckWeight = quant_dist_lookup[i][1 - order];
    }
    *fwd = FwdWeight;
    *bck = BckWeight;
}

/* mask blend helpers (spec 7.11.3.11/12/14). The Mask array is
 * always LUMA-domain: WEDGE reads the WedgeMasks table directly,
 * DIFFWTD uses the per-block cache filled by the plane-0 invocation. */
/* ---- m: masked-blend SIMD --------------------------------
 * The scalar blend loops called mask_plane_sample per pixel (81M
 * calls on the MV profile -- 5.72% self). Here: per-plane mask
 * BUILD into this scratch (wedge table / diffwtd CmpMask subsampled
 * with the exact round2 averages + per-lookup clamps; the
 * interintra 1d weights inline), then ONE AVX2 pass. 16KB covers
 * every plane geometry (444 chroma = luma dims = max). */
static _Thread_local uint8_t BlendMask[128 * 128];

/* wedge-mask memo: blend_mask_build is a PURE function of
 * (srcM, sw, sh, w, h, subX, subY) -- no block position, no temporal
 * state -- and the same combos recur every block that shares a
 * wedge index + size + plane geometry (hundreds of hits per frame
 * on wedge-heavy 4K content; the APG profile had the rebuild at
 * ~2%). Thread-local exactly like BlendMask itself, so concurrent
 * lanes never share slots. On hit: the exact bytes the rebuild
 * would produce (the build loop below is UNCHANGED and runs once
 * per combo on miss). Bit-exact by construction. 16 slots x 4KB;
 * wedge compound is <= 64x64 (the spec's wedge size limit), the
 * defensive w*h > 4096 fallback keeps the old scratch path.
 * BRAN_NO_BMEMO=1 is the A/B twin (build every time, as before). */
#define BMEM_SLOTS 16
typedef struct {
    int mid, sw, sh, w, h, subX, subY, used;
    uint8_t buf[64 * 64];
} bmem_slot_t;
static _Thread_local bmem_slot_t bmem[BMEM_SLOTS];
static _Thread_local int bmem_rr;

static int blend_avx2_ok(void) {
    static int cached = -1;
    if (cached < 0) {
        const char *e = getenv("BRAN_NO_AVX2BLEND");
        cached = (!e || !*e || !strcmp(e, "0")) &&
                 __builtin_cpu_supports("avx2") ? 1 : 0;
    }
    return cached;
}

static int bmemo_ok(void) {
    static int cached = -1;
    if (cached < 0) {
        const char *e = getenv("BRAN_NO_BMEMO");
        cached = (e && *e && strcmp(e, "0")) ? 0 : 1;
    }
    return cached;
}

/* dst[i*ds + j] = clip8( round2( m*p0 + (64-m)*p1, SH ) )
 * p0/p1 int16 (compound: 12-bit; interintra: pre-clipped 8-bit when
 * CLIP01), epi32 products (max 64*4095 = 262080 -- int16 would
 * wrap). CLIP01 = the interintra branch's Clip1(preds[0]); the dst
 * read (p1 there) is already 8-bit. */
#define BLEND_MASK_KERNEL(NAME, SH)                                          \
__attribute__((target("avx2"), noinline))                                    \
static void NAME(const uint8_t *m, const int16_t *p0, const int16_t *p1,     \
                 uint8_t *dst, int w, int h, int ps0, int ps1, int ds) {     \
    const __m256i c64 = _mm256_set1_epi32(64);                               \
    const __m256i crnd = _mm256_set1_epi32(1 << ((SH) - 1));                 \
    for (int i = 0; i < h; i++) {                                            \
        const uint8_t *mr = m + (size_t)i * w;                               \
        const int16_t *r0 = p0 + (size_t)i * ps0;                            \
        const int16_t *r1 = p1 + (size_t)i * ps1;                            \
        uint8_t *dr = dst + (size_t)i * ds;                                  \
        int j = 0;                                                           \
        for (; j + 8 <= w; j += 8) {                                         \
            __m256i m8 = _mm256_cvtepu8_epi32(                               \
                _mm_loadl_epi64((const __m128i *)(mr + j)));                 \
            __m256i a8 = _mm256_cvtepi16_epi32(                              \
                _mm_loadu_si128((const __m128i *)(r0 + j)));                 \
            __m256i b8 = _mm256_cvtepi16_epi32(                              \
                _mm_loadu_si128((const __m128i *)(r1 + j)));                 \
            __m256i v = _mm256_add_epi32(                                    \
                _mm256_mullo_epi32(m8, a8),                                  \
                _mm256_mullo_epi32(_mm256_sub_epi32(c64, m8), b8));          \
            v = _mm256_srai_epi32(_mm256_add_epi32(v, crnd), SH);            \
            /* pack lane fix: 256-bit packs do not cross 128-bit lanes;      \
             * pre-swap halves so the low 128 gets [v0-3, v4-7] (see the     \
 * verify harness -- first cut emitted v0-3 twice) */        \
            __m256i vsw = _mm256_permute2x128_si256(v, v, 1);                \
            __m256i w16 = _mm256_packus_epi32(v, vsw);                       \
            __m256i w8 = _mm256_packus_epi16(w16, w16);                      \
            _mm_storel_epi64((__m128i *)(dr + j),                            \
                             _mm256_castsi256_si128(w8));                    \
        }                                                                    \
        for (; j < w; j++) {                                                 \
            int v = (int)mr[j] * r0[j] + (64 - (int)mr[j]) * r1[j];          \
            v = (v + (1 << ((SH) - 1))) >> (SH);                             \
            if (v < 0) v = 0;                                                \
            if (v > 255) v = 255;                                            \
            dr[j] = (uint8_t)v;                                              \
        }                                                                    \
    }                                                                        \
}
BLEND_MASK_KERNEL(blend_mask_sh10_avx2, 10)   /* compound: pr=4, 12-bit */
#undef BLEND_MASK_KERNEL

/* interintra twin (shift 6, pr=0): p0 = pred_tmp[0] through Clip1
 * (the scalar loop's av1_clip_pix8(pred_tmp[0])), p1 = the 8-bit
 * dst plane read in place. */
__attribute__((target("avx2"), noinline))
static void blend_mask_sh6_clip_avx2(const uint8_t *m,
                                     const int16_t *p0, const uint8_t *p1,
                                     uint8_t *dst, int w, int h,
                                     int ps0, int ps1, int ds) {
    const __m256i c64 = _mm256_set1_epi32(64);
    const __m256i crnd = _mm256_set1_epi32(1 << 5);
    for (int i = 0; i < h; i++) {
        const uint8_t *mr = m + (size_t)i * w;
        const int16_t *r0 = p0 + (size_t)i * ps0;
        const uint8_t *r1 = p1 + (size_t)i * ps1;
        uint8_t *dr = dst + (size_t)i * ds;
        int j = 0;
        for (; j + 8 <= w; j += 8) {
            __m256i m8 = _mm256_cvtepu8_epi32(
                _mm_loadl_epi64((const __m128i *)(mr + j)));
            __m128i a16 = _mm_loadu_si128((const __m128i *)(r0 + j));
            /* Clip1 = saturate 0..255: pred_tmp holds the RAW MC
             * output -- it can be slightly NEGATIVE (the verify
             * harness caught Kp0=-2 with a signed-min-only clip) */
            __m128i aclip = _mm_min_epi16(
                _mm_max_epi16(a16, _mm_setzero_si128()),
                _mm_set1_epi16(255));
            __m256i a8 = _mm256_cvtepi16_epi32(aclip);
            __m256i b8 = _mm256_cvtepu8_epi32(
                _mm_loadl_epi64((const __m128i *)(r1 + j)));
            __m256i v = _mm256_add_epi32(
                _mm256_mullo_epi32(m8, b8),
                _mm256_mullo_epi32(_mm256_sub_epi32(c64, m8), a8));
            v = _mm256_srai_epi32(_mm256_add_epi32(v, crnd), 6);
            /* pack lane fix (same as the sh10 macro above) */
            __m256i vsw = _mm256_permute2x128_si256(v, v, 1);
            __m256i w16 = _mm256_packus_epi32(v, vsw);
            __m256i w8 = _mm256_packus_epi16(w16, w16);
            _mm_storel_epi64((__m128i *)(dr + j),
                             _mm256_castsi256_si128(w8));
        }
        for (; j < w; j++) {
            int a = r0[j];
            if (a < 0) a = 0;
            if (a > 255) a = 255;
            int v = (int)mr[j] * r1[j] + (64 - (int)mr[j]) * a;
            v = (v + 32) >> 6;
            dr[j] = (uint8_t)v;   /* 0..255 by construction */
        }
    }
}

/* FIX: the faithful mask SOURCE resolver -- replicates
 * mask_luma_sample's decision tree exactly (compound_type == 2 ->
 * the wedge table for this MiSize; else a cached CmpMask if one was
 * built this tile; else the constant 32). Returns NULL + *pconst=32
 * for the degenerate branch so the caller fills constant. */
static const uint8_t *mask_src_resolve(av1_tile_t *t, int *sw, int *sh_,
                                       int *pconst, int *pmid) {
    *pconst = -1;
    *pmid = 0;              /* 0 = per-block content: never memo */
    if (t->compound_type == 2) {
        const av1_wedge_bs_t *wb = &av1_wedge_masks[t->MiSize];
        *sw = wb->w; *sh_ = wb->h;
        /* the wedge-table entry is IMMUTABLE content -- a
         * stable id stands in for the (wb, sign, index) source so
         * the blend-mask memo can never alias a mutable buffer
         * (the first memo's CmpMask pointer-key bug: same address,
         * per-block content -> stale bytes -> hash divergence). */
        *pmid = 1 + (t->MiSize << 5) + (t->wedge_sign << 4)
                  + t->wedge_index;
        return wb->masks[t->wedge_sign][t->wedge_index];
    }
    if (t->CmpMaskW > 0 && t->CmpMaskH > 0) {
        *sw = t->CmpMaskW; *sh_ = t->CmpMaskH;
        return t->CmpMask;
    }
    *pconst = 32;
    return NULL;
}

/* Build the plane mask into BlendMask: subsample srcM (dims sw x sh)
 * with the exact per-lookup clamps + round2 averages of
 * mask_plane_sample. Returns a pointer the caller blends from
 * (either BlendMask or srcM directly when no subsampling is needed
 * and dims match -- zero build cost for 444/luma). */
static const uint8_t *blend_mask_build(int plane, int subX, int subY,
                                       int w, int h,
                                       const uint8_t *srcM, int sw,
                                       int sh_, int mid) {
    if (!subX && !subY && sw == w && sh_ == h)
        return srcM;   /* identity: blend straight from the source */
    /* memo hit: mid identifies the IMMUTABLE source (wedge
     * table entry); mid==0 (per-block CmpMask content) never memos */
    if (bmemo_ok() && mid && w <= 64 && h <= 64) {
        for (int i = 0; i < BMEM_SLOTS; i++) {
            bmem_slot_t *B = &bmem[i];
            if (B->used && B->mid == mid && B->sw == sw &&
                B->sh == sh_ && B->w == w && B->h == h &&
                B->subX == subX && B->subY == subY)
                return B->buf;
        }
    }
    uint8_t *dst = BlendMask;
    for (int i = 0; i < h; i++) {
        for (int j = 0; j < w; j++) {
            int ly, lx, v;
            if (!subX && !subY) {
                ly = i; if (ly >= sh_) ly = sh_ - 1;
                lx = j; if (lx >= sw) lx = sw - 1;
                v = srcM[(size_t)ly * sw + lx];
            } else if (subX && !subY) {
                ly = i; if (ly >= sh_) ly = sh_ - 1;
                int x0 = 2 * j, x1 = 2 * j + 1;
                if (x0 >= sw) x0 = sw - 1;
                if (x1 >= sw) x1 = sw - 1;
                v = av1_round2(srcM[(size_t)ly * sw + x0] +
                               srcM[(size_t)ly * sw + x1], 1);
            } else if (!subX && subY) {
                int y0 = 2 * i, y1 = 2 * i + 1;
                if (y0 >= sh_) y0 = sh_ - 1;
                if (y1 >= sh_) y1 = sh_ - 1;
                lx = j; if (lx >= sw) lx = sw - 1;
                v = av1_round2(srcM[(size_t)y0 * sw + lx] +
                               srcM[(size_t)y1 * sw + lx], 1);
            } else {
                int y0 = 2 * i, y1 = 2 * i + 1;
                int x0 = 2 * j, x1 = 2 * j + 1;
                if (y0 >= sh_) y0 = sh_ - 1;
                if (y1 >= sh_) y1 = sh_ - 1;
                if (x0 >= sw) x0 = sw - 1;
                if (x1 >= sw) x1 = sw - 1;
                v = av1_round2(srcM[(size_t)y0 * sw + x0] +
                               srcM[(size_t)y0 * sw + x1] +
                               srcM[(size_t)y1 * sw + x0] +
                               srcM[(size_t)y1 * sw + x1], 2);
            }
            dst[(size_t)i * w + j] = (uint8_t)v;
        }
    }
    /* memo store: remember this combo's bytes (built by the
     * UNCHANGED loop above -- either copy into a slot or, when the
     * build ran directly into a slot buffer, just latch the key) */
    if (bmemo_ok() && mid && w <= 64 && h <= 64) {
        int victim = -1;
        for (int i = 0; i < BMEM_SLOTS && victim < 0; i++)
            if (!bmem[i].used) victim = i;
        if (victim < 0) victim = bmem_rr++ & (BMEM_SLOTS - 1);
        bmem_slot_t *B = &bmem[victim];
        if (dst != B->buf)
            memcpy(B->buf, dst, (size_t)w * h);
        B->mid = mid; B->sw = sw; B->sh = sh_;
        B->w = w; B->h = h; B->subX = subX; B->subY = subY;
        B->used = 1;
        return B->buf;
    }
    return dst;
}

static inline int mask_luma_sample(av1_tile_t *t, int ly, int lx) {
    if (t->compound_type == 2) {
        const av1_wedge_bs_t *wb = &av1_wedge_masks[t->MiSize];
        if (ly >= wb->h) ly = wb->h - 1;
        if (lx >= wb->w) lx = wb->w - 1;
        return wb->masks[t->wedge_sign][t->wedge_index]
                        [(size_t)ly * wb->w + lx];
    }
    if (t->CmpMaskW > 0 && t->CmpMaskH > 0) {
        if (ly >= t->CmpMaskH) ly = t->CmpMaskH - 1;
        if (lx >= t->CmpMaskW) lx = t->CmpMaskW - 1;
        return t->CmpMask[(size_t)ly * t->CmpMaskW + lx];
    }
    return 32;   /* defensive: uninitialized mask -> 50/50 blend */
}

static inline int mask_plane_sample(av1dec_t *d, av1_tile_t *t, int plane,
                                     int y, int x) {
    const int subX = plane ? d->seq.subsampling_x : 0;
    const int subY = plane ? d->seq.subsampling_y : 0;
    if (!subX && !subY)
        return mask_luma_sample(t, y, x);
    if (subX && !subY)
        return av1_round2(mask_luma_sample(t, y, 2 * x) +
                          mask_luma_sample(t, y, 2 * x + 1), 1);
    if (!subX && subY)
        return av1_round2(mask_luma_sample(t, 2 * y, x) +
                          mask_luma_sample(t, 2 * y + 1, x), 1);
    return av1_round2(mask_luma_sample(t, 2 * y, 2 * x) +
                      mask_luma_sample(t, 2 * y, 2 * x + 1) +
                      mask_luma_sample(t, 2 * y + 1, 2 * x) +
                      mask_luma_sample(t, 2 * y + 1, 2 * x + 1), 2);
}

/* DFD v3 (the inter-bleed final round): the native-geometry inter
 * prediction scratch. Under v3 the WHOLE inter prediction -- MC,
 * compound/interintra blends, OBMC -- computes at the block's
 * NATIVE geometry into this per-thread u8 scratch (the exact
 * samples the native lane would put in its plane; the reference
 * slots are native reconstructions, so every kernel is the native
 * lane's own and the pred is bit-identical to the native plane).
 * The tail then folds it once into the fit plane and records the
 * quad-phase strips (odd rows / odd cols / even rows) --
 * nec_write_recon overwrites those with pred+Residual per TU. */
static _Thread_local uint8_t v3_pred_scratch[3][128 * 128];
static _Thread_local struct {
    const uint8_t *live;            /* NULL when no v3 pred is live */
    int x, y, w, h;                 /* the block's NATIVE geometry */
} v3_pred_state[3];

/* compute_prediction's interintra arm: preload the scratch with the
 * block's NATIVE intra pred (av1_predict_intra ran nostore -- see
 * d->dfd3_nostore) so predict_inter's blend reads it as pred1. */
void av1_inter_v3_preset(int plane, int x, int y, int w, int h,
                         const int16_t *pred_native) {
    v3_pred_state[plane].live = v3_pred_scratch[plane];
    v3_pred_state[plane].x = x; v3_pred_state[plane].y = y;
    v3_pred_state[plane].w = w; v3_pred_state[plane].h = h;
    uint8_t *dstp = v3_pred_scratch[plane];
    for (int i = 0; i < h; i++) {
        const int16_t *srow = pred_native + (size_t)i * w;
        uint8_t *drow = dstp + (size_t)i * w;
        for (int j = 0; j < w; j++) {
            int v = srow[j];
            drow[j] = (uint8_t)(v < 0 ? 0 : (v > 255 ? 255 : v));
        }
    }
}

/* nec_write_recon's view of the live v3 pred (NULL = none). Per
 * PLANE: compute_prediction predicts luma then both chromas before
 * any TU's reconstruct runs, so a single scratch would serve the
 * luma TUs the last chroma's pred. */
const uint8_t *av1_inter_v3_pred(int plane, int *x, int *y, int *w,
                                int *h) {
    if (!v3_pred_state[plane].live) return NULL;
    *x = v3_pred_state[plane].x; *y = v3_pred_state[plane].y;
    *w = v3_pred_state[plane].w; *h = v3_pred_state[plane].h;
    return v3_pred_state[plane].live;
}

/* the v3 tail: fold the native pred into the fit plane (the same
 * round-half-even 2x2 area average as the intra fold-store; mean-
 * zero rounding, no chainable bias) + the pred-only quad-phase
 * strips. Runs ONCE per block after MC/blend/OBMC are final. */
static void dfdv3_pred_tail(av1dec_t *d, int plane, int x, int y,
                            int w, int h) {
    int subX = plane ? d->seq.subsampling_x : 0;
    int subY = plane ? d->seq.subsampling_y : 0;
    int pw = (d->mi.mi_cols * AV1_MI_SIZE) >> subX;
    int ph = (d->mi.mi_rows * AV1_MI_SIZE) >> subY;
    const uint8_t *s = v3_pred_scratch[plane];
    int ps = w;
    uint8_t *base = d->cur[plane];
    int stride = plane ? d->c_stride : d->y_stride;
    int xh = x >> 1, yh = y >> 1;
    /* DFD v10: the fold's residue (s - 4*v) lands in the ec_qres
     * plane so a SKIP inter TU's CfL co-site read is exact (the
     * skip TUs never reach reconstruct, so this fold is their FINAL
     * value; TUs with a residual are overwritten by nec_write_recon's
     * exact fold + residue). Inert on the true v3 lane (no ec_qres
     * allocation there -- the rqp test). */
    int8_t *rqp = (plane == 0 && d->ec_qres)
        ? d->ec_qres + (size_t)yh * d->ec_qres_stride + xh : NULL;
    for (int i = 0; i < (h >> 1); i++) {
        uint8_t *rp = base + (size_t)(yh + i) * stride + xh;
        int8_t *rq2 = rqp
            ? rqp + (size_t)i * d->ec_qres_stride : NULL;
        const uint8_t *r0 = s + (size_t)(2 * i) * ps;
        const uint8_t *r1 = r0 + ps;
        for (int j = 0; j < (w >> 1); j++) {
            int sum = r0[2 * j] + r0[2 * j + 1] + r1[2 * j] +
                      r1[2 * j + 1];
            int v = (sum + 2) >> 2;
            if ((sum & 3) == 2 && (v & 1)) v--;   /* half-to-even */
            rp[j] = (uint8_t)av1_clip_pix8(v);
            if (rq2) rq2[j] = (int8_t)(sum - 4 * v);
        }
    }
    {   /* every odd native row (the direct-slot mirror) */
        int ds3 = 0;
        uint8_t *dsBase = NULL;
        if (av1_v3ds_live(d)) {
            ds3 = plane ? d->v3_dstride / 2 : d->v3_dstride;
            dsBase = d->v3_dslot[plane];
        }
        for (int r = 1; r < h; r += 2) {
            if (y + r >= ph) break;
            uint8_t *rowc = d->ec_shadow[plane] +
                (size_t)((y + r) >> 1) * d->ec_sstride[plane];
            uint8_t *drow = dsBase
                ? dsBase + (size_t)(y + r) * ds3 + x : NULL;
            const uint8_t *srow = s + (size_t)r * ps;
            for (int c = 0; c < w && x + c < pw; c++) {
                rowc[x + c] = srow[c];
                if (drow) drow[c] = srow[c];
            }
        }
    }
    if (x + w - 1 < pw) {                     /* the right column */
        uint8_t *colp =
            d->ec_colsh[plane] + (size_t)((x + w - 1) >> 1);
        for (int r = 0; r < h && y + r < ph; r++)
            colp[(size_t)(y + r) * d->ec_csstride[plane]] =
                s[(size_t)r * ps + (w - 1)];
    }
    if (av1_v3ds_live(d)) {                   /* the even rows:
                                                * DIRECT into the slot */
        int ds3 = plane ? d->v3_dstride / 2 : d->v3_dstride;
        uint8_t *dsBase = d->v3_dslot[plane];
        for (int r = 0; r < h; r += 2) {
            if (y + r >= ph) break;
            uint8_t *rr = dsBase + (size_t)(y + r) * ds3 + x;
            const uint8_t *srow = s + (size_t)r * ps;
            for (int c = 0; c < w && x + c < pw; c++)
                rr[c] = srow[c];
        }
    } else if (d->ec_row2[plane]) {
        for (int r = 0; r < h; r += 2) {
            if (y + r >= ph) break;
            uint8_t *rr = d->ec_row2[plane] +
                (size_t)((y + r) >> 1) * d->ec_r2stride[plane];
            const uint8_t *srow = s + (size_t)r * ps;
            for (int c = 0; c < w && x + c < pw; c++)
                rr[x + c] = srow[c];
        }
    }
}

/* predict_inter entry (spec 7.11.3.1) */
void av1_predict_inter(av1_tile_t *t, int plane, int x, int y,
                       int w, int h, int cand_row, int cand_col) {
    av1dec_t *d = t->d;
    av1_mi_grid_t *g = &d->mi;
    /* DFD: the whole inter pipeline is dimension-agnostic BELOW this
     * point (the MC kernels take whatever geometry they are given;
     * dst/stride derive from d->cur which is already the half plane),
     * so the ONLY change is the coordinate system itself: block
     * position and extent halve, and the grid MVs (full-res 1/8-pel)
     * halve into the plane's own 1/8-pel units -- a <=1/16-full-pel
     * phase error, sub-visual at any 2x downscale. */
    int fit_sh = av1_pfit(d, plane);   /* DFD v6: per-plane -- luma
     * folds, chroma native (av1_pfit); the halving below is the
     * FOLDED-plane branch and simply never fires for v6 chroma. */
    /* DFD v10 (the fifteenth round): the LUMA inter prediction runs
     * at the block's NATIVE geometry over the native-luma reference
     * slots (the exact-inter tier) -- the same scratch path the v3
     * lane pioneered, keyed luma-only so the chroma keeps the
     * certified v6/v7 coded-native chain verbatim. */
    int v3 = (d->fit_sh && d->dfd_v3) || av1_dfd_v10_plane(d, plane);
    if (v3) {
        if (t->use_intrabc) return;   /* outside the DFD profile gate;
                                       * unreachable by construction */
        /* DFD v3: NO halving -- the prediction computes at the
         * block's NATIVE geometry into v3_pred_scratch (dst below)
         * and the tail folds it once. Interintra blocks' intra part
         * (compute_prediction, nostore) pre-filled the scratch. */
        v3_pred_state[plane].live = v3_pred_scratch[plane];
        v3_pred_state[plane].x = x; v3_pred_state[plane].y = y;
        v3_pred_state[plane].w = w; v3_pred_state[plane].h = h;
    } else if (fit_sh) {
        if (t->use_intrabc) return;   /* outside the DFD profile gate;
                                       * unreachable by construction */
        x >>= 1; y >>= 1; w >>= 1; h >>= 1;
    }
    size_t midx = (size_t)cand_row * g->mi_stride + cand_col;
    int isCompound = g->refframes[midx * 2 + 1] > AV1_INTRA_FRAME;
#ifdef AV1_PRED_DUMP
    {
        static int pi_on = -1;
        if (pi_on < 0) pi_on = getenv("AV1_DBG_MCI") ? 1 : 0;
        if (pi_on && plane == 0 && d->frame_counter == atoi(getenv("AV1_DBG_MCI"))) {
            int rf = g->refframes[midx * 2];
            int ri = rf > AV1_INTRA_FRAME
                         ? d->fr.ref_frame_idx[rf - AV1_LAST_FRAME] : -2;
            fprintf(stderr,
                    "MCI f%d mi(%d,%d) pl=%d xy=(%d,%d) wh=(%d,%d) ref=%d"
                    " refIdx=%d valid=%d mv=(%d,%d) ic=%d intrabc=%d\n",
                    d->frame_counter, cand_row, cand_col, plane, x, y, w, h,
                    rf, ri, ri >= 0 ? d->ref_valid[ri] : -1,
                    g->mvs[midx * 4], g->mvs[midx * 4 + 1], isCompound,
                    t->use_intrabc);
        }
    }
#endif
    int interRound0 = 3;
    int interRound1 = isCompound ? 7 : 11;
    int interPostRound = 2 * FILTER_BITS - (interRound0 + interRound1);
    if (d->seq.bit_depth == 12) interRound0 += 2;
    if (d->seq.bit_depth == 12 && !isCompound) interRound1 -= 2;

    /* LOCALWARP estimation (spec 7.11.3.1 steps 2-3): plane 0 only.
     * There is exactly one plane-0 invocation per block (compute_
     * prediction uses whole-block regions; sub-8x4 regions only occur
     * for sub-8x8 blocks which can never signal LOCALWARP), so no
     * per-block reset is needed -- chroma invocations reuse these. */
    if (plane == 0 && t->motion_mode == 2) {
        t->LocalValid = av1_warp_estimate(t, t->LocalWarpParams);
        if (t->LocalValid) {
            t->LocalValid = av1_setup_shear(t->LocalWarpParams,
                                            &t->warp_alpha, &t->warp_beta,
                                            &t->warp_gamma, &t->warp_delta);
        }
    }

    av1_mv_t mv;
    int refIdx;
    int nrefs = 1 + isCompound;

    /* Single-reference blocks (InterPostRound == 0): let MC write the
     * final clipped samples straight into the frame plane, skipping the
     * int16 pred_tmp round-trip and the copy loop below. Bit-exact:
     * the old final loop did clip_pix8(pred_tmp[0]) and the vertical
     * pass/copy path now produces exactly that value on store. */
    uint8_t *dst;
    int stride;
    if (v3) {
        dst = v3_pred_scratch[plane];  /* the native pred lands here;
                                        * the tail folds it into the
                                        * plane */
        stride = w;
    } else {
        dst = d->cur[plane] + (size_t)y *
              (plane ? d->c_stride : d->y_stride) + x;
        stride = plane ? d->c_stride : d->y_stride;
    }
    int direct = (nrefs == 1) && !t->use_intrabc && !t->interintra;

#ifdef AV1_PRED_DUMP
    /* compound-block full dump (AV1_DBG_CMPDUMP=f:os:dir): every
     * compound block in the targeted frame gets a header + both
     * pred_tmp arrays + final dst dumped for Python verification. */
    int dbg_cmpdump = 0;
    FILE *dbg_cmpf = NULL;
    {
        static int cd_on = -1, cd_fc = -1, cd_os = -1;
        static char cd_dir[400];
        if (cd_on < 0) {
            const char *e = getenv("AV1_DBG_CMPDUMP");
            if (e && sscanf(e, "%d:%d:%399s", &cd_fc, &cd_os, cd_dir) == 3)
                cd_on = 1;
            else cd_on = 0;
        }
        if (cd_on && d->frame_counter == cd_fc &&
            d->obu_seq == cd_os && nrefs == 2) {
            char path[500];
            snprintf(path, sizeof path, "%s/cmpblk.bin", cd_dir);
            dbg_cmpf = fopen(path, "ab");
            if (dbg_cmpf) dbg_cmpdump = 1;
        }
    }
    int dbg_sx[2] = { 0, 0 }, dbg_sy[2] = { 0, 0 };
    int dbg_ri[2] = { -3, -3 };
    int dbg_ifh = -1, dbg_ifv = -1;
#endif

    for (int refList = 0; refList < nrefs; refList++) {
        int refFrame = g->refframes[midx * 2 + refList];
        if (refList == 0) {
            mv.row = g->mvs[midx * 4];
            mv.col = g->mvs[midx * 4 + 1];
        } else {
            mv.row = g->mvs[midx * 4 + 2];
            mv.col = g->mvs[midx * 4 + 3];
        }
        if (fit_sh && !v3) { mv.row >>= 1; mv.col >>= 1; }   /* DFD
            * (v3: the NATIVE mv -- the whole MC below runs at the
            * native geometry over the native-reference slots) */
        if (refFrame <= AV1_INTRA_FRAME && !t->use_intrabc) {
            /* interintra second "ref" handled elsewhere. MUST NOT catch
             * intrabc blocks: those carry RefFrame[0] == INTRA_FRAME but
             * predict from the CURRENT frame (refIdx -1, spec 7.11.3.1
             * step 9) -- skipping them zeroed the prediction (sosorry
             * f24+ keyframe intrabc blocks decoded as zeros+residual). */
            /* libc cut: sx_fill_x (idiom-opaque switch;
             * sizes w*h*2 are powers <= 2048 for every TX geometry,
             * the >2K spans fall to the amortized libc default) */
            sx_fill_x(pred_tmp[refList], 0,
                      sizeof(int16_t) * (size_t)w * (size_t)h);
            continue;
        }
        if (t->use_intrabc) {
            refIdx = -1;
        } else {
            refIdx = d->fr.ref_frame_idx[refFrame - AV1_LAST_FRAME];
        }

        /* useWarp derivation (spec 7.11.3.1 step 7) */
        int useWarp = 0;
        const int *warpParams = NULL;
        int wa, wb, wg, wd;
        if (w >= 8 && h >= 8 && !d->fr.force_integer_mv &&
            !t->use_intrabc) {
            if (t->motion_mode == 2 && t->LocalValid) {
                useWarp = 1;
                warpParams = t->LocalWarpParams;
                wa = t->warp_alpha; wb = t->warp_beta;
                wg = t->warp_gamma; wd = t->warp_delta;
            } else if ((t->YMode == 3 /* GLOBALMV */ ||
                        t->YMode == 14 /* GLOBAL_GLOBALMV */) &&
                       d->fr.gm_type[refFrame] > 1 /* ROTZOOM/AFFINE */ &&
                       !av1_ref_is_scaled(d, refFrame)) {
                /* perf hoist (the gmv_cache idiom): gm_params[refFrame]
                 * is a FRAME constant and av1_setup_shear is pure, so
                 * the shear quadruple is cached per (frame, ref) in the
                 * tile -- the per-block call (1.6M on the seek corpus)
                 * becomes one derivation per (frame, ref) pair. The
                 * cached values are the function's exact outputs for
                 * these inputs: bit-exact by construction. */
                int gsc = d->frame_counter;
                if (t->gshear_cache_frame != gsc
                    || t->gshear_cache_ref != refFrame
                    || t->gshear_cache_dec != d) {
                    t->gshear_cache_frame = gsc;
                    t->gshear_cache_ref = refFrame;
                    t->gshear_cache_dec = d;
                    t->gshear_cache_valid = av1_setup_shear(
                        d->fr.gm_params[refFrame],
                        &t->gshear_a, &t->gshear_b,
                        &t->gshear_g, &t->gshear_d);
                }
                if (t->gshear_cache_valid) {
                    useWarp = 2;
                    warpParams = d->fr.gm_params[refFrame];
                    wa = t->gshear_a; wb = t->gshear_b;
                    wg = t->gshear_g; wd = t->gshear_d;
                }
            }
        }

        if (useWarp) {
            /* block warp process (spec 7.11.3.5), per 8x8 chunk */
            AV1_PROF_ENTER(AV1_PROF_PWARP);
            for (int i8 = 0; i8 <= (h - 1) >> 3; i8++)
                for (int j8 = 0; j8 <= (w - 1) >> 3; j8++)
                    av1_block_warp(d, plane, refIdx, x, y, i8, j8, w, h,
                                   warpParams, wa, wb, wg, wd,
                                   interRound0, interRound1,
                                   direct && refList == 0 ? dst : NULL,
                                   stride, pred_tmp[refList]);
            AV1_PROF_LEAVE();
        } else {
            int startX, startY, stepX, stepY;
            mv_scaling(d, plane, refIdx, x, y, mv, &startX, &startY, &stepX, &stepY);
#ifdef AV1_PRED_DUMP
            if (dbg_cmpdump) {
                dbg_sx[refList] = startX;
                dbg_sy[refList] = startY;
                dbg_ri[refList] = refIdx;
            }
#endif
            block_inter_predict(d, t, plane, refIdx, startX, startY, stepX, stepY,
                                w, h, cand_row, cand_col, pred_tmp[refList],
                                interRound0, interRound1,
                                direct && refList == 0 ? dst : NULL, stride);
#ifdef AV1_PRED_DUMP
            {
                static int mcd_on = -1, mcd_fc = -1, mcd_os = -1,
                           mcd_r = -1, mcd_c = -1;
                if (mcd_on < 0) {
                    const char *e = getenv("AV1_DBG_MCOUT");
                    if (e)
                        mcd_on = sscanf(e, "%d,%d,%d,%d", &mcd_fc, &mcd_os,
                                        &mcd_r, &mcd_c) == 4;
                    else mcd_on = 0;
                }
                if (mcd_on && d->frame_counter == mcd_fc &&
                    d->obu_seq == mcd_os && plane != 0 &&
                    cand_row == mcd_r && cand_col == mcd_c) {
                    fprintf(stderr, "MCOUT pl%d mi(%d,%d) %dx%d:\n", plane,
                            cand_row, cand_col, w, h);
                    for (int i = 0; i < h; i++) {
                        for (int j = 0; j < w; j++)
                            fprintf(stderr, "%3d ",
                                    dst[(size_t)i * stride + j]);
                        fprintf(stderr, "\n");
                    }
                }
            }
#endif
#ifdef AV1_PRED_DUMP
            {
                static int pb_on = -1;
                if (pb_on < 0) pb_on = getenv("AV1_DBG_MCO") ? 1 : 0;
                if (pb_on && plane == 0 &&
                    d->frame_counter == atoi(getenv("AV1_DBG_MCO"))) {
                    int pmin = 255, pmax = 0;
                    for (int i = 0; i < h; i++) {
                        const uint8_t *rp = dst + (size_t)i * stride;
                        for (int j = 0; j < w; j++) {
                            int v = rp[j];
                            if (v < pmin) pmin = v;
                            if (v > pmax) pmax = v;
                        }
                    }
                    fprintf(stderr,
                            "MCO f%d mi(%d,%d) xy=(%d,%d) wh=(%d,%d) postMC"
                            " min/max=%d/%d startX=%d startY=%d step=%d,%d\n",
                            d->frame_counter, cand_row, cand_col, x, y, w, h,
                            pmin, pmax, startX, startY, stepX, stepY);
                }
            }
#endif
        }
    }

    if (direct) {
        /* samples already in the frame plane */
        if (t->motion_mode == 1) {
            AV1_PROF_ENTER(AV1_PROF_POBMC);
            av1_obmc(t, plane, w, h, interRound0, interRound1);
            AV1_PROF_LEAVE();
        }
        goto ec_inter;
    }

    AV1_PROF_ENTER(AV1_PROF_PBLEND);
    if (nrefs == 1) {
        if (t->interintra) {
            av1_blend_path[4]++;
            /* Interintra mask blend (spec 7.11.3.14, interintra branch):
             * pred1 = CurrFrame (the INTRA prediction written by
             * compute_prediction BEFORE the MC ran), pred0 = preds[0] =
             * Clip1(Round2(preds[0], InterPostRound)) -- InterPostRound is
             * 0 here (single ref), so this is just Clip1.
             * Mask: wedge_interintra -> the WEDGE mask (7.11.3.11,
             * luma-domain, subsampled for chroma); plain interintra ->
             * the intra mode variant mask (7.11.3.13, per-plane). */
            /* m: build the plane mask once (wedge: the table
             * via blend_mask_build; II modes: the 1d formula inline),
             * then ONE AVX2 pass (shift 6, preds pre-clipped to 8
             * bits: pr=0). Scalar fallback = the original loop. */
            const uint8_t *mp = NULL;
            if (blend_avx2_ok()) {
                if (t->wedge_interintra) {
                    /* scalar mask_luma_sample semantics: the SOURCE
                     * follows compound_type/CmpMask state, NOT
                     * wedge_interintra (battery-caught divergence) */
                    int sw, shh, mc32, mid;
                    const uint8_t *srcM = mask_src_resolve(t, &sw,
                                                           &shh, &mc32,
                                                           &mid);
                    if (mc32 >= 0) {
                        sx_fill_x(BlendMask, 32, (size_t)w * h);
                        mp = BlendMask;
                    } else {
                        mp = blend_mask_build(
                            plane,
                            plane ? d->seq.subsampling_x : 0,
                            plane ? d->seq.subsampling_y : 0,
                            w, h, srcM, sw, shh, mid);
                    }
                } else {
                    int sizeScale = 128 / (h > w ? h : w);
                    for (int i = 0; i < h; i++)
                        for (int j = 0; j < w; j++) {
                            int m;
                            switch (t->interintra_mode) {
                            case 1:  /* II_V_PRED */
                                m = av1_ii_weights_1d[i * sizeScale];
                                break;
                            case 2:  /* II_H_PRED */
                                m = av1_ii_weights_1d[j * sizeScale];
                                break;
                            case 3:  /* II_SMOOTH_PRED */
                                m = av1_ii_weights_1d[(i < j ? i : j) *
                                                      sizeScale];
                                break;
                            default: /* II_DC_PRED */
                                m = 32;
                                break;
                            }
                            BlendMask[(size_t)i * w + j] = (uint8_t)m;
                        }
                    mp = BlendMask;
                }
                blend_mask_sh6_clip_avx2(mp, pred_tmp[0], dst, dst,
                                         w, h, w, stride, stride);
            } else {
            for (int i = 0; i < h; i++) {
                for (int j = 0; j < w; j++) {
                    int m;
                    if (t->wedge_interintra) {
                        m = mask_plane_sample(d, t, plane, i, j);
                    } else {
                        int sizeScale = 128 / (h > w ? h : w);
                        switch (t->interintra_mode) {
                        case 1:  /* II_V_PRED */
                            m = av1_ii_weights_1d[i * sizeScale];
                            break;
                        case 2:  /* II_H_PRED */
                            m = av1_ii_weights_1d[j * sizeScale];
                            break;
                        case 3:  /* II_SMOOTH_PRED */
                            m = av1_ii_weights_1d[(i < j ? i : j) * sizeScale];
                            break;
                        default: /* II_DC_PRED */
                            m = 32;
                            break;
                        }
                    }
                    int pred0 = av1_clip_pix8(pred_tmp[0][i * w + j]);
                    int pred1 = dst[(size_t)i * stride + j];
                    dst[(size_t)i * stride + j] =
                        (uint8_t)av1_round2(m * pred1 + (64 - m) * pred0, 6);
                }
            }
            }
        } else {
            av1_blend_path[5]++;
            for (int i = 0; i < h; i++)
                for (int j = 0; j < w; j++)
                    dst[(size_t)i * stride + j] =
                        (uint8_t)av1_clip_pix8(pred_tmp[0][i * w + j]);
        }
    } else {
        int fwd = 8, bck = 8;
        int ctype = t->compound_type;
        av1_blend_path[ctype]++;
        if (ctype == 1) {   /* COMPOUND_DISTANCE */
            distance_weights(d, t, cand_row, cand_col, &fwd, &bck);
        }
        if (plane == 0 && ctype == 3) {
            /* difference weight mask process (spec 7.11.3.12): the
             * mask is computed from the luma predictions ONLY (the
             * process runs for plane == 0, 7.11.3.1). */
            int bdShift = (d->seq.bit_depth - 8) + interPostRound;
            for (int i = 0; i < h; i++) {
                for (int j = 0; j < w; j++) {
                    int diff = pred_tmp[0][i * w + j] -
                               pred_tmp[1][i * w + j];
                    if (diff < 0) diff = -diff;
                    diff = av1_round2(diff, bdShift);
                    int m = 38 + diff / 16;
                    m = av1_clip(m, 0, 64);
                    t->CmpMask[i * w + j] =
                        (uint8_t)(t->mask_type ? 64 - m : m);
                }
            }
            t->CmpMaskW = w;
            t->CmpMaskH = h;
        }
        if (ctype == 0) {
            /* the compound average (100% of blend-path census on
             * perf_1080, 141165 blocks vs 0 for every other kind) is
             * elementwise clip8(round2(p0+p1, 1+InterPostRound)) ->
             * px_blend_avg. Bit-exact for ALL int16 inputs (proof at
             * the kernel); ctype 1/2/3 keep the per-pixel loop. */
            px_blend_avg(pred_tmp[0], pred_tmp[1], dst, w, h, stride,
                         1 + interPostRound, 1 << interPostRound);
        } else {
        /* m: ctype 2/3 rows go through the mask build + ONE
         * AVX2 pass (shift 10: pr=4 on the compound path, 12-bit
         * preds, epi32 products). ctype 1/else keep their scalar
         * rows (distance/avg already have their own fast paths). */
        if ((ctype == 2 || ctype == 3) && blend_avx2_ok()) {
            /* the resolver replicates mask_luma_sample's tree for
             * BOTH ctypes (the ctype-3/CmpMaskW==0 degenerate case
             * returns the constant 32, exactly like scalar) */
            int sw, shh, mc32, mid;
            const uint8_t *srcM = mask_src_resolve(t, &sw, &shh,
                                                   &mc32, &mid);
            if (mc32 >= 0) {
                sx_fill_x(BlendMask, 32, (size_t)w * h);
                blend_mask_sh10_avx2(BlendMask, pred_tmp[0],
                                     pred_tmp[1], dst, w, h, w, w,
                                     stride);
            } else {
                const uint8_t *mp = blend_mask_build(
                    plane,
                    plane ? d->seq.subsampling_x : 0,
                    plane ? d->seq.subsampling_y : 0,
                    w, h, srcM, sw, shh, mid);
                blend_mask_sh10_avx2(mp, pred_tmp[0], pred_tmp[1],
                                     dst, w, h, w, w, stride);
            }
        } else {
        for (int i = 0; i < h; i++) {
            for (int j = 0; j < w; j++) {
                int v;
                if (ctype == 1)
                    v = av1_round2(fwd * pred_tmp[0][i * w + j] +
                                   bck * pred_tmp[1][i * w + j],
                                   4 + interPostRound);
                else if (ctype == 2 || ctype == 3) {
                    /* mask blend process (spec 7.11.3.14) */
                    int m = mask_plane_sample(d, t, plane, i, j);
                    v = av1_round2(m * pred_tmp[0][i * w + j] +
                                   (64 - m) * pred_tmp[1][i * w + j],
                                   6 + interPostRound);
                }
                else
                    v = av1_round2(pred_tmp[0][i * w + j] +
                                   pred_tmp[1][i * w + j],
                                   1 + interPostRound);
                dst[(size_t)i * stride + j] = (uint8_t)av1_clip_pix8(v);
            }
        }
        }
        }
#ifdef AV1_PRED_DUMP
        if (dbg_cmpdump) {
            size_t m2 = (size_t)cand_row * g->mi_stride + cand_col;
            int ifh = g->interp_filters[m2 * 2 + 1];
            int ifv = g->interp_filters[m2 * 2];
            if (w <= 4) {
                if (ifh == AV1_EIGHTTAP || ifh == AV1_EIGHTTAP_SHARP) ifh = 4;
                else if (ifh == AV1_EIGHTTAP_SMOOTH) ifh = 5;
            }
            if (h <= 4) {
                if (ifv == AV1_EIGHTTAP || ifv == AV1_EIGHTTAP_SHARP) ifv = 4;
                else if (ifv == AV1_EIGHTTAP_SMOOTH) ifv = 5;
            }
            dbg_ifh = ifh; dbg_ifv = ifv;
            fprintf(dbg_cmpf,
                    "BLOCK %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d "
                    "%d %d %d %d %d %d %d %d %d %d %d %d\n",
                    d->frame_counter, d->obu_seq, plane, cand_row, cand_col, w, h,
                    g->refframes[m2 * 2], g->refframes[m2 * 2 + 1],
                    g->mvs[m2 * 4], g->mvs[m2 * 4 + 1],
                    g->mvs[m2 * 4 + 2], g->mvs[m2 * 4 + 3],
                    ctype, fwd, bck, t->YMode,
                    dbg_ifv, dbg_ifh, dbg_ri[0], dbg_ri[1],
                    dbg_sx[0], dbg_sy[0], dbg_sx[1], dbg_sy[1],
                    interRound0, interRound1);
            fwrite(pred_tmp[0], sizeof(int16_t), (size_t)w * h, dbg_cmpf);
            fwrite(pred_tmp[1], sizeof(int16_t), (size_t)w * h, dbg_cmpf);
            for (int i = 0; i < h; i++)
                fwrite(dst + (size_t)i * stride, 1, w, dbg_cmpf);
            fclose(dbg_cmpf);
            dbg_cmpdump = 0;
        }
#endif
    }
    /* OBMC (spec 7.11.3.9): blend overlapped neighbor predictions over
     * the just-stored block prediction. */
    if (t->motion_mode == 1) {
        AV1_PROF_ENTER(AV1_PROF_POBMC);
        av1_obmc(t, plane, w, h, interRound0, interRound1);
        AV1_PROF_LEAVE();
    }
    AV1_PROF_LEAVE();   /* pblend */

ec_inter:
    /* DFD exact-edge cache (the v1.0.6 bleed final round; see the
     * ec_row field block in av1_tile.h): the inter pred is
     * now final in the half plane (MC + compound/interintra blend
     * + OBMC all done; the residual has not run yet). There is no
     * native recon for inter TUs under DFD, so replicate the folded
     * value to the two native rows/cols of each quad -- exactly the
     * values the legacy half-plane gather produced, and what any
     * later intra block reading this region must see. ROUND-13
     * COVERAGE: the block's BOTTOM odd native row and its ENTIRE
     * right column (both parities) -- see nec_write_recon for the
     * disjointness argument. reconstruct's nec_write_recon
     * overwrites with pred+res for TUs that carry a residual.
     * x/y/w/h are the HALVED fit geometry here; the block's native
     * extent is the even doubling. */
    if (v3) {
        /* DFD v3: fold the native pred + the pred-only quad-phase
         * strips (nec_write_recon overwrites with pred+Residual). */
        dfdv3_pred_tail(d, plane, x, y, w, h);
        return;
    }
    if (fit_sh && d->ec_shadow[plane] && d->ec_colsh[plane]) {
        int stride = plane ? d->c_stride : d->y_stride;
        const uint8_t *src = d->cur[plane];
        /* plane dims for the clamps (edge blocks legally extend past
         * the frame; the cache covers only the real dims -- see
         * av1_pred_ec_strips in av1_pred.c for the argument) */
        int subXN = plane ? d->seq.subsampling_x : 0;
        int subYN = plane ? d->seq.subsampling_y : 0;
        int pw = (d->mi.mi_cols * AV1_MI_SIZE) >> subXN;
        int ph = (d->mi.mi_rows * AV1_MI_SIZE) >> subYN;
        int nx = x << 1, ny = y << 1;
        /* ROUND-13 STRIP-WRITE REDUCTION (take 2): the odd native
         * rows <r % 4 == 3> of the block's native extent -- every
         * ec_shadow read lands on such a row (the reader's top is
         * 4-aligned), covering the corner and above-right reach
         * the bottom-row-only attempt missed on taller neighbors.
         * reconstruct's nec_write_recon overwrites with pred+res
         * for TUs that carry a residual. */
        for (int r = 3; r < (h << 1); r += 4) {
            if (ny + r >= ph) break;
            uint8_t *rowc = d->ec_shadow[plane]
                + (size_t)((ny + r) >> 1) * d->ec_sstride[plane];
            const uint8_t *fr =
                src + (size_t)(y + (r >> 1)) * stride + x;
            for (int j = 0; j < w && nx + 2 * j < pw; j++) {
                rowc[nx + 2 * j] = fr[j];
                if (nx + 2 * j + 1 < pw) rowc[nx + 2 * j + 1] = fr[j];
            }
        }

        if (nx + (w << 1) - 1 < pw) {
            uint8_t *colp =
                d->ec_colsh[plane] + (size_t)((nx + (w << 1) - 1) >> 1);
            const uint8_t *rc =
                src + (size_t)y * stride + (x + w - 1);
            for (int i = 0; i < (h << 1) && ny + i < ph; i++)
                colp[(size_t)(ny + i) * d->ec_csstride[plane]] =
                    rc[(size_t)(i >> 1) * stride];
        }
    }
}

/* has_overlappable_candidates (spec 7.10.3) */
int av1_has_overlappable_candidates(av1_tile_t *t) {
    av1dec_t *d = t->d;
    av1_mi_grid_t *g = &d->mi;
    if (t->AvailU) {
        int w4 = av1_num_4x4_wide[t->MiSize];
        int lim = d->mi.mi_cols < t->MiCol + w4 ? d->mi.mi_cols
                                                 : t->MiCol + w4;
        for (int x4 = t->MiCol; x4 < lim; x4 += 2) {
            if (g->refframes[mi_idx(t, t->MiRow - 1, x4 | 1) * 2] >
                AV1_INTRA_FRAME)
                return 1;
        }
    }
    if (t->AvailL) {
        int h4 = av1_num_4x4_high[t->MiSize];
        int lim = d->mi.mi_rows < t->MiRow + h4 ? d->mi.mi_rows
                                                : t->MiRow + h4;
        for (int y4 = t->MiRow; y4 < lim; y4 += 2) {
            if (g->refframes[mi_idx(t, y4 | 1, t->MiCol - 1) * 2] >
                AV1_INTRA_FRAME)
                return 1;
        }
    }
    return 0;
}

/* find_warp_samples (spec 7.10.4). Fills the per-block cache:
 * t->warp_num_samples + t->warp_cand_list[8][4] (CandList). The ordered
 * steps of add_sample (7.10.4.2) matter: NumSamplesScanned is incremented
 * after the ref-frame checks, the FIRST candidate is stored even if
 * invalid (step 2 only exits when NumSamplesScanned > 1), valid samples
 * are stored at CandList[NumSamples] and bump NumSamples.
 * The NumSamples count is entropy-critical: it selects use_obmc (2-way)
 * vs motion_mode (3-way) in read_motion_mode. */
#define LEAST_SQUARES_SAMPLES_MAX 8
void av1_find_warp_samples(av1_tile_t *t, int *num_samples) {
    av1dec_t *d = t->d;
    av1_mi_grid_t *g = &d->mi;
    int NumSamples = 0, NumSamplesScanned = 0;
    int w4 = av1_num_4x4_wide[t->MiSize];
    int h4 = av1_num_4x4_high[t->MiSize];
    int doTopLeft = 1, doTopRight = 1;
    /* threshold (spec 7.10.4.2): Clip3(16, 112, Max(BlockW, BlockH)) */
    int maxWH = 4 * (w4 > h4 ? w4 : h4);
    int threshold = maxWH < 16 ? 16 : (maxWH > 112 ? 112 : maxWH);

    /* inline add_sample (spec 7.10.4.2) */
    #define ADD_SAMPLE(dRow, dCol) do { \
        int mvRow_ = t->MiRow + (dRow); \
        int mvCol_ = t->MiCol + (dCol); \
        if (NumSamplesScanned < LEAST_SQUARES_SAMPLES_MAX && \
            is_inside(t, mvRow_, mvCol_)) { \
            if (g->refframes[mi_idx(t, mvRow_, mvCol_) * 2] == t->RefFrame[0] && \
                g->refframes[mi_idx(t, mvRow_, mvCol_) * 2 + 1] == AV1_NONE_FRAME) { \
                int candSz_ = g->misizes[mi_idx(t, mvRow_, mvCol_)]; \
                int candW4_ = av1_num_4x4_wide[candSz_]; \
                int candH4_ = av1_num_4x4_high[candSz_]; \
                int candRow_ = mvRow_ & ~(candH4_ - 1); \
                int candCol_ = mvCol_ & ~(candW4_ - 1); \
                size_t candIdx_ = mi_idx(t, candRow_, candCol_); \
                int candMidY_ = candRow_ * 4 + candH4_ * 2 - 1; \
                int candMidX_ = candCol_ * 4 + candW4_ * 2 - 1; \
                int cmvRow_ = g->mvs[candIdx_ * 4]; \
                int cmvCol_ = g->mvs[candIdx_ * 4 + 1]; \
                int mvDiffRow_ = abs(cmvRow_ - (int)t->Mv[0].row); \
                int mvDiffCol_ = abs(cmvCol_ - (int)t->Mv[0].col); \
                int valid_ = (mvDiffRow_ + mvDiffCol_) <= threshold; \
                NumSamplesScanned++; \
                if (valid_ == 0 && NumSamplesScanned > 1) break; \
                t->warp_cand_list[NumSamples][0] = candMidY_ * 8; \
                t->warp_cand_list[NumSamples][1] = candMidX_ * 8; \
                t->warp_cand_list[NumSamples][2] = candMidY_ * 8 + cmvRow_; \
                t->warp_cand_list[NumSamples][3] = candMidX_ * 8 + cmvCol_; \
                if (valid_) NumSamples++; \
            } \
        } \
    } while (0)

    if (t->AvailU) {
        int srcSize = g->misizes[mi_idx(t, t->MiRow - 1, t->MiCol)];
        int srcW = av1_num_4x4_wide[srcSize];
        if (w4 <= srcW) {
            int colOffset = -(t->MiCol & (srcW - 1));
            if (colOffset < 0) doTopLeft = 0;
            if (colOffset + srcW > w4) doTopRight = 0;
            ADD_SAMPLE(-1, 0);
        } else {
            int lim = w4 < (d->mi.mi_cols - t->MiCol) ? w4
                      : (d->mi.mi_cols - t->MiCol);
            for (int i = 0; i < lim; ) {
                srcSize = g->misizes[mi_idx(t, t->MiRow - 1, t->MiCol + i)];
                srcW = av1_num_4x4_wide[srcSize];
                int miStep = w4 < srcW ? w4 : srcW;
                ADD_SAMPLE(-1, i);
                i += miStep;
            }
        }
    }
    if (t->AvailL) {
        int srcSize = g->misizes[mi_idx(t, t->MiRow, t->MiCol - 1)];
        int srcH = av1_num_4x4_high[srcSize];
        if (h4 <= srcH) {
            int rowOffset = -(t->MiRow & (srcH - 1));
            if (rowOffset < 0) doTopLeft = 0;
            ADD_SAMPLE(0, -1);
        } else {
            int lim = h4 < (d->mi.mi_rows - t->MiRow) ? h4
                      : (d->mi.mi_rows - t->MiRow);
            for (int i = 0; i < lim; ) {
                srcSize = g->misizes[mi_idx(t, t->MiRow + i, t->MiCol - 1)];
                srcH = av1_num_4x4_high[srcSize];
                int miStep = h4 < srcH ? h4 : srcH;
                ADD_SAMPLE(i, -1);
                i += miStep;
            }
        }
    }
    if (doTopLeft) ADD_SAMPLE(-1, -1);
    if (doTopRight) {
        if ((w4 > h4 ? w4 : h4) <= 16) ADD_SAMPLE(-1, w4);
    }
    #undef ADD_SAMPLE
    if (NumSamples == 0 && NumSamplesScanned > 0) NumSamples = 1;
    t->warp_num_samples = NumSamples;
    *num_samples = NumSamples;
}

/* ------------------------------------------------------------------ */
/* Warped motion (spec 7.11.3.5-.8) and OBMC (7.11.3.9-.10).          */
/* Clean-room implementations transcribed from the spec text.         */
/* ------------------------------------------------------------------ */

/* warp constants (spec section 4.9) */
#define WP_PREC_BITS 16              /* WARPEDMODEL_PREC_BITS */
#define WP_DIFF_PREC_BITS 10         /* WARPEDDIFF_PREC_BITS */
#define WP_PIXEL_SHIFTS 64           /* WARPEDPIXEL_PREC_SHIFTS (1<<6) */
#define WP_PARAM_REDUCE_BITS 6       /* WARP_PARAM_REDUCE_BITS */
#define WP_TRANS_CLAMP (1 << 23)     /* WARPEDMODEL_TRANS_CLAMP */
#define WP_NONDIAG_CLAMP (1 << 13)   /* WARPEDMODEL_NONDIAGAFFINE_CLAMP */
#define LS_MV_MAX 256
#define AV1_DIV_LUT_BITS 8
#define AV1_DIV_LUT_PREC_BITS 14

/* Round2Signed for int64 products (spec 4.7) */
static int64_t av1_round2s64(int64_t x, int n) {
    int64_t half = (int64_t)1 << (n - 1);
    return x >= 0 ? (x + half) >> n : -((-x + half) >> n);
}

/* resolve divisor process (spec 7.11.3.7). d may be int64 (the least
 * squares determinant); the warpParams call sites are small ints. */
static void av1_resolve_divisor(int64_t dv, int *divShift, int *divFactor) {
    int64_t d_abs = dv < 0 ? -dv : dv;
    int n = 0;
    /* FloorLog2(Abs(d)); d == 0 only from degenerate params -- resolve
     * to a zero factor so all products vanish (avoids UB). */
    while (d_abs >= (int64_t)1 << (n + 1)) n++;
    int64_t e = d_abs - ((int64_t)1 << n);
    int f;
    if (n > AV1_DIV_LUT_BITS)
        f = (int)((e + (1 << (n - AV1_DIV_LUT_BITS - 1))) >>
                  (n - AV1_DIV_LUT_BITS));   /* Round2(e, n-8) */
    else
        f = (int)(e << (AV1_DIV_LUT_BITS - n));
    *divShift = n + AV1_DIV_LUT_PREC_BITS;
    *divFactor = dv < 0 ? -av1_div_lut[f] : av1_div_lut[f];
}

/* setup shear process (spec 7.11.3.6). Returns warpValid. */
static int av1_setup_shear(const int wp[6], int *alpha_out, int *beta_out,
                           int *gamma_out, int *delta_out) {
    int alpha0 = av1_clip(wp[2] - (1 << WP_PREC_BITS), -32768, 32767);
    int beta0 = av1_clip(wp[3], -32768, 32767);
    int divShift, divFactor;
    av1_resolve_divisor(wp[2], &divShift, &divFactor);
    int64_t v = (int64_t)wp[4] << WP_PREC_BITS;
    int gamma0 = av1_clip(
        (int)av1_round2s64(v * divFactor, divShift), -32768, 32767);
    int64_t w = (int64_t)wp[3] * wp[4];
    int delta0 = av1_clip(
        wp[5] - (int)av1_round2s64(w * divFactor, divShift) -
        (1 << WP_PREC_BITS), -32768, 32767);
    int alpha = av1_round2_signed(alpha0, WP_PARAM_REDUCE_BITS)
                << WP_PARAM_REDUCE_BITS;
    int beta = av1_round2_signed(beta0, WP_PARAM_REDUCE_BITS)
               << WP_PARAM_REDUCE_BITS;
    int gamma = av1_round2_signed(gamma0, WP_PARAM_REDUCE_BITS)
                << WP_PARAM_REDUCE_BITS;
    int delta = av1_round2_signed(delta0, WP_PARAM_REDUCE_BITS)
                << WP_PARAM_REDUCE_BITS;
    *alpha_out = alpha;
    *beta_out = beta;
    *gamma_out = gamma;
    *delta_out = delta;
    if (4 * abs(alpha) + 7 * abs(beta) >= (1 << WP_PREC_BITS))
        return 0;
    if (4 * abs(gamma) + 4 * abs(delta) >= (1 << WP_PREC_BITS))
        return 0;
    return 1;
}

/* warp estimation process (spec 7.11.3.8). Uses the parse-time
 * find_warp_samples cache. Returns LocalValid and fills wp[6]. */
static int av1_warp_estimate(av1_tile_t *t, int wp[6]) {
    int w4 = av1_num_4x4_wide[t->MiSize];
    int h4 = av1_num_4x4_high[t->MiSize];
    int midY = t->MiRow * 4 + h4 * 2 - 1;
    int midX = t->MiCol * 4 + w4 * 2 - 1;
    int suy = midY * 8, sux = midX * 8;
    int duy = suy + t->Mv[0].row, dux = sux + t->Mv[0].col;

    int64_t A00 = 0, A01 = 0, A11 = 0;
    int64_t Bx0 = 0, Bx1 = 0, By0 = 0, By1 = 0;
    int NumSamples = t->warp_num_samples;
    for (int i = 0; i < NumSamples; i++) {
        int sy = t->warp_cand_list[i][0] - suy;
        int sx = t->warp_cand_list[i][1] - sux;
        int dy = t->warp_cand_list[i][2] - duy;
        int dx = t->warp_cand_list[i][3] - dux;
        if (abs(sx - dx) < LS_MV_MAX && abs(sy - dy) < LS_MV_MAX) {
            /* ls_product(a, b) = ((a*b) >> 2) + a + b (spec 7.11.3.8) */
            A00 += (((int64_t)sx * sx) >> 2) + sx + sx + 8;
            A01 += (((int64_t)sx * sy) >> 2) + sx + sy + 4;
            A11 += (((int64_t)sy * sy) >> 2) + sy + sy + 8;
            Bx0 += (((int64_t)sx * dx) >> 2) + sx + dx + 8;
            Bx1 += (((int64_t)sy * dx) >> 2) + sy + dx + 4;
            By0 += (((int64_t)sx * dy) >> 2) + sx + dy + 4;
            By1 += (((int64_t)sy * dy) >> 2) + sy + dy + 8;
        }
    }
    int64_t det = A00 * A11 - A01 * A01;
    if (det == 0) return 0;
    int divShift, divFactor;
    av1_resolve_divisor(det, &divShift, &divFactor);
    divShift -= WP_PREC_BITS;
    if (divShift < 0) {
        divFactor <<= -divShift;
        divShift = 0;
    }
    /* diag / nondiag (spec 7.11.3.8) */
    #define WP_DIAG(v) av1_clip((int)av1_round2s64((v) * divFactor, divShift), \
        (1 << WP_PREC_BITS) - WP_NONDIAG_CLAMP + 1, \
        (1 << WP_PREC_BITS) + WP_NONDIAG_CLAMP - 1)
    #define WP_NONDIAG(v) av1_clip( \
        (int)av1_round2s64((v) * divFactor, divShift), \
        -WP_NONDIAG_CLAMP + 1, WP_NONDIAG_CLAMP - 1)
    wp[2] = WP_DIAG(A11 * Bx0 - A01 * Bx1);
    wp[3] = WP_NONDIAG(-A01 * Bx0 + A00 * Bx1);
    wp[4] = WP_NONDIAG(A11 * By0 - A01 * By1);
    wp[5] = WP_DIAG(-A01 * By0 + A00 * By1);
    #undef WP_DIAG
    #undef WP_NONDIAG
    int64_t mvx = t->Mv[0].col, mvy = t->Mv[0].row;
    int64_t vx = mvx * (1 << (WP_PREC_BITS - 3)) -
                 ((int64_t)midX * (wp[2] - (1 << WP_PREC_BITS)) +
                  (int64_t)midY * wp[3]);
    int64_t vy = mvy * (1 << (WP_PREC_BITS - 3)) -
                 ((int64_t)midX * wp[4] +
                  (int64_t)midY * (wp[5] - (1 << WP_PREC_BITS)));
    if (vx < -(int64_t)WP_TRANS_CLAMP) vx = -(int64_t)WP_TRANS_CLAMP;
    if (vx > (int64_t)WP_TRANS_CLAMP - 1) vx = (int64_t)WP_TRANS_CLAMP - 1;
    if (vy < -(int64_t)WP_TRANS_CLAMP) vy = -(int64_t)WP_TRANS_CLAMP;
    if (vy > (int64_t)WP_TRANS_CLAMP - 1) vy = (int64_t)WP_TRANS_CLAMP - 1;
    wp[0] = (int)vx;
    wp[1] = (int)vy;
    return 1;
}

/* /AVX2 warp twin. Original design from the banded structure
 * of the scalar twin below (spec 7.11.3.5): every output group of
 * both passes is out[j] = sum_t f_j[t] * src[j+t] (j = output, t =
 * tap). The kernel puts TWO TAPS OF ONE OUTPUT in each 16-bit lane
 * PAIR and uses one madd per (tap-pair, half):
 *   A[2j] = f_j[2p], A[2j+1] = f_j[2p+1]        (filter side)
 *   B[2j] = src[j+2p], B[2j+1] = src[j+2p+1]    (source side)
 *   madd(A,B).i32[j] = f_j[2p]*src[j+2p] + f_j[2p+1]*src[j+2p+1]
 * summed over p = 0..3 = the exact 8-tap dot product (i32; the
 * pairwise madd cannot overflow: max partial |sum| <= 2*127*255).
 *
 * A comes from the 8 per-output filter rows (H: phases sx4 + beta*i1
 * + alpha*(j-4); V: phases sy4 + gamma*c + delta*(j-4)) via an 8x8
 * i16 transpose: column F_t = (f_0[t]..f_7[t]), then A_lo(p) =
 * unpacklo16(F_2p, F_2p+1) = taps (2p,2p+1) of outputs 0..3 and
 * A_hi(p) = unpackhi16 = outputs 4..7. When all 8 phases round to
 * the same table row the 8 filters are identical -> A is a broadcast
 * (pan). Filter sets are cached across rows/columns: a zoom warp
 * (row-to-row phase shift below the 10-bit quantum) builds ONE
 * transpose for the whole pass.
 *
 * B is one pshufb per (p, half). H: the 16-byte source window
 * rp[ix4-7 .. ix4+8] (the 15 valid window bytes + 1 spare, covered
 * by two in-bounds 8-byte loads at P and P+8; the masks never
 * select byte 15) holds exactly src[k] = rp[ix4-7+k] at W[k]; fixed
 * masks pick the sliding u8 pairs and zero each high byte (i16
 * lanes). V: mid is transposed once into midT[8][20] (columns become
 * rows, 40-byte stride); the load itself slides (byte 4p / 4p+8) so
 * ONE constant byte mask covers all p.
 *
 * Lane-exactness vs the scalar twin (bounds measured on our 193x8
 * table: max |tap| = 127, max sum|taps| = 222, every row sums 128):
 *  - H accumulator |s| <= 255*222 = 56610 (i32 exact); mid = (s +
 *    half) >> interRound0 with |mid| <= 7076 < 32767, so
 *    packs_epi32 never saturates and equals the (int16_t) cast.
 *  - V accumulator |s| <= 222*7076 (i32 exact); |v| <= 12266 <
 *    32767, so packs_epi32 into pred16 is the exact (int16_t) cast;
 *    the dst8 path uses packus_epi32 + packus_epi16 = Clip1(v)
 *    exactly (saturation only where the scalar clamp clamps).
 *  - rounding (s + (1<<(r-1))) >> r uses arithmetic shifts (srav) =
 *    the scalar >> on gcc. Phases clamp to [0,192] like the scalar.
 *  - fallbacks: an H row whose 15-byte window is not fully inside
 *    [0, lastX] runs the verbatim scalar row (S25 in-range fast path
 *    + per-tap clamps); chunks with i1lim < 4 run the verbatim
 *    scalar V loop. BRAN_NO_AVX2WARP=1 keeps the pure scalar twin.*/
static int warp_avx2_ok(void) {
    static int cached = -1;
    if (cached < 0) {
        const char *e = getenv("BRAN_NO_AVX2WARP");
        cached = (!e || !*e || !strcmp(e, "0")) &&
                 __builtin_cpu_supports("avx2") ? 1 : 0;
    }
    return cached;
}

/* H-pass pshufb masks: byte k of the result = W[mask[k]]; 0x80 lanes
 * zero the high byte of each i16 (sources are u8). Even bytes pick
 * src[2p .. 2p+4] (outputs 0..3) / src[2p+4 .. 2p+8] (outputs 4..7)
 * in the pair pattern (j, j+1), (j+1, j+2), ... of the two taps each
 * output needs. */
static const unsigned char warp_hmsk_lo[4][16] __attribute__((aligned(16))) = {
    { 0, 0x80, 1, 0x80, 1, 0x80, 2, 0x80, 2, 0x80, 3, 0x80, 3, 0x80, 4, 0x80 },
    { 2, 0x80, 3, 0x80, 3, 0x80, 4, 0x80, 4, 0x80, 5, 0x80, 5, 0x80, 6, 0x80 },
    { 4, 0x80, 5, 0x80, 5, 0x80, 6, 0x80, 6, 0x80, 7, 0x80, 7, 0x80, 8, 0x80 },
    { 6, 0x80, 7, 0x80, 7, 0x80, 8, 0x80, 8, 0x80, 9, 0x80, 9, 0x80, 10, 0x80 },
};
static const unsigned char warp_hmsk_hi[4][16] __attribute__((aligned(16))) = {
    { 4, 0x80, 5, 0x80, 5, 0x80, 6, 0x80, 6, 0x80, 7, 0x80, 7, 0x80, 8, 0x80 },
    { 6, 0x80, 7, 0x80, 7, 0x80, 8, 0x80, 8, 0x80, 9, 0x80, 9, 0x80, 10, 0x80 },
    { 8, 0x80, 9, 0x80, 9, 0x80, 10, 0x80, 10, 0x80, 11, 0x80, 11, 0x80, 12, 0x80 },
    { 10, 0x80, 11, 0x80, 11, 0x80, 12, 0x80, 12, 0x80, 13, 0x80, 13, 0x80, 14, 0x80 },
};
/* V-pass mask (one constant): relative to the sliding window that
 * starts at source i16 2p (outputs 0..3) / 4+2p (outputs 4..7), the
 * pair lanes need relative i16 indices (0,1), (1,2), (2,3), (3,4) =
 * bytes 0..9. */
static const unsigned char warp_vmsk[16] __attribute__((aligned(16))) = {
    0, 1, 2, 3, 2, 3, 4, 5, 4, 5, 6, 7, 6, 7, 8, 9
};

/* 8x8 i16 transpose: r[j] = filter row j (f_j[0..7]) in, F[t] =
 * (f_0[t], f_1[t], ..., f_7[t]) out. */
__attribute__((target("avx2"), always_inline))
static inline void warp_filter_transpose(__m128i r[8], __m128i F[8]) {
    __m128i t0 = _mm_unpacklo_epi16(r[0], r[1]);
    __m128i t1 = _mm_unpackhi_epi16(r[0], r[1]);
    __m128i t2 = _mm_unpacklo_epi16(r[2], r[3]);
    __m128i t3 = _mm_unpackhi_epi16(r[2], r[3]);
    __m128i t4 = _mm_unpacklo_epi16(r[4], r[5]);
    __m128i t5 = _mm_unpackhi_epi16(r[4], r[5]);
    __m128i t6 = _mm_unpacklo_epi16(r[6], r[7]);
    __m128i t7 = _mm_unpackhi_epi16(r[6], r[7]);
    __m128i u0 = _mm_unpacklo_epi32(t0, t2);
    __m128i u1 = _mm_unpackhi_epi32(t0, t2);
    __m128i u2 = _mm_unpacklo_epi32(t1, t3);
    __m128i u3 = _mm_unpackhi_epi32(t1, t3);
    __m128i u4 = _mm_unpacklo_epi32(t4, t6);
    __m128i u5 = _mm_unpackhi_epi32(t4, t6);
    __m128i u6 = _mm_unpacklo_epi32(t5, t7);
    __m128i u7 = _mm_unpackhi_epi32(t5, t7);
    F[0] = _mm_unpacklo_epi64(u0, u4);
    F[1] = _mm_unpackhi_epi64(u0, u4);
    F[2] = _mm_unpacklo_epi64(u1, u5);
    F[3] = _mm_unpackhi_epi64(u1, u5);
    F[4] = _mm_unpacklo_epi64(u2, u6);
    F[5] = _mm_unpackhi_epi64(u2, u6);
    F[6] = _mm_unpacklo_epi64(u3, u7);
    F[7] = _mm_unpackhi_epi64(u3, u7);
}

/* A-vector state shared by both passes: A_lo[p]/A_hi[p] hold the
 * paired taps; when the 8 phases collapse to one table row the
 * vectors are broadcasts (bcast = 1, row = that table row); cur_offs
 * caches the last transposed phase set (memcmp reuse). */
struct warp_A {
    __m128i lo[4], hi[4];
    int cur_offs[8];
    int have, bcast, row;
};

__attribute__((target("avx2"), always_inline))
static inline void warp_A_build(struct warp_A *a, const int offs[8]) {
    __m256i ov = _mm256_loadu_si256((const __m256i *)offs);
    if (_mm256_movemask_ps((__m256)_mm256_castsi256_ps(_mm256_cmpeq_epi32(
             ov, _mm256_set1_epi32(offs[0])))) == 0xFF) {
        if (a->have && a->bcast && a->row == offs[0]) return;
        const int16_t *f = av1_warp_filter[offs[0]];
        for (int p = 0; p < 4; p++) {
            unsigned u = (unsigned)(uint16_t)f[2 * p] |
                         ((unsigned)(uint16_t)f[2 * p + 1] << 16);
            __m128i v = _mm_set1_epi32((int)u);
            a->lo[p] = v;
            a->hi[p] = v;
        }
        a->bcast = 1;
        a->row = offs[0];
    } else {
        if (a->have && !a->bcast &&
            memcmp(a->cur_offs, offs, sizeof(a->cur_offs)) == 0) return;
        __m128i r[8], F[8];
        for (int j = 0; j < 8; j++)
            r[j] = _mm_loadu_si128(
                (const __m128i *)&av1_warp_filter[offs[j]][0]);
        warp_filter_transpose(r, F);
        for (int p = 0; p < 4; p++) {
            a->lo[p] = _mm_unpacklo_epi16(F[2 * p], F[2 * p + 1]);
            a->hi[p] = _mm_unpackhi_epi16(F[2 * p], F[2 * p + 1]);
        }
        memcpy(a->cur_offs, offs, sizeof(a->cur_offs));
        a->bcast = 0;
    }
    a->have = 1;
}

/* 8 phases at once: offs[j] = clamp((base + step*j + 512) >> 10 +
 * 64, 0, 192) -- the scalar twin's per-output shift/clamp chain as
 * one AVX2 affine (mullo is exact: |base| < 2^17, |step*j| < 2^16;
 * srai matches the scalar >> on negative phases). */
__attribute__((target("avx2"), always_inline))
static inline void warp_phases8(int offs[8], int base, int step) {
    __m256i v = _mm256_add_epi32(
        _mm256_set1_epi32(base),
        _mm256_mullo_epi32(_mm256_setr_epi32(0, 1, 2, 3, 4, 5, 6, 7),
                           _mm256_set1_epi32(step)));
    v = _mm256_add_epi32(v, _mm256_set1_epi32(1 << (WP_DIFF_PREC_BITS - 1)));
    v = _mm256_srai_epi32(v, WP_DIFF_PREC_BITS);
    v = _mm256_add_epi32(v, _mm256_set1_epi32(WP_PIXEL_SHIFTS));
    v = _mm256_max_epi32(v, _mm256_setzero_si256());
    v = _mm256_min_epi32(v, _mm256_set1_epi32(192));
    _mm256_storeu_si256((__m256i *)offs, v);
}

__attribute__((target("avx2"), noinline))
static void av1_block_warp_avx2(av1dec_t *d, int plane, int refIdx,
                                int x, int y, int i8, int j8, int w, int h,
                                const int wp[6],
                                int alpha, int beta, int gamma, int delta,
                                int interRound0, int interRound1,
                                uint8_t *dst8, int dst8_stride,
                                int16_t *pred16) {
    int subX = plane ? d->seq.subsampling_x : 0;
    int subY = plane ? d->seq.subsampling_y : 0;
    const uint8_t *refPlane = d->ref[refIdx][plane];
    int refStride = plane ? d->ref_c_stride[refIdx] : d->ref_y_stride[refIdx];
    /* DFD v6: the chroma warp reads the NATIVE chroma extents from
     * the fit-shifted metadata -- the fsx form (as
     * block_inter_predict_inner); applies to BOTH warp twins. */
    int wfsx = (d->fit_sh &&
                (!av1_pfit(d, plane) ||
                 av1_dfd_v10_plane(d, plane))) ? d->fit_sh : 0;
    int lastX = (((d->ref_upscaled_w[refIdx] << wfsx) + subX) >> subX) - 1;
    int lastY = (((d->ref_h[refIdx] << wfsx) + subY) >> subY) - 1;

    int srcX = (x + j8 * 8 + 4) << subX;
    int srcY = (y + i8 * 8 + 4) << subY;
    int64_t dstX = (int64_t)wp[2] * srcX + (int64_t)wp[3] * srcY + wp[0];
    int64_t dstY = (int64_t)wp[4] * srcX + (int64_t)wp[5] * srcY + wp[1];
    int x4 = (int)(dstX >> subX), y4 = (int)(dstY >> subY);
    int ix4 = x4 >> WP_PREC_BITS, sx4 = x4 & ((1 << WP_PREC_BITS) - 1);
    int iy4 = y4 >> WP_PREC_BITS, sy4 = y4 & ((1 << WP_PREC_BITS) - 1);

    int16_t mid[15][8];
    struct warp_A A;
    A.have = 0;
    A.bcast = 0;
    A.row = -1;
    memset(A.cur_offs, 0xFF, sizeof(A.cur_offs));
    __m128i rhalf = _mm_set1_epi32(1 << (interRound0 - 1));
    __m128i rsh = _mm_set1_epi32(interRound0);

    /* horizontal pass: mid[i1+7][j], j = i2+4. beta == 0 (zoom/pan):
     * the 8 phases are row-invariant -> build the filter set once for
     * the whole pass. */
    int hfixed = (beta == 0);
    if (hfixed) {
        int offs0[8];
        warp_phases8(offs0, sx4 - 4 * alpha, alpha);
        warp_A_build(&A, offs0);
    }
    for (int i1 = -7; i1 < 8; i1++) {
        int ry = iy4 + i1;
        ry = ry < 0 ? 0 : (ry > lastY ? lastY : ry);
        const uint8_t *rp = refPlane + (size_t)ry * refStride;
        if (ix4 >= 7 && ix4 + 8 <= lastX) {
            /* the union window [ix4-7, ix4+7] covers every i2's 8-tap
             * window; the 16th loaded byte (rp[ix4+8], in-bounds by
             * the +8 in the check) is never selected by any mask */
            const uint8_t *P = rp + ix4 - 7;
            __m128i W = _mm_unpacklo_epi64(
                _mm_loadl_epi64((const __m128i *)P),
                _mm_loadl_epi64((const __m128i *)(P + 8)));
            if (!hfixed) {
                int offs[8];
                warp_phases8(offs, sx4 + beta * i1 - 4 * alpha, alpha);
                warp_A_build(&A, offs);
            }
            __m128i acc_lo = _mm_setzero_si128();
            __m128i acc_hi = _mm_setzero_si128();
            for (int p = 0; p < 4; p++) {
                __m128i Bl = _mm_shuffle_epi8(
                    W, _mm_load_si128((const __m128i *)warp_hmsk_lo[p]));
                __m128i Bh = _mm_shuffle_epi8(
                    W, _mm_load_si128((const __m128i *)warp_hmsk_hi[p]));
                acc_lo = _mm_add_epi32(acc_lo,
                                       _mm_madd_epi16(A.lo[p], Bl));
                acc_hi = _mm_add_epi32(acc_hi,
                                       _mm_madd_epi16(A.hi[p], Bh));
            }
            acc_lo = _mm_srav_epi32(_mm_add_epi32(acc_lo, rhalf), rsh);
            acc_hi = _mm_srav_epi32(_mm_add_epi32(acc_hi, rhalf), rsh);
            _mm_storeu_si128((__m128i *)&mid[i1 + 7][0],
                             _mm_packs_epi32(acc_lo, acc_hi));
        } else {
            /* verbatim scalar row (S25 in-range fast path + clamps) */
            for (int i2 = -4; i2 < 4; i2++) {
                int sx = sx4 + alpha * i2 + beta * i1;
                int offs = ((sx + (1 << (WP_DIFF_PREC_BITS - 1))) >>
                            WP_DIFF_PREC_BITS) + WP_PIXEL_SHIFTS;
                offs = offs < 0 ? 0 : (offs > 192 ? 192 : offs);
                const int16_t *f = av1_warp_filter[offs];
                int s = 0;
                int baseX = ix4 + i2 - 3;
                if (baseX >= 0 && baseX + 7 <= lastX) {
                    for (int t = 0; t < 8; t++) s += f[t] * rp[baseX + t];
                } else {
                    for (int t = 0; t < 8; t++) {
                        int cx = baseX + t;
                        cx = cx < 0 ? 0 : (cx > lastX ? lastX : cx);
                        s += f[t] * rp[cx];
                    }
                }
                mid[i1 + 7][i2 + 4] =
                    (int16_t)((s + (1 << (interRound0 - 1))) >> interRound0);
            }
        }
    }

    /* vertical pass over the clipped 8x8 output area */
    int i1lim = 4 < (h - i8 * 8 - 4) ? 4 : (h - i8 * 8 - 4);
    int i2lim = 4 < (w - j8 * 8 - 4) ? 4 : (w - j8 * 8 - 4);
    if (i1lim == 4) {
        /* transpose mid -> midT[8][20]: column c of mid becomes a 40-
         * byte row (15 valid i16 + pad) so the V kernel's sliding
         * loads stay in-bounds for every p. Rows 8..14 + a zero row
         * feed the second 8x8 transpose (slot 15 is never read). */
        int16_t midT[8][20];
        {
            __m128i r[8], F[8];
            for (int k = 0; k < 8; k++)
                r[k] = _mm_loadu_si128((const __m128i *)&mid[k][0]);
            warp_filter_transpose(r, F);
            for (int k = 0; k < 8; k++)
                _mm_storeu_si128((__m128i *)&midT[k][0], F[k]);
            for (int k = 0; k < 7; k++)
                r[k] = _mm_loadu_si128((const __m128i *)&mid[k + 8][0]);
            r[7] = _mm_setzero_si128();
            warp_filter_transpose(r, F);
            for (int k = 0; k < 8; k++)
                _mm_storeu_si128((__m128i *)&midT[k][8], F[k]);
        }
        A.have = 0;
        A.bcast = 0;
        A.row = -1;
        memset(A.cur_offs, 0xFF, sizeof(A.cur_offs));
        __m128i vhalf = _mm_set1_epi32(1 << (interRound1 - 1));
        __m128i vsh = _mm_set1_epi32(interRound1);
        __m128i vm = _mm_load_si128((const __m128i *)warp_vmsk);
        /* gamma == 0: the 8 phases are column-invariant -> one
         * filter set for the whole output area. */
        int vfixed = (gamma == 0);
        if (vfixed) {
            int offs0[8];
            warp_phases8(offs0, sy4 - 4 * delta, delta);
            warp_A_build(&A, offs0);
        }
        for (int c = -4; c < i2lim; c++) {
            if (!vfixed) {
                int offs[8];
                warp_phases8(offs, sy4 + gamma * c - 4 * delta, delta);
                warp_A_build(&A, offs);
            }
            const unsigned char *rowB =
                (const unsigned char *)&midT[c + 4][0];
            __m128i acc_lo = _mm_setzero_si128();
            __m128i acc_hi = _mm_setzero_si128();
            for (int p = 0; p < 4; p++) {
                __m128i Bl = _mm_shuffle_epi8(
                    _mm_loadu_si128((const __m128i *)(rowB + 4 * p)), vm);
                __m128i Bh = _mm_shuffle_epi8(
                    _mm_loadu_si128((const __m128i *)(rowB + 4 * p + 8)), vm);
                acc_lo = _mm_add_epi32(acc_lo,
                                       _mm_madd_epi16(A.lo[p], Bl));
                acc_hi = _mm_add_epi32(acc_hi,
                                       _mm_madd_epi16(A.hi[p], Bh));
            }
            __m128i vlo = _mm_srav_epi32(
                _mm_add_epi32(acc_lo, vhalf), vsh);
            __m128i vhi = _mm_srav_epi32(
                _mm_add_epi32(acc_hi, vhalf), vsh);
            int outX = j8 * 8 + c + 4;
            if (dst8) {
                __m128i u16 = _mm_packus_epi32(vlo, vhi);
                __m128i u8v = _mm_packus_epi16(u16, u16);
                uint8_t tmp8[8] __attribute__((aligned(8)));
                _mm_storel_epi64((__m128i *)tmp8, u8v);
                uint8_t *colp =
                    dst8 + (size_t)(i8 * 8) * dst8_stride + outX;
                for (int j = 0; j < 8; j++)
                    colp[(size_t)j * dst8_stride] = tmp8[j];
            } else {
                int16_t tmp16[8] __attribute__((aligned(16)));
                _mm_storeu_si128((__m128i *)tmp16,
                                 _mm_packs_epi32(vlo, vhi));
                int16_t *colp = pred16 + (size_t)(i8 * 8) * w + outX;
                for (int j = 0; j < 8; j++)
                    colp[(size_t)j * w] = tmp16[j];
            }
        }
    } else {
        /* verbatim scalar V loop (edge chunks with i1lim < 4) */
        for (int i1 = -4; i1 < i1lim; i1++) {
            int outY = i8 * 8 + i1 + 4;
            for (int i2 = -4; i2 < i2lim; i2++) {
                int sy = sy4 + gamma * i2 + delta * i1;
                int offs = ((sy + (1 << (WP_DIFF_PREC_BITS - 1))) >>
                            WP_DIFF_PREC_BITS) + WP_PIXEL_SHIFTS;
                offs = offs < 0 ? 0 : (offs > 192 ? 192 : offs);
                const int16_t *f = av1_warp_filter[offs];
                int s = 0;
                for (int t = 0; t < 8; t++)
                    s += f[t] * mid[i1 + t + 4][i2 + 4];
                int v = (s + (1 << (interRound1 - 1))) >> interRound1;
                int outX = j8 * 8 + i2 + 4;
                if (dst8)
                    dst8[(size_t)outY * dst8_stride + outX] =
                        (uint8_t)av1_clip_pix8(v);
                else
                    pred16[outY * w + outX] = (int16_t)v;
            }
        }
    }
}

/* block warp process (spec 7.11.3.5) -- one 8x8 chunk (i8, j8) of the
 * region (x, y, w, h). Two 1-D passes over the 15x8 intermediate array
 * built from the reference, using the sheared filter phases.
 * Outputs either clipped samples into dst8 (single-reference direct
 * store, InterPostRound == 0) or raw values into pred16 (compound). */
static void av1_block_warp(av1dec_t *d, int plane, int refIdx,
                           int x, int y, int i8, int j8, int w, int h,
                           const int wp[6],
                           int alpha, int beta, int gamma, int delta,
                           int interRound0, int interRound1,
                           uint8_t *dst8, int dst8_stride,
                           int16_t *pred16) {
    /* DFD: the warp's LINEAR terms (the 2x2 matrix + shears) are
     * dimensionless (dst-pel per src-pel) and carry over verbatim to
     * the half grid; only the TRANSLATION (wp[0], wp[1]) is in pel
     * units and must halve with the coordinate system. */
    int wph[6];
    const int *wpx = wp;
    if (av1_pfit(d, plane) && !av1_dfd_v10_plane(d, plane)) {
        /* v3: native geometry, native pel; v6: luma folds (the
         * chroma warp runs native pels); DFD v10: the LUMA warp
         * runs native geometry (native pel -- no halving). */
        wph[0] = wp[0] >> 1;
        wph[1] = wp[1] >> 1;
        for (int k = 2; k < 6; k++) wph[k] = wp[k];
        wpx = wph;
    }
    if (warp_avx2_ok()) {
        av1_block_warp_avx2(d, plane, refIdx, x, y, i8, j8, w, h,
                             wpx, alpha, beta, gamma, delta, interRound0,
                             interRound1, dst8, dst8_stride, pred16);
        return;
    }
    int subX = plane ? d->seq.subsampling_x : 0;
    int subY = plane ? d->seq.subsampling_y : 0;
    const uint8_t *refPlane = d->ref[refIdx][plane];
    int refStride = plane ? d->ref_c_stride[refIdx] : d->ref_y_stride[refIdx];
    /* DFD v6: the chroma warp reads the NATIVE chroma extents from
     * the fit-shifted metadata -- the fsx form (as
     * block_inter_predict_inner); applies to BOTH warp twins. */
    int wfsx = (d->fit_sh &&
                (!av1_pfit(d, plane) ||
                 av1_dfd_v10_plane(d, plane))) ? d->fit_sh : 0;
    int lastX = (((d->ref_upscaled_w[refIdx] << wfsx) + subX) >> subX) - 1;
    int lastY = (((d->ref_h[refIdx] << wfsx) + subY) >> subY) - 1;

    int srcX = (x + j8 * 8 + 4) << subX;
    int srcY = (y + i8 * 8 + 4) << subY;
    int64_t dstX = (int64_t)wpx[2] * srcX + (int64_t)wpx[3] * srcY + wpx[0];
    int64_t dstY = (int64_t)wpx[4] * srcX + (int64_t)wpx[5] * srcY + wpx[1];
    int x4 = (int)(dstX >> subX), y4 = (int)(dstY >> subY);
    int ix4 = x4 >> WP_PREC_BITS, sx4 = x4 & ((1 << WP_PREC_BITS) - 1);
    int iy4 = y4 >> WP_PREC_BITS, sy4 = y4 & ((1 << WP_PREC_BITS) - 1);

    /* horizontal pass: intermediate[i1+7][i2+4], i1 in [-7,8), i2 in
     * [-4,4). Phase offsets are guaranteed within the 193-row filter
     * table by the setup-shear validity limits (4|a|+7|b|, 4|g|+4|d|
     * < 2^16 => Round2(shear,10) in [-64, 128]). Clip defensively. */
    int16_t mid[15][8];
    for (int i1 = -7; i1 < 8; i1++) {
        int ry = iy4 + i1;
        ry = ry < 0 ? 0 : (ry > lastY ? lastY : ry);
        const uint8_t *rp = refPlane + (size_t)ry * refStride;
        for (int i2 = -4; i2 < 4; i2++) {
            int sx = sx4 + alpha * i2 + beta * i1;
            int offs = ((sx + (1 << (WP_DIFF_PREC_BITS - 1))) >>
                        WP_DIFF_PREC_BITS) + WP_PIXEL_SHIFTS;
            offs = offs < 0 ? 0 : (offs > 192 ? 192 : offs);
            const int16_t *f = av1_warp_filter[offs];
            int s = 0;
            int baseX = ix4 + i2 - 3;
            if (baseX >= 0 && baseX + 7 <= lastX) {
                /* /in-range -- the per-tap clamps are
                 * identities; run the tight unclamped 8-tap */
                for (int t = 0; t < 8; t++) s += f[t] * rp[baseX + t];
            } else {
                for (int t = 0; t < 8; t++) {
                    int cx = baseX + t;
                    cx = cx < 0 ? 0 : (cx > lastX ? lastX : cx);
                    s += f[t] * rp[cx];
                }
            }
            mid[i1 + 7][i2 + 4] =
                (int16_t)((s + (1 << (interRound0 - 1))) >> interRound0);
        }
    }
    /* vertical pass over the clipped 8x8 output area */
    int i1lim = 4 < (h - i8 * 8 - 4) ? 4 : (h - i8 * 8 - 4);
    int i2lim = 4 < (w - j8 * 8 - 4) ? 4 : (w - j8 * 8 - 4);
    for (int i1 = -4; i1 < i1lim; i1++) {
        int outY = i8 * 8 + i1 + 4;
        for (int i2 = -4; i2 < i2lim; i2++) {
            int sy = sy4 + gamma * i2 + delta * i1;
            int offs = ((sy + (1 << (WP_DIFF_PREC_BITS - 1))) >>
                        WP_DIFF_PREC_BITS) + WP_PIXEL_SHIFTS;
            offs = offs < 0 ? 0 : (offs > 192 ? 192 : offs);
            const int16_t *f = av1_warp_filter[offs];
            int s = 0;
            for (int t = 0; t < 8; t++)
                s += f[t] * mid[i1 + t + 4][i2 + 4];
            int v = (s + (1 << (interRound1 - 1))) >> interRound1;
            int outX = j8 * 8 + i2 + 4;
            if (dst8)
                dst8[(size_t)outY * dst8_stride + outX] =
                    (uint8_t)av1_clip_pix8(v);
            else
                pred16[outY * w + outX] = (int16_t)v;
        }
    }
}

/* is_scaled (spec 5.11.27 note / 7.11.3.1 step 7) */
static int av1_ref_is_scaled(av1dec_t *d, int refFrame) {
    int refIdx = d->fr.ref_frame_idx[refFrame - AV1_LAST_FRAME];
    /* DFD: both ratio sides pixel-domain (ref metadata stored >>sh;
     * the current side shifts with it) -- the value is identical to
     * native, so the warp-path reachability (a symbol-domain input)
     * is preserved. */
    int fw = d->fr.frame_width >> d->fit_sh;
    int fh = d->fr.frame_height >> d->fit_sh;
    int xScale = ((d->ref_upscaled_w[refIdx] << 14) + (fw / 2)) / fw;
    int yScale = ((d->ref_h[refIdx] << 14) + (fh / 2)) / fh;
    return xScale != (1 << 14) || yScale != (1 << 14);
}

/* OBMC blending masks (spec 7.11.3.9, normative table data) */
static const uint8_t obmc_mask_2[2] = { 45, 64 };
static const uint8_t obmc_mask_4[4] = { 39, 50, 59, 64 };
static const uint8_t obmc_mask_8[8] = { 36, 42, 48, 53, 57, 61, 64, 64 };
static const uint8_t obmc_mask_16[16] = { 34, 37, 40, 43, 46, 49, 52, 54,
                                          56, 58, 60, 61, 64, 64, 64, 64 };
static const uint8_t obmc_mask_32[32] = {
    33, 35, 36, 38, 40, 41, 43, 44, 45, 47, 48, 50, 51, 52, 53, 55,
    56, 57, 58, 59, 60, 60, 61, 62, 64, 64, 64, 64, 64, 64, 64, 64
};
static const uint8_t *get_obmc_mask(int length) {
    if (length == 2) return obmc_mask_2;
    if (length == 4) return obmc_mask_4;
    if (length == 8) return obmc_mask_8;
    if (length == 16) return obmc_mask_16;
    return obmc_mask_32;
}

/* OBMC overlap prediction buffer: max region is 64x32 (above) or 32x64
 * (left); allocate 64x64 for safety. */
static _Thread_local int16_t obmc_pred_buf[64 * 64];
#ifdef AV1_CANARY
uint32_t av1i_can6 = 0xC0FFEE11u;
#endif

/* predict_overlap (spec 7.11.3.9): form one overlap prediction from
 * the neighbor at (candRow, candCol) (its ref candRef, its list-0 mv)
 * for the region predW x predH at (predX, predY), then blend it over
 * the current frame (7.11.3.10). pass 0 = above (m = mask[i]),
 * pass 1 = left (m = mask[j]). */
static void av1_obmc_overlap(av1_tile_t *t, int plane, int candRow,
                             int candCol, int candRef, int predX, int predY,
                             int predW, int predH, int pass,
                             const uint8_t *mask,
                             int interRound0, int interRound1) {
    av1dec_t *d = t->d;
    av1_mi_grid_t *g = &d->mi;
    size_t midx = (size_t)candRow * g->mi_stride + candCol;
    av1_mv_t mv;
    mv.row = g->mvs[midx * 4];
    mv.col = g->mvs[midx * 4 + 1];
    if (av1_pfit(d, plane)) { mv.row >>= 1; mv.col >>= 1; }   /* DFD
        * (v3: the NATIVE mv; v6: the FOLDED-plane branch -- luma only,
        * the chroma OBMC runs the native mv over native chroma refs) */
    int refIdx = d->fr.ref_frame_idx[candRef - AV1_LAST_FRAME];
    int startX, startY, stepX, stepY;
    mv_scaling(d, plane, refIdx, predX, predY, mv,
               &startX, &startY, &stepX, &stepY);
    block_inter_predict(d, t, plane, refIdx, startX, startY, stepX, stepY,
                        predW, predH, candRow, candCol, obmc_pred_buf,
                        interRound0, interRound1, NULL, 0);
    /* step 7: obmcPred = Clip1(obmcPred); folded into the blend (the
     * blend is a convex combination of the clipped value). */
    uint8_t *curr;
    int currStride;
    if ((d->fit_sh && d->dfd_v3) || av1_dfd_v10_plane(d, plane)) {
        /* DFD v3: blend into the v3 pred scratch (the block's native
         * pred), scratch-relative. DFD v10: same for the luma (the
         * chroma under v10 never runs the scratch path). */
        curr = v3_pred_scratch[plane] +
               (size_t)(predY - v3_pred_state[plane].y) *
                   v3_pred_state[plane].w +
               (predX - v3_pred_state[plane].x);
        currStride = v3_pred_state[plane].w;
    } else {
        curr = d->cur[plane];
        currStride = plane ? d->c_stride : d->y_stride;
    }
    for (int i = 0; i < predH; i++) {
        uint8_t *dst = curr + (size_t)(predY + i) * currStride + predX;
        const int16_t *src = &obmc_pred_buf[(size_t)i * predW];
        if (pass == 0) {
            for (int j = 0; j < predW; j++) {
                int m = mask[i];
                int p = src[j];
                p = p < 0 ? 0 : (p > 255 ? 255 : p);
                dst[j] = (uint8_t)av1_round2(m * dst[j] + (64 - m) * p, 6);
            }
        } else {
            for (int j = 0; j < predW; j++) {
                int m = mask[j];
                int p = src[j];
                p = p < 0 ? 0 : (p > 255 ? 255 : p);
                dst[j] = (uint8_t)av1_round2(m * dst[j] + (64 - m) * p, 6);
            }
        }
    }
}

/* overlapped motion compensation process (spec 7.11.3.9). Invoked at
 * the end of predict_inter when motion_mode == OBMC, after the block's
 * own prediction is stored in CurrFrame. w, h are the current
 * invocation region size (the plane's whole-block region). */
static void av1_obmc(av1_tile_t *t, int plane, int w, int h,
                     int interRound0, int interRound1) {
    av1dec_t *d = t->d;
    av1_mi_grid_t *g = &d->mi;
    /* DFD: region size halves with the plane geometry; the mi-grid
     * walk below keeps full-res mi units, and every pixel derivation
     * picks up the extra shift. */
    int fit_sh = av1_pfit(d, plane);   /* DFD v6: per-plane (v6
     * chroma runs the OBMC at its native dims) */
    int v3 = (d->fit_sh && d->dfd_v3) || av1_dfd_v10_plane(d, plane);
    /* DFD v3: the OBMC runs at the block's NATIVE geometry and
     * blends into the v3 pred scratch (the masks/overlap regions
     * are native-sized). DFD v10: the LUMA OBMC takes the same
     * native path (the chroma under v10 keeps the v6/v7 native
     * geometry, where av1_pfit==0 already avoids the halving). */
    if (fit_sh && !v3) { w >>= 1; h >>= 1; }
    int subX = plane ? d->seq.subsampling_x : 0;
    int subY = plane ? d->seq.subsampling_y : 0;
    int pshX = subX + (fit_sh && !v3 ? fit_sh : 0);
    int pshY = subY + (fit_sh && !v3 ? fit_sh : 0);
    int w4 = av1_num_4x4_wide[t->MiSize];
    int h4 = av1_num_4x4_high[t->MiSize];
    int planeSz = av1_subsampled_size[t->MiSize]
                  [plane ? d->seq.subsampling_x : 0]
                  [plane ? d->seq.subsampling_y : 0];
    /* Spec 7.11.3.9: get_plane_residual_size(MiSize,plane) >= BLOCK_8X8
     * gates ONLY the AvailU (above) overlap. The AvailL (left) overlap has
     * NO size gate: chroma of small (e.g. 8x8-luma) blocks still blends
     * the left neighbor's prediction. dav1d obmc() agrees (left branch
     * ungated; above gated on chroma w+h >= 16, equivalent per size). */

    if (t->AvailU && planeSz >= AV1_BLOCK_8X8) {
        int x4 = t->MiCol, y4 = t->MiRow;
        int nCount = 0;
        int nLimit = 4 < av1_mi_width_log2[t->MiSize]
                         ? 4 : av1_mi_width_log2[t->MiSize];
        while (nCount < nLimit &&
               x4 < (d->mi.mi_cols < t->MiCol + w4
                         ? d->mi.mi_cols : t->MiCol + w4)) {
            int candRow = t->MiRow - 1;
            int candCol = x4 | 1;
            int candSz = g->misizes[mi_idx(t, candRow, candCol)];
            int step4 = av1_clip(av1_num_4x4_wide[candSz], 2, 16);
            int candRef = g->refframes[mi_idx(t, candRow, candCol) * 2];
            if (candRef > AV1_INTRA_FRAME) {
                nCount++;
                int predW = w < ((step4 * 4) >> subX)
                                ? w : ((step4 * 4) >> subX);
                int predH = (h >> 1) < (32 >> subY)
                                ? (h >> 1) : (32 >> subY);
                av1_obmc_overlap(t, plane, candRow, candCol, candRef,
                                 (x4 * 4) >> pshX, (y4 * 4) >> pshY,
                                 predW, predH, 0, get_obmc_mask(predH),
                                 interRound0, interRound1);
            }
            x4 += step4;
        }
    }
    if (t->AvailL) {
        int x4 = t->MiCol, y4 = t->MiRow;
        int nCount = 0;
        int nLimit = 4 < av1_mi_height_log2[t->MiSize]
                         ? 4 : av1_mi_height_log2[t->MiSize];
        while (nCount < nLimit &&
               y4 < (d->mi.mi_rows < t->MiRow + h4
                         ? d->mi.mi_rows : t->MiRow + h4)) {
            int candCol = t->MiCol - 1;
            int candRow = y4 | 1;
            int candSz = g->misizes[mi_idx(t, candRow, candCol)];
            int step4 = av1_clip(av1_num_4x4_high[candSz], 2, 16);
            int candRef = g->refframes[mi_idx(t, candRow, candCol) * 2];
            if (candRef > AV1_INTRA_FRAME) {
                nCount++;
                int predW = (w >> 1) < (32 >> subX)
                                ? (w >> 1) : (32 >> subX);
                int predH = h < ((step4 * 4) >> subY)
                                ? h : ((step4 * 4) >> subY);
                av1_obmc_overlap(t, plane, candRow, candCol, candRef,
                                 (x4 * 4) >> pshX, (y4 * 4) >> pshY,
                                 predW, predH, 1, get_obmc_mask(predW),
                                 interRound0, interRound1);
            }
            y4 += step4;
        }
    }
}

#ifdef AV1_CANARY
int av1i_can_check(int *idx) {
    struct { uint32_t *p; int i; } c[] = {
        {&av1i_can0, 0}, {&av1i_can1, 1}, {&av1i_can2, 2}, {&av1i_can3, 3},
        {&av1i_can4, 4}, {&av1i_can5, 5}, {&av1i_can6, 6}
    };
    for (unsigned i = 0; i < sizeof c / sizeof c[0]; i++) {
        if (*c[i].p != 0xC0FFEE11u) { *c[i].p = 0xC0FFEE11u; *idx = c[i].i; return 1; }
    }
    return 0;
}
#endif
