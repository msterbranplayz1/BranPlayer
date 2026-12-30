/* av1_pred.c -- AV1 intra prediction.
 *
 * Implementation of the AV1 Bitstream & Decoding Process Specification
 * v1.0.0 with Errata 1, section 7.11.2 (Intra prediction process):
 * edge construction (7.11.2.1), basic/recursive prediction (7.11.2.2/3),
 * directional prediction (7.11.2.4), DC (7.11.2.5), smooth (7.11.2.6),
 * corner filter (7.11.2.7), filter type (7.11.2.8), edge strength and
 * upsampling selection (7.11.2.9/10), edge upsample (7.11.2.11),
 * edge filter (7.11.2.12), and chroma from luma (7.11.5).
 * Clean-room: written from the spec text only.*/
#include "av1_internal.h"
#include "av1_smallxfer.h"   /* sx_copy inline spans */
#include "av1_tile.h"      /* av1_tile_t: the exact-edge cache bind */

#define AR_OFF 4   /* AboveRow/LeftCol index offset (support -4 .. 259) */
/* per-thread scratch (tile-parallel decoding gives each worker its own) */
static _Thread_local int16_t AboveRow[264];
static _Thread_local int16_t LeftCol[264];
static _Thread_local int16_t pred_buf[64 * 64];
/* round-12 forensics: which left-col gather branch ran (0 none,
 * 1 exact colsh, 2 legacy fit-plane) + the above-row branch. */
static _Thread_local int g_pred_gather_left;
static _Thread_local int g_pred_gather_above;
#ifdef AV1_CANARY
uint32_t av1p_can0 = 0xC0FFEE11u, av1p_can1 = 0xC0FFEE11u, av1p_can2 = 0xC0FFEE11u;
#endif

static uint8_t *plane_ptr(av1dec_t *d, int plane, int x, int y, int *stride) {
    if (plane == 0) {
        *stride = d->y_stride;
        return d->cur[0] + (size_t)y * d->y_stride + x;
    }
    *stride = d->c_stride;
    return d->cur[plane] + (size_t)y * d->c_stride + x;
}

/* is_smooth (spec 7.11.2.8) */
static int mi_is_smooth(av1dec_t *d, int row, int col, int plane) {
    const av1_mi_grid_t *g = &d->mi;
    size_t idx = (size_t)row * g->mi_stride + col;
    int mode;
    if (plane == 0) {
        /* Luma: only INTRA neighbors can be "smooth" -- the inter mode
         * codes 9/10/11 (NEAR_NEARMV, NEAREST_NEWMV, NEW_NEARESTMV)
         * alias SMOOTH_PRED/SMOOTH_V/SMOOTH_H (dav1d's sm_flag checks
         * b->intra[] first; verified on lr_crf18 f18.1 mi(20,60)). */
        if (g->isinters[idx]) return 0;
        mode = g->ymodes[idx];
    } else {
        if (g->refframes[idx * 2] > AV1_INTRA_FRAME) return 0;
        mode = g->uvmodes[idx];
    }
    return mode == AV1_SMOOTH_PRED || mode == AV1_SMOOTH_V_PRED ||
           mode == AV1_SMOOTH_H_PRED;
}

/* get_filter_type (spec 7.11.2.8) */
static int get_filter_type(av1dec_t *d, int plane, const av1_intra_ctx_t *ic) {
    int aboveSmooth = 0, leftSmooth = 0;
    int ssX = plane ? d->seq.subsampling_x : 0;
    int ssY = plane ? d->seq.subsampling_y : 0;
    int miRow = ic->mi_row, miCol = ic->mi_col;

    if (plane == 0 ? ic->avail_u : ic->avail_u_chroma) {
        int r = miRow - 1, c = miCol;
        if (plane > 0) {
            if (ssX && !(miCol & 1)) c++;
            if (ssY && (miRow & 1)) r--;
        }
        aboveSmooth = mi_is_smooth(d, r, c, plane);
    }
    if (plane == 0 ? ic->avail_l : ic->avail_l_chroma) {
        int r = miRow, c = miCol - 1;
        if (plane > 0) {
            if (ssX && (miCol & 1)) c--;
            if (ssY && !(miRow & 1)) r++;
        }
        leftSmooth = mi_is_smooth(d, r, c, plane);
    }
    return aboveSmooth || leftSmooth;
}

/* Intra edge filter strength selection (spec 7.11.2.9) */
static int edge_filter_strength(int w, int h, int filterType, int delta) {
    int d = delta < 0 ? -delta : delta;
    int blkWh = w + h;
    int strength = 0;
    if (filterType == 0) {
        if (blkWh <= 8) {
            if (d >= 56) strength = 1;
        } else if (blkWh <= 12) {
            if (d >= 40) strength = 1;
        } else if (blkWh <= 16) {
            if (d >= 40) strength = 1;
        } else if (blkWh <= 24) {
            if (d >= 8) strength = 1;
            if (d >= 16) strength = 2;
            if (d >= 32) strength = 3;
        } else if (blkWh <= 32) {
            strength = 1;
            if (d >= 4) strength = 2;
            if (d >= 32) strength = 3;
        } else {
            strength = 3;
        }
    } else {
        if (blkWh <= 8) {
            if (d >= 40) strength = 1;
            if (d >= 64) strength = 2;
        } else if (blkWh <= 16) {
            if (d >= 20) strength = 1;
            if (d >= 48) strength = 2;
        } else if (blkWh <= 24) {
            if (d >= 4) strength = 3;
        } else {
            strength = 3;
        }
    }
    return strength;
}

/* Intra edge upsample selection (spec 7.11.2.10) */
static int edge_upsample_sel(int w, int h, int filterType, int delta) {
    int d = delta < 0 ? -delta : delta;
    int blkWh = w + h;
    if (d <= 0 || d >= 40) return 0;
    if (filterType == 0) return blkWh <= 16;
    return blkWh <= 8;
}

/* Intra edge upsample (spec 7.11.2.11); dir 0=above, 1=left */
static void edge_upsample(int numPx, int dir) {
    int16_t *buf = dir ? LeftCol : AboveRow;
    int16_t dup[136];
    dup[0] = buf[AR_OFF - 1];
    /* sx_copy -- was a libc memcpy call by idiom recognition
     * (85K/300f on LC); same bytes inline. The original loop
     * i = -1 .. numPx-1 copies numPx+1 elements buf[AR_OFF-1 ..]
     * into dup[1 .. numPx+1]. */
    sx_copy(dup + 1, buf + AR_OFF - 1, (numPx + 1) * (int)sizeof(int16_t));
    dup[numPx + 2] = buf[AR_OFF + numPx - 1];
    buf[AR_OFF - 2] = dup[0];
    for (int i = 0; i < numPx; i++) {
        int s = -dup[i] + 9 * dup[i + 1] + 9 * dup[i + 2] - dup[i + 3];
        s = av1_clip_pix8(av1_round2(s, 4));
        buf[AR_OFF + 2 * i - 1] = (int16_t)s;
        buf[AR_OFF + 2 * i] = dup[i + 2];
    }
}

/* Intra edge filter (spec 7.11.2.12); dir 0=above(horizontal), 1=left */
static void edge_filter(int sz, int strength, int dir) {
    if (strength == 0) return;
    int16_t edge[132];
    int16_t *buf = dir ? LeftCol : AboveRow;
    /* sx_copy -- the scalar copy loop was idiom-recognized into
     * a libc memcpy call (131K/300f on LC); same bytes inline. */
    sx_copy(edge, buf + AR_OFF - 1, sz * (int)sizeof(int16_t));
    for (int i = 1; i < sz; i++) {
        int s = 0;
        for (int j = 0; j < 5; j++) {
            int k = av1_clip(i - 2 + j, 0, sz - 1);
            s += av1_intra_edge_kernel[strength - 1][j] * edge[k];
        }
        buf[AR_OFF + i - 1] = (int16_t)((s + 8) >> 4);
    }
}

/* is_directional_mode (spec 5.11.44) */
static int is_directional(int mode) {
    return mode >= AV1_V_PRED && mode <= AV1_D67_PRED;
}

/* AVX2 kernel twins (defined below, after the scalar kernels): the
 * scalar paths stay the exact reference/twin. */
#if defined(__x86_64__) || defined(_M_X64)
static int pred_have_avx2(void);
static int dir_pred_avx2_core(int w, int h, int pAngle);
#endif

/* Basic (PAETH) intra prediction (spec 7.11.2.2) */
static void paeth_predict(int w, int h) {
    for (int i = 0; i < h; i++) {
        for (int j = 0; j < w; j++) {
            int base = AboveRow[AR_OFF + j] + LeftCol[AR_OFF + i] -
                       AboveRow[AR_OFF - 1];
            int pLeft = base - LeftCol[AR_OFF + i];
            if (pLeft < 0) pLeft = -pLeft;
            int pTop = base - AboveRow[AR_OFF + j];
            if (pTop < 0) pTop = -pTop;
            int pTopLeft = base - AboveRow[AR_OFF - 1];
            if (pTopLeft < 0) pTopLeft = -pTopLeft;
            if (pLeft <= pTop && pLeft <= pTopLeft)
                pred_buf[i * w + j] = LeftCol[AR_OFF + i];
            else if (pTop <= pTopLeft)
                pred_buf[i * w + j] = AboveRow[AR_OFF + j];
            else
                pred_buf[i * w + j] = AboveRow[AR_OFF - 1];
        }
    }
}

/* Recursive (filter) intra prediction (spec 7.11.2.3) */
static void filter_intra_predict(int filter_intra_mode, int w, int h) {
    int w4 = w >> 2, h2 = h >> 1;
    for (int i2 = 0; i2 < h2; i2++) {
        for (int j4 = 0; j4 < w4; j4++) {
            int p[7];
            for (int i = 0; i < 7; i++) {
                if (i < 5) {
                    if (i2 == 0)
                        p[i] = AboveRow[AR_OFF + (j4 << 2) + i - 1];
                    else if (j4 == 0 && i == 0)
                        p[i] = LeftCol[AR_OFF + (i2 << 1) - 1];
                    else
                        p[i] = pred_buf[((i2 << 1) - 1) * w +
                                        (j4 << 2) + i - 1];
                } else {
                    if (j4 == 0)
                        p[i] = LeftCol[AR_OFF + (i2 << 1) + i - 5];
                    else
                        p[i] = pred_buf[((i2 << 1) + i - 5) * w + (j4 << 2) - 1];
                }
            }
            for (int i1 = 0; i1 < 2; i1++) {
                for (int j1 = 0; j1 < 4; j1++) {
                    int pr = 0;
                    for (int i = 0; i < 7; i++)
                        pr += av1_intra_filter_taps[filter_intra_mode]
                                                 [(i1 << 2) + j1][i] * p[i];
                    pred_buf[((i2 << 1) + i1) * w + (j4 << 2) + j1] =
                        av1_clip_pix8(av1_round2_signed(pr,
                            AV1_INTRA_FILTER_SCALE_BITS));
                }
            }
        }
    }
}

/* Directional intra prediction (spec 7.11.2.4) */
static void directional_predict(av1dec_t *d, int plane, int x, int y,
                                int haveLeft, int haveAbove, int mode,
                                int w, int h, int angleDelta,
                                int have_above_right, int have_below_left,
                                int filterType) {
    /* DFD: x/y arrive in HALF-plane coordinates and the bounds are
     * the HALF-plane frame edge (the kernels and the edge arrays
     * still run at native block dims -- see av1_predict_intra). */
    int fit_sh = av1_pfit(d, plane);   /* DFD v6: per-plane (the
     * chroma intra bounds are its NATIVE extents -- the shift is
     * the plane's own fold shift) */
    int shX = (plane ? d->seq.subsampling_x : 0) + fit_sh;
    int shY = (plane ? d->seq.subsampling_y : 0) + fit_sh;
    int maxX = ((d->mi.mi_cols * AV1_MI_SIZE) >> shX) - 1;
    int maxY = ((d->mi.mi_rows * AV1_MI_SIZE) >> shY) - 1;
    (void)have_above_right; (void)have_below_left;

    int pAngle = av1_mode_to_angle[mode] + angleDelta * AV1_ANGLE_STEP;
    int upsampleAbove = 0, upsampleLeft = 0;

    if (d->seq.enable_intra_edge_filter) {
        if (pAngle != 90 && pAngle != 180) {
            if (pAngle > 90 && pAngle < 180 && (w + h) >= 24) {
                /* filter corner process (7.11.2.7) */
                int s = LeftCol[AR_OFF + 0] * 5 + AboveRow[AR_OFF - 1] * 6 +
                        AboveRow[AR_OFF + 0] * 5;
                int v = av1_round2(s, 4);
                LeftCol[AR_OFF - 1] = (int16_t)v;
                AboveRow[AR_OFF - 1] = (int16_t)v;
            }
            if (haveAbove) {
                int strength = edge_filter_strength(w, h, filterType,
                                                    pAngle - 90);
                int avail = (maxX - x + 1) << fit_sh;   /* native reach */
                int numPx = (w < avail ? w : avail)
                            + (pAngle < 90 ? h : 0) + 1;
                edge_filter(numPx, strength, 0);
            }
            if (haveLeft) {
                int strength = edge_filter_strength(w, h, filterType,
                                                    pAngle - 180);
                int avail = (maxY - y + 1) << fit_sh;
                int numPx = (h < avail ? h : avail)
                            + (pAngle > 180 ? w : 0) + 1;
                edge_filter(numPx, strength, 1);
            }
        }
        upsampleAbove = edge_upsample_sel(w, h, filterType, pAngle - 90);
        int numPx = w + (pAngle < 90 ? h : 0);
        if (upsampleAbove) edge_upsample(numPx, 0);
        upsampleLeft = edge_upsample_sel(w, h, filterType, pAngle - 180);
        numPx = h + (pAngle > 180 ? w : 0);
        if (upsampleLeft) edge_upsample(numPx, 1);
    }

    int dx = 0, dy = 0;
    if (pAngle < 90) dx = av1_dr_intra_derivative[pAngle];
    else if (pAngle > 90 && pAngle < 180)
        dx = av1_dr_intra_derivative[180 - pAngle];
    if (pAngle > 90 && pAngle < 180)
        dy = av1_dr_intra_derivative[pAngle - 90];
    else if (pAngle > 180)
        dy = av1_dr_intra_derivative[270 - pAngle];

    if (pAngle < 90) {
        int maxBaseX = (w + h - 1) << upsampleAbove;
#if defined(__x86_64__) || defined(_M_X64)
        if (upsampleAbove == 0 && upsampleLeft == 0 && w >= 8 &&
            pred_have_avx2()) {
            if (dir_pred_avx2_core(w, h, pAngle)) return;
        }
#endif
        for (int i = 0; i < h; i++) {
            for (int j = 0; j < w; j++) {
                int idx = (i + 1) * dx;
                int base = (idx >> (6 - upsampleAbove)) + (j << upsampleAbove);
                int shift = (int)(((uint32_t)idx << upsampleAbove) >> 1) & 0x1F;
                if (base < maxBaseX)
                    pred_buf[i * w + j] = av1_round2(
                        AboveRow[AR_OFF + base] * (32 - shift) +
                        AboveRow[AR_OFF + base + 1] * shift, 5);
                else
                    pred_buf[i * w + j] = AboveRow[AR_OFF + maxBaseX];
            }
        }
    } else if (pAngle > 90 && pAngle < 180) {
#if defined(__x86_64__) || defined(_M_X64)
        if (upsampleAbove == 0 && upsampleLeft == 0 && w >= 8 &&
            pred_have_avx2()) {
            if (dir_pred_avx2_core(w, h, pAngle)) return;
        }
#endif
        for (int i = 0; i < h; i++) {
            for (int j = 0; j < w; j++) {
                int idx = (j << 6) - (i + 1) * dx;
                int base = idx >> (6 - upsampleAbove);
                if (base >= -(1 << upsampleAbove)) {
                    int shift = (int)(((uint32_t)idx << upsampleAbove) >> 1) & 0x1F;
                    pred_buf[i * w + j] = av1_round2(
                        AboveRow[AR_OFF + base] * (32 - shift) +
                        AboveRow[AR_OFF + base + 1] * shift, 5);
                } else {
                    int idx2 = (i << 6) - (j + 1) * dy;
                    int base2 = idx2 >> (6 - upsampleLeft);
                    int shift = (int)(((uint32_t)idx2 << upsampleLeft) >> 1) & 0x1F;
                    pred_buf[i * w + j] = av1_round2(
                        LeftCol[AR_OFF + base2] * (32 - shift) +
                        LeftCol[AR_OFF + base2 + 1] * shift, 5);
                }
            }
        }
    } else if (pAngle > 180) {
#if defined(__x86_64__) || defined(_M_X64)
        if (upsampleAbove == 0 && upsampleLeft == 0 && w >= 8 &&
            pred_have_avx2()) {
            if (dir_pred_avx2_core(w, h, pAngle)) return;
        }
#endif
        for (int i = 0; i < h; i++) {
            for (int j = 0; j < w; j++) {
                int idx = (j + 1) * dy;
                int base = (idx >> (6 - upsampleLeft)) + (i << upsampleLeft);
                int shift = (int)(((uint32_t)idx << upsampleLeft) >> 1) & 0x1F;
                pred_buf[i * w + j] = av1_round2(
                    LeftCol[AR_OFF + base] * (32 - shift) +
                    LeftCol[AR_OFF + base + 1] * shift, 5);
            }
        }
    } else if (pAngle == 90) {
        /* r2: pred_buf and AboveRow are both int16_t -- each row
         * is a raw 2w-byte copy; the element loop (and round 1's
         * sx_copy) was idiom-matched into one libc memcpy per row
         * (9.4K calls/frame at 4K). Exact-size switch now. */
        for (int i = 0; i < h; i++)
            sx_copy_x(&pred_buf[(size_t)i * w], &AboveRow[AR_OFF], 2 * w);
    } else { /* pAngle == 180 */
        for (int i = 0; i < h; i++)
            sx_fill16x(&pred_buf[(size_t)i * w],
                       (uint16_t)LeftCol[AR_OFF + i], w);
    }
}

/* DC intra prediction (spec 7.11.2.5) -- value computation split out
 * so the AVX2 fill twin can reuse the exact same arithmetic.
 * the w+h division strength-reduced -- log2w/log2h are
 * literals at every call site, so the switch selects a compile-time
 * divisor and the compiler emits the magic-multiply each case is
 * entitled to (same quotient as the runtime div for that geometry;
 * the default arm keeps the general division for any path that
 * passes non-literal dims). */
static int dc_value(int haveLeft, int haveAbove, int log2w, int log2h,
                    int w, int h) {
    int v = 128;   /* 1 << (BitDepth-1) */
    if (haveLeft && haveAbove) {
        int sum = 0;
        for (int k = 0; k < h; k++) sum += LeftCol[AR_OFF + k];
        for (int k = 0; k < w; k++) sum += AboveRow[AR_OFF + k];
        sum += (w + h) >> 1;
        switch ((log2w << 4) | log2h) {
        case (2 << 4) | 2: v = sum / 8;   break;
        case (2 << 4) | 3: v = sum / 12;  break;
        case (2 << 4) | 4: v = sum / 20;  break;
        case (2 << 4) | 5: v = sum / 36;  break;
        case (2 << 4) | 6: v = sum / 68;  break;
        case (3 << 4) | 2: v = sum / 12;  break;
        case (3 << 4) | 3: v = sum / 16;  break;
        case (3 << 4) | 4: v = sum / 24;  break;
        case (3 << 4) | 5: v = sum / 40;  break;
        case (3 << 4) | 6: v = sum / 72;  break;
        case (4 << 4) | 2: v = sum / 20;  break;
        case (4 << 4) | 3: v = sum / 24;  break;
        case (4 << 4) | 4: v = sum / 32;  break;
        case (4 << 4) | 5: v = sum / 48;  break;
        case (4 << 4) | 6: v = sum / 80;  break;
        case (5 << 4) | 2: v = sum / 36;  break;
        case (5 << 4) | 3: v = sum / 40;  break;
        case (5 << 4) | 4: v = sum / 48;  break;
        case (5 << 4) | 5: v = sum / 64;  break;
        case (5 << 4) | 6: v = sum / 96;  break;
        case (6 << 4) | 2: v = sum / 68;  break;
        case (6 << 4) | 3: v = sum / 72;  break;
        case (6 << 4) | 4: v = sum / 80;  break;
        case (6 << 4) | 5: v = sum / 96;  break;
        default:            v = sum / (w + h); break;
        }
    } else if (haveLeft) {
        int sum = 0;
        for (int k = 0; k < h; k++) sum += LeftCol[AR_OFF + k];
        v = av1_clip_pix8((sum + (h >> 1)) >> log2h);
    } else if (haveAbove) {
        int sum = 0;
        for (int k = 0; k < w; k++) sum += AboveRow[AR_OFF + k];
        v = av1_clip_pix8((sum + (w >> 1)) >> log2w);
    }
    return v;
}

static void dc_predict(int haveLeft, int haveAbove, int log2w, int log2h,
                       int w, int h) {
    int v = dc_value(haveLeft, haveAbove, log2w, log2h, w, h);
    for (int i = 0; i < h; i++)
        for (int j = 0; j < w; j++)
            pred_buf[i * w + j] = v;
}

/* Smooth intra prediction (spec 7.11.2.6) */
static void smooth_predict(int mode, int log2w, int log2h, int w, int h) {
    const int *smwx = log2w == 2 ? av1_sm_weights_4 :
                      log2w == 3 ? av1_sm_weights_8 :
                      log2w == 4 ? av1_sm_weights_16 :
                      log2w == 5 ? av1_sm_weights_32 : av1_sm_weights_64;
    const int *smwy = log2h == 2 ? av1_sm_weights_4 :
                      log2h == 3 ? av1_sm_weights_8 :
                      log2h == 4 ? av1_sm_weights_16 :
                      log2h == 5 ? av1_sm_weights_32 : av1_sm_weights_64;
    if (mode == AV1_SMOOTH_PRED) {
        for (int i = 0; i < h; i++) {
            for (int j = 0; j < w; j++) {
                int sp = smwy[i] * AboveRow[AR_OFF + j] +
                         (256 - smwy[i]) * LeftCol[AR_OFF + h - 1] +
                         smwx[j] * LeftCol[AR_OFF + i] +
                         (256 - smwx[j]) * AboveRow[AR_OFF + w - 1];
                pred_buf[i * w + j] = av1_round2(sp, 9);
            }
        }
    } else if (mode == AV1_SMOOTH_V_PRED) {
        for (int i = 0; i < h; i++) {
            for (int j = 0; j < w; j++) {
                int sp = smwy[i] * AboveRow[AR_OFF + j] +
                         (256 - smwy[i]) * LeftCol[AR_OFF + h - 1];
                pred_buf[i * w + j] = av1_round2(sp, 8);
            }
        }
    } else { /* SMOOTH_H */
        for (int i = 0; i < h; i++) {
            for (int j = 0; j < w; j++) {
                int sp = smwx[j] * LeftCol[AR_OFF + i] +
                         (256 - smwx[j]) * AboveRow[AR_OFF + w - 1];
                pred_buf[i * w + j] = av1_round2(sp, 8);
            }
        }
    }
}

/* ------------------------------------------------------------------ */
/* AVX2 kernel twins. Every lane performs the IDENTICAL integer       */
/* operation sequence as the scalar code (same multiplies, adds,      */
/* round2 = add-bias + shift, same min/max selection), so outputs     */
/* are bit-identical; reassociation only happens across int32 adds    */
/* whose partial sums stay below 2^31 (max smooth sum 260100), which  */
/* is exact in two's complement. BRAN_NO_PAVX=1 keeps the scalar     */
/* paths (twin gate); non-AVX2 hardware falls back automatically.    */
/* w == 4 blocks stay scalar (the vector win is below the prologue   */
/* cost); w >= 8 runs 8/16-lane chunks with a blend-masked tail       */
/* store (the splash bytes are inside pred_buf and are rewritten by  */
/* the next row before any read).                                     */
/* ------------------------------------------------------------------ */
#if defined(__x86_64__) || defined(_M_X64)
#include <immintrin.h>

static int pred_have_avx2(void) {
    static _Thread_local int cached = -1;
    if (cached < 0) {
        cached = __builtin_cpu_supports("avx2") ? 1 : 0;
        if (cached && getenv && getenv("BRAN_NO_PAVX")) cached = 0;
    }
    return cached;
}

/* int16 mirrors of the smooth weight tables (values <= 255) */
static const int16_t smw4[4]  = { 255, 149, 85, 64 };
static const int16_t smw8[8]  = { 255, 197, 146, 105, 73, 50, 37, 32 };
static const int16_t smw16[16] = { 255, 225, 196, 170, 145, 123, 102, 84,
                                   68, 54, 43, 33, 26, 20, 17, 16 };
static const int16_t smw32[32] = { 255, 240, 225, 210, 196, 182, 169, 157,
                                   145, 133, 122, 111, 101, 92, 83, 74,
                                   66, 59, 52, 45, 39, 34, 29, 25, 21, 17,
                                   14, 12, 10, 9, 8, 8 };
static const int16_t smw64[64] = {
    255, 248, 240, 233, 225, 218, 210, 203, 196, 189, 182, 176, 169, 163,
    156, 150, 144, 138, 133, 127, 121, 116, 111, 106, 101, 96, 91, 86, 82,
    77, 73, 69, 65, 61, 57, 54, 50, 47, 44, 41, 38, 35, 32, 29, 27, 25, 22,
    20, 18, 16, 15, 13, 12, 10, 9, 8, 7, 6, 6, 5, 5, 4, 4, 4
};

/* store n (8 or 16) int16 lanes of v at dst, preserving bytes past n
 * (blend with the old content; the next row's store overwrites them) */
__attribute__((target("avx2")))
static inline void pred_store_n(int16_t *dst, __m256i v, int n) {
    if (n == 16) {
        _mm256_storeu_si256((__m256i *)dst, v);
    } else {
        static const int16_t m8[16] = { -1, -1, -1, -1, -1, -1, -1, -1,
                                        0, 0, 0, 0, 0, 0, 0, 0 };
        __m256i old = _mm256_loadu_si256((const __m256i *)dst);
        __m256i mask = _mm256_loadu_si256((const __m256i *)m8);
        _mm256_storeu_si256((__m256i *)dst,
                            _mm256_blendv_epi8(old, v, mask));
    }
}

/* 8 int32 lanes -> 8 int16 (all values in [0, 255]) */
__attribute__((target("avx2")))
static inline __m128i pack8_epi32_to_epi16(__m256i x) {
    __m256i p = _mm256_packus_epi32(x, x);      /* per-128 lanes */
    p = _mm256_permute4x64_epi64(p, 0xD8);      /* qword 0xD8 fix */
    return _mm256_castsi256_si128(p);
}

/* ---- write-back: pred_buf -> frame, saturating clip == av1_clip_pix8 */
__attribute__((target("avx2")))
static void pred_store_avx2(uint8_t *p, int stride, int w, int h) {
    for (int i = 0; i < h; i++) {
        uint8_t *row = p + (size_t)i * stride;
        if (w == 4) {   /* exact 4-byte store: no splash past the block */
            __m128i v = _mm_loadl_epi64(
                (const __m128i *)&pred_buf[(size_t)i * w]);
            __m128i b = _mm_packus_epi16(v, v);
            *(uint32_t *)(row) = (uint32_t)_mm_cvtsi128_si32(b);
            continue;
        }
        int j = 0;
        for (; j + 16 <= w; j += 16) {
            __m256i v = _mm256_loadu_si256(
                (const __m256i *)&pred_buf[(size_t)i * w + j]);
            __m256i b = _mm256_packus_epi16(v, v);
            b = _mm256_permute4x64_epi64(b, 0xD8);
            _mm_storeu_si128((__m128i *)(row + j),
                             _mm256_castsi256_si128(b));
        }
        if (j < w) {   /* w % 16 == 8: one 8-lane chunk */
            __m128i v = _mm_loadu_si128(
                (const __m128i *)&pred_buf[(size_t)i * w + j]);
            __m128i b = _mm_packus_epi16(v, v);
            _mm_storel_epi64((__m128i *)(row + j), b);
            j += 8;
        }
        for (; j < w; j++)
            row[j] = (uint8_t)av1_clip_pix8(pred_buf[(size_t)i * w + j]);
    }
}

/* DFD SPEED ROUND -- the fold-store's BRAN_NO_AVX2FOLD twin gate
 * (shared with av1_tile.c's residual fold-add so one env pins the
 * whole fold family to the scalar lanes for hash-compare). */
static int getenv_no_avx2_fold(void) {
    static _Thread_local int cached = -1;
    if (cached < 0)
        cached = (getenv && getenv("BRAN_NO_AVX2FOLD")) ? 1 : 0;
    return cached;
}

/* DFD fold-store AVX2 twin: the 2x2 area-average of pred_buf onto the
 * half-res plane. 16 fold groups per iteration (32 int16 per source
 * row pair). Per-group math is the scalar loop's exactly:
 *   s = r0[2j] + r0[2j+1] + r1[2j] + r1[2j+1]
 *   clip_pix8((s + 2) >> 2), with the ROUND-HALF-TO-EVEN tie
 *   adjustment ((s&3)==2 && q odd -> q--) -- the v1.0.6 bleed round:
 *   the old round-half-up carried a +0.125/op mean DC bias that the
 *   causal intra edge chain COMPOUNDED (see the scalar fold-store
 *   note). Both twins mirror the adjustment bit-exactly, so the
 *   BRAN_NO_AVX2FOLD hash A/B still holds.
 * Lane choreography (pred_buf holds prediction samples -- pair sums
 * are far inside int16 range, so epi16 hadd cannot wrap):
 *   t = hadd_epi16(r0lo, r0hi) pairs each row's groups: per 128-lane
 *   the low 4 lanes are the FIRST operand's pairs, the next 4 the
 *   SECOND's (r0 groups j..j+3, j+8..j+11 in the low half, j+4..j+7,
 *   j+12..j+15 in the high);
 *   S = t_row0 + t_row1 has qword order [j..j+3, j+8..j+11, j+4..j+7,
 *   j+12..j+15] -- the 0xD8 qword permute makes it [0..15]
 *   contiguous; q = srai_epi16(s + 2, 2), tie = (s&3)==2,
 *   q -= tie & (q&1); packus_epi16 (== clip_pix8 for
 *   in-range int16) + the mandatory POST-PACK 0xD8 permute (the
 *   256-bit pack's low128 is packus(s.low, s.low) -- see the inline
 *   note), store 16 bytes. The scalar tail covers w%32 and small
 *   blocks. Bit-exact with the scalar fold by construction; the
 *   fold A/B gate hash-compares the two lanes (BRAN_NO_AVX2FOLD=1). */
/* DFD v9: rq (non-NULL) receives the fold's rounding residue
 * delta = s - 4*v per fit cell (the CFL-exact box-sum input --
 * see the ec_qres field block); NULL skips the side store (the
 * lanes without the residue plane pay nothing). */
__attribute__((target("avx2")))
static void pred_fold_store_avx2(uint8_t *p, int stride, int w, int h,
                                 int8_t *rq, int qrs) {
    int hw = w >> 1, hh = h >> 1;
    for (int i = 0; i < hh; i++) {
        uint8_t *rp = p + (size_t)i * stride;
        int8_t *rqp = rq ? rq + (size_t)i * qrs : NULL;
        const int16_t *r0 = &pred_buf[(size_t)(2 * i) * w];
        const int16_t *r1 = r0 + w;
        int j = 0;
        for (; j + 16 <= hw; j += 16) {
            __m256i a = _mm256_loadu_si256((const __m256i *)(r0 + 2 * j));
            __m256i b = _mm256_loadu_si256((const __m256i *)(r0 + 2 * j + 16));
            __m256i c = _mm256_loadu_si256((const __m256i *)(r1 + 2 * j));
            __m256i d = _mm256_loadu_si256((const __m256i *)(r1 + 2 * j + 16));
            __m256i t0 = _mm256_hadd_epi16(a, b);
            __m256i t1 = _mm256_hadd_epi16(c, d);
            __m256i s = _mm256_add_epi16(t0, t1);
            s = _mm256_permute4x64_epi64(s, 0xD8);
            __m256i q = _mm256_srai_epi16(
                _mm256_add_epi16(s, _mm256_set1_epi16(2)), 2);
            __m256i tie = _mm256_cmpeq_epi16(
                _mm256_and_si256(s, _mm256_set1_epi16(3)),
                _mm256_set1_epi16(2));
            __m256i adj = _mm256_and_si256(
                tie, _mm256_and_si256(q, _mm256_set1_epi16(1)));
            q = _mm256_sub_epi16(q, adj);
            __m256i pk = _mm256_packus_epi16(q, q);
            /* the 256-bit pack's low128 is packus(s.low, s.low) -- the
             * [q0,q2,q1,q3] qword permute the store kernels all use
             * reorders it to [S0..S15]; without it the 16-byte store
             * duplicated the first 8 fold values (the fold A/B gate
             * caught it at the first content frame). */
            pk = _mm256_permute4x64_epi64(pk, 0xD8);
            _mm_storeu_si128((__m128i *)(rp + j),
                             _mm256_castsi256_si128(pk));
            if (rqp) {
                /* DFD v9: delta = s - 4*q in {-2..+2}; packs_epi16
                 * (signed) can never saturate at these magnitudes;
                 * the same post-pack 0xD8 permute as the value
                 * store, then the 16-byte int8 side store. */
                __m256i dl = _mm256_sub_epi16(
                    s, _mm256_slli_epi16(q, 2));
                __m256i dp = _mm256_packs_epi16(dl, dl);
                dp = _mm256_permute4x64_epi64(dp, 0xD8);
                _mm_storeu_si128((__m128i *)(rqp + j),
                                 _mm256_castsi256_si128(dp));
            }
        }
        for (; j < hw; j++) {
            int s = r0[2 * j] + r0[2 * j + 1] + r1[2 * j] + r1[2 * j + 1];
            int v = (s + 2) >> 2;
            if ((s & 3) == 2 && (v & 1)) v--;   /* half-to-even */
            rp[j] = (uint8_t)av1_clip_pix8(v);
            if (rqp) rqp[j] = (int8_t)(s - 4 * v);
        }
    }
}

/* ---- PAETH (7.11.2.2) ---- */
__attribute__((target("avx2")))
static void paeth_predict_avx2(int w, int h) {
    const int16_t tl = AboveRow[AR_OFF - 1];
    __m256i vTL = _mm256_set1_epi16(tl);
    for (int i = 0; i < h; i++) {
        const int16_t l = LeftCol[AR_OFF + i];
        __m256i vL = _mm256_set1_epi16(l);
        __m256i dT = _mm256_set1_epi16(l > tl ? l - tl : tl - l);
        int j = 0;
        for (; j + 16 <= w; j += 16) {
            __m256i vA = _mm256_loadu_si256(
                (const __m256i *)&AboveRow[AR_OFF + j]);
            __m256i dL = _mm256_abs_epi16(_mm256_sub_epi16(vA, vTL));
            __m256i dTL = _mm256_abs_epi16(
                _mm256_sub_epi16(_mm256_add_epi16(vA, vL),
                                 _mm256_add_epi16(vTL, vTL)));
            /* mL: dL <= dT && dL <= dTL ; mA: !mL && dT <= dTL */
            __m256i mL = _mm256_xor_si256(
                _mm256_or_si256(_mm256_cmpgt_epi16(dL, dT),
                                _mm256_cmpgt_epi16(dL, dTL)),
                _mm256_set1_epi16(-1));
            __m256i mA = _mm256_and_si256(
                _mm256_xor_si256(mL, _mm256_set1_epi16(-1)),
                _mm256_xor_si256(_mm256_cmpgt_epi16(dT, dTL),
                                 _mm256_set1_epi16(-1)));
            __m256i out = _mm256_blendv_epi8(vTL, vA, mA);
            out = _mm256_blendv_epi8(out, vL, mL);
            pred_store_n(&pred_buf[(size_t)i * w + j], out, 16);
        }
        if (j < w) {   /* 8-lane tail */
            __m128i vA = _mm_loadu_si128(
                (const __m128i *)&AboveRow[AR_OFF + j]);
            __m128i vTl = _mm256_castsi256_si128(vTL);
            __m128i vLi = _mm256_castsi256_si128(vL);
            __m128i dL = _mm_abs_epi16(_mm_sub_epi16(vA, vTl));
            __m128i dTL = _mm_abs_epi16(
                _mm_sub_epi16(_mm_add_epi16(vA, vLi),
                              _mm_add_epi16(vTl, vTl)));
            __m128i dTi = _mm256_castsi256_si128(dT);
            __m128i mL = _mm_xor_si128(
                _mm_or_si128(_mm_cmpgt_epi16(dL, dTi),
                             _mm_cmpgt_epi16(dL, dTL)),
                _mm_set1_epi16(-1));
            __m128i mA = _mm_and_si128(
                _mm_xor_si128(mL, _mm_set1_epi16(-1)),
                _mm_xor_si128(_mm_cmpgt_epi16(dTi, dTL),
                              _mm_set1_epi16(-1)));
            __m128i out = _mm_blendv_epi8(vTl, vA, mA);
            out = _mm_blendv_epi8(out, vLi, mL);
            _mm_storeu_si128((__m128i *)&pred_buf[(size_t)i * w + j], out);
        }
    }
}

/* ---- SMOOTH (7.11.2.6), 3 variants, 8 lanes/iter in int32 ---- */
__attribute__((target("avx2")))
static void smooth_predict_avx2(int mode, int log2w, int log2h, int w, int h) {
    const int16_t *smwx = log2w == 2 ? smw4 : log2w == 3 ? smw8 :
                          log2w == 4 ? smw16 :
                          log2w == 5 ? smw32 : smw64;
    const int16_t *smwy = log2h == 2 ? smw4 : log2h == 3 ? smw8 :
                          log2h == 4 ? smw16 :
                          log2h == 5 ? smw32 : smw64;
    const int lh = LeftCol[AR_OFF + h - 1];
    const int aw = AboveRow[AR_OFF + w - 1];
    const __m256i R9 = _mm256_set1_epi32(1 << 8);
    for (int i = 0; i < h; i++) {
        const int wy = smwy[i];
        const int li = LeftCol[AR_OFF + i];
        const __m256i vWy = _mm256_set1_epi32(wy);
        const __m256i vWyC = _mm256_set1_epi32(256 - wy);
        const __m256i vLh = _mm256_set1_epi32((256 - wy) * lh);
        const __m256i vLi = _mm256_set1_epi32(li);
        const __m256i vAw = _mm256_set1_epi32(aw);
        int j = 0;
        for (; j + 8 <= w; j += 8) {
            __m256i vA = _mm256_cvtepu16_epi32(_mm_loadu_si128(
                (const __m128i *)&AboveRow[AR_OFF + j]));
            __m256i vWx = _mm256_cvtepu16_epi32(_mm_loadu_si128(
                (const __m128i *)&smwx[j]));
            __m256i sp;
            if (mode == AV1_SMOOTH_PRED) {
                __m256i vWxC = _mm256_sub_epi32(_mm256_set1_epi32(256), vWx);
                sp = _mm256_add_epi32(
                    _mm256_add_epi32(_mm256_mullo_epi32(vWy, vA), vLh),
                    _mm256_add_epi32(_mm256_mullo_epi32(vWx, vLi),
                                     _mm256_mullo_epi32(vWxC, vAw)));
            } else if (mode == AV1_SMOOTH_V_PRED) {
                sp = _mm256_add_epi32(_mm256_mullo_epi32(vWy, vA), vLh);
            } else {  /* SMOOTH_H */
                __m256i vWxC = _mm256_sub_epi32(_mm256_set1_epi32(256), vWx);
                sp = _mm256_add_epi32(_mm256_mullo_epi32(vWx, vLi),
                                      _mm256_mullo_epi32(vWxC, vAw));
            }
            /* round2(sp, 9) for sp >= 0; round2(sp, 8) for the V/H
             * variants (still positive) */
            if (mode == AV1_SMOOTH_PRED)
                sp = _mm256_srai_epi32(_mm256_add_epi32(sp, R9), 9);
            else
                sp = _mm256_srai_epi32(_mm256_add_epi32(
                    sp, _mm256_set1_epi32(1 << 7)), 8);
            __m128i o = pack8_epi32_to_epi16(sp);
            _mm_storeu_si128((__m128i *)&pred_buf[(size_t)i * w + j], o);
        }
        /* w is a power of two >= 8: no tail lanes */
    }
}

/* ---- DC fill (7.11.2.5): v computed by the scalar twin ---- */
__attribute__((target("avx2")))
static void dc_fill_avx2(int v, int w, int h) {
    __m256i vv = _mm256_set1_epi16((int16_t)v);
    __m128i v8 = _mm256_castsi256_si128(vv);
    for (int i = 0; i < h; i++) {
        int j = 0;
        for (; j + 16 <= w; j += 16)
            _mm256_storeu_si256((__m256i *)&pred_buf[(size_t)i * w + j], vv);
        if (j < w) {
            _mm_storeu_si128((__m128i *)&pred_buf[(size_t)i * w + j], v8);
        }
    }
}

/* ---- Directional (7.11.2.4), upsampled edges stay scalar ----
 * z1: pAngle < 90  -- Above tap, contiguous, constant shift per row
 * z2: 90 < pAngle < 180 -- Above tap (base = j + off) with a LeftCol
 *      fallback for base < -1 lanes (gather)
 * z3: pAngle > 180 -- LeftCol tap (gather; dy linear in j) */
__attribute__((target("avx2")))
static void dir_z1_avx2(int w, int h, int dx, int maxBaseX) {
    for (int i = 0; i < h; i++) {
        int idx = (i + 1) * dx;
        int base0 = idx >> 6;
        int s = (int)(((uint32_t)idx) >> 1) & 0x1F;
        __m256i vAclamp = _mm256_set1_epi16(
            (int16_t)AboveRow[AR_OFF + maxBaseX]);
        __m256i v0 = _mm256_set1_epi16((int16_t)(32 - s));
        __m256i v1 = _mm256_set1_epi16((int16_t)s);
        const __m256i bias = _mm256_set1_epi16(1 << 4);
        for (int j = 0; j + 16 <= w; j += 16) {
            if (base0 + j >= maxBaseX) {
                /* every remaining lane is clamped: no loads at all
                 * (base0 can reach 1023 -- far past the edge array) */
                for (int t = j; t < w; t++)
                    pred_buf[(size_t)i * w + t] = AboveRow[AR_OFF + maxBaseX];
                j = w;
                break;
            }
            const int16_t *a = &AboveRow[AR_OFF + base0 + j];
            __m256i a0 = _mm256_loadu_si256((const __m256i *)a);
            __m256i a1 = _mm256_loadu_si256((const __m256i *)(a + 1));
            __m256i out = _mm256_srai_epi16(
                _mm256_add_epi16(bias,
                    _mm256_add_epi16(_mm256_mullo_epi16(a0, v0),
                                     _mm256_mullo_epi16(a1, v1))), 5);
            /* clamp lanes with base >= maxBaseX to A[maxBaseX] */
            __m256i jv = _mm256_add_epi16(_mm256_set1_epi16((int16_t)base0),
                _mm256_add_epi16(_mm256_set1_epi16((int16_t)j),
                    _mm256_setr_epi16(0, 1, 2, 3, 4, 5, 6, 7,
                                      8, 9, 10, 11, 12, 13, 14, 15)));
            __m256i ok = _mm256_cmpgt_epi16(
                _mm256_set1_epi16((int16_t)maxBaseX), jv);  /* jv < max */
            out = _mm256_blendv_epi8(vAclamp, out, ok);
            pred_store_n(&pred_buf[(size_t)i * w + j], out, 16);
        }
        for (int j = w & ~15; j < w; j++) {
            int base = base0 + j;
            if (base < maxBaseX)
                pred_buf[(size_t)i * w + j] = av1_round2(
                    AboveRow[AR_OFF + base] * (32 - s) +
                    AboveRow[AR_OFF + base + 1] * s, 5);
            else
                pred_buf[(size_t)i * w + j] = AboveRow[AR_OFF + maxBaseX];
        }
    }
}

/* z2 row: A-path for j >= thr, LeftCol gather for j < thr */
__attribute__((target("avx2")))
static void dir_z2_avx2(int w, int h, int dx, int dy) {
    for (int i = 0; i < h; i++) {
        int c = (i + 1) * dx;
        int off = (int)((-c) >> 6);          /* floor(-c/64): base = j + off */
        int s = (int)(((uint32_t)(-c)) >> 1) & 0x1F;
        int thr = -1 - off;                  /* base >= -1  <=>  j >= thr */
        const __m256i bias = _mm256_set1_epi16(1 << 4);
        if (thr <= 0) {
            /* pure Above path: contiguous two-tap, constant shift */
            __m256i v0 = _mm256_set1_epi16((int16_t)(32 - s));
            __m256i v1 = _mm256_set1_epi16((int16_t)s);
            for (int j = 0; j + 16 <= w; j += 16) {
                const int16_t *a = &AboveRow[AR_OFF + off + j];
                __m256i a0 = _mm256_loadu_si256((const __m256i *)a);
                __m256i a1 = _mm256_loadu_si256((const __m256i *)(a + 1));
                __m256i out = _mm256_srai_epi16(
                    _mm256_add_epi16(bias,
                        _mm256_add_epi16(_mm256_mullo_epi16(a0, v0),
                                         _mm256_mullo_epi16(a1, v1))), 5);
                pred_store_n(&pred_buf[(size_t)i * w + j], out, 16);
            }
            for (int j = w & ~15; j < w; j++) {
                int base = off + j;
                pred_buf[(size_t)i * w + j] = av1_round2(
                    AboveRow[AR_OFF + base] * (32 - s) +
                    AboveRow[AR_OFF + base + 1] * s, 5);
            }
            continue;
        }
        if (thr >= w) {
            /* pure LeftCol path for the whole row: gather. Indices are
             * clamped into the documented edge support range (-4..258,
             * keeping base+1 <= 259); real streams never exceed it (the
             * clamped lanes would be bit-identical OOB reads otherwise). */
            const __m256i lo = _mm256_set1_epi32(-4);
            const __m256i hi = _mm256_set1_epi32(258);
            for (int j = 0; j < w; j += 8) {
                __m256i jj = _mm256_add_epi32(
                    _mm256_set1_epi32(j),
                    _mm256_setr_epi32(0, 1, 2, 3, 4, 5, 6, 7));
                __m256i idx2 = _mm256_sub_epi32(
                    _mm256_set1_epi32(i << 6),
                    _mm256_mullo_epi32(
                        _mm256_add_epi32(jj, _mm256_set1_epi32(1)),
                        _mm256_set1_epi32(dy)));
                __m256i base2 = _mm256_srai_epi32(idx2, 6);
                base2 = _mm256_min_epi32(_mm256_max_epi32(base2, lo), hi);
                __m256i s2 = _mm256_and_si256(
                    _mm256_srli_epi32(idx2, 1), _mm256_set1_epi32(0x1F));
                __m256i l0 = _mm256_i32gather_epi32(
                    (const int *)(LeftCol + AR_OFF), base2, 2);
                __m256i l1 = _mm256_i32gather_epi32(
                    (const int *)(LeftCol + AR_OFF),
                    _mm256_add_epi32(base2, _mm256_set1_epi32(1)), 2);
                __m256i m0 = _mm256_and_si256(l0, _mm256_set1_epi32(0xFFFF));
                __m256i m1 = _mm256_and_si256(l1, _mm256_set1_epi32(0xFFFF));
                __m256i w0 = _mm256_sub_epi32(_mm256_set1_epi32(32), s2);
                __m256i out = _mm256_srai_epi32(
                    _mm256_add_epi32(
                        _mm256_set1_epi32(1 << 4),
                        _mm256_add_epi32(
                            _mm256_mullo_epi32(m0, w0),
                            _mm256_mullo_epi32(m1, s2))), 5);
                __m128i o = pack8_epi32_to_epi16(out);
                _mm_storeu_si128((__m128i *)&pred_buf[(size_t)i * w + j], o);
            }
            continue;
        }
        /* mixed row: scalar for j < thr (few lanes), AVX for the rest */
        int j = 0;
        for (; j < thr && j < w; j++) {
            int idx2 = (i << 6) - (j + 1) * dy;
            int base2 = idx2 >> 6;
            int s2 = (int)(((uint32_t)idx2) >> 1) & 0x1F;
            pred_buf[(size_t)i * w + j] = av1_round2(
                LeftCol[AR_OFF + base2] * (32 - s2) +
                LeftCol[AR_OFF + base2 + 1] * s2, 5);
        }
        __m256i v0 = _mm256_set1_epi16((int16_t)(32 - s));
        __m256i v1 = _mm256_set1_epi16((int16_t)s);
        for (; j + 16 <= w; j += 16) {
            const int16_t *a = &AboveRow[AR_OFF + off + j];
            __m256i a0 = _mm256_loadu_si256((const __m256i *)a);
            __m256i a1 = _mm256_loadu_si256((const __m256i *)(a + 1));
            __m256i out = _mm256_srai_epi16(
                _mm256_add_epi16(bias,
                    _mm256_add_epi16(_mm256_mullo_epi16(a0, v0),
                                     _mm256_mullo_epi16(a1, v1))), 5);
            pred_store_n(&pred_buf[(size_t)i * w + j], out, 16);
        }
        for (; j < w; j++) {
            int base = off + j;
            pred_buf[(size_t)i * w + j] = av1_round2(
                AboveRow[AR_OFF + base] * (32 - s) +
                AboveRow[AR_OFF + base + 1] * s, 5);
        }
    }
}

/* z3: LeftCol tap, gather over j (idx = (j+1)*dy linear). Indices
 * clamped to the edge support range exactly like the z2 gather. */
__attribute__((target("avx2")))
static void dir_z3_avx2(int w, int h, int dy) {
    const __m256i lo = _mm256_set1_epi32(-4);
    const __m256i hi = _mm256_set1_epi32(258);
    for (int i = 0; i < h; i++) {
        __m256i vi = _mm256_set1_epi32(i);
        for (int j = 0; j + 8 <= w; j += 8) {
            __m256i jj = _mm256_add_epi32(
                _mm256_set1_epi32(j),
                _mm256_setr_epi32(0, 1, 2, 3, 4, 5, 6, 7));
            __m256i idx = _mm256_mullo_epi32(
                _mm256_add_epi32(jj, _mm256_set1_epi32(1)),
                _mm256_set1_epi32(dy));
            __m256i base = _mm256_add_epi32(_mm256_srai_epi32(idx, 6), vi);
            base = _mm256_min_epi32(_mm256_max_epi32(base, lo), hi);
            __m256i s = _mm256_and_si256(_mm256_srli_epi32(idx, 1),
                                          _mm256_set1_epi32(0x1F));
            __m256i l0 = _mm256_i32gather_epi32(
                (const int *)(LeftCol + AR_OFF), base, 2);
            __m256i l1 = _mm256_i32gather_epi32(
                (const int *)(LeftCol + AR_OFF),
                _mm256_add_epi32(base, _mm256_set1_epi32(1)), 2);
            __m256i m0 = _mm256_and_si256(l0, _mm256_set1_epi32(0xFFFF));
            __m256i m1 = _mm256_and_si256(l1, _mm256_set1_epi32(0xFFFF));
            __m256i w0 = _mm256_sub_epi32(_mm256_set1_epi32(32), s);
            __m256i out = _mm256_srai_epi32(
                _mm256_add_epi32(
                    _mm256_set1_epi32(1 << 4),
                    _mm256_add_epi32(_mm256_mullo_epi32(m0, w0),
                                     _mm256_mullo_epi32(m1, s))), 5);
            __m128i o = pack8_epi32_to_epi16(out);
            _mm_storeu_si128((__m128i *)&pred_buf[(size_t)i * w + j], o);
        }
        for (int j = w & ~7; j < w; j++) {
            int idx = (j + 1) * dy;
            int base = (idx >> 6) + i;
            int s = (int)(((uint32_t)idx) >> 1) & 0x1F;
            pred_buf[(size_t)i * w + j] = av1_round2(
                LeftCol[AR_OFF + base] * (32 - s) +
                LeftCol[AR_OFF + base + 1] * s, 5);
        }
    }
}

/* AVX2 pixel-loop core for directional_predict: called AFTER the
 * scalar edge prep (corner filter, edge_filter, upsample selection)
 * with upsampleAbove == upsampleLeft == 0 and w >= 8; returns 0 if
 * the geometry needs the scalar twin. pAngle/dx/dy are the scalar
 * values, re-derived here identically (cheap, keeps the interface
 * small). */
__attribute__((target("avx2")))
static int dir_pred_avx2_core(int w, int h, int pAngle) {
    int dx = 0, dy = 0;
    if (pAngle < 90) dx = av1_dr_intra_derivative[pAngle];
    else if (pAngle > 90 && pAngle < 180)
        dx = av1_dr_intra_derivative[180 - pAngle];
    if (pAngle > 90 && pAngle < 180) dy = av1_dr_intra_derivative[pAngle - 90];
    else if (pAngle > 180) dy = av1_dr_intra_derivative[270 - pAngle];

    if (pAngle == 90) {
        for (int i = 0; i < h; i++)
            memcpy(&pred_buf[(size_t)i * w], &AboveRow[AR_OFF],
                   (size_t)w * sizeof(int16_t));
        return 1;
    }
    if (pAngle == 180) {
        for (int i = 0; i < h; i++) {
            __m256i vv = _mm256_set1_epi16(LeftCol[AR_OFF + i]);
            __m128i v8 = _mm256_castsi256_si128(vv);
            int j = 0;
            for (; j + 16 <= w; j += 16)
                _mm256_storeu_si256(
                    (__m256i *)&pred_buf[(size_t)i * w + j], vv);
            if (j < w)
                _mm_storeu_si128((__m128i *)&pred_buf[(size_t)i * w + j],
                                 v8);
        }
        return 1;
    }
    if (w < 8) return 0;    /* scalar twin for 4-wide */

    if (pAngle < 90) {
        int maxBaseX = (w + h - 1);
        dir_z1_avx2(w, h, dx, maxBaseX);
        return 1;
    }
    if (pAngle > 90 && pAngle < 180) {
        dir_z2_avx2(w, h, dx, dy);
        return 1;
    }
    /* pAngle > 180 */
    dir_z3_avx2(w, h, dy);
    return 1;
}
#endif /* x86-64 */

/* ------------------------------------------------------------------ */
/* DFD exact-edge cache (the v1.0.6 bleed round; the design and the
 * race-freedom argument live in the ec_row/ec_col field block in
 * av1_tile.h). This file owns the PRED-side of the cache: the edge
 * GATHER (the native boundary row/col instead of the half-plane's
 * phase-mixed fold groups), the pred-only strip write at the
 * fold-store (skip / eob-0 intra TUs), the CfL native-AC amendment,
 * and the pred_buf view for av1_tile.c's recon-side strip write.    */

/* the current thread's TU prediction buffer (av1_tile.c's
 * nec_write_recon reads it while the TU's pred is still live). */
int16_t *av1_pred_buf(void) { return pred_buf; }

/* ---- row access helpers (the ODD-ROW SHADOW; see the ec_shadow
 * field block in av1_internal.h and the design note in
 * av1_tile.h): native row R (odd) lives at shadow row R>>1,
 * direct-mapped, no slots or eviction. The write variant returns
 * the row pointer for strip stores; both are no-ops without the fit
 * lane / the shadow bind. */
const uint8_t *av1_pred_ec_row_find(av1dec_t *d, int plane, int rowY) {
    /* round-12: PER-PLANE gate (av1_pfit, not the lane's fit_sh) --
     * the v6/v7 chroma runs at native geometry and must NEVER read
     * the folded-index shadow machinery; the ungated call sites
     * (the main above-row gather, the no-left-with-above corner)
     * leaked the chroma onto the shadows for 16,917 TUs/frame on
     * the sealed clip -- the +-1 poison seed of the chroma edge
     * chain (the ~12.6-MAD regional chroma wash). */
    if (!av1_pfit(d, plane) || !d->ec_shadow[plane] || (rowY & 1) == 0 ||
        (rowY >> 1) >= d->ec_sh)
        return NULL;
    return d->ec_shadow[plane] + (size_t)(rowY >> 1) * d->ec_sstride[plane];
}

uint8_t *av1_pred_ec_row_slot(av1dec_t *d, int plane, int rowY) {
    if (!av1_pfit(d, plane) || !d->ec_shadow[plane] || (rowY & 1) == 0 ||
        (rowY >> 1) >= d->ec_sh)   /* round-12: per-plane (see above) */
        return NULL;
    return d->ec_shadow[plane] + (size_t)(rowY >> 1) * d->ec_sstride[plane];
}

void av1_pred_ec_strips(av1_tile_t *t, int plane, int x, int y,
                        int w, int h) {
    av1dec_t *d = t->d;
    if (!av1_pfit(d, plane)) return;   /* round-12: per-plane -- the
     * v6/v7 CHROMA is native geometry; its strip writes would go
     * through the folded-index shadow machinery (the v2-era design)
     * and poison the chroma edge chain */
    if (!d->ec_shadow[plane] || !d->ec_colsh[plane]) return;
    /* Edge TUs legally extend past the frame (the last 64x64 TX at a
     * 2160-tall frame covers rows 2112..2175); the planes carry
     * padding for that, the caches do not -- and never needs it: the
     * edge gather clamps to the plane dims, so samples past the
     * frame are never read. Clamp the writes to the same dims. */
    int subXN = plane ? d->seq.subsampling_x : 0;
    int subYN = plane ? d->seq.subsampling_y : 0;
    int pw = (d->mi.mi_cols * AV1_MI_SIZE) >> subXN;
    int ph = (d->mi.mi_rows * AV1_MI_SIZE) >> subYN;
    /* ROUND-13 STRIP-WRITE REDUCTION (take 2): the odd rows
     * <r % 4 == 3> only. Every ec_shadow read lands on such a row:
     * the reader's top row 2y is 4-aligned (the TX grid steps by
     * 4), so the read row 2y-1 == 3 (mod 4) -- covering the corner
     * (2y-1, 2x-1) and the above-right reach that the round-12
     * bottom-row-only attempt missed on taller neighbors (their
     * INTERIOR rows own the reader's boundary row; forensics: the
     * corner at (23,863) read the 128 alloc fill). The right
     * column below stays full-height (the below-left reach reads
     * down it, both parities of row). */
    /* ROUND-15 (the v10 lesson): the rebuild lanes (v3 / v10) read
     * EVERY odd native row at the slot refresh -- full odd-row
     * coverage under them (the r%4==3 reduction serves only the
     * intra edge gathers of the folded lanes). */
    int rfull = d->dfd_v3 || d->dfd_v10;
    for (int r = rfull ? 1 : 3; r < h; r += rfull ? 2 : 4) {
        if (y + r >= ph) break;
        uint8_t *rowc = d->ec_shadow[plane]
            + (size_t)((y + r) >> 1) * d->ec_sstride[plane];
        const int16_t *prow = pred_buf + (size_t)r * w;
        /* DFD v3 direct-slot: mirror the odd row into the slot */
        uint8_t *drow = NULL;
        if (av1_v3ds_live(d)) {
            drow = d->v3_dslot[plane] +
                (size_t)(y + r) * (plane ? d->v3_dstride / 2
                                          : d->v3_dstride) + x;
        }
        for (int j = 0; j < w && x + j < pw; j++) {
            uint8_t v = (uint8_t)av1_clip_pix8(prow[j]);
            rowc[x + j] = v;
            if (drow) drow[j] = v;
        }
    }
    if (x + w - 1 < pw) {
        uint8_t *colp = d->ec_colsh[plane] + (size_t)((x + w - 1) >> 1);
        for (int r = 0; r < h && y + r < ph; r++)
            colp[(size_t)(y + r) * d->ec_csstride[plane]] =
                (uint8_t)av1_clip_pix8(
                    pred_buf[(size_t)r * w + (w - 1)]);;
    }
    /* DFD v3: the even rows -- DIRECT into the live slot's even
     * rows when the single-slot direct mode is armed (the rebuild
     * never runs), else the even-row plane (the rebuild's source). */
    if (av1_v3ds_live(d)) {
        int ds = plane ? d->v3_dstride / 2 : d->v3_dstride;
        for (int r = 0; r < h; r += 2) {
            if (y + r >= ph) break;
            uint8_t *rr = d->v3_dslot[plane] + (size_t)(y + r) * ds + x;
            const int16_t *prow = pred_buf + (size_t)r * w;
            for (int c = 0; c < w && x + c < pw; c++)
                rr[c] = (uint8_t)av1_clip_pix8(prow[c]);
        }
    } else if ((d->dfd_v3 || d->dfd_v10) && d->ec_row2[plane]) {
        /* round-12: the even-row plane exists ONLY for the v3 (and,
         * since the fifteenth round, the v10) quad-phase rebuild;
         * skip its writes on the live lanes */
        for (int r = 0; r < h; r += 2) {
            if (y + r >= ph) break;
            uint8_t *rr = d->ec_row2[plane] +
                (size_t)((y + r) >> 1) * d->ec_r2stride[plane];
            const int16_t *prow = pred_buf + (size_t)r * w;
            for (int c = 0; c < w && x + c < pw; c++)
                rr[x + c] = (uint8_t)av1_clip_pix8(prow[c]);
        }
    }
}

/* Main intra prediction entry (spec 7.11.2.1) */
void av1_predict_intra(av1_tile_t *t, int plane, int x, int y,
                       int have_left, int have_above,
                       int have_above_right, int have_below_left,
                       int mode, int log2w, int log2h,
                       const av1_intra_ctx_t *ictx) {
    av1dec_t *d = t->d;
    /* DFD v2: the intra kernels run at the TU's NATIVE block dims
     * into pred_buf; the half-res plane provides the edges (each
     * half sample replicated across its 2x2 native footprint) and
     * receives the 2x2 AREA-AVERAGE of the native prediction -- the
     * same fold the residual fold-add applies, so recon_half =
     * fold(pred_native) + fold(res_native) ~= the 2x-downscaled
     * native recon by construction. (The old lane shrank the blocks
     * and ran the kernels at half geometry: the directional angles'
     * slope, the smooth/edge-filter selection and the tiny-block
     * blend all operated at the WRONG scale -- real-content keyframes
     * decoded to garbage (chroma MAD ~115, luma degrading
     * left-to-right as the error compounded through the causal edge
     * chain); only the trivial black lead-in stayed bit-exact.) */
    g_pred_gather_left = 0; g_pred_gather_above = 0;
    int fit_sh = av1_pfit(d, plane);   /* DFD v6: per-plane -- the
     * v6 LUMA keeps the v2 folded-intra machinery (half-plane
     * position, native-dims kernels, fold store, the shadows);
     * the v6 CHROMA takes fit_sh==0 == the native lane verbatim
     * (real native chroma neighbors; no shadows needed). */
    if (fit_sh) {
        x >>= 1; y >>= 1;   /* the HALF-plane position; dims stay native */
    }
    int w = 1 << log2w, h = 1 << log2h;
    int stride;
    uint8_t *p = plane_ptr(d, plane, x, y, &stride);
    int maxX = (d->mi.mi_cols * AV1_MI_SIZE) >> fit_sh;
    int maxY = (d->mi.mi_rows * AV1_MI_SIZE) >> fit_sh;
    if (plane > 0) {
        maxX = ((d->mi.mi_cols * AV1_MI_SIZE) >>
                (d->seq.subsampling_x + fit_sh));
        maxY = ((d->mi.mi_rows * AV1_MI_SIZE) >>
                (d->seq.subsampling_y + fit_sh));
    }
    maxX -= 1;
    maxY -= 1;

    /* Build AboveRow / LeftCol (spec 7.11.2.1). Under fit, with the
     * exact-edge cache bound, the arrays hold the TRUE native edges:
     * the boundary row is the odd native row 2y-1 (each entry the
     * single native sample, no fold mixing) and the boundary col the
     * odd native col 2x-1. Without the cache (native lane, or a
     * scratch allocation failure) the legacy half-plane gather runs
     * unchanged. The two REPLICATE branches (one edge missing) read
     * the CURRENT row's left sample / current col's above sample:
     * the half plane's fold would phase-mix the row below / col to
     * the right, so the cache's exact boundary sample is used. */
    if (!have_above && have_left) {
        /* replicate the left column sample CurrFrame[y][x-1] */
        int lv;
        if (fit_sh && d->ec_colsh[plane] && (x << fit_sh) >= 1) {
            /* the TRUE (2y, 2x-1) from the odd-col shadow */
            lv = d->ec_colsh[plane][
                (size_t)(y << fit_sh) * d->ec_csstride[plane] +
                (((x << fit_sh) - 1) >> 1)];
        } else
            lv = p[-1];
        for (int i = 0; i < w + h; i++) AboveRow[AR_OFF + i] = (int16_t)lv;
    } else if (!have_above && !have_left) {
        for (int i = 0; i < w + h; i++) AboveRow[AR_OFF + i] = 127;
    } else {
        const uint8_t *ecr =
            av1_pred_ec_row_find(d, plane, (y << fit_sh) - 1);
        if (ecr) {
            g_pred_gather_above = 1;   /* round-12: exact shadow row */
        /* exact-edge: the above row = odd native row 2y-1, assembled
         * column-wise by every TU that ends at it (see the field
         * block in av1_tile.h); the reach mirrors the legacy lim. */
        int subXN = plane ? d->seq.subsampling_x : 0;
        int maxXN = (d->mi.mi_cols * AV1_MI_SIZE) >> subXN;
        int nx = x << fit_sh;
        int lastX = maxXN - 1;
        int limX = have_above_right ? (nx + 2 * w - 1) : (nx + w - 1);
        if (limX < lastX) lastX = limX;
        for (int i = 0; i < w + h; i++) {
            int cx = nx + i;
            if (cx > lastX) cx = lastX;
            AboveRow[AR_OFF + i] = ecr[cx];
        }
        } else {
        g_pred_gather_above = 2;   /* round-12: legacy fit-plane row */
        int aboveLimit = maxX;
        int lim = x + ((have_above_right ? 2 * w : w) >> fit_sh) - 1;
        if (lim < aboveLimit) aboveLimit = lim;
        for (int i = 0; i < w + h; i++) {
            int cx = ((x << fit_sh) + i) >> fit_sh;
            if (cx > aboveLimit) cx = aboveLimit;
            AboveRow[AR_OFF + i] = p[-stride - x + cx];
        }
        }
    }

    if (!have_left && have_above) {
        int tv;
        const uint8_t *ecr =
            av1_pred_ec_row_find(d, plane, (y << fit_sh) - 1);
        if (ecr) {
            tv = ecr[x << fit_sh];   /* the TRUE (2y-1, 2x) */
        } else
            tv = p[-stride];
        for (int i = 0; i < w + h; i++) LeftCol[AR_OFF + i] = (int16_t)tv;
    } else if (!have_left && !have_above) {
        for (int i = 0; i < w + h; i++) LeftCol[AR_OFF + i] = 129;
    } else if (fit_sh && d->ec_colsh[plane] && (x << fit_sh) >= 1) {
        /* exact-edge: the left col = odd native col 2x-1 from the
         * ODD-COL SHADOW (direct-mapped, full height -- the rolling
         * single-column cache it replaced served foreign values to
         * every Z-order BL/BR block); the below-left reach reads
         * down the same column. */
        g_pred_gather_left = 1;   /* round-12: exact branch taken */
        const uint8_t *colb = d->ec_colsh[plane];
        int cs = d->ec_csstride[plane];
        int ci = ((x << fit_sh) - 1) >> 1;
        int subYN = plane ? d->seq.subsampling_y : 0;
        int maxYN = (d->mi.mi_rows * AV1_MI_SIZE) >> subYN;
        int ny = y << fit_sh;
        int lastY = maxYN - 1;
        int limY = have_below_left ? (ny + 2 * h - 1) : (ny + h - 1);
        if (limY < lastY) lastY = limY;
        for (int i = 0; i < w + h; i++) {
            int cy = ny + i;
            if (cy > lastY) cy = lastY;
            LeftCol[AR_OFF + i] = colb[(size_t)cy * cs + ci];
        }
    } else {
        int leftLimit = maxY;
        int lim = y + ((have_below_left ? 2 * h : h) >> fit_sh) - 1;
        if (lim < leftLimit) leftLimit = lim;
        if (have_left) g_pred_gather_left = 2;   /* round-12: legacy */
        for (int i = 0; i < w + h; i++) {
            int cy = ((y << fit_sh) + i) >> fit_sh;
            if (cy > leftLimit) cy = leftLimit;
            LeftCol[AR_OFF + i] = p[(size_t)(cy - y) * stride - 1];
        }
    }

    /* corner (-1) */
    {
        const uint8_t *ecr =
            (have_above && fit_sh)
                ? av1_pred_ec_row_find(d, plane, (y << fit_sh) - 1) : NULL;
        const uint8_t *ecc =
            (fit_sh && !have_above && d->ec_colsh[plane] &&
             (x << fit_sh) >= 1)
                ? d->ec_colsh[plane] +
                  (size_t)(y << fit_sh) * d->ec_csstride[plane] +
                  (((x << fit_sh) - 1) >> 1)
                : NULL;
        if (ecr && have_left) {
            /* exact-edge corner: (2x-1, 2y-1) from the boundary row */
            AboveRow[AR_OFF - 1] = ecr[(x << fit_sh) - 1];
        } else if (ecr) {
            AboveRow[AR_OFF - 1] = ecr[x << fit_sh];
        } else if (ecc && have_left) {
            AboveRow[AR_OFF - 1] = ecc[0];
        } else if (have_above && have_left) {
            AboveRow[AR_OFF - 1] = p[-stride - 1];
        } else if (have_above) {
            AboveRow[AR_OFF - 1] = p[-stride];
        } else if (have_left) {
            AboveRow[AR_OFF - 1] = p[-1];
        } else {
            AboveRow[AR_OFF - 1] = 128;
        }
        LeftCol[AR_OFF - 1] = AboveRow[AR_OFF - 1];
    }
#ifdef AV1_PRED_DUMP
    {
        static int qt2_on = -1;
        if (qt2_on < 0) qt2_on = getenv("AV1_QUIET_TULOG") ? 1 : 0;
        if (qt2_on &&
            d->frame_counter == atoi(getenv("AV1_QUIET_TULOG"))) {
            /* round-12: hash the GATHERED edges (quiet, in-memory). */
            extern void av1_qt_pred_log3(int x, int y, int w, int h,
                                        int plane, int mode, int corner,
                                        int gates, const int16_t *lv,
                                        const int16_t *av);
            int gm = (have_left ? 1 : 0) | (have_above ? 2 : 0) |
                     (have_above_right ? 4 : 0) |
                     (have_below_left ? 8 : 0) |
                     (g_pred_gather_left << 4) |
                     (g_pred_gather_above << 6) |
                     (d->fit_sh ? 256 : 0) |
                     (d->ec_colsh[plane] ? 512 : 0) |
                     (d->ec_shadow[plane] ? 1024 : 0);
            int16_t lv[8], av[8];
            for (int i = 0; i < 8; i++) {
                lv[i] = LeftCol[AR_OFF + i];
                av[i] = AboveRow[AR_OFF + i];
            }
            av1_qt_pred_log3(x, y, w, h, plane, mode,
                             AboveRow[AR_OFF - 1], gm, lv, av);
        }
    }
#endif
#ifdef AV1_PRED_DUMP
    {
        static int ip_on = -1;
        if (ip_on < 0) ip_on = getenv("AV1_DBG_IPRED") ? 1 : 0;
        if (ip_on && plane == 0 &&
            d->frame_counter == atoi(getenv("AV1_DBG_IPRED"))) {
            const char *xe = getenv("AV1_DBG_IPRED_X");
            const char *ye = getenv("AV1_DBG_IPRED_Y");
            if ((!xe || x == atoi(xe)) && (!ye || y == atoi(ye))) {
                /* round-12 forensics: AV1_DBG_IPRED_FULL dumps the
                 * COMPLETE edge arrays (up to w+h-1 samples + the
                 * corner), not just the first 8 -- the first
                 * divergences live past index 7. */
                if (getenv("AV1_DBG_IPRED_FULL")) {
                    int nL = w + h - 1; if (nL > 132) nL = 132;
                    fprintf(stderr, "IPREDF f%d blk(%d,%d) %dx%d mode=%d "
                            "hl=%d ha=%d har=%d hbl=%d corner=%d L:",
                            d->frame_counter, y, x, w, h, mode, have_left,
                            have_above, have_above_right, have_below_left,
                            AboveRow[AR_OFF - 1]);
                    for (int i = 0; i < nL; i++)
                        fprintf(stderr, "%d,", LeftCol[AR_OFF + i]);
                    fprintf(stderr, " A:");
                    for (int i = 0; i < nL; i++)
                        fprintf(stderr, "%d,", AboveRow[AR_OFF + i]);
                    fprintf(stderr, "\n");
                } else
                fprintf(stderr, "IPRED f%d blk(%d,%d) %dx%d mode=%d "
                        "hl=%d ha=%d har=%d hbl=%d corner=%d "
                        "L0..7=%d,%d,%d,%d,%d,%d,%d,%d "
                        "A0..7=%d,%d,%d,%d,%d,%d,%d,%d\n",
                        d->frame_counter, y, x, w, h, mode, have_left,
                        have_above, have_above_right, have_below_left,
                        AboveRow[AR_OFF - 1],
                        LeftCol[AR_OFF + 0], LeftCol[AR_OFF + 1],
                        LeftCol[AR_OFF + 2], LeftCol[AR_OFF + 3],
                        LeftCol[AR_OFF + 4], LeftCol[AR_OFF + 5],
                        LeftCol[AR_OFF + 6], LeftCol[AR_OFF + 7],
                        AboveRow[AR_OFF + 0], AboveRow[AR_OFF + 1],
                        AboveRow[AR_OFF + 2], AboveRow[AR_OFF + 3],
                        AboveRow[AR_OFF + 4], AboveRow[AR_OFF + 5],
                        AboveRow[AR_OFF + 6], AboveRow[AR_OFF + 7]);
            }
        }
    }
#endif

    /* prediction */
    if (w == 2 || h == 2) {
        /* DFD tiny-block fallback: a full-res 4xN / Nx4 TU folding
         * to a 2xN / Nx2 half-res block sits below every kernel
         * table's 4x4 floor. A bilinear edge blend is the
         * prediction at this scale -- the direction/detail it drops
         * is sub-half-pixel, which the display-side 2x2 fold
         * averages out anyway. */
        int corner = AboveRow[AR_OFF - 1];
        int den = w + h - 2;
        if (den < 1) den = 1;
        for (int i = 0; i < h; i++) {
            for (int j = 0; j < w; j++) {
                int v = (AboveRow[AR_OFF + j] * (h - 1 - i) +
                         LeftCol[AR_OFF + i] * (w - 1 - j) +
                         corner + (den >> 1)) / den;
                pred_buf[i * w + j] = v;
            }
        }
    } else if (plane == 0 && ictx && ictx->use_filter_intra) {
        filter_intra_predict(ictx->filter_intra_mode, w, h);
    } else if (is_directional(mode)) {
        int filterType = 0;
        if (d->seq.enable_intra_edge_filter)
            filterType = get_filter_type(d, plane, ictx);
        directional_predict(d, plane, x, y, have_left, have_above, mode,
                            w, h, plane == 0 ? ictx->angle_delta_y
                                             : ictx->angle_delta_uv,
                            have_above_right, have_below_left, filterType);
    } else if (mode == AV1_SMOOTH_PRED || mode == AV1_SMOOTH_V_PRED ||
               mode == AV1_SMOOTH_H_PRED) {
#if defined(__x86_64__) || defined(_M_X64)
        if (w >= 8 && pred_have_avx2())
            smooth_predict_avx2(mode, log2w, log2h, w, h);
        else
#endif
        smooth_predict(mode, log2w, log2h, w, h);
#ifdef AV1_BLOCK_STATS
        if (plane == 0 && x == 0 && y == 32 && w == 4) {
            extern int av1_dump_tx_blocks;
            if (av1_dump_tx_blocks) {
                fprintf(stderr, "SMOOTHPRED w%d h%d mode%d\n", w, h, mode);
                fprintf(stderr, "  Above[-1..7]:");
                for (int i = -1; i < 8; i++)
                    fprintf(stderr, " %d", AboveRow[AR_OFF + i]);
                fprintf(stderr, "\n  Left[-1..7]:");
                for (int i = -1; i < 8; i++)
                    fprintf(stderr, " %d", LeftCol[AR_OFF + i]);
                fprintf(stderr, "\n  pred:");
                for (int i = 0; i < h; i++)
                    for (int j = 0; j < w; j++)
                        fprintf(stderr, " %d", pred_buf[i * w + j]);
                fprintf(stderr, "\n");
            }
        }
#endif
    } else if (mode == AV1_DC_PRED) {
#if defined(__x86_64__) || defined(_M_X64)
        /* w=4 joins the AVX2 fill. The 16-byte _mm_storeu
         * writes 8 int16 per row (4 real + 4 into the NEXT row's
         * slots, which the constant fill then writes with the same
         * vv anyway); the final row's 8-byte overhang lands inside
         * the 64*64 pred_buf with (64 - w) >= 60 int16 of slack and
         * is never read: pred_store_avx2 reads exactly [0, w*h). The
         * q_and_a census: DC is 69% of intra calls and w=4 is 39%
         * of all geometries -- this is the dominant scalar remnant. */
        if (w >= 4 && pred_have_avx2()) {
            dc_fill_avx2(dc_value(have_left, have_above, log2w, log2h, w, h),
                         w, h);
        } else
#endif
        dc_predict(have_left, have_above, log2w, log2h, w, h);
    } else { /* PAETH */
#if defined(__x86_64__) || defined(_M_X64)
        if (w >= 8 && pred_have_avx2())
            paeth_predict_avx2(w, h);
        else
#endif
        paeth_predict(w, h);
    }

#ifdef AV1_PRED_DUMP
    {   /* round-12: hash pred_buf AFTER the kernel (all intra TUs,
         * skip included -- the reconstruct-time log misses them). */
        static int qt3_on = -1;
        if (qt3_on < 0) qt3_on = getenv("AV1_QUIET_TULOG") ? 1 : 0;
        if (qt3_on && plane == 0 &&
            d->frame_counter == atoi(getenv("AV1_QUIET_TULOG"))) {
            extern void av1_qt_out_log(int x, int y, int w, int h,
                                       unsigned long long oh);
            unsigned long long oh = 1469598103934665603ULL;
            for (int i = 0; i < w * h; i++) {
                oh ^= (unsigned)(int16_t)pred_buf[i];
                oh *= 1099511628211ULL;
            }
            av1_qt_out_log(x, y, w, h, oh);
        }
    }
#endif
    /* write prediction to the frame */
#if defined(__x86_64__) || defined(_M_X64)
    if (pred_have_avx2() && !fit_sh) {
        pred_store_avx2(p, stride, w, h);
    } else
#endif
    if (fit_sh && d->dfd3_nostore) {
        /* DFD v3 interintra: the caller (compute_prediction) wants
         * the native pred ONLY (pred_buf, preloaded into the v3
         * scratch for the blend); no plane fold, no strips -- the
         * blend result takes the v3 tail. */
    } else if (fit_sh) {
        /* DFD fold-store: the 2x2 area-average of the native
         * prediction lands on the half plane. THE ROUNDING is
         * ROUND-HALF-TO-EVEN, not the old (+2)>>2 round-half-up:
         * the half-up fold carries a +0.125/op mean DC bias, and the
         * causal intra edge chain COMPOUNDS it -- every block's
         * edges come from the already-folded plane, so the bias each
         * block-row injects feeds every later block's prediction
         * (the measured keyframe U error climbed 0 -> +15
         * top-to-bottom; the GOP drifted +0.03/frame to a chroma
         * GAIN of 0.75 -- the field's "color bleeding with 4K on a
         * 1080p monitor"). Breaking the tie toward the even
         * quotient zeroes the per-op bias without giving up
         * determinism (simulated 200-generation drift: +5.97 ->
         * -0.13); the AVX2 twin and the residual fold-add
         * (av1_tile.c) mirror the adjustment exactly, so the fold
         * A/B gates' hash equality still holds and pred/residual
         * folds still compose.
         * DFD SPEED ROUND: the AVX2 twin (16 fold groups per
         * iteration) is bit-exact with the scalar loop below -- the
         * per-group value math is the same four int16 loads +
         * (+2)>>2 + half-to-even tie + clip_pix8;
         * BRAN_NO_AVX2FOLD=1 pins the scalar twin for the gates'
         * hash-compare. pred_buf holds prediction samples
         * (bounded well inside int16 pair-sum range), so the epi16
         * horizontal adds cannot wrap. */
#if defined(__x86_64__) || defined(_M_X64)
        if (pred_have_avx2() && (w >> 1) >= 16 && !getenv_no_avx2_fold()) {
            pred_fold_store_avx2(
                p, stride, w, h,
                (plane == 0 && d->ec_qres)
                    ? d->ec_qres + (size_t)y * d->ec_qres_stride + x
                    : NULL,
                d->ec_qres_stride);
        } else
#endif
        {
        int8_t *rqp = (plane == 0 && d->ec_qres)
            ? d->ec_qres + (size_t)y * d->ec_qres_stride + x : NULL;
        for (int i = 0; i < h; i += 2) {
            uint8_t *rp = p + (size_t)(i >> 1) * stride;
            int8_t *rq2 = rqp ? rqp + (size_t)(i >> 1) * d->ec_qres_stride
                              : NULL;
            const int16_t *r0 = &pred_buf[(size_t)i * w];
            const int16_t *r1 = r0 + w;
            for (int j = 0; j < w; j += 2) {
                int s = r0[j] + r0[j + 1] + r1[j] + r1[j + 1];
                int v = (s + 2) >> 2;
                if ((s & 3) == 2 && (v & 1)) v--;   /* half-to-even */
                rp[j >> 1] = (uint8_t)av1_clip_pix8(v);
                /* DFD v9: the CFL-exact residue (see ec_qres) -- the
                 * skip/eob-0 TUs' pred-only quads carry exact sums
                 * too; reconstruct's exact intra fold overwrites
                 * both the value and the residue when a residual
                 * exists. */
                if (rq2) rq2[j >> 1] = (int8_t)(s - 4 * v);
            }
        }
        }
        /* exact-edge cache: pred-only strips (skip / eob-0 TUs stop
         * here; reconstruct's nec_write_recon overwrites with
         * pred+res when the residual exists). The position is the
         * TU's native top-left (TU grids are even-aligned, so
         * (x<<1, y<<1) reproduces it exactly). */
        av1_pred_ec_strips(t, plane, x << fit_sh, y << fit_sh, w, h);
    } else {
    for (int i = 0; i < h; i++) {
        uint8_t *row = p + (size_t)i * stride;
        for (int j = 0; j < w; j++) {
            int v = pred_buf[i * w + j];
            row[j] = (uint8_t)av1_clip_pix8(v);
        }
    }
    }
#ifdef AV1_PRED_DUMP
    {
        static int ipf_on = -1, ipf_fc = -1, ipf_x0 = -1, ipf_y0 = -1,
                   ipf_x1 = -1, ipf_y1 = -1;
        if (ipf_on < 0) {
            const char *e = getenv("AV1_DBG_IPREDFULL");
            if (e && sscanf(e, "%d,%d,%d,%d,%d", &ipf_fc, &ipf_x0, &ipf_y0,
                            &ipf_x1, &ipf_y1) == 5)
                ipf_on = 1;
            else ipf_on = 0;
        }
        if (ipf_on && d->frame_counter == ipf_fc && x >= ipf_x0 && x < ipf_x1 &&
            y >= ipf_y0 && y < ipf_y1) {
            fprintf(stderr, "IPREDFULL f%d.%d pl%d (%d,%d) %dx%d mode=%d "
                    "hl%d ha%d har%d hbl%d ft%d ad%d\n",
                    d->frame_counter, d->obu_seq, plane, x, y, w, h, mode,
                    have_left, have_above, have_above_right, have_below_left,
                    get_filter_type ? 0 : 0,
                    plane == 0 ? ictx->angle_delta_y : ictx->angle_delta_uv);
            fprintf(stderr, "A[-1..%d]:", w + h - 1);
            for (int i = -1; i < w + h; i++)
                fprintf(stderr, " %d", AboveRow[AR_OFF + i]);
            fprintf(stderr, "\nL[-1..%d]:", w + h - 1);
            for (int i = -1; i < w + h; i++)
                fprintf(stderr, " %d", LeftCol[AR_OFF + i]);
            fprintf(stderr, "\npred:\n");
            for (int i = 0; i < h; i++) {
                for (int j = 0; j < w; j++)
                    fprintf(stderr, "%3d ", pred_buf[i * w + j]);
                fprintf(stderr, "\n");
            }
        }
    }
#endif
}

/* Chroma from luma (spec 7.11.5) */
void av1_predict_chroma_from_luma(av1_tile_t *t, int plane,
                                  int start_x, int start_y, int tx_sz,
                                  int alpha, int max_luma_w,
                                  int max_luma_h) {
    av1dec_t *d = t->d;
    int w = av1_tx_width[tx_sz], h = av1_tx_height[tx_sz];
    /* DFD v6 (chroma-native): the chroma block, its position and
     * the luma read extent stay at their NATIVE geometry -- but the
     * LUMA PLANE is the fit plane (half res). The co-site identity
     * saves the walk: the 2x2 NATIVE-luma box that spec 7.11.5
     * averages for chroma sample (i,j) IS the single fit-luma
     * sample at the same (i,j) (the fit luma plane is the 2x2
     * round-half-even average of the native luma; its grid is the
     * chroma grid). So the v6 chroma CfL reads ONE fit-luma sample
     * per chroma sample with v = y<<3 -- the same value the native
     * walk computes (t<<1 == (t/4)<<3 mod the fold's round-to-even,
     * <=1 level), with the SAME lumaAvg semantics. This is one of
     * the two luma-coupled deviation channels the v6 differential
     * quantifies (the other is the chroma CDEF direction). */
    int v6c = (d->fit_sh && d->dfd_v6 && !d->dfd_v3 && plane) ? 1 : 0;
    /* DFD: the chroma block, its position, and the luma read extent
     * all halve with the plane geometry; the chroma<->luma plane
     * relation (<<subX) is unchanged because BOTH planes halved. */
    if (!v6c && d->fit_sh) {
        start_x >>= 1;
        start_y >>= 1;
        max_luma_w >>= 1;
        max_luma_h >>= 1;
        w >>= 1;
        h >>= 1;
    }
    int subX = d->seq.subsampling_x, subY = d->seq.subsampling_y;
    int32_t L[32 * 32];
    int64_t lumaAvg = 0;

    if (v6c) {
        /* the co-site identity walk: one fit-luma sample per chroma
         * sample. MaxLumaW/H are the caller's NATIVE-luma bounds
         * (compute_prediction stores the plane-0 TU's extent); the
         * fit-luma plane is half that, so the edge clamps halve
         * here. DFD v9 (the fourteenth round) -- TWO repairs, both
         * found by the per-TU chroma logger (the round-14 set
         * comparison: the first divergent chroma TU at (904,88),
         * a CfL block with CLEAN edges and identical residual):
         * (1) THE CLAMP OFF-BY-ONE: the native walk clamps the box
         *     start to max_luma - 2 == the LAST VALID BOX; in fit
         *     units that is mlw - 1 (the box at fit col c spans
         *     native 2c..2c+1; the last box starts at 2*(mlw-1) ==
         *     max_luma - 2). The old `mlw - 2` read ONE CELL EARLY
         * on the last row AND column of every CfL TU that touches
         * its luma extent's edge -- an edge-correlated luma error
         * (alpha * 8 * the adjacent-box delta >> 6: tens of levels
         * at sharp edges, the Umax-94 patch class), a far bigger
         * seed than the fold rounding itself.
         * (2) THE EXACT BOX SUM: the native walk's L = t<<1 with
         *     t = the 2x2 box SUM of the recon; the fit sample is
         *     round-half-even(t/4), so t == 4*fit + delta and
         *     L == (fit<<3) + 2*delta EXACTLY. The ec_qres residue
         *     plane (written by the exact intra fold / the pred
         *     fold-store / the palette fold, zeroed per frame for
         *     the inter cells) supplies delta; with it the walk's
         *     L, lumaAvg and AC are bit-identical to the native
         *     lane's at every intra-luma cell. The old `fit<<3`
         *     reconstruction quantized every box sum to its
         *     quarter, seeding every CfL block by the fold
         *     rounding (a +-0.5-level term the causal chroma
         *     intra chain amplified into the measured flat
         *     ~3.5-4.2 keyframe floor). */
        int mlw = max_luma_w >> 1, mlh = max_luma_h >> 1;
        const int8_t *qr = d->ec_qres;
        int qrs = d->ec_qres_stride;
        for (int i = 0; i < h; i++) {
            int lumaY = start_y + i;
            if (lumaY > mlh - 1) lumaY = mlh - 1;
            const uint8_t *yr = d->cur[0] + (size_t)lumaY * d->y_stride;
            const int8_t *qrr = qr ? qr + (size_t)lumaY * qrs : NULL;
            for (int j = 0; j < w; j++) {
                int lumaX = start_x + j;
                if (lumaX > mlw - 1) lumaX = mlw - 1;
                int v = (yr[lumaX] << 3)
                      + (qrr ? 2 * qrr[lumaX] : 0);
                L[i * w + j] = v;
                lumaAvg += v;
            }
        }
    } else
    for (int i = 0; i < h; i++) {
        int lumaY = (start_y + i) << subY;
        int lim = max_luma_h - (1 << subY);
        if (lumaY > lim) lumaY = lim;
        for (int j = 0; j < w; j++) {
            int lumaX = (start_x + j) << subX;
            int limx = max_luma_w - (1 << subX);
            if (lumaX > limx) lumaX = limx;
            int t = 0;
            for (int dy = 0; dy <= subY; dy++)
                for (int dx = 0; dx <= subX; dx++)
                    t += d->cur[0][(size_t)(lumaY + dy) * d->y_stride +
                                   lumaX + dx];
            int v = t << (3 - subX - subY);
            L[i * w + j] = v;
            lumaAvg += v;
        }
    }
    lumaAvg = av1_round2((int)lumaAvg,
                         av1_tx_width_log2[tx_sz]
                             + av1_tx_height_log2[tx_sz]
                             - 2 * (v6c ? 0 : d->fit_sh));   /* DFD: the
      * sample count halved in BOTH axes (the v6 chroma walk keeps
      * the NATIVE count -- the shift is its native form, as the
      * native lane). The old full-res shift divided the sum by 4x
      * too much, collapsing lumaAvg (and with it every CFL block's
      * chroma AC reference) toward ~1/4 of its true value: the
      * systematic green-shifted chroma of the 4K-on-1080p field
      * report (chroma mean ~26 where native reads ~145). */
#ifdef AV1_PRED_DUMP
    {
        static int cfl_on = -1;
        if (cfl_on < 0) cfl_on = getenv("AV1_DBG_CFL") ? 1 : 0;
        if (cfl_on && d->frame_counter == atoi(getenv("AV1_DBG_CFL"))) {
            fprintf(stderr,
                    "CFL f%d p%d (%d,%d) %dx%d alpha=%d maxLW=%d maxLH=%d "
                    "L00=%d L01=%d L10=%d avg=%d\n",
                    d->frame_counter, plane, start_x, start_y, w, h, alpha,
                    max_luma_w, max_luma_h, L[0], L[1], L[w], (int)lumaAvg);
        }
    }
#endif

    uint8_t *cp = d->cur[plane] + (size_t)start_y * d->c_stride + start_x;
    for (int i = 0; i < h; i++) {
        for (int j = 0; j < w; j++) {
            int dc = cp[(size_t)i * d->c_stride + j];
            int scaledLuma = av1_round2_signed(
                alpha * (L[i * w + j] - (int)lumaAvg), 6);
            cp[(size_t)i * d->c_stride + j] =
                (uint8_t)av1_clip_pix8(dc + scaledLuma);
        }
    }
    if (av1_pfit(d, plane)) {
        /* exact-edge cache: the plane above already carries the
         * fold-commuted AC (fold(alpha*(L-avg)) == alpha*(fold(L)
         * - avg); fold(L) == the half-luma box the loop above read).
         * The CACHE strips need the NATIVE-dims AC, and it is
         * directly available: the native chroma sample (i,j) is
         * co-sited with the 2x2 NATIVE-luma box whose fold IS the
         * single half-luma sample at (scx+i, scy+j), and the scale
         * identity L_native == half_luma<<3 (mod the fold rounding,
         * +/-1 on L = <=0.5 chroma) holds with the SAME lumaAvg (the
         * fold of the mean == the mean; verified scale-equal).
         * Amend pred_buf in place (the fold-store already consumed
         * its DC part) and refresh the pred-only strips so skip /
         * eob-0 CfL TUs carry the full CfL pred. */
        int wn = w << 1, hn = h << 1;
        int sx = start_x << 1, sy = start_y << 1;   /* native chroma */
        const uint8_t *yp = d->cur[0];
        for (int i = 0; i < hn; i++) {
            const uint8_t *yrow =
                yp + (size_t)(sy + i) * d->y_stride + sx;
            int16_t *pbr = pred_buf + (size_t)i * wn;
            for (int j = 0; j < wn; j++)
                pbr[j] += av1_round2_signed(
                    alpha * (((int)yrow[j] << 3) - (int)lumaAvg), 6);
        }
        av1_pred_ec_strips(t, plane, sx, sy, wn, hn);
    }
}

#ifdef AV1_CANARY
int av1p_can_check(int *idx) {
    struct { uint32_t *p; int i; } c[] = {
        {&av1p_can0, 0}, {&av1p_can1, 1}, {&av1p_can2, 2}
    };
    for (unsigned i = 0; i < sizeof c / sizeof c[0]; i++) {
        if (*c[i].p != 0xC0FFEE11u) { *c[i].p = 0xC0FFEE11u; *idx = c[i].i; return 1; }
    }
    return 0;
}
#endif
