/* av1_internal.h -- internal shared definitions for the AV1 decoder.
 *
 * Clean-room implementation written from the AV1 Bitstream & Decoding
 * Process Specification v1.0.0 with Errata 1 (aomediacodec.github.io).
 * All tables below are transcriptions of normative spec DATA
 * (sections 5.x syntax, 6.x semantics, 7.x processes, 9.3 conversion
 * tables, 9.4 default CDF tables).  No third-party source code was
 * consulted; ffmpeg/dav1d are used only as black-box output oracles.*/
#ifndef AV1_INTERNAL_H
#define AV1_INTERNAL_H

#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

#include "av1dec.h"
#include "av1_ctx.h"
#include "bran_telem.h"   /* empty unless -DBRAN_TELEM */
#include "av1_lfpipe_type.h"   /* per-decoder loop-filter state */

/* ( libc diet): route every getenv() in the codec TUs
 * through the one-shot snapshot cache -- UCRT's getenv is a locked
 * linear scan of the environment block, and ship hot paths carry
 * 65+ debug-knob guards in per-block functions. av1_env.c does NOT
 * remap getenv (it must see the real one); player_win32.c calls
 * av1_env_reset() after its _putenv_s toggles so runtime knob
 * changes stay live. */
#include "av1_env.h"
#define getenv(name) av1_env(name)

/* ------------------------------------------------------------------ */
/* Spec constants (spec section 3, "Constants" table)                  */
/* ------------------------------------------------------------------ */
#define AV1_NUM_REF_FRAMES        8
#define AV1_REFS_PER_FRAME        7
#define AV1_TOTAL_REFS_PER_FRAME  8
#define AV1_MAX_SEGMENTS          8
#define AV1_SEG_LVL_MAX           8
#define AV1_SEG_LVL_ALT_Q         0
#define AV1_SEG_LVL_ALT_LF_Y_V    1
#define AV1_SEG_LVL_ALT_LF_Y_H    2
#define AV1_SEG_LVL_ALT_LF_U      3
#define AV1_SEG_LVL_ALT_LF_V      4
#define AV1_SEG_LVL_REF_FRAME     5
#define AV1_SEG_LVL_SKIP          6
#define AV1_SEG_LVL_GLOBALMV      7
#define AV1_MAX_LOOP_FILTER       63
#define AV1_FRAME_LF_COUNT        4
#define AV1_MI_SIZE               4
#define AV1_MI_SIZE_LOG2          2
#define AV1_BLOCK_SIZES           22
#define AV1_BLOCK_INVALID         255
#define AV1_TX_SIZES              5
#define AV1_TX_SIZES_ALL          19
#define AV1_TX_TYPES              16
#define AV1_INTRA_MODES           13
#define AV1_UV_INTRA_MODES        14
#define AV1_NUM_BASE_LEVELS       2
#define AV1_COEFF_BASE_RANGE      12
#define AV1_BR_CDF_SIZE           4
#define AV1_SIG_COEF_CONTEXTS     42
#define AV1_SIG_COEF_CONTEXTS_2D  26
#define AV1_SIG_COEF_CONTEXTS_EOB 4
#define AV1_SIG_REF_DIFF_OFFSET_NUM 5
#define AV1_MAX_ANGLE_DELTA       3
#define AV1_ANGLE_STEP            3
#define AV1_DELTA_Q_SMALL         3
#define AV1_DELTA_LF_SMALL        3
#define AV1_MAX_VARTX_DEPTH       2
#define AV1_PALETTE_COLORS        8
#define AV1_PALETTE_NUM_NEIGHBORS 3
#define AV1_MAX_TILE_WIDTH        4096
#define AV1_MAX_TILE_AREA         (4096 * 2304)
#define AV1_MAX_TILE_COLS         64
#define AV1_MAX_TILE_ROWS         64
#define AV1_PRIMARY_REF_NONE      7
#define AV1_EOB_COEF_CONTEXTS     9
#define AV1_LEVEL_CONTEXTS        21
#define AV1_TXB_SKIP_CONTEXTS     13
#define AV1_DC_SIGN_CONTEXTS      3
#define AV1_PLANE_TYPES           2
#define AV1_SUPERRES_NUM          8
#define AV1_SUPERRES_DENOM_MIN    8
#define AV1_SUPERRES_DENOM_BITS   3
#define AV1_MAX_WEDGE_TYPES       16
#define AV1_MV_CLASSES            11
#define AV1_CLASS0_SIZE           2
#define AV1_INTRA_FILTER_SCALE_BITS 4
#define AV1_INTRA_FILTER_MODES    5
/* CFL sign values (spec section 3 constants + 5.11.45 sign table):
 * derived from signU = (cfl_alpha_signs+1)/3, signV = (s+1)%3 and the
 * semantics table mapping signs->(ZERO,NEG,POS). */
#define AV1_CFL_SIGN_ZERO         0
#define AV1_CFL_SIGN_NEG          1
#define AV1_CFL_SIGN_POS          2
#define AV1_COMP_NEWMV_CTXS       5
#define AV1_NEW_MV_CONTEXTS       6
#define AV1_ZERO_MV_CONTEXTS      2
#define AV1_REF_MV_CONTEXTS       6
#define AV1_DRL_MODE_CONTEXTS     3
#define AV1_MV_CONTEXTS           2
#define AV1_MV_FR_SIZE            4
#define AV1_MV_UPS                0   /* MV_PRECISION constants */
#define AV1_MV_BORDER             (16 << 3)
#define AV1_INTERP_FILTERS        8
#define AV1_RESTORATION_TILESIZE_MAX 256
#define AV1_WIENER_COEFFS         3

/* ------------------------------------------------------------------ */
/* Enums                                                               */
/* ------------------------------------------------------------------ */
enum {
    AV1_KEY_FRAME = 0, AV1_INTER_FRAME, AV1_INTRA_ONLY_FRAME, AV1_SWITCH_FRAME
};
enum {
    AV1_INTRA_FRAME = 0, AV1_LAST_FRAME, AV1_LAST2_FRAME, AV1_LAST3_FRAME,
    AV1_GOLDEN_FRAME, AV1_BWDREF_FRAME, AV1_ALTREF2_FRAME, AV1_ALTREF_FRAME
};
#define AV1_NONE_FRAME (-1)

enum {   /* block sizes, spec 6.4.1 ordering (verified vs 9.3 tables) */
    AV1_BLOCK_4X4 = 0, AV1_BLOCK_4X8, AV1_BLOCK_8X4, AV1_BLOCK_8X8,
    AV1_BLOCK_8X16, AV1_BLOCK_16X8, AV1_BLOCK_16X16, AV1_BLOCK_16X32,
    AV1_BLOCK_32X16, AV1_BLOCK_32X32, AV1_BLOCK_32X64, AV1_BLOCK_64X32,
    AV1_BLOCK_64X64, AV1_BLOCK_64X128, AV1_BLOCK_128X64, AV1_BLOCK_128X128,
    AV1_BLOCK_4X16, AV1_BLOCK_16X4, AV1_BLOCK_8X32, AV1_BLOCK_32X8,
    AV1_BLOCK_16X64, AV1_BLOCK_64X16
};

enum {   /* transform sizes, TX_SIZES_ALL */
    AV1_TX_4X4 = 0, AV1_TX_8X8, AV1_TX_16X16, AV1_TX_32X32, AV1_TX_64X64,
    AV1_TX_4X8, AV1_TX_8X4, AV1_TX_8X16, AV1_TX_16X8, AV1_TX_16X32,
    AV1_TX_32X16, AV1_TX_32X64, AV1_TX_64X32, AV1_TX_4X16, AV1_TX_16X4,
    AV1_TX_8X32, AV1_TX_32X8, AV1_TX_16X64, AV1_TX_64X16
};

enum {   /* transform types, TX_TYPES */
    AV1_DCT_DCT = 0, AV1_ADST_DCT, AV1_DCT_ADST, AV1_ADST_ADST,
    AV1_FLIPADST_DCT, AV1_DCT_FLIPADST, AV1_FLIPADST_FLIPADST,
    AV1_ADST_FLIPADST, AV1_FLIPADST_ADST, AV1_IDTX, AV1_V_DCT, AV1_H_DCT,
    AV1_V_ADST, AV1_H_ADST, AV1_V_FLIPADST, AV1_H_FLIPADST
};

enum {   /* partitions */
    AV1_PARTITION_NONE = 0, AV1_PARTITION_HORZ, AV1_PARTITION_VERT,
    AV1_PARTITION_SPLIT, AV1_PARTITION_HORZ_A, AV1_PARTITION_HORZ_B,
    AV1_PARTITION_VERT_A, AV1_PARTITION_VERT_B, AV1_PARTITION_HORZ_4,
    AV1_PARTITION_VERT_4
};

enum {   /* intra modes (Y and UV) */
    AV1_DC_PRED = 0, AV1_V_PRED, AV1_H_PRED, AV1_D45_PRED, AV1_D135_PRED,
    AV1_D113_PRED, AV1_D157_PRED, AV1_D203_PRED, AV1_D67_PRED,
    AV1_SMOOTH_PRED, AV1_SMOOTH_V_PRED, AV1_SMOOTH_H_PRED, AV1_PAETH_PRED,
    AV1_UV_CFL_PRED
};

enum {   /* tx mode */
    AV1_ONLY_4X4 = 0, AV1_TX_MODE_LARGEST, AV1_TX_MODE_SELECT = 3
};

enum {   /* tx sets (spec section 3 constants table). Values are
          * FAMILY-RELATIVE, exactly as the spec defines them:
          * DCTONLY=0 (both families); intra sets = 1,2; inter sets = 1,2,3.
          * This is what indexes Tx_Type_In_Set_Intra[3][16] and
          * Tx_Type_In_Set_Inter[4][16] (spec 6.10.31). */
    AV1_TX_SET_DCTONLY = 0,
    AV1_TX_SET_INTRA_1 = 1, AV1_TX_SET_INTRA_2 = 2,
    AV1_TX_SET_INTER_1 = 1, AV1_TX_SET_INTER_2 = 2, AV1_TX_SET_INTER_3 = 3
};

enum {   /* interpolation filters */
    AV1_EIGHTTAP = 0, AV1_EIGHTTAP_SMOOTH, AV1_EIGHTTAP_SHARP,
    AV1_BILINEAR, AV1_SWITCHABLE_FILTERS = 4, AV1_MULTITAP = 8
};

enum {   /* OBU types */
    AV1_OBU_RESERVED = 0, AV1_OBU_SEQUENCE_HEADER, AV1_OBU_TEMPORAL_DELIMITER,
    AV1_OBU_FRAME_HEADER, AV1_OBU_TILE_GROUP, AV1_OBU_METADATA,
    AV1_OBU_FRAME, AV1_OBU_REDUNDANT_FRAME_HEADER = 25, AV1_OBU_PADDING = 15
};

/* Spec 5.11.31 semantics table: 1=HNZVZ (col only), 2=HZVNZ (row only) */
enum { AV1_MV_JOINT_HZVZ = 0, AV1_MV_JOINT_HNZVZ, AV1_MV_JOINT_HZVNZ, AV1_MV_JOINT_HNZVNZ };
enum { AV1_TX_CLASS_2D = 0, AV1_TX_CLASS_HORIZ, AV1_TX_CLASS_VERT };
/* Spec constants (section 4): TX_CLASS_2D = 0, TX_CLASS_HORIZ = 1,
 * TX_CLASS_VERT = 2. The sig-ref / mag-ref / br-ctx tables are indexed by
 * these values, so the declaration order is normative. */

/* ------------------------------------------------------------------ */
/* Conversion tables (spec section 9.3, transcribed)                   */
/* ------------------------------------------------------------------ */
extern const int av1_mi_width_log2[AV1_BLOCK_SIZES];
extern const int av1_mi_height_log2[AV1_BLOCK_SIZES];
extern const int av1_num_4x4_wide[AV1_BLOCK_SIZES];
extern const int av1_num_4x4_high[AV1_BLOCK_SIZES];
extern const int av1_size_group[AV1_BLOCK_SIZES];
extern const int av1_max_tx_size_rect[AV1_BLOCK_SIZES];
extern const uint8_t av1_partition_subsize[10][AV1_BLOCK_SIZES];
extern const uint8_t av1_subsampled_size[AV1_BLOCK_SIZES][2][2];
extern const uint8_t av1_split_tx_size[AV1_TX_SIZES_ALL];
extern const int av1_tx_width[AV1_TX_SIZES_ALL];
extern const int av1_tx_height[AV1_TX_SIZES_ALL];
extern const int av1_tx_width_log2[AV1_TX_SIZES_ALL];
extern const int av1_tx_height_log2[AV1_TX_SIZES_ALL];
extern const uint8_t av1_tx_size_sqr[AV1_TX_SIZES_ALL];
extern const uint8_t av1_tx_size_sqr_up[AV1_TX_SIZES_ALL];
extern const uint8_t av1_adjusted_tx_size[AV1_TX_SIZES_ALL];
extern const int av1_max_tx_depth[AV1_BLOCK_SIZES];
extern const uint8_t av1_mode_to_txfm[AV1_UV_INTRA_MODES];
extern const uint8_t av1_tx_type_in_set_intra[3][AV1_TX_TYPES];
extern const uint8_t av1_tx_type_in_set_inter[4][AV1_TX_TYPES];
extern const uint8_t av1_tx_type_intra_inv_set1[7];
extern const uint8_t av1_tx_type_intra_inv_set2[5];
extern const uint8_t av1_tx_type_inter_inv_set1[16];
extern const uint8_t av1_tx_type_inter_inv_set2[12];
extern const uint8_t av1_tx_type_inter_inv_set3[2];
extern const int av1_mode_to_angle[AV1_INTRA_MODES];
extern const int16_t av1_dr_intra_derivative[90];
extern const int8_t av1_sig_ref_diff_offset[3][AV1_SIG_REF_DIFF_OFFSET_NUM][2];
extern const int8_t av1_mag_ref_offset[3][3][2];
extern const int av1_filter_intra_mode_to_intra_dir[AV1_INTRA_FILTER_MODES];
extern const int16_t av1_intra_filter_taps[AV1_INTRA_FILTER_MODES][8][7];
extern const int av1_intra_edge_kernel[3][5];
extern const int av1_sm_weights_4[4];
extern const int av1_sm_weights_8[8];
extern const int av1_sm_weights_16[16];
extern const int av1_sm_weights_32[32];
extern const int av1_sm_weights_64[64];
extern const int av1_ii_weights_1d[128];
extern const int av1_palette_color_context[9];
extern const int av1_palette_color_hash_mult[AV1_PALETTE_NUM_NEIGHBORS];
extern const int av1_seg_feature_bits[AV1_SEG_LVL_MAX];
extern const int av1_seg_feature_signed[AV1_SEG_LVL_MAX];
extern const int av1_seg_feature_max[AV1_SEG_LVL_MAX];
extern const int av1_intra_mode_context[AV1_INTRA_MODES];
extern const uint8_t av1_transform_row_shift[AV1_TX_SIZES_ALL];
extern const uint8_t av1_wedge_bits[AV1_BLOCK_SIZES];

/* Dequant accessors (spec 7.12.2; tables in av1_dequant_spec.h) */
int av1_dc_q(int b, int bitdepth);
int av1_ac_q(int b, int bitdepth);

/* ------------------------------------------------------------------ */
/* Types                                                               */
/* ------------------------------------------------------------------ */
typedef struct { int16_t row, col; } av1_mv_t;   /* 1/8-pel motion vector */

/* Loop restoration unit (spec 7.17). Indexed per plane by
 * [unitRow * lr_unit_cols[plane] + unitCol].
 * type: 0 = RESTORE_NONE, 3 = RESTORE_WIENER, 4 = RESTORE_SGRPROJ
 * (internal enum; spec values NONE=0/WIENER=1/SGRPROJ=2/SWITCHABLE=3). */
typedef struct {
    uint8_t type;
    int8_t  wiener[2][3];   /* LrWiener[plane][uRow][uCol][pass][j] */
    uint8_t sgr_set;        /* LrSgrSet  */
    int16_t xqd[2];         /* LrSgrXqd[plane][uRow][uCol][i] */
} av1_lr_unit_t;

typedef struct {
    int profile;
    int still_picture;
    int reduced_still_picture_header;
    int frame_width_bits, frame_height_bits;
    int max_frame_width, max_frame_height;
    int use_128x128_superblock;
    int enable_filter_intra;
    int enable_intra_edge_filter;
    int enable_interintra_compound;
    int enable_masked_compound;
    int enable_warped_motion;
    int enable_dual_filter;
    int enable_order_hint;
    int enable_jnt_comp;
    int enable_ref_frame_mvs;
    int seq_choose_screen_content_tools;  /* 1 => SELECT_SCREEN_CONTENT_TOOLS */
    int enable_screen_content_tools;      /* resolved value */
    int seq_choose_integer_mv;            /* 1 => SELECT_INTEGER_MV */
    int seq_force_integer_mv;             /* resolved value: 0/1, or -1=select */
    int order_hint_bits;
    int enable_superres;
    int enable_cdef;
    int enable_restoration;
    int bit_depth;
    int monochrome;
    int color_primaries, transfer_characteristics, matrix_coefficients;
    int color_range;
    int subsampling_x, subsampling_y;
    int chroma_sample_position;
    int separate_uv_delta_q;
    int film_grain_params_present;
    int decoder_model_info_present;
    int buffer_delay_length;
    int operating_points_cnt;
    int operating_point_idc[32];
    int decoder_model_present[32];
    int equal_picture_interval;
} av1_seq_t;

typedef struct {
    /* film grain params (spec 5.9.30); parsed per frame, saved per slot */
    int apply_grain;
    int grain_seed;                /* 16-bit */
    int num_y_points;
    int point_y_value[16], point_y_scaling[16];
    int chroma_scaling_from_luma;
    int num_cb_points, num_cr_points;
    int point_cb_value[16], point_cb_scaling[16];
    int point_cr_value[16], point_cr_scaling[16];
    int grain_scaling_minus_8;
    int ar_coeff_lag;              /* 0..3 */
    int ar_coeffs_y[24];           /* plus_128 (0..255 raw) */
    int ar_coeffs_cb[25], ar_coeffs_cr[25];
    int ar_coeff_shift_minus_6;
    int grain_scale_shift;
    int cb_mult, cb_luma_mult, cb_offset;
    int cr_mult, cr_luma_mult, cr_offset;
    int overlap_flag, clip_to_restricted_range;
} av1_grain_t;

typedef struct {
    int frame_type;
    int show_frame, showable_frame;
    int FrameIsIntra;
    int error_resilient_mode;
    int disable_cdf_update;
    int allow_screen_content_tools;
    int force_integer_mv;
    int frame_size_override_flag;
    int order_hint;               /* OrderHint */
    int primary_ref_frame;
    int refresh_frame_flags;
    int frame_width, frame_height;   /* FrameWidth/Height (after superres) */
    int upscaled_width;              /* UpscaledWidth */
    int render_width, render_height;
    int use_superres, superres_denom;
    int allow_intrabc;
    /* inter refs */
    int frame_refs_short_signaling;
    int ref_frame_idx[AV1_REFS_PER_FRAME];
    int allow_high_precision_mv;
    int interpolation_filter;      /* 0..3 or SWITCHABLE(4) */
    int is_motion_mode_switchable;
    int use_ref_frame_mvs;
    int disable_frame_end_update_cdf;
    /* quantization */
    int base_q_idx;
    int delta_q_y_dc, delta_q_u_dc, delta_q_u_ac, delta_q_v_dc, delta_q_v_ac;
    int using_qmatrix, qm_y, qm_u, qm_v;
    /* segmentation */
    int segmentation_enabled, segmentation_update_map;
    int segmentation_temporal_update, segmentation_update_data;
    int feature_enabled[AV1_MAX_SEGMENTS][AV1_SEG_LVL_MAX];
    int feature_data[AV1_MAX_SEGMENTS][AV1_SEG_LVL_MAX];
    int seg_id_pre_skip, last_active_seg_id;
    /* delta q / lf */
    int delta_q_present, delta_q_res;
    int delta_lf_present, delta_lf_res, delta_lf_multi;
    int coded_lossless, all_lossless;
    /* loop filter */
    int loop_filter_level[4];
    int loop_filter_sharpness;
    int loop_filter_delta_enabled;
    int loop_filter_ref_deltas[AV1_TOTAL_REFS_PER_FRAME];
    int loop_filter_mode_deltas[2];
    /* cdef */
    int cdef_damping;
    int cdef_bits;
    int cdef_y_pri[8], cdef_y_sec[8], cdef_uv_pri[8], cdef_uv_sec[8];
    /* per-idx 'all four strengths zero' verdict, built once
     * at cdef_params time (frame-constant; same plane mask as the
     * walk test). 1 = the filters are the identity for this idx. */
    uint8_t cdef_zero[8];
    /* loop restoration */
    int lr_type[3];
    int uses_lr, uses_chroma_lr;
    int lr_unit_shift, lr_uv_shift;
    int lr_size[3];
    /* tx */
    int tx_mode;
    int reduced_tx_set;
    int reference_select;
    int skip_mode_present;
    int skip_mode_frame[2];
    int allow_warped_motion;
    /* global motion */
    int gm_type[AV1_TOTAL_REFS_PER_FRAME];
    int gm_params[AV1_TOTAL_REFS_PER_FRAME][6];
    /* set at every gm_type write site (frame header parse,
     * past-independence reset, show_existing restore): 1 when every
     * inter ref slot is IDENTITY -- setup_global_mv provably returns
     * (0,0) then, so find_mv_stack stores zeros without the calls. */
    int no_global_motion;
    /* tiles */
    int tile_cols_log2, tile_rows_log2;
    int tile_cols, tile_rows;
    int mi_col_starts[AV1_MAX_TILE_COLS + 1];
    int mi_row_starts[AV1_MAX_TILE_ROWS + 1];
    int context_update_tile_id;
    int tile_size_bytes;
    /* derived */
    int mi_cols, mi_rows;
    /* decoder bookkeeping */
    int show_existing_slot;
    int need_cdf_init;
    av1_grain_t grain;             /* this frame's film grain params */
} av1_frame_t;

/* MSAC symbol decoder state (spec 8.2.2). */
typedef struct {
    const uint8_t *data;
    int size;
    int bitpos;
    uint64_t bitbuf;        /* pending bits, MSB-first (top = next) */
    int bitcnt;             /* number of valid bits in bitbuf */
    uint32_t sym_val;
    uint32_t sym_range;
    int sym_max_bits;
    int allow_update;
    int error;
    uint64_t symbols;      /* decode budget counter */
} av1_msac_t;

int av1i_grid_poison_on(void);   /* AV1_GRID_POISON proof mode ( 
                                 * export for the tile-side wavefront) */

/* Per-frame MI-grid derived state (indices: [row * mi_stride + col]). */
typedef struct {
    int mi_cols, mi_rows, mi_stride;
    uint8_t *ymodes, *uvmodes;          /* [mi] */
    int8_t  *refframes;                 /* [mi*2] */
    uint8_t *isinters, *skips, *skipmodes;
    uint8_t *txsizes, *intxtxsizes, *misizes, *segmentids;
    uint16_t *lfdec;    /* [i] = MiSize(5) | skip(1) |
                         * RefFrame[0](3) -- ONE cache stream for the
                         * deblock decision paths (was misizes+skips+
                         * refframes) */
    uint8_t *txfm_types;               /* per 4x4: luma transform type */
    uint8_t *lftxsizes[3];              /* LoopfilterTxSizes[plane][mi] */
    int8_t  *cdef_idx;                  /* per 64x64 (mi units) */
    int8_t  *deltalf[4];                /* DeltaLFs[..][mi] */
    int16_t *mvs;                       /* [mi*2] both lists */
    uint8_t *interp_filters;            /* [mi*2] */
    uint8_t *comp_group_idxs, *compound_idxs;
    /* coeff contexts */
    /* palette */
    uint8_t *palette_sizes[2];          /* [mi] */
    uint8_t *palette_colors[2];        /* [mi*8] */
    /* cdef strength map per 64x64 in mi units */
    int cdef_stride;
    /* mitail gating: the flags live on the GRID, not the
 * decoder -- the foundry grid pool banks the whole
     * av1_mi_grid_t by value and rebinding hands the arrays to a
     * DIFFERENT instance, so anything instance-local lies about the
     * memory (the foundry-path hash divergence caught exactly this).
     * BIT per array: 1<<0 skipmodes, 1<<1 segmentids, 1<<2
     * palette_sizes[0], 1<<3 palette_sizes[1], 1<<(4+i) deltalf[i].
     * clean bit set = every interior cell of that array holds 0, so
     * a tail fill of value 0 is a no-op and is skipped. dirt
     * accumulates (atomic fetch-or: the forced recon-task split
     * replays the tail on worker threads) the current frame's
     * nonzero writes; the per-frame grid-reset folds it:
     * clean = ~dirt & want (poison-proof mode forces clean=0 so the
 * untouched-cell proof keeps seeing every fill). Fresh
     * allocations start dirty (calloc or not): the first frame
     * fills every cell, then the flags describe reality. */
    uint8_t mitail_clean, mitail_dirt;
} av1_mi_grid_t;

/* ------------------------------------------------------------------ */
/* Plane-triple pool (zero-copy reference handoff)                      */
/*                                                                     */
/* A "triple" is one full frame allocation (Y + U + V planes + the      */
/* SB-aligned geometry it was allocated at). Reference slots no longer */
/* receive a memcpy of the current frame at wrapup: the slot simply    */
/* takes a shared reference to cur's triple (refcounted), and the      */
/* next frame decodes into a different exclusive triple from the pool. */
/* Keyframes refresh all 8 slots -> 8 shares of ONE triple instead of  */
/* 8 x 4 MB copies. Semantics are bit-identical: the slot's pixels     */
/* are the same bytes either way, and every writer is exclusive by     */
/* construction (cur is detached to an exclusive triple before any     */
/* decode; slots are read-only). BRAN_NO_BUFPOOL=1 selects the legacy  */
/* memcpy path (twin gate).                                            */
/* ------------------------------------------------------------------ */
typedef struct av1_buf3_t {
    uint8_t *p[3];
    int y_stride, c_stride, buf_h;   /* allocation geometry */
    int rc;                          /* owners: 1 per ref slot / cur / cdef */
#ifdef BRAN_BUF3_AUDIT
    /* debug-only refcount ledger: state machine + op ring with return
     * addresses; violations abort with a dump (see av1dec.c). Production
     * builds compile identically without this block. */
    int aud_state;                   /* 0=dead 1=live 2=pooled */
    unsigned aud_serial;
    int aud_n;
    struct { char op; void *ra; int rc_after; } aud_log[256];
#endif
} av1_buf3_t;
#define AV1_BUFPOOL_MAX 24  /* 28 -> 24. With cur acquired at bind
                           * time (not chain time) the steady pool need
                           * is ~2-8 active decode curs + up to 8 ref
                           * triples + coordinator + CDEF scratch; 24
 * covers the banking depth (vq lead 19)
 * with slack so the pool never churns. 
                           * history: 24->28 fixed the 2.4M-page-fault
                           * churn era of per-triple malloc/free -- the
                           * cap only sizes the IDLE list, live triples
                           * bypass it, so 24 stays safe for any lead. */

/* ---- frame-foundry types (see av1_foundry.c) ---- */
/* One tile of a parsed tile group: geometry + payload window. */
typedef struct {
    int tile_num, tile_row, tile_col;
    const uint8_t *tdata;
    int tile_size;
} av1_tp_desc_t;

/* Per-frame recon task board (defined in av1_tile.c; per-decoder so
 * multiple frame instances can be in flight under the foundry). */
typedef struct rt_board_s rt_board_t;

/* ---- frame foundry (av1_foundry.c + stage hooks in av1dec.c) ---- */
/* One node = one frame unit (OBU_FRAME / FRAME_HEADER+TILE_GROUP /
 * show_existing) in decode order. The foundry runs the entropy chain
 * (header -> phase 1 -> metadata commit) serially in decode order
 * while recon bands + loop filters of earlier nodes drain on every
 * remaining lane. */
#ifndef FF_MAX_NODES
/* 32 -> 64. Re-measured on the campaign file
 * (4K60, 32 tiles, native bench, byte-identical output at every depth):
 * throughput NEUTRAL (69.3-69.6 ms/frame at 32/64/128 on the 2-core
 * box) while submit-stall episodes drop 20% (186 -> 149 per 240
 * samples) -- 's 19%-slower-at-64 objection was grid-working-set
 * in the PRE-pool era ( introduced the grid pool that un-sizes
 * ring depth from grid memory; buf3 + pooled grids make deep rings
 * cheap: +24MB RSS at 64 on the 4K campaign, +71MB at 128). Freeze
 * exposure: 64 nodes ~= 1.06s of decode-ahead at 60fps vs 0.53s.
 * The deeper runway only engages when the caller leads past the VQ
 * cushion (the player's 4K floor), absorbing mid-length bursts
 * the VQ alone cannot. Power-of-two only (slot index masks).
 * BRAN_FFNODES=N still pins a smaller cap for low-RAM boxes. */
#define FF_MAX_NODES 64   /* 48 -> 32. The depth bought banking
 * headroom, but the on-box log priced it:
                           * every slot holds a full instance and the
                           * mi-grid alone is ~7.9MB at 1080p (155k mi
                           * cells x ~51B across 24 arrays), so the 48
                           * ring pinned ~300-380MB of grids -- most of
                           * it on BANKED (READY-but-uncollected) nodes
 * whose grids have no readers left. moves
                           * finished nodes' grids into a small pool
                           * (see av1ff_grid_pool_* in av1dec.c), so the
                           * ring no longer sizes grid memory: live
                           * grids track the decode pipeline depth
                           * (~lanes + a few), not the banking depth.
                           * 32 stays a power of two (slot index masks)
                           * and keeps in-flight headroom for 2.5-node
                           * twin measured the 32-ring 19% FASTER than
                           * 64 (93.7s vs 115.6s) and level with 48;
                           * smaller working set, better locality.
 * history: 64->48 (-~250MB ws). 
                           * history: the 32-ring ran FULL on 186% of
                           * submits at lead 62 (occ[30]=931,
 * occ[31]=1604) -- 's lead is 19, half
 * that era's arithmetic. history: (a) a
                           * packet may stack up to 16 frame units (the
                           * scan cap); (b) submit returns AV1SUBMIT_FULL
                           * instead of blocking (the collector is the
                           * caller). */
#endif /* FF_MAX_NODES */
#define FF_EVQ_MAX 512
#define FF_MAX_TILES 64

enum {
    FFN_IDLE = 0,   /* pooled */
    FFN_WAIT,       /* submitted, chain step pending */
    FFN_EST,        /* chain done, motion-field estimation
                     * pending on a lane (default fused path only) */
    FFN_P1,         /* chain step done; phase-1 tasks claimable */
    FFN_GATED,      /* phase 1 + commit done; waiting ref pixels */
    FFN_RECON,      /* bindings filled; bands claimable */
    FFN_LF,         /* bands done; loop filter claimed */
    FFN_FILTERED,   /* filters done; pixel commit pending (chained) */
    FFN_READY,      /* pixel-committed; output event pushed */
    FFN_ERR,
};

#define FFV_FRAME 1      /* RGB output event (shown frame) */
#define FFV_SEF 2        /* RGB output event (show_existing) */
#define FFV_CLOSE 3      /* sample-close marker (no RGB) */

struct ff_node_s;
typedef struct ff_node_s ff_node_t;

typedef struct {
    int kind;              /* FFV_* */
    ff_node_t *node;
    int node_seq;          /* the node's seq at push time.
                            * A popped event may be arbitrarily old
                            * (collector stall / ring backpressure):
                            * if the node slot was recycled and rebuilt
                            * meanwhile, ev.node points at a FOREIGN
                            * node -- every deref below must first pass
                            * ff_ev_node_live() (seq match + not IDLE).
 * The ERR early-recycle made this
                            * reachable on 4K/deep-runway geometry
                            * (APG-class: ~15% of sessions crashed in
                            * copy_yuv420_planes, rarer runs emitted
                            * garbage planes = the divergent-output
                            * class). */
    int sample_idx;
    int last_of_sample;
    double ready_ts;
    /* FFV_SEF snapshot (taken on the chain, in decode order) */
    const uint8_t *y, *u, *v;
    int ys, cs, w, h;
    av1_grain_t grain;
    int apply_grain;
    av1_buf3_t *hold;      /* plane-triple refcount held until emit */
} ff_event_t;

struct ff_node_s {
    int state;             /* FFN_* (atomic accesses) */
    int seq;               /* decode-order sequence number */
    int sample_idx;
    av1dec_t *inst;        /* frame instance (1:1 with node slot) */
    /* packet window (shared copy, refcounted) */
    uint8_t *pkt;
    size_t pkt_sz;                  /* block size (pool recycle) */
    int *pkt_rc;
    const uint8_t *hdr; int hdr_size;   /* frame-header payload */
    const uint8_t *tg;  int tg_size;    /* tile-group payload */
    int split;                           /* 0 inline tg, 1 separate */
    int is_sef, sef_slot, sef_is_key;
    /* per-frame decode state */
    av1_tp_desc_t descs[FF_MAX_TILES];
    /* fused decode class: 0 = task-split (BRAN_RECONTASKS=1
     * twin), 1 = fused-whole-frame (intrabc: tiles NOT independent,
 * one task, post-bind), 2 = fused-split ( DEFAULT: one inline
 * entropy+recon decode task PER TILE, post-bind -- the kernel
     * at half the split's lane cost, measured 12.6 vs 23.2 ms/unit). */
    int nt, tg_start, fused, p1_tasks;
    int p1_ticket, p1_left, first_err;
    int need_est, est_claim;   /* deferred est flag + CAS */
    /* progressive motion-field estimation.
     * est_rows = the grid's 8x8 row count while a banded est is
     * pending for this node (0 = none); est_row = the frontier
     * (rows < est_row are final; atomic release/acquire -- the
     * tile claim gate); est_run = a lane is running bands (CAS);
     * est_abort = the node is leaving without its tiles: the
     * runner stops between bands. p1_taken = claimed-tile
     * bitmap (first clear bit = the old ticket order). */
    int est_rows, est_row, est_run, est_abort;
    unsigned long long p1_taken;
    /* progressive motion-field estimation.
     * est_rows = the grid's 8x8 row count while a banded est is
     * pending for this node (0 = none); est_row = the frontier
     * (rows < est_row are final; atomic release/acquire -- the
     * tile claim gate); est_run = a lane is running bands (CAS);
     * est_abort = the node is leaving without its tiles: the
     * runner stops between bands. p1_taken = claimed-tile
     * bitmap (first clear bit = the old ticket order). */
    /* progressive motion-field estimation.
     * est_rows = the grid's 8x8 row count while a banded est is
     * pending for this node (0 = none); est_row = the frontier
     * (rows < est_row are final; atomic release/acquire -- the
     * tile claim gate); est_run = a lane is running bands (CAS);
     * est_abort = the node is leaving without its tiles: the
     * runner stops between bands. p1_taken = claimed-tile
     * bitmap (first clear bit = the old ticket order). */
    /* progressive motion-field estimation.
     * est_rows = the grid's 8x8 row count while a banded est is
     * pending for this node (0 = none); est_row = the frontier
     * (rows < est_row are final; atomic release/acquire -- the
     * tile claim gate); est_run = a lane is running bands (CAS);
     * est_abort = the node is leaving without its tiles: the
     * runner stops between bands. p1_taken = claimed-tile
     * bitmap (first clear bit = the old ticket order). */
    int show, refresh;
    int refs[7];           /* ref_frame_idx[] slot numbers */
    /* recon gates + plane bindings. Writers are identified by SEQ
     * (never raw node pointers: node slots recycle, and a stale
     * pointer could alias a future node's state). Gate satisfaction
     * resolves seq -> node at check time; a seq that no longer
     * matches its slot means the writer finished and recycled. */
    int gate_seq[9];       /* distinct writer seqs to wait for */
    int ngates;
    int bind_src_seq[AV1_NUM_REF_FRAMES];   /* writer seq per slot
                                             * recorded at the chain
                                             * step (pre-commit) */
    /* filters + pixel commit */
    int lf_claim;                 /* filter-stage ownership */
    int decode_claim;             /* fused-decode ownership */
    int decode_done;              /* fused decode + commit done */
    long gated_ms;                /* when the fused GATED wait
                                     * began (the strand escape) */
    int ev_pushed, is_last;
#ifdef BRAN_TELEM
    double bt_t_gated;              /* timestamp when GATED was
                                     * published (gate-wait anchor) */
#endif
    int no_decode, skip_p1, no_commit;   /* chain-step outcomes */
    int seq_fallback;             /* tile-group parse failed: 's
                                   * own decode_one_frame runs on the
                                   * COORDINATOR once earlier pixels
                                   * committed (bit-exact by
                                   * construction for error paths) */
    int co_decoded;               /* the coordinator decoded this
                                   * frame (emit from co->cur) */
    int co_pending;               /* coordinator decode waiting for
 * the CALLING thread ( 's
                                   * sequential-path thread identity) */
    const uint8_t *ftg; int ftg_sz;      /* final tile-group window */
    ff_node_t *bind_src[AV1_NUM_REF_FRAMES];  /* pre-commit writers */
    /* collection */
    int needs_collect, collected;
    int grid_live;                 /* inst owns a mi-grid right
                                    * now (set at the chain step's
                                    * av1ff_alloc_meta, cleared when
                                    * the grid returns to the pool at
                                    * the FFN_READY transition or at
                                    * recycle -- see ff_grid_release) */
    /* timing + geometry-flux handoff */
    double t_submit, t_ready;
    int flush_w, flush_h;
    ff_event_t ev;         /* SEF snapshot (filled on the chain) */
};

/* one decodable unit of a submitted packet (av1dec.c scanner) */
typedef struct {
    int split;             /* 0: tile group inline after the header;
                            * 1: separate TILE_GROUP OBU payload */
    const uint8_t *hdr; int hdr_size;
    const uint8_t *tg;  int tg_size;
} ff_unit_t;

/* av1_foundry.c */
int  av1ff_enabled(void);
void av1ff_set_owner(av1dec_t *d, int on);
/* dbg-only foundry poison registry: av1dec_destroy
 * notes the freed decoder (struct pre-filled with 0xE1); the check
 * sites trap only when the object at a registered address ALSO fails
 * the live-canary test (heap-reused fresh objects pass). Undefined
 * (not just stubbed) in ship builds so any accidental use fails the
 * link. */
#ifdef Z_DEBUG
void av1ff_poison_note(void *p);
int  av1ff_poison_hit(const av1dec_t *d);
void av1ff_dbg_trap(const char *site, const void *p);
#endif
int  av1ff_submit(av1dec_t *d, const uint8_t *pkt, size_t size,
                  int sample_tag);
int  av1ff_collect(av1dec_t *d, uint8_t *rgb_out, int *rgb_valid,
                   int *closed, int *sample_idx, int *nf,
                   double *wall_ms);
/* YUV-sink collect (compact video queue; planes + per-frame w/h,
 * grain applied at collect, RGB conversion deferred to present) */
int  av1ff_collect_yuv(av1dec_t *d, uint8_t *dy, uint8_t *du,
                       uint8_t *dv, int dst_ys, int dst_cs,
                       int maxw, int maxh, int *wrote, int *closed,
                       int *sample_idx, int *nf, double *wall_ms,
                       int *out_w, int *out_h);
void av1ff_emit_frame_yuv(ff_node_t *n, av1dec_t *co,
                          uint8_t *dy, uint8_t *du, uint8_t *dv,
                          int dys, int dcs, int maxw, int maxh,
                          int *ow, int *oh);
void av1ff_emit_sef_yuv(const ff_event_t *ev, av1dec_t *co,
                        uint8_t *dy, uint8_t *du, uint8_t *dv,
                        int dys, int dcs, int maxw, int maxh,
                        int *ow, int *oh);
/* hold variants (zero-copy emit). emit_frame_hold takes the
 * instance's cur_b share (rc++, collect thread, before recycle) and
 * hands the triple out; *hold = NULL selects the compact-copy
 * fallback inside the same call (grain / unpooled). collect_yuv_hold
 * mirrors collect_yuv; on FFV_SEF with a clean snapshot the event's
 * hold ownership moves to the caller (no release here). */
void av1ff_emit_frame_hold(ff_node_t *n, av1dec_t *co,
                           const uint8_t **py, const uint8_t **pu,
                           const uint8_t **pv, int *pys, int *pcs,
                           av1_buf3_t **phold,
                           uint8_t *dy, uint8_t *du, uint8_t *dv,
                           int dys, int dcs, int maxw, int maxh,
                           int *ow, int *oh);
int  av1ff_collect_yuv_hold(av1dec_t *d,
                            const uint8_t **py, const uint8_t **pu,
                            const uint8_t **pv, int *pys, int *pcs,
                            av1_buf3_t **phold,
                            uint8_t *dy, uint8_t *du, uint8_t *dv,
                            int dst_ys, int dst_cs, int maxw, int maxh,
                            int *wrote, int *closed, int *sample_idx,
                            int *nf, double *wall_ms,
                            int *out_w, int *out_h);
int  av1ff_est_split_mode(void);   /* (3 = never-defer twin) */
/* banded motion-field estimation published
 * inline whole-frame est, the A/B twin) */
int  av1ff_est_frontier_on(void);
void av1ff_saved_scratch_bind(av1dec_t *inst);
/* banded motion-field estimation published
 * inline whole-frame est, the A/B twin) */
int  av1ff_est_frontier_on(void);
void av1ff_saved_scratch_bind(av1dec_t *inst);
/* banded motion-field estimation published
 * inline whole-frame est, the A/B twin) */
int  av1ff_est_frontier_on(void);
void av1ff_saved_scratch_bind(av1dec_t *inst);
/* banded motion-field estimation published
 * inline whole-frame est, the A/B twin) */
int  av1ff_est_frontier_on(void);
void av1ff_saved_scratch_bind(av1dec_t *inst);
void av1ff_node_run_est(ff_node_t *n, av1dec_t *co);
void av1_mfmv_pretouch(av1dec_t *d, int mi_cols, int mi_rows);
void av1ff_pretouch(int width, int height);   
int  av1ff_all_done(void);
void av1ff_wake(void);
/* LF dispatch board (av1_filter.c) + lane identity */
int  av1ff_lane_id(void);        /* TLS lane id; -1 = off-lane */
int  av1ff_running(void);        /* foundry started? */
int  av1ff_lane_count(void);     /* foundry lane count (0 = off) */
int  av1ff_ring_depth(void);    /* the LIVE node-ring
                                  * depth (BRAN_FFNODES pin or
                                  * FF_MAX_NODES), for honest player
                                  * telemetry */
int  av1ff_lf_thread_active(void); /* the dedicated LF thread is on */
int  av1ff_pin_caller(void);     /* pin calling thread to the P
                                  * class via the foundry's own topo
                                  * scan (Win32; POSIX builds never
                                  * reference it). */
int  av1_lf_board_help_all(void);/* drain active LF boards (jobs run) */
void av1ff_pump(void);
/* sync-wait: bounded sleep on the foundry wake semaphore so the
 * sync caller (and any submit-full waiter) stops burning a core in
 * pump+yield spins while lanes decode. Returns immediately when no
 * lanes exist (caller is the only worker -- it must pump, not sleep)
 * or the foundry is not started. max_us bounds any missed-token edge
 * (semaphores count, so tokens are never lost -- the timeout is pure
 * belt-and-suspenders; every state transition posts fresh tokens). */
void av1ff_wait_event(int max_us);
int  av1ff_bind_writers_in_flight(struct ff_node_s *n);  /* hybrid */
/* stage hooks implemented in av1dec.c (statics live there) */
int  av1ff_scan_packet(av1dec_t *co, const uint8_t *pkt, size_t size,
                       ff_unit_t *units, int maxu, int *nu);
int  av1ff_chain_step(ff_node_t *n, av1dec_t *co,
                      int *slot_writer_seq);  /* 0 ok, 1 flush, -1 err */
void av1ff_commit_meta(ff_node_t *n, av1dec_t *co,
                       int *slot_writer_seq);
void av1ff_filter_node(ff_node_t *n);
void av1ff_pixel_commit(ff_node_t *n, av1dec_t *co);
void av1ff_emit_frame(ff_node_t *n, av1dec_t *co, uint8_t *rgb_out);
void av1ff_emit_sef(const ff_event_t *ev, av1dec_t *co,
                    uint8_t *rgb_out);
void av1ff_node_release_bindings(ff_node_t *n);
int  av1ff_bind_refs(ff_node_t *n, av1dec_t *co);
int  av1ff_sef_snapshot(ff_node_t *n, av1dec_t *co);
int  av1ff_co_decode(ff_node_t *n, av1dec_t *co);

/* the wedge watchdog -- see av1dec.c's g_av1_progress_ms
 * block. Stamped by every decode work unit, checked by the driver and
 * helper loops (decode_tile's SB rows, rt_run_band's task replay,
 * rt_help, the LF job boards). */
void av1_progress_stamp(void);
int  av1_progress_dead(void);
long long av1_progress_now_ms(void);
av1dec_t *av1ff_sync_decode(av1dec_t *co, const uint8_t *tg, int tgsz,
                            int *rc_out);
void av1ff_sync_dec_teardown(void);
av1dec_t *av1ff_last_sync_dec(void);
int  av1ff_co_mode(void);
void av1ff_clear_co_mode(void);   /* keyframe heal */
void av1ff_set_co_mode(void);
void av1ff_emit_co_frame(av1dec_t *co, uint8_t *rgb_out);
int  av1ff_alloc_slot_bank(av1dec_t *co, int w, int h);
/* foundry mi-grid pool (impl in av1dec.c). A finished node's
 * grid has no readers left (last: the node's own commit + loop
 * filters), so ff_node_finish hands it back here instead of pinning
 * ~7.9MB per BANKED node until collect. give() detaches the arrays
 * from the instance either way (pooled LIFO, or freed when the pool
 * is at capacity); take() rebinds a fitting entry. Foundry instances
 * only -- the sync decoder (pool_owner == NULL) never calls these. */
int  av1ff_grid_pool_give(av1dec_t *d);            /* 1 pooled, 0 freed */
int  av1ff_grid_pool_take(av1dec_t *d, int miStride, int miBufRows);
void av1ff_grid_pool_flush(void);                  /* teardown: free all */
int  av1ff_grid_pool_count(void);                  /* telemetry: live entries */
size_t av1ff_grid_pool_bytes(void);                /* telemetry: bytes pooled */
/* foundry allocation split. The chain step allocates the mi
 * grid / geometry only (av1ff_alloc_meta); the exclusive cur triple
 * is acquired at BIND time (av1ff_alloc_cur) and the instance's
 * share released at node recycle -- GATED nodes hold no planes, so
 * a 64-deep ring costs no buf3 triples ( 16 instances pinned
 * 16 triples + refs past the 24-slot pool cap and churned 3.2MB
 * malloc/free per frame: the on-box 2.4M page faults). */
int  av1ff_alloc_meta(av1dec_t *d, int w, int h);
int  av1ff_alloc_cur(av1dec_t *d);
int  av1ff_tilegroup_parse(av1dec_t *d, const uint8_t *data, int size,
                           av1_tp_desc_t *descs, int maxt, int *nt);
int  av1ff_p1_tile(av1dec_t *d, int lane, const av1_tp_desc_t *ds,
                   int board_slot);
int  av1ff_recon_once(av1dec_t *d, int lane);
int  av1ff_bands_pending(av1dec_t *d);
void av1_rt_board_alloc(av1dec_t *d);
/* telemetry: phase-1 symbol census (av1_tile.c) */
void av1_rt_board_census(rt_board_t *rb, int nt, int64_t *tasks,
                         int64_t *coeffs, int64_t *tus);
void av1_rt_board_free(av1dec_t *d);
int  av1ff_lane_ctx(av1dec_t *d, int lane);
void av1_rt_garbage_hold(int on);
/* per-board retired-arena drain (foundry node recycle -- all of
 * the instance's band readers are done by then; replaces the global
 * 512-entry hold that pinned ~2.2GB of retired task arenas for the
 * whole session on the box). */
void av1_rt_board_garbage_drain(rt_board_t *rb);
void av1_rt_board_release_arenas(rt_board_t *rb);   /* recycle */
/* shared rt-arena set pool: give at FFN_READY (the
 * reader-free banking point), take at board_begin, flush at
 * foundry teardown. Bounded by bytes (BRAN_ARENAPOOL_MB). */
void av1_rt_board_arena_give(rt_board_t *rb);
void av1_rt_board_arena_take(rt_board_t *rb, int nt);
void av1_rt_arena_pool_flush(void);
long av1_rt_arena_pool_bytes(void);
int  av1_rt_arena_pool_count(void);
/* lfpack set pool: same pattern (give at FFN_READY,
 * take at lf_build_edge_lists, flush at teardown). */
void av1_lfpack_pool_give(av1dec_t *d);
void av1_lfpack_pool_take(av1dec_t *d);
void av1_lfpack_pool_flush(void);
long av1_lfpack_pool_bytes(void);
int  av1_lfpack_pool_count(void);
/* mfmv buffer pool (per-frame transient, same pattern) */
void av1_mfmv_pool_give(av1dec_t *d);
void av1_mfmv_pool_flush(void);
extern int av1_rt_arm_next;   /* hybrid split-arm (chain step -> parse) */
int  av1ff_update_ctx(av1dec_t *d, int tg_start, int first_err);
int  av1ff_board_armed(av1dec_t *d);
void av1ff_board_disarm(av1dec_t *d);

/* LFPACK: packed deblock-edge descriptors. One cache-linear
 * post-decode sweep of the mi grid replaces the walkers' per-position
 * pre-tests and per-edge decisions; walkers consume packed lists.
 * See the LFPACK block in av1_filter.c for the equivalence proofs. */
typedef struct {
    uint16_t r, c;     /* mi position (luma-mi walk coordinates)   */
    /* in INSTRUMENT builds (AV1_LFDUMP/BRAN_LF_CENSUS)
     * lvl carries the decision's level for the debug dumps, exactly as
     * before. In PRODUCTION builds the byte carries the emission-time
     * FORWARD RUN LENGTH (see lf_tail_* in av1_filter.c): the exact
     * value the walkers' backward L[] chain computed for the entry,
     * under the same fs-only (pass 0) / fs+walk-adjacency (pass 1)
     * predicates and the same saturation behavior -- so the walkers
     * read n straight off the entry and the serial, latency-bound
     * backward chain + the lrun/lrun1 scratch traffic disappear. */
    uint8_t  fs, lvl;
    /* pre-expanded filter params packed at staging from the SAME
     * g_lf_* LUTs the walkers used to read: lim in [1,63] (6 bits at
     * 10; sharpness==0 makes limit = max(lvl,1)), blim = 2*(lvl+2)+
     * lim <= 193 (8 bits at 2), thr = lvl>>4 <= 3 (2 bits at 0).
     * Exactly 16 bits. 8 bytes per entry, zero LUT loads at walk.  */
    uint16_t pk;       /* (lim << 10) | (blim << 2) | thr           */
} av1_lfent_t;

/* emission-time run trackers. One per bucket key per
 * (plane, pass): the run ANCHOR's stage index, the last emitted
 * entry's walk-axis coordinate, its fs, and the run length so far
 * (0 = bucket empty). The sweep's emissions update the tracker; run
 * breaks write the forward run lengths onto the (still warm) stage
 * entries. See the note in the LFPACK block. */
typedef struct {
    uint32_t idx;    /* stage-region index of the run's FIRST entry */
    uint16_t ax;     /* walk-axis coord of the LAST emitted entry    */
    uint8_t  fs;     /* fs of the run (chain predicate)             */
    uint8_t  n;      /* run length so far; 0 = empty                */
} av1_lftail_t;

typedef struct {
    int on;                    /* lists valid for the current frame      */
    unsigned stage_cap;
    av1_lfent_t *stage;        /* pass-0 sequential staging scratch      */
    unsigned stage1_cap;       /* pass-1 twin (merged single sweep) */
    av1_lfent_t *stage1;
    av1_lfent_t *e[3];         /* per-plane pass-0 compact bucketed
 lists ( both passes' lists live
                                  simultaneously; e[] = pass 0,
                                  e1[] = pass 1)                        */
    unsigned    cap[3];
    av1_lfent_t *e1[3];        /* per-plane pass-1 bucketed lists */
    unsigned    cap1[3];
    uint32_t   *b0[3];         /* pass0 bucket start offsets (axis +1)   */
    unsigned    bcap0[3];
    uint32_t   *b1[3];         /* pass1 bucket start offsets (axis +1)   */
    unsigned    bcap1[3];
    uint32_t   *cnt[3];        /* per-plane pass-0 bucket fill counters
                                  (count-fused: the sweep counts keys
                                  as it emits; the sort prefixes +
                                  scatters without a second pass over
                                  stage)                                */
    unsigned    cnt_cap[3];
    uint32_t   *cnt1[3];       /* per-plane pass-1 key counters */
    unsigned    cnt1_cap[3];
    uint32_t   *curs;          /* scatter-cursor scratch; 6 disjoint
                                  regions (plane*2+pass) so parallel
                                  plane builds never share one        */
    unsigned    curs_cap;
    unsigned    stage_pos;     /* per-plane stage region length
                                  (mi positions of this frame); stage
                                  and stage1 each hold 3 regions      */
    unsigned    curs_stride;   /* curs region stride (naxMax) */
    unsigned    nxs[3];        /* per-plane pass-0 staged-entry count
                                  (reset by the sweep; read by sort)    */
    unsigned    nxs1[3];       /* per-plane pass-1 staged count */
    unsigned    hw[3];         /* staged-count high-water (pass 0);
 sizes the next pregrow region ( T1
                                  footprint diet -- see lfp_pregrow)     */
    unsigned    hw1[3];        /* pass-1 twin */
    /* frame-level level-derivation tiers, computed once per frame
     * in lf_build_luts (see lf_level_sel): 0 = const, 1 = ref-only
     * delta, 2 = full per-mi path. lvl_const[i] doubles as the mode-1
     * base level; rd_tab[s][ref] = loop_filter_ref_deltas[ref] << s. */
    uint8_t     lvl_mode;
    uint8_t     lvl_const[4];
    int16_t     rd_tab[2][8];
    /* /frame-constant strength tuples for tiers 0/1 (mode 2
     * keeps the per-mi path). tup0[i] = (lvl,lim,blim,thr) of
     * lvl_const[i]; tup1[i][ref] = the mode-1 level derivation for
     * ref (0..7). Built once per frame in lf_build_luts with the
     * exact lf_level_sel + LUT arithmetic. */
    uint8_t     tup0[4][4];
    uint8_t     tup1[4][8][4];
    /* per-entry run-length scratch (walk-time batch hints).
     * lrun = pass 0, lrun1 = pass 1; indexed by entry index in
     * e[]/e1[]; grown in lfp_sort_impl; parallel band walks write
     * only their own [lo,hi) slice (buckets are key-sorted and bands
     * partition the key axis), so the shared array needs no lock. */
    uint8_t   *lrun[3];
    unsigned   lrun_cap[3];
    uint8_t   *lrun1[3];
    unsigned   lrun1_cap[3];
    /* emission-time pass-1 run trackers (production
    * builds; instrument builds keep the walk-time L[] chain). t1
    * bucket key = row; per plane, grown to naxMax+1 in lfp_pregrow,
    * reset per plane sweep. Pass-0 lens are chained over the
    * scattered e[] at sort time instead (see av1_filter.c). */
    av1_lftail_t *t1[3];
    unsigned     t1_cap[3];
} av1_lfpack_t;

/* ---- banded motion-field estimation plan -------
 * av1_est_begin() records the frame's projection walks (spec 7.9.2) as
 * pure data -- the call-invariant projection constants of each walk,
 * in the exact order the sequential estimation runs them -- and
 * av1_est_band() replays all of them over one row range [y0, y1) of
 * the 8x8 grid. Rows are independent BECAUSE of the projection's own
 * bounds rule (AV1_MAX_OFFSET_H == 0 in mfmv_project: a source 8x8 row
 * only ever writes destination rows inside its own 8-row group), so a
 * band that starts at a multiple of 8 sees exactly the writes the full
 * pass makes to those rows, in the same order. av1_motion_field_estimation*/
#define AV1_EST_MAX_WALKS 8
typedef struct {
    int src;                    /* AV1_*_FRAME ref id (traces only) */
    int srcIdx, dstSign, refToCur;
    int refToDst[AV1_REFS_PER_FRAME];
    int refOffsetTable[AV1_REFS_PER_FRAME];
} av1_est_walk_t;
typedef struct {
    int w8, h8;                 /* the grid the walks visit */
    int nwalk;                  /* walks that write (<= 5) */
    av1_est_walk_t w[AV1_EST_MAX_WALKS];
} av1_est_plan_t;

typedef struct av1dec_t {
    int width, height;               /* container dims (fallback) */
    struct av1dec_t *pool_owner;     /* foundry instances route
                                     * buf3 pool ops through the
                                     * COORDINATOR's single pool
                                     * (per-instance pools multiplied
                                     * the cap by the ring depth:
                                     * 128 x 28 x 3.2MB = OOM). NULL
                                     * = standalone decoder (own
                                     * pool). */
    /* per-decoder loop-filter state (was the global g_lfpipe /
     * g_cdef pair behind the foundry's lf_lock; per-instance state
     * lets independent in-flight frames filter concurrently).
     * cdef_p[] are VIEW pointers into cdef_b, re-taken by
     * cdef_scratch_setup at each filter stage. */
    lfpipe_t lfpipe;
    uint8_t *cdef_p[3];
    av1_lfpack_t lfpack;             /* packed deblock edge lists */
#ifdef BRAN_TELEM
    int bt_sample;                   /* telemetry sample this
                                     * instance is decoding (foundry
                                     * chain step / sync entry set it;
                                     * av1_filter.c stage marks read
                                     * it to stage per-sample) */
    uint32_t cen_mfmv;               /* mfmv cell projections
                                     * executed by the 7.9 estimation
                                     * on THIS decoder (plain counter,
                                     * single-writer: coordinator in
                                     * foundry mode, decode thread in
                                     * sync mode; flushed once per
                                     * chain step into the sample's
                                     * smp_mv). */
    int64_t bt_syms;                 /* msac symbol census for the
                                     * frame unit (av1ff_p1_tile adds
                                     * each tile's t->msac.symbols;
                                     * reset at the chain step). The
                                     * [DECODE+] sym= field reports
                                     * this in BOTH split and fused
                                     * modes (the split's board census
                                     * task count stays on the global
                                     * SYM line). */
#endif
    av1_seq_t seq;
    int have_seq;
    int seq_unsupported;      /* 4:4:4 / 4:2:2 / 10+bit: refuse
                               * cleanly (geometry is 4:2:0 8-bit) */
    av1_frame_t fr;

    /* Current frame geometry */
    int w, h, upscaled_w;
    int buf_h;                 /* allocated buffer height */
    int mi_buf_rows;           /* allocated mi grid rows */
    int ref_alloc_w, ref_alloc_h;
    int y_stride, c_stride;          /* SB-aligned strides */
    uint8_t *cur[3];                 /* current frame planes */
    int planes;

    /* TEST-ONLY: planes of the most recently OUTPUT frame (set by
     * output_current_frame and show_existing_frame; read by the
     * oracle harness to dump YUV in display order) */
    const uint8_t *out_y, *out_u, *out_v;
    int out_ystride, out_cstride, out_w, out_h;

    /* Reference frames */
    uint8_t *ref[AV1_NUM_REF_FRAMES][3];
    /* plane-triple pool state (buf3): role tags + per-slot triples.
     * cur_b is the triple whose p[] back d->cur[] right now; cdef_b
     * backs the g_cdef scratch (they exchange at the CDEF plane
     * swap, together with the raw pointers). ref_b[i] backs
     * d->ref[i][]; multiple slots may share one triple (rc). */
    av1_buf3_t *cur_b, *cdef_b;
    av1_buf3_t *ref_b[AV1_NUM_REF_FRAMES];
    av1_buf3_t *bufpool[AV1_BUFPOOL_MAX];
    int bufpool_n;
    size_t bufpool_idle_bytes;   /* byte cap on the idle list */
    int buf3_on;                    /* 0 = legacy memcpy path (twin) */
    int sync_no_board;              /* sync-lane decoders never arm the
                                     * recon task board: the board's
                                     * phase-1/replay overlap is a
                                     * foundry-only speed win, and the
                                     * sync lane (verify/export/bench +
                                     * the grind's entropy-only decodes)
                                     * trades it for deterministic
                                     * bit-exactness (BRAN_SYNC_BOARD=1
                                     * restores the old arming, A/B) */
    int ref_valid[AV1_NUM_REF_FRAMES];
    int ref_w[AV1_NUM_REF_FRAMES], ref_h[AV1_NUM_REF_FRAMES];
    int ref_upscaled_w[AV1_NUM_REF_FRAMES];
    int ref_render_w[AV1_NUM_REF_FRAMES], ref_render_h[AV1_NUM_REF_FRAMES];
    int ref_y_stride[AV1_NUM_REF_FRAMES], ref_c_stride[AV1_NUM_REF_FRAMES];
    int ref_order_hint[AV1_NUM_REF_FRAMES];
    int ref_mi_cols[AV1_NUM_REF_FRAMES], ref_mi_rows[AV1_NUM_REF_FRAMES];
    int refid_saved[AV1_NUM_REF_FRAMES]; /* show_existing map idx -> slot */
    int ref_type[AV1_NUM_REF_FRAMES];    /* frame type per slot */
    int order_hint;                   /* OrderHint of current frame */

    /* SavedGmParams (spec 7.20 slot save / load_previous 7.21):
     * gm_type/gm_params of the frame stored in each ref slot; used as
     * PrevGmParams when a frame's primary_ref_frame != NONE. */
    int saved_gm_type[AV1_NUM_REF_FRAMES][AV1_TOTAL_REFS_PER_FRAME];
    int saved_gm_params[AV1_NUM_REF_FRAMES][AV1_TOTAL_REFS_PER_FRAME][6];

    /* save_grain_params per ref slot (spec 7.20): the film grain params
     * of the frame stored in each slot (load_grain_params source). */
    av1_grain_t saved_grain[AV1_NUM_REF_FRAMES];

    /* film-grain output buffer: grain is applied to a COPY of the frame
     * so the reference planes stay pristine (spec 7.18.3 modifies
     * OutY/OutU/OutV only). Allocated lazily, reused across frames. */
    uint8_t *gout[3];
    int gout_ystride, gout_cstride;
    int gout_alloc_w, gout_alloc_h;

    /* CDF contexts (spec 6.8.2 / 8.2.2 model) */
    av1_cdf_ctx_t frame_ctx[AV1_NUM_REF_FRAMES];  /* Saved*Cdf slots */
    av1_cdf_ctx_t ctx;                /* working frame context */
    av1_cdf_ctx_t tile_ctx;           /* Tile* per-tile adapting copy */
    av1_cdf_ctx_t update_ctx;         /* final ctx of context_update tile */
    int have_update_ctx;

    /* Previous frame map (load_previous_segment_ids) */
    uint8_t *prev_segment_ids;
    /* saved segment maps per ref slot */
    uint8_t *saved_segment_ids[AV1_NUM_REF_FRAMES];
    /* per-slot value-state flags for the slot bank,
     * consulted ONLY on the decoder that owns these arrays (the
     * foundry coordinator / the sync decoder's own slots). flag=1
     * means the WHOLE allocation provably holds the constant fill
     * (seg ids 0 / mvs 0 / ref frames -1), so commit_meta and the
     * show-existing slot duplication may skip writes whose bytes are
     * already in place -- value-identical to the unconditional copy.
     * Maintained at every writer: the two calloc sites, commit_meta,
     * the SEF slot dup, and decode_frame_wrapup (conservatively 0:
     * that path only runs on the sync/coordinator decoder, never on
     * borrowed-scratch instances, whose flags are never read). */
    uint8_t saved_seg_zero[AV1_NUM_REF_FRAMES];
    uint8_t saved_mvs_zero[AV1_NUM_REF_FRAMES];
    uint8_t saved_rf_neg1[AV1_NUM_REF_FRAMES];

    /* Temporal MV prediction (spec 7.9 motion field estimation,
     * 7.10.2.5/6 temporal scan, 7.20 saved motion field).
     * saved_mvs[slot][mi*2 + comp]; saved_ref_frames[slot][mi] = ref type
     * or NONE(-1); saved_order_hints[slot][ref-1] = that frame's
     * OrderHints[ref]. mfmv = MotionFieldMvs[ref-1][y8][x8][comp]. */
    int16_t *saved_mvs[AV1_NUM_REF_FRAMES];
    int8_t *saved_ref_frames[AV1_NUM_REF_FRAMES];
    int saved_order_hints[AV1_NUM_REF_FRAMES][AV1_REFS_PER_FRAME];
    int16_t *mfmv;
    int16_t *mfmv_raw;            /* malloc base (mfmv is 32B-aligned);
                                    * free() must use this. NULL when mfmv
 * is NULL or came from a pre- pool
                                    * entry (pool always pairs the two). */
    int mfmv_w8, mfmv_h8;
    int mfmv_alloc;               /* allocation size (entries of 2 int16) */
    /* cell-written bitmap lives at (uint8_t *)(mfmv + mfmv_alloc)
     * -- every allocation path sizes it in (cells/8 bytes, cells =
     * mfmv_alloc/16). Derived pointer, no field needed. */
    /* the frame's walk plan while a foundry node estimates its
     * motion field band by band (written once by the chain step, read
     * only by the node's single est runner). */
    av1_est_plan_t est_plan;


    /* MI grid */
    av1_mi_grid_t mi;

    /* Loop restoration unit arrays (spec 7.17); allocated when UsesLr */
    av1_lr_unit_t *lr_units[3];
    int lr_unit_rows[3], lr_unit_cols[3];
    int lr_units_alloc;            /* entries allocated per plane */

    /* Global MVs from global motion (per ref slot) */
    av1_mv_t global_mvs[AV1_TOTAL_REFS_PER_FRAME];

    /* tile threading: per-worker tile context + CDF slot state
     * (allocated lazily on first parallel tile group, reused for every
     * frame, freed in av1dec_destroy). Stored as void* to keep this
     * header free of av1_tile.h/av1_ctx.h type deps. */
    void *tp_t[8];                 /* av1_tile_t* per worker */
    void *tp_t_raw[8];             /* raw malloc ptr behind the
                                     * 64B-aligned tp_t bank (freed at
                                     * destroy; NULL = plain ptr) */
    void *tp_cdf[8];               /* av1_cdf_ctx_t* per worker */
    void *tp_cdf_raw[8];           /* raw malloc ptr behind the
                                     * 64B-aligned tp_cdf bank */
    unsigned long long cdf_gen;    /* global per-frame CDF
                                     * restore generation (process-
                                     * unique: never repeats across
                                     * decoder create/destroy) */
    void *tp_sc[8];                /* per-worker above/left ctx scratch */
    void *tp_upd;                  /* parallel context_update tile's CDFs */
    rt_board_t *rtboard;           /* per-frame recon task board */
    int ff_owner;                  /* this decoder is a foundry
                                    * coordinator (owns the slot bank) */
    int ff_sync_ctr;               /* sync-path submit tags (unique
                                    * per av1dec_decode_frame call; see
                                    * the av1ff_submit sample-tag fix) */
    int ff_bank_w, ff_bank_h;      /* slot-bank geometry */
    int co_sef_out;                /* the sync decoder just ran
                                    * show_existing (output in out_*) */
    size_t ff_bank_nmi;            /* saved-array cell count */

    /* instant-seek entropy-grind mode. 1 = decode every
     * symbol and maintain the full symbol-domain state (CDF
     * adaptation, mi-grid contexts, saved motion fields, seg maps,
     * slot metadata saves) while skipping every pixel-domain recon:
     * inter/intra prediction, itx + residual add, deblock/CDEF/LR,
     * film grain. The reference slots KEEP their pixel bindings (the
     * seek keyframe's triples), so the landing frame that decodes
     * after the install predicts off the keyframe -- the coherent
 * ghost the design intended, never the CDF-desync garbage
 * shipped (the entropy state was the keyframe's, the symbols
     * misread, the whole landing was block soup; s247sim measured
     * 28/48 landings >=5% pixels wrong + 18/48 parse failures). */
    int entropy_only;
    int ent_geom_shift;  /* a pass frame's geometry differed from
                          * the pass anchor's -- the state cannot be
                          * installed into the live bank (the saved
                          * arrays are sized for the anchor geometry);
                          * the caller falls back to the exact grind. */
    /* per-decoder wrapup motion-field scratch (was two process
     * statics -- the grind thread's wrapup would race the live
     * coordinator's). Same grow-only policy, now owned by the
     * decoder. */
    int8_t  *mf_rf_buf;
    int16_t *mf_mv_buf;
    size_t   mf_cap;

    /* status */
    int err;
    int frame_counter;
    int frames_this_sample;  /* frames decoded inside the current
     * av1dec_decode_frame call (altref pyramids stack hidden frames
     * in one mp4 sample). Reset at entry, bumped by decode_one_frame. */
    int obu_seq;                    /* frames decoded within current packet */
    int last_frame_type;
    int seen_frame_header;
    int applied_grain;   /* film grain skipped flag */

    /* optional between-OBUs progress hook (see av1dec.h).
     * Pure observer: fired on the caller's thread between OBUs of a
     * multi-OBU sample; must not touch decoder state. NULL = off. */
    void (*obu_hook)(void *);
    void *obu_hook_ctx;
#ifdef Z_DEBUG
    /* live-object canary for the foundry poison registry. Set to
     * Z_CANARY_LIVE at every creation site; av1dec_destroy fills the
     * freed struct with 0xE1 before free(), so a STALE pointer reads a
     * mismatched canary, while a heap-reused fresh object at the same
     * address carries the live magic and passes. */
    uint64_t z_canary;
#define Z_CANARY_LIVE 0x5A11C0DE5A11C0DEULL
#endif
} av1dec_t;

/* ------------------------------------------------------------------ */
/* Cross-module functions                                              */
/* ------------------------------------------------------------------ */
/* av1_tables.c */
void av1_tables_init(void);

/* av1_itx.c: 2D inverse transform (spec 7.13.3). Dequant is a tw x th
 * (column-major [row*tw+col]... actually row-major [i*tw+j]) coefficient
 * array; output residual is written w x h. */
void av1_inverse_transform(int txSz, int txType, int lossless, int bitdepth,
                           const int32_t *dequant, int32_t *residual);

/* av1_pred.c: intra prediction (spec 7.11.2) */
typedef struct {
    int angle_delta_y, angle_delta_uv;
    int use_filter_intra, filter_intra_mode;
    int mi_row, mi_col;
    int avail_u, avail_l, avail_u_chroma, avail_l_chroma;
} av1_intra_ctx_t;

void av1_predict_intra(av1dec_t *d, int plane, int x, int y,
                       int have_left, int have_above,
                       int have_above_right, int have_below_left,
                       int mode, int log2w, int log2h,
                       const av1_intra_ctx_t *ictx);
/* the topology-aware task-split default (av1_tile.c) */
int av1_rt_split_default(void);
void av1_predict_chroma_from_luma(av1dec_t *d, int plane, int start_x,
                                  int start_y, int tx_sz,
                                  int alpha, int max_luma_w, int max_luma_h);

/* av1_tile.c */
int av1_decode_tile_group(av1dec_t *d, const uint8_t *data, int size);
/* shared with av1dec.c: run loop filter chain after all tiles */
void av1_apply_loop_filters(av1dec_t *d);

/* per-band LF pipeline (impl in av1_filter.c, hooks in av1_tile.c).
 * group_begin/end bracket every tile-group dispatch (pool + sequential);
 * rtAllowed = the entropy/recon task split is active for the group.
 * The lfhook is installed while bands can be claimed from rt_help. */
extern void (*av1_rt_lfhook)(av1dec_t *d, int nt);
void av1_lfpipe_group_begin(av1dec_t *d, int rtAllowed,
                            const int *rowStart, const int *rowEnd,
                            const int *colStart, const int *colEnd, int nt,
                            int cdef_pipe);
void av1_lfpipe_group_end(av1dec_t *d, const int *rowStart,
                          const int *rowEnd, const int *colStart,
                          const int *colEnd, int nt);
void av1_lfpipe_abort(av1dec_t *d);
int  av1_lfpipe_pending(av1dec_t *d, int nt);
/* foundry-side brackets -- group_begin rides the
 * chain-time tilegroup parse (av1_tile.c), group_end at the node's
 * filter claim derives the rects from the instance's rt board. */
void av1ff_lfpipe_group_end_board(av1dec_t *d);
/* av1_tile.c: rows [r0,r1) reconstructed per the CURRENT rt board's
 * first nt slots */
int av1_rt_rows_done(av1dec_t *d, int r0, int r1, int nt, int lag);

/* av1_inter.c: motion field estimation (spec 7.9), invoked from the
 * frame header path when use_ref_frame_mvs is 1 */
void av1_motion_field_estimation(av1dec_t *d);
/* the same estimation in three steps, so the
 * foundry can publish the grid row-band by row-band while other lanes
 * decode the tiles whose rows are already final.
 *   av1_est_begin: storage + walk plan (no grid writes besides the
 *                  written-cell bytemap clear)
 *   av1_est_band : every planned walk over 8x8 rows [y0, y1), then the
 *                  sentinel fill of that band's never-written cells
 *   av1_est_end  : store-order drain (NT stores are retired: a no-op
 *                  today, kept so a WC revival has its fence)
 * y0 must be a multiple of 8 (the last band may be short); the
 * concatenation of bands [0,8), [8,16), ... equals the one-shot pass. */
int  av1_est_begin(av1dec_t *d, av1_est_plan_t *plan);
void av1_est_band(av1dec_t *d, const av1_est_plan_t *plan, int y0, int y1);
void av1_est_end(av1dec_t *d);

/* av1_msac helpers (defined in av1dec.c, shared with av1_tile.c) */
int av1_msac_read_symbol(av1_msac_t *m, uint16_t *cdf, int n);
int av1_msac_read_bool(av1_msac_t *m);
uint32_t av1_msac_read_literal(av1_msac_t *m, int bits);
void av1_msac_init(av1_msac_t *m, const uint8_t *data, int size,
                   int disable_update);
uint32_t av1_msac_ns_read(av1_msac_t *m, int n);   /* NS(n) arithmetic */


static inline int av1_floor_log2i(uint32_t x) {
    /* 31 - clz(x) == floor(log2(x)) for x > 0; the loop this replaces
     * ran once per entropy symbol (hot path). Identical results. */
    return x ? 31 - __builtin_clz(x) : -1;
}

/* ------------------------------------------------------------------ */
/* Inline hot-path symbol reader (production builds).                  */
/*                                                                     */
/* Arithmetic-identical to av1dec.c's av1_msac_read_symbol (same       */
/* interval walk, same renormalization, same CDF adaptation),          */
/* restructured for speed:                                             */
/*   - inlined at call sites so the msac field loads/stores fold into  */
/*     the caller's register allocation (no call round-trip per symbol)*/
/*   - the CDF adaptation (spec: entries below the symbol decay toward */
/*     0, entries at/above it grow toward 32768) split into two        */
/*     branch-free tight loops instead of one loop with a per-entry    */
/*     select+compare. All cdf entries live in [0, 32768]: the spec    */
/*     init tables are 32768-complements and the update preserves that */
/*     range, so the two branches compute the same non-negative        */
/*     expressions as the split -- identical uint16 results.           */
/*   - 64-bit batched bit refill: the reference refills its cache one */
/*     byte at a time whenever the renormalizer needs bits. The hot    */
/*     path stages 48 bits (6 bytes, big-endian) per refill so the    */
/*     steady-state refill fires once every ~3-4 symbols and is a     */
/*     single memcpy+bswap+or instead of 1-2 bounds-checked byte      */
/*     appends. The delivered bit SEQUENCE is unchanged: bytes are    */
/*     appended in the same order, past-end bytes are zero exactly    */
/*     like the reference, and extraction is the same                 */
/*     (buf >> (cnt-n)) & mask formula -- refill granularity cannot   */
/*     change which bits are delivered, only how many loads stage     */
/*     them.                                                           */
/*   - restrict + local copies of sym_val/sym_range/sym_max_bits:     */
/*     the state round-trips to memory once per symbol at the end,    */
/*     not field-by-field through the interval walk.                   */
/*   - specialized read_bool/literal: see av1_msac_read_bool_fast.    */
/*   - AVX2 CDF adaptation for large alphabets (N >= 10), runtime     */
/*     cpuid dispatch, twin gate BRAN_NO_MSACAVX=1.                   */
/* Rare slow paths (decode error, 4M-symbol budget) return exactly     */
/* like the out-of-line version. Debug builds (AV1_BLKDBG) keep using  */
/* the out-of-line symbol hook so the force/trace tooling is intact.   */
/* ------------------------------------------------------------------ */
#ifndef AV1_MSAC_NO_FAST
#define EC_PROB_SHIFT_I 6
#define EC_MIN_PROB_I   4
#endif

#ifndef AV1_MSAC_NO_FAST
/* batched refill: stage 48 bits when >= 6 bytes remain in the tile;
 * near the tail, fall back to the reference's one-byte-at-a-time
 * semantics (zero past end). Post-condition: bitcnt >= 15, enough for
 * any renorm refill (numBits <= 15). */
static inline void av1_msac_fill(av1_msac_t *m) {
    if (m->bitcnt >= 15) return;
    int left = m->size - (m->bitpos >> 3);
    if (left >= 6) {
        uint64_t w;
        memcpy(&w, m->data + (m->bitpos >> 3), 6);
        w = __builtin_bswap64(w) >> 16;   /* 6 bytes, MSB-first */
        m->bitbuf = (m->bitbuf << 48) | w;
        m->bitcnt += 48;
        m->bitpos += 48;
        return;
    }
    while (m->bitcnt < 15) {
        uint32_t b = 0;
        if (left > 0) { b = m->data[m->bitpos >> 3]; left--; }
        m->bitbuf = (m->bitbuf << 8) | b;
        m->bitcnt += 8;
        m->bitpos += 8;
    }
}

/* AVX2 CDF adaptation: definition lives in av1dec.c (target-attributed,
 * runtime-dispatched). Arithmetic-identical to the scalar split loops. */
void av1_msac_adapt_avx2(uint16_t *cdf, int N, int symbol, int rate);
int  av1_msac_have_avx2(void);
/* AVX2 CDF walk twin: 8 lanes/iteration of the exact scalar
 * per-entry arithmetic; returns the exit symbol + (prev, cur) pair, or
 * -1 when no lane exits inside [0, N) (caller falls back to the
 * unmodified scalar walk). See av1dec.c for the value-identity proof. */
int  av1_msac_walk_avx2(const uint16_t *cdf, int N, uint32_t val,
                         uint32_t range, uint32_t *prev_out,
                         uint32_t *cur_out);

static inline int av1_msac_read_symbol_fast(av1_msac_t * restrict m,
                                            uint16_t * restrict cdf,
                                            int N) {
    if (m->error) return 0;
    m->symbols++;
    if (m->symbols > (4u << 20)) { m->error = 1; return 0; }

    const uint32_t val = m->sym_val;
    uint32_t range = m->sym_range;
    const uint32_t rng8 = range >> 8;   /* loop-invariant hoist */
    uint32_t cur = range;
    int symbol = -1;
    uint32_t prev;
    /* wide alphabets walk 8 lanes at a time (see
     * av1_msac_walk_avx2). N < 8 keeps the scalar early-exit. */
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
            if (symbol > N + 2) { m->error = 1; return 0; }
        } while (val < cur);
    }

    range = prev - cur;
    uint32_t nval = val - cur;

    int bits = 15 - av1_floor_log2i(range ? range : 1);
    int maxbits = m->sym_max_bits;
    if (bits > 0) {
        range <<= bits;
        int cap = maxbits > 0 ? maxbits : 0;
        int numBits = bits < cap ? bits : cap;
        av1_msac_fill(m);
        uint32_t newData = (uint32_t)((m->bitbuf >> (m->bitcnt - numBits)) &
                                      ((1u << numBits) - 1u));
        m->bitcnt -= numBits;
        uint32_t paddedData = newData << (bits - numBits);
        nval = paddedData ^ (((nval + 1u) << bits) - 1u);
    }
    m->sym_range = range;
    m->sym_val = nval;
    m->sym_max_bits = maxbits - bits;

    if (m->allow_update) {
        int rate = 3 + (cdf[N] > 15) + (cdf[N] > 31) +
                   ((N >= 2) + (N >= 4));
        if (N >= 10 && av1_msac_have_avx2()) {
            av1_msac_adapt_avx2(cdf, N, symbol, rate);
        } else {
            int sn = symbol < N - 1 ? symbol : N - 1;
            int i;
            for (i = 0; i < sn; i++)           /* entries below the symbol */
                cdf[i] -= (uint16_t)(cdf[i] >> rate);
            for (; i < N - 1; i++)             /* entries at/above it */
                cdf[i] += (uint16_t)((32768u - cdf[i]) >> rate);
        }
        cdf[N] += (cdf[N] < 32);
    }
    return symbol;
}

/* Fast bool: the reference read_bool decodes a symbol from the constant
 * local cdf {16384, 32768, 0} with N=2. Walk closed-form:
 *   f0 = 32768-16384 = 16384; f0>>6 = 256
 *   cur0 = (rng8*256)>>1 + 4*1 = (range>>8)<<7 + 4
 *   cur1 = (32768-32768)=0 -> 0 + 4*0 = 0 (val>=0 always exits at s=1)
 * symbol 1 <=> val < cur0 (loop continued past s=0); interval updates
 * and renorm replicate the loop's exact exit-state arithmetic; the
 * adaptation the reference applied to the local temp cdf touched no
 * persistent state (a stack array discarded on return), so eliding it
 * is unobservable. Bit consumption is bit-for-bit the same. */
static inline int av1_msac_read_bool_fast(av1_msac_t *m) {
    if (m->error) return 0;
    m->symbols++;
    if (m->symbols > (4u << 20)) { m->error = 1; return 0; }

    const uint32_t cur = ((m->sym_range >> 8) << 7) + 4;
    /* branchless interval select (mirror of cur_bool's mask
     * construction; see av1_tile.h). Values identical to the
     * closed form it replaces. */
    const uint32_t bv = m->sym_val;
    const uint32_t m1 = -(uint32_t)(bv < cur);
    int symbol = (int)(m1 & 1u);
    m->sym_range = (m1 & cur) | (~m1 & (m->sym_range - cur));
    m->sym_val = bv - (cur & ~m1);

    int bits = 15 - av1_floor_log2i(m->sym_range ? m->sym_range : 1);
    if (bits > 0) {
        m->sym_range <<= bits;
        int cap = m->sym_max_bits > 0 ? m->sym_max_bits : 0;
        int numBits = bits < cap ? bits : cap;
        av1_msac_fill(m);
        uint32_t newData = (uint32_t)((m->bitbuf >> (m->bitcnt - numBits)) &
                                      ((1u << numBits) - 1u));
        m->bitcnt -= numBits;
        uint32_t paddedData = newData << (bits - numBits);
        m->sym_val = paddedData ^ (((m->sym_val + 1u) << bits) - 1u);
    }
    m->sym_max_bits -= bits;
    return symbol;
}

static inline uint32_t av1_msac_read_literal_fast(av1_msac_t *m, int bits) {
    uint32_t x = 0;
    for (int i = 0; i < bits; i++)
        x = 2 * x + (uint32_t)av1_msac_read_bool_fast(m);
    return x;
}
#endif /* AV1_MSAC_NO_FAST */

/* helpers */
static inline int av1_clip(int v, int lo, int hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}
static inline int av1_clip_pix8(int v) { return v < 0 ? 0 : (v > 255 ? 255 : v); }
static inline int av1_round2(int n, int b) {
    /* Spec: Round2(x, 0) = x. b < 0 never occurs for valid streams;
     * guarded defensively (bad geometry from corrupt streams must not
     * invoke UB shifts). */
    if (b <= 0) return n;
    if (b >= 31) return n >= 0 ? 0x7FFFFFFF : -0x7FFFFFFF;
    return (n + (1 << (b - 1))) >> b;
}
static inline int av1_round2_signed(int n, int b) {
    return n >= 0 ? av1_round2(n, b) : -av1_round2(-n, b);
}
static inline int av1_ceil_log2i(uint32_t x) {
    int f = av1_floor_log2i(x);
    return f + ((x & (x - 1)) ? 1 : 0);
}

#if defined(AV1_BLKDBG) || defined(AV1_BLOCK_STATS) || \
    defined(AV1_TRACE_LABELS) || defined(AV1_MSAC_NO_FAST)
/* debug/trace builds: out-of-line reader keeps its force/trace hooks */
#define AV1_MSAC_SYM(m, cdf, n) av1_msac_read_symbol((m), (cdf), (n))
#define AV1_MSAC_BOOL(m)        av1_msac_read_bool((m))
#define AV1_MSAC_LIT(m, n)      av1_msac_read_literal((m), (n))
#else
#define AV1_MSAC_SYM(m, cdf, n) av1_msac_read_symbol_fast((m), (cdf), (n))
#define AV1_MSAC_BOOL(m)        av1_msac_read_bool_fast((m))
#define AV1_MSAC_LIT(m, n)      av1_msac_read_literal_fast((m), (n))
#endif

/* buf3 pool helpers (av1dec.c). acquire returns an exclusive triple
 * (rc=1) with room for bufW x bufH; the free list is searched first
 * (LIFO), allocation as last resort. release drops one owner; rc==0
 * triples return to the free list (or are freed when it is full). */
av1_buf3_t *av1_buf3_acquire(av1dec_t *d, int bufW, int bufH);
av1_buf3_t *av1_buf3_acquire_exact(av1dec_t *d, int bufW, int bufH);
void av1_buf3_release(av1dec_t *d, av1_buf3_t *b);
/* attach triple b's planes to the raw pointers + strides of ref slot i */
void av1_buf3_bind_ref(av1dec_t *d, int i, av1_buf3_t *b);
/* make d->cur/d->y_stride/d->c_stride/d->buf_h point at cur_b (raw
 * pointer resync after any role change) */
void av1_buf3_bind_cur(av1dec_t *d);

/* debug logging (provided by player when Z_DEBUG) */
#ifdef Z_DEBUG
extern void zlog_write(const char *file, int line, const char *func,
                       const char *fmt, ...);
#define AV1LOG(...) zlog_write(__FILE__, __LINE__, __func__, __VA_ARGS__)
#define AV1LOG_IF(c, ...) do { if (c) zlog_write(__FILE__, __LINE__, __func__, __VA_ARGS__); } while (0)
#else
#define AV1LOG(...) do {} while (0)
#define AV1LOG_IF(c, ...) do {} while (0)
#endif

#endif /* AV1_INTERNAL_H */
