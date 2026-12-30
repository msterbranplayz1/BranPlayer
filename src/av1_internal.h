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
    int c_h;                         /* chroma plane ROW capacity
                                      * (buf_h normally; the DFD v6
                                      * cfull triples carry chroma at
                                      * the luma dims so c_h == buf_h;
                                      * half-shape triples carry buf_h/2).
                                      * The pool's capacity test needs it:
                                      * a v6 decoder must never receive a
                                      * half-chroma triple (its native-
                                      * chroma writes would run past the
                                      * chroma plane). */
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
    /* THE ELEVENTH ROUND -- the honest P1 serialization meter:
     * p1_t_first_us = the timestamp of the node's FIRST ticket
     * handout (CAS 0->now in ff_try_p1; plain 0 from the node
     * memset). The last finisher computes the p1 phase WALL =
     * now - first and publishes it into the sample telemetry
     * (av1_bt_p1wall) -- wall/max-tile is the TRUE parallelism
     * factor (1.0 = fully parallel, N = fully serial), unlike
     * sum/max which reads ~N for equal tiles either way. The
     * field's [DECODE+] prints it as tpw=. */
    volatile int64_t p1_t_first_us;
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
    /* ---- region-gated recon (the v1.0.6 pipeline round) ----
     * rgate: this node decodes through the task-split board AND the
     * session's geometry is the v4 native lane (fit_sh==0) AND the
     * lfpipe bracket is not armed -- its RECON bands fence on the
     * ref writers' per-region filtered progress instead of waiting
     * for the whole-frame READY, and its own filter stage runs the
     * banded publisher. filt_rows: the filtered frontier (luma rows
     * [0, filt_rows) are FINAL post-LF, chroma co-site rows final
     * too; monotone; atomic release from the filter thread).
     * final_b/final_p: the plane triple that will hold the final
     * pixels, published at the LF claim (before FFN_LF) so the
     * region bind can take it while the writer is still filtering.
     * filt_h: the frame's luma height for the reader's clamp. */
    int rgate;
    volatile int filt_rows;
    int filt_h;
    av1_buf3_t *final_b;
    const uint8_t *final_p[3];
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
/* r24 -- THE WEDGE LATCH: a foundry session stopped making progress
 * (dependency-stuck node graph; no unit is running so the in-unit
 * progress watchdog has no caller).  mark() latches once per process
 * and captures the census (node states, cursor gaps, lane/LF hearts
 * -- the field log names the stuck structure in one line); wedged()
 * is the read; enabled() honors it (fresh decoders = sequential). */
void av1ff_wedge_mark(const char *who);
int  av1ff_wedged(void);
const char *av1ff_wedge_census_text(void);
/* R29: TRUE when d is the coordinator a wedge's frozen detach left
 * pinned (wedged && g_ff.co == d). av1dec_destroy must then skip
 * EVERY free: the leaked lane / LF thread still touches the
 * coordinator (chain steps, evq holds, buf3 shares) -- freeing it
 * under them is the near-NULL WRITE / wild EXEC crash class the
 * r29 chaos injection caught (WRITE 0x8, EXEC 0x4F). The decoder
 * leaks instead: bounded, once per process (the latch is once). */
int  av1ff_owner_is_frozen(av1dec_t *d);
/* region-gated recon (the v1.0.6 pipeline round): the filtered
 * frontier of the writer node `seq` (luma rows [0, r) final).
 * -1 = no fence needed (writer recycled / errored / committed).
 * 0 = not yet publishing (callers treat as "must wait"). */
int av1ff_frontier_rows(int seq);
/* The per-band publish WAKE is throttled to RGATE_WAKE_STRIDE rows:
 * the frontier store is monotone so a waking lane always sees the
 * newest value; the stride bounds the fence latency (~1-2ms of
 * filter work) while cutting the wake storm on contended boxes. */
#define RGATE_WAKE_STRIDE 128
/* region bind: the writer lookup (1 = bind the writer's published
 * final triple) */
int av1ff_writer_final(int seq, av1_buf3_t **out_final_b);
/* the LF stage plan (shared by the foundry's LF arm and the banded
 * filter driver) and the banded filter driver itself (region-gated
 * recon, the v1.0.6 pipeline round) */
void av1_lf_stage_plan(av1dec_t *d, int *dbOn, int *cdefRun,
                       int *lrRun);
void av1_lf_run_banded(av1dec_t *d, ff_node_t *n);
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
int  av1_bb_help_all(void);     /* drain the banded-LF board (rgate) */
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
int  av1ff_bind_refs_region(ff_node_t *n, av1dec_t *co);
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
/* THE PACK-DOWN (the sixteenth round): the exact-edge map family
 * (ec_shadow/ec_colsh/ec_row2 + ec_qres, ~23MB at 4K) and the
 * v3/v10 native-triple caches (v3_refresh_b, v3_dslot_b) were held
 * from a frame's decode until the INSTANCE's next frame -- under the
 * foundry's per-node rotation that banked ~50 banked instances'
 * worth of dead state (the measured 885MB buf3 + the uncounted map
 * family = the 1.7GB field report). av1ff_pack_down(d) returns all
 * three at the node's reader-free READY transition (the same
 * contract as the grid/arena/lfpack gives above); the map family
 * goes through a 2-entry exact-geometry LIFO pool (the serial
 * chain's next frame takes what the previous frame gave -- the
 * grid-pool precedent, stale-data contract identical to the
 * instance-retain behavior it replaces). Idempotent; also called at
 * ff_recycle (belt-and-suspenders) and the sync wrapup's end. */
void av1ff_pack_down(av1dec_t *d);
void av1ff_ecmap_pool_flush(void);                 /* teardown: free all */
int  av1ff_ecmap_pool_count(void);                 /* telemetry */
long av1dec_ecmaps_live_bytes(void);               /* census: family total */
long av1dec_ecmaps_live_n(void);                   /* census: instances */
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
/* r25 -- the foundry teardown's active quiesce: force-error every
 * tile (unparks the recon/replay/claim waiters on this board). */
void av1_rt_board_error_all(rt_board_t *rb);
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

/* DFD v3: is the DIRECT-SLOT live for the sub being decoded? */
#define av1_v3ds_live(_d) \
    ((_d)->v3_dslot_b && (_d)->v3_dslot_fc == (_d)->frame_counter && \
     (_d)->v3_dslot_os == (_d)->obu_seq && (_d)->v3_dslot[0])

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

    /* ---- DFD exact-edge cache, part 2: the ODD-ROW SHADOW (the
     * v1.0.6 bleed round; design in the ec_row field block of
     * av1_tile.h). One full-width buffer per plane holding every
     * ODD native row (the intra boundary rows 2y-1), direct-mapped:
     * native row R lives at shadow row R>>1. Every TU writes ALL its
     * odd rows (not just the bottom: the CORNER sample (2x-1, 2y-1)
     * and the above-right reach read INTERIOR rows of taller
     * above/above-left neighbors -- the bottom-row-only store left
     * them at the 128 alloc fill and every mixed-height partition
     * poisoned its whole downstream causal chain); each (row, col)
     * has exactly ONE owning TU, so the store is order-independent
     * (band-parallel safe, tile-column-disjoint) and no
     * slots/tags/eviction can lose a hot row (the failure mode of
     * the slot design: a 128px band of 4px-tall TUs puts 31 distinct
     * rows in flight while the 8-tall blocks still read row 7 for
     * the whole band width). Allocated with the planes when the DFD
     * lane latches; NULL = the legacy half-plane gather. */
    uint8_t *ec_shadow[3];           /* [plane]: odd-row shadow */
    int ec_sstride[3];               /* shadow row strides (bytes) */
    int ec_sh;                       /* shadow plane height (rows) */

    /* DFD exact-edge cache, the COL half (the v1.0.6 bleed final
     * round): one full-height buffer per plane holding every ODD
     * native column (the intra boundary cols 2x-1) at ALL native
     * rows (the left col read spans both parities), direct-mapped:
     * native col C lives at shadow col C>>1, row R at row R. Every
     * TU writes its ENTIRE right column; Z-order decode (TL,TR,BL,
     * BR) means the BL/BR blocks' left cols were written whole
     * parent-widths earlier and a rolling single-column cache
     * served them foreign values -- direct mapping has no such
     * class. Decoder-GLOBAL (no per-tile plumbing): tiles write
     * tile-column-disjoint positions, so band-parallel writes are
     * race-free and the per-tile ec_col scratch is gone. Allocated
     * with ec_shadow; NULL = the legacy half-plane gather. */
    uint8_t *ec_colsh[3];            /* [plane]: odd-col shadow */
    int ec_csstride[3];              /* col shadow row strides */

    /* DFD v3 (the inter-bleed final round): the EVEN-ROW plane --
     * every EVEN native row at full width, direct-mapped: native row
     * 2k lives at row2[k]. With the odd-row shadow the FULL NATIVE
     * recon is recoverable EXACTLY, per row:
     *   nat[2k][j]   = row2[k][j]
     *   nat[2k+1][j] = shadow[k][j]
     * -- what the reference refresh needs to store NATIVE-geometry
     * slots (the inter MC then runs the native kernels over the
     * true reference, making the fit lane's inter prediction
     * BIT-IDENTICAL to the native lane's and the folded output
     * bit-identical to fold(native decode); the folded-reference MC
     * of the old lane was provably walled at the reference's lost
     * intra-pair detail -- measured +-37..67 at sharp edges, and it
     * CHAINED through the reference frames across the GOP as the
     * field's bleeding patches). */
    uint8_t *ec_row2[3];             /* [plane]: even-row plane */
    int ec_r2stride[3];              /* row2 row strides (bytes) */

    /* R28: PER-DECODER LR FRAME STAGING (was the racy g_lrbuf[3]
     * global). The old global was realloc'd and stripe-written by
     * EVERY LR user with no cross-decoder coordination: the
     * thumbnail hunt's sync lr_filter_frame ran on the thumb thread
     * WHILE the live foundry's banded-board LR jobs staged their
     * stripes and copied back on the pool -- a realloc freed the
     * buffers under the pool's feet (the heap-corruption crash
     * class: the packed box-sum rubble in the field's crash logs)
     * and the two users' stripes cross-contaminated (corrupt
     * landings that persist until the next keyframe -- the seek
     * symptom). Per-decoder buffers close both by construction;
     * they ride the pack-down/destroy release with the other
     * per-instance ballast. */
    uint8_t *lrbuf[3];               /* [plane]: LrFrame staging */
    size_t lrbuf_cap_y, lrbuf_cap_c;

    /* DFD v9 (the fourteenth round -- THE CFL-EXACT RESIDUE, the
     * chroma-floor kill): one LUMA-plane-sized int8 grid, one cell
     * per FIT cell, holding the fold's rounding residue
     *     delta = s - 4*fit
     * where s is the 2x2 native box sum of the RECON (the exact sum
     * the reconstruct's exact intra fold / the pred fold-store /
     * the palette fold each compute before rounding, and the value
     * the NATIVE CfL walk (spec 7.11.5) reads as its box sum t:
     * the native walk's L = t<<1 == (fit<<3) + 2*delta EXACTLY).
     * THE PROBLEM IT KILLS: av1_predict_chroma_from_luma's v6
     * co-site walk reads ONE fit sample per chroma sample and
     * reconstructs the box sum as fit<<3 -- the fold's round-half-
     * even quantizer throws away s mod 4, so every CfL block's AC
     * input was off by alpha*(the per-box rounding) >> 6 (a +-0.5
     * level seed), and the CAUSAL CHROMA INTRA CHAIN amplified it
     * (PAETH/directional threshold flips -- the same amplification
     * class the twelfth round's shadow fix documented for luma)
     * into the measured flat ~3.5-4.2 keyframe chroma floor, the
     * last blocker between the folded lane and the no-bleed bar.
     * With the residue the v6 walk's input is bit-identical to the
     * native walk's at every cell whose luma the exact intra fold
     * produced (intra regions -- the whole keyframe); INTER cells
     * (the folded-MC tier) carry no quad sums and read delta == 0
     * (the per-frame memset) -- the documented bounded inter
     * injection, unchanged. Allocated in av1dfd_shadows_ensure iff
     * the v6/v7 geometry is armed (fit_sh && dfd_v6 && !dfd_v3 --
     * the v2/v3/v4 lanes never touch it, byte-compat by gate);
     * zeroed EVERY FRAME (av1_alloc_frame + av1ff_alloc_meta --
     * both per-frame sites, before any tile) so an inter cell can
     * never read a stale intra frame's residue. int8: delta in
     * {-2,-1,0,+1,+2} (s mod 4 in {1,3} give -1/+1, the tie gives
     * +-2). Luma-only: CfL is the only luma-coupled chroma reader. */
    int8_t *ec_qres;                 /* [luma fit cell]: fold residue */
    int ec_qres_stride;              /* residue row stride (cells) */
    int ec_qres_h;                   /* residue plane height (rows) */

    /* THE PACK-DOWN LEDGER (the sixteenth round): the exact-edge map
     * family above is ~23MB at 4K PER INSTANCE and was retained from
     * a frame's decode until the INSTANCE's next frame -- under the
     * foundry's per-node instance rotation that banked ~50 instances'
     * worth of dead maps (the uncounted half of the 1.7GB field
     * report). The pack-down returns them to a 2-entry pool at the
     * node's READY transition; these fields track the allocated bytes
     * (the census counters) and the generating geometry (the pool's
     * exact-fit take test). ab[] = the CURRENT allocation's bytes. */
    size_t ec_shadow_ab[3];          /* shadow plane allocated bytes */
    size_t ec_colsh_ab[3];           /* colsh plane allocated bytes */
    size_t ec_row2_ab[3];            /* row2 plane allocated bytes */
    size_t ec_qres_ab;               /* residue plane allocated bytes */
    size_t ecmaps_bytes;             /* the family's live total */
    int ec_geom_w, ec_geom_h;        /* mi_w/mi_h the maps were sized
                                      * for (the pool take's key) */
    int ec_geom_subx, ec_geom_suby;

    /* DFD v3: the SEF output fold scratch (a shown-existing frame
     * folds its native slot into this fit-sized triple once; see
     * dfdv3_sef_fold). DFD v4 REUSES the same triple as the
     * persistent display-fold scratch for EVERY emit (the lanes
     * never coexist; see dfdv4_fit_scratch). Lazily allocated on
     * first use; freed at destroy. */
    uint8_t *sef_fold[3];
    int sef_fstride;
    int sef_fold_alloc_w, sef_fold_alloc_h;  /* v4: scratch geometry */
    size_t sef_fold_bytes_y, sef_fold_bytes_c;/* v4: capacity ledger */

    /* DFD v3: the per-frame shared native rebuild triple. A frame's
     * refresh may target several slots (keyframes: all 8) -- rebuild
     * ONCE and share the refcounted buf3 among them (the same
     * sharing the SEF replicate uses), instead of rebuilding per
     * slot (8x the rebuild traffic on every keyframe). Tagged with
     * the frame counter so it cannot leak across frames. */
    struct av1_buf3_t *v3_refresh_b;
    int v3_refresh_fc;               /* tagged per SUB-frame: the
                                      * altref subs of one sample
                                      * refresh DIFFERENT slots with
                                      * DIFFERENT frames; sharing is
                                      * only valid within one sub. */
    int v3_refresh_os;

    /* DFD v3 DIRECT-SLOT: when a sub refreshes exactly ONE slot,
     * this pre-allocated native triple is built IN PLACE by the
     * strip writers (av1_pred_ec_strips / nec_write_recon / the v3
     * inter tail write its even AND odd rows directly) and the
     * refresh just binds it -- the end-of-frame rebuild (and the
     * row2 pass it read) never runs. NULL / stale-tag = the rebuild
     * lane. */
    struct av1_buf3_t *v3_dslot_b;
    uint8_t *v3_dslot[3];            /* the live triple's planes */
    int v3_dstride;                   /* its luma row stride */
    int v3_dslot_fc, v3_dslot_os, v3_dslot_idx;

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
    /* ---- region-gated recon (the v1.0.6 pipeline round) ----
     * rgate_on: this READER instance's recon bands fence on the
     * reference writers' filtered frontiers (set at gate-open bind
     * by the foundry when the node region-gates; 0 = the classic
     * whole-frame gate -- the foundry lanes only, never the sync
     * path). fence_seq[s]: the writer node SEQ whose frontier gates
     * slot s's reads (-1 = no fence: writer recycled/committed or
     * the slot bound from the coordinator bank). */
    int rgate_on;
    int fence_seq[AV1_NUM_REF_FRAMES];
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
/* the mfmv cell stride (32 B: 7 slot pairs + 2 dead pads), shared by
 * av1_inter.c's cell math and av1dec.c's seek-state tail -- frozen by
 * the AVX2 single-write cell layout. */
#ifndef MFMV_CELL_STRIDE
#define MFMV_CELL_STRIDE 16
#endif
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
    /* ---- DisplayFit Decode (DFD) -------------------------------
     * The display-driven pixel geometry: when the monitor-fit target
     * is EXACTLY half the coded size (4K on a 1080p monitor is the
     * field case) and the stream profile is DFD-safe (no superres,
     * no screen-content tools, 4:2:0 8-bit), the engine decodes the
     * PIXEL domain at half resolution -- planes, reference planes,
     * MC, intra, recon-add, emit all run on a half-res grid (motion
     * vectors halved with them, <=1/16-pel phase error) -- while the
     * SYMBOL domain stays full-resolution bit-exact (headers,
     * entropy, mi grid, mfmv, seeking: identical census to native).
     * Frames are self-consistent at half res (references are half
     * res); the emitted frame is (w/2, h/2) and the present fold
     * becomes 1:1. d->w/d->h/strides/buf_h/ref_w[]/ref_h[]/
     * ref_upscaled_w[] are PIXEL-domain (half when armed); fr.* and
     * the mi grid stay FULL. Latched once per session at the
     * sequence-header parse (av1dec_set_fit requests it); survives
     * av1dec_reset; foundry instances inherit from the coordinator.
     * BRAN_DFD=0 pins native (the A/B twin). */
    int fit_w, fit_h;      /* requested display-fit target */
    int fit_req;           /* request pending (latch at seq parse) */
    int fit_sh;            /* 1 = pixel domain decoding at half res */
    /* DFD v4 (the bleed-final round; THE DEFAULT): 1 = the engine
     * decodes the stream at FULL NATIVE geometry with the normative
     * in-loop filters (deblock + CDEF + LR) RUNNING -- the native
     * lane verbatim -- and only the EMIT folds the finished,
     * loop-filtered frame 2x2 (round-half-even) down to (fit_w,
     * fit_h) for the video queue. The emitted frame is therefore
     * bit-exact fold(native decode) by construction: references are
     * the FILTERED recon the encoder assumed (the v1-v3 lanes fed
     * UNFILTERED recon to inter MC -- the "+14..20 flat chroma
     * patches, growing through the GOP" the field kept reporting as
     * the color bleed; every earlier differential was normalized
     * against a no-LF reference and so never measured it).
     * v4 runs with fit_sh == 0: the whole half-res pixel machinery
     * (folded planes, quad-phase shadows, fit MC/intra/itx) stays
     * inert, and the AVX2 intra twin re-engages. Speed = the native
     * lane + one ~2-4ms emit fold (the v3 lane already paid native
     * MC + native recon; v4 trades its fit-itx savings for the
     * filters). BRAN_DFDV3=1 pins the v3 half-res lane,
     * BRAN_DFDV2=1 the older folded lane (both A/B twins +
     * kill-switches for decode-bound boxes); BRAN_DFD=0 pins fully
     * native (no emit fold). Latched once per decoder at create. */
    int dfd_v4;
    int fit_out;           /* v4 armed: decode native, emit the
                            * 2x2 display fold at (fit_w, fit_h).
                            * Latched beside fit_sh at every seq
                            * parse (av1dfd_latch_refresh); the
                            * pixel-domain flag fit_sh stays 0. */
    /* DFD v6 (the seventh field report's SPEED round; THE DEFAULT):
     * 1 = the CHROMA-NATIVE LUMA-FIT lane -- the middle ground the
     * field asked for ("the old speed, but zero color bleeding").
     * The LUMA pixel domain runs the old folded lane verbatim
     * (half-res planes, folded MC over folded refs, native-dims
     * intra + fold, full-res itx + fold-add -- the old lane's speed
     * class); the CHROMA pixel domain stays at its CODED size
     * (which under the exact-2:1 arm EQUALS the fit luma size:
     * 4:2:0 chroma of a 3840x2160 frame IS 1920x1080): native chroma
     * refs, native chroma MC with the spec chroma MVs, native
     * chroma intra (real neighbors, CfL from the fit luma), native
     * chroma itx, native chroma deblock+CDEF. The color signal is
     * therefore the native decode's own chroma (the v3 round's
     * measured walled-MC term -- MAD 37.6/max 67 chaining through
     * the GOP as flat chroma patches -- cannot occur: the chroma
     * reference chain never folds); the emit folds ONLY the chroma
     * 2x2 (round-half-even, the v4 lane's certified kernel) to the
     * ring's 4:2:0 fit chroma and passes the fit luma 1:1, so the
     * emitted triple has exactly the v4 lane's geometry. The two
     * luma-coupled chroma terms (CfL's source is the fit luma, the
     * chroma CDEF direction comes from the fit-luma census) are
     * bounded spatial-only deviations -- the v6 differential
     * quantifies them against the v4 picture (no signed bias, no
     * patch census, no GOP drift) and the battery gates them.
     * The LUMA loop filters run at FIT geometry (the v4 lesson --
     * the refs must carry the filter deltas the encoder assumed;
     * running them folded bounds the luma LF-delta instead of
     * letting it compound through the luma ref chain). Luma quality
     * is the old folded lane's documented approximation tier
     * (achromatic); luma deviations cannot read as color.
     * BRAN_DFDV4=1 pins the v4 lane (the native-exact A/B twin
     * since the tenth round); BRAN_DFDV3=1 / BRAN_DFDV2=1 the
     * history lanes,
     * BRAN_DFD=0 fully native. Latched once per decoder at create
     * (before any geometry). */
    int dfd_v6;
    /* DFD v7 (the ELEVENTH round -- THE SPEED PIN, BRAN_DFDV7=1; the
     * tenth round's decode-1080p experiment, reverted from the
     * default by the full-clip verification gate): 1 = the field's contract change taken at face value
     * ("the DisplayFit decoder needs to be decoding the 4k video at
     * 1080p on a 1080p monitor... It's supposed to cut the work the
     * decoder does, and that's how it gains speed. It shouldn't
     * decode in 4k. We can do some workarounds for no color
     * bleeding."). v7 = the v6 lane's GEOMETRY with the v2 lane's
     * LOOP-FILTER POSTURE:
     *   - LUMA reconstructs on the fit grid (the certified v2
     *     machinery: folded planes, folded MC over folded refs,
     *     exact-edge intra, full-res itx + the round-half-even
     *     fold-add) -- the luma pixel work drops to the 1920x1080
     *     rate the display actually shows;
     *   - CHROMA reconstructs at its CODED size (the v6 chain:
     *     4:2:0 chroma of 3840x2160 IS 1920x1080, the display's own
     *     chroma rate): native chroma refs, native chroma MC with
     *     the spec MVs, native chroma intra/CfL, native chroma
     *     itx -- the chroma reference chain NEVER folds, so the
     *     folded-MC compounding term (the v3 round's wall: MAD
     *     37.6/max 67 chaining through the GOP as the +14..+20
     *     flat growing patches the field reported as color bleed)
     *     cannot occur BY CONSTRUCTION. This is the "workaround
     *     for no color bleeding" the field sanctioned;
     *   - the LOOP FILTERS ARE SKIPPED on both planes (the v2
     *     posture): the seventh round's A/B kill measured the
     *     folded deblock moving the picture by only MAD 0.20 while
     *    its single-edge walkers cost 2.5-3.5x the native filter
     *     stage (the rig: v6 deblock 3118ms + cdef 4687ms vs
     *     native 1270/1350 on 120 frames) -- folded filters buy
     *     nothing and cost the speed the field is asking for.
     * Rig posture (120 sealed frames, 2-core): v2 35.5ms mean /
     * v4 60.1 / native 54.1 -- v7 lands at the v2 class (the
     * chroma-coded chain costs ~+1.7ms/frame over the folded
     * chroma, ~5%) WITH the non-compounding chroma chain.
     * Luma quality = the old folded lane's documented approximation
     * tier (achromatic); chroma = the native chain's (bounded
     * spatial-only deviations, no GOP drift). The rgate stays off
     * (fit_sh lanes never arm it) so the whole-frame gate collapses
     * with the filters (the v6 rig's 2294ms gate stage was recon
     * waiting on its own slow folded-LF -- with LF skipped the refs
     * finalize at recon completion).
     * PINS: BRAN_DFDV4=1 restores the v4 native-exact lane as the
     * picture-certified A/B twin; BRAN_DFDV6=1 the v6 folded-LF
     * lane; BRAN_DFDV3=1 / BRAN_DFDV2=1 the history lanes;
     * BRAN_DFD=0 fully native. Latched once per decoder at create
     * (before any geometry). */
    int dfd_v7;
    /* DFD v3 (the inter-bleed round; pinned by BRAN_DFDV3=1): 1 =
     * the v3 exact-inter lane -- the ref slots store the FULL NATIVE
     * reconstruction (rebuilt at refresh from the a-plane + the two
     * shadows) and the inter MC runs the native-geometry kernels
     * over them, so the fit lane's inter prediction is
     * bit-identical to the native lane's and the folded frame
     * bit-identical to fold(native decode). 0 (BRAN_DFDV2=1) pins
     * the old folded-reference lane (the A/B twin + the emergency
     * kill-switch). Latched once per decoder at create (before any
     * geometry). */
    int dfd_v3;
    /* DFD v10 (the fifteenth round -- the EXACT-INTER tier): 1 = the
     * v10 lane = v7's geometry (luma decodes on the fit grid, chroma
     * at its coded size, the whole-frame LF skip, entropy full-res
     * bit-exact) + the v3-era EXACT INTER: the reference slots hold
     * the FULL NATIVE luma reconstruction (rebuilt at refresh from
     * the ec_row2 + ec_shadow quad-phase maps, exact per sample) and
     * the LUMA inter prediction runs the native-geometry kernels
     * over them into the v3 per-thread scratch, folded ONCE per
     * block into the fit plane with the ec_qres residue written for
     * INTER cells too -- the inter recon is the EXACT fold of the
     * native recon (better than the historical v3 fold-add, which
     * carried the fold-rounding decomposition error), and the CfL
     * co-site walk reads true native box sums on EVERY frame. The
     * intra path, the chroma chain and the symbol domain are the
     * certified v7 machinery UNTOUCHED (av1_pfit keeps the v7
     * per-plane semantics: luma folds, chroma native). THE QUALITY
     * CONTRACT: the folded-MC luma tier (0.7-1.0 MAD/frame GOP-
     * accumulating, the field's "very slight color bleeding" at its
     * CfL-coupled patch sites) is ELIMINATED at the root -- the only
     * remaining deviation vs the v4 identity is the documented LF
     * delta. THE COST: the native luma MC + the quad-phase strip
     * traffic + the native slot rebuild (measured per lane in the
     * round-15 ladder); armed by the player's headroom test or
     * BRAN_DFDV10=1. dfd_v6/dfd_v7 both ride 1 (the cfull chroma +
     * the LF posture); the v10 keying is luma-only at the inter
     * sites (av1_dfd_v10_plane). */
    int dfd_v10;
    int v10_arm_pending;   /* the adaptive arm: flip dfd_v10 at the
                            * next KEY frame header (the clean slot
                            * transition; see parse_frame_header) */
    int v10_adaptive;      /* the flip came from the player's headroom
                            * test (the banner names it) */
    /* THE R16 CHROMA-DEBLOCK ARM (the sixteenth round -- the tail
     * closure): under the v10 lane the whole-frame LF skip leaves
     * exactly one residue class vs the v4 identity -- the CHROMA
     * deblock delta (the skipped 7.14 edge filter on the coded-
     * geometry chroma planes, compounding through the unfiltered
     * chroma reference chain as the +0.0003..0.0009/frame slope the
     * fifteenth round measured and the field still reported as
     * "very slight color bleeding"). The arm runs the CHROMA
     * DEBLOCK ONLY, in-chain (the filtered chroma enters the slots
     * at the pixel commit, so the reference chain carries the same
     * deltas the encoder's references carried): measured on the
     * sealed clip, the battery moves U MAD 0.41 -> 0.24, the growth
     * slope +0.0003 -> +0.0001 (flat), patches 2 -> 1, at +3.9ms
     * per 4K frame on the rig (~7% of the v10 wall; the CDEF stays
     * skipped -- the full CLF twin measured +14.5ms for U 0.17 and
     * the same residual patch, refuted as the default). The luma
     * LF stays off (av1_lf_luma_off: six rounds of field history
     * never reported luma softness, and the folded-luma filter was
     * measured as MAD 0.20 of movement at 3x cost). BRAN_NOV10DB=1
     * restores the fifteenth-round posture; BRAN_V7CLF=1 still
     * selects the full chroma LF twin for A/B. */
    int lf_clf_db;
    /* THE R17 NATIVE-LUMA DEBLOCK ARM (lf_clf_ydb): the surviving
     * tail after the chroma-deblock closure is the LUMA-LF coupling
     * through CfL's AC term -- the identity's reference slots carry
     * the POST-DEBLOCK native luma, the v10 slots carried the pre-LF
     * rebuild, and every inter frame's luma recon (predicted from
     * the slots) hands that delta to its chroma through CfL. The
     * arm deblocks the REBUILT native luma in-chain (the same lf
     * kernels + the same native mi-grid decisions the identity's
     * deblock runs -- the rebuild is bit-exact the native pre-LF
     * plane, so the deblocked output is bit-exact the identity's
     * post-deblock luma) at the filter stage, BEFORE the pixel
     * commit caches the refresh triple: the deblocked plane enters
     * the slots and the reference chain's luma delta collapses at
     * the root. The v6-era "3x cost" refutation measured the
     * FOLDED-luma filters (wrong geometry, useless); this arm
     * filters the native plane the v10 lane already rebuilt --
     * bounded cost, exact direction. Requires lf_clf_db (the
     * chroma closure is the prerequisite tier); BRAN_NOV10YDB=1
     * restores the r16 posture; CDEF and LR stay skipped. */
    int lf_clf_ydb;
    /* THE R17 CHROMA PASSTHROUGH ARM: 1 = the v6-family emit hands
     * the CODED chroma planes out zero-copy (av1dec_set_chroma_pt;
     * see dfd_chroma_pt). The player's present detects the shape by
     * out_cstride == out_ystride and converts with the cfull
     * converters (av1dec_yuv_cfull_to_*_cc) -- chroma 1:1 on the
     * display grid, no fold, no upsample. */
    int chroma_pt;
    /* the native-luma deblock WINDOW (set only inside
     * av1_loop_filter_frame's deblock block while the arm runs):
     * lf_plane returns this plane for plane 0 and lf_psh forces the
     * native coordinate scale. NULL outside the window. */
    uint8_t *lf_ydb_p;
    int      lf_ydb_stride;
    /* v3 interintra sub-mode: av1_predict_intra produces the native
     * pred into pred_buf WITHOUT the plane fold / strip writes (the
     * caller preloads the v3 scratch with it for the blend). */
    int dfd3_nostore;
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
/* DFD per-plane fold shift (the v6 lane's one-form lever).            */
/*                                                                     */
/* The lane flags are frame-global (fit_sh/dfd_v3/dfd_v6), but from     */
/* DFD v6 on the PIXEL semantics are PER PLANE: luma folds, chroma      */
/* stays native. Every per-plane fit gate in the pixel path therefore  */
/* switches on THIS helper instead of d->fit_sh, and the v3-style       */
/* "native geometry from fit-shifted metadata" sites derive their      */
/* extent shift from it:                                               */
/*                                                                     */
/*   native lane : PFT == 0 for every plane (fit_sh == 0)              */
/*   v4 lane     : fit_sh == 0 -- PFT == 0 (nothing folds)             */
/*   v3 lane     : PFT == 0 for every plane (geometry is native, the  */
/*                 v3 native-MC/ref machinery runs; the metadata is    */
/*                 still stored >>fit_sh, so the extent shift below   */
/*                 reconstructs native dims)                           */
/*   v2 lane     : PFT == fit_sh for every plane (all planes fold)    */
/*   v6 lane     : PFT == fit_sh for PLANE 0 only; 0 for chroma       */
/*                 (chroma is native at its coded size)                */
/*                                                                     */
/* and the companion form:                                             */
/*   fsx = (d->fit_sh && !av1_pfit(d, plane)) ? d->fit_sh : 0         */
/* gives the "stored-metadata shift to undo" for a plane whose         */
/* geometry is NATIVE while the lane is armed (the v3 sites' exact     */
/* formula, now also v6 chroma's).                                     */
/* ------------------------------------------------------------------ */
static inline int av1_pfit(const av1dec_t *d, int plane) {
    if (!d->fit_sh) return 0;
    if (d->dfd_v3) return 0;          /* v3: native geometry, all planes */
    if (d->dfd_v6 && plane != 0) return 0;  /* v6-family: chroma native */
    return d->fit_sh;                 /* v2 / v6-family luma: this plane folds */
}

/* DFD v10 (the fifteenth round): TRUE when THIS plane's inter
 * prediction runs at NATIVE geometry over the native-luma reference
 * slots (the exact-inter tier). Luma only -- the chroma keeps the
 * v6/v7 coded-native chain verbatim. Every v10 site in the inter
 * path keys on this (the geometry, the MV halving, the scratch dst,
 * the OBMC blend, the warp translation, the ref-clamp metadata
 * undo); the intra path and the chroma never see it. */
static inline int av1_dfd_v10_plane(const av1dec_t *d, int plane) {
    return d->fit_sh && d->dfd_v10 && plane == 0;
}

/* DFD v7 (the ELEVENTH round -- the honest middle): TRUE when the
 * loop filters must run CHROMA-ONLY on this lane. The tenth round
 * shipped v7 with the filters skipped entirely (the v2 posture) and
 * the full-clip verification gate caught what the 120-frame check
 * missed: the CHROMA reference chain without its deblock/CDEF
 * deltas COMPOUNDS through the deep GOPs exactly like the old
 * folded-chroma term, just slower (measured on the sealed clip's
 * 96-frame segment: U MAD 2.67 -> 11.16, slope +0.13 MAD/frame,
 * patches at the +12 bleed threshold, Umax 94 -- the sixth round's
 * own finding, rediscovered: "the LF-skip is the compounding
 * prediction delta the field saw as bleed"). The fix: the chroma
 * planes (which are at their CODED/native geometry under v7) run
 * the deblock + CDEF verbatim -- the v6 lane's certified native
 * chroma filter paths -- so the chroma refs carry the deltas the
 * encoder's references carried and the compounding coefficient
 * collapses to the bounded direction-source term. The LUMA plane
 * stays the accepted folded approximation tier (achromatic -- six
 * rounds of field history never once reported luma softness).
 * The luma deblock passes, the luma CDEF filter and the luma LR
 * all key on this helper; the CDEF direction search still runs
 * (the CHROMA direction derives from it) but is skipped when the
 * chroma primary strength is zero and the luma filter is off. */
static inline int av1_lf_luma_off(const av1dec_t *d) {
    return d->fit_sh && d->dfd_v7 && !d->dfd_v3;
}

/* the chroma plane's pixel-domain ROWS in the current lane: the v6
 * lane's chroma plane carries CODED chroma rows (== the fit luma
 * height); every other lane carries buf_h/2. Used by the plane
 * allocation, the pool capacity test and the emit staging. */
static inline int av1_chroma_rows(const av1dec_t *d) {
    return (d->fit_sh && d->dfd_v6 && !d->dfd_v3) ? d->buf_h
                                                   : (d->buf_h >> 1);
}
static inline int av1_chroma_stride_of(const av1dec_t *d, int luma_stride) {
    return (d->fit_sh && d->dfd_v6 && !d->dfd_v3) ? luma_stride
                                                   : (luma_stride >> 1);
}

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

/* av1_intra_ctx_t + the intra prediction entries live in av1_tile.h
 * (the tile-typed signatures need av1_tile_t, which this header
 * deliberately does not pull in). */

/* av1_tile.c */
int av1_decode_tile_group(av1dec_t *d, const uint8_t *data, int size);
/* shared with av1dec.c: run loop filter chain after all tiles */
void av1_apply_loop_filters(av1dec_t *d);
/* av1_filter.c: THE R17 NATIVE-LUMA DEBLOCK ARM (the v10 slot
 * luma's in-place deblock at the refresh-triple rebuild; see the
 * lf_clf_ydb field block). */
void av1_lf_ydb_deblock(av1dec_t *d, uint8_t *plane, int stride);
/* av1dec.c: the R17 chroma-passthrough SEF helper -- fold a native
 * slot luma to the fit geometry (the staged-SEF branch's luma half). */
int av1_dfdv10_sef_fold_pub(av1dec_t *d, const uint8_t *sp, int ss,
                            int w, int h, const uint8_t **oy, int *oys);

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
