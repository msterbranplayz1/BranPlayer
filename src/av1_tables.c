/* av1_tables.c -- normative conversion tables, AV1 spec section 9.3.
 *
 * Transcribed directly from the AV1 Bitstream & Decoding Process
 * Specification v1.0.0 with Errata 1, section 9.3 (Conversion tables)
 * and section 5.11 (syntax-adjacent tables).  Spec DATA, not code.*/
#include "av1_internal.h"
#include "av1_dequant_spec.h"

/* Mi_Width_Log2 / Mi_Height_Log2 / Num_4x4 blocks (spec 9.3) */
const int av1_mi_width_log2[AV1_BLOCK_SIZES] = {
    0, 0, 1, 1, 1, 2, 2, 2, 3, 3, 3, 4, 4, 4, 5, 5, 0, 2, 1, 3, 2, 4
};
const int av1_mi_height_log2[AV1_BLOCK_SIZES] = {
    0, 1, 0, 1, 2, 1, 2, 3, 2, 3, 4, 3, 4, 5, 4, 5, 2, 0, 3, 1, 4, 2
};
const int av1_num_4x4_wide[AV1_BLOCK_SIZES] = {
    1, 1, 2, 2, 2, 4, 4, 4, 8, 8, 8, 16, 16, 16, 32, 32, 1, 4, 2, 8, 4, 16
};
const int av1_num_4x4_high[AV1_BLOCK_SIZES] = {
    1, 2, 1, 2, 4, 2, 4, 8, 4, 8, 16, 8, 16, 32, 16, 32, 4, 1, 8, 2, 16, 4
};
const int av1_size_group[AV1_BLOCK_SIZES] = {
    0, 0, 0, 1, 1, 1, 2, 2, 2, 3, 3, 3, 3, 3, 3, 3, 0, 0, 1, 1, 2, 2
};
const int av1_max_tx_size_rect[AV1_BLOCK_SIZES] = {
    AV1_TX_4X4, AV1_TX_4X8, AV1_TX_8X4, AV1_TX_8X8,
    AV1_TX_8X16, AV1_TX_16X8, AV1_TX_16X16, AV1_TX_16X32,
    AV1_TX_32X16, AV1_TX_32X32, AV1_TX_32X64, AV1_TX_64X32,
    AV1_TX_64X64, AV1_TX_64X64, AV1_TX_64X64, AV1_TX_64X64,
    AV1_TX_4X16, AV1_TX_16X4, AV1_TX_8X32, AV1_TX_32X8,
    AV1_TX_16X64, AV1_TX_64X16
};

/* Partition_Subsize[10][BLOCK_SIZES] (spec 9.3); BLOCK_INVALID = 255 */
#define BI AV1_BLOCK_INVALID
const uint8_t av1_partition_subsize[10][AV1_BLOCK_SIZES] = {
    { AV1_BLOCK_4X4, BI, BI, AV1_BLOCK_8X8, BI, BI, AV1_BLOCK_16X16, BI, BI,
      AV1_BLOCK_32X32, BI, BI, AV1_BLOCK_64X64, BI, BI, AV1_BLOCK_128X128,
      BI, BI, BI, BI, BI, BI },
    { BI, BI, BI, AV1_BLOCK_8X4, BI, BI, AV1_BLOCK_16X8, BI, BI,
      AV1_BLOCK_32X16, BI, BI, AV1_BLOCK_64X32, BI, BI, AV1_BLOCK_128X64,
      BI, BI, BI, BI, BI, BI },
    { BI, BI, BI, AV1_BLOCK_4X8, BI, BI, AV1_BLOCK_8X16, BI, BI,
      AV1_BLOCK_16X32, BI, BI, AV1_BLOCK_32X64, BI, BI, AV1_BLOCK_64X128,
      BI, BI, BI, BI, BI, BI },
    { BI, BI, BI, AV1_BLOCK_4X4, BI, BI, AV1_BLOCK_8X8, BI, BI,
      AV1_BLOCK_16X16, BI, BI, AV1_BLOCK_32X32, BI, BI, AV1_BLOCK_64X64,
      BI, BI, BI, BI, BI, BI },
    { BI, BI, BI, AV1_BLOCK_8X4, BI, BI, AV1_BLOCK_16X8, BI, BI,
      AV1_BLOCK_32X16, BI, BI, AV1_BLOCK_64X32, BI, BI, AV1_BLOCK_128X64,
      BI, BI, BI, BI, BI, BI },
    { BI, BI, BI, AV1_BLOCK_8X4, BI, BI, AV1_BLOCK_16X8, BI, BI,
      AV1_BLOCK_32X16, BI, BI, AV1_BLOCK_64X32, BI, BI, AV1_BLOCK_128X64,
      BI, BI, BI, BI, BI, BI },
    { BI, BI, BI, AV1_BLOCK_4X8, BI, BI, AV1_BLOCK_8X16, BI, BI,
      AV1_BLOCK_16X32, BI, BI, AV1_BLOCK_32X64, BI, BI, AV1_BLOCK_64X128,
      BI, BI, BI, BI, BI, BI },
    { BI, BI, BI, AV1_BLOCK_4X8, BI, BI, AV1_BLOCK_8X16, BI, BI,
      AV1_BLOCK_16X32, BI, BI, AV1_BLOCK_32X64, BI, BI, AV1_BLOCK_64X128,
      BI, BI, BI, BI, BI, BI },
    { BI, BI, BI, BI, BI, BI, AV1_BLOCK_16X4, BI, BI, AV1_BLOCK_32X8, BI, BI,
      AV1_BLOCK_64X16, BI, BI, BI, BI, BI, BI, BI, BI, BI },
    { BI, BI, BI, BI, BI, BI, AV1_BLOCK_4X16, BI, BI, AV1_BLOCK_8X32, BI, BI,
      AV1_BLOCK_16X64, BI, BI, BI, BI, BI, BI, BI, BI, BI }
};
#undef BI

/* Subsampled_Size[ BLOCK_SIZES ][ 2 ][ 2 ] (spec 5.11.38) */
#define BS(x) ((uint8_t)(x))
const uint8_t av1_subsampled_size[AV1_BLOCK_SIZES][2][2] = {
    { { BS(AV1_BLOCK_4X4),  BS(AV1_BLOCK_4X4)  },
      { BS(AV1_BLOCK_4X4),  BS(AV1_BLOCK_4X4)  } },
    { { BS(AV1_BLOCK_4X8),  BS(AV1_BLOCK_4X4)  },
      { BS(AV1_BLOCK_INVALID), BS(AV1_BLOCK_4X4) } },
    { { BS(AV1_BLOCK_8X4),  BS(AV1_BLOCK_INVALID) },
      { BS(AV1_BLOCK_4X4),  BS(AV1_BLOCK_4X4)  } },
    { { BS(AV1_BLOCK_8X8),  BS(AV1_BLOCK_8X4)  },
      { BS(AV1_BLOCK_4X8),  BS(AV1_BLOCK_4X4)  } },
    { { BS(AV1_BLOCK_8X16), BS(AV1_BLOCK_8X8)  },
      { BS(AV1_BLOCK_INVALID), BS(AV1_BLOCK_4X8) } },
    { { BS(AV1_BLOCK_16X8), BS(AV1_BLOCK_INVALID) },
      { BS(AV1_BLOCK_8X8),  BS(AV1_BLOCK_8X4)  } },
    { { BS(AV1_BLOCK_16X16), BS(AV1_BLOCK_16X8) },
      { BS(AV1_BLOCK_8X16), BS(AV1_BLOCK_8X8)  } },
    { { BS(AV1_BLOCK_16X32), BS(AV1_BLOCK_16X16) },
      { BS(AV1_BLOCK_INVALID), BS(AV1_BLOCK_8X16) } },
    { { BS(AV1_BLOCK_32X16), BS(AV1_BLOCK_INVALID) },
      { BS(AV1_BLOCK_16X16), BS(AV1_BLOCK_16X8) } },
    { { BS(AV1_BLOCK_32X32), BS(AV1_BLOCK_32X16) },
      { BS(AV1_BLOCK_16X32), BS(AV1_BLOCK_16X16) } },
    { { BS(AV1_BLOCK_32X64), BS(AV1_BLOCK_32X32) },
      { BS(AV1_BLOCK_INVALID), BS(AV1_BLOCK_16X32) } },
    { { BS(AV1_BLOCK_64X32), BS(AV1_BLOCK_INVALID) },
      { BS(AV1_BLOCK_32X32), BS(AV1_BLOCK_32X16) } },
    { { BS(AV1_BLOCK_64X64), BS(AV1_BLOCK_64X32) },
      { BS(AV1_BLOCK_32X64), BS(AV1_BLOCK_32X32) } },
    { { BS(AV1_BLOCK_64X128), BS(AV1_BLOCK_64X64) },
      { BS(AV1_BLOCK_INVALID), BS(AV1_BLOCK_32X64) } },
    { { BS(AV1_BLOCK_128X64), BS(AV1_BLOCK_INVALID) },
      { BS(AV1_BLOCK_64X64), BS(AV1_BLOCK_64X32) } },
    { { BS(AV1_BLOCK_128X128), BS(AV1_BLOCK_128X64) },
      { BS(AV1_BLOCK_64X128), BS(AV1_BLOCK_64X64) } },
    { { BS(AV1_BLOCK_4X16), BS(AV1_BLOCK_4X8) },
      { BS(AV1_BLOCK_INVALID), BS(AV1_BLOCK_4X8) } },
    { { BS(AV1_BLOCK_16X4), BS(AV1_BLOCK_INVALID) },
      { BS(AV1_BLOCK_8X4),  BS(AV1_BLOCK_8X4)  } },
    { { BS(AV1_BLOCK_8X32), BS(AV1_BLOCK_8X16) },
      { BS(AV1_BLOCK_INVALID), BS(AV1_BLOCK_4X16) } },
    { { BS(AV1_BLOCK_32X8), BS(AV1_BLOCK_INVALID) },
      { BS(AV1_BLOCK_16X8), BS(AV1_BLOCK_16X4) } },
    { { BS(AV1_BLOCK_16X64), BS(AV1_BLOCK_16X32) },
      { BS(AV1_BLOCK_INVALID), BS(AV1_BLOCK_8X32) } },
    { { BS(AV1_BLOCK_64X16), BS(AV1_BLOCK_INVALID) },
      { BS(AV1_BLOCK_32X16), BS(AV1_BLOCK_32X8) } }
};

const uint8_t av1_split_tx_size[AV1_TX_SIZES_ALL] = {
    AV1_TX_4X4, AV1_TX_4X4, AV1_TX_8X8, AV1_TX_16X16, AV1_TX_32X32,
    AV1_TX_4X4, AV1_TX_4X4, AV1_TX_8X8, AV1_TX_8X8, AV1_TX_16X16,
    AV1_TX_16X16, AV1_TX_32X32, AV1_TX_32X32, AV1_TX_4X8, AV1_TX_8X4,
    AV1_TX_8X16, AV1_TX_16X8, AV1_TX_16X32, AV1_TX_32X16
};

const int av1_tx_width[AV1_TX_SIZES_ALL] = {
    4, 8, 16, 32, 64, 4, 8, 8, 16, 16, 32, 32, 64, 4, 16, 8, 32, 16, 64
};
const int av1_tx_height[AV1_TX_SIZES_ALL] = {
    4, 8, 16, 32, 64, 8, 4, 16, 8, 32, 16, 64, 32, 16, 4, 32, 8, 64, 16
};
const int av1_tx_width_log2[AV1_TX_SIZES_ALL] = {
    2, 3, 4, 5, 6, 2, 3, 3, 4, 4, 5, 5, 6, 2, 4, 3, 5, 4, 6
};
const int av1_tx_height_log2[AV1_TX_SIZES_ALL] = {
    2, 3, 4, 5, 6, 3, 2, 4, 3, 5, 4, 6, 5, 4, 2, 5, 3, 6, 4
};
const uint8_t av1_tx_size_sqr[AV1_TX_SIZES_ALL] = {
    AV1_TX_4X4, AV1_TX_8X8, AV1_TX_16X16, AV1_TX_32X32, AV1_TX_64X64,
    AV1_TX_4X4, AV1_TX_4X4, AV1_TX_8X8, AV1_TX_8X8, AV1_TX_16X16,
    AV1_TX_16X16, AV1_TX_32X32, AV1_TX_32X32, AV1_TX_4X4, AV1_TX_4X4,
    AV1_TX_8X8, AV1_TX_8X8, AV1_TX_16X16, AV1_TX_16X16
};
const uint8_t av1_tx_size_sqr_up[AV1_TX_SIZES_ALL] = {
    AV1_TX_4X4, AV1_TX_8X8, AV1_TX_16X16, AV1_TX_32X32, AV1_TX_64X64,
    AV1_TX_8X8, AV1_TX_8X8, AV1_TX_16X16, AV1_TX_16X16, AV1_TX_32X32,
    AV1_TX_32X32, AV1_TX_64X64, AV1_TX_64X64, AV1_TX_16X16, AV1_TX_16X16,
    AV1_TX_32X32, AV1_TX_32X32, AV1_TX_64X64, AV1_TX_64X64
};
const uint8_t av1_adjusted_tx_size[AV1_TX_SIZES_ALL] = {
    AV1_TX_4X4, AV1_TX_8X8, AV1_TX_16X16, AV1_TX_32X32, AV1_TX_32X32,
    AV1_TX_4X8, AV1_TX_8X4, AV1_TX_8X16, AV1_TX_16X8, AV1_TX_16X32,
    AV1_TX_32X16, AV1_TX_32X32, AV1_TX_32X32, AV1_TX_4X16, AV1_TX_16X4,
    AV1_TX_8X32, AV1_TX_32X8, AV1_TX_16X32, AV1_TX_32X16
};

/* Max_Tx_Depth (spec 5.11.15) */
const int av1_max_tx_depth[AV1_BLOCK_SIZES] = {
    0, 1, 1, 1, 2, 2, 2, 3, 3, 3, 4, 4, 4, 4, 4, 4, 2, 2, 3, 3, 4, 4
};

/* Mode_To_Txfm (spec 9.3) */
const uint8_t av1_mode_to_txfm[AV1_UV_INTRA_MODES] = {
    AV1_DCT_DCT,    /* DC_PRED */
    AV1_ADST_DCT,   /* V_PRED */
    AV1_DCT_ADST,   /* H_PRED */
    AV1_DCT_DCT,    /* D45_PRED */
    AV1_ADST_ADST,  /* D135_PRED */
    AV1_ADST_DCT,   /* D113_PRED */
    AV1_DCT_ADST,   /* D157_PRED */
    AV1_DCT_ADST,   /* D203_PRED */
    AV1_ADST_DCT,   /* D67_PRED */
    AV1_ADST_ADST,  /* SMOOTH_PRED */
    AV1_ADST_DCT,   /* SMOOTH_V_PRED */
    AV1_DCT_ADST,   /* SMOOTH_H_PRED */
    AV1_ADST_ADST,  /* PAETH_PRED */
    AV1_DCT_DCT     /* UV_CFL_PRED */
};

const uint8_t av1_tx_type_in_set_intra[3][AV1_TX_TYPES] = {
    { 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 },
    { 1, 1, 1, 1, 0, 0, 0, 0, 0, 1, 1, 1, 0, 0, 0, 0 },
    { 1, 1, 1, 1, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0 }
};
const uint8_t av1_tx_type_in_set_inter[4][AV1_TX_TYPES] = {
    { 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 },
    { 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1 },
    { 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0 },
    { 1, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0 }
};
const uint8_t av1_tx_type_intra_inv_set1[7] = {
    AV1_IDTX, AV1_DCT_DCT, AV1_V_DCT, AV1_H_DCT, AV1_ADST_ADST,
    AV1_ADST_DCT, AV1_DCT_ADST
};
const uint8_t av1_tx_type_intra_inv_set2[5] = {
    AV1_IDTX, AV1_DCT_DCT, AV1_ADST_ADST, AV1_ADST_DCT, AV1_DCT_ADST
};
const uint8_t av1_tx_type_inter_inv_set1[16] = {
    AV1_IDTX, AV1_V_DCT, AV1_H_DCT, AV1_V_ADST, AV1_H_ADST, AV1_V_FLIPADST,
    AV1_H_FLIPADST, AV1_DCT_DCT, AV1_ADST_DCT, AV1_DCT_ADST,
    AV1_FLIPADST_DCT, AV1_DCT_FLIPADST, AV1_ADST_ADST, AV1_FLIPADST_FLIPADST,
    AV1_ADST_FLIPADST, AV1_FLIPADST_ADST
};
const uint8_t av1_tx_type_inter_inv_set2[12] = {
    AV1_IDTX, AV1_V_DCT, AV1_H_DCT, AV1_DCT_DCT, AV1_ADST_DCT, AV1_DCT_ADST,
    AV1_FLIPADST_DCT, AV1_DCT_FLIPADST, AV1_ADST_ADST, AV1_FLIPADST_FLIPADST,
    AV1_ADST_FLIPADST, AV1_FLIPADST_ADST
};
const uint8_t av1_tx_type_inter_inv_set3[2] = { AV1_IDTX, AV1_DCT_DCT };

const int av1_mode_to_angle[AV1_INTRA_MODES] = {
    0, 90, 180, 45, 135, 113, 157, 203, 67, 0, 0, 0, 0
};

/* Dr_Intra_Derivative[90] (spec 9.3) */
const int16_t av1_dr_intra_derivative[90] = {
    0, 0, 0, 1023, 0, 0, 547, 0, 0, 372, 0, 0, 0, 0, 273,
    0, 0, 215, 0, 0, 178, 0, 0, 151, 0, 0, 132, 0, 0, 116,
    0, 0, 102, 0, 0, 0, 90, 0, 0, 80, 0, 0, 71, 0, 0, 64,
    0, 0, 57, 0, 0, 51, 0, 0, 45, 0, 0, 0, 40, 0, 0, 35,
    0, 0, 31, 0, 0, 27, 0, 0, 23, 0, 0, 19, 0, 0, 15,
    0, 0, 0, 0, 11, 0, 0, 7, 0, 0, 3, 0, 0
};

/* Sig_Ref_Diff_Offset[3][5][2] (spec 8.3.2) */
const int8_t av1_sig_ref_diff_offset[3][AV1_SIG_REF_DIFF_OFFSET_NUM][2] = {
    { { 0, 1 }, { 1, 0 }, { 1, 1 }, { 0, 2 }, { 2, 0 } },
    { { 0, 1 }, { 1, 0 }, { 0, 2 }, { 0, 3 }, { 0, 4 } },
    { { 0, 1 }, { 1, 0 }, { 2, 0 }, { 3, 0 }, { 4, 0 } }
};
/* Mag_Ref_Offset_With_Tx_Class[3][3][2] (spec 8.3.2) */
const int8_t av1_mag_ref_offset[3][3][2] = {
    { { 0, 1 }, { 1, 0 }, { 1, 1 } },
    { { 0, 1 }, { 1, 0 }, { 0, 2 } },
    { { 0, 1 }, { 1, 0 }, { 2, 0 } }
};

const int av1_filter_intra_mode_to_intra_dir[AV1_INTRA_FILTER_MODES] = {
    AV1_DC_PRED, AV1_V_PRED, AV1_H_PRED, AV1_D157_PRED, AV1_DC_PRED
};

/* Intra_Filter_Taps[5][8][7] (spec 9.3) */
const int16_t av1_intra_filter_taps[AV1_INTRA_FILTER_MODES][8][7] = {
    { { -6, 10, 0, 0, 0, 12, 0 },
      { -5, 2, 10, 0, 0, 9, 0 },
      { -3, 1, 1, 10, 0, 7, 0 },
      { -3, 1, 1, 2, 10, 5, 0 },
      { -4, 6, 0, 0, 0, 2, 12 },
      { -3, 2, 6, 0, 0, 2, 9 },
      { -3, 2, 2, 6, 0, 2, 7 },
      { -3, 1, 2, 2, 6, 3, 5 } },
    { { -10, 16, 0, 0, 0, 10, 0 },
      { -6, 0, 16, 0, 0, 6, 0 },
      { -4, 0, 0, 16, 0, 4, 0 },
      { -2, 0, 0, 0, 16, 2, 0 },
      { -10, 16, 0, 0, 0, 0, 10 },
      { -6, 0, 16, 0, 0, 0, 6 },
      { -4, 0, 0, 16, 0, 0, 4 },
      { -2, 0, 0, 0, 16, 0, 2 } },
    { { -8, 8, 0, 0, 0, 16, 0 },
      { -8, 0, 8, 0, 0, 16, 0 },
      { -8, 0, 0, 8, 0, 16, 0 },
      { -8, 0, 0, 0, 8, 16, 0 },
      { -4, 4, 0, 0, 0, 0, 16 },
      { -4, 0, 4, 0, 0, 0, 16 },
      { -4, 0, 0, 4, 0, 0, 16 },
      { -4, 0, 0, 0, 4, 0, 16 } },
    { { -2, 8, 0, 0, 0, 10, 0 },
      { -1, 3, 8, 0, 0, 6, 0 },
      { -1, 2, 3, 8, 0, 4, 0 },
      { 0, 1, 2, 3, 8, 2, 0 },
      { -1, 4, 0, 0, 0, 3, 10 },
      { -1, 3, 4, 0, 0, 4, 6 },
      { -1, 2, 3, 4, 0, 4, 4 },
      { -1, 2, 2, 3, 4, 3, 3 } },
    { { -12, 14, 0, 0, 0, 14, 0 },
      { -10, 0, 14, 0, 0, 12, 0 },
      { -9, 0, 0, 14, 0, 11, 0 },
      { -8, 0, 0, 0, 14, 10, 0 },
      { -10, 12, 0, 0, 0, 0, 14 },
      { -9, 1, 12, 0, 0, 0, 12 },
      { -8, 0, 0, 12, 0, 1, 11 },
      { -7, 0, 0, 1, 12, 1, 9 } }
};

/* Intra_Edge_Kernel[3][5] (spec 7.11.2.12) */
const int av1_intra_edge_kernel[3][5] = {
    { 0, 4, 8, 4, 0 },
    { 0, 5, 6, 5, 0 },
    { 2, 4, 4, 4, 2 }
};

/* Smooth weights (spec 9.3) */
const int av1_sm_weights_4[4]  = { 255, 149, 85, 64 };
const int av1_sm_weights_8[8]  = { 255, 197, 146, 105, 73, 50, 37, 32 };
const int av1_sm_weights_16[16] = { 255, 225, 196, 170, 145, 123, 102, 84,
                                     68, 54, 43, 33, 26, 20, 17, 16 };
const int av1_sm_weights_32[32] = { 255, 240, 225, 210, 196, 182, 169, 157,
                                     145, 133, 122, 111, 101, 92, 83, 74,
                                     66, 59, 52, 45, 39, 34, 29, 25, 21, 17,
                                     14, 12, 10, 9, 8, 8 };
/* Ii_Weights_1d (spec 7.11.3.13: intra mode variant mask for interintra
 * blending; MAX_SB_SIZE = 128 entries; extracted from the spec text,
 * programmatically re-verified value-by-value) */
const int av1_ii_weights_1d[128] = {
    60, 58, 56, 54, 52, 50, 48, 47, 45, 44, 42, 41, 39, 38, 37, 35,
    34, 33, 32, 31, 30, 29, 28, 27, 26, 25, 24, 23, 22, 22, 21, 20,
    19, 19, 18, 18, 17, 16, 16, 15, 15, 14, 14, 13, 13, 12, 12, 12,
    11, 11, 10, 10, 10, 9, 9, 9, 8, 8, 8, 8, 7, 7, 7, 7,
    6, 6, 6, 6, 6, 5, 5, 5, 5, 5, 4, 4, 4, 4, 4, 4,
    4, 4, 3, 3, 3, 3, 3, 3, 3, 3, 3, 2, 2, 2, 2, 2,
    2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 1, 1, 1, 1, 1, 1,
    1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
};

const int av1_sm_weights_64[64] = {
    255, 248, 240, 233, 225, 218, 210, 203, 196, 189, 182, 176, 169, 163,
    156, 150, 144, 138, 133, 127, 121, 116, 111, 106, 101, 96, 91, 86, 82,
    77, 73, 69, 65, 61, 57, 54, 50, 47, 44, 41, 38, 35, 32, 29, 27, 25, 22,
    20, 18, 16, 15, 13, 12, 10, 9, 8, 7, 6, 6, 5, 5, 4, 4, 4
};

const int av1_palette_color_context[9] = { -1, -1, 0, -1, -1, 4, 3, 2, 1 };
const int av1_palette_color_hash_mult[AV1_PALETTE_NUM_NEIGHBORS] = { 1, 2, 2 };

/* Segmentation feature tables (spec 5.9.14) */
const int av1_seg_feature_bits[AV1_SEG_LVL_MAX]  = { 8, 6, 6, 6, 6, 3, 0, 0 };
const int av1_seg_feature_signed[AV1_SEG_LVL_MAX] = { 1, 1, 1, 1, 1, 0, 0, 0 };
const int av1_seg_feature_max[AV1_SEG_LVL_MAX] = {
    255, AV1_MAX_LOOP_FILTER, AV1_MAX_LOOP_FILTER, AV1_MAX_LOOP_FILTER,
    AV1_MAX_LOOP_FILTER, 7, 0, 0
};

const int av1_intra_mode_context[AV1_INTRA_MODES] = {
    0, 1, 2, 3, 4, 4, 4, 4, 3, 0, 1, 2, 0
};

const uint8_t av1_transform_row_shift[AV1_TX_SIZES_ALL] = {
    0, 1, 2, 2, 2, 0, 0, 1, 1, 1, 1, 1, 1, 1, 1, 2, 2, 2, 2
};

const uint8_t av1_wedge_bits[AV1_BLOCK_SIZES] = {
    0, 0, 0, 4, 4, 4, 4, 4, 4, 4, 0, 0, 0, 0, 0, 0, 0, 0, 4, 4, 0, 0
};

/* Dequant accessors using the transcribed spec lookup tables
 * (spec 7.12.2: dc_q / ac_q). */
int av1_dc_q(int b, int bitdepth) {
    int bd = av1_clip((bitdepth - 8) >> 1, 0, 2);
    return av1_dc_qlookup[bd][av1_clip(b, 0, 255)];
}
int av1_ac_q(int b, int bitdepth) {
    int bd = av1_clip((bitdepth - 8) >> 1, 0, 2);
    return av1_ac_qlookup[bd][av1_clip(b, 0, 255)];
}

void av1_tables_init(void) { /* nothing dynamic; tables are const */ }
