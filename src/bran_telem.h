/* bran_telem.h -- deep on-box telemetry core.
 *
 * WHY THIS EXISTS: five sessions of on-box reports ("still laggy",
 * background load, its scheduler, its turbo behavior, its memory
 * system. 's one job is to make THE USER'S BOX tell us exactly
 * where every millisecond goes, so the next kernel/pipeline change
 * is aimed at measured reality instead of a guess.
 *
 * COMPILED IN ONLY WITH -DBRAN_TELEM (the shipped player build + the
 * telem-twin gate builds). Without the define this header is EMPTY:
 * every native harness, oracle and gate binary keeps compiling and
 * linking byte-for-byte as before -- the decode path is provably
 * untouched (the telem-twin fastgate must hash-identical against the
 * plain build before any ship).
 *
 * MODEL (all counts are per PLAYBACK, reset by the player at track
 * start; all times are int64 MICROSECONDS accumulated with atomic
 * adds so lane threads never contend):
 *
 *   Stage buckets (a frame unit's wall time decomposes into):
 *     CHAIN    header parse + instance setup + CDF load   (serial)
 *     P1       entropy phase-1 (symbol decode + task log) (lanes)
 *     GATE     wall time nodes sit GATED waiting for reference
 *              writers to pixel-commit (dependency stall, NOT work)
 *     RECON    reconstruction bands (pred + MC + ITX)     (lanes)
 *     DEBLOCK  loop filter deblocking                     (lf lock)
 *     CDEF     constrained directional enhancement        (lf lock)
 *     LR       loop restoration                           (lf lock)
 *     PIX      pixel commit (slot handoff)                (pix lock)
 *     EMIT     film grain + YUV->RGB at collect           (caller)
 *     WRAP     sync-path wrapup (CDF update + ref swap)
 *
 *   Per-sample staging: every bucket is ALSO accumulated into
 *   smp_us[sample & 1023] so the player can print a per-frame
 *   stage split on the [DECODE] line and attribute worst frames.
 *   Sample slots are opened (zeroed) by the foundry submit (caller
 *   thread, before any node publishes) and read by the collector
 *   after the sample's closing event -- single-writer-per-phase via
 *   atomics, no locks.
 *
 *   Pipeline counters: node-ring occupancy histogram at submit,
 *   AV1SUBMIT_FULL backpressure count, lane busy/idle/scan time,
 *   event-queue depth max, coordinator fallbacks, task/coeff/TU
 *   counts (entropy grind evidence: symbols per second is the
 *   kernel's real speedometer).
 *
 * The PLAYER (player_win32.c) additionally samples system state
 * (GetSystemTimes / GetProcessTimes / QueryProcessCycleTime /
 * memory info) every 500ms from a low-priority thread, correlates
 * decode times against background load and effective core clock,
 * and prints the EOF report + ranked [TELEM] hints. See the 
 * README section for the full field dictionary.*/
#ifndef BRAN_TELEM_H
#define BRAN_TELEM_H

#ifdef BRAN_TELEM

#include <stdint.h>
#ifdef _WIN32
#include <windows.h>   /* QueryPerformanceCounter (idempotent; the
                        * telem build compiles decode TUs + player,
                        * all of which tolerate the include) */
#else
#include <time.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

enum {
    BT_CHAIN = 0,
    BT_P1,
    BT_GATE,
    BT_RECON,
    BT_DEBLOCK,
    BT_CDEF,
    BT_LR,
    BT_PIX,
    BT_EMIT,
    BT_WRAP,
    /* mfmv motion-field estimation (spec 7.9), split out of
 * CHAIN -- the progressive-tile-group find made this the
     * per-node serial fixed cost that multiplies with OBU count, so
     * it needs its own bucket to be watchable on-box. Appended at
     * the END so every existing stage index is unchanged. */
    BT_EST,
    BT_NSTAGES
};

#define BT_SMP_RING 1024
#define BT_LANES 8
#define BT_OCC_MAX 33   /* ring occupancy buckets 0..32 ( ring) */

typedef struct {
    /* global stage accumulators (atomic fetch_add; us) */
    volatile int64_t stg_us[BT_NSTAGES];
    volatile int64_t stg_calls[BT_NSTAGES];
    /* per-sample staging (atomic; slot opened by submit) */
    volatile int64_t smp_us[BT_SMP_RING][BT_NSTAGES];
    volatile int64_t smp_tasks[BT_SMP_RING];
    volatile int64_t smp_coeffs[BT_SMP_RING];
    volatile int64_t smp_tus[BT_SMP_RING];
    volatile int64_t smp_sym_us[BT_SMP_RING]; /* P1 wall for the
                                   * sample (same as smp_us[BT_P1]
                                   * but kept separate so fused and
                                   * split flows can be told apart
                                   * from meta) */
    volatile int64_t smp_syms[BT_SMP_RING]; /* true msac
                                   * symbol census. The old overwrite
                                   * of smp_tasks only carried the LAST
                                   * unit's count on multi-node samples
                                   * (q_and_a: nodes 1-5 -> sym= 5k on
                                   * frames whose real census is
                                   * millions); this accumulates every
                                   * unit. meta[0] reports it when set. */
    volatile int smp_ftype[BT_SMP_RING];      /* last unit's type */
    volatile int smp_tiles[BT_SMP_RING];      /* tile count (max) */
    volatile int smp_units[BT_SMP_RING];      /* frame units */
    volatile int smp_open[BT_SMP_RING];       /* slot initialized */
    /* per-sample coef/mv census (flushed once per TILE from
     * plain t-local counters -- the per-TU/per-call increments are
     * NON-atomic stores to the tile context, so the hot loops pay
     * ~1 add each, not an atomic RMW):
     *   eob = sum of eob over TUs (scan positions visited)
     *   nz  = total nonzero coefficients decoded
     *   mv  = mvstack family calls (add_ref_mv_candidate +
     *         add_tpl_ref_mv + mfmv cell projections)            */
    volatile int64_t smp_eob[BT_SMP_RING];
    volatile int64_t smp_nz[BT_SMP_RING];
    volatile int64_t smp_mv[BT_SMP_RING];
    /* per-tile P1 walls (us): sum across the sample's tiles +
     * the single longest tile. sum/max > 1 measures how much of the
     * entropy phase is tile-serialization (a t=2 stream whose two
     * tiles run back-to-back on one lane shows sum ~= 2*max; the
     * theoretical parallel floor is max). Two atomic adds per tile.
     *
     * smp_p1wall: THE HONEST WALL (the eleventh round) -- the sum of
     * the sample's per-UNIT p1 phase walls (first ticket handout to
     * last tile done; the units are chain-serialized, so the sum of
     * unit walls IS the sample's p1 wall). wall/max-tile is the true
     * parallelism factor; sum/max reads ~N for equal tiles whether
     * they ran serial or parallel, so the old tp= could not tell the
     * story. The player prints wall/max as tpw=. One add per unit
     * (the p1 last-finisher). */
    volatile int64_t smp_tp1_sum[BT_SMP_RING];
    volatile int64_t smp_tp1_max[BT_SMP_RING];
    volatile int64_t smp_p1wall[BT_SMP_RING];
    /* pipeline counters */
    volatile int64_t samples;        /* av1ff_submit calls accepted */
    volatile int64_t submit_full;    /* AV1SUBMIT_FULL backpressure */
    volatile int64_t nodes;          /* frame units submitted */
    volatile int64_t occ_hist[BT_OCC_MAX];  /* ring occupancy at submit
                                             * (0..64 live nodes) */
    volatile int64_t gate_ms_max;    /* worst single gate wait (us) */
    volatile int64_t evq_max;        /* deepest event queue */
    volatile int64_t evq_pushes;
    volatile int64_t co_fallbacks;   /* coordinator-mode transitions */
    volatile int64_t co_heals;       /* keyframe latch heals */
    volatile int64_t sync_decodes;   /* sync-path fallback units */
    volatile int64_t lf_serial_us;   /* time the GLOBAL lf_lock was
                                      * held (deblock+cdef+lr walls:
                                      * the serialization ceiling) */
    volatile int64_t lf_thread_us;  /* the dedicated LF thread's
                                      * filter_node busy wall (when the
                                      * LF thread is on, lf_serial_us
                                      * stays ~0: lanes no longer run
                                      * the filter stage inline) */
    /* per-lane accounting (lane 0 = caller) */
    volatile int64_t lane_busy_us[BT_LANES];  /* productive work */
    volatile int64_t lane_scan_us[BT_LANES];  /* workless scans */
    volatile int64_t lane_idle_us[BT_LANES];  /* semaphore sleeps */
    volatile int64_t lane_jobs[BT_LANES];     /* claimed work items */
    volatile int nlanes;
    /* totals for symbol-rate math */
    volatile int64_t tasks, coeffs, tus;
    /* decode-class + wake-protocol counters */
    volatile int64_t fused_units;    /* fused-split (inline per-tile) */
    volatile int64_t split_units;    /* task-split units */
    volatile int64_t fused1_units;   /* intrabc fused-whole units */
    volatile int64_t symbols;        /* msac symbols (both classes) */
    volatile int64_t wake_posts;     /* av1ff_wake() calls */
    volatile int64_t wake_tokens;    /* semaphore tokens posted */
} av1_bt_t;

/* single global instance, defined in av1dec.c (every full build
 * compiles av1dec.c; the player and foundry link against it) */
extern av1_bt_t g_av1_bt;

/* ---- portable monotonic clock (us) ---- */
static inline int64_t av1_bt_now_us(void) {
#ifdef _WIN32
    LARGE_INTEGER c, f;
    QueryPerformanceCounter(&c);
    QueryPerformanceFrequency(&f);
    return (int64_t)((double)c.QuadPart * 1e6 / (double)f.QuadPart);
#else
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000 + ts.tv_nsec / 1000;
#endif
}

/* accumulate one stage: global + the sample's slot */
static inline void av1_bt_add(int stg, int64_t us, int sample) {
    if (us <= 0) return;
    __sync_fetch_and_add(&g_av1_bt.stg_us[stg], us);
    __sync_fetch_and_add(&g_av1_bt.stg_calls[stg], 1);
    if (sample >= 0)
        __sync_fetch_and_add(
            &g_av1_bt.smp_us[sample & (BT_SMP_RING - 1)][stg], us);
}

/* per-sample scalar adds (tasks/coeffs/tus/units/tiles/ftype) */
static inline void av1_bt_meta(int sample, int64_t tasks,
                               int64_t coeffs, int64_t tus) {
    int k = sample & (BT_SMP_RING - 1);
    if (tasks) __sync_fetch_and_add(&g_av1_bt.smp_tasks[k], tasks);
    if (coeffs) __sync_fetch_and_add(&g_av1_bt.smp_coeffs[k], coeffs);
    if (tus) __sync_fetch_and_add(&g_av1_bt.smp_tus[k], tus);
}
/* per-TILE census flush (decode_tile exit; t-local counters
 * accumulated non-atomically on the owning lane). The mfmv half of
 * smp_mv is flushed separately from the chain step (coordinator).*/
static inline void av1_bt_census(int sample, int64_t eob, int64_t nz,
                                 int64_t mv) {
    int k = sample & (BT_SMP_RING - 1);
    if (eob > 0) __sync_fetch_and_add(&g_av1_bt.smp_eob[k], eob);
    if (nz > 0) __sync_fetch_and_add(&g_av1_bt.smp_nz[k], nz);
    if (mv > 0) __sync_fetch_and_add(&g_av1_bt.smp_mv[k], mv);
}
/* per-tile P1 wall (decode_tile exit, us). Does NOT touch
 * BT_P1 (the foundry already times the whole p1 phase at the node
 * level) -- these are the per-tile split of that same window. */
static inline void av1_bt_tilep1(int sample, int64_t us) {
    if (us <= 0) return;
    int k = sample & (BT_SMP_RING - 1);
    __sync_fetch_and_add(&g_av1_bt.smp_tp1_sum[k], us);
    /* max via CAS (tiles per sample is 1..4; contention is nil) */
    int64_t cur = g_av1_bt.smp_tp1_max[k];
    while (us > cur &&
           !__sync_bool_compare_and_swap(&g_av1_bt.smp_tp1_max[k],
                                         cur, us))
        cur = g_av1_bt.smp_tp1_max[k];
}
/* the honest p1 phase wall (us), accumulated per UNIT by the p1
 * last-finisher (ff_try_p1: now - the node's first-ticket stamp).
 * The units of one sample are chain-serialized, so the accumulated
 * sum IS the sample's p1 wall. */
static inline void av1_bt_p1wall(int sample, int64_t us) {
    if (us <= 0) return;
    int k = sample & (BT_SMP_RING - 1);
    __sync_fetch_and_add(&g_av1_bt.smp_p1wall[k], us);
}
/* msac symbol census for the sample (single writer: the p1
 * last-finisher; overwrites the census task count so [DECODE+] sym=
 * is the true symbol count in both decode classes) */
static inline void av1_bt_syms(int sample, int64_t syms) {
    int k = sample & (BT_SMP_RING - 1);
    /* ACCUMULATE per sample. The old smp_tasks overwrite kept
     * only the last unit's census on multi-node samples; the replayed
     * per-unit calls each add their node's symbols now. (smp_tasks
     * stays what av1_bt_meta fills it with; sample_get prefers the
     * dedicated accumulator below when it is nonzero.) */
    if (syms > 0) __sync_fetch_and_add(&g_av1_bt.smp_syms[k], syms);
    __sync_fetch_and_add(&g_av1_bt.symbols, syms);
}
static inline void av1_bt_unit(int sample, int tiles, int ftype) {
    int k = sample & (BT_SMP_RING - 1);
    __sync_fetch_and_add(&g_av1_bt.smp_units[k], 1);
    if (tiles > g_av1_bt.smp_tiles[k]) g_av1_bt.smp_tiles[k] = tiles;
    g_av1_bt.smp_ftype[k] = ftype;
}

/* open a sample slot (foundry submit / sync decode_frame entry;
 * single-threaded contexts, plain stores + fence) */
static inline void av1_bt_sample_open(int sample) {
    int k = sample & (BT_SMP_RING - 1);
    for (int i = 0; i < BT_NSTAGES; i++)
        g_av1_bt.smp_us[k][i] = 0;
    g_av1_bt.smp_tasks[k] = 0;
    g_av1_bt.smp_syms[k] = 0;
    g_av1_bt.smp_coeffs[k] = 0;
    g_av1_bt.smp_tus[k] = 0;
    g_av1_bt.smp_units[k] = 0;
    g_av1_bt.smp_tiles[k] = 0;
    g_av1_bt.smp_ftype[k] = 0;
    g_av1_bt.smp_eob[k] = 0;
    g_av1_bt.smp_nz[k] = 0;
    g_av1_bt.smp_mv[k] = 0;
    g_av1_bt.smp_tp1_sum[k] = 0;
    g_av1_bt.smp_tp1_max[k] = 0;
    g_av1_bt.smp_p1wall[k] = 0;
    g_av1_bt.smp_open[k] = 1;
    __sync_synchronize();
}

/* snapshot a closed sample for the player's [DECODE] line.
 * Returns 1 when the slot had data. Reader = collector thread.
 * meta widened 6 -> 12 -- [6]=eob [7]=nz [8]=mv [9]=tp1_sum(us)
 * [10]=tp1_max(us) [11]=p1 wall(us; the honest serialization
 * meter -- wall/max = tpw). Callers pass an int64_t[12] (the
 * player is the only caller, updated with it). */
static inline int av1_bt_sample_get(int sample, double *ms,
                                    int64_t *meta) {
    int k = sample & (BT_SMP_RING - 1);
    if (!g_av1_bt.smp_open[k]) return 0;
    for (int i = 0; i < BT_NSTAGES; i++)
        ms[i] = (double)g_av1_bt.smp_us[k][i] / 1000.0;
    meta[0] = g_av1_bt.smp_syms[k] ? g_av1_bt.smp_syms[k]
                                    : g_av1_bt.smp_tasks[k];
    meta[1] = g_av1_bt.smp_coeffs[k];
    meta[2] = g_av1_bt.smp_tus[k];
    meta[3] = g_av1_bt.smp_units[k];
    meta[4] = g_av1_bt.smp_tiles[k];
    meta[5] = g_av1_bt.smp_ftype[k];
    meta[6] = g_av1_bt.smp_eob[k];
    meta[7] = g_av1_bt.smp_nz[k];
    meta[8] = g_av1_bt.smp_mv[k];
    meta[9] = g_av1_bt.smp_tp1_sum[k];
    meta[10] = g_av1_bt.smp_tp1_max[k];
    meta[11] = g_av1_bt.smp_p1wall[k];
    return 1;
}

#ifdef __cplusplus
}
#endif

#endif /* BRAN_TELEM */
#endif /* BRAN_TELEM_H */
