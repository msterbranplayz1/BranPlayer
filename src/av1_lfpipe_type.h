/* av1_lfpipe_type.h -- the loop-filter pipeline state, extracted
 * from av1_filter.c so it can be instantiated PER DECODER (d->lfpipe).
 *
 * History: this was a process-global (g_lfpipe) next to a global CDEF
 * scratch (g_cdef), which is why the foundry held a GLOBAL lf_lock --
 * one frame's loop filters at a time. On a deep foundry pipeline that
 * of the session), so the state moved onto the decoder instance and
 * the lock went away. The struct is byte-identical to the global.*/
#ifndef AV1_LFPIPE_TYPE_H
#define AV1_LFPIPE_TYPE_H

#define LFPIPE_MAX_BANDS 256   /* 4096 MI rows / 16 */
#define LFPIPE_MAX_ROWS 4096

/* forward: av1dec_t is typedef'd later in av1_internal.h from the
 * struct tag av1dec_t; a tag-level forward declaration is
 * compatible with it */
struct av1dec_t;

typedef struct {
    /* frame-level state (set once per frame at the first group begin) */
    int armed;        /* pipeline active for this frame */
    int bailed;       /* later group ran split-off: claims stopped */
    int deblockOn;    /* frame wants deblock (classic gates mirrored) */
    int cdefOn;       /* frame wants CDEF (anyStr gate mirrored) */
    int lrActive;     /* LR tail needs the CdefFrame pointers */
    int sbMi;         /* MI rows per band (16 or 32) */
    int nBands;
    int nGroupTiles;  /* slots in the current group (== fullRow dim) */
    /* fullRow[i]: rows [0, fullRow[i]) are fully covered by board
     * slots [0, i). Sequential callers reach rt_help with nt < the
     * group's tile count (tiles decoded so far); rows beyond the
     * nt-prefix coverage are not claimable and not exit-blocking.
     * Pool callers always pass the full count. */
    int fullRow[65];  /* RT_MAX_TILES(64) + 1 */
    int frameId;      /* d->frame_counter at begin (stale-arm guard) */
    struct av1dec_t *d_log;  /* LFPIPE_LOG forensics only */
    /* per-band claim/done state: 0 pending, 1 claimed, 2 done */
    volatile uint8_t p0st[LFPIPE_MAX_BANDS];
    volatile uint8_t cdst[LFPIPE_MAX_BANDS];
    volatile int p1done;    /* pass1 prefix: bands [0, p1done) done */
    volatile int p1claim;   /* pass1 prefix: next band to claim */
    volatile int cdnext;    /* serialized-cdef probe cursor */
    /* foundry drain protocol. The pool/sequential
     * brackets quiesce their rt_help workers at the dispatch join,
     * so a finisher can never race an in-flight band. The foundry
     * has no join: the LF claim (bands_pending == 0) can fire while
     * another lane is still inside a claimed band of the SAME node.
     * drain: set by the finisher/abort BEFORE force-marching the
     * band states; helpers stop claiming once they see it.
     * inflight: helpers mid-band (incremented BEFORE the claim CAS,
     * decremented after the done store) -- the finisher waits for
     * zero, which orders every completed band's done/p1done store
     * ahead of its own reads. Band force-marks are CAS(0->2), so a
     * helper that slips past the drain check still either loses
     * its claim (finisher owns the band) or owns it exclusively
     * (finisher skips); the p1 remainder is claimed by CASing the
     * whole prefix tail, same exclusivity. */
    volatile int drain;
    volatile int inflight;
    /* row readiness across tile groups */
    uint8_t rowDone[LFPIPE_MAX_ROWS + 1];  /* cumulative full coverage */
    int16_t covW[LFPIPE_MAX_ROWS + 1];     /* this group's width cover */
    int cumW[LFPIPE_MAX_ROWS + 1];         /* cumulative width covered */
    int grpRowFull[LFPIPE_MAX_ROWS + 1];   /* row fully in this group */
} lfpipe_t;

#endif /* AV1_LFPIPE_TYPE_H */
