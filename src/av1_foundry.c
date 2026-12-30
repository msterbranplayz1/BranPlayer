/* av1_foundry.c -- "Frame Foundry": the multi-frame decode pipeline.
 *
 * ARCHITECTURE (clean-room, no derived code):
 *
 * decoded ONE frame at a time: the caller blocked while a
 *   barrier-synced tile pool ran entropy+recon fused, then loop
 *   filters ran sequentially on the calling thread, then wrapup, then
 *   the next frame. On a 2-tile 1080p stream that is 2 lanes of tile
 *   work on a 6-core box, a fully serial filter tail, and zero
 * overlap between consecutive frames -- the on-box log measured
 *   45.9 ms/frame average (21.8 fps effective vs the 25 fps budget),
 *   38% of samples missing even a 30 fps cadence.
 *
 *   The foundry replaces the EXECUTION MODEL, not the kernel: every
 *   bit-level stage (header parse, symbol decode, task-log replay,
 *   loop filters, wrapup math, grain/RGB output) is the same code,
 *   but it now runs as a dependency-driven pipeline over per-frame
 *   instances:
 *
 *     chain (serial, decode order)          lanes (parallel)
 *     ----------------------------          ------------------------
 *     header parse (co slot bank)           phase-1 tiles of the
 *     instance setup + CDF init             chain frame
 *     metadata commit  --------------------> recon bands of every
 *                                            in-flight frame
 *                                            loop filters
 *                                            pixel commit (chained)
 *
 *   The entropy chain is inherently serial: every frame header reads
 *   all 8 reference slots' order hints (find_latest/nearest), so
 *   frame j+1's header can only parse after frame j's metadata
 *   commit. Everything else overlaps: phase 1 of frame j runs while
 *   bands of frame j-1 drain; frame j's loop filters overlap frame
 *   j+1's entropy; a K-tile stream gets band-level parallelism on
 *   every lane regardless of the tile count.
 *
 *   Correctness invariants (all twin-gated):
 *     - metadata commits happen in decode order (chain cursor)
 *     - pixel commits happen in decode order (pix cursor)
 *     - a frame's recon bands start only after its reference slots'
 *       final pixels exist (gate nodes at FFN_FILTERED)
 *     - plane bindings are acquired at gate-open (post-CDEF cur_b is
 *       final) and released at node recycle (buf3 refcounts)
 *     - output events are pushed and emitted in decode order
 * - the sync path is preserved verbatim (BRAN_FOUNDRY=0)*/
#ifndef _GNU_SOURCE
#define _GNU_SOURCE   /* r25: pthread_tryjoin_np (the bounded join) --
                         * before ANY glibc header */
#endif
#include "av1_internal.h"
#include "av1_profile.h"

#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#ifdef _WIN32
#include <windows.h>
#else
/* _GNU_SOURCE was defined at the top of the file (before the first
 * glibc header) for pthread_tryjoin_np */
#include <pthread.h>
#include <semaphore.h>
#include <sched.h>
#endif

/* ---- portable thread/semaphore shims (same contracts as the 
 * tile pool's: semaphores double as memory barriers) ---- */
#ifdef _WIN32
typedef HANDLE ff_th_t;
typedef HANDLE ff_sem_t;
static int ff_thread_create(ff_th_t *t, DWORD (WINAPI *fn)(LPVOID),
                            LPVOID arg) {
    *t = CreateThread(NULL, 0, fn, arg, 0, NULL);
    return *t ? 0 : -1;
}
static void ff_thread_join(ff_th_t t) {
    WaitForSingleObject(t, INFINITE);
    CloseHandle(t);
}
static void ff_sem_init(ff_sem_t *s) {
    *s = CreateSemaphore(NULL, 0, 1 << 30, NULL);
}
static void ff_sem_post(ff_sem_t *s) { ReleaseSemaphore(*s, 1, NULL); }
static void ff_sem_wait(ff_sem_t *s) { WaitForSingleObject(*s, INFINITE); }
static void ff_sem_destroy(ff_sem_t *s) { CloseHandle(*s); }
#else
typedef pthread_t ff_th_t;
typedef sem_t ff_sem_t;
static int ff_thread_create(ff_th_t *t, void *(*fn)(void *), void *arg) {
    return pthread_create(t, NULL, fn, arg);
}
static void ff_thread_join(ff_th_t t) { pthread_join(t, NULL); }
static void ff_sem_init(ff_sem_t *s) { sem_init(s, 0, 0); }
static void ff_sem_post(ff_sem_t *s) { sem_post(s); }
static void ff_sem_wait(ff_sem_t *s) { sem_wait(s); }
static void ff_sem_destroy(ff_sem_t *s) { sem_destroy(s); }
#endif

static void ff_yield(void) {
#ifdef _WIN32
    SwitchToThread();
#else
    /* FIX: this was `ff_yield();` -- a SELF-RECURSIVE tail call
     * the compiler folds into `jmp self`. Any POSIX caller that hit
     * backpressure (the submit wait, the evq-full spin) hung there
 * forever: the foundry battery's "~1 nondeterministic
     * failure per run, random stream" was exactly this, armed by
     * scheduling-dependent backpressure. sched_yield is what the
     * Win32 branch (SwitchToThread) always meant. */
    sched_yield();
#endif
}

/* =================================================================== */
/* FOUNDRY LIFE LOCK + owner scoping */
/*                                                                     */
/* ROOT CAUSE this closes (the / "layout lottery" */
/* crash class -- ACCESS_VIOLATION WRITE in rt_board_begin via a       */
/* stale n->inst): every av1dec_create calls av1ff_set_owner(d,1),     */
/* and the old set_owner(1) did an UNCONDITIONAL memset(&g_ff) with    */
/* no lock and no ownership check. Any second create while another     */
/* decoder still owned the foundry (open/resync overlap, a join        */
/* hole, any future caller) wiped nodes/cursors/inst under the live    */
/* lanes; the old owner kept a STALE ff_owner=1, and its later         */
/* destroy ran the teardown loop on the NEW session's instances        */
/* (g_ff.inst_init[k]==1) -- freeing instances that lanes were         */
/* actively decoding. n->inst then pointed into freed heap, every      */
/* guard passed (garbage != NULL), and the next chain duty wrote      */
/* through d->rtboard->nPublished into the void.                       */
/*                                                                     */
/* The fix is a class kill:                                           */
/*   1. A life lock (sleeping, so a teardown's lane-join never         */
/*      burns a core) serializes ALL owner transitions against        */
/*      submit / collect / pretouch / ff_inst_for.                     */
/*   2. set_owner(0) only tears down when g_ff.co == d -- a stale      */
/*      owner can never destroy a session it does not own.            */
/*   3. set_owner(1) that finds a foreign live session performs the   */
/*      full orphan teardown (join + instance release + pool          */
/*      flushes) BEFORE the memset -- never wipes under live lanes.    */
/*   4. submit refuses decoders that are not the current owner.        */
/*   5. Z_DEBUG builds gain BRAN_FF_TORTURE (widens every race         */
/*      window to ~2ms so the swap battery catches the class          */
/*      deterministically) and a poison registry of destroyed          */
/*      av1dec_t pointers -- a stale pointer reaching the decode      */
/*      path logs and exits with 0xE1 instead of a wild write.        */
/* Decode output is untouched: no codec semantics change anywhere.    */
/* =================================================================== */
#ifdef FF_NO_LIFELOCK   /* negative-control builds: torture + canaries
                         * armed, serialization OFF -- the battery MUST
 * trap in this configuration ( proof) */
static void ff_life_enter(void) {}
static void ff_life_leave(void) {}
#ifdef _WIN32
static void ff_tort_ms(int ms) { Sleep(ms); }
#else
static void ff_tort_ms(int ms) {
    struct timespec t = { 0, (long)ms * 1000000L };
    nanosleep(&t, NULL);
}
#endif
#elif defined(_WIN32)
static SRWLOCK g_life_lock = SRWLOCK_INIT;
static void ff_life_enter(void) { AcquireSRWLockExclusive(&g_life_lock); }
static void ff_life_leave(void) { ReleaseSRWLockExclusive(&g_life_lock); }
static void ff_tort_ms(int ms) { Sleep(ms); }
#else
static pthread_mutex_t g_life_lock = PTHREAD_MUTEX_INITIALIZER;
static void ff_life_enter(void) { pthread_mutex_lock(&g_life_lock); }
static void ff_life_leave(void) { pthread_mutex_unlock(&g_life_lock); }
static void ff_tort_ms(int ms) {
    struct timespec t = { 0, (long)ms * 1000000L };
    nanosleep(&t, NULL);
}
#endif
/* fwd (defined below with the atomics) */
static void ff_lock(volatile int *l);
static void ff_unlock(volatile int *l);

#ifdef Z_DEBUG
static int ff_torture = -1;
static void ff_torture_tick(void) {
    if (ff_torture < 0)
        ff_torture = getenv("BRAN_FF_TORTURE") ? 1 : 0;
    if (ff_torture) ff_tort_ms(2);
}
/* poison registry: last 64 destroyed av1dec_t pointers */
#define FF_POISON_N 64
static void *g_ff_poison[FF_POISON_N];
static volatile int g_ff_poison_lock;
static volatile int g_ff_poison_n;
void av1ff_poison_note(void *p) {
    if (!p) return;
    ff_lock(&g_ff_poison_lock);
    g_ff_poison[g_ff_poison_n & (FF_POISON_N - 1)] = p;
    g_ff_poison_n++;
    ff_unlock(&g_ff_poison_lock);
}
int av1ff_poison_hit(const av1dec_t *d) {
    if (!d) return 0;
    if (d->z_canary == Z_CANARY_LIVE) return 0;   /* heap-reused live */
    const void *p = (const void *)d;
    ff_lock(&g_ff_poison_lock);
    int n = g_ff_poison_n;
    for (int i = 0; i < FF_POISON_N; i++) {
        int idx = (n - 1 - i) & (FF_POISON_N - 1);
        if (g_ff_poison[idx] == p) {
            ff_unlock(&g_ff_poison_lock);
            return 1;
        }
    }
    ff_unlock(&g_ff_poison_lock);
    return 0;
}
void av1ff_dbg_trap(const char *site, const void *p) {
    fprintf(stderr,
            "!!! CRASH !!! STALE av1dec_t* %p reached %s "
            "(foundry poison registry hit)\n",
            p, site);
    fflush(stderr);
#ifdef _WIN32
    ExitProcess(0xE1);
#else
    _exit(0xE1);
#endif
}
#else
static void ff_torture_tick(void) {}
#endif /* Z_DEBUG */

/* =================================================================== */
/* foundry context                                                      */
/* =================================================================== */

typedef struct {
    av1dec_t *co;                  /* coordinator: slot bank + seq */
    ff_node_t nodes[FF_MAX_NODES]; /* node for seq s = nodes[s % FF_MAX_NODES] */
    av1dec_t *inst[FF_MAX_NODES];  /* instance pool, 1:1 with node slots */
    int inst_init[FF_MAX_NODES];

    /* cursors (atomic) */
    volatile int chain_seq;        /* next seq needing a chain step */
    volatile int pix_seq;          /* next seq needing pixel commit */
    volatile int ev_seq;           /* next seq needing event push */
    volatile int submit_seq;       /* next node seq to assign */

    int slot_writer_seq[AV1_NUM_REF_FRAMES];  /* writer SEQ per
                                    * slot (never pointers) */

    volatile int chain_busy;       /* chain duty holder flag */
    volatile int chain_lock;       /* commit / writer bookkeeping */
    volatile int pix_lock;         /* pixel commits + gate binding */
    volatile int walk_lock;        /* serializes ff_ev_walk -- the
                                    * walk is invoked from three lock
                                    * domains (chain duty unlocked,
                                    * pixel duty under pix_lock, co_pending
                                    * unlocked); the unserialized
                                    * ev_pushed check-then-set let two
                                    * walkers push the SAME node's event
                                    * twice. A twice-pushed FFV_SEF event
                                    * released its ev.hold plane share
                                    * twice at collect (buf3 rc drained,
                                    * live triples pooled and re-handed:
                                    * the px_* AVX2 faults + heap
                                    * corruption + the wedged ev_seq
                                    * hang). One lock closes all three. */
    volatile int lf_lock;          /* loop-filter stages (global
                                    * filter scratch in av1_filter.c) */

    /* event queue (FIFO, decode-ordered pushes) */
    ff_event_t evq[FF_EVQ_MAX];
    volatile int evq_head, evq_tail, evq_count;
    volatile long evq_drops;   /* r25: events dropped at stop/deadline */
    volatile int evq_lock;

    /* sample bookkeeping (player logging) */
    double smp_t0[1024];
    int smp_frames[1024];
    volatile int smp_err[1024];

    /* lanes */
    ff_th_t th[8 - 1];       /* lanes 1..7 (lane 0 = caller) */
    int nth;
    ff_sem_t wake;
    volatile int stop;
    int lanes;                     /* total incl. caller (lane 0) */
    int pw;                        /* A1: P-lane width; lanes >= pw
                                      are E-lanes (chain-ineligible) */
    int started;
    int lanes_off;                 /* the lane safety
                                      latch engaged -- the caller is the
                                      only worker (no ff_threads, no LF
                                      thread); pumps drive duties to
                                      quiescence */
    /* the dedicated LF thread (wide foundries). Owns
     * FFN_LF -> FFN_FILTERED so recon lanes never block inside
 * av1ff_filter_node (the log parallelism-~1 LF stage was
     * ~47% of the on-box frame wall). lf_wake is its OWN semaphore:
     * the lane wake sem's token math (nth + the +8 slack) must not
     * gain a consumer. The publication site (ff_scan_recon's LF
     * block) posts it; stop posts it; the loop's check-then-sleep
     * window is closed by the sem's token count. */
    ff_th_t lf_th;
    ff_sem_t lf_wake;
    int lf_th_on;                  /* spawned + not stopped */
    int lf_th_want;                /* decision at spawn (env cached) */
    int sample_ctr;
    volatile int lanes_sleeping;   /* wake-all protocol -- lanes
                                    * post this count before sleeping
                                    * so a transition that unlocks
                                    * multi-lane work (p1 done ->
                                    * recon bands of several nodes)
                                    * wakes EVERY sleeper, not the one
 * lucky token winner ( busy 43%
                                    * idle 57%, one lane drained bands
                                    * serially while six slept) */
    volatile int co_mode;   /* a packet took the coordinator
                             * fallback: from here on every frame
 * decodes on the coordinator ( 's
                             * decoder-state chain, e.g. the reused
                             * cur triple, is position-dependent) */
    /* wedge telemetry. Per-lane iteration heartbeats +
     * the lock words, read by the audio thread's FFSTATE watchdog
     * while the video thread is suspected-stuck. A heart that stops
     * moving between 1Hz dumps = that lane is the stuck owner (lock
     * spin / infinite duty); a moving heart with frozen cursors =
     * the dependency graph itself (gates never open). */
    volatile long lane_hb[8];      /* lanes 0..7 (0 = caller) */
    volatile long lf_hb;           /* the dedicated LF thread */
    /* packet-copy free list. Every submit mallocs a packet copy
     * (~100-400KB at 1080p) and every recycle freed it -- 400MB+ of
     * heap churn per session, first-touch page faults included (the
 * box: 2.4M). The pool keeps up to 16 blocks alive for
     * reuse; oversized blocks (>1MB) never pool. */
    uint8_t *pkt_pool[32];
    size_t pkt_pool_sz[32];
    int pkt_pool_n;
    /* pooled 4-byte packet refcount ints (one malloc + one
     * free per submit otherwise; FF_MAX_NODES bounds the live set,
     * so a 32-deep list absorbs the whole in-flight window) */
    int *rcp_pool[32];
    int rcp_pool_n;
    volatile int pkt_pool_lock;
} ff_ctx_t;

static ff_ctx_t g_ff;

/* =================================================================== */
/* THE WEDGE LATCH (r24)                                                *
 *                                                                     *
 * The field's freeze class ("most 1080p files instantly freeze the    *
 * player and do not open; some show the first frame and freeze; some  *
 * play audio with only the first frame; seeking at any point          *
 * instantly freezes and hangs it" -- always and ONLY files at or      *
 * below the monitor's resolution, i.e. the NATIVE decode lane with    *
 * the wide foundry alive; 4K/DFD files keep playing) decomposes       *
 * into one root mechanism: a foundry session stops making progress    *
 * (a dependency-stuck node graph -- gates never open, lanes idle,     *
 * submit bounces FULL forever) and the TWO unbounded caller loops     *
 * spin forever: the sync decode's collect-wait (the UI-thread open    *
 * probe and the audio thread's silent lane) and, on the video         *
 * thread, the submit-FULL retry.  The in-unit spins were already      *
 * covered by av1_progress_dead(); the dependency-stuck shape has NO   *
 * running unit, so nothing called it.  Every later UI join of a       *
 * wedged worker (video thread, grind) then hung the UI inside its     *
 * handler: the permanent "(Not Responding)".                          *
 *                                                                     *
 * The latch is the class kill, exactly the r23 drain-cap playbook     *
 * applied to the decode side:                                        *
 *   1. av1ff_wedge_mark() -- set ONCE per process, with the census    *
 *      (node states, cursor gaps, lane + LF hearts) captured at the   *
 *      moment of the wedge; the field log names the stuck structure   *
 *      in one line.                                                   *
 *   2. av1ff_enabled() returns 0 once latched: every decoder          *
 *      created from then on is the SEQUENTIAL lane (the documented    *
 *      BRAN_FOUNDRY=0 twin -- slower, always-correct).                *
 *   3. av1ff_submit() refuses (AV1SUBMIT_WEDGED) so the video         *
 *      thread stops feeding the dead foundry and runs its             *
 *      recovery (hard codec reset at the previous keyframe; the       *
 *      recreated decoder is sequential via 2).                        *
 *   4. The sync collect loop in av1dec_decode_frame aborts on the     *
 *      latch (fail-fast) and on its own no-progress deadline          *
 *      (the first detector -- see av1dec.c).                          *
 * One wedge per process costs at most one bounded stall; playback     *
 * continues on the sequential lane; the UI can never hang on the      *
 * foundry again.                                                      *
 * =================================================================== */
static volatile int g_ff_wedge = 0;
static char g_ff_wedge_census[1536];
void av1ff_stall_dump(void);   /* defined below (the FF_STALLDUMP
                               * instrument; the census reuses it) */

int av1ff_wedged(void) {
    return __atomic_load_n(&g_ff_wedge, __ATOMIC_ACQUIRE);
}

/* R29: is d the coordinator a wedge's frozen detach left pinned?
 * (see av1_internal.h -- av1dec_destroy skips every free for it) */
int av1ff_owner_is_frozen(av1dec_t *d) {
    return d && __atomic_load_n(&g_ff_wedge, __ATOMIC_ACQUIRE)
             && g_ff.co == d;
}

const char *av1ff_wedge_census_text(void) {
    return g_ff_wedge_census;
}

void av1ff_wedge_mark(const char *who) {
    if (__sync_fetch_and_add(&g_ff_wedge, 1) > 0) return;  /* once */
    /* R27: kill the banded board too -- a lane / the LF thread
     * leaked by the bounded join may still be inside its claim /
     * driver loop, and the session that owns those nodes is about
     * to be abandoned. The claimer skips pending job bodies and
     * the driver breaks + retires (see av1_filter.c g_bb_abort). */
    { extern void av1_bb_abort_set(int on); av1_bb_abort_set(1); }
    /* the census: node states + cursor gaps + the hearts.  Bounded
     * (FF_MAX_NODES) and race-tolerant (a tearing read can only
     * produce a wrong count in the log line, never a wrong
     * decision -- the decision is the latch itself). */
    int stc[16] = { 0 };
    int live = 0;
    for (int k = 0; k < FF_MAX_NODES; k++) {
        int st = __atomic_load_n(&g_ff.nodes[k].state,
                                 __ATOMIC_ACQUIRE);
        if (st == FFN_IDLE) continue;
        live++;
        if (st >= 0 && st < 16) stc[st]++;
    }
    long hb[8];
    for (int k = 0; k < 8; k++)
        hb[k] = (k <= g_ff.nth && g_ff.lane_hb)
            ? __atomic_load_n(&g_ff.lane_hb[k], __ATOMIC_RELAXED)
            : -1;
    int n = snprintf(g_ff_wedge_census, sizeof g_ff_wedge_census,
        "live=%d st[WAIT=%d EST=%d P1=%d GATED=%d RECON=%d LF=%d "
        "FILT=%d READY=%d ERR=%d] gap(chain=%d pix=%d ev=%d "
        "sub=%d) lanes=%d hb=%ld/%ld/%ld/%ld lfhb=%ld stop=%d "
        "evq_drops=%ld",
        live,
        stc[1], stc[2], stc[3], stc[4], stc[5], stc[6],
        stc[7], stc[8], stc[9],
        (int)(g_ff.submit_seq - g_ff.chain_seq),
        (int)(g_ff.submit_seq - g_ff.pix_seq),
        (int)(g_ff.submit_seq - g_ff.ev_seq),
        (int)g_ff.submit_seq,
        g_ff.nth, hb[0], hb[1], hb[2], hb[3],
        (long)__atomic_load_n(&g_ff.lf_hb, __ATOMIC_RELAXED),
        (int)__atomic_load_n(&g_ff.stop, __ATOMIC_ACQUIRE),
        (long)g_ff.evq_drops);
    (void)n;
    /* r25 -- one compact line.  The old two-part stderr blob (the
     * census + the full per-node FF_STALLDUMP) never reached the
     * field anyway: the player writes its log only on a clean
     * close, and a force-close after a hang takes the log with it.
     * The census STRING survives for the player's one [FFWEDGE]
     * line; the per-node dump stays behind FF_STALLDUMP (rig). */
    fprintf(stderr,
            "FFWEDGE latch set by %s (%s) -- every later decoder "
            "runs the sequential lane\n",
            who ? who : "?", g_ff_wedge_census);
}

/* FF_TRACE=1: one line per state transition (stderr)
 * FF_TRACE=2: same, with a monotonic-ms timestamp + lane id.
 * ff_now_ms is declared further down; forward it here (the trace
 * helper must not grow its own clock -- Windows has no
 * clock_gettime). */
static double ff_now_ms(void);
static int ff_trace_on = -1;
static _Thread_local int ff_trace_lane = -1;

/* TLS lane id for the LF dispatch board (av1_filter.c indexes
 * its per-lane slots by this; -1 = not a foundry lane). */
int av1ff_lane_id(void) { return ff_trace_lane; }
#define FFT(...) do { \
    if (ff_trace_on < 0) ff_trace_on = getenv("FF_TRACE") ? \
        (strcmp(getenv("FF_TRACE"), "1") ? 2 : 1) : 0; \
    if (ff_trace_on == 2) \
        fprintf(stderr, "FF %10.2f L%d ", ff_now_ms(), ff_trace_lane); \
    else if (ff_trace_on) fprintf(stderr, "FF "); \
    if (ff_trace_on) fprintf(stderr, __VA_ARGS__); \
} while (0)

/* ---- atomics / spinlocks (same idioms as av1_tile.c) ---- */
static int ff_cas(volatile int *p, int oldv, int newv) {
    return __sync_bool_compare_and_swap(p, oldv, newv);
}
static void ff_lock(volatile int *l) {
    while (__sync_lock_test_and_set(l, 1)) {
#if defined(__x86_64__) || defined(__i386__)
        __builtin_ia32_pause();
#endif
    }
}
static void ff_unlock(volatile int *l) {
    __sync_lock_release(l);
}

static double ff_now_ms(void) {
#ifdef _WIN32
    LARGE_INTEGER c, f;
    QueryPerformanceCounter(&c);
    QueryPerformanceFrequency(&f);
    return (double)c.QuadPart * 1000.0 / (double)f.QuadPart;
#else
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1000.0 + ts.tv_nsec / 1e6;
#endif
}

/* wake-all: post (sleeping + 1) tokens, capped at nth + 1. A
 * surplus token just costs one harmless find_work pass; a MISSING
 * token costs a serial drain on one lane (the pathology). The
 * counting still self-corrects: every wake covers all current
 * sleepers, and a lane that wakes, finds nothing and re-sleeps
 * re-posts its own count on the next transition. */
/* is the foundry running? (LF board dispatch gate) */
int av1ff_running(void) { return g_ff.started != 0; }

/* lane count for the foundry-lfpipe engagement gate.
 * The overlap wins when lanes are scarce (the 2-lane rig: lf
 * stage -47%, small net win) and LOSES when the foundry is wide
 * (the on-box i3-1215U at nw=6: frame-matched recon +33%, lf only
 * -5%, net +16% work, +10.5% wall) -- at wide-lane saturation the
 * deblock bands compete with recon for the same lanes and the band
 * claims' CAS/cache traffic is a pure tax. Callers: the tile-side
 * foundry bracket (av1_tile.c) reads this once per tile group; the
 * value is written once by ff_spawn before the lanes exist. */
int av1ff_lane_count(void) { return g_ff.started ? g_ff.lanes : 0; }

/* public predicate -- the lane safety latch is
 * engaged (caller-only foundry). The player's video thread keys its
 * submit-path pump and its frontier expectations on this. */
int av1dec_ff_latched(void);
int av1dec_ff_latched(void) {
    return g_ff.started && g_ff.lanes_off;
}

/* the LIVE node-ring depth. The player's RAM ledger
 * hardcoded "foundry ring 32" through the whole era
 * (printing the history, not the shipped depth), which made the
 * 32->64 bump invisible in on-box logs. Static-safe: the env
 * pin is resolved once (ff_node_cap caches), reads are plain. */
static int ff_node_cap(void);   /* defined near the notes */
int av1ff_ring_depth(void) { return ff_node_cap(); }

/* is the dedicated LF thread engaged? Written once at
 * ff_spawn (before any lane exists), read by the tile-side 
 * bracket so a FORCED LF thread (BRAN_LFLANE=1, the rig twin) turns
 * the foundry lfpipe bracket off -- the two overlap strategies stay
 * orthogonal gate twins (default wide shape: lfpipe off + LF thread
 * on; default narrow shape: lfpipe on + no LF thread). */
int av1ff_lf_thread_active(void) {
    return (g_ff.started && g_ff.lf_th_on) ? 1 : 0;
}

/* the PLANNED engagement (env rule + the lane count the pool
 * would use) -- stable to call BEFORE the foundry spawns (the
 * [DECODE] banner fires first; av1ff_lf_thread_active() would report
 * 0 there because g_ff.started is still clear). Mirrors
 * ff_lf_thread_want's env precedence exactly. */
int av1ff_lf_thread_planned(void) {
    const char *e = getenv("BRAN_NO_LFLANE");
    if (e && *e && strcmp(e, "0")) return 0;
    e = getenv("BRAN_LFLANE");
    if (e && *e && strcmp(e, "0")) return 1;
    return av1_tp_pool_workers() > 4;
}

void av1ff_wake(void) {
    if (!g_ff.started) return;
#ifdef BRAN_TELEM
    __sync_fetch_and_add(&g_av1_bt.wake_posts, 1);
#endif
    int n = 1 + __atomic_load_n(&g_ff.lanes_sleeping,
                                __ATOMIC_RELAXED);
    if (n > g_ff.nth + 1) n = g_ff.nth + 1;
#ifdef BRAN_TELEM
    __sync_fetch_and_add(&g_av1_bt.wake_tokens, n);
#endif
    for (int i = 0; i < n; i++) ff_sem_post(&g_ff.wake);
}

/* sync-wait: bounded sleep on the wake semaphore. The "+1" in
 * av1ff_wake's token count covers exactly this caller-side waiter
 * (it is not part of lanes_sleeping), so a sleeping sync caller never
 * starves a lane and vice versa. FF_NOWAIT=1 restores the 
 * yield spin verbatim (twin gate). */
static int ff_sem_timedwait(ff_sem_t *s, int max_us) {
    if (max_us < 1) max_us = 1;
#ifdef _WIN32
    DWORD ms = (DWORD)(max_us / 1000);
    if (ms < 1) ms = 1;
    return WaitForSingleObject(*s, ms) == WAIT_OBJECT_0 ? 0 : -1;
#else
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    ts.tv_nsec += (long)max_us * 1000L;
    while (ts.tv_nsec >= 1000000000L) {
        ts.tv_sec++; ts.tv_nsec -= 1000000000L;
    }
    return sem_timedwait(s, &ts);
#endif
}

void av1ff_wait_event(int max_us) {
    static int no_wait = -1;
    if (no_wait < 0) no_wait = getenv("FF_NOWAIT") ? 1 : 0;
    if (no_wait) return;
    if (!g_ff.started) return;
    /* no spawned lanes: the caller is the only worker; sleeping would
     * be a deadlock (nothing else pumps) -- callers keep their spin */
    if (g_ff.nth <= 0) return;
    ff_sem_timedwait(&g_ff.wake, max_us);
}

/* =================================================================== */
/* config                                                               */
/* =================================================================== */

int av1ff_enabled(void) {
#if defined(AV1_BLKDBG) || defined(AV1_CANARY)
    return 0;   /* debug builds: instrumented statics are not shared */
#else
    /* THE WEDGE LATCH (r24): once a session has wedged, the
     * foundry is dead for the whole process -- every decoder
     * created after the mark binds NO foundry and decodes on the
     * sequential lane (the BRAN_FOUNDRY=0 twin: slower, always
     * correct, and structurally immune to the wedge class).  The
     * check sits AFTER the cache so a latch set mid-process flips
     * the answer for every later create without rebuilding the
     * env-derived part. */
    if (av1ff_wedged()) return 0;
    static int cached = -1;
    if (cached < 0) {
        cached = 0;
        const char *e = getenv("BRAN_FOUNDRY");
        if (e && *e && !strcmp(e, "0")) return (cached = 0), 0;
        if (getenv("BRAN_NO_BUFPOOL")) return (cached = 0), 0;
        if (av1_tp_pool_workers() >= 2) cached = 1;
    }
    return cached;
#endif
}

/* =================================================================== */
/* nodes                                                                */
/* =================================================================== */

static ff_node_t *ff_node_seq(int want) {
    ff_node_t *n = &g_ff.nodes[want & (FF_MAX_NODES - 1)];
    return __atomic_load_n(&n->seq, __ATOMIC_ACQUIRE) == want ? n
                                                              : NULL;
}

/* region-gated recon: the filtered frontier of writer node `seq`.
 * -1 = no fence needed (writer recycled / errored / committed);
 * the value is the writer's filt_rows (acquire-paired with the
 * filter thread's per-band release stores). A writer that has not
 * reached FFN_LF yet reports 0 -- the gate only opened because
 * every gate_seq writer was at LF-or-later, so this can only race
 * a recycled-ID miss (treated as done, same as the gate). */
static int ff_rgate_env(void);   /* the kill switch (defined below) */

/* the field-log predicate: is the region gate eligible in this
 * session's shape (the wide foundry: the LF-thread plan, the v4
 * native geometry, the split armed, the kill switch off)? Mirrors
 * the per-node rgate decision's shape terms so the [DECODE] banner
 * names what actually runs. */
int av1ff_region_gated(void) {
    if (ff_rgate_env()) return 0;
    return av1ff_lf_thread_planned() ? 1 : 0;
}

int av1ff_frontier_rows(int seq) {
    ff_node_t *w = ff_node_seq(seq);
    if (!w) return -1;
    int st = __atomic_load_n(&w->state, __ATOMIC_ACQUIRE);
    if (st == FFN_IDLE || st == FFN_ERR) return -1;
    if (st >= FFN_READY) return w->filt_h ? w->filt_h : (1 << 30);
    if (!w->rgate || st < FFN_LF) return 0;
    return __atomic_load_n(&w->filt_rows, __ATOMIC_ACQUIRE);
}

/* region-gated recon: the BRAN_NORGATE kill switch (the A/B twin
 * that restores the classic whole-frame gate + whole-frame filter
 * stage). Cached once; read on the chain-step and LF paths. */
static int ff_rgate_env(void) {
    static int cached = -1;
    if (cached < 0) {
        const char *e = getenv("BRAN_NORGATE");
        cached = (e && *e && strcmp(e, "0")) ? 1 : 0;
    }
    return cached;
}

/* region-gated recon: the writer-side arm, published at the LF
 * claim BEFORE the FFN_LF state store (the store is the release;
 * a gate-open scan that sees FFN_LF acquires everything below).
 * Determines the FINAL plane triple (the one whose rows the filter
 * stage makes final, progressively) and zeroes the frontier; a
 * frame whose loop filters are a no-op publishes the full height
 * immediately (its pixels are final straight out of recon). */
static void av1ff_lf_arm(ff_node_t *n) {
    av1dec_t *inst = n->inst;
    av1_frame_t *fr;
    int dbOn, cdefRun, lrRun;
    if (!inst) return;
    fr = &inst->fr;
    n->filt_h = fr->frame_height > 0 ? fr->frame_height : 0;
    n->final_b = inst->cur_b;
    n->final_p[0] = inst->cur[0];
    n->final_p[1] = inst->cur[1];
    n->final_p[2] = inst->cur[2];
    if (!n->rgate) {
        n->filt_rows = n->filt_h;   /* not publishing: satisfy any
                                     * late fence check instantly */
        return;
    }
    av1_lf_stage_plan(inst, &dbOn, &cdefRun, &lrRun);
    {
        static int dbg = -1;
        if (dbg < 0) dbg = getenv("RGATE_DEBUG") ? 1 : 0;
        if (dbg)
            fprintf(stderr, "RGATE arm seq=%d rgate=%d h=%d "
                    "db=%d cdef=%d lr=%d lrtype=%d%d%d\n",
                    n->seq, n->rgate, n->filt_h, dbOn, cdefRun,
                    lrRun,
                    fr->lr_type[0] ? 1 : 0,
                    fr->lr_type[1] ? 1 : 0,
                    fr->lr_type[2] ? 1 : 0);
    }
    if (!dbOn && !cdefRun && !lrRun) {
        /* nothing will filter: recon is already final */
        n->filt_rows = n->filt_h;
        return;
    }
    if (cdefRun && !lrRun && inst->buf3_on) {
        /* CDEF will run and SWAP (no LR): the final pixels land in
         * the CDEF scratch triple. Make sure it exists NOW (the
         * whole-frame stage's capacity-checked acquire keeps the
         * one we take here) so the published pointer stays valid
         * through the swap -- the swap only relabels the roles. */
        if (!inst->cdef_b ||
            inst->cdef_b->y_stride != inst->y_stride ||
            inst->cdef_b->buf_h < inst->buf_h) {
            if (inst->cdef_b)
                av1_buf3_release(inst, inst->cdef_b);
            inst->cdef_b = av1_buf3_acquire_exact(inst,
                                                  inst->y_stride,
                                                  inst->buf_h);
        }
        if (inst->cdef_b) {
            n->final_b = inst->cdef_b;
            n->final_p[0] = inst->cdef_b->p[0];
            n->final_p[1] = inst->cdef_b->p[1];
            n->final_p[2] = inst->cdef_b->p[2];
        }
    }
    n->filt_rows = 0;
}

/* region-gated recon: the writer lookup for the region bind
 * (av1dec.c's av1ff_bind_refs_region): 1 = this writer is
 * region-capable and has its final triple published (bind THAT);
 * 0 = bind the coordinator bank slot as before. */
int av1ff_writer_final(int seq, av1_buf3_t **out_final_b) {
    ff_node_t *w = ff_node_seq(seq);
    if (!w) return 0;
    int st = __atomic_load_n(&w->state, __ATOMIC_ACQUIRE);
    if (!w->rgate || st == FFN_IDLE || st == FFN_ERR)
        return 0;
    if (!(st == FFN_LF || st == FFN_FILTERED)) return 0;
    if (!w->final_b) return 0;
    *out_final_b = w->final_b;
    return 1;
}

/* hybrid: does any of this node's binding-source writers still
 * have pixels in flight? Mirrors ff_gates_open's state semantics
 * exactly (READY/ERR/absent = done; anything below READY = the fused
 * decode would stall at the gate). Called from the chain step before
 * the tile-group parse arms the board. */
int av1ff_bind_writers_in_flight(ff_node_t *n) {
    for (int s = 0; s < AV1_NUM_REF_FRAMES; s++) {
        int wseq = n->bind_src_seq[s];
        if (wseq < 0 || wseq == n->seq) continue;
        ff_node_t *w = ff_node_seq(wseq);
        if (!w) continue;               /* recycled: writer done */
        int st = __atomic_load_n(&w->state, __ATOMIC_ACQUIRE);
        if (st == FFN_IDLE || st == FFN_ERR) continue;
        if (st < FFN_READY) return 1;
    }
    return 0;
}

static av1dec_t *ff_inst_for(ff_node_t *n);   /* fwd */

/* pre-create the first instances + pre-fault their mfmv
 * scratch at stream open (intro-stutter fix). Called by the player
 * after av1dec_set_config; the geometry comes from the container
 * (mi = 4x4 luma samples). Later instances stay lazy. */
void av1ff_pretouch(int width, int height) {
    if (!g_ff.started) return;
    int mi_cols = (width + 3) >> 2, mi_rows = (height + 3) >> 2;
    ff_life_enter();   /* serialize against owner transitions */
    if (g_ff.started) {
        for (int k = 0; k < 4 && k < FF_MAX_NODES; k++) {
            av1dec_t *inst = ff_inst_for(&g_ff.nodes[k]);
            if (inst) av1_mfmv_pretouch(inst, mi_cols, mi_rows);
#ifdef Z_DEBUG
            ff_torture_tick();
#endif
        }
    }
    ff_life_leave();
}

static av1dec_t *ff_inst_for(ff_node_t *n) {
    int k = (int)(n - g_ff.nodes);
#ifdef Z_DEBUG
    ff_torture_tick();   /* widen the init-check -> calloc window */
#endif
    if (!g_ff.inst_init[k]) {
        g_ff.inst[k] = (av1dec_t *)calloc(1, sizeof(av1dec_t));
        if (!g_ff.inst[k]) return NULL;
#ifdef Z_DEBUG
        g_ff.inst[k]->z_canary = Z_CANARY_LIVE;   
#endif
        /* instance defaults mirror av1dec_create (minus the foundry
         * binding: instances never own a foundry) */
        g_ff.inst[k]->width = g_ff.co->width;
        g_ff.inst[k]->height = g_ff.co->height;
        g_ff.inst[k]->planes = 3;
        g_ff.inst[k]->seq.bit_depth = 8;
        g_ff.inst[k]->seq.subsampling_x = 1;
        g_ff.inst[k]->seq.subsampling_y = 1;
        g_ff.inst[k]->buf3_on = 1;   /* plane sharing required */
        g_ff.inst[k]->pool_owner = g_ff.co;   /* shared pool */
        g_ff.inst[k]->fit_sh = g_ff.co->fit_sh;   /* DFD lane */
        g_ff.inst[k]->fit_out = g_ff.co->fit_out; /* DFD v4 lane */
        g_ff.inst[k]->dfd_v4 = g_ff.co->dfd_v4;   /* v4 latch decision */
        g_ff.inst[k]->dfd_v6 = g_ff.co->dfd_v6;   /* DFD v6: the lane
         * pin MUST ride -- the v6 per-plane geometry helpers read
         * it at every pixel site (av1_pfit, the chroma layout); an
         * instance with dfd_v6==0 would FOLD its chroma against
         * the coordinator's cfull slot bindings (the heap-write
         * class). Instances are calloc'd so the default IS 0 -- this
         * mirror is load-bearing, unlike the inert-on-v4 dfd_v3. */
        g_ff.inst[k]->dfd_v7 = g_ff.co->dfd_v7;   /* DFD v7: the
         * filter-time LF-skip gate (av1_apply_loop_filters) reads
         * the INSTANCE's flag -- without this mirror a v7 session's
         * instances run the v6 folded-LF walk instead of the skip
         * (the rig's 3x filter disaster). */
        g_ff.inst[k]->fit_req = g_ff.co->fit_req; /* DFD GEOMETRY: the
                                    * request must ride or the first
                                    * parse that touches the latch
                                    * disarms the instance */
        g_ff.inst[k]->fit_w = g_ff.co->fit_w;   /* DFD v4 EMIT GEOMETRY
                                    * -- the sixth report's root cause:
                                    * the v4 emit fold (dfdv4_emit_fold)
                                    * keys on d->fit_w to recognize its
                                    * 2x source; an instance with
                                    * fit_w==0 (the pre-fix calloc
                                    * default) can NEVER fold, its
                                    * emit degrades to the native
                                    * compact copy clamped into the
                                    * fit-sized ring, and (with the
                                    * unclamped claim the hold emit
                                    * then published) the present
                                    * reader walked 4x past the slot
                                    * -- the open-of-z.mp4
                                    * ACCESS_VIOLATION in the cc_fit
                                    * chroma stage (j~1904, R9 row
                                    * ~960-stride). fit_w/fit_h are
                                    * what make the fold actually fire
                                    * on THIS lane (the v4 battery ran
                                    * the sync lane, whose coordinator
                                    * got them from av1dec_set_fit --
                                    * five rounds of PASS while the
                                    * shipped foundry lane never folded
                                    * once). */
        g_ff.inst[k]->fit_h = g_ff.co->fit_h;
        /* NOTE: dfd_v3 deliberately does NOT ride (the fold_ab
         * regression this round): the v3/v2 pins are A/B twins
         * whose INSTANCE lane historically runs dfd_v3==0 (the
         * calloc default) -- two rounds of FOLDHASH gates certified
         * THAT shape, and mirroring co->dfd_v3 onto the instances
         * flipped their alloc lane (av1_alloc_refs' v3 native-ref
         * exception) under the BRAN_DFDV3=1 pin and crashed the
         * half-res MC in av1_predict_inter (write through a NULL
         * binding). dfd_v3 is inert on the default v4 lane (every
         * read is fit_sh-gated and v4 keeps fit_sh==0), so the
         * field fix does not need it. The g_ff_sync_dec twin DOES
         * mirror it -- that twin parses headers itself and needs
         * the full lane state; instances never do. */
        av1_rt_board_alloc(g_ff.inst[k]);
        g_ff.inst_init[k] = 1;
        av1dec_inst_n_inc();   /* census: live instances */
    }
    /* DFD: re-mirror every fetch -- the coordinator's latch can move
     * (av1dec_set_fit before the first chain step, or an in-band
     * sequence header re-parse); the chain is the serial point where
     * no lane is decoding THIS instance yet. */
    g_ff.inst[k]->fit_sh = g_ff.co->fit_sh;
    g_ff.inst[k]->fit_out = g_ff.co->fit_out;   /* DFD v4 re-mirror */
    g_ff.inst[k]->dfd_v6 = g_ff.co->dfd_v6;     /* DFD v6 re-mirror
     * (every fetch: the instance geometry helpers must never see a
     * stale lane) */
    g_ff.inst[k]->dfd_v7 = g_ff.co->dfd_v7;     /* DFD v7 re-mirror
     * (every fetch: same staleness contract -- the filter-time
     * skip must follow the coordinator's CURRENT lane) */
    g_ff.inst[k]->dfd_v10 = g_ff.co->dfd_v10;   /* DFD v10 re-mirror
     * (the fifteenth round: the exact-inter tier's keying must
     * reach the instances with the same staleness contract -- the
     * inter MC path, the ref-slot alloc exception and the emit
     * composition all read it per frame; the adaptive arm flips
     * the coordinator at a keyframe boundary and the next fetch
     * carries it) */
    g_ff.inst[k]->fit_req = g_ff.co->fit_req;
    g_ff.inst[k]->fit_w = g_ff.co->fit_w;
    g_ff.inst[k]->fit_h = g_ff.co->fit_h;
    /* dfd_v3 does NOT ride -- see the creation-block note (the
     * instance lane's v3-pin shape is dfd_v3==0, gate-certified). */
#ifdef Z_DEBUG
    /* the crash class catcher -- a freed instance reaching
 * the node build is the exact /11 lottery fault. */
    if (av1ff_poison_hit(g_ff.inst[k]))
        av1ff_dbg_trap("ff_inst_for", g_ff.inst[k]);
#endif
    return g_ff.inst[k];
}

/* ---- packet-copy pool -----------------------------------------
 * av1ff_submit copies every packet (~100-400KB at 1080p) because the
 * caller's sample buffer is transient; the recycler freed it. That is
 * 400MB+ of identical-size malloc/free churn per session -- and on the
 * box, first-touch soft faults by the million. The pool recycles
 * the last 16 blocks (LIFO, first block >= size wins); blocks larger
 * than 1MB never pool. */
static uint8_t *ff_pkt_take(size_t size) {
    while (__sync_lock_test_and_set(&g_ff.pkt_pool_lock, 1)) {
#if defined(__x86_64__) || defined(__i386__)
        __builtin_ia32_pause();
#endif
    }
    uint8_t *p = NULL;
    for (int i = g_ff.pkt_pool_n - 1; i >= 0; i--) {
        if (g_ff.pkt_pool_sz[i] >= size) {
            p = g_ff.pkt_pool[i];
            g_ff.pkt_pool[i] = g_ff.pkt_pool[--g_ff.pkt_pool_n];
            g_ff.pkt_pool_sz[i] = g_ff.pkt_pool_sz[g_ff.pkt_pool_n];
            break;
        }
    }
    __sync_lock_release(&g_ff.pkt_pool_lock);
    return p;
}

static void ff_pkt_give(uint8_t *p, size_t size) {
    if (!p) return;
    if (size > (1u << 20) ) { free(p); return; }
    while (__sync_lock_test_and_set(&g_ff.pkt_pool_lock, 1)) {
#if defined(__x86_64__) || defined(__i386__)
        __builtin_ia32_pause();
#endif
    }
    if (g_ff.pkt_pool_n < 32) {
        g_ff.pkt_pool[g_ff.pkt_pool_n] = p;
        g_ff.pkt_pool_sz[g_ff.pkt_pool_n] = size;
        g_ff.pkt_pool_n++;
        p = NULL;
    }
    __sync_lock_release(&g_ff.pkt_pool_lock);
    if (p) free(p);
}

/* refcount-int pool (same lock, same pattern as the packet
 * blocks). Every block is exactly sizeof(int); the pool caps the
 * retained set at FF_MAX_NODES entries = 128 bytes. */
static int *ff_rcp_take(void) {
    while (__sync_lock_test_and_set(&g_ff.pkt_pool_lock, 1)) {
#if defined(__x86_64__) || defined(__i386__)
        __builtin_ia32_pause();
#endif
    }
    int *p = NULL;
    if (g_ff.rcp_pool_n > 0)
        p = g_ff.rcp_pool[--g_ff.rcp_pool_n];
    __sync_lock_release(&g_ff.pkt_pool_lock);
    return p;
}

static void ff_rcp_give(int *p) {
    if (!p) return;
    while (__sync_lock_test_and_set(&g_ff.pkt_pool_lock, 1)) {
#if defined(__x86_64__) || defined(__i386__)
        __builtin_ia32_pause();
#endif
    }
    if (g_ff.rcp_pool_n < 32) {
        g_ff.rcp_pool[g_ff.rcp_pool_n++] = p;
        p = NULL;
    }
    __sync_lock_release(&g_ff.pkt_pool_lock);
    if (p) free(p);
}

static void ff_pkt_pool_flush(void) {
    while (__sync_lock_test_and_set(&g_ff.pkt_pool_lock, 1)) {
#if defined(__x86_64__) || defined(__i386__)
        __builtin_ia32_pause();
#endif
    }
    for (int i = 0; i < g_ff.pkt_pool_n; i++) free(g_ff.pkt_pool[i]);
    g_ff.pkt_pool_n = 0;
    for (int i = 0; i < g_ff.rcp_pool_n; i++) free(g_ff.rcp_pool[i]);
    g_ff.rcp_pool_n = 0;
    __sync_lock_release(&g_ff.pkt_pool_lock);
}

/* ---- mi-grid lifecycle ------------------------------------------
 * The instance's mi grid (~7.9MB at 1080p) is written by phase 1 /
 * recon bands and read by the node's own loop filters, the mfmv
 * slot-save at commit, and the est that runs at THIS node's chain
 * step. Every one of those completes before the node reaches
 * FFN_READY -- a READY (banked) node's grid has no readers left,
 * and the slot's instance cannot be reused until the node recycles
 * (>= FF_MAX_NODES seqs later). Returning the grid to the shared
 * pool at the READY transition bounds live grids to the decode
 * pipeline depth instead of the banking depth: the log pinned
 * that were merely WAITING to be collected.
 *
 * ERR nodes keep their grid until ff_recycle (the proven reader-free
 * point -- a split-path node may have had band readers when it
 * errored); ff_recycle releases anything still held as the
 * belt-and-suspenders path. Idempotent via n->grid_live. */
static void ff_grid_release(ff_node_t *n) {
    if (!n->grid_live) return;
    n->grid_live = 0;
    if (n->inst) av1ff_grid_pool_give(n->inst);  /* pool or free */
}

/* the node's task/coeff arenas return to the shared
 * bounded pool at the FFN_READY transition -- same reader-free
 * contract as the grid (bands + filters + pixel commit all done;
 * 's recycle-time release left every BANKED node's ~9MB arenas
 * live = the 24-deep banking ~220MB ballast at 1080p, 4x at 4K).
 * Idempotent: the give detaches arrays to NULL. */
static void ff_arena_release(ff_node_t *n) {
    if (n->inst && n->inst->rtboard)
        av1_rt_board_arena_give(n->inst->rtboard);
    /* the lfpack set + mfmv buffer ride the same reader-free
     * contract (all deblock passes + inter reads finished before the
     * pixel commit). */
    if (n->inst) {
        av1_lfpack_pool_give(n->inst);
        av1_mfmv_pool_give(n->inst);
    }
}

static void ff_est_close(ff_node_t *n);
static void ff_recycle(ff_node_t *n) {
    av1ff_node_release_bindings(n);
    ff_est_close(n);   /* join a band runner + end the borrow */
    ff_grid_release(n);   /* catch-all (ERR / any missed path) */
    if (n->inst) av1ff_pack_down(n->inst); /* the r16 belt-and-suspenders */
    if (n->pkt && n->pkt_rc) {
        if (__sync_fetch_and_add(n->pkt_rc, -1) == 1) {
            /* pool the copy + free the refcount int (the 
             * build leaked the 4-byte rc block per sample) */
            ff_pkt_give(n->pkt, n->pkt_sz);
            ff_rcp_give(n->pkt_rc);
        }
    }
    n->pkt = NULL;
    n->pkt_rc = NULL;
    if (n->ev.hold) {              /* unconsumed SEF hold */
        av1_buf3_release(g_ff.co, n->ev.hold);
        n->ev.hold = NULL;
    }
    /* drain this instance's retired task arenas -- every band
     * reader of this node finished before its loop filters did, so
 * the recycle point is reader-free (this replaces the global
     * hold that pinned ~2.2GB of retired arenas until stop)
 * also RELEASE the live arenas -- the capacity-retention
     * multiplied to 64 slots x ~30MB on long pyramid content
     * (LOVELYCAVITY OOM at 2.1GB). Reader-free by the same contract. */
    if (n->inst && n->inst->rtboard) {
        av1_rt_board_garbage_drain(n->inst->rtboard);
        av1_rt_board_release_arenas(n->inst->rtboard);
    }
    /* release store -- lock-free readers (gates, scans) are
     * seq-gated but must not see a torn IDLE transition */
    __atomic_store_n(&n->state, FFN_IDLE, __ATOMIC_RELEASE);
    n->needs_collect = n->collected = 0;
    __atomic_store_n(&n->ev_pushed, 0, __ATOMIC_RELEASE);
    n->lf_claim = 0;
    /* region-gated recon: clear the publication state (a reused
     * node slot must never answer a fence with a stale frontier;
     * seq-gated readers cannot see it, this is hygiene) */
    n->rgate = 0;
    n->filt_rows = 0;
    n->filt_h = 0;
    n->final_b = NULL;
    n->final_p[0] = n->final_p[1] = n->final_p[2] = NULL;
    if (n->inst) n->inst->rgate_on = 0;
}

static int ff_recyclable(ff_node_t *n) {
    int st = __atomic_load_n(&n->state, __ATOMIC_ACQUIRE);
    if (st == FFN_IDLE) return 0;
    if (st == FFN_ERR) return 1;
    if (st < FFN_READY) return 0;
    return !n->needs_collect ||
           __atomic_load_n(&n->collected, __ATOMIC_ACQUIRE);
}

/* recycle a node once done + collected (any thread, idempotent) */
static void ff_recycle_check(ff_node_t *n) {
    ff_lock(&g_ff.chain_lock);
    if (!ff_recyclable(n) || n->state == FFN_IDLE) {
        ff_unlock(&g_ff.chain_lock);
        return;
    }
    ff_recycle(n);   /* under the lock: single recycler */
    ff_unlock(&g_ff.chain_lock);
    av1ff_wake();
}

/* =================================================================== */
/* event queue                                                          */
/* =================================================================== */

static void ff_evq_push(const ff_event_t *ev) {
#ifdef BRAN_TELEM
    __sync_fetch_and_add(&g_av1_bt.evq_pushes, 1);
#endif
    for (;;) {
        /* r25 -- THE TEARDOWN-PUSH EXIT.  A queued event must
         * NEVER out-spin the join: the old loop spun politely on a
         * full queue FOREVER, ignoring g_ff.stop -- and ff_join
         * (every destroy: seek soft reset, next-open StopPlayback,
         * the r24 hard-reset recovery) joins each lane under
         * g_life_lock.  A collector stalled a few seconds (present
         * backpressure, a slow driver paint) on hidden-frame-rich
         * content fills the queue (hidden nodes recycle at READY
         * while their CLOSE markers linger, so the queue
         * accumulates past the ring depth); every lane then parks
         * HERE; the join never returns; the thread that joined
         * holds g_life_lock forever; every later decoder call from
         * the UI thread deadlocks INSTANTLY -- the field's
         * permanent "(Not Responding)" in all three modes.  At
         * teardown the session is dying: drop the event and let
         * the lane exit at its stop check. */
        if (__atomic_load_n(&g_ff.stop, __ATOMIC_ACQUIRE)) {
            __sync_fetch_and_add(&g_ff.evq_drops, 1);
            if (ev->kind == FFV_SEF && ev->hold) {
                av1_buf3_release(g_ff.co, ev->hold);
            }
            return;
        }
        ff_lock(&g_ff.evq_lock);
        if (g_ff.evq_count < FF_EVQ_MAX) {
#ifdef BRAN_TELEM
            if (g_ff.evq_count + 1 > g_av1_bt.evq_max)
                g_av1_bt.evq_max = g_ff.evq_count + 1;
#endif
            g_ff.evq[g_ff.evq_tail] = *ev;
            g_ff.evq_tail = (g_ff.evq_tail + 1) & (FF_EVQ_MAX - 1);
            g_ff.evq_count++;
            ff_unlock(&g_ff.evq_lock);
            return;
        }
        /* full: the collector stalled (player ring full). The lanes
         * keep decoding (nodes recycle on collection only when they
         * carry output; hidden frames proceed) -- spin politely. */
        ff_unlock(&g_ff.evq_lock);
        /* r25 -- THE COLLECTOR-DEAD BOUND.  A healthy collector pops
         * continuously; a queue that stays full past the same
         * no-progress deadline every other wait honors means the
         * collector is GONE (wedged/deadlocked ring), and a lane
         * spinning here wedges every join in the process.  Drop the
         * event (a lost frame or close marker degrades one sample;
         * a spinning lane hangs the player) and mark the wedge so
         * the recovery paths run the sequential lane.  The dropped
         * event's node recycles HERE (its collected flag set) so
         * the ring cannot leak slots one dropped frame at a time. */
        if (av1_progress_dead()) {
            __sync_fetch_and_add(&g_ff.evq_drops, 1);
            if (ev->kind == FFV_SEF && ev->hold) {
                av1_buf3_release(g_ff.co, ev->hold);
            }
            av1ff_wedge_mark("evq full (collector dead)");
            if (ev->node && ev->kind == FFV_FRAME) {
                __atomic_store_n(&ev->node->collected, 1,
                                 __ATOMIC_RELEASE);
                ff_recycle_check(ev->node);
            }
            return;
        }
        ff_yield();
    }
}

static int ff_evq_pop(ff_event_t *ev) {
    ff_lock(&g_ff.evq_lock);
    if (g_ff.evq_count == 0) {
        ff_unlock(&g_ff.evq_lock);
        return 0;
    }
    *ev = g_ff.evq[g_ff.evq_head];
    g_ff.evq_head = (g_ff.evq_head + 1) & (FF_EVQ_MAX - 1);
    g_ff.evq_count--;
    ff_unlock(&g_ff.evq_lock);
    return 1;
}

/* is this popped event's node still THE node? seq is
 * unique per build (submit_seq++), published LAST at build (the 
 * order), and never rewritten until the slot is rebuilt; a recycled
 * node is IDLE until then. So (seq match AND state != IDLE) is a
 * proof the event's node is the same live node the queue pushed.
 * Guards every collect-side ev.node deref against the ERR-node
 * early-recycle class (slot recycled + rebuilt under a queued event
 * -> emit read a foreign/garbage instance: the APG 4K crash +
 * divergent-output syndrome). */
static int ff_ev_node_live(const ff_event_t *ev) {
    if (!ev->node) return 0;
    if (ev->node->seq != ev->node_seq) return 0;
    if (__atomic_load_n(&ev->node->state, __ATOMIC_ACQUIRE) == FFN_IDLE)
        return 0;
    return 1;
}

/* witness: log (bounded) whenever a queued event outlived its
 * node -- with the early-recycle removed this is a should-never;
 * keeping the counter makes any regression loudly visible. */
static void ff_ev_stale_note(const ff_event_t *ev) {
    static volatile long s262_stale;
    long c = __sync_fetch_and_add(&s262_stale, 1);
    if (c < 8)
        fprintf(stderr, "FF STALE-EVENT kind=%d smp=%d node_seq=%d"
                "node->seq=%d st=%d (skipped node deref)\n",
                ev->kind, ev->sample_idx, ev->node_seq,
                ev->node ? ev->node->seq : -1,
                ev->node ? __atomic_load_n(&ev->node->state,
                                           __ATOMIC_RELAXED) : -1);
}

/* push events for completed nodes, strictly in decode order.
 * fully serialized. The check-then-set on ev_pushed (and the
 * ev.hold ownership move) were racing between the three caller
 * domains; see walk_lock. Lock order: pix_lock -> walk_lock ->
 * chain_lock (recycle_check inside); no caller holds chain_lock
 * when entering. */
static void ff_ev_walk(void) {
    while (__sync_lock_test_and_set(&g_ff.walk_lock, 1)) {
#if defined(__x86_64__) || defined(__i386__)
        __builtin_ia32_pause();
#endif
    }
    int seq = __atomic_load_n(&g_ff.ev_seq, __ATOMIC_ACQUIRE);
    for (;;) {
        ff_node_t *n = ff_node_seq(seq);
        if (!n) break;
        int st = __atomic_load_n(&n->state, __ATOMIC_ACQUIRE);
        int complete = (st >= FFN_READY || st == FFN_ERR);
        if (!complete || n->ev_pushed) break;
        n->ev_pushed = 1;
        ff_event_t ev;
        memset(&ev, 0, sizeof ev);
        ev.sample_idx = n->sample_idx;
        ev.ready_ts = n->t_ready;
        ev.node = n;
        ev.node_seq = n->seq;   /* collect-side liveness proof */
        if (st == FFN_ERR) {
            ev.kind = FFV_CLOSE;
        } else if (n->is_sef) {
            /* the chain step filled n->ev with the plane snapshot */
            ff_event_t *src = &n->ev;
            ev.kind = FFV_SEF;
            ev.y = src->y; ev.u = src->u; ev.v = src->v;
            ev.ys = src->ys; ev.cs = src->cs;
            ev.w = src->w; ev.h = src->h;
            ev.grain = src->grain;
            ev.apply_grain = src->apply_grain;
            ev.hold = src->hold;
            src->hold = NULL;      /* ownership moves to the event */
        } else if (n->show && n->co_decoded) {
            /* coordinator-decoded frame: emit from the snapshot */
            ff_event_t *src = &n->ev;
            ev.kind = FFV_SEF;
            ev.y = src->y; ev.u = src->u; ev.v = src->v;
            ev.ys = src->ys; ev.cs = src->cs;
            ev.w = src->w; ev.h = src->h;
            ev.grain = src->grain;
            ev.apply_grain = src->apply_grain;
            ev.hold = src->hold;
            src->hold = NULL;
        } else if (n->show) {
            ev.kind = FFV_FRAME;
        } else {
            ev.kind = FFV_CLOSE;
        }
        ev.last_of_sample = n->is_last;
        {
        static int wt_on = -1;
        if (wt_on < 0) wt_on = (getenv("BRAN_WALKTRACE") != NULL);
        if (wt_on) {
            static int nw = 0;
            if (nw < 40)
                fprintf(stderr, "WALK seq=%d smp=%d st=%d kind=%d fused=%d "
                        "sfb=%d codecd=%d show=%d ferr=%d evw=%d "
                        "nt=%d\n", seq, n->sample_idx, st, ev.kind,
                        n->fused, n->seq_fallback, n->co_decoded, n->show,
                        n->first_err, ev.w, n->nt);
            nw++;
        }
        }
        FFT("push seq=%d kind=%d last=%d\n", seq, ev.kind, ev.last_of_sample);
        ff_evq_push(&ev);
        seq++;
        __atomic_store_n(&g_ff.ev_seq, seq, __ATOMIC_RELEASE);
        if (st == FFN_ERR) {
            /* the early recycle is REMOVED. It was
             * NOT safe: the CLOSE event this walk just pushed still
             * references the node, and the collector can be behind
             * by an unbounded window (ring backpressure, player
             * pacing, a stalled present). The submit-side ring-wrap
             * guard only bounds SLOT REUSE -- it cannot stop the
             * recycle/rebuild racing the queued event's deref, and
             * the "IDLE or not-yet-rebuilt" claim was wrong for the
             * half-rebuilt window (a foreign LIVE node got ev.node's
             * collected store + recycle_check: the APG 4K crash
 * class). The leak it fixed is covered by the
             * collect-side CLOSE handling (every non-FRAME event
             * recycles its node, not just last_of_sample). */
        }
        av1ff_wake();
    }
    __sync_lock_release(&g_ff.walk_lock);
}

/* =================================================================== */
/* the lane scheduler                                                   */
/* =================================================================== */

static void ff_chain_duty(int lane);
static void ff_bind_duty(void);
static int ff_bind_duty_quiet(void);
static void ff_est_duty(void);   
static int  ff_try_p1(ff_node_t *n, int lane);
static int  ff_scan_recon(int lane);
static int  ff_pixel_duty(int lane);
static int  ff_est_cont(int light);   
static void ff_est_close(ff_node_t *n);  
static void ff_est_wait(ff_node_t *n);   

#define FFW_SKIP_CHAIN 1   /* caller light-pump: no serial spine */
#define FFW_SKIP_EST   2   /* caller light-pump: no multi-ms est */

static int ff_find_work_ex(int lane, int flags) {
    int did = 0;
    /* [LF-board help was HERE through the ninth round; the tenth
     * round moved it BELOW the P1 tickets -- the chain head's
     * entropy tiles must preempt multi-ms LF/recon band jobs or
     * they stack one-per-lane-slice (the field [HEAVY] anatomy:
     * p1 ~= tp1_sum, e.g. p1=345.5ms tile sum/max=341.4/20.5 --
     * four independent tiles that ran serially). See step 2b. */
    /* 1. chain duty: the decode-order critical path.
 * A1: E-lanes (lane >= pw) never take it -- the spine must
     * not run at E-core speed; they stick to parallel tickets. */
    if (!(flags & FFW_SKIP_CHAIN) &&
        !(g_ff.pw > 0 && lane >= g_ff.pw) &&
        !__atomic_load_n(&g_ff.chain_busy, __ATOMIC_ACQUIRE))
        ff_chain_duty(lane);       /* takes the duty only if ready */
    /* 1.5: deferred motion-field estimation (critical path:
     * the node's gates/recon cannot start before it) */
    if (!(flags & FFW_SKIP_EST))
        ff_est_duty();
    /* 1.6 progressive motion-field
     * estimation -- the pending bands of the node at the chain
     * cursor. Lane pumps drain them all (the sooner the grid is
     * final, the sooner every tile is claimable); the caller's
     * light pump runs ONE band (~0.1 ms at 4K) to keep its
     * latency-bounded contract. */
    if (ff_est_cont(flags & FFW_SKIP_EST)) did = 1;
    /* 2. phase-1 tickets, newest ARMED node first (the chain head).
     * Under commit-advancing chain semantics the chain cursor sits
     * ON the armed-but-uncommitted node: armed P1 nodes live in
     * [chain_seq, submit_seq). THE TENTH ROUND: this step moved
     * ABOVE the LF/recon help (see the top-of-function note) --
     * P1 is the chain's serial floor, it preempts. Correctness is
     * order-free: tiles are independent (private CDF + scratch,
     * LPT claim order, error aggregation by absolute tile number),
     * so WHICH lane takes WHICH tile WHEN cannot change bytes. */
    int chn = __atomic_load_n(&g_ff.chain_seq, __ATOMIC_ACQUIRE);
    int sub = __atomic_load_n(&g_ff.submit_seq, __ATOMIC_ACQUIRE);
    for (int s = sub - 1; s >= chn; s--) {
        ff_node_t *n = ff_node_seq(s);
        if (!n) continue;
        if (__atomic_load_n(&n->state, __ATOMIC_ACQUIRE) == FFN_P1) {
            if (ff_try_p1(n, lane)) { did = 1; break; }
        }
    }
    /* 2b. the LF job board (was step 0 through the ninth round):
     * a lane holding filter_node published a ticket machine;
     * helping here replaces the private LF pool's worker set with
     * the lanes that remain after the P1 tickets -- the LF thread
     * still ALWAYS drains its own jobs, so the worst case remains
     * the certified sequential filter shape. The BANDED board
     * (region-gated nodes) has the same contract -- its band jobs
     * run on whichever lanes arrive. */
    if (av1_lf_board_help_all()) did = 1;
    if (av1_bb_help_all()) did = 1;
    /* 2.5: the gate-bind scan (region-gated recon): a writer's
     * FFN_LF/FILTERED window is exactly when a GATED reader's gate
     * can open early -- run the (light, pix_lock'd) scan every
     * pass so the window is never missed between chain steps and
     * pixel commits. SILENT: the per-pass wake would be a token
     * storm (the foundry measured 2x wall when every pass posted);
     * a pass that actually opened a gate is followed by scan_recon
     * in THIS pass, and the opened node's own LF-claim/commit sites
     * post the real wakes. */
    ff_bind_duty_quiet();
    /* 3. gates / recon bands / loop filters (oldest first) */
    if (ff_scan_recon(lane)) did = 1;
    /* 4. pixel commits (decode-order chain) */
    if (ff_pixel_duty(lane)) did = 1;
    return did;
}

static int ff_find_work(int lane) {
    /* r24 TEST HOOKS (rig + dev validation; production-inert, same
     * shape as BRAN_DBG_COLLECTMS).  Two knobs, one clock:
     *
     * BRAN_FFTESTWEDGE=<seconds> stops every lane (and the caller
     * pump) from finding work once the process is older than that
     * -- the dependency-stuck wedge class (no unit runs, gates
     * never open).  0 wedges from the first call (the open-probe
     * path: the 10s sync bound marks the latch, the probe's retry
     * round creates a SEQUENTIAL decoder, the file opens).  NOTE:
     * the coordinator fallback (co_pending) absorbs a LATE wedge on
     * wide shapes -- an existing defense; the t=0 form (sample 0
     * stuck before any fallback engages) is the reproducible one.
     *
     * BRAN_FFTESTWEDGE_LATCH=<seconds> marks the latch at that age
     * with the lanes still healthy -- the deterministic exercise of
     * the video thread's recovery leg (submit -> AV1SUBMIT_WEDGED
     * -> the hard codec reset at the previous keyframe -> the
     * sequential lane), no 35s detector wait needed.
     *
     * Stop is unaffected by either: lanes sleep, the stop tokens
     * wake them, the loop top exits. */
    static double wedge_at_s = -2.0, latch_at_s = -2.0, t0 = -1.0;
    if (wedge_at_s == -2.0) {
        const char *e = getenv("BRAN_FFTESTWEDGE");
        const char *l = getenv("BRAN_FFTESTWEDGE_LATCH");
        wedge_at_s = (e && *e) ? atof(e) : -1.0;
        latch_at_s = (l && *l) ? atof(l) : -1.0;
        t0 = ff_now_ms();
    }
    if (latch_at_s >= 0.0 && ff_now_ms() - t0 > latch_at_s * 1000.0)
        av1ff_wedge_mark("test-latch");
    if (wedge_at_s >= 0.0 && ff_now_ms() - t0 > wedge_at_s * 1000.0)
        return 0;
    return ff_find_work_ex(lane, 0);
}

/* ---- the dedicated LF thread -------------------------
 * Wide foundries (lanes > 4) historically ran the whole filter stage
 * (deblock + CDEF) INSIDE the claiming lane's ff_scan_recon call:
 * the lane spins in lf_run_jobs_board's wait loop while the other
 * lanes -- busy with the next nodes' recon bands -- help only at
 * their next find_work pass. The on-box log measured the result:
 * lf_serial == deblock+cdef (parallelism ~1, ~14ms of a ~30ms frame
 * wall at 4K60 on the 6-lane i3). The LF thread breaks the
 * serialization without touching the claim protocol: the publishing
 * lane only transitions the node to FFN_LF and moves on; the LF
 * thread -- a worker whose ENTIRE job is this state -- runs
 * av1ff_filter_node (which still publishes the board, so
 * passing lanes help with band tickets exactly as before) and
 * publishes FFN_FILTERED.
 *
 * WHY THIS IS SAFE (same invariants the lane path relies on):
 * - av1ff_filter_node is per-instance by construction ( filter
 *   scratch lives on the av1dec_t), and node instances are
 *   independent -- the classic path already runs it on ANY lane.
 * - FFN_LF nodes are pinned in the ring (the recycler and the pixel
 *   cursor only pass READY/ERR/IDLE/FILTERED), so the node and its
 *   instance stay alive for the whole filter run.
 * - The LF thread is the ONLY FFN_LF -> FILTERED writer when it is
 *   on (the lane path never sees a node in FFN_LF it can claim: the
 *   publication is the handoff), so exactly one filter_node runs.
 * - Teardown sets stop BEFORE the joins; a mid-filter run finishes
 *   (bounded, ~one frame's LF) and the loop exits on the next
 *   iteration. lf_wake is posted at stop so the sleep path exits.
 * - Lost-wake-free: the publication site posts lf_wake AFTER the
 *   state store; if the LF thread is mid-scan it finds the node on
 *   its rescan, and if it already decided to sleep the sem's token
 *   count covers the post. */
static int ff_lf_thread_on(void) {
    return g_ff.started && g_ff.lf_th_on &&
           !__atomic_load_n(&g_ff.stop, __ATOMIC_ACQUIRE);
}

/* spawn-time decision: lanes > 4 (exactly where turned the
 * foundry lfpipe OFF -- narrow foundries keep the proven / 
 * overlap and must not pay a second LF worker). BRAN_NO_LFLANE=1
 * restores the classic inline-LF shape; BRAN_LFLANE=1 forces the
 * thread at any lane count (the rig gate twin). */
static int ff_lf_thread_want(int lanes) {
    const char *e = getenv("BRAN_NO_LFLANE");
    if (e && *e && strcmp(e, "0")) return 0;
    e = getenv("BRAN_LFLANE");
    if (e && *e && strcmp(e, "0")) return 1;
    return lanes > 4;
}

static int ff_lf_duty(void) {
    int did = 0;
    int from = __atomic_load_n(&g_ff.ev_seq, __ATOMIC_ACQUIRE);
    int to = __atomic_load_n(&g_ff.submit_seq, __ATOMIC_ACQUIRE);
    for (int s = from; s < to && s - from < FF_MAX_NODES; s++) {
        ff_node_t *n = ff_node_seq(s);
        if (!n) continue;
        if (__atomic_load_n(&n->state, __ATOMIC_ACQUIRE) != FFN_LF)
            continue;
        FFT("lf thread seq=%d\n", s);
#ifdef BRAN_TELEM
        int64_t bt_l0 = av1_bt_now_us();
#endif
        av1ff_filter_node(n);
#ifdef BRAN_TELEM
        __sync_fetch_and_add(&g_av1_bt.lf_thread_us,
                             av1_bt_now_us() - bt_l0);
#endif
        __atomic_store_n(&n->state, FFN_FILTERED, __ATOMIC_RELEASE);
        did = 1;
        av1ff_wake();
    }
    return did;
}

static void ff_lf_thread_body(void) {
    AV1_PROF_OFF();
    ff_trace_lane = -1;   /* FFT labels; never a lane */
    while (!__atomic_load_n(&g_ff.stop, __ATOMIC_ACQUIRE)) {
        __sync_fetch_and_add(&g_ff.lf_hb, 1);
        int did = ff_lf_duty();
        if (!did) {
            /* re-check once to close the lost-wake window, then sleep */
            if (!ff_lf_duty())
                ff_sem_wait(&g_ff.lf_wake);
        }
    }
}

#ifdef _WIN32
static DWORD WINAPI ff_lf_thread(LPVOID arg) {
    (void)arg;
    ff_lf_thread_body();
    return 0;
}
#else
static void *ff_lf_thread(void *arg) {
    (void)arg;
    ff_lf_thread_body();
    return NULL;
}
#endif

static void ff_lane_loop(int lane) {
    /* AV1_PROFILE builds no longer segfault with the foundry
     * active -- lane threads (incl. caller-lane 0) must not touch
 * the shared prof depth stack (the war story: crash at
     * >= ~21 stress4k frames). The drill-down instrument keeps its
     * BRAN_FOUNDRY=0 semantics; this only stops the race. */
    AV1_PROF_OFF();
    ff_trace_lane = lane;
#ifdef BRAN_TELEM
    /* lane utilization. busy = productive work found, scan =
     * workless sweeps (contention/dependency stalls), idle = sem
     * sleeps. Lane 0 is the caller (no sleeps; its scan time is the
     * pump overhead). */
    while (!__atomic_load_n(&g_ff.stop, __ATOMIC_ACQUIRE)) {
        __sync_fetch_and_add(&g_ff.lane_hb[lane], 1);
        int64_t t0 = av1_bt_now_us();
        int did = ff_find_work(lane);
        int64_t t1 = av1_bt_now_us();
        if (did) {
            __sync_fetch_and_add(&g_av1_bt.lane_busy_us[lane], t1 - t0);
            __sync_fetch_and_add(&g_av1_bt.lane_jobs[lane], 1);
        } else {
            /* re-check once to close the lost-wake window, then sleep */
            int64_t t2 = av1_bt_now_us();
            int did2 = ff_find_work(lane);
            int64_t t3 = av1_bt_now_us();
            if (did2) {
                __sync_fetch_and_add(&g_av1_bt.lane_busy_us[lane],
                                     t3 - t2);
                __sync_fetch_and_add(&g_av1_bt.lane_jobs[lane], 1);
            } else {
                __sync_fetch_and_add(&g_av1_bt.lane_scan_us[lane],
                                     t3 - t0);
                if (lane > 0) {
                    int64_t t4 = av1_bt_now_us();
                    /* advertise the sleep so the next transition
                     * wakes ALL sleepers (see av1ff_wake) */
                    __sync_fetch_and_add(&g_ff.lanes_sleeping, 1);
                    ff_sem_wait(&g_ff.wake);
                    __sync_fetch_and_sub(&g_ff.lanes_sleeping, 1);
                    __sync_fetch_and_add(&g_av1_bt.lane_idle_us[lane],
                                         av1_bt_now_us() - t4);
                }
            }
        }
    }
#else
    while (!__atomic_load_n(&g_ff.stop, __ATOMIC_ACQUIRE)) {
        __sync_fetch_and_add(&g_ff.lane_hb[lane], 1);
        if (!ff_find_work(lane)) {
            /* re-check once to close the lost-wake window, then sleep */
            if (!ff_find_work(lane)) {
                if (lane > 0)
                    __sync_fetch_and_add(&g_ff.lanes_sleeping, 1);
                ff_sem_wait(&g_ff.wake);
                if (lane > 0)
                    __sync_fetch_and_sub(&g_ff.lanes_sleeping, 1);
            }
        }
    }
#endif
}

#ifdef _WIN32
static DWORD WINAPI ff_thread(LPVOID arg) {
    ff_lane_loop((int)(intptr_t)arg);
    return 0;
}
#else
static void *ff_thread(void *arg) {
    ff_lane_loop((int)(intptr_t)arg);
    return NULL;
}
#endif


/* ---- chain duty: header + setup (+ sef meta) for the next node ---- */
/* deferred motion-field estimation duty. At most one node is
 * ever FFN_EST (the chain cursor parks on it), so the scan is one
 * comparison in practice. After the est, the node takes exactly the
 * state the chain would have given it. */
/* ---- progressive motion-field estimation ----
 * The chain step plans the frame's projection walks (av1_est_begin)
 * and leaves the grid pending: est_rows = its 8x8 row count,
 * est_row = 0. Lanes replay the plan in bands of AV1_EST_BAND_ROWS
 * rows (av1_est_band: every walk over the band, then the band's
 * sentinel fill) and publish the frontier with a release store; a
 * tile is claimable once est_row covers its bottom row (ff_p1_claim
 * loads the frontier with acquire, so its thread sees every cell the
 * runner stored). Rows are independent by the projection's own bounds
 * rule (a source 8x8 row writes only its 8-row group), so the
 *
 * Concurrency: ONE runner per node (est_run CAS). The runner holds no
 * lock, so the quiesce paths below (node ERR / recycle) only need the
 * abort flag + a bounded wait for the current band. The borrow of the
 * coordinator's slot arrays spans chain step .. last tile: no
 * commit_meta can run in that window (the chain cursor parks on the
 * window is closed under chain_lock (ff_est_close) before the cursor
 * can advance. */
#define AV1_EST_BAND_ROWS 8
static int ff_est_advance(ff_node_t *n, int all) {
    av1dec_t *inst = n->inst;
    if (!__sync_bool_compare_and_swap(&n->est_run, 0, 1)) return 0;
    int ran = 0;
    for (;;) {
        int y0 = __atomic_load_n(&n->est_row, __ATOMIC_ACQUIRE);
        if (y0 >= n->est_rows || n->est_abort) break;
        int y1 = y0 + AV1_EST_BAND_ROWS;
        if (y1 > n->est_rows) y1 = n->est_rows;
#ifdef BRAN_TELEM
        int64_t bt_e0 = av1_bt_now_us();
#endif
        av1_est_band(inst, &inst->est_plan, y0, y1);
#ifdef BRAN_TELEM
        av1_bt_add(BT_EST, av1_bt_now_us() - bt_e0, n->sample_idx);
        if (y1 >= n->est_rows && n->sample_idx >= 0 && inst->cen_mfmv)
            av1_bt_census(n->sample_idx, 0, 0, inst->cen_mfmv);
#endif
        __atomic_store_n(&n->est_row, y1, __ATOMIC_RELEASE);
        ran++;
        av1ff_wake();   /* more tiles just became claimable */
        if (!all) break;
    }
    if (__atomic_load_n(&n->est_row, __ATOMIC_ACQUIRE) >= n->est_rows)
        av1_est_end(inst);
    __atomic_store_n(&n->est_run, 0, __ATOMIC_RELEASE);
    return ran;
}

/* stop + join the runner (no lock required; the runner holds none) */
static void ff_est_wait(ff_node_t *n) {
    if (!n->est_rows) return;
    if (__atomic_load_n(&n->est_row, __ATOMIC_ACQUIRE) < n->est_rows)
        n->est_abort = 1;
    while (__atomic_load_n(&n->est_run, __ATOMIC_ACQUIRE)) { }
}

/* chain_lock held: join the runner and end the borrow window (the
 * shared-scratch bind may grow its allocation -- chain-serialized in
 * outside the chain step). */
static void ff_est_close(ff_node_t *n) {
    if (!n->est_rows) return;
    ff_est_wait(n);
    if (n->inst)
        av1ff_saved_scratch_bind(n->inst);
}

static int ff_est_cont(int light) {
    int did = 0;
    int chn = __atomic_load_n(&g_ff.chain_seq, __ATOMIC_ACQUIRE);
    int sub = __atomic_load_n(&g_ff.submit_seq, __ATOMIC_ACQUIRE);
    for (int s = chn; s < sub && s - chn < FF_MAX_NODES; s++) {
        ff_node_t *n = ff_node_seq(s);
        if (!n || !n->est_rows) continue;
        int st = __atomic_load_n(&n->state, __ATOMIC_ACQUIRE);
        if (st != FFN_GATED && st != FFN_P1) continue;
        if (__atomic_load_n(&n->est_row, __ATOMIC_ACQUIRE) >= n->est_rows)
            continue;
        FFT("est band seq=%d rows=%d/%d\n", n->seq, n->est_row, n->est_rows);
        if (ff_est_advance(n, !light)) did = 1;
    }
    return did;
}

/* the per-tile claim. Pre-15: a fetch-and-add ticket over the LPT
 * order. the first UNCLAIMED ticket in that same order whose
 * rows are below the estimation frontier -- with the grid complete
 * (or never pending) this is exactly the old ticket sequence; while
 * bands are pending, tiles of not-yet-final rows are skipped and stay
 * claimable later. */
static int ff_p1_claim(ff_node_t *n) {
    for (;;) {
        unsigned long long bm = __atomic_load_n(&n->p1_taken,
                                                __ATOMIC_ACQUIRE);
        int fr = __atomic_load_n(&n->est_row, __ATOMIC_ACQUIRE);
        unsigned long long avail = ~bm;
        int pick = -1;
        while (avail) {
            int t = __builtin_ctzll(avail);
            if (t >= n->p1_tasks) break;
            if (fr >= n->est_rows) { pick = t; break; }
            int need = n->inst->fr.mi_row_starts[n->descs[t].tile_row + 1] >> 1;
            if (need <= fr) { pick = t; break; }
            avail &= avail - 1;
        }
        if (pick < 0) return -1;
        if (__sync_bool_compare_and_swap(&n->p1_taken, bm,
                                         bm | (1ULL << pick)))
            return pick;
    }
}

static void ff_est_duty(void) {
    int chn = __atomic_load_n(&g_ff.chain_seq, __ATOMIC_ACQUIRE);
    int sub = __atomic_load_n(&g_ff.submit_seq, __ATOMIC_ACQUIRE);
    for (int s = chn; s < sub && s - chn < FF_MAX_NODES; s++) {
        ff_node_t *n = ff_node_seq(s);
        if (!n) continue;
        if (__atomic_load_n(&n->state, __ATOMIC_ACQUIRE) != FFN_EST)
            continue;
        if (!ff_cas(&n->est_claim, 0, 1)) return;  /* claimed */
        FFT("est seq=%d\n", n->seq);
        av1ff_node_run_est(n, g_ff.co);
        int next = n->fused ? FFN_GATED : FFN_P1;
#ifdef BRAN_TELEM
        if (next == FFN_GATED) n->bt_t_gated = ff_now_ms();
#endif
        __atomic_store_n(&n->state, next, __ATOMIC_RELEASE);
        ff_bind_duty();   /* gates may already be open */
        av1ff_wake();
        return;
    }
}

static void ff_chain_duty(int lane) {
    if (!ff_cas(&g_ff.chain_busy, 0, 1)) return;
    (void)lane;
    for (;;) {
        int seq = __atomic_load_n(&g_ff.chain_seq, __ATOMIC_ACQUIRE);
        ff_node_t *n = ff_node_seq(seq);
        if (!n || __atomic_load_n(&n->state, __ATOMIC_ACQUIRE) != FFN_WAIT) {
            /* the chain-cursor strand fix. The old code
             * BREAKED here unconditionally. That is right for the
             * in-progress PRE-commit states (WAIT = unstepped, EST /
             * P1 = a lane owns the pending commit and advances the
             * cursor itself) -- but a node at the cursor in any POST-
             * commit state (GATED onward: bind_refs done means
             * commit_meta already ran; plus ERR/READY) has already
             * completed everything the chain owes it, and its cursor
 * advance was simply LOST (the rapid-seek
             * deadlock: chn frozen at N with node N in FFN_RECON
             * while the caller waited for N's event). Advance past
             * it. Decode order is safe: everything < chain_seq has
             * committed its metadata. */
            if (n) {
                int st = __atomic_load_n(&n->state,
                                         __ATOMIC_ACQUIRE);
                /* FFN_RECON only means "committed" for
                 * fused=2 nodes (their P1 completion commits and
                 * sets decode_done BEFORE the RECON store). For
                 * fused=1 (intrabc) and co-pending (seq_fallback)
                 * nodes, RECON means "bound, decode + commit_meta
                 * still PENDING" -- their own completion paths
                 * advance the cursor AFTER commit_meta. Advancing
                 * here on a bare RECON observation raced those paths:
                 * the next node's chain step (its est borrow + CDF/
                 * bank snapshot) read PRE-COMMIT slot state and the
                 * decode landed on stale motion fields -- the
                 * rapid-seek corruption class (detcheck: a fresh
                 * foundry session after churn corrupted the first
                 * inter frames ~50% on a warm lane; the bank-hash
                 * divergence fired at the first two-frame sample).
                 * decode_done is the per-class commit witness: it
 * is set before RECON only where the advance
                 * is the intended mechanism, and the LF/FILTERED/
                 * READY/ERR states below remain post-commit for
                 * every class (fused=1's LF gate requires
                 * decode_done; co nodes jump RECON->READY). */
                if ((st == FFN_RECON
                     && __atomic_load_n(&n->decode_done,
                                        __ATOMIC_ACQUIRE))
                    || st == FFN_LF
                    || st == FFN_FILTERED || st == FFN_READY
                    || st == FFN_ERR
                    || (st == FFN_GATED && !n->fused)) {
                    __atomic_store_n(&g_ff.chain_seq, seq + 1,
                                     __ATOMIC_RELEASE);
                    FFT("chain seq=%d state=%d post-commit: "
                        "advance\n", seq, st);
                } else if (st == FFN_GATED && n->fused) {
                    /* the fused node's decode claim never
 * landed (the rapid-seek strand: chn frozen
                     * on a GATED fused node while the caller waits
                     * for its event). ERR it after a generous grace
                     * window -- ERR is the corrupt-packet semantics
                     * (gates open on it, the sample's span conceals,
                     * the resync machinery re-lands exactly). */
                    long now = ff_now_ms();
                    if (now - n->gated_ms > 500) {
                        if (getenv("FF_ERRTRACE"))
                            fprintf(stderr, "FF ERRtrace fused-GATED "
                                    "strand seq=%d smp=%d %ldms\n",
                                    seq, n->sample_idx,
                                    now - n->gated_ms);
                        __atomic_store_n(
                            &g_ff.smp_err[n->sample_idx & 1023], 1,
                            __ATOMIC_RELAXED);
                        ff_est_wait(n);   
                        n->t_ready = ff_now_ms();
                        __atomic_store_n(&n->state, FFN_ERR,
                                         __ATOMIC_RELEASE);
                        __atomic_store_n(&g_ff.chain_seq, seq + 1,
                                         __ATOMIC_RELEASE);
                        FFT("chain seq=%d fused-GATED stranded "
                            "%ldms: ERR\n", seq, now - n->gated_ms);
                    }
                }
            }
            break;
        }
        if (__atomic_load_n(&g_ff.smp_err[n->sample_idx & 1023],
                            __ATOMIC_RELAXED)) {
            if (getenv("FF_ERRTRACE"))
                fprintf(stderr, "FF ERRtrace chain refusal seq=%d "
                        "smp=%d (smp_err set)\n", seq, n->sample_idx);
            n->t_ready = ff_now_ms();
            __atomic_store_n(&n->state, FFN_ERR, __ATOMIC_RELEASE);
            __atomic_store_n(&g_ff.chain_seq, seq + 1,
                             __ATOMIC_RELEASE);
            continue;
        }
        int rc;
#ifdef BRAN_TELEM
        int64_t bt_c0 = av1_bt_now_us();
#endif
        /* the chain step's coordinator work runs
         * under chain_lock. av1ff_chain_step parses the frame header
         * INTO the coordinator, runs the SEF-of-key fixup (frame_ctx
         * / ref_order_hint / saved_* writes), snapshots the slot
         * metadata + segcopy + CDF context out of it, and (the
 * inline est, the default path since) reads the
         * borrowed saved_mvs / saved_ref_frames arrays -- all
         * coordinator state that commit_meta (p1-completion, under
 * chain_lock) writes. The "cursor contract" claimed
         * chain_busy ordering covered it; the lock closes the
         * remaining torn-read windows by construction (the est is
         * now a pure function of commit-atomic state). Lock order:
 * chain_lock -> buf3 bank lock, the nesting the 
         * skip_p1/bind_refs path already established. */
        ff_lock(&g_ff.chain_lock);
        rc = av1ff_chain_step(n, g_ff.co, g_ff.slot_writer_seq);
        ff_unlock(&g_ff.chain_lock);
#ifdef BRAN_TELEM
        av1_bt_add(BT_CHAIN, av1_bt_now_us() - bt_c0, n->sample_idx);
        if (rc == 0 && !n->is_sef && !n->no_decode)
            av1_bt_unit(n->sample_idx, n->nt,
                        g_ff.co->fr.frame_type);
#endif
        /* gate list from the step-recorded binding-source seqs
         * (used by both the split and fused flows); the node's own
         * seq can never appear (bind_src was recorded pre-commit).
         * seq_fallback nodes decode ON the coordinator: they gate on
         * EVERY live earlier node (the coordinator decode reads the
         * live slot bindings, so all earlier pixel commits must be
         * in). */
        if (rc == 0 && !n->is_sef && !n->no_decode) {
            n->ngates = 0;
            if (n->seq_fallback) {
                int evs = __atomic_load_n(&g_ff.ev_seq,
                                          __ATOMIC_ACQUIRE);
                for (int s2 = evs; s2 < seq && n->ngates < 9; s2++) {
                    ff_node_t *p = ff_node_seq(s2);
                    if (p && p->seq == s2)
                        n->gate_seq[n->ngates++] = s2;
                }
            } else {
                for (int s = 0; s < AV1_NUM_REF_FRAMES; s++) {
                    int wseq = n->bind_src_seq[s];
                    if (wseq < 0 || wseq == n->seq) continue;
                    int dup = 0;
                    for (int k = 0; k < n->ngates; k++)
                        if (n->gate_seq[k] == wseq) { dup = 1; break; }
                    if (!dup && n->ngates < 9)
                        n->gate_seq[n->ngates++] = wseq;
                }
            }
            /* REGION GATE eligibility, decided once here (the chain
             * step has settled the fused class and the board arm):
             * the task-split path only (fused==0, the default lane),
             * the v4 NATIVE geometry only (fit_sh==0 -- the folded
             * pins v2/v3/v6 keep the whole-frame gate), no lfpipe
             * bracket (that is the narrow-foundry overlap shape and
             * owns the filter scheduling), no coordinator fallback,
             * no SEF, and the BRAN_NORGATE kill switch off. */
            n->rgate = (n->fused == 0 && n->inst &&
                        n->inst->fit_sh == 0 &&
                        !n->inst->lfpipe.armed &&
                        av1ff_lf_thread_planned() &&
                        !n->seq_fallback &&
                        !ff_rgate_env()) ? 1 : 0;
        }
        if (rc == 1) {
            /* geometry change: flush every earlier node to READY,
             * rebuild the coordinator's slot bank, then retry */
            int blocked = 0;
            for (int s = seq - 1; s >= 0 && s >= seq - FF_MAX_NODES;
                 s--) {
                ff_node_t *p = ff_node_seq(s);
                if (!p) continue;
                int st = __atomic_load_n(&p->state, __ATOMIC_ACQUIRE);
                if (st < FFN_READY && st != FFN_ERR) { blocked = 1; break; }
            }
            if (!blocked) {
                /* the slot-bank rebuild mutates the
                 * coordinator's bank -- same writer lock. */
                int ab_rc;
                ff_lock(&g_ff.chain_lock);
                ab_rc = av1ff_alloc_slot_bank(g_ff.co, n->flush_w,
                                              n->flush_h);
                ff_unlock(&g_ff.chain_lock);
                if (ab_rc != 0) {
                    n->t_ready = ff_now_ms();
                    __atomic_store_n(&n->state, FFN_ERR, __ATOMIC_RELEASE);
                    __atomic_store_n(&g_ff.chain_seq, seq + 1,
                                     __ATOMIC_RELEASE);
                    break;
                }
            }
            break;   /* duty released; retried on the next pass */
        }
        int chain_done = 0;
        if (rc != 0) {
            n->t_ready = ff_now_ms();
            __atomic_store_n(&n->state, FFN_ERR, __ATOMIC_RELEASE);
            chain_done = 1;
        } else if (n->is_sef) {
            /* show_existing: gated on the shown slot's writer; the
             * snapshot runs at gate-open (final pixels) */
            if (n->ngates > 0) {
#ifdef BRAN_TELEM
                n->bt_t_gated = ff_now_ms();
#endif
                __atomic_store_n(&n->state, FFN_GATED,
                                 __ATOMIC_RELEASE);
            } else {
                if (av1ff_sef_snapshot(n, g_ff.co) == 0) {
                    ff_grid_release(n);   
                    ff_arena_release(n); 
                    if (n->inst) av1ff_pack_down(n->inst); /* r16 */
                    n->t_ready = ff_now_ms();
                    __atomic_store_n(&n->state, FFN_READY,
                                     __ATOMIC_RELEASE);
                } else {
                    n->t_ready = ff_now_ms();
                    __atomic_store_n(&n->state, FFN_ERR,
                                     __ATOMIC_RELEASE);
                }
            }
            chain_done = 1;
        } else if (n->no_decode) {
            ff_grid_release(n);   /* no-decode nodes are done */
            ff_arena_release(n); /* (no-op: never decoded) */
            if (n->inst) av1ff_pack_down(n->inst); /* no-op: no maps */
            n->t_ready = ff_now_ms();
            __atomic_store_n(&n->state, FFN_READY, __ATOMIC_RELEASE);
            chain_done = 1;
        } else if (n->skip_p1) {
            /* corrupt-size fallback: the chain ran the sequential
             * group decoder (entropy + recon complete); commit now,
             * then filters */
            ff_lock(&g_ff.chain_lock);
            int st = __atomic_load_n(&n->state, __ATOMIC_ACQUIRE);
            if (st == FFN_WAIT) {
                if (!n->no_commit)
                    av1ff_commit_meta(n, g_ff.co, g_ff.slot_writer_seq);
                if (n->ngates == 0 &&
                    av1ff_bind_refs(n, g_ff.co) == 0)
                    __atomic_store_n(&n->state, FFN_RECON,
                                     __ATOMIC_RELEASE);
                else if (n->ngates != 0) {
#ifdef BRAN_TELEM
                    n->bt_t_gated = ff_now_ms();
#endif
                    __atomic_store_n(&n->state, FFN_GATED,
                                     __ATOMIC_RELEASE);
                }
                else {
                    n->t_ready = ff_now_ms();
                    __atomic_store_n(&n->state, FFN_ERR,
                                     __ATOMIC_RELEASE);
                }
            }
            ff_unlock(&g_ff.chain_lock);
            chain_done = 1;
            ff_bind_duty();
        } else if (n->need_est) {
            /* est deferred to a lane (default fused path);
             * ff_est_duty moves the node on to GATED */
            __atomic_store_n(&n->state, FFN_EST,
                             __ATOMIC_RELEASE);
        } else if (n->fused) {
            /* intrabc / twin: the ENTIRE decode runs post-bind (the
             * fused path predicts from the reference planes inside
             * phase 1); arm it as gate-waiting recon work. The
             * metadata commit (and the chain advance) happen after
 * that decode completes. stamp the wait's onset --
             * the strand escape below ERRs a fused node whose claim
 * never lands (the rapid-seek wedge class). */
            n->gated_ms = ff_now_ms();
#ifdef BRAN_TELEM
            n->bt_t_gated = ff_now_ms();
#endif
            __atomic_store_n(&n->state, FFN_GATED, __ATOMIC_RELEASE);
        } else {
            __atomic_store_n(&n->state, FFN_P1, __ATOMIC_RELEASE);
        }
        FFT("chain seq=%d -> state=%d\n", seq, n->state);
        if (chain_done) {
            __atomic_store_n(&g_ff.chain_seq, seq + 1,
                             __ATOMIC_RELEASE);
            /* gated SEF nodes (and anything else that became ready
             * on this step) need the bind/snapshot scan even when no
             * pixel commit follows */
            ff_bind_duty();
        } else {
            /* fused frames wait for bindings (possibly trivially
             * satisfied) before their decode can run */
            ff_bind_duty();
            break;   /* the cursor advances at this node's commit */
        }
        av1ff_wake();
        if (n->is_sef || n->no_decode) {
            ff_ev_walk();
            ff_recycle_check(n);
        }
    }
    __atomic_store_n(&g_ff.chain_busy, 0, __ATOMIC_RELEASE);
}

/* ---- phase 1 (entropy + task log; the last finisher commits) ---- */
static int ff_try_p1(ff_node_t *n, int lane) {
    int t = ff_p1_claim(n);   /* frontier-aware ticket */
    if (t < 0) return 0;   /* nothing claimable yet */
    FFT("p1 claim seq=%d tile=%d lane=%d\n", n->seq, t, lane);
    /* THE ELEVENTH ROUND, part A -- the first-ticket stamp + the
     * first-ticket WAKE. The stamp (CAS 0->now) is the honest p1
     * wall's origin; the last finisher publishes now-stamp into
     * the sample telemetry (av1_bt_p1wall). The WAKE: the FIRST
     * handout of a node's tickets posts one wake -- every sleeping
     * lane learns the tickets exist NOW, whatever path armed them
     * (the chain step's FFN_P1, the quiet scan's fused-split gate
     * open, the hybrid board arm). One post per node, not per
     * ticket: no storm. On the 2-core rig the oversubscribed lanes
     * never sleep, so a missed wake there costs nothing -- on the
     * field's 6 idle cores a missed wake is the whole frame's
     * entropy serializing onto one lane. */
    {
#ifdef BRAN_TELEM
        int64_t now_us = av1_bt_now_us();
        if (__sync_bool_compare_and_swap(&n->p1_t_first_us, 0,
                                         now_us))
            av1ff_wake();
#else
        /* non-TELEM builds (the public exe) still get the wake (it
         * is behavior, not telemetry) -- the sentinel stamp is 1. */
        if (__sync_bool_compare_and_swap(&n->p1_t_first_us, 0, 1))
            av1ff_wake();
#endif
    }
    /* diag: tile-wall trace (FF_TRACE=2 shows claim + done with
     * timestamps, so the overlap -- or the lack of it -- between one
     * node's two tile tickets is directly readable from the log; the
     * two clock reads per tile are noise at tile scale). */
    double p1_diag_t0 = ff_now_ms();
    if (n->fused == 1) {
        /* intrabc frames: tiles are not independent (cross-tile MC
         * from the partially decoded frame) -- one task runs every
         * tile inline on a single lane */
#ifdef BRAN_TELEM
        int64_t bt_p0 = av1_bt_now_us();
#endif
        for (int k = 0; k < n->nt; k++) {
            if (av1ff_p1_tile(n->inst, lane, &n->descs[k], -1) != 0) {
                if (n->descs[k].tile_num < n->first_err)
                    n->first_err = n->descs[k].tile_num;
                break;
            }
        }
#ifdef BRAN_TELEM
        av1_bt_add(BT_P1, av1_bt_now_us() - bt_p0, n->sample_idx);
#endif
        FFT("p1 done seq=%d alltiles lane=%d took=%.2fms\n",
            n->seq, lane, ff_now_ms() - p1_diag_t0);
    } else if (n->fused == 2) {
        /* fused-split: ONE tile, inline entropy+recon (the 
         * kernel; board_slot -1 = no task log). Tiles of a frame are
         * independent (non-intrabc), so per-tile tasks parallelize
         * the decode across lanes exactly like the split's phase-1
         * tickets did. */
#ifdef BRAN_TELEM
        int64_t bt_p0 = av1_bt_now_us();
#endif
        if (av1ff_p1_tile(n->inst, lane, &n->descs[t], -1) != 0) {
            if (n->descs[t].tile_num < n->first_err)
                n->first_err = n->descs[t].tile_num;
        }
#ifdef BRAN_TELEM
        av1_bt_add(BT_P1, av1_bt_now_us() - bt_p0, n->sample_idx);
#endif
        FFT("p1 done seq=%d tile=%d lane=%d took=%.2fms\n",
            n->seq, t, lane, ff_now_ms() - p1_diag_t0);
    } else {
#ifdef BRAN_TELEM
        int64_t bt_p0 = av1_bt_now_us();
#endif
        if (av1ff_p1_tile(n->inst, lane, &n->descs[t], t) != 0) {
            if (n->descs[t].tile_num < n->first_err)
                n->first_err = n->descs[t].tile_num;
        }
#ifdef BRAN_TELEM
        av1_bt_add(BT_P1, av1_bt_now_us() - bt_p0, n->sample_idx);
#endif
        FFT("p1 done seq=%d tile=%d lane=%d took=%.2fms (split)\n",
            n->seq, t, lane, ff_now_ms() - p1_diag_t0);
    }
    /* last finisher: metadata commit + gate bookkeeping (serialized
     * with other commits by the chain lock) */
    int p1l = __sync_sub_and_fetch(&n->p1_left, 1);
    FFT("p1 seq=%d left=%d\n", n->seq, p1l);
    if (p1l == 0) {
        /* THE ELEVENTH ROUND, part B -- publish the honest p1 wall
         * (first ticket handout -> last tile done; the units of one
         * sample accumulate -- see av1_bt_p1wall). The player prints
         * wall/max-tile as tpw= : 1.0 = the tiles ran fully wide, N
         * = fully serial. Guarded by p1_t_first_us != 0 (a node
         * that never handed a ticket -- the skip_p1 class -- reads
         * as no wall). */
#ifdef BRAN_TELEM
        {
            int64_t t0p = __atomic_load_n(&n->p1_t_first_us,
                                          __ATOMIC_RELAXED);
            if (t0p > 0)
                av1_bt_p1wall(n->sample_idx,
                              av1_bt_now_us() - t0p);
        }
#endif
        ff_lock(&g_ff.chain_lock);
        int st = __atomic_load_n(&n->state, __ATOMIC_ACQUIRE);
        {
        static int pt_on = -1;
        if (pt_on < 0) pt_on = (getenv("BRAN_P1TRACE") != NULL);
        if (pt_on) {
            static int np1 = 0;
            if (np1++ < 30)
                fprintf(stderr, "P1LAST seq=%d smp=%d st=%d fused=%d "
                        "ferr=%d nt=%d insterr=%d\n", n->seq,
                        n->sample_idx, st, n->fused, n->first_err,
                        n->nt, n->inst ? n->inst->err : -1);
        }
        }
        if (st == FFN_P1) {
            if (n->first_err < 0x7fffffff) {
                /* tile error: stops the sample at the erroring
                 * OBU -- the node errors out and later units of the
                 * same sample are refused by the chain */
                if (getenv("FF_ERRTRACE"))
                    fprintf(stderr, "FF ERRtrace p1 tile seq=%d "
                            "smp=%d first_err=%d\n", n->seq,
                            n->sample_idx, n->first_err);
                __atomic_store_n(&g_ff.smp_err[n->sample_idx & 1023],
                                 1, __ATOMIC_RELAXED);
                av1_lfpipe_abort(n->inst);   /* dead frame,
                 * unblock any lfpipe band claim state */
                ff_est_close(n);   
                n->t_ready = ff_now_ms();
                __atomic_store_n(&n->state, FFN_ERR,
                                 __ATOMIC_RELEASE);
            } else if (n->fused == 2) {
                /* fused-split completion: the decode (entropy +
                 * recon of every tile) just finished INLINE; the
                 * bindings were taken at gate-open (the node was
                 * armed FFN_P1 from FFN_GATED), so there is nothing
                 * left to gate or bind -- commit the decode-derived
                 * metadata, mark the decode done, and hand the node
                 * to the loop-filter stage via FFN_RECON (the scan
                 * path's LF trigger fires on decode_done + zero
                 * pending bands: the board is disarmed). */
                ff_est_close(n);   /* all tiles done = all bands final */
                av1ff_commit_meta(n, g_ff.co, g_ff.slot_writer_seq);
#ifdef BRAN_TELEM
                __sync_fetch_and_add(&g_av1_bt.fused_units, 1);
                av1_bt_syms(n->sample_idx, n->inst ? n->inst->bt_syms
                                                   : 0);
#endif
                __atomic_store_n(&n->decode_done, 1,
                                 __ATOMIC_RELEASE);
                __atomic_store_n(&n->state, FFN_RECON,
                                 __ATOMIC_RELEASE);
            } else {
                av1ff_commit_meta(n, g_ff.co, g_ff.slot_writer_seq);
#ifdef BRAN_TELEM
                /* entropy-grind evidence -- the board's task /
                 * coeff / TU logs ARE the symbol census for this
                 * frame unit (phase 1 just finished). */
                if (n->inst && n->inst->rtboard) {
                    int64_t tk = 0, cf = 0, tu = 0;
                    av1_rt_board_census(n->inst->rtboard, n->nt,
                                        &tk, &cf, &tu);
                    av1_bt_meta(n->sample_idx, tk, cf, tu);
                    __sync_fetch_and_add(&g_av1_bt.tasks, tk);
                    __sync_fetch_and_add(&g_av1_bt.coeffs, cf);
                    __sync_fetch_and_add(&g_av1_bt.tus, tu);
                }
                __sync_fetch_and_add(&g_av1_bt.split_units, 1);
                av1_bt_syms(n->sample_idx, n->inst ? n->inst->bt_syms
                                                   : 0);
#endif
                if (n->ngates == 0) {
                    /* no reference writers: the coordinator's
                     * bindings are already correct for this decode
                     * position (later commits cannot jump the seq
                     * order) -- bind on the spot */
                    FFT("bind seq=%d (ungated)\n", n->seq);
                    if (av1ff_alloc_cur(n->inst) == 0 &&
                        av1ff_bind_refs(n, g_ff.co) == 0)
                        __atomic_store_n(&n->state, FFN_RECON,
                                         __ATOMIC_RELEASE);
                    else {
                        av1_lfpipe_abort(n->inst);   
                        n->t_ready = ff_now_ms();
                        __atomic_store_n(&n->state, FFN_ERR,
                                         __ATOMIC_RELEASE);
                    }
                } else {
#ifdef BRAN_TELEM
                    n->bt_t_gated = ff_now_ms();
#endif
                    __atomic_store_n(&n->state, FFN_GATED,
                                     __ATOMIC_RELEASE);
                }
            }
            /* the chain advances AT THE COMMIT ( contract, every
             * outcome): the next frame's header parse must see this
             * frame's slot updates -- errors included, or the cursor
             * would wedge on the ERR node */
            __atomic_store_n(&g_ff.chain_seq, n->seq + 1,
                             __ATOMIC_RELEASE);
        }
        ff_unlock(&g_ff.chain_lock);
        ff_bind_duty();   /* gates may already be satisfied */
        av1ff_wake();
    }
    return 1;
}

/* ---- gates, bindings, recon bands, loop filters ---- */
/* Gate satisfaction: the writer PIXEL-COMMITTED (READY), or its
 * node slot was recycled / reused by a later seq (only reachable
 * from READY -- the writer finished), or errored. READY == the
 * coordinator's slot binding already holds the writer's final
 * triple, which is exactly what bind_refs takes. Writers are SEQ
 * identities resolved at check time: a stale pointer can never
 * alias a future node. */
static int ff_gates_open(ff_node_t *n) {
    for (int i = 0; i < n->ngates; i++) {
        int wseq = n->gate_seq[i];
        if (wseq < 0) continue;        /* coordinator-owned / none */
        ff_node_t *g = ff_node_seq(wseq);
        if (!g) continue;              /* slot recycled: done */
        int st = __atomic_load_n(&g->state, __ATOMIC_ACQUIRE);
        if (st == FFN_IDLE || st == FFN_ERR) continue;
        if (st < FFN_READY) {
            /* REGION GATE (the v1.0.6 pipeline round): a writer at
             * FFN_LF/FFN_FILTERED has its FINAL TRIPLE published
             * (final_b) and its filtered frontier advancing -- the
             * gate may open for a region-capable reader; the band
             * claims then fence on the frontier instead. Only when
             * BOTH sides are region-capable (reader rgate + writer
             * rgate); otherwise the classic whole-frame READY
             * requirement stands. */
            if (n->rgate && g->rgate &&
                (st == FFN_LF || st == FFN_FILTERED))
                continue;
            return 0;
        }
    }
    return 1;
}

static int ff_scan_recon(int lane) {
    int did = 0;
    int from = __atomic_load_n(&g_ff.ev_seq, __ATOMIC_ACQUIRE);
    int to = __atomic_load_n(&g_ff.submit_seq, __ATOMIC_ACQUIRE);
    for (int s = from; s < to && s - from < FF_MAX_NODES; s++) {
        ff_node_t *n = ff_node_seq(s);
        if (!n) continue;
        int st = __atomic_load_n(&n->state, __ATOMIC_ACQUIRE);
        if (st == FFN_RECON && n->fused && n->seq_fallback &&
            !n->no_commit) {
            /* coordinator decodes ALWAYS run on the calling (main)
 * thread: 's sequential path ran there, and its
             * per-thread staged intra context carries state between
             * frames -- the frozen error-semantics hashes bake that
             * thread identity in. Defer via co_pending; the caller
             * executes it in av1ff_pump. */
            if (ff_cas(&n->decode_claim, 0, 1)) {
                FFT("co decode pending seq=%d\n", n->seq);
                __atomic_store_n(&n->co_pending, 1, __ATOMIC_RELEASE);
                did = 1;
                av1ff_wake();
            }
        }
        if (st == FFN_RECON && n->fused == 1 && !n->no_commit &&
            !n->seq_fallback &&
            (!n->skip_p1 || n->seq_fallback)) {
            /* fused=1 node (intrabc): the whole decode (entropy +
             * prediction) runs HERE, post-bind, on one lane --
             * intrabc tiles are NOT independent (cross-tile MC from
             * the partially decoded frame). Its completion is also
 * the metadata commit point. ( fused==2 nodes NEVER
             * take this path -- they decode via p1 tickets and pass
             * through FFN_RECON already decode_done; re-decoding
             * them here would corrupt the frame.) */
            if (ff_cas(&n->decode_claim, 0, 1)) {
                FFT("fused decode seq=%d fb=%d\n", n->seq,
                    n->seq_fallback);
                {
#ifdef BRAN_TELEM
                    int64_t bt_f0 = av1_bt_now_us();
#endif
                    for (int k = 0; k < n->nt; k++) {
                        if (av1ff_p1_tile(n->inst,
                                          lane < 0 ? 0 : lane,
                                          &n->descs[k], -1) != 0) {
                            if (n->descs[k].tile_num < n->first_err)
                                n->first_err = n->descs[k].tile_num;
                            break;
                        }
                    }
#ifdef BRAN_TELEM
                    av1_bt_add(BT_P1, av1_bt_now_us() - bt_f0,
                               n->sample_idx);
#endif
                }
                ff_lock(&g_ff.chain_lock);
                int st2 = __atomic_load_n(&n->state,
                                          __ATOMIC_ACQUIRE);
                if (st2 == FFN_RECON) {
                    if (n->first_err < 0x7fffffff) {
                        __atomic_store_n(
                            &g_ff.smp_err[n->sample_idx & 1023], 1,
                            __ATOMIC_RELAXED);
                        av1_lfpipe_abort(n->inst);   /* dead
                         * frame, unblock lfpipe claim state */
                        n->t_ready = ff_now_ms();
                        __atomic_store_n(&n->state, FFN_ERR,
                                         __ATOMIC_RELEASE);
                    } else if (n->co_decoded) {
                        /* the coordinator's wrapup already committed
                         * everything; the frame's pixels are final */
                        ff_grid_release(n);   
                        ff_arena_release(n); 
                        if (n->inst) av1ff_pack_down(n->inst); /* r16 */
                        n->t_ready = ff_now_ms();
                        __atomic_store_n(&n->state, FFN_READY,
                                         __ATOMIC_RELEASE);
                    } else {
                        av1ff_commit_meta(n, g_ff.co,
                                          g_ff.slot_writer_seq);
                    }
                    __atomic_store_n(&g_ff.chain_seq, n->seq + 1,
                                     __ATOMIC_RELEASE);
                }
                ff_unlock(&g_ff.chain_lock);
                __atomic_store_n(&n->decode_done, 1,
                                 __ATOMIC_RELEASE);
#ifdef BRAN_TELEM
                __sync_fetch_and_add(&g_av1_bt.fused1_units, 1);
                av1_bt_syms(n->sample_idx, n->inst ? n->inst->bt_syms
                                                   : 0);
#endif
                did = 1;
                av1ff_wake();
            }
        }
        if (st == FFN_RECON) {
#ifdef BRAN_TELEM
            int64_t bt_r0 = av1_bt_now_us();
#endif
            int didr = av1ff_recon_once(n->inst, lane < 0 ? 0 : lane);
#ifdef BRAN_TELEM
            if (didr > 0)
                av1_bt_add(BT_RECON, av1_bt_now_us() - bt_r0,
                           n->sample_idx);
#endif
            if (didr > 0) did = 1;
            /* filters trigger on band completion regardless of who
             * claimed the last band (fused nodes: recon_once is
             * always 0 and the board reports no pending bands) */
            if ((!n->fused || __atomic_load_n(&n->decode_done,
                                               __ATOMIC_ACQUIRE)) &&
                didr >= 0 && av1ff_bands_pending(n->inst) == 0 &&
                ff_cas(&n->lf_claim, 0, 1) &&
                __atomic_load_n(&n->state, __ATOMIC_ACQUIRE)
                    == FFN_RECON) {
                FFT("lf seq=%d\n", n->seq);
                av1ff_lf_arm(n);
                __atomic_store_n(&n->state, FFN_LF,
                                 __ATOMIC_RELEASE);
                /* no global lf_lock -- the filter scratch is
                 * per-instance now (d->lfpipe + d->cdef_b), so the
                 * filters of independent in-flight frames overlap.
                 * The counter below now measures the stage wall, not
                 * lock hold time (kept for continuity).
                 *
 * on wide foundries the node is HANDED
                 * to the dedicated LF thread here -- the lane does
 * NOT run the filter stage (the log measured it
                 * blocking the claiming lane at parallelism ~1 while
                 * the other lanes stayed busy with recon; ~47% of the
                 * on-box frame wall). The state store above is the
                 * publication; the sem post below is ordered after
                 * it, so the LF thread either sees the node in its
                 * scan or consumes the token on its way to sleep --
                 * both paths run the filter exactly once. */
                if (ff_lf_thread_on()) {
                    ff_sem_post(&g_ff.lf_wake);
                } else {
#ifdef BRAN_TELEM
                    int64_t bt_l0 = av1_bt_now_us();
#endif
                    av1ff_filter_node(n);
#ifdef BRAN_TELEM
                    __sync_fetch_and_add(&g_av1_bt.lf_serial_us,
                                         av1_bt_now_us() - bt_l0);
#endif
                    __atomic_store_n(&n->state, FFN_FILTERED,
                                     __ATOMIC_RELEASE);
                }
                did = 1;
                av1ff_wake();
            }
        }
    }
    return did;
}

/* ---- pixel commit chain (decode order) + gate binding ----
 *
 * WHY BINDINGS HAPPEN HERE (the load-bearing invariant): pixel
 * commits are strictly decode-ordered, and every writer of a gated
 * node's reference slots commits before that node's LAST gate writer
 * does (per slot it IS the last writer preceding the node). So
 * inside this serialized section, co->ref_b[slot] is EXACTLY the
 * binding "as of the gated node's decode position" -- later writers
 * cannot jump the seq order, earlier writers are already in place.
 * No writer-node pointers are dereferenced; slot reuse cannot
 * corrupt anything. */
/* bind every gated node whose gates are satisfied. Caller holds
 * pix_lock (serialized with all pixel commits: the decode-position
 * contract for co->ref_b reads holds). */
/* returns the number of GATED nodes this pass transitioned (the
 * quiet caller wakes on >0 -- see ff_bind_duty_quiet) */
static int ff_bind_scan_locked(void) {
    int opened_n = 0;
    int from = __atomic_load_n(&g_ff.ev_seq, __ATOMIC_ACQUIRE);
    int to = __atomic_load_n(&g_ff.submit_seq, __ATOMIC_ACQUIRE);
    for (int s = from; s < to && s - from < FF_MAX_NODES; s++) {
        ff_node_t *g2 = ff_node_seq(s);
        if (!g2) continue;
        if (__atomic_load_n(&g2->state, __ATOMIC_ACQUIRE) != FFN_GATED)
            continue;
        if (ff_gates_open(g2)) {
            opened_n++;
#ifdef BRAN_TELEM
            /* gate-wait accounting (dependency stall wall --
             * time from GATED publish to the last reference writer
             * pixel-committing) */
            if (g2->bt_t_gated > 0.0) {
                int64_t gw = (int64_t)((ff_now_ms() - g2->bt_t_gated)
                                       * 1000.0);
                av1_bt_add(BT_GATE, gw, g2->sample_idx);
                if (gw > __sync_fetch_and_add(
                        &g_av1_bt.gate_ms_max, 0)) {
                    /* best-effort max tracking (races only lose a
                     * slightly smaller max) */
                    __sync_lock_test_and_set(&g_av1_bt.gate_ms_max,
                                             gw);
                }
                g2->bt_t_gated = 0.0;
            }
#endif
            if (g2->is_sef) {
                FFT("sef snapshot seq=%d\n", g2->seq);
                if (av1ff_sef_snapshot(g2, g_ff.co) == 0) {
                    ff_grid_release(g2);   
                    ff_arena_release(g2); 
                    g2->t_ready = ff_now_ms();
                    __atomic_store_n(&g2->state, FFN_READY,
                                     __ATOMIC_RELEASE);
                } else {
                    g2->t_ready = ff_now_ms();
                    __atomic_store_n(&g2->state, FFN_ERR,
                                     __ATOMIC_RELEASE);
                }
            } else if (g2->seq_fallback) {
                /* the coordinator decode needs no bindings */
                FFT("co-decode armed seq=%d\n", g2->seq);
                __atomic_store_n(&g2->state, FFN_RECON,
                                 __ATOMIC_RELEASE);
            } else {
                FFT("bind seq=%d (scan)\n", g2->seq);
                /* the cur triple is acquired HERE (bind time),
                 * not at the chain step -- a GATED node holds no
                 * planes, so deep rings cost no buf3 triples */
                if (av1ff_alloc_cur(g2->inst) == 0 &&
                    av1ff_bind_refs_region(g2, g_ff.co) == 0) {
                    if (g2->fused == 2) {
                        /* fused-split: arm the per-tile inline
                         * decode tasks (p1_ticket/p1_left were set at
                         * the chain step and are untouched since) */
                        __atomic_store_n(&g2->state, FFN_P1,
                                         __ATOMIC_RELEASE);
                    } else {
                        __atomic_store_n(&g2->state, FFN_RECON,
                                         __ATOMIC_RELEASE);
                    }
                } else {
                    ff_est_wait(g2);   /* (pix_lock held: no bind here; recycle closes) */
                    g2->t_ready = ff_now_ms();
                    __atomic_store_n(&g2->state, FFN_ERR,
                                     __ATOMIC_RELEASE);
                }
            }
        }
    }
    return opened_n;
}

/* standalone entry for paths that just produced a GATED node */
static void ff_bind_duty(void) {
    ff_lock(&g_ff.pix_lock);
    ff_bind_scan_locked();
    ff_unlock(&g_ff.pix_lock);
    av1ff_wake();
}

/* the lane-loop entry: the same scan, but it never wakes on a
 * QUIET pass -- find_work runs it every pass, and an unconditional
 * per-pass wake is a token storm that pins every lane in its
 * loop (measured 2x wall on the pipe probe). THE ELEVENTH ROUND
 * AMENDMENT: a pass that actually OPENED something (the fused-split
 * GATED->FFN_P1 arm, a SEF/READY transition) posts ONE wake -- the
 * opened P1 tickets exist NOW and every sleeping lane must learn
 * of them in this window, or the tickets serialize onto the one
 * lane that ran the scan (the field's serial-entropy class; the
 * rig's oversubscribed lanes never sleep, so the pipe A/B could
 * not see it). One wake per actual transition is the quiet-pass
 * budget's exact intent: no storm, no missed tickets. */
static int ff_bind_duty_quiet(void) {
    ff_lock(&g_ff.pix_lock);
    int opened = ff_bind_scan_locked();
    ff_unlock(&g_ff.pix_lock);
    if (opened > 0) av1ff_wake();
    return 1;
}

static int ff_pixel_duty(int lane) {
    int did = 0;
    (void)lane;
    ff_lock(&g_ff.pix_lock);
    for (;;) {
        int seq = __atomic_load_n(&g_ff.pix_seq, __ATOMIC_ACQUIRE);
        ff_node_t *n = ff_node_seq(seq);
        if (!n) break;
        int st = __atomic_load_n(&n->state, __ATOMIC_ACQUIRE);
        if (st == FFN_FILTERED) {
            if (!ff_cas(&g_ff.pix_seq, seq, seq + 1)) continue;
            FFT("pixcommit seq=%d\n", seq);
#ifdef BRAN_TELEM
            int64_t bt_x0 = av1_bt_now_us();
#endif
            av1ff_pixel_commit(n, g_ff.co);
#ifdef BRAN_TELEM
            av1_bt_add(BT_PIX, av1_bt_now_us() - bt_x0,
                       n->sample_idx);
#endif
            n->t_ready = ff_now_ms();
            ff_grid_release(n);   /* main path (post pixel-commit) */
            ff_arena_release(n);  /* main path (post pixel-commit) */
            __atomic_store_n(&n->state, FFN_READY, __ATOMIC_RELEASE);
            ff_ev_walk();
            ff_recycle_check(n);
            av1ff_wake();
            did = 1;
            ff_bind_scan_locked();
        } else if (st == FFN_ERR || st == FFN_READY || st == FFN_IDLE) {
            /* errored nodes pass through untouched; READY nodes at
             * the cursor are show_existing / header-only units (no
             * planes to commit, never filtered); IDLE nodes at the
             * cursor were READY (co-decoded) and already recycled --
             * the cursor must still advance past them in decode
             * order */
            if (!ff_cas(&g_ff.pix_seq, seq, seq + 1)) continue;
            did = 1;
            ff_ev_walk();   /* error/close events must still flow */
        } else {
            break;
        }
    }
    ff_unlock(&g_ff.pix_lock);
    if (did) av1ff_wake();
    return did;
}

/* =================================================================== */
/* submit / collect / lifecycle                                         */
/* =================================================================== */

/* ---- topology-biased lane placement (Win32) --------------------
 * The box (i3-1215U: 2 P-cores with HT + 4 E-cores) ran the
 * pipeline's serial spine -- chain step + the one in-flight fused
 * decode -- on WHATEVER core the scheduler picked, so a background
 * browser landing on a P-core slowed decode directly (measured 1.55x
 * under load). This biases PLACEMENT (not priority -- the lesson
 * that priority ladders starve the browser stays): lanes 1..pw-1
 * prefer efficiency-class-0 (P) cores via SetThreadAffinityMask,
 * remaining lanes one E-core each. Failure of the topology query =
 * no affinity (identical to). BRAN_NO_TOPO=1 disables.
 *
 * the probe had TWO ABI bugs, both fatal on
 * real hybrid boxes and both invisible on the uniform wine rig:
 *   (1) it matched Relationship == 3 -- RelationProcessorPACKAGE,
 *       not RelationProcessorCore (0). It therefore read the ONE
 *       package record and classified the whole socket as a single
 *       P-class core; the six core records were skipped.
 *   (2) its PROCESSOR_RELATIONSHIP mirror carried a Flags byte and
 *       22 reserved bytes, putting GroupCount at +24 -- the real
 *       ABI is { EfficiencyClass@0, Reserved[3], GroupCount@4, pad,
 *       GroupMask@8 }. The misread GroupCount came from
 *       GroupMask[0].Mask's low word (0xFF on an 8-cpu box = 255
 *       "groups"!) and the mask loop then read 250+ GROUP_AFFINITY
 *       entries PAST the buffer: heap overread, garbage affinity
 *       masks, SetThreadAffinityMask failing (or worse, pinning
 * wrong). Net effect since no (or wrong) lane pinning,
 * pw mis-derived, and the A1b borrow never fired because
 *       the broken probe "succeeded" (have_p=1 with garbage).
 * The mirror below matches winnt.h exactly -- the same shapes the
 * probe in av1_tile.c validated on-box as "P4+E4pc". */
#ifdef _WIN32
typedef struct { ULONG_PTR Mask; USHORT Group; USHORT Reserved[3]; } FF_GA;
typedef struct {
    BYTE Flags;               /* +8: LTP_PC_SMT (SMT core) */
    BYTE EfficiencyClass;     /* +9: HIGHER = more performant */
    WORD RelativePerformance; /* +10 */
    WORD RelativeEfficiency;  /* +12 */
    BYTE Reserved[16];        /* +14..29 */
    WORD GroupCount;          /* +30..31 */
    FF_GA GroupMask[1];       /* +32 (8-aligned) */
} FF_PROC_REL;
typedef struct {
    DWORD Relationship;
    DWORD Size;
    FF_PROC_REL Processor;
} FF_SLPIEX;   /* sizeof = 48: the real single-GA core record */

/* the era mirror put EfficiencyClass at
 * +8, GroupCount at +12 and the GA at +16. The real record (MSDN
 * PROCESSOR_RELATIONSHIP; empirically dumped under wine this round
 * via scripts/topo_dump.c -- Flags@+8, EC@+9, RP@+10, RE@+12,
 * Reserved[16], GC@+30, GA@+32, Size=48) has NONE of those at those
 * offsets. Reading +8 as the class byte classifies cores by the
 * LTP_PC_SMT flag: on the field i3-1215U the 2 SMT P-cores read "E"
 * and the 4 non-SMT E-cores read "P", so the foundry's lane
 * placement pinned lanes 1..pw-1 (the serial spine), the LF thread
 * and av1ff_pin_caller's video thread onto the E-CORES while the
 * fingerprint. The classification polarity is also fixed: the
 * PERFORMANCE class is the HIGHEST EfficiencyClass (MSDN: "a core
 * with a higher value ... has intrinsically greater performance";
 * Intel's 12th-gen guide, wine's performance-cluster mapping and
 * field reports on hybrid parts agree: P EC>=1, E 0), not "EC==0
 * is P". The masks below are built max-EC-wins; all records equal
 * EC = uniform (no E half, exactly like the old all-class-0 box). */
static uint64_t ff_record_ga_extract(const BYTE *rec, DWORD size)
{
    uint64_t acc = 0;
    if (size < 24) return 0;
    /*     * which is RelativeEfficiency (zero everywhere in practice, so
     * the old "bound" never fired). GC stays a HINT: nonzero bounds
     * the candidate scan, zero/short scans every 8-aligned slot. */
    DWORD ngc = size >= 32 ? (DWORD)*(const WORD *)(rec + 30) : 0;
    for (DWORD at = 16; at + 16 <= size; at += 8) {
        if (ngc && at >= 16 + ngc * 16 && at > 32)
            break;                    /* doc-ABI bound past GroupCount GAs */
        const FF_GA *ga = (const FF_GA *)(const void *)(rec + at);
        if (ga->Group != 0) continue;
        if (ga->Mask == 0) continue;
        if (ga->Reserved[0] | ga->Reserved[1] | ga->Reserved[2]) continue;
        acc |= (uint64_t)ga->Mask;
    }
    return acc;
}

static int ff_topo_masks(uint64_t *mask_lo, uint64_t *mask_hi,
                         uint64_t *emask_lo, uint64_t *emask_hi,
                         int *pcores, int *ecores) {
    if (getenv("BRAN_NO_TOPO")) return 0;
    DWORD need = 0;
    /* FIX (the ff probe contract): the documented GLPIEx size
     * query is a FAILING call -- Buffer=NULL returns FALSE with
     * ERROR_INSUFFICIENT_BUFFER and writes the required size to
     * *need. This probe had `!GetLogicalProcessorInformationEx(...)
     * || !need` as the guard, i.e. it treated the EXPECTED FALSE as
     * a hard failure and returned 0 on EVERY box (the on-box
 * [TOPO] ff=-3, forever). The in av1_tile's tp_topo_scan
 * never got mirrored here. New contract, same as 's: the probe
     * succeeds iff `need` comes back plausible; a hard API failure
     * leaves need=0 and still bails. */
    GetLogicalProcessorInformationEx(RelationProcessorCore, NULL, &need);
    if (need < sizeof(FF_SLPIEX)) return 0;
    char *buf = (char *)malloc(need);
    if (!buf) return 0;
    if (!GetLogicalProcessorInformationEx(RelationProcessorCore,
                                          (PSYSTEM_LOGICAL_PROCESSOR_INFORMATION_EX)buf,
                                          &need)) {
        free(buf);
        return 0;
    }
    uint64_t lo = 0, hi = 0, elo = 0, ehi = 0;
    uint64_t seen = 0;   /* overlap guard -- two records claiming
                          * the same logical means a corrupt set: bail */
    int have = 0;
    int pc = 0, ec = 0;   /* per-CORE class counts (each
                            * GLPIEx RelationProcessorCore record IS
                            * one physical core) */
    /* collect (mask, raw EC) pairs first, classify after the
     * walk -- the PERFORMANCE class is the HIGHEST EfficiencyClass
     * observed, not "EC==0". 256 records is every core a single-
     * group box can claim; more means garbage. */
    uint64_t mrec[256];
    int ecrec[256];
    int nrec = 0;
    char *p = buf;
    DWORD left = need;
    while (left >= 8) {
        FF_SLPIEX *e = (FF_SLPIEX *)(void *)p;
        if (e->Size < 8 || e->Size > left) break;  /* corrupt header */
        if (e->Size < sizeof(FF_SLPIEX)) {
            /* short (pre-Win10/garbage) record: skip, keep
             * walking -- the old `break` here aborted the scan on
             * any record below the 48-byte shape */
            p += e->Size; left -= e->Size;
            continue;
        }
        if (e->Relationship == RelationProcessorCore &&
            e->Processor.EfficiencyClass <= 7) {   /* sanity
                * bound widened past the old <=2 -- real silicon
                * uses 0..2, values beyond 7 are a garbage read that
                * would otherwise win the max-EC classification and
                * pin the pool to a one-record mask */
            uint64_t m = ff_record_ga_extract((const BYTE *)p, e->Size);
            if (m == 0) {   /* odd record: skip it, keep walking */
                p += e->Size;
                left -= e->Size;
                continue;
            }
            if (m & seen) { /* corrupt set: duplicate logical */
                free(buf);
                return 0;
            }
            seen |= m;
            if (nrec < 256) {
                mrec[nrec] = m;
                ecrec[nrec] = e->Processor.EfficiencyClass;
                nrec++;
            }
            have = 1;
        }
        p += e->Size;
        left -= e->Size;
    }
    free(buf);
    /* classification: max-EC-wins. The highest EfficiencyClass
     * is the performance class (doc + Intel + wine + field reports:
     * hybrid parts report P EC>=1, E 0); everything else is E. All
     * records equal (uniform box) -> every mask lands in the P half
     * with an empty E half -- the callers already treat that as
     * "scanned, uniform" (av1ff_topo_masks r=2), exactly the old
     * all-class-0 behavior. */
    if (have && nrec > 0) {
        int ecmax = 0;
        for (int i = 0; i < nrec; i++)
            if (ecrec[i] > ecmax) ecmax = ecrec[i];
        for (int i = 0; i < nrec; i++) {
            if (ecrec[i] == ecmax) { pc++; lo |= mrec[i]; }
            else { ec++; elo |= mrec[i]; }
        }
    }
    if (!have || (!lo && !hi)) return 0;
    *mask_lo = lo;
    *mask_hi = hi;
    *emask_lo = elo;
    *emask_hi = ehi;
    if (pcores) *pcores = pc;
    if (ecores) *ecores = ec;
    return 1;
}

/* the video thread (foundry lane 0 -- the serial spine's
 * pump + presentation) pins to the P class through the foundry's own
 * scan when the tile-side stack is off (e.g. a stale BRAN_TP_TOPO
 * opt-out in the environment). Independent of ff_spawn; safe to call
 * before the foundry ever spawns. Returns 1 when a mask was applied. */
int av1ff_pin_caller(void) {
    if (getenv("BRAN_NO_TOPO")) return 0;
    uint64_t pm_lo, pm_hi, em_lo, em_hi;
    int pc, ec;
    if (!ff_topo_masks(&pm_lo, &pm_hi, &em_lo, &em_hi, &pc, &ec))
        return 0;
    if (!pm_lo) return 0;
    return SetThreadAffinityMask(GetCurrentThread(),
                                 (DWORD_PTR)pm_lo) != 0;
}

/* tile-side borrow of the foundry's LENIENT GLPI parse
 * (third topo source after the strict tile walk and the CPUID leg --
 * this one accepts any record Size >= the mirror, loops all
 * GroupCount entries, and keeps the records it managed to parse, so
 * it survives record shapes the strict walk rejects; the 
 * on-box [TOPO] line showed glpi=-4 with the CPUID leg never
 * attempted on a real hybrid i3). Return: 1 = hybrid box, group-0 P/E
 * masks valid with PER-CORE class counts (each GLPIEx core record IS
 * one core); 2 = the scan parsed records but found no P/E split (a
 * uniform box); 0 = the scan itself failed (no usable records).
 * Group-0-only: non-group-0 masks make the hybrid unusable for the
 * tile side (single-group pinning) and return 0. */
int av1ff_topo_masks(uint64_t *mask_lo, uint64_t *emask_lo,
                     int *pcores, int *ecores) {
    uint64_t pm_hi = 0, em_hi = 0;
    int pc = 0, ec = 0;
    if (!ff_topo_masks(mask_lo, &pm_hi, emask_lo, &em_hi, &pc, &ec))
        return 0;               /* 0 = scan failed */
    if ((pm_hi | em_hi) != 0) return 0;   /* multi-group: not usable */
    if (!*mask_lo) return 0;              /* no P class: not hybrid */
    if (!*emask_lo) return 2;             /* scanned, uniform */
    if (pcores) *pcores = pc;
    if (ecores) *ecores = ec;
    return 1;
}
#endif

static int ff_spawn(void) {
    /* R27: a fresh session re-arms the board (the wedge latch
     * guarantees no leaked board thread from the previous session
     * is alive when a spawn runs -- the frozen detach never respawns
     * once latched). R29 belt: the guard itself -- a wedged process
     * must never re-arm the board under a leaked board thread; the
     * set_owner(1) wedge checks below make this unreachable, the
     * gate is defense in depth (the abort flag is the only thing
     * keeping a leaked claimer out of stale bodies). */
    if (av1ff_wedged()) return 0;
    { extern void av1_bb_abort_set(int on); av1_bb_abort_set(0); }
    if (g_ff.started) return 0;
    g_ff.started = 1;
    ff_sem_init(&g_ff.wake);
    g_ff.stop = 0;
    g_ff.lanes = av1_tp_pool_workers();
    if (g_ff.lanes < 2) g_ff.lanes = 2;
    if (g_ff.lanes > 8) g_ff.lanes = 8;
#ifdef BRAN_TELEM
    g_av1_bt.nlanes = g_ff.lanes;   /* startup, plain store */
#endif
    g_ff.nth = 0;
    g_ff.lanes_sleeping = 0;
    g_ff.pkt_pool_n = 0;
    /* > LANES RESTORED AS THE DEFAULT. The
 * latch parked the whole decode on one thread because
     * the multi-lane foundry corrupted stacked-pyramid streams on
 * ~50% of runs. The hunt root-caused that "race": it
 * was never a lane race. (av1_inter.c): the motion-field
     * projection walk gathered its fused tables at the raw
     * saved_ref_frames byte -- cells legitimately hold -1 (0xFF),
     * so the gather read 248 ints past an 8-entry STACK table, i.e.
     * the executing thread's stack residue (fresh lane stacks read
     * zero = "invalid" and masked the bug; dirty stacks fed garbage
     * multipliers into the mfmv grid -> wrong mv-stack candidates
     * -> the bimodal symbols, the Heisenberg with every instrument,
 * the box-to-box variance). / (av1_filter.c): the
     * AVX2 CDEF direction twin read uninitialized high words and
 * had d3 shifted four words since With those fixed plus
 * the chain_lock hardening (chain step / SEF-key fixup /
     * slot-bank rebuild under the writer lock), the multi-lane
     * foundry is deterministic and bit-exact against the
     * single-threaded sync reference. And single-thread decode was
     * itself the real regression: the field log played Displayholic
     * decode-bound at 37.7ms/frame against a 33.3ms budget with six
 * cores idle. Lanes are ON by default again (the era
     * the 6-core field box). BRAN_FFLANES=0 is the emergency
 * kill-switch (the latch shape, caller-only duties with
     * quiescence pumps); FF_NOLANES stays as the debug alias. */
    {
        static int lanes_want = -1;
        if (lanes_want < 0) {
            const char *e = getenv("BRAN_FFLANES");
            lanes_want = (e && *e && !strcmp(e, "0")) ? 0 : 1;
        }
        if (!lanes_want || getenv("FF_NOLANES")) {
            g_ff.lanes_off = 1;
            g_ff.lanes = 1;   /* lane 0 = the caller, nothing else */
#ifdef BRAN_TELEM
            g_av1_bt.nlanes = 1;
#endif
            return 0;         /* kill-switch: caller-only mode */
        }
    }
#ifdef _WIN32
    uint64_t pm_lo = 0, pm_hi = 0, em_lo = 0, em_hi = 0;
    int ff_pc = 0, ff_ec = 0;
    int have_p = ff_topo_masks(&pm_lo, &pm_hi, &em_lo, &em_hi,
                               &ff_pc, &ff_ec);
    if (!have_p) {
        /* A1b: our GLPIEx probe can fail where av1_tile's CPUID
         * leaf-0x1A fallback succeeded (the on-box i3, banner
         * topo=P4+E4pc). Borrow its class masks so P/E pinning AND
         * the pw chain-skip still engage. */
        if (av1_tp_topo_masks(&pm_lo, &em_lo)) {
            have_p = 1;
            pm_hi = 0;
            em_hi = 0;
            ff_pc = ff_ec = 0;   /* borrowed masks carry no counts */
        }
    }
    /* A1: lanes 1..pw-1 are P-lanes (serial-spine eligible);
     * lanes pw.. are E-lanes, one dedicated E-core each. pw is read
     * by every lane's find_work (chain skip) -- written BEFORE the
     * threads exist, so the create happens-before covers it.
 * pw = P-CORE width (av1_tp_pw_lanes; the tile-side
     * topo resolver handles both the GLPI and CPUID-fallback
     * paths). On a box where only the foundry's own GLPI worked,
     * derive it from the per-core records: one lane per P-CORE plus
     * the caller's HT slot when the P class is hyperthreaded. */
    g_ff.pw = av1_tp_pw_lanes();
    if (g_ff.pw <= 0 && have_p && pm_lo) {
        int plogical = __builtin_popcountll(pm_lo);
        if (ff_pc >= 1)
            g_ff.pw = (plogical > ff_pc) ? ff_pc + 1 : ff_pc;
        else
            g_ff.pw = plogical;   /* no core counts: the shape */
    }
    if (g_ff.pw < 0) g_ff.pw = 0;
    if (g_ff.pw >= g_ff.lanes) g_ff.pw = g_ff.lanes > 0
        ? g_ff.lanes - 1 : 0;   /* degenerate: at least lane 0 is P */
#endif
    for (int k = 1; k < g_ff.lanes; k++) {
        if (ff_thread_create(&g_ff.th[k - 1],
#ifdef _WIN32
                             (DWORD (WINAPI *)(LPVOID))ff_thread,
#else
                             ff_thread,
#endif
                             (void *)(intptr_t)k) != 0)
            break;
#ifdef _WIN32
        /* the first lanes carry the serial spine (chain + the
         * in-flight decode's tiles) -- keep them on P cores when the
         * topology is known. Plain placement bias; priorities stay
         * NORMAL everywhere.
 * A1: generalized k<=3 -> k<pw, and lanes past the P
         * width pin to one E-core each (the idle half of the hybrid
 * chip -- the on-box log showed 4 E-cores at 0% while
         * every freeze was decode-bound). */
        if (have_p && g_ff.pw >= 1 && k < g_ff.pw) {
            /* multiple groups: only group-0 pinning is applied (the
             * foundry is small enough that cross-group lanes are not
             * worth the extra API surface here) */
            if (pm_lo)
                SetThreadAffinityMask(g_ff.th[k - 1],
                                      (DWORD_PTR)pm_lo);
        } else if (have_p && em_lo) {
            uint64_t em = em_lo;
            uint64_t bit = 0;
            int idx = k - (g_ff.pw >= 1 ? g_ff.pw : 1);
            while (em && idx >= 0) {
                bit = em & (~em + 1);
                if (idx == 0) break;
                em ^= bit;
                idx--;
            }
            if (bit)
                SetThreadAffinityMask(g_ff.th[k - 1],
                                      (DWORD_PTR)bit);
        }
#endif
        g_ff.nth++;
    }
    /* the dedicated LF thread for wide foundries. Spawned
     * AFTER the lanes so lf_th_on is the last lifecycle write before
 * any node flows (the bracket + the publication site read
     * it). Spawn failure degrades to the classic inline-LF shape
     * (lf_th_on stays 0) -- never a functional loss. Pinned to the P
     * mask when the topology is known: the filter stage sits on the
     * pixel-commit critical path, and an E-core LF thread would
     * halve its throughput on hybrid boxes. */
    g_ff.lf_th_on = 0;
    g_ff.lf_th_want = ff_lf_thread_want(g_ff.lanes);
    if (g_ff.lf_th_want) {
        ff_sem_init(&g_ff.lf_wake);
        if (ff_thread_create(&g_ff.lf_th,
#ifdef _WIN32
                             (DWORD (WINAPI *)(LPVOID))ff_lf_thread,
#else
                             ff_lf_thread,
#endif
                             NULL) == 0) {
            g_ff.lf_th_on = 1;
#ifdef _WIN32
            if (have_p && pm_lo)
                SetThreadAffinityMask(g_ff.lf_th, (DWORD_PTR)pm_lo);
#endif
        } else {
            ff_sem_destroy(&g_ff.lf_wake);
        }
    }
    return 0;
}

/* r25 -- THE ACTIVE QUIESCE.  Every park a lane can take polls a
 * forceable flag (est_abort for the est band runner, the rt tile's
 * error for recon bands and the LF/replay claimers, the node's ERR
 * for the gates, stop for the loops).  Forcing them ALL unparks any
 * lane no matter which structure it is waiting on -- the join then
 * completes.  Called by the bounded join below every round; safe
 * under g_life_lock (plain/atomic flag stores only). */
static void ff_quiesce_parks(void) {
    for (int k = 0; k < FF_MAX_NODES; k++) {
        ff_node_t *n = &g_ff.nodes[k];
        int st = __atomic_load_n(&n->state, __ATOMIC_ACQUIRE);
        if (st == FFN_IDLE) continue;
        n->est_abort = 1;   /* the est band runner's per-band check */
        if (st != FFN_ERR && st != FFN_READY) {
            /* a GATED/RECON node whose reference pixels never arrive
             * would wait forever -- ERR it (the corrupt-packet
             * semantics: gates open on ERR, the span conceals, the
             * resync machinery re-lands).  READY/ERR nodes keep
             * their state (their events are already drained). */
            __atomic_store_n(&n->state, FFN_ERR,
                             __ATOMIC_RELEASE);
            __atomic_store_n(&g_ff.smp_err[n->sample_idx & 1023], 1,
                             __ATOMIC_RELAXED);
        }
        /* the node instance's rt board: error every tile (the recon
         * band runners + the replay/LF claimers poll it) */
        if (n->inst && n->inst->rtboard)
            av1_rt_board_error_all(n->inst->rtboard);
    }
}

/* r25 -- THE BOUNDED JOIN.  Wait up to `budget_ms` for the thread,
 * actively quiescing every parkable structure each round.  Returns 0
 * on a clean join, -1 on expiry (the caller leaks the thread: the
 * foundry is dead for the process -- the wedge latch -- so no later
 * session ever reuses g_ff; the lane keeps polling stop against the
 * intact structure, exits at its next check, and the OS reaps it.
 * A bounded leak on an unreachable path beats a permanent UI hang --
 * the field lesson of r22/r23/r24.) */
/* R29: the leak injector's aiming context. The field crash needs the
 * leak discovered BY ff_teardown_locked's own join -- a leak at the
 * seek path's (guarded) session_reset disarms the owner instead and
 * defuses every later teardown. ff_teardown_locked marks itself
 * around its ff_join; the injector fires only in that context (or
 * "anywhere" for chaos runs). */
static int ff_join_in_teardown = 0;

static int ff_thread_join_bounded(ff_th_t t, const char *who,
                                  long long budget_ms) {
    /* R29 LEAK FAULT-INJECTOR (the field reproduction harness): the
     * r28 bench storms could not reach the leak state -- the field
     * box (7 real cores) starves a mid-body LF thread past the 12s
     * join budget, while the oversubscribed 2-core bench serializes
     * the same threads instead (every join exits in budget; 6/6
     * "clean" storms proved nothing about the leak paths).
     * BRAN_FFLEAKINJECT=lf|lane declares the matching join leaked
     * INSTANTLY when called from ff_teardown_locked (the field
     * shape: close/switch/error-recovery destroy whose join gives
     * up on a starved mid-body thread, then releases anyway);
     * =all fires at ANY join, anywhere (chaos); =teardown leaks the
     * first teardown join of any kind. The thread keeps running,
     * the wedge marks, the caller proceeds -- the exact post-leak
     * state the field reaches after a real 12s starvation. A test
     * knob only; never set in the field. */
    {
        static int inj_mode = -1;
        if (inj_mode < 0) {
            const char *e = getenv("BRAN_FFLEAKINJECT");
            inj_mode = (e && *e && strcmp(e, "0")) ? 1 : 0;
        }
        if (inj_mode) {
            const char *e = getenv("BRAN_FFLEAKINJECT");
            int hit = !strcmp(e, "all") ||
                      (ff_join_in_teardown &&
                       (!strcmp(e, "teardown") || strstr(who ? who : "", e)));
            if (hit) {
                { extern int av1_bb_inflight(void);
                  fprintf(stderr, "FFJOIN-INJECT %s declared leaked"
                          " (fault injection; thread still running;"
                          " bb_inflight=%d)\n",
                          who ? who : "?", av1_bb_inflight()); }
                av1ff_wedge_mark("leak inject");
#ifdef _WIN32
                CloseHandle(t);
#else
                pthread_detach(t);
#endif
                return -1;
            }
        }
    }
    /* R29: once the wedge is latched, the process decodes
     * sequentially for the rest of its life -- the remaining
     * stragglers' 12s budgets only stall the caller (the r28 field
     * "hang"/"freeze" classes: up to 8 lanes + the LF thread x 12s
     * on the close/open and wedge-recovery paths). The frozen
     * detach below (ff_teardown_locked) skips every release for a
     * wedged foundry, so declaring the remaining stragglers leaked
     * at 500ms is free. The FIRST leak keeps the full budget (that
     * 12s bar is what separates a slow box from a wedged one). */
    if (av1ff_wedged() && budget_ms > 500) budget_ms = 500;
#ifdef _WIN32
    DWORD waited = 0;
    while (waited < (DWORD)budget_ms) {
        DWORD step = 2000;
        if (WaitForSingleObject(t, step) == WAIT_OBJECT_0) {
            CloseHandle(t);
            return 0;
        }
        waited += step;
        ff_quiesce_parks();
    }
    fprintf(stderr, "FFJOIN-LEAK %s still alive after %lldms"
            " (quiesced; leaking the thread, foundry dead)\n",
            who ? who : "?", budget_ms);
    /* the leaked lane still touches g_ff: the foundry must be dead
     * for the process so no later session memsets/reuses it under
     * the abandoned thread (the wedge latch's sequential fallback
     * is the designed degradation). */
    av1ff_wedge_mark("join leak");
    CloseHandle(t);   /* handle closed, thread keeps running */
    return -1;
#else
    long long t0 = -1;
    for (;;) {
        if (pthread_tryjoin_np(t, NULL) == 0) return 0;
        if (t0 < 0) t0 = ff_now_ms();
        else if (ff_now_ms() - t0 > budget_ms) {
            fprintf(stderr, "FFJOIN-LEAK %s still alive after %lldms"
                    " (quiesced; leaking the thread)\n",
                    who ? who : "?", budget_ms);
            av1ff_wedge_mark("join leak (posix)");
            pthread_detach(t);
            return -1;
        }
        struct timespec req = { 0, 2 * 1000 * 1000 };
        nanosleep(&req, NULL);
        ff_quiesce_parks();
    }
#endif
}

static void ff_join(void) {
    if (!g_ff.started) return;
    __atomic_store_n(&g_ff.stop, 1, __ATOMIC_RELEASE);
    /* r25 -- DRAIN THE EVENT QUEUE BEFORE JOINING.  A lane that
     * entered ff_evq_push before stop was published completes
     * instantly against the drained queue (or drops at the stop
     * check) instead of spinning against a full one while the
     * join below waits -- the teardown deadlock's second half.
     * The pop releases SEF holds (buf3 refcounts); nodes and
     * their instances are swept by the caller's teardown pass. */
    for (;;) {
        ff_event_t ev;
        if (!ff_evq_pop(&ev)) break;
        if (ev.kind == FFV_SEF && ev.hold) {
            av1_buf3_release(g_ff.co, ev.hold);
        }
    }
    for (int k = 0; k < g_ff.nth + 8; k++) ff_sem_post(&g_ff.wake);
    for (int k = 0; k < g_ff.nth; k++) {
        /* r25 -- the bounded join with active quiesce: a lane that
         * still holds a park after the stop flag + the forced aborts
         * is leaked (see ff_thread_join_bounded) instead of hanging
         * the caller's join forever -- the freeze's terminal shape
         * was ALWAYS "a join that never returned". */
        ff_thread_join_bounded(g_ff.th[k], "foundry lane", 12000);
    }
    g_ff.nth = 0;
    /* the LF thread joins AFTER the lanes (it may be inside a
     * filter_node run -- bounded by one frame's LF; the stop flag is
     * already set so its loop exits on completion). Posts first so a
     * sleeping LF thread wakes: the lanes' wake sem tokens are NOT
     * consumable by it. */
    if (g_ff.lf_th_on) {
        for (int k = 0; k < 4; k++) ff_sem_post(&g_ff.lf_wake);
        ff_thread_join_bounded(g_ff.lf_th, "foundry lf thread", 12000);
        g_ff.lf_th_on = 0;
        ff_sem_destroy(&g_ff.lf_wake);
    }
    g_ff.started = 0;
    ff_sem_destroy(&g_ff.wake);
    ff_pkt_pool_flush();   /* release the recycled packet blocks */
}

/* full session teardown, caller holds g_life_lock. Shared by
 * set_owner(0) and set_owner(1)'s orphan-recovery path. */
static void ff_teardown_locked(void) {
    /* the injector's aiming context (see ff_thread_join_bounded) */
    ff_join_in_teardown = 1;
    ff_join();
    ff_join_in_teardown = 0;
    /* R29 THE FROZEN DETACH (the teardown twin of the r27
     * session_reset guard -- the field crash this closes):
     * ff_join LEAKS a lane / the LF thread that would not exit
     * inside its budget, and the r25 "keep going" policy let THIS
     * path release anyway. The node-binding release below
     * (av1ff_node_release_bindings: inst->cur[] = NULL) and the
     * instance destroys are exactly what a leaked thread's
     * in-flight banded job dereferences: bb_lr_fn re-loads
     * d->cur[p] PER ROW of its fallback copy, so a release landing
     * inside one body turns the next row's dest into NULL +
     * i*stride -- the r28 field crash (ff_lf_thread -> ff_lf_duty
     * -> av1_lf_run_banded -> bb_claim_one -> bb_lr_fn -> memcpy,
     * WRITE to 0x0/0xE100, RAX=0, reproduced 6/6 on the rig with
     * the R29 fault injectors). The wedge-recovery destroy+create
     * path lands HERE with the leaked thread still running -- the
     * recovery itself was never safe. Once latched: disarm the
     * owner (its later set_owner(0) no-ops), leave every structure
     * EXACTLY as the leaked thread sees it (nodes, bindings,
     * instances, pools, the board), and return. The leaked thread
     * finishes its body against INTACT memory, polls its stop
     * flag, and exits; the process decodes sequentially for the
     * rest of its life (the latch's designed degradation). The
     * parked nodes keep their instances pinned -- the bounded,
     * one-time cost the latch always bought. */
    if (av1ff_wedged()) {
        if (g_ff.co) g_ff.co->ff_owner = 0;
        return;
    }
    for (int k = 0; k < FF_MAX_NODES; k++) {
        ff_node_t *n = &g_ff.nodes[k];
        if (n->pkt && n->pkt_rc) {
            if (__sync_fetch_and_add(n->pkt_rc, -1) == 1)
                free(n->pkt);
        }
        n->pkt = NULL; n->pkt_rc = NULL;
        if (n->inst) av1ff_node_release_bindings(n);
        n->state = FFN_IDLE;
        if (n->ev.hold) {
            av1_buf3_release(g_ff.co, n->ev.hold);
            n->ev.hold = NULL;
        }
    }
    for (int k = 0; k < FF_MAX_NODES; k++) {
        if (g_ff.inst_init[k] && g_ff.inst[k]) {
            extern void av1dec_destroy(av1dec_t *);
            av1dec_destroy(g_ff.inst[k]);
            g_ff.inst[k] = NULL;
            g_ff.inst_init[k] = 0;
            /* R17: the spawn-side av1dec_inst_n_inc() finally gets
             * its payback -- the counter grew +64 per decoder
             * lifetime before (one full instance bank per file
             * swap, never decremented), so a long session's census
             * read hundreds of ghost instances x sizeof(av1dec_t)
             * and the player's live backstop drained the runway on
             * phantom bytes. */
            av1dec_inst_n_dec();
        }
    }
    av1ff_grid_pool_flush();   /* free pooled grids (threads
                                * joined, instances destroyed) */
    av1_rt_arena_pool_flush(); /* free pooled arena sets */
    av1_lfpack_pool_flush();   /* free pooled lfpack sets */
    av1_mfmv_pool_flush();     /* free pooled mfmv buffers */
    av1ff_ecmap_pool_flush();  /* free pooled exact-map families */
    av1ff_sync_dec_teardown();
    av1_rt_garbage_hold(0);   /* all joined: drain the hold */
    g_ff.co = NULL;
}

/* LIGHT session reset for the soft codec reset (the player's
 * reset-seek path): the session state returns to just-attached --
 * cursors, node ring, event queue, slot writers, bookkeeping all
 * zeroed, lanes respawned (they are per-session threads) -- but the
 * instance banks, the four work pools (grid / arena / lfpack /
 * mfmv), and the packet pools SURVIVE. The destroy+create reset
 * pays nearly its whole wall in exactly those re-allocations and
 * their first-touch page faults (the measured first-keyframe delta
 * between a cold and a warm decoder is ~2x at 1080p); skipping
 * them turns the codec part of a reset-seek into a lane respawn.
 *
 * The kept instances are ring-rotation-equivalent by construction:
 * every chain step re-seeds the node's instance from the
 * coordinator (seq, fr copy, order hints, global mvs, slot
 * metadata, a process-unique cdf_gen), so nothing from the old
 * session's decode state can reach the new session's frames -- the
 * same invariant the ring already maintains across 64-node
 * rotations within one session. Gates: the exactness battery and
 * the reference-oracle hold run cover this path end to end. */
void av1ff_session_reset(void) {
    if (!g_ff.started) return;   /* nothing attached (fresh create) */
    ff_life_enter();
    ff_join();
    /* THE R27 FROZEN-DETACH: ff_join LEAKS a lane / the LF thread
     * that would not exit inside its 12s budget (the r25 policy:
     * close the handle, mark the wedge, keep going). A leaked
     * thread is STILL RUNNING against these structures -- the r25
     * comment promised "no later session ever reuses g_ff", but
     * THIS reset is exactly that later reuse: the node-binding
     * release below (inst->cur[] = NULL) is what the leaked LF
     * thread's in-flight banded jobs dereference -- the field's
     * seek crash (bb_lr_fn's LrFrame=CdefFrame memcpy writing to
     * NULL + i*stride, frame pw=960/stride=960 -- a 1920-wide
     * native-lane file), and the respawned session then races the
     * leaked driver for the board's global ticket ring (the
     * follow-on hang class). Once the latch is set there is no
     * safe way to reuse anything: leave every structure EXACTLY as
     * the leaked thread sees it (nodes, bindings, pools, the
     * board), detach the owner so its decoder serves everything
     * sequentially (the latch already forces that for every later
     * create), and return. The leaked thread keeps polling its
     * stop flag against INTACT structures and exits on its own;
     * its parked nodes keep their instances' triples pinned (a
     * bounded, one-time cost -- the degradation the latch always
     * bought). */
    if (av1ff_wedged()) {
        if (g_ff.co) g_ff.co->ff_owner = 0;
        ff_life_leave();
        return;
    }
    /* node cleanup -- identical to the full teardown above */
    for (int k = 0; k < FF_MAX_NODES; k++) {
        ff_node_t *n = &g_ff.nodes[k];
        if (n->pkt && n->pkt_rc) {
            if (__sync_fetch_and_add(n->pkt_rc, -1) == 1)
                free(n->pkt);
        }
        n->pkt = NULL; n->pkt_rc = NULL;
        if (n->inst) av1ff_node_release_bindings(n);
        n->state = FFN_IDLE;
        if (n->ev.hold) {
            av1_buf3_release(g_ff.co, n->ev.hold);
            n->ev.hold = NULL;
        }
    }
    /* the coordinator-fallback decoders ARE session state (their
     * decode chain is position-dependent) -- release them */
    av1ff_sync_dec_teardown();
    /* save the memory across the state memset */
    av1dec_t *keep_inst[FF_MAX_NODES];
    int keep_init[FF_MAX_NODES];
    uint8_t *keep_pkt[32];
    size_t keep_pkt_sz[32];
    int keep_pkt_n;
    int *keep_rcp[32];
    int keep_rcp_n;
    av1dec_t *keep_co = g_ff.co;
    memcpy(keep_inst, g_ff.inst, sizeof keep_inst);
    memcpy(keep_init, g_ff.inst_init, sizeof keep_init);
    memcpy(keep_pkt, g_ff.pkt_pool, sizeof keep_pkt);
    memcpy(keep_pkt_sz, g_ff.pkt_pool_sz, sizeof keep_pkt_sz);
    keep_pkt_n = g_ff.pkt_pool_n;
    memcpy(keep_rcp, g_ff.rcp_pool, sizeof keep_rcp);
    keep_rcp_n = g_ff.rcp_pool_n;
    /* the session-state zeroing set_owner(1) performs */
    memset(&g_ff, 0, sizeof g_ff);
    memcpy(g_ff.inst, keep_inst, sizeof keep_inst);
    memcpy(g_ff.inst_init, keep_init, sizeof keep_init);
    memcpy(g_ff.pkt_pool, keep_pkt, sizeof keep_pkt);
    memcpy(g_ff.pkt_pool_sz, keep_pkt_sz, sizeof keep_pkt_sz);
    g_ff.pkt_pool_n = keep_pkt_n;
    memcpy(g_ff.rcp_pool, keep_rcp, sizeof keep_rcp);
    g_ff.rcp_pool_n = keep_rcp_n;
    g_ff.co = keep_co;
    /* seq tags invalid + no slot writers (same invariants
     * set_owner(1) establishes before the first submit) */
    for (int k = 0; k < FF_MAX_NODES; k++)
        g_ff.nodes[k].seq = -1;
    for (int s = 0; s < AV1_NUM_REF_FRAMES; s++)
        g_ff.slot_writer_seq[s] = -1;
    /* the watchdog window starts clean for the new session (same
     * rationale as set_owner(1)) */
    { extern void av1_progress_stamp(void); av1_progress_stamp(); }
    ff_spawn();
    ff_life_leave();
}


/* the wedge watchdog dump -- the cursor + node-state census
 * read from the audio thread's 1Hz probe while the video thread is
 * suspected-stuck. dbg-only diagnostics.
 * the dump is now the WEDGE instrument. 's version
 * listed only [chain_seq, submit_seq) -- the frozen node sat at the
 * PIXEL cursor BELOW chain_seq and was invisible (the repro6 freeze:
 * chn=6 pix=5 ev=5 sub=6 with an EMPTY node list). v2 dumps EVERY
 * non-IDLE node with the fields the wedge forensics need (state,
 * fused flag, decode claim, gate age + each gate writer's state),
 * the lock words (chain_busy held + pix_lock held = the L3 owner
 * signature), and the per-lane / LF-thread heartbeats -- a heart that
 * stops moving between 1Hz dumps IS the stuck owner. */
int av1ff_dbg_state(char *buf, int cap) {
    if (!g_ff.started) return snprintf(buf, cap, "stopped");
    int chn = __atomic_load_n(&g_ff.chain_seq, __ATOMIC_ACQUIRE);
    int pix = __atomic_load_n(&g_ff.pix_seq, __ATOMIC_ACQUIRE);
    int ev  = __atomic_load_n(&g_ff.ev_seq, __ATOMIC_ACQUIRE);
    int sub = __atomic_load_n(&g_ff.submit_seq, __ATOMIC_ACQUIRE);
    int n = snprintf(buf, cap,
                     "chn=%d pix=%d ev=%d sub=%d busy=%d pixlk=%d "
                     "wlk=%d colk=%d lf=%d hb=%ld,%ld,%ld,%ld,%ld,"
                     "%ld,%ld,%ld/%ld",
                     chn, pix, ev, sub,
                     __atomic_load_n(&g_ff.chain_busy,
                                     __ATOMIC_ACQUIRE),
                     __atomic_load_n(&g_ff.pix_lock, __ATOMIC_ACQUIRE),
                     __atomic_load_n(&g_ff.walk_lock, __ATOMIC_ACQUIRE),
                     __atomic_load_n(&g_ff.chain_lock, __ATOMIC_ACQUIRE),
                     g_ff.lf_th_on,
                     g_ff.lane_hb[0], g_ff.lane_hb[1], g_ff.lane_hb[2],
                     g_ff.lane_hb[3], g_ff.lane_hb[4], g_ff.lane_hb[5],
                     g_ff.lane_hb[6], g_ff.lane_hb[7], g_ff.lf_hb);
    /* the decoder-side wedge probes FIRST -- the node census
     * below can eat the buffer, and the stuck stage/SB row is the
     * headline of the post-mortem. */
    {
        extern volatile int g_av1_stage, g_av1_row, g_av1_pkt;
        extern volatile long g_av1_progress;
        extern volatile int g_av1_site;
        extern volatile long g_av1_tid;
        n += snprintf(buf + n, cap - n,
                      " dec: st=%d pkt=%d row=%d sb=%ld site=%d tid=%ld",
                      g_av1_stage, g_av1_pkt, g_av1_row, g_av1_progress,
                      g_av1_site, g_av1_tid);
    }
    n += snprintf(buf + n, cap - n, " nodes:");
    long now = (long)ff_now_ms();
    for (int k = 0; k < FF_MAX_NODES && n < cap - 96; k++) {
        ff_node_t *x = &g_ff.nodes[k];
        int st = __atomic_load_n(&x->state, __ATOMIC_ACQUIRE);
        if (st == FFN_IDLE) continue;   /* recycled / pristine: noise */
        n += snprintf(buf + n, cap - n,
                      " %d:s%d%s%s%s%s", x->seq, st,
                      x->fused ? "F" : "",
                      __atomic_load_n(&x->decode_claim,
                                      __ATOMIC_ACQUIRE) ? "C" : "",
                      __atomic_load_n(&x->decode_done,
                                      __ATOMIC_ACQUIRE) ? "D" : "",
                      x->needs_collect ? "N" : "");
        if (st == FFN_GATED || st == FFN_P1 || st == FFN_EST)
            n += snprintf(buf + n, cap - n, "(%ldms)",
                          x->gated_ms ? now - x->gated_ms : -1L);
        if (x->ngates > 0) {
            n += snprintf(buf + n, cap - n, "[");
            for (int g = 0; g < x->ngates && n < cap - 24; g++) {
                int wseq = x->gate_seq[g];
                ff_node_t *wg = ff_node_seq(wseq);
                int wst = wg
                    ? __atomic_load_n(&wg->state, __ATOMIC_ACQUIRE)
                    : -1;
                n += snprintf(buf + n, cap - n, "%s%d/%d",
                              g ? "," : "", wseq, wst);
            }
            n += snprintf(buf + n, cap - n, "]");
        }
    }
    n += snprintf(buf + n, cap - n, " swr:");
    for (int s2 = 0; s2 < AV1_NUM_REF_FRAMES; s2++)
        n += snprintf(buf + n, cap - n, "%d,", g_ff.slot_writer_seq[s2]);
    return n;
}

av1dec_t *av1ff_co_dbg(void) { return g_ff.co; }
void av1ff_set_owner(av1dec_t *d, int on) {
    if (getenv("BRAN_TRACE_OWNER"))
        fprintf(stderr, "S-owner: d=%p on=%d started=%d co=%p\n",
                (void*)d, on, g_ff.started, (void*)g_ff.co);
    if (on) {        ff_life_enter();
        /* R29: a wedged process never attaches again. The create-side
         * av1ff_enabled() gate closes the common window, but a
         * concurrent join-leak can latch the wedge between that check
         * and this call -- the memset+spawn below would then run under
         * the leaked thread (the follow-on crash/hang class). Both
         * guards leave d->ff_owner at 0: the decoder runs sequential,
         * the latch's designed degradation. */
        if (av1ff_wedged()) { ff_life_leave(); return; }
        /* a second create while ANOTHER decoder still owns the
         * foundry must never memset under that session's live lanes.
         * Recover the orphan exactly like the (0) path: disarm its
         * stale ff_owner (so its own later destroy is a no-op for
         * this session), join its lanes, release its instances and
         * pools -- THEN attach fresh. */
        if (g_ff.started && g_ff.co && g_ff.co != d) {
            av1dec_t *old = g_ff.co;
            old->ff_owner = 0;   /* stale-owner disarm */
            ff_teardown_locked();
            /* R29: the orphan teardown's own join may have latched
             * the wedge (its leaked lane / LF thread) -- the memset
             * below must not run under that leaked thread either */
            if (av1ff_wedged()) { ff_life_leave(); return; }
        }
        ff_torture_tick();
        memset(&g_ff, 0, sizeof g_ff);
        /* a fresh decoder attach is a NEW DECODE
 * SESSION -- the wedge watchdog's window must start
         * clean. The field bug: a >=10s pause (no decode progress
         * stamps) left g_av1_progress_ms stale; the next session's
         * FIRST work unit then saw now-stamp > deadline already
         * true and bailed instantly -- every frame of the new file
         * completed as a concealed ghost at 0.00ms, audio played,
         * all counters stayed green, and the screen went black /
         * frozen (reproduced on the rig: pause 28s + open; disarming
         * the watchdog healed it completely). The window refresh
         * belongs HERE (set_owner(1) runs on every av1dec_create:
         * opens, probe retries, seek codec resets) and at every
         * node-creating submit (ff_submit_locked) plus the unpause
         * (player-side) for the same-decoder resume paths. */
        { extern void av1_progress_stamp(void); av1_progress_stamp(); }
        /* BOOT FIX: the zero-initialized node 0 has seq=0,
         * state=FFN_IDLE -- to ff_node_seq(0) that is a VALID match,
         * so a lane thread starting at spawn time saw "IDLE node at
         * the pixel cursor" and advanced pix_seq past seq 0 BEFORE
         * the first packet was ever submitted. The first frame (the
         * keyframe) then could never pixel-commit; every node gating
         * on it deadlocked and the screen went black after the first
         * few frames (deterministic on loaded boxes, timing-dependent
 * on idle ones -- the "rare race"). Seq tags now start
         * invalid; slot_writer_seq uses the -1 = no-writer convention
         * the SEF gate already documents. */
        for (int k = 0; k < FF_MAX_NODES; k++)
            g_ff.nodes[k].seq = -1;
        for (int s = 0; s < AV1_NUM_REF_FRAMES; s++)
            g_ff.slot_writer_seq[s] = -1;
        g_ff.co = d;
        d->ff_owner = 1;
        av1_rt_garbage_hold(1);
        ff_spawn();
        ff_life_leave();
    } else {
        if (!d || !d->ff_owner) return;
        d->ff_owner = 0;   /* re-entry guard BEFORE the lock (the
                            * teardown below destroys instances whose
                            * own av1dec_destroy must not re-enter) */
        ff_life_enter();
        /* scope the teardown to the session THIS decoder owns.
         * A stale owner (disarmed above) must never tear down a live
         * session it does not own -- that freed active instances and
 * was the /11 crash. */
        if (g_ff.co != d) {
            ff_life_leave();
            return;
        }
        ff_torture_tick();   /* widen the join -> destroy window */
        ff_teardown_locked();
        ff_life_leave();
    }
}

/* run one pending coordinator decode ON THE CALLING THREAD ( 's
 * sequential-path thread identity) */
static void ff_co_pending_run(void) {
    int from = __atomic_load_n(&g_ff.ev_seq, __ATOMIC_ACQUIRE);
    int to = __atomic_load_n(&g_ff.submit_seq, __ATOMIC_ACQUIRE);
    for (int s = from; s < to && s - from < FF_MAX_NODES; s++) {
        ff_node_t *n = ff_node_seq(s);
        if (!n) continue;
        if (__atomic_load_n(&n->state, __ATOMIC_ACQUIRE) != FFN_RECON)
            continue;
        if (!__atomic_load_n(&n->co_pending, __ATOMIC_ACQUIRE)) continue;
        if (!n->seq_fallback) continue;
        FFT("co decode run seq=%d (main)\n", n->seq);
        int crc = av1ff_co_decode(n, g_ff.co);
        av1dec_t *sd = av1ff_last_sync_dec();
        ff_lock(&g_ff.chain_lock);
        if (__atomic_load_n(&n->state, __ATOMIC_ACQUIRE) == FFN_RECON) {
            if (crc == 0 && sd) {
                unsigned rf = sd->fr.refresh_frame_flags;
                for (int s2 = 0; s2 < AV1_NUM_REF_FRAMES; s2++)
                    if ((rf >> s2) & 1)
                        g_ff.slot_writer_seq[s2] = -2;
                n->co_decoded = 1;
                if (sd->co_sef_out) {
                    /* show_existing: the output planes are sd->out_*
                     * (the shown slot, or the grain buffer) */
                    n->ev.y = sd->out_y;
                    n->ev.u = sd->out_u;
                    n->ev.v = sd->out_v;
                    n->ev.ys = sd->out_ystride;
                    n->ev.cs = sd->out_cstride;
                    n->ev.w = sd->out_w;
                    n->ev.h = sd->out_h;
                    n->ev.grain = sd->fr.grain;
                    n->ev.apply_grain =
                        (sd->out_y == sd->gout[0]);
                    n->ev.hold = NULL;
                } else {
                    n->ev.y = sd->cur[0];
                    n->ev.u = sd->cur[1];
                    n->ev.v = sd->cur[2];
                    n->ev.ys = sd->y_stride;
                    n->ev.cs = sd->c_stride;
                    n->ev.w = sd->w;
                    n->ev.h = sd->h;
                    n->ev.grain = sd->fr.grain;
                    n->ev.apply_grain = sd->fr.grain.apply_grain;
                    n->ev.hold = sd->cur_b;
                    if (n->ev.hold) {
#ifdef BRAN_BUF3_AUDIT
                        extern void av1_buf3_take_dbg(av1_buf3_t *, void *);
                        av1_buf3_take_dbg(n->ev.hold,
                                          __builtin_return_address(0));
#else
                        __sync_fetch_and_add(&n->ev.hold->rc, 1);
#endif
                    }
                }
                sd->co_sef_out = 0;
                ff_grid_release(n);   
                ff_arena_release(n); 
                if (n->inst) av1ff_pack_down(n->inst); /* r16 */
                n->t_ready = ff_now_ms();
                __atomic_store_n(&n->state, FFN_READY,
                                 __ATOMIC_RELEASE);
            } else if (sd) {
                __atomic_store_n(
                    &g_ff.smp_err[n->sample_idx & 1023], 1,
                    __ATOMIC_RELAXED);
                n->t_ready = ff_now_ms();
                __atomic_store_n(&n->state, FFN_ERR,
                                 __ATOMIC_RELEASE);
            }
            __atomic_store_n(&g_ff.chain_seq, n->seq + 1,
                             __ATOMIC_RELEASE);
        }
        ff_unlock(&g_ff.chain_lock);
        __atomic_store_n(&n->co_pending, 0, __ATOMIC_RELEASE);
        ff_ev_walk();
        ff_recycle_check(n);
        av1ff_wake();
        return;   /* one per pump: the decode is heavy */
    }
}

/* pump: the calling thread (video thread / compat drain) helps the
 * lanes as lane 0 */
void av1ff_pump(void) {
    if (!g_ff.started) return;
    ff_co_pending_run();
    ff_find_work(0);
    /* latched mode has no pool lanes -- one duty per
     * call would cap the pipeline at the pass cadence (~15fps at 1080p
     * on the 2-core rig while single-thread decode itself can run
     * 3x realtime). Drive the duties to quiescence: every runnable
     * node advances as far as its gates allow inside THIS call. The
     * guard only bounds a pathological livelock; real work exits at
     * did == 0. */
    if (g_ff.lanes_off) {
        for (int guard = 0; guard < 4096; guard++) {
            ff_co_pending_run();
            if (!ff_find_work(0)) break;
        }
    }
}

/* A2: latency-bounded caller help. One unit of PARALLEL work
 * only -- a p1 tile ticket, an LF board job, a recon band, a pixel
 * commit. Chain and est are skipped (multi-ms serial-spine duties
 * that would jitter the present cadence). The player calls this from
 * its pass loop when the ring is behind (vq_count < vq_lead): the
 * caller's P-thread works exactly during the starvation windows
 * where every cycle matters, and sleeps as before otherwise. */
void av1ff_pump_light(void) {
    if (!g_ff.started) return;
    ff_co_pending_run();
    ff_find_work_ex(0, FFW_SKIP_CHAIN | FFW_SKIP_EST);
    /* the light pump's chain/est skip assumes pool
     * lanes own the serial spine. Latched, the caller IS the spine:
     * skipping the chain duty parks every submitted node at FFN_WAIT
 * forever (the probe deadlock). Run the full quiescence
     * drive instead -- the present-cadence jitter the skip protects
     * against is the accepted price of the latch, and the caller is
     * the only worker anyway. */
    if (g_ff.lanes_off) {
        for (int guard = 0; guard < 4096; guard++) {
            ff_co_pending_run();
            if (!ff_find_work(0)) break;
        }
    }
}

/* SAMPLE-TAG FIX: the tag now comes from the CALLER (the mp4
 * sample index). tagged every submit with g_ff.sample_ctr++
 * -- a counter that av1ff_set_owner(1) MEMSETs back to zero on every
 * decoder re-create (player: seek codec reset + the mid-stream
 * overload re-lock "reset: codec"). After that memset every collect
 * reported sample 0,1,2,... while the audio clock wanted frame
 * ~1670: vq_present's late-frame valve saw every ring entry as
 * hopelessly stale and silently consumed EVERY frame -- the screen
 * froze for the rest of the file (on-box + LOVELYCAVITY logs:
 * reset at t~67s, paints=0 for t=120-160s, 980 late drops, 40s+
 * blackouts). The caller always knows the true sample index; pass
 * it. g_ff.sample_ctr is now unused (kept for struct layout). */
/* the submit body runs under g_life_lock (the wrapper below).
 * Callers must arrive as the session's owner -- a stale decoder's
 * submit would otherwise build nodes on a live session's ring. */
/* 4K-class in-flight node cap. The on-box log
 * measured 39 live 4K mi-grids (29.3MB each = 1.14GB of the 1830MB
 * heap): the node ring ran 28-31 deep while 's design intent was
 * "live grids = lanes + a few". Depth beyond lanes+lookahead buys no
 * throughput (the extra nodes sit GATED on reference writers -- the
 * pyramid only needs ~2-3 samples of lead) and costs pure memory
 * pressure on the shared-LLC laptop class. The cap bounds
 * submit_seq - pix_seq (the in-flight window that pins grids from
 * chain-time alloc to the commit release) at 4K-class geometry.
 * AV1SUBMIT_FULL semantics = the existing backpressure contract
 * (the player collects, backs off, retries -- it already bounced
 * 6284x/-session off ring-full in the log). Smaller geometries
 * are uncapped (1080p grid = 7.9MB; 28 deep = 221MB is fine).
 * BRAN_FFNODES=N pins any cap, =0 disables.
 *
 * REVERT of the shipped default: BOTH rig and on-box
 * A/B measured the 16-node cap as a THROUGHPUT LOSS. Rig (2 lanes,
 * wine, full player, clean first-session data, TIDALWAVERTX): the
 * cap turned submit backpressure into caller idle -- submit_full
 * events 832-2878/session (vs 63-69 uncapped), CPU 1.24-1.27 cores
 * (vs 1.44-1.46), decode fps 16.7-17.0 (vs 19.0-19.6). The 
 * on-box log (i3-1215U, 6 lanes) decoded the SAME frame range ~10.5%
 * slower in wall time than (f=6000: 170.6s -> 189.2s; f=7530:
 * 220.7s -> 243.9s) with the cap + lfpipe pair shipped together. The
 * memory motivation was real but the OCC gate was the wrong lever: it
 * throttles exactly the deep-runway boxes it was protecting. Default
 * is now UNLIMITED ( shape); BRAN_FFNODES=N still pins a cap for
 * experiments (the env pin and its semantics are unchanged). */
static int ff_node_cap(void) {
    static int env_pin = -2;
    if (env_pin == -2) {
        const char *e = getenv("BRAN_FFNODES");
        env_pin = (e && *e) ? atoi(e) : -1;
        if (env_pin > FF_MAX_NODES) env_pin = FF_MAX_NODES;
    }
    if (env_pin >= 0) return env_pin;
    return FF_MAX_NODES;   /* unlimited by default */
}

/* THE R20 LIVE-BYTES SUBMIT BUDGET: the same census the player's
 * live-bytes backstop feeds (buf3 + grids + ecmaps + arena pool +
 * lfpack pool + scratch + instances), with the SAME BRAN_FRONTMB
 * pin and the same folded-lane default (768MB). 0 (the standing
 * kill switch) disables the byte gate. */
static long long ff_live_budget(void) {
    static long long bud = -2;
    if (bud == -2) {
        const char *e = getenv("BRAN_FRONTMB");
        bud = (e && *e) ? (long long)atoll(e) : 768;
        if (bud < 0) bud = 0;
        bud <<= 20;
    }
    return bud;
}

static int ff_submit_locked(av1dec_t *d, const uint8_t *pkt, size_t size,
                             int sample_tag) {
    if (!g_ff.started) return -1;
    if (g_ff.co != d) return -1;   /* owner scope */
    (void)d;
    /* wait for node slots + packet memory (backpressure; the caller
     * pumps lanes while waiting, and collection frees nodes) */
    ff_unit_t units[16];
    int nu = 0;
    int rc = av1ff_scan_packet(g_ff.co, pkt, size, units, 16, &nu);
    if (rc < 0) return -1;
    if (nu == 0) return -1;   /* nothing decodable in this packet */

    /* the 4K-class in-flight cap (see ff_node_cap). Checked
     * BEFORE the slot scan so a depth-capped submit costs two atomic
     * loads, not a ring walk. */
    {
        int cap = ff_node_cap();
        if (cap > 0) {
            int occ = __atomic_load_n(&g_ff.submit_seq,
                                      __ATOMIC_ACQUIRE)
                    - __atomic_load_n(&g_ff.pix_seq,
                                      __ATOMIC_ACQUIRE);
            if (occ < 0) occ = 0;
            if (occ >= cap) {
#ifdef BRAN_TELEM
                __sync_fetch_and_add(&g_av1_bt.submit_full, 1);
#endif
                return AV1SUBMIT_FULL;
            }
        }
    }

    /* THE R20 LIVE-BYTES SUBMIT CAP: the r19 unlimited window let a
     * behind-real-time pipeline hold the whole foundry ring live at
     * once (the field's 2.3GB S4 ride, the 20:08 log: the player's
     * lead clamp drains the FRONTIER but the ring refills
     * independently -- the same log held ~2GB even at lead 2-3,
     * riding 2.0-2.36GB through the 22s window). Gate the submit on
     * the SAME census the live-bytes backstop feeds: when the
     * censused live set exceeds the budget, refuse with
     * AV1SUBMIT_FULL (the standing backpressure contract -- the
     * caller pumps lanes, collects, frees nodes, retries). Unlike
     * the r14-era 16-NODE cap this binds ONLY where the live set
     * actually rides: a keeping-up box never sees it (the drained
     * shape sits far under the budget), so the throughput class the
     * node-count revert protected is untouched.
     *
     * THE FLOOR ESCAPE (the 300MB mechanism test): a budget below
     * the session's submit-time census floor (the fixed costs plus
     * the admitted batch -- measured 315MB at frame 1 on the rig
     * while the collect-time census read ~290) can never be
     * satisfied and the refusal loop froze the pipeline at frame 1
     * for 140s. Track the drain: while the census keeps falling the
     * refusal holds (real progress); once it stalls for this many
     * consecutive refusals, decide by the IN-FLIGHT WINDOW, not the
     * census alone.
     *
     * THE R21 ESCAPE FIX (why the field still rode 2GB on r20): the
     * old rule passed through after 200 stalls no matter WHAT was
     * holding the bytes. On a behind-real-time pipeline (the field
     * S4 shape: the present consumes slower than the decode
     * produces) the census stalls ABOVE the budget forever -- the
     * nodes are held by uncollected events, the census cannot fall
     * until the present eats them -- so every 200 refusals the cap
     * surrendered, the ring refilled, the census rose, and the cycle
     * repeated: the cap never bound anything (the r19 posture with
     * extra thrash). THE RULE NOW: the escape may fire ONLY when the
     * in-flight window (submit_seq - pix_seq) has drained to near
     * empty -- i.e. the census floor is the FIXED COSTS (the frame-1
     * freeze class: a budget below the session's banks), which is
     * the one case the passthrough was built for. While nodes still
     * hold the ring, the refusal HOLDS: the decode slows to the
     * present's pace, the live set rides at the budget, and the lag
     * is the honest cost of a box that cannot keep up -- the RAM
     * never rides wherever it wants again. */
    {
        long long lb = ff_live_budget();
        if (lb > 0) {
            long long live_bb =
                (long long)av1dec_buf3_live_bytes()
                + (long long)av1dec_grid_live_bytes()
                + (long long)av1dec_ecmaps_live_bytes()
                + (long long)av1_rt_arena_pool_bytes()
                + (long long)av1_lfpack_pool_bytes()
                + (long long)av1dec_scratch_bytes()
                + (long long)av1dec_inst_n()
                  * (long long)av1dec_t_size();
            int refuse = (live_bb > lb);
            static long long stall_live = -1;
            static int stall_n = 0;
            if (refuse) {
                if (stall_live < 0
                    || live_bb < stall_live - (1LL << 20)) {
                    /* the census is still falling: keep holding */
                    stall_live = live_bb;
                    stall_n = 0;
                } else if (++stall_n > 200) {
                    /* the escape: ONLY a drained in-flight window.
                     * A full window means the present is the
                     * bottleneck and the nodes will free only at
                     * its pace -- holding here is the whole point. */
                    int inflight = __atomic_load_n(&g_ff.submit_seq,
                                                  __ATOMIC_ACQUIRE)
                                 - __atomic_load_n(&g_ff.pix_seq,
                                                   __ATOMIC_ACQUIRE);
                    if (inflight < 0) inflight = 0;
                    if (inflight <= 2) {
                        refuse = 0;   /* the fixed-cost floor class */
                        stall_live = -1;
                    }
                    /* else: keep refusing. stall_n keeps counting;
                     * a later drain still escapes. */
                }
            } else {
                stall_live = -1;
                stall_n = 0;
            }
            if (refuse) {
#ifdef BRAN_TELEM
                __sync_fetch_and_add(&g_av1_bt.submit_full, 1);
#endif
                return AV1SUBMIT_FULL;
            }
        }
    }

    /* wait until enough IDLE node slots exist (contiguous ring use:
     * the packet's nodes are assigned consecutive seqs).
     *
 * NEVER block indefinitely. The recycling of a shown node
     * happens at COLLECT time -- on the caller's own thread -- so a
     * blocking wait here deadlocks the moment all node slots are
     * held by collected-pending events (the player submitted ~62
     * samples ahead against 8-16 nodes; the video thread froze
     * inside submit, the ring drained, the screen went black).
     * Instead: help the lanes for a couple of rounds, then return
     * AV1SUBMIT_FULL so the caller drains its event queue (freeing
     * nodes) and retries. */
    uint8_t *copy = NULL;
    int *rcp = NULL;
    int free_ok = 0;
    for (int spin = 0; spin < 2; spin++) {
        int sub = __atomic_load_n(&g_ff.submit_seq, __ATOMIC_ACQUIRE);
        int pix = __atomic_load_n(&g_ff.pix_seq, __ATOMIC_ACQUIRE);
        free_ok = 1;
        for (int k = 0; k < nu; k++) {
            ff_node_t *n = &g_ff.nodes[(sub + k) & (FF_MAX_NODES - 1)];
            /* acquire: pairs with the recycler's IDLE release store,
             * ordering the previous life's writes before our build */
            if (__atomic_load_n(&n->state, __ATOMIC_ACQUIRE)
                    != FFN_IDLE) { free_ok = 0; break; }
            /* RING-WRAP GUARD: a recycled slot may only be reused
             * once the PIXEL CURSOR has passed its previous seq. SEF
             * and coordinator-decoded nodes go READY without a pixel
             * commit and recycle at collect -- if their slot were
             * reused while pix_seq still trails the old seq, the
             * cursor's ff_node_seq(old) lookup would return NULL
             * forever and the entire pixel-commit chain (every later
             * frame) would stall: the on-box small-stream deadlock
             * (lr_crf18-class: 34 submitted, cursor frozen at 17). */
            if (__atomic_load_n(&n->seq, __ATOMIC_ACQUIRE)
                    >= pix) { free_ok = 0; break; }
        }
        if (free_ok) break;
        av1ff_pump();
        ff_yield();
    }
    if (!free_ok) {
#ifdef BRAN_TELEM
        __sync_fetch_and_add(&g_av1_bt.submit_full, 1);
#endif
        return AV1SUBMIT_FULL;   /* collect events, then retry */
    }
    if (!copy) {
        /* pooled packet copy (see ff_pkt_take) -- the pool's
         * blocks are recycled with the decoder's packets at exactly
         * these sizes, so steady state is memcpy-in/memcpy-out with
         * zero heap traffic */
        copy = ff_pkt_take(size);
        if (!copy) copy = (uint8_t *)malloc(size);
        rcp = ff_rcp_take();
        if (!rcp) rcp = (int *)malloc(sizeof(int));
        if (!copy || !rcp) {
            ff_pkt_give(copy, size);
            ff_rcp_give(rcp);
            return -1;
        }
        memcpy(copy, pkt, size);
        *rcp = 0;
    }
    /* re-scan the packet COPY so payload windows point into it */
    rc = av1ff_scan_packet(g_ff.co, copy, size, units, 16, &nu);
    if (rc < 0 || nu == 0) {
        ff_pkt_give(copy, size);
        ff_rcp_give(rcp);
        return -1;
    }

    int sample = sample_tag;
#ifdef BRAN_TELEM
    /* open the sample's staging slot + ring-occupancy census.
     * Caller thread; no node of this sample is visible yet. Slot
     * collisions are impossible: tags are the caller's mp4 index,
     * which is unique per submit within one decoder life -- and a
     * codec reset (the only tag restart) joins every lane and wipes
     * the evq/nodes in av1ff_set_owner before the first new submit. */
    av1_bt_sample_open(sample);
    __sync_fetch_and_add(&g_av1_bt.samples, 1);
    __sync_fetch_and_add(&g_av1_bt.nodes, nu);
    {
        int occ = __atomic_load_n(&g_ff.submit_seq, __ATOMIC_ACQUIRE)
                - __atomic_load_n(&g_ff.pix_seq, __ATOMIC_ACQUIRE);
        if (occ < 0) occ = 0;
        if (occ > FF_MAX_NODES) occ = FF_MAX_NODES;
        __sync_fetch_and_add(&g_av1_bt.occ_hist[occ], 1);
    }
#endif
    double t0 = ff_now_ms();
    g_ff.smp_t0[sample & 1023] = t0;
    g_ff.smp_frames[sample & 1023] = nu;
    __atomic_store_n(&g_ff.smp_err[sample & 1023], 0,
                     __ATOMIC_RELAXED);
    g_ff.co->frames_this_sample = nu;   /* av1dec_last_frames */

    for (int k = 0; k < nu; k++) {
        int seq = __sync_fetch_and_add(&g_ff.submit_seq, 1);
        ff_node_t *n = &g_ff.nodes[seq & (FF_MAX_NODES - 1)];
        /* FIX (the "rare nondeterministic race"): build the
         * node INVISIBLE and publish it with ONE release store.
         *
 * The order was memset -> seq -> state=WAIT ->... -> inst
         * -> is_last (post-loop). state=WAIT armed the chain duty on a
         * HALF-INITIALIZED node: a lane could enter av1ff_chain_step
         * before n->inst/n->hdr/n->tg were set (NULL inst -> crash,
         * stale windows -> decode divergence), and the post-loop
         * is_last write raced the event walk (wrong sample close).
         * ff_node_seq() is the ONLY lookup gate -- every consumer
         * resolves nodes by seq -- so: fill EVERYTHING while the slot
         * still carries its previous (never-recurring) seq tag, set
         * state, and publish the seq LAST. Nobody can observe the
         * node between the memset and the seq store. */
        memset(n, 0, sizeof *n);   /* full reset (keeps nothing) */
        /* -1 sentinel: the memset's seq=0 would transiently satisfy
         * ff_node_seq(0) during the FIRST submit (cursor 0 lookups:
         * the boot bug through the back door) */
        n->seq = -1;
        n->sample_idx = sample;
        n->pkt = copy;
        n->pkt_sz = size;
        n->pkt_rc = rcp;
        __sync_fetch_and_add(rcp, 1);
        n->hdr = units[k].hdr;
        n->hdr_size = units[k].hdr_size;
        if (getenv("FF_SDDEBUG"))
            fprintf(stderr, "SUBMIT seq=%d split=%d hsz=%d tgsz=%d "
                    "hdr=%ld\n", seq, units[k].split, units[k].hdr_size,
                    units[k].tg_size,
                    (long)(units[k].hdr - (const uint8_t *)0));
        n->tg = units[k].tg;
        n->tg_size = units[k].tg_size;
        n->split = units[k].split;
        n->first_err = 0x7fffffff;
        n->need_est = 0;    
        n->est_claim = 0;
        n->t_submit = t0;
#ifdef Z_DEBUG
        ff_torture_tick();   /* widen the inst -> publish window */
#endif
        n->inst = ff_inst_for(n);
        n->is_last = (k == nu - 1);   /* close marker: set pre-publish */
        /* frame-counter diagnostics mirror the OBU loop */
        g_ff.co->frame_counter = sample + 1;
        if (n->inst) {
            n->inst->frame_counter = sample + 1;
            n->inst->obu_seq = k + 1;
        }
        n->state = FFN_WAIT;
        __atomic_store_n(&n->seq, seq, __ATOMIC_RELEASE);   /* publish */
    }
    av1ff_wake();
    /* a node-creating submit is decode work STARTING
 * -- stamp the watchdog window. Covers every resume-after-
     * idle path that keeps the same decoder (the unpause, the
 * pause->seek, end-of-chase re-entries): the pre- window went
     * stale across any >=10s decode idle and the first post-idle
     * work unit bailed as an instant concealed error. FULL bounces
     * and scan refusals do NOT stamp (a wedged node ring must still
     * starve the watchdog and bail) -- only real work does. */
    { extern void av1_progress_stamp(void); av1_progress_stamp(); }
    return sample;
}

int av1ff_submit(av1dec_t *d, const uint8_t *pkt, size_t size,
                 int sample_tag) {
    /* THE WEDGE LATCH (r24): a latched foundry accepts no work.
     * The video thread reads AV1SUBMIT_WEDGED and runs its recovery
     * (the hard codec reset at the previous keyframe -- the
     * recreated decoder is sequential, so playback CONTINUES
     * instead of bouncing off a dead ring forever). */
    if (av1ff_wedged()) return AV1SUBMIT_WEDGED;
    ff_life_enter();
    int rc = ff_submit_locked(d, pkt, size, sample_tag);
    ff_life_leave();
    return rc;
}

/* collect runs under g_life_lock (wrapper below) so the emit
 * path's g_ff.co / node derefs can never overlap a teardown. */
static int ff_collect_locked(av1dec_t *d, uint8_t *rgb_out, int *rgb_valid,
                             int *closed, int *sample_idx, int *nf,
                             double *wall_ms) {
    (void)d;
    ff_event_t ev;
    if (!ff_evq_pop(&ev)) return 0;
    int wrote = 0;
    if (ev.kind == FFV_FRAME && ff_ev_node_live(&ev)) {
        av1ff_emit_frame(ev.node, g_ff.co, rgb_out);
        __atomic_store_n(&ev.node->collected, 1, __ATOMIC_RELEASE);
        wrote = 1;
        ff_recycle_check(ev.node);
    } else if (ev.kind == FFV_FRAME && ev.node) {
        ff_ev_stale_note(&ev);   /* node gone; frame lost */
    } else if (ev.kind == FFV_SEF) {
        av1ff_emit_sef(&ev, g_ff.co, rgb_out);
        wrote = 1;
        if (ev.hold) av1_buf3_release(g_ff.co, ev.hold);
    }
    /* non-FRAME events (SEF snapshots, CLOSE markers)
     * recycle their node HERE, at pop, REGARDLESS of last_of_sample.
 * The structure recycled only at last_of_sample; the era
     * papered over the leak class with the (racy) ERR early-recycle,
 * which removed -- so the pop-side recycle must now cover
     * every non-FRAME event or mid-sample SEF/ERR nodes leak their
     * ring slots one by one until submit wedges FULL forever (the
     * APG hang class: 32-slot ring drained by pyramid show-existing
     * frames). FRAME events recycled above at emit. */
    if (ev.kind != FFV_FRAME && ff_ev_node_live(&ev)) {
        __atomic_store_n(&ev.node->collected, 1, __ATOMIC_RELEASE);
        ff_recycle_check(ev.node);
    } else if (ev.kind != FFV_FRAME && ev.node) {
        ff_ev_stale_note(&ev);   /* already recycled */
    }
    if (rgb_valid) *rgb_valid = wrote;
    if (closed) *closed = ev.last_of_sample;
    if (sample_idx) *sample_idx = ev.sample_idx;
    if (nf) *nf = 0;
    if (wall_ms) *wall_ms = 0.0;
    if (ev.last_of_sample) {
        int si = ev.sample_idx & 1023;
        if (nf) *nf = g_ff.smp_frames[si];
        if (wall_ms) {
            double t0 = g_ff.smp_t0[si];
            *wall_ms = ev.ready_ts > t0 ? ev.ready_ts - t0 : 0.0;
        }
    }
    return 1;
}

int av1ff_collect(av1dec_t *d, uint8_t *rgb_out, int *rgb_valid,
                  int *closed, int *sample_idx, int *nf,
                  double *wall_ms) {
    /* R27: a wedged (frozen) session serves no events -- its nodes
     * are parked forever and its coordinator may already be gone
     * (the frozen detach keeps structures for the leaked thread,
     * but g_ff.co is not one of them once the player's recovery
     * destroys the decoder). Returning empty lets every caller's
     * normal "no event" path run its recovery. */
    if (av1ff_wedged()) return 0;
    ff_life_enter();
    int rc = ff_collect_locked(d, rgb_out, rgb_valid, closed, sample_idx,
                               nf, wall_ms);
    ff_life_leave();
    return rc;
}

int av1ff_all_done(void) {
    if (!g_ff.started) return 1;
    /* R27: a wedged session is done by definition -- its stuck
     * nodes never reach IDLE and every waiter must proceed to its
     * recovery instead of polling forever. */
    if (av1ff_wedged()) return 1;
    if (__atomic_load_n(&g_ff.evq_count, __ATOMIC_ACQUIRE) > 0) return 0;
    int sub = __atomic_load_n(&g_ff.submit_seq, __ATOMIC_ACQUIRE);
    if (sub == 0) return 1;
    if (__atomic_load_n(&g_ff.chain_seq, __ATOMIC_ACQUIRE) != sub) return 0;
    if (__atomic_load_n(&g_ff.pix_seq, __ATOMIC_ACQUIRE) != sub) return 0;
    if (__atomic_load_n(&g_ff.ev_seq, __ATOMIC_ACQUIRE) != sub) return 0;
    for (int k = 0; k < FF_MAX_NODES; k++)
        if (__atomic_load_n(&g_ff.nodes[k].state, __ATOMIC_ACQUIRE)
                != FFN_IDLE)
            return 0;
    return 1;
}

/* ------------------------------------------------------------------ */
/* public API wrappers (av1dec.h)                                      */
/* ------------------------------------------------------------------ */
int av1dec_submit(av1dec_t *d, const uint8_t *pkt, size_t size,
                 int sample_idx) {
    if (!d || !d->ff_owner) return -1;
    return av1ff_submit(d, pkt, size, sample_idx);
}

int av1dec_collect(av1dec_t *d, uint8_t *rgb_out, int *rgb_valid,
                   int *closed, int *sample_idx, int *nf,
                   double *wall_ms) {
    if (!d || !d->ff_owner) return 0;
    return av1ff_collect(d, rgb_out, rgb_valid, closed, sample_idx,
                         nf, wall_ms);
}

/* YUV-sink collect for the compact video queue. Identical event
 * ordering / collected / recycle / hold-release semantics to
 * av1ff_collect; instead of converting to RGB at collect time it
 * copies the output planes (grain applied first where present) into
 * the caller's compact 4:2:0 triple and reports the frame's w/h so
 * the present path converts exactly the region the RGB path would
 * have written. dst_ys/dst_cs are the destination strides; maxw/maxh
 * bound the copy (the slot is video-sized). */
int av1ff_collect_yuv(av1dec_t *d,
                      uint8_t *dy, uint8_t *du, uint8_t *dv,
                      int dst_ys, int dst_cs, int maxw, int maxh,
                      int *wrote, int *closed, int *sample_idx,
                      int *nf, double *wall_ms,
                      int *out_w, int *out_h) {
    if (av1ff_wedged()) return 0;   /* R27: see av1ff_collect */
    ff_event_t ev;
    if (!ff_evq_pop(&ev)) return 0;
    int wrote_l = 0, w_l = 0, h_l = 0;
    {
        static int kt_on = -1;
        if (kt_on < 0) kt_on = (getenv("BRAN_KINDTRACE") != NULL);
        if (kt_on)
            fprintf(stderr, "KIND=%d smp=%d evw=%d evh=%d co_w=%d\n",
                    ev.kind, ev.sample_idx, ev.w, ev.h,
                    g_ff.co ? g_ff.co->w : -1);
    }
    if (ev.kind == FFV_FRAME && ff_ev_node_live(&ev)) {
        av1ff_emit_frame_yuv(ev.node, g_ff.co, dy, du, dv, dst_ys,
                             dst_cs, maxw, maxh, &w_l, &h_l);
        __atomic_store_n(&ev.node->collected, 1, __ATOMIC_RELEASE);
        wrote_l = 1;
        ff_recycle_check(ev.node);
    } else if (ev.kind == FFV_FRAME && ev.node) {
        ff_ev_stale_note(&ev);   /* node gone; frame lost */
    } else if (ev.kind == FFV_SEF) {
        av1ff_emit_sef_yuv(&ev, g_ff.co, dy, du, dv, dst_ys, dst_cs,
                           maxw, maxh, &w_l, &h_l);
        wrote_l = 1;
        if (ev.hold) av1_buf3_release(g_ff.co, ev.hold);
    }
    /* non-FRAME pop-side recycle (see ff_collect_locked) */
    if (ev.kind != FFV_FRAME && ff_ev_node_live(&ev)) {
        __atomic_store_n(&ev.node->collected, 1, __ATOMIC_RELEASE);
        ff_recycle_check(ev.node);
    } else if (ev.kind != FFV_FRAME && ev.node) {
        ff_ev_stale_note(&ev);   /* already recycled */
    }
    if (wrote) *wrote = wrote_l;
    if (out_w) *out_w = w_l;
    if (out_h) *out_h = h_l;
    if (closed) *closed = ev.last_of_sample;
    if (sample_idx) *sample_idx = ev.sample_idx;
    if (nf) *nf = 0;
    if (wall_ms) *wall_ms = 0.0;
    if (ev.last_of_sample) {
        int si = ev.sample_idx & 1023;
        if (nf) *nf = g_ff.smp_frames[si];
        if (wall_ms) {
            double t0 = g_ff.smp_t0[si];
            *wall_ms = ev.ready_ts > t0 ? ev.ready_ts - t0 : 0.0;
        }
    }
    (void)d;
    return 1;
}

int av1dec_collect_yuv(av1dec_t *d,
                       uint8_t *dy, uint8_t *du, uint8_t *dv,
                       int dst_ys, int dst_cs, int maxw, int maxh,
                       int *wrote, int *closed, int *sample_idx,
                       int *nf, double *wall_ms,
                       int *out_w, int *out_h) {
    if (!d || !d->ff_owner) return 0;
    return av1ff_collect_yuv(d, dy, du, dv, dst_ys, dst_cs, maxw, maxh,
                             wrote, closed, sample_idx, nf, wall_ms,
                             out_w, out_h);
}

int av1dec_ff_done(av1dec_t *d) {
    if (!d || !d->ff_owner) return 1;
    return av1ff_all_done();
}

/* hold variant of av1ff_collect_yuv (zero-copy emit). Event
 * ordering / collected / recycle semantics are IDENTICAL; the only
 * differences: FFV_FRAME goes through av1ff_emit_frame_hold (hold
 * taken before recycle), and a clean no-grain FFV_SEF snapshot moves
 * its ev.hold to the caller instead of releasing it here. Grain and
 * unpooled cases copy into the caller's triple and report hold=NULL
 * (the caller's compact staging already has the bytes). */
int av1ff_collect_yuv_hold(av1dec_t *d,
                           const uint8_t **py, const uint8_t **pu,
                           const uint8_t **pv, int *pys, int *pcs,
                           av1_buf3_t **phold,
                           uint8_t *dy, uint8_t *du, uint8_t *dv,
                           int dst_ys, int dst_cs, int maxw, int maxh,
                           int *wrote, int *closed, int *sample_idx,
                           int *nf, double *wall_ms,
                           int *out_w, int *out_h) {
    if (av1ff_wedged()) return 0;   /* R27: see av1ff_collect */
    ff_event_t ev;
    if (!ff_evq_pop(&ev)) return 0;
    int wrote_l = 0, w_l = 0, h_l = 0;
    av1_buf3_t *hold_l = NULL;
    const uint8_t *hy = NULL, *hu = NULL, *hv = NULL;
    int hys = 0, hcs = 0;
    if (ev.kind == FFV_FRAME && ff_ev_node_live(&ev)) {
        av1ff_emit_frame_hold(ev.node, g_ff.co, &hy, &hu, &hv,
                              &hys, &hcs, &hold_l,
                              dy, du, dv, dst_ys, dst_cs, maxw, maxh,
                              &w_l, &h_l);
        __atomic_store_n(&ev.node->collected, 1, __ATOMIC_RELEASE);
        wrote_l = 1;
        ff_recycle_check(ev.node);   /* drops the inst share; the
                                      * hold taken above survives */
    } else if (ev.kind == FFV_FRAME && ev.node) {
        ff_ev_stale_note(&ev);   /* node gone; frame lost */
    } else if (ev.kind == FFV_SEF) {
        int w = ev.w, h = ev.h;
        if (w <= 0 || h <= 0) { w = g_ff.co->w; h = g_ff.co->h; }
        if (w > g_ff.co->width) w = g_ff.co->width;
        if (h > g_ff.co->height) h = g_ff.co->height;
        /* DFD GEOMETRY FIX -- the ring clamp on the zero-copy path.
         * The old branch bounded w/h only by the CONTAINER dims
         * (3840x2160), so a poisoned slot's SEF snapshot (native
         * metadata over half-res planes) rode out as a zero-copy hold
         * claiming 3840x2160 into a 1920x1080 ring slot -- the
         * present read then wraps the half-res plane exactly 4x (the
         * video "splits into 4 at the screen corners" field report).
         * Oversized frames now degrade to the compact copy path,
         * which clamps both the bytes and the entry dims. */
        if (ev.hold && ev.y
            && w <= maxw && h <= maxh
            && !av1dec_dfv6_active(g_ff.co)
            && !(g_ff.co->seq.film_grain_params_present &&
                 (ev.apply_grain || g_ff.co->gout[0]))) {
            /* clean SEF snapshot: zero-copy, hold ownership moves.
             * DFD v6: the v6 lane NEVER takes this branch -- its
             * slot planes are (fit luma, CODED chroma) and the
             * ring's 4:2:0 expects half-size chroma; the zero-copy
             * would publish coded chroma bytes over a 960x540
             * geometry (the measured SEF-frame chroma blowup).
             * The compact copy below runs the v6 chroma fold. */
            hy = ev.y; hu = ev.u; hv = ev.v;
            hys = ev.ys; hcs = ev.cs;
            w_l = w; h_l = h;
            hold_l = ev.hold;   /* caller releases */
        } else if (ev.hold && ev.y && ev.u
                   && av1dec_dfv6_active(g_ff.co)
                   && g_ff.co->chroma_pt
                   && w <= maxw && h <= maxh
                   && !(g_ff.co->seq.film_grain_params_present &&
                        (ev.apply_grain || g_ff.co->gout[0]))) {
            /* THE R17 CHROMA PASSTHROUGH, SEF TWIN: stage a CFULL
             * triple (fit-folded luma + the slot's CODED chroma
             * verbatim) and hand it out with the hold -- the SEF's
             * shown frame presents with the SAME 1:1 chroma the
             * direct frames get (the folded-420 SEF would flicker
             * soft against its sharp neighbors on every altref
             * show). The luma folds through the coordinator's
             * sef_fold scratch (the v10 native-slot case) or passes
             * 1:1 (already-fit slots); the chroma copies row-by-row
             * at the coded geometry. OOM degrades to the compact
             * 420 path below (never a crash). */
            const uint8_t *sy3 = ev.y, *su3 = ev.u, *sv3 = ev.v;
            int sys3 = ev.ys, scs3 = ev.cs;
            int fold_ok = 1;
            if (g_ff.co->fit_sh && g_ff.co->dfd_v10
                && !g_ff.co->dfd_v3 && ev.ys >= (w << g_ff.co->fit_sh))
                fold_ok = av1_dfdv10_sef_fold_pub(g_ff.co, ev.y, ev.ys,
                                                  w, h, &sy3, &sys3);
            if (fold_ok) {
                int sb = 128;
                int bw = (w + sb - 1) & ~(sb - 1);
                int bh = (h + sb - 1) & ~(sb - 1);
                av1_buf3_t *b = av1_buf3_acquire(g_ff.co, bw, bh);
                if (b) {
                    for (int r = 0; r < h; r++)
                        memcpy(b->p[0] + (size_t)r * b->y_stride,
                               sy3 + (size_t)r * sys3, w);
                    for (int r = 0; r < h; r++) {
                        memcpy(b->p[1] + (size_t)r * b->c_stride,
                               su3 + (size_t)r * scs3, w);
                        memcpy(b->p[2] + (size_t)r * b->c_stride,
                               sv3 + (size_t)r * scs3, w);
                    }
                    hy = b->p[0]; hu = b->p[1]; hv = b->p[2];
                    hys = b->y_stride; hcs = b->c_stride;
                    w_l = w; h_l = h;
                    hold_l = b;
                    /* the slot's own hold dies here (ours replaces it) */
                    av1_buf3_release(g_ff.co, ev.hold);
                } else {
                    av1ff_emit_sef_yuv(&ev, g_ff.co, dy, du, dv, dst_ys,
                                       dst_cs, maxw, maxh, &w_l, &h_l);
                    av1_buf3_release(g_ff.co, ev.hold);
                }
            } else {
                /* the luma fold's scratch failed (a mid-session
                 * geometry change): the compact 420 path, never a
                 * partial-stage handoff */
                av1ff_emit_sef_yuv(&ev, g_ff.co, dy, du, dv, dst_ys,
                                   dst_cs, maxw, maxh, &w_l, &h_l);
                av1_buf3_release(g_ff.co, ev.hold);
            }
        } else {
            av1ff_emit_sef_yuv(&ev, g_ff.co, dy, du, dv, dst_ys,
                               dst_cs, maxw, maxh, &w_l, &h_l);
            if (ev.hold) av1_buf3_release(g_ff.co, ev.hold);
        }
        wrote_l = 1;
    }
    /* non-FRAME pop-side recycle (see ff_collect_locked) */
    if (ev.kind != FFV_FRAME && ff_ev_node_live(&ev)) {
        __atomic_store_n(&ev.node->collected, 1, __ATOMIC_RELEASE);
        ff_recycle_check(ev.node);
    } else if (ev.kind != FFV_FRAME && ev.node) {
        ff_ev_stale_note(&ev);   /* already recycled */
    }
    if (py) *py = hy;
    if (pu) *pu = hu;
    if (pv) *pv = hv;
    if (pys) *pys = hys;
    if (pcs) *pcs = hcs;
    if (phold) *phold = hold_l;
    if (wrote) *wrote = wrote_l;
    if (out_w) *out_w = w_l;
    if (out_h) *out_h = h_l;
    if (closed) *closed = ev.last_of_sample;
    if (sample_idx) *sample_idx = ev.sample_idx;
    if (nf) *nf = 0;
    if (wall_ms) *wall_ms = 0.0;
    if (ev.last_of_sample) {
        int si = ev.sample_idx & 1023;
        if (nf) *nf = g_ff.smp_frames[si];
        if (wall_ms) {
            double t0 = g_ff.smp_t0[si];
            *wall_ms = ev.ready_ts > t0 ? ev.ready_ts - t0 : 0.0;
        }
    }
    (void)d;
    return 1;
}

/* public wrapper (av1dec.h) */
int av1dec_collect_yuv_hold(av1dec_t *d,
                            const uint8_t **py, const uint8_t **pu,
                            const uint8_t **pv, int *pys, int *pcs,
                            av1dec_hold_t **phold,
                            uint8_t *dy, uint8_t *du, uint8_t *dv,
                            int dst_ys, int dst_cs, int maxw, int maxh,
                            int *wrote, int *closed, int *sample_idx,
                            int *nf, double *wall_ms,
                            int *out_w, int *out_h) {
    if (!d || !d->ff_owner) return 0;
    return av1ff_collect_yuv_hold(d, py, pu, pv, pys, pcs,
                                  (av1_buf3_t **)phold,
                                  dy, du, dv, dst_ys, dst_cs,
                                  maxw, maxh,
                                  wrote, closed, sample_idx, nf,
                                  wall_ms, out_w, out_h);
}

/* debug hook: the instance that decoded `sample` (by the time collect
 * returns it may already be recycled -- best effort) */
av1dec_t *av1ff_debug_inst(int sample) {
    for (int s = g_ff.submit_seq - 1; s >= 0 && s >= g_ff.submit_seq - 16; s--) {
        ff_node_t *n = ff_node_seq(s);
        if (n && n->sample_idx == sample && n->inst) return n->inst;
    }
    return NULL;
}

/* debug: dump scheduler state (stall diagnosis) */
void av1ff_stall_dump(void);
void av1ff_stall_dump(void) {
    fprintf(stderr,
            "STALL chain=%d pix=%d ev=%d sub=%d busy=%d\n",
            g_ff.chain_seq, g_ff.pix_seq, g_ff.ev_seq, g_ff.submit_seq,
            g_ff.chain_busy);
    for (int k = 0; k < FF_MAX_NODES; k++) {
        ff_node_t *n = &g_ff.nodes[k];
        if (n->state == FFN_IDLE) continue;
        fprintf(stderr, "  node[%d] seq=%d st=%d gates=%d left=%d "
                "err=%d smp=%d fused=%d dclaim=%d ddone=%d lf=%d "
                "nt=%d ticket=%d\n", k, n->seq, n->state, n->ngates,
                n->p1_left, n->first_err, n->sample_idx, n->fused,
                n->decode_claim, n->decode_done, n->lf_claim, n->nt,
                n->p1_ticket);
        for (int g = 0; g < n->ngates; g++) {
            ff_node_t *wg = ff_node_seq(n->gate_seq[g]);
            fprintf(stderr, "    gate[%d] wseq=%d wst=%d\n", g,
                    n->gate_seq[g],
                    wg ? __atomic_load_n(&wg->state,
                                         __ATOMIC_ACQUIRE) : -1);
        }
    }
}

/* coordinator-mode probes (av1dec.c chain step) */
int av1ff_co_mode(void) {
    return __atomic_load_n(&g_ff.co_mode, __ATOMIC_ACQUIRE);
}
void av1ff_set_co_mode(void) {
#ifdef BRAN_TELEM
    __sync_fetch_and_add(&g_av1_bt.co_fallbacks, 1);
#endif
    __atomic_store_n(&g_ff.co_mode, 1, __ATOMIC_RELEASE);
}
/* the keyframe heal -- see the chain-step comment in
 * av1dec.c. The latch is a bounded GOP-scoped degradation, never a
 * session-long one. */
void av1ff_clear_co_mode(void) {
#ifdef BRAN_TELEM
    __sync_fetch_and_add(&g_av1_bt.co_heals, 1);
#endif
    __atomic_store_n(&g_ff.co_mode, 0, __ATOMIC_RELEASE);
}
