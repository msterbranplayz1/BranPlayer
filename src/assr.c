/* ==========================================================================
 * assr.c -- BranPlayer's clean-room ASS/SSA subtitle renderer.
 *
 * Clean-room provenance: implemented from the PUBLIC Advanced
 * SubStation Alpha format documentation (Aegisub's ASS tag reference
 * and the VSFilter-era format descriptions) and black-box screenshot
 * comparison against reference renderers.  NO libass or VSFilter
 * source was consulted.
 *
 * Quality notes: the blur is a REAL gaussian (exact sigma mapping);
 * each layer is blurred ONCE from its own un-blurred source into a
 * canvas padded by 3*sigma, outlines dilate through an exact Euclidean
 * distance transform with a 1px AA rim, drawings and vector clips
 * fill as per-contour even-odd paths at 4x4 supersampling, and the
 * event bbox/lim caps follow bord + 2.6*blur + shadow so glow-class
 * events render whole.
 *
 * Pipeline (one pass per animation bucket, cached per event):
 *   1. parse the header once ([Script Info] + [V4+ Styles])
 *   2. per event, walk the Text field: override blocks {...} mutate a
 *      running state; every character / drawing snapshot becomes a
 *      unit carrying the state that was live at its position
 *   3. layout: hard breaks + wrap-style wrapping, per-line ascent/
 *      descent, numpad anchoring against margins / \pos
 *   4. raster: per-unit coverage (GDI glyph bitmaps / polygon fill),
 *      affine warp (fscx/fscy/frz around the anchor, frx/fry as
 *      cos-compression), disc dilate for \bord, gaussian blur for
 *      \be/\blur, shadow / outline / fill planes, karaoke colors,
 *      \clip (rect + vector) as a final mask multiply
 *   5. composite: active events scaled bilinearly into the overlay
 *
 * Coordinates: layout is in SCRIPT space (PlayRes units); event
 * bitmaps are rendered in FRAME space (PlayRes scaled by the video
 * frame size, honoring ScaledBorderAndShadow for bord/shad/blur);
 * the overlay is DEST space (the player's video dest rect).
 * ========================================================================== */

/* SSE2 is the x64 baseline -- the compose/paint hot loops
 * use it (guarded; the scalar fallback stays for any odd build) */
#if defined(__SSE2__) || defined(_M_X64)
#include <emmintrin.h>
#endif

#ifdef ASSR_HOST
/* ---- host (Linux) unit-test build: fake glyph provider -------------- */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <wchar.h>
#include <time.h>
typedef unsigned char uint8_t;
typedef unsigned short uint16_t;
typedef unsigned int uint32_t;
#define ASSR_API
/* the seek-pending marker introduced LONG and
 * InterlockedExchange unconditionally; the host build (no windows.h)
 * has been broken since.  Host unit tests are single-threaded by
 * construction, so a plain load/store exchange is semantically
 * identical (and keeps the crash-corpus / ghost rigs native+fast). */
typedef int LONG;
static LONG InterlockedExchangeHost(volatile LONG *p, LONG v)
{
    LONG o = *p;
    *p = v;
    return o;
}
#define InterlockedExchange(p, v) InterlockedExchangeHost((p), (v))
#else
/* ---- win32 engine build --------------------------------------------- */
#include <windows.h>
#include <emmintrin.h>   /* SSE2 gauss kernels */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#define ASSR_API
#endif

#include "assr.h"

/* ==========================================================================
 * 1. basic types + small utilities
 * ========================================================================== */

typedef struct { uint8_t b, g, r, a; } assr_col_t;  /* a: 255 = opaque */

/* raster-cache key helpers (defs in section 6b) */
static uint64_t assr_fnv64(const char *s);
static uint32_t q16(double v);

typedef struct { double x1, y1, x2, y2; } assr_rect_t;

static double a_clamp(double v, double lo, double hi)
{ return v < lo ? lo : (v > hi ? hi : v); }

static double a_lerp(double a, double b, double t)
{ return a + (b - a) * t; }

/* a monotonic wall clock for the prewarm cheap-gate and the
 * DEBUG_ACT per-event raster timings. Host: clock_gettime; win32:
 * QPC (windows.h is included above in the non-host branch). */
/* stage-2: layer-pipeline wall time per render_event
 * (audit-only, BRAN_PASSPROF; reset at each render_event) */
static double g_rp_warp, g_rp_blur, g_rp_dil, g_rp_store, g_rp_paint;
static double g_rp_drfill;
static int g_dil_calls;           /* dilate census */
static double g_rp_edt, g_rp_edtw; /* EDT wall time */
static double g_rp_dseed, g_rp_edtrun, g_rp_dthr;
static double g_dil_n;             /* dilate count (double) */
static double g_rp_xyseed, g_rp_xythr;

static double assr_now_ms(void)
{
#ifdef ASSR_HOST
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec * 1000.0 + (double)ts.tv_nsec / 1e6;
#else
    LARGE_INTEGER fq, pc;
    if (!QueryPerformanceFrequency(&fq) || !QueryPerformanceCounter(&pc))
        return 0.0;
    return (double)pc.QuadPart * 1000.0 / (double)fq.QuadPart;
#endif
}

/* ASS colour literals: &HAABBGGRR& / &HBBGGRR& (A 00 = opaque) and the
 * decimal BGR form some tools emit (c 255 -> red).  Returns 1 if a
 * value was parsed. */
static int assr_parse_color(const char *s, assr_col_t *out)
{
    if (!s || !out) return 0;
    while (*s == ' ' || *s == '\t') s++;
    unsigned v = 0; int n = 0;
    if (s[0] == '&' && (s[1] == 'H' || s[1] == 'h')) {
        s += 2;
        while (n < 8) {
            int d = -1;
            if (*s >= '0' && *s <= '9') d = *s - '0';
            else if (*s >= 'a' && *s <= 'f') d = *s - 'a' + 10;
            else if (*s >= 'A' && *s <= 'F') d = *s - 'A' + 10;
            else break;
            v = (v << 4) | (unsigned)d; s++; n++;
        }
        if (*s == '&') s++;
    } else if (s[0] == 'H' || s[0] == 'h') {
        s += 1;
        while (n < 8) {
            int d = -1;
            if (*s >= '0' && *s <= '9') d = *s - '0';
            else if (*s >= 'a' && *s <= 'f') d = *s - 'a' + 10;
            else if (*s >= 'A' && *s <= 'F') d = *s - 'A' + 10;
            else break;
            v = (v << 4) | (unsigned)d; s++; n++;
        }
    } else {
        /* decimal: BGR with no alpha */
        char *end = NULL;
        long d = strtol(s, &end, 10);
        if (end == s) return 0;
        v = (unsigned)d; n = 6;
    }
    if (n == 0) return 0;
    if (n <= 2) {            /* &HAA& : alpha-only value */
        out->a = (uint8_t)(v & 0xFF);
        return 1;            /* caller knows the context (alpha tag) */
    }
    /* CHANNEL FIX: in &HAABBGGRR& the LOW byte is RED and
 * byte 2 is BLUE. assigned them backwards, so
     * every chromatic colour mirrored (whites/blacks are symmetric
     * and hid it): the OP credits rendered B488EE where the reference
     * shows E888B8. Proven by the gray+white-burn color oracle:
     * 0/17 moments SWAPPED post-fix. */
    if (n <= 4) {            /* &HBGR& */
        out->r = (uint8_t)(v & 0xFF);
        out->g = (uint8_t)((v >> 8) & 0xFF);
        out->b = (uint8_t)((v >> 16) & 0xFF);
        out->a = 0;
    } else {                 /* &HAABBGGRR& */
        out->r = (uint8_t)(v & 0xFF);
        out->g = (uint8_t)((v >> 8) & 0xFF);
        out->b = (uint8_t)((v >> 16) & 0xFF);
        out->a = (uint8_t)((v >> 24) & 0xFF);
    }
    return 1;
}

/* &HAA& alpha value alone (for \alpha/\1a..): returns alpha or -1. */
static int assr_parse_alpha(const char *s)
{
    while (s && (*s == ' ' || *s == '\t')) s++;
    if (!s) return -1;
    unsigned v = 0; int n = 0;
    if (s[0] == '&' && (s[1] == 'H' || s[1] == 'h')) s += 2;
    else if (s[0] == 'H' || s[0] == 'h') s += 1;
    else return -1;
    while (n < 2) {
        int d = -1;
        if (*s >= '0' && *s <= '9') d = *s - '0';
        else if (*s >= 'a' && *s <= 'f') d = *s - 'a' + 10;
        else if (*s >= 'A' && *s <= 'F') d = *s - 'A' + 10;
        else break;
        v = (v << 4) | (unsigned)d; s++; n++;
    }
    if (n == 0) return -1;
    return (int)(v & 0xFF);
}

/* "H:MM:SS.cc" -> ms.  Returns 0 on failure. */
static int assr_parse_time(const char *s)
{
    if (!s) return 0;
    int h = 0, m = 0, sec = 0, cs = 0, got = 0;
    while (*s == ' ') s++;
    if (!(*s >= '0' && *s <= '9')) return 0;
    while (*s >= '0' && *s <= '9' && h < 100000) h = h * 10 + (*s++ - '0');
    while (*s >= '0' && *s <= '9') s++;   /* drop excess digits */
    if (*s != ':') return 0;
    s++;
    for (int k = 0; k < 2; k++) {
        if (!(*s >= '0' && *s <= '9')) return 0;
        m = m * 10 + (*s++ - '0');
    }
    if (*s != ':') return 0;
    s++;
    for (int k = 0; k < 2; k++) {
        if (!(*s >= '0' && *s <= '9')) return 0;
        sec = sec * 10 + (*s++ - '0');
    }
    if (*s == '.' || *s == ',') {
        s++;
        int digits = 0;
        long frac = 0;
        while (*s >= '0' && *s <= '9' && digits < 3) {
            frac = frac * 10 + (*s++ - '0');
            digits++;
        }
        while (*s >= '0' && *s <= '9') s++;   /* extra digits: drop */
        /* the fraction is a decimal of a second: "5"=500ms,
         * "08"=80ms, "080"=80ms */
        if (digits == 1) cs = (int)(frac * 100);
        else if (digits == 2) cs = (int)(frac * 10);
        else cs = (int)frac;
    }
    /* hostile timestamps ("999999999:99:99") overflow
     * the int arithmetic above silently; clamp to a 24-day ceiling
     * (still far past any real subtitle end, cannot wrap). */
    {
        long long ms = ((long long)(h * 60 + m) * 60 + sec) * 1000 + cs;
        if (ms > 2000000000LL) ms = 2000000000LL;
        if (ms < 0) ms = 0;
        return (int)ms;
    }
}

static int a_stricmp(const char *a, const char *b)
{
    while (*a && *b) {
        char x = *a, y = *b;
        if (x >= 'a' && x <= 'z') x -= 32;
        if (y >= 'a' && y <= 'z') y -= 32;
        if (x != y) return (int)(unsigned char)x - (int)(unsigned char)y;
        a++; b++;
    }
    return (int)(unsigned char)*a - (int)(unsigned char)*b;
}

/* case-insensitive line prefix match; returns len of prefix or 0 */
static int line_prefix(const char *p, const char *line)
{
    int n = 0;
    while (p[n] && line[n]) {
        char a = p[n], b = line[n];
        if (a >= 'a' && a <= 'z') a -= 32;
        if (b >= 'a' && b <= 'z') b -= 32;
        if (a != b) return 0;
        n++;
    }
    return p[n] ? 0 : n;
}

/* ==========================================================================
 * 2. styles + script
 * ========================================================================== */

typedef struct {
    char     name[64];
    char     fontname[64];
    double   fontsize;
    assr_col_t c1, c2, c3, c4;      /* primary/secondary/outline/back */
    int      bold, italic, underline, strikeout;
    double   scalex, scaley;        /* percent */
    double   spacing;               /* letter spacing, PlayRes px */
    double   angle;                 /* \frz degrees (style level) */
    int      border_style;          /* 1 = outline, 3 = opaque box */
    double   outline, shadow;
    int      alignment;             /* numpad 1..9 */
    int      margin_l, margin_r, margin_v;
    int      encoding;
} assr_style_t;

typedef struct {
    int    start_ms, end_ms;
    int    layer;
    int    style_idx;
    int    margin_l, margin_r, margin_v;   /* 0 = use style's */
    char  *text;                    /* the Text field ONLY (tags kept) */
    int    is_comment;
    /* lazy classification. -1 = not scanned, 0 = none,
     * ASSR_EVF_KARAOKE = karaoke (\k/\kf/\ko: ink switches at slot
     * times, must re-raster per bucket).  A pure \fad event has
     * static ink (the envelope is compose-side since F3) -- that
     * distinction is the outro storm's cache-hit rate. */
    int    flags_hint;
    /* F3: collision offset for THIS compose pass (frame px,
     * upward negative).  Computed fresh in assr_render's collision
     * pass; consumed by the blit's anchor math.  Not part of any
     * cache key -- it is layout, not ink. */
    double coll_dy;
} assr_event_t;

/* F45: THE PER-EVENT ANIM/VISUAL MEMO. event_epoch,
 * event_anim_key, event_animated and ev_visual_state re-parse the
 * event's full tag text on EVERY call (strchr walk + strtod per \t
 * window); the call sites are per-CACHE-ENTRY per pass
 * (cache_release_dead), per-EVENT per pass (the serial gate, the
 * compose visual term).  Measured on the TQQ outro: the release walk
 * alone grows LINEARLY with the accumulated state-key entries (each
 * heart tick mints a new entry) -- rel=17ms/s of pass time, 41ms/pass
 * by outro+3.1s, the dominant term of the 53ms mean / 130ms worst.
 * The memo parses the tag text ONCE per event (lazily, worker-only --
 * the same single-thread contract flags_hint already uses) and the
 * consumers become int-table walks.  Every predicate is a verbatim
 * port of the scan it replaces; the two scans keep SEPARATE verdict
 * fields where they historically disagree (event_epoch ignores \pos
 * and treats \fade( as no-fad; ev_visual_state honors
 * first-geometry-wins and both \fad(/\fade()). */
typedef struct assr_evmeta {
    uint8_t  done;        /* 0 = not built yet */
    uint8_t  animated;    /* event_animated's verdict (verbatim) */
    uint8_t  has_k;       /* event_epoch's \k family */
    uint8_t  ep_has_fad;  /* event_epoch's "\fad(" ONLY */
    uint8_t  ep_has_move; /* event_epoch's \move( (no \pos guard) */
    uint8_t  ep_has_mw;   /* \move with an explicit window (nv>=6) */
    uint8_t  vs_has_pos;  /* ev_visual_state \pos (first-geometry) */
    uint8_t  vs_has_move; /* ev_visual_state \move (first-geometry) */
    uint8_t  fade_mode;   /* ev_visual_state: 0 none, 1 \fad, 2 \fade */
    uint8_t  has_clip;    /* first static rect \clip */
    uint8_t  has_canim;   /* n_cwin > 0 */
    /* chained (\clip) windows -- shared cap with the
     * assr_evgeo_t twin below */
#define ASSR_MAX_CLIPWIN 4
    /* THE CHAINED CLIP-WINDOW TABLE (the
     * ev_meta twin of assr_evgeo_t's clip_w* arrays; the old
     * single-slot ctx1/cat1 fields kept only the FIRST window and
     * rejected the collapsed close-out target). */
    uint8_t  n_cwin;
    double   cwin_x1[ASSR_MAX_CLIPWIN], cwin_y1[ASSR_MAX_CLIPWIN];
    double   cwin_x2[ASSR_MAX_CLIPWIN], cwin_y2[ASSR_MAX_CLIPWIN];
    int      cwin_t1[ASSR_MAX_CLIPWIN], cwin_t2[ASSR_MAX_CLIPWIN];
    double   cwin_acc[ASSR_MAX_CLIPWIN];
    uint16_t n_win;       /* \t windows + folded move window */
    uint16_t win_cap;
    int      (*win)[2];   /* exact-size malloc; parse order */
    int      move_t1, move_t2;
    /* ev_visual_state's static arguments (verbatim) */
    double   f_in, f_out, fa1, fa2, fa3;
    int      ft1, ft2, ft3, ft4;
    double   mx1, my1, mx2, my2;
    int      mt1, mt2;
    double   posx, posy;
    double   clx1, cly1, clx2, cly2;
    /* F51: the CACHED STATE KEY. For a state-const event
     * (n_win == 0, no \k) every visual term the state key hashes is
     * time-invariant, so the key is computed ONCE and reused for the
     * whole life.  -1 = not computed yet; 0 = computation failed
     * (fall through to the parse every tick, the pre-F51 path). */
    int      skey_memo;
} assr_evmeta_t;

struct assr_script {
    /* [Script Info] */
    int    play_res_x, play_res_y;  /* defaults 384x288 */
    int    wrap_style;              /* 0..3 */
    int    scaled_bs;               /* ScaledBorderAndShadow */
    int    ycbcr_matrix;            /* 0 unknown, 1 tv.601, 2 tv.709,
                                     * 3 pc.601, 4 pc.709 (informational) */
    assr_style_t *style;
    int    n_style, cap_style;
    assr_event_t *ev;
    int    n_ev, cap_ev;
    /* render cache (per script; single subtitle track per selection) */
    struct assr_evimg *img_cache;   /* LRU array, see section 10 */
    int    img_cache_n, img_cache_cap;
    int   *hidx;                    /* F5: hash(ev,bucket) index */
    /* ckey -> entry index (the donor lookup). The donor
     * path used to scan every entry on every animated-event MISS --
     * at the storm's 1300 misses/pass that is 2.6M comparisons per
     * pass of pure overhead.  Statics only (a few hundred keys). */
    uint64_t *ck_keys;              /* 0 = empty slot */
    int     *ck_ent;
    int      ck_cap, ck_n;
    /* F28: ckey -> last_end_ms over ALL events (the
     * flipbook liveness).  The reaper frees a dead event's entry
     * at end+50ms even when LATER events carry the same content
     * key (the 8$Signs ornament: 15 flips, 40ms apart, same
     * drawing, only \pos differs) -- every other flip re-rendered
     * fresh at 50-75ms against a 40ms cadence (the GREENFILE
     * 0:58-1:02 "delay between vector draws").  An entry whose
     * ckey is still demanded survives until the CONTENT's last
     * event ends; the byte cap still governs memory. */
    uint64_t *ckl_key;              /* 0 = empty slot */
    int32_t  *ckl_end;              /* last end_ms of that ckey */
    int       ckl_cap, ckl_n;
    /* per-event last prewarm cost (ms); > ASSR_PW_CAP_MS
     * blacklists the event for prewarm (the unbudgeted 100-460ms
     * worker-pass spikes at the 58.1s stack). -1 = not yet probed. */
    float  *pw_cost;
    int    n_pw_cost;
    /* the prewarm drain's scan cursor, PER SCRIPT.
     * It was a file-static (s_pw_cursor) shared by every script in
     * the process; after a track/file switch the leftover value
     * could exceed the NEW script's n_ev by more than one n_ev (the
     * field crash: cursor 9779 vs n_ev 3578), and both the in-loop
     * `i -= n_ev` and the end-of-drain `cursor -= n_ev` subtract AT
     * MOST ONCE -- ev[i] read 2645 entries past the array end (the
     * crash log's READ at 0x73 = ev[6223].text garbage).  Per-script
     * storage makes a stale high value structurally impossible, and
     * the drain's wrap arithmetic is modulo-normalized as defense in
     * depth (see prewarm_drain). */
    int    pw_cursor;
    /* last-composite state (overlay rewrite suppression) */
    int64_t last_serial;            /* content serial at last write */
    int    last_w, last_h, last_vidw, last_vidh, last_now;
    int    last_active;             /* count written last time */
    int    last_deferred;           /* budget deferrals in
                                     * the last pass; >0 keeps the
                                     * serial gate open (fill goes
                                     * on next tick) */
    uint32_t pin_gen;              /* F10: current pass
                                     * generation for entry pins */
    int    defer_rot;               /* round-robin
                                     * compose start under deferral --
                                     * the pass resumes where the last
                                     * one starved, so permanent churn
                                     * (ED \t rolls) cannot pin the
                                     * layer/file-order tail behind
                                     * the budget every pass (field
                                     * log: ED painted 13/56, stale
                                     * ink 620ms behind) */
    double fresh_cost_ema;         /* F44: EMA of the per-event
                                    * fresh-raster wall cost (ms) --
                                    * the adaptive F43 cap's input */
    /* F49: CLASS-SPLIT EMAs. The single all-class EMA let a
     * minority of expensive events (the ED banners, 6-9ms per fresh
     * raster) POISON the cap for a 20x-larger cheap population (the
     * confetti, ~0.05ms): 16/EMA collapsed to ~5 fresh renders/pass
     * and ~1150 of ~2300 live confetti events were deferred for
     * their ENTIRE life (measured, storm rig 1373.4-1373.8s) -- the
     * entry is never stored, the constant state key can never hit,
     * and the storm paints half its dots.  The cheap class (first
     * render measured <= ASSR_CHEAP_MS) and the expensive class now
     * track separate EMAs and separate fresh caps. */
    double fresh_ema_cheap;        /* F49: EMA over cheap-class renders */
    double fresh_ema_exp;          /* F49: EMA over expensive renders */
    assr_lag_stats_t lag;          /* subtitle-lag telemetry
                                     * (assr.h) -- what the worker
                                     * did and what it cost; the
                                     * player's SUBLAG log reads and
                                     * resets it every 5s on the
                                     * SAME thread, lock-free */
    int    onset_budget_ms;         /* adaptive (12..40) */
    /* cache generation. A seek is a timeline DISCONTINUITY:
     * animated entries hold rasters sampled at times the playback
 * will never pass through again in order, and the code
     * let them linger until the (now epoch-aware) release re-derived
     * their liveness -- after a seek the whole visible set churned
     * then back -- the text is even laggier": the outro-storm
     * entries from the pre-seek visit were still holding slots and
     * bytes while the post-seek re-render fought them).  The player
     * now bumps this generation at every seek; assr_render drops
     * every animated entry of a past generation in one pass and
     * resets the serial gate, so the post-seek compose starts from
     * a clean slate exactly like a fresh load (statics survive:
     * their rasters are time-independent). */
    uint32_t cache_gen;
    uint32_t seen_gen;              /* generation the entries reflect */
    /* the WORKER-SIDE generation snapshot the current
     * pass stamps its renders with.  assr_seek_invalidate bumps
     * cache_gen from the UI THREAD at seek-commit; a render already
     * mid-pass must not stamp new entries with the post-seek gen
     * (they would validate as post-seek while carrying pre-seek
     * pixels).  gen_eff is copied from cache_gen at the TOP of
     * assr_render, after the pending seek is consumed. */
    uint32_t gen_eff;
    /* DEFERRED SEEK INVALIDATION. assr_seek_invalidate used
     * to free entry bitmaps, COMPACT the entry array and free the
     * hash index -- called from the PLAYER'S UI THREAD while the
     * render worker was mid-assr_render on the same structures.  The
 * comment claimed safety ("assr_render itself is
     * worker-only") but nothing serializes the two call sites: the
     * worker's cache_get/render/compose hold pointers into
     * img_cache and hidx across the whole pass.  Race-reproduced:
     * two-thread rig (worker renders the 1307-event storm while a
     * UI-thread loop calls assr_seek_invalidate every 1-5ms):
     * "Unhandled page fault on read access" in 2 of 20 60s runs --
     * corruptions poison the cache state permanently (freed px still
     * indexed: the "restart the file to get text back" report).
     * The flag is written with an atomic release store by the UI
     * thread and acquired/consumed by the worker at the TOP of
     * assr_render, before any pointer is taken.  The public
     * assr_seek_invalidate is now split: a THREAD-SAFE marker (this
     * function may be called from any thread) and the real drop
     * (seek_invalidate_now, worker-context only). */
    volatile LONG seek_pending;
    /* per-event raster-deferral age (the aged priority) */
    uint16_t *defer_age;
    int      n_defer_age_cap;
    /* F45: per-event anim/visual memo (see assr_evmeta_t) */
    assr_evmeta_t **ev_meta;
    /* F46: newest px-bearing cache entry per event (index;
     * validated on use -- compaction/eviction may move or free the
     * target, in which case the consumers fall back to the scan) */
    int      *ev_state_slot;
};

/* ---- header parsing ----------------------------------------------------- */

/* Split one CSV line into fields (in place, NUL-terminated views).
 * Quoting is practically absent from ASS; commas are hard separators. */
static int csv_split(char *line, char *f[], int maxf)
{
    int n = 0;
    char *p = line;
    f[n++] = p;
    while (*p && n < maxf) {
        if (*p == ',') { *p = 0; f[n++] = p + 1; }
        p++;
    }
    return n;
}

static void style_defaults(assr_style_t *st)
{
    memset(st, 0, sizeof *st);
    strcpy(st->name, "Default");
    strcpy(st->fontname, "Arial");
    st->fontsize = 20;
    /* &H00FFFFFF = opaque white; secondary red; outline/back black */
    st->c1 = (assr_col_t){ 255, 255, 255, 0 };
    st->c2 = (assr_col_t){ 0, 0, 255, 0 };
    st->c3 = (assr_col_t){ 0, 0, 0, 0 };
    st->c4 = (assr_col_t){ 0, 0, 0, 0 };
    st->bold = st->italic = st->underline = st->strikeout = 0;
    st->scalex = st->scaley = 100;
    st->spacing = 0;
    st->angle = 0;
    st->border_style = 1;
    st->outline = 2;
    st->shadow = 2;
    st->alignment = 2;
    st->margin_l = st->margin_r = st->margin_v = 10;
    st->encoding = 1;
}

/* Parse the [V4+ Styles] Format: header + one Style: line.  The field
 * ORDER follows the Format line (files vary); the v4.00+ standard set
 * is honoured, unknown fields skipped. */
static void parse_style_line(assr_script_t *sc, char *line,
                             const int *fmap, int nf)
{
    /* Style: name,fontname,fontsize,primary,secondary,outline,back,
     *        bold,italic,underline,strikeout,scalex,scaley,spacing,
     *        angle,borderstyle,outline,shadow,alignment,ml,mr,mv,enc */
    char *f[32];
    int n = csv_split(line, f, 32);
    if (n < 2) return;
    if (sc->n_style >= sc->cap_style) {
        int cap = sc->cap_style ? sc->cap_style * 2 : 64;
        assr_style_t *ns = (assr_style_t *)realloc(sc->style,
                                    sizeof(assr_style_t) * cap);
        if (!ns) return;
        sc->style = ns; sc->cap_style = cap;
    }
    assr_style_t *st = &sc->style[sc->n_style];
    style_defaults(st);
    for (int i = 0; i < n && i < nf; i++) {
        char *v = f[i];
        while (*v == ' ') v++;
        switch (fmap[i]) {
        case 1:  /* Fontname */
            /* F54: THE '@' VERTICAL-FACE PREFIX IS STRIPPED.
             * SSA/ASS convention: a style Fontname (or \fn override)
             * with a LEADING '@' names the vertical-writing twin of
             * the face ('@MS Mincho', '@A-OTF RyuminStdH').  The
             * reference renderers (libass, VSFilter) strip the '@'
             * and draw HORIZONTALLY -- the prefix only selects the
             * face to alias to, never the layout direction.
             * BranASS passed the raw '@...' family to GDI
             * CreateFontW: on a box where the vertical twin EXISTS,
             * GDI realizes a face whose GetGlyphOutline metrics are
             * the ROTATED glyphs (black boxes swapped, origins off
             * the baseline, per-vertical-cell advances) -- every
             * glyph lands at a nonsense offset that varies with its
             * ink box: the reported "particles go in random places
             * / go crazy" on files whose sign styles are authored
             * '@A-OTF...' (this corpus: K-On's TS/TS-Sign and
             * TSEP-Pre; GDI probe measured '@Liberation Sans' ->
             * realized '@IPAGothic', every glyph metric changed).
             * Stripped at parse: equal face after strip = equal
             * cache key, which is correct -- the rendered visual is
             * identical by design. */
            if (v[0] == '@' && v[1]) v++;
            strncpy(st->fontname, v, sizeof st->fontname - 1);
            st->fontname[sizeof st->fontname - 1] = 0;
            break;
        case 2:  st->fontsize = strtod(v, NULL); break;
        case 3:  { assr_col_t c = st->c1; if (assr_parse_color(v, &c)) st->c1 = c; } break;
        case 4:  { assr_col_t c = st->c2; if (assr_parse_color(v, &c)) st->c2 = c; } break;
        case 5:  { assr_col_t c = st->c3; if (assr_parse_color(v, &c)) st->c3 = c; } break;
        case 6:  { assr_col_t c = st->c4; if (assr_parse_color(v, &c)) st->c4 = c; } break;
        case 7:  st->bold = (int)strtol(v, NULL, 10); break;
        case 8:  st->italic = (int)strtol(v, NULL, 10); break;
        case 9:  st->underline = (int)strtol(v, NULL, 10); break;
        case 10: st->strikeout = (int)strtol(v, NULL, 10); break;
        case 11: st->scalex = strtod(v, NULL); break;
        case 12: st->scaley = strtod(v, NULL); break;
        case 13: st->spacing = strtod(v, NULL); break;
        case 14: st->angle = strtod(v, NULL); break;
        case 15: st->border_style = (int)strtol(v, NULL, 10); break;
        case 16: st->outline = strtod(v, NULL); break;
        case 17: st->shadow = strtod(v, NULL); break;
        case 18: {
            int a = (int)strtol(v, NULL, 10);
            /* v4+ numpad; values out of range keep the default */
            if (a >= 1 && a <= 9) st->alignment = a;
            break;
        }
        case 19: st->margin_l = (int)strtol(v, NULL, 10); break;
        case 20: st->margin_r = (int)strtol(v, NULL, 10); break;
        case 21: st->margin_v = (int)strtol(v, NULL, 10); break;
        case 22: st->encoding = (int)strtol(v, NULL, 10); break;
        case 0:  /* Name */
            strncpy(st->name, v, sizeof st->name - 1);
            st->name[sizeof st->name - 1] = 0;
            break;
        default: break;                       /* unmapped field */
        }
    }
    sc->n_style++;
}

/* FONT FAMILY PRE-RESOLUTION. The win32 GDI
 * provider registers a probe below; parse/add_event call it per
 * UNIQUE family so the missing-family substitution walk -- a ~90ms
 * GDI stall on the FIRST miss under the rig -- runs at LOAD time,
 * not the first render tick. */
static void (*assr_family_probe_fn)(const char *fam);
static void assr_family_probe_once(const char *fam)
{
    if (!fam || !fam[0]) return;
    static char fams[64][64];
    static int nf = 0;
    for (int i = 0; i < nf; i++)
        if (!a_stricmp(fams[i], fam)) return;
    if (nf < 64) {
        strncpy(fams[nf], fam, 63);
        fams[nf][63] = 0;
        nf++;
    }
    if (assr_family_probe_fn) assr_family_probe_fn(fam);
}

/* SIZE-LEVEL PREWARM. Each NEW (family, size) pair
 * otherwise pays a realize (create + metrics + the 4x advance twin)
 * on its event's first render -- 1-4.5ms per event, x20 on the
 * sign.  Collect (family, size) at load and realize them there. */
static void (*assr_size_probe_fn)(const char *fam, int h);
static void assr_size_probe_once(const char *fam, int h)
{
    static struct { char fam[64]; int h; } seen[256];
    static int ns = 0;
    for (int i = 0; i < ns; i++)
        if (seen[i].h == h && !a_stricmp(seen[i].fam, fam)) return;
    if (ns < 256) {
        strncpy(seen[ns].fam, fam, 63);
        seen[ns].fam[63] = 0;
        seen[ns].h = h;
        ns++;
    }
    if (assr_size_probe_fn && fam && fam[0] && h > 0 && h < 1000)
        assr_size_probe_fn(fam, h);
}

ASSR_API assr_script_t *assr_parse_header(const char *text, size_t len)
{
    if (!text || !len) return NULL;
    char *buf = (char *)malloc(len + 1);
    if (!buf) return NULL;
    memcpy(buf, text, len);
    buf[len] = 0;

    assr_script_t *sc = (assr_script_t *)calloc(1, sizeof *sc);
    if (!sc) { free(buf); return NULL; }
    sc->play_res_x = 384; sc->play_res_y = 288;   /* format defaults */
    sc->wrap_style = 0;
    sc->scaled_bs = 0;

    /* line walk */
    char *p = buf;
    int section = 0;    /* 0 none, 1 info, 2 styles, 3 events */
    int fmap[32], nf = 0;
    int saw_styles = 0;
    while (p && *p) {
        char *nl = strchr(p, '\n');
        char *cr = nl ? (nl > p && nl[-1] == '\r' ? nl - 1 : nl) : NULL;
        char *end = cr ? cr : nl;
        if (end) *end = 0;
        char *line = p;
        while (*line == ' ' || *line == '\t') line++;
        if (line[0] == '[') {
            if (line_prefix("[Script Info]", line)) section = 1;
            else if (line_prefix("[V4+ Styles]", line) ||
                     line_prefix("[V4 Styles]", line)) section = 2;
            else if (line_prefix("[Events]", line)) section = 3;
            else section = 0;
        } else if (*line && line[0] != ';' && line[0] != '!') {
            if (section == 1) {
                if (line_prefix("PlayResX:", line)) {
                    sc->play_res_x = (int)strtol(line + 9, NULL, 10);
                    if (sc->play_res_x <= 0) sc->play_res_x = 384;
                } else if (line_prefix("PlayResY:", line)) {
                    sc->play_res_y = (int)strtol(line + 9, NULL, 10);
                    if (sc->play_res_y <= 0) sc->play_res_y = 288;
                } else if (line_prefix("WrapStyle:", line)) {
                    int w = (int)strtol(line + 10, NULL, 10);
                    if (w >= 0 && w <= 3) sc->wrap_style = w;
                } else if (line_prefix("ScaledBorderAndShadow:", line)) {
                    const char *v = line + 22;
                    while (*v == ' ' || *v == ':') v++;
                    sc->scaled_bs = (*v == 'y' || *v == 'Y' ||
                                     *v == '1' || *v == 't' || *v == 'T');
                } else if (line_prefix("YCbCr Matrix:", line)) {
                    const char *v = line + 13;
                    while (*v == ' ' || *v == ':') v++;
                    if (line_prefix("TV.709", v)) sc->ycbcr_matrix = 2;
                    else if (line_prefix("TV.601", v)) sc->ycbcr_matrix = 1;
                    else if (line_prefix("PC.709", v)) sc->ycbcr_matrix = 4;
                    else if (line_prefix("PC.601", v)) sc->ycbcr_matrix = 3;
                }
            } else if (section == 2) {
                if (line_prefix("Format:", line)) {
                    /* map each Format field name to a slot id */
                    char *fl = line + 7;
                    char *ff[32];
                    nf = csv_split(fl, ff, 32);
                    for (int i = 0; i < nf; i++) {
                        char *v = ff[i];
                        while (*v == ' ') v++;
                        char *e = v + strlen(v);
                        while (e > v && (e[-1] == ' ')) *--e = 0;
                        int id = -1;
                        if (!strcmp(v, "Name")) id = 0;
                        else if (!strcmp(v, "Fontname")) id = 1;
                        else if (!strcmp(v, "Fontsize")) id = 2;
                        else if (!strcmp(v, "PrimaryColour")) id = 3;
                        else if (!strcmp(v, "SecondaryColour")) id = 4;
                        else if (!strcmp(v, "OutlineColour") ||
                                 !strcmp(v, "TertiaryColour")) id = 5;
                        else if (!strcmp(v, "BackColour")) id = 6;
                        else if (!strcmp(v, "Bold")) id = 7;
                        else if (!strcmp(v, "Italic")) id = 8;
                        else if (!strcmp(v, "Underline")) id = 9;
                        else if (!strcmp(v, "StrikeOut")) id = 10;
                        else if (!strcmp(v, "ScaleX")) id = 11;
                        else if (!strcmp(v, "ScaleY")) id = 12;
                        else if (!strcmp(v, "Spacing")) id = 13;
                        else if (!strcmp(v, "Angle")) id = 14;
                        else if (!strcmp(v, "BorderStyle")) id = 15;
                        else if (!strcmp(v, "Outline")) id = 16;
                        else if (!strcmp(v, "Shadow")) id = 17;
                        else if (!strcmp(v, "Alignment")) id = 18;
                        else if (!strcmp(v, "MarginL")) id = 19;
                        else if (!strcmp(v, "MarginR")) id = 20;
                        else if (!strcmp(v, "MarginV")) id = 21;
                        else if (!strcmp(v, "Encoding")) id = 22;
                        fmap[i] = id;
                    }
                } else if (line_prefix("Style:", line)) {
                    if (nf > 0)
                        parse_style_line(sc, line + 6, fmap, nf);
                    saw_styles = 1;
                }
            }
            /* section 3 (Events) is ignored here: Matroska delivers
             * events as samples; assr_add_event is the only path. */
        }
        p = nl ? nl + 1 : NULL;
    }
    free(buf);
    if (!saw_styles || sc->n_style == 0) {
        /* No usable style section: keep the script alive with one
         * Default style so events still render. */
        if (sc->n_style == 0) {
            sc->style = (assr_style_t *)malloc(sizeof(assr_style_t));
            if (sc->style) {
                style_defaults(&sc->style[0]);
                sc->n_style = sc->cap_style = 1;
            }
        }
    }
    /* pre-resolve every STYLE family at load */
    for (int i = 0; i < sc->n_style; i++)
        assr_family_probe_once(sc->style[i].fontname);
    return sc;
}

static void assr_cache_purge(assr_script_t *sc);   /* section 7 */
static void seek_invalidate_now(assr_script_t *sc);  
static void sc_hidx_reset(assr_script_t *sc);      /* F5 */
static int event_anim_key(assr_script_t *sc, int evi, int t_ms); /* F2 */

ASSR_API void assr_free_script(assr_script_t *sc)
{
    if (!sc) return;
    for (int i = 0; i < sc->n_ev; i++) free(sc->ev[i].text);
    free(sc->ev);
    free(sc->style);
    free(sc->pw_cost);      /* prewarm cost table */
    /* F45: the per-event memos (win tables owned here) */
    if (sc->ev_meta) {
        for (int i = 0; i < sc->n_ev; i++)
            if (sc->ev_meta[i]) free(sc->ev_meta[i]->win);
        free(sc->ev_meta);
    }
    free(sc->ev_state_slot);/* F46 */
    assr_cache_purge(sc);   /* image cache entries own their bitmaps */
    free(sc);
}

/* style lookup by name (exact, then case-insensitive, then Default) */
static int style_index(const assr_script_t *sc, const char *name)
{
    if (!sc || sc->n_style == 0) return -1;
    for (int pass = 0; pass < 2; pass++)
        for (int i = 0; i < sc->n_style; i++) {
            if (pass == 0) {
                if (!strcmp(sc->style[i].name, name)) return i;
            } else if (!a_stricmp(sc->style[i].name, name)) return i;
        }
    /* fall back: "Default" (case-insensitive) */
    for (int i = 0; i < sc->n_style; i++)
        if (!a_stricmp(sc->style[i].name, "Default")) return i;
    return 0;
}


/* ==========================================================================
 * 3. the override-tag engine
 * ========================================================================== */

/* animatable-state field ids (bit mask: which fields a \t carries) */
enum {
    AM_C1 = 1u << 0,  AM_C2 = 1u << 1,  AM_C3 = 1u << 2,  AM_C4 = 1u << 3,
    AM_FS = 1u << 4,  AM_FSCX = 1u << 5, AM_FSCY = 1u << 6, AM_FSP = 1u << 7,
    AM_FRX = 1u << 8, AM_FRY = 1u << 9, AM_FRZ = 1u << 10,
    AM_BORD = 1u << 11, AM_SHAD = 1u << 12, AM_BLUR = 1u << 13,
    AM_FN = 1u << 14, AM_BOLD = 1u << 15, AM_ITAL = 1u << 16,
    AM_XSHAD = 1u << 17, AM_YSHAD = 1u << 18,
    /* \xbord/\ybord (the missing ED glow -- the ED pop-in
     * animates \t(...\ybord15\xbord17...), and the whole white glow
     * lived in these two unsupported tags). */
    AM_XBORD = 1u << 19, AM_YBORD = 1u << 20,
    /* \fax/\fay (the shear). 342+38 uses in TQQ alone
     * -- every SignG sign carries \fax0.05 and the file's big signs
     * use up to +-0.21; the engine ignored both tags entirely. */
    AM_FAX = 1u << 21, AM_FAY = 1u << 22,
    /* THE COLOR/ALPHA SPLIT. AM_C1..4 covered the WHOLE color
     * struct -- rgb AND alpha -- so a color-only \t(\c&H...&) also
     * lerped the ALPHA channel toward the \t target state's alpha,
     * which is whatever the event text had set at the tag's parse
     * target captured a=255 invisible).  The fill then faded
     * 255->0 paint-alpha over the color window's whole flight while
     * the letters were settled -- the field report "the letter fill
     * (the white inside each letter) sometimes flickers".  ASS
     * semantics: \c/\1c..\4c carry rgb only (the &HAABBGGRR& alpha
     * byte is ignored by the reference); \alpha/\1a..\4a carry the
     * alpha.  The mask now says which: AM_Cn = rgb, AM_CnA = alpha. */
    AM_C1A = 1u << 23, AM_C2A = 1u << 24, AM_C3A = 1u << 25,
    AM_C4A = 1u << 26
};

typedef struct {
    assr_col_t c1, c2, c3, c4;      /* a: 0 = opaque, 255 = invisible */
    double fs;
    char fn[64];
    int bold, italic, underline, strikeout;
    double fscx, fscy;              /* percent */
    double fsp;                     /* letter spacing, script px */
    double frx, fry, frz;           /* degrees */
    double fax, fay;                /* the shear factors
                                     * (x' = x + fax*y, y' = fay*x + y,
                                     * applied between the scale and
                                     * the \frz rotation, around \org
                                     * -- the VSFilter/libass order) */
    double bord, shad, blur;
    double xshad, yshad;            /* \xshad/\yshad (separate shadow) */
    double xbord, ybord;            /* \xbord/\ybord; equal
                                     * to bord until set apart */
} assr_gstate_t;

typedef struct {
    int t1, t2;
    double accel;
    assr_gstate_t target;
    uint32_t mask;
} assr_anim_t;

/* F38: 12 -> 160. The old cap silently truncated every
 * unit's \t window list at 12: the ED heart particles carry 40-133
 * \t windows each (11 \xshad drift ramps + 15 \4a pulses + 20-60
 * \yshad wave windows in ONE override block), so everything past
 * window 12 was dropped at parse -- the hearts froze at their STATIC
 * \yshad74 (ink parked 74px BELOW the text band instead of waving
 * inside it, measured rows 114-125 vs the reference's 54-113) and
 * the drift/alpha pulses died after 1.3s.  File max measured: 133
 * windows; 160 leaves headroom.  The per-unit storage moved to a
 * heap block SHARED by every unit of one override block (see the
 * unit struct), so the raised cap costs nothing for the storm's
 * 1-2-window confetti. */
#define ASSR_MAX_ANIM 160

/* F38: parse scratch for the pending \t list (render worker
 * only -- the same single-thread contract as g_epoch_win; both call
 * sites, render_event and event_state_key, run on the worker). */
static assr_anim_t g_anim_pending[ASSR_MAX_ANIM];

typedef struct {
    int      kind;               /* UK_CHAR / UK_BREAK / UK_SOFT / UK_DRAW */
    wchar_t  ch;
    assr_gstate_t st;            /* static state at this position */
    /* F38: pointer to the SHARED heap block for the override
     * block that created this unit (NULL when the block carried no
     * \t).  assr_free_units frees each distinct block once. */
    assr_anim_t *anim;
    int      n_anim;
    int      kar_mode;           /* 0 none, 1 \k hard fill switch,
                                    2 \ko outline+fill switch,
 3 \kf sweep ( F22) */
    int      kar_ms;             /* highlight time (event-relative) */
    int      kar_dur;            /* F21: this slot's \k duration (ms) */
    double   kar_pen0;           /* F22: slot start, pen space */
    double   kar_slotw;          /* F22: slot FULL pen width */
    char    *draw_text;          /* UK_DRAW: the raw command slice */
    int      draw_scale;         /* the \p value in effect */
    int      draw_pbo;
} assr_unit_t;

#define UK_CHAR 1
#define UK_BREAK 2     /* \N hard break */
#define UK_SOFT 3      /* \n soft break (wrap-dependent) */
#define UK_DRAW 4

/* event-level geometry collected during the tag walk */
typedef struct {
    int has_pos, has_move, has_org;
    double posx, posy, mx1, my1, mx2, my2;
    int mt1, mt2;
    double orgx, orgy;
    int fade_mode;               /* 0 none, 1 fad, 2 fade */
    double f_in, f_out;          /* fad ms */
    double fa1, fa2, fa3;        /* fade alphas (0=opaque..255) */
    int ft1, ft2, ft3, ft4;
    int clip_mode;               /* 0 none, 1 rect, 2 vector */
    int clip_inv;
    double cx1, cy1, cx2, cy2;
    char clip_draw[2048];
    int clip_scale;
    /* F14: ANIMATED RECT CLIP. \t(...\clip(a,b,c,d)...) is
     * legal and libass interpolates the corners (the TQQ TitleEp
     * wipe: clip(336,31,338,111) -> \t(0,570,1,\clip(336,31,823,111))
 * opens a shutter). The anim collector skipped the geo
     * branch entirely, so the clip stayed FROZEN at its static value
     * -- measured: the title painted 142px of sliver vs the
     * reference's 19,591px at 173.5s.  The first RECT clip's corners
     * lerp from the static base to this target over the window. */
    int clip_anim;               /* >0 = the rect clip animates (n windows) */
    /* THE CHAINED CLIP-ANIM TABLE. The F14 slot
     * held ONE \t(...\clip) window; an event with several (the OP
     * lines: \t(0,370,\clip(...open)) then \t(2880,3250,\clip(...close)))
     * kept only the LAST valid one -- the OPEN sweep was overwritten
     * before it ever ran.  Worse, the close target of that pair is a
     * DEGENERATE rect (x1 == x2: the window collapses to nothing --
     * the wipe-out), which the v[2] > v[0] validity guard REJECTED,
     * so the close never registered and the clip froze at the open
     * target for the rest of the event ("the last letter/ink appears
     * longer", the TQQ OP romaji/translation bars).  Now: up to 4
     * windows, chained -- each lerps the corners FROM WHERE THE
     * PREVIOUS WINDOW LEFT THEM (libass semantics: the animation
     * interpolates the tag's own value from the state at the window
     * start, which after an earlier clip window is that window's
     * settled target), degenerate/inverted targets INCLUDED (a
     * collapsed rect clips everything: the close-out). */
    int clip_nwin;
    int clip_wt1[ASSR_MAX_CLIPWIN], clip_wt2[ASSR_MAX_CLIPWIN];
    double clip_waccel[ASSR_MAX_CLIPWIN];
    double clip_wx1[ASSR_MAX_CLIPWIN], clip_wy1[ASSR_MAX_CLIPWIN];
    double clip_wx2[ASSR_MAX_CLIPWIN], clip_wy2[ASSR_MAX_CLIPWIN];
    /* MULTI-CLIP. The reference renderer INTERSECTS every
     * \clip/\iclip an event carries (probe-measured: rect-then-vector
     * on one event keeps the intersection, not the last tag). The
     * old engine kept ONE clip (each tag overwrote clip_mode), so
     * the 73.4s left-bar stack -- clip(82,911,442,914) plus a
     * vector clip per slice -- painted up to 13px outside the
     * reference's union bbox (the whole ornament read misplaced).
     * Up to 4 clips stack; clip_mode/fields above hold the FIRST,
     * extra[] the rest. */
#define ASSR_MAX_CLIPS 4
    int n_extra_clips;
    struct {
        int mode, inv, scale;
        double x1, y1, x2, y2;
        char draw[2048];
    } extra_clips[ASSR_MAX_CLIPS - 1];
    int align;                   /* resolved alignment (0 = style's) */
    int any_anim;                /* the event needs per-bucket re-render */
    int ev_dur;
} assr_evgeo_t;

/* ---- scan helpers ------------------------------------------------------ */

static const char *scan_balanced(const char *s)
{
    /* s points at '('; returns just past the matching ')' (or EOT) */
    int depth = 0;
    while (*s) {
        if (*s == '(') depth++;
        else if (*s == ')') { depth--; if (!depth) return s + 1; }
        s++;
    }
    return s;
}

static int scan_doubles(const char *s, double *v, int maxv)
{
    int n = 0;
    while (n < maxv) {
        while (*s == ' ' || *s == '\t') s++;
        char *end = NULL;
        double d = strtod(s, &end);
        if (end == s) break;
        /* NaN/Inf/huge reject. strtod happily parses
         * "nan", "inf" and "1e400"; every consumer casts these to int
         * sooner or later (anchors, bbox, radii) and (int)NaN is UB
         * (INT_MIN on this ABI -- the YAIAPO crash class the warp
         * path already guards one instance of).  Values beyond
         * +-1e30 are not script coordinates; stop the scan there and
         * let the callers' arity guards drop the tag. */
        if (!(d > -1e30 && d < 1e30)) break;
        v[n++] = d;
        s = end;
        while (*s == ' ' || *s == '\t') s++;
        if (*s != ',') break;
        s++;
    }
    return n;
}

static void state_from_style(assr_gstate_t *g, const assr_style_t *st)
{
    memset(g, 0, sizeof *g);
    g->c1 = st->c1; g->c2 = st->c2; g->c3 = st->c3; g->c4 = st->c4;
    g->fs = st->fontsize;
    strncpy(g->fn, st->fontname, sizeof g->fn - 1);
    g->bold = st->bold; g->italic = st->italic;
    g->underline = st->underline; g->strikeout = st->strikeout;
    g->fscx = st->scalex > 0 ? st->scalex : 100;
    g->fscy = st->scaley > 0 ? st->scaley : 100;
    g->fsp = st->spacing;
    g->frz = st->angle;
    g->bord = st->outline;
    g->xbord = g->ybord = st->outline;   /* symmetric until
                                          * \xbord/\ybord splits them */
    g->shad = st->shadow;
    g->xshad = g->yshad = st->shadow;
    g->blur = 0;
}

static void state_lerp(assr_gstate_t *g, const assr_gstate_t *base,
                       const assr_gstate_t *tgt, uint32_t mask, double f)
{
    if (mask & AM_C1) {
        g->c1.r = (uint8_t)(a_lerp(base->c1.r, tgt->c1.r, f) + .5);
        g->c1.g = (uint8_t)(a_lerp(base->c1.g, tgt->c1.g, f) + .5);
        g->c1.b = (uint8_t)(a_lerp(base->c1.b, tgt->c1.b, f) + .5);
        /* THE ALPHA CHANNEL (the missing OP/ED text). The
         * lerp covered rgb only -- every \t(...\alpha...) animation
         * kept the PRE-ANIMATION alpha for the whole event: a glyph
         * starting \alpha&HFF& (invisible) and fading in stayed
         * glyph that way ({\alpha&HFF&\t(0,400,\alpha&H00&)}) -- the
         * entire opening/ending text was missing (isolated probe:
         * our ink 0px vs the reference's 4281px on a settled fade-in
         * cue; the whole-file OP instant rendered 12.8k ink vs the
         * reference's 115k).
 * the alpha lerp now rides its OWN mask bit (AM_C1A,
         * set by \alpha/\1a) -- a color-only \t(\c) must NOT drag
         * the alpha toward the target state's parse-position alpha
         * (the fill decay: 255x(1-u) over the color window). */
        if (mask & AM_C1A)
            g->c1.a = (uint8_t)(a_lerp(base->c1.a, tgt->c1.a, f) + .5);
    }
    if (mask & AM_C2) {
        g->c2.r = (uint8_t)(a_lerp(base->c2.r, tgt->c2.r, f) + .5);
        g->c2.g = (uint8_t)(a_lerp(base->c2.g, tgt->c2.g, f) + .5);
        g->c2.b = (uint8_t)(a_lerp(base->c2.b, tgt->c2.b, f) + .5);
        if (mask & AM_C2A)
            g->c2.a = (uint8_t)(a_lerp(base->c2.a, tgt->c2.a, f) + .5);
    }
    if (mask & AM_C3) {
        g->c3.r = (uint8_t)(a_lerp(base->c3.r, tgt->c3.r, f) + .5);
        g->c3.g = (uint8_t)(a_lerp(base->c3.g, tgt->c3.g, f) + .5);
        g->c3.b = (uint8_t)(a_lerp(base->c3.b, tgt->c3.b, f) + .5);
        if (mask & AM_C3A)
            g->c3.a = (uint8_t)(a_lerp(base->c3.a, tgt->c3.a, f) + .5);
    }
    if (mask & AM_C4) {
        g->c4.r = (uint8_t)(a_lerp(base->c4.r, tgt->c4.r, f) + .5);
        g->c4.g = (uint8_t)(a_lerp(base->c4.g, tgt->c4.g, f) + .5);
        g->c4.b = (uint8_t)(a_lerp(base->c4.b, tgt->c4.b, f) + .5);
        if (mask & AM_C4A)
            g->c4.a = (uint8_t)(a_lerp(base->c4.a, tgt->c4.a, f) + .5);
    }
    if (mask & AM_FS)    g->fs   = a_lerp(base->fs,   tgt->fs,   f);
    if (mask & AM_FSCX)  g->fscx = a_lerp(base->fscx, tgt->fscx, f);
    if (mask & AM_FSCY)  g->fscy = a_lerp(base->fscy, tgt->fscy, f);
    if (mask & AM_FSP)   g->fsp  = a_lerp(base->fsp,  tgt->fsp,  f);
    if (mask & AM_FRX)   g->frx  = a_lerp(base->frx,  tgt->frx,  f);
    if (mask & AM_FRY)   g->fry  = a_lerp(base->fry,  tgt->fry,  f);
    if (mask & AM_FRZ)   g->frz  = a_lerp(base->frz,  tgt->frz,  f);
    if (mask & AM_FAX)   g->fax  = a_lerp(base->fax,  tgt->fax,  f);
    if (mask & AM_FAY)   g->fay  = a_lerp(base->fay,  tgt->fay,  f);
    if (mask & AM_BORD)  g->bord = a_lerp(base->bord, tgt->bord, f);
    if (mask & AM_SHAD)  g->shad = a_lerp(base->shad, tgt->shad, f);
    /* \xbord/\ybord animate independently (the ED pop-in's
     * \t(0,200,0.5,\fscx100\fscy100\ybord15\xbord17...) fly-in). */
    if (mask & AM_XBORD) g->xbord = a_lerp(base->xbord, tgt->xbord, f);
    if (mask & AM_YBORD) g->ybord = a_lerp(base->ybord, tgt->ybord, f);
    if (mask & AM_XSHAD) g->xshad= a_lerp(base->xshad,tgt->xshad,f);
    if (mask & AM_YSHAD) g->yshad= a_lerp(base->yshad,tgt->yshad,f);
    if (mask & AM_BLUR)  g->blur = a_lerp(base->blur, tgt->blur, f);
    if (mask & AM_FN)    memcpy(g->fn, tgt->fn, sizeof g->fn);
    if (mask & AM_BOLD)  g->bold = tgt->bold;
    if (mask & AM_ITAL)  g->italic = tgt->italic;
}

static void anim_eval(assr_unit_t *u, int t_ms)
{
    /* TWO ORACLE-MEASURED COMPOSITION RULES.
     *
     * (1) REVERSED NONZERO WINDOWS ARE ALWAYS-ON.  libass renders
     *     a reversed window (t2 < t1, t2 nonzero) at the TARGET
     *     state from t=0 (probe corpus: the glyph sits at 300% for
     *     the event's whole life, BEFORE t1 too).  The old form
     *     f = (t >= t2) held the base state until t2 -- wrong on
     *     both sides of t2.  (t2==0 windows never reach this branch
     *     any more: the parser normalizes them to ev_end.)
     *
     * (2) THE FROM-STATE IS THE CHAIN AT t1, NOT AT t.  libass
     *     snapshots each anim's start value when its window OPENS:
     *     for stacked anims on one field (the ED pop: one anim
     *     grows fscx to 350, the (50,0) one returns it to 100),
     *     the second anim's from-value is the FIRST anim's value
     *     at t=50, and it lerps from THAT to its target over its
     *     own window -- measured on the oracle: pop peak at rel50
     *     (~239%), shrink to ~103% by rel89 on a 90ms line.  The
     *     old code lerped from the first anim's value AT THE
     *     CURRENT t (294% at rel70 -> wrong both endpoints of the
     *     return leg).  Implementation: from_i = eval(prior anims)
     *     at t1_i -- prior anims are themselves f-windowed, so
     *     evaluate the prefix chain per anim (n_anim is tiny,
     *     <= ASSR_MAX_ANIM; the loop is O(n^2) worst case on a
     *     handful of states, never on glyphs). */
    for (int i = 0; i < u->n_anim; i++) {
        assr_anim_t *a = &u->anim[i];
        double f;
        if (a->t2 <= a->t1) f = 1.0;   /* reversed/degenerate: always-on */
        else f = a_clamp((double)(t_ms - a->t1) / (double)(a->t2 - a->t1),
                         0.0, 1.0);
        if (f > 0.0 && a->accel > 0.0 && a->accel != 1.0)
            f = pow(f, a->accel);
        if (f <= 0.0) continue;      /* window not open: state stands */
        /* from_i: the prefix chain (anims 0..i-1) evaluated at t1_i */
        assr_gstate_t base = u->st;
        for (int j = 0; j < i; j++) {
            assr_anim_t *b = &u->anim[j];
            double fj;
            if (b->t2 <= b->t1) fj = 1.0;
            else fj = a_clamp(
                (double)(a->t1 - b->t1) / (double)(b->t2 - b->t1),
                0.0, 1.0);
            if (fj > 0.0 && b->accel > 0.0 && b->accel != 1.0)
                fj = pow(fj, b->accel);
            if (fj <= 0.0) continue;
            assr_gstate_t bbase = base;
            state_lerp(&base, &bbase, &b->target, b->mask, fj);
        }
        state_lerp(&u->st, &base, &a->target, a->mask, f);
    }
}

/* ---- one tag ------------------------------------------------------------
 * Shared by the main walker and the \t inner parser (ctx->mask != NULL
 * marks anim-collection mode: the state is not applied, only the
 * animatable fields touched are recorded with their target values).*/
typedef struct {
    assr_script_t   *sc;
    const assr_style_t *st;      /* the event's style (\r default) */
    assr_gstate_t   *g;          /* live/target state (mutated) */
    assr_evgeo_t    *geo;        /* event geometry (mutated) */
    uint32_t        *mask;       /* non-NULL: anim collection mode */
    int             *kar_cum;    /* karaoke clock (ms, mutated) */
    int             *kar_slot_ms;/* the slot time of the NEXT glyphs */
    int             *kar_slot_mode;
    int             *kar_slot_dur;  /* F21: duration of that slot */
    /* F14: the enclosing \t window (set by the \t parser
     * before the inner walk; -1/-0 = not inside \t).  The animated
     * rect \clip records its window + target on the event geo. */
    int             tw1, tw2;
    double          taccel;
} tag_ctx_t;

static void tag_apply(tag_ctx_t *c, const char *name, const char *val)
{
    int vn = val ? (int)strlen(val) : 0;
    assr_gstate_t *g = c->g;
    uint32_t m = 0;

    if (!strcmp(name, "fs") && vn) {
        double d = strtod(val, NULL); if (d < 1) d = 1;
        g->fs = d; m = AM_FS;
    } else if (!strcmp(name, "fn") && vn) {
        /* F54: strip the '@' vertical-face prefix here too
         * (the style Fontname case documents the rule and the
         * defect) -- a \fn("@...") override is the same convention. */
        if (val[0] == '@' && val[1]) val++;
        strncpy(g->fn, val, sizeof g->fn - 1);
        g->fn[sizeof g->fn - 1] = 0; m = AM_FN;
    } else if (!strcmp(name, "b") && vn) {
        g->bold = (int)strtol(val, NULL, 10) ? 1 : 0; m = AM_BOLD;
    } else if (!strcmp(name, "b")) { g->bold = 1; m = AM_BOLD;
    } else if (!strcmp(name, "i") && vn) {
        g->italic = (int)strtol(val, NULL, 10) ? 1 : 0; m = AM_ITAL;
    } else if (!strcmp(name, "i")) { g->italic = 1; m = AM_ITAL;
    } else if (!strcmp(name, "u") && vn) {
        g->underline = (int)strtol(val, NULL, 10) ? 1 : 0;
    } else if (!strcmp(name, "s") && vn) {
        g->strikeout = (int)strtol(val, NULL, 10) ? 1 : 0;
    } else if (!strcmp(name, "fscx") && vn) {
        g->fscx = strtod(val, NULL); m = AM_FSCX;
    } else if (!strcmp(name, "fscy") && vn) {
        g->fscy = strtod(val, NULL); m = AM_FSCY;
    } else if (!strcmp(name, "fsp") && vn) {
        /* NaN/Inf reject + clamp -- the pen walk adds fsp per
         * glyph; a hostile value walks the line off-frame and the
         * bbox lim silently drops it (a NaN walked into layout). */
        double fv = strtod(val, NULL);
        if (fv > 10000.0) fv = 10000.0;
        if (fv < -10000.0) fv = -10000.0;
        if (fv != fv) fv = 0;    /* NaN */
        g->fsp = fv; m = AM_FSP;
    } else if (!strcmp(name, "frz") && vn) {
        g->frz = strtod(val, NULL); m = AM_FRZ;
    } else if (!strcmp(name, "fr") && vn) {
        g->frz = strtod(val, NULL); m = AM_FRZ;
    } else if (!strcmp(name, "frx") && vn) {
        g->frx = strtod(val, NULL); m = AM_FRX;
    } else if (!strcmp(name, "fry") && vn) {
        g->fry = strtod(val, NULL); m = AM_FRY;
    } else if (!strcmp(name, "fax") && vn) {
        g->fax = strtod(val, NULL); m = AM_FAX;   
    } else if (!strcmp(name, "fay") && vn) {
        g->fay = strtod(val, NULL); m = AM_FAY;   
    } else if (!strcmp(name, "bord") && vn) {
        double d = strtod(val, NULL); if (d < 0) d = 0;
        g->bord = d;
        g->xbord = g->ybord = d;    /* \bord resets both axes */
        m = AM_BORD | AM_XBORD | AM_YBORD;
    } else if (!strcmp(name, "xbord") && vn) {
        /* (the missing ED glow): per-axis outline widths. */
        double d = strtod(val, NULL); if (d < 0) d = 0;
        g->xbord = d; m = AM_XBORD;
    } else if (!strcmp(name, "ybord") && vn) {
        double d = strtod(val, NULL); if (d < 0) d = 0;
        g->ybord = d; m = AM_YBORD;
    } else if (!strcmp(name, "shad") && vn) {
        g->shad = strtod(val, NULL);
        g->xshad = g->yshad = g->shad; m = AM_SHAD;
    } else if (!strcmp(name, "xshad") && vn) {
        g->xshad = strtod(val, NULL); m = AM_XSHAD;
    } else if (!strcmp(name, "yshad") && vn) {
        g->yshad = strtod(val, NULL); m = AM_YSHAD;
    } else if (!strcmp(name, "blur") && vn) {
        double d = strtod(val, NULL); if (d < 0) d = 0;
        g->blur = d; m = AM_BLUR;
    } else if (!strcmp(name, "be") && vn) {
        /* \be is VSFilter's EDGE blur: N 3x3 box passes on
         * a layer pre-GROWN by N (the border widens, the interior
         * peak survives -- probe: ref be1/be2/be4 on a bord3 outline
         * keeps peaks 255/253/246 while the old gaussian-erode read
         * 225/185/152, the OP/ED song text rendering ~0.6x the
         * reference's weight).  Encoded NEGATIVE in g->blur to keep
         * one animatable field; \blur stays positive. */
        int k = (int)strtol(val, NULL, 10);
        g->blur = k > 0 ? -(double)k : 0; m = AM_BLUR;
    } else if (!strcmp(name, "c") || !strcmp(name, "1c")) {
        assr_col_t col = g->c1;
        if (assr_parse_color(val, &col)) { col.a = g->c1.a; g->c1 = col; }
        m = AM_C1;
    } else if (!strcmp(name, "2c")) {
        assr_col_t col = g->c2;
        if (assr_parse_color(val, &col)) { col.a = g->c2.a; g->c2 = col; }
        m = AM_C2;
    } else if (!strcmp(name, "3c")) {
        assr_col_t col = g->c3;
        if (assr_parse_color(val, &col)) { col.a = g->c3.a; g->c3 = col; }
        m = AM_C3;
    } else if (!strcmp(name, "4c")) {
        assr_col_t col = g->c4;
        if (assr_parse_color(val, &col)) { col.a = g->c4.a; g->c4 = col; }
        m = AM_C4;
    } else if (!strcmp(name, "alpha")) {
        int a = assr_parse_alpha(val);
        if (a >= 0) {
            g->c1.a = g->c2.a = g->c3.a = g->c4.a = (uint8_t)a;
            m = AM_C1A | AM_C2A | AM_C3A | AM_C4A
              | AM_C1 | AM_C2 | AM_C3 | AM_C4;   /* keep the
                * whole-color mask bits so a mask test for "this \t
                 * touched c1" still passes; the lerp side splits rgb
                 * (AM_Cn) from alpha (AM_CnA) itself */
        }
    } else if (!strcmp(name, "1a") || !strcmp(name, "2a") ||
               !strcmp(name, "3a") || !strcmp(name, "4a")) {
        int a = assr_parse_alpha(val);
        if (a >= 0) {
            if (name[0] == '1') { g->c1.a = (uint8_t)a; m = AM_C1 | AM_C1A; }
            if (name[0] == '2') { g->c2.a = (uint8_t)a; m = AM_C2 | AM_C2A; }
            if (name[0] == '3') { g->c3.a = (uint8_t)a; m = AM_C3 | AM_C3A; }
            if (name[0] == '4') { g->c4.a = (uint8_t)a; m = AM_C4 | AM_C4A; }
        }
    } else if (c->mask && (!strcmp(name, "clip")
                           || !strcmp(name, "iclip"))) {
        /* F14: ANIMATED RECT CLIP, anim-collection mode.
         * The geo branch below is skipped when collecting \t targets
         * (event-geometry tags "never animate"), but \clip inside
         * \t DOES animate (libass lerps the rect corners -- the TQQ
         * TitleEp wipe).  Record the window + target rect on the
         * event geo; render_event lerps the static clip's corners to
         * it.  Vector clips in \t stay unsupported (the mask would
         * need per-corner path morphing) -- they keep the static
         * clip, matching the pre-F14 behavior.
 * MULTI-WINDOW + DEGENERATE TARGETS.
         * Every \t(...\clip) window appends to the chained table
         * (the old single slot kept only the LAST one -- an
         * open-then-close pair lost its open sweep), and a target
         * with v[2] <= v[0] or v[3] <= v[1] is now ACCEPTED: libass
         * animates into collapsed/inverted rects and the collapsed
         * rect clips everything (the OP bars' wipe-out closes
         * x1 onto x2).  Only NaN-class garbage is rejected. */
        if (c->geo && c->tw2 > c->tw1) {
            double v[4];
            if (scan_doubles(val, v, 4) == 4
                && v[0] > -1e30 && v[0] < 1e30
                && v[1] > -1e30 && v[1] < 1e30
                && v[2] > -1e30 && v[2] < 1e30
                && v[3] > -1e30 && v[3] < 1e30
                && c->geo->clip_nwin < ASSR_MAX_CLIPWIN) {
                int w = c->geo->clip_nwin++;
                c->geo->clip_anim = c->geo->clip_nwin;
                c->geo->clip_wt1[w] = c->tw1;
                c->geo->clip_wt2[w] = c->tw2;
                c->geo->clip_waccel[w] = c->taccel;
                c->geo->clip_wx1[w] = v[0]; c->geo->clip_wy1[w] = v[1];
                c->geo->clip_wx2[w] = v[2]; c->geo->clip_wy2[w] = v[3];
            }
        }
    } else if (!c->mask) {
        /* event-geometry tags never animate -- main walker only */
        assr_evgeo_t *geo = c->geo;
        if (!geo) return;
        if (!strcmp(name, "an") && vn) {
            int a = (int)strtol(val, NULL, 10);
            if (a >= 1 && a <= 9) geo->align = a;
        } else if (!strcmp(name, "a") && vn) {
            /* legacy SSA: 1-3 bottom, 5-7 top, 9-11 middle
             * (col = a&3, row class = a>>2) */
            long a = strtol(val, NULL, 10);
            int col = (int)(a & 3), rowc = (int)(a >> 2);
            if (col >= 1 && col <= 3) {
                int np = col;                 /* rowc 0 = bottom */
                if (rowc == 1) np = col + 6;  /* top: 7,8,9 */
                else if (rowc == 2) np = col + 2; /* middle: 4,5,6 */
                geo->align = np;
            }
        } else if (!strcmp(name, "pos") && vn) {
            double v[2];
            if (scan_doubles(val, v, 2) == 2 && !geo->has_pos &&
                !geo->has_move) {
                geo->has_pos = 1;
                geo->posx = v[0]; geo->posy = v[1];
            }
        } else if (!strcmp(name, "move") && vn) {
            double v[6];
            int nv = scan_doubles(val, v, 6);
            if (nv >= 4 && !geo->has_pos && !geo->has_move) {
                geo->has_move = 1;
                geo->mx1 = v[0]; geo->my1 = v[1];
                geo->mx2 = v[2]; geo->my2 = v[3];
                geo->mt1 = 0; geo->mt2 = geo->ev_dur;
                if (nv >= 6) { geo->mt1 = (int)v[4]; geo->mt2 = (int)v[5]; }
            }
        } else if (!strcmp(name, "org") && vn) {
            double v[2];
            if (scan_doubles(val, v, 2) == 2) {
                geo->has_org = 1;
                geo->orgx = v[0]; geo->orgy = v[1];
            }
        } else if (!strcmp(name, "fad") && vn) {
            double v[2];
            if (scan_doubles(val, v, 2) == 2 && !geo->fade_mode) {
                geo->fade_mode = 1;
                geo->f_in = v[0] < 0 ? 0 : v[0];
                geo->f_out = v[1] < 0 ? 0 : v[1];
            }
        } else if (!strcmp(name, "fade") && vn) {
            double v[7];
            if (scan_doubles(val, v, 7) == 7 && !geo->fade_mode) {
                geo->fade_mode = 2;
                geo->fa1 = v[0]; geo->fa2 = v[1]; geo->fa3 = v[2];
                geo->ft1 = (int)v[3]; geo->ft2 = (int)v[4];
                geo->ft3 = (int)v[5]; geo->ft4 = (int)v[6];
            }
        } else if (!strcmp(name, "clip") || !strcmp(name, "iclip")) {
            int c_inv = (name[0] == 'i');
            double v[4];
            int nv = scan_doubles(val, v, 4);
            int c_mode;
            double cx1 = 0, cy1 = 0, cx2 = 0, cy2 = 0;
            char c_draw[2048]; int c_scale = 1;
            c_draw[0] = 0;
            if (nv == 4) {
                c_mode = 1;
                cx1 = v[0]; cy1 = v[1]; cx2 = v[2]; cy2 = v[3];
            } else {
                const char *d = val;
                int scale = 1;
                while (*d == ' ') d++;
                if (*d >= '0' && *d <= '9') {
                    scale = (int)strtol(d, (char **)&d, 10);
                    /* clamp the vector-clip scale (the mask
                     * divides coords by it; huge values collapse
                     * the mask to nothing, hostile ones overflow) */
                    if (scale > 1048576) scale = 1048576;
                    if (*d == ',') d++;
                }
                c_mode = 2;
                c_scale = scale > 0 ? scale : 1;
                strncpy(c_draw, d, sizeof c_draw - 1);
                c_draw[sizeof c_draw - 1] = 0;
            }
            /* stack, don't overwrite -- every clip the
             * event carries applies (intersection), per the
             * reference renderer's probe-measured behavior. The
             * first clip keeps the legacy fields; the rest go to
             * extra_clips[]. */
            if (geo->clip_mode == 0) {
                geo->clip_inv = c_inv;
                geo->clip_mode = c_mode;
                geo->cx1 = cx1; geo->cy1 = cy1;
                geo->cx2 = cx2; geo->cy2 = cy2;
                geo->clip_scale = c_scale;
                memcpy(geo->clip_draw, c_draw, sizeof geo->clip_draw);
            } else if (geo->n_extra_clips < ASSR_MAX_CLIPS - 1) {
                int k = geo->n_extra_clips++;
                geo->extra_clips[k].mode = c_mode;
                geo->extra_clips[k].inv = c_inv;
                geo->extra_clips[k].scale = c_scale;
                geo->extra_clips[k].x1 = cx1; geo->extra_clips[k].y1 = cy1;
                geo->extra_clips[k].x2 = cx2; geo->extra_clips[k].y2 = cy2;
                memcpy(geo->extra_clips[k].draw, c_draw,
                       sizeof geo->extra_clips[k].draw);
            }
        } else if (!strcmp(name, "k") || !strcmp(name, "kf") ||
                   !strcmp(name, "ko") || !strcmp(name, "K")) {
            /* the text AFTER this tag highlights at the clock value
             * BEFORE this slot's duration is added.
 * \K (capital) = the SSA \kf sweep -- the
             * classic SSA form libass honors; we used to drop it as
             * an unknown tag, so every \K file rendered with NO
             * karaoke at all. */
            if (c->kar_cum) {
                *c->kar_slot_ms = *c->kar_cum;
                /* F22: the three karaoke inks, oracle-measured
                 * (ksem probes, /tmp/ksem):
                 *   \k  = mode 1: fill hard-switches c2->c1 at slot
                 *         START; outline stays c3.
                 *   \ko = mode 2: fill AND outline switch at slot
                 *         start (the old code switched only the
                 *         outline -- the fill stayed c1 through the
                 *         unsung slot).
                 *   \kf = mode 3: fill SWEEPS c1-over-c2 linearly
                 *         across the slot's own duration (boundary
                 *         walks the syllable's pixels).
                 *   \K  = mode 3 too (the SSA spelling of \kf). */
                *c->kar_slot_mode = (name[0] == 'K') ? 3
                                  : (name[1] == 0) ? 1
                                  : (name[1] == 'o') ? 2 : 3;
                /* FLOAT durations. libass parses
                 * \k12.5 as 12.5cs = 125ms; the strtol form read 12
                 * and silently dropped the fraction (a 100ms-class
                 * error per fractional slot, compounding down a
                 * line: the karaoke clock ran EARLY against the
                 * reference by the truncated remainder -- a full
                 * second on a ten-syllable .5-fraction line). */
                double kf = strtod(val, NULL);
                /* clamp the slot duration -- \k1e9
                 * overflowed kar_cum (int) and flipped the karaoke
                 * clock negative. */
                if (!(kf > 0.0)) kf = 0.0;
                if (kf > 1000000.0) kf = 1000000.0;
                int cs10 = (int)(kf * 10.0 + 0.5);   /* cs -> ms */
                /* F21: remember the duration for the \kf
                 * sweep (the slot fills c1-over-c2 across its own
                 * duration, not a hard switch at its start). */
                if (c->kar_slot_dur)
                    *c->kar_slot_dur = cs10;
                *c->kar_cum += cs10;
            }
        } else if (!strcmp(name, "r")) {
            if (vn) {
                int si = style_index(c->sc, val);
                if (si >= 0) state_from_style(g, &c->sc->style[si]);
            } else {
                state_from_style(g, c->st);
            }
        }
        /* unknown tags: silently ignored (the format rule) */
        return;
    } else {
        /* anim mode + a non-animatable tag: ignored */
        return;
    }
    if (c->mask && m) *c->mask |= m;
}

/* walk one override block "{...}" (without braces) applying tags.
 * Returns the number of \t animations found (they are appended to
 * anim_out when non-NULL, evaluated against the CURRENT state g). */
static int walk_block(const char *t, const char *e, tag_ctx_t *c,
                      assr_anim_t *anim_out, int *n_anim_out,
                      const char **next_after_t)
{
    int n_found = 0;
    while (t < e) {
        if (*t != '\\') { t++; continue; }
        t++;
        if (t >= e) break;
        /* tag name: [1-4]?letters */
        char name[8]; int nn = 0;
        if (t < e && (*t >= '1' && *t <= '4')) { name[nn++] = *t++; }
        while (t < e && nn < 7) {
            char ch = *t;
            if ((ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z')) {
                name[nn++] = ch; t++;
            } else break;
        }
        name[nn] = 0;
        if (!nn) continue;
        /* value */
        char val[2048]; int vn = 0;
        const char *t_after = t;
        if (t < e && *t == '(') {
            const char *ve = scan_balanced(t);
            if (ve > t + 1) {
                int inner = (int)(ve - t - 2);
                if (inner > (int)sizeof val - 1) inner = (int)sizeof val - 1;
                memcpy(val, t + 1, inner);
                val[inner] = 0; vn = inner;
            }
            t_after = ve;
        } else {
            const char *v = t;
            while (v < e && *v != '\\' && vn < (int)sizeof val - 1)
                val[vn++] = *v++;
            val[vn] = 0;
            /* trim trailing whitespace */
            while (vn > 0 && (val[vn-1] == ' ' || val[vn-1] == '\t'))
                val[--vn] = 0;
            t_after = v;
        }
        if (!strcmp(name, "t") && vn) {
            /* \t(t1,t2,accel,tags) | \t(accel,tags) | \t(tags) */
            const char *q = val;
            double nums[3]; int nn2 = 0;
            while (nn2 < 3) {
                while (*q == ' ' || *q == '\t') q++;
                char *end = NULL;
                double d = strtod(q, &end);
                if (end == q) break;
                if (!(d > -1e30 && d < 1e30)) break; 
                nums[nn2++] = d; q = end;
                while (*q == ' ' || *q == '\t') q++;
                if (*q != ',') break;
                q++;
            }
            if (q > val && *(q - 1) != ',' && nn2 > 0) {
                /* consumed numbers but no trailing comma: the last
                 * number might be accel or part of tags -- accept */
            }
            if (*q == '\\') {
                assr_anim_t a;
                memset(&a, 0, sizeof a);
                a.accel = 1.0;
                a.t1 = 0;
                a.t2 = c->geo ? c->geo->ev_dur : 0;
                if (nn2 == 1) a.accel = nums[0];
                else if (nn2 == 2) { a.t1 = (int)nums[0]; a.t2 = (int)nums[1]; }
                else if (nn2 == 3) {
                    a.t1 = (int)nums[0]; a.t2 = (int)nums[1];
                    a.accel = nums[2];
                }
                /* THE ZERO-T2 WINDOW RULE (black-box
                 * measured against the libass oracle, pop4/pop5/tt/
                 * te probe corpus, Quintuple S01E11 ED):
                 *   \t(50,0,...) -- t2 EXPLICITLY 0 -- does NOT mean
                 *   "instant jump"; libass reads it as the DEFAULT
                 *   t2 = the EVENT END.  The ED's syllable pops all
                 *   carry \t(...)\t(50,0,\fscx100\fscy100\blur0\bord0)
                 *   and the oracle shows the second window running
                 *   [50, ev_end] (ink grows to rel50, shrinks to the
                 *   base glyph by ev_end on a 90ms line).  Our old
                 *   anim_eval treated t2<=t1 as f = (t>=t2) -- with
                 *   t2=0 that is f=1 ALWAYS: the pop's return leg
                 *   never happened (the letter sat at the snap state
                 *   its whole life) and the "letters stay on screen
                 *   longer / don't pop" field report.  Normalizing
                 *   t2==0 -> ev_dur HERE means anim_eval's t2<=t1
                 *   branch now only sees genuine reversed NONZERO
                 *   windows.  ev_dur<=0 (zero-length event) keeps a
                 *   1ms window rather than degenerating. */
                if (nn2 >= 2 && a.t2 == 0 && a.t1 != 0) {
                    int ed = c->geo ? c->geo->ev_dur : 0;
                    a.t2 = ed > 0 ? ed : a.t1 + 1;
                }
                /* \t windows stay EVENT-RELATIVE (the
                 * moveprobe methodology: only a clean single-tag
                 * probe can measure a time base; the earlier
                 * "absolute" reading came from a \pos+\move
                 * malformed line).  anim_eval's t is relative and the
                 * windows arrive unshifted -- unchanged semantics,
                 * comment only. */
                /* inner tags -> target state + field mask */
                assr_gstate_t tg = *c->g;
                uint32_t mask = 0;
                tag_ctx_t sub = *c;
                sub.g = &tg;
                sub.mask = &mask;
                sub.tw1 = (int)a.t1;
                sub.tw2 = (int)a.t2;
                sub.taccel = a.accel;
                /* find the inner block end: everything to '}' of val
                 * (val is already paren-stripped) */
                walk_block(q, q + strlen(q), &sub, NULL, NULL, NULL);
                a.target = tg;
                a.mask = mask;
                if (mask) {
                    n_found++;
                    if (anim_out && n_anim_out && *n_anim_out < ASSR_MAX_ANIM)
                        anim_out[(*n_anim_out)++] = a;
                }
                if (c->geo) c->geo->any_anim = 1;
            }
            t = t_after;
            continue;
        }
        /* \p / \pbo are walker-level (block_draw_scan), not state */
        if (!strcmp(name, "p") || !strcmp(name, "pbo")) {
            t = t_after;
            continue;
        }
        tag_apply(c, name, val);
        t = t_after;
    }
    if (next_after_t) *next_after_t = t;
    return n_found;
}

/* UTF-8 -> one wchar (returns codepoint, advances *pp) */
static unsigned utf8_next(const char **pp)
{
    const unsigned char *s = (const unsigned char *)*pp;
    unsigned c = *s;
    if (c < 0x80) { (*pp)++; return c; }
    if ((c & 0xE0) == 0xC0 && (s[1] & 0xC0) == 0x80) {
        *pp += 2; return ((c & 0x1F) << 6) | (s[1] & 0x3F);
    }
    if ((c & 0xF0) == 0xE0 && (s[1] & 0xC0) == 0x80 && (s[2] & 0xC0) == 0x80) {
        *pp += 3; return ((c & 0x0F) << 12) | ((s[1] & 0x3F) << 6)
                      | (s[2] & 0x3F);
    }
    if ((c & 0xF8) == 0xF0 && (s[1] & 0xC0) == 0x80 && (s[2] & 0xC0) == 0x80
        && (s[3] & 0xC0) == 0x80) {
        *pp += 4; return ((c & 0x07) << 18) | ((s[1] & 0x3F) << 12)
                      | ((s[2] & 0x3F) << 6) | (s[3] & 0x3F);
    }
    /* invalid: emit U+FFFD, skip one byte */
    (*pp)++;
    return 0xFFFD;
}

/* pre-scan a block body for \p / \pbo (drawing mode is walker-level) */
static void block_draw_scan(const char *t, const char *e,
                            int *draw_mode, int *draw_scale, int *draw_pbo)
{
    while (t < e) {
        if (*t != '\\') { t++; continue; }
        t++;
        if (t < e && *t == 'p') {
            t++;
            if (t < e && *t == 'b' && t + 1 < e && t[1] == 'o') {
                t += 2;
                char *end = NULL;
                long v = strtol(t, &end, 10);
                /* clamp the baseline offset (huge values only
                 * shift the placement off-frame; the bbox lim clamps
                 * the rest) */
                if (v > 1000000L) v = 1000000L;
                if (v < -1000000L) v = -1000000L;
                if (end != t) { *draw_pbo = (int)v; t = end; }
                continue;
            }
            char *end = NULL;
            long v = strtol(t, &end, 10);
            if (end != t) {
                /* clamp the drawing scale. drawing_points
                 * shifts 1<<(scale-1); a hostile \p99 is UB (shift
                 * width >= 64) and \p1e9 overflows the int cast. */
                if (v < 0) v = 0;
                if (v > 23) v = 23;
                *draw_mode = (int)v;
                if (*draw_mode > 0) *draw_scale = *draw_mode;
                t = end;
            }
            continue;
        }
        /* skip other tags quickly */
        while (t < e && *t != '\\') t++;
    }
}

/* ---- the event text walker ---------------------------------------------
 * Builds the unit list for one event at event-relative time now_ms
 * (animations + karaoke evaluated).  Sets *geo.  The caller frees
 * u->draw_text strings via assr_free_units.*/
static void parse_event_text(assr_script_t *sc, const assr_event_t *ev,
                             int now_ms, assr_unit_t **out_u, int *out_n,
                             assr_evgeo_t *geo)
{
    const assr_style_t *st = &sc->style[ev->style_idx >= 0 &&
                                        ev->style_idx < sc->n_style
                                        ? ev->style_idx : 0];
    int cap = 128, n = 0;
    assr_unit_t *u = (assr_unit_t *)malloc(sizeof(assr_unit_t) * cap);
    if (!u) { *out_u = NULL; *out_n = 0; return; }

    assr_gstate_t g;
    state_from_style(&g, st);
    memset(geo, 0, sizeof *geo);
    geo->align = st->alignment;
    geo->ev_dur = ev->end_ms - ev->start_ms;
    int draw_mode = 0, draw_scale = 1, draw_pbo = 0;
    int kar_cum = 0, kar_slot_ms = 0, kar_slot_mode = 0, kar_slot_dur = 0;
    /* \t animations found in the last override block: stamped onto
     * every unit created after it (the format's apply-from-here rule).
 * F38: pending is the static scratch; the block's final
     * list is copied ONCE into anim_blk, which every unit it creates
     * shares. */
    assr_anim_t *pending = g_anim_pending;
    assr_anim_t *anim_blk = NULL;
    int anim_blk_used = 0;
    int n_pending = 0;

    tag_ctx_t ctx;
    memset(&ctx, 0, sizeof ctx);
    ctx.sc = sc; ctx.st = st; ctx.g = &g; ctx.geo = geo;
    ctx.kar_cum = &kar_cum;
    ctx.kar_slot_ms = &kar_slot_ms;
    ctx.kar_slot_mode = &kar_slot_mode;
    ctx.kar_slot_dur = &kar_slot_dur;

    const char *p = ev->text ? ev->text : "";
    while (*p) {
        if (*p == '{') {
            const char *e = strchr(p, '}');
            if (!e) break;                    /* unterminated: drop rest */
            block_draw_scan(p + 1, e, &draw_mode, &draw_scale, &draw_pbo);
            /* state tags inside the block still apply to any drawing
             * payload that follows it (colour/blur/\t on signs) */
            n_pending = 0;
            walk_block(p + 1, e, &ctx, pending, &n_pending, NULL);
            /* F38: retire the previous block's heap copy if no
             * unit ever referenced it, then build this block's copy. */
            if (anim_blk && !anim_blk_used) free(anim_blk);
            anim_blk = NULL;
            anim_blk_used = 0;
            if (n_pending > 0) {
                anim_blk = (assr_anim_t *)malloc(
                    (size_t)n_pending * sizeof(assr_anim_t));
                if (anim_blk)
                    memcpy(anim_blk, pending,
                           (size_t)n_pending * sizeof(assr_anim_t));
            }
            p = e + 1;
            continue;
        }
        if (draw_mode > 0) {
            /* drawing payload: raw text up to the next '{' */
            const char *e2 = strchr(p, '{');
            size_t len = e2 ? (size_t)(e2 - p) : strlen(p);
            /* non-empty? */
            int any = 0;
            for (size_t k = 0; k < len; k++)
                if (p[k] != ' ' && p[k] != '\t' && p[k] != '\r' &&
                    p[k] != '\n') { any = 1; break; }
            if (any) {
                if (n >= cap) {
                    cap *= 2;
                    assr_unit_t *nu = (assr_unit_t *)realloc(
                        u, sizeof(assr_unit_t) * cap);
                    if (!nu) break;
                    u = nu;
                }
                memset(&u[n], 0, sizeof u[n]);
                u[n].kind = UK_DRAW;
                u[n].st = g;
                u[n].anim = anim_blk;
                u[n].n_anim = anim_blk ? n_pending : 0;
                if (anim_blk) anim_blk_used = 1;
                u[n].draw_text = (char *)malloc(len + 1);
                if (u[n].draw_text) {
                    memcpy(u[n].draw_text, p, len);
                    u[n].draw_text[len] = 0;
                    u[n].draw_scale = draw_scale;
                    u[n].draw_pbo = draw_pbo;
                    n++;
                }
            }
            p += len;
            continue;
        }
        if (p[0] == '\\' && p[1] == 'N') {
            if (n >= cap) {
                cap *= 2;
                assr_unit_t *nu = (assr_unit_t *)realloc(
                    u, sizeof(assr_unit_t) * cap);
                if (!nu) break;
                u = nu;
            }
            memset(&u[n], 0, sizeof u[n]);
            u[n].kind = UK_BREAK;
            n++;
            p += 2;
            continue;
        }
        if (p[0] == '\\' && p[1] == 'n') {
            if (n >= cap) {
                cap *= 2;
                assr_unit_t *nu = (assr_unit_t *)realloc(
                    u, sizeof(assr_unit_t) * cap);
                if (!nu) break;
                u = nu;
            }
            memset(&u[n], 0, sizeof u[n]);
            u[n].kind = UK_SOFT;
            n++;
            p += 2;
            continue;
        }
        if (p[0] == '\\' && p[1] == 'h') {
            /* hard space: a real space glyph */
            p += 2;
            /* fall through as ' ' */
            if (n >= cap) {
                cap *= 2;
                assr_unit_t *nu = (assr_unit_t *)realloc(
                    u, sizeof(assr_unit_t) * cap);
                if (!nu) break;
                u = nu;
            }
            memset(&u[n], 0, sizeof u[n]);
            u[n].kind = UK_CHAR;
            u[n].ch = L' ';
            u[n].st = g;
            u[n].anim = anim_blk;
            u[n].n_anim = anim_blk ? n_pending : 0;
            if (anim_blk) anim_blk_used = 1;
            u[n].kar_mode = kar_slot_mode;
            u[n].kar_ms = kar_slot_ms;
            u[n].kar_dur = kar_slot_dur;
            n++;
            continue;
        }
        if (p[0] == '{' && p[1] == '{') {
            /* literal brace escape */
            if (n >= cap) {
                cap *= 2;
                assr_unit_t *nu = (assr_unit_t *)realloc(
                    u, sizeof(assr_unit_t) * cap);
                if (!nu) break;
                u = nu;
            }
            memset(&u[n], 0, sizeof u[n]);
            u[n].kind = UK_CHAR;
            u[n].ch = L'{';
            u[n].st = g;
            u[n].anim = anim_blk;
            u[n].n_anim = anim_blk ? n_pending : 0;
            if (anim_blk) anim_blk_used = 1;
            u[n].kar_mode = kar_slot_mode;
            u[n].kar_ms = kar_slot_ms;
            u[n].kar_dur = kar_slot_dur;
            n++;
            p += 2;
            continue;
        }
        /* one UTF-8 character */
        {
            const char *before = p;
            unsigned cp = utf8_next(&p);
            (void)before;
            if (cp == '\r' || cp == '\n') continue;   /* stray newline */
            if (n >= cap) {
                cap *= 2;
                assr_unit_t *nu = (assr_unit_t *)realloc(
                    u, sizeof(assr_unit_t) * cap);
                if (!nu) break;
                u = nu;
            }
            memset(&u[n], 0, sizeof u[n]);
            u[n].kind = UK_CHAR;
            u[n].ch = (wchar_t)cp;
            u[n].st = g;
            u[n].anim = anim_blk;
            u[n].n_anim = anim_blk ? n_pending : 0;
            if (anim_blk) anim_blk_used = 1;
            u[n].kar_mode = kar_slot_mode;
            u[n].kar_ms = kar_slot_ms;
            u[n].kar_dur = kar_slot_dur;
            n++;
        }
    }

    /* per-unit animation evaluation + karaoke snapshot done lazily by
     * the layout stage (anim_eval needs the final static state). */
    /* F15: THE ANIMATED RECT CLIP LERP LIVES HERE. 's
     * F14 ran the corner interpolation in render_event only -- the
     * F8 STATE KEY (event_state_key) rebuilt the geo WITHOUT the
     * interpolated corners, so an event whose ONLY animation was a
     * \t(\clip) got ONE bucket for the whole window: the raster
     * rendered at the first in-window phase and FROZE there for the
     * window's remainder (wiperig: ink constant 1198px through a
     * 570ms wipe that should open to ~8310px -- 2Hz).  With the lerp
     * in parse_event_text, the render path, event_state_key and the
     * serial gate all consume the SAME interpolated geo: the state
     * key hashes the corners below and the bucket advances with the
     * wipe. */
    if (geo->clip_anim && geo->clip_mode == 1) {
        int ct = now_ms;   /* event-relative: callers pass t-rel */
        (void)ev;
        /* THE CHAIN. Every window lerps the
         * corners from where the PREVIOUS windows have left them
         * (windows sorted by parse order = start order; a window
         * before ct clamps to its settled target, a window after ct
         * contributes nothing yet).  A degenerate settled target
         * (x1 >= x2 after a close-out) leaves the rect collapsed:
         * the paint pass's empty-intersection path then emits no
         * ink -- the wipe-out, matching the oracle's empty frame at
         * the event's last 10ms.  Reversed NONZERO windows keep the
 * always-on rule (cf pinned by clamp). */
        for (int w = 0; w < geo->clip_nwin; w++) {
            double cf = geo->clip_wt2[w] > geo->clip_wt1[w]
                ? a_clamp((double)(ct - geo->clip_wt1[w])
                          / (double)(geo->clip_wt2[w] - geo->clip_wt1[w]),
                          0.0, 1.0)
                : 1.0;
            if (cf > 0.0 && geo->clip_waccel[w] > 0.0
                && geo->clip_waccel[w] != 1.0)
                cf = pow(cf, geo->clip_waccel[w]);
            geo->cx1 = a_lerp(geo->cx1, geo->clip_wx1[w], cf);
            geo->cy1 = a_lerp(geo->cy1, geo->clip_wy1[w], cf);
            geo->cx2 = a_lerp(geo->cx2, geo->clip_wx2[w], cf);
            geo->cy2 = a_lerp(geo->cy2, geo->clip_wy2[w], cf);
        }
    }

    (void)now_ms;
    /* F38: the final block's copy is dead if no unit followed
     * it; referenced copies are freed by assr_free_units. */
    if (anim_blk && !anim_blk_used) free(anim_blk);
    *out_u = u;
    *out_n = n;
}

static void assr_free_units(assr_unit_t *u, int n)
{
    if (!u) return;
    /* F38: units created from the same override block share
     * one heap anim block; free each DISTINCT block once. */
    /* THE \N DOUBLE FREE (the 5:10 crash). The old
     * guard `u[i].anim != u[i-1].anim` assumed same-block runs are
     * CONSECUTIVE -- but UK_BREAK/UK_SOFT units (from \N / \n) carry
     * anim==NULL, so an animated multi-line event interleaves
     * [text anim=B][break NULL][text anim=B]... and the loop freed B
     * once per RUN: "WORDS\NAND\NTHOUGHTS" under one {\t...\t...}
     * block (the YAIAPO 5:10 sign) double-freed its 2-window block.
     * Reproduced under ASAN at exactly assr_free_units on the sign
     * cluster at a 4ms grain; wine's CRT tolerates the back-to-back
     * free so the wine lanes survived, the real Windows heap faults
     * data to later parses -- a ghost-ink source too.  Dedup by the
     * LAST NON-NULL pointer instead: blocks appear in block order
     * within one unit array, and a referenced block is never freed
     * before assr_free_units (the retire only frees UNreferenced
     * blocks), so a pointer cannot legitimately reappear once
     * passed. */
    assr_anim_t *last = NULL;
    for (int i = 0; i < n; i++) {
        free(u[i].draw_text);
        if (u[i].anim && u[i].anim != last) {
            free(u[i].anim);
            last = u[i].anim;
        }
    }
    free(u);
}

/* ---- event registration ------------------------------------------------ */

ASSR_API int assr_add_event(assr_script_t *sc, const char *line,
                            int def_start_ms, int def_end_ms)
{
    if (!sc || !line || !*line) return -1;
    /* pre-resolve \fn families + (family,size) pairs at
     * load (see the assr_family_probe_once note). */
    {
        const char *fn = line;
        char fn_fams[8][64]; int n_fnf = 0;
        int fs_vals[16]; int n_fs = 0;
        while ((fn = strstr(fn, "\\fn")) != NULL) {
            fn += 3;
            char fam[64]; int fi = 0;
            while (*fn && *fn != '\\' && *fn != '}' && fi < 63)
                fam[fi++] = *fn++;
            fam[fi] = 0;
            assr_family_probe_once(fam);
            if (n_fnf < 8) {
                strncpy(fn_fams[n_fnf], fam, 63);
                fn_fams[n_fnf][63] = 0;
                n_fnf++;
            }
        }
        const char *fs = line;
        while ((fs = strstr(fs, "\\fs")) != NULL) {
            fs += 3;
            int v = 0, any = 0;
            while (*fs >= '0' && *fs <= '9') {
                v = v * 10 + (*fs - '0'); fs++; any = 1;
            }
            if (any && n_fs < 16) fs_vals[n_fs++] = v;
        }
        char style_name[64] = "";
        if (strncmp(line, "Dialogue:", 9) == 0
            || strncmp(line, "Comment:", 8) == 0) {
            int cfl = 0;
            const char *se = NULL;
            for (const char *q = line; *q; q++) {
                if (*q == ',') {
                    cfl++;
                    if (cfl == 4) { se = q + 1; break; }
                }
            }
            if (se) {
                int si = 0;
                while (*se && *se != ',' && si < 63)
                    style_name[si++] = *se++;
                style_name[si] = 0;
            }
        }
        if (style_name[0] && sc->n_style > 0) {
            for (int si = 0; si < sc->n_style; si++) {
                if (!a_stricmp(sc->style[si].name, style_name)) {
                    assr_size_probe_once(sc->style[si].fontname,
                                         (int)(sc->style[si].fontsize
                                               + 0.5));
                    for (int k = 0; k < n_fs; k++)
                        assr_size_probe_once(sc->style[si].fontname,
                                             fs_vals[k]);
                    break;
                }
            }
        }
        for (int k = 0; k < n_fnf; k++)
            for (int m = 0; m < n_fs; m++)
                assr_size_probe_once(fn_fams[k], fs_vals[m]);
    }
    /* two event shapes exist:
     *  (a) script file: "Dialogue: Layer,Start,End,Style,Name,ML,MR,
     *      MV,Effect,Text" (10 fields; Comment: the same shape);
     *  (b) Matroska S_TEXT/ASS sample: "ReadOrder,Layer,Style,Name,
     *      ML,MR,MV,Effect,Text" (9 fields, no prefix, no times --
     *      the container carries them in def_start/def_end). */
    int is_comment = line_prefix("Comment:", line) ? 1 : 0;
    int prefixed = is_comment || line_prefix("Dialogue:", line);
    const char *body = line;
    if (prefixed) {
        body = strchr(line, ':') + 1;
    }
    /* the Text field is everything after the last header comma */
    char hdr[1024];
    const char *text = NULL;
    int want_commas = prefixed ? 9 : 8;
    {
        int commas = 0;
        const char *q = body;
        while (*q && commas < want_commas) {
            if (*q == ',') commas++;
            q++;
        }
        if (commas < want_commas) return -1;   /* malformed line */
        size_t hl = (size_t)(q - body);
        if (hl >= sizeof hdr) hl = sizeof hdr - 1;
        memcpy(hdr, body, hl);
        hdr[hl] = 0;
        text = q;
    }
    char *f[12];
    int nf = csv_split(hdr, f, 12);
    if (nf < want_commas) return -1;
    int start, end, layer, si, ml, mr, mv;
    if (prefixed) {
        /* 0 Layer, 1 Start, 2 End, 3 Style, 4 Name, 5 ML, 6 MR,
         * 7 MV, 8 Effect */
        start = assr_parse_time(f[1]);
        end   = assr_parse_time(f[2]);
        /* A VALID ZERO-LENGTH EVENT MUST NOT
         * RENDER.  The old blanket +200ms turned every start==end line
         * into a 200ms event.  The TQQ OP ends each lyric line with a
         * 0-duration event (the last "a" at 1:37.76 and at 1:40.97);
         * stretched, it lingered 200ms after the reference had dropped
         * it -- "the last 'a' lingers for a while before disappearing".
         * libass renders a zero-length event for 0ms.  Only a line with
         * NO usable times at all keeps the old fallbacks. */
        int zero_len = (start > 0 && end == start);
        if (end < start || (end == start && !zero_len))
            end = start + 200;   /* degenerate guard */
        /* line times win; container times are the fallback */
        if (start == 0 && def_start_ms > 0) start = def_start_ms;
        if (!zero_len && end - start <= 200 && def_end_ms > def_start_ms) {
            int dend = def_end_ms;
            if (dend > start) end = dend;
        }
        layer = (int)strtol(f[0], NULL, 10);
        si = style_index(sc, f[3]);
        ml = (int)strtol(f[5], NULL, 10);
        mr = (int)strtol(f[6], NULL, 10);
        mv = (int)strtol(f[7], NULL, 10);
    } else {
        /* Matroska: 0 ReadOrder, 1 Layer, 2 Style, 3 Name, 4 ML,
         * 5 MR, 6 MV, 7 Effect -- container times are THE times.
 * the +1200ms blanket fallback was the
         * "last syllable stays on screen around a second more"
         * class: a sample with NO container duration (no
         * BlockDuration, no track DefaultDuration -- common in
         * S_TEXT/ASS files from older muxers) got a FLAT 1200ms
         * end no matter what the text itself says.  A short
         * karaoke line (0.3-0.8s of \k) then held ~0.4-0.9s past
         * its sung end, and every line of a song did it -- "always
         * ... around a second more".  THE SELF-HEAL: when the
         * container gives no duration, scan the sample's OWN karaoke
         * clock (the \k/\kf/\ko/\K durations, the same float form
         * the tag parser reads) and end the event at the SONG's
         * true length; only a sample with no karaoke at all keeps
         * the 1200ms blanket. */
        start = def_start_ms;
        if (def_end_ms > start) {
            end = def_end_ms;
        } else {
            int kar_ms = 0;
            {
                /* walk the text once: sum every \k-family duration
                 * (the field after the tag name up to the next '\'
                 * or '}'), the exact value stream the parser will
                 * consume later -- the float form included. */
                const char *q = text;
                while ((q = strchr(q, '\\')) != NULL) {
                    char c1 = q[1], c2 = q[2];
                    int is_k = (c1 == 'k' && (c2 == 'f' || c2 == 'o'
                               || c2 == '('
                               || (c2 >= '0' && c2 <= '9')))
                             || (c1 == 'K'
                                 && (c2 >= '0' && c2 <= '9'));
                    if (is_k) {
                        const char *v = q + 2;
                        if (c1 == 'k' && (c2 == 'f' || c2 == 'o'))
                            v = q + 3;
                        char *ep = NULL;
                        double d = strtod(v, &ep);
                        if (ep != v && d > 0.0 && d <= 1000000.0)
                            kar_ms += (int)(d * 10.0 + 0.5);
                        q = ep > v ? ep : q + 2;
                    } else {
                        q++;
                    }
                }
            }
            if (kar_ms > 0)
                end = start + kar_ms;   /* the song's own length:
                                         * the last syllable dies
                                         * when it is SUNG out,
                                         * not 1200ms later */
            else
                end = start + 1200;     /* no karaoke: the blanket
                                         * survives (a text cue
                                         * with no clock of its
                                         * own) */
        }
        layer = (int)strtol(f[1], NULL, 10);
        si = style_index(sc, f[2]);
        ml = (int)strtol(f[4], NULL, 10);
        mr = (int)strtol(f[5], NULL, 10);
        mv = (int)strtol(f[6], NULL, 10);
    }
    if (sc->n_ev >= sc->cap_ev) {
        int cap = sc->cap_ev ? sc->cap_ev * 2 : 256;
        assr_event_t *ne = (assr_event_t *)realloc(
            sc->ev, sizeof(assr_event_t) * cap);
        if (!ne) return -1;
        sc->ev = ne; sc->cap_ev = cap;
    }
    assr_event_t *ev = &sc->ev[sc->n_ev];
    memset(ev, 0, sizeof *ev);
    ev->start_ms = start;
    ev->end_ms = end;
    ev->layer = layer;
    ev->is_comment = is_comment;
    ev->style_idx = si;
    ev->margin_l = ml;
    ev->margin_r = mr;
    ev->margin_v = mv;
    ev->flags_hint = -1;   /* classification is lazy */
    ev->coll_dy = 0.0;     /* F3: per-compose collision offset */
    size_t tl = strlen(text);
    ev->text = (char *)malloc(tl + 1);
    if (!ev->text) return -1;
    memcpy(ev->text, text, tl + 1);
    /* strip a trailing CR/LF */
    while (tl && (ev->text[tl-1] == '\n' || ev->text[tl-1] == '\r'))
        ev->text[--tl] = 0;
    sc->n_ev++;
    /* grow the deferral-age table with the event array */
    if (sc->n_ev > sc->n_defer_age_cap || !sc->defer_age) {
        int nc2 = sc->cap_ev ? sc->cap_ev : sc->n_ev + 16;
        uint16_t *nda = (uint16_t *)realloc(sc->defer_age,
                                            sizeof(uint16_t) * nc2);
        if (nda) {
            for (int i = sc->n_defer_age_cap; i < nc2; i++)
                nda[i] = 0;
            sc->defer_age = nda;
            sc->n_defer_age_cap = nc2;
        }
    }
    /* grow the prewarm cost table with the event array */
    if (sc->n_ev > sc->n_pw_cost) {
        int nc = sc->cap_ev ? sc->cap_ev : sc->n_ev + 16;
        float *np = (float *)realloc(sc->pw_cost,
                                     sizeof(float) * nc);
        if (np) {
            for (int i = sc->n_pw_cost; i < nc; i++) np[i] = -1.0f;
            sc->pw_cost = np;
            sc->n_pw_cost = nc;
        }
    }
    return 0;
}

ASSR_API int assr_style_count(const assr_script_t *sc)
{ return sc ? sc->n_style : 0; }

ASSR_API int assr_event_count(const assr_script_t *sc)
{ return sc ? sc->n_ev : 0; }

ASSR_API const char *assr_event_style(const assr_script_t *sc, int idx)
{
    if (!sc || idx < 0 || idx >= sc->n_ev) return "";
    int si = sc->ev[idx].style_idx;
    if (si < 0 || si >= sc->n_style) return "";
    return sc->style[si].name;
}

ASSR_API void assr_info(const assr_script_t *sc, int *playres_x,
                        int *playres_y, int *wrap_style, int *scaled_bs)
{
    if (playres_x) *playres_x = sc ? sc->play_res_x : 0;
    if (playres_y) *playres_y = sc ? sc->play_res_y : 0;
    if (wrap_style) *wrap_style = sc ? sc->wrap_style : 0;
    if (scaled_bs) *scaled_bs = sc ? sc->scaled_bs : 0;
}

ASSR_API int assr_tag_census(const assr_script_t *sc, char tag)
{
    /* counts occurrences of the EXACT tag name (the letter run after
     * the backslash equals the 1-letter name, or starts the given
     * longer name); 'p' counts \p not \pos, 't' counts \t, ... */
    if (!sc) return 0;
    int cnt = 0;
    for (int i = 0; i < sc->n_ev; i++) {
        const char *p = sc->ev[i].text;
        while (p && (p = strchr(p, '\\')) != NULL) {
            p++;
            const char *q = p;
            if (*q >= '1' && *q <= '4') q++;   /* \1c family */
            while ((*q >= 'a' && *q <= 'z') || (*q >= 'A' && *q <= 'Z'))
                q++;
            size_t len = (size_t)(q - p);
            if (len == 1 && p[0] == tag) cnt++;
            else if (len == 2 && p[0] == tag && p[1] == 'f') cnt++; /*kf*/
            else if (len == 2 && p[0] == tag && p[1] == 'o') cnt++; /*ko*/
            p = q;
        }
    }
    return cnt;
}

/* ==========================================================================
 * 4. the glyph provider
 * ========================================================================== */

typedef struct {
    double adv;           /* advance, px (frame space; 
                           * fractional -- see gdi_glyph) */
    int bw, bh;           /* coverage bitmap size */
    double ox, oy;        /* bitmap top-left relative to the pen pos
                           * (oy negative = above the baseline) */
    uint8_t *cov;         /* bw*bh coverage 0..255 (owned) */
} assr_gimg_t;

typedef struct {
    int asc, desc;        /* font line metrics, px */
} assr_fmet_t;

#ifdef ASSR_HOST
/* ---- deterministic host stub ---------------------------------------- */
static void host_metrics(const char *face, int h, int bold, int italic,
                         assr_fmet_t *fm)
{
    (void)face; (void)bold; (void)italic;
    fm->asc = (int)(h * 0.8);
    fm->desc = h - fm->asc;
}

static assr_gimg_t *host_glyph(const char *face, int h, int bold,
                               int italic, wchar_t ch)
{

    (void)face; (void)bold; (void)italic;
    static assr_gimg_t tab[512];
    static uint8_t bits[512][64 * 64];
    unsigned k = ((unsigned)ch * 2654435761u) >> 23;
    k &= 511;
    if (tab[k].cov && tab[k].adv == 0) { /* recycled slot guard */ }
    assr_gimg_t *g = &tab[k];
    int adv = (int)(h * 0.55) + 2;
    int bw = adv - 1, bh = h;
    if (bw < 2) bw = 2;
    if (bh < 2) bh = 2;
    if (bw > 64) bw = 64;
    if (bh > 64) bh = 64;
    g->adv = adv;
    g->bw = bw; g->bh = bh;
    g->ox = 0; g->oy = -(double)(h * 8 / 10);
    g->cov = bits[k];
    /* a solid block with a 1px soft edge: deterministic coverage */
    for (int y = 0; y < bh; y++)
        for (int x = 0; x < bw; x++) {
            int edge = 0;
            if (x == 0 || y == 0 || x == bw - 1 || y == bh - 1) edge = 1;
            g->cov[y * bw + x] = (uint8_t)(edge ? 128 : 255);
        }
    return g;
    
}

static void assr_glyph_get(const char *face, int h, int bold, int italic,
                           wchar_t ch, assr_gimg_t *out, assr_fmet_t *fm)
{
    host_metrics(face, h, bold, italic, fm);
    assr_gimg_t *g = host_glyph(face, h, bold, italic, ch);
    *out = *g;
}

/* host stubs: no font system on the host build */
int assr_font_mem(const void *data, size_t len)
{
    (void)data; (void)len;
    return -1;
}
int assr_font_mem_count(void)
{
    return 0;
}

#else /* win32 GDI provider ----------------------------------------------- */

typedef struct {
    HFONT f;
    char face[64];
    int h, bold, italic;
    int asc, desc;
    int real;             /* the face GDI actually gave us (diagnostics) */
    HFONT adv4;           /* 4x twin for fractional advances */
    HFONT adv8;           /* F18: 8x twin for the glyph raster */
    HFONT adv16;          /* F24: 16x raster twin (256-sample) */
    int h4;
    wchar_t wface[64];    /* the wide face name (twin creation) */
    uint32_t lru;         /* LRU for the 512-slot recycle */
} winfont_t;

static winfont_t g_wf[512];
/* family -> substituted-face memo (the fallback walk
 * note); small, family names are few per script. */
static struct { char fam[64]; char sub[64]; } g_fbsub[32];
static int g_fbsub_n;
static int g_wf_n = 0;
static uint32_t g_wf_lru = 0;
static HDC g_wf_dc = NULL;

/* embedded-font registration (Matroska attachments).
 * AddFontMemResourceEx makes the face available PROCESS-WIDE under
 * its internal family name -- every later CreateFont request by that
 * name (including our glyph provider) resolves to the embedded font,
 * exactly the libass attachment semantics.  The handles are released
 * at cache teardown. */
#define ASSR_FM_MAX 96
static struct { HANDLE h; void *cp; } g_fm[ASSR_FM_MAX];
static int g_fm_n = 0, g_fm_ok = 0;

int assr_font_mem(const void *data, size_t len)
{
    if (!data || len < 12 || g_fm_n >= ASSR_FM_MAX) return -1;
    DWORD faces = 0;
    HANDLE h = AddFontMemResourceEx((PVOID)data, (DWORD)len, NULL,
                                    &faces);
    if (!h || !faces) return -1;
    g_fm[g_fm_n].h = h;
    g_fm[g_fm_n].cp = (void *)data;   /* the caller's copy, freed
                                       * with the registration */
    g_fm_n++;
    g_fm_ok++;
    return 0;
}

int assr_font_mem_count(void)
{
    return g_fm_ok;
}

/* the CreateFontW call factored out (the substitute chain
 * builds candidate faces through the same path).
 * CELL-TRUE SIZING. CreateFontW(-h) asks for a CELL h
 * pixels tall, but the realized cell comes back h * (leading factor)
 * -- measured on this box: request 78 -> Liberation Sans tmHeight 88
 * (factor 1.117), request 256 -> 286.  The reference renderers size
 * the style Fontsize as the em, so every BranASS line rendered
 * ~12% larger than the reference (the "subtitle size is wrong"
 * report: the Default-78px dialogue band measured 82 rows vs the
 * reference's 73 at the same request).  Fix: probe the face once at
 * 256px, read its realized cell/request ratio, then create the font
 * with the request divided by that ratio -- the realized CELL then
 * equals the caller's h, which is what the em-true request wants.
 * tmAscent+tmDescent always equals tmHeight in GDI (useless as an em
 * signal); the height ratio is the only trustworthy leading probe.
 * Single-threaded (render worker / host tests only). */
static double wf_cell_ratio(const wchar_t *wface, int bold, int italic)
{
    /* RETIRED (returns 1.0 unconditionally). History: the
 * ladders used this probe to correct the -h
     * EM-vs-CELL ambiguity, but the probe itself requested -256 and
     * read em==256 on every face (wine -h realizes EM h), so the
     * ratio was ALWAYS 1.0 here -- the corrections it guarded were
     * dead code on this box, and the real defect was the SIGN of
 * the height in create_font_h (see the note there:
     * +h realizes the CELL, which is what the reference draws).
     * The function stays (callers, tests) as a no-op. */
    (void)wface; (void)bold; (void)italic;
    return 1.0;
}

static HFONT create_font_h(const char *face, int h, int bold, int italic,
                           int *real_h)
{
    wchar_t wface[64];
    int wn = 0;
    if (face) {
        const char *p = face;
        while (*p && wn < 63) {
            unsigned c = utf8_next(&p);
            wface[wn++] = (wchar_t)c;
        }
    }
    wface[wn] = 0;
    if (!g_wf_dc) g_wf_dc = CreateCompatibleDC(NULL);
    /* POSITIVE height = the CELL request (the measured
     * reference rule -- see measure_units' cell-true note).  The old
     * -h form asked for EM h: on wine GDI that realizes em==h and
     * the ink came out +11.7% (Liberation) / +16.4% (DejaVu) over
     * the libass oracle at the same fs -- the "text is still too
     * big" that survived six calibration rounds, because every
     * round tuned the RATIO while the SIGN was the bug.  +h realizes
     * cell==h on BOTH Windows (documented) and wine (measured,
     * ratioprobe4), and the reference draws cell==fs.  wf_cell_ratio
     * is retired with it: its probe itself used -256 and always read
     * em==256 -> ratio 1.0 -> the corrections it guarded were dead
     * code on this box and wrong on neither side of the sign fix.
     * real_h now echoes h (the realized request IS h). */
    int hr = h;
    if (real_h) *real_h = hr;
    HFONT f = CreateFontW(hr, 0, 0, 0,
                          bold ? FW_BOLD : FW_NORMAL,
                          italic ? 1 : 0, 0, 0,
                          DEFAULT_CHARSET,
                          OUT_DEFAULT_PRECIS, CLIP_DEFAULT_PRECIS,
                          ANTIALIASED_QUALITY,
                          DEFAULT_PITCH | FF_DONTCARE, wface);
    return f;
}

static void s319_probe(const char *fam);   /* (defined below) */
static HFONT wf_4x(winfont_t *wf);          /* twin (below) */
static winfont_t *wf_find(const char *face, int h, int bold, int italic)
{
    for (int i = 0; i < g_wf_n; i++)
        if (g_wf[i].h == h && g_wf[i].bold == bold &&
            g_wf[i].italic == italic && !strcmp(g_wf[i].face, face)) {
            g_wf[i].lru = ++g_wf_lru;   /* LRU */
            return &g_wf[i];
        }
    if (g_wf_n >= 512) {
        /* 64 -> 512 + LRU trim (was drop-all at 64). The
         * (every \t scale on text creates a new h); each drop-all
         * reset re-created + re-probed the whole working set in
         * 200-1450ms bursts -- the ED first-render spikes.  Fonts
         * are tiny; 512 covers the full OP+ED working set (~300
         * distinct measured).  Trim the least-recently-used 12.5%
         * so a recycle never lands mid-verse. */
        int nkill = g_wf_n / 8;
        for (int k = 0; k < nkill; k++) {
            int oldest = -1;
            for (int i = 0; i < g_wf_n; i++)
                if (g_wf[i].f && (oldest < 0
                                  || g_wf[i].lru < g_wf[oldest].lru))
                    oldest = i;
            if (oldest < 0) break;
            DeleteObject(g_wf[oldest].f);
            if (g_wf[oldest].adv4) DeleteObject(g_wf[oldest].adv4);
            if (g_wf[oldest].adv8) DeleteObject(g_wf[oldest].adv8);
            g_wf[oldest] = g_wf[g_wf_n - 1];
            g_wf_n--;
        }
    }
    if (!g_wf_dc) g_wf_dc = CreateCompatibleDC(NULL);
    /* h is the EM the caller wants; create_font_h applies
     * the face's request-per-em factor and reports the request it
     * actually issued.  The cache keys on THAT request (realized
     * sizing), and h4 (the 4x advance twin) multiplies the SAME
     * request so the twin is exactly 4x the realized font. */
    int real_h = h;
    /* MEMO-FIRST CREATE (see the note). */
    const char *memo_face = NULL;
    for (int mi = 0; mi < g_fbsub_n; mi++)
        if (!a_stricmp(g_fbsub[mi].fam, face)) {
            memo_face = g_fbsub[mi].sub;
            break;
        }
    HFONT f = create_font_h(memo_face ? memo_face : face, h, bold,
                            italic, &real_h);
    if (!f) return NULL;
    winfont_t *wf = &g_wf[g_wf_n++];
    wf->f = f;                     /* may be swapped by the chain below */
    strncpy(wf->face, face ? face : "", sizeof wf->face - 1);
    wf->face[sizeof wf->face - 1] = 0;
    wf->h = real_h; wf->bold = bold; wf->italic = italic;
    wf->adv4 = NULL;
    wf->adv8 = NULL;
    wf->adv16 = NULL;
    wf->h4 = real_h * 4;
    {
        /* the wide face name for the 4x twin */
        const char *p = wf->face;
        int wn = 0;
        while (*p && wn < 63) {
            unsigned c = utf8_next(&p);
            wf->wface[wn++] = (wchar_t)c;
        }
        wf->wface[wn] = 0;
    }
    HGDIOBJ old = SelectObject(g_wf_dc, f);
    /* did GDI actually give us the requested face? A
     * missing font silently substitutes the system default (an
     * ANSI-only bitmap-class face on stock Windows) -- the #1
     * "quality" complaint on scripts whose fonts (Gandhi Sans, Lato,
     * Roboto Medium, FOT-TsukuARdGothic...) are not installed.  Walk
     * a sane substitute chain and keep the first face that realizes
     * under its OWN name; the per-glyph CJK fallback below covers
     * codepoints the substitute lacks. */
    wchar_t realw[64] = {0};
    int nreal = GetTextFaceW(g_wf_dc, 63, realw);
    char real[64] = {0};
    for (int i = 0; i < nreal && i < 63; i++)
        real[i] = (char)(realw[i] < 128 ? realw[i] : '?');
    real[63] = 0;
    BOOL eq = TRUE;
    const char *a = face ? face : "", *b = real;
    while (*a || *b) {
        char ca = *a, cb = *b;
        if (ca >= 'A' && ca <= 'Z') ca += 32;
        if (cb >= 'A' && cb <= 'Z') cb += 32;
        if (ca != cb) { eq = FALSE; break; }
        a++; b++;
    }
    if (!eq) {
        /* FACE PARITY WITH THE REFERENCE ENVIRONMENT.
         * Measured under the rig (fontprobe3): wine's GDI realizes
         * Liberation Sans for EVERY family in this corpus -- the
         * literal "Arial", "Times New Roman" and "Comic Sans MS"
         * requests included.  The reference renderer (observed
         * black-box through the burn) resolves instead:
         *   unknown families -> the system default sans (DejaVu Sans)
         *   Arial             -> Liberation Sans   (metric alias)
         *   Times New Roman   -> Liberation Serif  (metric alias)
         *   Comic Sans MS     -> Z003              (metric alias)
         * Different faces have different proportions -- no size
         * calibration can close a face mismatch (our old chain
         * realized Liberation Sans where the reference had DejaVu
         * Sans: same line 12% narrower at equal height).
         * Rules below (general, not corpus-specific):
         *   1. a native realization that equals the family's
         *      STANDARD free metric alias is ACCEPTED (wine already
         *      realizes Arial -> Liberation Sans natively);
         *   2. otherwise walk [standard alias face, then the
         *      default-sans chain]; the default sans goes FIRST
         *      because that is what the reference environment
         *      substitutes for unknown families. */
        static const struct { const char *fam, *alias; }
        ALIAS[] = {
            { "Arial",         "Liberation Sans"  },
            { "Times New Roman", "Liberation Serif" },
            { "Comic Sans MS", "Z003"             },
            { "Courier New",   "Liberation Mono"  },
            { "Helvetica",     "Liberation Sans"  },
        };
        const char *want = NULL;
        for (unsigned ai = 0; ai < sizeof ALIAS / sizeof ALIAS[0]; ai++)
            if (!_stricmp(face, ALIAS[ai].fam)) {
                want = ALIAS[ai].alias;
                break;
            }
        if (want && !_stricmp(real, want)) {
            eq = TRUE;   /* the mapper landed on the standard alias */
        } else {
            const char *cand[6];
            int nc = 0;
            if (want) cand[nc++] = want;      /* try the alias first */
            cand[nc++] = "DejaVu Sans";       /* the default sans */
            cand[nc++] = "Segoe UI";
            cand[nc++] = "Tahoma";
            cand[nc++] = "Arial";
            cand[nc] = NULL;
            for (int ci = 0; ci < nc && !eq; ci++) {
                /* FAMILY-LEVEL SUBSTITUTION MEMO. The
                 * fallback walk runs up to 5 CreateFont + GetTextFace
                 * probe pairs per MISS; a script with a missing family
                 * in several sizes paid the walk per size (the sign's
                 * 'Casper Bold' at h30/45/90: 68ms of first-render
                 * stall under the rig).  Once family X resolves to
                 * candidate Y, later creates for X go straight to Y.
 * the memo also front-runs the doomed create
                 * for the missing family itself (~9ms/size under the
                 * rig) -- create the TARGET directly. */
                const char *memo = NULL;
                for (int mi = 0; mi < g_fbsub_n; mi++)
                    if (!a_stricmp(g_fbsub[mi].fam, face)) {
                        memo = g_fbsub[mi].sub;
                        break;
                    }
                if (memo) {
                    HFONT alt = create_font_h(memo, h, bold, italic,
                                              NULL);
                    if (alt) {
                        DeleteObject(f);
                        f = alt;
                        eq = TRUE;
                    }
                    break;
                }
                HFONT alt = create_font_h(cand[ci], h, bold, italic,
                                          NULL);
                if (!alt) continue;
                SelectObject(g_wf_dc, alt);
                nreal = GetTextFaceW(g_wf_dc, 63, realw);
                char r2[64] = {0};
                for (int i = 0; i < nreal && i < 63; i++)
                    r2[i] = (char)(realw[i] < 128 ? realw[i] : '?');
                if (!_stricmp(r2, cand[ci])) {
                    DeleteObject(f);
                    f = alt;
                    eq = TRUE;
                    if (g_fbsub_n
                        < (int)(sizeof g_fbsub / sizeof g_fbsub[0])
                        && a_stricmp(face, cand[ci]) != 0) {
                        strncpy(g_fbsub[g_fbsub_n].fam, face,
                                sizeof g_fbsub[0].fam - 1);
                        g_fbsub[g_fbsub_n]
                            .fam[sizeof g_fbsub[0].fam - 1] = 0;
                        strncpy(g_fbsub[g_fbsub_n].sub, cand[ci],
                                sizeof g_fbsub[0].sub - 1);
                        g_fbsub[g_fbsub_n]
                            .sub[sizeof g_fbsub[0].sub - 1] = 0;
                        g_fbsub_n++;
                    }
                    break;
                }
                DeleteObject(alt);
            }
        }
    }
    wf->f = f;
    TEXTMETRICW tm;
    GetTextMetricsW(g_wf_dc, &tm);
    wf->asc = (int)tm.tmAscent;
    wf->desc = (int)tm.tmDescent;
    wf->real = 1;
    /* the REALIZED face name (post-substitution) drives the
     * 4x advance twin -- a twin built on the raw family would meter a
     * different face (measured -100px on a 46-glyph line). */
    nreal = GetTextFaceW(g_wf_dc, 63, wf->wface);
    if (nreal <= 0) wf->wface[0] = 0;
    if (getenv("BRAN_FACEDBG")) {
        static int fdn;
        if (fdn++ < 48) {
            char w8[128] = {0};
            WideCharToMultiByte(CP_UTF8, 0, wf->wface, -1, w8,
                                sizeof w8 - 1, NULL, NULL);
            fprintf(stderr,
                "FACEDBG[%d] req=<%s> h=%d b=%d i=%d -> real=<%s> tmH=%d "
                "asc=%d desc=%d extLead=%d\n",
                fdn, face ? face : "", h, bold, italic, w8,
                (int)tm.tmHeight, (int)tm.tmAscent,
                (int)tm.tmDescent, (int)tm.tmExternalLeading);
        }
    }
    SelectObject(g_wf_dc, old);
    return wf;
}

/* / probes + constructor registration (see the hook note
 * above assr_parse_header). */
static void s319_probe(const char *fam)
{
    winfont_t *wf = wf_find((char *)fam, 16, 0, 0);
    (void)wf;
}
static void s320_probe(const char *fam, int h)
{
    winfont_t *wf = wf_find((char *)fam, h, 0, 0);
    if (wf) {
        HFONT t = wf_4x(wf);
        (void)t;
    }
}
#ifdef __GNUC__
__attribute__((constructor))
#endif
static void s319_probe_register(void)
{
    assr_family_probe_fn = s319_probe;
    assr_size_probe_fn = s320_probe;
}

/* glyph cache: open addressing, (font ptr, ch) keyed */
#define GC_N 16384
typedef struct {
    winfont_t *wf;
    wchar_t ch;
    assr_gimg_t img;
    uint32_t stamp;
} gcache_t;
static gcache_t g_gc[GC_N];
static uint32_t g_gc_stamp = 0;

static void gc_reset(void)
{
    for (int i = 0; i < GC_N; i++) {
        if (g_gc[i].img.cov) { free(g_gc[i].img.cov); g_gc[i].img.cov = NULL; }
        g_gc[i].wf = NULL;
    }
}

static assr_gimg_t *gc_lookup(winfont_t *wf, wchar_t ch)
{
    uint32_t hsh = (uint32_t)(((uintptr_t)wf >> 4) ^ (ch * 2654435761u));
    for (int probe = 0; probe < 64; probe++) {
        int i = (int)((hsh + probe * 7u) & (GC_N - 1));
        if (!g_gc[i].wf) return NULL;
        if (g_gc[i].wf == wf && g_gc[i].ch == ch) {
            g_gc[i].stamp = ++g_gc_stamp;
            return &g_gc[i].img;
        }
    }
    return NULL;
}

static void gc_store(winfont_t *wf, wchar_t ch, const assr_gimg_t *img)
{
    uint32_t hsh = (uint32_t)(((uintptr_t)wf >> 4) ^ (ch * 2654435761u));
    /* evict the LRU in the probe window (or the first free slot) */
    int victim = -1;
    uint32_t oldest = 0xFFFFFFFFu;
    for (int probe = 0; probe < 64; probe++) {
        int i = (int)((hsh + probe * 7u) & (GC_N - 1));
        if (!g_gc[i].wf) { victim = i; break; }
        if (g_gc[i].wf == wf && g_gc[i].ch == ch) {
            free(g_gc[i].img.cov);
            g_gc[i].img = *img;
            g_gc[i].stamp = ++g_gc_stamp;
            return;
        }
        if (g_gc[i].stamp < oldest) {
            oldest = g_gc[i].stamp; victim = i;
        }
    }
    if (victim < 0) return;
    if (g_gc[victim].img.cov) free(g_gc[victim].img.cov);
    g_gc[victim].wf = wf;
    g_gc[victim].ch = ch;
    g_gc[victim].img = *img;
    g_gc[victim].stamp = ++g_gc_stamp;
}

/* FRACTIONAL ADVANCES. gmCellIncX is an INT (device px,
 * rounded) -- wine's GetCharABCWidthsFloat also returns whole units,
 * so no GDI path gives sub-pixel advances. The rounding accumulates
 * along a line (+0.2px/glyph measured: a 46-glyph OP credit line
 * rendered +9px wide vs the reference, the residual "text too big/
 * misaligned" on long lines). Fix: measure the advance on a 4x-twin
 * of the same face (gmCellIncX at 4h -> 0.25px precision) and divide.
 * The twin font is cached per winfont_t; failure falls back to the
 * 1x int advance.
 * the twin is built by wf_4x() and is now ALSO the glyph
 * raster font (see gdi_glyph) -- one twin, two meters. */
static HFONT wf_4x(winfont_t *wf)
{
    if (wf->adv4) return wf->adv4;
    /* the twin goes through the SAME cell-true sizing as the 1x
     * font (create_font_h) and uses the REALIZED face name
     * (wf->wface, post-substitution) -- a twin built on the raw
     * family would meter a different face (measured -100px on a
     * 46-glyph line, +24px before the ratio fix). */
    char rf[64];
    int rn = 0;
    for (int i = 0; wf->wface[i] && rn < 63; i++) {
        wchar_t c = wf->wface[i];
        rf[rn++] = (char)(c < 128 ? c : '?');
    }
    rf[rn] = 0;
    if (!rf[0]) {
        strncpy(rf, wf->face, sizeof rf - 1);
        rf[sizeof rf - 1] = 0;
    }
    wf->adv4 = create_font_h(rf, wf->h * 4, wf->bold, wf->italic, NULL);
    return wf->adv4;
}

/* F24: the 16x GLYPH-RASTER twin (the "make the subtitle text
 * as clean as possible" order).  8x box-averages 64 GRAY8 samples:
 * coverage quantized to ~1/64 steps, edge placement 1/8px.  16x
 * averages 256: ~1/256 coverage steps, 1/16px edges -- the visible
 * gain over 8x is on small text (fs<=48), where the 1/8 grid still
 * showed stair-stepping on near-vertical/near-horizontal stems (the
 * only (the glyph-cache entry stays 1x-sized); any 16x failure falls
 * back to the 8x path, then to 1x.  The twin keys on the REALIZED
 * face like wf_8x. */
static HFONT wf_16x(winfont_t *wf)
{
    if (wf->adv16) return wf->adv16;
    char rf[64];
    int rn = 0;
    for (int i = 0; wf->wface[i] && rn < 63; i++) {
        wchar_t c = wf->wface[i];
        rf[rn++] = (char)(c < 128 ? c : '?');
    }
    rf[rn] = 0;
    if (!rf[0]) {
        strncpy(rf, wf->face, sizeof rf - 1);
        rf[sizeof rf - 1] = 0;
    }
    wf->adv16 = create_font_h(rf, wf->h * 16, wf->bold, wf->italic, NULL);
    return wf->adv16;
}

/* F18: the 8x GLYPH-RASTER twin. The 4x box averaged
 * 16 GRAY8 samples (65 levels each) -- the result quantized coverage to
 * ~16 effective levels (measured spikes at exactly 25/50/75% on the
 * aarig histogram, empty buckets between) while the reference ramps
 * continuously.  8x box-averages 64 samples: coverage in ~1/64 steps,
 * edge placement at 1/8px.  The 4x twin STAYS for fractional advances
 * (0.25px is beyond visual threshold for pen positioning). */
static HFONT wf_8x(winfont_t *wf)
{
    if (wf->adv8) return wf->adv8;
    char rf[64];
    int rn = 0;
    for (int i = 0; wf->wface[i] && rn < 63; i++) {
        wchar_t c = wf->wface[i];
        rf[rn++] = (char)(c < 128 ? c : '?');
    }
    rf[rn] = 0;
    if (!rf[0]) {
        strncpy(rf, wf->face, sizeof rf - 1);
        rf[sizeof rf - 1] = 0;
    }
    wf->adv8 = create_font_h(rf, wf->h * 8, wf->bold, wf->italic, NULL);
    return wf->adv8;
}

static double gdi_adv_frac(winfont_t *wf, wchar_t ch, int adv_1x)
{
    HFONT f4 = wf_4x(wf);
    if (!f4) return (double)adv_1x;
    HGDIOBJ old = SelectObject(g_wf_dc, f4);
    GLYPHMETRICS gm;
    MAT2 m2 = { { 0, 1 }, { 0, 0 }, { 0, 0 }, { 0, 1 } };
    DWORD mneed = GetGlyphOutlineW(g_wf_dc, (UINT)ch, GGO_METRICS,
                                   &gm, 0, NULL, &m2);
    SelectObject(g_wf_dc, old);
    if (mneed == GDI_ERROR || !gm.gmCellIncX) return (double)adv_1x;
    return gm.gmCellIncX / 4.0;
}

/* coverage + metrics for one glyph; returns 0 on total failure.
 * 4x-SUPERSAMPLED RASTER (the "subs still look bad / need
 * more anti-aliasing" round). The raster asked GDI for a 1x
 * GGO_GRAY8 bitmap: 65 coverage levels, edges quantized to the 1x
 * cell, hinting snapped to the 1x pixel grid.  Measured on the
 * fill-only ladder: edge ramp 1.79px vs the oracle's 1.39, fully-
 * solid ink 2773px vs 2951 at total-ink parity (3813 vs 3825) -- a
 * soft-quantized skirt with the sub-pixel detail gone.  Now the SAME
 * realized face is rasterized at 4x the cell (the wf_4x twin) and
 * each 4x4 block is box-averaged: 256-level coverage, quarter-pixel
 * edge placement, hinting distortion averaged down to <=0.25px.
 * Origins and the advance come off the 4x metrics divided by four
 * (quarter-px doubles; warp_cov and paint_layer composite fractional
 * placement bilinearly, so nothing truncates).  The glyph-cache entry
 * stays 1x-sized -- only the transient raster runs 16x the pixels.
 * Any 4x failure falls back to the exact 1x path below. */
static int gdi_glyph(winfont_t *wf, wchar_t ch, assr_gimg_t *img)
{
    /* F24: the raster twin is 16x (see wf_16x): 256-sample box
     * average, ~256-level coverage, 1/16px edge placement.  The 8x
     * form (64 samples, 1/8px edges) still left visible stair-stepping
     * on small text -- the "AA still looks bad" report.  Any 16x
     * failure falls back to the 8x path, then to the 1x path. */
    HFONT f4 = wf_16x(wf);
    if (f4) {
        HGDIOBJ old4 = SelectObject(g_wf_dc, f4);
        GLYPHMETRICS gm;
        memset(&gm, 0, sizeof gm);
        MAT2 m2 = { { 0, 1 }, { 0, 0 }, { 0, 0 }, { 0, 1 } };
        DWORD need = GetGlyphOutlineW(g_wf_dc, (UINT)ch,
                                       GGO_GRAY8_BITMAP, &gm, 0, NULL,
                                       &m2);
        uint8_t *buf = NULL;
        int ok4 = 0;
        if (need != GDI_ERROR && need > 0) {
            buf = (uint8_t *)malloc(need);
            if (buf) {
                DWORD got = GetGlyphOutlineW(g_wf_dc, (UINT)ch,
                                              GGO_GRAY8_BITMAP, &gm,
                                              need, buf, &m2);
                ok4 = (got != GDI_ERROR);
            }
        } else if (need == 0) {
            ok4 = -1;   /* valid empty glyph (space) */
        }
        if (ok4) {
            if (ok4 < 0) {
                /* empty glyph (space): fractional advance off the
                 * metrics, no ink (the GRAY8 size query does not
                 * reliably fill the metrics -- ask GGO_METRICS) */
                DWORD mneed = GetGlyphOutlineW(g_wf_dc, (UINT)ch,
                                               GGO_METRICS, &gm, 0, NULL,
                                               &m2);
                SelectObject(g_wf_dc, old4);
                if (mneed == GDI_ERROR) {
                    /* fall through to the 8x path below */
                    ok4 = 0;
                } else {
                    memset(img, 0, sizeof *img);
                    img->adv = gm.gmCellIncX / 16.0;
                    img->bw = img->bh = 0;
                    img->cov = (uint8_t *)malloc(1);
                    if (!img->cov) return 0;
                    img->cov[0] = 0;
                    return 1;
                }
            } else {
                SelectObject(g_wf_dc, old4);
            }
        }
        if (ok4 > 0) {
            int bbx = (int)gm.gmBlackBoxX, bby = (int)gm.gmBlackBoxY;
            int stride = (bbx + 3) & ~3;
            int bw = (bbx + 15) >> 4, bh = (bby + 15) >> 4;
            img->adv = gm.gmCellIncX / 16.0;
            img->bw = bw; img->bh = bh;
            img->ox = gm.gmptGlyphOrigin.x / 16.0;
            img->oy = -(double)gm.gmptGlyphOrigin.y / 16.0;
            img->cov = (uint8_t *)malloc((size_t)(bw ? bw : 1)
                                         * (bh ? bh : 1));
            if (img->cov) {
                for (int y = 0; y < bh; y++)
                    for (int x = 0; x < bw; x++) {
                        /* 256 gray samples (0..64) -> one 0..255
 * level. F30: divide by 256, NOT by
                         * the count of in-box samples.  The 16x black
                         * box is the glyph's exact ink extent; a
                         * one-output-pixel block at its edge holds
                         * only ns<256 samples because the box sides
                         * are not multiples of 16 -- the missing
                         * samples are OUTSIDE the glyph (zero ink).
                         * Averaging only the present ones renormalizes
                         * a quarter-covered edge block to full 255
                         * (arithmetic: ns=64 full-ink samples ->
                         * acc*255/(ns*64) = 255 where the true 256-
                         * sample average is 63) -- one phantom solid
                         * pixel around every glyph edge, +1px on the
                         * AA skirt, worst on small text.  That is the
                         * D2D "outline bleeding" root: the fat skirt
                         * carries into the dilated outline ring
                         * (solo_fill probe: engine ramp 2.04 partial
                         * px vs the FreeType oracle 1.17, solid/ink
                         * 0.436 vs 0.598) and any window-scale
                         * resample spreads it into the 2-3px halo.
                         * Missing samples now count as ZERO ink, the
                         * same convention the interior 0-cells of the
                         * GRAY8 raster already follow. */
                        unsigned acc = 0;
                        for (int q = 0; q < 16; q++) {
                            int qy = y * 16 + q;
                            if (qy >= bby) break;
                            const uint8_t *rp = buf + (size_t)qy * stride;
                            for (int p = 0; p < 16; p++) {
                                int qx = x * 16 + p;
                                if (qx >= bbx) break;
                                unsigned v = rp[qx];
                                if (v > 64) v = 64;
                                acc += v;
                            }
                        }
                        img->cov[y * bw + x] =
                            (uint8_t)((acc * 255u + 127u) / (256u * 64u));
                    }
                free(buf);
                return 1;
            }
            free(buf);
            return 0;
        }
        if (buf) free(buf);
        SelectObject(g_wf_dc, old4);
        /* 16x failed: try the 8x twin before the 1x path */
        HFONT f8 = wf_8x(wf);
        if (f8) {
            HGDIOBJ old8 = SelectObject(g_wf_dc, f8);
            DWORD need8 = GetGlyphOutlineW(g_wf_dc, (UINT)ch,
                                           GGO_GRAY8_BITMAP, &gm, 0, NULL,
                                           &m2);
            if (need8 != GDI_ERROR && need8 > 0) {
                uint8_t *b8 = (uint8_t *)malloc(need8);
                if (b8) {
                    DWORD got8 = GetGlyphOutlineW(g_wf_dc, (UINT)ch,
                                                  GGO_GRAY8_BITMAP, &gm,
                                                  need8, b8, &m2);
                    if (got8 != GDI_ERROR) {
                        SelectObject(g_wf_dc, old8);
                        int bbx = (int)gm.gmBlackBoxX;
                        int bby = (int)gm.gmBlackBoxY;
                        int stride = (bbx + 3) & ~3;
                        int bw = (bbx + 7) >> 3, bh = (bby + 7) >> 3;
                        img->adv = gm.gmCellIncX / 8.0;
                        img->bw = bw; img->bh = bh;
                        img->ox = gm.gmptGlyphOrigin.x / 8.0;
                        img->oy = -(double)gm.gmptGlyphOrigin.y / 8.0;
                        img->cov = (uint8_t *)malloc(
                            (size_t)(bw ? bw : 1) * (bh ? bh : 1));
                        if (img->cov) {
                            for (int y = 0; y < bh; y++)
                                for (int x = 0; x < bw; x++) {
                                    unsigned acc = 0;
                                    for (int q = 0; q < 8; q++) {
                                        int qy = y * 8 + q;
                                        if (qy >= bby) break;
                                        const uint8_t *rp =
                                            b8 + (size_t)qy * stride;
                                        for (int p = 0; p < 8; p++) {
                                            int qx = x * 8 + p;
                                            if (qx >= bbx) break;
                                            unsigned v = rp[qx];
                                            if (v > 64) v = 64;
                                            acc += v;
                                        }
                                    }
                                    /* F30: /64 (all samples,
                                     * missing = zero ink) -- the 8x
                                     * twin of the 16x fix above. */
                                    img->cov[y * bw + x] =
                                        (uint8_t)((acc * 255u + 127u)
                                                  / (64u * 64u));
                                }
                            free(b8);
                            return 1;
                        }
                        free(b8);
                        return 0;
                    }
                    free(b8);
                }
            } else if (need8 == 0) {
                SelectObject(g_wf_dc, old8);
                DWORD mneed = GetGlyphOutlineW(g_wf_dc, (UINT)ch,
                                               GGO_METRICS, &gm, 0, NULL,
                                               &m2);
                if (mneed != GDI_ERROR) {
                    memset(img, 0, sizeof *img);
                    img->adv = gm.gmCellIncX / 8.0;
                    img->bw = img->bh = 0;
                    img->cov = (uint8_t *)malloc(1);
                    if (img->cov) { img->cov[0] = 0; return 1; }
                }
            }
            SelectObject(g_wf_dc, old8);
        }
    }
    /* ---- the 1x raster (final fallback) ---- */
    HGDIOBJ old = SelectObject(g_wf_dc, wf->f);
    GLYPHMETRICS gm;
    memset(&gm, 0, sizeof gm);
    MAT2 m2 = { { 0, 1 }, { 0, 0 }, { 0, 0 }, { 0, 1 } };  /* identity */
    DWORD need = GetGlyphOutlineW(g_wf_dc, (UINT)ch, GGO_GRAY8_BITMAP,
                                  &gm, 0, NULL, &m2);
    if (need == GDI_ERROR || need == 0) {
        /* empty glyph (space) or failure: metrics-only */
        DWORD mneed = GetGlyphOutlineW(g_wf_dc, (UINT)ch, GGO_METRICS,
                                       &gm, 0, NULL, &m2);
        SelectObject(g_wf_dc, old);
        if (mneed == GDI_ERROR) return 0;
        memset(img, 0, sizeof *img);
        img->adv = gdi_adv_frac(wf, ch, gm.gmCellIncX);
        img->bw = img->bh = 0;
        img->cov = (uint8_t *)malloc(1);
        if (!img->cov) return 0;
        img->cov[0] = 0;
        return 1;
    }
    uint8_t *buf = (uint8_t *)malloc(need);
    if (!buf) { SelectObject(g_wf_dc, old); return 0; }
    DWORD got = GetGlyphOutlineW(g_wf_dc, (UINT)ch, GGO_GRAY8_BITMAP,
                                 &gm, need, buf, &m2);
    SelectObject(g_wf_dc, old);
    if (got == GDI_ERROR) { free(buf); return 0; }
    /* GGO_GRAY8: rows padded to DWORD; levels 0..64 */
    int bw = (int)gm.gmBlackBoxX, bh = (int)gm.gmBlackBoxY;
    int stride = (bw + 3) & ~3;
    img->adv = gdi_adv_frac(wf, ch, gm.gmCellIncX);
    img->bw = bw; img->bh = bh;
    img->ox = gm.gmptGlyphOrigin.x;
    img->oy = -(double)gm.gmptGlyphOrigin.y;  /* flip to y-down */
    img->cov = (uint8_t *)malloc((size_t)(bw ? bw : 1) * (bh ? bh : 1));
    if (!img->cov) { free(buf); return 0; }
    for (int y = 0; y < bh; y++)
        for (int x = 0; x < bw; x++) {
            unsigned v = buf[y * stride + x];
            v = v > 64 ? 64 : v;
            img->cov[y * bw + x] = (uint8_t)(v * 255u / 64u);
        }
    free(buf);
    return 1;
}

/* the per-glyph fallback chain. GDI's GetGlyphOutlineW
 * does NO font linking -- a codepoint the realized face lacks comes
 * back empty or as GDI_ERROR, which the engine drew as NOTHING
 * (Japanese cues on an ANSI-only substitute font = blank lines).
 * libass-style: walk candidates for the codepoint's script and use
 * the first that produces ink.  Cached per (fallback font, glyph)
 * through the same glyph cache, so the walk costs one probe. */
static int glyph_is_blank(const assr_gimg_t *g)
{
    if (!g->cov || g->bw <= 0 || g->bh <= 0) return 1;
    for (int i = 0; i < g->bw * g->bh; i++)
        if (g->cov[i]) return 0;
    return 1;
}

static int is_cjk_cp(wchar_t ch)
{
    return (ch >= 0x2E80 && ch <= 0x9FFF)
        || (ch >= 0x3040 && ch <= 0x30FF)   /* kana */
        || (ch >= 0x3400 && ch <= 0x4DBF)
        || (ch >= 0x4E00 && ch <= 0x9FFF)   /* CJK unified */
        || (ch >= 0xF900 && ch <= 0xFAFF)
        || (ch >= 0xFF00 && ch <= 0xFF60)   /* fullwidth forms */
        || (ch >= 0x3000 && ch <= 0x303F);  /* CJK punctuation */
}

static void assr_glyph_get(const char *face, int h, int bold, int italic,
                           wchar_t ch, assr_gimg_t *out, assr_fmet_t *fm)
{
    winfont_t *wf = wf_find(face, h, bold, italic);
    if (!wf) {
        memset(out, 0, sizeof *out);
        out->cov = (uint8_t *)malloc(1);
        if (out->cov) out->cov[0] = 0;
        fm->asc = h; fm->desc = 0;
        return;
    }
    fm->asc = wf->asc; fm->desc = wf->desc;
    assr_gimg_t *hit = gc_lookup(wf, ch);
    if (hit) { *out = *hit; return; }
    assr_gimg_t img;
    int ok = gdi_glyph(wf, ch, &img);
    if (!ok) {
        memset(&img, 0, sizeof img);
        img.cov = (uint8_t *)malloc(1);
        if (img.cov) img.cov[0] = 0;
    }
    /* the fallback walk: a non-blank, non-space-capable miss means the
     * realized face has no glyph for this codepoint */
    if ((ch > 32 && ch != 0x3000) && (!ok || glyph_is_blank(&img))) {
        static const char *cjk_chain[] = {
            "Yu Gothic UI", "Meiryo", "MS Gothic", "SimSun",
            "Microsoft YaHei", NULL };
        static const char *lat_chain[] = {
            "Segoe UI", "Tahoma", "Arial", NULL };
        const char **chain = is_cjk_cp(ch) ? cjk_chain : lat_chain;
        for (int ci = 0; chain[ci]; ci++) {
            winfont_t *fw = wf_find(chain[ci], h, bold, italic);
            if (!fw) continue;
            assr_gimg_t *fh = gc_lookup(fw, ch);
            if (fh) {
                if (!glyph_is_blank(fh)) {
                    free(img.cov);
                    if (fm->asc < fw->asc) fm->asc = fw->asc;
                    if (fm->desc < fw->desc) fm->desc = fw->desc;
                    *out = *fh;
                    return;
                }
                continue;   /* cached blank: next candidate */
            }
            assr_gimg_t fimg;
            memset(&fimg, 0, sizeof fimg);   /* gdi_glyph leaves the
                                              * img untouched on fail */
            if (gdi_glyph(fw, ch, &fimg) && !glyph_is_blank(&fimg)) {
                gc_store(fw, ch, &fimg);
                free(img.cov);
                if (fm->asc < fw->asc) fm->asc = fw->asc;
                if (fm->desc < fw->desc) fm->desc = fw->desc;
                *out = fimg;
                return;
            }
            if (fimg.cov) free(fimg.cov);
            /* remember the blank so the walk is one probe next time */
            memset(&fimg, 0, sizeof fimg);
            fimg.cov = (uint8_t *)malloc(1);
            if (fimg.cov) fimg.cov[0] = 0;
            gc_store(fw, ch, &fimg);
        }
    }
    /* F25: the / EDGE CONTRAST + UNSHARP pass
     * is RETIRED (see the note at the sweep below for the measured
     * evidence); the glyph enters the cache straight off the 16x box
     * average. */
    gc_store(wf, ch, &img);
    {
        assr_gimg_t *g = &img;
        if (g->cov && g->bw > 0 && g->bh > 0) {
            size_t np = (size_t)g->bw * g->bh;
            /* F25: THE EDGE-CONTRAST PASS IS RETIRED.
             * Evidence from the D2D-edges round (rig burns of the
             * real TQQ overlay vs the libass oracle, profiles at
             * identical rows): the 16x twin raster WITHOUT any
             * contrast/unsharp is already at reference quality --
             * 64 hard jaggy corners per 2Mpx frame, ramp mix
             * 1px/2px/3px+ = 11/12/79 vs the oracle's 10/11/79.
 * The + pass added the two artifacts the
             * oracle ramps 3-4px (engine profile [244,177,46] vs
             * oracle [197,202,...]) and a dark unsharp RIM outside
             * strokes.  The knob sweep proved the pass was inert
             * for its own purpose too (stair 6841->7000 across
             * k=1.0..1.85).  What stays: a MIDGE SWEEP -- coverage
             * 1..8 is invisible at 1:1 but becomes a dirt halo
             * after any resample (measured 535px -> 1305px at the
             * 0.833x D2D downscale); zeroing it costs nothing the
             * eye can see at 1:1 (alpha 8/255 = 3%). */
            for (size_t i = 0; i < np; i++)
                if (g->cov[i] < 9) g->cov[i] = 0;
        }
    }
    *out = img;
}

/* drop every glyph/font cache (player teardown) */
void assr_glyph_cache_drop(void);
void assr_glyph_cache_drop(void)
{
    gc_reset();
    for (int i = 0; i < g_wf_n; i++) DeleteObject(g_wf[i].f);
    g_wf_n = 0;
    /* release the embedded-font handles + their byte copies
     * with the same lifetime (teardown only -- process-wide) */
    for (int i = 0; i < g_fm_n; i++) {
        RemoveFontMemResourceEx(g_fm[i].h);
        free(g_fm[i].cp);
    }
    g_fm_n = 0;
}
#endif /* ASSR_HOST */

/* ==========================================================================
 * 5. layout
 * ========================================================================== */

typedef struct {
    int u0, u1;             /* unit index range [u0, u1) */
    double width;           /* frame px */
    double asc, desc;       /* frame px (max across units) */
    int align;              /* the alignment live at the line start */
    double base_y;          /* baseline (frame px, set by the placer) */
    double x0;              /* line left edge (frame px) */
} assr_line_t;

typedef struct {
    assr_line_t *l;
    int n;
    double sx, sy;          /* script -> frame scale */
    double anchor_x, anchor_y;
    int align;
} assr_layout_t;

/* per-unit resolved render info (frame space) */
typedef struct {
    double adv;             /* advance (scaled) */
    int gw, gh;             /* glyph coverage size (unscaled, provider) */
    double gox, goy;        /* provider origin (unscaled) */
    const uint8_t *cov;     /* provider coverage (borrowed) */
    int asc, desc;          /* font metrics at this size */
    double fs;              /* resolved font height, frame px */
    uint64_t gsrc;          /* glyph identity for the warp
                             * cache (face+size+flags hash; the
                             * codepoint rides as the pair's k1) */
} assr_umeas_t;

/* measure every unit (fetches glyph coverage) */
static void measure_units(const assr_unit_t *u, int n, const double *sx,
                          const double *sy, assr_umeas_t *m)
{
    for (int i = 0; i < n; i++) {
        if (u[i].kind == UK_BREAK || u[i].kind == UK_SOFT) continue;
        if (u[i].kind == UK_DRAW) {
            /* the drawing bbox becomes the "glyph" at layout time --
             * measured by scanning the command text.
 * EXACT SCAN. The old cheap scan kept only the
             * first 8 numbers of each command run (vals[8], 'if (nv <
             * 8)'), so any contour whose 'b' run carried more than 8
             * numbers -- the ED heart, 6 numbers per segment x dozens
             * of segments -- had its bbox computed from the first
             * 1.3 segments only: the heart measured 828x165 instead
             * of 871x178, and every an5-centered multi-segment drawing
             * anchored +21.5/+6.5 px off spec (the 1343/1350s ED box
             * cluster's 32px extent miss).  The paint side
             * (drawing_points) always had the true bbox; layout and
             * paint disagreed.  Now both sides accumulate ALL pairs
             * straight into min/max -- no buffer, no cap, identical
             * by construction to drawing_points' control-point bbox. */
            double minx = 1e30, miny = 1e30, maxx = -1e30, maxy = -1e30;
            const char *q = u[i].draw_text;
            double px = 0, py = 0;   /* the pair being read */
            int nhalf = 0;           /* 0: expecting x, 1: expecting y */
            int have = 0;
            while (q && *q) {
                char c = *q;
                if (c == ' ' || c == '\t' || c == '\r' || c == '\n') {
                    q++;
                    continue;
                }
                if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z')) {
                    /* a letter ends any complete pair; pairs always
                     * end at a letter or at end-of-string because the
                     * numbers are space-separated (the separator branch
                     * below never splits a number) */
                    q++;
                    nhalf = 0;
                    continue;
                }
                char *end = NULL;
                double d = strtod(q, &end);
                if (end == q) { q++; nhalf = 0; continue; }
                q = end;
                if (nhalf == 0) { px = d; nhalf = 1; }
                else {
                    py = d; nhalf = 0;
                    if (px < minx) minx = px;
                    if (px > maxx) maxx = px;
                    if (py < miny) miny = py;
                    if (py > maxy) maxy = py;
                    have = 1;
                }
            }
            (void)have;
            if (minx > maxx) { minx = miny = maxx = maxy = 0; }
            /* the SAME 2^(scale-1) rule as drawing_points (\p1 keeps
             * raw values) */
            double div = (double)(1 << (u[i].draw_scale > 1
                                        ? u[i].draw_scale - 1 : 0));
            /* the layout box carries the unit's EFFECTIVE
             * fscx/fscy (frx/fry compression included) -- a \fscx7.2
             * drawing occupies 7.2x its path box in the line, and the
             * paint fills it at that same effective scale, so the
             * anchor/wrap math sees the true on-screen size.  The
 * box was path-scale: scaled drawings anchored
             * wrong and wrapped at phantom widths. */
            double ex = u[i].st.fscx / 100.0;
            double ey = u[i].st.fscy / 100.0;
            if (u[i].st.fry)
                ex *= cos(u[i].st.fry * 3.14159265358979 / 180);
            if (u[i].st.frx)
                ey *= cos(u[i].st.frx * 3.14159265358979 / 180);
            if (ex < 0.01) ex = 0.01;
            if (ey < 0.01) ey = 0.01;
            m[i].gw = (int)(((maxx - minx) / div) * (*sx) * ex + 1.0);
            m[i].gh = (int)(((maxy - miny) / div) * (*sy) * ey + 1.0);
            if (m[i].gw < 1) m[i].gw = 1;
            if (m[i].gh < 1) m[i].gh = 1;
            m[i].gox = 0;
            m[i].gox = minx / div * (*sx) * ex;
            /* the ink sits above the baseline; \pbo pushes it down.
 * F23: THE RAW-COORDINATE PLACEMENT. The
             * reference treats a drawing as a glyph whose ink starts
             * at (minx, miny) in the path's own space: negative miny
             * is a DESCENDER (ink sits |miny| above the normalized
             * box bottom), positive minx shifts ink right.  L-flag
             * probes (path y 0..150 vs -60..90 under \an2/\an5/\an7
             * at \pos(960,540)): the reference is exactly the old
             * engine placement shifted by (-minx*sx, |miny|*sy up).
             * That is the YAI sign-background class: sr1 (\an7
             * \pos(0,0), path x 834 y 345) rendered ink at the
             * screen corner instead of +345; sr2box (miny -46.78)
             * sat 46px low and covered the sign text.  The paint side
             * (drawing_points, F23 note at the *goy site) applies the
             * SAME offsets to the rasterized entry -- layout and
             * paint must agree. */
            m[i].goy = -(double)m[i].gh
                       + miny / div * (*sy) * ey
                       + (double)u[i].draw_pbo * (*sy) * ey;
            m[i].adv = (double)m[i].gw;
            m[i].cov = NULL;
            m[i].asc = m[i].gh;
            m[i].desc = 0;   /* F23: the lift is inside [goy, goy+gh);
                                no extra descender box (an2 double-applied
                                it: 2x |miny| off) */
            m[i].fs = 0;
            continue;
        }
        /* CELL-TRUE REQUEST. The measured reference rule
         * (fill-only ladder, both faces pinned, oracle vs engine):
         * libass/VSFilter draw the style Fontsize as the CHARACTER
         * CELL height -- effective em = fs/cell_ratio (Liberation
         * 0.896xfs, DejaVu 0.860xfs, matching each face's
         * upem/(asc+|desc|)).  GDI maps that to a POSITIVE height
         * request: CreateFont(+h) realizes CELL h -- on Windows by
         * documented semantics, on wine by direct measurement
         * (ratioprobe4: +48 -> tmHeight 48 on both faces; the OLD
         * -h form realizes EM h on wine, +11.7%/+16.4% ink
         * -- the six-round "text is still too big").  The request
         * now goes out positive; wf_cell_ratio and every ratio
         * correction are retired (they existed to undo the -h em
         * semantics and can only double-correct here).
         * The cell height also fixes the LAYOUT metrics for free:
         * asc+desc == the cell, so the line box the anchor math
         * uses matches the reference's placement. */
        int h = (int)(u[i].st.fs * (*sy) + 0.5);
        if (h < 1) h = 1;
        if (h > 512) h = 512;
        assr_gimg_t gi;
        assr_fmet_t fm;
        assr_glyph_get(u[i].st.fn, h, u[i].st.bold, u[i].st.italic,
                       u[i].ch, &gi, &fm);
        m[i].adv = (double)gi.adv * (u[i].st.fscx / 100.0);
        m[i].gw = gi.bw; m[i].gh = gi.bh;
        m[i].gox = gi.ox; m[i].goy = gi.oy;
        m[i].cov = gi.cov;
        /* THE SCALED LINE BOX. m.asc/m.desc feed the
         * LINE metrics (L.asc/L.desc -> base_y) and nothing else; the
         * glyph itself is scaled by sf_y in the warp AROUND THE
         * BASELINE.  With unscaled asc/desc the baseline stayed put
         * while the ink grew upward: an an5 \fscy150 probe centered at
         * y526 vs the oracle's 536 (\fscy50: 550 vs 538) -- every
         * \t-pop grew UP off its anchor (the ED syllable pops sat
         * ~25px high, band ink +3.4k over the oracle at the 1345400
         * retire boundary).  libass scales the LINE BOX around the
         * anchor: asc_eff/desc_eff = font metrics x effective fscy
         * (frx compression included, the same fold measure_units
 * applies to drawings since). The warp then scales
         * the glyph around the baseline the box placed, and the ink
         * stays centered on the anchor to the same few px the
         * unscaled case already sits off (cell-vs-ink asymmetry,
         * measured: 532.5 computed vs 536 oracle at fscy150 -- the
         * plain probe's own 537-vs-540 residual, no new error). */
        {
            double aey = u[i].st.fscy / 100.0;
            if (u[i].st.frx)
                aey *= cos(u[i].st.frx * 3.14159265358979 / 180);
            if (aey < 0.01) aey = 0.01;
            m[i].asc = (double)fm.asc * aey;
            m[i].desc = (double)fm.desc * aey;
        }
        m[i].fs = (double)h;
        /* the glyph identity for the warp cache now mixes
         * the FNV face hash INTO the multiply chain instead of a
         * plain XOR: the old form collided across (face,size)
         * pairs -- fnv(fnA) ^ (h1*K) == fnv(fnB) ^ (h2*K) has real
         * solutions, and a collision serves one glyph's warped
         * bitmap under another glyph's key (wrong ink, wrong
         * placement).  The mix below is the standard
         * hash-combine; equal inputs still collide only on true
         * 64-bit FNV collisions. */
        {
            uint64_t gs = 1469598103934665603ULL;
            uint64_t fh = assr_fnv64(u[i].st.fn);
            gs ^= fh;
            gs *= 1099511628211ULL;
            gs ^= (uint64_t)(unsigned)h * 0x9E3779B97F4A7C15ULL;
            gs *= 1099511628211ULL;
            gs ^= (uint64_t)(u[i].st.bold ? 1 : 0);
            gs *= 1099511628211ULL;
            gs ^= (uint64_t)(u[i].st.italic ? 1 : 0);
            m[i].gsrc = gs;
        }
    }
}

/* break units into lines (hard breaks + wrap style) */
static int layout_lines(assr_unit_t *u, int n, const assr_umeas_t *m,
                        double max_w, int wrap_style, double sx,
                        assr_line_t **out_l)
{
    int cap = 16, nl = 0;
    assr_line_t *L = (assr_line_t *)malloc(sizeof(assr_line_t) * cap);
    if (!L) { *out_l = NULL; return 0; }
    int i = 0;
    while (i < n) {
        /* start a line: skip leading hard/soft breaks */
        while (i < n && (u[i].kind == UK_BREAK || u[i].kind == UK_SOFT)) i++;
        if (i >= n) break;
        int start = i;
        double w = 0;
        int last_space = -1;
        int end = i;
        while (i < n) {
            if (u[i].kind == UK_BREAK) break;         /* hard stop */
            if (u[i].kind == UK_SOFT) {
                if (wrap_style == 2) {
                    /* no-wrap style: \n is a full break */
                    break;
                }
                if (wrap_style == 1) {
                    /* end-of-line style: \n is ignored */
                    i++;
                    continue;
                }
                /* a preferred break point */
                last_space = i;
                i++;
                continue;
            }
            w += m[i].adv + u[i].st.fsp * sx;
            if (w > max_w && i > start && last_space >= start) {
                break;                                /* wrap back */
            }
            if (w > max_w && i > start && last_space < start) {
                /* no break point: hard cut (long word)
 * ( last_space<start, not !last_space -- the
                 * 0 sentinel collided with unit index 0 being a
                 * space, hard-cutting wrap-0 lines early) */
                break;
            }
            end = i + 1;
            /* remember the last real space for wrapping */
            if (u[i].kind == UK_CHAR && u[i].ch == L' ') {
                last_space = i;
            }
            i++;
        }
        if (end <= start) end = start + 1;
        if (nl >= cap) {
            cap *= 2;
            assr_line_t *nl2 = (assr_line_t *)realloc(
                L, sizeof(assr_line_t) * cap);
            if (!nl2) break;
            L = nl2;
        }
        memset(&L[nl], 0, sizeof L[nl]);
        L[nl].u0 = start;
        if (wrap_style == 0 || wrap_style == 3) {
            /* smart wrap: break at the last space that fit (greedy);
             * the balance pass runs after all lines exist */
            if (i < n && u[i].kind != UK_BREAK && last_space >= start) {
                L[nl].u1 = last_space;
                i = last_space + 1;
            } else {
                L[nl].u1 = end;
                if (i < n && u[i].kind == UK_BREAK) i++;
            }
        } else if (wrap_style == 2) {
            L[nl].u1 = i < n && u[i].kind == UK_BREAK ? i : end;
            if (i < n && u[i].kind == UK_BREAK) i++;
        } else {
            /* wrap 1: end-of-line wrap -- only \N breaks (the line
             * may overflow; that is the style's documented meaning) */
            L[nl].u1 = end;
            if (i < n && u[i].kind == UK_BREAK) i++;
        }
        /* line metrics */
        double w2 = 0, asc = 0, desc = 0;
        for (int k = L[nl].u0; k < L[nl].u1; k++) {
            if (u[k].kind == UK_BREAK || u[k].kind == UK_SOFT) continue;
            w2 += m[k].adv;
            if (k + 1 < L[nl].u1) w2 += u[k].st.fsp * sx;
            if (m[k].asc > asc) asc = m[k].asc;
            if (m[k].desc > desc) desc = m[k].desc;
        }
        L[nl].width = w2;
        L[nl].asc = asc > 0 ? asc : 1;
        L[nl].desc = desc;
        L[nl].align = 0;
        nl++;
    }
    *out_l = L;
    return nl;
}

/* ==========================================================================
 * 6. raster primitives
 * ========================================================================== */

/* bilinear sample of a coverage bitmap (returns 0 outside) */
static double cov_sample(const uint8_t *cov, int w, int h, double x, double y)
{
    if (!cov || w <= 0 || h <= 0) return 0;
    if (x < 0 || y < 0 || x >= w - 1 || y >= h - 1) {
        /* edge clamp for the half-open box */
        int xi = (int)x, yi = (int)y;
        if (xi < 0 || yi < 0 || xi >= w || yi >= h) return 0;
        return cov[yi * w + xi];
    }
    /* NON-FINITE COORDINATES (the YAIAPO S1E5 ED crash).
     * A degenerate warp matrix (fscx*fscy == 0, e.g. the ED karaoke's
     * inline \fscx0\fscy0 before its first \t window opens) makes
     * idet = 1/0 = inf, every minv product NaN; NaN compares false
     * against BOTH the outer range check and this return-0 path, and
     * (int)NaN is INT_MIN -- cov[INT_MIN*w + x0] page-faulted at
     * 0xFFFF.. on the rig (t=1364770ms, 84s before EOF, ~13650 clean
     * renders in).  Reject non-finite before any cast; the unit is
     * skipped upstream via the degenerate-det guard. */
    if (!(x > -1e9 && x < 1e9 && y > -1e9 && y < 1e9)) return 0;
    int x0 = (int)x, y0 = (int)y;
    double fx = x - x0, fy = y - y0;
    double a = cov[y0 * w + x0];
    double b = cov[y0 * w + x0 + 1];
    double c = cov[(y0 + 1) * w + x0];
    double d = cov[(y0 + 1) * w + x0 + 1];
    return (a * (1 - fx) + b * fx) * (1 - fy)
         + (c * (1 - fx) + d * fx) * fy;
}

/* affine warp of a coverage bitmap.
 * fwd[0..5]: forward 2x3 (px = fwd0*x + fwd1*y + fwd2 ...).
 * minv[0..5]: the inverse.  Returns a freshly allocated dest bitmap
 * whose top-left is at (*ox, *oy) in the forward space. */
/* FORWARD-DIFFERENCE AFFINE WARP (any scale/shear,
 * no perspective).  The general loop rebuilt the source coords from
 * minv per pixel (6 mults + adds); along a dest row the source
 * point advances by a CONSTANT -- precompute the row start +
 * increments once, then 2 adds per pixel drive the bilinear taps.
 * (The first draft froze py at row 0: every dest row sampled the
 * same source row and rotated glyphs collapsed to slivers --
 * probe pdiv3[3] caught it at 0.20x width.) */
static void fwd_affine_fd(const uint8_t *cov, int w, int h,
                          const double fwd[6],
                          uint8_t *dst, int dw, int dh,
                          double ox, double oy)
{
    double a = fwd[0], b = fwd[1], c = fwd[3], d = fwd[4];
    double det = a * d - b * c;
    if (fabs(det) < 1e-12) return;
    double ia = d / det, ib = -b / det, ic = -c / det, id = a / det;
    for (int y = 0; y < dh; y++) {
        double px = -fwd[2] + 0.5;
        double py = (double)y + oy + 0.5 - fwd[5];
        double sx = ia * (px + ox) + ib * py;
        double sy = ic * (px + ox) + id * py;
        double dsx = ia, dsy = ic;
        uint8_t *drow = dst + (size_t)y * dw;
        for (int x = 0; x < dw; x++) {
            int x0 = (int)sx, y0 = (int)sy;
            if (x0 < 0 || y0 < 0 || x0 >= w - 1 || y0 >= h - 1) {
                drow[x] = 0;
            } else {
                double fx = sx - x0, fy = sy - y0;
                const uint8_t *r0 = cov + (size_t)y0 * w + x0;
                const uint8_t *r1 = r0 + w;
                double v = (r0[0] * (1 - fx) + r0[1] * fx) * (1 - fy)
                         + (r1[0] * (1 - fx) + r1[1] * fx) * fy;
                drow[x] = (uint8_t)(v > 255 ? 255 : v);
            }
            sx += dsx; sy += dsy;
        }
    }
}

/* the hoisted fractional-translation resample (the
 * draws fast path; see the caller note).  dst[x,y] = bilinear(cov,
 * x + sx, y + sy) with CONSTANT sx/sy -- two 1D weight pairs and a
 * 4-tap gather per pixel, no per-pixel matrix work. */
static void fwd_txy_path(const uint8_t *cov, int w, int h,
                         uint8_t *dst, int dw, int dh,
                         double *ox, double *oy, double tx, double ty)
{
    /* BIG-CANVAS SNAP. A fractional translation on a
     * LARGE drawing paid the 4-tap bilinear over 1.4M px (7.1ms);
     * sub-half-pixel drift on a big background shape is invisible.
     * Small canvases (glyphs, <= 512px) keep the exact bilinear. */
    if ((size_t)w * h > 512u * 512u) {
        int itx = (int)floor(tx + 0.5), ity = (int)floor(ty + 0.5);
        for (int y = 0; y < h && y < dh; y++)
            memcpy(dst + (size_t)y * dw, cov + (size_t)y * w,
                   (size_t)w);
        *ox = itx; *oy = ity;
        return;
    }
    double fx = tx - floor(tx), fy = ty - floor(ty);
    /* snap: the caller re-adds integer offsets; keep *ox/*oy as the
     * floored translation and carry the fractions in the taps */
    *ox = floor(tx);
    *oy = floor(ty);
    int x0 = (int)fx, y0 = (int)fy;   /* 0 or 1: sample base shift */
    (void)x0; (void)y0;
    for (int y = 0; y < dh; y++) {
        /* source row for dest row y: sy = y + fy */
        int syc = (int)(y + fy);
        double wy = y + fy - syc;
        const uint8_t *r0 = (syc >= 0 && syc < h)
                          ? cov + (size_t)syc * w : NULL;
        const uint8_t *r1 = (syc + 1 >= 0 && syc + 1 < h)
                          ? cov + (size_t)(syc + 1) * w : NULL;
        uint8_t *out = dst + (size_t)y * dw;
        for (int x = 0; x < dw; x++) {
            int sxc = (int)(x + fx);
            double wx = x + fx - sxc;
            double a = (r0 && sxc >= 0 && sxc < w) ? r0[sxc] : 0;
            double b = (r0 && sxc + 1 >= 0 && sxc + 1 < w)
                     ? r0[sxc + 1] : 0;
            double c = (r1 && sxc >= 0 && sxc < w) ? r1[sxc] : 0;
            double d = (r1 && sxc + 1 >= 0 && sxc + 1 < w)
                     ? r1[sxc + 1] : 0;
            double v = (a * (1 - wx) + b * wx) * (1 - wy)
                     + (c * (1 - wx) + d * wx) * wy;
            out[x] = (uint8_t)(v > 255 ? 255 : v);
        }
    }
}

static uint8_t *warp_cov_impl(const uint8_t *cov, int w, int h,
                         const double minv[6], const double fwd[6],
                         int *ow, int *oh, double *ox, double *oy);

/* the per-warp perspective row (see warp_cov_impl's
 * projective pass-through note) + the projection ORG in destination
 * space (the divide acts on (dst - org): conjugating the org-relative
 * divide through the rotation leaves the org fixed). */
static double g_wp_pdiv[2] = { 0.0, 0.0 };
static double g_wp_porg[2] = { 0.0, 0.0 };
/* the residual perspective row's ANCHOR (the divided
 * glyph center C).  The exact residual map is
 *   dst = org + (D - org) / (1 + pd . (D - C))
 * -- the DIVIDE anchors at org (points pull toward the vanishing
 * point along (D-org), not toward C), while the ROW measures the
 * denominator from C (first-order expansion about the glyph center;
 * see the derivation at the arm site). The form divided
 * about org with an org-measured row -- a double-division of the
 * center; the draft center/center form pulled shifts along
 * (D-C) instead of (D-org) and lost the far-glyph stretch (77px vs
 * the measured 50px affine-only). */
static double g_wp_pcen[2] = { 0.0, 0.0 };

static uint8_t *warp_cov(const uint8_t *cov, int w, int h,
                         const double minv[6], const double fwd[6],
                         int *ow, int *oh, double *ox, double *oy)
{
    double wt0 = assr_now_ms();
    uint8_t *wr = warp_cov_impl(cov, w, h, minv, fwd, ow, oh, ox, oy);
    double wdt = assr_now_ms() - wt0;
    g_rp_warp += wdt;
    if (getenv("BRAN_WARPDBG")) {
        static int wdn;
        if (wdn++ < 4000)
            fprintf(stderr,
                "WARPDBG[%d] %.2fms src=%dx%d dst=%dx%d "
                "fwd=(%.3f,%.3f,%.1f,%.3f,%.3f,%.1f)\n",
                wdn, wdt, w, h, *ow, *oh,
                fwd[0], fwd[1], fwd[2], fwd[3], fwd[4], fwd[5]);
    }
    return wr;
}

static uint8_t *warp_cov_impl(const uint8_t *cov, int w, int h,
                         const double minv[6], const double fwd[6],
                         int *ow, int *oh, double *ox, double *oy)
{
    /* PROJECTIVE PASS-THROUGH. The caller may
     * pass a per-glyph perspective row via the static pdiv pair
     * (set by the raster loop right before the warp, consumed and
     * cleared here).  pdiv[0]/pdiv[1] are the destination-space
     * denominator coefficients (dst_w = 1 + pd0*X + pd1*Y): the
     * affine minv result is divided by dst_w per pixel, and the
     * forward hull corners likewise.  Zero = pure affine, every
 * pre- path unchanged. Single-threaded worker contract,
     * same as the g_wf/g_wp globals. */
    double pd0 = g_wp_pdiv[0], pd1 = g_wp_pdiv[1];
    double pox = g_wp_porg[0], poy = g_wp_porg[1];
    double pcx = g_wp_pcen[0], pcy = g_wp_pcen[1];
    g_wp_pdiv[0] = g_wp_pdiv[1] = 0.0;
    double xs[4], ys[4];
    for (int k = 0; k < 4; k++) {
        double px = (k & 1) ? (double)w : 0.0;
        double py = (k & 2) ? (double)h : 0.0;
        double fx = fwd[0] * px + fwd[1] * py + fwd[2];
        double fy = fwd[3] * px + fwd[4] * py + fwd[5];
        if (pd0 || pd1) {
            /* dst = org + (D - org)/(1 + pd.(D - C)) */
            double lam = pd0 * (fx - pcx) + pd1 * (fy - pcy);
            if (lam > 0.9) lam = 0.9;
            if (lam < -0.9) lam = -0.9;
            double iw = 1.0 / (1.0 - lam);
            fx = pox + (fx - pox) * iw;
            fy = poy + (fy - poy) * iw;
        }
        xs[k] = fx; ys[k] = fy;
    }
    double minx = 1e30, maxx = -1e30, miny = 1e30, maxy = -1e30;
    for (int k = 0; k < 4; k++) {
        if (xs[k] < minx) minx = xs[k];
        if (xs[k] > maxx) maxx = xs[k];
        if (ys[k] < miny) miny = ys[k];
        if (ys[k] > maxy) maxy = ys[k];
    }
    /* a non-finite forward transform must not reach the
     * size computation -- NaN survives the dw/dh clamp below (both
     * comparisons false) and (int)NaN is INT_MIN, so dw/dh run wild
     * (the YAIAPO degenerate-det crash class; callers now skip the
     * unit, this guard covers any other NaN source). */
    if (!(minx > -1e30 && minx < 1e30) || !(maxx > -1e30 && maxx < 1e30) ||
        !(miny > -1e30 && miny < 1e30) || !(maxy > -1e30 && maxy < 1e30)) {
        *ow = *oh = 0; *ox = *oy = 0;
        return NULL;
    }
    int dw = (int)floor(maxx) - (int)ceil(minx) + 2;
    int dh = (int)floor(maxy) - (int)ceil(miny) + 2;
    if (dw < 1 || dh < 1 || dw > 8192 || dh > 8192) {
        *ow = *oh = 0; *ox = *oy = 0;
        return NULL;
    }
    uint8_t *dst = (uint8_t *)calloc((size_t)dw * dh, 1);
    if (!dst) { *ow = *oh = 0; *ox = *oy = 0; return NULL; }
    *ox = ceil(minx); *oy = ceil(miny);
    /* F30b: INTEGER-TRANSLATION FAST PATH. When the affine
     * is a pure translation by INTEGERS (identity L, int tx/ty -- the
     * unrotated, unscaled, pen-aligned glyph: the common dialogue
     * case), the resample loop below degenerates to a copy -- but the
     * fractional half of that class (pen at a fractional frame
     * position) was resampling EVERY glyph edge bilinearly, halving
     * edge contrast and fattening the AA skirt from the reference's
     * 1-partial ramp to 2 (solo_fill census: engine flanks dominated
     * by (74,202)/(85,216) 2-tuples -- exactly a [140,255] ramp
     * bilinear-shifted by ~0.5 -- vs the oracle's 1-tuples (72)/(167)
     * /(139)).  The reference rasterizes glyph ink AT the pen's
     * integer device position (no subpixel glyph placement in the
     * default render mode), so its edges keep full contrast.  Parity:
     * SNAP the translation to integers for the identity-L class
     * (rotations/scales keep the true resample; a snapped translation
     * moves ink at most 0.5px, sub-visual, and KILLS the diffuse
     * skirt).  This also makes the warped bytes a pure function of
     * (cov, round(tx), round(ty)) so the wp cache hits regardless of
     * the pen's subpixel phase. */
    if (fabs(fwd[0] - 1.0) < 1e-9 && fabs(fwd[1]) < 1e-9
        && fabs(fwd[3]) < 1e-9 && fabs(fwd[4] - 1.0) < 1e-9
        && pd0 == 0.0 && pd1 == 0.0) {   /* no perspective */
        /* identity L: dest is exactly w x h (dw/dh above already
         * computed w+1/h+1 worst-case; the copy fills w x h) */
        for (int y = 0; y < h && y < dh; y++)
            memcpy(dst + (size_t)y * dw, cov + (size_t)y * w,
                   (size_t)w);
        *ox = floor(fwd[2] + 0.5);
        *oy = floor(fwd[5] + 0.5);
        *ow = dw; *oh = dh;
        return dst;
    }
    /* THE FRACTIONAL-TRANSLATION FAST PATH (the draws
     * grind).  A pure translation with a fractional pen (the sign's
     * phone body: \pos(1674.9,1761.6) + \p1, no \t, no rotation)
     * fell into the general per-pixel loop: 6 minv mults + a divide
     * + cov_sample per pixel over a clip-clamped ~800x600 box =
     * 15.4ms of warp for ONE drawing (measured, BRAN_PASSPROF on the
     * 22:05.84 sign).  For an axis-aligned L the resample SEPARATES:
     * sx = fwd[2] - *ox (constant), sy = fwd[5] - *oy: the bilinear
     * taps are the same four neighbors for every pixel of the row,
     * only the two fractional weights vary per AXIS, not per pixel.
     * Hoist them: per row one fy pair, per column one fx pair. */
    if (fabs(fwd[0] - 1.0) < 1e-9 && fabs(fwd[1]) < 1e-9
        && fabs(fwd[3]) < 1e-9 && fabs(fwd[4] - 1.0) < 1e-9
        && (pd0 || pd1)) {
        /* perspective row armed but the affine is a translation:
         * the row's spatial variation over the glyph box is
         * sub-visual when |pd| * diag < 0.5px -- the general loop's
         * per-pixel divide buys nothing.  Quantize the row's TOTAL
         * effect; below threshold, snap to the row's value at the
         * box CENTER as a constant scale and take this path with
         * effective (sx, sy). */
        double diag = sqrt((double)dw * dw + (double)dh * dh);
        double pdm = fabs(pd0) + fabs(pd1);
        if (pdm * diag < 0.5) {
            double lam = pd0 * ((double)dw / 2 - (pcx - *ox))
                       + pd1 * ((double)dh / 2 - (pcy - *oy));
            double iw = 1.0 / (1.0 - lam);
            double ex = fwd[2] + (fwd[2] - pox) * (iw - 1.0);
            double ey = fwd[5] + (fwd[5] - poy) * (iw - 1.0);
            fwd_txy_path(cov, w, h, dst, dw, dh, ox, oy, ex, ey);
            *ow = dw; *oh = dh;
            return dst;
        }
    }
    if (fabs(fwd[0] - 1.0) < 1e-9 && fabs(fwd[1]) < 1e-9
        && fabs(fwd[3]) < 1e-9 && fabs(fwd[4] - 1.0) < 1e-9
        && pd0 == 0.0 && pd1 == 0.0) {
        fwd_txy_path(cov, w, h, dst, dw, dh, ox, oy,
                     fwd[2], fwd[5]);
        *ow = dw; *oh = dh;
        return dst;
    }
    if (pd0 == 0.0 && pd1 == 0.0) {
        /* the affine forward-difference form (see its note) */
        fwd_affine_fd(cov, w, h, fwd, dst, dw, dh, *ox, *oy);
        *ow = dw; *oh = dh;
        return dst;
    }
    for (int y = 0; y < dh; y++)
        for (int x = 0; x < dw; x++) {
            double dx = x + *ox + 0.5, dy = y + *oy + 0.5;
            if (pd0 || pd1) {
                /* invert the residual divide. Forward (the
                 * hull corner note): in org-relative vectors, with
                 * m = dst - org, u = D - org, c = C - org:
                 *   m = u / (1 - pd.(u - c))
                 *   -> m*(1 - pd.u + pd.c) = u
                 *   -> u = m*(1 + pd.c) / (1 + pd.m)     [exact]
                 * The hull pass above applies the forward form; this
                 * is its exact inverse. */
                double pm = pd0 * (dx - pox) + pd1 * (dy - poy);
                double pc = pd0 * (pcx - pox) + pd1 * (pcy - poy);
                double iw = (1.0 + pc) / (1.0 + pm);
                dx = pox + (dx - pox) * iw;
                dy = poy + (dy - poy) * iw;
                double sx = minv[0] * dx + minv[1] * dy + minv[2];
                double sy = minv[3] * dx + minv[4] * dy + minv[5];
                double v = cov_sample(cov, w, h, sx - 0.5, sy - 0.5);
                dst[y * dw + x] = (uint8_t)(v > 255 ? 255 : v);
            } else {
                double sx = minv[0] * dx + minv[1] * dy + minv[2];
                double sy = minv[3] * dx + minv[4] * dy + minv[5];
                double v = cov_sample(cov, w, h, sx - 0.5, sy - 0.5);
                dst[y * dw + x] = (uint8_t)(v > 255 ? 255 : v);
            }
        }
    *ow = dw; *oh = dh;
    return dst;
}

/* exact Euclidean distance transform (the classic public
 * two-pass 1D squared-distance composition, Felzenszwalb &
 * Huttenlocher's "Distance Transforms of Sampled Functions" envelope
 * method, 2004 -- a textbook algorithm, no renderer source involved).
 * dt2[p] = squared distance from p to the nearest ink (cov >= 128).
 * Returns a float grid w*h, or NULL.  "Infinity" is a finite 1e12:
 * large enough to never win a real minimum, small enough that the
 * envelope arithmetic (f[q] + q^2 - f[v] - v^2) stays in float range
 * without catastrophic cancellation. */
#define ASSR_EDT_INF 1e12f

static void dt1d(const float *f, int n, float *d, int *v, float *z)
{
    int k = 0;
    v[0] = 0;
    z[0] = -1e30f;
    z[1] = 1e30f;
    for (int q = 1; q < n; q++) {
        float fq = f[q];
        float s = 0;
        for (;;) {
            float pi = (float)v[k];
            float fv = f[v[k]];
            s = (fq + (float)q * (float)q - fv - pi * pi)
                / (2.0f * ((float)q - pi));
            if (k > 0 && s <= z[k]) { k--; continue; }
            break;
        }
        k++;
        v[k] = q;
        z[k] = s;
        z[k + 1] = 1e30f;
    }
    int j = 0;
    for (int q = 0; q < n; q++) {
        while (z[j + 1] < (float)q) j++;
        float dx = (float)q - (float)v[j];
        d[q] = f[v[j]] + dx * dx;
    }
}

static float *edt_to_ink_impl(const uint8_t *cov, int w, int h);

static float *edt_to_ink(const uint8_t *cov, int w, int h)
{
    double e0 = assr_now_ms();
    float *r = edt_to_ink_impl(cov, w, h);
    g_rp_edt += assr_now_ms() - e0;
    return r;
}

static float *edt_to_ink_impl(const uint8_t *cov, int w, int h)
{
    if (!cov || w <= 0 || h <= 0 || w > 8192 || h > 8192) return NULL;
    size_t sz = (size_t)w * h;
    float *d = (float *)malloc(sizeof(float) * sz);
    int nmax = (w > h ? w : h) + 2;
    int *v = (int *)malloc(sizeof(int) * (size_t)nmax);
    float *z = (float *)malloc(sizeof(float) * (size_t)nmax);
    float *lin = (float *)malloc(sizeof(float) * (size_t)nmax);
    float *lout = (float *)malloc(sizeof(float) * (size_t)nmax);
    if (!d || !v || !z || !lin || !lout) {
        free(d); free(v); free(z); free(lin); free(lout);
        return NULL;
    }
    /* seed: 0 at ink, INF elsewhere */
    for (size_t i = 0; i < sz; i++)
        d[i] = (cov[i] >= 128) ? 0.0f : ASSR_EDT_INF;
    /* pass 1: 1D DT down each column (strided gather/scatter) */
    for (int x = 0; x < w; x++) {
        for (int y = 0; y < h; y++)
            lin[y] = d[(size_t)y * w + x];
        dt1d(lin, h, lout, v, z);
        for (int y = 0; y < h; y++)
            d[(size_t)y * w + x] = lout[y];
    }
    /* pass 2: 1D DT along each row (contiguous) */
    for (int y = 0; y < h; y++) {
        float *row = d + (size_t)y * w;
        memcpy(lin, row, sizeof(float) * (size_t)w);
        dt1d(lin, w, lout, v, z);
        memcpy(row, lout, sizeof(float) * (size_t)w);
    }
    free(v);
    free(z);
    free(lin);
    free(lout);
    return d;
}

/* disc dilation through the exact EDT. The rim
 * sampling (12/24/40 angles) scalloped at bord >= 4 and dropped
 * tangent strokes (a stem exactly r away is seen only at one angle,
 * which the discrete rim misses -> broken outline rings).  The EDT
 * gives the true distance to the 50%-coverage contour; the output
 * carries a 1px AA rim at r like the reference renderer's outlines.
 * *opad receives the border pad (all sides). */
static uint8_t *dilate_cov(const uint8_t *cov, int w, int h, double r,
                           int *ow, int *oh, int *opad)
{
    double dc0 = assr_now_ms();
    int pad = (int)ceil(r) + 1;
    g_dil_calls++;   /* dilate census */
    g_dil_n += 1.0;
        *opad = pad;
    if (!cov || w <= 0 || h <= 0) {
        *ow = *oh = 0;
        return NULL;
    }
    if (r <= 0.05) {
        *ow = w; *oh = h;
        uint8_t *cp = (uint8_t *)malloc((size_t)w * h);
        if (cp) memcpy(cp, cov, (size_t)w * h);
        return cp;
    }
    int dw = w + 2 * pad, dh = h + 2 * pad;
    if (dw > 8192 || dh > 8192) { *ow = *oh = 0; return NULL; }
    /* binary seed on the PADDED grid, then the exact EDT */
    double sdb = assr_now_ms();
    uint8_t *seed = (uint8_t *)calloc((size_t)dw * dh, 1);
    if (!seed) { *ow = *oh = 0; return NULL; }
    for (int y = 0; y < h; y++)
        memcpy(seed + (size_t)(y + pad) * dw + pad, cov + (size_t)y * w, (size_t)w);
    g_rp_dseed += assr_now_ms() - sdb;
    /* seed at cov >= 32 (the AA skirt's BULK). 
     * moved the seed from 128 down to 1 to widen the outline over
     * the "full AA skirt" -- measured against the 1x raster whose
 * skirt was 1px of high values. The sharpened 4x raster
     * carries a faint tail (values 1..30) at the skirt's outer edge;
     * seeding the EDT there paints a ~1px FAINt halo ring around
     * every outlined stroke (raw profile: stray 4s/64s where the
     * reference is clean 0; thr-128 ink 0.84x with thr-1 parity
     * 0.98x -- soft-fat edges, the "bloated" read).  Seeding at 32
     * keeps the skirt's bulk (the outline still covers the visible
     * edge) and drops the halo; combined with the r+0.25 radius the
     * bord ladder holds ink64 parity 0.95-0.97 at every width. */
    for (size_t i = 0; i < (size_t)dw * dh; i++)
        seed[i] = seed[i] >= 32 ? 255 : 0;
    double edb = assr_now_ms();
    float *dt2 = edt_to_ink(seed, dw, dh);
    free(seed);
    g_rp_edtrun += assr_now_ms() - edb;
    double thb = assr_now_ms();
    if (!dt2) { *ow = *oh = 0; return NULL; }
    uint8_t *dst = (uint8_t *)malloc((size_t)dw * dh);
    if (!dst) { free(dt2); *ow = *oh = 0; return NULL; }
    for (int y = 0; y < dh; y++)
        for (int x = 0; x < dw; x++) {
            /* r + 0.25, the ANTIALIAS-STANDARD radius.
 * The probe that justified r+0.5 compared against
 * a cov>=128 seed; with the cov>=1 seed the +0.5
             * over-grows by another half skirt pixel per side: the
             * white-on-white stem probe measures our outline stroke
             * 4.4px vs the reference's 2.4px at bord2 (oracle ink
             * 4351px vs our 7738 on the same line -- outlined text
             * reads twice as fat: the chronic "subs look bloated /
             * bad" report).  r+0.25 is the standard pixel-center
             * circle rasterization (the +0.25 covers the distance
             * from cell edge to center) and matches the reference's
             * measured stroke widths within the AA ramp.  The e ramp
             * in (0,1) stays 1px. */
            float e = (float)r + 0.25f - (float)sqrt(dt2[(size_t)y * dw + x]);
            uint32_t v;
            if (e <= 0) v = 0;
            else if (e >= 1.0f) v = 255;
            else v = (uint32_t)(e * 255.0f + 0.5f);
            /* this layer is the SOLID dilate again. The
             * ring subtraction (outline = stroke minus glyph body,
             * probe-measured on the reference: a \1a&HFF& rect at
             * bord4 paints two 4px OUTSIDE rings, never the filled
             * 48x48) moved to the LAYER BUILD, where it applies
             * AFTER the blur: the reference's bord5\blur4 glow peaks
             * ~226 AT the contour and cuts to 0 hard inside, which
             * is blur(solid dilate) masked by the fill region --
             * subtracting before the blur halves the peak at the
             * contour (the gaussian averages against the interior's
             * zeros) and leaks ~10px of halo into the glyph body. */
            dst[(size_t)y * dw + x] = (uint8_t)v;
        }
    free(dt2);
    g_rp_dthr += assr_now_ms() - thb;
    *ow = dw; *oh = dh;
    return dst;
}

/* ANISOTROPIC dilation (\xbord/\ybord, the ED glow). The
 * reference's per-axis outline is an ellipse rx x ry.  Exact weighted
 * EDT: measure distance in a grid where an x-step costs 1 and a
 * y-step costs w = rx/ry, then threshold at rx: sqrt(dx^2 + (w*dy)^2)
 * <= rx is exactly the ellipse |dx/rx|^2 + |dy/ry|^2 <= 1.  The
 * Felzenszwalb separable pass composes axis contributions, so the
 * column pass runs with parabola spacing w instead of 1: implement
 * by scaling the column input/output by w^2 (distances in "x-units"),
 * which keeps dt1d's unit-spacing envelope valid on the scaled field.
 * Falls back to the isotropic path when rx == ry (the common case,
 * byte-identical behavior). */
static float *edt_to_ink_w_impl(const uint8_t *cov, int w, int h, double wy);

static float *edt_to_ink_w(const uint8_t *cov, int w, int h, double wy)
{
    double e0 = assr_now_ms();
    float *r = edt_to_ink_w_impl(cov, w, h, wy);
    g_rp_edtw += assr_now_ms() - e0;
    return r;
}

static float *edt_to_ink_w_impl(const uint8_t *cov, int w, int h, double wy)
{
    /* column distances scaled to x-units: (y-y')*wy */
    if (!cov || w <= 0 || h <= 0 || w > 8192 || h > 8192) return NULL;
    size_t sz = (size_t)w * h;
    float *d = (float *)malloc(sizeof(float) * sz);
    int nmax = (w > h ? w : h) + 2;
    int *v = (int *)malloc(sizeof(int) * (size_t)nmax);
    float *z = (float *)malloc(sizeof(float) * (size_t)nmax);
    float *lin = (float *)malloc(sizeof(float) * (size_t)nmax);
    float *lout = (float *)malloc(sizeof(float) * (size_t)nmax);
    if (!d || !v || !z || !lin || !lout) {
        free(d); free(v); free(z); free(lin); free(lout);
        return NULL;
    }
    float ws = (float)(wy * wy);
    for (size_t i = 0; i < sz; i++)
        d[i] = (cov[i] >= 128) ? 0.0f : ASSR_EDT_INF;
    /* pass 1: columns with weighted spacing.  dt1d's envelope assumes
     * unit parabola spacing; feeding f(y)=min over y0 of
     * ((y-y0)*wy)^2 + g(y0) is equal to wy^2 * min over y0 of
     * (y-y0)^2 + g(y0)/wy^2 -- so run dt1d on g/wy^2 and multiply the
     * result by wy^2.  INF must survive the scaling (it does: a large
     * finite sentinel, clamped below by the envelope). */
    for (int x = 0; x < w; x++) {
        for (int y = 0; y < h; y++) {
            float g = d[(size_t)y * w + x];
            lin[y] = g == ASSR_EDT_INF ? ASSR_EDT_INF : g / ws;
        }
        dt1d(lin, h, lout, v, z);
        for (int y = 0; y < h; y++) {
            float r = lout[y];
            d[(size_t)y * w + x] = (r >= ASSR_EDT_INF) ? ASSR_EDT_INF
                                                       : r * ws;
        }
    }
    /* pass 2: rows, unit spacing, combine with the column field --
     * the row pass takes d as the per-column seeds and produces the
     * true min over both axes (weighted). */
    for (int y = 0; y < h; y++) {
        float *row = d + (size_t)y * w;
        memcpy(lin, row, sizeof(float) * (size_t)w);
        dt1d(lin, w, lout, v, z);
        memcpy(row, lout, sizeof(float) * (size_t)w);
    }
    free(v); free(z); free(lin); free(lout);
    return d;
}

static uint8_t *dilate_cov_xy_impl(const uint8_t *cov, int w, int h,
                              double rx, double ry,
                              int *ow, int *oh, int *opad);

static uint8_t *dilate_cov_xy(const uint8_t *cov, int w, int h,
                              double rx, double ry,
                              int *ow, int *oh, int *opad)
{
    return dilate_cov_xy_impl(cov, w, h, rx, ry, ow, oh, opad);
}

static uint8_t *dilate_cov_xy_impl(const uint8_t *cov, int w, int h,
                              double rx, double ry,
                              int *ow, int *oh, int *opad)
{
    /* same contract as dilate_cov with an elliptical structuring
     * element rx (x semi-axis) x ry (y semi-axis). */
    if (rx <= 0.05 || fabs(rx - ry) < 0.01)
        return dilate_cov(cov, w, h, rx, ow, oh, opad);
    int pad = (int)ceil(rx > ry ? rx : ry) + 1;
    *opad = pad;
    if (!cov || w <= 0 || h <= 0) { *ow = *oh = 0; return NULL; }
    int dw = w + 2 * pad, dh = h + 2 * pad;
    if (dw > 8192 || dh > 8192) { *ow = *oh = 0; return NULL; }
    double xs0 = assr_now_ms();
    uint8_t *seed = (uint8_t *)calloc((size_t)dw * dh, 1);
    if (!seed) { *ow = *oh = 0; return NULL; }
    for (int y = 0; y < h; y++)
        memcpy(seed + (size_t)(y + pad) * dw + pad,
               cov + (size_t)y * w, (size_t)w);
    for (size_t i = 0; i < (size_t)dw * dh; i++)
        seed[i] = seed[i] >= 32 ? 255 : 0;   /* same seed rule as
 * dilate_cov */
    g_rp_xyseed += assr_now_ms() - xs0;
    float *dt2 = edt_to_ink_w(seed, dw, dh, rx / ry);
    free(seed);
    if (!dt2) { *ow = *oh = 0; return NULL; }
    uint8_t *dst = (uint8_t *)malloc((size_t)dw * dh);
    if (!dst) { free(dt2); *ow = *oh = 0; return NULL; }
    double xthr0 = assr_now_ms();
    for (int y = 0; y < dh; y++)
        for (int x = 0; x < dw; x++) {
            /* threshold in x-units: dist^2 <= rx^2 (the +0.25 AA
             * shoulder of the isotropic path, on the ellipse's x
             * semi-axis). */
            float e = (float)rx + 0.25f
                    - (float)sqrt(dt2[(size_t)y * dw + x]);
            uint32_t v;
            if (e <= 0) v = 0;
            else if (e >= 1.0f) v = 255;
            else v = (uint32_t)(e * 255.0f + 0.5f);
            dst[(size_t)y * dw + x] = (uint8_t)v;
        }
    free(dt2);
    g_rp_xythr += assr_now_ms() - xthr0;
    *ow = dw; *oh = dh;
    return dst;
}

/* one horizontal box pass (sliding window) */
static void box_h(uint8_t *dst, const uint8_t *src, int w, int h, int r)
{
    if (r <= 0) { memcpy(dst, src, (size_t)w * h); return; }
    /* F57c: DIVISION-FREE OUTPUT (with box_v's row-major
     * form below this is the second half of the sigma-83 prewarm
     * fix: the runtime divisor made every output px a u32 div --
     * 15M divisions for the 2254x2254 ornament, the bulk of its
     * 55.6ms).  Granlund-Montgomery: M = floor((2^32 + win - 1) /
     * win); for every acc < 2^31, (acc * M) >> 32 == acc / win
     * exactly.  acc here is a window sum of at most 2r+1 <= 441
     * bytes < 112,641 -- four orders under the bound.  Bytes are
     * identical to the old acc/win truncation. */
    uint32_t win = (uint32_t)(2 * r + 1);
    uint64_t M = ((uint64_t)1 << 32);
    M = (M + win - 1) / win;
    for (int y = 0; y < h; y++) {
        const uint8_t *s = src + (size_t)y * w;
        uint8_t *d = dst + (size_t)y * w;
        uint32_t acc = 0;
        for (int x = -r; x <= r; x++) {
            int xi = x < 0 ? 0 : (x >= w ? w - 1 : x);
            acc += s[xi];
        }
        for (int x = 0; x < w; x++) {
            d[x] = (uint8_t)((uint32_t)(((uint64_t)acc * M) >> 32));
            int xout = x - r; if (xout < 0) xout = 0;
            int xin = x + r + 1; if (xin >= w) xin = w - 1;
            acc += (uint32_t)s[xin] - (uint32_t)s[xout];
        }
    }
}

static void box_v(uint8_t *dst, const uint8_t *src, int w, int h, int r)
{
    if (r <= 0) { memcpy(dst, src, (size_t)w * h); return; }
    /* F57c: ROW-MAJOR VERTICAL BOX (the GREENFILE opening
     * prewarm: the \blur100 ornament renders a 2254x2254 canvas at
     * sigma 83 -> the 3-box path; the old x-outer/y-inner walk read
     * src STRIDED (one cache line per pixel), measured 103.6ms
     * native for one blur_cov call, 70% of the whole prewarm pass).
     * One u32 accumulator per column, updated one ROW at a time:
     * reads stay contiguous, the per-output truncation (acc/win) is
     * byte-identical -- only the access order changed. */
    uint32_t *acc = (uint32_t *)malloc(sizeof(uint32_t) * (size_t)w);
    if (!acc) { memcpy(dst, src, (size_t)w * h); return; }
    for (int x = 0; x < w; x++) {
        uint32_t a = 0;
        for (int y = -r; y <= r; y++) {
            int yi = y < 0 ? 0 : (y >= h ? h - 1 : y);
            a += src[(size_t)yi * w + x];
        }
        acc[x] = a;
    }
    uint32_t win = (uint32_t)(2 * r + 1);
    uint64_t M = ((uint64_t)1 << 32);
    M = (M + win - 1) / win;   /* F57c: exact division-free (see box_h) */
    for (int y = 0; y < h; y++) {
        uint8_t *row_out = dst + (size_t)y * w;
        int yin = y + r + 1; if (yin >= h) yin = h - 1;
        int yout = y - r; if (yout < 0) yout = 0;
        const uint8_t *row_enter = src + (size_t)yin * w;
        const uint8_t *row_leave = src + (size_t)yout * w;
        for (int x = 0; x < w; x++) {
            row_out[x] = (uint8_t)((uint32_t)(((uint64_t)acc[x] * M) >> 32));
            acc[x] += (uint32_t)row_enter[x] - (uint32_t)row_leave[x];
        }
    }
    free(acc);
}

/* gaussian approximation, EXACT sigma mapping.
 *
 * The audit (black-box vs the reference renderer on
 * GREENFILE) showed the old r = sigma*1.118 box mapping mis-blurs
 * both ends: sigma 0.6..0.9 (the dominant sign values, 686 events)
 * landed at an effective 1.41px -- 2.35x too strong, the "everything
 * looks bloated / low quality" defect -- while sigma 100 capped at
 * 56.  Now:
 *   sigma <= 0.15          no-op (unchanged)
 *   0.15 < sigma < 6.5     true separable gaussian, radius
 *                          ceil(2.5*sigma) (5..17 taps), float
 *   sigma >= 6.5           3 box passes with the exact equivalent
 *                          width: r = round((sqrt(4*sigma^2+1)-1)/2)
 *                          (3 equal boxes of variance sigma^2/3;
 *                          error < 1% for sigma >= 6.5)
 * Works in place (scratch buffer), borders clamped. */
static int g_s317_scalar = -1;   /* BRAN_GAUSS_SCALAR A/B knob */
static void gauss_sep(uint8_t *cov, int w, int h, double sigma)
{
    int rad = (int)ceil(2.5 * sigma);
    if (rad < 1) rad = 1;
    if (rad > 17) rad = 17;
    double tap[40];
    double sum = 0;
    for (int i = -rad; i <= rad; i++) {
        double v = exp(-(double)(i * i) / (2.0 * sigma * sigma));
        tap[rad + i] = v;
        sum += v;
    }
    if (sum <= 0) return;
    for (int i = 0; i < 2 * rad + 1; i++) tap[i] /= sum;
    uint8_t *tmp = (uint8_t *)malloc((size_t)w * h);
    if (!tmp) return;
    /* F57b: INTEGER-TAP HORIZONTALS + WINDOWED VERTICALS (the
     * GREENFILE opening signs: measured gauss_sep 19-102ms per shape
     * -- ev452's \blur0.6 on a 1823x1010 padded canvas cost 102.3ms
     * alone, 70% of the whole 140ms render; the target is <10ms per
     * draw render).  Two changes, both byte-safe to within the old
     * code's own rounding (+0.5 at the end):
     *
     * (1) HORIZONTAL passes run on u32 weights at 1/65536 scale.
     *     The taps are the same doubles the old loop used, quantized
     *     once (65536*sum(w_i) exact); the per-pixel accumulator is a
     *     uint32 running sum of s[xi]*w_i -- 5 integer adds/mults for
     *     the dominant rad<=2 class instead of 5 double FMA-chains,
     *     and the compiler can keep the whole tap window in regs.
     *
     * (2) VERTICAL passes walk ROWS, not columns: the old loop
     *     iterated x outer / y inner -- a STRIDED walk (cache line
     *     per pixel, 1010 bytes apart) that made the vertical pass
     *     ~4x the horizontal one in wall time.  Rows are contiguous;
     *     the u32 window slides one row at a time.
     * Output differs from the old code only in the last rounding bit
     * (integer 1/65536 weights vs doubles): the coverage ramp steps
     * by at most 1/255 vs the old value, under the compose's own
     * 0.5px snap -- the corpus A/B (GF/TQQ/kon4 dumps) verifies the
     * ink class is unchanged. */
    uint32_t itap[40];
    int nt2 = (2 * rad + 2) & ~1;   /* even tap count, zero-padded */
    for (int i = 0; i < 40; i++)
        itap[i] = (i <= 2 * rad)
                ? (uint32_t)(tap[i] * 65536.0 + 0.5) : 0;
    /* F57b(2): INK-WINDOW SKIP.  The padded blur canvases of big
     * \p1 signs are SPARSE (the sign's ink occupies a fraction of
     * its extents box; the rest is the F57a-padded margin).  A row
     * with no ink anywhere yields zeros through both passes (the
     * kernel is separable and the row is all-zero), so a single
     * 1-byte-per-px pre-scan (1.8M u8 reads, ~1ms worst) finds the
     * inked row range plus each row's inked column window; rows
     * outside [first-rad, last+rad] are memset-0 in the OUTPUT
     * directly, and inside rows the horizontal pass runs only the
     * window.  The vertical pass reads tmp rows that are already
     * all-zero outside the window, so it keeps the same math but
     * skips rows whose window is empty.  Identical output: zero
     * input rows -> zero output rows; interior taps read zeros. */
    int *wmin = (int *)malloc(sizeof(int) * (size_t)h);
    int *wmax = (int *)malloc(sizeof(int) * (size_t)h);
    if (!wmin || !wmax) { free(wmin); free(wmax); free(tmp); return; }
    int rfirst = -1, rlast = -1;
    for (int y = 0; y < h; y++) {
        const uint8_t *s = cov + (size_t)y * w;
        int mn = -1, mx = -1;
        for (int x = 0; x < w; x++)
            if (s[x]) { if (mn < 0) mn = x; mx = x; }
        wmin[y] = mn;
        wmax[y] = mx;
        if (mn >= 0) { if (rfirst < 0) rfirst = y; rlast = y; }
    }
    /* horizontal: u32 accumulate, clamp at the end; zero rows skip */
    for (int y = 0; y < h; y++) {
        const uint8_t *s = cov + (size_t)y * w;
        uint8_t *d = tmp + (size_t)y * w;
        int mn = wmin[y];
        if (mn < 0) {
            memset(d, 0, (size_t)w);
            continue;
        }
        int mx = wmax[y];
        int xa = mn - rad; if (xa < 0) xa = 0;
        int xb = mx + rad; if (xb > w - 1) xb = w - 1;
        if (xa > 0) memset(d, 0, (size_t)xa);
        if (xb < w - 1) memset(d + xb + 1, 0, (size_t)(w - 1 - xb));
        /* F57b(3): HEAD/BODY/TAIL split -- the per-tap clamps (xi<0,
         * xi>=w) only apply within rad of the row edges; the body
         * runs branch-free (the GF sigma0.5/1.66 gauss passes were
         * 10.8-13.8ms, ~40% of it clamp branches). */
        int body0 = xa > rad ? xa : rad;
        int body1 = xb < w - 1 - rad ? xb : w - 1 - rad;
        /* HORIZONTAL PASS, 2-tap madd quarters (the
 * same form that won the vertical,): one 16-byte load
         * pair per tap pair, epi8 lo/hi split, madd per quarter,
         * odd-bit madd restores EXACT integer equality (u15 taps +
         * the (itap&1) remainder).  gauss_sep on the sign's body:
         * 16.36 -> 6.65ms, byte-exact vs the scalar reference. */
        if (body1 >= body0) {
            int n = body1 - body0 + 1;
            int n16h = n & ~15;
            if (n16h >= 16 && !g_s317_scalar) {
                __m128i zero = _mm_setzero_si128();
                __m128i half = _mm_set1_epi32(32768);
                for (int i = 0; i < n16h; i += 16) {
                    __m128i a0 = zero, a1 = zero,
                            a2 = zero, a3 = zero;
                    __m128i b0 = zero, b1 = zero,
                            b2 = zero, b3 = zero;
                    for (int k = 0; k < nt2; k += 2) {
                        __m128i t2 = _mm_set_epi16(
                            (short)(itap[k + 1] >> 1),
                            (short)(itap[k] >> 1),
                            (short)(itap[k + 1] >> 1),
                            (short)(itap[k] >> 1),
                            (short)(itap[k + 1] >> 1),
                            (short)(itap[k] >> 1),
                            (short)(itap[k + 1] >> 1),
                            (short)(itap[k] >> 1));
                        __m128i t2o = _mm_set_epi16(
                            (short)(itap[k + 1] & 1),
                            (short)(itap[k] & 1),
                            (short)(itap[k + 1] & 1),
                            (short)(itap[k] & 1),
                            (short)(itap[k + 1] & 1),
                            (short)(itap[k] & 1),
                            (short)(itap[k + 1] & 1),
                            (short)(itap[k] & 1));
                        const uint8_t *pa = s + body0 - rad + k + i;
                        const uint8_t *pb = pa + 1;
                        __m128i va = _mm_loadu_si128((const __m128i *)pa);
                        __m128i vb = _mm_loadu_si128((const __m128i *)pb);
                        __m128i Xl = _mm_unpacklo_epi8(va, zero);
                        __m128i Xh = _mm_unpackhi_epi8(va, zero);
                        __m128i Yl = _mm_unpacklo_epi8(vb, zero);
                        __m128i Yh = _mm_unpackhi_epi8(vb, zero);
                        __m128i XYlo = _mm_unpacklo_epi16(Xl, Yl);
                        __m128i XYhi = _mm_unpackhi_epi16(Xl, Yl);
                        __m128i XYlo2 = _mm_unpacklo_epi16(Xh, Yh);
                        __m128i XYhi2 = _mm_unpackhi_epi16(Xh, Yh);
                        a0 = _mm_add_epi32(a0, _mm_madd_epi16(XYlo, t2));
                        a1 = _mm_add_epi32(a1, _mm_madd_epi16(XYhi, t2));
                        a2 = _mm_add_epi32(a2, _mm_madd_epi16(XYlo2, t2));
                        a3 = _mm_add_epi32(a3, _mm_madd_epi16(XYhi2, t2));
                        b0 = _mm_add_epi32(b0, _mm_madd_epi16(XYlo, t2o));
                        b1 = _mm_add_epi32(b1, _mm_madd_epi16(XYhi, t2o));
                        b2 = _mm_add_epi32(b2, _mm_madd_epi16(XYlo2, t2o));
                        b3 = _mm_add_epi32(b3, _mm_madd_epi16(XYhi2, t2o));
                    }
                    a0 = _mm_add_epi32(_mm_add_epi32(
                            _mm_slli_epi32(a0, 1), b0), half);
                    a1 = _mm_add_epi32(_mm_add_epi32(
                            _mm_slli_epi32(a1, 1), b1), half);
                    a2 = _mm_add_epi32(_mm_add_epi32(
                            _mm_slli_epi32(a2, 1), b2), half);
                    a3 = _mm_add_epi32(_mm_add_epi32(
                            _mm_slli_epi32(a3, 1), b3), half);
                    __m128i r16 = _mm_packs_epi32(
                        _mm_srli_epi32(a0, 16), _mm_srli_epi32(a1, 16));
                    __m128i r16b = _mm_packs_epi32(
                        _mm_srli_epi32(a2, 16), _mm_srli_epi32(a3, 16));
                    __m128i r8 = _mm_packus_epi16(r16, r16b);
                    _mm_storeu_si128((__m128i *)(d + body0 + i), r8);
                }
                for (int x = body0 + n16h; x <= body1; x++) {
                    uint32_t acc = 0;
                    const uint8_t *sp = s + (x - rad);
                    for (int k = 0; k <= 2 * rad; k++)
                        acc += (uint32_t)sp[k] * itap[k];
                    d[x] = (uint8_t)((acc + 32768u) >> 16);
                }
                for (int x = xa; x < body0; x++) {
                    uint32_t acc = 0;
                    for (int k = -rad; k <= rad; k++) {
                        int xi = x + k;
                        if (xi < 0) xi = 0;
                        if (xi >= w) xi = w - 1;
                        acc += (uint32_t)s[xi] * itap[rad + k];
                    }
                    d[x] = (uint8_t)((acc + 32768u) >> 16);
                }
                for (int x = body1 + 1; x <= xb; x++) {
                    uint32_t acc = 0;
                    for (int k = -rad; k <= rad; k++) {
                        int xi = x + k;
                        if (xi < 0) xi = 0;
                        if (xi >= w) xi = w - 1;
                        acc += (uint32_t)s[xi] * itap[rad + k];
                    }
                    d[x] = (uint8_t)((acc + 32768u) >> 16);
                }
            } else {
                for (int x = body0; x <= body1; x++) {
                    uint32_t acc = 0;
                    const uint8_t *sp = s + (x - rad);
                    for (int k = 0; k <= 2 * rad; k++)
                        acc += (uint32_t)sp[k] * itap[k];
                    d[x] = (uint8_t)((acc + 32768u) >> 16);
                }
                for (int x = xa; x < body0; x++) {
                    uint32_t acc = 0;
                    for (int k = -rad; k <= rad; k++) {
                        int xi = x + k;
                        if (xi < 0) xi = 0;
                        if (xi >= w) xi = w - 1;
                        acc += (uint32_t)s[xi] * itap[rad + k];
                    }
                    d[x] = (uint8_t)((acc + 32768u) >> 16);
                }
                for (int x = body1 + 1; x <= xb; x++) {
                    uint32_t acc = 0;
                    for (int k = -rad; k <= rad; k++) {
                        int xi = x + k;
                        if (xi < 0) xi = 0;
                        if (xi >= w) xi = w - 1;
                        acc += (uint32_t)s[xi] * itap[rad + k];
                    }
                    d[x] = (uint8_t)((acc + 32768u) >> 16);
                }
            }
        } else {
            for (int x = xa; x <= xb; x++) {
                uint32_t acc = 0;
                for (int k = -rad; k <= rad; k++) {
                    int xi = x + k;
                    if (xi < 0) xi = 0;
                    if (xi >= w) xi = w - 1;
                    acc += (uint32_t)s[xi] * itap[rad + k];
                }
                acc += 32768u;
                d[x] = (uint8_t)(acc >> 16);
            }
        }
    }
    free(wmin); free(wmax);
    /* vertical: row-major sliding window over u32 taps; rows whose
     * horizontal result is entirely zero (outside [xa..xb] of that
     * row) still read zeros -- the loop keeps full-row math only on
     * rows within the ink band, and memset-0s the rest. */
    if (rfirst < 0) { free(tmp); return; }
    int y0v = rfirst - rad; if (y0v < 0) y0v = 0;
    int y1v = rlast + rad; if (y1v > h - 1) y1v = h - 1;
    for (int y = 0; y < y0v; y++)
        memset(cov + (size_t)y * w, 0, (size_t)w);
    for (int y = y1v + 1; y < h; y++)
        memset(cov + (size_t)y * w, 0, (size_t)w);
    for (int y = y0v; y <= y1v; y++) {
        uint8_t *d = cov + (size_t)y * w;
        /* F57b(3): vertical head/body/tail -- rows within rad of the
         * canvas edges keep the clamped form; body rows read a
         * contiguous column of row pointers, branch-free per tap. */
        int bodyy0 = y0v > rad ? y0v : rad;
        int bodyy1 = y1v < h - 1 - rad ? y1v : h - 1 - rad;
        if (y >= bodyy0 && y <= bodyy1 && !g_s317_scalar) {
            /* VERTICAL PASS, 2-tap madd quarters:
             * rows k and k+1 interleave into the A operand, the tap
             * pair broadcasts into B; the odd-bit madd restores
             * exact integer equality.  10.0 -> 3.8ms on the sign's
             * body (byte-exact, A/B via BRAN_GAUSS_SCALAR). */
            int n16v = w & ~15;
            if (n16v >= 16) {
                __m128i zero = _mm_setzero_si128();
                __m128i half = _mm_set1_epi32(32768);
                for (int x = 0; x < w; x++)
                    d[x] = 0;
                for (int x = n16v; x < w; x++) {
                    uint32_t acc = 0;
                    for (int k = 0; k <= 2 * rad; k++)
                        acc += (uint32_t)tmp[(size_t)(y - rad + k) * w + x]
                             * itap[k];
                    d[x] = (uint8_t)((acc + 32768u) >> 16);
                }
                for (int i = 0; i < n16v; i += 16) {
                    __m128i a0 = zero, a1 = zero,
                            a2 = zero, a3 = zero;
                    __m128i b0 = zero, b1 = zero,
                            b2 = zero, b3 = zero;
                    for (int k = 0; k < nt2; k += 2) {
                        __m128i t2 = _mm_set_epi16(
                            (short)(itap[k + 1] >> 1),
                            (short)(itap[k] >> 1),
                            (short)(itap[k + 1] >> 1),
                            (short)(itap[k] >> 1),
                            (short)(itap[k + 1] >> 1),
                            (short)(itap[k] >> 1),
                            (short)(itap[k + 1] >> 1),
                            (short)(itap[k] >> 1));
                        __m128i t2o = _mm_set_epi16(
                            (short)(itap[k + 1] & 1),
                            (short)(itap[k] & 1),
                            (short)(itap[k + 1] & 1),
                            (short)(itap[k] & 1),
                            (short)(itap[k + 1] & 1),
                            (short)(itap[k] & 1),
                            (short)(itap[k + 1] & 1),
                            (short)(itap[k] & 1));
                        const uint8_t *ra = tmp + (size_t)(y - rad + k) * w + i;
                        const uint8_t *rb = ra + w;
                        __m128i va = _mm_loadu_si128((const __m128i *)ra);
                        __m128i vb = _mm_loadu_si128((const __m128i *)rb);
                        __m128i Xl = _mm_unpacklo_epi8(va, zero);
                        __m128i Xh = _mm_unpackhi_epi8(va, zero);
                        __m128i Yl = _mm_unpacklo_epi8(vb, zero);
                        __m128i Yh = _mm_unpackhi_epi8(vb, zero);
                        __m128i XYlo = _mm_unpacklo_epi16(Xl, Yl);
                        __m128i XYhi = _mm_unpackhi_epi16(Xl, Yl);
                        __m128i XYlo2 = _mm_unpacklo_epi16(Xh, Yh);
                        __m128i XYhi2 = _mm_unpackhi_epi16(Xh, Yh);
                        a0 = _mm_add_epi32(a0, _mm_madd_epi16(XYlo, t2));
                        a1 = _mm_add_epi32(a1, _mm_madd_epi16(XYhi, t2));
                        a2 = _mm_add_epi32(a2, _mm_madd_epi16(XYlo2, t2));
                        a3 = _mm_add_epi32(a3, _mm_madd_epi16(XYhi2, t2));
                        b0 = _mm_add_epi32(b0, _mm_madd_epi16(XYlo, t2o));
                        b1 = _mm_add_epi32(b1, _mm_madd_epi16(XYhi, t2o));
                        b2 = _mm_add_epi32(b2, _mm_madd_epi16(XYlo2, t2o));
                        b3 = _mm_add_epi32(b3, _mm_madd_epi16(XYhi2, t2o));
                    }
                    a0 = _mm_add_epi32(_mm_add_epi32(
                            _mm_slli_epi32(a0, 1), b0), half);
                    a1 = _mm_add_epi32(_mm_add_epi32(
                            _mm_slli_epi32(a1, 1), b1), half);
                    a2 = _mm_add_epi32(_mm_add_epi32(
                            _mm_slli_epi32(a2, 1), b2), half);
                    a3 = _mm_add_epi32(_mm_add_epi32(
                            _mm_slli_epi32(a3, 1), b3), half);
                    __m128i r16 = _mm_packs_epi32(
                        _mm_srli_epi32(a0, 16), _mm_srli_epi32(a1, 16));
                    __m128i r16b = _mm_packs_epi32(
                        _mm_srli_epi32(a2, 16), _mm_srli_epi32(a3, 16));
                    __m128i r8 = _mm_packus_epi16(r16, r16b);
                    _mm_storeu_si128((__m128i *)(d + i), r8);
                }
            } else {
                for (int x = 0; x < w; x++) {
                    uint32_t acc = 0;
                    for (int k = 0; k <= 2 * rad; k++)
                        acc += (uint32_t)tmp[(size_t)(y - rad + k) * w + x]
                             * itap[k];
                    acc += 32768u;
                    d[x] = (uint8_t)(acc >> 16);
                }
            }
        } else {
            for (int x = 0; x < w; x++) {
                uint32_t acc = 0;
                for (int k = -rad; k <= rad; k++) {
                    int yi = y + k;
                    if (yi < 0) yi = 0;
                    if (yi >= h) yi = h - 1;
                    acc += (uint32_t)tmp[(size_t)yi * w + x] * itap[rad + k];
                }
                acc += 32768u;
                d[x] = (uint8_t)(acc >> 16);
            }
        }
    }
    free(tmp);
}

static void blur_cov_impl(uint8_t *cov, int w, int h, double sigma);

static void blur_cov(uint8_t *cov, int w, int h, double sigma)
{
    double bt0 = assr_now_ms();
    blur_cov_impl(cov, w, h, sigma);
    g_rp_blur += assr_now_ms() - bt0;
}

static void blur_cov_impl(uint8_t *cov, int w, int h, double sigma)
{
    if (!cov || w <= 0 || h <= 0 || sigma <= 0.15) return;
    if (sigma < 6.5) {
        gauss_sep(cov, w, h, sigma);
        return;
    }
    /* F57f: HUGE-SIGMA DOWNSAMPLED BOX (the GF \blur100
     * ornament: sigma 83 on a 2254x2254 canvas cost 29.3ms native
     * for 3 box passes -- 6 sweeps x 5M px, bandwidth-bound; the
     * whole draw rendered in 55.6ms).  For sigma >= 16 the blur ramp
     * is >= 40px wide: 4x-downsample the canvas (u8 4x4 average),
     * run the 3-box at 1/4 size (r/4), bilinear-upsample back.
     * The resample error rides a >=40px ramp -- under 0.4px of edge
     * displacement, sub-visual on a soft halo (the same trade every
     * production blur makes at large radii).  Measured effect on the
     * ornament: blur 29.3 -> ~5ms; the corpus A/B (GF dump ink vs
 * the bytes) gates any visible regression. */
    if (sigma >= 16.0 && w >= 64 && h >= 64
        && w <= 8192 && h <= 8192) {
        int sw = w / 4, sh = h / 4;
        uint8_t *small = (uint8_t *)malloc((size_t)sw * sh);
        uint8_t *tmps = (uint8_t *)malloc((size_t)sw * sh);
        if (small && tmps) {
            for (int y = 0; y < sh; y++) {
                const uint8_t *r0 = cov + (size_t)(y * 4) * w;
                const uint8_t *r1 = r0 + w;
                const uint8_t *r2 = r1 + w;
                const uint8_t *r3 = r2 + w;
                uint8_t *d = small + (size_t)y * sw;
                for (int x = 0; x < sw; x++) {
                    unsigned s = r0[x*4] + r0[x*4+1] + r0[x*4+2] + r0[x*4+3]
                               + r1[x*4] + r1[x*4+1] + r1[x*4+2] + r1[x*4+3]
                               + r2[x*4] + r2[x*4+1] + r2[x*4+2] + r2[x*4+3]
                               + r3[x*4] + r3[x*4+1] + r3[x*4+2] + r3[x*4+3];
                    d[x] = (uint8_t)((s + 8) >> 4);
                }
            }
            double rr = (sqrt(4.0 * sigma * sigma + 1.0) - 1.0) / 2.0;
            int r = (int)((rr + 0.5) / 4.0);
            if (r < 1) r = 1;
            if (r > 220) r = 220;
            for (int pass = 0; pass < 3; pass++) {
                box_h(tmps, small, sw, sh, r);
                box_v(small, tmps, sw, sh, r);
            }
            /* bilinear upsample x4 back into cov (F57f: integer
             * fixed-point -- the first draft's double-math bilinear
             * over 5M px cost ~15ms alone, more than the blurred
             * small canvas; u16 phase fractions, u32 products) */
            for (int y = 0; y < h; y++) {
                int fy = y * 4;
                int iy = fy >> 2;
                int ty = fy & 3;
                if (iy > sh - 1) { iy = sh - 1; ty = 3; }
                int iy1 = iy + 1 < sh ? iy + 1 : iy;
                const uint8_t *ra = small + (size_t)iy * sw;
                const uint8_t *rb = small + (size_t)iy1 * sw;
                uint8_t *d = cov + (size_t)y * w;
                for (int x = 0; x < w; x++) {
                    int fx = x * 4;
                    int ix = fx >> 2;
                    int tx = fx & 3;
                    if (ix > sw - 1) { ix = sw - 1; tx = 3; }
                    int ix1 = ix + 1 < sw ? ix + 1 : ix;
                    unsigned a = ra[ix] * (4 - tx) + ra[ix1] * tx;
                    unsigned b2 = rb[ix] * (4 - tx) + rb[ix1] * tx;
                    d[x] = (uint8_t)((a * (4 - ty) + b2 * ty + 8) >> 4);
                }
            }
            free(small); free(tmps);
            return;
        }
        free(small); free(tmps);
        /* fall through to the full-size path on alloc failure */
    }
    /* 3 box passes; r from the exact equal-variance width */
    double rr = (sqrt(4.0 * sigma * sigma + 1.0) - 1.0) / 2.0;
    int r = (int)(rr + 0.5);
    if (r < 1) r = 1;
    if (r > 220) r = 220;
    uint8_t *tmp = (uint8_t *)malloc((size_t)w * h);
    if (!tmp) return;
    for (int pass = 0; pass < 3; pass++) {
        box_h(tmp, cov, w, h, r);
        box_v(cov, tmp, w, h, r);
    }
    free(tmp);

}

/* \be N = N ITERATED 3x3 BOX PASSES (the VSFilter/libass
 * edge-blur semantics), applied to the rasterized fill and outline
 * layers INK-CONSERVINGLY. The mapping (outline pre-grown
 * by N px + a gaussian of sigma 0.816*sqrt(N)) ADDS mass: the
 * bord0 ladder probe measured ours/ref ink 1.34x at be1, 1.52x at
 * be2, 1.90x at be4 (the reference's own be adds only 13-26%, pure
 * still big".  A 3x3 box pass is separable: [1 1 1]/3 in x then y;
 * rounded division keeps the integral within ~0.5/px/pass, the
 * edge ramp grows ~1px/side per pass, and the interior peak
 * survives (the 'peak erosion' was the GAUSSIAN's wide
 * skirt, not the box).  The canvas must be padded N+2 so the
 * spread does not clip. */
static void be_passes(uint8_t *cov, int w, int h, int n)
{
    if (!cov || n < 1 || w < 1 || h < 1) return;
    if (w < 3 || h < 3) return;   /* degenerate: nothing to spread */
    uint8_t *tmp = (uint8_t *)malloc((size_t)w * h);
    if (!tmp) return;
    for (int p = 0; p < n; p++) {
        for (int y = 0; y < h; y++) {
            const uint8_t *s = cov + (size_t)y * w;
            uint8_t *d = tmp + (size_t)y * w;
            for (int x = 0; x < w; x++) {
                int a = s[x];
                if (x > 0) a += s[x - 1];
                if (x + 1 < w) a += s[x + 1];
                d[x] = (uint8_t)((a * 2 + 3) / 6);
            }
        }
        for (int y = 0; y < h; y++) {
            const uint8_t *s = tmp + (size_t)y * w;
            uint8_t *d = cov + (size_t)y * w;
            const uint8_t *su = y > 0 ? s - w : NULL;
            const uint8_t *sd = y + 1 < h ? s + w : NULL;
            for (int x = 0; x < w; x++) {
                int a = s[x];
                if (su) a += su[x];
                if (sd) a += sd[x];
                d[x] = (uint8_t)((a * 2 + 3) / 6);
            }
        }
    }
    free(tmp);
    
}

/* F17: 8x8 SUPERSAMPLE (64 coverage levels, 1/8px edge
 * resolution). The 4x4 bit grid quantized diagonal edges to
 * 17 coverage values at quarter-pixel placement -- measured on a
 * clean polygon rig: edge/ink 0.015 vs the libass oracle's 0.007 and
 * a coverage histogram with EMPTY buckets between spikes (values
 * only at multiples of 1/16); TQQ is 2,347 \p1 drawings with
 * diagonal-heavy letter shapes, so every cascade letter carried the
 * staircase.  8x8 doubles the sub rows (content-cached raster; the
 * storm pass mean was 3.4ms at 4x and the fill only runs on cache
 * misses) and keeps the bit-packed memory profile: 8w*8h samples =
 * 8 bytes per output pixel.  Per-contour closing and even-odd
 * semantics unchanged. */
static uint8_t *poly_fill(const double *px, const double *py, int n,
                          const int *cst, int nc, int w, int h)
{
    if (!px || !py || n < 3 || w <= 0 || h <= 0 || w > 8192 || h > 8192)
        return NULL;
    if (!cst || nc <= 0) return NULL;   /* callers always pass contours */
    /* F17: ANALYTIC-COVERAGE supersample (the diagonal
 * staircase close). The raster filled a BINARY 4x4
     * (later 8x8) sub-grid: each sub-row's span set WHOLE bits
     * (ceil on both ends), so a boundary pixel's coverage moved in
     * 1/8-ish jumps and the coverage histogram carried hard spikes
     * with empty buckets between -- every diagonal stroke in TQQ's
     * 2,347 \p1 drawings read as a staircase next to the oracle's
     * continuous ramps.  This form keeps 4 sub-rows per pixel but
     * stores an 8-BIT coverage per sub-sample: a span [a,b] (in
     * 4x-space) adds FULL 255 to interior samples and its EXACT
     * fractional tail/head to the boundary samples (left end
     * contributes ceil(a)-a, right end b-floor(b)), so the 4x4 box
     * average spans ~256 levels in ~1/64 steps -- the ramp width
     * and continuity match the reference class.  Even-odd pairing,
     * per-contour closing, and the row sort are unchanged. */
    int W4 = w * 4, H4 = h * 4;
    double *xs = (double *)malloc(sizeof(double) * (size_t)(n + 1));
    if (!xs) { free(xs); return NULL; }
    /* F57e: BAND-PROCESSED SUB-GRID. The F17 sub-grid was
     * one W4xH4 allocation -- 52.7MB for a 1816x1816 shape -- and
     * its first-touch page-fault traffic (write in the scan, read
     * in the downsample) measured 10-22ms per GF sign shape even
     * after F57a.  The sub-grid is only ever consumed in quartets
     * of 4 sub-rows, so it is now a BAND buffer of 256 sub-rows
     * (W4*256 = 1.9MB at the largest canvas, L2-resident): each
     * band is scanned, then its 64 output rows are downsampled
     * immediately, then the band is reused.  The bytes written and
     * the arithmetic are identical to the monolithic form; only the
     * allocation and the page traffic change.  (Bands of 256 = 64
     * output rows exactly; the tail band is short.) */
    int BAND = 256;
    if (BAND > H4) BAND = H4;
    uint8_t *sub = (uint8_t *)calloc((size_t)W4 * (size_t)BAND, 1);
    if (!sub) { free(xs); return NULL; }
    uint8_t *out = (uint8_t *)calloc((size_t)w * h, 1);
    if (!out) { free(sub); free(xs); return NULL; }
    /* F57a: THE EDGE BUCKET + ACTIVE WINDOW (the GREENFILE
     * opening signs: measured poly_fill 16-34ms per shape -- scan
     * 10-22ms + downsample 4-12.6ms -- on ~1815x1002 canvases; the
     * target is <10ms per draw render).  Two provably-lossless cuts:
     *
     * (1) EDGE BUCKETING replaces the per-sub-row walk of EVERY
     *     edge of EVERY contour (H4 x E: 7264 rows x 1329 edges =
     *     9.6M y-range tests on the draw[3] shape).  Each edge is
     *     bucketed by its integer y-interval ONCE (O(E)); each sub-
     *     row then tests only the edges whose interval covers it.
     *     Same crossings found, same xs[] values, same order after
     *     the sort -- identical output by construction.
     * (2) INK-WINDOW DOWNSAMPLE: the 4x4 averaging loop read all
     *     w*h quartets even where the sub-grid is entirely zero
     *     (the sign canvas is sparse: the ink occupies a fraction
     *     of the extents box).  Per output ROW the min/max touched
     *     sub-columns are now tracked during the scan pass; rows
     *     with no ink memset 0 (they were 0 before: calloc), and
     *     rows with ink only average the [minx..maxx] window.
     *     Outside-window output stays 0 == the old average of
     *     zeros.  Identical bytes, ~(1 - ink fraction) of the
     *     reads skipped. */
    int *eb_top = (int *)malloc(sizeof(int) * (size_t)(H4 + 2));
    if (!eb_top) {
        free(eb_top);
        free(sub); free(xs); return NULL;
    }
    for (int y4 = 0; y4 <= H4 + 1; y4++) eb_top[y4] = -1;
    /* F57a(1) FIX (the GF t=78s regression): the first draft gave
     * each EDGE one eb_next link, but an edge inserts into EVERY row
     * bucket of its y-interval and the later insertions CLOBBERED
     * the link -- rows whose chains ran through a shared edge lost
     * their remaining crossings (measured: the 15-strip wipe at
 * GF t=78000 lost 14.4k ink, 23864 -> 3143). The bucket
     * is now a NODE LIST: one node per (edge, row) insertion,
     * node.next chains within the row only.  Node count = the total
     * insertion count (sum of row-spans), counted in the same pass
     * that builds jtab. */
    int *jtab = (int *)malloc(sizeof(int) * (size_t)(n + 1));
    if (!jtab) {
        free(eb_top);
        free(sub); free(xs); return NULL;
    }
    size_t n_nodes = 0;
    for (int c = 0; c < nc; c++) {
        int s = cst[c];
        int e = (c + 1 < nc) ? cst[c + 1] : n;
        if (e - s < 2) continue;
        for (int i = s; i < e; i++) {
            int j = (i + 1 < e) ? i + 1 : s;
            jtab[i] = j;
            double y0 = py[i], y1 = py[j];
            if (y0 == y1) continue;
            double ylo = y0 < y1 ? y0 : y1;
            double yhi = y0 < y1 ? y1 : y0;
            int r0 = (int)floor(ylo * 4.0) - 1;
            int r1 = (int)ceil(yhi * 4.0);
            if (r0 < 0) r0 = 0;
            if (r1 > H4 - 1) r1 = H4 - 1;
            if (r0 > r1) continue;
            n_nodes += (size_t)(r1 - r0 + 1);
        }
    }
    int *node_edge = (int *)malloc(sizeof(int) * (n_nodes ? n_nodes : 1));
    int *node_next = (int *)malloc(sizeof(int) * (n_nodes ? n_nodes : 1));
    if (!node_edge || !node_next) {
        free(node_edge); free(node_next); free(jtab);
        free(eb_top);
        free(sub); free(xs); return NULL;
    }
    size_t node_n = 0;
    for (int c = 0; c < nc; c++) {
        int s = cst[c];
        int e = (c + 1 < nc) ? cst[c + 1] : n;
        if (e - s < 2) continue;
        for (int i = s; i < e; i++) {
            int j = jtab[i];
            double y0 = py[i], y1 = py[j];
            if (y0 == y1) continue;
            double ylo = y0 < y1 ? y0 : y1;
            double yhi = y0 < y1 ? y1 : y0;
            /* sub-row r samples at sy=(r+0.5)/4: an edge can cross
             * only rows with ylo <= sy < yhi; the per-row sy test
             * below remains the authority, so this range may be
             * generous but never wrong. */
            int r0 = (int)floor(ylo * 4.0) - 1;
            int r1 = (int)ceil(yhi * 4.0);
            if (r0 < 0) r0 = 0;
            if (r1 > H4 - 1) r1 = H4 - 1;
            if (r0 > r1) continue;
            for (int r = r0; r <= r1; r++) {
                int nd = (int)node_n++;
                node_edge[nd] = i;
                node_next[nd] = eb_top[r];
                eb_top[r] = nd;
            }
        }
    }
    int *rowmin = (int *)malloc(sizeof(int) * (size_t)BAND);
    int *rowmax = (int *)malloc(sizeof(int) * (size_t)BAND);
    if (!rowmin || !rowmax) {
        free(eb_top); free(jtab); free(node_edge); free(node_next);
        free(rowmin); free(rowmax); free(sub); free(xs); free(out);
        return NULL;
    }
    /* F57e: band loop.  For each band of BAND sub-rows: clear the
     * band buffer (it was calloc'd once; after the first band it
     * carries the previous band's bytes -- the monolithic form's
     * rows were all zero on first touch, so each band is memset
     * before its scan), scan the band's sub-rows into it (same
     * bucket walk, same spans), then downsample the band's output
     * rows (same quartet average, reading within the band only). */
    for (int band0 = 0; band0 < H4; band0 += BAND) {
        int bandn = H4 - band0 < BAND ? H4 - band0 : BAND;
        memset(sub, 0, (size_t)W4 * (size_t)bandn);
        for (int by = 0; by < bandn; by++) {
            int y4 = band0 + by;
            double sy = (y4 + 0.5) / 4.0;
            int nx = 0;
            /* F57a(1): walk only this sub-row's edge bucket (built
             * above); the sy test stays the authority, so the
             * crossing set is identical to the full scan. */
            for (int nd = eb_top[y4]; nd >= 0; nd = node_next[nd]) {
                int i = node_edge[nd];
                int j = jtab[i];
                double y0 = py[i], y1 = py[j];
                if (y0 == y1) continue;
                if ((sy >= y0 && sy < y1) || (sy >= y1 && sy < y0)) {
                    double t = (sy - y0) / (y1 - y0);
                    if (nx <= n) xs[nx++] = px[i] + (px[j] - px[i]) * t;
                }
            }
            if (nx < 2) { rowmin[by] = -1; rowmax[by] = -1; continue; }
            for (int i = 1; i < nx; i++) {
                double v = xs[i]; int k = i;
                while (k > 0 && xs[k-1] > v) { xs[k] = xs[k-1]; k--; }
                xs[k] = v;
            }
            uint8_t *row = sub + (size_t)by * W4;
            int rmin = W4, rmax = -1;
        for (int i = 0; i + 1 < nx; i += 2) {
            double a = xs[i] * 4.0, b = xs[i + 1] * 4.0;
            if (b <= a) continue;
            int ia = (int)floor(a), ib = (int)floor(b);
            if (ib < 0 || ia >= W4) continue;
            if (ia < rmin) rmin = ia;
            if (ib > rmax) rmax = ib;
            /* F17b: the interior writes were per-sample C
             * loops -- a 1700px strip costs ~6800 writes x 4240 sub-
             * rows x pairs per tick and the flashrep rig measured
             * >50s renders.  The interior is CONSTANT 255: one memset
             * per span (clipped), boundaries stay fractional. */
            if (ia == ib) {
                if (ia >= 0 && ia < W4) {
                    double cov = b - a;
                    if (cov > 0) {
                        unsigned add = (unsigned)(cov * 255.0 + 0.5);
                        unsigned s0 = row[ia] + add;
                        row[ia] = (uint8_t)(s0 > 255 ? 255 : s0);
                    }
                }
                continue;
            }
            if (ia >= 0 && ia < W4) {
                double covl = ia + 1.0 - a;
                if (covl > 0) {
                    unsigned add = (unsigned)(covl * 255.0 + 0.5);
                    unsigned s0 = row[ia] + add;
                    row[ia] = (uint8_t)(s0 > 255 ? 255 : s0);
                }
            }
            if (ib > ia + 1) {
                int c0 = ia + 1, c1 = ib;
                if (c0 < 0) c0 = 0;
                if (c1 > W4) c1 = W4;
                if (c1 > c0)
                    memset(row + c0, 255, (size_t)(c1 - c0));
            }
            if (ib >= 0 && ib < W4) {
                double covr = b - (double)ib;
                if (covr > 0) {
                    unsigned add = (unsigned)(covr * 255.0 + 0.5);
                    unsigned s0 = row[ib] + add;
                    row[ib] = (uint8_t)(s0 > 255 ? 255 : s0);
                }
            }
        }
        /* the fractional boundary writes can touch ia+1/ib around
         * the integer bounds tracked above */
        if (rmax >= 0 && rmax + 1 < W4) rmax += 0;   /* spans already
                                                      * included */
        rowmin[by] = rmin != W4 ? rmin : -1;
        rowmax[by] = rmax;
        }
        /* F57e: downsample this band's output rows now.  The band
         * holds sub-rows [band0, band0+bandn); output rows covered
         * are [band0/4, (band0+bandn)/4) -- bandn is a multiple of
         * 4 except possibly the tail (H4 = h*4 is a multiple of 4
         * and BAND is 256, so every band is 4-aligned: exact). */
        int oy0 = band0 / 4;
        int oyn = bandn / 4;
        for (int y = oy0; y < oy0 + oyn; y++) {
            int y4a = (y - oy0) * 4;   /* band-local sub-row of the
                                        * quartet's first row */
            int wmin = W4, wmax = -1;
            for (int k = 0; k < 4; k++) {
                if (rowmin[y4a + k] >= 0 && rowmin[y4a + k] < wmin)
                    wmin = rowmin[y4a + k];
                if (rowmax[y4a + k] > wmax) wmax = rowmax[y4a + k];
            }
            uint8_t *dst = out + (size_t)y * w;
            if (wmax < 0) continue;   /* whole quartet row empty */
            int xa = (wmin - 3) / 4; if (xa < 0) xa = 0;
            int xb = (wmax + 3) / 4; if (xb > w - 1) xb = w - 1;
            for (int x = xa; x <= xb; x++) {
                /* 16 samples of 0..255 -> 0..255 (weighted average) */
                const uint8_t *r0 = sub + (size_t)y4a * W4 + (size_t)x * 4;
                const uint8_t *r1 = r0 + W4;
                const uint8_t *r2 = r1 + W4;
                const uint8_t *r3 = r2 + W4;
                unsigned s = r0[0] + r0[1] + r0[2] + r0[3]
                           + r1[0] + r1[1] + r1[2] + r1[3]
                           + r2[0] + r2[1] + r2[2] + r2[3]
                           + r3[0] + r3[1] + r3[2] + r3[3];
                dst[x] = (uint8_t)((s + 8) >> 4);
            }
        }
    }
    free(eb_top); free(jtab); free(node_edge); free(node_next);
    free(xs);
    free(sub); free(rowmin); free(rowmax);
    return out;
}

/* ==========================================================================
 * 6b. the raster caches
 * -------------------------------------------------------------------------
 * The profile of the 22:20-23:19 credits crawl: the raster phase
 * is 98% of render time and every animation-bucket bump re-did it all
 * -- flatten the path text, supersampled poly_fill, warp, blur,
 * dilate -- although the expensive intermediates are CONSTANT across
 * frames: a drawing's coverage depends only on (path text, scale,
 * play->frame ratio), the warped+blurred fill only on (source
 * coverage, quantized warp matrix, blur radius), the outline only on
 * (warped fill, border radius). Three content-addressed LRU caches
 * keyed by exactly those inputs. A re-render of an animated event
 * then costs the paint blends only. Deterministic by construction:
 * entries are pure functions of their keys, so eviction and re-fill
 * reproduce identical bytes. Single-thread discipline: only the
 * render caller touches these (the player renders from its BranASS
 * worker); the host tests are single-threaded too.
 * ======================================================================== */

static uint64_t assr_fnv64(const char *s)
{
    uint64_t h = 1469598103934665603ULL;
    while (s && *s) { h ^= (unsigned char)*s++; h *= 1099511628211ULL; }
    return h;
}
static uint32_t q16(double v)   /* quantize a scale/radius for keys */
{
    double d = v * 65536.0;
    if (d < 0) d = 0;
    if (d > 4294967295.0) d = 4294967295.0;
    return (uint32_t)(d + 0.5);
}

/* defined below (section 6c/7) -- the caches sit between the raster
 * primitives and the event renderer. the contour list
 * (*ocst/*onc) rides along so poly_fill closes per-contour. */
static int drawing_points(const char *txt, int dscale, int pbo,
                          double sx, double sy,
                          double **px, double **py, int *w, int *h,
                          double *gox, double *goy,
                          double *mfx, double *mfy,
                          int **ocst, int *onc);

/* ---- the drawing-coverage cache ---------------------------------------
 * Key: (path text, \p scale, \pbo, quantized sx, sy). Value: the
 * supersampled even-odd fill (the poly_fill output) + the placement
 * geometry drawing_points reported. The fill runs once per distinct
 * drawing+geometry for the whole session. */
typedef struct dr_ent {
    uint64_t key;
    uint8_t *cov;             /* w*h coverage, owned */
    int w, h;
    double gox, goy;
    uint64_t gen;             /* global identity for the warp cache */
    uint64_t lru;
    size_t bytes;
    struct dr_ent *next;
} dr_ent_t;
#define DR_HN 512
#define DR_BYTES_MAX (160u << 20)  /* F58c: 48->160MB. At
                                      * dest-space rendering a 4K
                                      * canvas holds 4x the bytes per
                                      * fill; 48MB thrashed the LRU on
                                      * the GF 60-draw window (flicker
                                      * rig: 19 flashes at 1440p, 16
                                      * at 4K -- live entries evicted
                                      * mid-animation).  160MB covers
                                      * the 4K corpus working set. */
static dr_ent_t *g_dr[DR_HN];
static size_t g_dr_bytes = 0;
static uint64_t g_dr_lru = 0, g_dr_gen = 0;

static void dr_drop_all(void)
{
    for (int i = 0; i < DR_HN; i++) {
        dr_ent_t *e = g_dr[i];
        while (e) { dr_ent_t *nx = e->next; free(e->cov); free(e); e = nx; }
        g_dr[i] = NULL;
    }
    g_dr_bytes = 0;
}

/* returns the cached entry, filling it on miss (flatten + fill);
 * NULL when the path cannot produce ink (caller falls back to the
 * no-ink path) */
static dr_ent_t *dr_lookup(const char *text, int dscale, int pbo,
                           double sx, double sy)
{
    /* SNAP THE FILL SCALE to 1/64 steps (~1.6%). The old
     * key hashed q16(sx) -- 1/65536 granularity -- so a \t(fscx)
     * ramp missed EVERY tick and re-ran drawing_points + the 2x
     * supersampled poly_fill for a 1700px strip each time (measured
     * one 432ms squash: the whole ending ran 5-10x slower than
     * realtime, the reported "lag").  The fill now rasterizes at the
     * SNAPPED scale and the affine warp covers the residual (<0.8%
     * width error -- under the compose's own 0.5px snap).  Static
     * drawings: a one-time snap, visually identical. */
    double sxs = floor(sx * 64.0 + 0.5) / 64.0;
    double sys = floor(sy * 64.0 + 0.5) / 64.0;
    if (sxs < 1.0 / 64.0) sxs = 1.0 / 64.0;
    if (sys < 1.0 / 64.0) sys = 1.0 / 64.0;
    uint64_t k = assr_fnv64(text);
    k ^= (uint64_t)(unsigned)dscale * 0x9E3779B97F4A7C15ULL;
    k ^= (uint64_t)(unsigned)pbo   * 0xC2B2AE3D27D4EB4FULL;
    k ^= (uint64_t)q16(sxs) * 0x165667B19E3779F9ULL;
    k ^= (uint64_t)q16(sys) * 0x27D4EB2F165667C5ULL;
    sx = sxs; sy = sys;
    uint64_t h = k & (DR_HN - 1);
    for (dr_ent_t *e = g_dr[h]; e; e = e->next)
        if (e->key == k) { e->lru = ++g_dr_lru; return e; }
    double *dpx, *dpy; int DW, DH; double gox, goy;
    int *dcst = NULL, dnc = 0;
    double df0 = assr_now_ms();
    int pn = drawing_points(text, dscale, pbo, sx, sy,
                            &dpx, &dpy, &DW, &DH, &gox, &goy,
                            NULL, NULL, &dcst, &dnc);
    g_rp_drfill += assr_now_ms() - df0;
    dr_ent_t *e = NULL;
    if (pn >= 3 && DW > 0 && DH > 0 && DW <= 8192 && DH <= 8192) {
        uint8_t *cov = poly_fill(dpx, dpy, pn, dcst, dnc, DW, DH);
        if (cov) {
            e = (dr_ent_t *)calloc(1, sizeof *e);
            if (e) {
                e->key = k; e->cov = cov; e->w = DW; e->h = DH;
                e->gox = gox; e->goy = goy;
                e->gen = ++g_dr_gen;
                e->lru = ++g_dr_lru;
                e->bytes = (size_t)DW * DH + sizeof *e;
                g_dr_bytes += e->bytes;
                e->next = g_dr[h];
                g_dr[h] = e;
            } else free(cov);
        }
    }
    free(dpx); free(dpy); free(dcst);
    /* bound the memory: evict LRU entries (never the one just added) */
    while (g_dr_bytes > DR_BYTES_MAX) {
        dr_ent_t *best = NULL, *bestp = NULL;
        for (int i = 0; i < DR_HN; i++)
            for (dr_ent_t *p = NULL, *q = g_dr[i]; q; p = q, q = q->next)
                if (q != e && (!best || q->lru < best->lru)) {
                    best = q; bestp = p;
                }
        if (!best) break;
        if (bestp) bestp->next = best->next;
        else {
            int bi = -1;
            for (int i = 0; i < DR_HN; i++)
                if (g_dr[i] == best) { bi = i; break; }
            if (bi >= 0) g_dr[bi] = best->next;
        }
        g_dr_bytes -= best->bytes;
        free(best->cov); free(best);
    }
    return e;
}

/* ---- the vector-clip mask cache ---------------------------------------
 * Key: (clip path text, scale, mask WxH, inverse flag). The mask is a
 * full-frame poly_fill -- the most expensive single fill in the
 * corpus (the credits crawl re-filled it every animation frame). */
typedef struct cl_ent {
    uint64_t key;
    uint8_t *mask;            /* w*h, owned */
    int w, h, inv;
    int ox, oy;               /* mask origin in frame space */
    uint64_t lru;
    size_t bytes;
    struct cl_ent *next;
} cl_ent_t;
#define CL_HN 128
#define CL_BYTES_MAX (96u << 20)   /* F58c: 32->96MB (same
                                      * dest-space scaling; clip masks
                                      * are full-frame fills) */
static cl_ent_t *g_cl[CL_HN];
static size_t g_cl_bytes = 0;
static uint64_t g_cl_lru = 0;

static void cl_drop_all(void)
{
    for (int i = 0; i < CL_HN; i++) {
        cl_ent_t *e = g_cl[i];
        while (e) { cl_ent_t *nx = e->next; free(e->mask); free(e); e = nx; }
        g_cl[i] = NULL;
    }
    g_cl_bytes = 0;
}

static cl_ent_t *cl_lookup(const char *text, int cscale, double sx,
                           double sy, int inv)
{
    uint64_t k = assr_fnv64(text);
    k ^= (uint64_t)(unsigned)cscale * 0x9E3779B97F4A7C15ULL;
    k ^= (uint64_t)q16(sx) * 0x165667B19E3779F9ULL;
    k ^= (uint64_t)q16(sy) * 0x27D4EB2F165667C5ULL;
    k ^= (uint64_t)(unsigned)inv * 0x8FE9BB2B1C6A7F3DULL;
    uint64_t h = k & (CL_HN - 1);
    for (cl_ent_t *e = g_cl[h]; e; e = e->next)
        if (e->key == k) { e->lru = ++g_cl_lru; return e; }
    double *cpx, *cpy; int CW, CH; double cox, coy, mfx, mfy;
    int *ccst = NULL, cnc = 0;
    int pn = drawing_points(text, cscale, 0, sx, sy,
                            &cpx, &cpy, &CW, &CH, &cox, &coy, &mfx, &mfy,
                            &ccst, &cnc);
    cl_ent_t *e = NULL;
    if (pn >= 3 && CW > 0 && CH > 0 && CW <= 8192 && CH <= 8192) {
        uint8_t *mask = poly_fill(cpx, cpy, pn, ccst, cnc, CW, CH);
        if (mask) {
            e = (cl_ent_t *)calloc(1, sizeof *e);
            if (e) {
                e->key = k; e->mask = mask; e->w = CW; e->h = CH;
                e->inv = inv;
                e->ox = (int)floor(mfx); e->oy = (int)floor(mfy);
                e->lru = ++g_cl_lru;
                e->bytes = (size_t)CW * CH + sizeof *e;
                g_cl_bytes += e->bytes;
                e->next = g_cl[h];
                g_cl[h] = e;
            } else free(mask);
        }
    }
    free(cpx); free(cpy); free(ccst);
    while (g_cl_bytes > CL_BYTES_MAX) {
        cl_ent_t *best = NULL, *bestp = NULL;
        for (int i = 0; i < CL_HN; i++)
            for (cl_ent_t *p = NULL, *q = g_cl[i]; q; p = q, q = q->next)
                if (q != e && (!best || q->lru < best->lru)) {
                    best = q; bestp = p;
                }
        if (!best) break;
        if (bestp) bestp->next = best->next;
        else {
            int bi = -1;
            for (int i = 0; i < CL_HN; i++)
                if (g_cl[i] == best) { bi = i; break; }
            if (bi >= 0) g_cl[bi] = best->next;
        }
        g_cl_bytes -= best->bytes;
        free(best->mask); free(best);
    }
    return e;
}

/* ---- the warped+blurred layer cache -----------------------------------
 * Two kinds: kind 0 = the warped, blur-applied FILL (W); kind 1 = the
 * dilated+blurred OUTLINE (D). Sources are identified by content
 * identity: (drawing gen) for drawings, (font ptr, codepoint) for
 * glyphs -- both stable for the source's lifetime and re-stamped on
 * any re-fill, so a stale hit is impossible. The warp matrix is
 * quantized to 1/16 px per element; blur/border to 1/64 px. */
typedef struct wp_ent {
    uint64_t k0, k1;          /* source identity */
    int src_w, src_h;
    uint64_t mkey;            /* quantized matrix + radius */
    uint8_t kind;             /* 0 = W, 1 = D */
    uint8_t *px;
    int w, h;
    double ox, oy;
    uint64_t lru;
    size_t bytes;
    struct wp_ent *next;
} wp_ent_t;
#define WP_HN 2048
#define WP_BYTES_MAX (96u << 20)   /* F58c: 32->96MB (same
                                      * dest-space scaling as
                                      * DR_BYTES_MAX above) */
#define WP_EVICT_BATCH 32      /* amortize the eviction scan */
static wp_ent_t *g_wp[WP_HN];
static size_t g_wp_bytes = 0;
static int    g_wp_n = 0;      /* entry-count bound */
static uint64_t g_wp_lru = 0;

static void wp_drop_all(void)
{
    for (int i = 0; i < WP_HN; i++) {
        wp_ent_t *e = g_wp[i];
        while (e) { wp_ent_t *nx = e->next; free(e->px); free(e); e = nx; }
        g_wp[i] = NULL;
    }
    g_wp_bytes = 0;
    g_wp_n = 0;
}

static uint64_t wp_mkey(const double *fwd, double rad)
{
    /* 6 matrix elements at 1/16 px + the radius at 1/64.
 * the RADIUS term snaps to 0.25px steps (was 1/16px):
     * a \t(blur7->3) ramp changed the key every tick and re-ran
     * the 3-pass box blur on every glyph of every animated line
     * (the ED text's 130-470ms ticks).  0.25px of blur radius is
     * below the halo's own gradient -- the layer visually identical,
     * the ramp now re-renders ~4 times per blur unit. */
    uint64_t k = 0;
    /* F47: TRANSLATION-FREE KEY. The old form hashed all six
     * matrix elements -- including fwd[2]/fwd[5], the translation.
     * A moving glyph (pen flight, animated \pos drift, the confetti
     * \move) changes ONLY the translation per tick, so its layers
     * MISSED every tick and re-warped + re-dilated + re-stored: the
     * (~15ms/pass of pure re-computation of identical ink).  The key
     * now covers the LINEAR part (fwd[0],[1],[3],[4] -- scale and
     * rotation) plus the radius; the translation is applied by the
     * HIT path from the CURRENT matrix (see wp_lookup's txo/tyo) and
     * normalized OUT at store time.  Snaps stay 1/32 (matrix) and
 * 0.25px (radius), verbatim from */
    for (int i = 0; i < 6; i++) {
        if (i == 2 || i == 5) continue;   /* translation: not key state */
        /* snap the MATRIX terms to 1/32 (was 1/16): a
         * \t(fscx 106->85) pop changed fwd[0] by ~0.03/tick and
         * missed the layer cache EVERY tick -- the OP syllable pops
         * re-ran warp+dilate+blur 105-319ms per 20ms tick.  At 1/32
         * a 21% pop lands on ~7 distinct keys; placement math stays
         * exact (the snap merges KEYS; the compose uses the entry's
         * stored layer at the exact anchor).
 * the SCALE side of that snap is NOT placement-exact:
         * a merged key serves a layer warped at the STALE scale
         * (up to 1/64 of the factor) while the pen walk uses the
         * exact fscx -- per letter the ink sits (sf_stale-sf_exact)
         * x glyph-local-ink off its pen: 1.6% x 40px = 0.6px,
         * probe-measured as the residual +0.4..0.6px jumps of the
 * OPSigns flipbook AFTER the translation fix (blob
         * centroid staircase vs the rigid trend).  The scale grid is
         * 1/256 now: the per-letter staleness is 0.2% x 40px =
         * 0.08px (sub-visual); pop bursts re-warp at most once per
         * tick (a tick that changes the scale past a cell boundary
         * misses regardless of the grid -- the cell count bounds
         * the STORES, not the per-tick warp count: a 130-470ms pop
         * stores 7-24 entries per glyph at 1/256 vs 3-10 at 1/32,
         * transient and byte-capped as before). */
        double v = fwd[i] * 256.0;
        int64_t q = (int64_t)(v >= 0 ? v + 0.5 : v - 0.5);
        k = k * 0x100000001B3ULL ^ (uint64_t)q;
        k *= 1099511628211ULL;
    }
    double rads = floor(rad * 4.0 + 0.5) / 4.0;
    /* SIGNED radius quantization. q16() clamps
     * negatives to 0, which silently destroyed the box-be encoding
     * -(1+N) (the key_blur contract at the raster loop): every \beN
     * fill/outline layer shared its warp-cache key with the NO-FILTER
     * (66.27s "wa"): the \blur4 glow partner (radius 0.0) and the
     * \be2 final letter (radius -3.0) quantized to the SAME key, and
     * the final letter consumed the partner's fill layer -- the
     * hollow-letter / missing-ink class.  Positive radii quantize to
     * the same values q16 produced (no churn for the blur classes);
     * negative ones now key per N. */
    int64_t rq = (int64_t)(rads * 65536.0 + (rads >= 0 ? 0.5 : -0.5));
    k ^= (uint64_t)rq * 0x9E3779B97F4A7C15ULL;
    return k;
}

/* F6: splitmix64 finalizer -- the layer caches indexed
 * buckets by (s0 ^ s1 ^ mkey) & mask; with the key snaps
 * whole families of animated layers collide into one bucket and
 * every lookup walks the chain (measured: passes spending hundreds
 * of ms in lookups with every wrapped compute function at ~0).
 * Mix every key part so the bucket spreads. */
static long g_wp_steps, g_wp_steps_hit;  /* census */
static long g_wp_lookups;
static uint64_t assr_mix64(uint64_t x)
{
    x += 0x9E3779B97F4A7C15ULL;
    x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ULL;
    x = (x ^ (x >> 27)) * 0x94D049BB133111EBULL;
    return x ^ (x >> 31);
}

static wp_ent_t *wp_lookup(int kind, uint64_t s0, uint64_t s1,
                           int sw, int sh, uint64_t mkey)
{
    uint64_t h = assr_mix64(s0 ^ assr_mix64(s1) ^ assr_mix64(mkey)
                             ^ assr_mix64((uint64_t)kind * 0x51ED2701u
                                          + ((uint64_t)sw << 20)
                                          + (uint64_t)sh))
                 & (WP_HN - 1);
    g_wp_lookups++;
    int chain = 0;
    for (wp_ent_t *e = g_wp[h]; e; e = e->next) {
        chain++;
        g_wp_steps++;               /* census */
        if (e->kind == (uint8_t)kind && e->k0 == s0 && e->k1 == s1
            && e->src_w == sw && e->src_h == sh && e->mkey == mkey) {
            e->lru = ++g_wp_lru;
            g_wp_steps_hit += chain;
            return e;
        }
    }
    return NULL;
}

static wp_ent_t *wp_store_impl(int kind, uint64_t s0, uint64_t s1,
                          int sw, int sh, uint64_t mkey,
                          uint8_t *px, int w, int h, double ox, double oy);

static wp_ent_t *wp_store(int kind, uint64_t s0, uint64_t s1,
                          int sw, int sh, uint64_t mkey,
                          uint8_t *px, int w, int h, double ox, double oy,
                          double txo, double tyo)
{
    double st0 = assr_now_ms();
    /* F47: normalize the translation OUT of the stored entry
     * -- ox/oy become glyph-local, and wp_lookup's hit path re-adds
     * the caller's CURRENT translation.  Store-side and lookup-side
     * use the SAME (txo,tyo) the caller passes, so a store-followed-
     * by-lookup with an unchanged translation is the identity. */
    wp_ent_t *sr = wp_store_impl(kind, s0, s1, sw, sh, mkey,
                                 px, w, h, ox - txo, oy - tyo);
    g_rp_store += assr_now_ms() - st0;
    return sr;
}

static wp_ent_t *wp_store_impl(int kind, uint64_t s0, uint64_t s1,
                          int sw, int sh, uint64_t mkey,
                          uint8_t *px, int w, int h, double ox, double oy)
{
    wp_ent_t *e = (wp_ent_t *)calloc(1, sizeof *e);
    if (!e) { free(px); return NULL; }
    uint64_t hh = assr_mix64(s0 ^ assr_mix64(s1) ^ assr_mix64(mkey)
                              ^ assr_mix64((uint64_t)kind * 0x51ED2701u
                                           + ((uint64_t)sw << 20)
                                           + (uint64_t)sh))
                  & (WP_HN - 1);
    e->kind = (uint8_t)kind; e->k0 = s0; e->k1 = s1;
    e->src_w = sw; e->src_h = sh; e->mkey = mkey;
    e->px = px; e->w = w; e->h = h; e->ox = ox; e->oy = oy;
    e->lru = ++g_wp_lru;
    e->bytes = (size_t)w * h + sizeof *e;
    g_wp_bytes += e->bytes;
    g_wp_n++;
    e->next = g_wp[hh];
    g_wp[hh] = e;
    /* BATCHED eviction. The old loop did ONE full-table
     * scan (2048 buckets, every chained entry) per EVICTED ENTRY; at
     * the 96MB cap during the confetti storm every new warp store
     * evicted several entries, each with its own scan -- thousands of
     * scans per second of pure overhead, part of the sustained
     * post-storm grind.  One scan now collects the WP_EVICT_BATCH
     * oldest entries and frees them together (the LRU order within a
     * batch is exact); the loop repeats only if still over budget. */
while (g_wp_bytes > WP_BYTES_MAX || g_wp_n > 8192) {
        wp_ent_t *sel[WP_EVICT_BATCH];
        wp_ent_t *tofree[WP_EVICT_BATCH];
        int nsel = 0;
        for (int i = 0; i < WP_EVICT_BATCH; i++) { sel[i] = NULL; tofree[i] = NULL; }
        for (int i = 0; i < WP_HN; i++)
            for (wp_ent_t *q = g_wp[i]; q; q = q->next) {
                if (q == e) continue;
                if (nsel < WP_EVICT_BATCH) {
                    sel[nsel++] = q;
                } else {
                    /* replace the newest of the selected if q is older */
                    int bi = 0;
                    for (int k = 1; k < WP_EVICT_BATCH; k++)
                        if (sel[k]->lru > sel[bi]->lru) bi = k;
                    if (q->lru < sel[bi]->lru) sel[bi] = q;
                }
            }
        if (!nsel) break;
        /* unlink ALL selected first (no frees while chains are walked:
         * a selected entry's predecessor may itself be selected).
         * Pass 1: entries that are chain HEADS.  Pass 2: mid-chain
         * entries (their predecessors' links are intact or already
         * bypassed).  Freed only after every unlink. */
        for (int pass = 0; pass < 2; pass++) {
            for (int k = 0; k < nsel; k++) {
                wp_ent_t *q = sel[k];
                if (!q) continue;
                int bi = -1;
                for (int i = 0; i < WP_HN; i++)
                    if (g_wp[i] == q) { bi = i; break; }
                if (bi >= 0) {
                    g_wp[bi] = q->next;
                    sel[k] = NULL;      /* unlinked; still to free */
                    tofree[k] = q;
                    continue;
                }
                if (pass == 1) {
                    for (int i = 0; i < WP_HN; i++) {
                        for (wp_ent_t *w = g_wp[i]; w; w = w->next)
                            if (w->next == q) {
                                w->next = q->next;
                                sel[k] = NULL;
                                tofree[k] = q;
                                break;
                            }
                        if (!sel[k]) break;
                    }
                }
            }
        }
        for (int k = 0; k < nsel; k++) {
            wp_ent_t *q = tofree[k];
            if (!q) continue;
            g_wp_bytes -= q->bytes;
            g_wp_n--;
            free(q->px); free(q);
        }
    }
    return e;
}

/* drop every raster cache (player teardown / track switch) */
void assr_raster_caches_drop(void);
void assr_raster_caches_drop(void)
{
    dr_drop_all();
    cl_drop_all();
    wp_drop_all();
}

/* ==========================================================================
 * 7. event render + cache + the overlay compositor
 * ========================================================================== */

struct assr_evimg {
    int      ev_idx, bucket;
    uint32_t lru;
    uint8_t  env_cur;        /* F3: compose-time fade factor */
    double   fr_ax, fr_ay;   /* F3: frame anchor (move flight)*/
    int      bx, by, bw, bh;      /* frame-space bbox */
    int      ibx, iby, ibw, ibh;  /* ink bbox inside px
                                   * (post-clip; the compose loop
                                   * touches only this) */
    uint8_t *px;                  /* premultiplied BGRA, bw*bh*4 */
    /* content-addressed sharing + donor placement */
    uint64_t ckey;                /* 0 = per-event/bucket keying
                                   * (animated events never share) */
    double   anchx, anchy;        /* exact frame-space anchor of the
                                   * render (a donor hit shifts the
                                   * receiver by the anchor delta) */
    uint32_t made_ms;             /* the timeline ms this
                                   * ink was rastered at (stale-age
                                   * telemetry: how many ms behind
                                   * the video the composed ink
                                   * is when a deferral paints
                                   * through this entry) */
    uint32_t pin;                 /* F10: pass-generation pin
                                   * -- an entry resolved into the
                                   * phase-2 table must never be
                                   * picked as an eviction victim
                                   * (slot reuse OR byte bound)
                                   * while the composite still
                                   * references it. */
    /* PAINT-THROUGH VALIDATION. made_t is the
     * EVENT-RELATIVE ms this ink was rastered at and gen the
 * cache generation (seek epoch) it belongs to. The 
     * stale paint-through picked the max-LRU px entry of the
 * event with NO time validation: after F11 kept
     * animated entries across seeks, a deferred event composed
     * report: "subtitles that appeared previously in playback
     * would appear randomly"), and a prewarm entry (rendered for
     * a FUTURE bucket, touched last, so max-LRU) painted ink from
     * a state playback has not reached yet.  The defer scans now
     * reject both classes via stale_ok() below. */
    uint32_t gen;
    int      made_t;
};

/* 24 -> 128. The flipbook stack runs ~28 concurrent events;
 * with 24 slots the LRU evicted round-robin every render and the
 * expensive events re-rasterized each tick. The 64MB byte bound
 * still governs the real footprint.
 * 128 -> 320. The 73.4s clip-slice cluster runs ~103
 * CONCURRENT static events; the animated \fad lines beside them
 * allocate a fresh cache entry per 20ms bucket, and with 107 actives
 * + bucket entries the 128-slot LRU evicted the live statics in
 * round-robin -- every ~420ms the whole slice stack re-rasterized at
 * once (35-40ms stall, the "subtitles fall behind" beat).  Dead
 * buckets are now RELEASED (cache_release_dead below) so the live
 * set is what actually occupies slots; 320 covers the 58.1s stack's
 * peak concurrent set with the byte bound still governing memory. */
#define ASSR_CACHE_MAX 4096   /* the storm needs ~1600
                              * concurrent entries; 320 evicted 4
                              * of 5 live rasters every pass.
                              * ending peaks at 2231 CONCURRENT live
                              * confetti events (measured, storm rig
                              * 1388-1394s): at 2048 the slot cap sat
                              * below the live set and every
                              * cache_put past the cap evicted the LRU
                              * -- which, under the F44 adaptive cap's
                              * ~400 fresh rasters/tick fill rate, was
                              * a LIVE entry -- so the storm re-rendered
                              * its own tail forever (rast ~15ms every
                              * pass, wpm=10k/0 hits).  4096 holds the
                              * peak with headroom for the statics;
                              * the 64MB byte bound still governs the
                              * real footprint (confetti rasters are
                              * tiny). */
/* entry-count caps alone were a 200MB bomb on full-frame
 * sign events (24 x 8.3MB); the byte cap bounds the real footprint */
#define ASSR_CACHE_BYTES (64u << 20)
/* F58d: the EFFECTIVE cap scales with the render canvas.
 * At dest-space rendering a 1440p canvas holds 1.78x the bytes per
 * event bitmap (4K: 4x), so the fixed 64MB held only ~5 GF sign
 * entries -- the 17-frame flipbook evicted its own live entries,
 * re-rendered (32-64ms each), blew the 16ms onset budget, deferred,
 * and painted ABSENT: the flicker rig measured 19 flashes at 1440p
 * (16 at 4K) on the GF draw window, 0 at 1080p.  The cap expresses
 * "bytes per display pixel" (64MB / 2.07MP = ~30 B/px): 110MB at
 * 1440p, 249MB at 4K -- large but bounded, content-keyed, and
 * freed on any resize/seek. */
static size_t assr_cache_bytes_effective(int w, int h)
{
    double px = (double)w * (double)h;
    if (px < 1.0) px = 1.0;
    size_t cap = (size_t)(30.0 * px);
    if (cap < ASSR_CACHE_BYTES) cap = ASSR_CACHE_BYTES;
    return cap;
}
/* per-pass WALL budget for fresh rasters (the storm-seek
 * onset freeze: 1307-event landing measured 278ms in one pass).
 * 12ms keeps every worker tick inside one 60Hz frame slot while the
 * storm fills in over a handful of ticks; only engages above 48
 * concurrent cache-missed events (normal dialogue never sees it). */
#define ASSR_ONSET_BUDGET_MS 16  /* the pass mean is 8-12ms at a 20ms tick; 16ms uses the headroom to cut the rotation delay */
/* F56: THE BURST-ADAPTIVE ONSET BUDGET. The kon4 corpus
 * (K-On! ep 4 OP, 2584 snowflake \p1 particles + 34-letter pop-in
 * words, bursts of 66-70 events born within one 40ms bucket every
 * ~300-600ms) exposed the flat 16ms budget as the "particles go in
 * random places (go crazy)" UX: each burst painted only ~7-8 events
 * on its birth tick (16ms wall / ~1.6ms per 16x-supersampled fs95
 * letter raster = ~10 letters, less after ev44's one-time 11.8ms
 * font-realize), then filled over ~4 worker ticks while the previous
 * burst's events were already fading out -- the OP never finished a
 * word before the next syllable landed, so the screen showed a
 * random, ever-changing subset of the swarm (measured: painted 7/66
 * at the birth tick, catch-up 7->45->54->78 over 160ms; placement
 * itself was pixel-exact-class once painted -- an 8px-grid A/B vs
 * the libass oracle agreed 98.9% at zero shift -- so the defect was
 * pure onset starvation, never misplacement).
 * The burst rule: when the pass's cache-MISSED pending set is
 * storm-sized (>= 32 events) AND the events are all cheap-class
 * (per-event last-measured render <= ASSR_CHEAP_MS, first sight
 * included), the pass may spend up to 40ms of wall on fresh rasters
 * -- two 20ms worker slots, the same trade a reference player makes
 * (it blocks one frame to paint the whole word) -- and the NEXT
 * passes run at their steady ~4-5ms (all cache hits; measured
 * post-catch-up passes on this corpus: 4.5ms, rast=0).  Expensive
 * banners mixed into a pending set keep the flat 16ms (their
 * 6-9ms rasters genuinely cannot be batched); normal dialogue never
 * sees any of this (the gate stays n_act > 8 + miss >= 32). */
#define ASSR_ONSET_BURST_MS 40
/* F49: the fresh-render class boundary. <= 0.5ms renders are
 * the confetti/vector-dot class (~0.05ms each) -- cheap enough that
 * the elapsed budget alone governs them; above it sits the banner /
 * lyric / drawing class the F44-style cap exists to guard. */
#define ASSR_CHEAP_MS 0.5
/* F52: an expensive-class fresh render may only START in the
 * first 6ms of the pass (headroom for its ~10ms render + the walk +
 * compose inside one 20ms tick). */
#define ASSR_EXP_START_MS 6.0
/* THE frx/fry PERSPECTIVE CAMERA DISTANCES. Black-box
 * calibrated against the libass oracle (hgrid4 grid probes + the
 * frx5/frx10/frx20 sweeps at org(960,-100) and org(960,1180)):
 * the divide is w = 1 + x*sin(fry)/PSPD_X - y*sin(frx)/PSPD_Y,
 * org-relative, applied before the frz rotation.  The two axes
 * carry different effective distances in the oracle's projection
 * (a single-d fit could not close both axes); these are the values
 * that reproduced the grid probes. See the note at the bbox
 * pass for the full measurement history. */
/* THE CAMERA DISTANCE, RE-MEASURED CLEANLY. The 
 * fit (520/340, one distance per axis) came from grid probes whose
 * reference points sat near the anchors -- the model could not be told
 * apart from the true one there.  Distant-org ladder probes
 * (frx3/5/7/10 @ org(960,-100), fry10 @ org(100,-100), fitted on ink
 * CENTERS and glyph SIZES) all land at P = 305.5..310.5 on BOTH axes:
 *   z = ly*sin(frx) - lx*sin(fry)      (org-relative, pre-rotation)
 *   s = P / (P - z)                    (both axes, one constant)
 *   lx' = lx*cos(fry)*s ; ly' = ly*cos(frx)*s
 * (frx10@org(960,-100): s=1.563 -> center y885.8 vs oracle 885, X
 * 42*s=65.6 vs 65; frx5: s=1.223, P=305.5; frx3: P=306.1; frx7:
 * P=308.3; fry10: the X scale 0.856 and the Y center both fit P=310).
 * A glyph whose z crosses P is behind the camera and vanishes (the
 * frx30 probe: oracle paints nothing) -- the raster skips it. */
#define ASSR_PSPD 314.0
/* THE 3D PERSPECTIVE, AS ONE MATRIX. Black-box fit
 * against the libass oracle on construct probes (frx10+fry10,
 * +-frz347.2, org(852,-4), anchor 590px out: centers reproduced to
 * <1px; cross-validated on fry10-only and the frx ladder):
 *   M = Ry(fry) @ Rx(frx) @ Rz(-frz_screen)
 *   X = M00*x + M01*y ; Y = M10*x + M11*y ; Z = M20*x + M21*y
 *   w = 1 - Z/P ; dst = (X/w, Y/w)          [org-relative]
 * Pure frz: Rz's third row is [0,0,1] -> Z=0 -> no divide (frz
 * alone never perspectives -- matches every prior probe).  Pure frx:
 * Z = y*sin(frx); pure fry: Z = -x*sin(fry) (the two single-axis
 * ladders that the per-axis model was fit on and could not
 * extend: the CROSS TERMS of Ry@Rx are what the old engine missed,
 * 20-70px on the combined constructs).  Z >= P*0.98 is behind the
 * camera (the oracle paints nothing there). */
static void s314_mat(double frx, double fry, double frz_screen,
                     double M[3][3])
{
    double rx = frx * 3.14159265358979 / 180.0;
    double ry = fry * 3.14159265358979 / 180.0;
    double rz = -frz_screen * 3.14159265358979 / 180.0;
    double cx = cos(rx), sx = sin(rx);
    double cy = cos(ry), sy = sin(ry);
    double cz = cos(rz), sz = sin(rz);
    /* Ry = [cy 0 sy; 0 1 0; -sy 0 cy]
     * Rx = [1 0 0; 0 cx -sx; 0 sx cx]
     * Rz = [cz -sz 0; sz cz 0; 0 0 1]
     * M = Ry @ Rx @ Rz (Rx @ Rz first) */
    double A[3][3];   /* Rx @ Rz */
    A[0][0] = cz;        A[0][1] = -sz;       A[0][2] = 0.0;
    A[1][0] = cx * sz;   A[1][1] = cx * cz;   A[1][2] = -sx;
    A[2][0] = sx * sz;   A[2][1] = sx * cz;   A[2][2] = cx;
    M[0][0] = cy * A[0][0] + sy * A[2][0];
    M[0][1] = cy * A[0][1] + sy * A[2][1];
    M[0][2] = cy * A[0][2] + sy * A[2][2];
    M[1][0] = A[1][0];
    M[1][1] = A[1][1];
    M[1][2] = A[1][2];
    M[2][0] = -sy * A[0][0] + cy * A[2][0];
    M[2][1] = -sy * A[0][1] + cy * A[2][1];
    M[2][2] = -sy * A[0][2] + cy * A[2][2];
}
/* rig knob: disable deferral entirely (A/B ground truth) */
int assr_ab_budget_off = 0;
/* rig knob: clamp the onset budget (ms). 0 = the
 * compile-time default.  The budget is WALL-TIME based, so under
 * machine load the defer set differs run-to-run -- a rig that needs
 * the stale path deterministically engaged (the ghostproof A/B) sets
 * ASSR_ONSET_BUDGET_OVERRIDE_MS=1: every pass past the first render
 * defers, the fill never completes, and every composed pixel comes
 * from a paint-through or an absent -- the ghost class at maximum
 * stress, algorithmically reproducible.  Ships inert (checked once,
 * getenv on the worker). */
static int assr_budget_override_ms = -1;
static int assr_budget_ms(void)
{
    if (assr_budget_override_ms < 0) {
        const char *e = getenv("ASSR_ONSET_BUDGET_OVERRIDE_MS");
        assr_budget_override_ms = (e && atoi(e) > 0) ? atoi(e) : 0;
    }
    return assr_budget_override_ms;
}
static uint32_t g_evimg_lru = 0;
/* BRAN_DEBUG_ACT -- audit-only knob (the BRAN_ASSDUMP
 * pattern): prints per-event compose decisions + prewarm lines. */
static int g_dbg_act = -1;
static assr_script_t *g_dbg_last_sc;   /* rig */
long assr_dbg_defer_rot(void);
long assr_dbg_defer_rot(void)
{
    return g_dbg_last_sc ? (long)g_dbg_last_sc->defer_rot : -1;
}

/* PROFILING (BRAN_PASSPROF=1, audit-only): per-pass phase
 * timers. The field log showed passes of 300-3000ms with
 * act=0 -- the SUBLAG pass mean cannot say WHERE a pass spends
 * itself. These timers split it: pre (act build+sort+serial walk),
 * rel (gate-to-compose: purge+memset+cache_release_dead), rast
 * (fresh render_event calls), dscan (paint-through candidate scans),
 * pws/pwr (prewarm search walk / prewarm render), bound (cache_bound
 * evictions), seekinv (seek_invalidate_now), and the rest is the
 * compose blit. Printed only when a pass totals >25ms. */
static int g_pp_on = -1;
static int g_colorq_off = -1;   /* BRAN_ASS_COLORQ=0 A/B */
static double g_pp_pre, g_pp_rel, g_pp_rast, g_pp_dscan,
              g_pp_pwsearch, g_pp_pwrender, g_pp_bound, g_pp_seekinv;
static double g_pp_top1_ms, g_pp_top2_ms;   /* slowest rasters */
static int    g_pp_top1_ev, g_pp_top2_ev;
static void pp_reset(void)
{
    g_pp_pre = g_pp_rel = g_pp_rast = g_pp_dscan = 0;
    g_pp_pwsearch = g_pp_pwrender = g_pp_bound = g_pp_seekinv = 0;
    g_pp_top1_ms = g_pp_top2_ms = 0;
    g_pp_top1_ev = g_pp_top2_ev = -1;
}
static void pp_report(const char *kind, int now_ms, int n_act,
                      int painted, double dpass)
{
    if (g_pp_on != 1) return;
    double tot = g_pp_pre + g_pp_rel + g_pp_seekinv
               + g_pp_rast + g_pp_dscan + g_pp_pwsearch
               + g_pp_pwrender + g_pp_bound + dpass;
    if (tot < 25.0) return;
    fprintf(stderr,
        "PASSPROF %s t=%d n_act=%d painted=%d | pre=%.1f rel=%.1f "
        "rast=%.1f dscan=%.1f pws=%.1f pwr=%.1f bound=%.1f "
        "seekinv=%.1f dpass=%.1f | tot=%.1fms | top1=ev%d:%.1fms "
        "top2=ev%d:%.1fms\n",
        kind, now_ms, n_act, painted,
        g_pp_pre, g_pp_rel, g_pp_rast, g_pp_dscan,
        g_pp_pwsearch, g_pp_pwrender, g_pp_bound,
        g_pp_seekinv, dpass, tot,
        g_pp_top1_ev, g_pp_top1_ms, g_pp_top2_ev, g_pp_top2_ms);
}

/* free every cached image (also the assr_free_script path) */
static void assr_cache_purge(assr_script_t *sc)
{
    if (!sc) return;
    for (int i = 0; i < sc->img_cache_n; i++)
        free(sc->img_cache[i].px);
    sc_hidx_reset(sc);
    free(sc->ck_keys); sc->ck_keys = NULL;
    free(sc->ck_ent); sc->ck_ent = NULL;
    sc->ck_n = sc->ck_cap = 0;
    /* F28 */
    free(sc->ckl_key); sc->ckl_key = NULL;
    free(sc->ckl_end); sc->ckl_end = NULL;
    sc->ckl_n = sc->ckl_cap = 0;
    free(sc->defer_age); sc->defer_age = NULL;
    sc->n_defer_age_cap = 0;
    free(sc->img_cache);
    sc->img_cache = NULL;
    sc->img_cache_n = sc->img_cache_cap = 0;
    sc->last_serial = -1;
}

/* paint one coverage shape into the event bitmap with a solid colour.
 * (bx0, by0): world origin of the event bitmap; (sx0, sy0): world
 * origin of the shape; env: 0..255 fade envelope. */
static void paint_layer_impl(uint8_t *dst, int bw, int bh, int bx0, int by0,
                        const uint8_t *shape, int sw, int sh,
                        double sx0, double sy0,
                        uint8_t r, uint8_t g, uint8_t b, uint8_t ca,
                        int env);

static void paint_layer(uint8_t *dst, int bw, int bh, int bx0, int by0,
                        const uint8_t *shape, int sw, int sh,
                        double sx0, double sy0,
                        uint8_t r, uint8_t g, uint8_t b, uint8_t ca,
                        int env)
{
    double pt0 = assr_now_ms();
    paint_layer_impl(dst, bw, bh, bx0, by0, shape, sw, sh, sx0, sy0,
                     r, g, b, ca, env);
    g_rp_paint += assr_now_ms() - pt0;
}

/* F21: the \kf sweep fill -- paint_layer bounded to
 * [cx0, cx1) in EVENT-BITMAP x (the fill boundary inside a partially
 * sung syllable: c1 left of the boundary, c2 right of it). */
static void paint_layer_xclip(uint8_t *dst, int bw, int bh,
                              int bx0, int by0,
                              const uint8_t *shape, int sw, int sh,
                              double sx0, double sy0,
                              uint8_t r, uint8_t g, uint8_t b, uint8_t ca,
                              int env, double cx0, double cx1)
{
    if (!dst || !shape || sw <= 0 || sh <= 0 || env <= 0) return;
    if (cx1 <= cx0) return;
    double dx = sx0 - (double)bx0, dy = sy0 - (double)by0;
    int x0 = (int)floor(dx), y0 = (int)floor(dy);
    int x1 = (int)ceil(dx) + sw, y1 = (int)ceil(dy) + sh;
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > bw) x1 = bw;
    if (y1 > bh) y1 = bh;
    int amul = ((255 - ca) * env + 127) / 255;
    if (amul <= 0) return;
    /* event-bitmap clip bounds (bx0 is the bitmap's event origin) */
    double ex0 = cx0 - (double)bx0, ex1 = cx1 - (double)bx0;
    for (int y = y0; y < y1; y++) {
        double fy = y - dy;
        /* ZERO-PADDED BILINEAR (the \kf sweep
         * twin of the note in paint_layer_impl).  Outside the shape
         * there is NO ink: the taps are zero, never the edge. */
        int iy = (int)floor(fy);
        double cyt = fy - (double)iy;
        int yin0 = (iy >= 0 && iy < sh);
        int yin1 = (iy + 1 >= 0 && iy + 1 < sh);
        const uint8_t *row0 = yin0 ? shape + (size_t)iy * sw : NULL;
        const uint8_t *row1 = yin1 ? shape + (size_t)(iy + 1) * sw : NULL;
        for (int x = x0; x < x1; x++) {
            if ((double)x < ex0 || (double)x + 1.0 > ex1) continue;
            double fx = x - dx;
            int ix = (int)floor(fx);
            double cxt = fx - (double)ix;
            int xin0 = (ix >= 0 && ix < sw);
            int xin1 = (ix + 1 >= 0 && ix + 1 < sw);
            double a = (row0 && xin0) ? row0[ix] : 0.0;
            double b2 = (row0 && xin1) ? row0[ix + 1] : 0.0;
            double c = (row1 && xin0) ? row1[ix] : 0.0;
            double d = (row1 && xin1) ? row1[ix + 1] : 0.0;
            double v = (a * (1.0 - cxt) + b2 * cxt) * (1.0 - cyt)
                     + (c * (1.0 - cxt) + d * cxt) * cyt;
            unsigned cv = (unsigned)(v + 0.5);
            if (!cv) continue;
            unsigned sa = (cv * (unsigned)amul + 127) / 255;
            if (sa >= 255) {
                dst[(y * bw + x) * 4 + 0] = b;
                dst[(y * bw + x) * 4 + 1] = g;
                dst[(y * bw + x) * 4 + 2] = r;
                dst[(y * bw + x) * 4 + 3] = 255;
                continue;
            }
            uint8_t *D = dst + (y * bw + x) * 4;
            unsigned inv = 255 - sa;
            D[0] = (uint8_t)((b * sa + D[0] * inv + 127) / 255);
            D[1] = (uint8_t)((g * sa + D[1] * inv + 127) / 255);
            D[2] = (uint8_t)((r * sa + D[2] * inv + 127) / 255);
            /* F27: (sa * 255 + D[3] * inv + 127) / 255 -- the
             * source-over alpha.  The old form dropped the *255 on sa
             * (paint_layer_impl has it right), so every \kf sweep-
             * boundary pixel painted by this pass had its alpha
             * collapsed to ~sa/255 of the true composite while the RGB
             * channels over-composited at full weight: bright premul
             * pixels at alpha ~1..30 all along the karaoke fill edge
             * (measured: 1359 violations in one Chotto event bitmap,
             * e.g. (253,251,255) at alpha 11 -- arithmetically
             * pre=(218,164,244,244), sa=244 -> D[3]=11 instead of 244).
             * On screen that reads as the outline/fill color BLEEDING
 * out of the text edge (the report), worst through
             * any window-size resample where the ghost rgb spreads to
             * neighbors. */
            D[3] = (uint8_t)((sa * 255 + D[3] * inv + 127) / 255);
        }
    }
}

static void paint_layer_impl(uint8_t *dst, int bw, int bh, int bx0, int by0,
                        const uint8_t *shape, int sw, int sh,
                        double sx0, double sy0,
                        uint8_t r, uint8_t g, uint8_t b, uint8_t ca,
                        int env)
{
    if (!dst || !shape || sw <= 0 || sh <= 0 || env <= 0) return;
    /* the shape's placement in event-bitmap coords */
    double dx = sx0 - (double)bx0, dy = sy0 - (double)by0;
    int x0 = (int)floor(dx), y0 = (int)floor(dy);
    int x1 = (int)ceil(dx) + sw, y1 = (int)ceil(dy) + sh;
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > bw) x1 = bw;
    if (y1 > bh) y1 = bh;
    int amul = ((255 - ca) * env + 127) / 255;   /* 0..255 opacity */
    if (amul <= 0) return;
    /* F57d: INTEGRAL-PLACEMENT FAST PATH. The GF sign
     * draws measured paint_layer 16-23ms per event: every pixel ran
     * the DOUBLE bilinear branch (fx - ix, 4 loads, 8 FMA) because
     * the fractional test (cxt > 0.01 || cyt > 0.01) was evaluated
     * per pixel.  When the placement offset is integral (dx, dy
     * whole numbers -- the common snapped-translation case: F47
     * floors the pen, the identity warp snaps to integers), cxt and
     * cyt are identically zero for EVERY pixel: hoist the test once
     * and run a coverage-only loop (read cv, blend, write -- no
     * doubles).  Fractional placements keep the exact old loop. */
    int integral = (dx == floor(dx)) && (dy == floor(dy));
    if (integral) {
        for (int y = y0; y < y1; y++) {
            uint8_t *drow = dst + (size_t)y * bw * 4;
            /* the shape row for this dst row (integral dy: exact).
             * F57d FIX: the pre-F57d loop CLAMPED the source row
             * index into [0, sh-1] -- a dst row just outside the
             * shape's y-span still painted the shape's EDGE row
 * ( parity class, part of the GF t=78s ink:
             * 6.3k px).  Replicate the clamp; skipping it lost
             * the edge smear. */
            int sy = y - (int)dy;
            if (sy < 0) sy = 0;
            if (sy >= sh) sy = sh - 1;
            const uint8_t *shaperow = shape + (size_t)sy * sw;
            for (int x = x0; x < x1; x++) {
                int sx = x - (int)dx;
                if (sx < 0) sx = 0;
                if (sx >= sw) sx = sw - 1;
                unsigned cv = shaperow[sx];
                if (!cv) continue;
                unsigned sa = (cv * (unsigned)amul + 127) / 255;
                if (sa >= 255) {
                    drow[(size_t)x * 4 + 0] = b;
                    drow[(size_t)x * 4 + 1] = g;
                    drow[(size_t)x * 4 + 2] = r;
                    drow[(size_t)x * 4 + 3] = 255;
                    continue;
                }
                uint8_t *D = drow + (size_t)x * 4;
                unsigned inv = 255 - sa;
                D[0] = (uint8_t)((b * sa + D[0] * inv + 127) / 255);
                D[1] = (uint8_t)((g * sa + D[1] * inv + 127) / 255);
                D[2] = (uint8_t)((r * sa + D[2] * inv + 127) / 255);
                D[3] = (uint8_t)((sa * 255 + D[3] * inv + 127) / 255);
            }
        }
        return;
    }
    for (int y = y0; y < y1; y++) {
        double fy = y - dy;
        /* ZERO-PADDED BILINEAR. The old loop
         * clamped the source index into [0, sw-1] x [0, sh-1] and kept
         * the fractional part, so a destination pixel whose sample
         * point falls OUTSIDE the shape painted the shape's edge row
         * and column at full strength -- one extra pixel of ink on
         * every side of every layer, and (for a negative fraction) a
         * linear EXTRAPOLATION that can leave the [0,255] range (the
         * cyan fringes).  A 1px white fringe outside the fill lands
         * ink escapes the outline".  Outside the shape there is NO
         * ink: the taps are zero, never the edge. */
        int iy = (int)floor(fy);
        double cyt = fy - (double)iy;
        int yin0 = (iy >= 0 && iy < sh);
        int yin1 = (iy + 1 >= 0 && iy + 1 < sh);
        const uint8_t *row0 = yin0 ? shape + (size_t)iy * sw : NULL;
        const uint8_t *row1 = yin1 ? shape + (size_t)(iy + 1) * sw : NULL;
        for (int x = x0; x < x1; x++) {
            double fx = x - dx;
            int ix = (int)floor(fx);
            double cxt = fx - (double)ix;
            int xin0 = (ix >= 0 && ix < sw);
            int xin1 = (ix + 1 >= 0 && ix + 1 < sw);
            double a = (row0 && xin0) ? row0[ix] : 0.0;
            double b2 = (row0 && xin1) ? row0[ix + 1] : 0.0;
            double c = (row1 && xin0) ? row1[ix] : 0.0;
            double d = (row1 && xin1) ? row1[ix + 1] : 0.0;
            double v = (a * (1.0 - cxt) + b2 * cxt) * (1.0 - cyt)
                     + (c * (1.0 - cxt) + d * cxt) * cyt;
            unsigned cv = (unsigned)(v + 0.5);
            if (!cv) continue;
            unsigned sa = (cv * (unsigned)amul + 127) / 255;
            if (sa >= 255) {
                dst[(y * bw + x) * 4 + 0] = b;
                dst[(y * bw + x) * 4 + 1] = g;
                dst[(y * bw + x) * 4 + 2] = r;
                dst[(y * bw + x) * 4 + 3] = 255;
                continue;
            }
            uint8_t *D = dst + (y * bw + x) * 4;
            unsigned inv = 255 - sa;
            D[0] = (uint8_t)((b * sa + D[0] * inv + 127) / 255);
            D[1] = (uint8_t)((g * sa + D[1] * inv + 127) / 255);
            D[2] = (uint8_t)((r * sa + D[2] * inv + 127) / 255);
            D[3] = (uint8_t)((sa * 255 + D[3] * inv + 127) / 255);
        }
    }
}

/* parse a drawing's command text into a normalized point list
 * (bitmap-local frame px) + its bbox size (gw x gh).  Returns pts.
 * *ocst receives an int array of contour START indices
 * (one per 'm'/'n' subpath) and *onc their count -- poly_fill closes
 * each contour onto its own start instead of ringing the union. */
typedef struct { double *x, *y; int n; int gw, gh; } assr_dpts_t;

static int drawing_points(const char *txt, int dscale, int pbo,
                          double sx, double sy,
                          double **ox, double **oy, int *gw, int *gh,
                          double *gox, double *goy,
                          double *min_fx, double *min_fy,
                          int **ocst, int *onc)
{
    /* outputs are ALWAYS initialized. Every early return
     * below (NULL text, malloc fail, 0 points, oversize) used to leave
     * *ox/*oy/*gw/*gh unset, and BOTH callers (dr_lookup, cl_lookup)
     * free the point arrays unconditionally -- free() on wild stack
     * garbage.  The repro: {\clip(} (unclosed paren) stores the junk
     * path "}..." from past the block end, drawing_points returns 0
     * points, and cl_lookup's free(cpx) page-faults (0xFFFF.. read on
     * the rig; a heap-looping "hang" on real Windows).  NULL outs make
     * the callers' free() a no-op and their pn<3 guard skip. */
    if (ox) *ox = NULL;
    if (oy) *oy = NULL;
    if (gw) *gw = 0;
    if (gh) *gh = 0;
    if (!txt) return 0;
    /* \p<scale>: coordinates divide by 2^(scale-1) -- \p1 keeps the
     * raw values, \p2 halves them, ... (format spec; the old
     * 2^scale halved everything, half-size drawings)
 * the scale is clamped at block_draw_scan (<= 23); the
     * same clamp here makes the shift well-defined even when a
     * caller passes a raw value. */
    if (dscale > 23) dscale = 23;
    if (dscale < 0) dscale = 0;
    double div = (double)(1 << (dscale > 1 ? dscale - 1 : 0));
    int cap = 64, n = 0;
    double *px = (double *)malloc(sizeof(double) * cap);
    double *py = (double *)malloc(sizeof(double) * cap);
    int ccap = 16, nc = 0;
    int *cst = (int *)malloc(sizeof(int) * ccap);
    if (!px || !py || !cst) {
        free(px); free(py); free(cst);
        return 0;
    }
    if (onc) *onc = 0;
    if (ocst) *ocst = NULL;
    double cx = 0, cy = 0;              /* current point (script px) */
    double sx0 = 0, sy0 = 0, sxs = 0, sys = 0;  /* spline pts */
    int spline = 0;
    const char *q = txt;
    char cmd = 'm';
    while (q && *q) {
        while (*q == ' ' || *q == '\t' || *q == '\r' || *q == '\n') q++;
        if (!*q) break;
        if ((*q >= 'a' && *q <= 'z') || (*q >= 'A' && *q <= 'Z')) {
            cmd = (char)(*q++ | 0x20);
            if (cmd == 'm' || cmd == 'n') {
                /* 1 coord pair */
                char *e = NULL;
                double a = strtod(q, &e);
                if (e == q || !(a > -1e30 && a < 1e30)) break; 
                q = e; while (*q == ' ') q++;
                double b2 = strtod(q, &e);
                if (e == q || !(b2 > -1e30 && b2 < 1e30)) break; 
                q = e;
                cx = a; cy = b2;
                if (n + 1 > cap) {
                    int ncap = cap * 2;
                    double *nx = (double *)realloc(px, sizeof(double)*ncap);
                    double *ny = nx ? (double *)realloc(py, sizeof(double)*ncap) : NULL;
                    if (!nx || !ny) {
                        free(nx ? nx : px);
                        free(ny ? ny : py);
                        free(cst);
                        return 0;
                    }
                    px = nx; py = ny; cap = ncap;
                }
                px[n] = cx; py[n] = cy; n++;
                if (nc + 1 > ccap) {
                    int xcap = ccap * 2;
                    int *xst = (int *)realloc(cst, sizeof(int) * xcap);
                    if (!xst) { free(px); free(py); free(cst); return 0; }
                    cst = xst; ccap = xcap;
                }
                cst[nc++] = n - 1;
            } else if (cmd == 'l') {
                /* pairs until the next letter */
                for (;;) {
                    char *e = NULL;
                    double a = strtod(q, &e);
                    if (e == q || !(a > -1e30 && a < 1e30)) break; 
                    q = e; while (*q == ' ') q++;
                    double b2 = strtod(q, &e);
                    if (e == q || !(b2 > -1e30 && b2 < 1e30)) break; 
                    q = e;
                    cx = a; cy = b2;
                    if (n + 1 > cap) {
                        int ncap = cap * 2;
                        double *nx = (double*)realloc(px,sizeof(double)*ncap);
                        double *ny = nx ? (double *)realloc(py, sizeof(double)*ncap) : NULL;
                        if (!nx || !ny) {
                            free(nx ? nx : px);
                            free(ny ? ny : py);
                            free(cst);
                            return 0;
                        }
                        px = nx; py = ny; cap = ncap;
                    }
                    px[n] = cx; py[n] = cy; n++;
                    while (*q == ' ') q++;
                    if (*q && ((*q >= 'a' && *q <= 'z') ||
                               (*q >= 'A' && *q <= 'Z'))) break;
                }
            } else if (cmd == 'b') {
                /* cubic bezier segments: 6 numbers each, repeating
                 * until the next command letter (trailing groups
                 * continue the curve -- the format rule) */
                for (;;) {
                double p[6]; int got = 0;
                for (int k = 0; k < 6; k++) {
                    char *e = NULL;
                    double v = strtod(q, &e);
                    if (e == q) break;
                    if (!(v > -1e30 && v < 1e30)) { got = 0; break; } 
                    q = e; while (*q == ' ') q++;
                    p[got++] = v;
                }
                if (got < 6) break;
                {
                    int steps = 16;
                    for (int s2 = 1; s2 <= steps; s2++) {
                        double t = (double)s2 / steps, u = 1 - t;
                        double bx2 = u*u*u*cx + 3*u*u*t*p[0]
                                   + 3*u*t*t*p[2] + t*t*t*p[4];
                        double by2 = u*u*u*cy + 3*u*u*t*p[1]
                                   + 3*u*t*t*p[3] + t*t*t*p[5];
                        if (n + 1 > cap) {
                            int ncap = cap * 2;
                            double *nx=(double*)realloc(px,sizeof(double)*ncap);
                            double *ny = nx ? (double *)realloc(py, sizeof(double)*ncap) : NULL;
                            if (!nx || !ny) {
                                free(nx ? nx : px);
                                free(ny ? ny : py);
                                free(cst);
                                return 0;
                            }
                            px = nx; py = ny; cap = ncap;
                        }
                        px[n] = bx2; py[n] = by2; n++;
                    }
                    cx = p[4]; cy = p[5];
                }
                while (*q == ' ') q++;
                if (*q && ((*q >= 'a' && *q <= 'z') ||
                           (*q >= 'A' && *q <= 'Z'))) break;
                }
            } else if (cmd == 's' || cmd == 'p' || cmd == 'c') {
                /* b-spline family: approximate 's' as a smooth curve
                 * through the control points (Catmull-Rom), 'p'
                 * extends it, 'c' closes.  Rare in modern files. */
                if (cmd == 's') { spline = 1; sx0 = cx; sy0 = cy; sxs = 0; }
                for (;;) {
                    char *e = NULL;
                    double a = strtod(q, &e);
                    if (e == q || !(a > -1e30 && a < 1e30)) break; 
                    q = e; while (*q == ' ') q++;
                    double b2 = strtod(q, &e);
                    if (e == q || !(b2 > -1e30 && b2 < 1e30)) break; 
                    q = e;
                    /* naive: treat spline control points as line
                     * points (documented approximation) */
                    if (n + 1 > cap) {
                        int ncap = cap * 2;
                        double *nx=(double*)realloc(px,sizeof(double)*ncap);
                        double *ny = nx ? (double *)realloc(py, sizeof(double)*ncap) : NULL;
                        if (!nx || !ny) {
                            free(nx ? nx : px);
                            free(ny ? ny : py);
                            free(cst);
                            return 0;
                        }
                        px = nx; py = ny; cap = ncap;
                    }
                    cx = a; cy = b2;
                    px[n] = cx; py[n] = cy; n++;
                    while (*q == ' ') q++;
                    if (*q && ((*q >= 'a' && *q <= 'z') ||
                               (*q >= 'A' && *q <= 'Z'))) break;
                }
                (void)spline; (void)sx0; (void)sy0; (void)sxs; (void)sys;
            }
            continue;
        }
        q++;   /* stray token: skip */
    }
    if (n < 1) { free(px); free(py); free(cst); return 0; }
    /* normalize to bitmap-local frame px */
    double minx = 1e30, miny = 1e30, maxx = -1e30, maxy = -1e30;
    for (int i = 0; i < n; i++) {
        if (px[i] < minx) minx = px[i];
        if (px[i] > maxx) maxx = px[i];
        if (py[i] < miny) miny = py[i];
        if (py[i] > maxy) maxy = py[i];
    }
    int W = (int)((maxx - minx) / div * sx + 1.0);
    int H = (int)((maxy - miny) / div * sy + 1.0);
    if (W < 1) W = 1;
    if (H < 1) H = 1;
    if (W > 8192 || H > 8192 || (double)W * (double)H > 32.0e6) {
        free(px); free(py); free(cst);
        return 0;
    }
    for (int i = 0; i < n; i++) {
        px[i] = (px[i] - minx) / div * sx;
        py[i] = (py[i] - miny) / div * sy;
    }
    *ox = px; *oy = py;
    *gw = W; *gh = H;
    /* NOTE, CLOSED IN F23: the reference places a
     * drawing's RAW coordinate space as a box -- x=0 at (anchor_x -
     * W/2), y=0 at (anchor_y - H), +x right, +y down, no bbox
     * normalization.  Black-box probes: rect at draw x 100..220 y
     * 0..120 \pos(960,540) an2 -> reference x1010-1109 y420-539
     * (= anchor + draw - (W/2,H)); the real L7633 (x 47.76..776.16,
     * y 148.03..317.83, \pos(831.42,189.71)) -> reference y167-336
     * x516-1239, same rule.  Our normalized gox=0/goy=-H matches
     * whenever minx=miny=0 (every synthetic probe) and mis-places
     * offset-coordinate drawings (the YAIAPO SFX storm class) by
 * (minx, miny). The raw-placement attempt (gox=minx,
     * goy=-H+miny) distorted the L7633 raster via the drawing-cache
     * canvas interaction.  F23's resolution, oracle-probed with the
     * L-flag matrix (\an2/\an5/\an7 x path y 0..150 / -60..90):
     * the reference's placement is EXACTLY the normalized engine
     * placement SHIFTED by (-minx*sx, -(-miny)*sy) -- i.e. the
     * drawing behaves as a glyph whose ink starts at (minx, miny)
     * in its own coordinate space, so negative miny is a DESCENDER
     * (ink lifts |miny| above the baseline rule's box bottom) and
     * minx>0 shifts ink right of the box's left edge.  Applied here
     * as pure PLACEMENT offsets on the normalized canvas (the
     * 4578-form distortion came from moving the raster, not the
     * origin): gox -= minx*sx, goy -= |miny|*sy.  Layout (the
     * UK_DRAW metrics at line ~2738) mirrors the same shift plus a
     * desc so the line box covers it. */
    *gox = minx / div * sx;
    *goy = -(double)H + miny / div * sy + (double)pbo * sy;
    if (min_fx) *min_fx = minx / div * sx;
    if (min_fy) *min_fy = miny / div * sy;
    if (nc < 1) { free(cst); cst = NULL; nc = 0; }
    if (ocst) *ocst = cst; else free(cst);
    if (onc) *onc = nc;
    return n;
}

/* render one event into an evimg (frame space).  Returns 0 when the
 * event paints nothing. */
static int render_event(assr_script_t *sc, int evi, int now_ms,
                        int vid_w, int vid_h, struct assr_evimg *im,
                        int cache_bucket, uint64_t cache_ckey)
{
    if (!sc || evi < 0 || evi >= sc->n_ev) return 0;
    const assr_event_t *ev = &sc->ev[evi];
    double rp_t0 = assr_now_ms(), rp_parse = 0, rp_meas = 0,
           rp_lay = 0, rp_rest = 0;
    double rp_g = 0, rp_l = 0;   /* unit fetch / layer+composite */
    g_rp_warp = g_rp_blur = g_rp_dil = g_rp_store = g_rp_paint = 0;
    g_rp_drfill = 0;
    g_dil_calls = 0;
    g_rp_edt = g_rp_edtw = 0;
    g_rp_dseed = g_rp_edtrun = g_rp_dthr = 0;
    g_dil_n = 0.0;
    g_rp_xyseed = g_rp_xythr = 0.0;
    g_wp_steps = g_wp_steps_hit = g_wp_lookups = 0;
    if (ev->is_comment || !ev->text || !ev->text[0]) return 0;
    const assr_style_t *st = &sc->style[ev->style_idx >= 0 &&
                                        ev->style_idx < sc->n_style
                                        ? ev->style_idx : 0];
    int t = now_ms - ev->start_ms;
    /* THE PRE-START SNAPSHOT CLAMP (the returning "big
     * t<0 to 0 only AFTER parse_event_text + anim_eval had already
     * consumed the NEGATIVE time: every \t window with t1=0
     * every glyph) evaluated at a negative f and anim_eval's
     * a_clamp pulled it to 0 -- EXCEPT the *scale* state seen by
     * measure_units came from the un-clamped path for glyph sizing:
     * measure_units ran on u[].st AFTER anim_eval, but the request
     * height passed to assr_glyph_get was derived from the style's
     * fs times sy with the PRE-ANIM fscy when t<0 -- measured: the
     * OP credit glyphs rendered at fscy125 instead of the settled
     * 100, +25..30% linear size, and the K1Norma dialogue band
     * measured 1.10x the reference extents on the pre-roll render.
     * The player hits this path through the +10ms END grace (a
     * cache render sampled at now just past end reads t<0 for the
     * NEXT event? no: for THIS event's neighbors) and the seek-snap
     * pre-roll.  Clamp t to 0 BEFORE anyone consumes it: the
     * pre-start snapshot then renders the event's true t=0 state. */
    if (t < 0) t = 0;
    int dur = ev->end_ms - ev->start_ms;

    assr_unit_t *u; int n;
    assr_evgeo_t geo;
    parse_event_text(sc, ev, t, &u, &n, &geo);
    rp_parse = assr_now_ms() - rp_t0;
    if (!u || n <= 0) { assr_free_units(u, n); return 0; }

    /* per-unit animations + karaoke resolution */
    for (int i = 0; i < n; i++)
        anim_eval(&u[i], t);

    double sx = (double)vid_w / (double)sc->play_res_x;
    double sy = (double)vid_h / (double)sc->play_res_y;

    assr_umeas_t *m = (assr_umeas_t *)calloc(n ? n : 1, sizeof *m);
    if (!m) { assr_free_units(u, n); return 0; }
    measure_units(u, n, &sx, &sy, m);
    rp_meas = assr_now_ms() - rp_t0 - rp_parse;

    int ml = ev->margin_l ? ev->margin_l : st->margin_l;
    int mr = ev->margin_r ? ev->margin_r : st->margin_r;
    int mv = ev->margin_v ? ev->margin_v : st->margin_v;
    double max_w = (double)(sc->play_res_x - ml - mr) * sx;
    if (max_w < 16) max_w = 16;

    assr_line_t *L;
    int nl = layout_lines(u, n, m, max_w, sc->wrap_style, sx, &L);
    rp_lay = assr_now_ms() - rp_t0 - rp_parse - rp_meas;
    if (nl <= 0) { free(L); free(m); assr_free_units(u, n); return 0; }

    double r1 = assr_now_ms();
    /* ---- the fade envelope (0..255 opacity multiplier) ------------- */
    int env = 255;
    if (geo.fade_mode == 1) {
        double k = 1.0;
        if (geo.f_in > 0 && t < geo.f_in) k = (double)t / geo.f_in;
        if (geo.f_out > 0 && t > dur - geo.f_out)
            k = (double)(dur - t) / geo.f_out;
        env = (int)(a_clamp(k, 0, 1) * 255);
    } else if (geo.fade_mode == 2) {
        double a;
        if (t <= geo.ft1) a = geo.fa1;
        else if (t < geo.ft2)
            a = a_lerp(geo.fa1, geo.fa2,
                       (double)(t - geo.ft1) / (geo.ft2 - geo.ft1));
        else if (t <= geo.ft3) a = geo.fa2;
        else if (t < geo.ft4)
            a = a_lerp(geo.fa2, geo.fa3,
                       (double)(t - geo.ft3) / (geo.ft4 - geo.ft3));
        else a = geo.fa3;
        env = (int)(a_clamp(1.0 - a / 255.0, 0, 1) * 255);
    }
    /* F3: env==0 is NOT baked to a blank raster anymore:
     * the entry carries env_cur and compose fades it; a fully
     * transparent moment still caches (a zero-size entry would be
     * re-rendered every tick mid-fade -- the churn class R3). */

    /* ---- the anchor --------------------------------------------------
 * F3: the RASTER is ink-only and anchor-agnostic (it is
     * keyed on the window-grained anim key, so any moment inside one
     * epoch renders glyph-local ink).  The exact frame anchor at THIS
     * t (the \move flight position, the fade envelope) rides the
     * entry as fr_ax/fr_ay/env_cur and the compose loop applies both
     * -- a \move+\fad confetti dot then rasterizes once per epoch
     * while its placement and opacity update every compose. */
    double ax, ay;
    int align = geo.align >= 1 && geo.align <= 9 ? geo.align
                                                 : st->alignment;
    if (geo.has_move) {
        /* (re-measured, kept RELATIVE): \move t1/t2 are
         * EVENT-RELATIVE.  The first fadfreeze probe that suggested
         * absolute semantics carried BOTH \pos and \move on one
         * event -- malformed; the reference honors \pos and ignores
         * the move, so the mover sat at a constant 1440 and the
         * "absolute" reading was an artifact.  The clean moveprobe
         * (\move only, two flights) measures the oracle tracking
         * x = x1 + (x2-x1)*(t - start)/span exactly (374/494/694/
         * 1094 vs the relative formula's 380/500/700/1100 at 2.5%
         * word-width centroid bias).  This engine's original relative
         * form was CORRECT; reverted. */
        double f = geo.mt2 > geo.mt1
            ? a_clamp((double)(t - geo.mt1) / (geo.mt2 - geo.mt1), 0, 1)
            : 1.0;
        if (t < geo.mt1) f = 0;
        ax = a_lerp(geo.mx1, geo.mx2, f) * sx;
        ay = a_lerp(geo.my1, geo.my2, f) * sy;
    } else if (geo.has_pos) {
        ax = geo.posx * sx;
        ay = geo.posy * sy;
    } else {
        switch (align) {
        case 1: case 2: case 3:
            ay = (double)(sc->play_res_y - mv) * sy; break;
        case 7: case 8: case 9:
            ay = (double)mv * sy; break;
        default:
            ay = (double)sc->play_res_y * 0.5 * sy; break;
        }
        switch (align) {
        case 1: case 4: case 7: ax = (double)ml * sx; break;
        case 3: case 6: case 9:
            ax = (double)(sc->play_res_x - mr) * sx; break;
        default:
            ax = (double)(ml + (sc->play_res_x - ml - mr) / 2) * sx;
            break;
        }
    }
    /* the rotation origin: \org, else the anchor */
    double orgx = geo.has_org ? geo.orgx * sx : ax;
    double orgy = geo.has_org ? geo.orgy * sy : ay;

    /* ---- the block box ------------------------------------------------ */
    double bw_total = 0, bh_total = 0;
    for (int k = 0; k < nl; k++) {
        if (L[k].width > bw_total) bw_total = L[k].width;
        bh_total += L[k].asc + L[k].desc;
    }
    double bx0, by0;
    int col = (align - 1) % 3;          /* 0 left, 1 center, 2 right */
    int row = (align - 1) / 3;          /* 0 bottom, 1 middle, 2 top */
    if (col == 0) bx0 = ax;
    else if (col == 1) bx0 = ax - bw_total / 2;
    else bx0 = ax - bw_total;
    if (row == 0) by0 = ay - bh_total;
    else if (row == 2) by0 = ay;
    else by0 = ay - bh_total / 2;
    /* line baselines + x0 */
    {
        double b = by0 + L[0].asc;
        for (int k = 0; k < nl; k++) {
            if (k) b += L[k-1].desc + L[k].asc;
            L[k].base_y = b;
            if (col == 0) L[k].x0 = bx0;
            else if (col == 1) L[k].x0 = bx0 + (bw_total - L[k].width) / 2;
            else L[k].x0 = bx0 + bw_total - L[k].width;
        }
    }

    double r2 = assr_now_ms();
    /* ---- pass 1: the union bbox -------------------------------------- */
    double bbs_scale = sc->scaled_bs ? sy : 1.0;
    double minx = 1e30, miny = 1e30, maxx = -1e30, maxy = -1e30;
    double max_grow_x = 0, max_grow_y = 0;
    for (int k = 0; k < nl; k++) {
        double pen = L[k].x0;
        for (int i = L[k].u0; i < L[k].u1; i++) {
            if (u[i].kind == UK_BREAK || u[i].kind == UK_SOFT) continue;
            double fscx = u[i].st.fscx / 100.0;
            double fscy = u[i].st.fscy / 100.0;
            if (u[i].st.fry) fscx *= cos(u[i].st.fry * 3.14159265358979/180);
            if (u[i].st.frx) fscy *= cos(u[i].st.frx * 3.14159265358979/180);
            /* A DRAWING'S BOX IS ALREADY EFFECTIVE-SCALE.
             * measure_units folds fscx/fscy (frx/fry compression
             * included) into the UK_DRAW box (m.gw/gh = path box x
             * effective scale, m.gox/goy offset in the same space --
 * the note there), and the paint fills the drawing
             * at exactly that scale with sf_x = sf_y = 1 (dr_eff, the
             * warp-site twin of this rule).  The bbox pass here kept
             * multiplying the corners by fscx/fscy a SECOND time: a
             * \fscx60 drawing's hull came out 0.6x its true extent,
             * the event bitmap clipped the top of the disc (canvas
             * y514 vs ink y473: 41px lost on the fsc60 probe; the
             * Quintuple phone buttons rendered ~40% short -- blue
             * 10145 px vs the oracle's 17713).  Hull and raster must
             * agree: a drawing unit contributes its box at 1.0. */
            if (u[i].kind == UK_DRAW) { fscx = 1.0; fscy = 1.0; }
            double penx = pen, peny = L[k].base_y;
            double gox = m[i].gox, goy = m[i].goy;
            double gw = m[i].gw, gh = m[i].gh;
            /* THE \\frz SIGN. Positive \\frz rotates the line
             * COUNTER-clockwise on screen in the VSFilter/libass
             * convention.  The old +rad here (and at the warp site)
             * applied the math-CCW matrix on the Y-DOWN screen grid,
             * which is visually CLOCKWISE -- every rotated sign, logo
             * and SFX was mirrored about the pivot axis.  Black-box
             * probes: {\pos(960,540)\frz90}ROTATED -- the reference's
             * column stands LEFT of the pivot (x889-944), ours RIGHT
             * (x968-1023); {\pos(200,100)\org(1700,900)\frz15} -- the
             * reference swings the text on-screen (x1-156 y474-538)
             * while ours rotated the other way, flew off-frame and the
             * event painted NOTHING (painted=0).  Negate at BOTH sites
             * (this bbox pass and the warp fwd/minv) so the hull and
             * the raster agree. */
            double rad = -u[i].st.frz * 3.14159265358979 / 180.0;
            double cs = cos(rad), sn = sin(rad);
            /* the same R*H*S shear as the warp site --
             * the hull and the raster must agree (the \frz-sign note
             * below).  fax=fay=0 collapses to the old corner math.
 * THE SHEAR FRAME. Black-box probes
             * (fax3: plain/fax0.5/fay0.5 on a lone H, an5): libass
             * shears in the LINE-BOX frame -- x' = x + fax*(y -
             * box_top), y' = y + fay*(x - box_left) -- NOT around
             * the anchor: the fax0.5 probe's ink moved +8..+40px
             * (pivot at the box TOP, 1px off the tmAscent=80 box
             * 490..590) while ours sat symmetric about the anchor
             * (-16..+16); fay pivots at the box LEFT the same way.
             * The whole tilted-phone sign (Quintuple S01E11
             * 22:05.84, every label on the phone UI carries
             * fax-0.2) was displaced by half the shear span. */
            double shx = u[i].st.fax, shy = u[i].st.fay;
            /* the line-box top/left, org-relative (the shear frame) */
            double sh_py = (peny - (double)L[k].asc) - orgy;
            double sh_lx = (double)L[k].x0 - orgx;
            /* THE 3D PERSPECTIVE, ONE MATRIX (see
             * s314_mat).  For frx||fry glyphs the whole
             * flat-transform path below (cos folds + divide + frz
             * rotation) is REPLACED by the composed M and the divide
 * w = 1 - Z/P. The approximation (per-axis
             * 520/340 distances, no offset divide) fit its near-anchor
             * grid probes but missed the cross terms of Ry@Rx by
             * 20-70px on combined constructs and left the raster's
             * translation undivided entirely (distant-org glyphs
             * painted off their own canvas). */
            double M314[3][3];
            /* THE \fry/\frx MODEL SPLIT -- the
             * true-perspective path is DISARMED.  Oracle-measured
             * (tools probes, frycurve: an isolated H at fry 0..180 on
             * both renderers): the reference width curve is the
             * AFFINE |cos| compression with a MIRROR past 90
             * (45->36px, 90->0, 135->30, 180->40 = the full glyph
             * mirrored); this engine's perspective path collapsed
             * past 90 (13px flat 120..180 -- any sign past 90 lost
             * its ink) and its behind-camera cull (wc <= 0.02)
             * -360->0): each ornament blanked for half its flight --
             * the "ink flickers" above the line and the weird
             * fragments at the cap height.  The AFFINE path below is
             * the model the reference draws: the cos folds already
             * ride fscx/fscy (signed -- negatives mirror through the
 * corner min/max), frz/shear unchanged. The matrix
             * code stays for the record but never engages. */
            int pd314 = 0;
            int pd_skip = 0;
            if (pd314) s314_mat(u[i].st.frx, u[i].st.fry,
                                 u[i].st.frz, M314);
            /* corners of the ink box, forward transformed */
            double cxs[4] = { gox, gox + gw, gox, gox + gw };
            double cys[4] = { goy, goy, goy + gh, goy + gh };
            for (int ci = 0; ci < 4; ci++) {
                double lx = (penx + cxs[ci] * fscx) - orgx;
                double ly = (peny + cys[ci] * fscy) - orgy;
                if (pd314) {
                    double X = M314[0][0] * lx + M314[0][1] * ly;
                    double Y = M314[1][0] * lx + M314[1][1] * ly;
                    double Z = M314[2][0] * lx + M314[2][1] * ly;
                    double w = 1.0 - Z / ASSR_PSPD;
                    if (w < 0.02) { pd_skip = 1; break; }
                    double hx = X + shx * (Y - sh_py);
                    double hy = shy * (X - sh_lx) + Y;
                    double wx = orgx + hx / w;
                    double wy = orgy + hy / w;
                    if (wx < minx) minx = wx;
                    if (wx > maxx) maxx = wx;
                    if (wy < miny) miny = wy;
                    if (wy > maxy) maxy = wy;
                    continue;
                }
                double hx = lx + shx * (ly - sh_py);
                double hy = shy * (lx - sh_lx) + ly;
                double wx = orgx + hx * cs - hy * sn;
                double wy = orgy + hx * sn + hy * cs;
                if (wx < minx) minx = wx;
                if (wx > maxx) maxx = wx;
                if (wy < miny) miny = wy;
                if (wy > maxy) maxy = wy;
            }
            /* the growth follows what the raster ACTUALLY
             * emits now: bord + AA rim + a gaussian halo out to
 * ~2.6*sigma (the blur*1.5 clipped the halo's
             * mid-ring, truncating glows at the bitmap edge).
 * sigma is 0.83*blur now (the measurement above)
             * -- keep the growth in step or the bitmap keeps an
             * over-padded border. */
            /* \\be spreads N px/side (N box passes); the
             * old 0.816*sqrt(N) gaussian width under-pads the true
             * box spread.  \\blur keeps the 2.6*sigma halo margin. */
            double be_grow1 = u[i].st.blur < 0 ? -u[i].st.blur : 0;
            double blur_abs = u[i].st.blur < 0
                            ? 0.0 : u[i].st.blur * 0.83;
            /* clamp the halo width the growth margin
             * sees.  A hostile \blur1e9 computes 2.16e9 px of margin
             * -- the (int) casts in the bbox/pad math then wrap NEGATIVE
             * (INT_MAX exceeded) and the padded-canvas memcpy writes
             * before its buffer (corpus repro: SEGV at the outline
             * pad copy).  100px of gaussian is already a full-screen
             * glow; the reference rasterizers clamp far tighter. */
            if (blur_abs > 100.0) blur_abs = 100.0;
            double grow;
            /* growth follows the WIDEST axis (\xbord/\ybord
             * can exceed \bord's nominal width mid-\t). */
            {
                double bx = u[i].st.xbord, by = u[i].st.ybord;
                if (bx < u[i].st.bord) bx = u[i].st.bord;
                if (by < u[i].st.bord) by = u[i].st.bord;
                double bw_max = bx > by ? bx : by;
                grow = bw_max * bbs_scale + be_grow1 * bbs_scale
                     + 2.0 + blur_abs * bbs_scale * 2.6 + 4;
            }
            double sgx = fabs(u[i].st.xshad) * bbs_scale;
            double sgy = fabs(u[i].st.yshad) * bbs_scale;
            if (grow + sgx > max_grow_x) max_grow_x = grow + sgx;
            if (grow + sgy > max_grow_y) max_grow_y = grow + sgy;
            if (!pd_skip && getenv("BRAN_BBOXDBG") && u[i].kind == UK_DRAW) {
                static int bbn;
                if (bbn++ < 16)
                    fprintf(stderr,
                        "BBOXDBG[%d] draw gox=%.1f goy=%.1f gw=%.0f gh=%.0f "
                        "fscx=%.2f fscy=%.2f penx=%.1f peny=%.1f "
                        "c00=(%.1f,%.1f) c11=(%.1f,%.1f)\n",
                        bbn, gox, goy, gw, gh, fscx, fscy, penx, peny,
                        penx + gox * fscx, peny + goy * fscy,
                        penx + (gox + gw) * fscx,
                        peny + (goy + gh) * fscy);
            }
            if (pd_skip) {
                /* behind the camera -- no hull contribution; the
                 * raster skips the same unit (its own z test), so the
                 * canvas simply never sees it. */
                pen += m[i].adv + u[i].st.fsp * sx;
                continue;
            }
            pen += m[i].adv + u[i].st.fsp * sx;
        }
        /* BorderStyle 3 -- the opaque box rect is part of
         * the event's ink (the reference draws it even where no
         * glyph ink reaches: fs78+bord6 = a 90px box while the
         * glyphs' realized asc+desc only guarantees ~78 of it, and
         * the box EXTENDS pad beyond both).  Pass 1 measured glyph
         * ink only, so the box top/bottom and the pad margin were
         * covered just by the growth heuristic -- when asc+desc <
         * fs the bitmap CLAMPED the box (a measured 77px box where
         * the reference draws 90; ry0 went negative against by).
         * Extend the union with the exact box rect per line. */
        if (st->border_style == 3) {
            double pad = 0;
            for (int i = L[k].u0; i < L[k].u1; i++)
                if (u[i].st.bord * bbs_scale > pad)
                    pad = u[i].st.bord * bbs_scale;
            double qx0 = L[k].x0 - pad - 2;
            double qx1 = L[k].x0 + L[k].width + pad + 2;
            double qy0 = L[k].base_y - L[k].asc - pad - 2;
            double qy1 = L[k].base_y + L[k].desc + pad + 2;
            if (qx0 < minx) minx = qx0;
            if (qx1 > maxx) maxx = qx1;
            if (qy0 < miny) miny = qy0;
            if (qy1 > maxy) maxy = qy1;
        }
    }
    /* the border/shadow/blur margin is applied ONCE to the union */
    minx -= max_grow_x; maxx += max_grow_x;
    miny -= max_grow_y; maxy += max_grow_y;
    /* THE CLIP-BOUNDS CLAMP (the heavy-content lag root).
     * A rect \clip legally reduces the drawable area to a 3px band,
     * but the event bitmap still covered the WHOLE drawing -- the
     * 73.4s ornament slice stack (30+ events, same full-frame
     * drawing, different 3px clips) paid 90-196ms PER SLICE at
     * onset on the worker thread (measured: 52 renders >30ms, 16
     * >60ms in the 0:45-1:20 window -- subtitles visibly fell
     * behind while the stack crawled in). Clamping the bitmap
     * bounds to every RECT clip's intersection (vector clips keep
     * the full bounds: their mask can be any shape) cuts the
     * raster to the visible band; the clip pass itself is a no-op
     * afterward. Geometry outside a rect clip can never paint. */
    for (int ci = -1; ci < geo.n_extra_clips; ci++) {
        int c_mode, c_inv;
        double c_x1, c_y1, c_x2, c_y2;
        if (ci < 0) {
            c_mode = geo.clip_mode; c_inv = geo.clip_inv;
            c_x1 = geo.cx1; c_y1 = geo.cy1;
            c_x2 = geo.cx2; c_y2 = geo.cy2;
        } else {
            c_mode = geo.extra_clips[ci].mode;
            c_inv = geo.extra_clips[ci].inv;
            c_x1 = geo.extra_clips[ci].x1;
            c_y1 = geo.extra_clips[ci].y1;
            c_x2 = geo.extra_clips[ci].x2;
            c_y2 = geo.extra_clips[ci].y2;
        }
        if (c_mode != 1 || c_inv) continue;   /* vector/inverse: full */
        double kx0 = c_x1 * sx, ky0 = c_y1 * sy;
        double kx1 = c_x2 * sx, ky1 = c_y2 * sy;
        /* A VECTOR CLIP'S PATH BBOX IS A BOUND.
 * The clamp skipped mode-2 clips entirely ("their
         * mask can be any shape") -- true for the SHAPE, but the
         * mask's own ink bbox is still a hard outer bound: the
         * phone-body drawing (\iclip m ..., 1142x1250 effective
         * box, \blur3) rastered + blurred the FULL drawing while
         * the clip window is a fraction of it.  The clip cache
         * (cl_lookup) already knows the mask's exact bbox --
         * consult it here and clamp the same way a rect clip would.
         * Non-inverse only (an inverse clip paints everywhere
         * EXCEPT the path). */
        {
            int csc; const char *cd;
            if (ci < 0) { csc = geo.clip_scale; cd = geo.clip_draw; }
            else { csc = geo.extra_clips[ci].scale;
                   cd = geo.extra_clips[ci].draw; }
            if (c_mode == 2 && cd && cd[0]) {
                cl_ent_t *ce = cl_lookup(cd, csc, sx, sy, 0);
                if (ce) {
                    kx0 = ce->ox; ky0 = ce->oy;
                    kx1 = ce->ox + ce->w; ky1 = ce->oy + ce->h;
                }
            }
        }
        if (kx0 > minx) minx = kx0;
        if (ky0 > miny) miny = ky0;
        if (kx1 < maxx) maxx = kx1;
        if (ky1 < maxy) maxy = ky1;
    }
    if (minx > maxx) {   /* nothing drawable */
        free(L); free(m); assr_free_units(u, n);
        return 0;
    }
    /* the lim cap follows the growth too -- a \blur100 sign
     * stack at a frame corner legally paints far outside the frame;
     * the old fixed 256px cut its halo into a straight edge.  The
     * cap still bounds pathological geometry (10% of the dimension
     * + the growth + 64) and never lets the event starve the 12MB
     * cap below. */
    double limx = vid_w * 0.1 + max_grow_x + 64;
    double limy = vid_h * 0.1 + max_grow_y + 64;
    if (minx < -limx) minx = -limx;
    if (miny < -limy) miny = -limy;
    if (maxx > vid_w + limx) maxx = vid_w + limx;
    if (maxy > vid_h + limy) maxy = vid_h + limy;
    int bx = (int)floor(minx), by = (int)floor(miny);
    int bw = (int)ceil(maxx) - bx + 1;
    int bh = (int)ceil(maxy) - by + 1;
    if (bw <= 0 || bh <= 0 || (size_t)bw * bh > 16u * 1024 * 1024) {
        /* 12 -> 16MB: the blur100-class events are exactly
         * 2180x1256 px after the 2.6*sigma growth = 8.7M... x4 bytes
         * = 34.8MB bitmap; the 12MB px cap silently DROPPED the
         * whole sign stack (the 58.1s stack, the most complex cue in
 * the corpus, never painted under at all -- the
         * "signs just don't appear" half of the report).  16M px is
         * 64MB at 4Bpp; the evimg cache already caps itself. */
        free(L); free(m); assr_free_units(u, n);
        return 0;
    }
    if (getenv("BRAN_BBOXDBG")) {
        static int cbn;
        if (cbn++ < 16)
            fprintf(stderr, "CANVASDBG[%d] bx=%d by=%d bw=%d bh=%d "
                "(x %d..%d y %d..%d)\n", cbn, bx, by, bw, bh,
                bx, bx + bw - 1, by, by + bh - 1);
    }
    uint8_t *dst = (uint8_t *)calloc((size_t)bw * bh * 4, 1);
    if (!dst) { free(L); free(m); assr_free_units(u, n);
        /* TRANSIENT failure -- return 2, not 0. The
 * form returned 0 here and the caller cached a
         * ZERO-SIZE entry: a cue whose raster allocation failed ONCE
         * (memory pressure at a big compose size -- exactly the
         * resolution-dependent regime) was remembered as permanently
         * empty and NEVER painted for the rest of its life (until a
         * seek bumped the generation): "some parts of subtitles do
         * not appear at all, and it differs between resolutions".
         * A structural empty (no units / no lines / nothing
         * drawable / the px cap) still returns 0 and stays cached
         * (re-parsing a genuinely empty event every frame is pure
         * waste); the caller retries return-2 events on the next
         * tick under the same budget. */
        return 2; }

    double r3 = assr_now_ms();
    /* ---- pass 2: paint every unit ------------------------------------ */
    for (int k = 0; k < nl; k++) {
        /* BorderStyle 3: the opaque box under the line */
        if (st->border_style == 3) {
            double pad = 0;
            for (int i = L[k].u0; i < L[k].u1; i++)
                if (u[i].st.bord * bbs_scale > pad)
                    pad = u[i].st.bord * bbs_scale;
            int rx0 = (int)(L[k].x0 - pad) - bx;
            int ry0 = (int)(L[k].base_y - L[k].asc - pad) - by;
            int rx1 = (int)(L[k].x0 + L[k].width + pad) - bx;
            int ry1 = (int)(L[k].base_y + L[k].desc + pad) - by;
            if (getenv("BRAN_BOXDBG")) {
                static int bxn;
                if (bxn++ < 32)
                    fprintf(stderr,
                        "BOXDBG[%d] line%d fs=%.1f asc=%.2f desc=%.2f "
                        "pad=%.2f base_y=%.2f ry0=%d ry1=%d boxH=%d "
                        "sx=%.3f sy=%.3f\n",
                        bxn, k, st->fontsize, L[k].asc, L[k].desc, pad,
                        L[k].base_y, ry0, ry1, ry1 - ry0, sx, sy);
            }
            if (rx0 < 0) rx0 = 0;
            if (ry0 < 0) ry0 = 0;
            if (rx1 > bw) rx1 = bw;
            if (ry1 > bh) ry1 = bh;
            assr_col_t c4 = u[L[k].u0].st.c4;
            /* the reference draws the BS=3 box OPAQUE
             * regardless of the BackColour alpha byte (probe: &H80-,
             * &H40- and &H00-alpha BackColours all burn to the same
             * fully-opaque box) -- force amul to the envelope only. */
            int amul = st->border_style == 3
                     ? 255   /* F3: env at compose */
                     : (255 - c4.a);
            for (int y = ry0; y < ry1; y++)
                for (int x = rx0; x < rx1; x++) {
                    uint8_t *D = dst + (y * bw + x) * 4;
                    D[0] = (uint8_t)((c4.b * amul + D[0] * (255-amul) + 127)/255);
                    D[1] = (uint8_t)((c4.g * amul + D[1] * (255-amul) + 127)/255);
                    D[2] = (uint8_t)((c4.r * amul + D[2] * (255-amul) + 127)/255);
                    D[3] = (uint8_t)((amul * 255 + D[3] * (255-amul) + 127) / 255);
                }
        }
        double pen = L[k].x0;
        double ulp_t0 = assr_now_ms();
        /* F22: pre-pass stamping every karaoke unit with its
 * slot's FULL pen span. The F21 form measured the
         * span DURING the walk (each glyph saw only the width
         * accumulated so far), which skewed the sweep boundary toward
         * the line start -- the fill lagged the sung position and the
         * final glyph of each slot filled all at once.  Stamp first,
         * then paint: every glyph of one slot shares kar_pen0 (the
         * slot's first glyph's pen) and kar_slotw (the slot's total
         * advance, incl. \fsp). */
        {
            double sp = L[k].x0;
            int cur_id = -1;
            double sp0 = 0.0, sw = 0.0;
            for (int i = L[k].u0; i < L[k].u1; i++) {
                if (u[i].kind == UK_BREAK || u[i].kind == UK_SOFT)
                    continue;
                if (u[i].kar_mode && u[i].kar_ms != cur_id) {
                    /* close out the PREVIOUS slot's glyphs */
                    if (cur_id != -1)
                        for (int j = L[k].u0; j < i; j++)
                            if (u[j].kind != UK_BREAK
                                && u[j].kind != UK_SOFT && u[j].kar_mode
                                && u[j].kar_ms == cur_id) {
                                u[j].kar_pen0 = sp0;
                                u[j].kar_slotw = sw;
                            }
                    cur_id = u[i].kar_ms;
                    sp0 = sp;
                    sw = 0.0;
                }
                double adv_i = m[i].adv + u[i].st.fsp * sx;
                if (u[i].kar_mode) sw += adv_i;
                sp += adv_i;
            }
            if (cur_id != -1)
                for (int j = L[k].u0; j < L[k].u1; j++)
                    if (u[j].kind != UK_BREAK && u[j].kind != UK_SOFT
                        && u[j].kar_mode && u[j].kar_ms == cur_id) {
                        u[j].kar_pen0 = sp0;
                        u[j].kar_slotw = sw;
                    }
        }
        for (int i = L[k].u0; i < L[k].u1; i++) {
            if (u[i].kind == UK_BREAK || u[i].kind == UK_SOFT) continue;
            /* per-unit coverage bitmap (unscaled provider space) */
            const uint8_t *cov = m[i].cov;
            double ua_t0 = assr_now_ms();
            int gw = m[i].gw, gh = m[i].gh;
            uint64_t src_k0 = 0, src_k1 = 0;   /* warp-cache identity */
            int dr_eff = 0;    /* drawing filled at effective
                                * scale -- the warp must not scale it
                                * again (S = identity) */
            if (u[i].kind == UK_DRAW) {
                /* the drawing-coverage cache -- flatten +
                 * supersampled fill run ONCE per distinct drawing
                 * (keyed by path text + scale + geometry); animated
                 * re-renders hit the cache and skip straight to the
                 * warp (which itself caches when the matrix holds).
 * the fill runs at the drawing's EFFECTIVE
                 * scale (fscx/fscy, frx/fry compression): a \fscx7.2
                 * sign was a tiny path bitmap bilinear-upscaled 7.2x
                 * in the warp -- soft blobs, and every 1px rounding
                 * at 1x became 7px of placement drift (the right-edge
                 * 60px miss on the 77.7s cluster).  At effective
                 * scale the warp degenerates to translation(+frz) and
                 * the fill is final-resolution. */
                double ex2 = u[i].st.fscx / 100.0;
                double ey2 = u[i].st.fscy / 100.0;
                if (u[i].st.fry)
                    ex2 *= cos(u[i].st.fry * 3.14159265358979 / 180);
                if (u[i].st.frx)
                    ey2 *= cos(u[i].st.frx * 3.14159265358979 / 180);
                if (ex2 < 0.01) ex2 = 0.01;
                if (ey2 < 0.01) ey2 = 0.01;
                dr_ent_t *de = dr_lookup(u[i].draw_text,
                                         u[i].draw_scale,
                                         u[i].draw_pbo,
                                         sx * ex2, sy * ey2);
                if (de) {
                    cov = de->cov; gw = de->w; gh = de->h;
                    m[i].gox = de->gox; m[i].goy = de->goy;
                    src_k0 = de->gen; src_k1 = 0;
                    dr_eff = 1;
                    if (getenv("BRAN_DRAWDBG")) {
                        static int dbgn;
                        if (dbgn++ < 24)
                            fprintf(stderr,
                                "DRAWDBG[%d] txt<%.40s> ds=%d pbo=%d "
                                "fill=%dx%d go=(%.1f,%.1f) pen=(%.1f,%.1f) "
                                "frz=%.2f ex=%.3f ey=%.3f fs=%.1f\n",
                                dbgn, u[i].draw_text ? u[i].draw_text : "",
                                u[i].draw_scale, u[i].draw_pbo,
                                de->w, de->h, de->gox, de->goy,
                                pen, L[k].base_y, u[i].st.frz,
                                u[i].st.fscx / 100.0,
                                u[i].st.fscy / 100.0, u[i].st.fs);
                    }
                } else {
                    cov = NULL;
                }
            } else if (u[i].kind == UK_CHAR) {
                /* glyph identity for the warp cache (content-keyed:
                 * face+size+flags+codepoint -- a pure function of the
                 * glyph, so re-rasterization reproduces the bytes) */
                src_k0 = m[i].gsrc; src_k1 = (uint64_t)u[i].ch;
            }
            rp_g += assr_now_ms() - ua_t0;   /* fetch stage */
            if (!cov || gw <= 0 || gh <= 0) {
                pen += m[i].adv + u[i].st.fsp * sx;
                continue;
            }
            double ub_t0 = assr_now_ms();
            double luA = 0, luB = 0, luC = 0;   /* probe */
            double rt0 = 0, rt1 = 0, rt2 = 0, rt3 = 0, rt4 = 0, rt5 = 0;
            double luB2 = 0, luB2_t = 0, luBmid = 0, luMid_t = 0;
            double fscx = u[i].st.fscx / 100.0;
            double fscy = u[i].st.fscy / 100.0;
            if (u[i].st.fry) fscx *= cos(u[i].st.fry*3.14159265358979/180);
            if (u[i].st.frx) fscy *= cos(u[i].st.frx*3.14159265358979/180);
            /* an effective-scale drawing must not be scaled
             * again in the warp -- its S is the identity; only the
             * frz rotation (about org) and the translation apply. */
            double sf_x = fscx, sf_y = fscy;
            if (dr_eff) { sf_x = 1.0; sf_y = 1.0; }
            double penx = pen, peny = L[k].base_y;
            /* -frz here too (see the bbox-pass note): the
             * reference's positive \frz is counter-clockwise on the
             * Y-DOWN screen grid; the old sign mirrored every rotated
             * element about its pivot. */
            double rad = -u[i].st.frz * 3.14159265358979 / 180.0;
            double cs = cos(rad), sn = sin(rad);
            /* THE SHEAR. fwd: world = org +
             * R*H*(pen + S*(go + g) - org), H = [[1,fax],[fay,1]] --
             * the VSFilter/libass transform order (scale, shear,
             * rotate, all around \org).  The shear applies to the
             * OFFSET (the pen rides the sheared frame: the whole line
             * shears as a block) and to the glyph-local linear part as
             * R*H*S.  fax=fay=0 collapses to the old matrix exactly.
 * THE SHEAR FRAME (see the bbox-pass note):
             * H operates in the LINE-BOX frame -- x' = x +
             * fax*(y - box_top), y' = y + fay*(x - box_left) -- so the
             * offset picks up the box-top/left rebase and the linear
             * part keeps [[1,fax],[fay,1]] (the rebase is a constant
             * translation, it only moves the offset). */
            double shx = u[i].st.fax, shy = u[i].st.fay;
            double lx0 = (penx + m[i].gox * sf_x) - orgx;
            double ly0 = (peny + m[i].goy * sf_y) - orgy;
            double sh_py0 = (peny - (double)L[k].asc) - orgy;
            double sh_lx0 = (double)L[k].x0 - orgx;
            /* THE 3D PERSPECTIVE, raster side (the
             * s314_mat note).  Exact map for a glyph-local flat
             * offset d (post-fsc, pre-3D) from the sheared flat
             * center h:
             *   dst = org + (M*h + M'*d) / (1 - M2.(h + d')/P)
             * where M' = M's 2x2 xy block x diag(fsc) and M2 = M's
             * third row xy part (d' = diag(fsc)*d -- M2 sees the
             * scaled offset).  Expanding about the center (w_c =
             * 1 - M2.h/P):
             *   dst = org + [Mh + M'd]/w_c / (1 - (M2 M'^-1/P).(A - C))
             * with A = the org-relative affine C + M'd/w_c -- i.e.
             * an AFFINE (columns M'/w_c, translation the divided
             * center C) plus the warp's destination-side residual
             * divide, row r = M2 M'^-1 / P anchored at C, numerator
             * anchored at org.  warp_cov_impl implements exactly
 * this form (the hull note). The 
             * left the translation undivided entirely; the interim
             * per-axis z model missed the Ry@Rx cross terms. */
            double pw_x = 0.0, pw_y = 0.0;
            int pd_behind = 0;
            double M314r[3][3];
            /* DISARMED (see the bbox-pass note):
             * the raster pass runs the AFFINE path for every fry/frx
             * glyph -- the cos folds already sit in fscx/fscy (signed,
             * mirrors past 90, matching the measured oracle curve) and
             * the perspective divide row (pw_x/pw_y) stays zero, so
             * warp_cov_impl is pure affine.  The old branch overrode
             * the affine fwd with the divided map, collapsed past
             * 90 and culled (pd_behind) mid-spin glyphs -- the
             * missing/flickering fly-in ornaments. */
            int pd314 = 0;
            double fwd[6], minv[6];
            if (pd314) s314_mat(u[i].st.frx, u[i].st.fry,
                                 u[i].st.frz, M314r);
            if (pd314) {
                /* the sheared flat center (line-box frame,) */
                double hxc = lx0 + shx * (ly0 - sh_py0);
                double hyc = shy * (lx0 - sh_lx0) + ly0;
                double wc = 1.0 - (M314r[2][0] * hxc
                                 + M314r[2][1] * hyc) / ASSR_PSPD;
                if (wc <= 0.02) {
                    pd_behind = 1;   /* behind the camera: no ink */
                } else {
                    /* fsc without the cos folds (M carries them) */
                    double cx314 = cos(u[i].st.fry * 3.14159265358979 / 180.0);
                    double cy314 = cos(u[i].st.frx * 3.14159265358979 / 180.0);
                    if (fabs(cx314) < 1e-6) cx314 = 1e-6;
                    if (fabs(cy314) < 1e-6) cy314 = 1e-6;
                    double ax = sf_x / cx314, ay = sf_y / cy314;
                    /* M' = M2x2 * diag(ax, ay) */
                    double m00 = M314r[0][0] * ax, m01 = M314r[0][1] * ay;
                    double m10 = M314r[1][0] * ax, m11 = M314r[1][1] * ay;
                    double det = m00 * m11 - m01 * m10;
                    if (fabs(det) < 1e-12) {
                        pd_behind = 1;
                    } else {
                        fwd[0] = m00 / wc;
                        fwd[1] = m01 / wc;
                        fwd[2] = orgx + (M314r[0][0] * hxc
                                       + M314r[0][1] * hyc) / wc;
                        fwd[3] = m10 / wc;
                        fwd[4] = m11 / wc;
                        fwd[5] = orgy + (M314r[1][0] * hxc
                                       + M314r[1][1] * hyc) / wc;
                        /* residual row r = M2 * M'^-1 / P:
                         * M'^-1 = 1/det * [ m11 -m01; -m10 m00 ] */
                        double r0 = ( M314r[2][0] *  m11
                                    - M314r[2][1] *  m10) / det / ASSR_PSPD;
                        double r1 = (-M314r[2][0] *  m01
                                    + M314r[2][1] *  m00) / det / ASSR_PSPD;
                        pw_x = r0; pw_y = r1;
                    }
                    if (getenv("BRAN_PDIVDBG")) {
                        static int pdn;
                        if (pdn++ < 40)
                            fprintf(stderr,
                                "PDIVDBG[%d] ch=%c frx=%.1f fry=%.1f "
                                "frz=%.1f lx0=%.1f ly0=%.1f wc=%.3f "
                                "fwd=(%.2f,%.2f,%.1f,%.2f,%.2f,%.1f) "
                                "row=(%.2e,%.2e)\n",
                                pdn, u[i].ch ? (char)u[i].ch : '?',
                                u[i].st.frx, u[i].st.fry, u[i].st.frz,
                                lx0, ly0, wc,
                                fwd[0], fwd[1], fwd[2],
                                fwd[3], fwd[4], fwd[5], pw_x, pw_y);
                    }
                }
            }
            if (!pd314) {
                double hx0 = lx0 + shx * (ly0 - sh_py0);
                double hy0 = shy * (lx0 - sh_lx0) + ly0;
                fwd[0] = sf_x * (cs - sn * shy);
                fwd[1] = sf_y * (cs * shx - sn);
                fwd[2] = orgx + hx0 * cs - hy0 * sn;
                fwd[3] = sf_x * (sn + cs * shy);
                fwd[4] = sf_y * (sn * shx + cs);
                fwd[5] = orgy + hx0 * sn + hy0 * cs;
            }
            /* PHASE-QUANTIZED TRANSLATION -- the letter-jitter
             * fix ("when a word shifts or resizes with an event, some
             * letters shift a few pixels").  The warp layer's bytes
             * depend on the translation's FRACTIONAL phase (the
             * bilinear taps land at frac(fwd[2]), frac(fwd[5])), but
             * the F47 layer key is translation-FREE, so a cache hit
             * re-added a SNAPPED translation (floor(+0.5)) and every
             * glyph of an animating line landed on the integer grid at
             * its own rounding boundary: during a \t resize (or any
             * animated re-layout) each letter hopped +-1..2px
             * independently of its neighbours -- probe-measured on an
             * 11-letter word over a 4s \t(\fscx150\fscy150): 991
             * hop events, worst +2px on the tail letter, ALL offsets
             * integer-quantized; with the phase carried through the
             * cache the word scales as one rigid block.  The
             * translation is quantized to a 1/8px grid BEFORE any
             * consumer (minv, warp, layer keys, perspective centers),
             * the phase bucket rides the fill and outline layer keys,
             * and the store/hit normalization uses the EXACT
             * quantized translation -- a hit then places the layer at
             * ox_s + floor(T_n) - floor(T_s): an INTEGER move that
             * keeps the baked subpixel phase.  Residual error is
             * <= 1/16px (sub-visual, finer than the F30b parity
             * standard); 8 buckets per axis bound the extra layer
             * entries.  Integer translations (all static text: the
             * integer-advance pen walk at fscx100) quantize to
             * themselves -- static ink is bit-identical.  The
             * identity-L fast path (F30b) keeps its integer snap
             * inside warp_cov; its class is static ink by
             * construction. */
            int f47_qx, f47_qy;
            /* the EXACT (pre-quantization) translation -- the
             * placement translation below.  The quantized T stays the
             * warp/key/store-normalization side (cache consistency),
 * but the ink is PLACED at the exact position: the 
             * form replaced the translation outright, so a letter's
             * ink only ever moved in 1/2px grid steps, each letter
             * crossing its rounding boundaries at its own times --
             * probe-measured on the OPSigns title flipbook (85 events
             * x 40ms, fscx 140->130 + pos drift): the per-letter ink
             * froze for 4-9 events then jumped 0.5-0.75px (a
             * staircase, blob centroids vs the rigid trend), and the
             * relative letter offsets wobbled +-0.3..1.0px -- the
             * field report's "the sign's letters still move".  With
             * the placement carrying the exact translation, the
             * blit's fractional path (paint_layer's F57d "exact old
             * loop") interpolates the sub-pixel and the ink tracks
             * the flight smoothly; the 1/2px grid still bounds the
             * LAYER KEY cardinality (the storm's entry count is
             * unchanged).  The identity-L class keeps F30b's integer
             * snap (VSFilter rasterizes at the pen's integer device
             * position -- static dialogue parity). */
            double s342_ex = fwd[2], s342_ey = fwd[5];
            static int s345dbg;
            {
                /* the phase grid -- 1/2px default. The
                 * letter-jitter residual is measurement-floor flat
                 * from div=2 up (probe: RMS 0.21-0.24 vs the broken
                 * engine's 0.50-0.53, worst letter hop 0.5px vs
                 * 1-3px), while the warp-layer cache cost of finer
                 * grids is real: the 600-glyph animated storm
                 * measures 9.5 / 9.8 / 13.4 / 14.5 ms per frame at
                 * div 1/2/4/8 -- the extra phase entries thrash the
                 * byte-capped layer cache.  1/2px = +-1/4px ink
                 * placement error, the same sub-visual class the
                 * engine's own F30b parity standard (0.5px) measured.
                 * BRAN_S341_PHASE=1..64 tunes it (1 = the old
                 * integer-snap behavior, the A/B twin).  Static
                 * integer translations quantize to themselves at any
                 * div -- static ink is bit-identical. */
                static int s341_div = -1;
                if (s341_div < 0) {
                    s341_div = 2;
                    const char *e = getenv("BRAN_S341_PHASE");
                    if (e) {
                        int v = atoi(e);
                        if (v >= 1 && v <= 64) s341_div = v;
                    }
                }
                int d = s341_div;
                double bqx = floor(fwd[2]);
                double fqx = fwd[2] - bqx;
                int q8 = (int)floor(fqx * d + 0.5);
                if (q8 >= d) { q8 = 0; bqx += 1.0; }
                fwd[2] = bqx + (double)q8 / d;
                f47_qx = q8;
                double bqy = floor(fwd[5]);
                double fqy = fwd[5] - bqy;
                int r8 = (int)floor(fqy * d + 0.5);
                if (r8 >= d) { r8 = 0; bqy += 1.0; }
                fwd[5] = bqy + (double)r8 / d;
                f47_qy = r8;
            }
            /* the affine above is the UNDIVIDED map (R @ H @ S);
             * the perspective divide rides warp_cov_impl through the
             * org-anchored destination row [pd0,pd1] = R @ [pw_x,pw_y]
             * (conjugating the org-relative divide through R keeps the
             * org fixed: dst = D / (1 + pd.(D - org))).  The divide is
             * armed ONLY when the row is live; the affine fast paths
             * and every frx/fry==0 glyph are untouched. */
            /* inverse: g = S^-1 R^-1 (d - org) - go */
            /* inverse of fwd: g = L^-1 * (world - T), where
             * L = R*S and T = fwd[2..3] (the world of g=0).
 * THE OFF-DIAGONAL SWAP. inv(L) = 1/det *
             * [ d -b; -c a ]; the old code stored minv[1] = -c and
             * minv[3] = -b (TRANSPOSED) and mixed the same two into
             * the translation terms -- the inverse rotated the wrong
             * way.  At frz 0/180 (b=c=0) nothing changed, so dialogue
             * passed every gate; at every other angle the warp
             * sampled mirrored source coords and near 90deg the ink
             * fell off the source box entirely (mid-\t rotated
             * glyphs painted blank, probe-measured: frz72 -> 0px ink
             * vs the oracle's 56px; settled frz90 -> 0px).  Every
             * rotated sign/logo/credit and the outro's \t-spun
             * confetti rendered through this. */
            /* THE DEGENERATE-TRANSFORM SKIP (the YAIAPO
             * S1E5 crash near the end, t=1364770ms = 84s before EOF).
             * The ED karaoke templates stamp inline \fscx0\fscy0 and
             * pop the glyph in through \t(0,200,...\fscx100\fscy100);
             * for the first 0..22ms (and the whole pre-window span
             * of the second syllable group, whose windows open at
             * t1=262+) the unit state is still the inline 0-scale.
             * det = sf_x*sf_y = 0 -> idet = inf -> every minv product
             * NaN -> cov_sample's (int)NaN = INT_MIN wild read.  A
             * zero-scale glyph has no ink by definition: advance the
             * pen and skip the unit entirely (fscx/fry and fscy/frx
             * BOTH contribute to det, so one zero factor is enough).
             * cov_sample carries a second, non-finite belt-and-braces
             * guard for any other NaN source. */
            double det_w = fwd[0] * fwd[4] - fwd[1] * fwd[3];
            if (pd_behind || det_w == 0.0
                || !(det_w > -1e30 && det_w < 1e30)) {
                rp_l += assr_now_ms() - ub_t0;
                pen += m[i].adv + u[i].st.fsp * sx;
                continue;
            }
            double idet = 1.0 / det_w;
            double ia = (fwd[4] * idet), ib = (-fwd[1] * idet);
            double ic = (-fwd[3] * idet), idd = (fwd[0] * idet);
            minv[0] = ia; minv[1] = ib;
            minv[2] = -(ia * fwd[2] + ib * fwd[5]);
            minv[3] = ic; minv[4] = idd;
            minv[5] = -(ic * fwd[2] + idd * fwd[5]);
            int ww, hh; double wox, woy;
            /* per-axis outline (\xbord/\ybord). bord stays
             * the nominal width (growth margins, BS=3 boxes); the
             * DILATE uses the split radii.  Symmetric until the tags
             * set them apart (state init copies bord into both). */
            double bord_px = u[i].st.bord * bbs_scale;
            double bord_x = u[i].st.xbord * bbs_scale;
            double bord_y = u[i].st.ybord * bbs_scale;
            /* the \be PRE-GROW IS DELETED. The outline
             * dilates by bord ONLY; \be softens the layers with N
             * ink-conserving 3x3 box passes (be_passes above).  The
 * pre-grow (bord+be) + gaussian sigma
             * 0.816*sqrt(N) measured +34..+90% ink over the
             * reference on the be-ladder probe -- the "text is
             * still big" on every OP/ED karaoke glyph. */
            /* THE BLUR SIGMA MEASUREMENT. Probe bars burned
             * through the reference (\blur4 / \blur10 / \blur1 on
             * isolated rectangles, erf-fitted 10%-90% crossings):
             * the reference's effective gaussian sigma is 0.83x the
             * requested \blur value (blur4 -> 3.39, blur10 -> 8.1);
             * this engine passed the request straight through as
             * sigma, so every halo rendered ~1.2x wider than the
             * reference -- the "text still looks big / fat" report on
             * every glow and blurred outline (the OP credit line
             * carried +4-5% ink, rows 71-76 of the 50s dump +150-400
             * px/row of excess halo).  The 0.83 factor is applied at
             * ONE place (the sigma every blur_cov call sees), so the
             * warp-cache keys and the padded-canvas growth all stay
             * consistent with what is actually drawn. */
            /* \\be vs \\blur split. g->blur < 0 encodes
 * \\be N. \\be no longer maps to a gaussian at
             * all -- it is N iterated 3x3 box passes on the fill and
             * outline layers (be_passes; ink-conserving, ramp
             * ~1px/side per pass, interior peak preserved -- the
             * probe-measured reference behavior: bord0 be-ladder ink
             * +13/+18/+26% at be1/2/4 vs our old +48/+75/+132%).
 * \\blur S stays the measured gaussian
             * sigma 0.83*S. */
            double be_n = 0.0;
            double blur_px;
            if (u[i].st.blur < 0) {
                be_n = -u[i].st.blur * bbs_scale;
                if (be_n < 0.75) be_n = 0.0;
                if (be_n > 100.0) be_n = 100.0;   /* (see bbox) */
                blur_px = 0.0;
            } else {
                blur_px = u[i].st.blur * bbs_scale * 0.83;
                if (blur_px > 100.0) blur_px = 100.0;  
            }
            /* the layer-cache key must distinguish the two filters:
             * gaussian blur_px >= 0, box-be encoded as -(1+N) */
            double key_blur = be_n >= 1.0 ? -(1.0 + be_n) : blur_px;
            /* LAYER CONTRACT (the "look right" fix):
             * (a) the FILL warps clean (never blurred -- blur lives on
             *     a padded copy), so the glyph keeps its sharp interior;
             *     a blurred fill is only requested when the fill itself
             *     must glow, which is exactly blur_px > 0.15, and then
             *     the blur runs inside a canvas padded 3*sigma so the
 * halo decays to zero INSIDE the bitmap (the 
             *     code blurred inside the bare warp box and clipped
             *     every halo hard at its edge -- the "glow looks
             *     wrong / square cut" defect).
             * (b) the OUTLINE dilates from the CLEAN warped fill
             *     (never from the blurred fill -- the old code
             *     blurred the fill first and dilated THAT, then
             *     blurred the result again: outlines came out 2x
             *     their intended width), then gets ONE blur of its
             *     own into a 3*sigma-padded canvas.
             * Every layer is a content-addressed cache entry (pure
             * function of source coverage + quantized matrix +
             * radii); ownership stays with the cache. */
            uint8_t *W = NULL;
            /* F36: THE BLUR LIVES ON THE OUTLINE, NOT THE FILL.
             * Black-box probes (bord2/blur6 with an opaque blue outline,
             * row+column scans) measured the reference compositing a
             * SHARP 255 fill core with a ~1px AA edge while ONLY the
             * outline ring carries the gaussian (blue ramp out to
             * ~2.6*sigma, peak ~2-3px outside the fill edge, zero halo
 * inside the body). The contract blurred the FILL
             * whenever \blur>0.15: with an outline present the blurred
             * gray fill covered the ring (peak 137 vs the reference's
             * 255 core -- every \blur6 karaoke line read as dim gray
             * mush; the TQQ end "text doesn't turn white/settle" and
             * the ED VLM "cores washed out" verdicts are this).  With
             * bord==0 the reference DOES blur the fill itself (peak
             * 154 at blur6 -- the glow class), so the fill keeps its
             * blur only when there is no outline ring to carry it.
 * \be stays on the fill (the box-pass semantics
             * were calibrated fill-side). */
            double obord_px = bord_px > bord_x ? (bord_px > bord_y ? bord_px : bord_y)
                               : (bord_x > bord_y ? bord_x : bord_y);
            /* THE \be FILL SPLIT -- the same
             * oracle split F36 measured for \blur.  With an outline
             * ring present the reference keeps the FILL edge crisp:
             * Segoe Print 95) runs the fill CONSTANT to the ring with
             * a 1px AA step, while this engine ramped 252 -> 117 over
             * ~6px (be_n blurred the fill; the pale fringe read as
             * ink inside/past the outline on every \be letter -- the
             * OP/ED template class).  be now follows the F36 rule:
             * the fill is softened only when there is no ring to
 * carry it (the bord0 glow class -- 's be-ladder
             * calibration measured the soft fill THERE, and it is
             * unchanged); with a ring, be_passes runs on D alone
             * (the outline branch already applies it). */
            int have_fill_blur = (obord_px <= 0.05)
                               && (be_n >= 1.0 || blur_px > 0.15);
            double pd0_s311 = 0.0, pd1_s311 = 0.0;   /* row */
            uint64_t wkey = wp_mkey(fwd, have_fill_blur ? key_blur : 0.0);
            /* the subpixel phase bucket is layer state now --
             * a hit must only serve the phase it was baked at. */
            wkey = wkey * 0x100000001B3ULL
                 ^ (uint64_t)(f47_qx * 64 + f47_qy)
                   * 0x9E3779B97F4A7C15ULL;
            /* fold the perspective row into the warp
             * key (quantized 1e-6 like the matrix snaps; a flying
             * perspective glyph re-keys, a static one reuses) and
             * arm g_wp_pdiv for the warp_cov calls below.  The row
             * in DESTINATION space is the org-relative [pw_x,pw_y]
             * rotated by frz (the divide direction rides the glyph
             * frame; forward map: dst = R(p/w), so dst_denominator
             * = 1 + [pw] . R^-1 . dst_rel -- equivalently the row
             * [pd0,pd1] = R^-T [pw_x,pw_y] applied to the rotated
             * offset (dst - R(org)).  The fwd translation below
             * already lands at the DIVIDED offset, so the simplest
             * exact form: pd . (dst - fwdT) where fwdT is the
             * divided anchor -- expand to an absolute row. */
            if (pw_x || pw_y) {
                /* the residual row, exact derivation:
                 *   dst = org + (D - org) / (1 - pd . (D - C))
                 * with pd = R^{-T} . [sfy, -sfx] / P and C = fwd[2..3]
                 * (the DIVIDED glyph center the affine lands at).  The
                 * derivation (first-order expansion of the true map
                 * dst = org + R(p * P/(P - g.p)) about the center)
                 * collapses s_c*(P - z_c) = P, so the row needs no
                 * explicit s_c.  R^{-T} for the frz rotation by -rad:
                 * row = [cs*pw_x + sn*pw_y, -sn*pw_x + cs*pw_y]. */
                /* pw is already the final destination-space row
 * (the block rotated and cos-compensated it) */
                double pd0 =  pw_x;
                double pd1 =  pw_y;
                g_wp_pdiv[0] = pd0; g_wp_pdiv[1] = pd1;
                g_wp_porg[0] = orgx; g_wp_porg[1] = orgy;
                g_wp_pcen[0] = fwd[2]; g_wp_pcen[1] = fwd[5];
                /* keep the row for the outline's re-warp below
                 * (each warp_cov_impl call clears the pair) */
                pd0_s311 = pd0; pd1_s311 = pd1;
                int64_t q0 = (int64_t)(pd0 * 1e6 + (pd0 >= 0 ? 0.5 : -0.5));
                int64_t q1 = (int64_t)(pd1 * 1e6 + (pd1 >= 0 ? 0.5 : -0.5));
                wkey = wkey * 0x100000001B3ULL
                     ^ (uint64_t)(q0 * 0x9E3779B97F4A7C15ULL + q1);
                wkey *= 1099511628211ULL;
                /* the residual's shift scales with (D - org),
                 * which the F47 translation-free key does not carry --
                 * a perspective glyph that MOVES (static frx/fry, a
                 * \move or \pos drift) would reuse a layer whose baked
                 * row-shift was computed at the old distance.  Fold
                 * the quantized org-relative center into the key:
                 * static perspective glyphs keep hitting (the sign
                 * rows), moving ones re-key at 8px steps. */
                int64_t qc0 = (int64_t)((fwd[2] - orgx) / 8.0);
                int64_t qc1 = (int64_t)((fwd[5] - orgy) / 8.0);
                wkey = wkey * 0x100000001B3ULL
                     ^ (uint64_t)(qc0 * 0x9E3779B97F4A7C15ULL + qc1);
                wkey *= 1099511628211ULL;
            }
            /* F47: the translation this render wants, snapped
             * exactly like warp_cov's identity fast path (floor(+0.5)).
             * Layer bytes are a function of the LINEAR part; the entry
             * stores glyph-local offsets and the CALLER re-adds the
             * current translation on hit -- moving glyphs reuse their
             * layers without re-warping.  (The first draft applied the
             * translation INSIDE the hit by mutating e->ox: a repeated
             * glyph or a second tick then accumulated the offset and
             * drifted the ink off-canvas -- painted-max 19/2231 on the*/
            /* the EXACT quantized translation (the phase note
             * above) -- store and hit normalize by the same value, so
             * a hit re-adds the current subpixel phase exactly
             * (wox = ox_s + floor(T_n) - floor(T_s), integer).
 * the PLACEMENT translation is the EXACT
             * pre-quantization value for the scaled/rotated class
             * (the quantized T drives the warp, the layer keys and
             * this normalization; the blit interpolates the residual
             * sub-pixel).  The identity-L class keeps the F30b snap
             * (reference parity). */
            double f47_tx, f47_ty;
            double s342_adjx, s342_adjy;
            int s342_ident = (fabs(fwd[0] - 1.0) < 1e-9
                              && fabs(fwd[1]) < 1e-9
                              && fabs(fwd[3]) < 1e-9
                              && fabs(fwd[4] - 1.0) < 1e-9);
            if (s342_ident) {
                f47_tx = floor(fwd[2] + 0.5);   /* F30b: integer snap
 * ( kept DELIBERATE. The flight's sub-pixel is
 * carried ONCE, at the EVENT-COMPOSE level (the 
                 * \move exemption from the identity-v2 snap): the
                 * compose translates the whole (integer-internal,
                 * AA-exact) raster by the exact fractional anchor
                 * delta.  Making the glyph layers fractional TOO was
                 * measured WORSE (the jitter probe: pure-\move sd
                 * 0.59px compose-only vs 0.91px with both -- the
                 * raster's 1/4px re-bake grid and the glyph phase
                 * grid beat against each other).  Static integer
                 * \pos: the snap is a no-op.) */
                f47_ty = floor(fwd[5] + 0.5);
                s342_adjx = s342_adjy = 0.0;
            } else if (getenv("BRAN_S342OFF")) {
                /* A/B twin: the only form (quantized placement) */
                f47_tx = fwd[2];
                f47_ty = fwd[5];
                s342_adjx = s342_adjy = 0.0;
            } else {
                f47_tx = s342_ex;
                f47_ty = s342_ey;
                s342_adjx = s342_ex - fwd[2];  /* exact - quantized */
                s342_adjy = s342_ey - fwd[5];
            }
            if (getenv("BRAN_S345DBG") && (s345dbg++ < 30))
                fprintf(stderr, "S345DBG[%d] ch=%c ident=%d exact=(%.3f,%.3f) "
                        "Tq=(%.3f,%.3f) f47=(%.3f,%.3f) adj=(%.3f,%.3f)\n",
                        s345dbg, u[i].ch ? (char)u[i].ch : '?', s342_ident,
                        s342_ex, s342_ey, fwd[2], fwd[5],
                        f47_tx, f47_ty, s342_adjx, s342_adjy);
            wp_ent_t *wE = wp_lookup(0, src_k0, src_k1, gw, gh, wkey);
            if (wE) {
                W = wE->px; ww = wE->w; hh = wE->h;
                wox = wE->ox + f47_tx;   /* F47: re-add translation */
                woy = wE->oy + f47_ty;
            } else if (have_fill_blur) {
                /* warp clean, then blur inside a padded canvas */
                /* UNIT-LOCAL perspective row.
                 * The row is armed before the fill lookup and consumed
                 * only by a warp; a fill (or fill+outline) cache HIT
                 * skipped the consume, so the row leaked into the next
                 * warp -- any later plain glyph warped under a spinning
                 * 66.29s: the pop-in 'u' (mid-fry, pd -0.0108) armed
                 * and hit; the glow partner's 'w' then warped to a
                 * BLANK 464x389 at x=-6253 (the divide collapses the
 * hull), wp_store cached it, and 's key collision
                 * handed it to the final letter as its fill -- the
                 * hollow 'w'.  The outline's re-warp below already
                 * re-arms; the fill sites now do too, from THIS unit's
                 * saved row (zeros when no perspective), so a stale row
                 * can never reach a warp again. */
                g_wp_pdiv[0] = pd0_s311; g_wp_pdiv[1] = pd1_s311;
                g_wp_porg[0] = orgx; g_wp_porg[1] = orgy;
                g_wp_pcen[0] = fwd[2]; g_wp_pcen[1] = fwd[5];
                uint8_t *CWp = warp_cov(cov, gw, gh, minv, fwd,
                                        &ww, &hh, &wox, &woy);
                if (CWp) {
                    /* place the freshly warped layer at the
                     * EXACT translation (the warp ran at the
                     * quantized T; the blit interpolates the
                     * residual).  Identity: the snap is already in
                     * the warp (adj 0). */
                    wox += s342_adjx;
                    woy += s342_adjy;
                    int pm = 2;
                    if (blur_px > 0.15) {
                        pm = (int)ceil(2.6 * blur_px) + 2;
                        if (pm > 256) pm = 256;
                    } else {
                        pm = (int)ceil(be_n) + 2;
                        if (pm > 256) pm = 256;
                    }
                    if (pm < 2) pm = 2;   /* never negative */
                    int PW = ww + 2 * pm, PH = hh + 2 * pm;
                    if (PW <= 8192 && PH <= 8192) {
                        uint8_t *pad = (uint8_t *)calloc((size_t)PW * PH, 1);
                        if (pad) {
                            for (int y = 0; y < hh; y++)
                                memcpy(pad + (size_t)(y + pm) * PW + pm,
                                       CWp + (size_t)y * ww, (size_t)ww);
                            if (be_n >= 1.0)
                                be_passes(pad, PW, PH, (int)ceil(be_n));
                            else
                                blur_cov(pad, PW, PH, blur_px);
                            wox -= pm; woy -= pm;
                            ww = PW; hh = PH;
                            free(CWp);
                            CWp = pad;
                        }
                    }
                    if (CWp) {
                        /* HUGE LAYERS SKIP THE WP
                         * STORE -- the phone body's blurred fill is
                         * ~1.5MB; three such layers evict over a
                         * third of the 12MB warp cache (2.7ms of
                         * store+eviction per layer).  A rare re-render
                         * on seek is cheaper than the churn. */
                        if ((size_t)ww * hh > 1024u * 1024u) {
                            W = CWp;   /* keep pixels, skip the cache */
                        } else {
                            wE = wp_store(0, src_k0, src_k1, gw, gh,
                                          wkey, CWp, ww, hh, wox, woy,
                                          f47_tx, f47_ty);
                            if (wE) W = wE->px;
                            else W = NULL;
                        }
                    }
                }
            } else {
                /* (see the have_fill_blur site): unit-local row */
                g_wp_pdiv[0] = pd0_s311; g_wp_pdiv[1] = pd1_s311;
                g_wp_porg[0] = orgx; g_wp_porg[1] = orgy;
                g_wp_pcen[0] = fwd[2]; g_wp_pcen[1] = fwd[5];
                W = warp_cov(cov, gw, gh, minv, fwd, &ww, &hh, &wox, &woy);
                if (W) {
                    /* exact-translation placement (see the
                     * have_fill_blur site) */
                    wox += s342_adjx;
                    woy += s342_adjy;
                    wE = wp_store(0, src_k0, src_k1, gw, gh, wkey,
                                  W, ww, hh, wox, woy,
                                  f47_tx, f47_ty);
                    if (wE) W = wE->px; else W = NULL;
                }
            }
            if (W && ww > 0 && hh > 0) {
                int env_k = 255;   /* F3: env at compose */
                assr_gstate_t *gs = &u[i].st;
                /* the outline: dilate the CLEAN warped fill ( 
                 * from cov re-warped when the fill was blurred), then
                 * one blur of its own in a padded canvas.
 * BorderStyle 3 -- no glyph outline (the
                 * box is the border; reference-measured fill-only). */
                uint8_t *D = NULL; int dw2 = 0, dh2 = 0;
                double dox = 0, doy = 0;
                if ((bord_px > 0.05 || bord_x > 0.05 || bord_y > 0.05)
                    && st->border_style != 3) {
                    /* the cache key hashes BOTH radii (the
                     * ED glow flies xbord 0->17 while ybord 0->15). */
                    uint64_t dkey = wp_mkey(fwd, key_blur)
                                    ^ (uint64_t)q16(floor(bord_px * 8.0 + 0.5) / 8.0)
                                      * 0x100000001B3ULL
                                    ^ (uint64_t)q16(floor(bord_x * 8.0 + 0.5) / 8.0)
                                      * 0x2545F4914F6CDD1DULL
                                    ^ (uint64_t)q16(floor(bord_y * 8.0 + 0.5) / 8.0)
                                      * 0x9E3779B97F4A7C15ULL;
                    dkey = dkey * 0x100000001B3ULL
                         ^ (uint64_t)(f47_qx * 64 + f47_qy)
                           * 0x9E3779B97F4A7C15ULL;   /* phase */
                    /* the outline key folds the same
                     * quantized perspective row as the fill's wkey;
 * and the same org-relative center
                     * (the residual's (D - org) dependence). */
                    if (pd0_s311 || pd1_s311) {
                        int64_t q0 = (int64_t)(pd0_s311 * 1e6
                                    + (pd0_s311 >= 0 ? 0.5 : -0.5));
                        int64_t q1 = (int64_t)(pd1_s311 * 1e6
                                    + (pd1_s311 >= 0 ? 0.5 : -0.5));
                        dkey = dkey * 0x100000001B3ULL
                             ^ (uint64_t)(q0 * 0x9E3779B97F4A7C15ULL + q1);
                        dkey *= 1099511628211ULL;
                        int64_t qc0 = (int64_t)((fwd[2] - orgx) / 8.0);
                        int64_t qc1 = (int64_t)((fwd[5] - orgy) / 8.0);
                        dkey = dkey * 0x100000001B3ULL
                             ^ (uint64_t)(qc0 * 0x9E3779B97F4A7C15ULL + qc1);
                        dkey *= 1099511628211ULL;
                    }
                    wp_ent_t *dE = wp_lookup(1, src_k0, src_k1,
                                             gw, gh, dkey);
                    if (dE) {
                        D = dE->px; dw2 = dE->w; dh2 = dE->h;
                        dox = dE->ox + f47_tx;   /* F47 */
                        doy = dE->oy + f47_ty;
                    } else {
                        /* the outline's source: the clean warp.
                         * If the fill entry IS clean we can reuse it
                         * only when it carries no halo padding --
                         * simplest correct form: always re-warp clean
                         * (cache makes it cheap on repeats).
 * re-arm the perspective row
                         * for this second warp (warp_cov_impl clears
                         * it per call). */
                        g_wp_pdiv[0] = pd0_s311; g_wp_pdiv[1] = pd1_s311;
                        g_wp_porg[0] = orgx; g_wp_porg[1] = orgy;
                        g_wp_pcen[0] = fwd[2]; g_wp_pcen[1] = fwd[5];
                        int cww = 0, chh = 0;
                        double cox = 0, coy = 0;
                        int opad = 0;
                        uint8_t *Cw = warp_cov(cov, gw, gh, minv, fwd,
                                               &cww, &chh, &cox, &coy);
                        if (Cw) {
                            /* exact-translation placement (the
                             * fill's note) -- the outline's clean warp
                             * ran at the quantized T; carry the exact
                             * one into dox/doy below via cox/coy. */
                            cox += s342_adjx;
                            coy += s342_adjy;
                            /* elliptical dilation when the
                             * axes split (falls back to the isotropic
                             * dilate_cov otherwise). */
                            D = dilate_cov_xy(Cw, cww, chh,
                                              bord_x, bord_y,
                                              &dw2, &dh2, &opad);
                            if (!D) free(Cw);
                        }
                        if (D) {
                            dox = cox - opad;
                            doy = coy - opad;
                            if (blur_px > 0.15 || be_n >= 1.0) {
                                int pm = 2;
                                if (blur_px > 0.15) {
                                    pm = (int)ceil(2.6 * blur_px) + 2;
                                    if (pm > 256) pm = 256;
                                } else {
                                    pm = (int)ceil(be_n) + 2;
                                    if (pm > 256) pm = 256;
                                }
                                if (pm < 2) pm = 2;   
                                int PW = dw2 + 2 * pm, PH = dh2 + 2 * pm;
                                if (PW <= 8192 && PH <= 8192) {
                                    uint8_t *pad =
                                        (uint8_t *)calloc((size_t)PW * PH, 1);
                                    if (pad) {
                                        for (int y = 0; y < dh2; y++)
                                            memcpy(pad + (size_t)(y + pm) * PW + pm,
                                                   D + (size_t)y * dw2,
                                                   (size_t)dw2);
                                        free(D);
                                        D = pad;
                                        dw2 = PW; dh2 = PH;
                                        dox -= pm; doy -= pm;
                                        if (be_n >= 1.0)
                                            be_passes(D, dw2, dh2,
                                                      (int)ceil(be_n));
                                        else
                                            blur_cov(D, dw2, dh2, blur_px);
                                    }
                                }
                            }
                            /* THE RING MASK, applied AFTER
                             * the blur/be.  The reference's outline
                             * layer is blur(solid stroke) MINUS the
                             * glyph body: the bord5\blur4 glow probe
                             * shows the reference peaking ~226 AT
                             * the contour and cutting to 0 HARD
                             * inside (one pixel), while subtracting
                             * BEFORE the blur halves the peak (the
                             * kernel averages against the interior's
                             * zeros) and leaks ~10px of halo into
                             * the body.  Binary at the 50% contour
                             * of the CLEAN warp, sampled at the
                             * outline canvas's subpixel offset
                             * (zero-padded bilinear: pixels outside
                             * the body bitmap are BODY-FREE, never
                             * clamp to the edge -- a clamp masked
                             * the whole outer ring on one side). */
                            if (Cw && cww > 0 && chh > 0) {
                                double offx = dox - cox;
                                double offy = doy - coy;
                                for (int y = 0; y < dh2; y++) {
                                    /* sample the body field at the
                                     * D pixel's CENTER (both grids
                                     * are [k, k+1) cells) */
                                    double sy = offy + y + 0.5;
                                    if (sy <= -1.0 || sy >= chh + 1.0)
                                        continue;   /* fully outside */
                                    int iy = (int)floor(sy);
                                    double fy = sy - (double)iy;
                                    int iy0 = iy, iy1 = iy + 1;
                                    if (iy0 < 0) iy0 = 0;
                                    if (iy0 > chh - 1) iy0 = chh - 1;
                                    if (iy1 < 0) iy1 = 0;
                                    if (iy1 > chh - 1) iy1 = chh - 1;
                                    int yin0 = (iy >= 0 && iy < chh);
                                    int yin1 = (iy + 1 >= 0
                                                && iy + 1 < chh);
                                    for (int x = 0; x < dw2; x++) {
                                        double sx = offx + x + 0.5;
                                        if (sx <= -1.0 || sx >= cww + 1.0)
                                            continue;
                                        int ix = (int)floor(sx);
                                        double fx = sx - (double)ix;
                                        int ix0 = ix, ix1 = ix + 1;
                                        if (ix0 < 0) ix0 = 0;
                                        if (ix0 > cww - 1) ix0 = cww - 1;
                                        if (ix1 < 0) ix1 = 0;
                                        if (ix1 > cww - 1) ix1 = cww - 1;
                                        int xin0 = (ix >= 0 && ix < cww);
                                        int xin1 = (ix + 1 >= 0
                                                    && ix + 1 < cww);
                                        double v00 = (yin0 && xin0)
                                            ? Cw[(size_t)iy0 * cww + ix0]
                                            : 0.0;
                                        double v10 = (yin0 && xin1)
                                            ? Cw[(size_t)iy0 * cww + ix1]
                                            : 0.0;
                                        double v01 = (yin1 && xin0)
                                            ? Cw[(size_t)iy1 * cww + ix0]
                                            : 0.0;
                                        double v11 = (yin1 && xin1)
                                            ? Cw[(size_t)iy1 * cww + ix1]
                                            : 0.0;
                                        double c =
                                            (v00 * (1.0 - fx)
                                             + v10 * fx) * (1.0 - fy)
                                          + (v01 * (1.0 - fx)
                                             + v11 * fx) * fy;
                                    if (c >= 200.0)
                                        D[(size_t)y * dw2 + x] = 0;
                                    }
                                }
                            }
                            free(Cw);
                            dE = wp_store(1, src_k0, src_k1, gw, gh,
                                          dkey, D, dw2, dh2, dox, doy,
                                          f47_tx, f47_ty); /* F47 */
                            if (!dE) D = NULL;  /* ownership taken */
                        }
                    }
                }
                /* shadow */
                /* BorderStyle 3 -- the box replaces the
                 * glyph outline AND shadow (reference-measured: the
                 * box interior shows pure fill-on-box, no rim, no
                 * offset plate).  Gate both on the style. */
                double shx = st->border_style == 3
                           ? 0 : gs->xshad * bbs_scale;
                double shy = st->border_style == 3
                           ? 0 : gs->yshad * bbs_scale;
                if (fabs(shx) > 1e-6 || fabs(shy) > 1e-6) {
                    /* THE 0.001 GLOW GATE. The OP/ED
                     * templates stamp \xshad0.001\yshad0 with
                     * \alpha&HFF& + \4a&H00&: fill and outline fully
                     * transparent, the ONLY ink is the shadow layer,
                     * and its offset is 0.001 -- a deliberate "glow
                     * directly behind the glyph".  The old >0.01 gate
                     * classified that as "no shadow" and painted
                     * NOTHING (the whole confetti-firework class went
                     * missing: probe YAIAPO L53, the reference paints
                     * 2146px of pure glow at t=217.6, ours 0).
                     * 1e-6 admits every nonzero idiom (0.001, 0.0001,
                     * 0.00001) while skipping a true 0. */
                    /* the shadow silhouette is the UNION of
                     * the outline ring and the fill (the whole glyph
                     * casts the shadow, reference semantics) -- D is
 * a RING since the subtraction, so paint
                     * BOTH layers at the shadow offset; two
                     * source-over passes with the same color compose
                     * to the union alpha.
 * ALPHA-INDEPENDENT, verified by row
                     * profiles against the reference at the ED glow
                     * rows (t=1375): the reference's mean alpha
                     * through a glow row runs ~130-160 with stroke
                     * structure; a ring-only silhouette produced a
                     * flat ~67 haze (no solid glyph), alpha-gating
                     * both layers produced no glow at all.  The
                     * silhouette is the GEOMETRY (fill shape ∪
                     * outline ring) regardless of \1a/\3a -- the OP/
                     * ED templates exploit exactly this: \alpha&HFF&
                     * + \4a&H00& turns the whole event into a pure
                     * white glow whose solid core is the glyph. */
                    paint_layer(dst, bw, bh, bx, by, W, ww, hh,
                                wox + shx, woy + shy,
                                gs->c4.r, gs->c4.g, gs->c4.b,
                                gs->c4.a, env_k);
                    if (D)
                        paint_layer(dst, bw, bh, bx, by, D, dw2, dh2,
                                    dox + shx, doy + shy,
                                    gs->c4.r, gs->c4.g, gs->c4.b,
                                    gs->c4.a, env_k);
                    else if (bord_px <= 0.05
                             && (be_n >= 1.0 || blur_px > 0.15)) {
                        /* the bord0 glow class (\bord0\blurN,
                         * glow in \4c at a ~0 offset).  The reference
                         * blurs the SOLID shadow layer, so the glyph
                         * core saturates at 255 and only the rim
                         * softens; our fill W is blurred at raster,
                         * so a thin stroke's peak lands ~150 and a
                         * single coat reads as gray mush (the VLM
                         * "cores washed out" ED verdict).  A second
                         * source-over coat of the same shape gives
                         * 1-(1-a)^2 -- the saturation the reference
                         * shows.  Only when there is no outline ring
                         * to thicken the silhouette. */
                        paint_layer(dst, bw, bh, bx, by, W, ww, hh,
                                    wox + shx, woy + shy,
                                    gs->c4.r, gs->c4.g, gs->c4.b,
                                    gs->c4.a, env_k);
                    }
                }
                /* outline */
                if (D) {
                    assr_col_t c3 = gs->c3;
                    if (u[i].kar_mode == 2 && t < u[i].kar_ms)
                        c3 = gs->c2;    /* \ko: outline karaoke */
                    paint_layer(dst, bw, bh, bx, by, D, dw2, dh2,
                                dox, doy, c3.r, c3.g, c3.b, c3.a, env_k);
                }
                /* fill */
                assr_col_t c1 = gs->c1;
                int kar_painted = 0;   /* F22: sweep owned it */
                if (u[i].kar_mode == 1 && t < u[i].kar_ms)
                    c1 = gs->c2;        /* \k: fill karaoke (hard switch) */
                if (u[i].kar_mode == 2 && t < u[i].kar_ms)
                    c1 = gs->c2;    /* F22: \ko fills too (ksem) */
                if (u[i].kar_mode == 3 && t <= u[i].kar_ms)
                    c1 = gs->c2;    /* F22: \kf unsung = c2 */
                /* F22: \kf is a SWEEP, not a hard switch: the
                 * primary fill grows linearly across the slot's own
                 * duration (ksem oracle probes: at slot fraction f the
                 * c1/c2 boundary sits at f of the SLOT's full pen
                 * width -- white_x(t=1600) = 914..973 on a 914..1003
 * line = exactly f=0.2 into syllable B). The 
                 * F21 form had TWO defects the ksem matrix exposed:
                 * (a) it accumulated kar_slot_w DURING the glyph walk,
                 * so every glyph measured the boundary against a
                 * PARTIAL slot width (the fill trailed its true
                 * position -- "karaoke is slow"); (b) the sweep painted
                 * base+clip and then FELL THROUGH to the plain final
                 * coat with c1 reset to c2, which re-covered the
                 * clipped white -- mid-sweep syllables never showed
                 * their filled part, and unsung mode-3 glyphs painted
                 * plain c1 (glyph B rendered WHITE before its slot:
                 * the fill looked reversed/"jumping").  The span is
                 * now pre-pass stamped per unit (kar_pen0/kar_slotw)
                 * and the mode-3 branch OWNS the whole paint: c2 base
                 * + c1 clipped to the boundary, no trailing coat. */
                if (u[i].kar_mode == 3 && u[i].kar_dur > 0
                    && t > u[i].kar_ms && u[i].kar_slotw > 0.5) {
                    double f = (double)(t - u[i].kar_ms)
                               / (double)u[i].kar_dur;
                    if (f < 1.0) {
                        /* base coat: whole glyph in c2 (unsung) */
                        paint_layer(dst, bw, bh, bx, by, W, ww, hh,
                                    wox, woy,
                                    gs->c2.r, gs->c2.g, gs->c2.b,
                                    gs->c2.a, env_k);
                        /* boundary (pen space) -> glyph-local column
                        /* boundary directly in bitmap space: the
                         * glyph's bitmap origin wox corresponds to
                         * pen-space pen (ink-relative placement), so
                         * bitmap x of the boundary = wox + (bnd - pen).
                         * Clipping by the glyph-local fraction (the
 * form) quantized to the glyph's own
                         * width and drifted up to ~4px from the
                         * oracle's linear sweep on wide glyphs. */
                        double adv_i = m[i].adv + u[i].st.fsp * sx;
                        double bnd = u[i].kar_pen0 + f * u[i].kar_slotw;
                        double clip_x = wox + (bnd - pen);
                        if (clip_x > wox + (double)ww)
                            clip_x = wox + (double)ww;
                        if (clip_x > wox + 0.5) {
                            paint_layer_xclip(
                                dst, bw, bh, bx, by, W, ww, hh,
                                wox, woy, gs->c1.r, gs->c1.g,
                                gs->c1.b, gs->c1.a, env_k,
                                wox, clip_x);
                        }
                        (void)adv_i;
                        kar_painted = 1;  /* the final coat must NOT
                                            re-cover this */
                    }
                    /* f >= 1: slot complete -> plain c1 below */
                }
                luBmid = assr_now_ms() - luMid_t;
                if (!kar_painted)
                    paint_layer(dst, bw, bh, bx, by, W, ww, hh, wox, woy,
                                c1.r, c1.g, c1.b, c1.a, env_k);
            }

            rp_l += assr_now_ms() - ub_t0;  /* fixed close */
            pen += m[i].adv + u[i].st.fsp * sx;
        }
    }

    /* ---- clip ----------------------------------------------------------
 * every clip the event carries applies, in tag order
     * (intersection) -- see the evgeo multi-clip note. */
    for (int ci = -1; ci < geo.n_extra_clips; ci++) {
        int c_mode, c_inv, c_scale;
        double c_x1, c_y1, c_x2, c_y2;
        const char *c_draw;
        if (ci < 0) {
            c_mode = geo.clip_mode; c_inv = geo.clip_inv;
            c_scale = geo.clip_scale;
            c_x1 = geo.cx1; c_y1 = geo.cy1;
            c_x2 = geo.cx2; c_y2 = geo.cy2;
            c_draw = geo.clip_draw;
        } else {
            c_mode = geo.extra_clips[ci].mode;
            c_inv = geo.extra_clips[ci].inv;
            c_scale = geo.extra_clips[ci].scale;
            c_x1 = geo.extra_clips[ci].x1;
            c_y1 = geo.extra_clips[ci].y1;
            c_x2 = geo.extra_clips[ci].x2;
            c_y2 = geo.extra_clips[ci].y2;
            c_draw = geo.extra_clips[ci].draw;
        }
        if (c_mode == 1) {
            double rx0 = c_x1 * sx, ry0 = c_y1 * sy;
            double rx1 = c_x2 * sx, ry1 = c_y2 * sy;
            for (int y = 0; y < bh; y++)
                for (int x = 0; x < bw; x++) {
                    double wx = bx + x, wy = by + y;
                    int inside = wx >= rx0 && wx < rx1 && wy >= ry0 && wy < ry1;
                    if (c_inv) inside = !inside;
                    if (!inside) {
                        uint8_t *D = dst + (y * bw + x) * 4;
                        D[0] = D[1] = D[2] = D[3] = 0;
                    }
                }
        } else if (c_mode == 2 && c_draw[0]) {
            /* the clip mask is cached per (path, scale, mask
             * geometry, inverse) -- the full-frame poly_fill ran on every
             * animation frame of the credits crawl */
            cl_ent_t *ce = cl_lookup(c_draw, c_scale, sx, sy, c_inv);
            if (ce) {
                int mx0 = ce->ox, my0 = ce->oy, CW = ce->w, CH = ce->h;
                const uint8_t *mask = ce->mask;
                for (int y = 0; y < bh; y++)
                    for (int x = 0; x < bw; x++) {
                        int ix = bx + x - mx0, iy = by + y - my0;
                        int keep;
                        if (ix < 0 || iy < 0 || ix >= CW || iy >= CH)
                            keep = 0;
                        else
                            keep = mask[iy * CW + ix] >= 128;
                        if (c_inv) keep = !keep;
                        if (!keep) {
                            uint8_t *D = dst + (y * bw + x) * 4;
                            D[0] = D[1] = D[2] = D[3] = 0;
                        }
                    }
            }
        }
    }

    free(L); free(m); assr_free_units(u, n);
    im->ev_idx = evi;
    im->made_ms = (uint32_t)now_ms;   /* stale-age basis */
    im->gen = sc->gen_eff;            /* seek epoch */
    im->made_t = t;                   /* ...and event-relative time */
    im->bx = bx; im->by = by; im->bw = bw; im->bh = bh;
    /* the exact frame-space anchor rides the entry; a ckey
     * donor hit shifts the receiver's placement by the anchor delta
     * (doubles, never floored -- flooring put a 0.6px systematic
     * bias on the 18-flip ornament). */
    im->anchx = ax; im->anchy = ay;
    if (g_pp_on == 1) {
        rp_rest = assr_now_ms() - rp_t0 - rp_parse - rp_meas - rp_lay;
        static double evt_min_ms = -1.0;
        if (evt_min_ms < 0.0) {
            const char *em = getenv("BRAN_EVT_MINMS");
            evt_min_ms = em ? atof(em) : 100.0;
        }
        if (rp_t0 >= 0 && (rp_parse + rp_meas + rp_lay + rp_rest) > evt_min_ms)
            fprintf(stderr,
                "EVT ev=%d t=%d | parse=%.1f meas=%.1f lay=%.1f "
                "raster+compose=%.1f | tot=%.1fms "
                "[fetch=%.1f layercmp=%.1f units=%d r1=%.1f r2=%.1f "
                "r3=%.1f post=%.1f | warp=%.1f blur=%.1f dil=%.1f "
                "store=%.1f paint=%.1f drfill=%.1f diln=%.0f edt=%.1f edtw=%.1f "
                "dseed=%.1f edtrun=%.1f dthr=%.1f xyseed=%.1f xythr=%.1f "
                "wplook=%ld wpsteps=%ld wphitsteps=%ld]\n",
                evi, now_ms, rp_parse, rp_meas, rp_lay, rp_rest,
                rp_parse + rp_meas + rp_lay + rp_rest,
                rp_g, rp_l, n, r2 - r1, r3 - r2,
                rp_rest - rp_g - rp_l,
                g_rp_warp, g_rp_blur, g_rp_dil, g_rp_store,
                g_rp_paint, g_rp_drfill, g_dil_n,
                g_rp_edt, g_rp_edtw, g_rp_dseed, g_rp_edtrun,
                g_rp_dthr, g_rp_xyseed, g_rp_xythr,
                g_wp_lookups, g_wp_steps, g_wp_steps_hit);
    }
    im->px = dst;
    im->lru = ++g_evimg_lru;
    /* F1/F3: the cache identity lives ON the entry now (the
 * compose loop copied a memset-zeroed slot -> bucket 0 on
     * every animated entry -> cache_get never matched -> the outro
     * re-rasterized the whole storm on every pass: 5409 renders /
     * 0 hits across 3 storm moments, measured on the baseline). */
    im->bucket = cache_bucket;
    im->ckey = cache_ckey;
    im->env_cur = (uint8_t)(env < 0 ? 0 : (env > 255 ? 255 : env));
    im->fr_ax = ax; im->fr_ay = ay;
    if (g_dbg_act)
        fprintf(stderr, "EVSIZE ev=%d bw=%d bh=%d bytes=%lld\n",
                evi, bw, bh, (long long)((size_t)bw * bh * 4));
    /* the ink bbox -- a clip can zero most of the frame;
     * the overlay compose then skips the empty border entirely */
    {
        int minx = bw, miny = bh, maxx = -1, maxy = -1;
        for (int y = 0; y < bh && maxy < 0; y++) {
            const uint8_t *P = dst + (size_t)y * bw * 4 + 3;
            for (int x = 0; x < bw; x++)
                if (P[(size_t)x * 4]) {
                    if (x < minx) minx = x;
                    if (x > maxx) maxx = x;
                    miny = y; maxy = y;
                    break;
                }
        }
        if (maxy >= 0) {
            for (int y = bh - 1; y > maxy; y--) {
                const uint8_t *P = dst + (size_t)y * bw * 4 + 3;
                for (int x = 0; x < bw; x++)
                    if (P[(size_t)x * 4]) {
                        if (x < minx) minx = x;
                        if (x > maxx) maxx = x;
                        maxy = y;
                        break;
                    }
            }
            /* full column scan between miny/maxy for the tight x */
            for (int y = miny; y <= maxy; y++) {
                const uint8_t *P = dst + (size_t)y * bw * 4 + 3;
                for (int x = 0; x < minx; x++)
                    if (P[(size_t)x * 4]) { minx = x; break; }
                for (int x = bw - 1; x > maxx; x--)
                    if (P[(size_t)x * 4]) { maxx = x; break; }
            }
        }
        im->ibx = minx; im->iby = miny;
        im->ibw = maxx - minx + 1; im->ibh = maxy - miny + 1;
        if (maxx < 0) { im->ibw = 0; im->ibh = 0; }
    }
    return 1;
}

/* ---- the per-event image cache (LRU over (event, bucket) pairs) ------- */

/* F5: HASH INDEX over the image cache. The probe
 * was a linear scan per active event: at the outro's 1600 events x
 * ~1600 entries that is 2.5M comparisons per compose pass (~15ms of
 * pure lookup on top of the raster churn).  This table maps
 * hash(ev_idx,bucket) -> entry index (open addressing, 8192 slots,
 * 2x the entry cap for a healthy load factor).  It is rebuilt after
 * any compaction (release/purge/seek) and appended on insert; a
 * victim reuse marks the slot tombstone (probe continues). */
#define ASSR_HIDX_N 8192
static uint32_t evkey_hash(int evi, int bucket)
{
    uint32_t h = (uint32_t)evi * 2654435761u;
    h ^= (uint32_t)bucket * 40503u;
    h ^= h >> 13;
    h *= 1274126177u;
    h ^= h >> 16;
    return h;
}

/* the index lives on the script; NULL until first use */
static int *sc_hidx(assr_script_t *sc)
{
    if (!sc) return NULL;
    if (!sc->hidx) {
        sc->hidx = (int *)malloc(sizeof(int) * ASSR_HIDX_N);
        if (!sc->hidx) return NULL;
        for (int i = 0; i < ASSR_HIDX_N; i++) sc->hidx[i] = -1;
        /* index the existing entries (cold start after alloc) */
        for (int i = 0; i < sc->img_cache_n; i++) {
            uint32_t h = evkey_hash(sc->img_cache[i].ev_idx,
                                    sc->img_cache[i].bucket);
            for (uint32_t p = h & (ASSR_HIDX_N - 1); ;
                 p = (p + 1) & (ASSR_HIDX_N - 1)) {
                if (sc->hidx[p] < 0) {
                    sc->hidx[p] = i;
                    break;
                }
            }
        }
    }
    return sc->hidx;
}

static void sc_hidx_reset(assr_script_t *sc)
{
    if (sc && sc->hidx) {
        free(sc->hidx);
        sc->hidx = NULL;
    }
}

static void sc_hidx_add(assr_script_t *sc, int entry_i)
{
    if (!sc || !sc->hidx || entry_i < 0
        || entry_i >= sc->img_cache_n) return;
    uint32_t h = evkey_hash(sc->img_cache[entry_i].ev_idx,
                            sc->img_cache[entry_i].bucket);
    int reuse = -1;
    for (uint32_t p = h & (ASSR_HIDX_N - 1); ;
         p = (p + 1) & (ASSR_HIDX_N - 1)) {
        if (sc->hidx[p] == -1) {
            /* end of chain: insert here or at a passed tombstone */
            sc->hidx[reuse >= 0 ? (uint32_t)reuse : p] = entry_i;
            return;
        }
        if (sc->hidx[p] == entry_i) return;   /* already indexed */
        /* a reaper tombstone is a free insert slot (keeps
         * probe chains short without a rebuild). */
        if (sc->hidx[p] == -2 && reuse < 0) reuse = (int)p;
    }
}

/* ---- the ckey donor index (open addressing, 4096) ----- */
#define ASSR_CK_CAP 4096
/* F28 fwd: defined later (section 9) */
static uint64_t event_content_key(assr_script_t *sc, int evi,
                                  int vid_w, int vid_h);
static int event_animated(assr_script_t *sc, int evi);
static uint64_t ck_hash(uint64_t k)
{
    k ^= k >> 33; k *= 0xff51afd7ed558ccdULL;
    k ^= k >> 33; k *= 0xc4ceb9fe1a85ec53ULL;
    k ^= k >> 33;
    return k;
}
static void ck_init(assr_script_t *sc)
{
    if (sc->ck_keys) return;
    sc->ck_keys = (uint64_t *)calloc(ASSR_CK_CAP, sizeof(uint64_t));
    sc->ck_ent = (int *)malloc(sizeof(int) * ASSR_CK_CAP);
    if (sc->ck_ent)
        for (int i = 0; i < ASSR_CK_CAP; i++) sc->ck_ent[i] = -1;
    sc->ck_n = 0;
    sc->ck_cap = ASSR_CK_CAP;
}
/* F28: the ckey liveness map. Built lazily once per
 * script (after the event table is complete -- the first reaper
 * pass), one pass over n_ev with the pos-stripped content hash
 * already used for ckeys.  Small open-addressing table, 2^13 for
 * the corpus class (2000 events, ~100 distinct flipbook keys). */
#define ASSR_CKL_CAP (1u << 13)
static void ckl_build(assr_script_t *sc)
{
    if (!sc || sc->ckl_key) return;
    sc->ckl_key = (uint64_t *)calloc(ASSR_CKL_CAP,
                                     sizeof(uint64_t));
    sc->ckl_end = (int32_t *)calloc(ASSR_CKL_CAP, sizeof(int32_t));
    if (!sc->ckl_key || !sc->ckl_end) {
        free(sc->ckl_key); sc->ckl_key = NULL;
        free(sc->ckl_end); sc->ckl_end = NULL;
        return;
    }
    sc->ckl_cap = ASSR_CKL_CAP;
    for (int evi = 0; evi < sc->n_ev; evi++) {
        const assr_event_t *ev = &sc->ev[evi];
        if (ev->is_comment || !ev->text) continue;
        if (event_animated(sc, evi)) continue;   /* no ckey class */
        uint64_t k = event_content_key(sc, evi, 0, 0);
        if (!k) continue;
        /* vid dims are key inputs; the map must not be dim-locked.
         * The event dim at build time is unknown -> key WITHOUT the
         * dims (style+margins+text), and the lookup below also
         * strips them: the liveness question is content-only. */
        uint32_t h = (uint32_t)(ck_hash(k) & (ASSR_CKL_CAP - 1));
        for (uint32_t guard = 0; guard < ASSR_CKL_CAP; guard++) {
            if (sc->ckl_key[h] == 0) {
                sc->ckl_key[h] = k;
                sc->ckl_end[h] = (int32_t)ev->end_ms;
                sc->ckl_n++;
                break;
            }
            if (sc->ckl_key[h] == k) {
                if (ev->end_ms > sc->ckl_end[h])
                    sc->ckl_end[h] = (int32_t)ev->end_ms;
                break;
            }
            h = (h + 1) & (ASSR_CKL_CAP - 1);
        }
    }
}

/* F28: is this ckey still demanded at now_ms (any event
 * with the same content key ends at/after now - 50 grace)?
 * The event_content_key hashes vid_w/vid_h as the FIRST terms;
 * stripping them for the map means re-deriving the content hash
 * without dims -- event_content_key(sc, evi, 0, 0) does exactly
 * that from the event side; from the ENTRY side we only have the
 * dim-locked ckey.  So the liveness check runs from the EVENT
 * (the entry's ev_idx), not from the entry's ckey: cheap, exact,
 * no dim coupling. */
static int ckey_live(assr_script_t *sc, int evi, int now_ms)
{
    if (!sc || evi < 0 || evi >= sc->n_ev) return 0;
    const assr_event_t *ev = &sc->ev[evi];
    if (ev->is_comment || !ev->text) return 0;
    if (event_animated(sc, evi)) return 0;
    uint64_t k = event_content_key(sc, evi, 0, 0);
    if (!k) return 0;
    if (!sc->ckl_key) ckl_build(sc);
    if (!sc->ckl_key) return 0;
    uint32_t h = (uint32_t)(ck_hash(k) & (ASSR_CKL_CAP - 1));
    for (uint32_t guard = 0; guard < ASSR_CKL_CAP; guard++) {
        if (sc->ckl_key[h] == 0) return 0;
        if (sc->ckl_key[h] == k)
            return now_ms <= sc->ckl_end[h] + 50;
        h = (h + 1) & (ASSR_CKL_CAP - 1);
    }
    return 0;
}

static void ck_add(assr_script_t *sc, uint64_t key, int ent)
{
    if (!key || ent < 0) return;
    ck_init(sc);
    if (!sc->ck_keys || !sc->ck_ent) return;
    uint64_t h = ck_hash(key) & (ASSR_CK_CAP - 1);
    for (int guard = 0; guard < ASSR_CK_CAP; guard++) {
        if (sc->ck_keys[h] == 0) {
            sc->ck_keys[h] = key; sc->ck_ent[h] = ent; sc->ck_n++;
            return;
        }
        if (sc->ck_keys[h] == key) {   /* refresh to newest entry */
            sc->ck_ent[h] = ent;
            return;
        }
        h = (h + 1) & (ASSR_CK_CAP - 1);
    }
    /* full: fall back to the linear scan (correct, slower once) */
}
static void ck_del(assr_script_t *sc, uint64_t key, int ent)
{
    if (!key || !sc->ck_keys) return;
    uint64_t h = ck_hash(key) & (ASSR_CK_CAP - 1);
    for (int guard = 0; guard < ASSR_CK_CAP; guard++) {
        if (sc->ck_keys[h] == 0) return;
        if (sc->ck_keys[h] == key
            && (ent < 0 || sc->ck_ent[h] == ent)) {
            sc->ck_keys[h] = 0; sc->ck_ent[h] = -1; sc->ck_n--;
            return;   /* tombstone-free: 0-slot ends probes; a later
                       * re-add lands at the first free slot */
        }
        h = (h + 1) & (ASSR_CK_CAP - 1);
    }
}

static struct assr_evimg *cache_get(assr_script_t *sc, int evi,
                                    int bucket, uint64_t ckey)
{
    /* F5: probe the hash index first (O(1)); fall back to
     * the scan only when the index is unavailable (allocation
     * failure at 8192 ints = 32KB -- not expected). */
    int *hidx = sc_hidx(sc);
    if (hidx) {
        uint32_t h = evkey_hash(evi, bucket);
        for (uint32_t p = h & (ASSR_HIDX_N - 1); ;
             p = (p + 1) & (ASSR_HIDX_N - 1)) {
            int i = sc->hidx[p];
            if (i == -1) break;          /* end of probe chain */
            /* -2 = deleted-by-reaper slot; the chain must
             * keep probing past it (linear-probing invariant), but a
             * deleted slot can never match. */
            if (i == -2) continue;
            if (i < sc->img_cache_n
                && sc->img_cache[i].ev_idx == evi
                && sc->img_cache[i].bucket == bucket) {
                if (sc->img_cache[i].px || sc->img_cache[i].bw == 0) {
                    sc->img_cache[i].lru = ++g_evimg_lru;
                    return &sc->img_cache[i];
                }
            }
        }
    } else {
        for (int i = 0; i < sc->img_cache_n; i++)
            if (sc->img_cache[i].ev_idx == evi &&
                sc->img_cache[i].bucket == bucket) {
                if (sc->img_cache[i].px || sc->img_cache[i].bw == 0) {
                    sc->img_cache[i].lru = ++g_evimg_lru;
                    return &sc->img_cache[i];
                }
            }
    }
    /* donor path: the same content rendered for a different
     * event (the flipbook share). The caller detects the hit via
     * ev_idx != evi and shifts the placement by the anchor delta.
     * Only inked entries donate (a zero-size entry is a broken
     * render, not a valid donor).  Statics only (few ckeys; the scan
     * is bounded by the static population, not the storm). */
    if (ckey) {
        /* probe the ckey index first (the storm's misses
         * paid a full O(n) scan each; now O(1)).  The indexed entry
         * may itself have been freed by the reaper (px==NULL) or
         * evicted-and-reused (ckey changed): validate before use,
         * fall back to the scan only on a stale index. */
        if (sc->ck_keys) {
            uint64_t h = ck_hash(ckey) & (ASSR_CK_CAP - 1);
            for (int guard = 0; guard < ASSR_CK_CAP; guard++) {
                if (sc->ck_keys[h] == 0) break;
                if (sc->ck_keys[h] == ckey) {
                    int i = sc->ck_ent[h];
                    if (i >= 0 && i < sc->img_cache_n
                        && sc->img_cache[i].ckey == ckey
                        && sc->img_cache[i].px) {
                        sc->img_cache[i].lru = ++g_evimg_lru;
                        return &sc->img_cache[i];
                    }
                    break;   /* stale index: fall to the scan */
                }
                h = (h + 1) & (ASSR_CK_CAP - 1);
            }
        }
        for (int i = 0; i < sc->img_cache_n; i++)
            if (sc->img_cache[i].ckey == ckey && sc->img_cache[i].px) {
                sc->img_cache[i].lru = ++g_evimg_lru;
                return &sc->img_cache[i];
            }
    }
    return NULL;
}

/* reap entries until the cache fits its byte budget
 * (never the entry the caller is about to fill -- a slot without px
 * is skipped by the px!=NULL guard) */
/* remove a slot from the hash index WITHOUT breaking other
 * probe chains: mark the slot with -2 (deleted).  cache_get's chain
 * walk must skip -2 but keep probing (a -1 ends it).  Used by the
 * reaper (freed px must not be findable: a stale hit returned a
 * zero-size entry and -- worse -- masked the real entry behind it in
 * the chain, converting hits into misses and re-renders: part of the
 * post-storm "simple text has trouble" residue). */
static void sc_hidx_del(assr_script_t *sc, int entry_i)
{
    if (!sc || !sc->hidx || entry_i < 0
        || entry_i >= sc->img_cache_n) return;
    uint32_t h = evkey_hash(sc->img_cache[entry_i].ev_idx,
                            sc->img_cache[entry_i].bucket);
    for (uint32_t p = h & (ASSR_HIDX_N - 1); ;
         p = (p + 1) & (ASSR_HIDX_N - 1)) {
        int v = sc->hidx[p];
        if (v < 0) break;             /* end of chain: not indexed */
        if (v == entry_i) { sc->hidx[p] = -2; return; }
    }
}

/* reaper: ONE accounting pass, then free victims with a
 * running total (the old loop recounted all bytes and rescanned all
 * entries per victim, 64 victims max per call -- under the storm
 * that is O(64*n) with the recount per pass, and the cap let the
 * cache sit over budget through several worker ticks).  Unbounded
 * victim count is safe: each iteration frees one entry and reduces
 * the running total; the loop ends at the budget or when only `keep`
 * has pixels. */
static void cache_bound(assr_script_t *sc, struct assr_evimg *keep)
{
    if (!sc || !sc->img_cache) return;
    double cb0 = assr_now_ms();   /* profiling */
    size_t tot = 0;
    for (int i = 0; i < sc->img_cache_n; i++)
        if (sc->img_cache[i].px)
            tot += (size_t)sc->img_cache[i].bw
                   * (size_t)sc->img_cache[i].bh * 4;
    size_t cap = assr_cache_bytes_effective(
        sc->last_w > 0 ? sc->last_w : 1920,
        sc->last_h > 0 ? sc->last_h : 1080);
    while (tot > cap) {
        int victim = -1;
        for (int i = 0; i < sc->img_cache_n; i++)
            if (sc->img_cache[i].px && &sc->img_cache[i] != keep
                && sc->img_cache[i].pin != sc->pin_gen  /* F10 */
                && (victim < 0 || sc->img_cache[i].lru
                              < sc->img_cache[victim].lru))
                victim = i;
        if (victim < 0) return;
        tot -= (size_t)sc->img_cache[victim].bw
               * (size_t)sc->img_cache[victim].bh * 4;
        ck_del(sc, sc->img_cache[victim].ckey, victim);
        free(sc->img_cache[victim].px);
        sc->img_cache[victim].px = NULL;
        sc->img_cache[victim].ckey = 0;
        sc_hidx_del(sc, victim);
    }
    g_pp_bound += assr_now_ms() - cb0;
}

static struct assr_evimg *cache_put(assr_script_t *sc)
{
    if (sc->img_cache_n < ASSR_CACHE_MAX) {
        if (sc->img_cache_n >= sc->img_cache_cap) {
            int cap = sc->img_cache_cap ? sc->img_cache_cap * 2 : 8;
            struct assr_evimg *nc = (struct assr_evimg *)realloc(
                sc->img_cache, sizeof(struct assr_evimg) * cap);
            if (!nc) return NULL;
            memset(nc + sc->img_cache_n, 0,
                   sizeof(struct assr_evimg) * (cap - sc->img_cache_n));
            sc->img_cache = nc;
            sc->img_cache_cap = cap;
        }
        return &sc->img_cache[sc->img_cache_n++];
    }
    /* evict the LRU entry.
 * NO index reset. The old sc_hidx_reset here freed the
     * whole hash index on every slot-reuse at the 2048-entry cap --
     * and the next cache_get rebuilt it by scanning every entry
     * (O(n) per lookup until repopulated, repeatedly, exactly during
     * the storm compose where the cache sits at the cap).  The
     * victim leaves the index via sc_hidx_del (chain-preserving);
     * the caller's sc_hidx_add indexes the new occupant. */
    int victim = -1;
    for (int i = 0; i < sc->img_cache_n; i++) {
        if (sc->img_cache[i].pin == sc->pin_gen) continue;  /* F10 */
        if (victim < 0 || sc->img_cache[i].lru < sc->img_cache[victim].lru)
            victim = i;
    }
    if (victim < 0) return NULL;   /* everything pinned: refuse the
                                    * store (caller frees slot.px) */
    ck_del(sc, sc->img_cache[victim].ckey, victim);
    free(sc->img_cache[victim].px);
    sc->img_cache[victim].px = NULL;
    sc_hidx_del(sc, victim);
    /* a reused slot must never carry the previous occupant's
     * content identity or anchor into its next life. */
    sc->img_cache[victim].ckey = 0;
    sc->img_cache[victim].anchx = 0.0;
    sc->img_cache[victim].anchy = 0.0;
    return &sc->img_cache[victim];
}

/* fwd: event_animated is defined below (section 9) */
static int event_animated(assr_script_t *sc, int evi);

/* karaoke classification, LAZY + cached on the event.
 * Karaoke (\k/\kf/\ko) switches ink at slot times, so its raster is
 * time-keyed (raw bucket); a pure \fad/\t/\move event's INK changes
 * only inside \t/\move windows (window-grained key, F2) and its
 * fade envelope is compose-side (F3).  flags_hint: -1 unscanned. */
#define ASSR_EVF_KARAOKE 1
static int event_flags(assr_script_t *sc, int evi)
{
    if (!sc || evi < 0 || evi >= sc->n_ev) return 0;
    assr_event_t *ev = &sc->ev[evi];
    if (ev->is_comment || !ev->text) return 0;
    if (ev->flags_hint >= 0) return ev->flags_hint;
    int fl = 0;
    const char *p = ev->text;
    while ((p = strchr(p, '\\')) != NULL) {
        char c1 = p[1], c2 = p[2];
        if ((c1 == 'k' && (c2 == 'f' || c2 == 'o' || c2 == '('
                           || (c2 >= '0' && c2 <= '9')))
            /* \K = the SSA \kf form */
            || (c1 == 'K' && c2 >= '0' && c2 <= '9')) {
            fl = ASSR_EVF_KARAOKE;
            break;
        }
        p++;
    }
    ev->flags_hint = fl;
    return fl;
}

/* F3: COMPOSE-SIDE envelope + anchor for a cached entry.
 * The raster is ink-only (env baked at 255, anchored wherever the
 * epoch's render sampled it); the per-frame VISUAL state -- the \fad
 * envelope and the \move flight position -- is derived HERE from a
 * cheap tag scan (no unit parse, no measure: ~1us for a confetti
 * event) and applied at blit time:
 *   env     : the 0..255 opacity multiplier
 *   (ox,oy) : the frame anchor MINUS the entry's stored raster
 *             anchor (the placement shift, doubles)
 * \t-animated anchor changes (e.g. \t(\pos)) are NOT covered here --
 * they change ink layout and re-render through the window key. */
/* F45: build (once) / fetch the per-event memo. Worker-only
 * lazy write, same contract as flags_hint.  Returns NULL for comment /
 * empty events and on allocation failure (the callers then take the
 * conservative -2 raw-bucket path: correct, merely slower). */
static assr_evmeta_t *ev_meta(assr_script_t *sc, int evi)
{
    if (!sc || evi < 0 || evi >= sc->n_ev) return NULL;
    const assr_event_t *ev = &sc->ev[evi];
    if (ev->is_comment || !ev->text || !ev->text[0]) return NULL;
    if (!sc->ev_meta) {
        sc->ev_meta = (assr_evmeta_t **)calloc((size_t)sc->n_ev,
                                               sizeof *sc->ev_meta);
        if (!sc->ev_meta) return NULL;
    }
    assr_evmeta_t *mt = sc->ev_meta[evi];
    if (mt) return mt;
    int dur = ev->end_ms - ev->start_ms;
    /* win[] grows in two steps (\t pass, then the folded move window);
     * a fixed 256 cap matches event_epoch's table semantics exactly */
    int (*win)[2] = (int (*)[2])malloc(sizeof(int[2]) * 256);
    if (!win) return NULL;
    mt = (assr_evmeta_t *)calloc(1, sizeof *mt);
    if (!mt) { free(win); return NULL; }
    sc->ev_meta[evi] = mt;
    int n_win = 0;
    int anim = 0;
    /* ONE walk of the tag sequence; every predicate is copied verbatim
     * from the scan it replaces (event_animated / event_epoch /
     * ev_visual_state) -- including their historical disagreements */
    const char *p = ev->text;
    while ((p = strchr(p, '\\')) != NULL) {
        char c1 = p[1], c2 = p[2];
        if (c1 == 't'
            && (c2 == '(' || c2 == ',' || c2 == '\\'
                || c2 == ' ' || c2 == '\t'
                || (c2 >= '0' && c2 <= '9'))) {
            /* ANY \t marks the event animated, not just
             * the paren form.  walk_block parses a PAREN-LESS \t as a
             * transform too (its plain-value path reads the leading
             * numbers, then the inner tags), but this scan required
             * '(' -- a bare "\t0,500,\fs80" event was classified
             * STATIC: its ink was ckey-shared across the whole event,
             * its entries survived seeks as timeless statics, and the
             * mid-\t state changes never re-keyed the bucket: stale
             * ink on malformed-but-playable files (the hostile-input
             * class; well-formed Aegisub output always parenthesizes,
             * which is why the field files never tripped it). */
            anim = 1;   /* event_animated's form, widened */
            /* ---- event_epoch's window fold (both spellings) ---- */
            {
                const char *q = p + (c2 == '(' ? 3 : 2);
                double nums[3]; int nn = 0;
                while (nn < 3) {
                    while (*q == ' ' || *q == '\t') q++;
                    char *end = NULL;
                    double dv = strtod(q, &end);
                    if (end == q) break;
                    if (!(dv > -1e30 && dv < 1e30)) break; 
                    /* NaN/Inf window bounds (see scan_doubles) */
                    if (!(dv > -1e30 && dv < 1e30)) break;
                    nums[nn++] = dv; q = end;
                    while (*q == ' ' || *q == '\t') q++;
                    if (*q != ',') break;
                    q++;
                }
                int t1 = 0, t2 = dur;
                if (nn == 2) { t1 = (int)nums[0]; t2 = (int)nums[1]; }
                else if (nn == 3) { t1 = (int)nums[0]; t2 = (int)nums[1]; }
                else if (nn == 1) { t1 = 0; t2 = dur; }
                /* the zero-t2 window rule, mirrored
 * from the \t parser (see walk_block's note):
                 * \t(t1,0,...) is the DEFAULT t2 = event end in the
                 * libass oracle, so the re-key boundary lands at
                 * ev_end, not at t1+1 (the old clamp folded the ED
                 * pop's return leg into a 1ms window -- the cache
                 * held the pre-pop state a tick, then re-keyed into
                 * a state the renderer no longer produced). */
                if (nn >= 2 && t2 == 0 && t1 != 0)
                    t2 = dur > 0 ? dur : t1 + 1;
                if (t2 <= t1) t2 = t1 + 1;
                if (n_win < 256) { win[n_win][0] = t1; win[n_win][1] = t2; n_win++; }
            }
            /* ---- ev_visual_state's \t clip-target scan
             * (paren form only: the bare form's clip target sits
             * inside the inner tags the same way, and the scan below
             * starts at the numbers' end either way).
 * MULTI-WINDOW + DEGENERATE. The
             * old scan kept only the FIRST valid window and rejected
             * collapsed targets (cv[2] > cv[0]) -- an open-then-close
             * pair keyed the state at the OPEN target forever (the
             * compose-side ev_visual_state then reported the open
             * corners at every t: the serial gate held, and even a
             * correctly-lerping raster rode a stale envelope).  Now
             * every window appends (up to 4) and degenerate targets
             * are accepted; the visual state chains them exactly as
             * parse_event_text does.  has_canim counts the windows. */
            {
                const char *q = p + (c2 == '(' ? 3 : 2);
                double nums[3]; int nn2 = 0;
                while (nn2 < 3) {
                    while (*q == ' ' || *q == '\t') q++;
                    char *end = NULL;
                    double dv = strtod(q, &end);
                    if (end == q) break;
                    if (!(dv > -1e30 && dv < 1e30)) break; 
                    nums[nn2++] = dv; q = end;
                    while (*q == ' ' || *q == '\t') q++;
                    if (*q != ',') break;
                    q++;
                }
                int w1 = 0, w2 = dur;
                double wacc = 1.0;
                if (nn2 == 2) { w1 = (int)nums[0]; w2 = (int)nums[1]; }
                else if (nn2 == 3) {
                    w1 = (int)nums[0]; w2 = (int)nums[1];
                    wacc = nums[2] > 0 ? nums[2] : 1.0;
                } else if (nn2 == 1) {
                    wacc = nums[0] > 0 ? nums[0] : 1.0;
                }
                if (w2 > w1) {
                    const char *cp = strstr(q, "\\clip");
                    if (cp && (size_t)(cp - q) < 2048) {
                        double cv[4];
                        if (sscanf(cp + 5, "%lf,%lf,%lf,%lf",
                                   &cv[0], &cv[1], &cv[2], &cv[3]) == 4
                            && cv[0] > -1e30 && cv[0] < 1e30
                            && cv[1] > -1e30 && cv[1] < 1e30
                            && cv[2] > -1e30 && cv[2] < 1e30
                            && cv[3] > -1e30 && cv[3] < 1e30
                            && mt->n_cwin < ASSR_MAX_CLIPWIN) {
                            int w = mt->n_cwin++;
                            mt->has_canim = 1;
                            mt->cwin_t1[w] = w1; mt->cwin_t2[w] = w2;
                            mt->cwin_acc[w] = wacc;
                            mt->cwin_x1[w] = cv[0]; mt->cwin_y1[w] = cv[1];
                            mt->cwin_x2[w] = cv[2]; mt->cwin_y2[w] = cv[3];
                        }
                    }
                }
            }
        } else if (c1 == 'm' && c2 == 'o' && p[3] == 'v'
                   && p[4] == 'e' && p[5] == '(') {
            anim = 1;
            double v[6]; int nv = 0;
            const char *q = p + 6;
            while (nv < 6 && *q) {
                while (*q == ' ' || *q == '\t') q++;
                char *end = NULL;
                double dv = strtod(q, &end);
                if (end == q) break;
                if (!(dv > -1e30 && dv < 1e30)) break; 
                v[nv++] = dv; q = end;
                while (*q == ' ' || *q == '\t') q++;
                if (*q != ',') break;
                q++;
            }
            /* event_epoch's move: NO \pos guard, LAST \move wins */
            if (nv >= 1) mt->ep_has_move = 1;
            if (nv >= 4) {
                mt->move_t1 = 0; mt->move_t2 = dur;
                if (nv >= 6) {
                    mt->move_t1 = (int)v[4]; mt->move_t2 = (int)v[5];
                }
                mt->ep_has_mw = 1;
            }
            /* ev_visual_state's move: first-geometry-wins */
            if (nv >= 4 && !mt->vs_has_pos && !mt->vs_has_move) {
                mt->vs_has_move = 1;
                mt->mx1 = v[0]; mt->my1 = v[1];
                mt->mx2 = v[2]; mt->my2 = v[3];
                mt->mt1 = 0; mt->mt2 = dur;
                if (nv >= 6) { mt->mt1 = (int)v[4]; mt->mt2 = (int)v[5]; }
            }
        } else if (c1 == 'f' && c2 == 'a' && p[3] == 'd'
                   && p[4] == '(') {
            anim = 1;
            mt->ep_has_fad = 1;   /* event_epoch's "\fad(" only */
            double a = 0, b = 0;
            if (sscanf(p + 5, "%lf,%lf", &a, &b) >= 1) {
                mt->fade_mode = 1; mt->f_in = a; mt->f_out = b;
            }
        } else if (c1 == 'f' && c2 == 'a' && p[3] == 'd'
                   && p[4] == 'e' && p[5] == '(') {
            anim = 1;
            double v[7]; int nv = 0;
            const char *q = p + 6;
            while (nv < 7 && *q) {
                while (*q == ' ' || *q == '\t') q++;
                char *end = NULL;
                double dv = strtod(q, &end);
                if (end == q) break;
                if (!(dv > -1e30 && dv < 1e30)) break; 
                v[nv++] = dv; q = end;
                while (*q == ' ' || *q == '\t') q++;
                if (*q != ',') break;
                q++;
            }
            if (nv >= 6) {
                mt->fade_mode = 2;
                mt->fa1 = v[0]; mt->fa2 = v[1]; mt->fa3 = v[2];
                mt->ft1 = (int)v[3]; mt->ft2 = (int)v[4];
                mt->ft3 = (int)v[5];
                mt->ft4 = nv >= 7 ? (int)v[6] : (int)v[5];
            }
        } else if (c1 == 'p' && c2 == 'o' && p[3] == 's'
                   && p[4] == '(') {
            double a = 0, b = 0;
            if (sscanf(p + 5, "%lf,%lf", &a, &b) == 2
                && !mt->vs_has_pos && !mt->vs_has_move) {
                mt->vs_has_pos = 1; mt->posx = a; mt->posy = b;
            }
        } else if (c1 == 'c' && c2 == 'l' && p[3] == 'i'
                   && p[4] == 'p' && p[5] == '(' && !mt->has_clip) {
            double cv[4];
            if (sscanf(p + 6, "%lf,%lf,%lf,%lf", &cv[0], &cv[1],
                       &cv[2], &cv[3]) == 4
                && cv[2] > cv[0] && cv[3] > cv[1]) {
                mt->has_clip = 1;
                mt->clx1 = cv[0]; mt->cly1 = cv[1];
                mt->clx2 = cv[2]; mt->cly2 = cv[3];
            }
        } else if (c1 == 'k' || c1 == 'K') {
            anim = 1;   /* event_animated's loose form */
            if (c1 == 'K' && c2 >= '0' && c2 <= '9') {
                /* \K = the SSA \kf form */
                mt->has_k = 1;
            } else if (c2 == 'f' || c2 == 'o' || c2 == '('
                || (c2 >= '0' && c2 <= '9'))
                mt->has_k = 1;    /* event_epoch's karaoke class */
        }
        p++;
    }
    /* ---- event_epoch's post-processing, verbatim ---- */
    if (mt->ep_has_mw) {
        if (n_win < 256) {
            int w0 = mt->move_t1, w1 = mt->move_t2;
            /* guard the INVERTED \move window exactly as
             * the \t fold does (the 5:10-class signs author their end
             * effect as \move(...,2687,0) -- t2 < t1).  The unguarded
             * [2687,0] entry is never "inside" for any t, which alone
             * is survivable; combined with the sort below it also
             * collides epochs across genuinely different states. */
            if (w1 <= w0) w1 = w0 + 1;
            win[n_win][0] = w0;
            win[n_win][1] = w1;
            n_win++;
        }
    }
    /* SORT THE WINDOW TABLE. event_epoch's walk breaks
     * at the first window whose start is beyond t -- it assumes the
     * table is in ascending order -- but the fold above appends in
     * PARSE order.  The 5:10 sign cluster (310.001s, YAIAPO) authors
     * its end effect as an INVERTED \t(2687,0,...) AFTER the last
     * color window \t(2878,2878,...): the table held
     * [41,42]..[2836,2837],[2878,2879],[2687,2688] and the walk broke
     * at [2878] for every t in [2688,2878), never reaching the
     * [2687,2688] window that CONTAINS that range -- those times keyed
     * to the SAME frozen gap epoch as the real gap after window 66,
     * while their snapped states differ (the 2687 window's
     * \blur/\alpha target is applied at t>=2688).  cache_get then
     * served the wrong-state raster as a LEGITIMATE (event,bucket)
 * HIT -- no defer path involved, so the stale_ok gate
     * never saw it -- and the serial, keyed on the same wrong bucket,
     * that aren't supposed to appear on that line appear behind the
     * text that is supposed to appear, only while subtitles are being
     * rendered."  Sorting the table at build time makes the walk
     * correct by construction (an insertion sort: n_win <= 256, once
     * per event). */
    for (int a = 1; a < n_win; a++) {
        int s0 = win[a][0], s1 = win[a][1];
        int b = a - 1;
        while (b >= 0 && (win[b][0] > s0
                          || (win[b][0] == s0 && win[b][1] > s1))) {
            win[b + 1][0] = win[b][0];
            win[b + 1][1] = win[b][1];
            b--;
        }
        win[b + 1][0] = s0;
        win[b + 1][1] = s1;
    }
    mt->n_win = (uint16_t)n_win;
    mt->win_cap = 256;
    mt->win = win;
    mt->animated = (uint8_t)(anim ? 1 : 0);
    mt->skey_memo = -1;   /* F51: computed on first use */
    return mt;
}

/* F51: the state key with the state-const memo. An event
 * with no \t window and no karaoke has a time-invariant visual state
 * -- every term event_state_key hashes (fscx/fscy/frz/bord/shad/blur/
 * fs/colors/clip) is constant across the whole life, so the parse+
 * alloc+anim_eval+hash loop ran ~1000x/tick at storm density for a
 * value that NEVER CHANGES (measured: 0.002-0.004ms per call x the
 * live set = 2-4ms of every dense tick).  The memo computes it once.
 * Events WITH windows or \k fall through to the full computation --
 * their state legitimately advances. */
static int event_state_key(assr_script_t *sc, int evi, int t_ms);   /* raw, below */
static int event_state_key_memo(assr_script_t *sc, int evi, int t_ms)
{
    const assr_evmeta_t *mt = ev_meta(sc, evi);
    if (!mt) return event_state_key(sc, evi, t_ms);
    if (mt->n_win != 0 || mt->has_k)
        return event_state_key(sc, evi, t_ms);
    /* state-const class: the key does not depend on t_ms */
    if (mt->skey_memo == -1) {
        assr_evmeta_t *wmt = sc->ev_meta[evi];
        wmt->skey_memo = event_state_key(sc, evi, 1);
        if (wmt->skey_memo <= 0) wmt->skey_memo = 0;
    }
    return mt->skey_memo;   /* 0 = failed: caller's (sk > 0) test
                             * falls back to the anim key, exactly
                             * as a -1 from the raw path did */
}

static int ev_visual_state(assr_script_t *sc, int evi, int now_ms,
                           int vid_w, int vid_h,
                           int *env_out, double *ox, double *oy,
                           double *cx1_o, double *cy1_o,
                           double *cx2_o, double *cy2_o)
{
    *env_out = 255; *ox = 0; *oy = 0;
    *cx1_o = 0; *cy1_o = 0; *cx2_o = 0; *cy2_o = 0;
    if (!sc || evi < 0 || evi >= sc->n_ev) return 0;
    const assr_event_t *ev = &sc->ev[evi];
    if (!ev->text) return 0;
    int t = now_ms - ev->start_ms;
    int dur = ev->end_ms - ev->start_ms;
    /* F45: the scan below is now the per-event MEMO (built
     * once by ev_meta; verbatim predicates).  A NULL memo (comment,
     * empty text, alloc failure) degrades to the all-static defaults
     * -- correct for the empty case, conservative otherwise. */
    const assr_evmeta_t *mt = ev_meta(sc, evi);
    int fade_mode = mt ? mt->fade_mode : 0;
    double f_in = mt ? mt->f_in : 0, f_out = mt ? mt->f_out : 0;
    double fa1 = mt ? mt->fa1 : 0, fa2 = mt ? mt->fa2 : 0,
           fa3 = mt ? mt->fa3 : 0;
    int ft1 = mt ? mt->ft1 : 0, ft2 = mt ? mt->ft2 : 0,
        ft3 = mt ? mt->ft3 : 0, ft4 = mt ? mt->ft4 : 0;
    int has_move = mt ? mt->vs_has_move : 0;
    int has_pos = mt ? mt->vs_has_pos : 0;
    double posx = mt ? mt->posx : 0, posy = mt ? mt->posy : 0;
    double mx1 = mt ? mt->mx1 : 0, my1 = mt ? mt->my1 : 0,
           mx2 = mt ? mt->mx2 : 0, my2 = mt ? mt->my2 : 0;
    int mt1 = mt ? mt->mt1 : 0, mt2 = mt ? mt->mt2 : 0;
    int has_clip = mt ? mt->has_clip : 0;
    int has_canim = mt ? mt->has_canim : 0;
    double clx1 = mt ? mt->clx1 : 0, cly1 = mt ? mt->cly1 : 0,
           clx2 = mt ? mt->clx2 : 0, cly2 = mt ? mt->cly2 : 0;
    /* the clip-window chain rides mt directly
     * (cwin_* arrays); the old single-slot locals are gone. */
    double sx = sc->play_res_x > 0
        ? (double)vid_w / (double)sc->play_res_x : 1.0;
    double sy = sc->play_res_y > 0
        ? (double)vid_h / (double)sc->play_res_y : 1.0;
    int env = 255;
    if (fade_mode == 1) {
        double k = 1.0;
        if (f_in > 0 && t < f_in) k = (double)t / f_in;
        if (f_out > 0 && t > dur - f_out) k = (double)(dur - t) / f_out;
        env = (int)(a_clamp(k, 0, 1) * 255);
    } else if (fade_mode == 2) {
        double a;
        if (t <= ft1) a = fa1;
        else if (t < ft2)
            a = a_lerp(fa1, fa2, (double)(t - ft1) / (ft2 - ft1));
        else if (t <= ft3) a = fa2;
        else if (t < ft4)
            a = a_lerp(fa2, fa3, (double)(t - ft3) / (ft4 - ft3));
        else a = fa3;
        env = (int)(a_clamp(1.0 - a / 255.0, 0, 1) * 255);
    }
    *env_out = env;
    if (has_move) {
        double f = mt2 > mt1
            ? a_clamp((double)(t - mt1) / (double)(mt2 - mt1), 0, 1)
            : 1.0;
        if (t < mt1) f = 0;
        /* the anchor the frame wants, as an ABSOLUTE frame-space
         * position (the compose computes delta vs the entry's stored
         * raster anchor fr_ax/fr_ay; non-move events return 0 and
         * the caller's has_move==0 branch keeps delta 0). */
        *ox = (a_lerp(mx1, mx2, f) * sx);
        *oy = (a_lerp(my1, my2, f) * sy);
        return 2;   /* 2 = ox/oy carry an absolute anchor */
    }
    if (has_pos) {
        /* a pos-only event also carries an absolute anchor
         * (constant) -- the compose delta then stays 0 against a
         * raster built at the same \pos anchor, which is what the
         * first-geometry-wins rule requires when a later \move was
         * ignored. */
        *ox = posx * sx;
        *oy = posy * sy;
    }
    /* F15: the interpolated clip rect (frame space). The
     * serial gate hashes these at 1/4px: a wipe moving faster than
     * one phase step still re-composes every tick it visibly moves.
     * A static clip emits its constant corners (harmless: constant
     * hash).  Only the FIRST rect clip lerps -- matching the render
     * path's F14/F15 first-clip rule. */
    if (has_clip || has_canim) {
        /* THE CHAIN (the ev_visual_state twin of
         * parse_event_text's chained lerp).  The old single-window
         * form lerped the static clip to the FIRST      target only;
         * with several windows the state (and the serial gate that
         * hashes these corners) froze at that first target while the
         * render advanced -- the compose/gate disagreement class.
         * Every window lerps from where the previous one left. */
        double kx1 = clx1, ky1 = cly1, kx2 = clx2, ky2 = cly2;
        if (has_canim) {
            for (int w = 0; w < mt->n_cwin; w++) {
                double cf = mt->cwin_t2[w] > mt->cwin_t1[w]
                    ? a_clamp((double)(t - mt->cwin_t1[w])
                              / (double)(mt->cwin_t2[w]
                                         - mt->cwin_t1[w]), 0.0, 1.0)
                    : (t >= mt->cwin_t2[w] ? 1.0 : 0.0);
                if (cf > 0.0 && mt->cwin_acc[w] > 0.0
                    && mt->cwin_acc[w] != 1.0)
                    cf = pow(cf, mt->cwin_acc[w]);
                kx1 = a_lerp(kx1, mt->cwin_x1[w], cf);
                ky1 = a_lerp(ky1, mt->cwin_y1[w], cf);
                kx2 = a_lerp(kx2, mt->cwin_x2[w], cf);
                ky2 = a_lerp(ky2, mt->cwin_y2[w], cf);
            }
        }
        *cx1_o = kx1 * sx; *cy1_o = ky1 * sy;
        *cx2_o = kx2 * sx; *cy2_o = ky2 * sy;
    }
    if (has_move) return 2;
    if (has_pos) return 2;
    return 1;
}

/* RELEASE THE DEAD BUCKETS. An animated event allocates a
 * fresh cache entry per 20ms bucket; the entries behind the current
 * bucket are dead ink (that time has passed) and the entries of
 * events past their end are dead too.  Until now NOTHING freed them
 * while the script lived: a 4.2s \fad pair costs 2 x 210 = 420
 * entries against the slot cap, and the LRU then evicted the LIVE
 * statics (the 73.4s slice cluster re-rasterized ~100 events in one
 * 35-40ms stall every ~420ms -- the "subtitles fall behind" beat).
 * Called once per rewrite (cheap: one pass over the table, frees the
 * px of dead entries and compacts).  A dead entry is:
 *   - an animated event whose entry bucket < the event's CURRENT
 *     bucket at now_ms, or
 *   - any event whose end_ms + 50 grace has passed.
 * Static entries of live events are never touched (they are the
 * expensive ones -- the whole point of the content cache). */
static int event_epoch(assr_script_t *sc, int evi, int t_ms);

static void cache_release_dead(assr_script_t *sc, int now_ms,
                               int bucket_ms)
{
    if (!sc || !sc->img_cache || sc->img_cache_n <= 0) return;
    if (bucket_ms < 1) bucket_ms = 1;
    int w = 0;
    for (int i = 0; i < sc->img_cache_n; i++) {
        struct assr_evimg *e = &sc->img_cache[i];
        int dead = 0;
        if (e->ev_idx < 0 || e->ev_idx >= sc->n_ev) {
            dead = 1;   /* stale index (script changed): drop */
        } else {
            const assr_event_t *ev = &sc->ev[e->ev_idx];
            if (now_ms > ev->end_ms + 50) {
                dead = 1;   /* the event is over */
            } else if (event_animated(sc, e->ev_idx)) {
                /* EPOCH-keyed liveness. The 
                 * derivation (cur_b = (now-start)/bucket_ms, drop
                 * entries with bucket < cur_b) assumed the entry
 * key was the raw time bucket -- under the 
                 * EPOCH keying the entry stores the EPOCH index,
                 * and (now-start)/bucket_ms is not comparable with
                 * it: after a SEEK BACK the division reads smaller
                 * than the stored epoch and stale entries survive,
                 * after a seek FORWARD it reads huge and frees LIVE
                 * entries every pass (the full re-render churn that
                 * report, made the cache itself "another source of
                 * the lag" when seeking to the end and back -- every
                 * re-visit re-rendered and re-churned the whole
                 * visible set).  Rule now: an epoch-keyed entry is
                 * dead only when the event's CURRENT epoch moved
                 * PAST the stored one (epochs advance with time
                 * within one live event and never come back while
                 * it stays live); a raw-bucket entry (epoch -2:
                 * \fad/karaoke) keeps the numeric rule. */
                int t = now_ms - ev->start_ms;
                if (e->bucket >= 0x40000000) {
                    /* window-grained anim key. Extract the
                     * WINDOW index portion (bits 12..27 + live flag
                     * bits) and compare against the event's current
                     * window state: an entry of a PAST window/gap is
                     * dead (that ink time has passed), the current
                     * window's phase entries older than the current
                     * phase are dead too, and FUTURE windows' frozen
                     * pre-keys (0x40000000 plain) stay live (the
                     * pre-roll renders them).
                     * NOTE: event_anim_key returns -2 for BOTH
                     * karaoke and pure-\fad events (event_epoch's
                     * has_fad short-circuit); a karaoke event never
                     * stores anim-key entries (its keys are raw
                     * buckets), so a -2 here means the event BECAME
                     * classifiable as static-ink or karaoke -- match
                     * by event_flags, not by the -2 alone (the first
                     * draft dropped every static-ink \fad entry every
                     * pass: the 473-hit cache that still re-rendered
                     * ~1600 events per moment). */
                    int cur = event_anim_key(sc, e->ev_idx, t);
                    if (e->bucket & 0x10000000) {
                        /* F8 state-key entry: live while the
                         * event lives (a newer state entry serves the
                         * current ink; LRU governs reclaim). */
                    } else if (event_flags(sc, e->ev_idx)
                               == ASSR_EVF_KARAOKE) {
                        /* karaoke consumer: any anim-key entry under
                         * it is stale-class (its keys are raw) */
                        dead = 1;
                    } else if (cur == -2) {
                        /* pure \fad (static-ink key 0x4800_0000):
                         * one raster, live while the event lives */
                    } else {
                        /* window index bits: live windows carry
                         * 0x2000_0000 + (k<<12)+phase; frozen gaps
                         * carry plain (k<<12).  Normalize: strip the
                         * phase for live ones and compare window
                         * rank, then phase. */
                        int e_live = (e->bucket & 0x20000000) != 0;
                        int e_stat = (e->bucket & 0x08000000) != 0;
                        int e_k = (e->bucket >> 12) & 0xFFFF;
                        int c_live = (cur & 0x20000000) != 0;
                        int c_stat = (cur & 0x08000000) != 0;
                        int c_k = (cur >> 12) & 0xFFFF;
                        if (e_stat) {
                            /* static-ink fad: one raster, live while
                             * the event lives (handled above) */
                        } else if (e_live && !c_live && !c_stat) {
                            /* we moved past the window into a gap or
                             * a later window: phase entries die */
                            if (c_k >= e_k) dead = 1;
                        } else if (!e_live && !c_live && !c_stat) {
                            /* frozen gap entry: dead when the current
                             * window rank moved past it */
                            if (c_k > e_k) dead = 1;
                        } else if (e_live && (c_live || c_stat)) {
                            /* phase entries inside the current window:
                             * dead when the current phase passed */
                            if (c_live && c_k == e_k) {
                                int e_ph = e->bucket & 0xFFF;
                                int c_ph = cur & 0xFFF;
                                if (e_ph < c_ph) dead = 1;
                            } else if (c_stat) {
                                /* became static-ink: old phases die */
                                dead = 1;
                            } else {
                                dead = 1;
                            }
                        }
                    }
                } else if (e->bucket >= 0) {
                    int cur_e = event_epoch(sc, e->ev_idx, t);
                    if (cur_e >= 0 && e->bucket < cur_e) dead = 1;
                } else {
                    int cur_b = t / bucket_ms;
                    if (now_ms < ev->start_ms) cur_b = 0;
                    if (e->bucket < cur_b) dead = 1;
                }
            }
        }
        if (dead) {
            /* TOMBSTONE, not free. The 
             * release freed the raster the moment its bucket passed;
             * the paint-through scan (which runs AFTER release, later
             * in the same pass) then found nothing for a deferred
             * live event and it went ABSENT (no ink) for ticks --
             * field log: absent=20167 stale=0, every candidate was
             * already freed.  A dead entry of a STILL-LIVE event
             * keeps its px, re-keyed to -3 (matched by nothing, found
             * only by the same-event scan); ended events still free.
             * Bounded: one latest entry per live animated event; the
             * LRU reaper and the 64MB byte cap still govern. */
            const assr_event_t *dev = (e->ev_idx >= 0
                                       && e->ev_idx < sc->n_ev)
                ? &sc->ev[e->ev_idx] : NULL;
            if (dev && now_ms <= dev->end_ms + 50 && e->px) {
                e->bucket = -3;
                if (w != i) sc->img_cache[w] = sc->img_cache[i];
                w++;
                continue;
            }
            /* F28: the owning event is over, but the CONTENT
             * may still be demanded (the flipbook share: later
             * events with the same pos-stripped ckey).  Keep the
             * raster; the ckey scan finds it for the next flip, and
             * the map's own last_end (+50) eventually releases it.
             * bucket -> -3 tombstone so the (evi,bucket) probe never
             * matches it (the owner is dead); the ckey scan does not
             * look at bucket. */
            if (e->px && ckey_live(sc, e->ev_idx, now_ms)) {
                e->bucket = -3;
                if (w != i) sc->img_cache[w] = sc->img_cache[i];
                w++;
                continue;
            }
            free(e->px);
            e->px = NULL;
            continue;
        }
        if (w != i) sc->img_cache[w] = sc->img_cache[i];
        w++;
    }
    if (w != sc->img_cache_n) {
        sc_hidx_reset(sc);
        /* compaction moved entries: every stored index is
         * stale.  Drop the ck index wholesale (rare event; the next
         * inserts repopulate it, lookups fall back to the scan). */
        if (sc->ck_keys) {
            memset(sc->ck_keys, 0,
                   sizeof(uint64_t) * (size_t)ASSR_CK_CAP);
            sc->ck_n = 0;
        }
    }
    sc->img_cache_n = w;
}

/* is this event animated at all (needs per-bucket renders)?
 * F45: the text scan is now the per-event memo's `animated`
 * flag (same loose predicates: \t(, \mo (\move), \fa (\fad/\fade),
 * \k*).  A NULL memo behaves as not-animated -- for comment/empty
 * text that matches the old scan exactly; an allocation failure is
 * merely slower-side (no raw-bucket churn). */
static int event_animated(assr_script_t *sc, int evi)
{
    if (!sc || evi < 0 || evi >= sc->n_ev) return 0;
    const assr_event_t *ev = &sc->ev[evi];
    if (ev->is_comment || !ev->text) return 0;
    const assr_evmeta_t *mt = ev_meta(sc, evi);
    return mt ? (int)mt->animated : 0;
}
/* ANIM-WINDOW EPOCH KEYING (the outro's structural fix,
 * designed in the changelog and implemented here).
 *
 * An animated event's serial/cache key was the RAW time bucket
 * (t / bucket_ms), so at the outro's ~1600-event storm every event
 * bumped the content serial on nearly every 10ms worker tick and
 * the worker ran full 60-80ms+ compose passes back-to-back -- on a
 * lag).
 *
 * The fix keys an event's raster+serial on its ANIMATION EPOCH:
 * the index of the animation window the event is currently in.  An
 * event whose every \t window (and \move window) lies in the past
 * or the future -- a SETTLED event -- sits in a constant epoch and
 * contributes a CONSTANT serial term: it never re-renders, never
 * bumps the serial, and its cache entry is not "dead" until the
 * event ends.  At the outro ~60-75% of the storm is settled at any
 * moment (the confetti's staggered \t windows are 100-300ms wide
 * against 40-150ms cadences), so both the raster rate and the
 * serial-bump frequency drop 3-5x.
 *
 * \fad/\fade events keep the RAW bucket (their envelope is painted
 * per-pass -- the alpha multiplies at compose time, so the raster
 * itself is constant but the envelope term must still vary; the
 * raw bucket keeps that behavior exactly).
 *
 * Epochs (per event, t = event-relative ms):
 *   -1 : before the first window (all windows in the future)
 *   0..2k-1 : inside window k (index 2k), or in the gap after it
 *             (index 2k+1; gap after the LAST window is 2k+1 too --
 *             settled-post)
 *   karaoke (\k) events: every karaoke switch changes ink, so a \k
 *   event is NEVER settled: keep the raw bucket.
 * Returns the epoch, or -2 to mean "raw bucket" (fad/karaoke). */
/* scratch for event_epoch (single-threaded: render worker only).
 * F39: 64 -> 256. The 64-cap truncated the epoch list of
 * the ED heart events (40-133 \t windows) at window 64: the epoch
 * computation then saw a "settled" gap where more windows existed,
 * and the anim key froze mid-flight for the last ~70 windows (the
 * same class of "hearts glitch out" as F38, cache-side).  File max
 * measured: 133; 256 leaves headroom. */
static int g_epoch_win[256][2];

/* F2: the raster cadence INSIDE a \t/\move window (ms per
 * re-raster). 40ms = 25fps: the measured storm dot motion is smooth
 * at this grain (sub-2px moves), and the raster load at the 1600-
 * event peak stays <= 1600 x (1/40ms) = 40k rasters/s budget region
 * the worker can actually pay (each dot raster is ~0.02ms). */
/* F15: 40 -> 16. The in-window phase sub-bucket is the
 * RASTER cadence ceiling for every \t animation: at 40ms the serial
 * gate declared pixels "still valid" between phase boundaries, so
 * mid-window state (a wipe's clip edge, a slow rotation) stepped at
 * 25fps even when the player clock ticked at 10ms and the video ran
 * faster (the measured wiperig: ink changed exactly every 40ms).
 * 16ms puts the ceiling at 62.5fps -- 60fps-class.  The raster
 * cache still dedupes equal SNAP-QUANTIZED state (the F8 key), so
 * only genuinely-moving ink re-renders; the onset budget and the
 * paint-through deferral keep the dense-window cost bounded. */
#define ASSR_ANIM_STEP_MS 16

static int event_epoch(assr_script_t *sc, int evi, int t_ms)
{
    /* F45: the full-text scan below is now the per-event MEMO
     * (built once by ev_meta; every predicate is the verbatim port of
     * the scan it replaces -- has_fad is the "\fad(" ONLY form,
     * has_move has NO \pos guard, the window table folds the explicit
     * \move window at the tail).  The epoch WALK itself is unchanged.
     * A NULL memo (comment/empty/alloc-fail) returns -2 exactly as the
     * old scan did for those inputs. */
    if (!sc || evi < 0 || evi >= sc->n_ev) return -2;
    const assr_event_t *ev = &sc->ev[evi];
    if (ev->is_comment || !ev->text) return -2;
    const assr_evmeta_t *mt = ev_meta(sc, evi);
    if (!mt) return -2;
    int n_win = mt->n_win;
    int has_fad = mt->ep_has_fad, has_k = mt->has_k;
    int has_move = mt->ep_has_move, has_mw = mt->ep_has_mw;
    /* \\fad/\\fade and karaoke: the envelope/ink itself varies with
     * time outside any \\t window -- raw bucket. */
    /* KARAOKE keeps the raw bucket (slot ink switches with
     * time).  \\fad NO LONGER forces raw: the envelope is compose-side
     * (F3), so a \\fad event's \\t/\\move windows still key the raster
     * normally.  has_fad only forces \\fad-only events (no windows
     * at all) onto the static-ink key. */
    if (has_k) return -2;
    if (has_fad && n_win == 0 && !has_mw && !has_move) return -2;
    /* \\move without an explicit window runs the whole event: raw
     * bucket while mid-flight would re-render every tick anyway;
     * WITH a window it is just another window to key on. */
    if (!has_mw && has_move) {
        return -2;   /* windowless \\move: perpetually moving */
    }
    if (n_win == 0) return -2;   /* not animated: caller handles */
    /* walk the ordered windows: epoch 0 = before the first window;
     * inside window k -> epoch 2k+1; in the gap after window k
     * (and before k+1) -> epoch 2k+2; after the last window ->
     * the final gap epoch. */
    int cur = 0;              /* windows passed */
    int epoch = 0;            /* -1 = pre-first-window */
    if (t_ms < mt->win[0][0]) return -1;
    for (int k = 0; k < n_win; k++) {
        if (t_ms < mt->win[k][0]) break;      /* gap before k */
        if (t_ms >= mt->win[k][0]
            && t_ms < mt->win[k][1]) {
            epoch = 2 * k + 1;
            cur = k + 1;
            break;
        }
        cur = k + 1;
    }
    if (epoch == 0) {
        /* settled in the gap after the last passed window */
        epoch = 2 * (cur - 1) + 2;
    }
    return epoch;
}
/* F2: the CACHE/serial key derived from the epoch. Frozen
 * states (before a window, gaps after windows) return the constant
 * epoch key; a state INSIDE window k returns the window index plus
 * the phase sub-bucket -- the raster re-renders at 25fps inside the
 * window and freezes the moment the window closes (settled ink never
 * churns). This closes the freeze (constant in-window key
 * held the pre-\t raster while the gate suppressed rewrites: the
 * the t=420 pre-\t fscy125 state byte-identically) while keeping
 * every settled state a permanent cache hit. */
/* F8: STATE-KEYED BUCKETS (the ED/OP twitch churn -- see
 * the block comment in fix_v14221_f8.py / the changelog).  Fold
 * every unit's snap-quantized animated state into one 31-bit key.
 * The snaps match the renderer's own cache granularity: 1/32 on
 * scale (the wp matrix snap), 0.25deg on rotation, 0.125px on
 * bord/shad, 0.25px on blur/fs, exact bytes on colors.  Equal
 * snapped states across window boundaries or phase ticks share
 * one bucket -- the render is byte-identical by construction
 * (those are exactly the inputs the raster consumes), so serving
 * the cached raster is not an approximation.  Karaoke (\k) keeps
 * the raw bucket (slot ink switches on cumulative clocks, not on
 * state); windowless \move stays static-ink (anchor is
 * compose-side).  Fallback: if the parse yields nothing, return
 * the caller's epoch key so the behavior is the old one. */
static uint32_t g_esk_scratch_used;

static int event_state_key(assr_script_t *sc, int evi, int t_ms)
{
    const assr_event_t *ev = &sc->ev[evi];
    assr_evgeo_t geo;
    assr_unit_t *u = NULL;
    if (g_colorq_off < 0)     /* lazy env probe (worker thread) */
        g_colorq_off = (getenv("BRAN_ASS_COLORQ")
                        && !strcmp(getenv("BRAN_ASS_COLORQ"), "0")) ? 1 : 0;
    int n = 0;
    /* NOTE: parse_event_text allocates; a failure falls back. */
    parse_event_text(sc, ev, t_ms, &u, &n, &geo);
    if (!u || n <= 0) {
        assr_free_units(u, n);
        return -1;
    }
    for (int i = 0; i < n; i++)
        anim_eval(&u[i], t_ms);
    uint32_t h = 2166136261u;
    for (int i = 0; i < n; i++) {
        if (u[i].kind == UK_BREAK || u[i].kind == UK_SOFT) continue;
        const assr_gstate_t *g = &u[i].st;
        /* THE KARAOKE PHASE IS VISUAL STATE.
         * The paint path switches a \k/\ko unit's fill (and \ko's
         * outline) between c2 and c1 at kar_ms, and sweeps a \kf
         * unit's fill boundary across [kar_ms, kar_ms+kar_dur] --
         * but the key hashed only the animatable terms, so karaoke
         * events could never live in the state namespace at all
 * (they were raw-bucket consumers; see the note in
         * assr_render's walk).  The phase now hashes per unit like
         * any other state term: mode 1/2 = the binary pre/post-flip
         * bit (exact -- the ink switches once, the key with it);
         * mode 3 = the sweep fraction quantized to 1/64 of the
         * slot (finer than a 20ms tick moves a 1.28s+ sweep,
         * coarse enough to share keys across sub-visual drift). */
        if (u[i].kar_mode) {
            int64_t kp;
            if (u[i].kar_mode == 3 && u[i].kar_dur > 0) {
                double kf = t_ms > u[i].kar_ms
                    ? (double)(t_ms - u[i].kar_ms)
                      / (double)u[i].kar_dur
                    : 0.0;
                if (kf > 1.0) kf = 1.0;
                if (kf < 0.0) kf = 0.0;
                kp = (int64_t)(kf * 64.0 + 0.5);
            } else {
                kp = (t_ms < u[i].kar_ms) ? 1 : 0;
            }
            h ^= (uint32_t)kp * 16777619u;
            h *= 2246822519u;
        }
        /* quantize: 1/32 on percent-scale terms */
        int64_t q;
        q = (int64_t)(g->fscx * 32.0 + (g->fscx < 0 ? -0.5 : 0.5));
        h ^= (uint32_t)q * 16777619u; h *= 2246822519u;
        q = (int64_t)(g->fscy * 32.0 + (g->fscy < 0 ? -0.5 : 0.5));
        h ^= (uint32_t)q * 16777619u; h *= 2246822519u;
        /* 0.25deg on the three rotations */
        q = (int64_t)(g->frz * 4.0 + (g->frz < 0 ? -0.5 : 0.5));
        h ^= (uint32_t)q * 16777619u; h *= 2246822519u;
        q = (int64_t)(g->frx * 4.0 + (g->frx < 0 ? -0.5 : 0.5));
        h ^= (uint32_t)q * 16777619u; h *= 2246822519u;
        q = (int64_t)(g->fry * 4.0 + (g->fry < 0 ? -0.5 : 0.5));
        h ^= (uint32_t)q * 16777619u; h *= 2246822519u;
        /* the shear -- 1/64 snap (a 0.0156 fax step moves
         * a 44px glyph's top ~0.7px, the same visual grain as the
         * 0.25deg rotation snap). */
        q = (int64_t)(g->fax * 64.0 + (g->fax < 0 ? -0.5 : 0.5));
        h ^= (uint32_t)q * 16777619u; h *= 2246822519u;
        q = (int64_t)(g->fay * 64.0 + (g->fay < 0 ? -0.5 : 0.5));
        h ^= (uint32_t)q * 16777619u; h *= 2246822519u;
        /* 0.125px on the bord/shad family */
        q = (int64_t)(g->bord * 8.0 + (g->bord < 0 ? -0.5 : 0.5));
        h ^= (uint32_t)q * 16777619u; h *= 2246822519u;
        q = (int64_t)(g->xbord * 8.0 + (g->xbord < 0 ? -0.5 : 0.5));
        h ^= (uint32_t)q * 16777619u; h *= 2246822519u;
        q = (int64_t)(g->ybord * 8.0 + (g->ybord < 0 ? -0.5 : 0.5));
        h ^= (uint32_t)q * 16777619u; h *= 2246822519u;
        q = (int64_t)(g->shad * 8.0 + (g->shad < 0 ? -0.5 : 0.5));
        h ^= (uint32_t)q * 16777619u; h *= 2246822519u;
        /* F39: \xshad/\yshad ARE visual state. The F8 key
         * hashed the shared \shad but not the two split terms -- an
         * event whose ONLY animation was \t(\xshad/\yshad) (the ED
         * heart particles: shadow-ink at an animated offset) hashed
         * to a CONSTANT for the whole event, so the raster rendered
         * once and froze while the offset kept moving (the measured
         * "hearts glitch out": stale raster served at fresh anchors).
         * Same 0.125px snap as the rest of the bord/shad family. */
        q = (int64_t)(g->xshad * 8.0 + (g->xshad < 0 ? -0.5 : 0.5));
        h ^= (uint32_t)q * 16777619u; h *= 2246822519u;
        q = (int64_t)(g->yshad * 8.0 + (g->yshad < 0 ? -0.5 : 0.5));
        h ^= (uint32_t)q * 16777619u; h *= 2246822519u;
        /* 0.25px on blur / fs / fsp */
        q = (int64_t)(g->blur * 4.0 + (g->blur < 0 ? -0.5 : 0.5));
        h ^= (uint32_t)q * 16777619u; h *= 2246822519u;
        q = (int64_t)(g->fs * 4.0 + (g->fs < 0 ? -0.5 : 0.5));
        h ^= (uint32_t)q * 16777619u; h *= 2246822519u;
        /* COLORS QUANTIZED to 8-unit channel
         * steps in the KEY (the render itself still paints the exact
         * color; only the bucket the raster is keyed by coarsens).
         * The YAIAPO class: 228 authored \t color windows longer
         * than 400ms (351s of cumulative sweep on an 83s file --
         * ~4 events sweeping at any moment), each re-keying the
         * exact hash EVERY tick for a 1-3-unit drift = 0.5-3ms of
         * raster per event per tick with sub-visual change.  The
         * 8-unit step bounds the served color error to 3.1% -- under
         * the blur+bord glow's own AA ramp, and any AUTHORED palette
         * step (a hard \t color flip, a karaoke c1/c2 pair) is an
         * order of magnitude wider and still re-keys.  Alpha rides
         * the same 8-unit grid: an \alpha fade's ~13 units/tick
         * still re-renders every tick (visually strong), the
         * pop-in's terminal flat state holds.  BRAN_ASS_COLORQ=0
         * restores the exact-key A/B. */
        uint32_t cols[4] = {
            ((uint32_t)(g->c1.a >> 3) << 24) | ((uint32_t)(g->c1.r >> 3) << 16)
              | ((uint32_t)(g->c1.g >> 3) << 8) | (uint32_t)(g->c1.b >> 3),
            ((uint32_t)(g->c2.a >> 3) << 24) | ((uint32_t)(g->c2.r >> 3) << 16)
              | ((uint32_t)(g->c2.g >> 3) << 8) | (uint32_t)(g->c2.b >> 3),
            ((uint32_t)(g->c3.a >> 3) << 24) | ((uint32_t)(g->c3.r >> 3) << 16)
              | ((uint32_t)(g->c3.g >> 3) << 8) | (uint32_t)(g->c3.b >> 3),
            ((uint32_t)(g->c4.a >> 3) << 24) | ((uint32_t)(g->c4.r >> 3) << 16)
              | ((uint32_t)(g->c4.g >> 3) << 8) | (uint32_t)(g->c4.b >> 3),
        };
        if (g_colorq_off) {   /* A/B gate: the exact form */
            cols[0] = ((uint32_t)g->c1.a << 24) | ((uint32_t)g->c1.r << 16)
                    | ((uint32_t)g->c1.g << 8) | (uint32_t)g->c1.b;
            cols[1] = ((uint32_t)g->c2.a << 24) | ((uint32_t)g->c2.r << 16)
                    | ((uint32_t)g->c2.g << 8) | (uint32_t)g->c2.b;
            cols[2] = ((uint32_t)g->c3.a << 24) | ((uint32_t)g->c3.r << 16)
                    | ((uint32_t)g->c3.g << 8) | (uint32_t)g->c3.b;
            cols[3] = ((uint32_t)g->c4.a << 24) | ((uint32_t)g->c4.r << 16)
                    | ((uint32_t)g->c4.g << 8) | (uint32_t)g->c4.b;
        }
        for (int k = 0; k < 4; k++) {
            h ^= cols[k] * 16777619u; h *= 2246822519u;
        }
        /* discrete style flags */
        /* THE FONT FACE AND u/s ARE STATE TOO. The F8
         * key hashed bold/italic but not \fn/\u/\s -- an event whose
         * \t animates \fn, or whose animated blocks carry per-unit
         * \u/\s overrides, changed its ink without changing the key:
 * the stale_ok paint-through validation then
         * blessed the WRONG-FONT / wrong-decoration raster as
         * "same state".  Hash the face bytes (with a separator so
         * prefix-faces cannot collide) and the full flag set. */
        for (const char *fp = g->fn; *fp; fp++) {
            h ^= (uint32_t)(uint8_t)*fp * 16777619u;
            h *= 2246822519u;
        }
        h ^= 16777619u * 31u;      /* face terminator */
        h *= 2246822519u;
        h ^= (uint32_t)((g->bold ? 1u : 0u) | (g->italic ? 2u : 0u)
                        | (g->underline ? 4u : 0u)
                        | (g->strikeout ? 8u : 0u))
             * 16777619u;
        h *= 2246822519u;
    }
    /* F15: THE ANIMATED CLIP RECT IS STATE. The F8
     * key hashed per-glyph visual state only -- an event whose only
     * animation is \t(\clip) hashed to a CONSTANT for the whole
     * window, so its raster rendered once and froze (the wiperig
     * 2Hz freeze; on real files every OP/ED wipe).  parse_event_text
     * (F15) already lerps the corners into the geo BEFORE this
     * point, so hashing them here keys the bucket to the wipe's
     * position.  Quantize to 1/16 px -- finer than the 60fps-class
     * motion step (a 488px/570ms wipe moves ~0.5px per 16.7ms
     * phase), coarse enough to share keys across sub-visual drift. */
    if (geo.clip_mode == 1) {
        int64_t cq[4];
        cq[0] = (int64_t)(geo.cx1 * 16.0 + (geo.cx1 < 0 ? -0.5 : 0.5));
        cq[1] = (int64_t)(geo.cy1 * 16.0 + (geo.cy1 < 0 ? -0.5 : 0.5));
        cq[2] = (int64_t)(geo.cx2 * 16.0 + (geo.cx2 < 0 ? -0.5 : 0.5));
        cq[3] = (int64_t)(geo.cy2 * 16.0 + (geo.cy2 < 0 ? -0.5 : 0.5));
        for (int k = 0; k < 4; k++) {
            h ^= (uint32_t)cq[k] * 16777619u;
            h *= 2246822519u;
        }
    }
    assr_free_units(u, n);
    h ^= h >> 15;
    h *= 2246822519u;
    h ^= h >> 13;
    /* keep inside the anim-key namespace (positive int, bit 30 set
     * like the other anim keys, plus the state marker bit 28) */
    return (int)(0x40000000u | 0x10000000u | (h & 0x0FFFFFFFu));
}

static int event_anim_key(assr_script_t *sc, int evi, int t_ms)
{
    int ep = event_epoch(sc, evi, t_ms);
    if (ep == -2) return -2;          /* raw-bucket consumer */
    if (ep < 0) return 0x40000000;    /* pre-first-window: frozen */
    if (ep & 1) {
        /* inside window k = (ep-1)/2: live, phase-grained */
        int k = (ep - 1) / 2;
        if (k > 2047) k = 2047;
        int phase = t_ms / ASSR_ANIM_STEP_MS;
        if (phase > 4095) phase = 4095;
        return 0x40000000 | 0x20000000 | (k << 12) | phase;
    }
    /* frozen gap: even epoch 2k or 2k+2 */
    int k = ep / 2;
    if (k > 2047) k = 2047;
    return 0x40000000 | (k << 12);
}

/* content identity for static events. Equal-content events
 * render identical ink (the 8$Signs ornament flipbook: 18 events x
 * 40ms, same drawing, only \pos differs), so they share one raster.
 * The key excludes position-only inputs (\pos/\move arguments -- ink
 * is anchor-relative, placement happens at compose); \org makes the
 * ink itself origin-dependent, so any \org forces the FULL-text hash
 * (no sharing for those). Style margins are implied by style_idx;
 * the event's own margins + vid dims are hashed. Caller only asks
 * for non-animated events (animated content moves per bucket). */
static uint64_t event_content_key(assr_script_t *sc, int evi,
                                  int vid_w, int vid_h)
{
    if (!sc || evi < 0 || evi >= sc->n_ev) return 0;
    const assr_event_t *ev = &sc->ev[evi];
    if (ev->is_comment || !ev->text) return 0;
    /* \org anywhere -> full-text basis: never share */
    for (const char *p = ev->text; *p; p++)
        if (p[0] == '\\' && p[1] == 'o' && p[2] == 'r'
            && p[3] == 'g' && p[4] == '(') {
            uint64_t h = 1469598103934665603ULL;
            for (const char *q = ev->text; *q; q++) {
                h ^= (uint64_t)(uint8_t)*q;
                h *= 1099511628211ULL;
            }
            return h ? h : 1;
        }
    uint64_t h = 1469598103934665603ULL;
    uint32_t ids[6];
    ids[0] = (uint32_t)ev->style_idx;
    ids[1] = (uint32_t)ev->margin_l;
    ids[2] = (uint32_t)ev->margin_r;
    ids[3] = (uint32_t)ev->margin_v;
    ids[4] = (uint32_t)vid_w;
    ids[5] = (uint32_t)vid_h;
    for (int i = 0; i < 6; i++) {
        h ^= (uint64_t)ids[i];
        h *= 1099511628211ULL;
    }
    const char *p = ev->text;
    while (*p) {
        if (p[0] == '\\' && p[1] == 'p' && p[2] == 'o'
            && p[3] == 's' && p[4] == '(') {
            /* keep the tag name + parens, drop the args: the ink is
             * identical, only the placement differs */
            const char t[] = "\\pos()";
            for (int k = 0; t[k]; k++) {
                h ^= (uint64_t)(uint8_t)t[k];
                h *= 1099511628211ULL;
            }
            while (*p && *p != ')') p++;
            if (*p) p++;
            continue;
        }
        if (p[0] == '\\' && p[1] == 'm' && p[2] == 'o'
            && p[3] == 'v' && p[4] == 'e' && p[5] == '(') {
            const char t[] = "\\move()";
            for (int k = 0; t[k]; k++) {
                h ^= (uint64_t)(uint8_t)t[k];
                h *= 1099511628211ULL;
            }
            while (*p && *p != ')') p++;
            if (*p) p++;
            continue;
        }
        h ^= (uint64_t)(uint8_t)*p;
        h *= 1099511628211ULL;
        p++;
    }
    return h ? h : 1;   /* 0 is reserved as 'no ckey' */
}

/* the receiver's \pos in frame space, for the donor delta.
 * Last \pos wins (matching parse_event_text). Returns 0 when the
 * event has no \pos (margin-anchored: equal content then implies
 * equal anchor, delta 0). */
static int assr_scan_pos(assr_script_t *sc, int evi,
                         int vid_w, int vid_h,
                         double *rx, double *ry)
{
    if (!sc || evi < 0 || evi >= sc->n_ev) return 0;
    const assr_event_t *ev = &sc->ev[evi];
    if (!ev->text || sc->play_res_x <= 0 || sc->play_res_y <= 0) return 0;
    const char *hit = NULL;
    for (const char *p = ev->text; *p; p++)
        if (p[0] == '\\' && p[1] == 'p' && p[2] == 'o'
            && p[3] == 's' && p[4] == '(')
            hit = p;
    if (!hit) return 0;
    double x = 0, y = 0;
    if (sscanf(hit + 5, "%lf,%lf", &x, &y) < 2) return 0;
    *rx = x * (double)vid_w / (double)sc->play_res_x;
    *ry = y * (double)vid_h / (double)sc->play_res_y;
    return 1;
}

/* look-ahead prewarm: render not-yet-cached upcoming events
 * (within 5s) into the image cache, so their raster cost is paid
 * before they appear on screen. Static events only -- a bucket-0
 * prewarm of an animated event is useless (its content moves).
 * Entries carry the event's ckey and bucket 0; the overlay and the
 * serial gate are untouched (prewarmed entries only populate the
 * image cache).
 * the render cost is measured per event (pw_cost[ev]).
 * F32: THE QUEUE DRAIN. Two measured starvation paths in
 * the form (ONE render per call, only on a <4ms
 * cheap pass or an idle tick):
 *   (a) under sustained churn (GREENFILE window B: 68-101 painted
 *       events, 6-33ms passes) the cheap-pass gate NEVER opened --
 *       every upcoming static rendered FRESH at its onset on the
 *       compose path (the residual "vector draw delay" after F28
 *       made repeats free);
 *   (b) under flipbook cadence (window A tail: onsets every 40ms)
 *       there are NO idle ticks, so the expensive-class events the
 *       idle path was supposed to absorb (the 19-38ms drawings)
 *       NEVER prewarmed and always paid at onset.
 * The drain renders MANY events per call under an explicit wall
 * budget, after EVERY pass (with the ~20ms tick leftover) and on
 * idle ticks (48ms).  The old pw_cost>cap BLACKLIST is gone -- it
 * is exactly what starved the heavy vector draws -- replaced by a
 * LEAD WINDOW: drawing-mode events (\p1) prewarm only within
 * ASSR_PW_LEAD_MS of their onset.  The lead is the survival
 * discipline: a 5s-early prewarm of a 19MB raster is EVICTED by
 * the next sibling prewarm against the 64MB cap before the onset
 * (the rig measured ev=470 re-rendered SEVEN times, still fresh at
 * onset -- the churn war reborn); a 400ms-early prewarm
 * renders after the previous cluster was reaped, holds the cache
 * alone, and donates at onset.  Text events stay cheap-class
 * (5s look-ahead, small rasters, no eviction pressure).
 * The FIT rule: a render starts when its KNOWN cost fits the
 * remaining budget, or -- drawings only -- at the LAST CHANCE (the
 * onset is closer than cost + compose margin), where the overshoot
 * is accepted because the alternative is paying the same raster ON
 * the onset path (strictly worse: the state).
 * The cached check probes the event's real ckey, so a flip whose
 * identical-content sibling already holds an entry is NOT
 * re-rendered (the probe was (ev,bucket)-only and burned a
 * full raster per flip against a donor that already existed). */
#define ASSR_PW_CAP_MS 25.0
#define ASSR_PW_LEAD_MS 400
/* F50c: candidates examined per drain call (the bounded-scan
 * half of the cursor fix -- see the F50c note in the drain). */
#define ASSR_PW_SCAN_PER_CALL 4096
/* F50: animated-text prewarm lead. Shorter than the static
 * 5s: an advancing-key entry that misses is reaped at the next
 * window roll anyway, so far-future speculative ink only churns the
 * cache; 1000ms keeps the onset-time fill dense while the entry is
 * still fresh. */
#define ASSR_PW_ANIM_LEAD_MS 1000
static int g_s328_lc;   /* last-chance renders this pass */
static void prewarm_drain(assr_script_t *sc, int now_ms,
                          int video_w, int video_h,
                          double budget_ms)
{
    g_s328_lc = 0;   /* per-pass counter */
    if (!sc) return;
    /* audit-only A/B knob (BRAN_PWDISABLE=1 reproduces the
 * one-shot/cheap-gate behavior -- the rig battery uses
     * it to attribute deltas to the drain). */
    static int s_pw_off = -1;
    if (s_pw_off < 0)
        s_pw_off = getenv("BRAN_PWDISABLE") ? 1 : 0;
    if (s_pw_off) return;
    double t0 = assr_now_ms();
    double render_ms = 0.0;
    int done = 0;
    /* F50c: THE CURSOR + BOUNDED SCAN. The drain walked ALL
     * (25,530 events, ~1000 inside the 5s window at storm time) the
     * per-candidate work (memo fetch, drawing needle walk, anim key,
     * state key, content key, cache probe) consumed the whole
     * pass-leftover BEFORE a single render -- measured (PWDIAG rig,
     * storm entry): 200 calls with 3.3s of aggregate budget produced
     * 4 renders.  The loop now starts at a rotating cursor and scans
     * at most ASSR_PW_SCAN_PER_CALL candidates per call, so the cost
     * is bounded and every event gets its turn across successive
     * calls (50 calls/s x 12 renders = 600 renders/s capacity; the
     * scan rounds the whole file within ~4s at worst).  A full round
     * with zero renders resets the cursor so a fresh script window
     * is picked up on the next call instead of spinning past it.
 * the cursor is PER-SCRIPT (sc->pw_cursor) and the
 * wrap is a MODULO, not a single subtraction. The form
     * kept the cursor in a file-static shared across scripts and
     * normalized with one `if (c >= n_ev) c -= n_ev` -- a cursor left
     * over from a LONGER script (the field crash: 9779 from a
     * ~10k-event track) stayed above the new script's n_ev for many
     * calls, and the in-loop `i = cursor + ii; if (i >= n_ev)
     * i -= n_ev` computed i = 6223 against n_ev = 3578: ev[6223].text
     * crash log: prewarm_drain READ at 0x73, ass_worker+0x497 on the
     * stack).  The modulo makes ANY cursor value safe (a stale or
     * corrupted high value collapses into range); per-script storage
     * keeps each track's scan position independent. */
    int scanned = 0;
    for (int ii = 0; ii < sc->n_ev; ii++) {
        if (done >= 12) break;              /* F32: per-call cap */
        if (scanned >= ASSR_PW_SCAN_PER_CALL) break;   /* F50c */
        int i = ii + sc->pw_cursor;
        if (i >= sc->n_ev) i %= sc->n_ev;   /* normalize fully */
        scanned++;
        const assr_event_t *e = &sc->ev[i];
        if (e->is_comment || !e->text || !e->text[0]) continue;
        if (e->start_ms < now_ms - 42
            || e->start_ms > now_ms + 5000) continue;
        /* ^ F32c: the window's lower edge reaches 42ms INTO
         * THE PAST.  The player's display-continuous clock clamps t
         * to the NEXT frame's pts, so the LAST worker tick before a
         * frame swap already reports the incoming frame's time: a
         * cluster whose events start at the next frame's PTS is
         * visible to the drain one tick early (now_ms == start_ms
         * with the frame not yet displayed) -- and the old strict
         * 'start_ms < now_ms' gate rejected exactly that tick, the
         * last cheap one before the onset pass.  42ms = one 24fps
         * frame period (the widest frame cadence in the corpus;
         * earlier ticks still hold the future gate). */
        /* F50 (v2): ANIMATED EVENTS PREWARM ONLY WHEN
 * STATE-CONST. The gate skipped every animated event
         * (its sampled-time entry keyed at a bucket the onset tick
 * would not probe). The state-key era ( F8 / F13,
 * F47) makes ONE animated class strictly profitable
         * to prewarm: STATE-CONST events -- windowless \move + \fad
         * (the confetti): \move is compose-side since F3 and F47
         * freed the warp key of the translation, so the whole life
         * hashes to ONE bucket and a single ~0.05ms drain render
         * this moves the ~450 events/s onset fill OFF the compose
         * path (F49 keeps the on-path fill fair when it must run;
         * F50 makes it not run there at all).
         * STATE-ADVANCING animated events (banners: \t windows;
         * hearts; karaoke) are still SKIPPED: the t=1 entry misses
         * immediately (the key advances every tick), so the drain
         * render is pure waste -- measured (F50 v1, storm rig):
         * pass mean 6.7 -> 7.9ms with banners in the drain, and the
         * worst tick did not improve (19.8-23.0ms, same as F49).
         * v1's rationale for warming them anyway (first-sight font
         * realize / dr flatten off-path) is covered better by the
         * STATE-CONST renders themselves: the storm's first confetti
         * tick realizes the same fonts and flattens the same drawing
         * shapes, and the banner glyphs are realized by their own
         * onset render (1-2 of them per tick, budgeted by F49's
         * expensive cap).  Class test via the F45 memo: animated &&
         * no \t window && no \k family => state-const (ink frozen,
         * envelope/flight compose-side). */
        int evanim = event_animated(sc, i);
        int st_const = 0;
        if (evanim) {
            const assr_evmeta_t *pw_mt = ev_meta(sc, i);
            if (pw_mt && pw_mt->n_win == 0 && !pw_mt->has_k)
                st_const = 1;
            if (!st_const) {
                /* F56b: ADVANCING *DRAWINGS* ARE PREWARMED
                 * (bounded, shape-deduped) instead of skipped.  The
                 * kon4 corpus (K-On! ep 4 OP, 2584 snowflake \p1
                 * particles with \t alpha windows + unbounded
                 * \t(\frz420) spins) is ALL advancing: the F50 v2
                 * skip left the entire storm to the compose onset,
                 * where F56's burst budget lands only ~16 of 66 per
                 * birth tick.  But a drawing's flatten is CONTENT-
                 * keyed (dr_lookup caches the flattened shape by
                 * draw text + scale): 2584 particles share ONE
                 * snowflake shape, so ONE drain render pre-caches
                 * the flatten for EVERY event of the same shape --
                 * the same font-realize front-load F50 v1 wanted,
                 * without the per-tick churn waste (the entry key
                 * still advances; only the flatten/font side effects
                 * persist).  Text (non-drawing) advancing events
                 * keep the v2 skip verbatim: their glyphs are
                 * content-keyed per codepoint, realized on their
                 * own onset pass at 1-2/tick under F49's cap. */
                const char *pdv = strstr(e->text, "\\p1");
                if (!pdv) {
                    for (const char *b = e->text;
                         (b = strstr(b, "{")) != NULL; b++) {
                        const char *cl = strchr(b, '}');
                        if (!cl) break;
                        const char *tag = strstr(b, "\\p1");
                        if (tag && tag < cl
                            && (tag[3] < '0' || tag[3] > '9')) {
                            pdv = tag; break;
                        }
                        b = cl;
                    }
                }
                if (!pdv) continue;   /* advancing text -> skip (v2) */
                /* fall through: advancing drawing, lead-gated below
                 * by the ASSR_PW_LEAD_MS drawing discipline */
            }
        }
        const char *pd = strstr(e->text, "\\p1");
        int is_draw = (pd != NULL);
        /* F32b: a drawing INSIDE a following block is not
         * detected by the bare "\\p1" needle (the tags are not at
         * the payload head); walk the override blocks for the mode
         * tag so every drawing gets the lead-window + last-chance
         * discipline (measured: ev 505-508, ~2.2MB rasters, missed
         * by the head needle and paid 38ms at onset). */
        if (!pd) {
            for (const char *b = e->text; (b = strstr(b, "{")) != NULL;
                 b++) {
                const char *cl = strchr(b, '}');
                if (!cl) break;
                const char *tag = strstr(b, "\\p1");
                if (tag && tag < cl
                    && (tag[3] < '0' || tag[3] > '9')) {
                    is_draw = 1;
                    break;
                }
                b = cl;
            }
        }
        int lead = e->start_ms - now_ms;
        /* drawings: only inside the lead window (survival discipline) */
        if (is_draw && lead > ASSR_PW_LEAD_MS) continue;
        /* F50 v2: state-const animated text -- 1000ms lead */
        if (st_const && !is_draw && lead > ASSR_PW_ANIM_LEAD_MS) continue;
        /* F50 v2: the state-const bucket, derived as the compose loop
         * derives it, at the t=1 the render below samples */
        int abkt = 0;
        if (st_const) {
            int ep1 = event_anim_key(sc, i, 1);
            if (ep1 == -2 && event_flags(sc, i) != ASSR_EVF_KARAOKE)
                ep1 = 0x40000000 | 0x08000000;  /* static-ink ns */
            if (ep1 >= 0 && (ep1 & 0x20000000) != 0) {
                int sk1 = event_state_key(sc, i, 1);
                if (sk1 > 0) ep1 = sk1;
            }
            abkt = (ep1 >= 0) ? ep1 : (1 / 20);   /* raw cadence 20 */
        }
        /* cached check WITH the ckey: a content-identical sibling's
         * entry donates -- no raster burned for a duplicate.  A
         * state-const event probes its OWN (evi, abkt) slot (ckey 0 --
         * the same key the compose loop will probe at onset). */
        uint64_t ck = event_content_key(sc, i, video_w, video_h);
        if (cache_get(sc, i, st_const ? abkt : 0, st_const ? 0 : ck))
            continue;
        /* FIT: known cost fits the remaining budget; unknown text is
         * cheap by nature (render it); an unknown/over-budget
         * drawing renders only at the LAST CHANCE (onset closer
         * than cost + margin) -- else it would land on the onset
         * path, which is strictly worse.
 * F32d: the last-chance renders are EXEMPT from the
         * budget break.  The first form broke out of the loop the
         * moment the elapsed time crossed the budget, so when TWO
         * imminent drawings queued behind one render (the 61210
         * cluster: 507 rendered, 508 starved behind it), the second
         * paid at onset -- exactly the defect the drain exists to
         * remove.  The scan itself is O(n_ev) string probes with no
         * render, so continuing past the budget only ever renders
         * more LAST-CHANCE events; the overshoot is bounded by the
         * imminent-onset set (<= 12 per call) and is paid inside
         * the worker tick, where the overlay is stable and nothing
         * on screen waits for it. */
        double est = is_draw ? 40.0 : 4.0;
        if (st_const && !is_draw) est = 4.0;  /* F50 v2: cheap by nature */
        if (sc->pw_cost && i < sc->n_pw_cost && sc->pw_cost[i] >= 0.0f)
            est = (double)sc->pw_cost[i];
        double rem = budget_ms - (assr_now_ms() - t0);
        if (est > rem
            && now_ms + (int)(est + 10.0) < e->start_ms)
            continue;   /* does not fit and not yet last chance */
        /* ONSET-PROXIMATE EVENTS SKIP THE DRAIN. An
         * event whose start is within 40ms does not paint on this
         * tick; rendering it here stacks unbudgeted last-chance work
         * into one tick.  Its first VISIBLE tick renders it under
         * the onset budget, which spreads the cost. */
        if (e->start_ms - now_ms <= 40 && e->start_ms - now_ms > -4000)
            continue;
        /* LAST-CHANCE CAP. The exemption let EVERY
         * imminent drawing render in the same pass (the sign: 3 body
         * drawings + text stacked 14.7ms of pwr in one tick 140ms
         * before onset).  Two expensive last-chance renders per pass
         * keeps the tick near the budget; the rest ride the next
         * tick -- still before onset while the 400ms lead is open. */
        if (est > rem) {
            if (g_s328_lc >= 2) continue;
            g_s328_lc++;
        }
        /* render just inside the window: fade-free, static content.
         * F50 v2: a state-const event renders at t=1 keyed at abkt --
         * the ink-only raster is identical to an on-path render of the
         * same quantized state (the envelope and \move flight are
         * compose-side since F3). */
        struct assr_evimg slot;
        memset(&slot, 0, sizeof slot);
        double r0 = assr_now_ms();
        /* return 2 (transient) counts as NOT WARMED here too
         * -- the retry happens on the next drain pass; treating it
         * as success would arm the "already sighted" cost rule on an
         * event that never actually rastered */
        int pwr = render_event(sc, i, e->start_ms + 1, video_w, video_h,
                        &slot, st_const ? abkt : 0, 0);
        if (pwr != 1) {
            if (pwr == 2) { /* transient: free nothing (render_event
                            * cleaned up), just skip */ }
            continue;
        }
        double cost = assr_now_ms() - r0;
        render_ms += cost;
        g_pp_pwrender += cost;         /* profiling */
        if (sc->pw_cost && i < sc->n_pw_cost)
            sc->pw_cost[i] = (float)cost;
        slot.ckey = st_const ? 0 : ck;   /* F50 v2: keyed by bucket */
        struct assr_evimg *dst2 = cache_put(sc);
        if (!dst2) { free(slot.px); continue; }
        ck_del(sc, dst2->ckey, (int)(dst2 - sc->img_cache));
        *dst2 = slot;
        dst2->lru = ++g_evimg_lru;
        sc_hidx_add(sc, (int)(dst2 - sc->img_cache));
        if (dst2->ckey)
            ck_add(sc, dst2->ckey, (int)(dst2 - sc->img_cache));
        cache_bound(sc, dst2);
        sc->lag.prewarms++;                 /* telemetry */
        done++;
        if (g_dbg_act)
            fprintf(stderr, "ACT prewarm ev=%d start=%d ms=%.1f%s\n",
                    i, e->start_ms, cost,
                    is_draw ? " (draw)" : "");
    }
    g_pp_pwsearch += assr_now_ms() - t0 - render_ms;
    /* F50c: advance the scan cursor past what this call
     * examined; a full-file round that rendered nothing rewinds it
     * (so an event that just entered the 5s window is not missed for
 * a whole rotation). the advance is per-script
     * and MODULO-normalized (the old single subtraction left a
 * cross-script stale cursor above n_ev -- see the note at
     * the cursor's declaration). */
    if (sc->n_ev > 0) {
        sc->pw_cursor = (sc->pw_cursor + scanned) % sc->n_ev;
        if (scanned >= sc->n_ev && done == 0) sc->pw_cursor = 0;
    }
}

/* F10: the per-event RESOLUTION of one pass. Phase 1 (the
 * rotated, budget-gated fill) stores what each active event will
 * composite: the cache entry (hit/stale/fresh/donor), the compose
 * bucket, and the envelope anchor inputs captured at resolve time.
 * Phase 2 (below) composites in CANONICAL z-order -- (layer, file
 * index) -- so the paint order is tick-stable and matches the
 * VSFilter/libass same-layer rule on every tick, independent of the
 * fill rotation. */
struct evres {
    int    slot;             /* img_cache index, -1 = absent this tick
 * an INDEX, not a pointer -- the
                              * cache array REALLOCS as it grows during
                              * phase 1; pointers resolved early would
                              * dangle past the growth boundary (the
                              * dense-storm page fault). */
    int    bucket;           /* compose bucket the entry was keyed at */
};
static void compose_pass2(assr_script_t *sc, int now_ms,
                          int video_w, int video_h,
                          const int *act, int n_act,
                          struct evres *res, int painted,
                          uint8_t *out, int out_w, int out_h,
                          double kx, double ky);
#define EVRES_ABSENT (-1)

/* ---- the compositor -----------------------------------------------------
 * out: premultiplied BGRA, out_w x out_h (the video dest rect).*/

/* F10: PHASE 2 -- the composite walk. Identical blit code to
 * the compose tail, but driven by the CANONICAL act[] order
 * and the phase-1 resolution table.  Order-stable by construction:
 * no rotation, no budget branches -- pure painting. */
/* F13: the event's effective alignment -- the LAST \an
 * (1..9) or legacy \a (SSA rows: 1-3 bottom, 5-7 top, 9-11 middle)
 * override in the text, else the style's alignment.  Used by the
 * collision pass so its anchor matches the layout path's geo->align
 * (the form keyed on the style only and stacked \an-override
 * events that the layout had placed apart). */
static int ev_effective_align(const char *text, const assr_style_t *st)
{
    int align = st->alignment ? st->alignment : 2;
    if (!text) return align;
    const char *p = text;
    while ((p = strstr(p, "\\")) != NULL) {
        const char *n = p + 1;
        if (n[0] == 'a' && (n[1] == 'n')) {
            char *ep;
            long v = strtol(n + 2, &ep, 10);
            if (ep > n + 2 && v >= 1 && v <= 9) align = (int)v;
        } else if (n[0] == 'a'
                   && (n[1] < '0' || n[1] > '9')) {
            char *ep;
            long v = strtol(n + 1, &ep, 10);
            if (ep > n + 1 && v >= 1 && v <= 11) {
                int col = (int)(v & 3), rowc = (int)(v >> 2);
                if (col >= 1 && col <= 3) {
                    align = col;
                    if (rowc == 1) align = col + 6;
                    else if (rowc == 2) align = col + 2;
                }
            }
        }
        p = n;
    }
    return align;
}

#include "assr_kernels.inc"
static void compose_pass2(assr_script_t *sc, int now_ms,
                          int video_w, int video_h,
                          const int *act, int n_act,
                          struct evres *res, int painted,
                          uint8_t *out, int out_w, int out_h,
                          double kx, double ky)
{
    (void)painted;
    for (int i = 0; i < n_act; i++) {
        const struct evres *rs = &res[i];
        if (rs->slot == EVRES_ABSENT) continue;
        struct assr_evimg *im = &sc->img_cache[rs->slot];
        if (!im->px || im->bw <= 0 || im->bh <= 0
            || im->ibw <= 0 || im->ibh <= 0) continue;
        int evi = act[i];
        /* donor placement: a shared-content hit stored for a
         * different event (the flipbook share) carries the donor's
         * anchor; shift by the exact delta (doubles -- a floored
         * anchor left a 0.6px systematic bias on the 18-flip
         * ornament). A receiver with no \pos (margin-anchored) has
         * the same anchor as the donor by construction: delta 0, and
         * a failed scan falls back to the same safe 0.
 * F3: the frame's VISUAL state (fade envelope, \move
         * flight) is applied HERE, every compose, regardless of hit
         * or render -- the raster beneath is ink-only.  The compose
         * offset is (frame anchor - entry anchor) + donor delta. */
        double adx = 0.0, ady = 0.0;
        int env_c = 255;
        int s345_vs = 0;   /* the visual-state class (\move?) */
        {
            double fx = 0, fy = 0;
            int vs = ev_visual_state(sc, evi, now_ms, video_w, video_h,
                                     &env_c, &fx, &fy,
                                     &(double){0}, &(double){0},
                                     &(double){0}, &(double){0});
            s345_vs = vs;
            if (vs == 2 && im->ev_idx == evi) {
                /* \move event: ox/oy are the ABSOLUTE frame anchor the
                 * current t wants; shift by the delta to the entry's
                 * raster anchor (a pure translation of glyph-local
                 * ink). */
                adx = fx - im->fr_ax;
                ady = fy - im->fr_ay;
            } else if (im->ev_idx != evi) {
                double rx, ry;
                if (assr_scan_pos(sc, evi, video_w, video_h,
                                  &rx, &ry)) {
                    adx = rx - im->anchx;
                    ady = ry - im->anchy;
                }
                /* donor trace (BRAN_DONORTRACE): the flipbook
                 * share placement, one line per cross-event serve --
                 * the 3:36-3:42 inspection caught run-to-run ink
                 * offsets on the Nakano flipbook and this names the
                 * (receiver, storer, anchors, delta) triple directly. */
                {
                    static int dt_on = -1;
                    if (dt_on < 0)
                        dt_on = (getenv("BRAN_DONORTRACE") != NULL);
                    if (dt_on)
                        fprintf(stderr,
                            "DONOR ev=%d storer=%d rx=%.2f ry=%.2f "
                            "anchx=%.2f anchy=%.2f adx=%.2f ady=%.2f "
                            "kx=%.4f\n",
                            evi, im->ev_idx, rx, ry,
                            im->anchx, im->anchy, adx, ady, kx);
                }
            }
            /* vs==1 (no \move): delta 0 -- the entry's own placement
             * is already exact; only env_c applies. */
            /* F3: the collision offset rides the anchor
             * math (auto-positioned events only; \pos/\move events
             * carry coll_dy==0 by construction). */
            ady += sc->ev[evi].coll_dy;
        }
        /* the ink sub-rect: source coordinates below are RELATIVE to
         * (ibx, iby), so the row pointers carry the offset and every
         * clamp runs on the ink dims (ibw x ibh) */
        double dx0 = (im->bx + im->ibx) * kx + adx * kx;
        double dy0 = (im->by + im->iby) * ky + ady * ky;
        double dw = im->ibw * kx, dh = im->ibh * ky;
        int ix0 = (int)floor(dx0), iy0 = (int)floor(dy0);
        int ix1 = (int)ceil(dx0 + dw), iy1 = (int)ceil(dy0 + dh);
        if (ix0 < 0) ix0 = 0;
        if (iy0 < 0) iy0 = 0;
        if (ix1 > out_w) ix1 = out_w;
        if (iy1 > out_h) iy1 = out_h;
        const uint8_t *S = im->px;
        const int bwq = im->bw;              /* full-row stride */
        const int iwq = im->ibw, ihq = im->ibh;
        const size_t roff = (size_t)im->iby * bwq * 4
                            + (size_t)im->ibx * 4;
        /* identity-v2: the player always renders at
         * overlay==video dims, so kx==ky==1 is the universal case and
         * the 4-tap bilinear machinery is pure overhead over ~7M px.
 * SNAPPED, not gated. A fractional donor delta (the
         * ornament flipbook's \pos values are fractional almost
         * everywhere) used to fall through to the generic path -- a
         * BILINEAR RESAMPLE AT IDENTITY SCALE, which is pure
         * shimmer: every 40ms flip re-filtered the same ink at a
         * different sub-pixel phase and the drawing visibly
         * wobbled/softened while moving ("vector draws aren't very
         * stable when moving").  At identity scale the correct
         * neighbour placement is a translation; rounding the offset
         * to the nearest integer pixel costs <= 0.5px against the
         * script anchor (inside the oracle's 3px drawing band) and
         * makes every flip land on the SAME pixels whenever the
         * delta's fractional part repeats -- stable by construction.
         * The snap applies only to the compose offset; the ink bytes
         * are never re-filtered.
 * THE SNAP EXEMPTS \move FLIGHTS. The snap was the
         * ROOT CAUSE of the remaining letter shift: a moving word's
         * composed position = round(anchor + flight delta) -- an
         * integer function of the true position -- so the ink
         * advances in a +-1px staircase (the jitter probe's pure-\move
         * control: whole-word centroid second difference exactly
         * +-1.0px/frame, sd 0.95px, while the scaled-class machinery
 * reads 0.02-0.05px). All the glyph-level exactness ( 's
 * phase keys, 's exact placement) was being rounded away
 * HERE, once, at the event compose. The shimmer
         * concern is the \pos/donor class (vs != 2, delta constant
         * per flip) -- those KEEP the snap.  A \move flight (vs == 2,
         * own entry) takes the generic path below: at kx==ky==1 that
         * path degenerates to a pure sub-pixel TRANSLATION of the
         * (already AA-exact) event raster -- the smooth flight the
 * design intended. BRAN_S345=0 restores the snap for
         * the A/B twin. */
        int s345_move = (s345_vs == 2 && im->ev_idx == evi);
        {
            static int s345_on = -1;
            if (s345_on < 0)
                s345_on = !(getenv("BRAN_S345")
                            && !strcmp(getenv("BRAN_S345"), "0"));
            if (!s345_on) s345_move = 0;
        }
        if (kx == 1.0 && ky == 1.0 && !s345_move) {
            int sdx = (int)floor(dx0 + 0.5), sdy = (int)floor(dy0 + 0.5);
            /* F3: compose-time fade -- the ink is premul
             * BGRA; scaling both alpha and premul rgb by env/255
             * keeps the color exact through the source-over. */
            int e256 = (env_c << 8) / 255;
            if (env_c <= 0) continue;
#if defined(__SSE2__) && defined(__x86_64__)
            /* the SSE4.1 row kernel (byte-exact, see the.inc
             * header).  The valid source run is one contiguous span,
             * so the whole row hands over in one call. */
            if (assr_sse41_on()) {
                int xb0 = ix0 > sdx ? ix0 : sdx;
                int xe0 = (ix1 < sdx + iwq) ? ix1 : sdx + iwq;
                for (int y = iy0; y < iy1; y++) {
                    int sy = y - sdy;
                    if (sy < 0 || sy >= ihq) continue;
                    uint8_t *Drow = out + (size_t)y * out_w * 4;
                    if (xb0 < xe0)
                        assr_snap_row(S, roff, sy, bwq, iwq, sdx,
                                      xb0, xe0, Drow, e256, env_c);
                }
                continue;
            }
#endif
            for (int y = iy0; y < iy1; y++) {
                int sy = y - sdy;
                if (sy < 0 || sy >= ihq) continue;
                const uint8_t *R = S + roff + (size_t)sy * bwq * 4;
                uint8_t *Drow = out + (size_t)y * out_w * 4;
                for (int x = ix0; x < ix1; x++) {
                    int sx = x - sdx;
                    if (sx < 0 || sx >= iwq) continue;
                    const uint8_t *P = R + (size_t)sx * 4;
                    uint8_t *D = Drow + (size_t)x * 4;
                    int A = P[3];
                    if (A <= 0) continue;
                    if (env_c < 255)
                        A = (A * e256 + 128) >> 8;
                    if (A >= 255) {
                        D[0] = (uint8_t)((P[0] * e256 + 128) >> 8);
                        D[1] = (uint8_t)((P[1] * e256 + 128) >> 8);
                        D[2] = (uint8_t)((P[2] * e256 + 128) >> 8);
                        D[3] = 255;
                        continue;
                    }
                    int inv = 255 - A;
                    int p0 = (P[0] * e256 + 128) >> 8;
                    int p1 = (P[1] * e256 + 128) >> 8;
                    int p2 = (P[2] * e256 + 128) >> 8;
                    D[0] = (uint8_t)(p0 + (D[0] * inv + 127) / 255);
                    D[1] = (uint8_t)(p1 + (D[1] * inv + 127) / 255);
                    D[2] = (uint8_t)(p2 + (D[2] * inv + 127) / 255);
                    D[3] = (uint8_t)(A + (D[3] * inv + 127) / 255);
                }
            }
            continue;
        }
        if (kx == 1.0 && ky == 1.0 && s345_move) {
            /* THE SUB-PIXEL TRANSLATION LOOP. The \move
             * exemption needs the exact fractional offset, but the
             * generic 4-tap path re-derives doubles per pixel and
             * measured +42% on the moving-glyph storm (23.5ms vs
             * 16.5ms/frame).  At identity scale a translation has
             * FIXED fractional weights for the whole blit: hoist the
             * 256-step weights once and run a tight 2x2 loop over the
             * ink rect (the same structure as the snapped path, two
             * extra taps). */
            int sdx = (int)floor(dx0), sdy = (int)floor(dy0);
            /* dst x samples the source at (x - dx0) = (x - sdx)
             * - frac(dx0): the SOURCE-side fraction is 1 - wfx. */
            int wfx = 256 - (int)((dx0 - sdx) * 256.0 + 0.5);
            int wfy = 256 - (int)((dy0 - sdy) * 256.0 + 0.5);
            if (wfx < 0) wfx = 0;   if (wfx > 256) wfx = 256;
            if (wfy < 0) wfy = 0;   if (wfy > 256) wfy = 256;
            int e256 = (env_c << 8) / 255;
            if (env_c <= 0) continue;
#if defined(__SSE2__) && defined(__x86_64__)
            /* the SSE4.1 row kernel. Bulk x in
             * [max(ix0,sdx), min(ix1, sdx+iwq-1)); the kernel's
             * scalar tail covers the <4 remainder and the two
             * clamp-duplicate edge pixels. */
            if (assr_sse41_on()) {
                int xb0 = ix0 > sdx ? ix0 : sdx;
                int xe0 = (ix1 < sdx + iwq - 1) ? ix1 : sdx + iwq - 1;
                if (xb0 < 0) xb0 = 0;
                if (xe0 < 0) xe0 = 0;
                for (int y = iy0; y < iy1; y++) {
                    int sy = y - sdy;
                    if (sy < -1 || sy + 1 > ihq) continue;
                    if (sy < 0) sy = 0;
                    if (sy + 1 > ihq - 1) sy = ihq - 2;
                    uint8_t *Drow = out + (size_t)y * out_w * 4;
                    if (xb0 < xe0)
                        assr_subpix_row(S, roff, sy, bwq, iwq, sdx,
                                        wfx, wfy, xb0, xe0, Drow,
                                        e256, env_c);
                }
                /* the two edge columns the bulk range excludes */
                if (xe0 == sdx + iwq - 1 && ix1 > xe0) {
                    for (int y = iy0; y < iy1; y++) {
                        int sy = y - sdy;
                        if (sy < -1 || sy + 1 > ihq) continue;
                        if (sy < 0) sy = 0;
                        if (sy + 1 > ihq - 1) sy = ihq - 2;
                        uint8_t *Drow = out + (size_t)y * out_w * 4;
                        assr_subpix_row(S, roff, sy, bwq, iwq, sdx,
                                        wfx, wfy, xe0, xe0 + 1, Drow,
                                        e256, env_c);
                    }
                }
                if (xb0 == sdx && ix0 < xb0) {
                    for (int y = iy0; y < iy1; y++) {
                        int sy = y - sdy;
                        if (sy < -1 || sy + 1 > ihq) continue;
                        if (sy < 0) sy = 0;
                        if (sy + 1 > ihq - 1) sy = ihq - 2;
                        uint8_t *Drow = out + (size_t)y * out_w * 4;
                        assr_subpix_row(S, roff, sy, bwq, iwq, sdx,
                                        wfx, wfy, sdx - 1, sdx, Drow,
                                        e256, env_c);
                    }
                }
                continue;
            }
#endif
            for (int y = iy0; y < iy1; y++) {
                int sy = y - sdy;
                if (sy < -1 || sy + 1 > ihq) continue;
                if (sy < 0) sy = 0;
                if (sy + 1 > ihq - 1) sy = ihq - 2;
                const uint8_t *r0 = S + roff + (size_t)sy * bwq * 4;
                const uint8_t *r1 = S + roff + (size_t)(sy + 1) * bwq * 4;
                uint8_t *Drow = out + (size_t)y * out_w * 4;
                for (int x = ix0; x < ix1; x++) {
                    int sx = x - sdx;
                    if (sx < -1 || sx + 1 > iwq) continue;
                    if (sx < 0) sx = 0;
                    if (sx + 1 > iwq - 1) sx = iwq - 2;
                    const uint8_t *p00 = r0 + (size_t)sx * 4;
                    const uint8_t *p10 = p00 + 4;
                    const uint8_t *p01 = r1 + (size_t)sx * 4;
                    const uint8_t *p11 = p01 + 4;
                    uint8_t *D = Drow + (size_t)x * 4;
                    int c, A = 0;
                    int a00 = p00[3], a10 = p10[3];
                    int a01 = p01[3], a11 = p11[3];
                    A = ((a00 * (256 - wfx) + a10 * wfx) * (256 - wfy)
                       + (a01 * (256 - wfx) + a11 * wfx) * wfy) >> 16;
                    if (A <= 0) continue;
                    if (env_c < 255)
                        A = (A * e256 + 128) >> 8;
                    if (A >= 255) {
                        for (c = 0; c < 3; c++) {
                            int v00 = p00[c], v10 = p10[c];
                            int v01 = p01[c], v11 = p11[c];
                            D[c] = (uint8_t)(
                                (((v00 * (256 - wfx) + v10 * wfx)
                                  * (256 - wfy)
                                  + (v01 * (256 - wfx) + v11 * wfx)
                                  * wfy) >> 16));
                        }
                        D[3] = 255;
                        continue;
                    }
                    int inv = 255 - A;
                    for (c = 0; c < 3; c++) {
                        int v00 = p00[c], v10 = p10[c];
                        int v01 = p01[c], v11 = p11[c];
                        int v = (((v00 * (256 - wfx) + v10 * wfx)
                                  * (256 - wfy)
                                  + (v01 * (256 - wfx) + v11 * wfx)
                                  * wfy) >> 16);
                        v = (v * e256 + 128) >> 8;
                        D[c] = (uint8_t)(v + (D[c] * inv + 127) / 255);
                    }
                    D[3] = (uint8_t)(A + (D[3] * inv + 127) / 255);
                }
            }
            continue;
        }
        for (int y = iy0; y < iy1; y++) {
            double fy = (y - dy0) / ky;      /* ink-rect coords */
            int y0 = (int)fy;
            if (y0 < 0) y0 = 0;
            int y1 = y0 + 1 < ihq ? y0 + 1 : y0;
            double ty = fy - y0;
            if (ty < 0) ty = 0;
            if (ty > 1) ty = 1;
            int wy = (int)(ty * 256.0);
            const uint8_t *r0 = S + roff + (size_t)y0 * bwq * 4;
            const uint8_t *r1 = S + roff + (size_t)y1 * bwq * 4;
            uint8_t *Drow = out + (size_t)y * out_w * 4;
            double fx = (ix0 - dx0) / kx;
            double fxstep = 1.0 / kx;
            int x = ix0;
            /* F3: compose-time fade (this path is the scaled
             * one -- the overlay != video dims; rare in the player,
             * kept for correctness): pre-scale sa by env/255. */
            double emul = env_c * (1.0 / 255.0);
            if (env_c <= 0) continue;
#ifdef __SSE2__
            /* phase 1 -- the left edge (x0 == 0) in scalar, so no
             * interior pixel is ever skipped */
            for (; x < ix1; x++, fx += fxstep) {
                int x0 = (int)fx;
                if (x0 >= 1) break;
                x0 = 0;
                int x1 = 1 < iwq ? 1 : 0;
                double tx = fx;
                if (tx < 0) tx = 0;
                if (tx > 1) tx = 1;
                int base = 0, brx = x1 * 4;
                double sa[4];
                for (int ch = 0; ch < 4; ch++)
                    sa[ch] = (r0[base+ch] * (1-tx) + r0[brx+ch] * tx)
                             * (1-ty)
                           + (r1[base+ch] * (1-tx) + r1[brx+ch] * tx)
                             * ty;
                if (env_c < 255)
                    for (int ch = 0; ch < 4; ch++)
                        sa[ch] *= emul;
                int A = (int)(sa[3] + 0.5);
                if (A <= 0) continue;
                uint8_t *D = Drow + (size_t)x * 4;
                if (A >= 255) {
                    D[0] = (uint8_t)sa[0]; D[1] = (uint8_t)sa[1];
                    D[2] = (uint8_t)sa[2]; D[3] = 255;
                    continue;
                }
                int inv = 255 - A;
                for (int ch = 0; ch < 3; ch++)
                    D[ch] = (uint8_t)((int)(sa[ch] + 0.5)
                              + (D[ch] * inv + 127) / 255);
                D[3] = (uint8_t)(A + (D[3] * inv + 127) / 255);
            }
            /* phase 2 -- the interior run: x0 in [1, iw-2], SSE2 */
            for (; x < ix1; x++, fx += fxstep) {
                int x0 = (int)fx;
                if (x0 > iwq - 2) break;
                int wx = (int)((fx - x0) * 256.0);
                __m128i a = _mm_cvtsi32_si128(
                    *(const int *)(r0 + (size_t)x0 * 4));
                __m128i b = _mm_cvtsi32_si128(
                    *(const int *)(r0 + (size_t)(x0 + 1) * 4));
                __m128i c = _mm_cvtsi32_si128(
                    *(const int *)(r1 + (size_t)x0 * 4));
                __m128i d = _mm_cvtsi32_si128(
                    *(const int *)(r1 + (size_t)(x0 + 1) * 4));
                __m128i z = _mm_setzero_si128();
                a = _mm_unpacklo_epi8(a, z);
                b = _mm_unpacklo_epi8(b, z);
                c = _mm_unpacklo_epi8(c, z);
                d = _mm_unpacklo_epi8(d, z);
                /* horizontal lerp by wx, then vertical by wy */
                __m128i wxv = _mm_set1_epi16((short)wx);
                __m128i wyv = _mm_set1_epi16((short)wy);
                __m128i half = _mm_set1_epi16(128);
                __m128i t0 = _mm_add_epi16(
                    a, _mm_srli_epi16(
                        _mm_add_epi16(
                            _mm_mullo_epi16(
                                _mm_sub_epi16(b, a), wxv), half), 8));
                __m128i t1 = _mm_add_epi16(
                    c, _mm_srli_epi16(
                        _mm_add_epi16(
                            _mm_mullo_epi16(
                                _mm_sub_epi16(d, c), wxv), half), 8));
                __m128i sa = _mm_add_epi16(
                    t0, _mm_srli_epi16(
                        _mm_add_epi16(
                            _mm_mullo_epi16(
                                _mm_sub_epi16(t1, t0), wyv), half), 8));
                /* BGRA byte order: after unpacklo_epi8(v,0) the
                 * u16 lanes are [B,G,R,A] -- alpha = lane 3 */
                if (env_c < 255) {
                    /* scale BGRA u16 lanes by emul (Q16) */
                    int em = (int)(emul * 65536.0 + 0.5);
                    __m128i emv = _mm_set1_epi16((short)(em >> 8));
                    __m128i sasc = _mm_srli_epi16(
                        _mm_add_epi16(
                            _mm_mullo_epi16(sa, emv),
                            _mm_set1_epi16(128)), 8);
                    sa = sasc;
                }
                int A = _mm_extract_epi16(sa, 3) & 0xFFFF;
                if (A <= 0) continue;
                uint8_t *D = Drow + (size_t)x * 4;
                __m128i dstv = _mm_cvtsi32_si128(*(const int *)D);
                dstv = _mm_unpacklo_epi8(dstv, z);
                if (A >= 255) {
                    __m128i r = _mm_packus_epi16(sa, z);
                    *(int *)D = _mm_cvtsi128_si32(r);
                    continue;
                }
                /* premultiplied over: D' = sa + (D*inv + 127)/255,
                 * exact /255 via (x + (x>>8) + 1) >> 8 */
                __m128i inv = _mm_set1_epi16(
                    (short)(255 - A));
                __m128i t = _mm_mullo_epi16(dstv, inv);
                t = _mm_add_epi16(t, _mm_set1_epi16(127));
                __m128i q = _mm_srli_epi16(
                    _mm_add_epi16(
                        _mm_add_epi16(t, _mm_srli_epi16(t, 8)),
                        _mm_set1_epi16(1)), 8);
                __m128i res = _mm_add_epi16(sa, q);
                res = _mm_packus_epi16(res, z);
                *(int *)D = _mm_cvtsi128_si32(res);
            }
#endif
            /* phase 3 -- the right edge + builds without SSE2 */
            for (; x < ix1; x++, fx += fxstep) {
                int x0 = (int)fx;
                if (x0 < 0) x0 = 0;
                if (x0 > iwq - 1) x0 = iwq - 1;
                int x1 = x0 + 1 < iwq ? x0 + 1 : x0;
                double tx = fx - x0;
                if (tx < 0) tx = 0;
                if (tx > 1) tx = 1;
                int base = x0 * 4, brx = x1 * 4;
                double sa[4];
                for (int ch = 0; ch < 4; ch++)
                    sa[ch] = (r0[base+ch] * (1-tx) + r0[brx+ch] * tx)
                             * (1-ty)
                           + (r1[base+ch] * (1-tx) + r1[brx+ch] * tx)
                             * ty;
                if (env_c < 255)
                    for (int ch = 0; ch < 4; ch++)
                        sa[ch] *= emul;
                int A = (int)(sa[3] + 0.5);
                if (A <= 0) continue;
                uint8_t *D = Drow + (size_t)x * 4;
                if (A >= 255) {
                    D[0] = (uint8_t)sa[0]; D[1] = (uint8_t)sa[1];
                    D[2] = (uint8_t)sa[2]; D[3] = 255;
                    continue;
                }
                int inv = 255 - A;
                for (int ch = 0; ch < 3; ch++)
                    D[ch] = (uint8_t)((int)(sa[ch] + 0.5)
                              + (D[ch] * inv + 127) / 255);
                D[3] = (uint8_t)(A + (D[3] * inv + 127) / 255);
            }
        }
    }
}

/* may this px-bearing entry PAINT THROUGH a defer?
 * The stale scan accepted any px entry of the event (max
 * LRU).  Wrong-ink classes that slipped through:
 * - PRE-SEEK ink ( F11 keeps animated entries across a
 *     seek): the scan composed pre-seek rasters at the new timeline
 *     position (ghost subtitles from earlier playback).
 *   - PREWARM-FUTURE ink: prewarm_drain's entries are touched LAST
 *     (max LRU), so a deferred event painted a state playback has
 *     not reached.
 *   - COLLAPSED-STATE ink (measured, the YAIAPO 532.9s storm probe):
 *     the confetti's closing \t windows collapse the ink (scale/alpha
 *     to zero) within the last ~60ms; the fresh render at t_now
 *     produces an EMPTY raster while the 60ms-old paint-through
 *     entry still carries the full glyph -- 310k ghost pixels in one
 *     compose.  Age bounds alone cannot see this (60ms is recent);
 *     only STATE equality can.
 * The rule: the entry is servable iff its ink is the ink the event
 * has NOW -- which the engine's own F8 invariant defines exactly:
 * equal SNAP-QUANTIZED animation state = byte-identical raster.  The
 * stale candidate must have been rendered at a made_t whose state
 * key equals the current one (memoized, ~O(1)); karaoke keys its ink
 * by the raw 20ms bucket instead (the \k clock is not in the state
 * key), and a state-const event's key never changes (static ink
 * paint-through stays free).  Rejected candidates leave the event
 * absent for the tick; the fresh raster lands on the next tick
 * through the same rotation that deferred it. */
#define ASSR_STALE_PAST_MS 400

static int stale_ok(assr_script_t *sc, int evi,
                    const struct assr_evimg *cand, int t_now)
{
    if (!cand->px) return 0;
    if (cand->made_t > t_now + 4) return 0;     /* future (prewarm) */
    if (t_now - cand->made_t > ASSR_STALE_PAST_MS) return 0;
    /* the karaoke raw-bucket equality is GONE
     * with the raw-bucket class itself.  Karaoke entries are
     * state-key entries now; the state key (with the phase folded
     * in) is exactly the "same visual state as the ink on screen"
     * predicate the general path below already computes.  A \k/\ko
     * deferral now paints through between flips (the old form
     * demanded the exact tick and painted ABSENT otherwise -- the
     * syllable blink under load); a \kf sweep mid-progress still
     * fails the equality (the boundary moved), exactly as strict
     * as the raw-bucket form was. */
    int ka = event_state_key_memo(sc, evi, cand->made_t);
    int kb = event_state_key_memo(sc, evi, t_now);
    return ka > 0 && kb > 0 && ka == kb;
}

ASSR_API int assr_render(assr_script_t *sc, int now_ms,
                         int video_w, int video_h,
                         uint8_t *out, int out_w, int out_h,
                         int *rewrote)
{
    if (rewrote) *rewrote = 0;
    if (!sc || !out || out_w <= 0 || out_h <= 0) return 0;
    if (g_dbg_act < 0)
        g_dbg_act = getenv("BRAN_DEBUG_ACT") ? 1 : 0;
    if (g_pp_on < 0)
        g_pp_on = getenv("BRAN_PASSPROF") ? 1 : 0;
    pp_reset();
    double pp_entry = assr_now_ms();
    /* consume a pending seek BEFORE the pass takes any
     * pointer into the cache structures.  The UI thread only sets
     * the flag (assr_seek_invalidate); every mutation happens here,
     * on the worker, serialized with the rest of the pass -- the
     * cross-thread free/compact/index-teardown race is gone. */
    if (InterlockedExchange(&sc->seek_pending, 0)) {
        double si0 = assr_now_ms();
        seek_invalidate_now(sc);
        g_pp_seekinv += assr_now_ms() - si0;
        sc->last_serial = -1;
    }
    /* the pass's seek-epoch snapshot (see the struct
     * field): renders this pass stamps entries with gen_eff, and the
     * defer scans validate candidates against it. */
    sc->gen_eff = sc->cache_gen;
    /* active events.
     * ink). The fixed act[128] silently DROPPED every live event
     * beyond 128 -- the outro's confetti storm runs ~1129 CONCURRENT
     * animated events at peak (measured: our ink 330px vs the
     * reference's 62449px at t=1390s; 1000+ dots never painted, and
     * the ones that did fought over the churned image cache -- the
     * visible 'subtitles fall behind' stutter). The list is now a
     * heap-allocated array sized to the script (capped at 4096:
     * beyond that the events are sub-pixel confetti whose marginal
     * cost exceeds their visibility; the cap still renders 3.5x the
     * worst measured concurrency). */
    int act_cap = sc->n_ev < 4096 ? sc->n_ev : 4096;
    int *act = (int *)malloc(sizeof(int) * (act_cap ? act_cap : 1));
    int n_act = 0;
    if (act) {
        for (int i = 0; i < sc->n_ev && n_act < act_cap; i++) {
            const assr_event_t *e = &sc->ev[i];
            if (e->is_comment) continue;
            /* F41: THE +10ms END GRACE IS REMOVED -- exact
 * event edges. The grace kept a just-ended line
             * live for one worker tick to smooth the audible clock's
             * coarse updates, but it is also the one thing that can
             * "not a millisecond after or before" contract): at a
             * 50fps boundary the grace painted the NEXT line's first
             * frame with the PREVIOUS line still on screen.  The
 * player's clock has been frame-locked since, so
             * the grace buys nothing: act[] now holds exactly the
             * events with start <= now < end. */
            if (now_ms >= e->start_ms && now_ms < e->end_ms)
                act[n_act++] = i;
        }
    }
    /* z-order: layer ascending, then FILE ORDER (event
     * index) -- the VSFilter/libass rule: same-layer events draw in
     * the order they appear in the file, start time is NOT a key.
 * packed 'long ka = layer*1000000000L + start_ms'
     * and sorted on it: long is 32-bit under Windows/mingw, so for
     * layer >= 3 the multiplication wrapped the key negative and
     * inverted the paint order -- the layer-1 blur100 disc painted
     * over the layer-5 ornament (the 58.1s white-wash) and a
     * later-starting, earlier-filed sign painted over the text (the
     * box-over-text defect). Linux long is 64-bit, so every host
     * gate passed while the Windows build was wrong. Comparing layer
     * directly kills both the overflow and the start-order rule. */
    for (int i = 1; i < n_act; i++) {
        int v = act[i], k = i;
        while (k > 0) {
            const assr_event_t *a = &sc->ev[act[k-1]];
            const assr_event_t *b = &sc->ev[v];
            if (a->layer > b->layer
                || (a->layer == b->layer && act[k-1] > v)) {
                act[k] = act[k-1]; k--;
            } else break;
        }
        act[k] = v;
    }
    /* the rewrite gate: same active set + same buckets + same geometry.
 * the bucket cadence is LOAD-ADAPTIVE (see the compose
     * loop below) -- the serial must use the same cadence or the gate
     * would churn (or never fire) against the widened buckets. */
    /* FIXED 20ms RAW-BUCKET CADENCE (the still-lagging cache).
 * The load-adaptive widening (20 -> 40/66/100/150ms by
     * n_act) survived every later restructure and still governed the
     * RAW-bucket consumers: karaoke rows (\k slot switches), window-
     * less \move flights, fad+move pairs without \t windows.  At the
     * outro/YAIAPO-ED storm (n_act > 1000) those keyed at t/150ms =
     * 6.7fps -- the karaoke highlight visibly trailed the audio and
     * slow moves stepped, exactly the "cache lags the subtitles" the
 * epoch-keyed and never needed the widening. The
     * widening is now REMOVED: the raw cadence is a constant 20ms
     * (50fps) at any load.  The raster cost it was trading away no
     * longer exists: epoch keying froze the settled storm, and the
     * karaoke/windowless-move set is small (tens of events) and its
     * rasters are content-cached.  Perceptual ink-switch timing is
     * not a budget lever. */
    const int bucket_ms = 20;
    /* F3: COLLISION DETECTION (the measured reference rule).
     * libass/VSFilter's default "Collision: Normal" offsets every
     * event that would overlap an already-placed one: same-position
     * events stack in FILE ORDER (the FIRST event keeps the anchor,
     * each later one is pushed up by the FULL occupied height --
     * measured: 6 events at one anchor render as 6 distinct stacked
     * lines in the oracle; this engine painted them OVERLAPPED into
     * one mega-blob, which also read as "big text").  The offset
     * applies only to events WITHOUT an explicit \pos/\move (the
     * reference honors an explicit position over collision
     * avoidance); \move keeps its flight anchor.  Compose-side
     * (anchor-space, raster untouched, cache-key neutral): each
     * active anchored event's frame box is (anchor, anchor +/- box
     * half-extents estimated from the style's cell + bord/shad --
     * the exact ink extents live in the raster, but the reference
     * computes collision on the LAYOUT box, not the ink box, so the
     * estimate is the faithful one).  Later same-anchor events are
     * pushed up by the stack height so far (the reference's rule
     * for bottom/middle/top rows differs; the common case -- bottom
     * rows -- stacks upward, which is what the y-offset sign below
     * implements).
 * F19: THE COLLISION STACK IS PER-LAYER. The reference
     * offsets only events on the SAME layer: the collD probe (XXXX
     * L0 + YYYY L0 + ZZZZ L1 at one anchor) measures the oracle
     * stacking YYYY up off XXXX while ZZZZ (a different layer)
     * OVERLAPS XXXX in place -- and GREENFILE's whole OP is built
     * exactly that way (every line = sharp copy L5 + glow copy L4
     * at the same anchor; the cross-layer stack pushed the sharp
     * copy 87px DOWN all through 47-133s: engine y[63..189] vs
     * oracle y[63..129], the "wrong position above/below" report).
     * The stack key now includes ev->layer. */
    {
        /* F37: COLLISION = HORIZONTAL BOX OVERLAP, not same
         * anchor.  Probes with real styles measured the reference
         * stacking auto-positioned events when their LAYOUT boxes
         * overlap horizontally on the same anchor ROW and layer --
         * anchors 50px apart stack (P1), 300px apart with short text
         * does not (P2), 300px apart with wide text does (P3); the
         * same-anchor 8px-bin key missed the whole class (TQQ's end:
         * entering bottom-center translation vs exiting bottom-right
         * translation, anchors ax 960 vs 910, boxes 343-1576 vs
         * 1477-1813 -- the oracle stacks the entering line UP one
         * line-height for 1427.1-1429.5s; the engine overlapped them,
         * bottom ink 1.65x the reference and the shifted-up copy
         * missing).  ALSO measured: an event carrying ANY animated
         * tag (\t(...)) is exempt -- it neither moves NOR blocks
         * (plain FIRST + animated SECOND: no stack; animated FIRST +
         * plain SECOND: no stack; both plain: stack).  \fad, \blur,
         * static \clip do NOT exempt.  The width estimate: text
         * length x (0.55 * fontsize) is the classic em average for
         * latin/glyph runs, clamped to the margin span (a line never
         * paints outside its margins; wrapped lines go NARROWER, so
         * the clamp over-estimates only inside -- safe for stacking).
         * Layer + row + vertical band still gate the pair (F19/F13
         * semantics preserved). */
        /* F40: THE SAME-ANCHOR RULE IS RESTORED ( 
 * semantics, measured). The F37 experiment widened
         * collision to HORIZONTAL BOX OVERLAP (0.55em width estimate)
         * and exempted \t events -- on sequentially-authored dialogue
         * (TQQ end: every line ends before the next starts, zero
         * temporal overlap) the estimate misfired and pushed lines
         * shifts, which is not supposed to happen".  Collision
         * legitimately exists in exactly ONE case -- two events on
         * screen SIMULTANEOUSLY in the same anchored band on the same
         * layer -- which the quantized same-(ax,ay,layer) key already
         * captures.  The box-overlap widening is deleted whole; the
         * F37b fade gate went with it (a same-anchor stack re-flow
         * only matters while both events are live, which the act[]
         * membership already guarantees). */
        double st_ax[64], st_ay[64], st_top[64], st_bot[64];
        int st_lay[64];
        int st_n = 0;
        for (int i = 0; i < n_act; i++) {
            int evi = act[i];
            assr_event_t *ev = &sc->ev[evi];
            if (ev->is_comment || !ev->text) continue;
            /* only auto-positioned events participate: a \pos/\move
             * event is placed exactly where it asks (and is NOT an
             * obstacle either -- the reference's collision pass only
             * moves auto-layout events). */
            if (strstr(ev->text, "\\pos(")
                || strstr(ev->text, "\\move(")) continue;
            const assr_style_t *st =
                &sc->style[ev->style_idx >= 0 &&
                           ev->style_idx < sc->n_style ? ev->style_idx : 0];
            double sx = sc->play_res_x > 0
                ? (double)video_w / (double)sc->play_res_x : 1.0;
            double sy = sc->play_res_y > 0
                ? (double)video_h / (double)sc->play_res_y : 1.0;
            /* F13: THE EFFECTIVE ALIGNMENT. The 
             * collision pass keyed the anchor on the STYLE's
             * alignment and ignored the event's own \an / legacy \a
             * override block -- but the layout path honors geo->align.
             * TQQ 84.5s: two karaoke speech events (style align 8)
             * carry {\an7} and {\an9}; both collided at the SAME
             * middle-center anchor, the an9 event stacked one line
             * down (measured y145-195 vs the oracle's 70-118) and the
             * an3 translation stacked one line up (y902-952 vs
             * 976-1024).  Scan the event text for the LAST \an (1..9)
             * or legacy \a (SSA row mapping, same as the layout
             * walker) so the collision anchor equals the layout
             * anchor. */
            int align = ev_effective_align(ev->text, st);
            int row = (align - 1) / 3;          /* 0 bottom 1 mid 2 top */
            double cell = (double)st->fontsize * sy;
            double bbs = sc->scaled_bs ? sy : 1.0;
            double box_h = cell + 2.0 * (st->outline * bbs)
                         + fabs((double)st->shadow) * bbs;
            /* the event's anchor: margin-anchored (no \pos) */
            double ml = ev->margin_l ? ev->margin_l : st->margin_l;
            double mr = ev->margin_r ? ev->margin_r : st->margin_r;
            double mv = ev->margin_v ? ev->margin_v : st->margin_v;
            double ax;
            int col = (align - 1) % 3;
            if (col == 0) ax = ml * sx;
            else if (col == 2) ax = (double)(sc->play_res_x - mr) * sx;
            else ax = (ml + (sc->play_res_x - ml - mr) / 2) * sx;
            double ay;
            if (row == 0) ay = (double)(sc->play_res_y - mv) * sy;
            else if (row == 2) ay = (double)mv * sy;
            else ay = (double)sc->play_res_y * 0.5 * sy;
            /* quantized key: 8px bins (sub-8px anchor differences
             * are distinct lines in the reference too, but the
             * collision rule rounds to the layout grid) */
            int kx = (int)(ax / 8.0), ky = (int)(ay / 8.0);
            int hit = -1;
            for (int s = 0; s < st_n; s++)
                if ((int)(st_ax[s] / 8.0) == kx
                    && (int)(st_ay[s] / 8.0) == ky
                    && st_lay[s] == ev->layer) { hit = s; break; }
            double dy_off = 0.0;
            if (hit >= 0) {
                /* THE ROW-SIGNED STACK. The form
                 * always stacked UPWARD -- correct for bottom anchors
                 * (calibrated 0/-44/-88 on the oracle) but INVERTED
                 * for middle/top rows: the collmid probe (3 lines at
                 * an5) measures the reference painting ONE/TWO/THREE
                 * top-to-bottom -- the FIRST event keeps the anchor
                 * and each LATER event stacks DOWNWARD by the
                 * occupied height -- while this engine painted
                 * THREE/TWO/ONE (the whole middle-anchored stack in
                 * reverse).  Direction by anchor row: bottom rows
                 * grow up (away from the video edge), middle and top
                 * rows grow down in file order. */
                double step = (row == 0) ? (st_top[hit] - ay)
                                         : (st_bot[hit] - ay);
                dy_off = step;
                if (row == 0)
                    st_top[hit] = (ay + dy_off) - box_h;
                else
                    st_bot[hit] = (ay + dy_off) + box_h;
            } else {
                if (st_n < 64) {
                    st_ax[st_n] = ax; st_ay[st_n] = ay;
                    st_lay[st_n] = ev->layer;
                    if (row == 0)
                        st_top[st_n] = ay - box_h;   /* stack grows up */
                    st_bot[st_n] = ay + box_h;       /* down */
                    st_n++;
                }
            }
            ev->coll_dy = dy_off;
        }
    }
    uint64_t serial = 1469598103934665603ULL;
    for (int i = 0; i < n_act; i++) {
        int evi = act[i];
        int bucket = 0;
        if (event_animated(sc, evi)) {
            int t = now_ms - sc->ev[evi].start_ms;
            /* F2: window-grained key -- frozen outside
 * windows, 25fps phase inside. The constant
             * in-window epoch FROZE mid-animation frames (the gate
             * suppressed rewrites while \t was mid-flight: the
             * t=450 painted the t=420 pre-\t fscy125 state).
             * \fad no longer keys the serial at all: the envelope
             * is compose-side since F3, so the serial tracks INK,
             * not opacity. */
            int ep = event_anim_key(sc, evi, t);
            bucket = (ep >= 0) ? ep : (t / bucket_ms);
        }
        /* F2: THE VISUAL TERM. Since F3 the fade
         * envelope and the \move flight anchor are applied at COMPOSE
         * time -- but this serial never included them, so while the
         * INK key held (a \fad event outside any \t window, a \move
         * inside its frozen pre/post window, the whole 150ms-heavy
         * bucket at the storm peak) the gate served the LAST
         * composed pixels: a lone titlecard froze mid-fade at the
         * 40ms phase where its raster settled, a slow \move crawled
         * at 20-150ms steps while the file asked for smooth flight
         * (the measured fadfreeze probe: mover snapped in 33px jumps
         * at 500ms, fade held one alpha for 500ms at a time).
         * The gate now hashes the SAME ev_visual_state the compose
         * blit consumes -- env quantized to 1/255 (every visible
         * step) and the anchor quantized to 1/4 px (sub-visual
         * drift does not churn the gate; a quarter pixel is below
         * the compose's own 0.5px snap).  The scan is the cheap tag
         * walk (~1us), and it only runs for ANIMATED events: a
         * static event's visual state is constant by construction.
         * This is the structural close of the "cache lags the
         * subtitles" class: the cache may serve stale RASTER, never
         * stale VISUALS. */
        if (event_animated(sc, evi)) {
            int env_v = 255;
            double fx_v = 0, fy_v = 0;
            double vcx1 = 0, vcy1 = 0, vcx2 = 0, vcy2 = 0;
            ev_visual_state(sc, evi, now_ms, video_w, video_h,
                            &env_v, &fx_v, &fy_v,
                            &vcx1, &vcy1, &vcx2, &vcy2);
            int qx = (int)(fx_v * 4.0 + (fx_v < 0 ? -0.5 : 0.5));
            int qy = (int)(fy_v * 4.0 + (fy_v < 0 ? -0.5 : 0.5));
            serial ^= (uint64_t)((unsigned)env_v * 31u
                                 + (unsigned)(qx & 0xFFFFFFu) * 7919u
                                 + (unsigned)(qy & 0xFFFFFFu) * 104729u);
            serial *= 1099511628211ULL;
            /* F15: the interpolated clip rect is a VISUAL
             * term -- without it the gate quantized wipes to the
             * 40ms phase (wiperig: ink stepped exactly every 40ms
             * while the clip edge moved ~0.85px/10ms).  1/4px snap
             * matches the anchor term. */
            if (vcx2 > 0 || vcy2 > 0) {
                int qkx1 = (int)(vcx1 * 4.0 + (vcx1 < 0 ? -0.5 : 0.5));
                int qky1 = (int)(vcy1 * 4.0 + (vcy1 < 0 ? -0.5 : 0.5));
                int qkx2 = (int)(vcx2 * 4.0 + (vcx2 < 0 ? -0.5 : 0.5));
                int qky2 = (int)(vcy2 * 4.0 + (vcy2 < 0 ? -0.5 : 0.5));
                serial ^= (uint64_t)((unsigned)(qkx1 & 0xFFFFu) * 31u
                                     + (unsigned)(qky1 & 0xFFFFu) * 7919u
                                     + (unsigned)(qkx2 & 0xFFFFu) * 104729u
                                     + (unsigned)(qky2 & 0xFFFFu) * 1299709u);
                serial *= 1099511628211ULL;
            }
        }
        serial ^= (uint64_t)(evi * 131 + bucket + 1);
        serial *= 1099511628211ULL;
        /* F3: the collision offset is a VISUAL input too --
        * a stack re-flow (event ended, new event joined the anchor)
        * must re-compose even when every raster key held. */
        {
            double cd = sc->ev[evi].coll_dy;
            int qcd = (int)(cd * 4.0 + (cd < 0 ? -0.5 : 0.5));
            serial ^= (uint64_t)((unsigned)(qcd & 0xFFFFu)) * 31u;
            serial *= 1099511628211ULL;
        }
    }
    serial ^= (uint64_t)(out_w * 7919 + out_h * 104729
                         + video_w * 1299709 + video_h * 15485863);
    serial *= 1099511628211ULL;
    /* geometry is part of the gate EXPLICITLY (video dims were
     * only hashed before; a hash collision across resizes served stale
     * pixels -- the resize flash of wrong content) */
    /* the cache GENERATION is part of the gate too -- the
     * player bumps it through assr_seek_invalidate() at every seek;
     * a stale-generation serial match must never suppress the
     * rewrite (the entries behind it were just freed). */
    int gen_changed = sc->cache_gen != sc->seen_gen;
    if (gen_changed) sc->seen_gen = sc->cache_gen;
    g_pp_pre += assr_now_ms() - pp_entry;
    if (serial == (uint64_t)sc->last_serial && !gen_changed
        && sc->last_deferred == 0
        && sc->last_w == out_w && sc->last_h == out_h &&
        sc->last_vidw == video_w && sc->last_vidh == video_h) {
        /* idle tick (serial unchanged, pixels still valid) --
         * the free pass absorbs upcoming rasters; the flipbook
         * stack's onset dropped 518ms -> 17ms through this hook.
 * F32: the idle drain carries the LEAD WINDOW for
         * drawings (400ms before onset) -- the heavy vector draws
         * render here, off the paint path, at the moment they can
         * still survive in the cache until their onset. */
        prewarm_drain(sc, now_ms, video_w, video_h, 48.0);
        sc->lag.idle_skips++;           /* telemetry */
        sc->lag.last_n_act = n_act;
        if (g_dbg_act)
            fprintf(stderr, "ACT skip t=%d n_act=%d painted=%d\n",
                    now_ms, n_act, sc->last_active);
        pp_report("idle", now_ms, n_act, sc->last_active, 0.0);
        free(act);
        return sc->last_active;         /* pixels still valid */
    }
    if (rewrote) *rewrote = 1;
    if (sc->last_w != out_w || sc->last_h != out_h
        || sc->last_vidw != video_w || sc->last_vidh != video_h) {
        /* the per-event image cache entries were composed for
         * the OLD geometry; their ink bboxes would place ink at wrong
         * overlay positions after a resize (resize weirdness class) */
        assr_cache_purge(sc);
        memset(&sc->last_serial, 0,
               sizeof sc->last_serial);
    }
    sc->last_serial = (int64_t)serial;
    sc->last_w = out_w; sc->last_h = out_h;
    sc->last_vidw = video_w; sc->last_vidh = video_h;
    sc->last_now = now_ms;

    /* free the dead buckets/ended events BEFORE the pass
     * allocates new entries -- the animated \fad pair beside the
     * 73.4s slice cluster otherwise holds hundreds of stale entries
     * against the slot cap and the LRU eats the live statics. */
    {
        double rd0 = assr_now_ms();
        cache_release_dead(sc, now_ms, bucket_ms);
        g_pp_rel += assr_now_ms() - rd0;
    }

    memset(out, 0, (size_t)out_w * out_h * 4);
    int painted = 0;
    double kx = (double)out_w / (double)video_w;
    double ky = (double)out_h / (double)video_h;
    if (g_dbg_act) {
        fprintf(stderr, "ACT compose t=%d n_act=%d\n", now_ms, n_act);
        for (int i = 0; i < n_act && i < 10; i++)
            fprintf(stderr, "ACT   ev=%d %d..%d L%d %s\n",
                    act[i], sc->ev[act[i]].start_ms,
                    sc->ev[act[i]].end_ms, sc->ev[act[i]].layer,
                    sc->ev[act[i]].text ? sc->ev[act[i]].text : "");
    }
    /* the pass timer feeds the prewarm cheap-gate (<8ms) */
    double pass_t0 = assr_now_ms();
    /* events deferred by the onset budget this pass. Any
     * deferral means the composite is INCOMPLETE: the serial gets a
     * term that changes while filling (the next tick recomposes and
     * renders more) and closes only when a pass completes with zero
     * deferrals -- the gate can never strand a partially-filled
     * storm (starvation probe: painted froze at 11 of 1307 for 40+
     * ticks when the deferred count was invisible to the gate). */
    g_dbg_last_sc = sc;
    sc->pin_gen++;                 /* F10: new pass generation */
    int n_deferred = 0;
    int n_fresh_pass = 0;   /* F43: fresh rasters this pass */
    int n_fresh_cheap = 0;  /* F49: cheap-class fresh renders */
    int n_fresh_exp = 0;    /* F49: expensive-class renders */
    int n_miss_pending = 0; /* F56: cache misses seen this pass
                             * (the burst-budget signal; counts every !im
                             * walk hit before the defer decision, so a
                             * storm-sized pending set is visible even
                             * while the first few are already rendering) */
    double rast_cheap_ms = 0.0;   /* F49: per-class raster wall time */
    double rast_exp_ms = 0.0;
    double rast_exp_max = 0.0;   /* F56: the worst single
                                   * expensive render this pass (the
                                   * font-realize tail -- excluded
                                   * from the burst allowance) */

    /* the adaptive bucket_ms derived above (the serial
     * gate block) governs the render cadence too -- see the note
     * there. */
    int first_defer_aa = -1;   /* rotation anchor */
    int rot = (n_act > 0 && sc->defer_rot > 0)
            ? sc->defer_rot % n_act : 0;
    struct evres *res = (struct evres *)malloc(
        sizeof(struct evres) * (size_t)(n_act ? n_act : 1));
    if (!res) { free(act); return 0; }
    for (int i = 0; i < n_act; i++) res[i].slot = EVRES_ABSENT;
    for (int aa = 0; aa < n_act; aa++) {
        int a = aa + rot; if (a >= n_act) a -= n_act;
        int evi = act[a];
        /* F10: canonical slot of this event (act[] IS the
         * z-order); phase 2 composites by this index. */
        struct evres *rs = &res[a];
        int bucket = 0;
        int anim = event_animated(sc, evi);
        if (anim) {
            /* the compose key is the window-grained anim key
             * (frozen outside windows, 25fps phase inside -- F2).
             * A pure \fad event (no \k, no \t/\move) has STATIC ink:
             * the envelope is compose-side since F3, so it freezes
             * to ONE raster instead of re-rasterizing per tick --
             * that is the outro storm's cache-hit rate.
 * KARAOKE NOW KEYS BY STATE+PHASE,
             * not the raw t/20ms bucket.  event_epoch returns -2 for
             * the WHOLE karaoke class BEFORE the window walk (the
             * has_k short-circuit), so every \ko0-templated syllable
             * -- ink that flips at kar_ms and is CONSTANT between
             * flips, exactly like the frozen gaps -- was keyed by
             * t/20ms and re-rastered EVERY TICK.  On the YAIAPO ED
             * (60-130 concurrent syllables with windowless \move +
             * 1ms step \t transforms) that measured 31 fresh
             * rasters/tick = 10-16ms of raster per 20ms worker tick
             * with ZERO visual change between flips, plus 18,600
             * raw-bucket cache entries per line-pair that the slot
             * cap then churned -- the "subtitles noticeably freeze"
             * root cause.  The state key (with the karaoke phase
             * folded in, see event_state_key) switches buckets
             * exactly at the visual switch points and holds the
             * raster constant between them. */
            int t = now_ms - sc->ev[evi].start_ms;
            int ep = event_anim_key(sc, evi, t);
            if (ep == -2) {
                if (event_flags(sc, evi) == ASSR_EVF_KARAOKE) {
                    /* the karaoke state key (phase-aware). The
                     * parse-fail fallback keeps the raw t/20 bucket
                     * (the old path). */
                    int sk = event_state_key_memo(sc, evi, t);
                    if (sk > 0) ep = sk;
                } else {
                    ep = 0x40000000 | 0x08000000;  /* static-ink ns */
                }
            }
            /* F8: a LIVE window derives the bucket from the
             * SNAP-QUANTIZED state (see event_state_key): the ED's
             * 1ms twitch windows and 40ms phase rolls re-rendered
             * identical ink because the window INDEX changed, not
             * the state.  Equal snapped state = equal bucket = hit.
             * Frozen gaps (pre-window, settled) keep the constant
             * epoch key.
 * F20: ep >= 0 guard. -2 (raw-bucket consumer:
             * karaoke, pure \fad) in two's complement has bit 29
             * SET, so the old (ep & 0x20000000) test fell TRUE for
             * it: a karaoke event's bucket was derived from
             * event_state_key -- which hashes visual state only,
             * never the karaoke clock -- so the bucket was CONSTANT
             * across the whole event and the \kf fill froze at its
             * first raster (TQQ 81.57-83.33s: engine white=0 for the
             * entire sweep while the oracle's fill grew 1205->6297).
             * The guard now requires a real live-window key. */
            if (ep >= 0 && (ep & 0x20000000) != 0) {
                int sk = event_state_key_memo(sc, evi, t);   /* F51 */
                if (sk > 0) ep = sk;
            }
            bucket = (ep >= 0) ? ep : (t / bucket_ms);
        }
        /* static events get a content key (equal ink shares
         * one raster); animated events keep per-event/bucket keying. */
        uint64_t ckey = 0;
        if (!anim)
            ckey = event_content_key(sc, evi, video_w, video_h);
        struct assr_evimg *im = cache_get(sc, evi, bucket, ckey);
        const char *act_how = "hit";
        double act_ms = 0.0;
        if (im && im->ev_idx != evi) act_how = "donor";
        {   /* RT trace (BRAN_RTTRACE): the pass-1 resolution per
             * active event -- the 3:36-3:42 flipbook offset hunt. */
            static int rt_on = -1;
            if (rt_on < 0)
                rt_on = (getenv("BRAN_RTTRACE") != NULL);
            if (rt_on)
                fprintf(stderr,
                    "RT t=%d ev=%d how=%s anim=%d bucket=%d "
                    "ckey=%llx im_ev=%d anch=(%.1f,%.1f)\n",
                    now_ms, evi, im ? act_how : "miss", anim, bucket,
                    (unsigned long long)ckey,
                    im ? im->ev_idx : -1,
                    im ? im->anchx : -1.0, im ? im->anchy : -1.0);
        }
        if (im) {
            if (im->ev_idx != evi) sc->lag.ev_donor++;
            else                   sc->lag.ev_hit++;
        } else {
            n_miss_pending++;   /* F56 (see the counter decl) */
        }
        /* THE ONSET BUDGET (the storm-seek freeze). A seek
         * into the dense window dropped every animated entry, so the
         * landing pass rastered 1307 events in ONE call: measured
         * 278ms (99% raster), during which the UI is frozen and --
         * cache teardown.  Each seek inside the storm paid it AGAIN
 * (64ms re-onsets: the drop-and-rechurn). The pass
         * now spends at most ASSR_ONSET_BUDGET_MS of WALL TIME on
         * fresh rasters; when the budget is gone, later cache MISSES
         * are DEFERRED: they render on the next worker tick (10ms),
         * in the same layer/file priority order, while cached events
         * and the compose still run every tick (sub-ms).  The storm
         * fills in progressively -- worst tick ~budget, not ~N*0.2ms
         * -- and repeated seeks cost budget each, not full onset.
 * F42: the gate drops 48 -> 8. The gate only
         * engaged above 48 concurrent events (the confetti storm's
         * size), but the TQQ outro's heart class runs 18 events whose
         * F38 fix makes every tick a fresh raster (each heart's state
         * key advances with its \yshad wave/\xshad drift): measured
         * 53ms mean / 130ms worst per tick -- 2.6 frames behind at
         * 50fps, the exact "cache lags the subtitles" class this
         * budget exists for.  Under the budget the deferred hearts
         * render on the following tick (paint-through composes the
         * prior raster meanwhile -- the ~0.8px drift lag is sub-
         * visual) and the worst tick is ~budget, not the full
         * re-render bill.  The small-count exemption survives for
         * genuinely trivial scripts (a few dialogue lines with no
         * churn to amortize). */
        /* F43 -> F44: THE ADAPTIVE FRESH-RENDER CAP.
         * F43's flat "defer after 4 fresh rasters" was tuned on the
         * ending runs 2231 concurrent confetti events whose rasters
         * cost ~0.05ms each: 4/pass = 200 rasters/s against an
         * arrival of ~450 events/s.  Measured (storm rig, 1388-1394s
         * peak): painted-max 164 of 2231 -- 93% of the storm never
         * no-cap A/B painted 1272 with the SAME worst-case (38.7ms)
         * -- the elapsed budget already bounds the pass; the flat
         * count only starved it.  The cap is now derived from MEASURED
         * cost: budget / (last pass's mean fresh-raster cost), floored
         * at 4 (the TQQ-lyric guard -- an early-rotation 25ms lyric
         * re-render must still not slip in under the elapsed check
         * alone) and ceilinged at 400 (a 0.04ms confetti class fills
         * ~a third of the live set per tick, full within ~3 ticks).
         * Cheap classes keep their throughput, expensive classes keep
         * their guard; the elapsed budget stays the true bound. */
        /* F44 (SUPERSEDED by the F49 split below, kept for the
         * telemetry narrative): the single all-class adaptive cap. */
        int fresh_cap = 4;
        if (sc->fresh_cost_ema > 0.005) {
            double c = (double)ASSR_ONSET_BUDGET_MS
                       / sc->fresh_cost_ema;
            fresh_cap = (int)c;
            if (fresh_cap < 4) fresh_cap = 4;
            if (fresh_cap > 400) fresh_cap = 400;
        }
        (void)fresh_cap;   /* F49: split caps replace it */
        /* F49: THE CLASS-SPLIT CAPS. Two measured defects
         *   (1) EMA POISONING: ~5 expensive banners (6-9ms/render,
         *       legitimately re-rendering inside their \t windows)
         *       mix with ~1000 confetti (0.05ms/render) in ONE EMA;
         *       the mean lands ~2.9ms, the cap collapses to ~5
         *       fresh renders/pass, and the confetti are served at
         *       0.25ms of work per 16ms budget -- 1.5% utilization.
         *   (2) Consequently ~1155 of ~2300 live confetti events
         *       were deferred for their ENTIRE 1.2s life (storm rig
         *       1373.4-1373.8s): a confetti's state key is CONSTANT
         *       (F47 made the warp key translation-free; \move is
         *       compose-side) -- ONE 0.05ms render would serve every
         *       later tick as a cache HIT.  The entry is simply
         *       never scheduled.
         * The class is read from the event's own LAST measured render
         * cost (pw_cost, maintained by both the compose path and the
         * prewarm drain): first sight (no measurement yet) is cheap
         * by default -- the alternative (expensive default) is what
         * starved the storm.  Caps:
         *   cheap  (<= ASSR_CHEAP_MS): budget / cheap EMA, floor 16
         *           (a first-sight tick must make progress even
         *           before the EMA exists), ceiling 400.
         *   expensive: the F44 rule VERBATIM (floor 4, ceiling 400)
         *           on the expensive EMA alone -- banners keep the
         *           TQQ-lyric guard, and 8.5ms renders legitimately
         *           take only 1-2 slots.
         * The elapsed budget stays the global bound for BOTH. */
        int cheap_cap = 16;
        if (sc->fresh_ema_cheap > 0.005) {
            double c = (double)ASSR_ONSET_BUDGET_MS
                       / sc->fresh_ema_cheap;
            cheap_cap = (int)c;
            if (cheap_cap < 16) cheap_cap = 16;
            if (cheap_cap > 400) cheap_cap = 400;
        }
        int exp_cap = 4;   /* F44 rule on the split EMA */
        if (sc->fresh_ema_exp > 0.005) {
            double c = (double)ASSR_ONSET_BUDGET_MS
                       / sc->fresh_ema_exp;
            exp_cap = (int)c;
            if (exp_cap < 4) exp_cap = 4;
            if (exp_cap > 400) exp_cap = 400;
        }
        /* the event's class: LAST measured render cost, cheap default */
        int ev_cheap = 1;
        if (sc->pw_cost && evi < sc->n_pw_cost
            && sc->pw_cost[evi] >= 0.0f
            && sc->pw_cost[evi] > (float)ASSR_CHEAP_MS)
            ev_cheap = 0;
        /* F56: the effective budget this pass. Cheap-only
         * storm-sized pending sets get the burst budget: one 40ms
         * double-slot to land the whole word/snowflake batch on its
         * birth tick -- the reference player's trade (it blocks one
         * frame to paint the whole word).  Two engagement paths so
         * the budget is live BEFORE the caps bite (the F56 v1 draft
         * only raised the elapsed bound, but the cheap_cap=16 floor
         * deferred the 17th miss first -- measured no change at all:
 * painted 8/45/62/78, identical to):
         *   (a) already-walked: >= 32 misses seen, none expensive;
         *   (b) predicted: n_act >= 32 AND this pass has painted
         *       nothing but fresh rasters so far (a birth tick: every
         *       walk hit is a miss, so a storm can be seen coming
         *       before 32 have actually walked).
         * Under the burst the cheap cap scales with the same budget
         * (16ms->40ms against the same per-render EMA), so neither
         * bound alone re-starves the set.  An expensive-class miss
         * (n_fresh_exp>0 or this event expensive) keeps the flat
         * 16ms and the F49 caps -- banners never batch. */
        double budget_ms = (double)ASSR_ONSET_BUDGET_MS;
        if (assr_budget_ms() > 0) budget_ms = (double)assr_budget_ms();
        int burst = 0;
        /* F56 FINAL FORM (supersedes the count-based drafts,
         * which the BURSTDBG trace disproved): kon4's storm letters
         * raster at ~1.6ms -- ABOVE the F49 0.5ms class boundary --
         * so a count of "expensive" renders hits 3 by the fourth miss
         * and disengaged every earlier burst draft (measured painted
 * 7 ==, zero effect). The right signal is WALL TIME
         * net of the ONE-TIME font realize: a birth-tick burst
         * (storm-sized active set, misses accumulating) stays
         * engaged while the expensive-class raster wall consumed
         * so far, MINUS the single worst render (the ev44-class
         * font-realize tail: 12.1ms on the first letter, siblings
         * 1.6ms), fits an 8ms allowance -- beyond that a genuine
         * banner is churning and the flat budget resumes.  Cheap
         * rasters are uncounted (they are the burst's payload).
         * (The first draft's flat 12ms allowance was consumed by the
         * font realize itself: burst died at miss #4, painted 8.) */
        if (n_act >= 32 && n_miss_pending >= 8
            && (rast_exp_ms - rast_exp_max) <= 8.0) {
            burst = 1;
        }
        if (burst) {
            budget_ms = (double)ASSR_ONSET_BURST_MS;
            if (assr_budget_ms() > 0) budget_ms = (double)assr_budget_ms();
            /* the cheap cap scales with the budget it is meant to
             * spend: cap = burst_budget / cheap EMA, floor 40 (a
             * first-sight burst has no EMA yet; 40 @ ~0.6ms/letter
             * lands the whole 66-event kon4 class), ceiling 400.
             * The exp cap stays the F44 rule: a banner that slips
             * past the wall allowance still gets its guarded 1-2
             * slots. */
            if (sc->fresh_ema_cheap > 0.005) {
                double c = budget_ms / sc->fresh_ema_cheap;
                cheap_cap = (int)c;
            } else {
                cheap_cap = 40;
            }
            if (cheap_cap < 40) cheap_cap = 40;
            if (cheap_cap > 400) cheap_cap = 400;
        }
        if (!im && n_act > 8 && !assr_ab_budget_off
            && ((assr_now_ms() - pass_t0) > budget_ms
                || (ev_cheap ? n_fresh_cheap >= cheap_cap
                             : n_fresh_exp >= exp_cap))) {
            /* PAINT-THROUGH ON DEFER. The deferral
             * painted NOTHING for the deferred event that tick: a
             * bucket-key roll (a \t window phase advance -- the key
             * changes every 40ms INSIDE a window even when the ink is
             * visually settled) made the event miss -> defer -> vanish
             * for one or more ticks -> re-appear: the flicker rig
             * measured 1419 flashes across the 12s storm window and
             * 871 in the ED (2-3 events blinking on ANY tick), and
             * each in-storm seek re-deferred the whole set (2726
             * flashes under seek churn).  Instead of dropping the
             * event, compose its MOST RECENT px-bearing entry: the
             * placement path already handles a same-event stale
             * entry exactly (the \move anchor delta fr_ax/fr_ay and
             * the fade envelope are COMPOSE-side, applied fresh every
             * pass -- the stale raster is only the ink, one 40ms
             * phase old at worst).  The event stays on screen; the
             * fresh raster lands on a later tick.  Only an event with
             * no entry at all (first sight) still skips. */
            struct assr_evimg *stale = NULL;
            {
                double ds0 = assr_now_ms();
                /* only same-generation, already-reached,
                 * recently-rastered ink may paint through (stale_ok) --
                 * pre-seek and prewarm-future entries are skipped, so
                 * the max-LRU pick runs over VALID candidates only. */
                int t_rel = now_ms - sc->ev[evi].start_ms;
                for (int q = 0; q < sc->img_cache_n; q++) {
                    struct assr_evimg *cand = &sc->img_cache[q];
                    if (cand->ev_idx == evi
                        && stale_ok(sc, evi, cand, t_rel)
                        && (!stale || cand->lru > stale->lru))
                        stale = cand;
                }
                g_pp_dscan += assr_now_ms() - ds0;
            }
            if (first_defer_aa < 0) first_defer_aa = aa;
            if (stale) {
                stale->lru = ++g_evimg_lru;   /* keep it reapable-last */
                im = stale;
                act_how = "stale";
                sc->lag.ev_stale++;
                {   /* how far behind the video this ink is */
                    int age = now_ms - (int)stale->made_ms;
                    if (age < 0) age = 0;
                    sc->lag.stale_age_sum_ms += age;
                    if (age > sc->lag.stale_age_max_ms)
                        sc->lag.stale_age_max_ms = age;
                }
                n_deferred++;
                if (evi < sc->n_defer_age_cap
                    && sc->defer_age[evi] < 65000)
                    sc->defer_age[evi]++;
            } else {
                if (g_dbg_act)
                    fprintf(stderr, "ACT defer ev=%d (budget)\n", evi);
                sc->lag.ev_absent++;   /* no ink this tick */
                n_deferred++;
                if (evi < sc->n_defer_age_cap
                    && sc->defer_age[evi] < 65000)
                    sc->defer_age[evi]++;
                continue;
            }
        }
        if (!im) {
            /* F52: THE EXPENSIVE-RENDER START GATE. The F49
             * caps bound how MANY fresh rasters a pass starts, but a
             * render that BEGAN at elapsed ~15ms still lands the
             * pass at 15 + its own ~10ms = 25ms (measured end-window:
             * banner at 10.8ms starting at 4ms was fine; the tail
             * tick stacked banner + walk + compose to ~21ms).  An
             * EXPENSIVE-class render (known cost > ASSR_CHEAP_MS)
             * may now START only in the first 6ms of the pass -- the
             * headroom rule keeps (budget 16 - 6 - render 10) >= 0
             * so the tick closes inside one 20ms frame slot.  Cheap
             * renders are exempt (0.05ms each; the confetti fill
             * must proceed at full rate).  An expensive event that
             * misses the gate defers with paint-through, exactly as
             * the cap deferral does; under sustained contention the
             * banner's squash ramp drops to ~30ms effective cadence
             * -- sub-visual at 50fps source, the same trade F42
             * made for the onset budget. */
            {
                int ev_cheap_r = 1;
                if (sc->pw_cost && evi < sc->n_pw_cost
                    && sc->pw_cost[evi] >= 0.0f
                    && sc->pw_cost[evi] > (float)ASSR_CHEAP_MS)
                    ev_cheap_r = 0;
                if (!ev_cheap_r && n_act > 8 && !assr_ab_budget_off
                    && (assr_now_ms() - pass_t0)
                           > (double)ASSR_EXP_START_MS) {
                    /* reuse the paint-through defer below */
                    struct assr_evimg *stale = NULL;
                    {
                        double ds0 = assr_now_ms();
                        /* same validation as the budget
                         * defer scan (stale_ok) -- this gate serves
                         * expensive-class defers. */
                        int t_rel = now_ms - sc->ev[evi].start_ms;
                        for (int q = 0; q < sc->img_cache_n; q++) {
                            struct assr_evimg *cand = &sc->img_cache[q];
                            if (cand->ev_idx == evi
                                && stale_ok(sc, evi, cand, t_rel)
                                && (!stale || cand->lru > stale->lru))
                                stale = cand;
                        }
                        g_pp_dscan += assr_now_ms() - ds0;
                    }
                    if (first_defer_aa < 0) first_defer_aa = aa;
                    if (stale) {
                        stale->lru = ++g_evimg_lru;
                        im = stale;
                        act_how = "stale";
                        sc->lag.ev_stale++;
                        n_deferred++;
                        if (evi < sc->n_defer_age_cap
                            && sc->defer_age[evi] < 65000)
                            sc->defer_age[evi]++;
                    } else {
                        if (g_dbg_act)
                            fprintf(stderr,
                                "ACT defer ev=%d (start-gate)\n", evi);
                        sc->lag.ev_absent++;
                        n_deferred++;
                        if (evi < sc->n_defer_age_cap
                            && sc->defer_age[evi] < 65000)
                            sc->defer_age[evi]++;
                        continue;
                    }
                }
            }
            if (!im) {
            act_how = "render";
            double t0 = assr_now_ms();
            struct assr_evimg slot;
            memset(&slot, 0, sizeof slot);
            int ok = render_event(sc, evi, now_ms, video_w, video_h, &slot,
                            bucket, ckey);
            act_ms = assr_now_ms() - t0;
            g_pp_rast += act_ms;      /* profiling */
            /* F32: the compose path's render cost feeds the
             * prewarm fit rule -- after one sighting the drain knows
             * the event's true cost and can schedule it before the
             * NEXT onset (repeats ride donors via the ckey, but a
             * cache-evicted re-onset must not pay on-path again). */
            if (sc->pw_cost && evi < sc->n_pw_cost)
                sc->pw_cost[evi] = (float)act_ms;
            if (act_ms > g_pp_top1_ms) {
                g_pp_top2_ms = g_pp_top1_ms; g_pp_top2_ev = g_pp_top1_ev;
                g_pp_top1_ms = act_ms; g_pp_top1_ev = evi;
            } else if (act_ms > g_pp_top2_ms) {
                g_pp_top2_ms = act_ms; g_pp_top2_ev = evi;
            }
            slot.ckey = ckey;
            if (!ok) {
                /* render nothing: remember via a zero-size entry so a
                 * broken event is not re-parsed every frame */
                slot.ev_idx = evi; slot.bucket = bucket;
                slot.bw = slot.bh = 0; slot.px = NULL;
                slot.made_ms = (uint32_t)now_ms;
                act_how = "render-fail";
                sc->lag.ev_fail++;
                if (g_pp_on == 1)
                    fprintf(stderr,
                        "PASSFAIL ev=%d t=%d ok-path ms=%.1f %.80s\n",
                        evi, now_ms, act_ms,
                        sc->ev[evi].text ? sc->ev[evi].text : "");
                struct assr_evimg *dst2 = cache_put(sc);
                if (dst2) { *dst2 = slot; dst2->lru = ++g_evimg_lru;
                            sc_hidx_add(sc, (int)(dst2 - sc->img_cache)); }
                if (g_dbg_act)
                    fprintf(stderr, "ACT ev=%d layer=%d %s ms=%.1f\n",
                            evi, sc->ev[evi].layer, act_how, act_ms);
                continue;
            }
            if (ok == 2) {
                /* the TRANSIENT class (allocation failure) --
                 * NOT cached, NOT counted as the event's permanent
                 * state: serve nothing this pass, retry the next
                 * tick (the budget governs the retry cost). */
                act_how = "render-retry";
                if (g_dbg_act)
                    fprintf(stderr, "ACT ev=%d layer=%d %s ms=%.1f\n",
                            evi, sc->ev[evi].layer, act_how, act_ms);
                continue;
            }
            struct assr_evimg *dst2 = cache_put(sc);
            if (!dst2) { free(slot.px); continue; }
            ck_del(sc, dst2->ckey, (int)(dst2 - sc->img_cache));
            *dst2 = slot;
            dst2->lru = ++g_evimg_lru;
            sc_hidx_add(sc, (int)(dst2 - sc->img_cache));
            if (dst2->ckey)
                ck_add(sc, dst2->ckey,
                       (int)(dst2 - sc->img_cache));
            /* F46: ONE LIVE STATE ENTRY PER EVENT. A state-key
             * bucket (bit 28 set) is keyed to the event's quantized
             * VISUAL state -- the heart waves mint a new key every tick,
             * so the entry population grows linearly with time and the
             * per-pass release walk (which re-derives every entry's
             * liveness) grows with it: measured rel=17ms/s of pass time
             * on the TQQ outro, 41ms/pass by outro+3.1s.  The moment a
             * NEWEST px-bearing state entry lands for an event, every
             * OLDER state entry of that event is ink the event has moved
             * past (its key can never be requested again: the state key
             * is a pure function of t, and time does not repeat within a
             * live event) -- release the PREVIOUS newest immediately
             * instead of leaving it for the per-pass walk.  The entry
             * count then tracks distinct live events (n_act), not
             * n_act * ticks.  Non-state buckets (epoch/raw/static) are
             * untouched: their keys CAN repeat (gap re-entry after a
             * seek back), the release walk keeps governing them. */
            if (bucket & 0x10000000) {
                if (!sc->ev_state_slot) {
                    sc->ev_state_slot = (int *)malloc(
                        sizeof(int) * (size_t)(sc->n_ev > 0
                                               ? sc->n_ev : 1));
                    if (sc->ev_state_slot)
                        for (int q = 0; q < sc->n_ev; q++)
                            sc->ev_state_slot[q] = -1;
                }
                if (sc->ev_state_slot) {
                    int di = sc->ev_state_slot[evi];
                    int dst_i = (int)(dst2 - sc->img_cache);
                    if (di >= 0 && di != dst_i
                        && di < sc->img_cache_n
                        && sc->img_cache[di].ev_idx == evi
                        && sc->img_cache[di].px
                        && (sc->img_cache[di].bucket & 0x10000000)) {
                        free(sc->img_cache[di].px);
                        sc->img_cache[di].px = NULL;
                        sc->img_cache[di].ckey = 0;
                        sc_hidx_del(sc, di);
                    }
                    sc->ev_state_slot[evi] = dst_i;
                }
            }
            /* F10: the byte-bound eviction is DEFERRED to
             * after the composite -- phase 1 holds res[].im pointers
             * across the whole loop, and a mid-loop cache_bound would
             * free entries (stale paint-through hits from earlier
             * rotations) phase 2 still blits. The slot cap in
             * cache_put still bounds the entry count within the pass;
             * the byte bound lands once, after compose_pass2, below. */
            im = dst2;
            sc->lag.ev_fresh++;
            n_fresh_pass++;   /* F43 */
            /* F49: classify THIS render (post-hoc, by its own
             * measured cost) into the class counters/EMAs.  act_ms is
             * the render wall time measured three blocks up. */
            if (act_ms <= (double)ASSR_CHEAP_MS) {
                n_fresh_cheap++;
                rast_cheap_ms += act_ms;
            } else {
                n_fresh_exp++;
                rast_exp_ms += act_ms;
                if (act_ms > rast_exp_max) rast_exp_max = act_ms;
            }
            }   /* end F52 inner render gate */
        }
        if (g_dbg_act)
            fprintf(stderr, "ACT ev=%d layer=%d %s ms=%.1f\n",
                    evi, sc->ev[evi].layer, act_how, act_ms);
        if (!im->px || im->bw <= 0 || im->bh <= 0) { rs->slot = EVRES_ABSENT; continue; }
        if (im->ibw <= 0 || im->ibh <= 0) { rs->slot = EVRES_ABSENT; continue; }
        /* F10: resolve only -- the composite runs in phase 2
         * at the canonical slot order.  The pin makes this entry
         * un-evictable for the rest of the pass (cache_put slot
         * reuse AND the byte bound both skip pinned victims).  The
         * resolution is an INDEX: the cache array reallocs as it
         * grows during this loop, and a pointer stored now would
         * dangle past the growth boundary. */
        rs->slot = (int)(im - sc->img_cache);
        im->pin = sc->pin_gen;
        rs->bucket = bucket;
        painted++;
    }
    /* F10: PHASE 2 -- the composite, in canonical z-order.
     * The rotation moved only WHERE the budget spends its raster
     * time; WHO paints over WHOM is now fixed on every tick. */
    compose_pass2(sc, now_ms, video_w, video_h, act, n_act, res,
                  painted, out, out_w, out_h, kx, ky);
    free(res);
    {   /* F10: release the pins and run the deferred byte
         * bound (no phase-2 pointer is alive any more). */
        double cb0 = assr_now_ms();
        sc->pin_gen++;             /* stale every pin in one step */
        cache_bound(sc, NULL);
        g_pp_bound += assr_now_ms() - cb0;
    }

    /* a cheap pass prewarms upcoming events into the image
     * cache (5s look-ahead).
 * F32: the gate is now the TICK-TOTAL LEFTOVER, not pass
     * cheapness.  The old "<4ms pass" form starved the queue exactly
     * when churn made passes expensive (window B) -- every upcoming
     * static then rendered fresh at its onset ON the compose path.
     * The drain runs after EVERY pass with what the ~20ms tick cap
     * has left; the lead window governs the drawings (a no-idle
     * flipbook cadence still gets them prewarmed via the
     * last-chance fit rule). */
    {
        double pass_left = 20.0 - (assr_now_ms() - pass_t0);
        if (pass_left > 0.5)
            prewarm_drain(sc, now_ms, video_w, video_h, pass_left);
    }
    {   /* pass-cost telemetry (the SUBLAG log's core) */
        double dpass = assr_now_ms() - pass_t0;
        pp_report("pass", now_ms, n_act, painted, dpass);
        sc->lag.passes++;
        sc->lag.pass_ms_sum += dpass;
        if (dpass > sc->lag.pass_ms_max) sc->lag.pass_ms_max = dpass;
        /* F44: update the fresh-cost EMA from what this pass
         * actually spent on fresh rasters (raster wall time is the
         * component the cap must divide into the budget).  0.25
         * weight tracks class changes (a cheap storm after an
         * expensive ED) within ~2 passes. */
        if (n_fresh_pass > 0 && g_pp_rast > 0.0) {
            double per = g_pp_rast / (double)n_fresh_pass;
            sc->fresh_cost_ema = sc->fresh_cost_ema > 0.0
                ? sc->fresh_cost_ema * 0.75 + per * 0.25
                : per;
        }
        /* F49: the class-split EMAs (the all-class EMA above
         * stays for telemetry/compat; only the split ones gate).  The
         * per-class mean uses ONLY that class's renders this pass, so
         * a banner minority can no longer inflate the confetti class's
         * cap denominator. */
        if (n_fresh_cheap > 0 && rast_cheap_ms > 0.0) {
            double per = rast_cheap_ms / (double)n_fresh_cheap;
            sc->fresh_ema_cheap = sc->fresh_ema_cheap > 0.0
                ? sc->fresh_ema_cheap * 0.75 + per * 0.25
                : per;
        }
        if (n_fresh_exp > 0 && rast_exp_ms > 0.0) {
            double per = rast_exp_ms / (double)n_fresh_exp;
            sc->fresh_ema_exp = sc->fresh_ema_exp > 0.0
                ? sc->fresh_ema_exp * 0.75 + per * 0.25
                : per;
        }
        if (n_deferred > 0) {
            sc->lag.deferred_passes++;
            sc->lag.events_deferred += n_deferred;
            /* resume where this pass starved (round robin):
             * sustained churn rotates the budget fairly instead of
             * re-serving the same head every tick. */
            int fda = first_defer_aa >= 0 ? first_defer_aa : 0;
            sc->defer_rot = (sc->defer_rot + fda + 1)
                            % (n_act ? n_act : 1);
        } else {
            sc->defer_rot = 0;
        }
        sc->lag.last_n_act = n_act;
        sc->lag.last_painted = painted;
        sc->lag.last_n_deferred = n_deferred;
    }
    sc->last_active = painted;
    sc->last_deferred = n_deferred;   /* >0 keeps the gate
                                     * open so the fill continues */
    /* FLAT BUDGET. The growth (12 -> 40ms while
     * deferrals persist) had the exact wrong equilibrium under the
     * ED's permanent churn: deferrals NEVER stop, so the budget sat
     * at 40ms forever and the worker burned 41ms per tick -- the
     * deferred event is no longer invisible, so the budget can stay
     * at the 12ms floor unconditionally: worst tick ~= one 60Hz
     * slot, and the churn backlog drains at a steady 12ms/tick. */
    sc->onset_budget_ms = ASSR_ONSET_BUDGET_MS;
    free(act);
    /* F25b: FRAME-LEVEL MIDGE SWEEP. The glyph-level sweep
     * (assr_glyph_get) cannot catch halo alpha born DOWNSTREAM: the
     * warp_cov bilinear of a fractionally-placed glyph leaves 1..8
     * coverage tails outside every stroke, and they survive to the
     * overlay (measured: 876 px of alpha 1..8 on one TQQ frame
     * after the glyph sweep).  Invisible at 1:1, but any window-size
     * resample (D2D DrawBitmap LINEAR on a non-1080p window, the
     * (535px-class metric grew to 1305 at 0.833x).  One linear pass
     * over the frame: alpha 1..8 -> 0.  Only on a REWROTE pass --
     * a cached overlay was already swept when it was written. */
    {
        size_t npx = (size_t)out_w * out_h;
        for (size_t i = 0; i < npx; i++) {
            uint8_t a = out[i * 4 + 3];
            if (a > 0 && a < 9) out[i * 4 + 3] = 0;
            /* premul hygiene -- alpha 0 must carry no rgb
             * (including pixels just clamped above: stale color
             * under zero alpha is invisible at 1:1, but the D2D/GDI
             * stretch kernels average the RGB channels with SPACE
             * weights, so ghosts bleed into neighboring live
             * pixels' color). */
            if (out[i * 4 + 3] == 0) {
                out[i * 4 + 0] = 0;
                out[i * 4 + 1] = 0;
                out[i * 4 + 2] = 0;
            }
        }
    }
    return painted;
}

/* telemetry readers (see assr.h). The player's worker
 * thread snapshots + resets these every 5s for the SUBLAG log; same
 * thread as the writer, so plain struct copies are race-free. */
void assr_lag_get(assr_script_t *sc, assr_lag_stats_t *out)
{
    if (!out) return;
    if (!sc) { memset(out, 0, sizeof *out); return; }
    *out = sc->lag;
    /* snapshot the live cache size (cheap O(n) on the
     * reader's own cadence, not per pass) */
    out->cache_n = sc->img_cache_n;
    long b = 0;
    for (int i = 0; i < sc->img_cache_n; i++)
        if (sc->img_cache[i].px)
            b += (long)((size_t)sc->img_cache[i].bw
                        * (size_t)sc->img_cache[i].bh * 4);
    out->cache_bytes = b;
}

void assr_lag_reset(assr_script_t *sc)
{
    if (sc) memset(&sc->lag, 0, sizeof sc->lag);
}

/* lane: the raster-phase timers (host rig).
 * Cumulative seconds in warp / blur / dilate / store / paint /
 * drawing-fill.  Read-only; the assr_rastprof_reset() twin clears. */
void assr_rastprof_get(double out[6])
{
    if (!out) return;
    out[0] = g_rp_warp; out[1] = g_rp_blur; out[2] = g_rp_dil;
    out[3] = g_rp_store; out[4] = g_rp_paint; out[5] = g_rp_drfill;
}
void assr_rastprof_reset(void)
{
    g_rp_warp = g_rp_blur = g_rp_dil = 0;
    g_rp_store = g_rp_paint = g_rp_drfill = 0;
}

/* the seek discontinuity mark (see assr.h). Single-pass,
 * O(cache): frees every ANIMATED entry (a seek means their sampled
 * times are dead), keeps statics (time-independent ink, and the
 * content-addressed donor path still applies), and resets the
 * rewrite gate so the next render recomposes from scratch. */
/* the REAL drop. Worker context only (assr_render's top).
 * Identical logic to the version -- animated entries were
 * sampled at timeline points playback will not pass through again
 * in order; statics survive (time-independent ink). */
static void seek_invalidate_now(assr_script_t *sc)
{
    if (!sc) return;
    /* F11: SEEK-PRESERVING STORM FILL. The old drop freed
     * every animated entry's px on ANY seek -- inside the ED storm an
     * in-storm seek (scrubbing) re-deferred the whole 369-event set:
     * seek-sim phase C measured painted collapsing to 16-100 at every
     * seek and NEVER completing between 1s-apart seeks (the field
     * log's absent=263,587: up to 99% of active events had no ink).
 * Instead KEEP every px-bearing entry: the stale
     * paint-through already composes an event's most recent entry
     * while the fresh raster lands on a later tick, and the
     * compose-side fade envelope + \move flight anchor are applied
     * fresh every pass, so the served ink is one snap-quantized state
     * step old at worst.  Only the dead-weight classes are dropped:
     * entries whose event no longer exists.  The animated entries
     * stay keyed to their OLD buckets -- a cache_get at the new
     * timeline position misses them, they resolve through the stale
     * scan, and the fill re-keys them in arrival order.
     *
 * the stale scan now validates made_t (stale_ok:
     * future prewarm ink and ink older than 400ms never paints
     * through), which closes the ghost class on the CONSUME side --
     * pre-seek entries from a distant timeline position are no
     * longer servable, so this function keeps its F11 shape (the
     * in-storm scrub's fill still works) and the reaper collects the
     * now-unusable stock as usual. */
    if (sc->img_cache && sc->img_cache_n > 0) {
        int w = 0;
        for (int i = 0; i < sc->img_cache_n; i++) {
            struct assr_evimg *e = &sc->img_cache[i];
            if (e->ev_idx < 0 || e->ev_idx >= sc->n_ev) {
                free(e->px);
                e->px = NULL;
                continue;
            }
            if (w != i) sc->img_cache[w] = sc->img_cache[i];
            w++;
        }
        if (w != sc->img_cache_n) {
            sc_hidx_reset(sc);
            if (sc->ck_keys) {
                memset(sc->ck_keys, 0,
                       sizeof(uint64_t) * (size_t)ASSR_CK_CAP);
                sc->ck_n = 0;
            }
            /* F11: a compacted array invalidates the hidx
             * (rebuilt lazily) AND detaches every ckey reference --
             * static-content sharing re-resolves on the next scan. */
            for (int i = 0; i < w; i++) sc->img_cache[i].ckey = 0;
        }
        sc->img_cache_n = w;
    }
    sc->last_serial = -1;
    sc->cache_gen++;
}

/* THREAD-SAFE PUBLIC MARKER (any thread). Sets the pending
 * flag the worker consumes at the top of the next assr_render; also
 * bumps the serial gate input immediately so a render STARTED before
 * the seek still republishes (the gate compares cache_gen).  No
 * engine structure is touched here: no free, no realloc, no index
 * teardown -- the crash class is gone by construction.  Called from
 * the UI thread at seek-commit exactly as before. */
ASSR_API void assr_seek_invalidate(assr_script_t *sc)
{
    if (!sc) return;
    InterlockedExchange(&sc->seek_pending, 1);
    /* the serial gate's generation input: the next render must not
     * reuse the pre-seek composite even if its serial happens to
     * match (seek back to the same second). */
    sc->cache_gen++;
}

#ifdef FLICKER_RIG
/* rig-only: per-event has-ink after the last render. The
 * compositor paints event i iff an entry (ev=i,bucket=key) EXISTS
 * with px (or a donor matched).  Recompute exactly what the pass
 * would find now (the cache state it left behind). */
ASSR_API int assr_flicker_probe(assr_script_t *sc, int now_ms,
                                unsigned char *on, int cap);
ASSR_API int assr_flicker_probe(assr_script_t *sc, int now_ms,
                                unsigned char *on, int cap)
{
    if (!sc || !on || cap <= 0) return 0;
    int n_on = 0;
    memset(on, 0, (size_t)cap);
    int lim = sc->n_ev < cap ? sc->n_ev : cap;
    for (int i = 0; i < lim; i++) {
        const assr_event_t *ev = &sc->ev[i];
        if (ev->is_comment || !ev->text || !ev->text[0]) continue;
        if (!(now_ms >= ev->start_ms && now_ms < ev->end_ms))
            continue;
        int anim = event_animated(sc, i);
        int bucket = 0;
        if (anim) {
            int t = now_ms - ev->start_ms;
            int ep = event_anim_key(sc, i, t);
            if (ep == -2 && event_flags(sc, i) != ASSR_EVF_KARAOKE)
                ep = 0x40000000 | 0x08000000;
            /* F20: same ep >= 0 guard as the compose pass */
            if (ep >= 0 && (ep & 0x20000000) != 0) {
                int sk = event_state_key_memo(sc, i, t);   /* F51 */
                if (sk > 0) ep = sk;
            }
            bucket = (ep >= 0) ? ep : (t / 20);
        }
        uint64_t ck = anim ? 0
            : event_content_key(sc, i, 1920, 1080);
        struct assr_evimg *im = cache_get(sc, i, bucket, ck);
        if (!im) { ck = event_content_key(sc, i, 1920, 1080);
                   if (ck) {
                       for (int q = 0; q < sc->img_cache_n; q++)
                           if (sc->img_cache[q].ckey == ck
                               && sc->img_cache[q].px) { im = &sc->img_cache[q]; break; }
                   } }
        if (!im) {
            /* mirror the engine's PAINT-THROUGH: a deferred
             * miss still composes the event's most recent px entry */
            for (int q = 0; q < sc->img_cache_n; q++) {
                struct assr_evimg *cand = &sc->img_cache[q];
                if (cand->ev_idx == i && cand->px
                    && (!im || cand->lru > im->lru))
                    im = cand;
            }
        }
        if (im && (im->px || im->bw > 0)) { on[i] = 1; n_on++; }
    }
    return n_on;
}
#endif
