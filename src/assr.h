/* ==========================================================================
 * assr.h -- BranPlayer's clean-room ASS/SSA subtitle renderer.
 *
 * Designed from the public Advanced SubStation Alpha format
 * documentation (the Aegisub ASS tag reference + the VSFilter-era
 * format descriptions) plus black-box observation of reference
 * renderers.  NO libass / VSFilter source was read.
 *
 * The engine is split the way the format splits:
 *   assr_parse_header()  -- [Script Info] + [V4+ Styles] (in Matroska
 *                           this is the track CodecPrivate)
 *   assr_add_event()     -- one "Dialogue:..." line per sample
 *   assr_render()        -- every event active at now_ms, composed
 *                           into a caller-owned premultiplied-BGRA
 *                           overlay the size of the video dest rect
 *
 * All rendering happens in SCRIPT space (PlayRes units) scaled into
 * the native video frame, then the frame-space event bitmaps are
 * bilinear-scaled into the overlay (the overlay is dest-rect sized;
 * the caller blends it with AlphaBlend / a D2D DrawBitmap).
 *
 * Build flags:
 *   (default)  Win32: the glyph provider is GDI GetGlyphOutlineW
 *              (GGO_GRAY8_BITMAP coverage, GGO_BITMAP fallback).
 *   ASSR_HOST  Host (Linux) unit-test build: a deterministic fake
 *              glyph provider -- parser/layout/raster logic testing
 *              without any windowing system.
 * ========================================================================== */
#ifndef ASSR_H
#define ASSR_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct assr_script assr_script_t;

/* Parse the script header ([Script Info] + [V4+ Styles] sections are
 * used; everything else is ignored).  Returns NULL on total failure
 * (no style section at all). */
assr_script_t *assr_parse_header(const char *text, size_t len);
void           assr_free_script(assr_script_t *sc);

/* Register one event: `line` is a full "Dialogue:" (or "Comment:")
 * event line.  def_start_ms/def_end_ms are the container's sample
 * times, used when the line's own Start/End fields are missing or
 * degenerate.  Comment lines are accepted and flagged (skipped at
 * render).  Returns 0 on success, -1 on parse failure. */
int  assr_add_event(assr_script_t *sc, const char *line,
                    int def_start_ms, int def_end_ms);

/* Compose every event active at now_ms into `out` (premultiplied
 * BGRA, out_w*out_h, packed rows, top-down).  The overlay is fully
 * rewritten when the active set / animation bucket / geometry
 * changed since the previous call; otherwise the previous pixels are
 * still valid and out is left untouched.  Returns the number of
 * active events (0 = nothing to draw; out was cleared).  If
 * `rewrote` is non-NULL it receives whether out was rewritten this
 * call (the caller's upload caches key off it). */
int  assr_render(assr_script_t *sc, int now_ms,
                 int video_w, int video_h,
                 uint8_t *out, int out_w, int out_h,
                 int *rewrote);

/* timeline discontinuity mark (a seek). Bumps the cache
 * generation: the next assr_render drops every ANIMATED image-cache
 * entry (their rasters were sampled at times playback will not pass
 * through again in order) and resets the rewrite gate, while STATIC
 * entries survive (time-independent ink).  Without this, a seek to
 * the end and back re-rendered the whole visible set against the
 * lingering pre-seek entries -- the cache itself became a lag
 * source after seeks. */
void assr_seek_invalidate(assr_script_t *sc);

/* SUBTITLE-LAG TELEMETRY. Cumulative per-script counters
 * describing what the render worker DID each pass -- fresh rasters
 * vs cache hits vs content-shared donors vs paint-through STALES
 * (deferred events composed from their previous raster) vs events
 * left with NO ink at all -- and what the pass COST in wall time.
 * The stale AGE (ms between the video clock and the ink's render
 * time) is the direct "subtitles lag behind" measurement: the log
 * verdict names the dominant cause from these numbers.  Written
 * only inside assr_render on the worker thread; the player reads
 * and resets from the SAME thread (no locking, by design). */
typedef struct assr_lag_stats_t {
    long     passes;          /* assr_render calls that composed   */
    long     idle_skips;      /* serial-gate skips (no compose)    */
    long     ev_hit;          /* exact cache hits                  */
    long     ev_donor;        /* content-shared raster hits        */
    long     ev_fresh;        /* rasters rendered this pass        */
    long     ev_fail;         /* render attempts with no ink       */
    long     ev_stale;        /* paint-through composes (deferred) */
    long     ev_absent;       /* deferred with NO raster at all    */
    long long stale_age_sum_ms;
    long     stale_age_max_ms;
    long     events_deferred; /* deferred event-composes, total    */
    long     deferred_passes; /* passes that deferred something    */
    long     prewarms;        /* idle-time upcoming-event renders  */
    double   pass_ms_sum, pass_ms_max;
    int      last_n_act, last_painted, last_n_deferred;
    /* the image-cache SIZE itself (the slow-render root
     * cause hunt: a multi-GB cache under a 64MB cap means the
     * evictions cannot keep up / the cap is bypassed) */
    int      cache_n;         /* entries in the image cache   */
    long     cache_bytes;     /* live px bytes, rounded MB->B */
} assr_lag_stats_t;

void assr_lag_get(assr_script_t *sc, assr_lag_stats_t *out);
void assr_lag_reset(assr_script_t *sc);

/* lane: cumulative raster-phase timers, seconds
 * (warp, blur, dilate, store, paint, drawing-fill) -- host rig
 * diagnostics for the subtitle-lag hunt. */
void assr_rastprof_get(double out[6]);
void assr_rastprof_reset(void);


/* Diagnostics (rig log + host unit tests). */
int  assr_style_count(const assr_script_t *sc);
int  assr_event_count(const assr_script_t *sc);
/* Name of the style an event resolved to (or ""). */
const char *assr_event_style(const assr_script_t *sc, int idx);
/* How many events carry a given tag (census helper: 'c','p','t',...). */
int  assr_tag_census(const assr_script_t *sc, char tag_letter);

/* Script-level info for the rig log: PlayRes, wrap style,
 * ScaledBorderAndShadow.  Pointers may be NULL. */
void assr_info(const assr_script_t *sc, int *playres_x, int *playres_y,
               int *wrap_style, int *scaled_bs);

/* Win32 engine build only: drop every GDI font / glyph cache
 * (player teardown; no-op in the host build). */
void assr_glyph_cache_drop(void);

/* drop every content-addressed raster cache (drawing
 * coverage, clip masks, warped/blurred layers).  The caches are
 * byte-capped and survive track switches; call at teardown. */
void assr_raster_caches_drop(void);

/* register an embedded font (Matroska attachment bytes:
 * TTF/OTF/TTC).  Win32 loads it process-wide via
 * AddFontMemResourceEx so every subsequent glyph request can use it;
 * the host build accepts and ignores it.  Returns 0 on success. */
int assr_font_mem(const void *data, size_t len);
/* how many registered font attachments actually loaded. */
int  assr_font_mem_count(void);

#ifdef __cplusplus
}
#endif
#endif /* ASSR_H */
