/* ==========================================================================
 * bran_settings.c -- the BranPlayer Settings window + engine
 * (the v1.0.6 r31 UI REWRITE: the Direct2D settings surface)
 * --------------------------------------------------------------------------
 * Included by player_win32.c AFTER bran_d2d.c (the canvas it paints
 * through) and branpl_ui.c (the wizard painters + the mutual-exclusion
 * contract).  Four halves:
 *
 *   1. THE MODEL + JSON PERSISTENCE
 *      %LOCALAPPDATA%\BranPlayer\setting.json -- plain JSON, no comments,
 *      every key named exactly like the GUI row it backs.  Loaded once at
 *      boot (before the first font is created), written on Apply/Okay.
 *
 *   2. THE THEME ENGINE (bp_th / bp_th_for / bpfs)
 *      One deterministic color transform shared by the main painter, the
 *      video overlay, the deck, the wizard, the error dialogs, the window
 *      menu and this window.  "Light theme" is the field's own
 *      specification: "not completely white, but instead make
 *      BranPlayer's dark red theme a little bit whiter/lighter" -- the
 *      same design, the same red accent, the surfaces lifted.  High
 *      Contrast is a second pass over the same transform (text pushed to
 *      pure, borders strengthened).  Font Size is a global scale on every
 *      UI font height (bpfs) -- EXCEPT the title bar, which the field
 *      pinned as immune to every setting ("not the title bar, title bar
 *      shouldn't change, I will say this now so it applies to all
 *      settings in the future").
 *
 *   3. THE SETTINGS WINDOW (Ctrl+P / the title-bar gear)
 *      Drawn entirely through the bran_d2d canvas: real Direct2D shapes
 *      (rounded rects, ellipses, round-cap strokes, gradients) with GDI
 *      ClearType text on the target's interop DC, and a GDI AA fallback
 *      when D2D cannot start.  The layout: a 64px header, a pill sidebar
 *      with vector icons (a true cog, a palette, an Erlenmeyer flask),
 *      a scrollable content column of grouped rows, and a footer with
 *      Apply / Okay / Cancel.  Controls: stepped 1-15s sliders with tick
 *      marks, an animated accent switch, radio rows with a live "Aa"
 *      sample, and theme cards that are faithful miniatures of the real
 *      audio deck.  Full keyboard navigation everywhere.
 *
 *   4. THE MUTUAL EXCLUSION + THE POPUPS
 *      Settings and the .branpl wizard never coexist: opening one while
 *      the other is up flashes the open window (FlashWindowEx) + the
 *      native Windows background sound (MessageBeep) and refuses.  The
 *      Cancel-with-changes and X ("Save changes and exit?") confirms are
 *      accent-edged overlay windows drawn through the same canvas, with
 *      COMPLETE keyboard navigation (Tab/arrows/Enter/Esc + Y/N/C).
 * ========================================================================== */

/* ---- 1. THE MODEL --------------------------------------------------------- */

typedef struct {
    int near_l, near_r;       /* Near Seek seconds, 1..15 (default 3/3) */
    int far_l, far_r;         /* Far Seek seconds, 1..15 (default 10/10) */
    int key09;                /* 0-9 percentage seeking (default on) */
    int theme;                /* 0 Dark, 1 Light, 2 System Default */
    int fontsize;             /* 0 Large, 1 Medium, 2 Small, 3 Comically Small */
    int high_contrast;        /* default off */
    int displayfit;           /* default off (the v1.0.6 auto-arm becomes
                               * an explicit opt-in) */
    int discord_rpc;          /* (r35) Discord Rich Presence, default OFF
                               * (the Experimental toggle under DisplayFit:
                               * the client spawns/stops hot on Apply) */
} bp_set_t;

#define BPSET_THEME_DARK    0
#define BPSET_THEME_LIGHT   1
#define BPSET_THEME_SYSTEM  2
#define BPSET_FS_LARGE      0
#define BPSET_FS_MEDIUM     1
#define BPSET_FS_SMALL      2
#define BPSET_FS_COMICAL    3

static const int BPSET_FS_SCALES[4] = { 125, 100, 75, 20 };  /* percent */

static bp_set_t g_set;             /* LIVE: applied + persisted */
static bp_set_t g_set_edit;        /* the window's pending edits */

static void bp_set_defaults(bp_set_t *s) {
    memset(s, 0, sizeof *s);
    s->near_l = 3;  s->near_r = 3;
    s->far_l = 10;  s->far_r = 10;
    s->key09 = 1;
    s->theme = BPSET_THEME_SYSTEM;
    s->fontsize = BPSET_FS_MEDIUM;
    s->high_contrast = 0;
    s->displayfit = 0;
    s->discord_rpc = 0;
}

/* ---- the resolved theme state (read by every painter through bp_th) ------ */

static int    g_sys_light = -1;    /* the OS personalization: -1 unknown,
                                    * 0 dark, 1 light */
static int    g_theme_light = 0;   /* resolved ACTIVE theme (1 = light) */
static int    g_hc = 0;            /* high contrast active */
static double g_font_scale = 1.0;  /* resolved font scale */

/* the OS light/dark personalization (AppsUseLightTheme).  Read at boot and
 * on every WM_SETTINGCHANGE("ImmersiveColorSet") -- the System Default
 * theme is hot-swappable with the OS setting per the field spec. */
static int bp_sys_theme_light(void) {
    HKEY k;
    if (RegOpenKeyExW(HKEY_CURRENT_USER,
                      L"Software\\Microsoft\\Windows\\CurrentVersion\\"
                      L"Themes\\Personalize", 0, KEY_READ, &k)
        == ERROR_SUCCESS) {
        DWORD v = 1, t = 0, sz = sizeof v;
        LONG r = RegQueryValueExW(k, L"AppsUseLightTheme", NULL, &t,
                                  (LPBYTE)&v, &sz);
        RegCloseKey(k);
        if (r == ERROR_SUCCESS && t == REG_DWORD) return v ? 1 : 0;
    }
    return 0;    /* no personalization key: dark (BranPlayer's home) */
}

static void bp_sys_theme_refresh(void) {
    g_sys_light = bp_sys_theme_light();
}

/* recompute the resolved globals after any (setting | OS) change */
static void bp_set_recompute(void) {
    if (g_sys_light < 0) bp_sys_theme_refresh();
    g_theme_light = (g_set.theme == BPSET_THEME_LIGHT)
                    || (g_set.theme == BPSET_THEME_SYSTEM && g_sys_light);
    g_hc = g_set.high_contrast;
    int pct = BPSET_FS_SCALES[g_set.fontsize];
    g_font_scale = (double)pct / 100.0;
}

/* ---- 2. THE THEME ENGINE ---------------------------------------------------
 * bp_th_for(light, hc, c): the deterministic value-class transform.
 *   Dark + no HC : identity (the historical look, bit-exact).
 *   Light (r32): A REAL LIGHT THEME, not a wash.  The r31 build lifted
 *       every RGB a percentage toward white ("a little whiter"), which
 *       flattened the hierarchy into a pinkish fog and glared at 100%
 *       white.  The r32 mapping is a designed inversion:
 *         - neutral surfaces invert through fixed bands: the deep field
 *           becomes warm paper (~243,240,240 -- never pure white, "not
 *           a blinding light mode"), panels/cards sit a step LIGHTER
 *           than the field (the Windows-light hierarchy), hairlines and
 *           tracks land in the 170-220 gray band, text-class greys go
 *           INK (30,28,33);
 *         - pure whites (the knob, slider thumbs) stay white;
 *         - the accent family keeps its hue: bright accent reds map to
 *           a hair-deeper light-accent red (219,52,47) for contrast on
 *           paper, mid accent reds stay red, and the dark red
 *           faces/tints (hover steel, accent-tinted panels, the art
 *           gradient) become warm light-red tints (246,218,213) -- r34:
 *           the light accent is (190,28,27), the light paper a warm
 *           rose (243,230,227), the cards (251,243,241).
 *   High Contrast (r32): the REAL Windows high-contrast contract, not
 *       a "stronger lift": every low-saturation color collapses to the
 *       two-step palette -- pure background (black on the dark base,
 *       white on the light base) and pure text (white/black) -- so
 *       gradients flatten by construction (both their endpoints map
 *       to the same step) and only the accent hue survives.  This is
 *       the system's own HC Dark / HC White look, verbatim.
 * Everything funnels through here -- the main painter, the overlay, the
 * deck, the wizard, the dialogs, the window menu, this window -- so one
 * Apply repaints the whole application consistently. */

/* The light ramp's two anchor colours as literals, for the painters that
 * need them outside bp_th_for() (bp_txt_hi, bp_on_face, the GDI caption
 * outline): one definition, so they cannot drift apart from the ramp. */
static COLORREF bp_light_ink(void)   { return RGB(36, 24, 25); }
static COLORREF bp_light_paper(void) { return RGB(243, 230, 227); }
/* (r34) the accent-tinted surface colours, as literals for the painters
 * that compose a light-only surface (the main window's title-bar band).
 * bp_light_tint IS the ramp's selected / hover band below -- one
 * definition, so the band and the bar cannot drift apart. */
static COLORREF bp_light_tint(void)     { return RGB(246, 218, 213); }  /* selected / hover bands */
static COLORREF bp_light_bar_top(void)  { return RGB(248, 228, 224); }  /* the title bar wash, its top */
static COLORREF bp_light_bar_bot(void)  { return RGB(240, 206, 200); }  /* ... its bottom (1.20:1 on the paper) */
static COLORREF bp_light_bar_line(void) { return RGB(214, 160, 154); }  /* the bar's hairline: deep rose (1.53:1 on the band) */

static COLORREF bp_th_for(int light, int hc, COLORREF c) {
    int r = GetRValue(c), g = GetGValue(c), b = GetBValue(c);
    if (!light && !hc) return c;
    int mx = r > g ? (r > b ? r : b) : (g > b ? g : b);
    int mn = r < g ? (r < b ? r : b) : (g < b ? g : b);
    int sat = mx > 0 ? (mx - mn) * 100 / mx : 0;
    int lum = (r * 30 + g * 59 + b * 11) / 100;

    if (hc) {
        /* r33 HIGH CONTRAST: a real HC contract.  Three steps, no
         * gradients: the pure base (black on the dark base, white on the
         * light base), the pure text colour, and a CONTROL GREY for the
         * mid band (button faces, seek track, slider tracks, hover
         * states) so every interactive control keeps a visible shape
         * -- the r32 two-step swallowed them into the base.  Only the HOT
         * accent keeps its hue (max channel >= 140: the active/hot state
         * red); dim red surface tints and frames (lum 55..70) are
         * surfaces and take the three-step greys -- the r33 first cut kept
         * them by luminance and left the art frame a dim red on black. */
        if (sat >= 30 && r >= g + 20 && r >= b + 20 && mx >= 140)
            /* the hot accent.  Its pastel hover tint (255,107,100) is only
             * 2.8:1 on the HC-light base, so it folds into the accent. */
            return (g >= 73) ? RGB(229, 57, 53) : c;
        if (light)
            return lum >= 88 ? RGB(0, 0, 0)
                 : (lum >= 40 ? RGB(150, 150, 150) : RGB(255, 255, 255));
        return lum >= 88 ? RGB(255, 255, 255)
             : (lum >= 40 ? RGB(150, 150, 150) : RGB(0, 0, 0));
    }

    if (light) {
        /* r34 LIGHT: the r33 semantic ramp, re-tuned off WHITE and onto a
         * warm rose paper with a touch of the accent red in every
         * surface (the field order: "still a bit too
         * bright/white, it should have a little bit of
         * BranPlayer's accent color in there too").  r33's cards were
         * TRUE WHITE and its field a neutral (244,241,241) -- the two
         * moved to (251,243,241) / (243,230,227); the accent tint
         * (hover and selected bands) got enough red to read as a band
         * at all (r33's was 1.01:1 on its own paper; now 1.08:1 on
         * the paper, 1.21:1 on a card).  Text contrast (WCAG) -- ink
         * 14.1:1 / secondary 7.2 / tertiary 5.1 / accent 5.1 on the
         * paper, every role >= 4.7:1 on the tint and the cards, white
         * 6.2:1 on the accent (contrast34.py prints the table).
         * The roles are the r33 ones; only the values moved. */
        int red_family = (sat >= 30 && r >= g + 20 && r >= b + 20);
        if (red_family) {
            if (lum >= 55)
                return RGB(190, 28, 27);     /* the light accent red */
            return bp_light_tint();         /* the accent tint: selected / hover bands */
        }
        if (lum >= 253) return RGB(255, 255, 255);   /* the knob, the
                                                     * glyphs, the slider
                                                     * thumbs: true whites
                                                     * stay white */
        if (lum >= 185) return bp_light_ink();        /* ink */
        if (lum >= 140) return RGB(90, 70, 72);       /* secondary text */
        if (lum >= 100) return RGB(112, 92, 95);      /* tertiary text */
        if (lum >= 70)  return RGB(200, 172, 168);    /* borders */
        if (lum >= 40)  return RGB(229, 210, 206);    /* lines, tracks */
        if (lum >= 27)  return RGB(251, 243, 241);    /* cards */
        return bp_light_paper();                      /* the field */
    }
    return RGB(r, g, b);
}

/* the applied-theme transform (what every painter calls) */
static COLORREF bp_th(COLORREF c) {
    return bp_th_for(g_theme_light, g_hc, c);
}

/* (r32) the hover-text endpoint: the buttons' hover ramps end at WHITE
 * on the dark base, but on a LIGHT face a fading-to-white label
 * disappears -- the light theme's hover emphasizes with INK instead.
 * HC follows the same polarity. */
static COLORREF bp_txt_hi(void) {
    if (g_theme_light) return g_hc ? RGB(0, 0, 0) : bp_light_ink();
    return RGB(255, 255, 255);
}

/* (r33) a label that sits ON a themed button face.  HC's control grey is a
 * mid-band colour: the base-polarity label is only 2.96:1 on it, so in HC
 * the label takes the step that contrasts the THEMED face (black on the
 * grey, 7.1:1).  Outside HC the caller's own endpoint stands. */
static COLORREF bp_txt_on_face(COLORREF face, COLORREF rest) {
    if (!g_hc) return rest;
    COLORREF f = bp_th(face);
    int lum = (GetRValue(f) * 30 + GetGValue(f) * 59 + GetBValue(f) * 11) / 100;
    return lum >= 128 ? RGB(0, 0, 0) : RGB(255, 255, 255);
}

/* the font-scale helper: every UI font height goes through here (the
 * title bar's own fonts are the one exempt surface) */
static int bpfs(int px) {
    int v = (int)((double)px * g_font_scale + 0.5);
    return v < 1 ? 1 : v;
}

/* ---- the JSON persistence ---------------------------------------------------
 * %LOCALAPPDATA%\BranPlayer\setting.json -- normal JSON, no comments, the
 * keys named exactly like the GUI rows.  A hand-rolled scanner: the
 * schema is flat and fixed (nine keys), unknown keys are skipped (future
 * versions may add more), a malformed file keeps the defaults for
 * everything after the break. */

static void bp_settings_path_w(wchar_t *out, int cap) {
    wchar_t la[1024] = {0};
    if (!SUCCEEDED(SHGetFolderPathW(NULL, CSIDL_LOCAL_APPDATA,
                                    NULL, 0, la)) || !la[0]) {
        /* fallback: the env var (wine-friendly) */
        if (!GetEnvironmentVariableW(L"LOCALAPPDATA", la, 1024)) {
            _snwprintf(out, cap, L"setting.json");
            return;
        }
    }
    _snwprintf(out, cap, L"%s\\BranPlayer", la);
    CreateDirectoryW(out, NULL);
    _snwprintf(out, cap, L"%s\\BranPlayer\\setting.json", la);
}

/* --- the tiny scanner (in-place, zero allocation) --- */
typedef struct {
    const char *p;
    int         err;
} bp_js_t;

static void js_ws(bp_js_t *j) {
    while (*j->p == ' ' || *j->p == '\t' || *j->p == '\r'
           || *j->p == '\n')
        j->p++;
}
static int js_peek(bp_js_t *j) { js_ws(j); return (unsigned char)*j->p; }
static int js_eat(bp_js_t *j, char c) {
    if (js_peek(j) != (unsigned char)c) { j->err = 1; return 0; }
    j->p++;
    return 1;
}
/* read a JSON string into dst (escapes honored for \" \\ \n \t \uXXXX
 * basic); returns 1 ok */
static int js_string(bp_js_t *j, char *dst, int cap) {
    if (!js_eat(j, '"')) return 0;
    int o = 0;
    for (;;) {
        unsigned char c = (unsigned char)*j->p;
        if (!c) { j->err = 1; return 0; }
        if (c == '"') { j->p++; break; }
        if (c == '\\') {
            j->p++;
            unsigned char e = (unsigned char)*j->p;
            if (e == 'n') c = '\n';
            else if (e == 't') c = '\t';
            else if (e == 'r') c = '\r';
            else if (e == 'u') {
                /* \uXXXX: map the BMP code point to UTF-8 (keys/values
                 * here are ASCII; this exists so a stray escape cannot
                 * corrupt the parse) */
                unsigned cp = 0;
                j->p++;
                for (int i = 0; i < 4; i++) {
                    char h = j->p[i];
                    int d = (h >= '0' && h <= '9') ? h - '0'
                          : (h >= 'a' && h <= 'f') ? h - 'a' + 10
                          : (h >= 'A' && h <= 'F') ? h - 'A' + 10 : -1;
                    if (d < 0) { j->err = 1; return 0; }
                    cp = cp * 16 + (unsigned)d;
                }
                j->p += 3;   /* the loop's p++ closes the 4th */
                if (o < cap - 4) {
                    if (cp < 0x80) dst[o++] = (char)cp;
                    else if (cp < 0x800) {
                        dst[o++] = (char)(0xC0 | (cp >> 6));
                        dst[o++] = (char)(0x80 | (cp & 0x3F));
                    } else {
                        dst[o++] = (char)(0xE0 | (cp >> 12));
                        dst[o++] = (char)(0x80 | ((cp >> 6) & 0x3F));
                        dst[o++] = (char)(0x80 | (cp & 0x3F));
                    }
                }
                continue;
            }
            else c = e;
            j->p++;
        } else {
            j->p++;
        }
        if (o < cap - 1) dst[o++] = (char)c;
    }
    dst[o] = 0;
    return 1;
}
/* skip one value (string / number / true / false / null / nested {}) --
 * unknown keys must not break the rest of the file */
static void js_skip_value(bp_js_t *j) {
    int c = js_peek(j);
    if (c == '"') { char tmp[512]; js_string(j, tmp, sizeof tmp); }
    else if (c == '{' || c == '[') {
        int depth = 0;
        for (;;) {
            unsigned char ch = (unsigned char)*j->p;
            if (!ch) { j->err = 1; return; }
            if (ch == '{' || ch == '[') depth++;
            else if (ch == '}' || ch == ']') {
                depth--;
                if (depth == 0) { j->p++; return; }
            } else if (ch == '"') {
                char tmp[512];
                js_ws(j);
                js_string(j, tmp, sizeof tmp);
                continue;
            }
            j->p++;
        }
    } else {
        while (*j->p && *j->p != ',' && *j->p != '}' && *j->p != ']')
            j->p++;
    }
}
static int js_int(bp_js_t *j, int *out) {
    js_ws(j);
    int neg = 0;
    if (*j->p == '-') { neg = 1; j->p++; }
    if (*j->p < '0' || *j->p > '9') { j->err = 1; return 0; }
    long v = 0;
    while (*j->p >= '0' && *j->p <= '9')
        v = v * 10 + (*j->p++ - '0');
    if (*j->p == '.') {          /* tolerate a decimal: round, don't die */
        double f = (double)v, d = 0.1;
        j->p++;
        while (*j->p >= '0' && *j->p <= '9') {
            f += d * (*j->p++ - '0');
            d *= 0.1;
        }
        v = (long)(f + 0.5);
    }
    *out = neg ? (int)-v : (int)v;
    return 1;
}

static int bp_clamp_i(int v, int lo, int hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

/* the theme/fontsize string <-> id tables (the GUI labels verbatim) */
static const struct { const char *name; int id; } BPSET_THEMES[] = {
    { "Dark Theme", BPSET_THEME_DARK },
    { "Light Theme", BPSET_THEME_LIGHT },
    { "System Default", BPSET_THEME_SYSTEM },
};
static const struct { const char *name; int id; } BPSET_FONTS[] = {
    { "Large", BPSET_FS_LARGE },
    { "Medium", BPSET_FS_MEDIUM },
    { "Small", BPSET_FS_SMALL },
    { "Comically Small", BPSET_FS_COMICAL },
};

/* load into `s` (the live set).  Returns 1 when the file was read. */
static int bp_settings_load(bp_set_t *s) {
    bp_set_defaults(s);
    wchar_t wpath[1200];
    bp_settings_path_w(wpath, 1200);
    char path[1200];
    w16_to_u8(wpath, path, sizeof path);
    FILE *f = fopen(path, "rb");
    if (!f) return 0;
    char buf[8192];
    size_t n = fread(buf, 1, sizeof buf - 1, f);
    fclose(f);
    buf[n] = 0;
    bp_js_t j = { buf, 0 };
    if (!js_eat(&j, '{')) return 0;
    if (js_peek(&j) == '}') { j.p++; return 1; }
    for (;;) {
        char key[128];
        if (!js_string(&j, key, sizeof key)) return 0;
        if (!js_eat(&j, ':')) return 0;
        int v = 0;
        if (!strcmp(key, "Near Seek Left")) {
            if (!js_int(&j, &v)) return 0;
            s->near_l = bp_clamp_i(v, 1, 15);
        } else if (!strcmp(key, "Near Seek Right")) {
            if (!js_int(&j, &v)) return 0;
            s->near_r = bp_clamp_i(v, 1, 15);
        } else if (!strcmp(key, "Far Seek Left")) {
            if (!js_int(&j, &v)) return 0;
            s->far_l = bp_clamp_i(v, 1, 15);
        } else if (!strcmp(key, "Far Seek Right")) {
            if (!js_int(&j, &v)) return 0;
            s->far_r = bp_clamp_i(v, 1, 15);
        } else if (!strcmp(key, "0-9 Key Seeking")) {
            if (js_peek(&j) == 't') {
                j.p += strncmp(j.p, "true", 4) == 0 ? 4 : 0;
                s->key09 = 1;
            } else if (js_peek(&j) == 'f') {
                j.p += strncmp(j.p, "false", 5) == 0 ? 5 : 0;
                s->key09 = 0;
            } else if (!js_int(&j, &v)) return 0;
            else s->key09 = v ? 1 : 0;
        } else if (!strcmp(key, "High Contrast")) {
            if (js_peek(&j) == 't') {
                j.p += strncmp(j.p, "true", 4) == 0 ? 4 : 0;
                s->high_contrast = 1;
            } else if (js_peek(&j) == 'f') {
                j.p += strncmp(j.p, "false", 5) == 0 ? 5 : 0;
                s->high_contrast = 0;
            } else if (!js_int(&j, &v)) return 0;
            else s->high_contrast = v ? 1 : 0;
        } else if (!strcmp(key, "DisplayFit")) {
            if (js_peek(&j) == 't') {
                j.p += strncmp(j.p, "true", 4) == 0 ? 4 : 0;
                s->displayfit = 1;
            } else if (js_peek(&j) == 'f') {
                j.p += strncmp(j.p, "false", 5) == 0 ? 5 : 0;
                s->displayfit = 0;
            } else if (!js_int(&j, &v)) return 0;
            else s->displayfit = v ? 1 : 0;
        } else if (!strcmp(key, "Discord Rich Presence (RPC)")) {
            /* (r35) the same tolerant bool shape as the other toggles */
            if (js_peek(&j) == 't') {
                j.p += strncmp(j.p, "true", 4) == 0 ? 4 : 0;
                s->discord_rpc = 1;
            } else if (js_peek(&j) == 'f') {
                j.p += strncmp(j.p, "false", 5) == 0 ? 5 : 0;
                s->discord_rpc = 0;
            } else if (!js_int(&j, &v)) return 0;
            else s->discord_rpc = v ? 1 : 0;
        } else if (!strcmp(key, "Theme")) {
            char sv[64];
            if (!js_string(&j, sv, sizeof sv)) return 0;
            s->theme = BPSET_THEME_SYSTEM;
            for (unsigned i = 0; i < 3; i++)
                if (!strcmp(sv, BPSET_THEMES[i].name))
                    s->theme = BPSET_THEMES[i].id;
        } else if (!strcmp(key, "Font Size")) {
            char sv[64];
            if (!js_string(&j, sv, sizeof sv)) return 0;
            s->fontsize = BPSET_FS_MEDIUM;
            for (unsigned i = 0; i < 4; i++)
                if (!strcmp(sv, BPSET_FONTS[i].name))
                    s->fontsize = BPSET_FONTS[i].id;
        } else {
            js_skip_value(&j);      /* unknown key: skip, keep parsing */
        }
        if (j.err) return 0;
        int c = js_peek(&j);
        if (c == ',') { j.p++; continue; }
        if (c == '}') { j.p++; break; }
        j.err = 1;
        return 0;
    }
    return 1;
}

/* write the live set.  Atomic: setting.json.tmp then
 * MoveFileExW(REPLACE_EXISTING) so a crash mid-write never leaves a
 * truncated file behind. */
static int bp_settings_save(const bp_set_t *s) {
    wchar_t wpath[1200], wtmp[1200];
    bp_settings_path_w(wpath, 1200);
    _snwprintf(wtmp, 1200, L"%s.tmp", wpath);
    FILE *f = _wfopen(wtmp, L"wb");
    if (!f) return 0;
    const char *theme = "?", *fs = "?";
    for (unsigned i = 0; i < 3; i++)
        if (BPSET_THEMES[i].id == s->theme) theme = BPSET_THEMES[i].name;
    for (unsigned i = 0; i < 4; i++)
        if (BPSET_FONTS[i].id == s->fontsize) fs = BPSET_FONTS[i].name;
    fprintf(f, "{\n");
    fprintf(f, "  \"Near Seek Left\": %d,\n", s->near_l);
    fprintf(f, "  \"Near Seek Right\": %d,\n", s->near_r);
    fprintf(f, "  \"Far Seek Left\": %d,\n", s->far_l);
    fprintf(f, "  \"Far Seek Right\": %d,\n", s->far_r);
    fprintf(f, "  \"0-9 Key Seeking\": %s,\n", s->key09 ? "true" : "false");
    fprintf(f, "  \"Theme\": \"%s\",\n", theme);
    fprintf(f, "  \"Font Size\": \"%s\",\n", fs);
    fprintf(f, "  \"High Contrast\": %s,\n",
            s->high_contrast ? "true" : "false");
    fprintf(f, "  \"DisplayFit\": %s,\n", s->displayfit ? "true" : "false");
    fprintf(f, "  \"Discord Rich Presence (RPC)\": %s\n",
            s->discord_rpc ? "true" : "false");
    fprintf(f, "}\n");
    fclose(f);
    if (!MoveFileExW(wtmp, wpath, MOVEFILE_REPLACE_EXISTING)) {
        _wremove(wtmp);
        return 0;
    }
    return 1;
}

/* the boot-time load (before any font exists) */
static void bp_settings_boot(void) {
    int had = bp_settings_load(&g_set);
    bp_set_recompute();
    stat_emit("settings: boot (file=%s theme=%s%s font=%d%% hc=%d "
              "dfit=%d near=%d/%d far=%d/%d key09=%d rpc=%d)",
              had ? "read" : "absent-defaults",
              g_set.theme == BPSET_THEME_DARK ? "dark"
              : g_set.theme == BPSET_THEME_LIGHT ? "light" : "system",
              g_theme_light ? "(resolves light)" : "(resolves dark)",
              (int)(g_font_scale * 100), g_hc, g_set.displayfit,
              g_set.near_l, g_set.near_r, g_set.far_l, g_set.far_r,
              g_set.key09, g_set.discord_rpc);
}

/* ---- the APPLY pipeline -----------------------------------------------------
 * One diff point: what changed vs the live set, applied hot, then saved.
 *  - seek distances + the 0-9 gate: read live at keypress time (nothing
 *    to do here)
 *  - theme / high contrast: recompute + drop the cached background
 *    canvas (its pixels are theme-baked) + repaint everything
 *  - font size: recompute + recreate the UI fonts (main deck + window
 *    menu) + repaint; the wizard/settings recreate theirs on open
 *  - DisplayFit: when a video is live, reload the SAME file at the new
 *    fold posture and land back at the same position (the honest
 *    mid-video hot swap: the decoder geometry is a session property,
 *    and a position-preserving reload is the one path that never
 *    touches a live decoder mid-body -- the r29 teardown rules). */

/* player-side hooks (defined later in the TU) */
static void bp_ui_fonts_recreate(void);     /* the deck + wmenu fonts */
static void bp_canvas_theme_drop(void);     /* the bg canvas + caches */
static void SeekCommit(int new_pos);        /* the seek commit path  */
static int  VideoSnapSeek(int req_pos);     /* its target solver     */
static void bp_rpc_enable(int on);  /* (r35) the Discord client's hot
                                      * lifecycle -- defined in bran_rpc.c
                                      * (included AFTER this file) */

/* the pending position restore: set by the reload, consumed by the
 * session-ready sites (the audio apply + the inline video open) so the
 * seek fires exactly once, after the session is really live. */
static int64_t g_bp_pending_seek_ms = -1;

/* forward declarations: the window's own font set + the confirm
 * popups live far below -- the Apply pipeline and the OS-theme
 * handler both reference them.  (r32: this block moved AHEAD of the
 * apply pipeline -- the first cut declared it after the callers and
 * gcc bound them as implicit-int.) */
static void bps_fonts_recreate(void);
static HWND g_bps_pop_hwnd;
static int  bps_pop_up(void);
static void bps_pop_create(int kind);

static int bps_set_equal(const bp_set_t *a, const bp_set_t *b) {
    return !memcmp(a, b, sizeof *a);
}

static void bp_settings_apply(const bp_set_t *ns) {
    bp_set_t old = g_set;
    int theme_chg = (old.theme != ns->theme)
                    || (old.high_contrast != ns->high_contrast);
    int font_chg = (old.fontsize != ns->fontsize);
    int dfit_chg = (old.displayfit != ns->displayfit);
    int rpc_chg  = (old.discord_rpc != ns->discord_rpc);

    g_set = *ns;
    bp_set_recompute();
    bp_settings_save(&g_set);
    stat_emit("settings: APPLIED%s (near=%d/%d far=%d/%d key09=%d "
              "theme=%d font=%d hc=%d dfit=%d rpc=%d)",
              bps_set_equal(&old, ns) ? " (no-op)" : "",
              g_set.near_l, g_set.near_r, g_set.far_l, g_set.far_r,
              g_set.key09, g_set.theme, g_set.fontsize, g_set.high_contrast,
              g_set.displayfit, g_set.discord_rpc);

    if (theme_chg) {
        bp_canvas_theme_drop();
        if (g_app.hwnd_main) InvalidateRect(g_app.hwnd_main, NULL, FALSE);
        /* (r32) every open themed surface repaints with the new
         * transform: the settings window itself, its confirm popup and
         * the wizard (all live in this TU). */
        if (g_bps_hwnd && IsWindow(g_bps_hwnd))
            InvalidateRect(g_bps_hwnd, NULL, FALSE);
        if (g_bps_pop_hwnd && IsWindow(g_bps_pop_hwnd))
            InvalidateRect(g_bps_pop_hwnd, NULL, FALSE);
        if (g_bpw_hwnd && IsWindow(g_bpw_hwnd))
            InvalidateRect(g_bpw_hwnd, NULL, FALSE);
        stat_emit("settings: theme now %s (hc=%d)",
                  g_theme_light ? "LIGHT" : "DARK", g_hc);
    }
    if (font_chg) {
        bp_ui_fonts_recreate();
        /* (r32) the SETTINGS WINDOW's own fonts ride the same hot swap
         * ("the text setting isn't hot swappable on the settings UI").
         * The fonts are recreated in place while the window is up; the
         * next paint measures with the new sizes. */
        bps_fonts_recreate();
        if (g_app.hwnd_main) InvalidateRect(g_app.hwnd_main, NULL, FALSE);
        if (g_bps_hwnd && IsWindow(g_bps_hwnd))
            InvalidateRect(g_bps_hwnd, NULL, FALSE);
        stat_emit("settings: font scale now %d%% (settings UI hot-swapped)",
                  (int)(g_font_scale * 100));
    }
    if (dfit_chg && g_app.type == MEDIA_MP4
        && g_app.video_track && g_app.video_width > 0) {
        /* position-preserving reload at the new fold posture */
        char path[MAX_PATH];
        snprintf(path, sizeof path, "%s",
                 g_load_result.path[0] ? g_load_result.path : "");
        int64_t pos_ms = 0;
        if (g_app.audio_sample_rate > 0) {
            int64_t pos = g_app.playback_sample;
            if (pos < 0) pos = 0;
            pos_ms = pos * 1000 / g_app.audio_sample_rate;
        }
        if (path[0]) {
            g_bp_pending_seek_ms = pos_ms;
            stat_emit("settings: DisplayFit %s -> reload at %lld.%03llds",
                      g_set.displayfit ? "ON" : "OFF",
                      (long long)(pos_ms / 1000),
                      (long long)(pos_ms % 1000));
            OpenMediaFile(path);
        }
    } else if (dfit_chg) {
        stat_emit("settings: DisplayFit %s (no live video: applied at "
                  "next open)", g_set.displayfit ? "ON" : "OFF");
    }
    if (rpc_chg) {
        /* (r35) the Discord client is a first-class hot-swap citizen:
         * ON spawns the thread + samples the live state (a running
         * track appears on the profile with no reopen, no restart);
         * OFF clears the presence ON DISCORD first, then stops the
         * thread.  Idempotent both ways. */
        bp_rpc_enable(g_set.discord_rpc);
        stat_emit("settings: Discord Rich Presence %s (hot)",
                  g_set.discord_rpc ? "ON" : "OFF");
    }
}

/* the pending-seek consumer (called by both session-ready sites) */
static void bp_pending_seek_fire(void) {
    if (g_bp_pending_seek_ms < 0) return;
    int64_t ms = g_bp_pending_seek_ms;
    g_bp_pending_seek_ms = -1;
    if (g_app.audio_sample_rate > 0) {
        int64_t smp = ms * g_app.audio_sample_rate / 1000;
        int64_t tot = g_app.total_samples > 0
                      ? g_app.total_samples : g_app.audio_sample_count;
        if (tot > 0 && smp >= tot) smp = tot > 4 ? tot - 4 : 0;
        SeekCommit(VideoSnapSeek((int)smp));
        stat_emit("settings: reload seek fired at %lldms", (long long)ms);
    }
}

/* ==========================================================================
 * 3. THE SETTINGS WINDOW
 * ==========================================================================
 * The v1.0.6 r31 UI: every surface is drawn through the bran_d2d canvas
 * (Direct2D shapes + GDI ClearType text), laid out on an 8-point grid,
 * with the brand red as the only accent.
 *
 *   +--------------------------------------------------------------+
 *   | Settings                                              (bar)  |
 *   |--------------------------------------------------------------|
 *   |  [gear] General      |  Seeking                            |
 *   |  [palette] Appearance|  Control how far BranPlayer seeks... |
 *   |  [flask] Experimental|  Near Seek                          |
 *   |                      |   Left Seek    o-------- 3s        |
 *   |                      |   Right Seek   ---o----- 3s        |
 *   |                      |  ...                               |
 *   |--------------------------------------------------------------|
 *   |                                  [ Apply ] [ Okay ] [Cancel]|
 *   +--------------------------------------------------------------+
 *
 * THE CONTROLS
 *   - The stepped slider: a 6px rounded track with the filled head in
 *     the accent, 15 tick marks under it (the 8s landmark taller), and a
 *     white thumb centered on its tick.  The live value rides the label
 *     row in the accent color.
 *   - The switch: a 46x26 pill.  Off = a slate track with an inset rim;
 *     on = an accent gradient.  The knob is a 20px white disc with a
 *     soft shadow that EASES between the two ends (a 15ms timer drives
 *     the animation; it stops when the knob settles).
 *   - The theme cards: three faithful miniatures of the real audio deck
 *     (the same art gradient, note geometry, seekbar and transport the
 *     player paints), one per theme, drawn in that theme's own colors.
 *   - The radio rows: a ring + accent dot, the label, and a live "Aa"
 *     sample at the size the row selects.
 * ========================================================================== */

#define BPS_W 880
#define BPS_H 700
#define BPS_CLASS  L"BranPlayerSW"
#define BPSX_CLASS L"BranPlayerSWX"    /* the confirm overlay popups */

/* forward declarations: the confirm popups live below the window proc */
static void bps_fonts_recreate(void);   /* (declared above the apply
                                         * pipeline as well) */

/* dirty = the pending edits differ from the live set */
static int bps_dirty(void) {
    return !bps_set_equal(&g_set, &g_set_edit);
}

/* the geometry grid */
#define BPS_HEAD_H     60
#define BPS_SB_X       16
#define BPS_SB_W       196
#define BPS_SB_TOP     84
#define BPS_SB_ITEM_H  48
#define BPS_SB_GAP     8
#define BPS_CT_X       240
#define BPS_CT_W       604
#define BPS_CT_TOP     84
#define BPS_FOOT_H     76

/* the window state */
static HWND g_bps_hwnd;
static int  g_bps_section;          /* 0 General, 1 Appearance, 2 Experimental */
static int  g_bps_focus;            /* -1 sidebar; 0..row; 900 Apply,
                                     * 901 Okay, 902 Cancel */
static int  g_bps_scroll;
static int  g_bps_wheel_acc;
static int  g_bps_drag;             /* 0 none, 1 slider, 2 scrollbar thumb */
static int  g_bps_drag_which;       /* the slider idx while dragging */
static int  g_bps_drag_row;         /* the row idx while dragging */
static int  g_bps_pill_hover = -1;
static int  g_bps_row_hover = -1;   /* the interactive row under the mouse */
static int  g_bps_card_hover = -1;  /* the theme cards */
static int  g_bps_btn_hover[3];     /* 0 Apply, 1 Okay, 2 Cancel */
static int  g_bps_sb_hover;
static float g_bps_glow[3];         /* the eased button glow */
static int   g_bps_glow_on;
static float g_bps_knob[8];         /* the eased switch knobs (0..1) */
static int   g_bps_anim;            /* any knob still moving */

/* the fonts (created per open, bpfs-scaled) */
static HFONT g_bps_f_h1, g_bps_f_h2, g_bps_f_body, g_bps_f_btn,
             g_bps_f_small, g_bps_f_bold;

/* the canvas */
static swc_t g_bps_canvas;

/* hit rects (published by the painter, consumed by the input handlers) */
static RECT g_bps_pill_r[3];
static RECT g_bps_row_r[10];        /* the section's interactive rows */
static int  g_bps_row_map[10];      /* row idx -> item idx */
static int  g_bps_rows;
static RECT g_bps_btn_r[3];         /* Apply, Okay, Cancel */
static RECT g_bps_sb_r;             /* the scrollbar thumb */
static int  g_bps_sb_vis;           /* scrollbar visible this section */
static RECT g_bps_card_r[3];        /* the theme cards */
static RECT g_bps_switch_r[4];      /* key09, hc, dfit, rpc (r35) */

/* ---- the content layout -----------------------------------------------------
 * A flat item list per section, computed by bps_layout() so the painter,
 * the input handlers and the scroll clamp all agree on ONE geometry. */
#define BPSI_HEAD   1
#define BPSI_DESC   2
#define BPSI_GROUP  3
#define BPSI_SLIDER 4
#define BPSI_TOGGLE 5
#define BPSI_RADIO  6
#define BPSI_CARDS  7
#define BPSI_GAP    8

typedef struct {
    int y, h;
    int kind;
    int a;                 /* slider: 0 near_l 1 near_r 2 far_l 3 far_r;
                            * toggle: 0 key09 1 hc 2 dfit; radio: fontsize */
    const wchar_t *text;   /* heading / group / toggle label / slider label */
    const wchar_t *desc;   /* the toggle's sub-line */
} bps_item_t;

static bps_item_t g_bps_items[32];
static int g_bps_nitems;

static int bps_content_h(void) {
    if (!g_bps_nitems) return 0;
    int e = 0;
    for (int i = 0; i < g_bps_nitems; i++) {
        int y2 = g_bps_items[i].y + g_bps_items[i].h;
        if (y2 > e) e = y2;
    }
    return e + 16;
}

static void bps_layout(int sec) {
    g_bps_nitems = 0;
    bps_item_t *B;
    #define BPS_ADD(...) (B = &g_bps_items[g_bps_nitems++], \
                          (void)(*B = __VA_ARGS__))
    if (sec == 0) {
        BPS_ADD((bps_item_t){ 0, 28, BPSI_HEAD, 0, L"Seeking", NULL });
        BPS_ADD((bps_item_t){ 28, 18, BPSI_DESC, 0,
                    L"How far a single key press moves the playhead.", NULL });
        BPS_ADD((bps_item_t){ 50, 12, BPSI_GAP, 0, NULL, NULL });
        BPS_ADD((bps_item_t){ 62, 22, BPSI_GROUP, 0, L"Near Seek", NULL });
        BPS_ADD((bps_item_t){ 84, 54, BPSI_SLIDER, 0, L"Left Seek", NULL });
        BPS_ADD((bps_item_t){ 138, 54, BPSI_SLIDER, 1, L"Right Seek", NULL });
        BPS_ADD((bps_item_t){ 196, 12, BPSI_GAP, 0, NULL, NULL });
        BPS_ADD((bps_item_t){ 208, 22, BPSI_GROUP, 0, L"Far Seek", NULL });
        BPS_ADD((bps_item_t){ 230, 54, BPSI_SLIDER, 2, L"Left Seek", NULL });
        BPS_ADD((bps_item_t){ 284, 54, BPSI_SLIDER, 3, L"Right Seek", NULL });
        BPS_ADD((bps_item_t){ 342, 12, BPSI_GAP, 0, NULL, NULL });
        BPS_ADD((bps_item_t){ 354, 22, BPSI_GROUP, 0, L"Keyboard", NULL });
        BPS_ADD((bps_item_t){ 376, 58, BPSI_TOGGLE, 0, L"0-9 Key Seeking",
                    L"Jump to a percentage of the track with the number keys." });
    } else if (sec == 1) {
        BPS_ADD((bps_item_t){ 0, 28, BPSI_HEAD, 0, L"Theme", NULL });
        BPS_ADD((bps_item_t){ 28, 18, BPSI_DESC, 0,
                    L"Choose what BranPlayer looks like.", NULL });
        BPS_ADD((bps_item_t){ 52, 180, BPSI_CARDS, 0, NULL, NULL });
        BPS_ADD((bps_item_t){ 240, 28, BPSI_HEAD, 0, L"Font Size", NULL });
        BPS_ADD((bps_item_t){ 268, 18, BPSI_DESC, 0,
                    L"Choose how large text appears on BranPlayer.", NULL });
        BPS_ADD((bps_item_t){ 294, 38, BPSI_RADIO, 0, L"Large", NULL });
        BPS_ADD((bps_item_t){ 332, 38, BPSI_RADIO, 1, L"Medium", NULL });
        BPS_ADD((bps_item_t){ 370, 38, BPSI_RADIO, 2, L"Small", NULL });
        BPS_ADD((bps_item_t){ 408, 38, BPSI_RADIO, 3, L"Comically Small", NULL });
        BPS_ADD((bps_item_t){ 446, 28, BPSI_HEAD, 0, L"High Contrast", NULL });
        BPS_ADD((bps_item_t){ 472, 18, BPSI_DESC, 0,
                    L"Make text, buttons and controls easier to see.", NULL });
        BPS_ADD((bps_item_t){ 496, 56, BPSI_TOGGLE, 1, L"High Contrast", NULL });
    } else {
        BPS_ADD((bps_item_t){ 0, 30, BPSI_HEAD, 0, L"DisplayFit", NULL });
        BPS_ADD((bps_item_t){ 30, 40, BPSI_DESC, 0,
                    L"Decode higher-resolution videos to match your monitor. "
                    L"Improves performance on 4K files.", NULL });
        BPS_ADD((bps_item_t){ 84, 64, BPSI_TOGGLE, 2, L"DisplayFit", NULL });
        /* (r35) the field's spec: the RPC toggle UNDER DisplayFit, its
         * exact heading + description, default OFF */
        BPS_ADD((bps_item_t){ 148, 12, BPSI_GAP, 0, NULL, NULL });
        BPS_ADD((bps_item_t){ 160, 30, BPSI_HEAD, 0,
                    L"Discord Rich Presence (RPC)", NULL });
        BPS_ADD((bps_item_t){ 190, 40, BPSI_DESC, 0,
                    L"What you watch and listen to on BranPlayer will "
                    L"appear on your Discord profile.", NULL });
        BPS_ADD((bps_item_t){ 230, 64, BPSI_TOGGLE, 3,
                    L"Discord Rich Presence (RPC)", NULL });
    }
    #undef BPS_ADD
    (void)B;
    /* the interactive-row table (the keyboard focus ring's stops) */
    g_bps_rows = 0;
    for (int i = 0; i < g_bps_nitems; i++) {
        int k = g_bps_items[i].kind;
        if (k == BPSI_SLIDER || k == BPSI_TOGGLE || k == BPSI_RADIO
            || k == BPSI_CARDS) {
            if (g_bps_rows < 10) {
                g_bps_row_map[g_bps_rows] = i;
                g_bps_rows++;
            }
        }
    }
}

/* the slider binding: item.a -> which value of g_set_edit */
static int *bps_slider_val(int which) {
    switch (which) {
    case 0: return &g_set_edit.near_l;
    case 1: return &g_set_edit.near_r;
    case 2: return &g_set_edit.far_l;
    default: return &g_set_edit.far_r;
    }
}
static int *bps_toggle_val(int which) {
    switch (which) {
    case 0: return &g_set_edit.key09;
    case 1: return &g_set_edit.high_contrast;
    case 2: return &g_set_edit.displayfit;
    default: return &g_set_edit.discord_rpc;   /* (r35) toggle 3 */
    }
}

/* ---- the palette (every color runs through bp_th) ---------------------- */
#define BPC(c) bp_th(c)
static COLORREF bpc_field(void)   { return BPC(RGB(24, 24, 28)); }
static COLORREF bpc_panel(void)   { return BPC(RGB(32, 32, 39)); }
static COLORREF bpc_panel_hi(void){ return BPC(RGB(42, 42, 51)); }
static COLORREF bpc_line(void)    { return BPC(RGB(56, 56, 66)); }
static COLORREF bpc_text(void)    { return BPC(RGB(238, 238, 244)); }
static COLORREF bpc_dim(void)     { return BPC(RGB(152, 152, 165)); }
static COLORREF bpc_dim2(void)    { return BPC(RGB(118, 118, 130)); }
static COLORREF bpc_accent(void)  { return BPC(RGB(229, 57, 53)); }
static COLORREF bpc_accent_hi(void){ return BPC(RGB(255, 107, 100)); }
static COLORREF bpc_track(void)   { return BPC(RGB(58, 58, 70)); }

/* ---- the animation timer ------------------------------------------------ */
static void bps_anim_step(void) {
    g_bps_anim = 0;
    for (int i = 0; i < 8; i++) {
        /* the target: the switch's live state (0/1) -- all FOUR toggles
         * (r35: the "i < 3" cap left the RPC knob unanimated) */
        int t = 0;
        if (i < 4) t = *bps_toggle_val(i) ? 1 : 0;
        float g = g_bps_knob[i];
        g += ((float)t - g) * 0.22f;
        if ((t == 1 && g > 0.995f) || (t == 0 && g < 0.005f)) g = (float)t;
        else g_bps_anim = 1;
        g_bps_knob[i] = g;
    }
    g_bps_glow_on = 0;
    for (int i = 0; i < 3; i++) {
        float t = (float)g_bps_btn_hover[i];
        float g = g_bps_glow[i];
        g += (t - g) * 0.28f;
        if ((t == 1 && g > 0.996f) || (t == 0 && g < 0.004f)) g = t;
        else g_bps_glow_on = 1;
        g_bps_glow[i] = g;
    }
}

/* ---- the painter -------------------------------------------------------- */

/* a section pill in the sidebar */
static void bps_draw_pill(swc_t *c, int i, RECT r, int active, int hover,
                          int focused) {
    float x = (float)r.left, y = (float)r.top;
    float w = (float)(r.right - r.left), h = (float)(r.bottom - r.top);
    if (active) {
        /* the accent-tinted active pill + a 3px accent bar on its left
         * edge (the "you are here" marker) */
        swc_grad_v(c, x, y, w, h, BPC(RGB(78, 34, 32)), BPC(RGB(58, 24, 24)));
        swc_round(c, x, y + 10, 3, h - 20, 1.5f, bpc_accent(), 1.0f);
    } else if (hover) {
        swc_round(c, x, y, w, h, 10, bpc_panel(), 1.0f);
    }
    if (focused) {
        swc_round_stroke(c, x + 0.5f, y + 0.5f, w - 1, h - 1, 10,
                         bpc_accent(), 1.5f);
    }
    int icx = (int)(x + 26), icy = (int)(y + h / 2);
    COLORREF ic = active ? bpc_accent_hi()
                         : (hover ? bpc_text() : bpc_dim());
    if (getenv("BRAN_STG_NOICONS")) { /* debug: skip the icons */ }
    else if (i == 0)      swc_icon_gear(c, (float)icx, (float)icy, 8.6f, ic, 1.7f);
    else if (i == 1) swc_icon_palette(c, (float)icx, (float)icy, 8.6f, ic, 1.7f);
    else             swc_icon_flask(c, (float)icx, (float)icy, 8.6f, ic, 1.7f);
    const wchar_t *lab = i == 0 ? L"General"
                        : i == 1 ? L"Appearance" : L"Experimental";
    swc_text(c, (int)(x + 48), icy, lab, g_bps_f_h2,
             active ? bpc_text() : (hover ? bpc_text() : bpc_dim()),
             0, 1);
}

/* the stepped slider */
static void bps_draw_slider(swc_t *c, int item, int y, int focused,
                            int hover) {
    bps_item_t *it = &g_bps_items[item];
    int *pv = bps_slider_val(it->a);
    int v = *pv;
    int x0 = BPS_CT_X, x1 = BPS_CT_X + BPS_CT_W;
    int ly = BPS_CT_TOP + y - g_bps_scroll;
    /* the label row */
    swc_text(c, x0, ly + 12, it->text, g_bps_f_body, bpc_text(), 0, 1);
    wchar_t val[16];
    _snwprintf(val, 16, L"%d s", v);
    swc_text(c, x1, ly + 12, val, g_bps_f_bold,
             focused || hover ? bpc_accent_hi() : bpc_accent(), 2, 1);
    /* the track */
    int ty = ly + 30;
    int th = 6;
    int inset = 9;                       /* the thumb's radius */
    swc_round(c, (float)x0, (float)ty, (float)(x1 - x0), (float)th,
              (float)(th / 2), bpc_track(), 1.0f);
    /* the filled head */
    int tx = x0 + inset + (int)((float)(v - 1) * (float)(x1 - x0 - inset * 2)
                                / 14.0f + 0.5f);
    swc_round(c, (float)x0, (float)ty, (float)(tx - x0), (float)th,
              (float)(th / 2), bpc_accent(), 1.0f);
    /* the 15 ticks (the 8s landmark taller) */
    for (int s = 1; s <= 15; s++) {
        int sx = x0 + inset
               + (int)((float)(s - 1) * (float)(x1 - x0 - inset * 2)
                       / 14.0f + 0.5f);
        int th2 = (s == 8) ? 9 : 5;
        swc_line(c, (float)sx, (float)(ty + th + 5),
                 (float)sx, (float)(ty + th + 5 + th2), 1.5f,
                 (s <= v) ? bpc_accent() : bpc_line());
    }
    /* the thumb: a white disc with a soft shadow, centered on its tick */
    swc_shadow(c, (float)(tx - 9), (float)(ty + th / 2 - 9), 18.0f, 18.0f,
               9.0f, 3.0f, RGB(0, 0, 0), 0.45f);
    swc_circle(c, (float)tx, (float)(ty + th / 2), 8.0f,
               BPC(RGB(255, 255, 255)));
    if (focused) {
        swc_ring(c, (float)tx, (float)(ty + th / 2), 11.0f, 2.0f,
                 bpc_accent());
    }
    /* the drag affordance */
    if (hover && !focused) {
        swc_ring(c, (float)tx, (float)(ty + th / 2), 10.5f, 1.5f,
                 bpc_accent_hi());
    }
    g_bps_switch_r[0] = g_bps_switch_r[0];   /* keep the compiler quiet */
}

/* the switch */
static void bps_draw_switch(swc_t *c, int which, RECT r, int focused,
                            int hover) {
    int on = *bps_toggle_val(which);
    float x = (float)r.left, y = (float)r.top;
    float w = (float)(r.right - r.left), h = (float)(r.bottom - r.top);
    float k = g_bps_knob[which];
    /* the track.  ON = the accent gradient through swc_grad_round -- the
     * ROUNDED gradient (the r31 build painted a plain square-cornered
     * rectangle in both lanes, so the red ran past the pill's rounded
     * silhouette: "the red on the switch overlaps and leaks to the
     * outside").  OFF = the slate track with its inset rim. */
    if (on) {
        if (g_hc) {
            /* HC: a FLAT accent pill -- the system's high-contrast
             * contract has no gradients (the r31 HC kept the red
             * gradient and read as "dark mode plus") */
            swc_round(c, x, y, w, h, h / 2, bpc_accent(), 1.0f);
        } else {
            swc_grad_round(c, x, y, w, h, h / 2,
                           BPC(RGB(240, 76, 68)), BPC(RGB(198, 40, 40)));
        }
    } else {
        swc_round(c, x, y, w, h, h / 2, BPC(RGB(52, 52, 62)), 1.0f);
        /* the inset rim that gives the off state its depth */
        swc_round_stroke(c, x + 0.5f, y + 0.5f, w - 1, h - 1, h / 2,
                         BPC(RGB(72, 72, 84)), 1.0f);
    }
    /* (r32) HC: the pill always carries a pure outline -- the classic
     * high-contrast control box (the flat HC palette otherwise merges
     * the off track into the field). */
    if (g_hc)
        swc_round_stroke(c, x + 0.5f, y + 0.5f, w - 1, h - 1, h / 2,
                         bp_txt_hi(), 1.5f);
    /* the knob: a white disc that eases between the ends */
    float kd = h - 8.0f;
    float kx = x + 4.0f + k * (w - 8.0f - kd);
    swc_shadow(c, kx, y + 4.0f, kd, kd, kd / 2, 2.5f, RGB(0, 0, 0), 0.40f);
    swc_circle(c, kx + kd / 2, y + 4.0f + kd / 2, kd / 2,
               BPC(RGB(255, 255, 255)));
    /* (r32) THE FOCUS RING: a THIN ring in the TEXT polarity (white on
     * the dark base, ink on light, pure in HC), 3px OUTSIDE the pill so
     * it reads as a focus indicator -- never as red leaking from the
     * red pill.  The r31 ring was a fat ACCENT capsule hugging the
     * accent fill, which read exactly as a leak. */
    if (focused) {
        swc_round_stroke(c, x - 3, y - 3, w + 6, h + 6, (h + 6) / 2,
                         bp_txt_hi(), 1.5f);
    } else if (hover) {
        swc_round_stroke(c, x - 2, y - 2, w + 4, h + 4, (h + 4) / 2,
                         BPC(RGB(120, 120, 134)), 1.0f);
    }
}

/* one radio row (Font Size) */
static void bps_draw_radio(swc_t *c, int idx, int y, int focused, int hover) {
    int sel = (g_set_edit.fontsize == idx);
    int x0 = BPS_CT_X, x1 = BPS_CT_X + BPS_CT_W;
    int ly = BPS_CT_TOP + y - g_bps_scroll;
    int cy = ly + 20;
    if (hover && !sel) {
        swc_round(c, (float)(x0 - 10), (float)(ly + 2),
                  (float)(x1 - x0 + 20), 36.0f, 8.0f, bpc_panel(), 1.0f);
    }
    if (sel) {
        swc_round(c, (float)(x0 - 10), (float)(ly + 2),
                  (float)(x1 - x0 + 20), 36.0f, 8.0f,
                  BPC(RGB(58, 26, 26)), 1.0f);
    }
    /* the ring + dot */
    swc_ring(c, (float)(x0 + 9), (float)cy, 7.5f, 2.0f,
             sel ? bpc_accent() : (hover ? bpc_text() : bpc_dim()));
    if (sel) swc_circle(c, (float)(x0 + 9), (float)cy, 3.6f, bpc_accent());
    const wchar_t *lab = idx == 0 ? L"Large" : idx == 1 ? L"Medium"
                       : idx == 2 ? L"Small" : L"Comically Small";
    swc_text(c, x0 + 30, cy, lab, g_bps_f_body,
             sel ? bpc_text() : bpc_dim(), 0, 1);
    /* the live sample at the size this row selects */
    int px = idx == 0 ? 19 : idx == 1 ? 15 : idx == 2 ? 12 : 6;
    HFONT f = CreateFontW(-bpfs(px), 0, 0, 0, FW_SEMIBOLD, 0, 0, 0,
                          DEFAULT_CHARSET, 0, 0, CLEARTYPE_QUALITY, 0,
                          L"Segoe UI");
    if (f) {
        swc_text(c, x1 - 8, cy, L"Aa", f,
                 sel ? bpc_text() : bpc_dim2(), 2, 1);
        DeleteObject(f);
    }
    if (focused) {
        swc_round_stroke(c, (float)(x0 - 10), (float)(ly + 2),
                         (float)(x1 - x0 + 20), 36.0f, 8.0f, bpc_accent(), 1.5f);
    }
}

/* the toggle row: the label + the description + the switch on the right */
static void bps_draw_toggle_row(swc_t *c, int item, int y, int focused,
                                int hover) {
    bps_item_t *it = &g_bps_items[item];
    int ly = BPS_CT_TOP + y - g_bps_scroll;
    int x0 = BPS_CT_X, x1 = BPS_CT_X + BPS_CT_W;
    swc_text(c, x0, ly + 16, it->text, g_bps_f_body, bpc_text(), 0, 1);
    if (it->desc)
        swc_text(c, x0, ly + 36, it->desc, g_bps_f_small, bpc_dim(), 0, 1);
    RECT r = { x1 - 46, ly + 18, x1, ly + 44 };
    g_bps_switch_r[it->a] = r;
    bps_draw_switch(c, it->a, r, focused, hover);
}

/* ---- the theme preview: the deck's own colors, in miniature ------------
 * r33: the card is drawn from the SAME color literals as the real deck
 * and the same theme transform (bp_th_for), one variable per surface:
 * the field, the top ambient (bg_render_rows' 0.10 top row), the art
 * placeholder gradient + its 1px frame, the title / artist / time text
 * classes, the seek track + fill + knob, the transport glyphs.  So
 * every theme change lands on the deck and the card at once.  (r32's
 * miniature carried its own near-variants -- a 60,60,72 track, 212
 * glyphs -- and the real light deck still painted raw dark literals the
 * card never showed: "not accurate in the theme preview".)  The
 * arrangement is the deck's (ComputeLayout at 900x640: centered art,
 * title row under it, seekbar, transport), scaled to the card. */
static void bps_draw_deck_mini(swc_t *c, RECT r, int light, int hc) {
    #define PV(c) bp_th_for(light, hc, (c))
    int ar = 229, ag = 57, ab = 53;    /* the default accent */
    float x = (float)r.left, y = (float)r.top;
    float w = (float)(r.right - r.left), h = (float)(r.bottom - r.top);
    float s = w / 300.0f;              /* the virtual deck is 300 wide */

    COLORREF fg = light ? RGB(0, 0, 0) : RGB(255, 255, 255);   /* HC */
    COLORREF base = light ? RGB(255, 255, 255) : RGB(0, 0, 0);
    COLORREF c_field, c_top, c_art_t, c_art_b, c_frame, c_note, c_title,
              c_artist, c_track, c_time, c_icon, c_knob, c_accent, c_fill,
              c_glyph;
    if (hc) {
        /* r33 HC = the real HC deck: the pure field, the control grey
         * seek track, the text color on every text class, the accent
         * on the hot parts (the fill, the play disc).  The art frame is
         * the deck's own HC value: a dim surface, the three-step grey on
         * the dark base, the base itself on the light base. */
        c_field = c_top = c_art_t = c_art_b = base;
        c_frame = light ? RGB(255, 255, 255) : RGB(150, 150, 150);
        c_fill = c_accent = PV(RGB(229, 57, 53));
        c_note = c_title = c_artist = c_time = c_icon = c_knob = c_glyph = fg;
        c_track = RGB(150, 150, 150);
    } else {
        c_field = PV(RGB(10 + ar * 2 / 100, 10 + ag * 2 / 100,
                         12 + ab * 2 / 100));
        /* bg_render_rows' top row: the accent glow at its 0.10 ambient
         * (dark), or at the light theme's 30%-toward-paper whisper */
        c_top = light ? RGB(243, 238, 238) : RGB(82, 28, 28);
        c_art_t = PV(RGB(14 + ar * 20 / 100, 13 + ag * 20 / 100,
                         15 + ab * 20 / 100));
        c_art_b = PV(RGB(11 + ar * 7 / 100, 11 + ag * 7 / 100,
                         13 + ab * 7 / 100));
        c_frame = PV(RGB(40 + ar * 22 / 100, 38 + ag * 22 / 100,
                         42 + ab * 22 / 100));
        c_note = PV(RGB(220, 220, 230));
        c_title = PV(RGB(214, 214, 224));
        c_artist = PV(RGB(179, 179, 189));
        c_track = PV(RGB(38 + ar * 6 / 100, 38 + ag * 6 / 100,
                         44 + ab * 6 / 100));
        c_time = PV(RGB(140, 140, 152));
        c_icon = PV(RGB(179, 179, 189));
        c_knob = PV(RGB(255, 255, 255));
        c_accent = c_fill = PV(RGB(229, 57, 53));
        c_glyph = PV(RGB(255, 255, 255));
    }

    /* the field (+ the crisp card outline under HC) + the top ambient
     * (bg_render_rows: with media, 0.10 over the top 60%) */
    swc_round(c, x, y, w, h, 8.0f, c_field, 1.0f);
    if (hc)
        swc_round_stroke(c, x + 0.5f, y + 0.5f, w - 1, h - 1, 8.0f, fg, 1.0f);
    swc_grad_v(c, x + 1, y + 1, w - 2, h * 0.60f, c_top, c_field);

    /* the art placeholder: the real gradient + the real 1px frame */
    float art = 96.0f * s;
    float ax = x + (w - art) / 2, ay = y + 26.0f * s;
    swc_grad_v(c, ax, ay, art, art, c_art_t, c_art_b);
    swc_round_stroke(c, ax + 0.5f, ay + 0.5f, art - 1, art - 1, 8.0f * s,
                     c_frame, 1.0f);
    /* the note: the deck's own geometry (head / stem / flag) */
    {
        float nr = art / 4.0f;
        float cx = ax + art / 2, cy = ay + art / 2;
        float head_cx = cx - nr / 4, head_cy = cy + nr / 2;
        float head_rx = nr * 0.56f, head_ry = nr * 0.38f;
        float xy[40];
        int n = 0;
        for (int i = 0; i < 18; i++) {
            float a = (float)(2.0 * SWC_PI) * i / 18.0f;
            xy[n++] = head_cx + cosf(a) * head_rx;
            xy[n++] = head_cy + sinf(a) * head_ry;
        }
        swc_poly(c, xy, n / 2, c_note);
        float stem_x = head_cx + head_rx - 2 * s;
        float stem_top = cy - nr;
        swc_line(c, stem_x, head_cy, stem_x, stem_top, 3.0f * s, c_note);
        swc_line(c, stem_x, stem_top, stem_x + nr / 2,
                 stem_top + nr / 4, 3.0f * s, c_note);
        swc_line(c, stem_x + nr / 2, stem_top + nr / 4, stem_x + nr / 2,
                 stem_top + nr / 2, 3.0f * s, c_note);
    }

    /* the title row: the title pill + the visualizer bars at the right */
    float tx = x + 22.0f * s, ty = y + 132.0f * s;
    swc_round(c, tx, ty, 74.0f * s, 8.0f * s, 4.0f * s, c_title, 1.0f);
    swc_round(c, tx, ty + 13.0f * s, 44.0f * s, 6.0f * s, 3.0f * s,
              c_artist, 1.0f);
    for (int i = 0; i < 4; i++) {
        float bh = (6.0f + (float)(i % 3) * 5.0f) * s;
        float bx = x + w - 26.0f * s + (float)i * 5.0f * s;
        swc_round(c, bx, ty + 8.0f * s - bh / 2, 3.0f * s, bh, 1.5f * s,
                  c_accent, 1.0f);
    }

    /* the seekbar + the time pills */
    float sx0 = x + 22.0f * s, sx1 = x + w - 22.0f * s;
    float sy = y + 160.0f * s;
    swc_round(c, sx0, sy, sx1 - sx0, 4.0f * s, 2.0f * s, c_track, 1.0f);
    float fill = sx0 + (sx1 - sx0) * 0.45f;
    swc_round(c, sx0, sy, fill - sx0, 4.0f * s, 2.0f * s, c_fill, 1.0f);
    swc_circle(c, fill, sy + 2.0f * s, 3.2f * s, c_knob);
    swc_round(c, sx0, sy + 10.0f * s, 16.0f * s, 4.0f * s, 2.0f * s,
              c_time, 1.0f);
    swc_round(c, sx1 - 16.0f * s, sy + 10.0f * s, 16.0f * s, 4.0f * s,
              2.0f * s, c_time, 1.0f);

    /* the transport: prev / play / next.  Every glyph is scaled off the
     * play disc's radius so the cluster keeps its proportions at any
     * card size. */
    float pcy = y + 186.0f * s;
    float pcx = x + w / 2;
    float R = 13.0f * s;
    swc_circle(c, pcx, pcy, R, c_accent);
    {
        float xy[6];
        xy[0] = pcx - R * 0.34f; xy[1] = pcy - R * 0.56f;
        xy[2] = pcx + R * 0.56f; xy[3] = pcy;
        xy[4] = pcx - R * 0.34f; xy[5] = pcy + R * 0.56f;
        swc_poly(c, xy, 3, c_glyph);
    }
    for (int dir = -1; dir <= 1; dir += 2) {
        float gx = pcx + (float)dir * R * 3.3f;
        /* the bar */
        swc_line(c, gx - (float)dir * R * 0.30f, pcy - R * 0.46f,
                 gx - (float)dir * R * 0.30f, pcy + R * 0.46f,
                 R * 0.17f, c_icon);
        /* the triangle */
        float xy[6];
        xy[0] = gx + (float)dir * R * 0.42f; xy[1] = pcy - R * 0.46f;
        xy[2] = gx - (float)dir * R * 0.14f; xy[3] = pcy;
        xy[4] = gx + (float)dir * R * 0.42f; xy[5] = pcy + R * 0.46f;
        swc_poly(c, xy, 3, c_icon);
    }
    #undef PV
}

/* the theme cards */
static void bps_draw_cards(swc_t *c, int y, int focused, int hover) {
    int ly = BPS_CT_TOP + y - g_bps_scroll;
    int cw = 186, ch = 128, gap = 16;
    int x0 = BPS_CT_X;
    for (int i = 0; i < 3; i++) {
        int cx = x0 + i * (cw + gap);
        RECT card = { cx, ly, cx + cw, ly + ch };
        g_bps_card_r[i] = card;
        int sel = (g_set_edit.theme == i);
        int hov = (g_bps_card_hover == i);
        /* the card's own border + the selection ring */
        if (sel) {
            swc_round(c, (float)(cx - 3), (float)(ly - 3),
                      (float)(cw + 6), (float)(ch + 6), 11.0f,
                      BPC(RGB(78, 32, 30)), 1.0f);
            swc_round_stroke(c, (float)(cx - 3) + 0.5f, (float)(ly - 3) + 0.5f,
                             (float)(cw + 6) - 1, (float)(ch + 6) - 1, 11.0f,
                             bpc_accent(), 2.0f);
        } else if (hov) {
            swc_round(c, (float)(cx - 2), (float)(ly - 2),
                      (float)(cw + 4), (float)(ch + 4), 10.0f,
                      bpc_panel(), 1.0f);
        }
        /* the miniature in this card's own theme */
        int light = (i == 1) ? 1 : (i == 2 ? (g_sys_light > 0 ? 1 : 0) : 0);
        bps_draw_deck_mini(c, card, light, g_set_edit.high_contrast);
        /* the label + the selection tick */
        const wchar_t *lab = i == 0 ? L"Dark" : i == 1 ? L"Light"
                            : L"System";
        swc_text(c, cx + cw / 2, ly + ch + 14, lab, g_bps_f_small,
                 sel ? bpc_text() : bpc_dim(), 1, 1);
        if (sel) {
            swc_circle(c, (float)(cx + cw - 12), (float)(ly + 12), 7.0f,
                       bpc_accent());
            /* the tick */
            swc_line(c, (float)(cx + cw - 16), (float)(ly + 12),
                     (float)(cx + cw - 13), (float)(ly + 15), 1.8f,
                     BPC(RGB(255, 255, 255)));
            swc_line(c, (float)(cx + cw - 13), (float)(ly + 15),
                     (float)(cx + cw - 8), (float)(ly + 9), 1.8f,
                     BPC(RGB(255, 255, 255)));
        }
    }
    if (focused) {
        int i = g_set_edit.theme;
        RECT *r = &g_bps_card_r[i];
        swc_round_stroke(c, (float)r->left - 6, (float)r->top - 6,
                         (float)(r->right - r->left + 12),
                         (float)(r->bottom - r->top + 12), 13.0f,
                         bpc_accent_hi(), 1.5f);
    }
}

/* one bottom button.  kind: 0 primary (the accent), 1 secondary, 2 ghost.
 * (r32) THE WIZARD'S OWN FLAT LANGUAGE -- the field's order "the action
 * buttons don't match the BranPlayer playlist setup wizard": flat
 * rectangles, 1px borders, the steel rest -> warm accent-tinted hover
 * ramp, the focused button carries the accent frame.  Same sizes as the
 * wizard's row (96x30), same endpoint colors, driven through the same
 * eased glow the settings window already runs. */
static COLORREF bps_lerp_cr(COLORREF a, COLORREF b, float t) {
    if (t < 0) t = 0; if (t > 1) t = 1;
    return RGB((int)(GetRValue(a) + (GetRValue(b) - GetRValue(a)) * t),
              (int)(GetGValue(a) + (GetGValue(b) - GetGValue(a)) * t),
              (int)(GetBValue(a) + (GetBValue(b) - GetBValue(a)) * t));
}

static void bps_draw_button(swc_t *c, RECT r, const wchar_t *label,
                            int kind, int enabled, int hover, int focused,
                            float g) {
    float x = (float)r.left, y = (float)r.top;
    float w = (float)(r.right - r.left), h = (float)(r.bottom - r.top);
    COLORREF face, border, text;
    if (!enabled) {
        face = BPC(RGB(40, 40, 46));
        border = BPC(RGB(58, 58, 66));
        text = bp_txt_on_face(RGB(40, 40, 46), BPC(RGB(100, 100, 108)));
    } else if (kind == 0) {
        /* the primary (Okay): the wizard's Create-highlight treatment --
         * the warm accent face + accent frame at rest. */
        face = BPC(RGB(88, 38, 34));
        border = bpc_accent();
        text = bp_txt_on_face(RGB(88, 38, 34), bp_txt_hi());
    } else {
        /* Apply / Cancel / the popup choices: the wizard's steel rest,
         * warmed on the eased hover ramp. */
        face = bps_lerp_cr(BPC(RGB(56, 56, 64)), BPC(RGB(88, 38, 34)), g);
        border = bps_lerp_cr(BPC(RGB(96, 96, 110)), bpc_accent(), g);
        text = bp_txt_on_face(RGB(56, 56, 64),
                              bps_lerp_cr(BPC(RGB(235, 235, 238)), bp_txt_hi(), g));
    }
    if (hover && enabled && kind != 0)
        face = bps_lerp_cr(face, BPC(RGB(88, 38, 34)), 0.5f);
    swc_round(c, x, y, w, h, 0.0f, face, 1.0f);       /* flat, sharp */
    swc_round_stroke(c, x + 0.5f, y + 0.5f, w - 1, h - 1, 0.0f, border, 1.0f);
    if (focused) {
        swc_round_stroke(c, x - 3, y - 3, w + 6, h + 6, 0.0f,
                         bpc_accent(), 1.8f);
    }
    swc_text(c, (int)(x + w / 2), (int)(y + h / 2), label, g_bps_f_btn,
             text, 1, 1);
}

/* the scrollbar */
static void bps_draw_scrollbar(swc_t *c, int view_h, int content_h) {
    if (content_h <= view_h) { g_bps_sb_vis = 0; return; }
    g_bps_sb_vis = 1;
    int x = BPS_W - 12;
    int track_y = BPS_CT_TOP, track_h = view_h;
    swc_round(c, (float)x, (float)track_y, 4.0f, (float)track_h, 2.0f,
              BPC(RGB(40, 40, 48)), 1.0f);
    int th = track_h * view_h / content_h;
    if (th < 28) th = 28;
    int ty = track_y + (int)((float)(track_h - th)
                             * (float)g_bps_scroll
                             / (float)(content_h - view_h) + 0.5f);
    g_bps_sb_r.left = x - 3;
    g_bps_sb_r.right = x + 8;
    g_bps_sb_r.top = ty;
    g_bps_sb_r.bottom = ty + th;
    swc_round(c, (float)x, (float)ty, 4.0f, (float)th, 2.0f,
              g_bps_sb_hover ? bpc_dim() : BPC(RGB(72, 72, 84)), 1.0f);
}

/* THE PAINTER */
static void bps_paint(HWND hwnd) {
    PAINTSTRUCT ps;
    HDC dc = BeginPaint(hwnd, &ps);
    RECT rc;
    GetClientRect(hwnd, &rc);
    int W = rc.right - rc.left, H = rc.bottom - rc.top;
    if (W <= 0 || H <= 0) { EndPaint(hwnd, &ps); return; }

    /* the D2D target (or the GDI fallback) */
    int want_d2d = 1;
    {
        const char *e = getenv("BRAN_SETTINGS_RENDERER");
        if (e && e[0] && !strcmp(e, "gdi")) want_d2d = 0;
    }
    if (want_d2d) swc_init(&g_bps_canvas, hwnd, W, H);
    else g_bps_canvas.d2d = 0;

    HDC mem = NULL;
    HBITMAP bm = NULL;
    HGDIOBJ obm = NULL;
    if (!g_bps_canvas.d2d) {
        mem = CreateCompatibleDC(dc);
        bm = CreateCompatibleBitmap(dc, W, H);
        obm = SelectObject(mem, bm);
    }
    swc_begin(&g_bps_canvas, mem, W, H, bpc_field());
    swc_t *c = &g_bps_canvas;

    /* the header -- just "Settings" (the field's order: "Remove the
     * BranPlayer next to the settings").  The window title is
     * "BranPlayer"; the header carries no second wordmark. */
    swc_text(c, 28, 24, L"Settings", g_bps_f_h1, bpc_text(), 0, 1);
    swc_line(c, 0.0f, (float)BPS_HEAD_H - 0.5f, (float)W,
             (float)BPS_HEAD_H - 0.5f, 1.0f, bpc_line());

    /* the sidebar */
    static const int SB_Y[3] = { 0, 1, 2 };
    for (int i = 0; i < 3; i++) {
        RECT r = { BPS_SB_X, BPS_SB_TOP + SB_Y[i] * (BPS_SB_ITEM_H + BPS_SB_GAP),
                   BPS_SB_X + BPS_SB_W,
                   BPS_SB_TOP + SB_Y[i] * (BPS_SB_ITEM_H + BPS_SB_GAP)
                       + BPS_SB_ITEM_H };
        g_bps_pill_r[i] = r;
        /* the focus ring belongs to the ACTIVE pill only (the sidebar is
         * one tab stop: the ring marks where the section pointer is) */
        bps_draw_pill(c, i, r, g_bps_section == i, g_bps_pill_hover == i,
                      g_bps_focus == -1 && g_bps_section == i);
    }

    /* the content (clipped to the viewport) */
    int view_h = BPS_H - BPS_CT_TOP - BPS_FOOT_H;
    int content_h = bps_content_h();
    /* clamp the scroll */
    int max_scroll = content_h - view_h;
    if (max_scroll < 0) max_scroll = 0;
    if (g_bps_scroll > max_scroll) g_bps_scroll = max_scroll;
    if (g_bps_scroll < 0) g_bps_scroll = 0;

    /* the clip: draw the content into an offscreen band?  The canvas
     * clips through the D2D layer / the GDI clip region. */
    if (c->d2d && c->rt) {
        D2D1_RECT_F clip = { (float)BPS_CT_X - 12, (float)BPS_CT_TOP,
                             (float)(BPS_CT_X + BPS_CT_W + 12),
                             (float)(BPS_CT_TOP + view_h) };
        ID2D1RenderTarget_PushAxisAlignedClip((ID2D1RenderTarget *)c->rt,
                                              &clip,
                                              D2D1_ANTIALIAS_MODE_PER_PRIMITIVE);
    } else if (mem) {
        HRGN rg = CreateRectRgn(BPS_CT_X - 12, BPS_CT_TOP,
                                BPS_CT_X + BPS_CT_W + 12, BPS_CT_TOP + view_h);
        SelectClipRgn(mem, rg);
        DeleteObject(rg);
    }

    int row = 0;
    for (int i = 0; i < g_bps_nitems; i++) {
        bps_item_t *it = &g_bps_items[i];
        int iy = it->y;
        int ly = BPS_CT_TOP + iy - g_bps_scroll;
        int is_row = (it->kind == BPSI_SLIDER || it->kind == BPSI_TOGGLE
                      || it->kind == BPSI_RADIO || it->kind == BPSI_CARDS);
        int ridx = -1;
        if (is_row) { ridx = row; row++; }
        int focused = (g_bps_focus == ridx);
        int hovered = (g_bps_row_hover == ridx);
        switch (it->kind) {
        case BPSI_HEAD:
            swc_text(c, BPS_CT_X, ly + 16, it->text, g_bps_f_h1,
                     bpc_text(), 0, 1);
            break;
        case BPSI_DESC:
            swc_text(c, BPS_CT_X, ly + 10, it->text, g_bps_f_small,
                     bpc_dim(), 0, 1);
            break;
        case BPSI_GROUP:
            swc_text(c, BPS_CT_X, ly + 13, it->text, g_bps_f_h2,
                     bpc_dim(), 0, 1);
            break;
        case BPSI_SLIDER:
            bps_draw_slider(c, i, iy, focused, hovered);
            g_bps_row_r[ridx] = (RECT){ BPS_CT_X, ly,
                                        BPS_CT_X + BPS_CT_W, ly + it->h };
            break;
        case BPSI_TOGGLE:
            bps_draw_toggle_row(c, i, iy, focused, hovered);
            g_bps_row_r[ridx] = (RECT){ BPS_CT_X, ly,
                                        BPS_CT_X + BPS_CT_W, ly + it->h };
            break;
        case BPSI_RADIO:
            bps_draw_radio(c, it->a, iy, focused, hovered);
            g_bps_row_r[ridx] = (RECT){ BPS_CT_X - 10, ly,
                                        BPS_CT_X + BPS_CT_W, ly + it->h };
            break;
        case BPSI_CARDS:
            bps_draw_cards(c, iy, focused, hovered);
            g_bps_row_r[ridx] = (RECT){ BPS_CT_X, ly,
                                        BPS_CT_X + BPS_CT_W, ly + it->h };
            break;
        default: break;
        }
        (void)hovered;
    }

    if (c->d2d && c->rt) {
        ID2D1RenderTarget_PopAxisAlignedClip((ID2D1RenderTarget *)c->rt);
    } else if (mem) {
        SelectClipRgn(mem, NULL);
    }

    /* the footer */
    int fy = BPS_H - BPS_FOOT_H;
    swc_line(c, 0.0f, (float)fy + 0.5f, (float)W, (float)fy + 0.5f, 1.0f,
             bpc_line());
    /* the wizard's own geometry: 96x30 buttons, 10px gaps, 14px from the
     * right edge (bpw_btn_rects, verbatim -- "match the wizard") */
    int bw[3] = { 96, 96, 96 };
    int bh = 30;
    int gap = 10;
    int x = W - 14;
    const wchar_t *labs[3] = { L"Apply", L"Okay", L"Cancel" };
    /* right to left: Okay (primary), Apply, Cancel */
    int idxs[3] = { 1, 0, 2 };
    for (int k = 0; k < 3; k++) {
        int id = idxs[k];
        x -= bw[id];
        RECT r = { x, fy + (BPS_FOOT_H - bh) / 2, x + bw[id],
                   fy + (BPS_FOOT_H - bh) / 2 + bh };
        g_bps_btn_r[id] = r;
        int enabled = 1;
        if (id == 0) enabled = bps_dirty();
        bps_draw_button(c, r, labs[id], id == 1 ? 0 : (id == 0 ? 1 : 2),
                        enabled, g_bps_btn_hover[id],
                        g_bps_focus == 900 + id, g_bps_glow[id]);
        x -= gap;
    }

    /* the scrollbar */
    bps_draw_scrollbar(c, view_h, content_h);

    swc_end(c);
    if (!c->d2d && mem) {
        BitBlt(dc, 0, 0, W, H, mem, 0, 0, SRCCOPY);
        SelectObject(mem, obm);
        DeleteObject(bm);
        DeleteDC(mem);
    }
    EndPaint(hwnd, &ps);
}

/* ---- the input helpers -------------------------------------------------- */

/* the slider's x -> value mapping (the thumb's travel) */
static int bps_slider_x_to_v(int x, RECT row) {
    int inset = 9;
    int x0 = row.left + inset, x1 = row.right - inset;
    if (x1 <= x0) return 1;
    int v = 1 + (int)((float)(x - x0) * 14.0f / (float)(x1 - x0) + 0.5f);
    if (v < 1) v = 1;
    if (v > 15) v = 15;
    return v;
}

/* scroll so the focused row is fully visible */
static void bps_focus_ensure_visible(void) {
    if (g_bps_focus < 0 || g_bps_focus >= g_bps_rows) return;
    RECT r = g_bps_row_r[g_bps_focus];
    int top = BPS_CT_TOP, bot = BPS_H - BPS_FOOT_H;
    if (r.top < top) g_bps_scroll -= (top - r.top);
    else if (r.bottom > bot) g_bps_scroll += (r.bottom - bot);
    if (g_bps_scroll < 0) g_bps_scroll = 0;
    int maxs = bps_content_h() - (bot - top);
    if (maxs < 0) maxs = 0;
    if (g_bps_scroll > maxs) g_bps_scroll = maxs;
}

static void bp_window_demand_attention(HWND h);   /* fwd */

static void bps_section_set(int s) {
    if (s == g_bps_section) return;
    g_bps_section = s;
    g_bps_scroll = 0;
    g_bps_row_hover = -1;
    g_bps_card_hover = -1;
    bps_layout(s);
    if (g_bps_focus >= 0 && g_bps_focus < g_bps_rows)
        g_bps_focus = 0;
    stat_emit("settings: section %d (%ls)", s,
              s == 0 ? L"General" : s == 1 ? L"Appearance"
                                           : L"Experimental");
    InvalidateRect(g_bps_hwnd, NULL, FALSE);
}

static LRESULT CALLBACK bps_wndproc(HWND h, UINT m, WPARAM w, LPARAM l) {
    switch (m) {
    case WM_CREATE:
        SetTimer(h, 2, 15, NULL);
        bps_layout(g_bps_section);
        return 0;
    case WM_TIMER:
        if ((UINT_PTR)w == 2) {
            bps_anim_step();
            if (g_bps_anim || g_bps_glow_on) InvalidateRect(h, NULL, FALSE);
        }
        return 0;
    case WM_ERASEBKGND:
        return 1;
    case WM_PAINT:
        bps_paint(h);
        return 0;
    case WM_SETCURSOR: {
        POINT pt; GetCursorPos(&pt);
        RECT wr; GetWindowRect(h, &wr);
        int x = pt.x - wr.left, y = pt.y - wr.top;
        POINT q = { x, y };
        int hand = 0, slider = 0;
        for (int i = 0; i < 3; i++)
            if (PtInRect(&g_bps_pill_r[i], q)) hand = 1;
        for (int i = 0; i < g_bps_rows; i++) {
            bps_item_t *B = &g_bps_items[g_bps_row_map[i]];
            if (B->kind == BPSI_SLIDER && PtInRect(&g_bps_row_r[i], q))
                slider = 1;
            else if (PtInRect(&g_bps_row_r[i], q)) hand = 1;
        }
        for (int i = 0; i < 3; i++)
            if (PtInRect(&g_bps_btn_r[i], q)) hand = 1;
        if (g_bps_sb_vis && PtInRect(&g_bps_sb_r, q)) slider = 1;
        if (hand) {
            SetCursor(LoadCursorW(NULL, (LPCWSTR)IDC_HAND));
            return TRUE;
        }
        if (slider) {
            SetCursor(LoadCursorW(NULL, (LPCWSTR)IDC_SIZEWE));
            return TRUE;
        }
        break;
    }
    case WM_MOUSEMOVE: {
        int x = GET_X_LPARAM(l), y = GET_Y_LPARAM(l);
        POINT q = { x, y };
        int ch = 0;
        /* the drags own the pointer */
        if (g_bps_drag == 1) {
            int *pv = bps_slider_val(g_bps_drag_which);
            int nv = bps_slider_x_to_v(x, g_bps_row_r[g_bps_drag_row]);
            if (nv != *pv) { *pv = nv; ch = 1; }
        } else if (g_bps_drag == 2) {
            int top = BPS_CT_TOP, bot = BPS_H - BPS_FOOT_H;
            int gh = bot - top;
            int chh = bps_content_h();
            int th = gh * gh / chh;
            if (th < 28) th = 28;
            int maxs = chh - gh;
            int ns = (y - top - th / 2) * (maxs ? maxs : 1)
                     / (gh - th ? gh - th : 1);
            if (ns < 0) ns = 0;
            if (ns > maxs) ns = maxs;
            if (ns != g_bps_scroll) { g_bps_scroll = ns; ch = 1; }
        }
        /* pills */
        int ph = -1;
        for (int i = 0; i < 3; i++)
            if (PtInRect(&g_bps_pill_r[i], q)) ph = i;
        if (ph != g_bps_pill_hover) { g_bps_pill_hover = ph; ch = 1; }
        /* rows (by kind) */
        int rh = -1, cardh = -1;
        for (int i = 0; i < g_bps_rows; i++) {
            if (!PtInRect(&g_bps_row_r[i], q)) continue;
            rh = i;
            bps_item_t *B = &g_bps_items[g_bps_row_map[i]];
            if (B->kind == BPSI_CARDS) {
                cardh = -2;
                for (int c = 0; c < 3; c++)
                    if (PtInRect(&g_bps_card_r[c], q)) cardh = c;
            }
            break;
        }
        if (rh != g_bps_row_hover) { g_bps_row_hover = rh; ch = 1; }
        if (cardh != g_bps_card_hover) { g_bps_card_hover = cardh; ch = 1; }
        /* buttons */
        for (int i = 0; i < 3; i++) {
            int hov = PtInRect(&g_bps_btn_r[i], q)
                      && (i != 0 || bps_dirty());
            if (hov != g_bps_btn_hover[i]) {
                g_bps_btn_hover[i] = hov; ch = 1;
            }
        }
        /* scrollbar hover */
        int sh = (g_bps_sb_vis && PtInRect(&g_bps_sb_r, q)) ? 1 : 0;
        if (sh != g_bps_sb_hover) { g_bps_sb_hover = sh; ch = 1; }
        if (ch) InvalidateRect(h, NULL, FALSE);
        TrackMouseEvent(&(TRACKMOUSEEVENT){
            .cbSize = sizeof(TRACKMOUSEEVENT),
            .dwFlags = TME_LEAVE, .hwndTrack = h });
        return 0;
    }
    case WM_MOUSELEAVE:
        g_bps_pill_hover = -1;
        g_bps_row_hover = -1;
        g_bps_card_hover = -1;
        g_bps_sb_hover = 0;
        memset(g_bps_btn_hover, 0, sizeof g_bps_btn_hover);
        InvalidateRect(h, NULL, FALSE);
        return 0;
    case WM_LBUTTONDOWN: {
        if (bps_pop_up()) return 0;
        int x = GET_X_LPARAM(l), y = GET_Y_LPARAM(l);
        POINT q = { x, y };
        SetFocus(h);
        /* the sidebar pills */
        for (int i = 0; i < 3; i++)
            if (PtInRect(&g_bps_pill_r[i], q)) {
                g_bps_focus = -1;
                bps_section_set(i);
                return 0;
            }
        /* the interactive rows */
        for (int i = 0; i < g_bps_rows; i++) {
            if (!PtInRect(&g_bps_row_r[i], q)) continue;
            bps_item_t *B = &g_bps_items[g_bps_row_map[i]];
            g_bps_focus = i;
            if (B->kind == BPSI_SLIDER) {
                g_bps_drag = 1;
                g_bps_drag_which = B->a;
                g_bps_drag_row = i;
                int *pv = bps_slider_val(B->a);
                *pv = bps_slider_x_to_v(x, g_bps_row_r[i]);
                SetCapture(h);
                stat_emit("settings: slider %d -> %d", B->a, *pv);
            } else if (B->kind == BPSI_TOGGLE) {
                int *pv = bps_toggle_val(B->a);
                *pv = !*pv;
                stat_emit("settings: toggle %d -> %d", B->a, *pv);
            } else if (B->kind == BPSI_RADIO) {
                /* the four rows are 40px apart inside the radio item */
                int o = g_set_edit.fontsize;
                (void)o;
                g_set_edit.fontsize = B->a;
                stat_emit("settings: fontsize -> %d", B->a);
            } else if (B->kind == BPSI_CARDS) {
                for (int c = 0; c < 3; c++)
                    if (PtInRect(&g_bps_card_r[c], q)) {
                        g_set_edit.theme = c;
                        stat_emit("settings: theme -> %d", c);
                        break;
                    }
            }
            bps_focus_ensure_visible();
            InvalidateRect(h, NULL, FALSE);
            return 0;
        }
        /* the scrollbar thumb */
        if (g_bps_sb_vis && PtInRect(&g_bps_sb_r, q)) {
            g_bps_drag = 2;
            SetCapture(h);
            return 0;
        }
        /* the bottom buttons (act on press, the wizard's discipline) */
        for (int i = 0; i < 3; i++) {
            if (!PtInRect(&g_bps_btn_r[i], q)) continue;
            g_bps_focus = 900 + i;
            if (i == 0) {                 /* Apply */
                if (bps_dirty()) {
                    bp_settings_apply(&g_set_edit);
                    InvalidateRect(h, NULL, FALSE);
                }
            } else if (i == 1) {          /* Okay */
                if (bps_dirty()) bp_settings_apply(&g_set_edit);
                DestroyWindow(h);
            } else {                      /* Cancel */
                if (bps_dirty()) bps_pop_create(0);
                else DestroyWindow(h);
            }
            return 0;
        }
        return 0;
    }
    case WM_LBUTTONUP:
        if (g_bps_drag) {
            g_bps_drag = 0;
            ReleaseCapture();
            InvalidateRect(h, NULL, FALSE);
        }
        return 0;
    case WM_MOUSEWHEEL: {
        if (bps_pop_up()) return 0;
        int z = GET_WHEEL_DELTA_WPARAM(w);
        g_bps_wheel_acc += z;
        int step = g_bps_wheel_acc / WHEEL_DELTA;
        if (step) {
            g_bps_scroll -= step * 48;
            int vh = (BPS_H - BPS_FOOT_H) - BPS_CT_TOP;
            int chh = bps_content_h();
            if (g_bps_scroll > chh - vh) g_bps_scroll = chh - vh;
            if (g_bps_scroll < 0) g_bps_scroll = 0;
            g_bps_wheel_acc -= step * WHEEL_DELTA;
            InvalidateRect(h, NULL, FALSE);
        }
        return 0;
    }
    case WM_KEYDOWN: {
        if (bps_pop_up()) return 0;
        int ctrl = GetKeyState(VK_CONTROL) & 0x8000;
        /* Ctrl+P / Ctrl+M while SETTINGS is open: the mutual-exclusion
         * contract -- flash + beep, do nothing */
        if (ctrl && (w == 'P' || w == 'p' || w == 'M' || w == 'm')) {
            bp_window_demand_attention(h);
            return 0;
        }
        if (w == VK_ESCAPE) {
            /* Esc = Cancel, the Windows convention -- the same discard
             * confirm the footer's Cancel button shows (the r31 build
             * raised the X-path "Save changes and exit?" here instead). */
            if (bps_dirty()) bps_pop_create(0);
            else DestroyWindow(h);
            return 0;
        }
        if (w == VK_TAB) {
            /* the ring: sidebar -> rows -> Apply -> Okay -> Cancel */
            int order[16], n = 0;
            order[n++] = -1;
            for (int i = 0; i < g_bps_rows; i++) order[n++] = i;
            order[n++] = 900; order[n++] = 901; order[n++] = 902;
            int cur = -1;
            for (int i = 0; i < n; i++)
                if (order[i] == g_bps_focus) cur = i;
            int adv = (GetKeyState(VK_SHIFT) & 0x8000) ? -1 : 1;
            cur = (cur + adv + n) % n;
            g_bps_focus = order[cur];
            bps_focus_ensure_visible();
            InvalidateRect(h, NULL, FALSE);
            return 0;
        }
        if (w == VK_UP || w == VK_DOWN) {
            int d = (w == VK_UP) ? -1 : 1;
            if (g_bps_focus == -1) {
                int s = g_bps_section + d;
                if (s < 0) s = 2;
                if (s > 2) s = 0;
                bps_section_set(s);
            } else if (g_bps_focus >= 900) {
                int b = g_bps_focus - 900 + d;
                if (b < 0) b = g_bps_rows - 1 >= 0 ? g_bps_rows - 1 : -1;
                if (b > 2) b = -1;
                g_bps_focus = b == -1 ? -1 : 900 + b;
            } else {
                /* rows: a radio group walks its OPTIONS, everything
                 * else walks rows */
                bps_item_t *B = &g_bps_items[g_bps_row_map[g_bps_focus]];
                if (B->kind == BPSI_RADIO) {
                    int o = g_set_edit.fontsize + d;
                    if (o < 0) o = 3;
                    if (o > 3) o = 0;
                    g_set_edit.fontsize = o;
                    stat_emit("settings: fontsize -> %d", o);
                } else {
                    int r = g_bps_focus + d;
                    if (r < 0) g_bps_focus = -1;          /* up: sidebar */
                    else if (r >= g_bps_rows) g_bps_focus = 900;
                    else g_bps_focus = r;
                }
                bps_focus_ensure_visible();
            }
            InvalidateRect(h, NULL, FALSE);
            return 0;
        }
        if (w == VK_LEFT || w == VK_RIGHT) {
            int d = (w == VK_RIGHT) ? 1 : -1;
            if (g_bps_focus == -1) {
                int s = g_bps_section + d;
                if (s < 0) s = 2;
                if (s > 2) s = 0;
                bps_section_set(s);
            } else if (g_bps_focus >= 900) {
                int b = g_bps_focus - 900 + d;
                if (b < 0) b = 2;
                if (b > 2) b = 0;
                g_bps_focus = 900 + b;
            } else if (g_bps_focus < g_bps_rows) {
                bps_item_t *B = &g_bps_items[g_bps_row_map[g_bps_focus]];
                if (B->kind == BPSI_SLIDER) {
                    int *pv = bps_slider_val(B->a);
                    *pv = bp_clamp_i(*pv + d, 1, 15);
                    stat_emit("settings: slider %d -> %d", B->a, *pv);
                } else if (B->kind == BPSI_RADIO) {
                    int o = g_set_edit.fontsize + d;
                    if (o < 0) o = 3;
                    if (o > 3) o = 0;
                    g_set_edit.fontsize = o;
                    stat_emit("settings: fontsize -> %d", o);
                } else if (B->kind == BPSI_CARDS) {
                    int c = g_set_edit.theme + d;
                    if (c < 0) c = 2;
                    if (c > 2) c = 0;
                    g_set_edit.theme = c;
                    stat_emit("settings: theme -> %d", c);
                }
            }
            InvalidateRect(h, NULL, FALSE);
            return 0;
        }
        if (w == VK_SPACE || w == VK_RETURN) {
            if (g_bps_focus == -1) return 0;
            if (g_bps_focus >= 900) {
                int i = g_bps_focus - 900;
                if (i == 0) {
                    if (bps_dirty()) {
                        bp_settings_apply(&g_set_edit);
                        InvalidateRect(h, NULL, FALSE);
                    }
                } else if (i == 1) {
                    if (bps_dirty()) bp_settings_apply(&g_set_edit);
                    DestroyWindow(h);
                } else {
                    if (bps_dirty()) bps_pop_create(0);
                    else DestroyWindow(h);
                }
                return 0;
            }
            bps_item_t *B = &g_bps_items[g_bps_row_map[g_bps_focus]];
            if (B->kind == BPSI_TOGGLE) {
                int *pv = bps_toggle_val(B->a);
                *pv = !*pv;
                stat_emit("settings: toggle %d -> %d (key)", B->a, *pv);
                InvalidateRect(h, NULL, FALSE);
            }
            return 0;
        }
        if (w == VK_HOME || w == VK_END || w == VK_PRIOR
            || w == VK_NEXT) {
            if (g_bps_focus >= 0 && g_bps_focus < g_bps_rows) {
                bps_item_t *B = &g_bps_items[g_bps_row_map[g_bps_focus]];
                if (B->kind == BPSI_SLIDER) {
                    int *pv = bps_slider_val(B->a);
                    if (w == VK_HOME) *pv = 1;
                    else if (w == VK_END) *pv = 15;
                    else if (w == VK_PRIOR)
                        *pv = bp_clamp_i(*pv + 5, 1, 15);
                    else *pv = bp_clamp_i(*pv - 5, 1, 15);
                    stat_emit("settings: slider %d -> %d (key)", B->a,
                              *pv);
                    InvalidateRect(h, NULL, FALSE);
                }
            }
            return 0;
        }
        return 0;
    }
    case WM_CLOSE:
        /* the X glyph: with changes pending, the save-changes confirm */
        if (bps_dirty()) bps_pop_create(1);
        else DestroyWindow(h);
        return 0;
    case WM_DESTROY:
        KillTimer(h, 2);
        if (g_bps_pop_hwnd && IsWindow(g_bps_pop_hwnd))
            DestroyWindow(g_bps_pop_hwnd);
        g_bps_pop_hwnd = NULL;
        g_bps_hwnd = NULL;
        swc_free(&g_bps_canvas);
        stat_emit("settings: window down");
        return 0;
    }
    return DefWindowProcW(h, m, w, l);
}

/* ==========================================================================
 * THE ENTRY POINT (Ctrl+P / the title-bar gear)
 * ========================================================================== */

/* the mutual-exclusion attention demand (r32): the NATIVE single
 * blink -- one caption flash, no sound.  The r31 build fired
 * FlashWindowEx(FLASHW_ALL, uCount=3) + MessageBeep: three slow
 * caret-rate blinks ("very slow, doesn't look native"), and every
 * repeated attempt re-armed the whole sequence ("the duration stacks
 * when trying multiple times").  Windows' own answer to "the modal is
 * up, you clicked elsewhere" is ONE quick flash and silence; the
 * click-on-owner case is handled by the system itself (the disabled
 * owner), this path only covers the keyboard chords. */
static void bp_window_demand_attention(HWND h) {
    FLASHWINFO fi;
    memset(&fi, 0, sizeof fi);
    fi.cbSize = sizeof fi;
    fi.hwnd = h;
    fi.dwFlags = FLASHW_ALL;
    fi.uCount = 1;               /* ONE blink -- restarts, never stacks */
    fi.dwTimeout = 0;
    FlashWindowEx(&fi);
    stat_emit("settings: mutual exclusion -- single native blink 0x%p",
              (void *)h);
}

#if defined(Z_DEBUG) || defined(BRAN_RIG)
static void bps_rig_inject(HWND dlg);     /* fwd (the rig section below) */
#endif

/* (r32) the window's font set as ONE recreation point.  Called at open
 * AND by the Font Size Apply -- the r31 build created these once per
 * open, so a live font change left the settings UI at the stale size
 * until it was closed and reopened ("the text setting isn't hot
 * swappable on the settings UI").  Safe mid-session: the old handles
 * die between paints (nothing selects them outside the painter). */
static void bps_fonts_recreate(void) {
    if (g_bps_f_h1) DeleteObject(g_bps_f_h1);
    if (g_bps_f_h2) DeleteObject(g_bps_f_h2);
    if (g_bps_f_body) DeleteObject(g_bps_f_body);
    if (g_bps_f_btn) DeleteObject(g_bps_f_btn);
    if (g_bps_f_small) DeleteObject(g_bps_f_small);
    if (g_bps_f_bold) DeleteObject(g_bps_f_bold);
    g_bps_f_h1 = CreateFontW(-bpfs(19), 0, 0, 0, FW_SEMIBOLD, 0, 0, 0,
        DEFAULT_CHARSET, 0, 0, CLEARTYPE_QUALITY, 0, L"Segoe UI");
    g_bps_f_h2 = CreateFontW(-bpfs(14), 0, 0, 0, FW_SEMIBOLD, 0, 0, 0,
        DEFAULT_CHARSET, 0, 0, CLEARTYPE_QUALITY, 0, L"Segoe UI");
    g_bps_f_body = CreateFontW(-bpfs(13), 0, 0, 0, FW_NORMAL, 0, 0, 0,
        DEFAULT_CHARSET, 0, 0, CLEARTYPE_QUALITY, 0, L"Segoe UI");
    g_bps_f_btn = CreateFontW(-bpfs(13), 0, 0, 0, FW_SEMIBOLD, 0, 0, 0,
        DEFAULT_CHARSET, 0, 0, CLEARTYPE_QUALITY, 0, L"Segoe UI");
    g_bps_f_small = CreateFontW(-bpfs(12), 0, 0, 0, FW_NORMAL, 0, 0, 0,
        DEFAULT_CHARSET, 0, 0, CLEARTYPE_QUALITY, 0, L"Segoe UI");
    g_bps_f_bold = CreateFontW(-bpfs(13), 0, 0, 0, FW_SEMIBOLD, 0, 0, 0,
        DEFAULT_CHARSET, 0, 0, CLEARTYPE_QUALITY, 0, L"Segoe UI");
}

static void bp_settings_open(HWND main) {
    if (g_bps_hwnd && IsWindow(g_bps_hwnd)) {
        SetForegroundWindow(g_bps_hwnd);
        return;
    }
    /* THE MUTUAL EXCLUSION: the .branpl wizard and Settings never
     * coexist; the open window flashes + the Windows background sound
     * plays, and the request is refused. */
    if (g_bpw_hwnd && IsWindow(g_bpw_hwnd)) {
        bp_window_demand_attention(g_bpw_hwnd);
        return;
    }
    static int cls = 0;
    if (!cls) {
        WNDCLASSW wc = {0};
        wc.lpfnWndProc = bps_wndproc;
        wc.hInstance = GetModuleHandleW(NULL);
        wc.lpszClassName = BPS_CLASS;
        wc.hCursor = LoadCursor(NULL, IDC_ARROW);
        wc.hIcon = LoadIconW(GetModuleHandleW(NULL),
                             MAKEINTRESOURCEW(1));
        wc.hbrBackground = NULL;
        if (!RegisterClassW(&wc)) return;
        cls = 1;
    }
    /* fresh state: the edit set starts as the live set; General first */
    g_set_edit = g_set;
    g_bps_section = 0;
    g_bps_focus = -1;
    g_bps_scroll = 0;
    g_bps_drag = 0;
    g_bps_pill_hover = g_bps_row_hover = g_bps_card_hover = -1;
    g_bps_sb_hover = 0;
    memset(g_bps_btn_hover, 0, sizeof g_bps_btn_hover);
    memset(g_bps_glow, 0, sizeof g_bps_glow);
    /* the switches start at their live positions (no slide-in on open) */
    for (int i = 0; i < 3; i++)
        g_bps_knob[i] = *bps_toggle_val(i) ? 1.0f : 0.0f;
    for (int i = 3; i < 8; i++) g_bps_knob[i] = 0.0f;
    bps_layout(0);

    /* the fonts (the live font-size setting scales this window too) */
    bps_fonts_recreate();

    /* the modal window, centered on the owner.  (r32) AdjustWindowRectEx
     * now accounts for WS_EX_DLGMODALFRAME — the r31 build called plain
     * AdjustWindowRect, so the modal frame's extra pixels came OUT of
     * the client and every fixed layout constant sat on an 880-intent
     * window that painted 872-ish. */
    RECT wr = { 0, 0, BPS_W, BPS_H };
    AdjustWindowRectEx(&wr, WS_POPUP | WS_CAPTION | WS_SYSMENU, FALSE,
                       WS_EX_DLGMODALFRAME);
    int ww = wr.right - wr.left, wh = wr.bottom - wr.top;
    int x = CW_USEDEFAULT, y = CW_USEDEFAULT;
    RECT ar; SystemParametersInfoW(SPI_GETWORKAREA, 0, &ar, 0);
    if (main && IsWindowVisible(main)) {
        RECT orr; GetWindowRect(main, &orr);
        x = orr.left + ((orr.right - orr.left) - ww) / 2;
        y = orr.top + ((orr.bottom - orr.top) - wh) / 2;
    } else {
        x = ar.left + ((ar.right - ar.left) - ww) / 2;
        y = ar.top + ((ar.bottom - ar.top) - wh) / 2;
    }
    if (x < ar.left) x = ar.left;
    if (y < ar.top) y = ar.top;

    HWND dlg = CreateWindowExW(
        WS_EX_DLGMODALFRAME, BPS_CLASS, L"BranPlayer",
        WS_POPUP | WS_CAPTION | WS_SYSMENU,
        x, y, ww, wh, main, NULL, GetModuleHandleW(NULL), NULL);
    if (!dlg) return;
    g_bps_hwnd = dlg;
    {
        RECT wrt, crt;
        GetWindowRect(dlg, &wrt);
        GetClientRect(dlg, &crt);
        stat_emit("settings: win=(%d,%d)-(%d,%d) client=%dx%d",
                  wrt.left, wrt.top, wrt.right, wrt.bottom,
                  crt.right - crt.left, crt.bottom - crt.top);
    }

    int owner_enabled = 0;
    if (main && GetCurrentThreadId()
        == GetWindowThreadProcessId(main, NULL)) {
        EnableWindow(main, FALSE);
        owner_enabled = 1;
    }
    ShowWindow(dlg, SW_SHOW);
    SetForegroundWindow(dlg);
    bpw_dark_caption(dlg);
    stat_emit("settings: window up (section General)");
#if defined(Z_DEBUG) || defined(BRAN_RIG)
    bps_rig_inject(dlg);
#endif

    /* the modal pump.  NO IsDialogMessageW anywhere in this pump: the
     * wizard's confirm popups lost their keyboard to it (the field's
     * "can't keyboard navigate the popup" bug -- IsDialogMessageW
     * consumes every key into dialog navigation semantics and the custom
     * popup's own WM_KEYDOWN never fires).  Here every message goes
     * straight to its window; the popup handles its own keys. */
    int done = 0;
    MSG msg;
    while (!done && GetMessageW(&msg, NULL, 0, 0) > 0) {
        if (!IsWindow(dlg)) { done = 1; break; }
        TranslateMessage(&msg);
        DispatchMessageW(&msg);
        if (!IsWindow(dlg)) done = 1;
    }
    if (g_bps_pop_hwnd && IsWindow(g_bps_pop_hwnd))
        DestroyWindow(g_bps_pop_hwnd);
    g_bps_pop_hwnd = NULL;
    if (g_bps_f_h1) DeleteObject(g_bps_f_h1);
    if (g_bps_f_h2) DeleteObject(g_bps_f_h2);
    if (g_bps_f_body) DeleteObject(g_bps_f_body);
    if (g_bps_f_btn) DeleteObject(g_bps_f_btn);
    if (g_bps_f_small) DeleteObject(g_bps_f_small);
    if (g_bps_f_bold) DeleteObject(g_bps_f_bold);
    g_bps_f_h1 = g_bps_f_h2 = g_bps_f_body = NULL;
    g_bps_f_btn = g_bps_f_small = g_bps_f_bold = NULL;
    g_bps_hwnd = NULL;
    if (owner_enabled && main && IsWindow(main))
        EnableWindow(main, TRUE);
    SetForegroundWindow(main ? main : dlg);
}

/* ==========================================================================
 * THE CONFIRM POPUPS (r32: the official notification look)
 * --------------------------------------------------------------------------
 * kind 0 (Cancel/Esc with changes): "Discard your changes?" [No][Yes]
 * kind 1 (X with changes):          "Save changes and exit?"
 *                                   [Yes][No][Cancel]
 * (r32) THE FIELD'S ORDER, verbatim: "Remove 'Your changes will be saved
 * if you choose Yes', make the notification look like the normal
 * notification window you'd see on BranPlayer" -- the popups are now the
 * BranPlayerErr design, one-for-one: the same field (28,28,32 through
 * bp_th), the REAL Windows IDI_WARNING glyph (LoadIconW -- "the icons
 * don't match the actual windows icons"), the same text column (x=68,
 * Segoe UI 13), the same flat glow buttons, NO subtitle line, and the
 * wizard's own button geometry.  The r31 build drew an invented accent
 * card with a custom red triangle, a promise-text subtitle, and a
 * button loop whose x-marched-left-by-the-gap bug stacked all three
 * buttons on the right edge (the field's "Yes" button with "Cancel"
 * overlapping it -- `x = b.left - gap` moved each button only 10px
 * left, so every button overlapped the last by 82px).
 * Keyboard contract unchanged: Tab / arrows, Enter/Space, Esc,
 * Y/N/C hotkeys. */
static HWND g_bps_pop_hwnd;
static int  g_bps_pop_kind;
static int  g_bps_pop_sel;         /* the focused button idx */
static int  g_bps_pop_hov;         /* the hovered button idx (-1 none) */
static RECT g_bps_pop_btnr[3];
static float g_bps_pop_glow[3];
static int   g_bps_pop_glow_on;
static swc_t g_bps_pop_canvas;

#define BPS_POP_CW 384            /* the client width (the notification's) */
#define BPS_POP_CH 122            /* 20 top + 32 glyph + 16 + 40 + 14     */

static int bps_pop_up(void) {
    return g_bps_pop_hwnd && IsWindow(g_bps_pop_hwnd);
}

static int bps_pop_nbtn(void) {
    return (g_bps_pop_kind == 1) ? 3 : 2;
}

/* the draw order, RIGHT to LEFT (Cancel rightmost on the 3-button card,
 * Yes rightmost on the 2-button card -- the notification's Okay seat) */
static int bps_pop_slot(int k) {
    return bps_pop_nbtn() - 1 - k;
}

static void bps_pop_step(void) {
    g_bps_pop_glow_on = 0;
    POINT pt; GetCursorPos(&pt);
    RECT wr; GetWindowRect(g_bps_pop_hwnd, &wr);
    POINT q = { pt.x - wr.left, pt.y - wr.top };
    int hov = -1;
    for (int i = 0; i < bps_pop_nbtn(); i++)
        if (PtInRect(&g_bps_pop_btnr[i], q)) hov = i;
    if (hov != g_bps_pop_hov) {
        g_bps_pop_hov = hov;
        InvalidateRect(g_bps_pop_hwnd, NULL, FALSE);
    }
    for (int i = 0; i < 3; i++) {
        float t = (hov == i) ? 1.0f : 0.0f;
        float g = g_bps_pop_glow[i];
        g += (t - g) * 0.28f;
        if ((t == 1 && g > 0.996f) || (t == 0 && g < 0.004f)) g = t;
        else g_bps_pop_glow_on = 1;
        g_bps_pop_glow[i] = g;
    }
}

static void bpsx_paint(HWND h, HDC dc) {
    RECT rc; GetClientRect(h, &rc);
    int W = rc.right - rc.left, H = rc.bottom - rc.top;
    if (W <= 0 || H <= 0) return;
    swc_init(&g_bps_pop_canvas, h, W, H);
    HDC mem = NULL;
    HBITMAP bm = NULL;
    HGDIOBJ obm = NULL;
    if (!g_bps_pop_canvas.d2d) {
        mem = CreateCompatibleDC(dc);
        bm = CreateCompatibleBitmap(dc, W, H);
        obm = SelectObject(mem, bm);
    }
    /* THE OFFICIAL NOTIFICATION FIELD (BranPlayerErr's own base) */
    swc_begin(&g_bps_pop_canvas, mem, W, H, bp_th(RGB(28, 28, 32)));
    swc_t *c = &g_bps_pop_canvas;

    /* THE REAL WINDOWS WARNING GLYPH -- LoadIconW(IDI_WARNING), the same
     * 32x32 DrawIconEx the error dialog paints at (18,20).  No custom
     * accent triangle, no invented geometry: the actual Windows icon. */
    {
        HICON ic = LoadIconW(NULL, (LPCWSTR)IDI_WARNING);
        if (ic) swc_icon_win(c, 18, 20, 32, ic);
    }

    /* the question -- the notification's text column, ONE line, no
     * subtitle (the field's order removed the promise text). */
    swc_text(c, 68, 18,
             g_bps_pop_kind == 1
                 ? L"Save changes and exit?"
                 : L"Discard your changes?",
             g_bps_f_body, bp_th(RGB(230, 230, 234)), 0, 1);

    /* the buttons -- the wizard's notification-card geometry, verbatim
     * (bpw_notify_paint: 92x28, 24px right margin, 10px gaps, 16px
     * bottom margin), one per slot, RIGHT to LEFT -- the r31 loop's
     * x-march bug is gone by construction: the slots are computed
     * independently. */
    {
        int bw = 92, bh = 28, gap = 10;
        int by = H - 16 - bh;
        for (int k = 0; k < bps_pop_nbtn(); k++) {
            int i = bps_pop_slot(k);
            int bx = W - 24 - bw - k * (bw + gap);
            RECT b = { bx, by, bx + bw, by + bh };
            g_bps_pop_btnr[i] = b;
            const wchar_t *lab =
                g_bps_pop_kind == 1
                    ? (i == 0 ? L"Yes" : i == 1 ? L"No" : L"Cancel")
                    : (i == 0 ? L"No" : L"Yes");
            int sel = (g_bps_pop_sel == i);
            /* sel: the warm face + accent frame + bright text; rest:
             * the wizard's steel ramp driven by the eased glow. */
            bps_draw_button(c, b, lab, sel ? 0 : 2, 1,
                            g_bps_pop_glow[i] > 0.5f, 0,
                            g_bps_pop_glow[i]);
        }
    }
    swc_end(c);
    if (!c->d2d && mem) {
        BitBlt(dc, 0, 0, W, H, mem, 0, 0, SRCCOPY);
        SelectObject(mem, obm);
        DeleteObject(bm);
        DeleteDC(mem);
    }
}

static void bpsx_press(int i);

static LRESULT CALLBACK bpsx_wndproc(HWND h, UINT m, WPARAM w, LPARAM l) {
    switch (m) {
    case WM_ERASEBKGND: return 1;
    case WM_TIMER:
        if ((UINT_PTR)w == 3) {
            bps_pop_step();
            if (g_bps_pop_glow_on) InvalidateRect(h, NULL, FALSE);
        }
        return 0;
    case WM_PAINT: {
        PAINTSTRUCT ps;
        HDC dc = BeginPaint(h, &ps);
        bpsx_paint(h, dc);
        EndPaint(h, &ps);
        return 0;
    }
    case WM_SETCURSOR: {
        POINT pt; GetCursorPos(&pt);
        RECT wr; GetWindowRect(h, &wr);
        POINT q = { pt.x - wr.left, pt.y - wr.top };
        for (int i = 0; i < bps_pop_nbtn(); i++)
            if (PtInRect(&g_bps_pop_btnr[i], q)) {
                SetCursor(LoadCursorW(NULL, (LPCWSTR)IDC_HAND));
                return TRUE;
            }
        break;
    }
    case WM_MOUSEMOVE:
        /* the timer drives the change-detected hover step (the r31
         * build invalidated on EVERY move -- a full repaint per pixel) */
        SetTimer(h, 3, 15, NULL);
        TrackMouseEvent(&(TRACKMOUSEEVENT){
            .cbSize = sizeof(TRACKMOUSEEVENT),
            .dwFlags = TME_LEAVE, .hwndTrack = h });
        return 0;
    case WM_MOUSELEAVE:
        memset(g_bps_pop_glow, 0, sizeof g_bps_pop_glow);
        g_bps_pop_hov = -1;
        InvalidateRect(h, NULL, FALSE);
        return 0;
    case WM_LBUTTONDOWN: {
        int x = GET_X_LPARAM(l), y = GET_Y_LPARAM(l);
        POINT q = { x, y };
        for (int i = 0; i < bps_pop_nbtn(); i++)
            if (PtInRect(&g_bps_pop_btnr[i], q)) {
                bpsx_press(i);
                return 0;
            }
        return 0;
    }
    case WM_KEYDOWN: {
        int nbtn = bps_pop_nbtn();
        if (w == VK_LEFT || w == VK_UP) {
            g_bps_pop_sel = (g_bps_pop_sel + nbtn - 1) % nbtn;
            InvalidateRect(h, NULL, FALSE);
            return 0;
        }
        if (w == VK_RIGHT || w == VK_DOWN || w == VK_TAB) {
            g_bps_pop_sel = (g_bps_pop_sel + 1) % nbtn;
            InvalidateRect(h, NULL, FALSE);
            return 0;
        }
        if (w == VK_RETURN) { bpsx_press(g_bps_pop_sel); return 0; }
        if (w == VK_ESCAPE) {
            DestroyWindow(h);          /* dismiss: keep editing */
            return 0;
        }
        if (w == 'Y' || w == 'y') {
            bpsx_press(g_bps_pop_kind == 1 ? 0 : 1);
            return 0;
        }
        if (w == 'N' || w == 'n') {
            bpsx_press(g_bps_pop_kind == 1 ? 1 : 0);
            return 0;
        }
        if ((w == 'C' || w == 'c') && g_bps_pop_kind == 1) {
            DestroyWindow(h);
            return 0;
        }
        if (w == VK_SPACE) { bpsx_press(g_bps_pop_sel); return 0; }
        return 0;
    }
    case WM_CLOSE:
        DestroyWindow(h);              /* the X glyph: dismiss (safe) */
        return 0;
    case WM_DESTROY:
        KillTimer(h, 3);
        swc_free(&g_bps_pop_canvas);
        g_bps_pop_hwnd = NULL;
        if (g_bps_hwnd && IsWindow(g_bps_hwnd)) SetFocus(g_bps_hwnd);
        return 0;
    }
    return DefWindowProcW(h, m, w, l);
}

/* the popup button actions */
static void bpsx_press(int i) {
    HWND h = g_bps_pop_hwnd;
    if (!h) return;
    if (g_bps_pop_kind == 0) {
        /* [No][Yes]: Yes = discard + close */
        if (i == 1) {
            DestroyWindow(h);
            stat_emit("settings: CANCEL confirmed -- changes discarded");
            DestroyWindow(g_bps_hwnd);
        } else {
            DestroyWindow(h);
        }
    } else {
        /* [Yes][No][Cancel] */
        if (i == 0) {                  /* Yes: save + exit */
            DestroyWindow(h);
            if (bps_dirty()) {
                bp_settings_apply(&g_set_edit);
            }
            stat_emit("settings: X confirmed -- saved + exit");
            DestroyWindow(g_bps_hwnd);
        } else if (i == 1) {           /* No: discard + exit */
            DestroyWindow(h);
            stat_emit("settings: X confirmed -- discarded + exit");
            DestroyWindow(g_bps_hwnd);
        } else {
            DestroyWindow(h);          /* Cancel: keep editing */
        }
    }
}

static void bps_pop_create(int kind) {
    if (bps_pop_up()) {
        SetForegroundWindow(g_bps_pop_hwnd);
        return;
    }
    static int cls = 0;
    if (!cls) {
        WNDCLASSW wc = {0};
        wc.lpfnWndProc = bpsx_wndproc;
        wc.hInstance = GetModuleHandleW(NULL);
        wc.lpszClassName = BPSX_CLASS;
        wc.hCursor = LoadCursor(NULL, IDC_ARROW);
        wc.hIcon = LoadIconW(GetModuleHandleW(NULL),
                             MAKEINTRESOURCEW(1));
        wc.hbrBackground = NULL;
        if (!RegisterClassW(&wc)) return;
        cls = 1;
    }
    g_bps_pop_kind = kind;
    /* the safe default focus: No on the discard confirm, Yes on the
     * save-changes confirm (the conventional green path) */
    g_bps_pop_sel = 0;
    memset(g_bps_pop_glow, 0, sizeof g_bps_pop_glow);
    g_bps_pop_hov = -1;
    /* (r32) the client size is EXPLICIT and the window size comes from
     * AdjustWindowRectEx (the r31 build passed a 448x164 WINDOW size to
     * CreateWindowEx and let the DLGMODALFRAME + caption eat into the
     * client the paint was laid out for). */
    RECT fr = { 0, 0, BPS_POP_CW, BPS_POP_CH };
    AdjustWindowRectEx(&fr, WS_POPUP | WS_CAPTION | WS_SYSMENU, FALSE,
                       WS_EX_DLGMODALFRAME);
    int ww = fr.right - fr.left, wh = fr.bottom - fr.top;
    RECT wr; GetWindowRect(g_bps_hwnd, &wr);
    int wx = wr.left + ((wr.right - wr.left) - ww) / 2;
    int wy = wr.top + 66;
    HWND h = CreateWindowExW(WS_EX_DLGMODALFRAME, BPSX_CLASS,
                             L"BranPlayer",
                             WS_POPUP | WS_CAPTION | WS_SYSMENU,
                             wx, wy, ww, wh, g_bps_hwnd, NULL,
                             GetModuleHandleW(NULL), NULL);
    if (!h) return;
    bpw_dark_caption(h);
    g_bps_pop_hwnd = h;
    ShowWindow(h, SW_SHOW);
    SetFocus(h);
    InvalidateRect(g_bps_hwnd, NULL, FALSE);
    stat_emit("settings: popup up (kind=%d)", kind);
}


/* ==========================================================================
 * THE RIG HOOKS (BRAN_RIG / Z_DEBUG builds only)
 * --------------------------------------------------------------------------
 * BRAN_AT_STGKEYS="t:vk,..."  post real WM_KEYDOWN/UP pairs to the
 *                             settings window (or its popup when one is
 *                             up) after t ms; "t:s" captures the whole
 *                             screen as <prefix>_stg_NNN.bmp.  Drives the
 *                             full keyboard contract under wine.
 * ========================================================================== */
#if defined(Z_DEBUG) || defined(BRAN_RIG)
static void bps_rig_shot(void) {
    const char *prefix = getenv("BRAN_AUTOTEST");
    if (!prefix || !*prefix) return;
    int w = GetSystemMetrics(SM_CXSCREEN);
    int h = GetSystemMetrics(SM_CYSCREEN);
    if (w <= 0 || h <= 0) return;
    HDC wnd = GetDC(NULL);
    HDC mem = CreateCompatibleDC(wnd);
    BITMAPINFO bi;
    memset(&bi, 0, sizeof bi);
    bi.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
    bi.bmiHeader.biWidth = w;
    bi.bmiHeader.biHeight = -h;
    bi.bmiHeader.biPlanes = 1;
    bi.bmiHeader.biBitCount = 32;
    bi.bmiHeader.biCompression = BI_RGB;
    void *bits = NULL;
    HBITMAP bm = CreateDIBSection(mem, &bi, DIB_RGB_COLORS, &bits,
                                  NULL, 0);
    if (!bm) { DeleteDC(mem); ReleaseDC(NULL, wnd); return; }
    HBITMAP obm = (HBITMAP)SelectObject(mem, bm);
    BitBlt(mem, 0, 0, w, h, wnd, 0, 0, SRCCOPY);
    char path[600];
    static int s_n = 0;
    snprintf(path, sizeof path, "%s_stg_%03d.bmp", prefix, ++s_n);
    FILE *f = fopen(path, "wb");
    if (f) {
        int rs = (w * 3 + 3) & ~3;
        int data_sz = rs * h;
        fputc('B', f); fputc('M', f);
        fwrite(&(int){14 + 40 + data_sz}, 4, 1, f);
        fwrite(&(int){0}, 4, 1, f);
        fwrite(&(int){14 + 40}, 4, 1, f);
        fwrite(&(int){40}, 4, 1, f);
        fwrite(&w, 4, 1, f);
        fwrite(&h, 4, 1, f);
        fwrite(&(short){1}, 2, 1, f);
        fwrite(&(short){24}, 2, 1, f);
        fwrite(&(int){0}, 4, 1, f);
        fwrite(&data_sz, 4, 1, f);
        fwrite(&(int){2835}, 4, 1, f);
        fwrite(&(int){2835}, 4, 1, f);
        fwrite(&(int){0}, 4, 1, f);
        fwrite(&(int){0}, 4, 1, f);
        const uint8_t *px = (const uint8_t *)bits;
        /* (r30 FIX) a positive-height BMP stores rows BOTTOM-UP; this
         * writer fed them TOP-DOWN, so every captured frame read
         * vertically mirrored.  Rows now emit bottom-up. */
        for (int yy = h - 1; yy >= 0; yy--) {
            for (int xx = 0; xx < w; xx++) {
                const uint8_t *p = px + (size_t)yy * w * 4
                                 + (size_t)xx * 4;
                fputc(p[0], f);
                fputc(p[1], f);
                fputc(p[2], f);
            }
            for (int xx = w * 3; xx < rs; xx++) fputc(0, f);
        }
        fclose(f);
    }
    SelectObject(mem, obm);
    DeleteObject(bm);
    DeleteDC(mem);
    ReleaseDC(NULL, wnd);
}

static DWORD WINAPI bps_rig_keys_thread(void *p) {
    (void)p;
    const char *ks = getenv("BRAN_AT_STGKEYS");
    if (!ks || !*ks) return 0;
    const char *q = ks;
    DWORD start = GetTickCount();
    while (*q) {
        while (*q == ' ' || *q == '\t') q++;   /* tolerate spaces
                                                 * between entries */
        if (!*q) break;
        DWORD t = 0;
        while (*q >= '0' && *q <= '9')
            t = t * 10 + (DWORD)(*q++ - '0');
        if (*q != ':') break;
        q++;
        if (*q == 's' && (q[1] == ',' || !q[1])) {
            q++;
            if (*q == ',') q++;
            DWORD now = GetTickCount() - start;
            if (t > now) Sleep(t - now);
            stat_emit("Sstg: shot");
            bps_rig_shot();
            continue;
        }
        /* "t:cX" -- the CTRL CHORD: a REAL keybd_event Ctrl (the async
         * keyboard state GetKeyState reads) wrapped around the posted
         * key, so the wndproc's Ctrl+P / Ctrl+M mutual-exclusion checks
         * fire exactly as a hand would type them */
        int chord = 0;
        if (*q == 'c' && q[1] && q[1] != ',') { chord = 1; q++; }
        DWORD vk = 0;
        for (;;) {
            if (*q >= '0' && *q <= '9')
                vk = vk * 16 + (DWORD)(*q++ - '0');
            else if (*q >= 'a' && *q <= 'f')
                vk = vk * 16 + (DWORD)(*q++ - 'a' + 10);
            else if (*q >= 'A' && *q <= 'F')
                vk = vk * 16 + (DWORD)(*q++ - 'A' + 10);
            else break;
        }
        while (*q == ' ') q++;
        if (*q == ',') q++;
        DWORD now = GetTickCount() - start;
        if (t > now) Sleep(t - now);
        if (!g_bps_hwnd || !IsWindow(g_bps_hwnd)) break;
        HWND dst = g_bps_hwnd;
        if (bps_pop_up()) dst = g_bps_pop_hwnd;
        /* the ctrl-chord posts: "t:kP" posts Ctrl+P (the rig can't hold
         * real modifier state through PostMessage) */
        stat_emit("Sstg: key vk=%lX%s -> 0x%p", (unsigned long)vk,
                  chord ? " (ctrl)" : "", (void *)dst);
        if (chord) {
            /* the REAL-input chord: a posted key never updates the
             * SYNCHRONOUS keyboard state GetKeyState reads, so the
             * whole chord rides keybd_event (genuine async state; the
             * FOCUSED window -- the settings window or its popup --
             * receives the real WM_KEYDOWN, exactly as a hand would
             * type Ctrl+M / Ctrl+P). */
            keybd_event(VK_CONTROL, 0, 0, 0);
            Sleep(30);
            keybd_event((BYTE)vk, 0, 0, 0);
            keybd_event((BYTE)vk, 0, KEYEVENTF_KEYUP, 0);
            Sleep(30);
            keybd_event(VK_CONTROL, 0, KEYEVENTF_KEYUP, 0);
        } else {
            PostMessageW(dst, WM_KEYDOWN, (WPARAM)vk, 0);
            PostMessageW(dst, WM_KEYUP, (WPARAM)vk, 0);
        }
    }
    return 0;
}

static void bps_rig_inject(HWND dlg) {
    (void)dlg;
    const char *ks = getenv("BRAN_AT_STGKEYS");
    if (ks && *ks) {
        HANDLE t = CreateThread(NULL, 0, bps_rig_keys_thread, NULL, 0,
                                NULL);
        if (t) CloseHandle(t);
        stat_emit("Sstg: key pump armed");
    }
}
#endif /* Z_DEBUG || BRAN_RIG */

