/* ==========================================================================
 * bran_d2d.c -- the Settings window's Direct2D canvas (the v1.0.6 r31
 * UI rewrite).
 * --------------------------------------------------------------------------
 * The brief for this round: "design actual good icons with Direct2D ...
 * make the UI look good, as good as it can get with Direct2D".
 *
 * WHAT THIS IS
 *   A tiny retained-mode drawing surface with TWO rasterizers behind one
 *   API:
 *
 *     - The Direct2D backend (the default): a private ID2D1Factory and a
 *       GDI-compatible ID2D1HwndRenderTarget on the settings window.
 *       Every shape is a real D2D primitive (FillRoundedRectangle,
 *       FillEllipse, DrawLine with a round-cap stroke style, gradient
 *       brushes), so edges are coverage-antialiased at any DPI and
 *       gradients are smooth at any size.  This is the lane that makes
 *       the icons and the theme previews look like a designed UI rather
 *       than a GDI sketch.
 *
 *     - The GDI backend (the automatic fallback when D2D cannot start --
 *       a headless session, a broken driver, an RDP edge case): the same
 *       geometry through the app's own hand-rolled AA helpers
 *       (FillCircleAA / FillAARoundRect / DrawAALine / FrameRoundRect).
 *       The window is never blank.
 *
 *   Both backends draw the SAME command list, so the GDI lane is a true
 *   preview of the D2D lane (and the rig's screenshot path can verify
 *   either one).
 *
 * TEXT
 *   Text is drawn with GDI ClearType in BOTH lanes, on the D2D target's
 *   ID2D1GdiInteropRenderTarget DC.  Two reasons: (1) ClearType on a
 *   known-opaque surface is the sharpest UI text Windows can produce,
 *   and (2) it keeps the app's existing Segoe UI font stack and the
 *   settings' own font-size scaling (bpfs) -- the text a user sees in
 *   the settings window is measured by the very same GDI metrics the
 *   layout uses, so nothing can drift.
 *   Text commands are QUEUED and flushed once per frame, after every
 *   shape: a label is never overdrawn by a later primitive.
 *
 * THE ICONS
 *   Three sidebar icons (gear / palette / flask) drawn as real vector
 *   geometry on a 20x20 grid with a consistent 1.7px stroke and round
 *   caps/joins.  The gear is a true cog silhouette (8 flat-topped teeth
 *   on root arcs) plus a hub ring -- not the old "ring with spokes".
 * ========================================================================== */

/* ---- the app's own AA helpers (defined later in this TU) ------------- */
static void FillCircleAA(HDC hdc, int cx, int cy, int r, COLORREF c);
static void FillAARoundRect(HDC hdc, int x, int y, int w, int h, int r, COLORREF c);
static void FillAARect(HDC hdc, int x, int y, int w, int h, COLORREF c);
static void FrameRoundRect(HDC hdc, int x, int y, int w, int h, int r,
                           COLORREF c, int t);
static void DrawAALine(HDC hdc, int x1, int y1, int x2, int y2, int thick,
                       COLORREF c);
static void GradientRectV(HDC hdc, int x, int y, int w, int h,
                          COLORREF top, COLORREF bot);

#define SWC_PI 3.14159265358979323846

/* the brush cache: a settings frame touches ~40 colors; 96 slots and a
 * linear probe keeps the per-frame CreateSolidColorBrush count at zero
 * after the first paint. */
#define SWC_BRUSHES 96

typedef struct {
    int      d2d;              /* 1 = the D2D backend is live */
    HWND     hwnd;
    int      w, h;
    HDC      gdi;              /* the fallback DC (the paint memdc) */
    COLORREF field;            /* the frame's base color (the GDI lane's
                              * translucent-fill preblend target) */

    ID2D1Factory          *factory;
    ID2D1HwndRenderTarget *rt;
    ID2D1GdiInteropRenderTarget *gi;
    ID2D1StrokeStyle      *stroke_round;   /* round cap, round join */
    ID2D1StrokeStyle      *stroke_flat;    /* flat cap (hairlines) */

    struct { COLORREF c; float a; ID2D1SolidColorBrush *b; } br[SWC_BRUSHES];
    int br_n;

    /* the per-frame text queue (flushed after every shape) */
    struct {
        int      x, y;
        int      align;        /* 0 left, 1 center, 2 right */
        int      vcenter;      /* 1 = y is the row center, not the top */
        HFONT    font;
        COLORREF col;
        wchar_t  s[160];
    } tx[256];
    int tx_n;

    /* the per-frame GDI-icon queue (a real HICON -- e.g. the Windows
     * IDI_WARNING -- blitted onto the interop DC before the text, so
     * a system icon can never be overdrawn by a later shape either) */
    struct {
        int    x, y, size;
        HICON  ic;
    } ic[8];
    int ic_n;
} swc_t;

/* ---- color helpers ------------------------------------------------------ */
static float swc_cvr(int v) { return (float)v / 255.0f; }

static D2D1_COLOR_F swc_col(COLORREF c, float a) {
    D2D1_COLOR_F f;
    f.r = swc_cvr(GetRValue(c));
    f.g = swc_cvr(GetGValue(c));
    f.b = swc_cvr(GetBValue(c));
    f.a = a;
    return f;
}

static ID2D1SolidColorBrush *swc_brush(swc_t *c, COLORREF col, float a) {
    if (!c->rt) return NULL;
    for (int i = 0; i < c->br_n; i++)
        if (c->br[i].c == col && c->br[i].a == a) return c->br[i].b;
    if (c->br_n >= SWC_BRUSHES) return NULL;
    ID2D1SolidColorBrush *b = NULL;
    D2D1_COLOR_F cf = swc_col(col, a);
    if (FAILED(ID2D1RenderTarget_CreateSolidColorBrush(
            (ID2D1RenderTarget *)c->rt, &cf, NULL, &b)) || !b)
        return NULL;
    c->br[c->br_n].c = col;
    c->br[c->br_n].a = a;
    c->br[c->br_n].b = b;
    c->br_n++;
    return b;
}

/* ---- lifecycle ---------------------------------------------------------- */
static void swc_free(swc_t *c) {
    if (!c) return;
    for (int i = 0; i < c->br_n; i++)
        if (c->br[i].b) ID2D1SolidColorBrush_Release(c->br[i].b);
    c->br_n = 0;
    if (c->stroke_round) { ID2D1StrokeStyle_Release(c->stroke_round); c->stroke_round = NULL; }
    if (c->stroke_flat)  { ID2D1StrokeStyle_Release(c->stroke_flat);  c->stroke_flat = NULL; }
    if (c->gi)  { ID2D1GdiInteropRenderTarget_Release(c->gi); c->gi = NULL; }
    if (c->rt)  { ID2D1RenderTarget_Release((ID2D1RenderTarget *)c->rt); c->rt = NULL; }
    if (c->factory) { ID2D1Factory_Release(c->factory); c->factory = NULL; }
}

/* Create (or re-create) the D2D target for a new pixel size.  Returns 0
 * when D2D is unavailable -- the caller then paints through the GDI
 * backend (the same command list, the app's AA helpers). */
static int swc_init(swc_t *c, HWND hwnd, int w, int h) {
    if (c->rt && c->w == w && c->h == h && c->hwnd == hwnd && c->d2d)
        return 1;
    if (c->rt) {
        if (c->gi) { ID2D1GdiInteropRenderTarget_Release(c->gi); c->gi = NULL; }
        ID2D1RenderTarget_Release((ID2D1RenderTarget *)c->rt);
        c->rt = NULL;
    }
    if (!c->factory) {
        ID2D1Factory *f = NULL;
        if (FAILED(D2D1CreateFactory(D2D1_FACTORY_TYPE_SINGLE_THREADED,
                                     &IID_ID2D1Factory, NULL,
                                     (void **)&f)) || !f)
            return 0;
        c->factory = f;
    }
    if (!c->stroke_round) {
        D2D1_STROKE_STYLE_PROPERTIES sp;
        ZeroMemory(&sp, sizeof sp);
        sp.startCap = D2D1_CAP_STYLE_ROUND;
        sp.endCap = D2D1_CAP_STYLE_ROUND;
        sp.dashCap = D2D1_CAP_STYLE_ROUND;
        sp.lineJoin = D2D1_LINE_JOIN_ROUND;
        sp.miterLimit = 4.0f;
        sp.dashStyle = D2D1_DASH_STYLE_SOLID;
        sp.dashOffset = 0.0f;
        ID2D1Factory_CreateStrokeStyle(c->factory, &sp, NULL, 0,
                                       &c->stroke_round);
    }
    if (!c->stroke_flat) {
        D2D1_STROKE_STYLE_PROPERTIES sp;
        ZeroMemory(&sp, sizeof sp);
        sp.startCap = D2D1_CAP_STYLE_FLAT;
        sp.endCap = D2D1_CAP_STYLE_FLAT;
        sp.dashCap = D2D1_CAP_STYLE_FLAT;
        sp.lineJoin = D2D1_LINE_JOIN_ROUND;
        sp.miterLimit = 4.0f;
        sp.dashStyle = D2D1_DASH_STYLE_SOLID;
        sp.dashOffset = 0.0f;
        ID2D1Factory_CreateStrokeStyle(c->factory, &sp, NULL, 0,
                                       &c->stroke_flat);
    }
    D2D1_RENDER_TARGET_PROPERTIES rtp;
    ZeroMemory(&rtp, sizeof rtp);
    rtp.type = D2D1_RENDER_TARGET_TYPE_DEFAULT;
    rtp.pixelFormat.format = DXGI_FORMAT_B8G8R8A8_UNORM;
    rtp.pixelFormat.alphaMode = D2D1_ALPHA_MODE_PREMULTIPLIED;
    rtp.dpiX = 96; rtp.dpiY = 96;
    rtp.usage = D2D1_RENDER_TARGET_USAGE_GDI_COMPATIBLE;

    D2D1_HWND_RENDER_TARGET_PROPERTIES htp;
    htp.hwnd = hwnd;
    htp.pixelSize.width = (UINT32)(w > 0 ? w : 1);
    htp.pixelSize.height = (UINT32)(h > 0 ? h : 1);
    htp.presentOptions = D2D1_PRESENT_OPTIONS_NONE;

    ID2D1HwndRenderTarget *rt = NULL;
    HRESULT hr = ID2D1Factory_CreateHwndRenderTarget(c->factory, &rtp, &htp, &rt);
    if (FAILED(hr) || !rt) {
        c->d2d = 0;
        return 0;
    }
    /* the brushes belonged to the previous target */
    for (int i = 0; i < c->br_n; i++)
        if (c->br[i].b) ID2D1SolidColorBrush_Release(c->br[i].b);
    c->br_n = 0;
    c->rt = rt;
    c->hwnd = hwnd;
    c->w = w; c->h = h;
    c->gi = NULL;
    ID2D1HwndRenderTarget_QueryInterface(rt, &IID_ID2D1GdiInteropRenderTarget,
                                         (void **)&c->gi);
    c->d2d = 1;
    return 1;
}

/* ---- frame -------------------------------------------------------------- */
static void swc_flush_text(swc_t *c);          /* fwd */
static void swc_flush_icons(swc_t *c, HDC dc) {
    for (int i = 0; i < c->ic_n; i++) {
        if (c->ic[i].size > 0 && c->ic[i].ic)
            DrawIconEx(dc, c->ic[i].x, c->ic[i].y, c->ic[i].ic,
                       c->ic[i].size, c->ic[i].size, 0, NULL, DI_NORMAL);
    }
    c->ic_n = 0;
}

static void swc_begin(swc_t *c, HDC gdi_dc, int w, int h, COLORREF bg) {
    c->gdi = gdi_dc;
    c->field = bg;
    c->w = w; c->h = h;
    c->tx_n = 0;
    c->ic_n = 0;
    if (c->d2d && c->rt) {
        ID2D1RenderTarget_BeginDraw((ID2D1RenderTarget *)c->rt);
        D2D1_COLOR_F clear = swc_col(bg, 1.0f);
        ID2D1RenderTarget_Clear((ID2D1RenderTarget *)c->rt, &clear);
    } else if (gdi_dc) {
        RECT r = { 0, 0, w, h };
        HBRUSH b = CreateSolidBrush(bg);
        FillRect(gdi_dc, &r, b);
        DeleteObject(b);
    }
}

static void swc_flush_text(swc_t *c) {
    if (!c->tx_n && !c->ic_n) return;
    HDC dc = NULL;
    int release = 0;
    if (c->d2d && c->gi && c->rt) {
        ID2D1GdiInteropRenderTarget_GetDC(c->gi, D2D1_DC_INITIALIZE_MODE_COPY, &dc);
        release = 1;
    } else {
        dc = c->gdi;
    }
    if (!dc) { c->tx_n = 0; c->ic_n = 0; return; }
    swc_flush_icons(c, dc);
    if (!c->tx_n) {
        if (release && c->gi) ID2D1GdiInteropRenderTarget_ReleaseDC(c->gi, NULL);
        return;
    }
    SetBkMode(dc, TRANSPARENT);
    for (int i = 0; i < c->tx_n; i++) {
        int n = (int)wcslen(c->tx[i].s);
        if (!n) continue;
        HFONT of = (HFONT)SelectObject(dc, c->tx[i].font);
        SetTextColor(dc, c->tx[i].col);
        SIZE sz = { 0, 0 };
        GetTextExtentPoint32W(dc, c->tx[i].s, n, &sz);
        int x = c->tx[i].x;
        if (c->tx[i].align == 1) x -= sz.cx / 2;
        else if (c->tx[i].align == 2) x -= sz.cx;
        int y = c->tx[i].y;
        if (c->tx[i].vcenter) y -= sz.cy / 2;
        TextOutW(dc, x, y, c->tx[i].s, n);
        SelectObject(dc, of);
    }
    if (release && c->gi) ID2D1GdiInteropRenderTarget_ReleaseDC(c->gi, NULL);
    c->tx_n = 0;
}

static void swc_end(swc_t *c) {
    swc_flush_text(c);
    if (c->d2d && c->rt)
        ID2D1RenderTarget_EndDraw((ID2D1RenderTarget *)c->rt, NULL, NULL);
}

/* ---- primitives --------------------------------------------------------- */
static void swc_round(swc_t *c, float x, float y, float w, float h,
                      float r, COLORREF col, float a) {
    if (w <= 0 || h <= 0) return;
    if (r > w / 2) r = w / 2;
    if (r > h / 2) r = h / 2;
    if (c->d2d && c->rt) {
        D2D1_ROUNDED_RECT rr;
        rr.rect.left = x; rr.rect.top = y;
        rr.rect.right = x + w; rr.rect.bottom = y + h;
        rr.radiusX = r; rr.radiusY = r;
        ID2D1RenderTarget_FillRoundedRectangle((ID2D1RenderTarget *)c->rt,
            &rr, (ID2D1Brush *)swc_brush(c, col, a));
        return;
    }
    if (!c->gdi) return;
    if (a < 0.999f) {
        /* the GDI fallback pre-blends against the window field (the
         * frame's real base color -- the r31 build hard-coded a stale
         * field and every soft shadow carried a one-level color step) */
        int fr = GetRValue(c->field), fg = GetGValue(c->field),
            fb = GetBValue(c->field);
        int r2 = GetRValue(col), g2 = GetGValue(col), b2 = GetBValue(col);
        COLORREF blend = RGB((int)(fr + (r2 - fr) * a),
                             (int)(fg + (g2 - fg) * a),
                             (int)(fb + (b2 - fb) * a));
        FillAARoundRect(c->gdi, (int)x, (int)y, (int)w, (int)h, (int)r, blend);
        return;
    }
    FillAARoundRect(c->gdi, (int)x, (int)y, (int)w, (int)h, (int)r, col);
}

static void swc_round_stroke(swc_t *c, float x, float y, float w, float h,
                             float r, COLORREF col, float width) {
    if (w <= 0 || h <= 0) return;
    if (r > w / 2) r = w / 2;
    if (r > h / 2) r = h / 2;
    if (c->d2d && c->rt) {
        D2D1_ROUNDED_RECT rr;
        rr.rect.left = x + width / 2; rr.rect.top = y + width / 2;
        rr.rect.right = x + w - width / 2; rr.rect.bottom = y + h - width / 2;
        rr.radiusX = r > width / 2 ? r - width / 2 : 0;
        rr.radiusY = rr.radiusX;
        ID2D1RenderTarget_DrawRoundedRectangle((ID2D1RenderTarget *)c->rt,
            &rr, (ID2D1Brush *)swc_brush(c, col, 1.0f), width,
            c->stroke_round);
        return;
    }
    if (!c->gdi) return;
    FrameRoundRect(c->gdi, (int)x, (int)y, (int)w, (int)h, (int)r, col,
                   (int)(width + 0.5f));
}

static void swc_circle(swc_t *c, float cx, float cy, float r, COLORREF col) {
    if (r <= 0) return;
    if (c->d2d && c->rt) {
        D2D1_ELLIPSE e;
        e.point.x = cx; e.point.y = cy; e.radiusX = r; e.radiusY = r;
        ID2D1RenderTarget_FillEllipse((ID2D1RenderTarget *)c->rt, &e,
            (ID2D1Brush *)swc_brush(c, col, 1.0f));
        return;
    }
    if (c->gdi) FillCircleAA(c->gdi, (int)(cx + 0.5f), (int)(cy + 0.5f),
                             (int)(r + 0.5f), col);
}

/* ---- the GDI AA discipline ------------------------------------------------
 * A shape is rasterized at 4x as a white-on-black coverage mask, the mask
 * is box-filtered down to a per-pixel alpha, and the result is AlphaBlended
 * once.  (The magenta colorkey the app's older helpers use leaves pink
 * fringes on every AA edge once HALFTONE mixes the key into the coverage;
 * a real alpha mask has no key to leak.) */
#define SWC_SS 4
typedef struct {
    HDC dc; HBITMAP bm; HGDIOBJ ob;
    unsigned char *bits;
    int w, h;
} swc_ss_t;

static int swc_ss_begin(swc_ss_t *b, HDC ref, int w, int h) {
    b->dc = NULL; b->bm = NULL; b->ob = NULL; b->bits = NULL;
    if (w <= 0 || h <= 0) return 0;
    HDC dc = CreateCompatibleDC(ref);
    BITMAPINFO bi;
    ZeroMemory(&bi, sizeof bi);
    bi.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
    bi.bmiHeader.biWidth = w * SWC_SS;
    bi.bmiHeader.biHeight = -h * SWC_SS;
    bi.bmiHeader.biPlanes = 1;
    bi.bmiHeader.biBitCount = 32;
    bi.bmiHeader.biCompression = BI_RGB;
    void *bits = NULL;
    HBITMAP bm = CreateDIBSection(dc, &bi, DIB_RGB_COLORS, &bits, NULL, 0);
    if (!bm || !bits) {
        if (bm) DeleteObject(bm);
        DeleteDC(dc);
        return 0;
    }
    b->dc = dc; b->bm = bm; b->bits = (unsigned char *)bits;
    b->ob = SelectObject(dc, bm);
    b->w = w; b->h = h;
    memset(bits, 0, (size_t)w * SWC_SS * h * SWC_SS * 4);
    return 1;
}

/* the mask is white-on-black: the red channel IS the coverage */
static void swc_ss_end(swc_ss_t *b, HDC dst, int x, int y, COLORREF col) {
    int W = b->w * SWC_SS, H = b->h * SWC_SS;
    unsigned char *bits = b->bits;
    int cr = GetRValue(col), cg = GetGValue(col), cb = GetBValue(col);
    for (int py = 0; py < b->h; py++) {
        for (int px = 0; px < b->w; px++) {
            int sum = 0;
            for (int sy = 0; sy < SWC_SS; sy++) {
                const unsigned char *row = bits
                    + ((size_t)(py * SWC_SS + sy) * (size_t)W
                       + (size_t)(px * SWC_SS)) * 4;
                for (int sx = 0; sx < SWC_SS; sx++)
                    sum += row[sx * 4];     /* red = coverage */
            }
            int a = sum / (SWC_SS * SWC_SS);
            unsigned char *p = bits + ((size_t)py * (size_t)b->w + px) * 4;
            if (a <= 0) {
                p[0] = p[1] = p[2] = p[3] = 0;
            } else {
                p[0] = (unsigned char)(cb * a / 255);   /* premultiplied */
                p[1] = (unsigned char)(cg * a / 255);
                p[2] = (unsigned char)(cr * a / 255);
                p[3] = (unsigned char)a;
            }
        }
    }
    BLENDFUNCTION bf;
    bf.BlendOp = AC_SRC_OVER;
    bf.BlendFlags = 0;
    bf.SourceConstantAlpha = 255;
    bf.AlphaFormat = AC_SRC_ALPHA;
    AlphaBlend(dst, x, y, b->w, b->h, b->dc, 0, 0, b->w, b->h, bf);
    SelectObject(b->dc, b->ob);
    DeleteObject(b->bm);
    DeleteDC(b->dc);
}

static void swc_ring(swc_t *c, float cx, float cy, float r, float width,
                     COLORREF col) {
    if (r <= 0) return;
    if (c->d2d && c->rt) {
        D2D1_ELLIPSE e;
        e.point.x = cx; e.point.y = cy; e.radiusX = r; e.radiusY = r;
        ID2D1RenderTarget_DrawEllipse((ID2D1RenderTarget *)c->rt, &e,
            (ID2D1Brush *)swc_brush(c, col, 1.0f), width, c->stroke_round);
        return;
    }
    if (!c->gdi) return;
    /* the GDI twin: a thick-pen ellipse rasterized at 4x and blitted
     * down through the magenta key (the app's own AA discipline) */
    int R = (int)(r + width + 2);
    int sz = R * 2 + 4;
    swc_ss_t b;
    if (!swc_ss_begin(&b, c->gdi, sz, sz)) return;
    HPEN pen = CreatePen(PS_SOLID, (int)(width * SWC_SS + 0.5f), col);
    HPEN op = (HPEN)SelectObject(b.dc, pen);
    HBRUSH nb = (HBRUSH)GetStockObject(NULL_BRUSH);
    HBRUSH ob = (HBRUSH)SelectObject(b.dc, nb);
    int cc = (int)(r * SWC_SS + 0.5f);
    Ellipse(b.dc, sz * SWC_SS / 2 - cc, sz * SWC_SS / 2 - cc,
                 sz * SWC_SS / 2 + cc, sz * SWC_SS / 2 + cc);
    SelectObject(b.dc, ob);
    SelectObject(b.dc, op);
    DeleteObject(pen);
    swc_ss_end(&b, c->gdi, (int)(cx - sz / 2 + 0.5f), (int)(cy - sz / 2 + 0.5f), col);
}

static void swc_line(swc_t *c, float x1, float y1, float x2, float y2,
                     float width, COLORREF col) {
    if (c->d2d && c->rt) {
        D2D1_POINT_2F a, b;
        a.x = x1; a.y = y1; b.x = x2; b.y = y2;
        ID2D1RenderTarget_DrawLine((ID2D1RenderTarget *)c->rt, a, b,
            (ID2D1Brush *)swc_brush(c, col, 1.0f), width, c->stroke_round);
        return;
    }
    if (c->gdi) DrawAALine(c->gdi, (int)(x1 + 0.5f), (int)(y1 + 0.5f),
                           (int)(x2 + 0.5f), (int)(y2 + 0.5f),
                           (int)(width + 0.5f), col);
}

/* a vertical gradient fill (the theme cards' ambient glow, the buttons) */
static void swc_grad_v(swc_t *c, float x, float y, float w, float h,
                       COLORREF top, COLORREF bot) {
    if (w <= 0 || h <= 0) return;
    if (c->d2d && c->rt) {
        D2D1_GRADIENT_STOP st[2];
        st[0].position = 0.0f; st[0].color = swc_col(top, 1.0f);
        st[1].position = 1.0f; st[1].color = swc_col(bot, 1.0f);
        ID2D1GradientStopCollection *coll = NULL;
        if (FAILED(((ID2D1RenderTarget *)c->rt)->lpVtbl->CreateGradientStopCollection(
                (ID2D1RenderTarget *)c->rt, st, 2, D2D1_GAMMA_2_2,
                D2D1_EXTEND_MODE_CLAMP, &coll)) || !coll)
            return;
        D2D1_LINEAR_GRADIENT_BRUSH_PROPERTIES gp;
        gp.startPoint.x = x; gp.startPoint.y = y;
        gp.endPoint.x = x; gp.endPoint.y = y + h;
        ID2D1LinearGradientBrush *b = NULL;
        if (SUCCEEDED(ID2D1RenderTarget_CreateLinearGradientBrush(
                (ID2D1RenderTarget *)c->rt, &gp, NULL, coll, &b)) && b) {
            D2D1_RECT_F r = { x, y, x + w, y + h };
            ID2D1RenderTarget_FillRectangle((ID2D1RenderTarget *)c->rt, &r,
                                            (ID2D1Brush *)b);
            ID2D1LinearGradientBrush_Release(b);
        }
        ID2D1GradientStopCollection_Release(coll);
        return;
    }
    if (c->gdi) GradientRectV(c->gdi, (int)x, (int)y, (int)w, (int)h, top, bot);
}

/* (r32) THE ROUNDED VERTICAL GRADIENT -- the switch's ON track.  The r31
 * switch painted swc_grad_v, a PLAIN rectangle in BOTH lanes (D2D
 * FillRectangle / GDI row fills), so the red ran past the pill's rounded
 * silhouette at all four corners -- the field's "the red on the switch
 * overlaps and leaks to the outside".  Both lanes now clip the SAME
 * gradient to the SAME rounded-rect coverage:
 *   - D2D: the gradient brush through FillRoundedRectangle (the
 *     primitive does the AA coverage natively);
 *   - GDI: the 4x supersample discipline with TWO layers -- the gradient
 *     rows rasterized at 4x, a white rounded-rect coverage mask in a
 *     second 4x buffer, and the box filter emitting per-pixel
 *     (coverage-scaled, premultiplied) gradient color.  The fallback
 *     keeps its AA corners and matches the D2D lane shape-for-shape. */
static void swc_grad_round(swc_t *c, float x, float y, float w, float h,
                           float r, COLORREF top, COLORREF bot) {
    if (w <= 0 || h <= 0) return;
    if (r > w / 2) r = w / 2;
    if (r > h / 2) r = h / 2;
    if (c->d2d && c->rt) {
        D2D1_GRADIENT_STOP st[2];
        st[0].position = 0.0f; st[0].color = swc_col(top, 1.0f);
        st[1].position = 1.0f; st[1].color = swc_col(bot, 1.0f);
        ID2D1GradientStopCollection *coll = NULL;
        if (FAILED(((ID2D1RenderTarget *)c->rt)->lpVtbl->CreateGradientStopCollection(
                (ID2D1RenderTarget *)c->rt, st, 2, D2D1_GAMMA_2_2,
                D2D1_EXTEND_MODE_CLAMP, &coll)) || !coll)
            return;
        D2D1_LINEAR_GRADIENT_BRUSH_PROPERTIES gp;
        gp.startPoint.x = x; gp.startPoint.y = y;
        gp.endPoint.x = x; gp.endPoint.y = y + h;
        ID2D1LinearGradientBrush *b = NULL;
        if (SUCCEEDED(ID2D1RenderTarget_CreateLinearGradientBrush(
                (ID2D1RenderTarget *)c->rt, &gp, NULL, coll, &b)) && b) {
            D2D1_ROUNDED_RECT rr;
            rr.rect.left = x; rr.rect.top = y;
            rr.rect.right = x + w; rr.rect.bottom = y + h;
            rr.radiusX = r; rr.radiusY = r;
            ID2D1RenderTarget_FillRoundedRectangle(
                (ID2D1RenderTarget *)c->rt, &rr, (ID2D1Brush *)b);
            ID2D1LinearGradientBrush_Release(b);
        }
        ID2D1GradientStopCollection_Release(coll);
        return;
    }
    if (!c->gdi) return;
    int iw = (int)(w + 0.5f), ih = (int)(h + 0.5f), ir = (int)(r + 0.5f);
    if (iw <= 0 || ih <= 0) return;
    /* layer 1: the gradient rows at 4x */
    swc_ss_t g;
    if (!swc_ss_begin(&g, c->gdi, iw, ih)) return;
    int tr = GetRValue(top), tg = GetGValue(top), tb = GetBValue(top);
    int br2 = GetRValue(bot), bg2 = GetGValue(bot), bb2 = GetBValue(bot);
    for (int i = 0; i < ih * SWC_SS; i++) {
        int t = i * 256 / (ih * SWC_SS);
        int cr = tr + ((br2 - tr) * t) / 256;
        int cg = tg + ((bg2 - tg) * t) / 256;
        int cb = tb + ((bb2 - tb) * t) / 256;
        RECT row = { 0, i, iw * SWC_SS, i + 1 };
        HBRUSH rb = CreateSolidBrush(RGB(cr, cg, cb));
        FillRect(g.dc, &row, rb);
        DeleteObject(rb);
    }
    /* layer 2: the rounded-rect coverage mask at 4x (white = inside) */
    swc_ss_t m;
    if (!swc_ss_begin(&m, c->gdi, iw, ih)) {
        SelectObject(g.dc, g.ob); DeleteObject(g.bm); DeleteDC(g.dc);
        return;
    }
    HBRUSH wb = (HBRUSH)GetStockObject(WHITE_BRUSH);
    HRGN rgn = CreateRoundRectRgn(0, 0, iw * SWC_SS + 1, ih * SWC_SS + 1,
                                  ir * SWC_SS, ir * SWC_SS);
    HGDIOBJ mob = SelectObject(m.dc, wb);
    FillRgn(m.dc, rgn, wb);
    SelectObject(m.dc, mob);
    DeleteObject(rgn);
    /* the box filter: coverage-scaled premultiplied gradient color,
     * written into a SEPARATE final-size DIB (the first cut reused the
     * 4x buffer's top-left quadrant as the output region and sourced
     * the blend from there -- wine's AlphaBlend reads that aliased
     * region wrong, row by row; a dedicated output DIB is exact on
     * every GDI). */
    swc_ss_t o;
    {
        HDC odc = CreateCompatibleDC(c->gdi);
        BITMAPINFO obi;
        ZeroMemory(&obi, sizeof obi);
        obi.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
        obi.bmiHeader.biWidth = iw;
        obi.bmiHeader.biHeight = -ih;
        obi.bmiHeader.biPlanes = 1;
        obi.bmiHeader.biBitCount = 32;
        obi.bmiHeader.biCompression = BI_RGB;
        void *obits = NULL;
        HBITMAP obm_ = CreateDIBSection(odc, &obi, DIB_RGB_COLORS,
                                        &obits, NULL, 0);
        if (!obm_ || !obits) {
            if (obm_) DeleteObject(obm_);
            DeleteDC(odc);
            SelectObject(g.dc, g.ob); DeleteObject(g.bm); DeleteDC(g.dc);
            return;
        }
        o.dc = odc; o.bm = obm_; o.bits = (unsigned char *)obits;
        o.ob = SelectObject(odc, obm_);
        o.w = iw; o.h = ih;
    }
    {
        int SS2 = SWC_SS * SWC_SS;
        unsigned char *gp = g.bits, *mp = m.bits, *op = o.bits;
        for (int py = 0; py < ih; py++) {
            for (int px = 0; px < iw; px++) {
                int n = 0, rsum = 0, gsum = 0, bsum = 0;
                for (int sy = 0; sy < SWC_SS; sy++) {
                    const unsigned char *grow = gp
                        + ((size_t)(py * SWC_SS + sy) * (size_t)(iw * SWC_SS)
                           + (size_t)(px * SWC_SS)) * 4;
                    const unsigned char *mrow = mp
                        + ((size_t)(py * SWC_SS + sy) * (size_t)(iw * SWC_SS)
                           + (size_t)(px * SWC_SS)) * 4;
                    for (int sx = 0; sx < SWC_SS; sx++) {
                        if (mrow[sx * 4]) {
                            n++;
                            rsum += grow[sx * 4 + 2];
                            gsum += grow[sx * 4 + 1];
                            bsum += grow[sx * 4];
                        }
                    }
                }
                unsigned char *p = op + ((size_t)py * (size_t)iw + px) * 4;
                if (n <= 0) {
                    p[0] = p[1] = p[2] = p[3] = 0;
                } else {
                    int a = n * 255 / SS2;
                    /* average the color over the COVERED samples only */
                    p[0] = (unsigned char)(bsum / n * a / 255);
                    p[1] = (unsigned char)(gsum / n * a / 255);
                    p[2] = (unsigned char)(rsum / n * a / 255);
                    p[3] = (unsigned char)a;
                }
            }
        }
    }
    SelectObject(m.dc, m.ob); DeleteObject(m.bm); DeleteDC(m.dc);
    BLENDFUNCTION bf;
    bf.BlendOp = AC_SRC_OVER;
    bf.BlendFlags = 0;
    bf.SourceConstantAlpha = 255;
    bf.AlphaFormat = AC_SRC_ALPHA;
    AlphaBlend(c->gdi, (int)x, (int)y, iw, ih, o.dc, 0, 0, iw, ih, bf);
    SelectObject(o.dc, o.ob); DeleteObject(o.bm); DeleteDC(o.dc);
    SelectObject(g.dc, g.ob); DeleteObject(g.bm); DeleteDC(g.dc);
}

/* queue a real Windows HICON (DrawIconEx onto the interop DC at flush,
 * after every shape, before the text -- the notification glyph lane) */
static void swc_icon_win(swc_t *c, int x, int y, int size, HICON ic) {
    if (c->ic_n >= (int)(sizeof c->ic / sizeof c->ic[0])) return;
    c->ic[c->ic_n].x = x;
    c->ic[c->ic_n].y = y;
    c->ic[c->ic_n].size = size;
    c->ic[c->ic_n].ic = ic;
    c->ic_n++;
}

/* a closed polygon (the gear silhouette, the flask body, the note flag) */
static void swc_poly(swc_t *c, const float *xy, int n, COLORREF col) {
    if (n < 3) return;
    if (c->d2d && c->rt) {
        ID2D1PathGeometry *g = NULL;
        if (FAILED(ID2D1Factory_CreatePathGeometry(c->factory, &g)) || !g)
            return;
        ID2D1GeometrySink *s = NULL;
        if (SUCCEEDED(ID2D1PathGeometry_Open(g, &s)) && s) {
            D2D1_POINT_2F p0;
            p0.x = xy[0]; p0.y = xy[1];
            ID2D1GeometrySink_BeginFigure(s, p0, D2D1_FIGURE_BEGIN_FILLED);
            ID2D1GeometrySink_AddLines(s, (const D2D1_POINT_2F *)(xy + 2),
                                       (UINT32)(n - 1));
            ID2D1GeometrySink_EndFigure(s, D2D1_FIGURE_END_CLOSED);
            ID2D1GeometrySink_Close(s);
            ID2D1GeometrySink_Release(s);
            ID2D1RenderTarget_FillGeometry((ID2D1RenderTarget *)c->rt,
                (ID2D1Geometry *)g, (ID2D1Brush *)swc_brush(c, col, 1.0f),
                NULL);
        }
        ID2D1PathGeometry_Release(g);
        return;
    }
    if (!c->gdi) return;
    float minx = xy[0], maxx = xy[0], miny = xy[1], maxy = xy[1];
    for (int i = 1; i < n; i++) {
        if (xy[i * 2] < minx) minx = xy[i * 2];
        if (xy[i * 2] > maxx) maxx = xy[i * 2];
        if (xy[i * 2 + 1] < miny) miny = xy[i * 2 + 1];
        if (xy[i * 2 + 1] > maxy) maxy = xy[i * 2 + 1];
    }
    int pad = 2;
    int bw = (int)(maxx - minx) + pad * 2 + 2;
    int bh = (int)(maxy - miny) + pad * 2 + 2;
    if (bw <= 0 || bh <= 0) return;
    swc_ss_t b;
    if (!swc_ss_begin(&b, c->gdi, bw, bh)) return;
    POINT *pts = (POINT *)malloc(sizeof(POINT) * (size_t)n);
    if (pts) {
        HBRUSH br = CreateSolidBrush(col);
        HPEN np = (HPEN)GetStockObject(NULL_PEN);
        HPEN op = (HPEN)SelectObject(b.dc, np);
        HBRUSH ob = (HBRUSH)SelectObject(b.dc, br);
        for (int i = 0; i < n; i++) {
            pts[i].x = (LONG)((xy[i * 2] - minx + pad) * SWC_SS + 0.5f);
            pts[i].y = (LONG)((xy[i * 2 + 1] - miny + pad) * SWC_SS + 0.5f);
        }
        Polygon(b.dc, pts, n);
        SelectObject(b.dc, ob);
        SelectObject(b.dc, op);
        DeleteObject(br);
        free(pts);
    }
    swc_ss_end(&b, c->gdi, (int)(minx - pad), (int)(miny - pad), col);
}

/* the polygon OUTLINE (the line-art icons) */
static void swc_poly_stroke(swc_t *c, const float *xy, int n, float width,
                            COLORREF col, int closed) {
    if (n < 2) return;
    if (c->d2d && c->rt) {
        ID2D1PathGeometry *g = NULL;
        if (FAILED(ID2D1Factory_CreatePathGeometry(c->factory, &g)) || !g)
            return;
        ID2D1GeometrySink *s = NULL;
        if (SUCCEEDED(ID2D1PathGeometry_Open(g, &s)) && s) {
            D2D1_POINT_2F p0;
            p0.x = xy[0]; p0.y = xy[1];
            ID2D1GeometrySink_BeginFigure(s, p0, closed
                ? D2D1_FIGURE_BEGIN_FILLED : D2D1_FIGURE_BEGIN_HOLLOW);
            ID2D1GeometrySink_AddLines(s, (const D2D1_POINT_2F *)(xy + 2),
                                       (UINT32)(n - 1));
            ID2D1GeometrySink_EndFigure(s, closed
                ? D2D1_FIGURE_END_CLOSED : D2D1_FIGURE_END_OPEN);
            ID2D1GeometrySink_Close(s);
            ID2D1GeometrySink_Release(s);
            ID2D1RenderTarget_DrawGeometry((ID2D1RenderTarget *)c->rt,
                (ID2D1Geometry *)g, (ID2D1Brush *)swc_brush(c, col, 1.0f),
                width, c->stroke_round);
        }
        ID2D1PathGeometry_Release(g);
        return;
    }
    if (!c->gdi) return;
    float minx = xy[0], maxx = xy[0], miny = xy[1], maxy = xy[1];
    for (int i = 1; i < n; i++) {
        if (xy[i * 2] < minx) minx = xy[i * 2];
        if (xy[i * 2] > maxx) maxx = xy[i * 2];
        if (xy[i * 2 + 1] < miny) miny = xy[i * 2 + 1];
        if (xy[i * 2 + 1] > maxy) maxy = xy[i * 2 + 1];
    }
    int pad = (int)(width + 3);
    int bw = (int)(maxx - minx) + pad * 2 + 2;
    int bh = (int)(maxy - miny) + pad * 2 + 2;
    if (bw <= 0 || bh <= 0) return;
    swc_ss_t b;
    if (!swc_ss_begin(&b, c->gdi, bw, bh)) return;
    HPEN pen = CreatePen(PS_SOLID, (int)(width * SWC_SS + 0.5f), col);
    HPEN op = (HPEN)SelectObject(b.dc, pen);
    HBRUSH nb = (HBRUSH)GetStockObject(NULL_BRUSH);
    HBRUSH ob = (HBRUSH)SelectObject(b.dc, nb);
    MoveToEx(b.dc, (int)((xy[0] - minx + pad) * SWC_SS + 0.5f),
                    (int)((xy[1] - miny + pad) * SWC_SS + 0.5f), NULL);
    for (int i = 1; i < n; i++)
        LineTo(b.dc, (int)((xy[i * 2] - minx + pad) * SWC_SS + 0.5f),
                      (int)((xy[i * 2 + 1] - miny + pad) * SWC_SS + 0.5f));
    if (closed)
        LineTo(b.dc, (int)((xy[0] - minx + pad) * SWC_SS + 0.5f),
                      (int)((xy[1] - miny + pad) * SWC_SS + 0.5f));
    SelectObject(b.dc, ob);
    SelectObject(b.dc, op);
    DeleteObject(pen);
    swc_ss_end(&b, c->gdi, (int)(minx - pad), (int)(miny - pad), col);
}

/* a soft drop shadow under a rounded rect: three concentric fills at
 * falling alpha (cheap, and it reads as a shadow at UI scale) */
static void swc_shadow(swc_t *c, float x, float y, float w, float h,
                       float r, float spread, COLORREF col, float a) {
    for (int i = 3; i >= 1; i--) {
        float g = spread * i / 3.0f;
        swc_round(c, x - g, y - g + spread * 0.35f, w + g * 2, h + g * 2,
                  r + g, col, a / (float)(i * 2));
    }
}

/* ---- text --------------------------------------------------------------- */
static void swc_text(swc_t *c, int x, int y, const wchar_t *s, HFONT font,
                     COLORREF col, int align, int vcenter) {
    if (c->tx_n >= (int)(sizeof c->tx / sizeof c->tx[0])) return;
    int i = c->tx_n++;
    c->tx[i].x = x;
    c->tx[i].y = y;
    c->tx[i].align = align;
    c->tx[i].vcenter = vcenter;
    c->tx[i].font = font;
    c->tx[i].col = col;
    int n = 0;
    while (s[n] && n < (int)(sizeof c->tx[0].s) - 1) {
        c->tx[i].s[n] = s[n];
        n++;
    }
    c->tx[i].s[n] = 0;
}

/* text width through the SAME GDI metrics the flush uses (so a layout
 * decision and the drawn pixels can never disagree) */
static int swc_text_w(HFONT font, const wchar_t *s) {
    HDC dc = GetDC(NULL);
    HFONT of = (HFONT)SelectObject(dc, font);
    SIZE sz = { 0, 0 };
    GetTextExtentPoint32W(dc, s, (int)wcslen(s), &sz);
    SelectObject(dc, of);
    ReleaseDC(NULL, dc);
    return sz.cx;
}

/* ---- the icons ----------------------------------------------------------
 * A 20x20 grid, 1.7px stroke, round caps and joins -- the same visual
 * weight as the app's title-bar glyphs.  Each icon is a small set of
 * polylines plus (where it helps the read) one filled shape. */

/* a true cog silhouette: 8 flat-topped teeth on root arcs, then the hub
 * ring.  The old icon drew a ring plus 8 spokes that started INSIDE the
 * ring, which fused into a blob at 20px; here the tooth flanks and the
 * root arcs are real geometry, so the silhouette reads as a gear. */
static void swc_icon_gear(swc_t *c, float cx, float cy, float r,
                          COLORREF col, float w) {
    float xy[8 * 8 * 2 + 8];
    int n = 0;
    const int TEETH = 8;
    float step = (float)(2.0 * SWC_PI / TEETH);
    for (int i = 0; i < TEETH; i++) {
        float a = (float)i * step - (float)(SWC_PI / 2);
        /* the tooth: two flanks and a flat tip */
        float t0 = a - step * 0.16f;
        float t1 = a + step * 0.16f;
        float f0 = a - step * 0.30f;
        float f1 = a + step * 0.30f;
        float r_root = r * 0.70f;
        float r_tip = r * 1.00f;
        xy[n++] = cx + cosf(f0) * r_root;
        xy[n++] = cy + sinf(f0) * r_root;
        xy[n++] = cx + cosf(t0) * r_tip;
        xy[n++] = cy + sinf(t0) * r_tip;
        xy[n++] = cx + cosf(t1) * r_tip;
        xy[n++] = cy + sinf(t1) * r_tip;
        xy[n++] = cx + cosf(f1) * r_root;
        xy[n++] = cy + sinf(f1) * r_root;
        /* the root arc to the next tooth (a few segments) */
        for (int k = 1; k <= 3; k++) {
            float aa = f1 + (step - (f1 - f0)) * (float)k / 4.0f;
            xy[n++] = cx + cosf(aa) * r_root;
            xy[n++] = cy + sinf(aa) * r_root;
        }
    }
    swc_poly_stroke(c, xy, n / 2, w, col, 1);
    swc_ring(c, cx, cy, r * 0.30f, w * 0.85f, col);
}

/* the appearance icon: a disc with its right half filled -- the
 * universal theme/contrast glyph, and the crispest shape that still
 * reads at 20px (the old "ring with a bite" read as a blob). */
static void swc_icon_palette(swc_t *c, float cx, float cy, float r,
                             COLORREF col, float w) {
    /* the filled right half (a closed polygon along the semicircle) */
    float xy[48];
    int n = 0;
    for (int i = 0; i <= 16; i++) {
        float a = (float)(-SWC_PI / 2) + (float)SWC_PI * i / 16.0f;
        xy[n++] = cx + cosf(a) * (r - w * 0.5f);
        xy[n++] = cy + sinf(a) * (r - w * 0.5f);
    }
    swc_poly(c, xy, n / 2, col);
    /* the ring */
    swc_ring(c, cx, cy, r, w, col);
}

/* an Erlenmeyer flask: neck, shoulders, base, a liquid line and two
 * bubbles. */
static void swc_icon_flask(swc_t *c, float cx, float cy, float r,
                           COLORREF col, float w) {
    float xy[32];
    int n = 0;
    float neck = r * 0.26f;
    float top = cy - r * 0.95f;
    float shoulder = cy - r * 0.20f;
    float base = cy + r * 0.92f;
    float half = r * 0.80f;
    /* the outline: left rim down the neck, out to the base, across,
     * back up the right side */
    xy[n++] = cx - neck; xy[n++] = top;
    xy[n++] = cx - neck; xy[n++] = shoulder;
    xy[n++] = cx - half;  xy[n++] = base;
    xy[n++] = cx + half;  xy[n++] = base;
    xy[n++] = cx + neck;  xy[n++] = shoulder;
    xy[n++] = cx + neck;  xy[n++] = top;
    swc_poly_stroke(c, xy, n / 2, w, col, 0);
    /* the rim */
    swc_line(c, cx - neck - r * 0.16f, top, cx + neck + r * 0.16f, top, w, col);
    /* the liquid surface */
    float ly = cy + r * 0.34f;
    float lw = (float)((ly - shoulder) / (base - shoulder)) * half;
    swc_line(c, cx - lw, ly, cx + lw, ly, w * 0.8f, col);
    /* two bubbles */
    swc_circle(c, cx - r * 0.20f, cy + r * 0.52f, r * 0.10f, col);
    swc_circle(c, cx + r * 0.16f, cy + r * 0.66f, r * 0.08f, col);
}

/* the audio deck's eighth note (the art placeholder), used at several
 * scales by the theme previews */
static void swc_note(swc_t *c, float cx, float cy, float r, COLORREF col) {
    /* the head: a slanted ellipse */
    float xy[24];
    int n = 0;
    for (int i = 0; i < 20; i++) {
        float a = (float)(2.0 * SWC_PI) * i / 20.0f;
        float ex = cosf(a) * r;
        float ey = sinf(a) * r * 0.72f;
        /* a -20 degree slant */
        float ca = cosf((float)(-0.35)), sa = sinf((float)(-0.35));
        xy[n++] = cx + ex * ca - ey * sa;
        xy[n++] = cy + ex * sa + ey * ca;
    }
    swc_poly(c, xy, n, col);
    /* the stem */
    swc_line(c, cx + r * 0.92f, cy - r * 0.10f,
             cx + r * 0.92f, cy - r * 2.05f, r * 0.30f, col);
    /* the flag */
    swc_line(c, cx + r * 0.92f, cy - r * 2.05f,
             cx + r * 1.85f, cy - r * 1.55f, r * 0.30f, col);
}
