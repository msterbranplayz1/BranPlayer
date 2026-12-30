/* ==========================================================================
 * --------------------------------------------------------------------------
 * Included by player_win32.c (single translation unit with the player's
 * helpers: u8_to_w16/w16_to_u8, bp_error_dialog2, playlist_build, OpenMedia-
 * File, bp_ext_of/bp_ext_ok, bp_codec_gate, bp_file_exists, g_app, ZLOG).
 * Three halves:
 *
 *      read-only, the entry table parsed once, every entry a virtual
 *      path <container>!<idx>\<name> resolving to a zero-copy RAW
 *      span or a decode-once pagefile-backed LZ section.  NO temp
 *      order).  Mounts retire to the dead list; the reap frees them
 *      at StopPlayback's end + shutdown -- the readers-joined points.
 *
 *   2. THE OPEN PATH (bp_branpl_open): a .branpl plays as a NORMAL
 *      file will act as a normal BranPlayer session, extract wav,
 *      pausing, seeking, everything will stay intact.  It's just like
 *      opening a normal media file, but multiple at once."
 *        - Location mode: every entry's PATH is checked; a missing file
 *          file on the computer (moved, deleted, not found) the file
 *          will be skipped").  The survivors build the folder playlist
 *          directly (no copies) and the first playable one opens.
 *          mounted container through the VFS virtual paths -- nothing
 *          design is gone; old dirs are swept best-effort once).
 *
 *      five pages, BranPlayer's red/black theme (the notification /
 *      error window's palette verbatim: field 28/28/32, accent 229/57/53,
 *      text 230/230/234), installation-screen look, radio choices that
 *      GROW RED when clicked, greyed descriptions to the right, choices
 *      saved across Next/Back, full keyboard navigation, the Cancel
 *      confirmation with the warning glyph, the drag-and-drop file box
 *      (rounded, X-remove chips, scrollable), the invalid-file notice
 *      as a real overlay window floating top-center over the wizard,
 *      the destination page with the
 *      automatic .branpl rename (hi.mp3 -> hi.mp3.branpl; hi.branpl
 *      stays), the barber-pole Installing page, and the Completed page.
 * BUG-1 FIX: the paint finally BLITS its double
 *      and threw it away -- the white-screen wizard).
 * ==========================================================================*/

/* ---- module state --------------------------------------------------------- */

/* ==========================================================================
 * THE IN-PLACE VFS -- no temp extraction
 * --------------------------------------------------------------------------
 * extracted to a temporary folder, BranPlayer reads the embedded file
 * quickly using its own special tool.  Remember, if stored in memory
 * the whole time, it can hog up a lot of ram depending on how big the
 * playlist is.  Prioritize memory optimization as well."
 *
 * THE SPECIAL TOOL is a mount of the .branpl itself: the container is
 * memory-MAPPED read-only (one view, file-backed -- the OS pager
 * streams pages on demand and can evict them under pressure), the
 * front-loaded entry table is parsed once, and every entry is exposed
 * as a VIRTUAL PATH  <container>!<idx>\<name>  that resolves to a view:
 *   - RAW payloads (the common case: every already-compressed media
 *     type -- MP3/M4A/MP4/MKV/OGG/OPUS -- the wizard's structure probe
 *     bails to raw) resolve to the payload SPAN INSIDE the mapped
 *     container: ZERO copies, zero extra committed memory; the
 *     demuxers/decoders read through the mapping exactly like the
 *     video path reads a mapped .mkv.
 *   - BranLZ payloads (structured media -- WAV/PCM) decode ONCE per
 *     entry into a PAGEFILE-BACKED section (CreateFileMappingW on
 *     INVALID_HANDLE_VALUE): the decode itself runs with the codec's
 *     fixed 64 KiB window, and the destination pages are OS-managed
 *     (written once, trimmed under pressure, re-faulted from the
 *     pagefile) -- the heap never holds the media.
 * Every view is CRC-verified against the entry's original-bytes CRC
 * the first time it is acquired ("no quality degraded at all" stays a
 * by-construction property).
 *
 * LIFETIME: the mount outlives its readers.  A new .branpl open
 * retires the old mount (it moves to the dead list); the actual free
 * happens in bp_vfs_reap() at the END of StopPlayback and at shutdown
 * -- the two points where every reader (video thread, mp3 scan, ring
 * decoder) is provably joined.  A retired mount that is still being
 * read (a refused open never stops the running track) is never reaped
 * early: no StopPlayback ran, so the reap simply never fires.
 * ========================================================================== */

typedef struct {
    HANDLE section;       /* LZ only: the pagefile-backed section */
    void  *sec_view;      /* LZ only: its mapped view */
    int    verified;      /* CRC verified OK (idempotent, benign race) */
} bp_vfs_ent_t;

typedef struct bp_vfs_mount {
    char     container[1024];   /* the .branpl path (UTF-8) */
    uint8_t *view;              /* the whole-container view */
    size_t   size;
    HANDLE   hmap, hfile;
    brpl_file_t bpf;            /* the parsed table (payloads span into view) */
    bp_vfs_ent_t *ents;         /* per-entry lazy state */
    CRITICAL_SECTION lock;      /* guards the LZ section builds */
    struct bp_vfs_mount *next;  /* the dead list */
} bp_vfs_mount_t;

static bp_vfs_mount_t *g_vfs_active;   /* resolves virtual paths */
static bp_vfs_mount_t *g_vfs_dead;     /* retired, pending the readers-joined reap */

/*
 * dirs (this build no longer creates them; old ones are wiped
 * best-effort -- files still open in another instance refuse and are
 * left alone). */
static void bp_branpl_sweep_old_tmp(void) {
    static int done = 0;
    if (done) return;
    done = 1;
    wchar_t t[1024];
    if (!GetTempPathW(1024, t)) return;
    wchar_t pat[1200];
    _snwprintf(pat, 1200, L"%sBranPlayer_branpl*", t);
    WIN32_FIND_DATAW fd;
    HANDLE h = FindFirstFileW(pat, &fd);
    if (h == INVALID_HANDLE_VALUE) return;
    do {
        if (!(fd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY)) continue;
        wchar_t dir[1200], one[1400], sub[1400];
        _snwprintf(dir, 1200, L"%s%s", t, fd.cFileName);
        _snwprintf(sub, 1400, L"%s\\*", dir);
        WIN32_FIND_DATAW f2;
        HANDLE h2 = FindFirstFileW(sub, &f2);
        if (h2 != INVALID_HANDLE_VALUE) {
            do {
                if (f2.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) continue;
                _snwprintf(one, 1400, L"%s\\%s", dir, f2.cFileName);
                DeleteFileW(one);
            } while (FindNextFileW(h2, &f2));
            FindClose(h2);
        }
        RemoveDirectoryW(dir);
    } while (FindNextFileW(h, &fd));
    FindClose(h);
}

/* free a mount (every reader provably joined: StopPlayback's end or
 * shutdown; a never-played Location mount has no readers either) */
static void bp_vfs_mount_free(bp_vfs_mount_t *m) {
    if (!m) return;
    if (m->ents) {
        for (uint32_t i = 0; i < m->bpf.count; i++) {
            if (m->ents[i].sec_view) UnmapViewOfFile(m->ents[i].sec_view);
            if (m->ents[i].section) CloseHandle(m->ents[i].section);
        }
        free(m->ents);
    }
    brpl_close(&m->bpf);
    if (m->view) UnmapViewOfFile(m->view);
    if (m->hmap) CloseHandle(m->hmap);
    if (m->hfile) CloseHandle(m->hfile);
    DeleteCriticalSection(&m->lock);
    free(m);
}

/* the readers-joined reap: free every RETIRED mount.  The active
 * mount survives (the session may keep playing entries from it). */
static void bp_vfs_reap(void) {
    while (g_vfs_dead) {
        bp_vfs_mount_t *m = g_vfs_dead;
        g_vfs_dead = m->next;
        bp_vfs_mount_free(m);
    }
}

/* full shutdown (WM_DESTROY): retire + reap everything, sweep the*/
static void bp_branpl_vfs_shutdown(void) {
    if (g_vfs_active) {
        bp_vfs_mount_t *m = g_vfs_active;
        g_vfs_active = NULL;
        m->next = g_vfs_dead;
        g_vfs_dead = m;
    }
    bp_vfs_reap();
    bp_branpl_sweep_old_tmp();
}

/* retire the ACTIVE mount. The session-claim
 * retire in OpenMediaFile (a foreign file's open) calls this; the
 * caller's very next StopPlayback(1) is the readers-joined point whose
 * bp_vfs_reap() then frees the mount -- releasing the .branpl's file
 * handle.  Pre-27 the active mount SURVIVED a foreign open (the
 * comment said "the currently-playing entry may still be reading from
 * it" -- but StopPlayback had already joined every reader, so nothing
 * could), and the mount's hfile (GENERIC_READ, no FILE_SHARE_DELETE)
 * held the .branpl open until the NEXT .branpl open or app shutdown:
 * DELETE the .branpl ("it isn't open anymore") -> "file in use".
 * After the claim dies the entries are unreachable (the foreign open's
 * playlist_build drops the virtual paths from the playlist), so the
 * mount is pure dead weight holding a file handle.  Idempotent (a
 * Location-mode session has no active mount; bp_branpl_open's own
 * mount swap retires the old one itself). */
static void bp_vfs_retire_active(void) {
    if (g_vfs_active) {
        bp_vfs_mount_t *m = g_vfs_active;
        g_vfs_active = NULL;
        m->next = g_vfs_dead;
        g_vfs_dead = m;
        stat_emit("VFS RETIRE '%s' (session ended: mount queued for "
                  "the StopPlayback reap)", m->container);
    }
}

/* mount: map + parse.  Returns the mount (either mode) or NULL with
 * *rc: BRANPL_E_MAGIC (not ours), an IO error (not ours), or a table
 * error (the honest open refusal). */
static bp_vfs_mount_t *bp_vfs_mount(const char *path, int *rc) {
    *rc = BRANPL_E_IO;
    wchar_t w[1024];
    u8_to_w16(path, w, 1024);
    HANDLE hf = CreateFileW(w, GENERIC_READ, FILE_SHARE_READ, NULL,
                            OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, NULL);
    if (hf == INVALID_HANDLE_VALUE) return NULL;
    LARGE_INTEGER sz;
    if (!GetFileSizeEx(hf, &sz) || sz.QuadPart < 20
        || sz.QuadPart > 4LL * 1024 * 1024 * 1024) {
        CloseHandle(hf); return NULL;
    }
    size_t n = (size_t)sz.QuadPart;
    HANDLE hm = CreateFileMappingW(hf, NULL, PAGE_READONLY,
                                   (DWORD)(n >> 32), (DWORD)n, NULL);
    if (!hm) { CloseHandle(hf); return NULL; }
    uint8_t *view = (uint8_t *)MapViewOfFile(hm, FILE_MAP_READ, 0, 0, 0);
    if (!view) { CloseHandle(hm); CloseHandle(hf); return NULL; }
    if (!brpl_probe(view, n)) {              /* not ours: no v1 magic,
 no v2 seal prelude */
        UnmapViewOfFile(view); CloseHandle(hm); CloseHandle(hf);
        *rc = BRANPL_E_MAGIC;
        return NULL;
    }
    bp_vfs_mount_t *m = (bp_vfs_mount_t *)calloc(1, sizeof *m);
    if (!m) { UnmapViewOfFile(view); CloseHandle(hm); CloseHandle(hf); return NULL; }
    int prc = brpl_open(view, n, &m->bpf);
    if (prc != BRANPL_OK) {
        brpl_close(&m->bpf);
        UnmapViewOfFile(view); CloseHandle(hm); CloseHandle(hf);
        free(m);
        *rc = prc;
        return NULL;
    }
    strncpy(m->container, path, sizeof m->container - 1);
    m->view = view; m->size = n; m->hmap = hm; m->hfile = hf;
    m->ents = (bp_vfs_ent_t *)calloc(m->bpf.count, sizeof *m->ents);
    if (!m->ents) { *rc = BRANPL_E_MEM; bp_vfs_mount_free(m); return NULL; }
    InitializeCriticalSection(&m->lock);
    stat_emit("VFS MOUNT '%s' entries=%u img=%zuKB mode=%s seal=%s", path,
              m->bpf.count, n / 1024,
              m->bpf.mode == BRANPL_MODE_FILES ? "FILES" : "LOCATION",
              m->bpf.sealed ? "v2" : "v1-legacy");
    return m;
}

/* the virtual path: <container>!<idx>\<name>  (the name is display +
 * extension only; the idx is the key).  Returns 1 when written. */
static int bp_vfs_vpath(char *out, size_t cap, const bp_vfs_mount_t *m,
                        uint32_t idx) {
    const brpl_ent_hdr_t *e = &m->bpf.ents[idx];
    size_t cl = strlen(m->container);
    size_t need = cl + 16 + e->name_len + 2;
    if (need > cap) return 0;              /* the playlist's own cap */
    size_t k = 0;
    memcpy(out, m->container, cl); k = cl;
    out[k++] = '!';
    k += (size_t)_snprintf(out + k, 12, "%u", idx);
    out[k++] = '\\';
    /* the entry name is a name_len span, NOT NUL-terminated */
    size_t nl = e->name_len;
    memcpy(out + k, e->name, nl);
    out[k + nl] = 0;
    return 1;
}

/* resolve a virtual path to its entry view ON A GIVEN MOUNT (the
 * open path's pre-flight check runs BEFORE the mount is installed as
 * active).  Returns NULL when the path does not resolve on this
 * mount / the entry refuses to verify.  *out_borrowed is ALWAYS 1 on
 * success: the mount owns the storage; the caller must not free or
 * unmap it. */
static uint8_t *bp_vfs_view_m(bp_vfs_mount_t *m, const char *path,
                              size_t *out_size, int *out_borrowed) {
    if (!m || !path) return NULL;
    size_t cl = strlen(m->container);
    if (strncmp(path, m->container, cl) != 0 || path[cl] != '!')
        return NULL;
    uint32_t idx = 0;
    size_t k = cl + 1;
    if (path[k] < '0' || path[k] > '9') return NULL;
    while (path[k] >= '0' && path[k] <= '9') {
        idx = idx * 10u + (uint32_t)(path[k] - '0');
        if (idx >= BRANPL_MAX_ENTRIES) return NULL;
        k++;
    }
    if (path[k] != '\\' || idx >= m->bpf.count) return NULL;
    const brpl_ent_hdr_t *e = &m->bpf.ents[idx];
    bp_vfs_ent_t *ve = &m->ents[idx];
    *out_borrowed = 1;
    if (!(e->flags & BRANPL_F_LZ) && !m->bpf.sealed) {
        /* v1 RAW: the payload span inside the mapped container.  The
         * CRC is a streaming pass (O(1) memory) run once per entry.
 * ( a v2 file is SEALED -- its RAW entries go the
         * section path below, never this zero-copy span, because the
         * bytes in the mapping are keystream-XORed at rest.) */
        if (e->payload_size != e->orig_size || e->orig_size == 0
            || (size_t)(e->payload - m->view) + e->payload_size > m->size)
            return NULL;
        if (!ve->verified) {
            if (brpl_crc32(e->payload, e->payload_size) != e->crc32) {
                stat_emit("branpl: entry %u CRC FAILED -- refused", idx);
                return NULL;
            }
            ve->verified = 1;
            stat_emit("VFS VIEW idx=%u raw size=%u crc=OK "
                      "(span-in-mapping, zero-copy)", idx, e->orig_size);
        }
        if (out_size) *out_size = e->orig_size;
        return (uint8_t *)e->payload;
    }
    /* v1 LZ, and every v2 entry (sealed RAW or sealed LZ):
     * materialize ONCE into a pagefile-backed section; the heap never
     * holds the media and the pages are OS-managed after that.
 * a sealed RAW span unseals STRAIGHT into the section (one
     * fused pass, the CRC then runs over the unsealed bytes); a
     * sealed LZ span unseals into a temp first, then decodes. */
    if (!ve->sec_view) {
        uint8_t *tmp = NULL;
        const uint8_t *src = e->payload;
        if (m->bpf.sealed && (e->flags & BRANPL_F_LZ)) {
            uint64_t abs = (uint64_t)(e->payload - m->view);
            tmp = (uint8_t *)malloc(e->payload_size ? e->payload_size : 1);
            if (tmp)
                brpl_unseal(tmp, e->payload, e->payload_size,
                            m->bpf.seed, abs);
            src = tmp;
        }
        EnterCriticalSection(&m->lock);
        if (!ve->sec_view && e->orig_size > 0) {
            HANDLE sec = CreateFileMappingW(INVALID_HANDLE_VALUE, NULL,
                                            PAGE_READWRITE, 0,
                                            e->orig_size, NULL);
            if (sec) {
                uint8_t *sv = (uint8_t *)MapViewOfFile(
                    sec, FILE_MAP_ALL_ACCESS, 0, 0, 0);
                if (sv) {
                    size_t got = 0;
                    int rc = BRANPL_E_BADSTREAM;
                    if (e->flags & BRANPL_F_LZ) {
                        rc = brpl_lz_decompress(src, e->payload_size,
                                                sv, e->orig_size, &got);
                    } else {
                        /* sealed RAW (v2): the span keys the keystream
                         * by its ABSOLUTE offset in the file */
                        uint64_t abs = (uint64_t)(e->payload - m->view);
                        brpl_unseal(sv, e->payload, e->payload_size,
                                    m->bpf.seed, abs);
                        got = e->payload_size;
                        rc = BRANPL_OK;
                    }
                    if (rc == BRANPL_OK && got == e->orig_size
                        && brpl_crc32(sv, got) == e->crc32) {
                        ve->section = sec;
                        ve->sec_view = sv;
                        ve->verified = 1;
                        stat_emit("VFS VIEW idx=%u %s size=%u crc=OK "
                                  "(pagefile section, decode-once)",
                                  idx,
                                  m->bpf.sealed ? "sealed" : "lz",
                                  e->orig_size);
                    } else {
                        UnmapViewOfFile(sv);
                        CloseHandle(sec);
                        stat_emit("branpl: entry %u LZ/CRC FAILED "
                                  "(rc=%d) -- refused", idx, rc);
                    }
                } else {
                    CloseHandle(sec);
                }
            }
        }
        LeaveCriticalSection(&m->lock);
        free(tmp);
    }
    if (!ve->sec_view) return NULL;
    if (out_size) *out_size = e->orig_size;
    return (uint8_t *)ve->sec_view;
}

/* the player-facing form: resolve against the ACTIVE mount (every
 * file-reading choke point calls this; the open path's pre-flight
 * uses bp_vfs_view_m directly on its not-yet-active mount). */
static uint8_t *bp_vfs_view(const char *path, size_t *out_size,
                            int *out_borrowed) {
    return bp_vfs_view_m(g_vfs_active, path, out_size, out_borrowed);
}

/* the cheap existence probe for the open gates (no view build, no
 * CRC): a virtual path is "a file" when the mount is live and the
 * idx is in range. */
static int bp_vfs_view_exists(const char *path) {
    bp_vfs_mount_t *m = g_vfs_active;
    if (!m) return 0;
    size_t cl = strlen(m->container);
    if (strncmp(path, m->container, cl) != 0 || path[cl] != '!')
        return 0;
    uint32_t idx = 0;
    size_t k = cl + 1;
    if (path[k] < '0' || path[k] > '9') return 0;
    while (path[k] >= '0' && path[k] <= '9') {
        idx = idx * 10u + (uint32_t)(path[k] - '0');
        if (idx >= BRANPL_MAX_ENTRIES) return 0;
        k++;
    }
    if (path[k] != '\\' || idx >= m->bpf.count) return 0;
    return 1;
}

/* is this path one of the live mount's virtual paths? */
static int bp_vfs_is_virtual(const char *path) {
    bp_vfs_mount_t *m = g_vfs_active;
    if (!m || !path) return 0;
    size_t cl = strlen(m->container);
    return strncmp(path, m->container, cl) == 0 && path[cl] == '!';
}

/* the file NAME (after the final slash) of a path, in place-friendly
 * static rotation (3 buffers, wizard-scale use only). */
static const char *bp_name_of(const char *path) {
    const char *s = strrchr(path, '\\');
    const char *s2 = strrchr(path, '/');
    if (s2 && (!s || s2 > s)) s = s2;
    return s ? s + 1 : path;
}

/* strip quotes the shell may have left, in place. */
static void bp_unquote(char *s) {
    size_t n = strlen(s);
    if (n >= 2 && s[0] == '"' && s[n - 1] == '"') {
        memmove(s, s + 1, n - 2);
        s[n - 2] = 0;
    }
}

/* ==========================================================================
 * 1. THE OPEN PATH
 * ==========================================================================
 * Returns 1 when the .branpl was consumed (opened or refused with a
 * dialog -- either way the caller does nothing more), 0 when the file
 * is not a branpl (caller continues the normal open ladder).
 *
 * THE SESSION RULE: opening a .branpl behaves exactly like opening the
 * first media file, with a playlist of ALL of them -- every existing
 * guarantee (pausing, seeking, extract wav, prev/next, SMTC) rides the
 * unchanged machinery.  That is the whole design: a .branpl IS just a
 * multi-file open.*/
static int bp_branpl_open(const char *path) {
    /* the open runs through the VFS mount.
     * Files mode keeps the mount live and the session playlist is the
     * VIRTUAL PATHS (<container>!<idx>\<name>) -- the entries play
     * straight out of the mapped container (RAW: the payload span;
     * LZ: a decoded-once pagefile section), NOTHING is extracted to
     * a temp folder and no whole-file heap copies are made.  Location
     * mode reads the same mounted table (the paths only), checks
     * existence, skips the missing, and frees the mount (no views). */
    bp_branpl_sweep_old_tmp();
    int rc = BRANPL_E_IO;
    bp_vfs_mount_t *m = bp_vfs_mount(path, &rc);
    if (!m) {
        if (rc == BRANPL_E_MAGIC || rc == BRANPL_E_IO)
            return 0;             /* not ours to report */
        char msg[600];
        snprintf(msg, sizeof msg,
                 "BranPlayer cannot open this playlist file "
                 "(.branpl error %d). The file may be corrupted or was "
                 "created by a newer BranPlayer.", rc);
        stat_emit("OPENREFUSAL rc=%d", rc);
        bp_error_dialog2(g_app.hwnd_main, msg, 0, 0);
        return 1;
    }

    /* ---- collect the playable paths ---------------------------------- */
    char **paths = (char **)calloc(m->bpf.count, sizeof(char *));
    int npaths = 0;
    int nskipped = 0;

    if (m->bpf.mode == BRANPL_MODE_FILES) {
        /* every entry becomes a virtual path; the first entry's view
         * is acquired up front (the CRC/LZ gate: a corrupt first
         * entry refuses HERE with the honest dialog instead of dying
         * in the loader; later entries verify at their first play). */
        for (uint32_t i = 0; i < m->bpf.count; i++) {
            char vp[1200];
            if (!bp_vfs_vpath(vp, sizeof vp, m, i)) {
                stat_emit("branpl: entry %u path too long -- skipped", i);
                nskipped++;
                continue;
            }
            paths[npaths++] = _strdup(vp);
        }
        if (npaths > 0) {
            size_t vsz = 0;
            int borrowed = 0;
            /* the pre-flight runs BEFORE this mount is installed as
             * active -- resolve against the mount itself */
            if (!bp_vfs_view_m(m, paths[0], &vsz, &borrowed)) {
                char msg[700];
                snprintf(msg, sizeof msg,
                         "BranPlayer cannot open this playlist file: the "
                         "first embedded entry failed its integrity check "
                         "(error %d). The file may be corrupted.",
                         BRANPL_E_CRC);
                bp_error_dialog2(g_app.hwnd_main, msg, 0, 0);
                stat_emit("OPENREFUSAL first-entry CRC/LZ");
                for (int i = 0; i < npaths; i++) free(paths[i]);
                free(paths);
                bp_vfs_mount_free(m);
                return 1;
            }
        }
    } else {
        /*         * order verbatim).  The mount dies now -- no views needed. */
        for (uint32_t i = 0; i < m->bpf.count; i++) {
            const brpl_ent_hdr_t *e = &m->bpf.ents[i];
            char pbuf[1100];
            size_t nl = e->name_len < sizeof pbuf - 1
                        ? e->name_len : sizeof pbuf - 1;
            memcpy(pbuf, e->name, nl); pbuf[nl] = 0;
            if (!bp_file_exists(pbuf)) {
                stat_emit("branpl: location entry missing, skipped");
                nskipped++;
                continue;
            }
            paths[npaths++] = _strdup(pbuf);
        }
    }

    if (npaths == 0) {
        char msg[700];
        snprintf(msg, sizeof msg,
                 "BranPlayer could not open any of the %u file(s) in "
                 "this playlist. %d file(s) were skipped because they "
                 "could not be found or read.",
                 m->bpf.count, nskipped);
        bp_error_dialog2(g_app.hwnd_main, msg, 0, 0);
        for (int i = 0; i < npaths; i++) free(paths[i]);
        free(paths);
        bp_vfs_mount_free(m);
        return 1;
    }

    /* ---- the normal session: first file opens, all files the playlist */
    stat_emit("branpl: session: %d file(s), %d skipped (mode=%s)",
              npaths, nskipped,
              m->bpf.mode == BRANPL_MODE_FILES ? "FILES" : "LOCATION");
    {
        /* build the playlist MANUALLY: the session is exactly the
         * Files mode: the virtual paths resolve through the live
         * mount; Location mode: the real paths.  The session stamp
         * guards playlist_build against the folder scan (see the
 * member-checked retire in OpenMediaFile's block). */
        playlist_free(&g_app.playlist);
        g_app.playlist.files = (char **)calloc(
            (size_t)npaths, sizeof(char *));
        for (int i = 0; i < npaths; i++)
            g_app.playlist.files[i] = paths[i];
        g_app.playlist.count = npaths;
        g_app.playlist.current = 0;
        free(paths);              /* the strings moved into the playlist */
        if (m->bpf.mode == BRANPL_MODE_FILES) {
            /* retire the previous mount (its reap waits for the
             * readers-joined point), install this one as active --
             * the VIRTUAL paths only resolve against the live mount */
            if (g_vfs_active) {
                g_vfs_active->next = g_vfs_dead;
                g_vfs_dead = g_vfs_active;
            }
            g_vfs_active = m;
        } else {
            bp_vfs_mount_free(m);   /* no views: nothing to keep */
        }
        /*         * the loader + apply); the rest ride SkipTo.  The gates see
         * the virtual path: bp_file_exists + read_file_head route
         * through the VFS; the branch dispatch sees the ENTRY's
         * extension (the name rides the virtual path's tail). */
        g_branpl_session = 1;
        OpenMediaFile(g_app.playlist.files[0]);
    }
    return 1;
}

/* ==========================================================================
 * 2. THE CREATION WIZARD (Ctrl+M)
 * ==========================================================================
 * One frameless WS_POPUP window ("BranPlayerPW2" class), BranPlayer
 * red/black, five pages, a message pump owned by this module.  The
 * theme is the notification/error window's palette verbatim:
 *   field    RGB(28, 28, 32)      #1C1C20
 *   panel    RGB(36, 36, 42)      #242428 (the drop box)
 *   line     RGB(58, 58, 66)      #3A3A42
 *   accent   RGB(229, 57, 53)     #E53935 (the red)
 *   text     RGB(230, 230, 234)   #E6E6EA
 *   dim      RGB(150, 150, 158)   #96969E (the greyed descriptions)
 *   dis      RGB(100, 100, 108)   #64646C (greyed-out buttons)*/

#define BPW_W 640
#define BPW_H 440
#define BPW_CLASS L"BranPlayerPW2"

/* the wizard's persistent choices (saved across Next/Back) */
typedef struct {
    int  mode;                      /* 1 = Location, 2 = Files */
    char files[128][1024];          /* the selected file paths */
    int  nfiles;
    char dest[1024];                /* the destination path */
    /* progress (page 4) */
    volatile int phase;             /* 0 idle, 1 running, 2 done, 3 err */
    volatile int cur_file;          /* 0-based */
    volatile int cur_pct;
    volatile int overall_pct;
    char cur_name[256];
    char result_path[1024];
    char err_msg[512];
    /* invalid-files notice (page 2): set when the validator dropped
     * one or more files; cleared when acknowledged (Okay) */
    int  notice_bad;
    /* cancel confirmation sub-state */
    int confirming;
    int confirm_yes;                /* 1 = yes focused, 0 = no */
    /* install thread */
    HANDLE thread;
    volatile int cancel_req;
} bpw_t;
static bpw_t g_bpw;

static HWND g_bpw_hwnd;
static int  g_bpw_page = 0;         /* 0..4 */
static int  g_bpw_focus = 0;        /* keyboard focus index, per page */
static int  g_bpw_radio_focus = 0;  /* page 0: the radio index */
static int  g_bpw_box_scroll = 0;   /* page 2: the file box scroll */
static int  g_bpw_btn_hover[3];     /* < Back / Next / Cancel hover */
static int  g_bpw_box_hover;        /* the drop box hover */
static int  g_bpw_openbtn_hover;    /* Open file(s) hover */
static int  g_bpw_x_hover = -1;     /* page 2: which chip X is hovered */
/* chip keyboard focus + the DRAG REORDER state */
static int  g_bpw_chip_sel = -1;    /* page 1: the highlighted chip */
static int  g_bpw_drag_chip = -1;   /* the chip being dragged (-1 none) */
static int  g_bpw_drag_y;           /* the drag's current y */
static int  g_bpw_drag_gap;         /* the live insertion gap (row idx) */
static int  g_bpw_dest_hover;       /* Browse hover */
static int  g_bpw_edited;           /* dest edit dirty (typed vs default) */
static wchar_t g_bpw_dest_edit[1024] = {0};  /* the live edit text */
/* the edit's CARET -- a character index into
 * g_bpw_dest_edit (0..len).  Arrow keys move it, a mouse click places
 * it, Backspace/Delete edit at it.  Kept scalar-aligned: a surrogate
 * pair is one position (the low surrogate is skipped over as though
 * it were part of the character it completes). */
static int  g_bpw_caret;
static int  g_bpw_sel_anchor = -1;   /* shift-selection anchor (-1 none) */

/* hit-rects (published by the painter, consumed by the input handlers) */
static RECT g_bpw_confirm_yes_r, g_bpw_confirm_no_r;
static RECT g_bpw_openbtn_r, g_bpw_box_r, g_bpw_edit_r, g_bpw_browse_r,
            g_bpw_bar_r;
static int  g_bpw_btn_ok_after_err = 0;

/* the wizard buttons' GRADUAL hover glow -- the
 * official notification Okay button's treatment lifted onto
 * every wizard surface (Back / Next-Create-Finish / Cancel / Open
 * file(s) / Browse...): rest steel -> warm accent-tinted, border
 * neutral -> accent, text -> white, all INTERPOLATED on an eased
 * ~100ms ramp stepped by the wizard's 15ms timer (which now runs
 * whenever a ramp is in flight).  The old binary hover swap snapped. */
static float g_bpw_btn_glow[5];      /* back,next,cancel,open,browse */
static int   g_bpw_btn_glow_on;      /* any ramp in flight */
static void bpw_btn_glow_step(void) {
    g_bpw_btn_glow_on = 0;
    for (int i = 0; i < 5; i++) {
        int target = 0;
        switch (i) {
        case 0: target = g_bpw_btn_hover[0]; break;
        case 1: target = g_bpw_btn_hover[1]; break;
        case 2: target = g_bpw_btn_hover[2]; break;
        case 3: target = g_bpw_openbtn_hover; break;
        case 4: target = g_bpw_dest_hover; break;
        }
        float t = (float)target;
        float g = g_bpw_btn_glow[i];
        g += (t - g) * 0.28f;         /* ~100ms exponential ease */
        if ((t == 1 && g > 0.996f) || (t == 0 && g < 0.004f))
            g = t;
        else g_bpw_btn_glow_on = 1;  /* not settled: keep stepping */
        g_bpw_btn_glow[i] = g;
    }
}

/* the barber-pole animation phase (advances on the 15ms timer) */
static DWORD g_bpw_anim = 0;

/* fonts (created once at WM_CREATE) */
static HFONT g_bpw_f_title, g_bpw_f_page, g_bpw_f_body, g_bpw_f_btn,
             g_bpw_f_mono, g_bpw_f_small;

/* ---- theme helpers ------------------------------------------------------- */
static COLORREF bpw_lerp(COLORREF a, COLORREF b, float t) {
    if (t < 0) t = 0; if (t > 1) t = 1;
    int ar = GetRValue(a), ag = GetGValue(a), ab = GetBValue(a);
    int br = GetRValue(b), bg = GetGValue(b), bb = GetBValue(b);
    return RGB((int)(ar + (br - ar) * t),
               (int)(ag + (bg - ag) * t),
               (int)(ab + (bb - ab) * t));
}

/* ---- geometry ------------------------------------------------------------ */

/* the three bottom buttons: [ < Back ] [ Next > / Create / Finish ] [Cancel]
 * Right-aligned like an installer. */
static void bpw_btn_rects(RECT rc, RECT *back, RECT *next, RECT *cancel) {
    int bw = 96, bh = 30, gap = 10;
    int y = rc.bottom - 14 - bh;
    cancel->left = rc.right - 14 - bw; cancel->top = y;
    cancel->right = cancel->left + bw; cancel->bottom = y + bh;
    next->left = cancel->left - gap - bw; next->top = y;
    next->right = next->left + bw; next->bottom = y + bh;
    back->left = next->left - gap - bw; back->top = y;
    back->right = back->left + bw; back->bottom = y + bh;
}

static int bpw_dest_dir_exists(void);   /* the Create gate */

static int bpw_btn_enabled(int page, int idx) {
    /* idx 0=Back 1=Next 2=Cancel */
    if (idx == 0) return page > 0 && page < 4;   /* page 0: greyed */
    if (idx == 1) {
        if (page == 0) return 1;                  /* always (a mode is
                                                   * preselected) */
        if (page == 1) return g_bpw.nfiles > 0;   /* greyed when empty */
        /* Create is enabled when the DESTINATION
         * gate also demanded g_bpw_edited (set only by typing/Browse),
         * so the AUTO-PREFILLED destination (first file's dir + name +
         * .branpl, dropped in by bpw_next on first entry) kept Create
         * so it now qualifies immediately: Create is highlighted the
         * moment page 2 shows a valid path, typed OR auto-picked. */
        if (page == 2) return g_bpw_dest_edit[0] != 0
                            && bpw_dest_dir_exists();
        if (page == 3) return 0;                  /* Installing: none */
        if (page == 4) return 1;                  /* Finish */
    }
    if (idx == 2) return page != 4;               /* no Cancel on done */
    return 0;
}

static const wchar_t *bpw_btn_label(int page, int idx) {
    if (idx == 0) return L"< Back";
    if (idx == 1) {
        if (page == 2) return L"Create >";
        if (page == 4) return L"Finish";
        return L"Next >";
    }
    return L"Cancel";
}

/* ---- THE NOTIFICATION OVERLAY WINDOWS ---------
 * "the wizard errors appear below the main wizard, should appear on
 * top and middle, it currently stretches the main wizard's y size"
 * -- both wizard notifications (the cancel confirm AND the
 * invalid-files notice) stay REAL SEPARATE HWNDs with the official
 * BranPlayerErr theme (field 28/28/32, WARNING glyph, dark caption,
 * the gradual button glow, Enter/Esc semantics), but they are
 * now TOP-CENTER OVERLAYS floating OVER the wizard's upper-middle
 * band instead of welded below it: the wizard's own rect NEVER
 * centered on the wizard, its top a fixed offset below the wizard's
 * title hairline, width the wizard's, height sized to its message;
 * the wizard's page input stays suspended while either window is up.
 * Both notifications: yes/no stays a two-button card (the safe No
 * is focused), the notice gets the single Okay. */
static HWND g_bpw_confirm_hwnd;     /* the overlay cancel window */
static HWND g_bpw_notice_hwnd;       /* the overlay invalid-files notice */
#define BPW_CONFIRM_H 148           /* the overlay height (cancel) */
#define BPW_NOTICE_H  158           /* the overlay height (notice) */
#define BPW_NOTIFY_W  448           /* the overlay width (both) */
#define BPW_NOTIFY_Y  66            /* overlay top = wizard top + this
                                     * (just under the title hairline) */
#define BPWC_CLASS  L"BranPlayerPW2C"
#define BPWN_CLASS  L"BranPlayerPW2N"
static wchar_t g_bpw_notify_wtext[600];   /* the notice's body text */
static int     g_bpw_notify_bad_count;    /* how many files were dropped */

static void bpw_cancel(void);       /* fwd (defined below) */

/* the gradual-glow state, one instance per attached window kind
 * (the buttons are custom-drawn in each window's own paint; the ramp
 * is per-window so the two cards never fight) */
typedef struct {
    float   glow;           /* 0..1 eased hover intensity */
    int     target;         /* 0 or 1 */
    DWORD   tick;           /* last step stamp (ms) */
    int     hover[2];       /* per-button hover state (0 no, 1 yes) */
    RECT    r[2];           /* the published button rects */
} bpw_glow_t;
static bpw_glow_t g_bpw_confirm_glow, g_bpw_notice_glow;

/* the glow STEP (called from each window's 15ms timer): exponential
 * ease toward the target with tau ~100ms, the timer dies when
 * settled (the official Okay button's exact discipline). */
static void bpw_glow_step(bpw_glow_t *g, HWND owner) {
    DWORD now = GetTickCount();
    float adt = (float)(now - g->tick);
    if (adt <= 0.0f) adt = 1.0f;
    g->tick = now;
    float k = 1.0f - expf(-adt / 100.0f);   /* tau ~100ms */
    g->glow += (float)(g->target) * k - g->glow * k;
    if ((g->target == 1 && g->glow > 0.996f)
        || (g->target == 0 && g->glow < 0.004f)) {
        g->glow = (float)g->target;
        if (owner) KillTimer(owner, 3);
    }
}

/* draw one style GLOW button into a DC. which=0 No / 1 Yes for
 * the confirm; the notice's Okay is drawn with which=1 semantics via
 * a single-button glow_t (r[0]).  sel = the keyboard's focus answer. */
static void bpw_draw_glowbtn(HDC dc, RECT r, const wchar_t *label,
                             bpw_glow_t *g, int idx, int sel) {
    float gv = g->glow;
    int hov = g->hover[idx];
    (void)hov;
    COLORREF face = sel ? bp_th(RGB(88, 38, 34))
        : bpw_lerp(bp_th(RGB(56, 56, 64)), bp_th(RGB(88, 38, 34)), gv);
    HBRUSH fb = CreateSolidBrush(face);
    RECT rr = r; FillRect(dc, &rr, fb); DeleteObject(fb);
    COLORREF border = sel ? bp_th(RGB(229, 57, 53))
        : bpw_lerp(bp_th(RGB(96, 96, 110)), bp_th(RGB(229, 57, 53)), gv);
    HPEN pen = CreatePen(PS_SOLID, 1, border);
    HBRUSH nb = (HBRUSH)GetStockObject(NULL_BRUSH);
    SelectObject(dc, pen); SelectObject(dc, nb);
    Rectangle(dc, r.left, r.top, r.right, r.bottom);
    DeleteObject(pen);
    SetTextColor(dc, bp_txt_on_face(sel ? bp_th(RGB(88, 38, 34))
             : bpw_lerp(bp_th(RGB(56, 56, 64)), bp_th(RGB(88, 38, 34)), gv),
             sel ? bp_txt_hi()
                 : bpw_lerp(bp_th(RGB(235, 235, 238)), bp_txt_hi(), gv)));
    SelectObject(dc, g_bpw_f_btn);
    DrawTextW(dc, label, -1, &r,
              DT_CENTER | DT_VCENTER | DT_SINGLELINE);
}

/* the dark-caption + icon sequence (the official dialog's
 * WM_CREATE block, verbatim for THIS hwnd).  (r32) the immersive-dark
 * flag follows the RESOLVED theme: TRUE on the dark base, FALSE on the
 * light base -- Win11 paints the caption text by that flag, and the
 * r31 build's hardcoded TRUE left WHITE caption text on the light
 * caption color.  The caption COLOR itself rides bp_th either way. */
static void bpw_dark_caption(HWND h) {
    {
        HINSTANCE hi = GetModuleHandleW(NULL);
        HICON big = LoadIconW(hi, MAKEINTRESOURCEW(1));
        HICON sm  = (HICON)LoadImageW(hi, MAKEINTRESOURCEW(1),
                                      IMAGE_ICON,
                                      GetSystemMetrics(SM_CXSMICON),
                                      GetSystemMetrics(SM_CYSMICON),
                                      LR_DEFAULTCOLOR);
        if (big) SendMessageW(h, WM_SETICON, ICON_BIG, (LPARAM)big);
        if (sm)  SendMessageW(h, WM_SETICON, ICON_SMALL, (LPARAM)sm);
    }
    {
        static HMODULE s_dwm_mod;
        if (!s_dwm_mod) s_dwm_mod = LoadLibraryW(L"dwmapi.dll");
        HMODULE hdwm = s_dwm_mod;
        if (hdwm) {
            typedef HRESULT (WINAPI *DwmSetWindowAttributePtr)(
                HWND, DWORD, LPCVOID, DWORD);
            DwmSetWindowAttributePtr p = (DwmSetWindowAttributePtr)
                GetProcAddress(hdwm, "DwmSetWindowAttribute");
            if (p) {
                BOOL dark = g_theme_light ? FALSE : TRUE;
                HRESULT hr = p(h, 20, &dark, 4);
                if (FAILED(hr)) p(h, 19, &dark, 4);
                COLORREF cap = bp_th(RGB(28, 28, 32));
                p(h, 35, &cap, 4);
            }
        }
        SetWindowPos(h, NULL, 0, 0, 0, 0,
                     SWP_FRAMECHANGED | SWP_NOMOVE | SWP_NOSIZE
                     | SWP_NOZORDER | SWP_NOACTIVATE);
    }
}

/* the official dialog's paint body: 28/28/32 field, WARNING glyph
 * left, text right, the given buttons bottom-right.  Returns the
 * two button rects (r[0] = left/only, r[1] = right when two). */
static void bpw_notify_paint(HWND h, HDC dc, const wchar_t *text,
                              bpw_glow_t *gl, int two_btns,
                              int sel_yes) {
    RECT rc; GetClientRect(h, &rc);
    HBRUSH bg = CreateSolidBrush(bp_th(RGB(28, 28, 32)));
    FillRect(dc, &rc, bg); DeleteObject(bg);
    /* the weld: the accent TOP edge (the official sheet's shade
     * language; the field stays the dialog's own 28/28/32) */
    HPEN tp = CreatePen(PS_SOLID, 2, bp_th(RGB(229, 57, 53)));
    HPEN op = (HPEN)SelectObject(dc, tp);
    MoveToEx(dc, rc.left, rc.top + 1, NULL);
    LineTo(dc, rc.right, rc.top + 1);
    SelectObject(dc, op); DeleteObject(tp);
    /* classic MessageBox geometry: glyph left, text right (the
     * official dialog's WM_PAINT, warning glyph for both cards) */
    HICON ic = LoadIconW(NULL, (LPCWSTR)IDI_WARNING);
    DrawIconEx(dc, 18, 20, ic, 32, 32, 0, NULL, DI_NORMAL);
    SetBkMode(dc, TRANSPARENT);
    SetTextColor(dc, bp_th(RGB(230, 230, 234)));
    SelectObject(dc, g_bpw_f_body);
    RECT tr; tr.left = 68; tr.top = 18;
    tr.right = rc.right - 18; tr.bottom = rc.bottom - 56;
    DrawTextW(dc, text, -1, &tr,
              DT_LEFT | DT_TOP | DT_WORDBREAK | DT_WORD_ELLIPSIS);
    /* the buttons, bottom-right (Okay / the Yes-No pair) */
    int bw = 92, bh = 28;
    if (two_btns) {
        RECT b0 = { rc.right - 24 - bw - 10 - bw, rc.bottom - 16 - bh,
                    rc.right - 24 - bw - 10, rc.bottom - 16 };
        RECT b1 = { rc.right - 24 - bw, rc.bottom - 16 - bh,
                    rc.right - 24, rc.bottom - 16 };
        bpw_draw_glowbtn(dc, b0, L"No", gl, 0, !sel_yes);
        bpw_draw_glowbtn(dc, b1, L"Yes", gl, 1, sel_yes);
        gl->r[0] = b0; gl->r[1] = b1;
    } else {
        RECT b0 = { rc.right - 24 - bw, rc.bottom - 16 - bh,
                    rc.right - 24, rc.bottom - 16 };
        bpw_draw_glowbtn(dc, b0, L"Okay", gl, 0, 0);
        gl->r[0] = b0;
    }
}

/* hover/click/keyboard plumbing shared by both attached windows.
 * Returns 1 when the message was consumed.  kind: 0 = notice (single
 * Okay), 1 = confirm (Yes/No). */
static LRESULT bpw_notify_msg(HWND h, UINT m, WPARAM w, LPARAM l,
                              bpw_glow_t *gl, int kind) {
    switch (m) {
    case WM_ERASEBKGND: return 1;
    case WM_TIMER:
        if ((UINT_PTR)w == 3) { bpw_glow_step(gl, h); return 0; }
        break;
    case WM_PAINT: {
        PAINTSTRUCT ps;
        HDC dc = BeginPaint(h, &ps);
        if (kind == 1)
            bpw_notify_paint(h, dc,
                L"Are you sure you want to cancel the file creation?",
                gl, 1, g_bpw.confirm_yes == 1);
        else
            bpw_notify_paint(h, dc, g_bpw_notify_wtext, gl, 0, 0);
        EndPaint(h, &ps);
        return 0;
    }
    case WM_SETCURSOR: {
        POINT pt; GetCursorPos(&pt);
        RECT wr; GetWindowRect(h, &wr);
        POINT q = { pt.x - wr.left, pt.y - wr.top };
        int nb = kind == 1 ? 2 : 1;
        for (int i = 0; i < nb; i++)
            if (PtInRect(&gl->r[i], q)) {
                SetCursor(LoadCursorW(NULL, (LPCWSTR)IDC_HAND));
                return TRUE;
            }
        if (LOWORD(l) == HTCLOSE) {       /* the official touch */
            SetCursor(LoadCursorW(NULL, (LPCWSTR)IDC_HAND));
            return TRUE;
        }
        break;
    }
    case WM_MOUSEMOVE: {
        int x = GET_X_LPARAM(l), y = GET_Y_LPARAM(l);
        POINT q = { x, y };
        int nb = kind == 1 ? 2 : 1;
        int ch = 0;
        for (int i = 0; i < nb; i++) {
            int hov = PtInRect(&gl->r[i], q);
            if (hov != gl->hover[i]) {
                gl->hover[i] = hov; ch = 1;
            }
        }
        if (ch) {
            gl->target = gl->hover[0] || (nb > 1 && gl->hover[1]);
            gl->tick = GetTickCount();
            SetTimer(h, 3, 15, NULL);      /* the ramp runs */
            InvalidateRect(h, NULL, FALSE);
        }
        return 0;
    }
    case WM_MOUSELEAVE:
        for (int i = 0; i < 2; i++) gl->hover[i] = 0;
        gl->target = 0;
        gl->tick = GetTickCount();
        SetTimer(h, 3, 15, NULL);
        InvalidateRect(h, NULL, FALSE);
        return 0;
    case WM_LBUTTONDOWN: {
        int x = GET_X_LPARAM(l), y = GET_Y_LPARAM(l);
        POINT q = { x, y };
        if (kind == 1) {
            if (PtInRect(&gl->r[1], q)) {       /* Yes */
                DestroyWindow(h);
                bpw_cancel();
                return 0;
            }
            if (PtInRect(&gl->r[0], q)) {       /* No */
                DestroyWindow(h);
                return 0;
            }
        } else {
            if (PtInRect(&gl->r[0], q)) {       /* Okay */
                DestroyWindow(h);
                return 0;
            }
        }
        return 0;
    }
    case WM_KEYDOWN:
        if (kind == 1) {
            if (w == VK_RETURN) {
                int yes = g_bpw.confirm_yes;
                DestroyWindow(h);
                if (yes) bpw_cancel();
                return 0;
            }
            if (w == VK_ESCAPE) { DestroyWindow(h); return 0; }
            if (w == VK_LEFT || w == VK_RIGHT || w == VK_UP
                || w == VK_DOWN || w == VK_TAB) {
                g_bpw.confirm_yes ^= 1;
                InvalidateRect(h, NULL, FALSE);
                return 0;
            }
            if (w == 'Y' || w == 'y') {
                DestroyWindow(h); bpw_cancel(); return 0;
            }
            if (w == 'N' || w == 'n') { DestroyWindow(h); return 0; }
        } else {
            if (w == VK_RETURN || w == VK_ESCAPE) {
                DestroyWindow(h); return 0;
            }
        }
        return 0;
    case WM_CLOSE:
        DestroyWindow(h);
        return 0;
    }
    return -1;      /* not consumed */
}

/* ---- the CANCEL window's own wndproc ( re-theme) -------------------- */
static LRESULT CALLBACK bpwc_wndproc(HWND h, UINT m, WPARAM w, LPARAM l) {
    LRESULT r = bpw_notify_msg(h, m, w, l, &g_bpw_confirm_glow, 1);
    if (r != -1) return r;
    switch (m) {
    case WM_DESTROY:
        g_bpw_confirm_hwnd = NULL;
        /* the overlay floats -- the wizard's rect never changed,
         * there is no band to weld back */
        return 0;
    }
    return DefWindowProcW(h, m, w, l);
}

/* ---- the NOTICE window's own wndproc ( now a real window) ---------- */
static LRESULT CALLBACK bpwn_wndproc(HWND h, UINT m, WPARAM w, LPARAM l) {
    LRESULT r = bpw_notify_msg(h, m, w, l, &g_bpw_notice_glow, 0);
    if (r != -1) return r;
    switch (m) {
    case WM_DESTROY:
        g_bpw_notice_hwnd = NULL;
        return 0;
    }
    return DefWindowProcW(h, m, w, l);
}

/*
 * the wizard by a band and welded the child below its bottom edge --
 * "it currently stretches the main wizard's y size".  The overlay
 * instead floats OVER the wizard's upper-middle: horizontally
 * centered on the wizard's window rect, top at BPW_NOTIFY_Y below the
 * wizard's top (just under the title hairline), fixed width
 * BPW_NOTIFY_W (narrower than the wizard, so the wizard's own side
 * edges stay visible around it), height per kind.  The wizard NEVER
 * resizes while a notification is up or closes. */
static HWND bpw_notify_create(int kind) {
    static int cls_c = 0, cls_n = 0;
    if (kind == 1 && !cls_c) {
        WNDCLASSW wc = {0};
        wc.lpfnWndProc = bpwc_wndproc;
        wc.hInstance = GetModuleHandleW(NULL);
        wc.lpszClassName = BPWC_CLASS;
        wc.hCursor = LoadCursor(NULL, IDC_ARROW);
        wc.hIcon = LoadIconW(GetModuleHandleW(NULL),
                             MAKEINTRESOURCEW(1));
        wc.hbrBackground = NULL;
        if (!RegisterClassW(&wc)) return NULL;
        cls_c = 1;
    }
    if (kind == 0 && !cls_n) {
        WNDCLASSW wc = {0};
        wc.lpfnWndProc = bpwn_wndproc;
        wc.hInstance = GetModuleHandleW(NULL);
        wc.lpszClassName = BPWN_CLASS;
        wc.hCursor = LoadCursor(NULL, IDC_ARROW);
        wc.hIcon = LoadIconW(GetModuleHandleW(NULL),
                             MAKEINTRESOURCEW(1));
        wc.hbrBackground = NULL;
        if (!RegisterClassW(&wc)) return NULL;
        cls_n = 1;
    }
    /* the overlay rect, derived from the wizard's CURRENT rect (which
     * no longer changes): centered horizontally, fixed top offset */
    RECT wr; GetWindowRect(g_bpw_hwnd, &wr);
    int band = kind == 1 ? BPW_CONFIRM_H : BPW_NOTICE_H;
    int ww = BPW_NOTIFY_W;
    int wx = wr.left + ((wr.right - wr.left) - ww) / 2;   /* centered */
    int wy = wr.top + BPW_NOTIFY_Y;
    HWND h = CreateWindowExW(WS_EX_DLGMODALFRAME,
                             kind == 1 ? BPWC_CLASS : BPWN_CLASS,
                             L"BranPlayer",
                             WS_POPUP | WS_CAPTION | WS_SYSMENU,
                             wx, wy, ww, band,
                             g_bpw_hwnd, NULL, GetModuleHandleW(NULL),
                             NULL);
    if (!h) return NULL;
    bpw_dark_caption(h);
    memset(kind == 1 ? &g_bpw_confirm_glow : &g_bpw_notice_glow, 0,
           sizeof(bpw_glow_t));
    ShowWindow(h, SW_SHOW);
    SetFocus(h);
    InvalidateRect(g_bpw_hwnd, NULL, FALSE);
    stat_emit("notify-overlay up (kind=%d 0x%p)", kind, (void *)h);
    {
        RECT cr, wr3;
        GetClientRect(h, &cr);
        GetWindowRect(h, &wr3);
        RECT wz;
        if (g_bpw_hwnd && IsWindow(g_bpw_hwnd))
            GetWindowRect(g_bpw_hwnd, &wz);
        else { wz.left = wz.top = wz.right = wz.bottom = 0; }
        int inside_h = (wr3.top >= wz.top && wr3.bottom <= wz.bottom);
        int x_c = (wr3.left + wr3.right) / 2
                  - (wz.left + wz.right) / 2;
        stat_emit("geom: overlay win=(%d,%d)-(%d,%d) client %dx%d"
                  "wizard win=(%d,%d)-(%d,%d) inside_y=%d x_center_off=%d",
                  wr3.left, wr3.top, wr3.right, wr3.bottom,
                  cr.right - cr.left, cr.bottom - cr.top,
                  wz.left, wz.top, wz.right, wz.bottom,
                  inside_h, x_c);
    }
    return h;
}

/* open the overlay CANCEL sheet ( floats over the wizard's
 * upper-middle; the wizard never resizes). */
static void bpw_confirm_create(void) {
    if (g_bpw_confirm_hwnd) {
        SetForegroundWindow(g_bpw_confirm_hwnd);
        return;
    }
    g_bpw.confirm_yes = 0;      /* No focused (the safe answer) */
    HWND h = bpw_notify_create(1);
    if (h) g_bpw_confirm_hwnd = h;
}

/* open the overlay INVALID-FILES notice ( same overlay placement;*/
static void bpw_notice_create(int bad_count) {
    if (g_bpw_notice_hwnd) {
        SetForegroundWindow(g_bpw_notice_hwnd);
        return;
    }
    g_bpw_notify_bad_count = bad_count;
    _snwprintf(g_bpw_notify_wtext, 600,
               L"BranPlayer cannot open one or more of the given "
               L"file(s).\r\nThe selected files that BranPlayer can "
               L"open have been placed in the box.");
    HWND h = bpw_notify_create(0);
    if (h) g_bpw_notice_hwnd = h;
    MessageBeep(MB_ICONERROR);
}
static RECT g_bpw_confirm_yes_r, g_bpw_confirm_no_r;

/* ---- the invalid-files notice (page 2) ------------------------------
 * "will show a notification error window (warning glyph)" --
 * this is the REAL OVERLAY WINDOW
 * (bpw_notice_create / BPWN_CLASS) with the official notification
 * theme, floating TOP-CENTER over the wizard; the in-window card
 * and its painter are GONE. */

/* notice state -- the window handle replaces the
 * old g_bpw_notice_up flag everywhere. */
static int bpw_notice_up(void) {
    return g_bpw_notice_hwnd && IsWindow(g_bpw_notice_hwnd);
}

/* ---- the file validation (the wizard's codec gate) ------------------------
 * "BranPlayer will quickly read the selected files ... if one or more
 * files BranPlayer renders invalid (gives an error when you open the
 * file, or other unknown error)" -- the SAME gates the open path runs:
 * the no-such-file check, the extension gate, the codec gate.  Every
 * add (drop + open dialog) validates AT ADD time; the bad files never*/

/* validate ONE path; returns 1 when the file would OPEN. */
static int bpw_file_ok(const char *path) {
    if (!bp_file_exists(path)) return 0;
    const char *e = bp_ext_of(path);
    if (!e || !bp_ext_ok(e)) return 0;
    if (bp_codec_gate(path, e)) return 0;
    /* .branpl inside a .branpl: refuse (a playlist of playlists is a*/
    if (!_stricmp(e, "branpl")) return 0;
    return 1;
}

/* add one file; returns 1 when it landed in the box, 0 when dropped
 * as invalid. */
static int bpw_add_file(const char *path) {
    if (g_bpw.nfiles >= 128) return 0;
    if (!bpw_file_ok(path)) return 0;
    for (int i = 0; i < g_bpw.nfiles; i++)
        if (!_stricmp(g_bpw.files[i], path)) return 1;  /* dup: quiet */
    snprintf(g_bpw.files[g_bpw.nfiles], 1024, "%s", path);
    g_bpw.nfiles++;
    return 1;
}

/* ---- the destination rule --------------------------------------------------
 * "something like C:\...\hi.mp3 BranPlayer will automatically rename to
 * C:\...\hi.mp3.branpl, C:\...\hi.branpl will stay" */
static void bpw_dest_normalize(const char *in, char *out, size_t cap) {
    snprintf(out, cap, "%s", in ? in : "");
    bp_unquote(out);
    size_t n = strlen(out);
    if (n >= 8 && !_stricmp(out + n - 7, ".branpl")) return;  /* stays */
    if (n + 7 < cap) { strcat(out, ".branpl"); }
}

/* ---- the caret helpers -------------------------------------------- */

/* is w a LOW surrogate (the second half of a pair)? */
static int bpw_is_low_sur(wchar_t w) {
    return w >= 0xDC00 && w <= 0xDFFF;
}
/* is w a HIGH surrogate (the first half of a pair)? */
static int bpw_is_high_sur(wchar_t w) {
    return w >= 0xD800 && w <= 0xDBFF;
}
/* the character length at index i (1, or 2 for a surrogate pair) */
static int bpw_char_len(const wchar_t *t, int i) {
    if (t[i] && bpw_is_high_sur(t[i]) && t[i + 1]
        && bpw_is_low_sur(t[i + 1])) return 2;
    return 1;
}
/* clamp the caret into [0, len] (never inside a pair: a caret landing
 * on a low surrogate nudges back to the pair start) */
static void bpw_caret_clamp(void) {
    int len = (int)wcslen(g_bpw_dest_edit);
    if (g_bpw_caret < 0) g_bpw_caret = 0;
    if (g_bpw_caret > len) g_bpw_caret = len;
    if (g_bpw_caret < len && bpw_is_low_sur(g_bpw_dest_edit[g_bpw_caret])
        && g_bpw_caret > 0
        && bpw_is_high_sur(g_bpw_dest_edit[g_bpw_caret - 1]))
        g_bpw_caret--;
}
/* THE SCROLLING EDIT VIEW -- the location edit
 * shows the FULL PATH, never truncated (no ellipsis): a sliding
 * window [g_bpw_view_start, ...) over the text.  The view STARTS at
 * 0 (the path's head is visible first); as the caret moves RIGHT
 * past the visible width the view FOLLOWS character-by-character
 * (reveal-more), and moving the caret back LEFT to the view's first
 * visible character scrolls the view back one glyph (the classic
 * far left to the far right to reveal more of the content"). */
static int g_bpw_view_start;         /* first visible char index */

/* recompute the view window after any caret/text change: the caret
 * stays INSIDE [view_start, view_end]; the head shows whenever the
 * caret sits at/below it. */
static void bpw_view_sync(HDC dc, int avail) {
    int len = (int)wcslen(g_bpw_dest_edit);
    if (g_bpw_view_start < 0) g_bpw_view_start = 0;
    if (g_bpw_view_start > len) g_bpw_view_start = len;
    HFONT of = (HFONT)SelectObject(dc, g_bpw_f_mono);
    for (;;) {
        if (g_bpw_caret < g_bpw_view_start) {
            /* the caret is left of the view: scroll back to it
             * (aligned at the caret -- the head becomes visible) */
            g_bpw_view_start = g_bpw_caret;
            break;
        }
        SIZE sz;
        GetTextExtentPoint32W(dc, g_bpw_dest_edit + g_bpw_view_start,
                              g_bpw_caret - g_bpw_view_start, &sz);
        if (sz.cx <= avail) break;    /* the caret is visible: done */
        /* the caret ran past the right edge: advance the view by
         * ONE glyph (reveal) and re-measure */
        g_bpw_view_start += bpw_char_len(g_bpw_dest_edit,
                                         g_bpw_view_start);
        if (g_bpw_view_start >= len) { g_bpw_view_start = len; break; }
    }
    SelectObject(dc, of);
}

/* the pixel x of the caret inside the edit rect (the view-relative
 * position: view_start..caret measured under the mono font) */
static int bpw_caret_x(HDC dc, RECT ed) {
    SIZE sz;
    GetTextExtentPoint32W(dc, g_bpw_dest_edit + g_bpw_view_start,
                          g_bpw_caret - g_bpw_view_start, &sz);
    int cx = ed.left + 10 + sz.cx;
    if (cx > ed.right - 12) cx = ed.right - 12;
    if (cx < ed.left + 10) cx = ed.left + 10;
    return cx;
}
/* place the caret from a mouse click inside the
 * edit rect.  The click's x is matched against the running glyph
 * advances (GetTextExtentPoint32W per prefix, the same font the draw
 * uses); the nearest boundary wins.  Overflow (the ellipsized tail)
 * maps to the end. */
/* the rig-visible caret trace ( lane 4): one line per move */
static void bpw_caret_trace(const char *why) {
    stat_emit("caret %s pos=%d len=%d", why, g_bpw_caret,
              (int)wcslen(g_bpw_dest_edit));
}

static void bpw_caret_from_click(int x, RECT ed) {
    int len = (int)wcslen(g_bpw_dest_edit);
    if (len == 0) { g_bpw_caret = 0; return; }
    int inner = x - (ed.left + 10);
    if (inner <= 0) { g_bpw_caret = g_bpw_view_start; return; }
    HWND tmp = GetDesktopWindow();
    HDC dc = GetDC(tmp);
    HFONT of = (HFONT)SelectObject(dc, g_bpw_f_mono);
    int best = g_bpw_view_start, bestd = inner;
    SIZE sz;
    for (int i = g_bpw_view_start; i <= len; i++) {
        GetTextExtentPoint32W(dc, g_bpw_dest_edit + g_bpw_view_start,
                              i - g_bpw_view_start, &sz);
        int d = sz.cx - inner;
        if (d < 0) d = -d;
        if (d < bestd) { bestd = d; best = i; }
        if (sz.cx > inner + 40) break;   /* past the click: done */
    }
    SelectObject(dc, of);
    ReleaseDC(tmp, dc);
    g_bpw_caret = best;
    bpw_caret_clamp();
    bpw_caret_trace("click");
}

/* the DIRECTORY-EXISTENCE probe for Create: the destination's
 * parent directory must exist.  "C:\x\y" -> "C:\x"; a bare name or
 * a drive root always passes (the cwd / the drive exist). */
static int bpw_dest_dir_exists(void) {
    char u8[1200];
    w16_to_u8(g_bpw_dest_edit, u8, sizeof u8);
    if (!u8[0]) return 0;
    bp_unquote(u8);
    char norm[1400];
    bpw_dest_normalize(u8, norm, sizeof norm);
    /* find the last separator */
    char *sl = strrchr(norm, '\\');
    char *sl2 = strrchr(norm, '/');
    if (sl2 && (!sl || sl2 > sl)) sl = sl2;
    char dir[1400];
    if (!sl) {
        /* bare name: the cwd (the wizard's working directory) */
        snprintf(dir, sizeof dir, ".");
    } else if (sl == norm) {
        snprintf(dir, sizeof dir, "/");   /* the root */
    } else if (sl - norm == 2 && norm[1] == ':') {
        snprintf(dir, sizeof dir, "%c:%c", norm[0], norm[2] ? '\\' : '\\');
    } else {
        size_t dl = (size_t)(sl - norm);
        if (dl >= sizeof dir) return 0;
        memcpy(dir, norm, dl); dir[dl] = 0;
    }
    /* a trailing "C:" (no slash) means the drive root: exists */
    wchar_t w[1400];
    u8_to_w16(dir, w, 1400);
    DWORD at = GetFileAttributesW(w);
    if (at == INVALID_FILE_ATTRIBUTES) return 0;
    return (at & FILE_ATTRIBUTE_DIRECTORY) ? 1 : 0;
}

/* ==========================================================================
 * THE PAINTER
 * ==========================================================================
 * Custom WM_PAINT: every page, one pass, double-buffered to a memory
 * bitmap (the lesson: never partial-draw a themed surface).*/

/* one bottom button ( `g` is the eased 0..1 hover
 * glow; the endpoints are the old binary colors, the transition is
 * the official Okay button's interpolation) */
static void bpw_draw_btn(HDC dc, RECT r, const wchar_t *label,
                         int enabled, int hovered, int focused,
                         float g) {
    HBRUSH nb = (HBRUSH)GetStockObject(NULL_BRUSH);
    if (!enabled) {
        HBRUSH fb = CreateSolidBrush(bp_th(RGB(40, 40, 46)));
        RECT rr = r; FillRect(dc, &rr, fb); DeleteObject(fb);
        HPEN pen = CreatePen(PS_SOLID, 1, bp_th(RGB(58, 58, 66)));
        SelectObject(dc, pen); SelectObject(dc, nb);
        Rectangle(dc, r.left, r.top, r.right, r.bottom);
        DeleteObject(pen);
        SetTextColor(dc, bp_txt_on_face(bp_th(RGB(40, 40, 46)),
                                        bp_th(RGB(100, 100, 108))));
    } else {
        /* the red-glow treatment: rest steel, hover warms (eased),
         * focused carries the accent frame (the keyboard's answer). */
        COLORREF face = bpw_lerp(bp_th(RGB(56, 56, 64)), bp_th(RGB(88, 38, 34)), g);
        HBRUSH fb = CreateSolidBrush(face);
        RECT rr = r; FillRect(dc, &rr, fb); DeleteObject(fb);
        COLORREF border = focused ? bp_th(RGB(229, 57, 53))
            : bpw_lerp(bp_th(RGB(96, 96, 110)), bp_th(RGB(229, 57, 53)), g);
        HPEN pen = CreatePen(PS_SOLID, 1, border);
        SelectObject(dc, pen); SelectObject(dc, nb);
        Rectangle(dc, r.left, r.top, r.right, r.bottom);
        DeleteObject(pen);
        SetTextColor(dc, bp_txt_on_face(face,
                bpw_lerp(bp_th(RGB(235, 235, 238)), bp_txt_hi(), g)));
    }
    SetBkMode(dc, TRANSPARENT);
    SelectObject(dc, g_bpw_f_btn);
    DrawTextW(dc, label, -1, &r, DT_CENTER | DT_VCENTER | DT_SINGLELINE);
}

/* the radio circle pair (page 0): "circle choices, grow red when
 * clicked" -- an 18px ring that GROWS to 20px and fills accent when
 * selected; greyed descriptions to the right. */
static void bpw_draw_radio(HDC dc, int x, int y, int selected,
                           int focused) {
    /*     * 14px circle (smaller), a LIGHT red ring that does NOT glow on
     * selection, and a softly GLOWING inner dot as the only selection
     * cue.  The geometry is one square box -> GDI Ellipse draws a
     * perfect circle; the old 18->20px grow read as a blob. */
    const int R = 7;                    /* outer radius: 14px circle */
    int cx = x + 10, cy = y + 24;       /* same row center */
    HBRUSH nb = (HBRUSH)GetStockObject(NULL_BRUSH);
    /* the ring: light red when selected, grey otherwise; the focused
     * (keyboard) row carries a brighter grey ring -- no glow change
     * between selected and not (selection is the dot's job alone) */
    COLORREF ring = selected ? bp_th(RGB(240, 128, 120))      /* light red */
                : (focused  ? bp_th(RGB(200, 200, 208))
                            : bp_th(RGB(150, 150, 158)));
    HBRUSH hole = CreateSolidBrush(bp_th(RGB(28, 28, 32)));   /* the field */
    HBRUSH ob = (HBRUSH)SelectObject(dc, hole);
    HPEN pen = CreatePen(PS_SOLID, 1, ring);
    HPEN op = (HPEN)SelectObject(dc, pen);
    Ellipse(dc, cx - R, cy - R, cx + R + 1, cy + R + 1);
    SelectObject(dc, ob); SelectObject(dc, op);
    DeleteObject(pen); DeleteObject(hole);
    if (selected) {
        /* the inner dot, THREE layers: an 8px halo at a light-red
         * blended into the field (the slight glow), a 6px softer
         * red, and the 4px solid accent core */
        HBRUSH h1 = CreateSolidBrush(bp_th(RGB(74, 40, 38)));  /* halo base */
        HBRUSH h2 = CreateSolidBrush(bp_th(RGB(196, 92, 84))); /* mid */
        HBRUSH h3 = CreateSolidBrush(bp_th(RGB(240, 128, 120))); /* core */
        HPEN np = (HPEN)GetStockObject(NULL_PEN);
        op = (HPEN)SelectObject(dc, np);
        ob = (HBRUSH)SelectObject(dc, h1);
        Ellipse(dc, cx - 4, cy - 4, cx + 5, cy + 5);    /* 8px halo */
        SelectObject(dc, h2);
        Ellipse(dc, cx - 3, cy - 3, cx + 4, cy + 4);    /* 6px mid  */
        SelectObject(dc, h3);
        Ellipse(dc, cx - 2, cy - 2, cx + 3, cy + 3);    /* 4px core */
        SelectObject(dc, ob); SelectObject(dc, op);
        DeleteObject(h1); DeleteObject(h2); DeleteObject(h3);
    }
}

static void bpw_paint(HDC dc, RECT rc) {
    /* the double buffer */
    HDC mem = CreateCompatibleDC(dc);
    HBITMAP bm = CreateCompatibleBitmap(dc, rc.right, rc.bottom);
    HBITMAP obm = (HBITMAP)SelectObject(mem, bm);
    SetBkMode(mem, TRANSPARENT);

    /* field */
    HBRUSH bg = CreateSolidBrush(bp_th(RGB(28, 28, 32)));
    RECT all = rc; FillRect(mem, &all, bg); DeleteObject(bg);

    /* the title band: "BranPlayer Playlist File Creation" */
    SetTextColor(mem, bp_th(RGB(230, 230, 234)));
    SelectObject(mem, g_bpw_f_title);
    RECT tr = { 24, 18, rc.right - 24, 52 };
    DrawTextW(mem, L"BranPlayer Playlist File Creation", -1, &tr,
              DT_LEFT | DT_VCENTER | DT_SINGLELINE);
    /* the hairline under the title */
    HPEN lp = CreatePen(PS_SOLID, 1, bp_th(RGB(58, 58, 66)));
    HPEN op = (HPEN)SelectObject(mem, lp);
    MoveToEx(mem, 24, 58, NULL); LineTo(mem, rc.right - 24, 58);
    SelectObject(mem, op); DeleteObject(lp);

    /* the page body area */
    RECT body = { 24, 70, rc.right - 24, rc.bottom - 66 };

    /* the buttons (every page, page-appropriate labels/enables) */
    RECT rb, rn, rcn;
    bpw_btn_rects(rc, &rb, &rn, &rcn);
    bpw_draw_btn(mem, rb, bpw_btn_label(g_bpw_page, 0),
                 bpw_btn_enabled(g_bpw_page, 0), g_bpw_btn_hover[0],
                 g_bpw_focus == 0, g_bpw_btn_glow[0]);
    /* THE CREATE HIGHLIGHT -- on page 2 the
     * Create button is the page's whole answer; when the destination
     * is valid (folder exists, text present) it carries the ACCENT
     * when the location is valid / auto-picked"), while Back/Cancel
     * keep the neutral rest.  The glow ramp still rides on top. */
    {
        float cg = g_bpw_btn_glow[1];
        int hl = (g_bpw_page == 2
                  && bpw_btn_enabled(g_bpw_page, 1));
        if (hl && cg < 0.35f) cg = 0.35f;   /* the always-warm floor */
        bpw_draw_btn(mem, rn, bpw_btn_label(g_bpw_page, 1),
                     bpw_btn_enabled(g_bpw_page, 1),
                     g_bpw_btn_hover[1] || hl,
                     g_bpw_focus == 1 || hl, cg);
    }
    bpw_draw_btn(mem, rcn, bpw_btn_label(g_bpw_page, 2),
                 bpw_btn_enabled(g_bpw_page, 2), g_bpw_btn_hover[2],
                 g_bpw_focus == 2, g_bpw_btn_glow[2]);

    /* ---------------- page 0: Pick an option. ------------------------- */
    if (g_bpw_page == 0) {
        SetTextColor(mem, bp_th(RGB(230, 230, 234)));
        SelectObject(mem, g_bpw_f_page);
        RECT ht = { 24, 72, rc.right - 24, 100 };
        DrawTextW(mem, L"Pick an option.", -1, &ht,
                  DT_LEFT | DT_VCENTER | DT_SINGLELINE);
        /* the two radio rows */
        struct { const wchar_t *name; const wchar_t *desc; } rows[2] = {
            { L"Location Embedded",
              L"BranPlayer will embed the location of the selected "
              L"media files to the playlist file. If BranPlayer cannot "
              L"find the file on the computer (moved, deleted, not "
              L"found) the file will be skipped. Saves disk space, but "
              L"not recommended for moving across systems." },
            { L"Files Embedded",
              L"BranPlayer will compress every selected media file into "
              L"one playlist file. Highly recommended for moving across "
              L"systems, but can take up a lot of disk space depending "
              L"on how many files you have selected." },
        };
        int ry = 108;
        for (int i = 0; i < 2; i++) {
            int sel = (g_bpw.mode == 1 + i);
            bpw_draw_radio(mem, 36, ry, sel, g_bpw_radio_focus == i);
            /* the row's hit rect: 36..rc.right-24, 48px tall */
            /* name: highlighted when selected (the theme's own
             * highlight-ink polarity -- white on dark, ink on light /
             * black on HC-light), normal otherwise.  r33 themed the
             * literal WHITE here: on the light field paper that is
             * white-on-white, i.e. the SELECTED option's title was the
             * one invisible label on the page (r34 FIELD screenshot 1). */
            SetTextColor(mem, sel ? bp_txt_hi()
                                  : bp_th(RGB(230, 230, 234)));
            SelectObject(mem, g_bpw_f_body);
            RECT nr = { 70, ry + 6, rc.right - 24, ry + 30 };
            DrawTextW(mem, rows[i].name, -1, &nr,
                      DT_LEFT | DT_VCENTER | DT_SINGLELINE);
            /* description: GREYED, to the right of the name column */
            SetTextColor(mem, bp_th(RGB(150, 150, 158)));
            SelectObject(mem, g_bpw_f_small);
            RECT dr2 = { 70, ry + 30, rc.right - 40, ry + 118 };
            DrawTextW(mem, rows[i].desc, -1, &dr2,
                      DT_LEFT | DT_TOP | DT_WORDBREAK);
            ry += 124;
        }
    }
    /* ---------------- page 1: Select media files. ---------------------- */
    else if (g_bpw_page == 1) {
        SetTextColor(mem, bp_th(RGB(230, 230, 234)));
        SelectObject(mem, g_bpw_f_page);
        RECT ht = { 24, 72, rc.right - 24, 100 };
        DrawTextW(mem, L"Select media files.", -1, &ht,
                  DT_LEFT | DT_VCENTER | DT_SINGLELINE);
        SetTextColor(mem, bp_th(RGB(150, 150, 158)));
        SelectObject(mem, g_bpw_f_small);
        RECT st = { 24, 100, rc.right - 24, 120 };
        DrawTextW(mem,
                  L"Drag and drop media files into the box below or "
                  L"click Open file(s) to select media.", -1, &st,
                  DT_LEFT | DT_VCENTER | DT_SINGLELINE);
        /* the live session summary -- the file
         * count and the total size (Location mode: what the playlist
         * references; Files mode: what will be embedded), right-
         * aligned on the same row so it never fights the hint. */
        if (g_bpw.nfiles > 0) {
            uint64_t tot = 0;
            for (int i = 0; i < g_bpw.nfiles; i++) {
                wchar_t w[1024];
                u8_to_w16(g_bpw.files[i], w, 1024);
                HANDLE hf = CreateFileW(w, GENERIC_READ,
                                        FILE_SHARE_READ, NULL,
                                        OPEN_EXISTING,
                                        FILE_ATTRIBUTE_NORMAL, NULL);
                if (hf != INVALID_HANDLE_VALUE) {
                    LARGE_INTEGER sz;
                    if (GetFileSizeEx(hf, &sz) && sz.QuadPart > 0)
                        tot += (uint64_t)sz.QuadPart;
                    CloseHandle(hf);
                }
            }
            wchar_t sum[160];
            if (tot >= 1024ull * 1024 * 1024)
                _snwprintf(sum, 160, L"%d file%s, %.2f GB",
                           g_bpw.nfiles,
                           g_bpw.nfiles == 1 ? L"" : L"s",
                           (double)tot / (1024.0 * 1024 * 1024));
            else if (tot >= 1024ull * 1024)
                _snwprintf(sum, 160, L"%d file%s, %.1f MB",
                           g_bpw.nfiles,
                           g_bpw.nfiles == 1 ? L"" : L"s",
                           (double)tot / (1024.0 * 1024));
            else
                _snwprintf(sum, 160, L"%d file%s, %.0f KB",
                           g_bpw.nfiles,
                           g_bpw.nfiles == 1 ? L"" : L"s",
                           (double)tot / 1024.0);
            SetTextColor(mem, bp_th(RGB(150, 150, 158)));
            SelectObject(mem, g_bpw_f_small);
            RECT sr = st;
            DrawTextW(mem, sum, -1, &sr,
                      DT_RIGHT | DT_VCENTER | DT_SINGLELINE);
        }

        /* the drop box: rounded rectangle, panel fill, accent dashed
         * border on hover/dragover */
        RECT box = { 40, 126, rc.right - 40, rc.bottom - 70 };
        HBRUSH pb = CreateSolidBrush(g_bpw_box_hover ? bp_th(RGB(44, 40, 44))
                                                     : bp_th(RGB(36, 36, 42)));
        HRGN rgn = CreateRoundRectRgn(box.left, box.top, box.right + 1,
                                      box.bottom + 1, 12, 12);
        FillRgn(mem, rgn, pb);
        DeleteObject(pb);
        HBRUSH bbr = CreateSolidBrush(
            g_bpw_box_hover ? bp_th(RGB(229, 57, 53)) : bp_th(RGB(64, 64, 72)));
        FrameRgn(mem, rgn, bbr, 1, 1);
        DeleteObject(rgn); DeleteObject(bbr);

        /* the file chips: rounded, one per row, X on the right side.
 * the highlighted chip (keyboard) carries
         * the accent edge; a DRAGGED chip lifts (a brighter face +
         * the accent frame) and the others part around the live gap. */
        int chip_h = 34, pad = 10;
        int vis_h = box.bottom - box.top - pad * 2;
        int max_vis = vis_h / (chip_h + 6);
        if (max_vis < 1) max_vis = 1;
        /* clamp the scroll */
        if (g_bpw_box_scroll > g_bpw.nfiles - 1)
            g_bpw_box_scroll = g_bpw.nfiles - 1;
        if (g_bpw_box_scroll < 0) g_bpw_box_scroll = 0;
        /* the drag: the insertion gap is a ROW index among the visible
         * rows (the drop reorders into it); the lifted chip draws at
         * the pointer below */
        for (int i = 0; i < g_bpw.nfiles; i++) {
            int vis = i - g_bpw_box_scroll;
            if (vis < 0) continue;
            if (vis >= max_vis) break;
            int cy = box.top + pad + vis * (chip_h + 6);
            RECT chip = { box.left + pad, cy,
                          box.right - pad, cy + chip_h };
            /* the dragged chip draws at the POINTER (lifted) */
            int lift = (g_bpw_drag_chip == i);
            if (lift) {
                chip.top = g_bpw_drag_y - chip_h / 2;
                chip.bottom = chip.top + chip_h;
                if (chip.top < box.top + 2) {
                    chip.bottom = box.top + 2 + chip_h;
                    chip.top = box.top + 2;
                }
                if (chip.bottom > box.bottom - 2) {
                    chip.bottom = box.bottom - 2;
                    chip.top = chip.bottom - chip_h;
                }
            }
            int sel = (g_bpw_chip_sel == i) && !lift;
            HBRUSH cb2 = CreateSolidBrush(
                lift ? bp_th(RGB(64, 46, 44))
                : (g_bpw_x_hover == i) ? bp_th(RGB(52, 44, 44))
                : sel ? bp_th(RGB(52, 48, 52))
                      : bp_th(RGB(46, 46, 54)));
            HRGN crgn = CreateRoundRectRgn(chip.left, chip.top,
                                           chip.right + 1, chip.bottom + 1,
                                           8, 8);
            FillRgn(mem, crgn, cb2);
            DeleteObject(cb2);
            /* the accent frame: the selected chip or the lifted one */
            if (sel || lift) {
                HBRUSH fb2 = CreateSolidBrush(bp_th(RGB(229, 57, 53)));
                FrameRgn(mem, crgn, fb2, 1, 1);
                DeleteObject(fb2);
            }
            DeleteObject(crgn);
            /* the name (u8 -> w16, ellipsized head) */
            wchar_t wn[600];
            u8_to_w16(g_bpw.files[i], wn, 600);
            SetTextColor(mem, lift ? bp_txt_hi()   /* never white on a light-theme chip */
                                   : bp_th(RGB(216, 216, 222)));
            SelectObject(mem, g_bpw_f_body);
            RECT tx = chip; tx.left += 12; tx.right -= 56;
            DrawTextW(mem, wn, -1, &tx,
                      DT_LEFT | DT_VCENTER | DT_SINGLELINE
                      | DT_PATH_ELLIPSIS);
            /* the X button */
            int xcx = chip.right - 30, xcy = (chip.top + chip.bottom) / 2;
            SetTextColor(mem, (g_bpw_x_hover == i)
                          ? bp_th(RGB(229, 57, 53)) : bp_th(RGB(150, 150, 158)));
            HPEN xp = CreatePen(PS_SOLID, 1, GetTextColor(mem));
            HPEN xo = (HPEN)SelectObject(mem, xp);
            MoveToEx(mem, xcx - 5, xcy - 5, NULL);
            LineTo(mem, xcx + 6, xcy + 6);
            MoveToEx(mem, xcx + 5, xcy - 5, NULL);
            LineTo(mem, xcx - 6, xcy + 6);
            SelectObject(mem, xo); DeleteObject(xp);
        }
        /* the DRAG GAP: a 4px accent line + the parted spacing cue at
         * the live insertion row (drawn between the chips) */
        if (g_bpw_drag_chip >= 0 && g_bpw_drag_gap >= 0) {
            int gy = g_bpw_drag_gap;     /* a visible-row index */
            if (gy >= 0 && gy <= max_vis) {
                int ly = box.top + pad + gy * (chip_h + 6) - 3;
                if (ly < box.top + 2) ly = box.top + 2;
                if (ly > box.bottom - 6) ly = box.bottom - 6;
                HPEN gp = CreatePen(PS_SOLID, 2, bp_th(RGB(229, 57, 53)));
                HPEN go = (HPEN)SelectObject(mem, gp);
                MoveToEx(mem, box.left + pad + 4, ly, NULL);
                LineTo(mem, box.right - pad - 4, ly);
                SelectObject(mem, go); DeleteObject(gp);
            }
        }
        /* empty hint */
        if (g_bpw.nfiles == 0) {
            SetTextColor(mem, bp_th(RGB(110, 110, 120)));
            SelectObject(mem, g_bpw_f_body);
            DrawTextW(mem, L"Drop files here", -1, &box,
                      DT_CENTER | DT_VCENTER | DT_SINGLELINE);
        }
        /* the scrollbar when needed */
        if (g_bpw.nfiles > max_vis) {
            int sb_h = box.bottom - box.top - 4;
            int th = sb_h * max_vis / g_bpw.nfiles;
            if (th < 24) th = 24;
            int ty = box.top + 2
                + (sb_h - th) * g_bpw_box_scroll / (g_bpw.nfiles - 1);
            RECT sb = { box.right - 8, ty, box.right - 3, ty + th };
            HBRUSH sbb = CreateSolidBrush(bp_th(RGB(70, 70, 80)));
            FillRect(mem, &sb, sbb); DeleteObject(sbb);
        }
        /* Open file(s) sits at the BOTTOM
         * RIGHT of the page BODY, CLEAR of the bottom-button row --
         * 378..406 collided with the Back/Next/Cancel row at
         * 396..426).  The button row top is rc.bottom-44; the open
         * button parks 12px above it, right-aligned with the box. */
        int ow = 120, oh = 28;
        int rowtop = rc.bottom - 14 - 30 - 12;   /* the btn row top -12 */
        RECT ob = { box.right - ow, rowtop - oh - 4,
                    box.right, rowtop - 4 };
        if (ob.top < box.bottom + 6) {           /* tiny-window guard */
            ob.top = box.bottom + 6;
            ob.bottom = ob.top + oh;
        }
        bpw_draw_btn(mem, ob, L"Open file(s)", 1, g_bpw_openbtn_hover,
                     g_bpw_focus == 3, g_bpw_btn_glow[3]);
        g_bpw_openbtn_r = ob;
        g_bpw_box_r = box;
    }
    /* ---------------- page 2: Choose a Location. ------------------------ */
    else if (g_bpw_page == 2) {
        SetTextColor(mem, bp_th(RGB(230, 230, 234)));
        SelectObject(mem, g_bpw_f_page);
        RECT ht = { 24, 72, rc.right - 24, 100 };
        DrawTextW(mem, L"Choose a Location.", -1, &ht,
                  DT_LEFT | DT_VCENTER | DT_SINGLELINE);
        SetTextColor(mem, bp_th(RGB(150, 150, 158)));
        SelectObject(mem, g_bpw_f_small);
        RECT st = { 24, 100, rc.right - 24, 124 };
        DrawTextW(mem,
                  L"Choose a location where BranPlayer will write the "
                  L"file to.", -1, &st, DT_LEFT | DT_TOP | DT_WORDBREAK);

        SetTextColor(mem, bp_th(RGB(190, 190, 196)));
        SelectObject(mem, g_bpw_f_body);
        RECT lt = { 24, 148, 200, 170 };
        DrawTextW(mem, L"Location:", -1, &lt,
                  DT_LEFT | DT_VCENTER | DT_SINGLELINE);

        /* the edit: a panel rect + the live text (caret drawn when
         * focused) + Browse button on the right */
        RECT ed = { 24, 176, rc.right - 24 - 110, 206 };
        HBRUSH eb = CreateSolidBrush(bp_th(RGB(22, 22, 26)));
        FillRect(mem, &ed, eb); DeleteObject(eb);
        HPEN ep = CreatePen(PS_SOLID, 1,
                            g_bpw_focus == 4 ? bp_th(RGB(229, 57, 53))
                                             : bp_th(RGB(70, 70, 80)));
        HBRUSH nb3 = (HBRUSH)GetStockObject(NULL_BRUSH);
        SelectObject(mem, ep); SelectObject(mem, nb3);
        Rectangle(mem, ed.left, ed.top, ed.right, ed.bottom);
        DeleteObject(ep);
        SetTextColor(mem, bp_th(RGB(230, 230, 234)));
        SelectObject(mem, g_bpw_f_mono);
        RECT tx = ed; tx.left += 10; tx.right -= 10;
        /* THE FULL PATH, never truncated -- a
         * sliding window over the text (no DT_PATH_ELLIPSIS anywhere
         * in the edit): the head is visible first; the view advances
         * one glyph per caret step past the right edge (the
         * left-to-right reveal). */
        {
            int avail = (ed.right - 10) - (ed.left + 10);
            bpw_view_sync(mem, avail);
            int vlen = (int)wcslen(g_bpw_dest_edit) - g_bpw_view_start;
            RECT tv = tx;
            tv.right = tx.right + 40;    /* the tail may clip at the
                                           * frame; never ellipsized */
            DrawTextW(mem, g_bpw_dest_edit + g_bpw_view_start, vlen,
                      &tv, DT_LEFT | DT_VCENTER | DT_SINGLELINE
                      | DT_NOPREFIX);
        }
        /* the caret draws AT ITS POSITION (the
         * arrow keys / a click place it mid-string); the blink rides
         * the same 400ms cadence. */
        if (g_bpw_focus == 4 && (g_bpw_anim / 400) % 2 == 0) {
            bpw_caret_clamp();
            int cx = bpw_caret_x(mem, ed);
            HPEN cp = CreatePen(PS_SOLID, 1, bp_th(RGB(229, 57, 53)));
            HPEN co = (HPEN)SelectObject(mem, cp);
            MoveToEx(mem, cx, ed.top + 5, NULL);
            LineTo(mem, cx, ed.bottom - 5);
            SelectObject(mem, co); DeleteObject(cp);
        }
        g_bpw_edit_r = ed;
        /* Browse... */
        RECT bb = { rc.right - 24 - 96, 176, rc.right - 24, 206 };
        bpw_draw_btn(mem, bb, L"Browse...", 1, g_bpw_dest_hover,
                     g_bpw_focus == 5, g_bpw_btn_glow[4]);
        g_bpw_browse_r = bb;

        char norm[1400];
        {
            char u8d[1200];
            w16_to_u8(g_bpw_dest_edit, u8d, sizeof u8d);
            bpw_dest_normalize(u8d, norm, sizeof norm);
        }
        SetTextColor(mem, bp_th(RGB(150, 150, 158)));
        SelectObject(mem, g_bpw_f_small);
        RECT pv = { 24, 220, rc.right - 24, 240 };
        wchar_t wnorm[1400];
        u8_to_w16(norm, wnorm, 1400);
        wchar_t pvline[1500];
        _snwprintf(pvline, 1500, L"BranPlayer will write to: %ls",
                   wnorm);
        DrawTextW(mem, pvline, -1, &pv,
                  DT_LEFT | DT_VCENTER | DT_SINGLELINE | DT_PATH_ELLIPSIS
                  | DT_END_ELLIPSIS);

        /* the live folder check -- Create stays
         * greyed until the destination's folder exists; this line says
         * WHY (red) or confirms readiness (dim). */
        if (g_bpw_edited && g_bpw_dest_edit[0]) {
            SetTextColor(mem, bpw_dest_dir_exists()
                              ? bp_th(RGB(150, 150, 158)) : bp_th(RGB(229, 57, 53)));
            SelectObject(mem, g_bpw_f_small);
            RECT cl = { 24, 250, rc.right - 24, 270 };
            DrawTextW(mem, bpw_dest_dir_exists()
                      ? L"Click Create to begin creating the file."
                      : L"The folder does not exist. Create it first, "
                        L"then click Create.", -1,
                      &cl, DT_LEFT | DT_VCENTER | DT_SINGLELINE
                      | DT_END_ELLIPSIS);
        }
    }
    /* ---------------- page 3: Installing... ----------------------------- */
    else if (g_bpw_page == 3) {
        SetTextColor(mem, bp_th(RGB(230, 230, 234)));
        SelectObject(mem, g_bpw_f_page);
        RECT ht = { 24, 72, rc.right - 24, 100 };
        DrawTextW(mem, L"Creating...", -1, &ht,
                  DT_LEFT | DT_VCENTER | DT_SINGLELINE);
        SetTextColor(mem, bp_th(RGB(190, 190, 196)));
        SelectObject(mem, g_bpw_f_small);
        RECT st = { 24, 104, rc.right - 24, 148 };
        DrawTextW(mem,
                  L"Your BranPlayer Playlist file is being created. "
                  L"Please wait. This may take up to several minutes "
                  L"depending on how many media files are being "
                  L"embedded.", -1, &st,
                  DT_LEFT | DT_TOP | DT_WORDBREAK);

        SetTextColor(mem, bp_th(RGB(150, 150, 158)));
        SelectObject(mem, g_bpw_f_small);
        RECT sl = { 24, 158, rc.right - 24, 176 };
        DrawTextW(mem, L"Status:", -1, &sl,
                  DT_LEFT | DT_VCENTER | DT_SINGLELINE);

        /* THE GLOW SWEEP -- the Windows-Explorer
         * fill for the DONE portion and, over the whole track, a soft
         * bright band that FADES in from the left edge, sweeps to the
         * right, and fades out at the right edge (one continuous
         * left-to-right pass, then the next).  The old barber pole
         * (diagonal stripes scrolling forever) is gone.  The sweep is
         * per-pixel via a 24bpp DIB: base accent, plus a smooth
         * raised-cosine brightness whose peak position rides
         * g_bpw_anim (one full sweep per ~2.4s). */
        RECT bar = { 24, 180, rc.right - 24, 206 };
        g_bpw_bar_r = bar;
        {
            int bw = bar.right - bar.left, bh = bar.bottom - bar.top;
            int pct = g_bpw.overall_pct;
            if (pct < 0) pct = 0; if (pct > 100) pct = 100;
            /* frame + panel base */
            HBRUSH pb2 = CreateSolidBrush(bp_th(RGB(22, 22, 26)));
            FillRect(mem, &bar, pb2); DeleteObject(pb2);
            /* the accent fill = the done portion (accurate: driven by
             * the byte-weighted progress, never a fake 100).
 * the bar is ALWAYS RED + ALWAYS
             * ANIMATED -- the sweep runs over the FULL TRACK even at
             * 0% and 100% (the old code drew NOTHING when fw==0,
             * which turned the bar black/empty at job start and let
             * the timer stop repainting once the last repaint had a
             * static 100% fill: the "black and white / not animated"
             * field report).  The sweep band is drawn over the whole
             * width on the PANEL every frame, and the done-portion
             * accent fill clips underneath it. */
            int fw = bw * pct / 100;
            {
                static unsigned char dib[4096 * 32 * 3];
                int draw_w = bw;             /* the sweep covers the
                                              * WHOLE track */
                if (draw_w > 4096) draw_w = 4096;
                BITMAPINFO bi;
                memset(&bi, 0, sizeof bi);
                bi.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
                bi.bmiHeader.biWidth = draw_w;
                bi.bmiHeader.biHeight = -bh;   /* top-down */
                bi.bmiHeader.biPlanes = 1;
                bi.bmiHeader.biBitCount = 24;
                bi.bmiHeader.biCompression = BI_RGB;
                /* the sweep: peak pos goes 0 -> draw_w+SWEEP over one
                 * period; the band is a raised-cosine ~90px wide with
                 * a 60px fade-in from x=0 and fade-out at the end */
                const int SWEEP_W = 90, FADE = 60;
                int period = draw_w + SWEEP_W;
                int peak = (int)((g_bpw_anim * (uint64_t)period) / 2400)
                           % (period ? period : 1);
                for (int y = 0; y < bh; y++) {
                    unsigned char *row = dib + (size_t)y * draw_w * 3;
                    for (int x = 0; x < draw_w; x++) {
                        int dx = x - (peak - SWEEP_W / 2);
                        int boost = 0;
                        if (dx >= -SWEEP_W / 2 && dx <= SWEEP_W / 2) {
                            /* raised cosine across the band */
                            float ph = (dx + SWEEP_W / 2.0f)
                                       / (float)SWEEP_W;   /* 0..1 */
                            boost = (int)(90.0f
                                * (0.5f - 0.5f * cosf(ph * 6.283185f)));
                        }
                        /* the edge fades: brightness eases in over
                         * the first / last FADE px of the track */
                        float edge = 1.0f;
                        if (x < FADE) edge = 0.35f + 0.65f * x / FADE;
                        if (x > draw_w - FADE)
                            edge = 0.35f + 0.65f * (draw_w - x) / FADE;
                        boost = (int)(boost * edge);
                        /* the track: the DONE portion carries the full
                         * accent; the not-yet-done portion carries a
                         * DIMMED accent (never black/white -- the
                         * always-red order); the sweep band brightens
                         * whichever it crosses */
                        int r, g, b;
                        if (x < fw) { r = 229; g = 57; b = 53; }
                        else        { r = 96;  g = 34; b = 32; }
                        r += boost; g += boost / 2; b += boost / 2;
                        if (r > 255) r = 255;
                        if (g > 255) g = 255;
                        if (b > 255) b = 255;
                        row[x * 3 + 0] = (unsigned char)b;
                        row[x * 3 + 1] = (unsigned char)g;
                        row[x * 3 + 2] = (unsigned char)r;
                    }
                }
                StretchDIBits(mem, bar.left, bar.top, draw_w, bh,
                              0, 0, draw_w, bh, dib, &bi, DIB_RGB_COLORS,
                              SRCCOPY);
            }
            HPEN fp = CreatePen(PS_SOLID, 1, bp_th(RGB(70, 70, 80)));
            HBRUSH nb4 = (HBRUSH)GetStockObject(NULL_BRUSH);
            SelectObject(mem, fp); SelectObject(mem, nb4);
            Rectangle(mem, bar.left, bar.top, bar.right, bar.bottom);
            DeleteObject(fp);
        }

        /* the current-file line: "Embedding hi.mp3      94%" */
        {
            wchar_t wn[300];
            u8_to_w16(g_bpw.cur_name, wn, 300);
            SetTextColor(mem, bp_th(RGB(230, 230, 234)));
            SelectObject(mem, g_bpw_f_body);
            RECT fl = { 24, 216, rc.right - 24 - 80, 240 };
            DrawTextW(mem, wn, -1, &fl,
                      DT_LEFT | DT_VCENTER | DT_SINGLELINE
                      | DT_PATH_ELLIPSIS);
            /* the human anchor -- "i of n" */
            if (g_bpw.nfiles > 0) {
                wchar_t cnt[64];
                _snwprintf(cnt, 64, L"%d of %d",
                           g_bpw.cur_file + 1, g_bpw.nfiles);
                SetTextColor(mem, bp_th(RGB(150, 150, 158)));
                SelectObject(mem, g_bpw_f_small);
                RECT cr2 = fl;
                cr2.right = rc.right - 24 - 160;
                DrawTextW(mem, cnt, -1, &cr2,
                          DT_RIGHT | DT_VCENTER | DT_SINGLELINE);
            }
            wchar_t pct[32];
            if (g_bpw.phase == 2)
                _snwprintf(pct, 32, L"100%%");
            else {
                /* the honest number -- clamp the live value;
                 * a job that is not done NEVER shows 100 */
                int op = g_bpw.overall_pct;
                if (op < 0) op = 0;
                if (op > 99) op = 99;
                _snwprintf(pct, 32, L"%d%%", op);
            }
            RECT pl = { rc.right - 24 - 78, 216, rc.right - 24, 240 };
            DrawTextW(mem, pct, -1, &pl,
                      DT_RIGHT | DT_VCENTER | DT_SINGLELINE);
        }
        /* error line when failed */
        if (g_bpw.phase == 3) {
            SetTextColor(mem, bp_th(RGB(229, 57, 53)));
            SelectObject(mem, g_bpw_f_small);
            RECT er = { 24, 246, rc.right - 24, 300 };
            wchar_t we[600];
            u8_to_w16(g_bpw.err_msg, we, 600);
            DrawTextW(mem, we, -1, &er,
                      DT_LEFT | DT_TOP | DT_WORDBREAK);
        }
    }
    /* ---------------- page 4: Completed. -------------------------------- */
    else if (g_bpw_page == 4) {
        SetTextColor(mem, bp_th(RGB(230, 230, 234)));
        SelectObject(mem, g_bpw_f_page);
        RECT ht = { 24, 72, rc.right - 24, 100 };
        DrawTextW(mem, L"Completed.", -1, &ht,
                  DT_LEFT | DT_VCENTER | DT_SINGLELINE);
        SetTextColor(mem, bp_th(RGB(190, 190, 196)));
        SelectObject(mem, g_bpw_f_body);
        wchar_t wpath[1200];
        u8_to_w16(g_bpw.result_path, wpath, 1200);
        wchar_t line[1400];
        /* the result line carries the entry
         * count and the file size (the wizard's own honest summary) */
        {
            WIN32_FILE_ATTRIBUTE_DATA fa;
            double mb = 0;
            if (GetFileAttributesExW(wpath, GetFileExInfoStandard, &fa)
                && fa.nFileSizeHigh == 0) {
                mb = (double)fa.nFileSizeLow / (1024.0 * 1024);
            } else if (GetFileAttributesExW(wpath,
                                            GetFileExInfoStandard,
                                            &fa)) {
                mb = ((double)fa.nFileSizeHigh * 4294967296.0
                      + fa.nFileSizeLow) / (1024.0 * 1024);
            }
            _snwprintf(line, 1400,
                       L"File saved to \"%ls\"  (%d file%s, %.1f MB).",
                       wpath, g_bpw.nfiles,
                       g_bpw.nfiles == 1 ? L"" : L"s", mb);
        }
        RECT fr = { 24, 110, rc.right - 24, 170 };
        DrawTextW(mem, line, -1, &fr,
                  DT_LEFT | DT_TOP | DT_WORDBREAK);
    }

    /* ---- modal overlays ---- */
    /* BOTH notifications (the cancel confirm
     * AND the invalid-files notice) are REAL SEPARATE HWNDs drawn as
     * TOP-CENTER OVERLAYS over the wizard's own surface (see
     * bpw_notify_create) -- nothing paints here any more. */

    /* BUG-1 FIX: THE BLIT. The whole scene was drawn
     * into the double buffer and then THROWN AWAY -- nothing ever
     * copied `mem` to the window DC, so the wizard showed as an
     * unpainted (white on Windows / black under wine) rectangle and
     * every overlay (the cancel confirm, the notice) was invisible:
     * "the wizard is a white screen, closing it does nothing" was
     * exactly this -- the confirm came up but painted into the
     * buffer nobody sees.  One BitBlt makes the buffer real. */
    BitBlt(dc, 0, 0, rc.right, rc.bottom, mem, 0, 0, SRCCOPY);

    SelectObject(mem, obm);
    DeleteObject(bm);
    DeleteDC(mem);
    (void)op;
}
static RECT g_bpw_openbtn_r, g_bpw_box_r, g_bpw_edit_r, g_bpw_browse_r,
            g_bpw_bar_r;

/* ==========================================================================
 * THE INSTALL THREAD (page 3's writer)
 * ==========================================================================
 * Reads each selected file, runs brpl_write with the progress callback
 * (drives cur_file/cur_pct/overall_pct), writes the image to the
 * normalized destination, posts WM_APP+200 to the wizard when done.
 * Cancel sets cancel_req; the progress callback bails the writer
 * between entries (a partial .branpl is never left on disk).*/
static UINT g_bpw_wm_done;    /* registered at wizard start */

typedef struct {
    volatile int cancel;
} bpw_thr_t;


/* read one file fully (Win32, u8 path in) */
static uint8_t *bpw_read_file(const char *path, size_t *out_n) {
    wchar_t w[1024];
    u8_to_w16(path, w, 1024);
    HANDLE h = CreateFileW(w, GENERIC_READ, FILE_SHARE_READ, NULL,
                           OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, NULL);
    if (h == INVALID_HANDLE_VALUE) return NULL;
    LARGE_INTEGER sz;
    if (!GetFileSizeEx(h, &sz) || sz.QuadPart < 0) {
        CloseHandle(h); return NULL;
    }
    uint8_t *b = (uint8_t *)malloc((size_t)sz.QuadPart
                                   ? (size_t)sz.QuadPart : 1);
    if (!b) { CloseHandle(h); return NULL; }
    size_t got = 0, n = (size_t)sz.QuadPart;
    while (got < n) {
        DWORD chunk = 0;
        DWORD want = (DWORD)((n - got > (1u << 30))
                             ? (1u << 30) : (n - got));
        if (!ReadFile(h, b + got, want, &chunk, NULL) || !chunk) {
            free(b); CloseHandle(h); return NULL;
        }
        got += chunk;
    }
    CloseHandle(h);
    *out_n = n;
    return b;
}

static DWORD WINAPI bpw_install_thread(void *p) {
    /* STREAMED creation, two passes -- the 1 GiB
     * cap is gone and the old thread (every payload in RAM at once)
     * would ask for the whole session in memory.  The format's table
     * is FRONT-LOADED, so the file is built in place:
     *   1. size every file, sum the table size, create the
     *      destination with a ZEROED placeholder of 16 + table bytes;
     *   2. per file: read it, pack it (BranLZ or raw + the CRC),
     *      STREAM the packed bytes at the file pointer, record the
     *      table row, free the file -- ONE file in RAM at any moment;
     *   3. seek back to 0 and write the real header + table.
     * PROGRESS is BYTE-WEIGHTED (the pack pass is 90% by source
     * bytes, the table rewrite 10%) so the bar reflects real work and
     * NEVER shows 100 before phase 2. */
    bpw_thr_t *t = (bpw_thr_t *)p;
    int n = g_bpw.nfiles;
    int cancelled = 0, failed = 0;
    brpl_buf_t bb = {0};
    uint8_t *hdr = NULL;
    size_t hdr_n = 0;
    HANDLE ho = INVALID_HANDLE_VALUE;

    /* the destination (normalized once) */
    char norm[1400];
    {
        char u8d[1200];
        w16_to_u8(g_bpw_dest_edit, u8d, sizeof u8d);
        bpw_dest_normalize(u8d, norm, sizeof norm);
    }
    wchar_t wnorm[1400];
    u8_to_w16(norm, wnorm, 1400);

    /* pass 0: the byte totals + the table size */
    uint64_t total_bytes = 0;
    size_t table_sz = 16;
    uint64_t *fsz = (uint64_t *)calloc((size_t)n, sizeof(uint64_t));
    if (!fsz) { failed = 1;
        snprintf(g_bpw.err_msg, sizeof g_bpw.err_msg,
                 "BranPlayer could not start the file creation.");
        goto out; }
    for (int i = 0; i < n; i++) {
        wchar_t w[1024];
        u8_to_w16(g_bpw.files[i], w, 1024);
        HANDLE hf = CreateFileW(w, GENERIC_READ, FILE_SHARE_READ, NULL,
                                OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL,
                                NULL);
        if (hf != INVALID_HANDLE_VALUE) {
            LARGE_INTEGER sz;
            if (GetFileSizeEx(hf, &sz) && sz.QuadPart > 0)
                fsz[i] = (uint64_t)sz.QuadPart;
            CloseHandle(hf);
        }
        total_bytes += fsz[i];
        table_sz += 20 + strlen(bp_name_of(g_bpw.files[i]));
    }
    if (total_bytes == 0) total_bytes = 1;   /* degenerate guard */

    /* begin the table */
    if (brpl_write3_begin(&bb,
                          (uint8_t)(g_bpw.mode == 1 ? BRANPL_MODE_LOC
                                                    : BRANPL_MODE_FILES),
                          total_bytes, (uint32_t)n) != 0) {
        failed = 1;
        snprintf(g_bpw.err_msg, sizeof g_bpw.err_msg,
                 "BranPlayer could not create the playlist file.");
        goto out;
    }

    /* the destination file + the zeroed table placeholder */
    ho = CreateFileW(wnorm, GENERIC_WRITE, 0, NULL, CREATE_ALWAYS,
                     FILE_ATTRIBUTE_NORMAL, NULL);
    if (ho == INVALID_HANDLE_VALUE) {
        snprintf(g_bpw.err_msg, sizeof g_bpw.err_msg,
                 "BranPlayer cannot write to \"%s\". Check the "
                 "location and try again.", norm);
        failed = 1; goto out;
    }
    {
        /* write the placeholder (the v2 prelude + inner header +
         * table rows) as zeros; the real sealed header+table image
 * lands there at the end */
        uint64_t left = (uint64_t)BRPL2_PRELUDE + table_sz;
        static const char z[4096] = {0};
        while (left > 0) {
            DWORD chunk = 0;
            DWORD want = left > sizeof z ? (DWORD)sizeof z
                                         : (DWORD)left;
            if (!WriteFile(ho, z, want, &chunk, NULL) || !chunk) {
                snprintf(g_bpw.err_msg, sizeof g_bpw.err_msg,
                         "BranPlayer could not start writing \"%s\" "
                         "(disk full?).", norm);
                failed = 1; goto out;
            }
            left -= chunk;
        }
    }

    /* the ABSOLUTE file offset of the next payload to stream.
     * The seal's keystream is position-keyed, so every chunk is
     * sealed IN PLACE right before its WriteFile -- no whole-file
     * pass, the wizard's peak memory stays one file + the packed
 * output (the rule holds under the seal). */
    uint64_t pay_abs = (uint64_t)BRPL2_PRELUDE + table_sz;
    /* pass 1: pack + stream every entry */
    for (int i = 0; i < n; i++) {
        if (t->cancel || g_bpw.cancel_req) { cancelled = 1; goto out; }
        g_bpw.cur_file = i;
        snprintf(g_bpw.cur_name, sizeof g_bpw.cur_name, "%s",
                 bp_name_of(g_bpw.files[i]));
        g_bpw.cur_pct = 0;
        {
            uint64_t done = 0;
            for (int j = 0; j < i; j++) done += fsz[j];
            g_bpw.overall_pct = (int)(done * 90 / total_bytes);
        }
        if (g_bpw_hwnd) InvalidateRect(g_bpw_hwnd, NULL, FALSE);

        size_t fn = 0;
        uint8_t *fb = NULL;
        if (g_bpw.mode == 2) {
            /* Files mode needs the bytes (pack); read fully */
            fb = bpw_read_file(g_bpw.files[i], &fn);
            if (!fb) {
                snprintf(g_bpw.err_msg, sizeof g_bpw.err_msg,
                         "Could not read \"%s\". The file creation was "
                         "cancelled.", g_bpw.files[i]);
                failed = 1; goto out;
            }
        } else {
            /* Location mode needs only the SIZE
             * (already measured in pass 0) -- no read here at all;
             * the CRC streams below. */
            fn = (size_t)fsz[i];
        }
        size_t stored = 0;
        uint32_t fl = 0, crc = 0;
        if (g_bpw.mode == 2) {
            /* the honest >4 GiB single-file refusal (the format's
             * u32 size fields are the real ceiling) */
            if (fn > 0xFFFFFFFFull) {
                free(fb);
                snprintf(g_bpw.err_msg, sizeof g_bpw.err_msg,
                         "BranPlayer cannot embed \"%s\": a single "
                         "file over 4 GB exceeds the playlist "
                         "format's size fields.", g_bpw.files[i]);
                failed = 1; goto out;
            }
            uint8_t *pay = brpl_pack_one(fb, fn, &stored, &fl, &crc);
            free(fb); fb = NULL;
            if (!pay) {
                if (t->cancel || g_bpw.cancel_req) {
                    cancelled = 1; goto out;
                }
                snprintf(g_bpw.err_msg, sizeof g_bpw.err_msg,
                         "BranPlayer could not pack \"%s\" (out of "
                         "memory?).", g_bpw.files[i]);
                failed = 1; goto out;
            }
            /* stream the payload into the destination */
            size_t off = 0;
            while (off < stored) {
                if (t->cancel || g_bpw.cancel_req) {
                    free(pay); cancelled = 1; goto out;
                }
                DWORD chunk = 0;
                DWORD want = (DWORD)((stored - off > (1u << 30))
                                     ? (1u << 30) : (stored - off));
                /* seal THIS chunk in place, keyed to its
                 * absolute offset (every byte is sealed exactly
                 * once -- `off` only moves forward) */
                brpl_seal(pay + off, want, bb.seed, pay_abs + off);
                if (!WriteFile(ho, pay + off, want, &chunk, NULL)
                    || !chunk) {
                    free(pay);
                    snprintf(g_bpw.err_msg, sizeof g_bpw.err_msg,
                             "BranPlayer could not finish writing "
                             "\"%s\" (disk full?).", norm);
                    failed = 1; goto out;
                }
                off += chunk;
                /* the byte-weighted bar moves WITH the stream */
                uint64_t done = 0;
                for (int j = 0; j < i; j++) done += fsz[j];
                int np = (int)((done + (uint64_t)((double)off
                                 * fsz[i] / (double)(stored ? stored : 1)))
                               * 90 / total_bytes);
                g_bpw.overall_pct = np > 99 ? 99 : np;
                if (g_bpw_hwnd)
                    InvalidateRect(g_bpw_hwnd, NULL, FALSE);
            }
            free(pay);
            pay_abs += stored;      /* the next entry's base */
        } else {
            /* Location mode: the table carries the path; the CRC of
             * the bytes when readable (the writer's rule).
 * the CRC is now STREAMED through a
             * fixed 4 MiB window (brpl_crc32_begin/update/end) -- the
             * Location mode never needs the bytes for anything else,
             * so a 3 GB file costs 4 MiB of RAM instead of 3 GB, and
             * the read is one pass fewer (no whole-file read at all). */
            {
                wchar_t w[1024];
                u8_to_w16(g_bpw.files[i], w, 1024);
                HANDLE hc = CreateFileW(w, GENERIC_READ,
                                        FILE_SHARE_READ, NULL,
                                        OPEN_EXISTING,
                                        FILE_ATTRIBUTE_NORMAL, NULL);
                crc = 0;
                if (hc != INVALID_HANDLE_VALUE) {
                    static uint8_t crcbuf[4 * 1024 * 1024];
                    uint32_t state = brpl_crc32_begin();
                    uint64_t crcd = 0;
                    int ok = 1;
                    for (;;) {
                        if (t->cancel || g_bpw.cancel_req) {
                            CloseHandle(hc);
                            cancelled = 1; goto out;
                        }
                        DWORD got = 0;
                        if (!ReadFile(hc, crcbuf, sizeof crcbuf,
                                      &got, NULL)) { ok = 0; break; }
                        if (!got) break;
                        state = brpl_crc32_update(state, crcbuf, got);
                        crcd += got;
                        /* the byte-weighted bar moves with the CRC
                         * pass too (Location mode's real work) */
                        uint64_t done = 0;
                        for (int j = 0; j < i; j++) done += fsz[j];
                        int np = (int)((done + crcd) * 90 / total_bytes);
                        g_bpw.overall_pct = np > 99 ? 99 : np;
                        if (g_bpw_hwnd)
                            InvalidateRect(g_bpw_hwnd, NULL, FALSE);
                    }
                    CloseHandle(hc);
                    if (ok) crc = brpl_crc32_end(state);
                }
                if (fb) { free(fb); fb = NULL; }
                stored = 0;
            }
        }
        /* the table row */
        int rc = brpl_write3_entry(&bb, bp_name_of(g_bpw.files[i]),
                                   fn, stored, fl, crc);
        if (rc != 0) {
            if (t->cancel || g_bpw.cancel_req) {
                cancelled = 1; goto out;
            }
            snprintf(g_bpw.err_msg, sizeof g_bpw.err_msg,
                     "BranPlayer could not create the playlist file "
                     "(entry %d, error %d).", i + 1, rc);
            failed = 1; goto out;
        }
        {
            uint64_t done = 0;
            for (int j = 0; j <= i; j++) done += fsz[j];
            int np = (int)(done * 90 / total_bytes);
            g_bpw.cur_pct = 100;
            g_bpw.overall_pct = np > 99 && i + 1 < n ? 99 : np;
        }
        if (g_bpw_hwnd) InvalidateRect(g_bpw_hwnd, NULL, FALSE);
    }
    free(fsz); fsz = NULL;

    /* pass 2: the real header + table overwrite the placeholder */
    if (brpl_write3_end(&bb, &hdr, &hdr_n) != 0) {
        failed = 1;
        snprintf(g_bpw.err_msg, sizeof g_bpw.err_msg,
                 "BranPlayer could not create the playlist file.");
        goto out;
    }
    if (hdr_n != (size_t)BRPL2_PRELUDE + table_sz) {
        /* the placeholder and the real table disagree: refuse rather
 * than write a malformed file ( hdr = the 16-byte
         * prelude + the SEALED inner header/table image) */
        failed = 1;
        snprintf(g_bpw.err_msg, sizeof g_bpw.err_msg,
                 "BranPlayer could not create the playlist file "
                 "(internal size mismatch).");
        goto out;
    }
    {
        /* seek back to the START and overwrite the zeroed
         * placeholder with the real header + table */
        if (SetFilePointer(ho, 0, NULL, FILE_BEGIN)
            == INVALID_SET_FILE_POINTER) {
            failed = 1;
            snprintf(g_bpw.err_msg, sizeof g_bpw.err_msg,
                     "BranPlayer could not finish writing \"%s\".",
                     norm);
            goto out;
        }
        DWORD chunk = 0;
        if (!WriteFile(ho, hdr, (DWORD)hdr_n, &chunk, NULL)
            || chunk != hdr_n) {
            snprintf(g_bpw.err_msg, sizeof g_bpw.err_msg,
                     "BranPlayer could not finish writing \"%s\" "
                     "(disk full?).", norm);
            failed = 1; goto out;
        }
    }
    if (t->cancel || g_bpw.cancel_req) { cancelled = 1; goto out; }
    /* the final rewrite: 90..99 (100 only at phase 2) */
    g_bpw.overall_pct = 99;
    CloseHandle(ho); ho = INVALID_HANDLE_VALUE;
    snprintf(g_bpw.result_path, sizeof g_bpw.result_path, "%s", norm);
    g_bpw.overall_pct = 100;
    g_bpw.phase = 2;      /* done -- the ONLY 100 */
    goto out;
out:
    if (fsz) free(fsz);
    free(hdr);
    if (bb.p) { free(bb.p); bb.p = NULL; }
    if (ho != INVALID_HANDLE_VALUE) CloseHandle(ho);
    if (cancelled) g_bpw.phase = 0;
    else if (failed) {
        g_bpw.phase = 3;
        /* delete a partial destination */
        DeleteFileW(wnorm);
    }
    if (g_bpw_hwnd)
        PostMessageW(g_bpw_hwnd, g_bpw_wm_done, 0, 0);
    return 0;
}

/* ==========================================================================
 * THE WIZARD WINDOW
 * ==========================================================================
 * All custom-drawn (no child HWNDs): mouse + keyboard + the wheel on
 * the file box, a 15ms animation timer for the barber pole + caret,
 * WM_DROPFILES for the drag-and-drop, and the modal overlays.*/

static void bpw_next(void);
static void bpw_back(void);
static void bpw_cancel(void);
static void bpw_finish(void);
static void bpw_go_page(int p);

/* run the multi-select open dialog; returns added count. */
static int bpw_open_dlg(HWND owner) {
    wchar_t wbuf[8192];
    wbuf[0] = 0;
    OPENFILENAMEW ofn;
    memset(&ofn, 0, sizeof ofn);
    ofn.lStructSize = sizeof ofn;
    ofn.hwndOwner = owner;
    ofn.lpstrFilter = L"Media\0*.wav;*.mp3;*.mp4;*.m4v;*.mkv;*.webm;"
                      L"*.opus;*.ogg;*.m4a\0All\0*.*\0";
    ofn.lpstrFile = wbuf;
    ofn.nMaxFile = 8192;
    ofn.Flags = OFN_FILEMUSTEXIST | OFN_PATHMUSTEXIST | OFN_ALLOWMULTISELECT
                | OFN_EXPLORER;
    if (!GetOpenFileNameW(&ofn)) return 0;
    /* MULTISELECT: dir\0name1\0name2\0\0 (single = full path) */
    wchar_t *p = wbuf;
    size_t dl = wcslen(p);
    int added = 0, bad = 0;
    if (p[dl + 1] == 0) {
        /* single select */
        char u8[2048];
        w16_to_u8(p, u8, sizeof u8);
        if (bpw_add_file(u8)) added++;
        else bad++;
    } else {
        wchar_t dir[4096];
        _snwprintf(dir, 4096, L"%ls", p);
        p += dl + 1;
        while (*p) {
            wchar_t full[4096];
            _snwprintf(full, 4096, L"%ls\\%ls", dir, p);
            char u8[2048];
            w16_to_u8(full, u8, sizeof u8);
            if (bpw_add_file(u8)) added++;
            else bad++;
            p += wcslen(p) + 1;
        }
    }
    if (bad) g_bpw.notice_bad = 1;   /* the notice owns the next paint */
    return added;
}

/* the Browse dialog for the destination */
static void bpw_browse(HWND owner) {
    wchar_t wfn[1024] = {0};
    OPENFILENAMEW ofn;
    memset(&ofn, 0, sizeof ofn);
    ofn.lStructSize = sizeof ofn;
    ofn.hwndOwner = owner;
    ofn.lpstrFilter = L"BranPlayer Playlist\0*.branpl\0";
    ofn.lpstrFile = wfn;
    ofn.nMaxFile = 1024;
    ofn.lpstrDefExt = L"branpl";
    ofn.Flags = OFN_PATHMUSTEXIST | OFN_OVERWRITEPROMPT;
    if (!GetSaveFileNameW(&ofn)) return;
    {
        char u8[1024];
        w16_to_u8(wfn, u8, sizeof u8);
        /* show the NORMALIZED name in the box (hi.mp3 -> hi.mp3.branpl)*/
        char norm[1200];
        bpw_dest_normalize(u8, norm, sizeof norm);
        u8_to_w16(norm, g_bpw_dest_edit, 1024);
        g_bpw_caret = (int)wcslen(g_bpw_dest_edit);
        g_bpw_view_start = 0;      /* fresh text, head first */
    }
    g_bpw_edited = 1;
}

static int g_bpw_wheel_acc = 0;

/* the overlay cancel child is up (the old 'confirming' flag's job) */
static int bpw_confirm_up(void) {
    return g_bpw_confirm_hwnd && IsWindow(g_bpw_confirm_hwnd);
}

static LRESULT CALLBACK bpw_wndproc(HWND h, UINT m, WPARAM w, LPARAM l) {
    switch (m) {
    case WM_CREATE:
        DragAcceptFiles(h, TRUE);
        SetTimer(h, 2, 15, NULL);
        return 0;
    case WM_TIMER:
        if ((UINT_PTR)w == 2) {
            g_bpw_anim += 15;
            /* step the buttons' eased hover
             * ramps every tick; repaint while any is in flight (the
             * official Okay glow's discipline, on the wizard's own
             * surfaces) */
            bpw_btn_glow_step();
            /* repaint while: installing (the sweep), caret visible,
             * a chip drag is live (the lifted chip follows the
             * pointer), or a hover ramp is mid-flight.  The
             * notifications are separate windows with their own
             * timers now. */
            if (g_bpw_page == 3 || g_bpw_drag_chip >= 0
                || g_bpw_btn_glow_on)
                InvalidateRect(h, NULL, FALSE);
            else if (g_bpw_focus == 4 && g_bpw_page == 2)
                InvalidateRect(h, NULL, FALSE);
        }
        return 0;
    case WM_ERASEBKGND:
        return 1;
    case WM_PAINT: {
        PAINTSTRUCT ps;
        HDC dc = BeginPaint(h, &ps);
        RECT rc; GetClientRect(h, &rc);
        bpw_paint(dc, rc);
        EndPaint(h, &ps);
        return 0;
    }
    case WM_SETCURSOR: {
        /* hand over every interactive rect */
        POINT pt; GetCursorPos(&pt);
        RECT wr; GetWindowRect(h, &wr);
        int x = pt.x - wr.left, y = pt.y - wr.top;
        POINT q = { x, y };
        int hand = 0;
        RECT rc; GetClientRect(h, &rc);
        RECT rb, rn, rcn;
        bpw_btn_rects(rc, &rb, &rn, &rcn);
        if ((PtInRect(&rb, q) && bpw_btn_enabled(g_bpw_page, 0)) ||
            (PtInRect(&rn, q) && bpw_btn_enabled(g_bpw_page, 1)) ||
            (PtInRect(&rcn, q) && bpw_btn_enabled(g_bpw_page, 2)))
            hand = 1;
        if (g_bpw_page == 1 && PtInRect(&g_bpw_openbtn_r, q)) hand = 1;
        if (g_bpw_page == 2 && PtInRect(&g_bpw_browse_r, q)) hand = 1;
        if (g_bpw_page == 2 && PtInRect(&g_bpw_edit_r, q)) hand = 1;
        /* the chip BODY carries the MOVE cursor
         * "if you're hovering over the chip (not x button) mouse will
         * turn into the move icon"), the X button keeps the HAND.
         * The page-0 radio rows and the page-2 edit/browse keep the*/
        int move = 0;
        if (g_bpw_page == 0) {
            int ry = 108;
            for (int i = 0; i < 2; i++) {
                RECT row = { 24, ry, rc.right - 24, ry + 124 };
                if (PtInRect(&row, q)) hand = 1;
                ry += 124;
            }
        }
        if (g_bpw_page == 1 && PtInRect(&g_bpw_box_r, q)
            && g_bpw.nfiles > 0) {
            /* inside the box: over a CHIP row decide BODY vs X --
             * the body (anything left of the X zone) is the move
             * cursor, the X zone is the hand, the empty band between
             * chips stays an arrow */
            int chip_h = 34, pad = 10;
            int max_vis = (g_bpw_box_r.bottom - g_bpw_box_r.top
                           - pad * 2) / (chip_h + 6);
            if (max_vis < 1) max_vis = 1;
            for (int i = 0; i < g_bpw.nfiles; i++) {
                int vis = i - g_bpw_box_scroll;
                if (vis < 0) continue;
                if (vis >= max_vis) break;
                int cy = g_bpw_box_r.top + pad + vis * (chip_h + 6);
                RECT chip = { g_bpw_box_r.left + pad, cy,
                              g_bpw_box_r.right - pad, cy + chip_h };
                if (PtInRect(&chip, q)) {
                    RECT xr = { chip.right - 40, chip.top,
                                chip.right, chip.bottom };
                    if (PtInRect(&xr, q)) hand = 1;   /* the X button */
                    else move = 1;                     /* the body */
                    break;
                }
            }
        }
        /* a live chip drag: the move cursor everywhere over the box */
        if (g_bpw_drag_chip >= 0 && PtInRect(&g_bpw_box_r, q)) {
            SetCursor(LoadCursorW(NULL, (LPCWSTR)IDC_SIZEALL));
            return TRUE;
        }
        if (move) {
            SetCursor(LoadCursorW(NULL, (LPCWSTR)IDC_SIZEALL));
            return TRUE;
        }
        if (hand) {
            SetCursor(LoadCursorW(NULL, (LPCWSTR)IDC_HAND));
            return TRUE;
        }
        break;
    }
    case WM_MOUSEMOVE: {
        int x = GET_X_LPARAM(l), y = GET_Y_LPARAM(l);
        RECT rc; GetClientRect(h, &rc);
        POINT q = { x, y };
        /* the chip DRAG: the gap follows the pointer's row */
        if (g_bpw_drag_chip >= 0) {
            g_bpw_drag_y = y;
            int chip_h = 34, pad = 10;
            int row_h = chip_h + 6;
            int gy = (y - (g_bpw_box_r.top + pad) + row_h / 2) / row_h;
            int max_vis = (g_bpw_box_r.bottom - g_bpw_box_r.top - pad * 2)
                          / row_h;
            if (max_vis < 1) max_vis = 1;
            if (gy < 0) gy = 0;
            if (gy > max_vis) gy = max_vis;
            if (gy != g_bpw_drag_gap) {
                g_bpw_drag_gap = gy;
                InvalidateRect(h, NULL, FALSE);
            }
            break;
        }
        /* buttons */
        RECT rb, rn, rcn;
        bpw_btn_rects(rc, &rb, &rn, &rcn);
        RECT *btns[3] = { &rb, &rn, &rcn };
        int ch = 0;
        for (int i = 0; i < 3; i++) {
            int hov = PtInRect(btns[i], q)
                      && bpw_btn_enabled(g_bpw_page, i);
            if (hov != g_bpw_btn_hover[i]) {
                g_bpw_btn_hover[i] = hov; ch = 1;
            }
        }
        /* page surfaces */
        if (g_bpw_page == 1) {
            int bh = PtInRect(&g_bpw_box_r, q);
            if (bh != g_bpw_box_hover) { g_bpw_box_hover = bh; ch = 1; }
            int oh = PtInRect(&g_bpw_openbtn_r, q);
            if (oh != g_bpw_openbtn_hover) {
                g_bpw_openbtn_hover = oh; ch = 1;
            }
            /* chip X hover */
            int xh = -1;
            if (PtInRect(&g_bpw_box_r, q)) {
                for (int i = 0; i < g_bpw.nfiles; i++) {
                    int vis = i - g_bpw_box_scroll;
                    if (vis < 0) continue;
                    int chip_h = 34, pad = 10;
                    int max_vis = (g_bpw_box_r.bottom - g_bpw_box_r.top
                                   - pad * 2) / (chip_h + 6);
                    if (vis >= max_vis) break;
                    int cy = g_bpw_box_r.top + pad + vis * (chip_h + 6);
                    RECT chip = { g_bpw_box_r.left + pad, cy,
                                  g_bpw_box_r.right - pad, cy + chip_h };
                    if (PtInRect(&chip, q)) {
                        RECT xr = { chip.right - 40, chip.top,
                                    chip.right, chip.bottom };
                        if (PtInRect(&xr, q)) xh = i;
                        break;
                    }
                }
            }
            if (xh != g_bpw_x_hover) { g_bpw_x_hover = xh; ch = 1; }
        }
        if (g_bpw_page == 2) {
            int dh = PtInRect(&g_bpw_browse_r, q);
            if (dh != g_bpw_dest_hover) { g_bpw_dest_hover = dh; ch = 1; }
        }
        if (ch) InvalidateRect(h, NULL, FALSE);
        TrackMouseEvent(&(TRACKMOUSEEVENT){
            .cbSize = sizeof(TRACKMOUSEEVENT),
            .dwFlags = TME_LEAVE, .hwndTrack = h });
        break;
    }
    case WM_MOUSELEAVE:
        memset(g_bpw_btn_hover, 0, sizeof g_bpw_btn_hover);
        g_bpw_box_hover = g_bpw_openbtn_hover = 0;
        g_bpw_dest_hover = 0;
        g_bpw_x_hover = -1;
        /* a drag is NOT cancelled by leaving: the capture holds it */
        InvalidateRect(h, NULL, FALSE);
        break;
    case WM_LBUTTONDOWN: {
        int x = GET_X_LPARAM(l), y = GET_Y_LPARAM(l);
        RECT rc; GetClientRect(h, &rc);
        POINT q = { x, y };
        /* while an attached notification window is up the page under
         * it does not react (the child owns the input) */
        if (bpw_notice_up() || bpw_confirm_up()) return 0;
        /* ---- page 0: the radio rows ---- */
        if (g_bpw_page == 0) {
            int ry = 108;
            for (int i = 0; i < 2; i++) {
                RECT row = { 24, ry, rc.right - 24, ry + 124 };
                if (PtInRect(&row, q)) {
                    g_bpw.mode = 1 + i;
                    g_bpw_radio_focus = i;
                    InvalidateRect(h, NULL, FALSE);
                    return 0;
                }
                ry += 124;
            }
        }
        /* ---- page 1: the box / chips / open ---- */
        if (g_bpw_page == 1) {
            if (PtInRect(&g_bpw_openbtn_r, q)) {
                bpw_open_dlg(h);
                /* the notice may have armed */
                if (g_bpw.notice_bad) {
                    g_bpw.notice_bad = 0;
                    bpw_notice_create(g_bpw_notify_bad_count);
                }
                InvalidateRect(h, NULL, FALSE);
                return 0;
            }
            if (PtInRect(&g_bpw_box_r, q)) {
                int chip_h = 34, pad = 10;
                int max_vis = (g_bpw_box_r.bottom - g_bpw_box_r.top
                               - pad * 2) / (chip_h + 6);
                if (max_vis < 1) max_vis = 1;
                for (int i = 0; i < g_bpw.nfiles; i++) {
                    int vis = i - g_bpw_box_scroll;
                    if (vis < 0) continue;
                    if (vis >= max_vis) break;
                    int cy = g_bpw_box_r.top + pad + vis * (chip_h + 6);
                    RECT chip = { g_bpw_box_r.left + pad, cy,
                                  g_bpw_box_r.right - pad, cy + chip_h };
                    if (PtInRect(&chip, q)) {
                        RECT xr = { chip.right - 40, chip.top,
                                    chip.right, chip.bottom };
                        if (PtInRect(&xr, q)) {
                            /* remove */
                            memmove(g_bpw.files[i], g_bpw.files[i + 1],
                                    (size_t)(g_bpw.nfiles - i - 1)
                                    * sizeof(g_bpw.files[0]));
                            g_bpw.nfiles--;
                            if (g_bpw_chip_sel >= g_bpw.nfiles)
                                g_bpw_chip_sel = g_bpw.nfiles - 1;
                            InvalidateRect(h, NULL, FALSE);
                            return 0;
                        }
                        /* a chip press STARTS
                         * THE DRAG (the reorder) -- the chip lifts and
                         * follows the pointer; the drop reorders. */
                        g_bpw_drag_chip = i;
                        g_bpw_drag_y = y;
                        g_bpw_drag_gap = vis;
                        g_bpw_chip_sel = i;
                        SetCapture(h);
                        InvalidateRect(h, NULL, FALSE);
                        return 0;
                    }
                }
                return 0;              /* a plain box click: nothing */
            }
        }
        /* ---- page 2: edit / browse ---- */
        if (g_bpw_page == 2) {
            if (PtInRect(&g_bpw_browse_r, q)) {
                bpw_browse(h);
                InvalidateRect(h, NULL, FALSE);
                return 0;
            }
            if (PtInRect(&g_bpw_edit_r, q)) {
                g_bpw_focus = 4;
                /* the click PLACES the caret*/
                bpw_caret_from_click(x, g_bpw_edit_r);
                InvalidateRect(h, NULL, FALSE);
                return 0;
            }
        }
        /* ---- the bottom buttons (every page) ---- */
        {
            RECT rb, rn, rcn;
            bpw_btn_rects(rc, &rb, &rn, &rcn);
            if (PtInRect(&rb, q)) {
                g_bpw_focus = 0;
                if (bpw_btn_enabled(g_bpw_page, 0)) bpw_back();
                else MessageBeep(0);
                return 0;
            }
            if (PtInRect(&rn, q)) {
                g_bpw_focus = 1;
                if (bpw_btn_enabled(g_bpw_page, 1)) {
                    if (g_bpw_page == 4) bpw_finish();
                    else bpw_next();
                } else MessageBeep(0);
                return 0;
            }
            if (PtInRect(&rcn, q)) {
                g_bpw_focus = 2;
                if (bpw_btn_enabled(g_bpw_page, 2)) {
                    /* the attached child */
                    bpw_confirm_create();
                }
                return 0;
            }
        }
        /* ---- CLICK OUT OF TYPING FOCUS -- a
         * click that landed on NO interactive surface (empty page
         * body, margins, the title band) while the destination edit
         * holds focus (page 2, focus 4) DROPS the edit focus back to
         * out of typing focus".  Clicking the edit itself returns
         * above, so this only fires on a genuine click OUTSIDE it.
         * The wizard window is frameless; there is no OS edit child
 * to steal the caret, so the mnemonic guard is tied to
         * focus 4 -- restoring the default focus re-arms B/N/C/O,
         * exactly like clicking off an edit in a native dialog. ---- */
        if (g_bpw_page == 2 && g_bpw_focus == 4) {
            g_bpw_focus = 1;      /* back to the default (Create) */
            InvalidateRect(h, NULL, FALSE);
        }
        return 0;
    }
    case WM_LBUTTONUP: {
        /* THE DROP -- the dragged chip lands at
         * the live gap; the playlist order follows the chip order
         * THE CRASH FIX: the old arithmetic computed the two memmove
         * sizes from a dst that had been shifted BEFORE the sizes
         * were taken, and an upward drag (dst < src) produced a
         * NEGATIVE byte count handed to memmove -- glibc/UCRT treat
         * (size_t)-N as a huge unsigned count and the copy ran off
         * the end of g_bpw.files: the field's ACCESS_VIOLATION
         * (0xC0000005 WRITE) while dragging chips.  The reorder is
         * rewritten as the textbook remove-then-insert with ONE
         * scratch row and two provably-nonnegative sizes. */
        if (g_bpw_drag_chip >= 0) {
            ReleaseCapture();
            int src = g_bpw_drag_chip;
            int gap = g_bpw_drag_gap;
            /* the gap is a VISIBLE row; map it to a file index */
            int dst = g_bpw_box_scroll + gap;
            if (dst < 0) dst = 0;
            if (dst > g_bpw.nfiles) dst = g_bpw.nfiles;
            if (src >= 0 && src < g_bpw.nfiles
                && dst >= 0 && dst <= g_bpw.nfiles) {
                if (dst != src) {
                    if (dst > src) dst--;   /* the removal shifts the
                                             * target down; re-express
                                             * dst as the INSERT index
                                             * BEFORE the removal */
                    /* remove src (ONE provably >= 0 count) */
                    char tmp[1024];
                    memcpy(tmp, g_bpw.files[src], sizeof tmp);
                    size_t tail = (size_t)(g_bpw.nfiles - 1 - src)
                                  * sizeof(g_bpw.files[0]);
                    if (tail) memmove(g_bpw.files[src],
                                      g_bpw.files[src + 1], tail);
                    /* insert at dst (ONE provably >= 0 count) */
                    size_t ins = (size_t)(g_bpw.nfiles - 1 - dst)
                                 * sizeof(g_bpw.files[0]);
                    if (ins) memmove(g_bpw.files[dst + 1],
                                     g_bpw.files[dst], ins);
                    memcpy(g_bpw.files[dst], tmp, sizeof tmp);
                    g_bpw_chip_sel = dst;
                    stat_emit("bpw: reorder %d -> %d", src, dst);
                }
            } else {
                stat_emit("bpw: drop ignored src=%d dst=%d (out of "
                          "range)", src, dst);
            }
            g_bpw_drag_chip = -1;
            g_bpw_drag_gap = -1;
            InvalidateRect(h, NULL, FALSE);
        }
        return 0;
    }
    case WM_LBUTTONDBLCLK:
        return 0;
    case WM_MOUSEWHEEL:
        if (g_bpw_page == 1 && !bpw_notice_up() && !bpw_confirm_up()) {
            int z = GET_WHEEL_DELTA_WPARAM(w);
            g_bpw_wheel_acc += z;
            int step = g_bpw_wheel_acc / WHEEL_DELTA;
            if (step) {
                g_bpw_box_scroll -= step;
                if (g_bpw_box_scroll < 0) g_bpw_box_scroll = 0;
                if (g_bpw_box_scroll > g_bpw.nfiles - 1)
                    g_bpw_box_scroll = g_bpw.nfiles - 1;
                if (g_bpw_box_scroll < 0) g_bpw_box_scroll = 0;
                g_bpw_wheel_acc -= step * WHEEL_DELTA;
                InvalidateRect(h, NULL, FALSE);
            }
        }
        return 0;
    case WM_DROPFILES: {
        if (g_bpw_page != 1 || bpw_notice_up() || bpw_confirm_up()) {
            DragFinish((HDROP)w);
            return 0;
        }
        HDROP hd = (HDROP)w;
        UINT n = DragQueryFileW(hd, 0xFFFFFFFF, NULL, 0);
        int added = 0, bad = 0;
        for (UINT i = 0; i < n; i++) {
            wchar_t wfn[1024];
            if (DragQueryFileW(hd, i, wfn, 1024) <= 0) continue;
            char fn[1024];
            w16_to_u8(wfn, fn, sizeof fn);
            if (bpw_add_file(fn)) added++;
            else bad++;
        }
        DragFinish(hd);
        if (bad) {
            /* the invalid-files notification -- a REAL overlay
             * window floating top-center over the wizard */
            bpw_notice_create(bad);
        }
        InvalidateRect(h, NULL, FALSE);
        return 0;
    }
    case WM_CHAR:
        /* typing into the destination edit (page 2, focus 4).
 * the edit is a REAL caret edit --
         * characters insert AT THE CARET (mid-string), Backspace
         * deletes before it, and the caret advances by the character
         * width (a surrogate pair inserts as a pair). */
        if (g_bpw_page == 2 && g_bpw_focus == 4
            && !bpw_notice_up() && !bpw_confirm_up()) {
            size_t len = wcslen(g_bpw_dest_edit);
            bpw_caret_clamp();
            if (w == 8) {                    /* backspace at the caret */
                if (g_bpw_caret > 0) {
                    int cl = bpw_char_len(g_bpw_dest_edit,
                                          g_bpw_caret - 1);
                    if (g_bpw_caret - cl < 0) cl = 1;
                    memmove(g_bpw_dest_edit + g_bpw_caret - cl,
                            g_bpw_dest_edit + g_bpw_caret,
                            (len - g_bpw_caret + 1) * sizeof(wchar_t));
                    g_bpw_caret -= cl;
                    g_bpw_edited = 1;
                }
                InvalidateRect(h, NULL, FALSE);
                return 0;
            }
            if (w == 27) return 0;           /* esc handled at KEYDOWN */
            if (w == 13) {
                if (bpw_btn_enabled(2, 1)) bpw_next();
                return 0;
            }
            if (w >= 32 && len < 1022 && w != L'\t'
                && w != L'\r' && w != L'\n') {
                /* insert one scalar (a high surrogate waits for its
                 * low half -- the pair lands together) */
                static int pending_high = 0;
                if (pending_high) {
                    if (bpw_is_low_sur((wchar_t)w) && len < 1022) {
                        g_bpw_dest_edit[g_bpw_caret] =
                            (wchar_t)w;
                        memmove(g_bpw_dest_edit + g_bpw_caret + 2,
                                g_bpw_dest_edit + g_bpw_caret + 1,
                                (len - g_bpw_caret + 1)
                                * sizeof(wchar_t));
                        g_bpw_dest_edit[g_bpw_caret + 1] = 0;
                        g_bpw_caret += 2;
                        g_bpw_edited = 1;
                    }
                    pending_high = 0;
                } else if (bpw_is_high_sur((wchar_t)w)) {
                    pending_high = 1;
                } else {
                    memmove(g_bpw_dest_edit + g_bpw_caret + 1,
                            g_bpw_dest_edit + g_bpw_caret,
                            (len - g_bpw_caret + 1) * sizeof(wchar_t));
                    g_bpw_dest_edit[g_bpw_caret] = (wchar_t)w;
                    g_bpw_caret++;
                    g_bpw_edited = 1;
                }
                InvalidateRect(h, NULL, FALSE);
                return 0;
            }
            return 0;
        }
        return 0;
    case WM_KEYDOWN:
        /* ---- while an attached notification window is up it owns
         * the keyboard (its own wndproc); nothing here reacts ---- */
        if (bpw_notice_up() || bpw_confirm_up()) return 0;

        /* ---- Alt+Left = Back, Alt+Right = Next
         * (the standard wizard accelerators, checked BEFORE the page
         * keys so they work with the edit focused too) ---- */
        if (l & (1 << 29)) {                  /* Alt held */
            if (w == VK_LEFT) {
                if (bpw_btn_enabled(g_bpw_page, 0)) bpw_back();
                return 0;
            }
            if (w == VK_RIGHT) {
                if (g_bpw_page == 4) bpw_finish();
                else if (bpw_btn_enabled(g_bpw_page, 1)) bpw_next();
                return 0;
            }
        }
        /* ---- the edit's caret keys (page 2, focus 4): consumed by
         * the edit BEFORE any navigation reads them ---- */
        if (g_bpw_page == 2 && g_bpw_focus == 4) {
            int len = (int)wcslen(g_bpw_dest_edit);
            bpw_caret_clamp();
            switch (w) {
            case VK_LEFT:
                if (g_bpw_caret > 0)
                    g_bpw_caret -= bpw_char_len(g_bpw_dest_edit,
                                                g_bpw_caret - 1);
                bpw_caret_trace("left");
                InvalidateRect(h, NULL, FALSE);
                return 0;
            case VK_RIGHT:
                if (g_bpw_caret < len)
                    g_bpw_caret += bpw_char_len(g_bpw_dest_edit,
                                                g_bpw_caret);
                bpw_caret_trace("right");
                InvalidateRect(h, NULL, FALSE);
                return 0;
            case VK_HOME:
                g_bpw_caret = 0;
                bpw_caret_trace("home");
                InvalidateRect(h, NULL, FALSE);
                return 0;
            case VK_END:
                g_bpw_caret = len;
                bpw_caret_trace("end");
                InvalidateRect(h, NULL, FALSE);
                return 0;
            case VK_DELETE:
                if (g_bpw_caret < len) {
                    int cl = bpw_char_len(g_bpw_dest_edit, g_bpw_caret);
                    memmove(g_bpw_dest_edit + g_bpw_caret,
                            g_bpw_dest_edit + g_bpw_caret + cl,
                            (size_t)(len - g_bpw_caret - cl + 1)
                            * sizeof(wchar_t));
                    g_bpw_edited = 1;
                    InvalidateRect(h, NULL, FALSE);
                }
                return 0;
            }
            /* Ctrl+Left / Ctrl+Right: word jumps (a separator run) */
            if (GetKeyState(VK_CONTROL) & 0x8000) {
                if (w == VK_LEFT || w == VK_RIGHT) { /* handled above
                                                       * when plain; the
                                                       * ctrl forms land
                                                       * here */ }
            }
        }
        /* Ctrl+Left/Right (word jump) works even though the plain
         * forms returned above: re-check with the ctrl bit */
        if (g_bpw_page == 2 && g_bpw_focus == 4
            && (GetKeyState(VK_CONTROL) & 0x8000)
            && (w == VK_LEFT || w == VK_RIGHT)) {
            int len = (int)wcslen(g_bpw_dest_edit);
            bpw_caret_clamp();
            if (w == VK_LEFT) {
                while (g_bpw_caret > 0
                       && g_bpw_dest_edit[g_bpw_caret - 1] == L'\\')
                    g_bpw_caret--;
                while (g_bpw_caret > 0
                       && g_bpw_dest_edit[g_bpw_caret - 1] != L'\\')
                    g_bpw_caret--;
            } else {
                while (g_bpw_caret < len
                       && g_bpw_dest_edit[g_bpw_caret] != L'\\')
                    g_bpw_caret++;
                while (g_bpw_caret < len
                       && g_bpw_dest_edit[g_bpw_caret] == L'\\')
                    g_bpw_caret++;
            }
            InvalidateRect(h, NULL, FALSE);
            return 0;
        }
        /* ---- THE TYPING GUARD -- while the
         * destination edit has focus, EVERYTHING below (Esc, Enter,
         * Tab, the B/N/C/O mnemonics, the page keys) is silent:
         * typing "C:\new\bass.mp3" fired Create/Cancel/Back/Next and
         * caret keys above and the WM_CHAR path below act. ---- */
        if (g_bpw_page == 2 && g_bpw_focus == 4) return 0;
        /* ---- Esc: the overlay cancel window ---- */
        if (w == VK_ESCAPE) {
            if (g_bpw_page == 4) { bpw_finish(); return 0; }
            bpw_confirm_create();
            return 0;
        }
        /* ---- Enter: the page's default ---- */
        if (w == VK_RETURN) {
            if (g_bpw_page == 4) bpw_finish();
            else if (bpw_btn_enabled(g_bpw_page, 1)) bpw_next();
            return 0;
        }
        /* ---- Tab / Shift+Tab: the full cycle, both directions ---- */
        if (w == VK_TAB) {
            int maxf = 3;
            if (g_bpw_page == 1) maxf = 4;       /* + open btn */
            if (g_bpw_page == 2) maxf = 6;       /* + edit(4) + browse(5) */
            /* focus 3 is a dead stop on page 2 (page
             * 1's open button) -- Tab skips over it, both directions */
            int adv = (GetKeyState(VK_SHIFT) & 0x8000) ? -1 : 1;
            do {
                g_bpw_focus += adv;
                if (g_bpw_focus >= maxf) g_bpw_focus = 0;
                if (g_bpw_focus < 0) g_bpw_focus = maxf - 1;
            } while (g_bpw_page == 2 && g_bpw_focus == 3
                     && maxf > 4);
            InvalidateRect(h, NULL, FALSE);
            return 0;
        }
        /* ---- the LETTER MNEMONICS (B/N/C/O) ---- */
        if (w == 'B' || w == 'b') {
            if (bpw_btn_enabled(g_bpw_page, 0)) bpw_back();
            return 0;
        }
        if (w == 'N' || w == 'n') {
            if (g_bpw_page == 0) {              /* the radio mnemonic */
                g_bpw.mode = 2; g_bpw_radio_focus = 1;
                InvalidateRect(h, NULL, FALSE);
                return 0;
            }
            if (bpw_btn_enabled(g_bpw_page, 1)
                && g_bpw_page != 4) { bpw_next(); return 0; }
        }
        if (w == 'C' || w == 'c') {
            if (g_bpw_page == 2) {              /* Create */
                if (bpw_btn_enabled(g_bpw_page, 1)) bpw_next();
                return 0;
            }
            if (g_bpw_page == 0) {
                g_bpw.mode = 1; g_bpw_radio_focus = 0;
                InvalidateRect(h, NULL, FALSE);
                return 0;
            }
            if (bpw_btn_enabled(g_bpw_page, 2)) {
                bpw_confirm_create();
            }
            return 0;
        }
        if (w == 'O' || w == 'o') {
            if (g_bpw_page == 1 && g_bpw_focus != 4) {
                bpw_open_dlg(h);
                if (g_bpw.notice_bad) {
                    g_bpw.notice_bad = 0;
                    bpw_notice_create(g_bpw_notify_bad_count);
                }
                InvalidateRect(h, NULL, FALSE);
                return 0;
            }
        }
        /* ---- page 0: Up/Down AND Left/Right walk the radios; Space
         * picks the focused row (the row is picked on walk -- the*/
        if (g_bpw_page == 0) {
            if (w == VK_UP || w == VK_LEFT) {
                g_bpw_radio_focus = 0;
                g_bpw.mode = 1;
                InvalidateRect(h, NULL, FALSE);
                return 0;
            }
            if (w == VK_DOWN || w == VK_RIGHT) {
                g_bpw_radio_focus = 1;
                g_bpw.mode = 2;
                InvalidateRect(h, NULL, FALSE);
                return 0;
            }
            if (w == VK_SPACE) {
                g_bpw.mode = 1 + g_bpw_radio_focus;
                InvalidateRect(h, NULL, FALSE);
                return 0;
            }
        }
        /* ---- page 1: the CHIP LIST navigation ---- */
        if (g_bpw_page == 1) {
            if (w == VK_UP || w == VK_DOWN) {
                int ctrl = (GetKeyState(VK_CONTROL) & 0x8000)
                           || (GetKeyState(VK_SHIFT) & 0x8000);
                if (g_bpw_chip_sel < 0 && g_bpw.nfiles)
                    g_bpw_chip_sel = 0;   /* the first press highlights */
                else if (w == VK_UP && g_bpw_chip_sel > 0) {
                    if (ctrl) {
                        /* MOVE the chip up (the keyboard reorder) */
                        char tmp[1024];
                        memcpy(tmp, g_bpw.files[g_bpw_chip_sel - 1],
                               sizeof tmp);
                        memcpy(g_bpw.files[g_bpw_chip_sel - 1],
                               g_bpw.files[g_bpw_chip_sel], sizeof tmp);
                        memcpy(g_bpw.files[g_bpw_chip_sel], tmp,
                               sizeof tmp);
                        stat_emit("bpw: reorder %d -> %d",
                                  g_bpw_chip_sel, g_bpw_chip_sel - 1);
                        g_bpw_chip_sel--;
                    } else {
                        g_bpw_chip_sel--;
                    }
                } else if (w == VK_DOWN
                           && g_bpw_chip_sel < g_bpw.nfiles - 1) {
                    if (ctrl) {
                        char tmp[1024];
                        memcpy(tmp, g_bpw.files[g_bpw_chip_sel + 1],
                               sizeof tmp);
                        memcpy(g_bpw.files[g_bpw_chip_sel + 1],
                               g_bpw.files[g_bpw_chip_sel], sizeof tmp);
                        memcpy(g_bpw.files[g_bpw_chip_sel], tmp,
                               sizeof tmp);
                        stat_emit("bpw: reorder %d -> %d",
                                  g_bpw_chip_sel, g_bpw_chip_sel + 1);
                        g_bpw_chip_sel++;
                    } else {
                        g_bpw_chip_sel++;
                    }
                }
                /* keep the highlighted chip visible */
                if (g_bpw_chip_sel >= 0) {
                    if (g_bpw_chip_sel < g_bpw_box_scroll)
                        g_bpw_box_scroll = g_bpw_chip_sel;
                    int chip_h = 34, pad = 10;
                    int max_vis = (g_bpw_box_r.bottom
                                   - g_bpw_box_r.top - pad * 2)
                                  / (chip_h + 6);
                    if (max_vis < 1) max_vis = 1;
                    if (g_bpw_chip_sel >= g_bpw_box_scroll + max_vis)
                        g_bpw_box_scroll = g_bpw_chip_sel - max_vis + 1;
                }
                InvalidateRect(h, NULL, FALSE);
                return 0;
            }
            if (w == VK_DELETE && g_bpw.nfiles) {
                /* Delete removes the
                 * HIGHLIGHTED chip (was: the LAST -- keyboard users
                 * could never choose) */
                int i = g_bpw_chip_sel >= 0 ? g_bpw_chip_sel
                                            : g_bpw.nfiles - 1;
                memmove(g_bpw.files[i], g_bpw.files[i + 1],
                        (size_t)(g_bpw.nfiles - i - 1)
                        * sizeof(g_bpw.files[0]));
                g_bpw.nfiles--;
                if (g_bpw_chip_sel >= g_bpw.nfiles)
                    g_bpw_chip_sel = g_bpw.nfiles - 1;
                if (g_bpw_box_scroll > g_bpw.nfiles - 1)
                    g_bpw_box_scroll = g_bpw.nfiles - 1;
                if (g_bpw_box_scroll < 0) g_bpw_box_scroll = 0;
                InvalidateRect(h, NULL, FALSE);
                return 0;
            }
        }
        return 0;
    case WM_CLOSE:
        /* the X glyph: same as Cancel (the overlay confirm window) */
        if (g_bpw_page == 4) { bpw_finish(); return 0; }
        bpw_confirm_create();
        return 0;
    case WM_DESTROY:
        if (g_bpw_confirm_hwnd && IsWindow(g_bpw_confirm_hwnd))
            DestroyWindow(g_bpw_confirm_hwnd);
        g_bpw_confirm_hwnd = NULL;
        if (g_bpw_notice_hwnd && IsWindow(g_bpw_notice_hwnd))
            DestroyWindow(g_bpw_notice_hwnd);
        g_bpw_notice_hwnd = NULL;
        return 0;
    default:
        if (m == g_bpw_wm_done) {
            /* the install thread finished */
            if (g_bpw.phase == 2) {
                bpw_go_page(4);
            } else if (g_bpw.phase == 3) {
                /* failed: stay on 3 with the error line + working
                 * buttons (Back retries) */
                g_bpw_btn_ok_after_err = 1;
                InvalidateRect(h, NULL, FALSE);
            } else {
                /* cancelled: close */
                DestroyWindow(h);
            }
            return 0;
        }
        break;
    }
    return DefWindowProcW(h, m, w, l);
}

/* ---- the RIG HOOKS ----------------------------------------------------
 * BRAN_AT_BPWFILES="p1;p2;..."  pre-load the box (validated adds, the
 *                               same bpw_add_file the drop path runs)
 * BRAN_AT_BPWDEST="path"        pre-set the destination + mark edited
 * BRAN_AT_BPWKEYS="t:vk,t:vk"   post real WM_KEYDOWN/WM_KEYUP pairs to
 *                               the wizard after t ms (drives every
 *                               page + the confirm + the notice with
 *                               the REAL keyboard path)
 * BRAN_AT_BPWMOUSE="t:op x,y;..." post real mouse messages to
 *                               the wizard after t ms: op = dn (press)
 *                               / mm (move) / up (release); drives the
 *                               chip DRAG REORDER with the real
 *                               capture path (lParam coords, client)
 * BRAN_AT_BPWKEYS entry "t:s" captures the WHOLE SCREEN at t
 *                               ms (the wizard + any attached child
 *                               window) as <prefix>_NNN.bmp -- the
 *                               modal pump blocks the outer script's
 *                               shots, so the wizard needs its own.
 * every hook logs, the rig greps branplayer_debug.log.  Rig build only
 * by usage (the env vars are never set in the field). */
#if defined(Z_DEBUG) || defined(BRAN_RIG)
/* the wizard's OWN shot hook -- the modal pump blocks the outer
 * autotest timer, so BRAN_AT_BPWKEYS' "t:s" op captures the whole
 * screen (the wizard + every attached child window) as
 * <autotest prefix>_NNN.bmp.  Same top-down 24bpp BMP the outer
 * at_capture writes, screen-sized (BRAN_AT_SCREENSHOT semantics). */
static void bpw_rig_shot(void) {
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
    snprintf(path, sizeof path, "%s_wiz_%03d.bmp", prefix, ++s_n);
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
         * vertically mirrored (a pre-existing bug the settings round's
         * pixel verification caught).  Rows now emit bottom-up. */
        for (int y = h - 1; y >= 0; y--) {
            for (int x = 0; x < w; x++) {
                const uint8_t *p = px + (size_t)y * w * 4
                                 + (size_t)x * 4;
                fputc(p[0], f);
                fputc(p[1], f);
                fputc(p[2], f);
            }
            for (int x = w * 3; x < rs; x++) fputc(0, f);
        }
        fclose(f);
    }
    SelectObject(mem, obm);
    DeleteObject(bm);
    DeleteDC(mem);
    ReleaseDC(NULL, wnd);
}

static DWORD WINAPI bpw_rig_keys_thread(void *p) {
    (void)p;
    /* parse + fire the list, one key per delay */
    static const char *ks;
    ks = getenv("BRAN_AT_BPWKEYS");
    if (!ks || !*ks || !g_bpw_hwnd) {
        /* a mouse-only script still needs this thread */
        ks = "";
    }
    /* the mouse script (dn/mm/up at client coords) -- merged
     * into the same timeline so keys and mouse interleave in order */
    static const char *ms;
    ms = getenv("BRAN_AT_BPWMOUSE");
    if (!ms) ms = "";
    if (!*ks && !*ms) return 0;
    if (!g_bpw_hwnd) return 0;
    const char *q = ks;
    const char *mq = ms;
    DWORD start = GetTickCount();
    for (;;) {
        /* (v1.0.6) tolerate spaces between entries -- the old parser
         * broke out of the WHOLE timeline at the first space-after-
         * comma and silently dropped every later event */
        while (*q == ' ') q++;
        while (*mq == ' ') mq++;
        /* the next key entry (or none) */
        DWORD kt = 0xFFFFFFFF; DWORD vk = 0;
        if (*q) {
            const char *scan = q;
            DWORD t1 = 0;
            while (*scan >= '0' && *scan <= '9')
                t1 = t1 * 10 + (DWORD)(*scan++ - '0');
            if (*scan == ':') kt = t1;
            else { q = scan; }
        }
        /* the next mouse entry (or none) */
        DWORD mt = 0xFFFFFFFF; char mop = 0; int mx = 0, my = 0;
        if (*mq) {
            const char *scan = mq;
            DWORD t2 = 0;
            while (*scan >= '0' && *scan <= '9')
                t2 = t2 * 10 + (DWORD)(*scan++ - '0');
            if (*scan == ':') {
                scan++;
                if ((scan[0] == 'd' && scan[1] == 'n')
                    || (scan[0] == 'm' && scan[1] == 'm')
                    || (scan[0] == 'u' && scan[1] == 'p')) {
                    mop = scan[0] == 'd' ? 'd' : scan[0] == 'u' ? 'u' : 'M';
                    if (scan[0] == 'm' && scan[1] == 'm') mop = 'm';
                    scan += 2;
                    while (*scan == ' ') scan++;
                    int v1 = 0, v2 = 0, got1 = 0;
                    while (*scan >= '0' && *scan <= '9')
                        v1 = v1 * 10 + (*scan++ - '0'), got1 = 1;
                    if (*scan == ',') scan++;
                    while (*scan == ' ') scan++;
                    while (*scan >= '0' && *scan <= '9')
                        v2 = v2 * 10 + (*scan++ - '0');
                    if (got1) { mt = t2; mx = v1; my = v2; }
                    else mop = 0;
                } else { mop = 0; }
            }
            if (!mop) mq = "";
        }
        if (kt == 0xFFFFFFFF && mt == 0xFFFFFFFF) break;
        DWORD use_t = kt < mt ? kt : mt;
        DWORD now = GetTickCount() - start;
        if (use_t > now) Sleep(use_t - now);
        if (!g_bpw_hwnd || !IsWindow(g_bpw_hwnd)) break;
        if (mt <= kt && mop) {
            /* fire the mouse entry, advance mq past the ';' */
            UINT msg = mop == 'd' ? WM_LBUTTONDOWN
                     : mop == 'u' ? WM_LBUTTONUP : WM_MOUSEMOVE;
            stat_emit("S334rig: wizard mouse %c %d,%d", mop, mx, my);
            PostMessageW(g_bpw_hwnd, msg, 0, MAKELPARAM(mx, my));
            while (*mq && *mq != ';') mq++;
            if (*mq == ';') mq++;
        } else {
            /* fire the key entry (the original parser); "t:s" is the
 * SHOT op -- capture the whole screen (the wizard +
             * any attached child) instead of posting a key */
            DWORD t = 0;
            while (*q >= '0' && *q <= '9')
                t = t * 10 + (DWORD)(*q++ - '0');
            if (*q != ':') break;
            q++;
            if (*q == 's' && (q[1] == ',' || !q[1])) {
                q++;
                if (*q == ',') q++;
                stat_emit("S336rig: wizard shot");
                bpw_rig_shot();
                continue;
            }
            vk = 0;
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
            stat_emit("S332rig: wizard key vk=%lu", (unsigned long)vk);
            HWND dst = g_bpw_hwnd;
            if (g_bpw_confirm_hwnd && IsWindow(g_bpw_confirm_hwnd))
                dst = g_bpw_confirm_hwnd;
            else if (g_bpw_notice_hwnd && IsWindow(g_bpw_notice_hwnd))
                dst = g_bpw_notice_hwnd;   /* the notice window
                                            * takes the keys too */
            PostMessageW(dst, WM_KEYDOWN, (WPARAM)vk, 0);
            PostMessageW(dst, WM_KEYUP, (WPARAM)vk, 0);
        }
    }
    return 0;
}
static void bpw_rig_inject(HWND dlg) {
    const char *fs = getenv("BRAN_AT_BPWFILES");
    if (fs && *fs) {
        char buf[8192];
        snprintf(buf, sizeof buf, "%s", fs);
        char *q = buf;
        int added = 0, bad = 0;
        while (*q) {
            char *semi = strchr(q, ';');
            if (semi) *semi = 0;
            bp_unquote(q);
            if (q[0]) {
                if (bpw_add_file(q)) added++;
                else bad++;
            }
            if (!semi) break;
            q = semi + 1;
        }
        stat_emit("S332rig: injected %d file(s), %d rejected", added, bad);
    }
    const char *ds = getenv("BRAN_AT_BPWDEST");
    if (ds && *ds) {
        char norm[1400];
        bpw_dest_normalize(ds, norm, sizeof norm);
        u8_to_w16(norm, g_bpw_dest_edit, 1024);
        g_bpw_view_start = 0;      /* head first */
        g_bpw_edited = 1;
        stat_emit("S332rig: dest set '%s'", norm);
    }
    const char *ks = getenv("BRAN_AT_BPWKEYS");
    const char *ms2 = getenv("BRAN_AT_BPWMOUSE");
    if ((ks && *ks) || (ms2 && *ms2)) {
        HANDLE t = CreateThread(NULL, 0, bpw_rig_keys_thread, NULL, 0,
                                NULL);
        if (t) CloseHandle(t);
        stat_emit("S332rig: key pump armed (keys=%d mouse=%d)",
                  ks && *ks ? 1 : 0, ms2 && *ms2 ? 1 : 0);
    }
}
#endif /* Z_DEBUG || BRAN_RIG */

/* ---- the page transitions + the entry point ------------------------------ */

static void bpw_go_page(int p) {
    g_bpw_page = p;
    g_bpw_focus = p == 4 ? 1 : (p == 3 ? 2 : 1);   /* sensible focus */
    g_bpw_x_hover = -1;
    g_bpw_drag_chip = -1;         /* a page change drops any drag */
    g_bpw_drag_gap = -1;
    if (p == 1 && g_bpw_chip_sel < 0 && g_bpw.nfiles)
        g_bpw_chip_sel = 0;       /* seed the chip highlight */
    if (p == 2) {
        /* the caret lands at the END of the (possibly prefilled)
 * destination -- typing continues naturally. entering
         * the page RESETS the view to the HEAD first (the full path
         * shows from its start; the reveal happens only when the
         * caret later walks right). */
        g_bpw_view_start = 0;
        g_bpw_caret = (int)wcslen(g_bpw_dest_edit);
    }
    InvalidateRect(g_bpw_hwnd, NULL, FALSE);
}

static void bpw_next(void) {
    /* validations per page */
    if (g_bpw_page == 0) {
        /* a mode is always selected (Location preselected) */
        bpw_go_page(1);
        return;
    }
    if (g_bpw_page == 1) {
        if (g_bpw.nfiles == 0) { MessageBeep(0); return; }
        /* prefill the destination on first entry: the first file's
         * directory + base name + ".branpl" */
        if (!g_bpw_edited && !g_bpw_dest_edit[0] && g_bpw.nfiles) {
            char first[1024], base[900];
            snprintf(first, sizeof first, "%s", g_bpw.files[0]);
            /* keep dir + name, drop the media extension */
            char *dot = strrchr(first, '.');
            char *sl = strrchr(first, '\\');
            if (dot && (!sl || dot > sl)) *dot = 0;
            snprintf(base, sizeof base, "%s.branpl", first);
            u8_to_w16(base, g_bpw_dest_edit, 1024);
        }
        bpw_go_page(2);
        return;
    }
    if (g_bpw_page == 2) {
        /* same validity gate as the Create button's enable --
        * a valid (possibly AUTO-PREFILLED) destination proceeds. */
        if (!g_bpw_dest_edit[0] || !bpw_dest_dir_exists()) {
            MessageBeep(0); return;
        }
        /* CREATE: start the install */
        g_bpw.phase = 1;
        g_bpw.cur_file = 0;
        g_bpw.cur_pct = 0;
        g_bpw.overall_pct = 0;
        g_bpw.cur_name[0] = 0;
        g_bpw.err_msg[0] = 0;
        g_bpw.cancel_req = 0;
        bpw_go_page(3);
        static bpw_thr_t s_thr;
        g_bpw.thread = CreateThread(NULL, 0, bpw_install_thread,
                                    &s_thr, 0, NULL);
        if (!g_bpw.thread) {
            g_bpw.phase = 3;
            snprintf(g_bpw.err_msg, sizeof g_bpw.err_msg,
                     "BranPlayer could not start the file creation.");
            InvalidateRect(g_bpw_hwnd, NULL, FALSE);
        }
        return;
    }
}

static void bpw_back(void) {
    if (g_bpw_page == 3) {
        /* Installing -> Back: treated as a cancel of the install (the
         * confirm already ran -- Back only enables after an error) */
        if (g_bpw.phase == 3) bpw_go_page(2);
        return;
    }
    if (g_bpw_page > 0) bpw_go_page(g_bpw_page - 1);
}

static void bpw_cancel(void) {
    if (g_bpw_page == 3 && g_bpw.phase == 1) {
        /* mid-install: signal + wait for the thread */
        g_bpw.cancel_req = 1;
        if (g_bpw.thread) {
            WaitForSingleObject(g_bpw.thread, 5000);
            CloseHandle(g_bpw.thread);
            g_bpw.thread = NULL;
        }
        /* a partial file was deleted by the thread's cancelled path */
    }
    if (g_bpw.thread) { CloseHandle(g_bpw.thread); g_bpw.thread = NULL; }
    DestroyWindow(g_bpw_hwnd);
}

static void bpw_finish(void) {
    DestroyWindow(g_bpw_hwnd);
}

/* the ENTRY POINT (Ctrl+M).  Modal: pumps until the window dies. */
static void bp_branpl_wizard(HWND main) {
    if (g_bpw_hwnd) {              /* already up: bring it forward */
        SetForegroundWindow(g_bpw_hwnd);
        return;
    }
    /* (v1.0.6) THE MUTUAL EXCLUSION: the wizard and the Settings window
     * never coexist -- the open one flashes (FlashWindowEx) + the
     * native Windows background sound plays, and the request is
     * refused.  (The settings side mirrors this guard.) */
    if (g_bps_hwnd && IsWindow(g_bps_hwnd)) {
        bp_window_demand_attention(g_bps_hwnd);
        return;
    }
    static int cls = 0;
    if (!cls) {
        WNDCLASSW wc = {0};
        wc.lpfnWndProc = bpw_wndproc;
        wc.hInstance = GetModuleHandleW(NULL);
        wc.lpszClassName = BPW_CLASS;
        wc.hCursor = LoadCursor(NULL, IDC_ARROW);
        wc.hIcon = LoadIconW(GetModuleHandleW(NULL),
                             MAKEINTRESOURCEW(1));
        wc.hbrBackground = NULL;
        if (!RegisterClassW(&wc)) return;
        cls = 1;
    }
    g_bpw_wm_done = RegisterWindowMessageW(L"BranPlayerPW2Done");

    /* fresh state (mode preselected: Location Embedded, the safer*/
    memset(&g_bpw, 0, sizeof g_bpw);
    g_bpw.mode = 1;
    g_bpw_page = 0;
    g_bpw_focus = 1;
    g_bpw_radio_focus = 0;
    g_bpw_box_scroll = 0;
    g_bpw_edited = 0;
    g_bpw_dest_edit[0] = 0;
    g_bpw.notice_bad = 0;
    g_bpw.confirming = 0;
    /* the caret + chip/drag state */
    g_bpw_caret = 0;
    g_bpw_view_start = 0;      /* the edit view resets too */
    g_bpw_sel_anchor = -1;
    g_bpw_chip_sel = -1;
    g_bpw_drag_chip = -1;
    g_bpw_drag_gap = -1;
    if (g_bpw_confirm_hwnd && IsWindow(g_bpw_confirm_hwnd))
        DestroyWindow(g_bpw_confirm_hwnd);
    g_bpw_confirm_hwnd = NULL;
    if (g_bpw_notice_hwnd && IsWindow(g_bpw_notice_hwnd))
        DestroyWindow(g_bpw_notice_hwnd);
    g_bpw_notice_hwnd = NULL;

    /* fonts */
    /* (v1.0.6) every height through bpfs(): the Font Size setting
     * applies to ALL text in every BranPlayer window (the title bar is
     * the one exempt surface, and this window has none). */
    g_bpw_f_title = CreateFontW(-bpfs(20), 0, 0, 0, FW_SEMIBOLD, 0, 0, 0,
        DEFAULT_CHARSET, 0, 0, CLEARTYPE_QUALITY, DEFAULT_PITCH,
        L"Segoe UI");
    g_bpw_f_page = CreateFontW(-bpfs(16), 0, 0, 0, FW_SEMIBOLD, 0, 0, 0,
        DEFAULT_CHARSET, 0, 0, CLEARTYPE_QUALITY, DEFAULT_PITCH,
        L"Segoe UI");
    g_bpw_f_body = CreateFontW(-bpfs(13), 0, 0, 0, FW_NORMAL, 0, 0, 0,
        DEFAULT_CHARSET, 0, 0, CLEARTYPE_QUALITY, DEFAULT_PITCH,
        L"Segoe UI");
    g_bpw_f_btn = CreateFontW(-bpfs(13), 0, 0, 0, FW_SEMIBOLD, 0, 0, 0,
        DEFAULT_CHARSET, 0, 0, CLEARTYPE_QUALITY, DEFAULT_PITCH,
        L"Segoe UI");
    g_bpw_f_mono = CreateFontW(-bpfs(13), 0, 0, 0, FW_NORMAL, 0, 0, 0,
        DEFAULT_CHARSET, 0, 0, CLEARTYPE_QUALITY, FIXED_PITCH,
        L"Consolas");
    g_bpw_f_small = CreateFontW(-bpfs(12), 0, 0, 0, FW_NORMAL, 0, 0, 0,
        DEFAULT_CHARSET, 0, 0, CLEARTYPE_QUALITY, DEFAULT_PITCH,
        L"Segoe UI");

    /* the frameless window: a popup with a thin border; centered on
     * the owner (or the work area) */
    RECT wr = { 0, 0, BPW_W, BPW_H };
    AdjustWindowRect(&wr, WS_POPUP | WS_CAPTION | WS_SYSMENU, FALSE);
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
        WS_EX_DLGMODALFRAME,      /* the thin modal frame */
        BPW_CLASS, L"BranPlayer Playlist File Creation",
        WS_POPUP | WS_CAPTION | WS_SYSMENU,
        x, y, ww, wh, main, NULL, GetModuleHandleW(NULL), NULL);
    if (!dlg) return;
    g_bpw_hwnd = dlg;

    /* the modal contract: disable the owner, pump until done */
    int owner_enabled = 0;
    if (main && GetCurrentThreadId()
        == GetWindowThreadProcessId(main, NULL)) {
        EnableWindow(main, FALSE);
        owner_enabled = 1;
    }
    ShowWindow(dlg, SW_SHOW);
    SetForegroundWindow(dlg);
#if defined(Z_DEBUG) || defined(BRAN_RIG)
    bpw_rig_inject(dlg);       /* rig: prefill + the key pump */
#endif

    /* the dark caption (the sequence, verbatim) */
    {
        static HMODULE s_dwm;
        if (!s_dwm) s_dwm = LoadLibraryW(L"dwmapi.dll");
        if (s_dwm) {
            typedef HRESULT (WINAPI *DwmSetWindowAttributePtr)(
                HWND, DWORD, LPCVOID, DWORD);
            DwmSetWindowAttributePtr p = (DwmSetWindowAttributePtr)
                GetProcAddress(s_dwm, "DwmSetWindowAttribute");
            if (p) {
                BOOL dark = TRUE;
                if (FAILED(p(dlg, 20, &dark, 4)))
                    p(dlg, 19, &dark, 4);
                COLORREF cap = bp_th(RGB(28, 28, 32));
                p(dlg, 35, &cap, 4);
            }
        }
        SetWindowPos(dlg, NULL, 0, 0, 0, 0,
                     SWP_FRAMECHANGED | SWP_NOMOVE | SWP_NOSIZE
                     | SWP_NOZORDER | SWP_NOACTIVATE);
    }

    int done = 0;
    MSG msg;
    while (!done && GetMessageW(&msg, NULL, 0, 0) > 0) {
        if (!IsWindow(dlg)) { done = 1; break; }
        /* (v1.0.6 KEYBOARD FIX) the IsDialogMessageW calls are GONE.
         * They were the root cause of the field's "can't keyboard
         * navigate through the options on the custom popup menu to
         * abort file creation": IsDialogMessageW consumes EVERY
         * keyboard message into dialog semantics and returns TRUE, so
         * the popup's own WM_KEYDOWN (Enter/Esc/Left/Right/Y/N) never
         * fired -- the keys died inside a navigation loop that had no
         * dialog controls to navigate.  The popups are custom-painted
         * windows with their own complete keyboard handlers; every
         * message now goes straight through Translate/Dispatch to the
         * window that owns it. */
        TranslateMessage(&msg);
        DispatchMessageW(&msg);
        if (!IsWindow(dlg)) done = 1;
    }
    /* teardown: any overlay notification still up dies with the
 * wizard (the wizard's own rect was never resized --) */
    if (g_bpw_confirm_hwnd && IsWindow(g_bpw_confirm_hwnd))
        DestroyWindow(g_bpw_confirm_hwnd);
    g_bpw_confirm_hwnd = NULL;
    if (g_bpw_notice_hwnd && IsWindow(g_bpw_notice_hwnd))
        DestroyWindow(g_bpw_notice_hwnd);
    g_bpw_notice_hwnd = NULL;
    stat_emit("wizard down (overlays closed)");
    /* teardown */
    if (g_bpw.thread) {
        g_bpw.cancel_req = 1;
        WaitForSingleObject(g_bpw.thread, 5000);
        CloseHandle(g_bpw.thread);
        g_bpw.thread = NULL;
    }
    if (g_bpw_f_title) DeleteObject(g_bpw_f_title);
    if (g_bpw_f_page) DeleteObject(g_bpw_f_page);
    if (g_bpw_f_body) DeleteObject(g_bpw_f_body);
    if (g_bpw_f_btn) DeleteObject(g_bpw_f_btn);
    if (g_bpw_f_mono) DeleteObject(g_bpw_f_mono);
    if (g_bpw_f_small) DeleteObject(g_bpw_f_small);
    g_bpw_hwnd = NULL;
    if (owner_enabled && main && IsWindow(main))
        EnableWindow(main, TRUE);
    SetForegroundWindow(main ? main : dlg);
}
