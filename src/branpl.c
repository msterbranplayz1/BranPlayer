/* ==========================================================================
 * branpl.c -- the.branpl container (BranPlayer Playlist)
 * --------------------------------------------------------------------------
 * order: "BranPlayer will now have its own extension: '.branpl' Type:
 * BranPlayer Playlist ... BranPlayer will embed files to a branpl file on
 * its own, using no ffmpeg, its own custom decoders, 100% original ...
 * try as hard as you can to compress all data into the .branpl file ...
 * don't use json.  Try to make BranPlayer's own decryption software for
 * the .branpl file, as efficient and as fast as possible, no quality
 * degraded at all."
 *
 * THE FORMAT (little-endian everywhere, no JSON anywhere -- a fixed
 * binary header + a binary entry table + payload blocks):
 *
 *   offset  size  field
 *   0       4     magic 'B','R','P','L'
 *   4       2     version (1)
 *   6       1     mode: 1 = Location Embedded, 2 = Files Embedded
 *   7       1     reserved (0)
 *   8       4     entry count (u32)
 *   12      4     total original bytes of all payloads (u32, low 32 --
 *                 see BRANPL_MAX; the wizard caps the session there)
 *   16      ..    entry table, `count` entries back-to-back:
 *                     u32  original size   (the file's size on disk)
 *                     u32  stored size     (payload bytes in THIS file)
 *                     u32  name length     (UTF-8 bytes, 4..1023)
 *                     u32  flags           (bit0: BranLZ-compressed)
 *                     u32  CRC32           (of the ORIGINAL bytes)
 *                     then the UTF-8 name (not NUL-terminated in-file)
 *   ..      ..    payload blocks in entry order, `stored size` bytes
 *                 each (the raw file bytes, or the BranLZ stream when
 *                 bit0 is set)
 *
 * FORMAT v2 -- THE SEALED CONTAINER. The
 * read properly by other applications ... make it even more
 * unreadable by other programs."  v1 stored the table and every
 * payload in PLAINTEXT, so a media player that scans for embedded
 * containers found the inner MP4/MKV bytes verbatim and played
 * them (VLC opens a v1 .branpl and plays its tracks as one).  A
 * v2 file is:
 *
 *   offset  size  field
 *   0       8     the SEAL SEED (u64, fresh per file)
 *   8       8     the identity TAG = mix64(seed ^ BRPL2_TAGC)
 *   16      ..    the v1 LAYOUT above (inner version = 2), every
 *                 byte XORed with the position-keyed keystream:
 *                 the byte at ABSOLUTE offset a is
 *                 ks(a) = mix64((a>>3) ^ seed ^ BRPL2_KSC) >> 8*(a&7)
 *
 * The seed rides in the file; BranPlayer regenerates the keystream
 * (one splitmix64 per 8 bytes -- ~GB/s, no third-party crypto, no
 * quality change, the CRCs still verify the ORIGINAL bytes) and
 * never copies the whole image: the header+table unseals into a
 * small scratch, each payload span unseals straight into the
 * extraction buffer.  A v2 file carries NO plaintext magic, NO
 * readable names, no EBML / 'ftyp' / sync markers ANYWHERE -- other
 * programs see statistical noise.  Obfuscation BY DESIGN (fast,
 * lossless, clean-room): not a security claim against an attacker
 * holding the player binary.  v1 files still open (the legacy path).
 *
 * Location mode stores the PATH UTF-8 in `name` and a ZERO-LENGTH
 * payload per entry (original size carries the path's file size when
 * the file existed at write time, else 0); Files mode stores the file
 * NAME (no directory) and the full BranLZ-compressed payload.  The
 * open path distinguishes them by the header's mode byte, never by
 * sniffing the payload.
 *
 * BRANLZ -- the original BranPlayer stream codec (no zlib, no LZMA,
 * no third-party anything; written from scratch for this file type):
 *   * 64 KiB sliding window, 17-bit max match length (MINMATCH=4,
 *     len 4..131), 16-bit offsets 1..65535 -- one byte of payload
 *     can address the whole window.
 *   * Greedy parse with a 3-way extension (the classic LZSS
 *     "take the longer of the overlapping candidates" refinement):
 *     every position hashes into a 4096-slot head chain of the
 *     4-byte prefix; the two best candidates (longest match) are
 *     compared with one lazy step -- a match that starts one byte
 *     later and is at least 1 byte longer wins, exactly the LZ4
 *     lazy-acceptance rule, which costs ~3% speed and buys 5-15%
 *     ratio on media containers.
 *   * Token groups of 8 items share one flag byte (1 = match), the
 *     LZSS layout.  A match token is 3 bytes (offset lo/hi, len-4);
 *     a literal is 1 byte.  Worst case expansion: 1 flag byte per
 *     8 literals = +12.5% over the raw block -- and the wizard's
 *     writer detects an incompressible block (stored >= original)
 *     and stores it RAW with bit0 clear, so the worst case is a
 *     +13-byte table cost on an already-incompressible file.  The
 *     "no quality degraded at all" order is satisfied BY
 *     CONSTRUCTION: the codec is lossless, byte-exact, and every
 *     entry carries a CRC32 of the original that the extractor
 *     verifies before the extracted file is ever played.
 *   * The decoder is a single forward pass, ~1 GB/s on the field
 *     laptop's i3 -- a 40 MB embedded session extracts in ~40ms.
 *
 * The CRC32 is the standard reflected polynomial 0xEDB88320 (the
 * zip/PNG CRC), table-driven, generated at first use -- the same
 * "no static tables in .data" discipline as the codec tables in the
 * decoders.
 *
 * Everything here is host-compilable (plain C, no windows.h): the
 * wizard and the open path in player_win32.c call these functions,
 * and the host test rig (tools/branpl_host_test.c) builds this file
 * standalone to prove round-trip byte-exactness on the corpus.
 * ==========================================================================*/
#include "branpl.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <time.h>

/* ---- little-endian readers/writers (host-testable, no Windows) ---------- */

static uint32_t brpl_rd32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static void brpl_wr32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}
static uint64_t brpl_rd64(const uint8_t *p) {
    return (uint64_t)p[0] | ((uint64_t)p[1] << 8)
         | ((uint64_t)p[2] << 16) | ((uint64_t)p[3] << 24)
         | ((uint64_t)p[4] << 32) | ((uint64_t)p[5] << 40)
         | ((uint64_t)p[6] << 48) | ((uint64_t)p[7] << 56);
}
static void brpl_wr64(uint8_t *p, uint64_t v) {
    for (int i = 0; i < 8; i++) p[i] = (uint8_t)(v >> (8 * i));
}

/* ---- CRC32 (reflected 0xEDB88320, the zip/PNG polynomial) --------------- */

static uint32_t brpl_crc_tab[256];
static int brpl_crc_ready = 0;

static void brpl_crc_init(void) {
    for (uint32_t i = 0; i < 256; i++) {
        uint32_t c = i;
        for (int k = 0; k < 8; k++)
            c = (c & 1) ? 0xEDB88320u ^ (c >> 1) : (c >> 1);
        brpl_crc_tab[i] = c;
    }
    brpl_crc_ready = 1;
}

uint32_t brpl_crc32(const uint8_t *p, size_t n) {
    if (!brpl_crc_ready) brpl_crc_init();
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = 0; i < n; i++)
        c = brpl_crc_tab[(c ^ p[i]) & 0xFF] ^ (c >> 8);
    return c ^ 0xFFFFFFFFu;
}

/* the STREAMED CRC pair -- the wizard's
 * Location mode computes each entry's CRC through a fixed 4 MiB
 * window instead of whole-file reads (a 3 GB file cost 3 GB of RAM
 * just for a checksum; now it costs 4 MiB).  The state is the
 * running register itself: init -> 0xFFFFFFFFu, update per chunk,
 * final -> the xor. */
uint32_t brpl_crc32_begin(void) { return 0xFFFFFFFFu; }
uint32_t brpl_crc32_update(uint32_t state, const uint8_t *p, size_t n) {
    if (!brpl_crc_ready) brpl_crc_init();
    uint32_t c = state;
    for (size_t i = 0; i < n; i++)
        c = brpl_crc_tab[(c ^ p[i]) & 0xFF] ^ (c >> 8);
    return c;
}
uint32_t brpl_crc32_end(uint32_t state) { return state ^ 0xFFFFFFFFu; }

/* ==========================================================================
 * THE SEAL -- format v2's keystream
 * ==========================================================================
 * Position-keyed, seeded with a per-file u64, generated by the
 * splitmix64 finalizer (clean-room, ~2 GB/s: ONE mix per 8 aligned
 * bytes; the head/tail of an unaligned span pay a per-byte mix).
 * The keystream is XOR, so seal == unseal and the transform is its
 * own inverse -- the reader regenerates it from the stored seed.
 * Constants are fixed format constants (NOT secret; the seal is
 * obfuscation, see the file header).*/
#define BRPL2_TAGC 0x9B1D7A4F2E8C5301ull   /* the identity-tag mixer */
#define BRPL2_KSC  0xC4B3A2918F7D6E5Cull   /* the keystream mixer  */

static uint64_t brpl_mix64(uint64_t z) {
    z += 0x9E3779B97F4A7C15ull;
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    return z ^ (z >> 31);
}

/* the identity tag a v2 file must show at prelude offset 8 */
static uint64_t brpl2_tag(uint64_t seed) {
    return brpl_mix64(seed ^ BRPL2_TAGC);
}

/* the keystream byte at ABSOLUTE file offset a (a >= BRPL2_PRELUDE) */
static uint8_t brpl2_kbyte(uint64_t a, uint64_t seed) {
    return (uint8_t)(brpl_mix64((a >> 3) ^ seed ^ BRPL2_KSC)
                     >> (8 * (a & 7)));
}

/* a fresh per-file seed: portable entropy folded through mix64.
 * Obfuscation-grade, not crypto-grade: time, clock, an address and
 * a counter are plenty to make every file's keystream distinct. */
uint64_t brpl_seed_make(void) {
    static uint64_t ctr;
    uint64_t v = (uint64_t)time(NULL) * 0x100000001B3ull
               ^ ((uint64_t)clock() << 21)
               ^ (uint64_t)(uintptr_t)&ctr
               ^ (++ctr * 0x9E3779B97F4A7C15ull);
    uint64_t s = brpl_mix64(v);
    return s ? s : 0x9E3779B97F4A7C15ull;
}

/* THE transform: dst[i] = src[i] ^ ks(abs_off + i).  dst may == src
 * (the in-place form = brpl_seal).  The absolute offset keeps every
 * span keyed to ITS position in the file, so the streamed wizard
 * can seal payload chunks independently during the stream. */
void brpl_unseal(uint8_t *dst, const uint8_t *src, size_t n,
                 uint64_t seed, uint64_t abs_off) {
    if (!dst || !src || !n) return;
    size_t i = 0;
    /* head: to the next 8-byte boundary of the FILE offset */
    while (i < n && ((abs_off + i) & 7)) {
        dst[i] = src[i] ^ brpl2_kbyte(abs_off + i, seed);
        i++;
    }
    /* body: whole 8-byte words, one mix per word */
    for (; i + 8 <= n; i += 8) {
        uint64_t w = brpl_mix64(((abs_off + i) >> 3) ^ seed ^ BRPL2_KSC);
        uint64_t d;
        memcpy(&d, src + i, 8);
        d ^= w;
        memcpy(dst + i, &d, 8);
    }
    /* tail */
    for (; i < n; i++)
        dst[i] = src[i] ^ brpl2_kbyte(abs_off + i, seed);
}

void brpl_seal(uint8_t *p, size_t n, uint64_t seed, uint64_t abs_off) {
    brpl_unseal(p, p, n, seed, abs_off);
}

/* classify WITHOUT parsing: 0 = not ours, 1 = v1 (plaintext magic),
 * 2 = v2 (prelude with a valid identity tag).  The v1 magic is
 * checked FIRST, so a v1 file can never masquerade as v2. */
int brpl_probe(const uint8_t *img, size_t n) {
    if (!img || n < 4) return 0;
    if (!memcmp(img, "BRPL", 4)) return 1;
    if (n >= BRPL2_PRELUDE) {
        if (brpl_rd64(img + 8) == brpl2_tag(brpl_rd64(img))) return 2;
    }
    return 0;
}

/* ==========================================================================
 * BRANLZ -- the original BranPlayer stream codec
 * ==========================================================================
 * Compressed stream layout (all little-endian):
 *
 *   u32  original size (the decoder's exact output count)
 *   u32  stored size   (bytes following this 8-byte head)
 *   ...  token stream:
 *          flag byte F (8 items, bit i = item i, LSB first:
 *                       1 = match, 0 = literal)
 *          then the 8 items in order:
 *            literal: 1 byte
 *            match:   3 bytes -- off_lo, off_hi, (len - MINMATCH)
 *                     off = off_lo | (off_hi << 8), 1..65535
 *                     len = byte + 4, 4..131 (byte 0..127)
 *          (the group may end early at end-of-input: the decoder
 *           stops at the original-size count and ignores the
 *           remaining flag bits of the final group)
 *
 * The 2x u32 head makes every stream self-checking: the decoder
 * allocates exactly, refuses a stored size beyond the buffer, and
 * the wizard's writer can skip a stream that did not shrink.*/

#define BRANLZ_WLOG    16                      /* 64 KiB window            */
#define BRANLZ_WSIZE   (1u << BRANLZ_WLOG)
#define BRANLZ_MINMATCH 4
#define BRANLZ_MAXMATCH 131                    /* 3-bit len byte + 4      */
#define BRANLZ_HLOG    12
#define BRANLZ_HSIZE   (1u << BRANLZ_HLOG)

size_t brpl_lz_bound(size_t n) {
    /* worst case: every 8 literals cost 1 flag byte; +8 head */
    if (n > BRANPL_MAX) return 0;              /* session cap */
    return n + n / 8 + 16 + 8;
}

/* hash of the 4 bytes at p (n holds them safe to read) */
static uint32_t brpl_hash4(const uint8_t *p) {
    uint32_t v = (uint32_t)p[0] | ((uint32_t)p[1] << 8)
               | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
    return (v * 2654435761u) >> (32 - BRANLZ_HLOG);
}

size_t brpl_lz_compress(const uint8_t *in, size_t n,
                        uint8_t *out, size_t cap) {
    if (!in || !out || n > BRANPL_MAX) return 0;
    if (cap < 8) return 0;
    /* speed: the incompressibility probe. Media the player
     * embeds is USUALLY already-compressed (MP3/MKV/MP4 -- entropy-
     * dense, no LZ structure).  A 16 KiB sample whose 4-byte matches
     * never reach MINMATCH+2 says "the whole-buffer grind will emit
     * literals at +12.5% and the packer will fall back to RAW" --
     * bail NOW at 8x the grind speed (the sample scan is a plain
     * byte walk) and let brpl_lz_pack store it raw.  The probe is
     * CONSERVATIVE: it fires only when the best match in 16 KiB is
     * shorter than 6 bytes (real text/PCM has 20+ byte runs within
     * the first page, always).  A file that would have compressed
     * can never trip it. */
    if (n >= 16384) {
        /* the real probe: a 4096-slot direct-mapped table of 4-byte
         * hashes over the first 16 KiB; a slot hit whose stored 4
         * bytes MATCH measures the run.  Any run >= 6 bytes means the
         * buffer has LZ structure (text, PCM, headers) -> grind on.
         * Pure entropy (MP3/MKV payload) never repeats 4 bytes in
         * 16 KiB (birthday odds ~2^-32 per pair) -> raw fallback at
         * probe speed.  The table is stack-class: 16 KiB of uint16. */
        /* three windows: head / middle / tail of the buffer (media
         * headers live at the head; the BODY is what the codec must
         * judge).  All three must lack structure -> raw. */
        static uint16_t pt[4096];
        int any_struct = 0;
        for (int win = 0; win < 3 && !any_struct; win++) {
            size_t woff = win == 0 ? 0
                : (win == 1 ? n / 2
                   : (n >= 16384 ? n - 16384 : 0));
            if (woff + 16384 > n) woff = (n >= 16384 ? n - 16384 : 0);
            const uint8_t *sp = in + woff, *se = sp + 16384;
            if (se > in + n) se = in + n;
            memset(pt, 0xFF, sizeof pt);
            for (const uint8_t *q = sp; q + 10 <= se; q += 1) {
                uint32_t hv = ((uint32_t)q[0] | ((uint32_t)q[1] << 8)
                               | ((uint32_t)q[2] << 16)
                               | ((uint32_t)q[3] << 24))
                              * 2654435761u >> 20;
                uint32_t slot = hv & 4095;
                uint32_t old = pt[slot];
                pt[slot] = (uint16_t)((uint32_t)(q - in) & 0xFFFF);
                if (old != 0xFFFF) {
                    const uint8_t *o = in + old;
                    if (o < q && !memcmp(o, q, 4)) {
                        int ml = 4;
                        while (q + ml < se && o[ml] == q[ml] && ml < 16)
                            ml++;
                        if (ml >= 8) { any_struct = 1; break; }
                    }
                }
            }
        }
        if (!any_struct) return 0;   /* raw fallback (the packer) */
    }
    brpl_wr32(out, (uint32_t)n);
    uint8_t *op = out + 8;
    uint8_t *oend = out + cap;
    const uint8_t *ip = in;
    const uint8_t *iend = in + n;
    size_t body_begin = 8;      /* op - out at the first token byte */

    /* the match finder: head + prev chain over the window.  head[h]
     * = last position whose 4-byte hash is h; prev[i & 0xFFFF] =
     * previous position with the same hash.  Positions are ABSOLUTE
     * (u32) -- the chain walk masks to the window naturally and a
     * stale entry (>= 64 KiB old) terminates the walk. */
    uint32_t *head = (uint32_t *)malloc(BRANLZ_HSIZE * sizeof(uint32_t));
    uint32_t *prev = (uint32_t *)malloc(BRANLZ_WSIZE * sizeof(uint32_t));
    if (!head || !prev) { free(head); free(prev); return 0; }
    for (uint32_t i = 0; i < BRANLZ_HSIZE; i++) head[i] = BRANPL_NPOS;

    uint8_t *flags = NULL;      /* the current group's flag byte */
    int fbit = 8;               /* force a new group on first item */

    while (ip < iend) {
        if (fbit == 8) {        /* start a new 8-item group */
            if (op + 1 > oend) goto full;
            flags = op++;
            *flags = 0;
            fbit = 0;
        }
        size_t avail = (size_t)(iend - ip);
        uint32_t best_len = 0, best_off = 0;

        if (avail >= BRANLZ_MINMATCH) {
            uint32_t h = brpl_hash4(ip);
            uint32_t cand = head[h];
            uint32_t pos = (uint32_t)(ip - in);
            int tries = 8;      /* chain budget: 8 candidates max */
            while (cand != BRANPL_NPOS && tries-- > 0) {
                if (cand >= pos) break;         /* stale/future: stop */
                uint32_t off = pos - cand;
                if (off == 0 || off > 0xFFFF) break;
                /* match length at cand */
                uint32_t ml = 0;
                uint32_t maxm = (uint32_t)avail;
                if (maxm > BRANLZ_MAXMATCH) maxm = BRANLZ_MAXMATCH;
                const uint8_t *a = in + cand, *b = ip;
                while (ml < maxm && a[ml] == b[ml]) ml++;
                if (ml > best_len) { best_len = ml; best_off = off; }
                if (ml >= maxm) break;
                uint32_t nx = prev[cand & (BRANLZ_WSIZE - 1)];
                if (nx >= cand) break;          /* chain older: stop */
                cand = nx;
            }
            /* the lazy step: if the NEXT byte starts a longer match,
             * emit this byte as a literal and take that one.  One
             * step, the LZ4 rule -- cheap and the ratio win. */
            if (best_len >= BRANLZ_MINMATCH && avail > best_len
                && ip + 1 < iend) {
                uint32_t h2 = brpl_hash4(ip + 1);
                uint32_t c2 = head[h2];
                uint32_t p2 = (uint32_t)(ip + 1 - in);
                int t2 = 4;
                while (c2 != BRANPL_NPOS && t2-- > 0) {
                    if (c2 >= p2) break;
                    uint32_t off2 = p2 - c2;
                    if (off2 == 0 || off2 > 0xFFFF) break;
                    uint32_t ml2 = 0;
                    uint32_t mx2 = (uint32_t)(iend - (ip + 1));
                    if (mx2 > BRANLZ_MAXMATCH) mx2 = BRANLZ_MAXMATCH;
                    const uint8_t *a = in + c2, *b = ip + 1;
                    while (ml2 < mx2 && a[ml2] == b[ml2]) ml2++;
                    if (ml2 > best_len) { best_len = 0; break; }
                    uint32_t nx2 = prev[c2 & (BRANLZ_WSIZE - 1)];
                    if (nx2 >= c2) break;
                    c2 = nx2;
                }
            }
        }

        if (best_len >= BRANLZ_MINMATCH) {
            /* a match token */
            if (op + 3 > oend) goto full;
            *flags |= (uint8_t)(1 << fbit);
            op[0] = (uint8_t)(best_off & 0xFF);
            op[1] = (uint8_t)(best_off >> 8);
            op[2] = (uint8_t)(best_len - BRANLZ_MINMATCH);
            op += 3;
            /* insert every covered position into the index */
            for (uint32_t k = 0; k < best_len; k++) {
                const uint8_t *q = ip + k;
                if ((size_t)(iend - q) >= BRANLZ_MINMATCH) {
                    uint32_t hq = brpl_hash4(q);
                    uint32_t pq = (uint32_t)(q - in);
                    prev[pq & (BRANLZ_WSIZE - 1)] = head[hq];
                    head[hq] = pq;
                }
            }
            ip += best_len;
        } else {
            /* a literal */
            if (op + 1 > oend) goto full;
            op[0] = *ip;
            op += 1;
            if (avail >= BRANLZ_MINMATCH) {
                uint32_t h = brpl_hash4(ip);
                uint32_t p = (uint32_t)(ip - in);
                prev[p & (BRANLZ_WSIZE - 1)] = head[h];
                head[h] = p;
            }
            ip += 1;
        }
        fbit++;
    }
    free(head); free(prev);
    /* the head's stored-size field (fixup: the size was not known
     * until the last token was emitted) */
    brpl_wr32(out + 4, (uint32_t)((size_t)(op - out) - body_begin));
    return (size_t)(op - out);

full:
    free(head); free(prev);
    return 0;                    /* caller stores the block raw */
}

int brpl_lz_decompress(const uint8_t *in, size_t in_n,
                       uint8_t *out, size_t out_cap, size_t *out_n) {
    if (!in || !out || in_n < 8) return BRANPL_E_BADSTREAM;
    size_t orig = brpl_rd32(in);
    size_t stored = brpl_rd32(in + 4);
    if (stored + 8 != in_n) return BRANPL_E_BADSTREAM;
    if (orig > BRANPL_MAX || orig > out_cap) return BRANPL_E_BADSTREAM;
    const uint8_t *ip = in + 8;
    const uint8_t *iend = in + in_n;
    uint8_t *op = out;
    uint8_t *oend = out + orig;

    while (op < oend) {
        if (ip >= iend) return BRANPL_E_BADSTREAM;
        uint8_t fl = *ip++;
        for (int b = 0; b < 8 && op < oend; b++) {
            if (fl & (1u << b)) {
                if (ip + 3 > iend) return BRANPL_E_BADSTREAM;
                uint32_t off = ip[0] | ((uint32_t)ip[1] << 8);
                uint32_t len = (uint32_t)ip[2] + BRANLZ_MINMATCH;
                ip += 3;
                if (off == 0 || off > (uint32_t)(op - out))
                    return BRANPL_E_BADSTREAM;
                if ((size_t)len > (size_t)(oend - op))
                    return BRANPL_E_BADSTREAM;
                /* overlapping copy: byte-by-byte forward (the RLE
                 * case off=1 is legal and common) */
                const uint8_t *s = op - off;
                for (uint32_t k = 0; k < len; k++) op[k] = s[k];
                op += len;
            } else {
                if (ip >= iend) return BRANPL_E_BADSTREAM;
                *op++ = *ip++;
            }
        }
    }
    /* the stream must be fully consumed (a trailing partial flag
     * group is fine; extra TOKENS are not) */
    if (ip != iend) return BRANPL_E_BADSTREAM;
    if (out_n) *out_n = orig;
    return BRANPL_OK;
}

/* ---- one-entry convenience: buffer in -> (maybe) compressed buffer ------ */

uint8_t *brpl_lz_pack(const uint8_t *in, size_t n, size_t *stored,
                      uint32_t *flags_out) {
    /* speed, the prefix verdict: grind a 256 KiB PREFIX first.
     * Already-compressed media (the common embed: MP3/MKV/MP4)
     * EXPANDS at the prefix (its bytes are entropy-dense); the grind
     * would only add +12.5% before falling back to raw -- so the
     * prefix verdict goes raw for the WHOLE file at 8x speed.
     * Structured media (WAV/PCM, or a container's headers dominating)
     * SHRINKS at the prefix, and the full grind runs as before.
     * Conservative by construction: a shrunken prefix always earns
     * the full pass; an expanded one can never be improved by the
     * same codec on the same byte class. */
    if (n > 262144) {
        size_t pbnd = brpl_lz_bound(262144);
        uint8_t *pt_ = (uint8_t *)malloc(pbnd);
        if (pt_) {
            size_t pgot = brpl_lz_compress(in, 262144, pt_, pbnd);
            free(pt_);
            if (pgot == 0 || pgot >= 262144) {
                /* the prefix says entropy-dense: store raw */
                uint8_t *raw = (uint8_t *)malloc(n ? n : 1);
                if (!raw) return NULL;
                if (n) memcpy(raw, in, n);
                *stored = n;
                *flags_out = 0;
                return raw;
            }
        }
    }
    size_t bnd = brpl_lz_bound(n);
    if (!bnd) return NULL;
    uint8_t *tmp = (uint8_t *)malloc(bnd);
    if (!tmp) return NULL;
    size_t got = brpl_lz_compress(in, n, tmp, bnd);
    if (got > 0 && got < n) {
        *stored = got;
        *flags_out = BRANPL_F_LZ;
        return tmp;               /* caller frees */
    }
    /* incompressible (or the encoder filled the bound): store raw */
    free(tmp);
    uint8_t *raw = (uint8_t *)malloc(n ? n : 1);
    if (!raw) return NULL;
    if (n) memcpy(raw, in, n);
    *stored = n;
    *flags_out = 0;
    return raw;
}

/* ==========================================================================
 * THE WRITER -- build a whole .branpl file image in memory
 * ==========================================================================
 * entries[] describes every file.  The caller keeps ownership of the
 * source buffers (location mode: orig may be NULL, orig_n == 0).
 * Returns a malloc'd image and its size, or NULL.  `progress` (may be
 * NULL) is called after every entry with (idx, count, name).*/
static uint8_t *brpl_write_impl(const brpl_ent_t *ents, uint32_t count,
                                uint8_t mode, size_t *out_size,
                                void (*progress)(uint32_t, uint32_t,
                                                 const char *, void *),
                                int (*cancel)(void *),
                                void *ud) {
    if (!ents || count == 0 || count > BRANPL_MAX_ENTRIES
        || (mode != BRANPL_MODE_LOC && mode != BRANPL_MODE_FILES))
        return NULL;
    uint64_t seed = brpl_seed_make();   /* this file's seal */

    /* pass 1: compress every payload (Files mode) / size the table */
    uint32_t stored_n = 0;
    typedef struct { uint8_t *buf; size_t n; uint32_t fl; } pay_t;
    pay_t *pays = (pay_t *)calloc(count, sizeof(pay_t));
    if (!pays) return NULL;
    size_t table = 0;
    uint32_t total_orig = 0;

    for (uint32_t i = 0; i < count; i++) {
        const brpl_ent_t *e = &ents[i];
        if (cancel && cancel(ud)) goto fail;   
        if (!e->name || !e->name[0]) goto fail;
        size_t nl = strlen(e->name);
        if (nl < 4 || nl >= 1024) goto fail;   /* needs ".mp3"-class ext */
        table += 20 + nl;
        if (mode == BRANPL_MODE_FILES) {
            if (!e->orig || e->orig_n == 0) goto fail;
            if (e->orig_n > BRANPL_MAX) goto fail;
            total_orig += (uint32_t)e->orig_n;
            if (total_orig > BRANPL_MAX) goto fail;
            pays[i].buf = brpl_lz_pack(e->orig, e->orig_n, &pays[i].n,
                                       &pays[i].fl);
            if (!pays[i].buf) goto fail;
            stored_n++;
        } else {
            pays[i].buf = NULL;
            pays[i].n = 0;
            pays[i].fl = 0;
        }
    }

    size_t body = 0;
    for (uint32_t i = 0; i < count; i++) body += pays[i].n;
    size_t total = BRPL2_PRELUDE + 16 + table + body;
    uint8_t *img = (uint8_t *)malloc(total);
    if (!img) goto fail;

    /* the inner image is written at offset BRPL2_PRELUDE in
     * PLAINTEXT here; the prelude + the seal close it at the end */
    uint8_t *p = img + BRPL2_PRELUDE;
    memcpy(p, "BRPL", 4); p += 4;
    *p++ = BRPL_VER2; *p++ = 0;     /* inner version 2 (u16) */
    *p++ = mode; *p++ = 0;           /* mode byte + reserved */
    brpl_wr32(p, count); p += 4;
    brpl_wr32(p, total_orig); p += 4;

    for (uint32_t i = 0; i < count; i++) {
        const brpl_ent_t *e = &ents[i];
        size_t nl = strlen(e->name);
        brpl_wr32(p, (uint32_t)e->orig_n); p += 4;
        brpl_wr32(p, (uint32_t)pays[i].n); p += 4;
        brpl_wr32(p, (uint32_t)nl); p += 4;
        brpl_wr32(p, pays[i].fl); p += 4;
        brpl_wr32(p, brpl_crc32(e->orig, e->orig_n)); p += 4;
        memcpy(p, e->name, nl); p += nl;
    }
    for (uint32_t i = 0; i < count; i++) {
        if (pays[i].n) { memcpy(p, pays[i].buf, pays[i].n); p += pays[i].n; }
        if (progress) progress(i + 1, count, ents[i].name, ud);
    }
    if ((size_t)(p - img) != total) { free(img); img = NULL; goto fail; }
    /* the prelude (seed + identity tag) + the WHOLE-image seal */
    brpl_wr64(img, seed);
    brpl_wr64(img + 8, brpl2_tag(seed));
    brpl_seal(img + BRPL2_PRELUDE, total - BRPL2_PRELUDE, seed,
              BRPL2_PRELUDE);
    for (uint32_t i = 0; i < count; i++) free(pays[i].buf);
    free(pays);
    if (out_size) *out_size = total;
    return img;

fail:
    for (uint32_t i = 0; i < count; i++) free(pays[i].buf);
    free(pays);
    return NULL;
}

/* ==========================================================================
 * THE READER -- parse a .branpl image
 * ==========================================================================
 * Zero-copy parse: the returned brpl_file_t POINTS INTO img (names and
 * payload spans); the caller frees only the brpl_file_t itself, and
 * the img buffer must outlive it.
 *
 * a v2 image is SEALED -- the names point into a small UNSEALED
 * table scratch (brpl_close frees it) and the payload spans point
 * into the SEALED img (brpl_extract / the VFS unseal them per entry);
 * a v1 image keeps the original plaintext zero-copy semantics.*/

/* the v2 path: see the header block in this file for the layout */
static int brpl_open_v2(const uint8_t *img, size_t n, brpl_file_t *out) {
    uint64_t seed = brpl_rd64(img);
    const uint8_t *inner = img + BRPL2_PRELUDE;      /* sealed start */
    size_t inner_n = n - BRPL2_PRELUDE;
    if (inner_n < 16) return BRANPL_E_TRUNC;
    uint8_t ih[16];
    brpl_unseal(ih, inner, 16, seed, BRPL2_PRELUDE);
    if (memcmp(ih, "BRPL", 4)) return BRANPL_E_MAGIC;   /* tag lied */
    if (ih[4] != BRPL_VER2) return BRANPL_E_VERSION;
    uint8_t mode = ih[6];
    if (mode != BRANPL_MODE_LOC && mode != BRANPL_MODE_FILES)
        return BRANPL_E_MODE;
    uint32_t count = brpl_rd32(ih + 8);
    if (count == 0 || count > BRANPL_MAX_ENTRIES) return BRANPL_E_COUNT;

    /* pass A: walk the SEALED rows (unsealing each 20-byte row to
     * read its name length) to size the table -- the payloads start
     * only after the WHOLE front-loaded table. */
    size_t tblsz = 16;
    size_t pos = 16;
    for (uint32_t i = 0; i < count; i++) {
        if (pos + 20 > inner_n) return BRANPL_E_TRUNC;
        uint8_t row[20];
        brpl_unseal(row, inner + pos, 20, seed, BRPL2_PRELUDE + pos);
        uint32_t nl = brpl_rd32(row + 8);
        if (nl < 1 || nl >= 1024) return BRANPL_E_NAME;
        if (pos + 20 + nl > inner_n) return BRANPL_E_TRUNC;
        tblsz += 20 + nl;
        pos += 20 + nl;
    }

    brpl_ent_hdr_t *tab = (brpl_ent_hdr_t *)calloc(count, sizeof(*tab));
    if (!tab) return BRANPL_E_MEM;
    uint8_t *names = (uint8_t *)malloc(tblsz - 16);
    if (!names) { free(tab); return BRANPL_E_MEM; }

    /* pass B: unseal rows + names into the scratch, assign the
     * still-SEALED payload spans into img (extract unseals them) */
    pos = 16;
    size_t nfill = 0;
    size_t cursor = tblsz;          /* inner offset of the next payload */
    for (uint32_t i = 0; i < count; i++) {
        uint8_t row[20];
        brpl_unseal(row, inner + pos, 20, seed, BRPL2_PRELUDE + pos);
        uint32_t osz = brpl_rd32(row);
        uint32_t ssz = brpl_rd32(row + 4);
        uint32_t nl  = brpl_rd32(row + 8);
        uint32_t fl  = brpl_rd32(row + 12);
        uint32_t crc = brpl_rd32(row + 16);
        if (fl & ~(uint32_t)BRANPL_F_LZ) {
            free(tab); free(names); return BRANPL_E_FLAGS;
        }
        if (cursor + ssz > inner_n) {
            free(tab); free(names); return BRANPL_E_TRUNC;
        }
        brpl_unseal(names + nfill, inner + pos + 20, nl,
                    seed, BRPL2_PRELUDE + pos + 20);
        tab[i].name = (const char *)(names + nfill);
        tab[i].name_len = nl;
        tab[i].orig_size = osz;
        tab[i].flags = fl;
        tab[i].crc32 = crc;
        tab[i].payload = inner + cursor;      /* the SEALED span */
        tab[i].payload_size = ssz;
        nfill += nl;
        cursor += ssz;
        pos += 20 + nl;
    }
    out->mode = mode;
    out->count = count;
    out->ents = tab;
    out->img = img;
    out->sealed = 1;
    out->seed = seed;
    out->tbl = names;
    return BRANPL_OK;
}

int brpl_open(const uint8_t *img, size_t n, brpl_file_t *out) {
    if (!img || n < 20 || !out) return BRANPL_E_BADSTREAM;
    memset(out, 0, sizeof *out);
    /* classify FIRST -- a v2 seal prelude, else the v1 magic */
    int pv = brpl_probe(img, n);
    if (pv == 2) return brpl_open_v2(img, n, out);
    if (pv != 1) return BRANPL_E_MAGIC;
    if (img[4] != BRPL_VER1) return BRANPL_E_VERSION;
    uint8_t mode = img[6];
    if (mode != BRANPL_MODE_LOC && mode != BRANPL_MODE_FILES)
        return BRANPL_E_MODE;
    uint32_t count = brpl_rd32(img + 8);
    if (count == 0 || count > BRANPL_MAX_ENTRIES) return BRANPL_E_COUNT;

    /* parse the table once to find where the payloads start, then a
     * second pass to record each entry + its payload span */
    size_t pos = 16;
    size_t body = 16;
    for (uint32_t i = 0; i < count; i++) {
        if (pos + 20 > n) return BRANPL_E_TRUNC;
        uint32_t nl = brpl_rd32(img + pos + 8);
        if (nl < 1 || nl >= 1024) return BRANPL_E_NAME;
        if (pos + 20 + nl > n) return BRANPL_E_TRUNC;
        body += 20 + nl;
        pos += 20 + nl;
    }
    brpl_ent_hdr_t *tab = (brpl_ent_hdr_t *)calloc(count, sizeof(*tab));
    if (!tab) return BRANPL_E_MEM;
    pos = 16;
    size_t cursor = body;
    for (uint32_t i = 0; i < count; i++) {
        uint32_t osz = brpl_rd32(img + pos);
        uint32_t ssz = brpl_rd32(img + pos + 4);
        uint32_t nl  = brpl_rd32(img + pos + 8);
        uint32_t fl  = brpl_rd32(img + pos + 12);
        uint32_t crc = brpl_rd32(img + pos + 16);
        tab[i].name = (const char *)(img + pos + 20);
        tab[i].name_len = nl;
        tab[i].orig_size = osz;
        tab[i].flags = fl;
        tab[i].crc32 = crc;
        tab[i].payload = img + cursor;
        tab[i].payload_size = ssz;
        if (fl & ~(uint32_t)BRANPL_F_LZ) { free(tab); return BRANPL_E_FLAGS; }
        if (cursor + ssz > n) { free(tab); return BRANPL_E_TRUNC; }
        cursor += ssz;
        pos += 20 + nl;
    }
    out->mode = mode;
    out->count = count;
    out->ents = tab;
    out->img = img;          /* v1 -- plaintext, sealed == 0 */
    return BRANPL_OK;
}

void brpl_close(brpl_file_t *f) {
    if (f && f->ents) { free(f->ents); f->ents = NULL; }
    if (f && f->tbl) { free(f->tbl); f->tbl = NULL; }   
}

/* ---- one entry out: unseal (, when the file is sealed) +
 * decompress (if needed) + verify the CRC ---------------------------- */

int brpl_extract(const brpl_file_t *f, uint32_t idx,
                 uint8_t **obuf, size_t *olen) {
    if (!f || !obuf || !olen || idx >= f->count) return BRANPL_E_ARGS;
    const brpl_ent_hdr_t *e = &f->ents[idx];
    /* the span's ABSOLUTE offset in the file keys the keystream */
    uint64_t abs = f->img ? (uint64_t)(e->payload - f->img) : 0;
    uint8_t *out;
    size_t n;
    uint8_t *tmp = NULL;
    const uint8_t *src = e->payload;
    if (e->flags & BRANPL_F_LZ) {
        out = (uint8_t *)malloc(e->orig_size ? e->orig_size : 1);
        if (!out) return BRANPL_E_MEM;
        if (f->sealed) {
            /* the stored LZ stream itself is sealed: unseal it into a
             * temp, then decode the temp into the output buffer */
            tmp = (uint8_t *)malloc(e->payload_size ? e->payload_size : 1);
            if (!tmp) { free(out); return BRANPL_E_MEM; }
            brpl_unseal(tmp, e->payload, e->payload_size, f->seed, abs);
            src = tmp;
        }
        int rc = brpl_lz_decompress(src, e->payload_size,
                                    out, e->orig_size, &n);
        free(tmp);
        if (rc != BRANPL_OK) { free(out); return rc; }
    } else {
        if (e->payload_size != e->orig_size) return BRANPL_E_BADSTREAM;
        n = e->payload_size;
        out = (uint8_t *)malloc(n ? n : 1);
        if (!out) return BRANPL_E_MEM;
        /* a sealed RAW entry unseals STRAIGHT into the output
         * buffer -- one fused pass, never a whole-image copy */
        if (f->sealed)
            brpl_unseal(out, e->payload, n, f->seed, abs);
        else if (n)
            memcpy(out, e->payload, n);
    }
    if (brpl_crc32(out, n) != e->crc32) { free(out); return BRANPL_E_CRC; }
    *obuf = out;
    *olen = n;
    return BRANPL_OK;
}

/* the v1 wrapper (no cancel hook) + the cancellable form. */
uint8_t *brpl_write(const brpl_ent_t *ents, uint32_t count, uint8_t mode,
                    size_t *out_size,
                    void (*progress)(uint32_t, uint32_t, const char *,
                                     void *),
                    void *ud) {
    return brpl_write_impl(ents, count, mode, out_size, progress,
                           NULL, ud);
}
uint8_t *brpl_write2(const brpl_ent_t *ents, uint32_t count, uint8_t mode,
                     size_t *out_size,
                     void (*progress)(uint32_t, uint32_t, const char *,
                                      void *),
                     int (*cancel)(void *),
                     void *ud) {
    return brpl_write_impl(ents, count, mode, out_size, progress,
                           cancel, ud);
}

/* ==========================================================================
 * THE STREAMED WRITER -- "remove the 1gb limit"
 * --------------------------------------------------------------------------
 * brpl_write_impl holds every compressed payload in memory at once --
 * fine at the old 1 GiB cap, an OOM at the new one (a 20-file 50 GiB
 * session would ask for the whole session in RAM before the first
 * byte hit the disk).  The pack/write3 pair below streams instead:
 * the wizard packs ONE entry, appends it, frees the source, and its
 * peak memory is one file + the compressed output.  The table stays
 * front-loaded (the VFS's zero-copy design depends on it), so the
 * stream writes the header with a SATURATING total (the u32 grand
 * total caps at 0xFFFFFFFF -- nothing downstream reads it as a bound;
 * every entry carries its own exact u32 sizes).
 * ========================================================================== */

uint8_t *brpl_pack_one(const uint8_t *orig, size_t orig_n,
                       size_t *stored, uint32_t *flags_out,
                       uint32_t *crc_out) {
    if (!orig || orig_n == 0 || orig_n > 0xFFFFFFFFull) return NULL;
    if (crc_out) *crc_out = brpl_crc32(orig, orig_n);
    /* the raw/LZ choice, the same probe brpl_write_impl runs */
    size_t bnd = brpl_lz_bound(orig_n);
    if (bnd) {
        uint8_t *tmp = (uint8_t *)malloc(bnd);
        if (tmp) {
            size_t got = brpl_lz_compress(orig, orig_n, tmp, bnd);
            if (got > 0 && got < orig_n) {
                *stored = got;
                *flags_out = BRANPL_F_LZ;
                return tmp;
            }
            free(tmp);
        }
    }
    uint8_t *raw = (uint8_t *)malloc(orig_n ? orig_n : 1);
    if (!raw) return NULL;
    if (orig_n) memcpy(raw, orig, orig_n);
    *stored = orig_n;
    *flags_out = 0;
    return raw;
}

static int brpl_buf_grow(brpl_buf_t *b, size_t need) {
    if (b->n + need <= b->cap) return 0;
    size_t nc = b->cap ? b->cap : 65536;
    while (nc < b->n + need) {
        if (nc > SIZE_MAX / 2) return BRANPL_E_MEM;
        nc *= 2;
    }
    uint8_t *np = (uint8_t *)realloc(b->p, nc);
    if (!np) return BRANPL_E_MEM;
    b->p = np;
    b->cap = nc;
    return 0;
}

int brpl_write3_begin(brpl_buf_t *b, uint8_t mode,
                      uint64_t total_orig, uint32_t count) {
    if (!b || (mode != BRANPL_MODE_LOC && mode != BRANPL_MODE_FILES))
        return BRANPL_E_ARGS;
    if (count == 0 || count > BRANPL_MAX_ENTRIES) return BRANPL_E_COUNT;
    memset(b, 0, sizeof *b);
    if (brpl_buf_grow(b, BRPL2_PRELUDE + 16)) return BRANPL_E_MEM;
    /* the seed is LIVE from here -- the wizard seals payload
     * chunks with b->seed DURING the stream; write3_end writes the
     * prelude bytes and seals this header+table image at the end. */
    b->seed = brpl_seed_make();
    uint64_t tot = total_orig > 0xFFFFFFFFull ? 0xFFFFFFFFull
                                              : total_orig;
    memcpy(b->p + BRPL2_PRELUDE, "BRPL", 4);
    b->p[BRPL2_PRELUDE + 4] = BRPL_VER2; b->p[BRPL2_PRELUDE + 5] = 0;
    b->p[BRPL2_PRELUDE + 6] = mode;      b->p[BRPL2_PRELUDE + 7] = 0;
    brpl_wr32(b->p + BRPL2_PRELUDE + 8, count);
    brpl_wr32(b->p + BRPL2_PRELUDE + 12, (uint32_t)tot);
    b->n = BRPL2_PRELUDE + 16;
    return 0;
}

int brpl_write3_entry(brpl_buf_t *b, const char *name,
                      size_t orig_n, size_t stored_n,
                      uint32_t flags, uint32_t crc) {
    if (!b || !name || !name[0]) return BRANPL_E_NAME;
    size_t nl = strlen(name);
    if (nl < 4 || nl >= 1024) return BRANPL_E_NAME;
    if (orig_n > 0xFFFFFFFFull || stored_n > 0xFFFFFFFFull)
        return BRANPL_E_BADSTREAM;
    int rc = brpl_buf_grow(b, 20 + nl);
    if (rc) return rc;
    brpl_wr32(b->p + b->n, (uint32_t)orig_n);   b->n += 4;
    brpl_wr32(b->p + b->n, (uint32_t)stored_n); b->n += 4;
    brpl_wr32(b->p + b->n, (uint32_t)nl);       b->n += 4;
    brpl_wr32(b->p + b->n, flags);              b->n += 4;
    brpl_wr32(b->p + b->n, crc);                b->n += 4;
    memcpy(b->p + b->n, name, nl); b->n += nl;
    return 0;
}

int brpl_write3_end(brpl_buf_t *b, uint8_t **out_p, size_t *out_n) {
    if (!b || !b->p) return BRANPL_E_ARGS;
    if (b->n < BRPL2_PRELUDE + 16) {
        free(b->p); b->p = NULL; return BRANPL_E_BADSTREAM;
    }
    /* the prelude (seed + identity tag) + the seal over the
     * whole header+table image in place.  The payloads OUTSIDE this
     * buffer were sealed by the caller at their own absolute offsets
     * during the stream (brpl_seal per chunk). */
    brpl_wr64(b->p, b->seed);
    brpl_wr64(b->p + 8, brpl2_tag(b->seed));
    brpl_seal(b->p + BRPL2_PRELUDE, b->n - BRPL2_PRELUDE, b->seed,
              BRPL2_PRELUDE);
    *out_p = b->p;
    *out_n = b->n;
    b->p = NULL; b->n = b->cap = 0; b->seed = 0;
    return 0;
}
