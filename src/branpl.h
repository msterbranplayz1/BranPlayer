/* branpl.h -- the.branpl container (BranPlayer Playlist)
 * the public surface of branpl.c. Host-compilable (no windows.h):
 * the player includes this, the host test rig builds branpl.c standalone.
 * FORMAT v2 -- THE SEALED CONTAINER (see
 * branpl.c's header block for the on-disk layout). */
#ifndef BRANPL_H
#define BRANPL_H

#include <stddef.h>
#include <stdint.h>

/*
 * order: "remove the 1gb limit for files").  A single entry may span
 * up to 4 GiB-1 (the u32 size fields), a whole session up to 16 GiB-1
 * of ORIGINAL bytes (the u32 TOTAL field saturates there); beyond
 * 4 GiB in ONE file the writer refuses with the honest message --
 * that is the format's real ceiling, not an arbitrary safety cap. */
#define BRANPL_MAX          (16u * 1024u * 1024u * 1024u - 1u)
#define BRANPL_MAX_ENTRIES  4096
#define BRANPL_NPOS         0xFFFFFFFFu

/* header mode byte */
#define BRANPL_MODE_LOC     1      /* Location Embedded */
#define BRANPL_MODE_FILES   2      /* Files Embedded */

/* format versions (the INNER image's u16 version field; the v2
 * wrapper is detected by its 16-byte seal prelude, never a magic) */
#define BRPL_VER1           1      
#define BRPL_VER2           2      /* sealed */

/* the v2 seal prelude -- seed (u64) + identity tag (u64) --
 * before the sealed inner image.  No plaintext magic anywhere. */
#define BRPL2_PRELUDE       16u

/* entry flags */
#define BRANPL_F_LZ         0x1u   /* payload is a BranLZ stream */

/* error codes (negative; 0 == OK) */
#define BRANPL_OK            0
#define BRANPL_E_ARGS       -1
#define BRANPL_E_MEM        -2
#define BRANPL_E_MAGIC      -3
#define BRANPL_E_VERSION    -4
#define BRANPL_E_MODE       -5
#define BRANPL_E_COUNT      -6
#define BRANPL_E_NAME       -7
#define BRANPL_E_TRUNC      -8
#define BRANPL_E_FLAGS      -9
#define BRANPL_E_BADSTREAM  -10
#define BRANPL_E_CRC        -11
#define BRANPL_E_IO         -12

/* ---- writer input: one file's description --------------------------------
 * name: Files mode = the FILE NAME (no directory, UTF-8);
 *       Location mode = the FULL PATH (UTF-8).
 * orig/orig_n: the file's bytes (Files mode; NULL/0 in Location mode,
 *       or present purely for the CRC when the file existed -- the
 *       writer CRCs orig bytes when orig_n > 0, else CRC 0). */
typedef struct {
    const char     *name;
    const uint8_t  *orig;
    size_t          orig_n;
} brpl_ent_t;

/* ---- the STREAMED writer ----------------------------
 * The 1 GiB cap is gone, so brpl_write_impl (which held EVERY payload
 * in memory at once) is no longer safe for large sessions.  The new
 * pack/write3 pair streams: pack ONE entry (compress + CRC), append it
 * to a caller-owned growable buffer, free the source -- the wizard's
 * peak memory becomes ONE file + the compressed output, not the whole
 * session.  brpl_write/brpl_write2 stay (host tests, Location mode).
 *
 * brpl_pack_one: returns a malloc'd payload for orig_n bytes (BranLZ
 * when it shrinks, else a RAW copy), or NULL.  The stored, flags_out
 * and crc_out pointers receive the entry's table fields. */
uint8_t *brpl_pack_one(const uint8_t *orig, size_t orig_n,
                       size_t *stored, uint32_t *flags_out,
                       uint32_t *crc_out);

/* brpl_buf_t: a growable byte buffer (the streamed writer's output).
 * `seed` is the file's seal seed -- write3_begin draws it,
 * the wizard seals payload chunks with it DURING the stream, and
 * write3_end writes the prelude + seals the header/table image. */
typedef struct {
    uint8_t *p;
    size_t   n, cap;
    uint64_t seed;
} brpl_buf_t;

/* open a streamed write ( writes the seal prelude's SPACE +
 * the inner header at buffer offset BRPL2_PRELUDE; the prelude's
 * bytes themselves are filled by write3_end -- the seed is live in
 * b->seed from this call on so the wizard can seal payload chunks
 * during the stream; total_orig is the ORIGINAL-bytes grand total,
 * saturating at 0xFFFFFFFF).  Returns 0 on success, a negative
 * BRANPL_E_* on error. */
int brpl_write3_begin(brpl_buf_t *b, uint8_t mode,
                      uint64_t total_orig, uint32_t count);

/* append ONE entry's header row to the table.  The format's table is
 * FRONT-LOADED (every header contiguous, then every payload), so the
 * payload itself does NOT ride this call: the caller streams payloads
 * to the destination file (after a zeroed placeholder of the table
 * size) and rewrites the final image from write3_end at the end.
 * Returns 0 or BRANPL_E_*. */
int brpl_write3_entry(brpl_buf_t *b, const char *name,
                      size_t orig_n, size_t stored_n,
                      uint32_t flags, uint32_t crc);

/* finish: out_p/out_n receive the COMPLETE prelude + sealed
 * header+table image (the caller frees with free()); its size
 * equals the placeholder the caller reserved (BRPL2_PRELUDE + 16 +
 * sum of 20+name_len).  Returns 0 or BRANPL_E_*. */
int brpl_write3_end(brpl_buf_t *b, uint8_t **out_p, size_t *out_n);

/* ---- reader output: zero-copy view into the image ------------------------ */
typedef struct {
    const char     *name;         /* NUL-terminated COPY (caller frees) */
    uint32_t        name_len;
    uint32_t        orig_size;    /* original file size */
    uint32_t        flags;        /* BRANPL_F_LZ */
    uint32_t        crc32;        /* of the ORIGINAL bytes */
    const uint8_t  *payload;      /* span into the image */
    uint32_t        payload_size;
} brpl_ent_hdr_t;

typedef struct {
    uint8_t         mode;         /* BRANPL_MODE_LOC / _FILES */
    uint32_t        count;
    brpl_ent_hdr_t *ents;         /* calloc'd array (brpl_close frees) */
    /* the seal state. v1 files keep the
     * legacy zero-copy semantics (sealed == 0, spans point into
     * the caller's plaintext image).  v2 files: `img` is the
     * caller's SEALED image (payload spans point into it and are
     * sealed at rest); `seed` regenerates the keystream; `tbl` is
     * the UNSEALED header+table scratch the names point into
     * (brpl_close frees it).  brpl_extract / the VFS unseal spans
     * per entry -- never the whole image. */
    const uint8_t  *img;
    uint8_t         sealed;       /* 0 = v1 plaintext, 1 = v2 sealed */
    uint64_t        seed;
    uint8_t        *tbl;
} brpl_file_t;

/* ---- API ------------------------------------------------------------------ */
/* classify an image WITHOUT parsing it: 0 = not ours, 1 = v1
 * (plaintext magic), 2 = v2 (seal prelude with a valid tag). */
int brpl_probe(const uint8_t *img, size_t n);

/* the seal primitives. abs_off is the span's ABSOLUTE offset
 * in the .branpl file (the keystream is position-keyed); the caller
 * owns the buffers.  seal == unseal (the transform is XOR). */
uint64_t brpl_seed_make(void);
void brpl_seal(uint8_t *p, size_t n, uint64_t seed, uint64_t abs_off);
void brpl_unseal(uint8_t *dst, const uint8_t *src, size_t n,
                 uint64_t seed, uint64_t abs_off);

uint32_t brpl_crc32(const uint8_t *p, size_t n);
/* streamed CRC (the wizard's Location mode
 * computes entry CRCs through a fixed window, never a whole file):
 * state = begin(); state = update(state, chunk, n) per chunk;
 * crc = end(state). */
uint32_t brpl_crc32_begin(void);
uint32_t brpl_crc32_update(uint32_t state, const uint8_t *p, size_t n);
uint32_t brpl_crc32_end(uint32_t state);

size_t brpl_lz_bound(size_t n);
size_t brpl_lz_compress(const uint8_t *in, size_t n,
                        uint8_t *out, size_t cap);
int     brpl_lz_decompress(const uint8_t *in, size_t in_n,
                           uint8_t *out, size_t out_cap, size_t *out_n);
/* pack one buffer: returns a malloc'd payload (caller frees), sets
 * *stored and *flags (raw fallback when the codec does not shrink) */
uint8_t *brpl_lz_pack(const uint8_t *in, size_t n, size_t *stored,
                      uint32_t *flags_out);

/* progress may be NULL; return nonzero from `cancel` (may be NULL) to
 * abort the write between entries (the partial image is freed, NULL
 * returned). */
uint8_t *brpl_write(const brpl_ent_t *ents, uint32_t count, uint8_t mode,
                    size_t *out_size,
                    void (*progress)(uint32_t, uint32_t, const char *,
                                     void *),
                    void *ud);
uint8_t *brpl_write2(const brpl_ent_t *ents, uint32_t count, uint8_t mode,
                     size_t *out_size,
                     void (*progress)(uint32_t, uint32_t, const char *,
                                      void *),
                     int (*cancel)(void *),
                     void *ud);
int   brpl_open(const uint8_t *img, size_t n, brpl_file_t *out);
void  brpl_close(brpl_file_t *f);
int   brpl_extract(const brpl_file_t *f, uint32_t idx,
                   uint8_t **obuf, size_t *olen);

#endif /* BRANPL_H */
