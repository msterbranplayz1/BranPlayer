/* ============================================================================
 *  ogg_demux.h -- minimal clean-room Ogg container reader (RFC 3533).
 *  Extracts the first logical stream's packets (OpusHead, OpusTags, audio)
 *  and captures the last page's granulepos for end-trim (RFC 7845).
 * ==========================================================================*/
#ifndef Z_OGG_DEMUX_H
#define Z_OGG_DEMUX_H

#include <stdint.h>
#include <stddef.h>

typedef struct {
    uint8_t *data;        /* whole file (owned only via ogg_load)         */
    size_t size;
    uint8_t **pkts;       /* packet copies (always owned by ogg_file_t)   */
    int *lens;
    int npkts;
    int alloc_pkts;
    int owns_data;        /* 1 = ogg_free frees ->data (ogg_load path)     */
    int64_t last_granule; /* final page's granulepos of the first stream
                           * (-1 = unknown / no page carried one).  In the
                           * Ogg Opus mapping this counts samples from the
                           * START OF THE PRE-SKIP region (RFC 7845 4.2),
                           * so play duration = last_granule - pre_skip.  */
} ogg_file_t;

/* Parse from memory.  `data` is BORROWED (must stay alive until ogg_free
 * frees the packet copies -- the copies themselves are independent, so
 * `data` may be released right after this call returns).  Returns 0 and
 * fills of->pkts[0..npkts) with every packet of the FIRST logical stream
 * in stream order (packet 0 = OpusHead, 1 = OpusTags, 2+ = audio).
 * Pages of other serials are skipped; a second BOS page ends the parse
 * (chained stream: only the first song is taken).  Returns -1 on framing
 * error. */
int ogg_parse(const uint8_t *data, size_t size, ogg_file_t *of);

/* Load a file and parse it (ogg_parse on a buffer ogg_file_t owns). */
int ogg_load(const char *path, ogg_file_t *of);

void ogg_free(ogg_file_t *of);

#endif
