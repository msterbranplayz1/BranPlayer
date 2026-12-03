/* ============================================================================
 *  ogg_demux.c -- minimal clean-room Ogg container reader (RFC 3533).
 *
 *  Pages: "OggS", version 0, header type flags, granule, serial, sequence,
 *  CRC (not verified -- a transport-layer concern), lacing count, lacing
 *  bytes.  Packets span pages via continued segments.  We accumulate all
 *  packets of the FIRST logical stream in order; pages of any other
 *  serial are skipped, and a second begin-of-stream page stops the parse
 *  (a chained file contributes only its first song).
 * ==========================================================================*/
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ogg_demux.h"

static int add_pkt(ogg_file_t *of, const uint8_t *p, size_t len)
{
    if (of->npkts == of->alloc_pkts) {
        int n = of->alloc_pkts ? of->alloc_pkts * 2 : 64;
        uint8_t **np = (uint8_t **)realloc(of->pkts, sizeof(*np) * (size_t)n);
        int *nl;
        if (!np) return -1;
        of->pkts = np;
        nl = (int *)realloc(of->lens, sizeof(*nl) * (size_t)n);
        if (!nl) return -1;
        of->lens = nl;
        of->alloc_pkts = n;
    }
    of->pkts[of->npkts] = (uint8_t *)p;
    of->lens[of->npkts] = (int)len;
    of->npkts++;
    return 0;
}

int ogg_parse(const uint8_t *data, size_t size, ogg_file_t *of)
{
    size_t pos = 0;
    uint8_t *seg_data = NULL;
    size_t seg_alloc = 0, seg_len = 0;
    int seg_pending = 0;      /* a packet is mid-accumulation  */
    uint32_t serial0 = 0;     /* serial of the first stream    */
    int have_serial = 0;
    int done = 0;             /* hit a chained second stream   */

    memset(of, 0, sizeof *of);
    of->last_granule = -1;

    while (pos + 27 <= size && !done) {
        int nsegs, i, psize;
        uint32_t serial;
        int64_t gran;
        int htype;

        if (memcmp(data + pos, "OggS", 4) != 0) {
            free(seg_data); ogg_free(of); return -1;
        }
        nsegs = data[pos + 26];
        if (pos + 27 + (size_t)nsegs > size) {
            free(seg_data); ogg_free(of); return -1;
        }
        htype = data[pos + 5];
        serial = (uint32_t)data[pos + 14] | ((uint32_t)data[pos + 15] << 8) |
                 ((uint32_t)data[pos + 16] << 16) | ((uint32_t)data[pos + 17] << 24);
        gran = (int64_t)((uint64_t)data[pos + 6] |
                         ((uint64_t)data[pos + 7] << 8) |
                         ((uint64_t)data[pos + 8] << 16) |
                         ((uint64_t)data[pos + 9] << 24) |
                         ((uint64_t)data[pos + 10] << 32) |
                         ((uint64_t)data[pos + 11] << 40) |
                         ((uint64_t)data[pos + 12] << 48) |
                         ((uint64_t)data[pos + 13] << 56));

        if (!have_serial) {
            /* the first page defines the stream we decode */
            serial0 = serial;
            have_serial = 1;
        } else if (serial != serial0) {
            if (htype & 0x02) {   /* BOS: a chained second stream begins */
                done = 1;
                break;
            }
            /* multiplexed foreign page: skip it wholesale */
            {
                int psz = 0;
                for (i = 0; i < nsegs; i++) psz += data[pos + 27 + i];
                if (pos + 27 + (size_t)nsegs + (size_t)psz > size) {
                    free(seg_data); break;
                }
                pos += 27 + (size_t)nsegs + (size_t)psz;
                continue;
            }
        }

        /* total payload size of this page */
        psize = 0;
        for (i = 0; i < nsegs; i++) psize += data[pos + 27 + i];

        for (i = 0; i < nsegs; i++) {
            int l = data[pos + 27 + i];
            if (seg_len + (size_t)l > seg_alloc) {
                size_t na = (seg_len + (size_t)l) * 2 + 256;
                uint8_t *nd = (uint8_t *)realloc(seg_data, na);
                if (!nd) { free(seg_data); ogg_free(of); return -1; }
                seg_data = nd;
                seg_alloc = na;
            }
            /* the payload for this segment starts at pos+27+nsegs offset by
             * the sum of previous segments */
            {
                int off = 0, j;
                for (j = 0; j < i; j++) off += data[pos + 27 + j];
                if (pos + 27 + (size_t)nsegs + (size_t)off + (size_t)l > size) {
                    free(seg_data); ogg_free(of); return -1;
                }
                memcpy(seg_data + seg_len,
                       data + pos + 27 + nsegs + (size_t)off, (size_t)l);
            }
            seg_len += (size_t)l;
            if (l < 255) {
                /* segment terminates a packet: hand out a fresh copy */
                uint8_t *own = (uint8_t *)malloc(seg_len ? seg_len : 1);
                if (!own) { free(seg_data); ogg_free(of); return -1; }
                if (seg_len) memcpy(own, seg_data, seg_len);
                if (add_pkt(of, own, seg_len) != 0) {
                    free(own);
                    free(seg_data); ogg_free(of); return -1;
                }
                seg_len = 0;
                seg_pending = 0;
            } else {
                seg_pending = 1;
            }
        }

        /* pages that complete at least one packet carry the stream's
         * sample frontier in granulepos (RFC 3533 6); the LAST such page
         * (normally EOS) fixes the total, pre-skip included */
        if (gran >= 0 && nsegs > 0)
            of->last_granule = gran;

        pos += 27 + (size_t)nsegs + (size_t)psize;
    }
    if (seg_pending) { /* truncated final packet: drop it (RFC 3533 6) */ }
    (void)seg_pending;
    free(seg_data);
    return of->npkts >= 2 ? 0 : -1;
}

int ogg_load(const char *path, ogg_file_t *of)
{
    FILE *f;
    long sz;
    uint8_t *data;

    f = fopen(path, "rb");
    if (!f) return -1;
    if (fseek(f, 0, SEEK_END) != 0 || (sz = ftell(f)) < 0 ||
        fseek(f, 0, SEEK_SET) != 0) { fclose(f); return -1; }
    data = (uint8_t *)malloc((size_t)sz ? (size_t)sz : 1);
    if (!data) { fclose(f); return -1; }
    if (sz > 0 && fread(data, 1, (size_t)sz, f) != (size_t)sz) {
        fclose(f); free(data); return -1;
    }
    fclose(f);

    if (ogg_parse(data, (size_t)sz, of) != 0) {
        free(data);
        return -1;
    }
    of->data = data;          /* ogg_free releases it (owned) */
    of->size = (size_t)sz;
    of->owns_data = 1;
    return 0;
}

void ogg_free(ogg_file_t *of)
{
    int i;
    if (of->pkts) {
        for (i = 0; i < of->npkts; i++) free(of->pkts[i]);
        free(of->pkts);
    }
    free(of->lens);
    if (of->owns_data) free(of->data);
    memset(of, 0, sizeof *of);
}
