/* ============================================================================
 *  opusdec.h -- the BranOpus decoder public interface (RFC 6716).
 *
 *  Implemented from the RFC 6716 normative text (see opusdec.c for the
 *  full provenance statement and the [REFDATA] exceptions).  Produces
 *  interleaved 48 kHz int16 PCM and follows the aacdec ring-buffer
 *  contract (persistent output, 4-slot depth).
 * ==========================================================================*/
#ifndef Z_OPUSDEC_H
#define Z_OPUSDEC_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct opusdec_t opusdec_t;

typedef struct {
    int16_t *samples;     /* interleaved PCM samples (decoder-owned ring)  */
    int sample_count;     /* samples per channel                           */
    int channels;
    int sample_rate;      /* always 48000 (Opus output domain)            */
    /* 1 = the samples buffer is DECODER-OWNED (a 4-deep ring inside
     * opusdec_t) -- do NOT free it; it stays valid until 4 more
     * decode_frame calls rotate the ring.  0 = caller-owned. */
    int persistent;
} opus_pcm_t;

/* Samples (at 48 kHz) produced by one frame of `config` (TOC config 0-31) */
int opusdec_config_samples(int config);

/* Samples in a full packet (all frames), or -1 if the packet is invalid */
int opusdec_packet_samples(const uint8_t *pkt, size_t len);

/* Create a decoder from an Ogg OpusHead packet (family 0, 1-2 ch).
 * Returns NULL if the head is malformed. */
opusdec_t *opusdec_create(const uint8_t *head, int head_size);

/* Decode one packet (already de-encapsulated from Ogg).  The pre-skip
 * and output gain from OpusHead are applied here.  Returns samples per
 * channel, or -1 (caller conceals).  out->samples stays valid until 4
 * more calls rotate the ring. */
int opusdec_decode_frame(opusdec_t *d, const uint8_t *pkt, size_t len,
                        opus_pcm_t *out);

void opusdec_destroy(opusdec_t *d);

/* ---- parallel engine ---------------------------------------------
 * Decodes a whole run of Ogg Opus audio packets with a per-packet worker
 * pool.  Output is byte-identical to feeding each packet through
 * opusdec_decode_frame (FNV-gated on the 30-fixture corpus); the engine
 * exists because a pure-CELT stream's packets are independent entropy
 * streams, so the expensive symbol decode + spectrum synthesis can run
 * concurrently with a tiny in-order stitch.  Streams that do not
 * qualify (SILK / hybrid / mixed-mode / malformed packets) are refused.
 *
 *   can_parallel: 1 if the whole run qualifies for the parallel engine.
 *   decode_all_par: decode packets pkts[0..n) (typically &of.pkts[2]).
 *     Each packet's PCM (post soft-clip / pre-skip trim / output gain,
 *     exactly like opusdec_decode_frame) is handed to sink() in order;
 *     sink returning nonzero stops the decode early.  Returns the total
 *     samples per channel delivered, or -1 (internal error) or -2 (the
 *     stream does not qualify -- caller falls back to the sequential
 *     path).  BRAN_OPUS_T overrides the worker count (default: number
 *     of logical cores, capped at 8). */
int opusdec_can_parallel(uint8_t **pkts, const int *lens, int n);
int64_t opusdec_decode_all_par(opusdec_t *d, uint8_t **pkts, const int *lens,
                               int n,
                               int (*sink)(void *ctx, const int16_t *samples,
                                           int per_ch),
                               void *ctx);

/* ---- mixed-mode auto driver --------------------------------------
 * Decode a whole Ogg Opus audio packet array (typically &of.pkts[2]) with
 * the parallel engine on MAXIMAL runs of well-formed pure-CELT packets
 * of >= 10 ms frames (>= 4 packets for 20 ms runs, >= 8 for 10 ms runs
 * with >= 3 workers) and the sequential decoder everywhere else -- so
 * SILK / hybrid / mixed-mode / tiny-frame streams get the engine on their
 * CELT runs instead of a whole-file refusal.  Entry/exit state is
 * marshalled through the live decoder state, so the output is
 * byte-identical to feeding every packet through opusdec_decode_frame
 * (gated on the corpus, including mid-run corrupt-packet resume).
 * The sink contract matches decode_all_par.  BRAN_OPUS_PAR=0 disables
 * the engine entirely; BRAN_OPUS_FORCE=1 bypasses the worker-count
 * policy (gating); BRAN_OPUS_RMIN10 sets the 10 ms run threshold. */
int64_t opusdec_decode_all_auto(opusdec_t *d, uint8_t **pkts, const int *lens,
                                 int n,
                                 int (*sink)(void *ctx, const int16_t *samples,
                                             int per_ch),
                                 void *ctx);

#ifdef __cplusplus
}
#endif
#endif
