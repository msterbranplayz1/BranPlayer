/* av1_env.h -- one-shot libc getenv() cache.
 *
 * WHY: ship hot paths carry debug-gated knobs as `if (getenv("X"))`
 * guards -- 65+ such sites sit inside per-block / per-TU functions
 * (coeffs, transform_block, reconstruct, decode_block, find_mv_stack,
 * predict_intra, LF walkers). On glibc a getenv is ~0.03us; on
 * PE/UCRT it is a linear scan of the (wide-char) environment block
 * under the CRT lock -- 0.7-3us each, and the LOCK serializes the
 * foundry lanes / LF workers / tile pool threads that hammer it
 * concurrently. At ~25-76k symbols per 4K frame that is real decode
 *
 * WHAT: a tiny name->value snapshot cache. First read of a name
 * stores the pointer (environment strings live for the whole process,
 * so caching the pointer is safe). Later reads are an L1-resident
 * strcmp sweep -- no lock, no env-block walk.
 *
 * RUNTIME KNOB TOGGLES: the player's debug menu mutates the process
 * environment with _putenv_s() (BRAN_RECONTASKS, BRAN_FF_SPLIT, ...).
 * av1_env_reset() drops the snapshot; the next read re-fetches, so
 * toggled knobs take effect exactly as before. player_win32.c calls
 * the reset right after every _putenv_s site.
 *
 * Thread safety: slots are published with an acquire-release fetch_add
 * on the count; readers load the count relaxed and only touch slots
 * below it. Duplicate inserts (two threads racing the same name) are
 * harmless -- both slots hold the same valid pointer.
 *
 * Not derived from anywhere: plain POSIX getenv + atomics. */
#ifndef AV1_ENV_H
#define AV1_ENV_H

#include <stdlib.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

const char *av1_env(const char *name);
void av1_env_reset(void);

#ifdef __cplusplus
}
#endif
#endif
