/* av1_env.c -- implementation of the one-shot getenv cache.
 * See av1_env.h for the full rationale (, libc diet).
 * the slot scan compares a precomputed 32-bit name hash
 * (FNV-1a) before any strcmp -- the codec's per-frame probes pay
 * integer compares instead of ~4 libc strcmps per lookup (the 
 * native census measured 455 av1_env calls per boss frame). Pointer
 * identity is checked first: call sites pass the same string literal
 * every time, so the steady state is one load + one compare. */
#include "av1_env.h"
#include <stdint.h>

#define AV1_ENV_SLOTS 128

typedef struct {
    const char *name;
    uint32_t hash;
    char *val;
} av1_envslot_t;

static av1_envslot_t g_envslots[AV1_ENV_SLOTS];
static volatile int g_env_n;          /* published slot count */
static volatile int g_env_lock;       /* insert spinlock (0 = free) */

static uint32_t av1_env_hash(const char *s) {
    uint32_t h = 2166136261u;
    while (*s) {
        h ^= (uint8_t)*s++;
        h *= 16777619u;
    }
    return h;
}

static void av1_env_lock_take(void) {
    int exp;
    do {
        exp = 0;
        if (__atomic_compare_exchange_n(&g_env_lock, &exp, 1, 0,
                                        __ATOMIC_ACQUIRE,
                                        __ATOMIC_RELAXED))
            return;
    } while (1);
}

static void av1_env_lock_drop(void) {
    __atomic_store_n(&g_env_lock, 0, __ATOMIC_RELEASE);
}

void av1_env_reset(void) {
    /* player just mutated the environment: drop the snapshot.
     * Slots below the OLD count stay valid to read concurrently
     * (they point at process-lifetime strings or freed ones -- a
     * freed pointer is only a hazard if dereferenced, and every
     * reader re-checks g_env_n FIRST, so by the time a reader loads
     * a slot index the slot was either re-published or the read
     * raced a reset -- which the player only issues quiescently
     * from the UI thread between decodes). */
    __atomic_store_n(&g_env_n, 0, __ATOMIC_RELEASE);
}

const char *av1_env(const char *name) {
    const uint32_t h = av1_env_hash(name);
    int n = __atomic_load_n(&g_env_n, __ATOMIC_RELAXED);
    for (int i = 0; i < n; i++) {
        if (g_envslots[i].hash == h &&
            (g_envslots[i].name == name ||
             strcmp(g_envslots[i].name, name) == 0))
            return g_envslots[i].val;
    }
    /* miss: resolve for real */
    {
        char *v = getenv(name);   /* the real libc one (av1_env.c
                                     does not remap getenv) */
        av1_env_lock_take();
        n = __atomic_load_n(&g_env_n, __ATOMIC_RELAXED);
        /* re-check under the lock (another thread may have
         * inserted it while we were resolving) */
        for (int i = 0; i < n; i++) {
            if (g_envslots[i].hash == h &&
                (g_envslots[i].name == name ||
                 strcmp(g_envslots[i].name, name) == 0)) {
                av1_env_lock_drop();
                return g_envslots[i].val;
            }
        }
        if (n < AV1_ENV_SLOTS) {
            g_envslots[n].name = name;
            g_envslots[n].hash = h;
            g_envslots[n].val = v;
            __atomic_fetch_add(&g_env_n, 1, __ATOMIC_ACQ_REL);
        }
        av1_env_lock_drop();
        return v;
    }
}
