/* Host stand-ins for the few Zephyr calls the tested files use. */
#pragma once
#define FUNC_NORETURN _Noreturn
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <sys/types.h>
typedef int k_timeout_t;
#define K_MSEC(x) (x)
#define K_NO_WAIT 0
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define BUILD_ASSERT(c, m) _Static_assert(c, m)
#define ARG_UNUSED(x) (void)(x)
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define Z1_1 0,
#define Z_SEL(a, b, ...) b
#define Z_EN3(x) Z_SEL(x 1, 0, 0)
#define Z_EN2(v) Z_EN3(Z1_##v)
#define IS_ENABLED(x) Z_EN2(x)
extern uint32_t host_now_ms;
static inline uint32_t k_uptime_get_32(void) { return host_now_ms; }
static inline int64_t k_uptime_ticks(void) { return host_now_ms; }
#define k_ms_to_ticks_ceil64(x) ((int64_t)(x))
struct k_spinlock { int x; };
typedef int k_spinlock_key_t;
static inline int k_spin_lock(struct k_spinlock *l) { (void)l; return 0; }
static inline void k_spin_unlock(struct k_spinlock *l, int k) { (void)l; (void)k; }
typedef long atomic_t;
#define ATOMIC_INIT(x) (x)
#define atomic_get(p) (*(p))
#define atomic_set(p, v) (*(p) = (v))
