#pragma once
#include <zephyr/kernel.h>
struct zbus_channel { void *msg; size_t size; };
#define Z_D1(a) extern const struct zbus_channel a;
#define Z_D2(a, ...) Z_D1(a) Z_D1(__VA_ARGS__)
#define Z_D3(a, ...) Z_D1(a) Z_D2(__VA_ARGS__)
#define Z_D4(a, ...) Z_D1(a) Z_D3(__VA_ARGS__)
#define Z_D5(a, ...) Z_D1(a) Z_D4(__VA_ARGS__)
#define Z_D6(a, ...) Z_D1(a) Z_D5(__VA_ARGS__)
#define Z_D7(a, ...) Z_D1(a) Z_D6(__VA_ARGS__)
#define Z_N(a, b, c, d, e, f, g, n, ...) n
#define ZBUS_CHAN_DECLARE(...) Z_N(__VA_ARGS__, Z_D7, Z_D6, Z_D5, Z_D4, Z_D3, Z_D2, Z_D1)(__VA_ARGS__) _Static_assert(1, "")
static inline int zbus_chan_read(const struct zbus_channel *c, void *m, int t) { (void)t; memcpy(m, c->msg, c->size); return 0; }
static inline int zbus_chan_pub(const struct zbus_channel *c, const void *m, int t) { (void)t; memcpy(c->msg, m, c->size); return 0; }
