#pragma once
#include <sys/types.h>
typedef ssize_t (*settings_read_cb)(void *arg, void *data, size_t len);
int settings_subsys_init(void);
#define SETTINGS_STATIC_HANDLER_DEFINE(n, tree, g, set, c, e) int (*host_settings_set)(const char *, size_t, settings_read_cb, void *) = set
