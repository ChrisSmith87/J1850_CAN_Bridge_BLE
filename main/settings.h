/* Text settings kept in flash (NVS). */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif
void settings_init(void);
bool settings_load(const char *key, char *out, size_t n);
bool settings_save(const char *key, const char *text);
#ifdef __cplusplus
}
#endif
