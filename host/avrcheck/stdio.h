#pragma once
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif
int snprintf(char *, size_t, const char *, ...) __attribute__((format(printf, 3, 4)));
#ifdef __cplusplus
}
#endif
