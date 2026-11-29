/* tinytest.h - dependency-free test macros for host unit tests. */
#ifndef TINYTEST_H
#define TINYTEST_H

#include <stdio.h>

extern int tt_pass;
extern int tt_fail;

#define CHECK(cond) do { \
    if (cond) { tt_pass++; } \
    else { tt_fail++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); } \
} while (0)

#define CHECK_EQ(a, b) do { \
    long _a = (long)(a), _b = (long)(b); \
    if (_a == _b) { tt_pass++; } \
    else { tt_fail++; printf("FAIL %s:%d: %s == %s (%ld vs %ld)\n", \
                            __FILE__, __LINE__, #a, #b, _a, _b); } \
} while (0)

#endif
