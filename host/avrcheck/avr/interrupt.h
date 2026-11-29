#pragma once
#include <stdint.h>
#define ISR(v) extern "C" void v(void) __attribute__((used)); void v(void)
void cli(void);
void sei(void);
