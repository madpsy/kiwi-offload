// Force-included on macOS only (build.rs): the GNU extensions ubersdr_wsprd's code uses that Apple's libc spells
// differently, so vendor/ stays exactly as upstream has it.
#pragma once
#ifdef __APPLE__
#include <math.h>
static inline void sincosf(float x, float* s, float* c) { __sincosf(x, s, c); }
static inline void sincos(double x, double* s, double* c) { __sincos(x, s, c); }
#endif
