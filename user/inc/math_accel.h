/**
 * @file    math_accel.h
 * @brief   CORDIC/EAU accelerated math for the FOC ISR.
 */
#ifndef __MATH_ACCEL_H
#define __MATH_ACCEL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Hardware waits are bounded. On fault, trip the bridge (see board.h)
 * before returning a finite placeholder; callers must not use it to re-arm. */
void  math_init(void);
void  math_sincos(float angle_rad, float *s, float *c);
/* Same, but returns signed Q1.15 sin/cos directly from the CORDIC result
 * registers (no soft-float conversions) for the integer control path. */
void  math_sincos_q15(float angle_rad, int32_t *s_q15, int32_t *c_q15);
float math_atan2(float y, float x);      /* returns [0, 2*pi) */
float math_sqrt(float x);
float math_hypot(float x, float y);

#ifdef __cplusplus
}
#endif

#endif /* __MATH_ACCEL_H */
