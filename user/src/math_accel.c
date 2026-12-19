/**
 * @file    math_accel.c
 * @brief   CW32L012 CORDIC/EAU accelerated sin/cos/atan2/sqrt.
 *
 * CORDIC is used for sin/cos/atan2 (Q1.15, angle in units of pi), EAU for the
 * square root used by the flux/HFI magnitude calculation. Peripheral polls
 * are bounded; a timeout latches PWM off before returning a placeholder.
 */

#include "math_accel.h"
#include "board.h"
#include "cw32l012_cordic.h"
#include "cw32l012_eau.h"
#include <math.h>

#define PI_F             3.14159265359f
#define TWO_PI_F_        6.28318530718f
#define MATH_POLL_LIMIT  256u

static uint8_t s_cordic_failed;
static uint8_t s_eau_failed;

static inline int32_t q15_from_float(float v)
{
    if (v > 0.999969f)  v = 0.999969f;
    if (v < -1.0f)      v = -1.0f;
    return (int32_t)(v * 32768.0f);
}

static inline float q15_to_float(int32_t v)
{
    return (float)v / 32768.0f;
}

/* atan2 feeds only a signed Q15-normalized angle in [-pi, pi). */
static inline float wrap_2pi(float x)
{
    return (x < 0.0f) ? x + TWO_PI_F_ : x;
}

static inline float wrap_pi(float x)
{
    /* Common case is one electrical turn. Avoid unbounded subtraction
     * even if a finite but out-of-range input reaches this API. */
    if ((x >= 2.0f * TWO_PI_F_) || (x <= -2.0f * TWO_PI_F_))
    {
        x = fmodf(x, TWO_PI_F_);
    }
    if (x >= PI_F) x -= TWO_PI_F_;
    if (x >= PI_F) x -= TWO_PI_F_;
    if (x < -PI_F) x += TWO_PI_F_;
    if (x < -PI_F) x += TWO_PI_F_;
    return x;
}

static int cordic_wait(uint32_t mask, uint32_t expected)
{
    uint32_t remaining = MATH_POLL_LIMIT;

    if (s_cordic_failed)
    {
        return 0;
    }
    while ((CW_CORDIC->CSR & mask) != expected)
    {
        if (--remaining == 0u)
        {
            board_pwm_trip(BOARD_PWM_TRIP_CORDIC);
            s_cordic_failed = 1u;
            return 0;
        }
    }
    return 1;
}

volatile float g_math_sin;
volatile float g_math_cos;
volatile float g_math_atan2;
volatile float g_math_sqrt;

void math_init(void)
{
    cordic_init_t init = {
        .func    = CORDIC_FUNC_SIN,
        .scale   = 0,
        .format  = CORDIC_FORMAT_Q1_15,
        .iter    = CORDIC_ITER_20,
        .comp    = 1,
        .ie      = 0,
        .dmaeoc  = 0,
        .dmaidle = 0
    };

    CORDIC_Init(&init);
    EAU_Init();

    /* One-shot self test, visible over SWD. Expected: 0.5, 0.866, 0.524,
     * 1.414. */
    {
        float s, c;
        math_sincos(PI_F / 6.0f, &s, &c);
        g_math_sin = s;
        g_math_cos = c;
    }
    g_math_atan2 = math_atan2(0.5f, 0.8660254f);
    g_math_sqrt = math_sqrt(2.0f);
}

void math_sincos(float angle_rad, float *s, float *c)
{
    int32_t z;

    *s = 0.0f;
    *c = 0.0f;
    if (!isfinite(angle_rad))
    {
        board_pwm_trip(BOARD_PWM_TRIP_CORDIC);
        return;
    }
    if (!cordic_wait(CORDIC_CSR_BUSY_Msk, 0u))
    {
        return;
    }
    z = q15_from_float(wrap_pi(angle_rad) / PI_F);

    /* CORDIC sin/cos produce both results: X = cos(z), Y = sin(z),
     * with z in units of pi and Q1.15 format. */
    CORDIC_SetFunction(CORDIC_FUNC_SIN);
    CW_CORDIC->Z = z;
    if (!cordic_wait(CORDIC_CSR_BUSY_Msk | CORDIC_CSR_EOC_Msk, CORDIC_CSR_EOC_Msk))
    {
        return;
    }

    *c = q15_to_float((int16_t)(CW_CORDIC->X & 0xFFFFu));
    *s = q15_to_float((int16_t)(CW_CORDIC->Y & 0xFFFFu));
}

void math_sincos_q15(float angle_rad, int32_t *s, int32_t *c)
{
    int32_t z;

    *s = 0;
    *c = 0;
    if (!isfinite(angle_rad))
    {
        board_pwm_trip(BOARD_PWM_TRIP_CORDIC);
        return;
    }
    if (!cordic_wait(CORDIC_CSR_BUSY_Msk, 0u))
    {
        return;
    }
    z = (int32_t)(wrap_pi(angle_rad) * (32768.0f / PI_F));

    CORDIC_SetFunction(CORDIC_FUNC_SIN);
    CW_CORDIC->Z = z;
    if (!cordic_wait(CORDIC_CSR_BUSY_Msk | CORDIC_CSR_EOC_Msk, CORDIC_CSR_EOC_Msk))
    {
        return;
    }

    *c = (int32_t)(int16_t)(CW_CORDIC->X & 0xFFFFu);
    *s = (int32_t)(int16_t)(CW_CORDIC->Y & 0xFFFFu);
}

float math_atan2(float y, float x)
{
    float scale, ang;
    int32_t xq, yq, z;
    float ax = fabsf(x);
    float ay = fabsf(y);

    if (!isfinite(ax) || !isfinite(ay))
    {
        board_pwm_trip(BOARD_PWM_TRIP_CORDIC);
        return 0.0f;
    }
    scale = (ax > ay) ? ax : ay;
    if (scale < 1.0e-9f || !cordic_wait(CORDIC_CSR_BUSY_Msk, 0u))
    {
        return 0.0f;
    }

    xq = q15_from_float(x / scale);
    yq = q15_from_float(y / scale);

    CORDIC_SetFunction(CORDIC_FUNC_ATAN2);
    CW_CORDIC->X = xq;
    CW_CORDIC->Y = yq;
    if (!cordic_wait(CORDIC_CSR_BUSY_Msk | CORDIC_CSR_EOC_Msk, CORDIC_CSR_EOC_Msk))
    {
        return 0.0f;
    }
    z = (int16_t)(CW_CORDIC->Z & 0xFFFFu);

    ang = q15_to_float(z) * PI_F;   /* units of pi -> rad */
    return wrap_2pi(ang);
}

float math_sqrt(float x)
{
    uint32_t v, q, remaining = MATH_POLL_LIMIT;

    /* The Q20 conversion must fit in uint32_t. */
    if (!isfinite(x) || x >= 4096.0f)
    {
        board_pwm_trip(BOARD_PWM_TRIP_EAU);
        return 0.0f;
    }
    if (s_eau_failed || x <= 0.0f)
    {
        return 0.0f;
    }

    /* EAU works on integers; scale by 2^20 and divide by 2^10 afterwards. */
    v = (uint32_t)(x * 1048576.0f + 0.5f);
    if (v == 0u)
    {
        return 0.0f;
    }

    if ((CW_EAU->CSR & EAU_CSR_BUSY_Msk) != 0u)
    {
        /* This firmware has one EAU owner. There should never be an
         * operation in flight when that owner requests a new one. */
        board_pwm_trip(BOARD_PWM_TRIP_EAU);
        s_eau_failed = 1u;
        return 0.0f;
    }
    EAU_SetMode(EAU_MODE_SQRT);
    EAU_StartOperation(v, 0u);
    while ((CW_EAU->CSR & EAU_CSR_BUSY_Msk) != 0u)
    {
        if (--remaining == 0u)
        {
            board_pwm_trip(BOARD_PWM_TRIP_EAU);
            s_eau_failed = 1u;
            return 0.0f;
        }
    }
    q = EAU_GetQuotient();

    return (float)q / 1024.0f;
}

float math_hypot(float x, float y)
{
    float ax = fabsf(x);
    float ay = fabsf(y);
    float scale = (ax > ay) ? ax : ay;
    float nx, ny;

    if (scale < 1.0e-12f)
    {
        return 0.0f;
    }

    nx = x / scale;
    ny = y / scale;
    return math_sqrt(nx * nx + ny * ny) * scale;
}
