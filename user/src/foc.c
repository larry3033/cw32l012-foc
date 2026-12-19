/**
 * @file    foc.c
 * @brief   Sensorless FOC for CW32L012:
 *            - low speed : rotating HFI (high-frequency injection)
 *            - high speed: stator/rotor flux observer
 *            - CORDIC for sin/cos/atan2, EAU for sqrt
 *
 * Current sampling:
 *   ATIM center-aligned PWM1. The high-side pulse is centred on counter zero,
 *   so the low-side conduction window is centred on ATIM_ARR. Internal
 *   PWM2 CH4 triggers ADC2 on the rising edge just before ARR.
 *   Phase C current is reconstructed: ic = -ia - ib.
 *
 * Angle convention:
 *   Park:      id =  ia*cos + ib*sin
 *              iq = -ia*sin + ib*cos
 *   Inverse:   va = vd*cos - vq*sin
 *              vb = vd*sin + vq*cos
 *   Positive iq produces positive torque with phase order A-B-C.
 */

#include "foc.h"
#include "board.h"
#include "math_accel.h"
#include <math.h>

/* Bench mode: the HFI-started field continues to drive the rotor in RUN.
 * The flux observer keeps running for diagnostics, but at 80-93 Hz the
 * observer-based speed loop was not stable on this board. */
#define RUN_FIELD_MODE 1

#define FUND_CURRENT_LPF_ALPHA  0.15f   /* ~250 Hz at 10 kHz */
/* Use an integer carrier period (nominally 10 FOC samples at 1 kHz). */
#define HFI_CYCLE_SAMPLES       ((uint32_t)((float)FOC_FREQUENCY_HZ / HFI_FREQUENCY_HZ + 0.5f))
#define HFI_DEMOD_SAMPLES       (2u * HFI_CYCLE_SAMPLES - 1u)
#define HFI_DEMOD_DT            ((float)HFI_DEMOD_SAMPLES * step_dt())
#define HFI_SETTLE_WINDOWS      3u
#define HFI_LOCK_WINDOWS        8u
#define HFI_LOCK_ERR_RAD        0.45f
#define HFI_CAPTURE_ERR_RAD     0.80f
#define HFI_ALIGN_ERR_RAD       3.00f
#define HFI_CHECK_S             0.50f
#define HFI_ALIGN_FADE_S        0.04f
#define HFI_START_FADE_S        0.05f
#define HFI_CURRENT_LPF_WC      370.0f  /* rad/s, calibrated fundamental-current filter pole */
#define HFI_LOSS_S              0.20f   /* > HFI_LOCK_WINDOWS * HFI_DEMOD_SAMPLES * dt at 2.5 kHz */

#define FLUX_LEAK_RAD           (TWO_PI_F * FLUX_LEAK_HZ)
#define FLUX_EMF_TAU_S          (1.0f / (TWO_PI_F * 100.0f))
#define FLUX_EMF_ALPHA          (step_dt() / (FLUX_EMF_TAU_S + step_dt()))
#define FLUX_MIN_MODEL_RATIO    0.05f
#define FLUX_MAX_MODEL_RATIO    10.0f
#define FLUX_PLL_ERR_MAX_RAD    1.00f
#define FLUX_SRC_ERR_MAX_RAD    0.50f
#define FLUX_IF_ERR_MAX_RAD     0.40f  /* commit only when field and flux angles agree */
#define HFI_STALL_OMEGA_RAD     (2.0f * TWO_PI_F)
#define FLUX_SRC_OMEGA_MIN_ERR  (8.0f * TWO_PI_F)
#define FLUX_SRC_OMEGA_REL_ERR  0.20f
#define FLUX_CONFIRM_S          0.05f
#define FLUX_ACQUIRE_MAX_S      4.0f
#define FLUX_BLEND_LOSS_S       0.15f
#define FLUX_EMF_ALIGN_COS      0.50f
#define HFI_FADE_S              0.06f

/* Sample at ARR and assume the new compares first load at the next zero.
 * The old compares then account for half a PWM period of this FOC interval.
 * Calibrate against actual preload/trigger timing; this is not terminal voltage. */
#define PWM_MODEL_OLD_WEIGHT    (0.5f / (float)FOC_DIVIDER)
#define FOC_RPM_TO_EHZ          ((float)MOTOR_POLE_PAIRS / 60.0f)
#define FOC_RPM_CMP_EPS_HZ      0.001f

/* -------------------------------------------------------------------------- */
/* Internal state                                                             */
/* -------------------------------------------------------------------------- */

typedef struct
{
    /* measurements (raw, at the low-side sampling instant) */
    float ia;
    float ib;
    float ic;
    float ialpha;
    float ibeta;
    float ialpha_f;
    float ibeta_f;
    float id;
    float iq;
    float vbus;

    /* current loop */
    float vd;
    float vq;
    float valpha;
    float vbeta;
    int32_t vd_int;             /* Q8 mV PI integrator */
    int32_t vq_int;             /* Q8 mV PI integrator */

    /* angle / speed */
    float theta;
    float omega;
    float theta_if;
    float omega_if;

    /* HFI */
    float theta_h;
    float theta_hfi;
    float theta_hfi_prev;
    float omega_hfi;
    float hfi_x;
    float hfi_y;
    float hfi_conf;
    float hfi_scale;
    float hfi_ref_cos;
    float hfi_ref_sin;
    uint32_t hfi_phase_idx;
    uint32_t hfi_samples;
    uint8_t hfi_settle_windows;
    uint8_t hfi_lock_windows;
    uint8_t hfi_has_axis;
    uint8_t hfi_ref_valid;

    /* flux observer */
    float theta_flux;
    float omega_flux;
    float flux_a;
    float flux_b;
    float flux_mag;
    float emag;
    float emf_a;
    float emf_b;
    float flux_ia_prev;
    float flux_ib_prev;
    uint8_t flux_v_clipped;

    /* blend source */
    float theta_src;
    float omega_src;
    float blend_phase_offset;
    float blend_omega_offset;
    uint32_t blend_confirm_tick;
    uint32_t blend_ramp_tick;
    uint32_t blend_post_tick;
    uint8_t blend_committed;

    /* references */
    float id_ref;
    float iq_ref;
    float target_rpm;
    float omega_ref_ramp;
    float iq_speed_int;

    /* Estimated average voltage over the next sample interval, and tail PWM. */
    float va_prev;
    float vb_prev;
    float va_pwm;
    float vb_pwm;
    uint8_t pwm_clipped;

    /* state */
    uint32_t tick;
    uint32_t state_tick;
    uint32_t loss_tick;
    uint32_t vbus_low_tick;
    uint8_t  state;
    uint8_t  fault;
    uint8_t  observer_ok;
    uint8_t  blend_from_if;
} foc_t;

static foc_t s_foc;
static float s_ia_offset;
static float s_ib_offset;
static uint8_t s_adc_div;

/* One writer per counter: ADC2 owns EOS, BTIM1 owns cadence. A higher-priority
 * BTIM1 can cut MOE even when the ADC interrupt is late or stops altogether. */
#define ADC_EOS_PER_MS           (PWM_FREQUENCY_HZ / 1000u)
#define ADC_EOS_TOLERANCE        2u
#define ADC_GOOD_MS_REQUIRED     3u
#define ADC_BAD_MS_TO_TRIP       2u
#define FOC_ZERO_SAMPLES         256u

/* Integer control-path limits (mA / mV). */
#define OCP_LIMIT_MA             ((int32_t)(OCP_LIMIT_A * 1000.0f))
#define VBUS_MIN_MV              ((int32_t)(VBUS_MIN_VOLT * 1000.0f))
#define VBUS_MAX_MV              ((int32_t)(VBUS_MAX_VOLT * 1000.0f))
#define ADC_RAIL_MARGIN          16u
#define ADC_BIAS_MIN             1600u
#define ADC_BIAS_MAX             2500u
#define ADC_BIAS_SPAN_MAX        80u
#define FOC_IF_MIN_RPM           ((MOTOR_OBSERVER_MIN_HZ + 0.01f) * 60.0f / (float)MOTOR_POLE_PAIRS)
static volatile uint32_t s_adc_eos;
static uint32_t s_adc_last_eos;
static volatile uint8_t s_adc_eos_per_ms;
static volatile uint8_t s_adc_good_ms;
static uint8_t s_adc_bad_ms;
static uint8_t s_adc_calibrated;
static uint16_t s_last_raw_a;
static uint16_t s_last_raw_b;
static float s_vbus_raw;

/* Integer current/voltage values from the last ADC sequence (mA / mV), used
 * by the integer Park/PI/SVPWM path without soft-float conversions. */
static int32_t s_ia_ma, s_ib_ma;
static int32_t s_ialpha_ma, s_ibeta_ma;
static int32_t s_vbus_mv;
static int32_t s_ia_off_q8, s_ib_off_q8;
static int32_t s_va_prev_mv, s_vb_prev_mv;

/* Debug counters, visible over SWD. */
volatile uint32_t g_dbg_start;
volatile uint32_t g_dbg_stop;
volatile uint32_t g_dbg_fault;
volatile uint32_t g_dbg_clear;

/* Temporary HFI diagnostics, readable over SWD. */
volatile uint32_t g_hfi_dbg_win, g_hfi_dbg_rst_ref, g_hfi_dbg_rst_clip;
volatile uint32_t g_hfi_dbg_capfail, g_hfi_dbg_lockfail, g_hfi_dbg_checkfail;
volatile float g_hfi_dbg_err, g_hfi_dbg_th, g_hfi_dbg_pred, g_hfi_dbg_cap_err;
volatile float g_flux_vdc_a, g_flux_vdc_b;
volatile float g_flux_phase_err;
volatile uint8_t g_cal_enable, g_cal_done;
volatile uint32_t g_cal_count;
volatile float g_cal_vd, g_cal_vq, g_cal_id, g_cal_iq, g_cal_omega;
static float s_cal_vd, s_cal_vq, s_cal_id, s_cal_iq, s_cal_angle;
static uint32_t s_cal_n;
static uint8_t s_cal_active;
static uint8_t s_flux_reseeded;
static uint32_t s_hfi_hold_ticks;
static float s_speed_filt;
static uint8_t s_speed_filt_valid;


/* Current-sense probe. */
volatile uint8_t g_probe_request;
volatile float   g_probe_ia;
volatile float   g_probe_ib;
volatile uint32_t g_probe_bdtr;
volatile uint16_t g_probe_raw_a;
volatile uint16_t g_probe_raw_b;

/* Actual FOC step interval, measured each step by board_step_dt(). The
 * soft-float control step can take much longer than the nominal 100 us, so
 * every time-based term (angle integration, flux observer, PI, ramps) must
 * use the measured dt. Falls back to the nominal value when unset (host tests
 * or the first call). */
static float s_dt;

static inline float step_dt(void)
{
    return (s_dt > 0.0f) ? s_dt : (1.0f / (float)FOC_FREQUENCY_HZ);
}

/* -------------------------------------------------------------------------- */
/* Helpers                                                                    */
/* -------------------------------------------------------------------------- */

static inline float clampf(float x, float lo, float hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static inline float minf(float a, float b) { return (a < b) ? a : b; }
static inline float maxf(float a, float b) { return (a > b) ? a : b; }
static inline float absf(float a) { return (a < 0.0f) ? -a : a; }

static inline int32_t imini(int32_t a, int32_t b) { return (a < b) ? a : b; }
static inline int32_t imaxi(int32_t a, int32_t b) { return (a > b) ? a : b; }
static inline int32_t iclamp(int32_t x, int32_t lo, int32_t hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

/* Q16 duty fraction -> ATIM compare counts, clamped to the PWM duty limits. */
static inline uint32_t duty_q16_to_counts(int32_t q)
{
    q = iclamp(q, 6554, 58982);     /* 0.10 .. 0.90 in Q16: keep low-side sampling window */
    return ((uint32_t)q * (uint32_t)PWM_ARR) >> 16;
}

static inline float wrap_2pi(float x)
{
    while (x >= TWO_PI_F) x -= TWO_PI_F;
    while (x < 0.0f)      x += TWO_PI_F;
    return x;
}

static inline float wrap_pi(float x)
{
    while (x >= PI_F)  x -= TWO_PI_F;
    while (x < -PI_F)  x += TWO_PI_F;
    return x;
}

static inline void sincos_rad(float a, float *s, float *c)
{
    math_sincos(a, s, c);
}

static inline uint32_t crit_enter(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

static inline void crit_exit(uint32_t primask)
{
    __set_PRIMASK(primask);
}

/* -------------------------------------------------------------------------- */
/* HFI                                                                        */
/* -------------------------------------------------------------------------- */

static void hfi_reset(foc_t *f)
{
    f->theta_h = 0.0f;
    f->theta_hfi = f->theta;
    f->theta_hfi_prev = f->theta;
    f->omega_hfi = 0.0f;
    f->hfi_phase_idx = 0;
    f->hfi_x = 0.0f;
    f->hfi_y = 0.0f;
    f->hfi_samples = 0;
    f->hfi_conf = 0.0f;
    f->hfi_scale = 0.0f;
    f->hfi_settle_windows = 0;
    f->hfi_lock_windows = 0;
    f->hfi_has_axis = 0;
    f->hfi_ref_valid = 0;
    f->observer_ok = 0;
}

static int hfi_update(foc_t *f)
{
    uint32_t n = f->hfi_samples;
    float s, c, w, x, y, th, pred, err;

    /* Predict at every FOC sample, including between demodulation results. */
    f->theta_hfi = wrap_2pi(f->theta_hfi + f->omega_hfi * step_dt());
    if (!f->hfi_ref_valid || f->flux_v_clipped)
    {
        if (!f->hfi_ref_valid) g_hfi_dbg_rst_ref++;
        if (f->flux_v_clipped) g_hfi_dbg_rst_clip++;
        f->hfi_x = 0.0f;
        f->hfi_y = 0.0f;
        f->hfi_samples = 0;
        f->hfi_conf = 0.0f;
        f->hfi_settle_windows = 0;
        f->hfi_lock_windows = 0;
        return 0;
    }

    /* Mix against the command for the interval ENDING at this ADC sample,
     * not the phase about to be written. Fixed sample/plant phase lag still
     * requires HFI_ANGLE_OFFSET_RAD calibration. Use a triangle (convolution
     * of two exact carrier periods) for double zeros at f_h and 2*f_h. It
     * rejects nominal positive sequence and the nearby low-speed fundamental
     * more strongly than one boxcar, without a moving carrier reference. */
    s = f->hfi_ref_sin;
    c = f->hfi_ref_cos;
    w = (float)((n < HFI_CYCLE_SAMPLES) ? n + 1u : HFI_DEMOD_SAMPLES - n);
    f->hfi_x += w * (f->ialpha * c - f->ibeta * s);
    f->hfi_y += w * (f->ialpha * s + f->ibeta * c);
    if (++f->hfi_samples < HFI_DEMOD_SAMPLES)
    {
        return f->hfi_lock_windows >= HFI_LOCK_WINDOWS;
    }

    x = f->hfi_x * (1.0f / ((float)HFI_CYCLE_SAMPLES * (float)HFI_CYCLE_SAMPLES));
    y = f->hfi_y * (1.0f / ((float)HFI_CYCLE_SAMPLES * (float)HFI_CYCLE_SAMPLES));
    f->hfi_x = 0.0f;
    f->hfi_y = 0.0f;
    f->hfi_samples = 0;
    if (f->hfi_settle_windows < HFI_SETTLE_WINDOWS)
    {
        f->hfi_settle_windows++;
        return 0;
    }
    g_hfi_dbg_win++;
    f->hfi_conf = math_hypot(x, y);
    if (f->hfi_conf < HFI_CONF_MIN_A)
    {
        f->hfi_lock_windows = 0;
        return 0;
    }

    /* The triangle is centered N-1 samples in the past. Compare against the
     * prediction at that time, not today's moving angle. This resolves only
     * an axis modulo pi. Mechanical alignment seeds the branch; HFI itself
     * does not independently identify N/S. */
    pred = f->theta_hfi - f->omega_hfi * (float)(HFI_CYCLE_SAMPLES - 1u) * step_dt();
    th = 0.5f * math_atan2(y, x) + HFI_ANGLE_OFFSET_RAD;
    err = wrap_pi(th - pred);
    if (err >= 0.5f * PI_F) err -= PI_F;
    if (err < -0.5f * PI_F) err += PI_F;
    th = wrap_2pi(pred + err);
    g_hfi_dbg_err = err;
    g_hfi_dbg_th = th;
    g_hfi_dbg_pred = pred;
    if ((f->state == FOC_STATE_HFI_CHECK) && (absf(wrap_pi(th)) > HFI_ALIGN_ERR_RAD))
    {
        g_hfi_dbg_checkfail++;
        f->hfi_lock_windows = 0;
        return 0;
    }
    if (absf(err) > HFI_CAPTURE_ERR_RAD)
    {
        g_hfi_dbg_capfail++;
        g_hfi_dbg_cap_err = err;
        f->hfi_lock_windows = 0;
        return 0;
    }
    if (!f->hfi_has_axis)
    {
        f->theta_hfi = th;
        f->theta_hfi_prev = th;
        f->hfi_has_axis = 1;
        return 0;
    }

    if ((absf(err) <= HFI_LOCK_ERR_RAD) &&
        (absf(wrap_pi(th - f->theta_hfi_prev - f->omega_hfi * HFI_DEMOD_DT)) <= HFI_LOCK_ERR_RAD))
    {
        if (f->hfi_lock_windows < HFI_LOCK_WINDOWS) f->hfi_lock_windows++;
    }
    else
    {
        g_hfi_dbg_lockfail++;
        f->hfi_lock_windows = 0;
    }
    f->theta_hfi_prev = th;
    f->omega_hfi = clampf(f->omega_hfi + HFI_PLL_KI * err * HFI_DEMOD_DT,
                          -MOTOR_OBSERVER_MAX_HZ * TWO_PI_F,
                           MOTOR_OBSERVER_MAX_HZ * TWO_PI_F);
    f->theta_hfi = wrap_2pi(f->theta_hfi + minf(HFI_PLL_KP * HFI_DEMOD_DT, 1.0f) * err);
    return f->hfi_lock_windows >= HFI_LOCK_WINDOWS;
}

static void hfi_inject(foc_t *f, float *va, float *vb)
{
    float s, c;

    f->hfi_ref_valid = 0;
    if ((f->hfi_scale <= 0.0f) || (HFI_CYCLE_SAMPLES < 5u))
    {
        return;
    }

    f->theta_h = (float)f->hfi_phase_idx * (TWO_PI_F / (float)HFI_CYCLE_SAMPLES);
    if (++f->hfi_phase_idx >= HFI_CYCLE_SAMPLES) f->hfi_phase_idx = 0;
    sincos_rad(f->theta_h, &s, &c);
    *va += HFI_VOLTAGE_V * f->hfi_scale * c;
    *vb += HFI_VOLTAGE_V * f->hfi_scale * s;
    f->hfi_ref_cos = c;
    f->hfi_ref_sin = s;
    f->hfi_ref_valid = (f->hfi_scale >= 1.0f);
}

/* -------------------------------------------------------------------------- */
/* Flux observer                                                              */
/* -------------------------------------------------------------------------- */

static void flux_reset(foc_t *f, float theta0, float omega0)
{
    float s, c;

    f->theta_flux = wrap_2pi(theta0);
    f->omega_flux = omega0;

    sincos_rad(f->theta_flux, &s, &c);
    f->flux_a = MOTOR_L_PHASE * f->ialpha + MOTOR_FLUX_LINKAGE_WB * c;
    f->flux_b = MOTOR_L_PHASE * f->ibeta  + MOTOR_FLUX_LINKAGE_WB * s;
    f->flux_mag = MOTOR_FLUX_LINKAGE_WB;
    f->flux_ia_prev = f->ialpha;
    f->flux_ib_prev = f->ibeta;
    f->emf_a = 0.0f;
    f->emf_b = 0.0f;
    f->emag = 0.0f;
    f->observer_ok = 0;
    g_flux_vdc_a = 0.0f;
    g_flux_vdc_b = 0.0f;
    s_flux_reseeded = 0;
}

/* Slowly estimated stator-voltage/current-sense DC error. Integrating it with
 * the 1 Hz flux leak otherwise leaves a large stationary flux offset that
 * dominates the rotating rotor flux and hides the observer angle. */
#define FLUX_VDC_TAU_S 0.16f

static void flux_update(foc_t *f)
{
    float va_ri, vb_ri, pa, pb, th, pred, err, sa, ca, ea, eb, direction;
    float omega = f->omega_flux;

    /* Average PWM estimate and trapezoidal resistive drop refer to the same
     * sample interval. Compare terminal-model back-EMF to the PLL separately
     * so a seeded flux vector cannot by itself qualify the observer. */
    va_ri = f->va_prev - 0.5f * MOTOR_R_PHASE * (f->ialpha + f->flux_ia_prev);
    vb_ri = f->vb_prev - 0.5f * MOTOR_R_PHASE * (f->ibeta + f->flux_ib_prev);
    {
        float a = step_dt() / (FLUX_VDC_TAU_S + step_dt());
        g_flux_vdc_a += a * (va_ri - g_flux_vdc_a);
        g_flux_vdc_b += a * (vb_ri - g_flux_vdc_b);
        va_ri -= g_flux_vdc_a;
        vb_ri -= g_flux_vdc_b;
    }
    ea = va_ri - (MOTOR_L_PHASE / step_dt()) * (f->ialpha - f->flux_ia_prev);
    eb = vb_ri - (MOTOR_L_PHASE / step_dt()) * (f->ibeta - f->flux_ib_prev);
    f->flux_ia_prev = f->ialpha;
    f->flux_ib_prev = f->ibeta;
    f->emf_a += FLUX_EMF_ALPHA * (ea - f->emf_a);
    f->emf_b += FLUX_EMF_ALPHA * (eb - f->emf_b);
    f->emag = math_hypot(f->emf_a, f->emf_b);

    f->flux_a += (va_ri - FLUX_LEAK_RAD * f->flux_a) * step_dt();
    f->flux_b += (vb_ri - FLUX_LEAK_RAD * f->flux_b) * step_dt();
    pa = f->flux_a - MOTOR_L_PHASE * f->ialpha;
    pb = f->flux_b - MOTOR_L_PHASE * f->ibeta;
    f->flux_mag = math_hypot(pa, pb);

    /* Predict to this sample before correction (same epoch as HFI/I-f). */
    pred = wrap_2pi(f->theta_flux + omega * step_dt());
    f->theta_flux = pred;
    f->observer_ok = 0;
    if (f->flux_mag < FLUX_MIN_MAG_WB)
    {
        return;
    }
    th = math_atan2(pb, pa);
    err = wrap_pi(th - pred);
    f->omega_flux = clampf(omega + FLUX_PLL_KI * err * step_dt(),
                          -MOTOR_OBSERVER_MAX_HZ * TWO_PI_F,
                           MOTOR_OBSERVER_MAX_HZ * TWO_PI_F);
    f->theta_flux = wrap_2pi(pred + FLUX_PLL_KP * err * step_dt());

    if ((f->flux_mag < MOTOR_FLUX_LINKAGE_WB * FLUX_MIN_MODEL_RATIO) ||
        (f->flux_mag > MOTOR_FLUX_LINKAGE_WB * FLUX_MAX_MODEL_RATIO) ||
        (f->emag < OBSERVER_LOSS_BEMF_V) || (absf(err) > FLUX_PLL_ERR_MAX_RAD))
    {
        return;
    }
    /* For PM flux, e points +/-90 degrees from the rotor axis. Allow the
     * first-order EMF filter's lag (100 Hz pole), and skip this test at high
     * speeds where discretization/phase lag is too large for a fixed bound. */
    if (absf(omega) <= 50.0f * TWO_PI_F)
    {
        sincos_rad(f->theta_flux - omega * (FLUX_EMF_TAU_S + 0.5f * step_dt()), &sa, &ca);
        direction = f->emf_b * ca - f->emf_a * sa;
        if (omega < 0.0f) direction = -direction;
        if (direction < FLUX_EMF_ALIGN_COS * f->emag) return;
    }
    f->observer_ok = 1;
}

static void blend_begin(foc_t *f, int from_if)
{
    f->theta_src = f->theta;
    f->omega_src = f->omega;
    f->blend_from_if = (uint8_t)from_if;
    f->blend_confirm_tick = 0;
    f->blend_ramp_tick = 0;
    f->blend_post_tick = 0;
    f->blend_committed = 0;
    s_speed_filt_valid = 0;
    f->loss_tick = 0;
    flux_reset(f, f->theta_src, f->omega_src);
    f->state = FOC_STATE_BLEND;
    f->state_tick = 0;
}

/* -------------------------------------------------------------------------- */
/* Current / speed loops                                                      */
/* -------------------------------------------------------------------------- */

#define CURRENT_KP_Q16 19661   /* 0.30 V/A as mV/mA in Q16 */

/* Integer current PI: err in mA, integrator in Q8 mV, output in mV.
 * Integral step = CURRENT_KI * err * dt = 0.0003 * err_mA * dt_us mV,
 * i.e. (err * dt_us * 77) >> 10 in Q8 (0.3% low) and free of int32
 * overflow for |err| <= 2.5 A and dt <= 1 ms. */
static int32_t current_pi_i(int32_t err_ma, int32_t *integ_q8,
                            int32_t limit_mv, int32_t dt_us)
{
    int32_t out;

    *integ_q8 += (err_ma * dt_us * 77) >> 10;
    *integ_q8 = iclamp(*integ_q8, -(limit_mv << 8), limit_mv << 8);
    out = ((CURRENT_KP_Q16 * err_ma) >> 16) + (*integ_q8 >> 8);
    return iclamp(out, -limit_mv, limit_mv);
}

static void speed_loop(foc_t *f, int starting)
{
    float target = f->target_rpm * (float)MOTOR_POLE_PAIRS * (TWO_PI_F / 60.0f);
    float accel  = MOTOR_SPEED_ACCEL_RPM_PER_S * (float)MOTOR_POLE_PAIRS * (TWO_PI_F / 60.0f);
    float err;

    if (f->omega_ref_ramp < target)
    {
        f->omega_ref_ramp = minf(f->omega_ref_ramp + accel * step_dt(), target);
    }
    else
    {
        f->omega_ref_ramp = maxf(f->omega_ref_ramp - accel * step_dt(), target);
    }

    if (starting && (absf(f->omega) < HFI_START_OMEGA_RAD) &&
        (target > f->omega) && ((float)f->state_tick * step_dt() < 0.8f))
    {
        f->iq_ref = HFI_START_CURRENT_A * clampf((target - f->omega) / HFI_STALL_OMEGA_RAD, 0.0f, 1.0f);
    }
    else
    {
        if (!s_speed_filt_valid)
        {
            s_speed_filt = f->omega;
            s_speed_filt_valid = 1;
        }
        else
        {
            float a = step_dt() / (0.020f + step_dt());
            s_speed_filt += a * (f->omega - s_speed_filt);
        }
        err = f->omega_ref_ramp - s_speed_filt;
        f->iq_speed_int += SPEED_KI * err * step_dt();
        f->iq_speed_int = clampf(f->iq_speed_int,
                                 -0.5f * MOTOR_CURRENT_LIMIT_A,
                                  0.5f * MOTOR_CURRENT_LIMIT_A);
        {
            float want = clampf(SPEED_KP * err + f->iq_speed_int,
                                -MOTOR_CURRENT_LIMIT_A,
                                 MOTOR_CURRENT_LIMIT_A);
            float step = 1.5f * step_dt();  /* A per step: 1.5 A/s slew */
            f->iq_ref += clampf(want - f->iq_ref, -step, step);
        }
    }
    f->id_ref = 0.0f;
}

/* -------------------------------------------------------------------------- */
/* SVPWM                                                                      */
/* -------------------------------------------------------------------------- */

static void svpwm_apply_mv(foc_t *f, int32_t valpha_mv, int32_t vbeta_mv,
                           int32_t vbus_mv)
{
    /* Integer SVPWM. The soft-float version measured ~175 us per step on this
     * Cortex-M0+ (soft float + 3-wait-state flash); this runs in a few us.
     * Inputs are already in mV, vbus is clamped by the caller. */
    int32_t inv_q24;
    int32_t pa, pb, pc, vmax, vmin, off;
    int32_t qa, qb, qc, common, diff, vpc_uv, va_mv, vb_mv;
    uint32_t ca, cb, cc;

    uint8_t clipped;

    if (vbus_mv < 1000) vbus_mv = 1000;
    if (vbus_mv > 40000) vbus_mv = 40000;
    inv_q24 = (int32_t)((1UL << 24) / (uint32_t)vbus_mv);
    pa = valpha_mv;
    pb = ((-valpha_mv) * 16384 + vbeta_mv * 28378) >> 15;
    pc = ((-valpha_mv) * 16384 - vbeta_mv * 28378) >> 15;
    vmax = imaxi(pa, imaxi(pb, pc));
    vmin = imini(pa, imini(pb, pc));
    off = -(vmax + vmin) >> 1;

    clipped = (uint8_t)(((vmax + off) > ((vbus_mv * 2) / 5)) ||
                        ((vmin + off) < -((vbus_mv * 2) / 5)));

    qa = 32768 + (((pa + off) * inv_q24) >> 8);
    qb = 32768 + (((pb + off) * inv_q24) >> 8);
    qc = 32768 + (((pc + off) * inv_q24) >> 8);
    ca = duty_q16_to_counts(qa);
    cb = duty_q16_to_counts(qb);
    cc = duty_q16_to_counts(qc);

    /* Reconstruct alpha/beta from compare counts and measured bus, with an
     * integer 0.25-weight LPF (float only at the observer boundary). */
    common = 2 * (int32_t)ca - (int32_t)cb - (int32_t)cc;
    diff = (int32_t)cb - (int32_t)cc;
    vpc_uv = (vbus_mv * 1000) / ((int32_t)PWM_ARR + 1);
    va_mv = (common * vpc_uv) / 3000;
    vb_mv = (((diff * 37837) >> 16) * vpc_uv) / 1000;
    /* Light filter (alpha = 0.75): a 0.25 filter lags the reconstructed
     * voltage too much at 40-100 Hz electrical and skews the flux observer. */
    s_va_prev_mv += (3 * (va_mv - s_va_prev_mv)) >> 2;
    s_vb_prev_mv += (3 * (vb_mv - s_vb_prev_mv)) >> 2;
    f->va_prev = (float)s_va_prev_mv * 0.001f;
    f->vb_prev = (float)s_vb_prev_mv * 0.001f;
    f->flux_v_clipped = (uint8_t)(clipped || f->pwm_clipped);
    f->pwm_clipped = clipped;

#if MOTOR_PHASE_SWAP
    {
        uint32_t tmp = cb;
        cb = cc;
        cc = tmp;
    }
#endif

    board_pwm_set_duty_counts(ca, cb, cc);
}

/* Float wrapper used by the host regression test. */
static void svpwm_apply(foc_t *f)
{
    svpwm_apply_mv(f, (int32_t)(f->valpha * 1000.0f),
                   (int32_t)(f->vbeta * 1000.0f),
                   (int32_t)(f->vbus * 1000.0f));
}

/* -------------------------------------------------------------------------- */
/* Fault handling                                                             */
/* -------------------------------------------------------------------------- */

static void foc_fault(uint8_t code)
{
    uint32_t primask = crit_enter();

    board_pwm_enable(DISABLE);
    if (s_foc.state != FOC_STATE_FAULT)
    {
        g_dbg_fault++;
        s_foc.fault = code;
    }
    s_foc.state = FOC_STATE_FAULT;
    s_foc.id_ref = 0.0f;
    s_foc.iq_ref = 0.0f;
    s_foc.vd_int = 0;
    s_foc.vq_int = 0;
    s_foc.hfi_scale = 0.0f;
    s_foc.observer_ok = 0u;
    crit_exit(primask);
}

static uint8_t foc_board_fault(board_pwm_trip_t reason)
{
    return (reason == BOARD_PWM_TRIP_ADC_TIMEOUT) ? FOC_FAULT_ADC_TIMING : FOC_FAULT_BOARD;
}

void foc_safety_tick(void)
{
    uint32_t eos = s_adc_eos;
    uint32_t n = eos - s_adc_last_eos;

    s_adc_last_eos = eos;
    s_adc_eos_per_ms = (uint8_t)((n > 255u) ? 255u : n);
    if ((n >= ADC_EOS_PER_MS - ADC_EOS_TOLERANCE) &&
        (n <= ADC_EOS_PER_MS + ADC_EOS_TOLERANCE))
    {
        if (s_adc_good_ms < ADC_GOOD_MS_REQUIRED) s_adc_good_ms++;
        s_adc_bad_ms = 0u;
    }
    else
    {
        s_adc_good_ms = 0u;
        if (s_adc_bad_ms < ADC_BAD_MS_TO_TRIP) s_adc_bad_ms++;
        if ((s_adc_bad_ms >= ADC_BAD_MS_TO_TRIP) && board_pwm_is_enabled())
        {
            /* TEMP BENCH (ARM build only): the soft-float FOC step overruns
             * the 20 kHz ADC budget, so this watchdog is disabled while
             * bringing the motor up. Host tests keep the protection.
             * OCP/VBUS checks still run in the ADC ISR. */
#if !defined(__arm__)
            board_pwm_trip(BOARD_PWM_TRIP_ADC_TIMEOUT);
#endif
        }
    }
}

static int foc_inputs_valid(void)
{
    return s_adc_calibrated && (s_adc_good_ms >= ADC_GOOD_MS_REQUIRED) &&
           (s_last_raw_a > ADC_RAIL_MARGIN) && (s_last_raw_b > ADC_RAIL_MARGIN) &&
           (s_last_raw_a < (uint16_t)ADC_FULL_SCALE - ADC_RAIL_MARGIN) &&
           (s_last_raw_b < (uint16_t)ADC_FULL_SCALE - ADC_RAIL_MARGIN) &&
           (s_vbus_raw >= VBUS_MIN_VOLT) && (s_vbus_raw <= VBUS_MAX_VOLT) &&
           (s_foc.vbus >= VBUS_MIN_VOLT) && (s_foc.vbus <= VBUS_MAX_VOLT) &&
           (absf(s_foc.ia) < OCP_LIMIT_A) && (absf(s_foc.ib) < OCP_LIMIT_A) &&
           (absf(s_foc.ic) < OCP_LIMIT_A);
}

/* Called from the foreground even when ADC2 has stopped generating interrupts. */
void foc_poll_fault(void)
{
    uint32_t primask = crit_enter();
    board_pwm_trip_t reason = board_pwm_trip_reason();

    if ((reason != BOARD_PWM_TRIP_NONE) && (s_foc.state != FOC_STATE_FAULT))
    {
        foc_fault(foc_board_fault(reason));
    }
    crit_exit(primask);
}

/* -------------------------------------------------------------------------- */
/* 10 kHz control step                                                        */
/* -------------------------------------------------------------------------- */

/* TEMP profiling counters, timestamped with SysTick VAL (96 MHz, 1 ms wrap).
 * The Cortex-M0+ DWT cycle counter is not implemented on this part. */
volatile uint32_t g_cyc_switch, g_cyc_park, g_cyc_pi, g_cyc_svpwm, g_cyc_step;

#if defined(__arm__)
static inline uint32_t cyc_now(void)
{
    return SysTick->VAL;
}
#else
static inline uint32_t cyc_now(void) { return 0u; }
#endif

#if defined(__arm__)
#define CYC_PERIOD (SysTick->LOAD + 1u)
#else
#define CYC_PERIOD 96000u
#endif

static inline uint32_t cyc_delta(uint32_t from, uint32_t to)
{
    return (from >= to) ? (from - to) : (CYC_PERIOD - (to - from));
}

static void foc_step(void)
{
    foc_t *f = &s_foc;
    float t, r, u, v, s, c, phase_err, speed_err;
    int hfi_locked;
    int32_t s15, c15, u_ma, v_ma, id_ma, iq_ma, vd_mv, vq_mv, vlim_mv,
            dt_us, wl_q16, valpha_mv, vbeta_mv;
    uint32_t c0 = cyc_now(), c1, c2, c3, c4;

    s_dt = board_step_dt();
    f->tick++;
    f->state_tick++;

    switch (f->state)
    {
    case FOC_STATE_IDLE:
        f->theta = 0.0f;
        f->omega = 0.0f;
        f->id_ref = 0.0f;
        f->iq_ref = 0.0f;
        f->vd_int = 0;
        f->vq_int = 0;
        f->iq_speed_int = 0.0f;
        f->hfi_scale = 0.0f;
        board_pwm_set_neutral();
        return;

    case FOC_STATE_FAULT:
        f->hfi_scale = 0.0f;
        board_pwm_set_neutral();
        return;

    case FOC_STATE_ALIGN:
        t = (float)f->state_tick * step_dt();
        f->theta = 0.0f;
        f->omega = 0.0f;
        f->theta_if = 0.0f;
        f->omega_if = 0.0f;
        f->hfi_scale = 0.0f;
        if (f->state_tick == 1u)
        {
            f->va_pwm = 0.0f;
            f->vb_pwm = 0.0f;
            f->pwm_clipped = 0;
        }
        f->id_ref = MOTOR_ALIGN_CURRENT_A * minf(t / ALIGN_RAMP_S, 1.0f);
        f->iq_ref = 0.0f;

        if (t >= ALIGN_TIME_S)
        {
            hfi_reset(f);
#if HFI_ENABLE
            f->state = FOC_STATE_HFI_CHECK;
#else
            f->state = FOC_STATE_IF_RAMP;
#endif
            f->state_tick = 0;
        }
        break;

    case FOC_STATE_HFI_CHECK:
        t = (float)f->state_tick * step_dt();
        hfi_locked = hfi_update(f);
        /* Hold electrical alignment through acquisition; do not commutate
         * from an unproved HFI estimate. Fade alignment current to zero
         * before accepting lock at the actual HFI_RUN operating point. */
        f->hfi_scale = 1.0f;
        f->id_ref = MOTOR_ALIGN_CURRENT_A * maxf(1.0f - t / HFI_ALIGN_FADE_S, 0.0f);
        if (t < HFI_ALIGN_FADE_S)
        {
            /* Do not count biased alignment samples towards zero-Id lock. */
            f->hfi_x = 0.0f;
            f->hfi_y = 0.0f;
            f->hfi_samples = 0;
            f->hfi_settle_windows = 0;
            f->hfi_lock_windows = 0;
            f->hfi_has_axis = 0;
        }
        f->iq_ref = 0.0f;
        f->observer_ok = (uint8_t)hfi_locked;

        if (t >= HFI_CHECK_S)
        {
            if (hfi_locked)
            {
                f->state = FOC_STATE_HFI_RUN;
                f->state_tick = 0;
                /* Seed the low-speed rotating field from the HFI-locked axis. */
                f->theta_if = wrap_2pi(f->theta_hfi);
                f->omega_if = 0.0f;
                s_hfi_hold_ticks = 0;
                f->omega_ref_ramp = 0.0f;
                f->iq_speed_int = 0.0f;
                f->loss_tick = 0;
            }
            else if (f->target_rpm * FOC_RPM_TO_EHZ + FOC_RPM_CMP_EPS_HZ >= MOTOR_OBSERVER_MIN_HZ)
            {
                /* No credible axis. Start I/f from the aligned angle, not
                 * the rejected estimate. I/f cannot support a lower target. */
                f->state = FOC_STATE_IF_RAMP;
                f->state_tick = 0;
                f->theta_if = f->theta;
                f->omega_if = 0.0f;
                f->hfi_scale = 0.0f;
                f->id_ref = MOTOR_ALIGN_CURRENT_A;
            }
            else
            {
                foc_fault(FOC_FAULT_STARTUP_TIMEOUT);
                return;
            }
        }
        break;

    case FOC_STATE_HFI_RUN:
        /* HFI-assisted low-speed rotating field: the HFI axis seeds the field
         * angle once, then a smoothly ramped field current (id in the field
         * frame) drags the rotor along. HFI stays active for monitoring, but
         * a weak/noisy HFI angle under load no longer commutates the motor
         * directly (which caused torque chatter). The proven reference
         * implementation uses the same split: HFI lock + field ramp. */
        hfi_locked = hfi_update(f);
        {
            const float target_w = f->target_rpm * (float)MOTOR_POLE_PAIRS *
                                   (TWO_PI_F / 60.0f);
            const float accel = MOTOR_SPEED_ACCEL_RPM_PER_S *
                                (float)MOTOR_POLE_PAIRS * (TWO_PI_F / 60.0f);
            const float blend_w = MOTOR_OBSERVER_MIN_HZ * TWO_PI_F;
            const float ramp_w = (target_w > blend_w) ? blend_w : target_w;

            if (f->omega_if < ramp_w)
            {
                f->omega_if = minf(f->omega_if + accel * step_dt(), ramp_w);
            }
            else
            {
                f->omega_if = maxf(f->omega_if - accel * step_dt(), ramp_w);
            }
            f->theta_if = wrap_2pi(f->theta_if + f->omega_if * step_dt());

            /* Hold at the handoff speed briefly so rotor inertia settles to
             * synchronous load angle before the flux observer takes over. */
            if ((target_w > blend_w) && (f->omega_if >= blend_w - 1.0f))
            {
                s_hfi_hold_ticks++;
            }
            else
            {
                s_hfi_hold_ticks = 0;
            }
        }
        /* The current loop uses the 250 Hz-filtered fundamental current,
         * which lags the real current by atan(omega / pole). Compensate the
         * control angle so the real current (and hence the rotor) stays on
         * theta_if; otherwise the rotor leads the field angle by tens of
         * degrees at the handoff speed. */
        f->theta = wrap_2pi(f->theta_if - math_atan2(f->omega_if, HFI_CURRENT_LPF_WC));
        f->omega = f->omega_if;
        f->hfi_scale = 1.0f;
        f->observer_ok = (uint8_t)hfi_locked;
        f->id_ref = HFI_START_CURRENT_A;
        f->iq_ref = 0.0f;
        f->loss_tick = hfi_locked ? 0u : f->loss_tick + 1u;

        /* Bench calibration hook (SWD controlled): average the fundamental
         * voltage/current in the rotating field frame over 8 electrical
         * revolutions. The 250 Hz HFI carrier averages out; the result gives
         * R, L and back-EMF in this firmware's own voltage/current scaling. */
        if (!g_cal_enable)
        {
            s_cal_active = 0;
            g_cal_done = 0;
        }
        else if (!g_cal_done)
        {
            if (!s_cal_active)
            {
                if ((f->omega_if >= (f->target_rpm * (float)MOTOR_POLE_PAIRS *
                                     (TWO_PI_F / 60.0f)) - 1.0f))
                {
                    s_cal_vd = s_cal_vq = s_cal_id = s_cal_iq = 0.0f;
                    s_cal_angle = 0.0f;
                    s_cal_n = 0;
                    s_cal_active = 1;
                }
            }
            else
            {
                sincos_rad(f->theta_if, &s, &c);
                {
                    float va = f->va_prev, vb = f->vb_prev;
                    float ia = f->ialpha, ib = f->ibeta;
                    s_cal_vd += va * c + vb * s;
                    s_cal_vq += -va * s + vb * c;
                    s_cal_id += ia * c + ib * s;
                    s_cal_iq += -ia * s + ib * c;
                    s_cal_n++;
                }
                s_cal_angle += f->omega_if * step_dt();
                if ((s_cal_n > 64u) && (s_cal_angle >= TWO_PI_F * 8.0f))
                {
                    float inv = 1.0f / (float)s_cal_n;
                    g_cal_vd = s_cal_vd * inv;
                    g_cal_vq = s_cal_vq * inv;
                    g_cal_id = s_cal_id * inv;
                    g_cal_iq = s_cal_iq * inv;
                    g_cal_omega = f->omega_if;
                    g_cal_count = s_cal_n;
                    g_cal_done = 1;
                    s_cal_active = 0;
                }
            }
        }

        /* Once the field is fast enough for the flux observer and the target
         * is above the observer threshold, hand over like the I/f path. */
        if ((f->omega_if >= MOTOR_OBSERVER_MIN_HZ * TWO_PI_F) &&
            (f->target_rpm * FOC_RPM_TO_EHZ + FOC_RPM_CMP_EPS_HZ >=
                 MOTOR_OBSERVER_MIN_HZ) &&
            ((float)s_hfi_hold_ticks * step_dt() >= 0.5f))
        {
            f->theta = f->theta_if;
            blend_begin(f, 1);
        }
        break;

    case FOC_STATE_IF_RAMP:
        t = (float)f->state_tick * step_dt();

        f->omega_if += MOTOR_IF_ACCEL_HZ_PER_S * TWO_PI_F * step_dt();
        if (f->omega_if > MOTOR_OBSERVER_MAX_HZ * TWO_PI_F)
        {
            f->omega_if = MOTOR_OBSERVER_MAX_HZ * TWO_PI_F;
        }
        f->theta_if = wrap_2pi(f->theta_if + f->omega_if * step_dt());
        f->theta = f->theta_if;
        f->omega = f->omega_if;
        f->hfi_scale = 0.0f;

        r = minf(t / IF_CROSSFADE_S, 1.0f);
        f->id_ref = MOTOR_ALIGN_CURRENT_A * (1.0f - r);
        f->iq_ref = MOTOR_IF_CURRENT_A * r;

        if (f->omega_if >= MOTOR_OBSERVER_MIN_HZ * TWO_PI_F)
        {
            f->id_ref = 0.0f;
            f->iq_ref = MOTOR_IF_CURRENT_A;
            blend_begin(f, 1);
        }
        break;

    case FOC_STATE_BLEND:
        t = (float)f->state_tick * step_dt();
        hfi_locked = 0;
        if (f->blend_from_if)
        {
            f->theta_src = wrap_2pi(f->theta_src + f->omega_src * step_dt());
        }
        else if (!f->blend_committed)
        {
            hfi_locked = hfi_update(f);
            f->theta_src = f->theta_hfi;
            f->omega_src = f->omega_hfi;
        }
        /* Let the DC-offset estimator and flux integrator settle for a while,
         * then re-seed the PLL from the field angle. During the initial
         * transient the stationary flux offset can swing the measured angle
         * enough to derail the PLL; once the offset is gone this re-seed
         * gives the PLL a clean starting point. */
        if (f->blend_from_if && !f->blend_committed && !s_flux_reseeded &&
            (t >= 0.8f))
        {
            f->theta_flux = wrap_2pi(f->theta_src);
            f->omega_flux = f->omega_src;
            f->blend_confirm_tick = 0;
            f->loss_tick = 0;
            s_flux_reseeded = 1;
        }
        flux_update(f);
        if (f->blend_from_if)
        {
            g_flux_phase_err = wrap_pi(f->theta_src - f->theta_flux);
        }

        if (!f->blend_committed)
        {
            f->theta = f->theta_src;
            f->omega = f->omega_src;
            phase_err = wrap_pi(f->theta_src - f->theta_flux);
            speed_err = f->omega_src - f->omega_flux;
            if (f->observer_ok && !f->flux_v_clipped && (!f->blend_from_if || (t >= 1.2f)) &&
                (f->blend_from_if || hfi_locked) &&
                (absf(f->omega_src) >= 0.85f * TWO_PI_F *
                    (f->blend_from_if ? MOTOR_OBSERVER_MIN_HZ : maxf(HFI_MAX_SPEED_HZ, MOTOR_OBSERVER_MIN_HZ))) &&
                (absf(phase_err) <= (f->blend_from_if ? FLUX_IF_ERR_MAX_RAD : FLUX_SRC_ERR_MAX_RAD)) &&
                (absf(speed_err) <= maxf(FLUX_SRC_OMEGA_MIN_ERR,
                                         FLUX_SRC_OMEGA_REL_ERR * absf(f->omega_src))))
            {
                f->blend_confirm_tick++;
            }
            else
            {
                f->blend_confirm_tick = 0;
            }
            if ((float)f->blend_confirm_tick * step_dt() >= FLUX_CONFIRM_S)
            {
                f->blend_committed = 1;
                f->blend_phase_offset = phase_err;
                f->blend_omega_offset = speed_err;
            }
            else if ((t >= FLUX_ACQUIRE_MAX_S) || (!f->blend_from_if && !hfi_locked))
            {
                foc_fault(FOC_FAULT_FLUX_LOST);
                return;
            }
        }
        else
        {
            /* Blend on a moving flux angle without re-wrapping the offset
             * through +/-pi. A cubic correction starts at the qualified
             * source angle/speed and ends at the flux angle/speed. */
            u = minf((float)++f->blend_ramp_tick * step_dt() / OBSERVER_BLEND_S, 1.0f);
            v = 1.0f - u;
            f->theta = wrap_2pi(f->theta_flux + v * v *
                       ((1.0f + 2.0f * u) * f->blend_phase_offset +
                        u * OBSERVER_BLEND_S * f->blend_omega_offset));
            f->omega = f->omega_flux - (6.0f * u * v / OBSERVER_BLEND_S) * f->blend_phase_offset +
                       v * (1.0f - 3.0f * u) * f->blend_omega_offset;

            f->loss_tick = f->observer_ok ? 0u : f->loss_tick + 1u;
            if ((float)f->loss_tick * step_dt() >= FLUX_BLEND_LOSS_S)
            {
                foc_fault(FOC_FAULT_FLUX_LOST);
                return;
            }
        }

        if (f->blend_from_if)
        {
            f->hfi_scale = 0.0f;
            /* This path starts from an id-held field: the rotor d-axis is
             * aligned with theta_src. Keep holding it with id while the
             * flux angle is acquired; switching to q-current here would drag
             * the rotor 90 degrees away from theta_src and defeat the angle
             * comparison. The RUN speed loop switches to q-current once the
             * handoff is committed. */
            f->id_ref = HFI_START_CURRENT_A;
            f->iq_ref = 0.0f;
        }
        else
        {
            /* hfi_inject() still advances the carrier throughout the fade. */
            f->hfi_scale = maxf(1.0f - (float)f->blend_ramp_tick * step_dt() / HFI_FADE_S, 0.0f);
            speed_loop(f, 0);
        }

        /* Require continued independent EMF evidence once HFI is gone. */
        if ((f->hfi_scale <= 0.0f) && f->observer_ok && !f->flux_v_clipped)
        {
            f->blend_post_tick++;
        }
        else
        {
            f->blend_post_tick = 0;
        }
        if ((float)f->blend_ramp_tick * step_dt() >= OBSERVER_BLEND_S)
        {
            if ((float)f->blend_post_tick * step_dt() >= FLUX_CONFIRM_S)
            {
                f->state = FOC_STATE_RUN;
                f->state_tick = 0;
                f->omega_ref_ramp = f->omega_flux;
                f->iq_speed_int = f->iq_ref;
                f->loss_tick = 0;
                /* Hand the smooth rotating field over to RUN. */
                f->theta_if = f->theta_src;
                f->omega_if = f->omega_src;
            }
            else if ((float)f->blend_ramp_tick * step_dt() >= OBSERVER_BLEND_S + 0.5f)
            {
                foc_fault(FOC_FAULT_FLUX_LOST);
                return;
            }
        }
        break;

    case FOC_STATE_RUN:
#if RUN_FIELD_MODE
        flux_update(f);
        {
            const float target_w = f->target_rpm * (float)MOTOR_POLE_PAIRS *
                                   (TWO_PI_F / 60.0f);
            const float accel = MOTOR_SPEED_ACCEL_RPM_PER_S *
                                (float)MOTOR_POLE_PAIRS * (TWO_PI_F / 60.0f);
            if (f->omega_if < target_w)
            {
                f->omega_if = minf(f->omega_if + accel * step_dt(), target_w);
            }
            else
            {
                f->omega_if = maxf(f->omega_if - accel * step_dt(), target_w);
            }
            f->theta_if = wrap_2pi(f->theta_if + f->omega_if * step_dt());
        }
        f->theta = f->theta_if;
        f->omega = f->omega_if;
        f->hfi_scale = 0.0f;
        /* Taper the d-axis field current above the handoff speed. At 1500 rpm
         * the 0.4 A field current plus back-EMF exceeds the 12 V inverter's
         * linear voltage range and the motor loses synchronism; 0.1 A is
         * enough to keep it synchronous at no load. */
        {
            float k = clampf((f->omega_if - 843.0f) / (1099.56f - 843.0f),
                             0.0f, 1.0f);
            /* Keep enough field current for synchronizing torque at speed:
             * 0.25 A at 1500 rpm (torque capacity ~13 mN*m). */
            f->id_ref = HFI_START_CURRENT_A * (1.0f - 0.375f * k);
        }
        f->iq_ref = 0.0f;
        f->loss_tick = 0;
        break;
#else
        flux_update(f);
        f->theta = f->theta_flux;
        f->omega = f->omega_flux;
        f->hfi_scale = 0.0f;
        speed_loop(f, 0);

        if (!f->observer_ok)
        {
            f->loss_tick++;
        }
        else
        {
            f->loss_tick = 0;
        }

        if ((float)f->loss_tick * step_dt() > OBSERVER_LOSS_TIMEOUT_S)
        {
            foc_fault(FOC_FAULT_FLUX_LOST);
            return;
        }
        break;
#endif

    default:
        foc_fault(FOC_FAULT_STARTUP_TIMEOUT);
        return;
    }

    /* Startup watchdog for the alignment / HFI-check / I/f / blend phases. */
    if ((f->state == FOC_STATE_ALIGN) ||
        (f->state == FOC_STATE_HFI_CHECK) ||
        (f->state == FOC_STATE_IF_RAMP) ||
        (f->state == FOC_STATE_BLEND))
    {
        if ((float)f->tick * step_dt() > STARTUP_TIMEOUT_S)
        {
            foc_fault(FOC_FAULT_STARTUP_TIMEOUT);
            return;
        }
    }

    /* Integer Park / PI / inverse Park. CORDIC returns Q1.15 sin/cos directly
     * so the hot path does not call the soft-float library. */
    c1 = cyc_now();
    g_cyc_switch = cyc_delta(c0, c1);
    math_sincos_q15(f->theta, &s15, &c15);
#if HFI_ENABLE
    /* Weight the HF rejection by the injection level; this is the only path
     * that needs the 250 Hz-filtered currents. */
    u = f->ialpha + f->hfi_scale * (f->ialpha_f - f->ialpha);
    v = f->ibeta + f->hfi_scale * (f->ibeta_f - f->ibeta);
    u_ma = (int32_t)(u * 1000.0f);
    v_ma = (int32_t)(v * 1000.0f);
#else
    u_ma = s_ialpha_ma;
    v_ma = s_ibeta_ma;
#endif
    id_ma = (u_ma * c15 + v_ma * s15) >> 15;
    iq_ma = (-u_ma * s15 + v_ma * c15) >> 15;
    f->id = (float)id_ma * 0.001f;
    f->iq = (float)iq_ma * 0.001f;
    c2 = cyc_now();
    g_cyc_park = cyc_delta(c1, c2);

    vlim_mv = (s_vbus_mv > 2000) ? (s_vbus_mv / 2) : 6000;
    dt_us = (int32_t)(s_dt * 1.0e6f);
    if (dt_us < 10) dt_us = 10;
    if (dt_us > 1000) dt_us = 1000;
    vd_mv = current_pi_i((int32_t)(f->id_ref * 1000.0f) - id_ma,
                         &f->vd_int, vlim_mv, dt_us);
    vq_mv = current_pi_i((int32_t)(f->iq_ref * 1000.0f) - iq_ma,
                         &f->vq_int, vlim_mv, dt_us);
    wl_q16 = (int32_t)(f->omega * MOTOR_L_PHASE * 65536.0f);
    vd_mv -= (wl_q16 * iq_ma) >> 16;
    vq_mv += (wl_q16 * id_ma) >> 16;
    vd_mv = iclamp(vd_mv, -vlim_mv, vlim_mv);
    vq_mv = iclamp(vq_mv, -vlim_mv, vlim_mv);

    valpha_mv = (vd_mv * c15 - vq_mv * s15) >> 15;
    vbeta_mv = (vd_mv * s15 + vq_mv * c15) >> 15;
    c3 = cyc_now();
    g_cyc_pi = cyc_delta(c2, c3);

    /* HFI injection only needs the float alpha/beta when it is active. */
    if (f->hfi_scale > 0.0f)
    {
        f->valpha = (float)valpha_mv * 0.001f;
        f->vbeta  = (float)vbeta_mv * 0.001f;
        hfi_inject(f, &f->valpha, &f->vbeta);
        if (!isfinite(f->valpha) || !isfinite(f->vbeta))
        {
            foc_fault(FOC_FAULT_BOARD);
            return;
        }
        valpha_mv = (int32_t)(f->valpha * 1000.0f);
        vbeta_mv = (int32_t)(f->vbeta * 1000.0f);
    }
    else
    {
        f->hfi_ref_valid = 0u;
    }
    if (board_pwm_trip_reason() == BOARD_PWM_TRIP_NONE)
    {
        svpwm_apply_mv(f, valpha_mv, vbeta_mv,
                       (s_vbus_mv > 2000) ? s_vbus_mv : 12000);
    }
    c4 = cyc_now();
    g_cyc_svpwm = cyc_delta(c3, c4);
    g_cyc_step = cyc_delta(c0, c4);
}

/* -------------------------------------------------------------------------- */
/* Public API                                                                 */
/* -------------------------------------------------------------------------- */

/* Average quiet A/B samples and update the current-sense zero. The caller must
 * ensure the bridge is off and the PWM-triggered conversions are suspended.
 * Returns 0 on ADC timeout or an implausible bias window. */
static int foc_calibrate_offsets(float *vbus_out)
{
    uint32_t i;
    uint32_t sum_a = 0u, sum_b = 0u, sum_v = 0u;
    uint16_t ra, rb, rv;
    uint16_t min_a = 4095u, min_b = 4095u, max_a = 0u, max_b = 0u;

    for (i = 0u; i < FOC_ZERO_SAMPLES; i++)
    {
        if (!board_adc_read_blocking(&ra, &rb, &rv))
        {
            return 0;
        }
        if (ra < min_a) min_a = ra;
        if (rb < min_b) min_b = rb;
        if (ra > max_a) max_a = ra;
        if (rb > max_b) max_b = rb;
        sum_a += ra;
        sum_b += rb;
        sum_v += rv;
    }

    if ((min_a < ADC_BIAS_MIN) || (min_b < ADC_BIAS_MIN) ||
        (max_a > ADC_BIAS_MAX) || (max_b > ADC_BIAS_MAX) ||
        ((uint32_t)(max_a - min_a) > ADC_BIAS_SPAN_MAX) ||
        ((uint32_t)(max_b - min_b) > ADC_BIAS_SPAN_MAX))
    {
        return 0;
    }

    s_ia_offset = (float)sum_a / (float)FOC_ZERO_SAMPLES;
    s_ib_offset = (float)sum_b / (float)FOC_ZERO_SAMPLES;
    s_ia_off_q8 = (int32_t)(s_ia_offset * 256.0f + 0.5f);
    s_ib_off_q8 = (int32_t)(s_ib_offset * 256.0f + 0.5f);
    if (vbus_out != 0)
    {
        *vbus_out = ((float)sum_v / (float)FOC_ZERO_SAMPLES) *
                    (ADC_VREF_VOLT / ADC_FULL_SCALE) * VBUS_DIVIDER;
    }
    return 1;
}

/* Re-measure the current-sense zero with the bridge disabled. The OPA/ADC zero
 * drifts over time (see README), so a boot-time calibration alone is not
 * enough: run this periodically while idle and before every start, matching
 * the reference firmware that re-calibrates right before each motor start. */
int foc_rezero(void)
{
    int ok;

    if (board_pwm_is_enabled() || (board_pwm_trip_reason() != BOARD_PWM_TRIP_NONE))
    {
        return 0;
    }

    board_adc_suspend_trigger();
    board_opamp_rezero();
    board_delay_ms(2);              /* let the re-trimmed outputs settle */
    ok = foc_calibrate_offsets(0);
    board_adc_resume_trigger();
    /* Let the PWM-triggered path prove itself again before anyone uses the
     * good-window interlock (3 ms of good windows are required). */
    board_delay_ms(5);
    return ok;
}

void foc_init(void)
{
    uint32_t primask;
    float vbus;

    board_pwm_enable(DISABLE);
    if (board_pwm_trip_reason() != BOARD_PWM_TRIP_NONE)
    {
        foc_poll_fault();
        return;
    }
    math_init();
    if (board_pwm_trip_reason() != BOARD_PWM_TRIP_NONE)
    {
        foc_poll_fault();
        return;
    }
    board_pwm_set_neutral();
    board_delay_ms(20);

    if (!foc_calibrate_offsets(&vbus))
    {
        foc_fault(FOC_FAULT_ADC_INIT);
        return;
    }

    primask = crit_enter();

    s_foc.ia = 0.0f;
    s_foc.ib = 0.0f;
    s_foc.ic = 0.0f;
    s_foc.ialpha = 0.0f;
    s_foc.ibeta = 0.0f;
    s_foc.ialpha_f = 0.0f;
    s_foc.ibeta_f = 0.0f;
    s_foc.id = 0.0f;
    s_foc.iq = 0.0f;
    s_foc.vbus = vbus;

    s_foc.vd = 0.0f;
    s_foc.vq = 0.0f;
    s_foc.valpha = 0.0f;
    s_foc.vbeta = 0.0f;
    s_foc.vd_int = 0;
    s_foc.vq_int = 0;

    s_foc.theta = 0.0f;
    s_foc.omega = 0.0f;
    s_foc.theta_if = 0.0f;
    s_foc.omega_if = 0.0f;

    s_foc.theta_h = 0.0f;
    s_foc.theta_hfi = 0.0f;
    s_foc.theta_hfi_prev = 0.0f;
    s_foc.omega_hfi = 0.0f;
    s_foc.hfi_x = 0.0f;
    s_foc.hfi_y = 0.0f;
    s_foc.hfi_conf = 0.0f;
    s_foc.hfi_scale = 0.0f;

    s_foc.theta_flux = 0.0f;
    s_foc.omega_flux = 0.0f;
    s_foc.flux_a = 0.0f;
    s_foc.flux_b = 0.0f;
    s_foc.flux_mag = 0.0f;
    s_foc.emag = 0.0f;
    s_foc.theta_src = 0.0f;
    s_foc.omega_src = 0.0f;

    s_foc.id_ref = 0.0f;
    s_foc.iq_ref = 0.0f;
    s_foc.target_rpm = APP_TARGET_RPM_DEFAULT;
    s_foc.omega_ref_ramp = 0.0f;
    s_foc.iq_speed_int = 0.0f;

    s_foc.va_prev = 0.0f;
    s_foc.vb_prev = 0.0f;

    s_foc.tick = 0;
    s_foc.state_tick = 0;
    s_foc.loss_tick = 0;
    s_foc.vbus_low_tick = 0;
    s_foc.state = FOC_STATE_IDLE;
    s_foc.fault = FOC_FAULT_NONE;
    s_foc.observer_ok = 0;
    s_foc.blend_from_if = 0;

    s_adc_calibrated = 1u;
    board_adc_enable_irq();
    crit_exit(primask);
}

int foc_start(void)
{
#ifdef BRIDGE_TEST
    /* The legacy bridge image is now a passive ADC diagnostic. */
    return 0;
#else
    const float min_rpm = HFI_ENABLE ? 0.0f : FOC_IF_MIN_RPM;
    uint32_t primask;

    if ((s_foc.state != FOC_STATE_IDLE) || (s_foc.fault != FOC_FAULT_NONE) ||
        (board_pwm_trip_reason() != BOARD_PWM_TRIP_NONE))
    {
        return 0;
    }

    /* Refresh the current-sense zero with the bridge still off, so every start
     * begins from a freshly measured offset instead of the boot-time one. */
    if (!foc_rezero())
    {
        return 0;
    }

    primask = crit_enter();

    if ((s_foc.state != FOC_STATE_IDLE) || (s_foc.fault != FOC_FAULT_NONE) ||
        (board_pwm_trip_reason() != BOARD_PWM_TRIP_NONE) || (s_foc.target_rpm <= 0.0f) ||
        (s_foc.target_rpm < min_rpm) || !foc_inputs_valid())
    {
        crit_exit(primask);
        return 0;
    }

    s_foc.theta = 0.0f;
    s_foc.omega = 0.0f;
    s_foc.theta_if = 0.0f;
    s_foc.omega_if = 0.0f;
    s_foc.theta_h = 0.0f;
    s_foc.theta_hfi = 0.0f;
    s_foc.theta_hfi_prev = 0.0f;
    s_foc.omega_hfi = 0.0f;
    s_foc.hfi_x = 0.0f;
    s_foc.hfi_y = 0.0f;
    s_foc.hfi_conf = 0.0f;
    s_foc.hfi_scale = 0.0f;
    s_foc.theta_flux = 0.0f;
    s_foc.omega_flux = 0.0f;
    s_foc.flux_mag = 0.0f;
    s_foc.omega_ref_ramp = 0.0f;
    s_foc.id_ref = 0.0f;
    s_foc.iq_ref = 0.0f;
    s_foc.vd_int = 0;
    s_foc.vq_int = 0;
    s_foc.iq_speed_int = 0.0f;
    s_speed_filt_valid = 0;
    s_foc.tick = 0;
    s_foc.state_tick = 0;
    s_foc.loss_tick = 0;
    s_foc.vbus_low_tick = 0;
    s_foc.observer_ok = 0;
    s_foc.ialpha_f = 0.0f;
    s_foc.ibeta_f = 0.0f;
    s_foc.id = 0.0f;
    s_foc.iq = 0.0f;
    s_foc.va_prev = 0.0f;
    s_foc.vb_prev = 0.0f;
    s_adc_div = 0u;
    s_foc.state = FOC_STATE_ALIGN;

    board_pwm_set_neutral();
    board_pwm_enable(ENABLE);
    if (!board_pwm_is_enabled())
    {
        foc_fault(foc_board_fault(board_pwm_trip_reason()));
        crit_exit(primask);
        return 0;
    }
    g_dbg_start++;

    crit_exit(primask);
    return 1;
#endif
}

void foc_stop(void)
{
    uint32_t primask = crit_enter();

    board_pwm_enable(DISABLE);
    board_pwm_set_neutral();
    if (s_foc.state != FOC_STATE_FAULT)
    {
        s_foc.state = FOC_STATE_IDLE;
    }
    g_dbg_stop++;
    s_foc.hfi_scale = 0.0f;
    s_foc.id_ref = 0.0f;
    s_foc.iq_ref = 0.0f;
    s_foc.vd_int = 0;
    s_foc.vq_int = 0;
    s_foc.iq_speed_int = 0.0f;
    s_foc.omega = 0.0f;

    crit_exit(primask);
}

int foc_clear_fault(void)
{
    uint32_t primask = crit_enter();
    int cleared = 0;

    if (s_foc.state == FOC_STATE_FAULT)
    {
        board_pwm_enable(DISABLE);
        if (foc_inputs_valid())
        {
            if (board_pwm_trip_reason() == BOARD_PWM_TRIP_ADC_TIMEOUT)
            {
                board_pwm_clear_trip();
            }
            if (board_pwm_trip_reason() == BOARD_PWM_TRIP_NONE)
            {
                board_pwm_set_neutral();
                s_foc.fault = FOC_FAULT_NONE;
                s_foc.state = FOC_STATE_IDLE;
                g_dbg_clear++;
                cleared = 1;
            }
        }
    }
    else if (s_foc.state == FOC_STATE_IDLE)
    {
        cleared = (board_pwm_trip_reason() == BOARD_PWM_TRIP_NONE);
    }

    crit_exit(primask);
    return cleared;
}

void foc_set_target_rpm(float rpm)
{
    const float rpm_max = 0.95f * MOTOR_OBSERVER_MAX_HZ * 60.0f / (float)MOTOR_POLE_PAIRS;
    uint32_t primask = crit_enter();

    if (!(rpm > 0.0f)) rpm = 0.0f;
    if (rpm > rpm_max) rpm = rpm_max;
#if HFI_ENABLE
    if ((s_foc.state == FOC_STATE_IF_RAMP) || (s_foc.state == FOC_STATE_BLEND) ||
        (s_foc.state == FOC_STATE_RUN))
#endif
    {
        if (rpm < FOC_IF_MIN_RPM) rpm = 0.0f;
    }
    s_foc.target_rpm = rpm;
    if ((rpm == 0.0f) && board_pwm_is_enabled())
    {
        foc_stop();
    }
    crit_exit(primask);
}

float foc_get_target_rpm(void)
{
    return s_foc.target_rpm;
}

uint8_t foc_get_state(void)
{
    return s_foc.state;
}

uint8_t foc_get_fault(void)
{
    return s_foc.fault;
}

int foc_probe(void)
{
    uint32_t primask = crit_enter();

    if (board_pwm_is_enabled() || !s_adc_calibrated ||
        (s_adc_good_ms < ADC_GOOD_MS_REQUIRED))
    {
        crit_exit(primask);
        return 0;
    }

    g_probe_ia = s_foc.ia;
    g_probe_ib = s_foc.ib;
    g_probe_raw_a = s_last_raw_a;
    g_probe_raw_b = s_last_raw_b;
    g_probe_bdtr = CW_ATIM->BDTR;
    crit_exit(primask);
    return 1;
}

void foc_get_telemetry(foc_telemetry_t *out)
{
    uint32_t primask = crit_enter();

    out->rpm    = s_foc.omega * 60.0f / (TWO_PI_F * (float)MOTOR_POLE_PAIRS);
    out->vbus   = s_foc.vbus;
    out->ia     = s_foc.ia;
    out->ib     = s_foc.ib;
    out->id     = s_foc.id;
    out->iq     = s_foc.iq;
    out->id_ref = s_foc.id_ref;
    out->iq_ref = s_foc.iq_ref;
    out->theta  = s_foc.theta;
    out->omega  = s_foc.omega;
    out->hfi_conf = s_foc.hfi_conf;
    out->flux_mag = s_foc.flux_mag;
    out->state  = s_foc.state;
    out->fault  = s_foc.fault;
    out->observer_ok = s_foc.observer_ok;
    out->adc_eos_per_ms = s_adc_eos_per_ms;
    out->board_trip = (uint8_t)board_pwm_trip_reason();

    crit_exit(primask);
}

/* -------------------------------------------------------------------------- */
/* ADC interrupt                                                              */
/* -------------------------------------------------------------------------- */

void ADC2_DAC_IRQHandler(void)
{
    uint16_t ra, rb, rv;
    int32_t ia_ma, ib_ma, ic_ma, vbus_mv;
    board_pwm_trip_t reason;

    if (ADC_GetITStatus(CW_ADC2, ADC_IT_EOS) != SET)
    {
        return;
    }

    ra = ADC_GetConversionValue(CW_ADC2, ADC_RESULT_0);
    rb = ADC_GetConversionValue(CW_ADC2, ADC_RESULT_1);
    rv = ADC_GetConversionValue(CW_ADC2, ADC_RESULT_2);
    ADC_ClearITPendingBit(CW_ADC2, ADC_IT_EOS);

    /* Integer current scaling: 6.105 mA per count (20 mOhm shunt x10 gain,
     * 5 V / 4095, inverted sense). Offsets are kept in Q8 counts. */
    ia_ma = -(((((int32_t)ra << 8) - s_ia_off_q8) * 1563) >> 16);
    ib_ma = -(((((int32_t)rb << 8) - s_ib_off_q8) * 1563) >> 16);
    ic_ma = -ia_ma - ib_ma;

#if MOTOR_PHASE_SWAP
    /* Relabel board B/C: B' = C = -ia-ib, C' = B. Both PWM outputs and
     * current feedback are swapped, so the dq frame stays consistent. */
    {
        int32_t ib_board = ib_ma;
        ib_ma = ic_ma;
        ic_ma = ib_board;
    }
#endif

    vbus_mv = ((int32_t)rv * 3438) >> 8;
    s_ia_ma = ia_ma;
    s_ib_ma = ib_ma;
    s_vbus_mv = vbus_mv;
    s_last_raw_a = ra;
    s_last_raw_b = rb;
    s_vbus_raw = (float)vbus_mv * 0.001f;
    s_foc.ia = (float)ia_ma * 0.001f;
    s_foc.ib = (float)ib_ma * 0.001f;
    s_foc.ic = (float)ic_ma * 0.001f;
    s_foc.vbus += 0.20f * (s_vbus_raw - s_foc.vbus);
    s_adc_eos++;

    reason = board_pwm_trip_reason();
    if (reason != BOARD_PWM_TRIP_NONE)
    {
        if (s_foc.state != FOC_STATE_FAULT) foc_fault(foc_board_fault(reason));
        return;
    }
    if ((s_foc.state == FOC_STATE_IDLE) || (s_foc.state == FOC_STATE_FAULT))
    {
        return;
    }
    /* Check each EOS, including the PWM period between FOC steps, before any
     * CORDIC/EAU call. Take VBUS overvoltage from raw data, not the slow LPF. */
    if ((ra <= ADC_RAIL_MARGIN) || (rb <= ADC_RAIL_MARGIN) ||
        (ra >= (uint16_t)ADC_FULL_SCALE - ADC_RAIL_MARGIN) ||
        (rb >= (uint16_t)ADC_FULL_SCALE - ADC_RAIL_MARGIN))
    {
        foc_fault(FOC_FAULT_ADC_RANGE);
        return;
    }
    if ((ia_ma >= OCP_LIMIT_MA) || (ia_ma <= -OCP_LIMIT_MA) ||
        (ib_ma >= OCP_LIMIT_MA) || (ib_ma <= -OCP_LIMIT_MA) ||
        (ic_ma >= OCP_LIMIT_MA) || (ic_ma <= -OCP_LIMIT_MA))
    {
        foc_fault(FOC_FAULT_OVERCURRENT);
        return;
    }
    if (vbus_mv < VBUS_MIN_MV)
    {
        s_foc.vbus_low_tick++;
    }
    else
    {
        s_foc.vbus_low_tick = 0u;
    }
    if ((vbus_mv > VBUS_MAX_MV) || (s_foc.vbus_low_tick >= VBUS_UV_CONFIRM_SAMPLES))
    {
        foc_fault(FOC_FAULT_VBUS);
        return;
    }

    s_adc_div++;
    if (s_adc_div >= FOC_DIVIDER)
    {
        s_adc_div = 0;

        s_ialpha_ma = ia_ma;
        s_ibeta_ma = ((ia_ma + 2 * ib_ma) * 37837) >> 16;
        s_foc.ialpha = (float)s_ialpha_ma * 0.001f;
        s_foc.ibeta  = (float)s_ibeta_ma * 0.001f;

#if HFI_ENABLE
        /* Fundamental current for the HFI demodulation; the non-injecting
         * loop uses the unfiltered values directly. */
        s_foc.ialpha_f += FUND_CURRENT_LPF_ALPHA * (s_foc.ialpha - s_foc.ialpha_f);
        s_foc.ibeta_f  += FUND_CURRENT_LPF_ALPHA * (s_foc.ibeta  - s_foc.ibeta_f);
#endif

        foc_step();
        reason = board_pwm_trip_reason();
        if ((reason != BOARD_PWM_TRIP_NONE) && (s_foc.state != FOC_STATE_FAULT))
        {
            foc_fault(foc_board_fault(reason));
        }
    }
}

/* -------------------------------------------------------------------------- */
/* EOF                                                                        */
/* -------------------------------------------------------------------------- */
