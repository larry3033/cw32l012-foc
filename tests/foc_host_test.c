/* Host regression with mocked MCU IO; includes the real control implementation. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdint.h>
#include "board.h"
#include "../user/src/foc.c"

static uint32_t irq_mask;
static int pwm_enabled, adc_irq_enabled, adc_cal_success = 1;
static int pretend_no_arm;
static uint16_t adc[3] = {2048, 2048, 893};
static board_pwm_trip_t board_trip;
test_atim_t test_atim;

uint32_t __get_PRIMASK(void) { return irq_mask; }
void __disable_irq(void) { irq_mask = 1; }
void __set_PRIMASK(uint32_t mask) { irq_mask = mask; }
void board_pwm_enable(FunctionalState on)
{
    pwm_enabled = (on == ENABLE) && !board_trip && !pretend_no_arm;
}
int board_pwm_is_enabled(void) { return pwm_enabled; }
void board_pwm_set_neutral(void) {}
void board_pwm_set_duty(float da, float db, float dc)
{
    assert(da >= 0 && da <= 1 && db >= 0 && db <= 1 && dc >= 0 && dc <= 1);
}
void board_pwm_set_duty_counts(uint32_t ca, uint32_t cb, uint32_t cc)
{
    assert(ca <= 2399u && cb <= 2399u && cc <= 2399u);
}
void board_pwm_trip(board_pwm_trip_t reason) { pwm_enabled = 0; board_trip = reason; }
board_pwm_trip_t board_pwm_trip_reason(void) { return board_trip; }
int board_pwm_clear_trip(void)
{
    if (!pwm_enabled && board_trip == BOARD_PWM_TRIP_ADC_TIMEOUT) board_trip = BOARD_PWM_TRIP_NONE;
    return board_trip == BOARD_PWM_TRIP_NONE;
}
void board_delay_ms(uint32_t ms) { (void)ms; }
float board_step_dt(void) { return FOC_DT; }
int board_adc_read_blocking(uint16_t *a, uint16_t *b, uint16_t *v)
{
    if (!adc_cal_success) return 0;
    *a = adc[0]; *b = adc[1]; *v = adc[2];
    return 1;
}
void board_adc_enable_irq(void) { adc_irq_enabled = 1; }
void board_adc_suspend_trigger(void) { adc_irq_enabled = 0; }
void board_adc_resume_trigger(void) { adc_irq_enabled = 1; }
void board_opamp_rezero(void) {}
uint16_t ADC_GetConversionValue(int dev, int rank) { (void)dev; return adc[rank]; }
FlagStatus ADC_GetITStatus(int dev, int flag) { (void)dev; (void)flag; return SET; }
void ADC_ClearITPendingBit(int dev, int flag) { (void)dev; (void)flag; }
void math_init(void) {}
void math_sincos(float angle, float *s, float *c) { *s = sinf(angle); *c = cosf(angle); }
void math_sincos_q15(float angle, int32_t *s, int32_t *c)
{
    *s = (int32_t)(sinf(angle) * 32767.0f);
    *c = (int32_t)(cosf(angle) * 32767.0f);
}
float math_atan2(float y, float x) { return wrap_2pi(atan2f(y, x)); }
float math_sqrt(float x) { return sqrtf(x); }
float math_hypot(float x, float y) { return hypotf(x, y); }

static void samples(unsigned n)
{
    assert(adc_irq_enabled);
    while (n-- != 0) ADC2_DAC_IRQHandler();
    foc_safety_tick();
}

static void test_interlocks(void)
{
    adc_cal_success = 0;
    foc_init();
    assert(foc_get_fault() == FOC_FAULT_ADC_INIT && !adc_irq_enabled);
    assert(!foc_start() && !pwm_enabled && !foc_clear_fault());
    adc_cal_success = 1;
    adc[0] = 0;
    foc_init();
    assert(foc_get_fault() == FOC_FAULT_ADC_INIT && !adc_irq_enabled);
    adc[0] = 2048;
    foc_init();
    assert(!foc_start() && !foc_probe());
    for (unsigned i = 0; i < 5; ++i) samples(10); /* e.g. only one edge per two PWM periods */
    assert(!foc_start());
    samples(20); samples(20); samples(20);
    assert(foc_probe() && !pwm_enabled && g_probe_raw_a == 2048);
#ifdef BRIDGE_TEST
    assert(!foc_start() && !pwm_enabled);
#else
    assert(foc_start() && pwm_enabled && !foc_probe());
    /* One sample, before the control divider fires: 500 counts 閳?3.05 A. */
    adc[0] = 2548;
    ADC2_DAC_IRQHandler();
    assert(!pwm_enabled && foc_get_fault() == FOC_FAULT_OVERCURRENT);
    foc_stop();
    assert(foc_get_state() == FOC_STATE_FAULT && !foc_start() && !foc_clear_fault());
    adc[0] = 2048;
    samples(19); samples(20); samples(20);
    assert(foc_clear_fault() && foc_start());
    samples(0); samples(0);
    assert(!pwm_enabled && board_trip == BOARD_PWM_TRIP_ADC_TIMEOUT);
    foc_poll_fault();
    assert(foc_get_fault() == FOC_FAULT_ADC_TIMING && !foc_clear_fault());
    samples(20); samples(20); samples(20);
    assert(foc_clear_fault() && foc_start());
    adc[2] = 2100; /* > 26 V */
    ADC2_DAC_IRQHandler();
    assert(!pwm_enabled && foc_get_fault() == FOC_FAULT_VBUS);
    adc[2] = 893;
    samples(19); samples(20); samples(20);
    assert(foc_clear_fault() && foc_start());
    foc_set_target_rpm(0);
    assert(!pwm_enabled && !foc_start());
    foc_set_target_rpm(800);
    pretend_no_arm = 1;
    assert(!foc_start() && foc_get_fault() == FOC_FAULT_BOARD);
    pretend_no_arm = 0;
    assert(foc_clear_fault() && foc_start());
    board_pwm_trip(BOARD_PWM_TRIP_CORDIC);
    foc_poll_fault();
    assert(!foc_clear_fault() && !foc_start() && !pwm_enabled);
#endif
}

static void test_synchronous_hfi(void)
{
    foc_t m = {0};
    int locked = 0;
    m.state = FOC_STATE_HFI_CHECK;
    hfi_reset(&m);
    m.hfi_scale = 1.0f;
    for (unsigned i = 0; i < 400; ++i)
    {
        float va = 0, vb = 0;
        hfi_inject(&m, &va, &vb);
        float phase = m.theta_h;
        m.ialpha = 0.1f + 0.774f * cosf(phase - 1.1f);
        m.ibeta = -0.08f + 0.774f * sinf(phase - 1.1f);
        assert(!hfi_update(&m));
    }
    assert(m.hfi_conf < 1.0e-5f);
    for (unsigned i = 0; i < 500; ++i)
    {
        float va = 0, vb = 0;
        hfi_inject(&m, &va, &vb);
        float phase = m.theta_h;
        m.ialpha = 0.774f * cosf(phase - 1.1f) + 0.020f * cosf(0.4f - phase);
        m.ibeta = 0.774f * sinf(phase - 1.1f) + 0.020f * sinf(0.4f - phase);
        locked = hfi_update(&m);
    }
    assert(locked && fabsf(m.hfi_conf - 0.020f) < 1.0e-5f);
    assert(fabsf(wrap_pi(m.theta_hfi - 0.2f)) < 0.02f);
}

static void test_voltage_and_handoff(void)
{
    foc_t m = {0};
    const float omega = TWO_PI_F * MOTOR_OBSERVER_MIN_HZ;
    int qualified = 0;
    m.vbus = 12.0f;
    m.valpha = 20.0f;
    svpwm_apply(&m);
    assert(m.flux_v_clipped && m.va_prev > 0.0f && m.va_prev < 8.0f);
    assert(fabsf(m.vb_prev) < 1.0e-5f);

    flux_reset(&m, 0.0f, omega);
    for (unsigned i = 1; i <= 2500; ++i)
    {
        float theta_mid = omega * ((float)i - 0.5f) * FOC_DT;
        m.va_prev = -MOTOR_FLUX_LINKAGE_WB * omega * sinf(theta_mid);
        m.vb_prev = MOTOR_FLUX_LINKAGE_WB * omega * cosf(theta_mid);
        flux_update(&m);
        if (i > 2000 && m.observer_ok) qualified++;
    }
    assert(qualified > 450 && fabsf(m.omega_flux - omega) < 5.0f);

    s_foc = (foc_t){ .state = FOC_STATE_IF_RAMP, .vbus = 12.0f, .omega = omega };
    board_trip = BOARD_PWM_TRIP_NONE;
    blend_begin(&s_foc, 1);
    foc_step();
    assert(s_foc.state == FOC_STATE_BLEND && s_foc.theta > 0.0f);
    /* No back-EMF at a stopped rotor: the seeded flux must not qualify. */
    for (unsigned i = 0; i <= (unsigned)(FLUX_ACQUIRE_MAX_S / FOC_DT) + 5u; ++i)
    {
        if (s_foc.state == FOC_STATE_FAULT) break;
        assert(s_foc.state == FOC_STATE_BLEND && !s_foc.blend_committed);
        s_foc.va_prev = s_foc.vb_prev = 0.0f;
        foc_step();
    }
    assert(s_foc.state == FOC_STATE_FAULT && s_foc.fault == FOC_FAULT_FLUX_LOST);

    s_foc = (foc_t){ .state = FOC_STATE_IF_RAMP, .vbus = 12.0f, .omega = omega };
    blend_begin(&s_foc, 1);
    for (unsigned i = 1; i <= 10000 && s_foc.state == FOC_STATE_BLEND; ++i)
    {
        float theta_mid = omega * ((float)i - 0.5f) * FOC_DT;
        float prev = s_foc.theta;
        float ia_old = s_foc.ialpha, ib_old = s_foc.ibeta;
        s_foc.ialpha = -MOTOR_IF_CURRENT_A * sinf(omega * (float)i * FOC_DT);
        s_foc.ibeta = MOTOR_IF_CURRENT_A * cosf(omega * (float)i * FOC_DT);
        s_ialpha_ma = (int32_t)(s_foc.ialpha * 1000.0f);
        s_ibeta_ma = (int32_t)(s_foc.ibeta * 1000.0f);
        s_vbus_mv = 12000;
        s_foc.va_prev = -MOTOR_FLUX_LINKAGE_WB * omega * sinf(theta_mid) +
                       0.5f * MOTOR_R_PHASE * (s_foc.ialpha + ia_old) +
                       MOTOR_L_PHASE * (s_foc.ialpha - ia_old) / FOC_DT;
        s_foc.vb_prev = MOTOR_FLUX_LINKAGE_WB * omega * cosf(theta_mid) +
                       0.5f * MOTOR_R_PHASE * (s_foc.ibeta + ib_old) +
                       MOTOR_L_PHASE * (s_foc.ibeta - ib_old) / FOC_DT;
        foc_step();
        assert(fabsf(wrap_pi(s_foc.theta - prev)) < 0.15f);
    }
    if (s_foc.state != FOC_STATE_RUN || !s_foc.observer_ok)
    {
        fprintf(stderr, "handoff st=%u flt=%u ok=%u commit=%u confirm=%lu ramp=%lu post=%lu\n",
                s_foc.state, s_foc.fault, s_foc.observer_ok, s_foc.blend_committed,
                (unsigned long)s_foc.blend_confirm_tick, (unsigned long)s_foc.blend_ramp_tick,
                (unsigned long)s_foc.blend_post_tick);
    }
    assert(s_foc.state == FOC_STATE_RUN && s_foc.observer_ok);

    s_foc = (foc_t){ .state = FOC_STATE_HFI_RUN, .vbus = 12.0f,
                     .omega = omega, .omega_hfi = omega, .target_rpm = 800.0f };
    blend_begin(&s_foc, 0);
    s_foc.blend_committed = 1;
    foc_step();
    unsigned phase_index = s_foc.hfi_phase_idx;
    float last_scale = s_foc.hfi_scale;
    foc_step();
    assert(s_foc.hfi_scale < last_scale && s_foc.hfi_scale > 0.0f);
    assert(s_foc.hfi_phase_idx != phase_index);
}

int main(void)
{
    test_interlocks();
    test_synchronous_hfi();
    test_voltage_and_handoff();
    puts("FOC host regressions passed");
    return 0;
}


