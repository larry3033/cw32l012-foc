/**
 * @file    board.h
 * @brief   CW32L012 "FOC TEST" board support.
 */
#ifndef __BOARD_H
#define __BOARD_H

#include <stdint.h>
#include "cw32l012.h"
#include "cw32l012_gpio.h"
#include "cw32l012_sysctrl.h"
#include "cw32l012_systick.h"
#include "cw32l012_atim.h"
#include "cw32l012_adc.h"
#include "cw32l012_opa.h"
#include "cw32l012_uart.h"
#include "system_cw32l012.h"
#include "params.h"

#ifdef __cplusplus
extern "C" {
#endif

void board_clock_init(void);
void board_gpio_init(void);
void board_opamp_init(void);
/* Re-trim both OPA offsets; only valid with the bridge disabled. */
void board_opamp_rezero(void);
void board_adc_init(void);
void board_adc_enable_irq(void);
void board_adc_disable_irq(void);
/* Quiet window for foreground zero calibration: stops the PWM-triggered
 * conversions/IRQ, then restores them. */
void board_adc_suspend_trigger(void);
void board_adc_resume_trigger(void);
typedef enum
{
    BOARD_PWM_TRIP_NONE = 0,
    BOARD_PWM_TRIP_ADC_TIMEOUT,
    BOARD_PWM_TRIP_CORDIC,
    BOARD_PWM_TRIP_EAU,
    BOARD_PWM_TRIP_HARDFAULT,
    BOARD_PWM_TRIP_OPA,
    BOARD_PWM_TRIP_ATIM
} board_pwm_trip_t;

void board_pwm_init(void);
void board_pwm_enable(FunctionalState state);
int board_pwm_is_enabled(void);
void board_pwm_set_duty(float da, float db, float dc);
/* Same, but with pre-computed compare counts (integer control path). */
void board_pwm_set_duty_counts(uint32_t ca, uint32_t cb, uint32_t cc);
void board_pwm_set_neutral(void);
/* Trip forces PWM off and prevents re-enabling until explicitly cleared.
 * Only ADC timeout is clearable without reset. Caller must confirm recovery. */
void board_pwm_trip(board_pwm_trip_t reason);
board_pwm_trip_t board_pwm_trip_reason(void);
int board_pwm_clear_trip(void);

/* Optional application callback, called by BTIM1 at 1 ms, priority 0.
 * Must be bounded, integer-only and never wait on ADC/control IRQs. */
void foc_safety_tick(void);

void board_led_write(int on);
void board_led_toggle(void);

/* Bounded single conversion of the 3-channel sequence A/B/VBUS.
 * Only before PWM-triggered ADC interrupt starts. Returns 1 on success;
 * returns 0 on timeout without writing any result. */
int board_adc_read_blocking(uint16_t *ia, uint16_t *ib, uint16_t *vbus);

void board_delay_ms(uint32_t ms);
uint32_t board_millis(void);
/* Measured time since the previous call, in seconds (SysTick based). Used by
 * the FOC loop instead of the nominal 100 us when the ISR runs slower. */
float board_step_dt(void);

#ifdef __cplusplus
}
#endif

#endif /* __BOARD_H */
