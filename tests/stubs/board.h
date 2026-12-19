#ifndef TEST_BOARD_H
#define TEST_BOARD_H

#include <stdint.h>
#include "params.h"

typedef enum { DISABLE, ENABLE } FunctionalState;
typedef enum { RESET, SET } FlagStatus;
typedef enum {
    BOARD_PWM_TRIP_NONE,
    BOARD_PWM_TRIP_ADC_TIMEOUT,
    BOARD_PWM_TRIP_CORDIC,
    BOARD_PWM_TRIP_EAU,
    BOARD_PWM_TRIP_HARDFAULT,
    BOARD_PWM_TRIP_OPA,
    BOARD_PWM_TRIP_ATIM
} board_pwm_trip_t;

typedef struct { uint32_t BDTR; } test_atim_t;
extern test_atim_t test_atim;
#define CW_ATIM (&test_atim)
#define CW_ADC2 2
#define ADC_IT_EOS 2
#define ADC_RESULT_0 0
#define ADC_RESULT_1 1
#define ADC_RESULT_2 2

uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __set_PRIMASK(uint32_t);
void board_pwm_enable(FunctionalState);
int board_pwm_is_enabled(void);
void board_pwm_set_neutral(void);
void board_pwm_set_duty(float, float, float);
void board_pwm_set_duty_counts(uint32_t, uint32_t, uint32_t);
void board_pwm_trip(board_pwm_trip_t);
board_pwm_trip_t board_pwm_trip_reason(void);
int board_pwm_clear_trip(void);
void board_delay_ms(uint32_t);
float board_step_dt(void);
int board_adc_read_blocking(uint16_t *, uint16_t *, uint16_t *);
void board_adc_enable_irq(void);
void board_adc_suspend_trigger(void);
void board_adc_resume_trigger(void);
void board_opamp_rezero(void);
uint16_t ADC_GetConversionValue(int, int);
FlagStatus ADC_GetITStatus(int, int);
void ADC_ClearITPendingBit(int, int);

#endif

