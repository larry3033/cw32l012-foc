/**
 * @file    board.c
 * @brief   CW32L012 "FOC TEST" board support.
 *
 * Pin map (schematic SCH_Schematic10_1-P1):
 *   PB05 / PA15 : ATIM_CH1 / CH1N -> EG3033 HIN1 / LIN1 (phase A)
 *   PB06 / PB03 : ATIM_CH2 / CH2N -> EG3033 HIN2 / LIN2 (phase B)
 *   PB07 / PB04 : ATIM_CH3 / CH3N -> EG3033 HIN3 / LIN3 (phase C)
 *   PA06/PA07/PB00 : OPA1 INP2/INN2/OUT -> ADC2_IN3 (phase A current)
 *   PA04/PA05/PB01 : OPA2 INP1/INN1/OUT -> ADC2_IN4 (phase B current)
 *   PA08           : ADC2_IN5, VBUS divider 10k/1k
 *   PC13           : LED, active low
 *   PA14 / PA13    : UART1 TX / RX
 */

#include "board.h"
#include "cw32l012_btim.h"
#include "cw32l012_flash.h"
#include <math.h>

#define BOARD_ADC_POLL_LIMIT   4096u
#define BOARD_OPA_POLL_LIMIT   4096u
#define BOARD_ATIM_POLL_LIMIT  2048u

static volatile board_pwm_trip_t s_pwm_trip;
static volatile uint8_t s_pwm_ready;

/* System SysTick_Handler is strong and has no callback. Reserve BTIM1
 * instead; it shares no ISR with the ADC or UART. */
__WEAK void foc_safety_tick(void)
{
}

static void board_safety_timer_init(void)
{
    const uint32_t pclk = SystemCoreClock >> CW_SYSCTRL->CR0_f.PCLKPRS;
    BTIM_TimeBaseInitTypeDef timer = {0};

    /* BTIM internal clock is PCLK. T = (PSC+1)*(ARR+1)/PCLK. */
    timer.BTIM_Mode = BTIM_MODE_TIMER;
    timer.BTIM_CountMode = BTIM_COUNT_MODE_REPETITIVE;
    timer.BTIM_Prescaler = (uint16_t)(pclk / 1000000u - 1u);
    timer.BTIM_Period = 999u;
    BTIM_TimeBaseInit(CW_BTIM1, &timer);
    CW_BTIM1->CNT = 0u;
    BTIM_GenerateEvent(CW_BTIM1, BTIM_EVENTSOURCE_UPDATE);
    CW_BTIM1->ICR = 0u; /* clear-on-zero; this timer uses only update */
    CW_BTIM1->DIER = BTIM_DIER_UIE_Msk;
    NVIC_SetPriority(BTIM1_IRQn, 0u); /* preempts ADC2/DAC (1) and UART1 (2) */
    NVIC_ClearPendingIRQ(BTIM1_IRQn);
    NVIC_EnableIRQ(BTIM1_IRQn);
    BTIM_Cmd(CW_BTIM1, ENABLE);
}

void BTIM1_IRQHandler(void)
{
    if ((CW_BTIM1->ISR & BTIM_ISR_UIF_Msk) != 0u)
    {
        CW_BTIM1->ICR = 0u;
        foc_safety_tick();
    }
}

/* -------------------------------------------------------------------------- */
/* Clock / GPIO                                                               */
/* -------------------------------------------------------------------------- */

void board_clock_init(void)
{
    if (SYSCTRL_HSI_Enable(SYSCTRL_HSIOSC_DIV1) != 0)   /* HSI = 96 MHz */
    {
        board_pwm_trip(BOARD_PWM_TRIP_ATIM);
    }

    /* CW32L012's SystemCoreClockUpdate() is a stub that always writes 4 MHz.
     * The HSI is actually 96 MHz here, so set the real value explicitly.
     * Otherwise SysTick/UART are 24x too fast. */
    SystemCoreClock = SYS_CLOCK_HZ;             /* 96 MHz */

    /* The library only programs the 3 flash wait states for 96 MHz. Without
     * prefetch/cache the core stalls on nearly every instruction fetch, which
     * makes the soft-float FOC step several times slower than the 100 us
     * budget. Enable both explicitly. */
    CW_SYSCTRL->AHBEN |= SYSCTRL_KEY | SYSCTRL_AHBEN_FLASH_Msk;
    FLASH_CacheCmd(DISABLE);                    /* drop anything stale */
    FLASH_PrefetchCmd(ENABLE);
    FLASH_CacheCmd(ENABLE);

    InitTick(SystemCoreClock);                  /* 1 ms SysTick */

}

void board_gpio_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __SYSCTRL_GPIOA_CLK_ENABLE();
    __SYSCTRL_GPIOB_CLK_ENABLE();
    __SYSCTRL_GPIOC_CLK_ENABLE();

    /* LED: 5V -> 10k -> LED -> PC13, so low = on. */
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.IT   = GPIO_IT_NONE;
    gpio.Pins = LED_PIN;
    GPIO_Init(LED_PORT, &gpio);
    board_led_write(0);

    /* Preload low before enabling output. Remain GPIO until ATIM has
     * MOE=0 and actively drives the same off state. */
    gpio.Pins = GPIO_PIN_15;                    /* PA15 / AL */
    GPIO_WritePin(CW_GPIOA, gpio.Pins, GPIO_Pin_RESET);
    GPIO_Init(CW_GPIOA, &gpio);

    gpio.Pins = GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5 |
                GPIO_PIN_6 | GPIO_PIN_7;        /* BL, CL, AH, BH, CH */
    GPIO_WritePin(CW_GPIOB, gpio.Pins, GPIO_Pin_RESET);
    GPIO_Init(CW_GPIOB, &gpio);

    /* Analog pins used by the two internal op-amps and VBUS. */
    AFx_OPA1INP2_PA06();
    AFx_OPA1INN2_PA07();
    AFx_OPA1OUT_PB00();
    AFx_OPA2INP1_PA04();
    AFx_OPA2INN1_PA05();
    AFx_OPA2OUT_PB01();
    PA08_ANALOG_ENABLE();
}

void board_led_write(int on)
{
#if LED_ACTIVE_LOW
    GPIO_WritePin(LED_PORT, LED_PIN, on ? GPIO_Pin_RESET : GPIO_Pin_SET);
#else
    GPIO_WritePin(LED_PORT, LED_PIN, on ? GPIO_Pin_SET : GPIO_Pin_RESET);
#endif
}

void board_led_toggle(void)
{
    GPIO_TogglePin(LED_PORT, LED_PIN);
}

/* -------------------------------------------------------------------------- */
/* Operational amplifiers                                                     */
/* -------------------------------------------------------------------------- */

/* Software level-calibration mode: the caller owns the calibration time. The
 * manual asks for >= 10 us and the official/reference demo holds START for a
 * fixed delay. AZRUN is only asserted in the trigger-calibration mode, so the
 * old polling loop here stopped the trim immediately (leaving a zero that
 * drifted afterwards). */
static int board_opamp_zero(OPA_TypeDef *opa)
{
    OPA_AutoZeroSoft_Start(opa);
    board_delay_ms(1);              /* manual: >= 10 us; 1 ms for margin */
    OPA_AutoZeroSoft_Stop(opa);
    board_delay_ms(1);              /* >= 10 us recovery after stopping trim */
    return 1;
}

/* Re-trim both OPA offsets. Only safe with the bridge disabled. */
void board_opamp_rezero(void)
{
    (void)board_opamp_zero(CW_OPA1);
    (void)board_opamp_zero(CW_OPA2);
}

void board_opamp_init(void)
{
    OPA_InitTypeDef opa = {0};

    __SYSCTRL_OPA_CLK_ENABLE();

    /* OPA1: external network on PA06/PA07, output PB00.
     * OPAOut = 2.5 V + 10 * Vshunt */
    opa.InputP  = OPA_INPUT_INP2;               /* PA06 */
    opa.InputN  = OPA_INPUT_INN2;               /* PA07 */
    opa.Bias    = OPA_BIAS_8UA_4US;
    opa.PgaGain = OPA_PGA_GAIN2;                /* unused in standalone mode */
    opa.WorkMode = OPA_WORKMODE_STANDALONE;
    OPA_Init(CW_OPA1, &opa);
    OPA_Start(CW_OPA1);

    /* OPA2: external network on PA04/PA05, output PB01. */
    opa.InputP  = OPA_INPUT_INP1;               /* PA04 */
    opa.InputN  = OPA_INPUT_INN1;               /* PA05 */
    opa.Bias    = OPA_BIAS_8UA_4US;
    opa.PgaGain = OPA_PGA_GAIN2;
    opa.WorkMode = OPA_WORKMODE_STANDALONE;
    OPA_Init(CW_OPA2, &opa);
    OPA_Start(CW_OPA2);

    /* Internal offset trim. The external 2.5 V bias is not affected. */
    board_opamp_rezero();
}

/* -------------------------------------------------------------------------- */
/* ADC                                                                        */
/* -------------------------------------------------------------------------- */

void board_adc_init(void)
{
    ADC_InitTypeDef adc = {0};

    __SYSCTRL_ADC_CLK_ENABLE();

    /* PCLK 96 MHz / 2 = 48 MHz. Sequence: IA, IB, VBUS. */
    adc.ADC_ClkDiv      = ADC_Clk_Div2;
    adc.ADC_ConvertMode = ADC_ConvertMode_Once;
    adc.ADC_SlaveMod    = ADC_SlaveMode_Disable;
    adc.ADC_SQREns      = ADC_SqrEns0to2;

    adc.ADC_IN0.ADC_InputChannel = ADC_InputCH3;   /* PB00 / OPA1OUT */
    adc.ADC_IN0.ADC_SampTime     = ADC_SampTime12Clk;

    adc.ADC_IN1.ADC_InputChannel = ADC_InputCH4;   /* PB01 / OPA2OUT */
    adc.ADC_IN1.ADC_SampTime     = ADC_SampTime12Clk;

    adc.ADC_IN2.ADC_InputChannel = ADC_InputCH5;  /* PA08 / VBUS */
    adc.ADC_IN2.ADC_SampTime     = ADC_SampTime30Clk;

    ADC_Init(CW_ADC2, &adc);
    ADC_ClearITPendingAll(CW_ADC2);
    ADC_Enable(CW_ADC2);
}

void board_adc_enable_irq(void)
{
    /* ADC triggers on the rising edge of ATIM OC4REFC only. CH4 PWM2
     * produces one rising edge near the center of the low-side window. */
    ADC_ExtTrigCfg(CW_ADC2, ADC_TRIG_ATIMOC4REFC, ENABLE);

    ADC_ClearITPendingAll(CW_ADC2);
    ADC_ITConfig(CW_ADC2, ADC_IT_EOS, ENABLE);
    NVIC_SetPriority(ADC2_DAC_IRQn, 1);
    NVIC_EnableIRQ(ADC2_DAC_IRQn);
}

void board_adc_disable_irq(void)
{
    ADC_ITConfig(CW_ADC2, ADC_IT_EOS, DISABLE);
    NVIC_DisableIRQ(ADC2_DAC_IRQn);
}

/* Stop the PWM-triggered conversions so the foreground can run a quiet,
 * software-started 3-channel sequence for zero-offset calibration. */
void board_adc_suspend_trigger(void)
{
    board_adc_disable_irq();
    ADC_ExtTrigCfg(CW_ADC2, ADC_TRIG_ATIMOC4REFC, DISABLE);
    ADC_ClearITPendingAll(CW_ADC2);
}

void board_adc_resume_trigger(void)
{
    ADC_ClearITPendingAll(CW_ADC2);
    ADC_ExtTrigCfg(CW_ADC2, ADC_TRIG_ATIMOC4REFC, ENABLE);
    board_adc_enable_irq();
}

int board_adc_read_blocking(uint16_t *ia, uint16_t *ib, uint16_t *vbus)
{
    uint32_t remaining = BOARD_ADC_POLL_LIMIT;

    ADC_ClearITPendingAll(CW_ADC2);
    ADC_SoftwareStartConvCmd(CW_ADC2, ENABLE);
    while (((CW_ADC2->ISR & ADC_ISR_EOS_Msk) == 0u) && (--remaining != 0u))
    {
    }
    ADC_SoftwareStartConvCmd(CW_ADC2, DISABLE);
    ADC_ClearITPendingAll(CW_ADC2);
    if (remaining == 0u)
    {
        board_pwm_trip(BOARD_PWM_TRIP_ADC_TIMEOUT);
        return 0;
    }

    *ia   = ADC_GetConversionValue(CW_ADC2, ADC_RESULT_0);
    *ib   = ADC_GetConversionValue(CW_ADC2, ADC_RESULT_1);
    *vbus = ADC_GetConversionValue(CW_ADC2, ADC_RESULT_2);
    return 1;
}

/* -------------------------------------------------------------------------- */
/* PWM                                                                        */
/* -------------------------------------------------------------------------- */

static void board_pwm_force_off(void)
{
    /* Also safe before PWM initialization: do not access a clock-gated ATIM. */
    if ((CW_SYSCTRL->APBEN1 & SYSCTRL_APBEN1_ATIM_Msk) != 0u)
    {
        CW_ATIM->BDTR &= ~ATIM_BDTR_MOE_Msk;
        __DSB();
    }
}

void board_pwm_trip(board_pwm_trip_t reason)
{
    const uint32_t primask = __get_PRIMASK();

    if (reason == BOARD_PWM_TRIP_NONE)
    {
        return;
    }
    __disable_irq();
    board_pwm_force_off();
    /* A terminal fault must supersede a recoverable sampling fault. */
    if ((s_pwm_trip == BOARD_PWM_TRIP_NONE) ||
        (s_pwm_trip == BOARD_PWM_TRIP_ADC_TIMEOUT))
    {
        s_pwm_trip = reason;
    }
    __set_PRIMASK(primask);
}

board_pwm_trip_t board_pwm_trip_reason(void)
{
    return s_pwm_trip;
}

int board_pwm_is_enabled(void)
{
    return ((CW_SYSCTRL->APBEN1 & SYSCTRL_APBEN1_ATIM_Msk) != 0u) &&
           ((CW_ATIM->BDTR & ATIM_BDTR_MOE_Msk) != 0u);
}

int board_pwm_clear_trip(void)
{
    const uint32_t primask = __get_PRIMASK();
    int ok;

    __disable_irq();
    if ((s_pwm_trip == BOARD_PWM_TRIP_ADC_TIMEOUT) && !board_pwm_is_enabled())
    {
        s_pwm_trip = BOARD_PWM_TRIP_NONE;
    }
    ok = (s_pwm_trip == BOARD_PWM_TRIP_NONE);
    __set_PRIMASK(primask);
    return ok;
}

void board_pwm_init(void)
{
    ATIM_InitTypeDef atim = {0};
    ATIM_OCInitTypeDef oc = {0};

    __SYSCTRL_ATIM_CLK_ENABLE();
    board_pwm_force_off();

    atim.BufferState       = ENABLE;
    atim.CounterAlignedMode = ATIM_COUNT_ALIGN_MODE_CENTER_BOTH;
    atim.CounterDirection  = ATIM_COUNTING_UP;
    atim.CounterOPMode     = ATIM_OP_MODE_REPETITIVE;
    atim.Prescaler         = 0;
    atim.ReloadValue       = PWM_ARR;
    atim.RepetitionCounter = 0;
    ATIM_Init(&atim);

    oc.BufferState  = ENABLE;
    oc.OCComplement = ENABLE;
    oc.OCFastMode   = DISABLE;
    oc.OCMode       = ATIM_OCMODE_PWM1;
    oc.OCPolarity   = ATIM_OCPOLARITY_NONINVERT;
    ATIM_OC1Init(&oc);
    ATIM_OC2Init(&oc);
    ATIM_OC3Init(&oc);

    /* Internal ADC trigger; no GPIO is assigned to CH4. The compare is
     * interior to the count range: one rising edge on the up-count. */
    oc.OCComplement = DISABLE;
    oc.BufferState  = DISABLE;
    oc.OCMode       = ATIM_OCMODE_PWM2;
    ATIM_OC4Init(&oc);
    ATIM_SetCompare4((uint16_t)(PWM_ARR - 1u));

    /* Gate-driver inputs are active-high, both normal and complementary.
     * Keep the timer driving low with MOE=0, and disable automatic re-arm. */
    CW_ATIM->CR2 &= ~(ATIM_CR2_OIS1_Msk | ATIM_CR2_OIS1N_Msk |
                      ATIM_CR2_OIS2_Msk | ATIM_CR2_OIS2N_Msk |
                      ATIM_CR2_OIS3_Msk | ATIM_CR2_OIS3N_Msk);
    CW_ATIM->CCER &= ~(ATIM_CCER_CC1P_Msk | ATIM_CCER_CC1NP_Msk |
                       ATIM_CCER_CC2P_Msk | ATIM_CCER_CC2NP_Msk |
                       ATIM_CCER_CC3P_Msk | ATIM_CCER_CC3NP_Msk);
    /* Only the documented internal HardFault/LockUp system Break source.
     * There is no verified board BKIN or comparator overcurrent route. */
    CW_ATIM->AF1 &= ~(ATIM_AF1_BKINE_Msk | ATIM_AF1_BKVC1E_Msk |
                      ATIM_AF1_BKVC2E_Msk | ATIM_AF1_BKVC3E_Msk |
                      ATIM_AF1_BKVC4E_Msk);
    CW_ATIM->BDTR = (CW_ATIM->BDTR & ~(ATIM_BDTR_MOE_Msk | ATIM_BDTR_AOE_Msk |
                       ATIM_BDTR_BK2E_Msk | ATIM_BDTR_BKF_Msk)) |
                       ATIM_BDTR_OSSI_Msk | ATIM_BDTR_OSSR_Msk |
                       ATIM_BDTR_BKE_Msk | ATIM_BDTR_BKP_Msk;
    CW_SYSCTRL->CR2 |= SYSCTRL_KEY | SYSCTRL_CR2_CLLBRKEN_Msk;

    board_pwm_set_neutral();
    ATIM_SetPWMDeadtime((int16_t)PWM_DEADTIME_COUNTS,
                        (int16_t)PWM_DEADTIME_COUNTS,
                        DISABLE);
    /* Initialize the timer's shadows once, while stopped and off. UG is
     * not used at runtime because it can reset the counter and phase. */
    CW_ATIM->EGR = ATIM_EGR_UG_Msk;
    CW_ATIM->ICR = ~ATIM_ISR_UIF_Msk;

    ATIM_CH1Config(ENABLE);
    ATIM_CH2Config(ENABLE);
    ATIM_CH3Config(ENABLE);
    ATIM_CH4Config(ENABLE);

    /* Hand off from GPIO-low only after ATIM off-state is configured. */
    PB05_AFx_ATIMCH1();
    PA15_AFx_ATIMCH1N();
    PB06_AFx_ATIMCH2();
    PB03_AFx_ATIMCH2N();
    PB07_AFx_ATIMCH3();
    PB04_AFx_ATIMCH3N();
    s_pwm_ready = 1u;
    ATIM_Cmd(ENABLE);
    board_safety_timer_init();
}

void board_pwm_enable(FunctionalState state)
{
    const uint32_t primask = __get_PRIMASK();
    uint32_t remaining = BOARD_ATIM_POLL_LIMIT;

    __disable_irq();
    if (state == DISABLE)
    {
        board_pwm_force_off();
    }
    else if (s_pwm_ready && (s_pwm_trip == BOARD_PWM_TRIP_NONE) &&
             !board_pwm_is_enabled())
    {
        /* Wait for a natural update after staging duties, so stale active
         * compares cannot appear when MOE rises. No software UG here. */
        CW_ATIM->ICR = ~ATIM_ISR_UIF_Msk;
        while (((CW_ATIM->ISR & ATIM_ISR_UIF_Msk) == 0u) && (--remaining != 0u))
        {
        }
        if ((CW_ATIM->ISR & ATIM_ISR_SBIF_Msk) != 0u)
        {
            board_pwm_trip(BOARD_PWM_TRIP_HARDFAULT);
        }
        else if (remaining == 0u)
        {
            board_pwm_trip(BOARD_PWM_TRIP_ATIM);
        }
        else
        {
            CW_ATIM->BDTR |= ATIM_BDTR_MOE_Msk;
            if (!board_pwm_is_enabled())
            {
                board_pwm_trip(BOARD_PWM_TRIP_ATIM);
            }
        }
    }
    __set_PRIMASK(primask);
}

void board_pwm_set_duty_counts(uint32_t ca, uint32_t cb, uint32_t cc)
{
    const uint32_t primask = __get_PRIMASK();

    if (ca > PWM_ARR) ca = PWM_ARR;
    if (cb > PWM_ARR) cb = PWM_ARR;
    if (cc > PWM_ARR) cc = PWM_ARR;

    __disable_irq();
    if (s_pwm_trip == BOARD_PWM_TRIP_NONE)
    {
        CW_ATIM->CR1 |= ATIM_CR1_UDIS_Msk;
        CW_ATIM->CCR1 = ca;
        CW_ATIM->CCR2 = cb;
        CW_ATIM->CCR3 = cc;
        CW_ATIM->CR1 &= ~ATIM_CR1_UDIS_Msk;
    }
    __set_PRIMASK(primask);
}

void board_pwm_set_duty(float da, float db, float dc)
{
    uint32_t ca, cb, cc;

    if (!isfinite(da) || !isfinite(db) || !isfinite(dc))
    {
        board_pwm_trip(BOARD_PWM_TRIP_ATIM);
        return;
    }
    if (da < 0.0f) da = 0.0f;
    if (db < 0.0f) db = 0.0f;
    if (dc < 0.0f) dc = 0.0f;
    if (da > 1.0f) da = 1.0f;
    if (db > 1.0f) db = 1.0f;
    if (dc > 1.0f) dc = 1.0f;

    ca = (uint32_t)(da * (float)PWM_ARR + 0.5f);
    cb = (uint32_t)(db * (float)PWM_ARR + 0.5f);
    cc = (uint32_t)(dc * (float)PWM_ARR + 0.5f);

    /* Keep the group update atomic: UDIS blocks a partial transfer if the
     * carrier reaches an update boundary between the writes. */
    board_pwm_set_duty_counts(ca, cb, cc);
}

void board_pwm_set_neutral(void)
{
    board_pwm_set_duty(0.5f, 0.5f, 0.5f);
}

/* -------------------------------------------------------------------------- */
/* Time                                                                       */
/* -------------------------------------------------------------------------- */

uint32_t board_millis(void)
{
    return GetTick();
}

void board_delay_ms(uint32_t ms)
{
    uint32_t start = GetTick();
    while ((GetTick() - start) < ms)
    {
    }
}

float board_step_dt(void)
{
    static uint32_t last;
    uint32_t now = SysTick->VAL;
    uint32_t period = SysTick->LOAD + 1u;
    uint32_t cycles;
    float dt;

    cycles = (last >= now) ? (last - now) : (period - (now - last));
    last = now;
    dt = (float)cycles / (float)SystemCoreClock;
    if ((dt < 2.0e-5f) || (dt > 2.0e-3f))
    {
        dt = 1.0f / (float)FOC_FREQUENCY_HZ;
    }
    return dt;
}


