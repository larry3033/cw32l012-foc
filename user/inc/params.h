/**
 * @file    params.h
 * @brief   Hardware and motor parameters for the CW32L012 sensorless FOC ESC.
 *
 * Board: "FOC TEST" / cw32minifoc
 *   MCU      : CW32L012C8U6 (LQFP48, 64 KB flash, 8 KB RAM)
 *   Gate drv : EG3033 (3-phase P/N MOS driver, HIN/LIN active high)
 *   Power    : NCE30D2519K complementary N+P MOSFETs, 30 V
 *   Shunts   : 20 mOhm low-side, phase A/B measured, C reconstructed
 *
 * IMPORTANT: The defaults below are a safe starting point, not a guarantee.
 *            Tune MOTOR_* for the actual motor before running under load.
 */
#ifndef __PARAMS_H
#define __PARAMS_H

/* -------------------------------------------------------------------------- */
/* Application                                                                */
/* -------------------------------------------------------------------------- */
#ifndef APP_AUTO_START
#define APP_AUTO_START              0       /* 1: start automatically when VBUS is valid */
#endif
#define APP_AUTO_START_DELAY_MS     1500u
#define APP_TARGET_RPM_DEFAULT      800.0f  /* mechanical RPM */
#define APP_TELEMETRY_MS            200u
#define APP_UART_BAUD               115200u

/* -------------------------------------------------------------------------- */
/* PWM / control timing                                                       */
/* -------------------------------------------------------------------------- */
#define SYS_CLOCK_HZ                96000000u
#define PWM_FREQUENCY_HZ            5000u
#define PWM_ARR                     ((uint16_t)(SYS_CLOCK_HZ / (2u * PWM_FREQUENCY_HZ) - 1u))
#define PWM_DEADTIME_COUNTS         29u     /* ~0.30 us at 96 MHz; EG3033 adds its own */
#define FOC_DIVIDER                 2u      /* FOC runs at PWM_FREQUENCY_HZ / FOC_DIVIDER */
#define FOC_FREQUENCY_HZ            (PWM_FREQUENCY_HZ / FOC_DIVIDER)
#define FOC_DT                      (1.0f / (float)FOC_FREQUENCY_HZ)

/* Keep a low-side conduction window for shunt sampling.                          */
#define PWM_DUTY_MIN                0.10f
#define PWM_DUTY_MAX                0.90f

/* -------------------------------------------------------------------------- */
/* Motor (EDIT THESE FOR YOUR MOTOR)                                          */
/* -------------------------------------------------------------------------- */
#define MOTOR_POLE_PAIRS            7       /* electrical cycles per mechanical rev */
#define MOTOR_PHASE_SWAP            0        /* 1: reverse B/C in both PWM and feedback */
#define MOTOR_R_PHASE               5.61f  /* phase resistance, ohm (V/I calibration) */
#define MOTOR_L_PHASE               0.00168f/* phase inductance, henry (V/I calibration) */
#define MOTOR_CURRENT_LIMIT_A       0.60f    /* total stator current limit */
#define MOTOR_ALIGN_CURRENT_A       0.50f   /* d-axis current used to align rotor */
#define MOTOR_IF_CURRENT_A          0.40f   /* open-loop I/f current */
#define MOTOR_IF_ACCEL_HZ_PER_S     20.0f   /* electrical Hz per second during I/f */
#define MOTOR_OBSERVER_MIN_HZ       46.6667f /* switch to observer at ~400 RPM mechanical */
#define MOTOR_OBSERVER_MAX_HZ       500.0f  /* electrical speed clamp */
#define MOTOR_SPEED_ACCEL_RPM_PER_S 60.0f   /* mechanical RPM per second reference ramp */

/* Flux observer (high speed) and HFI (low speed).                            */
#define MOTOR_FLUX_LINKAGE_WB       0.00504f /* rotor flux linkage, Wb (V/I calibration) */
/* Enable only after bench validation of carrier timing, angular response and polarity. */
#ifndef HFI_ENABLE
#define HFI_ENABLE                  1       /* enable HFI for this 7-pole-pair motor */
#endif
#define HFI_FREQUENCY_HZ            250.0f
#define HFI_VOLTAGE_V               0.40f   /* rotating injection amplitude */
#define HFI_CONF_MIN_A              0.003f
#define HFI_ANGLE_OFFSET_RAD        (-0.52f) /* calibrated on this motor/board: HFI axis lead ~30 deg */
#define HFI_MAX_SPEED_HZ            20.0f   /* switch to flux observer above this */
#define HFI_START_CURRENT_A         0.40f   /* rotating-field current (id) during HFI startup */
#define HFI_START_OMEGA_RAD         94.0f   /* ~15 Hz electrical */
#define HFI_PLL_KP                  300.0f
#define HFI_PLL_KI                  5000.0f
#define FLUX_LEAK_HZ                1.0f
#define FLUX_PLL_KP                 120.0f
#define FLUX_PLL_KI                 800.0f
#define FLUX_MIN_MAG_WB             0.0001f

/* Current/speed/PLL gains. Tune on the bench with a current-limited supply.    */
#define CURRENT_KP                  0.30f   /* V/A */
#define CURRENT_KI                  300.0f  /* V/(A*s) */
#define SPEED_KP                    0.0040f /* A/(rad/s) */
#define SPEED_KI                    0.0010f /* A/(rad/s^2) */
#define PLL_KP                      250.0f  /* rad/s, per normalized BEMF error */
#define PLL_KI                      4000.0f /* rad/s^2 */
#define OBS_CURRENT_LPF_HZ          2000.0f
#define OBS_BEMF_LPF_HZ             500.0f

/* -------------------------------------------------------------------------- */
/* Current / voltage sensing                                                  */
/* -------------------------------------------------------------------------- */
#define ADC_VREF_VOLT               5.0f
#define ADC_FULL_SCALE              4095.0f
#define SHUNT_RESISTANCE_OHM        0.020f   /* fitted A/B shunts: 20 mOhm */
#define CURRENT_AMP_GAIN            10.0f   /* OPAOut = 2.5 V + 10 * Vshunt */
#define CURRENT_SENSE_SIGN          (-1.0f) /* flip if current loop runs away */
#define VBUS_DIVIDER                11.0f   /* 10k / 1k divider on MCU_VBUS (PA08) */
#define VBUS_MIN_VOLT               7.0f
#define VBUS_UV_CONFIRM_SAMPLES     (PWM_FREQUENCY_HZ / 100u) /* nominal 10 ms */
#define VBUS_MAX_VOLT               26.0f
#define OCP_LIMIT_A                 2.50f

/* -------------------------------------------------------------------------- */
/* Startup / protection                                                       */
/* -------------------------------------------------------------------------- */
#define ALIGN_TIME_S                0.35f
#define ALIGN_RAMP_S                0.10f
#define IF_CROSSFADE_S              0.10f
#define OBSERVER_BLEND_S            0.30f
#define OBSERVER_LOSS_TIMEOUT_S     1.50f
#define OBSERVER_LOSS_BEMF_V        0.05f
#define STARTUP_TIMEOUT_S           60.0f

/* -------------------------------------------------------------------------- */
/* Board pin map (from SCH_Schematic10_1-P1)                                  */
/* -------------------------------------------------------------------------- */
/* ATIM CH1 / CH1N : PB05 / PA15   -> EG3033 HIN1 / LIN1 -> phase A          */
/* ATIM CH2 / CH2N : PB06 / PB03   -> EG3033 HIN2 / LIN2 -> phase B          */
/* ATIM CH3 / CH3N : PB07 / PB04   -> EG3033 HIN3 / LIN3 -> phase C          */
/* OPA1: INP2=PA06, INN2=PA07, OUT=PB00 -> ADC2_IN3, phase A current        */
/* OPA2: INP1=PA04, INN1=PA05, OUT=PB01 -> ADC2_IN4, phase B current         */
/* VBUS: PA08 -> ADC2_IN5, divider 10k/1k                                   */
/* LED : PC13, active low (5V -> 10k -> LED -> PC13)                         */
/* UART: TX=PB12, RX=PB11 (H3 header: MCU_TX1/MCU_RX1)                      */
#define LED_PORT                    CW_GPIOC
#define LED_PIN                     GPIO_PIN_13
#define LED_ACTIVE_LOW              1

#endif /* __PARAMS_H */






