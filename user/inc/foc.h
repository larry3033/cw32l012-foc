/**
 * @file    foc.h
 * @brief   Sensorless FOC: HFI at low speed, flux observer at high speed.
 */
#ifndef __FOC_H
#define __FOC_H

#include <stdint.h>
#include "params.h"

#ifdef __cplusplus
extern "C" {
#endif

#define TWO_PI_F            6.28318530718f
#define PI_F                3.14159265359f
#define ONE_BY_SQRT3_F      0.57735026919f
#define SQRT3_BY_2_F        0.86602540378f

typedef enum
{
    FOC_STATE_IDLE = 0,
    FOC_STATE_ALIGN,
    FOC_STATE_IF_RAMP,
    FOC_STATE_BLEND,
    FOC_STATE_RUN,
    FOC_STATE_FAULT,
    FOC_STATE_HFI_CHECK,
    FOC_STATE_HFI_RUN
} foc_state_t;

typedef enum
{
    FOC_FAULT_NONE = 0,
    FOC_FAULT_OVERCURRENT,
    FOC_FAULT_VBUS,
    FOC_FAULT_FLUX_LOST,
    FOC_FAULT_STARTUP_TIMEOUT,
    FOC_FAULT_ADC_INIT,
    FOC_FAULT_ADC_TIMING,
    FOC_FAULT_ADC_RANGE,
    FOC_FAULT_BOARD
} foc_fault_t;

typedef struct
{
    float    rpm;
    float    vbus;
    float    ia;
    float    ib;
    float    id;
    float    iq;
    float    id_ref;
    float    iq_ref;
    float    theta;
    float    omega;
    float    hfi_conf;
    float    flux_mag;
    uint8_t  state;
    uint8_t  fault;
    uint8_t  observer_ok;
    uint8_t  adc_eos_per_ms;
    uint8_t  board_trip;
} foc_telemetry_t;

void foc_init(void);
int  foc_rezero(void);      /* re-measure the current zero; bridge must be off */
int  foc_start(void);       /* nonzero only when PWM was successfully armed */
void foc_stop(void);
int  foc_clear_fault(void); /* nonzero when the fault is cleared or absent */
void foc_safety_tick(void); /* independent 1 ms board timer ISR hook */
void foc_poll_fault(void);  /* foreground reconciliation of a board trip */
void foc_set_target_rpm(float rpm);
float foc_get_target_rpm(void);
uint8_t foc_get_state(void);
uint8_t foc_get_fault(void);
void foc_get_telemetry(foc_telemetry_t *out);

/* Passive, instantaneous capture with PWM off. Use a known external current
 * for gain calibration; this function never energizes the bridge. */
int foc_probe(void);
extern volatile uint8_t g_probe_request;
extern volatile float   g_probe_ia;
extern volatile float   g_probe_ib;
extern volatile uint32_t g_probe_bdtr;
extern volatile uint16_t g_probe_raw_a;
extern volatile uint16_t g_probe_raw_b;

#ifdef __cplusplus
}
#endif

#endif /* __FOC_H */
