/**
 * @file    interrupts_cw32l012.c
 * @brief   Core exception handlers for the CW32L012 template.
 *
 * SysTick_Handler is provided by the firmware library (cw32l012_systick.c).
 * Peripheral interrupt handlers can be added here or in any application file;
 * their weak aliases live in startup_cw32l012.s.
 */

#include "interrupts_cw32l012.h"
#include "board.h"

void NMI_Handler(void)
{
}

void HardFault_Handler(void)
{
    /* The hardware system Break is the first line; force MOE off again
     * in software as soon as the handler can run. */
    __disable_irq();
    board_pwm_trip(BOARD_PWM_TRIP_HARDFAULT);
    /* Stay here so a debugger can inspect the fault. */
    while (1)
    {
    }
}

void SVC_Handler(void)
{
}

void PendSV_Handler(void)
{
}
