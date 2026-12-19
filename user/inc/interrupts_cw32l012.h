#ifndef __INTERRUPTS_CW32L012_H
#define __INTERRUPTS_CW32L012_H

#ifdef __cplusplus
extern "C" {
#endif

/* Cortex-M0+ core exception handlers implemented in interrupts_cw32l012.c.
 * Peripheral IRQ handlers are left to the weak aliases in the startup file;
 * define e.g. void UART1_IRQHandler(void) in your application when needed. */
void NMI_Handler(void);
void HardFault_Handler(void);
void SVC_Handler(void);
void PendSV_Handler(void);

#ifdef __cplusplus
}
#endif

#endif /* __INTERRUPTS_CW32L012_H */
