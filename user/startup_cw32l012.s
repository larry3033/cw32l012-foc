/**
 * @file      startup_cw32l012.s
 * @brief     GNU assembler startup file for the CW32L012 (Cortex-M0+).
 *
 * This file provides:
 *   - the initial stack pointer and reset handler,
 *   - the interrupt vector table for the CW32L012,
 *   - weak default handlers so unused interrupts spin in Default_Handler.
 *
 * Vector numbers follow the CW32L012 reference manual and the vendor MDK
 * startup file (IDEsupport/MDK/startup_cw32l012.s).
 */

.syntax unified
.cpu cortex-m0plus
.fpu softvfp
.thumb

.global g_pfnVectors
.global Default_Handler

/* ------------------------------------------------------------------------- */
/* Reset handler                                                             */
/* ------------------------------------------------------------------------- */
.section .text.Reset_Handler
.weak Reset_Handler
.type Reset_Handler, %function
Reset_Handler:
    ldr   r0, =_estack
    mov   sp, r0

    /* Copy initialised data from flash to SRAM. */
    ldr   r0, =_sdata
    ldr   r1, =_edata
    ldr   r2, =_sidata
    movs  r3, #0
    b     LoopCopyDataInit

CopyDataInit:
    ldr   r4, [r2, r3]
    str   r4, [r0, r3]
    adds  r3, r3, #4

LoopCopyDataInit:
    adds  r4, r0, r3
    cmp   r4, r1
    bcc   CopyDataInit

    /* Zero fill .bss. */
    ldr   r2, =_sbss
    ldr   r4, =_ebss
    movs  r3, #0
    b     LoopFillZerobss

FillZerobss:
    str   r3, [r2]
    adds  r2, r2, #4

LoopFillZerobss:
    cmp   r2, r4
    bcc   FillZerobss

    bl    SystemInit
    bl    __libc_init_array
    bl    main

LoopForever:
    b     LoopForever
.size Reset_Handler, .-Reset_Handler

/* ------------------------------------------------------------------------- */
/* Default handler                                                           */
/* ------------------------------------------------------------------------- */
.section .text.Default_Handler,"ax",%progbits
Default_Handler:
Infinite_Loop:
    b     Infinite_Loop
.size Default_Handler, .-Default_Handler

/* ------------------------------------------------------------------------- */
/* Vector table                                                              */
/* ------------------------------------------------------------------------- */
.section .isr_vector,"a",%progbits
.type g_pfnVectors, %object
g_pfnVectors:
    .word _estack                  /* 0x00 Initial stack pointer      */
    .word Reset_Handler            /* 0x04 Reset                      */
    .word NMI_Handler              /* 0x08 NMI                        */
    .word HardFault_Handler        /* 0x0C HardFault                  */
    .word Default_Handler          /* 0x10 Reserved                   */
    .word Default_Handler          /* 0x14 Reserved                   */
    .word Default_Handler          /* 0x18 Reserved                   */
    .word Default_Handler          /* 0x1C Reserved                   */
    .word Default_Handler          /* 0x20 Reserved                   */
    .word Default_Handler          /* 0x24 Reserved                   */
    .word Default_Handler          /* 0x28 Reserved                   */
    .word SVC_Handler              /* 0x2C SVCall                     */
    .word Default_Handler          /* 0x30 Reserved                   */
    .word Default_Handler          /* 0x34 Reserved                   */
    .word PendSV_Handler           /* 0x38 PendSV                     */
    .word SysTick_Handler          /* 0x3C SysTick                    */

    .word WDT_IRQHandler           /* IRQ  0 Watchdog                 */
    .word LVD_IRQHandler           /* IRQ  1 Low voltage detect       */
    .word RTC_IRQHandler           /* IRQ  2 RTC                      */
    .word FLASHRAM_IRQHandler      /* IRQ  3 Flash / RAM              */
    .word SYSCTRL_IRQHandler       /* IRQ  4 System control           */
    .word GPIOA_IRQHandler         /* IRQ  5 GPIOA                    */
    .word GPIOB_IRQHandler         /* IRQ  6 GPIOB                    */
    .word GPIOC_IRQHandler         /* IRQ  7 GPIOC                    */
    .word GPIOF_IRQHandler         /* IRQ  8 GPIOF                    */
    .word DMACH12_IRQHandler       /* IRQ  9 DMA channel 1/2          */
    .word DMACH34_IRQHandler       /* IRQ 10 DMA channel 3/4          */
    .word CORDIC_IRQHandler        /* IRQ 11 CORDIC                   */
    .word ADC1_IRQHandler          /* IRQ 12 ADC1                     */
    .word ATIM_IRQHandler          /* IRQ 13 Advanced timer           */
    .word VC13_IRQHandler          /* IRQ 14 Comparator 1/3           */
    .word VC24_IRQHandler          /* IRQ 15 Comparator 2/4           */
    .word GTIM1_IRQHandler         /* IRQ 16 General timer 1          */
    .word GTIM2_IRQHandler         /* IRQ 17 General timer 2          */
    .word GTIM34_IRQHandler        /* IRQ 18 General timer 3/4        */
    .word LPTIM_IRQHandler         /* IRQ 19 Low-power timer          */
    .word BTIM1_IRQHandler         /* IRQ 20 Base timer 1             */
    .word BTIM2_IRQHandler         /* IRQ 21 Base timer 2             */
    .word BTIM3_HALLTIM_IRQHandler /* IRQ 22 Base timer 3 / Hall timer*/
    .word I2C1_IRQHandler          /* IRQ 23 I2C1                     */
    .word I2C2_IRQHandler          /* IRQ 24 I2C2                     */
    .word SPI1_IRQHandler          /* IRQ 25 SPI1                     */
    .word SPI23_IRQHandler         /* IRQ 26 SPI2/SPI3                */
    .word UART1_IRQHandler         /* IRQ 27 UART1                    */
    .word UART2_IRQHandler         /* IRQ 28 UART2                    */
    .word UART3_IRQHandler         /* IRQ 29 UART3                    */
    .word ADC2_DAC_IRQHandler      /* IRQ 30 ADC2 / DAC               */
    .word CLKFAULT_IRQHandler      /* IRQ 31 Clock fault              */
.size g_pfnVectors, .-g_pfnVectors

/* ------------------------------------------------------------------------- */
/* Weak aliases for every handler                                            */
/* ------------------------------------------------------------------------- */
.weak NMI_Handler
.thumb_set NMI_Handler,Default_Handler

.weak HardFault_Handler
.thumb_set HardFault_Handler,Default_Handler

.weak SVC_Handler
.thumb_set SVC_Handler,Default_Handler

.weak PendSV_Handler
.thumb_set PendSV_Handler,Default_Handler

.weak SysTick_Handler
.thumb_set SysTick_Handler,Default_Handler

.weak WDT_IRQHandler
.thumb_set WDT_IRQHandler,Default_Handler

.weak LVD_IRQHandler
.thumb_set LVD_IRQHandler,Default_Handler

.weak RTC_IRQHandler
.thumb_set RTC_IRQHandler,Default_Handler

.weak FLASHRAM_IRQHandler
.thumb_set FLASHRAM_IRQHandler,Default_Handler

.weak SYSCTRL_IRQHandler
.thumb_set SYSCTRL_IRQHandler,Default_Handler

.weak GPIOA_IRQHandler
.thumb_set GPIOA_IRQHandler,Default_Handler

.weak GPIOB_IRQHandler
.thumb_set GPIOB_IRQHandler,Default_Handler

.weak GPIOC_IRQHandler
.thumb_set GPIOC_IRQHandler,Default_Handler

.weak GPIOF_IRQHandler
.thumb_set GPIOF_IRQHandler,Default_Handler

.weak DMACH12_IRQHandler
.thumb_set DMACH12_IRQHandler,Default_Handler

.weak DMACH34_IRQHandler
.thumb_set DMACH34_IRQHandler,Default_Handler

.weak CORDIC_IRQHandler
.thumb_set CORDIC_IRQHandler,Default_Handler

.weak ADC1_IRQHandler
.thumb_set ADC1_IRQHandler,Default_Handler

.weak ATIM_IRQHandler
.thumb_set ATIM_IRQHandler,Default_Handler

.weak VC13_IRQHandler
.thumb_set VC13_IRQHandler,Default_Handler

.weak VC24_IRQHandler
.thumb_set VC24_IRQHandler,Default_Handler

.weak GTIM1_IRQHandler
.thumb_set GTIM1_IRQHandler,Default_Handler

.weak GTIM2_IRQHandler
.thumb_set GTIM2_IRQHandler,Default_Handler

.weak GTIM34_IRQHandler
.thumb_set GTIM34_IRQHandler,Default_Handler

.weak LPTIM_IRQHandler
.thumb_set LPTIM_IRQHandler,Default_Handler

.weak BTIM1_IRQHandler
.thumb_set BTIM1_IRQHandler,Default_Handler

.weak BTIM2_IRQHandler
.thumb_set BTIM2_IRQHandler,Default_Handler

.weak BTIM3_HALLTIM_IRQHandler
.thumb_set BTIM3_HALLTIM_IRQHandler,Default_Handler

.weak I2C1_IRQHandler
.thumb_set I2C1_IRQHandler,Default_Handler

.weak I2C2_IRQHandler
.thumb_set I2C2_IRQHandler,Default_Handler

.weak SPI1_IRQHandler
.thumb_set SPI1_IRQHandler,Default_Handler

.weak SPI23_IRQHandler
.thumb_set SPI23_IRQHandler,Default_Handler

.weak UART1_IRQHandler
.thumb_set UART1_IRQHandler,Default_Handler

.weak UART2_IRQHandler
.thumb_set UART2_IRQHandler,Default_Handler

.weak UART3_IRQHandler
.thumb_set UART3_IRQHandler,Default_Handler

.weak ADC2_DAC_IRQHandler
.thumb_set ADC2_DAC_IRQHandler,Default_Handler

.weak CLKFAULT_IRQHandler
.thumb_set CLKFAULT_IRQHandler,Default_Handler

.end
