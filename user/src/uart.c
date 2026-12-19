/**
 * @file    uart.c
 * @brief   UART1 debug console on PB12/PB11 (H3 header).
 *
 * The board routes UART1 to the dedicated H3 header (MCU_TX1/MCU_RX1) through
 * PB12/PB11, so the console does not fight the SWD pins on H1 (PA13/PA14).
 */

#include "uart.h"
#include "board.h"
#include <stdarg.h>
#include <stdio.h>

#define UART_RX_RING_SIZE   64u

static volatile uint8_t s_rx_ring[UART_RX_RING_SIZE];
static volatile uint8_t s_rx_head;
static volatile uint8_t s_rx_tail;

void uart_init(uint32_t baudrate)
{
    GPIO_InitTypeDef gpio = {0};
    UART_InitTypeDef uart = {0};

    __SYSCTRL_GPIOB_CLK_ENABLE();
    __SYSCTRL_UART1_CLK_ENABLE();

    PB12_AFx_UART1TXD();
    PB11_AFx_UART1RXD();

    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.IT   = GPIO_IT_NONE;
    gpio.Pins = GPIO_PIN_12;
    GPIO_Init(CW_GPIOB, &gpio);

    gpio.Mode = GPIO_MODE_INPUT_PULLUP;
    gpio.IT   = GPIO_IT_NONE;
    gpio.Pins = GPIO_PIN_11;
    GPIO_Init(CW_GPIOB, &gpio);

    uart.UART_BaudRate            = baudrate;
    uart.UART_Over                = UART_Over_16;
    uart.UART_Source              = UART_Source_PCLK;
    uart.UART_UclkFreq            = SystemCoreClock;
    uart.UART_StartBit            = UART_StartBit_FE;
    uart.UART_StopBits            = UART_StopBits_1;
    uart.UART_Parity              = UART_Parity_No;
    uart.UART_Mode                = UART_Mode_Rx | UART_Mode_Tx;
    uart.UART_HardwareFlowControl = UART_HardwareFlowControl_None;
    UART_Init(CW_UART1, &uart);

    s_rx_head = 0;
    s_rx_tail = 0;

    UART_ITConfig(CW_UART1, UART_IT_RC, ENABLE);
    /* Must preempt the ADC/FOC ISR: otherwise RX bytes are lost while the
     * motor runs and "stop" never reaches the command parser. */
    NVIC_SetPriority(UART1_IRQn, 0);
    NVIC_EnableIRQ(UART1_IRQn);
}

void uart_putc(char c)
{
    while (UART_GetFlagStatus(CW_UART1, UART_FLAG_TXE) == RESET)
    {
    }
    UART_SendData(CW_UART1, (uint16_t)(uint8_t)c);
}

void uart_puts(const char *s)
{
    while (*s != '\0')
    {
        uart_putc(*s++);
    }
}

void uart_printf(const char *fmt, ...)
{
    char buf[160];
    va_list ap;

    va_start(ap, fmt);
    (void)vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);

    uart_puts(buf);
}

int uart_getc(void)
{
    int c = -1;

    if (s_rx_head != s_rx_tail)
    {
        uint8_t next = (uint8_t)((s_rx_tail + 1u) % UART_RX_RING_SIZE);
        c = (int)s_rx_ring[s_rx_tail];
        s_rx_tail = next;
    }

    return c;
}

void UART1_IRQHandler(void)
{
    if (UART_GetITStatus(CW_UART1, UART_IT_RC) == SET)
    {
        uint8_t c = (uint8_t)UART_ReceiveData(CW_UART1);
        uint8_t next = (uint8_t)((s_rx_head + 1u) % UART_RX_RING_SIZE);

        UART_ClearITPendingBit(CW_UART1, UART_IT_RC);

        if (next != s_rx_tail)
        {
            s_rx_ring[s_rx_head] = c;
            s_rx_head = next;
        }
    }
}

