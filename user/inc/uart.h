/**
 * @file    uart.h
 * @brief   UART1 debug console (PA14 TX / PA13 RX, 115200 8N1).
 */
#ifndef __UART_H
#define __UART_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void uart_init(uint32_t baudrate);
void uart_putc(char c);
void uart_puts(const char *s);
void uart_printf(const char *fmt, ...);
int  uart_getc(void);

#ifdef __cplusplus
}
#endif

#endif /* __UART_H */
