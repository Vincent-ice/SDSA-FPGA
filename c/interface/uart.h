/*
 * UART 串口输出工具
 */

#ifndef UART_H
#define UART_H

#include "snn_common.h"

void uart_putc(char c);
void uart_puts(const char *s);
void uart_put_hex(u32 v);
void uart_put_dec(u32 v);

#endif /* UART_H */
