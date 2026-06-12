/*
 * UART 串口输出工具实现
 */

#include "uart.h"

/* 通过 UART 发送单个字符，等待发送 FIFO 有空间 */
void uart_putc(char c) {
    while ((Xil_In32(UART_BASE + 0x08) & 0x04) == 0);  /* 等待发送 FIFO 非满 */
    Xil_Out32(UART_BASE + 0x04, c);
}

/* 通过 UART 发送字符串 */
void uart_puts(const char *s) {
    while (*s) uart_putc(*s++);
}

/* 通过 UART 以十六进制格式输出32位无符号整数 */
void uart_put_hex(u32 v) {
    static const char h[] = "0123456789ABCDEF";
    char b[9];
    for (int i = 7; i >= 0; i--) b[7-i] = h[(v>>(i*4))&0xF];
    b[8] = 0;
    uart_puts(b);
}

/* 通过 UART 以十进制格式输出32位无符号整数 */
void uart_put_dec(u32 v) {
    char b[12]; int i = 0;
    if (v == 0) { uart_puts("0"); return; }
    while (v) { b[i++] = '0' + v%10; v /= 10; }
    b[i] = 0;
    for (int j = 0; j < i/2; j++) { char t=b[j]; b[j]=b[i-1-j]; b[i-1-j]=t; }  /* 反转字符串 */
    uart_puts(b);
}
