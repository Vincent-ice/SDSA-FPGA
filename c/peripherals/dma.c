/*
 * AXI DMA（以太网收发）操作实现
 */

#include "dma.h"
#include "uart.h"

/* DMA 传输完成标志（volatile 防止编译器优化） */
volatile int dma_mm2s_done;  /* MM2S（内存到流）传输完成标志 */
volatile int dma_s2mm_done;  /* S2MM（流到内存）传输完成标志 */

/*
 * 复位 DMA MM2S（内存到流）通道
 * 先复位，等待就绪，然后清除中断并重新启动
 */
void dma_reset_mm2s(void) {
    Xil_Out32(DMA_BASE + 0x00, 0x00000004);
    int t = 100000;
    while (t-- > 0) { if (Xil_In32(DMA_BASE + 0x04) & 0x00000001) break; }
    Xil_Out32(DMA_BASE + 0x04, 0x00007000);
    Xil_Out32(DMA_BASE + 0x00, 0x00000001);  /* 启动 MM2S 通道 */
}

/* 复位 DMA S2MM（流到内存）通道 */
void dma_reset_s2mm(void) {
    Xil_Out32(DMA_BASE + 0x30, 0x00000004);  /* 写复位位 */
    int t = 100000;
    while (t-- > 0) { if (Xil_In32(DMA_BASE + 0x34) & 0x00000001) break; }  /* 等待复位完成 */
    Xil_Out32(DMA_BASE + 0x34, 0x00007000);  /* 清除所有中断标志 */
    Xil_Out32(DMA_BASE + 0x30, 0x00000001);  /* 启动 S2MM 通道 */
}

/* 初始化 DMA，复位 MM2S 和 S2MM 通道，打印状态 */
void dma_init(void) {
    dma_reset_mm2s();
    dma_reset_s2mm();
    uart_puts("DMA MM2S CR="); uart_put_hex(Xil_In32(DMA_BASE + 0x00));
    uart_puts(" SR="); uart_put_hex(Xil_In32(DMA_BASE + 0x04)); uart_puts("\r\n");
    uart_puts("DMA S2MM CR="); uart_put_hex(Xil_In32(DMA_BASE + 0x30));
    uart_puts(" SR="); uart_put_hex(Xil_In32(DMA_BASE + 0x34)); uart_puts("\r\n");
}

/*
 * 启动 DMA MM2S 传输（DDR -> 以太网发送）
 * addr: 发送数据在 DDR 中的地址
 * len: 发送字节数
 */
void dma_mm2s(u32 addr, u32 len) {
    u32 cr = Xil_In32(DMA_BASE + 0x00);
    u32 sr = Xil_In32(DMA_BASE + 0x04);
    if (!(cr & 1) || (sr & 0x00000070) || !(sr & 0x00000002)) {  /* 状态异常，需修复 */
        uart_puts("MM2S fixup CR="); uart_put_hex(cr);
        uart_puts(" SR="); uart_put_hex(sr); uart_puts("\r\n");
    }
    dma_reset_mm2s();
    dma_mm2s_done = 0;
    Xil_Out32(DMA_BASE + 0x18, addr);  /* 设置源地址 */
    Xil_Out32(DMA_BASE + 0x28, len);   /* 设置传输长度，写入即启动 */
}

/*
 * 启动 DMA S2MM 传输（以太网接收 -> DDR）
 * addr: 接收数据在 DDR 中的存放地址
 * len: 接收缓冲区大小
 */
void dma_s2mm(u32 addr, u32 len) {
    u32 cr = Xil_In32(DMA_BASE + 0x30);
    u32 sr = Xil_In32(DMA_BASE + 0x34);
    if (!(cr & 1) || (sr & 0x00000070) || !(sr & 0x00000002)) {  /* 状态异常，需修复 */
        uart_puts("S2MM fixup CR="); uart_put_hex(cr);
        uart_puts(" SR="); uart_put_hex(sr); uart_puts("\r\n");
    }
    dma_reset_s2mm();
    dma_s2mm_done = 0;
    Xil_Out32(DMA_BASE + 0x48, addr);  /* 设置目标地址 */
    Xil_Out32(DMA_BASE + 0x58, len);   /* 设置接收缓冲区长度，写入即启动 */
}

/* 等待 DMA MM2S 传输完成 */
int dma_wait_mm2s(int timeout) {
    while (timeout-- > 0) {
        u32 sr = Xil_In32(DMA_BASE + 0x04);
        if (sr & 0x00001000) { dma_mm2s_done = 1; return XST_SUCCESS; }  /* 传输完成 */
        if (sr & 0x00000070) { dma_reset_mm2s(); return XST_FAILURE; }   /* 传输出错 */
    }
    dma_reset_mm2s();
    return XST_FAILURE;
}

/* 等待 DMA S2MM 传输完成 */
int dma_wait_s2mm(int timeout) {
    while (timeout-- > 0) {
        u32 sr = Xil_In32(DMA_BASE + 0x34);
        if (sr & 0x00001000) { dma_s2mm_done = 1; return XST_SUCCESS; }  /* 传输完成 */
        if (sr & 0x00000070) { dma_reset_s2mm(); return XST_FAILURE; }   /* 传输出错 */
    }
    dma_reset_s2mm();
    return XST_FAILURE;
}

/* 获取 DMA S2MM 实际接收到的数据长度 */
u32 dma_get_rx_len(void) {
    return Xil_In32(DMA_BASE+0x58);
}

/*
 * 通过 DMA 发送一个 UDP 数据包
 * addr: 数据包在 DDR 中的地址
 * len: 数据包长度
 * 返回: XST_SUCCESS 成功，XST_FAILURE 失败
 */
int tx_packet(u32 addr, u32 len) {
    Xil_DCacheFlushRange(addr, len);
    dma_mm2s(addr, len);
    int r = dma_wait_mm2s(2000000);
    if (r != XST_SUCCESS) {
        uart_puts("MM2S FAIL SR="); uart_put_hex(Xil_In32(DMA_BASE + 0x04));
        uart_puts("\r\n");
    }
    return r;
}
