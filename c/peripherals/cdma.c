/*
 * CDMA（中央 DMA）操作实现：DDR 与 SNN BRAM 间数据搬运
 */

#include "cdma.h"
#include "uart.h"

/* 复位 CDMA 控制器 */
void cdma_reset(void) {
    Xil_Out32(CDMA_BASE + 0x00, 0x00000004);  /* 写复位位 */
    int t = 100000;
    while (t-- > 0) { if (Xil_In32(CDMA_BASE + 0x04) & 0x00000002) break; }  /* 等待空闲 */
    Xil_Out32(CDMA_BASE + 0x04, 0x000070FC);  /* 清除所有中断标志 */
    Xil_Out32(CDMA_BASE + 0x00, 0x00000001);  /* 启动 CDMA */
}

/*
 * 等待 CDMA 传输完成
 * timeout: 超时计数
 * 返回: XST_SUCCESS 成功，XST_FAILURE 失败或超时
 */
int cdma_wait(int timeout) {
    while (timeout-- > 0) {
        u32 sr = Xil_In32(CDMA_BASE + 0x04);  /* 读取状态寄存器 */
        if (sr & 0x00001000) {  /* 传输完成中断 */
            Xil_Out32(CDMA_BASE + 0x04, 0x000070FC);  /* 清除中断 */
            if (sr & 0x000000FC) return XST_FAILURE;   /* 有错误标志 */
            return XST_SUCCESS;
        }
        if (sr & 0x000000FC) {  /* 错误中断 */
            cdma_reset();
            return XST_FAILURE;
        }
    }
    cdma_reset();  /* 超时，复位 CDMA */
    return XST_FAILURE;
}

/* 初始化 CDMA 控制器，复位并打印控制寄存器值 */
void cdma_init(void) {
    Xil_Out32(CDMA_BASE + 0x00, 0x00000004);
    int t = 100000;
    while (t-- > 0) { if (Xil_In32(CDMA_BASE + 0x04) & 0x00000002) break; }
    Xil_Out32(CDMA_BASE + 0x04, 0x000070FC);
    Xil_Out32(CDMA_BASE + 0x00, 0x00000001);
    u32 cr = Xil_In32(CDMA_BASE + 0x00);
    uart_puts("CDMA CR="); uart_put_hex(cr); uart_puts("\r\n");
}

/*
 * 执行一次 CDMA 传输
 * src: 源地址（物理地址）
 * dst: 目标地址（物理地址）
 * len: 传输字节数
 * 返回: XST_SUCCESS 成功，XST_FAILURE 失败
 */
int cdma_xfer(u32 src, u32 dst, u32 len) {
    Xil_DCacheFlushRange(src, len);  /* 刷写源地址数据缓存，确保 DDR 数据最新 */
    u32 cr = Xil_In32(CDMA_BASE + 0x00);
    u32 sr = Xil_In32(CDMA_BASE + 0x04);
    if (!(cr & 1) || !(sr & 2)) {  /* CDMA 未运行或未空闲，需要修复 */
        uart_puts("CDMA fixup CR="); uart_put_hex(cr);
        uart_puts(" SR="); uart_put_hex(sr); uart_puts("\r\n");
        cdma_reset();
    }
    sr = Xil_In32(CDMA_BASE + 0x04);
    if (sr & 0x000070FC)  /* 清除残留中断标志 */
        Xil_Out32(CDMA_BASE + 0x04, 0x000070FC);
    Xil_Out32(CDMA_BASE + 0x18, src);  /* 设置源地址 */
    Xil_Out32(CDMA_BASE + 0x20, dst);  /* 设置目标地址 */
    Xil_Out32(CDMA_BASE + 0x28, len);  /* 设置传输长度，写入即启动传输 */
    int r = cdma_wait(5000000);  /* 等待传输完成 */
    if (r != XST_SUCCESS) {
        uart_puts("CDMA FAIL SR="); uart_put_hex(Xil_In32(CDMA_BASE + 0x04));
        uart_puts("\r\n");
    }
    if (r == XST_SUCCESS && dst >= DDR_BASE)
        Xil_DCacheInvalidateRange(dst, len);  /* 目标在 DDR 中，需无效化缓存以读取最新数据 */
    return r;
}

/* CDMA 传输：DDR -> SNN BRAM */
int cdma_ddr_to_snn(u32 ddr, u32 bram, u32 len) {
    return cdma_xfer(ddr, bram, len);
}

/* CDMA 传输：SNN BRAM -> DDR，完成后无效化 DDR 缓存 */
int cdma_snn_to_ddr(u32 bram, u32 ddr, u32 len) {
    int r = cdma_xfer(bram, ddr, len);
    if (r == XST_SUCCESS) Xil_DCacheInvalidateRange(ddr, len);
    return r;
}
