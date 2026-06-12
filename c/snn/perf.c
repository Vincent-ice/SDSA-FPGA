/*
 * 性能计时器实现
 */

#include "perf.h"
#include "dma.h"
#include "uart.h"

/* 全局性能数据实例 */
perf_data_t g_perf;

/*
 * 初始化性能计时器
 * 配置 AXI Timer 为级联模式（64位），向下计数，自动加载，启动计数
 */
void perf_timer_init(void) {
    Xil_Out32(TIMER_BASE + 0x00, 0);       /* 停止定时器 */
    Xil_Out32(TIMER_BASE + 0x04, 0xFFFFFFFF); /* 加载最大值 */
    Xil_Out32(TIMER_BASE + 0x00, 0x091);   /* 级联模式 + 向下计数 + 自动加载 + 启动 */
}

/* 读取性能计时器当前计数值 */
u32 perf_timer_read(void) {
    return Xil_In32(TIMER_BASE + 0x08);
}

/* 重置性能数据，设置魔数和时钟频率 */
void perf_reset(void) {
    memset(&g_perf, 0, sizeof(g_perf));
    g_perf.magic = 0x50455246;   /* "PERF" ASCII */
    g_perf.freq_hz = 100000000;  /* 100MHz 时钟频率 */
}

/*
 * 发送性能数据到 PC
 * 将 g_perf 结构体打包成 UDP 包发送
 * seq: 请求包的序号，用于匹配请求/响应
 */
void send_perf_data(u16 seq) {
    u32 tx = DDR_BASE + DDR_TX_OFF;
    u32 payload_len = sizeof(perf_data_t);
    Xil_Out8(tx,   PKT_PERF_RESP);
    Xil_Out8(tx+1, (seq>>8)&0xFF);
    Xil_Out8(tx+2, seq&0xFF);
    Xil_Out8(tx+3, (payload_len>>8)&0xFF);
    Xil_Out8(tx+4, payload_len&0xFF);
    Xil_Out8(tx+5, 0);
    Xil_Out8(tx+6, 0);
    Xil_Out8(tx+7, 0);
    memcpy((void *)(tx+8), &g_perf, payload_len);  /* 拷贝性能数据到发送缓冲区 */
    Xil_DCacheFlushRange(tx, PKT_HDR_SIZE + payload_len);  /* 刷写数据缓存 */
    tx_packet(tx, PKT_HDR_SIZE + payload_len);  /* 通过DMA发送UDP包 */
}
