/*
 * SNN 加速器控制实现
 */

#include "snn.h"
#include "cdma.h"
#include "uart.h"

/* 写 SNN 寄存器 */
void snn_write(u32 off, u32 val) { Xil_Out32(off, val); }
/* 读 SNN 寄存器 */
u32  snn_read(u32 off)           { return Xil_In32(off); }

/* SNN 硬件复位 */
void snn_reset(void)     { snn_write(SNN_CMD, CMD_RESET); }
/* 清除 SNN 中断 */
void snn_clear_irq(void) { snn_write(SNN_CMD, CMD_CLEAR_IRQ); }
/* 启动 SNN 计算 */
void snn_start(void)     { snn_write(SNN_CMD, CMD_START); }

/* SNN 软复位：先置位控制寄存器bit0和bit1，再只保留bit3 */
void snn_soft_reset(void) {
    snn_write(SNN_CTRL, 0x03);  /* 复位 + 停止 */
    snn_write(SNN_CTRL, 0x08);  /* 释放复位 */
}

/* 读取 SNN 状态寄存器 */
u32  snn_status(void)    { return snn_read(SNN_STATUS); }
/* 检查 SNN 是否空闲（bit0=1） */
int  snn_is_idle(void)   { return (snn_status() & 0x01) != 0; }
/* 检查 SNN 计算是否完成（bit4=1） */
int  snn_is_done(void)   { return (snn_status() & 0x10) != 0; }

/*
 * 配置 LIF 神经元参数
 * en: 是否使能 LIF（0=关闭，1=开启）
 * tau_m: 膜时间常数（漏电右移位数，0=无漏电）
 * v_th: 阈值电压，膜电位达到此值时发放脉冲
 * v_reset: 重置电压，发放脉冲后膜电位重置为此值
 * t_steps: 仿真时间步数
 */
void snn_set_lif(int en, u16 tau_m, u16 v_th, u16 v_reset, u8 t_steps) {
    snn_write(SNN_LIF_TAU_M,   (u32)tau_m);
    snn_write(SNN_LIF_V_TH,    (u32)v_th);
    snn_write(SNN_LIF_V_RESET, (u32)v_reset);
    snn_write(SNN_LIF_T_STEPS, (u32)t_steps);
    snn_write(SNN_LIF_EN,      en ? 1 : 0);
}

/* LIF 参数读取函数 */
u16 snn_get_lif_tau_m(void)   { return (u16)(snn_read(SNN_LIF_TAU_M) & 0xFFFF); }
u16 snn_get_lif_v_th(void)    { return (u16)(snn_read(SNN_LIF_V_TH) & 0xFFFF); }
u16 snn_get_lif_v_reset(void) { return (u16)(snn_read(SNN_LIF_V_RESET) & 0xFFFF); }
u8  snn_get_lif_t_steps(void) { return (u8)(snn_read(SNN_LIF_T_STEPS) & 0xFF); }
int snn_get_lif_en(void)      { return snn_read(SNN_LIF_EN) & 1; }

/*
 * 通过 CDMA 加载矩阵到 SNN BRAM
 * bram_base: SNN BRAM 目标地址
 * ddr_off: DDR 源偏移
 * len: 传输字节数
 */
void load_matrix(u32 bram_base, u32 ddr_off, u32 len) {
    u32 ddr_addr = DDR_BASE + ddr_off;
    Xil_DCacheFlushRange(ddr_addr, len);  /* 确保 DDR 中数据是最新的 */
    cdma_ddr_to_snn(ddr_addr, bram_base, len);
}

/*
 * 通过 CDMA 读取 SNN 计算结果到 DDR
 * ddr_off: DDR 目标偏移
 */
void read_result(u32 ddr_off) {
    u32 ddr_addr = DDR_BASE + ddr_off;
    cdma_snn_to_ddr(SNN_R_BRAM, ddr_addr, R_TOTAL_BYTES);
}

/*
 * 直接内存拷贝方式加载矩阵（不使用CDMA）
 * 从 DDR 拷贝数据到 SNN BRAM，适用于小数据量或调试
 * bram_base: SNN BRAM 目标地址
 * ddr_off: DDR 源地址偏移
 * len: 传输字节数
 */
void load_matrix_direct(u32 bram_base, u32 ddr_off, u32 len) {
    u32 *src = (u32 *)(DDR_BASE + ddr_off);
    u32 *dst = (u32 *)bram_base;
    u32 words = len >> 2;
    for (u32 i = 0; i < words; i++)
        dst[i] = src[i];
}

/*
 * 直接内存拷贝方式读取结果（不使用CDMA）
 * 从 SNN R BRAM 拷贝结果到 DDR
 * ddr_off: DDR 目标地址偏移
 */
void read_result_direct(u32 ddr_off) {
    u32 *src = (u32 *)SNN_R_BRAM;
    u32 *dst = (u32 *)(DDR_BASE + ddr_off);
    u32 words = R_TOTAL_BYTES >> 2;
    for (u32 i = 0; i < words; i++)
        dst[i] = src[i];
}

/* 将 SNN R BRAM 清零：先在 DDR 中构造全零缓冲区，再通过 CDMA 写入 BRAM */
void zero_r_bram(void) {
    u32 ddr_buf = DDR_BASE + DDR_R_OFF;
    memset((void *)ddr_buf, 0, R_TOTAL_BYTES);
    Xil_DCacheFlushRange(ddr_buf, R_TOTAL_BYTES);
    cdma_xfer(ddr_buf, SNN_R_BRAM, R_TOTAL_BYTES);
}
