/*
 * ============================================================================
 *  SNN 加速器公共定义
 * ============================================================================
 *  包含所有模块共享的常量、类型定义和全局变量声明
 * ============================================================================
 */

#ifndef SNN_COMMON_H
#define SNN_COMMON_H

#include <xparameters.h>
#include <xil_io.h>
#include <xil_types.h>
#include <xil_cache.h>
#include <xstatus.h>
#include <string.h>

/* DDR 内存基地址 */
#define DDR_BASE            0x80000000

/* SNN 加速器 IP 核寄存器地址映射 */
#define SNN_BASE            0x00010000
#define SNN_CTRL            (SNN_BASE + 0x00)  /* 控制寄存器 */
#define SNN_STATUS          (SNN_BASE + 0x04)  /* 状态寄存器 */
#define SNN_CMD             (SNN_BASE + 0x08)  /* 命令寄存器 */
#define SNN_CFG             (SNN_BASE + 0x0C)  /* 配置寄存器（N/D维度） */
#define SNN_LIF_TAU_M       (SNN_BASE + 0x10)  /* LIF 膜时间常数（漏电参数） */
#define SNN_LIF_V_TH        (SNN_BASE + 0x14)  /* LIF 阈值电压 */
#define SNN_LIF_V_RESET     (SNN_BASE + 0x18)  /* LIF 重置电压 */
#define SNN_LIF_T_STEPS     (SNN_BASE + 0x1C)  /* LIF 仿真时间步数 */
#define SNN_LIF_EN          (SNN_BASE + 0x20)  /* LIF 使能寄存器 */
#define SNN_PP_SEL          (SNN_BASE + 0x24)  /* 流水线选择寄存器 */
#define SNN_TOTAL_TERMS     (SNN_BASE + 0x2C)  /* 总项数寄存器 */
#define SNN_IRQ_STATUS      (SNN_BASE + 0x30)  /* 中断状态寄存器 */
#define SNN_DEBUG           (SNN_BASE + 0x40)  /* 调试寄存器 */
#define SNN_COMP_INFO       (SNN_BASE + 0x44)  /* 计算信息寄存器 */
#define SNN_COMP_COL_VALID  (SNN_BASE + 0x48)  /* 计算列有效寄存器 */
#define SNN_A_BRAM          (SNN_BASE + 0x1000) /* 矩阵A BRAM 基地址 */
#define SNN_B_BRAM          (SNN_BASE + 0x2000) /* 矩阵B BRAM 基地址 */
#define SNN_C_BRAM          (SNN_BASE + 0x3000) /* 矩阵C BRAM 基地址 */
#define SNN_R_BRAM          (SNN_BASE + 0x4000) /* 结果R BRAM 基地址 */

/* 外设基地址 */
#define UART_BASE           0x40600000  /* UART 串口基地址 */
#define DMA_BASE            0x41E00000  /* AXI DMA 基地址（用于以太网收发） */
#define CDMA_BASE           0x44A00000  /* AXI CDMA 基地址（用于DDR与BRAM间搬运） */
#define INTC_BASE           0x41200000  /* 中断控制器基地址 */

/* SNN 命令字 */
#define CMD_START       0x01  /* 启动计算 */
#define CMD_STOP        0x02  /* 停止计算 */
#define CMD_RESET       0x03  /* 硬件复位 */
#define CMD_CLEAR_IRQ   0x04  /* 清除中断 */

/* 矩阵维度参数 */
#define BIG_N           64    /* 矩阵A行数 / 结果R行数 */
#define BIG_D           64    /* 矩阵A列数 = B/C维度 */
#define MATRIX_WORDS    (BIG_D * 2)     /* 每个矩阵占用的32位字数（每列2个word：低32位+高32位） */
#define MATRIX_BYTES    (MATRIX_WORDS * 4)  /* 每个矩阵占用的字节数 */
#define R_TOTAL_WORDS   (BIG_N * BIG_D / 2) /* 结果矩阵占用的32位字数（每word含2个结果） */
#define R_TOTAL_BYTES   (R_TOTAL_WORDS * 4) /* 结果矩阵占用的字节数 */
#define R_CHUNK_SIZE    1024  /* 结果分块传输时每块大小 */
#define R_NUM_CHUNKS    ((R_TOTAL_BYTES + R_CHUNK_SIZE - 1) / R_CHUNK_SIZE) /* 结果分块数量 */

/* DDR 中各数据缓冲区偏移地址（相对于 DDR_BASE） */
#define DDR_A_OFF       0x01000000  /* 矩阵A在DDR中的偏移 */
#define DDR_B_OFF       0x01002000  /* 矩阵B在DDR中的偏移 */
#define DDR_C_OFF       0x01004000  /* 矩阵C在DDR中的偏移 */
#define DDR_R_OFF       0x01006000  /* 结果R在DDR中的偏移 */
#define DDR_V_OFF       0x01008000  /* LIF膜电位V在DDR中的偏移 */
#define DDR_RX_OFF      0x0100A000  /* UDP接收缓冲区偏移 */
#define DDR_TX_OFF      0x0100C000  /* UDP发送缓冲区偏移 */

/* LIF 最大仿真步数 */
#define MAX_LIF_STEPS   16

/* 性能计时器相关 */
#define TIMER_BASE       0x41C00000  /* AXI Timer 基地址 */
#define PKT_PERF         0x50        /* 请求性能数据的包类型 */
#define PKT_PERF_RESP    0x51        /* 性能数据响应的包类型 */
#define PERF_MAX_STEPS   16          /* 性能数据最大记录步数 */

/* UDP 通信协议包类型定义 */
#define PKT_HDR_SIZE    8   /* 包头大小：类型(1) + 序号(2) + 长度(2) + 保留(3) */
#define PKT_LOAD_A      0x01  /* 加载矩阵A */
#define PKT_LOAD_B      0x02  /* 加载矩阵B */
#define PKT_LOAD_C      0x03  /* 加载矩阵C */
#define PKT_LOAD_A_STEP 0x05  /* 加载第t步矩阵A（多步LIF用） */
#define PKT_LOAD_B_STEP 0x06  /* 加载第t步矩阵B（多步LIF用） */
#define PKT_LOAD_C_STEP 0x07  /* 加载第t步矩阵C（多步LIF用） */
#define PKT_START       0x10  /* 启动单次计算 */
#define PKT_START_LIF   0x13  /* 启动多步LIF仿真 */
#define PKT_STOP        0x11  /* 停止计算 */
#define PKT_RESET       0x12  /* 复位SNN加速器 */
#define PKT_READ_R      0x20  /* 读取结果R */
#define PKT_RESULT      0x21  /* 结果数据包 */
#define PKT_STATUS      0x30  /* 查询状态 */
#define PKT_STATUS_RESP 0x31  /* 状态响应 */
#define PKT_CFG_LIF     0x40  /* 配置LIF参数 */
#define PKT_ACK         0xFF  /* 确认应答 */
#define PKT_NACK        0xFE  /* 否定应答 */

/* 性能数据结构体，记录各阶段时钟周期数 */
typedef struct {
    u32 magic;                    /* 魔数标识 0x50455246 ("PERF") */
    u32 freq_hz;                  /* 时钟频率（Hz） */
    u32 num_steps;                /* 仿真步数 */
    u32 total_cycles;             /* 总耗时周期数 */
    u32 load_matrix_cycles;       /* 加载矩阵总耗时 */
    u32 read_r_cycles;            /* 读取结果耗时 */
    u32 send_r_cycles;            /* 发送结果耗时 */
    u32 cdma_flush_cycles;        /* CDMA 刷新缓存耗时 */
    u32 cdma_setup_cycles;        /* CDMA 建立传输耗时 */
    u32 load_a_cycles[PERF_MAX_STEPS];  /* 每步加载A矩阵耗时 */
    u32 load_b_cycles[PERF_MAX_STEPS];  /* 每步加载B矩阵耗时 */
    u32 load_c_cycles[PERF_MAX_STEPS];  /* 每步加载C矩阵耗时 */
    u32 snn_compute_cycles[PERF_MAX_STEPS]; /* 每步SNN计算耗时 */
} perf_data_t;

/* 全局性能数据实例（定义在 perf.c 中） */
extern perf_data_t g_perf;

/* DMA 传输完成标志（定义在 dma.c 中） */
extern volatile int dma_mm2s_done;  /* MM2S（内存到流）传输完成标志 */
extern volatile int dma_s2mm_done;  /* S2MM（流到内存）传输完成标志 */

#endif /* SNN_COMMON_H */
