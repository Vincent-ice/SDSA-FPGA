/*
 * SNN 加速器控制
 */

#ifndef SNN_H
#define SNN_H

#include "snn_common.h"

/* 寄存器读写 */
void snn_write(u32 off, u32 val);
u32  snn_read(u32 off);

/* 命令控制 */
void snn_reset(void);
void snn_clear_irq(void);
void snn_start(void);
void snn_soft_reset(void);

/* 状态查询 */
u32  snn_status(void);
int  snn_is_idle(void);
int  snn_is_done(void);

/* LIF 参数配置 */
void snn_set_lif(int en, u16 tau_m, u16 v_th, u16 v_reset, u8 t_steps);
u16  snn_get_lif_tau_m(void);
u16  snn_get_lif_v_th(void);
u16  snn_get_lif_v_reset(void);
u8   snn_get_lif_t_steps(void);
int  snn_get_lif_en(void);

/* 矩阵加载与结果读取（CDMA 方式） */
void load_matrix(u32 bram_base, u32 ddr_off, u32 len);
void read_result(u32 ddr_off);

/* 矩阵加载与结果读取（直接内存拷贝方式） */
void load_matrix_direct(u32 bram_base, u32 ddr_off, u32 len);
void read_result_direct(u32 ddr_off);

/* BRAM 清零 */
void zero_r_bram(void);

#endif /* SNN_H */
