/*
 * UDP 协议包处理实现
 */

#include "protocol.h"
#include "dma.h"
#include "snn.h"
#include "uart.h"

/*
 * 发送 ACK 应答包
 * pkt_type: 原始请求包类型
 * seq: 包序号
 * status: 状态码（0=成功，非0=失败）
 */
void send_ack(u8 pkt_type, u16 seq, u8 status) {
    u32 tx = DDR_BASE + DDR_TX_OFF;
    Xil_Out8(tx,   PKT_ACK);
    Xil_Out8(tx+1, (seq>>8)&0xFF);
    Xil_Out8(tx+2, seq&0xFF);
    Xil_Out8(tx+3, 0);
    Xil_Out8(tx+4, 1);
    Xil_Out8(tx+5, 0);
    Xil_Out8(tx+6, 0);
    Xil_Out8(tx+7, 0);
    Xil_Out8(tx+8, status);      /* 状态码 */
    Xil_Out8(tx+9, pkt_type);    /* 原始包类型 */
    tx_packet(tx, PKT_HDR_SIZE + 2);
}

/*
 * 从 DDR 中的结果缓冲区分块发送结果到 PC
 * 将结果矩阵按 R_CHUNK_SIZE 大小分块，逐块通过 UDP 发送
 * seq: 请求包的序号
 */
void send_r_chunks_from_ddr(u16 seq) {
    u32 tx = DDR_BASE + DDR_TX_OFF;
    u32 ddr_r = DDR_BASE + DDR_R_OFF;

    for (int i = 0; i < R_NUM_CHUNKS; i++) {
        u32 offset = i * R_CHUNK_SIZE;
        u32 chunk_len = R_CHUNK_SIZE;
        if (offset + chunk_len > R_TOTAL_BYTES)  /* 最后一块可能不足 R_CHUNK_SIZE */
            chunk_len = R_TOTAL_BYTES - offset;

        Xil_Out8(tx,   PKT_RESULT);
        Xil_Out8(tx+1, (seq>>8)&0xFF);
        Xil_Out8(tx+2, seq&0xFF);
        u32 payload_len = 8 + chunk_len;  /* 载荷 = 偏移(4) + 总长(4) + 数据 */
        Xil_Out8(tx+3, (payload_len>>8)&0xFF);
        Xil_Out8(tx+4, payload_len&0xFF);
        Xil_Out8(tx+5, 0);
        Xil_Out8(tx+6, 0);
        Xil_Out8(tx+7, 0);
        Xil_Out32(tx+8, offset);       /* 当前块在结果中的偏移 */
        Xil_Out32(tx+12, R_TOTAL_BYTES); /* 结果总字节数 */
        memcpy((void *)(tx+16), (void *)(ddr_r + offset), chunk_len);  /* 拷贝数据块 */

        u32 pkt_len = PKT_HDR_SIZE + payload_len;
        if (tx_packet(tx, pkt_len) != XST_SUCCESS) {
            uart_puts("R chunk FAIL i="); uart_put_dec(i); uart_puts("\r\n");
            return;
        }
    }
    uart_puts("R sent "); uart_put_dec(R_NUM_CHUNKS); uart_puts(" chunks\r\n");
}

/*
 * 读取 SNN 结果并通过 UDP 分块发送到 PC
 * 先通过 CDMA 将结果从 SNN BRAM 搬运到 DDR，再分块发送
 * seq: 请求包序号
 */
void send_result_chunks(u16 seq) {
    u32 tx = DDR_BASE + DDR_TX_OFF;
    read_result(DDR_R_OFF);
    u32 ddr_r = DDR_BASE + DDR_R_OFF;
    Xil_DCacheInvalidateRange(ddr_r, R_TOTAL_BYTES);  /* 无效化缓存，确保读取最新数据 */

    for (int i = 0; i < R_NUM_CHUNKS; i++) {
        u32 offset = i * R_CHUNK_SIZE;
        u32 chunk_len = R_CHUNK_SIZE;
        if (offset + chunk_len > R_TOTAL_BYTES)
            chunk_len = R_TOTAL_BYTES - offset;

        Xil_Out8(tx,   PKT_RESULT);
        Xil_Out8(tx+1, (seq>>8)&0xFF);
        Xil_Out8(tx+2, seq&0xFF);
        u32 payload_len = 8 + chunk_len;
        Xil_Out8(tx+3, (payload_len>>8)&0xFF);
        Xil_Out8(tx+4, payload_len&0xFF);
        Xil_Out8(tx+5, 0);
        Xil_Out8(tx+6, 0);
        Xil_Out8(tx+7, 0);
        Xil_Out32(tx+8, offset);        /* 当前块偏移 */
        Xil_Out32(tx+12, R_TOTAL_BYTES); /* 结果总长度 */
        memcpy((void *)(tx+16), (void *)(ddr_r + offset), chunk_len);  /* 拷贝数据块 */

        u32 pkt_len = PKT_HDR_SIZE + payload_len;
        if (tx_packet(tx, pkt_len) != XST_SUCCESS) {
            uart_puts("R chunk FAIL i="); uart_put_dec(i); uart_puts("\r\n");
            return;
        }
    }
    uart_puts("R sent "); uart_put_dec(R_NUM_CHUNKS); uart_puts(" chunks\r\n");
}

/*
 * 发送 SNN 加速器状态信息到 PC
 * 包含：状态寄存器、中断状态、配置、调试信息、LIF参数等
 * seq: 请求包序号
 */
void send_status(u16 seq) {
    u32 tx = DDR_BASE + DDR_TX_OFF;
    u32 st  = snn_status();          /* 状态寄存器 */
    u32 irq = snn_read(SNN_IRQ_STATUS);  /* 中断状态 */
    u32 cfg = snn_read(SNN_CFG);     /* 配置寄存器 */
    u32 dbg = snn_read(SNN_DEBUG);   /* 调试寄存器 */
    u32 ci  = snn_read(SNN_COMP_INFO);   /* 计算信息 */
    u32 ccv = snn_read(SNN_COMP_COL_VALID); /* 列有效信息 */
    u32 lif_tau   = snn_read(SNN_LIF_TAU_M);   /* LIF tau_m */
    u32 lif_vth   = snn_read(SNN_LIF_V_TH);    /* LIF v_th */
    u32 lif_vrst  = snn_read(SNN_LIF_V_RESET); /* LIF v_reset */
    u32 lif_tstep = snn_read(SNN_LIF_T_STEPS); /* LIF t_steps */
    u32 lif_en    = snn_read(SNN_LIF_EN);       /* LIF 使能 */

    Xil_Out8(tx,   PKT_STATUS_RESP);
    Xil_Out8(tx+1, (seq>>8)&0xFF);
    Xil_Out8(tx+2, seq&0xFF);
    Xil_Out8(tx+3, 44 >> 8);   /* 载荷长度高字节 */
    Xil_Out8(tx+4, 44 & 0xFF); /* 载荷长度低字节：11个u32 = 44字节 */
    Xil_Out8(tx+5, 0);
    Xil_Out8(tx+6, 0);
    Xil_Out8(tx+7, 0);
    Xil_Out32(tx+8,  st);     /* 状态寄存器 */
    Xil_Out32(tx+12, irq);    /* 中断状态 */
    Xil_Out32(tx+16, cfg);    /* 配置寄存器 */
    Xil_Out32(tx+20, dbg);    /* 调试寄存器 */
    Xil_Out32(tx+24, ci);     /* 计算信息 */
    Xil_Out32(tx+28, ccv);    /* 列有效信息 */
    Xil_Out32(tx+32, lif_tau);   /* LIF tau_m */
    Xil_Out32(tx+36, lif_vth);   /* LIF v_th */
    Xil_Out32(tx+40, lif_vrst);  /* LIF v_reset */
    Xil_Out32(tx+44, lif_tstep); /* LIF t_steps */
    Xil_Out32(tx+48, lif_en);    /* LIF 使能 */
    u32 len = PKT_HDR_SIZE + 44;
    tx_packet(tx, len);
}
