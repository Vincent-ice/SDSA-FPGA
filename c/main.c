/*
 * ============================================================================
 *  SNN 加速器嵌入式控制程序
 * ============================================================================
 *  本文件包含数据包处理主函数和主循环。
 *    - snn_common.h : 公共常量、类型、全局变量声明
 *    - uart.h/c     : UART 串口输出工具
 *    - dma.h/c      : AXI DMA（以太网收发）
 *    - cdma.h/c     : CDMA（DDR-BRAM 搬运）
 *    - snn.h/c      : SNN 加速器控制
 *    - perf.h/c     : 性能计时器
 *    - lif.h/c      : LIF 神经元仿真
 *    - protocol.h/c : UDP 协议包处理（ACK/结果/状态）
 * ============================================================================
 */

#include "snn_common.h"
#include "interface/uart.h"
#include "peripherals/dma.h"
#include "snn/snn.h"
#include "snn/perf.h"
#include "interface/protocol.h"

static int snn_running = 0;      /* SNN 是否正在计算 */
static u16 snn_start_seq = 0;   /* 启动计算时的包序号，用于结果回传匹配 */

/*
 * 数据包处理主函数
 * 解析接收到的 UDP 包，根据包类型执行相应操作
 * pkt_addr: 数据包在 DDR 中的地址
 * pkt_len: 数据包长度
 */
void process_packet(u32 pkt_addr, u32 pkt_len) {
    if (pkt_len < PKT_HDR_SIZE) return;

    /* 解析包头 */
    u8  type = Xil_In8(pkt_addr);                          /* 包类型 */
    u16 seq  = ((u16)Xil_In8(pkt_addr+1) << 8) | Xil_In8(pkt_addr+2);  /* 序号 */
    u16 hdr_payload_len = ((u16)Xil_In8(pkt_addr+3) << 8) | Xil_In8(pkt_addr+4); /* 载荷长度 */
    u32 payload_addr = pkt_addr + PKT_HDR_SIZE;  /* 载荷起始地址 */
    u32 payload_len  = hdr_payload_len;
    if (payload_len + PKT_HDR_SIZE > pkt_len)  /* 载荷长度校正 */
        payload_len = pkt_len - PKT_HDR_SIZE;

    switch (type) {
    /* ---- 加载矩阵 ---- */
    case PKT_LOAD_A:
        uart_puts("LOAD_A ");
        uart_put_dec(payload_len); uart_puts("B\r\n");
        memcpy((void *)(DDR_BASE+DDR_A_OFF), (void *)payload_addr, payload_len);  /* 拷贝到DDR A缓冲区 */
        Xil_DCacheFlushRange(DDR_BASE+DDR_A_OFF, payload_len);
        load_matrix(SNN_A_BRAM, DDR_A_OFF, MATRIX_BYTES);  /* CDMA加载到SNN A BRAM */
        send_ack(PKT_LOAD_A, seq, 0);
        break;

    case PKT_LOAD_B:
        uart_puts("LOAD_B ");
        uart_put_dec(payload_len); uart_puts("B\r\n");
        memcpy((void *)(DDR_BASE+DDR_B_OFF), (void *)payload_addr, payload_len);  /* 拷贝到DDR B缓冲区 */
        Xil_DCacheFlushRange(DDR_BASE+DDR_B_OFF, payload_len);
        load_matrix(SNN_B_BRAM, DDR_B_OFF, MATRIX_BYTES);  /* CDMA加载到SNN B BRAM */
        send_ack(PKT_LOAD_B, seq, 0);
        break;

    case PKT_LOAD_C:
        uart_puts("LOAD_C ");
        uart_put_dec(payload_len); uart_puts("B\r\n");
        memcpy((void *)(DDR_BASE+DDR_C_OFF), (void *)payload_addr, payload_len);  /* 拷贝到DDR C缓冲区 */
        Xil_DCacheFlushRange(DDR_BASE+DDR_C_OFF, payload_len);
        load_matrix(SNN_C_BRAM, DDR_C_OFF, MATRIX_BYTES);  /* CDMA加载到SNN C BRAM */
        send_ack(PKT_LOAD_C, seq, 0);
        break;

    /* ---- 加载多步LIF矩阵（按步号存储到DDR不同偏移） ---- */
    case PKT_LOAD_A_STEP: {
        u8 step = Xil_In8(payload_addr);  /* 第一步字节为步号 */
        if (step >= MAX_LIF_STEPS) { send_ack(PKT_LOAD_A_STEP, seq, 1); break; }
        u32 off = DDR_A_OFF + (u32)step * MATRIX_BYTES;  /* 计算该步矩阵在DDR中的偏移 */
        memcpy((void *)(DDR_BASE+off), (void *)(payload_addr+1), payload_len-1);
        Xil_DCacheFlushRange(DDR_BASE+off, payload_len-1);
        uart_puts("LOAD_A_STEP "); uart_put_dec(step); uart_puts("\r\n");
        send_ack(PKT_LOAD_A_STEP, seq, 0);
        break;
    }

    case PKT_LOAD_B_STEP: {
        u8 step = Xil_In8(payload_addr);  /* 步号 */
        if (step >= MAX_LIF_STEPS) { send_ack(PKT_LOAD_B_STEP, seq, 1); break; }
        u32 off = DDR_B_OFF + (u32)step * MATRIX_BYTES;  /* 该步B矩阵DDR偏移 */
        memcpy((void *)(DDR_BASE+off), (void *)(payload_addr+1), payload_len-1);
        Xil_DCacheFlushRange(DDR_BASE+off, payload_len-1);
        uart_puts("LOAD_B_STEP "); uart_put_dec(step); uart_puts("\r\n");
        send_ack(PKT_LOAD_B_STEP, seq, 0);
        break;
    }

    case PKT_LOAD_C_STEP: {
        u8 step = Xil_In8(payload_addr);  /* 步号 */
        if (step >= MAX_LIF_STEPS) { send_ack(PKT_LOAD_C_STEP, seq, 1); break; }
        u32 off = DDR_C_OFF + (u32)step * MATRIX_BYTES;  /* 该步C矩阵DDR偏移 */
        memcpy((void *)(DDR_BASE+off), (void *)(payload_addr+1), payload_len-1);
        Xil_DCacheFlushRange(DDR_BASE+off, payload_len-1);
        uart_puts("LOAD_C_STEP "); uart_put_dec(step); uart_puts("\r\n");
        send_ack(PKT_LOAD_C_STEP, seq, 0);
        break;
    }

    /* ---- 计算控制 ---- */
    case PKT_START:
        if (snn_running) {
            uart_puts("START busy\r\n");  /* 正在计算中，拒绝重复启动 */
            send_ack(PKT_START, seq, 2);
        } else {
            uart_puts("START\r\n");
            snn_soft_reset();
            snn_start();
            snn_running = 1;
            snn_start_seq = seq;
            send_ack(PKT_START, seq, 0);
        }
        break;

    case PKT_STOP:
        uart_puts("STOP\r\n");
        snn_running = 0;
        snn_write(SNN_CMD, CMD_STOP);
        send_ack(PKT_STOP, seq, 0);
        break;

    case PKT_RESET:
        uart_puts("RESET\r\n");
        snn_running = 0;
        snn_reset();
        snn_soft_reset();
        send_ack(PKT_RESET, seq, 0);
        break;

    /* ---- 多步 LIF 仿真 ---- */
    case PKT_START_LIF: {
        if (payload_len < 7) { send_ack(PKT_START_LIF, seq, 1); break; }
        /* 解析 LIF 参数：步数(1B) + tau_m(2B) + v_th(2B) + v_reset(2B) */
        u8  num_steps = Xil_In8(payload_addr);
        u16 tau_m     = ((u16)Xil_In8(payload_addr+1) << 8) | Xil_In8(payload_addr+2);
        u16 v_th      = ((u16)Xil_In8(payload_addr+3) << 8) | Xil_In8(payload_addr+4);
        u16 v_rst     = ((u16)Xil_In8(payload_addr+5) << 8) | Xil_In8(payload_addr+6);
        if (num_steps == 0 || num_steps > MAX_LIF_STEPS) {
            send_ack(PKT_START_LIF, seq, 1); break;
        }
        uart_puts("START_LIF steps="); uart_put_dec(num_steps);
        uart_puts(" tau="); uart_put_dec(tau_m);
        uart_puts(" vth="); uart_put_dec(v_th);
        uart_puts(" vrst="); uart_put_dec(v_rst);
        uart_puts("\r\n");

        u32 t_total = perf_timer_read();  /* 记录总起始时间 */
        perf_reset();
        g_perf.num_steps = num_steps;

        /* 初始化 SNN 和 LIF */
        snn_reset();
        snn_soft_reset();
        snn_set_lif(1, tau_m, v_th, v_rst, 1);  /* 使能LIF，单步模式 */
        snn_write(SNN_PP_SEL, 0);  /* 选择流水线0 */

        u32 t_load_all = perf_timer_read();  /* 记录矩阵加载起始时间 */

        /* 加载第0步矩阵到 SNN BRAM */
        {
            u32 t0 = perf_timer_read();
            load_matrix_direct(SNN_A_BRAM, DDR_A_OFF, MATRIX_BYTES);
            g_perf.load_a_cycles[0] = perf_timer_read() - t0;
        }
        {
            u32 t0 = perf_timer_read();
            load_matrix_direct(SNN_B_BRAM, DDR_B_OFF, MATRIX_BYTES);
            g_perf.load_b_cycles[0] = perf_timer_read() - t0;
        }
        {
            u32 t0 = perf_timer_read();
            load_matrix_direct(SNN_C_BRAM, DDR_C_OFF, MATRIX_BYTES);
            g_perf.load_c_cycles[0] = perf_timer_read() - t0;
        }

        u32 ts0 = perf_timer_read();  /* 记录计算起始时间 */
        snn_start();
        g_perf.snn_compute_cycles[0] = 0;

        /* 循环执行第1步到第(num_steps-1)步 */
        for (int t = 1; t < num_steps; t++) {
            u32 a_off = DDR_A_OFF + (u32)t * MATRIX_BYTES;  /* 第t步A矩阵DDR偏移 */
            u32 b_off = DDR_B_OFF + (u32)t * MATRIX_BYTES;
            u32 c_off = DDR_C_OFF + (u32)t * MATRIX_BYTES;

            {
                u32 t0 = perf_timer_read();
                load_matrix_direct(SNN_A_BRAM, a_off, MATRIX_BYTES);
                g_perf.load_a_cycles[t] = perf_timer_read() - t0;
            }
            {
                u32 t0 = perf_timer_read();
                load_matrix_direct(SNN_B_BRAM, b_off, MATRIX_BYTES);
                g_perf.load_b_cycles[t] = perf_timer_read() - t0;
            }
            {
                u32 t0 = perf_timer_read();
                load_matrix_direct(SNN_C_BRAM, c_off, MATRIX_BYTES);
                g_perf.load_c_cycles[t] = perf_timer_read() - t0;
            }

            int timeout = 5000000;
            while (!snn_is_done()) { if (--timeout == 0) { uart_puts("TIMEOUT\r\n"); break; } }  /* 等待上一步计算完成 */
            g_perf.snn_compute_cycles[t-1] = perf_timer_read() - ts0;  /* 记录上一步计算耗时 */

            snn_clear_irq();  /* 清除完成中断，准备下一步 */
            ts0 = perf_timer_read();
            snn_start();  /* 启动下一步计算 */

            uart_puts("  step "); uart_put_dec(t-1); uart_puts(" done\r\n");
        }

        /* 等待最后一步计算完成 */
        {
            int timeout = 5000000;
            while (!snn_is_done()) { if (--timeout == 0) { uart_puts("TIMEOUT\r\n"); break; } }
            g_perf.snn_compute_cycles[num_steps-1] = perf_timer_read() - ts0;
        }

        g_perf.load_matrix_cycles = perf_timer_read() - t_load_all;  /* 总矩阵加载耗时 */

        snn_write(SNN_LIF_EN, 0);  /* 关闭 LIF */
        uart_puts("LIF DONE\r\n");

        /* 读取并发送结果 */
        {
            u32 t0 = perf_timer_read();
            read_result_direct(DDR_R_OFF);
            g_perf.read_r_cycles = perf_timer_read() - t0;
        }
        {
            u32 t0 = perf_timer_read();
            u32 ddr_r = DDR_BASE + DDR_R_OFF;
            Xil_DCacheFlushRange(ddr_r, R_TOTAL_BYTES);
            send_r_chunks_from_ddr(seq);
            g_perf.send_r_cycles = perf_timer_read() - t0;
        }

        g_perf.total_cycles = perf_timer_read() - t_total;  /* 总耗时 */
        send_ack(PKT_START_LIF, seq, 0);
        break;
    }

    /* ---- 读取结果 ---- */
    case PKT_READ_R:
        uart_puts("READ_R\r\n");
        send_result_chunks(seq);
        break;

    /* ---- 查询状态 ---- */
    case PKT_STATUS:
        uart_puts("STATUS\r\n");
        send_status(seq);
        break;

    /* ---- 配置 LIF 参数 ---- */
    case PKT_CFG_LIF:
        if (payload_len >= 8) {
            /* 解析 LIF 配置：使能(1B) + tau_m(2B) + v_th(2B) + v_reset(2B) + t_steps(1B) */
            u8  lif_en_v     = Xil_In8(payload_addr);
            u16 lif_tau_m_v  = ((u16)Xil_In8(payload_addr+1) << 8) | Xil_In8(payload_addr+2);
            u16 lif_v_th_v   = ((u16)Xil_In8(payload_addr+3) << 8) | Xil_In8(payload_addr+4);
            u16 lif_v_rst_v  = ((u16)Xil_In8(payload_addr+5) << 8) | Xil_In8(payload_addr+6);
            u8  lif_tstep_v  = Xil_In8(payload_addr+7);
            snn_set_lif(lif_en_v, lif_tau_m_v, lif_v_th_v, lif_v_rst_v, lif_tstep_v);
            uart_puts("CFG_LIF en="); uart_put_dec(lif_en_v);
            uart_puts(" tau="); uart_put_dec(lif_tau_m_v);
            uart_puts(" vth="); uart_put_dec(lif_v_th_v);
            uart_puts(" vrst="); uart_put_dec(lif_v_rst_v);
            uart_puts(" t="); uart_put_dec(lif_tstep_v);
            uart_puts("\r\n");
            send_ack(PKT_CFG_LIF, seq, 0);
        } else {
            uart_puts("CFG_LIF bad len\r\n");
            send_ack(PKT_CFG_LIF, seq, 1);
        }
        break;

    /* ---- 性能数据请求 ---- */
    case PKT_PERF:
        uart_puts("PERF\r\n");
        send_perf_data(seq);
        break;

    default:
        uart_puts("UNK pkt 0x"); uart_put_hex(type); uart_puts("\r\n");  /* 未知包类型 */
        send_ack(type, seq, 0xFF);
        break;
    }
}

/*
 * 主函数
 * 初始化各外设，进入主循环：
 * 1. 通过 DMA S2MM 等待 PC 发来的 UDP 数据包
 * 2. 接收到数据包后调用 process_packet 处理
 * 3. 如果 SNN 计算完成，自动发送结果回 PC
 */
int main(void) {
    uart_puts("\r\n=== SNN Accelerator ===\r\n");
    uart_puts("Init...\r\n");

    /* 初始化各外设 */
    dma_init();     /* 初始化以太网 DMA */
    uart_puts("DMA init OK\r\n");

    cdma_init();    /* 初始化 CDMA（DDR-BRAM搬运） */
    uart_puts("CDMA init OK\r\n");

    perf_timer_init();  /* 初始化性能计时器 */
    uart_puts("Timer init OK\r\n");

    snn_reset();    /* 复位 SNN 加速器 */
    uart_puts("SNN reset OK\r\n");

    u32 rx_addr = DDR_BASE + DDR_RX_OFF;  /* UDP 接收缓冲区地址 */
    u32 rx_buf  = 9000;                    /* 接收缓冲区大小 */

    uart_puts("Ready.\r\n");

    /* 主循环：接收并处理数据包 */
    while (1) {
        dma_s2mm(rx_addr, rx_buf);  /* 启动 DMA 接收 */
        uart_puts("Waiting for packet...\r\n");

        int rx_ok = 0;
        int poll_cnt = 30000000;
        while (poll_cnt-- > 0) {
            /* 轮询检查 SNN 是否计算完成 */
            if (snn_running && snn_is_done()) {
                uart_puts("DONE\r\n");
                snn_running = 0;
                send_result_chunks(snn_start_seq);  /* 计算完成，发送结果 */
            }
            /* 轮询检查 DMA 接收是否完成 */
            u32 sr = Xil_In32(DMA_BASE + 0x34);
            if (sr & 0x00001000) {  /* S2MM 传输完成 */
                Xil_Out32(DMA_BASE + 0x34, 0x00007000);  /* 清除中断 */
                if (sr & 0x00000070) break;  /* 有错误 */
                rx_ok = 1;
                break;
            }
            if (sr & 0x00000070) break;  /* 接收错误 */
        }

        if (!rx_ok) {
            uart_puts("RX err\r\n");
            continue;
        }

        u32 pkt_len = dma_get_rx_len();  /* 获取接收到的包长度 */
        if (pkt_len < PKT_HDR_SIZE || pkt_len > rx_buf) {  /* 包长度校验 */
            continue;
        }

        uart_puts("Start processing packet\r\n");

        Xil_DCacheInvalidateRange(rx_addr, pkt_len);  /* 无效化缓存以读取最新数据 */
        dma_s2mm(rx_addr, rx_buf);  /* 立即重新启动接收，避免丢包 */
        process_packet(rx_addr, pkt_len);  /* 处理数据包 */

        /* 处理完后再检查一次 SNN 是否完成 */
        if (snn_running && snn_is_done()) {
            uart_puts("DONE\r\n");
            snn_running = 0;
            send_result_chunks(snn_start_seq);
        }
    }

    return 0;
}
