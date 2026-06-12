`timescale 1ns / 1ps
//# ----------------------------------------------------------------------------
//#  模块名称: icmp_eth_tx_cal_check_sum
//#  功能描述: ICMP发送校验和计算模块
//#           使用FIFO(BRAM)缓存ICMP帧数据，同时计算IP首部校验和和ICMP校验和。
//#           计算完成后从FIFO回放数据，在对应位置(IP头字节32-33和ICMP字节44-45)
//#           替换为计算出的校验和值。
//#           状态机: IDLE -> CAPTURE -> PREP_OUT -> OUTPUT
//# ----------------------------------------------------------------------------

// 使用fifo_data(BRAM后端)缓存帧，完成校验和计算后再顺序回放
module icmp_eth_tx_cal_check_sum(
        input             clk,        // 系统时钟
        input             rst,        // 复位信号，高电平有效
        input   [112:0]   status,     // ICMP状态信息
        input             pi_data_vld, // 输入数据有效
        input    [7:0]    pi_data,    // 输入数据
        output reg        po_data_vld, // 输出数据有效(含校验和)
        output reg [7:0]  po_data     // 输出数据(含校验和)
    );

localparam ST_IDLE     = 2'd0; // 空闲状态: 等待数据
localparam ST_CAPTURE  = 2'd1; // 捕获状态: 缓存帧数据并计算校验和
localparam ST_PREP_OUT = 2'd2; // 准备输出状态: 完成校验和折叠计算
localparam ST_OUTPUT   = 2'd3; // 输出状态: 从FIFO回放数据并替换校验和

localparam MEM_DEPTH = 2048; // FIFO存储深度
localparam MEM_AW    = 11;   // FIFO地址位宽

reg [1:0] state;           // 状态机当前状态

reg        fifo_wr_en;     // FIFO写使能
reg        fifo_rd_en;     // FIFO读使能
reg [7:0]  fifo_din;       // FIFO写数据
wire [7:0] fifo_dout;      // FIFO读数据
wire       fifo_full;      // FIFO满标志
wire       fifo_empty;     // FIFO空标志

reg [MEM_AW-1:0] wr_idx;       // 写入字节索引
reg [MEM_AW-1:0] frame_len;    // 帧总长度
reg [MEM_AW-1:0] out_req_cnt;  // 读请求计数器
reg [MEM_AW-1:0] out_send_cnt; // 已发送字节计数器
reg              rd_d1;        // 读请求延迟1拍
reg              rd_d2;        // 读请求延迟2拍
reg              rd_d3;        // 读请求延迟3拍(BRAM读延迟补偿)

reg [31:0] ip_sum;        // IP首部校验和累加器
reg [7:0]  ip_hi;         // IP首部校验和高字节缓存(奇数字节处理)
reg        ip_half;       // IP首部校验和半字对齐标志
reg [15:0] ip_crc;        // IP首部校验和最终值

reg [31:0] icmp_sum;      // ICMP校验和累加器
reg [31:0] icmp_sum_work; // ICMP校验和中间值(处理奇数字节)
reg        icmp_half;     // ICMP校验和半字对齐标志
reg [7:0]  icmp_hi;       // ICMP校验和高字节缓存
reg [15:0] icmp_crc;      // ICMP校验和最终值

reg [16:0] fold_sum;      // 校验和折叠中间值
reg [16:0] fold_sum2;     // 校验和折叠第二次中间值
reg [7:0]  calc_b;        // 当前参与计算的字节(校验和位置置零)
reg [MEM_AW-1:0] idx_now; // 当前处理的字节索引
reg              req_now;  // 当前是否需要发读请求

wire [15:0] ip_len = status[95:80]; // IP总长度
wire [MEM_AW-1:0] frame_target_len = ip_len[MEM_AW-1:0] + 11'd22; // 帧总长度=IP长度+22(前导码7+SFD1+以太网头14)

always @(posedge clk or posedge rst) begin
    if (rst) begin
        state       <= ST_IDLE;
        fifo_wr_en  <= 1'b0;
        fifo_rd_en  <= 1'b0;
        fifo_din    <= 8'd0;
        wr_idx      <= {MEM_AW{1'b0}};
        frame_len   <= {MEM_AW{1'b0}};
        out_req_cnt <= {MEM_AW{1'b0}};
        out_send_cnt<= {MEM_AW{1'b0}};
        rd_d1       <= 1'b0;
        rd_d2       <= 1'b0;
        rd_d3       <= 1'b0;
        ip_sum      <= 32'd0;
        ip_hi       <= 8'd0;
        ip_half     <= 1'b0;
        ip_crc      <= 16'd0;
        icmp_sum    <= 32'd0;
        icmp_half   <= 1'b0;
        icmp_hi     <= 8'd0;
        icmp_crc    <= 16'd0;
        po_data_vld <= 1'b0;
        po_data     <= 8'd0;
    end else begin
        fifo_wr_en  <= 1'b0;
        fifo_rd_en  <= 1'b0;
        po_data_vld <= 1'b0;

        case (state)
            ST_IDLE: begin
                // 空闲状态: 初始化计数器，等待第一个有效数据
                wr_idx      <= {MEM_AW{1'b0}};
                out_req_cnt <= {MEM_AW{1'b0}};
                out_send_cnt<= {MEM_AW{1'b0}};
                rd_d1       <= 1'b0;
                rd_d2       <= 1'b0;
                rd_d3       <= 1'b0;
                if (pi_data_vld && !fifo_full) begin
                    fifo_wr_en <= 1'b1;
                    fifo_din   <= pi_data;
                    wr_idx     <= {{(MEM_AW-1){1'b0}},1'b1};

                    ip_sum    <= 32'd0;  // 初始化IP校验和累加器
                    ip_hi     <= 8'd0;
                    ip_half   <= 1'b0;
                    icmp_sum  <= 32'd0;  // 初始化ICMP校验和累加器
                    icmp_half <= 1'b0;
                    icmp_hi   <= 8'd0;
                    state     <= ST_CAPTURE;
                end
            end

            ST_CAPTURE: begin
                // 捕获状态: 缓存数据到FIFO，同时计算IP和ICMP校验和
                if (pi_data_vld && !fifo_full && (wr_idx < frame_target_len)) begin
                    idx_now    = wr_idx;
                    fifo_wr_en <= 1'b1;
                    fifo_din   <= pi_data;

                    // IP首部校验和计算(字节22-41)，校验和位置(32-33)置零
                    if ((idx_now >= 11'd22) && (idx_now <= 11'd41)) begin
                        if ((idx_now == 11'd32) || (idx_now == 11'd33))
                            calc_b = 8'h00;
                        else
                            calc_b = pi_data;

                        if (!ip_half) begin
                            ip_hi   <= calc_b;
                            ip_half <= 1'b1;
                        end else begin
                            ip_sum  <= ip_sum + {ip_hi, calc_b};
                            ip_half <= 1'b0;
                        end
                    end

                    // ICMP校验和计算(字节42起)，校验和位置(44-45)置零
                    if (idx_now >= 11'd42) begin
                        if ((idx_now == 11'd44) || (idx_now == 11'd45))
                            calc_b = 8'h00;
                        else
                            calc_b = pi_data;

                        if (!icmp_half) begin
                            icmp_hi   <= calc_b;
                            icmp_half <= 1'b1;
                        end else begin
                            icmp_sum  <= icmp_sum + {icmp_hi, calc_b};
                            icmp_half <= 1'b0;
                        end
                    end

                    wr_idx <= wr_idx + 1'b1;
                    if (wr_idx + 1'b1 >= frame_target_len) begin
                        frame_len <= frame_target_len;
                        state <= ST_PREP_OUT;
                    end
                end
            end

            ST_PREP_OUT: begin
                // 准备输出: 完成校验和的折叠计算(进位回卷+取反)
                fold_sum  = {1'b0, ip_sum[31:16]} + {1'b0, ip_sum[15:0]};
                fold_sum2 = {1'b0, fold_sum[15:0]} + {16'd0, fold_sum[16]};
                ip_crc <= ~fold_sum2[15:0];

                if (icmp_half)
                    icmp_sum_work = icmp_sum + {16'd0, icmp_hi, 8'h00};
                else
                    icmp_sum_work = icmp_sum;

                fold_sum  = {1'b0, icmp_sum_work[31:16]} + {1'b0, icmp_sum_work[15:0]};
                fold_sum2 = {1'b0, fold_sum[15:0]} + {16'd0, fold_sum[16]};
                icmp_crc <= ~fold_sum2[15:0];

                out_req_cnt  <= {MEM_AW{1'b0}};
                out_send_cnt <= {MEM_AW{1'b0}};
                rd_d1        <= 1'b0;
                rd_d2        <= 1'b0;
                rd_d3        <= 1'b0;
                state        <= ST_OUTPUT;
            end

            ST_OUTPUT: begin
                // 输出状态: 从FIFO回放数据，在校验和位置替换计算值
                req_now    = (out_req_cnt < frame_len);
                fifo_rd_en <= req_now && !fifo_empty;
                rd_d1      <= req_now && !fifo_empty;
                rd_d2      <= rd_d1;
                rd_d3      <= rd_d2;

                if (req_now && !fifo_empty)
                    out_req_cnt <= out_req_cnt + 1'b1;

                if (rd_d3) begin
                    po_data_vld <= 1'b1;
                    case (out_send_cnt)
                        11'd32: po_data <= ip_crc[15:8];
                        11'd33: po_data <= ip_crc[7:0];
                        11'd44: po_data <= icmp_crc[15:8];
                        11'd45: po_data <= icmp_crc[7:0];
                        default: po_data <= fifo_dout;
                    endcase

                    if (out_send_cnt == frame_len - 1'b1) begin
                        state <= ST_IDLE;
                    end
                    out_send_cnt <= out_send_cnt + 1'b1;
                end
            end

            default: state <= ST_IDLE;
        endcase
    end
end

// ICMP帧数据FIFO实例
fifo_data #(
    .DATA_WIDTH(8),
    .FIFO_DEPTH(MEM_DEPTH),
    .ADDR_WIDTH(MEM_AW)
) u_icmp_frame_fifo (
    .clk   (clk),
    .rst_n (~rst),
    .wr_en (fifo_wr_en),
    .din   (fifo_din),
    .full  (fifo_full),
    .rd_en (fifo_rd_en),
    .dout  (fifo_dout),
    .empty (fifo_empty)
);

endmodule
