//# ----------------------------------------------------------------------------
//#  模块名称: udp_axis_tx_engine
//#  功能描述: UDP发送AXI-Stream引擎模块
//#           从AXI-Stream接口接收payload数据，构造完整的以太网帧并通过GMII发送。
//#           功能:
//#           - 接收AXI-Stream输入数据并缓存到分布式RAM
//#           - 构造以太网帧头: 7字节前导码 + 1字节SFD
//#           - 构造MAC头: 目的MAC + 源MAC + 类型(0x0800=IPv4)
//#           - 构造IP头: 版本/头长度/服务类型/总长度/标识/标志/片偏移/TTL/协议/校验和/源IP/目的IP
//#           - 构造UDP头: 源端口/目的端口/长度/校验和(0)
//#           - 发送payload数据(从分布式RAM读取)
//#           - 帧长不足64字节时自动填充0(PAD)
//#           - 通过eth_tx_crc模块附加CRC32校验
//#           - 支持IP校验和的硬件计算
//#           - 超时和溢出保护: payload超过MAX_PAYLOAD或AXI-Stream无tlast时丢弃
//# ----------------------------------------------------------------------------
module udp_axis_tx_engine #(
    parameter [47:0] FPGA_MAC  = 48'h00_11_22_33_44_55, // FPGA端MAC地址
    parameter [31:0] FPGA_IP   = 32'hC0_A8_00_64,       // FPGA端IP地址(192.168.0.100)
    parameter [15:0] FPGA_PORT = 16'h1234,              // FPGA端UDP端口号
    parameter [47:0] PC_MAC    = 48'hFF_FF_FF_FF_FF_FF, // PC端MAC地址(默认广播)
    parameter [31:0] PC_IP     = 32'hC0_A8_00_01,       // PC端IP地址(192.168.0.1)
    parameter [15:0] PC_PORT   = 16'h5678,              // PC端UDP端口号
    parameter integer MAX_PAYLOAD = 1472                 // 最大payload长度(字节)
) (
    input  wire       clk,            // 系统时钟
    input  wire       rst,            // 复位信号，高电平有效
    // AXI-Stream从接口(接收payload数据)
    input  wire [7:0] s_axis_tdata,   // AXI-Stream数据
    input  wire       s_axis_tvalid,  // AXI-Stream数据有效
    output wire       s_axis_tready,  // AXI-Stream准备就绪
    input  wire       s_axis_tlast,   // AXI-Stream最后一字节
    // GMII发送接口
    output wire       gmii_txc,       // GMII发送时钟
    output wire       gmii_tx_dv,     // GMII发送数据有效
    output wire [7:0] gmii_td,        // GMII发送数据
    output reg        busy            // 发送忙标志
);
    // 状态机状态定义
    localparam ST_IDLE     = 3'd0; // 空闲状态，等待AXI-Stream输入
    localparam ST_CAPTURE  = 3'd1; // 捕获状态，接收AXI-Stream数据到RAM
    localparam ST_SEND_HDR = 3'd2; // 发送帧头状态(前导码+MAC+IP+UDP头)
    localparam ST_SEND_PAY_PRIME = 3'd3; // 发送payload首字节(RAM读延迟)
    localparam ST_SEND_PAY = 3'd4; // 发送payload数据
    localparam ST_SEND_PAD = 3'd5; // 发送填充字节(帧长不足64字节时)
    localparam ST_WAIT_CRC = 3'd6; // 等待CRC发送完成
    localparam ST_DROP     = 3'd7; // 丢弃异常帧(溢出或超时)

    // payload地址位宽(由MAX_PAYLOAD决定)
    localparam integer PAY_AW = $clog2(MAX_PAYLOAD);

    reg [2:0] state;             // 状态机当前状态
    reg [10:0] cap_len;          // 已捕获的payload长度
    reg [11:0] cap_gap_cnt;      // 捕获间隙计数器(用于超时检测)
    reg [10:0] pkt_len;          // 当前包的payload长度
    reg [10:0] pay_idx;          // payload发送索引
    reg [4:0]  pad_idx;          // 填充字节索引
    reg [5:0]  hdr_idx;          // 帧头字节索引(0-49)
    reg [PAY_AW-1:0] pay_rd_addr; // payload RAM读地址
    wire [7:0]       pay_rd_data;  // payload RAM读数据

    reg [7:0] tx_in_data;        // CRC模块输入数据
    reg       tx_in_vld;         // CRC模块输入有效
    wire [7:0] tx_out_data;      // CRC模块输出数据(含CRC)
    wire       tx_out_vld;       // CRC模块输出有效
    reg        tx_out_vld_d;     // CRC输出有效延迟一拍(检测下降沿)

    wire [15:0] ip_total_len;    // IP总长度(IP头20+UDP头8+payload)
    wire [15:0] udp_total_len;   // UDP总长度(UDP头8+payload)
    wire [15:0] ip_checksum;     // IP头部校验和
    wire [4:0]  pad_needed;      // 需要填充的字节数(最小帧64字节-18字节MAC+IP+UDP头)
    reg  [7:0]  hdr_byte;        // 当前帧头字节值

    // GMII时钟直接使用系统时钟
    assign gmii_txc = clk;
    // GMII数据有效跟随CRC模块输出有效
    assign gmii_tx_dv = tx_out_vld;
    // GMII数据来自CRC模块输出
    assign gmii_td = tx_out_data;
    // AXI-Stream准备就绪: 仅在空闲和捕获状态时接收数据
    assign s_axis_tready = (state == ST_IDLE) || (state == ST_CAPTURE);

    // IP总长度 = IP头(20) + UDP头(8) + payload
    assign ip_total_len  = 16'd28 + {5'd0, pkt_len};
    // UDP总长度 = UDP头(8) + payload
    assign udp_total_len = 16'd8 + {5'd0, pkt_len};
    // 需要填充的字节数: 以太网最小帧46字节payload(MAC+IP+UDP=28, 64-18=46)
    // 但这里按18字节最小payload计算(46-28=18)
    assign pad_needed = (pkt_len < 11'd18) ? (5'd18 - pkt_len[4:0]) : 5'd0;

    // IP头部校验和计算函数
    // 对IP头部(20字节)中除校验和外的所有16位字求和，取反码
    function [15:0] calc_ip_checksum;
        input [15:0] total_len;
        reg [19:0] sum;
        begin
            sum = 20'd0;
            sum = sum + 20'h04500;           // 版本(4) + 头长度(5) + 服务类型(00)
            sum = sum + {4'd0, total_len};    // IP总长度
            sum = sum + 20'h00000;           // 标识字段(0)
            sum = sum + 20'h00000;           // 标志+片偏移(0)
            sum = sum + 20'h04011;           // TTL(64) + 协议(17=UDP)
            sum = sum + {4'd0, FPGA_IP[31:16]};  // 源IP高16位
            sum = sum + {4'd0, FPGA_IP[15:0]};   // 源IP低16位
            sum = sum + {4'd0, PC_IP[31:16]};    // 目的IP高16位
            sum = sum + {4'd0, PC_IP[15:0]};     // 目的IP低16位
            // 将进位加回低16位(两次以确保无进位)
            sum = {4'd0, sum[15:0]} + {16'd0, sum[19:16]};
            sum = {4'd0, sum[15:0]} + {16'd0, sum[19:16]};
            // 取反码得到校验和
            calc_ip_checksum = ~sum[15:0];
        end
    endfunction

    // 根据当前pkt_len计算IP校验和
    assign ip_checksum = calc_ip_checksum(ip_total_len);

    // 帧头字节查找表: 根据hdr_idx输出对应的帧头字节
    // 帧头结构(50字节):
    //   [0-6]:   前导码(7字节0x55)
    //   [7]:     SFD(1字节0xD5)
    //   [8-13]:  目的MAC地址(6字节)
    //   [14-19]: 源MAC地址(6字节)
    //   [20-21]: 以太网类型(0x0800=IPv4)
    //   [22-23]: IP版本+头长度(0x45) + 服务类型(0x00)
    //   [24-25]: IP总长度
    //   [26-27]: IP标识(0x0000)
    //   [28-29]: IP标志+片偏移(0x0000)
    //   [30-31]: TTL(0x40=64) + 协议(0x11=UDP)
    //   [32-33]: IP校验和
    //   [34-37]: 源IP地址
    //   [38-41]: 目的IP地址
    //   [42-43]: 源UDP端口
    //   [44-45]: 目的UDP端口
    //   [46-47]: UDP长度
    //   [48-49]: UDP校验和(0x0000，可选)
    always @(*) begin
        case (hdr_idx)
            6'd0,  6'd1,  6'd2,  6'd3,  6'd4,  6'd5,  6'd6: hdr_byte = 8'h55; // 前导码
            6'd7:  hdr_byte = 8'hD5;                                                // SFD
            6'd8:  hdr_byte = PC_MAC[47:40];  // 目的MAC[5]
            6'd9:  hdr_byte = PC_MAC[39:32];  // 目的MAC[4]
            6'd10: hdr_byte = PC_MAC[31:24];  // 目的MAC[3]
            6'd11: hdr_byte = PC_MAC[23:16];  // 目的MAC[2]
            6'd12: hdr_byte = PC_MAC[15:8];   // 目的MAC[1]
            6'd13: hdr_byte = PC_MAC[7:0];    // 目的MAC[0]
            6'd14: hdr_byte = FPGA_MAC[47:40]; // 源MAC[5]
            6'd15: hdr_byte = FPGA_MAC[39:32]; // 源MAC[4]
            6'd16: hdr_byte = FPGA_MAC[31:24]; // 源MAC[3]
            6'd17: hdr_byte = FPGA_MAC[23:16]; // 源MAC[2]
            6'd18: hdr_byte = FPGA_MAC[15:8];  // 源MAC[1]
            6'd19: hdr_byte = FPGA_MAC[7:0];   // 源MAC[0]
            6'd20: hdr_byte = 8'h08;            // 以太网类型高字节
            6'd21: hdr_byte = 8'h00;            // 以太网类型低字节(0x0800=IPv4)
            6'd22: hdr_byte = 8'h45;            // IP版本(4) + 头长度(5*4=20字节)
            6'd23: hdr_byte = 8'h00;            // IP服务类型(DSCP+ECN)
            6'd24: hdr_byte = ip_total_len[15:8]; // IP总长度高字节
            6'd25: hdr_byte = ip_total_len[7:0];  // IP总长度低字节
            6'd26: hdr_byte = 8'h00;            // IP标识高字节
            6'd27: hdr_byte = 8'h00;            // IP标识低字节
            6'd28: hdr_byte = 8'h00;            // IP标志+片偏移高字节
            6'd29: hdr_byte = 8'h00;            // IP标志+片偏移低字节
            6'd30: hdr_byte = 8'h40;            // TTL=64
            6'd31: hdr_byte = 8'h11;            // 协议=17(UDP)
            6'd32: hdr_byte = ip_checksum[15:8]; // IP校验和高字节
            6'd33: hdr_byte = ip_checksum[7:0];  // IP校验和低字节
            6'd34: hdr_byte = FPGA_IP[31:24];   // 源IP[0]
            6'd35: hdr_byte = FPGA_IP[23:16];   // 源IP[1]
            6'd36: hdr_byte = FPGA_IP[15:8];    // 源IP[2]
            6'd37: hdr_byte = FPGA_IP[7:0];     // 源IP[3]
            6'd38: hdr_byte = PC_IP[31:24];     // 目的IP[0]
            6'd39: hdr_byte = PC_IP[23:16];     // 目的IP[1]
            6'd40: hdr_byte = PC_IP[15:8];      // 目的IP[2]
            6'd41: hdr_byte = PC_IP[7:0];       // 目的IP[3]
            6'd42: hdr_byte = FPGA_PORT[15:8];  // 源UDP端口高字节
            6'd43: hdr_byte = FPGA_PORT[7:0];   // 源UDP端口低字节
            6'd44: hdr_byte = PC_PORT[15:8];    // 目的UDP端口高字节
            6'd45: hdr_byte = PC_PORT[7:0];     // 目的UDP端口低字节
            6'd46: hdr_byte = udp_total_len[15:8]; // UDP长度高字节
            6'd47: hdr_byte = udp_total_len[7:0];  // UDP长度低字节
            6'd48: hdr_byte = 8'h00;            // UDP校验和高字节(0=不计算)
            6'd49: hdr_byte = 8'h00;            // UDP校验和低字节
            default: hdr_byte = 8'h00;
        endcase
    end

    // 主状态机
    always @(posedge clk or posedge rst) begin
        if (rst) begin
            state        <= ST_IDLE;
            cap_len      <= 11'd0;
            cap_gap_cnt  <= 12'd0;
            pkt_len      <= 11'd0;
            pay_idx      <= 11'd0;
            pad_idx      <= 5'd0;
            hdr_idx      <= 6'd0;
            tx_in_data   <= 8'd0;
            tx_in_vld    <= 1'b0;
            tx_out_vld_d <= 1'b0;
            busy         <= 1'b0;
        end else begin
            tx_in_vld    <= 1'b0;
            tx_out_vld_d <= tx_out_vld;

            case (state)
                ST_IDLE: begin
                    busy    <= 1'b0;
                    cap_len <= 11'd0;
                    cap_gap_cnt <= 12'd0;
                    if (s_axis_tvalid) begin
                        busy <= 1'b1;
                        if (s_axis_tlast) begin
                            // 单字节包: 直接记录长度为1，跳到发送帧头
                            pkt_len <= 11'd1;
                            hdr_idx <= 6'd0;
                            state   <= ST_SEND_HDR;
                        end else begin
                            // 多字节包: 进入捕获状态
                            cap_len <= 11'd1;
                            state   <= ST_CAPTURE;
                        end
                    end
                end

                ST_CAPTURE: begin
                    if (s_axis_tvalid) begin
                        cap_gap_cnt <= 12'd0;
                        if (cap_len < MAX_PAYLOAD[10:0]) begin
                            if (s_axis_tlast) begin
                                // 收到tlast: 记录payload长度，开始发送帧头
                                pkt_len <= cap_len + 1'b1;
                                hdr_idx <= 6'd0;
                                state   <= ST_SEND_HDR;
                            end else begin
                                // 继续捕获
                                cap_len <= cap_len + 1'b1;
                            end
                        end else begin
                            // payload超过最大长度: 丢弃异常帧
                            state <= ST_DROP;
                        end
                    end else if (cap_len != 11'd0) begin
                        // AXI-Stream间隙: 不自动关闭包，仅在超时后丢弃
                        if (cap_gap_cnt == 12'd4095) begin
                            state <= ST_DROP;
                            cap_gap_cnt <= 12'd0;
                        end else begin
                            cap_gap_cnt <= cap_gap_cnt + 1'b1;
                        end
                    end
                end

                ST_DROP: begin
                    // 丢弃异常帧: 等待tlast或持续空闲后恢复
                    if (s_axis_tvalid) begin
                        cap_gap_cnt <= 12'd0;
                    end else if (cap_gap_cnt != 12'd4095) begin
                        cap_gap_cnt <= cap_gap_cnt + 1'b1;
                    end

                    if ((s_axis_tvalid && s_axis_tlast) || (!s_axis_tvalid && (cap_gap_cnt == 12'd4095))) begin
                        cap_len <= 11'd0;
                        cap_gap_cnt <= 12'd0;
                        busy <= 1'b0;
                        state <= ST_IDLE;
                    end
                end

                ST_SEND_HDR: begin
                    // 逐字节发送帧头(50字节)
                    tx_in_vld  <= 1'b1;
                    tx_in_data <= hdr_byte;
                    if (hdr_idx == 6'd49) begin
                        // 帧头发送完成，准备发送payload
                        pay_idx    <= 11'd0;
                        pad_idx    <= 5'd0;
                        pay_rd_addr <= {PAY_AW{1'b0}};
                        state      <= ST_SEND_PAY_PRIME;
                    end else begin
                        hdr_idx <= hdr_idx + 1'b1;
                    end
                end

                ST_SEND_PAY_PRIME: begin
                    // 发送payload首字节(RAM有一个时钟周期读延迟)
                    tx_in_vld  <= 1'b1;
                    tx_in_data <= pay_rd_data;
                    if (pkt_len == 11'd1) begin
                        // 单字节payload: 判断是否需要填充
                        if (pad_needed != 5'd0) begin
                            pad_idx <= 5'd0;
                            state   <= ST_SEND_PAD;
                        end else begin
                            state <= ST_WAIT_CRC;
                        end
                    end else begin
                        // 多字节payload: 继续发送
                        pay_idx     <= 11'd1;
                        pay_rd_addr <= {{(PAY_AW-1){1'b0}}, 1'b1};
                        state       <= ST_SEND_PAY;
                    end
                end

                ST_SEND_PAY: begin
                    // 逐字节发送payload数据(从RAM读取)
                    tx_in_vld  <= 1'b1;
                    tx_in_data <= pay_rd_data;
                    if (pay_idx == pkt_len - 1'b1) begin
                        // payload发送完成: 判断是否需要填充
                        if (pad_needed != 5'd0) begin
                            pad_idx <= 5'd0;
                            state   <= ST_SEND_PAD;
                        end else begin
                            state <= ST_WAIT_CRC;
                        end
                    end else begin
                        pay_idx <= pay_idx + 1'b1;
                        pay_rd_addr <= pay_idx[PAY_AW-1:0] + 1'b1;
                    end
                end

                ST_SEND_PAD: begin
                    // 发送填充字节(0x00)，确保帧长>=64字节
                    tx_in_vld  <= 1'b1;
                    tx_in_data <= 8'h00;
                    if (pad_idx == pad_needed - 1'b1) begin
                        state <= ST_WAIT_CRC;
                    end else begin
                        pad_idx <= pad_idx + 1'b1;
                    end
                end

                ST_WAIT_CRC: begin
                    // 等待CRC模块输出完成(tx_out_vld下降沿表示CRC发送结束)
                    if (~tx_out_vld && tx_out_vld_d) begin
                        state <= ST_IDLE;
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

    // Payload分布式RAM: 存储AXI-Stream输入的payload数据
    // 使用分布式RAM(查找表实现)，支持组合逻辑读取(零延迟)
    (* ram_style = "distributed" *) reg [7:0] pay_mem [0:MAX_PAYLOAD-1];
    always @(posedge clk) begin
        if (s_axis_tvalid & s_axis_tready & (cap_len < MAX_PAYLOAD[10:0])) begin
            pay_mem[cap_len[PAY_AW-1:0]] <= s_axis_tdata;
        end
    end
    // 组合逻辑读: 地址变化时数据立即可用
    assign pay_rd_data = pay_mem[pay_rd_addr];

    // CRC32附加模块: 在帧数据后自动附加4字节CRC32校验
    eth_tx_crc u_eth_tx_crc (
        .clk        (clk),
        .rst        (rst),
        .pi_data_vld(tx_in_vld),     // 输入数据有效
        .pi_data    (tx_in_data),     // 输入数据
        .po_data_vld(tx_out_vld),     // 输出数据有效(含CRC)
        .po_data    (tx_out_data)     // 输出数据(帧数据+CRC)
    );
endmodule
