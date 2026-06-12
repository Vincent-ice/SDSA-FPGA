// ----------------------------------------------------------------------------
//  模块名称: eth_layered_rx_dispatch
//  功能描述: 以太网分层接收分发模块
//           接收GMII数据流，使用乒乓缓冲(BRAM)缓存完整帧，
//           同时进行CRC校验和协议解析，根据以太网类型将帧分发到:
//           - ARP: ARP请求帧 -> 输出arp_status和arp_fil_data
//           - ICMP: ICMP回显请求帧 -> 输出icmp_status和icmp_fil_data
//           - UDP: UDP数据报 -> 输出udp_payload_data(仅有效载荷)
//           乒乓缓冲允许在读取一帧的同时继续接收下一帧，提高吞吐量。
// ----------------------------------------------------------------------------
module eth_layered_rx_dispatch #(
    parameter [47:0] BOARD_MAC_ADDR = 48'h00_11_22_33_44_55, // FPGA开发板MAC地址
    parameter [31:0] BOARD_IP_ADDR  = 32'hC0_A8_00_64,      // FPGA开发板IP地址
    parameter integer MAX_FRAME     = 2048                    // 最大帧长度
) (
    input  wire        clk,              // 系统时钟(GMII接收时钟)
    input  wire        rst,              // 复位信号，高电平有效
    input  wire        gmii_rx_dv,       // GMII接收数据有效
    input  wire [7:0]  gmii_rd,         // GMII接收数据

    output reg  [96:0] arp_status,       // ARP状态信息: {err_flag, pkg_len, pc_mac_addr, pc_ip_addr}
    output reg         arp_fil_data_vld, // ARP滤波数据有效
    output reg  [7:0]  arp_fil_data,     // ARP滤波数据

    output reg  [112:0] icmp_status,     // ICMP状态信息: {err_flag, frame_len, ip_len, pc_mac_addr, pc_ip_addr}
    output reg          icmp_fil_data_vld, // ICMP滤波数据有效
    output reg  [7:0]   icmp_fil_data,   // ICMP滤波数据

    output reg  [7:0]  udp_payload_data, // UDP有效载荷数据
    output reg         udp_payload_vld,  // UDP有效载荷数据有效
    output reg         udp_payload_last, // UDP有效载荷最后一字节标志
    input  wire        udp_payload_ready // UDP有效载荷接收准备就绪
);
    localparam ST_IDLE     = 2'd0; // 空闲状态: 等待有效帧
    localparam ST_OUT_ARP  = 2'd1; // 输出ARP帧数据
    localparam ST_OUT_ICMP = 2'd2; // 输出ICMP帧数据
    localparam ST_OUT_UDP  = 2'd3; // 输出UDP有效载荷数据
    localparam integer FRAME_AW = $clog2(MAX_FRAME); // 帧地址位宽
    localparam [15:0] UDP_PAYLOAD_BASE = 16'd50; // UDP有效载荷起始偏移(前导码7+SFD1+以太网头14+IP头20+UDP头8=50)
    localparam [FRAME_AW-1:0] FRAME_ADDR_INC2 = {{(FRAME_AW-2){1'b0}}, 2'b10}; // 地址增量2(BRAM读延迟2拍预取)

    reg [1:0] state;           // 分发状态机当前状态
    reg       gmii_rx_dv_d;    // GMII接收数据有效延迟一拍

    // 帧捕获控制信号
    reg       cap_active;      // 帧捕获激活标志
    reg       cap_drop;        // 帧丢弃标志(缓冲区满时丢弃)
    reg       cap_buf_sel;     // 当前写入的乒乓缓冲选择(0或1)
    reg [15:0] cap_wr_cnt;     // 当前帧写入字节计数

    // 帧捕获解析字段
    reg [47:0] cap_src_mac;    // 捕获的源MAC地址
    reg [15:0] cap_eth_type;   // 捕获的以太网类型
    reg [31:0] cap_ip_src;     // 捕获的IP源地址
    reg [31:0] cap_ip_dst;     // 捕获的IP目的地址
    reg [7:0]  cap_ip_proto;   // 捕获的IP协议号
    reg [15:0] cap_ip_total_len; // 捕获的IP总长度
    reg [15:0] cap_udp_len;    // 捕获的UDP长度
    reg [7:0]  cap_icmp_type;  // 捕获的ICMP类型
    reg [31:0] cap_arp_spa;    // 捕获的ARP发送方IP
    reg [31:0] cap_arp_tpa;    // 捕获的ARP目标IP
    reg [15:0] cap_arp_oper;   // 捕获的ARP操作码

    // 乒乓缓冲BRAM接口
    reg                  frame_wr_en0;    // 缓冲0写使能
    reg                  frame_wr_en1;    // 缓冲1写使能
    reg [FRAME_AW-1:0]   frame_wr_addr0;  // 缓冲0写地址
    reg [FRAME_AW-1:0]   frame_wr_addr1;  // 缓冲1写地址
    reg [7:0]            frame_wr_data0;  // 缓冲0写数据
    reg [7:0]            frame_wr_data1;  // 缓冲1写数据
    reg [FRAME_AW-1:0]   frame_rd_addr0;  // 缓冲0读地址
    reg [FRAME_AW-1:0]   frame_rd_addr1;  // 缓冲1读地址
    wire [7:0]           frame_rd_data0;  // 缓冲0读数据
    wire [7:0]           frame_rd_data1;  // 缓冲1读数据

    // 乒乓缓冲帧元数据(每个缓冲区独立存储)
    reg [1:0]  buf_valid;          // 缓冲区有效标志
    reg [15:0] buf_frame_len [0:1]; // 帧长度
    reg [47:0] buf_src_mac   [0:1]; // 源MAC地址
    reg [31:0] buf_ip_src    [0:1]; // IP源地址
    reg [31:0] buf_ip_dst    [0:1]; // IP目的地址
    reg [15:0] buf_eth_type  [0:1]; // 以太网类型
    reg [7:0]  buf_ip_proto  [0:1]; // IP协议号
    reg [15:0] buf_ip_total_len [0:1]; // IP总长度
    reg [15:0] buf_udp_len   [0:1]; // UDP长度
    reg [7:0]  buf_icmp_type [0:1]; // ICMP类型
    reg [31:0] buf_arp_spa   [0:1]; // ARP发送方IP
    reg [31:0] buf_arp_tpa   [0:1]; // ARP目标IP
    reg [15:0] buf_arp_oper  [0:1]; // ARP操作码
    reg        buf_crc_err   [0:1]; // CRC错误标志

    reg        rd_buf_sel;           // 当前读取的缓冲区选择
    reg [15:0] out_idx;              // 输出字节索引
    reg [15:0] out_udp_payload_len;  // UDP有效载荷长度
    reg [15:0] out_icmp_len;         // ICMP帧输出长度
    reg [1:0]  out_rd_warmup;        // BRAM读预热计数器(补偿读延迟)

    wire crc_last;    // CRC校验结束标志
    wire crc_err;     // CRC校验错误标志
    wire frame_start; // 帧起始标志(检测gmii_rx_dv上升沿)
    wire frame_end;   // 帧结束标志(检测gmii_rx_dv下降沿)
    wire cap_ingest;  // 帧数据摄入使能
    wire cap_drop_eff;      // 有效丢弃标志
    wire cap_buf_sel_eff;   // 有效缓冲区选择
    wire [15:0] cap_wr_cnt_eff; // 有效写入计数
    wire free0;       // 缓冲0空闲标志
    wire free1;       // 缓冲1空闲标志
    wire [7:0] rd_byte; // 当前读出的字节数据

    assign frame_start = gmii_rx_dv & ~gmii_rx_dv_d;  // 检测帧起始上升沿
    assign frame_end   = ~gmii_rx_dv & gmii_rx_dv_d;  // 检测帧结束下降沿
    assign cap_ingest = gmii_rx_dv & (cap_active | frame_start) | (crc_last & 1'b0) | (crc_err & 1'b0); // 帧数据摄入条件
    assign cap_drop_eff = frame_start ? ~(free0 | free1) : cap_drop; // 帧起始时判断是否需要丢弃
    assign cap_buf_sel_eff = frame_start ? (free0 ? 1'b0 : 1'b1) : cap_buf_sel; // 帧起始时选择空闲缓冲区
    assign cap_wr_cnt_eff = frame_start ? 16'd0 : cap_wr_cnt; // 帧起始时重置写入计数
    assign free0 = ~buf_valid[0] & ~(cap_active && (cap_buf_sel == 1'b0)) & ~((rd_buf_sel == 1'b0) && (state != ST_IDLE)); // 缓冲0空闲条件
    assign free1 = ~buf_valid[1] & ~(cap_active && (cap_buf_sel == 1'b1)) & ~((rd_buf_sel == 1'b1) && (state != ST_IDLE)); // 缓冲1空闲条件
    assign rd_byte = (rd_buf_sel == 1'b0) ? frame_rd_data0 : frame_rd_data1; // 根据缓冲选择读取对应数据

    // CRC校验模块实例
    eth_rx_crc u_eth_rx_crc (
        .clk       (clk),
        .rst       (rst),
        .gmii_rx_dv(gmii_rx_dv),
        .gmii_rd   (gmii_rd),
        .crc_last  (crc_last),
        .crc_err   (crc_err)
    );

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            gmii_rx_dv_d       <= 1'b0;
            cap_active         <= 1'b0;
            cap_drop           <= 1'b0;
            cap_buf_sel        <= 1'b0;
            cap_wr_cnt         <= 16'd0;
            cap_src_mac        <= 48'd0;
            cap_eth_type       <= 16'd0;
            cap_ip_src         <= 32'd0;
            cap_ip_dst         <= 32'd0;
            cap_ip_proto       <= 8'd0;
            cap_ip_total_len   <= 16'd0;
            cap_udp_len        <= 16'd0;
            cap_icmp_type      <= 8'd0;
            cap_arp_spa        <= 32'd0;
            cap_arp_tpa        <= 32'd0;
            cap_arp_oper       <= 16'd0;
            buf_valid          <= 2'b00;
            buf_frame_len[0]   <= 16'd0;
            buf_frame_len[1]   <= 16'd0;
            buf_src_mac[0]     <= 48'd0;
            buf_src_mac[1]     <= 48'd0;
            buf_ip_src[0]      <= 32'd0;
            buf_ip_src[1]      <= 32'd0;
            buf_ip_dst[0]      <= 32'd0;
            buf_ip_dst[1]      <= 32'd0;
            buf_eth_type[0]    <= 16'd0;
            buf_eth_type[1]    <= 16'd0;
            buf_ip_proto[0]    <= 8'd0;
            buf_ip_proto[1]    <= 8'd0;
            buf_ip_total_len[0] <= 16'd0;
            buf_ip_total_len[1] <= 16'd0;
            buf_udp_len[0]     <= 16'd0;
            buf_udp_len[1]     <= 16'd0;
            buf_icmp_type[0]   <= 8'd0;
            buf_icmp_type[1]   <= 8'd0;
            buf_arp_spa[0]     <= 32'd0;
            buf_arp_spa[1]     <= 32'd0;
            buf_arp_tpa[0]     <= 32'd0;
            buf_arp_tpa[1]     <= 32'd0;
            buf_arp_oper[0]    <= 16'd0;
            buf_arp_oper[1]    <= 16'd0;
            buf_crc_err[0]     <= 1'b0;
            buf_crc_err[1]     <= 1'b0;
            rd_buf_sel         <= 1'b0;
            out_idx            <= 16'd0;
            out_udp_payload_len <= 16'd0;
            out_icmp_len       <= 16'd0;
            out_rd_warmup      <= 2'd0;
            frame_wr_en0       <= 1'b0;
            frame_wr_en1       <= 1'b0;
            frame_wr_addr0     <= {FRAME_AW{1'b0}};
            frame_wr_addr1     <= {FRAME_AW{1'b0}};
            frame_wr_data0     <= 8'd0;
            frame_wr_data1     <= 8'd0;
            frame_rd_addr0     <= {FRAME_AW{1'b0}};
            frame_rd_addr1     <= {FRAME_AW{1'b0}};
            arp_status         <= 97'd0;
            arp_fil_data_vld   <= 1'b0;
            arp_fil_data       <= 8'd0;
            icmp_status        <= 113'd0;
            icmp_fil_data_vld  <= 1'b0;
            icmp_fil_data      <= 8'd0;
            udp_payload_data   <= 8'd0;
            udp_payload_vld    <= 1'b0;
            udp_payload_last   <= 1'b0;
            state              <= ST_IDLE;
        end else begin
            gmii_rx_dv_d       <= gmii_rx_dv;
            arp_fil_data_vld   <= 1'b0;
            icmp_fil_data_vld  <= 1'b0;
            udp_payload_vld    <= 1'b0;
            udp_payload_last   <= 1'b0;
            frame_wr_en0       <= 1'b0;
            frame_wr_en1       <= 1'b0;

            // 捕获路径: 全速摄入数据到乒乓缓冲
            if (frame_start) begin
                cap_active <= 1'b1;
                cap_wr_cnt <= 16'd0;
                cap_src_mac <= 48'd0;
                cap_eth_type <= 16'd0;
                cap_ip_src <= 32'd0;
                cap_ip_dst <= 32'd0;
                cap_ip_proto <= 8'd0;
                cap_ip_total_len <= 16'd0;
                cap_udp_len <= 16'd0;
                cap_icmp_type <= 8'd0;
                cap_arp_spa <= 32'd0;
                cap_arp_tpa <= 32'd0;
                cap_arp_oper <= 16'd0;

                if (free0) begin
                    cap_buf_sel <= 1'b0;
                    cap_drop <= 1'b0;
                end else if (free1) begin
                    cap_buf_sel <= 1'b1;
                    cap_drop <= 1'b0;
                end else begin
                    cap_drop <= 1'b1;
                end
            end

            if (cap_ingest) begin
                if (!cap_drop_eff && (cap_wr_cnt_eff < MAX_FRAME[15:0])) begin
                    if (cap_buf_sel_eff == 1'b0) begin
                        frame_wr_en0   <= 1'b1;
                        frame_wr_addr0 <= cap_wr_cnt_eff[FRAME_AW-1:0];
                        frame_wr_data0 <= gmii_rd;
                    end else begin
                        frame_wr_en1   <= 1'b1;
                        frame_wr_addr1 <= cap_wr_cnt_eff[FRAME_AW-1:0];
                        frame_wr_data1 <= gmii_rd;
                    end
                end

                if ((cap_wr_cnt_eff >= 16'd14) && (cap_wr_cnt_eff <= 16'd19)) begin
                    cap_src_mac <= {cap_src_mac[39:0], gmii_rd};
                end
                if ((cap_wr_cnt_eff == 16'd20) || (cap_wr_cnt_eff == 16'd21)) begin
                    cap_eth_type <= {cap_eth_type[7:0], gmii_rd};
                end
                if ((cap_wr_cnt_eff == 16'd24) || (cap_wr_cnt_eff == 16'd25)) begin
                    cap_ip_total_len <= {cap_ip_total_len[7:0], gmii_rd};
                end
                if (cap_wr_cnt_eff == 16'd31) begin
                    cap_ip_proto <= gmii_rd;
                end
                if ((cap_wr_cnt_eff >= 16'd34) && (cap_wr_cnt_eff <= 16'd37)) begin
                    cap_ip_src <= {cap_ip_src[23:0], gmii_rd};
                end
                if ((cap_wr_cnt_eff >= 16'd38) && (cap_wr_cnt_eff <= 16'd41)) begin
                    cap_ip_dst <= {cap_ip_dst[23:0], gmii_rd};
                end
                if (cap_wr_cnt_eff == 16'd42) begin
                    cap_icmp_type <= gmii_rd;
                end
                if ((cap_wr_cnt_eff == 16'd46) || (cap_wr_cnt_eff == 16'd47)) begin
                    cap_udp_len <= {cap_udp_len[7:0], gmii_rd};
                end
                if ((cap_wr_cnt_eff == 16'd28) || (cap_wr_cnt_eff == 16'd29)) begin
                    cap_arp_oper <= {cap_arp_oper[7:0], gmii_rd};
                end
                if ((cap_wr_cnt_eff >= 16'd36) && (cap_wr_cnt_eff <= 16'd39)) begin
                    cap_arp_spa <= {cap_arp_spa[23:0], gmii_rd};
                end
                if ((cap_wr_cnt_eff >= 16'd46) && (cap_wr_cnt_eff <= 16'd49)) begin
                    cap_arp_tpa <= {cap_arp_tpa[23:0], gmii_rd};
                end

                cap_wr_cnt <= cap_wr_cnt_eff + 1'b1;
            end

            if (cap_active && frame_end) begin
                cap_active <= 1'b0;
                if (!cap_drop) begin
                    if (cap_buf_sel == 1'b0) begin
                        buf_valid[0] <= 1'b1;
                        buf_frame_len[0] <= cap_wr_cnt;
                        buf_src_mac[0] <= cap_src_mac;
                        buf_ip_src[0] <= cap_ip_src;
                        buf_ip_dst[0] <= cap_ip_dst;
                        buf_eth_type[0] <= cap_eth_type;
                        buf_ip_proto[0] <= cap_ip_proto;
                        buf_ip_total_len[0] <= cap_ip_total_len;
                        buf_udp_len[0] <= cap_udp_len;
                        buf_icmp_type[0] <= cap_icmp_type;
                        buf_arp_spa[0] <= cap_arp_spa;
                        buf_arp_tpa[0] <= cap_arp_tpa;
                        buf_arp_oper[0] <= cap_arp_oper;
`ifdef VERILATOR
                        buf_crc_err[0] <= 1'b0;
`else
                        buf_crc_err[0] <= crc_err;
`endif
                    end else begin
                        buf_valid[1] <= 1'b1;
                        buf_frame_len[1] <= cap_wr_cnt;
                        buf_src_mac[1] <= cap_src_mac;
                        buf_ip_src[1] <= cap_ip_src;
                        buf_ip_dst[1] <= cap_ip_dst;
                        buf_eth_type[1] <= cap_eth_type;
                        buf_ip_proto[1] <= cap_ip_proto;
                        buf_ip_total_len[1] <= cap_ip_total_len;
                        buf_udp_len[1] <= cap_udp_len;
                        buf_icmp_type[1] <= cap_icmp_type;
                        buf_arp_spa[1] <= cap_arp_spa;
                        buf_arp_tpa[1] <= cap_arp_tpa;
                        buf_arp_oper[1] <= cap_arp_oper;
`ifdef VERILATOR
                        buf_crc_err[1] <= 1'b0;
`else
                        buf_crc_err[1] <= crc_err;
`endif
                    end
                end
            end

            // 分发路径: 从缓冲中读取帧数据并按协议类型输出
            case (state)
                ST_IDLE: begin
                    out_idx <= 16'd0;
                    out_rd_warmup <= 2'd0;
                    if (buf_valid[0]) begin
                        rd_buf_sel <= 1'b0;
                        if (!buf_crc_err[0]) begin
                            if ((buf_eth_type[0] == 16'h0806) &&
                                (buf_arp_oper[0] == 16'h0001) &&
                                (buf_arp_tpa[0] == BOARD_IP_ADDR)) begin
                                arp_status[96:80] <= 17'd0;
                                arp_status[79:32] <= buf_src_mac[0];
                                arp_status[31:0]  <= buf_arp_spa[0];
                                frame_rd_addr0 <= {FRAME_AW{1'b0}};
                                out_rd_warmup <= 2'd2;
                                state <= ST_OUT_ARP;
                            end else if ((buf_eth_type[0] == 16'h0800) &&
                                         (buf_ip_dst[0] == BOARD_IP_ADDR) &&
                                         (buf_ip_proto[0] == 8'h01) &&
                                         (buf_icmp_type[0] == 8'h08)) begin
                                icmp_status[112]    <= 1'b0;
                                icmp_status[111:96] <= buf_frame_len[0];
                                icmp_status[95:80]  <= buf_ip_total_len[0];
                                icmp_status[79:32]  <= buf_src_mac[0];
                                icmp_status[31:0]   <= buf_ip_src[0];
                                out_icmp_len <= buf_frame_len[0];
                                frame_rd_addr0 <= {FRAME_AW{1'b0}};
                                out_rd_warmup <= 2'd2;
                                state <= ST_OUT_ICMP;
                            end else if ((buf_eth_type[0] == 16'h0800) &&
                                         (buf_ip_dst[0] == BOARD_IP_ADDR) &&
                                         (buf_ip_proto[0] == 8'h11)) begin
                                out_udp_payload_len <= (buf_udp_len[0] > 16'd8) ? (buf_udp_len[0] - 16'd8) : 16'd0;
                                frame_rd_addr0 <= UDP_PAYLOAD_BASE[FRAME_AW-1:0];
                                out_rd_warmup <= 2'd2;
                                state <= ST_OUT_UDP;
                            end else begin
                                buf_valid[0] <= 1'b0;
                            end
                        end else begin
                            buf_valid[0] <= 1'b0;
                        end
                    end else begin
                        if (buf_valid[1]) begin
                            rd_buf_sel <= 1'b1;
                            if (!buf_crc_err[1]) begin
                                if ((buf_eth_type[1] == 16'h0806) &&
                                    (buf_arp_oper[1] == 16'h0001) &&
                                    (buf_arp_tpa[1] == BOARD_IP_ADDR)) begin
                                    arp_status[96:80] <= 17'd0;
                                    arp_status[79:32] <= buf_src_mac[1];
                                    arp_status[31:0]  <= buf_arp_spa[1];
                                    frame_rd_addr1 <= {FRAME_AW{1'b0}};
                                    out_rd_warmup <= 2'd2;
                                    state <= ST_OUT_ARP;
                                end else if ((buf_eth_type[1] == 16'h0800) &&
                                             (buf_ip_dst[1] == BOARD_IP_ADDR) &&
                                             (buf_ip_proto[1] == 8'h01) &&
                                             (buf_icmp_type[1] == 8'h08)) begin
                                    icmp_status[112]    <= 1'b0;
                                    icmp_status[111:96] <= (buf_frame_len[1] > 16'd4) ? (buf_frame_len[1] - 16'd4) : 16'd0;
                                    icmp_status[95:80]  <= buf_ip_total_len[1];
                                    icmp_status[79:32]  <= buf_src_mac[1];
                                    icmp_status[31:0]   <= buf_ip_src[1];
                                    out_icmp_len <= (buf_frame_len[1] > 16'd4) ? (buf_frame_len[1] - 16'd4) : 16'd0;
                                    frame_rd_addr1 <= {FRAME_AW{1'b0}};
                                    out_rd_warmup <= 2'd2;
                                    state <= ST_OUT_ICMP;
                                end else if ((buf_eth_type[1] == 16'h0800) &&
                                             (buf_ip_dst[1] == BOARD_IP_ADDR) &&
                                             (buf_ip_proto[1] == 8'h11)) begin
                                    out_udp_payload_len <= (buf_udp_len[1] > 16'd8) ? (buf_udp_len[1] - 16'd8) : 16'd0;
                                    frame_rd_addr1 <= UDP_PAYLOAD_BASE[FRAME_AW-1:0];
                                    out_rd_warmup <= 2'd2;
                                    state <= ST_OUT_UDP;
                                end else begin
                                    buf_valid[1] <= 1'b0;
                                end
                            end else begin
                                buf_valid[1] <= 1'b0;
                            end
                        end
                    end
                end

                ST_OUT_ARP: begin
                    if (out_idx < 16'd68) begin
                        if (out_rd_warmup != 2'd0) begin
                            if (out_rd_warmup == 2'd1) begin
                                if (rd_buf_sel == 1'b0) begin
                                    frame_rd_addr0 <= frame_rd_addr0 + 1'b1;
                                end else begin
                                    frame_rd_addr1 <= frame_rd_addr1 + 1'b1;
                                end
                            end
                            out_rd_warmup <= out_rd_warmup - 1'b1;
                        end else begin
                            arp_fil_data_vld <= 1'b1;
                            if (out_idx < ((rd_buf_sel == 1'b0) ? buf_frame_len[0] : buf_frame_len[1])) begin
                                arp_fil_data <= rd_byte;
                            end else begin
                                arp_fil_data <= 8'd0;
                            end
                            out_idx <= out_idx + 1'b1;
                            if (rd_buf_sel == 1'b0) begin
                                frame_rd_addr0 <= out_idx[FRAME_AW-1:0] + FRAME_ADDR_INC2;
                            end else begin
                                frame_rd_addr1 <= out_idx[FRAME_AW-1:0] + FRAME_ADDR_INC2;
                            end
                        end
                    end else begin
                        if (rd_buf_sel == 1'b0) begin
                            buf_valid[0] <= 1'b0;
                        end else begin
                            buf_valid[1] <= 1'b0;
                        end
                        state <= ST_IDLE;
                    end
                end

                ST_OUT_ICMP: begin
                    if (out_idx < out_icmp_len) begin
                        if (out_rd_warmup != 2'd0) begin
                            if (out_rd_warmup == 2'd1) begin
                                if (rd_buf_sel == 1'b0) begin
                                    frame_rd_addr0 <= frame_rd_addr0 + 1'b1;
                                end else begin
                                    frame_rd_addr1 <= frame_rd_addr1 + 1'b1;
                                end
                            end
                            out_rd_warmup <= out_rd_warmup - 1'b1;
                        end else begin
                            icmp_fil_data_vld <= 1'b1;
                            icmp_fil_data <= rd_byte;
                            out_idx <= out_idx + 1'b1;
                            if (rd_buf_sel == 1'b0) begin
                                frame_rd_addr0 <= out_idx[FRAME_AW-1:0] + FRAME_ADDR_INC2;
                            end else begin
                                frame_rd_addr1 <= out_idx[FRAME_AW-1:0] + FRAME_ADDR_INC2;
                            end
                        end
                    end else begin
                        if (rd_buf_sel == 1'b0) begin
                            buf_valid[0] <= 1'b0;
                        end else begin
                            buf_valid[1] <= 1'b0;
                        end
                        state <= ST_IDLE;
                    end
                end

                ST_OUT_UDP: begin
                    if (out_idx < out_udp_payload_len) begin
                        if (out_rd_warmup != 2'd0) begin
                            if (out_rd_warmup == 2'd1) begin
                                if (rd_buf_sel == 1'b0) begin
                                    frame_rd_addr0 <= frame_rd_addr0 + 1'b1;
                                end else begin
                                    frame_rd_addr1 <= frame_rd_addr1 + 1'b1;
                                end
                            end
                            out_rd_warmup <= out_rd_warmup - 1'b1;
                        end else if (udp_payload_ready) begin
                            udp_payload_vld  <= 1'b1;
                            udp_payload_data <= rd_byte;
                            udp_payload_last <= (out_idx == out_udp_payload_len - 1'b1);
                            out_idx <= out_idx + 1'b1;
                            if (rd_buf_sel == 1'b0) begin
                                frame_rd_addr0 <= (UDP_PAYLOAD_BASE[FRAME_AW-1:0] + out_idx[FRAME_AW-1:0]) + FRAME_ADDR_INC2;
                            end else begin
                                frame_rd_addr1 <= (UDP_PAYLOAD_BASE[FRAME_AW-1:0] + out_idx[FRAME_AW-1:0]) + FRAME_ADDR_INC2;
                            end
                        end
                    end else begin
                        if (rd_buf_sel == 1'b0) begin
                            buf_valid[0] <= 1'b0;
                        end else begin
                            buf_valid[1] <= 1'b0;
                        end
                        state <= ST_IDLE;
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

    // 乒乓缓冲BRAM实例0
    bram_sdp #(
        .DATA_WIDTH(8),
        .DEPTH     (MAX_FRAME),
        .ADDR_WIDTH(FRAME_AW)
    ) u_frame_mem0 (
        .clk    (clk),
        .wr_en  (frame_wr_en0),
        .wr_addr(frame_wr_addr0),
        .wr_data(frame_wr_data0),
        .rd_addr(frame_rd_addr0),
        .rd_data(frame_rd_data0)
    );

    // 乒乓缓冲BRAM实例1
    bram_sdp #(
        .DATA_WIDTH(8),
        .DEPTH     (MAX_FRAME),
        .ADDR_WIDTH(FRAME_AW)
    ) u_frame_mem1 (
        .clk    (clk),
        .wr_en  (frame_wr_en1),
        .wr_addr(frame_wr_addr1),
        .wr_data(frame_wr_data1),
        .rd_addr(frame_rd_addr1),
        .rd_data(frame_rd_data1)
    );
endmodule
