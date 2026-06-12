// ----------------------------------------------------------------------------
//  模块名称: eth_top
//  功能描述: 以太网顶层模块
//           完整的以太网协议栈顶层，支持ARP/ICMP/UDP三种协议。
//           接收路径: RGMII -> GMII -> 分层接收分发 -> ARP/ICMP/UDP处理
//           发送路径: ARP/ICMP/UDP -> 发送仲裁 -> CRC附加 -> GMII -> RGMII
//           UDP数据通过AXI-Stream接口与用户逻辑交互(32位宽)，
//           内部使用异步FIFO进行跨时钟域数据传输。
//           支持Verilator仿真模式(跳过Xilinx原语)。
// ----------------------------------------------------------------------------
module eth_top (
    input  wire        clk,          // 系统时钟(用户逻辑侧)
    input  wire        clk_125m,     // 125MHz以太网时钟
    input  wire        clk_200m,     // 200MHz IDELAY参考时钟
    input  wire        rst_n,        // 复位信号，低电平有效

    input  wire        rgmii_rx_clk, // RGMII接收时钟
    input  wire [3:0]  rgmii_rxd,    // RGMII接收数据
    input  wire        rgmii_rx_ctl, // RGMII接收控制
    output wire        rgmii_tx_clk, // RGMII发送时钟
    output wire [3:0]  rgmii_txd,    // RGMII发送数据
    output wire        rgmii_tx_ctl, // RGMII发送控制

    output wire        phy_rst_n,    // PHY芯片复位，低电平有效
    output wire        phy_mdc,      // MDIO时钟
    inout  wire        phy_mdio,     // MDIO数据(双向)

    // 接收AXI-Stream接口(32位宽，输出到用户逻辑)
    output wire [31:0] rx_axis_tdata,  // 接收数据
    output wire [3:0]  rx_axis_tkeep,  // 接收字节有效掩码
    output wire        rx_axis_tvalid, // 接收数据有效
    input  wire        rx_axis_tready, // 接收准备就绪
    output wire        rx_axis_tlast,  // 接收帧结束标志

    // 发送AXI-Stream接口(32位宽，来自用户逻辑)
    input  wire [31:0] tx_axis_tdata,  // 发送数据
    input  wire [3:0]  tx_axis_tkeep,  // 发送字节有效掩码
    input  wire        tx_axis_tvalid, // 发送数据有效
    output wire        tx_axis_tready, // 发送准备就绪
    input  wire        tx_axis_tlast,  // 发送帧结束标志

`ifdef VERILATOR
    input  wire        sim_gmii_rx_en,  // 仿真: GMII接收使能
    input  wire        sim_gmii_rx_dv,  // 仿真: GMII接收数据有效
    input  wire [7:0]  sim_gmii_rd,     // 仿真: GMII接收数据
    output wire        sim_gmii_tx_dv,  // 仿真: GMII发送数据有效
    output wire [7:0]  sim_gmii_td,     // 仿真: GMII发送数据
`endif

    input  wire [2:0]  link_log_page,   // 链路日志页面选择
    output wire [3:0]  link_log         // 链路活跃指示LED
);

    // 网络参数配置
    localparam FPGA_MAC = 48'h00_11_22_33_44_55;  // FPGA MAC地址
    localparam FPGA_IP  = 32'hC0_A8_00_64;        // FPGA IP地址(192.168.0.100)
    localparam PC_MAC   = 48'hFF_FF_FF_FF_FF_FF;  // PC MAC地址(广播)
    localparam PC_IP    = 32'hC0_A8_00_01;        // PC IP地址(192.168.0.1)
    localparam FPGA_PORT = 16'h1234;               // FPGA UDP端口
    localparam PC_PORT   = 16'h5678;               // PC UDP端口
    localparam GATEWAY   = 32'hC0_A8_00_01;        // 网关地址
    localparam SUBNET    = 32'hFF_FF_FF_00;        // 子网掩码

    wire        rst;
    wire        gmii_rxc;
    wire        gmii_rx_dv;
    wire [7:0]  gmii_rd;

    wire        gmii_txc_arp;
    wire        gmii_tx_dv_arp;
    wire [7:0]  gmii_td_arp;

    wire        gmii_txc_icmp;
    wire        gmii_tx_dv_icmp;
    wire [7:0]  gmii_td_icmp;

    wire        gmii_txc_udp_axis;
    wire        gmii_tx_dv_udp_axis;
    wire [7:0]  gmii_td_udp_axis;

    wire        gmii_txc_sel;
    wire        gmii_tx_dv_sel;
    wire [7:0]  gmii_td_sel;

    wire [96:0]  arp_status;
    wire [7:0]   arp_fil_data;
    wire         arp_fil_data_vld;

    wire [112:0] icmp_status;
    wire [7:0]   icmp_fil_data;
    wire         icmp_fil_data_vld;

    reg  [23:0] link_cnt [3:0];

    wire [7:0] tx_axis8_data;
    wire       tx_axis8_valid;
    wire       tx_axis8_ready;
    wire       tx_axis8_last;

    wire [7:0] tx_fifo8_data;
    wire       tx_fifo8_valid;
    wire       tx_fifo8_ready;
    wire       tx_fifo8_last;

    wire [7:0] rx_fifo8_data;
    wire       rx_fifo8_valid;
    wire       rx_fifo8_ready;
    wire       rx_fifo8_last;

    wire [7:0] rx_udp_data;
    wire       rx_udp_last;
    wire       rx_udp_vld;
    wire       rx_fifo_wr_ready;

    wire [31:0] rx_axis_tdata_i;
    wire [3:0]  rx_axis_tkeep_i;
    wire        rx_axis_tvalid_i;
    wire        rx_axis_tlast_i;

    reg  [3:0] link_log_r;

`ifdef VERILATOR
    reg  [3:0]  rgmii_rx_nib_lo;
    reg  [7:0]  gmii_rd_r;
`endif
    wire        udp_tx_busy;

    assign rst = ~rst_n;

    assign phy_rst_n = rst_n;
    assign phy_mdc   = 1'b0;
    assign phy_mdio  = 1'bz;
`ifdef VERILATOR
    assign sim_gmii_tx_dv = gmii_tx_dv_sel;
    assign sim_gmii_td    = gmii_td_sel;
`endif

    // 复用原工程协议栈链路：RGMII -> GMII -> ARP/UDP/ICMP 回环 -> RGMII
`ifdef VERILATOR
    // 行为模型：避免依赖Xilinx原语，便于协议级回归
    assign gmii_rxc = rgmii_rx_clk ^ (clk_125m & 1'b0) ^ (clk_200m & 1'b0);
    assign gmii_rx_dv = sim_gmii_rx_en ? sim_gmii_rx_dv : rgmii_rx_ctl;
    assign gmii_rd = sim_gmii_rx_en ? sim_gmii_rd : gmii_rd_r;

    always @(posedge rgmii_rx_clk or posedge rst) begin
        if (rst) begin
            rgmii_rx_nib_lo <= 4'd0;
        end else begin
            rgmii_rx_nib_lo <= rgmii_rxd;
        end
    end

    always @(negedge rgmii_rx_clk or posedge rst) begin
        if (rst) begin
            gmii_rd_r <= 8'd0;
        end else begin
            gmii_rd_r <= {rgmii_rxd, rgmii_rx_nib_lo};
        end
    end
`else
    rgmii_to_gmii u_rgmii_to_gmii (
        // 注意：该模块内 IDELAYCTRL 建议 200MHz 参考时钟
        .idelay_clk   (clk_200m),
        .rst          (rst),
        .rgmii_rxc    (rgmii_rx_clk),
        .rgmii_rx_ctl (rgmii_rx_ctl),
        .rgmii_rd     (rgmii_rxd),
        .gmii_rxc     (gmii_rxc),
        .gmii_rx_dv   (gmii_rx_dv),
        .gmii_rx_err  (),
        .gmii_rd      (gmii_rd)
    );
`endif

    eth_layered_rx_dispatch #(
        .BOARD_MAC_ADDR(FPGA_MAC),
        .BOARD_IP_ADDR (FPGA_IP),
        .MAX_FRAME     (2048)
    ) u_eth_layered_rx_dispatch (
        .clk          (gmii_rxc),
        .rst          (rst),
        .gmii_rx_dv   (gmii_rx_dv),
        .gmii_rd      (gmii_rd),
        .arp_status   (arp_status),
        .arp_fil_data_vld(arp_fil_data_vld),
        .arp_fil_data (arp_fil_data),
        .icmp_status  (icmp_status),
        .icmp_fil_data_vld(icmp_fil_data_vld),
        .icmp_fil_data(icmp_fil_data),
        .udp_payload_data (rx_udp_data),
        .udp_payload_vld  (rx_udp_vld),
        .udp_payload_last (rx_udp_last),
        .udp_payload_ready(rx_fifo_wr_ready)
    );

    assign gmii_txc_arp  = gmii_rxc;
    assign gmii_txc_icmp = gmii_rxc;

    arp_eth_tx #(
        .BOARD_MAC_ADDR(FPGA_MAC),
        .BOARD_IP_ADDR (FPGA_IP)
    ) u_arp_eth_tx (
        .clk         (gmii_rxc),
        .rst         (rst),
        .fil_data_vld(arp_fil_data_vld),
        .fil_data    (arp_fil_data),
        .status      (arp_status),
        .po_data_vld (gmii_tx_dv_arp),
        .po_data     (gmii_td_arp)
    );

    icmp_eth_tx #(
        .BOARD_MAC_ADDR(FPGA_MAC),
        .BOARD_IP_ADDR (FPGA_IP)
    ) u_icmp_eth_tx (
        .clk         (gmii_rxc),
        .rst         (rst),
        .status      (icmp_status),
        .fil_data_vld(icmp_fil_data_vld),
        .fil_data    (icmp_fil_data),
        .po_data_vld (gmii_tx_dv_icmp),
        .po_data     (gmii_td_icmp)
    );

`ifdef VERILATOR
    assign rx_fifo8_data   = rx_udp_data;
    assign rx_fifo8_valid  = rx_udp_vld;
    assign rx_fifo8_last   = rx_udp_last;
    assign rx_fifo_wr_ready = rx_fifo8_ready;
`else
    axis_async_fifo #(
        .DATA_WIDTH(8),
        .DEPTH(4096)
    ) u_rx_axis_fifo (
        .rst      (rst),
        .s_clk    (gmii_rxc),
        .s_tdata  (rx_udp_data),
        .s_tvalid (rx_udp_vld),
        .s_tlast  (rx_udp_last),
        .s_tready (rx_fifo_wr_ready),
        .m_clk    (clk),
        .m_tdata  (rx_fifo8_data),
        .m_tvalid (rx_fifo8_valid),
        .m_tlast  (rx_fifo8_last),
        .m_tready (rx_fifo8_ready)
    );
`endif

    axis8_to_axis32 u_axis8_to_axis32 (
        .clk         (clk),
        .rst         (rst),
        .s_axis_tdata(rx_fifo8_data),
        .s_axis_tvalid(rx_fifo8_valid),
        .s_axis_tready(rx_fifo8_ready),
        .s_axis_tlast(rx_fifo8_last),
        .m_axis_tdata(rx_axis_tdata_i),
        .m_axis_tkeep(rx_axis_tkeep_i),
        .m_axis_tvalid(rx_axis_tvalid_i),
        .m_axis_tready(rx_axis_tready),
        .m_axis_tlast(rx_axis_tlast_i)
    );

    assign rx_axis_tdata  = rx_axis_tdata_i;
    assign rx_axis_tkeep  = rx_axis_tkeep_i;
    assign rx_axis_tvalid = rx_axis_tvalid_i;
    assign rx_axis_tlast  = rx_axis_tlast_i;

    // TX: AXIS32拆包 -> 异步FIFO -> UDP发送引擎
    axis32_to_axis8 u_axis32_to_axis8 (
        .clk         (clk),
        .rst         (rst),
        .s_axis_tdata(tx_axis_tdata),
        .s_axis_tkeep(tx_axis_tkeep),
        .s_axis_tvalid(tx_axis_tvalid),
        .s_axis_tready(tx_axis_tready),
        .s_axis_tlast(tx_axis_tlast),
        .m_axis_tdata(tx_axis8_data),
        .m_axis_tvalid(tx_axis8_valid),
        .m_axis_tready(tx_axis8_ready),
        .m_axis_tlast(tx_axis8_last)
    );

    axis_async_fifo #(
        .DATA_WIDTH(8),
        .DEPTH(4096)
    ) u_tx_axis_fifo (
        .rst      (rst),
        .s_clk    (clk),
        .s_tdata  (tx_axis8_data),
        .s_tvalid (tx_axis8_valid),
        .s_tlast  (tx_axis8_last),
        .s_tready (tx_axis8_ready),
        .m_clk    (gmii_rxc),
        .m_tdata  (tx_fifo8_data),
        .m_tvalid (tx_fifo8_valid),
        .m_tlast  (tx_fifo8_last),
        .m_tready (tx_fifo8_ready)
    );

    udp_axis_tx_engine #(
        .FPGA_MAC (FPGA_MAC),
        .FPGA_IP  (FPGA_IP),
        .FPGA_PORT(FPGA_PORT),
        .PC_MAC   (PC_MAC),
        .PC_IP    (PC_IP),
        .PC_PORT  (PC_PORT)
    ) u_udp_axis_tx_engine (
        .clk         (gmii_rxc),
        .rst         (rst),
        .s_axis_tdata(tx_fifo8_data),
        .s_axis_tvalid(tx_fifo8_valid),
        .s_axis_tready(tx_fifo8_ready),
        .s_axis_tlast(tx_fifo8_last),
        .gmii_txc    (gmii_txc_udp_axis),
        .gmii_tx_dv  (gmii_tx_dv_udp_axis),
        .gmii_td     (gmii_td_udp_axis),
        .busy        (udp_tx_busy)
    );

    // 共享TX仲裁，代替各top中重复case仲裁代码
    eth_tx_arbiter u_eth_tx_arbiter (
        .sel0_txc   (gmii_txc_arp),
        .sel0_tvalid(gmii_tx_dv_arp),
        .sel0_tdata (gmii_td_arp),
        .sel1_txc   (gmii_txc_icmp),
        .sel1_tvalid(gmii_tx_dv_icmp),
        .sel1_tdata (gmii_td_icmp),
        .sel2_txc   (gmii_txc_udp_axis),
        .sel2_tvalid(gmii_tx_dv_udp_axis),
        .sel2_tdata (gmii_td_udp_axis),
        .m_txc      (gmii_txc_sel),
        .m_tvalid   (gmii_tx_dv_sel),
        .m_tdata    (gmii_td_sel)
    );

`ifdef VERILATOR
    assign rgmii_tx_clk = gmii_txc_sel;
    assign rgmii_txd    = gmii_txc_sel ? gmii_td_sel[3:0] : gmii_td_sel[7:4];
    assign rgmii_tx_ctl = gmii_tx_dv_sel;
`else
    gmii_to_rgmii u_gmii_to_rgmii (
        .rst          (rst),
        .gmii_txc     (gmii_txc_sel),
        .gmii_tx_dv   (gmii_tx_dv_sel),
        .gmii_tx_err  (1'b0),
        .gmii_td      (gmii_td_sel),
        .rgmii_txc    (rgmii_tx_clk),
        .rgmii_tx_ctl (rgmii_tx_ctl),
        .rgmii_td     (rgmii_txd)
    );
`endif

    // 简单链路活跃指示
    genvar i;
    generate
        for (i = 0; i < 4; i = i + 1) begin
    always @(posedge gmii_rxc or negedge rst_n) begin
        if (!rst_n) begin
                    link_cnt[i] <= 24'd0;
                end else if (link_log_r[i]) begin
                    link_cnt[i] <= 24'hFF_FFFF;
                end else if (link_cnt[i] != 24'd0) begin
                    link_cnt[i] <= link_cnt[i] - 1'b1;
        end
            end
        end
    endgenerate

    always @(*) begin
        case (link_log_page)
            3'd0: link_log_r = {gmii_rx_dv, gmii_tx_dv_icmp, gmii_tx_dv_arp, gmii_tx_dv_udp_axis};
            3'd1: link_log_r = {gmii_rx_dv, arp_fil_data_vld, icmp_fil_data_vld, rx_udp_vld};
            3'd2: link_log_r = {gmii_tx_dv_sel, gmii_tx_dv_arp, gmii_tx_dv_icmp, gmii_tx_dv_udp_axis};
            3'd3: link_log_r = {tx_axis_tvalid, tx_axis_tready, tx_fifo8_valid, tx_fifo8_ready};
            3'd4: link_log_r = {rx_axis_tvalid_i, rx_axis_tready, rx_fifo8_valid, rx_fifo8_ready};
            3'd5: link_log_r = {tx_axis8_valid, tx_axis8_ready, tx_axis8_last, udp_tx_busy};
            // 3'd6: link_log_r = {gmii_tx_dv_udp_axis, tx_fifo8_last, tx_fifo8_valid, udp_tx_busy};
            default: link_log_r = 4'b0000;
        endcase
    end

    assign link_log  = {link_cnt[3] != 24'd0, link_cnt[2] != 24'd0, link_cnt[1] != 24'd0, link_cnt[0] != 24'd0};

endmodule
