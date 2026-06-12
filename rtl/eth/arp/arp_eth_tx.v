//# ----------------------------------------------------------------------------
//#  模块名称: arp_eth_tx
//#  功能描述: ARP发送顶层模块
//#           将ARP应答帧数据计算模块和CRC32附加模块连接在一起。
//#           先由arp_eth_cal_data模块构造ARP应答帧数据(不含CRC)，
//#           再由eth_tx_crc模块计算并附加CRC32校验码，输出完整的以太网帧。
//# ----------------------------------------------------------------------------
module arp_eth_tx   #(
            parameter BOARD_MAC_ADDR = 48'h00_11_22_33_44_55 ,       // FPGA开发板MAC地址
            parameter BOARD_IP_ADDR = {8'd192, 8'd168, 8'd0, 8'd5}  // FPGA开发板IP地址
     )
      (
        input         clk           , // 系统时钟
        input         rst           , // 复位信号，高电平有效
        input         fil_data_vld  , // 输入滤波数据有效信号
        input  [7:0]  fil_data      , // 输入滤波数据
        input [96:0]  status        , // 接收状态信息: {err_flag, pkg_len, pc_mac_addr, pc_ip_addr}
        output        po_data_vld   , // 输出带CRC的ARP应答帧数据有效信号
        output [7:0]  po_data         // 输出带CRC的ARP应答帧数据
    );
wire         po_data_vld0 ; // ARP应答帧数据有效(不含CRC)
wire  [7:0]  po_data0     ; // ARP应答帧数据(不含CRC)

// ARP应答帧数据计算模块: 构造ARP应答帧(前导码+帧头+ARP数据，不含CRC)
arp_eth_cal_data  #(
            .BOARD_MAC_ADDR(BOARD_MAC_ADDR),  // FPGA开发板MAC地址
            .BOARD_IP_ADDR(BOARD_IP_ADDR)     // FPGA开发板IP地址
     )arp_eth_cal_data0(
        .clk            (clk           ), // 系统时钟
        .rst            (rst           ), // 复位信号
        .fil_data_vld   (fil_data_vld  ), // 输入滤波数据有效
        .fil_data       (fil_data      ), // 输入滤波数据
        .status         (status        ), // 接收状态信息
        .po_data_vld    (po_data_vld0  ), // 输出ARP帧数据有效(不含CRC)
        .po_data        (po_data0      )  // 输出ARP帧数据(不含CRC)
    );

// CRC32附加模块: 计算并附加CRC32校验码到帧末尾
eth_tx_crc  eth_tx_crc0(
         .clk           (clk         ), // 系统时钟
         .rst           (rst         ), // 复位信号
         .pi_data_vld   (po_data_vld0 ), // 输入数据有效(不含CRC)
         .pi_data       (po_data0     ), // 输入数据(不含CRC)
         .po_data_vld   (po_data_vld ), // 输出带CRC的帧数据有效
         .po_data       (po_data     )  // 输出带CRC的帧数据
    );
endmodule
