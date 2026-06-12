//# ----------------------------------------------------------------------------
//#  模块名称: icmp_eth_tx
//#  功能描述: ICMP发送顶层模块
//#           将ICMP帧生成模块、校验和计算模块和CRC附加模块级联:
//#           1. icmp_eth_tx_gen_icmp_frame: 生成ICMP回显应答帧(以太网头+IP头+ICMP头)
//#           2. icmp_eth_tx_cal_check_sum: 计算IP首部和ICMP校验和并替换
//#           3. eth_tx_crc: 计算并附加CRC32校验码
//# ----------------------------------------------------------------------------
module icmp_eth_tx  #(
    parameter BOARD_MAC_ADDR  =  48'h00_11_22_33_44_55,     // FPGA开发板MAC地址
    parameter BOARD_IP_ADDR   = {8'd192,8'd168,8'd0,8'd4}  // FPGA开发板IP地址
)
(
     input         clk         , // 系统时钟
     input         rst         , // 复位信号，高电平有效
     input  [112:0] status      , // ICMP状态信息: {err_flag, frame_len, ip_len, pc_mac_addr, pc_ip_addr}
     input         fil_data_vld, // 输入滤波数据有效
     input  [7:0]  fil_data    , // 输入滤波数据
     output        po_data_vld , // 输出带CRC的ICMP应答帧数据有效
     output [7:0]  po_data       // 输出带CRC的ICMP应答帧数据
    );

wire         po_data_vld0 ; // ICMP帧数据有效(不含校验和和CRC)
wire [7:0]   po_data0     ; // ICMP帧数据(不含校验和和CRC)
wire         po_data_vld1 ; // 带校验和的ICMP帧数据有效(不含CRC)
wire [7:0]   po_data1     ; // 带校验和的ICMP帧数据(不含CRC)

// ICMP帧生成模块: 构造以太网头+IP头+ICMP回显应答帧
icmp_eth_tx_gen_icmp_frame #(
    .BOARD_MAC_ADDR  (BOARD_MAC_ADDR ),  //板子的mac可以由我们指定，而点电脑的以太网卡的MAC地址是确定的
    .BOARD_IP_ADDR   (BOARD_IP_ADDR  )
) icmp_eth_tx_gen_icmp_frame
(
        .clk         (clk         ),
        .rst         (rst         ),
        .status      (status      ),
        .fil_data_vld(fil_data_vld),
        .fil_data    (fil_data    ),
        .po_data_vld (po_data_vld0 ),
        .po_data     (po_data0     )
    );
// 校验和计算模块: 缓存帧数据，计算IP首部和ICMP校验和后替换并回放
icmp_eth_tx_cal_check_sum  icmp_eth_tx_cal_check_sum(
        .clk        (clk   ),
        .rst        (rst   ),
        .status     (status),
        .pi_data_vld(po_data_vld0),
        .pi_data    (po_data0),
        .po_data_vld(po_data_vld1),
        .po_data    (po_data1    )
    );
// CRC32附加模块: 计算并附加CRC32校验码
eth_tx_crc  icmp_eth_tx_crc(
         .clk        (clk    ),
         .rst        (rst    ),
         .pi_data_vld(po_data_vld1),
         .pi_data    (po_data1    ),
         .po_data_vld(po_data_vld),
         .po_data    (po_data)
    );
endmodule
