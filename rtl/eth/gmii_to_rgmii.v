//# ----------------------------------------------------------------------------
//#  模块名称: gmii_to_rgmii
//#  功能描述: GMII转RGMII接口模块
//#           将FPGA内部的GMII接口(8位数据，单沿传输)转换为PHY芯片的
//#           RGMII接口(4位数据，双沿传输)。使用Xilinx ODDR原语实现
//#           双沿输出，将8位数据拆分为高4位和低4位分别在时钟上升沿
//#           和下降沿输出。发送控制信号同样使用ODDR原语。
//# ----------------------------------------------------------------------------
module gmii_to_rgmii(
    input                rst         , // 复位信号，高电平有效
    // GMII接口
    input                gmii_txc    , // GMII发送时钟
    input                gmii_tx_dv  , // GMII发送数据有效
    input                gmii_tx_err , // GMII发送错误标志
    input       [7:0]    gmii_td     , // GMII发送数据
    // RGMII接口
    output               rgmii_txc   , // RGMII发送时钟
    output               rgmii_tx_ctl, // RGMII发送控制信号
    output       [3:0]   rgmii_td      // RGMII发送数据
    );
    assign rgmii_txc=gmii_txc; // 发送时钟直连
// RGMII发送控制信号: 使用ODDR在时钟上升沿输出tx_dv，下降沿输出tx_err^tx_dv
    ODDR #(
    .DDR_CLK_EDGE("SAME_EDGE"), // "OPPOSITE_EDGE" or "SAME_EDGE"
    .INIT(1'b0), // Initial value of Q: 1'b0 or 1'b1
    .SRTYPE("SYNC") // Set/Reset type: "SYNC" or "ASYNC"
    ) ODDR_inst0(
    .Q(rgmii_tx_ctl), // 1-bit DDR output
    .C(rgmii_txc), // 1-bit clock input
    .CE(1'b1), // 1-bit clock enable input
    .D1(gmii_tx_dv), // 1-bit data input (positive edge)
    .D2(gmii_tx_err^gmii_tx_dv), // 1-bit data input (negative edge)
    .R(1'b0), // 1-bit reset
    .S(rst) // 1-bit set
    );
// RGMII发送数据: 使用ODDR将8位数据拆分为4位双沿输出
// 上升沿输出低4位(gmii_td[i])，下降沿输出高4位(gmii_td[i+4])
generate
    genvar i;
    for (i = 0;i<4 ; i=i+1) begin
       ODDR #(
    .DDR_CLK_EDGE("SAME_EDGE"), // "OPPOSITE_EDGE" or "SAME_EDGE"
    .INIT(1'b0), // Initial value of Q: 1'b0 or 1'b1
    .SRTYPE("SYNC") // Set/Reset type: "SYNC" or "ASYNC"
    ) ODDR_inst1(
    .Q(rgmii_td[i]), // 1-bit DDR output
    .C(rgmii_txc), // 1-bit clock input
    .CE(1'b1), // 1-bit clock enable input
    .D1(gmii_td[i]), // 1-bit data input (positive edge)
    .D2(gmii_td[i+4]), // 1-bit data input (negative edge)
    .R(1'b0), // 1-bit reset
    .S(rst) // 1-bit set
    ); 
        
    end
endgenerate
endmodule
