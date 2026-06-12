//# ----------------------------------------------------------------------------
//#  模块名称: rgmii_to_gmii
//#  功能描述: RGMII转GMII接口模块
//#           将RGMII(Reduced Gigabit Media Independent Interface)接口转换为
//#           GMII(Gigabit Media Independent Interface)接口。
//#           RGMII在时钟上升沿和下降沿都传输数据(DDR模式)，4位数据线等效8位;
//#           GMII仅在时钟上升沿传输数据(SDR模式)，8位数据线。
//#           转换方法:
//#           - 使用IDELAYE2原语对RGMII输入信号进行延时对齐
//#           - 使用IDDR原语将DDR数据转换为SDR数据(上升沿数据+下降沿数据)
//#           - 控制信号RX_CTL的下降沿数据为RX_DV XOR RX_ERR
//# ----------------------------------------------------------------------------
module rgmii_to_gmii(
    input               idelay_clk  , // IDELAYCTRL参考时钟(200MHz)
    input               rst         , // 复位信号
    // RGMII接收接口(DDR模式，上升沿+下降沿各4位数据)
    input               rgmii_rxc   , // RGMII接收时钟
    input               rgmii_rx_ctl, // RGMII接收控制信号(DDR)
    input       [3:0]   rgmii_rd    , // RGMII接收数据(DDR，4位)
    // GMII接收接口(SDR模式，仅上升沿8位数据)
    output              gmii_rxc    , // GMII接收时钟
    output              gmii_rx_dv  , // GMII接收数据有效
    output              gmii_rx_err , // GMII接收错误标志
    output      [7:0]   gmii_rd      // GMII接收数据(8位)
    );

// 延时后的RGMII信号
wire           rgmii_rx_ctl_d; // 延时后的RGMII控制信号
wire   [3:0]   rgmii_rd_d    ; // 延时后的RGMII数据信号
wire           gmii_rx_xor   ; // RX_DV XOR RX_ERR (从控制信号下降沿提取)

// GMII接收时钟直接使用RGMII接收时钟
assign gmii_rxc = rgmii_rxc;
// GMII错误标志 = 数据有效 XOR (控制信号下降沿数据)
// 控制信号下降沿数据为RX_DV XOR RX_ERR，因此: ERR = DV XOR (DV XOR ERR) = ERR
assign gmii_rx_err=gmii_rx_dv^gmii_rx_xor;

// IDELAYCTRL: IDELAYE2的参考控制器，必须在使用IDELAYE2时实例化
// 提供延时校准参考时钟，确保IDELAYE2延时精度
(* IODELAY_GROUP = "rgmii_rx_delay" *) 
IDELAYCTRL  IDELAYCTRL_inst (
    .RDY(),                      // 延时校准就绪输出(未使用)
    .REFCLK(idelay_clk),         // 参考时钟输入(200MHz)
    .RST(1'b0)                   // 复位(未使用)
);

// RGMII_RX_CTL输入延时: 使用IDELAYE2对控制信号进行固定延时
// 延时值=16个tap(约2.4ns@200MHz参考时钟)，用于对齐数据与时钟的采样窗口
(* IODELAY_GROUP = "rgmii_rx_delay" *) 
IDELAYE2 #(
      .CINVCTRL_SEL("FALSE"),          // 禁用动态时钟反转
      .DELAY_SRC("IDATAIN"),           // 延时源为IO缓冲区输入
      .HIGH_PERFORMANCE_MODE("FALSE"), // 低功耗模式
      .IDELAY_TYPE("FIXED"),           // 固定延时模式
      .IDELAY_VALUE(16),               // 延时tap值(0-31)
      .PIPE_SEL("FALSE"),              // 禁用流水线模式
      .REFCLK_FREQUENCY(200.0),        // IDELAYCTRL参考时钟频率(MHz)
      .SIGNAL_PATTERN("CLOCK")         // 输入信号模式为时钟
   )
IDELAYE2_inst (
              .CNTVALUEOUT     (),                  // 当前延时值输出(未使用)
              .DATAOUT         (rgmii_rx_ctl_d),    // 延时后的数据输出
              .C               (1'b0),              // 时钟输入(固定模式不需要)
              .CE              (1'b0),              // 增减使能(固定模式不需要)
              .CINVCTRL        (1'b0),              // 动态时钟反转(未使用)
              .CNTVALUEIN      (5'b0),              // 加载延时值输入(未使用)
              .DATAIN          (1'b0),              // 内部延时数据输入(未使用)
              .IDATAIN         (rgmii_rx_ctl),      // IO缓冲区数据输入
              .INC             (1'b0),              // 增减方向(未使用)
              .LD              (1'b0),              // 加载使能(未使用)
              .LDPIPEEN        (1'b0),              // 流水线使能(未使用)
              .REGRST          (1'b0)               // 延时复位(未使用)
   );

// RGMII_RX_CTL DDR转SDR: 使用IDDR将控制信号的双沿数据分离
// Q1 = 上升沿数据 = RX_DV(数据有效)
// Q2 = 下降沿数据 = RX_DV XOR RX_ERR
IDDR #(
    .DDR_CLK_EDGE("SAME_EDGE_PIPELINED"), // 同边流水线模式，Q1/Q2在同一时钟沿输出
    .INIT_Q1(1'b0), // Q1初始值
    .INIT_Q2(1'b0), // Q2初始值
    .SRTYPE("SYNC") // 同步复位
    ) IDDR_inst0 (
    .Q1(gmii_rx_dv),         // 上升沿输出: 数据有效信号
    .Q2(gmii_rx_xor),        // 下降沿输出: DV XOR ERR
    .C(rgmii_rxc),           // DDR时钟
    .CE(1'b1),               // 时钟使能
    .D(rgmii_rx_ctl_d),      // 延时后的DDR输入
    .R(1'b0),                // 复位
    .S(rst)                  // 置位(同步复位)
    );

// RGMII_RD[3:0]输入延时与DDR转SDR: 对4位数据线逐一处理
generate
    genvar i;
 for(i=0;i<4;i=i+1'b1)begin

// RGMII_RD[i]输入延时: 与控制信号相同的延时配置
(* IODELAY_GROUP = "rgmii_rx_delay" *) 
IDELAYE2 #(
      .CINVCTRL_SEL("FALSE"),          // 禁用动态时钟反转
      .DELAY_SRC("IDATAIN"),           // 延时源为IO缓冲区输入
      .HIGH_PERFORMANCE_MODE("FALSE"), // 低功耗模式
      .IDELAY_TYPE("FIXED"),           // 固定延时模式
      .IDELAY_VALUE(16),               // 延时tap值(0-31)
      .PIPE_SEL("FALSE"),              // 禁用流水线模式
      .REFCLK_FREQUENCY(200.0),        // IDELAYCTRL参考时钟频率(MHz)
      .SIGNAL_PATTERN("CLOCK")         // 输入信号模式为时钟
   )
IDELAYE2_inst (
              .CNTVALUEOUT     (),                  // 当前延时值输出(未使用)
              .DATAOUT         (rgmii_rd_d[i]),     // 延时后的数据输出
              .C               (1'b0),              // 时钟输入(固定模式不需要)
              .CE              (1'b0),              // 增减使能(固定模式不需要)
              .CINVCTRL        (1'b0),              // 动态时钟反转(未使用)
              .CNTVALUEIN      (5'b0),              // 加载延时值输入(未使用)
              .DATAIN          (1'b0),              // 内部延时数据输入(未使用)
              .IDATAIN         (rgmii_rd[i]),       // IO缓冲区数据输入
              .INC             (1'b0),              // 增减方向(未使用)
              .LD              (1'b0),              // 加载使能(未使用)
              .LDPIPEEN        (1'b0),              // 流水线使能(未使用)
              .REGRST          (1'b0)               // 延时复位(未使用)
   );

// RGMII_RD[i] DDR转SDR: 将4位DDR数据转换为8位SDR数据
// Q1 = 上升沿数据 = gmii_rd[i]   (低4位)
// Q2 = 下降沿数据 = gmii_rd[i+4] (高4位)
  IDDR #(
    .DDR_CLK_EDGE("SAME_EDGE_PIPELINED"), // 同边流水线模式
    .INIT_Q1(1'b0), // Q1初始值
    .INIT_Q2(1'b0), // Q2初始值
    .SRTYPE("SYNC") // 同步复位
    ) IDDR_inst0 (
    .Q1(gmii_rd[i]),       // 上升沿输出: 低4位数据
    .Q2(gmii_rd[i+4]),     // 下降沿输出: 高4位数据
    .C(rgmii_rxc),         // DDR时钟
    .CE(1'b1),             // 时钟使能
    .D(rgmii_rd_d[i]),     // 延时后的DDR输入
    .R(1'b0),              // 复位
    .S(rst)                // 置位(同步复位)
    );
 end
endgenerate
endmodule
