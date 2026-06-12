// ============================================================================
// 模块名称: sparse_matmul_axi4_top
// 功能描述: AXI4 全接口的稀疏矩阵乘法加速器顶层模块
//           支持 AXI4 突发读写 (Burst)，使用双缓冲 BRAM (乒乓操作) 存储矩阵 A/B/C 数据，
//           计算时一个 BRAM 集用于回放数据，另一个可同时被主机写入新数据。
//           支持 LIF (Leaky Integrate-and-Fire) 神经元参数配置，可启用神经元模型计算。
//           内部包含数据回放状态机 (R_IDLE/R_FEED/R_WAIT)，逐列将矩阵数据从 BRAM 读出
//           送入 sparse_matmul_tiled_dual 计算核心。计算结果通过 BRAM 端口读取。
//           支持中断输出，计算完成时触发 IRQ。
// 接口类型: AXI4 从接口 (32位数据, 16位地址, 支持突发读写)
// 地址空间:
//   0x0xxx: CSR 寄存器区域 (控制/状态/配置/LIF参数)
//   0x1xxx: 矩阵 A BRAM 区域
//   0x2xxx: 矩阵 B BRAM 区域
//   0x3xxx: 矩阵 C BRAM 区域
//   0x4xxx+: 结果 R BRAM 区域
// ============================================================================
module sparse_matmul_axi4_top #(
    parameter BIG_N            = 64,   // 矩阵 A 的行数
    parameter BIG_D            = 64,   // 矩阵 A 的列数 / 矩阵 B/C 的行列数
    parameter UNIT_N           = 8,    // 计算单元行方向分块大小
    parameter UNIT_D           = 8,    // 计算单元列方向分块大小
    parameter K_DATA_WIDTH     = $clog2((UNIT_D > UNIT_N) ? UNIT_D : UNIT_N) + 1,  // 乘法器输入位宽 (自动推导)
    parameter R_DATA_WIDTH     = K_DATA_WIDTH + 3,  // 乘法器输出/累加结果位宽
    parameter NUM_UNITS        = 2,    // 并行计算单元数量
    parameter AXI_ID_WIDTH     = 2,    // AXI ID 位宽
    parameter AXI_DATA_WIDTH   = 32,   // AXI 数据总线位宽
    parameter AXI_ADDR_WIDTH   = 16    // AXI 地址总线位宽
) (
    input  wire                                s_axi_aclk,       // AXI 时钟
    input  wire                                s_axi_aresetn,    // AXI 复位 (低有效)
    // ---- AXI 写地址通道 ----
    input  wire [AXI_ID_WIDTH-1:0]             s_axi_awid,       // 写地址 ID
    input  wire [AXI_ADDR_WIDTH-1:0]           s_axi_awaddr,     // 写地址
    input  wire [7:0]                          s_axi_awlen,      // 写突发长度
    input  wire [2:0]                          s_axi_awsize,     // 写突发大小
    input  wire [1:0]                          s_axi_awburst,    // 写突发类型
    input  wire                                s_axi_awvalid,    // 写地址有效
    output wire                                s_axi_awready,    // 写地址就绪
    // ---- AXI 写数据通道 ----
    input  wire [AXI_DATA_WIDTH-1:0]           s_axi_wdata,      // 写数据
    input  wire [AXI_DATA_WIDTH/8-1:0]         s_axi_wstrb,      // 写字节使能
    input  wire                                s_axi_wlast,      // 写突发最后一拍
    input  wire                                s_axi_wvalid,     // 写数据有效
    output wire                                s_axi_wready,     // 写数据就绪
    // ---- AXI 写响应通道 ----
    output wire [AXI_ID_WIDTH-1:0]             s_axi_bid,        // 写响应 ID
    output wire [1:0]                          s_axi_bresp,      // 写响应
    output wire                                s_axi_bvalid,     // 写响应有效
    input  wire                                s_axi_bready,     // 写响应就绪
    // ---- AXI 读地址通道 ----
    input  wire [AXI_ID_WIDTH-1:0]             s_axi_arid,       // 读地址 ID
    input  wire [AXI_ADDR_WIDTH-1:0]           s_axi_araddr,     // 读地址
    input  wire [7:0]                          s_axi_arlen,      // 读突发长度
    input  wire [2:0]                          s_axi_arsize,     // 读突发大小
    input  wire [1:0]                          s_axi_arburst,    // 读突发类型
    input  wire                                s_axi_arvalid,    // 读地址有效
    output wire                                s_axi_arready,    // 读地址就绪
    // ---- AXI 读数据通道 ----
    output wire [AXI_ID_WIDTH-1:0]             s_axi_rid,        // 读数据 ID
    output wire [AXI_DATA_WIDTH-1:0]           s_axi_rdata,      // 读数据
    output wire [1:0]                          s_axi_rresp,      // 读响应
    output wire                                s_axi_rlast,      // 读突发最后一拍
    output wire                                s_axi_rvalid,     // 读数据有效
    input  wire                                s_axi_rready,     // 读数据就绪
    output wire [2:0]                          snn_state,        // SNN 计算核心状态输出
    output wire                                irq               // 中断请求输出
);

    // ---- 命令字定义 (写入命令寄存器 0x08 触发) ----
    localparam CMD_START     = 8'h01;  // 启动计算
    localparam CMD_STOP      = 8'h02;  // 停止计算
    localparam CMD_RESET     = 8'h03;  // 复位状态机及参数
    localparam CMD_CLEAR_IRQ = 8'h04;  // 清除中断标志

    // ---- 状态寄存器位定义 (独热码) ----
    localparam STAT_IDLE    = 5'b00001;  // 空闲状态
    localparam STAT_RUNNING = 5'b00100;  // 运行中
    localparam STAT_DONE    = 5'b10000;  // 计算完成

    // ---- 数据回放状态机状态定义 ----
    localparam R_IDLE  = 2'd0;  // 空闲，等待启动命令
    localparam R_FEED  = 2'd1;  // 逐列从 BRAM 读取矩阵数据送入计算核心
    localparam R_WAIT  = 2'd2;  // 等待计算核心完成

    // ---- BRAM 分块与计数器参数 ----
    localparam NUM_BLK = BIG_D / UNIT_D;  // 矩阵列方向分块数
    localparam REPLAY_CNT_W = (BIG_D <= 1) ? 1 : $clog2(BIG_D + 1);  // 回放计数器位宽

    // ---- CSR 寄存器 ----
    reg [AXI_DATA_WIDTH-1:0] ctrl_reg;       // 控制寄存器: bit[3]=IRQ使能, bit[7:0]=命令字
    reg [4:0]                status_reg;      // 状态寄存器 (独热码)
    reg [AXI_DATA_WIDTH-1:0] cfg_reg;         // 配置寄存器: 高16位=N, 低16位=D
    reg [15:0]               lif_tau_m_reg;   // LIF 神经元膜时间常数
    reg [15:0]               lif_v_th_reg;    // LIF 神经元阈值电压
    reg [15:0]               lif_v_reset_reg; // LIF 神经元复位电压
    reg [7:0]                lif_t_steps_reg; // LIF 神经元时间步数
    reg                      lif_en_reg;      // LIF 神经元使能
    reg [1:0]                irq_stat_reg;    // 中断状态: bit[0]=完成中断, bit[1]=错误中断
    reg                      pp_sel;          // 乒乓选择: 选择当前写入的 BRAM 集 (0=集0, 1=集1)
    reg                      active_set;      // 活跃集: 当前正在被计算核心读取的 BRAM 集

    wire       ctrl_irq_en = ctrl_reg[3];  // 中断使能信号

    // ---- 数据回放状态机寄存器 ----
    reg [1:0]  replay_state;   // 回放状态机当前状态
    reg [REPLAY_CNT_W-1:0] replay_cnt;   // BRAM 读取地址计数器 (延迟1拍对应数据输出)
    reg [REPLAY_CNT_W-1:0] feed_cnt;     // 有效数据送入计数器 (BRAM 输出延迟1拍后开始计数)
    reg        done_flag;      // 计算完成标志
    reg        comp_done_sticky;  // 计算完成粘滞标志 (一旦置位保持到复位)
    reg        result_ready;   // 结果就绪标志 (计算完成后置位，读取/清中断后清除)

    reg [15:0] wait_cnt;       // 等待计数器 (调试用，记录 R_WAIT 状态持续时钟数)

    // ---- BRAM B端口 (回放端) 读地址 ----
    wire [5:0] a_bram_rdb_addr = replay_cnt[5:0];  // 矩阵A BRAM回放读地址
    wire [5:0] b_bram_rdb_addr = replay_cnt[5:0];  // 矩阵B BRAM回放读地址
    wire [5:0] c_bram_rdb_addr = replay_cnt[5:0];  // 矩阵C BRAM回放读地址

    // ---- 矩阵A BRAM B端口输出 (乒乓选择) ----
    // 每个矩阵由2个32位宽BRAM拼接 (bank0 + bank1 = 64位 = BIG_N)
    // 每个BRAM有双集 (s0/s1) 实现乒乓操作
    wire [31:0] a_bram_dob_0_s0, a_bram_dob_1_s0;  // 集0 的 bank0/bank1 输出
    wire [31:0] a_bram_dob_0_s1, a_bram_dob_1_s1;  // 集1 的 bank0/bank1 输出
    wire [31:0] a_bram_dob_0 = active_set ? a_bram_dob_0_s1 : a_bram_dob_0_s0;  // 根据活跃集选择bank0
    wire [31:0] a_bram_dob_1 = active_set ? a_bram_dob_1_s1 : a_bram_dob_1_s0;  // 根据活跃集选择bank1
    wire [BIG_N-1:0] a_bram_dob = {a_bram_dob_1, a_bram_dob_0};  // 拼接为完整列数据

    // ---- 矩阵B BRAM B端口输出 (乒乓选择) ----
    wire [31:0] b_bram_dob_0_s0, b_bram_dob_1_s0;
    wire [31:0] b_bram_dob_0_s1, b_bram_dob_1_s1;
    wire [31:0] b_bram_dob_0 = active_set ? b_bram_dob_0_s1 : b_bram_dob_0_s0;
    wire [31:0] b_bram_dob_1 = active_set ? b_bram_dob_1_s1 : b_bram_dob_1_s0;
    wire [BIG_D-1:0] b_bram_dob = {b_bram_dob_1, b_bram_dob_0};

    // ---- 矩阵C BRAM B端口输出 (乒乓选择) ----
    wire [31:0] c_bram_dob_0_s0, c_bram_dob_1_s0;
    wire [31:0] c_bram_dob_0_s1, c_bram_dob_1_s1;
    wire [31:0] c_bram_dob_0 = active_set ? c_bram_dob_0_s1 : c_bram_dob_0_s0;
    wire [31:0] c_bram_dob_1 = active_set ? c_bram_dob_1_s1 : c_bram_dob_1_s0;
    wire [BIG_D-1:0] c_bram_dob = {c_bram_dob_1, c_bram_dob_0};

    // ---- 回放数据有效信号 (BRAM有1拍延迟，replay_cnt>=1时数据才有效) ----
    wire replay_data_valid = (replay_state == R_FEED) && (replay_cnt >= 1);

    // ---- 计算核心数据通路 ----
    wire comp_start_w = replay_data_valid && (feed_cnt == 0);  // 首个有效数据时启动计算
    wire [BIG_N-1:0] comp_a_col = replay_data_valid ? a_bram_dob[BIG_N-1:0] : {BIG_N{1'b0}};  // 当前A列
    wire [BIG_D-1:0] comp_b_col = replay_data_valid ? b_bram_dob[BIG_D-1:0] : {BIG_D{1'b0}};  // 当前B列
    wire [BIG_D-1:0] comp_c_col = replay_data_valid ? c_bram_dob[BIG_D-1:0] : {BIG_D{1'b0}};  // 当前C列

    // ---- 计算核心输出信号 ----
    wire [31:0]                          comp_r_axi_data;  // 结果BRAM读取数据
    wire                                 comp_done;        // 计算完成信号
    wire [BIG_D-1:0]                     comp_col_valid;   // 列有效标志
    wire [BIG_D-1:0]                     comp_valid_cnt;   // 有效计数
    wire [NUM_BLK-1:0]                     comp_blk_valid;  // 块有效标志

    wire soft_reset = (ctrl_reg[7:0] == CMD_STOP) || (ctrl_reg[7:0] == CMD_RESET);  // 软复位
    wire comp_rst_n = s_axi_aresetn && !soft_reset;  // 计算核心复位 (低有效)

    // ---- 稀疏矩阵乘法计算核心实例化 (带 LIF 神经元支持) ----
    sparse_matmul_tiled_dual #(
        .BIG_N(BIG_N),
        .BIG_D(BIG_D),
        .UNIT_N(UNIT_N),
        .UNIT_D(UNIT_D),
        .K_DATA_WIDTH(K_DATA_WIDTH),
        .R_DATA_WIDTH(R_DATA_WIDTH),
        .NUM_UNITS(NUM_UNITS)
    ) u_compute (
        .clk            (s_axi_aclk),
        .rst_n          (comp_rst_n),
        .start          (comp_start_w),
        .a_col          (comp_a_col),
        .b_col          (comp_b_col),
        .c_col          (comp_c_col),
        .lif_en         (lif_en_reg),       // LIF 神经元使能
        .lif_tau_m      (lif_tau_m_reg),    // LIF 膜时间常数
        .lif_v_th       (lif_v_th_reg),     // LIF 阈值电压
        .lif_v_reset    (lif_v_reset_reg),  // LIF 复位电压
        .lif_t_steps    (lif_t_steps_reg),  // LIF 时间步数
        .r_axi_rd_en    (r_bram_rda_en),    // 结果BRAM A端口读使能
        .r_axi_rd_addr  (r_bram_rda_addr),  // 结果BRAM A端口读地址
        .r_axi_rd_data  (comp_r_axi_data),  // 结果BRAM A端口读数据
        .r_axi_wr_en    (r_bram_wra_en),    // 结果BRAM A端口写使能
        .r_axi_wr_addr  (r_bram_wra_addr),  // 结果BRAM A端口写地址
        .r_axi_wr_data  (r_bram_wra_data),  // 结果BRAM A端口写数据
        .r_valid        (),                 // 未使用
        .state          (snn_state),        // SNN 核心状态输出
        .done           (comp_done),
        .comp_col_valid (comp_col_valid),
        .comp_valid_cnt (comp_valid_cnt),
        .comp_blk_valid (comp_blk_valid)
    );

    // ---- 矩阵A BRAM A端口 (AXI读写端) 信号 ----
    wire [5:0]  a_bram_col_addr;   // A端口列地址
    wire        a_bram_rda_en;     // A端口读使能
    wire [31:0] a_bram_rda_dout;   // A端口读数据输出

    // ---- 矩阵B BRAM A端口信号 ----
    wire [5:0]  b_bram_rda_addr;
    wire        b_bram_rda_en;
    wire [31:0] b_bram_rda_dout;

    // ---- 矩阵C BRAM A端口信号 ----
    wire [5:0]  c_bram_rda_addr;
    wire        c_bram_rda_en;
    wire [31:0] c_bram_rda_dout;

    // ---- 结果R BRAM A端口信号 ----
    wire [10:0] r_bram_rda_addr;
    wire        r_bram_rda_en;
    wire [31:0] r_bram_rda_dout;
    assign r_bram_rda_dout = comp_r_axi_data;  // 结果数据来自计算核心

    // ---- 结果R BRAM 写入信号 (通过 AXI 写通道) ----
    wire        wr_to_r = (wr_state == WR_DATA) && (wr_addr[15:12] >= 4'h4);  // 地址0x4xxx以上为结果BRAM
    wire [10:0] r_bram_wra_addr = wr_addr[12:2];  // 字地址 (去掉字节偏移)
    wire        r_bram_wra_en   = wr_to_r && s_axi_wvalid && s_axi_wready;
    wire [31:0] r_bram_wra_data = s_axi_wdata;

    // ---- 矩阵A/B/C BRAM 写入区域判断 (基于地址高4位) ----
    wire wr_to_a = (wr_state == WR_DATA) && (wr_addr[15:12] == 4'h1);  // 0x1xxx: 矩阵A
    wire wr_to_b = (wr_state == WR_DATA) && (wr_addr[15:12] == 4'h2);  // 0x2xxx: 矩阵B
    wire wr_to_c = (wr_state == WR_DATA) && (wr_addr[15:12] == 4'h3);  // 0x3xxx: 矩阵C

    // ---- 矩阵A BRAM 乒乓写使能逻辑 ----
    // wr_addr[2] 选择 bank0/bank1; pp_sel 选择写入哪个集 (s0/s1)
    wire a_wr_bank = wr_addr[2];  // 地址bit2选择bank
    wire a_bram_0_we_raw = wr_to_a && (a_wr_bank == 1'b0) && s_axi_wvalid && s_axi_wready;
    wire a_bram_1_we_raw = wr_to_a && (a_wr_bank == 1'b1) && s_axi_wvalid && s_axi_wready;

    // A端口使能: 写入或读取时使能，根据 pp_sel 选择集
    wire a_bram_rda_en_s0 = a_bram_rda_en && !pp_sel;  // 集0 A端口使能 (pp_sel=0时写入集0)
    wire a_bram_rda_en_s1 = a_bram_rda_en &&  pp_sel;  // 集1 A端口使能 (pp_sel=1时写入集1)
    wire a_bram_0_we_s0 = a_bram_0_we_raw && !pp_sel;  // 集0 bank0 写使能
    wire a_bram_1_we_s0 = a_bram_1_we_raw && !pp_sel;  // 集0 bank1 写使能
    wire a_bram_0_we_s1 = a_bram_0_we_raw &&  pp_sel;  // 集1 bank0 写使能
    wire a_bram_1_we_s1 = a_bram_1_we_raw &&  pp_sel;  // 集1 bank1 写使能
    // B端口使能: 回放端，根据 active_set 选择读取的集
    wire a_bram_rdb_en_s0 = !active_set;  // 活跃集为1时，集0的B端口不使能
    wire a_bram_rdb_en_s1 =  active_set;  // 活跃集为0时，集1的B端口不使能

    // A端口读数据输出 (根据 pp_sel 选择集)
    wire [31:0] a_bram_0_dout_s0, a_bram_1_dout_s0;
    wire [31:0] a_bram_0_dout_s1, a_bram_1_dout_s1;
    wire [31:0] a_bram_0_dout = pp_sel ? a_bram_0_dout_s1 : a_bram_0_dout_s0;
    wire [31:0] a_bram_1_dout = pp_sel ? a_bram_1_dout_s1 : a_bram_1_dout_s0;

    // ---- 矩阵A BRAM 实例化 (4个: 2集 x 2bank) ----
    matrix_bram #(.DATA_WIDTH(32), .ADDR_WIDTH(6)) u_a_bram_0_s0 (  // 集0 bank0
        .clka(s_axi_aclk), .ena(a_bram_rda_en_s0), .wea(a_bram_0_we_s0),
        .addra(a_bram_col_addr), .dia(s_axi_wdata), .doa(a_bram_0_dout_s0),
        .clkb(s_axi_aclk), .enb(a_bram_rdb_en_s0), .web(1'b0),
        .addrb(a_bram_rdb_addr), .dib(32'b0), .dob(a_bram_dob_0_s0)
    );
    matrix_bram #(.DATA_WIDTH(32), .ADDR_WIDTH(6)) u_a_bram_1_s0 (  // 集0 bank1
        .clka(s_axi_aclk), .ena(a_bram_rda_en_s0), .wea(a_bram_1_we_s0),
        .addra(a_bram_col_addr), .dia(s_axi_wdata), .doa(a_bram_1_dout_s0),
        .clkb(s_axi_aclk), .enb(a_bram_rdb_en_s0), .web(1'b0),
        .addrb(a_bram_rdb_addr), .dib(32'b0), .dob(a_bram_dob_1_s0)
    );
    matrix_bram #(.DATA_WIDTH(32), .ADDR_WIDTH(6)) u_a_bram_0_s1 (  // 集1 bank0
        .clka(s_axi_aclk), .ena(a_bram_rda_en_s1), .wea(a_bram_0_we_s1),
        .addra(a_bram_col_addr), .dia(s_axi_wdata), .doa(a_bram_0_dout_s1),
        .clkb(s_axi_aclk), .enb(a_bram_rdb_en_s1), .web(1'b0),
        .addrb(a_bram_rdb_addr), .dib(32'b0), .dob(a_bram_dob_0_s1)
    );
    matrix_bram #(.DATA_WIDTH(32), .ADDR_WIDTH(6)) u_a_bram_1_s1 (  // 集1 bank1
        .clka(s_axi_aclk), .ena(a_bram_rda_en_s1), .wea(a_bram_1_we_s1),
        .addra(a_bram_col_addr), .dia(s_axi_wdata), .doa(a_bram_1_dout_s1),
        .clkb(s_axi_aclk), .enb(a_bram_rdb_en_s1), .web(1'b0),
        .addrb(a_bram_rdb_addr), .dib(32'b0), .dob(a_bram_dob_1_s1)
    );

    // A端口读数据选择 (根据 bank 位选择 bank0 或 bank1 的输出)
    assign a_bram_rda_dout = a_wr_bank ? a_bram_1_dout : a_bram_0_dout;

    // ---- 矩阵B BRAM 乒乓写使能逻辑 (结构与A相同) ----
    wire b_wr_bank = wr_addr[2];
    wire b_bram_0_we_raw = wr_to_b && (b_wr_bank == 1'b0) && s_axi_wvalid && s_axi_wready;
    wire b_bram_1_we_raw = wr_to_b && (b_wr_bank == 1'b1) && s_axi_wvalid && s_axi_wready;

    wire b_bram_rda_en_s0 = b_bram_rda_en && !pp_sel;
    wire b_bram_rda_en_s1 = b_bram_rda_en &&  pp_sel;
    wire b_bram_0_we_s0 = b_bram_0_we_raw && !pp_sel;
    wire b_bram_1_we_s0 = b_bram_1_we_raw && !pp_sel;
    wire b_bram_0_we_s1 = b_bram_0_we_raw &&  pp_sel;
    wire b_bram_1_we_s1 = b_bram_1_we_raw &&  pp_sel;
    wire b_bram_rdb_en_s0 = !active_set;
    wire b_bram_rdb_en_s1 =  active_set;

    wire [31:0] b_bram_0_dout_s0, b_bram_1_dout_s0;
    wire [31:0] b_bram_0_dout_s1, b_bram_1_dout_s1;
    wire [31:0] b_bram_0_dout = pp_sel ? b_bram_0_dout_s1 : b_bram_0_dout_s0;
    wire [31:0] b_bram_1_dout = pp_sel ? b_bram_1_dout_s1 : b_bram_1_dout_s0;

    // ---- 矩阵B BRAM 实例化 (4个: 2集 x 2bank) ----
    matrix_bram #(.DATA_WIDTH(32), .ADDR_WIDTH(6)) u_b_bram_0_s0 (  // 集0 bank0
        .clka(s_axi_aclk), .ena(b_bram_rda_en_s0), .wea(b_bram_0_we_s0),
        .addra(b_bram_rda_addr), .dia(s_axi_wdata), .doa(b_bram_0_dout_s0),
        .clkb(s_axi_aclk), .enb(b_bram_rdb_en_s0), .web(1'b0),
        .addrb(b_bram_rdb_addr), .dib(32'b0), .dob(b_bram_dob_0_s0)
    );
    matrix_bram #(.DATA_WIDTH(32), .ADDR_WIDTH(6)) u_b_bram_1_s0 (  // 集0 bank1
        .clka(s_axi_aclk), .ena(b_bram_rda_en_s0), .wea(b_bram_1_we_s0),
        .addra(b_bram_rda_addr), .dia(s_axi_wdata), .doa(b_bram_1_dout_s0),
        .clkb(s_axi_aclk), .enb(b_bram_rdb_en_s0), .web(1'b0),
        .addrb(b_bram_rdb_addr), .dib(32'b0), .dob(b_bram_dob_1_s0)
    );
    matrix_bram #(.DATA_WIDTH(32), .ADDR_WIDTH(6)) u_b_bram_0_s1 (  // 集1 bank0
        .clka(s_axi_aclk), .ena(b_bram_rda_en_s1), .wea(b_bram_0_we_s1),
        .addra(b_bram_rda_addr), .dia(s_axi_wdata), .doa(b_bram_0_dout_s1),
        .clkb(s_axi_aclk), .enb(b_bram_rdb_en_s1), .web(1'b0),
        .addrb(b_bram_rdb_addr), .dib(32'b0), .dob(b_bram_dob_0_s1)
    );
    matrix_bram #(.DATA_WIDTH(32), .ADDR_WIDTH(6)) u_b_bram_1_s1 (  // 集1 bank1
        .clka(s_axi_aclk), .ena(b_bram_rda_en_s1), .wea(b_bram_1_we_s1),
        .addra(b_bram_rda_addr), .dia(s_axi_wdata), .doa(b_bram_1_dout_s1),
        .clkb(s_axi_aclk), .enb(b_bram_rdb_en_s1), .web(1'b0),
        .addrb(b_bram_rdb_addr), .dib(32'b0), .dob(b_bram_dob_1_s1)
    );

    // B端口读数据选择
    assign b_bram_rda_dout = b_wr_bank ? b_bram_1_dout : b_bram_0_dout;

    // ---- 矩阵C BRAM 乒乓写使能逻辑 (结构与A/B相同) ----
    wire c_wr_bank = wr_addr[2];
    wire c_bram_0_we_raw = wr_to_c && (c_wr_bank == 1'b0) && s_axi_wvalid && s_axi_wready;
    wire c_bram_1_we_raw = wr_to_c && (c_wr_bank == 1'b1) && s_axi_wvalid && s_axi_wready;

    wire c_bram_rda_en_s0 = c_bram_rda_en && !pp_sel;
    wire c_bram_rda_en_s1 = c_bram_rda_en &&  pp_sel;
    wire c_bram_0_we_s0 = c_bram_0_we_raw && !pp_sel;
    wire c_bram_1_we_s0 = c_bram_1_we_raw && !pp_sel;
    wire c_bram_0_we_s1 = c_bram_0_we_raw &&  pp_sel;
    wire c_bram_1_we_s1 = c_bram_1_we_raw &&  pp_sel;
    wire c_bram_rdb_en_s0 = !active_set;
    wire c_bram_rdb_en_s1 =  active_set;

    wire [31:0] c_bram_0_dout_s0, c_bram_1_dout_s0;
    wire [31:0] c_bram_0_dout_s1, c_bram_1_dout_s1;
    wire [31:0] c_bram_0_dout = pp_sel ? c_bram_0_dout_s1 : c_bram_0_dout_s0;
    wire [31:0] c_bram_1_dout = pp_sel ? c_bram_1_dout_s1 : c_bram_1_dout_s0;

    // ---- 矩阵C BRAM 实例化 (4个: 2集 x 2bank) ----
    matrix_bram #(.DATA_WIDTH(32), .ADDR_WIDTH(6)) u_c_bram_0_s0 (  // 集0 bank0
        .clka(s_axi_aclk), .ena(c_bram_rda_en_s0), .wea(c_bram_0_we_s0),
        .addra(c_bram_rda_addr), .dia(s_axi_wdata), .doa(c_bram_0_dout_s0),
        .clkb(s_axi_aclk), .enb(c_bram_rdb_en_s0), .web(1'b0),
        .addrb(c_bram_rdb_addr), .dib(32'b0), .dob(c_bram_dob_0_s0)
    );
    matrix_bram #(.DATA_WIDTH(32), .ADDR_WIDTH(6)) u_c_bram_1_s0 (  // 集0 bank1
        .clka(s_axi_aclk), .ena(c_bram_rda_en_s0), .wea(c_bram_1_we_s0),
        .addra(c_bram_rda_addr), .dia(s_axi_wdata), .doa(c_bram_1_dout_s0),
        .clkb(s_axi_aclk), .enb(c_bram_rdb_en_s0), .web(1'b0),
        .addrb(c_bram_rdb_addr), .dib(32'b0), .dob(c_bram_dob_1_s0)
    );
    matrix_bram #(.DATA_WIDTH(32), .ADDR_WIDTH(6)) u_c_bram_0_s1 (  // 集1 bank0
        .clka(s_axi_aclk), .ena(c_bram_rda_en_s1), .wea(c_bram_0_we_s1),
        .addra(c_bram_rda_addr), .dia(s_axi_wdata), .doa(c_bram_0_dout_s1),
        .clkb(s_axi_aclk), .enb(c_bram_rdb_en_s1), .web(1'b0),
        .addrb(c_bram_rdb_addr), .dib(32'b0), .dob(c_bram_dob_0_s1)
    );
    matrix_bram #(.DATA_WIDTH(32), .ADDR_WIDTH(6)) u_c_bram_1_s1 (  // 集1 bank1
        .clka(s_axi_aclk), .ena(c_bram_rda_en_s1), .wea(c_bram_1_we_s1),
        .addra(c_bram_rda_addr), .dia(s_axi_wdata), .doa(c_bram_1_dout_s1),
        .clkb(s_axi_aclk), .enb(c_bram_rdb_en_s1), .web(1'b0),
        .addrb(c_bram_rdb_addr), .dib(32'b0), .dob(c_bram_dob_1_s1)
    );

    // C端口读数据选择
    assign c_bram_rda_dout = c_wr_bank ? c_bram_1_dout : c_bram_0_dout;

    // ---- AXI 写通道状态机 (3态: 空闲/数据/响应) ----
    localparam WR_IDLE = 2'd0;  // 等待写地址
    localparam WR_DATA = 2'd1;  // 接收写数据 (突发)
    localparam WR_RESP = 2'd2;  // 发送写响应

    reg [1:0] wr_state;
    reg [AXI_ADDR_WIDTH-1:0] wr_addr;   // 当前写地址 (突发中自动递增)
    reg [7:0]  wr_len;                   // 剩余突发拍数
    reg [7:0]  wr_beat_cnt;              // 已发送数据拍数计数器
    reg [2:0]  wr_size;                  // 突发大小 (字节幂次)

    reg [AXI_ID_WIDTH-1:0] wid;          // 写通道 ID 锁存
    reg [AXI_ID_WIDTH-1:0] rid;          // 读通道 ID 锁存

    assign s_axi_awready = (wr_state == WR_IDLE);  // 空闲时接受写地址

    // ---- AXI 写通道状态机逻辑 ----
    always @(posedge s_axi_aclk or negedge s_axi_aresetn) begin
        if (!s_axi_aresetn) begin
            wr_state <= WR_IDLE;
            wr_addr  <= {AXI_ADDR_WIDTH{1'b0}};
            wr_len   <= 8'd0;
            wr_beat_cnt <= 8'd0;
            wr_size  <= 3'd0;
        end else begin
            case (wr_state)
                WR_IDLE: begin
                    if (s_axi_awvalid) begin
                        wr_addr  <= s_axi_awaddr;    // 锁存写首地址
                        wr_len   <= s_axi_awlen;     // 锁存突发长度
                        wr_size  <= s_axi_awsize;    // 锁存突发大小
                        wr_beat_cnt <= 8'd0;
                        wr_state <= WR_DATA;
                        wid      <= s_axi_awid;      // 锁存写 ID
                    end
                end
                WR_DATA: begin
                    if (s_axi_wvalid && s_axi_wready) begin
                        wr_beat_cnt <= wr_beat_cnt + 1'b1;
                        wr_addr <= wr_addr + (1 << wr_size);  // 地址按突发大小递增
                        if (wr_beat_cnt == wr_len)
                            wr_state <= WR_RESP;  // 突发最后一拍，进入响应
                    end
                end
                WR_RESP: begin
                    if (s_axi_bready)
                        wr_state <= WR_IDLE;  // 主机接收响应后回到空闲
                end
                default: wr_state <= WR_IDLE;
            endcase
        end
    end

    assign s_axi_wready = (wr_state == WR_DATA);  // 数据阶段接受写数据

    assign s_axi_bvalid = (wr_state == WR_RESP);  // 响应有效
    assign s_axi_bid    = wid;                     // 响应 ID
    assign s_axi_bresp  = 2'b00;                   // OKAY 响应

    // ---- CSR 寄存器写入使能 (地址 0x0xxx 区域) ----
    reg wr_csr_en;
    wire [7:0] wr_csr_addr;
    assign wr_csr_addr = wr_addr[7:0];
    always @(*) begin
        wr_csr_en = 0;
        if (wr_state == WR_DATA && wr_addr[15:12] == 4'h0 && s_axi_wvalid && s_axi_wready)
            wr_csr_en = 1;  // 地址高4位为0时为CSR区域
    end

    // ---- 命令检测 ----
    wire cmd_start     = wr_csr_en && wr_csr_addr == 8'h08 && s_axi_wdata[7:0] == CMD_START;
    wire cmd_stop      = wr_csr_en && wr_csr_addr == 8'h08 && s_axi_wdata[7:0] == CMD_STOP;
    wire cmd_reset     = wr_csr_en && wr_csr_addr == 8'h08 && s_axi_wdata[7:0] == CMD_RESET;
    wire cmd_clear_irq = wr_csr_en && wr_csr_addr == 8'h08 && s_axi_wdata[7:0] == CMD_CLEAR_IRQ;

    // ---- CSR 寄存器写入逻辑 ----
    // 寄存器地址映射:
    //   0x00: ctrl_reg       - 控制寄存器
    //   0x0C: cfg_reg        - 配置寄存器 (N/D)
    //   0x10: lif_tau_m_reg  - LIF 膜时间常数
    //   0x14: lif_v_th_reg   - LIF 阈值电压
    //   0x18: lif_v_reset_reg - LIF 复位电压
    //   0x1C: lif_t_steps_reg - LIF 时间步数
    //   0x20: lif_en_reg     - LIF 使能
    //   0x24: pp_sel         - 乒乓选择

    always @(posedge s_axi_aclk or negedge s_axi_aresetn) begin
        if (!s_axi_aresetn) begin
            ctrl_reg     <= {AXI_DATA_WIDTH{1'b0}};
            cfg_reg      <= (BIG_N << 16) | BIG_D;  // 默认配置: 高16位=N, 低16位=D
            lif_tau_m_reg <= 16'd1;                  // LIF 默认膜时间常数
            lif_v_th_reg <= 16'd1;                   // LIF 默认阈值
            lif_v_reset_reg <= 16'd0;                // LIF 默认复位电压
            lif_t_steps_reg <= 8'd1;                 // LIF 默认时间步数
            lif_en_reg <= 1'b0;                      // LIF 默认禁用
            pp_sel     <= 1'b0;                      // 默认写入集0
            active_set <= 1'b0;                      // 默认活跃集为集0
        end else begin
            if (wr_csr_en) begin
                case (wr_csr_addr)
                    8'h00: ctrl_reg <= s_axi_wdata;
                    8'h0C: cfg_reg  <= s_axi_wdata;
                    8'h10: lif_tau_m_reg <= s_axi_wdata[15:0];
                    8'h14: lif_v_th_reg <= s_axi_wdata[15:0];
                    8'h18: lif_v_reset_reg <= s_axi_wdata[15:0];
                    8'h1C: lif_t_steps_reg <= s_axi_wdata[7:0];
                    8'h20: lif_en_reg <= s_axi_wdata[0];
                    8'h24: pp_sel <= s_axi_wdata[0];
                    default: ;
                endcase
            end
            // 启动命令: 锁存当前活跃集并翻转乒乓选择
            if (cmd_start) begin
                active_set <= pp_sel;     // 当前 pp_sel 指向的集变为活跃集 (供计算读取)
                pp_sel     <= ~pp_sel;    // 翻转 pp_sel，后续写入另一个集
            end
            // 复位命令: 恢复所有 LIF 参数和乒乓状态
            if (cmd_reset) begin
                lif_tau_m_reg <= 16'd1;
                lif_v_th_reg <= 16'd1;
                lif_v_reset_reg <= 16'd0;
                lif_t_steps_reg <= 8'd1;
                lif_en_reg <= 1'b0;
                pp_sel     <= 1'b0;
                active_set <= 1'b0;
            end
        end
    end

    // ---- 中断状态寄存器 ----
    always @(posedge s_axi_aclk or negedge s_axi_aresetn) begin
        if (!s_axi_aresetn)
            irq_stat_reg <= 2'b00;
        else begin
            if (cmd_clear_irq || cmd_reset)
                irq_stat_reg <= 2'b00;
            else if (comp_done)
                irq_stat_reg[0] <= 1'b1;  // 计算完成中断
        end
    end

    // ---- 计算完成粘滞标志 (保持到复位) ----
    always @(posedge s_axi_aclk or negedge s_axi_aresetn) begin
        if (!s_axi_aresetn)
            comp_done_sticky <= 1'b0;
        else if (cmd_reset)
            comp_done_sticky <= 1'b0;
        else if (comp_done)
            comp_done_sticky <= 1'b1;
    end

    // ---- 等待计数器 (调试用) ----
    always @(posedge s_axi_aclk or negedge s_axi_aresetn) begin
        if (!s_axi_aresetn)
            wait_cnt <= 16'd0;
        else if (replay_state == R_WAIT)
            wait_cnt <= wait_cnt + 1'b1;  // R_WAIT 状态下递增
        else
            wait_cnt <= 16'd0;
    end

    // ---- 结果就绪标志 ----
    always @(posedge s_axi_aclk or negedge s_axi_aresetn) begin
        if (!s_axi_aresetn)
            result_ready <= 1'b0;
        else if (cmd_clear_irq || cmd_reset)
            result_ready <= 1'b0;
        else if (comp_done)
            result_ready <= 1'b1;  // 计算完成后置位
    end

    // ---- 数据回放状态机 ----
    // R_IDLE -> R_FEED: 收到 START 命令且结果未就绪时启动
    // R_FEED -> R_WAIT: 送入 BIG_D 列有效数据后等待计算完成
    // R_WAIT -> R_IDLE: 计算核心完成后置 done_flag
    always @(posedge s_axi_aclk or negedge s_axi_aresetn) begin
        if (!s_axi_aresetn) begin
            replay_state <= R_IDLE;
            replay_cnt   <= {REPLAY_CNT_W{1'b0}};
            feed_cnt     <= {REPLAY_CNT_W{1'b0}};
            done_flag    <= 1'b0;
        end else begin
            case (replay_state)
                R_IDLE: begin
                    replay_cnt <= {REPLAY_CNT_W{1'b0}};
                    feed_cnt   <= {REPLAY_CNT_W{1'b0}};
                    done_flag  <= 1'b0;
                    if (cmd_start && !result_ready) begin
                        replay_state <= R_FEED;  // 启动数据回放
                    end
                    if (cmd_stop || cmd_reset) begin
                        done_flag <= 1'b0;
                    end
                end
                R_FEED: begin
                    replay_cnt <= replay_cnt + 1'b1;  // BRAM地址递增 (1拍后数据有效)
                    if (replay_data_valid) begin
                        feed_cnt <= feed_cnt + 1'b1;  // 有效数据计数递增
                        if (feed_cnt == BIG_D) begin
                            replay_state <= R_WAIT;   // 所有列送完，等待完成
                        end
                    end
                    if (cmd_stop) begin
                        replay_state <= R_IDLE;
                        replay_cnt   <= {REPLAY_CNT_W{1'b0}};
                        feed_cnt     <= {REPLAY_CNT_W{1'b0}};
                    end
                end
                R_WAIT: begin
                    if (comp_done) begin
                        replay_state <= R_IDLE;
                        done_flag    <= 1'b1;  // 计算完成
                    end
                    if (cmd_stop) begin
                        replay_state <= R_IDLE;
                        done_flag    <= 1'b0;
                    end
                end
            endcase
            if (cmd_reset) begin  // 复位命令优先
                replay_state <= R_IDLE;
                replay_cnt   <= {REPLAY_CNT_W{1'b0}};
                feed_cnt     <= {REPLAY_CNT_W{1'b0}};
                done_flag    <= 1'b0;
            end
        end
    end

    // ---- 状态寄存器组合逻辑 ----
    always @(*) begin
        status_reg = STAT_IDLE;
        if (replay_state == R_FEED || replay_state == R_WAIT)
            status_reg = STAT_RUNNING;
        else if (result_ready)
            status_reg = STAT_DONE;
    end

    // ---- AXI 读通道状态机 (4态: 空闲/等待/BRAM读取/数据发送) ----
    localparam RD_IDLE  = 3'd0;  // 等待读地址
    localparam RD_WAIT  = 3'd1;  // 地址锁存后准备数据
    localparam RD_BRAM  = 3'd2;  // BRAM 读取等待 (1拍延迟)
    localparam RD_DATA  = 3'd3;  // 发送读数据

    reg [2:0] rd_state;
    reg [AXI_ADDR_WIDTH-1:0] rd_addr;    // 当前读地址 (突发中自动递增)
    reg [7:0]  rd_len;                    // 突发长度
    reg [7:0]  rd_beat_cnt;               // 已发送数据拍数计数器
    reg [AXI_DATA_WIDTH-1:0] rd_data_reg; // 读数据锁存寄存器
    reg        rd_is_bram;                // 读请求是否指向 BRAM 区域
    reg [2:0]  rd_size;                   // 突发大小

    assign s_axi_arready = (rd_state == RD_IDLE);  // 空闲时接受读请求

    // ---- AXI 读通道状态机逻辑 ----
    always @(posedge s_axi_aclk or negedge s_axi_aresetn) begin
        if (!s_axi_aresetn) begin
            rd_state    <= RD_IDLE;
            rd_addr     <= {AXI_ADDR_WIDTH{1'b0}};
            rd_len      <= 8'd0;
            rd_beat_cnt <= 8'd0;
            rd_data_reg <= {AXI_DATA_WIDTH{1'b0}};
            rd_is_bram  <= 1'b0;
            rd_size     <= 3'd0;
        end else begin
            case (rd_state)
                RD_IDLE: begin
                    if (s_axi_arvalid) begin
                        rd_addr     <= s_axi_araddr;   // 锁存读首地址
                        rd_len      <= s_axi_arlen;    // 锁存突发长度
                        rd_size     <= s_axi_arsize;   // 锁存突发大小
                        rd_beat_cnt <= 8'd0;
                        rd_state    <= RD_WAIT;
                        rid         <= s_axi_arid;     // 锁存读 ID
                        rd_is_bram  <= (s_axi_araddr[15:12] >= 4'h1);  // 地址>=0x1000为BRAM区域
                    end
                end
                RD_WAIT: begin
                    if (rd_is_bram) begin
                        rd_state <= RD_BRAM;  // BRAM读取需1拍延迟
                    end else begin
                        rd_state <= RD_DATA;  // CSR寄存器直接读取
                        // ---- CSR 读数据映射 ----
                        case (rd_addr[7:0])
                            8'h00: rd_data_reg <= ctrl_reg;
                            8'h04: rd_data_reg <= {{(AXI_DATA_WIDTH-5){1'b0}}, status_reg};
                            8'h08: rd_data_reg <= {AXI_DATA_WIDTH{1'b0}};
                            8'h0C: rd_data_reg <= cfg_reg;
                            8'h10: rd_data_reg <= {{16{1'b0}}, lif_tau_m_reg};
                            8'h14: rd_data_reg <= {{16{1'b0}}, lif_v_th_reg};
                            8'h18: rd_data_reg <= {{16{1'b0}}, lif_v_reset_reg};
                            8'h1C: rd_data_reg <= {{24{1'b0}}, lif_t_steps_reg};
                            8'h20: rd_data_reg <= {{31{1'b0}}, lif_en_reg};
                            8'h24: rd_data_reg <= {{30{1'b0}}, active_set, pp_sel};
                            8'h2C: rd_data_reg <= (BIG_N / UNIT_N) * (BIG_D / UNIT_D) * (BIG_D / UNIT_D) * (BIG_D / UNIT_D);
                            8'h30: rd_data_reg <= {{(AXI_DATA_WIDTH-2){1'b0}}, irq_stat_reg};
                            8'h40: rd_data_reg <= {wait_cnt[15:0], result_ready, comp_done_sticky, done_flag, 2'b00, replay_state};  // 调试信息
                            8'h44: rd_data_reg <= {{(32-NUM_BLK-6){1'b0}}, comp_blk_valid, comp_valid_cnt[5:0]};  // 块有效状态
                            8'h48: rd_data_reg <= comp_col_valid;  // 列有效标志
                            default: rd_data_reg <= {AXI_DATA_WIDTH{1'b0}};
                        endcase
                    end
                end
                RD_BRAM: begin
                    rd_state <= RD_DATA;
                    // 根据地址高4位选择对应的 BRAM 输出
                    if (rd_addr[15:12] == 4'h1) begin
                        rd_data_reg <= rd_addr[2] ? a_bram_1_dout : a_bram_0_dout;  // 矩阵A
                    end else if (rd_addr[15:12] == 4'h2) begin
                        rd_data_reg <= rd_addr[2] ? b_bram_1_dout : b_bram_0_dout;  // 矩阵B
                    end else if (rd_addr[15:12] == 4'h3) begin
                        rd_data_reg <= rd_addr[2] ? c_bram_1_dout : c_bram_0_dout;  // 矩阵C
                    end else begin
                        rd_data_reg <= r_bram_rda_dout;  // 结果R
                    end
                end
                RD_DATA: begin
                    if (s_axi_rready) begin
                        if (rd_beat_cnt == rd_len) begin
                            rd_state <= RD_IDLE;  // 突发最后一拍，回到空闲
                        end else begin
                            rd_beat_cnt <= rd_beat_cnt + 1'b1;
                            rd_addr <= rd_addr + (1 << rd_size);  // 地址递增
                            rd_state <= RD_WAIT;  // 继续下一拍
                        end
                    end
                end
                default: rd_state <= RD_IDLE;
            endcase
        end
    end

    // ---- BRAM A端口读使能信号生成 ----
    // 综合读请求来自: 写操作回读、读操作各阶段 (IDLE/WAIT/BRAM/DATA突发中)
    wire rd_burst_ongoing = (rd_state == RD_DATA) && (rd_beat_cnt != rd_len);  // 突发未结束
    wire rd_to_a_idle = (rd_state == RD_IDLE) && s_axi_arvalid && (s_axi_araddr[15:12] == 4'h1);
    wire rd_to_b_idle = (rd_state == RD_IDLE) && s_axi_arvalid && (s_axi_araddr[15:12] == 4'h2);
    wire rd_to_c_idle = (rd_state == RD_IDLE) && s_axi_arvalid && (s_axi_araddr[15:12] == 4'h3);
    wire rd_to_r_idle = (rd_state == RD_IDLE) && s_axi_arvalid && (s_axi_araddr[15:12] >= 4'h4);

    wire rd_to_a_wait = (rd_state == RD_WAIT) && (rd_addr[15:12] == 4'h1);
    wire rd_to_b_wait = (rd_state == RD_WAIT) && (rd_addr[15:12] == 4'h2);
    wire rd_to_c_wait = (rd_state == RD_WAIT) && (rd_addr[15:12] == 4'h3);
    wire rd_to_r_wait = (rd_state == RD_WAIT) && (rd_addr[15:12] >= 4'h4);

    wire rd_to_a_bram = (rd_state == RD_BRAM) && (rd_addr[15:12] == 4'h1);
    wire rd_to_b_bram = (rd_state == RD_BRAM) && (rd_addr[15:12] == 4'h2);
    wire rd_to_c_bram = (rd_state == RD_BRAM) && (rd_addr[15:12] == 4'h3);
    wire rd_to_r_bram = (rd_state == RD_BRAM) && (rd_addr[15:12] >= 4'h4);

    wire rd_to_a_data = rd_burst_ongoing && (rd_addr[15:12] == 4'h1);
    wire rd_to_b_data = rd_burst_ongoing && (rd_addr[15:12] == 4'h2);
    wire rd_to_c_data = rd_burst_ongoing && (rd_addr[15:12] == 4'h3);
    wire rd_to_r_data = rd_burst_ongoing && (rd_addr[15:12] >= 4'h4);

    // 各 BRAM A端口使能: 写或读任一有效时使能
    assign a_bram_rda_en = wr_to_a || rd_to_a_idle || rd_to_a_wait || rd_to_a_bram || rd_to_a_data;
    assign b_bram_rda_en = wr_to_b || rd_to_b_idle || rd_to_b_wait || rd_to_b_bram || rd_to_b_data;
    assign c_bram_rda_en = wr_to_c || rd_to_c_idle || rd_to_c_wait || rd_to_c_bram || rd_to_c_data;
    assign r_bram_rda_en = rd_to_r_idle || rd_to_r_wait || rd_to_r_bram || rd_to_r_data;

    // ---- BRAM A端口地址生成 ----
    // 突发中 bank 切换时列地址需+1 (addr[2]从1变0表示跨bank)
    wire [5:0] rd_next_col = rd_addr[8:3] + ((rd_addr[2] == 1'b1) ? 6'd1 : 6'd0);

    // 矩阵A BRAM A端口地址: 写优先，否则读
    assign a_bram_col_addr = wr_to_a ? wr_addr[8:3] :
                             rd_to_a_data ? rd_next_col :
                             (rd_state != RD_IDLE) ? rd_addr[8:3] : s_axi_araddr[8:3];

    // 矩阵B/C/R BRAM A端口地址 (同上逻辑)
    assign b_bram_rda_addr = wr_to_b ? wr_addr[8:3] :
                             rd_to_b_data ? rd_next_col :
                             (rd_state != RD_IDLE) ? rd_addr[8:3] : s_axi_araddr[8:3];
    assign c_bram_rda_addr = wr_to_c ? wr_addr[8:3] :
                             rd_to_c_data ? rd_next_col :
                             (rd_state != RD_IDLE) ? rd_addr[8:3] : s_axi_araddr[8:3];
    assign r_bram_rda_addr = rd_to_r_data ? (rd_addr[12:2] + 11'd1) :
                             (rd_state != RD_IDLE) ? rd_addr[12:2] : s_axi_araddr[12:2];

    // ---- AXI 读通道输出 ----
    assign s_axi_rvalid = (rd_state == RD_DATA);  // 数据有效
    assign s_axi_rdata  = rd_data_reg;            // 读数据
    assign s_axi_rresp  = 2'b00;                  // OKAY 响应
    assign s_axi_rlast  = (rd_state == RD_DATA) && (rd_beat_cnt == rd_len);  // 突发最后一拍
    assign s_axi_rid    = rid;                    // 读 ID

    // ---- 中断输出: 使能且中断状态有效时拉高 ----
    assign irq = ctrl_irq_en && (irq_stat_reg[0] || irq_stat_reg[1]);

endmodule
