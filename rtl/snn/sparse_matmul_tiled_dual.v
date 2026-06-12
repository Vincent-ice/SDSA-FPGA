// ============================================================================
// 模块名称: sparse_matmul_tiled_dual
// 功能描述: 双单元分块稀疏矩阵乘法模块
//           使用两个 sparse_matmul_top 计算单元并行处理，支持 LIF 神经元模型。
//
// 核心功能:
//   1. 分块矩阵乘法: R = A * (B^T * C)，将大矩阵分块后分配给两个计算单元
//   2. LIF 神经元: 可选的 Leaky Integrate-and-Fire 神经元模型，
//      对结果施加膜电位衰减、阈值发放和重置
//   3. BRAM 分 bank 存储: 结果矩阵按 bank 交错存储，支持并行读写
//   4. 写回流水线: 多级流水线实现读-改-写（RMW）累加操作
//   5. AXI 接口: 支持外部通过 AXI-like 接口读写结果 BRAM
//
// 全局状态机流程:
//   G_IDLE → G_LOAD → G_COMPRESS → G_CLEAR → G_COMPUTE → G_ADD_R → G_OUTPUT
//                                                   └→ G_OUTPUT (无 LIF 时)
//
// 每个计算单元的子状态机:
//   U_IDLE → U_SETUP → U_FEED → U_WAIT → U_ACCUM → (循环或 U_DONE)
//
// 写回流水线:
//   计算单元输出 → FIFO 队列(q0/q1) → 行发射器(act) →
//   S0(读请求) → S0_WAIT(等待读数据) → S1(加法) → WB(写回)
// ============================================================================

module sparse_matmul_tiled_dual #(
    parameter BIG_N        = 32,   // 大矩阵 A 的行数
    parameter BIG_D        = 32,   // 大矩阵 A 的列数 / B、C 的维度
    parameter UNIT_N       = 8,    // 计算单元处理的行块大小
    parameter UNIT_D       = 8,    // 计算单元处理的列块大小
    parameter K_DATA_WIDTH = 8,    // 中间结果 K 的数据位宽
    parameter R_DATA_WIDTH = 16,   // 最终结果 R 的数据位宽
    parameter NUM_UNITS    = 2     // 并行计算单元数量
) (
    input  wire                                     clk,          // 系统时钟
    input  wire                                     rst_n,        // 异步低电平复位
    input  wire                                     start,        // 计算启动信号
    input  wire [BIG_N-1:0]                         a_col,        // A 矩阵当前输入列
    input  wire [BIG_D-1:0]                         b_col,        // B 矩阵当前输入列
    input  wire [BIG_D-1:0]                         c_col,        // C 矩阵当前输入列
    input  wire                                     lif_en,       // LIF 神经元使能
    input  wire [15:0]                              lif_tau_m,    // LIF 膜电位衰减系数（右移位数）
    input  wire [15:0]                              lif_v_th,     // LIF 发放阈值
    input  wire [15:0]                              lif_v_reset,  // LIF 发放后重置电位
    input  wire [7:0]                               lif_t_steps,  // LIF 时间步数（预留）
    input  wire                                     r_axi_rd_en,  // AXI 结果读使能
    input  wire [$clog2((BIG_N*BIG_D)/2)-1:0]      r_axi_rd_addr,// AXI 结果读地址（32位字寻址）
    output wire [31:0]                              r_axi_rd_data,// AXI 结果读数据
    input  wire                                     r_axi_wr_en,  // AXI 结果写使能
    input  wire [$clog2((BIG_N*BIG_D)/2)-1:0]      r_axi_wr_addr,// AXI 结果写地址
    input  wire [31:0]                              r_axi_wr_data,// AXI 结果写数据
    output wire                                     r_valid,      // 结果有效脉冲
    output wire [2:0]                               state,        // 当前全局状态（调试用）
    output wire                                     done,         // 计算完成脉冲
    output wire [BIG_D-1:0]                         comp_col_valid,  // 各列稀疏有效性标志
    output wire [BIG_D-1:0]                         comp_valid_cnt,  // 各列有效元素计数
    output wire [NUM_BLOCKS_D-1:0]                  comp_blk_valid   // 各分块有效性标志
);

    // ---- 分块与存储参数 ----
    localparam NUM_BLOCKS_N      = BIG_N / UNIT_N;   // 行方向分块数
    localparam NUM_BLOCKS_D      = BIG_D / UNIT_D;   // 列方向分块数
    localparam NUM_RBLOCKS       = NUM_BLOCKS_N * NUM_BLOCKS_D; // 结果矩阵总块数
    localparam RBLOCKS_PER_UNIT  = NUM_RBLOCKS / NUM_UNITS;     // 每个计算单元负责的块数
    localparam TERMS_PER_RBLOCK  = NUM_BLOCKS_D * NUM_BLOCKS_D; // 每个结果块的累加项数
    localparam TERMS_PER_UNIT    = RBLOCKS_PER_UNIT * TERMS_PER_RBLOCK; // 每个单元总计算项数
    localparam BLK_W_N           = $clog2(NUM_BLOCKS_N); // 行块索引位宽
    localparam BLK_W_D           = $clog2(NUM_BLOCKS_D); // 列块索引位宽
    localparam RBLOCK_W          = $clog2(NUM_RBLOCKS);  // 结果块索引位宽
    localparam TERM_W            = $clog2(TERMS_PER_UNIT); // 项索引位宽
    localparam INNER_W           = 2 * BLK_W_D;          // 内层索引位宽（k 和 l）

    // ---- BRAM 存储参数 ----
    localparam TOTAL_R_ELEMS      = BIG_N * BIG_D;       // 结果矩阵总元素数
    localparam TOTAL_R_WORDS      = TOTAL_R_ELEMS / 2;   // 32位字数（每字含2个16位元素）
    localparam R_WORD_ADDR_W      = $clog2(TOTAL_R_WORDS); // 字地址位宽
    localparam WORDS_PER_ROW      = BIG_D / 2;           // 每行的32位字数
    localparam WORD_LANES         = UNIT_D / 2;           // 每次写入的字通道数（对应 bank 数）
    localparam R_BANKS            = WORD_LANES;           // BRAM bank 数量
    localparam R_BANK_W           = (R_BANKS > 1) ? $clog2(R_BANKS) : 1; // bank 选择位宽
    localparam R_BANK_ADDR_W      = $clog2(TOTAL_R_WORDS / R_BANKS); // bank 内地址位宽
    localparam ROW_W              = (UNIT_N > 1) ? $clog2(UNIT_N) : 1; // 行内偏移位宽
    localparam STORE_W            = 16;                   // 存储累加位宽（与 R_DATA_WIDTH 对齐）
    localparam COL_CNT_W          = (BIG_D <= 1) ? 1 : $clog2(BIG_D); // 列计数器位宽

    // ---- 全局状态机定义 ----
    localparam G_IDLE     = 3'd0;  // 空闲状态，等待 start
    localparam G_LOAD     = 3'd1;  // 加载大矩阵到片上存储
    localparam G_COMPRESS = 3'd2;  // 稀疏压缩检测
    localparam G_CLEAR    = 3'd3;  // 清零结果 BRAM
    localparam G_COMPUTE  = 3'd4;  // 双单元并行计算
    localparam G_ADD_R    = 3'd5;  // LIF 神经元地址计算（膜电位更新）
    localparam G_FIRE     = 3'd6;  // LIF 发放处理（预留）
    localparam G_OUTPUT   = 3'd7;  // 输出结果

    // ---- 计算单元子状态机定义 ----
    localparam U_IDLE  = 3'd0;  // 空闲，等待全局进入 G_COMPUTE
    localparam U_SETUP = 3'd1;  // 准备当前项的分块索引
    localparam U_FEED  = 3'd2;  // 逐列送入数据
    localparam U_WAIT  = 3'd3;  // 等待计算完成
    localparam U_ACCUM = 3'd4;  // 结果入队（推送到写回流水线）
    localparam U_DONE  = 3'd5;  // 所有项计算完毕

    // ---- 全局状态机与计数器 ----
    reg [2:0]        g_state;          // 全局状态寄存器
    reg [COL_CNT_W-1:0] load_cnt;     // 加载列计数器
    reg [BIG_D-1:0]  load_we_oh;      // 加载写使能独热码（逐列移位）
    reg [COL_CNT_W-1:0] compress_cnt; // 压缩阶段列计数器
    reg [R_BANK_ADDR_W-1:0] clear_row_idx; // BRAM 清零行索引

    // ---- 计算单元 0 子状态机 ----
    reg [2:0]        u0_state;         // 单元 0 状态
    reg [TERM_W-1:0] u0_term;         // 单元 0 当前项索引
    reg [UNIT_D-1:0] u0_feed_cnt;     // 单元 0 送数计数器

    // ---- 计算单元 0 分块索引解码 ----
    wire [RBLOCK_W-1:0] u0_rblk;      // 单元 0 当前结果块索引
    wire [BLK_W_N-1:0]  u0_block_i;   // 单元 0 结果行块索引
    wire [BLK_W_D-1:0]  u0_block_j;   // 单元 0 结果列块索引
    wire [BLK_W_D-1:0]  u0_block_k;   // 单元 0 A 列块 / B 行块索引
    wire [BLK_W_D-1:0]  u0_block_l;   // 单元 0 B/C 列块索引

    // 单元 0: term 高位拼接 0 得到 rblk（偶数块分配给单元 0）
    assign u0_rblk    = {u0_term[TERM_W-1:INNER_W], 1'b0};
    assign u0_block_i = u0_rblk[BLK_W_D +: BLK_W_N];
    assign u0_block_j = u0_rblk[BLK_W_D-1:0];
    assign u0_block_k = u0_term[INNER_W-1:BLK_W_D];
    assign u0_block_l = u0_term[BLK_W_D-1:0];

    // ---- 计算单元 1 子状态机 ----
    reg [2:0]        u1_state;         // 单元 1 状态
    reg [TERM_W-1:0] u1_term;         // 单元 1 当前项索引
    reg [UNIT_D-1:0] u1_feed_cnt;     // 单元 1 送数计数器

    // ---- 计算单元 1 分块索引解码 ----
    wire [RBLOCK_W-1:0] u1_rblk;      // 单元 1 当前结果块索引
    wire [BLK_W_N-1:0]  u1_block_i;   // 单元 1 结果行块索引
    wire [BLK_W_D-1:0]  u1_block_j;   // 单元 1 结果列块索引
    wire [BLK_W_D-1:0]  u1_block_k;   // 单元 1 A 列块 / B 行块索引
    wire [BLK_W_D-1:0]  u1_block_l;   // 单元 1 B/C 列块索引

    // 单元 1: term 高位拼接 1 得到 rblk（奇数块分配给单元 1）
    assign u1_rblk    = {u1_term[TERM_W-1:INNER_W], 1'b1};
    assign u1_block_i = u1_rblk[BLK_W_D +: BLK_W_N];
    assign u1_block_j = u1_rblk[BLK_W_D-1:0];
    assign u1_block_k = u1_term[INNER_W-1:BLK_W_D];
    assign u1_block_l = u1_term[BLK_W_D-1:0];

    // ---- 大矩阵存储器（带扇出约束） ----
(* max_fanout = 50 *)    reg [BIG_N-1:0] a_mem [0:BIG_D-1];  // A 矩阵存储
(* max_fanout = 50 *)    reg [BIG_D-1:0] b_mem [0:BIG_D-1];  // B 矩阵存储
(* max_fanout = 50 *)    reg [BIG_D-1:0] c_mem [0:BIG_D-1];  // C 矩阵存储

    // ---- 计算单元 0 结果 FIFO（深度 2） ----
    reg [BLK_W_N-1:0] q0_bi [0:1];                            // 块行索引
    reg [BLK_W_D-1:0] q0_bj [0:1];                            // 块列索引
    reg [R_DATA_WIDTH*UNIT_N*UNIT_D-1:0] q0_data [0:1];       // 结果数据
    reg [0:0] q0_wptr, q0_rptr;                                // 读写指针
    reg [1:0] q0_count;                                        // FIFO 中数据计数

    // ---- 计算单元 1 结果 FIFO（深度 2） ----
    reg [BLK_W_N-1:0] q1_bi [0:1];                            // 块行索引
    reg [BLK_W_D-1:0] q1_bj [0:1];                            // 块列索引
    reg [R_DATA_WIDTH*UNIT_N*UNIT_D-1:0] q1_data [0:1];       // 结果数据
    reg [0:0] q1_wptr, q1_rptr;                                // 读写指针
    reg [1:0] q1_count;                                        // FIFO 中数据计数

    // ---- 行发射器：从 FIFO 中取出一个块结果，逐行送入写回流水线 ----
    reg                     act_valid;                         // 行发射器有效标志
    reg [BLK_W_N-1:0]       act_bi;                            // 当前块的行索引
    reg [BLK_W_D-1:0]       act_bj;                            // 当前块的列索引
    reg [R_DATA_WIDTH*UNIT_N*UNIT_D-1:0] act_data;             // 当前块的完整结果数据
    reg [ROW_W-1:0]         act_row;                           // 当前正在处理的行内偏移

    // ---- 写回流水线 S0 级：发起 BRAM 读请求 ----
    reg [R_BANKS-1:0]       s0_valid;                          // 各 bank 读请求有效
    reg [R_WORD_ADDR_W-1:0] s0_word_idx [0:R_BANKS-1];        // 各 bank 读字地址
    reg [STORE_W-1:0]       s0_add_lo [0:R_BANKS-1];          // 各 bank 低半字加数
    reg [STORE_W-1:0]       s0_add_hi [0:R_BANKS-1];          // 各 bank 高半字加数

    // ---- 写回流水线 S0_WAIT 级：等待 BRAM 读数据返回 ----
    reg [R_BANKS-1:0]       s0_wait_valid;                     // 各 bank 等待有效
    reg [R_WORD_ADDR_W-1:0] s0_wait_word_idx [0:R_BANKS-1];   // 各 bank 等待字地址
    reg [STORE_W-1:0]       s0_wait_add_lo [0:R_BANKS-1];     // 各 bank 等待低半字加数
    reg [STORE_W-1:0]       s0_wait_add_hi [0:R_BANKS-1];     // 各 bank 等待高半字加数

    // ---- 写回流水线 S1 级：执行加法 ----
    reg [R_BANKS-1:0]       s1_valid;                          // 各 bank 加法有效
    reg [R_WORD_ADDR_W-1:0] s1_word_idx [0:R_BANKS-1];        // 各 bank 加法字地址
    reg [31:0]              s1_old_word [0:R_BANKS-1];         // 各 bank 读回的旧数据
    reg [STORE_W-1:0]       s1_add_lo [0:R_BANKS-1];          // 各 bank 低半字加数
    reg [STORE_W-1:0]       s1_add_hi [0:R_BANKS-1];          // 各 bank 高半字加数

    // ---- 写回流水线 WB 级：将加法结果写回 BRAM ----
    reg [R_BANKS-1:0]       wb_valid;                          // 各 bank 写回有效
    reg [R_WORD_ADDR_W-1:0] wb_word_idx [0:R_BANKS-1];        // 各 bank 写回字地址
    reg [31:0]              wb_word [0:R_BANKS-1];             // 各 bank 写回数据

    // ---- 主 BRAM 端口 A（写）和端口 B（读）控制 ----
    reg [R_BANKS-1:0]       bank_ena;                          // 各 bank A 端口使能
    reg [R_BANKS-1:0]       bank_wea;                          // 各 bank A 端口写使能
    reg [R_BANK_ADDR_W-1:0] bank_addra [0:R_BANKS-1];         // 各 bank A 端口地址
    reg [31:0]              bank_dia [0:R_BANKS-1];            // 各 bank A 端口写入数据
    reg [R_BANKS-1:0]       bank_enb;                          // 各 bank B 端口使能
    reg [R_BANK_ADDR_W-1:0] bank_addrb [0:R_BANKS-1];         // 各 bank B 端口地址
    wire [31:0]             bank_dob [0:R_BANKS-1];            // 各 bank B 端口读出数据

    // ---- Shadow BRAM（LIF 膜电位存储），结构与主 BRAM 对称 ----
    reg [R_BANKS-1:0]       shadow_ena;                        // 各 shadow bank A 端口使能
    reg [R_BANKS-1:0]       shadow_wea;                        // 各 shadow bank A 端口写使能
    reg [R_BANK_ADDR_W-1:0] shadow_addra [0:R_BANKS-1];       // 各 shadow bank A 端口地址
    reg [31:0]              shadow_dia [0:R_BANKS-1];          // 各 shadow bank A 端口写入数据
    reg [R_BANKS-1:0]       shadow_enb;                        // 各 shadow bank B 端口使能
    reg [R_BANK_ADDR_W-1:0] shadow_addrb [0:R_BANKS-1];       // 各 shadow bank B 端口地址
    wire [31:0]             shadow_dob [0:R_BANKS-1];          // 各 shadow bank B 端口读出数据

    // ---- 其他控制寄存器 ----
    reg                     emit_sel;                          // FIFO 选择器：0 优先从 q0 取，1 优先从 q1 取
    reg                     done_pulse;                        // 完成脉冲（单拍）
    reg [31:0]              r_axi_rd_data_r;                   // AXI 读数据寄存器
    reg [R_BANK_W-1:0]      axi_bank_sel_dly;                  // AXI 读 bank 选择延迟一拍

    // ---- LIF 地址计算相关寄存器 ----
    reg [31:0]              fire_result [0:R_BANKS-1];         // LIF 发放结果（脉冲位）
    reg [R_BANK_ADDR_W-1:0] addr_iter;                         // LIF 地址迭代器
    reg [1:0]               addr_phase;                        // LIF 地址计算相位
    reg [31:0]              addr_result [0:R_BANKS-1];         // LIF 膜电位更新结果
    reg                     addr_done;                         // LIF 地址计算完成标志
    reg                     vmem_init_done;                    // 膜电位 BRAM 初始化完成标志

    // ---- 计算单元 0 接口信号 ----
    reg  [UNIT_N-1:0]                     u0_a_col;   // A 列数据
    reg  [UNIT_D-1:0]                     u0_b_col;   // B 列数据
    reg  [UNIT_D-1:0]                     u0_c_col;   // C 列数据
    reg                                   u0_start;   // 启动信号
    wire [R_DATA_WIDTH*UNIT_N*UNIT_D-1:0] u0_r_out;   // 结果输出
    wire                                  u0_done;    // 完成信号

    // ---- 计算单元 1 接口信号 ----
    reg  [UNIT_N-1:0]                     u1_a_col;   // A 列数据
    reg  [UNIT_D-1:0]                     u1_b_col;   // B 列数据
    reg  [UNIT_D-1:0]                     u1_c_col;   // C 列数据
    reg                                   u1_start;   // 启动信号
    wire [R_DATA_WIDTH*UNIT_N*UNIT_D-1:0] u1_r_out;   // 结果输出
    wire                                  u1_done;    // 完成信号

    // ---- 结果入队条件 ----
    // 计算单元在 U_ACCUM 状态时推送结果，但若当前 block_k 无有效数据则跳过
    wire u0_desc_push = (u0_state == U_ACCUM) && !((g_state == G_COMPUTE) && !blk_k_valid[u0_block_k]);
    wire u1_desc_push = (u1_state == U_ACCUM) && !((g_state == G_COMPUTE) && !blk_k_valid[u1_block_k]);

    // ---- 流水线空闲判断 ----
    // 所有 FIFO、行发射器和写回流水线各级都为空时认为流水线空闲
    wire all_pipe_empty = (q0_count == 0) && (q1_count == 0) && !act_valid
                       && (s0_valid == {R_BANKS{1'b0}})
                       && (s0_wait_valid == {R_BANKS{1'b0}})
                       && (s1_valid == {R_BANKS{1'b0}})
                       && (wb_valid == {R_BANKS{1'b0}});
    // 计算完成条件：两个单元都完成且流水线为空
    wire compute_done = (u0_state == U_DONE) && (u1_state == U_DONE) && all_pipe_empty;
    // BRAM 清零完成条件
    wire clear_done = (clear_row_idx == (TOTAL_R_WORDS / R_BANKS) - 1);

    // ---- A 矩阵列展平（用于稀疏压缩器） ----
    wire [BIG_N*BIG_D-1:0] a_cols_flat;
    genvar gfi;
    generate
        for (gfi = 0; gfi < BIG_D; gfi = gfi + 1) begin : gen_a_flat
            assign a_cols_flat[gfi*BIG_N +: BIG_N] = a_mem[gfi];
        end
    endgenerate

    // ---- 计算单元 0 实例 ----
    sparse_matmul_top #(
        .N(UNIT_N),
        .D(UNIT_D),
        .K_DATA_WIDTH(K_DATA_WIDTH),
        .R_DATA_WIDTH(R_DATA_WIDTH)
    ) u_unit_0 (
        .clk        (clk),
        .rst_n      (rst_n),
        .start      (u0_start),
        .a_col      (u0_a_col),
        .b_col      (u0_b_col),
        .c_col      (u0_c_col),
        .r_out_flat (u0_r_out),
        .r_valid    (),          // 未使用
        .done       (u0_done)
    );

    // ---- 计算单元 1 实例 ----
    sparse_matmul_top #(
        .N(UNIT_N),
        .D(UNIT_D),
        .K_DATA_WIDTH(K_DATA_WIDTH),
        .R_DATA_WIDTH(R_DATA_WIDTH)
    ) u_unit_1 (
        .clk        (clk),
        .rst_n      (rst_n),
        .start      (u1_start),
        .a_col      (u1_a_col),
        .b_col      (u1_b_col),
        .c_col      (u1_c_col),
        .r_out_flat (u1_r_out),
        .r_valid    (),          // 未使用
        .done       (u1_done)
    );

    // ---- 稀疏压缩器 ----
    wire [BIG_D-1:0]   lsc_col_valid;   // 各列有效性标志
    wire [BIG_D-1:0]   lsc_valid_cnt;   // 各列有效元素计数
    wire [COL_CNT_W-1:0] lsc_cnt;       // 压缩器使用的列计数器

    // 压缩器计数器选择：压缩阶段用 compress_cnt，空闲+start 时用 0，加载阶段用 load_cnt
    assign lsc_cnt = (g_state == G_COMPRESS) ? compress_cnt :
                     ((g_state == G_IDLE && start) ? {COL_CNT_W{1'b0}} : load_cnt);

    left_shift_compressor #(
        .N(BIG_N),
        .D(BIG_D)
    ) u_lsc (
        .clk              (clk),
        .rst_n            (rst_n),
        .compress_en      ((g_state == G_IDLE && start) || (g_state == G_LOAD) || (g_state == G_COMPRESS)),
        .cnt              (lsc_cnt),
        .a_cols_flat      (a_cols_flat),
        .col_valid        (lsc_col_valid),     // 各列有效性
        .col_zero         (),                   // 未使用
        .valid_cnt        (lsc_valid_cnt),      // 各列有效计数
        .permute_map      (),                   // 未使用
        .a_comp_cols_flat ()                    // 未使用
    );

    // ---- 分块级有效性标志 ----
    // 将列级有效性聚合为分块级：若某分块内任一列有效，则该分块有效
    reg [NUM_BLOCKS_D-1:0] blk_k_valid;
    integer bk;
    always @(*) begin
        for (bk = 0; bk < NUM_BLOCKS_D; bk = bk + 1)
            blk_k_valid[bk] = |lsc_col_valid[UNIT_D * bk +: UNIT_D];
    end

    // 输出压缩诊断信号
    assign comp_col_valid = lsc_col_valid;
    assign comp_valid_cnt = lsc_valid_cnt;
    assign comp_blk_valid = blk_k_valid;

    // ---- 结果 BRAM 实例化（主 BRAM + Shadow BRAM） ----
    // 主 BRAM 存储计算结果（或 LIF 发放脉冲），Shadow BRAM 存储 LIF 膜电位
    genvar gb;
    generate
        for (gb = 0; gb < R_BANKS; gb = gb + 1) begin : gen_r_banks
            // 主 BRAM：存储矩阵乘法累加结果
            matrix_bram #(
                .DATA_WIDTH(32),
                .ADDR_WIDTH(R_BANK_ADDR_W)
            ) u_r_bram (
                .clka  (clk),
                .ena   (bank_ena[gb]),
                .wea   (bank_wea[gb]),
                .addra (bank_addra[gb]),
                .dia   (bank_dia[gb]),
                .doa   (),                    // A 端口读出未使用
                .clkb  (clk),
                .enb   (bank_enb[gb]),
                .web   (1'b0),                // B 端口只读
                .addrb (bank_addrb[gb]),
                .dib   (32'b0),
                .dob   (bank_dob[gb])         // B 端口读出数据
            );
            // Shadow BRAM：存储 LIF 膜电位（仅 LIF 模式使用）
            matrix_bram #(
                .DATA_WIDTH(32),
                .ADDR_WIDTH(R_BANK_ADDR_W)
            ) u_r_shadow (
                .clka  (clk),
                .ena   (shadow_ena[gb]),
                .wea   (shadow_wea[gb]),
                .addra (shadow_addra[gb]),
                .dia   (shadow_dia[gb]),
                .doa   (),                    // A 端口读出未使用
                .clkb  (clk),
                .enb   (shadow_enb[gb]),
                .web   (1'b0),                // B 端口只读
                .addrb (shadow_addrb[gb]),
                .dib   (32'b0),
                .dob   (shadow_dob[gb])       // B 端口读出膜电位
            );
        end
    endgenerate

    // ---- 全局状态机 ----
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            g_state <= G_IDLE;
        else begin
            case (g_state)
                G_IDLE:     if (start) g_state <= G_LOAD;               // 启动加载
                G_LOAD:     if (load_cnt == BIG_D - 1) g_state <= G_COMPRESS; // 加载完成
                G_COMPRESS: if (compress_cnt == BIG_D - 1) g_state <= G_CLEAR; // 压缩完成
                G_CLEAR:    if (clear_done) g_state <= G_COMPUTE;       // 清零完成
                G_COMPUTE:  if (compute_done) begin                     // 计算完成
                                if (lif_en)
                                    g_state <= G_ADD_R;                // LIF 模式：进入膜电位更新
                                else
                                    g_state <= G_OUTPUT;               // 非 LIF 模式：直接输出
                            end
                G_ADD_R:    if (addr_done) g_state <= G_OUTPUT;         // 膜电位更新完成
                G_FIRE:     g_state <= G_OUTPUT;                        // 发放完成（预留）
                G_OUTPUT:   g_state <= G_IDLE;                          // 输出完成
                default:    g_state <= G_IDLE;
            endcase
        end
    end

    // ---- 加载列计数器 ----
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            load_cnt <= {COL_CNT_W{1'b0}};
        else if (g_state == G_IDLE) begin
            if (start)
                load_cnt <= {{(COL_CNT_W-1){1'b0}}, 1'b1};  // 从 1 开始
            else
                load_cnt <= {COL_CNT_W{1'b0}};
        end else if (g_state == G_LOAD)
            load_cnt <= load_cnt + 1'b1;
    end

    // ---- 加载写使能独热码移位 ----
    // 生成逐列写入的独热码，每拍左移一位
    always @(posedge clk) begin
        if (g_state == G_IDLE && start)
            load_we_oh <= {{(BIG_D-2){1'b0}}, 1'b1, 1'b0};  // 初始: bit[1]=1（第 1 列）
        else if (g_state == G_LOAD)
            load_we_oh <= {load_we_oh[BIG_D-2:0], 1'b0};     // 左移
        else
            load_we_oh <= {BIG_D{1'b0}};
    end

    // ---- 第 0 列数据写入（start 当拍） ----
    always @(posedge clk) begin
        if (g_state == G_IDLE && start) begin
            a_mem[0] <= a_col;
            b_mem[0] <= b_col;
            c_mem[0] <= c_col;
        end
    end

    // ---- 压缩阶段列计数器 ----
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            compress_cnt <= {COL_CNT_W{1'b0}};
        else if (g_state == G_COMPRESS)
            compress_cnt <= compress_cnt + 1'b1;
        else
            compress_cnt <= {COL_CNT_W{1'b0}};
    end

    // ---- BRAM 清零行索引 ----
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            clear_row_idx <= {R_BANK_ADDR_W{1'b0}};
        else if (g_state == G_CLEAR)
            clear_row_idx <= clear_row_idx + 1'b1;
        else
            clear_row_idx <= {R_BANK_ADDR_W{1'b0}};
    end

    // ---- 第 1~BIG_D-1 列数据写入（使用独热码使能） ----
    genvar gwi;
    generate
        for (gwi = 1; gwi < BIG_D; gwi = gwi + 1) begin : gen_mem_write
            always @(posedge clk) begin
                if (load_we_oh[gwi]) begin
                    a_mem[gwi] <= a_col;
                    b_mem[gwi] <= b_col;
                    c_mem[gwi] <= c_col;
                end
            end
        end
    endgenerate

    // ---- 分块跳过条件 ----
    // 若当前 block_k 对应的 A 子块全零，则跳过该分块的计算
    wire u0_blk_skip = (g_state == G_COMPUTE) && !blk_k_valid[u0_block_k];
    wire u1_blk_skip = (g_state == G_COMPUTE) && !blk_k_valid[u1_block_k];

    // ---- 计算单元 0 子状态机 ----
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            u0_state <= U_IDLE;
        else begin
            case (u0_state)
                U_IDLE:  if (g_state == G_COMPUTE) u0_state <= U_SETUP;  // 全局进入计算阶段
                U_SETUP: begin
                    if (u0_blk_skip) begin                                // 跳过全零分块
                        if (u0_term == TERMS_PER_UNIT - 1) u0_state <= U_DONE;
                        else u0_state <= U_SETUP;                         // 跳过后继续下一项
                    end else u0_state <= U_FEED;                          // 正常进入送数
                end
                U_FEED:  if (u0_feed_cnt == UNIT_D - 1) u0_state <= U_WAIT;  // 送数完成
                U_WAIT:  if (u0_done) u0_state <= U_ACCUM;              // 计算完成
                U_ACCUM: if (u0_term == TERMS_PER_UNIT - 1) u0_state <= U_DONE; // 所有项完成
                         else u0_state <= U_SETUP;                       // 继续下一项
                U_DONE:  if (g_state != G_COMPUTE) u0_state <= U_IDLE;  // 全局退出计算
                default: u0_state <= U_IDLE;
            endcase
        end
    end

    // ---- 计算单元 1 子状态机（与单元 0 对称） ----
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            u1_state <= U_IDLE;
        else begin
            case (u1_state)
                U_IDLE:  if (g_state == G_COMPUTE) u1_state <= U_SETUP;
                U_SETUP: begin
                    if (u1_blk_skip) begin
                        if (u1_term == TERMS_PER_UNIT - 1) u1_state <= U_DONE;
                        else u1_state <= U_SETUP;
                    end else u1_state <= U_FEED;
                end
                U_FEED:  if (u1_feed_cnt == UNIT_D - 1) u1_state <= U_WAIT;
                U_WAIT:  if (u1_done) u1_state <= U_ACCUM;
                U_ACCUM: if (u1_term == TERMS_PER_UNIT - 1) u1_state <= U_DONE;
                         else u1_state <= U_SETUP;
                U_DONE:  if (g_state != G_COMPUTE) u1_state <= U_IDLE;
                default: u1_state <= U_IDLE;
            endcase
        end
    end

    // ---- 计算单元 0 项索引计数器 ----
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            u0_term <= {TERM_W{1'b0}};
        else if (u0_state == U_IDLE)
            u0_term <= {TERM_W{1'b0}};
        else if (u0_state == U_SETUP && u0_blk_skip && u0_term < TERMS_PER_UNIT - 1)
            u0_term <= u0_term + 1'b1;  // 跳过时也递增
        else if (u0_state == U_ACCUM && u0_term < TERMS_PER_UNIT - 1)
            u0_term <= u0_term + 1'b1;  // 累加后递增
    end

    // ---- 计算单元 1 项索引计数器 ----
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            u1_term <= {TERM_W{1'b0}};
        else if (u1_state == U_IDLE)
            u1_term <= {TERM_W{1'b0}};
        else if (u1_state == U_SETUP && u1_blk_skip && u1_term < TERMS_PER_UNIT - 1)
            u1_term <= u1_term + 1'b1;
        else if (u1_state == U_ACCUM && u1_term < TERMS_PER_UNIT - 1)
            u1_term <= u1_term + 1'b1;
    end

    // ---- 计算单元 0 送数计数器 ----
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            u0_feed_cnt <= {UNIT_D{1'b0}};
        else if (u0_state == U_SETUP)
            u0_feed_cnt <= {UNIT_D{1'b0}};  // 每次准备时清零
        else if (u0_state == U_FEED)
            u0_feed_cnt <= u0_feed_cnt + 1'b1;
    end

    // ---- 计算单元 1 送数计数器 ----
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            u1_feed_cnt <= {UNIT_D{1'b0}};
        else if (u1_state == U_SETUP)
            u1_feed_cnt <= {UNIT_D{1'b0}};
        else if (u1_state == U_FEED)
            u1_feed_cnt <= u1_feed_cnt + 1'b1;
    end

    // ---- 计算单元 0 输入数据选择 ----
    // 根据分块索引从大矩阵中提取子块列数据
    always @(*) begin
        u0_a_col = {UNIT_N{1'b0}};
        u0_b_col = {UNIT_D{1'b0}};
        u0_c_col = {UNIT_D{1'b0}};
        u0_start = 1'b0;
        if (u0_state == U_FEED) begin
            u0_start = (u0_feed_cnt == {UNIT_D{1'b0}});  // 首拍发送 start
            // A 子块: A[i][k] 的第 feed_cnt 列
            u0_a_col = a_mem[UNIT_D * u0_block_k + u0_feed_cnt][UNIT_N * u0_block_i +: UNIT_N];
            // B 子块: B[k][l] 的第 feed_cnt 列
            u0_b_col = b_mem[UNIT_D * u0_block_k + u0_feed_cnt][UNIT_D * u0_block_l +: UNIT_D];
            // C 子块: C[j][l] 的第 feed_cnt 列
            u0_c_col = c_mem[UNIT_D * u0_block_j + u0_feed_cnt][UNIT_D * u0_block_l +: UNIT_D];
        end
    end

    // ---- 计算单元 1 输入数据选择（与单元 0 对称） ----
    always @(*) begin
        u1_a_col = {UNIT_N{1'b0}};
        u1_b_col = {UNIT_D{1'b0}};
        u1_c_col = {UNIT_D{1'b0}};
        u1_start = 1'b0;
        if (u1_state == U_FEED) begin
            u1_start = (u1_feed_cnt == {UNIT_D{1'b0}});
            u1_a_col = a_mem[UNIT_D * u1_block_k + u1_feed_cnt][UNIT_N * u1_block_i +: UNIT_N];
            u1_b_col = b_mem[UNIT_D * u1_block_k + u1_feed_cnt][UNIT_D * u1_block_l +: UNIT_D];
            u1_c_col = c_mem[UNIT_D * u1_block_j + u1_feed_cnt][UNIT_D * u1_block_l +: UNIT_D];
        end
    end

    // ---- 写回流水线主逻辑 ----
    // 包含: FIFO 写入/读取、行发射器、S0/S0_WAIT/S1/WB 流水线级、LIF 地址计算
    integer bn;
    integer row_abs;      // 绝对行号
    integer pair_base;    // 字对基址（列方向）
    integer elem_base;    // 元素基址（在块内数据中的偏移）
    reg [R_WORD_ADDR_W-1:0] widx;
    reg [31:0] old_word;
    reg [STORE_W-1:0] sum_lo;
    reg [STORE_W-1:0] sum_hi;
    reg               spike_lo;     // 低半字是否发放
    reg               spike_hi;     // 高半字是否发放
    reg signed [15:0] v_prev_lo;    // 低半字前一时刻膜电位
    reg signed [15:0] v_prev_hi;    // 高半字前一时刻膜电位
    reg signed [15:0] v_next_lo;    // 低半字更新后膜电位
    reg signed [15:0] v_next_hi;    // 高半字更新后膜电位
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            // 复位所有流水线寄存器
            q0_wptr <= 0; q0_rptr <= 0; q0_count <= 0;
            q1_wptr <= 0; q1_rptr <= 0; q1_count <= 0;
            act_valid <= 1'b0;
            act_bi <= {BLK_W_N{1'b0}};
            act_bj <= {BLK_W_D{1'b0}};
            act_data <= {R_DATA_WIDTH*UNIT_N*UNIT_D{1'b0}};
            act_row <= {ROW_W{1'b0}};
            s0_valid <= {R_BANKS{1'b0}};
            s0_wait_valid <= {R_BANKS{1'b0}};
            s1_valid <= {R_BANKS{1'b0}};
            wb_valid <= {R_BANKS{1'b0}};
            emit_sel <= 1'b0;
            done_pulse <= 1'b0;
            axi_bank_sel_dly <= {R_BANK_W{1'b0}};
            addr_iter <= {R_BANK_ADDR_W{1'b0}};
            addr_phase <= 2'd0;
            addr_done <= 1'b0;
            vmem_init_done <= 1'b0;
            for (bn = 0; bn < R_BANKS; bn = bn + 1) begin
                fire_result[bn] <= 32'd0;
                addr_result[bn] <= 32'd0;
            end
        end else begin
            done_pulse <= 1'b0;
            addr_done <= 1'b0;
            // AXI 读 bank 选择延迟一拍（匹配 BRAM 读延迟）
            if (r_axi_rd_en)
                axi_bank_sel_dly <= r_axi_rd_addr[R_BANK_W-1:0];

            // 新计算开始时清零流水线
            if (g_state == G_IDLE && start) begin
                q0_wptr <= 0; q0_rptr <= 0; q0_count <= 0;
                q1_wptr <= 0; q1_rptr <= 0; q1_count <= 0;
                act_valid <= 1'b0;
                s0_valid <= {R_BANKS{1'b0}};
                s0_wait_valid <= {R_BANKS{1'b0}};
                s1_valid <= {R_BANKS{1'b0}};
                wb_valid <= {R_BANKS{1'b0}};
                emit_sel <= 1'b0;
                addr_iter <= {R_BANK_ADDR_W{1'b0}};
                addr_phase <= 2'd0;
                addr_done <= 1'b0;
            end

            // BRAM 清零完成后标记膜电位初始化完成
            if (g_state == G_CLEAR && clear_done)
                vmem_init_done <= 1'b1;

            // LIF 地址计算阶段初始化
            if (g_state == G_ADD_R && addr_phase == 2'd0 && addr_iter == {R_BANK_ADDR_W{1'b0}}) begin
                addr_iter <= {R_BANK_ADDR_W{1'b0}};
                addr_phase <= 2'd0;
            end

            // ---- S1 → WB: 执行加法并生成写回数据 ----
            for (bn = 0; bn < R_BANKS; bn = bn + 1) begin
                if (s1_valid[bn]) begin
                    // 旧数据低半字 + 新加数低半字
                    sum_lo = s1_old_word[bn][15:0] + s1_add_lo[bn];
                    // 旧数据高半字 + 新加数高半字
                    sum_hi = s1_old_word[bn][31:16] + s1_add_hi[bn];
                    wb_valid[bn] <= 1'b1;
                    wb_word_idx[bn] <= s1_word_idx[bn];
                    wb_word[bn] <= {sum_hi, sum_lo};
                end else begin
                    wb_valid[bn] <= 1'b0;
                end
            end

            // ---- S0_WAIT → S1: 获取 BRAM 读出数据，推进到加法级 ----
            for (bn = 0; bn < R_BANKS; bn = bn + 1) begin
                if (s0_wait_valid[bn]) begin
                    s1_valid[bn] <= 1'b1;
                    s1_word_idx[bn] <= s0_wait_word_idx[bn];
                    // 前递优化：若 WB 级正要写同一地址，直接使用 WB 数据避免读旧值
                    if (wb_valid[bn] && wb_word_idx[bn] == s0_wait_word_idx[bn])
                        old_word = wb_word[bn];
                    else
                        old_word = bank_dob[bn];
                    s1_old_word[bn] <= old_word;
                    s1_add_lo[bn] <= s0_wait_add_lo[bn];
                    s1_add_hi[bn] <= s0_wait_add_hi[bn];
                end else begin
                    s1_valid[bn] <= 1'b0;
                end
                // S0 → S0_WAIT 流水线寄存器
                s0_wait_valid[bn] <= s0_valid[bn];
                s0_wait_word_idx[bn] <= s0_word_idx[bn];
                s0_wait_add_lo[bn] <= s0_add_lo[bn];
                s0_wait_add_hi[bn] <= s0_add_hi[bn];
                s0_valid[bn] <= 1'b0;  // S0 级每拍自动清零（由行发射器填充）
            end

            // ---- 计算单元结果入队 FIFO ----
            if (u0_desc_push && q0_count < 2) begin
                q0_bi[q0_wptr] <= u0_block_i;
                q0_bj[q0_wptr] <= u0_block_j;
                q0_data[q0_wptr] <= u0_r_out;
                q0_wptr <= q0_wptr + 1'b1;
                q0_count <= q0_count + 1'b1;
            end
            if (u1_desc_push && q1_count < 2) begin
                q1_bi[q1_wptr] <= u1_block_i;
                q1_bj[q1_wptr] <= u1_block_j;
                q1_data[q1_wptr] <= u1_r_out;
                q1_wptr <= q1_wptr + 1'b1;
                q1_count <= q1_count + 1'b1;
            end

            // ---- 行发射器：从 FIFO 取出块结果，逐行送入 S0 ----
            // 交替从 q0 和 q1 取数据，避免单侧饥饿
            if (!act_valid && g_state == G_COMPUTE && !u0_desc_push && !u1_desc_push) begin
                if (q0_count != 0 && (q1_count == 0 || !emit_sel)) begin
                    // 从 q0 取数据
                    act_valid <= 1'b1;
                    act_bi <= q0_bi[q0_rptr];
                    act_bj <= q0_bj[q0_rptr];
                    act_data <= q0_data[q0_rptr];
                    act_row <= {ROW_W{1'b0}};
                    q0_rptr <= q0_rptr + 1'b1;
                    q0_count <= q0_count - 1'b1;
                    emit_sel <= 1'b1;  // 下次优先从 q1 取
                end else if (q1_count != 0) begin
                    // 从 q1 取数据
                    act_valid <= 1'b1;
                    act_bi <= q1_bi[q1_rptr];
                    act_bj <= q1_bj[q1_rptr];
                    act_data <= q1_data[q1_rptr];
                    act_row <= {ROW_W{1'b0}};
                    q1_rptr <= q1_rptr + 1'b1;
                    q1_count <= q1_count - 1'b1;
                    emit_sel <= 1'b0;  // 下次优先从 q0 取
                end
            end

            // ---- 行发射器 → S0：将当前行数据拆分到各 bank ----
            if (act_valid) begin
                row_abs = UNIT_N * act_bi + act_row;       // 全局行号
                pair_base = (UNIT_D * act_bj) >> 1;        // 列起始字对偏移
                elem_base = act_row * UNIT_D;               // 块内数据行偏移
                for (bn = 0; bn < R_BANKS; bn = bn + 1) begin
                    // 计算该 bank 对应的 BRAM 字地址
                    widx = row_abs * WORDS_PER_ROW + pair_base + bn;
                    s0_valid[bn] <= 1'b1;
                    s0_word_idx[bn] <= widx;
                    // 低半字加数：符号扩展到 STORE_W 位
                    s0_add_lo[bn] <= {{(STORE_W-R_DATA_WIDTH){act_data[(elem_base + (2*bn))*R_DATA_WIDTH + R_DATA_WIDTH-1]}},
                                      act_data[(elem_base + (2*bn)) * R_DATA_WIDTH +: R_DATA_WIDTH]};
                    // 高半字加数：符号扩展到 STORE_W 位
                    s0_add_hi[bn] <= {{(STORE_W-R_DATA_WIDTH){act_data[(elem_base + (2*bn+1))*R_DATA_WIDTH + R_DATA_WIDTH-1]}},
                                      act_data[(elem_base + (2*bn+1)) * R_DATA_WIDTH +: R_DATA_WIDTH]};
                end
                // 行内偏移递增，处理完 UNIT_N 行后释放行发射器
                if (act_row == UNIT_N - 1)
                    act_valid <= 1'b0;
                else
                    act_row <= act_row + 1'b1;
            end

            // ---- LIF 神经元地址计算阶段 ----
            // 三拍流水线: phase 0 发起读 → phase 1 计算膜电位更新 → phase 2 写回
            if (g_state == G_ADD_R) begin
                case (addr_phase)
                    2'd0: begin
                        // Phase 0: 发起 BRAM 读请求（在组合逻辑中处理）
                        addr_phase <= 2'd1;
                    end
                    2'd1: begin
                        // Phase 1: 读取主 BRAM（当前输入）和 Shadow BRAM（前一膜电位），
                        //          计算 LIF 更新: v_next = v_prev >>> tau_m + input
                        for (bn = 0; bn < R_BANKS; bn = bn + 1) begin
                            // 膜电位衰减: v_prev >>> tau_m（若 tau_m=0 则不衰减）
                            v_prev_hi = (lif_tau_m == 0) ? $signed(shadow_dob[bn][31:16]) : ($signed(shadow_dob[bn][31:16]) >>> lif_tau_m[4:0]);
                            v_prev_lo = (lif_tau_m == 0) ? $signed(shadow_dob[bn][15:0])  : ($signed(shadow_dob[bn][15:0])  >>> lif_tau_m[4:0]);
                            // 膜电位更新: v_next = v_prev_decayed + input
                            v_next_hi = v_prev_hi + $signed(bank_dob[bn][31:16]);
                            v_next_lo = v_prev_lo + $signed(bank_dob[bn][15:0]);
                            // 发放判断: v_next >= v_th 则发放
                            spike_hi = (v_next_hi >= $signed(lif_v_th));
                            spike_lo = (v_next_lo >= $signed(lif_v_th));
                            // 膜电位结果: 发放则重置为 v_reset，否则保持 v_next
                            addr_result[bn] <= {spike_hi ? $signed(lif_v_reset) : v_next_hi,
                                                spike_lo ? $signed(lif_v_reset) : v_next_lo};
                            // 发放脉冲结果: 仅在对应位标记脉冲
                            fire_result[bn] <= {15'd0, spike_hi, 15'd0, spike_lo};
                        end
                        addr_phase <= 2'd2;
                    end
                    2'd2: begin
                        // Phase 2: 写回结果，推进地址迭代器
                        if (addr_iter == (TOTAL_R_WORDS / R_BANKS) - 1)
                            addr_done <= 1'b1;  // 所有地址处理完毕
                        else
                            addr_iter <= addr_iter + 1'b1;
                        addr_phase <= 2'd0;
                    end
                    default: addr_phase <= 2'd0;
                endcase
            end

            // 输出阶段产生完成脉冲
            if (g_state == G_OUTPUT)
                done_pulse <= 1'b1;
        end
    end

    // ---- BRAM 端口仲裁（组合逻辑） ----
    // 优先级: AXI 写 > G_CLEAR > G_ADD_R > 写回流水线(WB)
    // 读端口优先级: G_ADD_R 读 > S0 读 > AXI 读
    always @(*) begin
        for (bn = 0; bn < R_BANKS; bn = bn + 1) begin
            // 默认值：所有端口禁用
            bank_ena[bn] = 1'b0;
            bank_wea[bn] = 1'b0;
            bank_addra[bn] = {R_BANK_ADDR_W{1'b0}};
            bank_dia[bn] = 32'b0;
            bank_enb[bn] = 1'b0;
            bank_addrb[bn] = {R_BANK_ADDR_W{1'b0}};

            shadow_ena[bn] = 1'b0;
            shadow_wea[bn] = 1'b0;
            shadow_addra[bn] = {R_BANK_ADDR_W{1'b0}};
            shadow_dia[bn] = 32'b0;
            shadow_enb[bn] = 1'b0;
            shadow_addrb[bn] = {R_BANK_ADDR_W{1'b0}};

            // 优先级 1: AXI 外部写入
            if (r_axi_wr_en && (r_axi_wr_addr[R_BANK_W-1:0] == bn[R_BANK_W-1:0])) begin
                bank_ena[bn] = 1'b1;
                bank_wea[bn] = 1'b1;
                bank_addra[bn] = r_axi_wr_addr[R_WORD_ADDR_W-1:R_BANK_W];
                bank_dia[bn] = r_axi_wr_data;
            end
            // 优先级 2: BRAM 清零阶段
            else if (g_state == G_CLEAR) begin
                bank_ena[bn] = 1'b1;
                bank_wea[bn] = 1'b1;
                bank_addra[bn] = clear_row_idx;
                bank_dia[bn] = 32'b0;  // 写入全零
                // LIF 模式下同时清零 Shadow BRAM
                if (lif_en && !vmem_init_done) begin
                    shadow_ena[bn] = 1'b1;
                    shadow_wea[bn] = 1'b1;
                    shadow_addra[bn] = clear_row_idx;
                    shadow_dia[bn] = 32'b0;
                end
            end
            // 优先级 3: LIF 膜电位写回阶段
            else if (g_state == G_ADD_R && addr_phase == 2'd2) begin
                // Shadow BRAM 写入更新后的膜电位
                shadow_ena[bn] = 1'b1;
                shadow_wea[bn] = 1'b1;
                shadow_addra[bn] = addr_iter;
                shadow_dia[bn] = addr_result[bn];
                // 主 BRAM 写入发放脉冲结果
                bank_ena[bn] = 1'b1;
                bank_wea[bn] = 1'b1;
                bank_addra[bn] = addr_iter;
                bank_dia[bn] = fire_result[bn];
            end
            // 优先级 4: 写回流水线累加结果
            else begin
                bank_ena[bn] = wb_valid[bn];
                bank_wea[bn] = wb_valid[bn];
                bank_addra[bn] = wb_word_idx[bn][R_WORD_ADDR_W-1:R_BANK_W];
                bank_dia[bn] = wb_word[bn];
            end

            // ---- B 端口（读）仲裁 ----
            // 优先级 1: LIF 地址计算读请求
            if (g_state == G_ADD_R && addr_phase == 2'd0) begin
                bank_enb[bn] = 1'b1;
                bank_addrb[bn] = addr_iter;
                shadow_enb[bn] = 1'b1;
                shadow_addrb[bn] = addr_iter;
            end
            // 优先级 2: 写回流水线 S0 级读请求
            else if (s0_valid[bn]) begin
                bank_enb[bn] = 1'b1;
                bank_addrb[bn] = s0_word_idx[bn][R_WORD_ADDR_W-1:R_BANK_W];
            end
            // 优先级 3: AXI 外部读取
            else if (r_axi_rd_en && (r_axi_rd_addr[R_BANK_W-1:0] == bn[R_BANK_W-1:0])) begin
                bank_enb[bn] = 1'b1;
                bank_addrb[bn] = r_axi_rd_addr[R_WORD_ADDR_W-1:R_BANK_W];
            end
        end

        // ---- AXI 读数据选择 ----
        // 根据延迟一拍的 bank 选择信号从对应 bank 读出数据
        r_axi_rd_data_r = 32'b0;
        for (bn = 0; bn < R_BANKS; bn = bn + 1)
            if (axi_bank_sel_dly == bn[R_BANK_W-1:0])
                r_axi_rd_data_r = bank_dob[bn];
    end

    // ---- 输出信号赋值 ----
    assign r_axi_rd_data = r_axi_rd_data_r;
    assign r_valid = done_pulse;
    assign done    = done_pulse;
    assign state   = g_state;

endmodule
