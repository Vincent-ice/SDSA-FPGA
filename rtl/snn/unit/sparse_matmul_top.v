// ============================================================================
// 模块名称: sparse_matmul_top
// 功能描述: 稀疏矩阵乘法顶层模块
//           计算 R = A * (B^T * C)，其中:
//           - A 是 N×D 的稀疏二值矩阵（0/1）
//           - B 是 D×D 的二值矩阵
//           - C 是 D×D 的二值矩阵
//           - K = B^T * C 为中间结果（D×D 矩阵，K_DATA_WIDTH 位宽）
//           - R = A * K 为最终结果（N×D 矩阵，R_DATA_WIDTH 位宽）
//
// 计算流程:
//   1. S_LOAD:      逐列加载 A、B、C 矩阵到片上存储
//   2. S_DETECT:    检测 A 矩阵各列是否全零（稀疏压缩预处理）
//   3. S_COMPRESS_K: 脉动阵列计算 K = B^T * C，同时记录 A 的非零元素索引
//   4. S_COMPUTE_R:  利用外积法计算 R = A * K，仅对 A 中非零行进行计算
//
// 关键优化: 利用 A 的稀疏性跳过全零列，减少计算量
// ============================================================================

`include "sparse_matmul_defines.vh"

module sparse_matmul_top #(
    parameter N = 8,            // A 矩阵的行数
    parameter D = 8,            // A 矩阵的列数 / B、C 矩阵的维度
    parameter K_DATA_WIDTH = 8, // 中间结果 K 矩阵的数据位宽
    parameter R_DATA_WIDTH = 16 // 最终结果 R 矩阵的数据位宽
) (
    input  wire                             clk,       // 系统时钟
    input  wire                             rst_n,     // 异步低电平复位
    input  wire                             start,     // 计算启动信号，高电平有效
    input  wire [N-1:0]                     a_col,     // A 矩阵当前输入列（逐列输入）
    input  wire [D-1:0]                     b_col,     // B 矩阵当前输入列（逐列输入）
    input  wire [D-1:0]                     c_col,     // C 矩阵当前输入列（逐列输入）
    output wire [R_DATA_WIDTH*N*D-1:0]      r_out_flat,// R 结果矩阵，展平输出
    output wire                             r_valid,   // R 结果有效信号
    output wire                             done       // 计算完成信号
);

    // 索引位宽，用于计数器
    localparam IDX_W = $clog2(D);

    // ---- 状态机与计数器信号 ----
    wire [3:0]   state;  // 当前状态（由 matmul_ctrl 模块驱动）
    wire [D-1:0] cnt;    // 当前列计数器（由 matmul_ctrl 模块驱动）

    // ---- 输入存储器展平信号 ----
    wire [N*D-1:0] a_mem_flat;  // A 矩阵存储器展平（N 行 × D 列）
    wire [D*D-1:0] b_mem_flat;  // B 矩阵存储器展平（D 行 × D 列）
    wire [D*D-1:0] c_mem_flat;  // C 矩阵存储器展平（D 行 × D 列）

    // ---- 稀疏压缩信号 ----
    wire [D-1:0] col_zero;   // 各列是否全零标志（1 表示该列 A 全为零）
    wire [D-1:0] valid_mask; // 有效列掩码
    wire [D-1:0] valid_cnt;  // 有效列计数

    // ---- 脉动阵列与外积计算信号 ----
    wire [K_DATA_WIDTH*D*D-1:0]  k_flat;  // K = B^T * C 中间结果展平
    wire [R_DATA_WIDTH*N*D-1:0]  r_flat;  // R = A * K 最终结果展平

    // ---- 脉动阵列控制信号 ----
    wire [D-1:0] sa_b_data;  // 送入脉动阵列的 B 行数据
    wire [D-1:0] sa_c_data;  // 送入脉动阵列的 C 行数据
    wire         sa_calc_en; // 脉动阵列计算使能
    wire         sa_clear;   // 脉动阵列清零信号

    // ---- 外积计算控制信号 ----
    wire         op_calc_en;           // 外积计算使能
    wire         op_clear;             // 外积清零信号
    reg  [N-1:0] op_a_col;            // 当前参与外积的 A 列掩码（1 表示该行非零）
    reg  [K_DATA_WIDTH*N*D-1:0] op_k_rows_flat; // 当前参与外积的 K 行数据展平

    // ---- 稀疏索引存储 ----
    // row_nnz[rm]: A 矩阵第 rm 行的非零元素个数
    reg [D-1:0] row_nnz [0:N-1];
    // row_lsc_kidx[rm*D + idx]: A 矩阵第 rm 行第 idx 个非零元素对应的 K 矩阵列索引
    reg [D-1:0] row_lsc_kidx [0:N*D-1];
    // max_nnz: 所有行中最大的非零元素个数，决定外积迭代次数
    reg [D-1:0] max_nnz;

    // ---- 稀疏索引构建逻辑 ----
    // 在 S_DETECT 状态清零索引，在 S_COMPRESS_K 状态逐列扫描 A 矩阵，
    // 记录每行非零元素的位置（即对应的 K 矩阵列索引）
    integer rm;
    reg [D-1:0] next_nnz;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            max_nnz <= {D{1'b0}};
            for (rm = 0; rm < N; rm = rm + 1)
                row_nnz[rm] <= {D{1'b0}};
        end else if (state == `S_DETECT) begin
            // 检测阶段：清零所有索引计数
            max_nnz <= {D{1'b0}};
            for (rm = 0; rm < N; rm = rm + 1)
                row_nnz[rm] <= {D{1'b0}};
        end else if (state == `S_COMPRESS_K && !col_zero[cnt]) begin
            // 压缩阶段：对非全零列，记录 A 中非零元素对应的 K 列索引
            for (rm = 0; rm < N; rm = rm + 1) begin
                if (a_mem_flat[cnt * N + rm]) begin
                    // A[rm][cnt] = 1，记录该非零位置对应的 K 矩阵列索引
                    row_lsc_kidx[rm * D + row_nnz[rm]] <= cnt;
                    next_nnz = row_nnz[rm] + 1'b1;
                    row_nnz[rm] <= next_nnz;
                    // 更新最大非零元素个数
                    if (next_nnz > max_nnz)
                        max_nnz <= next_nnz;
                end
            end
        end
    end

    // ---- 外积数据通路：组合逻辑 ----
    // 根据 cnt（当前迭代索引）从 K 矩阵中选取对应列的数据，
    // 构建外积计算所需的 a_col 掩码和 k_rows 数据
    integer om, kn;
    reg [D-1:0] k_idx;
    always @(*) begin
        op_a_col = {N{1'b0}};
        op_k_rows_flat = {K_DATA_WIDTH*N*D{1'b0}};
        for (om = 0; om < N; om = om + 1) begin
            if (state == `S_COMPUTE_R && cnt < row_nnz[om]) begin
                // 第 om 行仍有未处理的非零元素
                op_a_col[om] = 1'b1;  // 标记该行参与外积
                k_idx = row_lsc_kidx[om * D + cnt]; // 获取对应的 K 矩阵列索引
                // 从 K 矩阵中提取第 k_idx 列的 D 个元素
                for (kn = 0; kn < D; kn = kn + 1) begin
                    op_k_rows_flat[(om*D+kn)*K_DATA_WIDTH +: K_DATA_WIDTH] =
                        k_flat[(k_idx*D+kn)*K_DATA_WIDTH +: K_DATA_WIDTH];
                end
            end
        end
    end

    // ---- 状态机控制模块 ----
    // 管理 S_LOAD → S_DETECT → S_COMPRESS_K → S_COMPUTE_R 的状态流转和计数
    matmul_ctrl #(
        .D(D)
    ) u_ctrl (
        .clk       (clk),
        .rst_n     (rst_n),
        .start     (start),
        .max_nnz   (max_nnz),    // 最大非零元素个数，决定 S_COMPUTE_R 迭代次数
        .state     (state),
        .cnt       (cnt),
        .r_valid   (r_valid),
        .done      (done)
    );

    // ---- 输入存储模块 ----
    // 在 S_LOAD 阶段逐列接收并存储 A、B、C 矩阵
    input_storage #(
        .N(N),
        .D(D)
    ) u_input_storage (
        .clk        (clk),
        .rst_n      (rst_n),
        .state      (state),
        .cnt        (cnt),
        .start      (start),
        .a_col      (a_col),
        .b_col      (b_col),
        .c_col      (c_col),
        .a_mem_flat (a_mem_flat),
        .b_mem_flat (b_mem_flat),
        .c_mem_flat (c_mem_flat)
    );

    // ---- 稀疏压缩模块 ----
    // 检测 A 矩阵各列是否全零，生成列有效性信息
    sparse_compressor #(
        .N(N),
        .D(D)
    ) u_compressor (
        .clk              (clk),
        .rst_n            (rst_n),
        .detect_en        (state == `S_DETECT),   // 检测使能
        .compress_en      (state == `S_COMPRESS_K), // 压缩使能
        .cnt              (cnt),
        .a_mem_0_flat     (a_mem_flat),
        .col_zero         (col_zero),    // 列全零标志
        .valid_mask       (valid_mask),  // 有效列掩码
        .valid_cnt        (valid_cnt)    // 有效列计数
    );

    // ---- 脉动阵列 B 数据提取 ----
    // 从 B 矩阵存储器中按列提取数据，送入脉动阵列
    genvar gi;
    generate
        for (gi = 0; gi < D; gi = gi + 1) begin : gen_b_data
            assign sa_b_data[gi] = b_mem_flat[gi*D + cnt];
        end
    endgenerate

    // ---- 脉动阵列 C 数据提取 ----
    // 从 C 矩阵存储器中按列提取数据，送入脉动阵列
    generate
        for (gi = 0; gi < D; gi = gi + 1) begin : gen_c_data
            assign sa_c_data[gi] = c_mem_flat[gi*D + cnt];
        end
    endgenerate

    // 脉动阵列在 S_COMPRESS_K 阶段计算 K = B^T * C
    assign sa_calc_en = (state == `S_COMPRESS_K);
    // 在加载和检测阶段清零脉动阵列累加器
    assign sa_clear   = (state == `S_LOAD) || (state == `S_DETECT);

    // ---- 脉动阵列模块 ----
    // 计算 K = B^T * C，输出 D×D 的 K 矩阵
    systolic_array #(
        .D(D),
        .DATA_WIDTH(K_DATA_WIDTH)
    ) u_systolic_array (
        .clk        (clk),
        .rst_n      (rst_n),
        .clear      (sa_clear),
        .calc_en    (sa_calc_en),
        .b_data     (sa_b_data),     // B 矩阵数据输入
        .c_data     (sa_c_data),     // C 矩阵数据输入
        .row_en     (~col_zero),     // 行使能：非全零列才参与计算
        .k_out_flat (k_flat)         // K 矩阵结果输出
    );

    // 外积在 S_COMPUTE_R 阶段计算 R = A * K
    assign op_calc_en = (state == `S_COMPUTE_R) && (cnt < max_nnz);
    // 在加载、检测和压缩阶段清零外积累加器
    assign op_clear   = (state == `S_LOAD) || (state == `S_DETECT)
                      || (state == `S_COMPRESS_K);

    // ---- 外积模块 ----
    // 利用外积法计算 R = A * K，仅对 A 中非零行进行计算
    outer_product #(
        .N(N),
        .D(D),
        .K_DATA_WIDTH(K_DATA_WIDTH),
        .R_DATA_WIDTH(R_DATA_WIDTH)
    ) u_outer_product (
        .clk         (clk),
        .rst_n       (rst_n),
        .clear       (op_clear),
        .calc_en     (op_calc_en),
        .a_col       (op_a_col),        // A 矩阵非零行掩码
        .k_rows_flat (op_k_rows_flat),  // 对应的 K 矩阵行数据
        .r_out_flat  (r_flat)           // R 矩阵结果输出
    );

    // 输出结果连接
    assign r_out_flat = r_flat;

endmodule
