// ============================================================================
// 模块名称: sparse_compressor
// 功能描述: 稀疏压缩器，在零列检测的基础上对矩阵进行稀疏压缩。
//          先调用 zero_col_detector 检测全零列，再在 compress_en 有效时
//          逐列扫描，跳过零列，将非零列紧凑排列到压缩存储中，
//          同时记录置换映射和有效掩码，用于后续解压缩还原。
// 参数说明:
//   N - 每列的数据位宽（即单个元素的位宽）
//   D - 矩阵列数
// ============================================================================
module sparse_compressor #(
    parameter N = 8,    // 单个元素位宽
    parameter D = 8     // 矩阵列数
) (
    input  wire             clk,            // 时钟信号
    input  wire             rst_n,          // 异步复位，低有效
    input  wire             detect_en,      // 零列检测使能，同时用于初始化压缩状态
    input  wire             compress_en,    // 压缩使能信号，逐列压缩时有效
    input  wire [D-1:0]     cnt,            // 当前处理的列索引（独热码）
    input  wire [N*D-1:0]   a_mem_0_flat,   // 展平的矩阵数据，共 D 列每列 N 位
    output wire [D-1:0]     col_zero,       // 零列标志向量，来自零列检测器
    output reg  [D-1:0]     valid_mask,     // 有效列掩码，bit[i]=1 表示第 i 列为非零列
    output reg  [D-1:0]     valid_cnt       // 当前已压缩的非零列计数
);

    // 按列拆分后的本地数组，a_mem_0_local[i] 对应第 i 列的 N 位数据
    wire [N-1:0] a_mem_0_local [D-1:0];

    // 将展平数据按列拆分到本地数组中
    genvar gi;
    generate
        for (gi = 0; gi < D; gi = gi + 1) begin : gen_unpack_a
            assign a_mem_0_local[gi] = a_mem_0_flat[gi*N +: N];
        end
    endgenerate

    // 实例化零列检测器，检测矩阵中哪些列为全零列
    zero_col_detector #(
        .N(N),
        .D(D)
    ) u_zero_col_detector (
        .clk          (clk),
        .rst_n        (rst_n),
        .detect_en    (detect_en),
        .a_mem_0_flat (a_mem_0_flat),
        .col_zero     (col_zero)
    );

    // 置换映射表：permute_map_r[压缩后位置] = 原始列索引，用于解压缩时还原列顺序
    reg [D-1:0] permute_map_r [D-1:0];
    // 压缩后的矩阵存储：a_comp_mem_r[压缩后位置] = 原始列数据
    reg [N-1:0] a_comp_mem_r  [D-1:0];

    integer p;

    // 压缩主逻辑：复位/检测初始化/逐列压缩
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            // 复位：清零所有压缩状态
            valid_mask  <= {D{1'b0}};
            valid_cnt   <= {D{1'b0}};
            for (p = 0; p < D; p = p + 1) begin
                permute_map_r[p] <= {D{1'b0}};
                a_comp_mem_r[p]  <= {N{1'b0}};
            end
        end else if (detect_en) begin
            // 检测使能有效时，初始化压缩状态（准备新一轮压缩）
            valid_mask  <= {D{1'b0}};
            valid_cnt   <= {D{1'b0}};
            for (p = 0; p < D; p = p + 1) begin
                permute_map_r[p] <= {D{1'b0}};
                a_comp_mem_r[p]  <= {N{1'b0}};
            end
        end else if (compress_en) begin
            // 压缩使能有效时，处理当前列 cnt
            if (!col_zero[cnt]) begin
                // 当前列非零：将其紧凑存入压缩存储
                permute_map_r[valid_cnt] <= cnt;                    // 记录原始列索引到置换映射
                valid_mask[cnt]          <= 1'b1;                   // 标记该列为有效非零列
                a_comp_mem_r[valid_cnt]  <= a_mem_0_local[cnt];    // 将非零列数据存入压缩位置
                valid_cnt                <= valid_cnt + 1'b1;      // 非零列计数加一
            end
            // 当前列为零时跳过，不写入压缩存储
        end
    end

endmodule
