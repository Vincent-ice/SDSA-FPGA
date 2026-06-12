// ============================================================================
// 模块名称: left_shift_compressor
// 功能描述: 左移压缩器，将矩阵中的非零列向左紧凑排列，实现稀疏压缩。
//          与 sparse_compressor 不同，本模块使用二进制列计数器逐列扫描，
//          在 cnt==0 时初始化压缩状态，后续逐列判断零/非零并左移排列。
//          输出压缩后的列数据、置换映射、零列标志和有效列掩码。
// 参数说明:
//   N - 每列的数据位宽（即单个元素的位宽）
//   D - 矩阵列数
// ============================================================================
module left_shift_compressor #(
    parameter N = 32,   // 单个元素位宽
    parameter D = 32    // 矩阵列数
) (
    input  wire                     clk,                // 时钟信号
    input  wire                     rst_n,              // 异步复位，低有效
    input  wire                     compress_en,        // 压缩使能信号
    input  wire [((D <= 1) ? 1 : $clog2(D))-1:0] cnt,  // 当前处理的列索引（二进制）
    input  wire [N*D-1:0]           a_cols_flat,        // 展平的矩阵列数据，共 D 列每列 N 位
    output reg  [D-1:0]             col_valid,          // 有效列掩码，bit[i]=1 表示第 i 列非零
    output wire [D-1:0]             col_zero,           // 零列标志向量，bit[i]=1 表示第 i 列全零
    output reg  [D-1:0]             valid_cnt,          // 已压缩的非零列计数（独热码形式）
    output wire [D*D-1:0]           permute_map,        // 置换映射表（展平），用于解压缩还原列顺序
    output wire [N*D-1:0]           a_comp_cols_flat    // 压缩后的列数据（展平）
);
    // 列计数器位宽，处理 D<=1 的边界情况
    localparam CNT_W = (D <= 1) ? 1 : $clog2(D);
    // 压缩后的列数据寄存器：a_comp_col_r[压缩后位置] = 原始列数据
    reg [N-1:0] a_comp_col_r [D-1:0];
    // 置换映射寄存器：permute_map_r[压缩后位置] = 原始列索引（独热码）
    reg [D-1:0] permute_map_r [D-1:0];
    // 零列标志寄存器
    reg [D-1:0] col_zero_r;
    // 非零列写入位置索引（二进制），指向压缩存储中下一个可用位置
    reg [CNT_W-1:0] valid_cnt_idx;
    // 当前列数据
    wire [N-1:0] cur_col;
    // 当前列是否全零的判断结果
    wire         cur_zero;

    // 从展平数据中提取当前列（由 cnt 索引）
    assign cur_col  = a_cols_flat[cnt*N +: N];
    // 判断当前列是否全零
    assign cur_zero = (cur_col == {N{1'b0}});
    // 输出零列标志
    assign col_zero = col_zero_r;

    integer p;
    // 压缩主逻辑：复位 / 首列初始化 / 后续列压缩
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            // 复位：清零所有状态
            col_valid <= {D{1'b0}};
            col_zero_r <= {D{1'b0}};
            valid_cnt <= {D{1'b0}};
            valid_cnt_idx <= {CNT_W{1'b0}};
            for (p = 0; p < D; p = p + 1) begin
                a_comp_col_r[p] <= {N{1'b0}};
                permute_map_r[p] <= {D{1'b0}};
            end
        end else if (compress_en && cnt == {CNT_W{1'b0}}) begin
            // 首列（cnt==0）：初始化压缩状态并处理第 0 列
            col_valid <= {D{1'b0}};
            col_zero_r <= {D{1'b0}};
            valid_cnt <= {D{1'b0}};
            valid_cnt_idx <= {CNT_W{1'b0}};
            for (p = 0; p < D; p = p + 1) begin
                a_comp_col_r[p] <= {N{1'b0}};
                permute_map_r[p] <= {D{1'b0}};
            end
            // 记录第 0 列的零/非零状态
            col_zero_r[cnt] <= cur_zero;
            if (!cur_zero) begin
                // 第 0 列非零：写入压缩位置 0
                col_valid[cnt] <= 1'b1;
                a_comp_col_r[0] <= cur_col;
                permute_map_r[0] <= cnt;
                valid_cnt <= {{(D-1){1'b0}}, 1'b1};          // 独热码：bit0=1
                valid_cnt_idx <= {{(CNT_W-1){1'b0}}, 1'b1};  // 二进制索引：1
            end
        end else if (compress_en) begin
            // 后续列：记录当前列的零/非零状态
            col_zero_r[cnt] <= cur_zero;
            if (!cur_zero) begin
                // 当前列非零：写入压缩存储的下一个可用位置
                col_valid[cnt] <= 1'b1;
                a_comp_col_r[valid_cnt_idx] <= cur_col;       // 存入压缩列数据
                permute_map_r[valid_cnt_idx] <= cnt;          // 记录原始列索引
                valid_cnt_idx <= valid_cnt_idx + 1'b1;        // 写入位置索引加一
                valid_cnt <= valid_cnt_idx + 1'b1;            // 更新非零列计数（独热码）
            end
            // 当前列为零时跳过，不写入压缩存储
        end
    end

    // 将压缩后的列数据数组展平为位向量输出
    genvar fj, fk;
    generate
        for (fj = 0; fj < D; fj = fj + 1) begin : gen_flat_comp
            assign a_comp_cols_flat[fj*N +: N] = a_comp_col_r[fj];
        end
    endgenerate

    // 将置换映射数组展平为位向量输出
    generate
        for (fk = 0; fk < D; fk = fk + 1) begin : gen_flat_permute
            assign permute_map[fk*D +: D] = permute_map_r[fk];
        end
    endgenerate

endmodule
