// ============================================================================
// 模块名: outer_product
// 功能描述: 外积计算模块，用于SNN稀疏矩阵乘法中的R矩阵计算
//          根据稀疏向量a_col的非零元素位置，选择性地将K矩阵的对应行
//          累加到R结果矩阵中，实现 R += a_col * K 的外积运算
//          利用稀疏性跳过零元素对应的行，减少不必要的计算
// ============================================================================

module outer_product #(
    parameter N = 8,                 // 稀疏向量a_col的维度（矩阵A的列数）
    parameter D = 8,                 // K矩阵每行的元素个数（矩阵维度）
    parameter K_DATA_WIDTH = 8,      // K矩阵数据位宽
    parameter R_DATA_WIDTH = 16      // R结果矩阵数据位宽
) (
    input  wire                             clk,           // 系统时钟
    input  wire                             rst_n,         // 异步低电平复位信号
    input  wire                             clear,         // R矩阵同步清零信号
    input  wire                             calc_en,       // 计算使能信号
    input  wire [N-1:0]                     a_col,         // 稀疏向量A的列，每bit表示对应元素是否非零
    input  wire [K_DATA_WIDTH*N*D-1:0]      k_rows_flat,   // K矩阵行数据（展平输入），共N行每行D个元素
    output wire [R_DATA_WIDTH*N*D-1:0]      r_out_flat     // R结果矩阵（展平输出），共N×D个元素
);

    // R结果矩阵存储，N行D列，每元素R_DATA_WIDTH位宽
    reg [R_DATA_WIDTH-1:0] r_mem [N-1:0][D-1:0];

    // 循环变量，用于初始化和外积累加
    integer m, n;

    // 外积累加时序逻辑：复位/清零/计算
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            // 异步复位：R矩阵全部清零
            for (m = 0; m < N; m = m + 1) begin
                for (n = 0; n < D; n = n + 1) begin
                    r_mem[m][n] <= {R_DATA_WIDTH{1'b0}};
                end
            end
        end else if (clear) begin
            // 同步清零：新一轮计算前清除历史结果
            for (m = 0; m < N; m = m + 1) begin
                for (n = 0; n < D; n = n + 1) begin
                    r_mem[m][n] <= {R_DATA_WIDTH{1'b0}};
                end
            end
        end else if (calc_en) begin
            // 计算使能有效时：执行外积累加 R += a_col ⊗ K
            for (m = 0; m < N; m = m + 1) begin
                if (a_col[m]) begin
                    // 仅当a_col第m位为1（非零元素）时，将K的第m行累加到R的第m行
                    // 这是稀疏性优化的核心：跳过零元素对应的行计算
                    for (n = 0; n < D; n = n + 1) begin
                        r_mem[m][n] = r_mem[m][n]
                            + {{(R_DATA_WIDTH-K_DATA_WIDTH){1'b0}}, k_rows_flat[(m*D+n)*K_DATA_WIDTH +: K_DATA_WIDTH]};
                            // K数据零扩展至R_DATA_WIDTH位宽后累加
                    end
                end
            end
        end
    end

    // ---- 结果展平输出 ----
    // 将二维R矩阵按行优先顺序展平为一维向量输出
    // 展平顺序: r_mem[0][0], r_mem[0][1], ..., r_mem[N-1][D-1]
    genvar gi, gj;
    generate
        for (gi = 0; gi < N; gi = gi + 1) begin : gen_out_row
            for (gj = 0; gj < D; gj = gj + 1) begin : gen_out_col
                assign r_out_flat[(gi*D+gj)*R_DATA_WIDTH +: R_DATA_WIDTH]
                    = r_mem[gi][gj];
            end
        end
    endgenerate

endmodule
