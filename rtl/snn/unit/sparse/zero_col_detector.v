// ============================================================================
// 模块名称: zero_col_detector
// 功能描述: 零列检测器，用于检测矩阵中哪些列全为零。
//          将展平的矩阵数据按列拆分，逐列判断是否所有元素均为零，
//          输出 D 位标志向量，某位为 1 表示对应列为全零列。
// 参数说明:
//   N - 每列的数据位宽（即单个元素的位宽）
//   D - 矩阵列数（同时决定列标志向量的位宽）
// ============================================================================
module zero_col_detector #(
    parameter N = 8,    // 单个元素位宽
    parameter D = 8     // 矩阵列数
) (
    input  wire             clk,            // 时钟信号
    input  wire             rst_n,          // 异步复位，低有效
    input  wire             detect_en,      // 检测使能信号，高有效
    input  wire [N*D-1:0]   a_mem_0_flat,   // 展平的矩阵数据，共 D 列每列 N 位
    output reg  [D-1:0]     col_zero        // 零列标志向量，bit[i]=1 表示第 i 列全为零
);

    // 按列拆分后的本地数组，a_mem_0_local[i] 对应第 i 列的 N 位数据
    wire [N-1:0] a_mem_0_local [D-1:0];

    // 将展平数据按列拆分到本地数组中
    genvar gi;
    generate
        for (gi = 0; gi < D; gi = gi + 1) begin : gen_unpack
            assign a_mem_0_local[gi] = a_mem_0_flat[gi*N +: N];
        end
    endgenerate

    integer j;

    // 零列检测逻辑：当 detect_en 有效时，逐列判断是否全零
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            col_zero <= {D{1'b0}};  // 复位时清零所有列标志
        end else if (detect_en) begin
            col_zero <= {D{1'b0}};  // 先默认所有列非零
            for (j = 0; j < D; j = j + 1) begin
                if (a_mem_0_local[j] == {N{1'b0}})
                    col_zero[j] <= 1'b1;   // 第 j 列全为零，置位标志
                else
                    col_zero[j] <= 1'b0;   // 第 j 列非零，清除标志
            end
        end
    end

endmodule
