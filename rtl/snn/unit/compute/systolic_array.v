// ============================================================================
// 模块名: systolic_array
// 功能描述: 脉动阵列模块，由D×D个PE(处理单元)组成的二维计算阵列
//          用于SNN稀疏矩阵乘法中的K矩阵计算
//          每个PE接收对应的B行脉冲和C列脉冲，执行与运算并累加
//          行使能信号控制哪些行参与计算，实现稀疏性跳过
//          计算结果以一维展平形式输出
// ============================================================================

module systolic_array #(
    parameter D = 8,             // 阵列维度，D×D的PE阵列
    parameter DATA_WIDTH = 8     // 每个PE结果的数据位宽
) (
    input  wire                             clk,        // 系统时钟
    input  wire                             rst_n,      // 异步低电平复位信号
    input  wire                             clear,      // 所有PE累加器同步清零信号
    input  wire                             calc_en,    // 全局计算使能信号
    input  wire [D-1:0]                     b_data,     // B矩阵输入，每bit对应一行的脉冲值
    input  wire [D-1:0]                     c_data,     // C矩阵输入，每bit对应一列的脉冲值
    input  wire [D-1:0]                     row_en,     // 行使能信号，bit为1表示对应行参与计算
    output wire [DATA_WIDTH*D*D-1:0]        k_out_flat  // 展平的D×D PE结果输出
);

    // 二维连线数组，存储每个PE的计算结果
    wire [DATA_WIDTH-1:0] pe_result [D-1:0][D-1:0];

    // ---- PE阵列实例化 ----
    // 生成D×D个systolic_pe实例，构成脉动计算阵列
    genvar gi, gj;
    generate
        for (gi = 0; gi < D; gi = gi + 1) begin : gen_row
            for (gj = 0; gj < D; gj = gj + 1) begin : gen_col
                systolic_pe #(
                    .DATA_WIDTH(DATA_WIDTH)
                ) u_pe (
                    .clk    (clk),
                    .rst_n  (rst_n),
                    .clear  (clear),
                    .en     (calc_en & row_en[gi]),  // 行使能控制：仅使能行参与计算
                    .b_in   (b_data[gi]),             // 第gi行的B脉冲输入
                    .c_in   (c_data[gj]),             // 第gj列的C脉冲输入
                    .result (pe_result[gi][gj])       // PE[gi][gj]的累加结果
                );
            end
        end
    endgenerate

    // ---- 结果展平输出 ----
    // 将二维PE结果数组按行优先顺序展平为一维向量输出
    // 展平顺序: pe_result[0][0], pe_result[0][1], ..., pe_result[D-1][D-1]
    genvar fi, fj;
    generate
        for (fi = 0; fi < D; fi = fi + 1) begin : gen_flat_row
            for (fj = 0; fj < D; fj = fj + 1) begin : gen_flat_col
                assign k_out_flat[(fi*D+fj)*DATA_WIDTH +: DATA_WIDTH] = pe_result[fi][fj];
            end
        end
    endgenerate

endmodule
