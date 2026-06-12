// ============================================================
// 模块名称: input_storage
// 功能描述: 稀疏矩阵乘法输入存储模块
//          在LOAD阶段逐行接收并存储矩阵A、B、C的数据，
//          存储完成后将二维寄存器数组展平为一维向量输出，
//          供后续计算模块使用。
//          - a_mem_r: 矩阵A存储，D行×N位（稀疏向量）
//          - b_mem_r: 矩阵B存储，D行×D位
//          - c_mem_r: 矩阵C存储，D行×D位
// ============================================================

`include "sparse_matmul_defines.vh"

module input_storage #(
    parameter N = 8,    // 矩阵A的数据位宽（稀疏向量宽度）
    parameter D = 8     // 矩阵维度（行/列数）
) (
    input  wire             clk,        // 系统时钟
    input  wire             rst_n,      // 异步低电平复位
    input  wire [3:0]       state,      // 来自控制器的状态机状态
    input  wire [D-1:0]     cnt,        // 来自控制器的计数器，指示当前写入行号
    input  wire             start,      // 启动信号
    input  wire [N-1:0]     a_col,      // 矩阵A当前行数据（N位稀疏向量）
    input  wire [D-1:0]     b_col,      // 矩阵B当前行数据（D位）
    input  wire [D-1:0]     c_col,      // 矩阵C当前行数据（D位）
    output wire [N*D-1:0]   a_mem_flat, // 矩阵A展平输出（D行×N位拼接）
    output wire [D*D-1:0]   b_mem_flat, // 矩阵B展平输出（D行×D位拼接）
    output wire [D*D-1:0]   c_mem_flat  // 矩阵C展平输出（D行×D位拼接）
);

    // 矩阵存储寄存器数组：每行一个寄存器
    reg [N-1:0] a_mem_r [D-1:0];   // 矩阵A存储，D行×N位
    reg [D-1:0] b_mem_r [D-1:0];   // 矩阵B存储，D行×D位
    reg [D-1:0] c_mem_r [D-1:0];   // 矩阵C存储，D行×D位

    integer i;

    // 数据写入逻辑：根据状态机状态控制存储器写入
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            // 复位时清零所有存储单元
            for (i = 0; i < D; i = i + 1) begin
                a_mem_r[i] <= {N{1'b0}};
                b_mem_r[i] <= {D{1'b0}};
                c_mem_r[i] <= {D{1'b0}};
            end
        end else if (state == `S_IDLE) begin
            // 空闲状态：先清零所有存储，start有效时写入第0行数据
            for (i = 0; i < D; i = i + 1) begin
                a_mem_r[i] <= {N{1'b0}};
                b_mem_r[i] <= {D{1'b0}};
                c_mem_r[i] <= {D{1'b0}};
            end
            if (start) begin
                a_mem_r[0] <= a_col;    // 首行数据在IDLE阶段预写入
                b_mem_r[0] <= b_col;
                c_mem_r[0] <= c_col;
            end
        end else if (state == `S_LOAD) begin
            // 加载阶段：按cnt指示的行号逐行写入数据
            a_mem_r[cnt] <= a_col;
            b_mem_r[cnt] <= b_col;
            c_mem_r[cnt] <= c_col;
        end
    end

    // 矩阵A展平：将D个N位寄存器拼接为N*D位一维向量
    genvar gi;
    generate
        for (gi = 0; gi < D; gi = gi + 1) begin : gen_a_flat
            assign a_mem_flat[gi*N +: N] = a_mem_r[gi];
        end
    endgenerate

    // 矩阵B展平：将D个D位寄存器拼接为D*D位一维向量
    generate
        for (gi = 0; gi < D; gi = gi + 1) begin : gen_b_flat
            assign b_mem_flat[gi*D +: D] = b_mem_r[gi];
        end
    endgenerate

    // 矩阵C展平：将D个D位寄存器拼接为D*D位一维向量
    generate
        for (gi = 0; gi < D; gi = gi + 1) begin : gen_c_flat
            assign c_mem_flat[gi*D +: D] = c_mem_r[gi];
        end
    endgenerate

endmodule
