// ============================================================================
// 模块名: systolic_pe
// 功能描述: 脉动阵列处理单元(Processing Element)
//          实现SNN稀疏矩阵乘法中的基本乘累加操作
//          当输入信号b_in和c_in均为1时，累加器加1；否则保持当前值
//          这种设计利用了SNN中脉冲的二值特性，将乘法简化为与运算
// ============================================================================

module systolic_pe #(
    parameter DATA_WIDTH = 8      // 累加器与结果的数据位宽
) (
    input  wire                     clk,      // 系统时钟
    input  wire                     rst_n,    // 异步低电平复位信号
    input  wire                     clear,    // 累加器清零信号（同步）
    input  wire                     en,       // 使能信号，控制累加操作
    input  wire                     b_in,     // B矩阵输入脉冲信号（1bit二值）
    input  wire                     c_in,     // C矩阵输入脉冲信号（1bit二值）
    output wire [DATA_WIDTH-1:0]    result    // 累加结果输出
);

    // 累加寄存器，存储当前PE的计算结果
    reg [DATA_WIDTH-1:0] acc;

    // 累加器时序逻辑：复位/清零/累加
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            // 异步复位：累加器清零
            acc <= {DATA_WIDTH{1'b0}};
        else if (clear)
            // 同步清零：开始新一轮计算前清除历史结果
            acc <= {DATA_WIDTH{1'b0}};
        else if (en)
            // 使能有效时：b_in与c_in做与运算（等效于1bit乘法），结果累加到acc
            // 高位补零扩展至DATA_WIDTH位后与acc相加
            acc <= acc + {{(DATA_WIDTH-1){1'b0}}, (b_in & c_in)};
    end

    // 将累加寄存器值连续赋值给输出端口
    assign result = acc;

endmodule
