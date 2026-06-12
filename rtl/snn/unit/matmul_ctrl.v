// ============================================================
// 模块名称: matmul_ctrl
// 功能描述: 稀疏矩阵乘法控制器
//          通过状态机控制稀疏矩阵乘法的完整计算流程，
//          包含加载、检测、K方向压缩、R方向计算和输出五个阶段。
// 状态流转: IDLE -> LOAD -> DETECT -> COMPRESS_K -> COMPUTE_R -> OUTPUT -> IDLE
// ============================================================

`include "sparse_matmul_defines.vh"

module matmul_ctrl #(
    parameter D = 8    // 矩阵维度（行/列数）
) (
    input  wire         clk,        // 系统时钟
    input  wire         rst_n,      // 异步低电平复位
    input  wire         start,      // 启动信号，高电平触发计算
    input  wire [D-1:0] max_nnz,    // 稀疏矩阵最大非零元素个数，用于控制COMPUTE_R阶段的迭代次数
    output reg  [3:0]   state,      // 当前状态机状态
    output reg  [D-1:0] cnt,        // 通用计数器，用于各阶段的迭代计数
    output reg          r_valid,    // 计算结果有效信号，在OUTPUT阶段拉高
    output reg          done        // 计算完成信号，在OUTPUT阶段拉高
);

    reg [3:0] next_state;   // 状态机次态寄存器

    // 状态机时序逻辑：异步复位，同步更新状态
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            state <= `S_IDLE;
        else
            state <= next_state;
    end

    // 状态机组合逻辑：次态译码
    always @(*) begin
        next_state = state;
        case (state)
            `S_IDLE: begin       // 空闲状态，等待start信号启动
                if (start) next_state = `S_LOAD;
            end
            `S_LOAD: begin       // 加载阶段：逐行加载矩阵数据，共D行
                if (cnt == D - 1) next_state = `S_DETECT;
            end
            `S_DETECT: begin     // 检测阶段：分析稀疏结构，直接转入压缩阶段
                next_state = `S_COMPRESS_K;
            end
            `S_COMPRESS_K: begin // K方向压缩阶段：沿K维度压缩稀疏数据，共D次迭代
                if (cnt == D - 1) next_state = `S_COMPUTE_R;
            end
            `S_COMPUTE_R: begin  // R方向计算阶段：沿R维度累加计算，迭代max_nnz次
                if (cnt >= max_nnz) next_state = `S_OUTPUT;
            end
            `S_OUTPUT: begin     // 输出阶段：输出计算结果后返回空闲
                next_state = `S_IDLE;
            end
            default: begin       // 默认回到空闲状态
                next_state = `S_IDLE;
            end
        endcase
    end

    // 通用计数器逻辑
    // 各阶段共享计数器，状态切换时清零，同状态内递增
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cnt <= {D{1'b0}};
        end else if (state == `S_IDLE) begin
            // 空闲态：start有效时置1（首行数据在IDLE已写入），否则清零
            if (start)
                cnt <= {{(D-1){1'b0}}, 1'b1};
            else
                cnt <= {D{1'b0}};
        end else if (next_state != state) begin
            // 状态切换时清零计数器
            cnt <= {D{1'b0}};
        end else begin
            // 同一状态内计数器递增
            cnt <= cnt + 1'b1;
        end
    end

    // 输出控制信号：仅在OUTPUT阶段有效
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            r_valid <= 1'b0;
            done    <= 1'b0;
        end else if (state == `S_OUTPUT) begin
            r_valid <= 1'b1;    // 结果有效
            done    <= 1'b1;    // 计算完成
        end else begin
            r_valid <= 1'b0;
            done    <= 1'b0;
        end
    end

endmodule
