// ----------------------------------------------------------------------------
//  模块名称: axis32_to_axis8
//  功能描述: AXI-Stream 32位转8位数据位宽转换模块
//           将32位宽的AXI-Stream数据流拆分为8位宽的AXI-Stream数据流。
//           根据tkeep信号确定有效字节数，逐字节输出。
//           使用缓存寄存器暂存输入数据，通过索引计数器控制字节拆分。
// ----------------------------------------------------------------------------
module axis32_to_axis8 (
    input  wire        clk,             // 系统时钟
    input  wire        rst,             // 复位信号，高电平有效
    input  wire [31:0] s_axis_tdata,    // 输入32位数据
    input  wire [3:0]  s_axis_tkeep,    // 输入字节有效掩码
    input  wire        s_axis_tvalid,   // 输入数据有效
    output wire        s_axis_tready,   // 输入准备就绪(空闲时可接收)
    input  wire        s_axis_tlast,    // 输入帧结束标志
    output reg  [7:0]  m_axis_tdata,    // 输出8位数据
    output reg         m_axis_tvalid,   // 输出数据有效
    input  wire        m_axis_tready,   // 输出准备就绪
    output reg         m_axis_tlast     // 输出帧结束标志
);
    reg [31:0] hold_data;   // 数据缓存寄存器，暂存输入的32位数据
    reg        hold_last;   // 帧结束标志缓存
    reg [1:0]  idx;         // 当前输出字节索引(0-3)
    reg        active;      // 拆分激活标志，表示正在拆分一个32位数据
    reg [1:0]  last_idx;    // 最后一个有效字节的索引，由tkeep决定

    // 空闲时可接收新数据
    assign s_axis_tready = ~active;

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            hold_data     <= 32'd0;
            hold_last     <= 1'b0;
            idx           <= 2'd0;
            active        <= 1'b0;
            m_axis_tdata  <= 8'd0;
            m_axis_tvalid <= 1'b0;
            m_axis_tlast  <= 1'b0;
        end else begin
            // 默认拉低有效信号，每拍显式置位
            m_axis_tvalid <= 1'b0;
            m_axis_tlast  <= 1'b0;

            if (~active && s_axis_tvalid) begin
                // 空闲状态收到新数据: 缓存数据并开始拆分
                hold_data <= s_axis_tdata;
                hold_last <= s_axis_tlast;
                idx       <= 2'd0;
                // 根据tkeep确定有效字节数和最后有效字节索引
                case (s_axis_tkeep)
                    4'b0001: last_idx <= 2'd0;  // 仅1字节有效
                    4'b0011: last_idx <= 2'd1;  // 2字节有效
                    4'b0111: last_idx <= 2'd2;  // 3字节有效
                    default: last_idx <= 2'd3;  // 4字节有效
                endcase
                active    <= 1'b1;
            end else if (active) begin
                // 拆分状态: 逐字节输出
                if (idx <= last_idx) begin
                    m_axis_tvalid <= 1'b1;
                    // 根据索引选择对应的字节输出(小端序)
                    case (idx)
                        2'd0: m_axis_tdata <= hold_data[7:0];
                        2'd1: m_axis_tdata <= hold_data[15:8];
                        2'd2: m_axis_tdata <= hold_data[23:16];
                        default: m_axis_tdata <= hold_data[31:24];
                    endcase

                    // 最后一个有效字节且是帧结束，置位tlast
                    if (hold_last && (idx == last_idx)) begin
                        m_axis_tlast <= 1'b1;
                    end

                    // 下游准备就绪时推进索引
                    if (m_axis_tready) begin
                        if (idx == last_idx) begin
                            active <= 1'b0;  // 所有字节输出完毕
                        end else begin
                            idx <= idx + 1'b1;  // 输出下一个字节
                        end
                    end
                end else begin
                    active <= 1'b0;  // 安全保护
                end
            end
        end
    end
endmodule
