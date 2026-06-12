// ----------------------------------------------------------------------------
//  模块名称: axis8_to_axis32
//  功能描述: AXI-Stream 8位转32位数据位宽转换模块
//           将8位宽的AXI-Stream数据流拼合为32位宽的AXI-Stream数据流。
//           累积4个8位数据后输出一个32位数据，同时根据有效字节数
//           生成tkeep掩码。遇到tlast时即使不足4字节也立即输出。
// ----------------------------------------------------------------------------
module axis8_to_axis32 (
    input  wire        clk,             // 系统时钟
    input  wire        rst,             // 复位信号，高电平有效
    input  wire [7:0]  s_axis_tdata,    // 输入8位数据
    input  wire        s_axis_tvalid,   // 输入数据有效
    output wire        s_axis_tready,   // 输入准备就绪
    input  wire        s_axis_tlast,    // 输入帧结束标志
    output reg  [31:0] m_axis_tdata,    // 输出32位数据
    output reg  [3:0]  m_axis_tkeep,    // 输出字节有效掩码
    output reg         m_axis_tvalid,   // 输出数据有效
    input  wire        m_axis_tready,   // 输出准备就绪
    output reg         m_axis_tlast     // 输出帧结束标志
);
    reg [1:0] byte_cnt;  // 已接收字节计数(0-3)

    // 上游准备就绪: 输出无效或输出被接收时均可接收新数据
    assign s_axis_tready = ~m_axis_tvalid | (m_axis_tvalid & m_axis_tready);

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            m_axis_tdata  <= 32'd0;
            m_axis_tkeep  <= 4'd0;
            m_axis_tvalid <= 1'b0;
            m_axis_tlast  <= 1'b0;
            byte_cnt      <= 2'd0;
        end else begin
            // 输出数据被接收后清除有效信号
            if (m_axis_tvalid && m_axis_tready) begin
                m_axis_tvalid <= 1'b0;
                m_axis_tlast  <= 1'b0;
                m_axis_tkeep  <= 4'd0;
                byte_cnt      <= 2'd0;
            end

            if (s_axis_tvalid && s_axis_tready) begin
                // 根据字节计数将输入数据拼合到对应位置(小端序)
                case (byte_cnt)
                    2'd0: m_axis_tdata[7:0]   <= s_axis_tdata;
                    2'd1: m_axis_tdata[15:8]  <= s_axis_tdata;
                    2'd2: m_axis_tdata[23:16] <= s_axis_tdata;
                    default: m_axis_tdata[31:24] <= s_axis_tdata;
                endcase

                // 根据已接收字节数生成tkeep掩码
                case (byte_cnt)
                    2'd0: m_axis_tkeep <= 4'b0001;  // 1字节有效
                    2'd1: m_axis_tkeep <= 4'b0011;  // 2字节有效
                    2'd2: m_axis_tkeep <= 4'b0111;  // 3字节有效
                    default: m_axis_tkeep <= 4'b1111; // 4字节有效
                endcase

                // 帧结束或收满4字节时输出
                if (s_axis_tlast || (byte_cnt == 2'd3)) begin
                    m_axis_tvalid <= 1'b1;
                    m_axis_tlast  <= s_axis_tlast;  // 传递帧结束标志
                    byte_cnt      <= 2'd0;
                end else begin
                    byte_cnt <= byte_cnt + 1'b1;  // 继续累积字节
                end
            end
        end
    end
endmodule
