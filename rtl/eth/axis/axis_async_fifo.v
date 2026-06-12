// ----------------------------------------------------------------------------
//  模块名称: axis_async_fifo
//  功能描述: AXI-Stream异步FIFO模块
//           实现跨时钟域的AXI-Stream数据传输，使用双时钟BRAM作为存储体。
//           写端和读端分别使用独立时钟，通过格雷码指针和两级同步器
//           实现安全的跨时钟域指针传递。支持tlast信号透传。
//           读端使用流水线式BRAM读取(先发起读请求，下一拍获取数据)。
// ----------------------------------------------------------------------------
module axis_async_fifo #(
    parameter integer DATA_WIDTH = 8,  // 数据位宽
    parameter integer DEPTH      = 2048 // FIFO深度
) (
    input  wire                  rst,       // 复位信号，高电平有效
    input  wire                  s_clk,     // 写端时钟
    input  wire [DATA_WIDTH-1:0] s_tdata,   // 写端数据
    input  wire                  s_tvalid,  // 写端数据有效
    input  wire                  s_tlast,   // 写端帧结束标志
    output wire                  s_tready,  // 写端准备就绪(FIFO未满)
    input  wire                  m_clk,     // 读端时钟
    output wire [DATA_WIDTH-1:0] m_tdata,   // 读端数据
    output wire                  m_tvalid,  // 读端数据有效
    output wire                  m_tlast,   // 读端帧结束标志
    input  wire                  m_tready   // 读端准备就绪
);
    localparam integer ADDR_W = $clog2(DEPTH); // 地址位宽

    // 写端指针(二进制和格雷码)
    reg [ADDR_W:0] wptr_bin;   // 写指针二进制
    reg [ADDR_W:0] wptr_gray;  // 写指针格雷码
    // 读端指针(二进制和格雷码)
    reg [ADDR_W:0] rptr_bin;   // 读指针二进制
    reg [ADDR_W:0] rptr_gray;  // 读指针格雷码

    // 跨时钟域同步寄存器(两级打拍)
    reg [ADDR_W:0] rptr_gray_wclk_ff1;  // 读指针格雷码在写时钟域同步(第一级)
    reg [ADDR_W:0] rptr_gray_wclk_ff2;  // 读指针格雷码在写时钟域同步(第二级)
    reg [ADDR_W:0] wptr_gray_rclk_ff1;  // 写指针格雷码在读时钟域同步(第一级)
    reg [ADDR_W:0] wptr_gray_rclk_ff2;  // 写指针格雷码在读时钟域同步(第二级)

    wire [ADDR_W:0] wptr_bin_next;   // 写指针二进制下一值
    wire [ADDR_W:0] wptr_gray_next;  // 写指针格雷码下一值
    wire [ADDR_W:0] rptr_bin_next;   // 读指针二进制下一值
    wire [ADDR_W:0] rptr_gray_next;  // 读指针格雷码下一值
    wire            wfull_next;      // FIFO满下一值
    wire            rempty_next;     // FIFO空下一值
    wire            wpush;           // 写入使能
    wire            rpop;            // 读取使能
    reg             wfull;           // FIFO满标志
    reg             rempty;          // FIFO空标志
    wire [DATA_WIDTH:0] m_rdata;     // BRAM读出数据(含tlast位)
    reg  [DATA_WIDTH:0] m_rdata_reg; // 读出数据寄存器
    reg                 m_valid_reg; // 读端有效信号寄存器
    reg                 rd_pending;  // 读请求挂起标志(BRAM读延迟一拍)
    wire                rd_issue;    // 发起BRAM读请求

    // 二进制转格雷码函数
    function [ADDR_W:0] bin2gray;
        input [ADDR_W:0] b;
        begin
            bin2gray = (b >> 1) ^ b;
        end
    endfunction

    // 写使能: 数据有效且FIFO未满
    assign wpush = s_tvalid & ~wfull;
    // 发起BRAM读请求: FIFO非空、无挂起读请求、且(输出无效或输出被接收)
    assign rd_issue = (~rempty) & (~rd_pending) & (~m_valid_reg | m_tready);
    assign rpop  = rd_issue;

    // 指针下一值计算
    assign wptr_bin_next  = wptr_bin + (wpush ? 1'b1 : 1'b0);
    assign wptr_gray_next = bin2gray(wptr_bin_next);
    assign rptr_bin_next  = rptr_bin + (rpop ? 1'b1 : 1'b0);
    assign rptr_gray_next = bin2gray(rptr_bin_next);

    // 满判断: 格雷码高两位取反相等，其余位相同
    assign wfull_next = (wptr_gray_next == {~rptr_gray_wclk_ff2[ADDR_W:ADDR_W-1], rptr_gray_wclk_ff2[ADDR_W-2:0]});
    // 空判断: 格雷码完全相等
    assign rempty_next = (rptr_gray_next == wptr_gray_rclk_ff2);

    // 写端接口信号
    assign s_tready = ~wfull;          // FIFO未满时可写入
    assign m_tvalid = m_valid_reg;     // 读端有效信号
    assign m_tlast  = m_rdata_reg[DATA_WIDTH]; // tlast存储在最高位
    assign m_tdata  = m_rdata_reg[DATA_WIDTH-1:0]; // 数据部分

    // 读指针格雷码同步到写时钟域(两级打拍)
    always @(posedge s_clk or posedge rst) begin
        if (rst) begin
            rptr_gray_wclk_ff1 <= {ADDR_W+1{1'b0}};
            rptr_gray_wclk_ff2 <= {ADDR_W+1{1'b0}};
        end else begin
            rptr_gray_wclk_ff1 <= rptr_gray;
            rptr_gray_wclk_ff2 <= rptr_gray_wclk_ff1;
        end
    end

    // 写指针格雷码同步到读时钟域(两级打拍)
    always @(posedge m_clk or posedge rst) begin
        if (rst) begin
            wptr_gray_rclk_ff1 <= {ADDR_W+1{1'b0}};
            wptr_gray_rclk_ff2 <= {ADDR_W+1{1'b0}};
        end else begin
            wptr_gray_rclk_ff1 <= wptr_gray;
            wptr_gray_rclk_ff2 <= wptr_gray_rclk_ff1;
        end
    end

    // 写端指针和满标志更新
    always @(posedge s_clk or posedge rst) begin
        if (rst) begin
            wptr_bin  <= {ADDR_W+1{1'b0}};
            wptr_gray <= {ADDR_W+1{1'b0}};
            wfull     <= 1'b0;
        end else begin
            wptr_bin  <= wptr_bin_next;
            wptr_gray <= wptr_gray_next;
            wfull     <= wfull_next;
        end
    end

    // 读端指针、空标志及流水线读取控制
    always @(posedge m_clk or posedge rst) begin
        if (rst) begin
            rptr_bin  <= {ADDR_W+1{1'b0}};
            rptr_gray <= {ADDR_W+1{1'b0}};
            rempty    <= 1'b1;
            m_rdata_reg <= {(DATA_WIDTH+1){1'b0}};
            m_valid_reg <= 1'b0;
            rd_pending  <= 1'b0;
        end else begin
            rptr_bin  <= rptr_bin_next;
            rptr_gray <= rptr_gray_next;
            rempty    <= rempty_next;

            // 输出数据被接收后清除有效信号
            if (m_valid_reg && m_tready) begin
                m_valid_reg <= 1'b0;
            end

            // BRAM读出数据就绪，锁存到输出寄存器
            if (rd_pending) begin
                m_rdata_reg <= m_rdata;
                m_valid_reg <= 1'b1;
                rd_pending  <= 1'b0;
            end

            // 发起新的BRAM读请求
            if (rd_issue) begin
                rd_pending <= 1'b1;
            end
        end
    end

    // 双端口双时钟BRAM: 存储数据(DATA_WIDTH位)和tlast标志(1位)
    bram_tdp_dc #(
        .DATA_WIDTH(DATA_WIDTH + 1),  // 数据位宽+1位tlast
        .DEPTH     (DEPTH),
        .ADDR_WIDTH(ADDR_W)
    ) u_bram_tdp_dc (
        .wclk (s_clk),
        .we   (wpush),
        .waddr(wptr_bin[ADDR_W-1:0]),
        .wdata({s_tlast, s_tdata}),  // 拼接tlast和数据
        .rclk (m_clk),
        .raddr(rptr_bin[ADDR_W-1:0]),
        .rdata(m_rdata)
    );
endmodule
