// ----------------------------------------------------------------------------
//  模块名称: fifo_data
//  功能描述: 基于BRAM的同步FIFO模块
//           使用单端口BRAM作为存储体，实现先入先出数据缓存。
//           支持同时读写操作，读写指针独立递增。
//           输出数据通过一级寄存器缓存以匹配BRAM的同步读延迟。
//           空满标志基于计数器判断，计数器额外1位用于区分空和满状态。
// ----------------------------------------------------------------------------
module fifo_data #(
    parameter DATA_WIDTH = 8,     // 数据位宽
    parameter FIFO_DEPTH = 16,    // FIFO深度
    parameter ADDR_WIDTH = $clog2(FIFO_DEPTH) // 地址位宽
) (
    input  wire                     clk,    // 时钟
    input  wire                     rst_n,  // 低有效复位

    // 写接口
    input  wire                     wr_en,  // 写使能
    input  wire [DATA_WIDTH-1:0]    din,    // 写数据
    output wire                     full,   // 满标志

    // 读接口
    input  wire                     rd_en,  // 读使能
    output wire [DATA_WIDTH-1:0]    dout,   // 读数据
    output wire                     empty   // 空标志
);

    wire [DATA_WIDTH-1:0] bram_rd_data; // BRAM直接读出数据
    reg                   rd_req_d;     // 读请求延迟一拍(匹配BRAM读延迟)

    // --------------------------------------------------------
    // 读写指针及 FIFO 计数器
    // --------------------------------------------------------
    reg [ADDR_WIDTH-1:0] wr_ptr;    // 写指针
    reg [ADDR_WIDTH-1:0] rd_ptr;    // 读指针
    reg [ADDR_WIDTH:0]   count;     // FIFO 内当前数据个数（多一位用于判断满）

    // 组合逻辑输出空满标志
    assign empty = (count == 0);   // 计数器为0时FIFO空
    assign full  = (count == FIFO_DEPTH); // 计数器等于深度时FIFO满

    // --------------------------------------------------------
    // 输出数据寄存器（推断 BRAM 时建议增加一级寄存器）
    // --------------------------------------------------------
    reg [DATA_WIDTH-1:0] dout_reg;
    assign dout = dout_reg;

    // --------------------------------------------------------
    // 写操作
    // --------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_ptr <= 0;
        end else if (wr_en && !full) begin
            wr_ptr <= wr_ptr + 1'b1;
        end
    end

    // --------------------------------------------------------
    // 读操作
    // --------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rd_ptr   <= 0;
            dout_reg <= 0;          // 仅复位输出寄存器，不影响 BRAM 推断
            rd_req_d <= 1'b0;
        end else begin
            rd_req_d <= 1'b0;
            if (rd_en && !empty) begin
                rd_ptr   <= rd_ptr + 1'b1;
                rd_req_d <= 1'b1;
            end
            if (rd_req_d) begin
                dout_reg <= bram_rd_data;
            end
        end
    end

    // FIFO数据个数计数器: 同时读写数量不变，只写+1，只读-1
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            count <= 0;
        end else begin
            case ({wr_en && !full, rd_en && !empty})
                2'b00: count <= count;
                2'b01: count <= count - 1'b1;      // 只读
                2'b10: count <= count + 1'b1;      // 只写
                2'b11: count <= count;             // 同时读写，数量不变
            endcase
        end
    end

    // BRAM存储体实例
    bram_sdp #(
        .DATA_WIDTH(DATA_WIDTH),
        .DEPTH     (FIFO_DEPTH),
        .ADDR_WIDTH(ADDR_WIDTH)
    ) u_fifo_bram (
        .clk    (clk),
        .wr_en  (wr_en && !full),
        .wr_addr(wr_ptr),
        .wr_data(din),
        .rd_addr(rd_ptr),
        .rd_data(bram_rd_data)
    );

endmodule
