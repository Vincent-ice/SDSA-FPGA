// ----------------------------------------------------------------------------
//  模块名称: bram_sdp
//  功能描述: 单端口双操作BRAM(同一时钟的读写)
//           使用单时钟实现同步读写的块RAM。
//           写操作优先: 当同一地址同时读写时，读出的是旧数据。
//           通过ram_style属性推断为Block RAM。
// ----------------------------------------------------------------------------
module bram_sdp #(
    parameter integer DATA_WIDTH = 8,     // 数据位宽
    parameter integer DEPTH      = 2048,  // 存储深度
    parameter integer ADDR_WIDTH = $clog2(DEPTH) // 地址位宽
) (
    input  wire                  clk,      // 时钟
    input  wire                  wr_en,    // 写使能
    input  wire [ADDR_WIDTH-1:0] wr_addr,  // 写地址
    input  wire [DATA_WIDTH-1:0] wr_data,  // 写数据
    input  wire [ADDR_WIDTH-1:0] rd_addr,  // 读地址
    output reg  [DATA_WIDTH-1:0] rd_data   // 读数据(延迟一拍)
);
    // 推断为Block RAM
    (* ram_style = "block" *) reg [DATA_WIDTH-1:0] mem [0:DEPTH-1];

    always @(posedge clk) begin
        if (wr_en) begin
            mem[wr_addr] <= wr_data;  // 写操作
        end
        rd_data <= mem[rd_addr];      // 读操作(同步读，延迟一拍)
    end
endmodule
