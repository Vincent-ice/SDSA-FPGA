// ----------------------------------------------------------------------------
//  模块名称: bram_tdp_dc
//  功能描述: 双端口双时钟BRAM(True Dual Port, Different Clocks)
//           写端口和读端口使用独立时钟，适用于跨时钟域数据缓存。
//           写操作在wclk上升沿执行，读操作在rclk上升沿执行(同步读，延迟一拍)。
//           通过ram_style属性推断为Block RAM。
// ----------------------------------------------------------------------------
module bram_tdp_dc #(
    parameter integer DATA_WIDTH = 9,     // 数据位宽
    parameter integer DEPTH      = 2048,  // 存储深度
    parameter integer ADDR_WIDTH = $clog2(DEPTH) // 地址位宽
) (
    input  wire                  wclk,     // 写端口时钟
    input  wire                  we,       // 写使能
    input  wire [ADDR_WIDTH-1:0] waddr,    // 写地址
    input  wire [DATA_WIDTH-1:0] wdata,    // 写数据
    input  wire                  rclk,     // 读端口时钟
    input  wire [ADDR_WIDTH-1:0] raddr,    // 读地址
    output reg  [DATA_WIDTH-1:0] rdata     // 读数据(延迟一拍)
);
    // 推断为Block RAM
    (* ram_style = "block" *) reg [DATA_WIDTH-1:0] mem [0:DEPTH-1];

    // 写操作: 在wclk上升沿写入
    always @(posedge wclk) begin
        if (we) begin
            mem[waddr] <= wdata;
        end
    end

    // 读操作: 在rclk上升沿读出(同步读，延迟一拍)
    always @(posedge rclk) begin
        rdata <= mem[raddr];
    end
endmodule
