// ============================================================================
// 模块名称: matrix_bram
// 功能描述: 双端口 Block RAM，用于矩阵数据的存储。
//          支持 A/B 两个独立读写端口，可同时进行读写操作。
//          采用 RAM_STYLE=BLOCK 综合属性，确保使用 FPGA 片上 BRAM 资源。
//          读操作为同步读（读延迟一个时钟周期），写操作为写优先模式
//          （写入后同一周期读出的是新写入的数据）。
// 参数说明:
//   DATA_WIDTH - 数据位宽
//   ADDR_WIDTH - 地址位宽，存储深度为 2^ADDR_WIDTH
// ============================================================================
module matrix_bram #(
    parameter DATA_WIDTH = 32,  // 数据位宽
    parameter ADDR_WIDTH = 5    // 地址位宽，深度为 32
) (
    // A 端口信号
    input  wire                         clka,       // A 端口时钟
    input  wire                         ena,        // A 端口使能
    input  wire                         wea,        // A 端口写使能，高有效
    input  wire [ADDR_WIDTH-1:0]        addra,      // A 端口地址
    input  wire [DATA_WIDTH-1:0]        dia,        // A 端口写入数据
    output reg  [DATA_WIDTH-1:0]        doa,        // A 端口读出数据
    // B 端口信号
    input  wire                         clkb,       // B 端口时钟
    input  wire                         enb,        // B 端口使能
    input  wire                         web,        // B 端口写使能，高有效
    input  wire [ADDR_WIDTH-1:0]        addrb,      // B 端口地址
    input  wire [DATA_WIDTH-1:0]        dib,        // B 端口写入数据
    output reg  [DATA_WIDTH-1:0]        dob         // B 端口读出数据
);

    // 存储深度 = 2^ADDR_WIDTH
    localparam DEPTH = 1 << ADDR_WIDTH;

    // BRAM 存储阵列，综合属性指定使用 Block RAM
    (* ram_style = "block" *) reg [DATA_WIDTH-1:0] mem [0:DEPTH-1];

    // 初始化：将所有存储单元清零
    integer i;
    initial begin
        for (i = 0; i < DEPTH; i = i + 1)
            mem[i] = {DATA_WIDTH{1'b0}};
    end

    // A 端口读写逻辑：写优先模式（写使能时先写后读，同一周期可读出新数据）
    always @(posedge clka) begin
        if (ena) begin
            if (wea)
                mem[addra] <= dia;      // 写入数据到指定地址
            doa <= mem[addra];          // 同步读出指定地址数据
        end
    end

    // B 端口读写逻辑：写优先模式
    always @(posedge clkb) begin
        if (enb) begin
            if (web)
                mem[addrb] <= dib;      // 写入数据到指定地址
            dob <= mem[addrb];          // 同步读出指定地址数据
        end
    end

endmodule
