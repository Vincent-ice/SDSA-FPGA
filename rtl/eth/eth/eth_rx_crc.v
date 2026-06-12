//# ----------------------------------------------------------------------------
//#  模块名称: eth_rx_crc
//#  功能描述: 以太网接收CRC32校验模块
//#           对GMII接收到的以太网帧数据进行CRC32校验。
//#           跳过前导码(7字节0x55)和帧起始界定符(1字节0xD5)，
//#           对有效数据部分计算CRC32，帧结束时与标准校验值比较判断正确性。
//# ----------------------------------------------------------------------------
module eth_rx_crc(
        input          clk      , // 系统时钟
        input          rst      , // 复位信号，高电平有效
        input          gmii_rx_dv  , // GMII接收数据有效
        input [7:0]    gmii_rd  , // GMII接收数据
        output  reg    crc_last , // 输出一个高电平表示校验结束(帧结束下一拍)
        output  reg    crc_err    // CRC校验错误标志(1=错误, 0=正确)
    );
wire [7:0] d;         // CRC计算输入数据
wire data_vld;        // 有效数据标志(跳过前导码和SFD后有效)
reg [31:0] c;         // CRC32计算寄存器
reg [31:0]data_cnt;   // 数据字节计数器
reg data_temp;        // 前导码/SFD跳过标志(1=已跳过)
reg gmii_rx_dv_d;     // GMII接收数据有效延迟一拍
// data_cnt: 字节计数器，用于定位前导码和SFD
always @(posedge clk or posedge rst) begin
    if(rst)
        data_cnt<='d0;
    else if(gmii_rx_dv)
            data_cnt<=data_cnt+1'b1;
    else  data_cnt<='d0;  
end
// data_temp: 在第7字节(SFD)后置1，表示前导码和SFD已跳过
always @(posedge clk or posedge rst) begin
    if(rst)
        data_temp<=1'b0;
    else if(data_cnt=='d7)
             data_temp<=1'b1;
    else if(gmii_rx_dv==1'b0)
              data_temp<=1'b0;
    else   data_temp<=data_temp;
end
// data_vld: 有效数据标志，跳过7字节前导码和1字节SFD
assign data_vld=data_temp&gmii_rx_dv;
assign d=gmii_rd;
// CRC32计算: 使用标准以太网CRC32多项式，初始值为全1
always @(posedge clk or posedge rst) begin
    if(rst)
        c<={32{1'b1}};
    else if(data_vld)begin
            c[0] <= c[24]^c[30]^d[1]^d[7];
            c[1] <= c[25]^c[31]^d[0]^d[6]^c[24]^c[30]^d[1]^d[7];
            c[2] <= c[26]^d[5]^c[25]^c[31]^d[0]^d[6]^c[24]^c[30]^d[1]^d[7];
            c[3] <= c[27]^d[4]^c[26]^d[5]^c[25]^c[31]^d[0]^d[6];
            c[4] <= c[28]^d[3]^c[27]^d[4]^c[26]^d[5]^c[24]^c[30]^d[1]^d[7];
            c[5] <= c[29]^d[2]^c[28]^d[3]^c[27]^d[4]^c[25]^c[31]^d[0]^d[6]^c[24]^c[30]^d[1]^d[7];
            c[6] <= c[30]^d[1]^c[29]^d[2]^c[28]^d[3]^c[26]^d[5]^c[25]^c[31]^d[0]^d[6];
            c[7] <= c[31]^d[0]^c[29]^d[2]^c[27]^d[4]^c[26]^d[5]^c[24]^d[7];
            c[8] <= c[0]^c[28]^d[3]^c[27]^d[4]^c[25]^d[6]^c[24]^d[7];
            c[9] <= c[1]^c[29]^d[2]^c[28]^d[3]^c[26]^d[5]^c[25]^d[6];
            c[10]<= c[2]^c[29]^d[2]^c[27]^d[4]^c[26]^d[5]^c[24]^d[7];
            c[11]<= c[3]^c[28]^d[3]^c[27]^d[4]^c[25]^d[6]^c[24]^d[7];
            c[12]<= c[4]^c[29]^d[2]^c[28]^d[3]^c[26]^d[5]^c[25]^d[6]^c[24]^c[30]^d[1]^d[7];
            c[13]<= c[5]^c[30]^d[1]^c[29]^d[2]^c[27]^d[4]^c[26]^d[5]^c[25]^c[31]^d[0]^d[6];
            c[14]<= c[6]^c[31]^d[0]^c[30]^d[1]^c[28]^d[3]^c[27]^d[4]^c[26]^d[5];
            c[15]<= c[7]^c[31]^d[0]^c[29]^d[2]^c[28]^d[3]^c[27]^d[4];
            c[16]<= c[8]^c[29]^d[2]^c[28]^d[3]^c[24]^d[7];
            c[17]<= c[9]^c[30]^d[1]^c[29]^d[2]^c[25]^d[6];
            c[18]<= c[10]^c[31]^d[0]^c[30]^d[1]^c[26]^d[5];
            c[19]<= c[11]^c[31]^d[0]^c[27]^d[4];
            c[20]<= c[12]^c[28]^d[3];
            c[21]<= c[13]^c[29]^d[2];
            c[22]<= c[14]^c[24]^d[7];
            c[23]<= c[15]^c[25]^d[6]^c[24]^c[30]^d[1]^d[7];
            c[24]<= c[16]^c[26]^d[5]^c[25]^c[31]^d[0]^d[6];
            c[25]<= c[17]^c[27]^d[4]^c[26]^d[5];
            c[26]<= c[18]^c[28]^d[3]^c[27]^d[4]^c[24]^c[30]^d[1]^d[7];
            c[27]<= c[19]^c[29]^d[2]^c[28]^d[3]^c[25]^c[31]^d[0]^d[6];
            c[28]<= c[20]^c[30]^d[1]^c[29]^d[2]^c[26]^d[5];
            c[29]<= c[21]^c[31]^d[0]^c[30]^d[1]^c[27]^d[4];
            c[30]<= c[22]^c[31]^d[0]^c[28]^d[3];
            c[31]<= c[23]^c[29]^d[2];
    end
    else 
            c<={32{1'b1}}; 
end
// gmii_rx_dv_d: 接收数据有效延迟一拍，用于检测帧结束沿
always @(posedge clk or posedge rst) begin
   if(rst) 
        gmii_rx_dv_d<=1'b0;
   else 
        gmii_rx_dv_d<=gmii_rx_dv;
end
// crc_last: 帧结束标志，在gmii_rx_dv下降沿产生一个时钟周期的高电平
always @(posedge clk or posedge rst) begin
   if(rst) 
        crc_last<=1'b0;
   else if(gmii_rx_dv==1'b0&&gmii_rx_dv_d==1'b1)
               crc_last<=1'b1;
   else  crc_last<=1'b0;
end
// crc_err: CRC校验结果判断，标准CRC32校验通过值为0xC704DD7B
always @(posedge clk or posedge rst) begin
   if(rst)
        crc_err<=1'b0;
    else if(gmii_rx_dv==1'b0&&gmii_rx_dv_d==1'b1) begin
              if(c==32'hc704dd7b)
                    crc_err<=1'b0;
              else 
                    crc_err<=1'b1;
    end
    else   crc_err<= crc_err ;
end
endmodule
