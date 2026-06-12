//# ----------------------------------------------------------------------------
//#  模块名称: eth_tx_crc
//#  功能描述: 以太网发送CRC32附加模块
//#           对发送数据流计算CRC32校验码，在数据帧末尾附加4字节CRC。
//#           跳过前导码(7字节)和SFD(1字节)后再开始CRC计算，
//#           数据结束后依次输出CRC校验码的4个字节(取反后)。
//# ----------------------------------------------------------------------------
module eth_tx_crc(
         input               clk,        // 系统时钟
         input               rst,        // 复位信号，高电平有效
         input               pi_data_vld, // 输入数据有效
         input       [7:0]   pi_data,    // 输入数据
         output  reg         po_data_vld, // 输出数据有效(含CRC)
         output  reg [7:0]   po_data      // 输出数据(含CRC)
    );
localparam CRC_LEN = 4  ;  // CRC长度(4字节)
reg            crc_en   ;  // CRC计算使能(跳过前导码后有效)
reg     [15:0] data_cnt ;  // 数据字节计数器
reg     [31:0] c        ;  // CRC32计算寄存器
wire     [7:0] d        ;  // CRC计算输入数据(延迟一拍)
reg            pi_data_vld_d; // 输入数据有效延迟一拍
wire           pi_data_vld_nedge; // 输入数据有效下降沿
reg     [7:0]  pi_data_d;     // 输入数据延迟一拍
reg     [1:0]  crc_cnt  ;     // CRC字节输出计数器(0-3)
reg            crc_flag ;     // CRC输出标志(数据结束后输出4字节CRC)
wire           end_data_cnt ; // 数据结束标志(计数器达到7)
// pi_data_vld_d: 输入数据有效延迟一拍，用于检测帧结束
always@(posedge clk)begin
  if(rst)                         
        pi_data_vld_d<='d0;                      
  else                               
        pi_data_vld_d<= pi_data_vld;                      
end
assign pi_data_vld_nedge=!pi_data_vld&pi_data_vld_d; // 检测数据有效下降沿(帧结束)
//***********data_cnt: 数据字节计数器，用于跳过前导码*************
always@(posedge clk)begin
  if(rst)                         
        data_cnt<='d0;                      
  else  if(pi_data_vld_d)begin 
            if(pi_data_vld_nedge)
                data_cnt<='d0;
            else 
                data_cnt<=data_cnt+1'b1 ;
  end                                    
  else 
        data_cnt<='d0;                   
end
//************crc_en: CRC计算使能，跳过前8字节(前导码7+SFD1)*****************
always@(posedge clk)begin
  if(rst)                         
       crc_en<='d0;                      
  else if(pi_data_vld_nedge)                              
            crc_en<='d0;   
  else if(data_cnt=='d7) 
            crc_en<='d1; 
  else      crc_en<=crc_en;                        
end
// pi_data_d: 输入数据延迟一拍，与CRC计算对齐
always@(posedge clk)begin
  if(rst)
      pi_data_d<='d0;
  else 
      pi_data_d<=pi_data;
end
assign d=pi_data_d; // CRC计算使用延迟一拍的数据
//----------------CRC32计算------------------
always @(posedge clk) begin
	if (rst == 1'b1) begin
		c <= {32{1'b1}};
	end
    else if(pi_data_vld==1'b1&&pi_data_vld_d==1'b0)
            c <= {32{1'b1}};
    else if (crc_en == 1'b1) begin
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
    else begin
        c <= c;
    end
end
// crc_flag: CRC输出标志，数据结束后拉高4个时钟周期输出CRC
always @(posedge clk or posedge rst) begin
    if(rst)
        crc_flag<=1'b0;
    else if(pi_data_vld_nedge)
            crc_flag<=1'b1;
    else if(crc_cnt=='d3)
             crc_flag<=1'b0;
    else  crc_flag<=crc_flag;
end
// crc_cnt: CRC字节输出计数器，控制4字节CRC的逐字节输出
always @(posedge clk or posedge rst) begin
    if(rst)
        crc_cnt<='d0;
    else if(crc_flag)begin
             if(crc_cnt=='d3)
                  crc_cnt<='d0;
             else 
                  crc_cnt<=crc_cnt+1'b1;
    end   
    else crc_cnt<='d0; 
end
// po_data_vld: 输出数据有效，原始数据或CRC输出期间有效
always @(posedge clk or posedge rst) begin
    if(rst)
        po_data_vld<=1'b0;
    else if(pi_data_vld_d|crc_flag)
              po_data_vld<=1'b1;
    else  po_data_vld<=1'b0;
end
// po_data: 输出数据，CRC输出期间输出取反后的CRC值，否则透传延迟后的输入数据
always @(posedge clk or posedge rst) begin
    if(rst)
        po_data<='d0;
    else if(crc_flag)begin
            case (crc_cnt)
                0:po_data<=~{c[24],c[25],c[26],c[27],c[28],c[29],c[30],c[31]};
                1:po_data<=~{c[16],c[17],c[18],c[19],c[20],c[21],c[22],c[23]};
                2:po_data<=~{c[8],c[9],c[10],c[11],c[12],c[13],c[14],c[15]};
                3:po_data<=~{c[0],c[1],c[2],c[3],c[4],c[5],c[6],c[7]};
                default: po_data<='d0;
            endcase
    end
    else po_data<=pi_data_d;
          
end
endmodule
