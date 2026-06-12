//# ----------------------------------------------------------------------------
//#  模块名称: icmp_eth_tx_gen_icmp_frame
//#  功能描述: ICMP回显应答帧生成模块
//#           根据接收到的ICMP回显请求信息，逐字节构造ICMP回显应答帧数据。
//#           包括: 前导码、SFD、以太网帧头、IP首部(校验和置零由后续模块填充)、
//#           ICMP回显应答头(校验和置零)，ICMP数据部分保持原始请求不变。
//# ----------------------------------------------------------------------------
module icmp_eth_tx_gen_icmp_frame #(
    parameter BOARD_MAC_ADDR  =  48'h00_11_22_33_44_55, // FPGA开发板MAC地址
    parameter BOARD_IP_ADDR   = {8'd192,8'd168,8'd0,8'd4} // FPGA开发板IP地址
)
(
        input              clk         , // 系统时钟
        input              rst         , // 复位信号，高电平有效
        input      [112:0] status      , // ICMP状态信息
        input              fil_data_vld, // 输入滤波数据有效
        input      [7:0]   fil_data    , // 输入滤波数据
        output reg         po_data_vld , // 输出ICMP应答帧数据有效
        output reg [7:0]   po_data       // 输出ICMP应答帧数据
    );
wire  frame_flag;     // 帧有效标志
reg [15:0]data_cnt;   // 数据字节计数器
wire [15:0]pkg_len;   // 数据包长度
wire [15:0]ip_len;    // IP总长度
wire [15:0]icmp_last_idx; // ICMP帧最后一个字节的索引
wire [15:0]udp_len;   // UDP长度(未使用)
wire [47:0]pc_mac_addr; // PC端MAC地址
wire [31:0]pc_ip_addr ; // PC端IP地址
assign {pkg_len,ip_len,pc_mac_addr,pc_ip_addr}=status[111:0]; // 从状态信息中提取各字段
assign icmp_last_idx = ip_len + 16'd21; // ICMP帧末尾索引=IP长度+前导码7+SFD1+以太网头14-1
// data_cnt: 字节计数器，用于定位当前输出的字节位置
always @(posedge clk or posedge rst) begin
    if(rst)
           data_cnt<='d0;
    else if(fil_data_vld)
                 data_cnt<=data_cnt+1'b1;
    else 
            data_cnt<='d0;  
end
// frame_flag: 帧有效标志，在数据有效且未超过帧长度时为高
assign frame_flag=fil_data_vld==1'b1&&data_cnt<=icmp_last_idx;
// 根据字节计数器逐字节输出ICMP回显应答帧数据
// 头部字段由模块自行生成，数据部分透传输入数据
always @(posedge clk or posedge rst) begin
    if(rst)
       po_data<='d0;
    else if(frame_flag)begin
              case (data_cnt)
                  0,1,2,
                  3,4,5,6:  po_data<=8'h55;    //前导�?
                        7:  po_data<=8'hd5;    //帧起始界定符
                  8:        po_data<=pc_mac_addr[47:40];//PC_MAC
                  9:        po_data<=pc_mac_addr[39:32];
                  10:       po_data<=pc_mac_addr[31:24];
                  11:       po_data<=pc_mac_addr[23:16];
                  12:       po_data<=pc_mac_addr[15:8];
                  13:       po_data<=pc_mac_addr[7:0]  ;

                  14 :      po_data<=BOARD_MAC_ADDR[47:40];//BOARD_MAC_ADDR
                  15 :      po_data<=BOARD_MAC_ADDR[39:32];
                  16:       po_data<=BOARD_MAC_ADDR[31:24];
                  17:       po_data<=BOARD_MAC_ADDR[23:16];
                  18:       po_data<=BOARD_MAC_ADDR[15:8];
                  19:       po_data<=BOARD_MAC_ADDR[7:0];   

                  20:       po_data<=8'h08;   //以太网上层协�? 
                  21:       po_data<=8'h00;   

                  22:       po_data<=8'h45; //网络层协议ip4，一共有5个字节的帧头
                  23:       po_data<=8'h00; //8bit服务类型

                  24:       po_data<=ip_len[15:8];//ip4数据的长�?
                  25:       po_data<=ip_len[7:0] ;
                  
                  26:       po_data<=8'h00; //标识都取�?
                  27:       po_data<=8'h00; 

                  28:       po_data<=8'h00;//�?3bit标志位零，为�? 后面的片偏移�?0
                  29:       po_data<=8'h00;//片偏移的低位�?0

                  30:       po_data<=8'h40;//TTL生存时间
                  31:       po_data<=8'h01;//标识icmp协议

                  32:       po_data<=8'h00;//ip的首部校验和先设置为0
                  33:       po_data<=8'h00;

                  34:       po_data<=BOARD_IP_ADDR[31:24];//板子的ip地址
                  35:       po_data<=BOARD_IP_ADDR[23:16];
                  36:       po_data<=BOARD_IP_ADDR[15:8];  
                  37:       po_data<=BOARD_IP_ADDR[7:0];

                  38:       po_data<=pc_ip_addr[31:24];//电脑的ip地址      
                  39:       po_data<=pc_ip_addr[23:16];
                  40:       po_data<=pc_ip_addr[15:8];  
                  41:       po_data<=pc_ip_addr[7:0];
                 
                  42:       po_data<=8'h00;     //应答报文
                  43:       po_data<=fil_data;  //code保持不变

                  44:       po_data<=8'h00; //校验位置�?
                  45:       po_data<=8'h00;  
                  
                  46:       po_data<=fil_data; //标识号保持不�?
                  47:       po_data<=fil_data;

                  48:       po_data<=fil_data; //序列号保持不�?
                  49:       po_data<=fil_data;
    
                  default:po_data<=fil_data; 
              endcase     
    end
    else po_data<='d0;
end
//po_data_vld
always @(posedge clk or posedge rst) begin
    if(rst)
        po_data_vld<=1'b0;
    else if(frame_flag)
       po_data_vld<=fil_data_vld;
    else 
        po_data_vld<=1'b0;
end
endmodule
