//# ----------------------------------------------------------------------------
//#  模块名称: arp_eth_cal_data
//#  功能描述: ARP应答帧数据计算模块
//#           根据接收到的ARP请求信息(PC的MAC地址和IP地址)，逐字节构造ARP应答帧数据。
//#           包括前导码、帧起始界定符、以太网帧头、ARP报文头及ARP数据部分，
//#           去除原始帧中的CRC32校验，由后续模块重新计算并附加。
//# ----------------------------------------------------------------------------
module arp_eth_cal_data  #(
            parameter BOARD_MAC_ADDR = 48'h00_11_22_33_44_55 ,       // FPGA开发板MAC地址
            parameter BOARD_IP_ADDR = {8'd192, 8'd168, 8'd0, 8'd5}  // FPGA开发板IP地址
     )(
        input             clk           , // 系统时钟
        input             rst           , // 复位信号，高电平有效
        input     [96:0]  status        , // 接收状态信息: {err_flag, pkg_len, pc_mac_addr, pc_ip_addr}
        input             fil_data_vld  , // 输入滤波数据有效信号
        input      [7:0]  fil_data      , // 输入滤波数据
        output reg        po_data_vld   , // 输出ARP应答帧数据有效信号
        output reg [7:0]  po_data       // 输出ARP应答帧数据
    );
wire [47:0] pc_mac_addr     ; // PC端MAC地址
wire [31:0] pc_ip_addr      ; // PC端IP地址
reg [15:0]  data_cnt        ; // 数据字节计数器
wire        frame_flag      ; // 帧有效标志，用于控制输出数据范围
assign {pc_mac_addr,pc_ip_addr}=status[79:0]; // 从状态信息中提取PC的MAC和IP地址
//**************data_cnt: 字节计数器，用于定位当前输出的字节位置*****************
always@(posedge clk )begin
  if(rst)
        data_cnt<='d0;
  else if(fil_data_vld)
         data_cnt<=data_cnt+1'b1;
  else  data_cnt<='d0;
end
//***************frame_flag: 帧有效标志，去掉ARP包末尾的CRC32(4字节)**************************
assign frame_flag=fil_data_vld&&data_cnt<=72-1-4;//去掉ARP包的CRC32
//****************po_data: 根据字节计数器逐字节输出ARP应答帧数据***********************
always@(posedge clk )begin
  if(rst)
        po_data<='d0;
  else  if(frame_flag)begin
       case (data_cnt)
                 0,1,2,3,4,5,6 :  po_data<=8'h55;  // 前导码(7字节0x55)
                             7 :  po_data<=8'hd5;  // 帧起始界定符SFD
                             8 :  po_data<=pc_mac_addr[47:40]; // 目的MAC地址(PC)
                             9 :  po_data<=pc_mac_addr[39:32];
                             10 : po_data<=pc_mac_addr[31:24];
                             11 : po_data<=pc_mac_addr[23:16];
                             12 : po_data<=pc_mac_addr[15:8] ;
                             13 : po_data<=pc_mac_addr[7:0]  ;
                            14 : po_data<=BOARD_MAC_ADDR[47:40]; // 源MAC地址(开发板)
                            15 : po_data<=BOARD_MAC_ADDR[39:32];
                            16 : po_data<=BOARD_MAC_ADDR[31:24];
                            17 : po_data<=BOARD_MAC_ADDR[23:16];
                            18 : po_data<=BOARD_MAC_ADDR[15:8];
                            19 : po_data<=BOARD_MAC_ADDR[7:0];

                            20 : po_data<=8'h08;  // 以太网协议类型: 0x0806表示ARP
                            21 : po_data<=8'h06;

                            22:  po_data<=8'h00;  // 硬件类型: 0x0001表示以太网
                            23:  po_data<=8'h01;

                            24:  po_data<=8'h08;  // 协议类型: 0x0800表示IPv4
                            25:  po_data<=8'h00;

                            26:  po_data<=8'h06; // 硬件地址长度: 6字节(MAC地址)
                            27:  po_data<=8'h04; // 协议地址长度: 4字节(IP地址)

                            28:  po_data<=8'h00; // ARP操作码: 0x0002表示ARP应答
                            29:  po_data<=8'h02;

                            30 : po_data<=BOARD_MAC_ADDR[47:40];// 发送端MAC地址(开发板)
                            31 : po_data<=BOARD_MAC_ADDR[39:32];
                            32 : po_data<=BOARD_MAC_ADDR[31:24];
                            33 : po_data<=BOARD_MAC_ADDR[23:16];
                            34 : po_data<=BOARD_MAC_ADDR[15:8] ;
                            35 : po_data<=BOARD_MAC_ADDR[7:0]  ;

                            36 : po_data<=BOARD_IP_ADDR[31:24]; // 发送端IP地址(开发板)
                            37 : po_data<=BOARD_IP_ADDR[23:16];
                            38 : po_data<=BOARD_IP_ADDR[15:8];
                            39 : po_data<=BOARD_IP_ADDR[7:0];

                            40 : po_data<=pc_mac_addr[47:40];// 目标MAC地址(PC)
                            41 : po_data<=pc_mac_addr[39:32];
                            42 : po_data<=pc_mac_addr[31:24];
                            43 : po_data<=pc_mac_addr[23:16];
                            44 : po_data<=pc_mac_addr[15:8] ;
                            45 : po_data<=pc_mac_addr[7:0]  ;

                            46 : po_data<=pc_ip_addr[31:24]; // 目标IP地址(PC)
                            47 : po_data<=pc_ip_addr[23:16];
                            48 : po_data<=pc_ip_addr[15:8];
                            49 : po_data<=pc_ip_addr[7:0];

        default:  po_data<='d0;
       endcase
  end
  else
      po_data<='d0;
end
//***************************************** po_data_vld: 输出数据有效信号，延迟一拍与数据对齐
always@(posedge clk )begin
  if(rst)
        po_data_vld<='d0;
  else
        po_data_vld<=frame_flag;
end

endmodule
