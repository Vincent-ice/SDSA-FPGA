// ----------------------------------------------------------------------------
//  模块名称: eth_tx_arbiter
//  功能描述: 以太网发送仲裁器
//           三路发送通道的优先级仲裁器，优先级从高到低:
//           sel0(ARP) > sel1(ICMP) > sel2(UDP)
//           当高优先级通道有数据发送时，选择高优先级通道输出。
//           使用组合逻辑实现，无状态。
// ----------------------------------------------------------------------------
module eth_tx_arbiter (
    input  wire       sel0_txc,    // 通道0发送时钟(ARP)
    input  wire       sel0_tvalid, // 通道0发送有效(ARP)
    input  wire [7:0] sel0_tdata,  // 通道0发送数据(ARP)
    input  wire       sel1_txc,    // 通道1发送时钟(ICMP)
    input  wire       sel1_tvalid, // 通道1发送有效(ICMP)
    input  wire [7:0] sel1_tdata,  // 通道1发送数据(ICMP)
    input  wire       sel2_txc,    // 通道2发送时钟(UDP)
    input  wire       sel2_tvalid, // 通道2发送有效(UDP)
    input  wire [7:0] sel2_tdata,  // 通道2发送数据(UDP)
    output reg        m_txc,       // 仲裁后发送时钟
    output reg        m_tvalid,    // 仲裁后发送有效
    output reg [7:0]  m_tdata      // 仲裁后发送数据
);
    // 固定优先级仲裁: sel0 > sel1 > sel2
    always @(*) begin
        if (sel0_tvalid) begin       // ARP优先级最高
            m_txc   = sel0_txc;
            m_tvalid = sel0_tvalid;
            m_tdata = sel0_tdata;
        end else if (sel1_tvalid) begin // ICMP次之
            m_txc   = sel1_txc;
            m_tvalid = sel1_tvalid;
            m_tdata = sel1_tdata;
        end else begin                  // UDP最低
            m_txc   = sel2_txc;
            m_tvalid = sel2_tvalid;
            m_tdata = sel2_tdata;
        end
    end
endmodule
