"""
SNN 加速器 UDP 通信协议常量与包处理
"""

import struct

# 网络配置
FPGA_IP   = "192.168.0.100"
FPGA_PORT = 4660
PC_IP     = "192.168.0.1"
PC_PORT   = 22136

# 矩阵维度参数
BIG_N = 64
BIG_D = 64
UNIT_N = 8
UNIT_D = 8
K_DATA_WIDTH = 4
R_DATA_WIDTH = 7

# 矩阵大小
MATRIX_WORDS = BIG_D * 2
MATRIX_BYTES = MATRIX_WORDS * 4
R_TOTAL_WORDS = BIG_N * BIG_D // 2
R_TOTAL_BYTES = R_TOTAL_WORDS * 4
R_CHUNK_SIZE = 1024

# 包头大小
PKT_HDR_SIZE  = 8

# 包类型定义
PKT_LOAD_A      = 0x01
PKT_LOAD_B      = 0x02
PKT_LOAD_C      = 0x03
PKT_LOAD_A_STEP = 0x05
PKT_LOAD_B_STEP = 0x06
PKT_LOAD_C_STEP = 0x07
PKT_START       = 0x10
PKT_STOP        = 0x11
PKT_RESET       = 0x12
PKT_START_LIF   = 0x13
PKT_READ_R      = 0x20
PKT_RESULT      = 0x21
PKT_STATUS      = 0x30
PKT_STATUS_RESP = 0x31
PKT_CFG_LIF     = 0x40
PKT_ACK         = 0xFF
PKT_NACK        = 0xFE

# 序号计数器
_seq_counter = 0

def next_seq():
    """获取下一个包序号（16位循环）"""
    global _seq_counter
    _seq_counter = (_seq_counter + 1) & 0xFFFF
    return _seq_counter

def make_packet(pkt_type, payload=b''):
    """构造 UDP 数据包：包头(8B) + 载荷"""
    seq = next_seq()
    hdr = struct.pack('>BHH', pkt_type, seq, len(payload))
    hdr = hdr + b'\x00\x00\x00'
    return hdr + payload, seq

def parse_header(data):
    """解析 UDP 数据包头部，返回 (包类型, 序号, 载荷长度, 载荷数据)"""
    if len(data) < PKT_HDR_SIZE:
        return None, None, None, data
    pkt_type = data[0]
    seq = struct.unpack('>H', data[1:3])[0]
    payload_len = struct.unpack('>H', data[3:5])[0]
    payload = data[PKT_HDR_SIZE:PKT_HDR_SIZE + payload_len]
    return pkt_type, seq, payload_len, payload
