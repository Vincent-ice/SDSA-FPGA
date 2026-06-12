"""
SNN 加速器 PC 端控制程序

功能说明：
  本程序通过 UDP 以太网与 FPGA 上的 MicroBlaze 通信，控制 SNN 加速器。
  各功能模块已拆分至独立文件：
    - protocol.py  : UDP 通信协议常量与包处理
    - matrix.py    : 矩阵数据打包与解包
    - reference.py : 参考实现与结果验证
    - demo.py      : 演示与交互模式

"""

import socket
import struct
import time
import argparse
import numpy as np

from protocol import (FPGA_IP, FPGA_PORT, PC_IP, PC_PORT,
                      PKT_HDR_SIZE, PKT_ACK, PKT_RESULT, PKT_STATUS_RESP,
                      PKT_LOAD_A, PKT_LOAD_B, PKT_LOAD_C,
                      PKT_LOAD_A_STEP, PKT_LOAD_B_STEP, PKT_LOAD_C_STEP,
                      PKT_START, PKT_START_LIF, PKT_STOP, PKT_RESET,
                      PKT_READ_R, PKT_STATUS, PKT_CFG_LIF,
                      MATRIX_BYTES, R_TOTAL_BYTES, R_DATA_WIDTH,
                      make_packet, parse_header)
from matrix import pack_matrix_a, pack_matrix_b, pack_matrix_c, unpack_matrix_r
from demo import (demo_identity, demo_lif, demo_lif_multistep,
                  demo_lif_leak, demo_random, interactive)


class SNNControl:
    """SNN 加速器 UDP 控制客户端"""

    def __init__(self, fpga_ip=FPGA_IP, fpga_port=FPGA_PORT,
                 pc_ip=PC_IP, pc_port=PC_PORT, timeout=5.0):
        self.fpga_ip = fpga_ip
        self.fpga_port = fpga_port
        self.pc_ip = pc_ip
        self.pc_port = pc_port
        self.timeout = timeout
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.settimeout(timeout)
        self.sock.bind((pc_ip, pc_port))

    def send(self, pkt_type, payload=b''):
        """发送 UDP 数据包，返回序号"""
        pkt, seq = make_packet(pkt_type, payload)
        self.sock.sendto(pkt, (self.fpga_ip, self.fpga_port))
        return seq

    def recv(self, timeout=None):
        """接收 UDP 数据包，返回 (包类型, 序号, 载荷长度, 载荷数据)"""
        if timeout is not None:
            self.sock.settimeout(timeout)
        try:
            data, addr = self.sock.recvfrom(65536)
            return parse_header(data)
        except socket.timeout:
            return None, None, None, None
        finally:
            self.sock.settimeout(self.timeout)

    def send_and_wait_ack(self, pkt_type, payload=b'', retries=3):
        """发送数据包并等待 ACK 应答，支持重试"""
        for attempt in range(retries):
            seq = self.send(pkt_type, payload)
            t0 = time.time()
            while time.time() - t0 < self.timeout:
                rtype, rseq, rlen, rdata = self.recv(timeout=1.0)
                if rtype == PKT_ACK and rseq == seq:
                    status = rdata[0] if rdata and len(rdata) > 0 else 0xFF
                    orig_type = rdata[1] if rdata and len(rdata) > 1 else 0xFF
                    return status == 0, status, orig_type
                if rtype == PKT_RESULT and rseq == seq:
                    return True, 0, rdata
                if rtype == PKT_STATUS_RESP and rseq == seq:
                    return True, 0, rdata
                if rtype is not None:
                    continue
            print(f"  Retry {attempt+1}/{retries}...")
        return False, -1, pkt_type

    def load_matrix_a(self, data):
        """加载矩阵 A 到 FPGA"""
        if isinstance(data, np.ndarray):
            data = pack_matrix_a(data)
        if len(data) < MATRIX_BYTES:
            data = data + bytes(MATRIX_BYTES - len(data))
        ok, status, _ = self.send_and_wait_ack(PKT_LOAD_A, data[:MATRIX_BYTES])
        if ok:
            print("  A matrix loaded")
        else:
            print(f"  A matrix load FAILED (status={status})")
        return ok

    def load_matrix_b(self, data):
        """加载矩阵 B 到 FPGA"""
        if isinstance(data, np.ndarray):
            data = pack_matrix_b(data)
        if len(data) < MATRIX_BYTES:
            data = data + bytes(MATRIX_BYTES - len(data))
        ok, status, _ = self.send_and_wait_ack(PKT_LOAD_B, data[:MATRIX_BYTES])
        if ok:
            print("  B matrix loaded")
        else:
            print(f"  B matrix load FAILED (status={status})")
        return ok

    def load_matrix_c(self, data):
        """加载矩阵 C 到 FPGA"""
        if isinstance(data, np.ndarray):
            data = pack_matrix_c(data)
        if len(data) < MATRIX_BYTES:
            data = data + bytes(MATRIX_BYTES - len(data))
        ok, status, _ = self.send_and_wait_ack(PKT_LOAD_C, data[:MATRIX_BYTES])
        if ok:
            print("  C matrix loaded")
        else:
            print(f"  C matrix load FAILED (status={status})")
        return ok

    def load_matrix_a_step(self, step, data):
        """加载第 step 步的矩阵 A（多步 LIF 用）"""
        if isinstance(data, np.ndarray):
            data = pack_matrix_a(data)
        if len(data) < MATRIX_BYTES:
            data = data + bytes(MATRIX_BYTES - len(data))
        payload = bytes([step]) + data[:MATRIX_BYTES]
        ok, status, _ = self.send_and_wait_ack(PKT_LOAD_A_STEP, payload)
        if not ok:
            print(f"  A step {step} load FAILED")
        return ok

    def load_matrix_b_step(self, step, data):
        """加载第 step 步的矩阵 B（多步 LIF 用）"""
        if isinstance(data, np.ndarray):
            data = pack_matrix_b(data)
        if len(data) < MATRIX_BYTES:
            data = data + bytes(MATRIX_BYTES - len(data))
        payload = bytes([step]) + data[:MATRIX_BYTES]
        ok, status, _ = self.send_and_wait_ack(PKT_LOAD_B_STEP, payload)
        if not ok:
            print(f"  B step {step} load FAILED")
        return ok

    def load_matrix_c_step(self, step, data):
        """加载第 step 步的矩阵 C（多步 LIF 用）"""
        if isinstance(data, np.ndarray):
            data = pack_matrix_c(data)
        if len(data) < MATRIX_BYTES:
            data = data + bytes(MATRIX_BYTES - len(data))
        payload = bytes([step]) + data[:MATRIX_BYTES]
        ok, status, _ = self.send_and_wait_ack(PKT_LOAD_C_STEP, payload)
        if not ok:
            print(f"  C step {step} load FAILED")
        return ok

    def start_lif_multi(self, num_steps, tau_m, v_th, v_reset, lif_enabled=True):
        """启动多步 LIF 仿真"""
        payload = struct.pack('>BHHH', num_steps, tau_m, v_th, v_reset)
        seq = self.send(PKT_START_LIF, payload)
        return self._recv_r_chunks(seq, lif_enabled=lif_enabled, timeout_mult=30)

    def _recv_r_chunks(self, seq, lif_enabled=False, timeout_mult=10):
        """接收分块传输的结果矩阵"""
        r_buf = bytearray(R_TOTAL_BYTES)
        received = 0
        t0 = time.time()
        while time.time() - t0 < self.timeout * timeout_mult:
            rtype, rseq, rlen, rdata = self.recv(timeout=self.timeout)
            if rtype == PKT_RESULT and rseq == seq:
                if rdata and len(rdata) >= 8:
                    offset = struct.unpack('<I', rdata[:4])[0]
                    total = struct.unpack('<I', rdata[4:8])[0]
                    chunk = rdata[8:]
                    if offset + len(chunk) <= R_TOTAL_BYTES:
                        r_buf[offset:offset+len(chunk)] = chunk
                        received += len(chunk)
                    if received >= R_TOTAL_BYTES:
                        print(f"  R matrix received ({received} bytes)")
                        bit_width = 1 if lif_enabled else R_DATA_WIDTH
                        return unpack_matrix_r(bytes(r_buf), bit_width)
            elif rtype == PKT_ACK and rseq == seq:
                status = rdata[0] if rdata and len(rdata) > 0 else 0xFF
                if status != 0:
                    print(f"  Compute FAILED (status={status})")
                    return None
            elif rtype is not None:
                continue
        print(f"  R matrix timeout ({received}/{R_TOTAL_BYTES} bytes)")
        return None

    def start_compute(self, lif_enabled=False, retries=3):
        """启动单次计算"""
        for attempt in range(retries):
            seq = self.send(PKT_START)
            R = self._recv_r_chunks(seq, lif_enabled=lif_enabled)
            if R is not None:
                print("  Compute completed")
                return R
            if attempt < retries - 1:
                print(f"  Start retry {attempt+1}/{retries}...")
        print("  Compute FAILED after retries")
        return None

    def stop_compute(self):
        """停止计算"""
        ok, _, _ = self.send_and_wait_ack(PKT_STOP)
        return ok

    def reset(self):
        """复位 SNN 加速器"""
        ok, _, _ = self.send_and_wait_ack(PKT_RESET)
        if ok:
            print("  SNN reset")
        return ok

    def configure_lif(self, en, tau_m=1, v_th=1, v_reset=0, t_steps=1):
        """配置 LIF 神经元参数"""
        payload = struct.pack('>BHHHB',
                              1 if en else 0,
                              tau_m & 0xFFFF,
                              v_th & 0xFFFF,
                              v_reset & 0xFFFF,
                              t_steps & 0xFF)
        ok, status, _ = self.send_and_wait_ack(PKT_CFG_LIF, payload)
        if ok:
            print(f"  LIF configured: en={en} tau_m={tau_m} v_th={v_th} v_reset={v_reset} t_steps={t_steps}")
        else:
            print(f"  LIF config FAILED (status={status})")
        return ok

    def read_result(self, lif_enabled=False):
        """读取计算结果"""
        seq = self.send(PKT_READ_R)
        return self._recv_r_chunks(seq, lif_enabled=lif_enabled)

    def get_status(self):
        """查询 SNN 加速器状态"""
        seq = self.send(PKT_STATUS)
        t0 = time.time()
        while time.time() - t0 < self.timeout:
            rtype, rseq, rlen, rdata = self.recv(timeout=1.0)
            if rtype == PKT_STATUS_RESP and rseq == seq:
                if rdata and len(rdata) >= 44:
                    st, irq, cfg, dbg, ci, ccv = struct.unpack('<IIIIII', rdata[:24])
                    lif_tau, lif_vth, lif_vrst, lif_tstep, lif_en = struct.unpack('<IIIII', rdata[24:44])
                    idle    = (st >> 0) & 1
                    running = (st >> 1) & 1
                    done    = (st >> 4) & 1
                    big_n = (cfg >> 16) & 0xFFFF
                    big_d = cfg & 0xFFFF
                    print(f"  Status: {'IDLE' if idle else 'RUNNING' if running else 'DONE' if done else f'0x{st:08X}'}")
                    print(f"  IRQ:    0x{irq:08X}")
                    print(f"  CFG:    N={big_n} D={big_d}")
                    print(f"  DEBUG:  0x{dbg:08X}")
                    print(f"  COMP:   0x{ci:08X}")
                    print(f"  COL_V:  0x{ccv:08X}")
                    print(f"  LIF:    en={lif_en&1} tau_m={lif_tau&0xFFFF} v_th={lif_vth&0xFFFF} v_reset={lif_vrst&0xFFFF} t_steps={lif_tstep&0xFF}")
                    return {'status': st, 'irq': irq, 'cfg': cfg,
                            'debug': dbg, 'comp_info': ci, 'col_valid': ccv,
                            'lif_en': lif_en & 1, 'lif_tau_m': lif_tau & 0xFFFF,
                            'lif_v_th': lif_vth & 0xFFFF, 'lif_v_reset': lif_vrst & 0xFFFF,
                            'lif_t_steps': lif_tstep & 0xFF}
                elif rdata and len(rdata) >= 24:
                    st, irq, cfg, dbg, ci, ccv = struct.unpack('<IIIIII', rdata[:24])
                    idle    = (st >> 0) & 1
                    running = (st >> 1) & 1
                    done    = (st >> 4) & 1
                    big_n = (cfg >> 16) & 0xFFFF
                    big_d = cfg & 0xFFFF
                    print(f"  Status: {'IDLE' if idle else 'RUNNING' if running else 'DONE' if done else f'0x{st:08X}'}")
                    print(f"  IRQ:    0x{irq:08X}")
                    print(f"  CFG:    N={big_n} D={big_d}")
                    print(f"  DEBUG:  0x{dbg:08X}")
                    print(f"  COMP:   0x{ci:08X}")
                    print(f"  COL_V:  0x{ccv:08X}")
                    return {'status': st, 'irq': irq, 'cfg': cfg,
                            'debug': dbg, 'comp_info': ci, 'col_valid': ccv}
        print("  Status timeout")
        return None


def main():
    parser = argparse.ArgumentParser(description='SNN Accelerator PC Control')
    parser.add_argument('--fpga-ip', default=FPGA_IP)
    parser.add_argument('--fpga-port', type=int, default=FPGA_PORT)
    parser.add_argument('--pc-ip', default=PC_IP)
    parser.add_argument('--pc-port', type=int, default=PC_PORT)
    parser.add_argument('--timeout', type=float, default=5.0)
    parser.add_argument('--demo', choices=['identity', 'random', 'lif', 'lif_multi', 'lif_leak'], default=None)
    parser.add_argument('--interactive', '-i', action='store_true')
    args = parser.parse_args()

    ctrl = SNNControl(fpga_ip=args.fpga_ip, fpga_port=args.fpga_port,
                      pc_ip=args.pc_ip, pc_port=args.pc_port,
                      timeout=args.timeout)

    print(f"SNN Accelerator Control")
    print(f"  FPGA: {args.fpga_ip}:{args.fpga_port}")
    print(f"  PC:   {args.pc_ip}:{args.pc_port}")

    if args.demo == 'identity':
        demo_identity(ctrl)
    elif args.demo == 'random':
        demo_random(ctrl)
    elif args.demo == 'lif':
        demo_lif(ctrl)
    elif args.demo == 'lif_multi':
        demo_lif_multistep(ctrl)
    elif args.demo == 'lif_leak':
        demo_lif_leak(ctrl)
    elif args.interactive or args.demo is None:
        interactive(ctrl)


if __name__ == '__main__':
    main()
