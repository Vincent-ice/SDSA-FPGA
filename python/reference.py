"""
SNN 加速器参考实现与结果验证
"""

import numpy as np
from protocol import BIG_N, BIG_D, R_DATA_WIDTH


def reference_snn(A_list, B_list, C_list, lif_en=False, lif_tau_m=1, lif_v_th=1, lif_v_reset=0):
    """
    SNN 稀疏矩阵乘法 R = A * (B^T * C) 的参考实现
    可选 LIF 神经元多步仿真
    """
    num_steps = len(A_list)
    A0 = A_list[0]
    B0 = B_list[0]
    C0 = C_list[0]
    A_bin = np.zeros((BIG_N, BIG_D), dtype=np.int32)
    B_bin = np.zeros((BIG_D, BIG_D), dtype=np.int32)
    C_bin = np.zeros((BIG_D, BIG_D), dtype=np.int32)
    A_bin[:A0.shape[0], :] = (A0 != 0).astype(np.int32)
    B_bin[:B0.shape[0], :] = (B0 != 0).astype(np.int32)
    C_bin[:C0.shape[0], :] = (C0 != 0).astype(np.int32)
    K = np.zeros((BIG_D, BIG_D), dtype=np.int32)
    for p in range(BIG_D):
        for j in range(BIG_D):
            K[p, j] = np.sum(B_bin[:, p] & C_bin[:, j])
    R = A_bin @ K
    if not lif_en:
        R_mask = R & ((1 << R_DATA_WIDTH) - 1)
        return R_mask
    V = np.zeros((BIG_N, BIG_D), dtype=np.int32)
    for t in range(num_steps):
        At = A_list[t] if t < len(A_list) else A_list[-1]
        Bt = B_list[t] if t < len(B_list) else B_list[-1]
        Ct = C_list[t] if t < len(C_list) else C_list[-1]
        A_bin = np.zeros((BIG_N, BIG_D), dtype=np.int32)
        B_bin = np.zeros((BIG_D, BIG_D), dtype=np.int32)
        C_bin = np.zeros((BIG_D, BIG_D), dtype=np.int32)
        A_bin[:At.shape[0], :] = (At != 0).astype(np.int32)
        B_bin[:Bt.shape[0], :] = (Bt != 0).astype(np.int32)
        C_bin[:Ct.shape[0], :] = (Ct != 0).astype(np.int32)
        K = np.zeros((BIG_D, BIG_D), dtype=np.int32)
        for p in range(BIG_D):
            for j in range(BIG_D):
                K[p, j] = np.sum(B_bin[:, p] & C_bin[:, j])
        R_input = A_bin @ K
        if lif_tau_m > 0:
            V = np.right_shift(V, lif_tau_m)
        V = V + R_input
        fired = V >= lif_v_th
        V = np.where(fired, lif_v_reset, V)
    spike = (V >= lif_v_th).astype(np.int32)
    return spike

def verify_result(R_fpga, A_list, B_list, C_list, lif_en=False, lif_tau_m=1, lif_v_th=1, lif_v_reset=0):
    """验证 FPGA 计算结果与参考实现是否一致"""
    R_ref = reference_snn(A_list, B_list, C_list, lif_en=lif_en, lif_tau_m=lif_tau_m,
                          lif_v_th=lif_v_th, lif_v_reset=lif_v_reset)
    match = np.array_equal(R_fpga, R_ref)
    if match:
        print(f"  Result VERIFY OK (exact match)")
    else:
        diff = np.abs(R_fpga.astype(np.int32) - R_ref.astype(np.int32))
        mismatches = np.count_nonzero(diff)
        print(f"  Result VERIFY FAIL: {mismatches}/{R_fpga.size} mismatches, max_diff={diff.max()}")
        nonzero_fpga = np.count_nonzero(R_fpga)
        nonzero_ref = np.count_nonzero(R_ref)
        print(f"  FPGA non-zero: {nonzero_fpga}, Ref non-zero: {nonzero_ref}")
        if R_fpga.shape[0] >= 4 and R_fpga.shape[1] >= 8:
            print(f"  FPGA R[0:4,0:8]:")
            for i in range(4):
                print(f"    {' '.join(f'{R_fpga[i,j]:3d}' for j in range(8))}")
            print(f"  Ref  R[0:4,0:8]:")
            for i in range(4):
                print(f"    {' '.join(f'{R_ref[i,j]:3d}' for j in range(8))}")
    return match
