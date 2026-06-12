"""
SNN 加速器演示与交互模式
"""

import time
import numpy as np

from protocol import BIG_N, BIG_D, MATRIX_BYTES, R_TOTAL_BYTES
from matrix import pack_matrix_a, pack_matrix_b, pack_matrix_c, unpack_matrix_r
from reference import verify_result


def demo_identity(ctrl):
    """演示：单位矩阵 A x 全1 B^T x 全0 C"""
    print("\n=== Demo: Identity A x Ones B ^T x Zero C ===\n")
    ctrl.reset()
    time.sleep(0.1)

    A = np.zeros((BIG_N, BIG_D), dtype=np.int8)
    for i in range(min(BIG_N, BIG_D)):
        A[i, i] = 1

    B = np.ones((BIG_D, BIG_D), dtype=np.int8)

    C = np.zeros((BIG_D, BIG_D), dtype=np.int8)

    print("Loading A (identity)...")
    ctrl.load_matrix_a(A)
    print("Loading B (ones)...")
    ctrl.load_matrix_b(B)
    print("Loading C (zeros)...")
    ctrl.load_matrix_c(C)

    print("Starting compute...")
    R = ctrl.start_compute(lif_enabled=False)
    if R is not None:
        print(f"\nR matrix shape: {R.shape}")
        print(f"R min={R.min()} max={R.max()}")
        print(f"R[0:8, 0:8]:")
        for i in range(min(8, R.shape[0])):
            row = ' '.join(f'{R[i,j]:3d}' for j in range(min(8, R.shape[1])))
            print(f"  [{row}]")
        verify_result(R, [A], [B], [C])

    return R


def demo_lif(ctrl):
    """演示：LIF 1步仿真（单位矩阵 A x 全1 B^T x 全0 C）"""
    print("\n=== Demo: LIF 1-step (Identity A x Ones B^T x Zero C) ===\n")
    ctrl.reset()
    time.sleep(0.1)

    A = np.zeros((BIG_N, BIG_D), dtype=np.int8)
    for i in range(min(BIG_N, BIG_D)):
        A[i, i] = 1

    B = np.ones((BIG_D, BIG_D), dtype=np.int8)
    C = np.zeros((BIG_D, BIG_D), dtype=np.int8)

    lif_tau_m = 1
    lif_v_th = 1
    lif_v_reset = 0
    lif_t_steps = 1

    print("Configuring LIF...")
    ctrl.configure_lif(1, lif_tau_m, lif_v_th, lif_v_reset, lif_t_steps)

    print("Loading matrices...")
    ctrl.load_matrix_a(A)
    ctrl.load_matrix_b(B)
    ctrl.load_matrix_c(C)

    print("Starting compute (LIF enabled)...")
    R = ctrl.start_compute(lif_enabled=True)
    if R is not None:
        print(f"\nSpike matrix shape: {R.shape}")
        spike_count = np.count_nonzero(R)
        print(f"Spikes: {spike_count}/{R.size} neurons fired")
        print(f"R[0:8, 0:8]:")
        for i in range(min(8, R.shape[0])):
            row = ' '.join(f'{R[i,j]:1d}' for j in range(min(8, R.shape[1])))
            print(f"  [{row}]")
        verify_result(R, [A], [B], [C], lif_en=True, lif_tau_m=lif_tau_m,
                      lif_v_th=lif_v_th, lif_v_reset=lif_v_reset)

    return R


def demo_lif_multistep(ctrl):
    """演示：LIF 多步仿真（相同 ABC，重复发放）"""
    print("\n=== Demo: LIF Multi-step (Same ABC, Repeated Spiking) ===\n")
    ctrl.reset()
    time.sleep(0.1)

    A = np.zeros((BIG_N, BIG_D), dtype=np.int8)
    for i in range(min(BIG_N, BIG_D)):
        A[i, i] = 1

    B = np.eye(BIG_D, dtype=np.int8)
    C = np.eye(BIG_D, dtype=np.int8)

    lif_tau_m = 0
    lif_v_th = 2
    lif_v_reset = 0
    lif_t_steps = 6

    print(f"LIF config: tau={lif_tau_m} vth={lif_v_th} vrst={lif_v_reset} t_steps={lif_t_steps}")
    print("Expected: diagonal neurons get V=1/step, fire at V>=2, reset to 0")
    print("  Step 1: V=1  Step 2: V=2 (fire!)  Step 3: V=1  Step 4: V=2 (fire!)  ...")
    print("  Last step (6): V=2 (fire!) → spike=1 on diagonal")

    A_list = [A] * lif_t_steps
    B_list = [B] * lif_t_steps
    C_list = [C] * lif_t_steps

    print("\nLoading ABC for each step (same data)...")
    for t in range(lif_t_steps):
        ctrl.load_matrix_a_step(t, A_list[t])
        ctrl.load_matrix_b_step(t, B_list[t])
        ctrl.load_matrix_c_step(t, C_list[t])
    print(f"  {lif_t_steps} steps loaded")

    print("Starting multi-step LIF compute...")
    R = ctrl.start_lif_multi(lif_t_steps, lif_tau_m, lif_v_th, lif_v_reset)
    if R is not None:
        print(f"\nSpike matrix shape: {R.shape}")
        spike_count = np.count_nonzero(R)
        print(f"Spikes: {spike_count}/{R.size} neurons fired")
        print(f"R[0:8, 0:8]:")
        for i in range(min(8, R.shape[0])):
            row = ' '.join(f'{R[i,j]:1d}' for j in range(min(8, R.shape[1])))
            print(f"  [{row}]")
        verify_result(R, A_list, B_list, C_list, lif_en=True, lif_tau_m=lif_tau_m,
                      lif_v_th=lif_v_th, lif_v_reset=lif_v_reset)

    return R


def demo_lif_leak(ctrl):
    """演示：带漏电的 LIF 多步仿真（稀疏 A, tau=1, Vth=3）"""
    print("\n=== Demo: LIF with Leak (Sparse A, tau=1, Vth=3) ===\n")
    ctrl.reset()
    time.sleep(0.1)

    np.random.seed(7)
    A = (np.random.rand(BIG_N, BIG_D) > 0.8).astype(np.int8)
    B = np.eye(BIG_D, dtype=np.int8)
    C = np.eye(BIG_D, dtype=np.int8)

    lif_tau_m = 1
    lif_v_th = 3
    lif_v_reset = 0
    lif_t_steps = 4

    print(f"LIF config: tau={lif_tau_m} vth={lif_v_th} vrst={lif_v_reset} t_steps={lif_t_steps}")
    print("With leak (tau=1): V = V>>1 + input each step")

    A_list = [A] * lif_t_steps
    B_list = [B] * lif_t_steps
    C_list = [C] * lif_t_steps

    print("\nLoading ABC for each step...")
    for t in range(lif_t_steps):
        ctrl.load_matrix_a_step(t, A_list[t])
        ctrl.load_matrix_b_step(t, B_list[t])
        ctrl.load_matrix_c_step(t, C_list[t])
    print(f"  {lif_t_steps} steps loaded")

    print("Starting multi-step LIF compute...")
    R = ctrl.start_lif_multi(lif_t_steps, lif_tau_m, lif_v_th, lif_v_reset)
    if R is not None:
        print(f"\nSpike matrix shape: {R.shape}")
        spike_count = np.count_nonzero(R)
        print(f"Spikes: {spike_count}/{R.size} neurons fired")
        print(f"R[0:8, 0:8]:")
        for i in range(min(8, R.shape[0])):
            row = ' '.join(f'{R[i,j]:1d}' for j in range(min(8, R.shape[1])))
            print(f"  [{row}]")
        verify_result(R, A_list, B_list, C_list, lif_en=True, lif_tau_m=lif_tau_m,
                      lif_v_th=lif_v_th, lif_v_reset=lif_v_reset)

    return R


def demo_random(ctrl):
    """演示：随机二值稀疏矩阵 A x B^T x C"""
    print("\n=== Demo: Random Binary Sparse A x B^T x C ===\n")
    ctrl.reset()
    time.sleep(0.1)

    np.random.seed(42)
    A = (np.random.rand(BIG_N, BIG_D) > 0.7).astype(np.int8)
    B = (np.random.rand(BIG_D, BIG_D) > 0.5).astype(np.int8)
    C = (np.random.rand(BIG_D, BIG_D) > 0.5).astype(np.int8)

    print(f"A sparsity: {(A==0).sum()}/{A.size} zeros ({100*(A==0).mean():.1f}%)")
    print(f"B ones: {B.sum()}/{B.size}, C ones: {C.sum()}/{C.size}")
    print("Loading matrices...")
    ctrl.load_matrix_a(A)
    ctrl.load_matrix_b(B)
    ctrl.load_matrix_c(C)

    print("Starting compute...")
    R = ctrl.start_compute(lif_enabled=False)
    if R is not None:
        print(f"R min={R.min()} max={R.max()}")
        print(f"R[0:4, 0:8]:")
        for i in range(min(4, R.shape[0])):
            row = ' '.join(f'{R[i,j]:3d}' for j in range(min(8, R.shape[1])))
            print(f"  [{row}]")
        verify_result(R, [A], [B], [C])

    return R


def interactive(ctrl):
    """交互式命令行控制模式"""
    print("\nSNN Accelerator Interactive Control")
    print("Commands: load_a <file>, load_b <file>, load_c <file>,")
    print("          start, stop, reset, status, read_r,")
    print("          lif <en> [tau_m] [v_th] [v_reset] [t_steps],")
    print("          demo [identity|random|lif|lif_multi|lif_leak], quit")
    print()

    while True:
        try:
            cmd = input("snn> ").strip().split()
        except EOFError:
            break
        if not cmd:
            continue

        op = cmd[0].lower()

        if op == 'quit' or op == 'exit':
            break
        elif op == 'reset':
            ctrl.reset()
        elif op == 'status':
            ctrl.get_status()
        elif op == 'start':
            ctrl.start_compute()
        elif op == 'stop':
            ctrl.stop_compute()
        elif op == 'read_r':
            R = ctrl.read_result()
            if R is not None:
                np.save('result.npy', R)
                print(f"  Saved to result.npy ({R.shape})")
        elif op == 'load_a':
            if len(cmd) > 1:
                data = np.load(cmd[1])
                ctrl.load_matrix_a(data)
            else:
                print("  Usage: load_a <file.npy>")
        elif op == 'load_b':
            if len(cmd) > 1:
                data = np.load(cmd[1])
                ctrl.load_matrix_b(data)
            else:
                print("  Usage: load_b <file.npy>")
        elif op == 'load_c':
            if len(cmd) > 1:
                data = np.load(cmd[1])
                ctrl.load_matrix_c(data)
            else:
                print("  Usage: load_c <file.npy>")
        elif op == 'demo':
            if len(cmd) > 1 and cmd[1] == 'random':
                demo_random(ctrl)
            elif len(cmd) > 1 and cmd[1] == 'lif_multi':
                demo_lif_multistep(ctrl)
            elif len(cmd) > 1 and cmd[1] == 'lif_leak':
                demo_lif_leak(ctrl)
            elif len(cmd) > 1 and cmd[1] == 'lif':
                demo_lif(ctrl)
            else:
                demo_identity(ctrl)
        elif op == 'lif':
            if len(cmd) >= 2:
                en = int(cmd[1])
                tau_m = int(cmd[2]) if len(cmd) > 2 else 1
                v_th = int(cmd[3]) if len(cmd) > 3 else 1
                v_reset = int(cmd[4]) if len(cmd) > 4 else 0
                t_steps = int(cmd[5]) if len(cmd) > 5 else 1
                ctrl.configure_lif(en, tau_m, v_th, v_reset, t_steps)
            else:
                print("  Usage: lif <0|1> [tau_m] [v_th] [v_reset] [t_steps]")
        else:
            print(f"  Unknown: {op}")
