"""
SNN 加速器矩阵数据打包与解包
"""

import numpy as np
from protocol import BIG_N, BIG_D, MATRIX_WORDS, MATRIX_BYTES, R_TOTAL_WORDS, R_TOTAL_BYTES, R_DATA_WIDTH


def pack_matrix_bcol(mat, n_rows, n_cols):
    """将二值矩阵按列打包为 BRAM 格式（每列2个32位字：低32位+高32位）"""
    raw = np.zeros(MATRIX_WORDS, dtype=np.uint32)
    for col in range(n_cols):
        lo = 0
        for row in range(min(32, n_rows)):
            if mat[row, col] != 0:
                lo |= (1 << row)
        raw[col * 2] = lo
        hi = 0
        for row in range(min(32, n_rows - 32)) if n_rows > 32 else range(0):
            if mat[32 + row, col] != 0:
                hi |= (1 << row)
        raw[col * 2 + 1] = hi
    return raw.tobytes()[:MATRIX_BYTES]

def pack_matrix_a(mat):
    """打包矩阵 A (BIG_N x BIG_D)"""
    return pack_matrix_bcol(mat, BIG_N, BIG_D)

def pack_matrix_b(mat):
    """打包矩阵 B (BIG_D x BIG_D)"""
    return pack_matrix_bcol(mat, BIG_D, BIG_D)

def pack_matrix_c(mat):
    """打包矩阵 C (BIG_D x BIG_D)"""
    return pack_matrix_bcol(mat, BIG_D, BIG_D)

def unpack_matrix_r(raw_bytes, bit_width=R_DATA_WIDTH):
    """解包结果矩阵 R，每个32位字包含2个结果（低16位+高16位）"""
    words = np.frombuffer(raw_bytes[:R_TOTAL_BYTES], dtype=np.uint32)
    mat = np.zeros((BIG_N, BIG_D), dtype=np.int32)
    if bit_width == 1:
        for w_idx in range(R_TOTAL_WORDS):
            row = (w_idx * 2) // BIG_D
            col = (w_idx * 2) % BIG_D
            word = int(words[w_idx])
            lo = word & 1
            hi = (word >> 16) & 1
            if row < BIG_N and col < BIG_D:
                mat[row, col] = lo
            if row < BIG_N and col + 1 < BIG_D:
                mat[row, col + 1] = hi
    else:
        mask = (1 << bit_width) - 1
        for w_idx in range(R_TOTAL_WORDS):
            row = (w_idx * 2) // BIG_D
            col = (w_idx * 2) % BIG_D
            word = int(words[w_idx])
            lo = word & mask
            hi = (word >> 16) & mask
            if row < BIG_N and col < BIG_D:
                mat[row, col] = lo
            if row < BIG_N and col + 1 < BIG_D:
                mat[row, col + 1] = hi
    return mat
