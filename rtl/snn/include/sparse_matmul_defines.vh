// ============================================================================
// 文件名: sparse_matmul_defines.vh
// 功能描述: 稀疏矩阵乘法加速器的全局宏定义文件
//          定义了稀疏矩阵乘法运算中使用的默认参数和状态机编码
// ============================================================================

`ifndef SPARSE_MATMUL_DEFINES_VH
`define SPARSE_MATMUL_DEFINES_VH

// ---- 默认参数定义 ----
`define N_DEFAULT 8              // 矩阵A的列数（稀疏向量维度）默认值
`define D_DEFAULT 8              // 矩阵B/C的维度（脉动阵列规模）默认值
`define K_DATA_WIDTH_DEFAULT 8   // K矩阵数据位宽默认值（单位: bit）
`define R_DATA_WIDTH_DEFAULT 16  // R结果矩阵数据位宽默认值（单位: bit）

// ---- 状态机状态编码定义 ----
// 稀疏矩阵乘法控制状态机，共6个状态
`define S_IDLE       4'd0        // 空闲状态，等待启动信号
`define S_LOAD       4'd1        // 加载状态，将输入数据加载到内部存储
`define S_DETECT     4'd2        // 检测状态，检测稀疏向量中的非零元素位置
`define S_COMPRESS_K 4'd3        // 压缩K状态，根据稀疏性压缩K矩阵的行数据
`define S_COMPUTE_R  4'd4        // 计算R状态，执行外积运算并累加结果
`define S_OUTPUT     4'd5        // 输出状态，将计算结果输出

`endif
