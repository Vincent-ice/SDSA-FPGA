一个实现脉冲Transformer中$Q\times K^T \times V$的简易加速器原型，仅供参考。

主要包含：SDSA（Spike-driven Self-Attention）算子，SpArch矩阵凝聚算法，脉动阵列，外积数据流。

代码结构树如下：

```
├─ bd                                   Vivado的block design文件
│  └─ design_1.tcl                      
|
├─ c                                    MicroBlaze嵌入式控制程序
│  ├─ interface                         
│  │  ├─ protocol.c                     UDP协议相关
│  │  ├─ protocol.h                       
│  │  ├─ uart.c                         uart串口相关
│  │  └─ uart.h                         
│  ├─ main.c                            主程序
│  ├─ peripherals                       
│  │  ├─ cdma.c                         cdma相关，SNN和ddr之间传输，但已弃用
│  │  ├─ cdma.h                            
│  │  ├─ dma.c                          dma相关，以太网收发使用
│  │  └─ dma.h                             
│  ├─ snn                              
│  │  ├─ perf.c                         性能测试相关
│  │  ├─ perf.h                            
│  │  ├─ snn.c                          SNN计算模块的控制程序
│  │  └─ snn.h                             
│  └─ snn_common.h                      公共常量、类型、全局变量声明
|
├─ python                               PC上位机控制程序
│  ├─ demo.py                           演示用程序
│  ├─ matrix.py                         矩阵生成和处理工具
│  ├─ protocol.py                       UDP包装载和解析工具
│  ├─ reference.py                      参考实现与结果验证
│  └─ snn_control.py                    主程序
|
├─ rtl                                  Verilog HDL代码
│  ├─ eth                               以太网传输相关模块
│  │  ├─ arp                            
│  │  │  ├─ arp_eth_cal_data.v          ARP帧生成模块
│  │  │  └─ arp_eth_tx.v                ARP帧发送模块       
│  │  ├─ axis                              
│  │  │  ├─ axis32_to_axis8.v           32bits转8bits的AXI-Stream位宽转换模块
│  │  │  ├─ axis8_to_axis32.v           8bits转32bits的AXI-Stream位宽转换模块
│  │  │  └─ axis_async_fifo.v           异步FIFO模块，用于跨时钟域传输数据
│  │  ├─ eth                               
│  │  │  ├─ eth_layered_rx_dispatch.v   以太网接收分发模块
│  │  │  ├─ eth_rx_crc.v                以太网接收CRC校验模块
│  │  │  ├─ eth_tx_arbiter.v            以太网发送仲裁模块
│  │  │  └─ eth_tx_crc.v                以太网发送CRC生成模块
│  │  ├─ icmp                           
│  │  │  ├─ icmp_eth_tx.v               ICMP帧发送模块
│  │  │  ├─ icmp_eth_tx_cal_check_sum.v ICMP帧校验和计算模块
│  │  │  └─ icmp_tx_gen_icmp_frame.v    ICMP帧生成模块
│  │  ├─ storage                               
│  │  │  ├─ bram_sdp.v                  单端口BRAM
│  │  │  ├─ bram_tdp_dc.v               双端口BRAM
│  │  │  └─ fifo_data.v                 同步FIFO模块
│  │  ├─ udp                               
│  │  |  └─ udp_axis_tx_engine.v        UDP帧发送模块
│  │  ├─ rgmii_to_gmii.v                RGMII转GMII模块
│  │  ├─ gmii_to_rgmii.v                GMII转RGMII模块
│  │  └─ eth_top.v                      以太网模块顶层，包含MAC和帧处理
│  └─ snn                              
│     ├─ sparse_matmul_axi4_top.v       SNN加速器顶层模块，AXI4接口
│     ├─ sparse_matmul_tiled_dual.v     SNN加速器计算核心，包含双Unit
│     ├─ include                        
│     │  └─ sparse_matmul_defines.vh    SNN加速器相关的常量和参数定义
│     └─ unit                              
│        ├─ compute                     
│        │  ├─ outer_product.v          外积计算模块
│        │  ├─ systolic_array.v         脉动阵列模块
│        │  └─ systolic_pe.v            脉动阵列PE单元
│        ├─ matmul_ctrl.v               Unit控制模块
│        ├─ sparse                      
│        │  ├─ left_shift_compressor.v  左移压缩模块
│        │  ├─ sparse_compressor.v      稀疏压缩模块
│        │  └─ zero_col_detector.v      零列检测模块
│        ├─ storage                     
│        |  ├─ input_storage.v          矩阵存储模块
│        |  └─ matrix_bram.v            矩阵存储BRAM
│        └─ sparse_matmul_top.v         Unit顶层模块
|
├─ xsa                                  Vivado的硬件平台文件
|  └─ design_1_wrapper.xsa              
|
└─ README.md                            本文件
```