/*
 * AXI DMA（以太网收发）操作
 */

#ifndef DMA_H
#define DMA_H

#include "snn_common.h"

void dma_reset_mm2s(void);
void dma_reset_s2mm(void);
void dma_init(void);
void dma_mm2s(u32 addr, u32 len);
void dma_s2mm(u32 addr, u32 len);
int  dma_wait_mm2s(int timeout);
int  dma_wait_s2mm(int timeout);
u32  dma_get_rx_len(void);
int  tx_packet(u32 addr, u32 len);

#endif /* DMA_H */
