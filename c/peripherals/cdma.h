/*
 * CDMA（中央 DMA）操作：DDR 与 SNN BRAM 间数据搬运
 */

#ifndef CDMA_H
#define CDMA_H

#include "snn_common.h"

void cdma_reset(void);
int  cdma_wait(int timeout);
void cdma_init(void);
int  cdma_xfer(u32 src, u32 dst, u32 len);
int  cdma_ddr_to_snn(u32 ddr, u32 bram, u32 len);
int  cdma_snn_to_ddr(u32 bram, u32 ddr, u32 len);

#endif /* CDMA_H */
