/*
 * 性能计时器
 */

#ifndef PERF_H
#define PERF_H

#include "snn_common.h"

void perf_timer_init(void);
u32  perf_timer_read(void);
void perf_reset(void);
void send_perf_data(u16 seq);

#endif /* PERF_H */
