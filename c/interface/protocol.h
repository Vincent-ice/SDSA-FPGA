/*
 * UDP 协议包处理：ACK应答、结果发送、状态查询
 */

#ifndef PROTOCOL_H
#define PROTOCOL_H

#include "snn_common.h"

void send_ack(u8 pkt_type, u16 seq, u8 status);
void send_r_chunks_from_ddr(u16 seq);
void send_result_chunks(u16 seq);
void send_status(u16 seq);

#endif /* PROTOCOL_H */
