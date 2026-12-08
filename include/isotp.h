/*
 * 车载 CAN 通信与 UDS 诊断节点
 * @file    isotp.h
 * @brief   ISO 15765-2（ISO-TP）经典 CAN 单帧/多帧拆包重组
 */
#ifndef ISOTP_H_
#define ISOTP_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "can_node.h"

#define ISOTP_MAX_PAYLOAD      256u     /* 本节点支持的最大诊断报文长度 */
#define ISOTP_SF_MAX           7u       /* 单帧有效数据上限 */
#define ISOTP_FF_DATA          6u       /* 首帧携带的数据字节数 */
#define ISOTP_CF_DATA          7u       /* 连续帧每帧数据字节数 */
#define ISOTP_DEFAULT_BS       0u       /* 0 表示不限制连续帧块大小 */
#define ISOTP_DEFAULT_STMIN    2u       /* 连续帧最小间隔 ms */
#define ISOTP_TIMEOUT_MS       1000u    /* 组包/拆包超时 */

typedef enum {
    ISOTP_OK = 0,
    ISOTP_BUSY,
    ISOTP_TIMEOUT,
    ISOTP_OVERFLOW,
    ISOTP_ERROR
} isotp_status_t;

typedef struct {
    uint16_t tx_id;                 /* 本节点发送 CAN ID */
    uint16_t rx_id;                 /* 本节点接收 CAN ID */
    can_node_t *can;

    /* 接收状态机 */
    uint8_t  rx_buf[ISOTP_MAX_PAYLOAD];
    uint16_t rx_len;
    uint16_t rx_expected;
    uint8_t  rx_seq;                /* 期望的下一个连续帧序号 1..15 */
    bool     rx_active;
    bool     rx_done;
    uint32_t rx_deadline_ms;

    /* 发送状态机 */
    const uint8_t *tx_ptr;
    uint16_t tx_len;
    uint16_t tx_index;
    uint8_t  tx_seq;
    bool     tx_active;
    bool     tx_wait_fc;
    uint8_t  tx_bs;                 /* 剩余允许连续帧数，0 为不限 */
    uint8_t  tx_stmin;
    uint32_t tx_next_ms;
    uint32_t tx_deadline_ms;
} isotp_t;

void isotp_init(isotp_t *link, can_node_t *can, uint16_t tx_id, uint16_t rx_id);

/* 启动发送：多帧时数据指针需在发送完成前保持有效。 */
isotp_status_t isotp_send(isotp_t *link, const uint8_t *data, uint16_t len, uint32_t now_ms);
/* 把一帧匹配 rx_id 的 CAN 报文喂入接收状态机。 */
void isotp_on_frame(isotp_t *link, const can_node_frame_t *frame, uint32_t now_ms);
/* 推进发送状态机（流控等待、连续帧间隔、超时）。 */
void isotp_poll(isotp_t *link, uint32_t now_ms);

bool isotp_tx_busy(const isotp_t *link);
bool isotp_rx_ready(const isotp_t *link);
uint16_t isotp_rx_copy(isotp_t *link, uint8_t *out, uint16_t cap);
void isotp_rx_clear(isotp_t *link);
void isotp_abort(isotp_t *link);

#endif /* ISOTP_H_ */
