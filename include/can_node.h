/*
 * 车载 CAN 通信与 UDS 诊断节点
 * @file    can_node.h
 * @brief   CAN 控制器抽象层：屏蔽底层 MCAL/SDK 差异，供 ISO-TP 与诊断层调用
 */
#ifndef CAN_NODE_H_
#define CAN_NODE_H_

#include <stdbool.h>
#include <stdint.h>

/* 经典 CAN 单帧最多 8 字节。 */
#define CAN_NODE_MAX_DLC       8u
#define CAN_NODE_STD_ID_MASK   0x7FFu

typedef struct {
    uint16_t id;                    /* 11 位标准 ID */
    uint8_t  data[CAN_NODE_MAX_DLC];
    uint8_t  dlc;
} can_node_frame_t;

/* 底层发送回调：返回 true 表示已投入发送邮箱。 */
typedef bool (*can_node_tx_fn)(const can_node_frame_t *frame, void *user);
/* 底层接收回调：返回 true 表示取到一帧。 */
typedef bool (*can_node_rx_fn)(can_node_frame_t *frame, void *user);

typedef struct {
    can_node_tx_fn tx;
    can_node_rx_fn rx;
    void *user;
    uint32_t rx_dropped;            /* 接收队列溢出计数，用于诊断 */
} can_node_t;

void can_node_init(can_node_t *dev, can_node_tx_fn tx, can_node_rx_fn rx, void *user);
bool can_node_send(can_node_t *dev, uint16_t id, const uint8_t *data, uint8_t dlc);
bool can_node_recv(can_node_t *dev, can_node_frame_t *out);
uint32_t can_node_dropped(const can_node_t *dev);

#endif /* CAN_NODE_H_ */
