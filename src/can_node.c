/*
 * 车载 CAN 通信与 UDS 诊断节点
 * @file    can_node.c
 * @brief   CAN 控制层实现。底层收发函数由用户注入，便于在 PC 上做单元测试。
 */
#include "can_node.h"

#include <string.h>

void can_node_init(can_node_t *dev, can_node_tx_fn tx, can_node_rx_fn rx, void *user)
{
    dev->tx = tx;
    dev->rx = rx;
    dev->user = user;
    dev->rx_dropped = 0u;
}

bool can_node_send(can_node_t *dev, uint16_t id, const uint8_t *data, uint8_t dlc)
{
    can_node_frame_t frame;

    if ((dev->tx == NULL) || (data == NULL) || (dlc > CAN_NODE_MAX_DLC)) {
        return false;
    }
    frame.id = id & CAN_NODE_STD_ID_MASK;
    memset(frame.data, 0, sizeof(frame.data));
    memcpy(frame.data, data, dlc);
    frame.dlc = dlc;
    return dev->tx(&frame, dev->user);
}

bool can_node_recv(can_node_t *dev, can_node_frame_t *out)
{
    if ((dev->rx == NULL) || (out == NULL)) {
        return false;
    }
    return dev->rx(out, dev->user);
}

uint32_t can_node_dropped(const can_node_t *dev)
{
    return dev->rx_dropped;
}
