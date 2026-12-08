/*
 * 车载 CAN 通信与 UDS 诊断节点
 * @file    isotp.c
 * @brief   ISO 15765-2 经典 CAN 传输层：单帧、首帧、连续帧、流控帧
 *
 * PCI 字节高 4 位为帧类型：
 *   0 = 单帧 SF，低 4 位为长度；
 *   1 = 首帧 FF，低 4 位与下一字节拼成 12 位长度；
 *   2 = 连续帧 CF，低 4 位为序号（模 16）；
 *   3 = 流控帧 FC，低 4 位为流状态（0 继续 / 1 等待 / 2 溢出）。
 */
#include "isotp.h"

#include <string.h>

#define PCI_SF  0x0u
#define PCI_FF  0x1u
#define PCI_CF  0x2u
#define PCI_FC  0x3u
#define FC_CTS  0x0u
#define FC_WAIT 0x1u
#define FC_OVFL 0x2u

/* 相对时间统一用无符号比较，天然处理 tick 回绕。 */
static bool elapsed(uint32_t now, uint32_t since, uint32_t span)
{
    return (uint32_t)(now - since) >= span;
}

void isotp_init(isotp_t *link, can_node_t *can, uint16_t tx_id, uint16_t rx_id)
{
    memset(link, 0, sizeof(*link));
    link->tx_id = tx_id;
    link->rx_id = rx_id;
    link->can = can;
    link->tx_bs = ISOTP_DEFAULT_BS;
    link->tx_stmin = ISOTP_DEFAULT_STMIN;
}

static isotp_status_t send_sf(isotp_t *link, const uint8_t *data, uint16_t len)
{
    uint8_t frame[CAN_NODE_MAX_DLC] = {0};
    frame[0] = (uint8_t)(PCI_SF << 4) | (uint8_t)len;
    memcpy(&frame[1], data, len);
    return can_node_send(link->can, link->tx_id, frame, (uint8_t)(len + 1u))
           ? ISOTP_OK : ISOTP_ERROR;
}

static void send_fc(isotp_t *link, uint8_t status, uint8_t bs, uint8_t stmin)
{
    uint8_t frame[3] = {(uint8_t)((PCI_FC << 4) | status), bs, stmin};
    (void)can_node_send(link->can, link->tx_id, frame, 3u);
}

isotp_status_t isotp_send(isotp_t *link, const uint8_t *data, uint16_t len, uint32_t now_ms)
{
    if ((data == NULL) || (len == 0u) || (len > ISOTP_MAX_PAYLOAD)) {
        return ISOTP_ERROR;
    }
    if (link->tx_active || link->rx_active) {
        return ISOTP_BUSY;
    }

    /* 单帧：PCI + 最多 7 字节，一次发完。 */
    if (len <= ISOTP_SF_MAX) {
        return send_sf(link, data, len);
    }

    /* 多帧：先发首帧，然后等待对端流控帧。 */
    uint8_t ff[CAN_NODE_MAX_DLC] = {0};
    ff[0] = (uint8_t)((PCI_FF << 4) | ((len >> 8u) & 0x0Fu));
    ff[1] = (uint8_t)(len & 0xFFu);
    memcpy(&ff[2], data, ISOTP_FF_DATA);
    if (!can_node_send(link->can, link->tx_id, ff, CAN_NODE_MAX_DLC)) {
        return ISOTP_ERROR;
    }

    link->tx_ptr = data;
    link->tx_len = len;
    link->tx_index = ISOTP_FF_DATA;
    link->tx_seq = 1u;
    link->tx_active = true;
    link->tx_wait_fc = true;
    link->tx_bs = ISOTP_DEFAULT_BS;
    link->tx_stmin = ISOTP_DEFAULT_STMIN;
    link->tx_next_ms = now_ms;
    link->tx_deadline_ms = now_ms;
    return ISOTP_OK;
}

static void handle_sf(isotp_t *link, const uint8_t *data, uint8_t dlc)
{
    uint8_t len = data[0] & 0x0Fu;
    if ((len == 0u) || (len > ISOTP_SF_MAX) || ((uint8_t)(len + 1u) > dlc)) {
        return;
    }
    memcpy(link->rx_buf, &data[1], len);
    link->rx_len = len;
    link->rx_done = true;
    link->rx_active = false;
}

static void handle_ff(isotp_t *link, const uint8_t *data, uint8_t dlc, uint32_t now_ms)
{
    uint16_t len = (uint16_t)(((uint16_t)(data[0] & 0x0Fu) << 8) | data[1]);
    if ((len <= ISOTP_SF_MAX) || (len > ISOTP_MAX_PAYLOAD) || (dlc < CAN_NODE_MAX_DLC)) {
        send_fc(link, FC_OVFL, 0u, 0u);
        return;
    }
    memcpy(link->rx_buf, &data[2], ISOTP_FF_DATA);
    link->rx_len = ISOTP_FF_DATA;
    link->rx_expected = len;
    link->rx_seq = 1u;
    link->rx_active = true;
    link->rx_done = false;
    link->rx_deadline_ms = now_ms;
    /* 首帧收妥，发送流控：继续发送，BS=0 不限块，STMIN=2ms。 */
    send_fc(link, FC_CTS, 0u, 2u);
}

static void handle_cf(isotp_t *link, const uint8_t *data, uint8_t dlc, uint32_t now_ms)
{
    uint8_t seq = data[0] & 0x0Fu;
    if (!link->rx_active || (seq != link->rx_seq)) {
        isotp_abort(link);
        return;
    }
    uint16_t room = (uint16_t)(link->rx_expected - link->rx_len);
    uint16_t take = room < (uint16_t)(dlc - 1u) ? room : (uint16_t)(dlc - 1u);
    if (take > ISOTP_MAX_PAYLOAD - link->rx_len) {
        isotp_abort(link);
        return;
    }
    memcpy(&link->rx_buf[link->rx_len], &data[1], take);
    link->rx_len += take;
    link->rx_seq = (uint8_t)((link->rx_seq + 1u) & 0x0Fu);
    link->rx_deadline_ms = now_ms;

    if (link->rx_len >= link->rx_expected) {
        link->rx_done = true;
        link->rx_active = false;
    }
}

static void handle_fc(isotp_t *link, const uint8_t *data, uint8_t dlc)
{
    if (!link->tx_active || !link->tx_wait_fc || (dlc < 3u)) {
        return;
    }
    uint8_t status = data[0] & 0x0Fu;
    if (status == FC_WAIT) {
        link->tx_deadline_ms = 0u;   /* 等待态继续计时，由 poll 统一超时 */
        return;
    }
    if (status == FC_OVFL) {
        isotp_abort(link);
        return;
    }
    if (status == FC_CTS) {
        link->tx_bs = data[1];
        link->tx_stmin = data[2];
        link->tx_wait_fc = false;
        link->tx_next_ms = 0u;
    }
}

void isotp_on_frame(isotp_t *link, const can_node_frame_t *frame, uint32_t now_ms)
{
    if ((link == NULL) || (frame == NULL) || (frame->id != link->rx_id) || (frame->dlc == 0u)) {
        return;
    }
    uint8_t type = (uint8_t)(frame->data[0] >> 4);
    switch (type) {
        case PCI_SF: handle_sf(link, frame->data, frame->dlc); break;
        case PCI_FF: handle_ff(link, frame->data, frame->dlc, now_ms); break;
        case PCI_CF: handle_cf(link, frame->data, frame->dlc, now_ms); break;
        case PCI_FC: handle_fc(link, frame->data, frame->dlc); break;
        default: break;
    }
}

static void send_cf_frame(isotp_t *link)
{
    uint8_t frame[CAN_NODE_MAX_DLC] = {0};
    uint16_t remain = (uint16_t)(link->tx_len - link->tx_index);
    uint8_t take = remain > ISOTP_CF_DATA ? ISOTP_CF_DATA : (uint8_t)remain;

    frame[0] = (uint8_t)((PCI_CF << 4) | (link->tx_seq & 0x0Fu));
    memcpy(&frame[1], &link->tx_ptr[link->tx_index], take);
    (void)can_node_send(link->can, link->tx_id, frame, (uint8_t)(take + 1u));

    link->tx_index += take;
    link->tx_seq = (uint8_t)((link->tx_seq + 1u) & 0x0Fu);
    if (link->tx_bs > 0u) {
        --link->tx_bs;
    }
    /* 一个块发完后重新等待流控。 */
    if (link->tx_bs == 0u) {
        link->tx_wait_fc = true;
    }
}

void isotp_poll(isotp_t *link, uint32_t now_ms)
{
    if (link == NULL) {
        return;
    }

    /* 接收超时：超过 1s 未收到后续帧则丢弃本次组包。 */
    if (link->rx_active && elapsed(now_ms, link->rx_deadline_ms, ISOTP_TIMEOUT_MS)) {
        link->rx_active = false;
        link->rx_len = 0u;
    }

    if (!link->tx_active) {
        return;
    }
    if (elapsed(now_ms, link->tx_deadline_ms, ISOTP_TIMEOUT_MS)) {
        isotp_abort(link);
        return;
    }
    if (link->tx_wait_fc) {
        return;
    }
    if (!elapsed(now_ms, link->tx_next_ms, link->tx_stmin)) {
        return;
    }

    while (!link->tx_wait_fc && (link->tx_index < link->tx_len)) {
        send_cf_frame(link);
        link->tx_next_ms = now_ms;
        /* STMIN 为 0 时本轮可连续发送，否则等待下一个 tick。 */
        if (link->tx_stmin > 0u) {
            break;
        }
    }
    if (link->tx_index >= link->tx_len) {
        link->tx_active = false;
    }
}

bool isotp_tx_busy(const isotp_t *link)
{
    return link->tx_active;
}

bool isotp_rx_ready(const isotp_t *link)
{
    return link->rx_done;
}

uint16_t isotp_rx_copy(isotp_t *link, uint8_t *out, uint16_t cap)
{
    if ((out == NULL) || !link->rx_done) {
        return 0u;
    }
    uint16_t n = link->rx_len < cap ? link->rx_len : cap;
    memcpy(out, link->rx_buf, n);
    link->rx_done = false;
    link->rx_len = 0u;
    return n;
}

void isotp_rx_clear(isotp_t *link)
{
    link->rx_active = false;
    link->rx_done = false;
    link->rx_len = 0u;
}

void isotp_abort(isotp_t *link)
{
    link->tx_active = false;
    link->tx_wait_fc = false;
    link->tx_ptr = NULL;
    link->tx_len = 0u;
    link->rx_active = false;
    link->rx_done = false;
    link->rx_len = 0u;
}
