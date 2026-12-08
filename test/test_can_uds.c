/*
 * 车载 CAN 通信与 UDS 诊断节点
 * @file    test_can_uds.c
 * @brief   PC 端单元测试：用软件 CAN 总线验证 ISO-TP 组包与 UDS 服务
 *          编译：gcc -std=c11 -Iinclude test/test_can_uds.c src/*.c -o test_can_uds
 */
#include "isotp.h"
#include "uds_server.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

/* 软件 CAN 总线：记录对端发出的帧，测试时手动回放。 */
typedef struct {
    can_node_frame_t tx_frames[64];
    int tx_count;
    can_node_frame_t rx_frames[64];
    int rx_count;
    int rx_index;
} bus_t;

static bool bus_tx(const can_node_frame_t *f, void *user)
{
    bus_t *bus = (bus_t *)user;
    if (bus->tx_count < 64) {
        bus->tx_frames[bus->tx_count++] = *f;
    }
    return true;
}

static bool bus_rx(can_node_frame_t *f, void *user)
{
    bus_t *bus = (bus_t *)user;
    if (bus->rx_index >= bus->rx_count) {
        return false;
    }
    *f = bus->rx_frames[bus->rx_index++];
    return true;
}

static void feed(isotp_t *link, bus_t *bus, uint32_t now)
{
    can_node_frame_t f;
    while (can_node_recv(link->can, &f)) {
        isotp_on_frame(link, &f, now);
    }
}

/* 用例1：短报文走单帧，一次收发完成。 */
static void test_single_frame(void)
{
    bus_t a = {0}, b = {0};
    can_node_t ca, cb;
    isotp_t la, lb;
    can_node_init(&ca, bus_tx, bus_rx, &a);
    can_node_init(&cb, bus_tx, bus_rx, &b);
    isotp_init(&la, &ca, 0x7E0, 0x7E8);
    isotp_init(&lb, &cb, 0x7E8, 0x7E0);

    const uint8_t req[] = {0x3E, 0x00};
    assert(isotp_send(&la, req, sizeof(req), 0) == ISOTP_OK);
    /* la 发出的帧进入 b 的接收队列 */
    b.rx_frames[b.rx_count++] = a.tx_frames[0];
    feed(&lb, &b, 1);

    uint8_t out[8] = {0};
    assert(isotp_rx_ready(&lb));
    assert(isotp_rx_copy(&lb, out, sizeof(out)) == sizeof(req));
    assert(memcmp(out, req, sizeof(req)) == 0);
    puts("[PASS] 单帧短报文收发");
}

/* 用例2：长报文拆成首帧+连续帧，接收端按序重组。 */
static void test_multi_frame(void)
{
    bus_t a = {0}, b = {0};
    can_node_t ca, cb;
    isotp_t la, lb;
    can_node_init(&ca, bus_tx, bus_rx, &a);
    can_node_init(&cb, bus_tx, bus_rx, &b);
    isotp_init(&la, &ca, 0x7E0, 0x7E8);
    isotp_init(&lb, &cb, 0x7E8, 0x7E0);

    uint8_t payload[20];
    for (int i = 0; i < 20; ++i) {
        payload[i] = (uint8_t)i;
    }
    assert(isotp_send(&la, payload, sizeof(payload), 0) == ISOTP_OK);
    assert(a.tx_count == 1);                    /* 首帧已发出 */
    assert((a.tx_frames[0].data[0] >> 4) == 1); /* PCI=首帧 */

    /* 首帧 -> 对端，触发流控帧回送 */
    b.rx_frames[b.rx_count++] = a.tx_frames[0];
    feed(&lb, &b, 1);
    assert(a.tx_count >= 1);
    /* lb 回复的流控帧被 a 收到 */
    int fc_index = b.tx_count - 1;
    a.rx_frames[a.rx_count++] = b.tx_frames[fc_index];
    feed(&la, &a, 2);

    /* la 继续发送连续帧，全部投递给 lb */
    for (uint32_t t = 3; t < 30; ++t) {
        isotp_poll(&la, t * 5);
        while (a.tx_count > 1 && b.rx_count < 64) {
            /* 只回放尚未投递的连续帧 */
            static int delivered = 1;
            if (delivered >= a.tx_count) break;
            b.rx_frames[b.rx_count++] = a.tx_frames[delivered++];
        }
        feed(&lb, &b, t * 5);
        if (isotp_rx_ready(&lb)) break;
    }

    uint8_t out[32] = {0};
    assert(isotp_rx_ready(&lb));
    uint16_t n = isotp_rx_copy(&lb, out, sizeof(out));
    assert(n == sizeof(payload));
    assert(memcmp(out, payload, n) == 0);
    puts("[PASS] 多帧拆分与按序重组");
}

/* 用例3：UDS 会话切换 + 读 DID 0x0200 转速。 */
static void test_uds_read_did(void)
{
    uds_server_t srv;
    uds_server_init(&srv, 0x00010000u);
    uds_server_set_rpm(&srv, 1234);

    uint8_t resp[64] = {0};
    uint8_t session_req[] = {0x10, 0x02};
    size_t n = uds_server_handle(&srv, session_req, sizeof(session_req), resp, sizeof(resp));
    assert(n == 4u);
    assert(resp[0] == 0x50u);
    assert(srv.session == UDS_SESSION_PROGRAMMING);

    uint8_t read_req[] = {0x22, 0x02, 0x00};
    n = uds_server_handle(&srv, read_req, sizeof(read_req), resp, sizeof(resp));
    assert(n == 5u);
    assert(resp[0] == 0x62u);
    assert(resp[3] == 0x04u && resp[4] == 0xD2u);  /* 1234 = 0x04D2 */

    uint8_t wrong[] = {0x22, 0x99, 0x99};
    n = uds_server_handle(&srv, wrong, sizeof(wrong), resp, sizeof(resp));
    assert(n == 3u && resp[0] == 0x7Fu && resp[2] == 0x31u);
    puts("[PASS] UDS 会话切换与 DID 读取");
}

/* 用例4：刷写流程 0x34 -> 0x36 -> 0x37，并校验写入数据。 */
static bool g_erase(uint8_t slot) { (void)slot; return true; }
static bool g_verify(uint8_t slot) { (void)slot; return true; }
static uint8_t g_img[32];
static size_t g_img_len;
static bool g_write(uint32_t addr, const uint8_t *data, size_t len)
{
    (void)addr;
    if (g_img_len + len > sizeof(g_img)) return false;
    memcpy(&g_img[g_img_len], data, len);
    g_img_len += len;
    return true;
}

static void test_uds_download(void)
{
    uds_server_t srv;
    uds_server_init(&srv, 0x00048000u);
    uds_flash_ops_t ops = {g_erase, g_write, g_verify};
    uds_server_set_flash_ops(&ops);
    g_img_len = 0u;

    uint8_t resp[32] = {0};
    uint8_t session[] = {0x10, 0x02};
    uds_server_handle(&srv, session, sizeof(session), resp, sizeof(resp));

    uint8_t download[] = {0x34, 0x00, 0x00, 0x00, 0x10};
    size_t n = uds_server_handle(&srv, download, sizeof(download), resp, sizeof(resp));
    assert(n == 3u && resp[0] == 0x74u && resp[2] == UDS_TRANSFER_CHUNK);

    uint8_t data[] = {0x36, 0x01, 0xDE, 0xAD, 0xBE, 0xEF};
    n = uds_server_handle(&srv, data, sizeof(data), resp, sizeof(resp));
    assert(n == 2u && resp[0] == 0x76u && resp[1] == 0x01u);
    assert(g_img_len == 4u && g_img[0] == 0xDEu && g_img[3] == 0xEFu);

    uint8_t exit_req[] = {0x37};
    n = uds_server_handle(&srv, exit_req, sizeof(exit_req), resp, sizeof(resp));
    assert(n == 1u && resp[0] == 0x77u);
    puts("[PASS] UDS 刷写流程与块写入");
}

int main(void)
{
    test_single_frame();
    test_multi_frame();
    test_uds_read_did();
    test_uds_download();
    puts("ALL TESTS PASSED");
    return 0;
}
