/*
 * 车载 CAN 通信与 UDS 诊断节点
 * @file    uds_server.c
 * @brief   UDS 诊断服务实现
 *
 * 处理流程：CAN 帧 -> ISO-TP 组包 -> uds_server_handle() -> ISO-TP 发送响应。
 * 刷写流程遵循 0x10(编程会话) -> 0x34(请求下载) -> 0x36(传输数据) -> 0x37(退出传输) -> 0x31(校验)。
 */
#include "uds_server.h"

#include <string.h>

static uds_flash_ops_t g_flash_ops;

/* 大端写 16/32 位，诊断报文统一网络字节序。 */
static void put_be16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v >> 8u);
    p[1] = (uint8_t)v;
}

static void put_be32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24u);
    p[1] = (uint8_t)(v >> 16u);
    p[2] = (uint8_t)(v >> 8u);
    p[3] = (uint8_t)v;
}

static uint16_t get_be16(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}

static uint32_t get_be32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

static size_t negative(uint8_t *resp, uint8_t sid, uint8_t nrc)
{
    resp[0] = UDS_SID_NEGATIVE;
    resp[1] = sid;
    resp[2] = nrc;
    return 3u;
}

void uds_server_init(uds_server_t *srv, uint32_t active_slot_base)
{
    memset(srv, 0, sizeof(*srv));
    srv->session = UDS_SESSION_DEFAULT;
    srv->active_slot_base = active_slot_base;
}

void uds_server_set_rpm(uds_server_t *srv, uint16_t rpm_x10)
{
    srv->rpm_x10 = rpm_x10;
}

void uds_server_set_flash_ops(uds_flash_ops_t *ops)
{
    if (ops != NULL) {
        g_flash_ops = *ops;
    }
}

uds_flash_ops_t *uds_server_get_flash_ops(void)
{
    return &g_flash_ops;
}

/* 读数据ByIdentifier：返回 DID 内容；未知 DID 返回 NRC 0x31。 */
static size_t handle_read_data(uds_server_t *srv, const uint8_t *req, size_t len,
                               uint8_t *resp, size_t cap)
{
    if (len != 3u) {
        return negative(resp, UDS_SID_READ_DATA, UDS_NRC_INCORRECT_LEN);
    }
    uint16_t did = get_be16(&req[1]);
    resp[0] = UDS_SID_READ_DATA | 0x40u;
    put_be16(&resp[1], did);

    switch (did) {
        case UDS_DID_DEVICE_NAME: {
            static const char name[] = "CAN-UDS-NODE";
            if (cap < 2u + sizeof(name)) {
                return negative(resp, UDS_SID_READ_DATA, UDS_NRC_GENERAL);
            }
            memcpy(&resp[3], name, sizeof(name));
            return 3u + sizeof(name);
        }
        case UDS_DID_RPM_X10:
            put_be16(&resp[3], srv->rpm_x10);
            return 5u;
        case UDS_DID_SLOT:
            put_be32(&resp[3], srv->active_slot_base);
            return 7u;
        case UDS_DID_ACTIVE_SESSION:
            resp[3] = srv->session;
            return 4u;
        default:
            return negative(resp, UDS_SID_READ_DATA, UDS_NRC_OUT_OF_RANGE);
    }
}

/* 诊断会话切换：0x02 子功能进入编程会话并置位刷写标志。 */
static size_t handle_session(uds_server_t *srv, const uint8_t *req, size_t len, uint8_t *resp)
{
    if (len != 2u) {
        return negative(resp, UDS_SID_DIAG_SESSION, UDS_NRC_INCORRECT_LEN);
    }
    uint8_t target = req[1] & 0x7Fu;
    if ((target < UDS_SESSION_DEFAULT) || (target > UDS_SESSION_EXTENDED)) {
        return negative(resp, UDS_SID_DIAG_SESSION, UDS_NRC_SUB_FUNCTION);
    }
    srv->session = target;
    srv->programming = (target == UDS_SESSION_PROGRAMMING);
    resp[0] = UDS_SID_DIAG_SESSION | 0x40u;
    resp[1] = req[1];
    resp[2] = 0x00u;                    /* P2 时间参数，0 表示使用默认值 */
    resp[3] = 0x32u;                    /* P2* = 0x32 * 10ms = 500ms */
    return 4u;
}

/* 例程控制：0xFF00 擦除目标槽、0x0202 校验已下载镜像。 */
static size_t handle_routine(uds_server_t *srv, const uint8_t *req, size_t len, uint8_t *resp)
{
    if (len < 4u) {
        return negative(resp, UDS_SID_ROUTINE_CTRL, UDS_NRC_INCORRECT_LEN);
    }
    uint8_t type = req[1];
    uint16_t rid = get_be16(&req[2]);

    if (type != 0x01u) {
        return negative(resp, UDS_SID_ROUTINE_CTRL, UDS_NRC_SUB_FUNCTION);
    }
    if ((rid == 0xFF00u) && (g_flash_ops.erase != NULL)) {
        uint8_t slot = (len > 4u) ? req[4] : 1u;
        if (!g_flash_ops.erase(slot)) {
            return negative(resp, UDS_SID_ROUTINE_CTRL, UDS_NRC_CONDITIONS);
        }
        srv->write_sector = slot;
    } else if ((rid == 0x0202u) && (g_flash_ops.verify != NULL)) {
        if (!g_flash_ops.verify(srv->write_sector)) {
            return negative(resp, UDS_SID_ROUTINE_CTRL, UDS_NRC_GENERAL);
        }
    } else {
        return negative(resp, UDS_SID_ROUTINE_CTRL, UDS_NRC_OUT_OF_RANGE);
    }

    resp[0] = UDS_SID_ROUTINE_CTRL | 0x40u;
    resp[1] = type;
    put_be16(&resp[2], rid);
    return 4u;
}

/* 请求下载：返回块大小，随后进入数据传输。 */
static size_t handle_download(uds_server_t *srv, const uint8_t *req, size_t len, uint8_t *resp)
{
    if (!srv->programming) {
        return negative(resp, UDS_SID_REQUEST_DOWNLOAD, UDS_NRC_CONDITIONS);
    }
    if (len < 5u) {
        return negative(resp, UDS_SID_REQUEST_DOWNLOAD, UDS_NRC_INCORRECT_LEN);
    }
    resp[0] = UDS_SID_REQUEST_DOWNLOAD | 0x40u;
    resp[1] = 0x20u;                            /* 长度格式：1 字节地址 + 2 字节长度 */
    resp[2] = UDS_TRANSFER_CHUNK;               /* 单次 TransferData 最大块长 */
    return 3u;
}

/* 传输数据：写入一块镜像，0x78 pending 由上层在长擦写时插入。 */
static size_t handle_transfer_data(uds_server_t *srv, const uint8_t *req, size_t len,
                                   uint8_t *resp)
{
    if (!srv->programming) {
        return negative(resp, UDS_SID_TRANSFER_DATA, UDS_NRC_CONDITIONS);
    }
    if (len < 2u) {
        return negative(resp, UDS_SID_TRANSFER_DATA, UDS_NRC_INCORRECT_LEN);
    }
    size_t payload_len = len - 1u;
    if (payload_len > UDS_TRANSFER_CHUNK) {
        return negative(resp, UDS_SID_TRANSFER_DATA, UDS_NRC_TRANSFER_DATA);
    }
    if ((g_flash_ops.write != NULL) &&
        !g_flash_ops.write(srv->active_slot_base, &req[1], payload_len)) {
        return negative(resp, UDS_SID_TRANSFER_DATA, UDS_NRC_TRANSFER_DATA);
    }
    resp[0] = UDS_SID_TRANSFER_DATA | 0x40u;
    resp[1] = req[1];                           /* 回显块序号 */
    return 2u;
}

size_t uds_server_handle(uds_server_t *srv, const uint8_t *req, size_t len,
                         uint8_t *resp, size_t resp_cap)
{
    if ((srv == NULL) || (req == NULL) || (resp == NULL) || (len == 0u) || (resp_cap < 3u)) {
        return 0u;
    }
    uint8_t sid = req[0];

    switch (sid) {
        case UDS_SID_TESTER_PRESENT:
            resp[0] = UDS_SID_TESTER_PRESENT | 0x40u;
            resp[1] = 0x80u;                    /* 抑制正响应位不回显 */
            return 2u;
        case UDS_SID_DIAG_SESSION:
            return handle_session(srv, req, len, resp);
        case UDS_SID_READ_DATA:
            return handle_read_data(srv, req, len, resp, resp_cap);
        case UDS_SID_ECU_RESET:
            if ((len == 2u) && ((req[1] & 0x7Fu) == 0x01u)) {
                resp[0] = UDS_SID_ECU_RESET | 0x40u;
                resp[1] = 0x01u;
                srv->reset_requested = true;    /* 先发正响应，再由主循环执行复位 */
                return 2u;
            }
            return negative(resp, sid, UDS_NRC_SUB_FUNCTION);
        case UDS_SID_CLEAR_DTC:
            resp[0] = UDS_SID_CLEAR_DTC | 0x40u;
            return 1u;
        case UDS_SID_ROUTINE_CTRL:
            return handle_routine(srv, req, len, resp);
        case UDS_SID_REQUEST_DOWNLOAD:
            return handle_download(srv, req, len, resp);
        case UDS_SID_TRANSFER_DATA:
            return handle_transfer_data(srv, req, len, resp);
        case UDS_SID_TRANSFER_EXIT:
            if (!srv->programming) {
                return negative(resp, sid, UDS_NRC_CONDITIONS);
            }
            resp[0] = UDS_SID_TRANSFER_EXIT | 0x40u;
            return 1u;
        case UDS_SID_WRITE_DATA:
            return negative(resp, sid, UDS_NRC_SECURITY);
        default:
            return negative(resp, sid, UDS_NRC_GENERAL);
    }
}
