/*
 * 车载 CAN 通信与 UDS 诊断节点
 * @file    uds_server.h
 * @brief   UDS（ISO 14229）诊断服务：会话切换、读数据、例程控制、刷写传输
 */
#ifndef UDS_SERVER_H_
#define UDS_SERVER_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define UDS_BUF_SIZE            256u

/* 支持的服务 SID */
#define UDS_SID_DIAG_SESSION    0x10u
#define UDS_SID_ECU_RESET       0x11u
#define UDS_SID_READ_DATA       0x22u
#define UDS_SID_WRITE_DATA      0x2Eu
#define UDS_SID_CLEAR_DTC       0x54u
#define UDS_SID_READ_TC         0x19u
#define UDS_SID_ROUTINE_CTRL    0x31u
#define UDS_SID_REQUEST_DOWNLOAD 0x34u
#define UDS_SID_TRANSFER_DATA   0x36u
#define UDS_SID_TRANSFER_EXIT   0x37u
#define UDS_SID_TESTER_PRESENT  0x3Eu
#define UDS_SID_NEGATIVE        0x7Fu

/* 否定响应码 NRC */
#define UDS_NRC_GENERAL         0x11u
#define UDS_NRC_SUB_FUNCTION    0x12u
#define UDS_NRC_INCORRECT_LEN   0x13u
#define UDS_NRC_CONDITIONS      0x22u
#define UDS_NRC_OUT_OF_RANGE    0x31u
#define UDS_NRC_SECURITY        0x33u
#define UDS_NRC_UPLOAD_DOWNLOAD 0x70u
#define UDS_NRC_TRANSFER_DATA   0x71u

/* 会话类型 */
#define UDS_SESSION_DEFAULT     0x01u
#define UDS_SESSION_PROGRAMMING 0x02u
#define UDS_SESSION_EXTENDED    0x03u

/* 项目 DID：设备标识、转速、槽位、会话 */
#define UDS_DID_DEVICE_NAME     0x0100u
#define UDS_DID_RPM_X10         0x0200u
#define UDS_DID_SLOT            0xF010u
#define UDS_DID_ACTIVE_SESSION  0xF186u

/* 刷写块大小：每个 TransferData 最多携带 240 字节 */
#define UDS_TRANSFER_CHUNK      240u

typedef struct {
    uint8_t  session;               /* 当前诊断会话 */
    bool     programming;           /* 是否处于刷写流程 */
    uint8_t  write_sector;          /* 当前擦除的目标槽 */
    uint8_t  security_level;        /* 安全访问等级，0 为未解锁 */
    uint16_t rpm_x10;               /* 转速原始值，单位 100 RPM */
    uint32_t active_slot_base;      /* 当前运行槽基址 */
    bool     reset_requested;       /* 诊断层请求复位 */
} uds_server_t;

void uds_server_init(uds_server_t *srv, uint32_t active_slot_base);
void uds_server_set_rpm(uds_server_t *srv, uint16_t rpm_x10);

/* 处理一帧诊断请求，写入 resp 并返回响应长度；0 表示不响应。 */
size_t uds_server_handle(uds_server_t *srv, const uint8_t *req, size_t len,
                         uint8_t *resp, size_t resp_cap);

/* 应用层挂钩：擦除槽、写入刷写块、校验镜像，由具体实现提供。 */
typedef bool (*uds_erase_fn)(uint8_t slot);
typedef bool (*uds_write_fn)(uint32_t addr, const uint8_t *data, size_t len);
typedef bool (*uds_verify_fn)(uint8_t slot);

typedef struct {
    uds_erase_fn  erase;
    uds_write_fn  write;
    uds_verify_fn verify;
} uds_flash_ops_t;

void uds_server_set_flash_ops(uds_flash_ops_t *ops);
uds_flash_ops_t *uds_server_get_flash_ops(void);

#endif /* UDS_SERVER_H_ */
