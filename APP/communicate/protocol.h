//
// Created by USER on 2026/8/4.
//

#ifndef BASETEST_PROTOCOL_H
#define BASETEST_PROTOCOL_H
#include "stm32f1xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

/* 协议帧：HEAD(0x55) CMD LEN_LO LEN_H DATA[LEN] CHECKSUM TAIL(0xFF) */
#define PROTO_HEAD  0x55
#define PROTO_TAIL  0xFF
#define PROTO_DATA_MAX  256   /* 数据段最大长度 */

// ①定义协议帧结构体
typedef struct
{
    uint8_t head;         // 帧头
    uint8_t cmd;          // 命令ID
    uint16_t len;         // 数据长度（小端模式）
    uint8_t *data;        // 数据内容
    uint8_t checksum;     // 校验码（和校验）
    uint8_t tail;         // 帧尾
} SimpleProtocolFrame;

uint8_t calculate_checksum(uint8_t cmd, uint16_t len, const uint8_t *data);
uint16_t simple_protocol_pack(const SimpleProtocolFrame *frame, uint8_t *buffer);
void send_protocol_frame(uint8_t cmd, const uint8_t *data, uint16_t data_len);
void send_protocol_frame_uart(UART_HandleTypeDef *huart, uint8_t cmd, const uint8_t *data, uint16_t data_len);

/* ==================== 逐字节协议解析器（多实例） ==================== */
/*
 * 每个串口各持一个 proto_parser_t 实例，各自独立解析，互不干扰。
 * 用法：
 *   proto_parser_t p;
 *   proto_parser_init(&p);
 *   每收到一字节 b： if (proto_parser_feed(&p, b, &frame)) 则得到一帧完整帧
 */
typedef enum
{
    PROTO_STATE_IDLE = 0,
    PROTO_STATE_CMD,
    PROTO_STATE_LEN_L,
    PROTO_STATE_LEN_H,
    PROTO_STATE_DATA,
    PROTO_STATE_CHECKSUM,
    PROTO_STATE_TAIL
} proto_state_t;

typedef struct
{
    proto_state_t        state;                /* 当前解析状态 */
    SimpleProtocolFrame  frame;                /* 当前拼接中的帧头/命令/长度 */
    uint8_t              data[PROTO_DATA_MAX]; /* 当前帧数据段 */
    uint16_t             data_idx;             /* 数据段已收字节数 */
} proto_parser_t;

void proto_parser_init(proto_parser_t *p);
bool proto_parser_feed(proto_parser_t *p, uint8_t byte, SimpleProtocolFrame *out_frame);

#endif //BASETEST_PROTOCOL_H
