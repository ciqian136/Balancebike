//
// Created by USER on 2026/8/4.
//

#include "protocol.h"

#include <string.h>
#include "uart_tx.h"     /* 非阻塞发送 */
#include "usart.h"       /* huart1 */

// ②计算校验和（命令ID + 数据长度 + 数据内容）
uint8_t calculate_checksum(uint8_t cmd, uint16_t len, const uint8_t *data)
{
    uint8_t sum = cmd;
    sum += (len & 0xFF);                // 添加数据长度（小端模式：先低字节后高字节）
    sum += ((len >> 8) & 0xFF);
    for (uint16_t i = 0; i < len; i++)  // 添加数据内容
    {
        sum += data[i];
    }

    return sum;
}

// ③协议封包
// 参数：frame - 协议帧结构体   buffer - 发送缓冲区
// 返回：封包后的数据长度
uint16_t simple_protocol_pack(const SimpleProtocolFrame *frame, uint8_t *buffer)
{
    uint16_t idx = 0;
    buffer[idx++] = frame->head;
    buffer[idx++] = frame->cmd;
    buffer[idx++] = frame->len & 0xFF;         // 低字节
    buffer[idx++] = (frame->len >> 8) & 0xFF;  // 高字节

    if (frame->len > 0 && frame->data != NULL) {
        memcpy(&buffer[idx], frame->data, frame->len);
        idx += frame->len;
    }

    buffer[idx++] = frame->checksum;
    buffer[idx++] = frame->tail;
    return idx;
}

// ④协议发送（非阻塞，可指定目标串口）
void send_protocol_frame_uart(UART_HandleTypeDef *huart, uint8_t cmd, const uint8_t *data, uint16_t data_len)
{
    SimpleProtocolFrame frame;
    uint8_t buffer[PROTO_DATA_MAX + 6];  // 帧头+命令+长度(2)+校验+帧尾 共6字节

    if (data_len > PROTO_DATA_MAX)
    {
        return;                          // 数据过长，丢弃
    }

    // 填充帧结构
    frame.head = PROTO_HEAD;
    frame.cmd = cmd;
    frame.len = data_len;
    frame.data = (uint8_t*)data;         // 去除const限定
    frame.checksum = calculate_checksum(cmd, data_len, data);
    frame.tail = PROTO_TAIL;

    // 封包
    uint16_t frame_len = simple_protocol_pack(&frame, buffer);

    // 非阻塞发送（经 uart_send 入发送环形缓冲，由中断逐段发出）
    uart_send(huart, buffer, frame_len);
}

// 兼容旧接口：默认发往 USART1（上位机/调试）
void send_protocol_frame(uint8_t cmd, const uint8_t *data, uint16_t data_len)
{
    send_protocol_frame_uart(&huart1, cmd, data, data_len);
}

// ⑤协议解析（接收方向）：逐字节状态机（多实例，每个串口各自一个 proto_parser_t）
// 输入：p - 该串口的解析器实例；byte - 收到的1字节；out_frame - 输出
// 返回：true 表示收到一帧完整且校验正确的帧
void proto_parser_init(proto_parser_t *p)
{
    p->state    = PROTO_STATE_IDLE;
    p->data_idx = 0;
}

bool proto_parser_feed(proto_parser_t *p, uint8_t byte, SimpleProtocolFrame *out_frame)
{
    switch (p->state)
    {
    case PROTO_STATE_IDLE:
        if (byte == PROTO_HEAD)
        {
            p->state = PROTO_STATE_CMD;
        }
        break;

    case PROTO_STATE_CMD:
        p->frame.cmd = byte;
        p->state = PROTO_STATE_LEN_L;
        break;

    case PROTO_STATE_LEN_L:
        p->frame.len = byte;                          // 低字节
        p->state = PROTO_STATE_LEN_H;
        break;

    case PROTO_STATE_LEN_H:
        p->frame.len |= (uint16_t)(byte << 8);        // 高字节
        if (p->frame.len > PROTO_DATA_MAX)
        {
            p->state = PROTO_STATE_IDLE;              // 长度非法，重新同步
        }
        else
        {
            p->data_idx = 0;
            p->state = (p->frame.len > 0) ? PROTO_STATE_DATA : PROTO_STATE_CHECKSUM;
        }
        break;

    case PROTO_STATE_DATA:
        p->data[p->data_idx++] = byte;
        if (p->data_idx >= p->frame.len)
        {
            p->state = PROTO_STATE_CHECKSUM;
        }
        break;

    case PROTO_STATE_CHECKSUM:
        if (byte == calculate_checksum(p->frame.cmd, p->frame.len, p->data))
        {
            p->state = PROTO_STATE_TAIL;
        }
        else
        {
            p->state = PROTO_STATE_IDLE;              // 校验失败，重新同步
        }
        break;

    case PROTO_STATE_TAIL:
        p->state = PROTO_STATE_IDLE;                  // 无论对错都回到空闲
        if (byte == PROTO_TAIL)
        {
            out_frame->cmd  = p->frame.cmd;
            out_frame->len  = p->frame.len;
            out_frame->data = p->data;                // 指向该实例内部缓冲，随下一帧被覆盖
            return true;
        }
        break;
    }
    return false;
}
