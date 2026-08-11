//
// Created by USER on 2026/8/11.
//

#ifndef BASETEST_QUEUE_H
#define BASETEST_QUEUE_H

#include <stdint.h>
#include <stdbool.h>

/* ==================== 通用环形队列 ==================== */
/*
 * 使用说明（不变量）：
 *  - size 必须为 2 的幂，用 (index) & (size-1) 实现环绕取模（避免除法）；
 *  - 预留 1 字节槽位（实际容量 = size-1），避免"写满恰好回绕到 rdIdx"
 *    导致空/满无法区分、整批数据不可见的问题；
 *  - 单生产者 / 单消费者：生产者只写 wrIdx，消费者只读 rdIdx，无需加锁；
 *    索引用 volatile 保证中断与主循环之间的可见性。
 *
 * 典型用法：uart_rx 用中断(生产者)写入 + 主循环(消费者)读出；
 *           uart_tx 用主循环(生产者)写入 + 发送完成中断(消费者)读出。
 */

typedef struct
{
    volatile uint16_t wrIdx;   /* 写索引（由生产者更新） */
    volatile uint16_t rdIdx;   /* 读索引（由消费者更新） */
    uint16_t size;             /* 队列大小（2的幂） */
    uint8_t *buf;              /* 队列缓冲区（调用方提供） */
} ring_queue_t;

void     queue_init(ring_queue_t *q, uint8_t *buf, uint16_t size); /* 绑定缓冲区与容量并清空 */
uint16_t queue_used(ring_queue_t *q);                              /* 队列中已用字节数 */
uint16_t queue_free(ring_queue_t *q);                              /* 剩余可写空间（预留1字节） */
bool     queue_write(ring_queue_t *q, const uint8_t *data, uint16_t len); /* 空间不足整段丢弃并返回 false */
uint16_t queue_read(ring_queue_t *q, uint8_t *data, uint16_t len);        /* 返回实际读出字节数(不足则读现有的) */
bool     queue_is_empty(ring_queue_t *q);                          /* 队列是否为空 */
void     queue_reset(ring_queue_t *q);                             /* 清空队列 */

#endif //BASETEST_QUEUE_H
