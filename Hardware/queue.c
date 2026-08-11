//
// Created by USER on 2026/8/11.
//
// 通用环形队列实现（不变量见 queue.h）：
//  - 单生产者单消费者，无需加锁；
//  - 预留 1 字节槽位，实际容量 size-1。

#include "queue.h"

void queue_init(ring_queue_t *q, uint8_t *buf, uint16_t size)
{
    q->wrIdx = 0;
    q->rdIdx = 0;
    q->size  = size;
    q->buf   = buf;
}

uint16_t queue_used(ring_queue_t *q)
{
    return (uint16_t)((q->wrIdx - q->rdIdx) & (q->size - 1));   /* 已用字节数(无符号回绕+掩码) */
}

uint16_t queue_free(ring_queue_t *q)
{
    return (uint16_t)((q->size - 1U) - queue_used(q));          /* 预留1字节后的可写空间 */
}

bool queue_write(ring_queue_t *q, const uint8_t *data, uint16_t len)
{
    if (len == 0)
    {
        return false;
    }

    if (len > queue_free(q))                                     /* 空间不足(预留1字节) */
    {
        return false;                                            /* 丢弃本次数据 */
    }

    uint16_t mask = q->size - 1;
    for (uint16_t i = 0; i < len; i++)
    {
        q->buf[q->wrIdx] = data[i];
        q->wrIdx = (q->wrIdx + 1) & mask;
    }
    return true;
}

uint16_t queue_read(ring_queue_t *q, uint8_t *data, uint16_t len)
{
    uint16_t used = queue_used(q);
    if (used < len)                                              /* 不足则只读现有的 */
    {
        len = used;
    }

    uint16_t mask = q->size - 1;
    for (uint16_t i = 0; i < len; i++)
    {
        data[i] = q->buf[q->rdIdx];
        q->rdIdx = (q->rdIdx + 1) & mask;
    }
    return len;
}

bool queue_is_empty(ring_queue_t *q)
{
    return (q->wrIdx == q->rdIdx);
}

void queue_reset(ring_queue_t *q)
{
    q->wrIdx = 0;
    q->rdIdx = 0;
}
