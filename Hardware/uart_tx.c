//
// Created by USER on 2026/8/7.
//
// 通用非阻塞发送层（uart_printf / uart_send），USART1/2 共用
//
// 实现：每串口一个发送环形缓冲，配合 HAL_UART_Transmit_IT 逐段中断发送。
//   - 发送方（主循环）只写 wr，写入环形缓冲并尝试启动发送；
//   - HAL_UART_TxCpltCallback（中断）推进 rd，并在有剩余数据时继续发下一段；
//   - 单生产者/单消费者，发送侧与接收侧（DMA+空闲）完全独立。
//
// 依赖：CubeMX 已使能 USART1/2 的中断（HAL_UART_IRQHandler 负责 TXE/TC 处理）。

#include "uart_tx.h"
#include "usart.h"      /* huart1, huart2 */

#include <stdio.h>
#include <string.h>

/* 每串口的发送状态 */
typedef struct
{
    UART_HandleTypeDef *huart;
    uint8_t            ring[UART_SEND_TX_RING_SIZE];   /* 发送环形缓冲 */
    volatile uint16_t  wr;                              /* 写索引（主循环） */
    volatile uint16_t  rd;                              /* 读索引（TxCplt 中断） */
    uint8_t            staging[UART_SEND_CHUNK_MAX];    /* 单次 IT 发送缓冲 */
    volatile bool      active;                          /* 是否正在 IT 发送 */
    volatile uint16_t  last_len;                        /* 上一次 IT 发送字节数 */
} uart_tx_t;

/* [0]=USART1, [1]=USART2 */
static uart_tx_t uart_tx[2] = {
    { .huart = &huart1 },
    { .huart = &huart2 },
};

static uart_tx_t *tx_get(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) return &uart_tx[0];
    if (huart->Instance == USART2) return &uart_tx[1];
    return NULL;
}

/*
 * 启动下一段 IT 发送。仅在未在发送（!active）且有数据时动作。
 * 从环形缓冲取"到环尾为止的连续段"拷入 staging，再启动中断发送。
 * 注意：必须在关中断（发送方）或中断（TxCplt）上下文中调用。
 */
static void tx_kick(uart_tx_t *t)
{
    if (t->active)
    {
        return;
    }

    uint16_t avail = (uint16_t)(t->wr - t->rd);           /* 队列中字节数 */
    if (avail == 0)
    {
        return;
    }

    uint16_t mask  = UART_SEND_TX_RING_SIZE - 1;
    uint16_t chunk = UART_SEND_TX_RING_SIZE - (t->rd & mask); /* 到环尾的连续长度 */
    if (chunk > avail) chunk = avail;
    if (chunk > UART_SEND_CHUNK_MAX) chunk = UART_SEND_CHUNK_MAX;

    for (uint16_t i = 0; i < chunk; i++)
    {
        t->staging[i] = t->ring[(t->rd + i) & mask];
    }

    if (HAL_UART_Transmit_IT(t->huart, t->staging, chunk) == HAL_OK)
    {
        t->active   = true;
        t->last_len = chunk;
    }
}

/* HAL 发送完成回调：一段 IT 发送结束后继续送下一段 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    uart_tx_t *t = tx_get(huart);
    if (t && t->active)
    {
        t->rd += t->last_len;
        t->active = false;
        tx_kick(t);            /* 队列还有数据则继续发送 */
    }
}

/* 原始字节 + 非阻塞发送；空间不足整段丢弃 */
bool uart_send(UART_HandleTypeDef *huart, const uint8_t *data, uint16_t len)
{
    uart_tx_t *t = tx_get(huart);
    if (t == NULL || len == 0)
    {
        return false;
    }

    __disable_irq();           /* 与 TxCplt 中断互斥，保证写入/启动原子性 */

    uint16_t mask       = UART_SEND_TX_RING_SIZE - 1;
    uint16_t used       = (uint16_t)(t->wr - t->rd);
    uint16_t free_space = UART_SEND_TX_RING_SIZE - used;
    if (len > free_space)
    {
        __enable_irq();
        return false;          /* 空间不足，整段丢弃 */
    }

    for (uint16_t i = 0; i < len; i++)
    {
        t->ring[(t->wr + i) & mask] = data[i];
    }
    t->wr += len;

    tx_kick(t);
    __enable_irq();
    return true;
}

/* printf 风格格式化 + 非阻塞发送 */
void uart_printf(UART_HandleTypeDef *huart, const char *format, ...)
{
    char buf[UART_SEND_CHUNK_MAX];
    va_list ap;
    va_start(ap, format);
    int len = vsnprintf(buf, sizeof(buf), format, ap);
    va_end(ap);
    if (len > 0)
    {
        uart_send(huart, (const uint8_t *)buf, (uint16_t)len);
    }
}
