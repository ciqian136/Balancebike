//
// Created by USER on 2026/8/7.
//
// 通用非阻塞发送层（uart_printf / uart_send），USART2 蓝牙使用
//
// 实现：每串口一个发送环形队列（通用 queue.c），配合 HAL_UART_Transmit_IT 逐段中断发送。
//   - 发送方（主循环）queue_write 写入发送队列，无发送进行时立即尝试启动；
//   - 一段发完由 HAL_UART_TxCpltCallback（中断）复位 active，queue_read 在 tx_kick 中推进 rd；
//   - 单生产者/单消费者，发送侧与接收侧（DMA+空闲）完全独立。
//
// 依赖：CubeMX 已使能 USART2 的中断（HAL_UART_IRQHandler 负责 TXE/TC 处理）。

#include "uart_tx.h"
#include "queue.h"      /* 通用环形队列（发送缓冲） */
#include "usart.h"      /* huart2(蓝牙) */

#include <stdio.h>
#include <string.h>

/* 每串口的发送状态 */
typedef struct
{
    UART_HandleTypeDef *huart;
    ring_queue_t       txq;                             /* 发送环形队列（通用 queue.c） */
    uint8_t            ring[UART_SEND_TX_RING_SIZE];    /* 发送队列缓冲 */
    uint8_t            staging[UART_SEND_CHUNK_MAX];    /* 单次 IT 发送缓冲 */
    volatile bool      active;                          /* 是否正在 IT 发送 */
} uart_tx_t;

/* USART2 蓝牙的发送状态 */
static uart_tx_t uart_tx[1] = {
    { .huart = &huart2 },   /* 发送队列在 uart_send 首次调用时惰性初始化 */
};

static uart_tx_t *tx_get(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) return &uart_tx[0];
    return NULL;
}

/*
 * 启动下一段 IT 发送。仅在未在发送（!active）且有数据时动作。
 * 从发送队列取最多 CHUNK_MAX 字节拷入 staging（queue_read 内部处理环绕），
 * 再启动中断发送。
 * 注意：必须在关中断（发送方）或中断（TxCplt）上下文中调用。
 */
static void tx_kick(uart_tx_t *t)
{
    if (t->active)
    {
        return;
    }

    uint16_t avail = queue_used(&t->txq);                 /* 队列中待发字节数 */
    if (avail == 0)
    {
        return;
    }

    uint16_t chunk = avail;
    if (chunk > UART_SEND_CHUNK_MAX) chunk = UART_SEND_CHUNK_MAX;

    queue_read(&t->txq, t->staging, chunk);               /* 取出到暂存区并推进 rd */

    if (HAL_UART_Transmit_IT(t->huart, t->staging, chunk) == HAL_OK)
    {
        t->active = true;
    }
}

/* HAL 发送完成回调：一段 IT 发送结束后继续送下一段 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    uart_tx_t *t = tx_get(huart);
    if (t && t->active)
    {
        t->active = false;     /* rd 已在 tx_kick 的 queue_read 中推进 */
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

    if (t->txq.buf == NULL)    /* 首次使用：绑定发送队列缓冲 */
    {
        queue_init(&t->txq, t->ring, UART_SEND_TX_RING_SIZE);
    }

    if (len > queue_free(&t->txq))
    {
        __enable_irq();
        return false;          /* 空间不足，整段丢弃 */
    }

    queue_write(&t->txq, data, len);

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
