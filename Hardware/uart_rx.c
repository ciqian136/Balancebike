//
// Created by USER on 2026/8/7.
//
// DMA + 空闲中断 不定长接收（USART1/2 统一，HAL 原生实现）
//
// 接收原理：
//   使用 HAL_UARTEx_ReceiveToIdle_DMA() 启动 DMA 循环接收 + 串口空闲中断。
//   三个接收事件（半传输HT / 全传输TC / 空闲IDLE）都会进入同一个弱回调
//   HAL_UARTEx_RxEventCallback(huart, Size)，其中 Size = 当前已写入 DMA 缓冲区的
//   字节数。回调里按 Size - last_rx_size 分段取出，写入对应串口的接收队列。
//   每个串口各持一份实例（uart_rx[] 表），用 huart->Instance 定位，互不干扰。
//
// DMA 与 NVIC 由 CubeMX 生成的 dma.c / usart.c 配置，此处不再重复配置。

#include "uart_rx.h"
#include "stm32f1xx_hal.h"
#include "usart.h"      /* huart1, huart2 */

/* ==================== 环形队列实现 ==================== */
/*
 * 说明：size 必须为 2 的幂，用 (index) & (size-1) 实现环绕。
 * 生产者（中断）只写 wrIdx，消费者（主循环）只读 rdIdx，
 * 单生产者单消费者，无需加锁。
 * 注意：预留 1 字节槽位（实际容量 size-1），避免"写满恰好回绕到 rdIdx"
 *       导致空/满无法区分、整批数据不可见的问题。
 */
bool queue_write(ring_queue_t *q, const uint8_t *data, uint16_t len)
{
    if (len == 0)
    {
        return false;
    }

    uint16_t mask = q->size - 1;
    uint16_t used = (q->wrIdx - q->rdIdx) & mask;          /* 已用字节数 */
    if ((q->size - 1U - used) < len)                       /* 空间不足（预留1字节） */
    {
        return false;                                      /* 丢弃本次数据 */
    }

    for (uint16_t i = 0; i < len; i++)
    {
        q->buf[q->wrIdx] = data[i];
        q->wrIdx = (q->wrIdx + 1) & mask;
    }
    return true;
}

uint16_t queue_read(ring_queue_t *q, uint8_t *data, uint16_t len)
{
    uint16_t mask = q->size - 1;
    uint16_t used = (q->wrIdx - q->rdIdx) & mask;          /* 已用字节数 */
    if (used < len)                                        /* 不足则只读现有的 */
    {
        len = used;
    }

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

/* ==================== 每串口的接收实例 ==================== */
typedef struct
{
    UART_HandleTypeDef *huart;          /* 关联的串口 */
    uint8_t            dma_buf[DMA_RX_BUF_SIZE];  /* DMA 循环写入这里 */
    uint16_t           last_rx_size;    /* 上一次已处理到的数据量 */
    ring_queue_t       queue;           /* 接收队列（吸收整圈写入与突发） */
    uint8_t            queue_buf[RX_QUEUE_SIZE];
} uart_rx_t;

/* USART1/USART2 各一份，与 uart_tx.c 的 uart_tx[] 表模式一致 */
static uart_rx_t uart_rx[2] = {
    { .huart = &huart1, .queue = { .wrIdx = 0, .rdIdx = 0, .size = RX_QUEUE_SIZE, .buf = NULL } },
    { .huart = &huart2, .queue = { .wrIdx = 0, .rdIdx = 0, .size = RX_QUEUE_SIZE, .buf = NULL } },
};

/* 用 huart->Instance 定位实例；不认识的串口返回 NULL */
static uart_rx_t *rx_get(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) return &uart_rx[0];
    if (huart->Instance == USART2) return &uart_rx[1];
    return NULL;
}

/* ==================== 接收事件处理 ==================== */
/*
 * 三个接收事件统一处理：
 *  - rx_event_type == TC ：DMA 缓冲区写满一圈，处理 [last, 1024)，回到起点
 *  - size >= last        ：同周期内正常推进（HT/IDLE），处理 [last, size)
 *  - size <  last        ：DMA 已绕回但 TC 尚未处理，先收旧周期尾再收新周期头，
 *                          防止 uint16_t 下溢造成越界读
 */
static void rx_handle_event(uart_rx_t *r, uint32_t rx_event_type, uint16_t size)
{
    if (rx_event_type == HAL_UART_RXEVENT_TC)              /* 全传输：缓冲区绕回一圈 */
    {
        uint16_t handle_size = DMA_RX_BUF_SIZE - r->last_rx_size;
        queue_write(&r->queue, (const uint8_t *)&r->dma_buf[r->last_rx_size], handle_size);
        r->last_rx_size = 0;
    }
    else if (size >= r->last_rx_size)                      /* 半传输 / 空闲：正常推进 */
    {
        uint16_t handle_size = size - r->last_rx_size;
        if (handle_size > 0)
        {
            queue_write(&r->queue, (const uint8_t *)&r->dma_buf[r->last_rx_size], handle_size);
            r->last_rx_size = size;
        }
    }
    else                                                   /* 绕回但 TC 未处理：跨周期 */
    {
        uint16_t handle_size = DMA_RX_BUF_SIZE - r->last_rx_size;
        queue_write(&r->queue, (const uint8_t *)&r->dma_buf[r->last_rx_size], handle_size);
        if (size > 0)
        {
            queue_write(&r->queue, (const uint8_t *)&r->dma_buf[0], size);
        }
        r->last_rx_size = size;
    }
}

/*
 * HAL 接收事件回调（弱回调的强实现，覆盖 HAL 默认空实现）。
 * 由 HAL_UART_IRQHandler / HAL_DMA_IRQHandler 在 空闲/半传输/全传输 事件时调用。
 * 全工程唯一实现，按 huart->Instance 分发到各串口的接收实例。
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    uart_rx_t *r = rx_get(huart);
    if (r != NULL)
    {
        rx_handle_event(r, huart->RxEventType, Size);
    }
}

/*
 * HAL 错误回调：溢出(ORE)/帧/噪声等错误发生时，HAL 会终止 DMA 接收
 * （清 DMAR、停 IDLE 中断），不处理的话该串口将永久停止接收。
 * 这里在错误后重新启动接收。全工程唯一实现。
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    uart_rx_t *r = rx_get(huart);
    if (r == NULL)
    {
        return;
    }

    /* 错误后 DMA 缓冲区状态不可靠，重置已处理位置 */
    r->last_rx_size = 0;

    /* 重新启动 DMA + 空闲中断接收 */
    huart->RxState = HAL_UART_STATE_READY;
    if (HAL_UARTEx_ReceiveToIdle_DMA(huart, r->dma_buf, DMA_RX_BUF_SIZE) != HAL_OK)
    {
        /* 启动失败：再尝试一次 */
        huart->RxState = HAL_UART_STATE_READY;
        (void)HAL_UARTEx_ReceiveToIdle_DMA(huart, r->dma_buf, DMA_RX_BUF_SIZE);
    }
}

/*
 * 启动指定串口的 DMA + 空闲中断 不定长接收。
 * 前提：MX_DMA_Init() 和对应的 MX_USARTx_UART_Init() 已执行
 * （两者已在 main() 中先于本函数调用）。
 */
void uart_rx_init(UART_HandleTypeDef *huart)
{
    uart_rx_t *r = rx_get(huart);
    if (r == NULL)
    {
        return;
    }

    /* 绑定接收队列缓冲（size 已在静态初始化中指定） */
    r->queue.buf = r->queue_buf;
    r->last_rx_size = 0;

    if (HAL_UARTEx_ReceiveToIdle_DMA(huart, r->dma_buf, DMA_RX_BUF_SIZE) != HAL_OK)
    {
        Error_Handler();
    }
}

/* 从指定串口的接收队列取出数据 */
uint16_t uart_rx_receive(UART_HandleTypeDef *huart, uint8_t *buf, uint16_t len)
{
    uart_rx_t *r = rx_get(huart);
    if (r == NULL)
    {
        return 0;
    }
    return queue_read(&r->queue, buf, len);
}
