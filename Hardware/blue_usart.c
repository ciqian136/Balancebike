//
// Created by USER on 2026/8/5.
//
// USART2 蓝牙透传（DMA + 空闲中断 不定长接收，HAL 原生实现）
//
// 与 USART1(my_usart.c) 完全独立：各自的 DMA 缓冲、环形队列、收发函数，互不影响。
// 依赖 CubeMX 生成的 USART2 DMA 配置（DMA1_Ch6 RX循环 / Ch7 TX）以及
// stm32f1xx_it.c 中的 USART2_IRQHandler / DMA1_Channel6/7_IRQHandler。
//
// HAL 接收事件回调是全工程唯一的弱回调强实现，位于 my_usart.c；
// 该回调检测到 USART2 事件后分发到 blue_usart_handle_rx_event() / blue_usart_handle_error()。

#include "blue_usart.h"
#include "stm32f1xx_hal.h"
#include "usart.h"      /* huart2 */

/* ==================== 环形队列实现（本文件私有，不依赖 my_usart） ==================== */
typedef struct
{
    volatile uint16_t wrIdx;   /* 写索引（中断更新） */
    volatile uint16_t rdIdx;   /* 读索引（主循环更新） */
    uint16_t size;             /* 2的幂 */
    uint8_t *buf;
} bt_ring_queue_t;

static bool bt_write_block_queue(bt_ring_queue_t *q, const uint8_t *data, uint16_t len)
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

static uint16_t bt_read_block_queue(bt_ring_queue_t *q, uint8_t *data, uint16_t len)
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

/* ==================== USART2 接收状态 ==================== */
/* DMA 缓冲区（DMA1_Ch6 循环写入这里） */
static uint8_t bt_dma_rx_buf[BT_DMA_RX_BUF_SIZE];
/* 上一次已处理到的数据量 */
static uint16_t bt_last_rx_size = 0;

/* 接收数据队列 */
static uint8_t bt_queue_buf[BT_RX_QUEUE_SIZE];
static bt_ring_queue_t bt_queue_rx = {
    .wrIdx = 0,
    .rdIdx = 0,
    .size  = BT_RX_QUEUE_SIZE,
    .buf   = bt_queue_buf,
};

/* ==================== 接收事件处理 ==================== */
/*
 * 由 my_usart.c 中的 HAL_UARTEx_RxEventCallback 在检测到 USART2 事件时调用。
 * 逻辑与 USART1 相同：
 *  - rx_event_type == TC ：DMA 缓冲区写满一圈，处理 [last, 1024)，回到起点
 *  - size >= last        ：同周期内正常推进（HT/IDLE），处理 [last, size)
 *  - size <  last        ：DMA 已绕回但 TC 尚未处理，先收旧周期尾再收新周期头，
 *                          防止 uint16_t 下溢造成越界读
 */
void blue_usart_handle_rx_event(uint32_t rx_event_type, uint16_t size)
{
    if (rx_event_type == HAL_UART_RXEVENT_TC)              /* 全传输：缓冲区绕回一圈 */
    {
        uint16_t handle_size = BT_DMA_RX_BUF_SIZE - bt_last_rx_size;
        bt_write_block_queue(&bt_queue_rx, (const uint8_t *)&bt_dma_rx_buf[bt_last_rx_size], handle_size);
        bt_last_rx_size = 0;
    }
    else if (size >= bt_last_rx_size)                      /* 半传输 / 空闲：正常推进 */
    {
        uint16_t handle_size = size - bt_last_rx_size;
        if (handle_size > 0)
        {
            bt_write_block_queue(&bt_queue_rx, (const uint8_t *)&bt_dma_rx_buf[bt_last_rx_size], handle_size);
            bt_last_rx_size = size;
        }
    }
    else                                                   /* 绕回但 TC 未处理：跨周期 */
    {
        uint16_t handle_size = BT_DMA_RX_BUF_SIZE - bt_last_rx_size;
        bt_write_block_queue(&bt_queue_rx, (const uint8_t *)&bt_dma_rx_buf[bt_last_rx_size], handle_size);
        if (size > 0)
        {
            bt_write_block_queue(&bt_queue_rx, (const uint8_t *)&bt_dma_rx_buf[0], size);
        }
        bt_last_rx_size = size;
    }
}

/* 错误后重新启动 DMA 接收（HAL 错误会终止 DMA 接收，不处理则永久停止） */
void blue_usart_handle_error(void)
{
    bt_last_rx_size = 0;
    huart2.RxState = HAL_UART_STATE_READY;
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart2, bt_dma_rx_buf, BT_DMA_RX_BUF_SIZE) != HAL_OK)
    {
        huart2.RxState = HAL_UART_STATE_READY;
        (void)HAL_UARTEx_ReceiveToIdle_DMA(&huart2, bt_dma_rx_buf, BT_DMA_RX_BUF_SIZE);
    }
}

/* ==================== 对外接口 ==================== */
/*
 * USART2 DMA + 空闲中断 不定长接收初始化。
 * 前提：MX_DMA_Init() 和 MX_USART2_UART_Init() 已执行（main() 中先于本函数调用）。
 */
void blue_usart_init(void)
{
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart2, bt_dma_rx_buf, BT_DMA_RX_BUF_SIZE) != HAL_OK)
    {
        Error_Handler();
    }
}

/* 阻塞发送 */
void blue_usart_send(const uint8_t *buf, uint16_t len)
{
    HAL_UART_Transmit(&huart2, (uint8_t *)buf, len, HAL_MAX_DELAY);
}

/* 从接收队列取出数据 */
uint16_t blue_usart_receive(uint8_t *buf, uint16_t len)
{
    return bt_read_block_queue(&bt_queue_rx, buf, len);
}
