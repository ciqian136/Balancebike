//
// Created by USER on 2026/8/5.
//
// USART1 DMA + 空闲中断 不定长接收（HAL 原生实现）
//
// 接收原理：
//   使用 HAL_UARTEx_ReceiveToIdle_DMA() 启动 DMA1_Ch5 循环接收 + USART1 空闲中断。
//   三个接收事件（半传输HT / 全传输TC / 空闲IDLE）都会进入同一个弱回调
//   HAL_UARTEx_RxEventCallback(huart, Size)，其中 Size = 当前已写入 DMA 缓冲区的
//   字节数（等效于原 SPL 算法里的 recv_total_size）。
//   回调里按 Size - last_dma_rx_size 分段取出，写入接收队列。
//
// DMA 与 NVIC 由 CubeMX 生成的 dma.c / usart.c 配置，此处不再重复配置。

#include "my_usart.h"
#include "stm32f1xx_hal.h"
#include "usart.h"      /* huart1 */
#include "blue_usart.h" /* USART2 蓝牙：此处分发 USART2 事件 */

/* ==================== 环形队列实现 ==================== */
/*
 * 说明：size 必须为 2 的幂，用 (index) & (size-1) 实现环绕。
 * 生产者（中断）只写 wrIdx，消费者（主循环）只读 rdIdx，
 * 单生产者单消费者，无需加锁。
 * 注意：预留 1 字节槽位（实际容量 size-1），避免"写满恰好回绕到 rdIdx"
 *       导致空/满无法区分、整批数据不可见的问题。
 */
bool write_block_queue(ring_queue_t *q, const uint8_t *data, uint16_t len)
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

uint16_t read_block_queue(ring_queue_t *q, uint8_t *data, uint16_t len)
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

/* ==================== USART1 接收 ==================== */
/* DMA 缓冲区（CubeMX 的 hdma_usart1_rx 循环写入这里） */
static uint8_t dma_rx_buf[DMA_RX_BUF_SIZE];
/* 上一次已处理到的数据量大小 */
static uint16_t last_dma_rx_size = 0;

/* 接收数据队列（容量大于 DMA 缓冲区，吸收整圈写入与突发数据） */
static uint8_t queue_buf[RX_QUEUE_SIZE];
static ring_queue_t queue_rx = {
    .wrIdx = 0,
    .rdIdx = 0,
    .size  = RX_QUEUE_SIZE,
    .buf   = queue_buf,
};

/*
 * HAL 接收事件回调（弱回调的强实现，覆盖 HAL 默认空实现）。
 * 由 HAL_UART_IRQHandler / HAL_DMA_IRQHandler 在 空闲/半传输/全传输 事件时调用。
 *  - RxEventType == TC ：DMA 缓冲区写满一圈，处理 [last, 1024)，回到起点
 *  - Size >= last      ：同周期内正常推进（HT/IDLE），处理 [last, Size)
 *  - Size <  last      ：DMA 已绕回但 TC 事件尚未处理（HT/IDLE 先被响应），
 *                         先收旧周期 [last, 1024)，再收新周期 [0, Size)，
 *                         防止 uint16_t 下溢造成越界读
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart->Instance == USART2)             /* 蓝牙串口事件：交给 blue_usart 处理 */
    {
        blue_usart_handle_rx_event(huart->RxEventType, Size);
        return;
    }

    if (huart->Instance != USART1)
    {
        return;
    }

    if (huart->RxEventType == HAL_UART_RXEVENT_TC)      /* 全传输：缓冲区绕回一圈 */
    {
        uint16_t handle_size = DMA_RX_BUF_SIZE - last_dma_rx_size;
        write_block_queue(&queue_rx, (const uint8_t *)&dma_rx_buf[last_dma_rx_size], handle_size);
        last_dma_rx_size = 0;
    }
    else if (Size >= last_dma_rx_size)                  /* 半传输 / 空闲：正常推进 */
    {
        uint16_t handle_size = Size - last_dma_rx_size;
        if (handle_size > 0)
        {
            write_block_queue(&queue_rx, (const uint8_t *)&dma_rx_buf[last_dma_rx_size], handle_size);
            last_dma_rx_size = Size;
        }
    }
    else                                                /* 绕回但 TC 未处理：跨周期 */
    {
        uint16_t handle_size = DMA_RX_BUF_SIZE - last_dma_rx_size;
        write_block_queue(&queue_rx, (const uint8_t *)&dma_rx_buf[last_dma_rx_size], handle_size);
        if (Size > 0)
        {
            write_block_queue(&queue_rx, (const uint8_t *)&dma_rx_buf[0], Size);
        }
        last_dma_rx_size = Size;
    }
}

/*
 * HAL 错误回调：溢出(ORE)/帧/噪声等错误发生时，HAL 会终止 DMA 接收
 * （清 DMAR、停 IDLE 中断），不处理的话 USART1 将永久停止接收。
 * 这里在错误后重新启动接收。
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)             /* 蓝牙串口错误：交给 blue_usart 处理 */
    {
        blue_usart_handle_error();
        return;
    }

    if (huart->Instance != USART1)
    {
        return;
    }

    /* 错误后 DMA 缓冲区状态不可靠，重置已处理位置 */
    last_dma_rx_size = 0;

    /* 重新启动 DMA + 空闲中断接收 */
    huart->RxState = HAL_UART_STATE_READY;
    if (HAL_UARTEx_ReceiveToIdle_DMA(huart, dma_rx_buf, DMA_RX_BUF_SIZE) != HAL_OK)
    {
        /* 启动失败：再尝试一次 */
        huart->RxState = HAL_UART_STATE_READY;
        (void)HAL_UARTEx_ReceiveToIdle_DMA(huart, dma_rx_buf, DMA_RX_BUF_SIZE);
    }
}

/*
 * USART1 DMA + 空闲中断 不定长接收初始化。
 * 前提：MX_DMA_Init() 和 MX_USART1_UART_Init() 已执行
 * （两者已在 main() 中先于本函数调用）。
 */
void my_usart_init(void)
{
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart1, dma_rx_buf, DMA_RX_BUF_SIZE) != HAL_OK)
    {
        Error_Handler();
    }
}

/* 阻塞发送 */
void my_usart_send(const uint8_t *buf, uint16_t len)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)buf, len, HAL_MAX_DELAY);
}

/* 从接收队列取出数据 */
uint16_t my_usart_receive(uint8_t *buf, uint16_t len)
{
    return read_block_queue(&queue_rx, buf, len);
}
