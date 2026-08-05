//
// Created by USER on 2026/8/5.
//

#ifndef BASETEST_MY_USART_H
#define BASETEST_MY_USART_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define DMA_RX_BUF_SIZE  1024
/* 接收队列大小（2的幂）。队列是中断与主循环之间的缓冲，
 * 必须大于 DMA 缓冲区才能吸收"整圈"写入，减少突发数据丢失。
 * 这里取 2×DMA_RX_BUF_SIZE。 */
#define RX_QUEUE_SIZE    (2 * DMA_RX_BUF_SIZE)

/* 环形队列（size 必须为 2 的幂；预留1字节区分空/满，实际可用容量为 size-1） */
typedef struct
{
    volatile uint16_t wrIdx;   /* 写索引（由生产者更新） */
    volatile uint16_t rdIdx;   /* 读索引（由消费者更新） */
    uint16_t size;             /* 队列大小（2的幂） */
    uint8_t *buf;              /* 队列缓冲区 */
} ring_queue_t;

/* ==================== 环形队列操作 ==================== */
bool     write_block_queue(ring_queue_t *q, const uint8_t *data, uint16_t len);
uint16_t read_block_queue(ring_queue_t *q, uint8_t *data, uint16_t len);
bool     queue_is_empty(ring_queue_t *q);

/* ==================== USART1 通信 ==================== */
/*
 * 使用说明：
 * 1. 依赖 CubeMX 生成的 HAL DMA 配置（usart.c 中的 hdma_usart1_rx，DMA1_Ch5 循环模式）
 *    和 dma.c 中的 MX_DMA_Init()，须在其后调用 my_usart_init()；
 * 2. 接收：空闲/半传输/全传输中断由 HAL_UARTEx_RxEventCallback 处理，
 *    自动把收到的字节写入接收队列；主循环调用 my_usart_receive() 取出；
 * 3. 发送：my_usart_send() 阻塞发送；
 * 4. 波特率与 usart.c 中 USART1 配置一致（115200）。
 */
void     my_usart_init(void);
void     my_usart_send(const uint8_t *buf, uint16_t len);
uint16_t my_usart_receive(uint8_t *buf, uint16_t len);

#endif //BASETEST_MY_USART_H
