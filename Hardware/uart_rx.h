//
// Created by USER on 2026/8/7.
//

#ifndef BASETEST_UART_RX_H
#define BASETEST_UART_RX_H

#include "stm32f1xx_hal.h"
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/* ==================== 接收参数 ==================== */
#define DMA_RX_BUF_SIZE  256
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
bool     queue_write(ring_queue_t *q, const uint8_t *data, uint16_t len);
uint16_t queue_read(ring_queue_t *q, uint8_t *data, uint16_t len);
bool     queue_is_empty(ring_queue_t *q);

/* ==================== DMA + 空闲中断 不定长接收（USART1/2 统一） ==================== */
/*
 * 使用说明：
 * 1. 依赖 CubeMX 生成的各串口 DMA 配置（usart.c 中 hdma_usart1_rx=DMA1_Ch5 循环 /
 *    hdma_usart2_rx=DMA1_Ch6 循环）和 dma.c 的 MX_DMA_Init()，
 *    须在 MX_USARTx_UART_Init() 之后调用 uart_rx_init(huart)；
 * 2. 接收：空闲/半传输/全传输事件由本模块的全局 HAL_UARTEx_RxEventCallback 处理，
 *    自动把收到的字节写入对应串口的接收队列；主循环调用 uart_rx_receive() 取出；
 * 3. 发送：走 Hardware/uart_tx.h 的 uart_send() / uart_printf()（非阻塞）；
 * 4. 波特率与 usart.c 中对应串口配置一致（USART1 115200，USART2 9600 蓝牙）。
 */
void     uart_rx_init(UART_HandleTypeDef *huart);
uint16_t uart_rx_receive(UART_HandleTypeDef *huart, uint8_t *buf, uint16_t len);

#endif //BASETEST_UART_RX_H
