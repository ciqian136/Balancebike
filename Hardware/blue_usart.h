//
// Created by USER on 2026/8/5.
//

#ifndef BASETEST_BLUE_USART_H
#define BASETEST_BLUE_USART_H

#include <stdint.h>
#include <stdbool.h>

/* USART2（蓝牙透传）接收参数。与 USART1(my_usart.h) 的宏完全独立 */
#define BT_DMA_RX_BUF_SIZE  1024
/* 接收队列大小（2的幂）。必须大于 DMA 缓冲区，吸收整圈写入与突发 */
#define BT_RX_QUEUE_SIZE    (2 * BT_DMA_RX_BUF_SIZE)

/* ==================== USART2 通信 ==================== */
/*
 * 使用说明：
 * 1. 依赖 CubeMX 生成的 USART2 DMA 配置（DMA1_Ch6 RX 循环 / DMA1_Ch7 TX）
 *    和 dma.c 的 MX_DMA_Init()，须在 MX_USART2_UART_Init() 之后调用 blue_usart_init()；
 * 2. 接收：DMA 循环 + 空闲中断，事件由 my_usart.c 中的 HAL 全局回调按串口分发
 *    到 blue_usart_handle_rx_event()，字节自动写入本模块的接收队列；
 *    主循环调用 blue_usart_receive() 取出；
 * 3. 发送：blue_usart_send() 阻塞发送；
 * 4. 波特率与 usart.c 中 USART2 配置一致（须与蓝牙模块实际波特率匹配）。
 */
void     blue_usart_init(void);
void     blue_usart_send(const uint8_t *buf, uint16_t len);
uint16_t blue_usart_receive(uint8_t *buf, uint16_t len);

/* ==================== HAL 回调分发入口（仅由 my_usart.c 调用） ==================== */
/* USART2 接收事件处理：rx_event_type 为 HAL_UART_RXEVENT_TC / IDLE / HT */
void     blue_usart_handle_rx_event(uint32_t rx_event_type, uint16_t size);
/* USART2 错误处理：溢出/帧错误后重新启动 DMA 接收 */
void     blue_usart_handle_error(void);

#endif //BASETEST_BLUE_USART_H
