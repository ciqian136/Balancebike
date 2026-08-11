//
// Created by USER on 2026/8/7.
//

#ifndef BASETEST_UART_TX_H
#define BASETEST_UART_TX_H

#include "stm32f1xx_hal.h"
#include <stdbool.h>
#include <stdarg.h>

/* 非阻塞发送配置（每串口各一份） */
#define UART_SEND_TX_RING_SIZE  128   /* 发送环形缓冲大小（2 的幂） */
#define UART_SEND_CHUNK_MAX     64   /* 单次中断发送最大字节数 */

/*
 * ==================== 普通发送（非阻塞） ====================
 *
 * 内部机制：每串口一个发送环形队列（通用 queue.c）+ HAL_UART_Transmit_IT 中断逐段发送。
 *  - uart_send() 把数据拷入发送队列，若当前无发送在进行则立即启动一段 IT 发送；
 *  - 一段发完由 HAL_UART_TxCpltCallback（本模块实现）继续送下一段；
 *  - 全程不阻塞主流程，发送与接收互不影响。
 *
 * 注意：发送队列满时整段丢弃（uart_send 返回 false），请保证发送节奏不会过密。
 */

/* printf 风格格式化 + 非阻塞发送 */
void uart_printf(UART_HandleTypeDef *huart, const char *format, ...)
    __attribute__((format(printf, 2, 3)));

/* 原始字节 + 非阻塞发送；队列空间不足时整段丢弃并返回 false */
bool uart_send(UART_HandleTypeDef *huart, const uint8_t *data, uint16_t len);

#endif //BASETEST_UART_TX_H
