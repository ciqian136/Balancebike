//
// Created by USER on 2026/8/10.
//

#ifndef BASETEST_PID_DEBUG_H
#define BASETEST_PID_DEBUG_H

#include <stdint.h>

/* USART2(蓝牙)[...]帧解析:每收到1字节喂1次,支持 slider/joystick,帧外字节忽略 */
void pid_debug_bt_feed(uint8_t byte);

/* 上电发送一次蓝牙开启提示(bike,ready\r\n) */
void pid_debug_bt_send_boot(void);

/* 周期上报USART2曲线: [plot,target,actual]\r\n (建议40ms,蓝牙慢) */
void pid_debug_report_bt(void);

#endif //BASETEST_PID_DEBUG_H
