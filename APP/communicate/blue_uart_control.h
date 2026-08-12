//
// Created by USER on 2026/8/12.
//
// 通用蓝牙控制框架(仅 USART2 蓝牙 9600)
// 支持蓝牙 APP 的 4 种控制格式,每种格式对应一个控制函数,
// 新功能在对应函数/表内扩展即可。

#ifndef BASETEST_BLUE_UART_CONTROL_H
#define BASETEST_BLUE_UART_CONTROL_H

#include <stdint.h>

/* 摇杆状态(由 joystick_control 更新,后续任务读取) */
typedef struct
{
    float lx;   /* 左摇杆 左右值 */
    float ly;   /* 左摇杆 上下值 */
    float rx;   /* 右摇杆 左右值 */
    float ry;   /* 右摇杆 上下值 */
} joystick_t;
extern joystick_t joystick;

/* ==================== 4 种控制格式的处理函数(框架) ====================
 * 蓝牙 APP 经 USART2 下发:
 *   自由文本    "run"/"stop" 等,以换行结尾          -> text_control
 *   [key,名称,down|up]                              -> key_control
 *   [slider,名称,值]                                -> slider_control
 *   [joystick,LX,LY,RX,RY]                          -> joystick_control
 *       (只用左摇杆时 RX=RY=0;反之 LX=LY=0)
 * 每种格式一个控制函数,新增功能在对应函数/表内扩展。
 * ===================================================================== */
void text_control(const char *line);
void key_control(const char *name, uint8_t state);   /* state: 1按下 0松开 */
void slider_control(const char *name, float value);
void joystick_control(float lx, float ly, float rx, float ry);

/* 帧解析:每收到 1 字节喂 1 次(由 uart_proc 调用) */
void blue_uart_feed(uint8_t byte);

/* 上电发送一次蓝牙开启提示(bike,ready\r\n) */
void blue_uart_send_boot(void);

/* 周期上报USART2曲线: [plot,angle_acc,angle_gro] (建议40ms,蓝牙慢) */
void blue_uart_report(void);

#endif //BASETEST_BLUE_UART_CONTROL_H
