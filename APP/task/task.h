//
// Created by USER on 2026/8/2.
//

#ifndef BASETEST_TASK_H
#define BASETEST_TASK_H
#include "stm32f1xx_hal.h"
#include "key.h"
#include "led.h"
#include "OLED.h"
#include "MPU6050.h"
#include "encoder.h"
#include "motor.h"
#include "PID.h"
extern PID_t pid_angle;
extern PID_t pid_speed;
extern PID_t pid_turn;
extern uint8_t run_flag;                 /* 运行标志(0停止/1运行),供蓝牙控制命令访问 */
extern float   angle;                    /* 互补滤波后的车体倾角(供OLED/回传) */
extern int8_t  left_pwm, right_pwm;      /* 左右轮PWM(供数据回传) */
extern float   ave_speed, dif_speed;     /* 平均速度/差分速度(供数据回传) */
/* 任务函数(统一放在task.c,由调度器调用) */
void OLED_proc(void);
void key_proc(void);
void MPU6050_proc(void);
void PID_angel_proc(void);
void PID_speed_proc(void);
void PID_turn_proc(void);
void remote_proc(void);                  /* 蓝牙摇杆遥控任务:摇杆值->速度/转向环目标 */
void led_proc(void);
void uart_proc(void);
#endif //BASETEST_TASK_H
