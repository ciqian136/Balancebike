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

/* 任务间共享的全局变量(由各任务写入,OLED任务读取显示) */
extern uint8_t key_display_id;        // 最近单击的按键ID(key_proc任务更新)
extern MPU6050_pram mpu6050_data;     // MPU6050六轴数据(MPU6050_proc任务更新,供后续倾角控制)
extern PID_t pid_angle;
extern PID_t pid_speed;
extern PID_t pid_turn;                     // PID实例(pid_debug协议读写参数,PID_control_proc速度环计算)
extern int16_t enc_e0;                // 左轮编码器增量(PID_control_proc写入,OLED调试显示)
extern int16_t enc_e1;                // 右轮编码器增量

/* 任务函数(统一放在task.c,由调度器调用) */
void OLED_proc(void);
void key_proc(void);
void MPU6050_proc(void);
void PID_control_proc(void);
void led_proc(void);
void uart_proc(void);
#endif //BASETEST_TASK_H
