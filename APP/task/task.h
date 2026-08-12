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
extern uint8_t key_num;
extern uint8_t run_flag;             /* 电机运行标志(蓝牙自由文本/按键也可修改) */
extern MPU6050_pram mpu6050_data;
extern float angle;
extern float angle_acc;
extern float angle_gro;
extern PID_t pid_angle;
extern PID_t pid_speed;
extern PID_t pid_turn;
extern int16_t enc_e0;
extern int16_t enc_e1;

/* 任务函数(统一放在task.c,由调度器调用) */
void OLED_proc(void);
void key_proc(void);
void MPU6050_proc(void);
void PID_proc(void);
void led_proc(void);
void uart_proc(void);
#endif //BASETEST_TASK_H
