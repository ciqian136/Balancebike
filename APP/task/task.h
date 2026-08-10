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

/* 任务间共享的全局变量(由各任务写入,OLED任务读取显示) */
extern uint8_t key_display_id;        // 最近单击的按键ID(key_proc任务更新)
extern MPU6050_pram mpu6050_data;     // MPU6050六轴数据(MPU6050_proc任务更新)
extern int16_t encoder0;              // 编码器0增量(TIM3,encoder_proc任务更新)
extern int16_t encoder1;              // 编码器1增量(TIM4,encoder_proc任务更新)
extern int16_t motor0_value;          // 电机0目标值(-100~100,key_proc任务更新)
extern int16_t motor1_value;          // 电机1目标值(-100~100,key_proc任务更新)

/* 任务函数(统一放在task.c,由调度器调用) */
void OLED_proc(void);
void key_proc(void);
void MPU6050_proc(void);
void encoder_proc(void);
void led_proc(void);
void uart_proc(void);
#endif //BASETEST_TASK_H
