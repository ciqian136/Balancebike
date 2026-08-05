//
// Created by USER on 2026/8/2.
//

#ifndef BASETEST_SCHEDULE_H
#define BASETEST_SCHEDULE_H
#include "main.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"
#include "OLED.h"
#include "MPU6050.h"
#include "led.h"
#include "key.h"
typedef struct
{
    void (*func)(void);
    uint32_t run_time;
    uint32_t last_run_time;
}task;
void schedule_init(void);
void schedule_run(void);
#endif //BASETEST_SCHEDULE_H
