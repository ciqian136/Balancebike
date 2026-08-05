//
// Created by USER on 2026/8/3.
//

#ifndef BASETEST_MOTOR_H
#define BASETEST_MOTOR_H
#include "stm32f1xx_hal.h"
#include "tim.h"
void motor_init(void);
void motor_set(uint8_t channel, int8_t value);
#endif //BASETEST_MOTOR_H
