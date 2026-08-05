//
// Created by USER on 2026/8/3.
//

#ifndef BASETEST_ENCODER_H
#define BASETEST_ENCODER_H
#include "stm32f1xx_hal.h"
#include "stm32f1xx_hal_tim.h"
#include "tim.h"
#include <stdint.h>
void encoder_init(void);
int16_t encoder_get(uint8_t channel);
#endif //BASETEST_ENCODER_H
