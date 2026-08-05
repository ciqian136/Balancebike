#ifndef BASETEST_KEY_H
#define BASETEST_KEY_H

#include "stm32f1xx_hal.h"
typedef struct
{
    GPIO_TypeDef *gpiox;    // 指向 GPIO 端口的指针，例如 GPIOA、GPIOB 等。
    uint16_t pin;           // 指定 GPIO 引脚，例如 GPIO_PIN_0、GPIO_PIN_1 等。
    uint16_t ticks;         // 用于计时的变量，通常用于去抖动处理。
    uint8_t level;          // 当前按键的电平状态，高电平或低电平。
    uint8_t prev_state;     // 上一次的状态(本次状态机处理前),用于按下边沿检测。
    uint8_t id;             // 按键的唯一标识符，可以用于区分不同的按键。
    uint8_t state;          // 按键的当前状态，可能用于表示按键是否被按下或释放。
    uint8_t debounce_cnt;    // 按键去抖动计数器，用于防止按键抖动引起的误触发。
    uint8_t repeat;         // 按键重复按下的次数。
} button;
extern button btns[4];   // 按键数组(暴露给任务层,由key_proc任务读取解析)
void key_init(void);
void key_task(button *btn);
#endif