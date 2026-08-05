//
// Created by USER on 2026/8/3.
//

#include "motor.h"
//电机均为6v使用TB6612控制
//电机0
#define MOTOR0_PORT0 GPIOB
#define MOTOR0_PIN0 GPIO_PIN_12

#define MOTOR0_PORT1 GPIOB
#define MOTOR0_PIN1 GPIO_PIN_13
//电机1
#define MOTOR1_PORT0 GPIOB
#define MOTOR1_PIN0 GPIO_PIN_14

#define MOTOR1_PORT1 GPIOB
#define MOTOR1_PIN1 GPIO_PIN_15

void motor_init(void)
{
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
}

void motor_set(uint8_t channel, int8_t value)
{
    if (value>0)
    {
        if (value>100) value=100;
        switch(channel)
        {
            case 0:
                HAL_GPIO_WritePin(MOTOR0_PORT0, MOTOR0_PIN0, GPIO_PIN_SET);
                HAL_GPIO_WritePin(MOTOR0_PORT1, MOTOR0_PIN1, GPIO_PIN_RESET);
                __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, (uint32_t)value);
            break;
            case 1:
                HAL_GPIO_WritePin(MOTOR1_PORT0, MOTOR1_PIN0, GPIO_PIN_RESET);
                HAL_GPIO_WritePin(MOTOR1_PORT1, MOTOR1_PIN1, GPIO_PIN_SET);
                __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, (uint32_t)value);
            break;
            default:
                return;
            break;
        }
    }
    else
    {
        if (value<-100) value=-100;
        switch (channel)
        {
            case 0:
                HAL_GPIO_WritePin(MOTOR0_PORT0, MOTOR0_PIN0, GPIO_PIN_RESET);
                HAL_GPIO_WritePin(MOTOR0_PORT1, MOTOR0_PIN1, GPIO_PIN_SET);
                __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, -(uint32_t)value);
            break;
            case 1:
                HAL_GPIO_WritePin(MOTOR1_PORT0, MOTOR1_PIN0, GPIO_PIN_SET);
                HAL_GPIO_WritePin(MOTOR1_PORT1, MOTOR1_PIN1, GPIO_PIN_RESET);
                __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, -(uint32_t)value);
            break;
            default:
                return;
            break;
        }
    }
}