//
// Created by USER on 2026/8/3.
//

#include "encoder.h"
#define ENCODER_TIM0 htim3
#define ENCODER_TIM1 htim4

void encoder_init(void)
{
    HAL_TIM_Encoder_Start(&ENCODER_TIM0,TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&ENCODER_TIM1,TIM_CHANNEL_ALL);
}
//获得编码器增量(返回16位:单周期增量须在±32767内)
int16_t encoder_get(uint8_t channel)
{
    int16_t temp=0;
    switch(channel)
    {
    case 0:
        temp=-(int16_t)__HAL_TIM_GET_COUNTER(&ENCODER_TIM0);
        __HAL_TIM_SET_COUNTER(&ENCODER_TIM0,0);
        return temp;
        break;
    case 1:
        temp=(int16_t)__HAL_TIM_GET_COUNTER(&ENCODER_TIM1);
        __HAL_TIM_SET_COUNTER(&ENCODER_TIM1,0);
        return temp;
        break;
    default:
        return 0;
        break;
    }
}