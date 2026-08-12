//
// Created by USER on 2026/8/2.
//

#include "led.h"

#define LED_PORT GPIOC
#define LED_PIN GPIO_PIN_13

void led_on(void)
{
    HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_RESET);
}
void led_off(void)
{
    HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_SET);
}
void led_toggle(void)
{
    HAL_GPIO_TogglePin(LED_PORT, LED_PIN);
}