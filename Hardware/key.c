#include "key.h"

button btns[4]; // 按键数组
// 按键初始化函数
void key_init(void)
{
    // 初始化第一个按键
    btns[0].gpiox = GPIOB;    // 指定GPIO端口
    btns[0].pin = GPIO_PIN_1; // 指定引脚
    btns[0].level = 1;        // 设置初始电平
    btns[0].id = 0;           // 设置按键ID

    // 初始化第二个按键
    btns[1].gpiox = GPIOB;
    btns[1].pin = GPIO_PIN_0;
    btns[1].level = 1;
    btns[1].id = 1;

    // 初始化第三个按键
    btns[2].gpiox = GPIOA;
    btns[2].pin = GPIO_PIN_5;
    btns[2].level = 1;
    btns[2].id = 2;

    // 初始化第四个按键
    btns[3].gpiox = GPIOA;
    btns[3].pin = GPIO_PIN_4;
    btns[3].level = 1;
    btns[3].id = 3;
}

// 按键任务处理函数
void key_task(button *btn)
{
    btn->prev_state = btn->state;   // 保存处理前的状态(供调用方做按下边沿检测)

    // 读取按键当前电平
    uint8_t gpio_level = HAL_GPIO_ReadPin(btn->gpiox, btn->pin);

    // 如果按键状态大于 0，则递增计时器
    if (btn->state > 0)
        btn->ticks++;

    // 如果当前电平与按键记录的电平不同，进行去抖动处理
    if (btn->level != gpio_level)
    {
        // 计数达到 2 次(20ms)确认电平变化,快速点按也能被确认
        if (++(btn->debounce_cnt) >= 2)
        {
            btn->level = gpio_level; // 更新电平
            btn->debounce_cnt = 0;    // 重置去抖动计数器
        }
    }
    else
    {
        btn->debounce_cnt = 0; // 电平没有变化，重置去抖动计数器
    }

    // 按键状态机
    switch (btn->state)
    {
        case 0: // 初始状态
            if (btn->level == 0) // 按键按下
            {
                btn->ticks = 0;    // 重置计时器
                btn->repeat = 1;   // 初始按键重复计数
                btn->state = 1;    // 进入按键按下状态
            }
            break;

        case 1: // 按键按下状态
            if (btn->level != 0) // 按键松开
            {
                if(btn->ticks >= 15) // 按键长按
                {
                    btn->repeat = 0; // 防止释放的时候再次触发单击事件
                }
                btn->ticks = 0;     // 重置计时器
                btn->state = 2;     // 进入按键释放状态
            }
            break;

        case 2: // 按键释放状态
            if (btn->ticks >= 15) // 计时器达到阈值
            {
                btn->state = 0; // 返回初始状态
            }
            else
            {
                if (btn->level == 0) // 按键再次按下
                {
                    btn->repeat++;    // 递增重复计数
                    btn->ticks = 0;   // 重置计时器
                    btn->state = 1;   // 返回按键按下状态
                }
            }
            break;
    }
}

