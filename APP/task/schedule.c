//
// Created by USER on 2026/8/2.
//

#include "task.h"
#include "schedule.h"
uint8_t task_num;

task schedule_task_t[]=
{
    {OLED_proc,50,0},
    {key_proc,10,0},
    {MPU6050_proc,100,0},
    {encoder_proc,20,0},
    {led_proc,500,0},
};

void schedule_init(void)
{
    task_num=sizeof(schedule_task_t)/sizeof(task);
    OLED_Init();
    MPU6050_Init();
    key_init();
    encoder_init();
    motor_init();
}

void schedule_run(void)
{
    uint8_t i=0;

    for(i=0;i<task_num;i++)
    {
        uint32_t now_time=HAL_GetTick();
        uint32_t gap=now_time-schedule_task_t[i].last_run_time;
        if(gap>=schedule_task_t[i].run_time)
        {
            schedule_task_t[i].last_run_time=now_time;
            schedule_task_t[i].func();
        }
    }
}