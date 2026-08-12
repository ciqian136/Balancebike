//
// Created by USER on 2026/8/2.
//

#include "task.h"
#include "schedule.h"
#include "uart_rx.h"      /* 串口 DMA+空闲接收初始化 */
#include "communicate/blue_uart_control.h"  /* 通用蓝牙控制框架(周期上报任务) */
uint8_t task_num;

task schedule_task_t[]=
{
    {OLED_proc,50,0},
    {key_proc,10,0},
    {MPU6050_proc,10,0},
    {PID_proc,10,0},
    {led_proc,500,0},
    {uart_proc,1,0},
    {blue_uart_report,40,0},
};

void schedule_init(void)
{
    task_num=sizeof(schedule_task_t)/sizeof(task);  //计算任务数量

    uart_rx_init(&huart2);   /* USART2 蓝牙 DMA+空闲接收 */
    OLED_Init();
    MPU6050_Init();
    key_init();
    encoder_init();
    motor_init();
    blue_uart_send_boot();   /* 上电给蓝牙发送开启提示 */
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