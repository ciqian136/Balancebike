//
// Created by USER on 2026/8/2.
//

#include "task.h"
#include "schedule.h"
#include "uart_rx.h"      /* 串口 DMA+空闲接收初始化 */
#include "pid_debug.h"    /* PID 调试上报任务 */
uint8_t task_num;

task schedule_task_t[]=
{
    {OLED_proc,50,0},
    {key_proc,10,0},
    {MPU6050_proc,100,0},
    {PID_control_proc,10,0},  /* PID速度环:编码器采样+PID计算+电机驱动 */
    {led_proc,500,0},
    {uart_proc,1,0},           /* 串口收发:1ms高频轮询,及时取走蓝牙接收队列 */
    {pid_debug_report_bt,40,0},/* USART2蓝牙曲线: [plot,...] (9600慢,40ms) */
};

void schedule_init(void)
{
    //计算任务数量
    task_num=sizeof(schedule_task_t)/sizeof(task);

    uart_rx_init(&huart2);   /* USART2 蓝牙 DMA+空闲接收 */
    PID_init(&pid_speed);          /* PID清零 */
    pid_speed.out_max = 100.0f;    /* 输出限幅默认值(可经协议/代码调整) */
    pid_speed.out_min = -100.0f;
    pid_speed.error_integral_max = 100.0f;
    pid_speed.error_integral_min = -100.0f;
    pid_speed.d_alpha = 0.3f;      /* 不完全微分滤波系数默认值(kp/ki/kd初值0,经蓝牙协议调节) */
    OLED_Init();
    MPU6050_Init();
    key_init();
    encoder_init();
    motor_init();
    pid_debug_bt_send_boot();/* 上电给蓝牙发送开启提示 */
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