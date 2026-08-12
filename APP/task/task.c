//
// Created by USER on 2026/8/2.
//

#include "task.h"
#include "communicate/blue_uart_control.h"  /* 通用蓝牙控制框架 */
#include "uart_rx.h"    /* 串口接收队列 */
#include "usart.h"      /* huart2(蓝牙) */
#include <math.h>       /* atan2f */

#define DEBUG_PID pid_angle //调试用的pid
/* ================= 任务间共享的全局变量 ================= */
uint8_t key_num = 0xFF;             // 按键变量

MPU6050_pram mpu6050_data = {0};     // MPU6050六轴数据
float angle_acc=0;                   // 加速度计角度
float angle_gro=0;                   // 陀螺仪角度
float angle=0;                       // 实践角度

uint8_t run_flag=0;                  // 电机运行标准

PID_t pid_angle = {
    .kp = 0,
    .ki = 0,
    .kd = 0,
    .d_alpha = 0.7f,
    .error_integral_max = 100,
    .error_integral_min = -100,
    .out_offset = 0,
    .out_max = 100,
    .out_min = -100,
};             // 角度pid控制
PID_t pid_speed = {
    .kp = 0,
    .ki = 0,
    .kd = 0,
    .d_alpha = 0.7f,
    .error_integral_max = 100,
    .error_integral_min = -100,
    .out_offset = 0,
    .out_max = 100,
    .out_min = -100,
};             // 速度pid控制
PID_t pid_turn = {
    .kp = 0,
    .ki = 0,
    .kd = 0,
    .d_alpha = 0.7f,
    .error_integral_max = 100,
    .error_integral_min = -100,
    .out_offset = 0,
    .out_max = 100,
    .out_min = -100,
};              // 转向pid控制

int8_t left_pwm=0, right_pwm=0;      // 左右轮pwm
int8_t ave_pwm=0,dif_pwm=0;          // 平均pwm与差分pwm
/* ================= 任务函数 ================= */

void OLED_proc(void)
{
    OLED_Printf(0, 0, OLED_6X8, "  Angle");
    OLED_Printf(0, 8, OLED_6X8, "KP:%.2f", pid_angle.kp);
    OLED_Printf(0, 16, OLED_6X8, "KI:%.2f", pid_angle.ki);
    OLED_Printf(0, 24, OLED_6X8, "KD:%.2f", pid_angle.kd);
    OLED_Printf(0, 32, OLED_6X8, "Targe:%.2f", pid_angle.target);
    OLED_Printf(0, 40, OLED_6X8, "Actual:%.2f", pid_angle.actual);
    OLED_Printf(0, 56, OLED_6X8, "angel:%.2f", angle);
    OLED_Update();
}

// 按键任务:读取 + 解析按键 + 调控PID目标速度(不再直接驱动PWM)
void key_proc(void)
{
    for (uint8_t i = 0; i < 4; i++)
    {
        key_task(&btns[i]);   // 读取并解析单个按键状态机(去抖)

        // 解析:按下事件(去抖确认按下的瞬间:本次进入state1,上一次不是)
        // 短按/长按/快速按/双击统一效果——按下即触发,不区分松开方式
        if (btns[i].state == 1 && btns[i].ticks == 0 && btns[i].prev_state != 1)
        {
            // 功能:按键调控PID目标速度(K0归零,K1+10,K2-10,K3忽略)
            switch (btns[i].id)
            {
                case 0:
                    if (run_flag==0)
                    {
                        run_flag=1;
                    }
                    else
                    {
                        PID_init(&DEBUG_PID);
                        run_flag=0;
                    }
                break;
                case 1: DEBUG_PID.target += 10; break;
                case 2: DEBUG_PID.target -= 10; break;
                default: break;
            }
            key_num = btns[i].id;   // 记录被按的按键
        }
    }
}

// MPU6050任务:读取六轴数据并计算车体俯仰角(互补滤波)
void MPU6050_proc(void)
{
    //获取当前准确时间
    static uint32_t last_time=0;
    float dt = (HAL_GetTick()-last_time)/1000.0f;
    //互补滤波
    static float a=0.01;

    MPU6050_GetData(&mpu6050_data);
    mpu6050_data.GYRO_Y-=141;//当前值位零飘最合适值
    angle_acc = -atan2(mpu6050_data.ACC_X, mpu6050_data.ACC_Z)*180.0/3.1415;//加速度计计算的角度
    angle_gro=angle+mpu6050_data.GYRO_Y/32768.0*500*dt;

    angle=a*angle_acc+(1-a)*angle_gro;

    last_time=HAL_GetTick();
    //如果角度偏差太大直接关闭运行
    if (angle>50||angle<-50) run_flag=0;

}

// PID速度环任务:读编码器增量作为速度反馈,PID输出同时驱动两个电机
void PID_proc(void)
{
    if (run_flag==1)
    {
        pid_angle.actual=angle;
        PID_update(&pid_angle);
        ave_pwm=-pid_angle.out;

        left_pwm=ave_pwm+dif_pwm/2;
        right_pwm=ave_pwm-dif_pwm/2;

        if (left_pwm>100) left_pwm=100;
        else if (left_pwm<-100) left_pwm=-100;
        if (right_pwm>100) right_pwm=100;
        else if (right_pwm<-100) right_pwm=-100;

        motor_set(0,left_pwm);
        motor_set(1,right_pwm);
    }
    else//关闭电机驱动
    {
        motor_set(0,0);
        motor_set(1,0);
    }
}

void led_proc(void)
{
    if (run_flag==1) led_on();
    else led_off();
}

/* ================= 串口收发任务 ================= */
// 串口任务:把蓝牙串口收到的字节送入通用蓝牙控制解析器
//   USART2(蓝牙): blue_uart_feed 帧(key/slider/joystick) + 帧外自由文本
void uart_proc(void)
{
    static uint8_t bt_buf[128];
    uint16_t nb = uart_rx_receive(&huart2, bt_buf, sizeof(bt_buf));
    for (uint16_t i = 0; i < nb; i++)
    {
        blue_uart_feed(bt_buf[i]);
    }
}
