//
// Created by USER on 2026/8/2.
//

#include "task.h"
#include "pid_debug.h"  /* PID 调试文本协议 */
#include "uart_rx.h"    /* 串口接收队列 */
#include "usart.h"      /* huart2(蓝牙) */

/* ================= 任务间共享的全局变量 ================= */
uint8_t key_display_id = 0xFF;       // 最近单击的按键ID(key_proc任务写入)
MPU6050_pram mpu6050_data = {0};     // MPU6050六轴数据(MPU6050_proc任务写入,供后续倾角控制使用)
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
};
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
};                     // PID实例(pid_debug协议读写参数,PID_control_proc速度环计算)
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
};
int16_t enc_e0 = 0;                        // 左轮编码器每周期增量(PID_control_proc写入,OLED调试显示)
int16_t enc_e1 = 0;                        // 右轮编码器每周期增量
#define DEBUG_PID pid_angle
/* ================= 任务函数 ================= */

// OLED任务:显示 PID 速度环参数(6X8小字体6行布局)
void OLED_proc(void)
{
    OLED_ClearArea(0, 0, 128, 8);    // 第一行:目标/实际速度
    OLED_Printf(0, 0, OLED_6X8, "T:%.1f A:%.1f", DEBUG_PID.target, DEBUG_PID.actual);

    OLED_ClearArea(0, 8, 128, 8);    // 第二行:PID输出
    OLED_Printf(0, 8, OLED_6X8, "Out:%d", (int)DEBUG_PID.out);

    OLED_ClearArea(0, 16, 128, 8);   // 第三行:Kp
    OLED_Printf(0, 16, OLED_6X8, "Kp:%.2f", DEBUG_PID.kp);

    OLED_ClearArea(0, 24, 128, 8);   // 第四行:Ki
    OLED_Printf(0, 24, OLED_6X8, "Ki:%.2f", DEBUG_PID.ki);

    OLED_ClearArea(0, 32, 128, 8);   // 第五行:Kd
    OLED_Printf(0, 32, OLED_6X8, "Kd:%.2f", DEBUG_PID.kd);

    OLED_ClearArea(0, 40, 128, 8);   // 第六行:左右编码器增量(调试:判断编码器是否在读)
    OLED_Printf(0, 40, OLED_6X8, "E0:%d E1:%d", enc_e0, enc_e1);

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
                case 0: DEBUG_PID.target = 0;  break;
                case 1: DEBUG_PID.target += 10; break;
                case 2: DEBUG_PID.target -= 10; break;
                default: break;
            }
            key_display_id = btns[i].id;   // 记录被按的按键
        }
    }
}

// MPU6050任务:读取六轴数据存入全局变量(供后续倾角控制使用)
void MPU6050_proc(void)
{
    MPU6050_GetData(&mpu6050_data);
}

// PID速度环任务:读编码器增量作为速度反馈,PID输出同时驱动两个电机
void PID_control_proc(void)
{
    enc_e0 = encoder_get(0);              /* 左轮编码器增量,供OLED调试显示 */
    enc_e1 = encoder_get(1);              /* 右轮编码器增量 */
    /* 两轮平均速度(每周期增量计数)。符号取反:当前硬件前进时编码器读数为负,
     * 取反后 前进=正, 使闭环为负反馈(target与actual同号才能收敛) */
    DEBUG_PID.actual = -(float)(enc_e0 + enc_e1) * 0.5f;
    PID_update(&DEBUG_PID);
    int8_t m = (int8_t)DEBUG_PID.out;              /* 输出已限幅±100 */
    motor_set(0, m);
    motor_set(1, m);
}

void led_proc(void)
{
    led_toggle();
}

/* ================= 串口收发任务 ================= */
// 串口任务:把蓝牙串口收到的字节送入 PID 调试文本解析器
//   USART2(蓝牙): pid_debug_bt_feed [...]帧(slider/joystick)
void uart_proc(void)
{
    static uint8_t bt_buf[128];
    uint16_t nb = uart_rx_receive(&huart2, bt_buf, sizeof(bt_buf));
    for (uint16_t i = 0; i < nb; i++)
    {
        pid_debug_bt_feed(bt_buf[i]);
    }
}
