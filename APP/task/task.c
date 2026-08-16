//
// Created by USER on 2026/8/2.
//

#include "task.h"
#include "communicate/blue_uart_control.h"  /* 通用蓝牙控制框架 */
#include "uart_rx.h"    /* 串口接收队列 */
#include "usart.h"      /* huart2(蓝牙) */
#include <math.h>       /* atan2f */

#define DEBUG_PID pid_angle //调试用的pid
/* 加速度计角度零点偏置:车体水平静止时 angle_acc 的读数偏差,取反补偿。
 * 实测水平静止读数为 -0° -> 这里填 0.0f。校准方法:车放平静止,读 angle_acc,填它的相反数。 */
#define ANGLE_ACC_OFFSET 0.0f
/* 陀螺仪Y轴零漂:静止时 GYRO_Y 的读数,取反补偿(与参考工程"GY-=16"同理,量程±500°/s) */
#define GYRO_Y_OFFSET    141
/* 编码器每圈计数(实测):407 ≈ 44磁极 × 减速比9.27666,用于速度换算(转/秒) */
#define ENCODER_PPR      407.0f

/* ================= 任务间共享的全局变量 ================= */

static MPU6050_pram mpu6050_data = {0};     // MPU6050六轴数据
static float angle_acc=0;                   // 加速度计角度
static float angle_gro=0;                   // 陀螺仪角度
float angle=0;                              // 实践角度(互补滤波后,供OLED/回传)

uint8_t run_flag=0;                         // 电机运行标志(0停/1运行,供蓝牙命令访问)

PID_t pid_angle = {
    .kp = 3.5,
    .ki = 0.1,
    .kd = 1.5,
    .d_alpha = 0.3f,
    .error_integral_max = 100,
    .error_integral_min = -100,
    .out_offset = 0,
    .out_max = 100,
    .out_min = -100,
};             // 角度pid控制
PID_t pid_speed = {
    .kp = 2.10,
    .ki = 0.015,
    .kd = 1.30,
    .d_alpha = 0.3f,
    .error_integral_max = 100,
    .error_integral_min = -100,
    .out_offset = 0,
    .out_max = 15,
    .out_min = -15,
};             // 速度pid控制(输出=角度环目标值,限幅±15°)
PID_t pid_turn = {
    .kp = 4.0,
    .ki = 3.0,
    .kd = 0.0,
    .d_alpha = 0.3f,
    .error_integral_max = 20,
    .error_integral_min = -20,
    .out_offset = 0,
    .out_max = 50,
    .out_min = -50,
};              // 转向pid控制(参数参考示例工程TurnPID:Kp=4,Ki=3,Kd=0)

int8_t left_pwm=0, right_pwm=0;             // 左右轮pwm(供数据回传)
static int8_t ave_pwm=0, dif_pwm=0;         // 平均pwm与差分pwm
static float left_speed=0, right_speed=0;   // 左右轮速度
float ave_speed=0, dif_speed=0;             // 平均速度与差分速度(供数据回传)

/* ================= 任务函数 ================= */

void OLED_proc(void)
{
    OLED_Clear();
    OLED_Printf(0, 0, OLED_6X8, "Ang:%+5.2f", angle);
    OLED_Printf(0, 8, OLED_6X8, "Spd:%+5.2f", ave_speed);
    OLED_Printf(0, 16, OLED_6X8, "KP:%+3.2f", DEBUG_PID.kp);
    OLED_Printf(0, 24, OLED_6X8, "KI:%+3.2f", DEBUG_PID.ki);
    OLED_Printf(0, 32, OLED_6X8, "KD:%+3.2f", DEBUG_PID.kd);
    OLED_Printf(0, 40, OLED_6X8, "Targe:%+4.2f", DEBUG_PID.target);
    OLED_Printf(0, 48, OLED_6X8, "Actual:%+4.2f", DEBUG_PID.actual);
    OLED_Printf(0, 56, OLED_6X8, "PWM:L%+3d R%+3d", left_pwm, right_pwm);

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
            // 功能:按键调控PID目标速度(K0启停,K1+10,K2-10,K3忽略)
            switch (btns[i].id)
            {
                case 0:
                    if (run_flag==0)
                    {
                        PID_init(&pid_angle);
                        PID_init(&pid_speed);
                        PID_init(&pid_turn);
                        run_flag=1;
                    }
                    else
                    {
                        run_flag=0;
                    }
                break;
                case 1: DEBUG_PID.target += 10; break;
                case 2: DEBUG_PID.target -= 10; break;
                default: break;
            }
        }
    }
}

// MPU6050任务:读取六轴数据并计算车体俯仰角(互补滤波)
void MPU6050_proc(void)
{
    //获取当前准确时间
    static uint32_t last_time=0;
    uint32_t now=HAL_GetTick();
    if (last_time==0) { last_time=now; return; }  // 首次调用只记录时间,避免dt巨大
    float dt = (now-last_time)/1000.0f;
    //互补滤波
    static float a=0.01;

    MPU6050_GetData(&mpu6050_data);
    mpu6050_data.GYRO_Y-=GYRO_Y_OFFSET;   // 陀螺仪Y轴零漂补偿(实测值)
    angle_acc = -atan2(mpu6050_data.ACC_X, mpu6050_data.ACC_Z)*180.0/3.1415+ANGLE_ACC_OFFSET;//加速度计计算的角度(+零点补偿)
    angle_gro=angle+mpu6050_data.GYRO_Y/32768.0*500*dt;

    angle=a*angle_acc+(1-a)*angle_gro;

    last_time=now;
    //如果角度偏差太大直接关闭运行
    if (angle>50||angle<-50) run_flag=0;

}

// PID角度环任务
void PID_angel_proc(void)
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
// PID速度环任务:输出给角度环目标值(与参考工程级联方式一致)
void PID_speed_proc(void)
{
    static uint32_t last_time=0;
    uint32_t now=HAL_GetTick();
    if (last_time==0) { last_time=now; return; }  // 首次调用只记录时间
    float dt = (now-last_time)/1000.0f;//单位秒
    if (dt<=0.0f) { last_time=now; return; }
    left_speed=encoder_get(0)/ENCODER_PPR/dt;   // 实测一圈变化值407,转/秒
    right_speed=encoder_get(1)/ENCODER_PPR/dt;

    ave_speed=(left_speed+right_speed)/2;
    dif_speed=left_speed-right_speed;
    if (run_flag==1)
    {
        pid_speed.actual=ave_speed;
        PID_update(&pid_speed);
        pid_angle.target = pid_speed.out;   // 速度环输出->角度环目标(串级PID)
    }
    last_time=now;
}

// PID转向环任务:差分速度->差分PWM,实现左右转弯(参考工程TurnPID)
void PID_turn_proc(void)
{
    if (run_flag==1)
    {
        pid_turn.actual=dif_speed;
        PID_update(&pid_turn);
        dif_pwm=(int8_t)pid_turn.out;       // 转向环输出->差分PWM
    }
    else
    {
        dif_pwm=0;
        PID_init(&pid_turn);                // 停止时清零转向环积分,防止回正冲击
    }
}

// 蓝牙摇杆遥控任务:摇杆值->速度/转向环目标(与参考工程LV/25.0、RH/25.0一致)
void remote_proc(void)
{
    pid_speed.target = joystick.ly / 25.0f;   // 左摇杆纵向:前后行进(速度环目标)
    pid_turn.target  = joystick.rx / 25.0f;   // 右摇杆横向:左右转弯(转向环目标)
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
