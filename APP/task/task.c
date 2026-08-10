//
// Created by USER on 2026/8/2.
//

#include "task.h"
#include "protocol.h"   /* 协议帧解析 */
#include "uart_rx.h"    /* 串口接收队列 */
#include "usart.h"      /* huart1, huart2 */

/* ================= 任务间共享的全局变量 ================= */
uint8_t key_display_id = 0xFF;       // 最近单击的按键ID(key_proc任务写入,OLED任务显示)
MPU6050_pram mpu6050_data = {0};     // MPU6050六轴数据(MPU6050_proc任务写入,OLED任务显示)
int16_t encoder0 = 0;                // 编码器0增量(TIM3,encoder_proc任务写入,OLED任务显示)
int16_t encoder1 = 0;                // 编码器1增量(TIM4,encoder_proc任务写入,OLED任务显示)
int16_t motor0_value = 0;            // 电机0目标值(-100~100,key_proc任务写入)
int16_t motor1_value = 0;            // 电机1目标值(-100~100,key_proc任务写入)

/* ================= 任务函数 ================= */

// OLED任务:只负责显示(数据来自各任务写入的全局变量,6X8小字体6行布局)
void OLED_proc(void)
{
    OLED_Printf(0, 0, OLED_6X8, "task_test");

    OLED_ClearArea(0, 8, 128, 8);    // 第二行:最近单击的按键
    if (key_display_id != 0xFF)
    {
        OLED_Printf(0, 8, OLED_6X8, "Key:%d", key_display_id);
    }

    OLED_ClearArea(0, 16, 128, 8);   // 第三行:加速度
    OLED_Printf(0, 16, OLED_6X8, "A:%d %d %d", mpu6050_data.ACC_X, mpu6050_data.ACC_Y, mpu6050_data.ACC_Z);

    OLED_ClearArea(0, 24, 128, 8);   // 第四行:陀螺仪
    OLED_Printf(0, 24, OLED_6X8, "G:%d %d %d", mpu6050_data.GYRO_X, mpu6050_data.GYRO_Y, mpu6050_data.GYRO_Z);

    OLED_ClearArea(0, 32, 128, 8);   // 第五行:编码器增量
    OLED_Printf(0, 32, OLED_6X8, "E0:%d E1:%d", encoder0, encoder1);

    OLED_ClearArea(0, 40, 128, 8);   // 第六行:电机目标值
    OLED_Printf(0, 40, OLED_6X8, "M0:%d M1:%d", motor0_value, motor1_value);

    OLED_Update();
}

// 按键任务:读取 + 解析按键 + 实现功能(解析结果写入全局变量)
void key_proc(void)
{
    for (uint8_t i = 0; i < 4; i++)
    {
        key_task(&btns[i]);   // 读取并解析单个按键状态机(去抖)

        // 解析:按下事件(去抖确认按下的瞬间:本次进入state1,上一次不是)
        // 短按/长按/快速按/双击统一效果——按下即触发显示,不区分松开方式
        if (btns[i].state == 1 && btns[i].ticks == 0 && btns[i].prev_state != 1)
        {
            // 功能:按键控制电机目标值(K0/K1控制电机0,K2/K3控制电机1,每次±10)
            switch (btns[i].id)
            {
                case 0: motor0_value += 10; break;
                case 1: motor0_value -= 10; break;
                case 2: motor1_value += 10; break;
                case 3: motor1_value -= 10; break;
            }
            // 限幅±100并立即生效
            if (motor0_value > 100)  motor0_value = 100;
            if (motor0_value < -100) motor0_value = -100;
            if (motor1_value > 100)  motor1_value = 100;
            if (motor1_value < -100) motor1_value = -100;
            motor_set(0, (int8_t)motor0_value);
            motor_set(1, (int8_t)motor1_value);

            key_display_id = btns[i].id;   // 显示被按的按键
        }
    }
}

// MPU6050任务:读取六轴数据存入全局变量(由OLED任务显示)
void MPU6050_proc(void)
{
    MPU6050_GetData(&mpu6050_data);
}

// 编码器任务:读取两路编码器增量存入全局变量(由OLED任务显示)
void encoder_proc(void)
{
    encoder0 = encoder_get(0);
    encoder1 = encoder_get(1);
}

void led_proc(void)
{
    led_toggle();
}

/* ================= 串口收发任务 ================= */
/* 协议解析器(每个串口独立实例,独立解析互不干扰)。
 * 静态存储即自动清零:state==PROTO_STATE_IDLE(0)、data_idx==0,与 proto_parser_init() 等效 */
static proto_parser_t proto_usart1;
static proto_parser_t proto_bt;

// 串口任务:轮询两个串口的接收队列 -> 送入协议解析器 -> 收到完整帧则回发
void uart_proc(void)
{
    /* USART1（上位机/调试）接收处理 */
    static uint8_t rx_buf[128];
    uint16_t n = uart_rx_receive(&huart1, rx_buf, sizeof(rx_buf));
    for (uint16_t i = 0; i < n; i++)
    {
        SimpleProtocolFrame frame;
        if (proto_parser_feed(&proto_usart1, rx_buf[i], &frame))
        {
            /* 收到一帧完整数据,把帧原样发回(可按 frame.cmd 分支做业务处理) */
            send_protocol_frame(frame.cmd, frame.data, frame.len);
        }
    }

    /* USART2（蓝牙透传）接收处理:与 USART1 完全独立 */
    static uint8_t bt_buf[128];
    uint16_t nb = uart_rx_receive(&huart2, bt_buf, sizeof(bt_buf));
    for (uint16_t i = 0; i < nb; i++)
    {
        SimpleProtocolFrame frame;
        if (proto_parser_feed(&proto_bt, bt_buf[i], &frame))
        {
            /* 收到完整帧,经 USART2 协议发送回发(可按 frame.cmd 分支做业务处理) */
            send_protocol_frame_uart(&huart2, frame.cmd, frame.data, frame.len);
        }
    }
}
