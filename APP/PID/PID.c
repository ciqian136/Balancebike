//
// Created by USER on 2026/8/10.
//

#include "PID.h"

/**
 * @brief  PID结构体初始化，清零全部状态变量
 * @param  p PID_t指针
 * @retval 无
 * @note   参数(kp/ki/kd/d_alpha、限幅、偏移)需要外部赋值
 */
void PID_init(PID_t * p)
{
    p->target = 0;             // 初始化目标设定值为0
    p->actual = 0;             // 初始化当前实际反馈值为0
    p->actual_last = 0;        // 初始化上一周期实际反馈值为0

    p->error = 0;              // 初始化当前误差为0
    p->error_last = 0;         // 初始化上一周期误差为0
    p->error_integral = 0;     // 清零误差积分累加和

    p->d_out = 0;              // 不完全微分滤波输出清零

    p->out = 0;                // PID输出结果初始化为0
}


/**
 * @brief 位置式PID，微分先行 + 不完全微分 + 遇限削弱积分
 * @param  p PID_t指针
 * @retval 无
 * @note   无
 */
void PID_update(PID_t * p)
{
    if(NULL == p) return;   //空指针保护

    //保存上一轮状态
    p->error_last = p->error;
    p->actual_last = p->actual;

    //计算误差
    p->error = p->target - p->actual;

    // 1、计算P、I原始项
    float p_term = p->kp * p->error;
    float i_term = p->ki * p->error_integral;

    // 2、微分先行 + 不完全微分（对实际值微分，抑制给定冲击+滤噪声）
    float d_raw = - p->kd * (p->actual - p->actual_last);
    p->d_out = p->d_alpha * d_raw + (1.0f - p->d_alpha) * p->d_out;

    // 先计算PID基础输出
    p->out = p_term + i_term + p->d_out;

    //电机死区补偿：【角度外环必须 out_offset = 0，禁止补偿】
    if (p->out > 0)
        p->out += p->out_offset;
    if (p->out < 0)
        p->out -= p->out_offset;

    //输出限幅
    if (p->out > p->out_max)
        p->out = p->out_max;
    if (p->out < p->out_min)
        p->out = p->out_min;

    //遇限削弱积分
    if (p->ki != 0)
    {
        //输出没有触达上下限，才允许积分累加
        if( !((p->out >= p->out_max) || (p->out <= p->out_min)) )
        {
            p->error_integral += p->error;
        }
        //积分限幅双重保护
        if (p->error_integral > p->error_integral_max)
            p->error_integral = p->error_integral_max;
        if (p->error_integral < p->error_integral_min)
            p->error_integral = p->error_integral_min;
    }
    else
    {
        p->error_integral = 0; // ki=0关闭积分
    }
}