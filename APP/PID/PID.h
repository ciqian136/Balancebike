//
// Created by USER on 2026/8/10.
//

#ifndef BASETEST_PID_H
#define BASETEST_PID_H
#include <stm32f1xx_hal.h>

typedef struct
{
    // PID核心调节参数
    float kp;           // 比例系数，快速响应误差，增大可加快响应
    float ki;           // 积分系数，消除静态稳态误差
    float kd;           // 微分系数，抑制超调，预判误差变化趋势
    float d_alpha;      // 不完全微分滤波系数 0~1；越小滤波越强，建议0.1‑0.3

    float target;       // PID目标设定值（期望值）
    float actual;       // 当前采集到的实际反馈值
    float actual_last;  // 上一周期实际反馈值，微分先行使用

    float error;        // 当前偏差：error = target - actual
    float error_last;   // 上一周期偏差
    float error_integral;       // 误差积分累加和，积分项使用

    float error_integral_max;   // 积分上限，限制积分累加，防止积分饱和
    float error_integral_min;   // 积分下限，限制积分累加，防止积分饱和

    float d_out;        // 不完全微分滤波输出，内部状态变量

    float out;          // PID经过计算后的输出值
    float out_offset;   // 输出偏移量，电机死区补偿；【角度环必须设为0！】
    float out_max;      // PID输出上限，限制最大输出
    float out_min;      // PID输出下限，限制最小输出
} PID_t;

/* PID 清零全部状态变量(参数 kp/ki/kd、限幅、偏移 需外部赋值) */
void PID_init(PID_t *p);
/* 位置式PID:微分先行 + 不完全微分 + 遇限削弱积分, 执行一个周期 */
void PID_update(PID_t *p);

#endif //BASETEST_PID_H
