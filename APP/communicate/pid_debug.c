//
// Created by USER on 2026/8/10.
//
// PID 调试文本协议(仅 USART2 蓝牙 9600)
//   [...] 帧 [slider,名称,值] / [joystick,...]，帧外字节一律忽略，
//   周期上报 "[plot,target,actual]"，
//   上电发送一次 "bike,ready" 提示
// 浮点上报用 printf %f（链接器已加 -u _printf_float 使能 nano 浮点格式化）

#include "pid_debug.h"
#include "PID.h"       /* PID_t */
#include "task.h"      /* 共享全局 PID_t pid */
#include "uart_tx.h"   /* uart_printf */
#include "usart.h"     /* huart2(蓝牙) */

#include <stdbool.h>
#include <stddef.h>
#include <stdlib.h>    /* strtof */

#define DEBUG_PID pid_angle
/* ==================== 工具函数 ==================== */

/* 大小写不敏感比较(手动小写,不依赖 ctype) */
static bool name_eq(const char *a, const char *b)
{
    while (*a && *b)
    {
        char ca = *a, cb = *b;
        if (ca >= 'A' && ca <= 'Z') ca += 32;
        if (cb >= 'A' && cb <= 'Z') cb += 32;
        if (ca != cb) return false;
        a++; b++;
    }
    return (*a == '\0' && *b == '\0');
}

/* 按名称设置 PID 参数(kp/ki/kd,表驱动可扩展),返回是否命中 */
typedef struct
{
    const char *name;
    float *param;
} pid_param_entry_t;

static pid_param_entry_t pid_params[] =
{
    { "kp", &DEBUG_PID.kp },
    { "ki", &DEBUG_PID.ki },
    { "kd", &DEBUG_PID.kd },
};
#define PID_PARAM_NUM (sizeof(pid_params) / sizeof(pid_params[0]))

static bool pid_set_by_name(const char *name, float value)
{
    for (uint8_t i = 0; i < PID_PARAM_NUM; i++)
    {
        if (name_eq(name, pid_params[i].name))
        {
            *pid_params[i].param = value;
            return true;
        }
    }
    return false;
}

/* ==================== USART2 [...] 帧解析 ==================== */
#define BT_LINE_MAX  48

static char    bt_buf[BT_LINE_MAX];
static uint8_t bt_len = 0;
static uint8_t bt_in_frame  = 0;   /* 是否处于 [..] 帧内 */
static uint8_t bt_drop_frame = 0;  /* 帧超长,丢弃到 ] */

/* 帧内内容按逗号切分分派 */
static void bt_parse_frame(void)
{
    char *tokens[8];
    uint8_t n = 0;

    char *p = bt_buf;
    tokens[n++] = p;
    for (; *p && n < 8; p++)
    {
        if (*p == ',')
        {
            *p = '\0';
            tokens[n++] = p + 1;
        }
    }

    if (n < 1) return;

    if (name_eq(tokens[0], "slider"))
    {
        if (n >= 3)
            pid_set_by_name(tokens[1], strtof(tokens[2], NULL));  /* 值直接使用,不映射 */
    }
    /* joystick: 当前忽略; plot: 仅固件→App方向,App不该发,忽略 */
}

void pid_debug_bt_feed(uint8_t byte)
{
    if (!bt_in_frame)
    {
        if (byte == '[')                       /* 进入帧 */
        {
            bt_in_frame  = 1;
            bt_drop_frame = 0;
            bt_len = 0;
        }
        return;                                /* 帧外字节一律忽略 */
    }

    if (byte == ']')                           /* 帧结束 */
    {
        if (!bt_drop_frame)
        {
            bt_buf[bt_len] = '\0';
            bt_parse_frame();
        }
        bt_in_frame  = 0;
        bt_drop_frame = 0;
        bt_len = 0;
        return;
    }

    if (bt_drop_frame) return;                 /* 超长帧,丢弃到 ] */
    if (bt_len < BT_LINE_MAX - 1)
        bt_buf[bt_len++] = byte;
    else
        bt_drop_frame = 1;
}

/* ==================== 周期上报(曲线) ==================== */
/* 上电发送一次蓝牙开启提示 */
void pid_debug_bt_send_boot(void)
{
    uart_printf(&huart2, "bike,ready\r\n");
}

void pid_debug_report_bt(void)
{
    uart_printf(&huart2, "[plot,%.2f,%.2f]\r\n",
                DEBUG_PID.target, DEBUG_PID.actual);
}
