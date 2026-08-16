//
// Created by USER on 2026/8/12.
//
// 通用蓝牙控制框架(仅 USART2 蓝牙 9600)
//   4 种控制格式: 自由文本 / [key,...] / [slider,...] / [joystick,...]
//   帧外字节累计为自由文本(遇换行交给 text_control),
//   帧内字节按逗号切分后分发到对应控制函数,
//   周期上报 "[plot,值,值]"。
// 扩展方式: 新增滑杆/按键/文本命令 -> 在对应表里加一行;
//           新增 [type,...] 帧格式 -> 在 bt_parse_frame 加分支 + 实现控制函数。
// 浮点上报用 printf %f(链接器已加 -u _printf_float 使能 nano 浮点格式化)

#include "blue_uart_control.h"
#include "PID.h"       /* PID_t, PID_init */
#include "task.h"      /* 共享全局 PID_t pid_angle / run_flag */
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

/* ==================== 4 种控制格式的处理函数 ==================== */

/* ---- 1. 自由文本: 表驱动命令分派,新增命令在此加一行 ---- */
typedef void (*text_cmd_fn_t)(void);

typedef struct
{
    const char *cmd;
    text_cmd_fn_t fn;
} text_cmd_t;
//控制命令函数
static void cmd_run(void)    /* run: 启动平衡(清空PID历史后置运行标志) */
{
    if (run_flag == 0)
    {
        PID_init(&pid_angle);
        PID_init(&pid_speed);
        PID_init(&pid_turn);
        run_flag = 1;
    }
}
static void cmd_stop(void)   /* stop: 停止运行 */
{
    run_flag = 0;
}
static void cmd_reset(void)  /* reset: 停止并清空全部PID状态 */
{
    run_flag = 0;
    PID_init(&pid_angle);
    PID_init(&pid_speed);
    PID_init(&pid_turn);
}

static const text_cmd_t text_cmds[] =
{
    { "run",   cmd_run   },
    { "stop",  cmd_stop  },
    { "reset", cmd_reset },
};
#define TEXT_CMD_NUM (sizeof(text_cmds) / sizeof(text_cmds[0]))

void text_control(const char *line)
{
    for (uint8_t i = 0; i < TEXT_CMD_NUM; i++)
    {
        if (name_eq(line, text_cmds[i].cmd))
        {
            text_cmds[i].fn();
            return;
        }
    }
    /* 未匹配的命令:忽略(预留,可在此记录/上报) */
}

/* ---- 2. 按键: 表驱动分派(按下/松开),新增按键在此加一行 ---- */
typedef struct
{
    const char *name;
    void (*on_down)(void);   /* 按下触发(松开状态用不到时可留空) */
    void (*on_up)(void);     /* 松开触发 */
} key_item_t;
//按键按下控制函数
static void key_k0_down(void)      /* K0: 切换启停(与板上K0一致) */
{
    if (run_flag == 0)
    {
        PID_init(&pid_angle);
        PID_init(&pid_speed);
        PID_init(&pid_turn);
        run_flag = 1;
    }
    else
    {
        run_flag = 0;
    }
}
static void key_k1_down(void)      /* K1: 目标速度 +1(对应遥控器上调) */
{
    pid_speed.target += 1.0f;
}
static void key_k2_down(void)      /* K2: 目标速度 -1(对应遥控器下调) */
{
    pid_speed.target -= 1.0f;
}

static const key_item_t key_table[] =
{
    { "K0", key_k0_down, NULL },
    { "K1", key_k1_down, NULL },
    { "K2", key_k2_down, NULL },
};
#define KEY_ITEM_NUM (sizeof(key_table) / sizeof(key_table[0]))

void key_control(const char *name, uint8_t state)
{
    for (uint8_t i = 0; i < KEY_ITEM_NUM; i++)
    {
        if (name_eq(name, key_table[i].name))
        {
            if (state && key_table[i].on_down) key_table[i].on_down();
            else if (!state && key_table[i].on_up) key_table[i].on_up();
            return;
        }
    }
    /* 未匹配的按键:忽略 */
}

/* ---- 3. 滑杆: 表驱动映射名称->被控制变量,新增滑杆在此加一行 ---- */
typedef struct
{
    const char *name;
    float *target;          /* 指向要修改的变量 */
} slider_item_t;

static const slider_item_t slider_table[] =
{
    /* 角度环(短名,兼容旧APP) */
    { "kp", &pid_angle.kp },
    { "ki", &pid_angle.ki },
    { "kd", &pid_angle.kd },
    /* 角度环(参考示例APP命名) */
    { "AngleKp", &pid_angle.kp },
    { "AngleKi", &pid_angle.ki },
    { "AngleKd", &pid_angle.kd },
    /* 速度环 */
    { "SpeedKp", &pid_speed.kp },
    { "SpeedKi", &pid_speed.ki },
    { "SpeedKd", &pid_speed.kd },
    /* 转向环 */
    { "TurnKp", &pid_turn.kp },
    { "TurnKi", &pid_turn.ki },
    { "TurnKd", &pid_turn.kd },
    /* 角度环输出偏移(死区补偿;参考示例通过Offset滑杆调整) */
    { "Offset", &pid_angle.out_offset },
    /* 新增滑杆示例: { "target", &DEBUG_PID.target } */
};
#define SLIDER_ITEM_NUM (sizeof(slider_table) / sizeof(slider_table[0]))

void slider_control(const char *name, float value)
{
    for (uint8_t i = 0; i < SLIDER_ITEM_NUM; i++)
    {
        if (name_eq(name, slider_table[i].name))
        {
            *slider_table[i].target = value;
            return;
        }
    }
    /* 未匹配的滑杆:忽略 */
}

/* ---- 4. 摇杆: 记录状态到全局 joystick,消费任务自行读取 ---- */
joystick_t joystick = {0};

void joystick_control(float lx, float ly, float rx, float ry)
{
    joystick.lx = lx;
    joystick.ly = ly;
    joystick.rx = rx;
    joystick.ry = ry;
}

/* ==================== USART2 帧解析 ==================== */
#define BT_FRAME_MAX  48   /* [...] 帧内容最大长度 */
#define BT_TEXT_MAX   64   /* 自由文本最大长度 */

static char    bt_frame[BT_FRAME_MAX];
static uint8_t bt_frame_len = 0;
static char    bt_text[BT_TEXT_MAX];
static uint8_t bt_text_len = 0;
static uint8_t bt_in_frame  = 0;   /* 是否处于 [..] 帧内 */
static uint8_t bt_drop_frame = 0;  /* 帧超长,丢弃到 ] */

/* 帧内内容按逗号切分分派 */
static void bt_parse_frame(void)
{
    char *tokens[8];
    uint8_t n = 0;

    char *p = bt_frame;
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

    if (name_eq(tokens[0], "key"))
    {
        if (n >= 3)
            key_control(tokens[1], name_eq(tokens[2], "down"));
    }
    else if (name_eq(tokens[0], "slider"))
    {
        if (n >= 3)
            slider_control(tokens[1], strtof(tokens[2], NULL));
    }
    else if (name_eq(tokens[0], "joystick"))
    {
        if (n >= 5)
            joystick_control(strtof(tokens[1], NULL), strtof(tokens[2], NULL),
                             strtof(tokens[3], NULL), strtof(tokens[4], NULL));
    }
    /* 新增 [type,...] 帧格式:在此加分支,并实现对应控制函数 */
}

void blue_uart_feed(uint8_t byte)
{
    if (!bt_in_frame)
    {
        if (byte == '[')                       /* 进入帧 */
        {
            bt_in_frame  = 1;
            bt_drop_frame = 0;
            bt_frame_len = 0;
            return;
        }
        /* 帧外字节:累计为自由文本,遇换行交给 text_control */
        if (byte == '\r' || byte == '\n')
        {
            if (bt_text_len > 0)
            {
                bt_text[bt_text_len] = '\0';
                text_control(bt_text);
                bt_text_len = 0;
            }
        }
        else if (bt_text_len < BT_TEXT_MAX - 1)
        {
            bt_text[bt_text_len++] = byte;
        }
        return;
    }

    if (byte == ']')                           /* 帧结束 */
    {
        if (!bt_drop_frame)
        {
            bt_frame[bt_frame_len] = '\0';
            bt_parse_frame();
        }
        bt_in_frame  = 0;
        bt_drop_frame = 0;
        bt_frame_len = 0;
        return;
    }

    if (bt_drop_frame) return;                 /* 超长帧,丢弃到 ] */
    if (bt_frame_len < BT_FRAME_MAX - 1)
        bt_frame[bt_frame_len++] = byte;
    else
        bt_drop_frame = 1;
}

/* ==================== 周期上报(曲线) ==================== */
/* 上电发送一次蓝牙开启提示 */
void blue_uart_send_boot(void)
{
    uart_printf(&huart2, "bike,ready\r\n");
}

void blue_uart_report(void)
{
    /* 数据回传(参考示例回传角度/速度):[plot,车体倾角,平均速度] 供APP绘制 */
    uart_printf(&huart2, "[plot,%.2f,%.2f]", angle, ave_speed);
}
