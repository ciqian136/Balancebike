# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

Firmware for a **self-balancing bike (平衡车)** on an **STM32F103C8T6** (Cortex-M3, 64 KB FLASH, 20 KB RAM, 72 MHz). Generated from STM32CubeMX (`basetest.ioc`) with the STM32F1 HAL library. All code comments are written in Simplified Chinese — match that convention when adding or modifying code.

## Build & Test

Requires `arm-none-eabi-*` toolchain on PATH and CMake ≥ 3.22 (Ninja generator).

```bash
cmake --preset Debug          # configure -> build/Debug
cmake --build --preset Debug  # produces basetest.elf
```

Release preset also available. The toolchain file is `cmake/gcc-arm-none-eabi.cmake`.

**Bluetooth control** (USART2 @ 9600): the phone app sends **4 control formats**, each mapped to one control function in `APP/communicate/blue_uart_control.c` — free text (`run`/`stop`/`reset`, newline-terminated), `[key,名称,down|up]`, `[slider,名称,值]` (slider values used directly, no scaling — user configures the app's range/step), and `[joystick,LX,LY,RX,RY]` (only-left → RX=RY=0, only-right → LX=LY=0). 命令与按键均已实现: `run`/`stop`/`reset` 控制启停, 蓝牙 K0 切换启停、K1/K2 调整速度环目标 (±1)。滑杆表 `slider_table[]` 覆盖三环全部参数: `kp/ki/kd`(角度环短名) 与 `AngleKp/AngleKi/AngleKd`、`SpeedKp/SpeedKi/SpeedKd`、`TurnKp/TurnKi/TurnKd`、`Offset`。摇杆 `joystick` 由 `remote_proc` 任务消费: `pid_speed.target = LY/25`(前后), `pid_turn.target = RX/25`(转向)。`blue_uart_report()` 每 40 ms 回传 `[plot,angle,ave_speed]` 供 APP 绘制。On power-up the firmware sends a one-time `bike,ready\r\n` boot prompt.

> `tools/uart_proto_test.py` tested the **old binary `0x55` frame protocol** / USART1 — it has been deleted.

## Peripheral Map (from `basetest.ioc`)

| Peripheral | Function | Pins / notes |
|---|---|---|
| USART2 | Bluetooth transparent link | PA2 TX / PA3 RX, **9600 baud** (HC module rate) |
| TIM2 | Motor PWM | CH1/CH2 on PA0/PA1 |
| TIM3 | Encoder 0 | CH1/CH2 on PA6/PA7 |
| TIM4 | Encoder 1 | CH1/CH2 on PB6/PB7 |
| SPI1 | OLED display | PB3 SCK, PB4 MISO, PB5 MOSI |
| Software I2C | MPU6050 IMU | `Hardware/basic/iic_soft.c`, addr 0x68 |
| PC13 | Status LED | `led.c` |

## Architecture

Three layers, plus STM32CubeMX-generated code you should not hand-edit:

- **`Core/`** — CubeMX-generated HAL glue (`usart.c`, `dma.c`, `tim.c`, `spi.c`, `gpio.c`, `main.c`, `stm32f1xx_it.c`). Regenerate from `basetest.ioc`; keep custom logic inside `USER CODE BEGIN/END` blocks only. The top-level `CMakeLists.txt` is the user-editable build file (CubeMX's own sub-project is under `cmake/stm32cubemx/`).
- **`Hardware/`** — handwritten peripheral drivers (see Peripheral Map). `queue.c` is the shared single-producer/single-consumer ring queue used by both UART directions. The UART layer is split by direction: `uart_rx.c` is the DMA+idle receive engine for USART2 (Bluetooth), `uart_tx.c` is the shared non-blocking send layer.
- **`APP/`** — application layer: `task/task.c` (task functions + shared globals), `task/schedule.c` (cooperative scheduler), `PID/PID.c` (positional PID: derivative-first + incomplete derivative + anti-windup), `communicate/blue_uart_control.c` (通用蓝牙控制框架: 自由文本 + key/slider/joystick 4 种控制格式).

### UART receive (`Hardware/uart_rx.c`)

USART2 (Bluetooth) uses **DMA circular receive + idle-line interrupt** (`HAL_UARTEx_ReceiveToIdle_DMA`). The three receive events (half-transfer HT / full-transfer TC / idle) funnel into the **single global** `HAL_UARTEx_RxEventCallback`, a table-driven engine: the UART has a `uart_rx_t` instance in a `uart_rx[]` table looked up by `huart->Instance`, and one shared `rx_handle_event()` handles all three event types. Same approach for `HAL_UART_ErrorCallback` (restarts DMA after ORE/frame errors, otherwise the UART silently stops receiving).

Key invariants:
- The UART has its own DMA buffer (`DMA_RX_BUF_SIZE`) + receive ring queue (`RX_QUEUE_SIZE` = 2×DMA buf) built on the shared `queue.c` module. Ring queues are power-of-2 with **1 reserved byte** so full/empty are distinguishable. Single-producer (ISR) / single-consumer (main loop), no locking.
- `uart_rx_receive(&huart2, ...)` drains the queue; `task.c`'s `uart_proc` feeds the bytes into its text parser.

### Non-blocking send (`Hardware/uart_tx.c`)

`uart_send(huart, buf, len)` copies into a per-UART TX ring queue (shared `queue.c`) and drives `HAL_UART_Transmit_IT` in segments; `HAL_UART_TxCpltCallback` (defined here) resets `active` and starts the next segment (`rd` advances inside `queue_read` in `tx_kick`). `uart_printf()` is the printf-style wrapper. **If the TX queue is full the whole segment is dropped and `uart_send` returns false** — don't flood a UART.

### 通用蓝牙控制框架 (`APP/communicate/blue_uart_control.c`)

USART2 (Bluetooth) carries **control commands** from the phone app; `uart_proc` in `task.c` drains the queue and feeds the bytes to the parser. **4 种控制格式各对应一个控制函数**, 新功能只需扩展对应表/分支. 已实现完整遥控功能:

- **USART2 (Bluetooth, 9600)** —
  - `[slider,名称,值]` → `slider_control`: 表 `slider_table[]` 把滑杆名称映射到被控变量指针, 覆盖 **角度环(kp/ki/kd 或 AngleKp/AngleKi/AngleKd)、速度环(SpeedKp/SpeedKi/SpeedKd)、转向环(TurnKp/TurnKi/TurnKd)、Offset** (值直接使用, 不缩放 — APP 侧配置范围); 新增滑杆=加一行。
  - `[key,名称,down|up]` → `key_control`: 表 `key_table[]` (K0 切换启停, K1 速度目标+1, K2 速度目标−1); 新增按键=加一行。
  - `[joystick,LX,LY,RX,RY]` → `joystick_control`: 写入全局 `joystick`, 由 `remote_proc` 任务消费 (LY→速度环目标, RX→转向环目标)。
  - 帧外自由文本 (遇 `\r`/`\n` 结束) → `text_control`: 表 `text_cmds[]` (run 启动/stop 停止/reset 复位); 新增命令=加一行。
  - `blue_uart_send_boot()` 上电发送一次 `bike,ready\r\n` 提示; `blue_uart_report()` 周期发送 `[plot,angle,ave_speed]\r\n` 供 App 绘图(数据回传)。

Slider values are written into the active debug loop `PID_t pid_speed` (aliased `DEBUG_PID` in `task.c` / `blue_uart_control.c`) through a name→field table (`slider_table[]` in `blue_uart_control.c`). Float reporting uses `printf %.2f`, enabled by the `-u _printf_float` linker flag in `cmake/gcc-arm-none-eabi.cmake` (costs ~4 KB FLASH).

### Task scheduler (`APP/task/schedule.c`)

Cooperative, time-sliced loop: `schedule_task_t[]` holds `{func, period_ms}` and `schedule_run()` fires each when `HAL_GetTick()` elapses. **主循环调度器只跑非实时任务** (OLED 200ms局部刷新 / 按键 / 蓝牙 / LED / 遥控); 姿态解算 + 三环PID 全部在 **TIM1 1ms 定时中断** 内分频执行 (见下), 与参考工程(09-遥控器控制平衡车+数据回传)的硬实时结构一致。Tasks in `task.c` communicate through **module-local globals** (角度/速度/PWM 状态, `run_flag` 等) plus three extern PID globals `pid_angle` / `pid_speed` / `pid_turn` (declared in `task.h`). The active debug/control loop is **`pid_angle`**, aliased `DEBUG_PID` (OLED/蓝牙命令默认调试对象).

`schedule_init()` is the single entry point for all app-layer hardware init (including `uart_rx_init(&huart2)`, `blue_uart_send_boot()` boot prompt, and **`HAL_TIM_Base_Start_IT(&htim1)`** to start the 1ms control interrupt); the three PID globals get their defaults from static initializers in `task.c` (`pid_angle`: kp=3.5/ki=0.1/kd=1.5, out ±100; `pid_speed`: kp=2.1/ki=0.015/kd=1.3, out_max/min = ±15 (输出=期望倾角); `pid_turn`: kp=4/ki=3/kd=0, out ±50). `main.c` is now a thin shell that calls `schedule_init()` once then loops on `schedule_run()`. Add new periodic work as a `{func, period_ms}` entry in `schedule_task_t[]`.

Current task table: `OLED_proc` 200 ms (局部刷新), `key_proc` 10 ms, `remote_proc` 20 ms, `led_proc` 50 ms, `uart_proc` 1 ms, `blue_uart_report` 40 ms.

**姿态 (`MPU6050_proc`, 10 ms, 与 PID 环同步)** 读六轴原始数据 (IMU 配置 ±4g / ±500°/s / 不滤波, 换算宏在 `MPU6050.h`), `GYRO_Y -= 141` 零漂补偿, 计算三个角度: `angle_acc = -atan2(ACC_X,ACC_Z)*180/π` (加速度计角), `angle_gro = angle + GYRO_Y/32768*500*dt` (陀螺仪积分), `angle = 0.01*angle_acc + 0.99*angle_gro` (互补滤波, 权重 0.01)。角度偏差超过 ±50° 自动 `run_flag=0`。`OLED_proc` 显示 `DEBUG_PID`(=pid_speed) 的 KP/KI/KD/Target/Actual。

**PID 三环 (全部在 TIM1 1ms 中断内分频执行, 硬实时, 参考工程同款结构)**:
- **TIM1** (1ms, 高级定时器, 由 `HAL_TIM_PeriodElapsedCallback` 处理, 定义在 `task.c`): 内部 Count0/Count1 分频。
- `control_loop_10ms()` (每 10ms): 读 MPU6050 (软件I2C) + 零漂补偿 + 互补滤波(`angle=0.01*acc+0.99*gyro`, 固定dt=0.01) + 倒地检测(±50°自动停) + **角度环(内环)**: `pid_angle.actual=angle` → `ave_pwm=-out` → 合成 `left/right_pwm` (叠加 `dif_pwm/2`) → `motor_set` 驱动电机 — **唯一驱动电机的函数**。
- `control_loop_50ms()` (每 50ms): `encoder_get(0/1)` 读增量, `速度=增量/407(每圈计数)/0.05` 得转/秒 → `ave_speed`/`dif_speed` → **速度环(外环)**: 输出 `pid_angle.target = pid_speed.out` (限幅±15°) + **转向环**: `dif_pwm = pid_turn.out` (停止时清零积分防回正冲击)。
- 级联: 速度环输出=角度环目标, 抑制单向漂移; 转向环输出=差分PWM, 左右转弯。
- `key_proc` 调整 `DEBUG_PID.target`: K0 切换启停 (启动时 `PID_init` 全部), K1 target+10, K2 target−10, K3 忽略。PID 参数需在车上整定。

## Gotchas

- Only ever call `uart_rx_init(&huart2)` **after** `MX_DMA_Init()` + `MX_USART2_UART_Init()` (it starts DMA reception).
- HAL UART/DMA callbacks are project-wide singletons — the strong implementations in `uart_rx.c` (RxEvent + Error) and `uart_tx.c` (TxCplt) are the only ones allowed; new UARTs must be added to the `uart_rx[]` table / `tx_get()`, not redefined.
- `bt_buf` in `task.c`'s `uart_proc` is a `static` local — it's fine, just don't move it to a stack-unsafe scope.
- RX buffers are small (`DMA_RX_BUF_SIZE` = 128 → 256 B queue) — `uart_proc` at 1 ms must drain promptly; a burst larger than the queue before a drain cycle drops bytes.
- `printf %f` is **enabled** via `-u _printf_float` in `cmake/gcc-arm-none-eabi.cmake` (nano.specs omits it by default) — costs ~4 KB FLASH; if flash runs low, remove the flag and fall back to integer formatting in `blue_uart_control.c`.
