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

**Bluetooth control** (USART2 @ 9600): the phone app sends **4 control formats**, each mapped to one control function in `APP/communicate/blue_uart_control.c` — free text (`run`/`stop`/`reset`, newline-terminated), `[key,名称,down|up]`, `[slider,名称,值]` (slider values used directly, no scaling — user configures the app's range/step), and `[joystick,LX,LY,RX,RY]` (only-left → RX=RY=0, only-right → LX=LY=0). On power-up the firmware sends a one-time `bike,ready\r\n` boot prompt, then streams `[plot,angle_acc,angle_gro]` every 40 ms.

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

USART2 (Bluetooth) carries **control commands** from the phone app; `uart_proc` in `task.c` drains the queue and feeds the bytes to the parser. **4 种控制格式各对应一个控制函数**, 新功能只需扩展对应表/分支:

- **USART2 (Bluetooth, 9600)** —
  - `[slider,名称,值]` → `slider_control`: 表 `slider_table[]` 把滑杆名称映射到被控变量指针, 当前为 **kp/ki/kd** (值直接使用, 不缩放 — APP 侧配置范围); 新增滑杆=加一行。
  - `[key,名称,down|up]` → `key_control`: 表 `key_table[]` (K0 切换启停, K1 target+10, K2 target−10); 新增按键=加一行。
  - `[joystick,LX,LY,RX,RY]` → `joystick_control`: 仅写入全局 `joystick` (摇杆状态), 消费任务自行读取。
  - 帧外自由文本 (遇 `\r`/`\n` 结束) → `text_control`: 表 `text_cmds[]` (run/stop/reset); 新增命令=加一行。
  - `blue_uart_send_boot()` 上电发送一次 `bike,ready\r\n` 提示; `blue_uart_report()` 周期发送 `[plot,angle_acc,angle_gro]\r\n` 供 App 绘图。

Slider values are written into the active debug loop `PID_t pid_angle` (aliased `DEBUG_PID` in `task.c` / `blue_uart_control.c`) through a name→field table (`slider_table[]` in `blue_uart_control.c`). Float reporting uses `printf %.2f`, enabled by the `-u _printf_float` linker flag in `cmake/gcc-arm-none-eabi.cmake` (costs ~4 KB FLASH).

### Task scheduler (`APP/task/schedule.c`)

Cooperative, time-sliced loop: `schedule_task_t[]` holds `{func, period_ms}` and `schedule_run()` fires each when `HAL_GetTick()` elapses. Tasks in `task.c` communicate through **shared global variables** (producers write, OLED task reads: `key_display_id`, `mpu6050_data`). PID state lives in three globals `pid_angle` / `pid_speed` / `pid_turn`; the active debug/control loop is `pid_angle`, aliased `DEBUG_PID`.

`schedule_init()` is the single entry point for all app-layer hardware init (including `uart_rx_init(&huart2)` and `blue_uart_send_boot()` for the Bluetooth boot prompt); the three PID globals get their defaults from static initializers in `task.c` (kp/ki/kd = 0, d_alpha = 0.7, output/integral limits ±100). `main.c` is now a thin shell that calls `schedule_init()` once then loops on `schedule_run()`. Add new periodic work as a `{func, period_ms}` entry in `schedule_task_t[]`.

Current task table: `OLED_proc` 50 ms, `key_proc` 10 ms, `MPU6050_proc` 10 ms, `PID_control_proc` 10 ms, `led_proc` 500 ms, `uart_proc` 1 ms, `blue_uart_report` 40 ms.

**姿态 (`MPU6050_proc`, 10 ms, 与 PID 环同步)** 读六轴原始数据，计算三个角度全局量：`angle_acc` = `atan2(ACC_X,ACC_Y)*180/π`，`angle_gro` 为陀螺仪积分 `+= GYRO_Z*scale*0.01`，`angle` 为互补滤波 `0.98*angle + 0.02*angle_acc`（IMU 配置 ±4g / ±500°/s / DLPF 94Hz，换算宏在 `MPU6050.h`）。`OLED_proc` 仅显示三个角度 `acc/gyro/angle`（角度调试阶段）；蓝牙曲线上报 `[plot,angle_acc,angle_gro]`。

**PID 控制环 (`PID_control_proc`, 10 ms)** reads both encoders via `encoder_get()` (which read-and-clears the counter), averages them into `DEBUG_PID.actual` (currently `pid_angle`; feedback is 每 10 ms 周期的增量计数 — 三环 WIP 迈向角度环), calls `PID_update(&DEBUG_PID)`, and drives both motors with `motor_set(0/1, DEBUG_PID.out)` — motors only ever driven by this task. `key_proc` adjusts `DEBUG_PID.target` (K0 → 0, K1 → +10, K2 → −10, K3 ignored). **三环 WIP：`pid_angle`（当前 DEBUG_PID，驱动电机）、`pid_speed`/`pid_turn` 已声明暂未使用。kp/ki/kd 初值为 0（电机不动，安全），经蓝牙 slider 调节；PID 参数需在车上整定。**

## Gotchas

- Only ever call `uart_rx_init(&huart2)` **after** `MX_DMA_Init()` + `MX_USART2_UART_Init()` (it starts DMA reception).
- HAL UART/DMA callbacks are project-wide singletons — the strong implementations in `uart_rx.c` (RxEvent + Error) and `uart_tx.c` (TxCplt) are the only ones allowed; new UARTs must be added to the `uart_rx[]` table / `tx_get()`, not redefined.
- `bt_buf` in `task.c`'s `uart_proc` is a `static` local — it's fine, just don't move it to a stack-unsafe scope.
- RX buffers are small (`DMA_RX_BUF_SIZE` = 128 → 256 B queue) — `uart_proc` at 1 ms must drain promptly; a burst larger than the queue before a drain cycle drops bytes.
- `printf %f` is **enabled** via `-u _printf_float` in `cmake/gcc-arm-none-eabi.cmake` (nano.specs omits it by default) — costs ~4 KB FLASH; if flash runs low, remove the flag and fall back to integer formatting in `blue_uart_control.c`.
