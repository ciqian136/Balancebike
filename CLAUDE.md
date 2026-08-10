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

**Bluetooth PID-debug test** (USART2 @ 9600): the phone app sends `[slider,kp,2.5]` (slider, kept) and `[joystick,...]` (kept, currently ignored); bytes outside `[...]` are ignored. The old `[key,...]` button module is **removed**. On power-up the firmware sends a one-time `bike,ready\r\n` boot prompt, then streams `[plot,target,actual]` every 40 ms.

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
- **`Hardware/`** — handwritten peripheral drivers (see Peripheral Map). The UART layer is split by direction: `uart_rx.c` is the DMA+idle receive engine for USART2 (Bluetooth), `uart_tx.c` is the shared non-blocking send layer.
- **`APP/`** — application layer: `task/task.c` (task functions + shared globals), `task/schedule.c` (cooperative scheduler), `PID/PID.c` (positional PID: derivative-first + incomplete derivative + anti-windup), `communicate/pid_debug.c` (active PID-debug text protocol).

### UART receive (`Hardware/uart_rx.c`)

USART2 (Bluetooth) uses **DMA circular receive + idle-line interrupt** (`HAL_UARTEx_ReceiveToIdle_DMA`). The three receive events (half-transfer HT / full-transfer TC / idle) funnel into the **single global** `HAL_UARTEx_RxEventCallback`, a table-driven engine: the UART has a `uart_rx_t` instance in a `uart_rx[]` table looked up by `huart->Instance`, and one shared `rx_handle_event()` handles all three event types. Same approach for `HAL_UART_ErrorCallback` (restarts DMA after ORE/frame errors, otherwise the UART silently stops receiving).

Key invariants:
- The UART has its own DMA buffer (`DMA_RX_BUF_SIZE`) + ring queue (`RX_QUEUE_SIZE` = 2×DMA buf). Ring queues are power-of-2 with **1 reserved byte** so full/empty are distinguishable. Single-producer (ISR) / single-consumer (main loop), no locking.
- `uart_rx_receive(&huart2, ...)` drains the queue; `task.c`'s `uart_proc` feeds the bytes into its text parser.

### Non-blocking send (`Hardware/uart_tx.c`)

`uart_send(huart, buf, len)` copies into a per-UART TX ring buffer and drives `HAL_UART_Transmit_IT` in segments; `HAL_UART_TxCpltCallback` (defined here) advances the cursor and starts the next segment. `uart_printf()` is the printf-style wrapper. **If the TX ring is full the whole segment is dropped and `uart_send` returns false** — don't flood a UART.

### PID 调试文本协议 (`APP/communicate/pid_debug.c`)

USART2 (Bluetooth) carries **human-readable text** for PID tuning; `uart_proc` in `task.c` drains the queue and feeds the bytes to the parser.

- **USART2 (Bluetooth, 9600)** — `[...]` frames from the phone app: `[slider,name,value]` sets only **kp/ki/kd** (slider values used directly, no scaling — user configures the app's range/step); `[joystick,...]` is parsed but ignored (temporarily kept). The old `[key,...]` button module is **removed**. Bytes outside `[...]` are ignored. `pid_debug_bt_send_boot()` sends a one-time `bike,ready\r\n` boot prompt at power-on; `pid_debug_report_bt()` periodically sends `[plot,target,actual]\r\n` for the app's chart.

Parameters are written into the shared global `PID_t pid_speed` (see `task.h`) through a name→field table (`pid_params[]` in `pid_debug.c`). Float reporting uses `printf %.2f`, enabled by the `-u _printf_float` linker flag in `cmake/gcc-arm-none-eabi.cmake` (costs ~4 KB FLASH).

### Task scheduler (`APP/task/schedule.c`)

Cooperative, time-sliced loop: `schedule_task_t[]` holds `{func, period_ms}` and `schedule_run()` fires each when `HAL_GetTick()` elapses. Tasks in `task.c` communicate through **shared global variables** (producers write, OLED task reads: `key_display_id`, `mpu6050_data`, `pid_speed`).

`schedule_init()` is the single entry point for all app-layer hardware init (including `uart_rx_init(&huart2)` and `PID_init(&pid_speed)` + default output limits + `pid_speed.d_alpha = 0.3f` default, then `pid_debug_bt_send_boot()` for the Bluetooth boot prompt); `main.c` is now a thin shell that calls `schedule_init()` once then loops on `schedule_run()`. Add new periodic work as a `{func, period_ms}` entry in `schedule_task_t[]`.

Current task table: `OLED_proc` 50 ms, `key_proc` 10 ms, `MPU6050_proc` 100 ms, `PID_control_proc` 10 ms, `led_proc` 500 ms, `uart_proc` 1 ms, `pid_debug_report_bt` 40 ms.

**PID 速度环 (`PID_control_proc`)** reads both encoders via `encoder_get()` (which read-and-clears the counter), averages them into `pid_speed.actual` (速度量纲 = 每 10 ms 周期的增量计数), calls `PID_update(&pid_speed)`, and drives both motors with `motor_set(0/1, pid_speed.out)` — motors now only ever driven by this task. `key_proc` no longer touches PWM; it adjusts `pid_speed.target` (K0 → 0, K1 → +10, K2 → −10, K3 ignored). `OLED_proc` shows `target/actual/out/kp/ki/kd`. **kp/ki/kd 初值为 0（电机不动，安全），经蓝牙 slider 调节；PID 参数需在车上整定。**

## Gotchas

- Only ever call `uart_rx_init(&huart2)` **after** `MX_DMA_Init()` + `MX_USART2_UART_Init()` (it starts DMA reception).
- HAL UART/DMA callbacks are project-wide singletons — the strong implementations in `uart_rx.c` (RxEvent + Error) and `uart_tx.c` (TxCplt) are the only ones allowed; new UARTs must be added to the `uart_rx[]` table / `tx_get()`, not redefined.
- `bt_buf` in `task.c`'s `uart_proc` is a `static` local — it's fine, just don't move it to a stack-unsafe scope.
- RX buffers are small (`DMA_RX_BUF_SIZE` = 128 → 256 B queue) — `uart_proc` at 1 ms must drain promptly; a burst larger than the queue before a drain cycle drops bytes.
- `printf %f` is **enabled** via `-u _printf_float` in `cmake/gcc-arm-none-eabi.cmake` (nano.specs omits it by default) — costs ~4 KB FLASH; if flash runs low, remove the flag and fall back to integer formatting in `pid_debug.c`.
