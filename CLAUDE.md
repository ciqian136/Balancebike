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

**Host-side protocol test** (PC ←→ USART1, needs `pip install pyserial`):

```bash
python tools/uart_proto_test.py COM5
```

Sends test frames over UART and verifies the firmware echoes them back (checksum rejection, split frames, >1 KB DMA wrap-around burst).

## Peripheral Map (from `basetest.ioc`)

| Peripheral | Function | Pins / notes |
|---|---|---|
| USART1 | Host/debug link | PA9 TX / PA10 RX, **115200 baud** |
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
- **`Hardware/`** — handwritten peripheral drivers (see Peripheral Map). The UART layer is split by direction: `uart_rx.c` is the unified DMA+idle receive engine for both USART1/2, `uart_tx.c` is the shared non-blocking send layer.
- **`APP/`** — application layer: `task/task.c` (task functions + shared globals), `task/schedule.c` (cooperative scheduler), `communicate/protocol.c` (frame protocol encode/parse).

### Dual-UART receive (`Hardware/uart_rx.c`)

Both UARTs use **DMA circular receive + idle-line interrupt** (`HAL_UARTEx_ReceiveToIdle_DMA`). The three receive events (half-transfer HT / full-transfer TC / idle) funnel into the **single global** `HAL_UARTEx_RxEventCallback`, a table-driven engine: each UART has a `uart_rx_t` instance in a `uart_rx[]` table looked up by `huart->Instance`, and one shared `rx_handle_event()` handles all three event types. Same approach for `HAL_UART_ErrorCallback` (restarts DMA after ORE/frame errors, otherwise the UART silently stops receiving).

Key invariants:
- Each UART has its own DMA buffer (`DMA_RX_BUF_SIZE`) + ring queue (`RX_QUEUE_SIZE` = 2×DMA buf). Ring queues are power-of-2 with **1 reserved byte** so full/empty are distinguishable. Single-producer (ISR) / single-consumer (main loop), no locking.
- `uart_rx_receive(&huart1, ...)` / `uart_rx_receive(&huart2, ...)` drain the queues; `main.c` feeds bytes into the protocol parser.

### Non-blocking send (`Hardware/uart_tx.c`)

`uart_send(huart, buf, len)` copies into a per-UART TX ring buffer and drives `HAL_UART_Transmit_IT` in segments; `HAL_UART_TxCpltCallback` (defined here) advances the cursor and starts the next segment. `uart_printf()` is the printf-style wrapper. **If the TX ring is full the whole segment is dropped and `uart_send` returns false** — don't flood a UART.

### Frame protocol (`APP/communicate/protocol.c`)

Frame format: `0x55 | CMD | LEN_LO | LEN_H | DATA[LEN] | CHECKSUM | 0xFF`. Checksum = sum of CMD + LEN bytes + all data bytes (8-bit). Encode: `send_protocol_frame_uart(huart, cmd, data, len)` / `send_protocol_frame()` (defaults to USART1). Decode: `proto_parser_t` is a **multi-instance byte state machine** — each UART owns its own parser (`proto_parser_feed()` returns true on a validated frame). The `uart_proc` task in `task.c` drains both UART queues, feeds the parsers, and echoes validated frames back; branch on `frame.cmd` there for business logic.

### Task scheduler (`APP/task/schedule.c`)

Cooperative, time-sliced loop: `schedule_task_t[]` holds `{func, period_ms}` and `schedule_run()` fires each when `HAL_GetTick()` elapses. Tasks in `task.c` communicate through **shared global variables** (producers write, OLED task reads: `key_display_id`, `mpu6050_data`, `encoder0/1`, `motor0/1_value`).

`schedule_init()` is the single entry point for all app-layer hardware init (including `uart_rx_init(&huart1/2)`); `main.c` is now a thin shell that calls `schedule_init()` once then loops on `schedule_run()`. Add new periodic work as a `{func, period_ms}` entry in `schedule_task_t[]`.

## Gotchas

- Only ever call `uart_rx_init(&huart)` **after** `MX_DMA_Init()` + the corresponding `MX_USARTx_UART_Init()` (it starts DMA reception).
- HAL UART/DMA callbacks are project-wide singletons — the strong implementations in `uart_rx.c` (RxEvent + Error) and `uart_tx.c` (TxCplt) are the only ones allowed; new UARTs must be added to the `uart_rx[]` table / `tx_get()`, not redefined.
- `rx_buf`/`bt_buf` in `task.c`'s `uart_proc` are `static` locals — they're fine, just don't move them to a stack-unsafe scope.
- `proto_parser_t.frame.data` points into the parser instance's internal buffer and is overwritten by the next frame — copy it out if you need it beyond the callback.
