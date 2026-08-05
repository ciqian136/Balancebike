# -*- coding: utf-8 -*-
"""平衡车 USART1 通信协议 + 串口架构自动测试脚本

用法: python uart_proto_test.py [COM口]   例如 python uart_proto_test.py COM5
需要: pip install pyserial
"""
import sys
import time
import serial

BAUD = 115200


def checksum(cmd, data):
    s = cmd
    n = len(data)
    s += n & 0xFF
    s += (n >> 8) & 0xFF
    for b in data:
        s += b
    return s & 0xFF


def pack(cmd, data):
    n = len(data)
    head = bytes([0x55, cmd, n & 0xFF, (n >> 8) & 0xFF])
    tail = bytes([checksum(cmd, data), 0xFF])
    return head + bytes(data) + tail


def wait_echo(ser, expect, timeout=1.0):
    """读取回发数据并比对，返回 (成功, 收到内容)"""
    ser.timeout = timeout
    buf = b""
    end = time.time() + timeout
    while time.time() < end and len(buf) < len(expect):
        r = ser.read(len(expect) - len(buf))
        if r:
            buf += r
        else:
            break
    return buf == expect, buf


def run_test(name, ok, detail):
    status = "PASS" if ok else "FAIL"
    print(f"[{status}] {name}  {detail}")
    return ok


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return 1
    port = sys.argv[1]
    ser = serial.Serial(port, BAUD, timeout=1)
    ser.reset_input_buffer()
    time.sleep(0.2)
    print(f"已连接 {port} @ {BAUD}")

    results = []

    # ---- 测试A: 空数据帧 ----
    frame = pack(0x01, b"")
    ser.write(frame)
    ok, got = wait_echo(ser, frame)
    results.append(run_test("A 空数据帧回路", ok, frame.hex().upper()))

    # ---- 测试B: 带数据帧 ----
    frame = pack(0x02, b"OK")
    ser.write(frame)
    ok, got = wait_echo(ser, frame)
    results.append(run_test("B 带数据帧回路", ok, frame.hex().upper()))

    # ---- 测试C: 数据内含 0x55 ----
    frame = pack(0x01, bytes([0x55, 0xAA, 0xBB]))
    ser.write(frame)
    ok, got = wait_echo(ser, frame)
    results.append(run_test("C 数据含帧头0x55", ok, frame.hex().upper()))

    # ---- 测试D: 一帧拆两次发 ----
    frame = pack(0x10, bytes([0x11, 0x22, 0x33, 0x44]))
    mid = len(frame) // 2
    ser.write(frame[:mid])
    time.sleep(0.05)
    ser.write(frame[mid:])
    ok, got = wait_echo(ser, frame)
    results.append(run_test("D 跨空闲分段发送", ok, frame.hex().upper()))

    # ---- 测试E: 突发 1310 字节 (> 1KB DMA 绕回) ----
    long_frame = pack(0x20, list(range(256)))          # 262 字节/帧
    burst = long_frame * 5                              # 1310 字节连续发送
    ser.write(burst)
    ok, got = wait_echo(ser, long_frame * 5, timeout=3.0)
    n_echo = len(got) // len(long_frame) if got else 0
    results.append(run_test(
        "E 突发>1KB DMA绕回", ok,
        f"发送{len(burst)}B, 期望5帧回发, 实际收到{len(got)}B/{n_echo}帧"))

    # ---- 测试F: 错误校验和应被拒绝 ----
    bad = pack(0x01, b"")
    bad = bad[:-2] + bytes([(bad[-2] + 1) & 0xFF, 0xFF])   # 改坏校验和
    ser.write(bad)
    ser.timeout = 0.3
    junk = ser.read(64)
    ok = (junk == b"")
    results.append(run_test("F 错误校验和拒绝", ok, "应无回发"))

    ser.close()
    passed = sum(results)
    print(f"\n结果: {passed}/6 通过")
    return 0 if passed == 6 else 1


if __name__ == "__main__":
    sys.exit(main())
