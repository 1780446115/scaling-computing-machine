#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
serial_capture.py — 串口原样落盘 + 终端实时回显

为什么不用 idf.py monitor 重定向：
  - idf.py monitor 需要真终端，管道/重定向会被拒；
  - PowerShell 5.1 的 Tee-Object/> 会把日志写成 UTF-16LE，
    后面的校准脚本读不了。
本脚本直接写原始字节，无编码问题。

用法：
    python tools\\serial_capture.py COM5 stage1_A.log
    python tools\\serial_capture.py COM5 stage1_A.log 115200
    python tools\\serial_capture.py COM5 stage1_A.log 115200 60   # 抓 60 秒自动停

Ctrl+C 结束。依赖 pyserial：pip install pyserial
"""
import sys
import time

try:
    import serial
except ImportError:
    sys.exit("[x] 缺 pyserial：pip install pyserial")

if len(sys.argv) < 3:
    sys.exit(__doc__)

port = sys.argv[1]
out_path = sys.argv[2]
baud = int(sys.argv[3]) if len(sys.argv) > 3 else 115200
duration = float(sys.argv[4]) if len(sys.argv) > 4 else 0.0

try:
    ser = serial.Serial(port, baud, timeout=0.5)
except Exception as e:
    sys.exit("[x] 打不开 %s：%s（串口号错？被 monitor 占着？）" % (port, e))

saved = 0
f = open(out_path, "ab", buffering=0)
t0 = time.time()
print("[*] 抓取中 %s @%d → %s（Ctrl+C 结束）" % (port, baud, out_path))
try:
    while True:
        chunk = ser.read(4096)
        if chunk:
            f.write(chunk)
            saved += len(chunk)
            sys.stdout.write(chunk.decode("utf-8", "replace"))
            sys.stdout.flush()
        if duration and (time.time() - t0) >= duration:
            break
except KeyboardInterrupt:
    pass
finally:
    f.close()
    ser.close()
    print("\n[saved %d bytes -> %s]" % (saved, out_path))
