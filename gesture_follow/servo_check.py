# -*- coding: utf-8 -*-
"""标定方向检查：依次去 start / end，观察手指姿态。

用法：
    python servo_check.py      # 默认检查 ID0（食指）
    python servo_check.py 0 1 2 3

每步会停顿，按 Enter 继续。力矩先降到 150，避免拉伤腱绳。
"""
import sys
import time

import serial

PORT = "COM14"
TORQUE = 300
SPEED = 600
DWELL = 2.5


def main():
    ids = [int(x) for x in sys.argv[1:]] or [0]
    ser = serial.Serial(PORT, 921600, timeout=0.2)
    time.sleep(1.5)
    ser.reset_input_buffer()
    ser.write(("tor %d\n" % TORQUE).encode())
    ser.write(("spd %d\n" % SPEED).encode())
    time.sleep(0.3)

    try:
        for ident in ids:
            print("\n=== ID %d ===" % ident)
            input("按 Enter 去 end（3）...")
            ser.write(("go %d 3\n" % ident).encode())
            time.sleep(DWELL)
            print("现在应该在 end。看这根手指：伸直还是弯曲？")
            input("记下来后按 Enter 去 start（1）...")
            ser.write(("go %d 1\n" % ident).encode())
            time.sleep(DWELL)
            print("现在应该在 start。看这根手指：伸直还是弯曲？")
            input("记下来后按 Enter 处理下一个 ID...")
    finally:
        ser.close()
        print("\n完成。报告每个 ID 在 start/end 是伸还是弯。")


if __name__ == "__main__":
    main()
