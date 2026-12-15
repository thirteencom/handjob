"""telemetry_log.py — 只读遥测记录（只发 win <id>，不驱动任何关节）

用途：为力反馈实验采集空载基线。
必须先在串口终端确认 win 输出中 pos/mode/torque_enable 都是合理值，
否则记录到的数据不可用。

用法：
  py -3.12 telemetry_log.py --port COM19 --joint 0 --seconds 60
  py -3.12 telemetry_log.py --port COM19 --joint 0 --seconds 300 --hz 2 --tag cold

输出：runs/telemetry_<joint>_<tag>_<时间戳>.csv
字段：t_s, pos, current_raw, temp_c, voltage_raw, moving, assumed
      assumed=1 表示本次没解析到有效数值，不能当作真实遥测。

单位说明：current_raw 是固件 ReadCurrent 的原始返回，未换算成 mA 或牛顿。
HLSCL 库不在本机，单位与错误值规则尚未核实，因此 CSV 只保留原值，
不做任何“电流=力”的推断。
"""

import argparse
import csv
import re
import time
from datetime import datetime
from pathlib import Path

import serial

POS_RE = re.compile(r"pos=(READ_FAILED|(-?\d+))")
STATUS_RE = re.compile(
    r"voltage=(-?\d+).*?temp=(-?\d+)\s*C.*?current=(-?\d+).*?moving=(-?\d+)"
)


def read_until(ser, predicate, timeout):
    """读行直到 predicate 命中或超时。返回 (line, 命中与否)。"""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        raw = ser.readline()
        if not raw:
            continue
        line = raw.decode("utf-8", errors="replace").strip()
        if predicate(line):
            return line, True
    return "", False


def main():
    ap = argparse.ArgumentParser(description="angle_test 只读遥测记录")
    ap.add_argument("--port", default="COM19")
    ap.add_argument("--joint", type=int, default=0, help="关节/舵机 ID：0=食指 … 6=拇指肌腱")
    ap.add_argument("--seconds", type=float, default=60.0)
    ap.add_argument("--hz", type=float, default=1.0, help="采样频率，win 每次要读多个寄存器，别设太高")
    ap.add_argument("--tag", default="idle", help="数据标签，如 cold / warm / loaded")
    ap.add_argument("--outdir", default="runs")
    ap.add_argument("--wait", type=float, default=3.0, help="打开串口后等待启动输出结束")
    args = ap.parse_args()

    if not 0 <= args.joint <= 6:
        raise SystemExit("joint 必须是 0..6")
    if not 0.2 <= args.hz <= 10:
        raise SystemExit("hz 建议 0.2..10；过高会导致串口来不及回应")

    outdir = Path(args.outdir)
    outdir.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    csv_path = outdir / f"telemetry_{args.joint}_{args.tag}_{stamp}.csv"

    ser = serial.Serial(port=None, baudrate=921600, timeout=0.2, write_timeout=1)
    ser.port = args.port
    ser.dtr = False
    ser.rts = False

    print(f"打开 {args.port} @921600，等待启动输出结束 {args.wait}s ...")
    ser.open()
    time.sleep(args.wait)
    ser.reset_input_buffer()

    interval = 1.0 / args.hz
    rows = []
    assumed_total = 0
    print(f"开始记录：ID {args.joint}，{args.seconds:.0f}s @ {args.hz}Hz → {csv_path}")

    try:
        t0 = time.monotonic()
        while True:
            loop_start = time.monotonic()
            elapsed = loop_start - t0
            if elapsed >= args.seconds:
                break

            ser.write(f"win {args.joint}\n".encode("ascii"))
            ser.flush()

            line1, ok1 = read_until(ser, lambda s: s.startswith(f"ID {args.joint}: pos="), 1.5)
            line2, ok2 = read_until(ser, lambda s: "voltage=" in s and "current=" in s, 1.5)

            pos = cur = temp = volt = moving = None
            if ok1:
                m = POS_RE.search(line1)
                if m and m.group(1) != "READ_FAILED":
                    pos = int(m.group(2))
            if ok2:
                m = STATUS_RE.search(line2)
                if m:
                    volt = int(m.group(1))
                    temp = int(m.group(2))
                    cur = int(m.group(3))
                    moving = int(m.group(4))

            assumed = 0 if (pos is not None and cur is not None) else 1
            assumed_total += assumed

            rows.append([round(elapsed, 3), pos, cur, temp, volt, moving, assumed])
            print(
                f"  t={elapsed:6.1f}s  pos={pos if pos is not None else '-':>6}  "
                f"cur={cur if cur is not None else '-':>5}  "
                f"temp={temp if temp is not None else '-':>3}  assumed={assumed}"
            )

            remain = interval - (time.monotonic() - loop_start)
            if remain > 0:
                time.sleep(remain)
    except KeyboardInterrupt:
        print("\n手动中止。")
    finally:
        ser.close()

    with open(csv_path, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "pos", "current_raw", "temp_c", "voltage_raw", "moving", "assumed"])
        w.writerows(rows)

    print(f"\n已保存 {len(rows)} 条 → {csv_path}")
    if assumed_total:
        rate = assumed_total / len(rows) * 100 if rows else 0
        print(f"[!] 其中 {assumed_total} 条未读到有效数据（{rate:.0f}%），该段不能当有效基线。")
    print("提示：current_raw 为固件原始返回，单位未核实，勿直接换算成功率或牛顿。")


if __name__ == "__main__":
    main()
