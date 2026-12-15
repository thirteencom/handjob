"""force_ladder.py — 力级阶梯测试（只读 + 一次 hold 使能）

目的：拿到「压力等级 → 电流偏离零点幅度」的对应关系。
上一轮已有证据：空载电流稳定、加载后电流极差 154、信噪比约 16 倍，
说明电流能反映受力。现在要回答：压力越大，读数是否单调越大。

做法：
  1. 自动读当前位置并下发同值 abs（使能扭矩，不主动转）
  2. 每档先测「不碰」的零点，再提示你压住、记录 N 秒
  3. 共若干档，力度由轻到重；你手动控制力度
  4. 统计每档：零点、电流范围、偏离零点幅度、位置偏移
  5. 判断是否单调；单调则说明可用「电流幅度」做接触/力度分级

安全：全程只读 win，只有开始那一次 abs 使能。
      电流绝对值或温度超过阈值会立即停止并提示松手。
      结束时打印 stop 命令，可手动解除扭矩。

用法：
  py -3.12 force_ladder.py --port COM19 --joint 6
  py -3.12 force_ladder.py --port COM19 --joint 6 --levels 3 --hold 6
"""

import argparse
import csv
import re
import statistics
import time
from datetime import datetime
from pathlib import Path

import serial

POS_RE = re.compile(r"pos=(READ_FAILED|(-?\d+))")
STATUS_RE = re.compile(
    r"voltage=(-?\d+).*?temp=(-?\d+)\s*C.*?current=(-?\d+).*?moving=(-?\d+)"
)


def read_line(ser, predicate, timeout):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        raw = ser.readline()
        if not raw:
            continue
        line = raw.decode("utf-8", errors="replace").strip()
        if predicate(line):
            return line, True
    return "", False


def sample(ser, joint):
    ser.write(f"win {joint}\n".encode("ascii"))
    ser.flush()
    l1, ok1 = read_line(ser, lambda s: s.startswith(f"ID {joint}: pos="), 1.5)
    l2, ok2 = read_line(ser, lambda s: "voltage=" in s and "current=" in s, 1.5)
    rec = {"pos": None, "cur": None, "temp": None}
    if ok1:
        m = POS_RE.search(l1)
        if m and m.group(1) != "READ_FAILED":
            rec["pos"] = int(m.group(2))
    if ok2:
        m = STATUS_RE.search(l2)
        if m:
            rec["temp"] = int(m.group(2))
            rec["cur"] = int(m.group(3))
    return rec


def collect(ser, joint, seconds, hz, cur_limit, temp_limit):
    """采集一段，返回 (positions, currents) 与是否触发安全停止。"""
    interval = 1.0 / hz
    positions, currents = [], []
    t0 = time.monotonic()
    while True:
        loop = time.monotonic()
        if loop - t0 >= seconds:
            break
        rec = sample(ser, joint)
        if rec["pos"] is not None:
            positions.append(rec["pos"])
        if rec["cur"] is not None:
            currents.append(rec["cur"])
        print(f"    pos={rec['pos'] if rec['pos'] is not None else '-':>6}"
              f"  cur={rec['cur'] if rec['cur'] is not None else '-':>6}"
              f"  temp={rec['temp'] if rec['temp'] is not None else '-':>3}")
        if rec["cur"] is not None and abs(rec["cur"]) >= cur_limit:
            print(f"  [!] 电流绝对值达到 {cur_limit}，停止采集。")
            return positions, currents, True
        if rec["temp"] is not None and rec["temp"] >= temp_limit:
            print(f"  [!] 温度达到 {temp_limit}℃。")
            return positions, currents, True
        remain = interval - (time.monotonic() - loop)
        if remain > 0:
            time.sleep(remain)
    return positions, currents, False


def main():
    ap = argparse.ArgumentParser(description="力级阶梯测试")
    ap.add_argument("--port", default="COM19")
    ap.add_argument("--joint", type=int, default=6)
    ap.add_argument("--levels", type=int, default=3, help="力度档数（不含零点）")
    ap.add_argument("--hold", type=float, default=6.0, help="每档记录秒数")
    ap.add_argument("--idle", type=float, default=3.0, help="每档前零点记录秒数")
    ap.add_argument("--hz", type=float, default=5.0)
    ap.add_argument("--cur-limit", type=int, default=400)
    ap.add_argument("--temp-limit", type=int, default=50)
    ap.add_argument("--outdir", default="runs")
    ap.add_argument("--wait", type=float, default=3.0)
    args = ap.parse_args()

    outdir = Path(args.outdir)
    outdir.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    csv_path = outdir / f"ladder_{args.joint}_{stamp}.csv"

    ser = serial.Serial(port=None, baudrate=921600, timeout=0.2, write_timeout=1)
    ser.port = args.port
    ser.dtr = False
    ser.rts = False
    ser.open()
    print(f"已打开 {args.port}，等待启动输出 {args.wait}s ...")
    time.sleep(args.wait)
    ser.reset_input_buffer()

    rows = []          # [level, phase, index, pos, cur, temp]
    summary = []      # 每档统计
    aborted = False

    try:
        # ---- 使能：读当前位置，下发同值 abs ----
        l, ok = read_line(ser, lambda s: s.startswith(f"ID {args.joint}"), 3)
        ser.write(f"pos {args.joint}\n".encode("ascii")); ser.flush()
        l, ok = read_line(ser, lambda s: s.startswith(f"ID {args.joint}"), 3)
        m = POS_RE.search(l)
        if not ok or not m or m.group(1) == "READ_FAILED":
            raise SystemExit("读不到当前位置，未使能，退出。")
        cur_pos = m.group(2)
        print(f"\nID {args.joint} 当前 pos={cur_pos}，下发同值 abs 使能（不主动转）")
        ser.write(f"abs {args.joint} {cur_pos}\n".encode("ascii")); ser.flush()
        time.sleep(1.0)
        ser.reset_input_buffer()

        for level in range(args.levels + 1):
            label = "零点（不碰）" if level == 0 else f"第 {level} 档压力"
            print(f"\n=== 档位 {level}/{args.levels}：{label} ===")

            # 零点段
            print(f"  先测零点 {args.idle:.0f}s，手不要碰")
            p0, c0, stop = collect(ser, args.joint, args.idle, args.hz,
                                   args.cur_limit, args.temp_limit)
            for i, (p, c) in enumerate(zip(p0, c0)):
                rows.append([level, "zero", i, p, c, None])
            zero_mean = statistics.mean(c0) if c0 else None

            if level == 0:
                summary.append({"level": 0, "label": label, "zero": zero_mean,
                                "cur_min": min(c0) if c0 else None,
                                "cur_max": max(c0) if c0 else None,
                                "dev": statistics.pstdev(c0) if len(c0) > 1 else 0,
                                "pos": statistics.mean(p0) if p0 else None})
                if stop:
                    aborted = True
                    break
                print(f"  零点均值 {zero_mean:.1f}" if zero_mean is not None else "  零点无数据")
                continue

            if stop:
                aborted = True
                break

            print(f"  现在压第 {level} 档（{'轻' if level==1 else '中' if level==2 else '重'}）")
            print("  保持压力直到本段结束；觉得疼、发烫或电流异常就立刻松手。")
            input("  按回车开始记录...")
            pl, cl, stop = collect(ser, args.joint, args.hold, args.hz,
                                   args.cur_limit, args.temp_limit)
            for i, (p, c) in enumerate(zip(pl, cl)):
                rows.append([level, "press", i, p, c, None])

            if cl:
                # 偏离零点的幅度：每个采样点与零点均值之差的绝对值
                dev = [abs(c - zero_mean) for c in cl] if zero_mean is not None else []
                summary.append({
                    "level": level, "label": label, "zero": zero_mean,
                    "cur_min": min(cl), "cur_max": max(cl),
                    "dev": statistics.mean(dev) if dev else None,
                    "dev_max": max(dev) if dev else None,
                    "pos": statistics.mean(pl) if pl else None,
                    "pos_shift": (statistics.mean(pl) - statistics.mean(p0)) if (pl and p0) else None,
                })
            if stop:
                aborted = True
                break

    except (KeyboardInterrupt, EOFError):
        print("\n手动中止。")
    finally:
        ser.close()

    with open(csv_path, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["level", "phase", "idx", "pos", "current_raw", "temp"])
        w.writerows(rows)
    print(f"\n已保存 → {csv_path}")

    # ---------- 汇总 ----------
    print("\n" + "=" * 78)
    print("汇总")
    print("=" * 78)
    print(f"{'档位':<18}{'零点':>8}{'电流范围':>18}{'偏离零点':>10}{'偏离峰值':>10}{'位置变化':>10}")
    print("-" * 78)
    for s in summary:
        if s["level"] == 0:
            print(f"{s['label']:<18}{s['zero'] if s['zero'] is not None else '-':>8}"
                  f"{str(s['cur_min']) + '~' + str(s['cur_max']):>18}"
                  f"{'—':>10}{'—':>10}{'—':>10}")
        else:
            print(f"{s['label']:<18}{s['zero'] if s['zero'] is not None else '-':>8}"
                  f"{str(s['cur_min']) + '~' + str(s['cur_max']):>18}"
                  f"{s['dev'] if s['dev'] is not None else '-':>10.1f}"
                  f"{s.get('dev_max', 0) or 0:>10.1f}"
                  f"{(s.get('pos_shift') or 0):>+10.1f}")

    # ---------- 单调性判断 ----------
    devs = [s["dev"] for s in summary if s["level"] > 0 and s.get("dev") is not None]
    print("\n" + "=" * 78)
    print("判断")
    print("=" * 78)
    if len(devs) >= 2:
        increasing = all(devs[i] < devs[i + 1] for i in range(len(devs) - 1))
        print(f"  各档偏离幅度：{', '.join(f'{d:.1f}' for d in devs)}")
        if increasing:
            print("  ✅ 随压力增大而单调上升 → 可用「电流偏离零点幅度」做接触/力度分级")
            print("     下一步：固定阈值做接触检测，再验证不会把空载误判为接触。")
        else:
            print("  ⚠ 不是严格单调 → 可能力度没拉开、或零点漂移。建议重测并明确区分力度。")
    else:
        print("  档位不足（至少 2 档有效数据）才能判断单调性。")

    if aborted:
        print("\n[!] 本次因安全阈值提前结束。")

    print(f"\n如需解除扭矩：运行 serial_console.py 后输入  stop {args.joint}")
    print("注意：current_raw 单位未核实，本表只做相对比较，不能换算为牛顿。")


if __name__ == "__main__":
    main()
