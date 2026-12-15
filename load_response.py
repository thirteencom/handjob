"""load_response.py — 加载响应测试（只读，不驱动关节）

目的：验证最重要的一件事 —— 手指被外力压住时，电流读数会不会明显变化。
如果压下去电流几乎不动，说明这套固件/舵机的电流检测不足以做力反馈，
后面的标定和闭环都没有意义，必须先换方案。

流程（全程只发 win <id>，不发送任何运动命令）：
  阶段 idle     ：空载记录 N 秒
  阶段 loaded   ：屏幕上提示“现在压住”，继续记录 M 秒（你手动施加压力）
  阶段 release  ：提示“松开”，再记录 K 秒，看是否恢复

输出：runs/load_<joint>_<时间戳>.csv （字段含 phase）
      以及控制台统计表：均值 / 极差 / 标准差 / 位置变化

单位说明：current_raw 是固件原始返回，单位未核实；
这里只做相对比较（加载前后差值），不换算成 mA 或牛顿。

安全：电流绝对值或温度超过阈值会立即停止并提示松手。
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


def read_until(ser, predicate, timeout):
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
    """读一次 win，返回 dict；读不到的有效字段为 None。"""
    ser.write(f"win {joint}\n".encode("ascii"))
    ser.flush()
    line1, ok1 = read_until(ser, lambda s: s.startswith(f"ID {joint}: pos="), 1.5)
    line2, ok2 = read_until(ser, lambda s: "voltage=" in s and "current=" in s, 1.5)

    rec = {"pos": None, "cur": None, "temp": None, "volt": None, "moving": None}
    if ok1:
        m = POS_RE.search(line1)
        if m and m.group(1) != "READ_FAILED":
            rec["pos"] = int(m.group(2))
    if ok2:
        m = STATUS_RE.search(line2)
        if m:
            rec["volt"] = int(m.group(1))
            rec["temp"] = int(m.group(2))
            rec["cur"] = int(m.group(3))
            rec["moving"] = int(m.group(4))
    return rec


def phase_collect(ser, joint, phase, seconds, hz, rows,
                  cur_limit, temp_limit):
    """采集一个阶段，返回 (是否因安全中止)。"""
    interval = 1.0 / hz
    t0 = time.monotonic()
    while True:
        loop_start = time.monotonic()
        elapsed = loop_start - t0
        if elapsed >= seconds:
            return False

        rec = sample(ser, joint)
        assumed = 0 if (rec["pos"] is not None and rec["cur"] is not None) else 1
        rows.append([phase, round(elapsed, 3), rec["pos"], rec["cur"],
                     rec["temp"], rec["volt"], rec["moving"], assumed])

        print(f"  [{phase}] t={elapsed:5.1f}s  pos={rec['pos'] if rec['pos'] is not None else '-':>6}"
              f"  cur={rec['cur'] if rec['cur'] is not None else '-':>6}"
              f"  temp={rec['temp'] if rec['temp'] is not None else '-':>3}"
              f"  assumed={assumed}")

        # 安全阈值：电流绝对值或温度过高，立即停止
        if rec["cur"] is not None and abs(rec["cur"]) >= cur_limit:
            print(f"\n[!] 电流绝对值 {abs(rec['cur'])} 达到阈值 {cur_limit}，停止采集，请立刻松手。")
            return True
        if rec["temp"] is not None and rec["temp"] >= temp_limit:
            print(f"\n[!] 温度 {rec['temp']}℃ 达到阈值 {temp_limit}℃，停止采集。")
            return True

        remain = interval - (time.monotonic() - loop_start)
        if remain > 0:
            time.sleep(remain)


def describe(vals):
    vals = [v for v in vals if v is not None]
    if not vals:
        return "无有效数据"
    return (f"均值 {statistics.mean(vals):7.2f}   "
            f"最小 {min(vals):6d}   最大 {max(vals):6d}   "
            f"极差 {max(vals) - min(vals):6d}   "
            f"标准差 {statistics.pstdev(vals):6.2f}")


def main():
    ap = argparse.ArgumentParser(description="加载响应测试（只读）")
    ap.add_argument("--port", default="COM19")
    ap.add_argument("--joint", type=int, default=0, help="0=食指 … 6=拇指肌腱")
    ap.add_argument("--idle", type=float, default=5.0, help="空载记录秒数")
    ap.add_argument("--loaded", type=float, default=10.0, help="加载记录秒数")
    ap.add_argument("--release", type=float, default=5.0, help="松开后记录秒数")
    ap.add_argument("--hz", type=float, default=1.0)
    ap.add_argument("--cur-limit", type=int, default=300,
                    help="电流原始值绝对值上限，超过即停止（默认 300，保守）")
    ap.add_argument("--temp-limit", type=int, default=50, help="温度上限 ℃")
    ap.add_argument("--outdir", default="runs")
    ap.add_argument("--wait", type=float, default=3.0)
    args = ap.parse_args()

    if not 0 <= args.joint <= 6:
        raise SystemExit("joint 必须是 0..6")

    outdir = Path(args.outdir)
    outdir.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    csv_path = outdir / f"load_{args.joint}_{stamp}.csv"

    ser = serial.Serial(port=None, baudrate=921600, timeout=0.2, write_timeout=1)
    ser.port = args.port
    ser.dtr = False
    ser.rts = False

    print(f"打开 {args.port} @921600，等待启动输出结束 {args.wait}s ...")
    ser.open()
    time.sleep(args.wait)
    ser.reset_input_buffer()

    rows = []
    aborted = False

    try:
        print(f"\n=== 阶段 1/3：空载（{args.idle:.0f}s）—— 手不要碰 ===")
        aborted = phase_collect(ser, args.joint, "idle", args.idle, args.hz, rows,
                                args.cur_limit, args.temp_limit)

        if not aborted:
            print(f"\n=== 阶段 2/3：加载（{args.loaded:.0f}s）===")
            print("  请现在用手指轻轻压住目标手指，保持压力。")
            print("  从很轻开始；如果电流突然变大或发烫，立刻松手。")
            input("  准备好后按回车开始记录（保持按压直到本阶段结束）...")
            aborted = phase_collect(ser, args.joint, "loaded", args.loaded, args.hz, rows,
                                    args.cur_limit, args.temp_limit)

        if not aborted:
            print(f"\n=== 阶段 3/3：松开（{args.release:.0f}s）—— 现在放手 ===")
            input("  松手后按回车继续...")
            aborted = phase_collect(ser, args.joint, "release", args.release, args.hz, rows,
                                    args.cur_limit, args.temp_limit)
    except (KeyboardInterrupt, EOFError):
        print("\n手动中止。")
    finally:
        ser.close()

    with open(csv_path, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["phase", "t_s", "pos", "current_raw", "temp_c", "voltage_raw", "moving", "assumed"])
        w.writerows(rows)

    print(f"\n已保存 {len(rows)} 条 → {csv_path}")

    # ---------- 统计 ----------
    def col(phase, key):
        return [int(r[{"pos": 2, "cur": 3, "temp": 4}[key]]) for r in rows
                if r[0] == phase and r[{"pos": 2, "cur": 3, "temp": 4}[key]] is not None]

    print("\n" + "=" * 72)
    print("统计")
    print("=" * 72)
    for phase in ("idle", "loaded", "release"):
        curs = col(phase, "cur")
        poss = col(phase, "pos")
        if not curs and not poss:
            continue
        print(f"\n[{phase}] {len(curs)} 点")
        print(f"  电流 : {describe(curs)}")
        print(f"  位置 : {describe(poss)}")

    idle_cur = col("idle", "cur")
    loaded_cur = col("loaded", "cur")
    idle_pos = col("idle", "pos")
    loaded_pos = col("loaded", "pos")

    print("\n" + "=" * 72)
    print("结论判据")
    print("=" * 72)
    if idle_cur and loaded_cur:
        i_mean = statistics.mean(idle_cur)
        l_mean = statistics.mean(loaded_cur)
        delta = l_mean - i_mean
        noise = statistics.pstdev(idle_cur) if len(idle_cur) > 1 else 0.0
        ratio = abs(delta) / noise if noise > 1e-9 else float("inf")

        print(f"  空载均值 {i_mean:7.2f} → 加载均值 {l_mean:7.2f}   变化 {delta:+7.2f}")
        print(f"  空载噪声(标准差) {noise:.2f}    信噪比 {ratio:.1f}×")

        if idle_pos and loaded_pos:
            dp = statistics.mean(loaded_pos) - statistics.mean(idle_pos)
            print(f"  位置均值变化 {dp:+.1f} counts")

        print()
        if ratio >= 5:
            print("  ✅ 加载后电流变化显著高于空载噪声 → 电流可作为接触/受力信号")
            print("     下一步：多档不同力度，做电流-力度关系标定。")
        elif ratio >= 2:
            print("  ⚠ 有响应但不够稳定 → 需要加大力度范围或提高采样，再判断")
        else:
            print("  ❌ 加载前后电流差异不高于噪声 → 当前配置下电流无法区分受力")
            print("     可能原因：压力太小 / 舵机处于低扭矩保持 / 电流读数未反映负载")
            print("     对策：先确认手指确实被推动（看 pos 是否变化），再考虑提高 tor 后再测。")

    if aborted:
        print("\n[!] 本次因安全阈值提前结束，数据不完整。")
    print("\n注意：current_raw 单位未核实，以上只做相对比较，不能直接换算为牛顿。")


if __name__ == "__main__":
    main()
