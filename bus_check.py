# bus_check.py — 舵机总线自检（任何上机测试之前先跑它）
#
# 为什么需要：固件 list 打印的标定值来自 flash，舵机不在线也会显示 7/7，
#             hand_hal 因此看不出有舵机掉线。这个脚本直接用 scan 问总线。
#
# 用法：
#   py -3.12 bus_check.py                 # 扫一次 + 读每个舵机的电压/温度/电流，给出诊断
#   py -3.12 bus_check.py --watch         # 每 2 秒扫一次，只在结果变化时打印
#                                         # 边扫边逐个晃动/按压接头，哪个接头一动结果就变，就是它
#   py -3.12 bus_check.py --port COM10
# 退出码：7 个舵机全部在线返回 0，否则返回 1（可以放在其他脚本前面当门禁）
# 关掉其他占用串口的程序（包括串口监视器）。

import re
import sys
import time
import queue
import argparse
import threading

import serial

EXPECTED = list(range(7))
NAMES = ["index", "middle", "ring", "pinky", "thumb_flex", "thumb_abd", "thumb_tendon"]

FOUND_RE = re.compile(r"found ID\s+(\d+)")
POS_RE = re.compile(r"pos=\s*(-?\d+)")
TEN_RE = re.compile(r"torque_enable=\s*(-?\d+)")
VOLT_RE = re.compile(r"voltage=\s*(-?\d+)")
TEMP_RE = re.compile(r"temp=\s*(-?\d+)")
CUR_RE = re.compile(r"current=\s*(-?\d+)")
PROTECT_RE = re.compile(r"\[保护\]\s*ID\s*(\d+)")


class Port:
    def __init__(self, port, baud):
        self.ser = serial.Serial(port, baud, timeout=0.05)
        self.q = queue.Queue()
        self.resets = 0
        self.protect = set()
        self.alive = True
        threading.Thread(target=self._loop, daemon=True).start()
        time.sleep(2.0)            # 打开串口可能让 ESP32 复位，等它启动完
        self.drain()
        self.resets = 0            # 开串口引起的那次复位不算

    def _loop(self):
        while self.alive:
            try:
                raw = self.ser.readline()
            except Exception:
                break
            if not raw:
                continue
            s = raw.decode(errors="ignore").strip()
            if not s:
                continue
            if "ESP-ROM" in s:
                self.resets += 1
            m = PROTECT_RE.search(s)
            if m:
                self.protect.add(int(m.group(1)))
            self.q.put(s)

    def drain(self):
        while True:
            try:
                self.q.get_nowait()
            except queue.Empty:
                return

    def cmd(self, text):
        self.ser.write((text + "\n").encode())

    def collect(self, done, timeout):
        """收集输出行，直到 done(line) 为真或超时。"""
        out, t0 = [], time.time()
        while time.time() - t0 < timeout:
            try:
                s = self.q.get(timeout=0.05)
            except queue.Empty:
                continue
            out.append(s)
            if done(s):
                break
        return out

    def close(self):
        self.alive = False
        try:
            self.ser.close()
        except Exception:
            pass


def scan(p):
    p.drain()
    p.cmd("scan")
    lines = p.collect(lambda s: "scan done" in s, timeout=10.0)
    found = sorted({int(m.group(1)) for s in lines for m in [FOUND_RE.search(s)] if m})
    finished = any("scan done" in s for s in lines)
    return found, finished


def read_win(p, i):
    """固件 win 的第三行才是数据行：
           voltage=72 (x0.1V)  temp=41 C  current=147  moving=0
       第二行是 pos/mode/torque_enable。读到 "(-1 = read failed" 才算这一条结束。"""
    p.drain()
    p.cmd(f"win {i}")
    lines = p.collect(lambda s: "read failed" in s or "overheated" in s, timeout=1.5)
    txt = " ".join(lines)
    rec = {"volt": None, "temp": None, "cur": None, "pos": None, "ten": None}
    # 第二行带 "pos=" 前缀；READ FAILED 时是 "pos=READ FAILED (123"，正则会漏掉这个分支
    m = POS_RE.search(txt)
    if m:
        rec["pos"] = int(m.group(1))
    m = TEN_RE.search(txt)
    if m and int(m.group(1)) >= 0:
        rec["ten"] = int(m.group(1))
    m = VOLT_RE.search(txt)
    if m:
        v = int(m.group(1))
        rec["volt"] = None if v < 0 else v / 10.0   # 固件明确标注 (x0.1V)，-1 表示读失败
    m = TEMP_RE.search(txt)
    if m:
        t = int(m.group(1))
        rec["temp"] = t if t >= 0 else None
    m = CUR_RE.search(txt)
    if m:
        c = int(m.group(1))
        # 固件约定 -1 表示读失败；负电流是有效读数（舵机出力方向：位置低于目标时电流为负）
        rec["cur"] = None if c == -1 else c
    return rec


def diagnose(found, recs, resets):
    missing = [i for i in EXPECTED if i not in found]
    tips = []
    if not found:
        tips.append("一个都扫不到：先查 6 V 舵机电源是否接通、开关是否打开；再查主板到第一个舵机的信号线。")
    elif missing:
        tips.append(f"缺 {len(missing)} 个：最可能是菊花链在某处断开。断电，逐个重插接头后再扫；"
                    "或用 --watch 模式边扫边晃接头，结果一变就是那个接头。")
        if len(found) == 1:
            tips.append("只剩 1 个在线时也要排除 ID 冲突：若最近用过 setid 或换过舵机，"
                        "单独接每个舵机各扫一次，确认 ID 各不相同。")
    volts = [r["volt"] for r in recs.values() if r["volt"] is not None]
    if volts and min(volts) < 5.5:
        tips.append(f"电压偏低（最低 {min(volts):.1f} V）：电源电流不够或线太细/太长，动作时可能掉电。")
    if volts and max(volts) - min(volts) > 0.5:
        tips.append("各舵机电压相差超过 0.5 V：链路中有接触电阻大的接头。")
    hot = [i for i, r in recs.items() if r["temp"] is not None and r["temp"] >= 60]
    if hot:
        tips.append(f"舵机 {hot} 温度 ≥ 60 °C：先断电冷却，再测试。")
    off = [i for i, r in recs.items() if r["ten"] == 0]
    if off:
        tips.append(f"舵机 {off} 的 torque_enable=0（力矩没打开）：位置会读、但推不动，"
                    "任何电流判据在这几路上都无效。上电后先发一次 absall 或 all 1 把它打开。")
    bad = [i for i, r in recs.items() if r["volt"] is None or r["temp"] is None or r["cur"] is None]
    if bad:
        tips.append(f"舵机 {bad} 有读数失败（-1）：能 ping 通但寄存器读不出，多为接线接触不良或供电瞬间跌落。")
    if resets:
        tips.append(f"自检过程中板子复位了 {resets} 次：典型的欠压复位，主板和舵机最好分开供电并共地。")
    return missing, tips


def run_once(p):
    found, finished = scan(p)
    if not finished:
        print("⚠ 没等到 scan done，固件可能卡住或复位了")
    print(f"\n在线 {len(found)}/7：{found}")
    recs = {}
    for i in EXPECTED:
        name = f"{i} {NAMES[i]:13s}"
        if i not in found:
            print(f"  ✗ {name} 不在线")
            continue
        r = read_win(p, i)
        recs[i] = r
        v = "?" if r["volt"] is None else f"{r['volt']:.1f} V"
        tp = "?" if r["temp"] is None else f"{r['temp']:3d} °C"
        cu = "?" if r["cur"] is None else f"{r['cur']:4d}"
        po = "?" if r["pos"] is None else f"{r['pos']:5d}"
        print(f"  ✓ {name} 电压 {v:>7s}  温度 {tp}  电流 {cu}  位置 {po}")
    missing, tips = diagnose(found, recs, p.resets)
    if p.protect:
        tips.append(f"收到堵转保护消息：ID {sorted(p.protect)}")
    print("\n诊断：" + ("7 个舵机全部在线，可以继续测试。" if not missing and not tips else ""))
    for t in tips:
        print("  · " + t)
    return not missing


def watch(p, period=2.0):
    print("监视模式：每次结果变化时打印。现在逐个晃动/按压接头，Ctrl+C 退出。")
    last = None
    try:
        while True:
            found, _ = scan(p)
            if found != last:
                stamp = time.strftime("%H:%M:%S")
                lost = sorted(set(last or []) - set(found))
                back = sorted(set(found) - set(last or [])) if last is not None else []
                extra = (f"  掉线 {lost}" if lost else "") + (f"  恢复 {back}" if back else "")
                print(f"[{stamp}] 在线 {len(found)}/7 {found}{extra}"
                      f"{'  ⚠ 板子复位过' if p.resets else ''}")
                last = found
            time.sleep(period)
    except KeyboardInterrupt:
        print("\n退出监视")
    return last is not None and len(last) == 7


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM10")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--watch", action="store_true")
    a = ap.parse_args()
    try:
        p = Port(a.port, a.baud)
    except Exception as e:
        sys.exit(f"打不开串口 {a.port}：{e}")
    try:
        ok = watch(p) if a.watch else run_once(p)
    finally:
        p.close()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
