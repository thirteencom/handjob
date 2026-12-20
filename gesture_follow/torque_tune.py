# -*- coding: utf-8 -*-
"""舵机力矩调节 / 自动扫描

交互模式：
    python torque_tune.py
      tor 250        设置力矩
      go 0 3         去 ID0 的 end（1=start, 2=middle, 3=end）
      pos            读全部位置
      list           读标定
      auto           自动扫描：从低到高找"刚好能到位"的最小力矩（默认 ID 0）
      q              退出

自动模式：
    python torque_tune.py --auto 0 1 2 3
"""
import argparse
import time

import serial

PORT = "COM14"
POS_TOL = 60          # 到位判定：与目标差多少 counts 以内
WAIT_MOVE = 2.5       # 每次移动后等待（秒）
RETURN_TORQUE = 400   # 回程用力矩，避免卡住


class Hand:
    def __init__(self, port):
        self.ser = serial.Serial(port, 921600, timeout=0.2)
        time.sleep(1.5)
        self.ser.reset_input_buffer()
        self.saved = {}
        self.list_saved()

    def send(self, text):
        self.ser.write((text + "\n").encode())

    def drain(self, sec=0.4):
        out = []
        t0 = time.time()
        while time.time() - t0 < sec:
            line = self.ser.readline().decode(errors="ignore").strip()
            if line:
                out.append(line)
        return out

    def set_torque(self, value):
        self.send("tor %d" % value)
        return self.drain(0.2)

    def list_saved(self):
        self.send("list")
        time.sleep(0.6)
        for line in self.drain(1.5):
            if line.startswith("ID") and "start=" in line:
                parts = line.replace(":", "").split()
                ident = int(parts[1])
                vals = {}
                for p in parts[2:]:
                    if "=" not in p:
                        continue
                    k, v = p.split("=")
                    vals[k] = int(v)
                self.saved[ident] = vals
        return self.saved

    def pos(self, ident):
        self.send("pos %d" % ident)
        time.sleep(0.35)
        for line in self.drain(0.6):
            if "pos=" in line:
                try:
                    return int(line.split("pos=")[1].split()[0])
                except ValueError:
                    return None
            if "FAILED" in line:
                return None
        return None

    def go(self, ident, slot):
        target = self.saved.get(ident, {}).get({1: "start", 2: "middle", 3: "end"}[slot])
        self.send("go %d %d" % (ident, slot))
        time.sleep(WAIT_MOVE)
        now = self.pos(ident)
        if now is None or target is None:
            return None, target
        return now, target

    def abs_pos(self, ident, target):
        self.send("abs %d %d" % (ident, target))
        time.sleep(WAIT_MOVE)
        return self.pos(ident), target

    def mix_pos(self, ident, u):
        v = self.saved.get(ident, {})
        start, end = v.get("start"), v.get("end")
        if start is None or end is None:
            return None, None
        target = round(start + (end - start) * u)
        self.send("abs %d %d" % (ident, target))
        time.sleep(WAIT_MOVE)
        return self.pos(ident), target

    def close(self):
        self.ser.close()


def auto_scan(hand, ids):
    print("\n力矩    ID    目标    到达    误差   结果")
    for ident in ids:
        found = None
        for torque in range(120, 421, 20):
            hand.set_torque(torque)
            now, target = hand.go(ident, 3)
            if now is None or target is None:
                print("%4d    %d     ?       ?       ?     读取失败" % (torque, ident))
                continue
            err = abs(now - target)
            ok = err <= POS_TOL
            print("%4d    %d     %6d  %6d  %5d   %s" % (
                torque, ident, target, now, err, "OK" if ok else "no"))
            if ok:
                found = torque
                break
        if found is None:
            print("ID %d：到 420 仍未到位，检查机械阻力/腱绳" % ident)
        else:
            print("ID %d：最小可用力矩约 %d" % (ident, found))
        hand.set_torque(RETURN_TORQUE)
        hand.go(ident, 1)


def move_many(hand, ids, slot):
    for ident in ids:
        hand.send("go %d %d" % (ident, slot))
        time.sleep(WAIT_MOVE)
        print("ID %d pos=%s" % (ident, hand.pos(ident)))


def interactive(hand):
    print("\n命令：tor N | close N | open | abs ID POS | mix ID U | go ID SLOT | pos | list | auto [ID...] | q")
    print("  tor N       只设力矩，不动")
    print("  close N     设力矩 N，四指（ID0-3）一起握到 end")
    print("  open        力矩 400，四指回 start")
    print("  abs 0 2200  ID0 直接去 counts=2200")
    print("  mix 0 0.5   ID0 去 start/end 的正中间（0=start, 1=end）")
    while True:
        try:
            line = input("> ").strip()
        except (EOFError, KeyboardInterrupt):
            break
        if not line:
            continue
        parts = line.split()
        cmd = parts[0].lower()
        if cmd == "q":
            break
        elif cmd == "tor" and len(parts) >= 2:
            print(*hand.set_torque(int(parts[1])), sep="\n")
        elif cmd == "close" and len(parts) >= 2:
            print(*hand.set_torque(int(parts[1])), sep="\n")
            move_many(hand, [0, 1, 2, 3], 3)
        elif cmd == "open":
            print(*hand.set_torque(RETURN_TORQUE), sep="\n")
            move_many(hand, [0, 1, 2, 3], 1)
        elif cmd == "go" and len(parts) >= 3:
            now, target = hand.go(int(parts[1]), int(parts[2]))
            print("target=%s now=%s" % (target, now))
        elif cmd == "abs" and len(parts) >= 3:
            now, target = hand.abs_pos(int(parts[1]), int(parts[2]))
            print("target=%s now=%s" % (target, now))
        elif cmd == "mix" and len(parts) >= 3:
            now, target = hand.mix_pos(int(parts[1]), float(parts[2]))
            print("target=%s now=%s" % (target, now))
        elif cmd == "pos":
            for ident in sorted(hand.saved):
                print("ID %d pos=%s" % (ident, hand.pos(ident)))
        elif cmd == "list":
            hand.list_saved()
            for ident in sorted(hand.saved):
                print(ident, hand.saved[ident])
        elif cmd == "auto":
            ids = [int(x) for x in parts[1:]] or [0]
            auto_scan(hand, ids)
        else:
            print("未知命令")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=PORT)
    ap.add_argument("--auto", type=int, nargs="*", help="自动扫描这些 ID，例如 --auto 0 1 2 3")
    args = ap.parse_args()

    hand = Hand(args.port)
    print("已读取标定:")
    for ident in sorted(hand.saved):
        print("  ID %d: %s" % (ident, hand.saved[ident]))
    try:
        if args.auto is not None:
            auto_scan(hand, args.auto or [0])
        else:
            interactive(hand)
    finally:
        hand.close()


if __name__ == "__main__":
    main()
