# rua_thermal.py — 温度归一化采样：同一深度、不同温度下的空载电流
#
# 用途：把 I0(T) 拟合出来，阈值才能做成温度归一化。
# 做法：隔一段时间测一次同一档（默认 0.30），温度会随停手自然下降，
#       每测一次记录 (温度, 电流, 位置, 误差)，存 CSV。
#
# 用法：
#   py -3.12 rua_thermal.py --joint index --depth 0.30 --interval 45 --samples 10
#   可选 --cool 0 表示不等待，连续采；--settle 5 为每次停留秒数
#
# 注意：每次采样都会让温度回升一点，所以采样间隔要大于单次动作时间。

import os
import csv
import time
import argparse
import statistics as st

from hand_hal import SerialHand, NAME2ID


def tag():
    return time.strftime("%Y%m%d_%H%M%S")


def sample(hand, sid, start, target, settle):
    hand._send({sid: start})
    time.sleep(1.2)
    hand._send({sid: target})
    time.sleep(settle)
    rs = []
    for _ in range(3):
        r = hand._read_win(sid, timeout=0.4)
        if r and r.get("cur") is not None and r["cur"] != -1:
            rs.append(r)
        time.sleep(0.4)
    if not rs:
        return None
    pos = st.median([r["pos"] for r in rs])
    cur = st.median([abs(r["cur"]) for r in rs])
    temp = st.median([r["temp"] for r in rs if r.get("temp") is not None] or [None])
    return {"pos": pos, "cur": cur, "temp": temp, "err": target - pos}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM10")
    ap.add_argument("--joint", default="index")
    ap.add_argument("--torque", type=int, default=400)
    ap.add_argument("--depth", type=float, default=0.30)
    ap.add_argument("--interval", type=float, default=45.0, help="两次采样间隔（秒）")
    ap.add_argument("--samples", type=int, default=10)
    ap.add_argument("--settle", type=float, default=5.0)
    ap.add_argument("--out", default=None)
    a = ap.parse_args()

    hand = SerialHand(a.port, torque=a.torque, verbose=False)
    sid = NAME2ID[a.joint]
    start, end = hand.cal[sid]
    target = int(round(start + (end - start) * a.depth))
    print(f"{a.joint} depth {a.depth} → 目标 {target}，间隔 {a.interval}s × {a.samples} 次\n")

    os.makedirs("runs", exist_ok=True)
    path = a.out or f"runs/rua_thermal_{a.joint}_{tag()}.csv"
    rows = []
    t_start = time.time()
    try:
        with open(path, "w", newline="", encoding="utf-8-sig") as f:
            w = csv.DictWriter(f, fieldnames=["joint", "torque", "depth", "i", "temp", "cur", "pos", "err", "t"])
            w.writeheader()
            f.flush()
            for i in range(a.samples):
                r = sample(hand, sid, start, target, a.settle)
                el = time.time() - t_start
                if r is None:
                    print(f"  #{i} [{el:5.0f}s] 无有效读数")
                else:
                    rec = {"joint": a.joint, "torque": a.torque, "depth": a.depth,
                           "i": i, "t": round(el, 1), **r}
                    rows.append(rec)
                    w.writerow(rec)
                    f.flush()          # 每行落盘，中途 Ctrl-C 也不丢数据
                    print(f"  #{i} [{el:5.0f}s] 温度 {r['temp']:>4.0f} °C  电流 {r['cur']:>5.0f}  "
                          f"位置 {r['pos']:>5.0f}  误差 {r['err']:+5.0f}")
                if i < a.samples - 1:
                    time.sleep(a.interval)
    except KeyboardInterrupt:
        print("\n中断（已采数据仍会保存）")
    finally:
        try:
            hand._send({sid: start})
            time.sleep(1.0)
        except Exception:
            pass
        hand.close()

    if not rows:
        raise SystemExit("没有数据")
    print(f"\nCSV {path}（{len(rows)} 行）")

    # 简单线性拟合 cur = k * temp + b
    ts = [r["temp"] for r in rows if r["temp"] is not None]
    cs = [r["cur"] for r in rows if r["temp"] is not None]
    if len(ts) >= 3 and len(set(ts)) >= 2:
        mt, mc = st.mean(ts), st.mean(cs)
        k = sum((t - mt) * (c - mc) for t, c in zip(ts, cs)) / sum((t - mt) ** 2 for t in ts)
        b = mc - k * mt
        print(f"线性拟合: I0 ≈ {k:.2f} × T + {b:.1f}  （温度每升 1 °C，电流变化 {k:+.2f}）")
        if mc:
            print(f"相对斜率: {k / mc * 100:+.2f} %/°C")


if __name__ == "__main__":
    main()
