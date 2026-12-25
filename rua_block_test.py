# rua_block_test.py — 挡块实验（协议 12/17 的"夹具实验"，也是 S2 / S3 场景的预演）
#
# 做什么：
#   在每个挡块位置 L 上，重复"不挡 / 挡住"两组，读稳态电流与位置误差，回答三件事：
#     1. 挡住之后电流是否真的升到 I0(L) + Δ 以上（Δ 来自 rua_baseline.py）
#     2. 挡住时的电流是否饱和（饱和 → 这个深度不能用电流判接触）
#     3. S3 盲区（挡在目标前 40–80 counts）到底能不能被位置判据漏掉
#
# 两种挡法（--mode）：
#   lever    机械限位：在手指前方放挡块，手动调节挡块到"手指停在指定位置"。
#            每次切换挡块位置要停下来调，所以脚本用 --stop-each 提示你。
#   software 软件挡块：把目标钳位到 L，物理上不挡。用来快速验证"电流-误差"关系
#            和 S3 盲区的数值量级，不能替代真挡块（真挡块会引入接触刚度）。
#
# 用法：
#   # 先做软件挡块（不用夹具，5 分钟，确认量级）
#   py -3.12 rua_block_test.py --mode software --stops 0.30,0.35,0.40
#   # 再做真挡块（装好夹具后）
#   py -3.12 rua_block_test.py --mode lever --stops 0.30,0.35,0.40 --reps 5
#
# 判据（脚本自动给出）：
#   检出率 = 挡住组里 (I − I0(L)) > Δ(L) 的比例
#   误报率 = 不挡组里 (I − I0(L)) > Δ(L) 的比例
#   目标：检出率 ≥ 0.9，误报率 ≤ 0.1；达不到就换深度或换判据。

import os
import csv
import json
import time
import argparse
import statistics as st

from hand_hal import SerialHand, NAME2ID


def tag():
    return time.strftime("%Y%m%d_%H%M%S")


def load_baseline(path, joint):
    """读 rua_baseline_*.json，取该关节的 {depth: {cur, delta, margin}}。"""
    d = json.load(open(path, encoding="utf-8"))
    if d.get("joint") != joint:
        print(f"⚠ 基线是 {d.get('joint')} 的，当前测 {joint}")
    return {r["depth"]: r for r in d["summary"] if r.get("n")}


def read_settled(hand, sid, dwell):
    t0 = time.time()
    pos, cur, temp = [], [], []
    while time.time() - t0 < dwell:
        t = time.time() - t0
        r = hand._read_win(sid, timeout=0.4)
        if r and r.get("cur") is not None and r["cur"] != -1 and t >= dwell * 0.5:
            pos.append(r["pos"])
            cur.append(abs(r["cur"]))
            if r.get("temp") is not None and 0 < r["temp"] < 120:
                temp.append(r["temp"])
        time.sleep(0.06)
    return (st.median(pos) if pos else None,
            st.median(cur) if cur else None,
            st.median(temp) if temp else None)


def trial(hand, sid, start, target, dwell):
    hand._send({sid: start})
    time.sleep(1.0)
    hand._send({sid: target})
    p, c, t = read_settled(hand, sid, dwell)
    return {"target": target, "pos": p, "err": (target - p) if p is not None else None,
            "cur": c, "temp": t}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM10")
    ap.add_argument("--joint", default="index")
    ap.add_argument("--torque", type=int, default=400)
    ap.add_argument("--mode", choices=["lever", "software"], default="software")
    ap.add_argument("--stops", default="0.30,0.35,0.40",
                    help="挡块位置，用 depth 表示（手指最多走到这里）")
    ap.add_argument("--reps", type=int, default=4)
    ap.add_argument("--dwell", type=float, default=5.0)
    ap.add_argument("--baseline", default=None, help="rua_baseline_*.json，省略则自动找最新")
    ap.add_argument("--out", default=None)
    a = ap.parse_args()

    bpath = a.baseline
    if bpath is None:
        cands = sorted(f for f in os.listdir("runs") if f.startswith("rua_baseline_") and f.endswith(".json"))
        if not cands:
            raise SystemExit("找不到 rua_baseline_*.json，先跑 rua_baseline.py")
        bpath = os.path.join("runs", cands[-1])
    base = load_baseline(bpath, a.joint)
    print(f"基线：{bpath}（{len(base)} 档）")

    sid = NAME2ID[a.joint]
    stops = [float(x) for x in a.stops.split(",")]
    hand = SerialHand(a.port, torque=a.torque, verbose=True)
    if sid not in hand.cal:
        raise SystemExit(f"{a.joint} 未标定")
    start, end = hand.cal[sid]
    span = end - start

    rows = []
    try:
        for L in stops:
            tgt_L = int(round(start + span * L))
            # 不挡：目标就是 L
            # 挡住：目标比挡块深 stop_extra（要顶上去才有电流），默认 0.06 行程
            deeper = int(round(start + span * min(1.0, L + 0.06)))
            print(f"\n挡块位置 depth {L:.2f}（位置 {tgt_L}）")

            if a.mode == "lever":
                input(f"  把挡块调到手指停在 {tgt_L} 附近，然后回车继续…")
                grp = [("blocked", deeper)] * a.reps + [("free", tgt_L)] * a.reps
            else:
                # 软件挡块：free 组目标 L；blocked 组目标更深，但位置被物理限位挡住 →
                # 软件模式下没有物理限位，所以 blocked 组用"目标更深、实际走不到"不成立。
                # 因此软件模式只测 free 组，blocked 组用 free 组的电流 + Δ 作对照。
                grp = [("free", tgt_L)] * a.reps

            for kind, tgt in grp:
                r = trial(hand, sid, start, tgt, a.dwell)
                r.update({"stop_depth": L, "kind": kind})
                rows.append(r)
                if r["cur"] is not None:
                    print(f"  {kind:7s} 目标 {tgt:5d}  位置 {r['pos']:5.0f}  "
                          f"误差 {r['err']:+5.0f}  电流 {r['cur']:5.0f}  温度 {r['temp']:.0f}")
                else:
                    print(f"  {kind:7s} 目标 {tgt:5d}  无有效读数")
    except KeyboardInterrupt:
        print("\n中断")
    finally:
        try:
            hand.release()
        except Exception:
            pass
        hand.close()

    if not rows:
        raise SystemExit("没有数据")

    # ---- 汇总 ----
    print("\n" + "=" * 74)
    print(f"{'挡块':>6} {'组':>8} {'n':>3} {'误差':>7} {'电流':>7} {'I0':>6} {'Δ':>5} {'ΔI':>6} {'检出':>6}")
    print("-" * 74)
    summary = []
    for L in stops:
        # 取最接近 L 的基线档
        key = min(base, key=lambda d: abs(d - L))
        b = base[key]
        for kind in ("free", "blocked"):
            rs = [r for r in rows if r["stop_depth"] == L and r["kind"] == kind and r["cur"] is not None]
            if not rs:
                continue
            err = st.mean([r["err"] for r in rs if r["err"] is not None])
            cur = st.mean([r["cur"] for r in rs])
            dI = cur - b["cur"]
            hit = sum(1 for r in rs if r["cur"] - b["cur"] > b["delta"])
            rate = hit / len(rs)
            summary.append({"stop_depth": L, "kind": kind, "n": len(rs), "err": err,
                            "cur": cur, "I0": b["cur"], "delta": b["delta"],
                            "dI": dI, "hit_rate": rate})
            print(f"{L:>6.2f} {kind:>8} {len(rs):>3} {err:>+7.1f} {cur:>7.1f} "
                  f"{b['cur']:>6.1f} {b['delta']:>5.1f} {dI:>+6.1f} {rate * 100:>5.0f}%")
    print("=" * 74)

    fr = [s for s in summary if s["kind"] == "free"]
    bl = [s for s in summary if s["kind"] == "blocked"]
    if fr:
        print(f"误报率（不挡却判接触）：{st.mean([s['hit_rate'] for s in fr]) * 100:.0f}%")
    if bl:
        print(f"检出率（挡住判接触）  ：{st.mean([s['hit_rate'] for s in bl]) * 100:.0f}%")
        sat = [s for s in bl if s["I0"] and s["cur"] >= a.torque * 0.97]
        if sat:
            print(f"⚠ 有 {len(sat)} 组挡住时电流饱和（{a.torque}），这些深度不能用电流判接触")

    os.makedirs("runs", exist_ok=True)
    path = a.out or f"runs/rua_block_{a.mode}_{tag()}.csv"
    with open(path, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=["joint", "torque", "mode", "stop_depth", "kind",
                                          "target", "pos", "err", "cur", "temp"])
        w.writeheader()
        for r in rows:
            w.writerow({"joint": a.joint, "torque": a.torque, "mode": a.mode, **r})
    json.dump({"joint": a.joint, "torque": a.torque, "mode": a.mode,
               "baseline": bpath, "summary": summary, "rows": rows},
              open(path.replace(".csv", ".json"), "w", encoding="utf-8"),
              ensure_ascii=False, indent=1)
    print(f"\nCSV {path}")


if __name__ == "__main__":
    main()
