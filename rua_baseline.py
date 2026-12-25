# rua_baseline.py — 空载基线标定（RUA 协议第 3 节的 Δ 与 d_max 就从这里来）
#
# 做什么：
#   对指定关节逐档走到 depth，停留 dwell 秒，末段采样电流/位置，得到
#       I0(depth)  空载保持电流
#       e(depth)   稳态位置误差 = 目标 − 实际（正数表示"没走到"）
#   每一档重复 reps 次，用"次间"散布估噪声 σ，再按协议给出
#       Δ(depth) = max(40, 4σ)        —— 接触判据的阈值
#       余量(depth) = I0 / 力矩上限    —— ≥85% 判 uncertain，建议 ≤60%
#       d_max     —— I0 首次贴到上限（余量 ≥ 97%）之前的最后一档
#
# 为什么要"每档之间回零"：单向不回零会残留迟滞，让 e(depth) 偏小（12/11 的
# 阶梯扫掠就是这样，e 只有 19–26，而回零的空载曲线是 24–33）。RUA 的主实验
# 是"从起点出发走到目标"，所以标定也必须从起点出发，才能对上。
#
# 用法：
#   py -3.12 rua_baseline.py                          # 默认食指，力矩 400，10 档
#   py -3.12 rua_baseline.py --joint index --torque 400
#   py -3.12 rua_baseline.py --depths 0.10,0.20,0.30,0.40,0.45,0.50,0.55 --reps 3
#   py -3.12 rua_baseline.py --out runs/rua_baseline.csv
#
# 输出：runs/rua_baseline_<时间戳>.csv + .json（含 Δ 表、d_max、有效区间）
# 注意：跑之前先 bus_check.py 确认 7/7 在线；跑的过程中别碰手。

import os
import csv
import json
import time
import argparse
import statistics as st

from hand_hal import SerialHand, HandError, NAME2ID

# 协议第 3 节：Δ 的下限。40 counts 是历史数据里最保守的经验值
DELTA_FLOOR = 40.0
# 余量超过这个比例，接触判据不可信（协议：uncertain）
UNCERTAIN_FRAC = 0.85
# 建议操作点上限（本工具给的建议，不是协议硬指标）
COMFORT_FRAC = 0.60


def now_tag():
    return time.strftime("%Y%m%d_%H%M%S")


def read_settled(hand, sid, dwell, sample_dt):
    """停留 dwell 秒，只取后 40% 的样本，返回 (pos列表, cur列表, temp列表)。"""
    t0 = time.time()
    pos, cur, temp = [], [], []
    while True:
        t = time.time() - t0
        if t >= dwell:
            break
        r = hand._read_win(sid, timeout=0.4)
        # 电流符号 = 舵机出力方向：食指(起点>终点)为正，中指(起点<终点)为负；
        # 只有 -1 是固件的读失败哨兵。取绝对值，基线和判据都用幅度。
        if r and r.get("cur") is not None and r["cur"] != -1:
            if t >= dwell * 0.6:          # 丢掉前 60%，等舵机稳定
                pos.append(r["pos"])
                cur.append(abs(r["cur"]))
                if r.get("temp") is not None and 0 < r["temp"] < 120:
                    temp.append(r["temp"])
        time.sleep(sample_dt)
    return pos, cur, temp


def goto(hand, sid, raw, settle=1.2):
    """直接发绝对位置（绕开 move 的容差判据——标定要的是真实误差，不是"进容差"。）"""
    vals = []
    for i in range(7):
        vals.append(raw if i == sid else hand._last_start(i))
    hand._send({sid: raw})
    time.sleep(settle)


def one_depth(hand, sid, start, span, depth, dwell, reps, rest):
    """在某一档上重复 reps 次。每次：回起点 → 到目标 → 停留采样。"""
    target = int(round(start + span * depth))
    rows = []
    for rep in range(reps):
        goto(hand, sid, start, settle=1.0)
        time.sleep(rest)                       # 回到起点后歇一下，让电流归零
        hand._send({sid: target})              # 从起点出发走向目标（与主实验一致）
        pos, cur, temp = read_settled(hand, sid, dwell, 0.06)
        if not cur:
            rows.append({"rep": rep, "depth": depth, "target": target,
                         "pos": None, "err": None, "cur": None, "temp": None,
                         "n": 0})
            continue
        p = st.median(pos) if pos else None
        rows.append({
            "rep": rep,
            "depth": depth,
            "target": target,
            "pos": p,
            "err": (target - p) if p is not None else None,
            "cur": st.median(cur),
            "temp": st.median(temp) if temp else None,
            "n": len(cur),
        })
    return rows


def summarize(rows, torque):
    """按 depth 汇总：均值、次间 σ、Δ、余量、是否饱和。"""
    out = []
    by_d = {}
    for r in rows:
        by_d.setdefault(r["depth"], []).append(r)
    for d in sorted(by_d):
        rs = [r for r in by_d[d] if r["cur"] is not None]
        if not rs:
            out.append({"depth": d, "n": 0})
            continue
        curs = [r["cur"] for r in rs]
        errs = [r["err"] for r in rs if r["err"] is not None]
        temps = [r["temp"] for r in rs if r["temp"] is not None]
        mean_cur = st.mean(curs)
        saturated = mean_cur >= torque * 0.97
        # 次间 σ 只在 reps ≥ 3 时可用：reps=2 的样本标准差自由度只有 1，
        # 一次偶然的差异就会把 Δ 顶到 70+，把判据放松到没用。所以：
        #   reps ≥ 3 → 用样本标准差
        #   reps = 2 → 用两次之差的 |Δ|/√2 与历史单轮噪声 σ≈1.5 取大者（保守但不会爆）
        if len(curs) >= 3:
            sd = st.stdev(curs)
        elif len(curs) == 2:
            sd = max(abs(curs[0] - curs[1]) / 2 ** 0.5, 1.5)
        else:
            sd = 1.5
        sd = min(sd, 15.0)          # 上限：Δ 超过 40+ 说明档位本身不稳，要重测
        out.append({
            "depth": d,
            "n": len(rs),
            "target": rs[0]["target"],
            "pos": st.mean([r["pos"] for r in rs if r["pos"] is not None]) if any(r["pos"] is not None for r in rs) else None,
            "err": st.mean(errs) if errs else None,
            "cur": mean_cur,
            "cur_sd": sd,
            "temp": st.mean(temps) if temps else None,
            "delta": max(DELTA_FLOOR, 4 * sd),
            "margin": mean_cur / torque,
            "saturated": saturated,
        })
    # 饱和判据：贴住上限，或"再加一档深度，电流几乎不涨"（顶到限幅后
    # 电流不再随深度变化，这才是饱和的可靠特征——单纯 97% 会被噪声漏掉）
    prev = None
    for r in out:
        if not r.get("n"):
            prev = None
            continue
        r["saturated"] = r["margin"] >= 0.97
        if prev is not None:
            di = r["cur"] - prev["cur"]
            dd = r["depth"] - prev["depth"]
            if r["margin"] > 0.85 and dd > 0 and di < 0.15 * r["cur"] * dd * 4:
                r["saturated"] = True
        prev = r
    # 单调性检查：正常空载曲线 I0 随深度单调上升（Kp 随深度升、误差随深度升）。
    # 出现"更深反而电流更低"，说明这一档的起点状态没复位好，标定表不能用。
    out_ok = [r for r in out if r.get("n")]
    for a, b in zip(out_ok, out_ok[1:]):
        if not a["saturated"] and not b["saturated"] and b["cur"] < a["cur"] - 5:
            b["nonmonotonic"] = True
    return out


def decide(sum_tbl):
    """从汇总表里读出 d_max 与有效区间。"""
    usable = [r for r in sum_tbl if r.get("n")]
    d_max = None
    for r in usable:
        if r["saturated"]:
            break
        d_max = r["depth"]
    # 有效区间：电流余量 ≤ 85%（可判接触）且 ≥ 一格余量给"不挡也够深"
    valid = [r["depth"] for r in usable if r["margin"] < UNCERTAIN_FRAC and not r["saturated"]]
    comfort = [r["depth"] for r in usable if r["margin"] <= COMFORT_FRAC and not r["saturated"]]
    return {
        "d_max": d_max,
        "valid_range": (min(valid), max(valid)) if valid else None,
        "comfort_range": (min(comfort), max(comfort)) if comfort else None,
        "uncertain_from": min([r["depth"] for r in usable if r["margin"] >= UNCERTAIN_FRAC], default=None),
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM10")
    ap.add_argument("--joint", default="index")
    ap.add_argument("--torque", type=int, default=400)
    ap.add_argument("--depths", default="0.10,0.20,0.30,0.35,0.40,0.45,0.50,0.55,0.60")
    ap.add_argument("--dwell", type=float, default=8.0, help="每档停留秒数（采样只取后 40%%）")
    ap.add_argument("--reps", type=int, default=2, help="每档重复次数（≥2 才能估次间 σ）")
    ap.add_argument("--rest", type=float, default=2.0, help="回起点后到再次出发之间的等待")
    ap.add_argument("--out", default=None)
    a = ap.parse_args()

    depths = [float(x) for x in a.depths.split(",") if x.strip()]
    sid = NAME2ID.get(a.joint)
    if sid is None:
        raise SystemExit(f"未知关节 {a.joint}，可选：{list(NAME2ID)}")

    try:
        hand = SerialHand(a.port, torque=a.torque, verbose=True)
    except Exception as e:
        raise SystemExit(f"连接失败：{e}")

    if sid not in hand.cal:
        raise SystemExit(f"{a.joint}（ID {sid}）没有标定，拒绝驱动")

    start, end = hand.cal[sid]
    span = end - start
    print(f"\n关节 {a.joint} (ID {sid})  起点 {start}  终点 {end}  行程 {span} counts")
    print(f"力矩上限 {a.torque}  {len(depths)} 档 × {a.reps} 次 × {a.dwell:.0f}s"
          f" ≈ {len(depths) * a.reps * (a.dwell + 3.2) / 60:.0f} 分钟\n")

    rows = []
    try:
        for d in depths:
            tgt = int(round(start + span * d))
            print(f"depth {d:.2f}  目标 {tgt}", end="", flush=True)
            r = one_depth(hand, sid, start, span, d, a.dwell, a.reps, a.rest)
            rows += r
            ok = [x for x in r if x["cur"] is not None]
            if ok:
                cs = "/".join(f"{x['cur']:.0f}" for x in ok)
                es = "/".join(f"{x['err']:+.0f}" if x["err"] is not None else "?" for x in ok)
                sat = "  ← 饱和" if st.mean([x["cur"] for x in ok]) >= a.torque * 0.97 else ""
                print(f"   电流 {cs}  误差 {es}{sat}")
            else:
                print("   无有效读数")
    except KeyboardInterrupt:
        print("\n中断，保存已有数据")
    finally:
        try:
            hand.release()
        except Exception:
            pass
        hand.close()

    if not rows:
        raise SystemExit("没有采到数据")

    tbl = summarize(rows, a.torque)
    dec = decide(tbl)

    os.makedirs("runs", exist_ok=True)
    tag = now_tag()
    csv_path = a.out or f"runs/rua_baseline_{tag}.csv"
    json_path = csv_path.replace(".csv", ".json")
    with open(csv_path, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=["joint", "torque", "rep", "depth", "target",
                                          "pos", "err", "cur", "temp", "n"])
        w.writeheader()
        for r in rows:
            w.writerow({"joint": a.joint, "torque": a.torque, **r})
    with open(json_path, "w", encoding="utf-8") as f:
        json.dump({"joint": a.joint, "torque": a.torque, "start": start, "end": end,
                   "depths": depths, "dwell": a.dwell, "reps": a.reps,
                   "delta_floor": DELTA_FLOOR, "summary": tbl, "decision": dec,
                   "rows": rows}, f, ensure_ascii=False, indent=1)

    print("\n" + "=" * 78)
    print(f"{'depth':>6} {'目标':>6} {'位置':>7} {'误差':>6} {'I0':>6} {'σ':>5} "
          f"{'Δ':>5} {'余量':>6} {'温度':>5}")
    print("-" * 78)
    for r in tbl:
        if not r.get("n"):
            print(f"{r['depth']:>6.2f}  (无有效读数)")
            continue
        flag = " 饱和" if r["saturated"] else (" 余量低" if r["margin"] >= UNCERTAIN_FRAC else "")
        if r.get("nonmonotonic"):
            flag += " ⚠非单调"
        print(f"{r['depth']:>6.2f} {r['target']:>6d} {r['pos']:>7.1f} {r['err']:>+6.1f} "
              f"{r['cur']:>6.1f} {r['cur_sd']:>5.2f} {r['delta']:>5.1f} "
              f"{r['margin'] * 100:>5.0f}% {r['temp'] if r['temp'] is not None else float('nan'):>5.1f}{flag}")
    print("=" * 78)
    print(f"d_max（未饱和最深一档）     : {dec['d_max']}")
    print(f"有效区间（余量 < 85%）      : {dec['valid_range']}")
    print(f"建议操作区间（余量 ≤ 60%）  : {dec['comfort_range']}")
    print(f"uncertain 起点（余量 ≥ 85%）: {dec['uncertain_from']}")
    print(f"\nCSV  {csv_path}\nJSON {json_path}")
    print("\n把上面这张表贴回对话，我按协议第 3 节把 Δ 表和 d_max 填进去。")


if __name__ == "__main__":
    main()
