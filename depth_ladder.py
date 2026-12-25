# depth_ladder.py — 深度阶梯：一档一档闭合，看手指到底能弯到哪
#
# 为什么需要这个
#   creep_test 只测一个深度，无法回答"这个深度到底是不是全弯"。
#   本脚本从 0 开始逐档加深，每档停 dwell 秒，打印：
#     · 目标位置 / 实际到位位置 / 差值（差值突然变大 = 拉不动了）
#     · 稳态电流（接近力矩上限 = 被钳位）
#     · 相对上一档实际多走了多少 counts（突然变小 = 顶住了）
#   你在每一档拍一张照片，照片 + 这三列数字就能判定：
#     · 差值稳定小、电流有余量、位移均匀  → 还在自由行程内
#     · 差值突然变大、电流顶到上限        → 力矩不够，加 --torque
#     · 位移突然接近 0、但电流没顶满      → 真到机械极限（或腱绳打滑）
#
# 用法
#   python depth_ladder.py                       # 默认 0~0.5，每档 4 秒
#   python depth_ladder.py --torque 400          # 用固件默认力矩，能弯更深
#   python depth_ladder.py --depths 0,0.15,0.3,0.35,0.4 --dwell 6
#
# 注意
#   · 每档之间会先回到 0，保证每次都是同一方向逼近，不会因为回差影响判读
#   · 不要用手去掰，全程只靠舵机

import argparse
import statistics
import sys
import time

from hand_hal import JOINTS, NAME2ID, SerialHand, HandError

SERIAL_PORT = "COM10"


def line(t=""):
    print(t, flush=True)


def cur_mag(c):
    if c is None:
        return None
    c = int(c)
    if c >= 0x8000:
        return c & 0x7FFF
    return abs(c)


def sample(hand, i, n=6, dt=0.06):
    """采 n 个点，返回位置/电流/温度的中位数。"""
    ps, cs, ts = [], [], []
    for _ in range(n):
        r = hand._read_win(i)
        if r:
            if r.get("pos") is not None:
                ps.append(r["pos"])
            c = cur_mag(r.get("cur"))
            if c is not None:
                cs.append(c)
            if r.get("temp") is not None:
                ts.append(r["temp"])
        time.sleep(dt)
    return {
        "pos": statistics.median(ps) if ps else None,
        "cur": statistics.median(cs) if cs else None,
        "temp": statistics.median(ts) if ts else None,
    }


def main():
    ap = argparse.ArgumentParser(description="深度阶梯：看手指能弯到哪")
    ap.add_argument("--port", default=SERIAL_PORT)
    ap.add_argument("--joint", default="index", choices=JOINTS)
    ap.add_argument("--depths", default="0,0.1,0.15,0.2,0.25,0.3,0.35,0.4,0.45,0.5",
                    help="逗号分隔的深度列表")
    ap.add_argument("--dwell", type=float, default=4.0, help="每档停留秒数（拍照用）")
    ap.add_argument("--back", action="store_true",
                    help="跑完升程后原路降回，测腱绳迟滞（升/降曲线不重合的量）")
    ap.add_argument("--torque", type=int, default=400,
                    help="力矩上限（固件默认 400；上一轮 creep 用的 300）")
    a = ap.parse_args()

    depths = []
    for s in a.depths.split(","):
        s = s.strip()
        if s:
            depths.append(max(0.0, min(0.95, float(s))))

    try:
        hand = SerialHand(a.port, torque=a.torque)
    except HandError as e:
        sys.exit(f"连接失败：{e}")
    except Exception as e:
        sys.exit(f"打不开串口 {a.port}：{e}")

    i = NAME2ID[a.joint]
    if i not in hand.cal:
        hand.close()
        sys.exit(f"{a.joint} 未标定")
    s0, e0 = hand.cal[i]

    line(f"\n=== 深度阶梯：{a.joint} ===")
    line(f"  标定行程 {s0} → {e0}（{abs(e0 - s0)} counts = "
         f"{abs(e0 - s0) / 11.38:.0f}° 舵机转角）")
    line(f"  力矩上限 {a.torque}，每档停 {a.dwell:.0f} s")
    seq = [(d, "升") for d in depths]
    if a.back:
        seq += [(d, "降") for d in reversed(depths[:-1])]
        line(f"  共 {len(seq)} 档（含回程），单向扫掠，中途不回零")
        line("  升程和回程的差 = 腱绳迟滞，这是论文里的另一张图")
    else:
        line(f"  共 {len(seq)} 档，单向扫掠，中途不回零")
    line("  每档请拍一张照片，文件名记下深度和方向。")
    line("")
    line("  按 Ctrl+C 可随时中止（会打印已有结果）")
    input("  回车开始...")

    rows = []
    prev_pos = None
    prev_dir = None
    try:
        # 只在开头归零一次。之后单调扫掠，中途不回零——否则测不出迟滞
        hand.move({a.joint: 0.0})
        time.sleep(1.0)
        for d, dirn in seq:
            goal = int(round(s0 + (e0 - s0) * d))
            hand._send({i: goal})
            time.sleep(a.dwell)

            st = sample(hand, i)
            if st["pos"] is None:
                line(f"  {d:.2f}  读取失败，跳过")
                continue

            err = goal - st["pos"]
            # 换方向的那一档不参与"本档位移"比较
            step = (abs(st["pos"] - prev_pos)
                    if (prev_pos is not None and dirn == prev_dir) else None)
            rows.append({"d": d, "goal": goal, "pos": st["pos"], "err": err,
                         "cur": st["cur"], "temp": st["temp"], "step": step,
                         "dir": dirn})
            prev_pos = st["pos"]
            prev_dir = dirn

            steptxt = f"{step:>6.0f}" if step is not None else "     —"
            line(f"  {dirn} {d:.2f}  目标 {goal:>6}  实际 {st['pos']:>6}  "
                 f"差 {err:>5.0f}  电流 {st['cur']:>5.0f}  本档位移 {steptxt}")
            line(f"        ↑ 拍照：depth_{dirn}_{d:.2f}.jpg")
    except KeyboardInterrupt:
        line("\n  中止，打印已有结果")

    try:
        hand.move({a.joint: 0.0})
    except Exception:
        pass
    hand.close()

    if not rows:
        sys.exit("\n没有有效数据")

    # ---------- 判读 ----------
    line("\n=== 判读 ===")
    line(f"  {'向':>2}{'depth':>7}{'目标':>8}{'实际':>8}{'差值':>7}{'电流':>7}"
         f"{'本档位移':>10}{'状态':>12}")
    line("  " + "-" * 62)

    base_err = min(abs(r["err"]) for r in rows)
    sat = a.torque * 0.93
    for r in rows:
        st = "自由"
        if r["cur"] is not None and r["cur"] >= sat:
            st = "力矩钳位"
        elif r["step"] is not None and r["step"] < 20:
            st = "顶住了"
        elif abs(r["err"]) > base_err + 60:
            st = "跟不上"
        steptxt = f"{r['step']:>10.0f}" if r["step"] is not None else "         —"
        line(f"  {r['dir']:>2}{r['d']:>7.2f}{r['goal']:>8}{r['pos']:>8.0f}"
             f"{r['err']:>7.0f}{r['cur']:>7.0f}{steptxt}{st:>12}")

    # ---------- 迟滞 ----------
    if a.back:
        up = {round(r["d"], 3): r for r in rows if r["dir"] == "升"}
        dn = {round(r["d"], 3): r for r in rows if r["dir"] == "降"}
        common = sorted(set(up) & set(dn))
        if common:
            line("\n=== 迟滞（升程 − 降程）===")
            line(f"  {'depth':>7}{'升·位置':>9}{'降·位置':>9}{'位置差':>8}"
                 f"{'升·电流':>9}{'降·电流':>9}{'电流差':>8}")
            for d in common:
                u, v = up[d], dn[d]
                dp = v["pos"] - u["pos"]
                dc = ((v["cur"] or 0) - (u["cur"] or 0))
                line(f"  {d:>7.2f}{u['pos']:>9.0f}{v['pos']:>9.0f}{dp:>+8.0f}"
                     f"{u['cur']:>9.0f}{v['cur']:>9.0f}{dc:>+8.0f}")
            dps = [abs(dn[d]["pos"] - up[d]["pos"]) for d in common]
            line(f"  最大位置迟滞 {max(dps):.0f} counts"
                 f"（{max(dps) / 11.38:.1f}° 舵机转角）")
            line("  位置差 = 回程时手指没回到原处，是腱绳弹性+摩擦的直接证据。")
            line("  这个量直接决定开环位置控制能有多准，也是「为什么需要闭环」的论据。")

    up_rows = [r for r in rows if r["dir"] == "升"] or rows
    free = [r for r in up_rows
            if (r["cur"] is None or r["cur"] < sat)
            and (r["step"] is None or r["step"] >= 20)
            and abs(r["err"]) <= base_err + 60]
    if free:
        best = free[-1]
        line(f"\n  力矩 {a.torque} 下的可用最深档：depth {best['d']:.2f}"
              f"（实际到位 {best['pos']:.0f}，电流 {best['cur']:.0f}）")
        if best is not up_rows[-1]:
            nxt = up_rows[up_rows.index(best) + 1]
            why = []
            if nxt["cur"] is not None and nxt["cur"] >= sat:
                why.append(f"电流 {nxt['cur']:.0f} 顶到上限")
            if nxt["step"] is not None and nxt["step"] < 20:
                why.append("位置基本不动了")
            if abs(nxt["err"]) > base_err + 60:
                why.append(f"差值跳到 {nxt['err']:.0f}")
            line(f"  再往深（{nxt['d']:.2f}）就失效了：" + "；".join(why))
            if nxt["cur"] is not None and nxt["cur"] >= sat:
                line("  ⇒ 这是力矩不够，不是机械到顶。提高 --torque 还能再弯深一点。")
            else:
                line("  ⇒ 电流还有余量却弯不动，说明真到机械极限了（或腱绳打滑）。")
    else:
        line("  所有档位都不在自由区间，检查标定和装配")

    line("\n  把照片和这张表对照：")
    line("    表格说「自由」而照片里手指已明显弯曲 → 该档就是可用的工作姿态")
    line("    表格说「力矩钳位」而照片里手指还是伸直的 → 力矩不足，加 --torque 重跑")
    print()


if __name__ == "__main__":
    main()
