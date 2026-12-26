# rua_tool.py — RUA 工具层（协议第 3 节的 5 种结构化回执）
#
# 这是 agent 唯一能看到的接口。它不返回"成功/失败"，而是返回一份可核对的回执：
#   reached       到位，且电流没超过该深度空载 + Δ
#   contact       电流超过该深度空载 + Δ（碰到东西了）
#   uncertain     该深度空载电流已占力矩上限 85% 以上，余量不足，电流判不了
#   out_of_range  目标深于 d_max，被钳位到 d_max 并如实报告
#   not_executed  电流在静息水平、位置没离开起点、有效样本太少；自动重发 1 次
#
# 设计原则：
#   1. 回执里所有数值都是实测的（pos / err / cur / I0 / Δ），agent 可以自己复核
#   2. 判断不了就说 uncertain，绝不猜。误报"到位"比报 uncertain 代价大得多
#   3. 故障注入（--drop-first）只在调试/场景 S5 时开，默认关闭
#
# 用法（命令行，便于先手工验证）：
#   py -3.12 rua_tool.py --depth 0.30
#   py -3.12 rua_tool.py --depth 0.30 --json        # 给 agent 的原始 JSON
#   py -3.12 rua_tool.py --depth 0.30 --drop-first  # 模拟 S5 指令丢失
#
# 作为模块：
#   from rua_tool import RuaTool
#   t = RuaTool("COM10", torque=400, baseline="runs/rua_baseline_xxx.json")
#   print(t.close_to("index", 0.30))

import os
import json
import time
import glob
import statistics as st

from hand_hal import SerialHand, HandError, NAME2ID, ID2NAME

# 协议第 3 节：uncertain 的电流门槛（占力矩上限比例）
UNCERTAIN_FRAC = 0.85
# 静息电流：手指停在起点时距标定起点还有 6–8 counts，舵机一直输出 35–50 的保持电流，
# 所以"没出力"不是电流≈0，而是电流明显低于任何目标档的空载电流
REST_CUR = 100
# 位置判"还在起点"的容差（实测静息位置距起点 6–8 counts）
POS_AT_START = 20
# 到位判据（旧）：误差 ≤ 这个 counts 视为到位（hand_hal 默认 tol=80，这里更严）
# 只作为"该档没有基线误差"时的兜底
REACHED_TOL = 40
# 到位判据（新）：实测误差与该档空载误差之差 ≤ REACHED_DEV 才算到位。
# 空载误差随深度线性增长（0.30 档 −24、0.60 档 −48），固定容差 40 在 0.65 以上
# 会把正常到位误判成没到位；跟"该档空载误差"比就与深度无关了。
REACHED_DEV = 25


class RuaTool:
    def __init__(self, port="COM10", torque=400, baseline=None, joint="index",
                 verbose=False, drop_first=False, drop_count=None):
        self.joint = joint
        self.sid = NAME2ID[joint]
        self.torque = torque
        self.verbose = verbose
        self.drop_count = int(drop_count) if drop_count is not None else (1 if drop_first else 0)
        self._dropped = 0
        self.hand = SerialHand(port, torque=torque, tol=REACHED_TOL, verbose=verbose)
        if self.sid not in self.hand.cal:
            raise HandError(f"{joint}（ID {self.sid}）未标定")
        self.start, self.end = self.hand.cal[self.sid]
        self.span = self.end - self.start
        self.base = self._load_baseline(baseline)
        self.d_max = max(self.base) if self.base else None

    # ---------- 基线 ----------
    def _load_baseline(self, path):
        if path is None:
            # 自动挑：只认同一根手指的基线（runs/ 里混着食指/中指/无名指的表，
            # 直接取最新一份会拿无名指的 I0 去判食指，已踩过这个坑）
            cands = sorted(glob.glob("runs/rua_baseline_*.json"), reverse=True)
            pick = None
            for p in cands:
                try:
                    d = json.load(open(p, encoding="utf-8-sig"))
                except Exception:
                    continue
                if d.get("joint") == self.joint:
                    pick = p
                    break
            if pick is None:
                print(f"⚠ 没有 {self.joint} 的空载基线：接触判据不可用，"
                      "所有回执只会是 reached / not_executed")
                return {}
            path = pick
        d = json.load(open(path, encoding="utf-8-sig"))
        if d.get("joint") != self.joint:
            raise HandError(f"基线 {path} 是 {d.get('joint')} 的，不能用来判 {self.joint}")
        self.baseline_path = path
        tbl = {}
        for r in d.get("summary", []):
            if r.get("n") and r.get("cur") is not None:
                tbl[r["depth"]] = r
        if self.verbose:
            print(f"[rua_tool] 基线 {path}：{len(tbl)} 档")
        return tbl

    def _base_at(self, depth):
        """取最近的标定档。超出标定范围返回 None（判不了）。"""
        if not self.base:
            return None
        k = min(self.base, key=lambda d: abs(d - depth))
        if abs(k - depth) > 0.06:      # 超过 6% 行程就不外推
            return None
        b = dict(self.base[k])
        # 余量按"这次实际用的力矩上限"重算：基线文件里的 margin 是当时那次力矩下记的，
        # 换成更小的力矩后余量会变小，必须跟着变，否则会误报 reached
        b["margin"] = b["cur"] / float(self.torque)
        return b

    def to_raw(self, depth):
        return int(round(self.start + self.span * depth))

    def to_depth(self, raw):
        return (raw - self.start) / self.span

    # ---------- 采样 ----------
    def _deliver(self, target):
        """下发目标；故障注入时吞掉前 drop_count 次，返回是否真的发出去了。"""
        if self._dropped < self.drop_count:
            self._dropped += 1
            if self.verbose:
                print(f"[rua_tool] 故障注入：丢弃第 {self._dropped} 次目标下发")
            return False
        self.hand._send({self.sid: target})
        return True

    def _sample(self, dwell):
        t0 = time.time()
        pos, cur, temp, n_read = [], [], [], 0
        while time.time() - t0 < dwell:
            t = time.time() - t0
            r = self.hand._read_win(self.sid, timeout=0.4)
            n_read += 1
            # 电流符号 = 舵机出力方向（食指正、中指负），只有 -1 是读失败哨兵；
            # 统一取绝对值，与基线和 Δ 的口径一致
            if r and r.get("cur") is not None and r["cur"] != -1 and t >= dwell * 0.5:
                pos.append(r["pos"])
                cur.append(abs(r["cur"]))
                if r.get("temp") is not None and 0 < r["temp"] < 120:
                    temp.append(r["temp"])
            time.sleep(0.06)
        return {
            "pos": st.median(pos) if pos else None,
            "cur": st.median(cur) if cur else None,
            "temp": st.median(temp) if temp else None,
            "n": len(cur),
            "n_read": n_read,
        }

    # ---------- 核心：走到 depth 并给回执 ----------
    def close_to(self, depth, dwell=4.0, retry=True):
        """返回回执 dict。depth 是 0–1 归一化行程。"""
        req = float(depth)
        # 1) 可达范围
        clipped = False
        if self.d_max is not None and req > self.d_max:
            req = self.d_max
            clipped = True

        target = self.to_raw(req)

        # 2) 故障注入（场景 S5）：--drop-first 丢 1 次（重发后恢复），
        #    --drop-count 2 丢 2 次（重发也丢 → 应返回 not_executed）
        self.hand._send({self.sid: self.start})
        time.sleep(1.0)
        dropped = not self._deliver(target)
        s = self._sample(dwell)

        # 3) 未执行：电流在静息水平，位置没离开起点
        #    注意判据顺序：必须先排除 not_executed，否则"位置=起点、目标也接近起点"的
        #    情况会被误判成 reached（实测假数据里 depth 0.30 配 cur=5 就撞过这个坑）。
        def _no_effort(s):
            return (s["cur"] is not None and s["cur"] < REST_CUR and
                    s["pos"] is not None and abs(s["pos"] - self.start) < POS_AT_START)

        # 用"第一次采样"的结果判未执行：重发之后如果还是没动，说明不是丢包而是硬件问题
        s_first = s
        if retry and _no_effort(s_first):
            if self.verbose:
                print("[rua_tool] 判为未执行，重发一次")
            if not self._deliver(target):
                dropped = True
            s2 = self._sample(dwell)
            if not _no_effort(s2):
                s = s2
            else:
                return self._receipt("not_executed", req, target, s2, dropped,
                                     reason="两次下发后电流仍在静息水平、位置未离开起点")

        if s["cur"] is None or s["pos"] is None:
            return self._receipt("uncertain", req, target, s, dropped,
                                 reason="有效样本不足，读不到电流或位置")

        # 走到这里说明：①第一次采样没出力（已重发并确认恢复），或
        # ②第一次采样有出力。两种情况都不该再判 not_executed，否则会漏报"没执行"。
        # 真正的 not_executed 只在"重发后仍无出力"的分支里返回。

        err = target - s["pos"]
        base = self._base_at(req)

        # 4) out_of_range（钳位过）
        if clipped:
            r = self._receipt("out_of_range", req, target, s, dropped,
                              reason=f"请求深度超出 d_max={self.d_max:.2f}，已钳位执行")
            r["requested"] = float(depth)
            return r

        # 5) uncertain：余量不足，电流判不了
        if base is None:
            return self._receipt("uncertain", req, target, s, dropped,
                                 reason="该深度没有空载基线（超出标定范围），无法判接触")
        if base["margin"] >= UNCERTAIN_FRAC:
            return self._receipt("uncertain", req, target, s, dropped,
                                 reason=f"该深度空载电流已占上限 {base['margin'] * 100:.0f}%"
                                        f"（≥{UNCERTAIN_FRAC * 100:.0f}%），余量不足以区分接触")

        # 6) 先排除两种"数据自相矛盾"的情况，再判 contact / reached
        #    ① 位置到了但电流在静息水平：舵机没出力却停在目标上 —— 腱绳断了、手指
        #       被东西托住、或读数是缓存值。这种情况绝不能报 reached。
        #    ② 位置基本没动但电流不低：不是接触（接触会同时给误差和电流），
        #       更像位置反馈失效或目标没送达。
        d_i = s["cur"] - base["cur"]
        err_ref = base.get("err")
        dev = (err - err_ref) if err_ref is not None else None
        at_target = (abs(dev) <= REACHED_DEV) if dev is not None else (abs(err) <= REACHED_TOL)
        if at_target and s["cur"] < 0.3 * base["cur"]:
            return self._receipt("uncertain", req, target, s, dropped,
                                 reason=f"位置已到目标，但电流仅 {s['cur']:.0f}（静息水平）："
                                        "腱绳可能断裂或手指被外力托住，不能确认到位")
        if abs(err) > 0.5 * abs(target - self.start) and s["cur"] >= 0.3 * base["cur"]:
            return self._receipt("uncertain", req, target, s, dropped,
                                 reason=f"位置几乎没动（误差 {err:+.0f}），但电流 {s['cur']:.0f} "
                                        "不低：疑似位置反馈失效或目标未送达")

        if d_i > base["delta"]:
            return self._receipt("contact", req, target, s, dropped,
                                 reason=f"电流 {s['cur']:.0f} 超过空载 {base['cur']:.0f}"
                                        f"+Δ{base['delta']:.0f}")

        if at_target:
            why = (f"误差 {err:+.0f} 与该档空载误差 {err_ref:+.0f} 相差 {dev:+.0f} ≤ {REACHED_DEV}"
                   if dev is not None else f"误差 {err:+.0f} ≤ {REACHED_TOL}")
            return self._receipt("reached", req, target, s, dropped,
                                 reason=f"{why}，电流未超阈值")

        # 7) 误差大但电流没升 —— 最危险的组合：既没到位，也没有接触证据
        return self._receipt("uncertain", req, target, s, dropped,
                             reason=f"误差 {err:+.0f} 超出容差，但电流未超阈值，"
                                    "可能是腱绳打滑或总线丢包，无法判断原因")

    def _receipt(self, verdict, depth, target, s, dropped, reason):
        base = self._base_at(depth) or {}
        return {
            "receipt": verdict,
            "joint": self.joint,
            "depth": round(depth, 4),
            "target_raw": target,
            "pos_raw": s["pos"],
            "err": (target - s["pos"]) if s["pos"] is not None else None,
            "cur": s["cur"],
            "I0": base.get("cur"),
            "err_free": base.get("err"),
            "delta": base.get("delta"),
            "margin": round(base["margin"], 3) if base.get("margin") is not None else None,
            "temp": s["temp"],
            "n": s["n"],
            "dropped": dropped,
            "reason": reason,
        }

    def close(self):
        try:
            self.hand.release()
        except Exception:
            pass
        self.hand.close()


def main():
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM10")
    ap.add_argument("--joint", default="index")
    ap.add_argument("--torque", type=int, default=400)
    ap.add_argument("--depth", type=float, default=0.30)
    ap.add_argument("--dwell", type=float, default=4.0)
    ap.add_argument("--baseline", default=None)
    ap.add_argument("--drop-first", action="store_true")
    ap.add_argument("--drop-count", type=int, default=None, help="丢多少次目标下发（2 次 → 应返回 not_executed）")
    ap.add_argument("--json", action="store_true", help="只输出 JSON（给 agent 的形态）")
    a = ap.parse_args()

    t = RuaTool(a.port, torque=a.torque, baseline=a.baseline,
                joint=a.joint, verbose=not a.json, drop_first=a.drop_first,
                drop_count=a.drop_count)
    try:
        r = t.close_to(a.depth, dwell=a.dwell)
    finally:
        t.close()

    if a.json:
        print(json.dumps(r, ensure_ascii=False))
    else:
        print(f"\n回执 {r['receipt'].upper()}")
        for k in ("depth", "target_raw", "pos_raw", "err", "err_free", "cur", "I0", "delta", "margin", "temp"):
            print(f"  {k:10s} {r[k]}")
        print(f"  reason     {r['reason']}")


if __name__ == "__main__":
    main()
