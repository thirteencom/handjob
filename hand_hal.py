# hand_hal.py — 灵巧手硬件抽象层（RUA 工具层的基础）
#
# 只依赖 angle_test 固件已有的只读命令（list / pos / win）和动作命令（absall / tor）。
# 上层（rua_hw_check.py、未来的 RUA 工具层）只跟归一化量打交道：
#   关节角一律 0.0–1.0，0 = 标定起点，1 = 标定终点。
#
# 安全约束（写死，不提供绕过接口）：
#   1. 目标位置钳位到 [min(start,end), max(start,end)]。固件 absall 对越界是取模，
#      超程值会让舵机反向甩一圈（本项目曾因此拉断腱绳）。
#   2. 力矩上限默认 300，可传参但不允许超过 600。
#      RUA 主实验需要 400（协议第 2 节），所以上限放到 600 —— 这仍是硬限，
#      但每次超过 400 时会在 verbose 下打印一行提醒，避免无意中开到高力矩。
#   3. 未标定的关节一律拒绝驱动。
#
# 需要：pip install pyserial

import queue
import re
import threading
import time

import serial

# ---------- 关节定义（索引 = 舵机 ID） ----------
JOINTS = [
    "index",
    "middle",
    "ring",
    "pinky",
    "thumb_flex",
    "thumb_abd",
    "thumb_tendon",
]

JOINT_DESC = {
    "index":        "食指（四指独立驱动）",
    "middle":       "中指",
    "ring":         "无名指",
    "pinky":        "小指",
    "thumb_flex":   "拇指弯曲",
    "thumb_abd":    "拇指外展",
    "thumb_tendon": "拇指肌腱（行程最短，最易过载）",
}

NAME2ID = {n: i for i, n in enumerate(JOINTS)}
ID2NAME = {i: n for i, n in enumerate(JOINTS)}

PROTECT_RE = re.compile(r"\[保护\]\s*ID\s*(\d+)")
POS_OK_RE = re.compile(r"^ID\s+(\d+)\s+pos=(-?\d+)")
POS_ASSUMED_RE = re.compile(r"^ID\s+(\d+):\s*not readable,\s*last commanded position\s+(-?\d+)")
POS_FAIL_RE = re.compile(r"^ID\s+(\d+):\s*position read FAILED")


class HandError(Exception):
    """连接或硬件层错误。"""


class SerialHand:
    def __init__(self, port, baud=921600, torque=300, tol=80, verbose=False):
        if torque > 600:
            raise HandError(f"力矩上限 {torque} 过高，出于保护拒绝（上限 600）")
        self.port = port
        self.torque = torque
        self._torque_sent = None      # 已下发给舵机的力矩值，None 表示尚未下发
        self.tol = tol            # 到位判据（counts），可由上层收紧
        self.verbose = verbose
        if verbose and torque > 400:
            print(f"[hand_hal] 注意：力矩上限 {torque} > 400，堵转时腱绳风险上升")
        # 串口由后台线程独占读取；主线程按谓词取匹配行
        self._ser = serial.Serial(port, baud, timeout=0.05)
        self._q = queue.Queue()
        self._alive = True
        self._guard = threading.Lock()
        self._last = {}          # 最近一次下发的目标：{id: pos}
        self._protect = {}       # {id: 最近一次堵转保护的时间戳}
        self.cal = {}            # {id: (start, end)}

        self._t = threading.Thread(target=self._read_loop, daemon=True)
        self._t.start()
        time.sleep(1.5)
        self._drain()
        self._load_calibration()

    # ---------- 串口 ----------
    def _read_loop(self):
        while self._alive:
            try:
                raw = self._ser.readline()
            except Exception:
                break
            if not raw:
                continue
            line = raw.decode(errors="ignore").strip()
            if not line:
                continue
            m = PROTECT_RE.search(line)
            if m:
                self._protect[int(m.group(1))] = time.time()
            self._q.put(line)

    def _drain(self):
        while True:
            try:
                self._q.get_nowait()
            except queue.Empty:
                return

    def _cmd(self, text):
        with self._guard:
            self._ser.write((text + "\n").encode())
            time.sleep(0.015)

    def _wait(self, pred, timeout):
        t0 = time.time()
        while time.time() - t0 < timeout:
            try:
                line = self._q.get(timeout=0.02)
            except queue.Empty:
                continue
            if pred(line):
                return line
        return None

    # ---------- 标定 ----------
    def _load_calibration(self):
        # 上电瞬间偶尔会丢行（实测 12/22 第一次只读到 5/7，重发 list 就 7/7），所以重试一次
        for attempt in range(2):
            self.cal = {}
            self._drain()
            self._cmd("list")
            t0 = time.time()
            while time.time() - t0 < 3.0 and len(self.cal) < len(JOINTS):
                try:
                    line = self._q.get(timeout=0.1)
                except queue.Empty:
                    continue
                m = re.match(r"ID (\d+) saved: start=(-?\d+) middle=(-?\d+) end=(-?\d+)", line)
                if not m:
                    continue
                i = int(m.group(1))
                if i >= len(JOINTS):
                    continue          # 固件会多打一行 ID 7
                start, end = int(m.group(2)), int(m.group(4))
                # 未标定时固件打印 start=0 end=0，视为无效
                if start == 0 and end == 0:
                    continue
                self.cal[i] = (start, end)
            if len(self.cal) >= len(JOINTS):
                break
        if self.verbose:
            print(f"[hand_hal] 标定读取 {len(self.cal)}/{len(JOINTS)}：{self.cal}")

    def available(self, i):
        return i in self.cal

    # ---------- 状态 ----------
    def _read_pos(self, i, retries=2, timeout=0.25):
        """返回 (raw, assumed)。读失败返回 (None, False)。

        运动中总线较忙，单次读偶发超时很正常，所以这里重试一轮；
        但超时设得短（0.25 s），避免拖慢整体节奏。
        """
        for attempt in range(retries):
            self._cmd(f"pos {i}")
            line = self._wait(
                lambda s: s.startswith(f"ID {i}") and
                ("pos=" in s or "read FAILED" in s or "not readable" in s),
                timeout=timeout,
            )
            if line is not None:
                m = POS_OK_RE.match(line)
                if m:
                    return int(m.group(2)), False
                m = POS_ASSUMED_RE.match(line)
                if m:
                    return int(m.group(2)), True
                # position read FAILED -> 落到重试
            if attempt + 1 < retries:
                time.sleep(0.02)
        return None, False

    def _read_win(self, i, timeout=0.35):
        """用 win 命令一次读回位置+电流+温度。返回 dict 或 None。

        比 pos 慢（要读 6 个寄存器），但能拿到电流，是接触判断的关键量。
        """
        self._drain()
        self._cmd(f"win {i}")
        l1 = self._wait(lambda s: s.startswith(f"ID {i}: pos="), timeout)
        l2 = self._wait(lambda s: "voltage=" in s and "current=" in s, timeout)
        if l2 is None:
            return None
        rec = {"pos": None, "cur": None, "temp": None}
        if l1:
            m = re.search(r"pos=(?:READ FAILED \()?(-?\d+)", l1)
            if m:
                rec["pos"] = int(m.group(1))
        m = re.search(r"temp=(-?\d+)\s*C.*?current=(-?\d+)", l2)
        if m:
            rec["temp"] = int(m.group(1))
            rec["cur"] = int(m.group(2))
        if rec["pos"] is None and rec["cur"] is None:
            return None
        return rec

    def read_all(self, attempts=3):
        """读全部已标定关节，用于诊断。"""
        out = {}
        for i in self.cal:
            raw = assumed = None
            for _ in range(attempts):
                raw, assumed = self._read_pos(i)
                if raw is not None:
                    break
            out[ID2NAME[i]] = {"raw": raw, "assumed": assumed}
        return out

    # ---------- 动作 ----------
    def _clamp(self, i, p):
        lo, hi = self.cal[i]
        lo, hi = min(lo, hi), max(lo, hi)
        return max(lo, min(hi, int(p)))

    def _last_start(self, i):
        """上一次下发的目标位置，没有则用标定起点。"""
        v = self._last.get(i)
        return v if v is not None else self.cal[i][0]

    def _send(self, goals):
        """goals: {id: 绝对位置}。未给出的关节沿用上一次目标。"""
        vals = []
        for i in range(len(JOINTS)):
            want = goals.get(i, self._last.get(i))
            if want is None or i not in self.cal:
                # 未标定且从未下发过的关节，用起点占位（不会产生运动）
                want = self.cal[i][0] if i in self.cal else 0
            vals.append(self._clamp(i, want))
        # 力矩只在变化时下发：频繁动作时每帧少一条命令，降低延迟
        if self._torque_sent != self.torque:
            self._cmd(f"tor {self.torque}")
            self._torque_sent = self.torque
        self._cmd("absall " + ",".join(str(v) for v in vals))
        self._last = {i: vals[i] for i in range(len(JOINTS))}

    def move(self, targets, tol=None, timeout=None, settle=0.05, stall_seconds=1.5):
        """targets: {关节名: 0.0–1.0}。返回 {"joints": {名字: {...}}}。

        stop_reason：reached / stalled / stall_protect / unverified / timeout
        tol：到位判据（counts），None 时用构造时的 self.tol
        stall_seconds：位置持续无变化超过这个时间才判定 stalled
                       （行程短的关节动作本身很快，判据设太小会误报）
        """
        if tol is None:
            tol = self.tol
        goals = {}
        for name, v in targets.items():
            i = NAME2ID.get(name)
            if i is None or i not in self.cal:
                continue
            s, e = self.cal[i]
            v = max(0.0, min(1.0, float(v)))
            goals[i] = int(round(s + (e - s) * v))

        if not goals:
            return {"joints": {}}

        t_start = time.time()
        self._send(goals)

        if timeout is None:
            # 按行程给时间：最长行程 1.5s 打底，外加按 1000 counts/s 估算
            span = max(abs(goals[i] - self._last_start(i)) for i in goals)
            timeout = 3.0 + 6.0 * span / 1000.0

        result = {}
        pending = dict(goals)
        last_seen = {}
        still_since = {}
        deadline = t_start + timeout

        while pending and time.time() < deadline:
            now = time.time()
            for i in list(pending):
                # 固件堵转保护触发
                if self._protect.get(i, 0) > t_start:
                    raw, _ = self._read_pos(i)
                    result[ID2NAME[i]] = {"stop_reason": "stall_protect",
                                          "actual": raw, "target": pending[i]}
                    del pending[i]
                    continue

                raw, assumed = self._read_pos(i)
                if raw is None:
                    result[ID2NAME[i]] = {"stop_reason": "unverified",
                                          "actual": None, "target": pending[i]}
                    del pending[i]
                    continue

                if abs(raw - pending[i]) <= tol:
                    # 刚跨进容差窗口，舵机可能还在微调。等稳定后重新采样，
                    # 否则记录到的"误差"永远贴着 tol，反映不了真实精度。
                    time.sleep(0.30)
                    probe = []
                    for _ in range(3):
                        r2, _ = self._read_pos(i)
                        if r2 is not None:
                            probe.append(r2)
                        time.sleep(0.03)
                    actual = round(sum(probe) / len(probe)) if probe else raw
                    result[ID2NAME[i]] = {"stop_reason": "reached",
                                          "actual": actual, "target": pending[i]}
                    del pending[i]
                    continue

                # 按"多久没动"判断停滞，而不是按采样次数
                if i not in last_seen or abs(raw - last_seen[i]) > 5:
                    last_seen[i] = raw
                    still_since[i] = now
                elif now - still_since.get(i, now) >= stall_seconds:
                    result[ID2NAME[i]] = {"stop_reason": "stalled",
                                          "actual": raw, "target": pending[i]}
                    del pending[i]
                    continue

            if pending:
                time.sleep(settle)

        # 仍未完成的判为 timeout；读不到位置的判 unverified 已在循环内处理
        for i in list(pending):
            result[ID2NAME[i]] = {"stop_reason": "timeout",
                                  "actual": last_seen.get(i), "target": pending[i]}

        for i in goals:                      # 保证每个目标关节都有条目
            result.setdefault(ID2NAME[i], {"stop_reason": "timeout",
                                           "actual": None, "target": goals[i]})
        return {"joints": result}

    def release(self):
        """松开全部（回标定起点，保持姿态松弛）。"""
        self._send({i: self.cal[i][0] for i in self.cal})

    def close(self):
        self._alive = False
        try:
            self._ser.close()
        except Exception:
            pass
