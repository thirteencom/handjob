// angle_test.ino — 单舵机定位程序（GPIO4 飞线版）
// 板子选 XIAO ESP32S3，串口监视器 115200。命令请复制粘贴，避免被中文输入法改动。
//
// 第一次使用（断电不丢，只需做一次）：
//   1. 手指放在起点（自然伸直），发  mid 1        把这里设为中位
//   2. 发  zero 1                               把这里记为起点
//   3. 用 move 把手指挪到中间位置，发  save 1 2
//   4. 用 move 把手指挪到终点，发      save 1 3
//
// 日常使用：
//   go 1 1 / go 1 2 / go 1 3   转到起点 / 中间 / 终点
//   again 1                    循环：起点 → 中间 → 终点 → 中间 → 起点，重复进行
//   all 1 / all 2 / all 3   所有舵机一起转到起点 / 中间 / 终点
//   allagain                  所有舵机一起循环运动
//   stopall                   停止一切动作，松开所有舵机
//   stop 1                     停止循环并松开舵机（发任何其他命令也会停止循环）
//
// 微调：
//   move 1          按默认步长正转一步
//   move 1 -3       反转 3 度（正数一个方向，负数另一个方向）
//   move 1 3        正转 3 度
//   step 3          默认步长设为 3 度（1..90，默认 5）
//
// 检查与设置：
//   scan / pos 1 / test 1 / win 1
//   tor 700        电流上限（默认 400）
//   spd 600        转速（默认 1200）
//  setid  1 2      改舵机 ID（总线上只能接这一个舵机）
//
// 接触不良时的处理：ESP32 上那根线接触不好时，主板常常读不到舵机位置。
//   程序会自动重试；仍然读不到时，就用“最近一次下发的目标位置”当作当前位置继续执行，
//   并在输出里标注 (assumed)。所以第一次一定要从 mid 1 开始，这样程序知道当前位置。
//
// 行程：多圈模式，起点（mid 处，读数 2048）向上最多到 8000，向下最多到 -3904
// 注意：舵机断电后会忘记转了几圈，所以断电前先让手指回到起点（go <id> 1 或 all 1）
// ⚠️ 插拔舵机前先断开 6V。

#include <Arduino.h>
#include <HLSCL.h>
#include <Preferences.h>

HLSCL hlscl;
Preferences prefs;

#define SERVO_RX_PIN 2
#define SERVO_TX_PIN 4  // 用 D3（GPIO4）发送

static uint16_t TEST_TORQUE = 400;                     // 电流上限 0..1023
static uint16_t TEST_SPEED = 1200;                     // 转速
static float STEP_DEG = 5.0f;                          // move 不带角度时的默认步长
static const float COUNTS_PER_DEG = 4096.0f / 360.0f;  // ≈11.38
// 行程范围（多圈模式）：mid 之后位置读 2048，从这里向上最多到 8000，向下最多到 -3904，
// 两个方向各约 1.45 圈
static const int32_t WIN_LO = 2048 - 5952;
static const int32_t WIN_HI = 8000;
static const uint32_t CYCLE_WAIT_MS = 1500;  // 循环时每个位置停留时间

// 舵机寄存器地址（HLS3606M）
#define REG_MODE 33  // 0=位置模式 1=恒速模式 2=恒力模式
#define REG_TORQUE_ENABLE 40
#define REG_SERVO_ID 0x05

#define NONE INT32_MIN
static int32_t slotPos[8][3];  // 0=起点 1=中间 2=终点
static int32_t lastTarget[8];  // 最近一次下发给舵机的目标位置
// —— 堵转保护用：torqueOn=扭矩是否开启；stuckMs=持续没转到位的时间
static bool torqueOn[8] = { false };
static bool gentle[8] = { false };  // 该舵机是否已进入低力度保持模式（抓着东西时）
static int GENTLE_TORQUE = 200;     // 低力度保持的电流上限（0..1023），gtor 命令可调
static int32_t lastPosSeen[8] = { 0 };
static uint32_t stuckMs[8] = { 0 };

static const char* SLOT_NAME[3] = { "start", "middle", "end" };

// 循环状态
static bool cycActive = false;
static bool demoActive = false;
static uint8_t cycId = 0;
static int cycStep = 0;
static uint32_t cycNextMs = 0;

static void loadSlots() {
  for (uint8_t id = 0; id < 8; ++id) {
    lastTarget[id] = NONE;
    for (uint8_t s = 0; s < 3; ++s) slotPos[id][s] = NONE;
  }
  prefs.begin("angle", true);
  for (uint8_t id = 0; id < 8; ++id) {
    for (uint8_t s = 0; s < 3; ++s) {
      int v = prefs.getInt(("p" + String(id) + "_" + String(s + 1)).c_str(), NONE);
      if (v != NONE) slotPos[id][s] = v;
    }
  }
  prefs.end();
}

static void writeWindow(uint8_t id) {
  hlscl.unLockEprom(id);
  hlscl.writeWord(id, HLSCL_MIN_ANGLE_LIMIT_L, 0);
  // 最小、最大都写 0 = 不限圈数（多圈模式），和官方固件寻找行程时的做法一致
  hlscl.writeWord(id, HLSCL_MAX_ANGLE_LIMIT_L, 0);
  hlscl.LockEprom(id);
  hlscl.EnableTorque(id, 1);
}

// 读舵机位置。库在读取失败时返回 32769 或 -1，这些不是位置。接触不良时多重试几次。
static bool readPos(uint8_t id, int32_t* out) {
  for (int t = 0; t < 15; ++t) {
    int p = hlscl.ReadPos(id);
    if (p > -32000 && p < 32000) {
      *out = p;
      return true;
    }
    delay(15);
  }
  return false;
}

// 当前位置：能读到就用真实读数；读不到就用最近一次下发的目标位置（assumed=true）
static bool curPos(uint8_t id, int32_t* out, bool* assumed) {
  *assumed = false;
  if (readPos(id, out)) return true;
  if (lastTarget[id] != NONE) {
    *out = lastTarget[id];
    *assumed = true;
    return true;
  }
  return false;
}

static int readRetry(int (HLSCL::*fn)(int), uint8_t id) {
  int v = -1;
  for (int t = 0; t < 3; ++t) {
    v = (hlscl.*fn)(id);
    if (v >= 0) break;
    delay(10);
  }
  return v;
}

// 把舵机送到窗口内的绝对位置（只发送指令，不等待）
static void sendTarget(uint8_t id, int32_t target, uint16_t speed) {
  hlscl.ServoMode(id);  // 确保是位置模式，而不是会一直转的模式
  hlscl.EnableTorque(id, 1);
  hlscl.WritePosEx(id, (s16)target, speed, 20, TEST_TORQUE);
  lastTarget[id] = target;
  torqueOn[id] = true;
  gentle[id] = false;
  stuckMs[id] = 0;
  lastPosSeen[id] = target;
}

// 发送指令，等待转完，回报是否到达
static void goToAndWait(uint8_t id, int32_t target, const char* what) {
  Serial.printf("ID %u: go to %d (%s), torque %u\n", id, target, what, TEST_TORQUE);
  sendTarget(id, target, TEST_SPEED / 2);
  delay(800);
  int32_t now;
  if (!readPos(id, &now)) {
    Serial.println("     position not readable right now, command was sent (assumed at target)");
    return;
  }
  Serial.printf("ID %u: now at %d (%s)\n", id, now,
                (now > target - 20 && now < target + 20) ? "reached" : "NOT reached");
}

// ---------------- 微调 ----------------
static void doMove(uint8_t id, float deg) {
  if (deg < -90) deg = -90;
  if (deg > 90) deg = 90;
  int32_t cur;
  bool assumed;
  if (!curPos(id, &cur, &assumed)) {
    Serial.println("[!] position unknown: send 'mid 1' first (it sets the current position without reading)");
    return;
  }
  int32_t target = cur + (int32_t)(deg * COUNTS_PER_DEG);
  Serial.printf("ID %u: now at %d%s, turning %.1f deg\n", id, cur, assumed ? " (assumed)" : "", deg);
  goToAndWait(id, target, "relative move");
}

// ---------------- 记忆位置 ----------------
static void doSave(uint8_t id, int slot) {
  if (slot < 1 || slot > 3) {
    Serial.println("usage: save <id> <1|2|3>");
    return;
  }
  int32_t p;
  bool assumed;
  if (!curPos(id, &p, &assumed)) {
    Serial.println("[!] position unknown: send 'mid 1' first, then zero");
    return;
  }
  slotPos[id][slot - 1] = p;
  prefs.begin("angle", false);
  prefs.putInt(("p" + String(id) + "_" + String(slot)).c_str(), (int)p);
  prefs.end();
  Serial.printf("ID %u: %s position saved = %d%s\n", id, SLOT_NAME[slot - 1], p, assumed ? " (assumed from last command)" : "");
}

static void doGo(uint8_t id, int slot) {
  if (slot < 1 || slot > 3) {
    Serial.println("usage: go <id> <1|2|3>");
    return;
  }
  if (slotPos[id][slot - 1] == NONE) {
    Serial.println("[!] not saved yet: move there and use 'zero' or 'save'");
    return;
  }
  int32_t target = slotPos[id][slot - 1];
  if (target < WIN_LO || target > WIN_HI) {
    Serial.println("[!] refused: saved position is outside the one-turn window (save it again)");
    return;
  }
  goToAndWait(id, target, SLOT_NAME[slot - 1]);
}

// ---------------- 循环 ----------------
// 路径：起点 → 中间 → 终点 → 中间 → 起点（跳过还没保存的位置）
static int cyclePath(uint8_t id, int* path) {
  int n = 0;
  for (int s = 0; s < 3; ++s)
    if (slotPos[id][s] != NONE) path[n++] = s;
  for (int s = 1; s >= 0; --s)
    if (slotPos[id][s] != NONE) path[n++] = s;
  return n;
}

static void doAgain(uint8_t id) {
  int path[5];
  int n = cyclePath(id, path);
  if (n < 2) {
    Serial.println("[!] save at least two positions first (zero, save 2, save 3)");
    return;
  }
  for (int i = 0; i < n; ++i) {
    int32_t t = slotPos[id][path[i]];
    if (t < WIN_LO || t > WIN_HI) {
      Serial.println("[!] a saved position is outside the one-turn window, save it again");
      return;
    }
  }
  cycId = id;
  cycStep = 0;
  cycNextMs = millis();
  cycActive = true;
  Serial.printf("ID %u: cycling start -> middle -> end -> middle -> start. Send 'stop 1' to stop\n", id);
}

static void serviceCycle() {
  if (!cycActive || (int32_t)(millis() - cycNextMs) < 0) return;
  int path[5];
  int n = cyclePath(cycId, path);
  int s = path[cycStep % n];
  int32_t t = slotPos[cycId][s];
  Serial.printf("ID %u: cycle -> %s (%d)\n", cycId, SLOT_NAME[s], t);
  sendTarget(cycId, t, TEST_SPEED / 2);
  cycStep++;
  cycNextMs = millis() + CYCLE_WAIT_MS;
}

static void doStop(uint8_t id) {
  cycActive = false;
  hlscl.EnableTorque(id, 0);
  torqueOn[id] = false;
  Serial.printf("ID %u: torque OFF, servo is released\n", id);
}

// ---------------- 全部舵机一起动作 ----------------
static bool allCyc = false;
static int allStep[8] = { 0 };

// 把所有保存了这个位置的舵机一起送到第 slot 个位置（1=起点 2=中间 3=终点）
static void doAll(int slot) {
  if (slot < 1 || slot > 3) {
    Serial.println("usage: all <1|2|3>");
    return;
  }
  cycActive = false;
  allCyc = false;
  int n = 0;
  for (uint8_t id = 0; id < 8; ++id) {
    int32_t t = slotPos[id][slot - 1];
    if (t == NONE) continue;
    if (t < WIN_LO || t > WIN_HI) {
      Serial.printf("[!] ID %u: saved position is outside the window, save it again (skipped)\n", id);
      continue;
    }
    sendTarget(id, t, TEST_SPEED / 2);
    ++n;
  }
  if (n == 0) Serial.println("[!] no servo has this position saved yet");
  else Serial.printf("%d servo(s) -> %s\n", n, SLOT_NAME[slot - 1]);
}

// 所有舵机一起循环：起点 → 中间 → 终点 → 中间 → 起点（每个舵机按自己保存的位置）
static void doAllAgain() {
  int n = 0;
  for (uint8_t id = 0; id < 8; ++id) {
    int path[5];
    if (cyclePath(id, path) < 2) continue;
    allStep[id] = 0;
    ++n;
  }
  if (n == 0) {
    Serial.println("[!] save positions for at least one servo first");
    return;
  }
  cycActive = false;
  allCyc = true;
  cycNextMs = millis();
  Serial.printf("%d servo(s) cycling together. Send 'stopall' to stop\n", n);
}

static void serviceAllCycle() {
  if (!allCyc || (int32_t)(millis() - cycNextMs) < 0) return;
  for (uint8_t id = 0; id < 8; ++id) {
    int path[5];
    int n = cyclePath(id, path);
    if (n < 2) continue;
    int s = path[allStep[id] % n];
    int32_t t = slotPos[id][s];
    if (t >= WIN_LO && t <= WIN_HI) sendTarget(id, t, TEST_SPEED / 2);
    allStep[id]++;
  }
  Serial.println("all: moved to next position");
  cycNextMs = millis() + CYCLE_WAIT_MS;
}

// 停止一切动作，松开所有舵机
static void doStopAll() {
  cycActive = false;
  allCyc = false;
  demoActive = false;
  for (uint8_t id = 0; id < 8; ++id) {
    hlscl.EnableTorque(id, 0);
    torqueOn[id] = false;
  }
  Serial.println("all servos: torque OFF, released");
}

// 打印所有舵机保存的起点、中间、终点（给外部的跟随脚本读取用）
static void doList() {
  for (uint8_t id = 0; id < 8; ++id) {
    Serial.printf("ID %u saved: start=%d middle=%d end=%d\n", id,
                  slotPos[id][0] == NONE ? 0 : slotPos[id][0],
                  slotPos[id][1] == NONE ? 0 : slotPos[id][1],
                  slotPos[id][2] == NONE ? 0 : slotPos[id][2]);
  }
}

// —— 堵转保护 ——
// 每 250ms 检查一次：扭矩开启的舵机，如果离目标位置还差得远、而且位置完全没变化，
// 持续 2 秒就自动松开它（断扭矩），防止一直大电流堵转过热。
// 下一次给这个舵机发指令时，扭矩会自动恢复。
static inline int32_t posDiff(int32_t a, int32_t b) {
  int32_t d = a - b;
  if (d > 2048) d -= 4096;
  if (d < -2048) d += 4096;
  return d;  // 取一圈内的最短差值
}

static void stallProtect() {
  static uint32_t last = 0;
  if (millis() - last < 250) return;
  last = millis();
  for (uint8_t id = 0; id < 7; ++id) {
    if (!torqueOn[id]) {
      stuckMs[id] = 0;
      continue;
    }
    int32_t target = lastTarget[id];
    if (target == NONE) continue;
    int p = hlscl.ReadPos(id);
    if (p < -32000 || p > 32000) continue;  // 读失败就不判断
    int32_t dTarget = posDiff(p, target);
    if (dTarget < 0) dTarget = -dTarget;
    if (dTarget < 80) {
      stuckMs[id] = 0;
      lastPosSeen[id] = p;
      continue;
    }  // 已到位，正常
    int32_t dMove = posDiff(p, lastPosSeen[id]);
    if (dMove < 0) dMove = -dMove;
    if (dMove > 25) stuckMs[id] = 0;  // 还在转，只是转得慢
    else stuckMs[id] += 250;          // 没动：累计堵转时间
    lastPosSeen[id] = p;
    if (stuckMs[id] >= 2000) {
      if (!gentle[id]) {
        gentle[id] = true;
        hlscl.WritePosEx(id, (s16)target, 600, 20, GENTLE_TORQUE);  // 切换为低力度保持
        Serial.printf("[保护] ID %u 到不了目标(%d，目标 %d)，已切换为低力度保持(%d)。可以夹住物品、不会过热；目标变化时自动恢复\n",
                      id, p, target, GENTLE_TORQUE);
      }
      stuckMs[id] = 0;
    }
  }
}

// 一次更新所有舵机的绝对位置（外部跟随脚本用）：
// absall p0,p1,p2,p3,p4,p5,p6 —— 按编号 0..6 的顺序写 7 个数字，逗号隔开
static void doAbsAll(const String& arg) {
  int startIdx = 0;
  for (uint8_t id = 0; id < 7; ++id) {
    if (slotPos[id][0] == NONE) {
      startIdx = arg.indexOf(',', startIdx) + 1;
      continue;
    }
    int comma = arg.indexOf(',', startIdx);
    String piece = (comma < 0) ? arg.substring(startIdx) : arg.substring(startIdx, comma);
    long pos = piece.toInt();
    if (pos < WIN_LO || pos > WIN_HI) pos = ((pos % 4096) + 4096) % 4096;
    sendTarget(id, (int32_t)pos, TEST_SPEED);
    if (comma < 0) break;
    startIdx = comma + 1;
  }
}

// 转到绝对位置（外部跟随脚本用）：abs <id> <pos>，pos 就是舵机内部的数字
static void doAbs(uint8_t id, int32_t pos) {
  if (slotPos[id][0] == NONE) {
    Serial.printf("ID %u skipped: no start saved\n", id);
    return;
  }
  if (pos < WIN_LO || pos > WIN_HI) pos = ((pos % 4096) + 4096) % 4096;
  sendTarget(id, pos, TEST_SPEED);
}

// 认舵机：让指定编号的舵机轻轻转 4 度，再转回原位。看是哪根手指在动
static void doWhich(uint8_t id) {
  int32_t cur;
  if (!readPos(id, &cur)) {
    Serial.printf("ID %u: no answer, cannot move it\n", id);
    return;
  }
  Serial.printf("ID %u: watch which finger moves now (turning 4 deg and back)\n", id);
  int32_t t = cur + (int32_t)(4 * COUNTS_PER_DEG);
  sendTarget(id, t, 600);
  delay(500);
  sendTarget(id, cur, 600);
}

// ---------------- 固定姿势 ----------------
// 把一个舵机送到第 slot 个位置（1=起点 2=中间 3=终点）。没有保存时跳过
static bool sendSlot(uint8_t id, int slot) {
  int32_t t = slotPos[id][slot - 1];
  if (t == NONE) {
    Serial.printf("ID %u skipped: %s position not saved\n", id, SLOT_NAME[slot - 1]);
    return false;
  }
  if (t < WIN_LO || t > WIN_HI) {
    Serial.printf("ID %u skipped: saved position %d is outside the allowed range\n", id, t);
    return false;
  }
  sendTarget(id, t, TEST_SPEED / 2);
  return true;
}

// 等这批舵机转完，最多等 timeoutMs。读不到状态时按没转完处理，一直等到超时
static void waitArrive(const uint8_t* ids, int n, uint32_t timeoutMs) {
  delay(300);  // 指令发出后舵机需要一点时间才开始转
  uint32_t t0 = millis();
  while (millis() - t0 < timeoutMs) {
    bool moving = false, anyRead = false;
    for (int i = 0; i < n; ++i) {
      int m = hlscl.ReadMove(ids[i]);
      if (m == 0 || m == 1) {
        anyRead = true;
        if (m == 1) moving = true;
      }
    }
    if (anyRead && !moving) return;  // 读到了状态，并且都没有在转
    delay(50);
  }
}

// 大拇指姿势：THUMB_END 里的舵机去终点，其余的去起点
static const uint8_t THUMB_END[] = { 0, 1, 2, 3 };

static void doThumb() {
  cycActive = false;
  allCyc = false;
  int n = 0;
  for (uint8_t id = 0; id < 8; ++id) {
    bool toEnd = false;
    for (uint8_t k = 0; k < sizeof(THUMB_END); ++k)
      if (THUMB_END[k] == id) toEnd = true;
    if (sendSlot(id, toEnd ? 3 : 1)) ++n;
  }
  Serial.printf("thumb pose: %d servo(s) moved. IDs 0,1,2,3 -> end, IDs 4,5,6 -> start\n", n);
}

// 竖中指姿势，按顺序分四步，每一步都等上一步转完才开始：
//   第一步：6 号到终点位置
//   第二步：4 号到终点
//   第三步：5 号到终点
//   第四步：0、2、3 号到终点，1 号到起点
// 调整时改下面两张表：第一张是每一步的舵机编号，第二张是它要去的位置（1=起点 2=中间 3=终点）
// 一行的编号可以写多个，它们会同时转，转完才进入下一步
static const uint8_t MID_STEP_ID[] = { 6, 4, 5, 0, 2, 3, 1 };
static const int MID_STEP_SLOT[] = { 3, 3, 3, 3, 3, 3, 1 };
static const uint8_t MID_STEP_SIZE[] = { 1, 1, 1, 3 };  // 每一步有几个舵机，加起来要等于上面两张表的个数

static void doMiddle() {
  cycActive = false;
  allCyc = false;
  uint8_t start = 0;  // 本步从 MID_STEP_ID 的第几个开始
  for (uint8_t step = 0; step < sizeof(MID_STEP_SIZE); ++step) {
    uint8_t cnt = MID_STEP_SIZE[step];
    Serial.printf("middle pose, step %u: %u servo(s)\n", step + 1, cnt);
    for (uint8_t k = start; k < start + cnt; ++k) sendSlot(MID_STEP_ID[k], MID_STEP_SLOT[k]);
    waitArrive(MID_STEP_ID + start, cnt, 5000);
    start += cnt;
  }
}

// 竖中指姿势（全部一起）：6 号到终点，4、5 号到终点，0、2、3 号到终点，1 号到起点，
// 七个舵机同时开始转，不分先后。要调整去哪个位置，改上面 MID_STEP 两张表即可
static void doMiddleAll() {
  cycActive = false;
  allCyc = false;
  int n = 0;
  for (uint8_t k = 0; k < sizeof(MID_STEP_ID); ++k) {
    if (sendSlot(MID_STEP_ID[k], MID_STEP_SLOT[k])) ++n;
  }
  Serial.printf("middle pose (all together): %d servo(s) moved\n", n);
}

// ---------------- 依次演示 ----------------
// 所有舵机先回到起点，然后 0、1、2……依次演示：从起点转到终点，再回到起点，换下一个。
// 跳过没有保存起点和终点的舵机。循环往复，发 stopall 停止
static uint8_t demoId = 0;
static uint8_t demoPhase = 0;  // 0=去终点 1=回起点
static uint32_t demoNextMs = 0;

static bool demoHasPos(uint8_t id) {
  return slotPos[id][0] != NONE && slotPos[id][2] != NONE;
}

static void doDemo() {
  cycActive = false;
  allCyc = false;
  int n = 0;
  for (uint8_t id = 0; id < 7; ++id)
    if (demoHasPos(id)) ++n;
  if (n == 0) {
    Serial.println("[!] save start and end for at least one servo first");
    return;
  }
  // 先让所有舵机回到各自的起点
  for (uint8_t id = 0; id < 7; ++id)
    if (slotPos[id][0] != NONE) sendTarget(id, slotPos[id][0], TEST_SPEED / 2);
  demoActive = true;
  demoId = 0;
  demoPhase = 0;
  demoNextMs = millis() + 2000;  // 等大家先回到起点
  Serial.printf("demo: %d servo(s) will take turns going start -> end -> start. Send 'stopall' to stop\n", n);
}

static void serviceDemo() {
  if (!demoActive || (int32_t)(millis() - demoNextMs) < 0) return;
  while (demoId < 7 && !demoHasPos(demoId)) ++demoId;
  if (demoId >= 7) {
    demoId = 0;
    while (demoId < 7 && !demoHasPos(demoId)) ++demoId;
  }
  int32_t t = (demoPhase == 0) ? slotPos[demoId][2] : slotPos[demoId][0];
  Serial.printf("demo: ID %u -> %s\n", demoId, demoPhase == 0 ? "end" : "start");
  sendTarget(demoId, t, TEST_SPEED / 2);
  if (demoPhase == 0) {
    demoPhase = 1;
    demoNextMs = millis() + 3000;  // 等它转到终点
  } else {
    demoPhase = 0;
    ++demoId;
    demoNextMs = millis() + 1500;  // 回到起点后停 1.5 秒再换下一个
  }
}

// ---------------- 检查与设置 ----------------

// 把当前位置设为中位 2048。不需要读位置，所以接触不良时也能用。
static void doMid(uint8_t id) {
  writeWindow(id);
  hlscl.ServoMode(id);
  hlscl.EnableTorque(id, 1);
  delay(20);
  hlscl.CalibrationOfs(id);
  delay(80);
  lastTarget[id] = 2048;
  int32_t now;
  if (readPos(id, &now) && now > 2000 && now < 2100) {
    Serial.printf("ID %u: mid set, position reads %d. Saved positions must be saved again.\n", id, now);
  } else {
    Serial.printf("ID %u: mid command sent, position taken as 2048 (not readable right now). Saved positions must be saved again.\n", id);
  }
}

static void doTest(uint8_t id) {
  // 连续读 30 次位置，统计成功次数和失败原因
  int ok = 0, n = 30, err[8] = { 0 };
  for (int i = 0; i < n; ++i) {
    int p = hlscl.ReadPos(id);
    if (p > -32000 && p < 32000) ++ok;
    else {
      uint8_t e = hlscl.getLastError();
      if (e < 8) ++err[e];
    }
    delay(5);
  }
  Serial.printf("ID %u: %d of %d position reads OK\n", id, ok, n);
  Serial.printf("       no reply=%d  checksum error=%d  wrong id=%d  wrong length=%d\n", err[1], err[2], err[3], err[4]);
  if (ok == n) Serial.println("       bus is stable");
  else if (ok == 0) Serial.println("       bus is not working: check the wire on the ESP32");
  else Serial.println("       bus is unreliable: the program will keep working using the last commanded position");
}

static void doWin(uint8_t id) {
  int32_t pos = 0;  // 读取失败时不打印未初始化内存；以 ok 标志判断有效性
  bool ok = readPos(id, &pos);
  int mode = hlscl.readByte(id, REG_MODE);
  int ten = hlscl.readByte(id, REG_TORQUE_ENABLE);
  int volt = readRetry(&HLSCL::ReadVoltage, id);
  int temp = readRetry(&HLSCL::ReadTemper, id);
  int cur = readRetry(&HLSCL::ReadCurrent, id);
  int move = readRetry(&HLSCL::ReadMove, id);
  if (ok) {
    Serial.printf("ID %u: pos=%ld  mode=%d (0=position)  torque_enable=%d\n",
                  (unsigned int)id, (long)pos, mode, ten);
  } else {
    Serial.printf("ID %u: pos=READ_FAILED  mode=%d (0=position)  torque_enable=%d\n",
                  (unsigned int)id, mode, ten);
  }
  Serial.printf("       voltage=%d (x0.1V)  temp=%d C  current=%d  moving=%d\n", volt, temp, cur, move);
  Serial.println("       (-1 = read failed; voltage below 50 = power too low; temp 70 or more = overheated)");
}

static void doScan() {
  Serial.println("scan...");
  int found = 0;
  for (uint8_t id = 0; id <= 50; ++id) {
    hlscl.Ping(id);
    if (!hlscl.getLastError()) {
      Serial.printf("  found ID %u\n", id);
      ++found;
    }
  }
  if (found == 0) Serial.println("  nothing. check 6V, wiring, or two servos with the same ID");
  Serial.println("scan done");
}

static void doSetId(uint8_t oldId, uint8_t newId) {
  hlscl.Ping(oldId);
  if (hlscl.getLastError()) {
    Serial.printf("[!] ID %u did not answer, ID not changed\n", oldId);
    return;
  }
  hlscl.unLockEprom(oldId);
  hlscl.writeByte(oldId, REG_SERVO_ID, newId);
  hlscl.LockEprom(newId);
  delay(50);
  hlscl.Ping(newId);
  if (hlscl.getLastError()) Serial.printf("[!] ID %u -> %u: new ID did not answer, run scan to check\n", oldId, newId);
  else Serial.printf("ID %u -> %u OK\n", oldId, newId);
}

#define HELP "cmds: mid <id> / zero <id> / save <id> <1-3> / go <id> <1-3> / all <1-3> / which <id> / thumb / middle / middleall / demo / open / half / close / again <id> / allagain / list / abs <id> <pos> / absall p0,...,p6 / stop <id> / stopall / move <id> [deg] / step <deg> / pos <id> / test <id> / win <id> / scan / tor <0-1023> / spd <100-32767> / setid <old> <new>"

void setup() {
  Serial.begin(921600);
  Serial.begin(921600);
  Serial.setRxBufferSize(2048);
  Serial2.begin(1000000, SERIAL_8N1, SERVO_RX_PIN, SERVO_TX_PIN);
  hlscl.pSerial = &Serial2;
  loadSlots();
  Serial.println("angle_test ready. " HELP);
  for (uint8_t id = 0; id < 8; ++id) {
    if (slotPos[id][0] != NONE) {
      Serial.printf("ID %u saved: start=%d middle=%d end=%d\n", id, slotPos[id][0],
                    slotPos[id][1] == NONE ? 0 : slotPos[id][1], slotPos[id][2] == NONE ? 0 : slotPos[id][2]);
    }
  }
}

void loop() {
  serviceCycle();
  serviceAllCycle();
  stallProtect();

  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  // 中文输入法会打出全角空格，统一换成半角空格
  while (line.indexOf("\xEF\xBC\x80") >= 0) line.replace("\xEF\xBC\x80", " ");
  line.replace('\t', ' ');
  if (line.length() == 0) return;

  int sp1 = line.indexOf(' ');
  if (sp1 < 0) {
    if (line == "scan") doScan();
    else if (line == "stopall") doStopAll();
    else if (line == "allagain") doAllAgain();
    else if (line == "list") doList();
    else if (line == "absall") doAbsAll("");
    else if (line == "demo") doDemo();
    else if (line == "thumb") doThumb();
    else if (line == "middle") doMiddle();
    else if (line == "middleall") doMiddleAll();
    else if (line == "open") doAll(1);
    else if (line == "half") doAll(2);
    else if (line == "close") doAll(3);
    else {
      Serial.println("[!] not understood: \"" + line + "\" (len " + line.length() + ")");
      Serial.println(HELP);
    }
    return;
  }
  // 循环进行中收到任何命令都先停止循环（循环和停止命令自己处理）
  if ((cycActive || allCyc || demoActive) && !line.startsWith("again") && !line.startsWith("stop")) {
    cycActive = false;
    allCyc = false;
    Serial.println("cycle stopped");
  }

  String cmd = line.substring(0, sp1);
  String arg1 = line.substring(sp1 + 1);
  arg1.trim();
  int sp2 = arg1.indexOf(' ');
  uint8_t id = (uint8_t)arg1.toInt();
  float argf = sp2 >= 0 ? arg1.substring(sp2 + 1).toFloat() : 0.0f;
  int arg2 = (int)argf;

  if (cmd == "move") doMove(id, sp2 >= 0 ? argf : STEP_DEG);
  else if (cmd == "step") {
    if (argf < 1) argf = 1;
    if (argf > 90) argf = 90;
    STEP_DEG = argf;
    Serial.printf("default step = %.1f deg\n", STEP_DEG);
  } else if (cmd == "mid") doMid(id);
  else if (cmd == "zero") doSave(id, 1);
  else if (cmd == "save") doSave(id, arg2);
  else if (cmd == "go") doGo(id, arg2);
  else if (cmd == "again") doAgain(id);
  else if (cmd == "all") doAll(arg2);
  else if (cmd == "which") doWhich(id);
  else if (cmd == "abs") doAbs(id, arg2);
  else if (cmd == "absall") doAbsAll(arg1);
  else if (cmd == "stop") doStop(id);
  else if (cmd == "test") doTest(id);
  else if (cmd == "win") doWin(id);
  else if (cmd == "pos") {
    int32_t p;
    if (readPos(id, &p)) Serial.printf("ID %u pos=%d\n", id, p);
    else if (lastTarget[id] != NONE) Serial.printf("ID %u: not readable, last commanded position %d\n", id, lastTarget[id]);
    else Serial.printf("ID %u: position read FAILED\n", id);
  } else if (cmd == "setid") doSetId(id, (uint8_t)arg2);
  else if (cmd == "gtor") {
    GENTLE_TORQUE = (int)arg1.toInt();
    if (GENTLE_TORQUE < 50) GENTLE_TORQUE = 50;
    if (GENTLE_TORQUE > 1023) GENTLE_TORQUE = 1023;
    Serial.printf("gentle torque = %d\n", GENTLE_TORQUE);
  } else if (cmd == "tor") {
    TEST_TORQUE = (uint16_t)arg1.toInt();
    if (TEST_TORQUE > 1023) TEST_TORQUE = 1023;
    Serial.printf("torque limit = %u\n", TEST_TORQUE);
  } else if (cmd == "spd") {
    TEST_SPEED = (uint16_t)arg1.toInt();
    if (TEST_SPEED < 100) TEST_SPEED = 100;
    if (TEST_SPEED > 32767) TEST_SPEED = 32767;
    Serial.printf("speed = %u\n", TEST_SPEED);
  } else Serial.println("[!] unknown cmd: \"" + line + "\"");
}
