/*
 * ============================================================================
 * BOXBOT 运动执行（Arduino UNO）· 最强版 20261202
 * ----------------------------------------------------------------------------
 * 版本    : 20261202_最强版
 * 配套    : 识别程序_最强版_20261202.py
 * 开发板  : Arduino UNO (ATmega328P)
 *
 * ⚠⚠ 必须与新版 OpenMV 程序成对烧录！⚠⚠
 *   新版 OpenMV 要等本机回 "R,1" 才运动；旧 OpenMV 不读回执，但也没有 P 推土。
 *   同时确认 D3（本机 TX）-> OpenMV RX 这根线接好。
 *
 * ⚠ 上电顺序：遥控/安全开关必须先处于低电平（松开/关闭）再给机器人上电。
 *   本机有"上电保险"：要先看到 A4 稳定低电平 300ms，才承认后面的高电平是开始。
 *   如果上电时开关已经是高，机器人不会启动，需要先关一下再按。
 *
 * 【这一版比 20261202_1134 强在哪】
 *   1) ★ 双向状态回执：每次阻塞动作结束，通过软串口 TX 回一个 "D"；
 *      每秒回一次 "R,1"/"R,0"（运行/停止）。OpenMV 因此能：
 *        · 赛前互识别阶段绝对不发运动指令
 *        · 攻击后立刻进入下一轮，不再死等固定 2.5 秒
 *        · 裁判急停后不再执行积压指令
 *   2) ★ 动作内急停：攻击/脱困/推土/翻身/后退的每一个阶段都在查 A4，
 *      裁判按安全开关后 <100ms 停车（规则要求 3 秒内）。
 *   3) ★ 新增 P 推土：铲子保持安全角，按指定毫秒持续前推，
 *      用于把对手往 OOTA 方向顶。P,600 = 推 600ms。
 *   4) ★ 新增上电保险：必须先在 A4 上看到稳定低电平，才承认后面的高电平
 *      是"裁判按开始"。防止 A4 悬空拾噪导致上电自己冲出去。
 *   5) ★ 保留全部旧版硬骨头：
 *        · 纯软件舵机脉宽（不用任何定时器，空闲时 D10 低电平绝不自己动）
 *        · 先判断 A4 再读串口（停止状态噪声永远进不了电机）
 *        · 串口严格格式校验 + 连续 10 条非法判线路故障
 *        · 电机方向软开关（SWAP_FB / SWAP_LR / 单通道翻转）
 *   6) ★ 抬铲降电流：抬铲瞬间驱动 PWM 205->180，降低舵机+电机同时
 *      大电流导致的掉压复位概率；落铲立即恢复 205。
 *
 * 【接线】
 *   D2 -> OpenMV TX      D3 -> OpenMV RX     软串口 9600（双向）
 *   D10 -> 舵机信号线                        纯软件脉宽，空闲低电平
 *   A4  -> 遥控/安全开关信号                  HIGH = 运行，LOW = 停止
 *   电机 B 通道 = D5(PWM)/D4(方向)，C 通道 = D6(PWM)/D7(方向)
 *
 * ⚠ 舵机必须独立供电 5~6V / 2A 以上，并与 UNO 共地。
 *   快抬铲电流冲击大，用 UNO 的 5V 容易掉压复位，改代码解决不了。
 *
 * ⚠ A4 建议在模块输出端并一个 10k 下拉到 GND。代码里的"上电保险"
 *   只能降低悬空误启动概率，不能替代硬件下拉。
 *
 * 【串口协议】9600, 8N1, 每行一条, \n 结尾
 *   OpenMV -> 本机:
 *     S 停
 *     F[,速度] 前进 / B[,速度] 后退 / L[,速度] 左转 / R[,速度] 右转
 *     G[,速度] 弧线左前 / H[,速度] 弧线右前
 *     A 突击（冲 -> 抬铲 -> 落铲 -> 后退）
 *     E 脱困（抬铲 -> 长后退，不前进）
 *     V 后退重扫（后退 -> 停）
 *     T 翻身（慢抬 150->40，再慢落 40->150）
 *     Q 反向翻身（和 T 相反的摆臂顺序，T 失败后自动换向再试）
 *     P[,毫秒] 推土（铲子不动，持续前推 0~2000ms，默认 600）
 *   本机 -> OpenMV:
 *     R,1 运行 / R,0 停止 / D 上一个阻塞动作完成
 *
 * 【安全机制】
 *   1) 失联停车：500ms 没收到任何合法指令 -> 自动停车。
 *   2) 遥控急停：A4 无效电平 -> 立即停车，且停止状态下不读串口。
 *   3) 动作内急停：所有 delay 都换成 5ms 步进的 waitAbort()；
 *      舵机每个 20ms 脉冲都查一次 A4。
 *   4) 上电保险：先看到 A4 稳定低电平 A4_ARM_MS，才允许启动。
 *   5) 严格校验：只认 S/F/B/L/R/G/H/A/E/V/T/Q/P 及"字母,数字"，
 *      连续 10 条非法 -> 判定线路故障并停车。
 *   6) ★ 反向翻身 Q：T 一次没翻回来，OpenMV 会自动换 Q 再试；
 *      两种摆臂方向都失败才会继续间隔重试，尽量不躺平。
 * ============================================================================
 */

#include <SoftwareSerial.h>
#include "src/RcReceiver/RcReceiver.h"

/* ======================= 模式 =======================
 * TRAIN_MODE 只影响速度/力度，不影响协议。
 * ⚠ 必须与 OpenMV 的 RUN_MODE 对应：
 *      OpenMV "MATCH" <-> 这里 false
 *      OpenMV "TRAIN" <-> 这里 true
 * ==================================================== */
const bool TRAIN_MODE = false;

/* ======================= 启动方式 =======================
 * ALWAYS_RUN = false ：比赛模式，A4 高电平才动（推荐）
 * ALWAYS_RUN = true  ：台架/训练不接遥控时用，上电即跑
 * ====================================================== */
const bool ALWAYS_RUN = false;

const int A4_ACTIVE_LEVEL = HIGH;   // 锁存型遥控：按一下输出高并保持
const int A4_PIN_MODE     = INPUT;

// 上电保险：先看到 A4 稳定低电平这么久，才允许后面的高电平启动
const unsigned int A4_ARM_MS = 300;
// 启动去抖：高电平稳定这么久才算裁判按下开始
const unsigned int A4_START_DEBOUNCE_MS = 120;

int runState = 0;                   // 0=停止 1=运行

/* ======================= 通信节奏 ======================= */
const unsigned int CMD_TIMEOUT_MS   = 500;   // OpenMV 100ms 一条，500ms 足够
const unsigned int STATUS_INTERVAL_MS = 1000; // R 状态心跳

/* ============================ 舵机 ============================ */
const int SERVO_PIN        = 10;
const int SERVO_SAFE_ANGLE = 150;   // 平时/落铲（铲子抬起不挡路）
const int SERVO_ATTACK_UP  = 60;    // 抬铲角度

/* 换舵机后方向反了只改这里：false 正常 / true 镜像 */
const bool SERVO_REVERSE = true;

/* ============================ 突击时序 ============================
 * 冲 CHARGE_MS -> 抬铲 LIFT_MS -> 落铲 DROP_MS -> 后退 RETREAT_MS
 * 总耗时约 970ms；OpenMV 的 A_HOLD_MS=1700 有足够余量。
 * ⚠ 改了这里要同步改 OpenMV 的 A_HOLD_MS / P_HOLD_MS 等兜底值。
 */
const unsigned int CHARGE_MS   = 170;
const unsigned int LIFT_MS     = 220;
const unsigned int DROP_MS     = 200;
const unsigned int RETREAT_MS  = 300;
const unsigned int RETREAT_STOP_MS = 80;
const int CHARGE_SPEED  = (TRAIN_MODE ? 150 : 205);  // 冲撞限速，护铲
const int RETREAT_SPEED = (TRAIN_MODE ? 175 : 205);

/* 抬铲瞬间把驱动 PWM 降一点：
 * 舵机和电机同时大电流容易把电池/UBEC 拉塌，UNO 掉压复位。
 * 180 仍然能顶住对手，但电流尖峰小很多。想更猛改回 CHARGE_SPEED。
 */
const int LIFT_DRIVE_SPEED = (TRAIN_MODE ? 140 : 180);

/* ---- 脱困 E：抬铲 -> 长后退（不前进）---- */
const unsigned int ESCAPE_LIFT_MS      = 220;
const unsigned int ESCAPE_LIFT_HOLD_MS = 100;
const unsigned int ESCAPE_BACK_MS      = (TRAIN_MODE ? 520 : 600);
const int          ESCAPE_BACK_SPEED   = (TRAIN_MODE ? 190 : 225);

/* ---- 后退重扫 V ---- */
const unsigned int RETREAT_SCAN_MS    = (TRAIN_MODE ? 600 : 650);
const int          RETREAT_SCAN_SPEED = (TRAIN_MODE ? 175 : 210);

/* ---- 推土 P ---- */
const unsigned int PUSH_DEFAULT_MS = 600;
const unsigned int PUSH_MAX_MS     = 2000;
const int          PUSH_SPEED      = (TRAIN_MODE ? 170 : 225);

/* ---- 弧线 G/H：内轮占外轮比例 ---- */
const int DEF_SPEED_ARC = (TRAIN_MODE ? 150 : 175);
const int ARC_INNER_PCT = 45;

/* ---- 翻身每步保持 ---- */
const unsigned int FLIP_STEP_MS = 60;

/* ---- 默认速度（OpenMV 带速度时以它为准）---- */
const int DEF_SPEED_FWD  = (TRAIN_MODE ? 160 : 210);
const int DEF_SPEED_BACK = (TRAIN_MODE ? 175 : 200);
const int DEF_SPEED_TURN = (TRAIN_MODE ? 85  : 120);

/* ============================ 对象 ============================ */
SoftwareSerial link(2, 3);
RcReceiver rcReceiver(4);     // 只用它的引脚定义，不调用 init()，避免 Wire 动 A4

/* ============================ 执行状态 ============================ */
enum Cmd { C_STOP = 0, C_FWD, C_BACK, C_LEFT, C_RIGHT, C_ARC_L, C_ARC_R };
Cmd  curCmd   = C_STOP;
int  curSpeed = 0;
int  servoAngle = -1;
unsigned long lastCmdMs = 0;

/* 前置声明（避免 Arduino 自动原型在 const char* 上出问题） */
void rejectLine(const char* why);
void sendDone();
void reportStatus(bool force);
void abortAction();
bool stopRequested();

const __FlashStringHelper* cmdName(Cmd c) {
  switch (c) {
    case C_FWD:   return F("FWD");
    case C_BACK:  return F("BACK");
    case C_LEFT:  return F("LEFT");
    case C_RIGHT: return F("RIGHT");
    case C_ARC_L: return F("ARC-L");
    case C_ARC_R: return F("ARC-R");
    default:      return F("STOP");
  }
}

/* ======================== 舵机驱动（纯软件脉宽，不用任何定时器） ========================
 * 空闲时 D10 一直低电平 -> 舵机收不到信号 -> 绝对不会自己动。
 * 动作时连发 20ms 周期脉冲，动作完拉低。
 * abortable=true 时，每个脉冲都查 A4；裁判急停 <20ms 就能停。
 * ========================================================================== */
int servoPulse(int angle) {
  if (angle < 0)   angle = 0;
  if (angle > 180) angle = 180;
  if (SERVO_REVERSE) angle = 180 - angle;
  return angle * 11 + 500;
}

void servoPulseOnce(int pw) {
  digitalWrite(SERVO_PIN, HIGH);
  delayMicroseconds(pw);
  digitalWrite(SERVO_PIN, LOW);
  delayMicroseconds(20000 - pw);
}

bool servoTo(int angle, unsigned int holdMs, bool abortable) {
  int pw = servoPulse(angle);
  unsigned long startMs = millis();
  unsigned long lastFeedMs = startMs;

  do {
    if (abortable && stopRequested()) {
      digitalWrite(SERVO_PIN, LOW);
      servoAngle = -1;          // 位置未知，下次强制重新发
      return false;
    }
    servoPulseOnce(pw);

    if (millis() - lastFeedMs >= 100) {
      lastFeedMs = millis();
      while (link.available()) link.read();
    }
  } while (millis() - startMs < holdMs);

  digitalWrite(SERVO_PIN, LOW);
  servoAngle = angle;
  return true;
}

bool setServo(int angle, unsigned int holdMs) {
  if (angle == servoAngle) return true;
  return servoTo(angle, holdMs, true);
}

void servoInitSafe() {
  pinMode(SERVO_PIN, OUTPUT);
  digitalWrite(SERVO_PIN, LOW);
  servoAngle = -1;
  servoTo(SERVO_SAFE_ANGLE, 400, false);   // 初始化不允许被 A4 打断
  digitalWrite(SERVO_PIN, LOW);
}

/* ======================== 电机原语 ========================
 *   motorAhead : B=HIGH C=LOW     motorBack : B=LOW  C=HIGH
 *   motorLeft  : B=HIGH C=HIGH    motorRight: B=LOW  C=LOW
 * 方向反了优先改下面的软开关，不要直接改函数体。
 * ========================================================= */
const bool SWAP_FB      = false;   // true: F/B 对调
const bool SWAP_LR      = false;   // true: L/R 对调
const bool MOTOR_B_SWAP = false;   // 单侧通道翻转，一般 false
const bool MOTOR_C_SWAP = false;

void motorAhead(int s) {
  bool b = HIGH, c = LOW;
  if (SWAP_FB) { b = LOW; c = HIGH; }
  if (MOTOR_B_SWAP) b = !b;
  if (MOTOR_C_SWAP) c = !c;
  analogWrite(rcReceiver.pwmPinB, s); digitalWrite(rcReceiver.digitalPinB, b ? HIGH : LOW);
  analogWrite(rcReceiver.pwmPinC, s); digitalWrite(rcReceiver.digitalPinC, c ? HIGH : LOW);
}

void motorBack(int s) {
  bool b = LOW, c = HIGH;
  if (SWAP_FB) { b = HIGH; c = LOW; }
  if (MOTOR_B_SWAP) b = !b;
  if (MOTOR_C_SWAP) c = !c;
  analogWrite(rcReceiver.pwmPinB, s); digitalWrite(rcReceiver.digitalPinB, b ? HIGH : LOW);
  analogWrite(rcReceiver.pwmPinC, s); digitalWrite(rcReceiver.digitalPinC, c ? HIGH : LOW);
}

void motorLeft(int s) {
  bool b = HIGH, c = HIGH;
  if (SWAP_LR) { b = LOW; c = LOW; }
  if (MOTOR_B_SWAP) b = !b;
  if (MOTOR_C_SWAP) c = !c;
  analogWrite(rcReceiver.pwmPinB, s); digitalWrite(rcReceiver.digitalPinB, b ? HIGH : LOW);
  analogWrite(rcReceiver.pwmPinC, s); digitalWrite(rcReceiver.digitalPinC, c ? HIGH : LOW);
}

void motorRight(int s) {
  bool b = LOW, c = LOW;
  if (SWAP_LR) { b = HIGH; c = HIGH; }
  if (MOTOR_B_SWAP) b = !b;
  if (MOTOR_C_SWAP) c = !c;
  analogWrite(rcReceiver.pwmPinB, s); digitalWrite(rcReceiver.digitalPinB, b ? HIGH : LOW);
  analogWrite(rcReceiver.pwmPinC, s); digitalWrite(rcReceiver.digitalPinC, c ? HIGH : LOW);
}

/* 弧线左前：右轮全速、左轮慢速 */
void motorArcLeft(int s) {
  int inner = s * ARC_INNER_PCT / 100;
  bool b = HIGH, c = LOW;
  if (MOTOR_B_SWAP) b = !b;
  if (MOTOR_C_SWAP) c = !c;
  analogWrite(rcReceiver.pwmPinB, inner); digitalWrite(rcReceiver.digitalPinB, b ? HIGH : LOW);
  analogWrite(rcReceiver.pwmPinC, s);     digitalWrite(rcReceiver.digitalPinC, c ? HIGH : LOW);
}

/* 弧线右前：左轮全速、右轮慢速 */
void motorArcRight(int s) {
  int inner = s * ARC_INNER_PCT / 100;
  bool b = HIGH, c = LOW;
  if (MOTOR_B_SWAP) b = !b;
  if (MOTOR_C_SWAP) c = !c;
  analogWrite(rcReceiver.pwmPinB, s);     digitalWrite(rcReceiver.digitalPinB, b ? HIGH : LOW);
  analogWrite(rcReceiver.pwmPinC, inner); digitalWrite(rcReceiver.digitalPinC, c ? HIGH : LOW);
}

void motorOff() {
  analogWrite(rcReceiver.pwmPinB, 0);
  analogWrite(rcReceiver.pwmPinC, 0);
}

void drainLink() {
  while (link.available()) link.read();
}

void applyCmd(Cmd c, int spd) {
  if (spd < 0)   spd = 0;
  if (spd > 255) spd = 255;
  if (c == curCmd && spd == curSpeed) return;
  curCmd = c;
  curSpeed = spd;
  switch (c) {
    case C_FWD:   motorAhead(spd); break;
    case C_BACK:  motorBack(spd);  break;
    case C_LEFT:  motorLeft(spd);  break;
    case C_RIGHT: motorRight(spd); break;
    case C_ARC_L: motorArcLeft(spd);  break;
    case C_ARC_R: motorArcRight(spd); break;
    default:      motorOff();      break;
  }
}

/* ======================== 安全 / 回执 ======================== */
bool stopRequested() {
  if (ALWAYS_RUN) return false;
  return digitalRead(A4) != A4_ACTIVE_LEVEL;
}

/* 5ms 步进等待：既能等到时间，又能快速响应 A4 急停。
 * 返回 false = 被急停打断。 */
bool waitAbort(unsigned int ms) {
  unsigned long start = millis();
  while (millis() - start < ms) {
    if (stopRequested()) return false;
    delay(5);
  }
  return true;
}

void sendDone() {
  lastCmdMs = millis();   // 动作结束重新计时，给 OpenMV 留出下一帧的 500ms 窗口
  link.println(F("D"));
}

void reportStatus(bool force) {
  static unsigned long lastMs = 0;
  static int lastState = -1;
  unsigned long now = millis();

  if (!force && runState == lastState &&
      (now - lastMs) < STATUS_INTERVAL_MS) {
    return;
  }

  link.print(F("R,"));
  link.println(runState);
  lastMs = now;
  lastState = runState;
}

/* 急停时：立刻断电、舵机停信号、丢弃积压指令、回 D。
 * ⚠ 不要在急停时把舵机回安全角 —— 那也算"仍在移动"。 */
void abortAction() {
  motorOff();
  curCmd = C_STOP;
  curSpeed = 0;
  digitalWrite(SERVO_PIN, LOW);
  servoAngle = -1;
  drainLink();
  sendDone();
}

/* ============================================================================
 * 突击 A：冲 -> 抬铲 -> 落铲 -> 后退
 * ========================================================================== */
void doAttack() {
  Serial.println(F("  >> 突击 A"));
  motorAhead(CHARGE_SPEED);
  if (!waitAbort(CHARGE_MS)) { abortAction(); return; }

  // 抬铲瞬间降驱动电流：舵机+电机同时满载最容易掉压复位
  motorAhead(LIFT_DRIVE_SPEED);
  if (!setServo(SERVO_ATTACK_UP, LIFT_MS)) { abortAction(); return; }
  // 落铲时恢复推力，继续把对手顶住
  motorAhead(CHARGE_SPEED);
  if (!setServo(SERVO_SAFE_ANGLE, DROP_MS)) { abortAction(); return; }

  motorBack(RETREAT_SPEED);
  if (!waitAbort(RETREAT_MS)) { abortAction(); return; }
  motorOff();
  if (!waitAbort(RETREAT_STOP_MS)) { abortAction(); return; }

  curCmd = C_STOP;
  curSpeed = 0;
  drainLink();
  sendDone();
}

/* ============================================================================
 * 脱困 E：抬铲 -> 停顿 -> 长后退 -> 回落（全程不前进）
 * ========================================================================== */
void doEscape() {
  Serial.println(F("  >> 脱困 E"));
  motorOff();
  if (!setServo(SERVO_ATTACK_UP, ESCAPE_LIFT_MS)) { abortAction(); return; }
  if (!waitAbort(ESCAPE_LIFT_HOLD_MS)) { abortAction(); return; }

  motorBack(ESCAPE_BACK_SPEED);
  if (!waitAbort(ESCAPE_BACK_MS)) { abortAction(); return; }
  motorOff();

  if (!setServo(SERVO_SAFE_ANGLE, DROP_MS)) { abortAction(); return; }

  curCmd = C_STOP;
  curSpeed = 0;
  drainLink();
  sendDone();
}

/* ============================================================================
 * 后退重扫 V：后退 -> 停
 * ========================================================================== */
void doRetreatScan() {
  Serial.println(F("  >> 后退重扫 V"));
  motorBack(RETREAT_SCAN_SPEED);
  if (!waitAbort(RETREAT_SCAN_MS)) { abortAction(); return; }
  motorOff();

  curCmd = C_STOP;
  curSpeed = 0;
  drainLink();
  sendDone();
}

/* ============================================================================
 * 推土 P：铲子保持当前角度，持续前推 ms 毫秒
 * ========================================================================== */
void doPush(unsigned int ms) {
  if (ms < 60)   ms = 60;
  if (ms > PUSH_MAX_MS) ms = PUSH_MAX_MS;

  Serial.print(F("  >> 推土 P,"));
  Serial.println(ms);

  motorAhead(PUSH_SPEED);
  if (!waitAbort(ms)) { abortAction(); return; }
  motorOff();

  curCmd = C_STOP;
  curSpeed = 0;
  drainLink();
  sendDone();
}

/* ============================================================================
 * 翻身 T：慢抬 150->40，再慢落 40->150（约 1.5 秒）
 * ========================================================================== */
void doFlip() {
  Serial.println(F("  >> 翻身 T"));
  motorOff();
  curCmd = C_STOP;
  curSpeed = 0;

  for (int i = 0; i <= 11; i++) {
    if (!servoTo(150 - i * 10, FLIP_STEP_MS, true)) { abortAction(); return; }
  }
  if (!waitAbort(80)) { abortAction(); return; }
  for (int i = 0; i <= 11; i++) {
    if (!servoTo(40 + i * 10, FLIP_STEP_MS, true)) { abortAction(); return; }
  }
  if (!servoTo(SERVO_SAFE_ANGLE, FLIP_STEP_MS, true)) { abortAction(); return; }

  drainLink();
  sendDone();
}

/* 反向翻身 Q：和 T 相反的摆臂顺序。
 * 被对手铲翻后，T 一次没翻回来就自动换 Q 再试，避免一直躺平。
 */
void doFlipReverse() {
  Serial.println(F("  >> 反向翻身 Q"));
  motorOff();
  curCmd = C_STOP;
  curSpeed = 0;

  for (int i = 0; i <= 11; i++) {
    if (!servoTo(40 + i * 10, FLIP_STEP_MS, true)) { abortAction(); return; }
  }
  if (!waitAbort(80)) { abortAction(); return; }
  for (int i = 0; i <= 11; i++) {
    if (!servoTo(150 - i * 10, FLIP_STEP_MS, true)) { abortAction(); return; }
  }
  if (!servoTo(SERVO_SAFE_ANGLE, FLIP_STEP_MS, true)) { abortAction(); return; }

  drainLink();
  sendDone();
}

/* ========================== 指令解析 ========================== */
char    buf[16];
uint8_t blen = 0;
const int BAD_LINE_LIMIT = 10;
int  badLineCount = 0;
unsigned long lastByteMs = 0;

void rejectLine(const char* why) {
  badLineCount++;
  if (badLineCount <= 3) {
    Serial.print(F("[拒绝] "));
    Serial.print(buf);
    Serial.print(F("  ("));
    Serial.print(why);
    Serial.println(F(")"));
  }
  if (badLineCount >= BAD_LINE_LIMIT) {
    badLineCount = 0;
    Serial.println(F("[故障] 连续非法数据 -> 线路异常，停车"));
    applyCmd(C_STOP, 0);
  }
}

void handleLine() {
  buf[blen] = '\0';
  int lineLen = blen;
  blen = 0;
  if (buf[0] == '\0') return;

  char c = buf[0];
  if (c >= 'a' && c <= 'z') c = c - 'a' + 'A';

  int val = -1;
  char* comma = strchr(buf, ',');

  // 合法格式只有两种：单字符指令，或 字母+逗号+数字
  if (comma != NULL) {
    if ((comma - buf) != 1) { rejectLine("逗号位置"); return; }
    char* p = comma + 1;
    if (*p == '\0') { rejectLine("缺数字"); return; }
    while (*p) {
      if (*p < '0' || *p > '9') { rejectLine("数字非法"); return; }
      p++;
    }
    val = atoi(comma + 1);
    // P 允许 0~2000ms；其它指令允许 0~2000 后再由 applyCmd 钳到 255
    if (val < 0 || val > 2000) { rejectLine("数值越界"); return; }
  } else {
    if (lineLen != 1) { rejectLine("长度"); return; }
  }

  if (c != 'S' && c != 'F' && c != 'B' && c != 'L' && c != 'R' &&
      c != 'G' && c != 'H' && c != 'A' && c != 'E' && c != 'V' &&
      c != 'T' && c != 'Q' && c != 'P') {
    rejectLine("未知命令字");
    return;
  }

  lastCmdMs = millis();
  badLineCount = 0;

  switch (c) {
    case 'S':
      applyCmd(C_STOP, 0);
      break;
    case 'F':
      applyCmd(C_FWD, (val < 0) ? DEF_SPEED_FWD : val);
      break;
    case 'B':
      applyCmd(C_BACK, (val < 0) ? DEF_SPEED_BACK : val);
      break;
    case 'L':
      applyCmd(C_LEFT, (val < 0) ? DEF_SPEED_TURN : val);
      break;
    case 'R':
      applyCmd(C_RIGHT, (val < 0) ? DEF_SPEED_TURN : val);
      break;
    case 'G':
      applyCmd(C_ARC_L, (val < 0) ? DEF_SPEED_ARC : val);
      break;
    case 'H':
      applyCmd(C_ARC_R, (val < 0) ? DEF_SPEED_ARC : val);
      break;
    case 'A':
      doAttack();
      break;
    case 'E':
      doEscape();
      break;
    case 'V':
      doRetreatScan();
      break;
    case 'T':
      doFlip();
      break;
    case 'Q':
      doFlipReverse();
      break;
    case 'P':
      doPush((val < 0) ? PUSH_DEFAULT_MS : (unsigned int)val);
      break;
    default:
      break;
  }
}

void readLink() {
  while (link.available()) {
    char c = link.read();
    lastByteMs = millis();
    if (c == '\n' || c == '\r') {
      if (blen > 0) handleLine();
    } else if (blen < sizeof(buf) - 1) {
      buf[blen++] = c;
    } else {
      blen = 0;   // 溢出：整行丢弃
    }
  }
  // 半截数据超时复位，防止断帧和下一帧粘在一起
  if (blen > 0 && (millis() - lastByteMs) > 50) {
    blen = 0;
  }
}

/* ============================ 运行状态 ============================ */
void updateRunState(int a4) {
  static bool armed = false;
  static bool lowStarted = false;
  static bool highStarted = false;
  static unsigned long lowSince = 0;
  static unsigned long highSince = 0;

  if (ALWAYS_RUN) {
    runState = 1;
    armed = true;
    return;
  }

  bool active = (a4 == A4_ACTIVE_LEVEL);

  // 上电保险：先看到稳定低电平，才承认后面的高电平是"开始"
  if (!armed) {
    if (!active) {
      if (!lowStarted) {
        lowStarted = true;
        lowSince = millis();
      }
      if (millis() - lowSince >= A4_ARM_MS) {
        armed = true;
      }
    } else {
      lowStarted = false;
      lowSince = 0;
    }
    runState = 0;
    return;
  }

  if (active) {
    if (!highStarted) {
      highStarted = true;
      highSince = millis();
    }
    if (millis() - highSince >= A4_START_DEBOUNCE_MS) {
      if (runState == 0) {
        lastCmdMs = millis();   // 防止刚启动就被判失联
      }
      runState = 1;
    }
  } else {
    highStarted = false;
    highSince = 0;
    runState = 0;
  }
}

/* ============================ setup ============================ */
void setup() {
  // 不调用 rcReceiver.init()：它会 Wire.begin() 并占用 A4/A5 上拉，
  // 还会在部分板型上 while(!Serial) 卡住。这里只要引脚定义。
  Serial.begin(9600);
  pinMode(A4, A4_PIN_MODE);
  link.begin(9600);          // 先起软串口，舵机初始化里会顺手清 RX 缓冲

  pinMode(rcReceiver.digitalPinB, OUTPUT);
  pinMode(rcReceiver.digitalPinC, OUTPUT);
  analogWrite(rcReceiver.pwmPinB, 0);
  digitalWrite(rcReceiver.digitalPinB, LOW);
  analogWrite(rcReceiver.pwmPinC, 0);
  digitalWrite(rcReceiver.digitalPinC, LOW);

  servoInitSafe();          // 上电回安全角，之后 D10 低电平绝不自己动

  lastCmdMs = millis();
  reportStatus(true);       // 先告诉 OpenMV：现在是停止状态

  Serial.println();
  Serial.println(F("================================================"));
  Serial.println(F(" BOXBOT MAX 20261202 READY"));
  Serial.println(TRAIN_MODE ? F("   模式: 训练") : F("   模式: 比赛"));
  Serial.println(F("   F/B/L/R 运动  G/H 弧线  A突击 E脱困"));
  Serial.println(F("   V后退重扫 T翻身 P推土 S停"));
  Serial.print(F("   超时停车 "));
  Serial.print(CMD_TIMEOUT_MS);
  Serial.println(F("ms"));
  Serial.print(F("   冲速 "));
  Serial.print(CHARGE_SPEED);
  Serial.print(F("  推土 "));
  Serial.print(PUSH_SPEED);
  Serial.print(F("  急停检测: "));
  Serial.println(ALWAYS_RUN ? "关闭(ALWAYS_RUN)" : "开");
  Serial.println(F("================================================"));
  Serial.println();
}

/* ============================ 状态打印 ============================ */
void printStatus(int a4) {
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint <= 1000) return;
  lastPrint = millis();

  Serial.print(F("  ["));
  Serial.print(runState ? F("运行") : F("停止"));
  Serial.print(F("] A4="));
  Serial.print(a4);
  Serial.print(F(" 状态="));
  Serial.print(cmdName(curCmd));
  Serial.print(F(" 速度="));
  Serial.print(curSpeed);
  Serial.print(F(" 空闲="));
  Serial.print(millis() - lastCmdMs);
  Serial.print(F("ms 舵机="));
  Serial.println(servoAngle);
}

/* ============================ loop ============================
 * 顺序：先判断能不能动，再决定听不听指令。
 * 停止状态下连串口都不读，噪声永远进不了电机。
 * ============================================================ */
void loop() {
  int a4 = digitalRead(A4);
  updateRunState(a4);
  reportStatus(false);

  if (runState == 0) {
    applyCmd(C_STOP, 0);
    drainLink();
    printStatus(a4);
    return;
  }

  readLink();

  if (millis() - lastCmdMs > CMD_TIMEOUT_MS) {
    if (curCmd != C_STOP) {
      Serial.println(F("[安全] 超时无指令 -> 停车"));
    }
    applyCmd(C_STOP, 0);
  }

  printStatus(a4);
}
