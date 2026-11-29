/* ============================================================================
 * ★ 赛场设置：只改第 54 行  const int AUTO_START = 0;
 *   0 = 等裁判遥控 A4 高电平启动（比赛）；1 = 上电就跑（台架测试）
 * ========================================================================== */
/*
 * ============================================================================
 * BOXBOT 运动执行（Arduino UNO）· 非阻塞突击版
 * ----------------------------------------------------------------------------
 * 版本    : 20261129_AI_MAX6
 * 配套    : OpenMV / BoxBot_OpenMV.py（最强进攻版）
 * 开发板  : Arduino UNO (ATmega328P)
 *
 * 【分工】
 *   OpenMV 负责看和判断，这边只负责执行：电机、舵机、动作时序。
 *
 * 【接线】
 *   D2 -> OpenMV TX      D3 -> OpenMV RX   （软串口 19200）
 *   D10 -> 舵机信号线
 *   A4  -> 遥控启动信号（AUTO_START = 0 时用）
 *   电机 B 通道 = D5/D4，C 通道 = D6/D7
 *
 * 【串口协议】（每行一条，\n 结尾）
 *   S            停止
 *   F[,速度]     前进，默认 220
 *   B[,速度]     后退，默认 200
 *   L[,速度]     原地左转，默认 120
 *   R[,速度]     原地右转，默认 120
 *   G[,速度]     弧线左前（内轮慢、外轮快），默认 170
 *   H[,速度]     弧线右前（内轮慢、外轮快），默认 170
 *   A            突击一次：冲 -> 抬铲 -> 落铲 -> 推（不再自动后退）
 *   E            脱困一次：抬铲 -> 长后退（不前进）
 *   V            后退重扫一次：后退固定距离 -> 停车，让 OpenMV 重新扫描
 *   T            翻身一次：慢抬 150 -> 40，再慢落 40 -> 150
 *
 * 【本版关键改动】
 *   1. A 改为非阻塞状态机，不再用 delay 堵死串口，动作完立刻响应下一条指令
 *   2. A 结尾改成“继续前推”，持续压制；打不出效果由 OpenMV 发 E 脱离
 *   3. 突击/脱困期间短暂没有心跳也不会误判失联，动作结束后照常超时停车
 *   4. 遥控急停 / 收到 S 可以随时打断突击，安全优先
 *   5. 新增 V：长时间没进展或贴住半透明白边界时，后退一段再重新扫描
 *   6. 新增 G/H：弧线绕侧，让 OpenMV 能像人一样斜着绕过去再突袭
 * ============================================================================
 */

#include <SoftwareSerial.h>
#include "src/Servo/Servo.h"
#include "src/RcReceiver/RcReceiver.h"

/* ======================= 启动方式 =======================
 * AUTO_START = 0 ：比赛用。A4 = 1 才允许动，A4 = 0 立即停车。
 *                  裁判遥控给出高电平后，机器人自己全自主运行。
 * AUTO_START = 1 ：调试用。不需要遥控，上电 OpenMV 发指令就动。
 * ====================================================== */
const int AUTO_START = 1;

/* ======================= 测试模式 =======================
 * TEST_MODE = 1 ：超时放宽到 5000ms
 * TEST_MODE = 0 ：比赛用，400ms 无指令即停车
 * ====================================================== */
const int TEST_MODE = 0;

/* ============================ 可调参数 ============================ */

const unsigned int TIMEOUT_COMPETITION = 400;
const unsigned int TIMEOUT_TEST        = 5000;
const unsigned int CMD_TIMEOUT_MS = (TEST_MODE ? TIMEOUT_TEST : TIMEOUT_COMPETITION);

/* ---- 舵机 ---- */
const int  SERVO_PIN        = 10;
const int  SERVO_SAFE_ANGLE = 150;   // 平时/落铲角度
const int  SERVO_ATTACK_UP  = 60;    // 抬铲角度

/* ★ 换舵机后方向反了只改这里：false 正常 / true 镜像 */
const bool SERVO_REVERSE = true;

/* ---- 突击时序（总时长约 760ms）----
 * 冲 CHARGE_MS -> 抬铲 LIFT_MS -> 落铲 DROP_MS -> 推 PUSH_MS
 *   · 还没撞上就抬铲   -> CHARGE_MS 加到 250~300
 *   · 撞上了来不及抬   -> CHARGE_MS 减到 120~150
 *   · 抬不起来         -> LIFT_MS 加到 220~260
 *   · 推得不够狠       -> PUSH_MS 加到 350~400
 * ⚠ 改完要把 OpenMV 的 ATTACK_HOLD_MS 一起加大（要大于总时长）
 */
const unsigned int CHARGE_MS = 200;
const unsigned int LIFT_MS   = 170;
const unsigned int DROP_MS   = 130;
const unsigned int PUSH_MS   = 300;

/* ---- 脱困时序（总时长约 950ms）----
 * 抬铲 -> 长后退 -> 落铲
 *   · 退不下来 -> ESCAPE_BACK_MS 加到 800
 *   · 推不动   -> ESCAPE_BACK_SPEED 提到 240~255
 */
const unsigned int ESCAPE_LIFT_MS      = 180;
const unsigned int ESCAPE_LIFT_HOLD_MS = 100;
const unsigned int ESCAPE_BACK_MS      = 650;
const int          ESCAPE_BACK_SPEED   = 245;

/* ---- 弧线绕侧（G/H，边走边转）----
 * 内轮 = 外轮 * ARC_INNER_PCT%，用来斜着绕到对手侧面/后面。
 *   · 弧线太直、绕不过去 -> 把 ARC_INNER_PCT 降到 30~40
 *   · 弧线太弯、原地打转 -> 把 ARC_INNER_PCT 提到 55~65
 */
const int DEF_SPEED_ARC = 170;
const int ARC_INNER_PCT = 40;

/* ---- 后退重扫（总时长约 800ms）----
 * OpenMV 判定“长时间没进展”或“贴住半透明白边界”时发 V：
 * 后退一段 -> 停车，让 OpenMV 重新扫描。
 *   · 还退不出边界 -> RETREAT_MS 加到 1000~1200
 *   · 退得太远、丢视野 -> RETREAT_MS 减到 500~600
 */
const unsigned int RETREAT_MS    = 800;
const int          RETREAT_SPEED = 215;

/* ---- 翻身每一步保持 ---- */
const unsigned int FLIP_STEP_MS = 70;

/* ---- 默认速度（OpenMV 带速度时以它为准）---- */
const int DEF_SPEED_FWD  = 240;
const int DEF_SPEED_BACK = 200;
const int DEF_SPEED_TURN = 130;

/* ============================ 对象 ============================ */
SoftwareSerial link(2, 3);
RcReceiver rcReceiver(4);
Servo servo;

/* ============================ 执行状态 ============================ */
enum Cmd { C_STOP = 0, C_FWD, C_BACK, C_LEFT, C_RIGHT, C_ARC_L, C_ARC_R };
Cmd  curCmd   = C_STOP;
int  curSpeed = 0;
int  servoAngle = -1;
unsigned long lastCmdMs = 0;
bool gotCmd = false;          // 是否已收到 OpenMV 的第一条指令（用于停止发 GO）

/* 非阻塞动作相位 */
enum Phase {
  PH_NONE = 0,
  PH_ATK_CHARGE, PH_ATK_LIFT, PH_ATK_DROP, PH_ATK_PUSH,
  PH_ESC_LIFT, PH_ESC_BACK, PH_ESC_DOWN,
  PH_RETREAT
};
Phase phase = PH_NONE;
unsigned long phaseMs = 0;

bool busy() {
  return phase != PH_NONE;
}

const __FlashStringHelper* cmdName(Cmd c) {
  switch (c) {
    case C_FWD:    return F("FWD");
    case C_BACK:   return F("BACK");
    case C_LEFT:   return F("LEFT");
    case C_RIGHT:  return F("RIGHT");
    case C_ARC_L:  return F("ARC-L");
    case C_ARC_R:  return F("ARC-R");
    default:       return F("STOP");
  }
}

/* ======================== 舵机 ========================
 * Servo 库硬件定时器持续输出脉冲，writeMicroseconds 后不需要再刷。
 * SERVO_REVERSE = true 时做镜像（180 - 角度）。
 */
int servoPulse(int angle) {
  if (angle < 0)   angle = 0;
  if (angle > 180) angle = 180;
  if (SERVO_REVERSE) angle = 180 - angle;
  return angle * 11 + 500;
}

void servoTo(int angle, unsigned int holdMs) {
  servo.writeMicroseconds(servoPulse(angle));
  servoAngle = angle;         // 记录逻辑角度
  if (holdMs) delay(holdMs);
}

/* ======================== 底层电机原语 ========================
 *   motorAhead : B=HIGH C=LOW
 *   motorBack  : B=LOW  C=HIGH
 *   motorLeft  : B=HIGH C=HIGH
 *   motorRight : B=LOW  C=LOW
 * 某个方向反了，只对调对应函数里的 HIGH/LOW。
 */
void motorAhead(int s) {
  analogWrite(rcReceiver.pwmPinB, s); digitalWrite(rcReceiver.digitalPinB, HIGH);
  analogWrite(rcReceiver.pwmPinC, s); digitalWrite(rcReceiver.digitalPinC, LOW);
}
void motorBack(int s) {
  analogWrite(rcReceiver.pwmPinB, s); digitalWrite(rcReceiver.digitalPinB, LOW);
  analogWrite(rcReceiver.pwmPinC, s); digitalWrite(rcReceiver.digitalPinC, HIGH);
}
void motorLeft(int s) {
  analogWrite(rcReceiver.pwmPinB, s); digitalWrite(rcReceiver.digitalPinB, HIGH);
  analogWrite(rcReceiver.pwmPinC, s); digitalWrite(rcReceiver.digitalPinC, HIGH);
}
void motorRight(int s) {
  analogWrite(rcReceiver.pwmPinB, s); digitalWrite(rcReceiver.digitalPinB, LOW);
  analogWrite(rcReceiver.pwmPinC, s); digitalWrite(rcReceiver.digitalPinC, LOW);
}
/* 弧线左前：右轮全速、左轮慢速（P4/P5 接线换了就镜像这两段） */
void motorArcLeft(int s) {
  int inner = s * ARC_INNER_PCT / 100;
  analogWrite(rcReceiver.pwmPinB, s);     digitalWrite(rcReceiver.digitalPinB, HIGH);
  analogWrite(rcReceiver.pwmPinC, inner); digitalWrite(rcReceiver.digitalPinC, LOW);
}
/* 弧线右前：左轮全速、右轮慢速 */
void motorArcRight(int s) {
  int inner = s * ARC_INNER_PCT / 100;
  analogWrite(rcReceiver.pwmPinB, inner); digitalWrite(rcReceiver.digitalPinB, HIGH);
  analogWrite(rcReceiver.pwmPinC, s);     digitalWrite(rcReceiver.digitalPinC, LOW);
}
void motorOff() {
  analogWrite(rcReceiver.pwmPinB, 0);
  analogWrite(rcReceiver.pwmPinC, 0);
}

void drainLink() {
  while (link.available()) link.read();
}

/* 执行运动指令：动作进行中不接管电机 */
void applyCmd(Cmd c, int spd) {
  if (busy()) return;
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

/* ============================================================================
 * 突击（A）：冲 -> 抬铲 -> 落铲 -> 推
 * 非阻塞：每个阶段只判断时间，loop 照常读串口、照常响应急停。
 * ========================================================================== */
void startAttack() {
  curCmd = C_STOP;
  curSpeed = 0;
  motorAhead(255);
  phase = PH_ATK_CHARGE;
  phaseMs = millis();
}

void startEscape() {
  curCmd = C_STOP;
  curSpeed = 0;
  motorOff();
  servoTo(SERVO_ATTACK_UP, 0);
  phase = PH_ESC_LIFT;
  phaseMs = millis();
}

/* 后退重扫（V）：直接后退一段，时间到停车 */
void startRetreat() {
  curCmd = C_STOP;
  curSpeed = 0;
  motorBack(RETREAT_SPEED);
  phase = PH_RETREAT;
  phaseMs = millis();
}

void finishPhase() {
  phase = PH_NONE;
  curCmd = C_STOP;
  curSpeed = 0;
  motorOff();
  drainLink();          // 丢掉动作期间积压的旧指令
}

/* 急停/收到 S：立即打断动作 */
void abortPhase() {
  phase = PH_NONE;
  curCmd = C_STOP;
  curSpeed = 0;
  motorOff();
  servoTo(SERVO_SAFE_ANGLE, 0);
  drainLink();
}

void updatePhase() {
  unsigned long el = millis() - phaseMs;
  switch (phase) {
    case PH_ATK_CHARGE:
      if (el >= CHARGE_MS) {
        servoTo(SERVO_ATTACK_UP, 0);
        phase = PH_ATK_LIFT;
        phaseMs = millis();
      }
      break;

    case PH_ATK_LIFT:
      if (el >= LIFT_MS) {
        servoTo(SERVO_SAFE_ANGLE, 0);
        phase = PH_ATK_DROP;
        phaseMs = millis();
      }
      break;

    case PH_ATK_DROP:
      if (el >= DROP_MS) {
        motorAhead(255);          // 落铲后继续顶，持续压制
        phase = PH_ATK_PUSH;
        phaseMs = millis();
      }
      break;

    case PH_ATK_PUSH:
      if (el >= PUSH_MS) {
        finishPhase();
      }
      break;

    case PH_ESC_LIFT:
      if (el >= ESCAPE_LIFT_MS) {
        motorBack(ESCAPE_BACK_SPEED);
        phase = PH_ESC_BACK;
        phaseMs = millis();
      }
      break;

    case PH_ESC_BACK:
      if (el >= ESCAPE_BACK_MS) {
        motorOff();
        servoTo(SERVO_SAFE_ANGLE, 0);
        phase = PH_ESC_DOWN;
        phaseMs = millis();
      }
      break;

    case PH_ESC_DOWN:
      if (el >= ESCAPE_LIFT_HOLD_MS) {
        finishPhase();
      }
      break;

    case PH_RETREAT:
      if (el >= RETREAT_MS) {
        finishPhase();
      }
      break;

    default:
      break;
  }
}

/* ============================================================================
 * 翻身（T）：阻塞约 1.7 秒。OpenMV 此时也在静默，互不干扰。
 * ========================================================================== */
void doFlip() {
  Serial.println(F("  >> 翻身：慢抬 150->40，再慢落 40->150"));
  motorOff();
  curCmd = C_STOP;
  curSpeed = 0;

  for (int i = 0; i <= 11; i++) {
    servoTo(150 - i * 10, FLIP_STEP_MS);
  }
  delay(80);
  for (int i = 0; i <= 11; i++) {
    servoTo(40 + i * 10, FLIP_STEP_MS);
  }
  servoTo(SERVO_SAFE_ANGLE, FLIP_STEP_MS);
  drainLink();
}

/* ========================== 指令解析 ========================== */
char    buf[16];
uint8_t blen = 0;

void handleLine() {
  buf[blen] = '\0';
  blen = 0;
  if (buf[0] == '\0') return;
  gotCmd = true;

  char c = buf[0];
  if (c >= 'a' && c <= 'z') c = c - 'a' + 'A';

  int spd = -1;
  char* comma = strchr(buf, ',');
  if (comma != NULL) spd = atoi(comma + 1);

  lastCmdMs = millis();     // 任何一行都算心跳

  // 动作进行中：只接受 S（急停），其它忽略
  if (busy()) {
    if (c == 'S') {
      Serial.println(F("[急停] 打断当前动作"));
      abortPhase();
    }
    return;
  }

  switch (c) {
    case 'S':
      applyCmd(C_STOP, 0);
      break;

    case 'F':
      spd = (spd < 0) ? DEF_SPEED_FWD : spd;
      applyCmd(C_FWD, spd);
      break;

    case 'B':
      spd = (spd < 0) ? DEF_SPEED_BACK : spd;
      applyCmd(C_BACK, spd);
      break;

    case 'L':
      spd = (spd < 0) ? DEF_SPEED_TURN : spd;
      applyCmd(C_LEFT, spd);
      break;

    case 'R':
      spd = (spd < 0) ? DEF_SPEED_TURN : spd;
      applyCmd(C_RIGHT, spd);
      break;

    case 'G':
      spd = (spd < 0) ? DEF_SPEED_ARC : spd;
      applyCmd(C_ARC_L, spd);
      break;

    case 'H':
      spd = (spd < 0) ? DEF_SPEED_ARC : spd;
      applyCmd(C_ARC_R, spd);
      break;

    case 'A':
      Serial.println(F("  >> 突击 A"));
      startAttack();
      break;

    case 'E':
      Serial.println(F("  >> 脱困 E"));
      startEscape();
      break;

    case 'V':
      Serial.println(F("  >> 后退重扫 V"));
      startRetreat();
      break;

    case 'T':
      doFlip();
      break;

    default:
      break;     // 未知指令忽略，但仍算心跳
  }
}

void readLink() {
  while (link.available()) {
    char c = link.read();
    if (c == '\n' || c == '\r') {
      if (blen > 0) handleLine();
    } else if (blen < sizeof(buf) - 1) {
      buf[blen++] = c;
    } else {
      blen = 0;
    }
  }
}

/* ============================ setup ============================ */
void setup() {
  Serial.begin(9600);
  pinMode(A4, INPUT);
  rcReceiver.init(9600);

  pinMode(rcReceiver.digitalPinB, OUTPUT);
  pinMode(rcReceiver.digitalPinC, OUTPUT);
  analogWrite(rcReceiver.pwmPinB, 0);
  digitalWrite(rcReceiver.digitalPinB, LOW);
  analogWrite(rcReceiver.pwmPinC, 0);
  digitalWrite(rcReceiver.digitalPinC, LOW);

  servo.attach(SERVO_PIN);
  servo.writeMicroseconds(servoPulse(SERVO_SAFE_ANGLE));
  servoAngle = SERVO_SAFE_ANGLE;
  delay(400);

  link.begin(19200);
  lastCmdMs = millis();

  Serial.println();
  Serial.println(F("================================================"));
  Serial.println(F(" READY  非阻塞突击版 20261129_AI_MAX6"));
  Serial.println(F("   F前进 B后退 L左转 R右转 G/H弧线绕侧 A突击 E脱困 V后退重扫 T翻身 S停"));
  Serial.print(F("   超时停车 = ")); Serial.print(CMD_TIMEOUT_MS); Serial.println(F("ms"));
  Serial.println(F("================================================"));
  Serial.println();
}

/* ============================ loop ============================ */
void loop() {
  readLink();

  static bool started = false;
  static unsigned long goStartMs = 0;
  static unsigned long lastGoMs = 0;

  int a4 = digitalRead(A4);
  bool startAllowed = (AUTO_START != 0) || (a4 == 1);

  // 裁判启动：A4 上升沿后，通过 D3 给 OpenMV 发 GO。
  // 连发 1.5 秒，防止 OpenMV 上电晚/丢第一帧。
  if (startAllowed && !started) {
    started = true;
    goStartMs = millis();
    lastGoMs = 0;
    gotCmd = false;
    Serial.println(F("[START] GO -> OpenMV"));
  } else if (!startAllowed && started) {
    started = false;
    gotCmd = false;
  }
  // 每 300ms 发一次 GO，直到收到 OpenMV 的第一条指令。
  // 给 OpenMV 足够的启动/摄像头初始化时间，最长发 8 秒。
  if (started && !gotCmd && millis() - goStartMs < 8000 &&
      millis() - lastGoMs >= 300) {
    lastGoMs = millis();
    link.println("GO");
  }

  bool rcStop = (AUTO_START == 0) && (a4 == 0);

  if (rcStop && busy()) {
    abortPhase();
  }

  if (busy()) {
    updatePhase();
  }

  bool linkLost = (millis() - lastCmdMs > CMD_TIMEOUT_MS);

  // 动作进行中不按超时停车：OpenMV 在突击/脱困期间本来就是静默的。
  // 动作结束后仍会正常超时停车，链路真断了也不会一直跑。
  if (!busy() && (rcStop || linkLost)) {
    if (curCmd != C_STOP) {
      Serial.println(F("[安全] 超时或遥控停止 -> 停车"));
    }
    applyCmd(C_STOP, 0);
    if (rcStop) drainLink();
  }

  static unsigned long lastPrint = 0;
  if (millis() - lastPrint > 1000) {
    lastPrint = millis();
    Serial.print(F("  状态: "));
    Serial.print(cmdName(curCmd));
    Serial.print(F(" 速度=")); Serial.print(curSpeed);
    Serial.print(F(" 相位=")); Serial.print((int)phase);
    Serial.print(F(" 空闲=")); Serial.print(millis() - lastCmdMs);
    Serial.print(F("ms 舵机=")); Serial.println(servoAngle);
  }
}
