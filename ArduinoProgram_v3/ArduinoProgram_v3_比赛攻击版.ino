/*
 * ============================================================================
 * BOXBOT 运动执行（Arduino UNO）· 比赛攻击版 v3
 * ----------------------------------------------------------------------------
 * 版本    : 20261201_v3_比赛攻击版
 * 配套    : 识别程序_v3_比赛攻击版_20261201.py
 * 开发板  : Arduino UNO (ATmega328P)
 *
 * 【本版设计要点】
 *   1) 纯软件脉宽驱动舵机（不用任何定时器）—— 解决“不该动时舵机偶尔抬一下 /
 *      抬铲电流大导致复位”，这是之前撞坏铲子的隐性原因之一。
 *   2) ★ 保护铲子：突击前冲速度 CHARGE_SPEED 限速（实战 205，不满速 255），
 *      抬铲->落铲->后退一气呵成，不在对方车顶硬磨。
 *   3) ★ G/H 弧线绕侧 + V 后退重扫，配合 OpenMV 的围堵与脱身战术。
 *   4) ★ TRAIN_MODE 一键切换：训练更慢更轻，实战更积极但依然限速。
 *   5) ★ 严格执行顺序 + 串口严格校验：噪声数据永远进不了电机。
 *   6) 比赛合规：ALWAYS_RUN 关联 TRAIN_MODE —— 实战时由 A4 遥控启动/急停，
 *      裁判按安全键后能立刻停车（3 秒内停下的要求）。
 *
 * 【接线】
 *   D2 -> OpenMV TX      D3 -> OpenMV RX   （软串口 9600）
 *   D10 -> 舵机信号线                        （纯软件脉宽，平时低电平）
 *   A4  -> 遥控启动信号（ALWAYS_RUN=false 时用）
 *   电机 B 通道 = D5/D4，C 通道 = D6/D7
 *
 * ⚠ 舵机强烈建议独立供电 5~6V / 2A 以上，并与 UNO 共地。
 *   快抬铲电流冲击大，用 UNO 的 5V 容易掉压复位，改代码解决不了。
 *
 * 【串口协议】OpenMV 发来的指令，每行一条，\n 结尾，9600
 *   S            停止
 *   F[,速度]     前进 默认 DEF_SPEED_FWD
 *   B[,速度]     后退 默认 DEF_SPEED_BACK
 *   L[,速度]     原地左转 默认 DEF_SPEED_TURN
 *   R[,速度]     原地右转 默认 DEF_SPEED_TURN
 *   G[,速度]     弧线左前（内轮慢）默认 DEF_SPEED_ARC
 *   H[,速度]     弧线右前（内轮慢）默认 DEF_SPEED_ARC
 *   A            突击一次（冲 -> 抬铲 -> 落铲 -> 后退）
 *   E            脱困一次（抬铲 -> 长后退，全程不前进）
 *   V            后退重扫（短后退 -> 停车）
 *   T            翻身一次（慢抬 150->40，再慢落 40->150）
 *
 * 【安全机制】
 *   1) 失联停车：超过 CMD_TIMEOUT_MS 没收到任何指令 → 自动停车。
 *   2) 遥控急停：ALWAYS_RUN=false 时 A4 无效电平 → 立即停车并清空积压指令。
 *   3) 严格校验：只认 S/F/B/L/R/G/H/A/E/V/T 及「字母,数字」，连续 10 条
 *      非法数据判定线路故障并停车。
 * ============================================================================
 */

#include <SoftwareSerial.h>
#include "src/RcReceiver/RcReceiver.h"

/* ======================= 运行模式 =======================
 * 与 OpenMV 的 RUN_MODE 对应：
 *   TRAIN_MODE = true  ：训练（透明围挡+黑柱）。整体更慢、冲得更轻，护铲。
 *   TRAIN_MODE = false ：实战（正式白围挡）。更积极，但冲撞仍限速。
 * 默认 false = 实战。
 * ====================================================== */
const bool TRAIN_MODE = false;

/* ======================= 启动方式 =======================
 * ALWAYS_RUN = true  ：上电就跑（台架/训练不接遥控器时用）
 * ALWAYS_RUN = false ：由 A4 遥控启动（比赛推荐，能实现裁判急停）
 * 默认跟随模式：训练=自动跑；实战=等 A4 遥控（合规）。
 * 若实战想不接遥控器台架测试，把下面单独改成 true。
 * ====================================================== */
const bool ALWAYS_RUN = TRAIN_MODE;
const int  A4_ACTIVE_LEVEL = HIGH;   // 锁存型遥控：按下输出高电平=启动
const int  A4_PIN_MODE     = INPUT;

int runState = 0;                    // 0=停止 1=运行

/* ======================= 测试模式 =======================
 * TEST_MODE = 1 ：超时放宽到 5000ms（配合慢速测试脚本）
 * TEST_MODE = 0 ：比赛用，400ms 无指令即停车
 * ====================================================== */
const int TEST_MODE = 0;

const unsigned int TIMEOUT_COMPETITION = 400;
const unsigned int TIMEOUT_TEST        = 5000;
const unsigned int CMD_TIMEOUT_MS = (TEST_MODE ? TIMEOUT_TEST : TIMEOUT_COMPETITION);

/* ============================ 舵机参数 ============================ */
const int SERVO_PIN        = 10;
const int SERVO_SAFE_ANGLE = 150;    // 平时/落铲角度（铲子抬起不挡路）
const int SERVO_ATTACK_UP  = 60;     // 抬铲角度

/* 换舵机后方向反了只改这里：false 正常 / true 镜像（新舵机常用 true） */
const bool SERVO_REVERSE = true;

/* ============================ 突击时序 ============================
 * 冲 CHARGE_MS -> 抬铲 LIFT_MS -> 落铲 DROP_MS -> 后退 RETREAT_MS
 * ★ 保护铲子：CHARGE_SPEED 不再用满速 255，训练更低，避免一头撞上去把铲撞断。
 *   · 还没撞上就抬铲       -> CHARGE_MS 加到 220~260
 *   · 撞上了还来不及抬     -> CHARGE_MS 减到 100~140
 *   · 抬不起来             -> LIFT_MS 加到 240~280
 *   · 老是顶太狠怕伤铲     -> CHARGE_SPEED 再降 10~20
 * ⚠ 改完要把 OpenMV 的 ATTACK_HOLD_MS 一起加大（必须大于这里整套耗时）。
 */
const unsigned int CHARGE_MS  = 170;
const unsigned int LIFT_MS    = 220;    // 抬铲保持（旧版 170，留足机械行程）
const unsigned int DROP_MS    = 200;    // 落铲保持
const unsigned int RETREAT_MS = 360;    // 突击后后退时长
const int          CHARGE_SPEED     = (TRAIN_MODE ? 150 : 205);  // ★ 冲的速度（限速护铲）
const int          RETREAT_SPEED    = (TRAIN_MODE ? 175 : 215);  // 突击后后退速度

/* ---- 脱困（E）：抬铲 -> 长后退 ---- */
const unsigned int ESCAPE_LIFT_MS      = 200;
const unsigned int ESCAPE_LIFT_HOLD_MS = 120;
const unsigned int ESCAPE_BACK_MS      = (TRAIN_MODE ? 550 : 650);
const int          ESCAPE_BACK_SPEED   = (TRAIN_MODE ? 195 : 230);

/* ---- 后退重扫（V）：短后退 -> 停车 ---- */
const unsigned int RETREAT_SCAN_MS    = (TRAIN_MODE ? 650 : 800);
const int          RETREAT_SCAN_SPEED = (TRAIN_MODE ? 175 : 215);

/* ---- 弧线绕侧（G/H）：内轮占外轮比例 ---- */
const int DEF_SPEED_ARC  = (TRAIN_MODE ? 150 : 175);
const int ARC_INNER_PCT  = 45;    // 40~65：越小弧线越弯

/* ---- 翻身每一步保持 ---- */
const unsigned int FLIP_STEP_MS = 70;

/* ---- 默认速度（OpenMV 带速度时以它为准，这里只是兜底）---- */
const int DEF_SPEED_FWD  = (TRAIN_MODE ? 160 : 210);
const int DEF_SPEED_BACK = (TRAIN_MODE ? 175 : 200);
const int DEF_SPEED_TURN = (TRAIN_MODE ? 85  : 120);

/* ============================ 对象 ============================ */
SoftwareSerial link(2, 3);
RcReceiver rcReceiver(4);

/* ============================ 执行状态 ============================ */
enum Cmd { C_STOP = 0, C_FWD, C_BACK, C_LEFT, C_RIGHT, C_ARC_L, C_ARC_R };
Cmd  curCmd   = C_STOP;
int  curSpeed = 0;
int  servoAngle = -1;
unsigned long lastCmdMs = 0;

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
 * 平时 D10 保持低电平 → 舵机收不到信号 → 绝对不会自己动。
 * 只有执行动作时，用软件延时连发 20ms 周期脉冲，动作完再拉低。
 * 代价：动作期间阻塞（本来也要等舵机到位）。
 * ========================================================================== */
int servoPulse(int angle) {
  if (angle < 0)   angle = 0;
  if (angle > 180) angle = 180;
  if (SERVO_REVERSE) angle = 180 - angle;   // 反向舵机镜像
  return angle * 11 + 500;                  // 0°->500us  180°->2480us
}

void servoPulseOnce(int pw) {
  digitalWrite(SERVO_PIN, HIGH);
  delayMicroseconds(pw);
  digitalWrite(SERVO_PIN, LOW);
  delayMicroseconds(20000 - pw);
}

void servoTo(int angle, unsigned int holdMs) {
  int pw = servoPulse(angle);
  unsigned long startMs = millis();
  unsigned long lastFeedMs = startMs;
  do {
    servoPulseOnce(pw);
    if (millis() - lastFeedMs >= 100) {   // 顺便刷一下串口，少丢数据
      lastFeedMs = millis();
      while (link.available()) link.read();
    }
  } while (millis() - startMs < holdMs);
  digitalWrite(SERVO_PIN, LOW);            // 动作结束 → 保持静止
  servoAngle = angle;
}

void setServo(int angle, unsigned int holdMs) {
  if (angle == servoAngle) return;
  servoTo(angle, holdMs);
}

void servoInitSafe() {
  pinMode(SERVO_PIN, OUTPUT);
  digitalWrite(SERVO_PIN, LOW);
  servoAngle = -1;
  servoTo(SERVO_SAFE_ANGLE, 400);
  digitalWrite(SERVO_PIN, LOW);
}

/* ======================== 底层电机原语 ========================
 *   motorAhead : B=HIGH C=LOW     motorBack : B=LOW  C=HIGH
 *   motorLeft  : B=HIGH C=HIGH    motorRight: B=LOW  C=LOW
 * 某方向反了，只对调对应函数里的 HIGH/LOW。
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
/* 弧线左前：右轮全速、左轮慢速（内轮） */
void motorArcLeft(int s) {
  int inner = s * ARC_INNER_PCT / 100;
  analogWrite(rcReceiver.pwmPinB, inner); digitalWrite(rcReceiver.digitalPinB, HIGH);
  analogWrite(rcReceiver.pwmPinC, s);     digitalWrite(rcReceiver.digitalPinC, LOW);
}
/* 弧线右前：左轮全速、右轮慢速（内轮） */
void motorArcRight(int s) {
  int inner = s * ARC_INNER_PCT / 100;
  analogWrite(rcReceiver.pwmPinB, s);     digitalWrite(rcReceiver.digitalPinB, HIGH);
  analogWrite(rcReceiver.pwmPinC, inner); digitalWrite(rcReceiver.digitalPinC, LOW);
}
void motorOff() {
  analogWrite(rcReceiver.pwmPinB, 0);
  analogWrite(rcReceiver.pwmPinC, 0);
}

/* 清空串口接收缓冲：长动作期间积压的旧指令直接丢弃，避免“忙完突然乱动”。 */
void drainLink() {
  while (link.available()) link.read();
}

/* 执行运动指令：只有指令/速度真变了才写引脚（心跳重复时不抖）。 */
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

/* ============================================================================
 * 突击一次（A）：冲 -> 抬铲 -> 落铲 -> 后退
 * ★ CHARGE_SPEED 不是满速，保护铲子。
 * ★ 连击/何时脱困交给 OpenMV 决策，这里只把单个动作做干净。
 * ========================================================================== */
void doAttack() {
  Serial.println(F("  >> 突击：冲->抬铲->落->后退"));
  motorAhead(CHARGE_SPEED);
  delay(CHARGE_MS);
  setServo(SERVO_ATTACK_UP, LIFT_MS);
  setServo(SERVO_SAFE_ANGLE, DROP_MS);
  motorBack(RETREAT_SPEED);
  delay(RETREAT_MS);
  motorOff();
  curCmd = C_STOP;
  curSpeed = 0;
  drainLink();
}

/* ============================================================================
 * 脱困（E）：抬铲 -> 停顿 -> 长后退 -> 回落（全程不前进）
 * 用于骑到对方身上/钩住退不下来的场景。
 * ========================================================================== */
void doEscape() {
  Serial.println(F("  >> 脱困：抬铲 -> 长后退（不前进）"));
  motorOff();
  setServo(SERVO_ATTACK_UP, ESCAPE_LIFT_MS);
  delay(ESCAPE_LIFT_HOLD_MS);
  motorBack(ESCAPE_BACK_SPEED);
  delay(ESCAPE_BACK_MS);
  motorOff();
  setServo(SERVO_SAFE_ANGLE, DROP_MS);
  curCmd = C_STOP;
  curSpeed = 0;
  drainLink();
}

/* ============================================================================
 * 后退重扫（V）：后退一段 -> 停车，让 OpenMV 重新扫描。
 * 用于贴住围挡 / 长时间无进展。
 * ========================================================================== */
void doRetreatScan() {
  Serial.println(F("  >> 后退重扫：后退 -> 停"));
  motorBack(RETREAT_SCAN_SPEED);
  delay(RETREAT_SCAN_MS);
  motorOff();
  curCmd = C_STOP;
  curSpeed = 0;
  drainLink();
}

/* ============================================================================
 * 翻身（T）：慢抬 150->40 再慢落 40->150（阻塞约 1.7 秒，OpenMV 此时静默）
 * ========================================================================== */
void doFlip() {
  Serial.println(F("  >> 翻身：慢抬 150->40，再慢落 40->150"));
  motorOff();
  curCmd = C_STOP;
  curSpeed = 0;
  for (int i = 0; i <= 11; i++) servoTo(150 - i * 10, FLIP_STEP_MS);
  delay(80);
  for (int i = 0; i <= 11; i++) servoTo(40 + i * 10, FLIP_STEP_MS);
  servoTo(SERVO_SAFE_ANGLE, FLIP_STEP_MS);
  drainLink();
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
  int lineLen = blen;      // ★ 先存长度再清 blen（否则单字符指令会被误拒）
  blen = 0;
  if (buf[0] == '\0') return;

  char c = buf[0];
  if (c >= 'a' && c <= 'z') c = c - 'a' + 'A';

  int spd = -1;
  char* comma = strchr(buf, ',');

  // ---- 严格格式校验：只认 单字符 或 字母,数字 ----
  if (comma != NULL) {
    if ((comma - buf) != 1) { rejectLine("逗号位置"); return; }
    char* p = comma + 1;
    if (*p == '\0') { rejectLine("缺速度"); return; }
    while (*p) {
      if (*p < '0' || *p > '9') { rejectLine("速度非数字"); return; }
      p++;
    }
    spd = atoi(comma + 1);
    if (spd < 0 || spd > 255) { rejectLine("速度越界"); return; }
  } else {
    if (lineLen != 1) { rejectLine("长度"); return; }
  }

  if (c != 'S' && c != 'F' && c != 'B' && c != 'L' && c != 'R' &&
      c != 'G' && c != 'H' && c != 'A' && c != 'E' && c != 'V' && c != 'T') {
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
      applyCmd(C_FWD, (spd < 0) ? DEF_SPEED_FWD : spd);
      break;
    case 'B':
      applyCmd(C_BACK, (spd < 0) ? DEF_SPEED_BACK : spd);
      break;
    case 'L':
      applyCmd(C_LEFT, (spd < 0) ? DEF_SPEED_TURN : spd);
      break;
    case 'R':
      applyCmd(C_RIGHT, (spd < 0) ? DEF_SPEED_TURN : spd);
      break;
    case 'G':
      applyCmd(C_ARC_L, (spd < 0) ? DEF_SPEED_ARC : spd);
      break;
    case 'H':
      applyCmd(C_ARC_R, (spd < 0) ? DEF_SPEED_ARC : spd);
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
  // 半截数据超时复位（防止断帧粘到下一帧）
  if (blen > 0 && (millis() - lastByteMs) > 50) {
    blen = 0;
  }
}

/* ============================ setup ============================ */
void setup() {
  Serial.begin(9600);
  pinMode(A4, A4_PIN_MODE);
  rcReceiver.init(9600);

  pinMode(rcReceiver.digitalPinB, OUTPUT);
  pinMode(rcReceiver.digitalPinC, OUTPUT);
  analogWrite(rcReceiver.pwmPinB, 0);
  digitalWrite(rcReceiver.digitalPinB, LOW);
  analogWrite(rcReceiver.pwmPinC, 0);
  digitalWrite(rcReceiver.digitalPinC, LOW);

  servoInitSafe();          // 舵机上电回安全角，之后保持低电平（不会自己动）

  link.begin(9600);
  lastCmdMs = millis();

  Serial.println();
  Serial.println(F("================================================"));
  Serial.println(F(" BOXBOT v2 READY"));
  Serial.println(TRAIN_MODE ? F("   模式: 训练(护铲·降速)")
                            : F("   模式: 实战"));
  Serial.println(F("   F前进 B后退 L左转 R右转 G/H弧线绕侧"));
  Serial.println(F("   A突击 E脱困 V后退重扫 T翻身 S停"));
  Serial.print(F("   超时停车 = ")); Serial.print(CMD_TIMEOUT_MS); Serial.println(F("ms"));
  Serial.print(F("   突击冲速 = ")); Serial.println(CHARGE_SPEED);
  Serial.println(F("================================================"));
  Serial.println();
}

/* ============================ loop ============================
 * 执行顺序照搬旧 Mixly：先判断能不能动，再决定听不听指令。
 * 停止状态下连串口都不读，噪声永远进不了电机。
 * ============================================================ */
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
  Serial.print(F(" 速度=")); Serial.print(curSpeed);
  Serial.print(F(" 空闲=")); Serial.print(millis() - lastCmdMs);
  Serial.print(F("ms 舵机=")); Serial.println(servoAngle);
}

void loop() {
  int a4 = digitalRead(A4);

  // 第 1 步：先定状态
  if (ALWAYS_RUN) {
    runState = 1;
  } else if (a4 == A4_ACTIVE_LEVEL && runState == 0) {
    runState = 1;
  } else if (a4 != A4_ACTIVE_LEVEL) {
    runState = 0;
  }

  // 第 2 步：停止 → 停车 + 丢弃指令，直接返回（不读串口）
  if (runState == 0) {
    applyCmd(C_STOP, 0);
    drainLink();
    printStatus(a4);
    return;
  }

  // 第 3 步：运行状态才解析执行
  readLink();

  if (millis() - lastCmdMs > CMD_TIMEOUT_MS) {
    if (curCmd != C_STOP) {
      Serial.println(F("[安全] 超时无指令 -> 停车"));
    }
    applyCmd(C_STOP, 0);
  }

  printStatus(a4);
}
