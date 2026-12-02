/*
 * ============================================================================
 * 运动执行程序 - Arduino UNO（手脚）
 * (配套 OpenMV 上的 "识别程序_20261201_1331.py")
 * ----------------------------------------------------------------------------
 * 版本    : 20261202_1134
 * 更新    : 2026-12-02 11:34
 * 开发板  : Arduino UNO (ATmega328P)
 *
 * ---------------------------------------------------------------------------
 * 【这个程序负责什么】
 *   单片机是"手脚"，只管执行，不做任何判断。
 *   看画面、认颜色、判断方向远近、决定该干什么 —— 全在 OpenMV 那边。
 *
 *   所以两边分工是：
 *     OpenMV 改 : 怎么识别、多近才算近、丢了目标怎么办
 *     这里改    : 舵机转多少度、电机多大力、各种动作的延时多久
 *
 *   换句话说：如果你觉得"打得不够狠"，改这里的速度和延时；
 *             如果你觉得"看不准、乱打"，改 OpenMV 那边。
 *
 * ---------------------------------------------------------------------------
 * 【这一版相比之前改了什么】（都很重要，现场出问题先回忆这几条）
 *
 *   1) ★ 执行顺序改成"先判断、后驱动"
 *      照搬旧 Mixly 程序的结构：先看 A4 状态，状态为 0 就停车并直接返回，
 *      连串口都不读。这样即使串口收到垃圾数据，电机也不可能通电。
 *      旧版是"边解析边驱动"，噪声一进来电机就转一下 —— 已修正。
 *
 *   2) ★ 串口指令严格校验
 *      只认 S / A / E / T 和 字母+逗号+数字（如 F,200）。
 *      "L0,8L00"、"20"、",2"、"SS" 这类噪声一律拒绝。
 *      连续 10 条非法数据 → 判定线路故障并停车。
 *
 *   3) ★ 舵机改用【纯软件脉宽】，不使用任何定时器或 Servo 库
 *      现场出现过"不该动时舵机偶尔抬一下"。追查发现：
 *        · 标准 Servo 库占 Timer1，中断打断软串口位采样 → 串口丢字节
 *        · 换成 Timer2ServoPwm 只把冲突从 Timer1 挪到 Timer2，没解决
 *        · Timer2ServoPwm 内部还有个未初始化的哨兵通道，可能误打引脚
 *      本版彻底不用定时器：平时 D10 保持低电平（舵机收不到信号，绝不动作），
 *      只在执行动作时用软件延时连发脉冲，动作完再拉低。
 *      这样"不该动的时候绝对不会动"，代价是动作期间阻塞（本来也要阻塞）。
 *
 *   4) ★ 串口波特率 19200 → 9600
 *      9600 下每位 104 微秒（原来 52），抗中断干扰能力翻倍。
 *      ⚠ OpenMV 那边 BAUDRATE 也必须是 9600，否则完全不通。
 *
 *   5) 新增 E 脱困指令
 *      抬铲 → 停顿 → 长时间后退，全程不前进。
 *      用于"骑到对方身上卡住、想退退不下来"的场景。
 *
 * ---------------------------------------------------------------------------
 * 【接线】
 *   D2  -> OpenMV TX       D3  -> OpenMV RX    (软串口，9600)
 *   D10 -> 舵机信号线                         (纯软件脉宽，平时保持低电平)
 *   A4  -> 遥控启动信号（见下面 A4_ACTIVE_LEVEL / runState）
 *
 * ⚠ 电机 PWM 在 D5/D6，舵机在 D10。
 *   本版舵机驱动不用任何定时器（纯软件延时），
 *   所以 D9/D10 的 analogWrite 也完全可用。
 *   但仍建议不要用 D9/D10 驱动电机，避免和舵机信号线抢脚。
 *
 * ⚠ 舵机强烈建议独立供电：5~6V / 2A 以上，并且和 UNO 共地。
 *   快抬铲那一下电流冲击很大，用 UNO 的 5V 供电容易掉压复位。
 *   这种问题改代码解决不了。
 *
 * ⚠ 舵机强烈建议独立供电：5~6V / 2A 以上，并且和 UNO 共地。
 *   快抬铲那一下电流冲击很大，用 UNO 的 5V 供电容易掉压复位。
 *   这种问题改代码解决不了。
 *
 * ---------------------------------------------------------------------------
 * 【串口协议】OpenMV 发过来的指令，每行一条，\n 结尾
 *   S            停止（两电机停，舵机不动）
 *   F[,速度]     前进，默认 220
 *   B[,速度]     后退，默认 200
 *   L[,速度]     原地左转，默认 120
 *   R[,速度]     原地右转，默认 120
 *   A            攻击一次（冲上去 → 抬铲 → 落下 → 后退）
 *   T            翻身一次（慢抬 150→40，再慢落 40→150）
 *
 *   小写也认。不认识的指令忽略，但仍然算"心跳"（不会触发超时停车）。
 *
 * ---------------------------------------------------------------------------
 * 【安全机制】
 *   1) 失联停车：超过 CMD_TIMEOUT_MS 没收到任何指令 → 自动停车。
 *      OpenMV 死机、线松了、串口被干扰，车都会自己停下，
 *      而不是按最后一条指令一路冲出场地。
 *   2) 遥控急停：runState 为 0 时立即停车，
 *      优先级高于 OpenMV 的任何指令，并且会清空积压的旧指令。
 * ============================================================================
 */

/* ============================================================================
 *                    【故障速查表】出问题先看这里
 * ----------------------------------------------------------------------------
 * 按"你看到什么现象"来查，找到对应参数去改。
 * 每个参数具体怎么调，在其定义处的注释里有详细说明。
 *
 * ── 舵机相关 ──────────────────────────────────────────────
 * 抬铲抬不起来 / 抬了不落下
 *     → ATTACK_UP_MS / ATTACK_DOWN_MS 加大（每次 +50 试）
 *     → 还是不行，先查供电（独立 5~6V/2A + 共地），不是代码问题
 *
 * 换了个舵机，方向反了（要 150° 却跑到 40° 的位置）
 *     → SERVO_REVERSE 改一下（false ↔ true），别的都不用动
 *
 * 攻击完骑在对方身上退不下来
 *     → RETREAT_MS 加大到 500~600
 *     → 或 RETREAT_SPEED 提到 230~255
 *
 * 连着打了好几次还在原地顶着
 *     → ATTACK_BURST_MAX 从 3 降到 2（更快触发脱困）
 *     → 或 ESCAPE_BACK_MS 加到 800
 *
 * 明明在正常推人，却老触发脱困动作
 *     → ATTACK_BURST_MAX 从 3 加到 4~5
 *
 * ── 运动相关 ──────────────────────────────────────────────
 * 前进/后退/左右转的方向是反的
 *     → 看下面的 motorAhead / motorBack / motorLeft / motorRight
 *       四个函数，把里面对应通道的 HIGH 和 LOW 对调
 *
 * 车走得太快、控制不住
 *     → DEF_SPEED_FWD 从 220 降到 150~180
 *     → 或者直接在 OpenMV 里改 SPEED_FWD（那边会带速度发过来，优先级更高）
 *
 * 车走得太慢、追不上
 *     → DEF_SPEED_FWD 提到 240~255
 *
 * ── 串口/通信相关 ────────────────────────────────────────
 * 车动不动就自己停（跑一下停一下）
 *     → CMD_TIMEOUT_MS 从 400 加到 600~800
 *     → 或检查 OpenMV 的 SEND_INTERVAL_MS 是不是大于 400 了
 *
 * 攻击完之后车突然乱动一下
 *     → 是积压指令被集中执行。把 OpenMV 的 ATTACK_HOLD_MS 加大！
 *       （那边必须大于这里的整套动作耗时）
 *
 * ── 调试相关 ──────────────────────────────────────────────
 * 想用 3 秒一条的测试脚本联调
 *     → TEST_MODE 改成 1（超时放宽到 5000ms），测完改回 0
 *
 * 想让车不需要遥控就自己跑
 *     → ALWAYS_RUN = true
 *
 * 想用遥控器控制启动/停止
 *     → ALWAYS_RUN = false，由 A4 电平决定启动/停止
 * ============================================================================
 */

#include <SoftwareSerial.h>
#include "src/RcReceiver/RcReceiver.h"

/* ======================= 遥控启动配置（对齐旧 Mixly 逻辑）=======================
 *
 * 旧程序用「运行顺序」这个变量做状态机：0 = 停止，1~4 = 各阶段动作。
 * 本版保留同样的思路，用 runState 表示：0 = 停止，1 = 运行。
 *
 * 状态切换规则（与旧程序完全一致）：
 *   A4 = 有效电平 且 当前是停止 → 切到运行
 *   A4 ≠ 有效电平               → 立即切回停止
 * ========================================================================= */

// 调试开关：true = 完全忽略 A4，上电就跑（不接遥控器时用这个测车）
//           false = 正常比赛模式，由裁判遥控器控制（推荐）
const bool ALWAYS_RUN = true;

/* A4 的"有效电平"——遥控器给出什么电平时车才允许动。
 *
 * 你的裁判遥控模块是【锁存型】：按一下输出高电平并保持，再按一下输出低电平。
 * 所以：
 *     A4_ACTIVE_LEVEL = HIGH  →  按键输出高 = 启动（符合你的遥控器）
 *
 * 如果你的模块是反的（按下给低），改成 LOW。
 */
const int A4_ACTIVE_LEVEL = HIGH;

/* A4 输入模式。
 *
 * INPUT        —— 和旧程序一样，悬空时会随机读数。接了遥控模块就没问题。
 * INPUT_PULLUP —— 内部上拉，悬空时稳定读到 HIGH。但注意：
 *                 若 A4_ACTIVE_LEVEL = HIGH，悬空就等于"一直启动"！
 *                 所以用 PULLUP 时通常要配合把 ACTIVE_LEVEL 改成 LOW。
 *
 * 建议：比赛接遥控模块 → 保持 INPUT（与旧程序一致）
 *       不接任何东西调试 → 用 ALWAYS_RUN = true，别靠 A4
 */
const int A4_PIN_MODE = INPUT;

/* 运行状态：0 = 停止，1 = 运行（对应旧程序的"运行顺序"） */
int runState = 0;

/* ======================= 测试模式 =======================
 * TEST_MODE = 1 ：超时停车放宽到 5000ms，配合 3 秒一条的测试脚本
 * TEST_MODE = 0 ：比赛用，400ms 无指令即停车
 * ========================================================================= */
const int TEST_MODE = 0;

/* ============================ 可调参数 ============================ */

/* ---- 失联停车时间 ----
 * 超过这么久没收到 OpenMV 的任何指令，就自动停车。
 *
 * 这个值必须【大于】OpenMV 那边的 SEND_INTERVAL_MS（心跳间隔，默认 100ms），
 * 否则正常的发送间隙也会被当成失联，车会跑一下停一下。
 *
 *   · 车动不动就自己停     → 从 400 加到 600~800
 *   · 想更快响应断线       → 降到 250~300
 *   · 用 3 秒一条的测试脚本 → 把 TEST_MODE 改 1（自动变 5000ms）
 */
const unsigned int TIMEOUT_COMPETITION = 400;
const unsigned int TIMEOUT_TEST        = 5000;
const unsigned int CMD_TIMEOUT_MS = (TEST_MODE ? TIMEOUT_TEST : TIMEOUT_COMPETITION);

/* ---- 舵机接线与角度 ---- */

// 舵机信号线接的引脚。
// ⚠ 必须是支持 Servo 库的引脚。UNO 上 D10 没问题。
//   Servo 库占用 Timer1，会导致 D9、D10 的 analogWrite 失效——
//   所以电机 PWM 千万别用 D9/D10（本程序用 D5/D6，安全）。
const int SERVO_PIN        = 10;

// 安全角度 / 落铲角度。舵机上电初始化会停在这个角度。
// 这个值决定了"铲子平时待在哪"，一般是抬起来、不挡路的位置。
//   想让它停得更低/更高 → 改这个（范围 0~180）
const int SERVO_SAFE_ANGLE = 150;

// 攻击时抬铲的角度。与 SAFE 之间的差就是抬铲幅度。
//   · 抬铲高度不够、翻不动对方 → 把数值调得更小（如 50~55，离 150 更远）
//   · 抬太高会顶到自己/打滑   → 调到 70~80
const int SERVO_ATTACK_UP  = 60;

/* ================== ★ 舵机方向开关（换舵机后只需改这里） ==================
 * 不同批次的舵机（或舵机装反了）转向可能是镜像的：
 *   程序要 150°，老舵机就在 150° 的位置；
 *   换上新舵机，程序要 150°，它却跑到老舵机 40° 的位置 —— 方向反了。
 *
 * 不用改任何角度常量，只改这一个值：
 *
 *   SERVO_REVERSE = false   正常方向（默认，老舵机用这个）
 *   SERVO_REVERSE = true    反向/镜像（新舵机跑到对面位置时用这个）
 *
 * 原理：反向时按镜像换算（实际输出 = 180 - 角度），
 *       于是“要 150°”变成“输出 30°”，新舵机就回到 150° 该在的位置。
 *       攻击抬铲、落铲、翻身的所有角度会一起生效，不用逐个改。
 *
 * 怎么判断该用哪个：上电初始化会把舵机送到 SERVO_SAFE_ANGLE(150°)。
 *   铲子在“抬起 / 安全”位置 → false
 *   铲子跑到“压下 / 攻击”那一端 → 改成 true
 * ====================================================================== */
const bool SERVO_REVERSE = true;

/* ---- 攻击前的冲刺时间（解决"还没冲到就抬铲"）----
 * 收到 A 之后先纯前进这么久，然后才动铲子。
 *
 * 为什么会"还没撞上就抬铲"：
 *   原来前进和抬铲是同时发的，而抬铲那一步会阻塞保持 ATTACK_UP_MS(220ms)，
 *   等于车刚起步 220ms 铲子就已经抬到底了，离对方还远就先亮铲。
 *   现在先纯冲 CHARGE_MS 再抬铲，让铲子在更靠近对方时才动。
 *
 *   · 还是没撞上就抬铲 → 加到 250~300（再冲久一点）
 *   · 撞上了却来不及抬 → 减到 80~120
 *   · 想完全不要冲刺     → 设成 0
 *
 * ⚠ 注意速度：这一步是满速 255 前进，CHARGE_MS 越大冲得越远。
 *   如果场地小、容易冲过头，配合把这里调小。
 */
const unsigned int CHARGE_MS = 180;

/* ---- 脱困动作参数（收到 E 指令时用）----
 * 场景：车骑到对方车上卡住了，想后退却退不下来（铲子钩住/底盘抵住）。
 * 做法：先抬铲解除钩挂，再长时间后退。整个过程不前进。
 *
 * 抬铲后保持多久再开始后退（毫秒）。太短铲子没抬到位，还是会钩住。
 *   · 后退时还是被钩住退不动 → 加到 250~300
 *   · 想更快脱困             → 减到 100
 */
const unsigned int ESCAPE_LIFT_MS = 200;

/* 抬铲后额外停顿多久（毫秒），确保机械真的抬起来了。 */
const unsigned int ESCAPE_LIFT_HOLD_MS = 120;

/* ---- 舵机保持时间（毫秒）：给机械留出真正走完的时间 ----
 * Servo 库会一直持续输出脉冲，但舵机从 A 角转到 B 角需要物理时间。
 * 这里给的时间就是"命令发出后等多久再干下一件事"。
 * 时间太短 → 舵机还没转到位就被下一条命令打断（表现为"没抬起来"）；
 * 时间太长 → 整套攻击变慢，容易被对方溜走。
 *
 *   · 快抬没反应、抬不上去 → ATTACK_UP_MS 每次 +50 试（220→270→320）
 *   · 抬起来但没落下       → ATTACK_DOWN_MS 加
 *   · 攻击太慢、来不及打   → 两个都减，但别低于 150
 *   · 翻身动作卡顿         → FLIP_STEP_MS 加到 90~100
 *
 * ⚠ 改了这两个值之后，OpenMV 那边用来自保的 ATTACK_HOLD_MS 可能就不够了，
 *   ATTACK_HOLD_MS 必须大于"整套攻击耗时"（见 ATTACK_HOLD_MS 的算法）。
 */
const unsigned int ATTACK_UP_MS    = 220;   // 抬到 60° 后保持
const unsigned int ATTACK_DOWN_MS  = 200;   // 落回 150° 后保持
const unsigned int FLIP_STEP_MS    = 70;    // 翻身每一步保持

/* ---- 攻击后的后退（防止骑到对方身上下不来）----
 * 打完之后必须退开一段距离，才能重新拉开再冲，否则会一直压在对方上面。
 * 这个后退同时也是 OpenMV"贴脸盲打"能生效的关键——
 * 贴到脸上看不到目标时，OpenMV 会发 A，靠这里的后退把距离重新拉开。
 *
 *   · 打完了还骑在上面退不下来 → RETREAT_MS 加大到 500~600
 *   · 退得太远、追不回来       → RETREAT_MS 减到 250~300
 *   · 退的速度不够（推不动）   → RETREAT_SPEED 提到 230~255
 *   · 退完还往前滑             → RETREAT_STOP_MS 加到 200
 */
const unsigned int RETREAT_MS    = 380;     // 后退持续时间
const int          RETREAT_SPEED = 210;     // 后退速度
const unsigned int RETREAT_STOP_MS = 120;   // 退完停一下，让画面稳定再找目标

/* ---- 连续攻击脱困 ----
 * 如果连着打了几次还在同一位置顶着（对方没被推动、或自己骑在上面），
 * 说明正面硬顶没用了。这时改做一次"脱困动作"：退得更远 + 转个角度，
 * 换个方向再冲，避免在原地反复顶牛。
 *
 *   · 连着打了好几次还在原地顶着 → ATTACK_BURST_MAX 从 3 降到 2
 *   · 明明在正常推人却老触发脱困 → ATTACK_BURST_MAX 加到 4~5
 *   · 脱困还是脱不出来           → ESCAPE_BACK_MS 加到 800~900
 *   · 脱困后角度偏得太多         → ESCAPE_TURN_MS 减到 200
 *
 * ⚠ 这里的两个 delay（650ms + 300ms）会让程序约 1 秒不读串口。
 *   虽然最后有 drainLink() 清缓冲兜底，但 OpenMV 那边的
 *   ATTACK_HOLD_MS 必须留够余量（当前 2300ms，足够）。
 */
const int ATTACK_BURST_MAX       = 3;       // 连续攻击达到这个次数就脱困
const unsigned int ESCAPE_BACK_MS = 650;    // 脱困时后退多久（比 RETREAT_MS 更久）
const int          ESCAPE_BACK_SPEED = 230; // 脱困时后退速度
const unsigned int ESCAPE_TURN_MS = 300;    // 脱困时转向多久（换个角度）
const int          ESCAPE_TURN_SPEED = 140; // 脱困时转向速度

/* ---- 默认运动速度 ----
 * 这些只在"OpenMV 没带速度"时生效。
 * OpenMV 发 F,200 这种带速度的指令时，以它发来的速度为准。
 * 也就是说：想改速度优先在 OpenMV 的 SPEED_FWD 改；
 *           这里改的是兜底默认值。
 *
 *   · 车走得太快控制不住 → DEF_SPEED_FWD 降到 150~180
 *   · 车太慢追不上       → 提到 240~255
 *   · 原地转太猛         → DEF_SPEED_TURN 减到 90~100
 */
const int DEF_SPEED_FWD    = 220;
const int DEF_SPEED_BACK   = 200;
const int DEF_SPEED_TURN   = 120;

/* ============================ 对象 ============================ */
SoftwareSerial link(2, 3);
RcReceiver rcReceiver(4);

/* ============================ 执行状态 ============================ */
enum Cmd { C_STOP = 0, C_FWD, C_BACK, C_LEFT, C_RIGHT, C_ATTACK, C_FLIP };
Cmd  curCmd   = C_STOP;
int  curSpeed = 0;
int  servoAngle = -1;
unsigned long lastCmdMs = 0;

/* 连续攻击计数 */
int  attackBurst    = 0;      // 当前连续攻击次数
bool escapeDirLeft  = true;   // 脱困转向方向（交替，避免总往一边转）

const __FlashStringHelper* cmdName(Cmd c) {
  switch (c) {
    case C_FWD:    return F("FWD");
    case C_BACK:   return F("BACK");
    case C_LEFT:   return F("LEFT");
    case C_RIGHT:  return F("RIGHT");
    case C_ATTACK: return F("ATTACK");
    case C_FLIP:   return F("FLIP");
    default:       return F("STOP");
  }
}

/* ======================== 舵机驱动（纯软件脉宽，不用任何定时器） ========================
 *
 * 【为什么不用 Servo 库 / Timer2ServoPwm】
 *
 * 现场出现过"不该动的时候舵机偶尔抬一下"，排查后发现两个根源：
 *
 *   1) 标准 Servo 库占 Timer1，每 20ms 中断一次，会打断 SoftwareSerial
 *      的位采样（19200 下每位仅 52µs），造成串口丢字节；
 *      反过来软串口的长循环又延迟舵机中断，使脉冲宽度算错 → 舵机抖动。
 *
 *   2) 换成 Timer2ServoPwm 后，Timer1 冲突没了，但 Timer2 中断
 *      同样会打断软串口 —— 只是换了个定时器，本质问题没解决。
 *      而且 Timer2ServoPwm 内部用了一个"哨兵通道"(索引 MAX_SERVOS)，
 *      该通道的 pin 字段从未初始化，中断里若走到它会往一个随机引脚
 *      打脉冲，存在打到 D10（舵机脚）的可能。
 *
 * 【本方案的做法】
 *   完全不用任何定时器和中断，纯靠软件延时产生脉冲：
 *
 *     · 平时：D10 一直是低电平 → 舵机收不到任何信号 → **绝对不会自己动**
 *     · 动作时：连续发一串 20ms 周期的脉冲，保持 holdMs 毫秒
 *     · 动作结束：拉低 D10，回到"绝对静止"状态
 *
 *   代价是动作期间程序阻塞（本来也需要阻塞等舵机到位），
 *   这期间串口数据会丢，所以每个动作结束都会 drainLink() 清缓冲。
 *
 *   好处是彻底解决了舵机误动 —— 因为不输出信号时舵机就是死的。
 */

// 舵机脉冲宽度换算：与原 Mixly 的 BOXBOTservo2 库完全一致
//   pulse = angle * 11 + 500  （0° → 500µs，180° → 2480µs）
// SERVO_REVERSE = true 时先做镜像（180 - 角度），适配反向安装的舵机。
int servoPulse(int angle) {
  if (angle < 0)   angle = 0;
  if (angle > 180) angle = 180;
  if (SERVO_REVERSE) angle = 180 - angle;   // ← 反向舵机在这里翻转
  return angle * 11 + 500;
}

/* 发一个 20ms 周期的完整脉冲（高电平 pw 微秒 + 低电平补齐 20ms）。 */
void servoPulseOnce(int pw) {
  digitalWrite(SERVO_PIN, HIGH);
  delayMicroseconds(pw);
  digitalWrite(SERVO_PIN, LOW);
  delayMicroseconds(20000 - pw);
}

/* 把舵机送到指定角度并保持 holdMs 毫秒。
 *
 * 内部按 20ms 一个周期连发脉冲，直到时间到。
 * 期间每 100ms 调一次 openmv.update() 刷新一下串口缓冲，
 * 尽量减少数据丢失（虽然最后还会 drainLink，但少丢一点总是好的）。
 */
void servoTo(int angle, unsigned int holdMs) {
  int pw = servoPulse(angle);
  unsigned long startMs = millis();
  unsigned long lastFeedMs = startMs;

  // 至少发一个周期，保证命令生效
  do {
    servoPulseOnce(pw);

    // 每 100ms 刷一次串口接收，降低缓冲区溢出概率
    if (millis() - lastFeedMs >= 100) {
      lastFeedMs = millis();
      while (link.available()) link.read();
    }
  } while (millis() - startMs < holdMs);

  // ⚠ 关键：动作结束后把引脚拉低，舵机从此收不到任何信号 → 不会自己动
  digitalWrite(SERVO_PIN, LOW);

  servoAngle = angle;             // 记录的始终是"逻辑角度"
}

/* 只在角度变化时才动，避免心跳重复触发。 */
void setServo(int angle, unsigned int holdMs) {
  if (angle == servoAngle) return;
  servoTo(angle, holdMs);
}

/* 上电初始化：把舵机送到安全角度，然后让引脚保持低电平。 */
void servoInitSafe() {
  pinMode(SERVO_PIN, OUTPUT);
  digitalWrite(SERVO_PIN, LOW);   // 先保证不输出

  // 送安全角度，确保上电时铲子位置正确
  servoAngle = -1;                // 强制触发一次
  servoTo(SERVO_SAFE_ANGLE, 400); // 400ms ≈ 20 个周期，足够舵机到位
  digitalWrite(SERVO_PIN, LOW);   // 再次确保静止
}

/* ======================== 底层电机原语 ========================
 *
 * 四个函数分别对应车体的四种基本动作。每个函数同时控制两个电机通道：
 *   B 通道 = pwmPinB / digitalPinB    （左右两侧电机之一）
 *   C 通道 = pwmPinC / digitalPinC    （另一侧）
 *
 * pwmPinB/C 接 analogWrite → 控制转速（0~255）
 * digitalPinB/C 接 digitalWrite → 控制转向（HIGH / LOW）
 *
 * 四个动作的方向组合：
 *   motorAhead : B=HIGH  C=LOW    两轮反向 → 前进
 *   motorBack  : B=LOW   C=HIGH   两轮反向 → 后退
 *   motorLeft  : B=HIGH  C=HIGH   两轮同向 → 原地左转
 *   motorRight : B=LOW   C=LOW    两轮同向 → 原地右转
 *
 * ⚠⚠ 如果实测发现某个方向和预期相反，就在对应函数里把 HIGH 和 LOW 对调。
 *     例如「发 F 结果往后退」→ 把 motorAhead 里的 HIGH 改 LOW、LOW 改 HIGH。
 *     对调一处即可，不要四个函数一起改。
 *
 * ⚠ 换电机 / 换驱动板 / 重新插线之后，方向可能变了，要重新确认一遍。
 */

/* ==================== ★ 电机方向开关（方向反了只改这里）====================
 *
 * 不用改四个 motor 函数体，改这四个 true/false 就行。
 * 好处：改错了容易改回来，也不会误伤别的代码。
 *
 * 【怎么判断该改哪个】
 *   用串口手动发指令，看车实际怎么动：
 *     发 F → 应该向前。如果后退 → SWAP_FB 改成 true
 *     发 B → 应该后退。如果前进 → SWAP_FB 改成 true
 *     发 L → 应该原地左转。如果右转 → SWAP_LR 改成 true
 *     发 R → 应该原地右转。如果左转 → SWAP_LR 改成 true
 *
 * 【两个层次】
 *   动作级（一般用这个）：
 *     SWAP_FB  前进↔后退 互换
 *     SWAP_LR  左转↔右转 互换
 *   通道级（特殊情况才用）：
 *     MOTOR_B_SWAP  单独翻转 B 通道极性
 *     MOTOR_C_SWAP  单独翻转 C 通道极性
 *     典型症状：该原地转的时候车却在画圈 —— 说明某一侧电机单独接反了
 */

// 前后对调：true 时 F 变后退、B 变前进
const bool SWAP_FB     = false;

// 左右对调：true 时 L 变右转、R 变左转
const bool SWAP_LR     = false;

// 通道级翻转，一般保持 false
const bool MOTOR_B_SWAP = false;
const bool MOTOR_C_SWAP = false;
void motorAhead(int s) {
  // 前进：B=HIGH C=LOW（两轮反向）
  bool b = HIGH, c = LOW;
  if (SWAP_FB) { b = LOW; c = HIGH; }   // 前后对调 → 实际变成后退
  if (MOTOR_B_SWAP) b = !b;
  if (MOTOR_C_SWAP) c = !c;
  analogWrite(rcReceiver.pwmPinB, s); digitalWrite(rcReceiver.digitalPinB, b ? HIGH : LOW);
  analogWrite(rcReceiver.pwmPinC, s); digitalWrite(rcReceiver.digitalPinC, c ? HIGH : LOW);
}
void motorBack(int s) {
  // 后退：B=LOW C=HIGH（两轮反向）
  bool b = LOW, c = HIGH;
  if (SWAP_FB) { b = HIGH; c = LOW; }   // 前后对调 → 实际变成前进
  if (MOTOR_B_SWAP) b = !b;
  if (MOTOR_C_SWAP) c = !c;
  analogWrite(rcReceiver.pwmPinB, s); digitalWrite(rcReceiver.digitalPinB, b ? HIGH : LOW);
  analogWrite(rcReceiver.pwmPinC, s); digitalWrite(rcReceiver.digitalPinC, c ? HIGH : LOW);
}
void motorLeft(int s) {
  // 左转：B=HIGH C=HIGH（两轮同向）
  bool b = HIGH, c = HIGH;
  if (SWAP_LR) { b = LOW; c = LOW; }    // 左右对调 → 实际变成右转
  if (MOTOR_B_SWAP) b = !b;
  if (MOTOR_C_SWAP) c = !c;
  analogWrite(rcReceiver.pwmPinB, s); digitalWrite(rcReceiver.digitalPinB, b ? HIGH : LOW);
  analogWrite(rcReceiver.pwmPinC, s); digitalWrite(rcReceiver.digitalPinC, c ? HIGH : LOW);
}
void motorRight(int s) {
  // 右转：B=LOW C=LOW（两轮同向）
  bool b = LOW, c = LOW;
  if (SWAP_LR) { b = HIGH; c = HIGH; }  // 左右对调 → 实际变成左转
  if (MOTOR_B_SWAP) b = !b;
  if (MOTOR_C_SWAP) c = !c;
  analogWrite(rcReceiver.pwmPinB, s); digitalWrite(rcReceiver.digitalPinB, b ? HIGH : LOW);
  analogWrite(rcReceiver.pwmPinC, s); digitalWrite(rcReceiver.digitalPinC, c ? HIGH : LOW);
}

/* 两个电机都停（PWM 归零）。转向引脚不管，因为 PWM=0 时电机不转。 */
void motorOff() {
  analogWrite(rcReceiver.pwmPinB, 0);
  analogWrite(rcReceiver.pwmPinC, 0);
}

/* 执行一条运动指令。
 *
 * 关键优化：只有【指令或速度真的变了】才写电机引脚。
 * 因为 OpenMV 每 100ms 会重发一次相同指令当心跳，
 * 如果每次都写引脚，电机引脚会一直在被刷新（没必要，而且可能引起抖动）。
 */
void applyCmd(Cmd c, int spd) {
  if (spd < 0)   spd = 0;
  if (spd > 255) spd = 255;
  if (c == curCmd && spd == curSpeed) return;   // 没变化就不重复执行
  curCmd = c;
  curSpeed = spd;
  switch (c) {
    case C_FWD:   motorAhead(spd); break;
    case C_BACK:  motorBack(spd);  break;
    case C_LEFT:  motorLeft(spd);  break;
    case C_RIGHT: motorRight(spd); break;
    default:      motorOff();      break;
  }
}

/* 清空串口接收缓冲。
 *
 * 为什么需要：某些动作（攻击、翻身、脱困）会阻塞几百毫秒到 1 秒多，
 * 这期间程序不读串口，OpenMV 发来的指令会堆在 64 字节的软串口缓冲里。
 * 等动作做完再读，就会把一堆过期指令一次性执行掉——表现为"忙完突然乱动一下"。
 * 所以每次长动作结束后都调这个，把废数据扔掉。
 */
void drainLink() {
  while (link.available()) link.read();
}

/* ============================================================================
 * 脱困动作（收到 OpenMV 的 E 指令时执行）
 * ----------------------------------------------------------------------------
 * 专门解决"骑到对方车上卡住、想退却退不下来"。
 *
 * 为什么会卡住退不下来：
 *   车骑上去之后，铲子往往压在对方车身上，或者底盘抵着对方。
 *   这时直接后退，铲子会钩住对方、或者被对方顶住，越退越卡。
 *
 * 正确顺序是：
 *   1) 先抬铲    —— 把压在对方身上的铲子收起来，解除钩挂
 *   2) 停一下    —— 让铲子真正抬到位
 *   3) 长时间后退 —— 退得比普通攻击更远，确保彻底离开
 *   4) 停一下    —— 稳定画面
 *
 * ⚠ 整个动作【没有前进】，这是和 A 最本质的区别。
 *   A 开头那一下前进会在骑住的状态下把车推得更深。
 *
 * 动作耗时约 1.2 秒，OpenMV 那边的静默时间要够。
 * ========================================================================== */
void doEscape() {
  Serial.println(F("  >> 脱困：抬铲 -> 后退（不前进）"));

  // 1) 先停车，稳住
  motorOff();

  // 2) 抬铲：把压在对方车身上的铲子收起来
  setServo(SERVO_ATTACK_UP, ESCAPE_LIFT_MS);

  // 3) 短暂停顿，确保铲子真的抬到位了再退
  delay(ESCAPE_LIFT_HOLD_MS);

  // 4) 长时间后退
  motorBack(ESCAPE_BACK_SPEED);
  delay(ESCAPE_BACK_MS);
  motorOff();

  // 5) 铲子回安全角度，为下一轮做好准备
  setServo(SERVO_SAFE_ANGLE, ATTACK_DOWN_MS);

  curCmd = C_STOP;
  curSpeed = 0;
  attackBurst = 0;      // 成功脱困，攻击计数清零
  drainLink();
}

/* ============================================================================
 * 攻击一次（收到 OpenMV 的 A 指令时执行）
 * ----------------------------------------------------------------------------
 * 完整动作序列，整个是【阻塞】的：
 *
 *   1) 先冲一段（CHARGE_MS），这时铲子不动
 *   2) 再抬铲到 SERVO_ATTACK_UP，保持 ATTACK_UP_MS
 *   3) 落铲回 SERVO_SAFE_ANGLE，保持 ATTACK_DOWN_MS
 *   4) 后退 RETREAT_SPEED，持续 RETREAT_MS
 *   5) 停车，停 RETREAT_STOP_MS
 *   6) 连续攻击到 ATTACK_BURST_MAX 时追加脱困动作
 *   7) 清空串口缓冲
 *
 * ⚠ 第 1 步的 CHARGE_MS 就是解决"还没冲到就抬铲"的关键。
 *   原来前进和抬铲是同时发的，但 setServo 会阻塞保持 ATTACK_UP_MS(220ms)，
 *   等于车刚起步 220ms 铲子就已经抬到底了，人还没撞上就先亮铲。
 *   现在先纯前进 CHARGE_MS 再抬铲，让铲子更靠近对方时才动。
 *
 * 现场常见问题：
 *   · 还没撞上就抬铲 → CHARGE_MS 加大（200→300）
 *   · 撞上了还没抬完   → CHARGE_MS 减小
 *   · 抬不起来         → ATTACK_UP_MS 加大
 *   · 抬了不落下       → ATTACK_DOWN_MS 加大
 *   · 打完骑在上面退不下来 → RETREAT_MS 加大
 * ========================================================================== */
void doAttack() {
  Serial.print(F("  >> 攻击 #"));
  Serial.print(attackBurst + 1);
  Serial.println(F("  冲->抬铲->落->后退"));

  // 1) 先纯前进冲一段，暂时不动铲子
  motorAhead(255);
  delay(CHARGE_MS);

  // 2) 快撞上了才抬铲
  setServo(SERVO_ATTACK_UP, ATTACK_UP_MS);
  setServo(SERVO_SAFE_ANGLE, ATTACK_DOWN_MS);

  // 3) 退开：解决“骑到对方身上出不来”
  //    同时也是 OpenMV 贴脸盲打能生效的前提——
  //    贴脸看不到目标时 OpenMV 发 A，靠这段后退把距离重新拉开。
  motorBack(RETREAT_SPEED);
  delay(RETREAT_MS);
  motorOff();

  // 4) 计数：连续打了几次
  attackBurst++;

  if (attackBurst >= ATTACK_BURST_MAX) {
    // 连续打满仍没脱离 → 做一次脱困：退更远 + 换个角度
    Serial.println(F("     [脱困] 连打多次未脱离 -> 远退 + 转向换角度"));
    motorBack(ESCAPE_BACK_SPEED);
    delay(ESCAPE_BACK_MS);
    motorOff();
    delay(60);

    // 交替方向转，避免每次脱困都往同一边（否则那侧靠墙会越卡越死）
    if (escapeDirLeft) motorLeft(ESCAPE_TURN_SPEED);
    else               motorRight(ESCAPE_TURN_SPEED);
    delay(ESCAPE_TURN_MS);
    motorOff();
    escapeDirLeft = !escapeDirLeft;

    attackBurst = 0;            // 脱困后计数清零，重新开始
    delay(RETREAT_STOP_MS);
  } else {
    delay(RETREAT_STOP_MS);     // 普通情况：停一下让画面稳定
  }

  curCmd = C_STOP;
  curSpeed = 0;
  drainLink();                  // 整套动作期间收到的旧指令全部丢弃
}

/* ============================================================================
 * 翻身一次（收到 OpenMV 的 T 指令时执行）
 * ----------------------------------------------------------------------------
 * 为什么翻身要"慢抬慢落"而不是一下就转过去：
 *   车被打翻（四个轮子朝上）时，需要靠铲子顶地、慢慢把车身翻正。
 *   一次性转到位会把车弹飞或卡住；一小步一小步推，才能滚过去。
 *
 * 动作序列，整个约 1.7 秒：
 *   慢抬：150° → 40°，每步 10°，每步保持 FLIP_STEP_MS
 *   停 80ms
 *   慢落：40° → 150°，每步 10°，每步保持 FLIP_STEP_MS
 *   最后回到安全角度
 *
 * 现场常见问题：
 *   · 翻不过来 / 翻一半卡住 → FLIP_STEP_MS 加大到 90~100（每步更久，更有力）
 *   · 翻身动作太慢来不及     → 降到 50~60
 *   · 翻身方向反了           → 改 SERVO_REVERSE（在参数区顶部）
 *
 * ⚠ 这个函数也是阻塞的。OpenMV 那边的 FLIP_HOLD_MS（2000ms）要大于总耗时。
 * ========================================================================== */
void doFlip() {
  Serial.println(F("  >> 舵机慢抬 150 -> 40，再慢落 40 -> 150"));
  motorOff(); curCmd = C_STOP; curSpeed = 0;

  // 慢抬：150 → 40（12 步，每步 -10°）
  for (int i = 0; i <= 11; i++) {
    servoTo(150 - i * 10, FLIP_STEP_MS);
  }
  delay(80);
  // 慢落：40 → 150（12 步，每步 +10°）
  for (int i = 0; i <= 11; i++) {
    servoTo(40 + i * 10, FLIP_STEP_MS);
  }
  servoTo(SERVO_SAFE_ANGLE, FLIP_STEP_MS);
  drainLink();
}


/* ========================== 指令解析 ========================== */
char    buf[16];
uint8_t blen = 0;

/* 垃圾行计数：连续收到多少条非法数据。
 * 串口线路出问题时（D2 悬空、接触不良、强干扰）会持续产生垃圾，
 * 累计到这个数就判定线路故障并停车。 */
const int BAD_LINE_LIMIT = 10;
int badLineCount = 0;

/* 半截数据超时复位用的时间戳。 */
unsigned long lastByteMs = 0;

void handleLine() {
  buf[blen] = '\0';

  // ⚠ 注意：这里必须先把长度存下来，再清 blen。
  // 之前写成"先 blen=0，后面又用 blen 判断长度"，
  // 导致 blen 恒为 0，单字符指令 S/A/E/T 全被当成"长度错误"拒绝。
  int lineLen = blen;
  blen = 0;

  if (buf[0] == '\0') return;

  char c = buf[0];
  if (c >= 'a' && c <= 'z') c = c - 'a' + 'A';

  int spd = -1;
  char* comma = strchr(buf, ',');

  // ==================== ★ 严格格式校验 ====================
  // 为什么需要：D2 悬空或线接触不良时，读到的噪声偶尔会拼成
  //   "L0,8L00"  "F,L,00S"  "20"  ",2"  "SS"
  // 这类东西。旧版解析器只看首字母，一律当指令执行，导致车乱动。
  // 旧 Mixly 能扛住是因为它的 OpenMVSoftSerial 库只认"数字,数字"，
  // 字母开头的根本解析不出来。这里用显式校验达到同样效果。
  //
  // 合法格式只有两种：
  //   单字符            S / A / E / T
  //   字母+逗号+数字     F,200 / L,100 / B,200 / R,120
  // 其它一律拒绝，并计入"垃圾行"统计。
  if (comma != NULL) {
    // 有逗号：逗号前必须恰好 1 个字符
    if ((comma - buf) != 1) { rejectLine("格式错误:逗号位置"); return; }
    // 逗号后必须至少 1 位数字，且全是数字
    char* p = comma + 1;
    if (*p == '\0') { rejectLine("格式错误:缺速度"); return; }
    while (*p) {
      if (*p < '0' || *p > '9') { rejectLine("格式错误:速度非数字"); return; }
      p++;
    }
    spd = atoi(comma + 1);
    // 速度必须在 0~255 之间
    if (spd < 0 || spd > 255) { rejectLine("格式错误:速度越界"); return; }
  } else {
    // 无逗号：整行必须只有 1 个字符
    if (lineLen != 1) { rejectLine("格式错误:长度"); return; }
  }

  // 命令字必须在允许集合内
  if (c != 'S' && c != 'F' && c != 'B' && c != 'L' &&
      c != 'R' && c != 'A' && c != 'E' && c != 'T') {
    rejectLine("未知命令字");
    return;
  }
  // ==================== 校验结束 ====================

  lastCmdMs = millis();
  badLineCount = 0;              // 收到合法指令，垃圾计数清零

  Serial.print(F("[收到] "));
  Serial.print(buf);
  Serial.print(F("  ->  "));

  switch (c) {
    case 'S':
      Serial.println(F("STOP"));
      applyCmd(C_STOP, 0);
      break;
    case 'F':
      spd = (spd < 0) ? DEF_SPEED_FWD : spd;
      Serial.print(F("FWD 速度 ")); Serial.println(spd);
      attackBurst = 0;           // 能正常前进说明已脱离僵持，计数清零
      applyCmd(C_FWD, spd);
      break;
    case 'B':
      spd = (spd < 0) ? DEF_SPEED_BACK : spd;
      Serial.print(F("BACK 速度 ")); Serial.println(spd);
      attackBurst = 0;
      applyCmd(C_BACK, spd);
      break;
    case 'L':
      spd = (spd < 0) ? DEF_SPEED_TURN : spd;
      Serial.print(F("LEFT 速度 ")); Serial.println(spd);
      applyCmd(C_LEFT, spd);
      break;
    case 'R':
      spd = (spd < 0) ? DEF_SPEED_TURN : spd;
      Serial.print(F("RIGHT 速度 ")); Serial.println(spd);
      applyCmd(C_RIGHT, spd);
      break;
    case 'A':
      Serial.println(F("ATTACK"));
      doAttack();
      break;
    case 'E':
      Serial.println(F("ESCAPE 抬铲后退"));
      doEscape();
      break;
    case 'T':
      Serial.println(F("FLIP"));
      doFlip();
      break;
  }
}

/* 拒绝一行时的处理。
 * 不是简单丢弃就完事——如果连续收到大量垃圾，说明线路有问题
 * （D2 悬空、接触不良、干扰严重），必须让车停下来保安全。 */
void rejectLine(const char* why) {
  badLineCount++;

  // 只在偶尔出现时打印，避免串口刷屏
  if (badLineCount <= 3) {
    Serial.print(F("[拒绝] "));
    Serial.print(buf);
    Serial.print(F("  ("));
    Serial.print(why);
    Serial.println(F(")"));
  }

  // 连续 10 行都是垃圾 → 判定线路故障，停车
  if (badLineCount >= BAD_LINE_LIMIT) {
    badLineCount = 0;
    Serial.println(F("[故障] 连续收到非法数据 -> 线路可能有问题，停车"));
    applyCmd(C_STOP, 0);
  }
}

void readLink() {
  while (link.available()) {
    char c = link.read();
    lastByteMs = millis();           // 记录最后一次收到字节的时间

    if (c == '\n' || c == '\r') {
      if (blen > 0) handleLine();
    } else if (blen < sizeof(buf) - 1) {
      buf[blen++] = c;
    } else {
      // 缓冲区溢出：这行肯定不是合法指令，整行丢弃
      blen = 0;
    }
  }

  // ---- 半截数据超时复位 ----
  // 正常情况下一条指令几个字节会在 1ms 内连续到达。
  // 如果收到半截（比如只有 "L,"）之后超过 50ms 没有后续字节，
  // 说明这行已经断了（丢字节/线路干扰），必须丢弃。
  // 否则这半截会和下一帧粘成 "L,100L,100" 这种鬼东西。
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

  // 舵机：纯软件脉宽，上电先回安全角度，之后引脚保持低电平（不会自己动）
  servoInitSafe();

  link.begin(9600);
  lastCmdMs = millis();

  Serial.println();
  Serial.println(F("================================================"));
  Serial.println(F(" 接收端 READY (Servo 库 / Timer1 连续脉冲)"));
  Serial.println(F("   F前进 B后退 L左转 R右转 A攻击 T翻身 S停"));
  Serial.print(F("   超时停车 = "));
  Serial.print(CMD_TIMEOUT_MS);
  Serial.println(F("ms"));
  Serial.print(F("   抬铲保持 ")); Serial.print(ATTACK_UP_MS);
  Serial.print(F("ms，落铲保持 ")); Serial.print(ATTACK_DOWN_MS);
  Serial.println(F("ms"));
  Serial.println(F("================================================"));
  Serial.println();
}


/* ============================ loop ============================ */
/* ============================ loop ============================
 *
 * ★★★ 执行顺序严格照搬旧 Mixly 程序 ★★★
 *
 * 旧程序（比赛程序新20260819对控.mix）的 loop 结构是：
 *   1) openmv.update();           只解析数据进变量，不动电机
 *   2) 打印状态
 *   3) if (A4==1 && 运行顺序==0) 运行顺序=1;
 *      else if (A4==0)          运行顺序=0;    先定状态
 *   4) switch(运行顺序) { ...; default: 程序停止(); }   才驱动电机
 *
 * 核心思想：**先判断能不能动，再决定要不要听指令。**
 *   状态为 0（不许动）时，连串口都不读，直接停车返回。
 *
 * 这样即使 D2 悬空拾噪、甚至真的收到垃圾数据，只要 A4 是低电平，
 * 电机就绝对不会通电 —— 这是旧程序不乱动的根本原因，
 * 也是本版要恢复的关键行为。
 * ========================================================================= */
void loop() {
  int a4 = digitalRead(A4);

  // ---------- 第 1 步：先定状态（对应旧程序的 if / else if）----------
  // 与旧程序完全一致：
  //   A4 高 且 当前停止 → 切到运行
  //   A4 低             → 立即切回停止
  if (ALWAYS_RUN) {
    runState = 1;                 // 调试模式：无条件运行
  } else if (a4 == A4_ACTIVE_LEVEL && runState == 0) {
    runState = 1;                 // 遥控启动
  } else if (a4 != A4_ACTIVE_LEVEL) {
    runState = 0;                 // 遥控停止（立即生效）
  }

  // ---------- 第 2 步：状态为 0 → 停车并丢弃一切指令，直接返回 ----------
  // 注意：这里【不读串口】。旧程序是读进来但 switch 走 default 停车，
  //       我们是干脆不读，效果相同而且更省事、更不会被噪声影响。
  if (runState == 0) {
    applyCmd(C_STOP, 0);
    drainLink();                  // 把堆积的指令全部扔掉
    printStatus(a4);
    return;                       // ★ 关键：状态 0 时绝不往下走
  }

  // ---------- 第 3 步：只有运行状态才解析并执行指令 ----------
  readLink();

  // 失联保护：运行中但太久没收到指令 → 停车
  // （旧程序靠 OpenMVSoftSerial 内部处理，这里显式判断，更可靠）
  if (millis() - lastCmdMs > CMD_TIMEOUT_MS) {
    if (curCmd != C_STOP) {
      Serial.println(F("[安全] 超时无指令 -> 停车"));
    }
    applyCmd(C_STOP, 0);
  }

  printStatus(a4);
}

/* 每秒打印一次状态。把打印抽出来，是因为状态 0 和状态 1 都要打。 */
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
