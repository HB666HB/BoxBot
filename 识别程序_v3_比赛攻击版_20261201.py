import sensor, image, time, random, math
from pyb import UART

# ============================================================================
# BOXBOT 视觉大脑（OpenMV）· 比赛攻击版 v3
# ----------------------------------------------------------------------------
# 版本   : 20261201_v3_比赛攻击版（保留训练/实战切换）
# 配套   : ArduinoProgram_v3_比赛攻击版（纯软件舵机 + G/H/V）
# 依据   : 《2026 省选拔赛轻量级规则速查》+《OpenMV LAB 颜色调参速查手册》
#
# 【本版按比赛规则做的针对性设计】（0.8×0.8m 钢化玻璃格斗仓 / 120 秒 / KO 得 100 分）
#   1) 进攻性拉满：低确认帧数、短冷却、绕侧紧逼、贴脸果断抬铲、KO 取向往边线压。
#   2) 但不弄坏铲子：
#        · 冲撞速度在单片机端限速（不用满速 255），抬铲前必须基本对准；
#        · 打偏（横向误差大）先退半步再对，绝不斜着抬铲撞铲；
#        · 贴到自己这边边线先退，不拿铲子怼墙；
#        · 连打无进展自动 E 抬铲脱离，避免原地硬磨。
#   3) 规则红线：对方在 OOTA 读秒 10 秒内禁止进攻/干扰（RESPECT_OOTA）。
#        单目无法精确判定，这里用“目标跑到画面最外侧且不是贴脸”做保守近似，
#        宁可少打一下，也不吃判负。
#   4) 必须“真识别”：每帧画动态识别框 + 文字（颜色/状态/帧率），
#        框跟着对方车走，检录时一眼能看出是视觉识别而不是跑死程序。
#   5) 好调参：现场通常只改 ACTIVE_COLOR；预设覆盖八色+中间色；
#        TUNE_OVERLAY 屏幕显示识别结果；CALIBRATE_MASK 一键看阈值选中效果。
#
# 【训练模式】透明围挡 + 黑柱支架：用黑柱判边界/判翻，过滤顶部透视背景。
#
# 【串口协议】（9600，每行一条，\n 结尾）
#   S            停止
#   F[,速度]     前进      B[,速度]  后退
#   L[,速度]     原地左转   R[,速度]  原地右转
#   G[,速度]     弧线左前（绕侧）      H[,速度]  弧线右前（绕侧）
#   A            突击一次（冲->抬铲->落->后退）
#   E            脱困一次（抬铲->长后退，不前进）
#   V            后退重扫（短后退->停车重新扫描）
#   T            翻身一次（慢抬慢落）
#
# ⚠ 波特率必须与此处一致：Arduino 端 link.begin(9600)。
# ============================================================================


# ============================================================================
#  ★★★ 现场只需要改这里：运行模式 + 对方车身颜色 ★★★
# ============================================================================
# RUN_MODE：
#   "MATCH" 实战 —— 正式白围挡场地：进攻拉满、白边判翻（默认就用这个比赛）。
#   "TRAIN" 训练 —— 透明围挡 + 黑柱支架：黑柱判边界/判翻，过滤顶部背景，
#                   全程更慢更保守，专门练走位和识别，不心疼铲子。
RUN_MODE = "MATCH"

# 对方车身颜色（赛规要求对方是同一纯色）：
#   绿 / 紫 / 红 / 蓝 / 黄 / 橙 / 粉 / 青 / 青绿 / 黄绿 / 橙红 / 深红 / 棕 / 现场
# ⚠ 现场只改这一行。改完看屏幕：有稳定白框=认到了。
ACTIVE_COLOR = "黄"

# 预设够用就留 None；需要微调时填六个数，如 (20,90,-128,-15,-25,90)
SITE_LAB = None

# ---- 调参/检录辅助开关 ----
# TUNE_OVERLAY=True：画面上显示 颜色/状态/帧率 + 动态识别框（比赛也建议开，
#                     检录时能证明是“真视觉识别”）。
TUNE_OVERLAY = True
# CALIBRATE_MASK=True：把当前阈值选中的像素涂白（调阈值时用，比赛前关掉）。
CALIBRATE_MASK = False
# SHOW_MASK：旧开关，等价于 CALIBRATE_MASK。
SHOW_MASK = False

IS_TRAIN = (RUN_MODE == "TRAIN")


# ============================================================================
#  ★★★ 现场调参速查卡（打印出来贴 OpenMV 旁边）★★★
# ----------------------------------------------------------------------------
#  99% 的情况只需要改上面两行：RUN_MODE / ACTIVE_COLOR。
#  下面是"症状 → 改哪个参数 → 往哪边改"的对照表。数字 = 当前文件里的参数名。
#
#  【识别不到对方 / 框跑一下就没】
#    · 对方颜色看起来跟预设不一样，想手工调 → 先把 CALIBRATE_MASK=True
#      再看屏幕上什么像素被涂白，按现象往下调（调完记得关回 False）：
#        涂的像素太少 → 放宽 A/B 范围（±10）或 放宽 L 下限（-10）
#        涂到天花板/地板杂色 → 收紧 A/B（±10）
#        框一闪一闪（目标太小）→ 降 BLOB_PIXELS_MIN，同时收紧 BLOB_DENSITY_MIN
#        框在目标和地面之间跳 → 收紧 ASPECT_RATIO_MIN（车体一般更"竖"一点）
#
#  【识别到了但老把别的东西当目标】
#    · 主要是"透明墙外的人/场地外背景" → TRAIN_TOP_REJECT 调大（只训练用）
#    · 地面同色 → 收紧 ASPECT_RATIO_MAX / 收紧 BLOB_DENSITY_MIN / 升 BLOB_PIXELS_MIN
#    · 比赛白围挡反光 → 升 BLOB_DENSITY_MIN，或 CORE_TIGHTEN 调大 3~5
#
#  【战术：看得到但不抬铲 / 抬铲太慢】
#    · 近距离贴脸了还不抬 → ATTACK_CONFIRM_FRAMES 从 2 降到 1
#    · 总觉得差"最后一下"不敢出铲 → ATTACK_ALIGN_PX 放宽 4px
#    · 连续贴脸几次都不抬 → ATTACK_COOLDOWN_MS 缩短 50ms
#    · 怕错过又怕铲坏（折中）→ BURST_MAX 调到 4，但每打完都回位再进
#
#  【战术：抬铲打得太狠 / 铲容易撞】
#    · 一冲就铲 → ATTACK_ALIGN_PX 收紧 4px + ATTACK_COOLDOWN_MS 加长 100ms
#    · 刚贴上就撞铲（角度不对）→ 启用 FACEOFF_HEIGHT_RATIO + 保 RECOIL_MS
#    · 抬铲慢（机械臂行程长）→ Arduino 端 LIFT_MS 加 30~50，同步加大
#      本文件的 ATTACK_HOLD_MS（≥CHARGE_MS+LIFT_MS+DROP_MS+RETREAT_MS 总和）
#
#  【战术：绕圈绕着绕着丢了 / 绕到对方边线自撞】
#    · 绕太久换方向 → ORBIT_SWITCH_MS 调小 400
#    · 绕太远 → 升 ORBIT_MIN_HEIGHT（=到这个高度才绕）
#    · 训练场地小不适合绕 → ENABLE_ORBIT=False
#    · 被对方边线卡着不动 → RESPECT_OOTA=True + EDGE_ZONE 调大
#
#  【搜索：找不到 / 搜索中停太长】
#    · 找不到就瞎转 → 加 SEARCH_SWAP_MS / 升 SEARCH_SPIN_MS
#    · 停下太长对手早跑没了 → SEARCH_REST_MS 减 100
#    · 目标跑得远也能找到 → START_SCAN_MS 加大
#
#  【安全 / 边界】
#    · 一撞墙就翻车 → FLIP_CONFIRM_FRAMES 从 4 升到 6（多几帧确认，勿误判）
#    · 训练场黑柱认不出来 → PILLAR_LAB 的 L 上限从 35 调到 45
#    · 深灰地板被当柱子 → PILLAR_LAB 的 L 上限降到 25~28
#    · 白围挡边线乱被当目标 → WHITE_MIN_PIXELS 升，或 BOUNDARY_FILL_RATIO 升
#    · 没指令也在跑 / 指令偶尔失效 → Arduino CMD_TIMEOUT_MS 从 400 升到 600
#      同时本文件 SEND_INTERVAL_MS 必须 < 它（目前 100ms，安全）
#
#  【⚙ 通用调参口诀】
#    · 想"更激进"：放宽门限、缩短延时、提高速度
#    · 想"更稳健"：收紧门限、拉长延时、降低速度
#    · 先跑 CALIBRATE_MASK 看阈值覆盖 → 再改 LAB → 再改战术阈值 → 最后改速度
# ============================================================================


# ============================================================================
# 颜色预设（不需要改）
# ============================================================================
COLOR_PRESETS = {
    "现场": {"lab": (0, 48, 6, 127, -128, -12),
             "core": (0, 60, 15, 115, -120, -20)},
    "红": {"lab": (20, 90, 20, 127, 5, 127),
           "core": (25, 88, 32, 115, 12, 110)},
    "绿": {"lab": (20, 90, -128, -15, -25, 90),
           "core": (25, 85, -110, -30, -15, 70)},
    "蓝": {"lab": (15, 85, -20, 70, -128, -15),
           "core": (20, 80, -5, 55, -115, -30)},
    "黄": {"lab": (40, 100, -35, 45, 35, 127),
           "core": (50, 95, -20, 35, 45, 115)},
    "橙": {"lab": (30, 95, 15, 127, 20, 127),
           "core": (40, 90, 30, 110, 30, 110)},
    "紫": {"lab": (20, 80, 25, 110, -100, -5),
           "core": (30, 75, 40, 95, -90, -15)},
    "粉": {"lab": (45, 100, 10, 127, -35, 55),
           "core": (55, 95, 20, 110, -25, 45)},
    # ---- 手册里的近似/中间色，现场找不到对应纯色时用 ----
    "青": {"lab": (25, 90, -90, -10, -60, 30),
           "core": (30, 88, -80, -20, -50, 20)},
    "青绿": {"lab": (25, 88, -100, -30, -40, 20),
             "core": (32, 85, -88, -38, -32, 12)},
    "黄绿": {"lab": (30, 95, -70, -10, 20, 80),
             "core": (38, 92, -60, -18, 28, 72)},
    "橙红": {"lab": (25, 90, 35, 127, 15, 90),
             "core": (35, 88, 45, 118, 22, 82)},
    "深红": {"lab": (10, 60, 30, 110, 5, 80),
             "core": (16, 58, 40, 102, 12, 72)},
    "棕": {"lab": (15, 55, 5, 70, 20, 100),
           "core": (20, 52, 12, 62, 28, 92)},
}

CORE_TIGHTEN = 12            # 核心色相对粗筛收紧多少
SITE_CORE_MANUAL = None      # 一般留 None，自动算

ENABLE_CORE_CHECK = True     # 单色目标可关掉（这里默认保留，识别更干净）
ENABLE_GEOMETRY_CHECK = True


# ==================== 阈值自动处理（不用改） ====================
def clamp_range(lo, hi, low_limit, high_limit):
    if lo > hi:
        lo, hi = hi, lo
    lo = max(low_limit, min(high_limit, lo))
    hi = max(low_limit, min(high_limit, hi))
    return lo, hi


def normalize_lab(lab):
    """六元组规范化：L 限 0~100，A/B 限 -128~127，并自动交换写反的上下限。"""
    l0, l1 = clamp_range(lab[0], lab[1], 0, 100)
    a0, a1 = clamp_range(lab[2], lab[3], -128, 127)
    b0, b1 = clamp_range(lab[4], lab[5], -128, 127)
    return (l0, l1, a0, a1, b0, b1)


def make_core(lab, tighten):
    """由粗筛自动生成核心色：A、B 各往里收 tighten，L 完全不限。"""
    l0, l1, a0, a1, b0, b1 = lab
    a0n = min(a0 + tighten, a1)
    a1n = max(a1 - tighten, a0)
    b0n = min(b0 + tighten, b1)
    b1n = max(b1 - tighten, b0)
    return (0, 100, a0n, a1n, b0n, b1n)


if SITE_LAB is not None:
    LAB_THRESHOLD = normalize_lab(SITE_LAB)
    SOURCE = "现场填写 SITE_LAB"
else:
    if ACTIVE_COLOR not in COLOR_PRESETS:
        raise ValueError("ACTIVE_COLOR 名字不对，可选: " + ", ".join(COLOR_PRESETS.keys()))
    LAB_THRESHOLD = normalize_lab(COLOR_PRESETS[ACTIVE_COLOR]["lab"])
    SOURCE = "预设 " + ACTIVE_COLOR

if SITE_CORE_MANUAL is not None:
    CORE_LAB_THRESHOLD = normalize_lab(SITE_CORE_MANUAL)
    CORE_SOURCE = "手动 SITE_CORE_MANUAL"
elif not ENABLE_CORE_CHECK:
    CORE_LAB_THRESHOLD = LAB_THRESHOLD
    CORE_SOURCE = "已关闭核心色检查"
else:
    CORE_LAB_THRESHOLD = make_core(LAB_THRESHOLD, CORE_TIGHTEN)
    CORE_SOURCE = "自动收紧 {}".format(CORE_TIGHTEN)


# ============================================================================
#  第 1 层：识别参数 —— 能不能看见真目标
# ----------------------------------------------------------------------------
#  双阈值思路（来自旧版 AI_MAX5）：LAB 粗筛把颜色范围拉大抓像素；
#  核心色 CORE 再用更窄的 A/B 范围只挑"车体正中最纯的那一块"，
#  两者同时满足才算有效 blob。实战比单色稳很多。
# ============================================================================
# 粗筛 blob 的最小像素数：太小=噪声，太大=远处小目标被切。
BLOB_PIXELS_MIN = 80 if not IS_TRAIN else 100
CORE_PIXELS_MIN = 40                        # 核心色 blob 最小像素（一般是 BLOB 的一半以内）
BLOB_MERGE = True                           # 颜色分离的两块自动并成一块（车体常被贴纸切开）
BLOB_MARGIN = 10                            # 并块的最大像素间距
BLOB_DENSITY_MIN = 0.35 if not IS_TRAIN else 0.42  # 实心度（车体比地板杂色更实心）
ASPECT_RATIO_MIN = 0.25                     # 高/宽 下限（排除扁的挡边/LED）
ASPECT_RATIO_MAX = 4.00                     # 高/宽 上限（排除细长黑柱）
TARGET_MAX_X_JUMP = 80                      # 两帧中心横向跳跃上限（像素），防跨目标跳变
TARGET_CONFIRM_FRAMES = 2                   # 连续几帧都找到才"锁目标"，防一闪而过的背景
TARGET_LOST_CONFIRM_FRAMES = 4              # 连续丢目标几帧才"彻底丢失"，防遮挡瞬间掉帧

# 训练模式：画面最上方这么多比例当作“透明墙外的背景”，不参与找目标。
# 透明墙会透视到场地外（天花板/人/别的车），它们常出现在画面上部。
#   · 训练时老把墙外的东西当目标 → 调大到 0.18~0.22
#   · 远处真目标也被切掉（看得到但被忽略）→ 调小到 0.08
TRAIN_TOP_REJECT = 0.14

# ============================================================================
#  第 2 层：距离 / 对准 / 平滑
# ----------------------------------------------------------------------------
#  远近 = max(面积占比, 高度占比)。面积受镜头角度影响大，高度受影响小，
#        两者取大，离近就更敢抬铲；贴脸时高度先爆。
#  对准 = 色块中心离画面中心近。
#  平滑 = 用历史帧中心做 60% 新值 + 40% 旧值的指数滤波，加 90ms 预测
#        补偿视觉延迟，追移动目标时车体不会在画面里左右乱摆。
# ============================================================================
CENTER_X = 160                 # QVGA 宽 320，中心 X
DEAD_ZONE = 25                 # 对准死区（像素）：目标在 ±25px 内都叫"对准了"
DEAD_ZONE_EXIT = 40            # 对准出区阈值（滞回，避免来回抖）
# 够近门限：任一满足即"够近，可攻击"。
NEAR_RATIO = 0.06              # 面积占比
NEAR_HEIGHT_RATIO = 0.30       # 高度占比 = 目标高 / 画面高

# 贴脸但高度很高、就是偏了 → 先退半步再转，防止"斜着抬铲"撞坏铲子。
FACEOFF_HEIGHT_RATIO = 0.52
RECOIL_MS = 140                # 每次退半步持续时长
RECOIL_INTERVAL_MS = 700       # 两次退半步之间至少隔 0.7s，别狂抖

# 位置平滑 + 速度预测：减少车体被追时来回摆。
CX_SMOOTH = 0.60
AIM_LOOKAHEAD_MS = 90          # 预测 90ms 后的位置（OpenMV 帧率 20fps，~4 帧）

# 对手正快速靠近 → 提前迎击（只在实战开）。
ENABLE_INCOMING = (not IS_TRAIN)
INCOMING_RATE = 0.012          # 高度占比每秒的上升率阈值
INCOMING_MIN_HEIGHT = 0.24     # 至少要够近才判"来袭"

# ============================================================================
#  第 3 层：突击节奏 —— 保护铲子（核心）
# ----------------------------------------------------------------------------
#  铲子撞断的隐性原因 = "没对准就冲进去 + 撞完还顶着 + 连击过度"。
#  所以突击必须满足三重门：① 对准 ② 够近 ③ 横向误差 ≤ ATTACK_ALIGN_PX。
#  打完强制冷却 + 连击上限，防"一撞就是死磕"。
# ----------------------------------------------------------------------------
ATTACK_CONFIRM_FRAMES = 2 if not IS_TRAIN else 3   # 连续多少帧满足三重门才真的抬铲
ATTACK_ALIGN_PX = 22 if not IS_TRAIN else 16       # 入铲对位：横向误差上限（像素）
ATTACK_COOLDOWN_MS = 350 if not IS_TRAIN else 900  # 两次突击最小间隔
BURST_MAX = 3 if not IS_TRAIN else 2               # 连击上限，超了发 E 脱困
URGENT_HEIGHT_RATIO = 0.58                         # 贴脸到这个高度时可以放宽确认帧，紧急

# ============================================================================
#  第 4 层：近距盲区 —— 贴脸看不到目标时用 E 抬铲后退
# ----------------------------------------------------------------------------
#  场景：自己车骑上对方车、镜头被对方车挡死，短时间看不到色块。
#  这时靠"最后一次看到的高度+对齐状态"判定是否处于盲区，然后发 E
#  （抬铲 + 长后退，全程不前进）把距离重新拉开。
# ============================================================================
NEAR_LOST_RATIO = 0.10      # 面积占比门限（必须够近过才进盲区判据）
NEAR_LOST_HEIGHT = 0.42    # 高度占比门限
LOST_MEMORY_MS = 700       # "刚贴脸过"的记忆窗口（毫秒）
BLIND_ATTACK_MAX = 2       # 同一盲区最多 E 几次，超过恢复正常搜索

# ============================================================================
#  第 5 层：速度 —— 按模式切换（训练整体降速，保护铲子和车）
# ============================================================================
if IS_TRAIN:
    SPEED_FWD = 160
    SPEED_MID = 150
    SPEED_NEAR = 145
    SPEED_ORBIT = 150
    SPEED_BACK = 175
    SPEED_BACK_SOFT = 130
    TURN_SPEED = 85
    FINE_TURN_SPEED = 60
    SEARCH_SPIN_SPEED = 80
    SEARCH_CREEP_SPEED = 90
    START_SCAN_SPEED = 110
    BAIT_SIDE_SPEED = 170
else:
    # 实战：进攻拉满（冲撞限速在 Arduino 端，这里放开追击速度）
    SPEED_FWD = 225
    SPEED_MID = 205
    SPEED_NEAR = 185
    SPEED_ORBIT = 195
    SPEED_BACK = 215
    SPEED_BACK_SOFT = 160
    TURN_SPEED = 115
    FINE_TURN_SPEED = 75
    SEARCH_SPIN_SPEED = 100
    SEARCH_CREEP_SPEED = 120
    START_SCAN_SPEED = 150
    BAIT_SIDE_SPEED = 205

SEND_INTERVAL_MS = 100       # 心跳间隔（必须 < Arduino 的 400ms 超时）

# 发完 A / E 后静默多久（毫秒），等 UNO 把整套动作跑完。
# ⚠ 改了 Arduino 的 CHARGE/LIFT/DROP/RETREAT/ESCAPE 之后必须同步加大这个值。
ATTACK_HOLD_MS = 1500
ESCAPE_HOLD_MS = 1300
RETREAT_HOLD_MS = 1000       # V 后退重扫的静默时间

# ============================================================================
#  第 6 层：方向修正 —— "转一小段 → 停下复查 → 再决定" 的脉冲式转向
# ----------------------------------------------------------------------------
#  不连续原地转，而是"短脉冲转 + 停下来等图像更新 + 再转"。
#  好处：避免"越转越歪"（视觉闭环跟不上高速原地转）。
# ============================================================================
TURN_GAIN = 1.0                # 每像素误差对应转多少 ms（= 1ms/px）
TURN_PULSE_MIN_MS = 110        # 最小脉冲（像素误差很小时，别短到电机不动）
TURN_PULSE_MAX_MS = 260        # 最大脉冲（误差极大时也别一次转太多）
TURN_SETTLE_MS = 170           # 转完停下看图像的等待时间

# ============================================================================
#  第 7 层：搜索 —— "转一会儿 → 停一会儿 → 前探一点"
# ----------------------------------------------------------------------------
#  找不到目标就按这三步循环；每 SEARCH_SWAP_MS 换方向。
#  丢目标时优先朝"最后看到目标的那一侧"开始转，找回更快。
# ============================================================================
SEARCH_SPIN_MS = 480        # 转的时长
SEARCH_REST_MS = 400        # 停下看的时长
SEARCH_SWAP_MS = 1800       # 多久换一个方向
SEARCH_CREEP_MS = 220       # 前探的时长

# ============================================================================
#  第 8 层：战术 —— 弧线绕侧 + 诱骗 + 后撤重扫
# ----------------------------------------------------------------------------
#  RUSH  直冲对准后抬铲；
#  ORBIT 中距离用 G/H 弧线绕侧（目标放侧前方），够近就切入 RUSH；
#  BAIT  快速侧闪诱使对手偏离原位置；
#  久攻不下 / 贴边 → V 后退重扫（清掉所有状态重来）。
# ============================================================================
ENABLE_ORBIT = True
ORBIT_PCT_FIRST = 45         # 第一次接敌就有 45% 概率直接进入绕圈
ORBIT_EXTRA_PX = 22          # 绕圈把目标额外推到侧前方的偏移量
ORBIT_BIAS_MAX = 100         # 侧前方偏移上限（像素）
ORBIT_MIN_HEIGHT = 0.13      # 目标高度占比 ≥ 这个才开始绕（太远先直冲拉近）
ORBIT_SWITCH_MS = 1800       # 绕太久没机会 → 换方向
ENABLE_BAIT = (not IS_TRAIN) # 训练场地小关闭；实战开
BAIT_CHANCE = 16             # 有 16% 概率接敌后先诱骗
BAIT_STOP_MS = 180           # 诱骗时先停住晃一下
BAIT_SIDE_MS = 380           # 再侧闪多久
USELESS_DRIVE_MS = 6000      # 多久没进展就 V 重扫（高度超过历史最佳 +3% 算"有进展"）
RETREAT_COOLDOWN_MS = 2500   # 两次 V 至少隔多久
PROGRESS_HEIGHT_GAIN = 0.03  # 高度增益阈值

# ============================================================================
#  第 8.5 层：OOTA 规则保护（比赛判负红线）
# ============================================================================
# 规则：对方进入 OOTA 区、正在读秒（10 秒）时，禁止进攻或干扰，否则判负。
#   单目无法精确判断对方是否已进 OOTA，这里做保守近似：
#   目标中心跑进画面最外侧 EDGE_ZONE 一圈，且高度不够大（不是贴脸挤在一起），
#   就认为它可能已在边线/OOTA → 本帧不抬铲、停车观察，等它自己出来。
#   · 想更保守（宁可少打）→ EDGE_ZONE 调到 0.16
#   · 想几乎不管（更激进）  → RESPECT_OOTA = False
RESPECT_OOTA = True
EDGE_ZONE = 0.12

# ============================================================================
#  第 9 层：翻身检测
#    实战：白围挡，用“白边跑到画面上半部”判翻（旧方案，可靠）。
#    训练：透明围挡+黑柱支架，没有白边 → 用“黑柱跑到画面上半部”判翻。
# ============================================================================
FLIP_BY_WHITE_EDGE = True    # 实战用
FLIP_CONFIRM_FRAMES = 4 if not IS_TRAIN else 6
FLIP_COOLDOWN_MS = 4000
FLIP_HOLD_MS = 2000

# 是否允许训练模式用黑柱判翻（默认开；因透明场地没白边，只能靠它）。
#   · 训练老误翻 → 改成 False，只保留“全黑兜底”判翻
TRAIN_FLIP_BY_PILLAR = True
# 黑柱白像素（其实是黑像素）占比达到多少才按黑柱判翻。
PILLAR_DOMINANT_MIN = 0.012
PILLAR_TOP_FLIP_RATIO = 0.72

# 全黑兜底：镜头被挡死 / 掉暗处
ENABLE_BLACKOUT_FLIP = True
BLACKOUT_L_MEAN = 10
BRIGHT_REF_MIN = 25
BRIGHT_MEMORY_MS = 8000
WHITEOUT_L_MEAN = 245

# ---- 实战白边阈值 ----
WHITE_EDGE_LAB = (70, 100, -20, 20, -20, 20)
WHITE_MIN_PIXELS = 250
WHITE_TOP_RATIO = 0.60
WHITE_DOMINANT_MIN = 0.08
WHITE_MAX_RATIO = 0.65
WHITE_BAND_SPLIT = 0.50

# ---- 实战：半透明白边界（判“贴边”）----
BOUNDARY_LAB = (52, 100, -22, 22, -22, 22)
BOUNDARY_FILL_RATIO = 0.32
BOUNDARY_FILL_MS = 1200

# ---- 训练：黑柱阈值（判边界 + 判翻）----
# 黑柱是很暗、几乎无彩色的竖条。L 很低（0~35），A/B 接近 0。
#   · 明显黑柱却选不中 → 把 L 上限从 35 提到 45
#   · 深灰地板也被选进来 → 把 L 上限降到 25~28
PILLAR_LAB = (0, 35, -22, 22, -22, 22)
PILLAR_MIN_PIXELS = 120
PILLAR_ASPECT_MIN = 1.60     # 高/宽，过滤掉扁的黑色车体
PILLAR_DENSITY_MIN = 0.20
PILLAR_MARGIN = 6
# 黑柱像素占画面比例超过这个值 → 认为贴到透明围挡边上了。
PILLAR_BOUNDARY_RATIO = 0.10
PILLAR_FILL_MS = 1000

# ============================================================================
#  第 10 层：摄像头 + 串口
# ============================================================================
CAMERA_SETTLE_MS = 3000
LOCK_CAMERA_SETTINGS = True
UART_NUM = 3
BAUDRATE = 9600              # ⚠ 必须和 Arduino 端一致

# 自动开局扫场（找对手）；比赛可配合裁判 GO，这里没有 GO 就一直工作。
START_SCAN_MS = 1200 if IS_TRAIN else 2500

# ============================================================================
#  摄像头初始化
# ============================================================================
sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)
sensor.set_hmirror(True)
sensor.set_vflip(True)

print("=" * 52)
print("BOXBOT v2  模式 = {}".format("训练(TRAIN)" if IS_TRAIN else "实战(MATCH)"))
print("阈值来源 : {}".format(SOURCE))
print("粗筛 lab : {}".format(LAB_THRESHOLD))
print("核心 core: {}  ({})".format(CORE_LAB_THRESHOLD, CORE_SOURCE))
print("摄像头校准中，请让镜头朝向空场地...")
print("=" * 52)

sensor.skip_frames(time=CAMERA_SETTLE_MS)

if LOCK_CAMERA_SETTINGS:
    try:
        g = sensor.get_gain_db()
        e = sensor.get_exposure_us()
        w = sensor.get_rgb_gain_db()
        sensor.set_auto_gain(False, gain_db=g)
        sensor.set_auto_exposure(False, exposure_us=e)
        sensor.set_auto_whitebal(False, rgb_gain_db=w)
        print("曝光/增益/白平衡已锁定")
    except Exception as err:
        print("摄像头参数锁定失败，继续自动模式:", err)

uart = UART(UART_NUM, BAUDRATE)
uart.init(BAUDRATE, bits=8, parity=None, stop=1)
clock = time.clock()


# ============================================================================
#  固件兼容层（v4 方法 / v5 属性；绘图坐标 v4 分开传 / v5 元组）
# ============================================================================
def _blob_field(blob, name):
    v = getattr(blob, name)
    return v() if callable(v) else v


def bl_pixels(blob):
    return _blob_field(blob, "pixels")


def bl_cx(blob):
    return _blob_field(blob, "cx")


def bl_cy(blob):
    return _blob_field(blob, "cy")


def bl_w(blob):
    return _blob_field(blob, "w")


def bl_h(blob):
    return _blob_field(blob, "h")


def bl_density(blob):
    return _blob_field(blob, "density")


def bl_rect(blob):
    return _blob_field(blob, "rect")


DRAW_NEEDS_TUPLE = None


def probe_draw_api(img):
    try:
        img.draw_cross((1, 1))
        return True
    except TypeError:
        try:
            img.draw_cross(1, 1)
            return False
        except TypeError:
            return True


def draw_cross(img, x, y, color=(255, 255, 255)):
    if DRAW_NEEDS_TUPLE:
        img.draw_cross((x, y), color=color)
    else:
        img.draw_cross(x, y, color=color)


def draw_rect(img, r, color=(255, 255, 255)):
    img.draw_rectangle(r, color=color)


def draw_text(img, x, y, s, color=(255, 255, 255)):
    if DRAW_NEEDS_TUPLE:
        img.draw_string((x, y), s, color=color)
    else:
        img.draw_string(x, y, s, color=color)


def st_l_mean(stats):
    v = getattr(stats, "l_mean")
    return v() if callable(v) else v


def st_l_stdev(stats):
    v = getattr(stats, "l_stdev")
    return v() if callable(v) else v


# ============================================================================
#  翻身检测
# ============================================================================
def white_edge_position(img):
    """统计白色挡边像素在上/下各多少。返回 (总数, 上半, 下半)。"""
    blobs = img.find_blobs(
        [WHITE_EDGE_LAB],
        pixels_threshold=WHITE_MIN_PIXELS,
        merge=True,
        margin=5,
    )
    if not blobs:
        return 0, 0, 0
    split_y = int(img.height() * WHITE_BAND_SPLIT)
    total = 0
    top = 0
    bottom = 0
    for b in blobs:
        n = bl_pixels(b)
        total += n
        if bl_cy(b) < split_y:
            top += n
        else:
            bottom += n
    return total, top, bottom


def pillar_blobs(img):
    """找出画面里的黑柱子（暗、竖长、较实心）。返回过滤后的 blob 列表。"""
    blobs = img.find_blobs(
        [PILLAR_LAB],
        pixels_threshold=PILLAR_MIN_PIXELS,
        merge=True,
        margin=PILLAR_MARGIN,
    )
    if not blobs:
        return []
    out = []
    for b in blobs:
        w = bl_w(b)
        h = bl_h(b)
        if w < 1 or h < 1:
            continue
        if h / float(w) < PILLAR_ASPECT_MIN:      # 太扁，不是柱子
            continue
        if bl_density(b) < PILLAR_DENSITY_MIN:
            continue
        out.append(b)
    return out


def analyze_pillars(img):
    """一次性统计黑柱：总数、上下分布、是否贴边。

    返回 (total, top, bottom, ratio, ahead)
      total/top/bottom : 黑柱像素在上/下半的分布
      ratio            : 黑柱像素占全画面比例
      ahead            : 是否有一根粗黑柱就在正前方（中央、下半、够大）
    """
    blobs = pillar_blobs(img)
    if not blobs:
        return 0, 0, 0, 0.0, False

    h = img.height()
    w = img.width()
    split_y = int(h * 0.5)
    total = 0
    top = 0
    bottom = 0
    ahead = False
    for b in blobs:
        n = bl_pixels(b)
        total += n
        if bl_cy(b) < split_y:
            top += n
        else:
            bottom += n
        # 正前方的粗黑柱：中心在中间 40% 横向带、下半部、像素够多
        if (w * 0.30 <= bl_cx(b) <= w * 0.70 and
                bl_cy(b) >= h * 0.45 and
                n >= PILLAR_MIN_PIXELS * 2):
            ahead = True

    ratio = total / float(w * h)
    return total, top, bottom, ratio, ahead


def frame_is_flipped(img):
    """判断是否翻车。返回 (是否翻了, 说明, 附加信息)。

    实战：白边跑到上半部 → 翻。
    训练：黑柱跑到上半部 → 翻（透明场地没有白边）。
    两者都带“全黑兜底”（镜头被挡死/掉暗处）。
    """
    global bright_ref, last_bright_ms

    total = top = bottom = 0
    if IS_TRAIN:
        # 复用主循环本帧已经算好的黑柱统计，避免重复 find_blobs（省算力）
        total, top, bottom = pil_total, pil_top, pil_bottom
        dominant_min = PILLAR_DOMINANT_MIN
        top_ratio_need = PILLAR_TOP_FLIP_RATIO
        used = TRAIN_FLIP_BY_PILLAR
    else:
        total, top, bottom = white_edge_position(img)
        dominant_min = WHITE_DOMINANT_MIN
        top_ratio_need = WHITE_TOP_RATIO
        used = FLIP_BY_WHITE_EDGE

    area = img.width() * img.height()
    if used and total >= area * dominant_min:
        if total > area * WHITE_MAX_RATIO:
            return False, "", (total, top, bottom)
        top_ratio = top / float(total)
        if top_ratio >= top_ratio_need:
            return True, "边界在上方(%.0f%%)" % (top_ratio * 100), (total, top, bottom)
        return False, "", (total, top, bottom)

    # 全黑 / 全白兜底
    if ENABLE_BLACKOUT_FLIP:
        stats = img.get_statistics()
        mean_l = st_l_mean(stats)
        now = time.ticks_ms()
        if mean_l >= BRIGHT_REF_MIN:
            bright_ref = mean_l
            last_bright_ms = now
        if (mean_l <= BLACKOUT_L_MEAN and bright_ref >= BRIGHT_REF_MIN and
                time.ticks_diff(now, last_bright_ms) <= BRIGHT_MEMORY_MS):
            return True, "突发全黑(亮度%.0f)" % mean_l, (total, top, bottom)
        if mean_l >= WHITEOUT_L_MEAN:
            return True, "全白(亮度%.0f)" % mean_l, (total, top, bottom)

    return False, "", (total, top, bottom)


# ============================================================================
#  贴边检测：实战看半透明白边界，训练看黑柱
# ============================================================================
def boundary_ratio(img):
    lab = PILLAR_LAB if IS_TRAIN else BOUNDARY_LAB
    blobs = img.find_blobs(
        [lab],
        pixels_threshold=WHITE_MIN_PIXELS,
        merge=True,
        margin=5,
    )
    if not blobs:
        return 0.0
    total = 0
    for b in blobs:
        total += bl_pixels(b)
    return total / float(img.width() * img.height())


# ============================================================================
#  识别
# ============================================================================
def blob_pass_geometry(blob):
    if bl_pixels(blob) < BLOB_PIXELS_MIN:
        return False
    if not ENABLE_GEOMETRY_CHECK:
        return True
    if bl_density(blob) < BLOB_DENSITY_MIN:
        return False
    w = bl_w(blob)
    h = bl_h(blob)
    if w < 1 or h < 1:
        return False
    aspect = h / float(w)
    return ASPECT_RATIO_MIN <= aspect <= ASPECT_RATIO_MAX


def blob_pass_core_color(img, blob):
    if not ENABLE_CORE_CHECK:
        return True
    core = img.find_blobs(
        [CORE_LAB_THRESHOLD],
        pixels_threshold=CORE_PIXELS_MIN,
        merge=True,
        margin=BLOB_MARGIN,
        roi=bl_rect(blob),
    )
    return bool(core)


def find_tracked_target(img, previous_x):
    """找本帧目标。训练模式额外过滤画面顶部“透明墙外背景”。"""
    blobs = img.find_blobs(
        [LAB_THRESHOLD],
        pixels_threshold=BLOB_PIXELS_MIN,
        merge=BLOB_MERGE,
        margin=BLOB_MARGIN,
    )
    if not blobs:
        return None

    top_reject_y = img.height() * TRAIN_TOP_REJECT
    valid = []
    for b in blobs:
        if not blob_pass_geometry(b):
            continue
        # 训练：顶部背景带里的一律不要（多半是透明墙外的东西）
        if IS_TRAIN and bl_cy(b) < top_reject_y:
            continue
        if not blob_pass_core_color(img, b):
            continue
        valid.append(b)
    if not valid:
        return None

    if previous_x is not None:
        nearby = [b for b in valid if abs(bl_cx(b) - previous_x) <= TARGET_MAX_X_JUMP]
        if nearby:
            valid = nearby
    return max(valid, key=lambda b: bl_pixels(b))


# ============================================================================
#  通信
# ============================================================================
def send_cmd(cmd, speed=None):
    if speed is None:
        uart.write(cmd + "\n")
    else:
        uart.write(cmd + "," + str(speed) + "\n")


def mask_show(img):
    if SHOW_MASK or CALIBRATE_MASK:
        img.binary([LAB_THRESHOLD])


def angle_wrap(a):
    while a > 180.0:
        a -= 360.0
    while a < -180.0:
        a += 360.0
    return a


# ============================================================================
#  主循环状态
# ============================================================================
tracked_x = None
seen_frames = 0
lost_frames = 0
confirmed = False
aligned = False

# 搜索状态机
search_dir = "L"
search_phase = "rest"
search_phase_ms = time.ticks_ms()
last_swap_ms = time.ticks_ms()

# 进攻节奏：rush 直冲 / orbit 绕圈 / bait 诱骗
phase = "rush"
orbit_dir = 1
orbit_start_ms = time.ticks_ms()
bait_start_ms = 0
bait_dir = 1
last_attack_ms = 0
recover_until = 0
recover_after_attack = False
last_offense_ms = time.ticks_ms()

# 方向修正状态机
turn_state = "idle"
turn_dir = "L"
turn_len = 0
turn_start_ms = 0
turn_look_len = 0

# 位置平滑 / 预测
cx_smooth = None
cx_ms = 0
last_seen_side = None

last_send_ms = 0
last_cmd = ""
last_spd = None
in_attack = False
attack_start_ms = 0
attack_hold_ms = ATTACK_HOLD_MS
last_action = ""

flip_frames = 0
last_flip_ms = 0
in_flip = False
flip_start_ms = 0

# 全黑参考
bright_ref = 0.0
last_bright_ms = 0

# 突击确认 / 连击 / 冷却
attack_frames = 0
attack_burst = 0

# 近距盲区记忆
last_seen_area = 0.0
last_seen_height = 0.0
last_seen_aligned = False
last_seen_ms = 0
blind_attack_count = 0
last_recoil_ms = 0
recoil_until = 0

# 无进展 / 贴边 → 后退重扫
in_retreat = False
retreat_start_ms = 0
last_retreat_ms = 0
last_progress_ms = time.ticks_ms()
chase_best_height = 0.0
boundary_now = 0.0
boundary_fill_since = None

# 训练黑柱统计（每帧更新一次，翻身边界共用）
pil_total = 0
pil_top = 0
pil_bottom = 0
pil_ratio = 0.0
pil_ahead = False

frame_no = 0
last_print_ms = 0
PRINT_INTERVAL_MS = 250

DRAW_NEEDS_TUPLE = probe_draw_api(sensor.snapshot())
print("绘图接口: {}".format("v5+（元组）" if DRAW_NEEDS_TUPLE else "v4.x（分开传）"))

match_start_ms = time.ticks_ms()
start_scan_until = match_start_ms + START_SCAN_MS
last_offense_ms = match_start_ms
last_progress_ms = match_start_ms
print("开局扫场 {}ms".format(START_SCAN_MS))


# ============================================================================
#  主循环
# ============================================================================
while True:
    clock.tick()
    img = sensor.snapshot()
    now = time.ticks_ms()
    frame_no += 1

    # --- 突击/脱困保持期：静默，等 Arduino 跑完整套动作 ---
    if in_attack:
        if time.ticks_diff(now, attack_start_ms) < attack_hold_ms:
            mask_show(img)
            continue
        in_attack = False
        last_cmd = ""
        last_send_ms = 0
        if last_action == "A":
            # 突击结束：先退半步再换角度（recover）
            recover_until = now + RECOIL_MS
            recover_after_attack = False
        elif last_action == "E":
            phase = "orbit"
            orbit_dir = -orbit_dir
            orbit_start_ms = now
            recover_until = 0
            last_offense_ms = now
        last_action = ""

    # --- 后退重扫执行期：静默，退完清空目标重新找 ---
    if in_retreat:
        if time.ticks_diff(now, retreat_start_ms) < RETREAT_HOLD_MS:
            mask_show(img)
            continue
        in_retreat = False
        last_cmd = ""
        last_send_ms = 0
        tracked_x = None
        cx_smooth = None
        confirmed = False
        seen_frames = 0
        lost_frames = 0
        aligned = False
        attack_frames = 0
        attack_burst = 0
        phase = "rush"
        recover_until = 0
        search_phase = "rest"
        search_phase_ms = now
        last_swap_ms = now
        last_progress_ms = now
        chase_best_height = 0.0
        boundary_fill_since = None

    # --- 翻身执行期：静默 ---
    if in_flip:
        if time.ticks_diff(now, flip_start_ms) < FLIP_HOLD_MS:
            mask_show(img)
            continue
        in_flip = False
        last_cmd = ""
        last_send_ms = 0

    # --- 训练：每帧统计一次黑柱（翻身边界共用）---
    if IS_TRAIN:
        pil_total, pil_top, pil_bottom, pil_ratio, pil_ahead = analyze_pillars(img)

    # --- 翻身检测（每帧做，和有没有目标无关）---
    unusable, reason, white_info = frame_is_flipped(img)

    blob = find_tracked_target(img, tracked_x)

    if unusable:
        flip_frames += 1
    else:
        flip_frames = 0

    if (unusable and flip_frames >= FLIP_CONFIRM_FRAMES and
            time.ticks_diff(now, last_flip_ms) >= FLIP_COOLDOWN_MS):
        send_cmd("T")
        last_flip_ms = now
        flip_frames = 0
        aligned = False
        tracked_x = None
        cx_smooth = None
        in_flip = True
        flip_start_ms = now
        phase = "rush"
        last_action = ""
        print("判定翻车({}) -> 发 T".format(reason))
        mask_show(img)
        continue

    # 本帧默认
    cmd = "S"
    spd = None
    hold = ATTACK_HOLD_MS
    area_ratio = 0.0
    height_ratio = 0.0

    if blob:
        seen_frames += 1
        lost_frames = 0
        cx_raw = bl_cx(blob)
        height_ratio = bl_h(blob) / float(img.height())
        area_ratio = bl_pixels(blob) / float(img.width() * img.height())

        # 位置平滑 + 速度预测
        if cx_smooth is None:
            cx_smooth = float(cx_raw)
            vx = 0.0
        else:
            dt_ms = time.ticks_diff(now, cx_ms)
            if dt_ms <= 0:
                dt_ms = 1
            new_cx = cx_smooth + CX_SMOOTH * (cx_raw - cx_smooth)
            vx = (new_cx - cx_smooth) * 1000.0 / dt_ms
            cx_smooth = new_cx
        cx_ms = now

        tracked_x = int(cx_smooth)
        pred_x = cx_smooth + vx * (AIM_LOOKAHEAD_MS / 1000.0)
        if pred_x < 0:
            pred_x = 0
        if pred_x > img.width() - 1:
            pred_x = img.width() - 1

        # 对手快速靠近（实战）
        incoming = 0.0
        if ENABLE_INCOMING and time.ticks_diff(now, last_seen_ms) <= 120 and last_seen_area > 0:
            incoming = height_ratio - last_seen_height

        if seen_frames >= TARGET_CONFIRM_FRAMES:
            if not confirmed:
                confirmed = True
                last_progress_ms = now
                chase_best_height = height_ratio
                if phase != "rush" and time.ticks_diff(now, last_attack_ms) > 3500:
                    phase = "rush"
                if (phase == "rush" and
                        random.randint(1, 100) <= ORBIT_PCT_FIRST):
                    phase = "orbit"
                    orbit_dir = 1 if random.randint(0, 1) else -1
                orbit_start_ms = now
                if (ENABLE_BAIT and
                        height_ratio < NEAR_HEIGHT_RATIO * 0.85 and
                        random.randint(1, 100) <= BAIT_CHANCE):
                    phase = "bait"
                    bait_start_ms = now
                    bait_dir = 1 if random.randint(0, 1) else -1

        # 有进展（高度又增大）→ 刷新计时
        if height_ratio >= chase_best_height + PROGRESS_HEIGHT_GAIN:
            chase_best_height = height_ratio
            last_progress_ms = now

        # 绕太久没机会 → 换方向
        if (phase == "orbit" and
                time.ticks_diff(now, orbit_start_ms) >= ORBIT_SWITCH_MS and
                height_ratio < NEAR_HEIGHT_RATIO):
            orbit_dir = -orbit_dir
            orbit_start_ms = now

        # 绕圈偏移：把目标放侧前方，贴脸时归零 → 突然切进去
        orbit_bias = 0
        if (ENABLE_ORBIT and phase == "orbit" and
                height_ratio >= ORBIT_MIN_HEIGHT and
                height_ratio < NEAR_HEIGHT_RATIO * 0.95):
            off = int(bl_w(blob) * 0.55) + ORBIT_EXTRA_PX
            if off > ORBIT_BIAS_MAX:
                off = ORBIT_BIAS_MAX
            orbit_bias = orbit_dir * off

        goal_x = CENTER_X + orbit_bias
        dx = cx_smooth - goal_x
        dx_pred = pred_x - goal_x
        raw_dx = cx_smooth - CENTER_X

        # OOTA 规则保护：目标跑到画面最外侧一圈、且不是贴脸 → 可能已在 OOTA 读秒
        edge_risk = (RESPECT_OOTA and
                     (cx_raw < img.width() * EDGE_ZONE or
                      cx_raw > img.width() * (1.0 - EDGE_ZONE)) and
                     height_ratio < FACEOFF_HEIGHT_RATIO)

        # 对准判定（滞回）
        if aligned:
            if abs(dx) > DEAD_ZONE_EXIT:
                aligned = False
        else:
            if abs(dx) <= DEAD_ZONE:
                aligned = True

        last_seen_area = area_ratio
        last_seen_height = height_ratio
        last_seen_aligned = aligned
        last_seen_ms = now
        last_seen_side = "L" if raw_dx < 0 else "R"
        blind_attack_count = 0

        near = (area_ratio >= NEAR_RATIO) or (height_ratio >= NEAR_HEIGHT_RATIO)
        if (not near and confirmed and incoming >= INCOMING_RATE and
                height_ratio >= INCOMING_MIN_HEIGHT):
            near = True

        # 太久没进攻 → 别绕了，压上去
        if (time.ticks_diff(now, last_offense_ms) > (8000 if not IS_TRAIN else 6000)):
            phase = "rush"
            orbit_start_ms = now

        if phase == "bait":
            if near:
                phase = "rush"
                orbit_start_ms = now
            else:
                b_elapsed = time.ticks_diff(now, bait_start_ms)
                if b_elapsed < BAIT_STOP_MS:
                    cmd = "S"
                    spd = None
                elif b_elapsed < BAIT_STOP_MS + BAIT_SIDE_MS:
                    cmd = "G" if bait_dir < 0 else "H"
                    spd = BAIT_SIDE_SPEED
                else:
                    phase = "orbit"
                    orbit_dir = bait_dir
                    orbit_start_ms = now
                    cmd = "G" if bait_dir < 0 else "H"
                    spd = SPEED_ORBIT

        elif time.ticks_diff(now, recover_until) < 0:
            # 打完一拳先退半步，再决定下一拳从哪进
            cmd = "B"
            spd = SPEED_BACK_SOFT
            turn_state = "idle"
            attack_frames = 0

        elif near and edge_risk:
            # 对方疑似在 OOTA 读秒：规则禁止进攻/干扰，停车观察，等它自己出来
            cmd = "S"
            spd = None
            attack_frames = 0
            turn_state = "idle"

        elif (aligned and near and abs(raw_dx) <= ATTACK_ALIGN_PX and
              time.ticks_diff(now, last_attack_ms) >= ATTACK_COOLDOWN_MS):
            # 对准 + 够近 + 横向误差小 + 过了冷却 → 突击
            turn_state = "idle"
            attack_frames += 1
            if (attack_frames >= ATTACK_CONFIRM_FRAMES or
                    height_ratio >= URGENT_HEIGHT_RATIO):
                attack_frames = 0
                if attack_burst >= BURST_MAX:
                    cmd = "E"
                    spd = None
                    hold = ESCAPE_HOLD_MS
                    attack_burst = 0
                    print("连击 {} 次未脱离 -> E 脱困".format(BURST_MAX))
                else:
                    cmd = "A"
                    spd = None
                    hold = ATTACK_HOLD_MS
                    attack_burst += 1
                last_attack_ms = now
                last_offense_ms = now
                # 打完换一个绕圈方向，下次从另一边进
                phase = "orbit"
                orbit_dir = -orbit_dir
                orbit_start_ms = now
            else:
                # 确认中：保持低速压近
                cmd = "F"
                spd = SPEED_NEAR

        elif aligned and near:
            # 够近但偏了一点：低速微调，别急着抬铲打偏
            attack_frames = 0
            turn_state = "idle"
            cmd = "L" if raw_dx < 0 else "R"
            spd = FINE_TURN_SPEED

        elif aligned:
            # 对准但还远：压上去；绕圈阶段保持侧前方
            attack_frames = 0
            turn_state = "idle"
            cmd = "F"
            if phase == "orbit" and height_ratio >= ORBIT_MIN_HEIGHT:
                spd = SPEED_ORBIT
            else:
                spd = SPEED_FWD if area_ratio < 0.015 else SPEED_MID

        else:
            # 没对准
            attack_frames = 0

            # 绕圈：中距离用弧线边走边绕
            if (ENABLE_ORBIT and phase == "orbit" and
                    height_ratio >= ORBIT_MIN_HEIGHT and
                    height_ratio < NEAR_HEIGHT_RATIO * 0.9 and
                    abs(dx_pred) < 120):
                turn_state = "idle"
                cmd = "G" if dx_pred < 0 else "H"
                spd = SPEED_ORBIT
            else:
                # 贴脸但偏了：先退半步再转，避免抬铲打偏 / 刮到围挡
                if (height_ratio >= FACEOFF_HEIGHT_RATIO and
                        time.ticks_diff(now, last_recoil_ms) >= RECOIL_INTERVAL_MS):
                    last_recoil_ms = now
                    recoil_until = now + RECOIL_MS

                if time.ticks_diff(now, recoil_until) < 0:
                    cmd = "B"
                    spd = SPEED_BACK_SOFT
                    turn_state = "idle"
                elif turn_state == "turn":
                    if time.ticks_diff(now, turn_start_ms) < turn_len:
                        cmd = turn_dir
                        spd = TURN_SPEED
                    else:
                        turn_state = "look"
                        turn_start_ms = now
                        turn_look_len = TURN_SETTLE_MS
                        cmd = "S"
                        spd = None
                elif turn_state == "look":
                    if time.ticks_diff(now, turn_start_ms) < turn_look_len:
                        cmd = "S"
                        spd = None
                    else:
                        turn_state = "turn"
                        turn_dir = "L" if dx_pred < 0 else "R"
                        pulse = int(abs(dx_pred) * TURN_GAIN)
                        if pulse < TURN_PULSE_MIN_MS:
                            pulse = TURN_PULSE_MIN_MS
                        if pulse > TURN_PULSE_MAX_MS:
                            pulse = TURN_PULSE_MAX_MS
                        turn_len = pulse
                        turn_start_ms = now
                        cmd = turn_dir
                        spd = TURN_SPEED
                else:
                    turn_state = "turn"
                    turn_dir = "L" if dx_pred < 0 else "R"
                    pulse = int(abs(dx_pred) * TURN_GAIN)
                    if pulse < TURN_PULSE_MIN_MS:
                        pulse = TURN_PULSE_MIN_MS
                    if pulse > TURN_PULSE_MAX_MS:
                        pulse = TURN_PULSE_MAX_MS
                    turn_len = pulse
                    turn_start_ms = now
                    cmd = turn_dir
                    spd = TURN_SPEED

        draw_rect(img, bl_rect(blob), color=(255, 255, 255))
        draw_cross(img, tracked_x, bl_cy(blob))

    else:
        # ================= 没目标 =================
        seen_frames = 0
        if confirmed:
            lost_frames += 1
            if lost_frames >= TARGET_LOST_CONFIRM_FRAMES:
                confirmed = False
                lost_frames = 0
                tracked_x = None
                cx_smooth = None
                attack_burst = 0
                chase_best_height = 0.0
                if last_seen_side is not None:
                    search_dir = last_seen_side   # 优先朝最后看到的一侧找
                search_phase = "rest"
                search_phase_ms = now
                last_swap_ms = now
        else:
            tracked_x = None
            cx_smooth = None

        aligned = False
        turn_state = "idle"
        attack_frames = 0

        near_lost = (last_seen_aligned and
                     time.ticks_diff(now, last_seen_ms) <= LOST_MEMORY_MS and
                     (last_seen_area >= NEAR_LOST_RATIO or
                      last_seen_height >= NEAR_LOST_HEIGHT))

        if time.ticks_diff(now, start_scan_until) < 0:
            # 开局多转一圈找对手
            cmd = "R"
            spd = START_SCAN_SPEED
        elif near_lost and blind_attack_count < BLIND_ATTACK_MAX:
            # 贴脸遮挡：抬铲后退（E），把距离重新拉开
            blind_attack_count += 1
            cmd = "E"
            spd = None
            hold = ESCAPE_HOLD_MS
            print("贴脸遮挡 -> E 脱困 {}/{}".format(
                blind_attack_count, BLIND_ATTACK_MAX))
        else:
            if near_lost and blind_attack_count >= BLIND_ATTACK_MAX:
                blind_attack_count = 0
                last_seen_area = 0.0
                last_seen_height = 0.0
                last_seen_aligned = False

            # 转一会儿 → 停一会儿 → 前探一点
            if time.ticks_diff(now, last_swap_ms) >= SEARCH_SWAP_MS:
                last_swap_ms = now
                search_dir = "R" if search_dir == "L" else "L"

            if search_phase == "spin":
                if time.ticks_diff(now, search_phase_ms) >= SEARCH_SPIN_MS:
                    search_phase = "rest"
                    search_phase_ms = now
                    cmd = "S"
                    spd = None
                else:
                    cmd = search_dir
                    spd = SEARCH_SPIN_SPEED
            elif search_phase == "rest":
                if time.ticks_diff(now, search_phase_ms) >= SEARCH_REST_MS:
                    search_phase = "creep"
                    search_phase_ms = now
                    cmd = "F"
                    spd = SEARCH_CREEP_SPEED
                else:
                    cmd = "S"
                    spd = None
            else:  # creep：短距离前探
                if time.ticks_diff(now, search_phase_ms) >= SEARCH_CREEP_MS:
                    search_phase = "spin"
                    search_phase_ms = now
                    cmd = search_dir
                    spd = SEARCH_SPIN_SPEED
                else:
                    cmd = "F"
                    spd = SEARCH_CREEP_SPEED

    # --- 贴边 / 长时间无进展 → 后退重扫(V) ---
    if blob is None:
        # 训练用黑柱占比判断贴边（本帧已经算过 pil_ratio，直接复用），
        # 实战用半透明白边界（隔几帧测一次，省算力）
        if IS_TRAIN:
            boundary_now = pil_ratio
            stuck_threshold = PILLAR_BOUNDARY_RATIO
            stuck_ms = PILLAR_FILL_MS
        else:
            if frame_no % 3 == 0:
                boundary_now = boundary_ratio(img)
            stuck_threshold = BOUNDARY_FILL_RATIO
            stuck_ms = BOUNDARY_FILL_MS
    else:
        boundary_now = 0.0

    if blob is None and boundary_now >= stuck_threshold:
        if boundary_fill_since is None:
            boundary_fill_since = now
    elif blob is not None:
        boundary_fill_since = None

    useless = time.ticks_diff(now, last_progress_ms) >= USELESS_DRIVE_MS
    boundary_stuck = (boundary_fill_since is not None and
                      time.ticks_diff(now, boundary_fill_since) >= stuck_ms)

    if ((useless or boundary_stuck) and
            cmd != "A" and cmd != "E" and
            time.ticks_diff(now, last_retreat_ms) >= RETREAT_COOLDOWN_MS):
        cmd = "V"
        spd = None
        boundary_fill_since = None
        print("{} -> V 后退重扫".format(
            "贴住边界" if boundary_stuck else "长时间无进展"))

    # --- 发送（去重 + 心跳）---
    if (cmd != last_cmd or spd != last_spd or
            time.ticks_diff(now, last_send_ms) >= SEND_INTERVAL_MS):
        send_cmd(cmd, spd)
        last_send_ms = now
        last_cmd = cmd
        last_spd = spd
        if cmd == "A" or cmd == "E":
            last_action = cmd
            last_offense_ms = now
            in_attack = True
            attack_start_ms = now
            attack_hold_ms = hold
            last_progress_ms = now
        elif cmd == "V":
            in_retreat = True
            retreat_start_ms = now
            last_retreat_ms = now
            last_progress_ms = now
            chase_best_height = 0.0

    # --- 调试输出（限频）---
    if time.ticks_diff(now, last_print_ms) >= PRINT_INTERVAL_MS:
        last_print_ms = now
        if IS_TRAIN:
            edge_txt = "黑柱={}%".format(int(pil_ratio * 100))
        elif FLIP_BY_WHITE_EDGE and white_info[0] > 0:
            wt, wp, wb = white_info
            edge_txt = "白={} 上{:.0f}%".format(wt, wp * 100.0 / wt)
        else:
            edge_txt = "无白边"

        print("指令={} X={} 高={} 面积={} 状态={} 节奏={} {} 帧率={:.1f}".format(
            cmd if spd is None else "{}{}".format(cmd, spd),
            tracked_x if tracked_x is not None else -1,
            "{:.2f}".format(height_ratio) if blob else "-",
            "{:.3f}".format(area_ratio) if blob else "-",
            "确认" if confirmed else "搜索",
            phase,
            ("【翻了:" + reason + "】") if unusable else edge_txt,
            clock.fps()))

    # 调试/检录叠加：动态识别框 + ASCII 文字（OpenMV 默认字体只支持 ASCII）。
    # 检录时“框跟着对方车走”就是真视觉识别的证据。
    # 用 try 包住：万一某固件 draw_string 接口不同，也不至于让主循环崩掉。
    if TUNE_OVERLAY and not (SHOW_MASK or CALIBRATE_MASK):
        try:
            draw_text(img, 4, 4, "{} v3".format("MATCH" if not IS_TRAIN else "TRAIN"),
                      color=(0, 255, 0))
            draw_text(img, 4, 18, "{} {}".format(
                "LOCK" if confirmed else "SEARCH", phase), color=(255, 255, 0))
            draw_text(img, 4, 32, "FPS {:.0f}".format(clock.fps()))
        except Exception:
            pass

    # 调参显示：最后再二值化，不影响本帧识别
    mask_show(img)
