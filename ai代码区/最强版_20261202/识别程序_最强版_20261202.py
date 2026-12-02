import sensor, image, time, random, math
from pyb import UART

# ============================================================================
# BOXBOT 视觉大脑（OpenMV）· 最强版 20261202
# ----------------------------------------------------------------------------
# 角色：眼睛 + 大脑。看颜色、锁目标、算远近/偏向，决定 F/B/L/R/G/H/A/E/V/T/P。
# 配套：ArduinoProgram_最强版_20261202（纯软件舵机 + 双向状态回执）
#
# ⚠⚠ 必须成对烧录！⚠⚠
#   本版 OpenMV 会等 Arduino 回 "R,1" 才允许运动。
#   如果只烧 OpenMV、Arduino 还是旧版（不会回 R,1），机器人会一直不动。
#   同时确认 D3（Arduino TX）-> OpenMV RX 这根线接好。
# 依据：《机器人格斗竞赛规则规程（官网10月更新版）》自动对战局 +
#       《2026 省选拔赛轻量级规则速查》+《OpenMV LAB 颜色调参速查手册》
#
# 【这一版比 20261202_1134 强在哪】
#   1) ★ 双向串口：Arduino 会回传 R,1/R,0（运行/停止）和 D（动作完成）。
#      OpenMV 因此知道"比赛有没有开始""Arduino 动作跑完没有"：
#        · 赛前 2 分钟互识别阶段绝对不发运动指令（防提前启动判负）
#        · 攻击后不再靠死等 2.5 秒，收到 D 立刻进入下一轮
#        · 裁判急停后不再往串口灌积压指令
#   2) ★ P 推土指令：近距离对准但还没到抬铲距离时，用可控时长前推，
#      把对手往 OOTA 方向顶；比"原地等冷却"更凶，也不会斜着抬铲撞坏铲子。
#   3) ★ 围挡感知终结：白围挡在正前方占比变大 = 对手已被顶到边缘，
#      这时才切"终结模式"（A 掀翻 / P 推土），打完自动后退观察，避免自己冲进 OOTA。
#   4) ★ 贴脸大色块豁免：距离极近时色块会被画面裁掉、填充率变低，
#      旧版会在这个瞬间丢目标；本版对超大色块放宽几何检查，贴脸不丢。
#   5) ★ 真识别证据：无论等待还是开打，每帧都画动态框 + 十字 + 状态字。
#      检录时框跟着对方车走，直接证明不是跑死程序。
#   6) ★ 误翻身抑制：正前方能看到确认目标时，不判"翻车"，避免对着围挡
#      误发 T 把自己翻过去。
#   7) ★ 全部原有安全设计保留：严格协议、失联停车、纯软件舵机（Arduino端）。
#
# 【这一版新增的"比赛脑子"（都在规则允许内）】
#   A) 开局抢攻：前 1.8 秒不绕侧、不诱骗，直接压上去抢第一下。
#   B) 末段全压：120 秒制最后 25 秒切 FINAL PUSH，不再等冷却、不再脱困，
#      所有近身机会都改成 P 短推，把对手往对面半区/OOTA 顶。
#   C) 掀翻转推土：A 掀翻 2 次还没解决，自动改 P 推土机连续顶，
#      不再原地反复抬铲；一旦贴到围挡再切回 A 终结。
#   D) 终结读秒保护：贴边 A/P 打完目标消失，原地守 3 秒等 OOTA 读秒，
#      不追下坑、不绕圈，避免 100 分 KO 变成自己掉下去。
#   E) 抬铲降电流：Arduino 端抬铲瞬间把驱动 PWM 从 205 降到 180，
#      降低舵机+电机同时大电流导致的掉压复位概率（可改回 CHARGE_SPEED）。
#   F) 场地坐标轴：用指令积分估算 (x,y,朝向)，把 0.8×0.8m 场地当成坐标轴；
#      贴墙时用白墙吸附修正；靠近侧墙时绕侧方向强制回中心。
#      注意：坐标以"开局车头正对对手"为 0°，摆放角度不同地图会整体旋转；
#      它只辅助搜索/回中心，不直接决定抬铲。
#   G) 360° 分区扫描：丢目标先转回最后看到的方向，再按 45° 一档扫满 360°，
#      扫不到再回到原搜索/前探，不再无脑乱转。
#   H) OOTA 自救：坐标贴近边界且看不到目标时，转向场中心开一小段，
#      尽量从 OOTA/死角脱困；开局 4 秒内不触发，避免把初始区当 OOTA。
#   I) 反向翻身 Q：T 没翻回来自动换 Q 反向摆臂再试，避免被铲翻后一直躺平。
#
# 【正式规则要点（自动局）】
#   · 120 秒，初始各 100 分；KO +100；被击翻 -1/次；赛后按重量扣分。
#   · 对方进 OOTA 10 秒出不来 = 被 KO。
#   · 自动局没有"对方读秒时禁止干扰"的条款；该条款在手动局，且规则原文
#     明确写着"轻量级中学组的智能机器人对战局无需考虑此项规则"。
#     所以本版默认继续压制（RESPECT_OOTA=False）。若现场裁判口头要求停手，
#     把 RESPECT_OOTA 改 True 即可。
#   · 裁判按安全开关后 3 秒内必须停：Arduino 端每个动作内都在查 A4，
#     实际停车延迟 < 100ms。
#
# 【串口协议】9600, 8N1, 每行一条, \n 结尾
#   OpenMV -> Arduino:
#     S 停 | F[,速度] 前进 | B[,速度] 后退 | L/R[,速度] 原地转
#     G/H[,速度] 弧线左前/右前 | A 突击 | E 脱困 | V 后退重扫 | T 翻身
#     Q 反向翻身 | P[,毫秒] 推土（铲子保持安全角，持续前推 0~2000ms）
#   Arduino -> OpenMV:
#     R,1 运行 / R,0 停止 / D 上一个阻塞动作完成
#
# 【现场只改这几行】
#   RUN_MODE      = "MATCH"  比赛；"TRAIN" 透明围挡+黑柱训练场
#   ACTIVE_COLOR  = "黄"     对方车身纯色；不知道颜色时可用 "自动"
#   SITE_LAB      = None     预设不准时填阈值编辑器底部的六个数
#
# 【调参速查（症状 -> 改哪个）】
#   认不到对方            -> 先看启动打印的"粗筛 lab"；用阈值编辑器重标 SITE_LAB
#   框一闪一闪            -> BLOB_PIXELS_MIN 80->60；A/B 范围放宽 5~10
#   把围挡/地板当目标      -> 收紧 A/B；BLOB_DENSITY_MIN 0.35->0.45
#   贴脸反而丢目标        -> CLOSE_BLOB_PIXELS 2200->1500；BOTTOM_REJECT 调小
#   不敢抬铲              -> NEAR_HEIGHT_RATIO 0.30->0.26；ATTACK_ALIGN_PX +4
#   没到跟前就抬铲        -> NEAR_HEIGHT_RATIO 0.30->0.34；ATTACK_CONFIRM_FRAMES 3
#   打完老是被反杀        -> RETREAT 相关在 Arduino 端；本文件 GUARD_MS +300
#   老在边缘把自己冲下去  -> BOUNDARY_ALERT_RATIO 0.16->0.12；FINISH_WALL_RATIO 0.10->0.14
#   搜索时转太久          -> SEARCH_SPIN_MS 450->350；SEARCH_REST_MS 350->300
#   误判翻车              -> FLIP_CONFIRM_FRAMES 6->8；WHITE_TOP_RATIO 0.62->0.70
#   最后 25 秒太莽        -> FINAL_PUSH_MS 95000->105000
#   掀翻两次后推土不狠    -> BULLDOZE_PUSH_MS 650->850
#   终结后守太久          -> FINISH_HOLD_MS 3000->2000
#   坐标漂移/乱回中心     -> 按实测标 TURN_RATE_DPS / CM_PER_SEC_FWD
#   扫描转不准            -> TURN_RATE_DPS 150->实测；SCAN_DWELL_MS 180->250
#   OOTA 误判             -> OOTA_ESCAPE_Y 28->32；OOTA_GRACE_MS 4000->6000
#   翻身翻不回来          -> 检查舵机独立供电；T/Q 摆臂角度按车体实测
# ============================================================================


# ============================================================================
#  ★★★ 现场切换区 ★★★
# ============================================================================
RUN_MODE = "MATCH"          # "MATCH" 比赛 / "TRAIN" 训练场
ACTIVE_COLOR = "黄"         # 绿/紫/红/蓝/黄/橙/粉/青/青绿/黄绿/橙红/深红/棕/现场/自动
SITE_LAB = None             # 预设够用就 None；否则填 (Lmin,Lmax,Amin,Amax,Bmin,Bmax)
CORE_TIGHTEN = 12
SITE_CORE_MANUAL = None
ENABLE_CORE_CHECK = True
ENABLE_GEOMETRY_CHECK = True

# 调参/检录显示
TUNE_OVERLAY = True         # 屏幕上画状态字（比赛也建议开）
CALIBRATE_MASK = False      # True = 显示阈值选中的像素（调阈值时用）
SHOW_MASK = False           # 旧开关，等价于 CALIBRATE_MASK

IS_TRAIN = (RUN_MODE == "TRAIN")
ACTIVE_ANY = (ACTIVE_COLOR == "自动")


# ============================================================================
# 颜色预设（现场不用改）
# ============================================================================
COLOR_PRESETS = {
    "现场": {"lab": (0, 48, 6, 127, -128, -12)},
    "红": {"lab": (20, 90, 20, 127, 5, 127)},
    "绿": {"lab": (20, 90, -128, -15, -25, 90)},
    "蓝": {"lab": (15, 85, -20, 70, -128, -15)},
    "黄": {"lab": (40, 100, -35, 45, 35, 127)},
    "橙": {"lab": (30, 95, 15, 127, 20, 127)},
    "紫": {"lab": (20, 80, 25, 110, -100, -5)},
    "粉": {"lab": (45, 100, 10, 127, -35, 55)},
    "青": {"lab": (25, 90, -90, -10, -60, 30)},
    "青绿": {"lab": (25, 88, -100, -30, -40, 20)},
    "黄绿": {"lab": (30, 95, -70, -10, 20, 80)},
    "橙红": {"lab": (25, 90, 35, 127, 15, 90)},
    "深红": {"lab": (10, 60, 30, 110, 5, 80)},
    "棕": {"lab": (15, 55, 5, 70, 20, 100)},
}

# "自动"模式用的四组宽阈值：任何合规纯色车身都会落进其中一组。
# 后面再用"饱和度"检查把白墙/灰地/黑 OOTA 排掉。
AUTO_LABS = [
    (12, 95, 10, 127, -25, 127),    # 红/橙/黄/粉/暖色
    (12, 92, -128, -8, -70, 90),    # 绿/青
    (10, 90, -35, 85, -128, -8),    # 蓝/紫
    (30, 100, -60, 55, 18, 127),    # 黄/黄绿
]


def clamp_range(lo, hi, low_limit, high_limit):
    if lo > hi:
        lo, hi = hi, lo
    lo = max(low_limit, min(high_limit, lo))
    hi = max(low_limit, min(high_limit, hi))
    return lo, hi


def normalize_lab(lab):
    l0, l1 = clamp_range(lab[0], lab[1], 0, 100)
    a0, a1 = clamp_range(lab[2], lab[3], -128, 127)
    b0, b1 = clamp_range(lab[4], lab[5], -128, 127)
    return (l0, l1, a0, a1, b0, b1)


def make_core(lab, tighten):
    l0, l1, a0, a1, b0, b1 = lab
    a0n = min(a0 + tighten, a1)
    a1n = max(a1 - tighten, a0)
    b0n = min(b0 + tighten, b1)
    b1n = max(b1 - tighten, b0)
    return (0, 100, a0n, a1n, b0n, b1n)


if SITE_LAB is not None:
    LAB_THRESHOLD = normalize_lab(SITE_LAB)
    SOURCE = "现场 SITE_LAB"
elif ACTIVE_ANY:
    LAB_THRESHOLD = normalize_lab(AUTO_LABS[0])
    SOURCE = "自动多色"
else:
    if ACTIVE_COLOR not in COLOR_PRESETS:
        raise ValueError("ACTIVE_COLOR 名字不对: " + ACTIVE_COLOR)
    LAB_THRESHOLD = normalize_lab(COLOR_PRESETS[ACTIVE_COLOR]["lab"])
    SOURCE = "预设 " + ACTIVE_COLOR

if ACTIVE_ANY:
    CORE_LAB_THRESHOLD = LAB_THRESHOLD
    CORE_SOURCE = "自动模式不查核心色"
elif SITE_CORE_MANUAL is not None:
    CORE_LAB_THRESHOLD = normalize_lab(SITE_CORE_MANUAL)
    CORE_SOURCE = "手动核心色"
elif not ENABLE_CORE_CHECK:
    CORE_LAB_THRESHOLD = LAB_THRESHOLD
    CORE_SOURCE = "核心色检查关闭"
else:
    CORE_LAB_THRESHOLD = make_core(LAB_THRESHOLD, CORE_TIGHTEN)
    CORE_SOURCE = "自动收紧 " + str(CORE_TIGHTEN)


# ============================================================================
#  第 1 层：识别
# ============================================================================
BLOB_PIXELS_MIN = 80
CORE_PIXELS_MIN = 40
BLOB_MERGE = True
BLOB_MARGIN = 10
BLOB_DENSITY_MIN = 0.35
ASPECT_RATIO_MIN = 0.25
ASPECT_RATIO_MAX = 4.00

# 贴脸豁免：色块被画面裁掉时，填充率/高宽比会失真，超大色块直接放行。
CLOSE_BLOB_PIXELS = 2200
CLOSE_DENSITY_MIN = 0.20

# 多目标时优先跟上一帧附近的那一个
TARGET_MAX_X_JUMP = 90
TARGET_CONFIRM_FRAMES = 2
TARGET_LOST_CONFIRM_FRAMES = 4

# 搜索 ROI：去掉最上方背景和最下方自己的车体
TOP_REJECT = 0.02 if not IS_TRAIN else 0.14
BOTTOM_REJECT = 0.06
MAX_CANDIDATES = 4

# "自动"模式的饱和度门槛
MIN_SAT_A = 16
MIN_SAT_B = 16

# ============================================================================
#  第 2 层：距离 / 对准 / 平滑
# ============================================================================
CENTER_X = 160                 # QVGA 宽 320
AIM_OFFSET_PX = 0              # 摄像头装偏了才改：目标在画面正中但铲子偏，填 ±10~20
DEAD_ZONE = 24
DEAD_ZONE_EXIT = 38

# 够近：面积或高度任一满足
NEAR_RATIO = 0.055
NEAR_HEIGHT_RATIO = 0.30
URGENT_HEIGHT_RATIO = 0.55     # 到这个高度不再等确认帧
TOUCH_HEIGHT_RATIO = 0.62      # 已经贴住：允许放宽横向误差
TOUCH_AREA_RATIO = 0.13        # 贴脸时色块被裁，用面积兜底
TOUCH_ALIGN_PX = 48

# 贴脸但偏了：先退半步再转，绝不斜着抬铲
FACEOFF_HEIGHT_RATIO = 0.52
RECOIL_MS = 130
RECOIL_INTERVAL_MS = 650

CX_SMOOTH = 0.62
AIM_LOOKAHEAD_MS = 80

# ============================================================================
#  第 3 层：突击节奏
# ============================================================================
ATTACK_CONFIRM_FRAMES = 2
ATTACK_ALIGN_PX = 24
FINISH_ALIGN_PX = 18
ATTACK_COOLDOWN_MS = 260
BURST_MAX = 3

# 围挡感知终结：白围挡在画面正前方占到这么大，说明对手被顶到边缘了。
# 只在"够近 + 这个比例"同时成立时切终结模式，平时不误判。
FINISH_WALL_RATIO = 0.10
FINISH_MIN_HEIGHT = 0.24
SEVERE_WALL_RATIO = 0.30       # 围挡已经怼到脸上：先退，别把自己送进 OOTA
GUARD_MS = 900                 # 终结后先退开观察，避免自己冲进 OOTA
GUARD_BACK_MS = 240

# ============================================================================
#  第 4 层：近距盲区
# ============================================================================
NEAR_LOST_RATIO = 0.10
NEAR_LOST_HEIGHT = 0.42
LOST_MEMORY_MS = 700
BLIND_ATTACK_MAX = 2

# ============================================================================
#  第 5 层：速度
# ============================================================================
if IS_TRAIN:
    SPEED_FWD = 165
    SPEED_MID = 155
    SPEED_NEAR = 148
    SPEED_ORBIT = 155
    SPEED_BACK = 180
    SPEED_BACK_SOFT = 135
    TURN_SPEED = 88
    FINE_TURN_SPEED = 62
    SEARCH_SPIN_SPEED = 82
    SEARCH_CREEP_SPEED = 92
    BAIT_SIDE_SPEED = 160
else:
    SPEED_FWD = 235
    SPEED_MID = 210
    SPEED_NEAR = 190
    SPEED_ORBIT = 200
    SPEED_BACK = 220
    SPEED_BACK_SOFT = 165
    TURN_SPEED = 120
    FINE_TURN_SPEED = 80
    SEARCH_SPIN_SPEED = 95
    SEARCH_CREEP_SPEED = 110
    BAIT_SIDE_SPEED = 205

SEND_INTERVAL_MS = 100
LINK_TIMEOUT_MS = 4000          # 超过这么久没收到 Arduino 的 R/D，按停止处理

# 动作超时兜底（正常情况下 Arduino 会回 D，立刻恢复）
A_HOLD_MS = 1700
E_HOLD_MS = 1800
V_HOLD_MS = 1300
T_HOLD_MS = 2600
Q_HOLD_MS = 1700                # 反向翻身 Q 的回执兜底
P_HOLD_MS = 2400

# ============================================================================
#  第 6 层：脉冲转向
# ============================================================================
TURN_GAIN = 1.0
TURN_PULSE_MIN_MS = 100
TURN_PULSE_MAX_MS = 250
TURN_SETTLE_MS = 160

# ============================================================================
#  第 7 层：搜索
# ============================================================================
SEARCH_SPIN_MS = 450
SEARCH_REST_MS = 350
SEARCH_SWAP_MS = 1700
SEARCH_CREEP_MS = 180

# ============================================================================
#  第 8 层：战术
# ============================================================================
ENABLE_ORBIT = True
ORBIT_PCT_FIRST = 40
ORBIT_EXTRA_PX = 22
ORBIT_BIAS_MAX = 95
ORBIT_MIN_HEIGHT = 0.13
ORBIT_SWITCH_MS = 1700

ENABLE_BAIT = (not IS_TRAIN)
BAIT_CHANCE = 12
BAIT_STOP_MS = 160
BAIT_SIDE_MS = 320

USELESS_DRIVE_MS = 6000
RETREAT_COOLDOWN_MS = 2200
PROGRESS_HEIGHT_GAIN = 0.03

# ---- 新战术：开局抢攻 / 末段全压 / 掀翻转推土 / 终结读秒保护 ----
OPENING_RUSH_MS = 1800          # 开局前 1.8 秒不绕侧、不诱骗，直接抢攻
FINAL_PUSH_MS = 95000           # 比赛最后 25 秒切"全压模式"（120s 制）
FINISH_HOLD_MS = 3000           # 终结后目标消失，原地守 3 秒，别跟下 OOTA
BULLDOZE_AFTER_FLIPS = 2        # 掀翻 2 次还没解决 -> 改推土机往对面顶
BULLDOZE_PUSH_MS = 650

# ============================================================================
#  第 8.5 层：场地坐标 + 360° 分区扫描
# ----------------------------------------------------------------------------
# 把 0.8×0.8m 场地看成一个坐标系：
#   · 起点 (0,-35)，朝向 +Y（面向对手）；+X 为右，-X 为左
#   · 远墙 y=+40（对手侧 OOTA 方向），近墙 y=-40（自己侧）
#   · 用"指令积分"估算位置/朝向；没有编码器，所以是粗略值
#   · 撞到近处围挡时用白墙把坐标吸附回边界，修正累计误差
#   · 目标在画面里的横向偏移换算成绝对方位角，丢了就转回最后看到的方向，
#     再按 45° 一档扫满 360°，而不是无脑乱转
# ============================================================================
ENABLE_FIELD_MAP = True
FIELD_HALF_W = 40.0
FIELD_HALF_H = 40.0
FIELD_START_X = 0.0
FIELD_START_Y = -35.0
FIELD_START_HEADING = 0.0       # 0=面向对手(+Y)，正=右转

FOV_H_DEG = 70.0                # 摄像头水平视场，按镜头实际可改
TURN_RATE_DPS = 150.0           # TURN_SPEED 下原地转速（度/秒），现场标定
ARC_RATE_DPS = 55.0             # G/H 弧线转向速率
CM_PER_SEC_FWD = 42.0           # SPEED_FWD 下前进速度
CM_PER_SEC_BACK = 34.0          # SPEED_BACK 下后退速度
CM_PER_SEC_ARC = 32.0           # SPEED_ORBIT 下弧线前进速度

A_CHARGE_CM = 7.0               # A 突击冲出去的距离
A_RETREAT_CM = 10.5             # A 突击后退的距离
E_BACK_CM = 20.0                # E 脱困后退距离
V_BACK_CM = 20.0                # V 后退重扫距离
PUSH_CM_PER_SEC = 38.0          # P 推土速度

WALL_SNAP_RATIO = 0.24          # 近处白墙占比到这个值，吸附坐标到墙边
WALL_SNAP_MARGIN_CM = 3.0
FIELD_SIDE_BIAS_CM = 26.0       # 离侧墙这么近，绕侧方向强制回中心

SCAN_SECTORS = 8                # 360/45
SCAN_STEP_DEG = 45
SCAN_DWELL_MS = 180             # 每档停下来看多久
SCAN_TURN_MIN_MS = 80
SCAN_TURN_MAX_MS = 600
SCAN_COOLDOWN_MS = 2500
SCAN_TRIGGER_MS = 800           # 丢目标这么久才开始扫

# OOTA / 角落自救：坐标贴近边界又看不到目标 -> 转向场中心再开出去
OOTA_ESCAPE_X = 34.0
OOTA_ESCAPE_Y = 28.0
OOTA_DRIVE_MS = 700
OOTA_COOLDOWN_MS = 3000
OOTA_GRACE_MS = 4000            # 开局先在初始区，别一上来就判 OOTA

# OOTA 规则开关（见文件头说明：正式规则自动局无需停手）
RESPECT_OOTA = False

# ============================================================================
#  第 9 层：翻身检测
# ============================================================================
FLIP_BY_WHITE_EDGE = True
FLIP_CONFIRM_FRAMES = 6
FLIP_MIN_LOST_MS = 1200        # 目标刚消失的 1.2s 内不判翻，防止对围挡误判
FLIP_COOLDOWN_MS = 2600        # 翻身尝试间隔；T 没翻回来就换 Q

WHITE_EDGE_LAB = (70, 100, -20, 20, -20, 20)
WHITE_MIN_PIXELS = 250
WHITE_TOP_RATIO = 0.62
WHITE_DOMINANT_MIN = 0.08
WHITE_MAX_RATIO = 0.65

ENABLE_BLACKOUT_FLIP = True
BLACKOUT_L_MEAN = 9
WHITEOUT_L_MEAN = 248
BRIGHT_REF_MIN = 25
BRIGHT_MEMORY_MS = 8000

# 训练场：透明围挡 + 黑柱
TRAIN_FLIP_BY_PILLAR = True
PILLAR_LAB = (0, 35, -22, 22, -22, 22)
PILLAR_MIN_PIXELS = 120
PILLAR_ASPECT_MIN = 1.60
PILLAR_DENSITY_MIN = 0.20
PILLAR_MARGIN = 6
PILLAR_DOMINANT_MIN = 0.012
PILLAR_TOP_FLIP_RATIO = 0.72
PILLAR_BOUNDARY_RATIO = 0.08
PILLAR_FILL_MS = 900

# 比赛场：白围挡贴边保护（都用"近处正前方占比"）
BOUNDARY_LAB = (52, 100, -22, 22, -22, 22)
BOUNDARY_ALERT_RATIO = 0.16
BOUNDARY_FILL_MS = 700
WALL_CREEP_BLOCK = 0.10

# ============================================================================
#  第 10 层：摄像头 / 串口
# ============================================================================
CAMERA_SETTLE_MS = 2500
LOCK_CAMERA_SETTINGS = True
UART_NUM = 3
BAUDRATE = 9600

PRINT_INTERVAL_MS = 250


# ============================================================================
#  摄像头初始化
# ============================================================================
sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)
sensor.set_hmirror(True)
sensor.set_vflip(True)

print("=" * 56)
print("BOXBOT VISION MAX 20261202")
print("模式   : {}".format("训练 TRAIN" if IS_TRAIN else "比赛 MATCH"))
print("颜色源 : {}".format(SOURCE))
print("粗筛   : {}".format(LAB_THRESHOLD))
print("核心   : {} ({})".format(CORE_LAB_THRESHOLD, CORE_SOURCE))
print("等待 Arduino 的 R,1 信号；校准期间请让镜头朝向空场地")
print("=" * 56)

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
        print("摄像头参数锁定失败，继续自动模式: {}".format(err))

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


def _stat_field(stats, name):
    v = getattr(stats, name)
    return v() if callable(v) else v


def st_l_mean(stats):
    return _stat_field(stats, "l_mean")


def st_a_mean(stats):
    return _stat_field(stats, "a_mean")


def st_b_mean(stats):
    return _stat_field(stats, "b_mean")


DRAW_NEEDS_TUPLE = None
DRAW_RECT_NEEDS_TUPLE = None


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


def probe_rect_api(img):
    try:
        img.draw_rectangle((1, 1, 2, 2))
        return True
    except TypeError:
        return False


def draw_cross(img, x, y, color=(255, 255, 255)):
    if DRAW_NEEDS_TUPLE:
        img.draw_cross((x, y), color=color)
    else:
        img.draw_cross(x, y, color=color)


def draw_rect(img, r, color=(255, 255, 255)):
    if DRAW_RECT_NEEDS_TUPLE:
        img.draw_rectangle(r, color=color)
    else:
        img.draw_rectangle(r[0], r[1], r[2], r[3], color=color)


def draw_text(img, x, y, s, color=(255, 255, 255)):
    if DRAW_NEEDS_TUPLE:
        img.draw_string((x, y), s, color=color)
    else:
        img.draw_string(x, y, s, color=color)


# ============================================================================
#  围挡 / 黑柱分析（同一帧只做一次，翻身边界共用）
# ============================================================================
def analyze_white(img):
    """返回 (总白像素, 上半, 下半, 全画面占比, 近处正前方占比)。

    第 5 个数只看"画面下半部 + 中央带"的白色：
      · 远处围挡只在地平线附近，落在上半部 -> 不触发
      · 围挡越近，越往画面下方压 -> 第 5 个数快速变大
    用它做"终结/贴边"判断，比全画面白色占比可靠得多。
    """
    blobs = img.find_blobs(
        [WHITE_EDGE_LAB],
        pixels_threshold=WHITE_MIN_PIXELS,
        merge=True,
        margin=5,
    )
    if not blobs:
        return 0, 0, 0, 0.0, 0.0

    w = img.width()
    h = img.height()
    split_y = int(h * 0.50)
    near_y = int(h * 0.48)
    ahead_x0 = w * 0.15
    ahead_x1 = w * 0.85

    total = 0
    top = 0
    bottom = 0
    near_ahead = 0
    for b in blobs:
        n = bl_pixels(b)
        total += n
        if bl_cy(b) < split_y:
            top += n
        else:
            bottom += n
        if bl_cy(b) >= near_y and ahead_x0 <= bl_cx(b) <= ahead_x1:
            near_ahead += n

    area = float(w * h)
    return total, top, bottom, total / area, near_ahead / area


def analyze_pillars(img):
    """训练场黑柱：返回格式同 analyze_white。"""
    blobs = img.find_blobs(
        [PILLAR_LAB],
        pixels_threshold=PILLAR_MIN_PIXELS,
        merge=True,
        margin=PILLAR_MARGIN,
    )
    if not blobs:
        return 0, 0, 0, 0.0, 0.0

    w = img.width()
    h = img.height()
    split_y = int(h * 0.50)
    near_y = int(h * 0.45)
    ahead_x0 = w * 0.15
    ahead_x1 = w * 0.85
    total = 0
    top = 0
    bottom = 0
    near_ahead = 0
    for b in blobs:
        bw = bl_w(b)
        bh = bl_h(b)
        if bw < 1 or bh < 1:
            continue
        if bh / float(bw) < PILLAR_ASPECT_MIN:
            continue
        if bl_density(b) < PILLAR_DENSITY_MIN:
            continue
        n = bl_pixels(b)
        total += n
        if bl_cy(b) < split_y:
            top += n
        else:
            bottom += n
        if bl_cy(b) >= near_y and ahead_x0 <= bl_cx(b) <= ahead_x1:
            near_ahead += n

    area = float(w * h)
    return total, top, bottom, total / area, near_ahead / area


# ============================================================================
#  翻身检测
# ============================================================================
def frame_is_flipped(img, winfo, target_visible, now):
    """返回 (是否翻, 原因, winfo)。

    · 正前方能看到目标 -> 不判翻（防止对围挡误判，自己把自己翻过去）
    · 比赛：白围挡跑到上半部
    · 训练：黑柱跑到上半部
    · 兜底：镜头被挡死/掉暗处（全黑）或过曝全白
    """
    global bright_ref, last_bright_ms

    total, top, bottom, ratio, ahead = winfo
    area = float(img.width() * img.height())

    if target_visible:
        return False, "", winfo

    if IS_TRAIN:
        if TRAIN_FLIP_BY_PILLAR and total >= area * PILLAR_DOMINANT_MIN:
            if total > area * 0.50:
                return False, "", winfo
            tr = top / float(total)
            if tr >= PILLAR_TOP_FLIP_RATIO:
                return True, "黑柱在上方 {:.0f}%".format(tr * 100.0), winfo
            return False, "", winfo
    else:
        if FLIP_BY_WHITE_EDGE and total >= area * WHITE_DOMINANT_MIN:
            if total > area * WHITE_MAX_RATIO:
                return False, "", winfo
            tr = top / float(total)
            if tr >= WHITE_TOP_RATIO:
                return True, "白边在上方 {:.0f}%".format(tr * 100.0), winfo
            return False, "", winfo

    if ENABLE_BLACKOUT_FLIP:
        stats = img.get_statistics()
        mean_l = st_l_mean(stats)
        if mean_l >= BRIGHT_REF_MIN:
            bright_ref = mean_l
            last_bright_ms = now
        if (mean_l <= BLACKOUT_L_MEAN and bright_ref >= BRIGHT_REF_MIN and
                time.ticks_diff(now, last_bright_ms) <= BRIGHT_MEMORY_MS):
            return True, "突发全黑 {:.0f}".format(mean_l), winfo
        if mean_l >= WHITEOUT_L_MEAN:
            return True, "全白 {:.0f}".format(mean_l), winfo

    return False, "", winfo


# ============================================================================
#  目标识别
# ============================================================================
def blob_pass_geometry(blob):
    if bl_pixels(blob) < BLOB_PIXELS_MIN:
        return False
    if not ENABLE_GEOMETRY_CHECK:
        return True

    bw = bl_w(blob)
    bh = bl_h(blob)
    if bw < 1 or bh < 1:
        return False

    # 贴脸豁免：超大色块即便被裁掉、填充率下降，也承认是目标
    if bl_pixels(blob) >= CLOSE_BLOB_PIXELS:
        return bl_density(blob) >= CLOSE_DENSITY_MIN

    if bl_density(blob) < BLOB_DENSITY_MIN:
        return False
    aspect = bh / float(bw)
    return ASPECT_RATIO_MIN <= aspect <= ASPECT_RATIO_MAX


def blob_pass_core(img, blob):
    if not ENABLE_CORE_CHECK or ACTIVE_ANY:
        return True
    core = img.find_blobs(
        [CORE_LAB_THRESHOLD],
        pixels_threshold=CORE_PIXELS_MIN,
        merge=True,
        margin=BLOB_MARGIN,
        roi=bl_rect(blob),
    )
    return bool(core)


def blob_pass_saturation(img, blob):
    """自动多色模式：排除白墙/灰地/黑 OOTA，只留真正有颜色的车身。"""
    try:
        stats = img.get_statistics(roi=bl_rect(blob))
    except Exception:
        return False
    l = st_l_mean(stats)
    a = st_a_mean(stats)
    b = st_b_mean(stats)
    if l < 6 or l > 96:
        return False
    return abs(a) >= MIN_SAT_A or abs(b) >= MIN_SAT_B


def find_tracked_target(img, prev_x):
    w = img.width()
    h = img.height()
    top = int(h * TOP_REJECT)
    bottom = int(h * (1.0 - BOTTOM_REJECT))
    roi_h = bottom - top
    if roi_h < 20:
        roi_h = h - top
    roi = (0, top, w, roi_h)

    thresholds = AUTO_LABS if ACTIVE_ANY else [LAB_THRESHOLD]
    blobs = img.find_blobs(
        thresholds,
        roi=roi,
        pixels_threshold=BLOB_PIXELS_MIN,
        merge=BLOB_MERGE,
        margin=BLOB_MARGIN,
    )
    if not blobs:
        return None

    # 先按面积取前几个，省得每个小噪点都做核心色检查
    blobs.sort(key=lambda b: bl_pixels(b), reverse=True)
    if len(blobs) > MAX_CANDIDATES:
        blobs = blobs[:MAX_CANDIDATES]

    valid = []
    for b in blobs:
        if not blob_pass_geometry(b):
            continue
        if ACTIVE_ANY:
            if not blob_pass_saturation(img, b):
                continue
        else:
            if not blob_pass_core(img, b):
                continue
        valid.append(b)

    if not valid:
        return None

    best = None
    best_score = -999999.0
    for b in valid:
        score = float(bl_pixels(b))
        if prev_x is not None:
            d = abs(bl_cx(b) - prev_x)
            score -= d * 18.0
            if d > TARGET_MAX_X_JUMP:
                score *= 0.45
        if score > best_score:
            best_score = score
            best = b
    return best


# ============================================================================
#  通信 / 动作
# ============================================================================
def send_cmd(cmd, arg=None):
    if arg is None:
        uart.write(cmd + "\n")
    else:
        uart.write(cmd + "," + str(arg) + "\n")


def mask_show(img):
    if SHOW_MASK or CALIBRATE_MASK:
        img.binary([LAB_THRESHOLD])


# ============================================================================
#  场地坐标 / 扫描工具
# ============================================================================
def norm_deg(a):
    while a > 180.0:
        a -= 360.0
    while a < -180.0:
        a += 360.0
    return a


def odom_move(dist_cm):
    global field_x, field_y
    if not ENABLE_FIELD_MAP:
        return
    r = math.radians(field_heading)
    field_x += math.sin(r) * dist_cm
    field_y += math.cos(r) * dist_cm
    if field_x < -FIELD_HALF_W:
        field_x = -FIELD_HALF_W
    if field_x > FIELD_HALF_W:
        field_x = FIELD_HALF_W
    if field_y < -FIELD_HALF_H:
        field_y = -FIELD_HALF_H
    if field_y > FIELD_HALF_H:
        field_y = FIELD_HALF_H


def odom_turn(ddeg):
    global field_heading
    if not ENABLE_FIELD_MAP:
        return
    field_heading = norm_deg(field_heading + ddeg)


def odom_update(now, cmd, spd):
    global last_odom_ms
    if not ENABLE_FIELD_MAP:
        last_odom_ms = now
        return
    dt = time.ticks_diff(now, last_odom_ms)
    last_odom_ms = now
    if dt <= 0 or dt > 150:
        return
    seconds = dt / 1000.0
    if cmd == "F":
        v = CM_PER_SEC_FWD * (SPEED_FWD if spd is None else spd) / float(SPEED_FWD)
        odom_move(v * seconds)
    elif cmd == "B":
        v = CM_PER_SEC_BACK * (SPEED_BACK if spd is None else spd) / float(SPEED_BACK)
        odom_move(-v * seconds)
    elif cmd == "L" or cmd == "R":
        rate = TURN_RATE_DPS * (TURN_SPEED if spd is None else spd) / float(TURN_SPEED)
        odom_turn(rate * seconds * (1.0 if cmd == "R" else -1.0))
    elif cmd == "G" or cmd == "H":
        rate = ARC_RATE_DPS * (SPEED_ORBIT if spd is None else spd) / float(SPEED_ORBIT)
        odom_move(CM_PER_SEC_ARC * seconds)
        odom_turn(rate * seconds * (1.0 if cmd == "H" else -1.0))


def field_reset(now):
    global field_x, field_y, field_heading, last_odom_ms, last_seen_bearing
    global scan_origin, scan_step, last_scan_ms, search_phase, search_phase_ms
    global ota_cooldown
    field_x = FIELD_START_X
    field_y = FIELD_START_Y
    field_heading = FIELD_START_HEADING
    last_odom_ms = now
    last_seen_bearing = None
    scan_origin = 0.0
    scan_step = 0
    last_scan_ms = 0
    ota_cooldown = 0
    search_phase = "rest"
    search_phase_ms = now


def field_wall_snap(wall_ahead):
    global field_x, field_y
    if not ENABLE_FIELD_MAP:
        return
    if wall_ahead < WALL_SNAP_RATIO:
        return
    h = field_heading
    if abs(h) <= 45.0:
        field_y = FIELD_HALF_H - WALL_SNAP_MARGIN_CM
    elif abs(h) >= 135.0:
        field_y = -FIELD_HALF_H + WALL_SNAP_MARGIN_CM
    elif h > 0.0:
        field_x = FIELD_HALF_W - WALL_SNAP_MARGIN_CM
    else:
        field_x = -FIELD_HALF_W + WALL_SNAP_MARGIN_CM


def field_center_orbit_dir():
    if not ENABLE_FIELD_MAP:
        return 0
    if field_x > FIELD_SIDE_BIAS_CM:
        return -1
    if field_x < -FIELD_SIDE_BIAS_CM:
        return 1
    return 0


def start_scan(now, force_origin=None):
    global scan_origin, scan_step, last_scan_ms, search_phase, search_phase_ms
    global scan_target, scan_turn_dir, scan_turn_len, scan_turn_start
    if force_origin is None:
        scan_origin = last_seen_bearing if last_seen_bearing is not None else field_heading
    else:
        scan_origin = force_origin
    scan_step = 0
    last_scan_ms = now
    # 先转回"最后看到目标"的绝对方位，再开始 45° 分区扫描
    scan_target = norm_deg(scan_origin)
    err = norm_deg(scan_target - field_heading)
    if abs(err) > 12.0:
        scan_turn_dir = "R" if err > 0 else "L"
        scan_turn_len = int(abs(err) / TURN_RATE_DPS * 1000.0)
        if scan_turn_len < SCAN_TURN_MIN_MS:
            scan_turn_len = SCAN_TURN_MIN_MS
        if scan_turn_len > SCAN_TURN_MAX_MS:
            scan_turn_len = SCAN_TURN_MAX_MS
        scan_turn_start = now
        search_phase = "scan_turn"
    else:
        search_phase = "scan_look"
        search_phase_ms = now


# ============================================================================
#  状态
# ============================================================================
link_buf = ""
run_state = 0
prev_run_state = 0
status_seen = False
last_status_ms = 0
match_start_ms = 0

waiting_action = False
action_done = False
wait_deadline = 0
last_action = ""

tracked_x = None
cx_smooth = None
cx_v = 0.0
cx_ms = 0
seen_frames = 0
lost_frames = 0
confirmed = False
aligned = False

phase = "rush"
orbit_dir = 1
orbit_start_ms = 0
bait_start_ms = 0
bait_dir = 1
last_attack_ms = 0
last_push_ms = 0
last_offense_ms = 0
last_finish_ms = 0
last_progress_ms = 0
chase_best_height = 0.0
recover_until = 0
guard_until = 0
guard_start = 0
finish_hold_active = False

turn_state = "idle"
turn_dir = "L"
turn_len = 0
turn_start_ms = 0
turn_look_len = 0

search_dir = "L"
search_phase = "rest"
search_phase_ms = 0
last_swap_ms = 0

last_seen_area = 0.0
last_seen_height = 0.0
last_seen_aligned = False
last_seen_ms = 0
last_seen_side = None
blind_count = 0
last_recoil_ms = 0
recoil_until = 0
attack_frames = 0
attack_burst = 0
boundary_fill_since = None
last_retreat_ms = 0

# --- 场地坐标 / 扫描状态 ---
field_x = FIELD_START_X
field_y = FIELD_START_Y
field_heading = FIELD_START_HEADING
last_odom_ms = 0
last_seen_bearing = None
last_action_arg = 0

scan_origin = 0.0
scan_step = 0
scan_target = 0.0
scan_turn_dir = "R"
scan_turn_len = 0
scan_turn_start = 0
last_scan_ms = 0

ota_turn_dir = "R"
ota_turn_len = 0
ota_start = 0
ota_cooldown = 0

flip_frames = 0
last_flip_ms = 0
flip_attempts = 0
bright_ref = 0.0
last_bright_ms = 0

last_cmd = ""
last_spd = None
last_send_ms = 0
last_print_ms = 0


# ============================================================================
#  状态处理函数
# ============================================================================
def poll_link(now):
    global link_buf, run_state, status_seen, last_status_ms, action_done

    n = uart.any()
    if n:
        data = uart.read(n)
        if data:
            for byte in data:
                ch = chr(byte)
                if ch == "\n" or ch == "\r":
                    line = link_buf.strip()
                    link_buf = ""
                    if not line:
                        continue
                    if line == "D":
                        action_done = True
                        status_seen = True
                        last_status_ms = now
                    elif len(line) >= 3 and line[0] == "R" and line[1] == ",":
                        try:
                            v = int(line[2:])
                        except Exception:
                            v = run_state
                        run_state = 1 if v else 0
                        status_seen = True
                        last_status_ms = now
                else:
                    if len(link_buf) < 24:
                        link_buf += ch
                    else:
                        link_buf = ""

    if status_seen and time.ticks_diff(now, last_status_ms) > LINK_TIMEOUT_MS:
        run_state = 0


def begin_action(cmd, hold_ms, now, arg=None):
    global waiting_action, action_done, wait_deadline, last_action
    global last_cmd, last_spd, last_send_ms, last_action_arg

    # 先置等待状态，再发指令：万一 D 回得极快，也不会被覆盖
    waiting_action = True
    action_done = False
    wait_deadline = now + hold_ms
    last_action = cmd
    last_cmd = cmd
    last_spd = None
    last_send_ms = now
    last_action_arg = 0 if arg is None else arg
    send_cmd(cmd, arg)


def on_action_finished(action, now):
    global last_attack_ms, last_push_ms, attack_burst
    global phase, orbit_dir, orbit_start_ms
    global tracked_x, cx_smooth, confirmed, aligned
    global attack_frames, lost_frames, seen_frames
    global search_phase, search_phase_ms, last_swap_ms
    global last_progress_ms, chase_best_height
    global boundary_fill_since, last_retreat_ms, turn_state

    if action == "A":
        last_attack_ms = now
        last_progress_ms = now
        phase = "orbit"
        orbit_dir = -orbit_dir
        cd = field_center_orbit_dir()
        if cd != 0:
            orbit_dir = cd
        orbit_start_ms = now
        turn_state = "idle"
        odom_move(A_CHARGE_CM)
        odom_move(-A_RETREAT_CM)
    elif action == "P":
        last_push_ms = now
        last_progress_ms = now
        odom_move(PUSH_CM_PER_SEC * (last_action_arg / 1000.0))
    elif action == "E":
        attack_burst = 0
        last_attack_ms = now
        phase = "orbit"
        orbit_dir = -orbit_dir
        orbit_start_ms = now
        tracked_x = None
        cx_smooth = None
        confirmed = False
        aligned = False
        attack_frames = 0
        lost_frames = 0
        seen_frames = 0
        search_phase = "rest"
        search_phase_ms = now
        last_swap_ms = now
        last_progress_ms = now
        odom_move(-E_BACK_CM)
    elif action == "V":
        tracked_x = None
        cx_smooth = None
        confirmed = False
        aligned = False
        attack_frames = 0
        attack_burst = 0
        lost_frames = 0
        seen_frames = 0
        phase = "rush"
        turn_state = "idle"
        search_phase = "rest"
        search_phase_ms = now
        last_swap_ms = now
        last_progress_ms = now
        chase_best_height = 0.0
        boundary_fill_since = None
        last_retreat_ms = now
        odom_move(-V_BACK_CM)
    elif action == "T" or action == "Q":
        tracked_x = None
        cx_smooth = None
        confirmed = False
        aligned = False
        attack_frames = 0
        attack_burst = 0
        lost_frames = 0
        seen_frames = 0
        phase = "rush"
        turn_state = "idle"
        search_phase = "rest"
        search_phase_ms = now
        last_swap_ms = now
        last_progress_ms = now
        chase_best_height = 0.0
        boundary_fill_since = None


def reset_combat(now):
    global last_attack_ms, last_push_ms, last_offense_ms, last_finish_ms, blind_count
    global last_seen_area, last_seen_height, last_seen_aligned, last_seen_ms, last_seen_side
    global guard_until, guard_start, boundary_fill_since, last_retreat_ms
    global attack_frames, attack_burst, turn_state, phase, orbit_dir, orbit_start_ms
    global recover_until, finish_hold_active, flip_attempts, last_flip_ms

    on_action_finished("T", now)
    field_reset(now)
    flip_attempts = 0
    last_flip_ms = now
    last_attack_ms = 0
    last_push_ms = 0
    last_offense_ms = now
    last_finish_ms = 0
    finish_hold_active = False
    blind_count = 0
    last_seen_area = 0.0
    last_seen_height = 0.0
    last_seen_aligned = False
    last_seen_ms = 0
    last_seen_side = None
    guard_until = 0
    guard_start = 0
    boundary_fill_since = None
    last_retreat_ms = 0
    attack_frames = 0
    attack_burst = 0
    turn_state = "idle"
    phase = "rush"
    orbit_dir = 1
    orbit_start_ms = now
    recover_until = 0


def draw_target(img, blob, color):
    r = bl_rect(blob)
    pad = 6
    draw_rect(img, (r[0] - pad, r[1] - pad, r[2] + pad * 2, r[3] + pad * 2), color)
    draw_cross(img, bl_cx(blob), bl_cy(blob), color)


# 启动时探测一次绘图接口，之后每帧不再 try/except
DRAW_NEEDS_TUPLE = probe_draw_api(sensor.snapshot())
DRAW_RECT_NEEDS_TUPLE = probe_rect_api(sensor.snapshot())
print("绘图接口: {} / rect {}".format(
    "v5 tuple" if DRAW_NEEDS_TUPLE else "v4 split",
    "v5 tuple" if DRAW_RECT_NEEDS_TUPLE else "v4 split"))


# ============================================================================
#  主循环
# ============================================================================
print("等待 Arduino 状态...")

while True:
    clock.tick()
    img = sensor.snapshot()
    now = time.ticks_ms()
    odom_update(now, last_cmd, last_spd)
    poll_link(now)

    # ---- 运行状态切换 ----
    if run_state == 1 and prev_run_state == 0:
        reset_combat(now)
        match_start_ms = now
        print(">>> FIGHT 开始")
    elif run_state == 0 and prev_run_state == 1:
        send_cmd("S")
        waiting_action = False
        action_done = False
        last_cmd = "S"
        last_spd = None
        last_send_ms = now
        print(">>> STOP 急停/未开始")
    prev_run_state = run_state

    # ---- 未开始：只识别、只画框，绝不发运动指令 ----
    if run_state == 0:
        blob_wait = find_tracked_target(img, tracked_x)
        if blob_wait is not None:
            tracked_x = bl_cx(blob_wait)
            draw_target(img, blob_wait, (0, 255, 0))
            if TUNE_OVERLAY:
                draw_text(img, 4, 4, "WAIT  LOCK", color=(0, 255, 0))
                draw_text(img, 4, 18, "FPS {:.0f}".format(clock.fps()), color=(0, 255, 0))
        else:
            if TUNE_OVERLAY:
                draw_text(img, 4, 4, "WAIT  SEEK", color=(0, 255, 0))
                draw_text(img, 4, 18, "FPS {:.0f}".format(clock.fps()), color=(0, 255, 0))
        mask_show(img)
        continue

    # ---- 等待 Arduino 跑完上一个阻塞动作 ----
    if waiting_action:
        if (not action_done) and time.ticks_diff(now, wait_deadline) < 0:
            if TUNE_OVERLAY:
                draw_text(img, 4, 4, "ACTION {}".format(last_action), color=(255, 255, 0))
                draw_text(img, 4, 18, "FPS {:.0f}".format(clock.fps()), color=(255, 255, 0))
            mask_show(img)
            continue
        waiting_action = False
        action_done = False
        last_cmd = ""
        last_spd = None
        last_send_ms = 0
        if run_state == 1:
            on_action_finished(last_action, now)
        last_action = ""
        mask_show(img)
        continue

    # ---- 每帧一次围挡/黑柱统计 ----
    if IS_TRAIN:
        winfo = analyze_pillars(img)
    else:
        winfo = analyze_white(img)
    wall_total, wall_top, wall_bottom, wall_ratio, wall_ahead = winfo

    # ---- 找目标 ----
    blob = find_tracked_target(img, tracked_x)
    target_visible = (blob is not None)

    # ---- 翻车检测（有目标时不判，防误翻）----
    flipped, flip_reason, _ = frame_is_flipped(img, winfo, target_visible, now)
    if flipped:
        flip_frames += 1
    else:
        flip_frames = 0
        if flip_attempts > 0 and time.ticks_diff(now, last_flip_ms) >= 1500:
            flip_attempts = 0

    if (flipped and flip_frames >= FLIP_CONFIRM_FRAMES and
            time.ticks_diff(now, match_start_ms) >= 1500 and
            (last_seen_ms == 0 or
             time.ticks_diff(now, last_seen_ms) >= FLIP_MIN_LOST_MS) and
            time.ticks_diff(now, last_flip_ms) >= FLIP_COOLDOWN_MS):
        flip_frames = 0
        last_flip_ms = now
        flip_attempts += 1
        if flip_attempts % 2 == 1:
            print("判定翻车({}) -> T 第{}次".format(flip_reason, flip_attempts))
            begin_action("T", T_HOLD_MS, now)
        else:
            print("判定翻车({}) -> Q 反向翻身 第{}次".format(flip_reason, flip_attempts))
            begin_action("Q", Q_HOLD_MS, now)
        continue

    cmd = "S"
    spd = None
    height_ratio = 0.0
    area_ratio = 0.0
    finish = False
    final_push = False

    if blob is not None:
        # ================= 看到目标 =================
        seen_frames += 1
        lost_frames = 0
        cx_raw = bl_cx(blob)
        height_ratio = bl_h(blob) / float(img.height())
        area_ratio = bl_pixels(blob) / float(img.width() * img.height())
        # 目标在画面里的横向偏移 -> 绝对方位角，用于丢了以后转回最后方向
        img_bearing = (cx_raw - (CENTER_X + AIM_OFFSET_PX)) * (FOV_H_DEG / float(img.width()))
        last_seen_bearing = norm_deg(field_heading + img_bearing)
        final_push = (time.ticks_diff(now, match_start_ms) >= FINAL_PUSH_MS)
        opening_rush = (time.ticks_diff(now, match_start_ms) <= OPENING_RUSH_MS)

        if cx_smooth is None:
            cx_smooth = float(cx_raw)
            cx_v = 0.0
        else:
            dt = time.ticks_diff(now, cx_ms)
            if dt <= 0:
                dt = 1
            new_cx = cx_smooth + CX_SMOOTH * (cx_raw - cx_smooth)
            cx_v = (new_cx - cx_smooth) * 1000.0 / dt
            cx_smooth = new_cx
        cx_ms = now
        tracked_x = int(cx_smooth)

        pred_x = cx_smooth + cx_v * (AIM_LOOKAHEAD_MS / 1000.0)
        if pred_x < 0:
            pred_x = 0
        if pred_x > img.width() - 1:
            pred_x = img.width() - 1

        if seen_frames >= TARGET_CONFIRM_FRAMES:
            if not confirmed:
                confirmed = True
                chase_best_height = height_ratio
                last_progress_ms = now
                orbit_start_ms = now
                search_phase = "rest"
                search_phase_ms = now
                if (ENABLE_BAIT and not final_push and not opening_rush and
                        height_ratio < NEAR_HEIGHT_RATIO * 0.80 and
                        random.randint(1, 100) <= BAIT_CHANCE):
                    phase = "bait"
                    bait_start_ms = now
                    bait_dir = 1 if random.randint(0, 1) else -1
                elif (not final_push and not opening_rush and
                      phase == "rush" and
                      height_ratio < NEAR_HEIGHT_RATIO * 1.10 and
                      random.randint(1, 100) <= ORBIT_PCT_FIRST):
                    phase = "orbit"
                    cd = field_center_orbit_dir()
                    orbit_dir = cd if cd != 0 else (1 if random.randint(0, 1) else -1)
                    orbit_start_ms = now

        if height_ratio >= chase_best_height + PROGRESS_HEIGHT_GAIN:
            chase_best_height = height_ratio
            last_progress_ms = now

        if (phase == "orbit" and
                time.ticks_diff(now, orbit_start_ms) >= ORBIT_SWITCH_MS and
                height_ratio < NEAR_HEIGHT_RATIO):
            orbit_dir = -orbit_dir
            orbit_start_ms = now

        # 绕侧偏移：把目标放在侧前方，贴脸时归零 -> 突然切进去
        orbit_bias = 0
        if (ENABLE_ORBIT and not IS_TRAIN and phase == "orbit" and
                height_ratio >= ORBIT_MIN_HEIGHT and
                height_ratio < NEAR_HEIGHT_RATIO * 0.95 and
                wall_ahead < FINISH_WALL_RATIO):
            off = int(bl_w(blob) * 0.55) + ORBIT_EXTRA_PX
            if off > ORBIT_BIAS_MAX:
                off = ORBIT_BIAS_MAX
            orbit_bias = orbit_dir * off

        goal_x = CENTER_X + AIM_OFFSET_PX + orbit_bias
        dx = cx_smooth - goal_x
        dx_pred = pred_x - goal_x
        raw_dx = cx_smooth - (CENTER_X + AIM_OFFSET_PX)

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
        last_seen_side = "R" if raw_dx > 0 else "L"
        blind_count = 0
        guard_until = 0
        finish_hold_active = False

        near = (area_ratio >= NEAR_RATIO) or (height_ratio >= NEAR_HEIGHT_RATIO)
        finish = (not IS_TRAIN and near and
                  wall_ahead >= FINISH_WALL_RATIO and
                  height_ratio >= FINISH_MIN_HEIGHT)
        severe_wall = (not IS_TRAIN and wall_ahead >= SEVERE_WALL_RATIO)
        touch_close = (height_ratio >= TOUCH_HEIGHT_RATIO or
                       area_ratio >= TOUCH_AREA_RATIO)

        # 末段全压：不绕、不诱骗、不再脱困，所有动作都往对面半区顶
        if final_push:
            phase = "rush"
            orbit_start_ms = now

        # 太久没进攻 -> 别绕了，压上去
        if time.ticks_diff(now, last_offense_ms) > 8000:
            phase = "rush"
            orbit_start_ms = now

        if severe_wall:
            # 围挡已经占满近处视野：先退，保命优先
            cmd = "B"
            spd = SPEED_BACK_SOFT
            turn_state = "idle"
            attack_frames = 0

        elif phase == "bait":
            if near:
                phase = "rush"
                orbit_start_ms = now
            else:
                b_elapsed = time.ticks_diff(now, bait_start_ms)
                if b_elapsed < BAIT_STOP_MS:
                    cmd = "S"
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
            cmd = "B"
            spd = SPEED_BACK_SOFT
            turn_state = "idle"
            attack_frames = 0

        elif aligned and near:
            attack_ok = (abs(raw_dx) <= ATTACK_ALIGN_PX or
                         (touch_close and
                          abs(raw_dx) <= TOUCH_ALIGN_PX))
            cooldown_ok = (time.ticks_diff(now, last_attack_ms) >= ATTACK_COOLDOWN_MS)

            # 边缘终结第一段：还差最后几厘米，先用 P 顶进去，别提前抬铲
            if (finish and cooldown_ok and
                    height_ratio < NEAR_HEIGHT_RATIO and
                    abs(raw_dx) <= FINISH_ALIGN_PX):
                print("FINISH P 逼近 h={:.2f}".format(height_ratio))
                last_finish_ms = now
                begin_action("P", P_HOLD_MS, now, 420)
                continue

            if attack_ok:
                turn_state = "idle"
                if cooldown_ok:
                    attack_frames += 1
                    if (attack_frames >= ATTACK_CONFIRM_FRAMES or
                            height_ratio >= URGENT_HEIGHT_RATIO):
                        attack_frames = 0
                        last_attack_ms = now
                        last_offense_ms = now
                        if finish:
                            guard_until = now + GUARD_MS
                            guard_start = now
                            last_finish_ms = now

                        # 掀翻两次还没解决：改用推土机，把人往对面 OOTA 顶
                        if (attack_burst >= BULLDOZE_AFTER_FLIPS and
                                not finish and not final_push and
                                height_ratio < TOUCH_HEIGHT_RATIO):
                            phase = "bulldoze"
                            print("两次掀翻未果 -> 推土机 P,{}".format(BULLDOZE_PUSH_MS))
                            begin_action("P", P_HOLD_MS, now, BULLDOZE_PUSH_MS)
                            continue

                        if attack_burst >= BURST_MAX and not finish and not final_push:
                            attack_burst = 0
                            print("连击上限 -> E 脱困")
                            begin_action("E", E_HOLD_MS, now)
                            continue

                        attack_burst += 1
                        print("ATTACK A h={:.2f} dx={}".format(height_ratio, int(raw_dx)))
                        begin_action("A", A_HOLD_MS, now)
                        continue
                    else:
                        cmd = "F"
                        spd = SPEED_NEAR
                else:
                    # 冷却中但已经贴住：继续压，不要原地转，避免把铲口转偏
                    attack_frames = 0
                    if final_push:
                        # 最后 25 秒不等冷却，直接短推
                        begin_action("P", P_HOLD_MS, now, 280)
                        continue
                    cmd = "F"
                    spd = SPEED_NEAR

            elif (finish and cooldown_ok and
                  abs(raw_dx) <= FINISH_ALIGN_PX):
                push_ms = 320 if height_ratio >= NEAR_HEIGHT_RATIO else 460
                print("FINISH P,{}".format(push_ms))
                last_finish_ms = now
                begin_action("P", P_HOLD_MS, now, push_ms)
                continue

            else:
                # 够近但还差几个像素 -> 贴脸先退半步，否则小步转
                if height_ratio >= FACEOFF_HEIGHT_RATIO:
                    if time.ticks_diff(now, last_recoil_ms) >= RECOIL_INTERVAL_MS:
                        last_recoil_ms = now
                        recoil_until = now + RECOIL_MS
                    cmd = "B"
                    spd = SPEED_BACK_SOFT
                else:
                    cmd = "L" if raw_dx < 0 else "R"
                    spd = FINE_TURN_SPEED
                    turn_state = "idle"

        elif aligned:
            # 对准但还远：压上去
            attack_frames = 0
            turn_state = "idle"
            cmd = "F"
            if phase == "orbit" and height_ratio >= ORBIT_MIN_HEIGHT and not IS_TRAIN:
                spd = SPEED_ORBIT
            else:
                spd = SPEED_FWD if area_ratio < 0.015 else SPEED_MID

        else:
            # 没对准
            attack_frames = 0

            if (ENABLE_ORBIT and not IS_TRAIN and phase == "orbit" and
                    height_ratio >= ORBIT_MIN_HEIGHT and
                    height_ratio < NEAR_HEIGHT_RATIO * 0.90 and
                    abs(dx_pred) < 120 and
                    wall_ahead < FINISH_WALL_RATIO):
                turn_state = "idle"
                cmd = "G" if dx_pred < 0 else "H"
                spd = SPEED_ORBIT
            else:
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
                elif turn_state == "look":
                    if time.ticks_diff(now, turn_start_ms) < turn_look_len:
                        cmd = "S"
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

        draw_target(img, blob, (255, 255, 255))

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
                    search_dir = last_seen_side
                if ENABLE_FIELD_MAP:
                    start_scan(now)
                else:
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

        if near_lost and blind_count < BLIND_ATTACK_MAX:
            blind_count += 1
            print("贴脸遮挡 -> E {}/{}".format(blind_count, BLIND_ATTACK_MAX))
            begin_action("E", E_HOLD_MS, now)
            continue
        elif near_lost and blind_count >= BLIND_ATTACK_MAX:
            blind_count = 0
            last_seen_area = 0.0
            last_seen_height = 0.0
            last_seen_aligned = False

        # 终结后目标消失：先退半步，再原地守 3 秒等 OOTA 读秒
        if (last_finish_ms > 0 and
                time.ticks_diff(now, last_finish_ms) <= FINISH_HOLD_MS):
            hold_until = last_finish_ms + FINISH_HOLD_MS
            if not finish_hold_active:
                finish_hold_active = True
                guard_start = now
                guard_until = now + GUARD_BACK_MS
            if time.ticks_diff(hold_until, guard_until) > 0:
                guard_until = hold_until
        else:
            finish_hold_active = False

        # ---- 掉进 OOTA / 贴死角：先转向场中心开出去 ----
        if (ENABLE_FIELD_MAP and
                time.ticks_diff(now, match_start_ms) >= OOTA_GRACE_MS and
                search_phase not in ("ota_turn", "ota_drive") and
                time.ticks_diff(now, ota_cooldown) >= 0 and
                (abs(field_x) >= OOTA_ESCAPE_X or abs(field_y) >= OOTA_ESCAPE_Y)):
            desired = math.degrees(math.atan2(-field_x, -field_y))
            err = norm_deg(desired - field_heading)
            ota_turn_dir = "R" if err > 0 else "L"
            ota_turn_len = int(abs(err) / TURN_RATE_DPS * 1000.0)
            if ota_turn_len < 100:
                ota_turn_len = 100
            if ota_turn_len > 700:
                ota_turn_len = 700
            ota_start = now
            search_phase = "ota_turn"
            print("坐标贴边 -> 回场中心")

        # ---- 丢了：先转回最后看到的方向，再 45° 一档扫满 360° ----
        if (ENABLE_FIELD_MAP and not confirmed and
                search_phase not in ("scan_look", "scan_turn", "ota_turn", "ota_drive") and
                time.ticks_diff(now, last_seen_ms) >= SCAN_TRIGGER_MS and
                time.ticks_diff(now, last_scan_ms) >= SCAN_COOLDOWN_MS):
            start_scan(now)

        if time.ticks_diff(now, guard_until) < 0:
            # 终结后先退开观察，防自己冲进 OOTA
            if time.ticks_diff(now, guard_start) < GUARD_BACK_MS:
                cmd = "B"
                spd = SPEED_BACK_SOFT
            else:
                cmd = "S"
        else:
            # 没目标又贴到白墙：用墙把坐标吸附回边界，抑制累计漂移
            field_wall_snap(wall_ahead)

            stuck_threshold = PILLAR_BOUNDARY_RATIO if IS_TRAIN else BOUNDARY_ALERT_RATIO
            stuck_ms = PILLAR_FILL_MS if IS_TRAIN else BOUNDARY_FILL_MS

            if wall_ahead >= stuck_threshold:
                if boundary_fill_since is None:
                    boundary_fill_since = now
            else:
                boundary_fill_since = None

            boundary_stuck = (boundary_fill_since is not None and
                              time.ticks_diff(now, boundary_fill_since) >= stuck_ms)

            if (boundary_stuck and
                    time.ticks_diff(now, last_retreat_ms) >= RETREAT_COOLDOWN_MS):
                boundary_fill_since = None
                print("贴住围挡 -> V 后退重扫")
                begin_action("V", V_HOLD_MS, now)
                continue

            # 搜索：转一会儿 -> 停一会儿 -> 前探一点
            if time.ticks_diff(now, last_swap_ms) >= SEARCH_SWAP_MS:
                last_swap_ms = now
                search_dir = "R" if search_dir == "L" else "L"

            if search_phase == "ota_turn":
                if time.ticks_diff(now, ota_start) < ota_turn_len:
                    cmd = ota_turn_dir
                    spd = TURN_SPEED
                else:
                    search_phase = "ota_drive"
                    ota_start = now
                    cmd = "F"
                    spd = SEARCH_CREEP_SPEED
            elif search_phase == "ota_drive":
                if time.ticks_diff(now, ota_start) < OOTA_DRIVE_MS:
                    cmd = "F"
                    spd = SEARCH_CREEP_SPEED
                else:
                    search_phase = "rest"
                    search_phase_ms = now
                    ota_cooldown = now + OOTA_COOLDOWN_MS
                    cmd = "S"
            elif search_phase == "scan_look":
                if time.ticks_diff(now, search_phase_ms) < SCAN_DWELL_MS:
                    cmd = "S"
                else:
                    scan_step += 1
                    if scan_step >= SCAN_SECTORS:
                        search_phase = "rest"
                        search_phase_ms = now
                        cmd = "S"
                    else:
                        scan_target = norm_deg(scan_origin + scan_step * SCAN_STEP_DEG)
                        err = norm_deg(scan_target - field_heading)
                        scan_turn_dir = "R" if err > 0 else "L"
                        scan_turn_len = int(abs(err) / TURN_RATE_DPS * 1000.0)
                        if scan_turn_len < SCAN_TURN_MIN_MS:
                            scan_turn_len = SCAN_TURN_MIN_MS
                        if scan_turn_len > SCAN_TURN_MAX_MS:
                            scan_turn_len = SCAN_TURN_MAX_MS
                        scan_turn_start = now
                        search_phase = "scan_turn"
                        cmd = scan_turn_dir
                        spd = TURN_SPEED
            elif search_phase == "scan_turn":
                if time.ticks_diff(now, scan_turn_start) < scan_turn_len:
                    cmd = scan_turn_dir
                    spd = TURN_SPEED
                else:
                    cmd = "S"
                    search_phase = "scan_look"
                    search_phase_ms = now
            elif search_phase == "spin":
                if time.ticks_diff(now, search_phase_ms) >= SEARCH_SPIN_MS:
                    search_phase = "rest"
                    search_phase_ms = now
                    cmd = "S"
                else:
                    cmd = search_dir
                    spd = SEARCH_SPIN_SPEED
            elif search_phase == "rest":
                if time.ticks_diff(now, search_phase_ms) >= SEARCH_REST_MS:
                    if wall_ahead >= WALL_CREEP_BLOCK:
                        search_phase = "spin"
                        search_phase_ms = now
                        cmd = search_dir
                        spd = SEARCH_SPIN_SPEED
                    else:
                        search_phase = "creep"
                        search_phase_ms = now
                        cmd = "F"
                        spd = SEARCH_CREEP_SPEED
                else:
                    cmd = "S"
            else:
                if time.ticks_diff(now, search_phase_ms) >= SEARCH_CREEP_MS:
                    search_phase = "spin"
                    search_phase_ms = now
                    cmd = search_dir
                    spd = SEARCH_SPIN_SPEED
                else:
                    cmd = "F"
                    spd = SEARCH_CREEP_SPEED

    # ---- 长时间无进展 -> V 后退重扫（贴脸时不打断）----
    useless = time.ticks_diff(now, last_progress_ms) >= USELESS_DRIVE_MS
    if (useless and
            time.ticks_diff(now, last_retreat_ms) >= RETREAT_COOLDOWN_MS and
            (blob is None or height_ratio < NEAR_HEIGHT_RATIO * 0.70)):
        print("长时间无进展 -> V 后退重扫")
        begin_action("V", V_HOLD_MS, now)
        continue

    # ---- 发送：变化立即发，不变则 100ms 心跳 ----
    if (cmd != last_cmd or spd != last_spd or
            time.ticks_diff(now, last_send_ms) >= SEND_INTERVAL_MS):
        send_cmd(cmd, spd)
        last_send_ms = now
        last_cmd = cmd
        last_spd = spd

    # ---- 串口调试（限频）----
    if time.ticks_diff(now, last_print_ms) >= PRINT_INTERVAL_MS:
        last_print_ms = now
        print("CMD={} X={} H={:.2f} A={:.3f} W={:.2f} {}{}{} fps={:.1f} F={:.0f},{:.0f},{:.0f} S={}".format(
            cmd if spd is None else "{},{}".format(cmd, spd),
            tracked_x if tracked_x is not None else -1,
            height_ratio,
            area_ratio,
            wall_ahead,
            phase,
            " FINISH" if (blob is not None and finish) else "",
            " FINAL" if (blob is not None and final_push) else "",
            clock.fps(),
            field_x, field_y, field_heading,
            search_phase))

    # ---- 屏幕叠加（检录时证明真识别）----
    if TUNE_OVERLAY and not (SHOW_MASK or CALIBRATE_MASK):
        try:
            draw_text(img, 4, 4, "MATCH" if not IS_TRAIN else "TRAIN", color=(0, 255, 0))
            draw_text(img, 4, 18, "{} {}".format(
                "LOCK" if confirmed else "SEEK", phase), color=(255, 255, 0))
            draw_text(img, 4, 32, "FPS {:.0f}".format(clock.fps()), color=(255, 255, 0))
            draw_text(img, 4, 46, "F {:.0f},{:.0f} H{:.0f}".format(
                field_x, field_y, field_heading), color=(0, 255, 255))
        except Exception:
            pass

    mask_show(img)
