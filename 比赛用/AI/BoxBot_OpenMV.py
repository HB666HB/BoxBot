import sensor, image, time, random, math
from pyb import UART

# ============================================================================
# BOXBOT 视觉大脑（OpenMV）· 最强进攻版
# ----------------------------------------------------------------------------
# 版本   : 20261129_AI_MAX6
# 配套   : BoxBot_Arduino/BoxBot_Arduino.ino（非阻塞突击版）
# 赛场启动：本文件 WAIT_FOR_GO=True（等裁判 GO）；Arduino 第 54 行 AUTO_START=0。
#
# 【分工】
#   这里 = 眼睛 + 大脑：认颜色、算距离、决定前进/转向/突击/脱困/翻身/撤退重扫。
#   Arduino = 手脚：电机、舵机、动作时序，收到指令就执行。
#
# 【串口协议】（19200，每行一条，\n 结尾）
#   S            停止
#   F[,速度]     前进
#   B[,速度]     后退
#   L[,速度]     原地左转
#   R[,速度]     原地右转
#   G[,速度]     弧线左前（边走边左转，用于绕侧）
#   H[,速度]     弧线右前（边走边右转，用于绕侧）
#   A            突击一次（冲 -> 抬铲 -> 落铲 -> 推）
#   E            脱困一次（抬铲 -> 后退，不前进）
#   V            后退重扫（后退一段 -> 停车，然后重新扫描）
#   T            翻身一次（慢抬慢落）
#
# 【本版强化点】
#   1. 颜色预设更多：青 / 青绿 / 藏青 / 金 / 棕 / 灰 / 白 / 黑 等，
#      并支持同时识别多个颜色（ACTIVE_COLOR 写列表即可）
#   2. 距离改用“色块高度占比”判断，比面积更抗远近和斜视
#   3. 位置平滑 + 速度预测，追移动目标更稳，不容易来回摆
#   4. A 不再自动后退，改成“冲 -> 抬 -> 落 -> 推”，持续压制；
#      骑住卡死才用 E（抬铲后退）脱困
#   5. 追击分段调速：远快近慢；贴脸却偏了先退半步再转，避免打偏/自翻
#   6. 连击计数：连续 3 次突击没打出效果 -> 自动 E 脱离，换角度再来
#   7. 搜索优先朝“最后看到目标的一侧”转，转一会儿停一会儿，找回更快
#   8. 调参输出限频，实战帧率更高
#   9. 长时间行驶/搜索没有进展，或贴住白边界 -> 自动 V 后退，再重新扫描
#  10. 正式比赛的边界是半透明白色：识别阈值按半透明白单独标定，
#      既不误判翻身，也能靠它判断“贴边”
#  11. 单色目标关掉核心色二次检查，色块下限再降 —— 先保证锁得住人
#  12. 战术收敛成三件事：直冲、绕圈、贴脸突然开打，不再堆花招
#  13. 绕圈用 G/H 弧线，始终把对手放在侧前方，贴近后突然切进去
#  14. 每打完一轮自动换绕圈方向，从不同角度反复冲同一个对手
#  15. 用时间里程计粗估自己的位置/朝向，把对手记在虚拟坐标网格上
#  16. 对手丢了先朝记忆点转过去、开到附近左右扫，再退回区域搜索
#  17. 六态进攻机：SEARCH/ALIGN/LIFT/DRAG/RELEASE/RECOVER，入铲前低速对中
#  18. 突击后低速大扭矩继续推 2.2 秒；目标挣脱/消失立即 E 释放后撤
# ============================================================================


# ============================================================================
#                    现场调参：通常只需要改 ACTIVE_COLOR
# ----------------------------------------------------------------------------
#   单色：   ACTIVE_COLOR = "绿"
#   多色：   ACTIVE_COLOR = ("绿", "紫")
#   全自动： ACTIVE_COLOR = "自动"   （同时找所有彩色目标，选最大的那个）
#
# 颜色可选：
#   红 橙 黄 绿 青绿 青 蓝 藏青 紫 粉 金 棕 灰 白 黑 现场
#
# 识别不准时：
#   1) 把 SHOW_MASK 改 True，画面上白色=程序选中的像素，先看选得对不对
#   2) 还不行就开 OpenMV IDE 的阈值编辑器，调好后把底部六个数抄到 SITE_LAB
#      (L最小值, L最大值, A最小值, A最大值, B最小值, B最大值)
# ============================================================================

# 现场只改这一行 ↓↓↓
ACTIVE_COLOR = "绿"

# 需要微调时填六个数，例如 (20, 90, -128, -15, -25, 90)；平时留 None
SITE_LAB = None

# 核心色相对粗筛收紧多少（区分绿/紫这类相近色）。调不准可加到 16~20。
CORE_TIGHTEN = 12

# 颜色范围整体外扩：A/B 各放宽这么多，L 上下各放宽 COLOR_EXPAND_L。
# 外扩只作用于内置预设，SITE_LAB 手动阈值不动；“现场”预设也不动。
COLOR_EXPAND = 6
COLOR_EXPAND_L = 4

# 手动指定核心色；一般留 None 自动算
SITE_CORE_MANUAL = None

# 调参显示：True = 画面显示被选中的像素（白色）。实战请保持 False。
# MASK_MODE："always" 每帧都显示（调参用）；"off" 不显示。
SHOW_MASK = False
MASK_MODE = "always"


# ==================== 颜色预设 ====================
# 格式：(L最小, L最大, A最小, A最大, B最小, B最大)
#   L 0~100 越大越亮；A 负=偏绿、正=偏红；B 负=偏蓝、正=偏黄
COLOR_PRESETS = {
    # 现场实测值（颜色清晰那一版）
    "现场": {"lab": (0, 48, 6, 127, -128, -12)},

    "红":   {"lab": (20, 90, 20, 127, 5, 127)},
    "橙":   {"lab": (30, 95, 15, 127, 20, 127)},
    "黄":   {"lab": (40, 100, -35, 45, 35, 127)},
    "绿":   {"lab": (20, 90, -128, -15, -25, 90)},
    "青绿": {"lab": (20, 90, -128, -40, -10, 70)},
    "青":   {"lab": (20, 90, -128, -25, -45, 30)},
    "蓝":   {"lab": (15, 85, -20, 70, -128, -15)},
    "藏青": {"lab": (10, 70, -10, 40, -128, -20)},
    "紫":   {"lab": (20, 80, 25, 110, -100, -5)},
    "粉":   {"lab": (45, 100, 10, 127, -35, 55)},
    "金":   {"lab": (35, 100, -20, 45, 40, 127)},
    "棕":   {"lab": (10, 65, 0, 60, 25, 127)},
    "灰":   {"lab": (25, 75, -20, 20, -20, 20)},
    "白":   {"lab": (75, 100, -20, 20, -20, 20)},
    "黑":   {"lab": (0, 25, -20, 20, -20, 20)},
}

ENABLE_CORE_CHECK = False
ENABLE_GEOMETRY_CHECK = True


# ==================== 阈值构建（自动处理，不用改） ====================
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


def expand_lab(lab):
    """把预设阈值往外放一点点，远处/侧视/光照偏差时更容易认到。"""
    l0, l1, a0, a1, b0, b1 = lab
    l0 = max(0, l0 - COLOR_EXPAND_L)
    l1 = min(100, l1 + COLOR_EXPAND_L)
    a0 = max(-128, a0 - COLOR_EXPAND)
    a1 = min(127, a1 + COLOR_EXPAND)
    b0 = max(-128, b0 - COLOR_EXPAND)
    b1 = min(127, b1 + COLOR_EXPAND)
    return (l0, l1, a0, a1, b0, b1)


def make_core(lab, tighten):
    """由粗筛自动生成核心色：A、B 各往里收 tighten，L 完全不限。"""
    l0, l1, a0, a1, b0, b1 = lab
    a0n = min(a0 + tighten, a1)
    a1n = max(a1 - tighten, a0)
    b0n = min(b0 + tighten, b1)
    b1n = max(b1 - tighten, b0)
    return (0, 100, a0n, a1n, b0n, b1n)


def build_thresholds():
    """返回 (粗筛列表, 说明)。支持单色 / 多色 / 自动。"""
    if SITE_LAB is not None:
        return [normalize_lab(SITE_LAB)], "SITE_LAB"

    if ACTIVE_COLOR == "自动":
        # 自动模式：排除现场底色和黑白灰，避免把场地/围挡当目标
        skip = ("现场", "白", "灰", "黑")
        labs = [normalize_lab(v["lab"]) for k, v in COLOR_PRESETS.items()
                if k not in skip]
        return labs, "自动(全部彩色)"

    if isinstance(ACTIVE_COLOR, (list, tuple)):
        names = list(ACTIVE_COLOR)
    else:
        names = [ACTIVE_COLOR]

    labs = []
    for n in names:
        if n not in COLOR_PRESETS:
            raise ValueError("ACTIVE_COLOR 名字不对，可选: " +
                             ", ".join(COLOR_PRESETS.keys()))
        lab = normalize_lab(COLOR_PRESETS[n]["lab"])
        # “现场”是实测值，保持原样；其它颜色按需求整体外扩
        if n != "现场":
            lab = expand_lab(lab)
        labs.append(lab)
    return labs, "+".join(names)


LAB_THRESHOLDS, LAB_SOURCE = build_thresholds()

if SITE_CORE_MANUAL is not None:
    CORE_THRESHOLDS = [normalize_lab(SITE_CORE_MANUAL)]
    CORE_SOURCE = "手动 SITE_CORE_MANUAL"
elif ENABLE_CORE_CHECK and ACTIVE_COLOR != "自动":
    CORE_THRESHOLDS = [make_core(l, CORE_TIGHTEN) for l in LAB_THRESHOLDS]
    CORE_SOURCE = "自动收紧 {}".format(CORE_TIGHTEN)
else:
    # 自动模式颜色太多，核心色检查会拖慢帧率，直接关掉
    CORE_THRESHOLDS = []
    CORE_SOURCE = "未启用"

print("=" * 46)
print("颜色来源 : {}".format(LAB_SOURCE))
print("粗筛 lab : {}".format(LAB_THRESHOLDS))
print("核心 core: {} ({})".format(CORE_THRESHOLDS if CORE_THRESHOLDS else "关", CORE_SOURCE))
print("=" * 46)


# ============================================================================
#  第 1 层：识别参数
# ============================================================================

# 目标色块最少像素。远处找不到 -> 50~60；背景杂点误认 -> 90~120。
BLOB_PIXELS_MIN = 55

# 核心色块最少像素（配合 CORE_TIGHTEN）。真目标被挡掉 -> 降到 20~30。
CORE_PIXELS_MIN = 30

BLOB_MERGE = True      # 把相邻碎块拼成一个目标
BLOB_MARGIN = 12       # 拼块容忍间隙

BLOB_DENSITY_MIN = 0.28     # 填充率下限，滤掉反光/条纹
ASPECT_RATIO_MIN = 0.12     # 高宽比范围（侧视时会很扁，放宽）
ASPECT_RATIO_MAX = 5.00

TARGET_MAX_X_JUMP = 95      # 相邻两帧 X 最大跳变（超过就不认）
TARGET_CONFIRM_FRAMES = 2   # 连续几帧确认目标存在
TARGET_LOST_CONFIRM_FRAMES = 4


# ============================================================================
#  第 2 层：追踪与距离（本版核心：用“高度占比”判距离）
# ============================================================================

CENTER_X = 160              # QVGA 宽 320，中心 160
DEAD_ZONE = 22              # 对准死区（像素）
DEAD_ZONE_EXIT = 38         # 失准门限（滞回，必须大于 DEAD_ZONE）
CX_SMOOTH = 0.60            # 位置平滑系数（0~1，越大越跟手）
AIM_LOOKAHEAD_MS = 90       # 预测提前量（追移动目标用）

# 面积占比够近门限（兜底判据）
NEAR_RATIO = 0.055
# 色块高度占画面比例够近门限（主判据，更稳）
#   标定：把车停在铲子刚好碰得到对方的位置，看串口打印的“高=”，填进来
NEAR_HEIGHT_RATIO = 0.28
# 极近：不再等确认帧，直接开打
URGENT_HEIGHT_RATIO = 0.42
# 贴脸：目标占画面高度超过这个值，先退半步再转
FACEOFF_HEIGHT_RATIO = 0.55
# 远距离：面积小于这个值就用全速追
FAR_RATIO = 0.015


# ============================================================================
#  第 3 层：突击节奏
# ============================================================================

# 连续多少帧“已对准 + 够近”才发 A。
#   本版改成 1：够近就开打，更突然；误抬铲 -> 改回 2~3
ATTACK_CONFIRM_FRAMES = 1

# 连续突击多少次没打出效果就 E 脱离（换角度重来）
#   老是原地顶牛 -> 2；正常推人却老脱离 -> 4~5
BURST_MAX = 2

# 发 A / E 后静默多久，等 Arduino 把整套动作跑完。
# Arduino 突击约 760ms，脱困约 950ms，这里各留余量。
ATTACK_HOLD_MS = 880
ESCAPE_HOLD_MS = 1080


# ============================================================================
#  第 4 层：近距盲区（贴脸看不到目标）
# ============================================================================
# 最后看到目标时已经贴脸 -> 判定被挡住，发 E（抬铲后退）把距离重新拉开
NEAR_LOST_RATIO = 0.10
NEAR_LOST_HEIGHT = 0.40
BLIND_ATTACK_MAX = 2        # 连续盲脱困次数上限
LOST_MEMORY_MS = 700        # 丢目标后多久内还算“刚贴脸”


# ============================================================================
#  第 5 层：速度
# ============================================================================

SPEED_FWD = 250             # 远距离追击（拉满）
SPEED_MID = 210             # 中距离
SPEED_NEAR = 185            # 近距离/确认攻击时
SPEED_BACK = 220            # 后退
SEND_INTERVAL_MS = 100      # 心跳间隔（必须 < Arduino 的 400ms 超时）

RECOIL_MS = 150             # 贴脸偏了：后退半步的时长
RECOIL_INTERVAL_MS = 650    # 两次后退至少间隔


# ============================================================================
#  第 6 层：方向修正（转一小段 -> 停下复查 -> 再决定）
# ============================================================================

TURN_SPEED = 115
TURN_GAIN = 1.0             # 转向时长 = |偏差| * GAIN（毫秒）
TURN_PULSE_MIN_MS = 100
TURN_PULSE_MAX_MS = 280
TURN_SETTLE_MS = 150


# ============================================================================
#  第 7 层：搜索
# ============================================================================

SEARCH_SPIN_SPEED = 85
SEARCH_SPIN_MS = 420        # 每次持续旋转
SEARCH_REST_MS = 380        # 每次停下观察（找回目标的关键窗口）
SEARCH_SWAP_MS = 1800       # 多久换一次方向
SEARCH_CREEP_MS = 220       # 搜索时短距离前探
SEARCH_CREEP_SPEED = 110


# ============================================================================
#  第 7.4 层：进攻节奏（直冲 / 绕圈 / 突袭）
# ============================================================================
ENABLE_ORBIT = True

# 第一次接敌有这么大比例直接绕圈，其余直冲抢节奏
ORBIT_PCT_FIRST = 50

# 绕圈时目标故意不放在正中，先偏出去这么多像素，贴近后再突然切进去
ORBIT_EXTRA_PX = 24
ORBIT_BIAS_MAX = 105
ORBIT_MIN_HEIGHT = 0.13     # 太远先直冲拉近，到这个距离再开始绕
SPEED_ORBIT = 185           # 弧线绕圈速度（G/H）

# 绕这么久还没找到机会，就换个方向接着绕
ORBIT_SWITCH_MS = 1800

# 打完一拳后短退一下，拉开一点再换角度
RECOVER_MS = 160

# 对手正冲过来：高度每帧涨这么多，就提前迎击
INCOMING_RATE = 0.012
INCOMING_MIN_HEIGHT = 0.23


# ============================================================================
#  第 7.6 层：对手位置记忆 + 虚拟坐标网格
# ============================================================================
ENABLE_MAP_MEMORY = True
DRAW_MAP = True

# 对抗区约 0.8m x 0.8m；地图以“我方”为中心显示 ±MAP_HALF_CM
ARENA_CM = 80.0
MAP_HALF_CM = 45.0
MAP_PX = 72                 # 右上角迷你地图边长（像素）
MAP_GRID_CM = 10.0          # 虚拟网格间距
MAP_DRAW_EVERY = 3          # 每几帧画一次，省算力

# 没有编码器，只能按“指令速度 × 时间”粗估里程，允许有漂移
CM_PER_SEC_FULL = 32.0      # 255 满速约 32cm/s
TURN_DEG_PER_SEC_FULL = 190.0
ARC_TURN_DEG_PER_SEC = 95.0 # 弧线速度 185 时约 95°/s

# 目标测距：距离(cm) ≈ DIST_K / 色块像素高；可按实测改
DIST_K = 2400.0
DIST_MIN_CM = 12.0
DIST_MAX_CM = 120.0
CAM_HFOV_DEG = 70.0         # 镜头水平视场角，按实际镜头改

# 记忆有效期 / 到点距离 / 到点后的左右扫描
MEMORY_TTL_MS = 8000
MEMORY_ARRIVE_CM = 22.0
MEMORY_SCAN_MS = 2200
MEMORY_SCAN_SPEED = 75


# ============================================================================
#  第 7.7 层：六态进攻机（参考举升型 Lifter 的思路）
#  SEARCH -> ALIGN -> LIFT -> DRAG -> RELEASE -> RECOVER
# ============================================================================
ATTACK_ALIGN_PX = 18        # 入铲对位：最后允许的横向误差（像素）
FINE_TURN_SPEED = 60        # 最后微调速度，避免转过头
DRAG_SPEED = 150            # 拖拽/推压：低速大扭矩
DRAG_MAX_MS = 2200          # 一次拖拽最长多久
DRAG_ESCAPE_HEIGHT = 0.20   # 目标高度掉到这以下，视为挣脱
PASSIVE_LIMIT_MS = 8000     # 多久没进攻就强制压上去


# ============================================================================
#  第 7.8 层：裁判启动 + 开局扫场 + 诱骗反击
# ============================================================================
WAIT_FOR_GO = True          # 比赛 True：等 Arduino 的裁判 GO；单板调试改 False
START_SCAN_MS = 3200        # 开局先转一圈多找对手（太长会丢掉先手）
START_SCAN_SPEED = 160
ENABLE_BAIT = True           # 诱骗：停一下让对手冲，再侧闪反击
BAIT_CHANCE = 18             # 新目标触发概率（%）
BAIT_STOP_MS = 180
BAIT_SIDE_MS = 420
BAIT_SIDE_SPEED = 195


# ============================================================================
#  第 7.5 层：长时间没进展 -> 自动后退重扫
# ============================================================================
# “进展”指：新确认目标 / 比本次追击更靠近一点 / 成功出手。
# 只有转圈搜索、原地顶牛、越追越远都算没进展。

# 连续多久没进展就判定“白跑”，发 V 后退再扫描。
#   退得太频繁 -> 加到 8000~10000；总是卡在边界不脱身 -> 降到 4000~5000
USELESS_DRIVE_MS = 6000

# 发 V 后静默多久。Arduino 后退约 800ms，这里留余量。
RETREAT_HOLD_MS = 1000

# 两次后退重扫的最小间隔，防止刚退完又马上退。
RETREAT_COOLDOWN_MS = 2500

# 高度占比比本次追击的最好成绩多这么多，才算“又靠近了一点”。
PROGRESS_HEIGHT_GAIN = 0.03

# 贴住半透明白边界：边界像素占比超过上限并持续一段时间 -> 直接后退重扫。
# 被边界挡住时怎么转都找不到目标，先退开才有视野。
BOUNDARY_FILL_RATIO = 0.32
BOUNDARY_FILL_MS = 1200


# ============================================================================
#  第 8 层：翻身检测（白边位置法 + 突发全黑兜底）
# ============================================================================

FLIP_BY_WHITE_EDGE = True

# ---- 突发全黑兜底 ----
# 只有“刚才还看得见亮场景，突然整幅画面变黑”才翻身（镜头被盖住/贴死）。
# 如果一开机环境本来就暗，不触发 —— 避免在暗场地里不停自己翻身。
ENABLE_BLACKOUT_FLIP = True
BLACKOUT_L_MEAN = 10        # 平均亮度低于此值算黑屏（L 范围 0~100）
BRIGHT_REF_MIN = 25         # 亮度高于此值才更新“正常场景”参考
BRIGHT_MEMORY_MS = 8000     # 多久内见过亮场景，才允许判突发黑屏

FLIP_COOLDOWN_MS = 4000
FLIP_CONFIRM_FRAMES = 4
FLIP_HOLD_MS = 2000

# 正式比赛的边界是半透明白色：白会被背景/曝光拉低，还会带一点底色，
# 所以 L 下限比纯白低、A/B 也放得宽一些。
# 只用于“贴边判定”，不参与翻身判定（翻身仍用纯白，避免误翻）。
# 现场调不准时，用 OpenMV IDE 阈值编辑器取边界处的六个数填到这里。
BOUNDARY_LAB = (52, 100, -22, 22, -22, 22)

WHITE_EDGE_LAB = (70, 100, -20, 20, -20, 20)   # 翻身判据：纯白挡边
WHITE_MIN_PIXELS = 250
WHITE_TOP_RATIO = 0.60
WHITE_DOMINANT_MIN = 0.08
# 白像素占全画面超过这个比例：多半是正对着白墙/整片白，分不清上下，不判翻
WHITE_MAX_RATIO = 0.65
WHITE_BAND_SPLIT = 0.50

# 旧亮度判据（FLIP_BY_WHITE_EDGE = False 时才用）
BRIGHT_DARK_MEAN = 12
BRIGHT_WHITE_MEAN = 245
BRIGHT_LOW_SAT_STD = 6
UPSIDE_DOWN_RATIO = 0.78


# ============================================================================
#  第 9 层：摄像头
# ============================================================================

CAMERA_SETTLE_MS = 3000     # 开机自动校准（镜头要朝空场地）
LOCK_CAMERA_SETTINGS = True
UART_NUM = 3                # OpenMV UART3（P4/P5）
BAUDRATE = 19200


# ==================== 摄像头初始化 ====================
sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)
sensor.set_hmirror(True)
sensor.set_vflip(True)

print("摄像头正在校准，请保持镜头朝向空场地")
sensor.skip_frames(time=CAMERA_SETTLE_MS)

if LOCK_CAMERA_SETTINGS:
    try:
        g = sensor.get_gain_db()
        e = sensor.get_exposure_us()
        w = sensor.get_rgb_gain_db()
        sensor.set_auto_gain(False, gain_db=g)
        sensor.set_auto_exposure(False, exposure_us=e)
        sensor.set_auto_whitebal(False, rgb_gain_db=w)
        print("摄像头曝光、增益和白平衡已锁定")
    except Exception as err:
        print("摄像头参数锁定失败，继续使用自动模式:", err)

uart = UART(UART_NUM, BAUDRATE)
uart.init(BAUDRATE, bits=8, parity=None, stop=1)

clock = time.clock()
random.seed(time.ticks_ms())   # 每局战术不重样


# ==================== 固件版本兼容层 ====================
# OpenMV v4：blob.pixels() 等方法；v5：blob.pixels 等属性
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
    """探测绘图接口：v5+ 坐标要打包成元组。"""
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


def st_l_mean(stats):
    v = getattr(stats, "l_mean")
    return v() if callable(v) else v


def st_l_stdev(stats):
    v = getattr(stats, "l_stdev")
    return v() if callable(v) else v


# ==================== 翻身检测 ====================
def white_edge_position(img):
    """返回 (白像素总数, 上半部白像素, 下半部白像素)。"""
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


def boundary_ratio(img):
    """半透明白色边界占画面的比例（0~1）。"""
    blobs = img.find_blobs(
        [BOUNDARY_LAB],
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


def frame_is_flipped(img):
    """返回 (是否翻了, 说明, 白边信息)。

    判据 A：白色挡边跑到画面上半部 -> 翻车。
    判据 B：突发全黑兜底 —— 必须“之前见过亮场景”才触发，
            防止暗场地 / 开机就暗时不停自己翻身。
    """
    global bright_ref, last_bright_ms

    total, top, bottom = white_edge_position(img)
    area = img.width() * img.height()

    if total >= area * WHITE_DOMINANT_MIN:
        # 整幅画面几乎全白：正对着白墙或被挡住，上下分不清，不判翻
        if total > area * WHITE_MAX_RATIO:
            return False, "", (total, top, bottom)
        top_ratio = top / float(total)
        if top_ratio >= WHITE_TOP_RATIO:
            return True, "白边在上方(%.0f%%)" % (top_ratio * 100), (total, top, bottom)
        return False, "", (total, top, bottom)

    if ENABLE_BLACKOUT_FLIP:
        stats = img.get_statistics()
        mean_l = st_l_mean(stats)
        now = time.ticks_ms()

        # 记录“正常亮场景”的最后出现时间
        if mean_l >= BRIGHT_REF_MIN:
            bright_ref = mean_l
            last_bright_ms = now

        # 只有刚刚还亮着、突然变黑，才认为是被盖住/翻车
        if (mean_l <= BLACKOUT_L_MEAN and
                bright_ref >= BRIGHT_REF_MIN and
                time.ticks_diff(now, last_bright_ms) <= BRIGHT_MEMORY_MS):
            return True, "突发全黑(亮度%.0f)" % mean_l, (total, top, bottom)

    return False, "", (total, top, bottom)


def frame_is_unusable(img):
    """旧版兜底：太暗/太亮/上下亮度反差。"""
    stats = img.get_statistics()
    mean_l = st_l_mean(stats)
    if mean_l < BRIGHT_DARK_MEAN:
        return True, "太暗"
    if mean_l > BRIGHT_WHITE_MEAN:
        return True, "太亮"
    w = img.width()
    h = img.height()
    top = img.get_statistics(roi=(0, 0, w, h // 3))
    bottom = img.get_statistics(roi=(0, h - h // 3, w, h // 3))
    top_l = st_l_mean(top)
    bottom_l = st_l_mean(bottom)
    if bottom_l > 1 and top_l > bottom_l * UPSIDE_DOWN_RATIO and top_l > bottom_l:
        return True, "视角颠倒"
    if mean_l > 200 and st_l_stdev(stats) < BRIGHT_LOW_SAT_STD:
        return True, "过曝无内容"
    return False, ""


# ==================== 识别辅助 ====================
def blob_pass_geometry(blob):
    """形状 + 面积检查。"""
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
    """核心色确认：区分被同一宽窗口圈住的不同颜色。"""
    if not CORE_THRESHOLDS:
        return True
    core = img.find_blobs(
        CORE_THRESHOLDS,
        pixels_threshold=CORE_PIXELS_MIN,
        merge=True,
        margin=BLOB_MARGIN,
        roi=bl_rect(blob),
    )
    return bool(core)


def find_tracked_target(img, previous_x):
    """返回本帧目标 blob，没有则 None。

    先看附近有没有目标；附近没有就直接选最大的那块，
    不再因为一次跳变把整帧目标丢掉 —— 先锁得住人，再谈精度。
    """
    blobs = img.find_blobs(
        LAB_THRESHOLDS,
        pixels_threshold=BLOB_PIXELS_MIN,
        merge=BLOB_MERGE,
        margin=BLOB_MARGIN,
    )
    if not blobs:
        return None
    valid = [b for b in blobs if blob_pass_geometry(b) and blob_pass_core_color(img, b)]
    if not valid:
        return None
    if previous_x is not None:
        nearby = [b for b in valid if abs(bl_cx(b) - previous_x) <= TARGET_MAX_X_JUMP]
        if nearby:
            valid = nearby
    return max(valid, key=lambda b: bl_pixels(b))


def angle_wrap(a):
    while a > 180.0:
        a -= 360.0
    while a < -180.0:
        a += 360.0
    return a


def update_pose(now):
    """没有编码器，用“指令速度 × 时间”粗估位置和朝向。"""
    global pose_x, pose_y, pose_h, pose_ms
    dt = (now - pose_ms) / 1000.0
    if dt <= 0:
        return
    pose_ms = now
    if dt > 0.30:
        dt = 0.30

    cmd = last_motion_cmd
    spd = last_motion_spd
    h = math.radians(pose_h)

    if cmd in ("L", "R"):
        rate = TURN_DEG_PER_SEC_FULL * (spd / 255.0)
        pose_h += rate * dt if cmd == "R" else -rate * dt
    elif cmd in ("F", "B"):
        v = CM_PER_SEC_FULL * (spd / 255.0)
        if cmd == "B":
            v = -v
        pose_x += v * math.sin(h) * dt
        pose_y += v * math.cos(h) * dt
    elif cmd in ("G", "H"):
        v = CM_PER_SEC_FULL * (spd / 255.0) * 0.70
        rate = ARC_TURN_DEG_PER_SEC * (spd / 185.0)
        pose_x += v * math.sin(h) * dt
        pose_y += v * math.cos(h) * dt
        pose_h += rate * dt if cmd == "H" else -rate * dt
    elif cmd == "A":
        v = 18.0
        pose_x += v * math.sin(h) * dt
        pose_y += v * math.cos(h) * dt
    elif cmd == "E":
        v = -16.0
        pose_x += v * math.sin(h) * dt
        pose_y += v * math.cos(h) * dt
    elif cmd == "V":
        v = -12.0
        pose_x += v * math.sin(h) * dt
        pose_y += v * math.cos(h) * dt

    if pose_x > ARENA_CM:
        pose_x = ARENA_CM
    elif pose_x < -ARENA_CM:
        pose_x = -ARENA_CM
    if pose_y > ARENA_CM:
        pose_y = ARENA_CM
    elif pose_y < -ARENA_CM:
        pose_y = -ARENA_CM
    pose_h = pose_h % 360.0


def draw_map(img):
    """在右上角画虚拟坐标网格：中心是我方，绿点是记住的对手位置。"""
    if not DRAW_MAP:
        return
    x0 = img.width() - MAP_PX - 4
    y0 = 4
    cx = x0 + MAP_PX // 2
    cy = y0 + MAP_PX // 2
    border = (0, 170, 0) if boundary_now < 0.20 else (255, 140, 0)

    img.draw_rectangle((x0, y0, MAP_PX, MAP_PX), color=border)
    step = int(MAP_PX * MAP_GRID_CM / (2.0 * MAP_HALF_CM))
    if step < 4:
        step = 4
    i = cx - step
    while i > x0:
        img.draw_rectangle((i, y0 + 1, 1, MAP_PX - 2), color=(70, 70, 70))
        i -= step
    i = cx + step
    while i < x0 + MAP_PX:
        img.draw_rectangle((i, y0 + 1, 1, MAP_PX - 2), color=(70, 70, 70))
        i += step
    i = cy - step
    while i > y0:
        img.draw_rectangle((x0 + 1, i, MAP_PX - 2, 1), color=(70, 70, 70))
        i -= step
    i = cy + step
    while i < y0 + MAP_PX:
        img.draw_rectangle((x0 + 1, i, MAP_PX - 2, 1), color=(70, 70, 70))
        i += step
    # 坐标轴：前进方向朝上
    img.draw_rectangle((cx, y0 + 1, 1, MAP_PX - 2), color=(0, 120, 255))
    img.draw_rectangle((x0 + 1, cy, MAP_PX - 2, 1), color=(0, 120, 255))

    if mem_x is not None:
        rx = mem_x - pose_x
        ry = mem_y - pose_y
        h = math.radians(pose_h)
        right_cm = rx * math.cos(h) - ry * math.sin(h)
        fwd_cm = rx * math.sin(h) + ry * math.cos(h)
        scale = MAP_PX / (2.0 * MAP_HALF_CM)
        px = cx + int(right_cm * scale)
        py = cy - int(fwd_cm * scale)
        if px < x0 + 2:
            px = x0 + 2
        elif px > x0 + MAP_PX - 3:
            px = x0 + MAP_PX - 3
        if py < y0 + 2:
            py = y0 + 2
        elif py > y0 + MAP_PX - 3:
            py = y0 + MAP_PX - 3
        age = time.ticks_diff(time.ticks_ms(), mem_ms)
        color = (0, 255, 0) if age < 3000 else (255, 255, 0)
        draw_cross(img, px, py, color=color)

    draw_cross(img, cx, cy, color=(255, 255, 255))


def set_fsm(s, why):
    global fsm, fsm_ms
    if fsm != s:
        print("状态 {} -> {} ({})".format(fsm, s, why))
        fsm = s
        fsm_ms = time.ticks_ms()


def send_cmd(cmd, speed=None):
    global last_motion_cmd, last_motion_spd
    if speed is None:
        uart.write(cmd + "\n")
        last_motion_spd = 0
    else:
        uart.write(cmd + "," + str(speed) + "\n")
        last_motion_spd = speed
    last_motion_cmd = cmd


def mask_show(img):
    if SHOW_MASK and MASK_MODE == "always":
        img.binary(LAB_THRESHOLDS)


# ==================== 主循环 ====================
tracked_x = None
seen_frames = 0
lost_frames = 0
confirmed = False
aligned = False

# 搜索状态机
search_dir = "L"
search_phase = "rest"       # 丢目标先停下看一眼，不立刻转
search_phase_ms = time.ticks_ms()
last_swap_ms = time.ticks_ms()

# 进攻节奏：rush 直冲 / orbit 绕圈
phase = "rush"
orbit_dir = 1
orbit_start_ms = time.ticks_ms()
last_attack_ms = 0
recover_until = 0
recover_after_attack = False
frame_no = 0

# 粗略里程计 / 对手记忆
pose_x = 0.0
pose_y = 0.0
pose_h = 0.0
pose_ms = time.ticks_ms()
last_motion_cmd = "S"
last_motion_spd = 0
mem_x = None
mem_y = None
mem_ms = 0
mem_scan_start = 0

# 六态机
fsm = "SEARCH"
fsm_ms = time.ticks_ms()
last_action = ""
drag_start_ms = 0
last_offense_ms = time.ticks_ms()
start_scan_until = 0
bait_start_ms = 0
bait_dir = 1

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

flip_frames = 0
last_flip_ms = 0
in_flip = False
flip_start_ms = 0

# 突发全黑参考：最近一次看到“亮场景”的亮度与时间
bright_ref = 0.0
last_bright_ms = 0

# 突击确认与连击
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

# 长时间无进展 -> 后退重扫
in_retreat = False
retreat_start_ms = 0
last_retreat_ms = 0
last_progress_ms = time.ticks_ms()
chase_best_height = 0.0
boundary_now = 0.0
boundary_fill_since = None

last_print_ms = 0
PRINT_INTERVAL_MS = 200

DRAW_NEEDS_TUPLE = probe_draw_api(sensor.snapshot())
print("固件绘图接口: {}".format("v5+（坐标用元组）" if DRAW_NEEDS_TUPLE
                                 else "v4.x（坐标分开传）"))

# ==================== 裁判启动握手 ====================
# Arduino 在 A4 检测到裁判启动信号后，通过 D3 给 OpenMV 发 "GO"。
# 收到 GO 之前不动，也不发任何电机指令，避免提前启动。
if WAIT_FOR_GO:
    print("等待裁判启动 GO...")
    while True:
        if uart.any():
            line = uart.readline()
            if line and b"GO" in line:
                break
        time.sleep_ms(10)
    while uart.any():
        uart.read()
    print("收到 GO，开赛")

match_start_ms = time.ticks_ms()
start_scan_until = match_start_ms + START_SCAN_MS
last_offense_ms = match_start_ms
last_progress_ms = match_start_ms
boundary_fill_since = None
print("开局扫场 {}ms".format(START_SCAN_MS))

while True:
    clock.tick()
    img = sensor.snapshot()
    now = time.ticks_ms()
    frame_no += 1
    update_pose(now)        # 用上一帧的电机指令推进虚拟坐标

    # --- 突击/脱困保持期：静默，让 Arduino 跑完整套动作 ---
    if in_attack:
        if time.ticks_diff(now, attack_start_ms) < attack_hold_ms:
            mask_show(img)
            continue
        in_attack = False
        last_cmd = ""
        last_send_ms = 0
        if last_action == "A":
            # 突击/举升结束 -> 继续压上去拖拽
            set_fsm("DRAG", "突击结束")
            drag_start_ms = now
            last_offense_ms = now
            recover_after_attack = False
            recover_until = 0
        elif last_action == "E":
            # 释放/脱困结束 -> 后撤换角度
            set_fsm("RECOVER", "释放结束")
            phase = "orbit"
            orbit_dir = -orbit_dir
            orbit_start_ms = now
            recover_until = now + RECOVER_MS
            recover_after_attack = False
        elif recover_after_attack:
            # 打完一拳退半步，拉开一点再换角度绕进去
            recover_until = now + RECOVER_MS
            recover_after_attack = False

    # --- 后退重扫执行期：静默，等 Arduino 退完再重新扫描 ---
    if in_retreat:
        if time.ticks_diff(now, retreat_start_ms) < RETREAT_HOLD_MS:
            mask_show(img)
            continue
        in_retreat = False
        last_cmd = ""
        last_send_ms = 0
        # 退完清空旧目标，避免拿旧位置去比对，直接重新找
        tracked_x = None
        cx_smooth = None
        confirmed = False
        seen_frames = 0
        lost_frames = 0
        aligned = False
        attack_frames = 0
        phase = "rush"
        recover_until = 0
        recover_after_attack = False
        search_phase = "rest"       # 退完先停下看一眼
        search_phase_ms = now
        last_swap_ms = now
        last_progress_ms = now
        chase_best_height = 0.0
        boundary_fill_since = None

    # --- 翻身执行期：同样静默 ---
    if in_flip:
        if time.ticks_diff(now, flip_start_ms) < FLIP_HOLD_MS:
            mask_show(img)
            continue
        in_flip = False
        last_cmd = ""
        last_send_ms = 0

    # --- 翻身检测（每帧都做，和有没有目标无关）---
    unusable = False
    reason = ""
    white_info = (0, 0, 0)

    if FLIP_BY_WHITE_EDGE:
        unusable, reason, white_info = frame_is_flipped(img)
    else:
        unusable, reason = frame_is_unusable(img)

    blob = find_tracked_target(img, tracked_x)

    # 半透明白边界单独检测（和翻身用的纯白阈值分开，避免误判翻身）
    # 隔 3 帧测一次，把算力留给找目标
    if blob is None:
        if frame_no % 3 == 0:
            boundary_now = boundary_ratio(img)
    else:
        boundary_now = 0.0

    if unusable:
        flip_frames += 1
    else:
        flip_frames = 0

    if (unusable and
            flip_frames >= FLIP_CONFIRM_FRAMES and
            time.ticks_diff(now, last_flip_ms) >= FLIP_COOLDOWN_MS):
        send_cmd("T")
        last_flip_ms = now
        flip_frames = 0
        aligned = False
        tracked_x = None
        cx_smooth = None
        in_flip = True
        flip_start_ms = now
        # 翻过一次后位置/朝向不可信，重置虚拟坐标和记忆
        pose_x = 0.0
        pose_y = 0.0
        pose_h = 0.0
        pose_ms = now
        mem_x = None
        mem_y = None
        mem_scan_start = 0
        set_fsm("SEARCH", "翻身重置")
        last_action = ""
        print("判定翻车({}) -> 发 T".format(reason))
        mask_show(img)
        continue

    # 本帧默认值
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

        if cx_smooth is None:
            cx_smooth = float(cx_raw)
            vx = 0.0
        else:
            dt_ms = time.ticks_diff(now, cx_ms)
            if dt_ms <= 0:
                dt_ms = 1
            new_cx = cx_smooth + CX_SMOOTH * (cx_raw - cx_smooth)
            vx = (new_cx - cx_smooth) * 1000.0 / dt_ms     # 像素/秒
            cx_smooth = new_cx
        cx_ms = now

        tracked_x = int(cx_smooth)
        pred_x = cx_smooth + vx * (AIM_LOOKAHEAD_MS / 1000.0)
        if pred_x < 0:
            pred_x = 0
        if pred_x > img.width() - 1:
            pred_x = img.width() - 1

        # 对手是否正快速靠近（用于提前迎击）
        incoming = 0.0
        if time.ticks_diff(now, last_seen_ms) <= 120 and last_seen_area > 0:
            incoming = height_ratio - last_seen_height

        if seen_frames >= TARGET_CONFIRM_FRAMES:
            if not confirmed:
                # 新确认一个目标算“有进展”，重新计时
                confirmed = True
                last_progress_ms = now
                chase_best_height = height_ratio
                # 很久没打了先直冲抢节奏；刚打完就继续换角度绕
                if (phase != "rush" and
                        time.ticks_diff(now, last_attack_ms) > 3500):
                    phase = "rush"
                if (phase == "rush" and
                        random.randint(1, 100) <= ORBIT_PCT_FIRST):
                    phase = "orbit"
                    orbit_dir = 1 if random.randint(0, 1) else -1
                orbit_start_ms = now
                if (ENABLE_BAIT and
                        height_ratio < NEAR_HEIGHT_RATIO * 0.85 and
                        random.randint(1, 100) <= BAIT_CHANCE):
                    # 诱骗：先停一下，让对手冲过来，再侧闪
                    phase = "bait"
                    bait_start_ms = now
                    bait_dir = 1 if random.randint(0, 1) else -1
                if fsm == "SEARCH":
                    set_fsm("ALIGN", "锁定目标")
            if fsm == "RECOVER":
                set_fsm("ALIGN", "恢复后重新接敌")

        # 比本次追击的最好成绩又靠近了一点 -> 有进展
        if height_ratio >= chase_best_height + PROGRESS_HEIGHT_GAIN:
            chase_best_height = height_ratio
            last_progress_ms = now

        # 把对手的位置记到虚拟坐标网格里
        if ENABLE_MAP_MEMORY and seen_frames >= TARGET_CONFIRM_FRAMES:
            d_cm = DIST_K / max(float(bl_h(blob)), 1.0)
            if d_cm < DIST_MIN_CM:
                d_cm = DIST_MIN_CM
            elif d_cm > DIST_MAX_CM:
                d_cm = DIST_MAX_CM
            bearing = ((cx_smooth - CENTER_X) / CENTER_X) * (CAM_HFOV_DEG / 2.0)
            ang = math.radians(pose_h + bearing)
            ox = pose_x + d_cm * math.sin(ang)
            oy = pose_y + d_cm * math.cos(ang)
            if mem_x is None:
                mem_x = ox
                mem_y = oy
            else:
                mem_x = mem_x * 0.65 + ox * 0.35
                mem_y = mem_y * 0.65 + oy * 0.35
            if mem_x > ARENA_CM:
                mem_x = ARENA_CM
            elif mem_x < -ARENA_CM:
                mem_x = -ARENA_CM
            if mem_y > ARENA_CM:
                mem_y = ARENA_CM
            elif mem_y < -ARENA_CM:
                mem_y = -ARENA_CM
            mem_ms = now
            mem_scan_start = 0

        # 绕太久还没找到机会，就换个方向接着绕
        if (phase == "orbit" and
                time.ticks_diff(now, orbit_start_ms) >= ORBIT_SWITCH_MS and
                height_ratio < NEAR_HEIGHT_RATIO):
            orbit_dir = -orbit_dir
            orbit_start_ms = now

        # 绕圈偏移：先把目标放在侧前方接近，贴脸时归零 -> 突然切进去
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

        # 对准判定：滞回，避免中心小幅晃动反复切换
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
        # 对手正冲过来：不等完全够近，提前迎击，打它一个措手不及
        if (not near and confirmed and
                incoming >= INCOMING_RATE and
                height_ratio >= INCOMING_MIN_HEIGHT):
            near = True

        # 太久没进攻：别绕了，直接压上去
        if (fsm == "ALIGN" and
                time.ticks_diff(now, last_offense_ms) > PASSIVE_LIMIT_MS):
            phase = "rush"
            orbit_start_ms = now

        if phase == "bait":
            if near:
                # 对手已经贴脸，不诱骗了，直接转正常进攻
                phase = "rush"
                orbit_start_ms = now
            else:
                b_elapsed = time.ticks_diff(now, bait_start_ms)
                if b_elapsed < BAIT_STOP_MS:
                    # 先停住，看对手冲不冲
                    cmd = "S"
                    spd = None
                elif b_elapsed < BAIT_STOP_MS + BAIT_SIDE_MS:
                    # 侧闪，让开正面再切侧面
                    cmd = "G" if bait_dir < 0 else "H"
                    spd = BAIT_SIDE_SPEED
                else:
                    phase = "orbit"
                    orbit_dir = bait_dir
                    orbit_start_ms = now
                    cmd = "G" if bait_dir < 0 else "H"
                    spd = SPEED_ORBIT
        elif fsm == "DRAG":
            # 拖拽：低速大扭矩持续前推；挣脱或超时就释放
            if (height_ratio < DRAG_ESCAPE_HEIGHT or
                    time.ticks_diff(now, drag_start_ms) >= DRAG_MAX_MS):
                set_fsm("RELEASE", "拖拽结束")
                cmd = "E"
                spd = None
                hold = ESCAPE_HOLD_MS
                attack_frames = 0
            else:
                cmd = "F"
                spd = DRAG_SPEED
                turn_state = "idle"
                attack_frames = 0
                last_offense_ms = now
        elif time.ticks_diff(now, recover_until) < 0:
            # 打完一拳先退半步，退完再决定下一拳从哪边进
            cmd = "B"
            spd = SPEED_BACK - 40
            turn_state = "idle"
            attack_frames = 0
        elif aligned and near and abs(raw_dx) <= ATTACK_ALIGN_PX:
            turn_state = "idle"
            attack_frames += 1
            if (attack_frames >= ATTACK_CONFIRM_FRAMES or
                    height_ratio >= URGENT_HEIGHT_RATIO):
                attack_frames = 0
                if attack_burst >= BURST_MAX:
                    # 连续打不出效果 -> 抬铲后退脱离，换个角度再来
                    cmd = "E"
                    spd = None
                    hold = ESCAPE_HOLD_MS
                    attack_burst = 0
                    recover_after_attack = False
                    print("连击 {} 次未脱离 -> E 脱困".format(BURST_MAX))
                else:
                    cmd = "A"
                    spd = None
                    hold = ATTACK_HOLD_MS
                    attack_burst += 1
                    recover_after_attack = True
                # 打完立刻换一个绕圈方向：下一次从另一边进来
                last_attack_ms = now
                phase = "orbit"
                orbit_dir = -orbit_dir
                orbit_start_ms = now
            else:
                # 还在确认：保持近距离压制
                cmd = "F"
                spd = SPEED_NEAR

        elif aligned and near:
            # 够近但偏了一点：低速微调，别急着抬铲打偏
            attack_frames = 0
            turn_state = "idle"
            cmd = "L" if raw_dx < 0 else "R"
            spd = FINE_TURN_SPEED

        elif aligned:
            # 对准但还远：直线压上去；绕圈阶段则保持侧前方角度
            attack_frames = 0
            turn_state = "idle"
            cmd = "F"
            if phase == "orbit" and height_ratio >= ORBIT_MIN_HEIGHT:
                spd = SPEED_ORBIT
            else:
                spd = SPEED_FWD if area_ratio < FAR_RATIO else SPEED_MID

        else:
            # 没对准
            attack_frames = 0

            # 绕圈：远/中距离用弧线边走边绕，接近后再突然切进去
            # 偏差太大时仍用原地转，避免绕大圈找不回目标
            if (ENABLE_ORBIT and phase == "orbit" and
                    height_ratio >= ORBIT_MIN_HEIGHT and
                    height_ratio < NEAR_HEIGHT_RATIO * 0.9 and
                    abs(dx_pred) < 120):
                turn_state = "idle"
                cmd = "G" if dx_pred < 0 else "H"
                spd = SPEED_ORBIT
            else:
                if (height_ratio >= FACEOFF_HEIGHT_RATIO and
                        time.ticks_diff(now, last_recoil_ms) >= RECOIL_INTERVAL_MS):
                    # 贴脸但偏了：先退半步，拉开一点再转，避免抬铲打偏/自翻
                    last_recoil_ms = now
                    recoil_until = now + RECOIL_MS

                if time.ticks_diff(now, recoil_until) < 0:
                    cmd = "B"
                    spd = SPEED_BACK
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

        img.draw_rectangle(bl_rect(blob), color=(255, 255, 255))
        draw_cross(img, tracked_x, bl_cy(blob))

    else:
        seen_frames = 0
        if confirmed:
            lost_frames += 1
            if lost_frames >= TARGET_LOST_CONFIRM_FRAMES:
                confirmed = False
                lost_frames = 0
                tracked_x = None
                cx_smooth = None
                attack_burst = 0        # 真丢了，连击清零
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
            # 开局先多转一圈找对手；看到目标会自动切去对位
            cmd = "R"
            spd = START_SCAN_SPEED
        elif fsm == "DRAG":
            # 拖拽中目标消失：立刻释放后撤，避免盲推撞墙
            set_fsm("RELEASE", "拖拽中目标丢失")
            cmd = "E"
            spd = None
            hold = ESCAPE_HOLD_MS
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

            # 优先去“上次看到对手的点”附近找，找不到再退回区域搜索
            mem_age = 99999
            if mem_x is not None:
                mem_age = time.ticks_diff(now, mem_ms)
            use_mem = (ENABLE_MAP_MEMORY and mem_x is not None and
                       mem_age < MEMORY_TTL_MS)

            if use_mem:
                mdx = mem_x - pose_x
                mdy = mem_y - pose_y
                mdist = math.sqrt(mdx * mdx + mdy * mdy)
                mbear = math.degrees(math.atan2(mdx, mdy))
                merr = angle_wrap(mbear - pose_h)
                if abs(merr) > 12.0:
                    # 先转向记忆点；偏差大打快一点
                    cmd = "R" if merr > 0 else "L"
                    spd = 95 if abs(merr) > 30.0 else 70
                elif mdist > MEMORY_ARRIVE_CM:
                    cmd = "F"
                    spd = 150
                else:
                    if mem_scan_start == 0:
                        mem_scan_start = now
                    if time.ticks_diff(now, mem_scan_start) < MEMORY_SCAN_MS:
                        # 到点后左右扫，扫的就是那个点周围
                        ph = (time.ticks_diff(now, mem_scan_start) // 550) % 2
                        cmd = "L" if ph == 0 else "R"
                        spd = MEMORY_SCAN_SPEED
                    else:
                        # 扫完还是没人：放弃这个点，回到正常搜索
                        mem_x = None
                        mem_y = None
                        mem_scan_start = 0
                        cmd = "S"
                        spd = None
            else:
                # 转一会儿 -> 停一会儿看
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
                else:  # creep：短距离前探，别一直原地转
                    if time.ticks_diff(now, search_phase_ms) >= SEARCH_CREEP_MS:
                        search_phase = "spin"
                        search_phase_ms = now
                        cmd = search_dir
                        spd = SEARCH_SPIN_SPEED
                    else:
                        cmd = "F"
                        spd = SEARCH_CREEP_SPEED

    # --- 长时间没进展 / 贴住半透明白边界 -> 自动后退再扫描 ---
    if blob is None and boundary_now >= BOUNDARY_FILL_RATIO:
        if boundary_fill_since is None:
            boundary_fill_since = now
    else:
        boundary_fill_since = None

    useless = time.ticks_diff(now, last_progress_ms) >= USELESS_DRIVE_MS
    boundary_stuck = (boundary_fill_since is not None and
                      time.ticks_diff(now, boundary_fill_since) >= BOUNDARY_FILL_MS)

    if ((useless or boundary_stuck) and
            cmd != "A" and cmd != "E" and
            time.ticks_diff(now, last_retreat_ms) >= RETREAT_COOLDOWN_MS):
        cmd = "V"
        spd = None
        boundary_fill_since = None
        print("{} -> V 后退重扫".format(
            "贴住半透明边界" if boundary_stuck else "长时间无进展"))

    # --- 发送（去重 + 心跳）---
    if (cmd != last_cmd or spd != last_spd or
            time.ticks_diff(now, last_send_ms) >= SEND_INTERVAL_MS):
        send_cmd(cmd, spd)
        last_send_ms = now
        last_cmd = cmd
        last_spd = spd
        if cmd == "A" or cmd == "E":
            last_action = "A" if cmd == "A" else "E"
            last_offense_ms = now
            if cmd == "A":
                set_fsm("LIFT", "入铲对位完成")
            else:
                set_fsm("RELEASE", "抬铲脱离")
            in_attack = True
            attack_start_ms = now
            attack_hold_ms = hold
            last_progress_ms = now
        elif cmd == "V":
            set_fsm("SEARCH", "后退重扫")
            in_retreat = True
            retreat_start_ms = now
            last_retreat_ms = now
            last_progress_ms = now
            chase_best_height = 0.0

    # --- 虚拟坐标网格（右上角，限频绘制）---
    if DRAW_MAP and frame_no % MAP_DRAW_EVERY == 0:
        draw_map(img)

    # --- 调试输出（限频，省开销）---
    if time.ticks_diff(now, last_print_ms) >= PRINT_INTERVAL_MS:
        last_print_ms = now
        if FLIP_BY_WHITE_EDGE and white_info[0] > 0:
            wt, wp, wb = white_info
            white_txt = "白={} 上{:.0f}% 下{:.0f}%".format(
                wt, wp * 100.0 / wt, wb * 100.0 / wt)
        else:
            white_txt = "无白边"

        mem_txt = "-"
        if mem_x is not None:
            mem_txt = "{:.0f},{:.0f}".format(mem_x, mem_y)

        print("指令={} X={} 高={} 边界={:.2f} 状态={} 节奏={} 位=({:.0f},{:.0f},{:.0f}) 记={} {} 帧率={:.1f}".format(
            cmd if spd is None else "{}{}".format(cmd, spd),
            tracked_x if tracked_x is not None else -1,
            "{:.2f}".format(height_ratio) if blob else "-",
            boundary_now,
            fsm,
            phase,
            pose_x, pose_y, pose_h,
            mem_txt,
            ("【翻了:" + reason + "】") if unusable else white_txt,
            clock.fps()))

    mask_show(img)
