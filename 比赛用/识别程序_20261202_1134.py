import sensor, image, time
from pyb import UART

# ============================================================================
# 决策版识别程序（OpenMV = 大脑）
# ----------------------------------------------------------------------------
# Version : 20261202_1134
# 配套    : ArduinoProgram_20261202_1134（或更新版本的运动程序）
#
# 【这个程序负责什么】
#   OpenMV 是"眼睛 + 大脑"：负责看画面、认颜色、判断方向远近，
#   然后直接告诉单片机"现在该干什么"。
#   单片机（UNO）只是"手脚"：收到指令就执行，自己不判断。
#
#   所以：怎么识别、多近才算近、丢了目标怎么办 —— 全都在这个文件里改。
#         舵机转多少度、电机多大力 —— 在 Arduino 程序里改。
#
# 【串口协议】（每行一条，\n 结尾，9600 波特率）
#   S            停止
#   F[,速度]     前进，默认 220
#   B[,速度]     后退，默认 200
#   L[,速度]     原地左转，默认 120
#   R[,速度]     原地右转，默认 120
#   A            攻击一次（UNO 内部跑完整套：冲→抬铲→落→后退）
#   E            脱困一次（抬铲→长时间后退，全程不前进）
#   T            翻身一次（慢抬慢落）
#
#   ⚠ UNO 端现在会对指令做严格格式校验，只接受上面这几种写法。
#     写成 "F 200"（空格）或 "F200"（无逗号）都会被拒绝。
#
# 【波特率必须两端一致】
#   本程序 BAUDRATE = 9600，Arduino 端 link.begin(9600) 必须相同。
#   为什么用 9600 而不是 19200：UNO 的软串口在 19200 下每位只有 52 微秒，
#   很容易被舵机定时器中断打断而丢字节；9600 下每位 104 微秒，稳得多。
# ============================================================================
#
# 【一帧里发生什么】顺序很重要，从上到下优先级递减
#   1. 攻击保持期 / 翻身保持期 → 正在做长动作，什么都不发，等它做完
#   2. 翻身检测        → 白边跑到上半部 = 翻了 → 发 T
#   3. 找目标          → 5 层筛选，找到没找到
#   4. 找到目标了：
#        a) 没对准      → 慢速短脉冲转一下，停一下再看（不硬转）
#        b) 对准且够近  → 连续 3 帧确认 → 发 A 攻击
#        c) 对准但还远  → 发 F 追
#   5. 没找到目标：
#        a) 刚才是贴脸丢的 → 发 E 脱困（先抬铲再长退，把距离拉开）
#           注意：不是发 A！A 开头有前进，骑在对方身上时会推得更深。
#        b) 其它           → 原地"转一会儿停一会儿"搜索
# ============================================================================


# ============================================================================
#                    【故障速查表】出问题先看这里
# ----------------------------------------------------------------------------
# 下面按“你看到什么现象”来查，找到对应参数去改。
# 每个参数具体怎么调，在其定义处的注释里有详细说明。
#
# ── 识别相关 ──────────────────────────────────────────────
# 完全识别不到目标（画面里没有白框）
#     → ACTIVE_COLOR 颜色选错了，或 SITE_LAB 阈值不对
#     → 先把 SHOW_MASK 改成 True，看画面里到底选中了什么
#
# 目标只有零星白点、不连续
#     → SITE_LAB 的 A/B 范围放宽一点（每次 5~10）
#     → 或 BLOB_PIXELS_MIN 从 80 降到 60
#
# 白色场地/背景也变成白的了
#     → SITE_LAB 收紧 A/B（别只调 L）
#     → 或提高 L 最小值
#
# 绿色和紫色分不开（认错目标）
#     → 看 CORE_TIGHTEN，把它从 12 加到 16~20
#
# 远处能识别，走近反而丢了
#     → BLOB_PIXELS_MIN 降一点
#     → 看是不是贴脸遮挡，那就调 NEAR_LOST_RATIO
#
# ── 追踪相关 ──────────────────────────────────────────────
# 车左右来回摇摆、停不下来
#     → DEAD_ZONE 从 25 加大到 30~35（死区放宽）
#     → 或 TURN_GAIN 从 1.1 降到 0.8（转的幅度小一点）
#
# 该转的时候不转、反应慢
#     → TURN_SPEED 从 80 提到 100~110
#     → 或 TURN_PULSE_MIN_MS 从 120 降到 100
#
# 一转身就转过头（摆过头再回来）
#     → TURN_GAIN 从 1.1 降到 0.8
#     → 或 TURN_PULSE_MAX_MS 从 300 降到 220
#
# 追不上目标、跑得太慢
#     → SPEED_FWD 从 200 提到 230~255
#
# ── 攻击相关 ──────────────────────────────────────────────
# 靠近了却不攻击
#     → NEAR_RATIO 从 0.06 降到 0.04（更远就开始打）
#     → 或检查 ATTACK_CONFIRM_FRAMES 是不是设太大
#
# 走着走着突然抬一下铲（误攻击）
#     → ATTACK_CONFIRM_FRAMES 从 3 加到 4~5
#     → 或 NEAR_RATIO 从 0.06 提到 0.08~0.10
#
# 贴到脸上后原地转圈找不到目标
#     → NEAR_LOST_RATIO 从 0.10 降到 0.06~0.08
#
# 贴太近一直顶着推不动
#     → BLIND_ATTACK_MAX 从 2 加到 3
#
# ── 搜索相关 ──────────────────────────────────────────────
# 找不到目标时转得太快、画面糊
#     → SEARCH_SPIN_SPEED 从 100 降到 80
#
# 搜索时老是往同一边转、撞墙
#     → SEARCH_SWAP_MS 从 1200 降到 800（更快换方向）
#
# ── 翻身相关 ──────────────────────────────────────────────
# 没翻车却翻身了（误翻）
#     → WHITE_TOP_RATIO 从 0.60 提到 0.70
#     → 或 WHITE_DOMINANT_MIN 从 0.08 提到 0.12
#
# 翻车了却不翻身
#     → WHITE_TOP_RATIO 从 0.60 降到 0.50
#     → 或 WHITE_EDGE_LAB 的 L 最小值从 70 降到 60
#
# 正立时显示“无白边”（白边没识别到）
#     → WHITE_EDGE_LAB 的 L 最小值 70 → 60
#
# ── 性能相关 ──────────────────────────────────────────────
# 帧率太低（低于 12）、动作一顿一顿
#     → 关掉白边检测：FLIP_BY_WHITE_EDGE = False（但就用不了翻身检测了）
#     → 或把 WHITE_EDGE_LAB 的白边搜索范围缩小
#     → 调完阈值记得把 SHOW_MASK 改回 False（二值化很耗算力）
#
# ── 串口通信相关（和 Arduino 配合）──────────────────────────
# Arduino 串口打印 [拒绝] xxx (格式错误:...)
#     → UNO 端校验拒绝了这条数据，说明线路传输出错
#     → 检查 D2 接线、是否共地、是否有干扰
#
# Arduino 频繁打印 [安全] 超时无指令 -> 停车
#     → 本条指令发出后 400ms 内没等到下一条
#     → 检查 SEND_INTERVAL_MS 是不是大于 400 了
#     → 或 UNO 端 CMD_TIMEOUT_MS 设得太小
#
# Arduino 完全收不到指令
#     → 波特率不一致！本程序 BAUDRATE 与 UNO 的 link.begin() 必须都是 9600
#
# 车动起来但舵机抽动
#     → UNO 端舵机库与软串口抢定时器
#     → 确认 UNO 用的是 Timer2ServoPwm（不是标准 Servo 库）
#
# ⚠ 改参数的三条铁律
#   1) 一次只改一个数，改完立刻试，否则不知道是哪个起了作用
#   2) 改完记下来，方便改回去
#   3) 攻击确认、盲打次数这类"计数类"参数，改动幅度不要超过 ±2
# ============================================================================


# ============================================================================
#                     ★★★ 现场调参：只需要填 1 个数字 ★★★
# ----------------------------------------------------------------------------
# 【调参流程】
#   第 1 步：先把下面 ACTIVE_COLOR 改成对方车身的颜色（绿 / 紫 / 红 / 蓝 /
#           黄 / 橙 / 粉 / 现场），然后直接运行程序。
#   第 2 步：看有没有识别到。
#              · 能识别 → 跳到第 3 步。
#              · 不能识别 → 打开 OpenMV IDE 的“阈值编辑器”，在预设基础上
#                微调，调到右边二值图里车身变白、背景全黑。调好后把它窗口
#                底部的六个数字抄到下面 SITE_LAB。这样就够了，不用管别的。
#   第 3 步：填好 SITE_LAB（或预设已经很准），就完成了。
#             SITE_CORE 会自动算出来，不需要你填。
#
# 【SITE_LAB 六个数的顺序】（照抄编辑器底部，不要打乱）
#   (L最小值, L最大值, A最小值, A最大值, B最小值, B最大值)
#   L：亮度 0~100，越大越亮          A：负数偏绿，正数偏红
#   B：负数偏蓝，正数偏黄
#
# 【各通道怎么调】—— 在阈值编辑器里拖动对应滑块时对照
#   车身不够白 → 放宽“本色”那两个通道的范围（每次 5~10）
#   背景也变白 → 收紧那两个通道的范围，先收 A/B，别急着收 L
#   白色场地变白 → 提高 L最小值，或收紧 A/B（白布的 A、B 都接近 0）
#   黑影/轮子变白 → 提高 L最小值
#   灯光高光变白 → 降低 L最大值；取样时避开高光点
#   绿色和紫色分不开 → 重点看 A：绿 A 为负、紫 A 为正，把 A 范围卡在本色一侧
#
# 【会自动帮你做的两件事】
#   1) 自动纠正写反的 L/A/B：如果你写成 (51, 12, ...) 这种最小值大于最大值
#      的顺序，程序会自动交换，不会因为填反导致一个像素都选不中。
#   2) 自动计算核心色 SITE_CORE：在 SITE_LAB 基础上把 A、B 各往里收
#      CORE_TIGHTEN（默认 12），L 不限。用来排除被宽范围圈进来的别的颜色。
#      你想手动接管就把它设成 None。
# ============================================================================

# 现场只改这两行 ↓↓↓
ACTIVE_COLOR = "黄"          # 对方车身颜色：绿/紫/红/蓝/黄/橙/粉/现场
SITE_LAB = None              # 预设够用就留 None；需要微调时填六个数字，如 (20,90,-128,-15,-25,90)

CORE_TIGHTEN = 12            # 核心色相对粗筛收紧多少（想手动指定就让 SITE_CORE_MANUAL 有值）
SITE_CORE_MANUAL = None      # 一般留 None，自动算

# 【重要】OpenMV IDE 的“阈值编辑器”不会读取脚本里的预设，它只记得自己上次
# 调过的数值。所以开了编辑器看到的数和程序实际在用的数可能是两套。
# 在编辑器里点“重置滑块”右边那个按钮没用，正确做法是：
#   把程序打印的“粗筛 lab”那六个数，手动填到编辑器的六个数字框里。
# 想不靠编辑器、直接在画面里看程序选中了什么，把下面改成 True。
SHOW_MASK = False            # True = 画面里显示“被选中的像素”（白色=选中）

# SHOW_MASK 的显示方式：
#   "always"  —— 每帧都二值化显示。调参时用这个：画面稳定、不闪。
#                （代价：二值化有开销，帧率会降，实战前要关掉）
#   "off"     —— 不显示二值图，正常彩色画面（实战用）
#
# 注意：以前的做法是“在循环末尾顺便二值化”，但循环中途有几处 continue
#       （攻击期、翻身期、翻车判定），那些帧就跳过了二值化，
#       于是 IDE 里一会儿白一会儿彩色 —— 这就是之前看到的“一闪一闪”。
#       现在改成在【每帧最开头】就决定是否二值化，保证每帧表现一致。
MASK_MODE = "always"


# ==================== 颜色预设（不需要改） ====================
COLOR_PRESETS = {
    # 20260813 版实测值（颜色清晰、正确的那一版）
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
}

ENABLE_CORE_CHECK = True
ENABLE_GEOMETRY_CHECK = True


# ==================== 自动处理（不用改） ====================
def clamp_range(lo, hi, low_limit, high_limit):
    """把写反的最小/最大值自动交换过来，并钳到合法范围。"""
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


# 取粗筛：SITE_LAB 有值就用它，否则用颜色预设
if SITE_LAB is not None:
    LAB_THRESHOLD = normalize_lab(SITE_LAB)
    SOURCE = "现场填写 SITE_LAB"
else:
    if ACTIVE_COLOR not in COLOR_PRESETS:
        raise ValueError("ACTIVE_COLOR 名字不对，可选: " + ", ".join(COLOR_PRESETS.keys()))
    LAB_THRESHOLD = normalize_lab(COLOR_PRESETS[ACTIVE_COLOR]["lab"])
    SOURCE = "预设 " + ACTIVE_COLOR

# 取核心色：手动有值用手动，否则自动收紧
if SITE_CORE_MANUAL is not None:
    CORE_LAB_THRESHOLD = normalize_lab(SITE_CORE_MANUAL)
    CORE_SOURCE = "手动 SITE_CORE_MANUAL"
elif not ENABLE_CORE_CHECK:
    CORE_LAB_THRESHOLD = LAB_THRESHOLD
    CORE_SOURCE = "已关闭核心色检查"
else:
    CORE_LAB_THRESHOLD = make_core(LAB_THRESHOLD, CORE_TIGHTEN)
    CORE_SOURCE = "自动收紧 {}".format(CORE_TIGHTEN)

print("=" * 46)
print("阈值来源 : {}".format(SOURCE))
print("粗筛 lab : {}".format(LAB_THRESHOLD))
print("核心 core: {}  ({})".format(CORE_LAB_THRESHOLD, CORE_SOURCE))
print("=" * 46)

# ============================================================================
#  第 1 层：识别参数 —— 决定“能不能看见目标、看见的是不是真的目标”
# ============================================================================

# 目标色块最少要多少像素才承认它是目标。
#   · 远处识别不到（80cm 外找不到）→ 降到 60~70
#   · 背景杂点老是被当成目标   → 提到 100~120
# 参考：QVGA 全画面 76800 像素，80 像素约等于 0.1% 画面。
BLOB_PIXELS_MIN = 80

# 核心色块最少多少像素才算“确认过本色”（配合 CORE_TIGHTEN 使用）。
# 一般不用改。如果目标明明看见了却被核心色挡掉（说明 CORE_TIGHTEN 收太紧），
# 就把这个从 40 降到 20~30 放宽。
CORE_PIXELS_MIN = 40

# 是否把相邻的碎块合并成一个目标。
#    True  → 车身被阴影切成几块时能拼回一个（推荐）
#    False → 每个碎块单独算，容易把车当成多个目标
BLOB_MERGE = True

# 合并碎块时容忍的间隙像素。车身有纹理、反光导致断开时可加大到 15~20。
BLOB_MARGIN = 10

# 色块“填充率”下限 = 实际像素数 / 外接矩形面积。
# 真车身是一整块，填充率高；反光点、细长条纹填充率低。
#   · 反光/条纹被当成目标 → 提到 0.45~0.55
#   · 真实车身被拒掉       → 降到 0.25~0.30
BLOB_DENSITY_MIN = 0.35

# 目标高宽比范围（高 / 宽）。用来排除细长条纹。
#   车身一般 0.5~2.0 之间；如果目标形态特殊（很扁/很瘦）就放宽。
ASPECT_RATIO_MIN = 0.25
ASPECT_RATIO_MAX = 4.00

# 相邻两帧之间，目标 X 坐标最多允许跳多少像素。
# 超过就认为“这不是同一个目标”，暂不接受（等下一帧确认）。
#   · 画面里老在不同色块之间乱跳 → 降到 50~60
#   · 目标快速横移时老丢          → 提到 100~120
TARGET_MAX_X_JUMP = 80

# 连续看到几帧才算“确认目标存在”。防止单帧噪点造成误判。
#   2 = 反应快，但可能被噪点骗；3 = 更稳，但慢一点。
TARGET_CONFIRM_FRAMES = 2

# 连续丢失几帧才认定“目标真的没了”。
# 允许车体晃动、短暂遮挡时不被误判为丢失。
#   · 稍微挡一下就一直丢目标 → 提到 5~6
#   · 丢了目标反应太慢       → 降到 2~3
TARGET_LOST_CONFIRM_FRAMES = 4

# ============================================================================
#  第 2 层：决策参数 —— 决定“看到目标之后该干什么”
# ============================================================================

# 画面中心 X 坐标。QVGA 宽度 320，所以中心是 160。
# ⚠ 只有在改了摄像头分辨率（set_framesize）时才需要跟着改。
CENTER_X = 160

# 对准死区：目标 X 距离中心不超过这个值，就算“对准了”。
#   · 车左右来回摇摆   → 加大到 30~35（范围放宽，不容易反复触发转向）
#   · 对准不够精确     → 减小到 18~22
DEAD_ZONE = 25

# 失准门限：超过这个值才判定“又开始偏了”。
# 比 DEAD_ZONE 大是为了做“滞回”——目标在中心小幅晃动时不会反复切换状态。
# ⚠ 必须比 DEAD_ZONE 大，建议差 10~15。
DEAD_ZONE_EXIT = 40

# 够近的门限：目标面积占整个画面的比例 >= 这个值，就算“够近了，可以攻击”。
# 这个数不是厘米！是“目标占了画面的百分之几”。
#   · 靠近了却不攻击 → 降到 0.04（更远就开始打）
#   · 还离得远就打   → 提到 0.08~0.10
# 标定方法：把车停在“铲子刚好能碰到对方”的位置，看串口打印的“面积=”是多少。
NEAR_RATIO = 0.06

# ============================================================================
#  第 3 层：攻击确认 —— 防止“走着走着突然抬一下铲”
# ============================================================================
# 背景：原来只要某一帧面积偶然跨过 NEAR_RATIO 就立刻发 A。
#       但车在前进时目标会自然变大，帧率低的时候单帧就能跨过阈值，
#       于是出现“追着追着莫名其妙抬一下铲”。
# 现在：必须连续 ATTACK_CONFIRM_FRAMES 帧都满足“已对准 + 够近”才真的攻击。
#       中途任何一帧不满足就清零重新数。
#   · 还是偶尔误抬铲 → 加到 4~5
#   · 想让它更果断   → 降到 2
ATTACK_CONFIRM_FRAMES = 3

# 攻击时是否要求“同时在对准死区内”。
# 保持 True 即可。改成 False 会导致偏着也开打，容易撞墙。
ATTACK_REQUIRE_ALIGNED = True

# ============================================================================
#  第 4 层：近距盲区 —— 解决“贴到脸上后看不到目标就转圈”
# ============================================================================
# 背景：冲太近时对方车身会占满画面 / 挡住镜头 / 画面变暗，
#       识别不到目标 → 程序以为丢了 → 原地旋转，可目标明明就在正前方。
# 做法：记住“最后一次看到目标时有多近”，如果那会儿已经贴脸了，
#       判定为“被挡住了”，改发 A 盲打。
#       选 A 而不是 F，是因为 A 的动作里带 380ms 后退，
#       正好把距离拉开，下个循环就能重新看到目标。
#
# 最后看到目标时面积 >= 这个值 → 认为贴脸了。
#   · 贴脸了却不盲打（还是转圈） → 降到 0.06~0.08
#   · 正常丢目标也乱盲打         → 提到 0.15
NEAR_LOST_RATIO = 0.10

# 连续盲打最多次数。用完还没看到目标，就清掉贴脸记忆、回旋转搜索。
#   · 打 2 次还是推不动 → 加到 3
#   · 觉得盲打太多       → 降到 1
BLIND_ATTACK_MAX = 2

# ============================================================================
#  第 5 层：速度与通信
# ============================================================================

# 追击（前进）速度。UNO 端 F 指令的默认速度是 220，
# 这里会显式带速度发送（F,200），所以以这里为准。
#   · 追不上目标 → 提到 230~255
#   · 冲太猛      → 降到 150~180
SPEED_FWD = 200

# 后退速度（目前主流程没用到，盲打靠 UNO 端的 A 自带后退）。
SPEED_BACK = 200

# 串口发送间隔（毫秒）。即使指令没变也按这个频率重发，当“心跳”用。
# UNO 端超过 400ms 收不到指令就会自动停车，所以必须 < 400。
#   · 坐标更新太慢 → 120~150
#   · UNO 软串口溢出（数据乱码）→ 提到 200
SEND_INTERVAL_MS = 100

# 发完 A 之后要静默多久（毫秒），等 UNO 把整套攻击动作跑完。
# UNO 攻击期间不读串口，发过去的数据会堆积溢出。
#   · UNO 普通攻击 ≈ 920ms（抬铲220 + 落铲200 + 后退380 + 停顿120）
#   · UNO 脱困攻击 ≈ 1930ms（再加 远退650 + 间隔60 + 转向300）
# 所以取 2300，留约 370ms 余量。
# ⚠⚠ 改了 Arduino 的 RETREAT_MS / ESCAPE_* 之后，必须同步加大这个值！
#     否则会出现“攻击完突然乱动一下”（积压的旧指令集中执行）。
ATTACK_HOLD_MS = 2500

# ============================================================================
#  第 6 层：方向修正 —— 解决“电机转得快，一调就转过头”
# ============================================================================
# 核心思路不是“一直转到对准”，而是“转一小段 → 停下复查 → 再决定”。
# 因为转动过程中画面是糊的，拿糊的坐标去判断必然越转越偏。
#
# 修正转向速度（慢）。
#   · 转得太慢、修不过来 → 提到 100~110
#   · 一转身就过冲       → 保持 80 或降到 60~70
TURN_SPEED = 80

# 转向时长 = |偏差像素| × 这个系数（毫秒）。
# 偏差越大转得越久，偏差越小步子越小，天然收敛。
#   · 老是转过头 → 降到 0.8
#   · 转不到位   → 提到 1.3~1.5
TURN_GAIN = 1

# 单次转向时长下限（毫秒）。太小可能电机转不动（克服不了静摩擦）。
TURN_PULSE_MIN_MS = 120

# 单次转向时长上限（毫秒）。再大的偏差也不会一口气转太久。
#   · 大幅度转向时冲过头 → 降到 220~250
TURN_PULSE_MAX_MS = 300

# 转完停下多久（毫秒）再复查。
# 这不是浪费时间——必须让车身停稳、画面不糊，测出的 X 才有意义。
#   · 复查还是拿到糊的坐标 → 提到 220~250
TURN_SETTLE_MS = 180

# ============================================================================
#  第 7 层：搜索 —— 没目标时怎么办
# ============================================================================

# 原地旋转速度。
#   · 转太快画面糊、更找不到 → 降到 60~70（先试这个）
#   · 搜索太慢效率低         → 提到 120
# ⚠ 这是"一直旋转找不到目标"的头号嫌疑参数。转得越快，目标在画面里
#   停留的帧数越少，越容易被判成丢失。建议先试 70。
SEARCH_SPIN_SPEED = 100

# 【搜索节奏：转一会儿 → 停一会儿看】
# 一直连续转是找不到目标的主要原因：
#   旋转 → 画面拖影 → 目标只闪一两帧 → 判丢失 → 继续转 → 死循环。
# 改成"转一小段就停下"，停车期间画面完全清晰，是最容易重新发现目标的时刻。
#
# 每次持续旋转多久（毫秒）。
#   · 停下来时目标经常已经转过去了 → 加到 600~800
#   · 扫得太粗、看不清细节         → 减到 300~400
SEARCH_SPIN_MS = 500

# 每次转完停车观察多久（毫秒）。
# ⚠ 这是找回来目标的关键窗口，别设太小。
#   · 停下也还是找不到 → 加到 600~800
#   · 觉得搜索太慢     → 减到 250~300
SEARCH_REST_MS = 400

# 多久换一次搜索方向（毫秒），防止一直朝同一边转、或顶着围挡打转。
# ⚠ 这个值必须大于一个完整搜索周期（SEARCH_SPIN_MS + SEARCH_REST_MS = 900），
#   否则永远不会换方向。
#   · 老是撞同一面墙 → 降到 1500
#   · 换方向太频繁   → 提到 3000
SEARCH_SWAP_MS = 2000

# ============================================================================
#  第 8 层：翻身检测 —— 白边位置法
# ============================================================================
# 原理：比赛场地四周用白色挡边围着（只围一半，不是全包）。
#       正立时，大面积白色出现在画面【下半部】；
#       被打翻后镜头朝天，白色挡边跑到画面【上半部】。
#       这是比“上下亮度比”可靠得多的翻车特征——
#       因为只数“真正的白色”，深灰地板、黑色 OOTA、彩色车身都不干扰。
#
# 翻身检测【和有没有目标无关】，每帧都做：
#   车翻了以后画面里本来就不该有目标，等“没目标才检查”会白白多转几圈。

# 是否启用白边位置法。
#   False = 退回旧的亮度判据（太暗/太亮/上下亮度比），不推荐。
#   帧率太低时可以考虑关掉整个翻身功能再观察。
FLIP_BY_WHITE_EDGE = True

# ---- 全黑 / 全白 兜底翻身（解决"镜头一片黑却不动"）----
# 场景：镜头贴到对方身上、被手/障碍物挡住、掉进暗处、或对着强光，
#       画面变成一片黑或一片白。这时候找不到白边，白边法永远不会触发，
#       车就会一直傻站着或原地转，需要动一下才能重新看到东西。
# 做法：当白边不够多（白边法不表态）时，再看一眼全画面平均亮度，
#       太暗或太亮就当作"要翻身"。
#
# 是否启用这条兜底判据。
#   · 全黑时该翻不翻 → 保持 True
#   · 老是莫名其妙翻身，且串口显示"全黑/全白"→ 改成 False
ENABLE_BLACKOUT_FLIP = True

# 平均亮度低于这个值 → 认为黑屏（L 范围 0~100，0 是全黑）
#   · 正常暗处也被判成黑屏 → 降到 6~8
#   · 真黑了却不判          → 提到 15~18
BLACKOUT_L_MEAN = 10

# 平均亮度高于这个值 → 认为过曝白屏（100 是纯白）
#   · 正常白色场地就被判成白屏 → 提到 250（基本关掉）
#   · 强光下不判               → 降到 230
WHITEOUT_L_MEAN = 245

# 两次翻身之间至少间隔多久（毫秒）。防止刚翻完又判定要翻。
#   · 翻一次起来又立刻翻第二次（来回折腾）→ 提到 6000~8000
FLIP_COOLDOWN_MS = 4000

# 连续多少帧都判定"翻了"才真的发 T。
#   · 偶尔误翻 → 提到 6
#   · 翻倒了却不翻 → 降到 2~3
FLIP_CONFIRM_FRAMES = 4

# 发完 T 之后静默多久（毫秒），等 UNO 跑完慢抬慢落的翻身动作。
# UNO 翻身约 12+12 步 × 70ms ≈ 1.7 秒，这里取 2000 留点余量。
FLIP_HOLD_MS = 2000

# 白色挡边的 LAB 阈值：(L最小, L最大, A最小, A最大, B最小, B最大)
#   L：亮度，白布/白板通常很高（70 以上）
#   A/B：纯白的 A、B 都接近 0
# 灯光偏黄 → 放宽 B 的上限（20 → 30）
# 灯光偏冷/偏蓝 → 放宽 A 的下限（-20 → -30）
# 正立时显示“无白边”（白边没被选中）→ 把 L 最小值从 70 降到 60
# 把深灰地板也选进来了 → 把 L 最小值提到 75~80
WHITE_EDGE_LAB = (70, 100, -20, 20, -20, 20)

# 白块至少要有这么多像素才当作“挡边”。
# 作用是滤掉零散反光点。反光多的场地可提到 400~500。
WHITE_MIN_PIXELS = 250

# 上半部白像素占比达到多少就判定“翻了”。
# 正立时白边在下方，上半占比接近 0；
# 翻倒后白边跑到上方，上半占比会很高（70%~100%）。
#   · 没翻车却误判翻了 → 提到 0.70~0.75
#   · 翻倒了却不判       → 降到 0.50~0.55
WHITE_TOP_RATIO = 0.60

# 白像素至少占全画面多少比例，才开始按白边判断。
# 低于这个值说明“根本没看到挡边”（可能是被挡住、或被目标占满画面），
# 这时一律不判翻车 —— 宁可少翻一次，也不要误翻。
#   · 贴脸时误判翻了 → 提到 0.12~0.15
WHITE_DOMINANT_MIN = 0.08

# 上下分界线位置（占画面高度的比例）。0.5 = 正中间。
# 判断某个白块属于上半还是下半，是看它的【中心点】在哪边，
# 而不是按行切分——按行切会把横跨中线的白边劈成两半，永远判不出翻转。
# 相机俯角很平、白边横穿画面中部时，可以调到 0.45 或 0.55 跟着实际画面走。
WHITE_BAND_SPLIT = 0.50

# ---- 旧的亮度判据（只有 FLIP_BY_WHITE_EDGE = False 时才使用）----
BRIGHT_DARK_MEAN = 12         # 全画面平均亮度低于此值 → 太暗
BRIGHT_WHITE_MEAN = 245       # 平均亮度高于此值 → 太白/过曝
BRIGHT_LOW_SAT_STD = 6        # 亮度很高且明暗变化极小 → 一片白
UPSIDE_DOWN_RATIO = 0.78      # 上方比下方亮出这个比例 → 判为颠倒

# ============================================================================
#  第 9 层：摄像头
# ============================================================================
# ⚠ 这几项和 20260813 版保持一致，不要随意加亮度/对比度/饱和度调节。
#   之前 0817 版加过 set_brightness/set_contrast/set_saturation，
#   实测颜色是错的（青绿被洗成灰白），已全部去掉。

# 开机后让摄像头自动校准多久（毫秒），之后锁定曝光/增益/白平衡。
# 校准期间镜头要朝向空场地，不要遮挡、不要让目标贴近。
#   · 每次开机颜色都不太一样 → 提到 5000
CAMERA_SETTLE_MS = 3000

# 是否锁定曝光/增益/白平衡。
# 锁定后颜色稳定，但换了光照环境要重新开机。一般保持 True。
LOCK_CAMERA_SETTINGS = True

# 串口编号（OpenMV 的 UART3，对应 P4/P5 引脚）和波特率。
# ⚠ 波特率必须和 Arduino 端一致（目前都是 19200）。
UART_NUM = 3

# 串口波特率。⚠ 必须与 Arduino 端完全一致！
#
# 为什么是 9600 而不是 19200：
#   Arduino UNO 用 SoftwareSerial（软串口）接收，它靠精确时序采样每一位。
#   19200 波特率下每位只有 52 微秒，很容易被舵机库的定时器中断打断，
#   导致丢字节、数据粘连（现场看到过 "L0,8L00" 这种鬼东西）。
#   降到 9600 后每位 104 微秒，时间裕量翻倍，抗干扰能力明显提升。
#
# 如果哪天改回 19200，Arduino 那边 link.begin() 也必须同步改。
BAUDRATE = 9600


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


# ==================== 固件版本兼容层 ====================
# OpenMV v5.0.0 起，find_blobs() 返回的 blob 变成了 attrtuple，
# 原来的 blob.pixels() / cx() / cy() / w() / h() / density() / rect()
# 这些**方法**全部改成了**属性**（不加括号）。
#   v4.x 及更早： blob.pixels()   ← 方法
#   v5.x 及更新： blob.pixels    ← 属性
# 直接写其中一种，换固件就会报 "'int' object isn't callable" 之类的错。
# 下面这组函数两种固件都能用：先取值，是可调用的就调用，否则直接用。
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


# ---- 绘图函数兼容（OpenMV v5 起坐标必须打包成元组）----
# v4.x 及更早： img.draw_cross(x, y, color=...)
# v5.x 及更新： img.draw_cross((x, y), color=...)
#               （官方 v5.0.0 changelog: image module — signature overhaul，
#                所有 draw_* 的坐标参数改成一个元组）
#
# 做法：程序启动时**只探测一次**，之后每帧只走一个 if 分支。
# 不用“每帧 try/except”是因为异常路径很慢 —— 固件不匹配时每帧都要抛一次
# TypeError，会白吃十几微秒，直接影响帧率。
DRAW_NEEDS_TUPLE = None      # None = 还没探测；True/False = 探测结果


def probe_draw_api(img):
    """探测本机固件的绘图接口：返回 True 表示坐标要打包成元组（v5+）。"""
    try:
        img.draw_cross((1, 1))
        return True
    except TypeError:
        try:
            img.draw_cross(1, 1)
            return False
        except TypeError:
            # 两种都不认（理论上不会发生），按新版处理
            return True


def draw_cross(img, x, y, color=(255, 255, 255)):
    if DRAW_NEEDS_TUPLE:
        img.draw_cross((x, y), color=color)
    else:
        img.draw_cross(x, y, color=color)


# ---- statistics 兼容层（OpenMV v5 把统计字段也改成了属性）----
# 和 blob 是同一个问题：
#   v4.x 及更早： stats.l_mean()    stats.l_stdev()   ← 方法
#   v5.x 及更新： stats.l_mean     stats.l_stdev    ← 属性
# 直接写其中一种，换固件就会报 "'float' object isn't callable"。
# 复用 _blob_field 那套思路：取到值，可调用就调用，否则直接用。
def st_l_mean(stats):
    """取平均亮度（L）。两种固件通用。"""
    v = getattr(stats, "l_mean")
    return v() if callable(v) else v


def st_l_stdev(stats):
    """取亮度标准差（L）。两种固件通用。"""
    v = getattr(stats, "l_stdev")
    return v() if callable(v) else v


def sample_fill(sample, div=16):
    """统计样本点用的平均亮度。

    为降低开销，黑屏判断不需要统计整幅画面：只抓一小块区域
    （默认 16x16 = 256 像素）就够判断"是不是一片黑/一片白"了。
    这比 get_statistics() 全画面统计快得多，在低帧率板子上很明显。

    没有样本点时返回 None（调用方按"不判"处理）。
    """
    if not sample:
        return None
    # 有些固件 get_statistics 返回对象，也可能是直接返回数值，
    # 两种情况都兜住。
    if hasattr(sample, "l_mean"):
        return st_l_mean(sample)
    try:
        return float(sample)
    except Exception:
        return None


# ==================== 翻身检测 ====================
def white_edge_position(img):
    """统计白色挡边像素在画面上/下各多少。

    返回 (白像素总数, 上半部白像素, 下半部白像素)。

    场地四周是白色挡边，正立时它出现在画面下半部；
    车被打翻后镜头朝天，白边就跑到了上半部。
    只数"真正的白色"，深灰地板 / 黑 OOTA / 彩色车身都不参与，
    所以比"比平均亮度"稳得多。
    """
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
        # 用色块中心判断归属，比按行切分更稳（避免跨界色块被劈成两半）
        if bl_cy(b) < split_y:
            top += n
        else:
            bottom += n

    return total, top, bottom


def frame_is_flipped(img):
    """判断车是不是被翻过来了。

    返回 (是否翻了, 说明字符串, 附加信息)。

    两套判据，任意一套成立就认为要翻身：

    【判据 A：白边位置】—— 主力，用来判断"车翻了"
      白边跑到画面上半部 → 翻了。
      要求看到足够多的白边（WHITE_DOMINANT_MIN）才判，
      看不见白边时这一套不表态（返回 False）。

    【判据 B：画面全黑 / 全白】—— 兜底，用来判断"镜头被挡住了"
      镜头贴在对方身上、被挡死、掉进暗区时，画面会变成一片黑。
      这种情况下根本找不到白边，判据 A 永远不会触发，
      但车确实需要动一下（翻身或后退）才能重新看到东西。
      所以这里补一条：平均亮度极低 / 极高时也算"不可用"。

    ⚠ 为什么两套都要：
      只用白边法 → 全黑时不会翻身（本次修复的问题）
      只用亮度法 → 白色围挡、深灰地板容易误判（之前踩过的坑）
      两个一起用，各管各的场景。
    """
    total, top, bottom = white_edge_position(img)
    w = img.width()
    h = img.height()
    area = w * h

    # ---------- 判据 A：白边跑到上半部 ----------
    if total >= area * WHITE_DOMINANT_MIN:
        top_ratio = top / float(total)
        if top_ratio >= WHITE_TOP_RATIO:
            return True, "白边在上方(%.0f%%)" % (top_ratio * 100), (total, top, bottom)
        # 白边够多且在下半部 → 明确是正立的，直接返回"没翻"
        return False, "", (total, top, bottom)

    # ---------- 判据 B：画面全黑 / 全白（找不到白边时才检查）----------
    # 走到这里说明没看到足够的白边，可能是：车翻了、镜头被挡死、
    # 掉进暗区、或者对着过曝的强光。这时候用亮度补判。
    if ENABLE_BLACKOUT_FLIP:
        stats = img.get_statistics()
        mean_l = st_l_mean(stats)

        if mean_l <= BLACKOUT_L_MEAN:
            return True, "全黑(亮度%.0f)" % mean_l, (total, top, bottom)

        if mean_l >= WHITEOUT_L_MEAN:
            return True, "全白(亮度%.0f)" % mean_l, (total, top, bottom)

    return False, "", (total, top, bottom)


def frame_is_unusable(img):
    """旧版兜底判断：太暗 / 太亮 / 上下亮度反差（仅 FLIP_BY_WHITE_EDGE=False 时用）。

    返回 (不可用?, 原因字符串)。
    """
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
# 这三层是“5 层筛选”的后 4 层（第 1 层粗筛在 find_tracked_target 里）。
# 任何一层不过，这个色块就被丢掉，不会被当成目标。

def blob_pass_geometry(blob):
    """第 3、4 层：形状 + 面积检查。

    依次检查：
      1) 像素数 >= BLOB_PIXELS_MIN        —— 太小的是噪点
      2) 填充率 >= BLOB_DENSITY_MIN       —— 实心块才像车，条纹/反光填充率低
      3) 高宽比在 [ASPECT_RATIO_MIN, MAX] —— 排除细长条纹

    想临时关掉形状检查排查问题：把 ENABLE_GEOMETRY_CHECK 改 False。
    """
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
    """第 2 层：核心色确认 —— 区分“绿 / 紫”这类被同一宽窗口圈住的不同颜色。

    做法：在这个色块的矩形范围内，用更窄的 CORE_LAB_THRESHOLD 再找一次。
    找得到 → 这块区域确实含目标本色 → 通过。
    绿色色块用“紫色核心窗口”去找，一个像素都找不到 → 被排除。

    想关掉：ENABLE_CORE_CHECK 改 False（会退回只用粗筛，容易把别的颜色当目标）。
    核心色太严导致真目标被拒：把 CORE_TIGHTEN 从 12 降到 8。
    """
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
    """找出本帧要跟踪的目标。返回 blob 或 None。

    完整筛选流程：
      第 1 层  用 LAB_THRESHOLD 粗筛所有候选色块
      第 2~4 层  形状 / 面积 / 核心色（见上面两个函数）
      第 5 层  时间连续性：
                · 还没锁定目标时 → 选最大的那个色块
                · 已经锁定时     → 选离上一帧 X 最近的那个
                · 但如果最近的那个离上一帧太远（> TARGET_MAX_X_JUMP）
                  就宁可返回 None 等下一帧，避免在画面两端乱跳

    “选离上一帧最近”很关键：不然画面里有几个同色物体时，会一直来回切换。
    """
    blobs = img.find_blobs(
        [LAB_THRESHOLD],
        pixels_threshold=BLOB_PIXELS_MIN,
        merge=BLOB_MERGE,
        margin=BLOB_MARGIN,
    )
    if not blobs:
        return None
    valid = [b for b in blobs if blob_pass_geometry(b) and blob_pass_core_color(img, b)]
    if not valid:
        return None
    if previous_x is None:
        return max(valid, key=lambda b: bl_pixels(b))
    nearest = min(valid, key=lambda b: abs(bl_cx(b) - previous_x))
    if abs(bl_cx(nearest) - previous_x) > TARGET_MAX_X_JUMP:
        return None
    return nearest


def send_cmd(cmd, speed=None):
    """发给单片机的指令。speed=None 时不带速度（用 UNO 端默认值）。

    输出格式：
        send_cmd("A")        →  "A\\n"
        send_cmd("F", 200)   →  "F,200\\n"
    """
    if speed is None:
        uart.write(cmd + "\n")
    else:
        uart.write(cmd + "," + str(speed) + "\n")


def mask_show(img):
    """调参显示：把“程序实际选中的像素”涂成白色显示出来。

    ⚠ 这会【原地修改】img，把彩色图变成黑白二值图。
      所以只能放在“本帧识别已经全部做完、马上要进入下一帧”的位置调用。
      如果提前调用，后续的 find_blobs 就会拿二值图去判断，结果全错。

    为什么需要它：
      阈值编辑器有自己的数值记忆，和脚本里的预设是两套。
      开关调参时打开它，看到的就是程序真正在用的阈值选出来的结果，
      不用去猜编辑器里那些数是不是同步了。

    为什么之前会“一闪一闪”：
      原来这一行写在主循环最末尾。但循环里有好几处 continue
      （攻击保持期、翻身保持期、翻车判定），一旦走到那些分支就会
      跳过这一行 → 那些帧显示彩色，其它帧显示黑白 → 看起来在闪。
      现在改成每个 continue 之前都显式调用一次，保证每帧表现一致。
    """
    if SHOW_MASK:
        img.binary([LAB_THRESHOLD])


# ==================== 主循环 ====================
tracked_x = None
seen_frames = 0
lost_frames = 0
confirmed = False
aligned = False

# 搜索状态机（没目标时原地旋转）
search_dir = "L"
search_phase = "spin"        # spin = 正在转 / rest = 停下观察
search_phase_ms = time.ticks_ms()
search_cycles = 0            # 已完成多少个"转+停"周期
last_swap_ms = time.ticks_ms()

# 方向修正状态机（看到目标但没对准）
# turn : 正在转向（按脉冲时长）
# look : 转完停下复查
turn_state = "idle"          # idle / turn / look
turn_dir = "L"
turn_len = 0
turn_start_ms = 0
turn_look_len = 0

last_send_ms = 0
last_cmd = ""
in_attack = False
attack_start_ms = 0

flip_frames = 0
flip_reason = ""
last_flip_ms = 0
in_flip = False
flip_start_ms = 0

# 攻击确认计数器：连续多少帧满足"已对准+够近"
attack_frames = 0

# 近距盲区：记录"最后一次看到目标"的状态，用来区分"贴脸遮挡"和"真的丢了"
last_seen_area = 0.0         # 最后看到目标时的面积占比
last_seen_aligned = False    # 最后看到时是否在对准死区内
blind_attack_count = 0       # 已连续盲打次数

# 启动时探测一次绘图接口（v4 分开传 / v5 要元组），之后每帧只走 if 分支。
# 注意：探测会抓一帧，但那帧不会被使用，也不影响后面正常运行。
DRAW_NEEDS_TUPLE = probe_draw_api(sensor.snapshot())
print("固件绘图接口: {}".format("v5+（坐标用元组）" if DRAW_NEEDS_TUPLE
                                 else "v4.x（坐标分开传）"))

while True:
    clock.tick()
    img = sensor.snapshot()
    now = time.ticks_ms()

    # --- 攻击保持期：不发指令，让 UNO 把舵机动作跑完 ---
    if in_attack:
        if time.ticks_diff(now, attack_start_ms) < ATTACK_HOLD_MS:
            mask_show(img)      # 调参时也要显示，否则这几帧会闪成彩色
            continue
        in_attack = False
        last_cmd = ""
        last_send_ms = 0

    # --- 翻身执行期：同样停发，等 UNO 跑完 ---
    if in_flip:
        if time.ticks_diff(now, flip_start_ms) < FLIP_HOLD_MS:
            mask_show(img)
            continue
        in_flip = False
        last_cmd = ""
        last_send_ms = 0

    # --- 翻身检测 ---
    # 新旧两种判据都算出来，按 FLIP_BY_WHITE_EDGE 选择用哪个。
    # 注意：翻身检测放在找目标之前、且不看有没有目标 ——
    #       车翻了以后画面里本来就不该有目标，等"没目标才检查"会白白多转几圈。
    unusable = False
    reason = ""
    white_info = (0, 0, 0)

    if FLIP_BY_WHITE_EDGE:
        flipped, why, white_info = frame_is_flipped(img)
        unusable = flipped
        reason = why
    else:
        flipped, why = frame_is_unusable(img)
        unusable = flipped
        reason = why

    blob = find_tracked_target(img, tracked_x)

    if unusable:
        flip_frames += 1
    else:
        flip_frames = 0

    if (unusable and
            flip_frames >= FLIP_CONFIRM_FRAMES and
            time.ticks_diff(now, last_flip_ms) >= FLIP_COOLDOWN_MS):
        # 确认翻了，且过了冷却 → 翻身自救
        send_cmd("T")
        flip_reason = reason
        last_flip_ms = now
        flip_frames = 0
        aligned = False
        tracked_x = None
        in_flip = True
        flip_start_ms = now
        print("判定翻车({}) -> 发送翻身 T".format(reason))
        mask_show(img)
        continue

    if blob:
        seen_frames += 1
        lost_frames = 0
        cx = bl_cx(blob)
        tracked_x = cx
        area_ratio = bl_pixels(blob) / (img.width() * img.height())
        dx = cx - CENTER_X
        blind_attack_count = 0      # 重新看到目标，盲打计数清零

        if seen_frames >= TARGET_CONFIRM_FRAMES:
            confirmed = True

        if aligned:
            if abs(dx) > DEAD_ZONE_EXIT:
                aligned = False
        else:
            if abs(dx) <= DEAD_ZONE:
                aligned = True

        # 记录"最后一次看到目标"的状态，供丢目标时判断是不是贴脸遮挡
        last_seen_area = area_ratio
        last_seen_aligned = aligned

        if not aligned:
            # 没对准时，攻击计数清零（必须先对准才能谈攻击）
            attack_frames = 0
            # ===== 方向修正：慢速 + 短脉冲，转一下 → 停下复查 → 再决定 =====
            if turn_state == "turn":
                # 正在转向，等这段脉冲走完
                if time.ticks_diff(now, turn_start_ms) < turn_len:
                    cmd = turn_dir
                    spd = TURN_SPEED
                else:
                    # 转向时间到 → 进入复查
                    turn_state = "look"
                    turn_start_ms = now
                    turn_look_len = TURN_SETTLE_MS
                    cmd = "S"
                    spd = None
            elif turn_state == "look":
                if time.ticks_diff(now, turn_start_ms) < turn_look_len:
                    cmd = "S"            # 停下让画面稳定再看
                    spd = None
                else:
                    # 复查结束：若仍未对准，按当前偏差重新起一段转向
                    turn_state = "turn"
                    turn_dir = "L" if dx < 0 else "R"
                    pulse = int(abs(dx) * TURN_GAIN)
                    if pulse < TURN_PULSE_MIN_MS:
                        pulse = TURN_PULSE_MIN_MS
                    if pulse > TURN_PULSE_MAX_MS:
                        pulse = TURN_PULSE_MAX_MS
                    turn_len = pulse
                    turn_start_ms = now
                    cmd = turn_dir
                    spd = TURN_SPEED
            else:
                # 刚开始没对准 → 起一段转向
                turn_state = "turn"
                turn_dir = "L" if dx < 0 else "R"
                pulse = int(abs(dx) * TURN_GAIN)
                if pulse < TURN_PULSE_MIN_MS:
                    pulse = TURN_PULSE_MIN_MS
                if pulse > TURN_PULSE_MAX_MS:
                    pulse = TURN_PULSE_MAX_MS
                turn_len = pulse
                turn_start_ms = now
                cmd = turn_dir
                spd = TURN_SPEED
        elif area_ratio >= NEAR_RATIO:
            # 已对准且够近 → 但要连续 N 帧都满足才真的攻击，
            # 避免面积单帧跳变误触发“走着走着抬一下铲”。
            attack_frames += 1
            if attack_frames >= ATTACK_CONFIRM_FRAMES:
                turn_state = "idle"
                cmd = "A"
                spd = None
                attack_frames = 0        # 发完清零，下次重新累计
            else:
                # 还在确认中 → 继续前进，别停着等
                turn_state = "idle"
                cmd = "F"
                spd = SPEED_FWD
        else:
            # 已对准但还远 → 追着目标前进
            attack_frames = 0
            turn_state = "idle"
            cmd = "F"
            spd = SPEED_FWD

        img.draw_rectangle(bl_rect(blob), color=(255, 255, 255))
        draw_cross(img, cx, bl_cy(blob))
    else:
        seen_frames = 0
        if confirmed:
            lost_frames += 1
            if lost_frames >= TARGET_LOST_CONFIRM_FRAMES:
                confirmed = False
                lost_frames = 0
                tracked_x = None
        else:
            tracked_x = None
        aligned = False
        turn_state = "idle"          # 目标丢了，方向修正状态复位
        attack_frames = 0            # 目标丢了，攻击确认计数清零

        # ===== 区分两种情况：贴脸遮挡 vs 真的丢了目标 =====
        # 贴脸：最后看到目标时已经很近（面积大），而且基本在正前方。
        #       这时画面被对方车身占满 / 变暗，识别不到属于正常现象，
        #       目标其实就在正前方，旋转搜索只会把它转丢。
        #       做法：发 A 盲打 —— A 自带“冲上去 + 抬铲 + 后退”，
        #             后退正好把距离重新拉开，下个循环就能重新看到目标。
        near_lost = (last_seen_area >= NEAR_LOST_RATIO and last_seen_aligned)

        if near_lost and blind_attack_count < BLIND_ATTACK_MAX:
            blind_attack_count += 1
            aligned = False
            turn_state = "idle"
            # 贴脸卡住时用"先抬铲、再后退，不往前冲"的脱困指令 E。
            # 为什么不用 A：
            #   A 是"冲上去 → 抬铲 → 落 → 后退"。可此时车已经骑在对方身上，
            #   A 开头那一下前进会把车推得更高更深，反而更卡。
            #   E 跳过前进，直接抬铲（把压在对方车身上的铲子收起来）
            #   → 再后退，这才是从对方车身上退下来的正确顺序。
            cmd = "E"
            spd = None
            print("贴脸卡住(最后面积=%.3f) -> 抬铲后退脱困 %d/%d" % (
                last_seen_area, blind_attack_count, BLIND_ATTACK_MAX))
        else:
            # 真的丢了（或盲打次数用完了）→ 原地旋转搜索
            if near_lost and blind_attack_count >= BLIND_ATTACK_MAX:
                # 盲打没解决，说明对方可能不在正前方了，清掉贴脸记忆
                blind_attack_count = 0
                last_seen_area = 0.0
                last_seen_aligned = False

            # 转一会儿换一个方向，避免一直朝同一边转、或顶着围挡打转。
            if time.ticks_diff(now, last_swap_ms) >= SEARCH_SWAP_MS:
                last_swap_ms = now
                search_dir = "R" if search_dir == "L" else "L"

            # ===== 搜索节奏：转一会儿 → 停下看一会儿 =====
            # 为什么不能一直转：
            #   旋转时画面拖影严重，就算目标在视野里，也可能只闪一两帧就
            #   被判定丢失 → 又接着转 → 越转越找不到，看起来就是"一直旋转"。
            # 做法：
            #   转 SEARCH_SPIN_MS 之后强制停 SEARCH_REST_MS，
            #   停车期间画面清晰，是重新找到目标的最大机会。
            #   搜索周期 = (转 + 停)，每转这么多个周期换一次方向。
            if search_phase == "spin":
                if time.ticks_diff(now, search_phase_ms) >= SEARCH_SPIN_MS:
                    search_phase = "rest"
                    search_phase_ms = now
                    cmd = "S"
                    spd = None
                    search_cycles += 1
                else:
                    cmd = search_dir
                    spd = SEARCH_SPIN_SPEED
            else:  # rest
                if time.ticks_diff(now, search_phase_ms) >= SEARCH_REST_MS:
                    search_phase = "spin"
                    search_phase_ms = now
                    cmd = search_dir
                    spd = SEARCH_SPIN_SPEED
                else:
                    cmd = "S"
                    spd = None

    if cmd != last_cmd or time.ticks_diff(now, last_send_ms) >= SEND_INTERVAL_MS:
        send_cmd(cmd, spd)
        last_send_ms = now
        last_cmd = cmd
        if cmd == "A" or cmd == "E":
            # A（攻击）和 E（脱困）都会让 UNO 阻塞一段时间，
            # 这期间必须停发，否则串口数据堆积、恢复后会集中执行。
            in_attack = True
            attack_start_ms = now

    # 调试输出：带上白边分布，方便现场判断阈值是否合适
    #  白=总数 / 白↑=上半部占比 / 白↓=下半部占比
    if FLIP_BY_WHITE_EDGE and white_info[0] > 0:
        wt, wp, wb = white_info
        white_txt = "白={} 上{:.0f}% 下{:.0f}%".format(
            wt, wp * 100.0 / wt, wb * 100.0 / wt)
    else:
        white_txt = "无白边"

    print("指令={} X={} 面积={} {} 帧率={:.1f}".format(
        cmd if spd is None else "{}{}".format(cmd, spd),
        tracked_x if tracked_x is not None else -1,
        "{:.3f}".format(area_ratio) if blob else "-",
        ("【翻了:" + reason + "】") if unusable else white_txt,
        clock.fps()))

    # 调参显示：把“程序实际选中的像素”涂成白色（正常走完这一帧时调用）。
    # 前面已经用完彩色图做识别和画框，所以放在最后不影响识别结果。
    mask_show(img)
