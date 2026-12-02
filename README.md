# BoxBot 自主格斗机器人 · v3 比赛攻击版

中文：这是一个给boxbot自动竞技机器人所编写的代码,由人工编写出第1代代码后由人工迭代多代后再由DeepSeek v4.1flash进行优化。
en:This is code written for a Boxbot autonomous combat robot. The first-generation code was written manually, then manually iterated over multiple generations, and later optimized by DeepSeek v4.1flash.

BY 海豹

---

## 项目结构

```
├── README.md                          # 本文件
├── 识别程序_v3_比赛攻击版_20261201.py   # OpenMV 视觉大脑（烧录到 OpenMV Cam 作为 main.py）
└── ArduinoProgram_v3/                 # Arduino UNO 运动执行（Arduino IDE 打开整个文件夹）
    ├── ArduinoProgram_v3_比赛攻击版.ino
    └── src/RcReceiver/                # 遥控接收库
```

## 版本说明

| 版本 | 说明 |
|------|------|
| 第 1 代 | 人工编写，Mixly 图形化逻辑移植 |
| 第 2 代 | 人工多轮迭代（边界扫描、记忆点、诱骗战术） |
| 第 3 代 | DeepSeek 优化 → 融合重写为本 v3（重构：GLM 5.3 flash）：训练/实战双模式 + 护铲三重门 + 比赛规则适配 |

## 核心特性

### 1. 视觉识别（OpenMV）
- **双阈值识别**：LAB 粗筛 + 核心色收紧，双判据过滤误识别
- **几何约束**：实心度、宽高比限制，挡掉围挡/LED/黑柱/地面杂色
- **真识别证据**：每帧画动态识别框 + 状态文字（检录时框跟着对方车走）
- **颜色预设**：红/橙/黄/绿/青/蓝/紫/粉 + 中间色，现场只改一行 `ACTIVE_COLOR`

### 2. 护铲设计（三重门 + 限速）
- 抬铲必须同时满足：**对准 + 够近 + 横向误差 ≤ 22px**
- 打偏先退半步再对，绝不斜着抬铲
- 连击上限 3 次，超时自动 E 脱困换角度
- Arduino 端冲撞限速（CHARGE_SPEED=205，不满速）
- 纯软件舵机驱动：静止时信号线保持低电平，杜绝舵机自走

### 3. 战术状态机
| 阶段 | 行为 |
|------|------|
| RUSH  | 直冲对准后抬铲突击 |
| ORBIT | G/H 弧线绕侧，把目标放侧前方，够近切入 RUSH |
| BAIT  | 停住→侧闪，诱使对手偏移（实战） |
| V     | 久攻不下/贴边 → 后退重扫，清状态重来 |

### 4. 训练 / 实战双模式
- OpenMV：`RUN_MODE = "TRAIN" / "MATCH"` 一行切换
  - TRAIN：透明围挡+黑柱支架场地——黑柱判边界/判翻车，过滤顶部透视背景，整体降速
  - MATCH：正式白围挡场地——白边判翻车，全速进攻
- Arduino：`TRAIN_MODE` 对应切换，训练=上电即跑，实战=等 A4 遥控启动

### 5. 比赛规则适配（2026 省选拔赛）
- OOTA 读秒保护：对方在边线读秒时自动停车观察，避免判负
- 开局扫场、KO 取向往边线压
- 120 秒比赛节奏：确认帧 2、冷却 350ms，进攻性拉满但护铲

### 6. 安全机制（Arduino 端）
- 失联停车：400ms 无指令自动停
- 遥控急停：A4 无效电平立即停车并清空指令
- 串口严格校验：只认 `S/F/B/L/R/G/H/A/E/V/T`，连续 10 条非法数据判线路故障停车

## 串口协议（9600, 8N1，每行一条 `\n` 结尾）

| 指令 | 含义 |
|------|------|
| `S` | 停止 |
| `F[,速度]` | 前进 |
| `B[,速度]` | 后退 |
| `L[,速度]` | 原地左转 |
| `R[,速度]` | 原地右转 |
| `G[,速度]` | 弧线左前（绕侧） |
| `H[,速度]` | 弧线右前（绕侧） |
| `A` | 突击：冲→抬铲→落铲→后退 |
| `E` | 脱困：抬铲→长后退（不前进） |
| `V` | 后退重扫：短后退→停车 |
| `T` | 翻身：慢抬→慢落 |

## 烧录方法

1. **OpenMV**：OpenMV IDE 打开 `识别程序_v3_比赛攻击版_20261201.py` → 点运行验证 → 工具 → 保存到 OpenMV Cam（作为 main.py）
2. **Arduino**：Arduino IDE 打开 `ArduinoProgram_v3/ArduinoProgram_v3_比赛攻击版.ino` → 选择 UNO → 上传

⚠ 波特率必须两端一致（9600）；改了 Arduino 动作时序后，OpenMV 端 `ATTACK_HOLD_MS` 要同步加大。

## 现场调参速查（详见代码注释头部速查卡）

- 认不到对方 → `CALIBRATE_MASK=True` 看阈值选中像素 → 放宽 A/B ±10 或降 L 下限
- 老把杂物当目标 → 收紧 A/B、升 `BLOB_PIXELS_MIN`
- 不敢出铲 → 降 `ATTACK_CONFIRM_FRAMES` 或放宽 `ATTACK_ALIGN_PX`
- 铲子容易撞 → 收紧 `ATTACK_ALIGN_PX` + 拉长 `ATTACK_COOLDOWN_MS`
- 训练场黑柱认不出 → `PILLAR_LAB` 的 L 上限 35→45

## 硬件接线

| 引脚 | 连接 |
|------|------|
| D2 / D3 | OpenMV TX / RX（软串口 9600） |
| D10 | 舵机信号（独立供电 5~6V/2A，与 UNO 共地） |
| A4 | 遥控启动信号（实战） |
| D5/D4, D6/D7 | 电机 B/C 通道 |
