# V5 设计契约 · 编码器里程闭环（唯一事实源）

> **本文件是 V5 的唯一事实源。** 代码评审、测试断言、文档里的参数值一律以本文件为准。
> 与代码冲突时：**本文件优先**，但必须在交付报告里指出冲突点，不允许悄悄改契约。

- 基线：`STM32F103C8T6_2WD_LineFollower_8CH_v4`（GCC 0 警告，主机端 47 组文件全绿）
- 目标：`STM32F103C8T6_2WD_LineFollower_8CH_v5`
- 场景：两驱 + 前万向轮 + **JGB37-520 编码器电机（6V 300RPM，11 线，1:30）** + 八路循迹
- 接线唯一依据：`Docs/接线表_v5.md`

---

## 0. V5 要解决的问题（一句话）

**V4 用"时间"猜距离，V5 用"里程"量距离。**

V4 直角弯的接近段判据是 `Tick_ElapsedMs(start) < CT_APPROACH_MS`。时间 × 速度 = 距离，
所以电池电压、地面摩擦、轮胎直径任何一个变了，同样 800ms 走出的物理距离就变，转弯落点跟着漂。
现场表现：满电转得正好，掉电就"转得太早、转完只有最外侧探头压线"。

V5 改成 `Odometer_SinceMm() >= CT_APPROACH_MM` —— 判据是物理距离，与速度解耦，标定一次即可。

---

## 1. V5 硬件变更（只有这些）

| 项 | V4 | V5 |
| --- | --- | --- |
| 电机 | TT 马达 1:48 | **JGB37-520 6V 300RPM 1:30（带霍尔编码器）** |
| 右驱动轮 PWM | PB9 | **PB8**（TIM4_CH3） |
| 右驱动轮 IN1/IN2 | PA6 / PA7 | **PA4 / PA5** |
| 左编码器 | — | **PA0 / PA1**（TIM2_CH1/CH2） |
| 右编码器 | — | **PA6 / PA7**（TIM3_CH1/CH2） |
| 微秒时基 | TIM2 | **TIM1**（APB2，给 TIM2 让路） |
| 其余接线 | — | **一根不动** |

**关键约束：编码器供电必须 3.3V。** PA0/PA1/PA6/PA7 是 TC 类型引脚，**不是 5V 容忍**，
灌 5V 会经保护二极管倒灌 VDD，可能永久损坏。

**Motor 层新增 `Motor_ExcludeDirPins(mask)`**：让 Motor 层不去配置/写这四个脚。
若不排除，`Motor_Init()` 会把 PA0~PA7 全设成 Out_PP，直接抢走编码器输入。
`Drive_Init()` 内部在 `Motor_Init()` 之前调用它。

---

## 2. 分层

```
                    User/main.c
                     │ 5ms 周期
                     │ ① Odometer_Update()   ← 每周期唯一入口
                     ▼
          Hardware/LineFollower.c
             │              │
             │              └──► Hardware/CornerTurn.c   （接近段改成里程）
             ▼                        │
          Hardware/Drive.c  ◄─────────┘
             │   （WheelSpeed 可选插在 Drive 之前）
             ▼
          Hardware/Motor.c → TIM4/L298N

          Hardware/Encoder.c  → TIM2/TIM3 硬件正交
          Hardware/Odometer.c → 计数 → 毫米
          Hardware/WheelSpeed.c → 左右轮 PI（默认关）
```

| 层 | 文件 | 职责 | 不做什么 |
| --- | --- | --- | --- |
| 编码器 | `Encoder.c/.h` | TIM2/TIM3 正交计数、增量、健康检查 | 不算距离 |
| 里程 | `Odometer.c/.h` | 计数 → 毫米、标记点、速度 | 不碰电机 |
| 轮速环 | `WheelSpeed.c/.h` | 左右轮 PI（默认关） | 不直接驱动电机 |
| 直角弯 | `CornerTurn.c/.h` | 接近段改里程判定，其余不变 | 不做常规 PID |
| 控制 | `LineFollower.c/.h` | 循迹 PID，逻辑不变 | 不碰引脚 |

**硬约束：`LineFollower.c` 里不允许出现 `Motor_` 前缀调用。**

---

## 3. 接口契约

### 3.1 `Hardware/Encoder.h`

```c
#define ENC_LEFT   0
#define ENC_RIGHT  1
#define ENC_PULSES_PER_MOTOR_REV  11
#define ENC_GEAR_RATIO            30
#define ENC_COUNTS_PER_OUTPUT_REV (11*30*4)   /* = 1320 */

void    Encoder_Init(void);
void    Encoder_Update(void);
int16_t Encoder_GetDelta(uint8_t side);
int32_t Encoder_GetTotal(uint8_t side);
void    Encoder_Reset(void);
uint8_t Encoder_IsHealthy(void);
uint16_t Encoder_GetGlitchCount(void);
```

**语义细则（测试按此断言）**：

| 输入 | 期望 |
| --- | --- |
| 未 `Init` 就 `GetDelta` | 返回 0，不崩 |
| `Encoder_Init()` 后 `GetTotal` | 两路都是 0 |
| 硬件 CNT 从 0 → +100，`Update()` | `GetDelta(LEFT) == 100` |
| 同上，再调一次 `Update()`（CNT 未变） | `GetDelta` 变成 0（增量按次采样） |
| `GetTotal` 连调两次 | 值相同，**不重复累加** |
| `ENC_LEFT_INVERT=1` 时 CNT +100 | `GetDelta(LEFT) == -100` |
| 单周期增量超过物理上限 | 判为毛刺，`GetGlitchCount()++`，该增量**不计入** `GetTotal` |

> **增量语义关键点**：`Encoder_Update()` 是唯一"读硬件并推进状态"的入口。
> `GetDelta` 只读缓存，反复调用结果相同。**绝不能设计成读一次就清零** ——
> 那样 Drive 层和 CornerTurn 各读一次，后者永远读到 0。

> **物理上限怎么定**：满速 300rpm 输出轴 5 转/秒 → 5 × 1320 = 6600 计数/秒。
> 5ms 周期即 33 计数。留 3 倍余量，单周期超过 **200** 判为毛刺。

### 3.2 `Hardware/Odometer.h`

```c
#define ODO_WHEEL_CIRC_UM  204203L   /* pi × 65mm */

void    Odometer_Init(void);
void    Odometer_Update(void);
int32_t Odometer_GetMm(void);
int32_t Odometer_GetCounts(void);
void    Odometer_Mark(void);
int32_t Odometer_SinceMm(void);
int32_t Odometer_SinceCounts(void);
int16_t Odometer_GetSpeedMmS(void);
uint8_t Odometer_IsHealthy(void);
void    Odometer_Reset(void);
```

**换算**：`距离_um = 两轮平均计数 × ODO_WHEEL_CIRC_UM / ENC_COUNTS_PER_OUTPUT_REV`
1 计数 ≈ 154.7µm ≈ 0.155mm。

**为什么用微米不用毫米**：1 计数只有 0.155mm，用 mm 整数会截断成 0 ——
低速爬行（接近段就是低速）每周期可能只走 1~2 个计数，截断会让里程永不增长，
接近段永远走不完，车顶着墙一直推。

**为什么两轮平均**：过弯时内外轮距离不同（差速），单轮会系统性偏差。
原地转向时左右轮一正一反，平均恰为 0 —— 原地转不产生位移，**这是正确的**；
"转了多少度"由 Imu 的 yaw 负责，与本层职责不重叠。

| 输入 | 期望 |
| --- | --- |
| `Init` 后 `GetMm` | 0 |
| 两轮各 +1320 计数 | `GetMm ≈ 204`（一圈周长） |
| `Mark()` 后走 100 计数 | `SinceMm` 对应 100 计数的毫米数 |
| 左 +100 / 右 -100（原地转） | 里程不变 |
| `Odometer_IsHealthy()` 且编码器毛刺 | 返回 0 |

#### 3.2.1 `Odometer_NotifyCommanded()` —— 跨层缺陷修复（2026-11-04）

```c
void Odometer_NotifyCommanded(int16_t leftSpeed, int16_t rightSpeed);
```

`main.c` 每周期在 `Odometer_Update()` **之前**调用，传入 Drive 层实际写下的左右速度。

**这修的是一个实测出来的致命缺陷**，必须记录在案：

1. APPROACH 开局先制动，最长 `CT_BRAKE_TIMEOUT_MS = 300ms`，期间计数完全不变（正确行为）。
2. Odometer 停滞判据 `ODO_STALL_PERIODS = 40`（200ms 无计数 → 不健康）。
3. 300ms > 200ms → 制动一结束 `IsHealthy()==0` → CornerTurn 判降级 → 本轮锁死走时间控制。

**结果：每一轮直角弯都走时间控制，V5 的里程判据在实车上从未生效过。** 陀螺离线走满 300ms 超时，100% 复现。

**根因**：Odometer 无法区分"我们命令它停着"（正常）与"命令它走它不走"（故障）。
唯一区别是"有没有命令它动"，而这个信息只有调用方知道。

**修法**：停滞计数**只在 `s_commandedMoving != 0` 时累积**；命令速度全 0 时清零停滞计数。

**向后兼容**：若从未调用本函数（老代码、单测），退回旧判据（视为"命令在动"），行为不变。
用 `s_hasCommand` 标志位实现。

| 输入 | 期望 |
| --- | --- |
| `NotifyCommanded(0,0)` + 100 周期无计数 | `IsHealthy()` 仍为 1 |
| `NotifyCommanded(60,60)` + 41 周期无计数 | `IsHealthy()` 变 0 |
| 判不健康后 `NotifyCommanded(0,0)` | `IsHealthy()` 恢复 1，停滞计数清零 |
| 从未调用 `NotifyCommanded` | 旧行为完全不变 |

### 3.3 `Hardware/WheelSpeed.h`

```c
#define WS_ENABLE_DEFAULT  0     /* 默认关闭 */

void    WheelSpeed_Init(void);
void    WheelSpeed_SetEnabled(uint8_t en);
uint8_t WheelSpeed_GetEnabled(void);
void    WheelSpeed_Update(int16_t tgtL, int16_t tgtR, int16_t *outL, int16_t *outR);
int16_t WheelSpeed_GetTargetMmS(uint8_t side);
int16_t WheelSpeed_GetActualMmS(uint8_t side);
int16_t WheelSpeed_GetOutput(uint8_t side);
void    WheelSpeed_Reset(void);
```

| 输入 | 期望 |
| --- | --- |
| 关闭时 `Update(60, 60, &l, &r)` | `l==60 && r==60`（严格透传） |
| 开启且实测低于目标 | 输出 > 输入（加速补） |
| 开启且实测高于目标 | 输出 < 输入 |
| 输出始终 | 在 `[-100, +100]` 内 |
| 积分限幅 | 不超 `WS_I_LIMIT` |

#### 3.3.1 接入点：`Drive_SetWheel()` 内部（2026-11-04 补）

`WheelSpeed_Update()` 挂在 `Drive_SetWheel()` 的**入口**，不是接在 `LineFollower` 的 `Drive_Arc` 调用处。

**为什么必须挂在这里**：`Drive_SetWheel()` 是**所有**电机输出的唯一汇聚点 ——
常规循迹走 `Drive_Arc()`，原地转向走 `Drive_Pivot()`，虚线/环岛/找线/直角弯爬行各自直接调它。
若插在 `LineFollower` 的 `Drive_Arc` 调用处，原地转向、找线、爬行段会全部绕过速度环，
表现是"直道很稳，一过弯就抖"，且改一处漏三处。挂在汇聚点：一处覆盖全部路径。

**关闭时严格透传**是硬要求：V4 的 `LF_KP/LF_KD` 在"占空比直驱"上调出，速度环会改变等效增益，
默认关 = 行为与 V4 逐字节一致。

**调用顺序（稳态 5ms 控制环内）**：`Odometer_NotifyCommanded → Odometer_Update →
LineFollower_Update → (Drive_SetWheel → WheelSpeed_Update)`，因此速度环拿到的永远是**本周期**
增量，不滞后。**初始化阶段不在此列**：`Drive_Init()` 走 `Drive_Stop()` → `Motor_StopAll()`，
不经过 `Drive_SetWheel()`，所以 `WheelSpeed_Update()` 在 init 阶段不会被调用；
即使将来某条 init 路径误调，关闭时严格透传也不会出事，开启时 `WheelSpeed_Update` 的
`dtMs == 0` 守卫（`s_hasLastMs` 未置位时 dt 记 0，速度估计保持初值）也不会除零。

**测试影响**：任何链接真 `Drive.c` 的测试都必须提供 `WheelSpeed_Update()`。
四个测试（drive / cornerturn / cornerturn_approach / integration）统一 `#include
"wheel_speed_test_stub.h"`（严格透传桩），把"速度环不介入"这个前提钉死 ——
不能依赖 `WS_ENABLE_DEFAULT` 的当前值，那种隐式依赖会让改默认值时一批无关测试莫名变红。

### 3.4 `Hardware/CornerTurn.h`（V5 只改接近段）

原有全部接口**保持不变**，`CornerTurn_Update(mask, error, yawX10)` 签名不动。

新增：

```c
int32_t CornerTurn_GetApproachMm(void);        /* 已走毫米, 非 APPROACH 返回 0 */
int32_t CornerTurn_GetApproachTargetMm(void);  /* = CT_APPROACH_MM */
uint8_t CornerTurn_GetApproachDegraded(void);  /* 0=里程 1=时间降级 */
```

**APPROACH 状态的新判据（取代 V4 的纯时间）**：

```
进入 APPROACH 时: Odometer_Mark()                     ← 立即锁定起点
每周期:
  if (Odometer_IsHealthy()) {
      走完 = (Odometer_SinceMm() >= CT_APPROACH_MM)    ← 里程判据
  } else {
      走完 = (Tick_ElapsedMs(s_approachStartMs) >= CT_APPROACH_MS)  ← 时间降级
  }
  走完且制动结束 -> 进 PIVOT
```

**必须做到的边界条件**：

- `CT_APPROACH_MM == 0` 时等价于"立刻进 PIVOT"，行为与旧版 `CT_APPROACH_MS=0` 一致。
- **降级是"本轮锁死"的**：一次接近段内一旦因 `Odometer_IsHealthy()==0` 切到时间控制，
  同一次接近段内不再切回里程 —— 否则里程基准在半途变化，落点会跳。
  用 `s_approachDegraded` 记忆位锁死。
- `Odometer_Mark()` 必须在**进入 APPROACH 那一帧**调用，与 `s_approachStartMs` 同时。
- 制动段（`CT_BRAKE_MS`）不计入接近段里程：两条结束路径都要重新 `Odometer_Mark()`，
  保证 `GetApproachMm()` 只反映**纯前进距离**。
- `CornerTurn_Reset()` 也必须清 `s_approachDegraded` 与标记点。

**接近段健康判据的第二道防线：`CT_APPROACH_HEALTH_GRACE`（20 帧 = 100ms）**

制动结束那一帧起，宽限期内**不读** `Odometer_IsHealthy()`，一律按"里程可用"处理：
```c
if (!s_approachDegraded) {
    if (s_graceFrames > 0U) {
        s_graceFrames--;              /* 宽限期内: 不判健康, 仍走里程 */
    } else if (Odometer_IsHealthy() == 0U) {
        s_approachDegraded = 1;
    }
}
```
宽限计数在制动结束那一帧重置（与 `Odometer_Mark()` 同帧）。设 0 可关闭（A/B 对比用）。

> 这是 Odometer 侧根修之外的**防御性保险**。根因已由 `Odometer_NotifyCommanded()` 修掉，
> 宽限挡的是"将来出现别的命令与物理不一致的静止场景"。

### 3.5 串口状态行（V5 新增 4 个字段）

```
S1-S8=00110000 err=-150 steer=-120 base=53 road=PIVOT per=PIVOT ct=PIVOT yaw=-1234 imu=OK@0x68 enc=12,-11 dist=1052 ap=48/105 apd=0 state=RUN
```

| 字段 | 来源 | 取值域 |
| --- | --- | --- |
| `enc=` | `Encoder_GetDelta(LEFT)`,`(RIGHT)` | 本周期增量计数，如 `12,-11` |
| `dist=` | `Odometer_GetMm()` | 累计毫米 |
| `ap=` | `CornerTurn_GetApproachMm()/GetApproachTargetMm()` | `48/105` |
| `apd=` | `CornerTurn_GetApproachDegraded()` | `0` 里程 / `1` 时间降级 |

> `enc=` 是排查编码器的第一手证据：手转轮子它必须动，前进时两轮**同号**。
> `apd=1` 说明编码器不可信，已退回 V4 行为 —— 看到就先查接线。

---

## 4. 参数表

| 宏 | 值 | 来源 | TBD |
| --- | --- | --- | --- |
| `ENC_PULSES_PER_MOTOR_REV` | 11 | JGB37-520 出厂 | — |
| `ENC_GEAR_RATIO` | 30 | 用户确认 | — |
| `ODO_WHEEL_CIRC_UM` | 204203 | pi×65mm 名义值 | **TBD-20** |
| `CT_APPROACH_MM` | 105 | V4 800ms@60速 等效 | **TBD-22** |
| `CT_APPROACH_MS` | 800 | V4 原值（仅降级用） | — |
| `WS_ENABLE_DEFAULT` | 0 | 默认关 | — |
| `WS_KP` / `WS_KI` | 0.35 / 0.08 | 工程起点 | **TBD-21** |
| `WS_SPEED_PER_UNIT` | 700 | 6V300rpm 带载估 | **TBD-21** |
| `DRV_DEADBAND` | 10 | 沿用 V4 | **TBD-01** |

---

## 5. 验收标准（DoD）

| # | 项 | 判据 |
| --- | --- | --- |
| 1 | GCC 交叉编译 | `python GCC/build.py` → **0 error 0 warning** |
| 2 | Keil 构建 | `UV4.exe -b Project.uvprojx` → **0 Error 0 Warning** |
| 3 | 主机端单测 | WSL `python3 Tests/run_tests.py` → 全部通过，**断言数 ≥ 原有 + 新增**，0 FAIL |
| 4 | 新增覆盖 | Encoder / Odometer / WheelSpeed 语义表逐条断言；CornerTurn 里程判据 + 降级 + 锁死 |
| 5 | 离线降级 | 编码器不可信 → 接近段走时间；行为退回 V4 |
| 6 | 可回退 | `-DWS_ENABLE_DEFAULT=0` 全绿；`-DCT_APPROACH_MM=0` 等价旧行为 |
| 7 | 文档 | `README.md` 改 V5；`Docs/参数待测清单_TBD.md` 补 TBD-20/21/22 |
| 8 | 诚实记录 | 交付报告单列"未被测试覆盖的盲区"，不许把"应该没问题"写成"已验证" |
| **9** | **跨层端到端回归** | **`e2e_odo_corner`：真 CornerTurn+Drive+Motor+Odometer+Encoder 五模块联跑，制动 80/200/300ms、陀螺在线/离线、低速 150mm/s 全部 `apd=0` 且里程 105mm；跑到一半真掉线必须 `apd=1`** |

### 6.1 门禁实测结果（V5 交付时）

| 项 | 结果 |
| --- | --- |
| GCC | 0 error 0 warning，text 20744 / data 36 / bss 3044 |
| Keil V6.24 | 0 Error 0 Warning，Code=29896 RO=1164 RW=36 ZI=2524 |
| 主机端测试 | **15 个目标 / 1266 条断言 / 0 失败** |
| 编译配置矩阵 | 回退V4(MM=0,MS=0) / 速度环开启 / 关闭直角弯层 / 编码器反向 —— 四种均 0 warning |

> **第 9 条为什么必须单列**：`test_cornerturn_approach` 用桩 Odometer、`test_odometer`
> 用桩 CornerTurn —— 两条路径**从未在真实现上交叉跑过**。而"制动 300ms 静止 →
> Odometer 判不健康 → 接近段锁死降级"这个致命缺陷，恰恰只在交叉处才现形。
> 交付前用真五模块联跑才发现：修复前 C 场景（制动 300ms）`apd=1`、里程冲到 297mm；
> 修复后 `apd=0`、里程精确 105mm。**单测全绿不等于系统正确。**

---

## 6. 文件所有权（并行不冲突的硬边界）

| 文件 | 所有者 | 其他人 |
| --- | --- | --- |
| **所有 `Hardware/*.h`** | **Lead** | 只读，要改就报告 |
| `System/Tick.c`、`Hardware/Motor.c/.h` | **Lead（已完成）** | 只读 |
| `Hardware/Encoder.c`、`Odometer.c`、`WheelSpeed.c` | impl-encoder | 只读 |
| `Tests/host/test_encoder.c`、`test_odometer.c`、`test_wheelspeed.c` | impl-encoder | 只读 |
| `Hardware/CornerTurn.c` | impl-motion | 只读 |
| `Tests/host/test_cornerturn.c`、`test_cornerturn_approach.c` | impl-motion | 只读 |
| `Hardware/LineFollower.c`、`User/main.c` | impl-control | 只读 |
| `Tests/host/test_integration.c`、`test_drive.c`、`test_linefollower.c` | impl-control | 只读 |
| `README.md`、`Docs/*.md` | doc-author | 只读 |
| `Project.uvprojx`、`Tests/run_tests.py`、`GCC/build.py` | **Lead** | 只读 |

**任何人不得修改** `Hardware/LineSensor.c`、`Hardware/Imu.c`、`Hardware/Board.c`、
`System/*`（Tick.c 除外）、`Start/*`、`Library/*`。
