# v4-line-follower

STM32F103C8T6 两驱（后轮驱动 + 前万向轮）自动循迹小车固件，Keil MDK（ARM Compiler 6）工程，面向"白线循迹 + 九宫格 + M 型 + 冲线"赛题。

本仓库由 `update6612_V4` 重构而来：**控制行为不变，8 种编译配置的 `.hex` 与重构前逐字节一致**（见 `Docs/重构验收记录.md`）。

## 快速开始

```bash
# 1) 编译 8 种配置（L/R 镜像 × 走法 1..4），产物在 firmware/
python build_matrix.py              # 需安装 Keil，默认 D:\MDK-ARM\UV4\UV4.exe，可用环境变量 UV4 覆盖

# 2) 烧录单份 hex（ST-Link / SWD）
python Tools/isp_flash.py -f firmware/L1.hex

# 3) 串口日志（默认 COM7, 115200，可用 -p 指定）
python Tools/serial_log.py -p COM7
```

不开脚本也可直接用 Keil 打开 `Project.uvprojx` 编译下载。默认配置（非镜像、走法①、全程起步）即 `Objects/Project.hex`，与 `firmware/L1.hex` 相同。

## 走法代号

| 代号 | 镜像 | 九宫格走法 | 起点 |
| --- | --- | --- | --- |
| `L1`..`L4` | 否 | ①468 / ②248 / ③138 / ④349 | 全程 |
| `R1`..`R4` | 是 | 同上 | 全程 |

镜像与走法由 `Hardware/RoutePlan.h` 的 `RP_MIRROR_DEFAULT` / `RP_G9_VARIANT` 决定；`build_matrix.py` 编译每个代号时临时改写这两个宏，结束后恢复原文件。也可以运行时用串口命令 `r1..r4` / `l1..l4`、`tg/gq/gh` 切换（停车态发，下次发车生效）。

## 运行方式

1. 上电后串口打印固件版本、当前模式（mirror / way / start）、复位原因、IMU 探测结果。
2. 按 PA0 发车：重新校准陀螺零偏 → 复位里程与各控制模块 → 进入发车直线（压线后开表）或直接开表（`gq/gh`）。
3. 全程由主循环 5 ms 仲裁调度：发车直线 → 保护段直行 → 触发窗口判灯型 → 转弯（预进 + 陀螺闭环 + 刹车 + 精修）→ 下一段；最后一段连续丢线自动停车。
4. 再按 PA0 随时停车。

## 代码结构

```
Start/         启动文件（Keil）
System/        Tick（1ms 节拍、延时）
Library/       STM32F10x 标准外设库
Hardware/
  RobotSpec.h        整车机械/电气/调度参数唯一事实源
  BoardPins.h        引脚重映射开关
  Board.*            时钟、按键、LED、看门狗、复位原因
  Serial.*           USART3 串口收发
  LineSensor.*       8 路巡线扫描
  LineMaskFilter.*   掩码毛刺滤波
  Imu.*              MPU6050 软件 I2C + 航向积分
  Encoder.*          编码器计数
  Odometer.*         里程积分
  Motor.*            TB6612 / TIM1 PWM
  Drive.*            电机输出仲裁与来源标记
  SpeedLoop.*        轮速闭环（10ms，默认旁路逻辑保留）
  RoutePlan.*        路线表、窗口与属性
  PatternTrigger.*   灯型识别、触发确认、发车直线
  TurnCtl.*          预进与转弯状态机
  LineAlign.*        直线循迹 PID、阻尼、楔形修正、进弯限速
  SprintProfile.*    冲刺加速曲线（当前关闭）
  RaceLog.*          周期状态日志与事件
  CmdParser.*        串口命令解析
User/
  main.c             初始化与 5ms 主循环仲裁
  stm32f10x_it.c     中断入口
Legacy/        已停用的历史模块（WheelSpeed，未参与编译）
Tools/         串口日志、烧录、调参、模式切换等 PC 端脚本
firmware/      8 份预编译 hex
Docs/          硬件事实表、命令协议、日志字典、路线对照、踩坑记录、验收记录
Docs/archive/  历史备份与旧文档（不参与构建）
```

## 关键参数（改这里）

| 想改什么 | 改哪里 |
| --- | --- |
| 轮周长 / 每圈计数 / 轮距 / PWM 上限 / 调度周期 | `Hardware/RobotSpec.h` |
| 路线表（段长、转角、保护段、预进、属性） | `Hardware/RoutePlan.c` |
| 保护窗口/九宫格参数、默认镜像与走法 | `Hardware/RoutePlan.h` |
| 直线速度、PID、阻尼、进弯限速、楔形 | `Hardware/LineAlign.h` |
| 预进距离、角速度分段、刹车与精修 | `Hardware/TurnCtl.h` |
| 灯型确认帧数、发车直线参数 | `Hardware/PatternTrigger.h` |
| 速度环增益/上限/前馈 | `Hardware/SpeedLoop.h` |
| 电机 PWM 频率、引脚 | `Hardware/Motor.c` / `Motor.h` |

## 文档

- `Docs/硬件事实表.md`：主控、电机、编码器、传感器、IMU、通信与供电
- `Docs/命令协议.md`：串口命令表（模式、调试、台架、查询）
- `Docs/日志字段字典.md`：周期日志与事件行逐字段说明
- `Docs/路线预进对照表.md`：四套走法段表与预进参数速查
- `Docs/踩坑记录.md`：控制、陀螺、触发、转弯、工具链上的已知坑
- `Docs/重构验收记录.md`：8 份 hex 哈希与分阶段验证结论
- `Docs/legacy/`：重构前的说明文档与历史记录

## 注意

- 行驶中禁止切换模式与进入台架（命令会被拒绝），需先按 PA0 停车。
- 日志字段顺序、命令提示文本属于外部协议，修改前先同步 `Tools/` 下的解析脚本与相关文档。
- `Legacy/WheelSpeed.c` 已从 Keil 工程移除，仅作对照保留，不要加回编译。
