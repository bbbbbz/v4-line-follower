#!/usr/bin/env python3
"""主机端单元测试一键运行脚本。

用法:
    python Tests/run_tests.py

依赖一个能在 PC 上编译 C 的编译器。优先级:
   1. zig (zig cc), 可用环境变量 ZIG 指定路径;
   2. gcc (MinGW / MSYS2 / Linux);
   3. clang。

Windows 上如果没装上面任何一个, 可以直接在 WSL 里跑 (WSL 自带 gcc):
    wsl -e bash -lc 'cd /mnt/d/codex/寻迹小车/STM32F103C8T6_4WD_LineFollower_8CH_v3 && python3 Tests/run_tests.py'

测试会链接工程里**真实的** Hardware/*.c, 只把 MCU 寄存器操作替换成桩,
因此验证的是固件的实际行为, 而不是另写一份逻辑。
编译时带 -Wall -Wextra, 因此测试代码本身也必须零警告。
"""
import os
import shutil
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "Tests", "host", "out")

# (测试源文件, 需要链接的固件源文件, 可执行文件名)
TESTS = [
    ("test_linesensor.c",   ["Hardware/LineSensor.c"],                            "test_linesensor"),
    # V4: 控制层不再直接调 Motor, 而是调 Drive_Arc / CornerTurn_Update,
    # 这两个在测试文件里以桩形式提供, 因此这里仍只链接 LineFollower + LineSensor。
    ("test_linefollower.c", ["Hardware/LineFollower.c", "Hardware/LineSensor.c"], "test_linefollower"),
    ("test_motor.c",        ["Hardware/Motor.c"],                                 "test_motor"),
    # 2026-11-09: 用 -DMOTOR_RIGHT_TRIM=1000 显式启用配平路径但不配平,
    # 验证"启用时左右仍对称"; 固件默认注释该宏(未启用)由其他测试覆盖。
    ("test_motor_trim.c",   ["Hardware/Motor.c"],                                 "test_motor_trim"),
    ("test_board.c",        ["Hardware/Board.c"],                                 "test_board"),
    # IMU 用 -DIMU_HOST_TEST 编译: 协议层由测试里的"模拟寄存器堆"替代,
    # 器件层(地址探测/配置/积分/离线降级)仍是真实代码。
    ("test_imu.c",          ["Hardware/Imu.c"],                                   "test_imu"),
    # V4 新增两层:
    #   Drive      —— 死区补偿/限幅/原地转向符号, 链接真实 Motor.c
    #   CornerTurn —— 触发/角度闭环/超时/降级, 链接真实 LineSensor.c
    ("test_drive.c",        ["Hardware/Drive.c", "Hardware/Motor.c"],             "test_drive"),
    # CornerTurn 旧断言全部按"触发帧立刻在 PIVOT 转"写。
    # 该文件用 -DCT_APPROACH_MS=0 编译（见 EXTRA_DEFS），把状态机钉回旧行为，
    # 断言保持原强度；接近段由 test_cornerturn_approach.c 单独覆盖。
    # 2026-11-08: CornerTurn(v6) 依赖 Odometer/WheelSpeed(纯软件, PC 可编)与
    # Encoder 符号(用桩, 真实 Encoder.c 要 TIM 寄存器)。
    # 注意不能链真实 LineSensor.c —— v4p5 移植来的测试文件自带传感器桩,
    # 会产生 duplicate symbol。
    ("test_cornerturn.c",   ["Hardware/CornerTurn.c", "Hardware/Drive.c",
                             "Hardware/Motor.c", "Hardware/Odometer.c",
                             "Hardware/WheelSpeed.c", "Tests/host/encoder_stub.c"], "test_cornerturn"),
    ("test_cornerturn_approach.c", ["Hardware/CornerTurn.c", "Hardware/Drive.c",
                             "Hardware/Motor.c"],                                 "test_cornerturn_approach"),
    # ---- V5 三层: 编码器 / 里程 / 轮速环 ----
    # Encoder 与 Odometer 的底层硬件访问统一走 -DENC_HOST_TEST:
    # Odometer.c 自己不直接碰 TIM, 复用 Encoder 的桩, 因此只需这一个宏。
    ("test_encoder.c",    ["Hardware/Encoder.c"],                                 "test_encoder"),
    ("test_odometer.c",   ["Hardware/Odometer.c", "Hardware/Encoder.c"],           "test_odometer"),
    ("test_wheelspeed.c", ["Hardware/WheelSpeed.c", "Hardware/Odometer.c",
                           "Hardware/Encoder.c"],                                 "test_wheelspeed"),
    # 2026-11-11: 单轮里程兜底。右编码器通道(TIM3/PA6/PA7)硬件故障时,
    # 用单路 x2 顶替前方位移, 保证 55 行路线表的毫米判据仍然成立。
    # 必须单独编一份 -DODO_SINGLE_WHEEL_FALLBACK=1(默认 0, 老行为不变)。
    ("test_odometer_single.c", ["Hardware/Odometer.c", "Hardware/Encoder.c"],    "test_odometer_single"),
    # 同名源码、换宏再跑一遍的加固配置(共用同一份 .c, 验证编译开关两侧都成立):
    #   test_encoder_invert  —— 接线方向修正(ENC_*_INVERT=1)后符号确实取反
    #   test_wheelspeed_on   —— 速度环默认开启时的透传/修正两条路径
    # 注意 test_odometer 刻意**不**跑 INVERT 配置: INVERT 的语义是修正接线方向,
    # 里程符号会随计数一起翻, 那是正确行为; 硬跑会产生一批"固件正确但断言错"
    # 的假警报, 反而掩盖真问题。
    ("test_encoder_remap.c", ["Hardware/Encoder.c"],                              "test_encoder_remap"),
    ("test_encoder.c",    ["Hardware/Encoder.c"],                                 "test_encoder_invert"),
    ("test_wheelspeed.c", ["Hardware/WheelSpeed.c", "Hardware/Odometer.c",
                           "Hardware/Encoder.c"],                                 "test_wheelspeed_on"),
    # ---- V5 端到端联调: 跨层缺陷回归 ----
    # 这个文件回答一个单测**结构上答不了**的问题:
    #   test_cornerturn_approach 用桩 Odometer, test_odometer 用桩 CornerTurn,
    #   两条路径从来没在真实现上交叉跑过。而"制动 300ms 静止 -> Odometer 判
    #   不健康 -> 接近段锁死降级"这个致命缺陷, 恰恰只在交叉处才现形。
    # 链接的是真 CornerTurn + Drive + Motor + Odometer + Encoder 五个模块,
    # 只桩掉硬件层(TIM/GPIO/Imu/Tick)。断言:
    #   A~D/F 制动 80/200/300ms、陀螺在线/离线、低速 -> apd 必须为 0 且里程 105mm
    #   E     跑到一半真掉线                                    -> apd 必须为 1
    # 注意它需要 -DENC_HOST_TEST(和编码器单测同一个宏)。
    ("e2e_odo_corner.c",  ["Hardware/CornerTurn.c", "Hardware/Drive.c",
                           "Hardware/Motor.c", "Hardware/Odometer.c",
                           "Hardware/Encoder.c"],                                 "e2e_odo_corner"),
    # 集成测试: 五个真实模块一起链接运行。单测各自带桩, 从未验证过
    # "真 Imu.c + 真 LineFollower.c + 真 CornerTurn.c 能不能一起编、一起跑"。
    #
    # V5 注意: CornerTurn.c 现在会调 Odometer_Mark/SinceMm/IsHealthy,
    # 而 test_integration.c 自带这三个的可控桩(它要精确摆布"里程走到哪"),
    # 因此**不能**再链接真 Odometer.c —— 会重复定义。这是刻意的选择,
    # 不是遗漏: 集成测试关心的是"层间调用协议", 里程算术本身由
    # test_odometer 的 96 条断言覆盖。
    ("test_integration.c",  ["Hardware/LineFollower.c", "Hardware/LineSensor.c",
                             "Hardware/Imu.c", "Hardware/CornerTurn.c",
                             "Hardware/Drive.c", "Hardware/Motor.c"],               "test_integration"),
    # 路线表自检: g_route[] 是纯数据, RouteTable.c 只依赖 RouteTable.h,
    # 所以这个套件不需要任何硬件桩。它把表逐行重放一遍, 验证:
    #   位移矢量和回到起点、每段方向与上一段转向推出的朝向一致、seq 连续、
    #   环岛入口/出口角各一个、STOP 唯一且在最后、GO_STRAIGHT 窗口小于下段 leadMm。
    #
    # 为什么值得: 这表 44 行 27 米 20 多个转向, 抄错一个数字, 车上的表现是
    # "某个分叉口拐错然后一路偏出去", 盯着串口无法定位到行; 重放是确定性的。
    # 断言全部从表本身派生(距离/方向/转向), 改表后测试自动变成新表的自检。
    ("test_route.c",        ["Hardware/RouteTable.c"],                            "test_route"),
    # 2026-11-10: 分叉执行器闭环仿真。
    # test_route 只验"表算得对不对"(位移闭合/转向相加), 验不了"执行器把表执行成什么"。
    # 用户对环岛的要求是"确定的程序逻辑, 不要循迹", 这两条只有执行器这一层能验:
    #   1) ACT_MOVE 是否真的不看传感器(环岛旁边有平行的橙色竖线)
    #   2) ACT_TURN_BLIND 是否真的关掉了 S4+S5 传感器止停(60° 拐角必然扫过中线)
    # 仿真模型故意简化(无惯性/无打滑), 只用于验证状态机与参数恒等式。
    ("test_forkexec.c",     ["Hardware/ForkExecutor.c", "Hardware/RouteTable.c"], "test_forkexec"),
    # 2026-11-11: "只认两灯"纠偏闸门(LF_TWO_LAMP_GATE)。
    # 为什么要独立套件: test_linefollower.c 的 225 条断言钉在"每帧跑满 PID"
    # 的旧行为上, 必须用 -DLF_TWO_LAMP_GATE=0 编译(见 EXTRA_DEFS)。闸门的
    # 断言若也放进去, 就会在闸门关闭的配置下全部失效 —— 测了等于没测。
    # 本套件反过来用 LF_TWO_LAMP_GATE=1(默认值)编译, 验闸门自己。
    ("test_gate.c",         ["Hardware/LineFollower.c", "Hardware/LineSensor.c"], "test_gate"),
]

# 每个测试额外的编译宏 (key = 上面的测试名)
EXTRA_DEFS = {
    # 2026-11-09: 实车默认带右轮静态配平(1331)。凡断言"左右占空比相同"
    # 的单测必须把配平关掉, 否则会因正确的新行为而误报。
    "test_motor":       ["-DMOTOR_RIGHT_TRIM=1000"],
    "test_drive":       ["-DMOTOR_RIGHT_TRIM=1000"],
    "test_imu":         ["-DIMU_HOST_TEST"],
    "test_integration": ["-DCT_USE_ENC_ANGLE=0", "-DMOTOR_RIGHT_TRIM=1000", "-DIMU_HOST_TEST",
                         # 2026-11-10: v6 三层默认打开, 但这两个套件只链接了
                         # LineFollower/Imu/CornerTurn/Drive/Motor, 没有三层
                         # 的 .c, 也没有它们依赖的 Odometer 真实现。它们的断言
                         # 全部是"普通循迹链"(PID / 直角弯 / 环岛 / 虚线桥接),
                         # 三层在场与否不影响结论 —— 因此这里显式关掉, 而不是
                         # 削弱断言。三层的独立套件见 test_forkexec/test_tasklayer。
                         "-DLF_V6_TASKLAYER=0",
                         # 2026-11-11: 同上,"只认两灯"闸门也不在本套件验证。
                         "-DLF_TWO_LAMP_GATE=0",
                         # 2026-11-12 (v6.1): 同上, 本套件有一条断言
                         # "离线时全白 -> 进 SEARCHING", 守的是 v4p5 的
                         # 丢线搜索契约; v6.1 接管模式下不再原地找线,
                         # 因此这里把新分支关掉。
                         "-DLF_RT_LOST_BLIND=0"],
    # CornerTurn 旧断言的语义前提是"触发帧立刻进 PIVOT 并全力转"。
    # V5: 接近段终点由里程(CT_APPROACH_MM)决定, 所以要让旧断言继续钉回
    # 旧行为, 必须**同时**把 MM 与 MS 两个入口都关掉 —— 只关 MS 的话,
    # 里程判据仍在生效, 状态机会提前进 PIVOT, 旧断言的时序假设被悄悄破坏。
    # ---- test_linefollower: **故意不加任何宏** ----
    # 它要验的就是固件默认配置。2026-11-09 方向 B: 虚线桥接窗口默认
    # LF_DASH_BRIDGE_MM = CT_APPROACH_MM = 35mm, 断言全部由这两个宏在
    # 运行时派生(LF_DASH_BRIDGE_MM/2、+1 等), 所以这里覆盖任何一个数都会
    # 让断言偏离实车行为。它自己的 Odometer 桩在 test_linefollower.c 里
    # (该套件不链接 Odometer.c)。
    # 2026-11-10: 唯一新增的是 -DLF_V6_TASKLAYER=0 —— 理由同 test_integration,
    # 该套件没有链接三层实现, 断言也不涉及三层。
    # 2026-11-11: 追加 -DLF_TWO_LAMP_GATE=0 —— 该套件的 225 条断言全部钉
    # 在"每帧都跑满 PID"的 v4p5 行为上(它会喂 1 灯/3 灯/全黑等形态并断言
    # 当时的 steer)。"只认两灯"闸门会把那些帧改成盲走, 49 条断言随之失败。
    # 闸门自己的行为由 test_gate.c 专门覆盖, 不能用削弱断言的方式妥协。
    # 2026-11-12 (v6.1): 追加 -DLF_RT_LOST_BLIND=0 —— 本套件的用例 7/8/9/10
    # 守的是 v4p5 契约"丢线 -> SEARCHING -> 原地转找线 -> 超时停车"。
    # v6.1 起默认在接管模式(RT_DRIVE_MODE=1)改为"丢线按陀螺保向直走,
    # 不再原地转"(理由见 LineFollower.h 的 LF_RT_LOST_BLIND), 那 4 个用例
    # 的前提不再成立。与上面 LF_TWO_LAMP_GATE=0 是同一个处理原则: 旧套件
    # 钉回旧行为, 新行为由独立的套件覆盖, 而不是把断言改弱。
    "test_linefollower":        ["-DLF_V6_TASKLAYER=0", "-DLF_TWO_LAMP_GATE=0",
                                 "-DLF_RT_LOST_BLIND=0"],
    # 2026-11-11: 闸门自己的套件。闸门的编译条件是
    #   #if (LF_TWO_LAMP_GATE != 0) && (RT_DRIVE_MODE != 0)
    # 与 LF_V6_TASKLAYER 无关, 所以关掉 TASKLAYER 能省掉
    # ComponentEvent / TaskLayer / ForkExecutor 十几个桩, 又不动被测逻辑。
    # RT_DRIVE_MODE 保持 RouteTable.h 的默认 1(闸门只在接管模式存在)。
    #
    # 2026-11-12 (v6.1): 追加 -DLF_GATE_LAMP_MIN=2 —— 本套件全部断言钉在
    # "恰好 2 灯才放行、1 灯必须盲走"上(用例 2 的 {0x08,"1 灯 S4"},
    # {0x20,"1 灯 S6"} 等)。v6.1 把闸门放宽到 1~2 灯后这些帧会改为放行
    # PID, 用例全红。把 MIN 钉回 2 就完整恢复 v6 判据, 一条断言都不用改。
    #
    # ⚠️ 待办: 1~2 灯的新判据目前**没有 host 用例覆盖**。补的时候应新建
    # 一个套件(例如 test_gate_wide.c, 用默认 MIN=1 编译), 不要在这个文件
    # 里改断言 —— 那会让 v6 判据失去回归保护。
    "test_gate":                ["-DLF_V6_TASKLAYER=0", "-DLF_GATE_LAMP_MIN=2"],
    "test_cornerturn":          ["-DCT_USE_ENC_ANGLE=0", "-DCT_APPROACH_MS=0", "-DCT_APPROACH_MM=0",
                                 "-DCT_APPROACH_HEALTH_GRACE=0"],
    # 2026-11-09: 该文件用 48/40mm 等具体数值断言"里程推进机制", 与实车
    # CT_APPROACH_MM 取值无关。钉成 105 让那些数值继续成立; 实车的 35mm
    # 由固件默认值与 e2e 测试体现。
    "test_cornerturn_approach": ["-DCT_USE_ENC_ANGLE=0", "-DCT_APPROACH_MS=200",
                                 "-DCT_APPROACH_MM=105"],
        "test_encoder":   ["-DENC_HOST_TEST", "-DENC_GEAR_RATIO=30",
                          "-DENC_GLITCH_COUNTS=200", "-DENC_RIGHT_INVERT=0",
                          # 断言写的是"PA0|PA1|PA6|PA7", 即默认映射;
                          # 重映射路径由 test_encoder_remap 单独覆盖。
                          "-DBOARD_RIGHT_ENC_REMAP=0"],
        "test_odometer":  ["-DENC_HOST_TEST", "-DENC_GEAR_RATIO=30",
                          "-DENC_GLITCH_COUNTS=200", "-DENC_RIGHT_INVERT=0",
                          "-DBOARD_RIGHT_ENC_REMAP=0"],
    "test_odometer_single": ["-DENC_HOST_TEST", "-DENC_GEAR_RATIO=30",
                             "-DENC_GLITCH_COUNTS=200", "-DENC_RIGHT_INVERT=0",
                             "-DODO_SINGLE_WHEEL_FALLBACK=1",
                             "-DBOARD_RIGHT_ENC_REMAP=0"],
        "test_wheelspeed":["-DMOTOR_RIGHT_TRIM=1000", "-DENC_HOST_TEST", "-DENC_GEAR_RATIO=30",
                          "-DENC_GLITCH_COUNTS=200", "-DENC_RIGHT_INVERT=0",
                          "-DBOARD_RIGHT_ENC_REMAP=0"],
    # 重映射路径(默认接线): 右编码器 PB4/PB5 + JTAG 关闭 + TIM3 部分重映射
    "test_encoder_remap":       ["-DBOARD_RIGHT_ENC_REMAP=1", "-DENC_HOST_TEST",
                                 "-DENC_GEAR_RATIO=30", "-DENC_GLITCH_COUNTS=200",
                                 "-DENC_RIGHT_INVERT=0"],
    "test_encoder_invert":      ["-DBOARD_RIGHT_ENC_REMAP=0", "-DENC_HOST_TEST",
                                 "-DENC_LEFT_INVERT=1", "-DENC_RIGHT_INVERT=1",
                                 "-DENC_GLITCH_COUNTS=200", "-DENC_GEAR_RATIO=30"],
        "test_wheelspeed_on": ["-DMOTOR_RIGHT_TRIM=1000", "-DBOARD_RIGHT_ENC_REMAP=0", "-DENC_HOST_TEST", "-DWS_ENABLE_DEFAULT=1",
                              "-DENC_GEAR_RATIO=30", "-DENC_GLITCH_COUNTS=200",
                              "-DENC_RIGHT_INVERT=0"],
    # e2e: 只要编码器桩的硬件访问宏。速度环由测试内透传桩替身(见文件内说明)。
        "e2e_odo_corner":  ["-DCT_USE_ENC_ANGLE=0", "-DMOTOR_RIGHT_TRIM=1000", "-DBOARD_RIGHT_ENC_REMAP=0",
                           "-DENC_HOST_TEST", "-DENC_GEAR_RATIO=30",
                           "-DENC_GLITCH_COUNTS=200", "-DENC_RIGHT_INVERT=0",
                           "-DCT_APPROACH_MM=105"],
}

INCLUDES = ["Tests/host/include", "Hardware", "System"]


def find_compiler():
    """返回 (可执行文件, 前缀参数列表)"""
    # 1) 环境变量 ZIG 优先级最高
    zig = os.environ.get("ZIG")
    # 2) PATH 上的 zig
    if not zig:
        zig = shutil.which("zig")
    # 3) pip install ziglang 装出来的 zig 不在 PATH 上, 单独探测
    if not zig:
        zig = find_zig_from_python_package()
    if zig:
        return zig, ["cc"]
    gcc = shutil.which("gcc")
    if gcc:
        return gcc, []
    clang = shutil.which("clang")
    if clang:
        return clang, []
    return None, None


def find_zig_from_python_package():
    """pip install ziglang 会把 zig.exe 放在 site-packages/ziglang 下。

    这种情况下 zig 不在 PATH 里, shutil.which() 找不到, 因此这里主动
    探测一次, 让 "pip install ziglang" 之后无需配置即可直接跑测试。
    """
    try:
        import ziglang
    except ImportError:
        return None
    exe = os.path.join(os.path.dirname(ziglang.__file__),
                       "zig.exe" if os.name == "nt" else "zig")
    return exe if os.path.isfile(exe) else None


def main():
    cc, prefix = find_compiler()
    if not cc:
        print("未找到可用的 C 编译器 (zig / gcc / clang)。")
        print("可设环境变量 ZIG 指向 zig 可执行文件后重试。")
        return 2

    print("使用编译器:", cc)
    os.makedirs(OUT, exist_ok=True)

    failures = 0
    for src, firmware, name in TESTS:
        exe = os.path.join(OUT, name + (".exe" if os.name == "nt" else ""))
        cmd = [cc] + prefix + ["-I" + os.path.join(ROOT, d) for d in INCLUDES]
        cmd += ["-Wall", "-Wextra"]
        # 默认按"原始接线"编译(右编码器 PA6/PA7, 传感器 OUT=PB5), 这样既有
        # 断言的前提不变。重映射路径由 test_encoder_remap 显式覆盖 ——
        # 它自己带 -DBOARD_RIGHT_ENC_REMAP=1, 因此这里不叠加(否则重定义)。
        defs = EXTRA_DEFS.get(name, [])
        if not any(d.startswith("-DBOARD_RIGHT_ENC_REMAP=") for d in defs):
            defs = ["-DBOARD_RIGHT_ENC_REMAP=0"] + defs
        cmd += defs
        cmd += [os.path.join(ROOT, "Tests", "host", src)]
        cmd += [os.path.join(ROOT, f) for f in firmware]
        cmd += ["-o", exe]

        r = subprocess.run(cmd, capture_output=True, text=True)
        if r.returncode != 0:
            print("\n[%s] 编译失败:\n%s%s" % (name, r.stdout, r.stderr))
            failures += 1
            continue

        # -Wall -Wextra 下仍然有输出就说明有警告: 打印出来但不判失败,
        # 因为不同编译器/版本的警告集合不同(例如 zig cc 与 gcc 的差异)。
        # 想让警告也阻塞交付, 把下面的 if 改成 failures += 1 即可。
        if (r.stderr or "").strip():
            print("\n[%s] 编译警告:\n%s" % (name, r.stderr))

        print("\n" + "=" * 60)
        r = subprocess.run([exe])
        if r.returncode != 0:
            failures += 1

    print("\n" + "=" * 60)
    if failures == 0:
        print("全部测试通过。")
        return 0
    print("%d 个测试文件存在失败。" % failures)
    return 1


if __name__ == "__main__":
    sys.exit(main())
