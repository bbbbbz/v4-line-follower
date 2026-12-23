# -*- coding: utf-8 -*-
"""决赛版删除「元件校验 ComponentEvent」与「电阻纠偏 LF_RESISTOR_CENTER」。

2026-12-08。决赛动画路线表全程无电阻/元件校验段，两套功能从固件中移除。
改动前源码备份在 Docs/_backup_remove_20261208/（可回退）。
每处替换带命中次数断言，任一不符立即抛错停止。
"""
import os
import re
import shutil

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BAK = os.path.join(ROOT, "Docs", "_backup_remove_20261208")
os.makedirs(BAK, exist_ok=True)

BACKUP_FILES = [
    "Hardware/ComponentEvent.c", "Hardware/ComponentEvent.h",
    "User/main.c", "Hardware/CmdParser.c",
    "Hardware/LineFollower.c", "Hardware/LineFollower.h",
    "Hardware/V8LiteStub.c", "Tools/mode_switch.py",
    "Project.uvprojx",
]


def readb(rel):
    with open(os.path.join(ROOT, rel), "rb") as f:
        b = f.read()
    return b.decode("utf-8-sig"), b.startswith(b"\xef\xbb\xbf")


def writeb(rel, s, bom):
    d = s.encode("utf-8")
    if bom:
        d = b"\xef\xbb\xbf" + d
    with open(os.path.join(ROOT, rel), "wb") as f:
        f.write(d)


# ---- 备份原始文件 ----
for rel in BACKUP_FILES:
    src = os.path.join(ROOT, rel)
    if os.path.isfile(src):
        shutil.copy2(src, os.path.join(BAK, rel.replace("/", "__")))
print("备份完成 ->", BAK)


def rep(rel, pairs):
    """pairs: list of (old, new, expected_count)；自动适配 LF/CRLF。"""
    s, bom = readb(rel)
    crlf = "\r\n" in s
    for old, new, cnt in pairs:
        o = old.replace("\n", "\r\n") if crlf else old
        nw = new.replace("\n", "\r\n") if crlf else new
        n = s.count(o)
        if n != cnt:
            raise RuntimeError("[%s] 期望命中 %d 次，实际 %d 次: %r" % (rel, cnt, n, old[:90]))
        s = s.replace(o, nw)
    writeb(rel, s, bom)
    print("  改写", rel)


def dellines(rel, ranges):
    """ranges: 1-based 闭区间列表；从大到小删，行号基于原始文件。"""
    s, bom = readb(rel)
    lines = s.splitlines(True)
    for a, b in sorted(ranges, reverse=True):
        del lines[a - 1:b]
    writeb(rel, "".join(lines), bom)
    print("  删行", rel, ranges)


# ============ 1. User/main.c ============
rep("User/main.c", [
    ('#include "ComponentEvent.h"\n', "", 1),
    ('    /* V7 纠偏诊断: wd=楔形段号; rs/rk/rc=电阻段状态/形态/空隙中心(x10) */\n',
     '    /* V7 纠偏诊断: wd=楔形段号 */\n', 1),
    ('    Serial_SendString(" rs=");\n'
     '    Serial_SendInt((int32_t)LineFollower_GetResistorState());\n'
     '    Serial_SendString(" rk=");\n'
     '    Serial_SendInt((int32_t)LineFollower_GetResistorKind());\n'
     '    Serial_SendString(" rc=");\n'
     '    Serial_SendInt((int32_t)LineFollower_GetResistorCenterX10());\n', "", 1),
    ('    Serial_SendInt((int32_t)TaskLayer_GetEventGot());\n'
     '    Serial_SendString(" lat=");\n'
     '    Serial_SendInt((int32_t)ComponentEvent_IsLatched());\n',
     '    Serial_SendInt((int32_t)TaskLayer_GetEventGot());\n', 1),
    ('    ComponentEvent_Reset();\n', "", 1),
    ('    ComponentEvent_Init();\n', "", 1),
    ('     * v6: 三层与里程零点同帧复位。\n',
     '     * v6: 任务层与里程零点同帧复位。\n', 1),
    ('     * v6 三层初始化 (2026-11-08)\n',
     '     * v6 任务层初始化 (2026-11-08)\n', 1),
])

# ============ 2. Hardware/CmdParser.c ============
rep("Hardware/CmdParser.c", [
    ('#include "ComponentEvent.h"\n', "", 1),
    ('    Cmd_SendU16(TaskLayer_GetTotalEvents());\n'
     '    Serial_SendString(" latched=");\n'
     '    Cmd_SendU8(ComponentEvent_IsLatched());\n'
     '    Serial_SendString(" pending=");\n'
     '    Cmd_SendU8(ComponentEvent_GetPendingCount());\n'
     '    Serial_SendString("\\r\\n");\n',
     '    Cmd_SendU16(TaskLayer_GetTotalEvents());\n'
     '    Serial_SendString("\\r\\n");\n', 1),
])

# ============ 3. Hardware/V8LiteStub.c ============
rep("Hardware/V8LiteStub.c", [
    (' *   - ComponentEvent.c: 电阻元件识别(独立, 无路线表依赖)\n', "", 1),
    ('void CornerTrigger_ResistorGate(uint8_t inside) { (void)inside; }\n'
     'uint8_t CornerTrigger_ResistorTurnAllowed(void) { return 0U; }\n', "", 1),
])

# ============ 4. Tools/mode_switch.py ============
rep("Tools/mode_switch.py", [
    ('  --event  on|off          元件校验   -> Hardware/RouteTable.h   RT_VERIFY_COMPONENTS\n', "", 1),
    ('  * --event on 时，路线表里 expectCount>0 的段会要求"识别到该元件"，\n'
     '    但配了 300mm 迟到兜底（RT_EVENT_LATE_MM），漏检只会多走 300mm\n'
     '    并记 flt=1，不会把车卡死在赛道中间。\n', "", 1),
    ('    ("event", "Hardware/RouteTable.h", "RT_VERIFY_COMPONENTS",\n'
     '     {"off": 0, "on": 1}, "元件校验"),\n', "", 1),
    ('    # V7: 三个实验功能各自的总开关。ALL_OFF=1 时对应整段代码不参与编译。\n',
     '    # V7: 两个实验功能各自的总开关。ALL_OFF=1 时对应整段代码不参与编译。\n', 1),
    ('    ("res",   "Hardware/LineFollower.h", "LF_V67_ALL_OFF",\n'
     '     {"on": 0, "off": 1}, "电阻纠偏"),\n', "", 1),
    ('                                 description="切换白/黑线、元件校验、观察/接管、发车起点、提速/电阻/楔形")\n',
     '                                 description="切换白/黑线、观察/接管、发车起点、提速/楔形")\n', 1),
    ('    ap.add_argument("--event", choices=["on", "off"], help="元件校验开关")\n', "", 1),
    ('    ap.add_argument("--res",   choices=["on", "off"], help="电阻纠偏开关 (默认 on)")\n', "", 1),
    ('    if args.event:\n        wanted["event"] = args.event\n', "", 1),
    ('    if args.res:\n        wanted["res"] = args.res\n', "", 1),
])

# ============ 5. Project.uvprojx：移除两个 File 条目 ============
s, bom = readb("Project.uvprojx")
if s.count("ComponentEvent") != 4:
    raise RuntimeError("uvprojx 里 ComponentEvent 出现次数异常: %d" % s.count("ComponentEvent"))
s2 = re.sub(r"<File>\s*<FileName>ComponentEvent\.(?:c|h)</FileName>.*?</File>\s*", "", s, flags=re.S)
if "ComponentEvent" in s2:
    raise RuntimeError("uvprojx 移除 ComponentEvent 条目失败")
writeb("Project.uvprojx", s2, bom)
print("  改写 Project.uvprojx")

# ============ 6. Hardware/LineFollower.c：删电阻状态机 + 元件调用 ============
dellines("Hardware/LineFollower.c", [
    (3446, 3454),   # Update 里 TryResistorCenter 调用
    (3361, 3362),   # ComponentEvent_Update 相关注释
    (3335, 3336),   # ComponentEvent_Update 调用
    (2410, 2748),   # 整块电阻状态机 + 恒0 getter 桩
    (882, 884),     # Reset 里电阻复位
    (718, 726),     # ResetPid 里电阻复位
    (193, 227),     # 电阻状态变量 + 前向声明
    (18, 18),       # include "ComponentEvent.h"
])

# ============ 7. Hardware/LineFollower.h：删电阻宏块 ============
rep("Hardware/LineFollower.h", [
    (' * V7 合并说明：本文件同时保留 v6.6 单灯楔形柔化与 v6.7 电阻段状态机。\n'
     ' * 两者互斥：电阻段先接管（段门控 expectCount>0），普通循迹帧才走楔形。\n',
     ' * V7 合并说明：本文件只保留 v6.6 单灯楔形柔化。\n'
     ' * 决赛赛道无电阻段，v6.7 电阻状态机已从本版源码移除。\n', 1),
])
dellines("Hardware/LineFollower.h", [
    (1316, 1553),   # v6.7 电阻注释 + LF_V67_ALL_OFF/LF_RESISTOR_CENTER + 全部 LF_RES_* 宏
])

# ============ 8. 物理删除 ComponentEvent 模块 ============
for rel in ("Hardware/ComponentEvent.c", "Hardware/ComponentEvent.h"):
    os.remove(os.path.join(ROOT, rel))
    print("  删除", rel)

print("\n全部删除操作完成。编译前先做残留检查。")
