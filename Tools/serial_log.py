#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
serial_log.py  —  被动串口日志记录器（V9 系列实车跑车用）

设计目标：只"听"，不"指挥"。默认一帧都不往车上发，避免干扰跑车。

用法:
    python Tools/serial_log.py                      # 默认 COM7 / 115200，一直录到停止
    python Tools/serial_log.py -p COM6              # 换端口
    python Tools/serial_log.py --poll-v 500         # 【已停用】兼容旧命令，实际不发 v；速度环从主状态行被动采集
    python Tools/serial_log.py --out Docs/run1.log  # 指定日志路径
    python Tools/serial_log.py --stop-file stop.flag # 出现该文件就优雅退出

停止方式:
    1) 按 Ctrl+C（前台运行时）
    2) 另开一个终端 touch 指定的 --stop-file
    3) 后台任务被 TaskStop 杀掉（日志已逐行 flush，不会丢）

输出:
    - 屏幕: 每行带 [  +12.345] 相对秒数 的时间戳
    - 文件: 同上，UTF-8，逐行 flush
    - 退出时: 打印统计摘要（行数 / seg 序列 / 丢线次数 / 左右轮速度采样）
"""

import argparse
import os
import re
import socket
import sys
import time

try:
    import serial
except ImportError:
    sys.exit("缺少 pyserial，请用项目 venv 里的 python 运行本脚本")


# ============================================================
# 一、参数
# ============================================================
def parse_args():
    ap = argparse.ArgumentParser()
    ap.add_argument("-p", "--port", default="COM7", help="串口号，默认 COM7")
    ap.add_argument("-b", "--baud", type=int, default=115200, help="波特率，默认 115200")
    ap.add_argument("--out", default=None, help="日志文件路径，默认 Docs/run_<时间>.log")
    ap.add_argument("--poll-v", type=int, default=0,
                    help="【已停用】此参数保留仅为兼容旧命令，实际不会发 v；速度环从主状态行被动采集")
    ap.add_argument("--stop-file", default=None, help="该文件出现即优雅退出")
    ap.add_argument("--quiet", action="store_true", help="不往屏幕打印原始行（只写文件）")
    return ap.parse_args()


def default_out_path():
    here = os.path.dirname(os.path.abspath(__file__))
    docs = os.path.join(os.path.dirname(here), "Docs")
    if not os.path.isdir(docs):
        docs = here
    stamp = time.strftime("%Y%m%d_%H%M%S")
    return os.path.join(docs, "run_%s.log" % stamp)


# ============================================================
# 一·b、单实例哨兵 (2026-12-11)
#   双进程同时写同一个 run_x.log 会造成日志粘连/错位。用一个本地 TCP
#   端口做哨兵: 第一个进程绑定并保持; 第二个绑定失败即退出。进程无论怎么
#   退出(包括 os._exit 强退), 内核都会自动释放端口, 不会有陈旧锁残留。
# ============================================================
_SENTINEL_PORT = 47831
_sentinel_sock = None   # 模块级保活, 防止被 GC 关闭


def acquire_single_instance():
    """成功拿到单实例哨兵返回 True; 已有实例在跑返回 False。"""
    global _sentinel_sock
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    try:
        s.bind(("127.0.0.1", _SENTINEL_PORT))
        s.listen(1)
        _sentinel_sock = s
        return True
    except OSError:
        s.close()
        return False


# ============================================================
# 二、摘要统计用的正则
# ============================================================
RE_SEG = re.compile(r"\bseg=(-?\d+)")
RE_SM = re.compile(r"\bsm=(\d+)")
RE_FE = re.compile(r"\bfe=(\d+)")
RE_LOST = re.compile(r"\blr=1\b")
# [SL] 报告行的格式 (V9P00 起):
#   [SL] mode=1 tgt=10,10 act=9,9 pwm=147,156 err=1,1 kp=2.00 ... flt=0 kck=0 kk=0
# 注意它**没有** sle=/slt=/sla=/slp= 字段 —— 那是主状态行才有的。
# 早先这里只写了一条 sle=/slt= 的正则并限定必须出现在 [SL] 行里,
# 两种格式互斥, 于是"速度环采样"永远是 0 行, 被误读成"没开 --poll-v"。
RE_SL_REPORT = re.compile(
    r"\[SL\].*?\btgt=\s*(-?\d+),\s*(-?\d+)"
    r".*?\bact=\s*(-?\d+),\s*(-?\d+)"
    r".*?\bpwm=\s*(-?\d+),\s*(-?\d+)"
)
# 主状态行里的速度环镜像字段 (每 5ms 一条, 不带 [SL] 前缀)
RE_SL_STATE = re.compile(
    r"\bsle=(\d+).*?\bslt=\s*(-?\d+),\s*(-?\d+).*?\bsla=\s*(-?\d+),\s*(-?\d+)"
    r".*?\bslp=\s*(-?\d+),\s*(-?\d+)"
)
RE_KCK = re.compile(r"\bkck=(\d+)")
RE_KK = re.compile(r"\bkk=(\d+)")

# PT 精准转弯事件。三种结局行:
#   [PT-R] BEGIN tgt=900 dir=1 yaw0=-6
#   [PT-R] FINISH tgt=900 turn=903 err=-3 peakOver=7 t=850
#   [PT-R] ABORT ... (超时/异常中止)
RE_PT_TAG = re.compile(r"\[PT-R\]")
RE_PT_KV = re.compile(r"\b([a-zA-Z]+)=(-?\d+)")


class Stats:
    def __init__(self):
        self.lines = 0
        self.bytes = 0
        self.seg_seq = []      # 按出现顺序记录 seg 变化
        self.last_seg = None
        self.lost = 0
        self.fe_events = 0
        self.last_fe = None
        self.sl_samples = 0    # [SL] 行数
        self.sl_ok = 0         # 左右实际与目标偏差 <=1 的采样数
        self.sl_moving = 0     # 其中目标非零的采样数(静止时目标 0 也算"收敛", 会虚高)
        self.sl_moving_ok = 0  # 行驶中且误差 <=1 的采样数
        self.tgt_l = []        # 左目标采样
        self.act_l = []
        self.act_r = []
        self.kck_max = 0       # 本轮最多触发过多少次起步 kick
        self.kk_seen = 0       # 见过的 kick 轮位掩码(或运算)

        # ---- 差速是否被上限抹平 (V9P02 的核心指标) ----
        # 判据: 目标左右不同 (上层要转弯), 但实际输出左右完全相同。
        # 这就是"上限把差速吃掉"的直接证据 —— 车不打方向, 只往前冲。
        self.diff_cmd = 0      # 目标左右不同的采样数
        self.diff_squash = 0   # 其中输出左右完全相同的
        self.slp_max = 0       # 见过的最大单侧输出 (看是否贴顶)

        # ---- PT 转弯事件 ----
        self.pt_begin = 0
        self.pt_finish = 0
        self.pt_abort = 0
        self.pt_turns = []     # 每次转弯: dict(tgt=, turn=, err=, over=, t=)
        self.pt_cur = {}       # 当前这次转弯进行中的最大进度
        self.pt_max_turn = 0   # 单次转弯转过角度的最大值(度 x10)

    def _record_sl(self, tl, tr, al, ar, sl, sr):
        """统一处理一次速度环采样。tl/tr=目标, al/ar=实测, sl/sr=实际输出 PWM。"""
        self.sl_samples += 1
        self.tgt_l.append(tl)
        self.act_l.append(al)
        self.act_r.append(ar)
        if abs(tl - al) <= 1 and abs(tr - ar) <= 1:
            self.sl_ok += 1
        if tl != 0 or tr != 0:
            self.sl_moving += 1
            if abs(tl - al) <= 1 and abs(tr - ar) <= 1:
                self.sl_moving_ok += 1

        # 差速被抹平? 上层要左右不同, 实际输出却完全一样
        if tl != tr:
            self.diff_cmd += 1
            if sl == sr:
                self.diff_squash += 1
        amax = max(abs(sl), abs(sr))
        if amax > self.slp_max:
            self.slp_max = amax

    def feed(self, line):
        self.lines += 1
        m = RE_SEG.search(line)
        if m:
            seg = int(m.group(1))
            if seg != self.last_seg:
                self.seg_seq.append(seg)
                self.last_seg = seg
        if RE_LOST.search(line):
            self.lost += 1
        m = RE_FE.search(line)
        if m:
            fe = int(m.group(1))
            if fe != self.last_fe:
                self.fe_events += 1
                self.last_fe = fe
        # 速度环采样有两个来源, 格式不同, 必须分开匹配:
        #   1) [SL] 报告行   -> tgt=/act=/pwm=   (主动查询 v 或事件打印)
        #   2) 主状态行       -> sle=/slt=/sla=/slp=  (每 5ms 一条)
        # 早先只写了第 2 种却限定必须出现在 [SL] 行里, 两者互斥 =>
        # "速度环采样"恒为 0 行, 看起来像"没开 --poll-v", 实际是正则写错了。
        if "[SL]" in line:
            m = RE_SL_REPORT.search(line)
            if m:
                self._record_sl(int(m.group(1)), int(m.group(2)),
                                int(m.group(3)), int(m.group(4)),
                                int(m.group(5)), int(m.group(6)))
        else:
            m = RE_SL_STATE.search(line)
            if m:
                self._record_sl(int(m.group(2)), int(m.group(3)),
                                int(m.group(4)), int(m.group(5)),
                                int(m.group(6)), int(m.group(7)))

        # ---- PT 精准转弯事件 ----
        if RE_PT_TAG.search(line):
            body = line.split("[PT-R]", 1)[1]
            kv = dict((k, int(v)) for k, v in RE_PT_KV.findall(body))
            if "BEGIN" in body:
                self.pt_begin += 1
                self.pt_cur = {"tgt": abs(kv.get("tgt", 0))}
                self.pt_max_turn = 0
            elif "FINISH" in body:
                self.pt_finish += 1
                self.pt_turns.append({
                    "tgt": abs(kv.get("tgt", self.pt_cur.get("tgt", 0))),
                    "turn": abs(kv.get("turn", self.pt_cur.get("turn", 0))),
                    "err": kv.get("err", 0),
                    "over": kv.get("peakOver", 0),
                    "t": kv.get("t", self.pt_cur.get("t", 0)),
                    "ok": True,
                })
                self.pt_cur = {}
            elif "ABORT" in body:
                self.pt_abort += 1
                self.pt_turns.append({
                    "tgt": abs(kv.get("tgt", self.pt_cur.get("tgt", 0))),
                    "turn": abs(self.pt_cur.get("turn", 0)),
                    "err": kv.get("err", 0),
                    "over": kv.get("peakOver", 0),
                    "t": self.pt_cur.get("t", 0),
                    "ok": False,
                })
                self.pt_cur = {}
            elif self.pt_cur:
                # 过程行 st=1 t=1000 err=778 turn=122 pwm=...
                tr = abs(kv.get("turn", 0))
                if tr > self.pt_max_turn:
                    self.pt_max_turn = tr
                self.pt_cur["turn"] = tr
                self.pt_cur["t"] = kv.get("t", self.pt_cur.get("t", 0))

        # kick 诊断: V9P01 起 [SL] 行尾部有 kck=(累计次数) kk=(当前位掩码)
        if "[SL]" in line:
            mk = RE_KCK.search(line)
            if mk:
                kck = int(mk.group(1))
                if kck > self.kck_max:
                    self.kck_max = kck
            mm = RE_KK.search(line)
            if mm:
                self.kk_seen |= int(mm.group(1))

    def summary(self):
        out = []
        out.append("")
        out.append("=" * 62)
        out.append("统计摘要")
        out.append("-" * 62)
        out.append("总行数            : %d   (%.1f KB)" % (self.lines, self.bytes / 1024.0))
        if self.seg_seq:
            out.append("行进路线 seg 序列 : %s" % " > ".join(str(s) for s in self.seg_seq))
            out.append("到达最大 seg      : %d  (≈路线表第 %d 行)" % (self.seg_seq[-1], self.seg_seq[-1] + 1))
        else:
            out.append("行进路线 seg 序列 : (没收到 seg= 字段)")
        out.append("丢线(lr=1) 行数   : %d" % self.lost)
        out.append("ForkExec 状态跳变 : %d 次" % self.fe_events)
        if self.sl_samples:
            al = sum(self.act_l) / float(len(self.act_l))
            ar = sum(self.act_r) / float(len(self.act_r))
            if self.sl_moving:
                out.append("速度环采样        : %d 行，行驶中 %d 行，其中收敛(误差<=1) %.0f%%"
                           % (self.sl_samples, self.sl_moving,
                              100.0 * self.sl_moving_ok / self.sl_moving))
            else:
                out.append("速度环采样        : %d 行，但目标全程为 0（车没动过）" % self.sl_samples)
            out.append("左轮实际均值      : %.1f 计数/10ms" % al)
            out.append("右轮实际均值      : %.1f 计数/10ms" % ar)
            if ar > 0.1:
                out.append("左右轮偏差        : %.1f%%  (正=左轮偏慢)" % (100.0 * (ar - al) / ar))
        else:
            out.append("速度环采样        : 0 行（未收到带 slt/sla/slp 的主状态行；v 命令已停用，无需 --poll-v）")
        if self.kck_max > 0 or self.kk_seen > 0:
            side = []
            if self.kk_seen & 1:
                side.append("左")
            if self.kk_seen & 2:
                side.append("右")
            out.append("起步 kick         : 最多累计 %d 次，触发过 %s轮"
                       % (self.kck_max, "/".join(side) if side else "未知"))

        # ---- 差速是否被 PWM 上限抹平 (V9P02 的核心指标) ----
        out.append("-" * 62)
        squash_pct = 0.0
        if self.diff_cmd:
            squash_pct = 100.0 * self.diff_squash / self.diff_cmd
            out.append("要转弯的采样      : %d 行（目标左右不同）" % self.diff_cmd)
            out.append("差速被抹平        : %d 行 = %.0f%%  (输出左右完全相同)"
                       % (self.diff_squash, squash_pct))
            out.append("最大单侧输出      : %d  (贴顶说明闭环在饱和)" % self.slp_max)
        else:
            out.append("要转弯的采样      : 0 行（全程直线，没验证到转向能力）")

        # ---- PT 精准转弯 ----
        out.append("-" * 62)
        if self.pt_begin:
            out.append("PT 转弯           : BEGIN %d / FINISH %d / ABORT %d"
                       % (self.pt_begin, self.pt_finish, self.pt_abort))
            for i, d in enumerate(self.pt_turns[-10:], 1):
                out.append("  #%-2d %-4s 目标 %6.1f°  实际 %6.1f°  误差 %5.1f°  峰过冲 %4.1f°  用时 %4dms"
                           % (i, "成功" if d["ok"] else "中止",
                              d["tgt"] / 10.0, d["turn"] / 10.0, d["err"] / 10.0,
                              d["over"] / 10.0, d["t"]))
            if self.pt_cur:
                out.append("  (最后一次未收尾: 目标 %.1f°, 只转了 %.1f°, 已跑 %dms)"
                           % (self.pt_cur.get("tgt", 0) / 10.0,
                              self.pt_cur.get("turn", 0) / 10.0,
                              self.pt_cur.get("t", 0)))
        else:
            out.append("PT 转弯           : 0 次（本趟没走到需要精准转弯的路段）")

        # ---- 自动判定 ----
        # 这些判据都是这几天实车踩出来的，写死在这里省得每次人工 grep。
        out.append("-" * 62)
        verdict = []
        if self.diff_cmd and squash_pct >= 30.0:
            verdict.append("差速被上限抹平 %.0f%%：上层要转弯，实际两轮输出一模一样。"
                           "查 SL_MAX_PWM 是否又退回到静摩擦台阶附近（曾有 130 时只留 20 个步进可用）"
                           % squash_pct)
        if self.pt_abort > 0 and self.pt_finish == 0:
            verdict.append("转弯全部中止：优先怀疑扭矩不足或另一控制器在抢电机"
                           "（跑 Tools/check_contracts.py 看 C 段）")
        elif self.pt_turns and self.pt_finish > 0:
            bad = [d for d in self.pt_turns if d["ok"] and abs(d["err"]) > 50]
            if bad:
                verdict.append("%d 次转弯落点误差 >5°（最大 %.1f°），先跑几个弯让 aEst 自学习收敛，"
                               "仍大则把 PT_OMEGA_MAX_DPS 从 290 降到 250"
                               % (len(bad), max(abs(d["err"]) for d in bad) / 10.0))
        if self.lines > 50 and self.lost > self.lines * 0.5:
            verdict.append("丢线率 %.0f%%：车大部分时间不在线上，先查传感器高度/白黑阈值，"
                           "不要调 PID" % (100.0 * self.lost / self.lines))
        if self.seg_seq and max(self.seg_seq) <= 0 and self.lines > 300:
            verdict.append("全程 seg=0：一个决策点都没走到。看 dist= 是否在涨 —— "
                           "不涨是车根本没动，涨了是岔口特征没认出来")
        if self.kck_max > 10:
            verdict.append("起步 kick 触发 %d 次：明显在反复踹，"
                           "把 SL_KICK_ARM_TICKS 调大或 SL_KICK_PWM_MAX 调小" % self.kck_max)
        if not verdict:
            verdict.append("没有发现已知故障特征（不代表没问题，只是没命中这些判据）")
        out.append("自动判定:")
        for v in verdict:
            out.append("  * " + v)
        out.append("=" * 62)
        return "\n".join(out)


# ============================================================
# 三、主循环
# ============================================================
def main():
    args = parse_args()

    if not acquire_single_instance():
        print("[LOG] 已有另一个 serial_log.py 在监听(哨兵端口 %d 被占用)，"
              "本进程退出，避免双进程写同一日志。" % _SENTINEL_PORT, flush=True)
        sys.exit(0)

    out_path = args.out or default_out_path()
    out_dir = os.path.dirname(os.path.abspath(out_path))
    if out_dir and not os.path.isdir(out_dir):
        os.makedirs(out_dir)

    try:
        ser = serial.Serial(args.port, args.baud, timeout=0.05)
    except Exception as e:
        sys.exit("打不开 %s: %s\n(是不是串口助手还占着？先关掉它再跑本脚本)" % (args.port, e))

    try:
        ser.reset_input_buffer()
    except Exception:
        pass

    # V3 2026-12-13: 固件从 V2 起就没有 'v' 命令了(只有老 V1 有)。
    # 每 500ms 发一次 v 只会让板子回 "unknown: v" 刷屏, 速度环数据其实
    # 主状态行里本就有 slt=/sla=/slp=, 本工具正则也能被动采集。
    # 故这里把 --poll-v 强制关掉: 保留参数只为兼容旧的启动命令, 不再真的发 v。
    # 不改固件、不烧录。
    if args.poll_v > 0:
        print("[LOG] 忽略 --poll-v=%d: 当前固件无 v 命令, 改被动监听(速度环仍从主状态行采集)" % args.poll_v)
        args.poll_v = 0

    stats = Stats()
    t0 = time.time()
    next_poll = t0 + (args.poll_v / 1000.0 if args.poll_v > 0 else 1e18)

    print("[LOG] 端口 %s @ %d  日志 -> %s" % (args.port, args.baud, out_path))
    print("[LOG] 模式: %s" % ("被动监听(不发任何命令)" if args.poll_v <= 0
                             else "监听 + 每 %dms 查询一次 v" % args.poll_v))
    print("[LOG] 现在可以放开跑车了，Ctrl+C 或出现 stop-file 即停止")
    sys.stdout.flush()

    buf = b""
    f = open(out_path, "w", encoding="utf-8", buffering=1)

    # ---------------------------------------------------------------
    # stop-file 看门狗线程 (2026-11-29 加)
    #
    # 为什么主循环里那个判断不够: COM7 是**蓝牙 SPP** 口。蓝牙链路闲置
    # 或掉线时, 驱动层的 ser.read() 会真的阻塞住 —— 既不返回也不抛异常,
    # 连 timeout 都不遵守。主循环停在这一行, 永远轮不到下面那条
    # "if os.path.exists(stop_file): break"。
    #
    # 实测后果: 2026-11-28 那个日志进程空转了 17 小时, 日志在 16:22 就
    # 停了却一直占着 COM7, 导致烧录后读不到串口 (PermissionError 13),
    # 最后只能按 PID 强杀。
    #
    # 对策: 用一个守护线程独立轮询 stop-file, 命中就 os._exit() 硬退。
    # 用 _exit 而不是 sys.exit, 因为主线程卡在 C 层 read() 里收不到信号。
    # 日志文件是 buffering=1 (行缓冲), 每行都已落盘, 硬退不会丢数据。
    # ---------------------------------------------------------------
    if args.stop_file:
        import threading

        def _stop_watch():
            while True:
                if os.path.exists(args.stop_file):
                    try:
                        f.flush()
                    except Exception:
                        pass
                    print("\n[LOG] 检测到 stop-file，强制退出", flush=True)
                    os._exit(0)
                time.sleep(0.2)

        threading.Thread(target=_stop_watch, daemon=True).start()

    try:
        while True:
            # ---- 停止条件 ----
            if args.stop_file and os.path.exists(args.stop_file):
                print("\n[LOG] 检测到 stop-file，退出")
                break

            # ---- 可选轮询 ----
            now = time.time()
            if args.poll_v > 0 and now >= next_poll:
                try:
                    ser.write(b"v\r")
                except Exception:
                    pass
                next_poll = now + args.poll_v / 1000.0

            # ---- 读 ----
            try:
                chunk = ser.read(512)
            except Exception as e:
                print("\n[LOG] 读串口异常: %s" % e)
                break
            if not chunk:
                continue

            stats.bytes += len(chunk)
            buf += chunk

            # 蓝牙会把半行分片送上来，按 \n 切，残片留到下一轮
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode("utf-8", "replace").rstrip("\r")
                if not line.strip():
                    continue
                ts = time.time() - t0
                rec = "[%9.3f] %s" % (ts, line)
                f.write(rec + "\n")
                stats.feed(line)
                if not args.quiet:
                    print(rec)
                    sys.stdout.flush()
    except KeyboardInterrupt:
        print("\n[LOG] Ctrl+C，退出")
    finally:
        try:
            ser.close()
        except Exception:
            pass
        # 收尾：把残片也记下来
        if buf.strip():
            line = buf.decode("utf-8", "replace").rstrip("\r")
            f.write("[%9.3f] %s  <-- 半行(未收到换行)\n" % (time.time() - t0, line))
            stats.feed(line)
        s = stats.summary()
        f.write(s + "\n")
        f.close()
        print(s)


if __name__ == "__main__":
    main()
