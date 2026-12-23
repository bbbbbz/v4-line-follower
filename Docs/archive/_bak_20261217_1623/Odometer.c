#include "Odometer.h"
#include "Tick.h"

/*
 * 里程计层实现 (encoder counts -> 微米 -> 毫米)
 * =================================================================
 * 这一层是 V5 存在的全部理由: 把"时间"换成"里程"。
 *
 * 三个必须写对的地方, 写错了都不会报错、只会让车"偶尔转弯偏一点":
 *
 *   1) 换算必须在**微米**域做, 绝不每周期先除到毫米。
 *      1 计数 = 204203 / 1320 ≈ 154.7um = 0.155mm。
 *      低速接近段每周期可能只有 1~2 个计数, 若写成
 *          s_mm += (dCounts * CIRC / 1320) / 1000;
 *      括号里先算出 154um, 再 /1000 -> 0 —— 每一步都是 0,
 *      里程永远不增长, 接近段永远走不完, 车顶着墙一直往前推。
 *
 *   2) 速度必须按 Tick_GetMs() 的**实际时间差**归一, 不能假设恒为 5ms。
 *      主循环里串口打印、长耗时分支都会让周期漂到 6~8ms; 按固定 5ms
 *      算出来的速度会系统性偏高, 而速度环拿到偏高值就会把占空比压低 ——
 *      表现为"越跑越慢", 且电量越低越明显(打印耗时不变但速度变了)。
 *
 *   3) 同一个 Encoder 增量只能消费一次。
 *      Odometer_Update() 内部调 Encoder_Update(), 而 Encoder_Update() 是
 *      "读硬件并推进状态"的唯一入口。若一次控制周期里因为某条分支
 *      多调了一次 Odometer_Update(), 增量就会被重复累加, 里程虚增。
 *      这里用"上次消费的 Encoder 总计数"判重, 让重复调用变成空操作。
 *
 * =================================================================
 * 累加器为什么存"计数和"而不是"微米"
 *
 *   契约要求"累计微米, 不要每周期截断到毫米"。本实现进一步把累加器
 *   放在**计数**上(两轮增量之和), 只在读出的那一刻做一次除法换算。
 *
 *   为什么比"每周期算一次微米再加起来"更好:
 *     每周期把 154.7um 舍入成 155um, 单步差 0.3um。5ms 一拍, 一秒 200 拍,
 *     就是 +60um/s —— 一分钟白送 3.6mm, 而且**单方向累积**, 不会自消。
 *     累加计数则是精确整数, 全程只有最后那一次除法有舍入, 误差恒定
 *     不超过 0.5um(0.0005mm), 与跑了多远无关。既然计数本身就是精确的,
 *     没有任何理由在中途把它舍入一次。
 *
 *   int32 存"两轮计数之和"能表示 ±21 亿计数 ≈ ±330 万圈 ≈ ±670 公里,
 *   跑一辈子不会溢出; 换算时中间量用 int64, 乘周长也不会溢出。
 *
 * =================================================================
 * 为什么两轮取平均
 *
 *   过弯时内外轮走过的弧长不同(差速), 单轮会系统性偏大或偏小;
 *   取平均近似"后轴中点走过的弧长", 这是差速底盘的标准做法。
 *   原地转向时左右轮一正一反, 平均恰为 0 —— 原地转不产生位移,
 *   这是**正确**的, 不该算进"走了多远"。转了多少度由 Imu 的 yaw 负责。
 * =================================================================
 */

/* ============ 1. 参数 ============ */

/* 分母: 2(两轮平均) x 输出轴一圈计数 */
#define ODO_DEN_COUNTS      (2L * (int32_t)ENC_COUNTS_PER_OUTPUT_REV)

/* 微米 -> 毫米的分母, 与上面合并成一个常数, 少一次除法 */
#define ODO_DEN_COUNTS_MM   (ODO_DEN_COUNTS * 1000L)

/*
 * 速度低通系数: new = old + (raw - old) / 4。
 *
 * 为什么必须低通: 编码器量化步长是 1 计数 = 0.155mm。5ms 周期下,
 * 每差一个计数, 速度就差约 31mm/s —— 原始速度会像楼梯一样一跳一跳。
 * 速度环若直接拿这个值算 PI, 输出会跟着抖出可听见的"嗡嗡"声。
 * 除以 4 的一阶低通把量化噪声压到可接受水平, 时间常数约 4 拍(20ms)。
 *
 * 为什么不取更平滑的 /8: 时间常数拉到 40ms 后速度环明显滞后, 加速时
 * 积分先攒一大堆再放出来, 表现为起步"窜一下"。
 */
#define ODO_SPEED_FILTER_DIV    4

/*
 * 停滞判定: 连续多少个控制周期里程完全不变, 就认为编码器不可信。
 *
 * 40 x 5ms = 200ms。为什么取 200ms:
 *   - 太短(如 20ms)会在正常刹停、原地转向的瞬间误判,
 *     让直角弯的接近段中途降级成时间控制;
 *   - 太长(如 1s)则"编码器线掉了"要 1 秒后才被发现, 这 1 秒里车
 *     已经跑出去半米, 落点早就偏了。
 */
#ifndef ODO_STALL_PERIODS
#define ODO_STALL_PERIODS       40
#endif

/* ============ 2. 内部状态 ============ */

/*
 * 两轮增量之和(未除 2), 单位: 计数。**这是唯一的里程事实源**,
 * 所有毫米/微米读数都从它现算, 不做中间累加。
 */
static int32_t s_sumCounts     = 0;

/* 里程校正系数(千分比): 读出毫米数 = 原算值 * s_scale / 1000 */
static int32_t s_scale          = ODO_SCALE_DEFAULT;
static int32_t s_markSumCounts = 0;

/* 上一次已消费的 Encoder 累计计数(判重用) */
static int32_t s_consumedLeft  = 0;
static int32_t s_consumedRight = 0;

/* 速度(mm/s), 已低通。用 int32 保存, 避免每周期 /4 时把小数部分丢光 */
static int32_t  s_speedMmS  = 0;
static uint32_t s_lastMs    = 0;
static uint8_t  s_hasLastMs = 0;

/* 停滞检测 */
static uint8_t  s_stallPeriods = 0;
static uint8_t  s_everMoved    = 0;   /* 自 Reset 起是否见过非零位移 */

/*
 * ===== 本周期"我们是否命令电机移动" (2026-11-04 跨层修复) =====
 *
 * 为什么需要这个: 停滞检测的原始判据是"动过之后连续 200ms 计数不变
 * 就算故障"。但有一种完全正常的场景会命中它 —— **我们自己命令车停下**。
 * 直角弯 APPROACH 开局先制动 CT_BRAKE_TIMEOUT_MS(300ms), 这 300ms 里
 * H 桥短接、轮子不转、编码器计数一个都不来。旧判据在这里返回"不健康",
 * CornerTurn 读到之后就把本轮接近段锁死成时间控制 ——
 * **V5 的里程判据在实车上从未生效过**, 而且表现和"编码器线松了"一模一样。
 *
 * 修法不是把 200ms 调大(那只是躲开 300 这个具体数字, CT_BRAKE_TIMEOUT_MS
 * 一改就复发), 而是让 Odometer 知道"这不动是我们让它不动的":
 * 调用方每周期用 Odometer_NotifyCommanded() 汇报本周期写给电机的速度,
 * 命令为 0 时停滞计数不累积、并立刻清零。
 *
 * s_hasCommand 的意义(向后兼容): 若调用方一次都没汇报过(老代码、单元
 * 测试), 就当作"一直在命令移动", 判据退回旧行为。这样新增接口不会
 * 悄悄改变任何既有语义 —— 没接线的构建仍然等于 V5 刚写完时的状态。
 */
static uint8_t  s_commandedMoving = 1;   /* 默认 1: 未汇报时视为"命令在动" */
static uint8_t  s_hasCommand      = 0;   /* 是否收到过任何一次汇报 */

/* ============ 3. 内部工具 ============ */

/*
 * 带四舍五入的整数除法(分母必须为正)。
 *
 * 为什么不用直接截断: 换算链里 154.7um 这种小数很常见, 一路截断会
 * 形成**单方向**的系统偏差(每拍少 0.7um, 一秒就少 140um)。四舍五入
 * 让误差变成零均值, 不会累积成系统偏差。
 *
 * 负数必须单独处理: C 的 / 是"向零截断", 若对负数也用 +den/2 的写法,
 * 会让负距离的绝对值偏大(倒车里程虚增), 正反两个方向就不对称了。
 */
static int32_t Odo_DivRound(int64_t num, int64_t den)
{
    int64_t d = den;

    if (num >= 0) {
        return (int32_t)((num + d / 2) / d);
    }
    return (int32_t)(-(((-num) + d / 2) / d));
}

/* 把 int32 夹到 int16 的返回范围(速度用 int16 上报) */
static int16_t Odo_ClampToInt16(int32_t v)
{
    if (v > 32767L) {
        return (int16_t)32767;
    }
    if (v < -32768L) {
        return (int16_t)(-32768);
    }
    return (int16_t)v;
}

/*
 * "本周期我们是否命令电机移动"的唯一判定口。
 *
 * 为什么要把向后兼容规则收在这一个小函数里, 而不是在 Update() 和
 * IsHealthy() 里各写一遍 `s_hasCommand ? ... : 1`:
 *   两处写法一旦哪天改得不一致, 就会出现"Update 按新判据累积停滞、
 *   IsHealthy 按旧判据判定"这种自相矛盾的状态。判据只留一个入口,
 *   改的时候就不可能只改一半。
 *
 * 未汇报(老代码/单元测试) -> 返回 1: 视为一直命令在动, 停滞检测
 * 照旧工作 —— 这正是 Odometer.h 承诺的向后兼容。
 */
static uint8_t Odo_IsCommandedMoving(void)
{
    if (s_hasCommand == 0U) {
        return 1U;
    }
    return s_commandedMoving;
}

/* ============ 3b. 单轮里程兜底 (2026-11-11) ============ */

#if (ODO_SINGLE_WHEEL_FALLBACK != 0)

/*
 * 每一路"已经安静了多久"(毫秒)。0 = 最近这一拍还在动。
 *
 * 为什么用时间而不是周期数: 控制周期 5ms 是配置值, 但主循环里
 * 串口打印一阻塞就可能变成 20~100ms。用周期数会把"安静多久"的
 * 判据随帧率漂移 —— 帧率一慢, 1000ms 就变成十几个周期就满足了。
 */
static uint32_t s_quietMsLeft  = 0U;
static uint32_t s_quietMsRight = 0U;
static uint8_t  s_singleValid  = 0U;   /* 1 = 当前在用单路兜底 */
static uint8_t  s_singleSide   = 0U;   /* 用哪一路: 0=左, 1=右 */
static uint32_t s_quietLastMs  = 0U;   /* 上一拍的时间, 算 dt 用 */
static uint8_t  s_quietHasLast = 0U;

static void Odo_SingleWheelReset(void)
{
    s_quietMsLeft  = 0U;
    s_quietMsRight = 0U;
    s_singleValid  = 0U;
    s_singleSide   = 0U;
    s_quietHasLast = 0U;
}

/*
 * 判断本拍这一路是否"在工作", 并累计安静时长。
 *
 * 判据只有一条: |d| >= ODO_SINGLE_MIN_COUNTS。
 *   - 坏掉的那一路实测是 0/±1, 达不到 3, 所以会累积安静时长;
 *   - 正常直行实测 15~30, 每拍都会清零计时;
 *   - 原地转向时两路幅值都在 40 以上, 也都会清零 (一正一负但绝对值够)。
 *
 * 返回 1 = 活着, 0 = 安静(可能已经死了)。
 */
static uint8_t Odo_SingleUpdateQuiet(int32_t d, uint32_t dtMs, uint32_t *quietMs)
{
    int32_t a = (d < 0) ? -d : d;

    if (a >= (int32_t)ODO_SINGLE_MIN_COUNTS) {
        *quietMs = 0U;
        return 1U;
    }
    if (*quietMs < 0xFFFFFFFFU - dtMs) {
        *quietMs += dtMs;          /* 饱和累加, 不关心超过多久 */
    }
    return 0U;
}

/*
 * 根据两路的安静时长决定"要不要兜底、用哪一路"。
 *
 * 三条约束, 缺一条就会出现新的坑:
 *   1) 必须一路静默够久、另一路**刚刚**还在动 —— 否则车停着不动时
 *      两路都安静, 会被判成"两路都死", 白兜底且符号无从判断。
 *   2) 必须互斥: 不能出现"左路安静也够久、右路安静也够久" ∵ 那条
 *      被第 1 条排除了(要求另一路活着)。
 *   3) 一旦选定就**保持**, 不要每拍重算。否则某一路偶然静默 1 拍就
 *      在左右之间来回跳, 里程符号乱翻 —— 比不兜底还糟。
 *      退出条件只有: 死的那一路恢复出数(幅值够), 或活着的那一路也死了。
 */
static void Odo_SingleDecide(uint32_t dtMs)
{
    uint8_t leftAlive  = (s_quietMsLeft  < (uint32_t)ODO_SINGLE_QUIET_MS) ? 1U : 0U;
    uint8_t rightAlive = (s_quietMsRight < (uint32_t)ODO_SINGLE_QUIET_MS) ? 1U : 0U;
    (void)dtMs;

    if (s_singleValid != 0U) {
        /* 已兜底: 只要原来死的那一路恢复, 或活着的那一路也死了, 就退出 */
        if (s_singleSide == (uint8_t)ENC_RIGHT) {
            if ((s_quietMsRight < (uint32_t)ODO_SINGLE_QUIET_MS) || (rightAlive && !leftAlive)) {
                s_singleValid = 0U;
            }
        } else {
            if ((s_quietMsLeft < (uint32_t)ODO_SINGLE_QUIET_MS) || (leftAlive && !rightAlive)) {
                s_singleValid = 0U;
            }
        }
        if (s_singleValid != 0U) {
            return;
        }
    }

    /* 未兜底(或刚退出): 只看"谁死了、谁活着"且必须唯一 */
    if ((leftAlive != 0U) && (rightAlive == 0U)) {
        /* 右路死 -> 用左路 x2 */
        s_singleValid = 1U;
        s_singleSide  = (uint8_t)ENC_LEFT;
    } else if ((rightAlive != 0U) && (leftAlive == 0U)) {
        /* 左路死 -> 用右路 x2 */
        s_singleValid = 1U;
        s_singleSide  = (uint8_t)ENC_RIGHT;
    } else {
        s_singleValid = 0U;
    }
}

#endif /* ODO_SINGLE_WHEEL_FALLBACK */

/* ============ 4. 对外接口 ============ */

void Odometer_Init(void)
{
    /*
     * 内部调 Encoder_Init(): Odometer.h 的注释这么写, main.c 也依赖
     * 这个顺序。Encoder_Init() 是幂等的, 重复调用只会把 CNT 与软件
     * 状态再清一遍, 所以 main 里先 Encoder_Init() 再 Odometer_Init()
     * 完全安全。
     */
    Encoder_Init();

    s_sumCounts     = 0;
    s_markSumCounts = 0;
    s_speedMmS      = 0;
    s_stallPeriods  = 0;
    s_everMoved     = 0;

    /*
     * "命令在动"状态回到**未汇报**态, 而不是延续上一次的值。
     *
     * 为什么必须显式回到未汇报: Init 的语义是"从头开始"。若保留了上次
     * 的 s_commandedMoving = 0(比如上一次是因为停车被置 0), 那么重新
     * Init 之后即使调用方忘了接线, 停滞检测也永远不工作 —— 一个静默
     * 失效的安全网。回到未汇报态 -> 默认视为"命令在动" -> 判据退回旧
     * 行为, 这与 Odometer.h 里承诺的向后兼容一致。
     */
    s_commandedMoving = 1U;
    s_hasCommand      = 0U;

    /*
     * 消费基准对齐到"当前"的 Encoder 累计值, 而不是 0。
     * 否则第一次 Update 会把 Init 之前累计的计数整段吃掉 —— 若车刚好
     * 在 Init 和第一次 Update 之间被推了一下, 那段位移会凭空多出来。
     */
    s_consumedLeft  = Encoder_GetTotal(ENC_LEFT);
    s_consumedRight = Encoder_GetTotal(ENC_RIGHT);

#if (ODO_SINGLE_WHEEL_FALLBACK != 0)
    Odo_SingleWheelReset();
#endif

    s_lastMs    = Tick_GetMs();
    s_hasLastMs = 1U;
}

void Odometer_Update(void)
{
    int32_t  totL;
    int32_t  totR;
    int32_t  dL;
    int32_t  dR;
    int32_t  dSum;
    uint32_t now;
    uint32_t dtMs;

    /*
     * 先采样。Encoder_Update() 是"读硬件 CNT 并推进增量"的唯一入口,
     * 本层是它唯一的调用者(见契约 §2 的分层图)。
     */
    Encoder_Update();

    totL = Encoder_GetTotal(ENC_LEFT);
    totR = Encoder_GetTotal(ENC_RIGHT);

    /*
     * 用**累计量相减**得到"这段该消费多少", 而不是直接读 Encoder_GetDelta()。
     *
     * 为什么: 增量是缓存, 同一份增量在多次读取中保持不变。若直接用
     * delta 累加, 一旦本函数被调用两次(例如某条诊断分支又调了一次),
     * 同一段位移就被加了两次 —— 里程虚增, 且只在那条分支生效时才出现,
     * 是典型的"偶发且不可复现"的 bug。
     * 累计量相减天然幂等: 上次消费到哪儿记下来了, 再来一次差值是 0。
     */
    dL = totL - s_consumedLeft;
    dR = totR - s_consumedRight;

    now  = Tick_GetMs();
    dtMs = (s_hasLastMs != 0U) ? (uint32_t)(now - s_lastMs) : 0U;

    /*
     * 同一毫秒内的重复调用 = 明确的重复消费, 直接返回。
     *
     * 为什么还要看时间而不只看"增量是否为 0": 车停着不动时增量同样是 0,
     * 但那是**真实的一个控制周期**, 必须让停滞计数往前走, 否则"编码器
     * 线掉了"永远检测不出来(增量永远是 0, 早退就永远进不了停滞分支)。
     * 时间差是唯一能区分"重复调用"和"车停着"的判据。
     */
    if ((dL == 0) && (dR == 0) && (dtMs == 0U)) {
        return;
    }

    dSum = dL + dR;

#if (ODO_SINGLE_WHEEL_FALLBACK != 0)
    /*
     * ===== 单轮兜底: 把 dSum 换成"单路 x 2" =====
     *
     * 为什么改 dSum 而不是在上面改 dL/dR:
     *   dL/dR 还要用于停滞判据(任一非 0 就算在动)与串口观测。
     *   若把坏的那一路也伪造出数, "命令前进却无计数"的掉线检测就
     *   永远发现不了 —— 那是拿一个新盲区换一个旧问题。
     *   只替换"换算用"的和, 观测面保持真实。
     *
     * 只在**前方位移**语义下成立: 直线两轮位移相同 -> x2 正确;
     *   原地转向时两路幅值都够大 -> 不会进入兜底(见 Odo_SingleDecide)。
     */
    {
        uint32_t dtQuiet = (s_quietHasLast != 0U) ? (uint32_t)(now - s_quietLastMs) : 0U;

        (void)Odo_SingleUpdateQuiet(dL, dtQuiet, &s_quietMsLeft);
        (void)Odo_SingleUpdateQuiet(dR, dtQuiet, &s_quietMsRight);
        s_quietLastMs  = now;
        s_quietHasLast = 1U;

        Odo_SingleDecide(dtQuiet);

        if (s_singleValid != 0U) {
            dSum = (s_singleSide == (uint8_t)ENC_LEFT) ? (dL * 2) : (dR * 2);
        }
    }
#endif

    /*
     * ⚠️ 停滞判据必须看"**任何一个轮子**有没有转", 而不是"两轮合计"。
     *
     * 为什么不能用 dSum: 原地转向时左轮 +d、右轮 -d, 合计**恒为 0**。
     * 若拿 dSum 判断是否停滞, 那么一次正常的两秒原地转向(直角弯的
     * PIVOT 段)会被判成"200ms 一个计数都不来" -> 不健康 -> 下一个接近段
     * 立刻降级成时间控制。这和制动 300ms 那个缺陷是同一个病的两种长相:
     * **里程为零 != 轮子没动**。里程取两轮平均(原地转为 0)是对的,
     * 但"有没有在动"必须看每一轮各自的位移。
     *
     * 代价: 原地转向时 s_everMoved 也会置位, 这是符合语义的 ——
     * 轮子确实转过, 之后若命令前进而计数全无, 就该报警。
     */
    if ((dL != 0) || (dR != 0)) {
        s_stallPeriods = 0;
        s_everMoved    = 1U;
    } else if (Odo_IsCommandedMoving() != 0U) {
        /*
         * 只有"我们命令它在动, 它却一个计数都不来"才算停滞。
         * 命令为 0(我们让它停)时这一支不进来, 停滞计数保持 0 ——
         * 见 Odometer_NotifyCommanded() 的说明。
         *
         * 这一分支的严格条件很关键: 若写成"命令为 0 就清零"而不判断
         * 是否命令在动, 那么"命令前进但编码器断线"永远不会累加停滞,
         * 掉线就再也测不出来了 —— 那就把要修的病换成了另一种病。
         */
        if (s_stallPeriods < 0xFFU) {
            s_stallPeriods++;
        }
    } else {
        /* 命令停着: 静止是预期的, 不累计, 且把旧的累计清掉 */
        s_stallPeriods = 0;
    }

    s_sumCounts += dSum;

    /*
     * ---- 速度 ----
     * 单位换算的巧合: 1um / 1ms 恰好等于 1mm/s。
     *   dUm[um] / dtMs[ms] = (dUm/1000)mm / (dtMs/1000)s = dUm/dtMs mm/s
     * 所以这里不需要再乘 1000, 少一次乘法也少一处出错机会。
     */
    if (dtMs > 0U) {
        int32_t rawMmS = Odo_DivRound((int64_t)dSum * (int64_t)ODO_WHEEL_CIRC_UM,
                                      ODO_DEN_COUNTS) / (int32_t)dtMs;

        /*
         * 一阶低通。只在 dtMs > 0 时更新: dtMs == 0 说明这一拍没有
         * 有效时间基准(同一毫秒内), 拿它做除法就是除零。
         *
         * ⚠️ 整数低通有一个必须显式处理的陷阱: **它不一定能收敛到 0**。
         *   |raw - old| < 4 时 (raw-old)/4 四舍五入成 0, 于是 old 永远
         *   停在那儿。实测: 从 1020 衰减到 1 就不动了, 车明明停了,
         *   串口 dist 不动但速度恒为 1mm/s。危害不只是显示难看 ——
         *   "车被卡住/编码器掉线"这类判据都靠速度是否归零, 残留 1
         *   会让它们永久失效。
         *   所以这里保证: 只要还没到目标值, 每拍至少挪 1 个单位。
         *   慢是慢了点(最多 ODO_SPEED_FILTER_DIV 拍), 但一定能到。
         */
        int32_t step = Odo_DivRound((int64_t)(rawMmS - s_speedMmS),
                                    ODO_SPEED_FILTER_DIV);

        if ((step == 0) && (rawMmS != s_speedMmS)) {
            step = (rawMmS > s_speedMmS) ? 1 : -1;
        }
        s_speedMmS += step;
    }

    /*
     * 消费进度与时间基准都要推进 —— 即使本拍位移为 0。
     * 若不推进 s_lastMs, 下一拍的 dt 会累积成两拍的总时长, 速度被算成
     * 一半, 速度环会因此把占空比抬高。
     */
    s_consumedLeft  = totL;
    s_consumedRight = totR;
    s_lastMs        = now;
    s_hasLastMs     = 1U;
}

int32_t Odometer_GetMm(void)
{
    /*
     * 只在读出时做一次除法(分子里已经乘好周长)。
     * 分母是"两轮 x 一圈计数 x 1000 x 1000", 一次除完, 没有中间截断。
     *
     * ===== 2026-11-09: 让 s_scale 真正参与换算 =====
     * 原来这里只乘周长、不乘 s_scale, 于是 Odometer_SetScale() 写了等于
     * 没写(死代码), 现场只能靠改 ODO_WHEEL_CIRC_UM 或 ENC_GEAR_RATIO
     * 来校准 —— 那两个数会连带污染速度换算与单元测试。
     *
     * 现在分子多乘一个 s_scale(千分比, 1000 = 1.0x), 分母多乘 1000。
     * 标定方式: Odometer_SetScale((实走毫米 * 1000) / 读数毫米)。
     * 本例: 实走 1000mm 读 868 -> 1000*1000/868 = 1152。
     *
     * 溢出核算: s_sumCounts 上限约 ±2.1e9,
     *   2.1e9 * 204203 * 1152 ≈ 4.9e17 < int64 上限 9.2e18, 安全。
     * 分母核算(重要, 曾经踩过): 分母 = ODO_DEN_COUNTS_MM * 1000。
     *   实车 ENC_GEAR_RATIO=22 时是 1.936e9, 看着还能塞进 int32;
     *   但单元测试用 -DENC_GEAR_RATIO=30 编译, 分母变成 2.64e9,
     *   写成 (int32_t)(...) 会**运行期整数溢出断言炸掉**。
     *   所以 Odo_DivRound 的分母已经改成 int64_t, 这里也**不许**再强转
     *   回 int32 —— 两个口径必须都是 64 位。
     */
    return Odo_DivRound((int64_t)s_sumCounts * (int64_t)ODO_WHEEL_CIRC_UM *
                            (int64_t)s_scale,
                        (int64_t)ODO_DEN_COUNTS_MM * 1000L);
}

int32_t Odometer_GetCounts(void)
{
    /*
     * 两轮平均后的等效计数。
     * 这里除 2 是"向零截断"(C 语义): 倒车时负数会朝 0 偏, 也就是
     * 倒车里程系统性偏小半个计数(0.077mm)。GetMm 走的是未除 2 的和,
     * 不受影响 —— 只有这个供调试观察的计数口径有这半个计数的量化误差。
     */
    return s_sumCounts / 2;
}

void Odometer_Mark(void)
{
    /* 就一行: 记下当前计数和。转成微米再记会引入一次舍入, 不必要 */
    s_markSumCounts = s_sumCounts;
}

int32_t Odometer_SinceMm(void)
{
    /* 与 Odometer_GetMm() 同一口径, 必须同样带 s_scale ——
     * 直角弯的接近段判据 CT_APPROACH_MM 就吃这个返回值。 */
    return Odo_DivRound((int64_t)(s_sumCounts - s_markSumCounts) *
                            (int64_t)ODO_WHEEL_CIRC_UM * (int64_t)s_scale,
                        (int64_t)ODO_DEN_COUNTS_MM * 1000L);
}

int32_t Odometer_SinceCounts(void)
{
    return (s_sumCounts - s_markSumCounts) / 2;
}

int16_t Odometer_GetSpeedMmS(void)
{
    return Odo_ClampToInt16(s_speedMmS);
}

uint8_t Odometer_IsHealthy(void)
{
    /*
     * 判据一: 编码器层自己说不可信(有异常跳变)。
     */
    if (Encoder_IsHealthy() == 0U) {
        return 0U;
    }

    /*
     * 判据二: 曾经动过, 而且**我们命令它在动**, 却连续 ODO_STALL_PERIODS
     * 个周期里程一个计数都没变。
     *
     * 三个条件缺一不可, 每一个都对应一种真实故障/误判:
     *
     *   s_everMoved   —— 上电后车还没起步、比赛结束停在原地, 计数本来
     *                    就不会变。要求"动过"才判, 避免一上电就报故障。
     *   s_commandedMoving —— **本轮修复新增**。车是我们自己命令停着的
     *                    (直角弯制动 300ms、丢线停车、模式切换的停顿),
     *                    计数不变是**正确行为**, 不是故障。
     *                    少了这一条, 直角弯每轮都会在制动结束时读到
     *                    "不健康" -> 接近段锁死成时间控制 -> V5 白做。
     *   s_stallPeriods >= 门限 —— 真的持续了足够久。短暂抖动(轮子刚好
     *                    卡在一个计数边界上、地面有脏东西)不至于立刻降级。
     *
     * 仍未覆盖的盲区(诚实登记, 见交付报告):
     *   - 编码器从上电起就是坏的(从没产生过计数) -> s_everMoved 一直是 0,
     *     这里发现不了。要覆盖它需要一个"上电自检"流程, 超出本层职责。
     *   - 命令前进但**打滑**(轮子空转/被抬起): 计数照样在涨, 里程是假的,
     *     但健康判据看不出来 —— 它只能发现"该动没动", 发现不了"动了但
     *     不是真位移"。
     *   - 命令前进但实际在**倒着走**(H 桥接线反了): 计数在变, 本层认为
     *     健康, 只是里程符号错了。这类错误只能靠接线表 §6.1 的人工验证。
     */
    if ((s_everMoved != 0U) &&
        (Odo_IsCommandedMoving() != 0U) &&
        (s_stallPeriods >= (uint8_t)ODO_STALL_PERIODS)) {
        return 0U;
    }

    return 1U;
}

/*
 * 汇报"本控制周期我们命令电机怎么动" (2026-11-04 跨层修复)。
 *
 * 调用点: main.c 每周期在 Odometer_Update() **之前**调一次, 传本周期
 * Drive 层实际写下去的左右速度(-100~+100)。全 0 表示"我们让它停"。
 *
 * 为什么放在 Update() 之前: Update() 里要用这个标志决定本拍的停滞计数
 * 走哪一条分支。放在之后, 本拍就会用上一拍的命令去判 —— 制动开始那一拍
 * 会先多计一个停滞周期, 虽然 1 拍不影响结论, 但"判据依赖上一拍的输入"
 * 是那种最难查的隐式耦合, 没必要留。
 *
 * 为什么用"任一非 0 就算在动"而不是要求两侧都非 0: 原地转向(左 +55 /
 * 右 -55)时两侧都非 0, 算在动; 急弯里内轮可能是 0 而外轮在转, 也算在动;
 * 只有 Drive 层给的左右都严格为 0 才是"命令停车"。等价于
 * "Drive 层这次没让任何一个轮子转"。
 *
 * ⚠️ 传进来的应该是**指令值**, 不是编码器测出来的值。若传实测值,
 * 这个接口就变成了"用结果验证结果", 掉线时实测恒 0 -> 永远算命令停车
 * -> 永远不报故障, 修复本身就成了新的盲区。
 */
void Odometer_NotifyCommanded(int16_t leftSpeed, int16_t rightSpeed)
{
    s_hasCommand      = 1U;
    s_commandedMoving = ((leftSpeed != 0) || (rightSpeed != 0)) ? 1U : 0U;

    /*
     * 命令停下的那一刻立即清零停滞计数, **不等下一次 Update**。
     *
     * 为什么: 制动开始的这一帧, 上一拍可能已经攒了 35 个停滞周期
     * (比如车本来就快停了)。若等 Update 再清, 这一帧 CornerTurn 若
     * 在 Update 之前读 IsHealthy()(它确实会读), 就会看到 36 而不是 0 ——
     * 门限 40 的情况下还差 4 拍就误判。清零要写在"命令变化"这一侧,
     * 判据才是确定的。
     */
    if (s_commandedMoving == 0U) {
        s_stallPeriods = 0;
    }
}

void Odometer_Reset(void)
{
    s_sumCounts     = 0;
    s_markSumCounts = 0;
    s_speedMmS      = 0;
    s_stallPeriods  = 0;
    s_everMoved     = 0;

    /*
     * Reset 不等于"重新对齐硬件": Encoder 的累计量继续走。
     * 这里把消费基准直接对齐到当前值, 这样 Reset 之后的第一拍
     * 不会把 Reset 之前的计数补加进来(否则里程会在 Reset 后立刻跳一下)。
     */
    s_consumedLeft  = Encoder_GetTotal(ENC_LEFT);
    s_consumedRight = Encoder_GetTotal(ENC_RIGHT);

    /*
     * Reset 不动 s_commandedMoving / s_hasCommand: 它们是**活动状态**,
     * 每周期由调用方刷新, 不存在"残留脏值"的问题 —— 保留它反而更贴近
     * 现实(Reset 发生在跑车中途, 这一拍电机确实还在按刚才的命令转)。
     * 只有 Init 才需要把它们打回未汇报态(见 Init 里的说明)。
     */
#if (ODO_SINGLE_WHEEL_FALLBACK != 0)
    Odo_SingleWheelReset();
#endif

    s_lastMs    = Tick_GetMs();
    s_hasLastMs = 1U;
}

/* ============ 里程校正系数 ============ */

uint8_t Odometer_GetSingleWheelMode(void)
{
#if (ODO_SINGLE_WHEEL_FALLBACK != 0)
    if (s_singleValid == 0U) {
        return 0U;
    }
    return (s_singleSide == (uint8_t)ENC_LEFT) ? 1U : 2U;
#else
    return 0U;
#endif
}

int32_t Odometer_GetScale(void)
{
    return s_scale;
}

void Odometer_SetScale(int32_t scale)
{
    if (scale <= 0L) {
        scale = ODO_SCALE_DEFAULT;
    }
    s_scale = scale;
}

void Odometer_ResetScale(void)
{
    s_scale = ODO_SCALE_DEFAULT;
}
