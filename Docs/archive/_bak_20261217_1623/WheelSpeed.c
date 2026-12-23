#include "WheelSpeed.h"
#include "Encoder.h"
#include "Odometer.h"     /* 只为拿 ODO_WHEEL_CIRC_UM, 保证轮径只有一个事实源 */
#include "Tick.h"

/*
 * 左右轮速度闭环实现 (PI, 默认关闭)
 * =================================================================
 * 本层是**纯计算层**: 吃进"目标速度(-100~+100)", 吐出"修正后的速度",
 * 自己不碰电机、不碰传感器、不碰定时器。这样它能在主机端用桩完整测试,
 * 也能随时被拔掉而不影响其它任何一层。
 *
 * 三条必须先想清楚的设计约束:
 *
 *   1) 关闭时必须**逐位透传**, 不许夹取、不许死区补偿、不许改符号。
 *      `*outL = tgtL` 就是全部。这是"可回退性"的物理保证 ——
 *      -DWS_ENABLE_DEFAULT=0 编出来的固件, 必须与 V4 的驱动通路
 *      完全等价, 否则"关掉速度环再试一次"这个排障手段就失效了:
 *      你会分不清"变好了"是因为关掉了速度环, 还是因为透传时顺手
 *      改了别的东西。
 *      特别注意: 透传时**不能**顺手做 ±100 限幅。Drive 层自己会限幅,
 *      在这一层再夹一次只会掩盖"上游给了 300"这个真问题。
 *
 *   2) 实测速度必须按**实际时间差**归一, 不能用固定 5ms。
 *      主循环抖动一拍到 7ms, 固定 5ms 算出的速度就高 40%, 速度环
 *      以为轮子跑太快, 把占空比压下去 —— 表现是"越跑越慢",
 *      而且电量越低越明显(打印耗时不变, 但实际速度变了)。
 *
 *   3) 目标与实测的**量纲不同**: 目标是占空比语义(-100~+100),
 *      实测是 mm/s。必须过 WS_SPEED_PER_UNIT 换算, 否则 PI 会拿
 *      "60" 和 "620" 直接相减, 误差大得离谱, 一开环就把占空比打满。
 *
 * =================================================================
 * 实测速度为什么在本层自己算, 而不直接用 Odometer_GetSpeedMmS()
 *
 *   Odometer 只给**两轮合计**的速度(它关心的是"车走了多远")。
 *   速度环要的是**左右各自**的速度 —— 左右电机特性不一致正是它要
 *   消除的东西, 拿合计值做反馈等于把这个差异平均掉, 环就白做了。
 *   所以本层直接读 Encoder_GetDelta(side), 自己按 dt 归一 + 低通。
 *
 *   ⚠️ 由此产生一条**调用顺序约束**: 推进 Encoder 增量缓存的
 *   Encoder_Update() 是由 Odometer_Update() 调的, 所以本函数必须排在
 *   Odometer_Update() **之后**。顺序反了不会崩、不会报警, 只是每个
 *   周期都拿上一周期的增量 —— 速度估计恒定滞后 5ms, 而滞后在闭环里
 *   会吃掉相位裕度, 表现为"开环后直道反而更晃"。本层无法自检
 *   (读到的始终是一个合法数值), 这条只能靠调用方保证, 已列入报告的
 *   盲区。
 * =================================================================
 */

/* ============ 1. 内部参数 ============ */

/* 实测速度低通: new = old + (raw - old) / DIV, 20ms 时间常数 */
#define WS_SPEED_FILTER_DIV     4

/* 输出限幅, 直接引用头文件里的宏, 不在本地另写一份数字 */
#define WS_CLAMP_LO             ((float)WS_OUT_MIN)
#define WS_CLAMP_HI             ((float)WS_OUT_MAX)

/* ============ 2. 内部状态 ============ */

static uint8_t  s_enabled = 0U;

/* PI 积分项, 单位: 占空比。保留小数, 否则 KI*err 每拍 <1 时永远积不起来 */
static float    s_integral[2] = { 0.0f, 0.0f };

/* 实测轮速(mm/s), 已低通 */
static int32_t  s_actual[2] = { 0, 0 };

/* 观测缓存 */
static int16_t  s_targetMmS[2] = { 0, 0 };
static int16_t  s_output[2]    = { 0, 0 };

/* 时间基准 */
static uint32_t s_lastMs    = 0U;
static uint8_t  s_hasLastMs = 0U;

/* ============ 3. 内部工具 ============ */

static float WS_Clamp(float v, float lo, float hi)
{
    if (v > hi) {
        return hi;
    }
    if (v < lo) {
        return lo;
    }
    return v;
}

static int16_t WS_ClampToInt16(int32_t v)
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
 * 目标速度(占空比语义) -> mm/s。
 *
 * 用 32 位整数中转: tgt 最大 100, 乘 700 只有 70000, 不会溢出。
 * 这里不用 float 是因为映射是线性的、整数除法足够; 小数尾数交给
 * 积分项去补, 不该在换算里凭空造一个非线性。
 */
static int16_t WS_TargetToMmS(int16_t tgt)
{
    return (int16_t)(((int32_t)tgt * (int32_t)WS_SPEED_PER_UNIT) / 100);
}

/*
 * 单轮增量(计数) -> mm/s。
 *
 *   距离_um = delta x 轮周长_um / 一圈计数
 *   速度    = 距离_um / dt_ms   (1um/1ms == 1mm/s, 单位恰好抵消)
 *
 * 全用 int64 中转: delta 最坏 ±32767, 乘 204203 约 6.7e9, 超出 int32。
 * 正常跑车 delta 在 ±200 以内, 但毛刺没挡干净时也会进到这里 ——
 * 溢出在这里表现为"速度突然变成一个巨大的负数", 速度环会直接把
 * 占空比打到反方向, 比不补偿还危险。
 */
static int32_t WS_CountsToMmS(int32_t deltaCounts, uint32_t dtMs)
{
    int64_t um;

    if (dtMs == 0U) {
        return 0;
    }

    um = ((int64_t)deltaCounts * (int64_t)ODO_WHEEL_CIRC_UM) /
         (int64_t)ENC_COUNTS_PER_OUTPUT_REV;

    return (int32_t)(um / (int64_t)dtMs);
}

/*
 * 一阶低通的一步: 朝 raw 挪四分之一, 但**保证一定会走到**。
 *
 * 为什么要那个 step==0 的兜底:
 *   纯整数除法 (raw - cur)/4 在差值小于 4 时结果恒为 0, 于是 cur
 *   停在原地不动。车已经停下、raw 已是 0, cur 却永远卡在 1~3;
 *   串口上"车停了但速度还有 2mm/s", 而更重要的是: 速度环会
 *   据此认为轮子还在转, 持续给一个很小的负修正, 于是停车后
 *   电机被轻微反向驱动(听得到嗡嗡声, 长时间会发热)。
 *   每拍至少挪 1 个单位, 最多 4 拍就收敛到目标, 慢得可以忽略。
 */
static int32_t WS_FilterStep(int32_t cur, int32_t raw)
{
    int32_t diff = raw - cur;
    int32_t step = diff / WS_SPEED_FILTER_DIV;

    if ((step == 0) && (diff != 0)) {
        step = (diff > 0) ? 1 : -1;
    }
    return step;
}

/* ============ 4. 对外接口 ============ */

void WheelSpeed_Init(void)
{
    /*
     * 默认状态来自编译期宏 WS_ENABLE_DEFAULT (契约: 默认 0 = 透传)。
     * 用它而不是无条件 0, 这样 -DWS_ENABLE_DEFAULT=1 编出来的固件
     * 上电就是闭环状态, 不需要额外再调一次 SetEnabled。
     */
    s_enabled = (uint8_t)((WS_ENABLE_DEFAULT) ? 1U : 0U);

    WheelSpeed_Reset();
}

void WheelSpeed_SetEnabled(uint8_t en)
{
    uint8_t want = (en != 0U) ? 1U : 0U;

    if (want == s_enabled) {
        return;
    }

    /*
     * 切换时必须清积分, 否则"关掉跑一段再打开"会把关闭期间攒下的
     * 误差一次性释放 —— 车会突然窜一下。
     * 同时把时间基准重新对齐, 免得第一拍算出一个包含整段关闭期的 dt。
     */
    s_integral[0] = 0.0f;
    s_integral[1] = 0.0f;

    s_lastMs    = Tick_GetMs();
    s_hasLastMs = 1U;

    s_enabled = want;
}

uint8_t WheelSpeed_GetEnabled(void)
{
    return s_enabled;
}

void WheelSpeed_Update(int16_t targetLeft, int16_t targetRight,
                       int16_t *outLeft,  int16_t *outRight)
{
    uint32_t now;
    uint32_t dtMs;
    uint8_t  side;
    int16_t  tgt[2];
    int16_t  tgtMmS[2];
    int32_t  rawMmS[2];

    if ((outLeft == 0) || (outRight == 0)) {
        return;         /* 调用者违约; 宁可什么都不做, 也不要解引用空指针 */
    }

    tgt[0] = targetLeft;
    tgt[1] = targetRight;

    now  = Tick_GetMs();
    dtMs = (s_hasLastMs != 0U) ? (uint32_t)(now - s_lastMs) : 0U;
    s_lastMs    = now;
    s_hasLastMs = 1U;

    /*
     * 两侧一起把增量换算成速度。dtMs == 0(同一毫秒内重复调用)时
     * 不能做除法, 这一拍沿用上一拍的实测值 —— 宁可少更新一次,
     * 也不要制造一个 inf/0 的速度去驱动积分。
     */
    for (side = 0U; side < 2U; side++) {
        tgtMmS[side] = WS_TargetToMmS(tgt[side]);
        rawMmS[side] = (dtMs > 0U)
                     ? WS_CountsToMmS((int32_t)Encoder_GetDelta(side),
                                      dtMs)
                     : s_actual[side];

        if (dtMs > 0U) {
            s_actual[side] += WS_FilterStep(s_actual[side], rawMmS[side]);
        }
        s_targetMmS[side] = tgtMmS[side];
    }

    /*
     * ===== 关闭: 严格透传 =====
     * 观测缓存已经填好(串口要看 tgt/act/out), 但**输出**就是入参本身,
     * 一位都不变。这里刻意不做限幅, 见文件头约束 1)。
     */
    if (!s_enabled) {
        s_output[0] = targetLeft;
        s_output[1] = targetRight;
        *outLeft    = targetLeft;
        *outRight   = targetRight;
        return;
    }

    /* ===== 开启: 按实测轮速做 PI ===== */
    for (side = 0U; side < 2U; side++) {
        float err;
        float out;

        /*
         * 误差 = 目标 - 实测, 两边都是 mm/s。
         * 若拿 tgt(占空比) 减 act(mm/s), 量纲不一致, 误差会被放大一百倍,
         * 一开环就把占空比打满 —— 这是本层最容易犯的错。
         */
        err = (float)tgtMmS[side] - (float)s_actual[side];

        /*
         * out = tgt + KP*err + I
         * 基准用**目标原值 tgt**(占空比语义): 速度环是在"驾驶员给的
         * 占空比"上做微调, 不是把它替换成一个绝对量。这样即使编码器
         * 完全失效(实测恒 0), 输出最坏也只是 tgt + KP*tgtMmS(被限幅),
         * 车还能按原速跑, 不会彻底失控。
         */
        out = (float)tgt[side] + ((float)WS_KP * err) + s_integral[side];

        out = WS_Clamp(out, WS_CLAMP_LO, WS_CLAMP_HI);

        /*
         * 积分: 先累加再限幅。
         *
         * 顺序不能反。若先按"输出未饱和才积分"做条件积分, 需要额外的
         * 饱和标志; 而限幅积分(把 I 夹在 ±WS_I_LIMIT 内)更朴素、更好测,
         * 且契约 §3.3 只要求"不超 WS_I_LIMIT"。代价是深度饱和时积分
         * 会顶在限幅上, 退饱和慢一点, 但 WS_I_LIMIT 只有 25, 这点超调
         * 在 5ms 环里看不出来。
         */
        s_integral[side] += (float)WS_KI * err;
        s_integral[side] = WS_Clamp(s_integral[side],
                                    -(float)WS_I_LIMIT, (float)WS_I_LIMIT);

        s_output[side] = (int16_t)out;

        if (side == (uint8_t)ENC_LEFT) {
            *outLeft  = (int16_t)out;
        } else {
            *outRight = (int16_t)out;
        }
    }
}

int16_t WheelSpeed_GetTargetMmS(uint8_t side)
{
    if (side > (uint8_t)ENC_RIGHT) {
        return 0;
    }
    return s_targetMmS[side];
}

int16_t WheelSpeed_GetActualMmS(uint8_t side)
{
    if (side > (uint8_t)ENC_RIGHT) {
        return 0;
    }
    return WS_ClampToInt16(s_actual[side]);
}

int16_t WheelSpeed_GetOutput(uint8_t side)
{
    if (side > (uint8_t)ENC_RIGHT) {
        return 0;
    }
    return s_output[side];
}

void WheelSpeed_Reset(void)
{
    s_integral[0] = 0.0f;
    s_integral[1] = 0.0f;

    s_actual[0] = 0;
    s_actual[1] = 0;

    s_targetMmS[0] = 0;
    s_targetMmS[1] = 0;
    s_output[0]    = 0;
    s_output[1]    = 0;

    s_lastMs    = Tick_GetMs();
    s_hasLastMs = 1U;

    /*
     * 故意**不清** s_enabled: Reset 的语义是"清积分与内部状态",
     * 不是"关掉速度环"。若连开关一起清, 上层在模式切换处调一次 Reset
     * 就会悄悄把速度环关掉, 而串口上 Enabled 显示 0 时没人会想到
     * 是 Reset 干的。
     */
}
