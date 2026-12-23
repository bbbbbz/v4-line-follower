#include "SpeedLoop.h"
#include "Motor.h"
#include "Encoder.h"
#include "Odometer.h"       /* 只为拿轮周长, 保证全工程只有一个事实源 */
#include "Serial.h"
#include "TurnCtl.h"  /* V2: 转弯期间它要独占电机, 本模块必须让路 */

/*
 * 编译期自检: 速度环的上限必须 <= 电机层的绝对上限。
 * 若有人把 SL_MAX_PWM 改到 240 而 Motor 仍限 175, 这里直接编译失败,
 * 而不是等到实车上发现"改了没反应"才发现"限幅没生效"。
 *
 * V9P02: 比较对象从 MOTOR_PWM_LIMIT 改成 MOTOR_PWM_ABS_MAX。
 * MOTOR_PWM_LIMIT 现在只代表旧 0~100 百分比通路的满量程(130),
 * 速度闭环走的是 Motor_SetPwmRaw 直给 PWM 那条路, 上限是 ABS_MAX。
 */
#if (SL_MAX_PWM > MOTOR_PWM_ABS_MAX)
#error "SL_MAX_PWM 不能大于 MOTOR_PWM_ABS_MAX (会被 Motor 层砍掉)"
#endif
#if (SL_PWM_PERIOD != MOTOR_PWM_RAW_PERIOD)
#error "SL_PWM_PERIOD 必须等于 MOTOR_PWM_RAW_PERIOD, 否则占空比换算会错"
#endif
/*
 * V9P01: 起步 kick 允许突破持续上限(SL_MAX_PWM), 但不能突破 Motor 层的
 * 绝对上限, 否则会在 Motor_MagToCompare 里被悄悄砍掉 —— 表现是
 * "kick 好像没生效", 极难查。
 */
#if (MOTOR_PWM_ABS_MAX < MOTOR_PWM_LIMIT)
#error "MOTOR_PWM_ABS_MAX 必须 >= MOTOR_PWM_LIMIT, 否则持续驱动会被误砍"
#endif
#if (SL_KICK_PWM_MAX > MOTOR_PWM_ABS_MAX)
#error "SL_KICK_PWM_MAX 不能大于 MOTOR_PWM_ABS_MAX (会被 Motor 层砍掉)"
#endif
#if (SL_KICK_PWM > SL_KICK_PWM_MAX)
#error "SL_KICK_PWM 不能大于 SL_KICK_PWM_MAX (起步就顶格了, 阶梯没有意义)"
#endif

/*
 * ============================ 速度闭环实现 ============================
 *
 * 代码结构和头文件的说明一一对应:
 *   1. 采样: 读硬件编码器 CNT (左 TIM4 / 右 TIM3, 经 Encoder_ReadRawCount), 差分 -> 计数/10ms
 *   2. 换算: 目标 -100~+100 -> 计数/10ms; 计数 -> mm/s (给文档和串口)
 *   3. PID : 增量式, 左右各一套状态
 *   4. 输出: Motor_SetPwmRaw(), 内部还有一道 130 的硬限幅
 *
 * 全部是整数运算, 原因见头文件第四节: 本工程 Flash 只剩 5KB 余量,
 * 再链接一套软浮点会直接超 4KB 链接失败。
 *
 * Q8 的含义: 速度/PID 输出都左移 8 位保存, 即 1 个 Q8 单位 = 1/256。
 * 例如 s_uQ8 = 90*256 = 23040 表示当前占空比 90。
 *
 * 这里刻意**不调用** Encoder_Update()。
 * 原因: Encoder_Update() 是里程层的"消费"动作, 一个控制周期只能有一个人调,
 * 而且它会把增量缓存推进一格。速度环如果也去调, 里程层就会丢计数。
 * 本模块直接读硬件 CNT, 用自己的 lastCnt 做差分, 与里程层互不干扰。
 * ====================================================================
 */

/* ============================== 内部状态 ============================== */

static uint8_t  s_inited   = 0U;
static uint8_t  s_mode     = SL_MODE_OFF;
static uint8_t  s_msDiv    = 0U;      /* 1ms -> 10ms 的分频计数 */
static uint8_t  s_stall    = 0U;      /* 堵转锁死标志 */
static uint16_t s_stallCnt = 0U;
static uint8_t  s_suspended = 0U;     /* PT 占用期间挂起, 结束后清 PID 再恢复 */
static uint8_t  s_outHold   = 0U;     /* 刹车期间暂停输出(速度环仍开着) */

/* 编码器上一次的硬件计数 */
static uint16_t s_lastCnt[2] = { 0U, 0U };

/* 实测速度(Q8 计数/10ms, 已低通) */
static int32_t  s_actualQ8[2] = { 0, 0 };

/* 增量式 PID 的状态: u 是"当前占空比(Q8)", e1/e2 是前两次误差(Q8) */
static int32_t  s_uQ8[2]  = { 0, 0 };
static int32_t  s_e1Q8[2] = { 0, 0 };
static int32_t  s_e2Q8[2] = { 0, 0 };

/* 目标/输出/误差, 供串口观察 */
static int16_t  s_target[2] = { 0, 0 };
static int16_t  s_pwm[2]    = { 0, 0 };
static int16_t  s_err[2]    = { 0, 0 };

/* 运行时 PID 参数(放大 100 倍, 初值来自头文件宏, 串口 vk 可改) */
static int32_t  s_kp100 = SL_KP_X100;
static int32_t  s_ki100 = SL_KI_X100;
static int32_t  s_kd100 = SL_KD_X100;

/* 前馈强度倍率(百分比, 0~200), 初值 0 = 前馈关闭(对齐 V1.11 现状)。
 * 串口 vf 命令可改; 不进任何 reset 路径, 发车后保持。 */
static int16_t  s_ffScale = 0;

/* ===== 起步 kick 状态 (见 SpeedLoop.h 的说明) =====
 * V9P01: 从"只给左轮"改成左右各一套。原因: 2026-11-28 实车日志里
 * 右轮同样出现 pwm=130 而 act=0 —— 两个轮子都会被地面静摩擦卡住。 */
#if (SL_KICK_EN != 0)
static uint8_t  s_kick[2]      = { 0U, 0U };  /* 1 = 本拍由 kick 接管输出 */
static uint8_t  s_kickArm[2]   = { 0U, 0U };  /* 连续"没动"的拍数 */
static uint8_t  s_kickDir[2]   = { 0U, 0U };  /* 1 = 正转, 2 = 反转, 0 = 未定 */
static uint16_t s_kickTicks[2] = { 0U, 0U };  /* kick 已持续拍数 */
static uint16_t s_kickCount    = 0U;          /* 本轮累计触发次数(串口 kck=) */
#endif

/* ============================== 小工具 ============================== */

static int32_t SL_ClampI32(int32_t v, int32_t lo, int32_t hi)
{
    if (v > hi) {
        return hi;
    }
    if (v < lo) {
        return lo;
    }
    return v;
}

static int16_t SL_ClampI16(int32_t v, int32_t lo, int32_t hi)
{
    if (v > hi) {
        return (int16_t)hi;
    }
    if (v < lo) {
        return (int16_t)lo;
    }
    return (int16_t)v;
}

static int32_t SL_AbsI32(int32_t v)
{
    return (v < 0) ? -v : v;
}

/* Q8 -> 整数, 四舍五入(避免截断让 sla 系统性偏小 1) */
static int16_t SL_Q8ToInt(int32_t q8)
{
    if (q8 >= 0) {
        return (int16_t)((q8 + 128) / 256);
    }
    return (int16_t)((q8 - 128) / 256);
}

/*
 * 起步前馈: 给一个接近工作点的初始占空比(Q8)。
 *
 * 增量式 PID 的 u 从 0 开始, 而电机在 u 小于死区时根本不转,
 * 误差一直存在, 只能靠积分慢慢顶上去 —— 表现就是"发了目标, 车愣一下"。
 * 前馈把 u 直接放到工作点附近, PID 只做微调。
 *
 *   u_ff = FF_BIAS + FF_GAIN * |target|
 *
 * 两个常数都是放大 100 倍保存的: 1800/100 = 18, 240/100 = 2.4。
 */
static int32_t SL_FeedForwardQ8(int16_t target)
{
#if (SL_FF_ENABLE != 0)
    int32_t mag;
    int32_t pwm100;

    if (target == 0) {
        return 0;
    }

    mag = (target > 0) ? (int32_t)target : -(int32_t)target;
    pwm100 = (int32_t)SL_FF_BIAS_X100 + ((int32_t)SL_FF_GAIN_X100 * mag);

    /* 乘运行时倍率 (0=关, 100=原值, 200=加倍); 先乘再限幅, 避免低倍率时被提前砍平 */
    pwm100 = (pwm100 * (int32_t)s_ffScale) / 100;

    /* 前馈本身也不许超过安全上限 */
    pwm100 = SL_ClampI32(pwm100, 0, (int32_t)SL_MAX_PWM * 100);

    return (target > 0) ? ((pwm100 * 256) / 100) : -((pwm100 * 256) / 100);
#else
    (void)target;
    return 0;
#endif
}

/* 清一侧的 PID 历史; preload != 0 时把 u 放到前馈工作点 */
static void SL_ResetSidePid(uint8_t side, uint8_t preload)
{
    s_e1Q8[side] = 0;
    s_e2Q8[side] = 0;
    s_err[side]  = 0;

    if (preload != 0U) {
        s_uQ8[side] = SL_ClampI32(SL_FeedForwardQ8(s_target[side]),
                                  -((int32_t)SL_MAX_PWM * 256),
                                  (int32_t)SL_MAX_PWM * 256);
    } else {
        s_uQ8[side] = 0;
    }
}

/*
 * 从"被 PT 挂起"状态恢复时的复位方式。
 *
 * ===== V9P04: 为什么不能用 SL_ResetSidePid(side, 1) 了事 =====
 * 增量式 PID 的 du 里有一项 Kp*(e - e1)。若 e1 清零, 恢复的第一拍
 * de 就等于整个误差本身:
 *
 *   转弯刚结束、车还没动: e = 13 计数 = 3328(Q8)
 *   du = Kp(2.0) * 3328 / 100 = 66 PWM
 *   前馈约 105, 合计 171 —— 比正常巡航的 105 多出 66 个 PWM 步进,
 *   表现为"每次转完弯车先猛窜一下再收回来", 而且这一窜正好发生在
 *   刚对准线、最需要稳住的时候, 很容易把车身甩出线外。
 *
 * 把 e1 预置成"当前误差", de 就是 0:
 *   du = Ki(0.35) * 3328 / 100 = 11 PWM, 前馈 105 => 116, 平顺接上。
 * dde 也会因为 e1==e 而变成 0, 不会额外冒出微分冲击。
 *
 * 只影响"PT 交接"这一个瞬间, 正常行驶每拍照旧累加。
 */
static void SL_ResumeSidePid(uint8_t side)
{
    int32_t tgtQ8 = ((int32_t)s_target[side]) << 8;

    SL_ResetSidePid(side, 1U);
    s_e1Q8[side] = tgtQ8 - s_actualQ8[side];
}

/* 把 s_pwm 真正写到 H 桥。Motor 层还会再限一次 MOTOR_PWM_ABS_MAX(240)。 */
static void SL_WriteMotor(void)
{
    Motor_SetPwmRaw(s_pwm[0], s_pwm[1]);
}

/* ============================== 采样 ============================== */

/*
 * 读两路硬件编码器, 算出这 10ms 的增量, 再做一阶低通。
 *
 * 为什么读 Encoder_ReadRawCount() 而不是 Encoder_GetDelta():
 *   Encoder_GetDelta() 是里程层按"5ms 主循环"推进的缓存, 速度环是 10ms,
 *   节拍对不上; 而且读它不会报错, 只会悄悄拿到半个周期的数据 ——
 *   表现是"速度读数只有实际的一半, PID 把占空比越推越高"。
 *   所以这里读的是硬件计数器原始值, 节拍完全由本模块自己掌握;
 *   但定时器归属(左 TIM4 / 右 TIM3)由 Encoder 模块统一维护,
 *   本模块不再直接碰 TIMx->CNT —— 否则换车改编码器定时器时会漏改这里,
 *   读出 Tick 的 CNT 被毛刺门限滤成 0, 左轮读数恒 0。
 */
static void SL_SampleEncoders(void)
{
    uint8_t side;

    for (side = 0U; side < 2U; side++) {
        uint16_t now = Encoder_ReadRawCount(side);
        int16_t  d;

        /*
         * 回绕安全: 先无符号相减再解释成有符号增量。
         * 65530 -> 5 得到 +11; 5 -> 65530 得到 -21。直接强转两个 16 位
         * 数再相减会把回绕算成 -65525, 速度瞬间变成巨大负数。
         */
        d = (int16_t)(uint16_t)(now - s_lastCnt[side]);
        s_lastCnt[side] = now;

        /* 毛刺: 丢线/电机火花造成的"物理上不可能"的跳变, 本拍按 0 */
        if ((d > (int16_t)SL_GLITCH_COUNTS) || (d < -(int16_t)SL_GLITCH_COUNTS)) {
            d = 0;
        }

        /* 方向翻转: 与里程层用同一组宏, 不许在这里另写一套符号约定 */
        if (side == 0U) {
#if (ENC_LEFT_INVERT != 0)
            d = (int16_t)(-d);
#endif
        } else {
#if (ENC_RIGHT_INVERT != 0)
            d = (int16_t)(-d);
#endif
        }

        /*
         * 一阶低通。编码器在 10ms 里只有几十个计数, 量化噪声 ±1 就是
         * ±21mm/s; 不滤的话 KD 项会被放大成电机啸叫。
         * 代价是引入约 20ms 滞后, 所以 KP 不能调得过分激进。
         *
         * 用整数移位实现: new = old + (raw - old) / 2^SHIFT。
         * 先左移 8 位再减, 保留 raw 的小数部分给下一次迭代。
         */
        s_actualQ8[side] += ((((int32_t)d) << 8) - s_actualQ8[side])
                            / (1 << SL_ACT_SHIFT);
    }
}

/* ============================== PID ============================== */

#if (SL_KICK_EN != 0)
/*
 * 起步 kick (stick-slip 补偿), 左右各一套。
 *
 * 返回值:
 *   1 = 本拍由 kick 接管, s_uQ8[side] / s_pwm[side] / s_err[side] 已写好
 *   0 = 本拍交回 PID 正常计算
 *
 * 关键点(都是踩过的坑):
 *   - 用**低通后**的 s_actualQ8 判断"动没动", 不用原始计数: 原始值单拍
 *     抖动大, 会把"轮子在原地颤"误判成"已经转起来", kick 提前退出。
 *   - kick 期间仍然维护 e1/e2 误差历史: 否则交接那一拍 de 会突然变成
 *     "当前误差 - 0", PID 给出一个巨大的增量, 车猛窜一下。
 *   - 交接时 u 直接降到 HANDOFF_PWM: 见头文件说明, 不降就会窜。
 *   - 目标换向必须全部重来: 上一个方向还没转完就反向, 拿旧状态判"动没动"
 *     会用错符号, kick 可能朝反方向踹。
 */
static uint8_t SL_Kick(uint8_t side, int32_t tgtQ8)
{
    int32_t act   = SL_AbsI32(s_actualQ8[side]);
    uint8_t dir   = (tgtQ8 > 0) ? 1U : 2U;
    int32_t kickPwm;
    int32_t e;

    /*
     * 目标太小就不踹。
     *
     * 理论依据: 踹一脚的后果是"直接从 0 窜到 40 counts/10ms", 对目标 5
     * 来说是严重超速, 反而更难控。这类低速段(转弯爬行 CT_CREEP /
     * 原地转向 FE_PIVOT_MIN)由 PID 自己顶。
     *
     * V9P01 把门限从 12 降到 6: base=72 时的巡航目标只有 9~10, 12 会让
     * kick 永远不触发(这就是上一版"起步完全没踹"的原因)。
     */
    if (SL_AbsI32(tgtQ8) < ((int32_t)SL_KICK_MIN_TARGET << 8)) {
        return 0U;
    }

    /* ---- 目标换向: 一切重来 ---- */
    if (dir != s_kickDir[side]) {
        s_kickDir[side]   = dir;
        s_kick[side]      = 0U;
        s_kickArm[side]   = 0U;
        s_kickTicks[side] = 0U;
    }

    /* ---- 已经转起来了 ---- */
    if (act >= ((int32_t)SL_KICK_RELEASE << 8)) {
        if (s_kick[side] != 0U) {
            /* kick 成功: 把 u 拉到维持值附近再交回去, 减小过冲 */
            s_uQ8[side] = (dir == 1U) ? ((int32_t)SL_KICK_HANDOFF_PWM * 256)
                                      : (-(int32_t)SL_KICK_HANDOFF_PWM * 256);
            s_pwm[side] = (dir == 1U) ? (int16_t)SL_KICK_HANDOFF_PWM
                                      : (int16_t)(-SL_KICK_HANDOFF_PWM);
        }
        s_kick[side]      = 0U;
        s_kickArm[side]   = 0U;
        s_kickTicks[side] = 0U;
        return 0U;              /* 本拍交回 PID */
    }

    /* ---- 没动: 累计确认, 不够拍数就让 PID 自己试 ---- */
    if (s_kick[side] == 0U) {
        if (s_kickArm[side] < 0xFFU) {
            s_kickArm[side]++;
        }
        if (s_kickArm[side] < (uint8_t)SL_KICK_ARM_TICKS) {
            return 0U;
        }
        s_kick[side]      = 1U;
        s_kickTicks[side] = 0U;
        s_kickCount++;
    }

    /* ---- kick 中: 阶梯加力, 上限是 ABS_MAX 级的尖峰而不是持续上限 ---- */
    kickPwm = (int32_t)SL_KICK_PWM
            + ((int32_t)s_kickTicks[side] / 4) * (int32_t)SL_KICK_STEP;
    if (kickPwm > (int32_t)SL_KICK_PWM_MAX) {
        kickPwm = (int32_t)SL_KICK_PWM_MAX;
    }

    s_uQ8[side] = (dir == 1U) ? (kickPwm * 256) : (-kickPwm * 256);
    s_pwm[side] = (int16_t)((dir == 1U) ? kickPwm : -kickPwm);

    /* 误差历史照常维护, 保证交接那一拍 PID 的 de/dde 连续 */
    e         = tgtQ8 - s_actualQ8[side];
    s_err[side]  = SL_Q8ToInt(e);
    s_e2Q8[side] = s_e1Q8[side];
    s_e1Q8[side] = e;

    s_kickTicks[side]++;
    if (s_kickTicks[side] >= (uint16_t)SL_KICK_MAX_TICKS) {
        /* 起不来: 放弃 kick, 交回 PID(会顶到 240, 由堵转保护兜底) */
        s_kick[side]      = 0U;
        s_kickArm[side]   = 0U;
        s_kickTicks[side] = 0U;
    }
    return 1U;
}

/* 目标归零时清 kick 状态, 下次起步重新判定 */
static void SL_KickReset(uint8_t side)
{
    s_kick[side]      = 0U;
    s_kickArm[side]   = 0U;
    s_kickDir[side]   = 0U;
    s_kickTicks[side] = 0U;
}
#endif  /* SL_KICK_EN */

/*
 * 单侧增量式 PID。
 *
 *   e  = 目标 - 实测              (Q8)
 *   du = KP*(e - e1) + KI*e + KD*(e - 2*e1 + e2)   (Q8 占空比)
 *   u += du
 *
 * 和位置式 PID 的区别: 这里没有单独的"积分项", u 本身就是历史积累。
 * 好处是不会因为积分饱和产生巨大的超调; 坏处是"目标为 0 时 u 不会自己
 * 归零", 所以下面有一条强制规则。
 */
static void SL_RunSidePid(uint8_t side)
{
    int32_t tgtQ8;
    int32_t e;
    int32_t de;
    int32_t dde;
    int32_t du;
    int32_t u;
    const int32_t uMax = (int32_t)SL_MAX_PWM * 256;

    /* 目标为 0: 强制输出 0, 清历史。见头文件"坑 1" */
    if (s_target[side] == 0) {
        s_uQ8[side]  = 0;
        s_e1Q8[side] = 0;
        s_e2Q8[side] = 0;
        s_err[side]  = 0;
        s_pwm[side]  = 0;
#if (SL_KICK_EN != 0)
        SL_KickReset(side);     /* 停车后下次起步重新判定卡不卡 */
#endif
        return;
    }

    tgtQ8 = ((int32_t)s_target[side]) << 8;

#if (SL_KICK_EN != 0)
    /*
     * 起步 kick: 左右各自独立判定。
     * 返回 1 表示本拍 kick 已经写好 s_uQ8 / s_pwm / s_err, 不必再跑 PID。
     */
    if (SL_Kick(side, tgtQ8) != 0U) {
        return;
    }
#endif

    e     = tgtQ8 - s_actualQ8[side];
    de    = e - s_e1Q8[side];
    dde   = e - (2 * s_e1Q8[side]) + s_e2Q8[side];

    s_err[side] = SL_Q8ToInt(e);

    /*
     * 三项分别除以 100: 增益是"放大 100 倍"的整数。
     * 先除再加, 避免 kp*de 这种乘积在三项都很激进时溢出 int32。
     */
    du = ((s_kp100 * de) / 100)
       + ((s_ki100 * e) / 100)
       + ((s_kd100 * dde) / 100);

    s_e2Q8[side] = s_e1Q8[side];
    s_e1Q8[side] = e;

    u = s_uQ8[side];

    /*
     * 条件积分(抗饱和):
     * 输出已经顶在上限、du 还想往上推时, 丢掉这一拍的增量。
     * 不做这一步, 车被墙挡住 1 秒, u 会冲到 130 并"记住"这个值,
     * 一松开就猛窜一下。
     */
    if (((u >= uMax) && (du > 0)) || ((u <= -uMax) && (du < 0))) {
        du = 0;
    }

    u += du;

    /* 第一道硬限幅: PID 输出绝不超过 MAX_PWM */
    u = SL_ClampI32(u, -uMax, uMax);

    /*
     * 最低运行占空比: 只在"输出方向与目标一致、且还没达到目标"时抬。
     * 不能无条件抬 —— 超速时 u 是负的(在刹车), 抬到 -30 会变成猛刹。
     */
    if ((s_target[side] > 0) && (u > 0) &&
        (u < ((int32_t)SL_PWM_MIN_RUN * 256)) &&
        (s_actualQ8[side] < tgtQ8)) {
        u = (int32_t)SL_PWM_MIN_RUN * 256;
    } else if ((s_target[side] < 0) && (u < 0) &&
               (u > -((int32_t)SL_PWM_MIN_RUN * 256)) &&
               (s_actualQ8[side] > tgtQ8)) {
        u = -((int32_t)SL_PWM_MIN_RUN * 256);
    }

    s_uQ8[side] = u;
    s_pwm[side] = SL_Q8ToInt(u);
}

/* 堵转检测: 有目标、输出顶满、连续 1.5 秒轮子不动 -> 锁死输出 */
static void SL_CheckStall(void)
{
    uint8_t stuck = 0U;
    uint8_t side;

    /*
     * 逐侧判定, 不是"两侧都不动"。
     * 只判整体的话, 一侧编码器坏了、另一侧正常时 moving=1, 永远不报警,
     * 坏的那一侧会一直顶在 130 上空转、发热、把车带偏。
     */
    for (side = 0U; side < 2U; side++) {
        if ((s_target[side] != 0) &&
            (SL_AbsI32(s_actualQ8[side]) <= 256) &&
            (SL_AbsI32(s_uQ8[side]) >= ((int32_t)(SL_MAX_PWM - 2) * 256))) {
            stuck = 1U;
        }
    }

    if (stuck != 0U) {
        if (s_stallCnt < 0xFFFFU) {
            s_stallCnt++;
        }
        if (s_stallCnt >= (uint16_t)SL_STALL_TICKS) {
            s_stall = 1U;
        }
    } else {
        s_stallCnt = 0U;
    }
}

/* ============================== 对外接口 ============================== */

void SpeedLoop_Init(void)
{
    /* 记录当前硬件计数: 否则第一拍会把"上电到现在的全部计数"当成增量 */
    s_lastCnt[0] = Encoder_ReadRawCount(0U);
    s_lastCnt[1] = Encoder_ReadRawCount(1U);

    s_actualQ8[0] = 0;
    s_actualQ8[1] = 0;
    s_pwm[0] = 0;
    s_pwm[1] = 0;
    s_target[0] = 0;
    s_target[1] = 0;
    s_err[0] = 0;
    s_err[1] = 0;

    s_kp100 = SL_KP_X100;
    s_ki100 = SL_KI_X100;
    s_kd100 = SL_KD_X100;

    s_stall = 0U;
    s_stallCnt = 0U;
    s_suspended = 0U;
    s_outHold = 0U;
    s_msDiv = 0U;

    SL_ResetSidePid(0U, 0U);
    SL_ResetSidePid(1U, 0U);

    s_inited = 1U;

    /* 默认开还是关, 由编译期宏决定。默认 0 = 与 V8.1 行为一致 */
    s_mode = (SL_ENABLE_DEFAULT != 0) ? SL_MODE_CLOSED : SL_MODE_OFF;
}

void SpeedLoop_Tick1ms(void)
{
    uint8_t side;

    if (s_inited == 0U) {
        return;
    }

    /* ---- 1) 1ms 分频到 10ms ---- */
    s_msDiv++;
    if (s_msDiv < (uint8_t)SL_PERIOD_MS) {
        return;
    }
    s_msDiv = 0U;

    /*
     * ---- 2) 测速 ----
     * 不论什么模式都采样: 这样从手动/PT 切回闭环时, actual 是最新的,
     * 不会拿一个几秒前的旧值去算第一拍 PID。
     */
    SL_SampleEncoders();

    if (s_mode == SL_MODE_OFF) {
        return;
    }

    /*
     * ---- 3) 刹车暂停: 只采样, 不写任何 CCR ----
     * 放在手动模式之前: 刹车必须能压过一切输出, 包括台架/手动。
     * 由 Drive_Brake() 置位, 下一次 Drive_SetWheel()/SetManualPwm() 清除。
     */
    if (s_outHold != 0U) {
        return;
    }

    /*
     * ---- 4) PT 精准转弯期间让路 ----
     * PT 有自己的串级 PID + 陀螺, 直接调 Motor_SetTorque。速度环若同时写
     * CCR, 两边会以 10ms 为周期互相覆盖, 表现是转弯一顿一顿、落点飘。
     * 这里只"不输出", 采样照做; PT 结束后清一次 PID 再恢复。
     *
     * ===== V9P04: 必须用 PT_OwnsMotor() 而不是 PT_IsActive() =====
     * PT 的路线表模式(PT_RouteStep)用的是另一套 s_rtActive, 原来这里只问
     * 手动模式, 于是路线表转弯时速度环照写不误 —— 日志里右轮一边被命令
     * 反转(-100)一边被写成正转(sla=+14), 4 秒才转 56°。
     * 现在两个模式都算"占用", 谁接管谁独占电机。
     */
    if (TurnCtl_IsTurning() != 0U) {
        s_suspended = 1U;
        /*
         * 把"上一次输出"清零。否则 [SL] 行会一直显示转弯前那个 slp=150,155,
         * 看起来像"速度环还在推", 排查时非常误导 —— 实际上这一拍一个字都没写。
         */
        s_pwm[0] = 0;
        s_pwm[1] = 0;
#if (SL_KICK_EN != 0)
        /*
         * 挂起期间把 kick 状态清掉。
         * 本函数在 PT 接管期间每 10ms 都会走到这里, 清的是"上一次的判定",
         * 幂等且无副作用。不清的话, 如果挂起前正好在数"没动"的拍数
         * (s_kickArm=1), 恢复后只差一拍就会提前踹一脚 —— 而那时车可能
         * 已经在线上了, 多踹一脚就是一次画龙。
         */
        SL_KickReset(0U);
        SL_KickReset(1U);
#endif
        return;
    }
    if (s_suspended != 0U) {
        s_suspended = 0U;
        /*
         * 用 SL_ResumeSidePid 而不是 ResetSidePid(.., 1):
         * 后者把 e1 清零, 恢复第一拍 de = 整个误差, 会多推 60+ PWM,
         * 车在"刚转完弯、刚对准线"的瞬间猛窜一下。详见函数注释。
         */
        SL_ResumeSidePid(0U);
        SL_ResumeSidePid(1U);
    }

    /* ---- 6) 堵转锁死 ---- */
    if (s_stall != 0U) {
        s_pwm[0] = 0;
        s_pwm[1] = 0;
        SL_WriteMotor();
        return;
    }

    /* ---- 7) 左右各跑一次 PID ---- */
    for (side = 0U; side < 2U; side++) {
        SL_RunSidePid(side);
    }

    /* ---- 8) 输出 ---- */
    SL_WriteMotor();

    /* ---- 9) 堵转判定(用这一拍的输出与实测) ---- */
    SL_CheckStall();
}

void SpeedLoop_SetEnabled(uint8_t en)
{
    if (en == 0U) {
        SpeedLoop_Hold();
        s_mode = SL_MODE_OFF;
        return;
    }

    /* 打开前先对齐基准, 避免把关闭期间手推车的计数算成第一拍速度 */
    s_lastCnt[0] = Encoder_ReadRawCount(0U);
    s_lastCnt[1] = Encoder_ReadRawCount(1U);

    s_actualQ8[0] = 0;
    s_actualQ8[1] = 0;
    s_target[0] = 0;
    s_target[1] = 0;
    s_pwm[0] = 0;
    s_pwm[1] = 0;
    s_stall = 0U;
    s_stallCnt = 0U;
    s_suspended = 0U;
    s_outHold = 0U;

    SL_ResetSidePid(0U, 0U);
    SL_ResetSidePid(1U, 0U);

    s_mode = SL_MODE_CLOSED;
}

uint8_t SpeedLoop_IsEnabled(void)
{
    return (s_mode != SL_MODE_OFF) ? 1U : 0U;
}

uint8_t SpeedLoop_GetMode(void)
{
    return s_mode;
}

uint8_t SpeedLoop_OwnsMotor(void)
{
    /* V3 净身: 调试用的 MANUAL/BENCH 已删, 生产模式下速度环从不独占电机。
     * 保留本 API 供 Drive.c 判别, 恒返回 0。 */
    return 0U;
}

void SpeedLoop_Reset(void)
{
    s_stall = 0U;
    s_stallCnt = 0U;
    s_suspended = 0U;
    s_outHold = 0U;

    /*
     * 目标也要清 0。
     * 只清 PID 不清目标的话, 上一趟停车时留下的目标(例如 30)会在
     * 下一次发车的第一拍被 ISR 拿去用 —— 车还没开始循迹就先窜一下。
     */
    s_target[0] = 0;
    s_target[1] = 0;
    s_pwm[0] = 0;
    s_pwm[1] = 0;

#if (SL_KICK_EN != 0)
    SL_KickReset(0U);
    SL_KickReset(1U);
    s_kickCount = 0U;       /* kck= 统计从这一趟开始算 */
#endif

    SL_ResetSidePid(0U, 0U);
    SL_ResetSidePid(1U, 0U);

    if (s_inited != 0U) {
        Motor_SetPwmRaw(0, 0);
    }
}

void SpeedLoop_Hold(void)
{
    s_target[0] = 0;
    s_target[1] = 0;
    s_pwm[0] = 0;
    s_pwm[1] = 0;
    s_stall = 0U;
    s_stallCnt = 0U;
    s_outHold = 0U;

#if (SL_KICK_EN != 0)
    SL_KickReset(0U);
    SL_KickReset(1U);
    s_kickCount = 0U;       /* kck= 统计从这一趟开始算 */
#endif

    SL_ResetSidePid(0U, 0U);
    SL_ResetSidePid(1U, 0U);

    if (s_inited != 0U) {
        Motor_SetPwmRaw(0, 0);
    }
}

void SpeedLoop_SuspendOutput(void)
{
    s_target[0] = 0;
    s_target[1] = 0;
    s_pwm[0] = 0;
    s_pwm[1] = 0;
    s_err[0] = 0;
    s_err[1] = 0;
    s_outHold = 1U;

    /*
     * 清 PID 历史, 但不写 CCR —— 调用者马上要做短路制动,
     * 这里写 0 会把制动的满占空比冲掉。
     */
    s_uQ8[0] = 0;
    s_uQ8[1] = 0;
    s_e1Q8[0] = 0;
    s_e1Q8[1] = 0;
    s_e2Q8[0] = 0;
    s_e2Q8[1] = 0;
}

/* 目标变化的公共处理: 0<->非0、正负号翻转时, 重置 PID 并给前馈 */
static void SL_ApplyTarget(int16_t left, int16_t right)
{
    int16_t  req[2];
    uint8_t  side;

    /*
     * 有新的行驶目标 = 刹车阶段结束, 恢复输出。
     * 放在最前面: 下一次 Drive_SetWheel 就自动撤销 SuspendOutput()。
     */
    s_outHold = 0U;

    req[0] = left;
    req[1] = right;

    for (side = 0U; side < 2U; side++) {
        int16_t oldT = s_target[side];
        int16_t newT = req[side];

        s_target[side] = newT;

        if (newT == 0) {
            SL_ResetSidePid(side, 0U);
        } else if (oldT == 0) {
            /*
             * 2026-12-17 V1.115: 静止起步**不再**预载前馈(原来 preload=1)。
             *
             * 增量式 PID 第一拍 e1=0, de=目标-0 本身就给 Kp*e 的冲量:
             *   Kp=2.0 x 59 = 118 PWM
             * 再叠上标定好的前馈 154 => 272, 被限幅成 240 满油。
             * 实测(vf46): 第一帧 slp=240, 50ms 内实际从 0 冲到 50~66,
             * 超调 10%, 并因打滑把车头往左甩(~-15°), 直接丢线。
             * vf=0 时第一帧 146 恰好≈稳态 150, 起步本来就顺 —— 起步
             * 不需要前馈, 前馈只留给"转弯结束恢复"(SL_ResumeSidePid,
             * 那里 e1 已预置, 第一拍没有 Kp 冲量)。
             */
            SL_ResetSidePid(side, 0U);
        } else if (((oldT > 0) && (newT < 0)) ||
                   ((oldT < 0) && (newT > 0))) {
            /*
             * 原地转向时左右换向: 清历史并给前馈。
             * 不这么做的话, 上一次的 u 会直接带过来, 换向瞬间会"窜"一下。
             */
            SL_ResetSidePid(side, 1U);
        }
    }

    /*
     * V9P01: 两侧目标都归零 = 上层主动停车, 顺带清堵转锁死。
     *
     * 老版本的 flt=1 只能靠 vr 命令或重新发车解除。2026-11-28 日志里
     * 26~28 秒踩过一次: 车在起点被静摩擦卡住 2.5 秒 -> flt=1 -> 之后
     * 即使松开也一直输出 0, 整趟报废。堵转的物理原因(卡住)此时已经
     * 消失了, 锁死还留着就是纯粹的僵死。
     */
    if ((s_target[0] == 0) && (s_target[1] == 0)) {
        s_stall = 0U;
        s_stallCnt = 0U;
    }
}

void SpeedLoop_SetTargetCounts(int16_t left, int16_t right)
{
    SL_ApplyTarget(left, right);
}

void SpeedLoop_SetTargetFromPercent(int16_t left, int16_t right)
{
    int16_t  p[2];
    int16_t  c[2];
    uint8_t  side;

    p[0] = SL_ClampI16(left,  -100, 100);
    p[1] = SL_ClampI16(right, -100, 100);

    for (side = 0U; side < 2U; side++) {
        int32_t mag = (p[side] >= 0) ? (int32_t)p[side] : -(int32_t)p[side];
        /* 百分比 -> 计数: count = mag x SL_COUNTS_AT_100 / 100 (四舍五入) */
        int32_t cnt = (mag * (int32_t)SL_COUNTS_AT_100 + 50) / 100;

        c[side] = (int16_t)((p[side] >= 0) ? cnt : -cnt);
    }

    SL_ApplyTarget(c[0], c[1]);
}

void SpeedLoop_SetGainsX100(int32_t kp, int32_t ki, int32_t kd)
{
    /* 负数增益没有物理意义, 直接夹到 0; 上限只是防手滑, 不是推荐值 */
    s_kp100 = SL_ClampI32(kp, 0, 5000);
    s_ki100 = SL_ClampI32(ki, 0, 2000);
    s_kd100 = SL_ClampI32(kd, 0, 2000);
}

int32_t SpeedLoop_GetKpX100(void)
{
    return s_kp100;
}

int32_t SpeedLoop_GetKiX100(void)
{
    return s_ki100;
}

int32_t SpeedLoop_GetKdX100(void)
{
    return s_kd100;
}

void SpeedLoop_SetFFScale(int16_t scale)
{
    if (scale < 0)   { scale = 0; }
    if (scale > 200) { scale = 200; }
    s_ffScale = scale;
}

int16_t SpeedLoop_GetFFScale(void)
{
    return s_ffScale;
}

int16_t SpeedLoop_GetTarget(uint8_t side)
{
    return (side > 1U) ? 0 : s_target[side];
}

int16_t SpeedLoop_GetActual(uint8_t side)
{
    return (side > 1U) ? 0 : SL_Q8ToInt(s_actualQ8[side]);
}

int16_t SpeedLoop_GetPwm(uint8_t side)
{
    return (side > 1U) ? 0 : s_pwm[side];
}

int16_t SpeedLoop_GetErr(uint8_t side)
{
    return (side > 1U) ? 0 : s_err[side];
}

uint8_t SpeedLoop_GetFault(void)
{
    return s_stall;
}

/* ============================== 串口打印 ============================== */

/* 打印放大 100 倍的增益, 例如 235 -> "2.35", 35 -> "0.35" */
static void SL_SendGainX100(int32_t x)
{
    int32_t frac;

    if (x < 0) {
        Serial_SendByte('-');
        x = -x;
    }
    Serial_SendInt(x / 100);
    Serial_SendByte('.');
    frac = x % 100;
    if (frac < 10) {
        Serial_SendByte('0');
    }
    Serial_SendInt(frac);
}

void SpeedLoop_ReportLine(void)
{
    Serial_SendString("\r\n[SL] mode=");
    Serial_SendInt((int32_t)s_mode);
    Serial_SendString(" tgt=");
    Serial_SendInt((int32_t)s_target[0]);
    Serial_SendByte(',');
    Serial_SendInt((int32_t)s_target[1]);

    Serial_SendString(" act=");
    Serial_SendInt((int32_t)SL_Q8ToInt(s_actualQ8[0]));
    Serial_SendByte(',');
    Serial_SendInt((int32_t)SL_Q8ToInt(s_actualQ8[1]));

    Serial_SendString(" pwm=");
    Serial_SendInt((int32_t)s_pwm[0]);
    Serial_SendByte(',');
    Serial_SendInt((int32_t)s_pwm[1]);

    Serial_SendString(" err=");
    Serial_SendInt((int32_t)s_err[0]);
    Serial_SendByte(',');
    Serial_SendInt((int32_t)s_err[1]);

    Serial_SendString(" kp=");
    SL_SendGainX100(s_kp100);
    Serial_SendString(" ki=");
    SL_SendGainX100(s_ki100);
    Serial_SendString(" kd=");
    SL_SendGainX100(s_kd100);

    Serial_SendString(" flt=");
    Serial_SendInt((int32_t)s_stall);

#if (SL_KICK_EN != 0)
    /*
     * kck = 本轮累计 kick 次数(掉电/Reset 清零)
     * kk  = 当前正处于 kick 的轮位掩码(bit0=左, bit1=右)
     * 判断"kick 有没有生效"只看这两项:
     *   kck=0  -> 条件没满足(MIN_TARGET / ARM_TICKS), 根本没触发
     *   kck>0 但 act 仍为 0 -> 尖峰不够, 继续加 SL_KICK_PWM_MAX
     */
    Serial_SendString(" kck=");
    Serial_SendInt((int32_t)s_kickCount);
    Serial_SendString(" kk=");
    Serial_SendInt((int32_t)((s_kick[0] != 0U ? 1 : 0) |
                             (s_kick[1] != 0U ? 2 : 0)));
#endif

    Serial_SendString("\r\n");
}

/* ============================== 单位换算 ============================== */

/*
 * 计数/10ms -> mm/s
 *
 *   速度(计数/秒) = counts * 100
 *   距离(um/秒)   = 计数/秒 * 轮周长_um / 一圈计数
 *   mm/s          = um/秒 / 1000
 *
 * 合并常数: 100 * 204203 / 968 / 1000 = 21.095
 * 用 21095/1000 近似, 在 counts<=80 时误差 < 0.3%, 且不会溢出 int32。
 *
 * 注意分母用的是**出厂标称** 968。本车实测有效值约 840(见
 * Odometer_SetScale(1152) 的来历), 所以实际线速度比本函数返回值大约 15%。
 * 速度环的 target/actual 都是"计数", 不受这个换算影响; 本函数只用于
 * 文档/串口把计数翻译成人能理解的 mm/s。要精确, 按 Section 3.4 标定。
 */
int32_t SpeedLoop_CountsToMmS(int32_t counts)
{
    return (counts * 17365L) / 1000L;   /* 141mm/812cnt: 1 计数/10ms = 17.36 mm/s */
}

/* 计数/10ms -> 输出轴 rpm x10 (返回 62 表示 6.2rpm) */
int32_t SpeedLoop_CountsToOutputRpmX10(int32_t counts)
{
    return (counts * 60000L) / (int32_t)ENC_COUNTS_PER_OUTPUT_REV;
}

/* 计数/10ms -> 电机轴 rpm (乘减速比) */
int32_t SpeedLoop_CountsToMotorRpm(int32_t counts)
{
    return (counts * 6000L * (int32_t)ENC_GEAR_RATIO) /
           (int32_t)ENC_COUNTS_PER_OUTPUT_REV;
}
