#include "Drive.h"
#include "WheelSpeed.h"
#include "SpeedLoop.h"

/*
 * 两驱运动层实现 (2WD differential drive)
 * =================================================================
 * 本文件只回答一个问题: "两个驱动轮各转多快"。
 * "往哪边走"的决策全在 LineFollower / CornerTurn 里, 这里不读传感器,
 * 也不直接碰任何寄存器 —— TIM4 与方向线由 Motor 层独占。
 *
 * 三个最容易写错的地方, 先写在最前面:
 *
 *   1) 死区补偿只抬**幅值**, 不许动**符号**; 0 必须原样留在 0。
 *      抬符号会让急弯里本该反转的内轮变成正转 -> 车推头;
 *      在 0 上也抬 -> 丢线停车后车会以 10 的速度自己爬出去, 比不停车更危险。
 *
 *   2) 通道映射必须完全跟着 DRV_CH_LEFT / DRV_CH_RIGHT 宏走,
 *      不许出现 "左轮 = 后轮" 这种写死的下标。
 *      现场只要 -DDRV_CH_LEFT=MOTOR_LEFT_FRONT 就该整层跟着换脚;
 *      若把下标写死, 那种配置下值会被写到没接电机的通道上,
 *      表现是"程序完全正常但车不动", 极难查。
 *
 *   3) 浮点入参(Drive_Arc)必须**先算 base±steer, 再限幅, 最后取整**。
 *      先取整 base/steer 会让输出在两个整数之间反复跳 1,
 *      这个 1 被 PID 的 D 项放大成可听见的"咔哒"抖动。
 *
 * 为什么整层不用浮点做业务运算: 除 Drive_Arc 的入口之外全部走整数,
 * STM32F103 没有 FPU, 一次 float 乘除要几十个周期。Drive_Arc 用浮点
 * 只是为了"在调用者那一侧不丢精度", 进来立刻转成整数。
 *
 * -----------------------------------------------------------------
 * 本文件消费的参数与待测编号的对应关系(对应 Docs/参数待测清单_TBD.md):
 *
 *   (V1.11 已删除死区补偿 DRV_DEADBAND: 闭环下为死代码)
 * -----------------------------------------------------------------
 * =================================================================
 */

/* ---------------- 内部状态 ---------------- */

/* 最近一次真正写到驱动轮上的速度(已限幅), 供串口/断言观察 */
static int16_t s_left  = 0;
static int16_t s_right = 0;
static uint8_t s_mode  = DRV_MODE_STOP;

/* 日志观测：本拍谁写电机。每拍由 main 调 Drive_BeginTick() 清成 NONE。 */
static uint8_t s_src = DRV_SRC_NONE;

/*
 * 通道映射表: [0] = 左驱动轮, [1] = 右驱动轮。
 * 值直接就是 Motor 层的电机编号(0..3), 也就是 Motor_SetAll 的参数下标。
 *
 * 为什么不写成 switch(DRV_CH_LEFT) 的四条分支:
 *   - 宏覆盖(-DDRV_CH_LEFT=...)时, switch 里会留下一个永远进不去的分支,
 *     某些编译器会为此报 "statement is unreachable" 一类的警告;
 *   - 表驱动写法把"哪个逻辑轮 -> 哪个物理通道"压缩成一行数据,
 *     现场看代码时一眼就能核对, 不需要在四个分支之间来回比。
 * drive.h 已经有编译期断言保证左右不是同一个通道, 所以表里两个下标
 * 一定可以安全地各自赋值, 不会互相覆盖。
 */
static const uint8_t s_chanMap[2] = { (uint8_t)DRV_CH_LEFT,
                                      (uint8_t)DRV_CH_RIGHT };

/* ---------------- 内部工具 ---------------- */

/*
 * 限幅到 -100 ~ +100。
 * 入参用 int32_t 而不是 int16_t: 调用者可能传进来 150 甚至更大,
 * 若在 int16_t 上做比较还行, 但只要有人写 (int16_t)(x*2) 这种表达式
 * 就会先溢出再限幅, 限幅等于没做。这里把"越界数"在 32 位里接住。
 */
static int16_t Drive_Clamp(int32_t v)
{
    if (v > (int32_t)DRV_SPEED_MAX) {
        return (int16_t)DRV_SPEED_MAX;
    }
    if (v < (int32_t)DRV_SPEED_MIN) {
        return (int16_t)DRV_SPEED_MIN;
    }
    return (int16_t)v;
}

/* 死区补偿 (DRV_DEADBAND) 已于 V1.11 删除: 速度环开启时 Drive_SetWheel
 * 直接进速度环, 开环旧通路上的死区抬升从未执行, 属死代码。 */

/*
 * 一次性把左右驱动轮写下去, 其余两个通道强制 0。
 *
 * 为什么必须"先清 0 再按映射赋值", 而不是只写那两个通道:
 *   Motor 层没有"只写一个通道"的接口(Motor_Set 会顺带刷新整组比较值,
 *   但那样要写两次、且中间有一拍是两个轮子不同步的状态)。
 *   Motor_SetAll 一次写完四个通道, 因此"非驱动通道 = 0(滑行)"这件
 *   契约要求的事, 只能在这里保证。
 *
 * 0 对未接电机的通道意味着:H 桥两根方向线都拉低、占空比 0, 输出悬空。
 * 所以只焊一块 L298N、前轮通道空着也完全安全, 不会乱转、不会发热。
 */
static void Drive_WriteChannels(int16_t left, int16_t right)
{
    int16_t req[4];

    req[MOTOR_LEFT_FRONT]  = 0;
    req[MOTOR_LEFT_REAR]   = 0;
    req[MOTOR_RIGHT_FRONT] = 0;
    req[MOTOR_RIGHT_REAR]  = 0;

    req[s_chanMap[0]] = left;
    req[s_chanMap[1]] = right;

    Motor_SetAll(req[MOTOR_LEFT_FRONT], req[MOTOR_LEFT_REAR],
                 req[MOTOR_RIGHT_FRONT], req[MOTOR_RIGHT_REAR]);
}

/* ---------------- 对外接口 ---------------- */

void Drive_Init(void)
{
    /*
     * ===== TB6612 新车 (2026-12-15): 方向脚与编码器脚不再重叠 =====
     *
     * 老车(V4/L298N): 方向线是 PA0~PA7, 与编码器 TIM2/TIM3 的引脚重叠,
     *   所以 Drive_Init() 必须先把编码器占用的脚从 Motor 层的方向线里
     *   "征用"出去(Motor_ExcludeDirPins), 否则 Motor_Init() 会把编码器
     *   输入脚配成推挽输出, 编码器读数恒 0 或乱跳。
     *
     * 新车: 方向线在 PB12~PB15, 编码器在 TIM4(PB6/PB7) 与 TIM3(PA6/PA7),
     *   完全不相交, 不再需要排除任何脚(掩码传 0 即空操作)。
     *   保留这次调用是让"本层不碰编码器脚"的契约继续显式存在;
     *   若哪天又改成共用引脚, 只要改这一个参数即可。
     */
    Motor_ExcludeDirPins(0U);

    /*
     * Motor_Init 自己会把四路 PWM 与八根方向线都初始化到 0,
     * 这里再来一次 Drive_Stop 只是把本层的缓存与模式对齐 ——
     * 否则重复调用 Drive_Init() 后, Drive_GetMode() 可能还报着上一次的
     * PIVOT, 串口上会看到"什么都没动但模式是 PIVOT"。
     */
    Motor_Init();
    Drive_Stop();
}

void Drive_SetWheel(int16_t left, int16_t right)
{
    int16_t reqL = left;
    int16_t reqR = right;

    /*
     * ===== v8p3: V9.06 速度环接管点 =====
     * 本函数是**所有**电机输出的唯一汇聚点。速度环插在这里一处覆盖全部路径。
     *   1) 台架/手动模式(vb/vp): 速度环直接占用电机, 本层什么都不做;
     *   2) 闭环模式: 只把 -100~+100 翻译成计数目标交给速度环, 不写电机;
     *   3) 关闭: 走下面的开环旧通路, 行为与 v8.1 一致。
     */
    if (SpeedLoop_OwnsMotor() != 0U) {
        return;
    }
    if (SpeedLoop_IsEnabled() != 0U) {
        SpeedLoop_SetTargetFromPercent(left, right);
        s_left  = left;
        s_right = right;
        s_mode  = ((left == 0) && (right == 0)) ? DRV_MODE_STOP : DRV_MODE_WHEEL;
        return;
    }

    {
        int16_t l = Drive_Clamp((int32_t)reqL);
        int16_t r = Drive_Clamp((int32_t)reqR);

        s_left  = l;
        s_right = r;

        s_mode = ((l == 0) && (r == 0)) ? DRV_MODE_STOP : DRV_MODE_WHEEL;

        Drive_WriteChannels(l, r);
    }
}

void Drive_Arc(float base, float steer)
{
    /*
     * 顺序: 先算浮点差速 -> 浮点限幅 -> 取整 -> 交给 SetWheel 做限幅与输出。
     *
     * 为什么限幅要在取整之前: base=55, steer=186 时左边是 241。
     * 若先取整再限幅当然也对, 但只要 base/steer 里有小数, "先取整"
     * 就会把一个本该是 99.6 的值截成 99, 再限幅的结果与
     * "先算后取整"差 1 —— 就是那 1 在直道上被 D 项放大成抖动。
     *
     * 为什么要先在浮点里夹一次: 调用者可能传 steer=1e9, 直接 (int16_t)
     * 转整型是未定义行为(不同编译器给不同结果, 甚至会抛异常)。
     * 在浮点域夹好再转, 任何输入都有确定输出。
     */
    float l = base + steer;         /* 左轮: 右转(steer>0)时加速 */
    float r = base - steer;         /* 右轮: 右转时减速, 可为负 = 反转 */

    if (l > (float)DRV_SPEED_MAX) {
        l = (float)DRV_SPEED_MAX;
    } else if (l < (float)DRV_SPEED_MIN) {
        l = (float)DRV_SPEED_MIN;
    }

    if (r > (float)DRV_SPEED_MAX) {
        r = (float)DRV_SPEED_MAX;
    } else if (r < (float)DRV_SPEED_MIN) {
        r = (float)DRV_SPEED_MIN;
    }

    /*
     * 取整方式按契约用截断(向零), 不做四舍五入:
     * 四舍五入会把 ±0.5 附近的值来回"吸"到同一个整数上, 形成死区式的
     * 台阶; 截断虽然也有台阶, 但台阶边界是单侧的, 不会在同一个输入附近
     * 抖动。浮点误差的补偿交给 PID 的积分项, 不该在这一层凭空造非线性。
     */
    Drive_SetWheel((int16_t)l, (int16_t)r);
}

void Drive_Pivot(int8_t dir, int16_t magnitude)
{
    int32_t m = (int32_t)magnitude;

    /*
     * dir == 0 的语义必须**完全等价于 Drive_Stop()**(契约 §3.1 表),
     * 而不是"给个 0 速度的 PIVOT"。
     * 理由: CornerTurn 放弃转向时可能先清方向再交回视觉层, 若这时留下
     * 一个 mode=PIVOT 的空指令, 上层判断"本层是否还在转向"就会看错。
     */
    if (dir == 0) {
        Drive_Stop();
        return;
    }

    /*
     * magnitude 的语义是"幅值", 方向由 dir 决定。传入负幅值时取绝对值,
     * 而不是让它把方向再翻一次 —— 否则 Drive_Pivot(-1, -55) 会变成
     * "左轮反转右轮正转"却报 dir=-1, 观测量与实际动作互相矛盾。
     * (CornerTurn 只会传正数; 这条是防止将来别处手滑。)
     */
    if (m < 0) {
        m = -m;
    }
    if (m > (int32_t)DRV_SPEED_MAX) {
        m = (int32_t)DRV_SPEED_MAX;
    }

    /*
     * 幅值为 0 时左右轮都是 0, 物理上就是"不动"。
     * 这里显式走 Stop 而不是留一个 PIVOT 模式的空指令:
     * 两驱原地转向的转速通常 >= 28(CornerTurn 的 CT_PIVOT_MIN_SPEED),
     * 真收到 0 只可能是调用者算错, 报 STOP 比报 PIVOT 更容易被查出来。
     */
    if (m == 0) {
        Drive_Stop();
        return;
    }

    /*
     * 符号在这里一次定死, 之后由 SetWheel 统一做限幅 + 死区补偿。
     * 注意补偿发生在**取反之后**: 比如 Drive_Pivot(+1, 2),
     * 传给 SetWheel 的是 (+2, -2), 补偿后是 (+10, -10) —— 幅值抬了,
     * 两个轮子的符号关系(一正一反)没被破坏, 车还是原地转。
     * 若先对幅值补偿再取反, 结果相同; 但若先取反再"给绝对值补偿",
     * 一旦实现里把符号丢了, 就变成两个轮子同向 —— 这是最容易踩的坑。
     */
    if (dir > 0) {
        Drive_SetWheel((int16_t)m, (int16_t)(-m));      /* 左正右反 = 顺时针(右转) */
    } else {
        Drive_SetWheel((int16_t)(-m), (int16_t)m);      /* 左反右正 = 逆时针(左转) */
    }

    /* SetWheel 会把模式写成 WHEEL/STOP, 这里覆盖成 PIVOT(纯观测用) */
    s_mode = DRV_MODE_PIVOT;
}

void Drive_Stop(void)
{
    /*
     * V2.11 BUG-1: 先让速度环松手(目标0 + 输出0 + 清PID), 再断 H 桥。
     * 顺序不能反: 若只调 Motor_StopAll(), 10ms 后速度环那一拍会拿
     * "上一拍还没清掉的目标"重新把占空比写回去 —— 车停了又自己走。
     */
    SpeedLoop_Hold();

    s_left  = 0;
    s_right = 0;
    s_mode  = DRV_MODE_STOP;

    /* 无人标记过就记 STOP（待机/停车）；已标记的（如撞线超时）不覆盖 */
    if (s_src == DRV_SRC_NONE) {
        s_src = DRV_SRC_STOP;
    }

    /*
     * Motor_StopAll() = 四通道全 0(方向线拉低 + 占空比 0) = H 桥断开滑行。
     * 为什么用 StopAll 而不是自己调 Drive_WriteChannels(0,0):
     * 两者等价, 但 StopAll 是 Motor 层的原子语义"全部停", 将来 Motor 层
     * 若给停车加了别的动作(比如清比较值预装载), 这里自动跟上。
     */
    Motor_StopAll();
}

void Drive_Brake(void)
{
    s_left  = 0;
    s_right = 0;
    s_mode  = DRV_MODE_BRAKE;

    /*
     * 刹车 = H 桥两端短接(IN1=IN2=1 且占空比满), 只在急停/异常路径用。
     * 注意 Motor_BrakeAll() 会把**四个**通道都短接, 包括两个非驱动通道。
     * 这在本工程里是安全的: 那两个通道没有电机, 短接不产生电流、不发热;
     * 而 Motor 层没有"只刹车某个通道"的接口, 这里也不该为了省两个通道
     * 去复制一遍 Motor 内部的方向线操作(那样两边会越改越不一致)。
     */
    Motor_BrakeAll();
}

int16_t Drive_GetLeft(void)
{
    return s_left;
}

int16_t Drive_GetRight(void)
{
    return s_right;
}

uint8_t Drive_GetMode(void)
{
    return s_mode;
}

/* ---------------- 日志观测 API（不参与控制） ---------------- */

void Drive_BeginTick(void)
{
    s_src = DRV_SRC_NONE;
}

void Drive_NoteSource(uint8_t src)
{
    s_src = src;
}

uint8_t Drive_GetSource(void)
{
    return s_src;
}

const char *Drive_GetSourceStr(void)
{
    switch (s_src) {
    case DRV_SRC_STOP:     return "STOP";
    case DRV_SRC_PID:      return "PID";
    case DRV_SRC_LAGATE:   return "LAGATE";
    case DRV_SRC_DASH:     return "DASH";
    case DRV_SRC_TCPREADV: return "TCPRE";
    case DRV_SRC_TCTURN:   return "TCTURN";
    case DRV_SRC_TCBRAKE:  return "TCBRK";
    case DRV_SRC_SL:       return "SL";
    default:               return "NONE";
    }
}
