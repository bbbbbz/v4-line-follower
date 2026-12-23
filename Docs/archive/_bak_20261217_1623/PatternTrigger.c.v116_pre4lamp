/*
 * =====================================================================
 * PatternTrigger.c —— M3 灯型触发 + 起点撞线（V2 四模块重构）
 * 由 Grid9.c (V1) 的 TG_* 与 Grid9_DashFromStart_Tick() 平移而来。
 * 职责：认灯型、三帧确认，只发指令，不碰电机。角度一律从路线表取, 不核对。
 * =====================================================================
 */

#include "PatternTrigger.h"
#include "LineSensor.h"
#include "RoutePlan.h"
#include "Drive.h"
#include "Tick.h"
#include "Serial.h"
#include "Imu.h"
#include "Odometer.h"

/* ---------------- 内部状态 ---------------- */
static uint8_t  s_trigType    = TRIG_NONE;
static uint8_t  s_trigHold    = 0U;
static uint8_t  s_lastSeg     = 0xFFU;   /* 2026-12-12 A方案: 段切换记忆, 初值0xFF确保首段也清一次 */

/* 起点撞线状态（跨 PB12 发车保留 armed，active/hit 每趟复位） */
static uint8_t  s_dashArmed    = 1U;    /* 1=PB12 发车默认预置撞线 */
static uint8_t  s_dashActive   = 0U;
static uint8_t  s_dashHit      = 0U;
static uint32_t s_dashStartMs  = 0U;
static uint32_t s_dashHitMs    = 0U;
static int32_t  s_dashHitMm    = 0;     /* 2026-12-17 V1.116: 压线瞬间的里程, 按里程冲段起点 */
static int32_t  s_dashYaw0     = 0;     /* 2026-12-17 V1.115: 起步瞬间航向(0.1°), 航向保持基准 */

/* ---------------- 内部工具 ---------------- */

/* 亮灯数 */
static uint8_t Trig_CountActive(uint8_t m)
{
    return LineSensor_CountActive(m);
}

/* 直角灯型：中间两灯(S4+S5)亮 + 同一侧还有灯亮（右侧优先，TG_RIGHT 简化）
 * ★ 2026-12-10 全局扩充: 0xF0(右半全亮 S5~S8) 也算右转直角。
 *   原因: seg6(E01) 路口实测灯型 00001111 = mask 0xF0, S4 灭 -> 旧判据漏掉,
 *         右90 拖到 sd≈577(段外)才触发。0xF0 归入直角, 一处改三个调用点全生效。
 * ★ 2026-12-11 镜像适配: 0x0F(左半全亮 S1~S4) 是 0xF0 的左右镜像位型,
 *   km1 镜像跑法上线落在左半时同样算直角; 角度仍从表取(已由镜像取反)。 */
static uint8_t Trig_IsRight90Shape(uint8_t m)
{
    uint8_t mid = (uint8_t)((m & 0x18U) == 0x18U);   /* S4+S5 */
    uint8_t side = (uint8_t)((m & 0xE7U) != 0U);     /* 除中间两灯外还有灯 */
    /* mid/side 主判据左右对称；再补半边全亮的镜像位型 0xF0 / 0x0F */
    return (uint8_t)((mid && side) || (m == 0xF0U) || (m == 0x0FU));
}

/* 连续3灯判据(2026-12-12 用户定): M型五段 seg26..30 专属, 只留这一条触发。
 * 位序 bit0=S1..bit7=S8, 扫 i=0..5 共6个连续3灯窗口(0x07<<i)。
 * 任意位置连续3灯亮即命中(含被虚线多带亮的4灯/5灯, 只要含一个连续3灯窗口);
 * 丢线(全灭)/孤立虚线/不足3连灯一律不命中 -> TRIG_NONE 等待, 靠里程兜底。
 * 代替旧 45° 三判据(S5S6=0x30 / S3S4=0x0C / 任意三灯 n==3), 避免灯扫过头误触发。 */
static uint8_t Trig_IsRun3(uint8_t m)
{
    uint8_t i;
    for (i = 0U; i < 6U; i++) {
        uint8_t win = (uint8_t)(0x07U << i);
        if ((m & win) == win) {
            return 1U;
        }
    }
    return 0U;
}

/* ---------------- 公共接口 ---------------- */

void PatternTrigger_Init(void)
{
    PatternTrigger_Reset();
    s_dashArmed  = 1U;
    s_dashActive = 0U;
    s_dashHit    = 0U;
    s_dashStartMs = 0U;
    s_dashHitMs  = 0U;
    s_dashHitMm  = 0;
}

void PatternTrigger_Reset(void)
{
    s_trigType = TRIG_NONE;
    s_trigHold = 0U;
    s_lastSeg  = 0xFFU;   /* A方案: 复位段记忆, 下一拍必重新清一次 */
}

/*
 * 触发判定。mask=本拍掩码, nextTurnX10=下一节点角度(0.1°, 正=右)。
 * 返回 TRIG_NONE/RIGHT90/TRAPEZOID/OTHER/DIAG45。
 *
 * V3 (2026-12-13 净身): 不再按段号分支, 一律读 RoutePlan_CurAttr() 的属性位。
 * 分支顺序与旧段号 if-else 链一一对应, 行为不变:
 *   OPEN_AFTER  九宫格后起点起步段: 只认直角灯型(命中按表转 +900, 预进 33mm);
 *               整段无里程兜底, 不靠丢线触发, 否则摆在直线中段会被提前拐弯。
 *   OPEN_G9     九宫格起点起步段  : n>=3 即进格(TRIG_TRAPEZOID, 按表转 -450)。
 *   G9          九宫格段          : 0xFF->TRAPEZOID / 直角灯型->RIGHT90 / 其余等待;
 *               带 G9_EXIT(出格段)只认直角灯型, 不认 0xFF 梯形路口。
 *               角度一律从路线表取, 无里程兜底, 丢线不触发。
 *   RUN3_DIAG   M型五边          : 只认"连续3灯" -> TRIG_DIAG45(预进15mm)
 *   DIAG45      出盒45°          : S5S6(0x30)/镜像S3S4(0x0C)/任意三灯 -> TRIG_DIAG45
 *   NO_LAMP     切角第二段       : 不认任何灯型, 纯里程兜底
 *   WAIT_LOST   三角形三个120°   : 只有真丢线(0灯)才 TRIG_OTHER
 *   RUN3_R90    三条直角弯       : 连续3灯 -> TRIG_RIGHT90
 *   无触发位    通用             : 丢线->OTHER, >=3灯判形状, 1~2灯等待
 *
 * 三帧确认(TG_HOLD_FRAMES)与段切换清零逻辑不变。
 * nextTurnX10 现已传而不用(角度一律从表取, 接口保留, 不影响调用)。
 */
uint8_t PatternTrigger_Update(uint8_t mask, int32_t nextTurnX10)
{
    uint8_t  n = Trig_CountActive(mask);
    uint8_t  candidate = TRIG_NONE;
    uint8_t  curSeg = RoutePlan_GetSegIndex();
    uint32_t attr = RoutePlan_CurAttr();

    (void)nextTurnX10;   /* 角度一律从表取, 接口保留 */

    /* 2026-12-12 A方案: 段切换时清 trig/hold, 杜绝上一段残留跨段生效。
     * 现象: 转向全程 trig=3/hold=3, 进下一段后 sd=0 仍是 trigger=3/hold=3,
     *       GUARD 段不判定也不清, 一出窗口灯型一命中就立刻转(hold 已满3), 触发早。
     * 修法: 记住上次段号, 段号一变就清 s_trigType/s_trigHold, 让本次段从 0 重新累积
     *       TG_HOLD_FRAMES 帧确认。Update 只在窗口内每拍调用(GUARD/TURN 不调),
     *       故段切换后第一次窗口拍即完成清零。Reset() 里 s_lastSeg=0xFF 保证首段也清。 */
    if (curSeg != s_lastSeg) {
        s_lastSeg  = curSeg;
        s_trigType = TRIG_NONE;
        s_trigHold = 0U;
    }

    if ((attr & SEG_ATTR_OPEN_AFTER) != 0U) {
        /* 九宫格后起点段: 30cm直线任意位置发车, 只认直角弯灯型(S4S5+侧灯, 含 0xF0/0x0F) */
        candidate = Trig_IsRight90Shape(mask) ? TRIG_RIGHT90 : TRIG_NONE;
    } else if ((attr & SEG_ATTR_OPEN_G9) != 0U) {
        /* 九宫格起点段: 触发灯型 = 进九宫格那个灯型(≥3 灯), 不核对角度, 按表转 -450 */
        candidate = (n >= 3U) ? TRIG_TRAPEZOID : TRIG_NONE;
    } else if ((attr & SEG_ATTR_G9) != 0U) {
        /* 九宫格段: 只看灯型, 不核对角度 */
        if ((attr & SEG_ATTR_G9_EXIT) != 0U) {
            /* 出格专属: 只认直角弯/右转灯型, 0xFF梯形路口不认 */
            candidate = Trig_IsRight90Shape(mask) ? TRIG_RIGHT90 : TRIG_NONE;
        } else if (LineSensor_IsAllBlack(mask) != 0U) {
            candidate = TRIG_TRAPEZOID;   /* 梯形路口全亮 */
        } else if (Trig_IsRight90Shape(mask)) {
            candidate = TRIG_RIGHT90;     /* 直角弯灯型, 不核对 ±900 */
        } else {
            candidate = TRIG_NONE;        /* 丢线/1~2灯/其他: 等待 */
        }
    } else if ((attr & SEG_ATTR_RUN3_DIAG) != 0U) {
        /* 2026-12-12 用户定: M型五边单独判据, 只认"连续3灯"。
         * 删掉旧 45° 三判据(S5S6=0x30 / S3S4=0x0C / 任意三灯 n==3):
         *   实跑发现灯从右扫到左, 正向0x30在GUARD内被拦、出窗口时已扫到镜像0x0C
         *   才补触发 -> 触发早且位置乱。改为空间连续3灯, 不分左右/不看角度,
         *   命中 -> TRIG_DIAG45(phase=1 预进15mm), 角度仍从表取。
         * 丢线/孤立虚线/不足3连灯 -> NONE 等待, 靠 WindowHiMm 兜底按表转。 */
        candidate = Trig_IsRun3(mask) ? TRIG_DIAG45 : TRIG_NONE;
    } else if ((attr & SEG_ATTR_DIAG45) != 0U) {
        /* 出盒45°: 正向认 S5S6(0x30)/镜像认 S3S4(0x0C) 两灯, 或任意三灯(n==3);
         *   命中 -> TRIG_DIAG45(phase=1, 45°档预进 15mm), 角度从表取;
         *   其余(含丢线) -> NONE 一直等, 到 WindowHiMm 兜底仍按表转。 */
#if (DIAG45_ALLOW_3LAMP != 0U)
        if ((mask == (uint8_t)DIAG45_MASK) || (mask == 0x0CU) || (n == 3U)) {
#else
        if ((mask == (uint8_t)DIAG45_MASK) || (mask == 0x0CU)) {
#endif
            candidate = TRIG_DIAG45;
        } else {
            candidate = TRIG_NONE;
        }
    } else if ((attr & SEG_ATTR_NO_LAMP) != 0U) {
        /* 2026-12-11 用户定: 切角第二段撤出45°灯型分支, 改纯里程兜底触发。
         * 之前见 0x30(00110000) 就当场转, 导致转早; 现在不认任何灯型,
         * 一律等里程走满表里 hiMm(102mm) 才按表转 +420(镜像 -420)。 */
        candidate = TRIG_NONE;
    } else if ((attr & SEG_ATTR_WAIT_LOST) != 0U) {
        /* 2026-12-12 用户定(A方案): 三角形三个120°必须真丢线(0灯)才触发。
         * 原实现无条件 candidate=TRIG_OTHER, 一进里程窗口(guardEnd=len-200)就交出
         * 循迹权; 实测在窗口入口+3~13mm(2083/312/613)就触发, 触发早。
         * 现改为只有 n==0(线真正消失)且连续 TG_HOLD_FRAMES 帧确认才返回 TRIG_OTHER;
         * 丢线后由 TurnCtl phase2 从丢线点再走 TURN_LOST_ADV_MM 才转。
         * ⚠ 若整段始终无 0 灯, 退由 main 里程兜底(len+200mm, flt=8)触发, 会比原来晚。 */
        candidate = (n == 0U) ? TRIG_OTHER : TRIG_NONE;
    } else if ((attr & SEG_ATTR_RUN3_R90) != 0U) {
        /* 2026-12-12 18:28 用户定: 三条直角弯由"连续4灯"放宽为"连续3灯"。
         * 背景: 连续4灯判据把弯前的3连灯信号(如 00000111)挡掉,
         *       要拖到最后6灯全压才命中, 实测晚转约5cm。
         * 现改为 Trig_IsRun3: 任意位置连续3灯连成一片即命中 -> TRIG_RIGHT90。
         * 仍排除孤立虚线(如 00011001 的 S8): 中间只有 S4S5 两连, 不够3连不命中;
         * 丢线(全灭)也不命中。这两类靠 WindowHiMm 里程兜底按表转。 */
        candidate = Trig_IsRun3(mask) ? TRIG_RIGHT90 : TRIG_NONE;
    } else if (n == 0U) {
        candidate = TRIG_OTHER;
    } else if (n >= 3U) {
        /* 通用段: 直角灯型 -> TRIG_RIGHT90(预进33mm), 其余 -> TRIG_OTHER(等丢线)。 */
        candidate = Trig_IsRight90Shape(mask) ? TRIG_RIGHT90 : TRIG_OTHER;
    } else {
        candidate = TRIG_NONE;
    }

    if (candidate == TRIG_NONE) {
        s_trigHold = 0U;
        s_trigType = TRIG_NONE;
        return TRIG_NONE;
    }

    if (candidate == s_trigType) {
        if (s_trigHold < 255U) {
            s_trigHold++;
        }
    } else {
        s_trigType = candidate;
        s_trigHold = 1U;
    }

    if (s_trigHold >= (uint8_t)TG_HOLD_FRAMES) {
        return s_trigType;
    }
    return TRIG_NONE;
}

uint8_t PatternTrigger_GetType(void) { return s_trigType; }
uint8_t PatternTrigger_GetHold(void) { return s_trigHold; }

/* ---------------- 起点撞线 ---------------- */

void PatternTrigger_SetArmed(uint8_t en)
{
    s_dashArmed = (en != 0U) ? 1U : 0U;
    if (s_dashArmed == 0U) {
        s_dashActive = 0U;
        s_dashHit    = 0U;
        s_dashStartMs = 0U;
        s_dashHitMs  = 0U;
        s_dashHitMm  = 0;
        Drive_Stop();
    }
}

uint8_t PatternTrigger_GetArmed(void) { return s_dashArmed; }

uint8_t PatternTrigger_GetDashPhase(void)
{
    uint8_t dz = 0U;
    if (s_dashArmed != 0U)  { dz = 1U; }
    if (s_dashActive != 0U) { dz = 2U; }
    if (s_dashHit != 0U)    { dz = 3U; }
    return dz;
}

/*
 * 起点撞线流程（从 Grid9_DashFromStart_Tick 平移）：
 *   PB12 发车 → 两轮缓升直行 → mask==0xFF → 再直冲 START_CROSS_MM 过线 → RoutePlan_Start()
 * 2026-12-17 V1.116: 压线后的前冲由「时间 START_CROSS_MS」改成「里程 START_CROSS_MM」
 *   (记录压线瞬间里程 s_dashHitMm, 走满 START_CROSS_MM 才开表; 超时兜底防编码器失效)。
 * 返回 1 = 本拍接管电机; 0 = 已过线交回。
 */
uint8_t PatternTrigger_StartLineTick(uint8_t sensorMask)
{
    uint32_t elapsed;

    if (s_dashArmed == 0U) {
        return 0U;
    }

    if (s_dashActive == 0U) {
        s_dashActive  = 1U;
        s_dashHit     = 0U;
        s_dashStartMs = Tick_GetMs();
        s_dashHitMs   = 0U;
        s_dashHitMm   = 0;
        s_dashYaw0    = Imu_GetYawX10();   /* V1.115: 记起步航向, 航向保持锁它 */
        Serial_SendString(">> dash: straight to finish line\r\n");
    }

    elapsed = Tick_ElapsedMs(s_dashStartMs);
    {
        /* 2026-12-17 V1.115: 起步从 START_PWM(36) 线性缓升到 START_RAMP_PWM(72),
         * 400ms 内到顶; 起步不再一上来满 72 打滑甩偏。两轮仍等占空比。 */
        int32_t dashPwm = (int32_t)START_RAMP_PWM;
        if ((START_RAMP_MS > 0U) && (elapsed < (uint32_t)START_RAMP_MS)) {
            dashPwm = (int32_t)START_PWM
                    + ((int32_t)START_RAMP_PWM - (int32_t)START_PWM)
                      * (int32_t)elapsed / (int32_t)START_RAMP_MS;
        }
        /* 2026-12-17 V1.115: 起步航向保持. 差速修 yaw 偏差, 锁在起步瞬间方向 */
        {
            int16_t steer = 0;
#if (DASH_HS_EN != 0)
            if (Imu_GetStatus() == IMU_STATUS_ONLINE) {
                int32_t yerr = Imu_GetYawX10() - s_dashYaw0;   /* 0.1° */
                if ((yerr > (int32_t)DASH_HS_DB_X10) || (yerr < -(int32_t)DASH_HS_DB_X10)) {
                    int32_t s = -(yerr * (int32_t)DASH_HS_KP_X10) / 100;   /* % */
                    int32_t lim = dashPwm * (int32_t)DASH_HS_REL_PCT / 100;
                    if (lim > (int32_t)DASH_HS_STEER_MAX) { lim = (int32_t)DASH_HS_STEER_MAX; }
                    if (lim < 1) { lim = 1; }
                    if (s > lim)       { s = lim; }
                    else if (s < -lim) { s = -lim; }
                    steer = (int16_t)s;
                }
            }
#endif
            Drive_NoteSource(DRV_SRC_DASH);
            {
                /* 2026-12-17 V1.115: 右轮额外减 DASH_R_BIAS, 抵消起步固定左偏
                 * 2026-12-17 V1.116: 偏置按缓升比例缩放 biasEff = DASH_R_BIAS*dashPwm/START_RAMP_PWM
                 *   (起步 dashPwm=START_PWM(15) 时按比例缩小, 升到顶 START_RAMP_PWM(36) 时才是满值 DASH_R_BIAS),
                 *   避免起步瞬间右轮被偏置扣到几乎不动反而往左拧。DASH_R_BIAS=0 时本项恒 0(偏置关闭)。 */
                int32_t biasEff = ((int32_t)DASH_R_BIAS * dashPwm + ((int32_t)START_RAMP_PWM / 2))
                                  / (int32_t)START_RAMP_PWM;
                int32_t lw = dashPwm + (int32_t)steer;
                int32_t rw = dashPwm - (int32_t)steer - biasEff;
                if (lw < 0) { lw = 0; }
                if (rw < 0) { rw = 0; }
                Drive_SetWheel((int16_t)lw, (int16_t)rw);
            }
        }
    }

    if (s_dashHitMs == 0U) {
        if (LineSensor_IsAllBlack(sensorMask) != 0U) {   /* 厚横线: 8 路全部压线 (0xFF) */
            s_dashHit   = 1U;
            s_dashHitMs = Tick_GetMs();
            s_dashHitMm = Odometer_GetMm();   /* V1.116: 记下压线里程, 按里程冲 START_CROSS_MM */
            Serial_SendString(">> dash: hit finish line\r\n");
        }
    }

    if (s_dashHitMs != 0U) {
        /* 2026-12-17 V1.116: 按里程冲段(压线后走满 START_CROSS_MM 才开 seg0);
         * 超时兜底仅防编码器不健康时卡死。 */
        int32_t crossMm = Odometer_GetMm() - s_dashHitMm;
        if ((crossMm >= (int32_t)START_CROSS_MM) ||
            (Tick_ElapsedMs(s_dashHitMs) > (uint32_t)START_CROSS_TIMEOUT_MS)) {
            s_dashArmed  = 0U;
            s_dashActive = 0U;
            s_dashHit    = 0U;
            s_dashStartMs = 0U;
            s_dashHitMs  = 0U;
            s_dashHitMm  = 0;
            Serial_SendString(">> dash crossed -> START FINAL ROUTE\r\n");
            RoutePlan_Start();
            return 0U;
        }
    } else if (elapsed > (uint32_t)START_TIMEOUT_MS) {
        Drive_Stop();
        s_dashArmed  = 0U;
        s_dashActive = 0U;
        s_dashHit    = 0U;
        s_dashStartMs = 0U;
        s_dashHitMs  = 0U;
        Serial_SendString(">> dash timeout -> START FINAL ROUTE anyway\r\n");
        RoutePlan_Start();
        return 0U;
    }
    return 1U;
}
