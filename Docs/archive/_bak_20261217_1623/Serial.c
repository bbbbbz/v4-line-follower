#include "Serial.h"

/*
 * ===== TB6612 新车 (2026-12-15): 蓝牙 HC-06 走 USART3 =====
 * 老车 USART1 在 PA9/PA10; 新车 HC-06 焊在 PB10(RXD)/PB11(TXD)。
 * STM32 的 USART3_TX=PB10, RX=PB11, 外设挂在 APB1 (不是 APB2)。
 * 注意原理图丝印 "RXD/TXD" 是模块侧视角: 模块 RXD 接 MCU 的 TX(PB10),
 * 模块 TXD 接 MCU 的 RX(PB11), 所以这里 TX=PB10 / RX=PB11 是 MCU 侧。
 */
#define SERIAL_USART        USART3
#define SERIAL_GPIO         GPIOB
#define SERIAL_GPIO_CLK     RCC_APB2Periph_GPIOB
#define SERIAL_USART_CLK    RCC_APB1Periph_USART3
#define SERIAL_TX_PIN       GPIO_Pin_10     /* PB10 -> HC-06 RXD */
#define SERIAL_RX_PIN       GPIO_Pin_11     /* PB11 -> HC-06 TXD */
/* 2026-11-07: 9600 -> 115200。
 *
 * 模块已由用户手动改到 115200（用 AT+BAUD8 设置，CH340 直连验证 AT+VERSION 正常回应）：
 *   - 9600 时发 AT 全无回应，一度误判为"模块不支持 AT"
 *   - 实际是模块出厂/当时并非 9600，改用 115200 后 AT+VERSION 正常应答
 *   - AT+BAUD 参数表：4=9600, 5=19200, 6=38400, 7=57600, 8=115200, 9=128000
 *     （注意 8 才是 115200，9 是 128000，别搞错）
 *
 * 【2026-11-15 实测修订】状态行早已不是 176 字节：v6.2 实测平均 295 字节，
 * 115200 下需 295*10/115200 = 25.6ms，比原来的 20ms 打印周期还长；
 * 再叠加 main.c「掩码一变就打完整状态行」的事件打印，主循环被拖到 ~32ms/拍。
 * 现配置：中断发送(=1) + REPORT_PERIOD_CFG=50ms + 掩码事件改打短行 [M]。
 * 回退旧行为：-DSERIAL_TX_INTERRUPT_MODE=0
 *
 * 回退: 若模块被 AT+DEFAULT 恢复成 9600，这里改回 9600 即可。 */
#define SERIAL_BAUDRATE     115200

#define SERIAL_RX_MASK      (SERIAL_RX_BUFFER_SIZE - 1U)

/*
 * ===== 发送模式开关 (2026-11-07 新增; V3 净身 2026-12-13) =====
 *
 * SERIAL_TX_INTERRUPT_MODE = 1 : 环形缓冲 + TXE 中断发送（本工程固定用这个）
 *   Serial_SendByte() 只把字节塞进缓冲区就返回，不再死等。
 *   9600 下打一行 176 字节，主循环占用从 183ms 降到约 2us，
 *   控制环可以保持 5ms 周期不被拖慢。
 *
 * SERIAL_TX_INTERRUPT_MODE = 0 : 原来的阻塞发送 —— **实现已删除**。
 *   该分支自 2026-11-15 起从未被编译进任何一版（快环四件套之一，恒为 1），
 *   保留只会让人以为还能回退。写成 0 现在直接 #error，避免静默走错路。
 *   真要回退阻塞发送，从 V2.21 的 Serial.c 把那段 #else 抄回来即可。
 */
#ifndef SERIAL_TX_INTERRUPT_MODE
#define SERIAL_TX_INTERRUPT_MODE    1   /* 2026-11-15: 0=阻塞(旧) 1=TXE中断(可用 -D 回退) */
#endif

#if (SERIAL_TX_INTERRUPT_MODE != 0) && (SERIAL_TX_INTERRUPT_MODE != 1)
#error "SERIAL_TX_INTERRUPT_MODE must be 0 or 1"
#endif

/* 发送环形缓冲区大小, 必须是 2 的幂。512 字节约能容纳 2.9 行状态输出 */
#define SERIAL_TX_BUFFER_SIZE   512U
#define SERIAL_TX_MASK          (SERIAL_TX_BUFFER_SIZE - 1U)

static volatile uint8_t  s_rxBuffer[SERIAL_RX_BUFFER_SIZE];
static volatile uint16_t s_rxHead = 0;      /* 写入位置(中断) */
static volatile uint16_t s_rxTail = 0;      /* 读取位置(主循环) */

#if SERIAL_TX_INTERRUPT_MODE
static volatile uint8_t  s_txBuffer[SERIAL_TX_BUFFER_SIZE];
static volatile uint16_t s_txHead = 0;      /* 写入位置(主循环) */
static volatile uint16_t s_txTail = 0;      /* 读取位置(中断) */
/* 统计: 因缓冲区满而被迫等待的次数, 便于评估缓冲是否够大 */
static volatile uint32_t s_txStallCount = 0;
#endif

void Serial_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    /* USART3 挂 APB1, GPIO 挂 APB2 —— 两条时钟线分别使能 */
    RCC_APB2PeriphClockCmd(SERIAL_GPIO_CLK, ENABLE);
    RCC_APB1PeriphClockCmd(SERIAL_USART_CLK, ENABLE);

    /* TX: 复用推挽输出 */
    GPIO_InitStructure.GPIO_Pin   = SERIAL_TX_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(SERIAL_GPIO, &GPIO_InitStructure);

    /* RX: 上拉输入, 悬空时不会产生随机起始位 */
    GPIO_InitStructure.GPIO_Pin  = SERIAL_RX_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(SERIAL_GPIO, &GPIO_InitStructure);

    USART_InitStructure.USART_BaudRate            = SERIAL_BAUDRATE;
    USART_InitStructure.USART_WordLength          = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits            = USART_StopBits_1;
    USART_InitStructure.USART_Parity              = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(SERIAL_USART, &USART_InitStructure);

#if SERIAL_TX_INTERRUPT_MODE
    /*
     * 发送缓冲区与索引必须在使能中断之前清零。
     * TXE 中断此时先不开: Serial_SendByte() 第一次发现缓冲区为空时会自己打开,
     * 避免刚使能 USART 就进中断去读空缓冲区。
     */
    s_txHead        = 0U;
    s_txTail        = 0U;
    s_txStallCount  = 0U;
#endif

    /* 使能接收中断(同时打开溢出/帧错中断, 由 ISR 统一清标志) */
    USART_ITConfig(SERIAL_USART, USART_IT_RXNE, ENABLE);
    USART_ITConfig(SERIAL_USART, USART_IT_ERR, ENABLE);

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    NVIC_InitStructure.NVIC_IRQChannel                   = USART3_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    USART_Cmd(SERIAL_USART, ENABLE);
}

void Serial_IsrPush(uint8_t byte)
{
    uint16_t next = (uint16_t)((s_rxHead + 1U) & SERIAL_RX_MASK);

    if (next == s_rxTail) {
        /* 缓冲区已满: 丢弃最新字节, 保留先前数据 */
        return;
    }
    s_rxBuffer[s_rxHead] = byte;
    s_rxHead = next;
}

void Serial_IsrHandler(void)
{
    uint32_t sr = SERIAL_USART->SR;

#if SERIAL_TX_INTERRUPT_MODE
    /*
     * 发送分支必须放在最前面。
     * 原因: 接收分支末尾有 return, 若放在后面, 一旦同时有接收数据,
     *       发送中断会被饿死, 输出卡住。
     *
     * 送出一个字节后如果缓冲区空了, 立即关掉 TXE 中断 ——
     * 否则 TXE 恒为置位状态, 会不停进中断把主循环饿死。
     */
    if (sr & USART_FLAG_TXE) {
        if (Serial_IsrTxNext() == 0U) {
            USART_ITConfig(SERIAL_USART, USART_IT_TXE, DISABLE);
        }
    }
#endif

    /* 收到数据: 读 DR 会自动清 RXNE */
    if (sr & USART_FLAG_RXNE) {
        Serial_IsrPush((uint8_t)(SERIAL_USART->DR & 0xFFU));
        return;
    }

    /*
     * 溢出/帧错/噪声: 必须先读 SR 再读 DR 才能清标志。
     * 不清会反复进中断, 导致主循环饿死。
     */
    if (sr & (USART_FLAG_ORE | USART_FLAG_FE | USART_FLAG_NE | USART_FLAG_PE)) {
        (void)SERIAL_USART->DR;
    }
}

uint8_t Serial_GetRxData(uint8_t *data)
{
    if (s_rxHead == s_rxTail) {
        return 0;
    }
    *data = s_rxBuffer[s_rxTail];
    s_rxTail = (uint16_t)((s_rxTail + 1U) & SERIAL_RX_MASK);
    return 1;
}

uint16_t Serial_GetRxCount(void)
{
    return (uint16_t)((s_rxHead - s_rxTail) & SERIAL_RX_MASK);
}

#if SERIAL_TX_INTERRUPT_MODE

/*
 * 发送一个字节(非阻塞)。
 *
 * 流程:
 *   1. 算下一个写位置; 若与读位置重合说明缓冲区满 -> 只能等中断腾出空间
 *   2. 写入缓冲区并推进 head
 *   3. 若本次是"从空变非空", 打开 TXE 中断, 由 ISR 开始搬运
 *
 * 并发说明:
 *   - head 只由主循环写, tail 只由中断写, 二者互不冲突;
 *   - 读 head 时它不会被别人改, 所以"缓冲区满"判断用快照是安全的。
 */
void Serial_SendByte(uint8_t byte)
{
    uint16_t next = (uint16_t)((s_txHead + 1U) & SERIAL_TX_MASK);

    /*
     * 缓冲区满: 等中断把数据搬走。
     * 注意 next 必须在循环里重算 —— 否则 tail 前进后 next 仍是旧值,
     * 条件永远成立, 会死在这里。
     */
    while (next == s_txTail) {
        s_txStallCount++;
        /* 确保 TXE 中断是开着的, 否则中断不来, tail 永远不会动 */
        USART_ITConfig(SERIAL_USART, USART_IT_TXE, ENABLE);
        next = (uint16_t)((s_txHead + 1U) & SERIAL_TX_MASK);
    }

    /* 写入前先记下"写之前是否为空", 这个判断必须用旧 head */
    {
        uint8_t wasEmpty = (s_txHead == s_txTail) ? 1U : 0U;

        s_txBuffer[s_txHead] = byte;
        s_txHead = next;

        /*
         * 只有从"空"变为"非空"时才需要启动中断。
         * 若本来就有数据在排队, 说明 TXE 中断已经开着, ISR 会继续搬。
         *
         * 这里用 wasEmpty 快照而不是 "s_txTail == s_txHead-1":
         * 后者在缓冲区绕回时会产生误判。
         */
        if (wasEmpty) {
            USART_ITConfig(SERIAL_USART, USART_IT_TXE, ENABLE);
        }
    }
}

/* 供中断调用: 送出一个待发字节, 返回 0 表示已无数据可发 */
uint8_t Serial_IsrTxNext(void)
{
    uint16_t tail = s_txTail;

    if (tail == s_txHead) {
        return 0U;                      /* 缓冲区空 */
    }

    USART_SendData(SERIAL_USART, s_txBuffer[tail]);
    s_txTail = (uint16_t)((tail + 1U) & SERIAL_TX_MASK);
    return 1U;
}

/* 还有多少字节在排队 */
uint16_t Serial_GetTxPending(void)
{
    return (uint16_t)((s_txHead - s_txTail) & SERIAL_TX_MASK);
}

/* 被迫等待缓冲区的累计次数(调试用) */
uint32_t Serial_GetTxStallCount(void)
{
    return s_txStallCount;
}

/* 等待所有排队数据发送完毕。仅用于需要确保输出完整的场合(如复位前)。 */
void Serial_Flush(void)
{
    while (s_txHead != s_txTail) {
        /* 确保中断在跑, 否则永远出不去 */
        USART_ITConfig(SERIAL_USART, USART_IT_TXE, ENABLE);
    }
}

#else   /* ===== 阻塞发送实现已删除 (V3 净身 2026-12-13) ===== */
#error "SERIAL_TX_INTERRUPT_MODE=0 的阻塞发送实现已删除; 本工程固定用 TXE 中断发送(=1)"
#endif  /* SERIAL_TX_INTERRUPT_MODE */

void Serial_SendString(const char *str)
{
    while (*str != '\0') {
        Serial_SendByte((uint8_t)(*str));
        str++;
    }
}

void Serial_SendUint(uint32_t value)
{
    char    buf[11];
    uint8_t i = 0;

    if (value == 0U) {
        Serial_SendByte('0');
        return;
    }

    while (value > 0U && i < sizeof(buf)) {
        buf[i++] = (char)('0' + (value % 10U));
        value /= 10U;
    }
    while (i > 0U) {
        Serial_SendByte((uint8_t)buf[--i]);
    }
}

void Serial_SendInt(int32_t value)
{
    uint32_t magnitude;

    if (value < 0) {
        Serial_SendByte('-');
        /* 先 +1 再取反, 避免 INT32_MIN 取负溢出 */
        magnitude = (uint32_t)(-(value + 1)) + 1U;
    } else {
        magnitude = (uint32_t)value;
    }
    Serial_SendUint(magnitude);
}

void Serial_SendHex(uint32_t value, uint8_t digits)
{
    static const char hexChars[] = "0123456789ABCDEF";
    int8_t i;

    if (digits == 0U || digits > 8U) {
        digits = 8U;
    }
    for (i = (int8_t)(digits - 1U); i >= 0; i--) {
        Serial_SendByte((uint8_t)hexChars[(value >> (4U * (uint8_t)i)) & 0x0FU]);
    }
}
