/*
 * =====================================================================
 * Serial.c —— 蓝牙调试串口 (USART3)
 * ---------------------------------------------------------------------
 * 所属层次 : 板级
 * 调用节拍 : USART3 中断收发 / 主循环按需发送
 * 输入     : USART3 RX (PB11) 中断
 * 输出     : USART3 TX (PB10) 中断发送
 * 关键参数 : 115200 8N1 · RX 环 64B · TX 环 512B · TXE 中断发送
 * 硬件依赖 : USART3 (PB10=TX, PB11=RX), NVIC 中断
 * =====================================================================
 */

#include "Serial.h"

#define SERIAL_USART        USART3
#define SERIAL_GPIO         GPIOB
#define SERIAL_GPIO_CLK     RCC_APB2Periph_GPIOB
#define SERIAL_USART_CLK    RCC_APB1Periph_USART3
#define SERIAL_TX_PIN       GPIO_Pin_10
#define SERIAL_RX_PIN       GPIO_Pin_11

#define SERIAL_BAUDRATE     115200

#define SERIAL_RX_MASK      (SERIAL_RX_BUFFER_SIZE - 1U)

/* 0 = 阻塞发送(已废弃), 1 = TXE 中断发送; 本工程固定用 1 */
#ifndef SERIAL_TX_INTERRUPT_MODE
#define SERIAL_TX_INTERRUPT_MODE    1
#endif

#if (SERIAL_TX_INTERRUPT_MODE != 0) && (SERIAL_TX_INTERRUPT_MODE != 1)
#error "SERIAL_TX_INTERRUPT_MODE must be 0 or 1"
#endif

#define SERIAL_TX_BUFFER_SIZE   512U
#define SERIAL_TX_MASK          (SERIAL_TX_BUFFER_SIZE - 1U)

/* ---------- RX 环形缓冲 (中断写, 主循环读) ---------- */
static volatile uint8_t  s_rxBuffer[SERIAL_RX_BUFFER_SIZE];
static volatile uint16_t s_rxHead = 0;
static volatile uint16_t s_rxTail = 0;

/* ---------- TX 环形缓冲 (主循环写, 中断读) ---------- */
#if SERIAL_TX_INTERRUPT_MODE
static volatile uint8_t  s_txBuffer[SERIAL_TX_BUFFER_SIZE];
static volatile uint16_t s_txHead = 0;
static volatile uint16_t s_txTail = 0;
static volatile uint32_t s_txStallCount = 0;
#endif

/*
 * 初始化 USART3 引脚、115200 8N1 参数与收发中断。
 * 副作用: 打开 USART3 时钟、配置 PB10/PB11、开 NVIC。
 */
void Serial_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_APB2PeriphClockCmd(SERIAL_GPIO_CLK, ENABLE);
    RCC_APB1PeriphClockCmd(SERIAL_USART_CLK, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = SERIAL_TX_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(SERIAL_GPIO, &GPIO_InitStructure);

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
    s_txHead        = 0U;
    s_txTail        = 0U;
    s_txStallCount  = 0U;
#endif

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

/* 中断里把 1 字节写入 RX 环; 环满时丢弃 */
void Serial_IsrPush(uint8_t byte)
{
    uint16_t next = (uint16_t)((s_rxHead + 1U) & SERIAL_RX_MASK);

    if (next == s_rxTail) {
        return;
    }
    s_rxBuffer[s_rxHead] = byte;
    s_rxHead = next;
}

/*
 * USART3 中断服务: 先处理 TXE 继续发环里的字节, 再收 RXNE;
 * 奇偶/帧/溢出错误读 DR 清除标志。
 */
void Serial_IsrHandler(void)
{
    uint32_t sr = SERIAL_USART->SR;

#if SERIAL_TX_INTERRUPT_MODE
    if (sr & USART_FLAG_TXE) {
        if (Serial_IsrTxNext() == 0U) {
            USART_ITConfig(SERIAL_USART, USART_IT_TXE, DISABLE);
        }
    }
#endif

    if (sr & USART_FLAG_RXNE) {
        Serial_IsrPush((uint8_t)(SERIAL_USART->DR & 0xFFU));
        return;
    }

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
 * 阻塞写 1 字节到 TX 环; 环满时反复打开 TXE 等中断腾位置 (带 stall 计数)。
 * 调用上下文: 主循环或任意非 USART3 中断。
 */
void Serial_SendByte(uint8_t byte)
{
    uint16_t next = (uint16_t)((s_txHead + 1U) & SERIAL_TX_MASK);

    while (next == s_txTail) {
        s_txStallCount++;
        USART_ITConfig(SERIAL_USART, USART_IT_TXE, ENABLE);
        next = (uint16_t)((s_txHead + 1U) & SERIAL_TX_MASK);
    }

    {
        uint8_t wasEmpty = (s_txHead == s_txTail) ? 1U : 0U;

        s_txBuffer[s_txHead] = byte;
        s_txHead = next;

        /* 环从空变非空才需要点火 TXE 中断 */
        if (wasEmpty) {
            USART_ITConfig(SERIAL_USART, USART_IT_TXE, ENABLE);
        }
    }
}

/* 中断里发送 TX 环下一个字节; 返回 0 表示环空 */
uint8_t Serial_IsrTxNext(void)
{
    uint16_t tail = s_txTail;

    if (tail == s_txHead) {
        return 0U;
    }

    USART_SendData(SERIAL_USART, s_txBuffer[tail]);
    s_txTail = (uint16_t)((tail + 1U) & SERIAL_TX_MASK);
    return 1U;
}

uint16_t Serial_GetTxPending(void)
{
    return (uint16_t)((s_txHead - s_txTail) & SERIAL_TX_MASK);
}

uint32_t Serial_GetTxStallCount(void)
{
    return s_txStallCount;
}

void Serial_Flush(void)
{
    while (s_txHead != s_txTail) {
        USART_ITConfig(SERIAL_USART, USART_IT_TXE, ENABLE);
    }
}

#else
#error "SERIAL_TX_INTERRUPT_MODE=0 的阻塞发送实现已删除; 本工程固定用 TXE 中断发送(=1)"
#endif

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
        /* 先转 uint32 再取负, 避免 INT32_MIN 溢出 */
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
