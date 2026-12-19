#include "Board_BSP.h"

#include <math.h>
#include <stddef.h>

#include "stm32f4xx.h"

#include "Car_Config.h"
#include "Emm_V5.h"
#include "LED.h"
#include "swith.h"
#include "uart6_ckp.h"

/*
 * STM32F407ZG 新增外设接线表（零冲突复用原工程 CAN / 串口屏 / 按键 / LED）：
 *   USART3 : PB10(TX)/PB11(RX) + DMA1_Stream1 Ch4 -> 思岚 S2 (1Mbps)
 *   UART4  : PC10(TX)/PC11(RX) + DMA1_Stream2 Ch4 -> Odom1_lite(921600) / OPS(115200)
 *   TIM7   : 84MHz -> 1ms 滴答 + 20ms 控制周期标志
 *   CAN1   : PA11/PA12 -> 四轮 Emm_V5（FL=2, FR=1, RL=3, RR=4）
 *   PC9    : 唯一启动按钮（按下接地低电平）
 *   PE2    : 选区拨码（悬空高=1区，接地低=2区）
 *   USART6 : PC6(TX) -> 淘晶驰串口屏
 */

static volatile uint32_t s_tick_ms = 0;
static volatile bool s_tick_20ms = false;
static volatile uint8_t s_div_ms = 0;

static uint8_t s_lidar_dma[BSP_LIDAR_DMA_SIZE];
static uint16_t s_lidar_pos = 0;

static uint8_t s_odom_dma[BSP_ODOM_DMA_SIZE];
static uint16_t s_odom_pos = 0;

static uint8_t s_key_cnt = 0;
static bool s_key_latched = false;
static uint32_t s_led_ms = 0;

static const uint8_t k_wheel_ids[WHEEL_NUM] = {
    WHEEL_ID_FL, WHEEL_ID_FR, WHEEL_ID_RL, WHEEL_ID_RR
};
static const int8_t k_wheel_dirs[WHEEL_NUM] = {
    WHEEL_DIR_FL, WHEEL_DIR_FR, WHEEL_DIR_RL, WHEEL_DIR_RR
};

typedef void (*RxFeedFn)(void *ctx, const uint8_t *buf, uint16_t len, uint32_t now_ms);

/* 底层配置辅助函数声明 */
static void Init_Tim7(void);
static void Init_ZonePin(void);
static void Init_Usart3Lidar(uint32_t baud);
static void Init_Uart4Odom(uint32_t baud);
static void Init_RxDma(DMA_Stream_TypeDef *stream, uint32_t ch, uint32_t flags,
                       uint32_t periph_addr, uint8_t *buf, uint16_t size, uint32_t prio);
static void SendBlocking(USART_TypeDef *usart, const uint8_t *data, uint16_t len);
static uint16_t DrainDmaRing(USART_TypeDef *usart, DMA_Stream_TypeDef *stream,
                             uint8_t *buf, uint16_t size, uint16_t *read_pos,
                             RxFeedFn feed, void *ctx, uint32_t now_ms);
static void FeedLidarCb(void *ctx, const uint8_t *buf, uint16_t len, uint32_t now_ms);
static void FeedOdomCb(void *ctx, const uint8_t *buf, uint16_t len, uint32_t now_ms);
static void WaitCanReady(void);

/* ==================== 1. 初始化与时间节拍 ==================== */

void BSP_NavInit(Odom_Type odom_type)
{
    uint32_t odom_baud = (odom_type == ODOM_OPS) ? OPS_BAUD : ODOM1_BAUD;
    s_tick_ms = 0;
    s_tick_20ms = false;
    s_div_ms = 0;
    s_key_cnt = 0;
    s_key_latched = false;
    s_led_ms = 0;

    Swith_Init();                       // PC9 启动按键
    Init_ZonePin();                     // PE2 选区拨码
    Init_Usart3Lidar(LIDAR_BAUD);       // 思岚 S2 串口 DMA
    Init_Uart4Odom(odom_baud);          // 里程计串口 DMA
    Init_Tim7();                        // 1ms/20ms 时基
}

uint32_t BSP_GetMs(void)
{
    return s_tick_ms;
}

bool BSP_TakeTick20ms(void)
{
    if (s_tick_20ms) {
        s_tick_20ms = false;
        return true;
    }
    return false;
}

/* ==================== 2. 按键、拨码、串口屏与 LED ==================== */

bool BSP_IsStartPressed(void)
{
    if (swith_out() == 0) {             // PC9 低电平表示按下，连续 2 次消抖
        if (s_key_cnt < 255) {
            s_key_cnt++;
        }
        if (s_key_cnt >= BSP_KEY_DEBOUNCE) {
            s_key_latched = true;
        }
    } else {
        s_key_cnt = 0;
    }
    return s_key_latched;
}

uint8_t BSP_ReadZoneSwitch(void)
{
    return (GPIO_ReadInputDataBit(GPIOE, GPIO_Pin_2) == Bit_RESET) ? START_ZONE_2 : START_ZONE_1;
}

void BSP_ScreenSend(const char *cmd)
{
    if (cmd == NULL) {
        return;
    }
    HMISends((char *)cmd);
    HMISendb(0xFF);                     // 淘晶驰协议结束符 0xFF 0xFF 0xFF
}

void BSP_LedHeartbeat(uint32_t now_ms, bool is_fault)
{
    uint32_t period = is_fault ? 100U : 300U;   // 故障快闪 100ms，正常慢闪 300ms
    if ((uint32_t)(now_ms - s_led_ms) >= period) {
        s_led_ms = now_ms;
        LED_Toggle2();
    }
}

/* ==================== 3. 雷达与里程计 DMA 收发 ==================== */

void BSP_LidarSend(const uint8_t *data, uint16_t len)
{
    SendBlocking(USART3, data, len);
}

uint16_t BSP_LidarRead(Lidar_Dev *lidar, uint32_t now_ms)
{
    return DrainDmaRing(USART3, DMA1_Stream1, s_lidar_dma, BSP_LIDAR_DMA_SIZE,
                        &s_lidar_pos, FeedLidarCb, lidar, now_ms);
}

void BSP_OdomSend(const uint8_t *data, uint16_t len)
{
    SendBlocking(UART4, data, len);
}

uint16_t BSP_OdomRead(Odom_Dev *odom, uint32_t now_ms)
{
    return DrainDmaRing(UART4, DMA1_Stream2, s_odom_dma, BSP_ODOM_DMA_SIZE,
                        &s_odom_pos, FeedOdomCb, odom, now_ms);
}

/* ==================== 4. CAN 底盘电机控制 ==================== */

void BSP_MotorEnable(bool enable)
{
    for (int i = 0; i < WHEEL_NUM; i++) {
        WaitCanReady();
        Emm_V5_En_Control(k_wheel_ids[i], enable, false);
    }
}

void BSP_MotorSetRpm(const float rpm[WHEEL_NUM])
{
    if (rpm == NULL) {
        return;
    }
    for (int i = 0; i < WHEEL_NUM; i++) {
        float signed_rpm = rpm[i] * (float)k_wheel_dirs[i];
        uint8_t dir = (signed_rpm >= 0.0f) ? 0 : 1;     // 0=正转, 1=反转
        uint32_t mag = (uint32_t)(fabsf(signed_rpm) + 0.5f);
        uint16_t vel = (mag > 5000U) ? 5000U : (uint16_t)mag;

        WaitCanReady();
        Emm_V5_Vel_Control(k_wheel_ids[i], dir, vel, CAR_MOTOR_ACCEL_REG, true);
    }
    WaitCanReady();
    Emm_V5_Synchronous_motion(0x00);                    // 广播同步出发
}

void BSP_MotorStop(void)
{
    WaitCanReady();
    Emm_V5_Stop_Now(0x00, false);                       // 广播急停
}

/* ==================== 5. 底层寄存器初始化与 TIM7 中断 ==================== */

void TIM7_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM7, TIM_IT_Update) != RESET) {
        s_tick_ms++;
        s_div_ms++;
        if (s_div_ms >= CAR_CTRL_PERIOD_MS) {
            s_div_ms = 0;
            s_tick_20ms = true;
        }
        TIM_ClearITPendingBit(TIM7, TIM_IT_Update);
    }
}

static void Init_Tim7(void)
{
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM7, ENABLE);

    TIM_TimeBaseInitTypeDef tim;
    tim.TIM_Prescaler = 84 - 1;         // 84MHz / 84 = 1MHz
    tim.TIM_CounterMode = TIM_CounterMode_Up;
    tim.TIM_Period = 1000 - 1;          // 1ms 中断一次
    tim.TIM_ClockDivision = TIM_CKD_DIV1;
    tim.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM7, &tim);

    TIM_ClearFlag(TIM7, TIM_FLAG_Update);
    TIM_ITConfig(TIM7, TIM_IT_Update, ENABLE);

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    NVIC_InitTypeDef nvic;
    nvic.NVIC_IRQChannel = TIM7_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 1;
    nvic.NVIC_IRQChannelSubPriority = 0;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);

    TIM_Cmd(TIM7, ENABLE);
}

static void Init_ZonePin(void)
{
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOE, ENABLE);
    GPIO_InitTypeDef gpio;
    gpio.GPIO_Pin = GPIO_Pin_2;         // PE2 拨码
    gpio.GPIO_Mode = GPIO_Mode_IN;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(GPIOE, &gpio);
}

static void Init_RxDma(DMA_Stream_TypeDef *stream, uint32_t ch, uint32_t flags,
                       uint32_t periph_addr, uint8_t *buf, uint16_t size, uint32_t prio)
{
    DMA_DeInit(stream);
    while (DMA_GetCmdStatus(stream) != DISABLE) {
    }
    DMA_ClearFlag(stream, flags);

    DMA_InitTypeDef dma;
    DMA_StructInit(&dma);
    dma.DMA_Channel = ch;
    dma.DMA_PeripheralBaseAddr = periph_addr;
    dma.DMA_Memory0BaseAddr = (uint32_t)buf;
    dma.DMA_DIR = DMA_DIR_PeripheralToMemory;
    dma.DMA_BufferSize = size;
    dma.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
    dma.DMA_MemoryInc = DMA_MemoryInc_Enable;
    dma.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
    dma.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;
    dma.DMA_Mode = DMA_Mode_Circular;
    dma.DMA_Priority = prio;
    dma.DMA_FIFOMode = DMA_FIFOMode_Disable;
    dma.DMA_FIFOThreshold = DMA_FIFOThreshold_HalfFull;
    dma.DMA_MemoryBurst = DMA_MemoryBurst_Single;
    dma.DMA_PeripheralBurst = DMA_PeripheralBurst_Single;
    DMA_Init(stream, &dma);
    DMA_Cmd(stream, ENABLE);
}

static void Init_Usart3Lidar(uint32_t baud)
{
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB | RCC_AHB1Periph_DMA1, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource10, GPIO_AF_USART3);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource11, GPIO_AF_USART3);

    GPIO_InitTypeDef gpio;
    gpio.GPIO_Pin = GPIO_Pin_10 | GPIO_Pin_11;
    gpio.GPIO_Mode = GPIO_Mode_AF;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(GPIOB, &gpio);

    USART_DeInit(USART3);
    USART_InitTypeDef usart;
    USART_StructInit(&usart);
    usart.USART_BaudRate = baud;
    usart.USART_WordLength = USART_WordLength_8b;
    usart.USART_StopBits = USART_StopBits_1;
    usart.USART_Parity = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART3, &usart);

    s_lidar_pos = 0;
    Init_RxDma(DMA1_Stream1, DMA_Channel_4,
               DMA_FLAG_FEIF1 | DMA_FLAG_DMEIF1 | DMA_FLAG_TEIF1 | DMA_FLAG_HTIF1 | DMA_FLAG_TCIF1,
               (uint32_t)&(USART3->DR), s_lidar_dma, BSP_LIDAR_DMA_SIZE, DMA_Priority_High);
    USART_DMACmd(USART3, USART_DMAReq_Rx, ENABLE);
    USART_Cmd(USART3, ENABLE);
}

static void Init_Uart4Odom(uint32_t baud)
{
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC | RCC_AHB1Periph_DMA1, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_UART4, ENABLE);
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource10, GPIO_AF_UART4);
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource11, GPIO_AF_UART4);

    GPIO_InitTypeDef gpio;
    gpio.GPIO_Pin = GPIO_Pin_10 | GPIO_Pin_11;
    gpio.GPIO_Mode = GPIO_Mode_AF;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(GPIOC, &gpio);

    USART_DeInit(UART4);
    /* 高速 921600bps 下必须在 USART_Init 之前开启 8 倍过采样 */
    if (baud >= 460800U) {
        USART_OverSampling8Cmd(UART4, ENABLE);
    }
    USART_InitTypeDef usart;
    USART_StructInit(&usart);
    usart.USART_BaudRate = baud;
    usart.USART_WordLength = USART_WordLength_8b;
    usart.USART_StopBits = USART_StopBits_1;
    usart.USART_Parity = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(UART4, &usart);

    s_odom_pos = 0;
    Init_RxDma(DMA1_Stream2, DMA_Channel_4,
               DMA_FLAG_FEIF2 | DMA_FLAG_DMEIF2 | DMA_FLAG_TEIF2 | DMA_FLAG_HTIF2 | DMA_FLAG_TCIF2,
               (uint32_t)&(UART4->DR), s_odom_dma, BSP_ODOM_DMA_SIZE, DMA_Priority_VeryHigh);
    USART_DMACmd(UART4, USART_DMAReq_Rx, ENABLE);
    USART_Cmd(UART4, ENABLE);
}

static void SendBlocking(USART_TypeDef *usart, const uint8_t *data, uint16_t len)
{
    if (usart == NULL || data == NULL || len == 0) {
        return;
    }
    for (uint16_t i = 0; i < len; i++) {
        uint32_t spin = 0;
        while (USART_GetFlagStatus(usart, USART_FLAG_TXE) == RESET && spin < 200000U) {
            spin++;
        }
        USART_SendData(usart, data[i]);
    }
    uint32_t spin = 0;
    while (USART_GetFlagStatus(usart, USART_FLAG_TC) == RESET && spin < 200000U) {
        spin++;
    }
}

static uint16_t DrainDmaRing(USART_TypeDef *usart, DMA_Stream_TypeDef *stream,
                             uint8_t *buf, uint16_t size, uint16_t *read_pos,
                             RxFeedFn feed, void *ctx, uint32_t now_ms)
{
    /* 顺手清掉 ORE/NE/FE/PE 错误标志，避免串口卡死 */
    if ((usart->SR & (USART_FLAG_ORE | USART_FLAG_NE | USART_FLAG_FE | USART_FLAG_PE)) != 0U) {
        volatile uint16_t sr = usart->SR;
        volatile uint16_t dr = usart->DR;
        (void)sr;
        (void)dr;
    }

    uint16_t write_pos = (uint16_t)(size - DMA_GetCurrDataCounter(stream));
    if (write_pos >= size) {
        write_pos = 0;
    }
    if (write_pos == *read_pos) {
        return 0;
    }

    uint16_t cnt = 0;
    if (write_pos > *read_pos) {
        cnt = (uint16_t)(write_pos - *read_pos);
        if (ctx != NULL && feed != NULL) {
            feed(ctx, &buf[*read_pos], cnt, now_ms);
        }
    } else {
        uint16_t tail = (uint16_t)(size - *read_pos);
        if (ctx != NULL && feed != NULL && tail > 0) {
            feed(ctx, &buf[*read_pos], tail, now_ms);
        }
        if (ctx != NULL && feed != NULL && write_pos > 0) {
            feed(ctx, buf, write_pos, now_ms);
        }
        cnt = (uint16_t)(tail + write_pos);
    }
    *read_pos = write_pos;
    return cnt;
}

static void FeedLidarCb(void *ctx, const uint8_t *buf, uint16_t len, uint32_t now_ms)
{
    Lidar_FeedBytes((Lidar_Dev *)ctx, buf, len, now_ms);
}

static void FeedOdomCb(void *ctx, const uint8_t *buf, uint16_t len, uint32_t now_ms)
{
    Odom_FeedBytes((Odom_Dev *)ctx, buf, len, now_ms);
}

static void WaitCanReady(void)
{
    uint32_t spin = 0;
    while (((CAN1->TSR & (CAN_TSR_TME0 | CAN_TSR_TME1 | CAN_TSR_TME2)) == 0U) && spin < 50000U) {
        spin++;
    }
}
