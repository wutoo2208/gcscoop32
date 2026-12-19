#include "Board_BSP.h"

#include <math.h>
#include <stddef.h>

#include "stm32f4xx.h"                  // STM32F407 标准外设库总头文件

#include "Car_Config.h"
#include "Emm_V5.h"
#include "LED.h"
#include "Lidar_S2.h"
#include "swith.h"
#include "uart6_ckp.h"

/*
 * ============================================================================
 * STM32F407ZG 外设接线与供电速查表
 * ============================================================================
 *   USART3 : PB10(TX) / PB11(RX) + DMA1_Stream1 Ch4 -> 思岚 RPLIDAR S2 (1Mbps)
 *            注意：雷达需独立 5V >= 1.5A 稳压供电，并与主控共地
 *   UART4  : PC10(TX) / PC11(RX) + DMA1_Stream2 Ch4 -> Odom1_lite (921600) / OPS-9 (115200)
 *            注意：921600bps 下必须在 USART_Init 之前开启 OVER8=1 (8倍过采样)
 *   TIM7   : APB1=84MHz 定时器时钟 -> 1ms 滴答中断 + 20ms 主闭环标志
 *   CAN1   : PA11(RX) / PA12(TX), 500kbps -> 四轮 Emm_V5（FL=2, FR=1, RL=3, RR=4）
 *   PC9    : 唯一物理启动按键（低电平按下，内置上拉，40ms 去抖自锁）
 *   PE2    : 1/2 号启停区拨码开关（高电平=1区，低电平=2区）
 *   USART6 : PC6(TX) -> 淘晶驰串口屏（沿用工程 uart6_ckp.c 初始化）
 * ============================================================================
 */

/* TIM7 中断维护的系统节拍变量 */
static volatile uint32_t s_tick_ms = 0;         // 上电运行毫秒计数
static volatile bool s_tick_20ms = false;       // 每 20ms 置位一次的闭环触发标志
static volatile uint8_t s_div_ms = 0;           // 1ms -> 20ms 分频计数器

/* 双串口 DMA 循环接收环形缓冲区与软件读指针 */
static uint8_t s_lidar_dma[BSP_LIDAR_DMA_SIZE]; // USART3 雷达 DMA 环形缓冲 (4KB)
static uint16_t s_lidar_pos = 0;                // 雷达 DMA 软件消费读指针
static uint8_t s_odom_dma[BSP_ODOM_DMA_SIZE];   // UART4 里程计 DMA 环形缓冲 (512B)
static uint16_t s_odom_pos = 0;                 // 里程计 DMA 软件消费读指针

/* 按键去抖自锁与心跳灯定时状态 */
static uint8_t s_key_cnt = 0;                   // 启动键连续低电平采样次数
static bool s_key_latched = false;              // 一经确认按下即锁存（防止赛中误抖复位）
static uint32_t s_led_ms = 0;                   // 上次翻转心跳灯的时间戳 (ms)

/* 四轮 CAN 地址表与正转极性表（顺序严格对齐 Wheel_Id: FL, FR, RL, RR） */
static const uint8_t k_wheel_ids[WHEEL_NUM] = {
    WHEEL_ID_FL, WHEEL_ID_FR, WHEEL_ID_RL, WHEEL_ID_RR
};
static const int8_t k_wheel_dirs[WHEEL_NUM] = {
    WHEEL_DIR_FL, WHEEL_DIR_FR, WHEEL_DIR_RL, WHEEL_DIR_RR
};

/* DMA 排干后的字节流回调函数指针类型 */
typedef void (*RxFeedFn)(const uint8_t *buf, uint16_t len, uint32_t now_ms);

/* 文件内底层初始化与收发辅助函数声明 */
static void Init_Tim7(void);
static void Init_ZonePin(void);
static void Init_Usart3Lidar(uint32_t baud);
static void Init_Uart4Odom(uint32_t baud);
static void Init_RxDma(DMA_Stream_TypeDef *stream, uint32_t ch, uint32_t flags,
                       uint32_t periph_addr, uint8_t *buf, uint16_t size, uint32_t prio);
static void SendBlocking(USART_TypeDef *usart, const uint8_t *data, uint16_t len);
static uint16_t DrainDmaRing(USART_TypeDef *usart, DMA_Stream_TypeDef *stream,
                             uint8_t *buf, uint16_t size, uint16_t *read_pos,
                             RxFeedFn feed, uint32_t now_ms);
static void WaitCanReady(void);

/* ==================== 1. 初始化与时间节拍 ==================== */

/**
  * 函    数：初始化导航栈用到的全部底层板级外设
  * 参    数：odom_type 里程计型号（决定 UART4 波特率与是否开 OVER8）
  * 返 回 值：无
  */
void BSP_NavInit(Odom_Type odom_type)
{
    /* 按里程计类型选择串口波特率：OPS-9 为 115200，Odom1_lite 为 921600 */
    uint32_t odom_baud = (odom_type == ODOM_OPS) ? OPS_BAUD : ODOM1_BAUD;

    /* 复位软节拍、按键消抖和 LED 计时状态 */
    s_tick_ms = 0;
    s_tick_20ms = false;
    s_div_ms = 0;
    s_key_cnt = 0;
    s_key_latched = false;
    s_led_ms = 0;

    /* 依次初始化启动键、选区拨码、雷达串口 DMA、里程计串口 DMA、TIM7 节拍 */
    Swith_Init();                               // 初始化 PC9 启动按键
    Init_ZonePin();                             // 初始化 PE2 启停区拨码引脚
    Init_Usart3Lidar(LIDAR_BAUD);               // 初始化 USART3 + DMA1_Stream1 (1Mbps)
    Init_Uart4Odom(odom_baud);                  // 初始化 UART4 + DMA1_Stream2
    Init_Tim7();                                // 启动 TIM7 产生 1ms/20ms 节拍
}

/**
  * 函    数：读取当前系统毫秒时间戳
  * 参    数：无
  * 返 回 值：自 BSP_NavInit 起累加的毫秒数
  */
uint32_t BSP_GetMs(void)
{
    return s_tick_ms;
}

/**
  * 函    数：取走一次 20ms 闭环节拍标志
  * 参    数：无
  * 返 回 值：true=新周期到来（并自动清标志）；false=未到周期
  */
bool BSP_TakeTick20ms(void)
{
    if (s_tick_20ms) {
        s_tick_20ms = false;                    // 消费后立即清零，保证每周期只跑一次
        return true;
    }
    return false;
}

/* ==================== 2. 按键、拨码、串口屏与 LED ==================== */

/**
  * 函    数：采样并消抖唯一启动按键 PC9
  * 参    数：无
  * 返 回 值：true=已确认按下（自锁保持）；false=未按下
  */
bool BSP_IsStartPressed(void)
{
    if (swith_out() == 0) {                     // 低电平表示按键被按下
        if (s_key_cnt < 255) s_key_cnt++;       // 饱和累加防溢出
        if (s_key_cnt >= BSP_KEY_DEBOUNCE) {
            s_key_latched = true;               // 连续确认 2 次 (40ms) 即锁存为已发车
        }
    } else {
        s_key_cnt = 0;                          // 高电平复位连续计数（未锁存前防毛刺）
    }
    return s_key_latched;
}

/**
  * 函    数：读取启停区选区拨码开关 PE2
  * 参    数：无
  * 返 回 值：低电平=START_ZONE_2，高电平=START_ZONE_1
  */
uint8_t BSP_ReadZoneSwitch(void)
{
    return (GPIO_ReadInputDataBit(GPIOE, GPIO_Pin_2) == Bit_RESET) ? START_ZONE_2 : START_ZONE_1;
}

/**
  * 函    数：向淘晶驰 HMI 串口屏发送指令字符串
  * 参    数：cmd 指令文本（内部自动补发结束字节）
  * 返 回 值：无
  */
void BSP_ScreenSend(const char *cmd)
{
    if (cmd == NULL) return;
    HMISends((char *)cmd);                      // 经 USART6 发送命令文本
    HMISendb(0xFF);                             // 补发淘晶驰协议 3 个 0xFF 帧尾
}

/**
  * 函    数：刷新心跳指示灯 LED2
  * 参    数：now_ms 当前毫秒数；is_fault 是否处于故障态
  * 返 回 值：无
  */
void BSP_LedHeartbeat(uint32_t now_ms, bool is_fault)
{
    uint32_t period = is_fault ? 100U : 300U;   // 故障 100ms 快闪报警，正常 300ms 慢闪
    if ((uint32_t)(now_ms - s_led_ms) >= period) {
        s_led_ms = now_ms;
        LED_Toggle2();                          // 翻转板载 LED2 状态
    }
}

/* ==================== 3. 雷达与里程计 DMA 收发 ==================== */

/**
  * 函    数：向思岚 S2 雷达发送指令字节
  * 参    数：data 数据地址；len 字节数
  * 返 回 值：无
  */
void BSP_LidarSend(const uint8_t *data, uint16_t len)
{
    SendBlocking(USART3, data, len);            // 阻塞发完指令帧（控制指令均很短）
}

/**
  * 函    数：排干雷达 DMA 缓冲并喂入 Lidar_FeedBytes
  * 参    数：now_ms 当前毫秒时间
  * 返 回 值：本次读取的总字节数
  */
uint16_t BSP_LidarRead(uint32_t now_ms)
{
    return DrainDmaRing(USART3, DMA1_Stream1, s_lidar_dma, BSP_LIDAR_DMA_SIZE,
                        &s_lidar_pos, Lidar_FeedBytes, now_ms);
}

/**
  * 函    数：清空雷达 DMA 环形缓冲中的陈旧数据
  * 参    数：无
  * 返 回 值：无
  */
void BSP_LidarClear(void)
{
    /* 回调传 NULL，仅将软件读指针追平硬件写指针 */
    (void)DrainDmaRing(USART3, DMA1_Stream1, s_lidar_dma, BSP_LIDAR_DMA_SIZE,
                       &s_lidar_pos, NULL, 0);
}

/**
  * 函    数：向里程计发送配置指令字节
  * 参    数：data 数据地址；len 字节数
  * 返 回 值：无
  */
void BSP_OdomSend(const uint8_t *data, uint16_t len)
{
    SendBlocking(UART4, data, len);
}

/**
  * 函    数：排干里程计 DMA 缓冲并喂入 Odom_FeedBytes
  * 参    数：now_ms 当前毫秒时间
  * 返 回 值：本次读取的总字节数
  */
uint16_t BSP_OdomRead(uint32_t now_ms)
{
    return DrainDmaRing(UART4, DMA1_Stream2, s_odom_dma, BSP_ODOM_DMA_SIZE,
                        &s_odom_pos, Odom_FeedBytes, now_ms);
}

/* ==================== 4. CAN 底盘电机控制 ==================== */

/**
  * 函    数：使能或失能四轮 Emm_V5 电机驱动器
  * 参    数：enable true=使能锁轴，false=失能自由转动
  * 返 回 值：无
  */
void BSP_MotorEnable(bool enable)
{
    for (int i = 0; i < WHEEL_NUM; i++) {
        WaitCanReady();                         // 等待 CAN 发送邮箱空闲，防止高速连发丢帧
        Emm_V5_En_Control(k_wheel_ids[i], enable, false);
    }
}

/**
  * 函    数：通过 CAN1 多机同步下发四轮目标转速
  * 参    数：rpm 四轮目标转速数组 (FL, FR, RL, RR)
  * 返 回 值：无
  */
void BSP_MotorSetRpm(const float rpm[WHEEL_NUM])
{
    if (rpm == NULL) return;
    for (int i = 0; i < WHEEL_NUM; i++) {
        float signed_rpm = rpm[i] * (float)k_wheel_dirs[i];     // 乘以单轮安装方向极性
        uint8_t dir = (signed_rpm >= 0.0f) ? 0 : 1;             // Emm_V5: 0=正转, 1=反转
        uint32_t mag = (uint32_t)(fabsf(signed_rpm) + 0.5f);    // 四舍五入取整数 RPM
        uint16_t vel = (mag > 5000U) ? 5000U : (uint16_t)mag;   // 钳位至驱动器上限 5000RPM

        WaitCanReady();
        /* snF=true 表示先缓存速度指令，等全部 4 轮发完再统一触发同步运动 */
        Emm_V5_Vel_Control(k_wheel_ids[i], dir, vel, CAR_MOTOR_ACCEL_REG, true);
    }
    WaitCanReady();
    Emm_V5_Synchronous_motion(0x00);            // 广播触发四轮同一时刻起动/变速
}

/**
  * 函    数：广播急停全部四轮电机
  * 参    数：无
  * 返 回 值：无
  */
void BSP_MotorStop(void)
{
    WaitCanReady();
    Emm_V5_Stop_Now(0x00, false);               // 向广播地址 0x00 下发立即停止指令
}

/* ==================== 5. 底层外设初始化与 TIM7 中断 ==================== */

/**
  * 函    数：TIM7 更新中断服务函数（每 1ms 触发一次）
  * 参    数：无
  * 返 回 值：无
  */
void TIM7_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM7, TIM_IT_Update) != RESET) {
        s_tick_ms++;                            // 系统毫秒时间戳 +1
        s_div_ms++;                             // 20ms 分频计数器 +1
        if (s_div_ms >= CAR_CTRL_PERIOD_MS) {
            s_div_ms = 0;
            s_tick_20ms = true;                 // 置位一次 20ms 主控制节拍标志
        }
        TIM_ClearITPendingBit(TIM7, TIM_IT_Update); // 清除更新中断挂起位
    }
}

/**
  * 函    数：初始化 TIM7 基本定时器（84MHz / 84 / 1000 = 1kHz，即 1ms 周期）
  * 参    数：无
  * 返 回 值：无
  */
static void Init_Tim7(void)
{
    /* 开启时钟 */
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM7, ENABLE);        // 开启 TIM7 APB1 时钟

    /* 配置时基单元 */
    TIM_TimeBaseInitTypeDef tim;
    tim.TIM_Prescaler = 84 - 1;                                 // 84MHz/84 = 1MHz (1us 计一次)
    tim.TIM_CounterMode = TIM_CounterMode_Up;                   // 向上计数模式
    tim.TIM_Period = 1000 - 1;                                  // 1000us = 1ms 触发一次更新事件
    tim.TIM_ClockDivision = TIM_CKD_DIV1;                       // 时钟不分频
    tim.TIM_RepetitionCounter = 0;                              // 基本定时器无重复计数
    TIM_TimeBaseInit(TIM7, &tim);                               // 写入 TIM7 寄存器

    /* 清除上电残留标志并使能更新中断 */
    TIM_ClearFlag(TIM7, TIM_FLAG_Update);
    TIM_ITConfig(TIM7, TIM_IT_Update, ENABLE);

    /* 配置 NVIC 中断分组与优先级 */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);             // 工程统一使用分组 2
    NVIC_InitTypeDef nvic;
    nvic.NVIC_IRQChannel = TIM7_IRQn;                           // 选择 TIM7 中断通道
    nvic.NVIC_IRQChannelPreemptionPriority = 1;                 // 抢占优先级 1
    nvic.NVIC_IRQChannelSubPriority = 0;                        // 响应优先级 0
    nvic.NVIC_IRQChannelCmd = ENABLE;                           // 使能中断线
    NVIC_Init(&nvic);

    /* 启动定时器 */
    TIM_Cmd(TIM7, ENABLE);
}

/**
  * 函    数：初始化 PE2 启停区拨码开关输入引脚
  * 参    数：无
  * 返 回 值：无
  */
static void Init_ZonePin(void)
{
    /* 开启 GPIOE 时钟 */
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOE, ENABLE);

    /* 配置 PE2 为上拉输入（悬空默认高电平=1区，接地拉低=2区） */
    GPIO_InitTypeDef gpio;
    gpio.GPIO_Pin = GPIO_Pin_2;                                 // 选择 PE2
    gpio.GPIO_Mode = GPIO_Mode_IN;                              // 输入模式
    gpio.GPIO_Speed = GPIO_Speed_50MHz;                         // 50MHz IO 速度
    gpio.GPIO_OType = GPIO_OType_PP;                            // 输入模式下无影响，保持初始化完整
    gpio.GPIO_PuPd = GPIO_PuPd_UP;                              // 启用内部上拉电阻
    GPIO_Init(GPIOE, &gpio);
}

/**
  * 函    数：通用串口接收循环 DMA 流配置 helper
  * 参    数：stream DMA 流；ch 通道；flags 待清标志；periph_addr DR 地址；buf 缓冲；size 字节数；prio 优先级
  * 返 回 值：无
  */
static void Init_RxDma(DMA_Stream_TypeDef *stream, uint32_t ch, uint32_t flags,
                       uint32_t periph_addr, uint8_t *buf, uint16_t size, uint32_t prio)
{
    /* 复位 DMA 流并等待彻底关闭 */
    DMA_DeInit(stream);
    while (DMA_GetCmdStatus(stream) != DISABLE) {
    }
    DMA_ClearFlag(stream, flags);                               // 清除全部历史错误与传输完成标志

    /* 配置外设 -> 内存循环字节流搬运 */
    DMA_InitTypeDef dma;
    DMA_StructInit(&dma);
    dma.DMA_Channel = ch;                                       // 选择对应请求通道 (如 Ch4)
    dma.DMA_PeripheralBaseAddr = periph_addr;                   // 源地址：USART->DR 寄存器
    dma.DMA_Memory0BaseAddr = (uint32_t)buf;                    // 目的地址：SRAM 环形缓冲区
    dma.DMA_DIR = DMA_DIR_PeripheralToMemory;                   // 传输方向：外设到内存
    dma.DMA_BufferSize = size;                                  // 环形缓冲总字节长度
    dma.DMA_PeripheralInc = DMA_PeripheralInc_Disable;          // 外设 DR 地址固定不递增
    dma.DMA_MemoryInc = DMA_MemoryInc_Enable;                   // 内存地址每收 1 字节自动递增
    dma.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;   // 外设数据宽度 8 位
    dma.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;           // 内存数据宽度 8 位
    dma.DMA_Mode = DMA_Mode_Circular;                           // 循环模式，写满自动回绕下标 0
    dma.DMA_Priority = prio;                                    // 仲裁优先级（里程计设为 VeryHigh）
    dma.DMA_FIFOMode = DMA_FIFOMode_Disable;                    // 关闭 FIFO 直通模式，保证实时可见
    dma.DMA_FIFOThreshold = DMA_FIFOThreshold_HalfFull;         // FIFO 禁用时占位默认值
    dma.DMA_MemoryBurst = DMA_MemoryBurst_Single;               // 单次传输
    dma.DMA_PeripheralBurst = DMA_PeripheralBurst_Single;       // 单次传输
    DMA_Init(stream, &dma);
    DMA_Cmd(stream, ENABLE);                                    // 使能 DMA 流开始后台收字节
}

/**
  * 函    数：初始化 USART3 (PB10/PB11) 与 DMA1_Stream1 接收思岚 S2 雷达
  * 参    数：baud 波特率（默认 1000000bps）
  * 返 回 值：无
  */
static void Init_Usart3Lidar(uint32_t baud)
{
    /* 开启 GPIOB、DMA1 和 USART3 时钟 */
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB | RCC_AHB1Periph_DMA1, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);

    /* 将 PB10(TX) 和 PB11(RX) 复用映射到 USART3 */
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource10, GPIO_AF_USART3);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource11, GPIO_AF_USART3);

    GPIO_InitTypeDef gpio;
    gpio.GPIO_Pin = GPIO_Pin_10 | GPIO_Pin_11;                  // 选择 PB10/PB11
    gpio.GPIO_Mode = GPIO_Mode_AF;                              // 复用功能模式
    gpio.GPIO_Speed = GPIO_Speed_50MHz;                         // 50MHz 驱动速度（适配 1Mbps）
    gpio.GPIO_OType = GPIO_OType_PP;                            // 推挽输出
    gpio.GPIO_PuPd = GPIO_PuPd_UP;                              // 上拉防空闲抖动误收
    GPIO_Init(GPIOB, &gpio);

    /* 配置 USART3 参数：8N1，无硬件流控，收发全开 */
    USART_DeInit(USART3);
    USART_InitTypeDef usart;
    USART_StructInit(&usart);
    usart.USART_BaudRate = baud;                                // 思岚 S2 默认 1Mbps
    usart.USART_WordLength = USART_WordLength_8b;               // 8 位数据位
    usart.USART_StopBits = USART_StopBits_1;                    // 1 位停止位
    usart.USART_Parity = USART_Parity_No;                       // 无奇偶校验
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;           // 同时开启接收与发送
    USART_Init(USART3, &usart);

    /* 挂载 DMA1_Stream1 Ch4 到 USART3_RX 并使能外设 */
    s_lidar_pos = 0;                                            // 复位软件读指针
    Init_RxDma(DMA1_Stream1, DMA_Channel_4,
               DMA_FLAG_FEIF1 | DMA_FLAG_DMEIF1 | DMA_FLAG_TEIF1 | DMA_FLAG_HTIF1 | DMA_FLAG_TCIF1,
               (uint32_t)&(USART3->DR), s_lidar_dma, BSP_LIDAR_DMA_SIZE, DMA_Priority_High);
    USART_DMACmd(USART3, USART_DMAReq_Rx, ENABLE);              // 开启串口接收 DMA 请求
    USART_Cmd(USART3, ENABLE);                                  // 使能 USART3
}

/**
  * 函    数：初始化 UART4 (PC10/PC11) 与 DMA1_Stream2 接收里程计定位数据
  * 参    数：baud 波特率（Odom1_lite=921600，OPS-9=115200）
  * 返 回 值：无
  */
static void Init_Uart4Odom(uint32_t baud)
{
    /* 开启 GPIOC、DMA1 和 UART4 时钟 */
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC | RCC_AHB1Periph_DMA1, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_UART4, ENABLE);

    /* 将 PC10(TX) 和 PC11(RX) 复用映射到 UART4 */
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource10, GPIO_AF_UART4);
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource11, GPIO_AF_UART4);

    GPIO_InitTypeDef gpio;
    gpio.GPIO_Pin = GPIO_Pin_10 | GPIO_Pin_11;                  // 选择 PC10/PC11
    gpio.GPIO_Mode = GPIO_Mode_AF;                              // 复用功能模式
    gpio.GPIO_Speed = GPIO_Speed_50MHz;                         // 50MHz 高速翻转
    gpio.GPIO_OType = GPIO_OType_PP;                            // 推挽输出
    gpio.GPIO_PuPd = GPIO_PuPd_UP;                              // 上拉防悬空杂波
    GPIO_Init(GPIOC, &gpio);

    /* 注意：高速 921600bps 下必须在调用 USART_Init 之前开启 8 倍过采样 (OVER8=1)，
     *       否则库函数按 16 倍过采样算出的 BRR 分频误差过大，会导致大量 CRC 错误！ */
    USART_DeInit(UART4);
    if (baud >= 460800U) {
        USART_OverSampling8Cmd(UART4, ENABLE);
    }
    USART_InitTypeDef usart;
    USART_StructInit(&usart);
    usart.USART_BaudRate = baud;                                // 设置波特率
    usart.USART_WordLength = USART_WordLength_8b;               // 8 位数据位
    usart.USART_StopBits = USART_StopBits_1;                    // 1 位停止位
    usart.USART_Parity = USART_Parity_No;                       // 无奇偶校验
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;           // 同时开启接收与发送
    USART_Init(UART4, &usart);

    /* 挂载 DMA1_Stream2 Ch4 到 UART4_RX（设为最高优先级防止定位丢帧） */
    s_odom_pos = 0;                                             // 复位软件读指针
    Init_RxDma(DMA1_Stream2, DMA_Channel_4,
               DMA_FLAG_FEIF2 | DMA_FLAG_DMEIF2 | DMA_FLAG_TEIF2 | DMA_FLAG_HTIF2 | DMA_FLAG_TCIF2,
               (uint32_t)&(UART4->DR), s_odom_dma, BSP_ODOM_DMA_SIZE, DMA_Priority_VeryHigh);
    USART_DMACmd(UART4, USART_DMAReq_Rx, ENABLE);               // 开启串口接收 DMA 请求
    USART_Cmd(UART4, ENABLE);                                   // 使能 UART4
}

/**
  * 函    数：串口阻塞发送字节数组（带有限自旋超时防死锁）
  * 参    数：usart 串口外设句柄；data 数据指针；len 长度
  * 返 回 值：无
  */
static void SendBlocking(USART_TypeDef *usart, const uint8_t *data, uint16_t len)
{
    if (usart == NULL || data == NULL || len == 0) return;
    for (uint16_t i = 0; i < len; i++) {
        uint32_t spin = 0;
        /* 等待发送数据寄存器空 (TXE) */
        while (USART_GetFlagStatus(usart, USART_FLAG_TXE) == RESET && spin < 200000U) spin++;
        USART_SendData(usart, data[i]);                         // 写入待发送字节
    }
    uint32_t spin = 0;
    /* 等待最后一字节完全移位发出 (TC) */
    while (USART_GetFlagStatus(usart, USART_FLAG_TC) == RESET && spin < 200000U) spin++;
}

/**
  * 函    数：排干循环 DMA 环形缓冲内尚未读取的新字节
  * 参    数：usart/stream 外设与 DMA 流；buf/size 缓冲；read_pos 读指针；feed 解帧回调；now_ms 时间戳
  * 返 回 值：本次取出的总字节数
  */
static uint16_t DrainDmaRing(USART_TypeDef *usart, DMA_Stream_TypeDef *stream,
                             uint8_t *buf, uint16_t size, uint16_t *read_pos,
                             RxFeedFn feed, uint32_t now_ms)
{
    /* 若出现溢出/噪声/帧/校验错，按 F4 参考手册先读 SR 再读 DR 清除错误标志 */
    if ((usart->SR & (USART_FLAG_ORE | USART_FLAG_NE | USART_FLAG_FE | USART_FLAG_PE)) != 0U) {
        volatile uint16_t sr = usart->SR;
        volatile uint16_t dr = usart->DR;
        (void)sr; (void)dr;
    }

    /* 通过 DMA 剩余计数反推硬件当前写入下标 write_pos */
    uint16_t write_pos = (uint16_t)(size - DMA_GetCurrDataCounter(stream));
    if (write_pos >= size) write_pos = 0;                       // 刚回绕瞬间归零
    if (write_pos == *read_pos) return 0;                       // 无新字节直接返回

    uint16_t cnt = 0;
    if (write_pos > *read_pos) {
        /* 情况 A：未发生回绕，一次喂入连续区间 [read_pos, write_pos) */
        cnt = (uint16_t)(write_pos - *read_pos);
        if (feed != NULL) feed(&buf[*read_pos], cnt, now_ms);
    } else {
        /* 情况 B：写指针已回绕至缓冲头部，先喂尾部再喂头部 */
        uint16_t tail = (uint16_t)(size - *read_pos);
        if (feed != NULL && tail > 0) feed(&buf[*read_pos], tail, now_ms);
        if (feed != NULL && write_pos > 0) feed(buf, write_pos, now_ms);
        cnt = (uint16_t)(tail + write_pos);
    }
    *read_pos = write_pos;                                      // 更新软件读指针
    return cnt;
}

/**
  * 函    数：等待 CAN1 至少有一个空闲发送邮箱（带超时防卡死）
  * 参    数：无
  * 返 回 值：无
  */
static void WaitCanReady(void)
{
    uint32_t spin = 0;
    while (((CAN1->TSR & (CAN_TSR_TME0 | CAN_TSR_TME1 | CAN_TSR_TME2)) == 0U) && spin < 50000U) {
        spin++;
    }
}
