#include "nav_hw_stm32.h"

#include <math.h>
#include <stddef.h>

#include "stm32f4xx.h"

#include "Emm_V5.h"
#include "LED.h"
#include "nav_config.h"
#include "swith.h"
#include "uart6_ckp.h"

/*
 * ============================================================================
 * STM32F407ZG 板级外设资源分配总览（零冲突复用原工程 CAN/HMI/开关/LED）
 * ============================================================================
 *  USART3 : PB10(TX)/PB11(RX) + DMA1_Stream1 Ch4 -> 思岚 RPLIDAR S2 @ 1 Mbps
 *  UART4  : PC10(TX)/PC11(RX) + DMA1_Stream2 Ch4 -> Odom1_lite(921600) / OPS(115200)
 *  TIM7   : 84MHz APB1 TIM -> 1ms 系统滴答 + 20ms 控制周期置位
 *  CAN1   : PA11/PA12 -> 4 轮 Emm_V5 步进电机（FL=2, FR=1, RL=3, RR=4）
 *  PC9    : 唯一“启动”按钮（上拉输入，按下低电平）
 *  PE2    : 赛前启停区预设拨码（悬空=1区，接地=2区）
 *  USART6 : PC6(TX) -> 淘晶驰串口屏
 * ============================================================================
 */

/* -------------------- 硬件定时器、限幅与协议常量（只写此处） -------------------- */
#define HW_TIM7_PRESCALER_84MHZ     84U
#define HW_TIM7_PERIOD_1KHZ         1000U
#define HW_USART_TX_SPIN_LIMIT      200000U
#define HW_CAN_TX_SPIN_LIMIT        50000U
#define HW_CAN_MAILBOX_EMPTY_MASK   (CAN_TSR_TME0 | CAN_TSR_TME1 | CAN_TSR_TME2)
#define HW_USART_ERR_FLAGS_MASK     (USART_FLAG_ORE | USART_FLAG_NE | USART_FLAG_FE | USART_FLAG_PE)
#define HW_ODOM_HIGH_BAUD_MIN       460800U

#define HW_EMM_MAX_RPM              5000U
#define HW_EMM_DIR_FWD              0U
#define HW_EMM_DIR_REV              1U
#define HW_EMM_BROADCAST_ADDR       0x00U
#define HW_HMI_END_BYTE             0xFFU

#define HW_LED_PERIOD_FAULT_MS      100U
#define HW_LED_PERIOD_NORMAL_MS     300U
#define HW_BTN_CNT_MAX_SAT          255U

typedef void (*hw_rx_feed_fn)(void *ctx, const uint8_t *buf, uint16_t len, uint32_t now_ms);

static volatile uint32_t s_tick_ms = 0;
static volatile bool s_ctrl_tick_flag = false;
static volatile uint8_t s_ctrl_div_ms = 0;

static uint8_t s_radar_rx_dma[NAV_HW_RADAR_RX_DMA_SIZE];
static uint16_t s_radar_rx_read_pos = 0;

static uint8_t s_odom_rx_dma[NAV_HW_ODOM_RX_DMA_SIZE];
static uint16_t s_odom_rx_read_pos = 0;

static uint8_t s_btn_stable_cnt = 0;
static bool s_btn_latched = false;
static uint32_t s_last_led_ms = 0;

static const uint8_t k_wheel_can_ids[NAV_WHEEL_COUNT] = {
    NAV_WHEEL_CAN_ID_FL,
    NAV_WHEEL_CAN_ID_FR,
    NAV_WHEEL_CAN_ID_RL,
    NAV_WHEEL_CAN_ID_RR
};

static const int8_t k_wheel_dir_signs[NAV_WHEEL_COUNT] = {
    NAV_WHEEL_DIR_SIGN_FL,
    NAV_WHEEL_DIR_SIGN_FR,
    NAV_WHEEL_DIR_SIGN_RL,
    NAV_WHEEL_DIR_SIGN_RR
};

/* TIM7 中断：仅做 1ms 计数与 20ms 控制节拍置位，绝不阻塞 */
void TIM7_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM7, TIM_IT_Update) != RESET) {
        s_tick_ms++;
        s_ctrl_div_ms++;
        if (s_ctrl_div_ms >= NAV_CHASSIS_CTRL_PERIOD_MS) {
            s_ctrl_div_ms = 0;
            s_ctrl_tick_flag = true;
        }
        TIM_ClearITPendingBit(TIM7, TIM_IT_Update);
    }
}

static void hw_tim7_init_1ms(void)
{
    TIM_TimeBaseInitTypeDef tim_cfg;
    NVIC_InitTypeDef nvic_cfg;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM7, ENABLE);

    tim_cfg.TIM_Prescaler = HW_TIM7_PRESCALER_84MHZ - 1U;
    tim_cfg.TIM_CounterMode = TIM_CounterMode_Up;
    tim_cfg.TIM_Period = HW_TIM7_PERIOD_1KHZ - 1U;
    tim_cfg.TIM_ClockDivision = TIM_CKD_DIV1;
    tim_cfg.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM7, &tim_cfg);

    TIM_ClearFlag(TIM7, TIM_FLAG_Update);
    TIM_ITConfig(TIM7, TIM_IT_Update, ENABLE);

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    nvic_cfg.NVIC_IRQChannel = TIM7_IRQn;
    nvic_cfg.NVIC_IRQChannelPreemptionPriority = 1;
    nvic_cfg.NVIC_IRQChannelSubPriority = 0;
    nvic_cfg.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic_cfg);

    TIM_Cmd(TIM7, ENABLE);
}

static void hw_zone_dip_init(void)
{
    GPIO_InitTypeDef gpio_cfg;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOE, ENABLE);

    gpio_cfg.GPIO_Pin = GPIO_Pin_2;
    gpio_cfg.GPIO_Mode = GPIO_Mode_IN;
    gpio_cfg.GPIO_Speed = GPIO_Speed_50MHz;
    gpio_cfg.GPIO_OType = GPIO_OType_PP;
    gpio_cfg.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(GPIOE, &gpio_cfg);
}

static void hw_init_rx_dma_stream(DMA_Stream_TypeDef *stream,
                                    uint32_t channel,
                                    uint32_t clear_flags,
                                    uint32_t periph_addr,
                                    uint8_t *buf,
                                    uint16_t buf_size,
                                    uint32_t priority)
{
    DMA_InitTypeDef dma_cfg;

    DMA_DeInit(stream);
    while (DMA_GetCmdStatus(stream) != DISABLE) {
    }
    DMA_ClearFlag(stream, clear_flags);

    DMA_StructInit(&dma_cfg);
    dma_cfg.DMA_Channel = channel;
    dma_cfg.DMA_PeripheralBaseAddr = periph_addr;
    dma_cfg.DMA_Memory0BaseAddr = (uint32_t)buf;
    dma_cfg.DMA_DIR = DMA_DIR_PeripheralToMemory;
    dma_cfg.DMA_BufferSize = buf_size;
    dma_cfg.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
    dma_cfg.DMA_MemoryInc = DMA_MemoryInc_Enable;
    dma_cfg.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
    dma_cfg.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;
    dma_cfg.DMA_Mode = DMA_Mode_Circular;
    dma_cfg.DMA_Priority = priority;
    dma_cfg.DMA_FIFOMode = DMA_FIFOMode_Disable;
    dma_cfg.DMA_FIFOThreshold = DMA_FIFOThreshold_HalfFull;
    dma_cfg.DMA_MemoryBurst = DMA_MemoryBurst_Single;
    dma_cfg.DMA_PeripheralBurst = DMA_PeripheralBurst_Single;
    DMA_Init(stream, &dma_cfg);
    DMA_Cmd(stream, ENABLE);
}

static void hw_usart3_radar_dma_init(uint32_t baudrate)
{
    GPIO_InitTypeDef gpio_cfg;
    USART_InitTypeDef usart_cfg;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB | RCC_AHB1Periph_DMA1, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);

    GPIO_PinAFConfig(GPIOB, GPIO_PinSource10, GPIO_AF_USART3);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource11, GPIO_AF_USART3);

    gpio_cfg.GPIO_Pin = GPIO_Pin_10 | GPIO_Pin_11;
    gpio_cfg.GPIO_Mode = GPIO_Mode_AF;
    gpio_cfg.GPIO_Speed = GPIO_Speed_50MHz;
    gpio_cfg.GPIO_OType = GPIO_OType_PP;
    gpio_cfg.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(GPIOB, &gpio_cfg);

    USART_DeInit(USART3);
    USART_StructInit(&usart_cfg);
    usart_cfg.USART_BaudRate = baudrate;
    usart_cfg.USART_WordLength = USART_WordLength_8b;
    usart_cfg.USART_StopBits = USART_StopBits_1;
    usart_cfg.USART_Parity = USART_Parity_No;
    usart_cfg.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart_cfg.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART3, &usart_cfg);

    s_radar_rx_read_pos = 0;
    hw_init_rx_dma_stream(DMA1_Stream1,
                          DMA_Channel_4,
                          DMA_FLAG_FEIF1 | DMA_FLAG_DMEIF1 | DMA_FLAG_TEIF1 |
                              DMA_FLAG_HTIF1 | DMA_FLAG_TCIF1,
                          (uint32_t)&(USART3->DR),
                          s_radar_rx_dma,
                          NAV_HW_RADAR_RX_DMA_SIZE,
                          DMA_Priority_High);
    USART_DMACmd(USART3, USART_DMAReq_Rx, ENABLE);
    USART_Cmd(USART3, ENABLE);
}

static void hw_uart4_odom_dma_init(uint32_t baudrate)
{
    GPIO_InitTypeDef gpio_cfg;
    USART_InitTypeDef usart_cfg;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC | RCC_AHB1Periph_DMA1, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_UART4, ENABLE);

    GPIO_PinAFConfig(GPIOC, GPIO_PinSource10, GPIO_AF_UART4);
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource11, GPIO_AF_UART4);

    gpio_cfg.GPIO_Pin = GPIO_Pin_10 | GPIO_Pin_11;
    gpio_cfg.GPIO_Mode = GPIO_Mode_AF;
    gpio_cfg.GPIO_Speed = GPIO_Speed_50MHz;
    gpio_cfg.GPIO_OType = GPIO_OType_PP;
    gpio_cfg.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(GPIOC, &gpio_cfg);

    USART_DeInit(UART4);
    /* 高速 921600bps 下须在 USART_Init 之前开启 8 倍过采样 */
    if (baudrate >= HW_ODOM_HIGH_BAUD_MIN) {
        USART_OverSampling8Cmd(UART4, ENABLE);
    }
    USART_StructInit(&usart_cfg);
    usart_cfg.USART_BaudRate = baudrate;
    usart_cfg.USART_WordLength = USART_WordLength_8b;
    usart_cfg.USART_StopBits = USART_StopBits_1;
    usart_cfg.USART_Parity = USART_Parity_No;
    usart_cfg.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart_cfg.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(UART4, &usart_cfg);

    s_odom_rx_read_pos = 0;
    hw_init_rx_dma_stream(DMA1_Stream2,
                          DMA_Channel_4,
                          DMA_FLAG_FEIF2 | DMA_FLAG_DMEIF2 | DMA_FLAG_TEIF2 |
                              DMA_FLAG_HTIF2 | DMA_FLAG_TCIF2,
                          (uint32_t)&(UART4->DR),
                          s_odom_rx_dma,
                          NAV_HW_ODOM_RX_DMA_SIZE,
                          DMA_Priority_VeryHigh);
    USART_DMACmd(UART4, USART_DMAReq_Rx, ENABLE);
    USART_Cmd(UART4, ENABLE);
}

static void hw_usart_send_blocking(USART_TypeDef *usart,
                                   const uint8_t *data,
                                   uint16_t len)
{
    if (usart == NULL || data == NULL || len == 0) {
        return;
    }

    for (uint16_t i = 0; i < len; ++i) {
        uint32_t spin = 0;
        while (USART_GetFlagStatus(usart, USART_FLAG_TXE) == RESET && spin < HW_USART_TX_SPIN_LIMIT) {
            spin++;
        }
        USART_SendData(usart, data[i]);
    }

    uint32_t spin = 0;
    while (USART_GetFlagStatus(usart, USART_FLAG_TC) == RESET && spin < HW_USART_TX_SPIN_LIMIT) {
        spin++;
    }
}

static void hw_clear_usart_errors(USART_TypeDef *usart)
{
    if ((usart->SR & HW_USART_ERR_FLAGS_MASK) != 0U) {
        volatile uint16_t sr = usart->SR;
        volatile uint16_t dr = usart->DR;
        (void)sr;
        (void)dr;
    }
}

static uint16_t hw_dma_ring_drain(USART_TypeDef *usart,
                                  DMA_Stream_TypeDef *dma_stream,
                                  uint8_t *ring_buf,
                                  uint16_t buf_size,
                                  uint16_t *read_pos,
                                  hw_rx_feed_fn feed_fn,
                                  void *ctx,
                                  uint32_t now_ms)
{
    hw_clear_usart_errors(usart);

    uint16_t write_pos = (uint16_t)(buf_size - DMA_GetCurrDataCounter(dma_stream));
    if (write_pos >= buf_size) {
        write_pos = 0;
    }
    if (write_pos == *read_pos) {
        return 0;
    }

    uint16_t consumed = 0;
    if (write_pos > *read_pos) {
        consumed = (uint16_t)(write_pos - *read_pos);
        if (ctx != NULL && feed_fn != NULL) {
            feed_fn(ctx, &ring_buf[*read_pos], consumed, now_ms);
        }
    } else {
        uint16_t tail_len = (uint16_t)(buf_size - *read_pos);
        if (ctx != NULL && feed_fn != NULL && tail_len > 0) {
            feed_fn(ctx, &ring_buf[*read_pos], tail_len, now_ms);
        }
        if (ctx != NULL && feed_fn != NULL && write_pos > 0) {
            feed_fn(ctx, ring_buf, write_pos, now_ms);
        }
        consumed = (uint16_t)(tail_len + write_pos);
    }

    *read_pos = write_pos;
    return consumed;
}

static void hw_feed_radar_adapter(void *ctx, const uint8_t *buf, uint16_t len, uint32_t now_ms)
{
    rplidar_s2_grid_feed_bytes((rplidar_s2_grid_t *)ctx, buf, len, now_ms);
}

static void hw_feed_odom_adapter(void *ctx, const uint8_t *buf, uint16_t len, uint32_t now_ms)
{
    odom_parser_feed_bytes((odom_parser_t *)ctx, buf, len, now_ms);
}

static void hw_wait_can_mailbox_ready(void)
{
    uint32_t spin = 0;
    while (((CAN1->TSR & HW_CAN_MAILBOX_EMPTY_MASK) == 0U) && spin < HW_CAN_TX_SPIN_LIMIT) {
        spin++;
    }
}

void nav_hw_init(odom_backend_t odom_backend)
{
    uint32_t odom_baud = (odom_backend == ODOM_BACKEND_OPS_LEGACY)
                             ? NAV_OPS_LEGACY_BAUDRATE
                             : NAV_ODOM1_LITE_BAUDRATE;
    s_tick_ms = 0;
    s_ctrl_tick_flag = false;
    s_ctrl_div_ms = 0;
    s_btn_stable_cnt = 0;
    s_btn_latched = false;
    s_last_led_ms = 0;

    Swith_Init();
    hw_zone_dip_init();
    hw_usart3_radar_dma_init(NAV_RADAR_BAUDRATE);
    hw_uart4_odom_dma_init(odom_baud);
    hw_tim7_init_1ms();
}

uint32_t nav_hw_get_tick_ms(void)
{
    return s_tick_ms;
}

bool nav_hw_consume_ctrl_tick(void)
{
    if (s_ctrl_tick_flag) {
        s_ctrl_tick_flag = false;
        return true;
    }
    return false;
}

bool nav_hw_wait_or_poll_start_pressed(void)
{
    /* PC9 上拉输入，按下为低电平，按 20ms 控制周期连续采样两次去抖 */
    if (swith_out() == 0) {
        if (s_btn_stable_cnt < HW_BTN_CNT_MAX_SAT) {
            s_btn_stable_cnt++;
        }
        if (s_btn_stable_cnt >= NAV_HW_START_DEBOUNCE_SAMPLES) {
            s_btn_latched = true;
        }
    } else {
        s_btn_stable_cnt = 0;
    }
    return s_btn_latched;
}

uint8_t nav_hw_read_zone_selector(void)
{
    /* PE2 高电平=1号启停区（默认），拉低=2号启停区 */
    return (GPIO_ReadInputDataBit(GPIOE, GPIO_Pin_2) == Bit_RESET)
               ? NAV_START_ZONE_2
               : NAV_START_ZONE_1;
}

void nav_hw_radar_send_bytes(const uint8_t *data, uint16_t len)
{
    hw_usart_send_blocking(USART3, data, len);
}

uint16_t nav_hw_radar_drain_to_parser(rplidar_s2_grid_t *grid, uint32_t now_ms)
{
    return hw_dma_ring_drain(USART3,
                             DMA1_Stream1,
                             s_radar_rx_dma,
                             NAV_HW_RADAR_RX_DMA_SIZE,
                             &s_radar_rx_read_pos,
                             hw_feed_radar_adapter,
                             grid,
                             now_ms);
}

void nav_hw_odom_send_bytes(const uint8_t *data, uint16_t len)
{
    hw_usart_send_blocking(UART4, data, len);
}

uint16_t nav_hw_odom_drain_to_parser(odom_parser_t *odom, uint32_t now_ms)
{
    return hw_dma_ring_drain(UART4,
                             DMA1_Stream2,
                             s_odom_rx_dma,
                             NAV_HW_ODOM_RX_DMA_SIZE,
                             &s_odom_rx_read_pos,
                             hw_feed_odom_adapter,
                             odom,
                             now_ms);
}

void nav_hw_chassis_enable_all(bool enable)
{
    for (int i = 0; i < NAV_WHEEL_COUNT; ++i) {
        hw_wait_can_mailbox_ready();
        Emm_V5_En_Control(k_wheel_can_ids[i], enable, false);
    }
}

void nav_hw_chassis_send_wheel_rpm(const float wheel_rpm[NAV_WHEEL_COUNT])
{
    if (wheel_rpm == NULL) {
        return;
    }

    for (int i = 0; i < NAV_WHEEL_COUNT; ++i) {
        float signed_rpm = wheel_rpm[i] * (float)k_wheel_dir_signs[i];
        uint8_t dir = (signed_rpm >= 0.0f) ? HW_EMM_DIR_FWD : HW_EMM_DIR_REV;
        uint32_t mag_u32 = (uint32_t)(fabsf(signed_rpm) + 0.5f);
        uint16_t vel_u16 = (mag_u32 > HW_EMM_MAX_RPM) ? HW_EMM_MAX_RPM : (uint16_t)mag_u32;

        hw_wait_can_mailbox_ready();
        Emm_V5_Vel_Control(k_wheel_can_ids[i], dir, vel_u16, NAV_CHASSIS_DRIVE_ACCEL_REG, true);
    }
    hw_wait_can_mailbox_ready();
    Emm_V5_Synchronous_motion(HW_EMM_BROADCAST_ADDR);
}

void nav_hw_chassis_stop_all(void)
{
    hw_wait_can_mailbox_ready();
    Emm_V5_Stop_Now(HW_EMM_BROADCAST_ADDR, false);
}

void nav_hw_hmi_send_cmd(const char *ascii_cmd)
{
    if (ascii_cmd == NULL) {
        return;
    }
    HMISends((char *)ascii_cmd);
    HMISendb(HW_HMI_END_BYTE);
}

void nav_hw_led_heartbeat(uint32_t now_ms, bool fault_flag)
{
    uint32_t period_ms = fault_flag ? HW_LED_PERIOD_FAULT_MS : HW_LED_PERIOD_NORMAL_MS;
    if ((uint32_t)(now_ms - s_last_led_ms) >= period_ms) {
        s_last_led_ms = now_ms;
        LED_Toggle2();
    }
}
