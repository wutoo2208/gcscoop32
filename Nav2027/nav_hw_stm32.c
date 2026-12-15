#include "nav_hw_stm32.h"

#include <math.h>
#include <stddef.h>

#include "stm32f4xx.h"

#include "Emm_V5.h"
#include "LED.h"
#include "nav_config.h"
#include "swith.h"
#include "uart6_ckp.h"

static volatile uint32_t s_tick_ms = 0U;
static volatile uint8_t s_ctrl_tick_flag = 0U;
static volatile uint8_t s_ctrl_div_ms = 0U;

static uint8_t s_radar_rx_dma[NAV_HW_RADAR_RX_DMA_SIZE];
static uint16_t s_radar_rx_read_pos = 0U;

static uint8_t s_odom_rx_dma[NAV_HW_ODOM_RX_DMA_SIZE];
static uint16_t s_odom_rx_read_pos = 0U;

static uint8_t s_btn_stable_cnt = 0U;
static uint8_t s_btn_latched = 0U;
static uint32_t s_last_led_ms = 0U;

/* TIM7 中断：仅做 1ms 计数与 20ms 控制周期置位，无任何阻塞 */
void TIM7_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM7, TIM_IT_Update) != RESET) {
        s_tick_ms++;
        s_ctrl_div_ms++;
        if (s_ctrl_div_ms >= NAV_CHASSIS_CTRL_PERIOD_MS) {
            s_ctrl_div_ms = 0U;
            s_ctrl_tick_flag = 1U;
        }
        TIM_ClearITPendingBit(TIM7, TIM_IT_Update);
    }
}

static void hw_tim7_init_1ms(void)
{
    TIM_TimeBaseInitTypeDef tim_cfg;
    NVIC_InitTypeDef nvic_cfg;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM7, ENABLE);

    tim_cfg.TIM_Prescaler = 84U - 1U;       /* APB1 TIM 时钟 84MHz -> 1MHz */
    tim_cfg.TIM_CounterMode = TIM_CounterMode_Up;
    tim_cfg.TIM_Period = 1000U - 1U;        /* 1kHz -> 1ms */
    tim_cfg.TIM_ClockDivision = TIM_CKD_DIV1;
    tim_cfg.TIM_RepetitionCounter = 0U;
    TIM_TimeBaseInit(TIM7, &tim_cfg);

    TIM_ClearFlag(TIM7, TIM_FLAG_Update);
    TIM_ITConfig(TIM7, TIM_IT_Update, ENABLE);

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    nvic_cfg.NVIC_IRQChannel = TIM7_IRQn;
    nvic_cfg.NVIC_IRQChannelPreemptionPriority = 1U;
    nvic_cfg.NVIC_IRQChannelSubPriority = 0U;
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

static void hw_usart3_radar_dma_init(uint32_t baudrate)
{
    GPIO_InitTypeDef gpio_cfg;
    USART_InitTypeDef usart_cfg;
    DMA_InitTypeDef dma_cfg;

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

    DMA_DeInit(DMA1_Stream1);
    while (DMA_GetCmdStatus(DMA1_Stream1) != DISABLE) {
    }
    DMA_ClearFlag(DMA1_Stream1,
                  DMA_FLAG_FEIF1 | DMA_FLAG_DMEIF1 | DMA_FLAG_TEIF1 |
                  DMA_FLAG_HTIF1 | DMA_FLAG_TCIF1);

    DMA_StructInit(&dma_cfg);
    dma_cfg.DMA_Channel = DMA_Channel_4;
    dma_cfg.DMA_PeripheralBaseAddr = (uint32_t)&(USART3->DR);
    dma_cfg.DMA_Memory0BaseAddr = (uint32_t)s_radar_rx_dma;
    dma_cfg.DMA_DIR = DMA_DIR_PeripheralToMemory;
    dma_cfg.DMA_BufferSize = NAV_HW_RADAR_RX_DMA_SIZE;
    dma_cfg.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
    dma_cfg.DMA_MemoryInc = DMA_MemoryInc_Enable;
    dma_cfg.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
    dma_cfg.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;
    dma_cfg.DMA_Mode = DMA_Mode_Circular;
    dma_cfg.DMA_Priority = DMA_Priority_High;
    dma_cfg.DMA_FIFOMode = DMA_FIFOMode_Disable;
    dma_cfg.DMA_FIFOThreshold = DMA_FIFOThreshold_HalfFull;
    dma_cfg.DMA_MemoryBurst = DMA_MemoryBurst_Single;
    dma_cfg.DMA_PeripheralBurst = DMA_PeripheralBurst_Single;
    DMA_Init(DMA1_Stream1, &dma_cfg);

    s_radar_rx_read_pos = 0U;
    DMA_Cmd(DMA1_Stream1, ENABLE);
    USART_DMACmd(USART3, USART_DMAReq_Rx, ENABLE);
    USART_Cmd(USART3, ENABLE);
}

static void hw_uart4_odom_dma_init(uint32_t baudrate)
{
    GPIO_InitTypeDef gpio_cfg;
    USART_InitTypeDef usart_cfg;
    DMA_InitTypeDef dma_cfg;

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
    /* 高速 921600bps 下在 USART_Init 之前开启 8 倍过采样以保证波特率精度 */
    if (baudrate >= 460800U) {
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

    DMA_DeInit(DMA1_Stream2);
    while (DMA_GetCmdStatus(DMA1_Stream2) != DISABLE) {
    }
    DMA_ClearFlag(DMA1_Stream2,
                  DMA_FLAG_FEIF2 | DMA_FLAG_DMEIF2 | DMA_FLAG_TEIF2 |
                  DMA_FLAG_HTIF2 | DMA_FLAG_TCIF2);

    DMA_StructInit(&dma_cfg);
    dma_cfg.DMA_Channel = DMA_Channel_4;
    dma_cfg.DMA_PeripheralBaseAddr = (uint32_t)&(UART4->DR);
    dma_cfg.DMA_Memory0BaseAddr = (uint32_t)s_odom_rx_dma;
    dma_cfg.DMA_DIR = DMA_DIR_PeripheralToMemory;
    dma_cfg.DMA_BufferSize = NAV_HW_ODOM_RX_DMA_SIZE;
    dma_cfg.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
    dma_cfg.DMA_MemoryInc = DMA_MemoryInc_Enable;
    dma_cfg.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
    dma_cfg.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;
    dma_cfg.DMA_Mode = DMA_Mode_Circular;
    dma_cfg.DMA_Priority = DMA_Priority_VeryHigh;
    dma_cfg.DMA_FIFOMode = DMA_FIFOMode_Disable;
    dma_cfg.DMA_FIFOThreshold = DMA_FIFOThreshold_HalfFull;
    dma_cfg.DMA_MemoryBurst = DMA_MemoryBurst_Single;
    dma_cfg.DMA_PeripheralBurst = DMA_PeripheralBurst_Single;
    DMA_Init(DMA1_Stream2, &dma_cfg);

    s_odom_rx_read_pos = 0U;
    DMA_Cmd(DMA1_Stream2, ENABLE);
    USART_DMACmd(UART4, USART_DMAReq_Rx, ENABLE);
    USART_Cmd(UART4, ENABLE);
}

static void hw_usart_send_blocking(USART_TypeDef *usart,
                                   const uint8_t *data,
                                   uint16_t len)
{
    uint16_t i;
    if (usart == NULL || data == NULL || len == 0U) {
        return;
    }
    for (i = 0U; i < len; ++i) {
        uint32_t spin = 0U;
        while (USART_GetFlagStatus(usart, USART_FLAG_TXE) == RESET && spin < 200000U) {
            spin++;
        }
        USART_SendData(usart, data[i]);
    }
    {
        uint32_t spin = 0U;
        while (USART_GetFlagStatus(usart, USART_FLAG_TC) == RESET && spin < 200000U) {
            spin++;
        }
    }
}

static void hw_clear_usart_errors(USART_TypeDef *usart)
{
    if ((usart->SR & (USART_FLAG_ORE | USART_FLAG_NE | USART_FLAG_FE | USART_FLAG_PE)) != 0U) {
        volatile uint16_t sr = usart->SR;
        volatile uint16_t dr = usart->DR;
        (void)sr;
        (void)dr;
    }
}

static void hw_wait_can_mailbox_ready(void)
{
    uint32_t spin = 0U;
    while (((CAN1->TSR & (CAN_TSR_TME0 | CAN_TSR_TME1 | CAN_TSR_TME2)) == 0U) &&
           spin < 50000U) {
        spin++;
    }
}

void nav_hw_init(odom_backend_t odom_backend)
{
    uint32_t odom_baud = (odom_backend == ODOM_BACKEND_OPS_LEGACY)
                             ? NAV_OPS_LEGACY_BAUDRATE
                             : NAV_ODOM1_LITE_BAUDRATE;
    s_tick_ms = 0U;
    s_ctrl_tick_flag = 0U;
    s_ctrl_div_ms = 0U;
    s_btn_stable_cnt = 0U;
    s_btn_latched = 0U;
    s_last_led_ms = 0U;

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

uint8_t nav_hw_consume_ctrl_tick(void)
{
    if (s_ctrl_tick_flag != 0U) {
        s_ctrl_tick_flag = 0U;
        return 1U;
    }
    return 0U;
}

uint8_t nav_hw_wait_or_poll_start_pressed(void)
{
    /* PC9 上拉输入，按下为低电平，按 20ms 控制周期连续采样两次去抖 */
    if (swith_out() == 0U) {
        if (s_btn_stable_cnt < 255U) {
            s_btn_stable_cnt++;
        }
        if (s_btn_stable_cnt >= 2U) {
            s_btn_latched = 1U;
        }
    } else {
        s_btn_stable_cnt = 0U;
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
    uint16_t write_pos;
    uint16_t consumed = 0U;

    hw_clear_usart_errors(USART3);
    write_pos = (uint16_t)(NAV_HW_RADAR_RX_DMA_SIZE - DMA_GetCurrDataCounter(DMA1_Stream1));
    if (write_pos >= NAV_HW_RADAR_RX_DMA_SIZE) {
        write_pos = 0U;
    }

    if (write_pos == s_radar_rx_read_pos) {
        return 0U;
    }

    if (write_pos > s_radar_rx_read_pos) {
        consumed = (uint16_t)(write_pos - s_radar_rx_read_pos);
        if (grid != NULL) {
            rplidar_s2_grid_feed_bytes(grid, &s_radar_rx_dma[s_radar_rx_read_pos], consumed, now_ms);
        }
    } else {
        uint16_t first_len = (uint16_t)(NAV_HW_RADAR_RX_DMA_SIZE - s_radar_rx_read_pos);
        if (grid != NULL && first_len > 0U) {
            rplidar_s2_grid_feed_bytes(grid, &s_radar_rx_dma[s_radar_rx_read_pos], first_len, now_ms);
        }
        if (grid != NULL && write_pos > 0U) {
            rplidar_s2_grid_feed_bytes(grid, s_radar_rx_dma, write_pos, now_ms);
        }
        consumed = (uint16_t)(first_len + write_pos);
    }

    s_radar_rx_read_pos = write_pos;
    return consumed;
}

void nav_hw_odom_send_bytes(const uint8_t *data, uint16_t len)
{
    hw_usart_send_blocking(UART4, data, len);
}

uint16_t nav_hw_odom_drain_to_parser(odom_parser_t *odom, uint32_t now_ms)
{
    uint16_t write_pos;
    uint16_t consumed = 0U;

    hw_clear_usart_errors(UART4);
    write_pos = (uint16_t)(NAV_HW_ODOM_RX_DMA_SIZE - DMA_GetCurrDataCounter(DMA1_Stream2));
    if (write_pos >= NAV_HW_ODOM_RX_DMA_SIZE) {
        write_pos = 0U;
    }

    if (write_pos == s_odom_rx_read_pos) {
        return 0U;
    }

    if (write_pos > s_odom_rx_read_pos) {
        consumed = (uint16_t)(write_pos - s_odom_rx_read_pos);
        if (odom != NULL) {
            odom_parser_feed_bytes(odom, &s_odom_rx_dma[s_odom_rx_read_pos], consumed, now_ms);
        }
    } else {
        uint16_t first_len = (uint16_t)(NAV_HW_ODOM_RX_DMA_SIZE - s_odom_rx_read_pos);
        if (odom != NULL && first_len > 0U) {
            odom_parser_feed_bytes(odom, &s_odom_rx_dma[s_odom_rx_read_pos], first_len, now_ms);
        }
        if (odom != NULL && write_pos > 0U) {
            odom_parser_feed_bytes(odom, s_odom_rx_dma, write_pos, now_ms);
        }
        consumed = (uint16_t)(first_len + write_pos);
    }

    s_odom_rx_read_pos = write_pos;
    return consumed;
}

void nav_hw_chassis_enable_all(uint8_t enable)
{
    static const uint8_t ids[4] = {
        NAV_WHEEL_CAN_ID_FL,
        NAV_WHEEL_CAN_ID_FR,
        NAV_WHEEL_CAN_ID_RL,
        NAV_WHEEL_CAN_ID_RR
    };
    uint32_t i;
    bool state = (enable != 0U) ? true : false;

    for (i = 0U; i < 4U; ++i) {
        hw_wait_can_mailbox_ready();
        Emm_V5_En_Control(ids[i], state, false);
    }
}

void nav_hw_chassis_send_wheel_rpm(const float wheel_rpm[4])
{
    static const uint8_t ids[4] = {
        NAV_WHEEL_CAN_ID_FL,
        NAV_WHEEL_CAN_ID_FR,
        NAV_WHEEL_CAN_ID_RL,
        NAV_WHEEL_CAN_ID_RR
    };
    static const int8_t signs[4] = {
        NAV_WHEEL_DIR_SIGN_FL,
        NAV_WHEEL_DIR_SIGN_FR,
        NAV_WHEEL_DIR_SIGN_RL,
        NAV_WHEEL_DIR_SIGN_RR
    };
    uint32_t i;

    if (wheel_rpm == NULL) {
        return;
    }

    for (i = 0U; i < 4U; ++i) {
        float signed_rpm = wheel_rpm[i] * (float)signs[i];
        uint8_t dir = (signed_rpm >= 0.0f) ? 0U : 1U;
        uint32_t mag_u32 = (uint32_t)(fabsf(signed_rpm) + 0.5f);
        uint16_t vel_u16 = (mag_u32 > 5000U) ? 5000U : (uint16_t)mag_u32;

        hw_wait_can_mailbox_ready();
        Emm_V5_Vel_Control(ids[i], dir, vel_u16, NAV_CHASSIS_DRIVE_ACCEL_REG, true);
    }
    hw_wait_can_mailbox_ready();
    Emm_V5_Synchronous_motion(0x00U);
}

void nav_hw_chassis_stop_all(void)
{
    hw_wait_can_mailbox_ready();
    Emm_V5_Stop_Now(0x00U, false);
}

void nav_hw_hmi_send_cmd(const char *ascii_cmd)
{
    if (ascii_cmd == NULL) {
        return;
    }
    HMISends((char *)ascii_cmd);
    HMISendb(0xFFU);
}

void nav_hw_led_heartbeat(uint32_t now_ms, uint8_t fault_flag)
{
    uint32_t period_ms = (fault_flag != 0U) ? 100U : 300U;
    if ((uint32_t)(now_ms - s_last_led_ms) >= period_ms) {
        s_last_led_ms = now_ms;
        LED_Toggle2();
    }
}
