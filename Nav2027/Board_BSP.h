#ifndef BOARD_BSP_H
#define BOARD_BSP_H

/*
 * ============================================================================
 * 文 件 名：Board_BSP.h
 * 模    块：STM32F407 板级硬件抽象接口（导航栈唯一依赖硬件的薄层）
 * 说    明：统一封装 USART3(雷达 DMA)、UART4(里程计 DMA)、TIM7(1ms/20ms 节拍)、
 *          CAN1(四轮 Emm_V5 电机)、PC9 启动键、PE2 选区拨码、USART6 串口屏与心跳灯。
 *          PC 仿真时仅需用桩函数替换本头文件中的 BSP_* 实现即可复用全部算法。
 * ============================================================================
 */

#include <stdbool.h>
#include <stdint.h>

#include "Car_Math.h"
#include "Odom_Pos.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
  * @brief  初始化雷达/里程计串口 DMA、TIM7 定时器、启动键与选区拨码
  * @param  odom_type ODOM_ODOM1(921600bps) 或 ODOM_OPS(115200bps)
  * @retval 无
  */
void BSP_NavInit(Odom_Type odom_type);

/**
  * @brief  获取上电以来经过的系统毫秒计数
  * @param  无
  * @retval 当前时间戳 (ms)
  */
uint32_t BSP_GetMs(void);

/**
  * @brief  查询并消费一次 20ms 闭环节拍标志
  * @param  无
  * @retval true=刚好到达一个新的 20ms 周期；false=未到
  */
bool BSP_TakeTick20ms(void);

/**
  * @brief  读取 PC9 唯一启动按键状态（带 40ms 软件消抖与按下自锁）
  * @param  无
  * @retval true=已确认按下；false=尚未按下
  */
bool BSP_IsStartPressed(void);

/**
  * @brief  读取 PE2 启停区拨码开关电平
  * @param  无
  * @retval START_ZONE_1（高电平）或 START_ZONE_2（低电平）
  */
uint8_t BSP_ReadZoneSwitch(void);

/**
  * @brief  通过 USART3 向思岚 S2 雷达发送控制命令字节
  * @param  data 命令缓冲指针
  * @param  len  发送字节数
  * @retval 无
  */
void BSP_LidarSend(const uint8_t *data, uint16_t len);

/**
  * @brief  排干 USART3 雷达 DMA 环形缓冲并喂入 Lidar_FeedBytes
  * @param  now_ms 当前时间戳 (ms)
  * @retval 本次读出的字节数
  */
uint16_t BSP_LidarRead(uint32_t now_ms);

/**
  * @brief  清空发令前 USART3 雷达 DMA 缓冲中的陈旧残留字节
  * @param  无
  * @retval 无
  */
void BSP_LidarClear(void);

/**
  * @brief  通过 UART4 向里程计发送配置命令字节
  * @param  data 命令缓冲指针
  * @param  len  发送字节数
  * @retval 无
  */
void BSP_OdomSend(const uint8_t *data, uint16_t len);

/**
  * @brief  排干 UART4 里程计 DMA 环形缓冲并喂入 Odom_FeedBytes
  * @param  now_ms 当前时间戳 (ms)
  * @retval 本次读出的字节数
  */
uint16_t BSP_OdomRead(uint32_t now_ms);

/**
  * @brief  通过 CAN1 使能或失能全部 4 个 Emm_V5 轮电机
  * @param  enable true=上电锁轴使能；false=失能释放
  * @retval 无
  */
void BSP_MotorEnable(bool enable);

/**
  * @brief  通过 CAN1 同步下发四轮目标转速 (RPM)
  * @param  rpm 长度为 WHEEL_NUM 的轮速数组（按 FL/FR/RL/RR 排列）
  * @retval 无
  */
void BSP_MotorSetRpm(const float rpm[WHEEL_NUM]);

/**
  * @brief  通过 CAN1 广播地址 0x00 立即急停全部电机
  * @param  无
  * @retval 无
  */
void BSP_MotorStop(void);

/**
  * @brief  通过 USART6 向淘晶驰串口屏发送文本指令并自动附加 0xFF 结束符
  * @param  cmd 以 '\0' 结尾的 HMI 指令字符串
  * @retval 无
  */
void BSP_ScreenSend(const char *cmd);

/**
  * @brief  刷新板载 LED2 心跳指示（正常慢闪 300ms / 故障快闪 100ms）
  * @param  now_ms   当前时间戳 (ms)
  * @param  is_fault true=故障快闪模式；false=正常慢闪模式
  * @retval 无
  */
void BSP_LedHeartbeat(uint32_t now_ms, bool is_fault);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_BSP_H */
