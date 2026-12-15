#ifndef NAV2027_NAV_HW_STM32_H
#define NAV2027_NAV_HW_STM32_H

#include <stdbool.h>
#include <stdint.h>

#include "nav_common.h"
#include "odom_protocol.h"
#include "rplidar_s2_grid.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief  初始化 Nav2027 模块新增外设（USART3 雷达 DMA、UART4 里程计 DMA、TIM7、拨码与开关）。
 * @param  odom_backend 里程计协议类型，用于决定 UART4 初始化波特率（921600 或 115200）。
 * @note   非阻塞；须在调用板级收发或节拍接口前运行一次（不可在中断中调用）。
 */
void nav_hw_init(odom_backend_t odom_backend);

/**
 * @brief  读取 TIM7 维护的单调系统毫秒计数。
 * @return 上电至今累计毫秒数（ms）。
 * @note   非阻塞；只读。
 */
uint32_t nav_hw_get_tick_ms(void);

/**
 * @brief  消费一次 20ms 闭环控制周期到达标志。
 * @return true 到达新的 20ms 控制节拍（内部标志自动清零）；false 尚未到下一个周期。
 * @note   非阻塞；仅供主循环轮询。
 */
bool nav_hw_consume_ctrl_tick(void);

/**
 * @brief  轮询并自锁唯一“启动”按钮状态（PC9 低电平有效，连续 2 次 20ms 采样去抖）。
 * @return true 按钮已按下并确认锁存；false 尚未启动。
 * @note   非阻塞；满足规则 P25 唯一启动按键要求。
 */
bool nav_hw_wait_or_poll_start_pressed(void);

/**
 * @brief  读取赛前启停区拨码开关（PE2：拉低=2区，悬空/高电平=1区）。
 * @return NAV_START_ZONE_1 或 NAV_START_ZONE_2。
 * @note   非阻塞；仅作为发车前配置读取，禁止当作第二启动键。
 */
uint8_t nav_hw_read_zone_selector(void);

/**
 * @brief  通过 USART3 向思岚 RPLIDAR S2 发送控制指令字节。
 * @param  data 待发送缓冲区指针。
 * @param  len  字节长度。
 * @note   有界轮询等待串口发送完成；不可在中断中调用。
 */
void nav_hw_radar_send_bytes(const uint8_t *data, uint16_t len);

/**
 * @brief  从 USART3+DMA1_Stream1 环形缓冲区排干新收到的雷达字节并喂给栅格解析器。
 * @param  grid   雷达栅格解析上下文；传 NULL 时仅排干丢弃历史残留字节。
 * @param  now_ms 当前系统毫秒时钟。
 * @return 本次消费的字节数。
 * @note   非阻塞；应在等待与扫描阶段高频调用，防止 1Mbps 串口环形队列覆盖。
 */
uint16_t nav_hw_radar_drain_to_parser(rplidar_s2_grid_t *grid, uint32_t now_ms);

/**
 * @brief  通过 UART4 向里程计模块发送配置命令帧。
 * @param  data 待发送缓冲区指针。
 * @param  len  字节长度。
 * @note   有界轮询发送；不可在中断中调用。
 */
void nav_hw_odom_send_bytes(const uint8_t *data, uint16_t len);

/**
 * @brief  从 UART4+DMA1_Stream2 环形缓冲区排干新收到的里程计字节并喂给协议解析器。
 * @param  odom   里程计解析上下文；传 NULL 时仅排干环形指针。
 * @param  now_ms 当前系统毫秒时钟。
 * @return 本次消费的字节数。
 * @note   非阻塞。
 */
uint16_t nav_hw_odom_drain_to_parser(odom_parser_t *odom, uint32_t now_ms);

/**
 * @brief  使能或失能 CAN 总线上全部 4 个 Emm_V5 闭环步进驱动器。
 * @param  enable true=使能锁轴，false=失能释放。
 * @note   带邮箱空闲有界等待；仅在前台主循环调用，禁止在中断内调用。
 */
void nav_hw_chassis_enable_all(bool enable);

/**
 * @brief  向 4 个麦轮下发闭环速度指令并触发 CAN 同步运动广播。
 * @param  wheel_rpm 四轮目标 RPM 数组（索引对应 NAV_WHEEL_FL/FR/RL/RR）。
 * @note   带邮箱空闲有界等待；不可在中断中调用。
 */
void nav_hw_chassis_send_wheel_rpm(const float wheel_rpm[NAV_WHEEL_COUNT]);

/**
 * @brief  通过 CAN 广播紧急停转全部闭环电机。
 * @note   带邮箱空闲有界等待；不可在中断中调用。
 */
void nav_hw_chassis_stop_all(void);

/**
 * @brief  向淘晶驰串口屏发送 ASCII 指令并附加协议结束符 (0xFF 0xFF 0xFF)。
 * @param  ascii_cmd 以 '\0' 结尾的命令字符串（如 t0.txt="..."）。
 * @note   阻塞发送；不可在中断中调用。
 */
void nav_hw_hmi_send_cmd(const char *ascii_cmd);

/**
 * @brief  按正常/故障状态切换 LED 心跳闪烁节奏。
 * @param  now_ms     当前系统毫秒时钟。
 * @param  fault_flag true=故障快闪 (100ms)，false=正常慢闪 (300ms)。
 * @note   非阻塞。
 */
void nav_hw_led_heartbeat(uint32_t now_ms, bool fault_flag);

#ifdef __cplusplus
}
#endif

#endif /* NAV2027_NAV_HW_STM32_H */
