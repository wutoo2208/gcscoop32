#ifndef NAV2027_NAV_HW_STM32_H
#define NAV2027_NAV_HW_STM32_H

#include <stdint.h>

#include "odom_protocol.h"
#include "rplidar_s2_grid.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 初始化 Nav2027 使用的板级外设（USART3 雷达 DMA、UART4 里程计 DMA、TIM7、拨码/LED） */
void nav_hw_init(odom_backend_t odom_backend);

/* TIM7 驱动的 1ms 单调滴答与 20ms 闭环节拍标志 */
uint32_t nav_hw_get_tick_ms(void);
uint8_t nav_hw_consume_ctrl_tick(void);

/* 唯一“启动”按钮读取（PC9 低电平有效，含去抖确认）与赛前选区拨码（PE2） */
uint8_t nav_hw_wait_or_poll_start_pressed(void);
uint8_t nav_hw_read_zone_selector(void);

/* USART3 (1 Mbps) 雷达收发与 DMA 环形缓冲消费 */
void nav_hw_radar_send_bytes(const uint8_t *data, uint16_t len);
uint16_t nav_hw_radar_drain_to_parser(rplidar_s2_grid_t *grid, uint32_t now_ms);

/* UART4 (Odom1_lite 921600 / OPS 115200) 里程计收发与 DMA 环形缓冲消费 */
void nav_hw_odom_send_bytes(const uint8_t *data, uint16_t len);
uint16_t nav_hw_odom_drain_to_parser(odom_parser_t *odom, uint32_t now_ms);

/* CAN Emm_V5 四轮闭环步进同步控制（仅在前台主循环调用） */
void nav_hw_chassis_enable_all(uint8_t enable);
void nav_hw_chassis_send_wheel_rpm(const float wheel_rpm[4]);
void nav_hw_chassis_stop_all(void);

/* HMI 与 LED 指示 */
void nav_hw_hmi_send_cmd(const char *ascii_cmd);
void nav_hw_led_heartbeat(uint32_t now_ms, uint8_t fault_flag);

#ifdef __cplusplus
}
#endif

#endif /* NAV2027_NAV_HW_STM32_H */
