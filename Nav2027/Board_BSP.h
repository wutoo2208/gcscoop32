#ifndef BOARD_BSP_H
#define BOARD_BSP_H

#include <stdbool.h>
#include <stdint.h>

#include "Car_Math.h"
#include "Odom_Pos.h"

#ifdef __cplusplus
extern "C" {
#endif

void BSP_NavInit(Odom_Type odom_type);                      // 初始化雷达/里程计 DMA、TIM7、拨码
uint32_t BSP_GetMs(void);                                   // 读取系统毫秒计数
bool BSP_TakeTick20ms(void);                                // 取走一次 20ms 闭环节拍标志

bool BSP_IsStartPressed(void);                              // PC9 唯一启动按键（去抖并自锁）
uint8_t BSP_ReadZoneSwitch(void);                           // PE2 拨码：高=1区，低=2区

void BSP_LidarSend(const uint8_t *data, uint16_t len);      // USART3 发指令给思岚 S2
uint16_t BSP_LidarRead(uint32_t now_ms);                    // 排干雷达 DMA 并喂入 Lidar_S2
void BSP_LidarClear(void);                                  // 丢弃发令前的雷达残留字节

void BSP_OdomSend(const uint8_t *data, uint16_t len);       // UART4 发指令给里程计
uint16_t BSP_OdomRead(uint32_t now_ms);                     // 排干里程计 DMA 并喂入 Odom_Pos

void BSP_MotorEnable(bool enable);                          // CAN 使能/失能全部 4 个电机
void BSP_MotorSetRpm(const float rpm[WHEEL_NUM]);           // CAN 同步下发四轮转速
void BSP_MotorStop(void);                                   // CAN 广播急停

void BSP_ScreenSend(const char *cmd);                       // USART6 发淘晶驰串口屏命令
void BSP_LedHeartbeat(uint32_t now_ms, bool is_fault);      // 正常慢闪(300ms)/故障快闪(100ms)

#ifdef __cplusplus
}
#endif

#endif /* BOARD_BSP_H */
