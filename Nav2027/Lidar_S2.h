#ifndef LIDAR_S2_H
#define LIDAR_S2_H

#include <stdbool.h>
#include <stdint.h>

#include "Car_Math.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    LIDAR_IDLE = 0,
    LIDAR_WAIT_DESC,        // 等待 7 字节应答头
    LIDAR_RUN_STD,          // 接收 5 字节标准扫描包
    LIDAR_RUN_DENSE,        // 接收 84 字节 DenseBoost 高速包
    LIDAR_DONE,             // 扫够圈数并锁定障碍格
    LIDAR_TIMEOUT,          // 等待超时（上层降级为无障发车）
    LIDAR_ERROR
} Lidar_State;

/* 全局扫障结果（Keil Watch 直接看） */
extern Lidar_State Lidar_CurState;
extern int32_t Lidar_ObsGrids[MAP_GRID_NUM];
extern int32_t Lidar_ObsCnt;
extern uint16_t Lidar_GridVotes[MAP_GRID_NUM];
extern uint32_t Lidar_GoodPkt;
extern uint32_t Lidar_BadPkt;

void Lidar_Init(uint8_t start_zone, uint32_t now_ms);                   // 初始化并开始扫障
void Lidar_SetMount(float car_yaw, float off_x, float off_y, float off_yaw); // 覆盖安装偏置
void Lidar_FeedBytes(const uint8_t *data, uint16_t len, uint32_t now_ms);    // 喂入串口字节流
void Lidar_CheckTimeout(uint32_t now_ms);                               // 检查扫障超时
bool Lidar_IsDone(void);
bool Lidar_HasError(void);

uint16_t Lidar_MakeStopCmd(uint8_t out[2]);
uint16_t Lidar_MakeResetCmd(uint8_t out[2]);
uint16_t Lidar_MakeStdScanCmd(uint8_t out[2]);
uint16_t Lidar_MakeDenseScanCmd(uint8_t out[9]);
uint16_t Lidar_MakeMotorCmd(uint16_t rpm, uint8_t out[6]);

#ifdef __cplusplus
}
#endif

#endif /* LIDAR_S2_H */
