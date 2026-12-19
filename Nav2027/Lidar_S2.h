#ifndef LIDAR_S2_H
#define LIDAR_S2_H

/*
 * ============================================================================
 * 文 件 名：Lidar_S2.h
 * 模    块：思岚 RPLIDAR S2 雷达扫障与 5x5 栅格多圈投票模块（单实例）
 * 说    明：不缓存全量点云，只维护 25 个方格的当前圈命中计数与多圈票数，
 *          RAM 占用极低，适合 STM32F407 实时处理。同时兼容 84 字节高速
 *          DenseBoost 包和 5 字节标准扫描包。
 * ============================================================================
 */

#include <stdbool.h>
#include <stdint.h>

#include "Car_Math.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 雷达扫障状态机枚举 */
typedef enum {
    LIDAR_IDLE = 0,         // 空闲未启动
    LIDAR_WAIT_DESC,        // 等待 7 字节扫描应答头 (0xA5 0x5A)
    LIDAR_RUN_STD,          // 正在接收 5 字节标准扫描包
    LIDAR_RUN_DENSE,        // 正在接收 84 字节 DenseBoost 高速扫描包
    LIDAR_DONE,             // 扫够指定圈数并已锁定障碍格列表
    LIDAR_TIMEOUT,          // 等待或采样超时（上层降级为无障直发车）
    LIDAR_ERROR             // 预留异常状态
} Lidar_State;

/* 全局扫障结果（Keil Watch 直接观察） */
extern Lidar_State Lidar_CurState;                  // 当前扫障状态
extern int32_t Lidar_ObsGrids[MAP_GRID_NUM];        // 锁定出的障碍格编号数组 (0~24)
extern int32_t Lidar_ObsCnt;                        // 锁定出的障碍格总数
extern uint16_t Lidar_GridVotes[MAP_GRID_NUM];      // 每个方格累计获得的投票圈数
extern uint32_t Lidar_GoodPkt;                      // 累计通过校验的扫描包数量
extern uint32_t Lidar_BadPkt;                       // 累计校验失败或丢弃字节数

/**
  * @brief  初始化雷达扫障状态并按出发区设置车体坐标
  * @param  start_zone 启停区编号（START_ZONE_1 或 START_ZONE_2）
  * @param  now_ms     当前系统时间戳 (ms)，用于超时计时起点
  * @retval 无
  */
void Lidar_Init(uint8_t start_zone, uint32_t now_ms);

/**
  * @brief  覆盖雷达安装偏置与发车摆车朝向（用于台架测试或标定）
  * @param  car_yaw 车体在地图中的实际朝向 (deg)
  * @param  off_x   雷达中心相对车体中心前向偏置 (mm)
  * @param  off_y   雷达中心相对车体中心左向偏置 (mm)
  * @param  off_yaw 雷达 0 度角相对车头安装偏角 (deg)
  * @retval 无
  */
void Lidar_SetMount(float car_yaw, float off_x, float off_y, float off_yaw);

/**
  * @brief  喂入 USART3/DMA 收到的雷达字节流并执行解包投影投票
  * @param  data   字节数组首地址
  * @param  len    本次喂入长度
  * @param  now_ms 当前系统时间戳 (ms)
  * @retval 无
  */
void Lidar_FeedBytes(const uint8_t *data, uint16_t len, uint32_t now_ms);

/**
  * @brief  检查扫障总耗时是否超过 LIDAR_TIMEOUT_MS
  * @param  now_ms 当前系统时间戳 (ms)
  * @retval 无（超时后将 Lidar_CurState 置为 LIDAR_TIMEOUT）
  */
void Lidar_CheckTimeout(uint32_t now_ms);

/**
  * @brief  查询雷达扫障是否已正常完成并锁定障碍格
  * @param  无
  * @retval true=完成；false=尚未完成或已超时
  */
bool Lidar_IsDone(void);

/**
  * @brief  查询雷达是否处于超时或错误状态
  * @param  无
  * @retval true=发生超时或错误；false=正常
  */
bool Lidar_HasError(void);

/**
  * @brief  构造停止扫描命令 (0xA5 0x25)
  * @param  out 输出缓冲（至少 2 字节）
  * @retval 命令字节数 (2)
  */
uint16_t Lidar_MakeStopCmd(uint8_t out[2]);

/**
  * @brief  构造软复位命令 (0xA5 0x40)
  * @param  out 输出缓冲（至少 2 字节）
  * @retval 命令字节数 (2)
  */
uint16_t Lidar_MakeResetCmd(uint8_t out[2]);

/**
  * @brief  构造标准 5B 扫描命令 (0xA5 0x20)
  * @param  out 输出缓冲（至少 2 字节）
  * @retval 命令字节数 (2)
  */
uint16_t Lidar_MakeStdScanCmd(uint8_t out[2]);

/**
  * @brief  构造 Express DenseBoost 84B 高速扫描命令
  * @param  out 输出缓冲（至少 9 字节）
  * @retval 命令字节数 (9)
  */
uint16_t Lidar_MakeDenseScanCmd(uint8_t out[9]);

/**
  * @brief  构造电机转速设置命令 (0xA5 0xA8)
  * @param  rpm 目标转速 (RPM)
  * @param  out 输出缓冲（至少 6 字节）
  * @retval 命令字节数 (6)
  */
uint16_t Lidar_MakeMotorCmd(uint16_t rpm, uint8_t out[6]);

#ifdef __cplusplus
}
#endif

#endif /* LIDAR_S2_H */
