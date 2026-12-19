#ifndef LIDAR_S2_H
#define LIDAR_S2_H

#include <stdbool.h>
#include <stdint.h>

#include "Car_Math.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 思岚 S2 流式扫障状态 */
typedef enum {
    LIDAR_IDLE = 0,
    LIDAR_WAIT_DESC,        // 等待 7 字节应答头
    LIDAR_RUN_STD,          // 接收 5 字节标准扫描包
    LIDAR_RUN_DENSE,        // 接收 84 字节 DenseBoost 高速包
    LIDAR_DONE,             // 扫够圈数并锁定障碍格
    LIDAR_TIMEOUT,          // 等待超时（上层降级为无障发车）
    LIDAR_ERROR
} Lidar_State;

/* 雷达安装偏置与 5x5 栅格投票配置 */
typedef struct {
    float car_x;                // 扫描时车体中心世界 X (mm)
    float car_y;                // 扫描时车体中心世界 Y (mm)
    float car_yaw;              // 扫描时车体世界航向 (deg)
    float off_x;                // 雷达安装偏置 X (车前+, mm)
    float off_y;                // 雷达安装偏置 Y (车左+, mm)
    float off_yaw;              // 雷达 0 度角相对车头偏置 (逆时针+, deg)
    float angle_sign;           // 角度方向符号（思岚通常 -1.0f）
    float wall_margin;          // 围墙内缩盲区 (mm)
    float cell_margin;          // 格子边缘防抖内缩 (mm)
    float min_dist;             // 最近有效距离 (mm)
    float max_dist;             // 最远有效距离 (mm)
    uint32_t timeout_ms;        // 扫描最长超时 (ms)
    uint16_t target_revs;       // 目标有效扫描圈数
    uint16_t min_vote_revs;     // 判定有柱最少命中圈数
    uint16_t min_pts_rev;       // 单圈投 1 票的最少落点数
    bool skip_self_grid;        // true=屏蔽自身启停区方格
    uint8_t start_zone;         // 启停区编号 (1 或 2)
} Lidar_Cfg;

/* 思岚 S2 流式栅格投票器（不存大点云，只存 25 个方格票数） */
typedef struct {
    Lidar_Cfg cfg;
    Lidar_State state;
    uint32_t start_ms;

    uint8_t rx_buf[84];
    uint16_t rx_len;

    uint8_t prev_pkt[84];
    bool has_prev_pkt;
    float prev_angle;
    float last_std_angle;
    bool has_std_angle;

    bool warmup_done;           // 丢弃刚启动时的首个不完整半圈
    uint16_t rev_cnt;
    uint32_t rev_pts;
    uint16_t rev_hits[MAP_GRID_NUM];
    uint16_t grid_votes[MAP_GRID_NUM];

    uint32_t good_pkt;
    uint32_t bad_pkt;
    uint32_t total_pts;
    uint32_t valid_pts;

    int32_t obs_grids[MAP_GRID_NUM];
    int32_t obs_cnt;
} Lidar_Dev;

/**
  * 函    数：获取指定发车区的默认雷达扫障配置
  * 参    数：cfg        输出配置结构体
  * 参    数：start_zone 启停区编号 (1 或 2)
  * 返 回 值：无
  */
void Lidar_GetDefaultCfg(Lidar_Cfg *cfg, uint8_t start_zone);

/**
  * 函    数：初始化并开始一次扫障投票
  * 参    数：dev    雷达扫描器结构体
  * 参    数：cfg    配置指针；传 NULL 自动加载 1 号区默认值
  * 参    数：now_ms 当前系统毫秒时间
  * 返 回 值：无
  */
void Lidar_Init(Lidar_Dev *dev, const Lidar_Cfg *cfg, uint32_t now_ms);

/**
  * 函    数：流式喂入雷达串口字节并实时投票到 5x5 栅格
  * 参    数：dev    雷达扫描器结构体
  * 参    数：data   收到的字节数组
  * 参    数：len    字节长度
  * 参    数：now_ms 当前系统毫秒时间
  * 返 回 值：无
  * 说    明：非阻塞；应在主循环排干 DMA 后调用，不在中断中调用
  */
void Lidar_FeedBytes(Lidar_Dev *dev, const uint8_t *data, uint16_t len, uint32_t now_ms);

/**
  * 函    数：检查扫描是否超过最长等待时间
  * 参    数：dev    雷达扫描器结构体
  * 参    数：now_ms 当前系统毫秒时间
  * 返 回 值：无
  */
void Lidar_CheckTimeout(Lidar_Dev *dev, uint32_t now_ms);

/**
  * 函    数：查询是否已完成扫障并锁定结果
  * 参    数：dev 雷达扫描器结构体
  * 返 回 值：true=已完成，false=未完成或出错
  */
bool Lidar_IsDone(const Lidar_Dev *dev);

/**
  * 函    数：查询扫障是否超时或出错
  * 参    数：dev 雷达扫描器结构体
  * 返 回 值：true=超时或报错，false=正常
  */
bool Lidar_HasError(const Lidar_Dev *dev);

/**
  * 函    数：读取最终锁定的障碍格编号列表 (0~24)
  * 参    数：dev       雷达扫描器结构体
  * 参    数：out_grids 输出数组（可传 NULL 仅查数量）
  * 参    数：max_cnt   数组容量
  * 返 回 值：>=0 为障碍格数量，-1 为尚未完成或指针为空
  */
int32_t Lidar_GetObstacles(const Lidar_Dev *dev, int32_t *out_grids, int32_t max_cnt);

/* -------------------- 思岚 S2 指令帧构造 -------------------- */
uint16_t Lidar_MakeStopCmd(uint8_t out[2]);
uint16_t Lidar_MakeResetCmd(uint8_t out[2]);
uint16_t Lidar_MakeStdScanCmd(uint8_t out[2]);
uint16_t Lidar_MakeDenseScanCmd(uint8_t out[9]);
uint16_t Lidar_MakeMotorCmd(uint16_t rpm, uint8_t out[6]);

#ifdef __cplusplus
}
#endif

#endif /* LIDAR_S2_H */
