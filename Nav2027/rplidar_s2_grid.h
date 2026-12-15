#ifndef NAV2027_RPLIDAR_S2_GRID_H
#define NAV2027_RPLIDAR_S2_GRID_H

#include <stdbool.h>
#include <stdint.h>

#include "nav_common.h"
#include "nav_path_plan.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 思岚 RPLIDAR S2 流式扫障状态 */
typedef enum {
    RPLIDAR_GRID_IDLE = 0,
    RPLIDAR_GRID_WAIT_DESC,
    RPLIDAR_GRID_STREAM_STD,     /* 传统 5 字节标准扫描流 */
    RPLIDAR_GRID_STREAM_DENSE,   /* DenseBoost 84 字节高速扫描流 */
    RPLIDAR_GRID_DONE,
    RPLIDAR_GRID_TIMEOUT,
    RPLIDAR_GRID_ERROR
} rplidar_grid_status_t;

/** 雷达安装标定与 5x5 占栅格投票配置（坐标单位 mm / deg） */
typedef struct {
    float robot_x_mm;            /* 扫描瞬间机器人中心世界 X（mm） */
    float robot_y_mm;            /* 扫描瞬间机器人中心世界 Y（mm） */
    float robot_yaw_deg;         /* 扫描瞬间机器人航向角（deg） */
    float mount_offset_x_mm;     /* 雷达相对车体中心安装偏置（前+，mm） */
    float mount_offset_y_mm;     /* 雷达相对车体中心安装偏置（左+，mm） */
    float mount_yaw_offset_deg;  /* 雷达 0 度角相对车头的偏置（逆时针+，deg） */
    float angle_sign;            /* 雷达角递增方向相对地图航向符号（通常 -1.0） */
    float wall_margin_mm;        /* 场地围墙内缩盲区（mm） */
    float cell_margin_mm;        /* 方格边界防抖内缩边距（mm） */
    float min_dist_mm;           /* 最近有效测距阈值（mm） */
    float max_dist_mm;           /* 最远有效测距阈值（mm） */
    uint32_t scan_timeout_ms;    /* 扫描最长等待超时（ms，须远小于 15 秒判停红线） */
    uint16_t target_revs;        /* 目标有效扫描圈数 */
    uint16_t min_vote_revs;      /* 判定障碍格所需的最小命中圈数 */
    uint16_t min_points_per_rev; /* 单圈内触发一次格子投票的最少落点数 */
    bool exclude_self_grid;      /* true=屏蔽本车所处启停区方格，防自身结构误触发 */
    uint8_t start_zone;          /* 启停区编号（1 或 2） */
} rplidar_s2_config_t;

/** 思岚 S2 流式占栅格投票上下文（仅保留 5x5 栅格票数，不存原始点云） */
typedef struct {
    rplidar_s2_config_t cfg;
    rplidar_grid_status_t status;
    uint32_t start_ms;

    uint8_t rx_buf[84];
    uint16_t rx_len;

    uint8_t prev_dense_pkt[84];
    bool has_prev_dense;
    float prev_omega_deg;
    float last_std_angle_deg;
    bool has_prev_std_angle;

    bool warmup_done;            /* 丢弃上电启动后的首个不完整半圈 */
    uint16_t rev_count;
    uint32_t cur_rev_points;
    uint16_t cur_rev_hits[NAV_GRID_COUNT];
    uint16_t rev_votes[NAV_GRID_COUNT];

    uint32_t good_packets;
    uint32_t bad_packets;
    uint32_t total_points;
    uint32_t valid_field_points;

    int32_t locked_grid_ids[NAV_GRID_COUNT];
    int32_t locked_grid_count;
} rplidar_s2_grid_t;

/**
 * @brief  构造思岚 S2 停止扫描指令（2 字节）。
 * @param  out_buf 非空输出缓冲区，容量 >= 2 字节。
 * @return 实际写入字节数（2；参数无效返回 0）。
 * @note   非阻塞；纯构造报文。
 */
uint16_t rplidar_s2_build_stop_cmd(uint8_t out_buf[2]);

/**
 * @brief  构造思岚 S2 软复位指令（2 字节）。
 * @param  out_buf 非空输出缓冲区，容量 >= 2 字节。
 * @return 实际写入字节数（2；参数无效返回 0）。
 * @note   非阻塞。
 */
uint16_t rplidar_s2_build_reset_cmd(uint8_t out_buf[2]);

/**
 * @brief  构造传统 5 字节标准扫描请求指令（2 字节）。
 * @param  out_buf 非空输出缓冲区，容量 >= 2 字节。
 * @return 实际写入字节数（2；参数无效返回 0）。
 * @note   非阻塞。
 */
uint16_t rplidar_s2_build_scan_std_cmd(uint8_t out_buf[2]);

/**
 * @brief  构造 DenseBoost（0x85 密实模式）扫描请求指令（9 字节）。
 * @param  out_buf 非空输出缓冲区，容量 >= 9 字节。
 * @return 实际写入字节数（9；参数无效返回 0）。
 * @note   非阻塞。
 */
uint16_t rplidar_s2_build_scan_dense_cmd(uint8_t out_buf[9]);

/**
 * @brief  构造思岚 S2 电机转速设置指令（6 字节，含异或校验）。
 * @param  rpm     目标转速（RPM）。
 * @param  out_buf 非空输出缓冲区，容量 >= 6 字节。
 * @return 实际写入字节数（6；参数无效返回 0）。
 * @note   非阻塞。
 */
uint16_t rplidar_s2_build_motor_speed_cmd(uint16_t rpm, uint8_t out_buf[6]);

/**
 * @brief  读取当前起停区对应的默认雷达扫障配置。
 * @param  cfg        非空输出配置结构体。
 * @param  start_zone 启停区编号（1 或 2）。
 * @note   非阻塞。
 */
void rplidar_s2_get_default_config(rplidar_s2_config_t *cfg, uint8_t start_zone);

/**
 * @brief  初始化并启动一次流式扫障统计，状态置为 WAIT_DESC。
 * @param  ctx    非空上下文指针。
 * @param  cfg    配置结构体指针；为 NULL 时加载 1 号区默认配置。
 * @param  now_ms 当前系统毫秒时钟。
 * @note   非阻塞。
 */
void rplidar_s2_grid_init(rplidar_s2_grid_t *ctx,
                          const rplidar_s2_config_t *cfg,
                          uint32_t now_ms);

/**
 * @brief  向扫描器喂入串口接收到的原始字节流，自动同步帧头并投影至 5x5 栅格投票。
 * @param  ctx    非空上下文指针。
 * @param  data   输入字节缓冲区指针。
 * @param  length 输入字节长度。
 * @param  now_ms 当前系统毫秒时钟。
 * @note   非阻塞；严禁在硬件中断内直接调用大量字节解包。
 */
void rplidar_s2_grid_feed_bytes(rplidar_s2_grid_t *ctx,
                                const uint8_t *data,
                                uint16_t length,
                                uint32_t now_ms);

/**
 * @brief  检查扫障是否超时，超时后自动将状态切换为 RPLIDAR_GRID_TIMEOUT。
 * @param  ctx    非空上下文指针。
 * @param  now_ms 当前系统毫秒时钟。
 * @note   非阻塞。
 */
void rplidar_s2_grid_check_timeout(rplidar_s2_grid_t *ctx, uint32_t now_ms);

/**
 * @brief  查询是否已完成目标圈数投票并锁定障碍栅格结果。
 * @param  ctx 上下文指针。
 * @return true 扫障完成且结果已锁定；false 仍在进行、超时或报错。
 * @note   非阻塞；只读。
 */
bool rplidar_s2_grid_is_done(const rplidar_s2_grid_t *ctx);

/**
 * @brief  查询扫障是否发生超时或错误。
 * @param  ctx 上下文指针。
 * @return true 处于 TIMEOUT 或 ERROR 状态；false 其他状态。
 * @note   非阻塞；只读。
 */
bool rplidar_s2_grid_has_error(const rplidar_s2_grid_t *ctx);

/**
 * @brief  读取多圈投票锁定后的障碍格编号列表（0~24）。
 * @param  ctx          上下文指针。
 * @param  out_grid_ids 输出数组，可为 NULL（仅查询数量）。
 * @param  max_count    输出数组最大容量。
 * @return >= 0 为锁定的障碍格总数；-1 表示尚未完成或参数为空。
 * @note   非阻塞；只读。
 */
int32_t rplidar_s2_grid_get_result(const rplidar_s2_grid_t *ctx,
                                   int32_t *out_grid_ids,
                                   int32_t max_count);

#ifdef __cplusplus
}
#endif

#endif /* NAV2027_RPLIDAR_S2_GRID_H */
