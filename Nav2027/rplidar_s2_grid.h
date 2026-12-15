#ifndef NAV2027_RPLIDAR_S2_GRID_H
#define NAV2027_RPLIDAR_S2_GRID_H

#include <stdint.h>

#include "nav_config.h"
#include "nav_path_plan.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 思岚 S2 状态枚举 */
typedef enum {
    RPLIDAR_GRID_IDLE = 0,
    RPLIDAR_GRID_WAIT_DESC,
    RPLIDAR_GRID_STREAM_STD,     /* 0x81 传统 5 字节流 */
    RPLIDAR_GRID_STREAM_DENSE,   /* 0x85 密实 84 字节流 */
    RPLIDAR_GRID_DONE,
    RPLIDAR_GRID_TIMEOUT,
    RPLIDAR_GRID_ERROR
} rplidar_grid_status_t;

typedef struct {
    float robot_x_mm;
    float robot_y_mm;
    float robot_yaw_deg;
    float mount_offset_x_mm;     /* 相对车体中心的安装偏置（前+） */
    float mount_offset_y_mm;     /* 相对车体中心的安装偏置（左+） */
    float mount_yaw_offset_deg;  /* 雷达0度相对车头的角度偏置（逆时针+） */
    float angle_sign;            /* 雷达角度递增方向相对地图航向符号（通常-1） */
    float wall_margin_mm;
    float cell_margin_mm;
    float min_dist_mm;
    float max_dist_mm;
    uint32_t scan_timeout_ms;
    uint16_t target_revs;
    uint16_t min_vote_revs;
    uint16_t min_points_per_rev;
    uint8_t exclude_self_grid;   /* 1=屏蔽起停区所在方格，防止自车构架误触发 */
    uint8_t start_zone;          /* 1 或 2 */
} rplidar_s2_config_t;

typedef struct {
    rplidar_s2_config_t cfg;
    rplidar_grid_status_t status;
    uint32_t start_ms;

    /* 7 字节起始应答解析与当前数据报文缓冲 */
    uint8_t rx_buf[84];
    uint16_t rx_len;

    /* DenseBoost (0x85) 线性插值需要的上一帧报文 */
    uint8_t prev_dense_pkt[84];
    uint8_t has_prev_dense;
    float prev_omega_deg;
    float last_std_angle_deg;
    uint8_t has_prev_std_angle;

    /* 多圈投票状态：全结构 < 1 KB，不保存原始点云 */
    uint8_t warmup_done;         /* 丢弃启动后的首个不完整半圈 */
    uint16_t rev_count;
    uint32_t cur_rev_points;
    uint16_t cur_rev_hits[NAV_GRID_COUNT];
    uint16_t rev_votes[NAV_GRID_COUNT];

    /* 诊断计数 */
    uint32_t good_packets;
    uint32_t bad_packets;
    uint32_t total_points;
    uint32_t valid_field_points;

    /* 最终锁定输出 */
    int32_t locked_grid_ids[NAV_GRID_COUNT];
    int32_t locked_grid_count;
} rplidar_s2_grid_t;

/* 构造控制报文（返回写入字节数） */
uint16_t rplidar_s2_build_stop_cmd(uint8_t out_buf[2]);
uint16_t rplidar_s2_build_reset_cmd(uint8_t out_buf[2]);
uint16_t rplidar_s2_build_scan_std_cmd(uint8_t out_buf[2]);
uint16_t rplidar_s2_build_scan_dense_cmd(uint8_t out_buf[9]);
uint16_t rplidar_s2_build_motor_speed_cmd(uint16_t rpm, uint8_t out_buf[6]);

/* 读取默认扫障配置 */
void rplidar_s2_get_default_config(rplidar_s2_config_t *cfg, uint8_t start_zone);

/* 初始化/重启一次栅格扫描 */
void rplidar_s2_grid_init(rplidar_s2_grid_t *ctx,
                          const rplidar_s2_config_t *cfg,
                          uint32_t now_ms);

/* 流式喂入串口收到的原始字节流，内部自动同步并投影到 5x5 栅格 */
void rplidar_s2_grid_feed_bytes(rplidar_s2_grid_t *ctx,
                                const uint8_t *data,
                                uint16_t length,
                                uint32_t now_ms);

/* 超时检查（超时后状态置为 RPLIDAR_GRID_TIMEOUT） */
void rplidar_s2_grid_check_timeout(rplidar_s2_grid_t *ctx, uint32_t now_ms);

/* 状态与结果查询 */
uint8_t rplidar_s2_grid_is_done(const rplidar_s2_grid_t *ctx);
uint8_t rplidar_s2_grid_has_error(const rplidar_s2_grid_t *ctx);
int32_t rplidar_s2_grid_get_result(const rplidar_s2_grid_t *ctx,
                                   int32_t *out_grid_ids,
                                   int32_t max_count);

#ifdef __cplusplus
}
#endif

#endif /* NAV2027_RPLIDAR_S2_GRID_H */
