#ifndef NAV2027_ODOM_PROTOCOL_H
#define NAV2027_ODOM_PROTOCOL_H

#include <stdint.h>

#include "nav_config.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ODOM1_V2_FRAME_HEAD1        0xAAU
#define ODOM1_V2_FRAME_HEAD2        0x55U
#define ODOM1_V2_VERSION            0x02U
#define ODOM1_V2_TYPE_TELEMETRY     0x01U
#define ODOM1_V2_TYPE_CMD           0x10U
#define ODOM1_V2_TYPE_ACK           0x11U
#define ODOM1_V2_TYPE_STATUS        0x12U
#define ODOM1_V2_FRAME_TAIL         0xA5U

/* Odom1_lite 配置命令编号 */
#define ODOM1_CMD_SEND_TIME_MS      0x03U
#define ODOM1_CMD_MCU_REBOOT        0x09U
#define ODOM1_CMD_POS_CLEAR         0x0EU
#define ODOM1_CMD_WHEEL_DIAMETER    0x0FU

#define ODOM_MAX_RX_FRAME_LEN       72U

typedef enum {
    ODOM_BACKEND_ODOM1_LITE = NAV_ODOM_BACKEND_ODOM1_LITE,
    ODOM_BACKEND_OPS_LEGACY = NAV_ODOM_BACKEND_OPS_LEGACY
} odom_backend_t;

typedef struct {
    uint8_t swap_xy;
    float sign_x;
    float sign_y;
    float sign_yaw;
} odom_axis_config_t;

/* 统一地图坐标位姿与车体速度（上层 nav_chassis_ctrl 与导航唯一消费结构体） */
typedef struct {
    float x_mm;         /* 地图 X (mm，右上角原点，向左为正) */
    float y_mm;         /* 地图 Y (mm，右上角原点，向下为正) */
    float yaw_deg;      /* 地图航向 (-180, 180]，Y+向下为0度，逆时针为正 */
    float vx_mm_s;      /* 车体前进速度 (mm/s) */
    float vy_mm_s;      /* 车体左移速度 (mm/s) */
    float wz_deg_s;     /* 绕Z轴角速度 (deg/s，逆时针为正) */
    uint32_t last_rx_ms;
    uint16_t seq;
    uint8_t valid;
} odom_pose_t;

typedef struct {
    uint16_t seq;
    uint8_t cmd_id;
    uint8_t status;     /* 0=OK, 1=BAD_PARAM, 2=UNSUPPORTED, 3=FAIL */
    uint32_t value;
    uint8_t received;
} odom_ack_t;

typedef struct {
    odom_backend_t backend;
    odom_axis_config_t axis;

    /* 串口流缓存与帧统计 */
    uint8_t rx_buf[ODOM_MAX_RX_FRAME_LEN];
    uint16_t rx_len;
    uint32_t good_frames;
    uint32_t bad_frames;

    /* 最近一次未经过起停区对齐变换的原始局部坐标 */
    float raw_x_mm;
    float raw_y_mm;
    float raw_yaw_deg;
    float wz_ref_yaw_deg;
    uint32_t wz_ref_ms;
    uint8_t has_raw;

    /* 起停区地图对齐零偏 */
    uint8_t aligned;
    float align_raw_x_mm;
    float align_raw_y_mm;
    float align_raw_yaw_deg;
    float align_map_x_mm;
    float align_map_y_mm;
    float align_map_yaw_deg;

    odom_pose_t pose;
    odom_ack_t last_ack;
} odom_parser_t;

/* CRC-16/CCITT-FALSE：poly=0x1021, init=0xFFFF, no reflect, xorout=0 */
uint16_t odom_crc16_ccitt_false(const uint8_t *data, uint16_t length);

/* 构造 Odom1_lite V2 二进制配置命令帧（固定 15 字节） */
uint16_t odom1_lite_build_cmd(uint16_t seq,
                              uint8_t cmd_id,
                              uint32_t value,
                              uint8_t out_frame[15]);

/* 读取默认轴系极性配置 */
void odom_get_default_axis_config(odom_backend_t backend,
                                  odom_axis_config_t *axis);

/* 初始化里程计解析器 */
void odom_parser_init(odom_parser_t *parser,
                      odom_backend_t backend,
                      const odom_axis_config_t *axis);

/* 流式喂入字节流，内部校验帧头/CRC/帧尾，出错自动滑动重同步 */
void odom_parser_feed_bytes(odom_parser_t *parser,
                            const uint8_t *data,
                            uint16_t length,
                            uint32_t now_ms);

/*
 * 将当前时刻已收到的里程计原始位姿对齐到指定赛场地图位姿。
 * 在起步阶段静止确认定位有效后调用一次（不依赖硬件清零是否成功）。
 * 有效且对齐成功返回 1，若尚未收到有效帧返回 0。
 */
uint8_t odom_align_pose(odom_parser_t *parser,
                        float map_x_mm,
                        float map_y_mm,
                        float map_yaw_deg);

/* 读取当前对齐后的地图位姿快照；已对齐且无超时返回 1 */
uint8_t odom_get_pose(const odom_parser_t *parser,
                      uint32_t now_ms,
                      uint32_t timeout_ms,
                      odom_pose_t *out_pose);

#ifdef __cplusplus
}
#endif

#endif /* NAV2027_ODOM_PROTOCOL_H */
