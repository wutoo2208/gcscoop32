#ifndef NAV2027_ODOM_PROTOCOL_H
#define NAV2027_ODOM_PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

#include "nav_common.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Odom1_lite V2 二进制协议帧标识符 */
#define ODOM1_V2_FRAME_HEAD1        0xAAU
#define ODOM1_V2_FRAME_HEAD2        0x55U
#define ODOM1_V2_VERSION            0x02U
#define ODOM1_V2_TYPE_TELEMETRY     0x01U
#define ODOM1_V2_TYPE_CMD           0x10U
#define ODOM1_V2_TYPE_ACK           0x11U
#define ODOM1_V2_TYPE_STATUS        0x12U
#define ODOM1_V2_FRAME_TAIL         0xA5U

/** Odom1_lite V2 配置命令编号 */
typedef enum {
    ODOM1_CMD_SEND_TIME_MS   = 0x03U,
    ODOM1_CMD_MCU_REBOOT     = 0x09U,
    ODOM1_CMD_POS_CLEAR      = 0x0EU,
    ODOM1_CMD_WHEEL_DIAMETER = 0x0FU
} odom1_cmd_id_t;

#define ODOM_MAX_RX_FRAME_LEN       72

/** 支持的双里程计协议后端（测试车旧版 OPS-9 与正式车 Odom1_lite） */
typedef enum {
    ODOM_BACKEND_ODOM1_LITE = NAV_ODOM_BACKEND_ODOM1_LITE,
    ODOM_BACKEND_OPS_LEGACY = NAV_ODOM_BACKEND_OPS_LEGACY
} odom_backend_t;

/** 传感器局部坐标轴到标准车体坐标轴 (X_body前+, Y_body左+) 的对齐参数 */
typedef struct {
    bool swap_xy;
    float sign_x;
    float sign_y;
    float sign_yaw;
} odom_axis_config_t;

/** 统一地图世界坐标位姿与车体速度（上层闭环控制唯一消费结构） */
typedef struct {
    float x_mm;             /* 地图 X（mm，右上角原点，向左为正） */
    float y_mm;             /* 地图 Y（mm，右上角原点，向下为正） */
    float yaw_deg;          /* 地图航向 (-180, 180]（Y+ 向下为 0 度，逆时针为正） */
    float vx_mm_s;          /* 车体前进速度（mm/s） */
    float vy_mm_s;          /* 车体左移速度（mm/s） */
    float wz_deg_s;         /* 绕 Z 轴角速度（deg/s，逆时针为正） */
    uint32_t last_rx_ms;    /* 最近一次收到有效帧的毫秒时间戳 */
    uint16_t seq;
    bool valid;
} odom_pose_t;

/** Odom1_lite V2 命令应答缓存 */
typedef struct {
    uint16_t seq;
    uint8_t cmd_id;
    uint8_t status;         /* 0=OK, 1=BAD_PARAM, 2=UNSUPPORTED, 3=FAIL */
    uint32_t value;
    bool received;
} odom_ack_t;

/** 里程计流式解帧与起步对齐上下文 */
typedef struct {
    odom_backend_t backend;
    odom_axis_config_t axis;

    uint8_t rx_buf[ODOM_MAX_RX_FRAME_LEN];
    uint16_t rx_len;
    uint32_t good_frames;
    uint32_t bad_frames;

    float raw_x_mm;
    float raw_y_mm;
    float raw_yaw_deg;
    float wz_ref_yaw_deg;
    uint32_t wz_ref_ms;
    bool has_raw;

    bool aligned;
    float align_raw_x_mm;
    float align_raw_y_mm;
    float align_raw_yaw_deg;
    float align_map_x_mm;
    float align_map_y_mm;
    float align_map_yaw_deg;

    odom_pose_t pose;
    odom_ack_t last_ack;
} odom_parser_t;

/**
 * @brief  计算 CRC-16/CCITT-FALSE 校验值（poly=0x1021, init=0xFFFF）。
 * @param  data   待校验字节缓冲区。
 * @param  length 待校验字节数。
 * @return 16 位 CRC 校验码。
 * @note   非阻塞；纯计算。
 */
uint16_t odom_crc16_ccitt_false(const uint8_t *data, uint16_t length);

/**
 * @brief  构造 Odom1_lite V2 二进制配置指令帧（固定 15 字节）。
 * @param  seq       帧序号。
 * @param  cmd_id    指令编号（见 odom1_cmd_id_t）。
 * @param  value     32 位指令参数。
 * @param  out_frame 非空输出缓冲区，容量 >= 15 字节。
 * @return 写入字节数（15；out_frame 为空返回 0）。
 * @note   非阻塞；纯组帧。
 */
uint16_t odom1_lite_build_cmd(uint16_t seq,
                              uint8_t cmd_id,
                              uint32_t value,
                              uint8_t out_frame[15]);

/**
 * @brief  读取指定里程计后端的默认坐标轴映射配置。
 * @param  backend 里程计协议类型。
 * @param  axis    非空输出轴映射结构体。
 * @note   非阻塞。
 */
void odom_get_default_axis_config(odom_backend_t backend,
                                  odom_axis_config_t *axis);

/**
 * @brief  初始化里程计协议解析器与轴向映射。
 * @param  parser  非空解析器上下文。
 * @param  backend 协议后端选择（Odom1_lite 或旧版 OPS）。
 * @param  axis    自定义轴配置；传 NULL 时自动加载对应后端默认值。
 * @note   非阻塞。
 */
void odom_parser_init(odom_parser_t *parser,
                      odom_backend_t backend,
                      const odom_axis_config_t *axis);

/**
 * @brief  流式喂入串口字节流，自动帧同步、CRC/NaN 校验并更新对齐后位姿。
 * @param  parser 非空解析器上下文。
 * @param  data   输入字节缓冲区。
 * @param  length 输入字节数。
 * @param  now_ms 当前系统毫秒时钟（用于角速度估算和超时判定）。
 * @note   非阻塞；应在主循环定期排空 DMA 后调用。
 */
void odom_parser_feed_bytes(odom_parser_t *parser,
                            const uint8_t *data,
                            uint16_t length,
                            uint32_t now_ms);

/**
 * @brief  将当前已收到的原始里程计读数软件对齐到指定赛场起步位姿。
 * @param  parser      非空解析器上下文（须已收到至少一帧有效原始数据）。
 * @param  map_x_mm    起步时刻世界 X（mm）。
 * @param  map_y_mm    起步时刻世界 Y（mm）。
 * @param  map_yaw_deg 起步时刻世界航向（deg）。
 * @return true 对齐成功；false 尚未收到原始定位帧或参数为空。
 * @note   非阻塞；不依赖传感器硬件清零指令是否生效。
 */
bool odom_align_pose(odom_parser_t *parser,
                     float map_x_mm,
                     float map_y_mm,
                     float map_yaw_deg);

/**
 * @brief  读取当前世界坐标位姿快照，并执行接收超时检查。
 * @param  parser     非空解析器上下文。
 * @param  now_ms     当前系统毫秒时钟。
 * @param  timeout_ms 最大允许未更新时长（ms，0 表示不检超时）。
 * @param  out_pose   非空输出位姿结构体。
 * @return true 数据有效且未超时；false 数据无效、超时或参数为空。
 * @note   非阻塞；只读（除了写入 out_pose）。
 */
bool odom_get_pose(const odom_parser_t *parser,
                   uint32_t now_ms,
                   uint32_t timeout_ms,
                   odom_pose_t *out_pose);

#ifdef __cplusplus
}
#endif

#endif /* NAV2027_ODOM_PROTOCOL_H */
