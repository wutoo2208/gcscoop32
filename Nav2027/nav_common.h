#ifndef NAV2027_NAV_COMMON_H
#define NAV2027_NAV_COMMON_H

/*
 * ============================================================================
 * 2027 智能搬运赛项公共定义与内联数学/字节序工具
 * ============================================================================
 * 场地世界坐标系（俯视图，地图右上角为原点 (0, 0)，单位 mm）：
 *
 *   [2400, 0] <------------- X+ (向左) -------------- (0, 0) [1号区中心(150,150)]
 *                                                      |
 *          3号暂存区 (X+)                              |  Y+ (向下)
 *                                                      v
 *   [2400,2400]                                     (0, 2400) [2号区中心(150,2250)]
 *                         [2号加工区 (Y+)]
 *
 * 航向与车体局部坐标系约定：
 *   - 航向定义：0 度时车头 (X_body 前+) 朝世界 Y+（向下），逆时针旋转为正；
 *   - 前向单位向量 F(yaw) = (-sin(yaw), +cos(yaw))
 *   - 左向单位向量 L(yaw) = (-cos(yaw), -sin(yaw))
 *     例如：0° 车头朝 Y+(向下)、+90° 朝 X-(向右)、-90° 朝 X+(向左)、180° 朝 Y-(向上)；
 *   - 统一旋转变换（局部位移/偏移 -> 世界增量）：
 *       world_dx = -fwd * sin(yaw) - left * cos(yaw)
 *       world_dy =  fwd * cos(yaw) - left * sin(yaw)
 * ============================================================================
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "nav_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 麦轮编号（按底盘安装位置语义索引） */
typedef enum {
    NAV_WHEEL_FL    = 0,
    NAV_WHEEL_FR    = 1,
    NAV_WHEEL_RL    = 2,
    NAV_WHEEL_RR    = 3,
    NAV_WHEEL_COUNT = 4
} nav_wheel_index_t;

/** 全场 8 段固定任务阶段编号 */
typedef enum {
    NAV_STAGE_TO_QRCODE     = 0,   /* 第0段：启停区 -> 二维码识别区 */
    NAV_STAGE_TO_RAW_B1     = 1,   /* 第1段：第1批 -> 原料区 */
    NAV_STAGE_TO_PROCESS_B1 = 2,   /* 第2段：第1批 -> 粗加工区 */
    NAV_STAGE_TO_STORAGE_B1 = 3,   /* 第3段：第1批 -> 暂存区 */
    NAV_STAGE_TO_RAW_B2     = 4,   /* 第4段：第2批 -> 原料区 */
    NAV_STAGE_TO_PROCESS_B2 = 5,   /* 第5段：第2批 -> 粗加工区 */
    NAV_STAGE_TO_STORAGE_B2 = 6,   /* 第6段：第2批 -> 暂存区 */
    NAV_STAGE_RETURN_HOME   = 7,   /* 第7段：返程回启停区 */
    NAV_STAGE_COUNT         = 8,
    NAV_STAGE_NONE          = 255
} nav_stage_id_t;

static inline float nav_deg_to_rad(float deg)
{
    return deg * (NAV_PI_F / 180.0f);
}

static inline float nav_rad_to_deg(float rad)
{
    return rad * (180.0f / NAV_PI_F);
}

/** 将角度归一化到 (-180, 180]（单位 deg） */
static inline float nav_wrap_deg_180(float deg)
{
    while (deg > 180.0f) {
        deg -= 360.0f;
    }
    while (deg <= -180.0f) {
        deg += 360.0f;
    }
    return deg;
}

/** 将角度归一化到 [0, 360)（单位 deg） */
static inline float nav_wrap_deg_360(float deg)
{
    while (deg >= 360.0f) {
        deg -= 360.0f;
    }
    while (deg < 0.0f) {
        deg += 360.0f;
    }
    return deg;
}

static inline float nav_clamp_f(float val, float lo, float hi)
{
    if (val < lo) {
        return lo;
    }
    if (val > hi) {
        return hi;
    }
    return val;
}

static inline int32_t nav_abs_i32(int32_t v)
{
    return (v < 0) ? -v : v;
}

/** 将车体局部位移/偏移 (fwd_mm, left_mm) 按当前航向角转换到世界坐标增量 */
static inline void nav_body_to_world_delta(float yaw_deg,
                                           float fwd_mm,
                                           float left_mm,
                                           float *world_dx,
                                           float *world_dy)
{
    float rad = nav_deg_to_rad(yaw_deg);
    float sin_y = sinf(rad);
    float cos_y = cosf(rad);

    if (world_dx != NULL) {
        *world_dx = -fwd_mm * sin_y - left_mm * cos_y;
    }
    if (world_dy != NULL) {
        *world_dy = fwd_mm * cos_y - left_mm * sin_y;
    }
}

/** 将世界坐标误差增量 (world_dx, world_dy) 按当前航向角投影到车体前/左方向 */
static inline void nav_world_to_body_delta(float yaw_deg,
                                           float world_dx,
                                           float world_dy,
                                           float *fwd_mm,
                                           float *left_mm)
{
    float rad = nav_deg_to_rad(yaw_deg);
    float sin_y = sinf(rad);
    float cos_y = cosf(rad);

    if (fwd_mm != NULL) {
        *fwd_mm = -sin_y * world_dx + cos_y * world_dy;
    }
    if (left_mm != NULL) {
        *left_mm = -cos_y * world_dx - sin_y * world_dy;
    }
}

/* ==================== 小端字节序读写（集中封装位拼接） ==================== */

#define NAV_BYTE_MASK 0xFFU

static inline uint16_t nav_read_u16_le(const uint8_t *buf)
{
    return (uint16_t)buf[0] | ((uint16_t)buf[1] << 8);
}

static inline uint32_t nav_read_u32_le(const uint8_t *buf)
{
    return (uint32_t)buf[0] |
           ((uint32_t)buf[1] << 8) |
           ((uint32_t)buf[2] << 16) |
           ((uint32_t)buf[3] << 24);
}

static inline int32_t nav_read_i32_le(const uint8_t *buf)
{
    return (int32_t)nav_read_u32_le(buf);
}

static inline float nav_read_f32_le(const uint8_t *buf)
{
    float val = 0.0f;
    memcpy(&val, buf, sizeof(val));
    return val;
}

static inline void nav_write_u16_le(uint8_t *buf, uint16_t val)
{
    buf[0] = (uint8_t)(val & NAV_BYTE_MASK);
    buf[1] = (uint8_t)((val >> 8) & NAV_BYTE_MASK);
}

static inline void nav_write_u32_le(uint8_t *buf, uint32_t val)
{
    buf[0] = (uint8_t)(val & NAV_BYTE_MASK);
    buf[1] = (uint8_t)((val >> 8) & NAV_BYTE_MASK);
    buf[2] = (uint8_t)((val >> 16) & NAV_BYTE_MASK);
    buf[3] = (uint8_t)((val >> 24) & NAV_BYTE_MASK);
}

#ifdef __cplusplus
}
#endif

#endif /* NAV2027_NAV_COMMON_H */
