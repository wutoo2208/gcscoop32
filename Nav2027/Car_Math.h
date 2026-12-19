#ifndef CAR_MATH_H
#define CAR_MATH_H

/*
 * ============================================================================
 * 公共枚举、坐标系变换与小端字节读写工具
 * ============================================================================
 * 场地世界坐标系（俯视，右上角原点 (0,0)，X+ 向左，Y+ 向下）：
 *   (2400,0) <-------- X+ (向左) -------- (0,0) [1号区]
 *                                          |
 *      暂存区 (X+)                          | Y+ (向下)
 *                                          v
 *   (2400,2400)                         (0,2400) [2号区]
 *                    粗加工区 (Y+)
 *
 * 车体航向约定：0度时车头朝 Y+（向下），逆时针旋转为正。
 *   车前向量 F = (-sin(yaw), +cos(yaw))
 *   车左向量 L = (-cos(yaw), -sin(yaw))
 * ============================================================================
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "Car_Config.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 四轮数组统一索引 */
typedef enum {
    WHEEL_FL  = 0,
    WHEEL_FR  = 1,
    WHEEL_RL  = 2,
    WHEEL_RR  = 3,
    WHEEL_NUM = 4
} Wheel_Id;

/* 全场 8 段固定任务阶段编号 */
typedef enum {
    STAGE_QRCODE  = 0,      // 第0段：启停区 -> 二维码扫码区
    STAGE_RAW_1   = 1,      // 第1段：第1批 -> 原料转盘
    STAGE_PROC_1  = 2,      // 第2段：第1批 -> 粗加工区
    STAGE_SAVE_1  = 3,      // 第3段：第1批 -> 暂存区
    STAGE_RAW_2   = 4,      // 第4段：第2批 -> 原料转盘
    STAGE_PROC_2  = 5,      // 第5段：第2批 -> 粗加工区
    STAGE_SAVE_2  = 6,      // 第6段：第2批 -> 暂存区
    STAGE_GO_HOME = 7,      // 第7段：返程回启停区
    STAGE_NUM     = 8,
    STAGE_NONE    = 255
} Stage_Id;

/* -------------------- 角度与限幅工具 -------------------- */

static inline float Math_DegToRad(float deg)
{
    return deg * (CAR_PI / 180.0f);
}

static inline float Math_RadToDeg(float rad)
{
    return rad * (180.0f / CAR_PI);
}

/* 把角度折叠到 (-180, 180] */
static inline float Math_Wrap180(float deg)
{
    while (deg > 180.0f) {
        deg -= 360.0f;
    }
    while (deg <= -180.0f) {
        deg += 360.0f;
    }
    return deg;
}

/* 把角度折叠到 [0, 360) */
static inline float Math_Wrap360(float deg)
{
    while (deg >= 360.0f) {
        deg -= 360.0f;
    }
    while (deg < 0.0f) {
        deg += 360.0f;
    }
    return deg;
}

static inline float Math_Clamp(float val, float min_v, float max_v)
{
    if (val < min_v) {
        return min_v;
    }
    if (val > max_v) {
        return max_v;
    }
    return val;
}

/* -------------------- 坐标旋转工具 -------------------- */

/* 车体局部增量 (前fwd, 左left) -> 场地世界坐标增量 (dx, dy) */
static inline void Math_BodyToWorld(float yaw_deg,
                                    float fwd,
                                    float left,
                                    float *dx,
                                    float *dy)
{
    float rad = Math_DegToRad(yaw_deg);
    float s = sinf(rad);
    float c = cosf(rad);
    if (dx != NULL) {
        *dx = -fwd * s - left * c;
    }
    if (dy != NULL) {
        *dy = fwd * c - left * s;
    }
}

/* 场地世界误差 (dx, dy) -> 车体局部方向 (前fwd, 左left) */
static inline void Math_WorldToBody(float yaw_deg,
                                    float dx,
                                    float dy,
                                    float *fwd,
                                    float *left)
{
    float rad = Math_DegToRad(yaw_deg);
    float s = sinf(rad);
    float c = cosf(rad);
    if (fwd != NULL) {
        *fwd = -s * dx + c * dy;
    }
    if (left != NULL) {
        *left = -c * dx - s * dy;
    }
}

/* -------------------- 小端字节读写（避免裸指针强转对齐问题） -------------------- */

static inline uint16_t Math_ReadU16LE(const uint8_t *buf)
{
    return (uint16_t)buf[0] | ((uint16_t)buf[1] << 8);
}

static inline uint32_t Math_ReadU32LE(const uint8_t *buf)
{
    return (uint32_t)buf[0] |
           ((uint32_t)buf[1] << 8) |
           ((uint32_t)buf[2] << 16) |
           ((uint32_t)buf[3] << 24);
}

static inline int32_t Math_ReadI32LE(const uint8_t *buf)
{
    return (int32_t)Math_ReadU32LE(buf);
}

static inline float Math_ReadF32LE(const uint8_t *buf)
{
    float val = 0.0f;
    memcpy(&val, buf, sizeof(val));
    return val;
}

static inline void Math_WriteU16LE(uint8_t *buf, uint16_t val)
{
    buf[0] = (uint8_t)(val & 0xFFU);
    buf[1] = (uint8_t)((val >> 8) & 0xFFU);
}

static inline void Math_WriteU32LE(uint8_t *buf, uint32_t val)
{
    buf[0] = (uint8_t)(val & 0xFFU);
    buf[1] = (uint8_t)((val >> 8) & 0xFFU);
    buf[2] = (uint8_t)((val >> 16) & 0xFFU);
    buf[3] = (uint8_t)((val >> 24) & 0xFFU);
}

#ifdef __cplusplus
}
#endif

#endif /* CAR_MATH_H */
