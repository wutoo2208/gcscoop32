#ifndef CAR_MATH_H
#define CAR_MATH_H

/*
 * ============================================================================
 * 文 件 名：Car_Math.h
 * 模    块：公共枚举、坐标系旋转变换与小端字节序读写工具
 * 说    明：纯头文件 inline 工具库，无外部状态，供导航/雷达/里程计/规划共用。
 *
 * 场地世界坐标系（俯视，右上角原点 (0,0)，X+ 向左，Y+ 向下，单位 mm）：
 *
 *   (2400,0) <-------- X+ (向左) -------- (0,0) [1号区]
 *                                          |
 *      暂存区 (X+)                          | Y+ (向下)
 *                                          v
 *   (2400,2400)                         (0,2400) [2号区]
 *                    粗加工区 (Y+)
 *
 * 车体航向约定：yaw = 0 度时车头朝世界 Y+（向下），逆时针旋转为正。
 *   车前单位向量 F = (-sin(yaw), +cos(yaw))
 *   车左单位向量 L = (-cos(yaw), -sin(yaw))
 *   校验：yaw=0   -> F=(0, +1) 朝下, L=(-1, 0) 朝右
 *         yaw=+90 -> F=(-1, 0) 朝右, L=(0, -1) 朝上（逆时针转 90 度）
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

/* 四轮数组统一索引（轮速数组/ID数组/极性数组全部按此顺序排列） */
typedef enum {
    WHEEL_FL  = 0,          // 左前轮（Front Left）
    WHEEL_FR  = 1,          // 右前轮（Front Right）
    WHEEL_RL  = 2,          // 左后轮（Rear Left）
    WHEEL_RR  = 3,          // 右后轮（Rear Right）
    WHEEL_NUM = 4           // 轮子总数
} Wheel_Id;

/* 全场 8 段固定任务阶段编号（一局两批搬运 + 扫码 + 回库） */
typedef enum {
    STAGE_QRCODE  = 0,      // 第0段：启停区 -> 二维码扫码区
    STAGE_RAW_1   = 1,      // 第1段：第1批 -> 原料转盘
    STAGE_PROC_1  = 2,      // 第2段：第1批 -> 粗加工区
    STAGE_SAVE_1  = 3,      // 第3段：第1批 -> 暂存区
    STAGE_RAW_2   = 4,      // 第4段：第2批 -> 原料转盘
    STAGE_PROC_2  = 5,      // 第5段：第2批 -> 粗加工区
    STAGE_SAVE_2  = 6,      // 第6段：第2批 -> 暂存区
    STAGE_GO_HOME = 7,      // 第7段：返程回启停区
    STAGE_NUM     = 8,      // 阶段总数
    STAGE_NONE    = 255     // 无效/未指定阶段
} Stage_Id;

/* -------------------- 1. 角度换算与限幅工具 -------------------- */

/**
  * @brief  角度制转弧度制
  * @param  deg 角度 (deg)
  * @retval 弧度 (rad)
  */
static inline float Math_DegToRad(float deg)
{
    return deg * (CAR_PI / 180.0f);     // 乘以 pi/180
}

/**
  * @brief  弧度制转角度制
  * @param  rad 弧度 (rad)
  * @retval 角度 (deg)
  */
static inline float Math_RadToDeg(float rad)
{
    return rad * (180.0f / CAR_PI);     // 乘以 180/pi
}

/**
  * @brief  将任意角度折叠到 (-180, 180] 区间（用于航向最短角差计算）
  * @param  deg 原始角度 (deg)
  * @retval 折叠后的角度 (deg)
  */
static inline float Math_Wrap180(float deg)
{
    while (deg > 180.0f) {              // 大于 180 度则循环减整圈
        deg -= 360.0f;
    }
    while (deg <= -180.0f) {            // 小于等于 -180 度则循环加整圈
        deg += 360.0f;
    }
    return deg;
}

/**
  * @brief  将任意角度折叠到 [0, 360) 区间（用于雷达扫描角归一化）
  * @param  deg 原始角度 (deg)
  * @retval 折叠后的角度 (deg)
  */
static inline float Math_Wrap360(float deg)
{
    while (deg >= 360.0f) {             // 大于等于 360 度则循环减整圈
        deg -= 360.0f;
    }
    while (deg < 0.0f) {                // 小于 0 度则循环加整圈
        deg += 360.0f;
    }
    return deg;
}

/**
  * @brief  浮点数上下限钳位
  * @param  val   待限幅输入值
  * @param  min_v 允许最小值
  * @param  max_v 允许最大值
  * @retval 钳位后的输出值
  */
static inline float Math_Clamp(float val, float min_v, float max_v)
{
    if (val < min_v) {                  // 低于下限则返回下限
        return min_v;
    }
    if (val > max_v) {                  // 高于上限则返回上限
        return max_v;
    }
    return val;                         // 在区间内原样返回
}

/* -------------------- 2. 平面坐标旋转变换 -------------------- */

/**
  * @brief  车体局部增量 (前 fwd, 左 left) 转场地世界坐标增量 (dx, dy)
  * @param  yaw_deg 当前车体航向角 (deg)
  * @param  fwd     车体前进方向分量 (mm 或 mm/s)
  * @param  left    车体向左方向分量 (mm 或 mm/s)
  * @param  dx      输出世界 X 方向分量（可传 NULL）
  * @param  dy      输出世界 Y 方向分量（可传 NULL）
  * @retval 无
  */
static inline void Math_BodyToWorld(float yaw_deg,
                                    float fwd,
                                    float left,
                                    float *dx,
                                    float *dy)
{
    float rad = Math_DegToRad(yaw_deg); // 角度转弧度供三角函数使用
    float s = sinf(rad);                // 预计算 sin(yaw)
    float c = cosf(rad);                // 预计算 cos(yaw)
    if (dx != NULL) {
        *dx = -fwd * s - left * c;      // W_x = fwd*F_x + left*L_x
    }
    if (dy != NULL) {
        *dy = fwd * c - left * s;       // W_y = fwd*F_y + left*L_y
    }
}

/**
  * @brief  场地世界误差 (dx, dy) 转车体局部方向 (前 fwd, 左 left)
  * @param  yaw_deg 当前车体航向角 (deg)
  * @param  dx      世界 X 方向误差或位移 (mm 或 mm/s)
  * @param  dy      世界 Y 方向误差或位移 (mm 或 mm/s)
  * @param  fwd     输出车体前进方向分量（可传 NULL）
  * @param  left    输出车体向左方向分量（可传 NULL）
  * @retval 无
  */
static inline void Math_WorldToBody(float yaw_deg,
                                    float dx,
                                    float dy,
                                    float *fwd,
                                    float *left)
{
    float rad = Math_DegToRad(yaw_deg); // 角度转弧度
    float s = sinf(rad);                // 预计算 sin(yaw)
    float c = cosf(rad);                // 预计算 cos(yaw)
    if (fwd != NULL) {
        *fwd = -s * dx + c * dy;        // 正交逆变换：与 F 点乘
    }
    if (left != NULL) {
        *left = -c * dx - s * dy;       // 正交逆变换：与 L 点乘
    }
}

/* -------------------- 3. 小端字节序读写（避免裸指针强转引发非对齐异常） -------------------- */

/**
  * @brief  从字节流小端读取 uint16_t
  * @param  buf 至少 2 字节的输入缓冲地址
  * @retval 解出的无符号 16 位整数
  */
static inline uint16_t Math_ReadU16LE(const uint8_t *buf)
{
    return (uint16_t)buf[0] | ((uint16_t)buf[1] << 8);      // 低字节在前，高字节左移 8 位
}

/**
  * @brief  从字节流小端读取 uint32_t
  * @param  buf 至少 4 字节的输入缓冲地址
  * @retval 解出的无符号 32 位整数
  */
static inline uint32_t Math_ReadU32LE(const uint8_t *buf)
{
    return (uint32_t)buf[0] |                               // 第 0 字节（最低 8 位）
           ((uint32_t)buf[1] << 8) |                        // 第 1 字节
           ((uint32_t)buf[2] << 16) |                       // 第 2 字节
           ((uint32_t)buf[3] << 24);                        // 第 3 字节（最高 8 位）
}

/**
  * @brief  从字节流小端读取 int32_t
  * @param  buf 至少 4 字节的输入缓冲地址
  * @retval 解出的有符号 32 位整数
  */
static inline int32_t Math_ReadI32LE(const uint8_t *buf)
{
    return (int32_t)Math_ReadU32LE(buf);                    // 先按无符号拼装再转补码有符号
}

/**
  * @brief  从字节流小端读取 IEEE-754 单精度 float
  * @param  buf 至少 4 字节的输入缓冲地址
  * @retval 解出的单精度浮点数
  */
static inline float Math_ReadF32LE(const uint8_t *buf)
{
    float val = 0.0f;
    memcpy(&val, buf, sizeof(val));                         // 用 memcpy 搬运 4 字节，安全规避对齐与别名问题
    return val;
}

/**
  * @brief  按小端顺序向字节流写入 uint16_t
  * @param  buf 至少 2 字节的输出缓冲地址
  * @param  val 待写入的 16 位无符号整数
  * @retval 无
  */
static inline void Math_WriteU16LE(uint8_t *buf, uint16_t val)
{
    buf[0] = (uint8_t)(val & 0xFFU);                        // 写入低 8 位
    buf[1] = (uint8_t)((val >> 8) & 0xFFU);                 // 写入高 8 位
}

/**
  * @brief  按小端顺序向字节流写入 uint32_t
  * @param  buf 至少 4 字节的输出缓冲地址
  * @param  val 待写入的 32 位无符号整数
  * @retval 无
  */
static inline void Math_WriteU32LE(uint8_t *buf, uint32_t val)
{
    buf[0] = (uint8_t)(val & 0xFFU);                        // 最低字节
    buf[1] = (uint8_t)((val >> 8) & 0xFFU);                 // 次低字节
    buf[2] = (uint8_t)((val >> 16) & 0xFFU);                // 次高字节
    buf[3] = (uint8_t)((val >> 24) & 0xFFU);                // 最高字节
}

#ifdef __cplusplus
}
#endif

#endif /* CAR_MATH_H */
