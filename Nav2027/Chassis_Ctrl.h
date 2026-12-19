#ifndef CHASSIS_CTRL_H
#define CHASSIS_CTRL_H

/*
 * ============================================================================
 * 文 件 名：Chassis_Ctrl.h
 * 模    块：重车麦克纳姆轮点对点位姿闭环控制器（单实例）
 * 说    明：消费 Odom_Pos 的实时世界位姿，采用平方根刹车曲线 + 航向 PD 阻尼 +
 *          加减速斜坡限幅 + O 型麦轮逆解等比例饱和，输出四轮目标 RPM 至 Chassis_Rpm。
 * ============================================================================
 */

#include <stdbool.h>
#include <stdint.h>

#include "Car_Math.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 底盘闭环执行状态 */
typedef enum {
    CHASSIS_IDLE = 0,       // 空闲待命，轮速输出为 0
    CHASSIS_RUN,            // 正在闭环逼近目标位姿
    CHASSIS_DONE,           // 已在容差内稳定够指定周期数
    CHASSIS_FAULT           // 故障停机（周期异常或里程计离线）
} Chassis_State;

/* 底盘故障码 */
typedef enum {
    CHASSIS_ERR_NONE = 0,   // 无故障
    CHASSIS_ERR_DT,         // 控制周期 dt 非法（<=0 或 >0.1s 或未初始化）
    CHASSIS_ERR_ODOM        // 里程计离线、超时或输出 NaN/Inf
} Chassis_Fault;

/* 底盘运动模式 */
typedef enum {
    CHASSIS_MODE_NONE = 0,  // 无指令
    CHASSIS_MODE_GOTO,      // 平移 + 航向同时闭环走到 (x, y, yaw)
    CHASSIS_MODE_TURN       // 仅原地转向至目标航向 yaw
} Chassis_Mode;

/* 重车闭环参数结构体（Chassis_Init 从 Car_Config.h 加载，也可在线微调） */
typedef struct {
    float wheel_dia;            // 麦轮直径 (mm)
    float half_lw;              // 半轮距 + 半轴距 (mm)
    float max_rpm;              // 全局最高轮速上限 (RPM)
    float accel;                // 加速度斜坡上限 (RPM/s)
    float brake_decel;          // 刹车曲线减速度 (mm/s^2)
    float min_rpm;              // 末段最小逼近轮速 (RPM)
    float kp;                   // 航向环比例系数 (RPM/deg)
    float kd;                   // 航向环角速度阻尼系数 (RPM/(deg/s))
    float yaw_max_rpm;          // 航向纠偏最大轮速分量 (RPM)

    float strict_pos;           // 严格模式位置容差 (mm)
    float strict_spd;           // 严格模式线速度容差 (mm/s)
    float strict_yaw;           // 严格模式航向容差 (deg)
    float strict_wz;            // 严格模式角速度容差 (deg/s)
    uint8_t strict_settle;      // 严格模式连续稳定周期数

    float pass_pos;             // 过点模式位置容差 (mm)
    float pass_spd;             // 过点模式线速度容差 (mm/s)
    float pass_yaw;             // 过点模式航向容差 (deg)
    float pass_wz;              // 过点模式角速度容差 (deg/s)
    uint8_t pass_settle;        // 过点模式连续稳定周期数

    uint32_t odom_timeout_ms;   // 里程计断链判定阈值 (ms)
} Chassis_Cfg;

/* 全局参数、运行状态与四轮输出（Keil Watch 直接查看） */
extern Chassis_Cfg Chassis_Param;           // 当前生效的闭环参数
extern Chassis_State Chassis_CurState;      // 当前控制状态
extern Chassis_Fault Chassis_CurFault;      // 当前故障码
extern float Chassis_Rpm[WHEEL_NUM];        // 四轮目标转速 (RPM: FL/FR/RL/RR)
extern float Chassis_Vx;                    // 限幅后车体前向指令速度 (mm/s)
extern float Chassis_Vy;                    // 限幅后车体左向指令速度 (mm/s)
extern float Chassis_Wz;                    // 限幅后车体角速度指令 (deg/s)
extern float Chassis_PosErr;                // 当前距目标直线误差 (mm)
extern float Chassis_YawErr;                // 当前距目标航向误差 (deg)

/**
  * @brief  从 Car_Config.h 加载默认重车参数并复位底盘状态
  * @param  无
  * @retval 无
  */
void Chassis_Init(void);

/**
  * @brief  严格模式走到目标位姿 (x, y, yaw) 并停稳
  * @param  x/y 目标世界坐标 (mm)；yaw 目标世界航向 (deg)
  * @retval true=指令接收成功；false=未初始化或参数非有限数
  */
bool Chassis_GoTo(float x, float y, float yaw);

/**
  * @brief  宽松路点衔接模式走到 (x, y, yaw)（不刹死）
  * @param  x/y 目标世界坐标 (mm)；yaw 目标世界航向 (deg)
  * @retval true=成功；false=失败
  */
bool Chassis_GoToPass(float x, float y, float yaw);

/**
  * @brief  自定义限速与容差模式的位姿闭环移动指令
  * @param  x/y       目标世界坐标 (mm)
  * @param  yaw       目标世界航向 (deg)
  * @param  max_rpm   本次指令限速 (RPM，会自动钳位到 Chassis_Param.max_rpm)
  * @param  pass_mode true=宽松过点容差，false=严格停稳容差
  * @retval true=成功；false=失败
  */
bool Chassis_GoToLimit(float x, float y, float yaw, float max_rpm, bool pass_mode);

/**
  * @brief  严格模式原地转向至目标航向
  * @param  yaw 目标世界航向 (deg)
  * @retval true=成功；false=失败
  */
bool Chassis_TurnTo(float yaw);

/**
  * @brief  宽松模式原地过渡转向至目标航向
  * @param  yaw 目标世界航向 (deg)
  * @retval true=成功；false=失败
  */
bool Chassis_TurnToPass(float yaw);

/**
  * @brief  立即停止底盘闭环并清零四轮转速指令
  * @param  无
  * @retval 无
  */
void Chassis_Stop(void);

/**
  * @brief  执行一次 20ms 底盘闭环解算（结果输出到 Chassis_Rpm）
  * @param  dt     本次控制周期 (s)，正常为 0.02f
  * @param  now_ms 当前系统时间戳 (ms)，用于里程计超时判断
  * @retval 无
  */
void Chassis_Update(float dt, uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* CHASSIS_CTRL_H */
