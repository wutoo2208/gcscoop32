#ifndef CHASSIS_CTRL_H
#define CHASSIS_CTRL_H

#include <stdbool.h>
#include <stdint.h>

#include "Car_Math.h"
#include "Odom_Pos.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    CHASSIS_IDLE = 0,
    CHASSIS_RUN,
    CHASSIS_DONE,
    CHASSIS_FAULT
} Chassis_State;

typedef enum {
    CHASSIS_ERR_NONE = 0,
    CHASSIS_ERR_DT,
    CHASSIS_ERR_ODOM
} Chassis_Fault;

typedef enum {
    CHASSIS_MODE_NONE = 0,
    CHASSIS_MODE_GOTO,
    CHASSIS_MODE_TURN
} Chassis_Mode;

/* 重车闭环参数（默认值来自 Car_Config.h） */
typedef struct {
    float wheel_dia;
    float half_lw;
    float max_rpm;
    float accel;
    float brake_decel;
    float min_rpm;
    float kp;
    float kd;
    float yaw_max_rpm;

    float strict_pos;
    float strict_spd;
    float strict_yaw;
    float strict_wz;
    uint8_t strict_settle;

    float pass_pos;
    float pass_spd;
    float pass_yaw;
    float pass_wz;
    uint8_t pass_settle;

    uint32_t odom_timeout_ms;
} Chassis_Cfg;

/* 单周期输出：四轮 RPM（FL/FR/RL/RR）和车体估算速度 */
typedef struct {
    float wheel_rpm[WHEEL_NUM];
    float vx;
    float vy;
    float wz;
    Chassis_State state;
    Chassis_Fault fault;
} Chassis_Out;

/* 底盘控制器上下文 */
typedef struct {
    Chassis_Cfg cfg;
    Chassis_State state;
    Chassis_Fault fault;
    Chassis_Mode mode;
    bool pass_mode;         // true=宽松路点衔接，false=严格停稳

    float tgt_x;
    float tgt_y;
    float tgt_yaw;
    float move_max_rpm;

    float cmd_vx;
    float cmd_vy;
    float cmd_wz;

    float pos_err;
    float yaw_err;
    uint8_t settle_cnt;
    bool ready;
} Chassis_Ctrl;

void Chassis_GetDefaultCfg(Chassis_Cfg *cfg);
bool Chassis_Init(Chassis_Ctrl *ctrl, const Chassis_Cfg *cfg);

bool Chassis_GoToXY(Chassis_Ctrl *ctrl, float x, float y, float yaw);
bool Chassis_GoToXYPass(Chassis_Ctrl *ctrl, float x, float y, float yaw);
bool Chassis_GoToXYLimit(Chassis_Ctrl *ctrl, float x, float y, float yaw, float max_rpm, bool pass_mode);
bool Chassis_TurnTo(Chassis_Ctrl *ctrl, float yaw);
bool Chassis_TurnToPass(Chassis_Ctrl *ctrl, float yaw);
void Chassis_Stop(Chassis_Ctrl *ctrl);

/**
  * @brief  按固定周期（20ms）执行位置/航向闭环与麦轮逆解
  * @param  ctrl   底盘控制器指针
  * @param  pose   最新对齐里程计位姿
  * @param  dt     控制周期（秒，(0, 0.1]）
  * @param  now_ms 当前系统毫秒时间
  * @param  out    输出四轮转速与状态
  */
void Chassis_Update(Chassis_Ctrl *ctrl, const Odom_Pose *pose, float dt, uint32_t now_ms, Chassis_Out *out);

#ifdef __cplusplus
}
#endif

#endif /* CHASSIS_CTRL_H */
