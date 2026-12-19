#ifndef CHASSIS_CTRL_H
#define CHASSIS_CTRL_H

#include <stdbool.h>
#include <stdint.h>

#include "Car_Math.h"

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

/* 重车闭环参数（Chassis_Init 自动加载 Car_Config.h，也可直接改动） */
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

    float strict_pos, strict_spd, strict_yaw, strict_wz;
    uint8_t strict_settle;

    float pass_pos, pass_spd, pass_yaw, pass_wz;
    uint8_t pass_settle;

    uint32_t odom_timeout_ms;
} Chassis_Cfg;

/* 全局参数、运行状态与四轮输出（Keil Watch 直接看） */
extern Chassis_Cfg Chassis_Param;
extern Chassis_State Chassis_CurState;
extern Chassis_Fault Chassis_CurFault;
extern float Chassis_Rpm[WHEEL_NUM];
extern float Chassis_Vx, Chassis_Vy, Chassis_Wz;
extern float Chassis_PosErr, Chassis_YawErr;

void Chassis_Init(void);                                                // 加载默认参数并就绪
bool Chassis_GoTo(float x, float y, float yaw);                         // 严格停稳走到 (x,y,yaw)
bool Chassis_GoToPass(float x, float y, float yaw);                     // 宽松路点衔接
bool Chassis_GoToLimit(float x, float y, float yaw, float max_rpm, bool pass_mode);
bool Chassis_TurnTo(float yaw);                                         // 严格原地转向
bool Chassis_TurnToPass(float yaw);                                     // 宽松过渡转向
void Chassis_Stop(void);                                                // 停机并清零命令
void Chassis_Update(float dt, uint32_t now_ms);                         // 20ms 闭环计算

#ifdef __cplusplus
}
#endif

#endif /* CHASSIS_CTRL_H */
