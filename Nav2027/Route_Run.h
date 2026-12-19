#ifndef ROUTE_RUN_H
#define ROUTE_RUN_H

#include <stdbool.h>
#include <stdint.h>

#include "Car_Math.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    ROUTE_IDLE = 0,
    ROUTE_EXIT_START,       // 保持摆车航向移出启停区蓝块
    ROUTE_TURN,             // 节点处原地转向对准下一条边
    ROUTE_MOVE,             // 沿通道边直行
    ROUTE_DOCK_TURN,        // 工位前转向到对接作业朝向
    ROUTE_WAIT_ACTION,      // 停稳，等上层做扫码/抓放动作
    ROUTE_LEAVE_STATION,    // 动作完保持朝向退回安全通道点
    ROUTE_NEXT_READY,       // 无需退库（如扫码后），准备出发下一段
    ROUTE_PARK_TURN,        // 终局回库前先转正停车角
    ROUTE_PARK_MOVE,        // 低速全向直入启停区中心
    ROUTE_DONE,
    ROUTE_FAULT
} Route_State;

typedef enum {
    ROUTE_ERR_NONE = 0,
    ROUTE_ERR_PLAN,
    ROUTE_ERR_EDGE,
    ROUTE_ERR_CHASSIS
} Route_Fault;

/* 全局走图状态（Keil Watch 直接看） */
extern Route_State Route_CurState;
extern Route_Fault Route_CurFault;
extern uint8_t Route_StageIdx;
extern uint8_t Route_DoneStage;
extern int32_t Route_CurEdge;
extern float Route_TgtX, Route_TgtY, Route_TgtYaw;

bool Route_Start(void);     // 按 Map_Plan 和 Map_Start 启动走图
void Route_Step(void);      // 每 20ms 在 Chassis_Update 之后调用
bool Route_Continue(void);  // 工位动作完成后放行进入下一段
void Route_Stop(void);      // 急停并清零走图状态

#ifdef __cplusplus
}
#endif

#endif /* ROUTE_RUN_H */
