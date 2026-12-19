#ifndef ROUTE_RUN_H
#define ROUTE_RUN_H

#include <stdbool.h>
#include <stdint.h>

#include "Car_Math.h"
#include "Chassis_Ctrl.h"
#include "Map_Plan.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 8 段走图状态机 */
typedef enum {
    ROUTE_IDLE = 0,
    ROUTE_EXIT_START,       // 保持摆车航向移出启停区蓝块
    ROUTE_TURN,             // 节点处原地转向对准下一条边
    ROUTE_MOVE,             // 沿通道边直行
    ROUTE_DOCK_TURN,        // 工位前转向到对接作业朝向
    ROUTE_WAIT_ACTION,      // 已停稳，等待上层做扫码/抓放动作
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

typedef struct {
    Map_PlanResult plan;
    Map_StartInfo start_info;

    Route_State state;
    Route_Fault fault;
    uint8_t stage_idx;
    uint8_t edge_idx;
    uint8_t done_stage;     // 刚到达停稳的阶段（见 Stage_Id）
    bool exit_done;
    bool turn_skipped;
    int32_t cur_edge;

    uint16_t done_wp;
    uint16_t total_wp;
    uint16_t skip_turns;

    float tgt_x;
    float tgt_y;
    float tgt_yaw;
} Route_Runner;

bool Route_Start(Route_Runner *rr, const Map_PlanResult *plan, Chassis_Ctrl *chassis);
void Route_Step(Route_Runner *rr, Chassis_Ctrl *chassis, const Odom_Pose *pose);
bool Route_Continue(Route_Runner *rr, Chassis_Ctrl *chassis);
void Route_Stop(Route_Runner *rr, Chassis_Ctrl *chassis);

#ifdef __cplusplus
}
#endif

#endif /* ROUTE_RUN_H */
