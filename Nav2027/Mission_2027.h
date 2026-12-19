#ifndef MISSION_2027_H
#define MISSION_2027_H

#include <stdbool.h>
#include <stdint.h>

#include "Chassis_Ctrl.h"
#include "Lidar_S2.h"
#include "Map_Plan.h"
#include "Odom_Pos.h"
#include "Route_Run.h"
#include "Task_Code.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    MISSION_IDLE = 0,
    MISSION_WAIT_START,
    MISSION_WAIT_ODOM,
    MISSION_SCAN_LIDAR,
    MISSION_PLAN_PATH,
    MISSION_RUNNING,
    MISSION_DONE,
    MISSION_FAULT
} Mission_State;

typedef enum {
    MISSION_ERR_NONE = 0,
    MISSION_ERR_ODOM,
    MISSION_ERR_NO_PATH,
    MISSION_ERR_ROUTE
} Mission_Fault;

/* 可选回调（供非阻塞单步仿真使用；实车顺叙模式在 Mission_Run 里直接写工位函数） */
typedef struct {
    bool (*on_station)(uint8_t stage, Task_Info *task, void *ctx);
    void *ctx;
} Mission_Hooks;

typedef struct {
    Mission_State state;
    Mission_Fault fault;
    uint8_t start_zone;
    bool use_lidar;
    uint32_t enter_ms;

    Odom_Dev odom;
    Lidar_Dev lidar;
    Map_PlanResult plan;
    Chassis_Ctrl chassis;
    Route_Runner route;
    Task_Info task;
    Mission_Hooks hooks;

    int32_t obs_grids[MAP_GRID_NUM];
    int32_t obs_cnt;
} Mission_Ctx;

extern Mission_Ctx g_mission;           // 全局任务状态（供 Keil Watch 直接观察）

/* ==================== 实车顺叙入口（像原 main.c 一样从上往下读） ==================== */
void Mission_Run(void);
bool Mission_WaitStartAndAlign(Mission_Ctx *m);
bool Mission_ScanAndPlan(Mission_Ctx *m);
bool Mission_DriveToStage(Mission_Ctx *m, Stage_Id stage);

/* ==================== 非阻塞单步接口（PC 仿真与端到端测试用） ==================== */
void Mission_Init(Mission_Ctx *m, const Mission_Hooks *hooks);
void Mission_Step20ms(Mission_Ctx *m, uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* MISSION_2027_H */
