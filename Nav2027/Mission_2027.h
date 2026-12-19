#ifndef MISSION_2027_H
#define MISSION_2027_H

#include <stdbool.h>
#include <stdint.h>

#include "Car_Math.h"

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

/* 可选回调（仅非阻塞单步仿真用；实车顺叙模式在 Mission_Run 里直接写工位函数） */
typedef bool (*Mission_StationFn)(uint8_t stage);

/* 全局可观测任务状态（Keil Watch 直接看） */
extern Mission_State Mission_CurState;
extern Mission_Fault Mission_CurFault;
extern uint8_t Mission_StartZone;
extern bool Mission_UseLidar;
extern int32_t Mission_ObsGrids[MAP_GRID_NUM];
extern int32_t Mission_ObsCnt;

/* ==================== 实车顺叙入口（零指针，从上往下读） ==================== */
void Mission_Run(void);
bool Mission_WaitStartAndAlign(void);
bool Mission_ScanAndPlan(void);
bool Mission_DriveToStage(Stage_Id stage);

/* ==================== 非阻塞单步接口（PC 仿真与测试用） ==================== */
void Mission_Init(Mission_StationFn station_cb);
void Mission_Step20ms(uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* MISSION_2027_H */
