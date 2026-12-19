#ifndef MAP_PLAN_H
#define MAP_PLAN_H

#include <stdbool.h>
#include <stdint.h>

#include "Car_Math.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MAP_MAX_NODES       20
#define MAP_MAX_EDGES       30
#define MAP_MAX_PATH_LEN    30

typedef struct {
    uint8_t zone;           // START_ZONE_1 或 START_ZONE_2
    int32_t entry_node;     // 接入通道网的节点编号
    float init_x, init_y, init_yaw;
    float exit_x, exit_y, exit_yaw;
    float park_x, park_y, park_yaw;
    bool need_park;
} Map_StartInfo;

typedef struct {
    int32_t edge_path[STAGE_NUM][MAP_MAX_PATH_LEN];
    int32_t len[STAGE_NUM];
    bool ok[STAGE_NUM];
    int32_t dist_mm[STAGE_NUM];
    int32_t turn_cnt[STAGE_NUM];
    float turn_deg[STAGE_NUM];
    float total_cost[STAGE_NUM];
    uint8_t start_zone;
} Map_PlanResult;

/* 全局启停区档案与 8 段规划结果（Keil Watch 直接看） */
extern Map_StartInfo Map_Start;
extern Map_PlanResult Map_Plan;

void Map_Init(void);                                                    // 初始化 3x3 通道网
bool Map_SetStartZone(uint8_t zone);                                    // 选择 1/2 号启停区
uint8_t Map_GetStartZone(void);                                         // 获取当前启停区

int32_t Map_XYToGrid(float x, float y, float cell_margin);              // 世界坐标 -> 5x5 蛇形格号
int32_t Map_GridToEdges(int32_t grid_id, int32_t edges_out[2]);         // 障碍格号 -> 封锁边编号
bool Map_GetDockYaw(int32_t stage, float *yaw_deg);                     // 查询阶段对接朝向

void Map_PlanAll(const int32_t *obs_grids, int32_t obs_cnt);            // 结果直接写入 Map_Plan
bool Map_GetEdgePoints(int32_t signed_edge, float *sx, float *sy, float *tx, float *ty);
bool Map_GetEdgeTarget(int32_t signed_edge, float *tx, float *ty);

#ifdef __cplusplus
}
#endif

#endif /* MAP_PLAN_H */
