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
#define MAP_MAX_OBS_EDGES   12

/* 所选启停区的出发与回库坐标 */
typedef struct {
    uint8_t zone;           // START_ZONE_1 或 START_ZONE_2
    int32_t entry_node;     // 接入通道网的节点编号
    float init_x;
    float init_y;
    float init_yaw;
    float exit_x;           // 出库过渡点
    float exit_y;
    float exit_yaw;
    float park_x;           // 回库停车中心
    float park_y;
    float park_yaw;
    bool need_park;         // true=末段完成后直入蓝块中心
} Map_StartInfo;

/* 一次全局规划输出：8 段任务的带符号通道边序列 */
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

void Map_Init(void);                                                    // 初始化 3x3 通道网
bool Map_SetStartZone(uint8_t zone);                                    // 选择 1/2 号启停区
uint8_t Map_GetStartZone(void);                                         // 获取当前启停区
const Map_StartInfo *Map_GetStartInfo(void);                            // 获取出入库档案

int32_t Map_XYToGrid(float x, float y, float cell_margin);              // 世界坐标 -> 5x5 蛇形格号 (0~24)
int32_t Map_GridToEdges(int32_t grid_id, int32_t edges_out[2]);         // 障碍格号 -> 受阻通道边 (1~12)
bool Map_GetDockYaw(int32_t stage, float *yaw_deg);                     // 查询阶段终点的对接朝向

void Map_PlanAll(const int32_t *obs_grids, int32_t obs_cnt, Map_PlanResult *result);
bool Map_GetEdgePoints(int32_t signed_edge, float *sx, float *sy, float *tx, float *ty);
bool Map_GetEdgeTarget(int32_t signed_edge, float *tx, float *ty);

#ifdef __cplusplus
}
#endif

#endif /* MAP_PLAN_H */
