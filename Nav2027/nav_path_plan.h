#ifndef NAV2027_NAV_PATH_PLAN_H
#define NAV2027_NAV_PATH_PLAN_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define NAV_PP_MAX_NODES            20U
#define NAV_PP_MAX_EDGES            30U
#define NAV_PP_MAX_STAGES           8U
#define NAV_PP_MAX_PATH_LEN         NAV_PP_MAX_EDGES
#define NAV_PP_MAX_OBSTACLE_EDGES   12U

/* 所选启停区全流程配置 */
typedef struct {
    uint8_t zone;
    int32_t route_node;
    float initial_x_mm;
    float initial_y_mm;
    float initial_yaw_deg;
    float exit_x_mm;
    float exit_y_mm;
    float exit_yaw_deg;
    float park_x_mm;
    float park_y_mm;
    float park_yaw_deg;
    uint8_t final_parking_required;
} nav_start_profile_t;

/* 一次规划输出：固定 8 段任务的带符号边序列 */
typedef struct {
    int32_t edge_path[NAV_PP_MAX_STAGES][NAV_PP_MAX_PATH_LEN];
    int32_t length[NAV_PP_MAX_STAGES];
    uint8_t ok[NAV_PP_MAX_STAGES];
    int32_t distance_mm[NAV_PP_MAX_STAGES];
    int32_t turn_count[NAV_PP_MAX_STAGES];
    float turn_degrees[NAV_PP_MAX_STAGES];
    float total_cost[NAV_PP_MAX_STAGES];
    uint8_t start_zone;
} nav_path_plan_result_t;

/* 初始化节点图 */
void nav_path_plan_init(void);

/* 选择启停区（1 或 2，合法返回 1，非法保持原配置并返回 0） */
uint8_t nav_path_plan_select_zone(uint8_t zone);
uint8_t nav_path_plan_get_zone(void);
const nav_start_profile_t *nav_path_plan_get_start_profile(void);

/*
 * 场地世界坐标 (x_mm, y_mm) 转 5x5 蛇形方格编号 (0~24)。
 * 若点落在场地外或距离方格边界小于 cell_margin_mm，返回 -1（防止边界误判）。
 */
int32_t nav_path_xy_to_grid_id(float x_mm, float y_mm, float cell_margin_mm);

/* 障碍方格 grid_id (0~24) 映射成需封锁的边编号 (1~12)，返回边数 0/1/2 */
int32_t nav_path_grid_to_edges(int32_t grid_id, int32_t edges_out[2]);

/* 查询某段终点（stage 0~7）的工位对接期望航向，成功返回 1 */
uint8_t nav_path_plan_stage_docking_yaw(int32_t stage, float *yaw_deg);

/* 输入障碍方格编号数组及数量，一次性规划 8 段路径 */
void nav_path_plan_run(const int32_t *grid_ids,
                       int32_t grid_count,
                       nav_path_plan_result_t *result);

/* 根据带符号边编号取得起点与终点绝对坐标，成功返回 1 */
uint8_t nav_path_plan_edge_points(int32_t signed_edge,
                                  float *start_x_mm,
                                  float *start_y_mm,
                                  float *target_x_mm,
                                  float *target_y_mm);

/* 根据带符号边编号仅取得终点绝对坐标，成功返回 1 */
uint8_t nav_path_plan_edge_target(int32_t signed_edge,
                                  float *target_x_mm,
                                  float *target_y_mm);

#ifdef __cplusplus
}
#endif

#endif /* NAV2027_NAV_PATH_PLAN_H */
