#ifndef NAV2027_NAV_PATH_PLAN_H
#define NAV2027_NAV_PATH_PLAN_H

#include <stdbool.h>
#include <stdint.h>

#include "nav_common.h"

#ifdef __cplusplus
extern "C" {
#endif

#define NAV_PP_MAX_NODES            20
#define NAV_PP_MAX_EDGES            30
#define NAV_PP_MAX_STAGES           NAV_STAGE_COUNT
#define NAV_PP_MAX_PATH_LEN         NAV_PP_MAX_EDGES
#define NAV_PP_MAX_OBSTACLE_EDGES   12

/** 所选启停区全流程运动配置（坐标单位 mm / deg） */
typedef struct {
    uint8_t zone;                   /* 启停区编号：NAV_START_ZONE_1 或 NAV_START_ZONE_2 */
    int32_t route_node;             /* 启停区出入口接入的拓扑节点编号 */
    float initial_x_mm;             /* 静止起步世界 X（mm） */
    float initial_y_mm;             /* 静止起步世界 Y（mm） */
    float initial_yaw_deg;          /* 静止起步世界航向（deg） */
    float exit_x_mm;                /* 出库安全过渡点 X（mm） */
    float exit_y_mm;                /* 出库安全过渡点 Y（mm） */
    float exit_yaw_deg;             /* 出库过渡阶段保持航向（deg） */
    float park_x_mm;                /* 终局回库中心 X（mm） */
    float park_y_mm;                /* 终局回库中心 Y（mm） */
    float park_yaw_deg;             /* 终局回库对齐航向（deg） */
    bool final_parking_required;    /* 是否在末段结束后直入启停区中心 */
} nav_start_profile_t;

/** 一次全局规划输出：固定 8 段任务的带符号边序列 */
typedef struct {
    int32_t edge_path[NAV_PP_MAX_STAGES][NAV_PP_MAX_PATH_LEN];
    int32_t length[NAV_PP_MAX_STAGES];
    bool ok[NAV_PP_MAX_STAGES];
    int32_t distance_mm[NAV_PP_MAX_STAGES];
    int32_t turn_count[NAV_PP_MAX_STAGES];
    float turn_degrees[NAV_PP_MAX_STAGES];
    float total_cost[NAV_PP_MAX_STAGES];
    uint8_t start_zone;
} nav_path_plan_result_t;

/**
 * @brief  初始化 3x3 安全通道节点图与 12 条无向可行通道。
 * @note   非阻塞；须在调用任何规划或查询接口前执行一次。
 */
void nav_path_plan_init(void);

/**
 * @brief  切换当前比赛选用的启停区，并更新首末段起止节点。
 * @param  zone 启停区编号（NAV_START_ZONE_1 或 NAV_START_ZONE_2）。
 * @return true 选区合法且已更新；false 参数非法，保持原配置不变。
 * @note   非阻塞。
 */
bool nav_path_plan_select_zone(uint8_t zone);

/**
 * @brief  获取当前已激活的启停区编号（1 或 2）。
 * @return 当前启停区编号。
 * @note   非阻塞；只读。
 */
uint8_t nav_path_plan_get_zone(void);

/**
 * @brief  获取当前启停区对应的出入库档案指针。
 * @return 指向内部静态只读配置结构体的指针。
 * @note   非阻塞；只读。
 */
const nav_start_profile_t *nav_path_plan_get_start_profile(void);

/**
 * @brief  将场地世界坐标 (x_mm, y_mm) 映射为 5x5 蛇形障碍格编号 (0~24)。
 * @param  x_mm           世界 X 坐标（mm），有效范围 [0, 2400)。
 * @param  y_mm           世界 Y 坐标（mm），有效范围 [0, 2400)。
 * @param  cell_margin_mm 单元格内缩安全边距（mm）；为 0 时不内缩。
 * @return 0~24 为合法栅格编号；-1 表示出界或落入边距防抖区。
 * @note   非阻塞；纯计算。
 */
int32_t nav_path_xy_to_grid_id(float x_mm, float y_mm, float cell_margin_mm);

/**
 * @brief  将雷达识别到的障碍格编号 (0~24) 映射为受阻的道路边编号 (1~12)。
 * @param  grid_id   栅格编号（0~24）。
 * @param  edges_out 非空输出数组，至少容纳 2 个 int32_t。
 * @return 写入的有效受阻边数（0、1 或 2）。
 * @note   非阻塞；纯查表。
 */
int32_t nav_path_grid_to_edges(int32_t grid_id, int32_t edges_out[2]);

/**
 * @brief  查询第 stage 段终点的工位对接期望航向角。
 * @param  stage   阶段索引（0~7，见 nav_stage_id_t）。
 * @param  yaw_deg 非空输出指针，返回目标航向角（deg）。
 * @return true 该阶段存在对接航向且已写入；false 参数非法或无对接旋转。
 * @note   非阻塞；只读。
 */
bool nav_path_plan_stage_docking_yaw(int32_t stage, float *yaw_deg);

/**
 * @brief  输入障碍方格编号数组，使用定向 A* 一次性规划全场 8 段避障路径。
 * @param  grid_ids   障碍格编号数组，可为空（表示无新增障碍）。
 * @param  grid_count 数组元素个数；<= 0 视为无障碍。
 * @param  result     非空输出结构体，保存 8 段边序列与代价统计。
 * @note   非阻塞；会更新内部边阻塞标记。
 */
void nav_path_plan_run(const int32_t *grid_ids,
                       int32_t grid_count,
                       nav_path_plan_result_t *result);

/**
 * @brief  根据带符号边编号取得该段通道的起点与终点世界坐标。
 * @param  signed_edge 正值沿正方向，负值沿反方向（绝对值范围 1~12）。
 * @param  start_x_mm  非空输出：起点 X（mm）。
 * @param  start_y_mm  非空输出：起点 Y（mm）。
 * @param  target_x_mm 非空输出：终点 X（mm）。
 * @param  target_y_mm 非空输出：终点 Y（mm）。
 * @return true 查询成功；false 参数非法或边编号不存在。
 * @note   非阻塞。
 */
bool nav_path_plan_edge_points(int32_t signed_edge,
                               float *start_x_mm,
                               float *start_y_mm,
                               float *target_x_mm,
                               float *target_y_mm);

/**
 * @brief  根据带符号边编号仅取得该段通道终点的世界坐标。
 * @param  signed_edge 正/负边编号（绝对值范围 1~12）。
 * @param  target_x_mm 非空输出：终点 X（mm）。
 * @param  target_y_mm 非空输出：终点 Y（mm）。
 * @return true 查询成功；false 参数非法或边编号不存在。
 * @note   非阻塞。
 */
bool nav_path_plan_edge_target(int32_t signed_edge,
                               float *target_x_mm,
                               float *target_y_mm);

#ifdef __cplusplus
}
#endif

#endif /* NAV2027_NAV_PATH_PLAN_H */
