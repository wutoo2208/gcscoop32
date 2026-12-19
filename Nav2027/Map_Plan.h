#ifndef MAP_PLAN_H
#define MAP_PLAN_H

/*
 * ============================================================================
 * 文 件 名：Map_Plan.h
 * 模    块：3x3 安全通道拓扑建模与带转向代价的 A* 路径规划（单实例）
 * 说    明：根据 1/2 号启停区与雷达扫出的 5x5 障碍格编号，自动封锁对应通道边，
 *          一次性规划出比赛全场 8 个阶段（扫码/两批搬运/回库）的最优带符号边序列，
 *          结果直接保存在全局结构体 Map_Plan 中，供 Route_Run 读取与 Keil Watch 观察。
 * ============================================================================
 */

#include <stdbool.h>
#include <stdint.h>

#include "Car_Math.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MAP_MAX_NODES       20          // 节点表最大容量（当前使用 9 个节点 N0~N8）
#define MAP_MAX_EDGES       30          // 无向通道边最大容量（当前使用 12 条边 E1~E12）
#define MAP_MAX_PATH_LEN    30          // 单阶段路径最多容纳的有向边条数

/* 当前启停区完整位置档案（发车、出口、终局回库） */
typedef struct {
    uint8_t zone;                       // START_ZONE_1 或 START_ZONE_2
    int32_t entry_node;                 // 启停区接入 3x3 通道网的出口节点 (N0 或 N2)
    float init_x, init_y, init_yaw;     // 静止发车中心坐标 (mm) 与初始朝向 (deg)
    float exit_x, exit_y, exit_yaw;     // 移出蓝块后的通道出口目标 (mm, deg)
    float park_x, park_y, park_yaw;     // 终局回库停稳目标 (mm, deg)
    bool need_park;                     // 是否需要执行终局直入回库动作
} Map_StartInfo;

/* 全场 8 段任务的规划结果汇总 */
typedef struct {
    int32_t edge_path[STAGE_NUM][MAP_MAX_PATH_LEN]; // 各阶段有向边序列（正=from->to，负=反向）
    int32_t len[STAGE_NUM];                         // 各阶段有效边条数
    bool ok[STAGE_NUM];                             // 各阶段是否规划成功
    int32_t dist_mm[STAGE_NUM];                     // 各阶段累计走行曼哈顿距离 (mm)
    int32_t turn_cnt[STAGE_NUM];                    // 各阶段累计有效转向次数
    float turn_deg[STAGE_NUM];                      // 各阶段累计有效转向角度 (deg)
    float total_cost[STAGE_NUM];                    // 各阶段总代价（距离 + 转向惩罚）
    uint8_t start_zone;                             // 生成本次规划结果时的启停区编号
} Map_PlanResult;

/* 全局启停区档案与 8 段规划结果（Keil Watch 直接查看） */
extern Map_StartInfo Map_Start;
extern Map_PlanResult Map_Plan;

/**
  * @brief  初始化 3x3 安全通道节点与 12 条道路边（清空封锁状态）
  * @param  无
  * @retval 无
  */
void Map_Init(void);

/**
  * @brief  选择 1 号或 2 号启停区并同步更新第 0/7 阶段起终点
  * @param  zone START_ZONE_1 或 START_ZONE_2
  * @retval true=设置成功；false=参数非法
  */
bool Map_SetStartZone(uint8_t zone);

/**
  * @brief  获取当前选中的启停区编号
  * @param  无
  * @retval START_ZONE_1 或 START_ZONE_2
  */
uint8_t Map_GetStartZone(void);

/**
  * @brief  世界坐标 (x, y) 转换为 5x5 蛇形栅格编号 (0~24)
  * @param  x           世界 X 坐标 (mm)
  * @param  y           世界 Y 坐标 (mm)
  * @param  cell_margin 方格边缘内缩防抖宽度 (mm)，传 0 表示不内缩
  * @retval 栅格编号 (0~24)；越界或落在内缩边缘带内返回 -1
  */
int32_t Map_XYToGrid(float x, float y, float cell_margin);

/**
  * @brief  查询指定 5x5 障碍格会封锁哪几条通道边
  * @param  grid_id   障碍格编号 (0~24)
  * @param  edges_out 输出被封锁边 ID（最多 2 条）
  * @retval 实际封锁边数量 (0~2)
  */
int32_t Map_GridToEdges(int32_t grid_id, int32_t edges_out[2]);

/**
  * @brief  查询指定任务阶段到达后的对接朝向
  * @param  stage   阶段编号 (Stage_Id)
  * @param  yaw_deg 输出对接朝向 (deg)
  * @retval true=该阶段有固定对接朝向；false=无或参数非法
  */
bool Map_GetDockYaw(int32_t stage, float *yaw_deg);

/**
  * @brief  传入雷达障碍格列表，重置地图并一次性规划全部 8 段最优路径
  * @param  obs_grids 障碍格编号数组（无障可传 NULL）
  * @param  obs_cnt   障碍格数量
  * @retval 无（结果直接写入全局 Map_Plan）
  */
void Map_PlanAll(const int32_t *obs_grids, int32_t obs_cnt);

/**
  * @brief  根据有向边编号查询起点与终点世界坐标
  * @param  signed_edge 有向边（正=from->to，负=to->from，非 0）
  * @param  sx/sy       输出起点坐标 (mm)
  * @param  tx/ty       输出终点坐标 (mm)
  * @retval true=查找成功；false=边号不存在或空指针
  */
bool Map_GetEdgePoints(int32_t signed_edge, float *sx, float *sy, float *tx, float *ty);

/**
  * @brief  仅查询有向边的终点世界坐标
  * @param  signed_edge 有向边编号（非 0）
  * @param  tx/ty       输出终点坐标 (mm)
  * @retval true=查找成功；false=失败
  */
bool Map_GetEdgeTarget(int32_t signed_edge, float *tx, float *ty);

#ifdef __cplusplus
}
#endif

#endif /* MAP_PLAN_H */
