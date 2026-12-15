#include "nav_path_plan.h"

#include <float.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "nav_config.h"

/*
 * ============================================================================
 * 3x3 通道拓扑与 5x5 蛇形障碍格对应关系图（俯视图，右上角原点，X+左，Y+下）
 * ============================================================================
 *
 * 1) 拓扑节点 (0..8) 与走廊边 (E1..E12)：
 *     [Y=340 ]   N7(2030,340) <--- E8 --- N4(原料,1200) <--- E3 --- N0(1区出口,300)
 *                   |                       |                        |
 *                  E11                     E6                       E1
 *                   v                       v                        v
 *     [Y=1200]   N6(暂存,2030) <-- E9 --- N5(中心,1200) <---- E4 --- N1(扫码,300)
 *                   |                       |                        |
 *                  E12                     E7                       E2
 *                   v                       v                        v
 *     [Y=2030]   N8(2030,2030) <-- E10 -- N3(加工,1200) <---- E5 --- N2(2区出口,300)
 *
 * 2) 5x5 蛇形方格编号 (480x480mm/格，grid 0..24) 与封锁走廊边：
 *     col=4       col=3       col=2       col=1       col=0 (最右 X=[0,480))
 *     24(-)       15(E8)      14(-)        5(E3)       4(-)    row=0 [Top Y=0..480)
 *     23(E11)     16(-)       13(E6)       6(-)        3(E1)   row=1
 *     22(-)       17(E9)      12(-)        7(E4)       2(E2)   row=2
 *     21(E12)     18(-)       11(E7)       8(-)        1(E2)   row=3
 *     20(E10/12)  19(E10)     10(-)        9(E5)       0(-)    row=4 [Bottom]
 * ============================================================================
 */

typedef enum {
    NODE_ZONE1_CORNER    = 0,
    NODE_QRCODE          = 1,
    NODE_ZONE2_CORNER    = 2,
    NODE_PROCESS_CORRIDOR = 3,
    NODE_RAW_CORRIDOR    = 4,
    NODE_FIELD_CENTER    = 5,
    NODE_STORAGE_CORRIDOR = 6,
    NODE_TOP_LEFT        = 7,
    NODE_BOTTOM_LEFT     = 8,
    NODE_COUNT           = 9
} nav_node_id_t;

typedef struct {
    int32_t id;
    int32_t x;
    int32_t y;
} nav_node_t;

typedef struct {
    int32_t id;
    int32_t from_node;
    int32_t to_node;
    int32_t cost;
    bool is_blocked;
} nav_edge_t;

#define NAV_PP_START_STATE   (2 * NAV_PP_MAX_EDGES)
#define NAV_PP_GOAL_STATE    (NAV_PP_START_STATE + 1)
#define NAV_PP_SEARCH_STATES (NAV_PP_GOAL_STATE + 1)
#define PP_GRID_COLS         5
#define PP_GRID_ROWS         5

typedef struct {
    float g;
    float f;
    float yaw;
    int32_t node;
    int32_t parent;
    bool closed;
} nav_search_state_t;

typedef struct {
    int32_t count;
    int32_t edges[2];
} pp_grid_edge_entry_t;

static const int32_t k_node_coords[NODE_COUNT][2] = {
    {NAV_NODE0_X_MM, NAV_NODE0_Y_MM}, /* N0: 1号区出口角点 */
    {NAV_NODE1_X_MM, NAV_NODE1_Y_MM}, /* N1: 二维码扫码区 */
    {NAV_NODE2_X_MM, NAV_NODE2_Y_MM}, /* N2: 2号区出口角点 */
    {NAV_NODE3_X_MM, NAV_NODE3_Y_MM}, /* N3: 粗加工区走廊点 */
    {NAV_NODE4_X_MM, NAV_NODE4_Y_MM}, /* N4: 原料区走廊点 */
    {NAV_NODE5_X_MM, NAV_NODE5_Y_MM}, /* N5: 场地中心交叉点 */
    {NAV_NODE6_X_MM, NAV_NODE6_Y_MM}, /* N6: 暂存区走廊点 */
    {NAV_NODE7_X_MM, NAV_NODE7_Y_MM}, /* N7: 左上安全通道角点 */
    {NAV_NODE8_X_MM, NAV_NODE8_Y_MM}  /* N8: 左下安全通道角点 */
};

static const int32_t k_edge_defs[12][3] = {
    { 1, NODE_ZONE1_CORNER,     NODE_QRCODE           },
    { 2, NODE_QRCODE,           NODE_ZONE2_CORNER     },
    { 3, NODE_ZONE1_CORNER,     NODE_RAW_CORRIDOR     },
    { 4, NODE_QRCODE,           NODE_FIELD_CENTER     },
    { 5, NODE_ZONE2_CORNER,     NODE_PROCESS_CORRIDOR },
    { 6, NODE_RAW_CORRIDOR,     NODE_FIELD_CENTER     },
    { 7, NODE_FIELD_CENTER,     NODE_PROCESS_CORRIDOR },
    { 8, NODE_RAW_CORRIDOR,     NODE_TOP_LEFT         },
    { 9, NODE_FIELD_CENTER,     NODE_STORAGE_CORRIDOR },
    {10, NODE_PROCESS_CORRIDOR, NODE_BOTTOM_LEFT      },
    {11, NODE_TOP_LEFT,         NODE_STORAGE_CORRIDOR },
    {12, NODE_STORAGE_CORRIDOR, NODE_BOTTOM_LEFT      }
};

/* 5x5 蛇形方格 (grid_id 0..24) -> 受阻走廊边静态查表 */
static const pp_grid_edge_entry_t k_grid_to_edge_table[NAV_GRID_COUNT] = {
    {0, { 0,  0}}, /* grid  0: 右下角 2号区近角 */
    {1, { 2,  0}}, /* grid  1: 边 2 */
    {1, { 2,  0}}, /* grid  2: 边 2 */
    {1, { 1,  0}}, /* grid  3: 边 1 */
    {0, { 0,  0}}, /* grid  4: 右上角 1号区 */
    {1, { 3,  0}}, /* grid  5: 边 3 */
    {0, { 0,  0}}, /* grid  6: 右上黄禁区 */
    {1, { 4,  0}}, /* grid  7: 边 4 */
    {0, { 0,  0}}, /* grid  8: 右下黄禁区 */
    {1, { 5,  0}}, /* grid  9: 边 5 */
    {0, { 0,  0}}, /* grid 10: 加工台区域 */
    {1, { 7,  0}}, /* grid 11: 边 7 */
    {0, { 0,  0}}, /* grid 12: 中心十字点 */
    {1, { 6,  0}}, /* grid 13: 边 6 */
    {0, { 0,  0}}, /* grid 14: 原料区附近 */
    {1, { 8,  0}}, /* grid 15: 边 8 */
    {0, { 0,  0}}, /* grid 16: 左上黄禁区 */
    {1, { 9,  0}}, /* grid 17: 边 9 */
    {0, { 0,  0}}, /* grid 18: 左下黄禁区 */
    {1, {10,  0}}, /* grid 19: 边 10 */
    {2, {12, 10}}, /* grid 20: 左下外拐角同封 12 与 10 */
    {1, {12,  0}}, /* grid 21: 边 12 */
    {0, { 0,  0}}, /* grid 22: 暂存区附近 */
    {1, {11,  0}}, /* grid 23: 边 11 */
    {0, { 0,  0}}  /* grid 24: 左上外角 */
};

static nav_node_t s_nodes[NAV_PP_MAX_NODES];
static nav_edge_t s_edges[NAV_PP_MAX_EDGES];
static int32_t s_num_edges = 0;
static nav_search_state_t s_search_states[NAV_PP_SEARCH_STATES];

/* 8 段固定任务首末拓扑节点表 */
static int32_t s_stages[NAV_PP_MAX_STAGES][2] = {
    {NODE_ZONE1_CORNER,     NODE_QRCODE          }, /* NAV_STAGE_TO_QRCODE */
    {NODE_QRCODE,           NODE_RAW_CORRIDOR    }, /* NAV_STAGE_TO_RAW_B1 */
    {NODE_RAW_CORRIDOR,     NODE_PROCESS_CORRIDOR}, /* NAV_STAGE_TO_PROCESS_B1 */
    {NODE_PROCESS_CORRIDOR, NODE_STORAGE_CORRIDOR}, /* NAV_STAGE_TO_STORAGE_B1 */
    {NODE_STORAGE_CORRIDOR, NODE_RAW_CORRIDOR    }, /* NAV_STAGE_TO_RAW_B2 */
    {NODE_RAW_CORRIDOR,     NODE_PROCESS_CORRIDOR}, /* NAV_STAGE_TO_PROCESS_B2 */
    {NODE_PROCESS_CORRIDOR, NODE_STORAGE_CORRIDOR}, /* NAV_STAGE_TO_STORAGE_B2 */
    {NODE_STORAGE_CORRIDOR, NODE_ZONE1_CORNER    }  /* NAV_STAGE_RETURN_HOME */
};

static const nav_start_profile_t s_start_profiles[2] = {
    {
        NAV_START_ZONE_1, NODE_ZONE1_CORNER,
        NAV_ZONE1_INIT_X_MM, NAV_ZONE1_INIT_Y_MM, (float)NAV_START_YAW_DEG,
        NAV_ZONE1_EXIT_X_MM, NAV_ZONE1_EXIT_Y_MM, (float)NAV_START_YAW_DEG,
        NAV_ZONE1_PARK_X_MM, NAV_ZONE1_PARK_Y_MM, NAV_ZONE1_PARK_YAW_DEG, true
    },
    {
        NAV_START_ZONE_2, NODE_ZONE2_CORNER,
        NAV_ZONE2_INIT_X_MM, NAV_ZONE2_INIT_Y_MM, (float)NAV_START_YAW_DEG,
        NAV_ZONE2_EXIT_X_MM, NAV_ZONE2_EXIT_Y_MM, (float)NAV_START_YAW_DEG,
        NAV_ZONE2_PARK_X_MM, NAV_ZONE2_PARK_Y_MM, NAV_ZONE2_PARK_YAW_DEG, true
    }
};

static uint8_t s_selected_zone = NAV_START_ZONE_1;

static float pp_edge_yaw(int32_t from_node, int32_t to_node)
{
    float dx = (float)(s_nodes[to_node].x - s_nodes[from_node].x);
    float dy = (float)(s_nodes[to_node].y - s_nodes[from_node].y);
    return nav_rad_to_deg(atan2f(-dx, dy));
}

static float pp_turn_angle(float from_yaw, float to_yaw)
{
    float angle = fabsf(nav_wrap_deg_180(to_yaw - from_yaw));
    return (angle > NAV_TURN_IGNORE_DEG) ? angle : 0.0f;
}

static float pp_turn_cost(float from_yaw, float to_yaw)
{
    float angle = pp_turn_angle(from_yaw, to_yaw);
    if (angle <= 0.0f) {
        return 0.0f;
    }
    return NAV_TURN_START_COST_MM + NAV_TURN_90_COST_MM * (angle / 90.0f);
}

static int32_t pp_abs_i32(int32_t v)
{
    return nav_abs_i32(v);
}

static int32_t pp_node_cost(int32_t from_node, int32_t to_node)
{
    return pp_abs_i32(s_nodes[to_node].x - s_nodes[from_node].x) +
           pp_abs_i32(s_nodes[to_node].y - s_nodes[from_node].y);
}

static void pp_refresh_edge_costs(void)
{
    for (int32_t i = 0; i < s_num_edges; ++i) {
        s_edges[i].cost = pp_node_cost(s_edges[i].from_node, s_edges[i].to_node);
    }
}

static void pp_init_graph(void)
{
    for (int32_t i = 0; i < NODE_COUNT; ++i) {
        s_nodes[i].id = i;
        s_nodes[i].x = k_node_coords[i][0];
        s_nodes[i].y = k_node_coords[i][1];
    }

    s_num_edges = 12;
    for (int32_t i = 0; i < s_num_edges; ++i) {
        s_edges[i].id = k_edge_defs[i][0];
        s_edges[i].from_node = k_edge_defs[i][1];
        s_edges[i].to_node = k_edge_defs[i][2];
        s_edges[i].is_blocked = false;
    }
    pp_refresh_edge_costs();
}

void nav_path_plan_init(void)
{
    pp_init_graph();
}

bool nav_path_plan_select_zone(uint8_t zone)
{
    if (zone != NAV_START_ZONE_1 && zone != NAV_START_ZONE_2) {
        return false;
    }
    s_selected_zone = zone;
    const nav_start_profile_t *profile = nav_path_plan_get_start_profile();
    s_stages[NAV_STAGE_TO_QRCODE][0] = profile->route_node;
    s_stages[NAV_STAGE_RETURN_HOME][1] = profile->route_node;
    return true;
}

uint8_t nav_path_plan_get_zone(void)
{
    return s_selected_zone;
}

const nav_start_profile_t *nav_path_plan_get_start_profile(void)
{
    return &s_start_profiles[s_selected_zone - 1];
}

int32_t nav_path_xy_to_grid_id(float x_mm, float y_mm, float cell_margin_mm)
{
    if (x_mm < 0.0f || x_mm >= NAV_FIELD_SIZE_MM ||
        y_mm < 0.0f || y_mm >= NAV_FIELD_SIZE_MM) {
        return -1;
    }

    int32_t col = (int32_t)(x_mm / NAV_GRID_CELL_SIZE_MM);
    int32_t row_from_top = (int32_t)(y_mm / NAV_GRID_CELL_SIZE_MM);
    if (col < 0 || col >= PP_GRID_COLS || row_from_top < 0 || row_from_top >= PP_GRID_ROWS) {
        return -1;
    }

    if (cell_margin_mm > 0.0f) {
        float local_x = x_mm - (float)col * NAV_GRID_CELL_SIZE_MM;
        float local_y = y_mm - (float)row_from_top * NAV_GRID_CELL_SIZE_MM;
        if (local_x < cell_margin_mm || local_x > (NAV_GRID_CELL_SIZE_MM - cell_margin_mm) ||
            local_y < cell_margin_mm || local_y > (NAV_GRID_CELL_SIZE_MM - cell_margin_mm)) {
            return -1;
        }
    }

    int32_t row_from_bottom = (PP_GRID_ROWS - 1) - row_from_top;
    bool is_even_col = ((col & 1) == 0);
    return col * PP_GRID_ROWS + (is_even_col ? row_from_bottom : row_from_top);
}

int32_t nav_path_grid_to_edges(int32_t grid_id, int32_t edges_out[2])
{
    if (edges_out == NULL || grid_id < 0 || grid_id >= NAV_GRID_COUNT) {
        return 0;
    }
    const pp_grid_edge_entry_t *entry = &k_grid_to_edge_table[grid_id];
    for (int32_t i = 0; i < entry->count; ++i) {
        edges_out[i] = entry->edges[i];
    }
    return entry->count;
}

bool nav_path_plan_stage_docking_yaw(int32_t stage, float *yaw_deg)
{
    if (yaw_deg == NULL) {
        return false;
    }

    switch ((nav_stage_id_t)stage) {
        case NAV_STAGE_TO_QRCODE:
            *yaw_deg = NAV_DOCK_YAW_QRCODE_DEG;
            return true;

        case NAV_STAGE_TO_RAW_B1:
        case NAV_STAGE_TO_RAW_B2:
            *yaw_deg = NAV_DOCK_YAW_RAW_DEG;
            return true;

        case NAV_STAGE_TO_PROCESS_B1:
        case NAV_STAGE_TO_PROCESS_B2:
            *yaw_deg = NAV_DOCK_YAW_PROCESS_DEG;
            return true;

        case NAV_STAGE_TO_STORAGE_B1:
        case NAV_STAGE_TO_STORAGE_B2:
            *yaw_deg = NAV_DOCK_YAW_STORAGE_DEG;
            return true;

        case NAV_STAGE_RETURN_HOME: {
            const nav_start_profile_t *prof = nav_path_plan_get_start_profile();
            if (!prof->final_parking_required) {
                return false;
            }
            *yaw_deg = prof->park_yaw_deg;
            return true;
        }

        default:
            return false;
    }
}

static void pp_update_edge_blocks(const int32_t *obstacle_edges, int32_t count)
{
    for (int32_t i = 0; i < s_num_edges; ++i) {
        s_edges[i].is_blocked = false;
    }
    for (int32_t i = 0; i < count; ++i) {
        for (int32_t j = 0; j < s_num_edges; ++j) {
            if (s_edges[j].id == obstacle_edges[i]) {
                s_edges[j].is_blocked = true;
                break;
            }
        }
    }
}

static void pp_relax_state(int32_t current, int32_t next, float cost, float heuristic)
{
    float tentative = s_search_states[current].g + cost;
    if (tentative < s_search_states[next].g) {
        s_search_states[next].g = tentative;
        s_search_states[next].f = tentative + heuristic;
        s_search_states[next].parent = current;
        s_search_states[next].closed = false;
    }
}

static void pp_prepare_search_states(int32_t start_node, int32_t end_node, float start_yaw)
{
    for (int32_t i = 0; i < NAV_PP_SEARCH_STATES; ++i) {
        s_search_states[i].g = FLT_MAX;
        s_search_states[i].f = FLT_MAX;
        s_search_states[i].parent = -1;
        s_search_states[i].closed = false;
    }

    for (int32_t i = 0; i < s_num_edges; ++i) {
        int32_t fwd_state = 2 * i;
        int32_t rev_state = 2 * i + 1;
        s_search_states[fwd_state].node = s_edges[i].to_node;
        s_search_states[fwd_state].yaw = pp_edge_yaw(s_edges[i].from_node, s_edges[i].to_node);
        s_search_states[rev_state].node = s_edges[i].from_node;
        s_search_states[rev_state].yaw = pp_edge_yaw(s_edges[i].to_node, s_edges[i].from_node);
    }

    s_search_states[NAV_PP_START_STATE].node = start_node;
    s_search_states[NAV_PP_START_STATE].yaw = start_yaw;
    s_search_states[NAV_PP_START_STATE].g = 0.0f;
    s_search_states[NAV_PP_START_STATE].f = (float)pp_node_cost(start_node, end_node);
}

static int32_t pp_find_best_open_state(void)
{
    int32_t best = -1;
    float min_f = FLT_MAX;

    for (int32_t i = 0; i < NAV_PP_SEARCH_STATES; ++i) {
        if (!s_search_states[i].closed && s_search_states[i].f < min_f) {
            best = i;
            min_f = s_search_states[i].f;
        }
    }
    return best;
}

static bool pp_reconstruct_stage_path(int32_t stage,
                                      float start_yaw,
                                      bool has_docking,
                                      float docking_yaw,
                                      nav_path_plan_result_t *result)
{
    int32_t count = 0;
    int32_t cursor = s_search_states[NAV_PP_GOAL_STATE].parent;

    while (cursor != NAV_PP_START_STATE) {
        if (cursor < 0 || count >= NAV_PP_MAX_PATH_LEN) {
            return false;
        }
        int32_t edge_index = cursor / 2;
        int32_t dir_sign = ((cursor % 2) == 0) ? 1 : -1;
        result->edge_path[stage][count++] = dir_sign * s_edges[edge_index].id;
        cursor = s_search_states[cursor].parent;
    }

    for (int32_t k = 0; k < count / 2; ++k) {
        int32_t tmp = result->edge_path[stage][k];
        result->edge_path[stage][k] = result->edge_path[stage][count - 1 - k];
        result->edge_path[stage][count - 1 - k] = tmp;
    }

    result->length[stage] = count;
    result->total_cost[stage] = s_search_states[NAV_PP_GOAL_STATE].g;

    float prev_yaw = start_yaw;
    for (int32_t k = 0; k <= count; ++k) {
        float step_yaw;
        if (k == count) {
            if (!has_docking) {
                break;
            }
            step_yaw = docking_yaw;
        } else {
            int32_t signed_edge = result->edge_path[stage][k];
            int32_t edge_idx = pp_abs_i32(signed_edge) - 1;
            int32_t state_idx = 2 * edge_idx + (signed_edge < 0 ? 1 : 0);
            step_yaw = s_search_states[state_idx].yaw;
            result->distance_mm[stage] += s_edges[edge_idx].cost;
        }

        float turn_deg = pp_turn_angle(prev_yaw, step_yaw);
        if (turn_deg > 0.0f) {
            result->turn_count[stage]++;
        }
        result->turn_degrees[stage] += turn_deg;
        prev_yaw = step_yaw;
    }
    return true;
}

static void pp_expand_neighbors(int32_t current, int32_t end_node)
{
    int32_t cur_node = s_search_states[current].node;
    float cur_yaw = s_search_states[current].yaw;

    for (int32_t i = 0; i < s_num_edges; ++i) {
        if (s_edges[i].is_blocked) {
            continue;
        }

        int32_t next;
        if (s_edges[i].from_node == cur_node) {
            next = 2 * i;
        } else if (s_edges[i].to_node == cur_node) {
            next = 2 * i + 1;
        } else {
            continue;
        }

        float step_cost = (float)s_edges[i].cost + pp_turn_cost(cur_yaw, s_search_states[next].yaw);
        float heuristic = (float)pp_node_cost(s_search_states[next].node, end_node);
        pp_relax_state(current, next, step_cost, heuristic);
    }
}

static bool pp_a_star(int32_t stage, nav_path_plan_result_t *result)
{
    int32_t start_node = s_stages[stage][0];
    int32_t end_node = s_stages[stage][1];
    float start_yaw = nav_path_plan_get_start_profile()->exit_yaw_deg;
    if (stage > 0) {
        (void)nav_path_plan_stage_docking_yaw(stage - 1, &start_yaw);
    }

    float docking_yaw = 0.0f;
    bool has_docking = nav_path_plan_stage_docking_yaw(stage, &docking_yaw);

    pp_prepare_search_states(start_node, end_node, start_yaw);

    for (;;) {
        int32_t current = pp_find_best_open_state();
        if (current < 0) {
            return false;
        }
        if (current == NAV_PP_GOAL_STATE) {
            return pp_reconstruct_stage_path(stage, start_yaw, has_docking, docking_yaw, result);
        }

        s_search_states[current].closed = true;
        if (s_search_states[current].node == end_node) {
            float dock_turn = has_docking ? pp_turn_cost(s_search_states[current].yaw, docking_yaw) : 0.0f;
            pp_relax_state(current, NAV_PP_GOAL_STATE, dock_turn, 0.0f);
            continue;
        }
        pp_expand_neighbors(current, end_node);
    }
}

static int32_t pp_collect_blocked_edges(const int32_t *grid_ids,
                                        int32_t grid_count,
                                        int32_t out_edges[NAV_PP_MAX_OBSTACLE_EDGES])
{
    int32_t num_edges = 0;

    for (int32_t i = 0; i < grid_count; ++i) {
        int32_t mapped[2];
        int32_t n = nav_path_grid_to_edges(grid_ids[i], mapped);
        for (int32_t k = 0; k < n; ++k) {
            bool dup = false;
            for (int32_t m = 0; m < num_edges; ++m) {
                if (out_edges[m] == mapped[k]) {
                    dup = true;
                    break;
                }
            }
            if (!dup && num_edges < NAV_PP_MAX_OBSTACLE_EDGES) {
                out_edges[num_edges++] = mapped[k];
            }
        }
    }
    return num_edges;
}

static void pp_plan_single_stage(int32_t stage,
                                 const nav_start_profile_t *profile,
                                 nav_path_plan_result_t *result)
{
    int32_t route_node = profile->route_node;
    int32_t saved_x = s_nodes[route_node].x;
    int32_t saved_y = s_nodes[route_node].y;
    int32_t exit_dist = 0;

    if (stage == NAV_STAGE_TO_QRCODE) {
        exit_dist = (int32_t)(fabsf(profile->exit_x_mm - profile->initial_x_mm) +
                              fabsf(profile->exit_y_mm - profile->initial_y_mm));
        s_nodes[route_node].x = (int32_t)profile->exit_x_mm;
        s_nodes[route_node].y = (int32_t)profile->exit_y_mm;
        pp_refresh_edge_costs();
    }

    result->ok[stage] = pp_a_star(stage, result);

    if (stage == NAV_STAGE_TO_QRCODE) {
        if (result->ok[stage]) {
            result->distance_mm[stage] += exit_dist;
            result->total_cost[stage] += (float)exit_dist;
        }
        s_nodes[route_node].x = saved_x;
        s_nodes[route_node].y = saved_y;
        pp_refresh_edge_costs();
    }

    if (stage == NAV_STAGE_RETURN_HOME && result->ok[stage] && profile->final_parking_required) {
        int32_t park_dist = (int32_t)(fabsf(profile->park_x_mm - (float)saved_x) +
                                      fabsf(profile->park_y_mm - (float)saved_y));
        result->distance_mm[stage] += park_dist;
        result->total_cost[stage] += (float)park_dist;
    }

    if (!result->ok[stage]) {
        result->length[stage] = 0;
    }
}

void nav_path_plan_run(const int32_t *grid_ids,
                       int32_t grid_count,
                       nav_path_plan_result_t *result)
{
    if (result == NULL) {
        return;
    }

    memset(result, 0, sizeof(*result));
    const nav_start_profile_t *profile = nav_path_plan_get_start_profile();
    result->start_zone = profile->zone;

    if (grid_ids == NULL || grid_count < 0) {
        grid_count = 0;
    }

    pp_init_graph();

    int32_t obstacle_edges[NAV_PP_MAX_OBSTACLE_EDGES];
    int32_t num_obstacle_edges = pp_collect_blocked_edges(grid_ids, grid_count, obstacle_edges);
    pp_update_edge_blocks(obstacle_edges, num_obstacle_edges);

    for (int32_t stage = 0; stage < NAV_PP_MAX_STAGES; ++stage) {
        pp_plan_single_stage(stage, profile, result);
    }
}

bool nav_path_plan_edge_points(int32_t signed_edge,
                               float *start_x_mm,
                               float *start_y_mm,
                               float *target_x_mm,
                               float *target_y_mm)
{
    if (signed_edge == 0 || start_x_mm == NULL || start_y_mm == NULL ||
        target_x_mm == NULL || target_y_mm == NULL) {
        return false;
    }

    if (s_num_edges == 0) {
        pp_init_graph();
    }

    int32_t edge_id = pp_abs_i32(signed_edge);
    for (int32_t i = 0; i < s_num_edges; ++i) {
        if (s_edges[i].id != edge_id) {
            continue;
        }
        int32_t start_node = (signed_edge > 0) ? s_edges[i].from_node : s_edges[i].to_node;
        int32_t target_node = (signed_edge > 0) ? s_edges[i].to_node : s_edges[i].from_node;
        *start_x_mm = (float)s_nodes[start_node].x;
        *start_y_mm = (float)s_nodes[start_node].y;
        *target_x_mm = (float)s_nodes[target_node].x;
        *target_y_mm = (float)s_nodes[target_node].y;
        return true;
    }
    return false;
}

bool nav_path_plan_edge_target(int32_t signed_edge,
                               float *target_x_mm,
                               float *target_y_mm)
{
    float sx;
    float sy;
    return nav_path_plan_edge_points(signed_edge, &sx, &sy, target_x_mm, target_y_mm);
}
