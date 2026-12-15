#include "nav_path_plan.h"

#include <float.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "nav_config.h"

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
    uint8_t is_blocked;
} nav_edge_t;

#define NAV_PP_START_STATE   (2U * NAV_PP_MAX_EDGES)
#define NAV_PP_GOAL_STATE    (NAV_PP_START_STATE + 1U)
#define NAV_PP_SEARCH_STATES (NAV_PP_GOAL_STATE + 1U)

typedef struct {
    float g;
    float f;
    float yaw;
    int32_t node;
    int32_t parent;
    uint8_t closed;
} nav_search_state_t;

static nav_node_t s_nodes[NAV_PP_MAX_NODES];
static nav_edge_t s_edges[NAV_PP_MAX_EDGES];
static int32_t s_num_edges = 0;
static nav_search_state_t s_search_states[NAV_PP_SEARCH_STATES];

/* 8段固定任务：[启停区接入节点->扫码->原料1->加工1->暂存1->原料2->加工2->暂存2->回库接入节点] */
static int32_t s_stages[NAV_PP_MAX_STAGES][2] = {
    {0, 1},
    {1, 4},
    {4, 3},
    {3, 6},
    {6, 4},
    {4, 3},
    {3, 6},
    {6, 0}
};

static const nav_start_profile_t s_start_profiles[2] = {
    {
        NAV_START_ZONE_1, 0,
        NAV_ZONE1_INIT_X_MM, NAV_ZONE1_INIT_Y_MM, (float)NAV_START_YAW_DEG,
        NAV_ZONE1_EXIT_X_MM, NAV_ZONE1_EXIT_Y_MM, (float)NAV_START_YAW_DEG,
        NAV_ZONE1_PARK_X_MM, NAV_ZONE1_PARK_Y_MM, NAV_ZONE1_PARK_YAW_DEG, 1U
    },
    {
        NAV_START_ZONE_2, 2,
        NAV_ZONE2_INIT_X_MM, NAV_ZONE2_INIT_Y_MM, (float)NAV_START_YAW_DEG,
        NAV_ZONE2_EXIT_X_MM, NAV_ZONE2_EXIT_Y_MM, (float)NAV_START_YAW_DEG,
        NAV_ZONE2_PARK_X_MM, NAV_ZONE2_PARK_Y_MM, NAV_ZONE2_PARK_YAW_DEG, 1U
    }
};

static uint8_t s_selected_zone = NAV_START_ZONE_1;

static float pp_edge_yaw(int32_t from_node, int32_t to_node)
{
    float dx = (float)(s_nodes[to_node].x - s_nodes[from_node].x);
    float dy = (float)(s_nodes[to_node].y - s_nodes[from_node].y);
    return atan2f(-dx, dy) * (180.0f / NAV_PI_F);
}

static float pp_turn_angle(float from_yaw, float to_yaw)
{
    float angle = fabsf(to_yaw - from_yaw);
    while (angle > 180.0f) {
        angle = fabsf(angle - 360.0f);
    }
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
    return (v < 0) ? -v : v;
}

static int32_t pp_node_cost(int32_t from_node, int32_t to_node)
{
    return pp_abs_i32(s_nodes[to_node].x - s_nodes[from_node].x) +
           pp_abs_i32(s_nodes[to_node].y - s_nodes[from_node].y);
}

static void pp_init_graph(void)
{
    s_nodes[0].id = 0; s_nodes[0].x = NAV_NODE0_X_MM; s_nodes[0].y = NAV_NODE0_Y_MM;
    s_nodes[1].id = 1; s_nodes[1].x = NAV_NODE1_X_MM; s_nodes[1].y = NAV_NODE1_Y_MM;
    s_nodes[2].id = 2; s_nodes[2].x = NAV_NODE2_X_MM; s_nodes[2].y = NAV_NODE2_Y_MM;
    s_nodes[3].id = 3; s_nodes[3].x = NAV_NODE3_X_MM; s_nodes[3].y = NAV_NODE3_Y_MM;
    s_nodes[4].id = 4; s_nodes[4].x = NAV_NODE4_X_MM; s_nodes[4].y = NAV_NODE4_Y_MM;
    s_nodes[5].id = 5; s_nodes[5].x = NAV_NODE5_X_MM; s_nodes[5].y = NAV_NODE5_Y_MM;
    s_nodes[6].id = 6; s_nodes[6].x = NAV_NODE6_X_MM; s_nodes[6].y = NAV_NODE6_Y_MM;
    s_nodes[7].id = 7; s_nodes[7].x = NAV_NODE7_X_MM; s_nodes[7].y = NAV_NODE7_Y_MM;
    s_nodes[8].id = 8; s_nodes[8].x = NAV_NODE8_X_MM; s_nodes[8].y = NAV_NODE8_Y_MM;

    s_edges[0].id  = 1;  s_edges[0].from_node  = 0; s_edges[0].to_node  = 1;
    s_edges[1].id  = 2;  s_edges[1].from_node  = 1; s_edges[1].to_node  = 2;
    s_edges[2].id  = 3;  s_edges[2].from_node  = 0; s_edges[2].to_node  = 4;
    s_edges[3].id  = 4;  s_edges[3].from_node  = 1; s_edges[3].to_node  = 5;
    s_edges[4].id  = 5;  s_edges[4].from_node  = 2; s_edges[4].to_node  = 3;
    s_edges[5].id  = 6;  s_edges[5].from_node  = 4; s_edges[5].to_node  = 5;
    s_edges[6].id  = 7;  s_edges[6].from_node  = 5; s_edges[6].to_node  = 3;
    s_edges[7].id  = 8;  s_edges[7].from_node  = 4; s_edges[7].to_node  = 7;
    s_edges[8].id  = 9;  s_edges[8].from_node  = 5; s_edges[8].to_node  = 6;
    s_edges[9].id  = 10; s_edges[9].from_node  = 3; s_edges[9].to_node  = 8;
    s_edges[10].id = 11; s_edges[10].from_node = 7; s_edges[10].to_node = 6;
    s_edges[11].id = 12; s_edges[11].from_node = 6; s_edges[11].to_node = 8;
    s_num_edges = 12;

    {
        int32_t i;
        for (i = 0; i < s_num_edges; ++i) {
            s_edges[i].cost = pp_node_cost(s_edges[i].from_node, s_edges[i].to_node);
            s_edges[i].is_blocked = 0U;
        }
    }
}

void nav_path_plan_init(void)
{
    pp_init_graph();
}

uint8_t nav_path_plan_select_zone(uint8_t zone)
{
    const nav_start_profile_t *profile;
    if (zone != NAV_START_ZONE_1 && zone != NAV_START_ZONE_2) {
        return 0U;
    }
    s_selected_zone = zone;
    profile = nav_path_plan_get_start_profile();
    s_stages[0][0] = profile->route_node;
    s_stages[NAV_PP_MAX_STAGES - 1U][1] = profile->route_node;
    return 1U;
}

uint8_t nav_path_plan_get_zone(void)
{
    return s_selected_zone;
}

const nav_start_profile_t *nav_path_plan_get_start_profile(void)
{
    return &s_start_profiles[s_selected_zone - 1U];
}

int32_t nav_path_xy_to_grid_id(float x_mm, float y_mm, float cell_margin_mm)
{
    int32_t col;
    int32_t row_from_top;
    int32_t row_from_bottom;
    float local_x;
    float local_y;

    if (x_mm < 0.0f || x_mm >= NAV_FIELD_SIZE_MM ||
        y_mm < 0.0f || y_mm >= NAV_FIELD_SIZE_MM) {
        return -1;
    }

    col = (int32_t)(x_mm / NAV_GRID_CELL_SIZE_MM);
    row_from_top = (int32_t)(y_mm / NAV_GRID_CELL_SIZE_MM);
    if (col < 0 || col > 4 || row_from_top < 0 || row_from_top > 4) {
        return -1;
    }

    if (cell_margin_mm > 0.0f) {
        local_x = x_mm - (float)col * NAV_GRID_CELL_SIZE_MM;
        local_y = y_mm - (float)row_from_top * NAV_GRID_CELL_SIZE_MM;
        if (local_x < cell_margin_mm ||
            local_x > (NAV_GRID_CELL_SIZE_MM - cell_margin_mm) ||
            local_y < cell_margin_mm ||
            local_y > (NAV_GRID_CELL_SIZE_MM - cell_margin_mm)) {
            return -1;
        }
    }

    row_from_bottom = 4 - row_from_top;
    if ((col & 1) == 0) {
        return col * 5 + row_from_bottom;
    }
    return col * 5 + row_from_top;
}

int32_t nav_path_grid_to_edges(int32_t grid_id, int32_t edges_out[2])
{
    if (edges_out == NULL) {
        return 0;
    }
    switch (grid_id) {
        case 1:
        case 2:
            edges_out[0] = 2;
            return 1;
        case 3:
            edges_out[0] = 1;
            return 1;
        case 5:
            edges_out[0] = 3;
            return 1;
        case 7:
            edges_out[0] = 4;
            return 1;
        case 9:
            edges_out[0] = 5;
            return 1;
        case 11:
            edges_out[0] = 7;
            return 1;
        case 13:
            edges_out[0] = 6;
            return 1;
        case 15:
            edges_out[0] = 8;
            return 1;
        case 17:
            edges_out[0] = 9;
            return 1;
        case 19:
            edges_out[0] = 10;
            return 1;
        case 20:
            edges_out[0] = 12;
            edges_out[1] = 10;
            return 2;
        case 21:
            edges_out[0] = 12;
            return 1;
        case 23:
            edges_out[0] = 11;
            return 1;
        case 24:
            edges_out[0] = 11;
            edges_out[1] = 8;
            return 2;
        default:
            return 0;
    }
}

uint8_t nav_path_plan_stage_docking_yaw(int32_t stage, float *yaw_deg)
{
    if (yaw_deg == NULL) {
        return 0U;
    }
    switch (stage) {
        case 0:
            *yaw_deg = NAV_DOCK_YAW_QRCODE_DEG;
            return 1U;
        case 1:
        case 4:
            *yaw_deg = NAV_DOCK_YAW_RAW_DEG;
            return 1U;
        case 2:
        case 5:
            *yaw_deg = NAV_DOCK_YAW_PROCESS_DEG;
            return 1U;
        case 3:
        case 6:
            *yaw_deg = NAV_DOCK_YAW_STORAGE_DEG;
            return 1U;
        case 7:
            if (nav_path_plan_get_start_profile()->final_parking_required != 0U) {
                *yaw_deg = nav_path_plan_get_start_profile()->park_yaw_deg;
                return 1U;
            }
            return 0U;
        default:
            return 0U;
    }
}

static void pp_update_edge_blocks(const int32_t *obstacle_edges, int32_t count)
{
    int32_t i;
    int32_t j;
    for (i = 0; i < s_num_edges; ++i) {
        s_edges[i].is_blocked = 0U;
    }
    for (i = 0; i < count; ++i) {
        for (j = 0; j < s_num_edges; ++j) {
            if (s_edges[j].id == obstacle_edges[i]) {
                s_edges[j].is_blocked = 1U;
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
        s_search_states[next].closed = 0U;
    }
}

static uint8_t pp_a_star(int32_t stage, nav_path_plan_result_t *result)
{
    int32_t start_node = s_stages[stage][0];
    int32_t end_node = s_stages[stage][1];
    float start_yaw = nav_path_plan_get_start_profile()->exit_yaw_deg;
    float docking_yaw = 0.0f;
    uint8_t has_docking = nav_path_plan_stage_docking_yaw(stage, &docking_yaw);
    uint32_t i;

    if (stage > 0) {
        (void)nav_path_plan_stage_docking_yaw(stage - 1, &start_yaw);
    }

    for (i = 0U; i < NAV_PP_SEARCH_STATES; ++i) {
        s_search_states[i].g = FLT_MAX;
        s_search_states[i].f = FLT_MAX;
        s_search_states[i].parent = -1;
        s_search_states[i].closed = 0U;
    }

    for (i = 0U; i < (uint32_t)s_num_edges; ++i) {
        s_search_states[2U * i].node = s_edges[i].to_node;
        s_search_states[2U * i].yaw = pp_edge_yaw(s_edges[i].from_node, s_edges[i].to_node);
        s_search_states[2U * i + 1U].node = s_edges[i].from_node;
        s_search_states[2U * i + 1U].yaw = pp_edge_yaw(s_edges[i].to_node, s_edges[i].from_node);
    }

    s_search_states[NAV_PP_START_STATE].node = start_node;
    s_search_states[NAV_PP_START_STATE].yaw = start_yaw;
    s_search_states[NAV_PP_START_STATE].g = 0.0f;
    s_search_states[NAV_PP_START_STATE].f = (float)pp_node_cost(start_node, end_node);

    for (;;) {
        int32_t current = -1;
        float min_f = FLT_MAX;

        for (i = 0U; i < NAV_PP_SEARCH_STATES; ++i) {
            if (s_search_states[i].closed == 0U && s_search_states[i].f < min_f) {
                current = (int32_t)i;
                min_f = s_search_states[i].f;
            }
        }
        if (current < 0) {
            return 0U;
        }

        if ((uint32_t)current == NAV_PP_GOAL_STATE) {
            int32_t count = 0;
            float previous_yaw = start_yaw;
            int32_t k;

            current = s_search_states[current].parent;
            while ((uint32_t)current != NAV_PP_START_STATE) {
                int32_t edge_index = current / 2;
                if (current < 0 || (uint32_t)count >= NAV_PP_MAX_PATH_LEN) {
                    return 0U;
                }
                result->edge_path[stage][count++] =
                    ((current % 2) == 0 ? 1 : -1) * s_edges[edge_index].id;
                current = s_search_states[current].parent;
            }

            for (k = 0; k < count / 2; ++k) {
                int32_t tmp = result->edge_path[stage][k];
                result->edge_path[stage][k] = result->edge_path[stage][count - 1 - k];
                result->edge_path[stage][count - 1 - k] = tmp;
            }

            result->length[stage] = count;
            result->total_cost[stage] = s_search_states[NAV_PP_GOAL_STATE].g;
            for (k = 0; k <= count; ++k) {
                float angle;
                float yaw;
                if (k == count) {
                    if (has_docking == 0U) {
                        break;
                    }
                    yaw = docking_yaw;
                } else {
                    int32_t signed_edge = result->edge_path[stage][k];
                    int32_t index = pp_abs_i32(signed_edge) - 1;
                    yaw = s_search_states[2 * index + (signed_edge < 0 ? 1 : 0)].yaw;
                    result->distance_mm[stage] += s_edges[index].cost;
                }
                angle = pp_turn_angle(previous_yaw, yaw);
                if (angle > 0.0f) {
                    result->turn_count[stage]++;
                }
                result->turn_degrees[stage] += angle;
                previous_yaw = yaw;
            }
            return 1U;
        }

        s_search_states[current].closed = 1U;
        if (s_search_states[current].node == end_node) {
            pp_relax_state(current,
                           (int32_t)NAV_PP_GOAL_STATE,
                           (has_docking != 0U)
                               ? pp_turn_cost(s_search_states[current].yaw, docking_yaw)
                               : 0.0f,
                           0.0f);
            continue;
        }

        for (i = 0U; i < (uint32_t)s_num_edges; ++i) {
            int32_t next;
            if (s_edges[i].is_blocked != 0U) {
                continue;
            }
            if (s_edges[i].from_node == s_search_states[current].node) {
                next = (int32_t)(2U * i);
            } else if (s_edges[i].to_node == s_search_states[current].node) {
                next = (int32_t)(2U * i + 1U);
            } else {
                continue;
            }
            pp_relax_state(current,
                           next,
                           (float)s_edges[i].cost +
                               pp_turn_cost(s_search_states[current].yaw,
                                            s_search_states[next].yaw),
                           (float)pp_node_cost(s_search_states[next].node, end_node));
        }
    }
}

void nav_path_plan_run(const int32_t *grid_ids,
                       int32_t grid_count,
                       nav_path_plan_result_t *result)
{
    int32_t obstacle_edges[NAV_PP_MAX_OBSTACLE_EDGES];
    int32_t num_obstacle_edges = 0;
    int32_t i;
    const nav_start_profile_t *profile = nav_path_plan_get_start_profile();

    if (result == NULL) {
        return;
    }

    memset(result, 0, sizeof(*result));
    result->start_zone = profile->zone;
    if (grid_ids == NULL || grid_count < 0) {
        grid_count = 0;
    }

    pp_init_graph();

    for (i = 0; i < grid_count; ++i) {
        int32_t mapped[2];
        int32_t n = nav_path_grid_to_edges(grid_ids[i], mapped);
        int32_t k;
        for (k = 0; k < n; ++k) {
            uint8_t dup = 0U;
            int32_t m;
            for (m = 0; m < num_obstacle_edges; ++m) {
                if (obstacle_edges[m] == mapped[k]) {
                    dup = 1U;
                    break;
                }
            }
            if (dup == 0U && (uint32_t)num_obstacle_edges < NAV_PP_MAX_OBSTACLE_EDGES) {
                obstacle_edges[num_obstacle_edges++] = mapped[k];
            }
        }
    }

    pp_update_edge_blocks(obstacle_edges, num_obstacle_edges);

    for (i = 0; i < (int32_t)NAV_PP_MAX_STAGES; ++i) {
        int32_t route_node = profile->route_node;
        int32_t saved_x = s_nodes[route_node].x;
        int32_t saved_y = s_nodes[route_node].y;
        int32_t exit_dist = 0;
        int32_t e_idx;

        if (i == 0) {
            exit_dist = (int32_t)(fabsf(profile->exit_x_mm - profile->initial_x_mm) +
                                  fabsf(profile->exit_y_mm - profile->initial_y_mm));
            s_nodes[route_node].x = (int32_t)profile->exit_x_mm;
            s_nodes[route_node].y = (int32_t)profile->exit_y_mm;
            for (e_idx = 0; e_idx < s_num_edges; ++e_idx) {
                s_edges[e_idx].cost =
                    pp_node_cost(s_edges[e_idx].from_node, s_edges[e_idx].to_node);
            }
        }

        result->ok[i] = pp_a_star(i, result);

        if (i == 0) {
            if (result->ok[i] != 0U) {
                result->distance_mm[i] += exit_dist;
                result->total_cost[i] += (float)exit_dist;
            }
            s_nodes[route_node].x = saved_x;
            s_nodes[route_node].y = saved_y;
            for (e_idx = 0; e_idx < s_num_edges; ++e_idx) {
                s_edges[e_idx].cost =
                    pp_node_cost(s_edges[e_idx].from_node, s_edges[e_idx].to_node);
            }
        }

        if (i == (int32_t)(NAV_PP_MAX_STAGES - 1U) &&
            result->ok[i] != 0U &&
            profile->final_parking_required != 0U) {
            int32_t park_dist = (int32_t)(fabsf(profile->park_x_mm - (float)saved_x) +
                                          fabsf(profile->park_y_mm - (float)saved_y));
            result->distance_mm[i] += park_dist;
            result->total_cost[i] += (float)park_dist;
        }

        if (result->ok[i] == 0U) {
            result->length[i] = 0;
        }
    }
}

uint8_t nav_path_plan_edge_points(int32_t signed_edge,
                                  float *start_x_mm,
                                  float *start_y_mm,
                                  float *target_x_mm,
                                  float *target_y_mm)
{
    int32_t edge_id;
    int32_t i;

    if (signed_edge == 0 || start_x_mm == NULL || start_y_mm == NULL ||
        target_x_mm == NULL || target_y_mm == NULL) {
        return 0U;
    }

    if (s_num_edges == 0) {
        pp_init_graph();
    }

    edge_id = pp_abs_i32(signed_edge);
    for (i = 0; i < s_num_edges; ++i) {
        if (s_edges[i].id == edge_id) {
            int32_t start_node = (signed_edge > 0) ? s_edges[i].from_node : s_edges[i].to_node;
            int32_t target_node = (signed_edge > 0) ? s_edges[i].to_node : s_edges[i].from_node;
            *start_x_mm = (float)s_nodes[start_node].x;
            *start_y_mm = (float)s_nodes[start_node].y;
            *target_x_mm = (float)s_nodes[target_node].x;
            *target_y_mm = (float)s_nodes[target_node].y;
            return 1U;
        }
    }
    return 0U;
}

uint8_t nav_path_plan_edge_target(int32_t signed_edge,
                                  float *target_x_mm,
                                  float *target_y_mm)
{
    float sx;
    float sy;
    return nav_path_plan_edge_points(signed_edge, &sx, &sy, target_x_mm, target_y_mm);
}
