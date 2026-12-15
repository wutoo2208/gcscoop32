/* Host-only exhaustive test for Nav2027/nav_path_plan.c (never add to Keil). */
#include <assert.h>
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../Nav2027/nav_path_plan.c"

static float oracle_best_cost;
static int32_t oracle_goal;
static uint8_t oracle_has_dock;
static float oracle_dock_yaw;

static void oracle_enum(int32_t node,
                        uint32_t visited_mask,
                        float prev_yaw,
                        float cost)
{
    int32_t i;
    if (node == oracle_goal) {
        if (oracle_has_dock != 0U) {
            cost += pp_turn_cost(prev_yaw, oracle_dock_yaw);
        }
        if (cost < oracle_best_cost) {
            oracle_best_cost = cost;
        }
        return;
    }

    for (i = 0; i < s_num_edges; ++i) {
        int32_t next;
        float next_yaw;
        if (s_edges[i].is_blocked != 0U) {
            continue;
        }
        if (s_edges[i].from_node == node) {
            next = s_edges[i].to_node;
        } else if (s_edges[i].to_node == node) {
            next = s_edges[i].from_node;
        } else {
            continue;
        }
        if ((visited_mask & (1U << (uint32_t)next)) != 0U) {
            continue;
        }
        next_yaw = pp_edge_yaw(node, next);
        oracle_enum(next,
                    visited_mask | (1U << (uint32_t)next),
                    next_yaw,
                    cost + (float)s_edges[i].cost + pp_turn_cost(prev_yaw, next_yaw));
    }
}

static void check_grid_mapping(void)
{
    /* 按蛇形映射验证所有 25 格中心点反查 grid_id */
    static const int32_t expected[5][5] = {
        /* row=0 (top Y=240): col 0..4 (right to left) */
        {4, 5, 14, 15, 24},
        /* row=1 (Y=720) */
        {3, 6, 13, 16, 23},
        /* row=2 (Y=1200) */
        {2, 7, 12, 17, 22},
        /* row=3 (Y=1680) */
        {1, 8, 11, 18, 21},
        /* row=4 (bottom Y=2160) */
        {0, 9, 10, 19, 20}
    };
    int32_t r;
    int32_t c;

    for (r = 0; r < 5; ++r) {
        for (c = 0; c < 5; ++c) {
            float cx = (float)c * 480.0f + 240.0f;
            float cy = (float)r * 480.0f + 240.0f;
            assert(nav_path_xy_to_grid_id(cx, cy, 55.0f) == expected[r][c]);
            /* 靠近单元格边界应被 margin 过滤为 -1 */
            assert(nav_path_xy_to_grid_id((float)c * 480.0f + 10.0f, cy, 55.0f) == -1);
        }
    }
    assert(nav_path_xy_to_grid_id(-1.0f, 100.0f, 0.0f) == -1);
    assert(nav_path_xy_to_grid_id(2400.0f, 100.0f, 0.0f) == -1);
    assert(nav_path_xy_to_grid_id(100.0f, 2400.0f, 0.0f) == -1);
}

static void check_all_4096_masks(void)
{
    /* 每个格子精确封锁 edge 1..12 中的某一条边 */
    static const int32_t one_grid_per_edge[12] = {3, 1, 5, 7, 9, 13, 11, 15, 17, 19, 23, 21};
    nav_path_plan_result_t plan;
    int32_t grids[12];
    uint8_t zone;
    uint32_t mask;
    uint32_t total_plans = 0U;

    for (zone = NAV_START_ZONE_1; zone <= NAV_START_ZONE_2; ++zone) {
        const nav_start_profile_t *prof;
        assert(nav_path_plan_select_zone(zone) == 1U);
        assert(nav_path_plan_get_zone() == zone);
        prof = nav_path_plan_get_start_profile();

        for (mask = 0U; mask < (1U << 12); ++mask) {
            int32_t g_cnt = 0;
            uint32_t i;
            int32_t stage;

            for (i = 0U; i < 12U; ++i) {
                if ((mask & (1U << i)) != 0U) {
                    grids[g_cnt++] = one_grid_per_edge[i];
                }
            }
            nav_path_plan_run(grids, g_cnt, &plan);
            assert(plan.start_zone == zone);
            total_plans++;

            for (stage = 0; stage < (int32_t)NAV_PP_MAX_STAGES; ++stage) {
                float start_yaw = prof->exit_yaw_deg;
                int32_t prefix_dist = 0;
                int32_t cur_node = s_stages[stage][0];
                int32_t e_idx;
                int32_t k;

                if (stage > 0) {
                    assert(nav_path_plan_stage_docking_yaw(stage - 1, &start_yaw) == 1U);
                }
                if (stage == 0) {
                    prefix_dist = (int32_t)(fabsf(prof->exit_x_mm - prof->initial_x_mm) +
                                            fabsf(prof->exit_y_mm - prof->initial_y_mm));
                }

                /* 设置图状态与 oracle 一致 */
                oracle_best_cost = FLT_MAX;
                oracle_goal = s_stages[stage][1];
                oracle_has_dock = nav_path_plan_stage_docking_yaw(stage, &oracle_dock_yaw);
                oracle_enum(cur_node, 1U << (uint32_t)cur_node, start_yaw, (float)prefix_dist);

                if (oracle_best_cost >= FLT_MAX * 0.5f) {
                    assert(plan.ok[stage] == 0U);
                    assert(plan.length[stage] == 0);
                    continue;
                }

                if (stage == (int32_t)(NAV_PP_MAX_STAGES - 1U) && prof->final_parking_required != 0U) {
                    oracle_best_cost += fabsf(prof->park_x_mm - (float)s_nodes[prof->route_node].x) +
                                        fabsf(prof->park_y_mm - (float)s_nodes[prof->route_node].y);
                }

                assert(plan.ok[stage] == 1U);
                assert(fabsf(plan.total_cost[stage] - oracle_best_cost) < 0.05f);

                /* 验证每一段边连续性、坐标一致性和无阻塞 */
                {
                    float prev_y = start_yaw;
                    int32_t acc_dist = prefix_dist;
                    int32_t acc_turns = 0;
                    for (k = 0; k < plan.length[stage]; ++k) {
                        int32_t se = plan.edge_path[stage][k];
                        int32_t ei = pp_abs_i32(se) - 1;
                        int32_t fn;
                        int32_t tn;
                        float sx, sy, tx, ty, ey;
                        assert(ei >= 0 && ei < s_num_edges);
                        assert(s_edges[ei].is_blocked == 0U);
                        fn = (se > 0) ? s_edges[ei].from_node : s_edges[ei].to_node;
                        tn = (se > 0) ? s_edges[ei].to_node : s_edges[ei].from_node;
                        assert(fn == cur_node);
                        assert(nav_path_plan_edge_points(se, &sx, &sy, &tx, &ty) == 1U);
                        assert((int32_t)sx == s_nodes[fn].x && (int32_t)sy == s_nodes[fn].y);
                        assert((int32_t)tx == s_nodes[tn].x && (int32_t)ty == s_nodes[tn].y);
                        ey = pp_edge_yaw(fn, tn);
                        if (pp_turn_angle(prev_y, ey) > 0.0f) {
                            acc_turns++;
                        }
                        prev_y = ey;
                        acc_dist += s_edges[ei].cost;
                        cur_node = tn;
                        (void)e_idx;
                    }
                    assert(cur_node == s_stages[stage][1]);
                    if (oracle_has_dock != 0U && pp_turn_angle(prev_y, oracle_dock_yaw) > 0.0f) {
                        acc_turns++;
                    }
                    if (stage == (int32_t)(NAV_PP_MAX_STAGES - 1U) && prof->final_parking_required != 0U) {
                        acc_dist += (int32_t)(fabsf(prof->park_x_mm - (float)s_nodes[prof->route_node].x) +
                                              fabsf(prof->park_y_mm - (float)s_nodes[prof->route_node].y));
                    }
                    assert(plan.distance_mm[stage] == acc_dist);
                    assert(plan.turn_count[stage] == acc_turns);
                }
            }
        }
    }

    assert(total_plans == 8192U);
    assert(nav_path_plan_select_zone(99U) == 0U);
    printf("PASS test_path_plan (START_YAW=%d): grid mapping + %u plans x 8 stages (%u stage checks) verified against DFS oracle.\n",
           (int)NAV_START_YAW_DEG, (unsigned)total_plans, (unsigned)(total_plans * 8U));
}

int main(void)
{
    nav_path_plan_init();
    check_grid_mapping();
    check_all_4096_masks();
    return 0;
}
