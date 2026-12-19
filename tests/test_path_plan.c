/* Host-only exhaustive test for Nav2027/Map_Plan.c (never add to Keil). */
#include <assert.h>
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../Nav2027/Map_Plan.c"

static float oracle_best_cost;
static int32_t oracle_goal;
static bool oracle_has_dock;
static float oracle_dock_yaw;

static void oracle_enum(int32_t node, uint32_t visited_mask, float prev_yaw, float cost)
{
    if (node == oracle_goal) {
        if (oracle_has_dock) {
            cost += Map_TurnCost(prev_yaw, oracle_dock_yaw);
        }
        if (cost < oracle_best_cost) {
            oracle_best_cost = cost;
        }
        return;
    }

    for (int32_t i = 0; i < s_edge_num; i++) {
        if (s_edges[i].blocked) {
            continue;
        }
        int32_t next;
        if (s_edges[i].from == node) {
            next = s_edges[i].to;
        } else if (s_edges[i].to == node) {
            next = s_edges[i].from;
        } else {
            continue;
        }
        if ((visited_mask & (1U << (uint32_t)next)) != 0U) {
            continue;
        }
        float next_yaw = Map_EdgeYaw(node, next);
        oracle_enum(next,
                    visited_mask | (1U << (uint32_t)next),
                    next_yaw,
                    cost + (float)s_edges[i].cost + Map_TurnCost(prev_yaw, next_yaw));
    }
}

static void check_grid_mapping(void)
{
    static const int32_t expected[5][5] = {
        {4, 5, 14, 15, 24},
        {3, 6, 13, 16, 23},
        {2, 7, 12, 17, 22},
        {1, 8, 11, 18, 21},
        {0, 9, 10, 19, 20}
    };

    for (int32_t r = 0; r < 5; r++) {
        for (int32_t c = 0; c < 5; c++) {
            float cx = (float)c * 480.0f + 240.0f;
            float cy = (float)r * 480.0f + 240.0f;
            assert(Map_XYToGrid(cx, cy, 55.0f) == expected[r][c]);
            assert(Map_XYToGrid((float)c * 480.0f + 10.0f, cy, 55.0f) == -1);
        }
    }
    assert(Map_XYToGrid(-1.0f, 100.0f, 0.0f) == -1);
    assert(Map_XYToGrid(2400.0f, 100.0f, 0.0f) == -1);
    assert(Map_XYToGrid(100.0f, 2400.0f, 0.0f) == -1);
}

static void check_all_4096_masks(void)
{
    static const int32_t one_grid_per_edge[12] = {3, 1, 5, 7, 9, 13, 11, 15, 17, 19, 23, 21};
    Map_PlanResult plan;
    int32_t grids[12];
    uint32_t total_plans = 0U;

    for (uint8_t zone = START_ZONE_1; zone <= START_ZONE_2; zone++) {
        assert(Map_SetStartZone(zone));
        assert(Map_GetStartZone() == zone);
        const Map_StartInfo *prof = Map_GetStartInfo();

        for (uint32_t mask = 0U; mask < (1U << 12); mask++) {
            int32_t g_cnt = 0;
            for (uint32_t i = 0U; i < 12U; i++) {
                if ((mask & (1U << i)) != 0U) {
                    grids[g_cnt++] = one_grid_per_edge[i];
                }
            }
            Map_PlanAll(grids, g_cnt, &plan);
            assert(plan.start_zone == zone);
            total_plans++;

            for (int32_t st = 0; st < STAGE_NUM; st++) {
                float start_yaw = prof->exit_yaw;
                int32_t prefix_dist = 0;
                int32_t cur_node = s_stages[st][0];

                if (st > 0) {
                    assert(Map_GetDockYaw(st - 1, &start_yaw));
                }
                if (st == 0) {
                    prefix_dist = (int32_t)(fabsf(prof->exit_x - prof->init_x) +
                                            fabsf(prof->exit_y - prof->init_y));
                }

                oracle_best_cost = FLT_MAX;
                oracle_goal = s_stages[st][1];
                oracle_has_dock = Map_GetDockYaw(st, &oracle_dock_yaw);
                oracle_enum(cur_node, 1U << (uint32_t)cur_node, start_yaw, (float)prefix_dist);

                if (oracle_best_cost >= FLT_MAX * 0.5f) {
                    assert(!plan.ok[st]);
                    assert(plan.len[st] == 0);
                    continue;
                }

                if (st == STAGE_GO_HOME && prof->need_park) {
                    oracle_best_cost += fabsf(prof->park_x - (float)s_nodes[prof->entry_node].x) +
                                        fabsf(prof->park_y - (float)s_nodes[prof->entry_node].y);
                }

                assert(plan.ok[st]);
                assert(fabsf(plan.total_cost[st] - oracle_best_cost) < 0.05f);

                float prev_y = start_yaw;
                int32_t acc_dist = prefix_dist;
                int32_t acc_turns = 0;
                for (int32_t k = 0; k < plan.len[st]; k++) {
                    int32_t se = plan.edge_path[st][k];
                    int32_t ei = ((se < 0) ? -se : se) - 1;
                    assert(ei >= 0 && ei < s_edge_num);
                    assert(!s_edges[ei].blocked);
                    int32_t fn = (se > 0) ? s_edges[ei].from : s_edges[ei].to;
                    int32_t tn = (se > 0) ? s_edges[ei].to : s_edges[ei].from;
                    assert(fn == cur_node);
                    float sx, sy, tx, ty;
                    assert(Map_GetEdgePoints(se, &sx, &sy, &tx, &ty));
                    assert((int32_t)sx == s_nodes[fn].x && (int32_t)sy == s_nodes[fn].y);
                    assert((int32_t)tx == s_nodes[tn].x && (int32_t)ty == s_nodes[tn].y);
                    float ey = Map_EdgeYaw(fn, tn);
                    if (Map_TurnDeg(prev_y, ey) > 0.0f) {
                        acc_turns++;
                    }
                    prev_y = ey;
                    acc_dist += s_edges[ei].cost;
                    cur_node = tn;
                }
                assert(cur_node == s_stages[st][1]);
                if (oracle_has_dock && Map_TurnDeg(prev_y, oracle_dock_yaw) > 0.0f) {
                    acc_turns++;
                }
                if (st == STAGE_GO_HOME && prof->need_park) {
                    acc_dist += (int32_t)(fabsf(prof->park_x - (float)s_nodes[prof->entry_node].x) +
                                          fabsf(prof->park_y - (float)s_nodes[prof->entry_node].y));
                }
                assert(plan.dist_mm[st] == acc_dist);
                assert(plan.turn_cnt[st] == acc_turns);
            }
        }
    }

    assert(total_plans == 8192U);
    assert(!Map_SetStartZone(99U));
    printf("PASS test_path_plan (START_YAW=%d): grid mapping + %u plans x 8 stages (%u stage checks) verified against DFS oracle.\n",
           (int)START_YAW_DEG, (unsigned)total_plans, (unsigned)(total_plans * 8U));
}

int main(void)
{
    Map_Init();
    check_grid_mapping();
    check_all_4096_masks();
    return 0;
}
