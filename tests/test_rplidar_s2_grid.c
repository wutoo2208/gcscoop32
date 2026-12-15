/* Host-only synthetic RPLIDAR S2 binary stream & obstacle-grid test. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "nav_config.h"
#include "nav_path_plan.h"
#include "rplidar_s2_grid.h"

typedef struct {
    float cx_mm;
    float cy_mm;
    float radius_mm;
} sim_pillar_t;

static float sim_raycast_field(float ox,
                               float oy,
                               float ray_world_deg,
                               const sim_pillar_t *pillars,
                               size_t num_pillars)
{
    float rad = ray_world_deg * (NAV_PI_F / 180.0f);
    float dx = -sinf(rad);
    float dy = cosf(rad);
    float best_t = 1e6f;
    size_t i;

    /* 1. 四周场地围墙 (0..2400) */
    if (dx > 1e-5f) {
        float t = (NAV_FIELD_SIZE_MM - ox) / dx;
        if (t > 0.0f && t < best_t) best_t = t;
    } else if (dx < -1e-5f) {
        float t = (0.0f - ox) / dx;
        if (t > 0.0f && t < best_t) best_t = t;
    }
    if (dy > 1e-5f) {
        float t = (NAV_FIELD_SIZE_MM - oy) / dy;
        if (t > 0.0f && t < best_t) best_t = t;
    } else if (dy < -1e-5f) {
        float t = (0.0f - oy) / dy;
        if (t > 0.0f && t < best_t) best_t = t;
    }

    /* 2. 障碍柱 (圆射线求交) */
    for (i = 0U; i < num_pillars; ++i) {
        float fx = ox - pillars[i].cx_mm;
        float fy = oy - pillars[i].cy_mm;
        float b = 2.0f * (fx * dx + fy * dy);
        float c = fx * fx + fy * fy - pillars[i].radius_mm * pillars[i].radius_mm;
        float disc = b * b - 4.0f * c;
        if (disc >= 0.0f) {
            float t = (-b - sqrtf(disc)) * 0.5f;
            if (t > 20.0f && t < best_t) {
                best_t = t;
            }
        }
    }
    return best_t;
}

static void emit_dense_packet(rplidar_s2_grid_t *ctx,
                              float start_angle_deg,
                              uint8_t s_flag,
                              const uint16_t dists[40],
                              uint32_t now_ms,
                              uint8_t chunk_mode)
{
    uint8_t pkt[84];
    uint16_t q6 = (uint16_t)(start_angle_deg * 64.0f + 0.5f) & 0x7FFFU;
    uint8_t chk = 0U;
    uint16_t i;

    pkt[2] = (uint8_t)(q6 & 0xFFU);
    pkt[3] = (uint8_t)(((q6 >> 8) & 0x7FU) | (s_flag ? 0x80U : 0x00U));
    for (i = 0U; i < 40U; ++i) {
        pkt[4U + 2U * i] = (uint8_t)(dists[i] & 0xFFU);
        pkt[5U + 2U * i] = (uint8_t)((dists[i] >> 8) & 0xFFU);
    }
    for (i = 2U; i < 84U; ++i) {
        chk ^= pkt[i];
    }
    pkt[0] = (uint8_t)(0xA0U | (chk & 0x0FU));
    pkt[1] = (uint8_t)(0x50U | ((chk >> 4) & 0x0FU));

    if (chunk_mode != 0U) {
        rplidar_s2_grid_feed_bytes(ctx, pkt, 13U, now_ms);
        rplidar_s2_grid_feed_bytes(ctx, pkt + 13U, 29U, now_ms);
        rplidar_s2_grid_feed_bytes(ctx, pkt + 42U, 42U, now_ms);
    } else {
        rplidar_s2_grid_feed_bytes(ctx, pkt, 84U, now_ms);
    }
}

static void run_dense_scenario(uint8_t start_zone,
                               float robot_yaw,
                               float offset_x,
                               float offset_y,
                               float mount_yaw,
                               const sim_pillar_t *pillars,
                               size_t num_pillars,
                               const int32_t *expected_grids,
                               size_t expected_count)
{
    rplidar_s2_config_t cfg;
    rplidar_s2_grid_t ctx;
    uint8_t desc[7] = {0xA5U, 0x5AU, 0x54U, 0x00U, 0x00U, 0x40U, 0x85U};
    uint8_t garbage[5] = {0x12U, 0xA5U, 0x00U, 0x5AU, 0xFFU};
    float robot_rad;
    float ox;
    float oy;
    int32_t out_grids[NAV_GRID_COUNT];
    int32_t out_cnt;
    uint32_t now_ms = 100U;
    uint32_t pkt_idx = 0U;
    size_t i;

    rplidar_s2_get_default_config(&cfg, start_zone);
    cfg.robot_yaw_deg = robot_yaw;
    cfg.mount_offset_x_mm = offset_x;
    cfg.mount_offset_y_mm = offset_y;
    cfg.mount_yaw_offset_deg = mount_yaw;
    rplidar_s2_grid_init(&ctx, &cfg, now_ms);

    robot_rad = robot_yaw * (NAV_PI_F / 180.0f);
    ox = cfg.robot_x_mm - offset_x * sinf(robot_rad) - offset_y * cosf(robot_rad);
    oy = cfg.robot_y_mm + offset_x * cosf(robot_rad) - offset_y * sinf(robot_rad);

    /* 先喂垃圾前缀，测试描述符自同步 */
    rplidar_s2_grid_feed_bytes(&ctx, garbage, sizeof(garbage), now_ms);
    assert(ctx.status == RPLIDAR_GRID_WAIT_DESC);
    rplidar_s2_grid_feed_bytes(&ctx, desc, sizeof(desc), now_ms);
    assert(ctx.status == RPLIDAR_GRID_STREAM_DENSE);

    /* 在约72包/圈 * 15圈范围内连续打射线 */
    for (pkt_idx = 0U; pkt_idx < 1200U && rplidar_s2_grid_is_done(&ctx) == 0U; ++pkt_idx) {
        float w_start = fmodf(120.0f + (float)pkt_idx * 5.0f, 360.0f);
        uint16_t dists[40];
        uint16_t k;

        /* 第 350 包时故意塞入坏包与 1 圈瞬态假障碍（仅持续 1 圈），测试防抖抗噪 */
        if (pkt_idx == 200U) {
            uint8_t bad_pkt[84];
            memset(bad_pkt, 0x33, sizeof(bad_pkt));
            bad_pkt[0] = 0xA1U;
            bad_pkt[1] = 0x52U;
            rplidar_s2_grid_feed_bytes(&ctx, bad_pkt, 19U, now_ms);
        }

        for (k = 0U; k < 40U; ++k) {
            float lidar_ang = fmodf(w_start + (5.0f * (float)k) / 40.0f, 360.0f);
            float world_ray = robot_yaw + mount_yaw + cfg.angle_sign * lidar_ang;
            sim_pillar_t glitch = {1200.0f, 1680.0f, 100.0f}; /* grid 11 瞬态噪点 */
            float d = sim_raycast_field(ox, oy, world_ray, pillars, num_pillars);
            if (pkt_idx >= 100U && pkt_idx <= 172U) {
                float dg = sim_raycast_field(ox, oy, world_ray, &glitch, 1U);
                if (dg < d) d = dg;
            }
            if (d > 10000.0f) d = 0.0f;
            dists[k] = (uint16_t)(d + 0.5f);
        }
        now_ms += 1U;
        emit_dense_packet(&ctx, w_start, (pkt_idx == 0U) ? 1U : 0U, dists, now_ms, (uint8_t)(pkt_idx % 2U));
    }

    assert(rplidar_s2_grid_is_done(&ctx) == 1U);
    out_cnt = rplidar_s2_grid_get_result(&ctx, out_grids, NAV_GRID_COUNT);
    assert(out_cnt == (int32_t)expected_count);
    for (i = 0U; i < expected_count; ++i) {
        assert(out_grids[i] == expected_grids[i]);
    }

    /* 联动 A* 检查确实把这些格子的道路绕开 */
    {
        nav_path_plan_result_t plan;
        assert(nav_path_plan_select_zone(start_zone) == 1U);
        nav_path_plan_run(out_grids, out_cnt, &plan);
        for (i = 0U; i < NAV_PP_MAX_STAGES; ++i) {
            int32_t j;
            assert(plan.ok[i] == 1U);
            for (j = 0; j < plan.length[i]; ++j) {
                int32_t eid = abs(plan.edge_path[i][j]);
                size_t g;
                for (g = 0U; g < expected_count; ++g) {
                    int32_t blk[2];
                    int32_t bn = nav_path_grid_to_edges(expected_grids[g], blk);
                    int32_t b;
                    for (b = 0; b < bn; ++b) {
                        assert(eid != blk[b]);
                    }
                }
            }
        }
    }
}

static void run_standard_scan_test(void)
{
    /* 测试传统 0x81 5字节报文模式 + 旋转偏置 */
    rplidar_s2_config_t cfg;
    rplidar_s2_grid_t ctx;
    uint8_t desc[7] = {0xA5U, 0x5AU, 0x05U, 0x00U, 0x00U, 0x40U, 0x81U};
    sim_pillar_t pillar = {1200.0f, 720.0f, 110.0f}; /* grid 13 (edge 6) */
    int32_t out_grids[NAV_GRID_COUNT];
    int32_t out_cnt;
    uint32_t rev;

    rplidar_s2_get_default_config(&cfg, NAV_START_ZONE_1);
    rplidar_s2_grid_init(&ctx, &cfg, 0U);
    rplidar_s2_grid_feed_bytes(&ctx, desc, sizeof(desc), 10U);
    assert(ctx.status == RPLIDAR_GRID_STREAM_STD);

    for (rev = 0U; rev < 14U && rplidar_s2_grid_is_done(&ctx) == 0U; ++rev) {
        uint32_t deg_i;
        for (deg_i = 0U; deg_i < 360U && rplidar_s2_grid_is_done(&ctx) == 0U; ++deg_i) {
            uint8_t pkt[5];
            float lidar_ang = (float)deg_i;
            float world_ray = cfg.robot_yaw_deg + cfg.mount_yaw_offset_deg + cfg.angle_sign * lidar_ang;
            float d = sim_raycast_field(cfg.robot_x_mm, cfg.robot_y_mm, world_ray, &pillar, 1U);
            uint16_t ang_q6 = (uint16_t)(lidar_ang * 64.0f + 0.5f);
            uint16_t dist_q2 = (uint16_t)(d * 4.0f + 0.5f);
            uint8_t s = (deg_i == 0U) ? 1U : 0U;
            uint8_t s_bar = (uint8_t)(s ^ 1U);

            pkt[0] = (uint8_t)((30U << 2) | (s_bar << 1) | s);
            pkt[1] = (uint8_t)(((ang_q6 & 0x7FU) << 1) | 0x01U);
            pkt[2] = (uint8_t)((ang_q6 >> 7) & 0xFFU);
            pkt[3] = (uint8_t)(dist_q2 & 0xFFU);
            pkt[4] = (uint8_t)((dist_q2 >> 8) & 0xFFU);
            rplidar_s2_grid_feed_bytes(&ctx, pkt, 5U, 20U + rev * 100U);
        }
    }

    assert(rplidar_s2_grid_is_done(&ctx) == 1U);
    out_cnt = rplidar_s2_grid_get_result(&ctx, out_grids, NAV_GRID_COUNT);
    assert(out_cnt == 1 && out_grids[0] == 13);
}

static void check_commands_and_timeout(void)
{
    uint8_t cmd_stop[2], cmd_dense[9], cmd_rpm[6];
    rplidar_s2_grid_t ctx;
    rplidar_s2_config_t cfg;

    assert(rplidar_s2_build_stop_cmd(cmd_stop) == 2U);
    assert(cmd_stop[0] == 0xA5U && cmd_stop[1] == 0x25U);

    assert(rplidar_s2_build_scan_dense_cmd(cmd_dense) == 9U);
    {
        uint8_t expected_dense[9] = {0xA5U, 0x82U, 0x05U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x22U};
        assert(memcmp(cmd_dense, expected_dense, 9U) == 0);
    }

    assert(rplidar_s2_build_motor_speed_cmd(600U, cmd_rpm) == 6U);
    assert((cmd_rpm[0] ^ cmd_rpm[1] ^ cmd_rpm[2] ^ cmd_rpm[3] ^ cmd_rpm[4]) == cmd_rpm[5]);

    rplidar_s2_get_default_config(&cfg, NAV_START_ZONE_1);
    assert(cfg.scan_timeout_ms == 4500U); /* 严格 < 15000ms */
    rplidar_s2_grid_init(&ctx, &cfg, 1000U);
    rplidar_s2_grid_check_timeout(&ctx, 5499U);
    assert(ctx.status == RPLIDAR_GRID_WAIT_DESC);
    rplidar_s2_grid_check_timeout(&ctx, 5500U);
    assert(ctx.status == RPLIDAR_GRID_TIMEOUT);
    assert(rplidar_s2_grid_has_error(&ctx) == 1U);
}

int main(void)
{
    /* 场景1：1号区偏置安装(90度) + 阻塞格 7 (1200/720周围), 13 */
    {
        /* grid 3=(240,720), grid 13=(1200,720) -> 互相不能遮挡！ */
        sim_pillar_t p1[2] = {
            {720.0f, 1200.0f, 110.0f},  /* grid 7 */
            {1200.0f, 720.0f, 110.0f}   /* grid 13 */
        };
        int32_t exp1[2] = {7, 13};
        run_dense_scenario(NAV_START_ZONE_1, 0.0f, 35.0f, -20.0f, 90.0f, p1, 2U, exp1, 2U);
    }

    /* 场景2：2号区 + 90度起步 + 障碍 grid 9 (edge 5) & grid 17 (edge 9) */
    {
        sim_pillar_t p2[2] = {
            {720.0f, 2160.0f, 110.0f},  /* grid 9 */
            {1680.0f, 1200.0f, 110.0f}  /* grid 17 */
        };
        int32_t exp2[2] = {9, 17};
        run_dense_scenario(NAV_START_ZONE_2, 90.0f, 0.0f, 0.0f, -90.0f, p2, 2U, exp2, 2U);
    }

    run_standard_scan_test();
    check_commands_and_timeout();

    printf("PASS test_rplidar_s2_grid: DenseBoost(0x85) + Standard(0x81) + resync + glitch filtering + timeout + A* avoidance verified.\n");
    return 0;
}
