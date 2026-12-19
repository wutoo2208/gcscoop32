/* Host-only synthetic RPLIDAR S2 binary stream & obstacle-grid test. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "Car_Config.h"
#include "Lidar_S2.h"
#include "Map_Plan.h"

typedef struct {
    float cx;
    float cy;
    float r;
} Sim_Pillar;

static float raycast(float ox, float oy, float ray_deg, const Sim_Pillar *pillars, size_t n)
{
    float rad = ray_deg * (CAR_PI / 180.0f);
    float dx = -sinf(rad);
    float dy = cosf(rad);
    float best_t = 1e6f;

    if (dx > 1e-5f) {
        float t = (MAP_SIZE_MM - ox) / dx;
        if (t > 0.0f && t < best_t) best_t = t;
    } else if (dx < -1e-5f) {
        float t = (0.0f - ox) / dx;
        if (t > 0.0f && t < best_t) best_t = t;
    }
    if (dy > 1e-5f) {
        float t = (MAP_SIZE_MM - oy) / dy;
        if (t > 0.0f && t < best_t) best_t = t;
    } else if (dy < -1e-5f) {
        float t = (0.0f - oy) / dy;
        if (t > 0.0f && t < best_t) best_t = t;
    }

    for (size_t i = 0; i < n; i++) {
        float fx = ox - pillars[i].cx;
        float fy = oy - pillars[i].cy;
        float b = 2.0f * (fx * dx + fy * dy);
        float c = fx * fx + fy * fy - pillars[i].r * pillars[i].r;
        float disc = b * b - 4.0f * c;
        if (disc >= 0.0f) {
            float t = (-b - sqrtf(disc)) * 0.5f;
            if (t > 20.0f && t < best_t) best_t = t;
        }
    }
    return best_t;
}

static void emit_dense(Lidar_Dev *ctx, float start_ang, uint8_t s_flag,
                       const uint16_t dists[40], uint32_t now_ms, uint8_t chunk_mode)
{
    uint8_t pkt[84];
    uint16_t q6 = (uint16_t)(start_ang * 64.0f + 0.5f) & 0x7FFFU;
    uint8_t chk = 0U;

    pkt[2] = (uint8_t)(q6 & 0xFFU);
    pkt[3] = (uint8_t)(((q6 >> 8) & 0x7FU) | (s_flag ? 0x80U : 0x00U));
    for (uint16_t i = 0; i < 40; i++) {
        pkt[4 + 2 * i] = (uint8_t)(dists[i] & 0xFFU);
        pkt[5 + 2 * i] = (uint8_t)((dists[i] >> 8) & 0xFFU);
    }
    for (uint16_t i = 2; i < 84; i++) {
        chk ^= pkt[i];
    }
    pkt[0] = (uint8_t)(0xA0U | (chk & 0x0FU));
    pkt[1] = (uint8_t)(0x50U | ((chk >> 4) & 0x0FU));

    if (chunk_mode != 0) {
        Lidar_FeedBytes(ctx, pkt, 13, now_ms);
        Lidar_FeedBytes(ctx, pkt + 13, 29, now_ms);
        Lidar_FeedBytes(ctx, pkt + 42, 42, now_ms);
    } else {
        Lidar_FeedBytes(ctx, pkt, 84, now_ms);
    }
}

static void run_dense_scenario(uint8_t zone, float car_yaw, float ox_off, float oy_off, float m_yaw,
                               const Sim_Pillar *pillars, size_t n_pil,
                               const int32_t *exp_grids, size_t exp_cnt)
{
    Lidar_Cfg cfg;
    Lidar_Dev ctx;
    uint8_t desc[7] = {0xA5, 0x5A, 0x54, 0x00, 0x00, 0x40, 0x85};
    uint8_t garbage[5] = {0x12, 0xA5, 0x00, 0x5A, 0xFF};
    uint32_t now_ms = 100U;

    Lidar_GetDefaultCfg(&cfg, zone);
    cfg.car_yaw = car_yaw;
    cfg.off_x = ox_off;
    cfg.off_y = oy_off;
    cfg.off_yaw = m_yaw;
    Lidar_Init(&ctx, &cfg, now_ms);

    float rad = car_yaw * (CAR_PI / 180.0f);
    float ox = cfg.car_x - ox_off * sinf(rad) - oy_off * cosf(rad);
    float oy = cfg.car_y + ox_off * cosf(rad) - oy_off * sinf(rad);

    Lidar_FeedBytes(&ctx, garbage, sizeof(garbage), now_ms);
    assert(ctx.state == LIDAR_WAIT_DESC);
    Lidar_FeedBytes(&ctx, desc, sizeof(desc), now_ms);
    assert(ctx.state == LIDAR_RUN_DENSE);

    for (uint32_t p = 0; p < 1200 && !Lidar_IsDone(&ctx); p++) {
        float w_start = fmodf(120.0f + (float)p * 5.0f, 360.0f);
        uint16_t dists[40];

        if (p == 200) {
            uint8_t bad[84];
            memset(bad, 0x33, sizeof(bad));
            bad[0] = 0xA1;
            bad[1] = 0x52;
            Lidar_FeedBytes(&ctx, bad, 19, now_ms);
        }

        for (uint16_t k = 0; k < 40; k++) {
            float l_ang = fmodf(w_start + (5.0f * (float)k) / 40.0f, 360.0f);
            float w_ray = car_yaw + m_yaw + cfg.angle_sign * l_ang;
            Sim_Pillar glitch = {1200.0f, 1680.0f, 100.0f};
            float d = raycast(ox, oy, w_ray, pillars, n_pil);
            if (p >= 100 && p <= 172) {
                float dg = raycast(ox, oy, w_ray, &glitch, 1);
                if (dg < d) d = dg;
            }
            if (d > 10000.0f) d = 0.0f;
            dists[k] = (uint16_t)(d + 0.5f);
        }
        now_ms += 1;
        emit_dense(&ctx, w_start, (p == 0) ? 1 : 0, dists, now_ms, (uint8_t)(p % 2));
    }

    assert(Lidar_IsDone(&ctx));
    int32_t out_grids[MAP_GRID_NUM];
    int32_t out_cnt = Lidar_GetObstacles(&ctx, out_grids, MAP_GRID_NUM);
    assert(out_cnt == (int32_t)exp_cnt);
    for (size_t i = 0; i < exp_cnt; i++) {
        assert(out_grids[i] == exp_grids[i]);
    }

    Map_PlanResult plan;
    assert(Map_SetStartZone(zone));
    Map_PlanAll(out_grids, out_cnt, &plan);
    for (int i = 0; i < STAGE_NUM; i++) {
        assert(plan.ok[i]);
        for (int32_t j = 0; j < plan.len[i]; j++) {
            int32_t eid = abs(plan.edge_path[i][j]);
            for (size_t g = 0; g < exp_cnt; g++) {
                int32_t blk[2];
                int32_t bn = Map_GridToEdges(exp_grids[g], blk);
                for (int32_t b = 0; b < bn; b++) {
                    assert(eid != blk[b]);
                }
            }
        }
    }
}

static void run_std_test(void)
{
    Lidar_Cfg cfg;
    Lidar_Dev ctx;
    uint8_t desc[7] = {0xA5, 0x5A, 0x05, 0x00, 0x00, 0x40, 0x81};
    Sim_Pillar pillar = {1200.0f, 720.0f, 110.0f}; // grid 13

    Lidar_GetDefaultCfg(&cfg, START_ZONE_1);
    Lidar_Init(&ctx, &cfg, 0);
    Lidar_FeedBytes(&ctx, desc, sizeof(desc), 10);
    assert(ctx.state == LIDAR_RUN_STD);

    for (uint32_t rev = 0; rev < 14 && !Lidar_IsDone(&ctx); rev++) {
        for (uint32_t deg = 0; deg < 360 && !Lidar_IsDone(&ctx); deg++) {
            uint8_t pkt[5];
            float l_ang = (float)deg;
            float w_ray = cfg.car_yaw + cfg.off_yaw + cfg.angle_sign * l_ang;
            float d = raycast(cfg.car_x, cfg.car_y, w_ray, &pillar, 1);
            uint16_t ang_q6 = (uint16_t)(l_ang * 64.0f + 0.5f);
            uint16_t dist_q2 = (uint16_t)(d * 4.0f + 0.5f);
            uint8_t s = (deg == 0) ? 1 : 0;
            uint8_t s_bar = (uint8_t)(s ^ 1U);

            pkt[0] = (uint8_t)((30U << 2) | (s_bar << 1) | s);
            pkt[1] = (uint8_t)(((ang_q6 & 0x7FU) << 1) | 0x01U);
            pkt[2] = (uint8_t)((ang_q6 >> 7) & 0xFFU);
            pkt[3] = (uint8_t)(dist_q2 & 0xFFU);
            pkt[4] = (uint8_t)((dist_q2 >> 8) & 0xFFU);
            Lidar_FeedBytes(&ctx, pkt, 5, 20 + rev * 100);
        }
    }

    assert(Lidar_IsDone(&ctx));
    int32_t out_grids[MAP_GRID_NUM];
    int32_t out_cnt = Lidar_GetObstacles(&ctx, out_grids, MAP_GRID_NUM);
    assert(out_cnt == 1 && out_grids[0] == 13);
}

static void check_cmds_and_timeout(void)
{
    uint8_t cmd_stop[2], cmd_dense[9], cmd_rpm[6];
    uint8_t expected_dense[9] = {0xA5, 0x82, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00, 0x22};
    assert(Lidar_MakeStopCmd(cmd_stop) == 2 && cmd_stop[0] == 0xA5 && cmd_stop[1] == 0x25);
    assert(Lidar_MakeDenseScanCmd(cmd_dense) == 9 && memcmp(cmd_dense, expected_dense, 9) == 0);
    assert(Lidar_MakeMotorCmd(600, cmd_rpm) == 6);
    assert((cmd_rpm[0] ^ cmd_rpm[1] ^ cmd_rpm[2] ^ cmd_rpm[3] ^ cmd_rpm[4]) == cmd_rpm[5]);

    Lidar_Cfg cfg;
    Lidar_Dev ctx;
    Lidar_GetDefaultCfg(&cfg, START_ZONE_1);
    assert(cfg.timeout_ms == 4500U);
    Lidar_Init(&ctx, &cfg, 1000);
    Lidar_CheckTimeout(&ctx, 5499);
    assert(ctx.state == LIDAR_WAIT_DESC);
    Lidar_CheckTimeout(&ctx, 5500);
    assert(ctx.state == LIDAR_TIMEOUT && Lidar_HasError(&ctx));
}

int main(void)
{
    Sim_Pillar p1[2] = {{720.0f, 1200.0f, 110.0f}, {1200.0f, 720.0f, 110.0f}};
    int32_t exp1[2] = {7, 13};
    run_dense_scenario(START_ZONE_1, 0.0f, 35.0f, -20.0f, 90.0f, p1, 2, exp1, 2);

    Sim_Pillar p2[2] = {{720.0f, 2160.0f, 110.0f}, {1680.0f, 1200.0f, 110.0f}};
    int32_t exp2[2] = {9, 17};
    run_dense_scenario(START_ZONE_2, 90.0f, 0.0f, 0.0f, -90.0f, p2, 2, exp2, 2);

    run_std_test();
    check_cmds_and_timeout();

    printf("PASS test_rplidar_s2_grid: DenseBoost(0x85) + Standard(0x81) + resync + glitch filtering + timeout + A* avoidance verified.\n");
    return 0;
}
