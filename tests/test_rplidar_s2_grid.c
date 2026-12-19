/* Host-only synthetic RPLIDAR S2 binary stream & obstacle-grid test. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "Car_Config.h"
#include "Lidar_S2.h"
#include "Map_Plan.h"

typedef struct { float cx, cy, r; } Sim_Pillar;

static float raycast(float ox, float oy, float ray_deg, const Sim_Pillar *pillars, size_t n)
{
    float rad = ray_deg * (CAR_PI / 180.0f);
    float dx = -sinf(rad), dy = cosf(rad);
    float best_t = 1e6f;
    if (dx > 1e-5f) { float t = (MAP_SIZE_MM - ox) / dx; if (t > 0 && t < best_t) best_t = t; }
    else if (dx < -1e-5f) { float t = -ox / dx; if (t > 0 && t < best_t) best_t = t; }
    if (dy > 1e-5f) { float t = (MAP_SIZE_MM - oy) / dy; if (t > 0 && t < best_t) best_t = t; }
    else if (dy < -1e-5f) { float t = -oy / dy; if (t > 0 && t < best_t) best_t = t; }

    for (size_t i = 0; i < n; i++) {
        float fx = ox - pillars[i].cx, fy = oy - pillars[i].cy;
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

static void emit_dense(float start_ang, uint8_t s_flag, const uint16_t dists[40],
                       uint32_t now_ms, uint8_t chunk_mode)
{
    uint8_t pkt[84];
    uint16_t q6 = (uint16_t)(start_ang * 64.0f + 0.5f) & 0x7FFFU;
    pkt[2] = (uint8_t)(q6 & 0xFFU);
    pkt[3] = (uint8_t)(((q6 >> 8) & 0x7FU) | (s_flag ? 0x80U : 0x00U));
    for (uint16_t i = 0; i < 40; i++) Math_WriteU16LE(&pkt[4 + 2 * i], dists[i]);
    uint8_t chk = 0;
    for (uint16_t i = 2; i < 84; i++) chk ^= pkt[i];
    pkt[0] = (uint8_t)(0xA0U | (chk & 0x0FU));
    pkt[1] = (uint8_t)(0x50U | ((chk >> 4) & 0x0FU));

    if (chunk_mode != 0) {
        Lidar_FeedBytes(pkt, 13, now_ms);
        Lidar_FeedBytes(pkt + 13, 29, now_ms);
        Lidar_FeedBytes(pkt + 42, 42, now_ms);
    } else {
        Lidar_FeedBytes(pkt, 84, now_ms);
    }
}

static void run_dense_scenario(uint8_t zone, float car_yaw, float ox_off, float oy_off, float m_yaw,
                               const Sim_Pillar *pillars, size_t n_pil,
                               const int32_t *exp_grids, size_t exp_cnt)
{
    uint8_t desc[7] = {0xA5, 0x5A, 0x54, 0x00, 0x00, 0x40, 0x85};
    uint8_t garbage[5] = {0x12, 0xA5, 0x00, 0x5A, 0xFF};
    uint32_t now_ms = 100U;

    float car_x = (zone == START_ZONE_2) ? ZONE2_INIT_X : ZONE1_INIT_X;
    float car_y = (zone == START_ZONE_2) ? ZONE2_INIT_Y : ZONE1_INIT_Y;
    Lidar_Init(zone, now_ms);
    Lidar_SetMount(car_yaw, ox_off, oy_off, m_yaw);

    float rad = car_yaw * (CAR_PI / 180.0f);
    float ox = car_x - ox_off * sinf(rad) - oy_off * cosf(rad);
    float oy = car_y + ox_off * cosf(rad) - oy_off * sinf(rad);

    Lidar_FeedBytes(garbage, sizeof(garbage), now_ms);
    assert(Lidar_CurState == LIDAR_WAIT_DESC);
    Lidar_FeedBytes(desc, sizeof(desc), now_ms);
    assert(Lidar_CurState == LIDAR_RUN_DENSE);

    for (uint32_t p = 0; p < 1200 && !Lidar_IsDone(); p++) {
        float w_start = fmodf(120.0f + (float)p * 5.0f, 360.0f);
        uint16_t dists[40];
        if (p == 200) {
            uint8_t bad[84];
            memset(bad, 0x33, sizeof(bad));
            bad[0] = 0xA1; bad[1] = 0x52;
            Lidar_FeedBytes(bad, 19, now_ms);
        }
        for (uint16_t k = 0; k < 40; k++) {
            float l_ang = fmodf(w_start + (5.0f * (float)k) / 40.0f, 360.0f);
            float w_ray = car_yaw + m_yaw + LIDAR_ANGLE_SIGN * l_ang;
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
        emit_dense(w_start, (p == 0) ? 1 : 0, dists, now_ms, (uint8_t)(p % 2));
    }

    assert(Lidar_IsDone());
    assert(Lidar_ObsCnt == (int32_t)exp_cnt);
    for (size_t i = 0; i < exp_cnt; i++) assert(Lidar_ObsGrids[i] == exp_grids[i]);

    assert(Map_SetStartZone(zone));
    Map_PlanAll(Lidar_ObsGrids, Lidar_ObsCnt);
    for (int i = 0; i < STAGE_NUM; i++) {
        assert(Map_Plan.ok[i]);
        for (int32_t j = 0; j < Map_Plan.len[i]; j++) {
            int32_t eid = abs(Map_Plan.edge_path[i][j]);
            for (size_t g = 0; g < exp_cnt; g++) {
                int32_t blk[2];
                int32_t bn = Map_GridToEdges(exp_grids[g], blk);
                for (int32_t b = 0; b < bn; b++) assert(eid != blk[b]);
            }
        }
    }
}

static void run_std_test(void)
{
    uint8_t desc[7] = {0xA5, 0x5A, 0x05, 0x00, 0x00, 0x40, 0x81};
    Sim_Pillar pillar = {1200.0f, 720.0f, 110.0f}; // grid 13
    Lidar_Init(START_ZONE_1, 0);
    Lidar_FeedBytes(desc, sizeof(desc), 10);
    assert(Lidar_CurState == LIDAR_RUN_STD);

    for (uint32_t rev = 0; rev < 14 && !Lidar_IsDone(); rev++) {
        for (uint32_t deg = 0; deg < 360 && !Lidar_IsDone(); deg++) {
            uint8_t pkt[5];
            float l_ang = (float)deg;
            float w_ray = (float)START_YAW_DEG + LIDAR_OFFSET_YAW + LIDAR_ANGLE_SIGN * l_ang;
            float d = raycast(ZONE1_INIT_X, ZONE1_INIT_Y, w_ray, &pillar, 1);
            uint16_t ang_q6 = (uint16_t)(l_ang * 64.0f + 0.5f);
            uint16_t dist_q2 = (uint16_t)(d * 4.0f + 0.5f);
            uint8_t s = (deg == 0) ? 1 : 0;
            pkt[0] = (uint8_t)((30U << 2) | ((s ^ 1U) << 1) | s);
            pkt[1] = (uint8_t)(((ang_q6 & 0x7FU) << 1) | 0x01U);
            pkt[2] = (uint8_t)((ang_q6 >> 7) & 0xFFU);
            Math_WriteU16LE(&pkt[3], dist_q2);
            Lidar_FeedBytes(pkt, 5, 20 + rev * 100);
        }
    }
    assert(Lidar_IsDone() && Lidar_ObsCnt == 1 && Lidar_ObsGrids[0] == 13);
}

static void check_cmds_and_timeout(void)
{
    uint8_t cmd_stop[2], cmd_dense[9], cmd_rpm[6];
    uint8_t expected_dense[9] = {0xA5, 0x82, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00, 0x22};
    assert(Lidar_MakeStopCmd(cmd_stop) == 2 && cmd_stop[0] == 0xA5 && cmd_stop[1] == 0x25);
    assert(Lidar_MakeDenseScanCmd(cmd_dense) == 9 && memcmp(cmd_dense, expected_dense, 9) == 0);
    assert(Lidar_MakeMotorCmd(600, cmd_rpm) == 6);
    assert((cmd_rpm[0] ^ cmd_rpm[1] ^ cmd_rpm[2] ^ cmd_rpm[3] ^ cmd_rpm[4]) == cmd_rpm[5]);

    Lidar_Init(START_ZONE_1, 1000);
    Lidar_CheckTimeout(5499);
    assert(Lidar_CurState == LIDAR_WAIT_DESC);
    Lidar_CheckTimeout(5500);
    assert(Lidar_CurState == LIDAR_TIMEOUT && Lidar_HasError());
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
