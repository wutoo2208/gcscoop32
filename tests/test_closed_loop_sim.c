/* Host-only 20ms discrete closed-loop 2D Mecanum kinematic + SAT footprint simulation. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "Car_Config.h"
#include "Chassis_Ctrl.h"
#include "Map_Plan.h"
#include "Odom_Pos.h"
#include "Route_Run.h"

typedef struct {
    float xmin, xmax, ymin, ymax;
    const char *name;
} Sim_Box;

typedef struct {
    float x, y, yaw;
    float vx_body, vy_body, wz;
    float raw_x, raw_y, raw_yaw;
    uint16_t seq;
} Sim_Plant;

static void encode_odom1(const Sim_Plant *p, uint8_t out[38])
{
    memset(out, 0, 38);
    out[0] = 0xAA; out[1] = 0x55; out[2] = 0x02; out[3] = 0x01; out[4] = 30;
    Math_WriteU16LE(&out[5], p->seq);
    Math_WriteU32LE(&out[7],  (uint32_t)(int32_t)(p->raw_x * 100.0f));
    Math_WriteU32LE(&out[11], (uint32_t)(int32_t)(p->raw_y * 100.0f));
    Math_WriteU32LE(&out[15], (uint32_t)(int32_t)(p->raw_yaw * 1000.0f));
    Math_WriteU32LE(&out[19], (uint32_t)(int32_t)(-p->vy_body * 1000.0f));
    Math_WriteU32LE(&out[23], (uint32_t)(int32_t)(p->vx_body * 1000.0f));
    Math_WriteU16LE(&out[35], Odom_CalcCrc16(&out[2], 33));
    out[37] = 0xA5;
}

static void get_corners(float x, float y, float yaw, float c[4][2])
{
    float hx = 0.5f * CAR_WIDTH_X;
    float hy = 0.5f * CAR_LEN_Y;
    float rad = yaw * (CAR_PI / 180.0f);
    static const float fl[4][2] = {{1, 1}, {1, -1}, {-1, -1}, {-1, 1}};
    for (int i = 0; i < 4; i++) {
        float fwd = fl[i][0] * hy;
        float left = fl[i][1] * hx;
        c[i][0] = x - fwd * sinf(rad) - left * cosf(rad);
        c[i][1] = y + fwd * cosf(rad) - left * sinf(rad);
    }
}

static bool hit_box(float rx, float ry, float yaw, const Sim_Box *b)
{
    float c[4][2];
    float rad = yaw * (CAR_PI / 180.0f);
    float axes[4][2] = {{1, 0}, {0, 1}, {-sinf(rad), cosf(rad)}, {-cosf(rad), -sinf(rad)}};
    float bc[4][2] = {{b->xmin, b->ymin}, {b->xmax, b->ymin}, {b->xmax, b->ymax}, {b->xmin, b->ymax}};
    get_corners(rx, ry, yaw, c);

    for (int a = 0; a < 4; a++) {
        float r_min = 1e9f, r_max = -1e9f, b_min = 1e9f, b_max = -1e9f;
        for (int i = 0; i < 4; i++) {
            float rp = c[i][0] * axes[a][0] + c[i][1] * axes[a][1];
            float bp = bc[i][0] * axes[a][0] + bc[i][1] * axes[a][1];
            if (rp < r_min) r_min = rp;
            if (rp > r_max) r_max = rp;
            if (bp < b_min) b_min = bp;
            if (bp > b_max) b_max = bp;
        }
        if (r_max <= b_min + 0.5f || b_max <= r_min + 0.5f) {
            return false;
        }
    }
    return true;
}

static void check_safe(float rx, float ry, float yaw, uint32_t step)
{
    static const Sim_Box boxes[7] = {
        { 550.0f, 1000.0f,  550.0f, 1000.0f, "YELLOW_TR"},
        { 550.0f, 1000.0f, 1400.0f, 1850.0f, "YELLOW_BR"},
        {1400.0f, 1850.0f,  550.0f, 1000.0f, "YELLOW_TL"},
        {1400.0f, 1850.0f, 1400.0f, 1850.0f, "YELLOW_BL"},
        { 980.0f, 1420.0f,    0.0f,   85.0f, "RAW_TURNTABLE"},
        { 910.0f, 1490.0f, 2250.0f, 2400.0f, "PROCESSING_STRIP"},
        {2250.0f, 2400.0f,  910.0f, 1490.0f, "STORAGE_STRIP"}
    };
    float c[4][2];
    get_corners(rx, ry, yaw, c);
    for (int i = 0; i < 4; i++) {
        if (c[i][0] < -0.5f || c[i][0] > MAP_SIZE_MM + 0.5f ||
            c[i][1] < -0.5f || c[i][1] > MAP_SIZE_MM + 0.5f) {
            fprintf(stderr, "OUT OF FIELD step=%u pos=(%.2f,%.2f,%.2f)\n", (unsigned)step, rx, ry, yaw);
            assert(0);
        }
    }
    for (int i = 0; i < 7; i++) {
        if (hit_box(rx, ry, yaw, &boxes[i])) {
            fprintf(stderr, "COLLISION %s step=%u pos=(%.2f,%.2f,%.2f)\n", boxes[i].name, (unsigned)step, rx, ry, yaw);
            assert(0);
        }
    }
}

static void step_plant(Sim_Plant *p, const Chassis_Cfg *cfg, const float rpm[4], float dt)
{
    float mm_per_rpm = (CAR_PI * cfg->wheel_dia) / 60.0f;
    float vx_r = 0.25f * (rpm[0] + rpm[1] + rpm[2] + rpm[3]);
    float vy_r = 0.25f * (-rpm[0] + rpm[1] + rpm[2] - rpm[3]);
    float wz_r = 0.25f * (-rpm[0] + rpm[1] - rpm[2] + rpm[3]);
    p->vx_body = vx_r * mm_per_rpm;
    p->vy_body = vy_r * mm_per_rpm;
    p->wz = Math_RadToDeg((wz_r * mm_per_rpm) / cfg->half_lw);

    float ym = (p->yaw + 0.5f * p->wz * dt) * (CAR_PI / 180.0f);
    float rym = (p->raw_yaw + 0.5f * p->wz * dt) * (CAR_PI / 180.0f);
    p->x += (-p->vx_body * sinf(ym) - p->vy_body * cosf(ym)) * dt;
    p->y += ( p->vx_body * cosf(ym) - p->vy_body * sinf(ym)) * dt;
    p->yaw = Math_Wrap180(p->yaw + p->wz * dt);

    p->raw_x += (-p->vy_body * cosf(rym) - p->vx_body * sinf(rym)) * dt;
    p->raw_y += (-p->vy_body * sinf(rym) + p->vx_body * cosf(rym)) * dt;
    p->raw_yaw = Math_Wrap180(p->raw_yaw + p->wz * dt);
    p->seq++;
}

static void run_mission(uint8_t zone, const int32_t *obs, int32_t obs_cnt)
{
    Map_PlanResult plan;
    Chassis_Ctrl chassis;
    Route_Runner rr;
    Odom_Dev odom;
    Sim_Plant p;
    uint8_t frame[38];

    Map_Init();
    assert(Map_SetStartZone(zone));
    Map_PlanAll(obs, obs_cnt, &plan);
    const Map_StartInfo *prof = Map_GetStartInfo();

    Odom_Init(&odom, ODOM_ODOM1, NULL);
    assert(Chassis_Init(&chassis, NULL));

    memset(&p, 0, sizeof(p));
    p.x = prof->init_x; p.y = prof->init_y; p.yaw = prof->init_yaw;
    p.raw_x = 123.4f; p.raw_y = -456.7f; p.raw_yaw = 42.0f; p.seq = 1;

    uint32_t now_ms = 1000;
    encode_odom1(&p, frame);
    Odom_FeedBytes(&odom, frame, 38, now_ms);
    assert(Odom_AlignZero(&odom, prof->init_x, prof->init_y, prof->init_yaw));
    assert(Route_Start(&rr, &plan, &chassis));

    uint8_t stages_done = 0;
    for (uint32_t step = 0; step < 12000; step++) {
        Odom_Pose pose;
        Chassis_Out out;
        now_ms += 20;
        encode_odom1(&p, frame);
        Odom_FeedBytes(&odom, frame, 38, now_ms);
        assert(Odom_GetPose(&odom, now_ms, ODOM_TIMEOUT_MS, &pose));
        assert(hypotf(pose.x - p.x, pose.y - p.y) < 0.25f);

        Chassis_Update(&chassis, &pose, 0.02f, now_ms, &out);
        assert(out.state != CHASSIS_FAULT);
        step_plant(&p, &chassis.cfg, out.wheel_rpm, 0.02f);
        check_safe(p.x, p.y, p.yaw, step);

        int32_t g = Map_XYToGrid(p.x, p.y, 80.0f);
        for (int32_t i = 0; i < obs_cnt; i++) {
            assert(g != obs[i]);
        }

        Route_Step(&rr, &chassis, &pose);
        assert(rr.state != ROUTE_FAULT);
        if (rr.state == ROUTE_WAIT_ACTION) {
            stages_done++;
            assert(Route_Continue(&rr, &chassis));
        }
        if (rr.state == ROUTE_DONE) {
            break;
        }
    }

    assert(rr.state == ROUTE_DONE && stages_done == STAGE_NUM);
    assert(hypotf(p.x - prof->park_x, p.y - prof->park_y) <= 5.0f);
    assert(fabsf(p.yaw - prof->park_yaw) <= 1.2f);
}

static void run_visual_shift(void)
{
    Map_PlanResult plan;
    Chassis_Ctrl chassis;
    Route_Runner rr;
    Odom_Dev odom;
    Sim_Plant p;
    uint8_t frame[38];

    Map_Init();
    assert(Map_SetStartZone(START_ZONE_2));
    int32_t obs[2] = {3, 17};
    Map_PlanAll(obs, 2, &plan);
    const Map_StartInfo *prof = Map_GetStartInfo();
    Odom_Init(&odom, ODOM_ODOM1, NULL);
    assert(Chassis_Init(&chassis, NULL));

    memset(&p, 0, sizeof(p));
    p.x = prof->init_x; p.y = prof->init_y; p.yaw = prof->init_yaw; p.seq = 1;
    uint32_t now_ms = 0;
    encode_odom1(&p, frame);
    Odom_FeedBytes(&odom, frame, 38, now_ms);
    assert(Odom_AlignZero(&odom, prof->init_x, prof->init_y, prof->init_yaw));
    assert(Route_Start(&rr, &plan, &chassis));

    for (uint32_t step = 0; step < 12000; step++) {
        Odom_Pose pose;
        Chassis_Out out;
        now_ms += 20;
        encode_odom1(&p, frame);
        Odom_FeedBytes(&odom, frame, 38, now_ms);
        assert(Odom_GetPose(&odom, now_ms, ODOM_TIMEOUT_MS, &pose));
        Chassis_Update(&chassis, &pose, 0.02f, now_ms, &out);
        step_plant(&p, &chassis.cfg, out.wheel_rpm, 0.02f);
        check_safe(p.x, p.y, p.yaw, step);
        Route_Step(&rr, &chassis, &pose);
        assert(rr.state != ROUTE_FAULT);

        if (rr.state == ROUTE_WAIT_ACTION) {
            if (rr.done_stage >= 1 && rr.done_stage <= 6) {
                float shift_rpm[4] = {20.0f, 20.0f, 20.0f, 20.0f};
                for (int k = 0; k < 4; k++) {
                    step_plant(&p, &chassis.cfg, shift_rpm, 0.02f);
                    check_safe(p.x, p.y, p.yaw, step);
                }
            }
            assert(Route_Continue(&rr, &chassis));
        }
        if (rr.state == ROUTE_DONE) {
            break;
        }
    }
    assert(rr.state == ROUTE_DONE);
}

static void run_odom_dropout_test(void)
{
    Chassis_Ctrl chassis;
    Odom_Pose pose;
    Chassis_Out out;

    assert(Chassis_Init(&chassis, NULL));
    assert(Chassis_GoToXY(&chassis, 1200.0f, 1200.0f, 0.0f));
    memset(&pose, 0, sizeof(pose));
    pose.x = 300.0f; pose.y = 340.0f; pose.yaw = 0.0f; pose.rx_ms = 1000; pose.valid = true;

    Chassis_Update(&chassis, &pose, 0.02f, 1020, &out);
    assert(out.state == CHASSIS_RUN && fabsf(out.vx) > 1.0f);

    Chassis_Update(&chassis, &pose, 0.02f, 1260, &out);
    assert(out.state == CHASSIS_FAULT && out.fault == CHASSIS_ERR_ODOM);
    assert(out.wheel_rpm[0] == 0.0f && out.wheel_rpm[1] == 0.0f &&
           out.wheel_rpm[2] == 0.0f && out.wheel_rpm[3] == 0.0f);
}

int main(void)
{
    int32_t obs1[2] = {5, 13};
    int32_t obs2[2] = {9, 17};

    run_mission(START_ZONE_1, NULL, 0);
    run_mission(START_ZONE_2, NULL, 0);
    run_mission(START_ZONE_1, obs1, 2);
    run_mission(START_ZONE_2, obs2, 2);
    run_visual_shift();
    run_odom_dropout_test();

    printf("PASS test_closed_loop_sim (START_YAW=%d): 5 full 8-stage runs + SAT forbidden/boundary checks + odom-lost cutoff verified (0 collisions).\n",
           (int)START_YAW_DEG);
    return 0;
}
