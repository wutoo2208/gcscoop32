/* Host-only end-to-end test linking ALL 7 pure-C Nav2027 modules via Board_BSP.h mock.
 * Tests BOTH non-blocking Mission_Step20ms AND sequential blocking Mission_DriveToStage! */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "Board_BSP.h"
#include "Car_Config.h"
#include "Mission_2027.h"

static uint32_t hw_now_ms = 0;
static bool hw_start_btn = false;
static uint8_t hw_zone = START_ZONE_2;
static bool hw_motors_on = false;
static bool hw_lidar_on = false;
static bool hw_lidar_stopped = false;
static bool hw_seq_mode = false;
static float hw_rpm[4];
static char hw_t0[64];
static char hw_t1[64];

static float p_x, p_y, p_yaw, p_vx, p_vy, p_wz;
static float p_rx, p_ry, p_ryaw;
static uint16_t p_seq;

static const float g_obs[2][3] = {
    { 720.0f, 2160.0f, 110.0f}, // grid 9
    {1680.0f, 1200.0f, 110.0f}  // grid 17
};
static uint8_t g_stream[150000];
static uint32_t g_stream_len = 0;
static uint32_t g_stream_pos = 0;

static void step_plant(void)
{
    float dt = 0.02f;
    float mm_per_rpm = (CAR_PI * CAR_WHEEL_DIA) / 60.0f;
    float vx_r = 0.25f * (hw_rpm[0] + hw_rpm[1] + hw_rpm[2] + hw_rpm[3]);
    float vy_r = 0.25f * (-hw_rpm[0] + hw_rpm[1] + hw_rpm[2] - hw_rpm[3]);
    float wz_r = 0.25f * (-hw_rpm[0] + hw_rpm[1] - hw_rpm[2] + hw_rpm[3]);
    p_vx = vx_r * mm_per_rpm;
    p_vy = vy_r * mm_per_rpm;
    p_wz = Math_RadToDeg((wz_r * mm_per_rpm) / CAR_HALF_LW);

    float ym = (p_yaw + 0.5f * p_wz * dt) * (CAR_PI / 180.0f);
    float rym = (p_ryaw + 0.5f * p_wz * dt) * (CAR_PI / 180.0f);
    p_x += (-p_vx * sinf(ym) - p_vy * cosf(ym)) * dt;
    p_y += ( p_vx * cosf(ym) - p_vy * sinf(ym)) * dt;
    p_yaw = Math_Wrap180(p_yaw + p_wz * dt);
    p_rx += (-p_vy * cosf(rym) - p_vx * sinf(rym)) * dt;
    p_ry += (-p_vy * sinf(rym) + p_vx * cosf(rym)) * dt;
    p_ryaw = Math_Wrap180(p_ryaw + p_wz * dt);
    p_seq++;
}

static float raycast(float ox, float oy, float deg)
{
    float rad = deg * (CAR_PI / 180.0f);
    float dx = -sinf(rad);
    float dy = cosf(rad);
    float best = 1e6f;
    if (dx > 1e-5f) { float t = (MAP_SIZE_MM - ox) / dx; if (t > 0 && t < best) best = t; }
    else if (dx < -1e-5f) { float t = -ox / dx; if (t > 0 && t < best) best = t; }
    if (dy > 1e-5f) { float t = (MAP_SIZE_MM - oy) / dy; if (t > 0 && t < best) best = t; }
    else if (dy < -1e-5f) { float t = -oy / dy; if (t > 0 && t < best) best = t; }
    for (int i = 0; i < 2; i++) {
        float fx = ox - g_obs[i][0], fy = oy - g_obs[i][1];
        float b = 2.0f * (fx * dx + fy * dy);
        float c = fx * fx + fy * fy - g_obs[i][2] * g_obs[i][2];
        float disc = b * b - 4.0f * c;
        if (disc >= 0.0f) {
            float t = (-b - sqrtf(disc)) * 0.5f;
            if (t > 20.0f && t < best) best = t;
        }
    }
    return best;
}

static void make_lidar_stream(float ox, float oy, float yaw)
{
    uint8_t desc[7] = {0xA5, 0x5A, 0x54, 0x00, 0x00, 0x40, 0x85};
    g_stream_pos = 0;
    memcpy(g_stream, desc, 7);
    g_stream_len = 7;

    for (uint32_t p = 0; p < 1050 && g_stream_len + 84 < sizeof(g_stream); p++) {
        uint8_t *pkt = &g_stream[g_stream_len];
        float w0 = fmodf((float)p * 5.0f, 360.0f);
        uint16_t q6 = (uint16_t)(w0 * 64.0f + 0.5f) & 0x7FFFU;
        pkt[2] = (uint8_t)(q6 & 0xFFU);
        pkt[3] = (uint8_t)(((q6 >> 8) & 0x7FU) | (p == 0 ? 0x80U : 0x00U));
        for (int k = 0; k < 40; k++) {
            float ang = fmodf(w0 + (5.0f * (float)k) / 40.0f, 360.0f);
            float d = raycast(ox, oy, yaw + LIDAR_OFFSET_YAW + LIDAR_ANGLE_SIGN * ang);
            uint16_t dm = (d > 10000.0f) ? 0 : (uint16_t)(d + 0.5f);
            Math_WriteU16LE(&pkt[4 + 2 * k], dm);
        }
        uint8_t chk = 0;
        for (int k = 2; k < 84; k++) chk ^= pkt[k];
        pkt[0] = (uint8_t)(0xA0U | (chk & 0x0FU));
        pkt[1] = (uint8_t)(0x50U | ((chk >> 4) & 0x0FU));
        g_stream_len += 84;
    }
}

void BSP_NavInit(Odom_Type t) { (void)t; }
uint32_t BSP_GetMs(void) { return hw_now_ms; }
bool BSP_TakeTick20ms(void)
{
    if (hw_seq_mode) {
        if (g_mission.state == MISSION_RUNNING) {
            step_plant();
        }
        hw_now_ms += 20;
    }
    return true;
}
bool BSP_IsStartPressed(void) { return hw_start_btn; }
uint8_t BSP_ReadZoneSwitch(void) { return hw_zone; }

void BSP_LidarSend(const uint8_t *data, uint16_t len)
{
    if (len == 9 && data[0] == 0xA5 && data[1] == 0x82) {
        hw_lidar_on = true;
        make_lidar_stream(p_x, p_y, p_yaw);
    } else if (len == 2 && data[0] == 0xA5 && data[1] == 0x25) {
        hw_lidar_stopped = true;
    }
}

uint16_t BSP_LidarRead(Lidar_Dev *lidar, uint32_t now_ms)
{
    if (lidar == NULL || !hw_lidar_on || g_stream_pos >= g_stream_len) return 0;
    uint32_t rem = g_stream_len - g_stream_pos;
    uint16_t chunk = (rem > 1500) ? 1500 : (uint16_t)rem;
    Lidar_FeedBytes(lidar, &g_stream[g_stream_pos], chunk, now_ms);
    g_stream_pos += chunk;
    return chunk;
}

void BSP_OdomSend(const uint8_t *data, uint16_t len) { (void)data; (void)len; }

uint16_t BSP_OdomRead(Odom_Dev *odom, uint32_t now_ms)
{
    if (odom == NULL) return 0;
    uint8_t frame[38] = {0};
    frame[0] = 0xAA; frame[1] = 0x55; frame[2] = 0x02; frame[3] = 0x01; frame[4] = 30;
    Math_WriteU16LE(&frame[5], p_seq);
    Math_WriteU32LE(&frame[7],  (uint32_t)(int32_t)(p_rx * 100.0f));
    Math_WriteU32LE(&frame[11], (uint32_t)(int32_t)(p_ry * 100.0f));
    Math_WriteU32LE(&frame[15], (uint32_t)(int32_t)(p_ryaw * 1000.0f));
    Math_WriteU32LE(&frame[19], (uint32_t)(int32_t)(-p_vy * 1000.0f));
    Math_WriteU32LE(&frame[23], (uint32_t)(int32_t)(p_vx * 1000.0f));
    Math_WriteU16LE(&frame[35], Odom_CalcCrc16(&frame[2], 33));
    frame[37] = 0xA5;
    Odom_FeedBytes(odom, frame, 38, now_ms);
    return 38;
}

void BSP_MotorEnable(bool enable) { hw_motors_on = enable; }
void BSP_MotorSetRpm(const float rpm[WHEEL_NUM]) { memcpy(hw_rpm, rpm, sizeof(hw_rpm)); }
void BSP_MotorStop(void) { memset(hw_rpm, 0, sizeof(hw_rpm)); }

void BSP_ScreenSend(const char *cmd)
{
    if (strncmp(cmd, "t0.txt", 6) == 0) {
        strncpy(hw_t0, cmd, sizeof(hw_t0) - 1); hw_t0[sizeof(hw_t0) - 1] = '\0';
    } else if (strncmp(cmd, "t1.txt", 6) == 0) {
        strncpy(hw_t1, cmd, sizeof(hw_t1) - 1); hw_t1[sizeof(hw_t1) - 1] = '\0';
    }
}

void BSP_LedHeartbeat(uint32_t now_ms, bool is_fault) { (void)now_ms; (void)is_fault; }

static void reset_sim(void)
{
    hw_now_ms = 0; hw_start_btn = false; hw_motors_on = false;
    hw_lidar_on = false; hw_lidar_stopped = false;
    memset(hw_rpm, 0, sizeof(hw_rpm));
    memset(hw_t0, 0, sizeof(hw_t0));
    memset(hw_t1, 0, sizeof(hw_t1));
    p_x = ZONE2_INIT_X; p_y = ZONE2_INIT_Y; p_yaw = (float)START_YAW_DEG;
    p_vx = p_vy = p_wz = 0.0f;
    p_rx = -88.0f; p_ry = 212.0f; p_ryaw = 15.0f; p_seq = 1;
}

static bool e2e_hook(uint8_t stage, Task_Info *task, void *ctx)
{
    (void)ctx;
    if (stage == 0) {
        char cmd[64];
        assert(Task_ParseStr("452+321+254+312", task));
        assert(Task_FormatScreenCode(task, "t0.txt", cmd, sizeof(cmd)) > 0);
        BSP_ScreenSend(cmd);
    } else if (stage >= 1 && stage <= 6) {
        Task_AddGrab(task, true);
        Task_AddPlace(task, true);
    }
    return true;
}

static void test_nonblocking_step_api(void)
{
    reset_sim();
    hw_seq_mode = false;
    Mission_Hooks hooks = {e2e_hook, NULL};
    Mission_Init(&g_mission, &hooks);
    assert(g_mission.state == MISSION_WAIT_START);

    hw_now_ms += 20;
    Mission_Step20ms(&g_mission, hw_now_ms);
    assert(g_mission.state == MISSION_WAIT_START);

    hw_start_btn = true;
    for (int step = 0; step < 12000; step++) {
        hw_now_ms += 20;
        Mission_Step20ms(&g_mission, hw_now_ms);
        assert(g_mission.state != MISSION_FAULT);
        if (g_mission.state == MISSION_RUNNING) {
            step_plant();
        }
        if (g_mission.state == MISSION_DONE) {
            break;
        }
    }
    assert(g_mission.state == MISSION_DONE && hw_lidar_on && hw_lidar_stopped && hw_motors_on);
    assert(g_mission.obs_cnt == 2 && g_mission.obs_grids[0] == 9 && g_mission.obs_grids[1] == 17);
    assert(strcmp(hw_t0, "t0.txt=\"452+321+\\r254+312\"") == 0);
    assert(strcmp(hw_t1, "t1.txt=\"GRAB:6/6\\rPLACE:6/6\"") == 0);
    assert(hypotf(p_x - ZONE2_PARK_X, p_y - ZONE2_PARK_Y) < 5.0f);
    assert(fabsf(p_yaw - ZONE2_PARK_YAW) < 1.2f);
}

static void test_sequential_script_api(void)
{
    reset_sim();
    hw_seq_mode = true;
    hw_start_btn = true;

    Mission_Init(&g_mission, NULL);
    assert(Mission_WaitStartAndAlign(&g_mission));
    assert(Mission_ScanAndPlan(&g_mission));

    assert(Mission_DriveToStage(&g_mission, STAGE_QRCODE));
    assert(Task_ParseStr("452+321+254+312", &g_mission.task));
    assert(Mission_DriveToStage(&g_mission, STAGE_RAW_1));   Task_AddGrab(&g_mission.task, true);
    assert(Mission_DriveToStage(&g_mission, STAGE_PROC_1));  Task_AddPlace(&g_mission.task, true);
    assert(Mission_DriveToStage(&g_mission, STAGE_SAVE_1));  Task_AddPlace(&g_mission.task, true);
    assert(Mission_DriveToStage(&g_mission, STAGE_RAW_2));   Task_AddGrab(&g_mission.task, true);
    assert(Mission_DriveToStage(&g_mission, STAGE_PROC_2));  Task_AddPlace(&g_mission.task, true);
    assert(Mission_DriveToStage(&g_mission, STAGE_SAVE_2));  Task_AddPlace(&g_mission.task, true);
    assert(Mission_DriveToStage(&g_mission, STAGE_GO_HOME));

    assert(g_mission.state == MISSION_DONE);
    assert(g_mission.obs_cnt == 2 && g_mission.obs_grids[0] == 9 && g_mission.obs_grids[1] == 17);
    assert(hypotf(p_x - ZONE2_PARK_X, p_y - ZONE2_PARK_Y) < 5.0f);
    assert(fabsf(p_yaw - ZONE2_PARK_YAW) < 1.2f);
}

int main(void)
{
    test_nonblocking_step_api();
    test_sequential_script_api();
    printf("PASS test_mission_runner_e2e (START_YAW=%d): Both non-blocking Mission_Step20ms and sequential Mission_DriveToStage completed cleanly.\n",
           (int)START_YAW_DEG);
    return 0;
}
