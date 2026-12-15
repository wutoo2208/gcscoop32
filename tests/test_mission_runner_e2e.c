/* Host-only end-to-end integration test linking ALL 7 pure-C Nav2027 modules via nav_hw_stm32.h mock. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "nav_config.h"
#include "nav_hw_stm32.h"
#include "nav_mission_runner.h"

/* ---------------- 虚拟硬件桩与 2D 物理场 ---------------- */
static uint32_t hw_now_ms = 0U;
static uint8_t hw_start_btn = 0U;
static uint8_t hw_zone_dip = NAV_START_ZONE_2;
static uint8_t hw_motors_enabled = 0U;
static uint8_t hw_radar_scan_started = 0U;
static uint8_t hw_radar_stopped = 0U;
static float hw_cmd_rpm[4];
static char hw_last_hmi_t0[64];
static char hw_last_hmi_t1[64];

static float p_x, p_y, p_yaw, p_vx, p_vy, p_wz;
static float p_raw_x, p_raw_y, p_raw_yaw;
static uint16_t p_seq;

/* 在测试场摆放 2 个真实障碍柱：grid 9 (edge 5) 和 grid 17 (edge 9) */
static const float g_obs_xy[2][3] = {
    { 720.0f, 2160.0f, 110.0f }, /* grid 9 */
    {1680.0f, 1200.0f, 110.0f }  /* grid 17 */
};

static uint8_t g_radar_stream[150000];
static uint32_t g_radar_stream_len = 0U;
static uint32_t g_radar_stream_pos = 0U;

static void write_i32_le(uint8_t *p, int32_t v)
{
    uint32_t u = (uint32_t)v;
    p[0] = (uint8_t)(u & 0xFFU);
    p[1] = (uint8_t)((u >> 8) & 0xFFU);
    p[2] = (uint8_t)((u >> 16) & 0xFFU);
    p[3] = (uint8_t)((u >> 24) & 0xFFU);
}

static float raycast(float ox, float oy, float ray_world_deg)
{
    float rad = ray_world_deg * (NAV_PI_F / 180.0f);
    float dx = -sinf(rad);
    float dy = cosf(rad);
    float best_t = 1e6f;
    size_t i;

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
    for (i = 0U; i < 2U; ++i) {
        float fx = ox - g_obs_xy[i][0];
        float fy = oy - g_obs_xy[i][1];
        float b = 2.0f * (fx * dx + fy * dy);
        float c = fx * fx + fy * fy - g_obs_xy[i][2] * g_obs_xy[i][2];
        float disc = b * b - 4.0f * c;
        if (disc >= 0.0f) {
            float t = (-b - sqrtf(disc)) * 0.5f;
            if (t > 20.0f && t < best_t) best_t = t;
        }
    }
    return best_t;
}

static void generate_dense_radar_stream(float ox, float oy, float robot_yaw)
{
    uint8_t desc[7] = {0xA5U, 0x5AU, 0x54U, 0x00U, 0x00U, 0x40U, 0x85U};
    uint32_t pkt_idx;
    g_radar_stream_len = 0U;
    g_radar_stream_pos = 0U;
    memcpy(g_radar_stream, desc, 7U);
    g_radar_stream_len = 7U;

    for (pkt_idx = 0U; pkt_idx < 1050U && g_radar_stream_len + 84U < sizeof(g_radar_stream); ++pkt_idx) {
        uint8_t *pkt = &g_radar_stream[g_radar_stream_len];
        float w_start = fmodf((float)pkt_idx * 5.0f, 360.0f);
        uint16_t q6 = (uint16_t)(w_start * 64.0f + 0.5f) & 0x7FFFU;
        uint8_t chk = 0U;
        uint16_t k;

        pkt[2] = (uint8_t)(q6 & 0xFFU);
        pkt[3] = (uint8_t)(((q6 >> 8) & 0x7FU) | (pkt_idx == 0U ? 0x80U : 0x00U));
        for (k = 0U; k < 40U; ++k) {
            float ang = fmodf(w_start + (5.0f * (float)k) / 40.0f, 360.0f);
            float wray = robot_yaw + NAV_RADAR_YAW_OFFSET_DEG + NAV_RADAR_ANGLE_SIGN * ang;
            float d = raycast(ox, oy, wray);
            uint16_t dm = (d > 10000.0f) ? 0U : (uint16_t)(d + 0.5f);
            pkt[4U + 2U * k] = (uint8_t)(dm & 0xFFU);
            pkt[5U + 2U * k] = (uint8_t)((dm >> 8) & 0xFFU);
        }
        for (k = 2U; k < 84U; ++k) chk ^= pkt[k];
        pkt[0] = (uint8_t)(0xA0U | (chk & 0x0FU));
        pkt[1] = (uint8_t)(0x50U | ((chk >> 4) & 0x0FU));
        g_radar_stream_len += 84U;
    }
}

void nav_hw_init(odom_backend_t odom_backend) { (void)odom_backend; }
uint32_t nav_hw_get_tick_ms(void) { return hw_now_ms; }
uint8_t nav_hw_consume_ctrl_tick(void) { return 1U; }
uint8_t nav_hw_wait_or_poll_start_pressed(void) { return hw_start_btn; }
uint8_t nav_hw_read_zone_selector(void) { return hw_zone_dip; }

void nav_hw_radar_send_bytes(const uint8_t *data, uint16_t len)
{
    if (len == 9U && data[0] == 0xA5U && data[1] == 0x82U) {
        hw_radar_scan_started = 1U;
        generate_dense_radar_stream(p_x, p_y, p_yaw);
    } else if (len == 2U && data[0] == 0xA5U && data[1] == 0x25U) {
        hw_radar_stopped = 1U;
    }
}

uint16_t nav_hw_radar_drain_to_parser(rplidar_s2_grid_t *grid, uint32_t now_ms)
{
    if (grid == NULL || hw_radar_scan_started == 0U || g_radar_stream_pos >= g_radar_stream_len) {
        return 0U;
    }
    uint32_t remain = g_radar_stream_len - g_radar_stream_pos;
    uint16_t chunk = (remain > 1500U) ? 1500U : (uint16_t)remain;
    rplidar_s2_grid_feed_bytes(grid, &g_radar_stream[g_radar_stream_pos], chunk, now_ms);
    g_radar_stream_pos += chunk;
    return chunk;
}

void nav_hw_odom_send_bytes(const uint8_t *data, uint16_t len) { (void)data; (void)len; }

uint16_t nav_hw_odom_drain_to_parser(odom_parser_t *odom, uint32_t now_ms)
{
    uint8_t frame[38];
    uint16_t crc;
    if (odom == NULL) return 0U;
    memset(frame, 0, sizeof(frame));
    frame[0] = 0xAAU; frame[1] = 0x55U; frame[2] = 0x02U; frame[3] = 0x01U; frame[4] = 30U;
    frame[5] = (uint8_t)(p_seq & 0xFFU); frame[6] = (uint8_t)((p_seq >> 8) & 0xFFU);
    write_i32_le(&frame[7],  (int32_t)(p_raw_x * 100.0f));
    write_i32_le(&frame[11], (int32_t)(p_raw_y * 100.0f));
    write_i32_le(&frame[15], (int32_t)(p_raw_yaw * 1000.0f));
    write_i32_le(&frame[19], (int32_t)(-p_vy * 1000.0f));
    write_i32_le(&frame[23], (int32_t)(p_vx * 1000.0f));
    crc = odom_crc16_ccitt_false(&frame[2], 33U);
    frame[35] = (uint8_t)(crc & 0xFFU);
    frame[36] = (uint8_t)((crc >> 8) & 0xFFU);
    frame[37] = 0xA5U;
    odom_parser_feed_bytes(odom, frame, 38U, now_ms);
    return 38U;
}

void nav_hw_chassis_enable_all(uint8_t enable) { hw_motors_enabled = enable; }
void nav_hw_chassis_send_wheel_rpm(const float wheel_rpm[4]) { memcpy(hw_cmd_rpm, wheel_rpm, sizeof(hw_cmd_rpm)); }
void nav_hw_chassis_stop_all(void) { memset(hw_cmd_rpm, 0, sizeof(hw_cmd_rpm)); }

void nav_hw_hmi_send_cmd(const char *ascii_cmd)
{
    if (strncmp(ascii_cmd, "t0.txt", 6) == 0) {
        strncpy(hw_last_hmi_t0, ascii_cmd, sizeof(hw_last_hmi_t0) - 1U);
        hw_last_hmi_t0[sizeof(hw_last_hmi_t0) - 1U] = '\0';
    } else if (strncmp(ascii_cmd, "t1.txt", 6) == 0) {
        strncpy(hw_last_hmi_t1, ascii_cmd, sizeof(hw_last_hmi_t1) - 1U);
        hw_last_hmi_t1[sizeof(hw_last_hmi_t1) - 1U] = '\0';
    }
}

void nav_hw_led_heartbeat(uint32_t now_ms, uint8_t fault_flag) { (void)now_ms; (void)fault_flag; }

static uint8_t e2e_station_hook(uint8_t completed_stage,
                                task2027_mission_t *task_info,
                                void *user_ctx)
{
    (void)user_ctx;
    if (completed_stage == 0U) {
        char cmd[64];
        assert(task2027_parse_qr_string("452+321+254+312", task_info) == 1U);
        assert(task2027_format_hmi_task_code(task_info, "t0.txt", cmd, sizeof(cmd)) > 0);
        nav_hw_hmi_send_cmd(cmd);
    } else if (completed_stage >= 1U && completed_stage <= 6U) {
        task2027_record_grab(task_info, 1U);
        task2027_record_place(task_info, 1U);
    }
    return 1U;
}

static void sim_step_plant(void)
{
    float dt_s = 0.02f;
    float mm_per_rpm = (NAV_PI_F * NAV_CHASSIS_WHEEL_DIAMETER_MM) / 60.0f;
    float vx_rpm = 0.25f * (hw_cmd_rpm[0] + hw_cmd_rpm[1] + hw_cmd_rpm[2] + hw_cmd_rpm[3]);
    float vy_rpm = 0.25f * (-hw_cmd_rpm[0] + hw_cmd_rpm[1] + hw_cmd_rpm[2] - hw_cmd_rpm[3]);
    float wz_rpm = 0.25f * (-hw_cmd_rpm[0] + hw_cmd_rpm[1] - hw_cmd_rpm[2] + hw_cmd_rpm[3]);
    p_vx = vx_rpm * mm_per_rpm;
    p_vy = vy_rpm * mm_per_rpm;
    p_wz = ((wz_rpm * mm_per_rpm) / NAV_CHASSIS_HALF_L_PLUS_W_MM) * (180.0f / NAV_PI_F);
    {
        float ym = (p_yaw + 0.5f * p_wz * dt_s) * (NAV_PI_F / 180.0f);
        float rym = (p_raw_yaw + 0.5f * p_wz * dt_s) * (NAV_PI_F / 180.0f);
        p_x += (-p_vx * sinf(ym) - p_vy * cosf(ym)) * dt_s;
        p_y += ( p_vx * cosf(ym) - p_vy * sinf(ym)) * dt_s;
        p_yaw += p_wz * dt_s;
        p_raw_x += (-p_vy * cosf(rym) - p_vx * sinf(rym)) * dt_s;
        p_raw_y += (-p_vy * sinf(rym) + p_vx * cosf(rym)) * dt_s;
        p_raw_yaw += p_wz * dt_s;
        while (p_yaw > 180.0f) p_yaw -= 360.0f;
        while (p_yaw <= -180.0f) p_yaw += 360.0f;
        while (p_raw_yaw > 180.0f) p_raw_yaw -= 360.0f;
        while (p_raw_yaw <= -180.0f) p_raw_yaw += 360.0f;
        p_seq++;
    }
}

int main(void)
{
    nav_station_hooks_t hooks = { e2e_station_hook, NULL };
    uint32_t step;

    hw_now_ms = 0U;
    p_x = NAV_ZONE2_INIT_X_MM;
    p_y = NAV_ZONE2_INIT_Y_MM;
    p_yaw = (float)NAV_START_YAW_DEG;
    p_raw_x = -88.0f;
    p_raw_y = 212.0f;
    p_raw_yaw = 15.0f;
    p_seq = 1U;

    nav_mission_init(&g_nav_mission, &hooks);
    assert(g_nav_mission.state == MISSION_STATE_WAIT_START_KEY);

    /* 按下唯一启动键 */
    hw_now_ms += 20U;
    nav_mission_step_20ms(&g_nav_mission, hw_now_ms);
    assert(g_nav_mission.state == MISSION_STATE_WAIT_START_KEY);

    hw_start_btn = 1U;
    for (step = 0U; step < 12000U; ++step) {
        hw_now_ms += 20U;
        nav_mission_step_20ms(&g_nav_mission, hw_now_ms);
        assert(g_nav_mission.state != MISSION_STATE_FAULT);
        if (g_nav_mission.state == MISSION_STATE_RUNNING) {
            sim_step_plant();
        }
        if (g_nav_mission.state == MISSION_STATE_DONE) {
            break;
        }
    }

    assert(g_nav_mission.state == MISSION_STATE_DONE);
    assert(hw_radar_scan_started == 1U && hw_radar_stopped == 1U);
    assert(hw_motors_enabled == 1U);
    assert(g_nav_mission.detected_grid_count == 2);
    assert(g_nav_mission.detected_grids[0] == 9 && g_nav_mission.detected_grids[1] == 17);
    assert(strcmp(hw_last_hmi_t0, "t0.txt=\"452+321+\\r254+312\"") == 0);
    assert(strcmp(hw_last_hmi_t1, "t1.txt=\"GRAB:6/6\\rPLACE:6/6\"") == 0);
    assert(hypotf(p_x - NAV_ZONE2_PARK_X_MM, p_y - NAV_ZONE2_PARK_Y_MM) < 5.0f);
    assert(fabsf(p_yaw - NAV_ZONE2_PARK_YAW_DEG) < 1.2f);

    printf("PASS test_mission_runner_e2e: Full Zone-2 mission from Start key -> Odom -> S2 DenseBoost (grids 9,17) -> A* -> QR -> HMI -> Park completed cleanly.\n");
    return 0;
}
