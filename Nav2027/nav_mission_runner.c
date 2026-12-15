#include "nav_mission_runner.h"

#include <stddef.h>
#include <string.h>

#include "nav_config.h"
#include "nav_hw_stm32.h"

#define MISSION_HMI_BUF_SIZE 64

nav_mission_runner_t g_nav_mission;

static bool default_stage_action_hook(uint8_t completed_stage,
                                      task2027_mission_t *task_info,
                                      void *user_ctx)
{
    (void)user_ctx;
    if (completed_stage == NAV_STAGE_TO_QRCODE && task_info != NULL) {
        /* 裸走图试车阶段注入示例任务码，实车接入视觉后由串口收包替换 */
        static const uint16_t demo_groups[4] = {452, 321, 254, 312};
        if (task2027_parse_groups(demo_groups, task_info)) {
            char hmi_cmd[MISSION_HMI_BUF_SIZE];
            if (task2027_format_hmi_task_code(task_info, "t0.txt", hmi_cmd, sizeof(hmi_cmd)) > 0) {
                nav_hw_hmi_send_cmd(hmi_cmd);
            }
        }
    }
    return true;
}

static void mission_enter_fault(nav_mission_runner_t *m, nav_mission_fault_t fault)
{
    m->fault = fault;
    m->state = MISSION_STATE_FAULT;
    nav_hw_chassis_stop_all();
}

static void mission_start_radar_scan(nav_mission_runner_t *m, uint32_t now_ms)
{
    /* 扫描启动前排干串口历史残留字节，避免读到发令前的旧响应 */
    (void)nav_hw_radar_drain_to_parser(NULL, now_ms);

    rplidar_s2_config_t radar_cfg;
    rplidar_s2_get_default_config(&radar_cfg, m->start_zone);
    rplidar_s2_grid_init(&m->radar, &radar_cfg, now_ms);

    uint8_t cmd_buf[9];
    uint16_t cmd_len = rplidar_s2_build_scan_dense_cmd(cmd_buf);
    nav_hw_radar_send_bytes(cmd_buf, cmd_len);
    m->state_enter_ms = now_ms;
    m->state = MISSION_STATE_RADAR_SCAN;
}

static void mission_stop_radar(void)
{
    uint8_t stop_cmd[2];
    uint16_t len = rplidar_s2_build_stop_cmd(stop_cmd);
    nav_hw_radar_send_bytes(stop_cmd, len);
}

static void mission_run_planning_and_start(nav_mission_runner_t *m)
{
    nav_path_plan_run(m->detected_grids, m->detected_grid_count, &m->plan);

    for (int stage = 0; stage < NAV_PP_MAX_STAGES; ++stage) {
        if (!m->plan.ok[stage]) {
            mission_enter_fault(m, MISSION_FAULT_NO_PATH);
            return;
        }
    }

    if (!nav_path_follower_start(&m->follower, &m->plan, &m->chassis)) {
        mission_enter_fault(m, MISSION_FAULT_FOLLOWER);
        return;
    }

    nav_hw_chassis_enable_all(true);
    m->state = MISSION_STATE_RUNNING;
}

static void mission_step_wait_start(nav_mission_runner_t *m, uint32_t now_ms)
{
    m->start_zone = nav_hw_read_zone_selector();
    (void)nav_path_plan_select_zone(m->start_zone);

    if (nav_hw_wait_or_poll_start_pressed()) {
        m->state_enter_ms = now_ms;
        m->state = MISSION_STATE_WAIT_ODOM;
    }
}

static void mission_step_wait_odom(nav_mission_runner_t *m, uint32_t now_ms)
{
    if (m->odom.has_raw) {
        const nav_start_profile_t *prof = nav_path_plan_get_start_profile();
        (void)odom_align_pose(&m->odom,
                              prof->initial_x_mm,
                              prof->initial_y_mm,
                              prof->initial_yaw_deg);
        if (m->use_radar) {
            mission_start_radar_scan(m, now_ms);
        } else {
            m->detected_grid_count = 0;
            m->state = MISSION_STATE_PLANNING;
        }
        return;
    }

    if ((uint32_t)(now_ms - m->state_enter_ms) >= NAV_HW_ODOM_WAIT_TIMEOUT_MS) {
        mission_enter_fault(m, MISSION_FAULT_ODOM_TIMEOUT);
    }
}

static void mission_step_radar_scan(nav_mission_runner_t *m, uint32_t now_ms)
{
    rplidar_s2_grid_check_timeout(&m->radar, now_ms);

    if (rplidar_s2_grid_is_done(&m->radar)) {
        mission_stop_radar();
        m->detected_grid_count = rplidar_s2_grid_get_result(
            &m->radar, m->detected_grids, NAV_GRID_COUNT);
        if (m->detected_grid_count < 0) {
            m->detected_grid_count = 0;
        }
        m->state = MISSION_STATE_PLANNING;
        return;
    }

    if (rplidar_s2_grid_has_error(&m->radar)) {
        /* 规则 P25 规定 15 秒无移动判停；扫障超时后安全降级为无新增障碍继续规划发车 */
        mission_stop_radar();
        m->detected_grid_count = 0;
        m->state = MISSION_STATE_PLANNING;
    }
}

static void mission_step_running(nav_mission_runner_t *m, uint32_t now_ms)
{
    odom_pose_t pose;
    if (!odom_get_pose(&m->odom, now_ms, NAV_ODOM_TIMEOUT_MS, &pose)) {
        nav_path_follower_stop(&m->follower, &m->chassis);
        mission_enter_fault(m, MISSION_FAULT_ODOM_TIMEOUT);
        return;
    }

    nav_chassis_output_t out;
    nav_chassis_update(&m->chassis,
                       &pose,
                       (float)NAV_CHASSIS_CTRL_PERIOD_MS * 0.001f,
                       now_ms,
                       &out);
    if (out.status == NAV_CHASSIS_FAULT) {
        nav_path_follower_stop(&m->follower, &m->chassis);
        mission_enter_fault(m, MISSION_FAULT_FOLLOWER);
        return;
    }

    nav_hw_chassis_send_wheel_rpm(out.wheel_rpm);
    nav_path_follower_process(&m->follower, &m->chassis, &pose);

    if (m->follower.status == PF_STATUS_WAIT_ACTION) {
        bool action_done = true;
        if (m->hooks.on_stage_action != NULL) {
            action_done = m->hooks.on_stage_action(
                m->follower.completed_stage, &m->task_info, m->hooks.user_ctx);
        }
        if (action_done) {
            (void)nav_path_follower_continue(&m->follower, &m->chassis);
        }
    }

    if (m->follower.status == PF_STATUS_FAULT) {
        mission_enter_fault(m, MISSION_FAULT_FOLLOWER);
    } else if (m->follower.status == PF_STATUS_DONE) {
        char hmi_cmd[MISSION_HMI_BUF_SIZE];
        nav_hw_chassis_stop_all();
        if (task2027_format_hmi_summary(&m->task_info, "t1.txt", hmi_cmd, sizeof(hmi_cmd)) > 0) {
            nav_hw_hmi_send_cmd(hmi_cmd);
        }
        m->state = MISSION_STATE_DONE;
    }
}

void nav_mission_init(nav_mission_runner_t *m, const nav_station_hooks_t *hooks)
{
    if (m == NULL) {
        return;
    }

    odom_backend_t backend = (odom_backend_t)NAV_ODOM_DEFAULT_BACKEND;
    memset(m, 0, sizeof(*m));
    m->use_radar = (NAV_RADAR_ENABLED_DEFAULT != 0);
    if (hooks != NULL) {
        m->hooks = *hooks;
    } else {
        m->hooks.on_stage_action = default_stage_action_hook;
    }

    nav_path_plan_init();
    odom_parser_init(&m->odom, backend, NULL);
    (void)nav_chassis_init(&m->chassis, NULL);
    nav_hw_init(backend);

    m->state = MISSION_STATE_WAIT_START_KEY;
    m->state_enter_ms = nav_hw_get_tick_ms();
}

void nav_mission_step_20ms(nav_mission_runner_t *m, uint32_t now_ms)
{
    if (m == NULL) {
        return;
    }

    (void)nav_hw_odom_drain_to_parser(&m->odom, now_ms);
    if (m->state == MISSION_STATE_RADAR_SCAN) {
        (void)nav_hw_radar_drain_to_parser(&m->radar, now_ms);
    }

    switch (m->state) {
        case MISSION_STATE_WAIT_START_KEY:
            mission_step_wait_start(m, now_ms);
            break;

        case MISSION_STATE_WAIT_ODOM:
            mission_step_wait_odom(m, now_ms);
            break;

        case MISSION_STATE_RADAR_SCAN:
            mission_step_radar_scan(m, now_ms);
            break;

        case MISSION_STATE_PLANNING:
            mission_run_planning_and_start(m);
            break;

        case MISSION_STATE_RUNNING:
            mission_step_running(m, now_ms);
            break;

        case MISSION_STATE_DONE:
        case MISSION_STATE_FAULT:
        default:
            break;
    }
}

void nav_mission_bench_main(void)
{
    nav_mission_init(&g_nav_mission, NULL);

    for (;;) {
        uint32_t now_ms = nav_hw_get_tick_ms();

        /* 扫描等待期高频排干 1Mbps 雷达 DMA 环形缓冲区，防止覆盖 */
        if (g_nav_mission.state == MISSION_STATE_RADAR_SCAN) {
            (void)nav_hw_radar_drain_to_parser(&g_nav_mission.radar, now_ms);
        }

        if (nav_hw_consume_ctrl_tick()) {
            nav_mission_step_20ms(&g_nav_mission, now_ms);
            nav_hw_led_heartbeat(now_ms, g_nav_mission.state == MISSION_STATE_FAULT);
        }
    }
}
