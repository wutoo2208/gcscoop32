#include "nav_mission_runner.h"

#include <stddef.h>
#include <string.h>

#include "nav_config.h"
#include "nav_hw_stm32.h"

nav_mission_runner_t g_nav_mission;

static uint8_t default_stage_action_hook(uint8_t completed_stage,
                                         task2027_mission_t *task_info,
                                         void *user_ctx)
{
    (void)user_ctx;
    if (completed_stage == 0U && task_info != NULL) {
        /* 裸走图试车阶段注入示例任务码，实车接入视觉后由串口收包替换 */
        static const uint16_t demo_groups[4] = {452U, 321U, 254U, 312U};
        if (task2027_parse_groups(demo_groups, task_info) != 0U) {
            char hmi_cmd[64];
            if (task2027_format_hmi_task_code(task_info, "t0.txt",
                                              hmi_cmd, sizeof(hmi_cmd)) > 0) {
                nav_hw_hmi_send_cmd(hmi_cmd);
            }
        }
    }
    return 1U;
}

static void mission_start_radar_scan(nav_mission_runner_t *m, uint32_t now_ms)
{
    rplidar_s2_config_t radar_cfg;
    uint8_t cmd_buf[9];
    uint16_t cmd_len;

    (void)nav_hw_radar_drain_to_parser(NULL, now_ms);
    rplidar_s2_get_default_config(&radar_cfg, m->start_zone);
    rplidar_s2_grid_init(&m->radar, &radar_cfg, now_ms);

    cmd_len = rplidar_s2_build_scan_dense_cmd(cmd_buf);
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
    uint8_t s;
    nav_path_plan_run(m->detected_grids, m->detected_grid_count, &m->plan);
    for (s = 0U; s < NAV_PP_MAX_STAGES; ++s) {
        if (m->plan.ok[s] == 0U) {
            m->fault = MISSION_FAULT_NO_PATH;
            m->state = MISSION_STATE_FAULT;
            nav_hw_chassis_stop_all();
            return;
        }
    }
    if (nav_path_follower_start(&m->follower, &m->plan, &m->chassis) == 0U) {
        m->fault = MISSION_FAULT_FOLLOWER;
        m->state = MISSION_STATE_FAULT;
        nav_hw_chassis_stop_all();
        return;
    }
    nav_hw_chassis_enable_all(1U);
    m->state = MISSION_STATE_RUNNING;
}

void nav_mission_init(nav_mission_runner_t *m, const nav_station_hooks_t *hooks)
{
    odom_backend_t backend = (odom_backend_t)NAV_ODOM_DEFAULT_BACKEND;

    if (m == NULL) {
        return;
    }
    memset(m, 0, sizeof(*m));
    m->use_radar = NAV_RADAR_ENABLED_DEFAULT;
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
    odom_pose_t pose;
    nav_chassis_output_t out;

    if (m == NULL) {
        return;
    }

    (void)nav_hw_odom_drain_to_parser(&m->odom, now_ms);
    if (m->state == MISSION_STATE_RADAR_SCAN) {
        (void)nav_hw_radar_drain_to_parser(&m->radar, now_ms);
    }

    switch (m->state) {
        case MISSION_STATE_WAIT_START_KEY:
            m->start_zone = nav_hw_read_zone_selector();
            (void)nav_path_plan_select_zone(m->start_zone);
            if (nav_hw_wait_or_poll_start_pressed() != 0U) {
                m->state_enter_ms = now_ms;
                m->state = MISSION_STATE_WAIT_ODOM;
            }
            break;

        case MISSION_STATE_WAIT_ODOM:
            if (m->odom.has_raw != 0U) {
                const nav_start_profile_t *prof = nav_path_plan_get_start_profile();
                (void)odom_align_pose(&m->odom,
                                      prof->initial_x_mm,
                                      prof->initial_y_mm,
                                      prof->initial_yaw_deg);
                if (m->use_radar != 0U) {
                    mission_start_radar_scan(m, now_ms);
                } else {
                    m->detected_grid_count = 0;
                    m->state = MISSION_STATE_PLANNING;
                }
            } else if ((uint32_t)(now_ms - m->state_enter_ms) >= NAV_HW_ODOM_WAIT_TIMEOUT_MS) {
                m->fault = MISSION_FAULT_ODOM_TIMEOUT;
                m->state = MISSION_STATE_FAULT;
                nav_hw_chassis_stop_all();
            }
            break;

        case MISSION_STATE_RADAR_SCAN:
            rplidar_s2_grid_check_timeout(&m->radar, now_ms);
            if (rplidar_s2_grid_is_done(&m->radar) != 0U) {
                mission_stop_radar();
                m->detected_grid_count = rplidar_s2_grid_get_result(
                    &m->radar, m->detected_grids, NAV_GRID_COUNT);
                if (m->detected_grid_count < 0) {
                    m->detected_grid_count = 0;
                }
                m->state = MISSION_STATE_PLANNING;
            } else if (rplidar_s2_grid_has_error(&m->radar) != 0U) {
                /* 规则P25：15秒静止判停，扫障超时后安全降级为无新增障碍继续规划发车 */
                mission_stop_radar();
                m->detected_grid_count = 0;
                m->state = MISSION_STATE_PLANNING;
            }
            break;

        case MISSION_STATE_PLANNING:
            mission_run_planning_and_start(m);
            break;

        case MISSION_STATE_RUNNING:
            if (odom_get_pose(&m->odom, now_ms, NAV_ODOM_TIMEOUT_MS, &pose) == 0U) {
                nav_path_follower_stop(&m->follower, &m->chassis);
                m->fault = MISSION_FAULT_ODOM_TIMEOUT;
                m->state = MISSION_STATE_FAULT;
                nav_hw_chassis_stop_all();
                break;
            }

            nav_chassis_update(&m->chassis,
                               &pose,
                               (float)NAV_CHASSIS_CTRL_PERIOD_MS * 0.001f,
                               now_ms,
                               &out);

            if (out.status == NAV_CHASSIS_FAULT) {
                nav_path_follower_stop(&m->follower, &m->chassis);
                m->fault = MISSION_FAULT_FOLLOWER;
                m->state = MISSION_STATE_FAULT;
                nav_hw_chassis_stop_all();
                break;
            }

            nav_hw_chassis_send_wheel_rpm(out.wheel_rpm);
            nav_path_follower_process(&m->follower, &m->chassis, &pose);

            if (m->follower.status == PF_STATUS_WAIT_ACTION) {
                uint8_t action_done = 1U;
                if (m->hooks.on_stage_action != NULL) {
                    action_done = m->hooks.on_stage_action(
                        m->follower.completed_stage,
                        &m->task_info,
                        m->hooks.user_ctx);
                }
                if (action_done != 0U) {
                    (void)nav_path_follower_continue(&m->follower, &m->chassis);
                }
            }

            if (m->follower.status == PF_STATUS_FAULT) {
                m->fault = MISSION_FAULT_FOLLOWER;
                m->state = MISSION_STATE_FAULT;
                nav_hw_chassis_stop_all();
            } else if (m->follower.status == PF_STATUS_DONE) {
                char hmi_cmd[64];
                nav_hw_chassis_stop_all();
                if (task2027_format_hmi_summary(&m->task_info, "t1.txt",
                                                hmi_cmd, sizeof(hmi_cmd)) > 0) {
                    nav_hw_hmi_send_cmd(hmi_cmd);
                }
                m->state = MISSION_STATE_DONE;
            }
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

        /* 扫描与等待阶段尽量高频排干 1Mbps 雷达 DMA 环形缓冲区，防止溢出 */
        if (g_nav_mission.state == MISSION_STATE_RADAR_SCAN) {
            (void)nav_hw_radar_drain_to_parser(&g_nav_mission.radar, now_ms);
        }

        if (nav_hw_consume_ctrl_tick() != 0U) {
            nav_mission_step_20ms(&g_nav_mission, now_ms);
            nav_hw_led_heartbeat(now_ms,
                                 (g_nav_mission.state == MISSION_STATE_FAULT) ? 1U : 0U);
        }
    }
}
