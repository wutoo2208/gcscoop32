#ifndef NAV2027_NAV_MISSION_RUNNER_H
#define NAV2027_NAV_MISSION_RUNNER_H

#include <stdint.h>

#include "nav_chassis_ctrl.h"
#include "nav_path_follower.h"
#include "nav_path_plan.h"
#include "odom_protocol.h"
#include "rplidar_s2_grid.h"
#include "task_2027.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    MISSION_STATE_IDLE = 0,
    MISSION_STATE_WAIT_START_KEY,
    MISSION_STATE_WAIT_ODOM,
    MISSION_STATE_RADAR_SCAN,
    MISSION_STATE_PLANNING,
    MISSION_STATE_RUNNING,
    MISSION_STATE_DONE,
    MISSION_STATE_FAULT
} nav_mission_state_t;

typedef enum {
    MISSION_FAULT_NONE = 0,
    MISSION_FAULT_ODOM_TIMEOUT,
    MISSION_FAULT_NO_PATH,
    MISSION_FAULT_FOLLOWER
} nav_mission_fault_t;

/* 工位动作回调：返回 1 表示动作已完成并已收回机构；返回 0 表示继续等待 */
typedef struct {
    uint8_t (*on_stage_action)(uint8_t completed_stage,
                               task2027_mission_t *task_info,
                               void *user_ctx);
    void *user_ctx;
} nav_station_hooks_t;

typedef struct {
    nav_mission_state_t state;
    nav_mission_fault_t fault;
    uint8_t start_zone;
    uint8_t use_radar;
    uint32_t state_enter_ms;

    odom_parser_t odom;
    rplidar_s2_grid_t radar;
    nav_path_plan_result_t plan;
    nav_chassis_ctrl_t chassis;
    nav_path_follower_t follower;
    task2027_mission_t task_info;
    nav_station_hooks_t hooks;

    int32_t detected_grids[NAV_GRID_COUNT];
    int32_t detected_grid_count;
} nav_mission_runner_t;

/* 全局可观测状态（可在 Keil Watch 中直接监视） */
extern nav_mission_runner_t g_nav_mission;

/* 初始化与 20ms 单步推进（供 nav_mission_bench_main 与端到端测试共用） */
void nav_mission_init(nav_mission_runner_t *m, const nav_station_hooks_t *hooks);
void nav_mission_step_20ms(nav_mission_runner_t *m, uint32_t now_ms);

/* STM32 联调与走图验证入口（当 ENABLE_NAV2027_PIPELINE=1 时在 main.c 调用） */
void nav_mission_bench_main(void);

#ifdef __cplusplus
}
#endif

#endif /* NAV2027_NAV_MISSION_RUNNER_H */
