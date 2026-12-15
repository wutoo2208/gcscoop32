#ifndef NAV2027_NAV_MISSION_RUNNER_H
#define NAV2027_NAV_MISSION_RUNNER_H

#include <stdbool.h>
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

/*
 * ============================================================================
 * 整车任务顶层调度状态机
 * ============================================================================
 *  WAIT_START_KEY --(唯一启动键确认)--> WAIT_ODOM --(对齐起步坐标)-->
 *       |                                                                |
 *       |                                      [use_radar==true] --> RADAR_SCAN
 *       |                                      [use_radar==false]        |
 *       |                                                +--> PLANNING <-+
 *       |                                                        |
 *       v                                                        v
 *     FAULT <---(超时/无路径/控制器异常)------------------- RUNNING ---> DONE
 * ============================================================================
 */

/** 顶层任务调度状态 */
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

/** 顶层故障原因 */
typedef enum {
    MISSION_FAULT_NONE = 0,
    MISSION_FAULT_ODOM_TIMEOUT,
    MISSION_FAULT_NO_PATH,
    MISSION_FAULT_FOLLOWER
} nav_mission_fault_t;

/** 工位动作回调：返回 true 表示动作已完成并已收回机构；返回 false 表示继续等待 */
typedef struct {
    bool (*on_stage_action)(uint8_t completed_stage,
                            task2027_mission_t *task_info,
                            void *user_ctx);
    void *user_ctx;
} nav_station_hooks_t;

/** 整车任务可观测上下文 */
typedef struct {
    nav_mission_state_t state;
    nav_mission_fault_t fault;
    uint8_t start_zone;
    bool use_radar;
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

/** 全局可观测状态（供 Keil Watch 窗口直接监视里程计、栅格与规划状态） */
extern nav_mission_runner_t g_nav_mission;

/**
 * @brief  初始化顶层任务调度器、路径图、里程计解析器、底盘控制器及板级外设。
 * @param  m     非空调度上下文指针。
 * @param  hooks 工位视觉/机械臂动作钩子；传 NULL 时使用默认试车演示回调。
 * @note   非阻塞；须在调用周期步进函数前执行一次。
 */
void nav_mission_init(nav_mission_runner_t *m, const nav_station_hooks_t *hooks);

/**
 * @brief  按 20ms 节拍推进一次全流程状态机（收包 -> 扫障/规划 -> 闭环走图 -> HMI 汇报）。
 * @param  m      非空调度上下文指针。
 * @param  now_ms 当前系统毫秒时钟。
 * @note   非阻塞；供实车硬件循环与主机端端到端仿真共同调用。
 */
void nav_mission_step_20ms(nav_mission_runner_t *m, uint32_t now_ms);

/**
 * @brief  STM32 Nav2027Bench 目标主运行循环入口（当 ENABLE_NAV2027_PIPELINE=1 时在 main.c 调用）。
 * @note   阻塞式系统主循环（不返回）。
 */
void nav_mission_bench_main(void);

#ifdef __cplusplus
}
#endif

#endif /* NAV2027_NAV_MISSION_RUNNER_H */
