#ifndef NAV2027_NAV_PATH_FOLLOWER_H
#define NAV2027_NAV_PATH_FOLLOWER_H

#include <stdbool.h>
#include <stdint.h>

#include "nav_chassis_ctrl.h"
#include "nav_common.h"
#include "nav_path_plan.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * ============================================================================
 * 8 段非阻塞路径跟踪状态流转图
 * ============================================================================
 *  IDLE
 *   |  start()
 *   v
 *  START_EXIT_MOVING --(到达通道入口)--> [按规划逐边巡航]:
 *                                            +-- 已对齐边方向 --> MOVING_FORWARD
 *                                            +-- 未对齐边方向 --> TURNING -> MOVING_FORWARD
 *                                                  |
 *                                    (本段最后一条边走完)
 *                                    /                     \
 *                      [第0~6段: 工位动作]              [第7段: 终局回库]
 *                            v                               v
 *                      DOCKING_TURN                     PARKING_TURN
 *                            v                               v
 *                      WAIT_ACTION  <------------------ PARKING_MOVING
 *                            |
 *                continue() 调用
 *                /             \
 *        [原料/加工/暂存]     [扫码区/无退库点]
 *               v                    v
 *          EXIT_MOVING          STAGE_READY
 *               \                    /
 *                +-----> 下一段 <---+    (第7段结束后进入 DONE)
 * ============================================================================
 */

/** 路径跟踪状态机枚举 */
typedef enum {
    PF_STATUS_IDLE = 0,
    PF_STATUS_START_EXIT_MOVING,    /* 保持起停摆车航向全向移出蓝块到安全点 */
    PF_STATUS_TURNING,              /* 节点处原地旋转对准下一条边 */
    PF_STATUS_MOVING_FORWARD,       /* 沿边高速驶向下一节点 */
    PF_STATUS_DOCKING_TURN,         /* 工位前转向到对接作业朝向 */
    PF_STATUS_WAIT_ACTION,          /* 停稳等待上层执行扫码/抓放动作 */
    PF_STATUS_EXIT_MOVING,          /* 动作结束后保持作业航向全向退回安全通道点 */
    PF_STATUS_STAGE_READY,          /* 无离站移动阶段（如扫码后）就绪并派发下一段 */
    PF_STATUS_PARKING_TURN,         /* 回库前在安全点严格转正为停车朝向 */
    PF_STATUS_PARKING_MOVING,       /* 保持停车朝向低速全向直入启停区中心 */
    PF_STATUS_DONE,
    PF_STATUS_FAULT
} nav_pf_status_t;

/** 路径跟踪故障原因 */
typedef enum {
    PF_FAULT_NONE = 0,
    PF_FAULT_BAD_PLAN,
    PF_FAULT_BAD_EDGE,
    PF_FAULT_CHASSIS
} nav_pf_fault_t;

/** 路径跟踪状态机上下文 */
typedef struct {
    nav_path_plan_result_t plan;
    nav_start_profile_t start_profile;

    nav_pf_status_t status;
    nav_pf_fault_t fault;
    uint8_t stage_index;
    uint8_t edge_index;
    uint8_t completed_stage;        /* 见 nav_stage_id_t，初始值为 NAV_STAGE_NONE */
    bool startup_exit_done;
    bool turn_skipped;
    int32_t signed_edge;

    uint16_t completed_waypoints;
    uint16_t total_waypoints;
    uint16_t skipped_turns;

    float target_x_mm;
    float target_y_mm;
    float target_yaw_deg;
} nav_path_follower_t;

/**
 * @brief  校验 A* 8 段规划合法性与当前选区一致性，并启动出库过渡动作。
 * @param  pf      非空跟踪器指针。
 * @param  plan    非空 A* 规划输出。
 * @param  chassis 非空已初始化的底盘控制器指针。
 * @return true 启动成功并进入 START_EXIT_MOVING；false 规划非法或底盘异常。
 * @note   非阻塞。
 */
bool nav_path_follower_start(nav_path_follower_t *pf,
                             const nav_path_plan_result_t *plan,
                             nav_chassis_ctrl_t *chassis);

/**
 * @brief  非阻塞推进路径跟踪状态机（每 20ms 在 nav_chassis_update 之后调用）。
 * @param  pf      非空跟踪器指针。
 * @param  chassis 非空底盘控制器指针。
 * @param  pose    当前里程计世界位姿。
 * @note   非阻塞；处于 WAIT_ACTION / DONE / IDLE / FAULT 时自动空转等待。
 */
void nav_path_follower_process(nav_path_follower_t *pf,
                               nav_chassis_ctrl_t *chassis,
                               const odom_pose_t *pose);

/**
 * @brief  上层动作回调完成后调用，触发工位全向退回安全点或切换到下一段。
 * @param  pf      非空跟踪器指针（当前须处于 PF_STATUS_WAIT_ACTION）。
 * @param  chassis 非空底盘控制器指针。
 * @return true 受理并切向下一段或 DONE；false 状态不符或底盘启动失败。
 * @note   非阻塞。
 */
bool nav_path_follower_continue(nav_path_follower_t *pf,
                                nav_chassis_ctrl_t *chassis);

/**
 * @brief  紧急停机并清零路径跟踪状态机。
 * @param  pf      跟踪器指针。
 * @param  chassis 底盘控制器指针。
 * @note   非阻塞。
 */
void nav_path_follower_stop(nav_path_follower_t *pf,
                            nav_chassis_ctrl_t *chassis);

#ifdef __cplusplus
}
#endif

#endif /* NAV2027_NAV_PATH_FOLLOWER_H */
