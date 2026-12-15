#ifndef NAV2027_NAV_PATH_FOLLOWER_H
#define NAV2027_NAV_PATH_FOLLOWER_H

#include <stdint.h>

#include "nav_chassis_ctrl.h"
#include "nav_path_plan.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    PF_STATUS_IDLE = 0,
    PF_STATUS_START_EXIT_MOVING,    /* 保持起停摆车航向全向移出蓝块到安全点 */
    PF_STATUS_TURNING,              /* 节点处原地旋转对准下一条边 */
    PF_STATUS_MOVING_FORWARD,       /* 沿边高速驶向下一节点 */
    PF_STATUS_DOCKING_TURN,         /* 工位前转向到对接作业朝向 */
    PF_STATUS_WAIT_ACTION,          /* 停稳等待上层执行扫码/抓放动作 */
    PF_STATUS_EXIT_MOVING,          /* 动作结束后保持作业航向全向退回安全通道点 */
    PF_STATUS_STAGE_READY,          /* 无离站移动的阶段（如扫码后）就绪并派发下一段 */
    PF_STATUS_PARKING_TURN,         /* 回库前在安全点严格转正为停车朝向 */
    PF_STATUS_PARKING_MOVING,       /* 保持停车朝向低速全向直入启停区中心 */
    PF_STATUS_DONE,
    PF_STATUS_FAULT
} nav_pf_status_t;

typedef enum {
    PF_FAULT_NONE = 0,
    PF_FAULT_BAD_PLAN,
    PF_FAULT_BAD_EDGE,
    PF_FAULT_CHASSIS
} nav_pf_fault_t;

typedef struct {
    nav_path_plan_result_t plan;
    nav_start_profile_t start_profile;

    nav_pf_status_t status;
    nav_pf_fault_t fault;
    uint8_t stage_index;
    uint8_t edge_index;
    uint8_t completed_stage;
    uint8_t startup_exit_done;
    uint8_t turn_skipped;
    int32_t signed_edge;

    uint16_t completed_waypoints;
    uint16_t total_waypoints;
    uint16_t skipped_turns;

    float target_x_mm;
    float target_y_mm;
    float target_yaw_deg;
} nav_path_follower_t;

/* 启动 8 段路径执行（校验规划合法性与选区一致性） */
uint8_t nav_path_follower_start(nav_path_follower_t *pf,
                                const nav_path_plan_result_t *plan,
                                nav_chassis_ctrl_t *chassis);

/*
 * 主推进函数（非阻塞）：
 * 当 chassis 尚未进入 FAULT 且不在 WAIT_ACTION 时推进状态机。
 */
void nav_path_follower_process(nav_path_follower_t *pf,
                               nav_chassis_ctrl_t *chassis,
                               const odom_pose_t *pose);

/* 工位动作完成后调用：全向退回安全通道点，再进入下一段（第7段直接结束） */
uint8_t nav_path_follower_continue(nav_path_follower_t *pf,
                                   nav_chassis_ctrl_t *chassis);

/* 紧急停止 */
void nav_path_follower_stop(nav_path_follower_t *pf,
                            nav_chassis_ctrl_t *chassis);

#ifdef __cplusplus
}
#endif

#endif /* NAV2027_NAV_PATH_FOLLOWER_H */
