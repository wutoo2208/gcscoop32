#ifndef NAV2027_NAV_CHASSIS_CTRL_H
#define NAV2027_NAV_CHASSIS_CTRL_H

#include <stdbool.h>
#include <stdint.h>

#include "nav_common.h"
#include "odom_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 底盘单段跟踪控制器运行状态 */
typedef enum {
    NAV_CHASSIS_IDLE = 0,
    NAV_CHASSIS_RUNNING,
    NAV_CHASSIS_DONE,
    NAV_CHASSIS_FAULT
} nav_chassis_status_t;

/** 底盘故障诊断码 */
typedef enum {
    NAV_CHASSIS_FAULT_NONE = 0,
    NAV_CHASSIS_FAULT_BAD_DT,
    NAV_CHASSIS_FAULT_ODOM_LOST
} nav_chassis_fault_t;

/** 底盘控制模式 */
typedef enum {
    NAV_CHASSIS_MODE_NONE = 0,
    NAV_CHASSIS_MODE_GOTO_XY,
    NAV_CHASSIS_MODE_TURN
} nav_chassis_mode_t;

/** 重车闭环动力与严格/过渡容差配置 */
typedef struct {
    float wheel_diameter_mm;
    float half_length_plus_width_mm;
    float max_wheel_rpm;
    float accel_rpm_s;
    float brake_decel_mm_s2;
    float min_approach_rpm;

    float heading_kp_rpm_per_deg;
    float heading_kd_rpm_per_deg_s;
    float heading_max_rpm;

    float strict_pos_tol_mm;
    float strict_speed_tol_mm_s;
    float strict_yaw_tol_deg;
    float strict_wz_tol_deg_s;
    uint8_t strict_settle_cycles;

    float transit_pos_tol_mm;
    float transit_speed_tol_mm_s;
    float transit_yaw_tol_deg;
    float transit_wz_tol_deg_s;
    uint8_t transit_settle_cycles;

    uint32_t odom_timeout_ms;
} nav_chassis_config_t;

/** 单个控制周期输出（四轮转速与机体速度，索引见 nav_wheel_index_t） */
typedef struct {
    float wheel_rpm[NAV_WHEEL_COUNT]; /* 正值=推动车体向前 */
    float body_vx_mm_s;
    float body_vy_mm_s;
    float body_wz_deg_s;
    nav_chassis_status_t status;
    nav_chassis_fault_t fault;
} nav_chassis_output_t;

/** 底盘闭环控制器内部状态 */
typedef struct {
    nav_chassis_config_t cfg;
    nav_chassis_status_t status;
    nav_chassis_fault_t fault;
    nav_chassis_mode_t mode;
    bool transit_mode;

    float target_x_mm;
    float target_y_mm;
    float target_yaw_deg;
    float move_max_rpm;

    float cmd_vx_rpm;
    float cmd_vy_rpm;
    float cmd_wz_rpm;

    float pos_error_mm;
    float heading_error_deg;
    uint8_t settled_cycles;
    bool initialized;
} nav_chassis_ctrl_t;

/**
 * @brief  填充保守重车默认闭环控制参数（来源于 nav_config.h）。
 * @param  cfg 非空配置结构体输出指针。
 * @note   非阻塞。
 */
void nav_chassis_get_default_config(nav_chassis_config_t *cfg);

/**
 * @brief  校验并加载底盘闭环控制参数，初始化控制器为 IDLE 状态。
 * @param  ctrl 非空控制器指针。
 * @param  cfg  自定义配置；为 NULL 时使用默认参数。
 * @return true 初始化成功；false 参数为空或存在非法非正几何/动力参数。
 * @note   非阻塞。
 */
bool nav_chassis_init(nav_chassis_ctrl_t *ctrl, const nav_chassis_config_t *cfg);

/**
 * @brief  启动全向点对点严格到位运动（使用严格静止收敛容差）。
 * @param  ctrl    已初始化的控制器指针。
 * @param  x_mm    目标世界 X（mm）。
 * @param  y_mm    目标世界 Y（mm）。
 * @param  yaw_deg 目标世界航向（deg）。
 * @return true 受理成功；false 控制器未初始化或目标包含 NaN/Inf。
 * @note   非阻塞；仅更新目标，实际输出由 nav_chassis_update 周期计算。
 */
bool nav_chassis_goto_xy(nav_chassis_ctrl_t *ctrl,
                         float x_mm,
                         float y_mm,
                         float yaw_deg);

/**
 * @brief  启动中间过渡点位运动（使用宽松衔接容差，允许不断停过点）。
 * @param  ctrl    已初始化的控制器指针。
 * @param  x_mm    目标世界 X（mm）。
 * @param  y_mm    目标世界 Y（mm）。
 * @param  yaw_deg 目标世界航向（deg）。
 * @return true 受理成功；false 参数非法。
 * @note   非阻塞。
 */
bool nav_chassis_goto_xy_transit(nav_chassis_ctrl_t *ctrl,
                                 float x_mm,
                                 float y_mm,
                                 float yaw_deg);

/**
 * @brief  启动带指定轮速上限的全向平移运动（适用于出库/离站/直入停车）。
 * @param  ctrl    已初始化的控制器指针。
 * @param  x_mm    目标世界 X（mm）。
 * @param  y_mm    目标世界 Y（mm）。
 * @param  yaw_deg 目标世界航向（deg）。
 * @param  max_rpm 本段允许最大轮速（RPM，> 0；上限受 cfg.max_wheel_rpm 钳位）。
 * @param  transit true=使用过渡容差，false=使用严格停稳容差。
 * @return true 受理成功；false 参数非法。
 * @note   非阻塞。
 */
bool nav_chassis_goto_xy_limited(nav_chassis_ctrl_t *ctrl,
                                 float x_mm,
                                 float y_mm,
                                 float yaw_deg,
                                 float max_rpm,
                                 bool transit);

/**
 * @brief  启动原地定角严格转向（保持当前位置，按严格航向容差停稳）。
 * @param  ctrl    已初始化的控制器指针。
 * @param  yaw_deg 目标世界航向（deg）。
 * @return true 受理成功；false 参数非法。
 * @note   非阻塞。
 */
bool nav_chassis_turn_to(nav_chassis_ctrl_t *ctrl, float yaw_deg);

/**
 * @brief  启动节点过渡原地转向（采用较宽松航向容差以快速衔接下一边）。
 * @param  ctrl    已初始化的控制器指针。
 * @param  yaw_deg 目标世界航向（deg）。
 * @return true 受理成功；false 参数非法。
 * @note   非阻塞。
 */
bool nav_chassis_turn_to_transit(nav_chassis_ctrl_t *ctrl, float yaw_deg);

/**
 * @brief  清零速度状态并使控制器回到 IDLE 停止态。
 * @param  ctrl 控制器指针。
 * @note   非阻塞。
 */
void nav_chassis_stop(nav_chassis_ctrl_t *ctrl);

/**
 * @brief  按固定周期（推荐 20ms）执行一次闭环位置/航向计算与麦轮逆解。
 * @param  ctrl   非空控制器指针。
 * @param  pose   最新对齐里程计世界位姿；超时或无效将立刻触发 FAULT 停轮。
 * @param  dt_s   控制周期（秒，合法范围 (0, 0.1]）。
 * @param  now_ms 当前系统毫秒时钟。
 * @param  output 非空输出结构体，返回四轮 RPM 及当前控制状态/故障码。
 * @note   非阻塞；仅在主循环固定周期调用，不在中断中运行。
 */
void nav_chassis_update(nav_chassis_ctrl_t *ctrl,
                        const odom_pose_t *pose,
                        float dt_s,
                        uint32_t now_ms,
                        nav_chassis_output_t *output);

#ifdef __cplusplus
}
#endif

#endif /* NAV2027_NAV_CHASSIS_CTRL_H */
