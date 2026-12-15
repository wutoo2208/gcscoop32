#ifndef NAV2027_NAV_CHASSIS_CTRL_H
#define NAV2027_NAV_CHASSIS_CTRL_H

#include <stdint.h>

#include "nav_config.h"
#include "odom_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    NAV_CHASSIS_IDLE = 0,
    NAV_CHASSIS_RUNNING,
    NAV_CHASSIS_DONE,
    NAV_CHASSIS_FAULT
} nav_chassis_status_t;

typedef enum {
    NAV_CHASSIS_FAULT_NONE = 0,
    NAV_CHASSIS_FAULT_BAD_DT,
    NAV_CHASSIS_FAULT_ODOM_LOST
} nav_chassis_fault_t;

typedef enum {
    NAV_CHASSIS_MODE_NONE = 0,
    NAV_CHASSIS_MODE_GOTO_XY,
    NAV_CHASSIS_MODE_TURN
} nav_chassis_mode_t;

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

typedef struct {
    float wheel_rpm[4];     /* [0]=FL, [1]=FR, [2]=RL, [3]=RR，正值=推动车体向前 */
    float body_vx_mm_s;
    float body_vy_mm_s;
    float body_wz_deg_s;
    nav_chassis_status_t status;
    nav_chassis_fault_t fault;
} nav_chassis_output_t;

typedef struct {
    nav_chassis_config_t cfg;
    nav_chassis_status_t status;
    nav_chassis_fault_t fault;
    nav_chassis_mode_t mode;
    uint8_t transit_mode;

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
    uint8_t initialized;
} nav_chassis_ctrl_t;

void nav_chassis_get_default_config(nav_chassis_config_t *cfg);
uint8_t nav_chassis_init(nav_chassis_ctrl_t *ctrl, const nav_chassis_config_t *cfg);

uint8_t nav_chassis_goto_xy(nav_chassis_ctrl_t *ctrl,
                            float x_mm,
                            float y_mm,
                            float yaw_deg);
uint8_t nav_chassis_goto_xy_transit(nav_chassis_ctrl_t *ctrl,
                                    float x_mm,
                                    float y_mm,
                                    float yaw_deg);
uint8_t nav_chassis_goto_xy_limited(nav_chassis_ctrl_t *ctrl,
                                    float x_mm,
                                    float y_mm,
                                    float yaw_deg,
                                    float max_rpm,
                                    uint8_t transit);
uint8_t nav_chassis_turn_to(nav_chassis_ctrl_t *ctrl, float yaw_deg);
uint8_t nav_chassis_turn_to_transit(nav_chassis_ctrl_t *ctrl, float yaw_deg);
void nav_chassis_stop(nav_chassis_ctrl_t *ctrl);

/* 固定控制周期调用（如 20 ms），输出四轮 RPM 及机体速度期望 */
void nav_chassis_update(nav_chassis_ctrl_t *ctrl,
                        const odom_pose_t *pose,
                        float dt_s,
                        uint32_t now_ms,
                        nav_chassis_output_t *output);

#ifdef __cplusplus
}
#endif

#endif /* NAV2027_NAV_CHASSIS_CTRL_H */
