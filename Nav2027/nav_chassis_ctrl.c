#include "nav_chassis_ctrl.h"

#include <math.h>
#include <string.h>

#define NAV_CHASSIS_STOP_CMD_MM_S 1.0f

static float ctrl_wrap_deg(float deg)
{
    while (deg > 180.0f) {
        deg -= 360.0f;
    }
    while (deg <= -180.0f) {
        deg += 360.0f;
    }
    return deg;
}

static float ctrl_clamp(float val, float lo, float hi)
{
    if (val < lo) {
        return lo;
    }
    if (val > hi) {
        return hi;
    }
    return val;
}

static float ctrl_slew(float current, float target, float max_step)
{
    float delta = target - current;
    if (delta > max_step) {
        delta = max_step;
    } else if (delta < -max_step) {
        delta = -max_step;
    }
    return current + delta;
}

static void ctrl_slew_translation(nav_chassis_ctrl_t *ctrl,
                                  float target_vx_rpm,
                                  float target_vy_rpm,
                                  float dt_s)
{
    float cur_mag = hypotf(ctrl->cmd_vx_rpm, ctrl->cmd_vy_rpm);
    float tgt_mag = hypotf(target_vx_rpm, target_vy_rpm);
    float dx = target_vx_rpm - ctrl->cmd_vx_rpm;
    float dy = target_vy_rpm - ctrl->cmd_vy_rpm;
    float delta = hypotf(dx, dy);
    float step = ctrl->cfg.accel_rpm_s * dt_s;

    if (tgt_mag < cur_mag) {
        float mm_per_rpm = (NAV_PI_F * ctrl->cfg.wheel_diameter_mm) / 60.0f;
        step = (ctrl->cfg.brake_decel_mm_s2 * dt_s) / mm_per_rpm;
    }
    if (delta > step && delta > 1e-6f) {
        dx *= step / delta;
        dy *= step / delta;
    }
    ctrl->cmd_vx_rpm += dx;
    ctrl->cmd_vy_rpm += dy;
}

static void ctrl_mix_and_limit(const nav_chassis_ctrl_t *ctrl,
                               float vx_rpm,
                               float vy_rpm,
                               float wz_rpm,
                               nav_chassis_output_t *output)
{
    float max_abs = 0.0f;
    float scale = 1.0f;
    float mm_per_rpm = (NAV_PI_F * ctrl->cfg.wheel_diameter_mm) / 60.0f;
    float w_rad_s;
    uint32_t i;

    /* 标准化 O 型麦轮正运动学逆解：正 RPM 表示推动车体向前 */
    output->wheel_rpm[0] = vx_rpm - vy_rpm - wz_rpm; /* FL */
    output->wheel_rpm[1] = vx_rpm + vy_rpm + wz_rpm; /* FR */
    output->wheel_rpm[2] = vx_rpm + vy_rpm - wz_rpm; /* RL */
    output->wheel_rpm[3] = vx_rpm - vy_rpm + wz_rpm; /* RR */

    for (i = 0U; i < 4U; ++i) {
        float a = fabsf(output->wheel_rpm[i]);
        if (a > max_abs) {
            max_abs = a;
        }
    }
    if (max_abs > ctrl->move_max_rpm && max_abs > 1e-6f) {
        scale = ctrl->move_max_rpm / max_abs;
        for (i = 0U; i < 4U; ++i) {
            output->wheel_rpm[i] *= scale;
        }
    }

    output->body_vx_mm_s = vx_rpm * scale * mm_per_rpm;
    output->body_vy_mm_s = vy_rpm * scale * mm_per_rpm;
    w_rad_s = (wz_rpm * scale * mm_per_rpm) / ctrl->cfg.half_length_plus_width_mm;
    output->body_wz_deg_s = w_rad_s * (180.0f / NAV_PI_F);
}

static uint8_t ctrl_start_move(nav_chassis_ctrl_t *ctrl,
                               float x_mm,
                               float y_mm,
                               float yaw_deg,
                               float max_rpm,
                               nav_chassis_mode_t mode,
                               uint8_t transit)
{
    if (ctrl == NULL || ctrl->initialized == 0U ||
        !isfinite(x_mm) || !isfinite(y_mm) ||
        !isfinite(yaw_deg) || !isfinite(max_rpm) || max_rpm <= 0.0f) {
        return 0U;
    }
    ctrl->target_x_mm = x_mm;
    ctrl->target_y_mm = y_mm;
    ctrl->target_yaw_deg = ctrl_wrap_deg(yaw_deg);
    ctrl->move_max_rpm = (max_rpm < ctrl->cfg.max_wheel_rpm)
                             ? max_rpm
                             : ctrl->cfg.max_wheel_rpm;
    ctrl->mode = mode;
    ctrl->transit_mode = (transit != 0U) ? 1U : 0U;
    ctrl->settled_cycles = 0U;
    ctrl->status = NAV_CHASSIS_RUNNING;
    ctrl->fault = NAV_CHASSIS_FAULT_NONE;
    return 1U;
}

void nav_chassis_get_default_config(nav_chassis_config_t *cfg)
{
    if (cfg == NULL) {
        return;
    }
    memset(cfg, 0, sizeof(*cfg));
    cfg->wheel_diameter_mm = NAV_CHASSIS_WHEEL_DIAMETER_MM;
    cfg->half_length_plus_width_mm = NAV_CHASSIS_HALF_L_PLUS_W_MM;
    cfg->max_wheel_rpm = NAV_CHASSIS_MAX_WHEEL_RPM;
    cfg->accel_rpm_s = NAV_CHASSIS_ACCEL_RPM_S;
    cfg->brake_decel_mm_s2 = NAV_CHASSIS_BRAKE_DECEL_MM_S2;
    cfg->min_approach_rpm = NAV_CHASSIS_MIN_APPROACH_RPM;
    cfg->heading_kp_rpm_per_deg = NAV_CHASSIS_HEADING_KP;
    cfg->heading_kd_rpm_per_deg_s = NAV_CHASSIS_HEADING_KD;
    cfg->heading_max_rpm = NAV_CHASSIS_HEADING_MAX_RPM;
    cfg->strict_pos_tol_mm = NAV_CHASSIS_STRICT_POS_TOL_MM;
    cfg->strict_speed_tol_mm_s = NAV_CHASSIS_STRICT_SPEED_TOL_MM_S;
    cfg->strict_yaw_tol_deg = NAV_CHASSIS_STRICT_YAW_TOL_DEG;
    cfg->strict_wz_tol_deg_s = NAV_CHASSIS_STRICT_WZ_TOL_DEG_S;
    cfg->strict_settle_cycles = NAV_CHASSIS_STRICT_SETTLE_CYCLES;
    cfg->transit_pos_tol_mm = NAV_CHASSIS_TRANSIT_POS_TOL_MM;
    cfg->transit_speed_tol_mm_s = NAV_CHASSIS_TRANSIT_SPEED_TOL_MM_S;
    cfg->transit_yaw_tol_deg = NAV_CHASSIS_TRANSIT_YAW_TOL_DEG;
    cfg->transit_wz_tol_deg_s = NAV_CHASSIS_TRANSIT_WZ_TOL_DEG_S;
    cfg->transit_settle_cycles = NAV_CHASSIS_TRANSIT_SETTLE_CYCLES;
    cfg->odom_timeout_ms = NAV_ODOM_TIMEOUT_MS;
}

uint8_t nav_chassis_init(nav_chassis_ctrl_t *ctrl, const nav_chassis_config_t *cfg)
{
    nav_chassis_config_t local_cfg;
    if (ctrl == NULL) {
        return 0U;
    }
    if (cfg != NULL) {
        local_cfg = *cfg;
    } else {
        nav_chassis_get_default_config(&local_cfg);
    }
    if (local_cfg.wheel_diameter_mm <= 0.0f ||
        local_cfg.half_length_plus_width_mm <= 0.0f ||
        local_cfg.max_wheel_rpm <= 0.0f ||
        local_cfg.accel_rpm_s <= 0.0f ||
        local_cfg.brake_decel_mm_s2 <= 0.0f ||
        local_cfg.strict_settle_cycles == 0U ||
        local_cfg.transit_settle_cycles == 0U) {
        return 0U;
    }
    memset(ctrl, 0, sizeof(*ctrl));
    ctrl->cfg = local_cfg;
    ctrl->move_max_rpm = local_cfg.max_wheel_rpm;
    ctrl->status = NAV_CHASSIS_IDLE;
    ctrl->fault = NAV_CHASSIS_FAULT_NONE;
    ctrl->mode = NAV_CHASSIS_MODE_NONE;
    ctrl->initialized = 1U;
    return 1U;
}

uint8_t nav_chassis_goto_xy(nav_chassis_ctrl_t *ctrl,
                            float x_mm,
                            float y_mm,
                            float yaw_deg)
{
    if (ctrl == NULL) {
        return 0U;
    }
    return ctrl_start_move(ctrl, x_mm, y_mm, yaw_deg,
                           ctrl->cfg.max_wheel_rpm,
                           NAV_CHASSIS_MODE_GOTO_XY, 0U);
}

uint8_t nav_chassis_goto_xy_transit(nav_chassis_ctrl_t *ctrl,
                                    float x_mm,
                                    float y_mm,
                                    float yaw_deg)
{
    if (ctrl == NULL) {
        return 0U;
    }
    return ctrl_start_move(ctrl, x_mm, y_mm, yaw_deg,
                           ctrl->cfg.max_wheel_rpm,
                           NAV_CHASSIS_MODE_GOTO_XY, 1U);
}

uint8_t nav_chassis_goto_xy_limited(nav_chassis_ctrl_t *ctrl,
                                    float x_mm,
                                    float y_mm,
                                    float yaw_deg,
                                    float max_rpm,
                                    uint8_t transit)
{
    return ctrl_start_move(ctrl, x_mm, y_mm, yaw_deg,
                           max_rpm, NAV_CHASSIS_MODE_GOTO_XY, transit);
}

uint8_t nav_chassis_turn_to(nav_chassis_ctrl_t *ctrl, float yaw_deg)
{
    if (ctrl == NULL) {
        return 0U;
    }
    return ctrl_start_move(ctrl, 0.0f, 0.0f, yaw_deg,
                           ctrl->cfg.max_wheel_rpm,
                           NAV_CHASSIS_MODE_TURN, 0U);
}

uint8_t nav_chassis_turn_to_transit(nav_chassis_ctrl_t *ctrl, float yaw_deg)
{
    if (ctrl == NULL) {
        return 0U;
    }
    return ctrl_start_move(ctrl, 0.0f, 0.0f, yaw_deg,
                           ctrl->cfg.max_wheel_rpm,
                           NAV_CHASSIS_MODE_TURN, 1U);
}

void nav_chassis_stop(nav_chassis_ctrl_t *ctrl)
{
    if (ctrl == NULL || ctrl->initialized == 0U) {
        return;
    }
    ctrl->mode = NAV_CHASSIS_MODE_NONE;
    ctrl->cmd_vx_rpm = 0.0f;
    ctrl->cmd_vy_rpm = 0.0f;
    ctrl->cmd_wz_rpm = 0.0f;
    ctrl->settled_cycles = 0U;
    ctrl->status = NAV_CHASSIS_IDLE;
}

void nav_chassis_update(nav_chassis_ctrl_t *ctrl,
                        const odom_pose_t *pose,
                        float dt_s,
                        uint32_t now_ms,
                        nav_chassis_output_t *output)
{
    float mm_per_rpm;
    float dx_world;
    float dy_world;
    float distance_mm;
    float heading_err_deg;
    float desired_vx_rpm = 0.0f;
    float desired_vy_rpm = 0.0f;
    float desired_wz_rpm;
    float pos_tol;
    float yaw_tol;
    float speed_tol;
    float wz_tol;
    uint8_t settle_req;
    float cur_speed_mm_s;
    float cmd_speed_mm_s;
    uint8_t pos_ok;
    uint8_t yaw_ok;

    if (output == NULL) {
        return;
    }
    memset(output, 0, sizeof(*output));

    if (ctrl == NULL || ctrl->initialized == 0U) {
        output->status = NAV_CHASSIS_FAULT;
        output->fault = NAV_CHASSIS_FAULT_BAD_DT;
        return;
    }

    if (!isfinite(dt_s) || dt_s <= 0.0f || dt_s > 0.100f) {
        ctrl->status = NAV_CHASSIS_FAULT;
        ctrl->fault = NAV_CHASSIS_FAULT_BAD_DT;
        ctrl->mode = NAV_CHASSIS_MODE_NONE;
        ctrl->cmd_vx_rpm = 0.0f;
        ctrl->cmd_vy_rpm = 0.0f;
        ctrl->cmd_wz_rpm = 0.0f;
        output->status = ctrl->status;
        output->fault = ctrl->fault;
        return;
    }

    if (pose == NULL || pose->valid == 0U ||
        !isfinite(pose->x_mm) || !isfinite(pose->y_mm) ||
        !isfinite(pose->yaw_deg) ||
        (ctrl->cfg.odom_timeout_ms > 0U &&
         (uint32_t)(now_ms - pose->last_rx_ms) > ctrl->cfg.odom_timeout_ms)) {
        ctrl->status = NAV_CHASSIS_FAULT;
        ctrl->fault = NAV_CHASSIS_FAULT_ODOM_LOST;
        ctrl->mode = NAV_CHASSIS_MODE_NONE;
        ctrl->cmd_vx_rpm = 0.0f;
        ctrl->cmd_vy_rpm = 0.0f;
        ctrl->cmd_wz_rpm = 0.0f;
        output->status = ctrl->status;
        output->fault = ctrl->fault;
        return;
    }

    if (ctrl->status != NAV_CHASSIS_RUNNING) {
        output->status = ctrl->status;
        output->fault = ctrl->fault;
        return;
    }

    mm_per_rpm = (NAV_PI_F * ctrl->cfg.wheel_diameter_mm) / 60.0f;
    pos_tol = (ctrl->transit_mode != 0U) ? ctrl->cfg.transit_pos_tol_mm : ctrl->cfg.strict_pos_tol_mm;
    yaw_tol = (ctrl->transit_mode != 0U) ? ctrl->cfg.transit_yaw_tol_deg : ctrl->cfg.strict_yaw_tol_deg;
    speed_tol = (ctrl->transit_mode != 0U) ? ctrl->cfg.transit_speed_tol_mm_s : ctrl->cfg.strict_speed_tol_mm_s;
    wz_tol = (ctrl->transit_mode != 0U) ? ctrl->cfg.transit_wz_tol_deg_s : ctrl->cfg.strict_wz_tol_deg_s;
    settle_req = (ctrl->transit_mode != 0U) ? ctrl->cfg.transit_settle_cycles : ctrl->cfg.strict_settle_cycles;

    if (ctrl->mode == NAV_CHASSIS_MODE_TURN) {
        dx_world = 0.0f;
        dy_world = 0.0f;
        distance_mm = 0.0f;
    } else {
        dx_world = ctrl->target_x_mm - pose->x_mm;
        dy_world = ctrl->target_y_mm - pose->y_mm;
        distance_mm = hypotf(dx_world, dy_world);
    }

    heading_err_deg = ctrl_wrap_deg(ctrl->target_yaw_deg - pose->yaw_deg);
    ctrl->pos_error_mm = distance_mm;
    ctrl->heading_error_deg = heading_err_deg;

    if (ctrl->mode == NAV_CHASSIS_MODE_GOTO_XY && distance_mm > pos_tol) {
        float remaining = distance_mm - pos_tol;
        float brake_mm_s = sqrtf(2.0f * ctrl->cfg.brake_decel_mm_s2 * remaining);
        float profile_rpm = brake_mm_s / mm_per_rpm;
        float yaw_rad = pose->yaw_deg * (NAV_PI_F / 180.0f);
        float ex_body = -sinf(yaw_rad) * dx_world + cosf(yaw_rad) * dy_world;
        float ey_body = -cosf(yaw_rad) * dx_world - sinf(yaw_rad) * dy_world;

        profile_rpm = ctrl_clamp(profile_rpm,
                                 ctrl->cfg.min_approach_rpm,
                                 ctrl->move_max_rpm);
        desired_vx_rpm = (profile_rpm * ex_body) / distance_mm;
        desired_vy_rpm = (profile_rpm * ey_body) / distance_mm;
    }

    desired_wz_rpm = ctrl->cfg.heading_kp_rpm_per_deg * heading_err_deg -
                     ctrl->cfg.heading_kd_rpm_per_deg_s * pose->wz_deg_s;
    desired_wz_rpm = ctrl_clamp(desired_wz_rpm,
                                -ctrl->cfg.heading_max_rpm,
                                ctrl->cfg.heading_max_rpm);

    ctrl_slew_translation(ctrl, desired_vx_rpm, desired_vy_rpm, dt_s);
    ctrl->cmd_wz_rpm = ctrl_slew(ctrl->cmd_wz_rpm,
                                 desired_wz_rpm,
                                 ctrl->cfg.accel_rpm_s * dt_s);

    ctrl_mix_and_limit(ctrl,
                       ctrl->cmd_vx_rpm,
                       ctrl->cmd_vy_rpm,
                       ctrl->cmd_wz_rpm,
                       output);

    cur_speed_mm_s = hypotf(pose->vx_mm_s, pose->vy_mm_s);
    cmd_speed_mm_s = hypotf(ctrl->cmd_vx_rpm, ctrl->cmd_vy_rpm) * mm_per_rpm;

    if (ctrl->mode == NAV_CHASSIS_MODE_TURN) {
        pos_ok = 1U;
    } else if (ctrl->transit_mode != 0U) {
        pos_ok = (distance_mm <= pos_tol && cur_speed_mm_s <= speed_tol) ? 1U : 0U;
    } else {
        pos_ok = (distance_mm <= pos_tol &&
                  cur_speed_mm_s <= speed_tol &&
                  cmd_speed_mm_s <= NAV_CHASSIS_STOP_CMD_MM_S) ? 1U : 0U;
    }

    yaw_ok = (fabsf(heading_err_deg) <= yaw_tol &&
              fabsf(pose->wz_deg_s) <= wz_tol) ? 1U : 0U;

    if (pos_ok != 0U && yaw_ok != 0U) {
        if (ctrl->settled_cycles < 255U) {
            ctrl->settled_cycles++;
        }
    } else {
        ctrl->settled_cycles = 0U;
    }

    if (ctrl->settled_cycles >= settle_req) {
        uint32_t i;
        ctrl->status = NAV_CHASSIS_DONE;
        ctrl->mode = NAV_CHASSIS_MODE_NONE;
        ctrl->cmd_vx_rpm = 0.0f;
        ctrl->cmd_vy_rpm = 0.0f;
        ctrl->cmd_wz_rpm = 0.0f;
        for (i = 0U; i < 4U; ++i) {
            output->wheel_rpm[i] = 0.0f;
        }
        output->body_vx_mm_s = 0.0f;
        output->body_vy_mm_s = 0.0f;
        output->body_wz_deg_s = 0.0f;
    }

    output->status = ctrl->status;
    output->fault = ctrl->fault;
}
