#include "nav_chassis_ctrl.h"

#include <math.h>
#include <string.h>

/*
 * ============================================================================
 * O 型麦克纳姆轮逆运动学约定（俯视底盘，X_body 前+，Y_body 左+，逆时针绕 Z+）
 * ============================================================================
 *        [FL: vx - vy - wz]      [FR: vx + vy + wz]
 *                 \                   /
 *                     车头 (X_body+)
 *                 /                   \
 *        [RL: vx + vy - wz]      [RR: vx - vy + wz]
 * 轮速单位统一为标准化电机 RPM（正值推动车体向 X_body+ 方向前进）。
 * ============================================================================
 */

#define NAV_CHASSIS_STOP_CMD_MM_S   1.0f
#define NAV_CHASSIS_MAX_DT_S        0.100f
#define NAV_CHASSIS_EPSILON         1e-6f
#define NAV_CHASSIS_SETTLE_MAX_SAT  255

typedef struct {
    float pos_mm;
    float speed_mm_s;
    float yaw_deg;
    float wz_deg_s;
    uint8_t settle_req;
} chassis_tol_t;

static float ctrl_slew(float current, float target, float max_step)
{
    float delta = nav_clamp_f(target - current, -max_step, max_step);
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
    if (delta > step && delta > NAV_CHASSIS_EPSILON) {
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
    output->wheel_rpm[NAV_WHEEL_FL] = vx_rpm - vy_rpm - wz_rpm;
    output->wheel_rpm[NAV_WHEEL_FR] = vx_rpm + vy_rpm + wz_rpm;
    output->wheel_rpm[NAV_WHEEL_RL] = vx_rpm + vy_rpm - wz_rpm;
    output->wheel_rpm[NAV_WHEEL_RR] = vx_rpm - vy_rpm + wz_rpm;

    float max_abs = 0.0f;
    for (int i = 0; i < NAV_WHEEL_COUNT; ++i) {
        float abs_rpm = fabsf(output->wheel_rpm[i]);
        if (abs_rpm > max_abs) {
            max_abs = abs_rpm;
        }
    }

    float scale = 1.0f;
    if (max_abs > ctrl->move_max_rpm && max_abs > NAV_CHASSIS_EPSILON) {
        scale = ctrl->move_max_rpm / max_abs;
        for (int i = 0; i < NAV_WHEEL_COUNT; ++i) {
            output->wheel_rpm[i] *= scale;
        }
    }

    float mm_per_rpm = (NAV_PI_F * ctrl->cfg.wheel_diameter_mm) / 60.0f;
    output->body_vx_mm_s = vx_rpm * scale * mm_per_rpm;
    output->body_vy_mm_s = vy_rpm * scale * mm_per_rpm;
    float w_rad_s = (wz_rpm * scale * mm_per_rpm) / ctrl->cfg.half_length_plus_width_mm;
    output->body_wz_deg_s = nav_rad_to_deg(w_rad_s);
}

static bool ctrl_start_move(nav_chassis_ctrl_t *ctrl,
                            float x_mm,
                            float y_mm,
                            float yaw_deg,
                            float max_rpm,
                            nav_chassis_mode_t mode,
                            bool transit)
{
    if (ctrl == NULL || !ctrl->initialized ||
        !isfinite(x_mm) || !isfinite(y_mm) ||
        !isfinite(yaw_deg) || !isfinite(max_rpm) || max_rpm <= 0.0f) {
        return false;
    }

    ctrl->target_x_mm = x_mm;
    ctrl->target_y_mm = y_mm;
    ctrl->target_yaw_deg = nav_wrap_deg_180(yaw_deg);
    ctrl->move_max_rpm = (max_rpm < ctrl->cfg.max_wheel_rpm) ? max_rpm : ctrl->cfg.max_wheel_rpm;
    ctrl->mode = mode;
    ctrl->transit_mode = transit;
    ctrl->settled_cycles = 0;
    ctrl->status = NAV_CHASSIS_RUNNING;
    ctrl->fault = NAV_CHASSIS_FAULT_NONE;
    return true;
}

static void chassis_enter_fault(nav_chassis_ctrl_t *ctrl,
                                nav_chassis_fault_t fault,
                                nav_chassis_output_t *output)
{
    ctrl->status = NAV_CHASSIS_FAULT;
    ctrl->fault = fault;
    ctrl->mode = NAV_CHASSIS_MODE_NONE;
    ctrl->cmd_vx_rpm = 0.0f;
    ctrl->cmd_vy_rpm = 0.0f;
    ctrl->cmd_wz_rpm = 0.0f;
    output->status = ctrl->status;
    output->fault = ctrl->fault;
}

static bool chassis_validate_inputs(nav_chassis_ctrl_t *ctrl,
                                    const odom_pose_t *pose,
                                    float dt_s,
                                    uint32_t now_ms,
                                    nav_chassis_output_t *output)
{
    if (!isfinite(dt_s) || dt_s <= 0.0f || dt_s > NAV_CHASSIS_MAX_DT_S) {
        chassis_enter_fault(ctrl, NAV_CHASSIS_FAULT_BAD_DT, output);
        return false;
    }

    bool pose_timed_out = (ctrl->cfg.odom_timeout_ms > 0U) &&
                          ((uint32_t)(now_ms - pose->last_rx_ms) > ctrl->cfg.odom_timeout_ms);
    if (pose == NULL || !pose->valid ||
        !isfinite(pose->x_mm) || !isfinite(pose->y_mm) || !isfinite(pose->yaw_deg) ||
        pose_timed_out) {
        chassis_enter_fault(ctrl, NAV_CHASSIS_FAULT_ODOM_LOST, output);
        return false;
    }

    if (ctrl->status != NAV_CHASSIS_RUNNING) {
        output->status = ctrl->status;
        output->fault = ctrl->fault;
        return false;
    }
    return true;
}

static void chassis_load_tolerances(const nav_chassis_ctrl_t *ctrl, chassis_tol_t *tol)
{
    if (ctrl->transit_mode) {
        tol->pos_mm = ctrl->cfg.transit_pos_tol_mm;
        tol->speed_mm_s = ctrl->cfg.transit_speed_tol_mm_s;
        tol->yaw_deg = ctrl->cfg.transit_yaw_tol_deg;
        tol->wz_deg_s = ctrl->cfg.transit_wz_tol_deg_s;
        tol->settle_req = ctrl->cfg.transit_settle_cycles;
        return;
    }
    tol->pos_mm = ctrl->cfg.strict_pos_tol_mm;
    tol->speed_mm_s = ctrl->cfg.strict_speed_tol_mm_s;
    tol->yaw_deg = ctrl->cfg.strict_yaw_tol_deg;
    tol->wz_deg_s = ctrl->cfg.strict_wz_tol_deg_s;
    tol->settle_req = ctrl->cfg.strict_settle_cycles;
}

static void chassis_compute_desired_rpm(const nav_chassis_ctrl_t *ctrl,
                                        const odom_pose_t *pose,
                                        float pos_tol,
                                        float dx_world,
                                        float dy_world,
                                        float distance_mm,
                                        float heading_err_deg,
                                        float *out_vx_rpm,
                                        float *out_vy_rpm,
                                        float *out_wz_rpm)
{
    float mm_per_rpm = (NAV_PI_F * ctrl->cfg.wheel_diameter_mm) / 60.0f;
    *out_vx_rpm = 0.0f;
    *out_vy_rpm = 0.0f;

    if (ctrl->mode == NAV_CHASSIS_MODE_GOTO_XY && distance_mm > pos_tol) {
        float remaining = distance_mm - pos_tol;
        float brake_mm_s = sqrtf(2.0f * ctrl->cfg.brake_decel_mm_s2 * remaining);
        float profile_rpm = nav_clamp_f(brake_mm_s / mm_per_rpm,
                                        ctrl->cfg.min_approach_rpm,
                                        ctrl->move_max_rpm);
        float ex_body = 0.0f;
        float ey_body = 0.0f;
        nav_world_to_body_delta(pose->yaw_deg, dx_world, dy_world, &ex_body, &ey_body);
        *out_vx_rpm = (profile_rpm * ex_body) / distance_mm;
        *out_vy_rpm = (profile_rpm * ey_body) / distance_mm;
    }

    float wz_pd = ctrl->cfg.heading_kp_rpm_per_deg * heading_err_deg -
                  ctrl->cfg.heading_kd_rpm_per_deg_s * pose->wz_deg_s;
    *out_wz_rpm = nav_clamp_f(wz_pd, -ctrl->cfg.heading_max_rpm, ctrl->cfg.heading_max_rpm);
}

static void chassis_update_settle_state(nav_chassis_ctrl_t *ctrl,
                                        const odom_pose_t *pose,
                                        const chassis_tol_t *tol,
                                        float distance_mm,
                                        float heading_err_deg,
                                        nav_chassis_output_t *output)
{
    float mm_per_rpm = (NAV_PI_F * ctrl->cfg.wheel_diameter_mm) / 60.0f;
    float cur_speed = hypotf(pose->vx_mm_s, pose->vy_mm_s);
    float cmd_speed = hypotf(ctrl->cmd_vx_rpm, ctrl->cmd_vy_rpm) * mm_per_rpm;

    bool pos_ok;
    if (ctrl->mode == NAV_CHASSIS_MODE_TURN) {
        pos_ok = true;
    } else if (ctrl->transit_mode) {
        pos_ok = (distance_mm <= tol->pos_mm) && (cur_speed <= tol->speed_mm_s);
    } else {
        pos_ok = (distance_mm <= tol->pos_mm) &&
                 (cur_speed <= tol->speed_mm_s) &&
                 (cmd_speed <= NAV_CHASSIS_STOP_CMD_MM_S);
    }

    bool yaw_ok = (fabsf(heading_err_deg) <= tol->yaw_deg) &&
                  (fabsf(pose->wz_deg_s) <= tol->wz_deg_s);

    if (pos_ok && yaw_ok) {
        if (ctrl->settled_cycles < NAV_CHASSIS_SETTLE_MAX_SAT) {
            ctrl->settled_cycles++;
        }
    } else {
        ctrl->settled_cycles = 0;
    }

    if (ctrl->settled_cycles >= tol->settle_req) {
        ctrl->status = NAV_CHASSIS_DONE;
        ctrl->mode = NAV_CHASSIS_MODE_NONE;
        ctrl->cmd_vx_rpm = 0.0f;
        ctrl->cmd_vy_rpm = 0.0f;
        ctrl->cmd_wz_rpm = 0.0f;
        memset(output->wheel_rpm, 0, sizeof(output->wheel_rpm));
        output->body_vx_mm_s = 0.0f;
        output->body_vy_mm_s = 0.0f;
        output->body_wz_deg_s = 0.0f;
    }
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

bool nav_chassis_init(nav_chassis_ctrl_t *ctrl, const nav_chassis_config_t *cfg)
{
    if (ctrl == NULL) {
        return false;
    }

    nav_chassis_config_t local_cfg;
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
        local_cfg.strict_settle_cycles == 0 ||
        local_cfg.transit_settle_cycles == 0) {
        return false;
    }

    memset(ctrl, 0, sizeof(*ctrl));
    ctrl->cfg = local_cfg;
    ctrl->move_max_rpm = local_cfg.max_wheel_rpm;
    ctrl->status = NAV_CHASSIS_IDLE;
    ctrl->fault = NAV_CHASSIS_FAULT_NONE;
    ctrl->mode = NAV_CHASSIS_MODE_NONE;
    ctrl->initialized = true;
    return true;
}

bool nav_chassis_goto_xy(nav_chassis_ctrl_t *ctrl, float x_mm, float y_mm, float yaw_deg)
{
    if (ctrl == NULL) {
        return false;
    }
    return ctrl_start_move(ctrl, x_mm, y_mm, yaw_deg,
                           ctrl->cfg.max_wheel_rpm, NAV_CHASSIS_MODE_GOTO_XY, false);
}

bool nav_chassis_goto_xy_transit(nav_chassis_ctrl_t *ctrl, float x_mm, float y_mm, float yaw_deg)
{
    if (ctrl == NULL) {
        return false;
    }
    return ctrl_start_move(ctrl, x_mm, y_mm, yaw_deg,
                           ctrl->cfg.max_wheel_rpm, NAV_CHASSIS_MODE_GOTO_XY, true);
}

bool nav_chassis_goto_xy_limited(nav_chassis_ctrl_t *ctrl,
                                 float x_mm,
                                 float y_mm,
                                 float yaw_deg,
                                 float max_rpm,
                                 bool transit)
{
    return ctrl_start_move(ctrl, x_mm, y_mm, yaw_deg,
                           max_rpm, NAV_CHASSIS_MODE_GOTO_XY, transit);
}

bool nav_chassis_turn_to(nav_chassis_ctrl_t *ctrl, float yaw_deg)
{
    if (ctrl == NULL) {
        return false;
    }
    return ctrl_start_move(ctrl, 0.0f, 0.0f, yaw_deg,
                           ctrl->cfg.max_wheel_rpm, NAV_CHASSIS_MODE_TURN, false);
}

bool nav_chassis_turn_to_transit(nav_chassis_ctrl_t *ctrl, float yaw_deg)
{
    if (ctrl == NULL) {
        return false;
    }
    return ctrl_start_move(ctrl, 0.0f, 0.0f, yaw_deg,
                           ctrl->cfg.max_wheel_rpm, NAV_CHASSIS_MODE_TURN, true);
}

void nav_chassis_stop(nav_chassis_ctrl_t *ctrl)
{
    if (ctrl == NULL || !ctrl->initialized) {
        return;
    }
    ctrl->mode = NAV_CHASSIS_MODE_NONE;
    ctrl->cmd_vx_rpm = 0.0f;
    ctrl->cmd_vy_rpm = 0.0f;
    ctrl->cmd_wz_rpm = 0.0f;
    ctrl->settled_cycles = 0;
    ctrl->status = NAV_CHASSIS_IDLE;
}

void nav_chassis_update(nav_chassis_ctrl_t *ctrl,
                        const odom_pose_t *pose,
                        float dt_s,
                        uint32_t now_ms,
                        nav_chassis_output_t *output)
{
    if (output == NULL) {
        return;
    }
    memset(output, 0, sizeof(*output));

    if (ctrl == NULL || !ctrl->initialized) {
        output->status = NAV_CHASSIS_FAULT;
        output->fault = NAV_CHASSIS_FAULT_BAD_DT;
        return;
    }
    if (!chassis_validate_inputs(ctrl, pose, dt_s, now_ms, output)) {
        return;
    }

    chassis_tol_t tol;
    chassis_load_tolerances(ctrl, &tol);

    float dx_world = (ctrl->mode == NAV_CHASSIS_MODE_TURN) ? 0.0f : (ctrl->target_x_mm - pose->x_mm);
    float dy_world = (ctrl->mode == NAV_CHASSIS_MODE_TURN) ? 0.0f : (ctrl->target_y_mm - pose->y_mm);
    float distance_mm = (ctrl->mode == NAV_CHASSIS_MODE_TURN) ? 0.0f : hypotf(dx_world, dy_world);
    float heading_err_deg = nav_wrap_deg_180(ctrl->target_yaw_deg - pose->yaw_deg);

    ctrl->pos_error_mm = distance_mm;
    ctrl->heading_error_deg = heading_err_deg;

    float desired_vx_rpm = 0.0f;
    float desired_vy_rpm = 0.0f;
    float desired_wz_rpm = 0.0f;
    chassis_compute_desired_rpm(ctrl, pose, tol.pos_mm, dx_world, dy_world,
                                distance_mm, heading_err_deg,
                                &desired_vx_rpm, &desired_vy_rpm, &desired_wz_rpm);

    ctrl_slew_translation(ctrl, desired_vx_rpm, desired_vy_rpm, dt_s);
    ctrl->cmd_wz_rpm = ctrl_slew(ctrl->cmd_wz_rpm, desired_wz_rpm, ctrl->cfg.accel_rpm_s * dt_s);

    ctrl_mix_and_limit(ctrl, ctrl->cmd_vx_rpm, ctrl->cmd_vy_rpm, ctrl->cmd_wz_rpm, output);
    chassis_update_settle_state(ctrl, pose, &tol, distance_mm, heading_err_deg, output);

    output->status = ctrl->status;
    output->fault = ctrl->fault;
}
