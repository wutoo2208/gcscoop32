#include "nav_path_follower.h"

#include <math.h>
#include <string.h>

#define PF_MIN_EDGE_LEN_MM 0.1f

static void pf_set_fault(nav_path_follower_t *pf,
                         nav_chassis_ctrl_t *chassis,
                         nav_pf_fault_t fault)
{
    pf->fault = fault;
    pf->status = PF_STATUS_FAULT;
    if (chassis != NULL) {
        nav_chassis_stop(chassis);
    }
}

static bool pf_get_station_exit_target(uint8_t completed_stage,
                                       float *x_mm,
                                       float *y_mm,
                                       float *yaw_deg)
{
    switch ((nav_stage_id_t)completed_stage) {
        case NAV_STAGE_TO_RAW_B1:
        case NAV_STAGE_TO_RAW_B2:
            *x_mm = NAV_EXIT_RAW_X_MM;
            *y_mm = NAV_EXIT_RAW_Y_MM;
            *yaw_deg = NAV_DOCK_YAW_RAW_DEG;
            return true;

        case NAV_STAGE_TO_PROCESS_B1:
        case NAV_STAGE_TO_PROCESS_B2:
            *x_mm = NAV_EXIT_PROCESS_X_MM;
            *y_mm = NAV_EXIT_PROCESS_Y_MM;
            *yaw_deg = NAV_DOCK_YAW_PROCESS_DEG;
            return true;

        case NAV_STAGE_TO_STORAGE_B1:
        case NAV_STAGE_TO_STORAGE_B2:
            *x_mm = NAV_EXIT_STORAGE_X_MM;
            *y_mm = NAV_EXIT_STORAGE_Y_MM;
            *yaw_deg = NAV_DOCK_YAW_STORAGE_DEG;
            return true;

        default:
            return false;
    }
}

static bool pf_heading_ready(const nav_chassis_ctrl_t *chassis,
                             const odom_pose_t *pose,
                             float target_yaw_deg)
{
    if (chassis == NULL || pose == NULL || !pose->valid) {
        return false;
    }
    float err = fabsf(nav_wrap_deg_180(target_yaw_deg - pose->yaw_deg));
    return (err <= chassis->cfg.transit_yaw_tol_deg) &&
           (fabsf(pose->wz_deg_s) <= chassis->cfg.transit_wz_tol_deg_s);
}

static bool pf_submit_forward(nav_path_follower_t *pf,
                              nav_chassis_ctrl_t *chassis)
{
    bool is_last_edge = (pf->stage_index == NAV_STAGE_RETURN_HOME) &&
                        ((int32_t)(pf->edge_index + 1) >= pf->plan.length[pf->stage_index]);
    bool transit = !is_last_edge;
    return nav_chassis_goto_xy_limited(chassis,
                                       pf->target_x_mm,
                                       pf->target_y_mm,
                                       pf->target_yaw_deg,
                                       chassis->cfg.max_wheel_rpm,
                                       transit);
}

static void pf_dispatch_next_edge(nav_path_follower_t *pf,
                                  nav_chassis_ctrl_t *chassis,
                                  const odom_pose_t *pose)
{
    if (pf->edge_index >= (uint8_t)pf->plan.length[pf->stage_index]) {
        pf_set_fault(pf, chassis, PF_FAULT_BAD_EDGE);
        return;
    }

    int32_t signed_edge = pf->plan.edge_path[pf->stage_index][pf->edge_index];
    float sx = 0.0f;
    float sy = 0.0f;
    float tx = 0.0f;
    float ty = 0.0f;
    if (!nav_path_plan_edge_points(signed_edge, &sx, &sy, &tx, &ty)) {
        pf_set_fault(pf, chassis, PF_FAULT_BAD_EDGE);
        return;
    }

    float dx = tx - sx;
    float dy = ty - sy;
    if (fabsf(dx) < PF_MIN_EDGE_LEN_MM && fabsf(dy) < PF_MIN_EDGE_LEN_MM) {
        pf_set_fault(pf, chassis, PF_FAULT_BAD_EDGE);
        return;
    }

    float target_yaw = nav_rad_to_deg(atan2f(-dx, dy));
    pf->signed_edge = signed_edge;
    pf->target_x_mm = tx;
    pf->target_y_mm = ty;
    pf->target_yaw_deg = target_yaw;
    pf->turn_skipped = false;

    if (pf_heading_ready(chassis, pose, target_yaw)) {
        if (!pf_submit_forward(pf, chassis)) {
            pf_set_fault(pf, chassis, PF_FAULT_CHASSIS);
            return;
        }
        pf->turn_skipped = true;
        pf->skipped_turns++;
        pf->status = PF_STATUS_MOVING_FORWARD;
        return;
    }

    if (!nav_chassis_turn_to_transit(chassis, target_yaw)) {
        pf_set_fault(pf, chassis, PF_FAULT_CHASSIS);
        return;
    }
    pf->status = PF_STATUS_TURNING;
}

static void pf_on_edge_finished(nav_path_follower_t *pf,
                                nav_chassis_ctrl_t *chassis,
                                const odom_pose_t *pose)
{
    pf->completed_waypoints++;
    pf->edge_index++;

    if ((int32_t)pf->edge_index < pf->plan.length[pf->stage_index]) {
        pf_dispatch_next_edge(pf, chassis, pose);
        return;
    }

    pf->completed_stage = pf->stage_index;
    pf->signed_edge = 0;

    if (pf->completed_stage == NAV_STAGE_RETURN_HOME &&
        pf->start_profile.final_parking_required) {
        pf->target_yaw_deg = pf->start_profile.park_yaw_deg;
        if (!nav_chassis_turn_to(chassis, pf->start_profile.park_yaw_deg)) {
            pf_set_fault(pf, chassis, PF_FAULT_CHASSIS);
            return;
        }
        pf->status = PF_STATUS_PARKING_TURN;
        return;
    }

    float dock_yaw = 0.0f;
    if (nav_path_plan_stage_docking_yaw((int32_t)pf->completed_stage, &dock_yaw)) {
        pf->target_yaw_deg = dock_yaw;
        if (!nav_chassis_turn_to(chassis, dock_yaw)) {
            pf_set_fault(pf, chassis, PF_FAULT_CHASSIS);
            return;
        }
        pf->status = PF_STATUS_DOCKING_TURN;
        return;
    }

    pf->status = PF_STATUS_WAIT_ACTION;
}

bool nav_path_follower_start(nav_path_follower_t *pf,
                             const nav_path_plan_result_t *plan,
                             nav_chassis_ctrl_t *chassis)
{
    if (pf == NULL || chassis == NULL) {
        return false;
    }
    memset(pf, 0, sizeof(*pf));

    if (plan == NULL || plan->start_zone != nav_path_plan_get_zone()) {
        pf_set_fault(pf, chassis, PF_FAULT_BAD_PLAN);
        return false;
    }

    uint16_t total = 0;
    for (int stage = 0; stage < NAV_PP_MAX_STAGES; ++stage) {
        if (!plan->ok[stage] || plan->length[stage] <= 0 ||
            plan->length[stage] > NAV_PP_MAX_PATH_LEN) {
            pf_set_fault(pf, chassis, PF_FAULT_BAD_PLAN);
            return false;
        }
        total = (uint16_t)(total + (uint16_t)plan->length[stage]);
    }

    pf->plan = *plan;
    pf->start_profile = *nav_path_plan_get_start_profile();
    pf->completed_stage = NAV_STAGE_NONE;
    pf->total_waypoints = total;

    pf->target_x_mm = pf->start_profile.exit_x_mm;
    pf->target_y_mm = pf->start_profile.exit_y_mm;
    pf->target_yaw_deg = pf->start_profile.exit_yaw_deg;
    if (!nav_chassis_goto_xy_limited(chassis,
                                     pf->target_x_mm,
                                     pf->target_y_mm,
                                     pf->target_yaw_deg,
                                     NAV_CHASSIS_START_EXIT_RPM,
                                     true)) {
        pf_set_fault(pf, chassis, PF_FAULT_CHASSIS);
        return false;
    }
    pf->status = PF_STATUS_START_EXIT_MOVING;
    return true;
}

static void pf_on_start_exit_done(nav_path_follower_t *pf,
                                  nav_chassis_ctrl_t *chassis,
                                  const odom_pose_t *pose)
{
    if (pose == NULL ||
        hypotf(pose->x_mm - pf->start_profile.exit_x_mm,
               pose->y_mm - pf->start_profile.exit_y_mm) > chassis->cfg.transit_pos_tol_mm) {
        pf_set_fault(pf, chassis, PF_FAULT_CHASSIS);
        return;
    }
    pf->startup_exit_done = true;
    pf_dispatch_next_edge(pf, chassis, pose);
}

static void pf_begin_final_parking(nav_path_follower_t *pf, nav_chassis_ctrl_t *chassis)
{
    pf->target_x_mm = pf->start_profile.park_x_mm;
    pf->target_y_mm = pf->start_profile.park_y_mm;
    pf->target_yaw_deg = pf->start_profile.park_yaw_deg;
    if (!nav_chassis_goto_xy_limited(chassis,
                                     pf->target_x_mm,
                                     pf->target_y_mm,
                                     pf->target_yaw_deg,
                                     NAV_CHASSIS_PARK_RPM,
                                     false)) {
        pf_set_fault(pf, chassis, PF_FAULT_CHASSIS);
        return;
    }
    pf->status = PF_STATUS_PARKING_MOVING;
}

void nav_path_follower_process(nav_path_follower_t *pf,
                               nav_chassis_ctrl_t *chassis,
                               const odom_pose_t *pose)
{
    if (pf == NULL || chassis == NULL) {
        return;
    }
    if (pf->status == PF_STATUS_IDLE || pf->status == PF_STATUS_WAIT_ACTION ||
        pf->status == PF_STATUS_DONE || pf->status == PF_STATUS_FAULT) {
        return;
    }
    if (chassis->status == NAV_CHASSIS_FAULT) {
        pf_set_fault(pf, chassis, PF_FAULT_CHASSIS);
        return;
    }
    if (chassis->status != NAV_CHASSIS_DONE) {
        return;
    }

    switch (pf->status) {
        case PF_STATUS_START_EXIT_MOVING:
            pf_on_start_exit_done(pf, chassis, pose);
            break;

        case PF_STATUS_TURNING:
            if (!pf_submit_forward(pf, chassis)) {
                pf_set_fault(pf, chassis, PF_FAULT_CHASSIS);
                return;
            }
            pf->status = PF_STATUS_MOVING_FORWARD;
            break;

        case PF_STATUS_MOVING_FORWARD:
            pf_on_edge_finished(pf, chassis, pose);
            break;

        case PF_STATUS_DOCKING_TURN:
        case PF_STATUS_PARKING_MOVING:
            pf->status = PF_STATUS_WAIT_ACTION;
            break;

        case PF_STATUS_EXIT_MOVING:
            pf->stage_index++;
            pf->edge_index = 0;
            pf_dispatch_next_edge(pf, chassis, pose);
            break;

        case PF_STATUS_STAGE_READY:
            pf_dispatch_next_edge(pf, chassis, pose);
            break;

        case PF_STATUS_PARKING_TURN:
            pf_begin_final_parking(pf, chassis);
            break;

        default:
            break;
    }
}

bool nav_path_follower_continue(nav_path_follower_t *pf,
                                nav_chassis_ctrl_t *chassis)
{
    if (pf == NULL || chassis == NULL || pf->status != PF_STATUS_WAIT_ACTION) {
        return false;
    }

    if (pf->completed_stage >= NAV_STAGE_RETURN_HOME) {
        pf->status = PF_STATUS_DONE;
        return true;
    }

    float exit_x = 0.0f;
    float exit_y = 0.0f;
    float exit_yaw = 0.0f;
    if (pf_get_station_exit_target(pf->completed_stage, &exit_x, &exit_y, &exit_yaw)) {
        pf->target_x_mm = exit_x;
        pf->target_y_mm = exit_y;
        pf->target_yaw_deg = exit_yaw;
        if (!nav_chassis_goto_xy_limited(chassis,
                                         exit_x, exit_y, exit_yaw,
                                         NAV_CHASSIS_STATION_EXIT_RPM,
                                         true)) {
            pf_set_fault(pf, chassis, PF_FAULT_CHASSIS);
            return false;
        }
        pf->status = PF_STATUS_EXIT_MOVING;
        return true;
    }

    pf->stage_index++;
    pf->edge_index = 0;
    pf->status = PF_STATUS_STAGE_READY;
    return true;
}

void nav_path_follower_stop(nav_path_follower_t *pf,
                            nav_chassis_ctrl_t *chassis)
{
    if (chassis != NULL) {
        nav_chassis_stop(chassis);
    }
    if (pf != NULL) {
        memset(pf, 0, sizeof(*pf));
    }
}
