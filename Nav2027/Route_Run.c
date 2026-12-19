#include "Route_Run.h"

#include <math.h>
#include <string.h>

/*
 * 走图流程：
 *   出库平移 -> 逐边(需要则转向 -> 直行) -> 工位对接转向 -> 停稳等动作(ROUTE_WAIT_ACTION)
 *            -> 上层调用 Route_Continue() -> 退回安全点 -> 下一段 ... -> 终局转正入库 -> DONE
 */

static void Route_SetFault(Route_Runner *rr, Chassis_Ctrl *chassis, Route_Fault err);
static void Route_GoNextEdge(Route_Runner *rr, Chassis_Ctrl *chassis, const Odom_Pose *pose);
static void Route_OnEdgeArrived(Route_Runner *rr, Chassis_Ctrl *chassis, const Odom_Pose *pose);
static bool Route_SubmitForward(Route_Runner *rr, Chassis_Ctrl *chassis);
static bool Route_GetLeavePoint(uint8_t stage, float *x, float *y, float *yaw);

/* ==================== 1. 对外控制接口 ==================== */

bool Route_Start(Route_Runner *rr, const Map_PlanResult *plan, Chassis_Ctrl *chassis)
{
    if (rr == NULL || chassis == NULL) {
        return false;
    }
    memset(rr, 0, sizeof(*rr));

    if (plan == NULL || plan->start_zone != Map_GetStartZone()) {
        Route_SetFault(rr, chassis, ROUTE_ERR_PLAN);
        return false;
    }

    uint16_t total = 0;
    for (int st = 0; st < STAGE_NUM; st++) {
        if (!plan->ok[st] || plan->len[st] <= 0 || plan->len[st] > MAP_MAX_PATH_LEN) {
            Route_SetFault(rr, chassis, ROUTE_ERR_PLAN);
            return false;
        }
        total = (uint16_t)(total + (uint16_t)plan->len[st]);
    }

    rr->plan = *plan;
    rr->start_info = *Map_GetStartInfo();
    rr->done_stage = STAGE_NONE;
    rr->total_wp = total;

    /* 第一步：保持摆车朝向全向移出蓝块到安全角点 */
    rr->tgt_x = rr->start_info.exit_x;
    rr->tgt_y = rr->start_info.exit_y;
    rr->tgt_yaw = rr->start_info.exit_yaw;
    if (!Chassis_GoToXYLimit(chassis, rr->tgt_x, rr->tgt_y, rr->tgt_yaw, CAR_EXIT_RPM, true)) {
        Route_SetFault(rr, chassis, ROUTE_ERR_CHASSIS);
        return false;
    }
    rr->state = ROUTE_EXIT_START;
    return true;
}

void Route_Step(Route_Runner *rr, Chassis_Ctrl *chassis, const Odom_Pose *pose)
{
    if (rr == NULL || chassis == NULL) {
        return;
    }
    if (rr->state == ROUTE_IDLE || rr->state == ROUTE_WAIT_ACTION ||
        rr->state == ROUTE_DONE || rr->state == ROUTE_FAULT) {
        return;
    }
    if (chassis->state == CHASSIS_FAULT) {
        Route_SetFault(rr, chassis, ROUTE_ERR_CHASSIS);
        return;
    }
    if (chassis->state != CHASSIS_DONE) {
        return;                                 // 还在运动中，继续等到位
    }

    switch (rr->state) {
        case ROUTE_EXIT_START:
            if (pose == NULL ||
                hypotf(pose->x - rr->start_info.exit_x, pose->y - rr->start_info.exit_y) > chassis->cfg.pass_pos) {
                Route_SetFault(rr, chassis, ROUTE_ERR_CHASSIS);
                return;
            }
            rr->exit_done = true;
            Route_GoNextEdge(rr, chassis, pose);
            break;

        case ROUTE_TURN:
            if (!Route_SubmitForward(rr, chassis)) {
                Route_SetFault(rr, chassis, ROUTE_ERR_CHASSIS);
                return;
            }
            rr->state = ROUTE_MOVE;
            break;

        case ROUTE_MOVE:
            Route_OnEdgeArrived(rr, chassis, pose);
            break;

        case ROUTE_DOCK_TURN:
        case ROUTE_PARK_MOVE:
            rr->state = ROUTE_WAIT_ACTION;
            break;

        case ROUTE_LEAVE_STATION:
            rr->stage_idx++;
            rr->edge_idx = 0;
            Route_GoNextEdge(rr, chassis, pose);
            break;

        case ROUTE_NEXT_READY:
            Route_GoNextEdge(rr, chassis, pose);
            break;

        case ROUTE_PARK_TURN:
            rr->tgt_x = rr->start_info.park_x;
            rr->tgt_y = rr->start_info.park_y;
            rr->tgt_yaw = rr->start_info.park_yaw;
            if (!Chassis_GoToXYLimit(chassis, rr->tgt_x, rr->tgt_y, rr->tgt_yaw, CAR_PARK_RPM, false)) {
                Route_SetFault(rr, chassis, ROUTE_ERR_CHASSIS);
                return;
            }
            rr->state = ROUTE_PARK_MOVE;
            break;

        default:
            break;
    }
}

bool Route_Continue(Route_Runner *rr, Chassis_Ctrl *chassis)
{
    if (rr == NULL || chassis == NULL || rr->state != ROUTE_WAIT_ACTION) {
        return false;
    }
    if (rr->done_stage >= STAGE_GO_HOME) {
        rr->state = ROUTE_DONE;
        return true;
    }

    float lx = 0.0f, ly = 0.0f, lyaw = 0.0f;
    if (Route_GetLeavePoint(rr->done_stage, &lx, &ly, &lyaw)) {
        rr->tgt_x = lx;
        rr->tgt_y = ly;
        rr->tgt_yaw = lyaw;
        if (!Chassis_GoToXYLimit(chassis, lx, ly, lyaw, CAR_LEAVE_RPM, true)) {
            Route_SetFault(rr, chassis, ROUTE_ERR_CHASSIS);
            return false;
        }
        rr->state = ROUTE_LEAVE_STATION;
        return true;
    }

    rr->stage_idx++;
    rr->edge_idx = 0;
    rr->state = ROUTE_NEXT_READY;
    return true;
}

void Route_Stop(Route_Runner *rr, Chassis_Ctrl *chassis)
{
    if (chassis != NULL) {
        Chassis_Stop(chassis);
    }
    if (rr != NULL) {
        memset(rr, 0, sizeof(*rr));
    }
}

/* ==================== 2. 内部阶段切换辅助 ==================== */

static void Route_SetFault(Route_Runner *rr, Chassis_Ctrl *chassis, Route_Fault err)
{
    rr->fault = err;
    rr->state = ROUTE_FAULT;
    if (chassis != NULL) {
        Chassis_Stop(chassis);
    }
}

static bool Route_SubmitForward(Route_Runner *rr, Chassis_Ctrl *chassis)
{
    bool is_last = (rr->stage_idx == STAGE_GO_HOME) &&
                   ((int32_t)(rr->edge_idx + 1) >= rr->plan.len[rr->stage_idx]);
    bool pass_mode = !is_last;
    return Chassis_GoToXYLimit(chassis, rr->tgt_x, rr->tgt_y, rr->tgt_yaw,
                               chassis->cfg.max_rpm, pass_mode);
}

static void Route_GoNextEdge(Route_Runner *rr, Chassis_Ctrl *chassis, const Odom_Pose *pose)
{
    if (rr->edge_idx >= (uint8_t)rr->plan.len[rr->stage_idx]) {
        Route_SetFault(rr, chassis, ROUTE_ERR_EDGE);
        return;
    }

    int32_t se = rr->plan.edge_path[rr->stage_idx][rr->edge_idx];
    float sx = 0.0f, sy = 0.0f, tx = 0.0f, ty = 0.0f;
    if (!Map_GetEdgePoints(se, &sx, &sy, &tx, &ty)) {
        Route_SetFault(rr, chassis, ROUTE_ERR_EDGE);
        return;
    }
    float dx = tx - sx;
    float dy = ty - sy;
    if (fabsf(dx) < 0.1f && fabsf(dy) < 0.1f) {
        Route_SetFault(rr, chassis, ROUTE_ERR_EDGE);
        return;
    }

    float yaw = Math_RadToDeg(atan2f(-dx, dy));
    rr->cur_edge = se;
    rr->tgt_x = tx;
    rr->tgt_y = ty;
    rr->tgt_yaw = yaw;
    rr->turn_skipped = false;

    /* 车头已经对准通道方向就直接往前开，省一次原地停转 */
    bool yaw_ok = (pose != NULL && pose->valid) &&
                  (fabsf(Math_Wrap180(yaw - pose->yaw)) <= chassis->cfg.pass_yaw) &&
                  (fabsf(pose->wz) <= chassis->cfg.pass_wz);
    if (yaw_ok) {
        if (!Route_SubmitForward(rr, chassis)) {
            Route_SetFault(rr, chassis, ROUTE_ERR_CHASSIS);
            return;
        }
        rr->turn_skipped = true;
        rr->skip_turns++;
        rr->state = ROUTE_MOVE;
        return;
    }

    if (!Chassis_TurnToPass(chassis, yaw)) {
        Route_SetFault(rr, chassis, ROUTE_ERR_CHASSIS);
        return;
    }
    rr->state = ROUTE_TURN;
}

static void Route_OnEdgeArrived(Route_Runner *rr, Chassis_Ctrl *chassis, const Odom_Pose *pose)
{
    rr->done_wp++;
    rr->edge_idx++;

    if ((int32_t)rr->edge_idx < rr->plan.len[rr->stage_idx]) {
        Route_GoNextEdge(rr, chassis, pose);
        return;
    }

    rr->done_stage = rr->stage_idx;
    rr->cur_edge = 0;

    if (rr->done_stage == STAGE_GO_HOME && rr->start_info.need_park) {
        rr->tgt_yaw = rr->start_info.park_yaw;
        if (!Chassis_TurnTo(chassis, rr->start_info.park_yaw)) {
            Route_SetFault(rr, chassis, ROUTE_ERR_CHASSIS);
            return;
        }
        rr->state = ROUTE_PARK_TURN;
        return;
    }

    float dock_yaw = 0.0f;
    if (Map_GetDockYaw((int32_t)rr->done_stage, &dock_yaw)) {
        rr->tgt_yaw = dock_yaw;
        if (!Chassis_TurnTo(chassis, dock_yaw)) {
            Route_SetFault(rr, chassis, ROUTE_ERR_CHASSIS);
            return;
        }
        rr->state = ROUTE_DOCK_TURN;
        return;
    }
    rr->state = ROUTE_WAIT_ACTION;
}

static bool Route_GetLeavePoint(uint8_t stage, float *x, float *y, float *yaw)
{
    switch ((Stage_Id)stage) {
        case STAGE_RAW_1:
        case STAGE_RAW_2:
            *x = LEAVE_RAW_X;  *y = LEAVE_RAW_Y;  *yaw = DOCK_YAW_RAW;  return true;
        case STAGE_PROC_1:
        case STAGE_PROC_2:
            *x = LEAVE_PROC_X; *y = LEAVE_PROC_Y; *yaw = DOCK_YAW_PROC; return true;
        case STAGE_SAVE_1:
        case STAGE_SAVE_2:
            *x = LEAVE_SAVE_X; *y = LEAVE_SAVE_Y; *yaw = DOCK_YAW_SAVE; return true;
        default:
            return false;
    }
}
