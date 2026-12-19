#include "Route_Run.h"

#include <math.h>

#include "Chassis_Ctrl.h"
#include "Map_Plan.h"
#include "Odom_Pos.h"

Route_State Route_CurState = ROUTE_IDLE;
Route_Fault Route_CurFault = ROUTE_ERR_NONE;
uint8_t Route_StageIdx = 0;
uint8_t Route_DoneStage = STAGE_NONE;
int32_t Route_CurEdge = 0;
float Route_TgtX = 0.0f, Route_TgtY = 0.0f, Route_TgtYaw = 0.0f;

static uint8_t s_edge_idx = 0;

static void SetFault(Route_Fault err);
static void GoNextEdge(void);
static void OnEdgeArrived(void);
static bool SubmitForward(void);
static bool GetLeavePoint(uint8_t stage, float *x, float *y, float *yaw);

/* ==================== 1. 对外接口 ==================== */

bool Route_Start(void)
{
    Route_CurState = ROUTE_IDLE;
    Route_CurFault = ROUTE_ERR_NONE;
    Route_StageIdx = 0;
    Route_DoneStage = STAGE_NONE;
    Route_CurEdge = 0;
    s_edge_idx = 0;

    if (Map_Plan.start_zone != Map_GetStartZone()) {
        SetFault(ROUTE_ERR_PLAN);
        return false;
    }
    for (int st = 0; st < STAGE_NUM; st++) {
        if (!Map_Plan.ok[st] || Map_Plan.len[st] <= 0 || Map_Plan.len[st] > MAP_MAX_PATH_LEN) {
            SetFault(ROUTE_ERR_PLAN);
            return false;
        }
    }

    /* 第一步：保持摆车朝向移出启停区蓝块到安全角点 */
    Route_TgtX = Map_Start.exit_x;
    Route_TgtY = Map_Start.exit_y;
    Route_TgtYaw = Map_Start.exit_yaw;
    if (!Chassis_GoToLimit(Route_TgtX, Route_TgtY, Route_TgtYaw, CAR_EXIT_RPM, true)) {
        SetFault(ROUTE_ERR_CHASSIS);
        return false;
    }
    Route_CurState = ROUTE_EXIT_START;
    return true;
}

void Route_Step(void)
{
    if (Route_CurState == ROUTE_IDLE || Route_CurState == ROUTE_WAIT_ACTION ||
        Route_CurState == ROUTE_DONE || Route_CurState == ROUTE_FAULT) {
        return;
    }
    if (Chassis_CurState == CHASSIS_FAULT) {
        SetFault(ROUTE_ERR_CHASSIS);
        return;
    }
    if (Chassis_CurState != CHASSIS_DONE) {
        return;
    }

    switch (Route_CurState) {
        case ROUTE_EXIT_START:
            if (hypotf(Odom_X - Map_Start.exit_x, Odom_Y - Map_Start.exit_y) > Chassis_Param.pass_pos) {
                SetFault(ROUTE_ERR_CHASSIS);
                return;
            }
            GoNextEdge();
            break;

        case ROUTE_TURN:
            if (!SubmitForward()) {
                SetFault(ROUTE_ERR_CHASSIS);
                return;
            }
            Route_CurState = ROUTE_MOVE;
            break;

        case ROUTE_MOVE:
            OnEdgeArrived();
            break;

        case ROUTE_DOCK_TURN:
        case ROUTE_PARK_MOVE:
            Route_CurState = ROUTE_WAIT_ACTION;
            break;

        case ROUTE_LEAVE_STATION:
            Route_StageIdx++;
            s_edge_idx = 0;
            GoNextEdge();
            break;

        case ROUTE_NEXT_READY:
            GoNextEdge();
            break;

        case ROUTE_PARK_TURN:
            Route_TgtX = Map_Start.park_x;
            Route_TgtY = Map_Start.park_y;
            Route_TgtYaw = Map_Start.park_yaw;
            if (!Chassis_GoToLimit(Route_TgtX, Route_TgtY, Route_TgtYaw, CAR_PARK_RPM, false)) {
                SetFault(ROUTE_ERR_CHASSIS);
                return;
            }
            Route_CurState = ROUTE_PARK_MOVE;
            break;

        default:
            break;
    }
}

bool Route_Continue(void)
{
    if (Route_CurState != ROUTE_WAIT_ACTION) {
        return false;
    }
    if (Route_DoneStage >= STAGE_GO_HOME) {
        Route_CurState = ROUTE_DONE;
        return true;
    }

    float lx = 0.0f, ly = 0.0f, lyaw = 0.0f;
    if (GetLeavePoint(Route_DoneStage, &lx, &ly, &lyaw)) {
        Route_TgtX = lx;
        Route_TgtY = ly;
        Route_TgtYaw = lyaw;
        if (!Chassis_GoToLimit(lx, ly, lyaw, CAR_LEAVE_RPM, true)) {
            SetFault(ROUTE_ERR_CHASSIS);
            return false;
        }
        Route_CurState = ROUTE_LEAVE_STATION;
        return true;
    }

    Route_StageIdx++;
    s_edge_idx = 0;
    Route_CurState = ROUTE_NEXT_READY;
    return true;
}

void Route_Stop(void)
{
    Chassis_Stop();
    Route_CurState = ROUTE_IDLE;
    Route_CurFault = ROUTE_ERR_NONE;
    Route_StageIdx = 0;
    Route_DoneStage = STAGE_NONE;
    Route_CurEdge = 0;
    s_edge_idx = 0;
}

/* ==================== 2. 内部阶段切换 ==================== */

static void SetFault(Route_Fault err)
{
    Route_CurFault = err;
    Route_CurState = ROUTE_FAULT;
    Chassis_Stop();
}

static bool SubmitForward(void)
{
    bool is_last = (Route_StageIdx == STAGE_GO_HOME) &&
                   ((int32_t)(s_edge_idx + 1) >= Map_Plan.len[Route_StageIdx]);
    return Chassis_GoToLimit(Route_TgtX, Route_TgtY, Route_TgtYaw, Chassis_Param.max_rpm, !is_last);
}

static void GoNextEdge(void)
{
    if (s_edge_idx >= (uint8_t)Map_Plan.len[Route_StageIdx]) {
        SetFault(ROUTE_ERR_EDGE);
        return;
    }

    int32_t se = Map_Plan.edge_path[Route_StageIdx][s_edge_idx];
    float sx = 0.0f, sy = 0.0f, tx = 0.0f, ty = 0.0f;
    if (!Map_GetEdgePoints(se, &sx, &sy, &tx, &ty)) {
        SetFault(ROUTE_ERR_EDGE);
        return;
    }
    float dx = tx - sx, dy = ty - sy;
    if (fabsf(dx) < 0.1f && fabsf(dy) < 0.1f) {
        SetFault(ROUTE_ERR_EDGE);
        return;
    }

    float yaw = Math_RadToDeg(atan2f(-dx, dy));
    Route_CurEdge = se;
    Route_TgtX = tx;
    Route_TgtY = ty;
    Route_TgtYaw = yaw;

    /* 车头已经对准就直接往前开，省一次原地停转 */
    bool yaw_ok = Odom_Valid &&
                  (fabsf(Math_Wrap180(yaw - Odom_Yaw)) <= Chassis_Param.pass_yaw) &&
                  (fabsf(Odom_Wz) <= Chassis_Param.pass_wz);
    if (yaw_ok) {
        if (!SubmitForward()) {
            SetFault(ROUTE_ERR_CHASSIS);
            return;
        }
        Route_CurState = ROUTE_MOVE;
        return;
    }

    if (!Chassis_TurnToPass(yaw)) {
        SetFault(ROUTE_ERR_CHASSIS);
        return;
    }
    Route_CurState = ROUTE_TURN;
}

static void OnEdgeArrived(void)
{
    s_edge_idx++;
    if ((int32_t)s_edge_idx < Map_Plan.len[Route_StageIdx]) {
        GoNextEdge();
        return;
    }

    Route_DoneStage = Route_StageIdx;
    Route_CurEdge = 0;

    if (Route_DoneStage == STAGE_GO_HOME && Map_Start.need_park) {
        Route_TgtYaw = Map_Start.park_yaw;
        if (!Chassis_TurnTo(Map_Start.park_yaw)) {
            SetFault(ROUTE_ERR_CHASSIS);
            return;
        }
        Route_CurState = ROUTE_PARK_TURN;
        return;
    }

    float dock_yaw = 0.0f;
    if (Map_GetDockYaw((int32_t)Route_DoneStage, &dock_yaw)) {
        Route_TgtYaw = dock_yaw;
        if (!Chassis_TurnTo(dock_yaw)) {
            SetFault(ROUTE_ERR_CHASSIS);
            return;
        }
        Route_CurState = ROUTE_DOCK_TURN;
        return;
    }
    Route_CurState = ROUTE_WAIT_ACTION;
}

static bool GetLeavePoint(uint8_t stage, float *x, float *y, float *yaw)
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
