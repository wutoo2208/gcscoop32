#include "Route_Run.h"

#include <math.h>

#include "Chassis_Ctrl.h"
#include "Map_Plan.h"
#include "Odom_Pos.h"

/*
 * ============================================================================
 * 走图状态转移流程图：
 *
 *   [EXIT_START] -> [TURN?] -> [MOVE] -> (还有下一边?) --是--> 下一边
 *                                 |
 *                                 否 (到阶段终点)
 *                                 +--> (回库段?) --是--> [PARK_TURN] -> [PARK_MOVE] -> [WAIT_ACTION] -> [DONE]
 *                                 +--> (有对接角?) -是-> [DOCK_TURN] -> [WAIT_ACTION]
 *                                 |                                          | (Route_Continue)
 *                                 |                                   (需要退库?) --是--> [LEAVE_STATION] -> 下一阶段
 *                                 |                                               --否--> [NEXT_READY]    -> 下一阶段
 *   说明：若车头与下一边方向误差已在 pass_yaw/pass_wz 内，则跳过 [TURN] 直接直行。
 * ============================================================================
 */

/* 对外可见的走图状态变量 */
Route_State Route_CurState = ROUTE_IDLE;            // 当前状态机状态
Route_Fault Route_CurFault = ROUTE_ERR_NONE;        // 故障码
uint8_t Route_StageIdx = 0;                         // 当前阶段索引 (0~7)
uint8_t Route_DoneStage = STAGE_NONE;               // 刚到达等待动作的阶段号
int32_t Route_CurEdge = 0;                          // 当前有向边号
float Route_TgtX = 0.0f, Route_TgtY = 0.0f, Route_TgtYaw = 0.0f; // 当前下发目标

/* 当前阶段内已执行的边序号 */
static uint8_t s_edge_idx = 0;

/* 内部辅助函数声明 */
static void SetFault(Route_Fault err);
static void GoNextEdge(void);
static void OnEdgeArrived(void);
static bool SubmitForward(void);
static bool GetLeavePoint(uint8_t stage, float *x, float *y, float *yaw);

/* ==================== 1. 对外接口 ==================== */

/**
  * 函    数：校验规划结果并启动全程走图
  * 参    数：无
  * 返 回 值：true=成功发出出库指令；false=规划非法或底盘拒收
  */
bool Route_Start(void)
{
    /* 先清空运行游标 */
    Route_CurState = ROUTE_IDLE;
    Route_CurFault = ROUTE_ERR_NONE;
    Route_StageIdx = 0;
    Route_DoneStage = STAGE_NONE;
    Route_CurEdge = 0;
    s_edge_idx = 0;

    /* 1. 确认规划结果对应的启停区与当前设置一致，且 8 段全部有有效路径 */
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

    /* 2. 第一步：保持摆车朝向低速移出启停区蓝块到出口节点（宽松过点模式） */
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

/**
  * 函    数：每 20ms 推进一次走图状态机
  * 参    数：无
  * 返 回 值：无
  */
void Route_Step(void)
{
    /* 空闲、等待动作、完成或故障态不主动推进 */
    if (Route_CurState == ROUTE_IDLE || Route_CurState == ROUTE_WAIT_ACTION ||
        Route_CurState == ROUTE_DONE || Route_CurState == ROUTE_FAULT) {
        return;
    }
    /* 底层底盘故障立刻同步上报 */
    if (Chassis_CurState == CHASSIS_FAULT) {
        SetFault(ROUTE_ERR_CHASSIS);
        return;
    }
    /* 底层尚未完成当前微动作则继续等待 */
    if (Chassis_CurState != CHASSIS_DONE) {
        return;
    }

    switch (Route_CurState) {
        case ROUTE_EXIT_START:
            /* 出库完毕再次核对是否确实到达出口容差内，防止意外漂移 */
            if (hypotf(Odom_X - Map_Start.exit_x, Odom_Y - Map_Start.exit_y) > Chassis_Param.pass_pos) {
                SetFault(ROUTE_ERR_CHASSIS);
                return;
            }
            GoNextEdge();                           // 开始走第 0 段第一条边
            break;

        case ROUTE_TURN:
            /* 节点原地转正后，沿本条通道边向前直行 */
            if (!SubmitForward()) {
                SetFault(ROUTE_ERR_CHASSIS);
                return;
            }
            Route_CurState = ROUTE_MOVE;
            break;

        case ROUTE_MOVE:
            OnEdgeArrived();                        // 到达边终点，判断下一边或进入工位对接
            break;

        case ROUTE_DOCK_TURN:
        case ROUTE_PARK_MOVE:
            /* 工位对接完成或终局停稳完成，切至 WAIT_ACTION 等待上层收尾/放行 */
            Route_CurState = ROUTE_WAIT_ACTION;
            break;

        case ROUTE_LEAVE_STATION:
            /* 已退回通道安全点，阶段索引 +1 并从新阶段第 0 条边继续 */
            Route_StageIdx++;
            s_edge_idx = 0;
            GoNextEdge();
            break;

        case ROUTE_NEXT_READY:
            /* 无需退库的阶段（如扫码区）直接启动下一阶段首边 */
            GoNextEdge();
            break;

        case ROUTE_PARK_TURN:
            /* 回库前已转正朝向，低速严格直入启停区蓝块中心 */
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

/**
  * 函    数：工位动作完成后放行进入下一段
  * 参    数：无
  * 返 回 值：true=放行成功；false=当前不是等待动作状态或底盘拒收
  */
bool Route_Continue(void)
{
    if (Route_CurState != ROUTE_WAIT_ACTION) {
        return false;
    }
    /* 若刚完成的是终局回库阶段，则宣告全程结束 */
    if (Route_DoneStage >= STAGE_GO_HOME) {
        Route_CurState = ROUTE_DONE;
        return true;
    }

    /* 原料/加工/暂存工位先保持对接朝向退回通道中心安全点，防止斜切撞台 */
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

    /* 无需退库的阶段（扫码区）直接推进阶段号并置位 NEXT_READY */
    Route_StageIdx++;
    s_edge_idx = 0;
    Route_CurState = ROUTE_NEXT_READY;
    return true;
}

/**
  * 函    数：急停并复位走图状态
  * 参    数：无
  * 返 回 值：无
  */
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

/**
  * 函    数：进入故障态并立即停止底盘
  * 参    数：err 故障码
  * 返 回 值：无
  */
static void SetFault(Route_Fault err)
{
    Route_CurFault = err;
    Route_CurState = ROUTE_FAULT;
    Chassis_Stop();
}

/**
  * 函    数：提交当前有向边的直行移动指令
  * 参    数：无
  * 返 回 值：true=提交成功；false=底盘拒收
  */
static bool SubmitForward(void)
{
    /* 回库阶段最后一条边采用严格模式（pass_mode=false）以稳停后再转正入库 */
    bool is_last = (Route_StageIdx == STAGE_GO_HOME) &&
                   ((int32_t)(s_edge_idx + 1) >= Map_Plan.len[Route_StageIdx]);
    return Chassis_GoToLimit(Route_TgtX, Route_TgtY, Route_TgtYaw, Chassis_Param.max_rpm, !is_last);
}

/**
  * 函    数：装载当前阶段的下一条规划边
  * 参    数：无
  * 返 回 值：无
  */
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
    if (fabsf(dx) < 0.1f && fabsf(dy) < 0.1f) {     // 防起终点重合产生 NaN 航向
        SetFault(ROUTE_ERR_EDGE);
        return;
    }

    /* 计算该有向边行驶方向对应的世界航向角 */
    float yaw = Math_RadToDeg(atan2f(-dx, dy));
    Route_CurEdge = se;
    Route_TgtX = tx;
    Route_TgtY = ty;
    Route_TgtYaw = yaw;

    /* 若车头朝向与角速度均已在宽松容差内，直接跳过原地停转以节省比赛时间 */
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

    /* 否则先在当前节点原地过渡转向对准边方向 */
    if (!Chassis_TurnToPass(yaw)) {
        SetFault(ROUTE_ERR_CHASSIS);
        return;
    }
    Route_CurState = ROUTE_TURN;
}

/**
  * 函    数：当前边终点到达后的分支处理
  * 参    数：无
  * 返 回 值：无
  */
static void OnEdgeArrived(void)
{
    s_edge_idx++;
    /* 本阶段还有后续边，继续推进下一边 */
    if ((int32_t)s_edge_idx < Map_Plan.len[Route_StageIdx]) {
        GoNextEdge();
        return;
    }

    /* 本阶段所有通道边已走完，记录完成阶段号 */
    Route_DoneStage = Route_StageIdx;
    Route_CurEdge = 0;

    /* 终局回库阶段：先严格转正回库角再低速直入蓝块 */
    if (Route_DoneStage == STAGE_GO_HOME && Map_Start.need_park) {
        Route_TgtYaw = Map_Start.park_yaw;
        if (!Chassis_TurnTo(Map_Start.park_yaw)) {
            SetFault(ROUTE_ERR_CHASSIS);
            return;
        }
        Route_CurState = ROUTE_PARK_TURN;
        return;
    }

    /* 普通工位阶段：若定义了对接朝向，则严格原地转向至对接角 */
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

/**
  * 函    数：查询工位动作完成后需要先退回的通道中心安全点
  * 参    数：stage 已完成的阶段号；x/y/yaw 输出安全点位姿
  * 返 回 值：true=需要退库；false=无需退库
  */
static bool GetLeavePoint(uint8_t stage, float *x, float *y, float *yaw)
{
    switch ((Stage_Id)stage) {
        case STAGE_RAW_1:
        case STAGE_RAW_2:
            *x = LEAVE_RAW_X;  *y = LEAVE_RAW_Y;  *yaw = DOCK_YAW_RAW;  return true;  // 原料转盘退回 N4
        case STAGE_PROC_1:
        case STAGE_PROC_2:
            *x = LEAVE_PROC_X; *y = LEAVE_PROC_Y; *yaw = DOCK_YAW_PROC; return true;  // 粗加工区退回 N3
        case STAGE_SAVE_1:
        case STAGE_SAVE_2:
            *x = LEAVE_SAVE_X; *y = LEAVE_SAVE_Y; *yaw = DOCK_YAW_SAVE; return true;  // 暂存区退回 N6
        default:
            return false;                                                             // 扫码区无需退库
    }
}
