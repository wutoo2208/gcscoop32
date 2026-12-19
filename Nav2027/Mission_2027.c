#include "Mission_2027.h"

#include <stddef.h>
#include <string.h>

#include "Board_BSP.h"
#include "Car_Config.h"

Mission_Ctx g_mission;

/* 内部工位占位函数（正式车装好机械臂与视觉后，直接在这几个函数里填动作即可） */
static void Station_DoQrCode(Task_Info *task);
static void Station_DoRawArea(Task_Info *task, uint8_t batch);
static void Station_DoProcessArea(Task_Info *task, uint8_t batch);
static void Station_DoStorageArea(Task_Info *task, uint8_t batch);
static void Station_ShowFinish(Task_Info *task);

static bool DefaultStationHook(uint8_t stage, Task_Info *task, void *ctx);
static void EnterFault(Mission_Ctx *m, Mission_Fault err);
static void StartLidarScan(Mission_Ctx *m, uint32_t now_ms);
static void StopLidarScan(void);
static bool StartPlanningAndRoute(Mission_Ctx *m);
static void StepRunning(Mission_Ctx *m, uint32_t now_ms);

/* ==================== 1. 比赛主流程剧本（从上往下直接读） ==================== */

/**
  * @brief  Nav2027Bench 目标主入口：按比赛顺序依次跑完 8 段任务
  */
void Mission_Run(void)
{
    Mission_Init(&g_mission, NULL);

    /* 1. 读 1/2 区拨码 -> 等唯一启动键 -> 里程计零点对齐 */
    if (!Mission_WaitStartAndAlign(&g_mission)) {
        goto mission_fault;
    }

    /* 2. 原地扫障（12圈投票，超时4.5s自动降级无障） -> A* 算完 8 段路线 */
    if (!Mission_ScanAndPlan(&g_mission)) {
        goto mission_fault;
    }

    /* 3. 第一轮：扫码 -> 原料 -> 粗加工 -> 暂存底层 */
    if (!Mission_DriveToStage(&g_mission, STAGE_QRCODE)) {
        goto mission_fault;
    }
    Station_DoQrCode(&g_mission.task);

    if (!Mission_DriveToStage(&g_mission, STAGE_RAW_1)) {
        goto mission_fault;
    }
    Station_DoRawArea(&g_mission.task, 1);

    if (!Mission_DriveToStage(&g_mission, STAGE_PROC_1)) {
        goto mission_fault;
    }
    Station_DoProcessArea(&g_mission.task, 1);

    if (!Mission_DriveToStage(&g_mission, STAGE_SAVE_1)) {
        goto mission_fault;
    }
    Station_DoStorageArea(&g_mission.task, 1);

    /* 4. 第二轮：原料 -> 粗加工 -> 暂存同色码垛 */
    if (!Mission_DriveToStage(&g_mission, STAGE_RAW_2)) {
        goto mission_fault;
    }
    Station_DoRawArea(&g_mission.task, 2);

    if (!Mission_DriveToStage(&g_mission, STAGE_PROC_2)) {
        goto mission_fault;
    }
    Station_DoProcessArea(&g_mission.task, 2);

    if (!Mission_DriveToStage(&g_mission, STAGE_SAVE_2)) {
        goto mission_fault;
    }
    Station_DoStorageArea(&g_mission.task, 2);

    /* 5. 精准回库停稳并刷新串口屏统计 */
    if (!Mission_DriveToStage(&g_mission, STAGE_GO_HOME)) {
        goto mission_fault;
    }
    Station_ShowFinish(&g_mission.task);

    for (;;) {
        BSP_LedHeartbeat(BSP_GetMs(), false);
    }

mission_fault:
    BSP_MotorStop();
    for (;;) {
        BSP_LedHeartbeat(BSP_GetMs(), true);
    }
}

/* ==================== 2. 顺叙模式使用的三个清晰步骤函数 ==================== */

bool Mission_WaitStartAndAlign(Mission_Ctx *m)
{
    if (m == NULL) {
        return false;
    }
    for (;;) {
        if (BSP_TakeTick20ms()) {
            uint32_t now_ms = BSP_GetMs();
            Mission_Step20ms(m, now_ms);
            BSP_LedHeartbeat(now_ms, m->state == MISSION_FAULT);

            if (m->state == MISSION_SCAN_LIDAR || m->state == MISSION_PLAN_PATH) {
                return true;
            }
            if (m->state == MISSION_FAULT) {
                return false;
            }
        }
    }
}

bool Mission_ScanAndPlan(Mission_Ctx *m)
{
    if (m == NULL) {
        return false;
    }
    for (;;) {
        uint32_t now_ms = BSP_GetMs();
        if (m->state == MISSION_SCAN_LIDAR) {
            (void)BSP_LidarRead(&m->lidar, now_ms);    // 高频排干 1Mbps 雷达 DMA
        }
        if (BSP_TakeTick20ms()) {
            Mission_Step20ms(m, now_ms);
            BSP_LedHeartbeat(now_ms, m->state == MISSION_FAULT);

            if (m->state == MISSION_RUNNING) {
                return true;
            }
            if (m->state == MISSION_FAULT) {
                return false;
            }
        }
    }
}

bool Mission_DriveToStage(Mission_Ctx *m, Stage_Id stage)
{
    if (m == NULL) {
        return false;
    }
    if (m->state == MISSION_PLAN_PATH) {
        if (!StartPlanningAndRoute(m)) {
            return false;
        }
    }
    if (m->state != MISSION_RUNNING) {
        return false;
    }

    /* 阻塞式机械臂动作结束后先刷一遍里程计 DMA，避免误报超时 */
    (void)BSP_OdomRead(&m->odom, BSP_GetMs());
    if (m->route.state == ROUTE_WAIT_ACTION) {
        if (!Route_Continue(&m->route, &m->chassis)) {
            EnterFault(m, MISSION_ERR_ROUTE);
            return false;
        }
    }

    for (;;) {
        if (!BSP_TakeTick20ms()) {
            continue;
        }
        uint32_t now_ms = BSP_GetMs();
        BSP_LedHeartbeat(now_ms, m->state == MISSION_FAULT);
        (void)BSP_OdomRead(&m->odom, now_ms);

        Odom_Pose pose;
        if (!Odom_GetPose(&m->odom, now_ms, ODOM_TIMEOUT_MS, &pose)) {
            Route_Stop(&m->route, &m->chassis);
            EnterFault(m, MISSION_ERR_ODOM);
            return false;
        }

        Chassis_Out out;
        Chassis_Update(&m->chassis, &pose, (float)CAR_CTRL_PERIOD_MS * 0.001f, now_ms, &out);
        if (out.state == CHASSIS_FAULT) {
            Route_Stop(&m->route, &m->chassis);
            EnterFault(m, MISSION_ERR_ROUTE);
            return false;
        }

        BSP_MotorSetRpm(out.wheel_rpm);
        Route_Step(&m->route, &m->chassis, &pose);

        if (m->route.state == ROUTE_FAULT) {
            EnterFault(m, MISSION_ERR_ROUTE);
            return false;
        }
        if (m->route.state == ROUTE_WAIT_ACTION && m->route.done_stage == (uint8_t)stage) {
            BSP_MotorStop();
            if (stage == STAGE_GO_HOME) {
                (void)Route_Continue(&m->route, &m->chassis);
                m->state = MISSION_DONE;
            }
            return true;
        }
        if (m->route.state == ROUTE_DONE) {
            BSP_MotorStop();
            m->state = MISSION_DONE;
            return true;
        }
    }
}

/* ==================== 3. 非阻塞单步接口（PC 仿真与端到端测试用） ==================== */

void Mission_Init(Mission_Ctx *m, const Mission_Hooks *hooks)
{
    if (m == NULL) {
        return;
    }
    Odom_Type odom_type = (Odom_Type)ODOM_TYPE_DEFAULT;
    memset(m, 0, sizeof(*m));
    m->use_lidar = (USE_LIDAR_DEFAULT != 0);
    if (hooks != NULL) {
        m->hooks = *hooks;
    } else {
        m->hooks.on_station = DefaultStationHook;
    }

    Map_Init();
    Odom_Init(&m->odom, odom_type, NULL);
    (void)Chassis_Init(&m->chassis, NULL);
    BSP_NavInit(odom_type);

    m->state = MISSION_WAIT_START;
    m->enter_ms = BSP_GetMs();
}

void Mission_Step20ms(Mission_Ctx *m, uint32_t now_ms)
{
    if (m == NULL) {
        return;
    }

    (void)BSP_OdomRead(&m->odom, now_ms);
    if (m->state == MISSION_SCAN_LIDAR) {
        (void)BSP_LidarRead(&m->lidar, now_ms);
    }

    switch (m->state) {
        case MISSION_WAIT_START:
            m->start_zone = BSP_ReadZoneSwitch();
            (void)Map_SetStartZone(m->start_zone);
            if (BSP_IsStartPressed()) {
                m->enter_ms = now_ms;
                m->state = MISSION_WAIT_ODOM;
            }
            break;

        case MISSION_WAIT_ODOM:
            if (m->odom.has_raw) {
                const Map_StartInfo *info = Map_GetStartInfo();
                (void)Odom_AlignZero(&m->odom, info->init_x, info->init_y, info->init_yaw);
                if (m->use_lidar) {
                    StartLidarScan(m, now_ms);
                } else {
                    m->obs_cnt = 0;
                    m->state = MISSION_PLAN_PATH;
                }
                break;
            }
            if ((uint32_t)(now_ms - m->enter_ms) >= BSP_ODOM_WAIT_MS) {
                EnterFault(m, MISSION_ERR_ODOM);
            }
            break;

        case MISSION_SCAN_LIDAR:
            Lidar_CheckTimeout(&m->lidar, now_ms);
            if (Lidar_IsDone(&m->lidar)) {
                StopLidarScan();
                m->obs_cnt = Lidar_GetObstacles(&m->lidar, m->obs_grids, MAP_GRID_NUM);
                if (m->obs_cnt < 0) {
                    m->obs_cnt = 0;
                }
                m->state = MISSION_PLAN_PATH;
            } else if (Lidar_HasError(&m->lidar)) {
                /* 扫障超时后安全降级为无新增障碍直接规划发车，防 15s 不动判停 */
                StopLidarScan();
                m->obs_cnt = 0;
                m->state = MISSION_PLAN_PATH;
            }
            break;

        case MISSION_PLAN_PATH:
            (void)StartPlanningAndRoute(m);
            break;

        case MISSION_RUNNING:
            StepRunning(m, now_ms);
            break;

        default:
            break;
    }
}

/* ==================== 4. 工位动作入口（以后直接往这里接机械臂与视觉） ==================== */

static void Station_DoQrCode(Task_Info *task)
{
    /* 裸走图阶段注入示例码，正式接树莓派串口后替换此处 */
    static const uint16_t demo[4] = {452, 321, 254, 312};
    if (task != NULL && Task_ParseGroups(demo, task)) {
        char cmd[64];
        if (Task_FormatScreenCode(task, "t0.txt", cmd, sizeof(cmd)) > 0) {
            BSP_ScreenSend(cmd);
        }
    }
}

static void Station_DoRawArea(Task_Info *task, uint8_t batch)
{
    (void)task;
    (void)batch;
    /* 以后在此接入原料转盘视觉定位与抓取 3 个物块（动作期间可周期调用 BSP_OdomRead） */
}

static void Station_DoProcessArea(Task_Info *task, uint8_t batch)
{
    (void)task;
    (void)batch;
    /* 以后在此接入粗加工区色环定标与放/取物块 */
}

static void Station_DoStorageArea(Task_Info *task, uint8_t batch)
{
    (void)task;
    (void)batch;
    /* 以后在此接入暂存区放置（第2批用 task->stack_ring[i] 同色码垛） */
}

static void Station_ShowFinish(Task_Info *task)
{
    char cmd[64];
    if (task != NULL && Task_FormatScreenStats(task, "t1.txt", cmd, sizeof(cmd)) > 0) {
        BSP_ScreenSend(cmd);
    }
}

/* ==================== 5. 内部辅助函数 ==================== */

static bool DefaultStationHook(uint8_t stage, Task_Info *task, void *ctx)
{
    (void)ctx;
    if (stage == STAGE_QRCODE) {
        Station_DoQrCode(task);
    }
    return true;
}

static void EnterFault(Mission_Ctx *m, Mission_Fault err)
{
    m->fault = err;
    m->state = MISSION_FAULT;
    BSP_MotorStop();
}

static void StartLidarScan(Mission_Ctx *m, uint32_t now_ms)
{
    (void)BSP_LidarRead(&m->lidar, now_ms);            // 清空发令前的残留字节
    Lidar_Cfg cfg;
    Lidar_GetDefaultCfg(&cfg, m->start_zone);
    Lidar_Init(&m->lidar, &cfg, now_ms);

    uint8_t cmd[9];
    uint16_t len = Lidar_MakeDenseScanCmd(cmd);
    BSP_LidarSend(cmd, len);
    m->enter_ms = now_ms;
    m->state = MISSION_SCAN_LIDAR;
}

static void StopLidarScan(void)
{
    uint8_t cmd[2];
    BSP_LidarSend(cmd, Lidar_MakeStopCmd(cmd));
}

static bool StartPlanningAndRoute(Mission_Ctx *m)
{
    Map_PlanAll(m->obs_grids, m->obs_cnt, &m->plan);
    for (int st = 0; st < STAGE_NUM; st++) {
        if (!m->plan.ok[st]) {
            EnterFault(m, MISSION_ERR_NO_PATH);
            return false;
        }
    }
    if (!Route_Start(&m->route, &m->plan, &m->chassis)) {
        EnterFault(m, MISSION_ERR_ROUTE);
        return false;
    }
    BSP_MotorEnable(true);
    m->state = MISSION_RUNNING;
    return true;
}

static void StepRunning(Mission_Ctx *m, uint32_t now_ms)
{
    Odom_Pose pose;
    if (!Odom_GetPose(&m->odom, now_ms, ODOM_TIMEOUT_MS, &pose)) {
        Route_Stop(&m->route, &m->chassis);
        EnterFault(m, MISSION_ERR_ODOM);
        return;
    }

    Chassis_Out out;
    Chassis_Update(&m->chassis, &pose, (float)CAR_CTRL_PERIOD_MS * 0.001f, now_ms, &out);
    if (out.state == CHASSIS_FAULT) {
        Route_Stop(&m->route, &m->chassis);
        EnterFault(m, MISSION_ERR_ROUTE);
        return;
    }

    BSP_MotorSetRpm(out.wheel_rpm);
    Route_Step(&m->route, &m->chassis, &pose);

    if (m->route.state == ROUTE_WAIT_ACTION) {
        bool done = true;
        if (m->hooks.on_station != NULL) {
            done = m->hooks.on_station(m->route.done_stage, &m->task, m->hooks.ctx);
        }
        if (done) {
            (void)Route_Continue(&m->route, &m->chassis);
        }
    }

    if (m->route.state == ROUTE_FAULT) {
        EnterFault(m, MISSION_ERR_ROUTE);
    } else if (m->route.state == ROUTE_DONE) {
        BSP_MotorStop();
        Station_ShowFinish(&m->task);
        m->state = MISSION_DONE;
    }
}
