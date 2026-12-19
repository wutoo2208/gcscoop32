#include "Mission_2027.h"

#include <stddef.h>
#include <string.h>

#include "Board_BSP.h"
#include "Car_Config.h"
#include "Chassis_Ctrl.h"
#include "Lidar_S2.h"
#include "Map_Plan.h"
#include "Odom_Pos.h"
#include "Route_Run.h"
#include "Task_Code.h"

/* 全局可观测状态 */
Mission_State Mission_CurState = MISSION_IDLE;
Mission_Fault Mission_CurFault = MISSION_ERR_NONE;
uint8_t Mission_StartZone = START_ZONE_1;
bool Mission_UseLidar = (USE_LIDAR_DEFAULT != 0);
int32_t Mission_ObsGrids[MAP_GRID_NUM];
int32_t Mission_ObsCnt = 0;

static uint32_t s_enter_ms = 0;
static Mission_StationFn s_station_cb = NULL;

/* 内部工位函数（以后装好机械臂和视觉直接往这里填动作） */
static void Station_DoQrCode(void);
static void Station_DoRawArea(uint8_t batch);
static void Station_DoProcessArea(uint8_t batch);
static void Station_DoStorageArea(uint8_t batch);
static void Station_ShowFinish(void);

static bool DefaultStationCb(uint8_t stage);
static void EnterFault(Mission_Fault err);
static void StartLidarScan(uint32_t now_ms);
static void StopLidarScan(void);
static bool StartPlanningAndRoute(void);
static void StepRunning(uint32_t now_ms);

/* ==================== 1. 比赛主流程剧本（像原 main.c 一样读） ==================== */

void Mission_Run(void)
{
    Mission_Init(NULL);

    /* 1. 选区 + 等唯一启动键 + 里程计零点对齐 */
    if (!Mission_WaitStartAndAlign()) goto mission_fault;

    /* 2. 原地扫障（12圈投票，超时4.5s自动降级无障） + A* 规划 8 段路线 */
    if (!Mission_ScanAndPlan())       goto mission_fault;

    /* 3. 第一轮：扫码 -> 原料 -> 粗加工 -> 暂存底层 */
    if (!Mission_DriveToStage(STAGE_QRCODE)) goto mission_fault;
    Station_DoQrCode();

    if (!Mission_DriveToStage(STAGE_RAW_1))  goto mission_fault;
    Station_DoRawArea(1);

    if (!Mission_DriveToStage(STAGE_PROC_1)) goto mission_fault;
    Station_DoProcessArea(1);

    if (!Mission_DriveToStage(STAGE_SAVE_1)) goto mission_fault;
    Station_DoStorageArea(1);

    /* 4. 第二轮：原料 -> 粗加工 -> 暂存同色码垛 */
    if (!Mission_DriveToStage(STAGE_RAW_2))  goto mission_fault;
    Station_DoRawArea(2);

    if (!Mission_DriveToStage(STAGE_PROC_2)) goto mission_fault;
    Station_DoProcessArea(2);

    if (!Mission_DriveToStage(STAGE_SAVE_2)) goto mission_fault;
    Station_DoStorageArea(2);

    /* 5. 精准回库停稳并刷新串口屏汇总 */
    if (!Mission_DriveToStage(STAGE_GO_HOME)) goto mission_fault;
    Station_ShowFinish();

    for (;;) {
        BSP_LedHeartbeat(BSP_GetMs(), false);
    }

mission_fault:
    BSP_MotorStop();
    for (;;) {
        BSP_LedHeartbeat(BSP_GetMs(), true);
    }
}

/* ==================== 2. 顺叙步骤函数 ==================== */

bool Mission_WaitStartAndAlign(void)
{
    for (;;) {
        if (!BSP_TakeTick20ms()) continue;
        uint32_t now_ms = BSP_GetMs();
        Mission_Step20ms(now_ms);
        BSP_LedHeartbeat(now_ms, Mission_CurState == MISSION_FAULT);

        if (Mission_CurState == MISSION_SCAN_LIDAR || Mission_CurState == MISSION_PLAN_PATH) {
            return true;
        }
        if (Mission_CurState == MISSION_FAULT) {
            return false;
        }
    }
}

bool Mission_ScanAndPlan(void)
{
    for (;;) {
        uint32_t now_ms = BSP_GetMs();
        if (Mission_CurState == MISSION_SCAN_LIDAR) {
            (void)BSP_LidarRead(now_ms);            // 高频排干 1Mbps 雷达 DMA
        }
        if (!BSP_TakeTick20ms()) continue;
        Mission_Step20ms(now_ms);
        BSP_LedHeartbeat(now_ms, Mission_CurState == MISSION_FAULT);

        if (Mission_CurState == MISSION_RUNNING) return true;
        if (Mission_CurState == MISSION_FAULT)   return false;
    }
}

bool Mission_DriveToStage(Stage_Id stage)
{
    if (Mission_CurState == MISSION_PLAN_PATH && !StartPlanningAndRoute()) {
        return false;
    }
    if (Mission_CurState != MISSION_RUNNING) {
        return false;
    }

    /* 阻塞式机械臂动作结束后先刷一遍里程计 DMA，避免误报超时 */
    (void)BSP_OdomRead(BSP_GetMs());
    if (Route_CurState == ROUTE_WAIT_ACTION && !Route_Continue()) {
        EnterFault(MISSION_ERR_ROUTE);
        return false;
    }

    for (;;) {
        if (!BSP_TakeTick20ms()) continue;
        uint32_t now_ms = BSP_GetMs();
        BSP_LedHeartbeat(now_ms, Mission_CurState == MISSION_FAULT);
        (void)BSP_OdomRead(now_ms);

        if (!Odom_IsOnline(now_ms, ODOM_TIMEOUT_MS)) {
            Route_Stop();
            EnterFault(MISSION_ERR_ODOM);
            return false;
        }

        Chassis_Update((float)CAR_CTRL_PERIOD_MS * 0.001f, now_ms);
        if (Chassis_CurState == CHASSIS_FAULT) {
            Route_Stop();
            EnterFault(MISSION_ERR_ROUTE);
            return false;
        }

        BSP_MotorSetRpm(Chassis_Rpm);
        Route_Step();

        if (Route_CurState == ROUTE_FAULT) {
            EnterFault(MISSION_ERR_ROUTE);
            return false;
        }
        if (Route_CurState == ROUTE_WAIT_ACTION && Route_DoneStage == (uint8_t)stage) {
            BSP_MotorStop();
            if (stage == STAGE_GO_HOME) {
                (void)Route_Continue();
                Mission_CurState = MISSION_DONE;
            }
            return true;
        }
        if (Route_CurState == ROUTE_DONE) {
            BSP_MotorStop();
            Mission_CurState = MISSION_DONE;
            return true;
        }
    }
}

/* ==================== 3. 非阻塞单步接口（PC 仿真与测试用） ==================== */

void Mission_Init(Mission_StationFn station_cb)
{
    Odom_Type odom_type = (Odom_Type)ODOM_TYPE_DEFAULT;
    Mission_CurState = MISSION_IDLE;
    Mission_CurFault = MISSION_ERR_NONE;
    Mission_StartZone = START_ZONE_1;
    Mission_UseLidar = (USE_LIDAR_DEFAULT != 0);
    memset(Mission_ObsGrids, 0, sizeof(Mission_ObsGrids));
    Mission_ObsCnt = 0;
    s_station_cb = (station_cb != NULL) ? station_cb : DefaultStationCb;

    Map_Init();
    Odom_Init(odom_type);
    Chassis_Init();
    Route_Stop();
    memset(&Task_Cur, 0, sizeof(Task_Cur));
    BSP_NavInit(odom_type);

    Mission_CurState = MISSION_WAIT_START;
    s_enter_ms = BSP_GetMs();
}

void Mission_Step20ms(uint32_t now_ms)
{
    (void)BSP_OdomRead(now_ms);
    if (Mission_CurState == MISSION_SCAN_LIDAR) {
        (void)BSP_LidarRead(now_ms);
    }

    switch (Mission_CurState) {
        case MISSION_WAIT_START:
            Mission_StartZone = BSP_ReadZoneSwitch();
            (void)Map_SetStartZone(Mission_StartZone);
            if (BSP_IsStartPressed()) {
                s_enter_ms = now_ms;
                Mission_CurState = MISSION_WAIT_ODOM;
            }
            break;

        case MISSION_WAIT_ODOM:
            if (Odom_HasRaw) {
                (void)Odom_AlignZero(Map_Start.init_x, Map_Start.init_y, Map_Start.init_yaw);
                if (Mission_UseLidar) {
                    StartLidarScan(now_ms);
                } else {
                    Mission_ObsCnt = 0;
                    Mission_CurState = MISSION_PLAN_PATH;
                }
                break;
            }
            if ((uint32_t)(now_ms - s_enter_ms) >= BSP_ODOM_WAIT_MS) {
                EnterFault(MISSION_ERR_ODOM);
            }
            break;

        case MISSION_SCAN_LIDAR:
            Lidar_CheckTimeout(now_ms);
            if (Lidar_IsDone()) {
                StopLidarScan();
                Mission_ObsCnt = Lidar_ObsCnt;
                memcpy(Mission_ObsGrids, Lidar_ObsGrids, sizeof(Mission_ObsGrids));
                Mission_CurState = MISSION_PLAN_PATH;
            } else if (Lidar_HasError()) {
                StopLidarScan();                    // 超时降级无障发车，防 15s 不动判停
                Mission_ObsCnt = 0;
                Mission_CurState = MISSION_PLAN_PATH;
            }
            break;

        case MISSION_PLAN_PATH:
            (void)StartPlanningAndRoute();
            break;

        case MISSION_RUNNING:
            StepRunning(now_ms);
            break;

        default:
            break;
    }
}

/* ==================== 4. 工位动作函数 ==================== */

static void Station_DoQrCode(void)
{
    static const uint16_t demo[4] = {452, 321, 254, 312};
    if (Task_ParseGroups(demo)) {
        char cmd[64];
        if (Task_FormatScreenCode("t0.txt", cmd, sizeof(cmd)) > 0) {
            BSP_ScreenSend(cmd);
        }
    }
}

static void Station_DoRawArea(uint8_t batch)     { (void)batch; }
static void Station_DoProcessArea(uint8_t batch) { (void)batch; }
static void Station_DoStorageArea(uint8_t batch) { (void)batch; }

static void Station_ShowFinish(void)
{
    char cmd[64];
    if (Task_FormatScreenStats("t1.txt", cmd, sizeof(cmd)) > 0) {
        BSP_ScreenSend(cmd);
    }
}

/* ==================== 5. 内部辅助函数 ==================== */

static bool DefaultStationCb(uint8_t stage)
{
    if (stage == STAGE_QRCODE) Station_DoQrCode();
    return true;
}

static void EnterFault(Mission_Fault err)
{
    Mission_CurFault = err;
    Mission_CurState = MISSION_FAULT;
    BSP_MotorStop();
}

static void StartLidarScan(uint32_t now_ms)
{
    BSP_LidarClear();
    Lidar_Init(Mission_StartZone, now_ms);

    uint8_t cmd[9];
    BSP_LidarSend(cmd, Lidar_MakeDenseScanCmd(cmd));
    s_enter_ms = now_ms;
    Mission_CurState = MISSION_SCAN_LIDAR;
}

static void StopLidarScan(void)
{
    uint8_t cmd[2];
    BSP_LidarSend(cmd, Lidar_MakeStopCmd(cmd));
}

static bool StartPlanningAndRoute(void)
{
    Map_PlanAll(Mission_ObsGrids, Mission_ObsCnt);
    for (int st = 0; st < STAGE_NUM; st++) {
        if (!Map_Plan.ok[st]) {
            EnterFault(MISSION_ERR_NO_PATH);
            return false;
        }
    }
    if (!Route_Start()) {
        EnterFault(MISSION_ERR_ROUTE);
        return false;
    }
    BSP_MotorEnable(true);
    Mission_CurState = MISSION_RUNNING;
    return true;
}

static void StepRunning(uint32_t now_ms)
{
    if (!Odom_IsOnline(now_ms, ODOM_TIMEOUT_MS)) {
        Route_Stop();
        EnterFault(MISSION_ERR_ODOM);
        return;
    }

    Chassis_Update((float)CAR_CTRL_PERIOD_MS * 0.001f, now_ms);
    if (Chassis_CurState == CHASSIS_FAULT) {
        Route_Stop();
        EnterFault(MISSION_ERR_ROUTE);
        return;
    }

    BSP_MotorSetRpm(Chassis_Rpm);
    Route_Step();

    if (Route_CurState == ROUTE_WAIT_ACTION) {
        bool done = (s_station_cb == NULL) || s_station_cb(Route_DoneStage);
        if (done) (void)Route_Continue();
    }

    if (Route_CurState == ROUTE_FAULT) {
        EnterFault(MISSION_ERR_ROUTE);
    } else if (Route_CurState == ROUTE_DONE) {
        BSP_MotorStop();
        Station_ShowFinish();
        Mission_CurState = MISSION_DONE;
    }
}
