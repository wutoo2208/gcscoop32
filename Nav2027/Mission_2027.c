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

/*
 * ============================================================================
 * 2027 赛项顶层状态转移与比赛流程图：
 *
 *   [WAIT_START] --按PC9--> [WAIT_ODOM] --首帧对齐--> (用雷达?)
 *                                                        |--是--> [SCAN_LIDAR] --扫完/4.5s超时--> [PLAN_PATH]
 *                                                        |--否----------------------------------> [PLAN_PATH]
 *                                                                                                     |
 *   [RUNNING] <--规划成功且使能电机-------------------------------------------------------------------+
 *      |--> 第0段 扫码区 -> 第1~3段 原料1/加工1/暂存1 -> 第4~6段 原料2/加工2/暂存2 -> 第7段 回库 -> [DONE]
 *   任意阶段若遇里程计断链/无可行路径/底盘故障 -> 立即广播急停 -> [FAULT] (LED2 100ms 快闪)
 * ============================================================================
 */

/* 全局可观测任务状态（Keil Watch 直接看） */
Mission_State Mission_CurState = MISSION_IDLE;      // 顶层任务状态
Mission_Fault Mission_CurFault = MISSION_ERR_NONE;  // 顶层故障原因
uint8_t Mission_StartZone = START_ZONE_1;           // 当前选中的启停区 (1/2)
bool Mission_UseLidar = (USE_LIDAR_DEFAULT != 0);   // 是否启用雷达原地扫障
int32_t Mission_ObsGrids[MAP_GRID_NUM];             // 锁定出的障碍格编号数组
int32_t Mission_ObsCnt = 0;                         // 障碍格总数

/* 内部计时与可选回调 */
static uint32_t s_enter_ms = 0;                     // 进入当前等待/扫障态的时间戳 (ms)
static Mission_StationFn s_station_cb = NULL;       // 非阻塞仿真模式的工位回调

/* 内部工位动作函数声明（后续接入机械臂/视觉直接往这些函数里填） */
static void Station_DoQrCode(void);
static void Station_DoRawArea(uint8_t batch);
static void Station_DoProcessArea(uint8_t batch);
static void Station_DoStorageArea(uint8_t batch);
static void Station_ShowFinish(void);

/* 内部辅助流程声明 */
static bool DefaultStationCb(uint8_t stage);
static void EnterFault(Mission_Fault err);
static void StartLidarScan(uint32_t now_ms);
static void StopLidarScan(void);
static bool StartPlanningAndRoute(void);
static void StepRunning(uint32_t now_ms);

/* ==================== 1. 比赛主流程剧本（像原 main.c 一样读） ==================== */

/**
  * 函    数：2027 赛项完整主流程顺叙入口
  * 参    数：无
  * 返 回 值：无（完成后慢闪心跳；故障后急停快闪心跳）
  */
void Mission_Run(void)
{
    Mission_Init(NULL);                             // 初始化全部软件模块与板级外设

    /* 1. 选区 + 等唯一启动键 + 里程计软件零点对齐 */
    if (!Mission_WaitStartAndAlign()) goto mission_fault;

    /* 2. 原地扫障（12 圈投票，超时 4.5s 自动降级无障）+ A* 规划 8 段路线 */
    if (!Mission_ScanAndPlan())       goto mission_fault;

    /* 3. 第一轮搬运：扫码 -> 原料转盘 -> 粗加工区 -> 暂存区底层 */
    if (!Mission_DriveToStage(STAGE_QRCODE)) goto mission_fault;
    Station_DoQrCode();                             // 解析任务码并刷新串口屏 t0.txt

    if (!Mission_DriveToStage(STAGE_RAW_1))  goto mission_fault;
    Station_DoRawArea(1);                           // TODO: 第 1 批原料抓取

    if (!Mission_DriveToStage(STAGE_PROC_1)) goto mission_fault;
    Station_DoProcessArea(1);                       // TODO: 第 1 批粗加工放取

    if (!Mission_DriveToStage(STAGE_SAVE_1)) goto mission_fault;
    Station_DoStorageArea(1);                       // TODO: 第 1 批暂存底层放置

    /* 4. 第二轮搬运：原料转盘 -> 粗加工区 -> 暂存区同色码垛 */
    if (!Mission_DriveToStage(STAGE_RAW_2))  goto mission_fault;
    Station_DoRawArea(2);                           // TODO: 第 2 批原料抓取

    if (!Mission_DriveToStage(STAGE_PROC_2)) goto mission_fault;
    Station_DoProcessArea(2);                       // TODO: 第 2 批粗加工放取

    if (!Mission_DriveToStage(STAGE_SAVE_2)) goto mission_fault;
    Station_DoStorageArea(2);                       // TODO: 第 2 批暂存同色码垛

    /* 5. 精准回启停区停稳并刷新串口屏统计汇总 */
    if (!Mission_DriveToStage(STAGE_GO_HOME)) goto mission_fault;
    Station_ShowFinish();                           // 刷新串口屏 t1.txt 抓放成功率

    /* 正常完赛：保持 LED2 慢闪 (300ms) */
    for (;;) {
        BSP_LedHeartbeat(BSP_GetMs(), false);
    }

mission_fault:
    /* 故障兜底：立即广播急停并保持 LED2 快闪 (100ms) */
    BSP_MotorStop();
    for (;;) {
        BSP_LedHeartbeat(BSP_GetMs(), true);
    }
}

/* ==================== 2. 顺叙步骤函数 ==================== */

/**
  * 函    数：等待选区拨码、启动键按下并完成里程计首帧软件校零
  * 参    数：无
  * 返 回 值：true=成功进入扫障或规划态；false=等待里程计超时进入故障态
  */
bool Mission_WaitStartAndAlign(void)
{
    for (;;) {
        if (!BSP_TakeTick20ms()) continue;          // 每 20ms 执行一次采样与推进
        uint32_t now_ms = BSP_GetMs();
        Mission_Step20ms(now_ms);                   // 内部处理拨码、按键消抖与首帧对齐
        BSP_LedHeartbeat(now_ms, Mission_CurState == MISSION_FAULT);

        if (Mission_CurState == MISSION_SCAN_LIDAR || Mission_CurState == MISSION_PLAN_PATH) {
            return true;                            // 已完成发车按键与零点对齐
        }
        if (Mission_CurState == MISSION_FAULT) {
            return false;                           // 里程计上线超时等异常
        }
    }
}

/**
  * 函    数：执行雷达原地扫障并完成路径规划与电机使能
  * 参    数：无
  * 返 回 值：true=规划成功并进入运行态；false=无路可走或故障
  */
bool Mission_ScanAndPlan(void)
{
    for (;;) {
        uint32_t now_ms = BSP_GetMs();
        if (Mission_CurState == MISSION_SCAN_LIDAR) {
            /* 1Mbps 雷达数据流很大，扫障期间在主循环高速排干 DMA，不等 20ms 节拍 */
            (void)BSP_LidarRead(now_ms);
        }
        if (!BSP_TakeTick20ms()) continue;          // 其余状态推进仍按 20ms 节拍
        Mission_Step20ms(now_ms);
        BSP_LedHeartbeat(now_ms, Mission_CurState == MISSION_FAULT);

        if (Mission_CurState == MISSION_RUNNING) return true;  // 规划完成且已起动
        if (Mission_CurState == MISSION_FAULT)   return false; // 规划失败或异常
    }
}

/**
  * 函    数：闭环驱动小车行驶至指定任务阶段并稳停
  * 参    数：stage 目标阶段编号 (Stage_Id)
  * 返 回 值：true=稳停到位（可立即执行工位函数）；false=断链或底盘故障
  */
bool Mission_DriveToStage(Stage_Id stage)
{
    /* 若仍处于待规划态，先完成规划与走图启动 */
    if (Mission_CurState == MISSION_PLAN_PATH && !StartPlanningAndRoute()) {
        return false;
    }
    if (Mission_CurState != MISSION_RUNNING) {
        return false;
    }

    /* 阻塞式机械臂/视觉动作结束后先排干一遍里程计 DMA，避免刚起步误报超时 */
    (void)BSP_OdomRead(BSP_GetMs());
    if (Route_CurState == ROUTE_WAIT_ACTION && !Route_Continue()) {
        EnterFault(MISSION_ERR_ROUTE);
        return false;
    }

    for (;;) {
        if (!BSP_TakeTick20ms()) continue;          // 严格按 20ms (50Hz) 周期闭环
        uint32_t now_ms = BSP_GetMs();
        BSP_LedHeartbeat(now_ms, Mission_CurState == MISSION_FAULT);
        (void)BSP_OdomRead(now_ms);                 // 更新最新里程计位姿

        /* 1. 断链安全保护：里程计超时立即急停 */
        if (!Odom_IsOnline(now_ms, ODOM_TIMEOUT_MS)) {
            Route_Stop();
            EnterFault(MISSION_ERR_ODOM);
            return false;
        }

        /* 2. 执行底盘闭环解算并检查底盘故障 */
        Chassis_Update((float)CAR_CTRL_PERIOD_MS * 0.001f, now_ms);
        if (Chassis_CurState == CHASSIS_FAULT) {
            Route_Stop();
            EnterFault(MISSION_ERR_ROUTE);
            return false;
        }

        /* 3. CAN 下发四轮转速并推进路径节点状态机 */
        BSP_MotorSetRpm(Chassis_Rpm);
        Route_Step();

        if (Route_CurState == ROUTE_FAULT) {
            EnterFault(MISSION_ERR_ROUTE);
            return false;
        }
        /* 4. 已稳停在目标阶段：先发急停锁住位置，再把控制权交回剧本执行工位动作 */
        if (Route_CurState == ROUTE_WAIT_ACTION && Route_DoneStage == (uint8_t)stage) {
            BSP_MotorStop();
            if (stage == STAGE_GO_HOME) {           // 终局回库顺带推进到 DONE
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

/**
  * 函    数：初始化顶层任务状态与全部子模块
  * 参    数：station_cb 可选工位完成回调函数（顺叙模式传 NULL）
  * 返 回 值：无
  */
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

    /* 依次初始化地图、里程计解析器、底盘控制器、走图执行器、任务码与板级外设 */
    Map_Init();
    Odom_Init(odom_type);
    Chassis_Init();
    Route_Stop();
    memset(&Task_Cur, 0, sizeof(Task_Cur));
    BSP_NavInit(odom_type);

    Mission_CurState = MISSION_WAIT_START;          // 进入等待启动键状态
    s_enter_ms = BSP_GetMs();
}

/**
  * 函    数：非阻塞执行一次 20ms 顶层状态机
  * 参    数：now_ms 当前系统毫秒时间戳
  * 返 回 值：无
  */
void Mission_Step20ms(uint32_t now_ms)
{
    /* 每拍先刷新里程计 DMA；若在扫障期则同步刷新雷达 DMA */
    (void)BSP_OdomRead(now_ms);
    if (Mission_CurState == MISSION_SCAN_LIDAR) {
        (void)BSP_LidarRead(now_ms);
    }

    switch (Mission_CurState) {
        case MISSION_WAIT_START:
            /* 发车前持续跟踪 PE2 选区拨码，直到 PC9 唯一启动键确认按下 */
            Mission_StartZone = BSP_ReadZoneSwitch();
            (void)Map_SetStartZone(Mission_StartZone);
            if (BSP_IsStartPressed()) {
                s_enter_ms = now_ms;
                Mission_CurState = MISSION_WAIT_ODOM;
            }
            break;

        case MISSION_WAIT_ODOM:
            /* 等到首帧原始位姿后立即软件对齐发车点世界坐标与航向 */
            if (Odom_HasRaw) {
                (void)Odom_AlignZero(Map_Start.init_x, Map_Start.init_y, Map_Start.init_yaw);
                if (Mission_UseLidar) {
                    StartLidarScan(now_ms);         // 启用雷达则先原地扫障
                } else {
                    Mission_ObsCnt = 0;             // 关闭雷达则直接无障规划
                    Mission_CurState = MISSION_PLAN_PATH;
                }
                break;
            }
            /* 等待首帧超过 BSP_ODOM_WAIT_MS 判定硬件未接线或波特率错 */
            if ((uint32_t)(now_ms - s_enter_ms) >= BSP_ODOM_WAIT_MS) {
                EnterFault(MISSION_ERR_ODOM);
            }
            break;

        case MISSION_SCAN_LIDAR:
            /* 检查 4.5s 扫障超时并判断是否已完成 12 圈投票 */
            Lidar_CheckTimeout(now_ms);
            if (Lidar_IsDone()) {
                StopLidarScan();                    // 停止雷达扫描减轻串口负担
                Mission_ObsCnt = Lidar_ObsCnt;
                memcpy(Mission_ObsGrids, Lidar_ObsGrids, sizeof(Mission_ObsGrids));
                Mission_CurState = MISSION_PLAN_PATH;
            } else if (Lidar_HasError()) {
                StopLidarScan();                    // 超时降级无障发车，严防触碰 15s 不动判停红线
                Mission_ObsCnt = 0;
                Mission_CurState = MISSION_PLAN_PATH;
            }
            break;

        case MISSION_PLAN_PATH:
            (void)StartPlanningAndRoute();          // 运行 A* 并起动走图
            break;

        case MISSION_RUNNING:
            StepRunning(now_ms);                    // 非阻塞推进闭环行驶与工位回调
            break;

        default:
            break;
    }
}

/* ==================== 4. 工位动作函数 ==================== */

/**
  * 函    数：扫码区工位动作（当前使用示例码，实车接入扫码枪串口解析）
  * 参    数：无
  * 返 回 值：无
  */
static void Station_DoQrCode(void)
{
    static const uint16_t demo[4] = {452, 321, 254, 312};
    if (Task_ParseGroups(demo)) {
        char cmd[64];
        if (Task_FormatScreenCode("t0.txt", cmd, sizeof(cmd)) > 0) {
            BSP_ScreenSend(cmd);                    // 刷新淘晶驰屏幕任务码显示
        }
    }
}

/**
  * 函    数：原料转盘工位动作占位（后续接入机械臂抓取与颜色识别）
  * 参    数：batch 批次号 (1 或 2)
  * 返 回 值：无
  */
static void Station_DoRawArea(uint8_t batch)     { (void)batch; }

/**
  * 函    数：粗加工区工位动作占位（后续接入放料+回抓）
  * 参    数：batch 批次号 (1 或 2)
  * 返 回 值：无
  */
static void Station_DoProcessArea(uint8_t batch) { (void)batch; }

/**
  * 函    数：暂存区工位动作占位（batch=1 放底层，batch=2 按 stack_ring 同色码垛）
  * 参    数：batch 批次号 (1 或 2)
  * 返 回 值：无
  */
static void Station_DoStorageArea(uint8_t batch) { (void)batch; }

/**
  * 函    数：完赛回库后向淘晶驰串口屏发送抓放成功率汇总
  * 参    数：无
  * 返 回 值：无
  */
static void Station_ShowFinish(void)
{
    char cmd[64];
    if (Task_FormatScreenStats("t1.txt", cmd, sizeof(cmd)) > 0) {
        BSP_ScreenSend(cmd);
    }
}

/* ==================== 5. 内部辅助函数 ==================== */

/**
  * 函    数：非阻塞仿真默认工位回调（仅在扫码区解析示例码，其余立即完成）
  * 参    数：stage 刚到达的阶段号
  * 返 回 值：true=动作完成可放行
  */
static bool DefaultStationCb(uint8_t stage)
{
    if (stage == STAGE_QRCODE) Station_DoQrCode();
    return true;
}

/**
  * 函    数：统一故障入口，记录原因码并急停电机
  * 参    数：err 故障原因枚举
  * 返 回 值：无
  */
static void EnterFault(Mission_Fault err)
{
    Mission_CurFault = err;
    Mission_CurState = MISSION_FAULT;
    BSP_MotorStop();
}

/**
  * 函    数：清空残留缓冲并向思岚 S2 下发高速扫障指令
  * 参    数：now_ms 当前毫秒时间
  * 返 回 值：无
  */
static void StartLidarScan(uint32_t now_ms)
{
    BSP_LidarClear();                               // 丢弃发令前 DMA 残留字节
    Lidar_Init(Mission_StartZone, now_ms);          // 重置投票统计与超时起点

    uint8_t cmd[9];
    BSP_LidarSend(cmd, Lidar_MakeDenseScanCmd(cmd)); // 发送 DenseBoost 84B 启扫指令
    s_enter_ms = now_ms;
    Mission_CurState = MISSION_SCAN_LIDAR;
}

/**
  * 函    数：向思岚 S2 下发停止扫描指令
  * 参    数：无
  * 返 回 值：无
  */
static void StopLidarScan(void)
{
    uint8_t cmd[2];
    BSP_LidarSend(cmd, Lidar_MakeStopCmd(cmd));
}

/**
  * 函    数：运行全场 8 段 A* 规划、启动走图并使能四轮电机
  * 参    数：无
  * 返 回 值：true=全部规划成功且已使能电机；false=无路或走图拒收
  */
static bool StartPlanningAndRoute(void)
{
    Map_PlanAll(Mission_ObsGrids, Mission_ObsCnt);  // 根据锁定障碍格生成 8 段路线
    for (int st = 0; st < STAGE_NUM; st++) {
        if (!Map_Plan.ok[st]) {                     // 任一阶段被封死即报 NO_PATH
            EnterFault(MISSION_ERR_NO_PATH);
            return false;
        }
    }
    if (!Route_Start()) {                           // 启动走图并提交出库指令
        EnterFault(MISSION_ERR_ROUTE);
        return false;
    }
    BSP_MotorEnable(true);                          // 确认路径有效后再上电锁轴使能电机
    Mission_CurState = MISSION_RUNNING;
    return true;
}

/**
  * 函    数：非阻塞运行态单拍步进（供 Mission_Step20ms 调用）
  * 参    数：now_ms 当前系统毫秒时间
  * 返 回 值：无
  */
static void StepRunning(uint32_t now_ms)
{
    /* 1. 里程计断链检查 */
    if (!Odom_IsOnline(now_ms, ODOM_TIMEOUT_MS)) {
        Route_Stop();
        EnterFault(MISSION_ERR_ODOM);
        return;
    }

    /* 2. 底盘闭环计算 */
    Chassis_Update((float)CAR_CTRL_PERIOD_MS * 0.001f, now_ms);
    if (Chassis_CurState == CHASSIS_FAULT) {
        Route_Stop();
        EnterFault(MISSION_ERR_ROUTE);
        return;
    }

    /* 3. CAN 输出四轮转速并推进走图状态机 */
    BSP_MotorSetRpm(Chassis_Rpm);
    Route_Step();

    /* 4. 停稳在工位时调用可选回调，返回 true 则放行下一阶段 */
    if (Route_CurState == ROUTE_WAIT_ACTION) {
        bool done = (s_station_cb == NULL) || s_station_cb(Route_DoneStage);
        if (done) (void)Route_Continue();
    }

    /* 5. 同步走图故障或完赛汇总 */
    if (Route_CurState == ROUTE_FAULT) {
        EnterFault(MISSION_ERR_ROUTE);
    } else if (Route_CurState == ROUTE_DONE) {
        BSP_MotorStop();
        Station_ShowFinish();
        Mission_CurState = MISSION_DONE;
    }
}
