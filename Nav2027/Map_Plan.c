#include "Map_Plan.h"

#include <float.h>
#include <math.h>
#include <string.h>

/*
 * ============================================================================
 * 1) 3x3 安全通道节点 (N0..N8) 与道路边 (E1..E12) 拓扑图（单位 mm）
 *    （右上角为原点 (0,0)，X+ 向左，Y+ 向下）
 *
 *   [Y=340 ]  N7(2030,340) <--- E8 --- N4(原料,1200) <--- E3 --- N0(1区出口,300)
 *                 |                      |                       |
 *                E11                    E6                      E1
 *                 v                      v                       v
 *   [Y=1200]  N6(暂存,2030) <-- E9 --- N5(中心,1200) <---- E4 --- N1(扫码,300)
 *                 |                      |                       |
 *                E12                    E7                      E2
 *                 v                      v                       v
 *   [Y=2030]  N8(2030,2030) <-- E10 -- N3(加工,1200) <---- E5 --- N2(2区出口,300)
 *
 * 2) 5x5 蛇形栅格编号（每格 480x480mm，col=0 在最右 X=[0,480)，col=4 在最左）：
 *
 *     X:  [1920..2400] [1440..1920] [960..1440] [480..960] [0..480]
 *            col=4        col=3        col=2       col=1     col=0
 *   Y=[0..480)     24           15           14          5         4  (1区)
 *   Y=[480..960)   23           16           13          6         3
 *   Y=[960..1440)  22           17           12          7         2  (扫码)
 *   Y=[1440..1920) 21           18           11          8         1
 *   Y=[1920..2400) 20           19           10          9         0  (2区)
 * ============================================================================
 */

/* 节点索引枚举（与 k_node_xy 行号一一对应） */
typedef enum {
    NODE_ZONE1 = 0,     // N0: 1 号启停区出口
    NODE_QR    = 1,     // N1: 二维码扫码区
    NODE_ZONE2 = 2,     // N2: 2 号启停区出口
    NODE_PROC  = 3,     // N3: 粗加工区对接点
    NODE_RAW   = 4,     // N4: 原料转盘对接点
    NODE_MID   = 5,     // N5: 场地中心十字路口
    NODE_SAVE  = 6,     // N6: 暂存区对接点
    NODE_TL    = 7,     // N7: 左上外角通道点
    NODE_BL    = 8,     // N8: 左下外角通道点
    NODE_NUM   = 9
} Map_NodeId;

typedef struct { int32_t id, x, y; } Map_Node;                              // 节点坐标描述
typedef struct { int32_t id, from, to, cost; bool blocked; } Map_Edge;      // 道路边描述与封锁标记
typedef struct { float g, f, yaw; int32_t node, parent; bool closed; } AStar_State; // 带朝向 A* 状态节点
typedef struct { int32_t count, edges[2]; } Grid_EdgeEntry;                 // 障碍格->封锁边映射项

/* 搜索空间状态下标：前 2*MAP_MAX_EDGES 个为每条边的正/反有向状态，末尾两个为虚拟起终点 */
#define START_STATE     (2 * MAP_MAX_EDGES)     // 虚拟起始状态（保留发车/工位出发航向）
#define GOAL_STATE      (START_STATE + 1)       // 虚拟目标状态（纳入最终对接转向代价）
#define SEARCH_NUM      (GOAL_STATE + 1)        // 状态数组总长度

/* 全局启停区档案与规划结果 */
Map_StartInfo Map_Start;
Map_PlanResult Map_Plan;

/* 9 个通道节点默认世界坐标表 (mm) */
static const int32_t k_node_xy[NODE_NUM][2] = {
    {NODE0_X, NODE0_Y}, {NODE1_X, NODE1_Y}, {NODE2_X, NODE2_Y},
    {NODE3_X, NODE3_Y}, {NODE4_X, NODE4_Y}, {NODE5_X, NODE5_Y},
    {NODE6_X, NODE6_Y}, {NODE7_X, NODE7_Y}, {NODE8_X, NODE8_Y}
};

/* 12 条无向通道边定义表：{边ID, 起点节点, 终点节点} */
static const int32_t k_edge_def[12][3] = {
    { 1, NODE_ZONE1, NODE_QR   }, { 2, NODE_QR,    NODE_ZONE2},     // E1, E2: 右侧纵向通道
    { 3, NODE_ZONE1, NODE_RAW  }, { 4, NODE_QR,    NODE_MID  },     // E3, E4: 右半横向通道
    { 5, NODE_ZONE2, NODE_PROC }, { 6, NODE_RAW,   NODE_MID  },     // E5, E6: 下横 / 中上纵
    { 7, NODE_MID,   NODE_PROC }, { 8, NODE_RAW,   NODE_TL   },     // E7, E8: 中下纵 / 左上横
    { 9, NODE_MID,   NODE_SAVE }, {10, NODE_PROC,  NODE_BL   },     // E9, E10: 左中横 / 左下横
    {11, NODE_TL,    NODE_SAVE }, {12, NODE_SAVE,  NODE_BL   }      // E11, E12: 左侧纵向通道
};

/* 5x5 蛇形栅格 -> 封锁通道边查表（按格号 0~24 顺序排列，最多同时封锁 2 条边） */
static const Grid_EdgeEntry k_grid_edges[MAP_GRID_NUM] = {
    {0, { 0,  0}},  // 格0 : 2号启停区自身（不封边）
    {1, { 2,  0}},  // 格1 : 压 E2
    {1, { 2,  0}},  // 格2 : 扫码区邻近，压 E2
    {1, { 1,  0}},  // 格3 : 压 E1
    {0, { 0,  0}},  // 格4 : 1号启停区自身（不封边）
    {1, { 3,  0}},  // 格5 : 压 E3
    {0, { 0,  0}},  // 格6 : 右上内侧空区
    {1, { 4,  0}},  // 格7 : 压 E4
    {0, { 0,  0}},  // 格8 : 右下内侧空区
    {1, { 5,  0}},  // 格9 : 压 E5
    {0, { 0,  0}},  // 格10: 粗加工区边缘节点 N3
    {1, { 7,  0}},  // 格11: 压 E7
    {0, { 0,  0}},  // 格12: 中心节点 N5
    {1, { 6,  0}},  // 格13: 压 E6
    {0, { 0,  0}},  // 格14: 原料区边缘节点 N4
    {1, { 8,  0}},  // 格15: 压 E8
    {0, { 0,  0}},  // 格16: 左上内侧空区
    {1, { 9,  0}},  // 格17: 压 E9
    {0, { 0,  0}},  // 格18: 左下内侧空区
    {1, {10,  0}},  // 格19: 压 E10
    {2, {12, 10}},  // 格20: 左下外角 N8，封锁 E12 与 E10
    {1, {12,  0}},  // 格21: 压 E12
    {0, { 0,  0}},  // 格22: 暂存区边缘节点 N6
    {1, {11,  0}},  // 格23: 压 E11
    {0, { 0,  0}}   // 格24: 左上外角（留作外绕缓冲）
};

/* 全场 8 个固定阶段的起止节点表（第 0 段起点和第 7 段终点随选区切换） */
static int32_t s_stages[STAGE_NUM][2] = {
    {NODE_ZONE1, NODE_QR   }, {NODE_QR,   NODE_RAW  },  // 0: 启停->扫码, 1: 扫码->原料1
    {NODE_RAW,   NODE_PROC }, {NODE_PROC, NODE_SAVE },  // 2: 原料1->加工1, 3: 加工1->暂存1
    {NODE_SAVE,  NODE_RAW  }, {NODE_RAW,  NODE_PROC },  // 4: 暂存1->原料2, 5: 原料2->加工2
    {NODE_PROC,  NODE_SAVE }, {NODE_SAVE, NODE_ZONE1}   // 6: 加工2->暂存2, 7: 暂存2->回库
};

/* 1/2 号启停区档案表 */
static const Map_StartInfo k_start_info[2] = {
    {START_ZONE_1, NODE_ZONE1,
     ZONE1_INIT_X, ZONE1_INIT_Y, (float)START_YAW_DEG,
     ZONE1_EXIT_X, ZONE1_EXIT_Y, (float)START_YAW_DEG,
     ZONE1_PARK_X, ZONE1_PARK_Y, ZONE1_PARK_YAW, true},
    {START_ZONE_2, NODE_ZONE2,
     ZONE2_INIT_X, ZONE2_INIT_Y, (float)START_YAW_DEG,
     ZONE2_EXIT_X, ZONE2_EXIT_Y, (float)START_YAW_DEG,
     ZONE2_PARK_X, ZONE2_PARK_Y, ZONE2_PARK_YAW, true}
};

/* 模块内部图结构与 A* 搜索数组（保留命名供 tests/test_path_plan.c 直接访问） */
static Map_Node s_nodes[MAP_MAX_NODES];
static Map_Edge s_edges[MAP_MAX_EDGES];
static int32_t s_edge_num = 0;
static AStar_State s_states[SEARCH_NUM];
static uint8_t s_zone = START_ZONE_1;

/* 内部代价与搜索函数声明（保留命名供单元测试白盒校验） */
static float Map_EdgeYaw(int32_t from, int32_t to);
static float Map_TurnDeg(float from_yaw, float to_yaw);
static float Map_TurnCost(float from_yaw, float to_yaw);
static int32_t Map_Manhattan(int32_t a, int32_t b);
static void Map_RefreshEdgeCosts(void);
static bool Map_RunAStar(int32_t stage);

/* ==================== 1. 对外接口 ==================== */

/**
  * 函    数：初始化 3x3 安全通道节点与 12 条无向边
  * 参    数：无
  * 返 回 值：无
  */
void Map_Init(void)
{
    /* 1. 载入 N0~N8 世界坐标 */
    for (int32_t i = 0; i < NODE_NUM; i++) {
        s_nodes[i].id = i;
        s_nodes[i].x = k_node_xy[i][0];
        s_nodes[i].y = k_node_xy[i][1];
    }
    /* 2. 载入 E1~E12 边连接关系并全部解锁 */
    s_edge_num = 12;
    for (int32_t i = 0; i < s_edge_num; i++) {
        s_edges[i].id = k_edge_def[i][0];
        s_edges[i].from = k_edge_def[i][1];
        s_edges[i].to = k_edge_def[i][2];
        s_edges[i].blocked = false;
    }
    /* 3. 刷新启停区档案与各边曼哈顿距离代价 */
    Map_Start = k_start_info[s_zone - 1];
    Map_RefreshEdgeCosts();
}

/**
  * 函    数：切换 1/2 号启停区
  * 参    数：zone START_ZONE_1 或 START_ZONE_2
  * 返 回 值：true=成功；false=非法区号
  */
bool Map_SetStartZone(uint8_t zone)
{
    if (zone != START_ZONE_1 && zone != START_ZONE_2) {
        return false;
    }
    s_zone = zone;
    Map_Start = k_start_info[s_zone - 1];
    /* 同步更新第 0 段起点和终局回库终点为当前区出口节点 */
    s_stages[STAGE_QRCODE][0] = Map_Start.entry_node;
    s_stages[STAGE_GO_HOME][1] = Map_Start.entry_node;
    return true;
}

/**
  * 函    数：获取当前启停区编号
  * 参    数：无
  * 返 回 值：START_ZONE_1 或 START_ZONE_2
  */
uint8_t Map_GetStartZone(void)
{
    return s_zone;
}

/**
  * 函    数：世界坐标转 5x5 蛇形栅格编号
  * 参    数：x/y 世界坐标 (mm)；cell_margin 格内边缘防抖内缩 (mm)
  * 返 回 值：0~24 栅格号；越界或位于边缘内缩带返回 -1
  */
int32_t Map_XYToGrid(float x, float y, float cell_margin)
{
    /* 1. 场地边界检查 */
    if (x < 0.0f || x >= MAP_SIZE_MM || y < 0.0f || y >= MAP_SIZE_MM) {
        return -1;
    }
    /* 2. 计算列号（X+ 向左）与顶向行号（Y+ 向下） */
    int32_t col = (int32_t)(x / MAP_GRID_MM);
    int32_t row_top = (int32_t)(y / MAP_GRID_MM);
    if (col < 0 || col >= 5 || row_top < 0 || row_top >= 5) {
        return -1;
    }
    /* 3. 内缩边缘屏蔽，避免激光打在格线边缘造成跨格抖动 */
    if (cell_margin > 0.0f) {
        float lx = x - (float)col * MAP_GRID_MM;
        float ly = y - (float)row_top * MAP_GRID_MM;
        if (lx < cell_margin || lx > (MAP_GRID_MM - cell_margin) ||
            ly < cell_margin || ly > (MAP_GRID_MM - cell_margin)) {
            return -1;
        }
    }
    /* 4. 蛇形排列：偶数列自下而上计数，奇数列自上而下计数 */
    int32_t row_bot = 4 - row_top;
    return col * 5 + (((col & 1) == 0) ? row_bot : row_top);
}

/**
  * 函    数：查询障碍格封锁的通道边列表
  * 参    数：grid_id 格号 (0~24)；edges_out 输出边号数组（最多 2 项）
  * 返 回 值：封锁边数 (0~2)
  */
int32_t Map_GridToEdges(int32_t grid_id, int32_t edges_out[2])
{
    if (edges_out == NULL || grid_id < 0 || grid_id >= MAP_GRID_NUM) {
        return 0;
    }
    Grid_EdgeEntry e = k_grid_edges[grid_id];
    for (int32_t i = 0; i < e.count; i++) {
        edges_out[i] = e.edges[i];
    }
    return e.count;
}

/**
  * 函    数：查询指定阶段的终点对接朝向
  * 参    数：stage 阶段枚举值；yaw_deg 输出朝向角 (deg)
  * 返 回 值：true=存在对接朝向；false=无或参数非法
  */
bool Map_GetDockYaw(int32_t stage, float *yaw_deg)
{
    if (yaw_deg == NULL) {
        return false;
    }
    switch ((Stage_Id)stage) {
        case STAGE_QRCODE:
            *yaw_deg = DOCK_YAW_QRCODE;         // 扫码区对接朝向
            return true;
        case STAGE_RAW_1:
        case STAGE_RAW_2:
            *yaw_deg = DOCK_YAW_RAW;            // 两批原料转盘对接朝向
            return true;
        case STAGE_PROC_1:
        case STAGE_PROC_2:
            *yaw_deg = DOCK_YAW_PROC;           // 两批粗加工区对接朝向
            return true;
        case STAGE_SAVE_1:
        case STAGE_SAVE_2:
            *yaw_deg = DOCK_YAW_SAVE;           // 两批暂存区对接朝向
            return true;
        case STAGE_GO_HOME:
            if (!Map_Start.need_park) {
                return false;
            }
            *yaw_deg = Map_Start.park_yaw;      // 回库停稳最终朝向
            return true;
        default:
            return false;
    }
}

/**
  * 函    数：封锁障碍边并一次性规划全部 8 段路径
  * 参    数：obs_grids 障碍格编号数组；obs_cnt 障碍格数量
  * 返 回 值：无（结果写入全局 Map_Plan）
  */
void Map_PlanAll(const int32_t *obs_grids, int32_t obs_cnt)
{
    /* 清空历史规划结果并记录当前出发区 */
    memset(&Map_Plan, 0, sizeof(Map_Plan));
    Map_Start = k_start_info[s_zone - 1];
    Map_Plan.start_zone = Map_Start.zone;

    if (obs_grids == NULL || obs_cnt < 0) {
        obs_cnt = 0;
    }

    /* 1. 重建无障通道图，并将每个障碍格映射为对应的封锁边 */
    Map_Init();
    for (int32_t i = 0; i < obs_cnt; i++) {
        int32_t blocked[2];
        int32_t n = Map_GridToEdges(obs_grids[i], blocked);
        for (int32_t k = 0; k < n; k++) {
            for (int32_t j = 0; j < s_edge_num; j++) {
                if (s_edges[j].id == blocked[k]) {
                    s_edges[j].blocked = true;  // 标记该通道边不可通行
                    break;
                }
            }
        }
    }

    /* 2. 逐段运行带转向代价的 A* 搜索 */
    for (int32_t st = 0; st < STAGE_NUM; st++) {
        int32_t entry = Map_Start.entry_node;
        int32_t saved_x = s_nodes[entry].x;     // 备份出口节点原始坐标
        int32_t saved_y = s_nodes[entry].y;
        int32_t exit_dist = 0;

        /* 第 0 段从蓝块移至出口点开始算图上路径，并累加出库距离 */
        if (st == STAGE_QRCODE) {
            exit_dist = (int32_t)(fabsf(Map_Start.exit_x - Map_Start.init_x) +
                                  fabsf(Map_Start.exit_y - Map_Start.init_y));
            s_nodes[entry].x = (int32_t)Map_Start.exit_x;
            s_nodes[entry].y = (int32_t)Map_Start.exit_y;
            Map_RefreshEdgeCosts();
        }

        Map_Plan.ok[st] = Map_RunAStar(st);     // 搜索当前阶段最优边序列

        /* 第 0 段搜完后恢复出口节点原坐标 */
        if (st == STAGE_QRCODE) {
            if (Map_Plan.ok[st]) {
                Map_Plan.dist_mm[st] += exit_dist;
                Map_Plan.total_cost[st] += (float)exit_dist;
            }
            s_nodes[entry].x = saved_x;
            s_nodes[entry].y = saved_y;
            Map_RefreshEdgeCosts();
        }

        /* 第 7 段若启用回库停稳，累加从出口节点直入蓝块中心的距离 */
        if (st == STAGE_GO_HOME && Map_Plan.ok[st] && Map_Start.need_park) {
            int32_t park_dist = (int32_t)(fabsf(Map_Start.park_x - (float)saved_x) +
                                          fabsf(Map_Start.park_y - (float)saved_y));
            Map_Plan.dist_mm[st] += park_dist;
            Map_Plan.total_cost[st] += (float)park_dist;
        }
        if (!Map_Plan.ok[st]) {
            Map_Plan.len[st] = 0;               // 搜索失败确保长度为 0
        }
    }
}

/**
  * 函    数：查询带符号边对应的起终点世界坐标
  * 参    数：signed_edge 有向边（正=from->to，负=to->from）；sx/sy/tx/ty 输出坐标
  * 返 回 值：true=成功；false=未找到或参数无效
  */
bool Map_GetEdgePoints(int32_t signed_edge, float *sx, float *sy, float *tx, float *ty)
{
    if (signed_edge == 0 || sx == NULL || sy == NULL || tx == NULL || ty == NULL) {
        return false;
    }
    if (s_edge_num == 0) {                      // 防止未初始化直接查询
        Map_Init();
    }
    int32_t eid = (signed_edge < 0) ? -signed_edge : signed_edge;
    for (int32_t i = 0; i < s_edge_num; i++) {
        if (s_edges[i].id != eid) {
            continue;
        }
        /* 正边按 from->to，负边按 to->from */
        int32_t n0 = (signed_edge > 0) ? s_edges[i].from : s_edges[i].to;
        int32_t n1 = (signed_edge > 0) ? s_edges[i].to : s_edges[i].from;
        *sx = (float)s_nodes[n0].x;
        *sy = (float)s_nodes[n0].y;
        *tx = (float)s_nodes[n1].x;
        *ty = (float)s_nodes[n1].y;
        return true;
    }
    return false;
}

/**
  * 函    数：仅查询带符号边的终点坐标
  * 参    数：signed_edge 有向边编号；tx/ty 输出终点世界坐标 (mm)
  * 返 回 值：true=成功；false=失败
  */
bool Map_GetEdgeTarget(int32_t signed_edge, float *tx, float *ty)
{
    float sx, sy;
    return Map_GetEdgePoints(signed_edge, &sx, &sy, tx, ty);
}

/* ==================== 2. 内部代价与 A* 搜索 ==================== */

/**
  * 函    数：计算从节点 from 驶向节点 to 的世界航向角
  * 参    数：from 起点节点号；to 终点节点号
  * 返 回 值：航向角 (deg)，Y+ 向下为 0 度，逆时针为正
  */
static float Map_EdgeYaw(int32_t from, int32_t to)
{
    /* 与 Math_BodyToWorld 约定一致：F=(-sin(yaw), cos(yaw)) -> yaw=atan2(-dx, dy) */
    return Math_RadToDeg(atan2f(-(float)(s_nodes[to].x - s_nodes[from].x),
                                 (float)(s_nodes[to].y - s_nodes[from].y)));
}

/**
  * 函    数：计算两次航向之间的有效转向角幅值
  * 参    数：from_yaw 起始航向；to_yaw 目标航向
  * 返 回 值：转向角度 (deg)，小于死区返回 0
  */
static float Map_TurnDeg(float from_yaw, float to_yaw)
{
    float ang = fabsf(Math_Wrap180(to_yaw - from_yaw));
    return (ang > PLAN_TURN_DEADZONE) ? ang : 0.0f;
}

/**
  * 函    数：计算转向惩罚代价（等效行驶毫米数）
  * 参    数：from_yaw 起始航向；to_yaw 目标航向
  * 返 回 值：起步代价 + 按 90 度比例放大的旋转代价
  */
static float Map_TurnCost(float from_yaw, float to_yaw)
{
    float ang = Map_TurnDeg(from_yaw, to_yaw);
    return (ang <= 0.0f) ? 0.0f : (PLAN_TURN_BASE_COST + PLAN_TURN_90_COST * (ang / 90.0f));
}

/**
  * 函    数：计算两节点间曼哈顿距离（作为边长与 A* 启发函数）
  * 参    数：a/b 节点索引
  * 返 回 值：距离 (mm)
  */
static int32_t Map_Manhattan(int32_t a, int32_t b)
{
    int32_t dx = s_nodes[b].x - s_nodes[a].x;
    int32_t dy = s_nodes[b].y - s_nodes[a].y;
    return ((dx < 0) ? -dx : dx) + ((dy < 0) ? -dy : dy);
}

/**
  * 函    数：按当前节点坐标刷新所有通道边的距离代价
  * 参    数：无
  * 返 回 值：无
  */
static void Map_RefreshEdgeCosts(void)
{
    for (int32_t i = 0; i < s_edge_num; i++) {
        s_edges[i].cost = Map_Manhattan(s_edges[i].from, s_edges[i].to);
    }
}

/**
  * 函    数：在“有向边状态空间”上运行带转向代价的 A* 搜索
  * 参    数：stage 任务阶段编号 (0~7)
  * 返 回 值：true=找到最优路径并写入 Map_Plan；false=被障碍完全封死无路可走
  */
static bool Map_RunAStar(int32_t stage)
{
    int32_t start_node = s_stages[stage][0];    // 阶段起始节点
    int32_t end_node = s_stages[stage][1];      // 阶段目标节点
    float start_yaw = Map_Start.exit_yaw;       // 第 0 段使用出库朝向
    if (stage > 0) {
        (void)Map_GetDockYaw(stage - 1, &start_yaw); // 其余阶段承接上一工位对接朝向
    }
    float dock_yaw = 0.0f;
    bool has_dock = Map_GetDockYaw(stage, &dock_yaw);

    /* 1. 初始化所有搜索状态为未访问、代价无穷大 */
    for (int32_t i = 0; i < SEARCH_NUM; i++) {
        s_states[i].g = FLT_MAX;
        s_states[i].f = FLT_MAX;
        s_states[i].parent = -1;
        s_states[i].closed = false;
    }
    /* 为每条无向边建立正/反两个有向状态，分别记录驶出节点和行进航向 */
    for (int32_t i = 0; i < s_edge_num; i++) {
        s_states[2 * i].node     = s_edges[i].to;
        s_states[2 * i].yaw      = Map_EdgeYaw(s_edges[i].from, s_edges[i].to);
        s_states[2 * i + 1].node = s_edges[i].from;
        s_states[2 * i + 1].yaw  = Map_EdgeYaw(s_edges[i].to, s_edges[i].from);
    }
    /* 初始化虚拟起点状态 */
    s_states[START_STATE].node = start_node;
    s_states[START_STATE].yaw  = start_yaw;
    s_states[START_STATE].g    = 0.0f;
    s_states[START_STATE].f    = (float)Map_Manhattan(start_node, end_node);

    /* 2. A* 主循环：每次选取 f 最小的未闭合状态展开 */
    for (;;) {
        int32_t cur = -1;
        float min_f = FLT_MAX;
        for (int32_t i = 0; i < SEARCH_NUM; i++) {
            if (!s_states[i].closed && s_states[i].f < min_f) {
                cur = i;
                min_f = s_states[i].f;
            }
        }
        if (cur < 0) return false;              // 开放集为空，说明无可达路径
        if (cur == GOAL_STATE) break;           // 虚拟终点出队，找到全局最优

        s_states[cur].closed = true;
        /* 若已到达目标节点，尝试经由最终对接转向进入虚拟终点 GOAL_STATE */
        if (s_states[cur].node == end_node) {
            float new_g = s_states[cur].g + (has_dock ? Map_TurnCost(s_states[cur].yaw, dock_yaw) : 0.0f);
            if (new_g < s_states[GOAL_STATE].g) {
                s_states[GOAL_STATE].g = new_g;
                s_states[GOAL_STATE].f = new_g;
                s_states[GOAL_STATE].parent = cur;
                s_states[GOAL_STATE].closed = false;
            }
            continue;
        }

        /* 枚举从当前节点出发的所有未封锁通道边 */
        int32_t cur_node = s_states[cur].node;
        float cur_yaw = s_states[cur].yaw;
        for (int32_t i = 0; i < s_edge_num; i++) {
            if (s_edges[i].blocked) continue;   // 跳过被障碍柱封锁的边
            int32_t next;
            if (s_edges[i].from == cur_node) next = 2 * i;          // 正向驶入
            else if (s_edges[i].to == cur_node) next = 2 * i + 1;   // 反向驶入
            else continue;

            /* 转移代价 = 边距离代价 + 从上一段航向转至本段航向的惩罚 */
            float new_g = s_states[cur].g + (float)s_edges[i].cost + Map_TurnCost(cur_yaw, s_states[next].yaw);
            if (new_g < s_states[next].g) {
                s_states[next].g = new_g;
                s_states[next].f = new_g + (float)Map_Manhattan(s_states[next].node, end_node);
                s_states[next].parent = cur;
                s_states[next].closed = false;
            }
        }
    }

    /* 3. 从 GOAL_STATE 沿 parent 指针回溯出反向边序列 */
    int32_t cnt = 0;
    int32_t cursor = s_states[GOAL_STATE].parent;
    while (cursor != START_STATE) {
        if (cursor < 0 || cnt >= MAP_MAX_PATH_LEN) return false;
        int32_t eidx = cursor / 2;
        int32_t sign = ((cursor % 2) == 0) ? 1 : -1;    // 偶数=正向，奇数=反向
        Map_Plan.edge_path[stage][cnt++] = sign * s_edges[eidx].id;
        cursor = s_states[cursor].parent;
    }
    /* 原地翻转得到起点->终点的正向执行序列 */
    for (int32_t k = 0; k < cnt / 2; k++) {
        int32_t tmp = Map_Plan.edge_path[stage][k];
        Map_Plan.edge_path[stage][k] = Map_Plan.edge_path[stage][cnt - 1 - k];
        Map_Plan.edge_path[stage][cnt - 1 - k] = tmp;
    }

    /* 4. 汇总本阶段距离、转向次数、累计转角与总代价 */
    Map_Plan.len[stage] = cnt;
    Map_Plan.total_cost[stage] = s_states[GOAL_STATE].g;

    float prev_yaw = start_yaw;
    for (int32_t k = 0; k <= cnt; k++) {
        float step_yaw;
        if (k == cnt) {
            if (!has_dock) break;
            step_yaw = dock_yaw;                // 最后一步计入工位对接转向
        } else {
            int32_t se = Map_Plan.edge_path[stage][k];
            int32_t eidx = ((se < 0) ? -se : se) - 1;
            int32_t st_idx = 2 * eidx + ((se < 0) ? 1 : 0);
            step_yaw = s_states[st_idx].yaw;
            Map_Plan.dist_mm[stage] += s_edges[eidx].cost;
        }
        float td = Map_TurnDeg(prev_yaw, step_yaw);
        if (td > 0.0f) Map_Plan.turn_cnt[stage]++;
        Map_Plan.turn_deg[stage] += td;
        prev_yaw = step_yaw;
    }
    return true;
}
