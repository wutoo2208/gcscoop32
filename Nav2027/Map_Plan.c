#include "Map_Plan.h"

#include <float.h>
#include <math.h>
#include <string.h>

/*
 * ============================================================================
 * 3x3 安全通道节点 (N0..N8)、道路边 (E1..E12) 与 5x5 蛇形障碍格 (0..24)
 * ============================================================================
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
 * 5x5 蛇形方格（480mm/格）-> 封锁边：
 *   24(-)       15(E8)    14(-)     5(E3)    4(-)     row=0 [Top]
 *   23(E11)     16(-)     13(E6)    6(-)     3(E1)    row=1
 *   22(-)       17(E9)    12(-)     7(E4)    2(E2)    row=2
 *   21(E12)     18(-)     11(E7)    8(-)     1(E2)    row=3
 *   20(E10/12)  19(E10)   10(-)     9(E5)    0(-)     row=4 [Bottom]
 * ============================================================================
 */

typedef enum {
    NODE_ZONE1 = 0,
    NODE_QR    = 1,
    NODE_ZONE2 = 2,
    NODE_PROC  = 3,
    NODE_RAW   = 4,
    NODE_MID   = 5,
    NODE_SAVE  = 6,
    NODE_TL    = 7,
    NODE_BL    = 8,
    NODE_NUM   = 9
} Map_NodeId;

typedef struct {
    int32_t id;
    int32_t x;
    int32_t y;
} Map_Node;

typedef struct {
    int32_t id;
    int32_t from;
    int32_t to;
    int32_t cost;
    bool blocked;
} Map_Edge;

typedef struct {
    float g;
    float f;
    float yaw;
    int32_t node;
    int32_t parent;
    bool closed;
} AStar_State;

typedef struct {
    int32_t count;
    int32_t edges[2];
} Grid_EdgeEntry;

#define START_STATE     (2 * MAP_MAX_EDGES)
#define GOAL_STATE      (START_STATE + 1)
#define SEARCH_NUM      (GOAL_STATE + 1)

static const int32_t k_node_xy[NODE_NUM][2] = {
    {NODE0_X, NODE0_Y}, // N0: 1号区出口角点
    {NODE1_X, NODE1_Y}, // N1: 扫码区
    {NODE2_X, NODE2_Y}, // N2: 2号区出口角点
    {NODE3_X, NODE3_Y}, // N3: 粗加工走廊
    {NODE4_X, NODE4_Y}, // N4: 原料走廊
    {NODE5_X, NODE5_Y}, // N5: 中心交叉点
    {NODE6_X, NODE6_Y}, // N6: 暂存走廊
    {NODE7_X, NODE7_Y}, // N7: 左上角点
    {NODE8_X, NODE8_Y}  // N8: 左下角点
};

static const int32_t k_edge_def[12][3] = {
    { 1, NODE_ZONE1, NODE_QR   },
    { 2, NODE_QR,    NODE_ZONE2},
    { 3, NODE_ZONE1, NODE_RAW  },
    { 4, NODE_QR,    NODE_MID  },
    { 5, NODE_ZONE2, NODE_PROC },
    { 6, NODE_RAW,   NODE_MID  },
    { 7, NODE_MID,   NODE_PROC },
    { 8, NODE_RAW,   NODE_TL   },
    { 9, NODE_MID,   NODE_SAVE },
    {10, NODE_PROC,  NODE_BL   },
    {11, NODE_TL,    NODE_SAVE },
    {12, NODE_SAVE,  NODE_BL   }
};

/* 5x5 蛇形方格编号 -> 封锁的通道边 */
static const Grid_EdgeEntry k_grid_edges[MAP_GRID_NUM] = {
    {0, { 0,  0}}, {1, { 2,  0}}, {1, { 2,  0}}, {1, { 1,  0}}, {0, { 0,  0}}, // 0..4
    {1, { 3,  0}}, {0, { 0,  0}}, {1, { 4,  0}}, {0, { 0,  0}}, {1, { 5,  0}}, // 5..9
    {0, { 0,  0}}, {1, { 7,  0}}, {0, { 0,  0}}, {1, { 6,  0}}, {0, { 0,  0}}, // 10..14
    {1, { 8,  0}}, {0, { 0,  0}}, {1, { 9,  0}}, {0, { 0,  0}}, {1, {10,  0}}, // 15..19
    {2, {12, 10}}, {1, {12,  0}}, {0, { 0,  0}}, {1, {11,  0}}, {0, { 0,  0}}  // 20..24
};

/* 固定 8 段比赛路线的起点和终点节点 */
static int32_t s_stages[STAGE_NUM][2] = {
    {NODE_ZONE1, NODE_QR   }, // STAGE_QRCODE
    {NODE_QR,    NODE_RAW  }, // STAGE_RAW_1
    {NODE_RAW,   NODE_PROC }, // STAGE_PROC_1
    {NODE_PROC,  NODE_SAVE }, // STAGE_SAVE_1
    {NODE_SAVE,  NODE_RAW  }, // STAGE_RAW_2
    {NODE_RAW,   NODE_PROC }, // STAGE_PROC_2
    {NODE_PROC,  NODE_SAVE }, // STAGE_SAVE_2
    {NODE_SAVE,  NODE_ZONE1}  // STAGE_GO_HOME
};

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

static Map_Node s_nodes[MAP_MAX_NODES];
static Map_Edge s_edges[MAP_MAX_EDGES];
static int32_t s_edge_num = 0;
static AStar_State s_states[SEARCH_NUM];
static uint8_t s_zone = START_ZONE_1;

/* 内部辅助声明 */
static float Map_EdgeYaw(int32_t from, int32_t to);
static float Map_TurnDeg(float from_yaw, float to_yaw);
static float Map_TurnCost(float from_yaw, float to_yaw);
static int32_t Map_Manhattan(int32_t a, int32_t b);
static void Map_RefreshEdgeCosts(void);
static bool Map_RunAStar(int32_t stage, Map_PlanResult *result);

/* ==================== 1. 对外接口：初始化、选区与规划 ==================== */

/**
  * @brief  初始化 3x3 通道节点与 12 条无向可行边
  */
void Map_Init(void)
{
    for (int32_t i = 0; i < NODE_NUM; i++) {
        s_nodes[i].id = i;
        s_nodes[i].x = k_node_xy[i][0];
        s_nodes[i].y = k_node_xy[i][1];
    }
    s_edge_num = 12;
    for (int32_t i = 0; i < s_edge_num; i++) {
        s_edges[i].id = k_edge_def[i][0];
        s_edges[i].from = k_edge_def[i][1];
        s_edges[i].to = k_edge_def[i][2];
        s_edges[i].blocked = false;
    }
    Map_RefreshEdgeCosts();
}

/**
  * @brief  切换 1/2 号启停区并更新首末段拓扑节点
  */
bool Map_SetStartZone(uint8_t zone)
{
    if (zone != START_ZONE_1 && zone != START_ZONE_2) {
        return false;
    }
    s_zone = zone;
    const Map_StartInfo *info = &k_start_info[s_zone - 1];
    s_stages[STAGE_QRCODE][0] = info->entry_node;
    s_stages[STAGE_GO_HOME][1] = info->entry_node;
    return true;
}

uint8_t Map_GetStartZone(void)
{
    return s_zone;
}

const Map_StartInfo *Map_GetStartInfo(void)
{
    return &k_start_info[s_zone - 1];
}

/**
  * @brief  世界坐标 (x, y) 转换为 5x5 蛇形障碍格编号 (0~24)，出界或压边返回 -1
  */
int32_t Map_XYToGrid(float x, float y, float cell_margin)
{
    if (x < 0.0f || x >= MAP_SIZE_MM || y < 0.0f || y >= MAP_SIZE_MM) {
        return -1;
    }
    int32_t col = (int32_t)(x / MAP_GRID_MM);
    int32_t row_top = (int32_t)(y / MAP_GRID_MM);
    if (col < 0 || col >= 5 || row_top < 0 || row_top >= 5) {
        return -1;
    }
    if (cell_margin > 0.0f) {
        float lx = x - (float)col * MAP_GRID_MM;
        float ly = y - (float)row_top * MAP_GRID_MM;
        if (lx < cell_margin || lx > (MAP_GRID_MM - cell_margin) ||
            ly < cell_margin || ly > (MAP_GRID_MM - cell_margin)) {
            return -1;
        }
    }
    int32_t row_bot = 4 - row_top;
    return col * 5 + (((col & 1) == 0) ? row_bot : row_top);
}

int32_t Map_GridToEdges(int32_t grid_id, int32_t edges_out[2])
{
    if (edges_out == NULL || grid_id < 0 || grid_id >= MAP_GRID_NUM) {
        return 0;
    }
    const Grid_EdgeEntry *e = &k_grid_edges[grid_id];
    for (int32_t i = 0; i < e->count; i++) {
        edges_out[i] = e->edges[i];
    }
    return e->count;
}

bool Map_GetDockYaw(int32_t stage, float *yaw_deg)
{
    if (yaw_deg == NULL) {
        return false;
    }
    switch ((Stage_Id)stage) {
        case STAGE_QRCODE:
            *yaw_deg = DOCK_YAW_QRCODE;
            return true;
        case STAGE_RAW_1:
        case STAGE_RAW_2:
            *yaw_deg = DOCK_YAW_RAW;
            return true;
        case STAGE_PROC_1:
        case STAGE_PROC_2:
            *yaw_deg = DOCK_YAW_PROC;
            return true;
        case STAGE_SAVE_1:
        case STAGE_SAVE_2:
            *yaw_deg = DOCK_YAW_SAVE;
            return true;
        case STAGE_GO_HOME: {
            const Map_StartInfo *info = Map_GetStartInfo();
            if (!info->need_park) {
                return false;
            }
            *yaw_deg = info->park_yaw;
            return true;
        }
        default:
            return false;
    }
}

/**
  * @brief  输入障碍格编号清单，用 A* 一次性算完全场 8 段绕障路线
  */
void Map_PlanAll(const int32_t *obs_grids, int32_t obs_cnt, Map_PlanResult *result)
{
    if (result == NULL) {
        return;
    }
    memset(result, 0, sizeof(*result));
    const Map_StartInfo *info = Map_GetStartInfo();
    result->start_zone = info->zone;

    if (obs_grids == NULL || obs_cnt < 0) {
        obs_cnt = 0;
    }

    /* 1. 重置图并把障碍格映射成封锁的边 */
    Map_Init();
    for (int32_t i = 0; i < obs_cnt; i++) {
        int32_t blocked[2];
        int32_t n = Map_GridToEdges(obs_grids[i], blocked);
        for (int32_t k = 0; k < n; k++) {
            for (int32_t j = 0; j < s_edge_num; j++) {
                if (s_edges[j].id == blocked[k]) {
                    s_edges[j].blocked = true;
                    break;
                }
            }
        }
    }

    /* 2. 逐段运行 A* 规划（第 0 段临时把入口节点挪到出库过渡点以精确计距） */
    for (int32_t st = 0; st < STAGE_NUM; st++) {
        int32_t entry = info->entry_node;
        int32_t saved_x = s_nodes[entry].x;
        int32_t saved_y = s_nodes[entry].y;
        int32_t exit_dist = 0;

        if (st == STAGE_QRCODE) {
            exit_dist = (int32_t)(fabsf(info->exit_x - info->init_x) +
                                  fabsf(info->exit_y - info->init_y));
            s_nodes[entry].x = (int32_t)info->exit_x;
            s_nodes[entry].y = (int32_t)info->exit_y;
            Map_RefreshEdgeCosts();
        }

        result->ok[st] = Map_RunAStar(st, result);

        if (st == STAGE_QRCODE) {
            if (result->ok[st]) {
                result->dist_mm[st] += exit_dist;
                result->total_cost[st] += (float)exit_dist;
            }
            s_nodes[entry].x = saved_x;
            s_nodes[entry].y = saved_y;
            Map_RefreshEdgeCosts();
        }

        if (st == STAGE_GO_HOME && result->ok[st] && info->need_park) {
            int32_t park_dist = (int32_t)(fabsf(info->park_x - (float)saved_x) +
                                          fabsf(info->park_y - (float)saved_y));
            result->dist_mm[st] += park_dist;
            result->total_cost[st] += (float)park_dist;
        }

        if (!result->ok[st]) {
            result->len[st] = 0;
        }
    }
}

bool Map_GetEdgePoints(int32_t signed_edge, float *sx, float *sy, float *tx, float *ty)
{
    if (signed_edge == 0 || sx == NULL || sy == NULL || tx == NULL || ty == NULL) {
        return false;
    }
    if (s_edge_num == 0) {
        Map_Init();
    }
    int32_t eid = (signed_edge < 0) ? -signed_edge : signed_edge;
    for (int32_t i = 0; i < s_edge_num; i++) {
        if (s_edges[i].id != eid) {
            continue;
        }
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

bool Map_GetEdgeTarget(int32_t signed_edge, float *tx, float *ty)
{
    float sx, sy;
    return Map_GetEdgePoints(signed_edge, &sx, &sy, tx, ty);
}

/* ==================== 2. 内部代价计算与带转向代价 A* ==================== */

static float Map_EdgeYaw(int32_t from, int32_t to)
{
    float dx = (float)(s_nodes[to].x - s_nodes[from].x);
    float dy = (float)(s_nodes[to].y - s_nodes[from].y);
    return Math_RadToDeg(atan2f(-dx, dy));
}

static float Map_TurnDeg(float from_yaw, float to_yaw)
{
    float ang = fabsf(Math_Wrap180(to_yaw - from_yaw));
    return (ang > PLAN_TURN_DEADZONE) ? ang : 0.0f;
}

static float Map_TurnCost(float from_yaw, float to_yaw)
{
    float ang = Map_TurnDeg(from_yaw, to_yaw);
    if (ang <= 0.0f) {
        return 0.0f;
    }
    return PLAN_TURN_BASE_COST + PLAN_TURN_90_COST * (ang / 90.0f);
}

static int32_t Map_Manhattan(int32_t a, int32_t b)
{
    int32_t dx = s_nodes[b].x - s_nodes[a].x;
    int32_t dy = s_nodes[b].y - s_nodes[a].y;
    return ((dx < 0) ? -dx : dx) + ((dy < 0) ? -dy : dy);
}

static void Map_RefreshEdgeCosts(void)
{
    for (int32_t i = 0; i < s_edge_num; i++) {
        s_edges[i].cost = Map_Manhattan(s_edges[i].from, s_edges[i].to);
    }
}

static bool Map_RunAStar(int32_t stage, Map_PlanResult *result)
{
    int32_t start_node = s_stages[stage][0];
    int32_t end_node = s_stages[stage][1];
    float start_yaw = Map_GetStartInfo()->exit_yaw;
    if (stage > 0) {
        (void)Map_GetDockYaw(stage - 1, &start_yaw);
    }
    float dock_yaw = 0.0f;
    bool has_dock = Map_GetDockYaw(stage, &dock_yaw);

    /* 1. 初始化开放集合与起点状态（每条无向边拆成正/反两个有向状态以记录进入车头朝向） */
    for (int32_t i = 0; i < SEARCH_NUM; i++) {
        s_states[i].g = FLT_MAX;
        s_states[i].f = FLT_MAX;
        s_states[i].parent = -1;
        s_states[i].closed = false;
    }
    for (int32_t i = 0; i < s_edge_num; i++) {
        s_states[2 * i].node     = s_edges[i].to;
        s_states[2 * i].yaw      = Map_EdgeYaw(s_edges[i].from, s_edges[i].to);
        s_states[2 * i + 1].node = s_edges[i].from;
        s_states[2 * i + 1].yaw  = Map_EdgeYaw(s_edges[i].to, s_edges[i].from);
    }
    s_states[START_STATE].node = start_node;
    s_states[START_STATE].yaw  = start_yaw;
    s_states[START_STATE].g    = 0.0f;
    s_states[START_STATE].f    = (float)Map_Manhattan(start_node, end_node);

    /* 2. 循环选取 f 值最小的状态并展开邻居 */
    for (;;) {
        int32_t cur = -1;
        float min_f = FLT_MAX;
        for (int32_t i = 0; i < SEARCH_NUM; i++) {
            if (!s_states[i].closed && s_states[i].f < min_f) {
                cur = i;
                min_f = s_states[i].f;
            }
        }
        if (cur < 0) {
            return false;                               // 无可达路径
        }
        if (cur == GOAL_STATE) {
            break;                                      // 找到最优路径
        }

        s_states[cur].closed = true;

        /* 3. 到达终点节点时叠加最后一次对接转向代价 */
        if (s_states[cur].node == end_node) {
            float turn_c = has_dock ? Map_TurnCost(s_states[cur].yaw, dock_yaw) : 0.0f;
            float new_g = s_states[cur].g + turn_c;
            if (new_g < s_states[GOAL_STATE].g) {
                s_states[GOAL_STATE].g = new_g;
                s_states[GOAL_STATE].f = new_g;
                s_states[GOAL_STATE].parent = cur;
                s_states[GOAL_STATE].closed = false;
            }
            continue;
        }

        /* 4. 展开当前节点的相邻无障碍边 */
        int32_t cur_node = s_states[cur].node;
        float cur_yaw = s_states[cur].yaw;
        for (int32_t i = 0; i < s_edge_num; i++) {
            if (s_edges[i].blocked) {
                continue;
            }
            int32_t next;
            if (s_edges[i].from == cur_node) {
                next = 2 * i;
            } else if (s_edges[i].to == cur_node) {
                next = 2 * i + 1;
            } else {
                continue;
            }
            float step_c = (float)s_edges[i].cost + Map_TurnCost(cur_yaw, s_states[next].yaw);
            float new_g = s_states[cur].g + step_c;
            if (new_g < s_states[next].g) {
                s_states[next].g = new_g;
                s_states[next].f = new_g + (float)Map_Manhattan(s_states[next].node, end_node);
                s_states[next].parent = cur;
                s_states[next].closed = false;
            }
        }
    }

    /* 5. 从终点回溯并翻转为正序带符号边序列，同时统计里程与转向 */
    int32_t cnt = 0;
    int32_t cursor = s_states[GOAL_STATE].parent;
    while (cursor != START_STATE) {
        if (cursor < 0 || cnt >= MAP_MAX_PATH_LEN) {
            return false;
        }
        int32_t eidx = cursor / 2;
        int32_t sign = ((cursor % 2) == 0) ? 1 : -1;
        result->edge_path[stage][cnt++] = sign * s_edges[eidx].id;
        cursor = s_states[cursor].parent;
    }
    for (int32_t k = 0; k < cnt / 2; k++) {
        int32_t tmp = result->edge_path[stage][k];
        result->edge_path[stage][k] = result->edge_path[stage][cnt - 1 - k];
        result->edge_path[stage][cnt - 1 - k] = tmp;
    }

    result->len[stage] = cnt;
    result->total_cost[stage] = s_states[GOAL_STATE].g;

    float prev_yaw = start_yaw;
    for (int32_t k = 0; k <= cnt; k++) {
        float step_yaw;
        if (k == cnt) {
            if (!has_dock) {
                break;
            }
            step_yaw = dock_yaw;
        } else {
            int32_t se = result->edge_path[stage][k];
            int32_t eidx = ((se < 0) ? -se : se) - 1;
            int32_t st_idx = 2 * eidx + ((se < 0) ? 1 : 0);
            step_yaw = s_states[st_idx].yaw;
            result->dist_mm[stage] += s_edges[eidx].cost;
        }
        float td = Map_TurnDeg(prev_yaw, step_yaw);
        if (td > 0.0f) {
            result->turn_cnt[stage]++;
        }
        result->turn_deg[stage] += td;
        prev_yaw = step_yaw;
    }
    return true;
}
