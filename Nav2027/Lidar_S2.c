#include "Lidar_S2.h"

#include <math.h>
#include <string.h>

#include "Map_Plan.h"

/*
 * 思岚 RPLIDAR S2 帧格式 (1Mbps 8N1)：
 * 1) 7B 应答头：[0]0xA5 [1]0x5A [2..5]包长(低30位) [6]类型(0x85=Dense 84B, 0x81=Std 5B)
 * 2) 84B Dense：[0]0xA|chk低4 [1]0x5|chk高4 [2]角低8 [3]S|角高7 [4..83]40个uint16距离(mm)
 * 3) 5B Std：[0]Q|!S|S [1]角低7|C [2]角高8 [3..4]距离Q2(除以4得mm)
 */

Lidar_State Lidar_CurState = LIDAR_IDLE;
int32_t Lidar_ObsGrids[MAP_GRID_NUM];
int32_t Lidar_ObsCnt = 0;
uint16_t Lidar_GridVotes[MAP_GRID_NUM];
uint32_t Lidar_GoodPkt = 0;
uint32_t Lidar_BadPkt = 0;

/* 文件内私有状态 */
static uint8_t s_zone = START_ZONE_1;
static float s_car_x = ZONE1_INIT_X, s_car_y = ZONE1_INIT_Y, s_car_yaw = 0.0f;
static float s_off_x = LIDAR_OFFSET_X, s_off_y = LIDAR_OFFSET_Y, s_off_yaw = LIDAR_OFFSET_YAW;
static uint32_t s_start_ms = 0;

static uint8_t s_rx_buf[84];
static uint16_t s_rx_len = 0;
static uint8_t s_prev_pkt[84];
static bool s_has_prev_pkt = false;
static float s_prev_angle = 0.0f;
static float s_last_std_angle = 0.0f;
static bool s_has_std_angle = false;

static bool s_warmup_done = false;
static uint16_t s_rev_cnt = 0;
static uint32_t s_rev_pts = 0;
static uint16_t s_rev_hits[MAP_GRID_NUM];

static void ShiftLeft(uint16_t count);
static void VotePoint(float angle_deg, float dist_mm);
static void FinishOneRev(void);
static int ParseDesc(void);
static int ParseDense(void);
static int ParseStd(void);

/* ==================== 1. 主要对外接口 ==================== */

void Lidar_Init(uint8_t start_zone, uint32_t now_ms)
{
    s_zone = (start_zone == START_ZONE_2) ? START_ZONE_2 : START_ZONE_1;
    if (s_zone == START_ZONE_2) {
        s_car_x = ZONE2_INIT_X;
        s_car_y = ZONE2_INIT_Y;
    } else {
        s_car_x = ZONE1_INIT_X;
        s_car_y = ZONE1_INIT_Y;
    }
    s_car_yaw = (float)START_YAW_DEG;
    s_off_x = LIDAR_OFFSET_X;
    s_off_y = LIDAR_OFFSET_Y;
    s_off_yaw = LIDAR_OFFSET_YAW;
    s_start_ms = now_ms;

    s_rx_len = 0;
    s_has_prev_pkt = false;
    s_prev_angle = 0.0f;
    s_last_std_angle = 0.0f;
    s_has_std_angle = false;
    s_warmup_done = false;
    s_rev_cnt = 0;
    s_rev_pts = 0;

    memset(s_rev_hits, 0, sizeof(s_rev_hits));
    memset(Lidar_GridVotes, 0, sizeof(Lidar_GridVotes));
    memset(Lidar_ObsGrids, 0, sizeof(Lidar_ObsGrids));
    Lidar_ObsCnt = 0;
    Lidar_GoodPkt = 0;
    Lidar_BadPkt = 0;
    Lidar_CurState = LIDAR_WAIT_DESC;
}

void Lidar_SetMount(float car_yaw, float off_x, float off_y, float off_yaw)
{
    s_car_yaw = car_yaw;
    s_off_x = off_x;
    s_off_y = off_y;
    s_off_yaw = off_yaw;
}

void Lidar_FeedBytes(const uint8_t *data, uint16_t len, uint32_t now_ms)
{
    (void)now_ms;
    if (data == NULL || len == 0) {
        return;
    }
    if (Lidar_CurState == LIDAR_IDLE || Lidar_CurState == LIDAR_DONE ||
        Lidar_CurState == LIDAR_TIMEOUT || Lidar_CurState == LIDAR_ERROR) {
        return;
    }

    for (uint16_t i = 0; i < len; i++) {
        if (s_rx_len >= sizeof(s_rx_buf)) {
            Lidar_BadPkt++;
            ShiftLeft(1);
        }
        s_rx_buf[s_rx_len++] = data[i];

        /* 0=字节不够，1=继续解，2=扫完结束 */
        while (s_rx_len > 0) {
            int ret = 0;
            if (Lidar_CurState == LIDAR_WAIT_DESC) {
                ret = ParseDesc();
            } else if (Lidar_CurState == LIDAR_RUN_DENSE) {
                ret = ParseDense();
            } else if (Lidar_CurState == LIDAR_RUN_STD) {
                ret = ParseStd();
            }
            if (ret == 0) {
                break;
            }
            if (ret == 2) {
                return;
            }
        }
    }
}

void Lidar_CheckTimeout(uint32_t now_ms)
{
    if (Lidar_CurState == LIDAR_WAIT_DESC ||
        Lidar_CurState == LIDAR_RUN_STD ||
        Lidar_CurState == LIDAR_RUN_DENSE) {
        if ((uint32_t)(now_ms - s_start_ms) >= LIDAR_TIMEOUT_MS) {
            Lidar_CurState = LIDAR_TIMEOUT;
        }
    }
}

bool Lidar_IsDone(void)
{
    return Lidar_CurState == LIDAR_DONE;
}

bool Lidar_HasError(void)
{
    return (Lidar_CurState == LIDAR_TIMEOUT || Lidar_CurState == LIDAR_ERROR);
}

/* ==================== 2. 指令帧构造 ==================== */

uint16_t Lidar_MakeStopCmd(uint8_t out[2])
{
    out[0] = 0xA5; out[1] = 0x25;       // 停止扫描
    return 2;
}

uint16_t Lidar_MakeResetCmd(uint8_t out[2])
{
    out[0] = 0xA5; out[1] = 0x40;       // 软复位
    return 2;
}

uint16_t Lidar_MakeStdScanCmd(uint8_t out[2])
{
    out[0] = 0xA5; out[1] = 0x20;       // 标准 5B 扫描
    return 2;
}

uint16_t Lidar_MakeDenseScanCmd(uint8_t out[9])
{
    static const uint8_t cmd[9] = {0xA5, 0x82, 0x05, 0, 0, 0, 0, 0, 0x22};
    memcpy(out, cmd, sizeof(cmd));
    return 9;
}

uint16_t Lidar_MakeMotorCmd(uint16_t rpm, uint8_t out[6])
{
    out[0] = 0xA5;
    out[1] = 0xA8;                      // 设置电机转速
    out[2] = 0x02;
    Math_WriteU16LE(&out[3], rpm);
    uint8_t chk = 0;
    for (uint16_t i = 0; i < 5; i++) {
        chk ^= out[i];
    }
    out[5] = chk;
    return 6;
}

/* ==================== 3. 内部投影、投票与解帧 ==================== */

static void ShiftLeft(uint16_t count)
{
    if (count == 0 || count >= s_rx_len || count >= (uint16_t)sizeof(s_rx_buf)) {
        s_rx_len = 0;
        return;
    }
    memmove(s_rx_buf, &s_rx_buf[count], (size_t)(s_rx_len - count));
    s_rx_len = (uint16_t)(s_rx_len - count);
}

static void VotePoint(float angle_deg, float dist_mm)
{
    if (dist_mm < LIDAR_MIN_DIST || dist_mm > LIDAR_MAX_DIST) {
        return;
    }

    float mdx = 0.0f, mdy = 0.0f;
    Math_BodyToWorld(s_car_yaw, s_off_x, s_off_y, &mdx, &mdy);

    float ray_yaw = s_car_yaw + s_off_yaw + LIDAR_ANGLE_SIGN * angle_deg;
    float rdx = 0.0f, rdy = 0.0f;
    Math_BodyToWorld(ray_yaw, dist_mm, 0.0f, &rdx, &rdy);

    float wx = s_car_x + mdx + rdx;
    float wy = s_car_y + mdy + rdy;

    /* 过滤围墙、三个工位台边缘和自身车体周边 */
    if (wx < LIDAR_WALL_MARGIN || wx > (MAP_SIZE_MM - LIDAR_WALL_MARGIN) ||
        wy < LIDAR_WALL_MARGIN || wy > (MAP_SIZE_MM - LIDAR_WALL_MARGIN)) {
        return;
    }
    if (wy < 130.0f && wx > 920.0f && wx < 1480.0f) return;                 // 原料转盘
    if (wy > (MAP_SIZE_MM - 170.0f) && wx > 890.0f && wx < 1510.0f) return; // 粗加工台
    if (wx > (MAP_SIZE_MM - 170.0f) && wy > 890.0f && wy < 1510.0f) return; // 暂存台
    if (fabsf(wx - s_car_x) < 190.0f && fabsf(wy - s_car_y) < 190.0f) return;

    int32_t gid = Map_XYToGrid(wx, wy, LIDAR_CELL_MARGIN);
    int32_t self_gid = (s_zone == START_ZONE_2) ? 0 : 4;
    if (gid < 0 || gid >= MAP_GRID_NUM || gid == self_gid) {
        return;
    }

    if (s_warmup_done && s_rev_hits[gid] < 65535U) {
        s_rev_hits[gid]++;
    }
    s_rev_pts++;
}

static void FinishOneRev(void)
{
    if (!s_warmup_done) {               // 丢弃刚启动时的首个不完整半圈
        s_warmup_done = true;
        memset(s_rev_hits, 0, sizeof(s_rev_hits));
        s_rev_pts = 0;
        return;
    }

    for (int g = 0; g < MAP_GRID_NUM; g++) {
        if (s_rev_hits[g] >= LIDAR_MIN_PTS_REV) {
            Lidar_GridVotes[g]++;
        }
        s_rev_hits[g] = 0;
    }
    s_rev_pts = 0;
    s_rev_cnt++;

    if (s_rev_cnt >= LIDAR_TARGET_REVS) {
        int32_t locked = 0;
        for (int g = 0; g < MAP_GRID_NUM; g++) {
            if (Lidar_GridVotes[g] >= LIDAR_MIN_VOTE_REVS) {
                Lidar_ObsGrids[locked++] = g;
            }
        }
        Lidar_ObsCnt = locked;
        Lidar_CurState = LIDAR_DONE;
    }
}

static int ParseDesc(void)
{
    if (s_rx_buf[0] != 0xA5) { ShiftLeft(1); return 1; }
    if (s_rx_len >= 2 && s_rx_buf[1] != 0x5A) { ShiftLeft(1); return 1; }
    if (s_rx_len < 7) return 0;

    uint32_t pkt_len = (uint32_t)s_rx_buf[2] | ((uint32_t)s_rx_buf[3] << 8) |
                       ((uint32_t)s_rx_buf[4] << 16) | ((uint32_t)(s_rx_buf[5] & 0x3FU) << 24);
    uint8_t dtype = s_rx_buf[6];

    if (dtype == 0x85 && pkt_len == 84) {
        Lidar_CurState = LIDAR_RUN_DENSE;
        ShiftLeft(7);
        return 1;
    }
    if (dtype == 0x81 && pkt_len == 5) {
        Lidar_CurState = LIDAR_RUN_STD;
        ShiftLeft(7);
        return 1;
    }
    Lidar_BadPkt++;
    ShiftLeft(1);
    return 1;
}

static int ParseDense(void)
{
    if ((s_rx_buf[0] >> 4) != 0x0A) { Lidar_BadPkt++; ShiftLeft(1); return 1; }
    if (s_rx_len >= 2 && (s_rx_buf[1] >> 4) != 0x05) { Lidar_BadPkt++; ShiftLeft(1); return 1; }
    if (s_rx_len < 84) return 0;

    uint8_t expect_chk = (uint8_t)((s_rx_buf[0] & 0x0FU) | ((s_rx_buf[1] & 0x0FU) << 4));
    uint8_t calc_chk = 0;
    for (uint16_t i = 2; i < 84; i++) {
        calc_chk ^= s_rx_buf[i];
    }
    if (calc_chk != expect_chk) {
        Lidar_BadPkt++;
        ShiftLeft(1);
        return 1;
    }

    bool is_new_scan = (s_rx_buf[3] & 0x80U) != 0U;
    uint16_t ang_q6 = (uint16_t)s_rx_buf[2] | ((uint16_t)(s_rx_buf[3] & 0x7FU) << 8);
    float cur_ang = (float)ang_q6 / 64.0f;
    Lidar_GoodPkt++;

    if (s_has_prev_pkt && !is_new_scan) {
        float diff = Math_Wrap360(cur_ang - s_prev_angle);
        if (diff <= 90.0f) {
            float last_ang = s_prev_angle;
            for (uint16_t k = 0; k < 40; k++) {
                uint16_t dist = Math_ReadU16LE(&s_prev_pkt[4 + k * 2]);
                float pt_ang = Math_Wrap360(s_prev_angle + (diff * (float)k) / 40.0f);
                if (k > 0 && pt_ang < last_ang) {
                    FinishOneRev();
                    if (Lidar_CurState == LIDAR_DONE) {
                        s_rx_len = 0;
                        return 2;
                    }
                }
                VotePoint(pt_ang, (float)dist);
                last_ang = pt_ang;
            }
            if (cur_ang < last_ang) {
                FinishOneRev();
                if (Lidar_CurState == LIDAR_DONE) {
                    s_rx_len = 0;
                    return 2;
                }
            }
        }
    }

    memcpy(s_prev_pkt, s_rx_buf, 84);
    s_prev_angle = cur_ang;
    s_has_prev_pkt = true;
    s_rx_len = 0;
    return 1;
}

static int ParseStd(void)
{
    if (s_rx_len < 5) return 0;

    uint8_t s = s_rx_buf[0] & 0x01U;
    uint8_t s_bar = (s_rx_buf[0] >> 1) & 0x01U;
    uint8_t c = s_rx_buf[1] & 0x01U;
    if (s_bar != (s ^ 1U) || c != 1U) {
        Lidar_BadPkt++;
        ShiftLeft(1);
        return 1;
    }

    uint16_t ang_q6 = (uint16_t)(s_rx_buf[1] >> 1) | ((uint16_t)s_rx_buf[2] << 7);
    uint16_t dist_q2 = Math_ReadU16LE(&s_rx_buf[3]);
    float ang = (float)ang_q6 / 64.0f;
    float dist = (float)dist_q2 / 4.0f;
    Lidar_GoodPkt++;

    if (s != 0 || (s_has_std_angle && ang + 180.0f < s_last_std_angle)) {
        if (s_rev_pts > 0 || !s_warmup_done) {
            FinishOneRev();
            if (Lidar_CurState == LIDAR_DONE) {
                ShiftLeft(5);
                return 2;
            }
        }
    }

    VotePoint(ang, dist);
    s_last_std_angle = ang;
    s_has_std_angle = true;
    ShiftLeft(5);
    return 1;
}
