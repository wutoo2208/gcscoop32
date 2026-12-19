#include "Lidar_S2.h"

#include <math.h>
#include <string.h>

#include "Map_Plan.h"

/*
 * ============================================================================
 * 思岚 RPLIDAR S2 串口帧布局（1Mbps 8N1）
 * ============================================================================
 * 1) 7 字节应答头：
 *    [0]0xA5 [1]0x5A [2..5]长度(低30位) [6]类型 (0x85=DenseBoost 84B, 0x81=标准 5B)
 *
 * 2) 84 字节 DenseBoost 数据包 (0x85)：
 *    [0]0xA|chk低4位 [1]0x5|chk高4位 [2]起始角低8位 [3]新圈bit7|起始角高7位
 *    [4..83] 连续 40 个 uint16_t 小端距离 (mm)
 *
 * 3) 5 字节标准扫描包 (0x81)：
 *    [0]质量|!S|S [1]角低7位|校验bit0 [2]角高8位 [3..4]距离 Q2 (除以4得mm)
 * ============================================================================
 */

/* 内部辅助函数声明 */
static void S2_ShiftLeft(Lidar_Dev *dev, uint16_t count);
static void S2_VotePoint(Lidar_Dev *dev, float angle_deg, float dist_mm);
static void S2_FinishOneRev(Lidar_Dev *dev);
static int S2_ParseDesc(Lidar_Dev *dev);
static int S2_ParseDense(Lidar_Dev *dev);
static int S2_ParseStd(Lidar_Dev *dev);

/* ==================== 1. 主要对外接口 ==================== */

void Lidar_GetDefaultCfg(Lidar_Cfg *cfg, uint8_t start_zone)
{
    if (cfg == NULL) {
        return;
    }
    memset(cfg, 0, sizeof(*cfg));
    cfg->start_zone = (start_zone == START_ZONE_2) ? START_ZONE_2 : START_ZONE_1;
    if (cfg->start_zone == START_ZONE_2) {
        cfg->car_x = ZONE2_INIT_X;
        cfg->car_y = ZONE2_INIT_Y;
    } else {
        cfg->car_x = ZONE1_INIT_X;
        cfg->car_y = ZONE1_INIT_Y;
    }
    cfg->car_yaw        = (float)START_YAW_DEG;
    cfg->off_x          = LIDAR_OFFSET_X;
    cfg->off_y          = LIDAR_OFFSET_Y;
    cfg->off_yaw        = LIDAR_OFFSET_YAW;
    cfg->angle_sign     = LIDAR_ANGLE_SIGN;
    cfg->wall_margin    = LIDAR_WALL_MARGIN;
    cfg->cell_margin    = LIDAR_CELL_MARGIN;
    cfg->min_dist       = LIDAR_MIN_DIST;
    cfg->max_dist       = LIDAR_MAX_DIST;
    cfg->timeout_ms     = LIDAR_TIMEOUT_MS;
    cfg->target_revs    = LIDAR_TARGET_REVS;
    cfg->min_vote_revs  = LIDAR_MIN_VOTE_REVS;
    cfg->min_pts_rev    = LIDAR_MIN_PTS_REV;
    cfg->skip_self_grid = true;
}

void Lidar_Init(Lidar_Dev *dev, const Lidar_Cfg *cfg, uint32_t now_ms)
{
    if (dev == NULL) {
        return;
    }
    memset(dev, 0, sizeof(*dev));
    if (cfg != NULL) {
        dev->cfg = *cfg;
    } else {
        Lidar_GetDefaultCfg(&dev->cfg, START_ZONE_1);
    }

    if (dev->cfg.target_revs == 0) {
        dev->cfg.target_revs = 1;
    }
    if (dev->cfg.min_vote_revs == 0) {
        dev->cfg.min_vote_revs = 1;
    }
    if (dev->cfg.min_pts_rev == 0) {
        dev->cfg.min_pts_rev = 1;
    }

    dev->start_ms = now_ms;
    dev->state = LIDAR_WAIT_DESC;
}

void Lidar_FeedBytes(Lidar_Dev *dev, const uint8_t *data, uint16_t len, uint32_t now_ms)
{
    (void)now_ms;
    if (dev == NULL || data == NULL || len == 0) {
        return;
    }
    if (dev->state == LIDAR_IDLE || dev->state == LIDAR_DONE ||
        dev->state == LIDAR_TIMEOUT || dev->state == LIDAR_ERROR) {
        return;
    }

    for (uint16_t i = 0; i < len; i++) {
        if (dev->rx_len >= (uint16_t)sizeof(dev->rx_buf)) {
            dev->bad_pkt++;
            S2_ShiftLeft(dev, 1);
        }
        dev->rx_buf[dev->rx_len++] = data[i];

        /* 返回值：0=字节不够先等，1=已消费继续解，2=扫完结束 */
        while (dev->rx_len > 0) {
            int ret = 0;
            if (dev->state == LIDAR_WAIT_DESC) {
                ret = S2_ParseDesc(dev);
            } else if (dev->state == LIDAR_RUN_DENSE) {
                ret = S2_ParseDense(dev);
            } else if (dev->state == LIDAR_RUN_STD) {
                ret = S2_ParseStd(dev);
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

void Lidar_CheckTimeout(Lidar_Dev *dev, uint32_t now_ms)
{
    if (dev == NULL) {
        return;
    }
    if (dev->state == LIDAR_WAIT_DESC || dev->state == LIDAR_RUN_STD || dev->state == LIDAR_RUN_DENSE) {
        if ((uint32_t)(now_ms - dev->start_ms) >= dev->cfg.timeout_ms) {
            dev->state = LIDAR_TIMEOUT;
        }
    }
}

bool Lidar_IsDone(const Lidar_Dev *dev)
{
    return (dev != NULL) && (dev->state == LIDAR_DONE);
}

bool Lidar_HasError(const Lidar_Dev *dev)
{
    return (dev != NULL) && (dev->state == LIDAR_TIMEOUT || dev->state == LIDAR_ERROR);
}

int32_t Lidar_GetObstacles(const Lidar_Dev *dev, int32_t *out_grids, int32_t max_cnt)
{
    if (dev == NULL || dev->state != LIDAR_DONE) {
        return -1;
    }
    int32_t cnt = dev->obs_cnt;
    if (out_grids != NULL && max_cnt > 0) {
        int32_t copy_n = (cnt < max_cnt) ? cnt : max_cnt;
        for (int32_t i = 0; i < copy_n; i++) {
            out_grids[i] = dev->obs_grids[i];
        }
    }
    return cnt;
}

/* ==================== 2. 指令帧构造函数 ==================== */

uint16_t Lidar_MakeStopCmd(uint8_t out[2])
{
    if (out == NULL) {
        return 0;
    }
    out[0] = 0xA5;
    out[1] = 0x25;      // 停止扫描
    return 2;
}

uint16_t Lidar_MakeResetCmd(uint8_t out[2])
{
    if (out == NULL) {
        return 0;
    }
    out[0] = 0xA5;
    out[1] = 0x40;      // 软复位
    return 2;
}

uint16_t Lidar_MakeStdScanCmd(uint8_t out[2])
{
    if (out == NULL) {
        return 0;
    }
    out[0] = 0xA5;
    out[1] = 0x20;      // 标准 5 字节扫描
    return 2;
}

uint16_t Lidar_MakeDenseScanCmd(uint8_t out[9])
{
    static const uint8_t cmd[9] = {0xA5, 0x82, 0x05, 0, 0, 0, 0, 0, 0x22};
    if (out == NULL) {
        return 0;
    }
    memcpy(out, cmd, sizeof(cmd));
    return 9;
}

uint16_t Lidar_MakeMotorCmd(uint16_t rpm, uint8_t out[6])
{
    if (out == NULL) {
        return 0;
    }
    out[0] = 0xA5;
    out[1] = 0xA8;      // 设电机转速
    out[2] = 0x02;      // 载荷长度 2 字节
    Math_WriteU16LE(&out[3], rpm);
    uint8_t chk = 0;
    for (uint16_t i = 0; i < 5; i++) {
        chk ^= out[i];
    }
    out[5] = chk;
    return 6;
}

/* ==================== 3. 内部几何投影与投票 ==================== */

static void S2_ShiftLeft(Lidar_Dev *dev, uint16_t count)
{
    if (count == 0 || count >= dev->rx_len) {
        dev->rx_len = 0;
        return;
    }
    memmove(dev->rx_buf, &dev->rx_buf[count], (size_t)(dev->rx_len - count));
    dev->rx_len = (uint16_t)(dev->rx_len - count);
}

static void S2_VotePoint(Lidar_Dev *dev, float angle_deg, float dist_mm)
{
    dev->total_pts++;
    if (dist_mm < dev->cfg.min_dist || dist_mm > dev->cfg.max_dist) {
        return;
    }

    /* 1. 计算雷达安装点在世界坐标的位置 */
    float mdx = 0.0f;
    float mdy = 0.0f;
    Math_BodyToWorld(dev->cfg.car_yaw, dev->cfg.off_x, dev->cfg.off_y, &mdx, &mdy);

    /* 2. 计算测距点在场地世界坐标的位置 */
    float ray_yaw = dev->cfg.car_yaw + dev->cfg.off_yaw + dev->cfg.angle_sign * angle_deg;
    float rdx = 0.0f;
    float rdy = 0.0f;
    Math_BodyToWorld(ray_yaw, dist_mm, 0.0f, &rdx, &rdy);

    float wx = dev->cfg.car_x + mdx + rdx;
    float wy = dev->cfg.car_y + mdy + rdy;

    /* 3. 过滤围墙、三个工位台边缘以及车体自身周边 */
    float wm = dev->cfg.wall_margin;
    if (wx < wm || wx > (MAP_SIZE_MM - wm) || wy < wm || wy > (MAP_SIZE_MM - wm)) {
        return;
    }
    if (wy < 130.0f && wx > 920.0f && wx < 1480.0f) {
        return;                                         // 原料区转盘边缘
    }
    if (wy > (MAP_SIZE_MM - 170.0f) && wx > 890.0f && wx < 1510.0f) {
        return;                                         // 粗加工台边缘
    }
    if (wx > (MAP_SIZE_MM - 170.0f) && wy > 890.0f && wy < 1510.0f) {
        return;                                         // 暂存台边缘
    }
    if (fabsf(wx - dev->cfg.car_x) < 190.0f && fabsf(wy - dev->cfg.car_y) < 190.0f) {
        return;                                         // 车体自身近场
    }

    /* 4. 映射成 5x5 蛇形方格编号并累计当前圈落点数 */
    int32_t gid = Map_XYToGrid(wx, wy, dev->cfg.cell_margin);
    if (gid < 0 || gid >= MAP_GRID_NUM) {
        return;
    }
    int32_t self_gid = (dev->cfg.start_zone == START_ZONE_2) ? 0 : 4;
    if (dev->cfg.skip_self_grid && gid == self_gid) {
        return;
    }

    dev->valid_pts++;
    if (dev->warmup_done && dev->rev_hits[gid] < 65535U) {
        dev->rev_hits[gid]++;
    }
    dev->rev_pts++;
}

static void S2_FinishOneRev(Lidar_Dev *dev)
{
    /* 丢弃刚开机那半圈不完整数据 */
    if (!dev->warmup_done) {
        dev->warmup_done = true;
        memset(dev->rev_hits, 0, sizeof(dev->rev_hits));
        dev->rev_pts = 0;
        return;
    }

    /* 本圈某格命中点数达标，该格票数 +1 */
    for (int g = 0; g < MAP_GRID_NUM; g++) {
        if (dev->rev_hits[g] >= dev->cfg.min_pts_rev) {
            dev->grid_votes[g]++;
        }
        dev->rev_hits[g] = 0;
    }
    dev->rev_pts = 0;
    dev->rev_cnt++;

    /* 扫够目标圈数后锁定障碍柱清单 */
    if (dev->rev_cnt >= dev->cfg.target_revs) {
        int32_t locked = 0;
        for (int g = 0; g < MAP_GRID_NUM; g++) {
            if (dev->grid_votes[g] >= dev->cfg.min_vote_revs) {
                dev->obs_grids[locked++] = g;
            }
        }
        dev->obs_cnt = locked;
        dev->state = LIDAR_DONE;
    }
}

/* ==================== 4. 内部协议帧解析 ==================== */

static int S2_ParseDesc(Lidar_Dev *dev)
{
    uint8_t *buf = dev->rx_buf;
    if (buf[0] != 0xA5) {
        S2_ShiftLeft(dev, 1);
        return 1;
    }
    if (dev->rx_len >= 2 && buf[1] != 0x5A) {
        S2_ShiftLeft(dev, 1);
        return 1;
    }
    if (dev->rx_len < 7) {
        return 0;
    }

    uint32_t pkt_len = (uint32_t)buf[2] | ((uint32_t)buf[3] << 8) |
                       ((uint32_t)buf[4] << 16) | ((uint32_t)(buf[5] & 0x3FU) << 24);
    uint8_t dtype = buf[6];

    if (dtype == 0x85 && pkt_len == 84) {
        dev->state = LIDAR_RUN_DENSE;
        S2_ShiftLeft(dev, 7);
        return 1;
    }
    if (dtype == 0x81 && pkt_len == 5) {
        dev->state = LIDAR_RUN_STD;
        S2_ShiftLeft(dev, 7);
        return 1;
    }

    dev->bad_pkt++;
    S2_ShiftLeft(dev, 1);
    return 1;
}

static int S2_ParseDense(Lidar_Dev *dev)
{
    uint8_t *pkt = dev->rx_buf;
    if ((pkt[0] >> 4) != 0x0A) {
        dev->bad_pkt++;
        S2_ShiftLeft(dev, 1);
        return 1;
    }
    if (dev->rx_len >= 2 && (pkt[1] >> 4) != 0x05) {
        dev->bad_pkt++;
        S2_ShiftLeft(dev, 1);
        return 1;
    }
    if (dev->rx_len < 84) {
        return 0;
    }

    /* 校验异或和（低4位在 pkt[0]，高4位在 pkt[1]） */
    uint8_t expect_chk = (uint8_t)((pkt[0] & 0x0FU) | ((pkt[1] & 0x0FU) << 4));
    uint8_t calc_chk = 0;
    for (uint16_t i = 2; i < 84; i++) {
        calc_chk ^= pkt[i];
    }
    if (calc_chk != expect_chk) {
        dev->bad_pkt++;
        S2_ShiftLeft(dev, 1);
        return 1;
    }

    /* 提取本包起始角并插值解算上一包里的 40 个测距点 */
    bool is_new_scan = (pkt[3] & 0x80U) != 0U;
    uint16_t ang_q6 = (uint16_t)pkt[2] | ((uint16_t)(pkt[3] & 0x7FU) << 8);
    float cur_ang = (float)ang_q6 / 64.0f;
    dev->good_pkt++;

    if (dev->has_prev_pkt && !is_new_scan) {
        float diff = Math_Wrap360(cur_ang - dev->prev_angle);
        if (diff <= 90.0f) {                            // 跨角过大说明丢包，跳过插值
            float last_ang = dev->prev_angle;
            for (uint16_t k = 0; k < 40; k++) {
                uint16_t dist = Math_ReadU16LE(&dev->prev_pkt[4 + k * 2]);
                float pt_ang = Math_Wrap360(dev->prev_angle + (diff * (float)k) / 40.0f);
                if (k > 0 && pt_ang < last_ang) {
                    S2_FinishOneRev(dev);
                    if (dev->state == LIDAR_DONE) {
                        S2_ShiftLeft(dev, 84);
                        return 2;
                    }
                }
                S2_VotePoint(dev, pt_ang, (float)dist);
                last_ang = pt_ang;
            }
            if (cur_ang < last_ang) {
                S2_FinishOneRev(dev);
                if (dev->state == LIDAR_DONE) {
                    S2_ShiftLeft(dev, 84);
                    return 2;
                }
            }
        }
    }

    memcpy(dev->prev_pkt, pkt, 84);
    dev->prev_angle = cur_ang;
    dev->has_prev_pkt = true;
    S2_ShiftLeft(dev, 84);
    return 1;
}

static int S2_ParseStd(Lidar_Dev *dev)
{
    uint8_t *pkt = dev->rx_buf;
    if (dev->rx_len < 5) {
        return 0;
    }

    /* 校验标志位：!S 必须等于 S 取反，pkt[1] 最低位 C 必须为 1 */
    uint8_t s = pkt[0] & 0x01U;
    uint8_t s_bar = (pkt[0] >> 1) & 0x01U;
    uint8_t c = pkt[1] & 0x01U;
    if (s_bar != (s ^ 1U) || c != 1U) {
        dev->bad_pkt++;
        S2_ShiftLeft(dev, 1);
        return 1;
    }

    uint16_t ang_q6 = (uint16_t)(pkt[1] >> 1) | ((uint16_t)pkt[2] << 7);
    uint16_t dist_q2 = Math_ReadU16LE(&pkt[3]);
    float ang = (float)ang_q6 / 64.0f;
    float dist = (float)dist_q2 / 4.0f;
    dev->good_pkt++;

    if (s != 0 || (dev->has_std_angle && ang + 180.0f < dev->last_std_angle)) {
        if (dev->rev_pts > 0 || !dev->warmup_done) {
            S2_FinishOneRev(dev);
            if (dev->state == LIDAR_DONE) {
                S2_ShiftLeft(dev, 5);
                return 2;
            }
        }
    }

    S2_VotePoint(dev, ang, dist);
    dev->last_std_angle = ang;
    dev->has_std_angle = true;
    S2_ShiftLeft(dev, 5);
    return 1;
}
