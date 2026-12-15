#include "rplidar_s2_grid.h"

#include <math.h>
#include <string.h>

/*
 * ============================================================================
 * 思岚 RPLIDAR S2 二进制协议帧结构（依据 SLAMTEC《通信协议.pdf》）
 * ============================================================================
 * 1) 7 字节应答描述符（WAIT_DESC 阶段等待）：
 *    +------+------+--------+--------+--------+-------------+----------+
 *    | B0   | B1   | B2     | B3     | B4     | B5          | B6       |
 *    | 0xA5 | 0x5A | Len[7:0] | [15:8] | [23:16] | Mode2|[29:24] | DataType |
 *    +------+------+--------+--------+--------+-------------+----------+
 *      DenseBoost 模式下：Len = 84, DataType = 0x85
 *      标准扫描模式下：  Len =  5, DataType = 0x81
 *
 * 2) 84 字节 DenseBoost 数据包（DataType = 0x85）：
 *    +------------------+------------------+--------------------+--------------------+
 *    | B0: 0xA | ChkLo4 | B1: 0x5 | ChkHi4 | B2: StartAngleLo   | B3: S(bit7)|AngHi7 |
 *    +------------------+------------------+--------------------+--------------------+
 *    | B4..B83: 连续 40 组 uint16_t 小端距离（单位：mm，每次 2 字节）                  |
 *    +-------------------------------------------------------------------------------+
 *
 * 3) 5 字节标准扫描数据包（DataType = 0x81）：
 *    +---------------------+------------------------+--------+---------------+---------------+
 *    | B0: Qual6|!S(b1)|S  | B1: AngleLo7 | C(bit0) | B2:Hi8 | B3: DistLo8   | B4: DistHi8   |
 *    +---------------------+------------------------+--------+---------------+---------------+
 * ============================================================================
 */

/* -------------------- 协议常量、位掩码与偏移定义（只写此处） -------------------- */
#define S2_DESC_LEN                 7
#define S2_STD_PKT_LEN              5
#define S2_DENSE_PKT_LEN            84
#define S2_DENSE_CABIN_COUNT        40
#define S2_DENSE_CABIN_BYTES        2
#define S2_MAX_RPM_SCAN_STEP_DEG    90.0f
#define S2_ANGLE_WRAP_HALF_DEG      180.0f
#define S2_ANGLE_Q6_SCALE           64.0f
#define S2_DIST_Q2_SCALE            4.0f
#define S2_HITS_MAX_SAT             65535U

#define S2_SYNC_BYTE1               0xA5U
#define S2_DESC_SYNC_BYTE2          0x5AU
#define S2_CMD_STOP                 0x25U
#define S2_CMD_RESET                0x40U
#define S2_CMD_SCAN_STD             0x20U
#define S2_CMD_EXPRESS_SCAN         0x82U
#define S2_CMD_MOTOR_SPEED          0xA8U

#define S2_EXPRESS_CMD_LEN          9
#define S2_EXPRESS_PAYLOAD_LEN      0x05U
#define S2_EXPRESS_CMD_CHECKSUM     0x22U
#define S2_MOTOR_CMD_LEN            6
#define S2_MOTOR_PAYLOAD_LEN        0x02U

#define S2_DTYPE_SCAN_STD           0x81U
#define S2_DTYPE_SCAN_DENSE         0x85U

#define S2_DENSE_HDR_NIBBLE1        0x0AU
#define S2_DENSE_HDR_NIBBLE2        0x05U
#define S2_NIBBLE_LOW_MASK          0x0FU
#define S2_NIBBLE_HIGH_SHIFT        4U
#define S2_BYTE_MASK                0xFFU
#define S2_DESC_LEN_MSB_MASK        0x3FU
#define S2_DENSE_START_BIT_MASK     0x80U
#define S2_DENSE_ANGLE_HI_MASK      0x7FU
#define S2_STD_BIT0_MASK            0x01U

/* 工位机械结构盲区屏蔽参数（避免把转盘/台阶平台误当场中障碍柱，单位 mm） */
#define S2_KEEPOUT_RAW_Y_MAX_MM         130.0f
#define S2_KEEPOUT_RAW_X_MIN_MM         920.0f
#define S2_KEEPOUT_RAW_X_MAX_MM         1480.0f
#define S2_KEEPOUT_STRIP_DEPTH_MM       170.0f
#define S2_KEEPOUT_STRIP_MIN_MM         890.0f
#define S2_KEEPOUT_STRIP_MAX_MM         1510.0f
#define S2_KEEPOUT_SELF_HALF_BOX_MM     190.0f

enum {
    S2_DESC_OFF_SYNC1 = 0,
    S2_DESC_OFF_SYNC2 = 1,
    S2_DESC_OFF_LEN0  = 2,
    S2_DESC_OFF_LEN1  = 3,
    S2_DESC_OFF_LEN2  = 4,
    S2_DESC_OFF_LEN3  = 5,
    S2_DESC_OFF_DTYPE = 6
};

enum {
    S2_DENSE_OFF_SYNC_CHK1 = 0,
    S2_DENSE_OFF_SYNC_CHK2 = 1,
    S2_DENSE_OFF_ANGLE_LO  = 2,
    S2_DENSE_OFF_ANGLE_HI  = 3,
    S2_DENSE_OFF_CABINS    = 4
};

enum {
    S2_STD_OFF_FLAGS    = 0,
    S2_STD_OFF_ANGLE_LO = 1,
    S2_STD_OFF_ANGLE_HI = 2,
    S2_STD_OFF_DIST_LO  = 3,
    S2_STD_OFF_DIST_HI  = 4
};

typedef enum {
    S2_PARSE_CONSUMED = 0,
    S2_PARSE_NEED_MORE,
    S2_PARSE_FINISHED
} s2_parse_step_t;

static const uint8_t k_s2_dense_scan_cmd[S2_EXPRESS_CMD_LEN] = {
    S2_SYNC_BYTE1, S2_CMD_EXPRESS_SCAN, S2_EXPRESS_PAYLOAD_LEN,
    0, 0, 0, 0, 0, S2_EXPRESS_CMD_CHECKSUM
};

/* -------------------- 内部几何投影与多圈投票 -------------------- */

static uint8_t s2_self_grid_id(uint8_t start_zone)
{
    /* 1 号区(右上角)落于栅格 4；2 号区(右下角)落于栅格 0 */
    return (start_zone == NAV_START_ZONE_2) ? 0 : 4;
}

static bool s2_point_in_station_keepout(float x_mm, float y_mm, const rplidar_s2_config_t *cfg)
{
    /* 原料区转盘伸入边缘条带 */
    if (y_mm < S2_KEEPOUT_RAW_Y_MAX_MM &&
        x_mm > S2_KEEPOUT_RAW_X_MIN_MM && x_mm < S2_KEEPOUT_RAW_X_MAX_MM) {
        return true;
    }
    /* 粗加工区边缘平台 */
    if (y_mm > (NAV_FIELD_SIZE_MM - S2_KEEPOUT_STRIP_DEPTH_MM) &&
        x_mm > S2_KEEPOUT_STRIP_MIN_MM && x_mm < S2_KEEPOUT_STRIP_MAX_MM) {
        return true;
    }
    /* 暂存区边缘平台 */
    if (x_mm > (NAV_FIELD_SIZE_MM - S2_KEEPOUT_STRIP_DEPTH_MM) &&
        y_mm > S2_KEEPOUT_STRIP_MIN_MM && y_mm < S2_KEEPOUT_STRIP_MAX_MM) {
        return true;
    }
    /* 车体自身矩形周边（含机械臂）近场屏蔽 */
    if (fabsf(x_mm - cfg->robot_x_mm) < S2_KEEPOUT_SELF_HALF_BOX_MM &&
        fabsf(y_mm - cfg->robot_y_mm) < S2_KEEPOUT_SELF_HALF_BOX_MM) {
        return true;
    }
    return false;
}

static void s2_project_and_vote(rplidar_s2_grid_t *ctx, float angle_deg, float dist_mm)
{
    ctx->total_points++;
    if (dist_mm < ctx->cfg.min_dist_mm || dist_mm > ctx->cfg.max_dist_mm) {
        return;
    }

    float mount_dx = 0.0f;
    float mount_dy = 0.0f;
    nav_body_to_world_delta(ctx->cfg.robot_yaw_deg,
                            ctx->cfg.mount_offset_x_mm,
                            ctx->cfg.mount_offset_y_mm,
                            &mount_dx,
                            &mount_dy);
    float rx_w = ctx->cfg.robot_x_mm + mount_dx;
    float ry_w = ctx->cfg.robot_y_mm + mount_dy;

    float ray_deg = ctx->cfg.robot_yaw_deg +
                    ctx->cfg.mount_yaw_offset_deg +
                    ctx->cfg.angle_sign * angle_deg;
    float ray_dx = 0.0f;
    float ray_dy = 0.0f;
    nav_body_to_world_delta(ray_deg, dist_mm, 0.0f, &ray_dx, &ray_dy);

    float wx = rx_w + ray_dx;
    float wy = ry_w + ray_dy;

    if (wx < ctx->cfg.wall_margin_mm || wx > (NAV_FIELD_SIZE_MM - ctx->cfg.wall_margin_mm) ||
        wy < ctx->cfg.wall_margin_mm || wy > (NAV_FIELD_SIZE_MM - ctx->cfg.wall_margin_mm)) {
        return;
    }
    if (s2_point_in_station_keepout(wx, wy, &ctx->cfg)) {
        return;
    }

    int32_t grid_id = nav_path_xy_to_grid_id(wx, wy, ctx->cfg.cell_margin_mm);
    if (grid_id < 0 || grid_id >= NAV_GRID_COUNT) {
        return;
    }
    if (ctx->cfg.exclude_self_grid && (uint8_t)grid_id == s2_self_grid_id(ctx->cfg.start_zone)) {
        return;
    }

    ctx->valid_field_points++;
    if (ctx->warmup_done && ctx->cur_rev_hits[grid_id] < S2_HITS_MAX_SAT) {
        ctx->cur_rev_hits[grid_id]++;
    }
    ctx->cur_rev_points++;
}

static void s2_commit_revolution(rplidar_s2_grid_t *ctx)
{
    if (!ctx->warmup_done) {
        ctx->warmup_done = true;
        memset(ctx->cur_rev_hits, 0, sizeof(ctx->cur_rev_hits));
        ctx->cur_rev_points = 0;
        return;
    }

    for (uint32_t g = 0; g < NAV_GRID_COUNT; ++g) {
        if (ctx->cur_rev_hits[g] >= ctx->cfg.min_points_per_rev) {
            ctx->rev_votes[g]++;
        }
        ctx->cur_rev_hits[g] = 0;
    }
    ctx->cur_rev_points = 0;
    ctx->rev_count++;

    if (ctx->rev_count >= ctx->cfg.target_revs) {
        int32_t locked = 0;
        for (uint32_t g = 0; g < NAV_GRID_COUNT; ++g) {
            if (ctx->rev_votes[g] >= ctx->cfg.min_vote_revs) {
                ctx->locked_grid_ids[locked++] = (int32_t)g;
            }
        }
        ctx->locked_grid_count = locked;
        ctx->status = RPLIDAR_GRID_DONE;
    }
}

/* -------------------- 数据包校验与分协议解析 -------------------- */

static void s2_shift_rx_left(rplidar_s2_grid_t *ctx, uint16_t count)
{
    if (count == 0 || count >= ctx->rx_len) {
        ctx->rx_len = 0;
        return;
    }
    memmove(ctx->rx_buf, &ctx->rx_buf[count], (size_t)(ctx->rx_len - count));
    ctx->rx_len = (uint16_t)(ctx->rx_len - count);
}

static bool s2_verify_dense_packet(const uint8_t pkt[S2_DENSE_PKT_LEN])
{
    uint8_t sync1 = (uint8_t)(pkt[S2_DENSE_OFF_SYNC_CHK1] >> S2_NIBBLE_HIGH_SHIFT);
    uint8_t sync2 = (uint8_t)(pkt[S2_DENSE_OFF_SYNC_CHK2] >> S2_NIBBLE_HIGH_SHIFT);
    if (sync1 != S2_DENSE_HDR_NIBBLE1 || sync2 != S2_DENSE_HDR_NIBBLE2) {
        return false;
    }

    uint8_t expected_chk = (uint8_t)(
        (pkt[S2_DENSE_OFF_SYNC_CHK1] & S2_NIBBLE_LOW_MASK) |
        ((pkt[S2_DENSE_OFF_SYNC_CHK2] & S2_NIBBLE_LOW_MASK) << S2_NIBBLE_HIGH_SHIFT));
    uint8_t calc_chk = 0;
    for (uint16_t i = S2_DENSE_OFF_ANGLE_LO; i < S2_DENSE_PKT_LEN; ++i) {
        calc_chk ^= pkt[i];
    }
    return calc_chk == expected_chk;
}

static void s2_process_dense_packet(rplidar_s2_grid_t *ctx,
                                    const uint8_t pkt[S2_DENSE_PKT_LEN])
{
    bool is_new_scan = (pkt[S2_DENSE_OFF_ANGLE_HI] & S2_DENSE_START_BIT_MASK) != 0U;
    uint16_t angle_q6 = (uint16_t)pkt[S2_DENSE_OFF_ANGLE_LO] |
                        ((uint16_t)(pkt[S2_DENSE_OFF_ANGLE_HI] & S2_DENSE_ANGLE_HI_MASK) << 8);
    float cur_omega = (float)angle_q6 / S2_ANGLE_Q6_SCALE;

    ctx->good_packets++;

    if (ctx->has_prev_dense && !is_new_scan) {
        float angle_diff = nav_wrap_deg_360(cur_omega - ctx->prev_omega_deg);
        /* 若相邻两包跨角异常巨大（如丢包或电机波动），跳过插值 */
        if (angle_diff <= S2_MAX_RPM_SCAN_STEP_DEG) {
            float prev_pt_angle = ctx->prev_omega_deg;
            for (uint16_t k = 0; k < S2_DENSE_CABIN_COUNT; ++k) {
                uint16_t off = (uint16_t)(S2_DENSE_OFF_CABINS + k * S2_DENSE_CABIN_BYTES);
                uint16_t raw_dist = nav_read_u16_le(&ctx->prev_dense_pkt[off]);
                float pt_angle = nav_wrap_deg_360(
                    ctx->prev_omega_deg + (angle_diff * (float)k) / (float)S2_DENSE_CABIN_COUNT);
                if (k > 0 && pt_angle < prev_pt_angle) {
                    s2_commit_revolution(ctx);
                    if (ctx->status == RPLIDAR_GRID_DONE) {
                        return;
                    }
                }
                s2_project_and_vote(ctx, pt_angle, (float)raw_dist);
                prev_pt_angle = pt_angle;
            }
            if (cur_omega < prev_pt_angle) {
                s2_commit_revolution(ctx);
                if (ctx->status == RPLIDAR_GRID_DONE) {
                    return;
                }
            }
        }
    }

    memcpy(ctx->prev_dense_pkt, pkt, S2_DENSE_PKT_LEN);
    ctx->prev_omega_deg = cur_omega;
    ctx->has_prev_dense = true;
}

static bool s2_verify_std_packet(const uint8_t pkt[S2_STD_PKT_LEN])
{
    uint8_t s = (uint8_t)(pkt[S2_STD_OFF_FLAGS] & S2_STD_BIT0_MASK);
    uint8_t s_bar = (uint8_t)((pkt[S2_STD_OFF_FLAGS] >> 1) & S2_STD_BIT0_MASK);
    uint8_t c = (uint8_t)(pkt[S2_STD_OFF_ANGLE_LO] & S2_STD_BIT0_MASK);
    return (s_bar == (uint8_t)(s ^ S2_STD_BIT0_MASK)) && (c == S2_STD_BIT0_MASK);
}

static void s2_process_std_packet(rplidar_s2_grid_t *ctx,
                                  const uint8_t pkt[S2_STD_PKT_LEN])
{
    uint8_t s = (uint8_t)(pkt[S2_STD_OFF_FLAGS] & S2_STD_BIT0_MASK);
    uint16_t angle_q6 = (uint16_t)(pkt[S2_STD_OFF_ANGLE_LO] >> 1) |
                        ((uint16_t)pkt[S2_STD_OFF_ANGLE_HI] << 7);
    uint16_t dist_q2 = nav_read_u16_le(&pkt[S2_STD_OFF_DIST_LO]);
    float angle_deg = (float)angle_q6 / S2_ANGLE_Q6_SCALE;
    float dist_mm = (float)dist_q2 / S2_DIST_Q2_SCALE;

    ctx->good_packets++;

    if (s != 0 || (ctx->has_prev_std_angle &&
                   angle_deg + S2_ANGLE_WRAP_HALF_DEG < ctx->last_std_angle_deg)) {
        if (ctx->cur_rev_points > 0 || !ctx->warmup_done) {
            s2_commit_revolution(ctx);
            if (ctx->status == RPLIDAR_GRID_DONE) {
                return;
            }
        }
    }

    s2_project_and_vote(ctx, angle_deg, dist_mm);
    ctx->last_std_angle_deg = angle_deg;
    ctx->has_prev_std_angle = true;
}

static s2_parse_step_t s2_try_parse_descriptor(rplidar_s2_grid_t *ctx)
{
    if (ctx->rx_buf[S2_DESC_OFF_SYNC1] != S2_SYNC_BYTE1) {
        s2_shift_rx_left(ctx, 1);
        return S2_PARSE_CONSUMED;
    }
    if (ctx->rx_len >= 2 && ctx->rx_buf[S2_DESC_OFF_SYNC2] != S2_DESC_SYNC_BYTE2) {
        s2_shift_rx_left(ctx, 1);
        return S2_PARSE_CONSUMED;
    }
    if (ctx->rx_len < S2_DESC_LEN) {
        return S2_PARSE_NEED_MORE;
    }

    uint32_t desc_len = (uint32_t)ctx->rx_buf[S2_DESC_OFF_LEN0] |
                        ((uint32_t)ctx->rx_buf[S2_DESC_OFF_LEN1] << 8) |
                        ((uint32_t)ctx->rx_buf[S2_DESC_OFF_LEN2] << 16) |
                        ((uint32_t)(ctx->rx_buf[S2_DESC_OFF_LEN3] & S2_DESC_LEN_MSB_MASK) << 24);
    uint8_t dtype = ctx->rx_buf[S2_DESC_OFF_DTYPE];

    if (dtype == S2_DTYPE_SCAN_DENSE && desc_len == S2_DENSE_PKT_LEN) {
        ctx->status = RPLIDAR_GRID_STREAM_DENSE;
        s2_shift_rx_left(ctx, S2_DESC_LEN);
        return S2_PARSE_CONSUMED;
    }
    if (dtype == S2_DTYPE_SCAN_STD && desc_len == S2_STD_PKT_LEN) {
        ctx->status = RPLIDAR_GRID_STREAM_STD;
        s2_shift_rx_left(ctx, S2_DESC_LEN);
        return S2_PARSE_CONSUMED;
    }

    ctx->bad_packets++;
    s2_shift_rx_left(ctx, 1);
    return S2_PARSE_CONSUMED;
}

static s2_parse_step_t s2_try_parse_dense_stream(rplidar_s2_grid_t *ctx)
{
    if ((ctx->rx_buf[S2_DENSE_OFF_SYNC_CHK1] >> S2_NIBBLE_HIGH_SHIFT) != S2_DENSE_HDR_NIBBLE1) {
        ctx->bad_packets++;
        s2_shift_rx_left(ctx, 1);
        return S2_PARSE_CONSUMED;
    }
    if (ctx->rx_len >= 2 &&
        (ctx->rx_buf[S2_DENSE_OFF_SYNC_CHK2] >> S2_NIBBLE_HIGH_SHIFT) != S2_DENSE_HDR_NIBBLE2) {
        ctx->bad_packets++;
        s2_shift_rx_left(ctx, 1);
        return S2_PARSE_CONSUMED;
    }
    if (ctx->rx_len < S2_DENSE_PKT_LEN) {
        return S2_PARSE_NEED_MORE;
    }

    if (s2_verify_dense_packet(ctx->rx_buf)) {
        s2_process_dense_packet(ctx, ctx->rx_buf);
        s2_shift_rx_left(ctx, S2_DENSE_PKT_LEN);
        return (ctx->status == RPLIDAR_GRID_DONE) ? S2_PARSE_FINISHED : S2_PARSE_CONSUMED;
    }

    ctx->bad_packets++;
    s2_shift_rx_left(ctx, 1);
    return S2_PARSE_CONSUMED;
}

static s2_parse_step_t s2_try_parse_std_stream(rplidar_s2_grid_t *ctx)
{
    if (ctx->rx_len < S2_STD_PKT_LEN) {
        return S2_PARSE_NEED_MORE;
    }
    if (s2_verify_std_packet(ctx->rx_buf)) {
        s2_process_std_packet(ctx, ctx->rx_buf);
        s2_shift_rx_left(ctx, S2_STD_PKT_LEN);
        return (ctx->status == RPLIDAR_GRID_DONE) ? S2_PARSE_FINISHED : S2_PARSE_CONSUMED;
    }

    ctx->bad_packets++;
    s2_shift_rx_left(ctx, 1);
    return S2_PARSE_CONSUMED;
}

/* -------------------- 对外命令构造与生命周期接口 -------------------- */

uint16_t rplidar_s2_build_stop_cmd(uint8_t out_buf[2])
{
    if (out_buf == NULL) {
        return 0;
    }
    out_buf[0] = S2_SYNC_BYTE1;
    out_buf[1] = S2_CMD_STOP;
    return 2;
}

uint16_t rplidar_s2_build_reset_cmd(uint8_t out_buf[2])
{
    if (out_buf == NULL) {
        return 0;
    }
    out_buf[0] = S2_SYNC_BYTE1;
    out_buf[1] = S2_CMD_RESET;
    return 2;
}

uint16_t rplidar_s2_build_scan_std_cmd(uint8_t out_buf[2])
{
    if (out_buf == NULL) {
        return 0;
    }
    out_buf[0] = S2_SYNC_BYTE1;
    out_buf[1] = S2_CMD_SCAN_STD;
    return 2;
}

uint16_t rplidar_s2_build_scan_dense_cmd(uint8_t out_buf[S2_EXPRESS_CMD_LEN])
{
    if (out_buf == NULL) {
        return 0;
    }
    memcpy(out_buf, k_s2_dense_scan_cmd, sizeof(k_s2_dense_scan_cmd));
    return S2_EXPRESS_CMD_LEN;
}

uint16_t rplidar_s2_build_motor_speed_cmd(uint16_t rpm, uint8_t out_buf[S2_MOTOR_CMD_LEN])
{
    if (out_buf == NULL) {
        return 0;
    }
    out_buf[0] = S2_SYNC_BYTE1;
    out_buf[1] = S2_CMD_MOTOR_SPEED;
    out_buf[2] = S2_MOTOR_PAYLOAD_LEN;
    nav_write_u16_le(&out_buf[3], rpm);

    uint8_t chk = 0;
    for (uint16_t i = 0; i < S2_MOTOR_CMD_LEN - 1; ++i) {
        chk ^= out_buf[i];
    }
    out_buf[S2_MOTOR_CMD_LEN - 1] = chk;
    return S2_MOTOR_CMD_LEN;
}

void rplidar_s2_get_default_config(rplidar_s2_config_t *cfg, uint8_t start_zone)
{
    if (cfg == NULL) {
        return;
    }
    memset(cfg, 0, sizeof(*cfg));
    cfg->start_zone = (start_zone == NAV_START_ZONE_2) ? NAV_START_ZONE_2 : NAV_START_ZONE_1;
    if (cfg->start_zone == NAV_START_ZONE_2) {
        cfg->robot_x_mm = NAV_ZONE2_INIT_X_MM;
        cfg->robot_y_mm = NAV_ZONE2_INIT_Y_MM;
    } else {
        cfg->robot_x_mm = NAV_ZONE1_INIT_X_MM;
        cfg->robot_y_mm = NAV_ZONE1_INIT_Y_MM;
    }
    cfg->robot_yaw_deg = (float)NAV_START_YAW_DEG;
    cfg->mount_offset_x_mm = NAV_RADAR_OFFSET_X_MM;
    cfg->mount_offset_y_mm = NAV_RADAR_OFFSET_Y_MM;
    cfg->mount_yaw_offset_deg = NAV_RADAR_YAW_OFFSET_DEG;
    cfg->angle_sign = NAV_RADAR_ANGLE_SIGN;
    cfg->wall_margin_mm = NAV_RADAR_WALL_MARGIN_MM;
    cfg->cell_margin_mm = NAV_RADAR_CELL_MARGIN_MM;
    cfg->min_dist_mm = NAV_RADAR_MIN_DIST_MM;
    cfg->max_dist_mm = NAV_RADAR_MAX_DIST_MM;
    cfg->scan_timeout_ms = NAV_RADAR_SCAN_TIMEOUT_MS;
    cfg->target_revs = NAV_RADAR_TARGET_REVS;
    cfg->min_vote_revs = NAV_RADAR_MIN_VOTE_REVS;
    cfg->min_points_per_rev = NAV_RADAR_MIN_POINTS_PER_REV;
    cfg->exclude_self_grid = true;
}

void rplidar_s2_grid_init(rplidar_s2_grid_t *ctx,
                          const rplidar_s2_config_t *cfg,
                          uint32_t now_ms)
{
    if (ctx == NULL) {
        return;
    }
    memset(ctx, 0, sizeof(*ctx));
    if (cfg != NULL) {
        ctx->cfg = *cfg;
    } else {
        rplidar_s2_get_default_config(&ctx->cfg, NAV_START_ZONE_1);
    }

    if (ctx->cfg.target_revs == 0) {
        ctx->cfg.target_revs = 1;
    }
    if (ctx->cfg.min_vote_revs == 0) {
        ctx->cfg.min_vote_revs = 1;
    }
    if (ctx->cfg.min_points_per_rev == 0) {
        ctx->cfg.min_points_per_rev = 1;
    }

    ctx->start_ms = now_ms;
    ctx->status = RPLIDAR_GRID_WAIT_DESC;
}

void rplidar_s2_grid_feed_bytes(rplidar_s2_grid_t *ctx,
                                const uint8_t *data,
                                uint16_t length,
                                uint32_t now_ms)
{
    (void)now_ms;
    if (ctx == NULL || data == NULL || length == 0) {
        return;
    }
    if (ctx->status == RPLIDAR_GRID_DONE || ctx->status == RPLIDAR_GRID_TIMEOUT ||
        ctx->status == RPLIDAR_GRID_ERROR || ctx->status == RPLIDAR_GRID_IDLE) {
        return;
    }

    for (uint16_t idx = 0; idx < length; ++idx) {
        if (ctx->rx_len >= (uint16_t)sizeof(ctx->rx_buf)) {
            ctx->bad_packets++;
            s2_shift_rx_left(ctx, 1);
        }
        ctx->rx_buf[ctx->rx_len++] = data[idx];

        while (ctx->rx_len > 0) {
            s2_parse_step_t step = S2_PARSE_NEED_MORE;
            if (ctx->status == RPLIDAR_GRID_WAIT_DESC) {
                step = s2_try_parse_descriptor(ctx);
            } else if (ctx->status == RPLIDAR_GRID_STREAM_DENSE) {
                step = s2_try_parse_dense_stream(ctx);
            } else if (ctx->status == RPLIDAR_GRID_STREAM_STD) {
                step = s2_try_parse_std_stream(ctx);
            }
            if (step == S2_PARSE_NEED_MORE) {
                break;
            }
            if (step == S2_PARSE_FINISHED) {
                return;
            }
        }
    }
}

void rplidar_s2_grid_check_timeout(rplidar_s2_grid_t *ctx, uint32_t now_ms)
{
    if (ctx == NULL) {
        return;
    }
    if (ctx->status == RPLIDAR_GRID_WAIT_DESC ||
        ctx->status == RPLIDAR_GRID_STREAM_STD ||
        ctx->status == RPLIDAR_GRID_STREAM_DENSE) {
        if ((uint32_t)(now_ms - ctx->start_ms) >= ctx->cfg.scan_timeout_ms) {
            ctx->status = RPLIDAR_GRID_TIMEOUT;
        }
    }
}

bool rplidar_s2_grid_is_done(const rplidar_s2_grid_t *ctx)
{
    return (ctx != NULL) && (ctx->status == RPLIDAR_GRID_DONE);
}

bool rplidar_s2_grid_has_error(const rplidar_s2_grid_t *ctx)
{
    return (ctx != NULL) &&
           (ctx->status == RPLIDAR_GRID_TIMEOUT || ctx->status == RPLIDAR_GRID_ERROR);
}

int32_t rplidar_s2_grid_get_result(const rplidar_s2_grid_t *ctx,
                                   int32_t *out_grid_ids,
                                   int32_t max_count)
{
    if (ctx == NULL || ctx->status != RPLIDAR_GRID_DONE) {
        return -1;
    }

    int32_t count = ctx->locked_grid_count;
    if (out_grid_ids != NULL && max_count > 0) {
        int32_t copy_n = (count < max_count) ? count : max_count;
        for (int32_t i = 0; i < copy_n; ++i) {
            out_grid_ids[i] = ctx->locked_grid_ids[i];
        }
    }
    return count;
}
