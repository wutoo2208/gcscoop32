#include "rplidar_s2_grid.h"

#include <math.h>
#include <string.h>

#define S2_DESC_LEN             7U
#define S2_STD_PKT_LEN          5U
#define S2_DENSE_PKT_LEN        84U
#define S2_DENSE_CABIN_COUNT    40U

#define S2_DESC_SYNC1           0xA5U
#define S2_DESC_SYNC2           0x5AU
#define S2_DTYPE_SCAN_STD       0x81U
#define S2_DTYPE_SCAN_DENSE     0x85U

static float s2_wrap_360(float deg)
{
    while (deg >= 360.0f) {
        deg -= 360.0f;
    }
    while (deg < 0.0f) {
        deg += 360.0f;
    }
    return deg;
}

static uint8_t s2_self_grid_id(uint8_t start_zone)
{
    return (start_zone == NAV_START_ZONE_2) ? 0U : 4U;
}

static uint8_t s2_point_in_station_keepout(float x_mm, float y_mm, const rplidar_s2_config_t *cfg)
{
    /* 原料区转盘伸入：X=[1000,1400], Y=[0,120]；加工/暂存白色平台条带 */
    if (y_mm < 130.0f && x_mm > 920.0f && x_mm < 1480.0f) {
        return 1U;
    }
    if (y_mm > (NAV_FIELD_SIZE_MM - 170.0f) && x_mm > 890.0f && x_mm < 1510.0f) {
        return 1U;
    }
    if (x_mm > (NAV_FIELD_SIZE_MM - 170.0f) && y_mm > 890.0f && y_mm < 1510.0f) {
        return 1U;
    }
    /* 车体自身矩形周边 190mm（含机械臂）屏蔽 */
    if (fabsf(x_mm - cfg->robot_x_mm) < 190.0f &&
        fabsf(y_mm - cfg->robot_y_mm) < 190.0f) {
        return 1U;
    }
    return 0U;
}

static void s2_project_and_vote(rplidar_s2_grid_t *ctx, float angle_deg, float dist_mm)
{
    float robot_rad;
    float rx_w;
    float ry_w;
    float ray_deg;
    float ray_rad;
    float wx;
    float wy;
    int32_t grid_id;

    ctx->total_points++;
    if (dist_mm < ctx->cfg.min_dist_mm || dist_mm > ctx->cfg.max_dist_mm) {
        return;
    }

    robot_rad = ctx->cfg.robot_yaw_deg * (NAV_PI_F / 180.0f);
    rx_w = ctx->cfg.robot_x_mm -
           ctx->cfg.mount_offset_x_mm * sinf(robot_rad) -
           ctx->cfg.mount_offset_y_mm * cosf(robot_rad);
    ry_w = ctx->cfg.robot_y_mm +
           ctx->cfg.mount_offset_x_mm * cosf(robot_rad) -
           ctx->cfg.mount_offset_y_mm * sinf(robot_rad);

    ray_deg = ctx->cfg.robot_yaw_deg +
              ctx->cfg.mount_yaw_offset_deg +
              ctx->cfg.angle_sign * angle_deg;
    ray_rad = ray_deg * (NAV_PI_F / 180.0f);

    wx = rx_w - dist_mm * sinf(ray_rad);
    wy = ry_w + dist_mm * cosf(ray_rad);

    if (wx < ctx->cfg.wall_margin_mm ||
        wx > (NAV_FIELD_SIZE_MM - ctx->cfg.wall_margin_mm) ||
        wy < ctx->cfg.wall_margin_mm ||
        wy > (NAV_FIELD_SIZE_MM - ctx->cfg.wall_margin_mm)) {
        return;
    }

    if (s2_point_in_station_keepout(wx, wy, &ctx->cfg) != 0U) {
        return;
    }

    grid_id = nav_path_xy_to_grid_id(wx, wy, ctx->cfg.cell_margin_mm);
    if (grid_id < 0 || grid_id >= NAV_GRID_COUNT) {
        return;
    }

    if (ctx->cfg.exclude_self_grid != 0U &&
        (uint8_t)grid_id == s2_self_grid_id(ctx->cfg.start_zone)) {
        return;
    }

    ctx->valid_field_points++;
    if (ctx->warmup_done != 0U && ctx->cur_rev_hits[grid_id] < 65535U) {
        ctx->cur_rev_hits[grid_id]++;
    }
    ctx->cur_rev_points++;
}

static void s2_commit_revolution(rplidar_s2_grid_t *ctx)
{
    uint32_t g;

    if (ctx->warmup_done == 0U) {
        ctx->warmup_done = 1U;
        memset(ctx->cur_rev_hits, 0, sizeof(ctx->cur_rev_hits));
        ctx->cur_rev_points = 0U;
        return;
    }

    for (g = 0U; g < NAV_GRID_COUNT; ++g) {
        if (ctx->cur_rev_hits[g] >= ctx->cfg.min_points_per_rev) {
            ctx->rev_votes[g]++;
        }
        ctx->cur_rev_hits[g] = 0U;
    }
    ctx->cur_rev_points = 0U;
    ctx->rev_count++;

    if (ctx->rev_count >= ctx->cfg.target_revs) {
        int32_t count = 0;
        for (g = 0U; g < NAV_GRID_COUNT; ++g) {
            if (ctx->rev_votes[g] >= ctx->cfg.min_vote_revs) {
                ctx->locked_grid_ids[count++] = (int32_t)g;
            }
        }
        ctx->locked_grid_count = count;
        ctx->status = RPLIDAR_GRID_DONE;
    }
}

static void s2_shift_rx_left(rplidar_s2_grid_t *ctx, uint16_t count)
{
    if (count == 0U || count >= ctx->rx_len) {
        ctx->rx_len = 0U;
        return;
    }
    memmove(ctx->rx_buf, &ctx->rx_buf[count], (size_t)(ctx->rx_len - count));
    ctx->rx_len = (uint16_t)(ctx->rx_len - count);
}

static uint8_t s2_verify_dense_packet(const uint8_t pkt[S2_DENSE_PKT_LEN])
{
    uint8_t sync1 = (uint8_t)(pkt[0] >> 4);
    uint8_t sync2 = (uint8_t)(pkt[1] >> 4);
    uint8_t expected_chk;
    uint8_t calc_chk = 0U;
    uint16_t i;

    if (sync1 != 0x0AU || sync2 != 0x05U) {
        return 0U;
    }
    expected_chk = (uint8_t)((pkt[0] & 0x0FU) | ((pkt[1] & 0x0FU) << 4));
    for (i = 2U; i < S2_DENSE_PKT_LEN; ++i) {
        calc_chk ^= pkt[i];
    }
    return (calc_chk == expected_chk) ? 1U : 0U;
}

static void s2_process_dense_packet(rplidar_s2_grid_t *ctx,
                                    const uint8_t pkt[S2_DENSE_PKT_LEN])
{
    uint8_t s_flag = (uint8_t)((pkt[3] & 0x80U) != 0U);
    uint16_t angle_q6 = (uint16_t)pkt[2] | ((uint16_t)(pkt[3] & 0x7FU) << 8);
    float cur_omega = (float)angle_q6 / 64.0f;

    ctx->good_packets++;

    if (ctx->has_prev_dense != 0U && s_flag == 0U) {
        float angle_diff = cur_omega - ctx->prev_omega_deg;
        if (angle_diff < 0.0f) {
            angle_diff += 360.0f;
        }
        /* 若单包跨角异常巨大（例如超过90度，可能是转速突变或丢多包），跳过本包插值 */
        if (angle_diff <= 90.0f) {
            uint16_t k;
            float prev_pt_angle = ctx->prev_omega_deg;
            for (k = 0U; k < S2_DENSE_CABIN_COUNT; ++k) {
                uint16_t raw_dist = (uint16_t)ctx->prev_dense_pkt[4U + 2U * k] |
                                    ((uint16_t)ctx->prev_dense_pkt[5U + 2U * k] << 8);
                float pt_angle = s2_wrap_360(
                    ctx->prev_omega_deg + (angle_diff * (float)k) / (float)S2_DENSE_CABIN_COUNT);
                if (k > 0U && pt_angle < prev_pt_angle) {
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
    ctx->has_prev_dense = 1U;
}

static uint8_t s2_verify_std_packet(const uint8_t pkt[S2_STD_PKT_LEN])
{
    uint8_t s = (uint8_t)(pkt[0] & 0x01U);
    uint8_t s_bar = (uint8_t)((pkt[0] >> 1) & 0x01U);
    uint8_t c = (uint8_t)(pkt[1] & 0x01U);
    return (s_bar == (uint8_t)(s ^ 1U) && c == 1U) ? 1U : 0U;
}

static void s2_process_std_packet(rplidar_s2_grid_t *ctx,
                                  const uint8_t pkt[S2_STD_PKT_LEN])
{
    uint8_t s = (uint8_t)(pkt[0] & 0x01U);
    uint16_t angle_q6 = (uint16_t)(pkt[1] >> 1) | ((uint16_t)pkt[2] << 7);
    uint16_t dist_q2 = (uint16_t)pkt[3] | ((uint16_t)pkt[4] << 8);
    float angle_deg = (float)angle_q6 / 64.0f;
    float dist_mm = (float)dist_q2 / 4.0f;

    ctx->good_packets++;

    if (s != 0U || (ctx->has_prev_std_angle != 0U &&
                    angle_deg + 180.0f < ctx->last_std_angle_deg)) {
        if (ctx->cur_rev_points > 0U || ctx->warmup_done == 0U) {
            s2_commit_revolution(ctx);
            if (ctx->status == RPLIDAR_GRID_DONE) {
                return;
            }
        }
    }

    s2_project_and_vote(ctx, angle_deg, dist_mm);
    ctx->last_std_angle_deg = angle_deg;
    ctx->has_prev_std_angle = 1U;
}

uint16_t rplidar_s2_build_stop_cmd(uint8_t out_buf[2])
{
    if (out_buf == NULL) {
        return 0U;
    }
    out_buf[0] = 0xA5U;
    out_buf[1] = 0x25U;
    return 2U;
}

uint16_t rplidar_s2_build_reset_cmd(uint8_t out_buf[2])
{
    if (out_buf == NULL) {
        return 0U;
    }
    out_buf[0] = 0xA5U;
    out_buf[1] = 0x40U;
    return 2U;
}

uint16_t rplidar_s2_build_scan_std_cmd(uint8_t out_buf[2])
{
    if (out_buf == NULL) {
        return 0U;
    }
    out_buf[0] = 0xA5U;
    out_buf[1] = 0x20U;
    return 2U;
}

uint16_t rplidar_s2_build_scan_dense_cmd(uint8_t out_buf[9])
{
    if (out_buf == NULL) {
        return 0U;
    }
    out_buf[0] = 0xA5U;
    out_buf[1] = 0x82U;
    out_buf[2] = 0x05U;
    out_buf[3] = 0x00U;
    out_buf[4] = 0x00U;
    out_buf[5] = 0x00U;
    out_buf[6] = 0x00U;
    out_buf[7] = 0x00U;
    out_buf[8] = 0x22U;
    return 9U;
}

uint16_t rplidar_s2_build_motor_speed_cmd(uint16_t rpm, uint8_t out_buf[6])
{
    uint8_t chk = 0U;
    uint16_t i;
    if (out_buf == NULL) {
        return 0U;
    }
    out_buf[0] = 0xA5U;
    out_buf[1] = 0xA8U;
    out_buf[2] = 0x02U;
    out_buf[3] = (uint8_t)(rpm & 0xFFU);
    out_buf[4] = (uint8_t)((rpm >> 8) & 0xFFU);
    for (i = 0U; i < 5U; ++i) {
        chk ^= out_buf[i];
    }
    out_buf[5] = chk;
    return 6U;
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
    cfg->exclude_self_grid = 1U;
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
    if (ctx->cfg.target_revs == 0U) {
        ctx->cfg.target_revs = 1U;
    }
    if (ctx->cfg.min_vote_revs == 0U) {
        ctx->cfg.min_vote_revs = 1U;
    }
    if (ctx->cfg.min_points_per_rev == 0U) {
        ctx->cfg.min_points_per_rev = 1U;
    }
    ctx->start_ms = now_ms;
    ctx->status = RPLIDAR_GRID_WAIT_DESC;
}

void rplidar_s2_grid_feed_bytes(rplidar_s2_grid_t *ctx,
                                const uint8_t *data,
                                uint16_t length,
                                uint32_t now_ms)
{
    uint16_t idx;
    (void)now_ms;

    if (ctx == NULL || data == NULL || length == 0U) {
        return;
    }
    if (ctx->status == RPLIDAR_GRID_DONE ||
        ctx->status == RPLIDAR_GRID_TIMEOUT ||
        ctx->status == RPLIDAR_GRID_ERROR ||
        ctx->status == RPLIDAR_GRID_IDLE) {
        return;
    }

    for (idx = 0U; idx < length; ++idx) {
        uint8_t b = data[idx];

        if (ctx->rx_len < (uint16_t)sizeof(ctx->rx_buf)) {
            ctx->rx_buf[ctx->rx_len++] = b;
        } else {
            ctx->bad_packets++;
            s2_shift_rx_left(ctx, 1U);
            ctx->rx_buf[ctx->rx_len++] = b;
        }

        while (ctx->rx_len > 0U) {
            if (ctx->status == RPLIDAR_GRID_WAIT_DESC) {
                if (ctx->rx_buf[0] != S2_DESC_SYNC1) {
                    s2_shift_rx_left(ctx, 1U);
                    continue;
                }
                if (ctx->rx_len >= 2U && ctx->rx_buf[1] != S2_DESC_SYNC2) {
                    s2_shift_rx_left(ctx, 1U);
                    continue;
                }
                if (ctx->rx_len < S2_DESC_LEN) {
                    break;
                }
                {
                    uint32_t desc_len = (uint32_t)ctx->rx_buf[2] |
                                        ((uint32_t)ctx->rx_buf[3] << 8) |
                                        ((uint32_t)ctx->rx_buf[4] << 16) |
                                        ((uint32_t)(ctx->rx_buf[5] & 0x3FU) << 24);
                    uint8_t dtype = ctx->rx_buf[6];
                    if (dtype == S2_DTYPE_SCAN_DENSE && desc_len == S2_DENSE_PKT_LEN) {
                        ctx->status = RPLIDAR_GRID_STREAM_DENSE;
                        s2_shift_rx_left(ctx, S2_DESC_LEN);
                        continue;
                    }
                    if (dtype == S2_DTYPE_SCAN_STD && desc_len == S2_STD_PKT_LEN) {
                        ctx->status = RPLIDAR_GRID_STREAM_STD;
                        s2_shift_rx_left(ctx, S2_DESC_LEN);
                        continue;
                    }
                    /* 非预期描述头，滑过1字节继续同步 */
                    ctx->bad_packets++;
                    s2_shift_rx_left(ctx, 1U);
                    continue;
                }
            } else if (ctx->status == RPLIDAR_GRID_STREAM_DENSE) {
                if ((ctx->rx_buf[0] >> 4) != 0x0AU) {
                    ctx->bad_packets++;
                    s2_shift_rx_left(ctx, 1U);
                    continue;
                }
                if (ctx->rx_len >= 2U && (ctx->rx_buf[1] >> 4) != 0x05U) {
                    ctx->bad_packets++;
                    s2_shift_rx_left(ctx, 1U);
                    continue;
                }
                if (ctx->rx_len < S2_DENSE_PKT_LEN) {
                    break;
                }
                if (s2_verify_dense_packet(ctx->rx_buf) != 0U) {
                    s2_process_dense_packet(ctx, ctx->rx_buf);
                    s2_shift_rx_left(ctx, S2_DENSE_PKT_LEN);
                    if (ctx->status == RPLIDAR_GRID_DONE) {
                        return;
                    }
                } else {
                    ctx->bad_packets++;
                    s2_shift_rx_left(ctx, 1U);
                }
            } else if (ctx->status == RPLIDAR_GRID_STREAM_STD) {
                if (ctx->rx_len < S2_STD_PKT_LEN) {
                    break;
                }
                if (s2_verify_std_packet(ctx->rx_buf) != 0U) {
                    s2_process_std_packet(ctx, ctx->rx_buf);
                    s2_shift_rx_left(ctx, S2_STD_PKT_LEN);
                    if (ctx->status == RPLIDAR_GRID_DONE) {
                        return;
                    }
                } else {
                    ctx->bad_packets++;
                    s2_shift_rx_left(ctx, 1U);
                }
            } else {
                break;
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

uint8_t rplidar_s2_grid_is_done(const rplidar_s2_grid_t *ctx)
{
    return (ctx != NULL && ctx->status == RPLIDAR_GRID_DONE) ? 1U : 0U;
}

uint8_t rplidar_s2_grid_has_error(const rplidar_s2_grid_t *ctx)
{
    return (ctx != NULL &&
            (ctx->status == RPLIDAR_GRID_TIMEOUT ||
             ctx->status == RPLIDAR_GRID_ERROR)) ? 1U : 0U;
}

int32_t rplidar_s2_grid_get_result(const rplidar_s2_grid_t *ctx,
                                   int32_t *out_grid_ids,
                                   int32_t max_count)
{
    int32_t count;
    int32_t i;
    if (ctx == NULL || ctx->status != RPLIDAR_GRID_DONE) {
        return -1;
    }
    count = ctx->locked_grid_count;
    if (out_grid_ids != NULL && max_count > 0) {
        int32_t copy_n = (count < max_count) ? count : max_count;
        for (i = 0; i < copy_n; ++i) {
            out_grid_ids[i] = ctx->locked_grid_ids[i];
        }
    }
    return count;
}
