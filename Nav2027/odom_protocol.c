#include "odom_protocol.h"

#include <math.h>
#include <string.h>

/*
 * ============================================================================
 * 里程计双后端协议帧格式说明
 * ============================================================================
 * 1) Odom1_lite V2（默认 921600 8N1）：
 *    +------+------+---------+------+--------+----------------+--------+------+
 *    | B0   | B1   | B2      | B3   | B4     | B5 .. B(4+Len) | CRC16L | Tail |
 *    | 0xAA | 0x55 | Ver=0x02| Type | Len    | Payload        | 2B LE  | 0xA5 |
 *    +------+------+---------+------+--------+----------------+--------+------+
 *    - CRC-16/CCITT-FALSE 覆盖字节范围：B2 .. B(4+Len)（共 3 + Len 字节）。
 *    - 遥测载荷 (Type=0x01, Len=30)：
 *      [0..1] seq(u16) | [2..5] x(i32*0.01mm) | [6..9] y(i32*0.01mm) |
 *      [10..13] yaw(i32*0.001deg) | [14..17] vx(i32*0.001mm/s) | [18..21] vy
 *
 * 2) 旧版 OPS-9（115200 8N1，总长 28 字节）：
 *    [0..1] 0x0D 0x0A | [2..5] zangle(f32) | [6..9] xangle | [10..13] yangle |
 *    [14..17] pos_x(f32) | [18..21] pos_y(f32) | [22..25] w_z(f32) | [26..27] 0x0A 0x0D
 * ============================================================================
 */

/* -------------------- 协议长度、比例与 CRC 常量（只写此处） -------------------- */
#define ODOM1_TELEMETRY_PAYLOAD_LEN     30
#define ODOM1_ACK_PAYLOAD_LEN           8
#define ODOM1_CMD_PAYLOAD_LEN           7
#define ODOM1_CMD_TOTAL_LEN             15
#define ODOM1_MAX_PAYLOAD_LEN           64
#define ODOM1_V2_OVERHEAD_LEN           8   /* 头2 + 版1 + 类1 + 长1 + CRC2 + 尾1 */
#define ODOM1_V2_CRC_HEADER_BYTES       3   /* Version + Type + PayloadLen */

#define ODOM1_XY_SCALE_MM               0.01f
#define ODOM1_YAW_SCALE_DEG             0.001f
#define ODOM1_VEL_SCALE_MM_S            0.001f

#define ODOM_WZ_DT_MIN_MS               5U
#define ODOM_WZ_DT_MAX_MS               250U
#define ODOM_WZ_FILTER_PREV             0.4f
#define ODOM_WZ_FILTER_NEW              0.6f

#define OPS_FRAME_LEN                   28
#define OPS_HEAD1                       0x0DU
#define OPS_HEAD2                       0x0AU
#define OPS_TAIL1                       0x0AU
#define OPS_TAIL2                       0x0DU

#define ODOM_CRC16_INIT                 0xFFFFU
#define ODOM_CRC16_POLY                 0x1021U
#define ODOM_CRC16_MSB_MASK             0x8000U
#define ODOM_SEQ_LOW16_MASK             0xFFFFU

/* V2 帧外层字节偏移 */
enum {
    V2_OFF_HEAD1   = 0,
    V2_OFF_HEAD2   = 1,
    V2_OFF_VERSION = 2,
    V2_OFF_TYPE    = 3,
    V2_OFF_LEN     = 4,
    V2_OFF_PAYLOAD = 5
};

/* V2 遥测载荷内偏移 */
enum {
    V2_TELEM_OFF_SEQ = 0,
    V2_TELEM_OFF_X   = 2,
    V2_TELEM_OFF_Y   = 6,
    V2_TELEM_OFF_YAW = 10,
    V2_TELEM_OFF_VX  = 14,
    V2_TELEM_OFF_VY  = 18
};

/* V2 ACK 载荷内偏移 */
enum {
    V2_ACK_OFF_SEQ    = 0,
    V2_ACK_OFF_CMD_ID = 2,
    V2_ACK_OFF_STATUS = 3,
    V2_ACK_OFF_VALUE  = 4
};

/* V2 CMD 配置帧绝对偏移 */
enum {
    V2_CMD_OFF_SEQ    = 5,
    V2_CMD_OFF_CMD_ID = 7,
    V2_CMD_OFF_VALUE  = 8,
    V2_CMD_OFF_CRC    = 12,
    V2_CMD_OFF_TAIL   = 14
};

/* OPS-9 28 字节帧绝对偏移 */
enum {
    OPS_OFF_HEAD1  = 0,
    OPS_OFF_HEAD2  = 1,
    OPS_OFF_ZANGLE = 2,
    OPS_OFF_POS_X  = 14,
    OPS_OFF_POS_Y  = 18,
    OPS_OFF_WZ     = 22,
    OPS_OFF_TAIL1  = 26,
    OPS_OFF_TAIL2  = 27
};

static bool odom_is_finite_f(float v)
{
    return isfinite(v) != 0;
}

static void odom_shift_left(odom_parser_t *parser, uint16_t count)
{
    if (count == 0 || count >= parser->rx_len) {
        parser->rx_len = 0;
        return;
    }
    memmove(parser->rx_buf, &parser->rx_buf[count], (size_t)(parser->rx_len - count));
    parser->rx_len = (uint16_t)(parser->rx_len - count);
}

static float odom_estimate_yaw_rate(odom_parser_t *parser,
                                    float cal_yaw,
                                    float reported_wz_deg_s,
                                    uint32_t now_ms)
{
    if (parser->backend == ODOM_BACKEND_OPS_LEGACY) {
        return reported_wz_deg_s * parser->axis.sign_yaw;
    }
    if (!parser->has_raw) {
        parser->wz_ref_yaw_deg = cal_yaw;
        parser->wz_ref_ms = now_ms;
        return 0.0f;
    }

    uint32_t dt_ms = (uint32_t)(now_ms - parser->wz_ref_ms);
    if (dt_ms >= ODOM_WZ_DT_MIN_MS && dt_ms <= ODOM_WZ_DT_MAX_MS) {
        float d_yaw = nav_wrap_deg_180(cal_yaw - parser->wz_ref_yaw_deg);
        float est_wz = d_yaw / ((float)dt_ms * 0.001f);
        parser->wz_ref_yaw_deg = cal_yaw;
        parser->wz_ref_ms = now_ms;
        return ODOM_WZ_FILTER_PREV * parser->pose.wz_deg_s + ODOM_WZ_FILTER_NEW * est_wz;
    }
    if (dt_ms > ODOM_WZ_DT_MAX_MS) {
        parser->wz_ref_yaw_deg = cal_yaw;
        parser->wz_ref_ms = now_ms;
        return 0.0f;
    }
    /* 同一轮 DMA 批量解包时 dt < 5ms，保持上次估算角速度防止被 dt=0 冲零 */
    return parser->pose.wz_deg_s;
}

static void odom_project_to_map(odom_parser_t *parser,
                                float body_x,
                                float body_y,
                                float cal_yaw)
{
    if (!parser->aligned) {
        parser->pose.x_mm = body_x;
        parser->pose.y_mm = body_y;
        parser->pose.yaw_deg = cal_yaw;
        return;
    }

    float dsx = body_x - parser->align_raw_x_mm;
    float dsy = body_y - parser->align_raw_y_mm;
    float s0_rad = nav_deg_to_rad(parser->align_raw_yaw_deg);
    float sin_s0 = sinf(s0_rad);
    float cos_s0 = cosf(s0_rad);

    float d_fwd = cos_s0 * dsx + sin_s0 * dsy;
    float d_left = -sin_s0 * dsx + cos_s0 * dsy;

    float map_dx = 0.0f;
    float map_dy = 0.0f;
    nav_body_to_world_delta(parser->align_map_yaw_deg, d_fwd, d_left, &map_dx, &map_dy);

    parser->pose.x_mm = parser->align_map_x_mm + map_dx;
    parser->pose.y_mm = parser->align_map_y_mm + map_dy;
    parser->pose.yaw_deg = nav_wrap_deg_180(
        parser->align_map_yaw_deg + (cal_yaw - parser->align_raw_yaw_deg));
}

static void odom_apply_transform(odom_parser_t *parser,
                                 float sx_mm,
                                 float sy_mm,
                                 float syaw_deg,
                                 float svx_mm_s,
                                 float svy_mm_s,
                                 float swz_deg_s,
                                 uint16_t seq,
                                 uint32_t now_ms)
{
    float body_x = (parser->axis.swap_xy ? sy_mm : sx_mm) * parser->axis.sign_x;
    float body_y = (parser->axis.swap_xy ? sx_mm : sy_mm) * parser->axis.sign_y;
    float body_vx = (parser->axis.swap_xy ? svy_mm_s : svx_mm_s) * parser->axis.sign_x;
    float body_vy = (parser->axis.swap_xy ? svx_mm_s : svy_mm_s) * parser->axis.sign_y;
    float cal_yaw = nav_wrap_deg_180(syaw_deg * parser->axis.sign_yaw);

    float wz_est = odom_estimate_yaw_rate(parser, cal_yaw, swz_deg_s, now_ms);

    parser->raw_x_mm = body_x;
    parser->raw_y_mm = body_y;
    parser->raw_yaw_deg = cal_yaw;
    parser->has_raw = true;

    parser->pose.vx_mm_s = body_vx;
    parser->pose.vy_mm_s = body_vy;
    parser->pose.wz_deg_s = wz_est;
    parser->pose.seq = seq;
    parser->pose.last_rx_ms = now_ms;
    parser->pose.valid = true;

    odom_project_to_map(parser, body_x, body_y, cal_yaw);
}

static void odom_dispatch_v2_payload(odom_parser_t *parser,
                                     uint8_t ftype,
                                     uint8_t payload_len,
                                     const uint8_t *pl,
                                     uint32_t now_ms)
{
    parser->good_frames++;

    if (ftype == ODOM1_V2_TYPE_TELEMETRY && payload_len == ODOM1_TELEMETRY_PAYLOAD_LEN) {
        uint16_t seq = nav_read_u16_le(&pl[V2_TELEM_OFF_SEQ]);
        float x_mm = (float)nav_read_i32_le(&pl[V2_TELEM_OFF_X]) * ODOM1_XY_SCALE_MM;
        float y_mm = (float)nav_read_i32_le(&pl[V2_TELEM_OFF_Y]) * ODOM1_XY_SCALE_MM;
        float yaw_deg = (float)nav_read_i32_le(&pl[V2_TELEM_OFF_YAW]) * ODOM1_YAW_SCALE_DEG;
        float vx_mm_s = (float)nav_read_i32_le(&pl[V2_TELEM_OFF_VX]) * ODOM1_VEL_SCALE_MM_S;
        float vy_mm_s = (float)nav_read_i32_le(&pl[V2_TELEM_OFF_VY]) * ODOM1_VEL_SCALE_MM_S;
        odom_apply_transform(parser, x_mm, y_mm, yaw_deg, vx_mm_s, vy_mm_s, 0.0f, seq, now_ms);
        return;
    }

    if (ftype == ODOM1_V2_TYPE_ACK && payload_len == ODOM1_ACK_PAYLOAD_LEN) {
        parser->last_ack.seq = nav_read_u16_le(&pl[V2_ACK_OFF_SEQ]);
        parser->last_ack.cmd_id = pl[V2_ACK_OFF_CMD_ID];
        parser->last_ack.status = pl[V2_ACK_OFF_STATUS];
        parser->last_ack.value = nav_read_u32_le(&pl[V2_ACK_OFF_VALUE]);
        parser->last_ack.received = true;
    }
}

static void odom_feed_v2(odom_parser_t *parser, uint32_t now_ms)
{
    while (parser->rx_len > 0) {
        if (parser->rx_buf[V2_OFF_HEAD1] != ODOM1_V2_FRAME_HEAD1) {
            odom_shift_left(parser, 1);
            continue;
        }
        if (parser->rx_len >= 2 && parser->rx_buf[V2_OFF_HEAD2] != ODOM1_V2_FRAME_HEAD2) {
            odom_shift_left(parser, 1);
            continue;
        }
        if (parser->rx_len < V2_OFF_PAYLOAD) {
            break;
        }

        uint8_t payload_len = parser->rx_buf[V2_OFF_LEN];
        uint16_t total_len = (uint16_t)payload_len + ODOM1_V2_OVERHEAD_LEN;
        if (parser->rx_buf[V2_OFF_VERSION] != ODOM1_V2_VERSION ||
            payload_len > ODOM1_MAX_PAYLOAD_LEN || total_len > ODOM_MAX_RX_FRAME_LEN) {
            parser->bad_frames++;
            odom_shift_left(parser, 1);
            continue;
        }
        if (parser->rx_len < total_len) {
            break;
        }
        if (parser->rx_buf[total_len - 1] != ODOM1_V2_FRAME_TAIL) {
            parser->bad_frames++;
            odom_shift_left(parser, 1);
            continue;
        }

        uint16_t calc_crc = odom_crc16_ccitt_false(
            &parser->rx_buf[V2_OFF_VERSION], (uint16_t)(ODOM1_V2_CRC_HEADER_BYTES + payload_len));
        uint16_t frame_crc = nav_read_u16_le(&parser->rx_buf[V2_OFF_PAYLOAD + payload_len]);
        if (calc_crc != frame_crc) {
            parser->bad_frames++;
            odom_shift_left(parser, 1);
            continue;
        }

        odom_dispatch_v2_payload(parser,
                                 parser->rx_buf[V2_OFF_TYPE],
                                 payload_len,
                                 &parser->rx_buf[V2_OFF_PAYLOAD],
                                 now_ms);
        odom_shift_left(parser, total_len);
    }
}

static void odom_feed_ops(odom_parser_t *parser, uint32_t now_ms)
{
    while (parser->rx_len > 0) {
        if (parser->rx_buf[OPS_OFF_HEAD1] != OPS_HEAD1) {
            odom_shift_left(parser, 1);
            continue;
        }
        if (parser->rx_len >= 2 && parser->rx_buf[OPS_OFF_HEAD2] != OPS_HEAD2) {
            odom_shift_left(parser, 1);
            continue;
        }
        if (parser->rx_len < OPS_FRAME_LEN) {
            break;
        }
        if (parser->rx_buf[OPS_OFF_TAIL1] != OPS_TAIL1 ||
            parser->rx_buf[OPS_OFF_TAIL2] != OPS_TAIL2) {
            parser->bad_frames++;
            odom_shift_left(parser, 1);
            continue;
        }

        float zangle = nav_read_f32_le(&parser->rx_buf[OPS_OFF_ZANGLE]);
        float pos_x = nav_read_f32_le(&parser->rx_buf[OPS_OFF_POS_X]);
        float pos_y = nav_read_f32_le(&parser->rx_buf[OPS_OFF_POS_Y]);
        float w_z = nav_read_f32_le(&parser->rx_buf[OPS_OFF_WZ]);

        if (!odom_is_finite_f(zangle) || !odom_is_finite_f(pos_x) ||
            !odom_is_finite_f(pos_y) || !odom_is_finite_f(w_z)) {
            parser->bad_frames++;
            odom_shift_left(parser, 1);
            continue;
        }

        parser->good_frames++;
        odom_apply_transform(parser, pos_x, pos_y, zangle,
                             0.0f, 0.0f, w_z,
                             (uint16_t)(parser->good_frames & ODOM_SEQ_LOW16_MASK),
                             now_ms);
        odom_shift_left(parser, OPS_FRAME_LEN);
    }
}

uint16_t odom_crc16_ccitt_false(const uint8_t *data, uint16_t length)
{
    uint16_t crc = ODOM_CRC16_INIT;
    if (data == NULL) {
        return crc;
    }

    for (uint16_t i = 0; i < length; ++i) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (uint8_t bit = 0; bit < 8; ++bit) {
            if ((crc & ODOM_CRC16_MSB_MASK) != 0U) {
                crc = (uint16_t)((crc << 1) ^ ODOM_CRC16_POLY);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

uint16_t odom1_lite_build_cmd(uint16_t seq,
                              uint8_t cmd_id,
                              uint32_t value,
                              uint8_t out_frame[ODOM1_CMD_TOTAL_LEN])
{
    if (out_frame == NULL) {
        return 0;
    }

    out_frame[V2_OFF_HEAD1] = ODOM1_V2_FRAME_HEAD1;
    out_frame[V2_OFF_HEAD2] = ODOM1_V2_FRAME_HEAD2;
    out_frame[V2_OFF_VERSION] = ODOM1_V2_VERSION;
    out_frame[V2_OFF_TYPE] = ODOM1_V2_TYPE_CMD;
    out_frame[V2_OFF_LEN] = ODOM1_CMD_PAYLOAD_LEN;
    nav_write_u16_le(&out_frame[V2_CMD_OFF_SEQ], seq);
    out_frame[V2_CMD_OFF_CMD_ID] = cmd_id;
    nav_write_u32_le(&out_frame[V2_CMD_OFF_VALUE], value);

    uint16_t crc = odom_crc16_ccitt_false(
        &out_frame[V2_OFF_VERSION], (uint16_t)(ODOM1_V2_CRC_HEADER_BYTES + ODOM1_CMD_PAYLOAD_LEN));
    nav_write_u16_le(&out_frame[V2_CMD_OFF_CRC], crc);
    out_frame[V2_CMD_OFF_TAIL] = ODOM1_V2_FRAME_TAIL;
    return ODOM1_CMD_TOTAL_LEN;
}

void odom_get_default_axis_config(odom_backend_t backend,
                                  odom_axis_config_t *axis)
{
    if (axis == NULL) {
        return;
    }
    if (backend == ODOM_BACKEND_ODOM1_LITE) {
        /* Odom1_lite 说明书图3：蓝色 X+向右、绿色 Y+向前；对齐为 X_body 前+、Y_body 左+ */
        axis->swap_xy = true;
        axis->sign_x = 1.0f;
        axis->sign_y = -1.0f;
        axis->sign_yaw = 1.0f;
        return;
    }
    axis->swap_xy = (NAV_ODOM_AXIS_SWAP_XY != 0);
    axis->sign_x = NAV_ODOM_AXIS_SIGN_X;
    axis->sign_y = NAV_ODOM_AXIS_SIGN_Y;
    axis->sign_yaw = NAV_ODOM_YAW_SIGN;
}

void odom_parser_init(odom_parser_t *parser,
                      odom_backend_t backend,
                      const odom_axis_config_t *axis)
{
    if (parser == NULL) {
        return;
    }
    memset(parser, 0, sizeof(*parser));
    parser->backend = backend;
    if (axis != NULL) {
        parser->axis = *axis;
    } else {
        odom_get_default_axis_config(backend, &parser->axis);
    }
}

void odom_parser_feed_bytes(odom_parser_t *parser,
                            const uint8_t *data,
                            uint16_t length,
                            uint32_t now_ms)
{
    if (parser == NULL || data == NULL || length == 0) {
        return;
    }

    for (uint16_t idx = 0; idx < length; ++idx) {
        if (parser->rx_len >= (uint16_t)sizeof(parser->rx_buf)) {
            parser->bad_frames++;
            odom_shift_left(parser, 1);
        }
        parser->rx_buf[parser->rx_len++] = data[idx];

        if (parser->backend == ODOM_BACKEND_OPS_LEGACY) {
            odom_feed_ops(parser, now_ms);
        } else {
            odom_feed_v2(parser, now_ms);
        }
    }
}

bool odom_align_pose(odom_parser_t *parser,
                     float map_x_mm,
                     float map_y_mm,
                     float map_yaw_deg)
{
    if (parser == NULL || !parser->has_raw) {
        return false;
    }

    parser->align_raw_x_mm = parser->raw_x_mm;
    parser->align_raw_y_mm = parser->raw_y_mm;
    parser->align_raw_yaw_deg = parser->raw_yaw_deg;
    parser->align_map_x_mm = map_x_mm;
    parser->align_map_y_mm = map_y_mm;
    parser->align_map_yaw_deg = nav_wrap_deg_180(map_yaw_deg);
    parser->aligned = true;

    parser->pose.x_mm = map_x_mm;
    parser->pose.y_mm = map_y_mm;
    parser->pose.yaw_deg = parser->align_map_yaw_deg;
    return true;
}

bool odom_get_pose(const odom_parser_t *parser,
                   uint32_t now_ms,
                   uint32_t timeout_ms,
                   odom_pose_t *out_pose)
{
    if (parser == NULL || out_pose == NULL || !parser->pose.valid) {
        return false;
    }
    if (timeout_ms > 0U && (uint32_t)(now_ms - parser->pose.last_rx_ms) > timeout_ms) {
        return false;
    }
    *out_pose = parser->pose;
    return true;
}
