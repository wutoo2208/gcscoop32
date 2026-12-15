#include "odom_protocol.h"

#include <math.h>
#include <string.h>

#define ODOM1_TELEMETRY_PAYLOAD_LEN     30U
#define ODOM1_TELEMETRY_TOTAL_LEN       38U
#define ODOM1_ACK_PAYLOAD_LEN           8U
#define ODOM1_ACK_TOTAL_LEN             16U
#define ODOM1_MAX_PAYLOAD_LEN           64U

#define OPS_FRAME_LEN                   28U
#define OPS_HEAD1                       0x0DU
#define OPS_HEAD2                       0x0AU
#define OPS_TAIL1                       0x0AU
#define OPS_TAIL2                       0x0DU

static float odom_wrap_deg(float deg)
{
    while (deg > 180.0f) {
        deg -= 360.0f;
    }
    while (deg <= -180.0f) {
        deg += 360.0f;
    }
    return deg;
}

static uint8_t odom_is_finite_f(float v)
{
    return isfinite(v) ? 1U : 0U;
}

static uint16_t odom_read_u16_le(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static uint32_t odom_read_u32_le(const uint8_t *p)
{
    return (uint32_t)p[0] |
           ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static int32_t odom_read_i32_le(const uint8_t *p)
{
    return (int32_t)odom_read_u32_le(p);
}

static float odom_read_f32_le(const uint8_t *p)
{
    float val = 0.0f;
    memcpy(&val, p, sizeof(val));
    return val;
}

static void odom_shift_left(odom_parser_t *parser, uint16_t count)
{
    if (count == 0U || count >= parser->rx_len) {
        parser->rx_len = 0U;
        return;
    }
    memmove(parser->rx_buf, &parser->rx_buf[count], (size_t)(parser->rx_len - count));
    parser->rx_len = (uint16_t)(parser->rx_len - count);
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
    float body_x;
    float body_y;
    float body_vx;
    float body_vy;
    float cal_yaw;

    if (parser->axis.swap_xy != 0U) {
        body_x = sy_mm * parser->axis.sign_x;
        body_y = sx_mm * parser->axis.sign_y;
        body_vx = svy_mm_s * parser->axis.sign_x;
        body_vy = svx_mm_s * parser->axis.sign_y;
    } else {
        body_x = sx_mm * parser->axis.sign_x;
        body_y = sy_mm * parser->axis.sign_y;
        body_vx = svx_mm_s * parser->axis.sign_x;
        body_vy = svy_mm_s * parser->axis.sign_y;
    }
    cal_yaw = odom_wrap_deg(syaw_deg * parser->axis.sign_yaw);

    if (parser->backend == ODOM_BACKEND_ODOM1_LITE) {
        if (parser->has_raw == 0U) {
            parser->wz_ref_yaw_deg = cal_yaw;
            parser->wz_ref_ms = now_ms;
            swz_deg_s = 0.0f;
        } else {
            uint32_t dt_ms = (uint32_t)(now_ms - parser->wz_ref_ms);
            if (dt_ms >= 5U && dt_ms <= 250U) {
                float d_yaw = odom_wrap_deg(cal_yaw - parser->wz_ref_yaw_deg);
                float est_wz = d_yaw / ((float)dt_ms * 0.001f);
                swz_deg_s = 0.4f * parser->pose.wz_deg_s + 0.6f * est_wz;
                parser->wz_ref_yaw_deg = cal_yaw;
                parser->wz_ref_ms = now_ms;
            } else if (dt_ms > 250U) {
                parser->wz_ref_yaw_deg = cal_yaw;
                parser->wz_ref_ms = now_ms;
                swz_deg_s = 0.0f;
            } else {
                /* 同一轮 DMA 批量解包时保持上次估算角速度，避免被 dt=0 冲零 */
                swz_deg_s = parser->pose.wz_deg_s;
            }
        }
    } else if (parser->backend == ODOM_BACKEND_OPS_LEGACY) {
        swz_deg_s *= parser->axis.sign_yaw;
    }

    parser->raw_x_mm = body_x;
    parser->raw_y_mm = body_y;
    parser->raw_yaw_deg = cal_yaw;
    parser->has_raw = 1U;

    parser->pose.vx_mm_s = body_vx;
    parser->pose.vy_mm_s = body_vy;
    parser->pose.wz_deg_s = swz_deg_s;
    parser->pose.seq = seq;
    parser->pose.last_rx_ms = now_ms;
    parser->pose.valid = 1U;

    if (parser->aligned != 0U) {
        float dsx = body_x - parser->align_raw_x_mm;
        float dsy = body_y - parser->align_raw_y_mm;
        float s0_rad = parser->align_raw_yaw_deg * (NAV_PI_F / 180.0f);
        float m0_rad = parser->align_map_yaw_deg * (NAV_PI_F / 180.0f);
        float d_fwd =  cosf(s0_rad) * dsx + sinf(s0_rad) * dsy;
        float d_left = -sinf(s0_rad) * dsx + cosf(s0_rad) * dsy;

        parser->pose.x_mm = parser->align_map_x_mm -
                            d_fwd * sinf(m0_rad) - d_left * cosf(m0_rad);
        parser->pose.y_mm = parser->align_map_y_mm +
                            d_fwd * cosf(m0_rad) - d_left * sinf(m0_rad);
        parser->pose.yaw_deg = odom_wrap_deg(
            parser->align_map_yaw_deg + (cal_yaw - parser->align_raw_yaw_deg));
    } else {
        parser->pose.x_mm = body_x;
        parser->pose.y_mm = body_y;
        parser->pose.yaw_deg = cal_yaw;
    }
}

static void odom_feed_v2(odom_parser_t *parser, uint32_t now_ms)
{
    while (parser->rx_len > 0U) {
        uint8_t payload_len;
        uint16_t total_len;
        uint16_t calc_crc;
        uint16_t frame_crc;

        if (parser->rx_buf[0] != ODOM1_V2_FRAME_HEAD1) {
            odom_shift_left(parser, 1U);
            continue;
        }
        if (parser->rx_len >= 2U && parser->rx_buf[1] != ODOM1_V2_FRAME_HEAD2) {
            odom_shift_left(parser, 1U);
            continue;
        }
        if (parser->rx_len < 5U) {
            break;
        }
        if (parser->rx_buf[2] != ODOM1_V2_VERSION ||
            parser->rx_buf[4] > ODOM1_MAX_PAYLOAD_LEN) {
            parser->bad_frames++;
            odom_shift_left(parser, 1U);
            continue;
        }

        payload_len = parser->rx_buf[4];
        total_len = (uint16_t)payload_len + 8U;
        if (total_len > ODOM_MAX_RX_FRAME_LEN) {
            parser->bad_frames++;
            odom_shift_left(parser, 1U);
            continue;
        }
        if (parser->rx_len < total_len) {
            break;
        }

        if (parser->rx_buf[total_len - 1U] != ODOM1_V2_FRAME_TAIL) {
            parser->bad_frames++;
            odom_shift_left(parser, 1U);
            continue;
        }

        /* CRC 覆盖 版本(Byte2) + 类型(Byte3) + 载荷长度(Byte4) + 载荷 */
        calc_crc = odom_crc16_ccitt_false(&parser->rx_buf[2], (uint16_t)(3U + payload_len));
        frame_crc = odom_read_u16_le(&parser->rx_buf[5U + payload_len]);
        if (calc_crc != frame_crc) {
            parser->bad_frames++;
            odom_shift_left(parser, 1U);
            continue;
        }

        {
            uint8_t ftype = parser->rx_buf[3];
            const uint8_t *pl = &parser->rx_buf[5];
            if (ftype == ODOM1_V2_TYPE_TELEMETRY && payload_len == ODOM1_TELEMETRY_PAYLOAD_LEN) {
                uint16_t seq = odom_read_u16_le(&pl[0]);
                float x_mm = (float)odom_read_i32_le(&pl[2]) * 0.01f;
                float y_mm = (float)odom_read_i32_le(&pl[6]) * 0.01f;
                float yaw_deg = (float)odom_read_i32_le(&pl[10]) * 0.001f;
                float vx_mm_s = (float)odom_read_i32_le(&pl[14]) * 0.001f;
                float vy_mm_s = (float)odom_read_i32_le(&pl[18]) * 0.001f;
                parser->good_frames++;
                odom_apply_transform(parser, x_mm, y_mm, yaw_deg, vx_mm_s, vy_mm_s, 0.0f, seq, now_ms);
            } else if (ftype == ODOM1_V2_TYPE_ACK && payload_len == ODOM1_ACK_PAYLOAD_LEN) {
                parser->good_frames++;
                parser->last_ack.seq = odom_read_u16_le(&pl[0]);
                parser->last_ack.cmd_id = pl[2];
                parser->last_ack.status = pl[3];
                parser->last_ack.value = odom_read_u32_le(&pl[4]);
                parser->last_ack.received = 1U;
            } else {
                parser->good_frames++;
            }
        }
        odom_shift_left(parser, total_len);
    }
}

static void odom_feed_ops(odom_parser_t *parser, uint32_t now_ms)
{
    while (parser->rx_len > 0U) {
        if (parser->rx_buf[0] != OPS_HEAD1) {
            odom_shift_left(parser, 1U);
            continue;
        }
        if (parser->rx_len >= 2U && parser->rx_buf[1] != OPS_HEAD2) {
            odom_shift_left(parser, 1U);
            continue;
        }
        if (parser->rx_len < OPS_FRAME_LEN) {
            break;
        }
        if (parser->rx_buf[OPS_FRAME_LEN - 2U] != OPS_TAIL1 ||
            parser->rx_buf[OPS_FRAME_LEN - 1U] != OPS_TAIL2) {
            parser->bad_frames++;
            odom_shift_left(parser, 1U);
            continue;
        }

        {
            float zangle = odom_read_f32_le(&parser->rx_buf[2]);
            float xangle = odom_read_f32_le(&parser->rx_buf[6]);
            float yangle = odom_read_f32_le(&parser->rx_buf[10]);
            float pos_x = odom_read_f32_le(&parser->rx_buf[14]);
            float pos_y = odom_read_f32_le(&parser->rx_buf[18]);
            float w_z = odom_read_f32_le(&parser->rx_buf[22]);
            (void)xangle;
            (void)yangle;

            if (odom_is_finite_f(zangle) == 0U ||
                odom_is_finite_f(pos_x) == 0U ||
                odom_is_finite_f(pos_y) == 0U ||
                odom_is_finite_f(w_z) == 0U) {
                parser->bad_frames++;
                odom_shift_left(parser, 1U);
                continue;
            }

            parser->good_frames++;
            odom_apply_transform(parser, pos_x, pos_y, zangle,
                                 0.0f, 0.0f, w_z,
                                 (uint16_t)(parser->good_frames & 0xFFFFU),
                                 now_ms);
        }
        odom_shift_left(parser, OPS_FRAME_LEN);
    }
}

uint16_t odom_crc16_ccitt_false(const uint8_t *data, uint16_t length)
{
    uint16_t crc = 0xFFFFU;
    uint16_t i;
    uint8_t bit;

    if (data == NULL) {
        return crc;
    }
    for (i = 0U; i < length; ++i) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (bit = 0U; bit < 8U; ++bit) {
            if ((crc & 0x8000U) != 0U) {
                crc = (uint16_t)((crc << 1) ^ 0x1021U);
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
                              uint8_t out_frame[15])
{
    uint16_t crc;
    if (out_frame == NULL) {
        return 0U;
    }
    out_frame[0] = ODOM1_V2_FRAME_HEAD1;
    out_frame[1] = ODOM1_V2_FRAME_HEAD2;
    out_frame[2] = ODOM1_V2_VERSION;
    out_frame[3] = ODOM1_V2_TYPE_CMD;
    out_frame[4] = 7U;
    out_frame[5] = (uint8_t)(seq & 0xFFU);
    out_frame[6] = (uint8_t)((seq >> 8) & 0xFFU);
    out_frame[7] = cmd_id;
    out_frame[8] = (uint8_t)(value & 0xFFU);
    out_frame[9] = (uint8_t)((value >> 8) & 0xFFU);
    out_frame[10] = (uint8_t)((value >> 16) & 0xFFU);
    out_frame[11] = (uint8_t)((value >> 24) & 0xFFU);
    crc = odom_crc16_ccitt_false(&out_frame[2], 10U);
    out_frame[12] = (uint8_t)(crc & 0xFFU);
    out_frame[13] = (uint8_t)((crc >> 8) & 0xFFU);
    out_frame[14] = ODOM1_V2_FRAME_TAIL;
    return 15U;
}

void odom_get_default_axis_config(odom_backend_t backend,
                                  odom_axis_config_t *axis)
{
    if (axis == NULL) {
        return;
    }
    if (backend == ODOM_BACKEND_ODOM1_LITE) {
        /* Odom1_lite 说明书图3：蓝色X+向右、绿色Y+向前；对齐为 X_body前+、Y_body左+ */
        axis->swap_xy = 1U;
        axis->sign_x = 1.0f;
        axis->sign_y = -1.0f;
        axis->sign_yaw = 1.0f;
    } else {
        axis->swap_xy = NAV_ODOM_AXIS_SWAP_XY;
        axis->sign_x = NAV_ODOM_AXIS_SIGN_X;
        axis->sign_y = NAV_ODOM_AXIS_SIGN_Y;
        axis->sign_yaw = NAV_ODOM_YAW_SIGN;
    }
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
    uint16_t idx;
    if (parser == NULL || data == NULL || length == 0U) {
        return;
    }

    for (idx = 0U; idx < length; ++idx) {
        if (parser->rx_len < (uint16_t)sizeof(parser->rx_buf)) {
            parser->rx_buf[parser->rx_len++] = data[idx];
        } else {
            parser->bad_frames++;
            odom_shift_left(parser, 1U);
            parser->rx_buf[parser->rx_len++] = data[idx];
        }

        if (parser->backend == ODOM_BACKEND_OPS_LEGACY) {
            odom_feed_ops(parser, now_ms);
        } else {
            odom_feed_v2(parser, now_ms);
        }
    }
}

uint8_t odom_align_pose(odom_parser_t *parser,
                        float map_x_mm,
                        float map_y_mm,
                        float map_yaw_deg)
{
    if (parser == NULL || parser->has_raw == 0U) {
        return 0U;
    }
    parser->align_raw_x_mm = parser->raw_x_mm;
    parser->align_raw_y_mm = parser->raw_y_mm;
    parser->align_raw_yaw_deg = parser->raw_yaw_deg;
    parser->align_map_x_mm = map_x_mm;
    parser->align_map_y_mm = map_y_mm;
    parser->align_map_yaw_deg = odom_wrap_deg(map_yaw_deg);
    parser->aligned = 1U;

    parser->pose.x_mm = map_x_mm;
    parser->pose.y_mm = map_y_mm;
    parser->pose.yaw_deg = parser->align_map_yaw_deg;
    return 1U;
}

uint8_t odom_get_pose(const odom_parser_t *parser,
                      uint32_t now_ms,
                      uint32_t timeout_ms,
                      odom_pose_t *out_pose)
{
    if (parser == NULL || out_pose == NULL || parser->pose.valid == 0U) {
        return 0U;
    }
    if (timeout_ms > 0U &&
        (uint32_t)(now_ms - parser->pose.last_rx_ms) > timeout_ms) {
        return 0U;
    }
    *out_pose = parser->pose;
    return 1U;
}
