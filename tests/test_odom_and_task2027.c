/* Host-only test for odom_protocol.c (Odom1_lite V2 & OPS-9) and task_2027.c. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "nav_config.h"
#include "odom_protocol.h"
#include "task_2027.h"

static void write_i32_le(uint8_t *p, int32_t v)
{
    uint32_t u = (uint32_t)v;
    p[0] = (uint8_t)(u & 0xFFU);
    p[1] = (uint8_t)((u >> 8) & 0xFFU);
    p[2] = (uint8_t)((u >> 16) & 0xFFU);
    p[3] = (uint8_t)((u >> 24) & 0xFFU);
}

static void build_v2_telemetry(uint16_t seq,
                               float x_raw_mm,
                               float y_raw_mm,
                               float yaw_raw_deg,
                               float vx_raw_mm_s,
                               float vy_raw_mm_s,
                               uint8_t out[38])
{
    uint16_t crc;
    memset(out, 0, 38U);
    out[0] = 0xAAU;
    out[1] = 0x55U;
    out[2] = 0x02U;
    out[3] = 0x01U;
    out[4] = 30U;
    out[5] = (uint8_t)(seq & 0xFFU);
    out[6] = (uint8_t)((seq >> 8) & 0xFFU);
    write_i32_le(&out[7], (int32_t)(x_raw_mm * 100.0f));
    write_i32_le(&out[11], (int32_t)(y_raw_mm * 100.0f));
    write_i32_le(&out[15], (int32_t)(yaw_raw_deg * 1000.0f));
    write_i32_le(&out[19], (int32_t)(vx_raw_mm_s * 1000.0f));
    write_i32_le(&out[23], (int32_t)(vy_raw_mm_s * 1000.0f));
    crc = odom_crc16_ccitt_false(&out[2], 33U);
    out[35] = (uint8_t)(crc & 0xFFU);
    out[36] = (uint8_t)((crc >> 8) & 0xFFU);
    out[37] = 0xA5U;
}

static void build_ops_frame(float zangle, float pos_x, float pos_y, float wz, uint8_t out[28])
{
    memset(out, 0, 28U);
    out[0] = 0x0DU;
    out[1] = 0x0AU;
    memcpy(&out[2], &zangle, 4U);
    memcpy(&out[14], &pos_x, 4U);
    memcpy(&out[18], &pos_y, 4U);
    memcpy(&out[22], &wz, 4U);
    out[26] = 0x0AU;
    out[27] = 0x0DU;
}

static void test_odom1_v2_and_transform(void)
{
    const uint8_t vec[9] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    odom_parser_t parser;
    odom_pose_t pose;
    uint8_t cmd[15];
    uint8_t frame[38];
    uint8_t bad_frame[38];
    uint8_t ack[16];
    uint16_t ack_crc;

    /* 1. CRC-16/CCITT-FALSE 标准向量校验 */
    assert(odom_crc16_ccitt_false(vec, 9U) == 0x29B1U);

    /* 2. 配置命令构帧与 ACK 解析 */
    assert(odom1_lite_build_cmd(0x1234U, ODOM1_CMD_SEND_TIME_MS, 20U, cmd) == 15U);
    assert(cmd[0] == 0xAAU && cmd[1] == 0x55U && cmd[2] == 0x02U && cmd[3] == 0x10U);
    assert(cmd[4] == 7U && cmd[7] == 0x03U && cmd[8] == 20U && cmd[14] == 0xA5U);
    assert(odom_crc16_ccitt_false(&cmd[2], 10U) ==
           (uint16_t)(cmd[12] | ((uint16_t)cmd[13] << 8)));

    odom_parser_init(&parser, ODOM_BACKEND_ODOM1_LITE, NULL);
    ack[0] = 0xAAU; ack[1] = 0x55U; ack[2] = 0x02U; ack[3] = 0x11U; ack[4] = 8U;
    ack[5] = 0x34U; ack[6] = 0x12U; ack[7] = ODOM1_CMD_SEND_TIME_MS; ack[8] = 0x00U;
    ack[9] = 20U; ack[10] = 0U; ack[11] = 0U; ack[12] = 0U;
    ack_crc = odom_crc16_ccitt_false(&ack[2], 11U);
    ack[13] = (uint8_t)(ack_crc & 0xFFU);
    ack[14] = (uint8_t)((ack_crc >> 8) & 0xFFU);
    ack[15] = 0xA5U;
    odom_parser_feed_bytes(&parser, ack, sizeof(ack), 100U);
    assert(parser.last_ack.received == 1U && parser.last_ack.seq == 0x1234U);
    assert(parser.last_ack.cmd_id == ODOM1_CMD_SEND_TIME_MS && parser.last_ack.status == 0U);
    assert(parser.last_ack.value == 20U);

    /* 3. 带假帧头/CRC错误混杂流的自恢复 + DMA批处理下的wz抗清零 */
    /* 物理场景：Odom1_lite 原生坐标系 Y+为车前、X+为车右。初始化在 raw=(100, 200, yaw=30deg) */
    build_v2_telemetry(1U, 100.0f, 200.0f, 30.0f, 0.0f, 0.0f, frame);
    memcpy(bad_frame, frame, 38U);
    bad_frame[10] ^= 0xFFU; /* 破坏 CRC */
    /* 先塞假 AA 55，再塞坏 CRC 帧，再塞真帧 */
    {
        uint8_t prefix[3] = {0xAAU, 0x55U, 0x99U};
        odom_parser_feed_bytes(&parser, prefix, 3U, 110U);
    }
    odom_parser_feed_bytes(&parser, bad_frame, 38U, 115U);
    assert(parser.has_raw == 0U && parser.bad_frames > 0U);
    odom_parser_feed_bytes(&parser, frame, 38U, 120U);
    assert(parser.has_raw == 1U);

    /* 对齐到 2 号启停区 (150, 2250, 90deg) */
    assert(odom_align_pose(&parser, 150.0f, 2250.0f, 90.0f) == 1U);
    assert(odom_get_pose(&parser, 120U, 250U, &pose) == 1U);
    assert(fabsf(pose.x_mm - 150.0f) < 0.01f && fabsf(pose.y_mm - 2250.0f) < 0.01f);
    assert(fabsf(pose.yaw_deg - 90.0f) < 0.01f);

    /* 车头原朝向 raw_yaw=30° (对应 map 90°, 即朝向 X-)： */
    /* 车子沿当前车头向前走 300mm -> 在 Odom1_lite 世界下沿 (+120°) 走 300mm?
     * Check: raw_Y 是车前，在 raw_yaw=0 时 raw_Y 朝 North(+Y)，逆时针转30°后车前朝 (-sin30, +cos30) = (-0.5, +0.866)!
     * Wait: 车体坐标系里 axis={swap_xy=1, sign_x=+1, sign_y=-1}:
     *   body_x_world = +raw_y, body_y_world = -raw_x!
     *   For body_x_world to be cos(30) and body_y_world to be sin(30),
     *   raw_y = +300*cos(30) = +259.8076, raw_x = -300*sin(30) = -150.0! */
    build_v2_telemetry(2U, 100.0f - 150.0f, 200.0f + 259.8076f, 30.0f, 0.0f, 120.0f, frame);
    odom_parser_feed_bytes(&parser, frame, 38U, 140U);
    assert(odom_get_pose(&parser, 140U, 250U, &pose) == 1U);
    /* 应该沿 map 90° (X-方向) 精确走 -300mm -> x = 150 - 300 = -150, y = 2250 */
    assert(fabsf(pose.x_mm - (-150.0f)) < 0.1f);
    assert(fabsf(pose.y_mm - 2250.0f) < 0.1f);
    assert(fabsf(pose.vx_mm_s - 120.0f) < 0.01f);

    /* 测试 DMA 同一 ms 内批量到达两帧不会把角速度冲成 0 */
    build_v2_telemetry(3U, 100.0f, 200.0f, 32.0f, 0.0f, 0.0f, frame);
    odom_parser_feed_bytes(&parser, frame, 38U, 160U); /* dt=20ms, dyaw=+2deg -> ~100 deg/s */
    assert(parser.pose.wz_deg_s > 40.0f);
    {
        float wz_before = parser.pose.wz_deg_s;
        build_v2_telemetry(4U, 100.0f, 200.0f, 32.2f, 0.0f, 0.0f, frame);
        odom_parser_feed_bytes(&parser, frame, 38U, 160U); /* 同一 now_ms! */
        assert(fabsf(parser.pose.wz_deg_s - wz_before) < 1e-4f);
    }

    /* 超时检查 */
    assert(odom_get_pose(&parser, 500U, 250U, &pose) == 0U);
}

static void test_ops_legacy(void)
{
    odom_parser_t parser;
    odom_pose_t pose;
    uint8_t frame[28];
    uint8_t junk[4] = {0x0DU, 0x99U, 0x0AU, 0x0DU};
    float nan_val = 0.0f / 0.0f;

    odom_parser_init(&parser, ODOM_BACKEND_OPS_LEGACY, NULL);
    odom_parser_feed_bytes(&parser, junk, sizeof(junk), 10U);

    build_ops_frame(nan_val, 10.0f, 20.0f, 0.0f, frame);
    odom_parser_feed_bytes(&parser, frame, sizeof(frame), 20U);
    assert(parser.has_raw == 0U && parser.bad_frames > 0U);

    build_ops_frame(0.0f, 50.0f, -30.0f, 15.0f, frame);
    odom_parser_feed_bytes(&parser, frame, sizeof(frame), 30U);
    assert(parser.has_raw == 1U);
    assert(odom_align_pose(&parser, 150.0f, 150.0f, 0.0f) == 1U);

    build_ops_frame(-90.0f, 150.0f, 70.0f, -12.5f, frame);
    odom_parser_feed_bytes(&parser, frame, sizeof(frame), 50U);
    assert(odom_get_pose(&parser, 50U, 250U, &pose) == 1U);
    assert(fabsf(pose.x_mm - 50.0f) < 0.05f);   /* d_left=+100 => -100 on map X */
    assert(fabsf(pose.y_mm - 250.0f) < 0.05f);  /* d_fwd=+100  => +100 on map Y */
    assert(fabsf(pose.yaw_deg - (-90.0f)) < 0.05f);
    assert(fabsf(pose.wz_deg_s - (-12.5f)) < 0.05f);
}

static void test_task2027_exhaustive(void)
{
    static const uint8_t perms[6][3] = {
        {0,1,2},{0,2,1},{1,0,2},{1,2,0},{2,0,1},{2,1,0}
    };
    task2027_mission_t m;
    char hmi_buf[64];
    uint8_t a, b, c, r, p2, s2;
    uint32_t tested = 0U;

    /* 1. 规格书示例 "452+321+254+312\r\n" */
    assert(task2027_parse_qr_string("452+321+254+312\r\n", &m) == 1U);
    assert(m.raw_batch1[0] == 4U && m.raw_batch1[1] == 5U && m.raw_batch1[2] == 2U);
    assert(m.storage_batch2_rings[0] == 1U && m.storage_batch2_rings[1] == 2U && m.storage_batch2_rings[2] == 3U);
    assert(strcmp(m.code_text, "452+321+254+312") == 0);
    assert(task2027_format_hmi_task_code(&m, "t0.txt", hmi_buf, sizeof(hmi_buf)) > 0);
    assert(strcmp(hmi_buf, "t0.txt=\"452+321+\\r254+312\"") == 0);
    assert(task2027_format_hmi_task_code(&m, "t0.txt", hmi_buf, 10U) == -1);

    task2027_record_grab(&m, 1U);
    task2027_record_grab(&m, 0U);
    task2027_record_place(&m, 1U);
    assert(task2027_format_hmi_summary(&m, "t1.txt", hmi_buf, sizeof(hmi_buf)) > 0);
    assert(strcmp(hmi_buf, "t1.txt=\"GRAB:1/2\\rPLACE:1/1\"") == 0);

    /* 2. 全枚举 120 * 6 * 6 = 4320 种合法组合，检验同色码垛绝对一致 */
    for (a = 1U; a <= 6U; ++a) {
        for (b = 1U; b <= 6U; ++b) {
            for (c = 1U; c <= 6U; ++c) {
                uint8_t batch1[3];
                if (a == b || a == c || b == c) continue;
                batch1[0] = a; batch1[1] = b; batch1[2] = c;
                for (r = 0U; r < 6U; ++r) {
                    uint8_t rings1[3] = {
                        (uint8_t)(perms[r][0] + 1U),
                        (uint8_t)(perms[r][1] + 1U),
                        (uint8_t)(perms[r][2] + 1U)
                    };
                    for (p2 = 0U; p2 < 6U; ++p2) {
                        uint16_t groups[4];
                        groups[0] = (uint16_t)(batch1[0] * 100U + batch1[1] * 10U + batch1[2]);
                        groups[1] = (uint16_t)(rings1[0] * 100U + rings1[1] * 10U + rings1[2]);
                        groups[2] = (uint16_t)(batch1[perms[p2][0]] * 100U +
                                               batch1[perms[p2][1]] * 10U +
                                               batch1[perms[p2][2]]);
                        groups[3] = 123U;
                        assert(task2027_parse_groups(groups, &m) == 1U);
                        for (s2 = 0U; s2 < 3U; ++s2) {
                            uint8_t tgt_ring = m.storage_batch2_rings[s2];
                            assert(m.storage_ring_color[tgt_ring - 1U] == m.raw_batch2[s2]);
                        }
                        tested++;
                    }
                }
            }
        }
    }
    assert(tested == 4320U);

    /* 3. 非法输入拒收 */
    assert(task2027_parse_qr_string("452+321", &m) == 0U);
    assert(task2027_parse_qr_string("452+324+254+312", &m) == 0U); /* 环号>3 */
    assert(task2027_parse_qr_string("452+321+251+312", &m) == 0U); /* 两批颜色集合不一致 */
    assert(task2027_parse_qr_string("442+321+244+312", &m) == 0U); /* 同组颜色重复 */
    assert(task2027_parse_qr_string("452-321+254+312", &m) == 0U);
    assert(task2027_parse_qr_string(NULL, &m) == 0U);

    printf("PASS test_odom_and_task2027: Odom1_lite V2 + OPS-9 + 2D align + %u stacking combinations verified.\n",
           (unsigned)tested);
}

int main(void)
{
    test_odom1_v2_and_transform();
    test_ops_legacy();
    test_task2027_exhaustive();
    return 0;
}
