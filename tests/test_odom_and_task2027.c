/* Host-only test for Odom_Pos.c (Odom1_lite V2 & OPS-9) and Task_Code.c. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "Car_Config.h"
#include "Odom_Pos.h"
#include "Task_Code.h"

static void build_v2_telem(uint16_t seq, float rx, float ry, float ryaw,
                           float rvx, float rvy, uint8_t out[38])
{
    memset(out, 0, 38);
    out[0] = 0xAA; out[1] = 0x55; out[2] = 0x02; out[3] = 0x01; out[4] = 30;
    Math_WriteU16LE(&out[5], seq);
    Math_WriteU32LE(&out[7],  (uint32_t)(int32_t)(rx * 100.0f));
    Math_WriteU32LE(&out[11], (uint32_t)(int32_t)(ry * 100.0f));
    Math_WriteU32LE(&out[15], (uint32_t)(int32_t)(ryaw * 1000.0f));
    Math_WriteU32LE(&out[19], (uint32_t)(int32_t)(rvx * 1000.0f));
    Math_WriteU32LE(&out[23], (uint32_t)(int32_t)(rvy * 1000.0f));
    uint16_t crc = Odom_CalcCrc16(&out[2], 33);
    Math_WriteU16LE(&out[35], crc);
    out[37] = 0xA5;
}

static void build_ops_frame(float zangle, float px, float py, float wz, uint8_t out[28])
{
    memset(out, 0, 28);
    out[0] = 0x0D; out[1] = 0x0A;
    memcpy(&out[2],  &zangle, 4);
    memcpy(&out[14], &px,     4);
    memcpy(&out[18], &py,     4);
    memcpy(&out[22], &wz,     4);
    out[26] = 0x0A; out[27] = 0x0D;
}

static void test_odom1_v2(void)
{
    const uint8_t vec[9] = {'1','2','3','4','5','6','7','8','9'};
    assert(Odom_CalcCrc16(vec, 9) == 0x29B1U);

    uint8_t cmd[15];
    assert(Odom_MakeCmd(0x1234, ODOM_CMD_SEND_MS, 20, cmd) == 15);
    assert(cmd[0] == 0xAA && cmd[1] == 0x55 && cmd[2] == 0x02 && cmd[3] == 0x10);
    assert(cmd[4] == 7 && cmd[7] == 0x03 && cmd[8] == 20 && cmd[14] == 0xA5);
    assert(Odom_CalcCrc16(&cmd[2], 10) == Math_ReadU16LE(&cmd[12]));

    Odom_Dev dev;
    Odom_Init(&dev, ODOM_ODOM1, NULL);

    uint8_t ack[16] = {0xAA, 0x55, 0x02, 0x11, 8, 0x34, 0x12, ODOM_CMD_SEND_MS, 0, 20, 0, 0, 0, 0, 0, 0xA5};
    Math_WriteU16LE(&ack[13], Odom_CalcCrc16(&ack[2], 11));
    Odom_FeedBytes(&dev, ack, sizeof(ack), 100);
    assert(dev.last_ack.received && dev.last_ack.seq == 0x1234);
    assert(dev.last_ack.cmd_id == ODOM_CMD_SEND_MS && dev.last_ack.status == 0 && dev.last_ack.value == 20);

    uint8_t frame[38], bad[38], prefix[3] = {0xAA, 0x55, 0x99};
    build_v2_telem(1, 100.0f, 200.0f, 30.0f, 0.0f, 0.0f, frame);
    memcpy(bad, frame, 38);
    bad[10] ^= 0xFF;
    Odom_FeedBytes(&dev, prefix, 3, 110);
    Odom_FeedBytes(&dev, bad, 38, 115);
    assert(!dev.has_raw && dev.bad_cnt > 0);
    Odom_FeedBytes(&dev, frame, 38, 120);
    assert(dev.has_raw);

    Odom_Pose pose;
    assert(Odom_AlignZero(&dev, 150.0f, 2250.0f, 90.0f));
    assert(Odom_GetPose(&dev, 120, 250, &pose));
    assert(fabsf(pose.x - 150.0f) < 0.01f && fabsf(pose.y - 2250.0f) < 0.01f);
    assert(fabsf(pose.yaw - 90.0f) < 0.01f);

    build_v2_telem(2, 100.0f - 150.0f, 200.0f + 259.8076f, 30.0f, 0.0f, 120.0f, frame);
    Odom_FeedBytes(&dev, frame, 38, 140);
    assert(Odom_GetPose(&dev, 140, 250, &pose));
    assert(fabsf(pose.x - (-150.0f)) < 0.1f && fabsf(pose.y - 2250.0f) < 0.1f);
    assert(fabsf(pose.vx - 120.0f) < 0.01f);

    build_v2_telem(3, 100.0f, 200.0f, 32.0f, 0.0f, 0.0f, frame);
    Odom_FeedBytes(&dev, frame, 38, 160);
    assert(dev.pose.wz > 40.0f);
    float wz_before = dev.pose.wz;
    build_v2_telem(4, 100.0f, 200.0f, 32.2f, 0.0f, 0.0f, frame);
    Odom_FeedBytes(&dev, frame, 38, 160);
    assert(fabsf(dev.pose.wz - wz_before) < 1e-4f);

    assert(!Odom_GetPose(&dev, 500, 250, &pose));
}

static void test_ops(void)
{
    Odom_Dev dev;
    Odom_Pose pose;
    uint8_t frame[28], junk[4] = {0x0D, 0x99, 0x0A, 0x0D};
    float nan_v = 0.0f / 0.0f;

    Odom_Init(&dev, ODOM_OPS, NULL);
    Odom_FeedBytes(&dev, junk, sizeof(junk), 10);
    build_ops_frame(nan_v, 10.0f, 20.0f, 0.0f, frame);
    Odom_FeedBytes(&dev, frame, sizeof(frame), 20);
    assert(!dev.has_raw && dev.bad_cnt > 0);

    build_ops_frame(0.0f, 50.0f, -30.0f, 15.0f, frame);
    Odom_FeedBytes(&dev, frame, sizeof(frame), 30);
    assert(dev.has_raw && Odom_AlignZero(&dev, 150.0f, 150.0f, 0.0f));

    build_ops_frame(-90.0f, 150.0f, 70.0f, -12.5f, frame);
    Odom_FeedBytes(&dev, frame, sizeof(frame), 50);
    assert(Odom_GetPose(&dev, 50, 250, &pose));
    assert(fabsf(pose.x - 50.0f) < 0.05f && fabsf(pose.y - 250.0f) < 0.05f);
    assert(fabsf(pose.yaw - (-90.0f)) < 0.05f && fabsf(pose.wz - (-12.5f)) < 0.05f);
}

static void test_task_code(void)
{
    static const uint8_t perms[6][3] = {{0,1,2},{0,2,1},{1,0,2},{1,2,0},{2,0,1},{2,1,0}};
    Task_Info m;
    char buf[64];

    assert(Task_ParseStr("452+321+254+312\r\n", &m));
    assert(m.raw1[0] == 4 && m.raw1[1] == 5 && m.raw1[2] == 2);
    assert(m.stack_ring[0] == 1 && m.stack_ring[1] == 2 && m.stack_ring[2] == 3);
    assert(strcmp(m.code_str, "452+321+254+312") == 0);
    assert(Task_FormatScreenCode(&m, "t0.txt", buf, sizeof(buf)) > 0);
    assert(strcmp(buf, "t0.txt=\"452+321+\\r254+312\"") == 0);
    assert(Task_FormatScreenCode(&m, "t0.txt", buf, 10) == -1);

    Task_AddGrab(&m, true);
    Task_AddGrab(&m, false);
    Task_AddPlace(&m, true);
    assert(Task_FormatScreenStats(&m, "t1.txt", buf, sizeof(buf)) > 0);
    assert(strcmp(buf, "t1.txt=\"GRAB:1/2\\rPLACE:1/1\"") == 0);

    uint32_t tested = 0;
    for (uint8_t a = 1; a <= 6; a++) {
        for (uint8_t b = 1; b <= 6; b++) {
            for (uint8_t c = 1; c <= 6; c++) {
                if (a == b || a == c || b == c) continue;
                uint8_t b1[3] = {a, b, c};
                for (uint8_t r = 0; r < 6; r++) {
                    uint8_t r1[3] = {(uint8_t)(perms[r][0] + 1), (uint8_t)(perms[r][1] + 1), (uint8_t)(perms[r][2] + 1)};
                    for (uint8_t p2 = 0; p2 < 6; p2++) {
                        uint16_t g[4] = {
                            (uint16_t)(b1[0] * 100 + b1[1] * 10 + b1[2]),
                            (uint16_t)(r1[0] * 100 + r1[1] * 10 + r1[2]),
                            (uint16_t)(b1[perms[p2][0]] * 100 + b1[perms[p2][1]] * 10 + b1[perms[p2][2]]),
                            123
                        };
                        assert(Task_ParseGroups(g, &m));
                        for (uint8_t k = 0; k < 3; k++) {
                            assert(m.ring_color[m.stack_ring[k] - 1] == m.raw2[k]);
                        }
                        tested++;
                    }
                }
            }
        }
    }
    assert(tested == 4320);

    assert(!Task_ParseStr("452+321", &m));
    assert(!Task_ParseStr("452+324+254+312", &m));
    assert(!Task_ParseStr("452+321+251+312", &m));
    assert(!Task_ParseStr("442+321+244+312", &m));
    assert(!Task_ParseStr("452-321+254+312", &m));
    assert(!Task_ParseStr(NULL, &m));

    printf("PASS test_odom_and_task2027: Odom1_lite V2 + OPS-9 + 2D align + %u stacking combinations verified.\n",
           (unsigned)tested);
}

int main(void)
{
    test_odom1_v2();
    test_ops();
    test_task_code();
    return 0;
}
