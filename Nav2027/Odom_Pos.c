#include "Odom_Pos.h"

#include <math.h>
#include <string.h>

/*
 * 里程计双协议帧格式：
 * 1) Odom1_lite V2 (921600 8N1)：
 *    [0]0xAA [1]0x55 [2]版本0x02 [3]类型 [4]载荷长Len [5..4+Len]载荷 [CRC16小端] [尾0xA5]
 *    遥测载荷 (类型=0x01, Len=30)：
 *      pl[0..1] seq | pl[2..5] x(0.01mm) | pl[6..9] y(0.01mm) |
 *      pl[10..13] yaw(0.001deg) | pl[14..17] vx(0.001mm/s) | pl[18..21] vy
 * 2) 旧版 OPS-9 (115200 8N1，固定 28 字节)：
 *    [0..1]0x0D 0x0A [2..5]zangle [6..13]x/yangle [14..17]x [18..21]y [22..25]wz [26..27]0x0A 0x0D
 */

/* 对外可直接观察的位姿与统计 */
float Odom_X = 0.0f, Odom_Y = 0.0f, Odom_Yaw = 0.0f;
float Odom_Vx = 0.0f, Odom_Vy = 0.0f, Odom_Wz = 0.0f;
uint32_t Odom_RxMs = 0;
uint16_t Odom_Seq = 0;
bool Odom_Valid = false;
bool Odom_HasRaw = false;
uint32_t Odom_GoodCnt = 0;
uint32_t Odom_BadCnt = 0;
Odom_Ack Odom_LastAck;

/* 文件内私有状态 */
static Odom_Type s_type = ODOM_ODOM1;
static bool s_swap_xy = true;
static float s_sign_x = 1.0f;
static float s_sign_y = -1.0f;
static float s_sign_yaw = 1.0f;

static uint8_t s_rx_buf[72];
static uint16_t s_rx_len = 0;

static float s_raw_x = 0.0f, s_raw_y = 0.0f, s_raw_yaw = 0.0f;
static float s_wz_ref_yaw = 0.0f;
static uint32_t s_wz_ref_ms = 0;

static bool s_aligned = false;
static float s_align_raw_x = 0.0f, s_align_raw_y = 0.0f, s_align_raw_yaw = 0.0f;
static float s_align_map_x = 0.0f, s_align_map_y = 0.0f, s_align_map_yaw = 0.0f;

static void ShiftLeft(uint16_t count);
static void ParseOdom1Stream(uint32_t now_ms);
static void ParseOpsStream(uint32_t now_ms);
static void UpdatePose(float sx, float sy, float syaw, float svx, float svy, float swz,
                       uint16_t seq, uint32_t now_ms);

/* ==================== 1. 对外接口 ==================== */

void Odom_Init(Odom_Type type)
{
    s_type = type;
    if (type == ODOM_ODOM1) {
        /* Odom1_lite 原生 X+向右、Y+向前，转为车体 X前+、Y左+ */
        s_swap_xy = true;
        s_sign_x = 1.0f;
        s_sign_y = -1.0f;
        s_sign_yaw = 1.0f;
    } else {
        s_swap_xy = (ODOM_SWAP_XY != 0);
        s_sign_x = ODOM_SIGN_X;
        s_sign_y = ODOM_SIGN_Y;
        s_sign_yaw = ODOM_SIGN_YAW;
    }

    s_rx_len = 0;
    s_raw_x = s_raw_y = s_raw_yaw = 0.0f;
    s_wz_ref_yaw = 0.0f;
    s_wz_ref_ms = 0;
    s_aligned = false;

    Odom_X = Odom_Y = Odom_Yaw = 0.0f;
    Odom_Vx = Odom_Vy = Odom_Wz = 0.0f;
    Odom_RxMs = 0;
    Odom_Seq = 0;
    Odom_Valid = false;
    Odom_HasRaw = false;
    Odom_GoodCnt = 0;
    Odom_BadCnt = 0;
    memset(&Odom_LastAck, 0, sizeof(Odom_LastAck));
}

void Odom_SetAxis(bool swap_xy, float sign_x, float sign_y, float sign_yaw)
{
    s_swap_xy = swap_xy;
    s_sign_x = sign_x;
    s_sign_y = sign_y;
    s_sign_yaw = sign_yaw;
}

void Odom_FeedBytes(const uint8_t *data, uint16_t len, uint32_t now_ms)
{
    if (data == NULL || len == 0) {
        return;
    }
    for (uint16_t i = 0; i < len; i++) {
        if (s_rx_len >= sizeof(s_rx_buf)) {    // 缓冲满丢弃最老字节
            Odom_BadCnt++;
            ShiftLeft(1);
        }
        s_rx_buf[s_rx_len++] = data[i];

        if (s_type == ODOM_OPS) {
            ParseOpsStream(now_ms);
        } else {
            ParseOdom1Stream(now_ms);
        }
    }
}

bool Odom_AlignZero(float map_x, float map_y, float map_yaw)
{
    if (!Odom_HasRaw) {
        return false;
    }
    s_align_raw_x = s_raw_x;
    s_align_raw_y = s_raw_y;
    s_align_raw_yaw = s_raw_yaw;
    s_align_map_x = map_x;
    s_align_map_y = map_y;
    s_align_map_yaw = Math_Wrap180(map_yaw);
    s_aligned = true;

    Odom_X = map_x;
    Odom_Y = map_y;
    Odom_Yaw = s_align_map_yaw;
    return true;
}

bool Odom_IsOnline(uint32_t now_ms, uint32_t timeout_ms)
{
    if (!Odom_Valid) {
        return false;
    }
    if (timeout_ms > 0U && (uint32_t)(now_ms - Odom_RxMs) > timeout_ms) {
        return false;
    }
    return true;
}

uint16_t Odom_CalcCrc16(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFFU;
    if (data == NULL) {
        return crc;
    }
    for (uint16_t i = 0; i < len; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (uint8_t bit = 0; bit < 8; bit++) {
            if ((crc & 0x8000U) != 0U) {
                crc = (uint16_t)((crc << 1) ^ 0x1021U);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

uint16_t Odom_MakeCmd(uint16_t seq, uint8_t cmd_id, uint32_t value, uint8_t out[15])
{
    if (out == NULL) {
        return 0;
    }
    out[0] = 0xAA;                          // 帧头1
    out[1] = 0x55;                          // 帧头2
    out[2] = 0x02;                          // 版本 V2
    out[3] = 0x10;                          // 命令帧类型
    out[4] = 7;                             // 载荷长度
    Math_WriteU16LE(&out[5], seq);          // 序号
    out[7] = cmd_id;                        // 命令字
    Math_WriteU32LE(&out[8], value);        // 参数
    Math_WriteU16LE(&out[12], Odom_CalcCrc16(&out[2], 10));
    out[14] = 0xA5;                         // 帧尾
    return 15;
}

/* ==================== 2. 内部解帧与坐标换算 ==================== */

static void ShiftLeft(uint16_t count)
{
    if (count == 0 || count >= s_rx_len) {
        s_rx_len = 0;
        return;
    }
    memmove(s_rx_buf, &s_rx_buf[count], (size_t)(s_rx_len - count));
    s_rx_len = (uint16_t)(s_rx_len - count);
}

static void ParseOdom1Stream(uint32_t now_ms)
{
    while (s_rx_len > 0) {
        /* 1. 对齐帧头 0xAA 0x55 */
        if (s_rx_buf[0] != 0xAA) {
            ShiftLeft(1);
            continue;
        }
        if (s_rx_len >= 2 && s_rx_buf[1] != 0x55) {
            ShiftLeft(1);
            continue;
        }
        if (s_rx_len < 5) {
            break;
        }

        /* 2. 校验版本、长度和帧尾 0xA5 */
        uint8_t pl_len = s_rx_buf[4];
        uint16_t total_len = (uint16_t)pl_len + 8;
        if (s_rx_buf[2] != 0x02 || pl_len > 64 || total_len > sizeof(s_rx_buf)) {
            Odom_BadCnt++;
            ShiftLeft(1);
            continue;
        }
        if (s_rx_len < total_len) {
            break;
        }
        if (s_rx_buf[total_len - 1] != 0xA5) {
            Odom_BadCnt++;
            ShiftLeft(1);
            continue;
        }

        /* 3. 校验 CRC16 */
        uint16_t calc_crc = Odom_CalcCrc16(&s_rx_buf[2], (uint16_t)(3 + pl_len));
        uint16_t frame_crc = Math_ReadU16LE(&s_rx_buf[5 + pl_len]);
        if (calc_crc != frame_crc) {
            Odom_BadCnt++;
            ShiftLeft(1);
            continue;
        }

        /* 4. 分发遥测帧 (0x01) 或应答帧 (0x11) */
        Odom_GoodCnt++;
        uint8_t ftype = s_rx_buf[3];
        const uint8_t *pl = &s_rx_buf[5];
        if (ftype == 0x01 && pl_len == 30) {
            uint16_t seq = Math_ReadU16LE(&pl[0]);
            float x   = (float)Math_ReadI32LE(&pl[2])  * 0.01f;   // 0.01mm -> mm
            float y   = (float)Math_ReadI32LE(&pl[6])  * 0.01f;
            float yaw = (float)Math_ReadI32LE(&pl[10]) * 0.001f;  // 0.001deg -> deg
            float vx  = (float)Math_ReadI32LE(&pl[14]) * 0.001f;  // 0.001mm/s -> mm/s
            float vy  = (float)Math_ReadI32LE(&pl[18]) * 0.001f;
            UpdatePose(x, y, yaw, vx, vy, 0.0f, seq, now_ms);
        } else if (ftype == 0x11 && pl_len == 8) {
            Odom_LastAck.seq      = Math_ReadU16LE(&pl[0]);
            Odom_LastAck.cmd_id   = pl[2];
            Odom_LastAck.status   = pl[3];
            Odom_LastAck.value    = Math_ReadU32LE(&pl[4]);
            Odom_LastAck.received = true;
        }
        ShiftLeft(total_len);
    }
}

static void ParseOpsStream(uint32_t now_ms)
{
    while (s_rx_len > 0) {
        if (s_rx_buf[0] != 0x0D) {
            ShiftLeft(1);
            continue;
        }
        if (s_rx_len >= 2 && s_rx_buf[1] != 0x0A) {
            ShiftLeft(1);
            continue;
        }
        if (s_rx_len < 28) {
            break;
        }
        if (s_rx_buf[26] != 0x0A || s_rx_buf[27] != 0x0D) {
            Odom_BadCnt++;
            ShiftLeft(1);
            continue;
        }

        float zangle = Math_ReadF32LE(&s_rx_buf[2]);
        float pos_x  = Math_ReadF32LE(&s_rx_buf[14]);
        float pos_y  = Math_ReadF32LE(&s_rx_buf[18]);
        float wz     = Math_ReadF32LE(&s_rx_buf[22]);
        if (!isfinite(zangle) || !isfinite(pos_x) || !isfinite(pos_y) || !isfinite(wz)) {
            Odom_BadCnt++;
            ShiftLeft(1);
            continue;
        }

        Odom_GoodCnt++;
        UpdatePose(pos_x, pos_y, zangle, 0.0f, 0.0f, wz,
                   (uint16_t)(Odom_GoodCnt & 0xFFFFU), now_ms);
        ShiftLeft(28);
    }
}

static void UpdatePose(float sx, float sy, float syaw, float svx, float svy, float swz,
                       uint16_t seq, uint32_t now_ms)
{
    float bx  = (s_swap_xy ? sy  : sx)  * s_sign_x;
    float by  = (s_swap_xy ? sx  : sy)  * s_sign_y;
    float bvx = (s_swap_xy ? svy : svx) * s_sign_x;
    float bvy = (s_swap_xy ? svx : svy) * s_sign_y;
    float yaw = Math_Wrap180(syaw * s_sign_yaw);

    float wz = Odom_Wz;
    if (s_type == ODOM_OPS) {
        wz = swz * s_sign_yaw;
    } else if (!Odom_HasRaw) {
        s_wz_ref_yaw = yaw;
        s_wz_ref_ms = now_ms;
        wz = 0.0f;
    } else {
        uint32_t dt_ms = (uint32_t)(now_ms - s_wz_ref_ms);
        if (dt_ms >= 5U && dt_ms <= 250U) {
            float est_wz = Math_Wrap180(yaw - s_wz_ref_yaw) / ((float)dt_ms * 0.001f);
            s_wz_ref_yaw = yaw;
            s_wz_ref_ms = now_ms;
            wz = 0.4f * Odom_Wz + 0.6f * est_wz;
        } else if (dt_ms > 250U) {
            s_wz_ref_yaw = yaw;
            s_wz_ref_ms = now_ms;
            wz = 0.0f;
        }
        /* dt < 5ms 属于同一批 DMA 解包，保留上次角速度防止清零 */
    }

    s_raw_x = bx;
    s_raw_y = by;
    s_raw_yaw = yaw;
    Odom_HasRaw = true;

    Odom_Vx = bvx;
    Odom_Vy = bvy;
    Odom_Wz = wz;
    Odom_Seq = seq;
    Odom_RxMs = now_ms;
    Odom_Valid = true;

    if (!s_aligned) {
        Odom_X = bx;
        Odom_Y = by;
        Odom_Yaw = yaw;
        return;
    }

    float dsx = bx - s_align_raw_x;
    float dsy = by - s_align_raw_y;
    float s0 = Math_DegToRad(s_align_raw_yaw);
    float d_fwd  =  cosf(s0) * dsx + sinf(s0) * dsy;
    float d_left = -sinf(s0) * dsx + cosf(s0) * dsy;

    float map_dx = 0.0f, map_dy = 0.0f;
    Math_BodyToWorld(s_align_map_yaw, d_fwd, d_left, &map_dx, &map_dy);

    Odom_X = s_align_map_x + map_dx;
    Odom_Y = s_align_map_y + map_dy;
    Odom_Yaw = Math_Wrap180(s_align_map_yaw + (yaw - s_align_raw_yaw));
}
