#include "Odom_Pos.h"

#include <math.h>
#include <string.h>

/*
 * ============================================================================
 * 里程计双协议帧格式
 * ============================================================================
 * 1) Odom1_lite V2 (921600 8N1)：
 *    [0]0xAA [1]0x55 [2]版本0x02 [3]类型 [4]载荷长Len [5..4+Len]载荷 [CRC16小端] [尾0xA5]
 *    - CRC-16/CCITT-FALSE 校验范围：从 [2]版本 开始共 (3 + Len) 字节。
 *    - 遥测载荷 (类型=0x01, Len=30)：
 *      pl[0..1] seq(u16) | pl[2..5] x(0.01mm) | pl[6..9] y(0.01mm) |
 *      pl[10..13] yaw(0.001deg) | pl[14..17] vx(0.001mm/s) | pl[18..21] vy
 *
 * 2) 旧版 OPS-9 (115200 8N1，固定 28 字节)：
 *    [0..1]0x0D 0x0A [2..5]zangle(f32) [6..13]x/yangle [14..17]x [18..21]y [22..25]wz [26..27]0x0A 0x0D
 * ============================================================================
 */

/* 内部辅助函数声明（主接口写在最前面，方便阅读） */
static void Odom_ShiftLeft(Odom_Dev *dev, uint16_t count);
static void Odom_ParseOdom1Stream(Odom_Dev *dev, uint32_t now_ms);
static void Odom_ParseOpsStream(Odom_Dev *dev, uint32_t now_ms);
static void Odom_UpdatePose(Odom_Dev *dev, float sx, float sy, float syaw,
                            float svx, float svy, float swz,
                            uint16_t seq, uint32_t now_ms);

/* ==================== 1. 主要对外接口 ==================== */

void Odom_Init(Odom_Dev *dev, Odom_Type type, const Odom_AxisCfg *axis)
{
    if (dev == NULL) {
        return;
    }
    memset(dev, 0, sizeof(*dev));
    dev->type = type;
    if (axis != NULL) {
        dev->axis = *axis;
    } else {
        Odom_GetDefaultAxis(type, &dev->axis);
    }
}

void Odom_GetDefaultAxis(Odom_Type type, Odom_AxisCfg *axis)
{
    if (axis == NULL) {
        return;
    }
    if (type == ODOM_ODOM1) {
        /* Odom1_lite 原生：X+向右、Y+向前 -> 转成车体标准：X前+、Y左+ */
        axis->swap_xy = true;
        axis->sign_x = 1.0f;
        axis->sign_y = -1.0f;
        axis->sign_yaw = 1.0f;
        return;
    }
    axis->swap_xy = (ODOM_SWAP_XY != 0);
    axis->sign_x = ODOM_SIGN_X;
    axis->sign_y = ODOM_SIGN_Y;
    axis->sign_yaw = ODOM_SIGN_YAW;
}

void Odom_FeedBytes(Odom_Dev *dev, const uint8_t *data, uint16_t len, uint32_t now_ms)
{
    if (dev == NULL || data == NULL || len == 0) {
        return;
    }

    for (uint16_t i = 0; i < len; i++) {
        /* 缓冲满时丢弃最老 1 字节，防止越界 */
        if (dev->rx_len >= (uint16_t)sizeof(dev->rx_buf)) {
            dev->bad_cnt++;
            Odom_ShiftLeft(dev, 1);
        }
        dev->rx_buf[dev->rx_len++] = data[i];

        if (dev->type == ODOM_OPS) {
            Odom_ParseOpsStream(dev, now_ms);
        } else {
            Odom_ParseOdom1Stream(dev, now_ms);
        }
    }
}

bool Odom_AlignZero(Odom_Dev *dev, float map_x, float map_y, float map_yaw)
{
    if (dev == NULL || !dev->has_raw) {
        return false;
    }
    dev->align_raw_x = dev->raw_x;
    dev->align_raw_y = dev->raw_y;
    dev->align_raw_yaw = dev->raw_yaw;
    dev->align_map_x = map_x;
    dev->align_map_y = map_y;
    dev->align_map_yaw = Math_Wrap180(map_yaw);
    dev->aligned = true;

    dev->pose.x = map_x;
    dev->pose.y = map_y;
    dev->pose.yaw = dev->align_map_yaw;
    return true;
}

bool Odom_GetPose(const Odom_Dev *dev, uint32_t now_ms, uint32_t timeout_ms, Odom_Pose *out_pose)
{
    if (dev == NULL || out_pose == NULL || !dev->pose.valid) {
        return false;
    }
    if (timeout_ms > 0U && (uint32_t)(now_ms - dev->pose.rx_ms) > timeout_ms) {
        return false;
    }
    *out_pose = dev->pose;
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
    out[2] = 0x02;                          // 协议版本 V2
    out[3] = 0x10;                          // 命令帧类型
    out[4] = 7;                             // 载荷长度：seq(2)+cmd(1)+val(4)
    Math_WriteU16LE(&out[5], seq);          // 序号
    out[7] = cmd_id;                        // 命令字
    Math_WriteU32LE(&out[8], value);        // 命令参数
    uint16_t crc = Odom_CalcCrc16(&out[2], 10);
    Math_WriteU16LE(&out[12], crc);         // CRC16 小端
    out[14] = 0xA5;                         // 帧尾
    return 15;
}

/* ==================== 2. 内部解帧与坐标换算 ==================== */

static void Odom_ShiftLeft(Odom_Dev *dev, uint16_t count)
{
    if (count == 0 || count >= dev->rx_len) {
        dev->rx_len = 0;
        return;
    }
    memmove(dev->rx_buf, &dev->rx_buf[count], (size_t)(dev->rx_len - count));
    dev->rx_len = (uint16_t)(dev->rx_len - count);
}

static void Odom_ParseOdom1Stream(Odom_Dev *dev, uint32_t now_ms)
{
    while (dev->rx_len > 0) {
        uint8_t *buf = dev->rx_buf;

        /* 1. 对齐帧头 0xAA 0x55 */
        if (buf[0] != 0xAA) {
            Odom_ShiftLeft(dev, 1);
            continue;
        }
        if (dev->rx_len >= 2 && buf[1] != 0x55) {
            Odom_ShiftLeft(dev, 1);
            continue;
        }
        if (dev->rx_len < 5) {
            break;                          // 还没收齐帧头+版本+类型+长度
        }

        /* 2. 检查版本号、长度和帧尾 0xA5 */
        uint8_t pl_len = buf[4];
        uint16_t total_len = (uint16_t)pl_len + 8;  // 头2+版1+类1+长1+CRC2+尾1
        if (buf[2] != 0x02 || pl_len > 64 || total_len > (uint16_t)sizeof(dev->rx_buf)) {
            dev->bad_cnt++;
            Odom_ShiftLeft(dev, 1);
            continue;
        }
        if (dev->rx_len < total_len) {
            break;
        }
        if (buf[total_len - 1] != 0xA5) {
            dev->bad_cnt++;
            Odom_ShiftLeft(dev, 1);
            continue;
        }

        /* 3. 校验 CRC16 */
        uint16_t calc_crc = Odom_CalcCrc16(&buf[2], (uint16_t)(3 + pl_len));
        uint16_t frame_crc = Math_ReadU16LE(&buf[5 + pl_len]);
        if (calc_crc != frame_crc) {
            dev->bad_cnt++;
            Odom_ShiftLeft(dev, 1);
            continue;
        }

        /* 4. 分发遥测帧 (0x01, 30B) 或命令应答帧 (0x11, 8B) */
        dev->good_cnt++;
        uint8_t ftype = buf[3];
        const uint8_t *pl = &buf[5];
        if (ftype == 0x01 && pl_len == 30) {
            uint16_t seq = Math_ReadU16LE(&pl[0]);
            float x   = (float)Math_ReadI32LE(&pl[2])  * 0.01f;   // 单位 0.01mm -> mm
            float y   = (float)Math_ReadI32LE(&pl[6])  * 0.01f;
            float yaw = (float)Math_ReadI32LE(&pl[10]) * 0.001f;  // 单位 0.001deg -> deg
            float vx  = (float)Math_ReadI32LE(&pl[14]) * 0.001f;  // 单位 0.001mm/s -> mm/s
            float vy  = (float)Math_ReadI32LE(&pl[18]) * 0.001f;
            Odom_UpdatePose(dev, x, y, yaw, vx, vy, 0.0f, seq, now_ms);
        } else if (ftype == 0x11 && pl_len == 8) {
            dev->last_ack.seq      = Math_ReadU16LE(&pl[0]);
            dev->last_ack.cmd_id   = pl[2];
            dev->last_ack.status   = pl[3];
            dev->last_ack.value    = Math_ReadU32LE(&pl[4]);
            dev->last_ack.received = true;
        }

        Odom_ShiftLeft(dev, total_len);
    }
}

static void Odom_ParseOpsStream(Odom_Dev *dev, uint32_t now_ms)
{
    while (dev->rx_len > 0) {
        uint8_t *buf = dev->rx_buf;

        /* 1. 对齐帧头 0x0D 0x0A */
        if (buf[0] != 0x0D) {
            Odom_ShiftLeft(dev, 1);
            continue;
        }
        if (dev->rx_len >= 2 && buf[1] != 0x0A) {
            Odom_ShiftLeft(dev, 1);
            continue;
        }
        if (dev->rx_len < 28) {
            break;                          // OPS 固定 28 字节
        }
        if (buf[26] != 0x0A || buf[27] != 0x0D) {
            dev->bad_cnt++;
            Odom_ShiftLeft(dev, 1);
            continue;
        }

        /* 2. 读取浮点数并防 NaN/Inf */
        float zangle = Math_ReadF32LE(&buf[2]);
        float pos_x  = Math_ReadF32LE(&buf[14]);
        float pos_y  = Math_ReadF32LE(&buf[18]);
        float wz     = Math_ReadF32LE(&buf[22]);
        if (!isfinite(zangle) || !isfinite(pos_x) || !isfinite(pos_y) || !isfinite(wz)) {
            dev->bad_cnt++;
            Odom_ShiftLeft(dev, 1);
            continue;
        }

        dev->good_cnt++;
        Odom_UpdatePose(dev, pos_x, pos_y, zangle, 0.0f, 0.0f, wz,
                        (uint16_t)(dev->good_cnt & 0xFFFFU), now_ms);
        Odom_ShiftLeft(dev, 28);
    }
}

static void Odom_UpdatePose(Odom_Dev *dev, float sx, float sy, float syaw,
                            float svx, float svy, float swz,
                            uint16_t seq, uint32_t now_ms)
{
    /* 1. 按轴映射配置转为车体标准坐标 (X前+, Y左+) */
    float bx  = (dev->axis.swap_xy ? sy  : sx)  * dev->axis.sign_x;
    float by  = (dev->axis.swap_xy ? sx  : sy)  * dev->axis.sign_y;
    float bvx = (dev->axis.swap_xy ? svy : svx) * dev->axis.sign_x;
    float bvy = (dev->axis.swap_xy ? svx : svy) * dev->axis.sign_y;
    float yaw = Math_Wrap180(syaw * dev->axis.sign_yaw);

    /* 2. Odom1 没直接给角速度，按相邻有效帧做带滤波的差分估算 */
    float wz = dev->pose.wz;
    if (dev->type == ODOM_OPS) {
        wz = swz * dev->axis.sign_yaw;
    } else if (!dev->has_raw) {
        dev->wz_ref_yaw = yaw;
        dev->wz_ref_ms = now_ms;
        wz = 0.0f;
    } else {
        uint32_t dt_ms = (uint32_t)(now_ms - dev->wz_ref_ms);
        if (dt_ms >= 5U && dt_ms <= 250U) {
            float est_wz = Math_Wrap180(yaw - dev->wz_ref_yaw) / ((float)dt_ms * 0.001f);
            dev->wz_ref_yaw = yaw;
            dev->wz_ref_ms = now_ms;
            wz = 0.4f * dev->pose.wz + 0.6f * est_wz;
        } else if (dt_ms > 250U) {
            dev->wz_ref_yaw = yaw;
            dev->wz_ref_ms = now_ms;
            wz = 0.0f;
        }
        /* dt < 5ms 时属于同批 DMA 解包，保留上次角速度防止被清零 */
    }

    dev->raw_x = bx;
    dev->raw_y = by;
    dev->raw_yaw = yaw;
    dev->has_raw = true;

    dev->pose.vx = bvx;
    dev->pose.vy = bvy;
    dev->pose.wz = wz;
    dev->pose.seq = seq;
    dev->pose.rx_ms = now_ms;
    dev->pose.valid = true;

    /* 3. 如果已完成发车零点对齐，把相对位移旋转投影到比赛场地坐标 */
    if (!dev->aligned) {
        dev->pose.x = bx;
        dev->pose.y = by;
        dev->pose.yaw = yaw;
        return;
    }

    float dsx = bx - dev->align_raw_x;
    float dsy = by - dev->align_raw_y;
    float s0 = Math_DegToRad(dev->align_raw_yaw);
    float d_fwd  =  cosf(s0) * dsx + sinf(s0) * dsy;
    float d_left = -sinf(s0) * dsx + cosf(s0) * dsy;

    float map_dx = 0.0f;
    float map_dy = 0.0f;
    Math_BodyToWorld(dev->align_map_yaw, d_fwd, d_left, &map_dx, &map_dy);

    dev->pose.x = dev->align_map_x + map_dx;
    dev->pose.y = dev->align_map_y + map_dy;
    dev->pose.yaw = Math_Wrap180(dev->align_map_yaw + (yaw - dev->align_raw_yaw));
}
