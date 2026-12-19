#include "Odom_Pos.h"

#include <math.h>
#include <string.h>

/*
 * ============================================================================
 * 里程计双协议帧格式示意图
 * ============================================================================
 * 1) Odom1_lite V2 协议 (921600 8N1)：
 *    +------+------+------+------+-----+---------------+--------+------+
 *    | 0xAA | 0x55 | 0x02 | type | len | payload[len]  | CRC16  | 0xA5 |
 *    +------+------+------+------+-----+---------------+--------+------+
 *     [0]    [1]    [2]    [3]    [4]   [5 .. 4+len]    小端2B   尾1B
 *    - CRC16 计算范围：buf[2] .. buf[4+len]（即 version/type/len/payload）
 *    - 遥测帧 (type=0x01, len=30)：
 *        pl[0..1]   seq (u16)           帧序号
 *        pl[2..5]   x   (i32, 0.01mm)   X 位移
 *        pl[6..9]   y   (i32, 0.01mm)   Y 位移
 *        pl[10..13] yaw (i32, 0.001deg) 航向角
 *        pl[14..17] vx  (i32, 0.001mm/s) X 速度
 *        pl[18..21] vy  (i32, 0.001mm/s) Y 速度
 *    - 应答帧 (type=0x11, len=8)：
 *        pl[0..1] seq | pl[2] cmd_id | pl[3] status | pl[4..7] value(u32)
 *
 * 2) 旧版 OPS-9 协议 (115200 8N1，固定 28 字节)：
 *    +------+------+--------+--------+--------+-------+-------+----+------+------+
 *    | 0x0D | 0x0A | zangle | xangle | yangle | pos_x | pos_y | wz | 0x0A | 0x0D |
 *    +------+------+--------+--------+--------+-------+-------+----+------+------+
 *     [0]    [1]    [2..5]   [6..9]   [10..13] [14..17][18..21][22..25] [26] [27]
 *    - 中间 6 个字段均为 IEEE-754 小端单精度 float（zangle/wz 单位 deg, deg/s；pos 单位 mm）
 * ============================================================================
 */

/* 对外可直接观察的位姿、速度与收包统计 */
float Odom_X = 0.0f, Odom_Y = 0.0f, Odom_Yaw = 0.0f;    // 世界坐标位姿 (mm, mm, deg)
float Odom_Vx = 0.0f, Odom_Vy = 0.0f, Odom_Wz = 0.0f;   // 车体速度与角速度 (mm/s, deg/s)
uint32_t Odom_RxMs = 0;                                  // 最近有效帧到达时间戳 (ms)
uint16_t Odom_Seq = 0;                                   // 最近遥测帧序号
bool Odom_Valid = false;                                 // 已收到有效帧标志
bool Odom_HasRaw = false;                                // 已收到原始位姿标志
uint32_t Odom_GoodCnt = 0;                               // 累计好帧数
uint32_t Odom_BadCnt = 0;                                // 累计错帧/丢字节数
Odom_Ack Odom_LastAck;                                   // 最近一次 V2 应答内容

/* 文件内私有状态（单实例内部缓冲与校零基准） */
static Odom_Type s_type = ODOM_ODOM1;                    // 当前选用的协议类型
static bool s_swap_xy = true;                            // 是否交换芯片 X/Y 轴
static float s_sign_x = 1.0f;                            // 车体前向 X 符号
static float s_sign_y = -1.0f;                           // 车体左向 Y 符号
static float s_sign_yaw = 1.0f;                          // 车体航向 Yaw 符号

static uint8_t s_rx_buf[72];                             // 滑动接收缓冲（足以容纳最大 64+8=72B 帧）
static uint16_t s_rx_len = 0;                            // 当前缓冲内有效字节数

static float s_raw_x = 0.0f, s_raw_y = 0.0f, s_raw_yaw = 0.0f; // 轴映射后的未对齐原始位姿
static float s_wz_ref_yaw = 0.0f;                        // Odom1 差分估角速度的参考航向
static uint32_t s_wz_ref_ms = 0;                         // Odom1 差分估角速度的参考时间戳

static bool s_aligned = false;                           // 是否已完成发车点软件对齐
static float s_align_raw_x = 0.0f, s_align_raw_y = 0.0f, s_align_raw_yaw = 0.0f; // 对齐瞬间原始位姿
static float s_align_map_x = 0.0f, s_align_map_y = 0.0f, s_align_map_yaw = 0.0f; // 对齐目标世界位姿

/* 内部辅助函数声明 */
static void ShiftLeft(uint16_t count);
static void ParseOdom1Stream(uint32_t now_ms);
static void ParseOpsStream(uint32_t now_ms);
static void UpdatePose(float sx, float sy, float syaw, float svx, float svy, float swz,
                       uint16_t seq, uint32_t now_ms);

/* ==================== 1. 对外接口 ==================== */

/**
  * 函    数：初始化里程计解析器
  * 参    数：type 协议类型（ODOM_ODOM1 或 ODOM_OPS）
  * 返 回 值：无
  * 说    明：清空接收缓冲、统计计数与对齐状态，并按模块类型设定默认轴向映射
  */
void Odom_Init(Odom_Type type)
{
    s_type = type;                                      // 记录当前协议类型
    if (type == ODOM_ODOM1) {
        /* Odom1_lite 原生 X+向右、Y+向前，交换并取反 Y 后转为车体 X前+、Y左+ */
        s_swap_xy = true;
        s_sign_x = 1.0f;
        s_sign_y = -1.0f;
        s_sign_yaw = 1.0f;
    } else {
        /* 旧版 OPS-9 使用 Car_Config.h 中标定的轴向参数 */
        s_swap_xy = (ODOM_SWAP_XY != 0);
        s_sign_x = ODOM_SIGN_X;
        s_sign_y = ODOM_SIGN_Y;
        s_sign_yaw = ODOM_SIGN_YAW;
    }

    /* 清空内部解析与差分参考状态 */
    s_rx_len = 0;
    s_raw_x = s_raw_y = s_raw_yaw = 0.0f;
    s_wz_ref_yaw = 0.0f;
    s_wz_ref_ms = 0;
    s_aligned = false;

    /* 清空对外可见位姿、速度与统计量 */
    Odom_X = Odom_Y = Odom_Yaw = 0.0f;
    Odom_Vx = Odom_Vy = Odom_Wz = 0.0f;
    Odom_RxMs = 0;
    Odom_Seq = 0;
    Odom_Valid = false;
    Odom_HasRaw = false;
    Odom_GoodCnt = 0;
    Odom_BadCnt = 0;
    memset(&Odom_LastAck, 0, sizeof(Odom_LastAck));     // 清零上次应答记录
}

/**
  * 函    数：自定义定位轴向映射
  * 参    数：swap_xy 是否交换 X/Y；sign_x/sign_y/sign_yaw 各轴方向符号
  * 返 回 值：无
  */
void Odom_SetAxis(bool swap_xy, float sign_x, float sign_y, float sign_yaw)
{
    s_swap_xy = swap_xy;                                // 是否交换原始 X/Y 轴
    s_sign_x = sign_x;                                  // 设置前向 X 轴极性
    s_sign_y = sign_y;                                  // 设置左向 Y 轴极性
    s_sign_yaw = sign_yaw;                              // 设置航向角极性
}

/**
  * 函    数：向解析器喂入原始字节流
  * 参    数：data 字节数组指针；len 字节数；now_ms 当前系统时间 (ms)
  * 返 回 值：无
  * 说    明：逐字节压入滑动缓冲，若缓冲满则丢弃最老字节并记一次错包计数
  */
void Odom_FeedBytes(const uint8_t *data, uint16_t len, uint32_t now_ms)
{
    if (data == NULL || len == 0) {                     // 空输入或零长度直接返回
        return;
    }
    for (uint16_t i = 0; i < len; i++) {
        if (s_rx_len >= sizeof(s_rx_buf)) {             // 缓冲已满，挤出队首最老字节防止卡死
            Odom_BadCnt++;
            ShiftLeft(1);
        }
        s_rx_buf[s_rx_len++] = data[i];                 // 追加新接收到的字节

        if (s_type == ODOM_OPS) {                       // 按当前协议分发解帧
            ParseOpsStream(now_ms);
        } else {
            ParseOdom1Stream(now_ms);
        }
    }
}

/**
  * 函    数：软件对齐发车零点
  * 参    数：map_x/map_y 当前车中心在地图中的世界坐标 (mm)；map_yaw 当前车头朝向 (deg)
  * 返 回 值：true=对齐成功；false=还未收到首帧原始数据
  * 说    明：无需向里程计发清零指令，直接记录基准位姿并在后续帧做相对旋转平移
  */
bool Odom_AlignZero(float map_x, float map_y, float map_yaw)
{
    if (!Odom_HasRaw) {                                 // 没有原始位姿时不能锁基准
        return false;
    }
    /* 保存当前原始位姿作为局部原点参考 */
    s_align_raw_x = s_raw_x;
    s_align_raw_y = s_raw_y;
    s_align_raw_yaw = s_raw_yaw;
    /* 保存发车点对应的世界坐标与航向 */
    s_align_map_x = map_x;
    s_align_map_y = map_y;
    s_align_map_yaw = Math_Wrap180(map_yaw);
    s_aligned = true;                                   // 激活软件坐标对齐

    /* 立即将当前对外位姿更新为对齐值 */
    Odom_X = map_x;
    Odom_Y = map_y;
    Odom_Yaw = s_align_map_yaw;
    return true;
}

/**
  * 函    数：判断里程计是否在线且未超时
  * 参    数：now_ms 当前系统时间 (ms)；timeout_ms 超时阈值 (ms)
  * 返 回 值：true=在线可用；false=无数据或已断链超时
  */
bool Odom_IsOnline(uint32_t now_ms, uint32_t timeout_ms)
{
    if (!Odom_Valid) {                                  // 从未收到过好帧则视为离线
        return false;
    }
    /* 使用无符号减法避免系统时间戳回绕误判 */
    if (timeout_ms > 0U && (uint32_t)(now_ms - Odom_RxMs) > timeout_ms) {
        return false;
    }
    return true;
}

/**
  * 函    数：计算 CRC16-CCITT 校验码
  * 参    数：data 待校验数据首地址；len 数据长度
  * 返 回 值：16 位 CRC16 结果（多项式 0x1021，初值 0xFFFF）
  */
uint16_t Odom_CalcCrc16(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFFU;                             // CCITT 标准初值
    if (data == NULL) {
        return crc;
    }
    for (uint16_t i = 0; i < len; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);      // 当前字节异或到 CRC 高 8 位
        for (uint8_t bit = 0; bit < 8; bit++) {         // 逐位左移并按最高位决定是否异或多项式
            if ((crc & 0x8000U) != 0U) {
                crc = (uint16_t)((crc << 1) ^ 0x1021U);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

/**
  * 函    数：构造 Odom1_lite V2 下行控制命令帧
  * 参    数：seq 序号；cmd_id 命令字；value 32 位参数；out 输出缓冲（至少 15 字节）
  * 返 回 值：帧总字节数（固定 15，空指针返回 0）
  */
uint16_t Odom_MakeCmd(uint16_t seq, uint8_t cmd_id, uint32_t value, uint8_t out[15])
{
    if (out == NULL) {
        return 0;
    }
    out[0] = 0xAA;                                      // 帧头字节 1
    out[1] = 0x55;                                      // 帧头字节 2
    out[2] = 0x02;                                      // 协议版本号 V2
    out[3] = 0x10;                                      // 帧类型：下行控制命令
    out[4] = 7;                                         // 载荷长度：seq(2)+cmd(1)+value(4)=7
    Math_WriteU16LE(&out[5], seq);                      // 写入 16 位命令序号
    out[7] = cmd_id;                                    // 写入命令字
    Math_WriteU32LE(&out[8], value);                    // 写入 32 位命令参数
    Math_WriteU16LE(&out[12], Odom_CalcCrc16(&out[2], 10)); // 对 out[2..11] 计算 CRC16 并小端写入
    out[14] = 0xA5;                                     // 固定帧尾
    return 15;
}

/* ==================== 2. 内部解帧与坐标换算 ==================== */

/**
  * 函    数：滑动缓冲左移丢弃已消费字节
  * 参    数：count 要丢弃的前部字节数
  * 返 回 值：无
  */
static void ShiftLeft(uint16_t count)
{
    if (count == 0 || count >= s_rx_len) {              // 丢弃量覆满缓冲时直接清零长度
        s_rx_len = 0;
        return;
    }
    memmove(s_rx_buf, &s_rx_buf[count], (size_t)(s_rx_len - count)); // 搬移剩余未解析字节
    s_rx_len = (uint16_t)(s_rx_len - count);            // 更新有效字节计数
}

/**
  * 函    数：解析 Odom1_lite V2 字节流
  * 参    数：now_ms 当前系统时间 (ms)
  * 返 回 值：无
  */
static void ParseOdom1Stream(uint32_t now_ms)
{
    while (s_rx_len > 0) {
        /* 1. 对齐帧头 0xAA 0x55 */
        if (s_rx_buf[0] != 0xAA) {
            ShiftLeft(1);                               // 非帧头字节逐个滑掉
            continue;
        }
        if (s_rx_len >= 2 && s_rx_buf[1] != 0x55) {
            ShiftLeft(1);                               // 第二字节不匹配则重新对齐
            continue;
        }
        if (s_rx_len < 5) {                             // 尚未收齐头部 5 字节，等待后续数据
            break;
        }

        /* 2. 校验版本号、载荷长度和帧尾 0xA5 */
        uint8_t pl_len = s_rx_buf[4];                   // 载荷长度字段
        uint16_t total_len = (uint16_t)pl_len + 8;      // 总长 = 头5B + 载荷 + CRC2B + 尾1B
        if (s_rx_buf[2] != 0x02 || pl_len > 64 || total_len > sizeof(s_rx_buf)) {
            Odom_BadCnt++;                              // 非法版本或超长帧记错并重新找头
            ShiftLeft(1);
            continue;
        }
        if (s_rx_len < total_len) {                     // 整帧尚未收齐，等待下一批字节
            break;
        }
        if (s_rx_buf[total_len - 1] != 0xA5) {
            Odom_BadCnt++;                              // 帧尾不是 0xA5，丢弃首字节重新同步
            ShiftLeft(1);
            continue;
        }

        /* 3. 校验 CRC16 */
        uint16_t calc_crc = Odom_CalcCrc16(&s_rx_buf[2], (uint16_t)(3 + pl_len));
        uint16_t frame_crc = Math_ReadU16LE(&s_rx_buf[5 + pl_len]);
        if (calc_crc != frame_crc) {
            Odom_BadCnt++;                              // CRC 不一致，说明传输有误码
            ShiftLeft(1);
            continue;
        }

        /* 4. 分发遥测帧 (0x01) 或应答帧 (0x11) */
        Odom_GoodCnt++;
        uint8_t ftype = s_rx_buf[3];                    // 帧类型字段
        const uint8_t *pl = &s_rx_buf[5];               // 指向载荷首字节
        if (ftype == 0x01 && pl_len == 30) {
            uint16_t seq = Math_ReadU16LE(&pl[0]);                  // 帧序号
            float x   = (float)Math_ReadI32LE(&pl[2])  * 0.01f;     // 0.01mm -> mm
            float y   = (float)Math_ReadI32LE(&pl[6])  * 0.01f;     // 0.01mm -> mm
            float yaw = (float)Math_ReadI32LE(&pl[10]) * 0.001f;    // 0.001deg -> deg
            float vx  = (float)Math_ReadI32LE(&pl[14]) * 0.001f;    // 0.001mm/s -> mm/s
            float vy  = (float)Math_ReadI32LE(&pl[18]) * 0.001f;    // 0.001mm/s -> mm/s
            UpdatePose(x, y, yaw, vx, vy, 0.0f, seq, now_ms);       // 更新位姿与软件校零结果
        } else if (ftype == 0x11 && pl_len == 8) {
            Odom_LastAck.seq      = Math_ReadU16LE(&pl[0]);         // 应答对应序号
            Odom_LastAck.cmd_id   = pl[2];                          // 应答命令字
            Odom_LastAck.status   = pl[3];                          // 执行状态码
            Odom_LastAck.value    = Math_ReadU32LE(&pl[4]);         // 返回值
            Odom_LastAck.received = true;                           // 置位收到应答标志
        }
        ShiftLeft(total_len);                           // 整帧消费完毕，移出缓冲
    }
}

/**
  * 函    数：解析旧版 OPS-9 字节流（固定 28 字节浮点帧）
  * 参    数：now_ms 当前系统时间 (ms)
  * 返 回 值：无
  */
static void ParseOpsStream(uint32_t now_ms)
{
    while (s_rx_len > 0) {
        /* 1. 对齐帧头 0x0D 0x0A */
        if (s_rx_buf[0] != 0x0D) {
            ShiftLeft(1);
            continue;
        }
        if (s_rx_len >= 2 && s_rx_buf[1] != 0x0A) {
            ShiftLeft(1);
            continue;
        }
        if (s_rx_len < 28) {                            // 未收满 28 字节则等待
            break;
        }
        /* 2. 校验帧尾 0x0A 0x0D */
        if (s_rx_buf[26] != 0x0A || s_rx_buf[27] != 0x0D) {
            Odom_BadCnt++;
            ShiftLeft(1);
            continue;
        }

        /* 3. 提取小端单精度浮点字段并防 NaN / Inf 脏数据 */
        float zangle = Math_ReadF32LE(&s_rx_buf[2]);    // 偏航角 (deg)
        float pos_x  = Math_ReadF32LE(&s_rx_buf[14]);   // X 坐标 (mm)
        float pos_y  = Math_ReadF32LE(&s_rx_buf[18]);   // Y 坐标 (mm)
        float wz     = Math_ReadF32LE(&s_rx_buf[22]);   // Z 轴角速度 (deg/s)
        if (!isfinite(zangle) || !isfinite(pos_x) || !isfinite(pos_y) || !isfinite(wz)) {
            Odom_BadCnt++;                              // 出现非有限数说明帧错位或受干扰
            ShiftLeft(1);
            continue;
        }

        /* 4. 更新位姿（OPS 无独立线速度字段，传入 0） */
        Odom_GoodCnt++;
        UpdatePose(pos_x, pos_y, zangle, 0.0f, 0.0f, wz,
                   (uint16_t)(Odom_GoodCnt & 0xFFFFU), now_ms);
        ShiftLeft(28);                                  // 整帧 28 字节移出缓冲
    }
}

/**
  * 函    数：轴向映射、角速度估算与软件零点对齐更新
  * 参    数：sx/sy/syaw 传感器坐标与航向；svx/svy/swz 传感器速度与角速度；seq 序号；now_ms 时间戳
  * 返 回 值：无
  */
static void UpdatePose(float sx, float sy, float syaw, float svx, float svy, float swz,
                       uint16_t seq, uint32_t now_ms)
{
    /* 1. 将传感器原生坐标轴映射为统一的车体局部系 (X前+, Y左+, Yaw逆时针+) */
    float bx  = (s_swap_xy ? sy  : sx)  * s_sign_x;
    float by  = (s_swap_xy ? sx  : sy)  * s_sign_y;
    float bvx = (s_swap_xy ? svy : svx) * s_sign_x;
    float bvy = (s_swap_xy ? svx : svy) * s_sign_y;
    float yaw = Math_Wrap180(syaw * s_sign_yaw);

    /* 2. 计算角速度 wz：OPS 直接取帧内字段；Odom1 通过航向差分加低通滤波估算 */
    float wz = Odom_Wz;                                 // 默认保持上次值，防同批解包清零
    if (s_type == ODOM_OPS) {
        wz = swz * s_sign_yaw;                          // OPS 角速度随航向极性翻转
    } else if (!Odom_HasRaw) {
        /* 首帧仅建立差分参考点，角速度置 0 */
        s_wz_ref_yaw = yaw;
        s_wz_ref_ms = now_ms;
        wz = 0.0f;
    } else {
        uint32_t dt_ms = (uint32_t)(now_ms - s_wz_ref_ms);
        if (dt_ms >= 5U && dt_ms <= 250U) {
            /* 有效时间窗口内做最短角差差分，并做 0.4/0.6 一阶指数平滑 */
            float est_wz = Math_Wrap180(yaw - s_wz_ref_yaw) / ((float)dt_ms * 0.001f);
            s_wz_ref_yaw = yaw;
            s_wz_ref_ms = now_ms;
            wz = 0.4f * Odom_Wz + 0.6f * est_wz;
        } else if (dt_ms > 250U) {
            /* 长时间断帧后重置参考点，避免跨时段跳变产生虚假角速度 */
            s_wz_ref_yaw = yaw;
            s_wz_ref_ms = now_ms;
            wz = 0.0f;
        }
        /* dt < 5ms 属于同一批 DMA 搬运解出的多帧，保留上次角速度防止误清零 */
    }

    /* 3. 缓存最新原始位姿与通信元数据 */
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

    /* 未执行发车对齐前，对外直接输出原始轴向坐标便于手推校准符号 */
    if (!s_aligned) {
        Odom_X = bx;
        Odom_Y = by;
        Odom_Yaw = yaw;
        return;
    }

    /* 4. 将相对于对齐瞬间的位移投影到对齐时的车体前/左方向 */
    float dsx = bx - s_align_raw_x;
    float dsy = by - s_align_raw_y;
    float s0 = Math_DegToRad(s_align_raw_yaw);
    float d_fwd  =  cosf(s0) * dsx + sinf(s0) * dsy;    // 沿发车车头方向位移
    float d_left = -sinf(s0) * dsx + cosf(s0) * dsy;    // 沿发车左侧方向位移

    /* 5. 再按发车点在地图中的朝向旋回世界坐标系，叠加发车点坐标 */
    float map_dx = 0.0f, map_dy = 0.0f;
    Math_BodyToWorld(s_align_map_yaw, d_fwd, d_left, &map_dx, &map_dy);

    Odom_X = s_align_map_x + map_dx;                    // 输出世界 X (mm)
    Odom_Y = s_align_map_y + map_dy;                    // 输出世界 Y (mm)
    Odom_Yaw = Math_Wrap180(s_align_map_yaw + (yaw - s_align_raw_yaw)); // 输出世界航向 (deg)
}
