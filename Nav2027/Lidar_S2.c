#include "Lidar_S2.h"

#include <math.h>
#include <string.h>

#include "Map_Plan.h"

/*
 * ============================================================================
 * 思岚 RPLIDAR S2 串口帧格式说明 (1Mbps 8N1)
 * ============================================================================
 * 1) 7 字节应答描述符：
 *    +------+------+----------------------+-------+
 *    | 0xA5 | 0x5A | pkt_len (低30位小端) | dtype |
 *    +------+------+----------------------+-------+
 *     [0]    [1]    [2..5]                 [6]
 *    - dtype=0x85, pkt_len=84 -> Express DenseBoost 高速包
 *    - dtype=0x81, pkt_len=5  -> Standard 标准扫描包
 *
 * 2) 84 字节 DenseBoost 高速包：
 *    +-----------+-----------+-----------+------------+-------------------+
 *    | 0xA|chkLo | 0x5|chkHi | ang_q6 Lo | S|ang_q6Hi | 40 x uint16 距离  |
 *    +-----------+-----------+-----------+------------+-------------------+
 *     [0]         [1]         [2]         [3]          [4..83] (单位 mm)
 *    - chk = buf[2] ^ buf[3] ^ ... ^ buf[83]
 *    - S = buf[3] bit7，置 1 表示新扫描开始；ang_deg = ang_q6 / 64.0
 *    - 第 k 点角度在“上一包起始角”与“当前包起始角”间线性插值
 *
 * 3) 5 字节 Standard 标准包：
 *    +-----------+-----------+-----------+-------------------+
 *    | Q | !S |S | angLo | C | angHi     | dist_q2 (小端u16) |
 *    +-----------+-----------+-----------+-------------------+
 *     [0]         [1]         [2]         [3..4]
 *    - 校验条件：!S == (S ^ 1) 且 C == 1
 *    - ang_deg = ((buf[1]>>1) | (buf[2]<<7)) / 64.0；dist_mm = dist_q2 / 4.0
 * ============================================================================
 */

/* 对外可见的扫障状态、结果与包统计 */
Lidar_State Lidar_CurState = LIDAR_IDLE;            // 当前扫障状态机状态
int32_t Lidar_ObsGrids[MAP_GRID_NUM];               // 锁定出的障碍格编号 (0~24)
int32_t Lidar_ObsCnt = 0;                           // 锁定出的障碍格总数
uint16_t Lidar_GridVotes[MAP_GRID_NUM];             // 各方格累计获得的有效票数
uint32_t Lidar_GoodPkt = 0;                         // 好包计数
uint32_t Lidar_BadPkt = 0;                          // 错包/丢字节计数

/* 文件内私有状态 */
static uint8_t s_zone = START_ZONE_1;               // 当前发车启停区编号 (1/2)
static float s_car_x = ZONE1_INIT_X;                // 发车点车中心世界 X (mm)
static float s_car_y = ZONE1_INIT_Y;                // 发车点车中心世界 Y (mm)
static float s_car_yaw = 0.0f;                      // 发车点车体朝向 (deg)
static float s_off_x = LIDAR_OFFSET_X;              // 雷达中心前向安装偏置 (mm)
static float s_off_y = LIDAR_OFFSET_Y;              // 雷达中心左向安装偏置 (mm)
static float s_off_yaw = LIDAR_OFFSET_YAW;          // 雷达 0 度角相对车头偏角 (deg)
static uint32_t s_start_ms = 0;                     // 本轮扫障启动时间戳 (ms)

static uint8_t s_rx_buf[84];                        // 解包滑动缓冲（按最大包 84B 开辟）
static uint16_t s_rx_len = 0;                       // 当前缓冲内有效字节数
static uint8_t s_prev_pkt[84];                      // Dense 模式下缓存的上一包（用于角度插值）
static bool s_has_prev_pkt = false;                 // 是否已缓存上一包 Dense 数据
static float s_prev_angle = 0.0f;                   // 上一包 Dense 的起始角度 (deg)
static float s_last_std_angle = 0.0f;               // Std 模式上一有效点角度 (deg，用于回绕判圈)
static bool s_has_std_angle = false;                // Std 模式是否已有历史角度

static bool s_warmup_done = false;                  // 是否已丢弃刚启扫的首个不完整圈
static uint16_t s_rev_cnt = 0;                      // 已统计完的完整圈数
static uint32_t s_rev_pts = 0;                      // 当前圈内落入有效区的总点数
static uint16_t s_rev_hits[MAP_GRID_NUM];           // 当前圈各方格命中点数

/* 内部辅助函数声明 */
static void ShiftLeft(uint16_t count);
static void VotePoint(float angle_deg, float dist_mm);
static void FinishOneRev(void);
static int ParseDesc(void);
static int ParseDense(void);
static int ParseStd(void);

/* ==================== 1. 主要对外接口 ==================== */

/**
  * 函    数：初始化雷达扫障模块
  * 参    数：start_zone 发车区 (START_ZONE_1/2)；now_ms 当前系统时间 (ms)
  * 返 回 值：无
  */
void Lidar_Init(uint8_t start_zone, uint32_t now_ms)
{
    /* 按发车区设置静止扫障时的车体中心坐标 */
    s_zone = (start_zone == START_ZONE_2) ? START_ZONE_2 : START_ZONE_1;
    if (s_zone == START_ZONE_2) {
        s_car_x = ZONE2_INIT_X;
        s_car_y = ZONE2_INIT_Y;
    } else {
        s_car_x = ZONE1_INIT_X;
        s_car_y = ZONE1_INIT_Y;
    }
    s_car_yaw = (float)START_YAW_DEG;               // 读取编译宏指定的摆车朝向
    s_off_x = LIDAR_OFFSET_X;                       // 加载默认雷达安装偏置
    s_off_y = LIDAR_OFFSET_Y;
    s_off_yaw = LIDAR_OFFSET_YAW;
    s_start_ms = now_ms;                            // 记录扫障计时起点

    /* 清零接收缓冲、上一包缓存与圈数统计 */
    s_rx_len = 0;
    s_has_prev_pkt = false;
    s_prev_angle = 0.0f;
    s_last_std_angle = 0.0f;
    s_has_std_angle = false;
    s_warmup_done = false;
    s_rev_cnt = 0;
    s_rev_pts = 0;

    memset(s_rev_hits, 0, sizeof(s_rev_hits));      // 清空单圈命中表
    memset(Lidar_GridVotes, 0, sizeof(Lidar_GridVotes)); // 清空多圈票数表
    memset(Lidar_ObsGrids, 0, sizeof(Lidar_ObsGrids));   // 清空最终障碍格列表
    Lidar_ObsCnt = 0;
    Lidar_GoodPkt = 0;
    Lidar_BadPkt = 0;
    Lidar_CurState = LIDAR_WAIT_DESC;               // 进入等待 7 字节应答头状态
}

/**
  * 函    数：设置雷达安装偏置与发车朝向
  * 参    数：car_yaw 车体航向；off_x/off_y 雷达偏置 (mm)；off_yaw 雷达偏角 (deg)
  * 返 回 值：无
  */
void Lidar_SetMount(float car_yaw, float off_x, float off_y, float off_yaw)
{
    s_car_yaw = car_yaw;                            // 覆盖车体世界朝向
    s_off_x = off_x;                                // 覆盖前后安装偏置
    s_off_y = off_y;                                // 覆盖左右安装偏置
    s_off_yaw = off_yaw;                            // 覆盖航向安装偏角
}

/**
  * 函    数：喂入雷达串口字节流并驱动状态机解包
  * 参    数：data 字节指针；len 字节数；now_ms 当前时间戳（保留接口）
  * 返 回 值：无
  */
void Lidar_FeedBytes(const uint8_t *data, uint16_t len, uint32_t now_ms)
{
    (void)now_ms;
    if (data == NULL || len == 0) {
        return;
    }
    /* 未启动、已完成或已出错/超时，直接忽略后续字节 */
    if (Lidar_CurState == LIDAR_IDLE || Lidar_CurState == LIDAR_DONE ||
        Lidar_CurState == LIDAR_TIMEOUT || Lidar_CurState == LIDAR_ERROR) {
        return;
    }

    for (uint16_t i = 0; i < len; i++) {
        if (s_rx_len >= sizeof(s_rx_buf)) {         // 缓冲满时挤掉最老字节并计错
            Lidar_BadPkt++;
            ShiftLeft(1);
        }
        s_rx_buf[s_rx_len++] = data[i];             // 追加新字节

        /* 内层循环反复解包：0=字节不足等待，1=继续解，2=扫障完成立即退出 */
        while (s_rx_len > 0) {
            int ret = 0;
            if (Lidar_CurState == LIDAR_WAIT_DESC) {
                ret = ParseDesc();                  // 解 7 字节应答描述符
            } else if (Lidar_CurState == LIDAR_RUN_DENSE) {
                ret = ParseDense();                 // 解 84 字节高速包
            } else if (Lidar_CurState == LIDAR_RUN_STD) {
                ret = ParseStd();                   // 解 5 字节标准包
            }
            if (ret == 0) {
                break;                              // 数据未收够，等待下一字节
            }
            if (ret == 2) {
                return;                             // 已锁定障碍格，立刻停止解析
            }
        }
    }
}

/**
  * 函    数：检查雷达扫障是否超时
  * 参    数：now_ms 当前系统时间 (ms)
  * 返 回 值：无
  */
void Lidar_CheckTimeout(uint32_t now_ms)
{
    if (Lidar_CurState == LIDAR_WAIT_DESC ||
        Lidar_CurState == LIDAR_RUN_STD ||
        Lidar_CurState == LIDAR_RUN_DENSE) {
        /* 仅在运行/等待态检查超时，超过 LIDAR_TIMEOUT_MS 后供上层降级无障发车 */
        if ((uint32_t)(now_ms - s_start_ms) >= LIDAR_TIMEOUT_MS) {
            Lidar_CurState = LIDAR_TIMEOUT;
        }
    }
}

/**
  * 函    数：判断扫障是否完成
  * 参    数：无
  * 返 回 值：true=已完成并锁定障碍格；false=否
  */
bool Lidar_IsDone(void)
{
    return Lidar_CurState == LIDAR_DONE;
}

/**
  * 函    数：判断扫障是否超时或出错
  * 参    数：无
  * 返 回 值：true=超时或异常；false=正常
  */
bool Lidar_HasError(void)
{
    return (Lidar_CurState == LIDAR_TIMEOUT || Lidar_CurState == LIDAR_ERROR);
}

/* ==================== 2. 指令帧构造 ==================== */

/**
  * 函    数：构造停止扫描指令
  * 参    数：out 输出缓冲（至少 2 字节）
  * 返 回 值：2
  */
uint16_t Lidar_MakeStopCmd(uint8_t out[2])
{
    out[0] = 0xA5; out[1] = 0x25;                   // 思岚 STOP 命令字
    return 2;
}

/**
  * 函    数：构造软复位指令
  * 参    数：out 输出缓冲（至少 2 字节）
  * 返 回 值：2
  */
uint16_t Lidar_MakeResetCmd(uint8_t out[2])
{
    out[0] = 0xA5; out[1] = 0x40;                   // 思岚 RESET 命令字
    return 2;
}

/**
  * 函    数：构造标准 5 字节扫描指令
  * 参    数：out 输出缓冲（至少 2 字节）
  * 返 回 值：2
  */
uint16_t Lidar_MakeStdScanCmd(uint8_t out[2])
{
    out[0] = 0xA5; out[1] = 0x20;                   // 思岚 SCAN 命令字
    return 2;
}

/**
  * 函    数：构造 DenseBoost 84 字节高速扫描指令
  * 参    数：out 输出缓冲（至少 9 字节）
  * 返 回 值：9
  */
uint16_t Lidar_MakeDenseScanCmd(uint8_t out[9])
{
    /* 0xA5 0x82 len=5 payload={0,0,0,0,0} checksum=0x22（Express Scan 标准模式） */
    static const uint8_t cmd[9] = {0xA5, 0x82, 0x05, 0, 0, 0, 0, 0, 0x22};
    memcpy(out, cmd, sizeof(cmd));
    return 9;
}

/**
  * 函    数：构造雷达电机转速设定指令
  * 参    数：rpm 目标转速 (RPM)；out 输出缓冲（至少 6 字节）
  * 返 回 值：6
  */
uint16_t Lidar_MakeMotorCmd(uint16_t rpm, uint8_t out[6])
{
    out[0] = 0xA5;                                  // 同步起始字节
    out[1] = 0xA8;                                  // SET_MOTOR_SPEED 命令字
    out[2] = 0x02;                                  // 载荷长度：2 字节 RPM
    Math_WriteU16LE(&out[3], rpm);                  // 小端写入转速值
    uint8_t chk = 0;                                // 计算前 5 字节逐字节异或校验
    for (uint16_t i = 0; i < 5; i++) {
        chk ^= out[i];
    }
    out[5] = chk;                                   // 写入校验字节
    return 6;
}

/* ==================== 3. 内部投影、投票与解帧 ==================== */

/**
  * 函    数：滑动缓冲左移
  * 参    数：count 需要丢弃的前部字节数
  * 返 回 值：无
  */
static void ShiftLeft(uint16_t count)
{
    /* 附加 sizeof 边界保护，规避 GCC -O2 -Werror=array-bounds 静态误报 */
    if (count == 0 || count >= s_rx_len || count >= (uint16_t)sizeof(s_rx_buf)) {
        s_rx_len = 0;
        return;
    }
    memmove(s_rx_buf, &s_rx_buf[count], (size_t)(s_rx_len - count)); // 剩余字节左移对齐下标 0
    s_rx_len = (uint16_t)(s_rx_len - count);
}

/**
  * 函    数：将单个极坐标激光点投影到场地 5x5 栅格并计数
  * 参    数：angle_deg 雷达原始扫描角 (deg)；dist_mm 测距值 (mm)
  * 返 回 值：无
  */
static void VotePoint(float angle_deg, float dist_mm)
{
    /* 1. 过滤无效量程与超远杂散回波 */
    if (dist_mm < LIDAR_MIN_DIST || dist_mm > LIDAR_MAX_DIST) {
        return;
    }

    /* 2. 计算雷达中心相对车体中心的世界坐标偏移 */
    float mdx = 0.0f, mdy = 0.0f;
    Math_BodyToWorld(s_car_yaw, s_off_x, s_off_y, &mdx, &mdy);

    /* 3. 将激光射线从雷达极坐标旋到场地世界坐标系 */
    float ray_yaw = s_car_yaw + s_off_yaw + LIDAR_ANGLE_SIGN * angle_deg;
    float rdx = 0.0f, rdy = 0.0f;
    Math_BodyToWorld(ray_yaw, dist_mm, 0.0f, &rdx, &rdy);

    float wx = s_car_x + mdx + rdx;                 // 激光命中点世界 X (mm)
    float wy = s_car_y + mdy + rdy;                 // 激光命中点世界 Y (mm)

    /* 4. 屏蔽四周场地围墙、三个固定工位台边缘与自身车体包络 */
    if (wx < LIDAR_WALL_MARGIN || wx > (MAP_SIZE_MM - LIDAR_WALL_MARGIN) ||
        wy < LIDAR_WALL_MARGIN || wy > (MAP_SIZE_MM - LIDAR_WALL_MARGIN)) {
        return;                                     // 靠近围墙，丢弃
    }
    if (wy < 130.0f && wx > 920.0f && wx < 1480.0f) return;                 // 屏蔽原料转盘边缘
    if (wy > (MAP_SIZE_MM - 170.0f) && wx > 890.0f && wx < 1510.0f) return; // 屏蔽粗加工台边缘
    if (wx > (MAP_SIZE_MM - 170.0f) && wy > 890.0f && wy < 1510.0f) return; // 屏蔽暂存台边缘
    if (fabsf(wx - s_car_x) < 190.0f && fabsf(wy - s_car_y) < 190.0f) return; // 屏蔽车体自身反射

    /* 5. 按内缩边缘查 5x5 蛇形栅格号，并排除车体所在发车格 */
    int32_t gid = Map_XYToGrid(wx, wy, LIDAR_CELL_MARGIN);
    int32_t self_gid = (s_zone == START_ZONE_2) ? 0 : 4;    // 2区在格0，1区在格4
    if (gid < 0 || gid >= MAP_GRID_NUM || gid == self_gid) {
        return;
    }

    /* 6. 预热圈结束后累加本圈该格命中点数 */
    if (s_warmup_done && s_rev_hits[gid] < 65535U) {
        s_rev_hits[gid]++;
    }
    s_rev_pts++;                                    // 统计当前圈内总有效点
}

/**
  * 函    数：结算一圈扫描并对各方格计票
  * 参    数：无
  * 返 回 值：无
  */
static void FinishOneRev(void)
{
    /* 第 0 圈常为启动瞬间的不完整半圈，直接丢弃作为预热 */
    if (!s_warmup_done) {
        s_warmup_done = true;
        memset(s_rev_hits, 0, sizeof(s_rev_hits));
        s_rev_pts = 0;
        return;
    }

    /* 某格在本圈内命中 >= LIDAR_MIN_PTS_REV 个点才记 1 票，然后清零进入下一圈 */
    for (int g = 0; g < MAP_GRID_NUM; g++) {
        if (s_rev_hits[g] >= LIDAR_MIN_PTS_REV) {
            Lidar_GridVotes[g]++;
        }
        s_rev_hits[g] = 0;
    }
    s_rev_pts = 0;
    s_rev_cnt++;

    /* 达到目标采样圈数后，按票数阈值锁定最终障碍格列表并置位 DONE */
    if (s_rev_cnt >= LIDAR_TARGET_REVS) {
        int32_t locked = 0;
        for (int g = 0; g < MAP_GRID_NUM; g++) {
            if (Lidar_GridVotes[g] >= LIDAR_MIN_VOTE_REVS) {
                Lidar_ObsGrids[locked++] = g;       // 写入锁定出的障碍格编号
            }
        }
        Lidar_ObsCnt = locked;                      // 更新障碍格总数
        Lidar_CurState = LIDAR_DONE;                // 标记扫障完成
    }
}

/**
  * 函    数：解析 7 字节扫描应答描述符
  * 参    数：无
  * 返 回 值：0=字节不足等待，1=继续解析
  */
static int ParseDesc(void)
{
    if (s_rx_buf[0] != 0xA5) { ShiftLeft(1); return 1; }                // 对齐首字节 0xA5
    if (s_rx_len >= 2 && s_rx_buf[1] != 0x5A) { ShiftLeft(1); return 1; } // 对齐次字节 0x5A
    if (s_rx_len < 7) return 0;                                         // 未满 7 字节等待

    /* 提取低 30 位载荷长度（bit30~31 为发送模式标志）与数据类型字节 */
    uint32_t pkt_len = (uint32_t)s_rx_buf[2] | ((uint32_t)s_rx_buf[3] << 8) |
                       ((uint32_t)s_rx_buf[4] << 16) | ((uint32_t)(s_rx_buf[5] & 0x3FU) << 24);
    uint8_t dtype = s_rx_buf[6];

    if (dtype == 0x85 && pkt_len == 84) {           // 匹配 Express DenseBoost 84B 包
        Lidar_CurState = LIDAR_RUN_DENSE;
        ShiftLeft(7);
        return 1;
    }
    if (dtype == 0x81 && pkt_len == 5) {            // 匹配 Standard 5B 包
        Lidar_CurState = LIDAR_RUN_STD;
        ShiftLeft(7);
        return 1;
    }
    Lidar_BadPkt++;                                 // 不认识的描述符，计错后滑掉 1 字节重对齐
    ShiftLeft(1);
    return 1;
}

/**
  * 函    数：解析 84 字节 DenseBoost 高速扫描包
  * 参    数：无
  * 返 回 值：0=字节不足，1=继续解析，2=扫障完成立即退出
  */
static int ParseDense(void)
{
    /* 1. 校验包头高 4 位同步标志 0xA / 0x5 */
    if ((s_rx_buf[0] >> 4) != 0x0A) { Lidar_BadPkt++; ShiftLeft(1); return 1; }
    if (s_rx_len >= 2 && (s_rx_buf[1] >> 4) != 0x05) { Lidar_BadPkt++; ShiftLeft(1); return 1; }
    if (s_rx_len < 84) return 0;                                        // 未收齐 84 字节等待

    /* 2. 校验 8 位异或校验和（拆分在 buf[0] 低 4 位与 buf[1] 低 4 位） */
    uint8_t expect_chk = (uint8_t)((s_rx_buf[0] & 0x0FU) | ((s_rx_buf[1] & 0x0FU) << 4));
    uint8_t calc_chk = 0;
    for (uint16_t i = 2; i < 84; i++) {
        calc_chk ^= s_rx_buf[i];
    }
    if (calc_chk != expect_chk) {
        Lidar_BadPkt++;                             // 校验失败，滑掉首字节重新找同步
        ShiftLeft(1);
        return 1;
    }

    /* 3. 提取本包新圈标志与 Q6 起始角度 */
    bool is_new_scan = (s_rx_buf[3] & 0x80U) != 0U;
    uint16_t ang_q6 = (uint16_t)s_rx_buf[2] | ((uint16_t)(s_rx_buf[3] & 0x7FU) << 8);
    float cur_ang = (float)ang_q6 / 64.0f;          // Q6 定点数除以 64 得度
    Lidar_GoodPkt++;

    /* 4. 利用当前包起始角与上一包起始角之间插值，还原上一包 40 个点的精确角度 */
    if (s_has_prev_pkt && !is_new_scan) {
        float diff = Math_Wrap360(cur_ang - s_prev_angle);
        if (diff <= 90.0f) {                        // 角度跨度超过 90 度视为丢包，不插值
            float last_ang = s_prev_angle;
            for (uint16_t k = 0; k < 40; k++) {
                uint16_t dist = Math_ReadU16LE(&s_prev_pkt[4 + k * 2]); // 第 k 点距离 (mm)
                float pt_ang = Math_Wrap360(s_prev_angle + (diff * (float)k) / 40.0f);
                if (k > 0 && pt_ang < last_ang) {   // 角度从 360 回绕到 0，说明完成一圈
                    FinishOneRev();
                    if (Lidar_CurState == LIDAR_DONE) {
                        s_rx_len = 0;               // 直接清零避免触发 GCC array-bounds 警告
                        return 2;
                    }
                }
                VotePoint(pt_ang, (float)dist);     // 投影并计入单圈命中表
                last_ang = pt_ang;
            }
            if (cur_ang < last_ang) {               // 末点与当前包起始角之间发生过零回绕
                FinishOneRev();
                if (Lidar_CurState == LIDAR_DONE) {
                    s_rx_len = 0;                   // 直接清零避免触发 GCC array-bounds 警告
                    return 2;
                }
            }
        }
    }

    /* 5. 缓存当前包供下一包插值使用，并直接清空接收缓冲长度 */
    memcpy(s_prev_pkt, s_rx_buf, 84);
    s_prev_angle = cur_ang;
    s_has_prev_pkt = true;
    s_rx_len = 0;                                   // 等价于 ShiftLeft(84)，规避 GCC 误报
    return 1;
}

/**
  * 函    数：解析 5 字节 Standard 标准扫描包
  * 参    数：无
  * 返 回 值：0=字节不足，1=继续解析，2=扫障完成立即退出
  */
static int ParseStd(void)
{
    if (s_rx_len < 5) return 0;                     // 未满 5 字节等待

    /* 1. 校验协议固定的 S / !S 互补位以及 C=1 校验位 */
    uint8_t s = s_rx_buf[0] & 0x01U;                // bit0: 新一圈起始标志 S
    uint8_t s_bar = (s_rx_buf[0] >> 1) & 0x01U;     // bit1: S 的反码 !S
    uint8_t c = s_rx_buf[1] & 0x01U;                // bit0: 固定校验位 C=1
    if (s_bar != (s ^ 1U) || c != 1U) {
        Lidar_BadPkt++;                             // 同步位异常，逐字节滑移重找帧头
        ShiftLeft(1);
        return 1;
    }

    /* 2. 解析 Q6 角度与 Q2 距离 */
    uint16_t ang_q6 = (uint16_t)(s_rx_buf[1] >> 1) | ((uint16_t)s_rx_buf[2] << 7);
    uint16_t dist_q2 = Math_ReadU16LE(&s_rx_buf[3]);
    float ang = (float)ang_q6 / 64.0f;              // 转换为度
    float dist = (float)dist_q2 / 4.0f;             // 转换为毫米
    Lidar_GoodPkt++;

    /* 3. S 置位或角度大幅回绕（>180度）视为进入新圈，先结算上一圈 */
    if (s != 0 || (s_has_std_angle && ang + 180.0f < s_last_std_angle)) {
        if (s_rev_pts > 0 || !s_warmup_done) {
            FinishOneRev();
            if (Lidar_CurState == LIDAR_DONE) {
                ShiftLeft(5);
                return 2;                           // 扫够圈数立即退出
            }
        }
    }

    /* 4. 投影当前点并移出已消费的 5 字节 */
    VotePoint(ang, dist);
    s_last_std_angle = ang;
    s_has_std_angle = true;
    ShiftLeft(5);
    return 1;
}
