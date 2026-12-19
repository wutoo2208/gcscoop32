#include "Chassis_Ctrl.h"

#include <math.h>
#include <string.h>

#include "Odom_Pos.h"

/*
 * ============================================================================
 * O 型麦克纳姆轮逆运动学示意图（俯视底盘，X前+，Y左+，逆时针 wz+）：
 *
 *      [FL: vx - vy - wz]      [FR: vx + vy + wz]
 *                      ^
 *                   车头 (X+)
 *      [RL: vx + vy - wz]      [RR: vx - vy + wz]
 *
 *   单位说明：内部先以等效轮速 (RPM) 合成 cmd_vx / cmd_vy / cmd_wz，
 *            等比例饱和缩放后再换算回 mm/s 和 deg/s 供监控与日志使用。
 * ============================================================================
 */

/* 对外可见的参数、运行状态与四轮速度输出 */
Chassis_Cfg Chassis_Param;                              // 可调闭环参数
Chassis_State Chassis_CurState = CHASSIS_IDLE;          // 当前运行状态
Chassis_Fault Chassis_CurFault = CHASSIS_ERR_NONE;      // 故障原因码
float Chassis_Rpm[WHEEL_NUM];                           // 四轮目标 RPM 输出
float Chassis_Vx = 0.0f, Chassis_Vy = 0.0f, Chassis_Wz = 0.0f; // 等效车体指令速度
float Chassis_PosErr = 0.0f, Chassis_YawErr = 0.0f;     // 当前位置误差 (mm) 与航向误差 (deg)

/* 文件内私有运行状态 */
static Chassis_Mode s_mode = CHASSIS_MODE_NONE;         // 当前运动模式 (GOTO / TURN)
static bool s_pass_mode = false;                        // true=过点宽松模式，false=严格停稳模式
static bool s_ready = false;                            // 是否已调用过 Chassis_Init
static float s_tgt_x = 0.0f, s_tgt_y = 0.0f, s_tgt_yaw = 0.0f; // 目标世界位姿
static float s_move_max_rpm = CAR_MAX_RPM;              // 本段动作允许的最大轮速 (RPM)
static float s_cmd_vx = 0.0f, s_cmd_vy = 0.0f, s_cmd_wz = 0.0f; // 斜坡滤波后的内部速度指令 (RPM)
static uint8_t s_settle_cnt = 0;                        // 连续满足到位容差的周期计数器

static bool StartCmd(float x, float y, float yaw, float max_rpm, Chassis_Mode mode, bool pass_mode);

/* ==================== 1. 初始化与运动命令 ==================== */

/**
  * 函    数：初始化底盘控制器并载入 Car_Config.h 默认参数
  * 参    数：无
  * 返 回 值：无
  */
void Chassis_Init(void)
{
    /* 机械尺寸与速度/加速度限幅 */
    Chassis_Param.wheel_dia       = CAR_WHEEL_DIA;
    Chassis_Param.half_lw         = CAR_HALF_LW;
    Chassis_Param.max_rpm         = CAR_MAX_RPM;
    Chassis_Param.accel           = CAR_ACCEL_RPM_S;
    Chassis_Param.brake_decel     = CAR_BRAKE_DECEL;
    Chassis_Param.min_rpm         = CAR_MIN_RPM;
    /* 航向 PD 阻尼环参数 */
    Chassis_Param.kp              = CAR_YAW_KP;
    Chassis_Param.kd              = CAR_YAW_KD;
    Chassis_Param.yaw_max_rpm     = CAR_YAW_MAX_RPM;

    /* 严格停稳容差（工位对接 / 终局回库） */
    Chassis_Param.strict_pos      = CAR_STRICT_POS_TOL;
    Chassis_Param.strict_spd      = CAR_STRICT_SPD_TOL;
    Chassis_Param.strict_yaw      = CAR_STRICT_YAW_TOL;
    Chassis_Param.strict_wz       = CAR_STRICT_WZ_TOL;
    Chassis_Param.strict_settle   = CAR_STRICT_SETTLE;

    /* 宽松过点容差（经过中间通道节点） */
    Chassis_Param.pass_pos        = CAR_PASS_POS_TOL;
    Chassis_Param.pass_spd        = CAR_PASS_SPD_TOL;
    Chassis_Param.pass_yaw        = CAR_PASS_YAW_TOL;
    Chassis_Param.pass_wz         = CAR_PASS_WZ_TOL;
    Chassis_Param.pass_settle     = CAR_PASS_SETTLE;

    Chassis_Param.odom_timeout_ms = ODOM_TIMEOUT_MS;

    /* 复位内部与外部输出状态 */
    s_mode = CHASSIS_MODE_NONE;
    s_pass_mode = false;
    s_move_max_rpm = Chassis_Param.max_rpm;
    s_cmd_vx = s_cmd_vy = s_cmd_wz = 0.0f;
    s_settle_cnt = 0;
    s_ready = true;

    Chassis_CurState = CHASSIS_IDLE;
    Chassis_CurFault = CHASSIS_ERR_NONE;
    Chassis_PosErr = 0.0f;
    Chassis_YawErr = 0.0f;
    memset(Chassis_Rpm, 0, sizeof(Chassis_Rpm));
    Chassis_Vx = Chassis_Vy = Chassis_Wz = 0.0f;
}

/**
  * 函    数：严格模式走到目标位姿
  * 参    数：x/y 目标世界坐标 (mm)；yaw 目标航向 (deg)
  * 返 回 值：true=接收成功；false=参数或状态异常
  */
bool Chassis_GoTo(float x, float y, float yaw)
{
    return StartCmd(x, y, yaw, Chassis_Param.max_rpm, CHASSIS_MODE_GOTO, false);
}

/**
  * 函    数：宽松过点模式走到目标位姿
  * 参    数：x/y 目标世界坐标 (mm)；yaw 目标航向 (deg)
  * 返 回 值：true=接收成功；false=参数或状态异常
  */
bool Chassis_GoToPass(float x, float y, float yaw)
{
    return StartCmd(x, y, yaw, Chassis_Param.max_rpm, CHASSIS_MODE_GOTO, true);
}

/**
  * 函    数：带独立限速与模式选项的位姿闭环移动指令
  * 参    数：x/y/yaw 目标；max_rpm 本段限速；pass_mode true=宽松过点
  * 返 回 值：true=接收成功；false=参数或状态异常
  */
bool Chassis_GoToLimit(float x, float y, float yaw, float max_rpm, bool pass_mode)
{
    return StartCmd(x, y, yaw, max_rpm, CHASSIS_MODE_GOTO, pass_mode);
}

/**
  * 函    数：严格模式原地转向
  * 参    数：yaw 目标航向 (deg)
  * 返 回 值：true=接收成功；false=参数或状态异常
  */
bool Chassis_TurnTo(float yaw)
{
    return StartCmd(0.0f, 0.0f, yaw, Chassis_Param.max_rpm, CHASSIS_MODE_TURN, false);
}

/**
  * 函    数：宽松模式原地过渡转向
  * 参    数：yaw 目标航向 (deg)
  * 返 回 值：true=接收成功；false=参数或状态异常
  */
bool Chassis_TurnToPass(float yaw)
{
    return StartCmd(0.0f, 0.0f, yaw, Chassis_Param.max_rpm, CHASSIS_MODE_TURN, true);
}

/**
  * 函    数：立即停止底盘并清零所有速度指令
  * 参    数：无
  * 返 回 值：无
  */
void Chassis_Stop(void)
{
    s_mode = CHASSIS_MODE_NONE;
    s_cmd_vx = s_cmd_vy = s_cmd_wz = 0.0f;
    s_settle_cnt = 0;
    memset(Chassis_Rpm, 0, sizeof(Chassis_Rpm));
    Chassis_Vx = Chassis_Vy = Chassis_Wz = 0.0f;
    Chassis_CurState = CHASSIS_IDLE;
}

/* ==================== 2. 20ms 核心闭环计算 ==================== */

/**
  * 函    数：执行一次 20ms 底盘位姿闭环解算
  * 参    数：dt 控制步长 (s)；now_ms 当前系统时间戳 (ms)
  * 返 回 值：无（输出写入 Chassis_Rpm 与 Chassis_CurState）
  */
void Chassis_Update(float dt, uint32_t now_ms)
{
    /* 每拍先清零输出，确保任何提前返回路径都输出安全零速 */
    memset(Chassis_Rpm, 0, sizeof(Chassis_Rpm));
    Chassis_Vx = Chassis_Vy = Chassis_Wz = 0.0f;

    /* 1. 校验控制周期合法性与里程计在线状态（异常立即急停置 FAULT） */
    if (!s_ready || !isfinite(dt) || dt <= 0.0f || dt > 0.1f) {
        Chassis_Stop();
        Chassis_CurState = CHASSIS_FAULT;
        Chassis_CurFault = CHASSIS_ERR_DT;
        return;
    }
    if (!Odom_IsOnline(now_ms, Chassis_Param.odom_timeout_ms) ||
        !isfinite(Odom_X) || !isfinite(Odom_Y) || !isfinite(Odom_Yaw)) {
        Chassis_Stop();
        Chassis_CurState = CHASSIS_FAULT;
        Chassis_CurFault = CHASSIS_ERR_ODOM;
        return;
    }
    if (Chassis_CurState != CHASSIS_RUN) {              // 非运行态直接保持零速
        return;
    }

    /* 2. 按当前严格/宽松模式选取容差，并计算世界位置误差与最短航向误差 */
    float pos_tol  = s_pass_mode ? Chassis_Param.pass_pos    : Chassis_Param.strict_pos;
    float spd_tol  = s_pass_mode ? Chassis_Param.pass_spd    : Chassis_Param.strict_spd;
    float yaw_tol  = s_pass_mode ? Chassis_Param.pass_yaw    : Chassis_Param.strict_yaw;
    float wz_tol   = s_pass_mode ? Chassis_Param.pass_wz     : Chassis_Param.strict_wz;
    uint8_t settle_req = s_pass_mode ? Chassis_Param.pass_settle : Chassis_Param.strict_settle;

    float dx = (s_mode == CHASSIS_MODE_TURN) ? 0.0f : (s_tgt_x - Odom_X);
    float dy = (s_mode == CHASSIS_MODE_TURN) ? 0.0f : (s_tgt_y - Odom_Y);
    float dist = (s_mode == CHASSIS_MODE_TURN) ? 0.0f : hypotf(dx, dy);
    float yaw_err = Math_Wrap180(s_tgt_yaw - Odom_Yaw); // 折叠到 (-180, 180] 走最短旋转角
    Chassis_PosErr = dist;
    Chassis_YawErr = yaw_err;

    /* 3. 计算期望速度（平方根刹车曲线 v = sqrt(2*a*s) + 航向 PD 阻尼） */
    float mm_per_rpm = (CAR_PI * Chassis_Param.wheel_dia) / 60.0f; // 1 RPM 对应的轮线速度 (mm/s)
    float want_vx = 0.0f, want_vy = 0.0f;
    if (s_mode == CHASSIS_MODE_GOTO && dist > pos_tol) {
        /* 距离误差越大允许速度越高，贴近 pos_tol 时按物理减速度平滑刹停 */
        float brake_spd = sqrtf(2.0f * Chassis_Param.brake_decel * (dist - pos_tol));
        float target_rpm = Math_Clamp(brake_spd / mm_per_rpm, Chassis_Param.min_rpm, s_move_max_rpm);
        float ex_body = 0.0f, ey_body = 0.0f;
        Math_WorldToBody(Odom_Yaw, dx, dy, &ex_body, &ey_body); // 误差向量旋到车体局部前/左方向
        want_vx = (target_rpm * ex_body) / dist;                // 按单位方向矢量分配前向分量
        want_vy = (target_rpm * ey_body) / dist;                // 按单位方向矢量分配左向分量
    }
    /* 航向环：比例项消差，角速度微分项提供阻尼防止重车过冲晃动 */
    float want_wz = Math_Clamp(Chassis_Param.kp * yaw_err - Chassis_Param.kd * Odom_Wz,
                               -Chassis_Param.yaw_max_rpm, Chassis_Param.yaw_max_rpm);

    /* 加减速斜坡限幅：减速按 brake_decel 响应，加速按 accel 缓起防止打滑丢定位 */
    float cur_mag = hypotf(s_cmd_vx, s_cmd_vy);
    float tgt_mag = hypotf(want_vx, want_vy);
    float dvx = want_vx - s_cmd_vx;
    float dvy = want_vy - s_cmd_vy;
    float dv = hypotf(dvx, dvy);
    float step = (tgt_mag < cur_mag)
                     ? ((Chassis_Param.brake_decel * dt) / mm_per_rpm)
                     : (Chassis_Param.accel * dt);
    if (dv > step && dv > 1e-6f) {
        dvx *= step / dv;                               // 等比例缩放保持速度合成方向不变
        dvy *= step / dv;
    }
    s_cmd_vx += dvx;
    s_cmd_vy += dvy;
    s_cmd_wz += Math_Clamp(want_wz - s_cmd_wz, -(Chassis_Param.accel * dt), Chassis_Param.accel * dt);

    /* 4. O 型麦轮逆解并做四轮等比例饱和缩放（避免单轮顶格导致车身跑偏） */
    Chassis_Rpm[WHEEL_FL] = s_cmd_vx - s_cmd_vy - s_cmd_wz;
    Chassis_Rpm[WHEEL_FR] = s_cmd_vx + s_cmd_vy + s_cmd_wz;
    Chassis_Rpm[WHEEL_RL] = s_cmd_vx + s_cmd_vy - s_cmd_wz;
    Chassis_Rpm[WHEEL_RR] = s_cmd_vx - s_cmd_vy + s_cmd_wz;

    float max_abs = 0.0f;
    for (int i = 0; i < WHEEL_NUM; i++) {               // 查找四轮绝对值最大转速
        float a = fabsf(Chassis_Rpm[i]);
        if (a > max_abs) max_abs = a;
    }
    float scale = 1.0f;
    if (max_abs > s_move_max_rpm && max_abs > 1e-6f) {
        scale = s_move_max_rpm / max_abs;               // 统一缩放系数保持平移/旋转比例
        for (int i = 0; i < WHEEL_NUM; i++) {
            Chassis_Rpm[i] *= scale;
        }
    }
    /* 反算限幅后的等效车体速度供监测 */
    Chassis_Vx = s_cmd_vx * scale * mm_per_rpm;
    Chassis_Vy = s_cmd_vy * scale * mm_per_rpm;
    Chassis_Wz = Math_RadToDeg((s_cmd_wz * scale * mm_per_rpm) / Chassis_Param.half_lw);

    /* 5. 到位判定：严格模式额外要求平移指令已经降到 <= 1mm/s */
    float cur_spd = hypotf(Odom_Vx, Odom_Vy);
    float cmd_spd = hypotf(s_cmd_vx, s_cmd_vy) * mm_per_rpm;
    bool pos_ok = (s_mode == CHASSIS_MODE_TURN) ? true
                : s_pass_mode ? (dist <= pos_tol && cur_spd <= spd_tol)
                              : (dist <= pos_tol && cur_spd <= spd_tol && cmd_spd <= 1.0f);
    bool yaw_ok = (fabsf(yaw_err) <= yaw_tol) && (fabsf(Odom_Wz) <= wz_tol);

    if (pos_ok && yaw_ok) {
        if (s_settle_cnt < 255) s_settle_cnt++;         // 连续达标累加稳态计数
    } else {
        s_settle_cnt = 0;                               // 任一周期越限即清零重数
    }
    if (s_settle_cnt >= settle_req) {
        Chassis_Stop();                                 // 刹停清零输出并置 DONE 通知上层
        Chassis_CurState = CHASSIS_DONE;
    }
}

/**
  * 函    数：装载一条新的底盘运动目标（内部公共入口）
  * 参    数：x/y/yaw 目标；max_rpm 限速；mode 运动模式；pass_mode 是否宽松过点
  * 返 回 值：true=装载成功；false=未初始化或输入非法
  */
static bool StartCmd(float x, float y, float yaw, float max_rpm, Chassis_Mode mode, bool pass_mode)
{
    if (!s_ready || !isfinite(x) || !isfinite(y) || !isfinite(yaw) ||
        !isfinite(max_rpm) || max_rpm <= 0.0f) {
        return false;
    }
    s_tgt_x = x;
    s_tgt_y = y;
    s_tgt_yaw = Math_Wrap180(yaw);
    /* 单段限速不得超过全局 max_rpm 上限 */
    s_move_max_rpm = (max_rpm < Chassis_Param.max_rpm) ? max_rpm : Chassis_Param.max_rpm;
    s_mode = mode;
    s_pass_mode = pass_mode;
    s_settle_cnt = 0;
    Chassis_CurState = CHASSIS_RUN;
    Chassis_CurFault = CHASSIS_ERR_NONE;
    return true;
}
