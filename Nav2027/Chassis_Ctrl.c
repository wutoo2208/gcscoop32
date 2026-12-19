#include "Chassis_Ctrl.h"

#include <math.h>
#include <string.h>

#include "Odom_Pos.h"

/*
 * O 型麦轮逆解（俯视底盘，X前+，Y左+，逆时针绕 Z+）：
 *   [FL: vx - vy - wz]      [FR: vx + vy + wz]
 *                车头 (X前+)
 *   [RL: vx + vy - wz]      [RR: vx - vy + wz]
 */

Chassis_Cfg Chassis_Param;
Chassis_State Chassis_CurState = CHASSIS_IDLE;
Chassis_Fault Chassis_CurFault = CHASSIS_ERR_NONE;
float Chassis_Rpm[WHEEL_NUM];
float Chassis_Vx = 0.0f, Chassis_Vy = 0.0f, Chassis_Wz = 0.0f;
float Chassis_PosErr = 0.0f, Chassis_YawErr = 0.0f;

/* 文件内私有运行变量 */
static Chassis_Mode s_mode = CHASSIS_MODE_NONE;
static bool s_pass_mode = false;
static bool s_ready = false;
static float s_tgt_x = 0.0f, s_tgt_y = 0.0f, s_tgt_yaw = 0.0f;
static float s_move_max_rpm = CAR_MAX_RPM;
static float s_cmd_vx = 0.0f, s_cmd_vy = 0.0f, s_cmd_wz = 0.0f;
static uint8_t s_settle_cnt = 0;

static bool StartCmd(float x, float y, float yaw, float max_rpm, Chassis_Mode mode, bool pass_mode);

/* ==================== 1. 初始化与运动命令 ==================== */

void Chassis_Init(void)
{
    Chassis_Param.wheel_dia       = CAR_WHEEL_DIA;
    Chassis_Param.half_lw         = CAR_HALF_LW;
    Chassis_Param.max_rpm         = CAR_MAX_RPM;
    Chassis_Param.accel           = CAR_ACCEL_RPM_S;
    Chassis_Param.brake_decel     = CAR_BRAKE_DECEL;
    Chassis_Param.min_rpm         = CAR_MIN_RPM;
    Chassis_Param.kp              = CAR_YAW_KP;
    Chassis_Param.kd              = CAR_YAW_KD;
    Chassis_Param.yaw_max_rpm     = CAR_YAW_MAX_RPM;

    Chassis_Param.strict_pos      = CAR_STRICT_POS_TOL;
    Chassis_Param.strict_spd      = CAR_STRICT_SPD_TOL;
    Chassis_Param.strict_yaw      = CAR_STRICT_YAW_TOL;
    Chassis_Param.strict_wz       = CAR_STRICT_WZ_TOL;
    Chassis_Param.strict_settle   = CAR_STRICT_SETTLE;

    Chassis_Param.pass_pos        = CAR_PASS_POS_TOL;
    Chassis_Param.pass_spd        = CAR_PASS_SPD_TOL;
    Chassis_Param.pass_yaw        = CAR_PASS_YAW_TOL;
    Chassis_Param.pass_wz         = CAR_PASS_WZ_TOL;
    Chassis_Param.pass_settle     = CAR_PASS_SETTLE;

    Chassis_Param.odom_timeout_ms = ODOM_TIMEOUT_MS;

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

bool Chassis_GoTo(float x, float y, float yaw)
{
    return StartCmd(x, y, yaw, Chassis_Param.max_rpm, CHASSIS_MODE_GOTO, false);
}

bool Chassis_GoToPass(float x, float y, float yaw)
{
    return StartCmd(x, y, yaw, Chassis_Param.max_rpm, CHASSIS_MODE_GOTO, true);
}

bool Chassis_GoToLimit(float x, float y, float yaw, float max_rpm, bool pass_mode)
{
    return StartCmd(x, y, yaw, max_rpm, CHASSIS_MODE_GOTO, pass_mode);
}

bool Chassis_TurnTo(float yaw)
{
    return StartCmd(0.0f, 0.0f, yaw, Chassis_Param.max_rpm, CHASSIS_MODE_TURN, false);
}

bool Chassis_TurnToPass(float yaw)
{
    return StartCmd(0.0f, 0.0f, yaw, Chassis_Param.max_rpm, CHASSIS_MODE_TURN, true);
}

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

void Chassis_Update(float dt, uint32_t now_ms)
{
    memset(Chassis_Rpm, 0, sizeof(Chassis_Rpm));
    Chassis_Vx = Chassis_Vy = Chassis_Wz = 0.0f;

    /* 1. 校验周期和里程计在线状态（异常立即停轮报警） */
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
    if (Chassis_CurState != CHASSIS_RUN) {
        return;
    }

    /* 2. 计算当前容差与位姿误差 */
    float pos_tol  = s_pass_mode ? Chassis_Param.pass_pos    : Chassis_Param.strict_pos;
    float spd_tol  = s_pass_mode ? Chassis_Param.pass_spd    : Chassis_Param.strict_spd;
    float yaw_tol  = s_pass_mode ? Chassis_Param.pass_yaw    : Chassis_Param.strict_yaw;
    float wz_tol   = s_pass_mode ? Chassis_Param.pass_wz     : Chassis_Param.strict_wz;
    uint8_t settle_req = s_pass_mode ? Chassis_Param.pass_settle : Chassis_Param.strict_settle;

    float dx = (s_mode == CHASSIS_MODE_TURN) ? 0.0f : (s_tgt_x - Odom_X);
    float dy = (s_mode == CHASSIS_MODE_TURN) ? 0.0f : (s_tgt_y - Odom_Y);
    float dist = (s_mode == CHASSIS_MODE_TURN) ? 0.0f : hypotf(dx, dy);
    float yaw_err = Math_Wrap180(s_tgt_yaw - Odom_Yaw);
    Chassis_PosErr = dist;
    Chassis_YawErr = yaw_err;

    /* 3. 期望速度（刹车曲线 v=sqrt(2*a*s) + 航向 PD 阻尼）与斜坡限加速度 */
    float mm_per_rpm = (CAR_PI * Chassis_Param.wheel_dia) / 60.0f;
    float want_vx = 0.0f, want_vy = 0.0f;
    if (s_mode == CHASSIS_MODE_GOTO && dist > pos_tol) {
        float brake_spd = sqrtf(2.0f * Chassis_Param.brake_decel * (dist - pos_tol));
        float target_rpm = Math_Clamp(brake_spd / mm_per_rpm, Chassis_Param.min_rpm, s_move_max_rpm);
        float ex_body = 0.0f, ey_body = 0.0f;
        Math_WorldToBody(Odom_Yaw, dx, dy, &ex_body, &ey_body);
        want_vx = (target_rpm * ex_body) / dist;
        want_vy = (target_rpm * ey_body) / dist;
    }
    float want_wz = Math_Clamp(Chassis_Param.kp * yaw_err - Chassis_Param.kd * Odom_Wz,
                               -Chassis_Param.yaw_max_rpm, Chassis_Param.yaw_max_rpm);

    float cur_mag = hypotf(s_cmd_vx, s_cmd_vy);
    float tgt_mag = hypotf(want_vx, want_vy);
    float dvx = want_vx - s_cmd_vx;
    float dvy = want_vy - s_cmd_vy;
    float dv = hypotf(dvx, dvy);
    float step = (tgt_mag < cur_mag)
                     ? ((Chassis_Param.brake_decel * dt) / mm_per_rpm)
                     : (Chassis_Param.accel * dt);
    if (dv > step && dv > 1e-6f) {
        dvx *= step / dv;
        dvy *= step / dv;
    }
    s_cmd_vx += dvx;
    s_cmd_vy += dvy;
    s_cmd_wz += Math_Clamp(want_wz - s_cmd_wz, -(Chassis_Param.accel * dt), Chassis_Param.accel * dt);

    /* 4. O 型麦轮逆解、等比例限幅与连续到位确认 */
    Chassis_Rpm[WHEEL_FL] = s_cmd_vx - s_cmd_vy - s_cmd_wz;
    Chassis_Rpm[WHEEL_FR] = s_cmd_vx + s_cmd_vy + s_cmd_wz;
    Chassis_Rpm[WHEEL_RL] = s_cmd_vx + s_cmd_vy - s_cmd_wz;
    Chassis_Rpm[WHEEL_RR] = s_cmd_vx - s_cmd_vy + s_cmd_wz;

    float max_abs = 0.0f;
    for (int i = 0; i < WHEEL_NUM; i++) {
        float a = fabsf(Chassis_Rpm[i]);
        if (a > max_abs) max_abs = a;
    }
    float scale = 1.0f;
    if (max_abs > s_move_max_rpm && max_abs > 1e-6f) {
        scale = s_move_max_rpm / max_abs;
        for (int i = 0; i < WHEEL_NUM; i++) {
            Chassis_Rpm[i] *= scale;
        }
    }
    Chassis_Vx = s_cmd_vx * scale * mm_per_rpm;
    Chassis_Vy = s_cmd_vy * scale * mm_per_rpm;
    Chassis_Wz = Math_RadToDeg((s_cmd_wz * scale * mm_per_rpm) / Chassis_Param.half_lw);

    float cur_spd = hypotf(Odom_Vx, Odom_Vy);
    float cmd_spd = hypotf(s_cmd_vx, s_cmd_vy) * mm_per_rpm;
    bool pos_ok = (s_mode == CHASSIS_MODE_TURN) ? true
                : s_pass_mode ? (dist <= pos_tol && cur_spd <= spd_tol)
                              : (dist <= pos_tol && cur_spd <= spd_tol && cmd_spd <= 1.0f);
    bool yaw_ok = (fabsf(yaw_err) <= yaw_tol) && (fabsf(Odom_Wz) <= wz_tol);

    if (pos_ok && yaw_ok) {
        if (s_settle_cnt < 255) s_settle_cnt++;
    } else {
        s_settle_cnt = 0;
    }
    if (s_settle_cnt >= settle_req) {
        Chassis_Stop();
        Chassis_CurState = CHASSIS_DONE;
    }
}

static bool StartCmd(float x, float y, float yaw, float max_rpm, Chassis_Mode mode, bool pass_mode)
{
    if (!s_ready || !isfinite(x) || !isfinite(y) || !isfinite(yaw) ||
        !isfinite(max_rpm) || max_rpm <= 0.0f) {
        return false;
    }
    s_tgt_x = x;
    s_tgt_y = y;
    s_tgt_yaw = Math_Wrap180(yaw);
    s_move_max_rpm = (max_rpm < Chassis_Param.max_rpm) ? max_rpm : Chassis_Param.max_rpm;
    s_mode = mode;
    s_pass_mode = pass_mode;
    s_settle_cnt = 0;
    Chassis_CurState = CHASSIS_RUN;
    Chassis_CurFault = CHASSIS_ERR_NONE;
    return true;
}
