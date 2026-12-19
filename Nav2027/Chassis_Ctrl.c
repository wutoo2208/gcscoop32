#include "Chassis_Ctrl.h"

#include <math.h>
#include <string.h>

/*
 * ============================================================================
 * O 型麦轮逆解约定（俯视底盘，X前+，Y左+，逆时针绕 Z+）
 * ============================================================================
 *    [FL: vx - vy - wz]      [FR: vx + vy + wz]
 *                 车头 (X前+)
 *    [RL: vx + vy - wz]      [RR: vx - vy + wz]
 * 轮速单位：电机 RPM（正值推动车体向前）
 * ============================================================================
 */

static bool StartMoveCmd(Chassis_Ctrl *ctrl, float x, float y, float yaw,
                         float max_rpm, Chassis_Mode mode, bool pass_mode);

/* ==================== 1. 初始化与运动指令入口 ==================== */

void Chassis_GetDefaultCfg(Chassis_Cfg *cfg)
{
    if (cfg == NULL) {
        return;
    }
    memset(cfg, 0, sizeof(*cfg));
    cfg->wheel_dia       = CAR_WHEEL_DIA;
    cfg->half_lw         = CAR_HALF_LW;
    cfg->max_rpm         = CAR_MAX_RPM;
    cfg->accel           = CAR_ACCEL_RPM_S;
    cfg->brake_decel     = CAR_BRAKE_DECEL;
    cfg->min_rpm         = CAR_MIN_RPM;
    cfg->kp              = CAR_YAW_KP;
    cfg->kd              = CAR_YAW_KD;
    cfg->yaw_max_rpm     = CAR_YAW_MAX_RPM;

    cfg->strict_pos      = CAR_STRICT_POS_TOL;
    cfg->strict_spd      = CAR_STRICT_SPD_TOL;
    cfg->strict_yaw      = CAR_STRICT_YAW_TOL;
    cfg->strict_wz       = CAR_STRICT_WZ_TOL;
    cfg->strict_settle   = CAR_STRICT_SETTLE;

    cfg->pass_pos        = CAR_PASS_POS_TOL;
    cfg->pass_spd        = CAR_PASS_SPD_TOL;
    cfg->pass_yaw        = CAR_PASS_YAW_TOL;
    cfg->pass_wz         = CAR_PASS_WZ_TOL;
    cfg->pass_settle     = CAR_PASS_SETTLE;

    cfg->odom_timeout_ms = ODOM_TIMEOUT_MS;
}

bool Chassis_Init(Chassis_Ctrl *ctrl, const Chassis_Cfg *cfg)
{
    if (ctrl == NULL) {
        return false;
    }
    Chassis_Cfg c;
    if (cfg != NULL) {
        c = *cfg;
    } else {
        Chassis_GetDefaultCfg(&c);
    }

    if (c.wheel_dia <= 0.0f || c.half_lw <= 0.0f || c.max_rpm <= 0.0f ||
        c.accel <= 0.0f || c.brake_decel <= 0.0f ||
        c.strict_settle == 0 || c.pass_settle == 0) {
        return false;
    }

    memset(ctrl, 0, sizeof(*ctrl));
    ctrl->cfg = c;
    ctrl->move_max_rpm = c.max_rpm;
    ctrl->state = CHASSIS_IDLE;
    ctrl->ready = true;
    return true;
}

bool Chassis_GoToXY(Chassis_Ctrl *ctrl, float x, float y, float yaw)
{
    return (ctrl != NULL) && StartMoveCmd(ctrl, x, y, yaw, ctrl->cfg.max_rpm, CHASSIS_MODE_GOTO, false);
}

bool Chassis_GoToXYPass(Chassis_Ctrl *ctrl, float x, float y, float yaw)
{
    return (ctrl != NULL) && StartMoveCmd(ctrl, x, y, yaw, ctrl->cfg.max_rpm, CHASSIS_MODE_GOTO, true);
}

bool Chassis_GoToXYLimit(Chassis_Ctrl *ctrl, float x, float y, float yaw, float max_rpm, bool pass_mode)
{
    return StartMoveCmd(ctrl, x, y, yaw, max_rpm, CHASSIS_MODE_GOTO, pass_mode);
}

bool Chassis_TurnTo(Chassis_Ctrl *ctrl, float yaw)
{
    return (ctrl != NULL) && StartMoveCmd(ctrl, 0.0f, 0.0f, yaw, ctrl->cfg.max_rpm, CHASSIS_MODE_TURN, false);
}

bool Chassis_TurnToPass(Chassis_Ctrl *ctrl, float yaw)
{
    return (ctrl != NULL) && StartMoveCmd(ctrl, 0.0f, 0.0f, yaw, ctrl->cfg.max_rpm, CHASSIS_MODE_TURN, true);
}

void Chassis_Stop(Chassis_Ctrl *ctrl)
{
    if (ctrl == NULL || !ctrl->ready) {
        return;
    }
    ctrl->mode = CHASSIS_MODE_NONE;
    ctrl->cmd_vx = 0.0f;
    ctrl->cmd_vy = 0.0f;
    ctrl->cmd_wz = 0.0f;
    ctrl->settle_cnt = 0;
    ctrl->state = CHASSIS_IDLE;
}

/* ==================== 2. 核心 20ms 闭环计算 ==================== */

void Chassis_Update(Chassis_Ctrl *ctrl, const Odom_Pose *pose, float dt, uint32_t now_ms, Chassis_Out *out)
{
    if (out == NULL) {
        return;
    }
    memset(out, 0, sizeof(*out));

    /* 1. 检查控制周期与里程计有效性（异常立即停轮报警） */
    if (ctrl == NULL || !ctrl->ready || !isfinite(dt) || dt <= 0.0f || dt > 0.1f) {
        if (ctrl != NULL && ctrl->ready) {
            ctrl->state = CHASSIS_FAULT;
            ctrl->fault = CHASSIS_ERR_DT;
            ctrl->mode = CHASSIS_MODE_NONE;
            ctrl->cmd_vx = ctrl->cmd_vy = ctrl->cmd_wz = 0.0f;
        }
        out->state = CHASSIS_FAULT;
        out->fault = CHASSIS_ERR_DT;
        return;
    }

    bool odom_timeout = (ctrl->cfg.odom_timeout_ms > 0U) &&
                        ((uint32_t)(now_ms - pose->rx_ms) > ctrl->cfg.odom_timeout_ms);
    if (pose == NULL || !pose->valid ||
        !isfinite(pose->x) || !isfinite(pose->y) || !isfinite(pose->yaw) || odom_timeout) {
        ctrl->state = CHASSIS_FAULT;
        ctrl->fault = CHASSIS_ERR_ODOM;
        ctrl->mode = CHASSIS_MODE_NONE;
        ctrl->cmd_vx = ctrl->cmd_vy = ctrl->cmd_wz = 0.0f;
        out->state = CHASSIS_FAULT;
        out->fault = CHASSIS_ERR_ODOM;
        return;
    }
    if (ctrl->state != CHASSIS_RUN) {
        out->state = ctrl->state;
        out->fault = ctrl->fault;
        return;
    }

    /* 2. 计算当前容差与位姿误差（位置 + 航向） */
    float pos_tol  = ctrl->pass_mode ? ctrl->cfg.pass_pos    : ctrl->cfg.strict_pos;
    float spd_tol  = ctrl->pass_mode ? ctrl->cfg.pass_spd    : ctrl->cfg.strict_spd;
    float yaw_tol  = ctrl->pass_mode ? ctrl->cfg.pass_yaw    : ctrl->cfg.strict_yaw;
    float wz_tol   = ctrl->pass_mode ? ctrl->cfg.pass_wz     : ctrl->cfg.strict_wz;
    uint8_t settle_req = ctrl->pass_mode ? ctrl->cfg.pass_settle : ctrl->cfg.strict_settle;

    float dx = (ctrl->mode == CHASSIS_MODE_TURN) ? 0.0f : (ctrl->tgt_x - pose->x);
    float dy = (ctrl->mode == CHASSIS_MODE_TURN) ? 0.0f : (ctrl->tgt_y - pose->y);
    float dist = (ctrl->mode == CHASSIS_MODE_TURN) ? 0.0f : hypotf(dx, dy);
    float yaw_err = Math_Wrap180(ctrl->tgt_yaw - pose->yaw);
    ctrl->pos_err = dist;
    ctrl->yaw_err = yaw_err;

    /* 3. 计算期望速度（刹车曲线 v=sqrt(2*a*s) + 航向 PD 阻尼） */
    float mm_per_rpm = (CAR_PI * ctrl->cfg.wheel_dia) / 60.0f;
    float want_vx = 0.0f;
    float want_vy = 0.0f;
    if (ctrl->mode == CHASSIS_MODE_GOTO && dist > pos_tol) {
        float brake_spd = sqrtf(2.0f * ctrl->cfg.brake_decel * (dist - pos_tol));
        float target_rpm = Math_Clamp(brake_spd / mm_per_rpm, ctrl->cfg.min_rpm, ctrl->move_max_rpm);
        float ex_body = 0.0f;
        float ey_body = 0.0f;
        Math_WorldToBody(pose->yaw, dx, dy, &ex_body, &ey_body);
        want_vx = (target_rpm * ex_body) / dist;
        want_vy = (target_rpm * ey_body) / dist;
    }
    float want_wz = Math_Clamp(ctrl->cfg.kp * yaw_err - ctrl->cfg.kd * pose->wz,
                               -ctrl->cfg.yaw_max_rpm, ctrl->cfg.yaw_max_rpm);

    /* 加减速斜坡限制（防止重车起步打滑、急刹点头） */
    float cur_mag = hypotf(ctrl->cmd_vx, ctrl->cmd_vy);
    float tgt_mag = hypotf(want_vx, want_vy);
    float dvx = want_vx - ctrl->cmd_vx;
    float dvy = want_vy - ctrl->cmd_vy;
    float dv = hypotf(dvx, dvy);
    float step = (tgt_mag < cur_mag)
                     ? ((ctrl->cfg.brake_decel * dt) / mm_per_rpm)
                     : (ctrl->cfg.accel * dt);
    if (dv > step && dv > 1e-6f) {
        dvx *= step / dv;
        dvy *= step / dv;
    }
    ctrl->cmd_vx += dvx;
    ctrl->cmd_vy += dvy;
    ctrl->cmd_wz += Math_Clamp(want_wz - ctrl->cmd_wz, -(ctrl->cfg.accel * dt), ctrl->cfg.accel * dt);

    /* 4. O 型麦轮逆解 + 等比例限幅 + 到位连续确认 */
    out->wheel_rpm[WHEEL_FL] = ctrl->cmd_vx - ctrl->cmd_vy - ctrl->cmd_wz;
    out->wheel_rpm[WHEEL_FR] = ctrl->cmd_vx + ctrl->cmd_vy + ctrl->cmd_wz;
    out->wheel_rpm[WHEEL_RL] = ctrl->cmd_vx + ctrl->cmd_vy - ctrl->cmd_wz;
    out->wheel_rpm[WHEEL_RR] = ctrl->cmd_vx - ctrl->cmd_vy + ctrl->cmd_wz;

    float max_abs = 0.0f;
    for (int i = 0; i < WHEEL_NUM; i++) {
        float a = fabsf(out->wheel_rpm[i]);
        if (a > max_abs) {
            max_abs = a;
        }
    }
    float scale = 1.0f;
    if (max_abs > ctrl->move_max_rpm && max_abs > 1e-6f) {
        scale = ctrl->move_max_rpm / max_abs;
        for (int i = 0; i < WHEEL_NUM; i++) {
            out->wheel_rpm[i] *= scale;
        }
    }
    out->vx = ctrl->cmd_vx * scale * mm_per_rpm;
    out->vy = ctrl->cmd_vy * scale * mm_per_rpm;
    out->wz = Math_RadToDeg((ctrl->cmd_wz * scale * mm_per_rpm) / ctrl->cfg.half_lw);

    float cur_spd = hypotf(pose->vx, pose->vy);
    float cmd_spd = hypotf(ctrl->cmd_vx, ctrl->cmd_vy) * mm_per_rpm;
    bool pos_ok = (ctrl->mode == CHASSIS_MODE_TURN) ? true
                : ctrl->pass_mode ? (dist <= pos_tol && cur_spd <= spd_tol)
                                  : (dist <= pos_tol && cur_spd <= spd_tol && cmd_spd <= 1.0f);
    bool yaw_ok = (fabsf(yaw_err) <= yaw_tol) && (fabsf(pose->wz) <= wz_tol);

    if (pos_ok && yaw_ok) {
        if (ctrl->settle_cnt < 255) {
            ctrl->settle_cnt++;
        }
    } else {
        ctrl->settle_cnt = 0;
    }

    if (ctrl->settle_cnt >= settle_req) {
        ctrl->state = CHASSIS_DONE;
        ctrl->mode = CHASSIS_MODE_NONE;
        ctrl->cmd_vx = ctrl->cmd_vy = ctrl->cmd_wz = 0.0f;
        memset(out->wheel_rpm, 0, sizeof(out->wheel_rpm));
        out->vx = out->vy = out->wz = 0.0f;
    }
    out->state = ctrl->state;
    out->fault = ctrl->fault;
}

/* ==================== 3. 内部辅助函数 ==================== */

static bool StartMoveCmd(Chassis_Ctrl *ctrl, float x, float y, float yaw,
                         float max_rpm, Chassis_Mode mode, bool pass_mode)
{
    if (ctrl == NULL || !ctrl->ready ||
        !isfinite(x) || !isfinite(y) || !isfinite(yaw) ||
        !isfinite(max_rpm) || max_rpm <= 0.0f) {
        return false;
    }
    ctrl->tgt_x = x;
    ctrl->tgt_y = y;
    ctrl->tgt_yaw = Math_Wrap180(yaw);
    ctrl->move_max_rpm = (max_rpm < ctrl->cfg.max_rpm) ? max_rpm : ctrl->cfg.max_rpm;
    ctrl->mode = mode;
    ctrl->pass_mode = pass_mode;
    ctrl->settle_cnt = 0;
    ctrl->state = CHASSIS_RUN;
    ctrl->fault = CHASSIS_ERR_NONE;
    return true;
}
