#include "pid_control.h"

#include <math.h>

/* 把数值限制在 [lo, hi] 区间 */
static double clampd(double v, double lo, double hi)
{
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

void pid_init(PidController* pid, double kp, double ki, double kd,
              double out_min, double out_max)
{
    if (pid == 0) {
        return;
    }
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->integral = 0.0;
    pid->prev_error = 0.0;
    pid->out_min = out_min;
    pid->out_max = out_max;
    pid->primed = 0;
}

void pid_reset(PidController* pid)
{
    if (pid == 0) {
        return;
    }
    pid->integral = 0.0;
    pid->prev_error = 0.0;
    pid->primed = 0;
}

/*
 * 位置式 PID：
 *   out = Kp * e + Ki * Σ(e * dt) + Kd * (e - e_prev) / dt
 * 输出做了限幅，积分项在输出饱和时不再累加（抗积分饱和）。
 */
double pid_update(PidController* pid, double error, double dt)
{
    double derivative = 0.0;
    double p_term;
    double i_term;
    double d_term;
    double out;

    if (pid == 0) {
        return 0.0;
    }
    if (dt <= 0.0) {
        dt = 1.0 / 30.0; /* 时间步异常时退化为 30fps */
    }

    if (pid->primed) {
        derivative = (error - pid->prev_error) / dt;
    }

    p_term = pid->kp * error;

    /* 先试探性累加积分，若输出饱和则回滚，避免积分windup */
    pid->integral += error * dt;
    i_term = pid->ki * pid->integral;
    d_term = pid->kd * derivative;

    out = p_term + i_term + d_term;

    if (out > pid->out_max || out < pid->out_min) {
        /* 输出饱和：撤销本次积分累加 */
        pid->integral -= error * dt;
        i_term = pid->ki * pid->integral;
        out = p_term + i_term + d_term;
        out = clampd(out, pid->out_min, pid->out_max);
    }

    pid->prev_error = error;
    pid->primed = 1;

    return out;
}

void tracker_init(Tracker* t, int frame_width, int frame_height)
{
    if (t == 0) {
        return;
    }

    t->frame_width = frame_width;
    t->frame_height = frame_height;

    /* 死区取画面宽度的 2%，避免在中心附近来回抖动 */
    t->deadband_px = frame_width * 0.02;
    t->lost_confirm_frames = 5;
    t->stop_confirm_frames = 30;
    t->no_target_frames = 0;

    /* 双门限迟滞：进入需 0.45，保持只需 0.30 */
    t->enter_conf = 0.45;
    t->exit_conf = 0.30;

    t->state = TRACK_STATE_STOP;
    t->last_error = 0.0;
    t->last_steer = 0.0;
    t->elapsed_stop_frames = 0;

    /*
     * 模拟舵机：误差单位是像素，KP 换算成“度/像素”。
     * 输出限幅 ±35 度，符合轮式/舵机转向的物理范围。
     * Kp 取 0.035：在 0.020（响应弱）与 0.060（抖动被放大 3 倍）之间折中。
     */
    pid_init(&t->pid, 0.035, 0.004, 0.008, -35.0, 35.0);
}

void tracker_reset(Tracker* t)
{
    if (t == 0) {
        return;
    }
    pid_reset(&t->pid);
    t->no_target_frames = 0;
    t->state = TRACK_STATE_STOP;
    t->last_error = 0.0;
    t->last_steer = 0.0;
    t->elapsed_stop_frames = 0;
}

double tracker_update(Tracker* t, int has_target, double error_px, double dt)
{
    double steer = 0.0;

    if (t == 0) {
        return 0.0;
    }

    if (has_target) {
        double effective_error;

        /* 回到有目标：清空丢帧计数 */
        t->no_target_frames = 0;
        t->elapsed_stop_frames = 0;
        t->state = TRACK_STATE_TRACKING;

        /* 死区内视为已对准，误差按 0 处理，但仍维持 TRACKING */
        if (fabs(error_px) < t->deadband_px) {
            effective_error = 0.0;
        } else {
            effective_error = error_px;
        }

        t->last_error = effective_error;
        steer = pid_update(&t->pid, effective_error, dt);
        t->last_steer = steer;
        return steer;
    }

    /* ---- 无目标分支 ---- */
    t->no_target_frames++;
    t->last_error = 0.0; /* 无目标时没有有效偏差，日志与画面统一按 0 记录 */
    pid_reset(&t->pid);  /* 无目标时清积分，防止恢复后突跳 */

    if (t->no_target_frames >= t->stop_confirm_frames) {
        /* 长时间丢失：停车 */
        t->state = TRACK_STATE_STOP;
        t->elapsed_stop_frames++;
        steer = 0.0;
    } else if (t->no_target_frames >= t->lost_confirm_frames) {
        /* 已确认丢失：停止转向，等待重新捕获 */
        t->state = TRACK_STATE_LOST;
        steer = 0.0;
    } else {
        /* 短暂丢帧（<5帧）：保持 TRACKING，转向角减半缓降 */
        t->state = TRACK_STATE_TRACKING;
        steer = t->last_steer * 0.5;
    }

    t->last_steer = steer;
    return steer;
}

void tracker_configure(Tracker* t, double kp, double ki, double kd,
                       double out_min, double out_max,
                       double enter_conf, double exit_conf,
                       int lost_confirm_frames, int stop_confirm_frames)
{
    if (t == 0) {
        return;
    }
    /* pid_init 会同时清零积分与微分历史，避免切换参数时带着旧状态 */
    pid_init(&t->pid, kp, ki, kd, out_min, out_max);
    t->enter_conf = enter_conf;
    t->exit_conf = exit_conf;
    t->lost_confirm_frames = lost_confirm_frames;
    t->stop_confirm_frames = stop_confirm_frames;
}

const char* tracker_state_name(TrackState s)
{
    switch (s) {
    case TRACK_STATE_TRACKING:
        return "TRACKING";
    case TRACK_STATE_LOST:
        return "LOST";
    case TRACK_STATE_STOP:
        return "STOP";
    default:
        return "UNKNOWN";
    }
}

float tracker_conf_gate(const Tracker* t)
{
    if (t == 0) {
        return 0.30f;
    }
    if (t->state == TRACK_STATE_TRACKING) {
        return (float)t->exit_conf;
    }
    return (float)t->enter_conf;
}
