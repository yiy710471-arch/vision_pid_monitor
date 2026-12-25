#ifndef PID_CONTROL_H
#define PID_CONTROL_H

/*
 * 纯 C 风格的位置式 PID + 三态状态机（TRACKING / LOST / STOP）。
 * 仅依赖 C 标准库，便于后续移植到 MCU 或嵌入式控制器。
 *
 * 注意：本模块用 C 编译，被 C++ 的 main.cpp 调用，
 * 必须用 extern "C" 关闭 C++ 名称改编，否则链接会报 LNK2019。
 */
#ifdef __cplusplus
extern "C" {
#endif

/* 追踪状态机 */
typedef enum {
    TRACK_STATE_TRACKING = 0, /* 已锁定目标，正常闭环 */
    TRACK_STATE_LOST = 1,     /* 目标丢失，等待重捕 */
    TRACK_STATE_STOP = 2      /* 长时间无目标，停车 */
} TrackState;

/* 位置式 PID 控制器 */
typedef struct {
    double kp;          /* 比例系数 */
    double ki;          /* 积分系数 */
    double kd;          /* 微分系数 */
    double integral;    /* 积分累积量 */
    double prev_error;  /* 上一帧误差，用于微分项 */
    double out_min;     /* 输出下限（负角度） */
    double out_max;     /* 输出上限（正角度） */
    int primed;         /* 是否已有一帧历史，避免首帧微分冲击 */
} PidController;

/* 追踪器：PID + 状态机 + 丢帧计数 */
typedef struct {
    PidController pid;

    int frame_width;          /* 画面宽，用于换算偏差 */
    int frame_height;         /* 画面高 */

    double deadband_px;       /* 中心死区（像素），死区内不修正 */
    int lost_confirm_frames;  /* 连续丢失多少帧后进入 LOST */
    int stop_confirm_frames;  /* 连续丢失多少帧后进入 STOP */
    int no_target_frames;     /* 当前连续无目标帧数 */

    /*
     * 置信度双门限迟滞：
     *   未处于 TRACKING 时用 enter_conf（高门限）才允许进入；
     *   已处于 TRACKING 时只要达到 exit_conf（低门限）就继续保持。
     * 这样单帧置信度在区间内抖动不会导致状态反复跳变。
     */
    double enter_conf;
    double exit_conf;

    TrackState state;
    double last_error;        /* 最近一次有效偏差（像素） */
    double last_steer;        /* 最近一次转向角（度） */
    int elapsed_stop_frames;  /* 处于 STOP 的累计帧数 */
} Tracker;

/* --- PID 基础操作 --- */
void pid_init(PidController* pid, double kp, double ki, double kd,
              double out_min, double out_max);
void pid_reset(PidController* pid);
double pid_update(PidController* pid, double error, double dt);

/* --- 追踪器 / 状态机 --- */
void tracker_init(Tracker* t, int frame_width, int frame_height);
void tracker_reset(Tracker* t);

/*
 * 用外部配置覆盖默认的 PID 增益、输出限幅、置信度双门限与状态机时序。
 * 通常紧跟 tracker_init 调用；会顺带清零积分项与微分历史，
 * 因此不适合在有运行状态时中途调用。
 */
void tracker_configure(Tracker* t, double kp, double ki, double kd,
                       double out_min, double out_max,
                       double enter_conf, double exit_conf,
                       int lost_confirm_frames, int stop_confirm_frames);

/*
 * 每帧调用一次。
 *   has_target : 本帧是否检出目标（1/0）
 *   error_px   : 目标中心相对画面中心线的水平偏差（像素，右正左负）
 *   dt         : 距上一帧的秒数
 * 返回本帧的模拟转向角（度，右转为正）。
 */
double tracker_update(Tracker* t, int has_target, double error_px, double dt);

/* 状态枚举转文字，用于绘制与日志 */
const char* tracker_state_name(TrackState s);

/*
 * 返回当前帧应使用的检测置信度门限。
 * 处于 TRACKING 时返回 exit_conf（低门限，容易保持），
 * 否则返回 enter_conf（高门限，难以进入）。
 * 调用方拿这个值去筛选检测结果即可，迟滞状态全部由 Tracker 维护。
 */
float tracker_conf_gate(const Tracker* t);

#ifdef __cplusplus
}  /* extern "C" */
#endif

#endif  /* PID_CONTROL_H */
