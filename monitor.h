#ifndef MONITOR_H
#define MONITOR_H

#include <stdio.h>

#include "pid_control.h"

/*
 * 纯 C 风格监控模块：
 *   1) 定长环形数组统计滑动平均 FPS
 *   2) 目标超时告警
 *   3) fopen/fprintf 把每帧状态写入 run_log.csv
 */

#define MON_FPS_WINDOW 30 /* 滑动平均窗口帧数 */
#define MON_PATH_MAX 260

/* 本模块用 C 编译、被 C++ 调用，需关闭名称改编 */
#ifdef __cplusplus
extern "C" {
#endif

/* 定长环形数组，用于计算滑动平均 FPS */
typedef struct {
    double samples[MON_FPS_WINDOW]; /* 每帧耗时（毫秒） */
    int head;                       /* 下一个写入位置 */
    int count;                      /* 已填充数量，最多 MON_FPS_WINDOW */
    double sum_ms;                  /* 当前窗口内耗时总和 */
} FpsRing;

typedef struct {
    FpsRing ring;             /* 滑动平均窗口 */
    FILE* csv;                /* run_log.csv 句柄 */
    char csv_path[MON_PATH_MAX];

    unsigned long frame_index; /* 已处理帧序号，从 0 开始 */
    double last_ts_ms;         /* 上一帧时间戳 */
    double last_target_ts_ms;  /* 最近一次检出目标的时间戳 */
    double timeout_ms;         /* 目标超时阈值 */
    int timeout_latched;       /* 是否已就本次超时告警过，避免刷屏 */
    int warn_count;            /* 累计超时告警次数 */
    int started;               /* 是否已开始计时 */
} Monitor;

/* 打开 CSV 并写表头，成功返回 1 */
int monitor_init(Monitor* m, const char* csv_path, double timeout_ms);

/* 冲刷并关闭 CSV */
void monitor_close(Monitor* m);

/*
 * 记录一帧的耗时并更新环形窗口。
 * 返回本帧耗时（毫秒）。
 */
double monitor_push_frame(Monitor* m, double now_ms);

/* 滑动平均 FPS（窗口不足时按已有样本计算） */
double monitor_avg_fps(const Monitor* m);

/* 当前窗口内的平均单帧耗时（毫秒） */
double monitor_avg_frame_ms(const Monitor* m);

/* 标记本帧检出了目标，刷新最近目标时间 */
void monitor_mark_target(Monitor* m, double now_ms);

/*
 * 检查目标是否超时。超时返回 1（每次超时事件只返回一次 1），否则返回 0。
 */
int monitor_check_timeout(Monitor* m, double now_ms);

/*
 * 写一行 CSV：帧号、状态、误差、转向角、本帧耗时、平均 FPS。
 */
void monitor_log_row(Monitor* m, const char* state, double error_px,
                     double steer_deg, double frame_ms);

#ifdef __cplusplus
}  /* extern "C" */
#endif

#endif /* MONITOR_H */
