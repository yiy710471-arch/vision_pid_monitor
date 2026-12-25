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

#define MON_FPS_WINDOW 30
#define MON_PATH_MAX 260

/* 本模块用 C 编译、被 C++ 调用，需关闭名称改编 */
#ifdef __cplusplus
extern "C" {
#endif

/* 定长环形数组，用于计算滑动平均 FPS */
typedef struct {
    double samples[MON_FPS_WINDOW];
    int head;
    int count;
    double sum_ms;
} FpsRing;

typedef struct {
    FpsRing ring;
    FILE* csv;
    char csv_path[MON_PATH_MAX];

    unsigned long frame_index;
    double last_ts_ms;
    double last_target_ts_ms;
    double timeout_ms;
    int timeout_latched; /* 是否已就本次超时告警过，避免刷屏 */
    int warn_count;
    int started;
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

double monitor_avg_frame_ms(const Monitor* m);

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
