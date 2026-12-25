#include "monitor.h"

#include <string.h>

int monitor_init(Monitor* m, const char* csv_path, double timeout_ms)
{
    size_t n;
    int i;

    if (m == 0 || csv_path == 0) {
        return 0;
    }

    memset(m, 0, sizeof(*m));
    m->timeout_ms = timeout_ms;
    m->timeout_latched = 0;
    m->warn_count = 0;
    m->frame_index = 0;
    m->last_ts_ms = -1.0;
    m->last_target_ts_ms = -1.0;
    m->started = 0;

    m->ring.head = 0;
    m->ring.count = 0;
    m->ring.sum_ms = 0.0;
    for (i = 0; i < MON_FPS_WINDOW; ++i) {
        m->ring.samples[i] = 0.0;
    }

    n = strlen(csv_path);
    if (n >= (size_t)MON_PATH_MAX) {
        return 0;
    }
    memcpy(m->csv_path, csv_path, n + 1);

    m->csv = fopen(m->csv_path, "w");
    if (m->csv == 0) {
        return 0;
    }

    fprintf(m->csv, "frame,state,error_px,steer_deg,frame_ms,avg_fps\n");
    fflush(m->csv);

    return 1;
}

void monitor_close(Monitor* m)
{
    if (m == 0) {
        return;
    }
    if (m->csv != 0) {
        fflush(m->csv);
        fclose(m->csv);
        m->csv = 0;
    }
}

double monitor_push_frame(Monitor* m, double now_ms)
{
    double frame_ms;
    int idx;

    if (m == 0) {
        return 0.0;
    }
    if (!m->started) {
        /* 第一帧没有上一帧参考，跳过耗时统计，避免把 0ms 计入窗口 */
        m->started = 1;
        m->last_ts_ms = now_ms;
        m->frame_index++;
        return 0.0;
    }

    frame_ms = now_ms - m->last_ts_ms;
    if (frame_ms < 0.0) {
        frame_ms = 0.0;
    }
    m->last_ts_ms = now_ms;

    /* 环形数组写入：满了就覆盖最旧的样本，并同步维护 sum */
    idx = m->ring.head;
    if (m->ring.count == MON_FPS_WINDOW) {
        m->ring.sum_ms -= m->ring.samples[idx];
    } else {
        m->ring.count++;
    }
    m->ring.samples[idx] = frame_ms;
    m->ring.sum_ms += frame_ms;
    m->ring.head = (idx + 1) % MON_FPS_WINDOW;

    m->frame_index++;

    return frame_ms;
}

double monitor_avg_fps(const Monitor* m)
{
    double avg_ms;

    if (m == 0 || m->ring.count <= 0 || m->ring.sum_ms <= 0.0) {
        return 0.0;
    }

    avg_ms = m->ring.sum_ms / (double)m->ring.count;
    if (avg_ms <= 0.0) {
        return 0.0;
    }
    return 1000.0 / avg_ms;
}

double monitor_avg_frame_ms(const Monitor* m)
{
    if (m == 0 || m->ring.count <= 0) {
        return 0.0;
    }
    return m->ring.sum_ms / (double)m->ring.count;
}

void monitor_mark_target(Monitor* m, double now_ms)
{
    if (m == 0) {
        return;
    }
    m->last_target_ts_ms = now_ms;
    m->timeout_latched = 0; /* 重新捕获后解除告警闩锁 */
}

int monitor_check_timeout(Monitor* m, double now_ms)
{
    double elapsed;

    if (m == 0) {
        return 0;
    }
    /* 从未检出过目标时，从第一帧开始算超时 */
    if (m->last_target_ts_ms < 0.0) {
        if (m->last_ts_ms < 0.0) {
            return 0;
        }
        elapsed = now_ms - m->last_ts_ms;
    } else {
        elapsed = now_ms - m->last_target_ts_ms;
    }

    if (elapsed >= m->timeout_ms) {
        if (!m->timeout_latched) {
            m->timeout_latched = 1;
            m->warn_count++;
            return 1;
        }
    }
    return 0;
}

void monitor_log_row(Monitor* m, const char* state, double error_px,
                     double steer_deg, double frame_ms)
{
    if (m == 0 || m->csv == 0) {
        return;
    }

    fprintf(m->csv, "%lu,%s,%.2f,%.3f,%.3f,%.2f\n",
            m->frame_index - 1,
            (state != 0) ? state : "UNKNOWN",
            error_px,
            steer_deg,
            frame_ms,
            monitor_avg_fps(m));
    fflush(m->csv);
}
