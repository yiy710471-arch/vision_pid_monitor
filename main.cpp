#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include <opencv2/opencv.hpp>

#ifdef _WIN32
#define NOMINMAX
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#endif

#include "detector.h"
#include "monitor.h"
#include "pid_control.h"

namespace {

typedef std::chrono::steady_clock Clock;
typedef std::chrono::duration<double, std::milli> Ms;

const cv::Scalar kColorTracking(0, 200, 0);
const cv::Scalar kColorLost(0, 165, 255);
const cv::Scalar kColorStop(0, 0, 255);
const cv::Scalar kColorCenterLine(0, 255, 255);
const cv::Scalar kColorText(255, 255, 255);
const cv::Scalar kColorPanel(40, 40, 40);

cv::Scalar state_color(TrackState s)
{
    switch (s) {
    case TRACK_STATE_TRACKING:
        return kColorTracking;
    case TRACK_STATE_LOST:
        return kColorLost;
    case TRACK_STATE_STOP:
    default:
        return kColorStop;
    }
}

/* 画竖直虚线，作为画面中心线 */
void draw_dashed_vline(cv::Mat& img, int x, int dash, const cv::Scalar& color)
{
    for (int y = 0; y < img.rows; y += dash * 2) {
        const int y2 = std::min(y + dash, img.rows - 1);
        cv::line(img, cv::Point(x, y), cv::Point(x, y2), color, 2, cv::LINE_AA);
    }
}

/* 底部转向指示器：以底边中心为轴，按转向角画箭头 */
void draw_steer_indicator(cv::Mat& img, double steer_deg, const cv::Scalar& color)
{
    const cv::Point pivot(img.cols / 2, img.rows - 18);
    const double rad = steer_deg * CV_PI / 180.0;
    const int len = static_cast<int>(std::min(img.cols, img.rows) * 0.16);
    const cv::Point tip(pivot.x + static_cast<int>(std::sin(rad) * len),
                        pivot.y - static_cast<int>(std::cos(rad) * len));

    /* 上半圆基准弧，便于看出偏转幅度 */
    cv::ellipse(img, pivot, cv::Size(len, len), 0, 180, 360, cv::Scalar(90, 90, 90), 2,
                cv::LINE_AA);
    cv::arrowedLine(img, pivot, tip, color, 4, cv::LINE_AA, 0, 0.25);
    cv::circle(img, pivot, 6, color, -1, cv::LINE_AA);
}

/* 左上角信息面板背景 */
void draw_panel_bg(cv::Mat& img, const cv::Rect& rect, double alpha)
{
    cv::Mat roi = img(rect);
    cv::Mat shade(rect.size(), roi.type(), kColorPanel);
    cv::addWeighted(shade, alpha, roi, 1.0 - alpha, 0.0, roi);
}

}  // namespace

int main(int argc, char** argv)
{
#ifdef _WIN32
    SetConsoleOutputCP(CP_UTF8);
#endif

    const std::string video_path = (argc > 1) ? argv[1] : "test.mp4";
    const std::string model_path = (argc > 2) ? argv[2] : "yolov8n.onnx";
    const std::string output_path = (argc > 3) ? argv[3] : "demo_output.mp4";
    const std::string log_path = (argc > 4) ? argv[4] : "run_log.csv";

    printf("[1/3] 加载模型: %s\n", model_path.c_str());
    BottleCupDetector detector;
    if (!detector.load(model_path)) {
        fprintf(stderr, "[错误] 无法读取模型文件，请确认路径存在且是合法的 ONNX 模型: %s\n",
                model_path.c_str());
        return 1;
    }

    cv::VideoCapture cap(video_path);
    if (!cap.isOpened()) {
        fprintf(stderr, "[错误] 无法打开测试视频: %s\n", video_path.c_str());
        fprintf(stderr, "        请把 test.mp4 放到程序运行目录，或通过第一个参数传入视频路径。\n");
        return 2;
    }

    const int frame_w = static_cast<int>(cap.get(cv::CAP_PROP_FRAME_WIDTH));
    const int frame_h = static_cast<int>(cap.get(cv::CAP_PROP_FRAME_HEIGHT));
    double src_fps = cap.get(cv::CAP_PROP_FPS);
    if (!(src_fps > 1.0) || src_fps > 240.0) {
        src_fps = 25.0;
    }
    const int total_frames = static_cast<int>(cap.get(cv::CAP_PROP_FRAME_COUNT));

    printf("[2/3] 打开视频: %s  (%dx%d @ %.2f fps, 共 %d 帧)\n",
           video_path.c_str(), frame_w, frame_h, src_fps, total_frames);

    cv::VideoWriter writer;
    const int fourcc = cv::VideoWriter::fourcc('m', 'p', '4', 'v');
    writer.open(output_path, fourcc, src_fps, cv::Size(frame_w, frame_h));
    if (!writer.isOpened()) {
        fprintf(stderr, "[错误] 无法创建输出视频: %s\n", output_path.c_str());
        return 3;
    }

    /* 初始化状态机与监控模块 */
    Tracker tracker;
    tracker_init(&tracker, frame_w, frame_h);

    Monitor monitor;
    const double kTargetTimeoutMs = 800.0; /* 超过 800ms 无目标即告警 */
    if (!monitor_init(&monitor, log_path.c_str(), kTargetTimeoutMs)) {
        fprintf(stderr, "[错误] 无法创建日志文件: %s\n", log_path.c_str());
        return 4;
    }

    printf("[3/3] 开始处理，输出视频: %s，日志: %s\n",
           output_path.c_str(), log_path.c_str());

    const Clock::time_point t_start = Clock::now();
    /* 离线按视频帧率推进时间，保证 PID 的 dt 稳定可复现 */
    const double dt = 1.0 / src_fps;

    cv::Mat frame;
    int processed = 0;
    int tracking_frames = 0;
    int lost_frames = 0;
    int stop_frames = 0;

    /* 横向误差的一阶低通滤波状态 */
    const double kErrorLpfAlpha = 0.7;
    double filtered_error = 0.0;
    bool error_filter_primed = false;

    while (cap.read(frame)) {
        if (frame.empty()) {
            break;
        }

        const double now_ms = Ms(Clock::now() - t_start).count();

        /* --- 1) 检测 --- */
        std::vector<Detection> dets = detector.detect(frame);

        Detection primary;
        /*
         * 双门限迟滞：门限值由 Tracker 的状态决定，
         * 未追踪时用高门限(0.45)进入，已追踪时用低门限(0.30)保持。
         */
        const float conf_gate = tracker_conf_gate(&tracker);
        const bool has_target = pick_primary(dets, primary, conf_gate);

        /* --- 2) 监控：帧率 + 目标超时 --- */
        const double frame_ms = monitor_push_frame(&monitor, now_ms);
        const double avg_fps = monitor_avg_fps(&monitor);

        if (has_target) {
            monitor_mark_target(&monitor, now_ms);
        } else if (monitor_check_timeout(&monitor, now_ms)) {
            printf("[告警] 第 %d 帧起目标丢失超过 %.0f ms\n", processed, kTargetTimeoutMs);
        }

        /* --- 3) PID + 状态机 --- */
        const double center_x = frame_w * 0.5;
        const double raw_error = has_target ? (primary.center.x - center_x) : 0.0;

        /*
         * 一阶低通滤波：y = alpha * y_prev + (1 - alpha) * x
         * alpha 越大越平滑，用于抑制检测框抖动带来的误差毛刺。
         * 短暂丢帧时保持上一帧滤波值（不重置），只有确认丢失进入 LOST / STOP 后才重置，
         * 否则每次单帧丢检都会让滤波器重新起步，反而制造 0 -> 大值 的跳变。
         */
        if (has_target) {
            if (!error_filter_primed) {
                filtered_error = raw_error;
                error_filter_primed = true;
            } else {
                filtered_error =
                    kErrorLpfAlpha * filtered_error + (1.0 - kErrorLpfAlpha) * raw_error;
            }
        } else if (tracker.state == TRACK_STATE_LOST || tracker.state == TRACK_STATE_STOP) {
            filtered_error = 0.0;
            error_filter_primed = false;
        }
        const double error_px = filtered_error;

        const double steer_deg = tracker_update(&tracker, has_target ? 1 : 0, error_px, dt);

        switch (tracker.state) {
        case TRACK_STATE_TRACKING:
            tracking_frames++;
            break;
        case TRACK_STATE_LOST:
            lost_frames++;
            break;
        case TRACK_STATE_STOP:
            stop_frames++;
            break;
        }

        /* --- 4) 绘制 --- */
        const cv::Scalar color = state_color(tracker.state);

        /* 画面中心线 */
        draw_dashed_vline(frame, static_cast<int>(center_x), 12, kColorCenterLine);

        /* 所有检测框 */
        for (size_t i = 0; i < dets.size(); ++i) {
            const Detection& d = dets[i];
            const bool is_primary = has_target && (d.box == primary.box);
            const cv::Scalar box_color = is_primary ? color : cv::Scalar(180, 180, 180);

            cv::rectangle(frame, d.box, box_color, is_primary ? 3 : 1, cv::LINE_AA);

            char buf[96];
            snprintf(buf, sizeof(buf), "%s %.2f", d.label.c_str(), d.conf);
            int baseline = 0;
            const cv::Size ts = cv::getTextSize(buf, cv::FONT_HERSHEY_SIMPLEX, 0.6, 2, &baseline);
            const cv::Point tl(d.box.x, std::max(d.box.y - 6, ts.height + 4));
            cv::rectangle(frame, cv::Rect(tl.x, tl.y - ts.height - 4, ts.width + 8, ts.height + 8),
                          box_color, cv::FILLED);
            cv::putText(frame, buf, cv::Point(tl.x + 4, tl.y - 4), cv::FONT_HERSHEY_SIMPLEX, 0.6,
                        cv::Scalar(0, 0, 0), 2, cv::LINE_AA);
        }

        /* 主目标中心点 + 到中心线的连线 */
        if (has_target) {
            cv::circle(frame, cv::Point(static_cast<int>(primary.center.x),
                                        static_cast<int>(primary.center.y)),
                       6, color, -1, cv::LINE_AA);
            cv::line(frame,
                     cv::Point(static_cast<int>(primary.center.x),
                               static_cast<int>(primary.center.y)),
                     cv::Point(static_cast<int>(center_x), static_cast<int>(primary.center.y)),
                     color, 2, cv::LINE_AA);
        }

        /* PID 转向提示 */
        draw_steer_indicator(frame, steer_deg, color);

        /* 左上角信息面板 */
        const cv::Rect panel(12, 12, 300, 132);
        draw_panel_bg(frame, panel, 0.45);

        char line_buf[128];
        snprintf(line_buf, sizeof(line_buf), "FPS: %.1f", avg_fps);
        cv::putText(frame, line_buf, cv::Point(24, 40), cv::FONT_HERSHEY_SIMPLEX, 0.7, kColorText,
                    2, cv::LINE_AA);

        snprintf(line_buf, sizeof(line_buf), "ERROR: %+.1f px", error_px);
        cv::putText(frame, line_buf, cv::Point(24, 68), cv::FONT_HERSHEY_SIMPLEX, 0.6, kColorText,
                    2, cv::LINE_AA);

        snprintf(line_buf, sizeof(line_buf), "STEER: %+.1f deg", steer_deg);
        cv::putText(frame, line_buf, cv::Point(24, 94), cv::FONT_HERSHEY_SIMPLEX, 0.6, kColorText,
                    2, cv::LINE_AA);

        snprintf(line_buf, sizeof(line_buf), "FRAME: %d", processed);
        cv::putText(frame, line_buf, cv::Point(24, 120), cv::FONT_HERSHEY_SIMPLEX, 0.6,
                    kColorText, 2, cv::LINE_AA);

        /* 右侧状态标签 */
        const char* state_text = tracker_state_name(tracker.state);
        int sb = 0;
        const cv::Size ss =
            cv::getTextSize(state_text, cv::FONT_HERSHEY_SIMPLEX, 0.9, 3, &sb);
        const cv::Point sp(frame.cols - ss.width - 30, 58);
        cv::rectangle(frame,
                      cv::Rect(sp.x - 12, sp.y - ss.height - 12, ss.width + 24, ss.height + 24),
                      color, cv::FILLED);
        cv::putText(frame, state_text, sp, cv::FONT_HERSHEY_SIMPLEX, 0.9, cv::Scalar(0, 0, 0), 3,
                    cv::LINE_AA);

        /* --- 5) 落盘 --- */
        writer.write(frame);
        monitor_log_row(&monitor, tracker_state_name(tracker.state), tracker.last_error,
                        steer_deg, frame_ms);

        processed++;
        if (processed % 50 == 0) {
            printf("  已处理 %d 帧，状态=%s，平均 FPS=%.1f\n", processed,
                   tracker_state_name(tracker.state), avg_fps);
        }
    }

    monitor_close(&monitor);
    writer.release();
    cap.release();

    const double wall_ms = Ms(Clock::now() - t_start).count();

    printf("\n================ 处理完成 ================\n");
    printf("总帧数      : %d\n", processed);
    printf("平均 FPS    : %.2f\n", monitor_avg_fps(&monitor));
    printf("总耗时      : %.2f s\n", wall_ms / 1000.0);
    printf("TRACKING 帧 : %d\n", tracking_frames);
    printf("LOST 帧     : %d\n", lost_frames);
    printf("STOP 帧     : %d\n", stop_frames);
    printf("超时告警    : %d 次\n", monitor.warn_count);
    printf("输出视频    : %s\n", output_path.c_str());
    printf("运行日志    : %s\n", log_path.c_str());
    printf("==========================================\n");

    return 0;
}
