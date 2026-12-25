#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/opencv.hpp>

#ifdef _WIN32
#define NOMINMAX
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#endif

#include "ConfigLoader.h"
#include "FrameQueue.h"
#include "detector.h"
#include "lowpass.h"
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

const char* kWindowName = "vision_pid_monitor (q / ESC to quit)";

/* ===================== 命令行参数 ===================== */

struct Options {
    std::string source = "test.mp4";
    std::string model = "yolov8n.onnx";
    std::string output = "demo_output.mp4";
    std::string log = "run_log.csv";
    bool camera = false;   /* 输入源是摄像头编号 */
    bool record = false;   /* 摄像头模式下额外录制视频 */
    int capture_queue = 8; /* 采集队列容量（离线模式用） */
    std::string config_path;     /* --config 指定的 ini，空表示未指定 */
    bool model_from_cli = false; /* 模型路径是否由命令行显式给出 */
};

void print_usage()
{
    printf(
        "用法:\n"
        "  vision_pid_monitor [视频文件|摄像头编号] [模型] [输出视频] [日志]\n"
        "  vision_pid_monitor --source <视频文件|摄像头编号> [--model M] [--out O] [--log L]\n"
        "                     [--record] [--queue N] [--config C]\n"
        "\n"
        "示例:\n"
        "  vision_pid_monitor                       # 离线模式，读取默认 test.mp4\n"
        "  vision_pid_monitor my_clip.mp4           # 离线模式，指定视频\n"
        "  vision_pid_monitor 0                     # 实时模式，打开 0 号摄像头\n"
        "  vision_pid_monitor --source 1 --record   # 实时模式并录制 demo_output.mp4\n"
        "\n"
        "说明:\n"
        "  输入源为纯数字时按摄像头编号处理，其余按视频文件处理。\n"
        "  实时模式会打开窗口，按 q 或 ESC 退出；默认不录制视频，但照样写 CSV 日志。\n");
}

bool is_uint(const std::string& s)
{
    if (s.empty() || s.size() > 3) {
        return false;
    }
    for (std::size_t i = 0; i < s.size(); ++i) {
        if (s[i] < '0' || s[i] > '9') {
            return false;
        }
    }
    return true;
}

bool parse_args(int argc, char** argv, Options& opt)
{
    std::vector<std::string> positional;
    bool src_set = false;
    bool model_set = false;
    bool out_set = false;
    bool log_set = false;

    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "-h" || a == "--help") {
            print_usage();
            std::exit(0);
        } else if ((a == "-s" || a == "--source") && i + 1 < argc) {
            opt.source = argv[++i];
            src_set = true;
        } else if ((a == "-m" || a == "--model") && i + 1 < argc) {
            opt.model = argv[++i];
            model_set = true;
        } else if ((a == "-o" || a == "--out") && i + 1 < argc) {
            opt.output = argv[++i];
            out_set = true;
        } else if ((a == "-l" || a == "--log") && i + 1 < argc) {
            opt.log = argv[++i];
            log_set = true;
        } else if (a == "--record") {
            opt.record = true;
        } else if ((a == "-c" || a == "--config") && i + 1 < argc) {
            opt.config_path = argv[++i];
        } else if (a == "--queue" && i + 1 < argc) {
            opt.capture_queue = std::atoi(argv[++i]);
        } else if (!a.empty() && a[0] == '-') {
            fprintf(stderr, "[错误] 未知参数: %s\n\n", a.c_str());
            print_usage();
            return false;
        } else {
            positional.push_back(a);
        }
    }

    /* 位置参数保持旧版顺序：视频、模型、输出视频、日志 */
    if (!src_set && positional.size() > 0) {
        opt.source = positional[0];
    }
    if (!model_set && positional.size() > 1) {
        opt.model = positional[1];
    }
    if (!out_set && positional.size() > 2) {
        opt.output = positional[2];
    }
    if (!log_set && positional.size() > 3) {
        opt.log = positional[3];
    }

    opt.model_from_cli = model_set;
    opt.camera = is_uint(opt.source);
    if (opt.capture_queue < 1) {
        opt.capture_queue = 1;
    }
    return true;
}

/* ===================== 绘制 ===================== */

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

void draw_dashed_vline(cv::Mat& img, int x, int dash, const cv::Scalar& color)
{
    for (int y = 0; y < img.rows; y += dash * 2) {
        const int y2 = std::min(y + dash, img.rows - 1);
        cv::line(img, cv::Point(x, y), cv::Point(x, y2), color, 2, cv::LINE_AA);
    }
}

void draw_steer_indicator(cv::Mat& img, double steer_deg, const cv::Scalar& color)
{
    const cv::Point pivot(img.cols / 2, img.rows - 18);
    const double rad = steer_deg * CV_PI / 180.0;
    const int len = static_cast<int>(std::min(img.cols, img.rows) * 0.16);
    const cv::Point tip(pivot.x + static_cast<int>(std::sin(rad) * len),
                        pivot.y - static_cast<int>(std::cos(rad) * len));

    cv::ellipse(img, pivot, cv::Size(len, len), 0, 180, 360, cv::Scalar(90, 90, 90), 2,
                cv::LINE_AA);
    cv::arrowedLine(img, pivot, tip, color, 4, cv::LINE_AA, 0, 0.25);
    cv::circle(img, pivot, 6, color, -1, cv::LINE_AA);
}

void draw_panel_bg(cv::Mat& img, const cv::Rect& rect, double alpha)
{
    cv::Mat roi = img(rect);
    cv::Mat shade(rect.size(), roi.type(), kColorPanel);
    cv::addWeighted(shade, alpha, roi, 1.0 - alpha, 0.0, roi);
}

/* HUD 数据 */
struct HudInfo {
    double avg_fps = 0.0;
    double infer_ms = 0.0;
    double error_px = 0.0;
    double steer_deg = 0.0;
    unsigned long long dropped = 0;
    int frame_index = 0;
    const char* state_text = "UNKNOWN";
    cv::Scalar state_color;
};

/*
 * 在画面上叠加全部可视化元素：
 * 目标框、中心线、目标中心与连线、PID 转向提示、左上角 HUD、右上角状态标签。
 */
void render(cv::Mat& frame, const std::vector<Detection>& dets, bool has_target,
            const Detection& primary, const HudInfo& hud, bool show_drop)
{
    const double center_x = frame.cols * 0.5;

    /* 画面中心线 */
    draw_dashed_vline(frame, static_cast<int>(center_x), 12, kColorCenterLine);

    /* 所有检测框 */
    for (std::size_t i = 0; i < dets.size(); ++i) {
        const Detection& d = dets[i];
        const bool is_primary = has_target && (d.box == primary.box);
        const cv::Scalar box_color = is_primary ? hud.state_color : cv::Scalar(180, 180, 180);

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
        const cv::Point c(static_cast<int>(primary.center.x), static_cast<int>(primary.center.y));
        cv::circle(frame, c, 6, hud.state_color, -1, cv::LINE_AA);
        cv::line(frame, c, cv::Point(static_cast<int>(center_x), c.y), hud.state_color, 2,
                 cv::LINE_AA);
    }

    /* PID 转向提示 */
    draw_steer_indicator(frame, hud.steer_deg, hud.state_color);

    /* 左上角 HUD */
    std::vector<std::string> lines;
    char buf[128];
    snprintf(buf, sizeof(buf), "FPS: %.1f", hud.avg_fps);
    lines.push_back(buf);
    snprintf(buf, sizeof(buf), "INFER: %.1f ms", hud.infer_ms);
    lines.push_back(buf);
    snprintf(buf, sizeof(buf), "STATE: %s", hud.state_text);
    lines.push_back(buf);
    snprintf(buf, sizeof(buf), "STEER: %+.1f deg", hud.steer_deg);
    lines.push_back(buf);
    snprintf(buf, sizeof(buf), "ERR: %+.1f px", hud.error_px);
    lines.push_back(buf);
    if (show_drop) {
        snprintf(buf, sizeof(buf), "DROP: %llu", hud.dropped);
        lines.push_back(buf);
    }

    const int line_h = 26;
    const int panel_h = static_cast<int>(lines.size()) * line_h + 16;
    draw_panel_bg(frame, cv::Rect(12, 12, 300, panel_h), 0.45);

    for (std::size_t i = 0; i < lines.size(); ++i) {
        cv::putText(frame, lines[i], cv::Point(24, 40 + static_cast<int>(i) * line_h),
                    cv::FONT_HERSHEY_SIMPLEX, 0.6, kColorText, 2, cv::LINE_AA);
    }

    /* 右上角状态标签 */
    int sb = 0;
    const cv::Size ss = cv::getTextSize(hud.state_text, cv::FONT_HERSHEY_SIMPLEX, 0.9, 3, &sb);
    const cv::Point sp(frame.cols - ss.width - 30, 58);
    cv::rectangle(frame,
                  cv::Rect(sp.x - 12, sp.y - ss.height - 12, ss.width + 24, ss.height + 24),
                  hud.state_color, cv::FILLED);
    cv::putText(frame, hud.state_text, sp, cv::FONT_HERSHEY_SIMPLEX, 0.9, cv::Scalar(0, 0, 0), 3,
                cv::LINE_AA);
}

/* ===================== 流水线上下文 ===================== */

struct PipelineCtx {
    cv::VideoCapture* cap = nullptr;
    BottleCupDetector* detector = nullptr;
    Tracker* tracker = nullptr;
    Monitor* monitor = nullptr;
    FrameQueue* capture_q = nullptr;
    FrameQueue* display_q = nullptr;
    std::atomic<bool>* running = nullptr;

    int frame_w = 0;
    int frame_h = 0;
    double dt = 1.0 / 25.0;
    bool camera_mode = false;

    /* 仅推理线程访问的统计量 */
    int processed = 0;
    int tracking_frames = 0;
    int lost_frames = 0;
    int stop_frames = 0;
    double last_infer_ms = 0.0;

    /* 误差一阶低通状态（alpha 由配置注入） */
    LowPassFilter error_filter;

    /* 目标超时告警阈值（毫秒），由配置注入 */
    double target_timeout_ms = 800.0;
};

/* ---------------- 采集线程 ---------------- */
void capture_worker(PipelineCtx* ctx)
{
    const Clock::time_point t_start = Clock::now();

    while (ctx->running->load()) {
        cv::Mat frame;
        if (!ctx->cap->read(frame) || frame.empty()) {
            break; /* 视频读完或摄像头中断 */
        }

        Frame f;
        f.image = frame;
        f.timestamp_ms = Ms(Clock::now() - t_start).count();

        if (ctx->capture_q->push(std::move(f)) < 0) {
            break; /* 队列已关闭 */
        }
    }

    ctx->capture_q->close();
}

/* ---------------- 推理与控制线程 ---------------- */
void process_worker(PipelineCtx* ctx)
{
    const Clock::time_point t_start = Clock::now();
    Frame in;

    while (ctx->running->load() && ctx->capture_q->pop(in)) {
        const double now_ms = Ms(Clock::now() - t_start).count();

        /* 1) 检测 */
        const Clock::time_point t_infer = Clock::now();
        std::vector<Detection> dets = ctx->detector->detect(in.image);
        ctx->last_infer_ms = Ms(Clock::now() - t_infer).count();

        Detection primary;
        const float conf_gate = tracker_conf_gate(ctx->tracker);
        const bool has_target = pick_primary(dets, primary, conf_gate);

        /* 2) 监控：FPS 环形窗口 + 目标超时 */
        const double frame_ms = monitor_push_frame(ctx->monitor, now_ms);
        const double avg_fps = monitor_avg_fps(ctx->monitor);

        if (has_target) {
            monitor_mark_target(ctx->monitor, now_ms);
        } else if (monitor_check_timeout(ctx->monitor, now_ms)) {
            printf("[告警] 第 %d 帧起目标丢失超过 %.0f ms\n", ctx->processed,
                   ctx->target_timeout_ms);
        }

        /* 3) 误差低通 + PID + 状态机 */
        const double center_x = ctx->frame_w * 0.5;
        const double raw_error = has_target ? (primary.center.x - center_x) : 0.0;

        if (has_target) {
            ctx->error_filter.update(raw_error);
        } else if (ctx->tracker->state == TRACK_STATE_LOST ||
                   ctx->tracker->state == TRACK_STATE_STOP) {
            /* 确认丢失后才重置，避免单帧丢检让滤波器重新起步 */
            ctx->error_filter.reset();
        }

        const double error_px = ctx->error_filter.value;
        const double steer_deg =
            tracker_update(ctx->tracker, has_target ? 1 : 0, error_px, ctx->dt);

        switch (ctx->tracker->state) {
        case TRACK_STATE_TRACKING:
            ctx->tracking_frames++;
            break;
        case TRACK_STATE_LOST:
            ctx->lost_frames++;
            break;
        case TRACK_STATE_STOP:
            ctx->stop_frames++;
            break;
        }

        /* 4) 渲染 */
        HudInfo hud;
        hud.avg_fps = avg_fps;
        hud.infer_ms = ctx->last_infer_ms;
        hud.error_px = error_px;
        hud.steer_deg = steer_deg;
        hud.dropped = ctx->capture_q->dropped();
        hud.frame_index = ctx->processed;
        hud.state_text = tracker_state_name(ctx->tracker->state);
        hud.state_color = state_color(ctx->tracker->state);

        render(in.image, dets, has_target, primary, hud, ctx->camera_mode);

        /* 5) 落盘 + 投递给显示线程 */
        monitor_log_row(ctx->monitor, hud.state_text, ctx->tracker->last_error, steer_deg,
                        frame_ms);

        ctx->processed++;
        if (ctx->processed % 50 == 0) {
            printf("  已处理 %d 帧，状态=%s，平均 FPS=%.1f，推理 %.1f ms\n", ctx->processed,
                   hud.state_text, avg_fps, ctx->last_infer_ms);
        }

        Frame out;
        out.image = in.image;
        out.timestamp_ms = in.timestamp_ms;
        if (ctx->display_q->push(std::move(out)) < 0) {
            break;
        }
    }

    ctx->display_q->close();
}

}  // namespace

/* ===================== main ===================== */

int main(int argc, char** argv)
{
#ifdef _WIN32
    SetConsoleOutputCP(CP_UTF8);
#endif

    Options opt;
    if (!parse_args(argc, argv, opt)) {
        return 1;
    }

    /* ---- 配置优先级：命令行 > config.ini > 内置默认值 ---- */
    AppConfig cfg;
    {
        std::string cfg_path = opt.config_path;
        std::string cfg_err;
        bool have_cfg = false;

        if (!cfg_path.empty()) {
            /* 显式指定了 --config：文件缺失或非法都必须报错退出，不能静默降级 */
            have_cfg = true;
            if (!ConfigLoader::load(cfg_path, cfg, cfg_err)) {
                fprintf(stderr, "[错误] 配置文件 %s 加载失败：%s\n", cfg_path.c_str(),
                        cfg_err.c_str());
                return 5;
            }
        } else {
            /* 未指定时，若当前目录存在 config.ini 则自动加载 */
            FILE* probe = fopen("config.ini", "rb");
            if (probe != NULL) {
                fclose(probe);
                cfg_path = "config.ini";
                have_cfg = true;
                if (!ConfigLoader::load(cfg_path, cfg, cfg_err)) {
                    fprintf(stderr, "[错误] config.ini 解析失败：%s\n", cfg_err.c_str());
                    return 5;
                }
            }
        }

        printf("[0/4] 配置来源: %s\n",
               have_cfg ? cfg_path.c_str() : "内置默认值（未找到 config.ini）");
    }

    /* 命令行显式给出的模型路径优先于配置文件 */
    if (!opt.model_from_cli) {
        opt.model = cfg.model;
    }

    printf("[1/4] 加载模型: %s\n", opt.model.c_str());
    BottleCupDetector detector;
    if (!detector.load(opt.model)) {
        fprintf(stderr, "[错误] 无法读取模型文件，请确认路径存在且是合法的 ONNX 模型: %s\n",
                opt.model.c_str());
        return 1;
    }

    /* ---- 打开输入源 ---- */
    cv::VideoCapture cap;
    if (opt.camera) {
        const int index = std::atoi(opt.source.c_str());
        printf("[2/4] 打开摄像头: 编号 %d\n", index);
        cap.open(index);
        if (cap.isOpened()) {
            /* 只保留最新一帧，降低驱动层缓冲带来的延迟（部分后端不支持，忽略失败） */
            cap.set(cv::CAP_PROP_BUFFERSIZE, 1);
        }
    } else {
        printf("[2/4] 打开视频: %s\n", opt.source.c_str());
        cap.open(opt.source);
    }

    if (!cap.isOpened()) {
        if (opt.camera) {
            fprintf(stderr, "[错误] 无法打开摄像头 %s，请确认设备存在且未被其他程序占用。\n",
                    opt.source.c_str());
        } else {
            fprintf(stderr, "[错误] 无法打开测试视频: %s\n", opt.source.c_str());
            fprintf(stderr, "        请把视频放到当前目录，或用 --source 指定路径。\n");
        }
        return 2;
    }

    const int frame_w = static_cast<int>(cap.get(cv::CAP_PROP_FRAME_WIDTH));
    const int frame_h = static_cast<int>(cap.get(cv::CAP_PROP_FRAME_HEIGHT));
    double src_fps = cap.get(cv::CAP_PROP_FPS);
    if (!(src_fps > 1.0) || src_fps > 240.0) {
        src_fps = opt.camera ? 30.0 : 25.0;
    }

    if (opt.camera) {
        printf("[2/4] 摄像头就绪: %dx%d @ %.2f fps（实时模式，按 q / ESC 退出）\n", frame_w, frame_h,
               src_fps);
    } else {
        const int total = static_cast<int>(cap.get(cv::CAP_PROP_FRAME_COUNT));
        printf("[2/4] 视频就绪: %dx%d @ %.2f fps, 共 %d 帧（离线模式）\n", frame_w, frame_h, src_fps,
               total);
    }

    /* ---- 输出视频：离线必录，摄像头仅在 --record 时录 ---- */
    const bool write_video = (!opt.camera) || opt.record;
    cv::VideoWriter writer;
    if (write_video) {
        const int fourcc = cv::VideoWriter::fourcc('m', 'p', '4', 'v');
        writer.open(opt.output, fourcc, src_fps, cv::Size(frame_w, frame_h));
        if (!writer.isOpened()) {
            fprintf(stderr, "[错误] 无法创建输出视频: %s\n", opt.output.c_str());
            return 3;
        }
    }

    /* ---- 状态机与监控 ---- */
    Tracker tracker;
    tracker_init(&tracker, frame_w, frame_h);
    tracker_configure(&tracker, cfg.kp, cfg.ki, cfg.kd, cfg.out_min, cfg.out_max,
                      cfg.enter_conf, cfg.exit_conf, cfg.lost_confirm_frames,
                      cfg.stop_confirm_frames);

    Monitor monitor;
    if (!monitor_init(&monitor, opt.log.c_str(), cfg.target_timeout_ms)) {
        fprintf(stderr, "[错误] 无法创建日志文件: %s\n", opt.log.c_str());
        return 4;
    }

    /* ---- 队列：实时丢旧帧，离线阻塞不丢帧 ---- */
    const OverflowPolicy cap_policy =
        opt.camera ? OverflowPolicy::DropOldest : OverflowPolicy::Block;
    /* 实时模式容量取 3，保证推理线程尽量只处理最新画面 */
    const std::size_t cap_capacity =
        opt.camera ? 3u : static_cast<std::size_t>(opt.capture_queue);

    FrameQueue capture_q(cap_capacity, cap_policy);
    FrameQueue display_q(opt.camera ? 2u : 8u,
                         opt.camera ? OverflowPolicy::DropOldest : OverflowPolicy::Block);

    std::atomic<bool> running(true);

    PipelineCtx ctx;
    ctx.cap = &cap;
    ctx.detector = &detector;
    ctx.tracker = &tracker;
    ctx.monitor = &monitor;
    ctx.capture_q = &capture_q;
    ctx.display_q = &display_q;
    ctx.running = &running;
    ctx.frame_w = frame_w;
    ctx.frame_h = frame_h;
    ctx.dt = 1.0 / src_fps;
    ctx.camera_mode = opt.camera;
    ctx.error_filter.alpha = cfg.lpf_alpha;
    ctx.target_timeout_ms = cfg.target_timeout_ms;

    printf("[3/4] 启动流水线: 采集线程 + 推理线程 + 显示线程\n");
    printf("[4/4] 输出=%s，日志=%s\n", write_video ? opt.output.c_str() : "(不录制)",
           opt.log.c_str());

    const Clock::time_point t_all = Clock::now();

    std::thread t_capture(capture_worker, &ctx);
    std::thread t_process(process_worker, &ctx);

    /* ---- 主线程：显示与按键（Windows 下窗口操作放主线程最稳） ---- */
    Frame out;
    while (display_q.pop(out)) {
        if (opt.camera) {
            cv::imshow(kWindowName, out.image);
            const int key = cv::waitKey(1) & 0xFF;
            if (key == 'q' || key == 27 /* ESC */) {
                printf("\n[信息] 收到退出按键，正在停止流水线...\n");
                break;
            }
        } else if (write_video) {
            writer.write(out.image);
        }
    }

    /* ---- 安全退出：置位标志 + 关闭队列唤醒所有阻塞线程，再 join ---- */
    running.store(false);
    capture_q.close();
    display_q.close();
    if (t_capture.joinable()) {
        t_capture.join();
    }
    if (t_process.joinable()) {
        t_process.join();
    }

    if (opt.camera) {
        cv::destroyAllWindows();
    }

    const double wall_ms = Ms(Clock::now() - t_all).count();

    monitor_close(&monitor);
    if (writer.isOpened()) {
        writer.release();
    }
    cap.release();

    printf("\n================ 处理完成 ================\n");
    printf("输入模式    : %s\n", opt.camera ? "实时摄像头" : "离线视频");
    printf("总帧数      : %d\n", ctx.processed);
    printf("平均 FPS    : %.2f\n", monitor_avg_fps(&monitor));
    printf("总耗时      : %.2f s\n", wall_ms / 1000.0);
    printf("TRACKING 帧 : %d\n", ctx.tracking_frames);
    printf("LOST 帧     : %d\n", ctx.lost_frames);
    printf("STOP 帧     : %d\n", ctx.stop_frames);
    printf("超时告警    : %d 次\n", monitor.warn_count);
    if (opt.camera) {
        printf("丢帧计数    : %llu\n", capture_q.dropped());
    }
    if (write_video) {
        printf("输出视频    : %s\n", opt.output.c_str());
    }
    printf("运行日志    : %s\n", opt.log.c_str());
    printf("==========================================\n");

    return 0;
}
