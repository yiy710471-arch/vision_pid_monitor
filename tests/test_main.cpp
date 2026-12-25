/*
 * 轻量级单元测试：不依赖任何测试框架，失败时返回非 0 退出码。
 * 覆盖 ConfigLoader、LowPassFilter、PID、双门限迟滞状态机与 FrameQueue。
 */

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>
#include <thread>

#include "ConfigLoader.h"
#include "FrameQueue.h"
#include "lowpass.h"
#include "pid_control.h"

namespace {

int g_total = 0;
int g_failed = 0;

#define CHECK(cond)                                                                   \
    do {                                                                              \
        ++g_total;                                                                    \
        if (!(cond)) {                                                                \
            ++g_failed;                                                               \
            printf("    [失败] %s:%d  %s\n", __FILE__, __LINE__, #cond);              \
        }                                                                             \
    } while (0)

bool near(double a, double b, double eps = 1e-6)
{
    return std::fabs(a - b) <= eps;
}

/* ---------------- ConfigLoader ---------------- */

void test_config_valid()
{
    AppConfig c;
    std::string err;
    const std::string text =
        "# 注释行\n"
        "\n"
        "enter_conf = 0.5\n"
        "exit_conf = 0.2   # 行内注释\n"
        "kp = 0.1\n"
        "ki = 0\n"
        "kd = 0.02\n"
        "out_min = -20\n"
        "out_max = 20\n"
        "lpf_alpha = 0.6\n"
        "lost_confirm_frames = 3\n"
        "stop_confirm_frames = 10\n"
        "target_timeout_ms = 500\n"
        "model = my.onnx\n";

    CHECK(ConfigLoader::parse(text, c, err));
    CHECK(err.empty());
    CHECK(near(c.enter_conf, 0.5));
    CHECK(near(c.exit_conf, 0.2));
    CHECK(near(c.kp, 0.1));
    CHECK(near(c.ki, 0.0));
    CHECK(near(c.out_min, -20.0));
    CHECK(near(c.out_max, 20.0));
    CHECK(near(c.lpf_alpha, 0.6));
    CHECK(c.lost_confirm_frames == 3);
    CHECK(c.stop_confirm_frames == 10);
    CHECK(near(c.target_timeout_ms, 500.0));
    CHECK(c.model == "my.onnx");
}

void test_config_defaults_kept()
{
    AppConfig c;
    std::string err;
    /* 只写一个键，其余应保持内置默认值 */
    CHECK(ConfigLoader::parse("kp = 0.05\n", c, err));
    CHECK(near(c.kp, 0.05));
    CHECK(near(c.enter_conf, 0.45));
    CHECK(near(c.exit_conf, 0.30));

    /* Windows 记事本保存的 UTF-8 BOM 不应影响首行解析 */
    err.clear();
    AppConfig c2;
    CHECK(ConfigLoader::parse("\xEF\xBB\xBF" "kp = 0.07\n", c2, err));
    CHECK(near(c2.kp, 0.07));
}

void test_config_rejects_illegal()
{
    AppConfig c;
    std::string err;

    /* exit_conf 大于 enter_conf：迟滞失效 */
    err.clear();
    CHECK(!ConfigLoader::parse("enter_conf=0.30\nexit_conf=0.50\n", c, err));
    CHECK(!err.empty());

    /* 负增益 */
    err.clear();
    CHECK(!ConfigLoader::parse("kp=-0.1\n", c, err));
    CHECK(!err.empty());

    /* lpf_alpha 越界 */
    err.clear();
    CHECK(!ConfigLoader::parse("lpf_alpha=1.0\n", c, err));
    err.clear();
    CHECK(!ConfigLoader::parse("lpf_alpha=-0.1\n", c, err));

    /* 输出限幅必须跨零 */
    err.clear();
    CHECK(!ConfigLoader::parse("out_min=5\nout_max=10\n", c, err));

    /* stop 帧数必须大于 lost 帧数 */
    err.clear();
    CHECK(!ConfigLoader::parse("lost_confirm_frames=10\nstop_confirm_frames=10\n", c, err));

    /* 未知键 */
    err.clear();
    CHECK(!ConfigLoader::parse("no_such_key=1\n", c, err));
    CHECK(!err.empty());

    /* 缺少 '=' */
    err.clear();
    CHECK(!ConfigLoader::parse("kp 0.1\n", c, err));

    /* 非数值 */
    err.clear();
    CHECK(!ConfigLoader::parse("kp=abc\n", c, err));

    /* 取值缺失 */
    err.clear();
    CHECK(!ConfigLoader::parse("kp=\n", c, err));

    /* 文件不存在 */
    err.clear();
    CHECK(!ConfigLoader::load("no_such_config_file.ini", c, err));
    CHECK(!err.empty());
}

/* ---------------- LowPassFilter ---------------- */

void test_lowpass_antijump()
{
    LowPassFilter f(0.7);

    /* 首帧直通，不从 0 起步 */
    CHECK(near(f.update(100.0), 100.0));

    /* 第二帧按 alpha 加权：0.7*100 + 0.3*0 = 70 */
    CHECK(near(f.update(0.0), 70.0));

    /* 阶跃输入不会一帧跳到目标值，证明抑制跳变 */
    LowPassFilter g(0.7);
    g.update(0.0);
    const double y = g.update(100.0);
    CHECK(y > 0.0 && y < 100.0);
    CHECK(near(y, 30.0));

    /* reset 后回到未初始化状态 */
    g.reset();
    CHECK(!g.primed);
    CHECK(near(g.update(55.0), 55.0));

    /* alpha = 0 时等价于不滤波 */
    LowPassFilter h(0.0);
    h.update(10.0);
    CHECK(near(h.update(20.0), 20.0));
}

/* ---------------- PID ---------------- */

void test_pid_clamp()
{
    PidController pid;
    pid_init(&pid, 1.0, 0.0, 0.0, -35.0, 35.0);

    /* 正误差远超上限，输出必须被限幅 */
    CHECK(near(pid_update(&pid, 1000.0, 0.033), 35.0));

    pid_reset(&pid);
    CHECK(near(pid_update(&pid, -1000.0, 0.033), -35.0));

    /* 小误差落在限幅内，输出应正比于误差 */
    pid_reset(&pid);
    CHECK(near(pid_update(&pid, 10.0, 0.033), 10.0));

    /* 零增益输出恒为 0 */
    PidController z;
    pid_init(&z, 0.0, 0.0, 0.0, -35.0, 35.0);
    CHECK(near(pid_update(&z, 500.0, 0.033), 0.0));
}

/* ---------------- 双门限迟滞状态机 ---------------- */

void test_hysteresis_gate()
{
    Tracker t;
    tracker_init(&t, 1280, 720);
    tracker_configure(&t, 0.035, 0.004, 0.008, -35.0, 35.0, 0.45, 0.30, 5, 30);

    /* 初始不在 TRACKING，门限应为高门限 enter_conf */
    CHECK(near(tracker_conf_gate(&t), 0.45, 1e-6));

    /* 检出目标后进入 TRACKING，门限切换为低门限 exit_conf */
    tracker_update(&t, 1, 0.0, 1.0 / 30.0);
    CHECK(t.state == TRACK_STATE_TRACKING);
    CHECK(near(tracker_conf_gate(&t), 0.30, 1e-6));

    /* 单帧丢检不应立即掉出 TRACKING */
    tracker_update(&t, 0, 0.0, 1.0 / 30.0);
    CHECK(t.state == TRACK_STATE_TRACKING);

    /* 连续丢检达到 lost_confirm_frames 后进入 LOST，门限回到高门限 */
    for (int i = 1; i < t.lost_confirm_frames; ++i) {
        tracker_update(&t, 0, 0.0, 1.0 / 30.0);
    }
    CHECK(t.state == TRACK_STATE_LOST);
    CHECK(near(tracker_conf_gate(&t), 0.45, 1e-6));

    /* 继续丢检达到 stop_confirm_frames 后进入 STOP */
    int guard = 0;
    while (t.state != TRACK_STATE_STOP && guard < 1000) {
        tracker_update(&t, 0, 0.0, 1.0 / 30.0);
        ++guard;
    }
    CHECK(t.state == TRACK_STATE_STOP);

    /* 重新检出目标应能回到 TRACKING */
    tracker_update(&t, 1, 10.0, 1.0 / 30.0);
    CHECK(t.state == TRACK_STATE_TRACKING);
}

void test_tracker_configure()
{
    Tracker t;
    tracker_init(&t, 640, 480);
    tracker_configure(&t, 0.1, 0.01, 0.02, -20.0, 20.0, 0.5, 0.2, 3, 10);

    CHECK(near(t.pid.kp, 0.1));
    CHECK(near(t.pid.ki, 0.01));
    CHECK(near(t.pid.kd, 0.02));
    CHECK(near(t.pid.out_min, -20.0));
    CHECK(near(t.pid.out_max, 20.0));
    CHECK(near(t.enter_conf, 0.5));
    CHECK(near(t.exit_conf, 0.2));
    CHECK(t.lost_confirm_frames == 3);
    CHECK(t.stop_confirm_frames == 10);

    /* 配置注入后限幅也应生效 */
    tracker_update(&t, 1, 10000.0, 1.0 / 30.0);
    CHECK(near(t.last_steer, 20.0));
}

/* ---------------- FrameQueue ---------------- */

void test_queue_drop_oldest()
{
    FrameQueue q(2, OverflowPolicy::DropOldest);

    for (int i = 0; i < 3; ++i) {
        Frame f;
        f.timestamp_ms = static_cast<double>(i);
        q.push(f);
    }

    /* 容量 2 推入 3 帧，最旧的 1 帧被丢弃 */
    CHECK(q.dropped() == 1);
    CHECK(q.size() == 2);

    Frame out;
    CHECK(q.pop(out));
    CHECK(near(out.timestamp_ms, 1.0)); /* 0 号已被丢弃 */
    CHECK(q.pop(out));
    CHECK(near(out.timestamp_ms, 2.0));

    q.close();
    CHECK(!q.pop(out)); /* 关闭且取空后返回 false，不阻塞 */
}

void test_queue_block_no_loss()
{
    FrameQueue q(1, OverflowPolicy::Block);

    Frame a;
    a.timestamp_ms = 1.0;
    CHECK(q.push(a) == 0);

    /* 队列已满，push 会阻塞；由消费线程取走一帧后解除 */
    std::atomic<bool> push_done(false);
    std::thread consumer([&q]() {
        std::this_thread::sleep_for(std::chrono::milliseconds(80));
        Frame tmp;
        q.pop(tmp);
    });

    Frame b;
    b.timestamp_ms = 2.0;
    q.push(b); /* 阻塞直到 consumer 取走 */
    push_done.store(true);

    consumer.join();

    CHECK(push_done.load());
    CHECK(q.dropped() == 0); /* Block 策略永不丢帧 */

    q.close();
}

void test_queue_close_wakes_blocked()
{
    FrameQueue q(2, OverflowPolicy::Block);
    std::atomic<int> pop_result(-1);

    /* 消费者阻塞在空队列上 */
    std::thread consumer([&q, &pop_result]() {
        Frame f;
        pop_result.store(q.pop(f) ? 1 : 0);
    });

    std::this_thread::sleep_for(std::chrono::milliseconds(80));
    q.close(); /* 必须立刻唤醒阻塞的 pop */
    consumer.join(); /* 若死锁，CTest 超时会让本用例失败 */

    CHECK(pop_result.load() == 0);

    /* 关闭后 push 必须失败 */
    Frame f;
    f.timestamp_ms = 9.0;
    CHECK(q.push(f) == -1);
}

void run(const char* name, void (*fn)())
{
    const int before = g_failed;
    printf("  [用例] %s\n", name);
    fn();
    printf("    -> %s\n", g_failed == before ? "通过" : "存在失败断言");
}

}  // namespace

int main()
{
    printf("==== vision_pid_monitor 单元测试 ====\n");

    run("ConfigLoader 正常解析", test_config_valid);
    run("ConfigLoader 保留默认值", test_config_defaults_kept);
    run("ConfigLoader 拦截非法值", test_config_rejects_illegal);
    run("低通滤波防跳变", test_lowpass_antijump);
    run("PID 输出限幅", test_pid_clamp);
    run("双门限迟滞状态机", test_hysteresis_gate);
    run("Tracker 参数注入", test_tracker_configure);
    run("FrameQueue 丢旧帧", test_queue_drop_oldest);
    run("FrameQueue 阻塞不丢帧", test_queue_block_no_loss);
    run("FrameQueue 关闭唤醒", test_queue_close_wakes_blocked);

    printf("=====================================\n");
    printf("断言通过: %d / %d\n", g_total - g_failed, g_total);
    printf("结果: %s\n", g_failed == 0 ? "全部通过" : "存在失败");

    return g_failed == 0 ? 0 : 1;
}
