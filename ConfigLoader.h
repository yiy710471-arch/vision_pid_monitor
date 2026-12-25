#ifndef CONFIG_LOADER_H
#define CONFIG_LOADER_H

#include <string>

/*
 * 运行参数集合。默认值与根目录 config.ini 的内容一致，
 * 便于"没有配置文件也能直接跑"。
 */
struct AppConfig {
    /* 检测置信度双门限迟滞 */
    double enter_conf = 0.45; /* 进入 TRACKING 的高门限 */
    double exit_conf = 0.30;  /* 保持 TRACKING 的低门限，必须 <= enter_conf */

    /* PID 增益与输出限幅（度） */
    double kp = 0.035;
    double ki = 0.004;
    double kd = 0.008;
    double out_min = -35.0;
    double out_max = 35.0;

    /* 误差一阶低通系数，取值 [0, 1)，越大越平滑 */
    double lpf_alpha = 0.7;

    /* 状态机时序 */
    int lost_confirm_frames = 5;    /* 连续丢失多少帧进入 LOST */
    int stop_confirm_frames = 30;   /* 连续丢失多少帧进入 STOP */
    double target_timeout_ms = 800.0; /* 目标超时告警阈值 */

    /* 默认模型路径 */
    std::string model = "yolov8n.onnx";
};

/*
 * 极简 ini 配置加载器（无第三方依赖）。
 *
 * 文件格式：
 *   - 每行一个 key = value
 *   - 以 # 开头的行为注释，行尾 # 之后的内容也视为注释
 *   - 忽略空行与首尾空白
 *
 * 解析与校验分离：任何非法取值（如 exit_conf > enter_conf、负增益、
 * 越界的 lpf_alpha）都会返回 false 并通过 error 给出可直接打印的原因。
 */
class ConfigLoader {
public:
    /* 从文件加载。文件无法打开、语法错误或取值非法时返回 false */
    static bool load(const std::string& path, AppConfig& cfg, std::string& error);

    /* 解析内存中的文本，便于单元测试 */
    static bool parse(const std::string& text, AppConfig& cfg, std::string& error);

    /* 参数合法性校验，test 可直接调用 */
    static bool validate(const AppConfig& cfg, std::string& error);
};

#endif  // CONFIG_LOADER_H
