#include "ConfigLoader.h"

#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <vector>

namespace {

std::string trim(const std::string& s)
{
    std::size_t b = 0;
    std::size_t e = s.size();
    while (b < e && std::isspace(static_cast<unsigned char>(s[b]))) {
        ++b;
    }
    while (e > b && std::isspace(static_cast<unsigned char>(s[e - 1]))) {
        --e;
    }
    return s.substr(b, e - b);
}

std::string num_to_text(double v)
{
    char buf[64];
    snprintf(buf, sizeof(buf), "%g", v);
    return std::string(buf);
}

/* 严格解析浮点数：必须整段被消费，且结果为有限值 */
bool to_double(const std::string& v, double& out)
{
    if (v.empty()) {
        return false;
    }
    errno = 0;
    char* end = 0;
    const double d = std::strtod(v.c_str(), &end);
    if (end == v.c_str() || *end != '\0' || errno == ERANGE || !std::isfinite(d)) {
        return false;
    }
    out = d;
    return true;
}

/* 严格解析整数 */
bool to_int(const std::string& v, int& out)
{
    if (v.empty()) {
        return false;
    }
    errno = 0;
    char* end = 0;
    const long n = std::strtol(v.c_str(), &end, 10);
    if (end == v.c_str() || *end != '\0' || errno == ERANGE) {
        return false;
    }
    if (n < -100000L || n > 100000L) {
        return false;
    }
    out = static_cast<int>(n);
    return true;
}

}  // namespace

bool ConfigLoader::validate(const AppConfig& c, std::string& error)
{
    if (!(c.enter_conf > 0.0 && c.enter_conf <= 1.0)) {
        error = "enter_conf 必须位于 (0, 1] 区间，当前为 " + num_to_text(c.enter_conf);
        return false;
    }
    if (!(c.exit_conf > 0.0 && c.exit_conf <= 1.0)) {
        error = "exit_conf 必须位于 (0, 1] 区间，当前为 " + num_to_text(c.exit_conf);
        return false;
    }
    if (c.exit_conf > c.enter_conf) {
        error = "exit_conf(" + num_to_text(c.exit_conf) + ") 不能大于 enter_conf(" +
                num_to_text(c.enter_conf) + ")，否则双门限迟滞失效";
        return false;
    }
    if (c.kp < 0.0 || c.ki < 0.0 || c.kd < 0.0) {
        error = "PID 增益不能为负（kp/ki/kd 均需 >= 0），当前 kp=" + num_to_text(c.kp) +
                " ki=" + num_to_text(c.ki) + " kd=" + num_to_text(c.kd);
        return false;
    }
    if (!(c.out_min < 0.0) || !(c.out_max > 0.0)) {
        error = "输出限幅必须满足 out_min < 0 < out_max，当前 out_min=" +
                num_to_text(c.out_min) + " out_max=" + num_to_text(c.out_max);
        return false;
    }
    if (!(c.out_min < c.out_max)) {
        error = "out_min 必须小于 out_max";
        return false;
    }
    if (!(c.lpf_alpha >= 0.0 && c.lpf_alpha < 1.0)) {
        error = "lpf_alpha 必须位于 [0, 1) 区间，当前为 " + num_to_text(c.lpf_alpha);
        return false;
    }
    if (c.lost_confirm_frames < 1) {
        error = "lost_confirm_frames 必须 >= 1，当前为 " +
                num_to_text(static_cast<double>(c.lost_confirm_frames));
        return false;
    }
    if (c.stop_confirm_frames <= c.lost_confirm_frames) {
        error = "stop_confirm_frames(" + num_to_text(static_cast<double>(c.stop_confirm_frames)) +
                ") 必须大于 lost_confirm_frames(" +
                num_to_text(static_cast<double>(c.lost_confirm_frames)) + ")";
        return false;
    }
    if (!(c.target_timeout_ms > 0.0)) {
        error = "target_timeout_ms 必须大于 0，当前为 " + num_to_text(c.target_timeout_ms);
        return false;
    }
    if (c.model.empty()) {
        error = "model 路径不能为空";
        return false;
    }
    return true;
}

bool ConfigLoader::parse(const std::string& text, AppConfig& cfg, std::string& error)
{
    /* 从内置默认值起步：文件里未出现的键保留默认值 */
    AppConfig c;

    /*
     * 兼容 Windows 记事本保存的 UTF-8 BOM：
     * 若不剥离，首行键名会带上前导 0xEF 0xBB 0xBF，
     * 表现为"第 1 行存在未知参数"，很难排查。
     */
    std::size_t begin = 0;
    if (text.size() >= 3 && static_cast<unsigned char>(text[0]) == 0xEF &&
        static_cast<unsigned char>(text[1]) == 0xBB &&
        static_cast<unsigned char>(text[2]) == 0xBF) {
        begin = 3;
    }

    std::istringstream in(text.substr(begin));
    std::string raw;
    int line_no = 0;

    while (std::getline(in, raw)) {
        ++line_no;

        /* 去掉行内注释 */
        const std::size_t hash = raw.find('#');
        std::string line = (hash == std::string::npos) ? raw : raw.substr(0, hash);
        line = trim(line);
        if (line.empty()) {
            continue;
        }

        const std::size_t eq = line.find('=');
        if (eq == std::string::npos) {
            error = "第 " + std::to_string(line_no) + " 行缺少 '=': " + line;
            return false;
        }

        const std::string key = trim(line.substr(0, eq));
        const std::string val = trim(line.substr(eq + 1));

        if (key.empty()) {
            error = "第 " + std::to_string(line_no) + " 行参数名为空";
            return false;
        }
        if (val.empty()) {
            error = "第 " + std::to_string(line_no) + " 行参数 " + key + " 缺少取值";
            return false;
        }

        bool ok = true;
        if (key == "enter_conf") {
            ok = to_double(val, c.enter_conf);
        } else if (key == "exit_conf") {
            ok = to_double(val, c.exit_conf);
        } else if (key == "kp") {
            ok = to_double(val, c.kp);
        } else if (key == "ki") {
            ok = to_double(val, c.ki);
        } else if (key == "kd") {
            ok = to_double(val, c.kd);
        } else if (key == "out_min") {
            ok = to_double(val, c.out_min);
        } else if (key == "out_max") {
            ok = to_double(val, c.out_max);
        } else if (key == "lpf_alpha") {
            ok = to_double(val, c.lpf_alpha);
        } else if (key == "lost_confirm_frames") {
            ok = to_int(val, c.lost_confirm_frames);
        } else if (key == "stop_confirm_frames") {
            ok = to_int(val, c.stop_confirm_frames);
        } else if (key == "target_timeout_ms") {
            ok = to_double(val, c.target_timeout_ms);
        } else if (key == "model") {
            c.model = val;
        } else {
            error = "第 " + std::to_string(line_no) + " 行存在未知参数: " + key;
            return false;
        }

        if (!ok) {
            error = "第 " + std::to_string(line_no) + " 行参数 " + key + " 的取值非法: " + val;
            return false;
        }
    }

    if (!validate(c, error)) {
        return false;
    }

    cfg = c;
    return true;
}

bool ConfigLoader::load(const std::string& path, AppConfig& cfg, std::string& error)
{
    std::ifstream file(path.c_str(), std::ios::in | std::ios::binary);
    if (!file.is_open()) {
        error = "无法打开配置文件: " + path;
        return false;
    }

    std::ostringstream oss;
    oss << file.rdbuf();
    file.close();

    return parse(oss.str(), cfg, error);
}
