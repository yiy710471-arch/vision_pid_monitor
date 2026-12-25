# 极简视觉追踪与状态监控系统（vision_pid_monitor）

基于 **OpenCV DNN + YOLOv8n(ONNX)** 的单目标视觉追踪演示项目。检测画面中的
`bottle`（瓶子）与 `cup`（杯子），用**位置式 PID** 计算模拟转向角，并通过
**TRACKING / LOST / STOP** 三态状态机描述追踪状态；同时用环形数组统计滑动平均
FPS、做目标超时告警，并把每帧数据写成 CSV，最终导出带可视化标注的视频。

项目规模约 **1200 行 C/C++ 源码**（4 个模块，含头文件），使用 **CMake** 构建，
依赖 OpenCV 4.x 与 YOLOv8n ONNX 模型，无第三方 C++ 库。
代码按职责拆分：检测用 C++（OpenCV DNN），控制与监控模块为纯 C（仅依赖 C 标准库），
便于移植到嵌入式目标。

---

## 1. 目录结构

```
vision_pid_monitor/
├── detector.h / detector.cpp     # 模块一：ONNX 目标检测（C++）
├── pid_control.h / pid_control.c # 模块二：位置式 PID + 三态状态机（纯 C）
├── monitor.h / monitor.c         # 模块三：FPS / 超时告警 / CSV 日志（纯 C）
├── main.cpp                      # 模块四：串联与可视化输出
├── CMakeLists.txt                # 构建脚本
├── scripts/                      # 数据分析脚本（绘图 + 指标对比）
├── yolov8n.onnx                  # 模型（由 ultralytics 导出）
├── test.mp4                      # 输入测试视频（需自行放置，不入库）
├── bin/                          # 编译产物（exe 与 OpenCV DLL 会自动拷贝到这里）
├── assets/                       # 分析图与对比用历史 CSV
├── demo_output.mp4               # 运行后生成的标注视频
└── run_log.csv                   # 运行后生成的逐帧日志
```

---

## 2. 环境要求

本项目已在以下环境完整验证通过：

| 组件 | 版本 / 路径 |
|---|---|
| 操作系统 | Windows 10/11 x64 |
| Python | 3.13.15 |
| CMake | 4.5.2 |
| C/C++ 编译器 | MSVC（Visual Studio 2022 Build Tools，`Microsoft.VisualStudio.Workload.VCTools`） |
| OpenCV | 4.10.0 预编译包，解压到 `D:/opencv`（即 `D:/opencv/build/x64/vc16`） |
| 模型 | `yolov8n.onnx`（opset 12，imgsz 640） |

> 注意：OpenCV 官方 Windows 预编译包是 **MSVC(vc16) ABI** 构建的。
> 如果用 MinGW/g++ 链接，会因 C++ 名字改编（name mangling）不兼容而链接失败，
> 因此本项目**必须使用 MSVC** 编译。

---

## 3. 从零准备环境

### 3.1 安装 Python 依赖

```powershell
python -m pip install ultralytics
```

### 3.2 导出 YOLOv8n 模型

```powershell
yolo export model=yolov8n.pt format=onnx imgsz=640 opset=12
```

执行成功后会在当前目录生成 `yolov8n.onnx`（约 12.3 MB）。
若文件不存在，程序会直接报错退出，请先确认这一步已完成。

### 3.3 安装 CMake

```powershell
winget install --id Kitware.CMake -e
```

### 3.4 安装 MSVC 编译器

```powershell
winget install --id Microsoft.VisualStudio.2022.BuildTools -e --override "--quiet --wait --add Microsoft.VisualStudio.Workload.VCTools --includeRecommended"
```

### 3.5 准备 OpenCV

下载 `opencv-4.10.0-windows.exe` 后解压，使目录结构为：

```
D:/opencv/build/x64/vc16/lib/opencv_world4100.lib
D:/opencv/build/x64/vc16/bin/opencv_world4100.dll
```

> 该官方包运行时会因清单要求管理员权限而无法直接执行，
> 可用 `7zr x opencv-4.10.0-windows.exe -oD:\_ocv_tmp -y` 解压后再移动目录。

---

## 4. 编译

需要在 **MSVC 环境**下配置，推荐用 Visual Studio 开发者命令行：

```powershell
cmake -S . -B build -G "Visual Studio 17 2022" -A x64
cmake --build build --config Release
```

或者先进入开发者环境再构建：

```powershell
& "C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\Common7\Tools\Launch-VsDevShell.ps1" -Arch amd64
cmake -S . -B build
cmake --build build --config Release
```

编译产物：

```
bin/vision_pid_monitor.exe
bin/opencv_world4100.dll      # CMake 自动拷贝
```

如果 OpenCV 不在系统默认搜索路径下，配置时会报出明确的错误提示，用 `-DOpenCV_DIR` 指定即可
（指向包含 `OpenCVConfig.cmake` 的那一层，通常是 `<OpenCV 解压目录>/build`）：

```powershell
cmake -S . -B build -G "Visual Studio 17 2022" -A x64 -DOpenCV_DIR="D:/opencv/build"
```

也可以先设置环境变量 `OpenCV_DIR`，再执行 `cmake`，效果相同。
项目本身不写死任何本机绝对路径。

---

## 5. 运行

程序所有输入输出路径都是**相对当前工作目录**的默认值，源码中没有写死任何绝对路径。
默认读取 `test.mp4`，因此需要先把你的测试视频放到项目根目录（该文件不入库）：

```powershell
.\bin\vision_pid_monitor.exe
```

四个参数均可自定义，顺序为 **视频 → 模型 → 输出视频 → 日志**。视频在别处、
或文件名不同时，直接把路径传进来即可，例如：

```powershell
.\bin\vision_pid_monitor.exe D:\videos\my_clip.mp4 yolov8n.onnx demo_output.mp4 run_log.csv
```

只传第一个参数就能同时改视频路径并沿用其余默认值：

```powershell
.\bin\vision_pid_monitor.exe D:\videos\my_clip.mp4
```

参数缺省时会有明确提示，例如视频缺失会打印
`[错误] 无法打开测试视频: test.mp4` 并提示传入路径。

运行结束后得到：

- `demo_output.mp4` —— 带目标框、中心线、PID 转向指示、FPS 与状态标签的标注视频
- `run_log.csv` —— 逐帧数据日志

---

## 6. 输出说明

### 6.1 画面叠加元素

| 元素 | 含义 |
|---|---|
| 彩色矩形框 | 检出的 bottle / cup，左上角标注类别与置信度；主目标用状态色、加粗 |
| 黄色竖直虚线 | 画面中心线，PID 的控制目标位置 |
| 目标中心圆点 + 横向连线 | 目标实际中心，连线长度即横向偏差 `error_px` |
| 底部半圆箭头 | 模拟转向指示，箭头角度 = PID 输出转向角 |
| 左上角面板 | 实时 FPS、横向误差、转向角、帧序号 |
| 右上角色块 | 当前状态：`TRACKING` 绿 / `LOST` 橙 / `STOP` 红 |

### 6.2 run_log.csv 字段

```csv
frame,state,error_px,steer_deg,frame_ms,avg_fps
0,TRACKING,12.50,3.271,41.233,24.25
```

| 字段 | 含义 |
|---|---|
| `frame` | 帧序号（从 0 开始） |
| `state` | 该帧状态机状态：TRACKING / LOST / STOP |
| `error_px` | 经一阶低通滤波后的横向偏差（像素，右正左负；死区内按 0 记录），即真正送入 PID 的误差 |
| `steer_deg` | PID 输出的模拟转向角（度，右转为正） |
| `frame_ms` | 该帧处理耗时（毫秒） |
| `avg_fps` | 当前 30 帧滑动窗口平均 FPS |

---

## 7. 模块说明

### 7.1 detector（C++）

```cpp
BottleCupDetector detector;
detector.load("yolov8n.onnx");                    // 读取 ONNX
std::vector<Detection> dets = detector.detect(frame);
```

- `cv::dnn::readNetFromONNX` 加载模型，CPU 后端推理。
- 预处理用 **letterbox**（等比缩放 + 灰边填充到 640×640），而不是直接拉伸，
  保证还原坐标时比例一致。
- YOLOv8 输出为 `[1, 84, 8400]`（4 个框参数 + 80 类分数）；模块同时兼容
  `[1, 8400, 84]` 的转置布局。
- 只保留 COCO 类别 `bottle(39)` 与 `cup(41)`，并**按类别分别做 NMS**，
  避免不同类别互相抑制。
- 输出 `Detection` 结构：`box`（原图坐标框）、`conf`、`class_id`、`label`、`center`。
- `pick_primary()` 只做一件事：按调用方传入的 `min_conf` 阈值，挑出面积最大的框。
  它不保存任何状态，置信度门限的迟滞逻辑由 `Tracker` 维护（见 7.2）。
- 检测阶段仍有 0.25 的 DNN 层预筛（`detector.load()` 的 `conf_threshold`），
  其上再叠加 0.45 / 0.30 的双门限迟滞。

### 7.2 pid_control（纯 C）

```c
Tracker tracker;
tracker_init(&tracker, frame_w, frame_h);
double steer = tracker_update(&tracker, has_target, error_px, dt);
```

位置式 PID：

```
out = Kp * e + Ki * Σ(e·dt) + Kd * (e - e_prev) / dt
```

- 结构体 + 指针传参，无全局变量，便于移植到嵌入式。
- 输出限幅 ±35°，并实现**抗积分饱和**：输出饱和时回滚本次积分累加。
- 首帧不计算微分项（`primed` 标志），避免启动冲击。
- 默认参数：`Kp=0.035, Ki=0.004, Kd=0.008`，死区为画面宽度的 2%。
  `Kp` 取 0.035 是在 `0.020`（转向响应偏弱）与 `0.060`（抖动被放大 3 倍）之间的折中。

三态状态机：

| 状态 | 进入条件 | 转向输出 |
|---|---|---|
| `TRACKING` | 本帧检出目标；或连续丢帧 < 5 帧 | 正常 PID 输出；短暂丢帧时按上一帧的一半缓降 |
| `LOST` | 连续丢帧 ≥ 5 帧且 < 30 帧 | 转向角归零，清空积分，等待重捕 |
| `STOP` | 连续丢帧 ≥ 30 帧 | 转向角归零，判定目标彻底消失 |

从 `LOST`/`STOP` 重新检出目标会立即回到 `TRACKING` 并重置丢帧计数。

**置信度双门限迟滞**（`enter_conf=0.45` / `exit_conf=0.30`）：

| 当前状态 | 使用门限 | 效果 |
|---|---|---|
| 未处于 TRACKING | `enter_conf = 0.45` | 需要较高置信度才允许进入，挡住低置信度噪声 |
| 已处于 TRACKING | `exit_conf = 0.30` | 只要≥0.30 就继续保持，避免单帧抖动反复掉线 |

门限状态存在 `Tracker` 内，通过 `tracker_conf_gate()` 暴露给调用方；
`pick_primary()` 只接收阈值、不保存状态，职责保持单一。

### 7.3 monitor（纯 C）

```c
Monitor mon;
monitor_init(&mon, "run_log.csv", 800.0);   // 超时阈值 800 ms
monitor_push_frame(&mon, now_ms);           // 环形数组记录单帧耗时
monitor_mark_target(&mon, now_ms);          // 刷新最近目标时间
monitor_check_timeout(&mon, now_ms);        // 超时告警（带闩锁，不重复刷屏）
monitor_log_row(&mon, state, error, steer, frame_ms);
```

- **定长环形数组** `FpsRing`（窗口 30 帧）保存每帧耗时，写入时同步维护
  `sum_ms`，因此滑动平均 FPS 是 O(1) 计算。
- 第一帧无参考耗时，不计入窗口。
- 超时检测使用**闩锁**：同一次超时事件只返回一次 `1`，目标重新捕获后解除。
- 日志用标准 `fopen/fprintf/fflush/fclose`，每帧刷盘，异常退出也不会丢数据。

### 7.4 main（C++）

串联流程：

```
读帧 → pick_primary(用 tracker_conf_gate() 给出的双门限)
     → 误差一阶低通滤波（alpha=0.7）
     → monitor.push/mark/check_timeout()
     → tracker_update()（PID + 状态机）
     → 绘制 → VideoWriter 写入 → monitor_log_row()
```

时间推进使用视频源帧率 `dt = 1/fps`，保证离线处理时 PID 行为稳定可复现。
误差低通使用 `y = alpha * y_prev + (1-alpha) * x`，alpha 越大越平滑；
短暂丢帧时保持上一帧滤波值，只有确认进入 `LOST` / `STOP` 后才重置，
避免每次单帧丢检都让滤波器重新起步而制造跳变。

---

## 8. 常见问题

| 现象 | 原因与处理 |
|---|---|
| `find_package(OpenCV)` 报策略版本错误 | CMake 4.x 已拒绝 `<3.5` 的旧配置。本项目 `CMakeLists.txt` 已设置 `CMAKE_POLICY_VERSION_MINIMUM=3.5` |
| 链接报大量 `undefined reference` | 用 MinGW 链接了 MSVC 版 OpenCV，改用 MSVC 工具链 |
| 运行提示缺少 `opencv_world4100.dll` | 确认 CMake 的 POST_BUILD 拷贝成功，或把 `D:/opencv/build/x64/vc16/bin` 加入 `PATH` |
| 运行提示缺少 `opencv_videoio_ffmpeg4100_64.dll` | 读写 mp4 依赖该 FFmpeg 后端 DLL，`CMakeLists.txt` 已一并拷贝；若手动部署，需和 exe 放在同一目录 |
| 报错“无法打开测试视频”但文件确实存在 | 通常是缺 `opencv_videoio_ffmpeg4100_64.dll`，导致 OpenCV 没有可用的视频后端 |
| `[错误] 无法打开测试视频` | 当前工作目录没有 `test.mp4`，把视频放到项目根目录，或显式传入路径 |
| `[错误] 无法读取模型文件` | `yolov8n.onnx` 未导出或路径错误，重新执行第 3.2 步 |
| 全程 LOST / STOP，无检测框 | 视频里确实没有 bottle/cup；可调低 `detector.load()` 的置信度阈值（默认 0.25） |
| 中文控制台输出乱码 | 程序启动已 `SetConsoleOutputCP(CP_UTF8)`，请使用 Windows Terminal 或新版 PowerShell |

---

## 9. 运行效果与数据分析

分析图由 `run_log.csv` 绘制，三联图依次为横向误差、PID 转向角、单帧耗时，
背景色块表示该帧的状态（绿 TRACKING / 黄 LOST / 红 STOP）。
误差曲线在非 TRACKING 帧按 `NaN` 处理断开，避免把无效帧当作 0 画出虚假跳变。

优化前（单门限 `min_conf=0.45`、`Kp=0.02`）：

![优化前分析图](assets/analysis_before.png)

优化后（双门限 `0.45 / 0.30`、`Kp=0.035`、误差低通 `alpha=0.7`）：

![优化后分析图](assets/analysis_after.png)

对应的逐帧日志快照保存在 `assets/run_log_before.csv`，便于复算对比指标。

### 9.1 最终调优对比（仅 TRACKING 帧口径）

基线 A：单门限 `0.45` + `Kp=0.02`；最终 D：双门限 `0.45/0.30` + `Kp=0.035` + 低通 `0.7`。
测试视频 478 帧。

| 全程状态分布 | A 基线 | D 最终 |
|---|---|---|
| TRACKING | 335（70.1%） | 244（51.0%） |
| LOST | 90（18.8%） | 114（23.8%） |
| STOP | 53（11.1%） | 120（25.1%） |

| 110–160 帧窗口 | A 基线 | D 最终 | 变化 |
|---|---|---|---|
| 窗口内 TRACKING 帧 | 49 / 51 | 27 / 51 | −22 |
| 误差 \|Δ\| 均值 | 60.05 px | 44.05 px | −26.6% |
| 误差 std | 82.06 px | 70.69 px | −13.9% |
| 转向角 \|Δ\| 均值 | 1.404° | 1.530° | +9.0% |
| 转向角 std | 1.958° | 2.458° | +25.5% |
| 全程 max\|steer\| | 11.067° | 9.164° | −17.2% |

结论：双门限 + 低通把窗口内的误差跳变压掉了约四分之一，转向角跳变基本回到基线水平
（1.530° vs 1.404°），最大转向角也下降到 9.164°。
代价是 TRACKING 占比由 70.1% 降至 51.0%——双门限要求 0.45 才进入，
本视频中杯子的置信度常落在 0.30~0.45，因此被判为 LOST/STOP 的帧增多。
如需更高的 TRACKING 占比，可下调 `enter_conf`（例如 0.40），或为进入路径也加入多帧确认。

---

## 10. 数据分析脚本

`scripts/` 下两个脚本用于复现第 9 节的图与指标，依赖 `pandas` + `matplotlib`：

```powershell
python -m pip install pandas matplotlib
```

**绘制三联图**（参数：输入 CSV、输出 PNG；缺省为 `run_log.csv` → `assets/analysis_after.png`）：

```powershell
python scripts/plot_run_log.py run_log.csv assets/analysis_after.png
```

**对比两份日志的指标**（参数：基线 CSV、当前 CSV、窗口起、窗口止；
缺省为 `assets/run_log_before.csv`、`run_log.csv`、`110`、`160`）：

```powershell
python scripts/compare_stats.py
```

两个脚本都不含硬编码绝对路径，路径基于脚本自身位置推导，
默认值即项目根目录下的相对路径。`compare_stats.py` 默认按「仅 TRACKING 帧」口径统计，
同时打印「含丢帧补 0」口径作为对照，避免丢帧补 0 拉低跳变均值造成指标虚好。
