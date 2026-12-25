# 极简视觉追踪与状态监控系统（vision_pid_monitor）

基于 **OpenCV DNN + YOLOv8n(ONNX)** 的单目标视觉追踪演示项目。检测画面中的
`bottle`（瓶子）与 `cup`（杯子），用**位置式 PID** 计算模拟转向角，并通过
**TRACKING / LOST / STOP** 三态状态机描述追踪状态；同时用环形数组统计滑动平均
FPS、做目标超时告警，并把每帧数据写成 CSV，最终导出带可视化标注的视频。

项目规模约 **2020 行核心 C/C++ 源码** + **365 行单元测试**，合计约 **2380 行**，
使用 **CMake** 构建，依赖 OpenCV 4.x 与 YOLOv8n ONNX 模型，无第三方 C++ 库。
代码按职责拆分：检测用 C++（OpenCV DNN），控制与监控模块为纯 C（仅依赖 C 标准库），
便于移植到嵌入式目标；`FrameQueue` 提供线程安全的有界队列，支撑三线程实时流水线；
`ConfigLoader` 手写 ini 解析，把可调参数从源码中抽离到 `config.ini`。

---

## 1. 目录结构

```
vision_pid_monitor/
├── detector.h / detector.cpp     # 模块一：ONNX 目标检测（C++）
├── pid_control.h / pid_control.c # 模块二：位置式 PID + 三态状态机（纯 C）
├── monitor.h / monitor.c         # 模块三：FPS / 超时告警 / CSV 日志（纯 C）
├── FrameQueue.h / FrameQueue.cpp # 模块四：线程安全有界队列（双溢出策略）
├── main.cpp                      # 模块五：参数解析 + 三线程流水线 + 渲染
├── ConfigLoader.h / .cpp         # 模块六：外部配置解析与校验
├── lowpass.h                     # 一阶低通滤波器（头文件实现）
├── config.ini                    # 可调参数（门限 / PID / 低通 / 时序 / 模型路径）
├── tests/test_main.cpp           # 单元测试（10 用例 / 75 断言，接入 CTest）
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

### 5.1 离线视频模式

程序所有输入输出路径都是**相对当前工作目录**的默认值，源码中没有写死任何绝对路径。
默认读取 `test.mp4`，因此需要先把你的测试视频放到项目根目录（该文件不入库）：

```powershell
.\bin\vision_pid_monitor.exe
```

四个位置参数均可自定义，顺序为 **视频 → 模型 → 输出视频 → 日志**。视频在别处、
或文件名不同时，直接把路径传进来即可，例如：

```powershell
.\bin\vision_pid_monitor.exe D:\videos\my_clip.mp4 yolov8n.onnx demo_output.mp4 run_log.csv
```

只传第一个参数就能同时改视频路径并沿用其余默认值：

```powershell
.\bin\vision_pid_monitor.exe D:\videos\my_clip.mp4
```

离线模式**不创建窗口**，逐帧处理并写出 `demo_output.mp4` 与 `run_log.csv`，
用于批量评估，结果可复现。

参数缺省时会有明确提示，例如视频缺失会打印
`[错误] 无法打开测试视频: test.mp4` 并提示传入路径。

### 5.2 摄像头实时模式

输入源写成**纯数字**即按摄像头编号处理，程序会打开实时显示窗口：

```powershell
.\bin\vision_pid_monitor.exe 0                      # 0 号摄像头，最简写法
.\bin\vision_pid_monitor.exe --source 0             # 等价写法
.\bin\vision_pid_monitor.exe --source 0 --record    # 同时录制 demo_output.mp4
.\bin\vision_pid_monitor.exe 0 --log camera_log.csv # 自定义日志，避免覆盖离线结果
.\bin\vision_pid_monitor.exe --help                 # 查看全部参数
```

| 选项 | 说明 |
|---|---|
| `--source` / `-s` | 输入源：视频文件路径，或纯数字摄像头编号 |
| `--model` / `-m` | ONNX 模型路径，默认 `yolov8n.onnx` |
| `--out` / `-o` | 输出视频路径，默认 `demo_output.mp4` |
| `--log` / `-l` | CSV 日志路径，默认 `run_log.csv` |
| `--record` | 摄像头模式下额外录制视频（默认不录，避免文件无限增长） |
| `--queue N` | 离线模式的采集队列容量，默认 8 |
| `--config C` / `-c` | 指定配置文件，默认自动加载当前目录的 `config.ini` |

- 按 **`q` 或 `ESC`** 安全退出：置位运行标志并 `close()` 队列唤醒所有阻塞线程，随后 `join()`，不会卡死。
- 摄像头模式**默认不录视频**，但**照常写 CSV 日志**。
- 左上角 HUD 实时显示 6 项指标：

| HUD 项 | 含义 |
|---|---|
| `FPS` | 推理线程的处理吞吐（滑动平均） |
| `INFER` | 单帧推理耗时（毫秒） |
| `STATE` | 当前状态 TRACKING / LOST / STOP |
| `STEER` | PID 输出的模拟转向角 |
| `ERR` | 目标中心相对中心线的横向误差 |
| `DROP` | 丢帧计数（仅摄像头模式显示） |

### 5.3 运行产物

- `demo_output.mp4` —— 带目标框、中心线、PID 转向指示、FPS 与状态标签的标注视频
- `run_log.csv` —— 逐帧数据日志

两者均被 `.gitignore` 忽略，属于可由源码重新生成的产物。

### 5.4 外部配置文件

根目录的 `config.ini` 集中存放全部可调参数（双门限、PID 增益与限幅、低通系数、状态机时序、默认模型路径）。
程序启动时**自动读取当前目录的 `config.ini`**，也可用 `--config` 指定别的文件：

```powershell
.\bin\vision_pid_monitor.exe                    # 自动加载 ./config.ini
.\bin\vision_pid_monitor.exe --config my.ini    # 指定配置文件
.\bin\vision_pid_monitor.exe --config my.ini 0  # 配置文件 + 摄像头模式
```

**参数优先级：命令行 > `config.ini` > 内置默认值**

| 来源 | 说明 |
|---|---|
| 命令行 | 优先级最高，例如 `--model` 会覆盖配置里的 `model` |
| `config.ini` | 命令行未指定的参数从此读取 |
| 内置默认值 | 配置文件不存在、或文件里缺少某个键时使用 |

**文件格式**：每行 `key = value`，`#` 之后为注释，空行忽略；未出现的键保留内置默认值。

| 键 | 默认值 | 含义 |
|---|---|---|
| `enter_conf` | 0.45 | 进入 TRACKING 的高门限 |
| `exit_conf` | 0.30 | 保持 TRACKING 的低门限，必须 ≤ `enter_conf` |
| `kp` / `ki` / `kd` | 0.035 / 0.004 / 0.008 | PID 增益，均不可为负 |
| `out_min` / `out_max` | -35.0 / 35.0 | 转向角限幅，必须跨零 |
| `lpf_alpha` | 0.7 | 误差低通系数，取值 `[0, 1)` |
| `lost_confirm_frames` | 5 | 连续丢帧多少帧进入 LOST |
| `stop_confirm_frames` | 30 | 连续丢帧多少帧进入 STOP |
| `target_timeout_ms` | 800 | 目标超时告警阈值（毫秒） |
| `model` | `yolov8n.onnx` | 默认模型路径 |

**非法配置直接拦截**：`--config` 指定的文件缺失或解析失败时，程序**报错并退出（退出码 5）**，
不会带着错误参数继续跑。校验覆盖 `exit_conf > enter_conf`（迟滞失效）、负增益、限幅不跨零、
`lpf_alpha` 越界、`stop_confirm_frames <= lost_confirm_frames`、未知键名、缺少 `=`、非数值等，
错误信息带行号，例如：

```
[错误] 配置文件 bad.ini 加载失败：exit_conf(0.5) 不能大于 enter_conf(0.3)，否则双门限迟滞失效
```

> 已兼容 Windows 记事本保存的 UTF-8 BOM，不会因首行带不可见字符而被误报为"未知参数"。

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

### 7.5 FrameQueue（C++，三线程流水线）

`FrameQueue` 是基于 `std::mutex` + `std::condition_variable` 的**有界阻塞队列**，
同时承载"防止延迟堆积"和"保证不丢帧"两种互相矛盾的需求。

```cpp
FrameQueue q(capacity, OverflowPolicy::DropOldest);
int  pushed = q.push(std::move(frame)); // 返回本次丢弃帧数，关闭后返回 -1
bool ok     = q.pop(frame);             // 队列关闭且取空后返回 false
q.close();                              // 唤醒所有阻塞线程
```

**双溢出策略**

| 策略 | 容量 | 队列满时 | 适用场景 |
|---|---|---|---|
| `Block` | 8 | `not_full_.wait()` 阻塞等待 | 离线视频，**零丢帧**，评估结果可复现 |
| `DropOldest` | 3 | 丢弃最旧帧并计数 | 摄像头实时，**只保最新画面**，延迟不堆积 |

**三线程分工**

| 线程 | 职责 |
|---|---|
| 采集线程 | `cap.read()` → 打时间戳 → 推入 `capture_q` |
| 推理控制线程 | 从 `capture_q` 取帧 → 检测 → 双门限 `Tracker` → 误差低通 → PID → 环形 FPS 统计 → 渲染 HUD → 推入 `display_q` |
| 主线程 | 从 `display_q` 取帧 → 摄像头模式 `imshow` + `waitKey(1)`，离线模式 `VideoWriter::write` |

把窗口操作放在主线程是 Windows 上的稳妥做法；`VideoWriter` 也只在主线程写，
避免多线程竞争同一个 writer。

**防死锁退出机制**

退出时序固定为：`running.store(false)` → `capture_q.close()` → `display_q.close()` →
`join()`。`close()` 会同时 `notify_all()` 空队列和满队列两个条件变量，
因此阻塞在 `pop()`（无数据）和阻塞在 `push()`（队列满背压）的线程都能立刻醒来返回，
再由 `join()` 回收，不存在"生产者等空位、消费者等数据"的互等死锁。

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

### 9.2 多线程重构零退化验证

引入三线程流水线后，用同一段 478 帧测试视频以**离线模式**重跑，与重构前逐项对比：

| 指标 | 重构前 | 重构后（流水线） |
|---|---|---|
| TRACKING / LOST / STOP | 244 / 114 / 120 | 244 / 114 / 120 |
| 窗口 110–160 内 TRACKING 帧 | 27 | 27 |
| 误差 \|Δ\| 均值 | 44.05 px | 44.05 px |
| 转向角 \|Δ\| 均值 | 1.530° | 1.530° |
| 超时告警次数 | 5 | 5 |
| `run_log.csv` 字节数 | 17626 B | 17626 B |

CSV 字节数完全一致，说明离线模式在 `Block` 策略下**没有丢帧、没有乱序**，
原有评估流程未发生任何退化。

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

---

## 11. 自动化单元测试

测试用标准 C++ 手写（不依赖 gtest 等第三方框架），通过 CTest 接入，一键运行：

```powershell
ctest --test-dir build -C Release --output-on-failure
```

也可以直接运行测试程序，查看逐用例输出：

```powershell
.\bin\vision_pid_tests.exe
```

当前共 **10 个用例 / 75 条断言**，覆盖 4 类核心逻辑：

| 类别 | 覆盖内容 |
|---|---|
| 双门限迟滞状态机 | 进入/退出 TRACKING 的门限切换、单帧丢检不掉出 TRACKING、连续丢帧依次进入 LOST / STOP、重新检出回到 TRACKING、`tracker_configure` 参数注入与限幅生效 |
| PID 与低通滤波 | 输出限幅在 ±35° 饱和、零增益时输出恒为 0、低通首帧直通（不从 0 起步）、阶跃输入不在一帧内跳到目标值、`reset()` 后重新初始化 |
| FrameQueue | `DropOldest` 丢弃最旧帧且计数正确、`Block` 策略零丢帧并具备满队列背压、`close()` 立即唤醒阻塞中的消费者、关闭后 `push` 返回失败 |
| ConfigLoader | 正常解析与行内注释、缺省键保留默认值、UTF-8 BOM 兼容、8 类非法值拦截（门限倒置 / 负增益 / `lpf_alpha` 越界 / 限幅不跨零 / 帧数关系 / 未知键 / 缺 `=` / 非数值）、文件缺失报错 |

测试目标只链接被测模块（`ConfigLoader`、`FrameQueue`、`pid_control`），不依赖 detector 与 DNN，
整套测试在 1 秒内跑完。CTest 设了 `TIMEOUT 60`：若队列关闭逻辑出现死锁，
会以超时失败的形式暴露，而不是让 CI 永久挂起。
