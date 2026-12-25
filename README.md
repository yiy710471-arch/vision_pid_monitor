# 极简视觉追踪与状态监控系统（vision_pid_monitor）

基于 **OpenCV DNN + YOLOv8n（ONNX）** 的单目标视觉追踪示例：检测画面中的 `bottle` / `cup`，
用位置式 PID 计算模拟转向角，用 **TRACKING / LOST / STOP** 三态状态机描述追踪状态，
并用环形数组统计滑动平均 FPS、做目标超时告警、逐帧写 CSV，最终导出带标注的视频。

| 维度 | 说明 |
|---|---|
| 规模 | 约 **2.3k 行** C/C++（含 365 行单元测试），无第三方 C++ 库 |
| 构建 | CMake + MSVC，依赖 OpenCV 4.x 与 `yolov8n.onnx` |
| 运行 | 三线程流水线（采集 / 推理控制 / 显示）；离线 `Block` 零丢帧，实时 `DropOldest` 只保最新帧 |
| 参数 | `config.ini` 外部配置；0.45 / 0.30 双门限迟滞 + 误差一阶低通 |
| 测试 | CTest，10 用例 / 75 断言 |

---

## 1. 目录结构

```
vision_pid_monitor/
├── detector.h / detector.cpp     # 模块一：ONNX 目标检测（C++）
├── pid_control.h / pid_control.c # 模块二：位置式 PID + 三态状态机（纯 C）
├── monitor.h / monitor.c         # 模块三：FPS / 超时告警 / CSV 日志（纯 C）
├── FrameQueue.h / FrameQueue.cpp # 模块四：线程安全有界队列（双溢出策略）
├── ConfigLoader.h / .cpp         # 模块五：外部配置解析与校验
├── main.cpp                      # 模块六：参数解析 + 三线程流水线 + 渲染
├── lowpass.h                     # 一阶低通滤波器（头文件实现）
├── config.ini                    # 可调参数（门限 / PID / 低通 / 时序 / 模型路径）
├── tests/test_main.cpp           # 单元测试（接入 CTest）
├── CMakeLists.txt                # 构建脚本
├── scripts/                      # 数据分析脚本（绘图 + 指标对比）
├── yolov8n.onnx                  # 模型（由 ultralytics 导出）
├── test.mp4                      # 输入视频（需自行放置，不入库）
├── bin/                          # 编译产物（exe 与 OpenCV DLL 自动拷贝到此）
└── assets/                       # 分析图与对比用历史 CSV
```

`demo_output.mp4` 与 `run_log.csv` 为运行时产物，不入库。

---

## 2. 环境

| 组件 | 版本 |
|---|---|
| 操作系统 | Windows 10/11 x64 |
| Python | 3.13 |
| CMake | 4.5 |
| 编译器 | MSVC（VS 2022 Build Tools，VCTools 工作负载） |
| OpenCV | 4.10.0 预编译包（vc16） |
| 模型 | `yolov8n.onnx`（opset 12，imgsz 640） |

> OpenCV 官方 Windows 预编译包是 **MSVC(vc16) ABI**，用 MinGW/g++ 链接会因名字改编不兼容而失败，
> 本项目需用 MSVC 编译。

---

## 3. 准备环境

```powershell
# 模型：装 ultralytics 并导出 ONNX，产出 yolov8n.onnx（约 12.3 MB）
python -m pip install ultralytics
yolo export model=yolov8n.pt format=onnx imgsz=640 opset=12

# CMake 与 MSVC 编译器
winget install --id Kitware.CMake -e
winget install --id Microsoft.VisualStudio.2022.BuildTools -e --override "--quiet --wait --add Microsoft.VisualStudio.Workload.VCTools --includeRecommended"
```

OpenCV 解压后需存在：

```
<OpenCV>/build/x64/vc16/lib/opencv_world4100.lib
<OpenCV>/build/x64/vc16/bin/opencv_world4100.dll
```

> 官方 exe 安装包运行时会要求管理员权限，可用 `7zr x opencv-4.10.0-windows.exe -o<临时目录> -y` 解压后移动。

---

## 4. 编译

```powershell
cmake -S . -B build -G "Visual Studio 17 2022" -A x64 -DOpenCV_DIR="D:/opencv/build"
cmake --build build --config Release
```

产物为 `bin/vision_pid_monitor.exe` 与 `bin/vision_pid_tests.exe`，OpenCV DLL 由 CMake 自动拷贝到同目录。

`OpenCV_DIR` 指向包含 `OpenCVConfig.cmake` 的那一层（通常是 `<OpenCV>/build`）。不传时 CMake 会自动搜索，
找不到会给出明确提示。项目本身不写死任何本机绝对路径。

---

## 5. 运行

### 5.1 离线视频

默认读取当前目录的 `test.mp4`（需自行放置，不入库），不创建窗口，逐帧处理并写出视频与日志：

```powershell
.\bin\vision_pid_monitor.exe
.\bin\vision_pid_monitor.exe D:\videos\my_clip.mp4
```

四个位置参数顺序为 **视频 → 模型 → 输出视频 → 日志**：

```powershell
.\bin\vision_pid_monitor.exe my_clip.mp4 yolov8n.onnx demo_output.mp4 run_log.csv
```

### 5.2 摄像头实时

输入源写成纯数字即按摄像头编号处理，会打开实时窗口：

```powershell
.\bin\vision_pid_monitor.exe 0                       # 0 号摄像头
.\bin\vision_pid_monitor.exe --source 0 --record     # 同时录制 demo_output.mp4
.\bin\vision_pid_monitor.exe 0 --log camera_log.csv  # 自定义日志
.\bin\vision_pid_monitor.exe --help
```

| 选项 | 说明 |
|---|---|
| `--source` / `-s` | 视频路径，或纯数字摄像头编号 |
| `--model` / `-m` | 模型路径，默认 `yolov8n.onnx` |
| `--out` / `-o` | 输出视频，默认 `demo_output.mp4` |
| `--log` / `-l` | CSV 日志，默认 `run_log.csv` |
| `--record` | 摄像头模式下额外录制视频（默认不录） |
| `--config` / `-c` | 配置文件路径，默认自动加载 `config.ini` |
| `--queue N` | 离线模式采集队列容量，默认 8 |

按 **`q` 或 `ESC`** 退出；摄像头模式默认不录视频，但照常写 CSV。
左上角 HUD 显示 `FPS`（推理吞吐）、`INFER`（单帧推理耗时）、`STATE`、`STEER`、`ERR`、`DROP`（丢帧计数，仅摄像头）。

### 5.3 外部配置

```powershell
.\bin\vision_pid_monitor.exe                    # 自动加载 ./config.ini
.\bin\vision_pid_monitor.exe --config my.ini    # 指定配置文件
```

**参数优先级：命令行 > `config.ini` > 内置默认值。** 文件格式为 `key = value`，`#` 后为注释，
未出现的键保留内置默认值。

| 键 | 默认值 | 含义 |
|---|---|---|
| `enter_conf` | 0.45 | 进入 TRACKING 的高门限 |
| `exit_conf` | 0.30 | 保持 TRACKING 的低门限，须 ≤ `enter_conf` |
| `kp` / `ki` / `kd` | 0.035 / 0.004 / 0.008 | PID 增益，不可为负 |
| `out_min` / `out_max` | -35.0 / 35.0 | 转向角限幅，须跨零 |
| `lpf_alpha` | 0.7 | 误差低通系数，取值 `[0, 1)` |
| `lost_confirm_frames` | 5 | 连续丢帧多少帧进入 LOST |
| `stop_confirm_frames` | 30 | 连续丢帧多少帧进入 STOP |
| `target_timeout_ms` | 800 | 超时告警阈值 |
| `model` | `yolov8n.onnx` | 默认模型路径 |

`--config` 指定的文件缺失或校验失败时报错退出（退出码 5），不会带错误参数继续运行：

```
[错误] 配置文件 bad.ini 加载失败：exit_conf(0.5) 不能大于 enter_conf(0.3)，否则双门限迟滞失效
```

校验覆盖门限倒置、负增益、限幅不跨零、`lpf_alpha` 越界、帧数关系、未知键、缺少 `=`、非数值。

### 5.4 运行产物

- `demo_output.mp4` —— 带目标框、中心线、PID 转向指示、FPS 与状态标签的标注视频
- `run_log.csv` —— 逐帧日志

---

## 6. 输出与日志

### 6.1 画面叠加

| 元素 | 含义 |
|---|---|
| 矩形框 | 检出的 bottle / cup，标注类别与置信度；主目标用状态色加粗 |
| 黄色竖直虚线 | 画面中心线，PID 的控制目标 |
| 中心圆点 + 横向连线 | 目标实际中心，连线长度即横向偏差 `error_px` |
| 底部半圆箭头 | 模拟转向指示，角度 = PID 输出转向角 |
| 左上角面板 | FPS、推理耗时、状态、转向角、误差、丢帧数 |
| 右上角色块 | 状态：TRACKING 绿 / LOST 橙 / STOP 红 |

### 6.2 run_log.csv

```csv
frame,state,error_px,steer_deg,frame_ms,avg_fps
0,TRACKING,12.50,3.271,41.233,24.25
```

| 字段 | 含义 |
|---|---|
| `frame` | 帧序号（从 0 开始） |
| `state` | 该帧状态：TRACKING / LOST / STOP |
| `error_px` | 低通滤波后的横向偏差（像素，右正左负；死区内记 0），即送入 PID 的误差 |
| `steer_deg` | PID 输出转向角（度，右转为正） |
| `frame_ms` | 该帧处理耗时（毫秒） |
| `avg_fps` | 30 帧滑动窗口平均 FPS |

---

## 7. 实现要点

### 7.1 检测（C++ / OpenCV DNN）

- `readNetFromONNX` 加载，CPU 推理；预处理用 **letterbox**（等比缩放 + 灰边填充到 640×640），保证还原坐标比例一致。
- 兼容 `[1, 84, 8400]` 与转置布局；只保留 `bottle(39)` / `cup(41)`，**按类别分别做 NMS**。
- 输出 `Detection{box, conf, class_id, label, center}`。
- `pick_primary()` 只按传入阈值挑面积最大的框，不保存状态；门限迟滞由 `Tracker` 维护。

### 7.2 PID 与状态机（纯 C）

```
out = Kp * e + Ki * Σ(e·dt) + Kd * (e - e_prev) / dt
```

- 结构体 + 指针传参，无全局变量；输出限幅 ±35°，饱和时回滚积分（抗积分饱和），首帧不计微分项。
- 死区为画面宽度的 2%，`dt = 1/fps` 由视频帧率给出。

| 状态 | 进入条件 | 转向输出 |
|---|---|---|
| `TRACKING` | 检出目标；或连续丢帧 < 5 | 正常 PID；短暂丢帧按上一帧一半缓降 |
| `LOST` | 连续丢帧 5–29 | 归零、清积分，等待重捕 |
| `STOP` | 连续丢帧 ≥ 30 | 归零，判定目标消失 |

**置信度双门限迟滞**（0.45 / 0.30）：

| 当前状态 | 使用门限 | 效果 |
|---|---|---|
| 未处于 TRACKING | `enter_conf = 0.45` | 需较高置信度才进入，挡住低置信度噪声 |
| 已处于 TRACKING | `exit_conf = 0.30` | ≥0.30 即保持，单帧抖动不掉线 |

门限状态存在 `Tracker` 内，通过 `tracker_conf_gate()` 暴露；检测阶段另有 0.25 的 DNN 预筛。

误差在进 PID 前经一阶低通 `y = α·y_prev + (1-α)·x`（`α = 0.7`）。短暂丢帧保持上一帧滤波值，
确认进入 `LOST` / `STOP` 后才重置，避免单帧丢检让滤波器重新起步。

### 7.3 监控（纯 C）

- 定长环形数组 `FpsRing`（30 帧）保存每帧耗时并同步维护 `sum_ms`，滑动平均 FPS 为 O(1)。
- 超时检测用**闩锁**，同一次超时事件只告警一次，目标重捕后解除。
- 日志用标准 `fopen/fprintf/fflush/fclose`，每帧刷盘。

### 7.4 三线程流水线

`FrameQueue` 基于 `std::mutex` + `std::condition_variable`，有界且支持两种满队列策略：

| 策略 | 容量 | 队列满时 | 适用场景 |
|---|---|---|---|
| `Block` | 8 | 阻塞等待空位 | 离线视频，零丢帧，结果可复现 |
| `DropOldest` | 3 | 丢最旧帧并计数 | 摄像头实时，只保最新画面，延迟不堆积 |

| 线程 | 职责 |
|---|---|
| 采集 | `cap.read()` → 打时间戳 → 推入 `capture_q` |
| 推理控制 | 取帧 → 检测 → 双门限 `Tracker` → 低通 → PID → FPS 统计 → 渲染 → 推入 `display_q` |
| 主线程 | 取帧 → 摄像头模式 `imshow` + `waitKey(1)`，离线模式 `VideoWriter::write` |

窗口与 `VideoWriter` 均只在主线程操作。退出时序为 `running.store(false)` → 两个队列 `close()` → `join()`；
`close()` 同时 `notify_all()` 空/满两个条件变量，阻塞在 `pop()` 与 `push()` 的线程都能立即返回。

---

## 8. 单元测试

```powershell
ctest --test-dir build -C Release --output-on-failure
.\bin\vision_pid_tests.exe    # 查看逐用例输出
```

标准 C++ 手写，无测试框架依赖；只链接被测模块（`ConfigLoader` / `FrameQueue` / `pid_control`），1 秒内跑完。
共 **10 用例 / 75 断言**，覆盖 4 类逻辑：

| 类别 | 覆盖内容 |
|---|---|
| 双门限迟滞状态机 | 门限随状态切换、单帧丢检不掉出、连续丢帧进 LOST / STOP、重捕回 TRACKING、参数注入与限幅生效 |
| PID 与低通 | ±35° 限幅饱和、零增益输出为 0、低通首帧直通、阶跃不在一帧跳到目标、`reset()` 重新初始化 |
| FrameQueue | `DropOldest` 丢最旧帧并计数、`Block` 零丢帧与满队列背压、`close()` 唤醒阻塞消费者、关闭后 `push` 失败 |
| ConfigLoader | 正常解析与注释、缺省键保留默认值、BOM 兼容、8 类非法值拦截、文件缺失报错 |

CTest 设 `TIMEOUT 60`，队列关闭若出现死锁会以超时失败暴露，不会永久挂起。

---

## 9. 实测效果

测试视频 478 帧。分析图由 `run_log.csv` 绘制：三联图依次为横向误差、PID 转向角、单帧耗时，
背景色块表示该帧状态；误差曲线在非 TRACKING 帧按 `NaN` 断开，避免把无效帧当 0 画出假跳变。

优化前（单门限 0.45 / `Kp=0.02`）：

![优化前分析图](assets/analysis_before.png)

优化后（双门限 0.45 / 0.30、`Kp=0.035`、低通 0.7）：

![优化后分析图](assets/analysis_after.png)

| 指标（110–160 帧窗口，仅 TRACKING 口径） | 优化前 | 优化后 |
|---|---|---|
| 误差 \|Δ\| 均值 | 60.05 px | 44.05 px |
| 误差 std | 82.06 px | 70.69 px |
| 转向角 \|Δ\| 均值 | 1.404° | 1.530° |
| 全程 max\|steer\| | 11.067° | 9.164° |
| TRACKING 占比 | 70.1% | 51.0% |

双门限 + 低通把窗口内误差跳变压低约四分之一，转向抖动基本持平，最大转向角下降。
代价是 TRACKING 占比从 70.1% 降到 51.0%：该视频中杯子的置信度常落在 0.30–0.45，
`enter_conf=0.45` 会把这类帧判为 LOST / STOP。

基线日志保存在 `assets/run_log_before.csv`，可用于复算。

---

## 10. 排错与调参备忘

| 现象 | 处理 |
|---|---|
| `find_package(OpenCV)` 报策略版本错误 | CMake 4.x 拒绝 `<3.5` 的旧配置，项目已设 `CMAKE_POLICY_VERSION_MINIMUM=3.5` |
| 链接报大量 undefined symbol | 用 MinGW 链接了 MSVC 版 OpenCV，换 MSVC 工具链 |
| 缺 `opencv_world4100.dll` | 确认 POST_BUILD 拷贝成功，或把 `<OpenCV>/build/x64/vc16/bin` 加入 `PATH` |
| 缺 `opencv_videoio_ffmpeg4100_64.dll` | 读写 mp4 依赖该 DLL，需与 exe 同目录 |
| 文件存在却报“无法打开测试视频” | 多为缺上述 FFmpeg DLL，导致无可用视频后端 |
| 全程 LOST / STOP 无检测框 | 视频确实没有 bottle / cup，或置信度偏低；可调低 DNN 预筛阈值 |
| 中文输出乱码 | 程序已设 `CP_UTF8`，请用 Windows Terminal 或新版 PowerShell |

调参过程简记：

- 单门限 0.45 抗闪烁有效，但把大量真实目标一起判丢；降到 0.35 保住了 TRACKING 占比，闪烁却回来了。
- 改为 0.45 进入 / 0.30 退出的迟滞后，两者才好同时成立。
- `Kp` 从 0.02 提到 0.06 使响应明显，但转向抖动被同比放大；回到 0.035 后抖动与基线持平。
- 早期用「丢帧误差补 0 绘线」会造出虚假大跳变，也会让跳变均值虚低，故改为 `NaN` 断线并在统计时按仅 TRACKING 口径。
- Windows 记事本保存的 UTF-8 BOM 会让配置首行键名带不可见字符，已在解析前剥离。

---

## 11. 数据分析脚本

```powershell
python -m pip install pandas matplotlib
python scripts/plot_run_log.py run_log.csv assets/analysis_after.png   # 三联图
python scripts/compare_stats.py                                        # 指标对比
```

路径基于脚本自身位置推导，默认即项目根目录的相对路径。`compare_stats.py` 默认按仅 TRACKING 口径统计，
同时打印「含丢帧补 0」口径作为对照。
