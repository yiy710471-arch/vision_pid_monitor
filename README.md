# vision_pid_monitor

基于 OpenCV DNN 与 YOLOv8n（ONNX）的单目标视觉追踪示例：检测画面中的 `bottle` / `cup`，
用位置式 PID 计算模拟转向角，用 TRACKING / LOST / STOP 三态状态机描述追踪状态，
并统计滑动平均 FPS、做目标超时告警、逐帧写 CSV，最终导出带标注的视频。
约 2k 行 C/C++，附 CTest 单元测试，CMake + MSVC 构建，无第三方 C++ 库。

<p align="left"><img src="assets/demo.gif" width="280" alt="追踪效果演示" /></p>

## 目录结构

```
src/detector.h / detector.cpp      检测：ONNX 推理 + letterbox + 按类 NMS
src/pid_control.h / pid_control.c  控制：位置式 PID + 三态状态机 + 双门限迟滞
src/monitor.h / monitor.c          监控：环形 FPS 窗口 / 超时告警 / CSV 日志
src/frame_queue.h / .cpp           有界线程安全队列（Block / DropOldest）
src/config_loader.h / .cpp         config.ini 解析与校验
src/lowpass.h                      一阶低通滤波器
src/main.cpp                       参数解析 + 三线程流水线 + 画面叠加
tests/test_main.cpp                单元测试（接入 CTest）
config.ini                         可调参数
scripts/                           绘图与指标对比脚本
assets/                            分析图与基线日志
bin/                               编译产物（exe 与 OpenCV DLL 自动拷贝到此）
```

## 实现要点

- **检测**：`readNetFromONNX` 加载，letterbox 等比缩放补边到 640×640 以保持还原坐标的比例；
  兼容 `[1,84,8400]` 与转置两种输出，只保留 `bottle(39)` / `cup(41)`，按类别分别 NMS。
- **控制**：PID 输出限幅 ±35°，饱和时回滚本次积分（抗积分饱和），首帧不计微分项；
  置信度用 0.45 进入 / 0.30 保持的双门限迟滞，误差进 PID 前经 `alpha=0.7` 一阶低通，
  短暂丢帧保持上一帧滤波值，确认进入 LOST / STOP 后才重置。
- **监控**：30 帧环形数组同步维护 `sum_ms`，滑动平均 FPS 为 O(1)；超时告警用闩锁，
  同一次事件只返回一次；`fopen/fprintf` 每帧刷盘，异常退出也不丢数据。
- **流水线**：采集 / 推理控制 / 主线程显示三线程；离线用 `Block` 队列零丢帧，
  摄像头用容量 3 的 `DropOldest` 只保最新帧；退出时置位标志、两个队列 `close()`
  唤醒全部条件变量后再 `join()`，避免生产者与消费者互等。

## 依赖与编译

需要 OpenCV 4.x（官方 Windows 包为 MSVC vc16 ABI，须用 MSVC 编译）、`yolov8n.onnx`、CMake ≥ 3.16。
模型可用 ultralytics 导出：`yolo export model=yolov8n.pt format=onnx imgsz=640 opset=12`。

```powershell
cmake -S . -B build -G "Visual Studio 17 2022" -A x64 -DOpenCV_DIR="<OpenCV_DIR>"
cmake --build build --config Release
```

`OpenCV_DIR` 指向包含 `OpenCVConfig.cmake` 的目录，省略时由 CMake 自动搜索。源码不含本机绝对路径。
`pid_control` 与 `monitor` 保持纯 C（仅依赖 C 标准库），便于向单片机移植；
仓库附带 12 MB 的 `yolov8n.onnx`，克隆后无需自行导出即可直接验证。

## 运行

```powershell
# 离线：默认读当前目录 test.mp4（需自行放置），不弹窗，输出 demo_output.mp4 与 run_log.csv
.\bin\vision_pid_monitor.exe
.\bin\vision_pid_monitor.exe path/to/video.mp4

# 实时：纯数字即摄像头编号，窗口内按 q 或 ESC 退出
.\bin\vision_pid_monitor.exe --source 0
.\bin\vision_pid_monitor.exe --source 0 --record     # 额外录制视频

# 单元测试
ctest --test-dir build -C Release --output-on-failure
```

测试为手写轻量框架，10 个用例 / 75 条断言，覆盖双门限迟滞状态机、PID 限幅与低通防跳变、
`FrameQueue` 的 `Block` / `DropOldest` 与 `close()` 唤醒、`ConfigLoader` 非法值拦截。

参数优先级为 命令行 > `config.ini` > 内置默认值。`config.ini` 存放双门限、PID 增益与限幅、
低通系数、状态机时序与默认模型路径；`--config other.ini` 可指定其他文件，文件非法时程序报错退出。
其余选项见 `--help`。

## 实测效果

测试视频 478 帧。图为横向误差、转向角、单帧耗时三联图，背景色表示该帧状态，非 TRACKING 帧的误差按 NaN 断开。
优化后全程状态分布为 TRACKING 244 / LOST 114 / STOP 120 帧。

优化前（单门限 0.45，`Kp=0.02`）：

![优化前](assets/analysis_before.png)

优化后（双门限 0.45/0.30，`Kp=0.035`，低通 0.7）：

![优化后](assets/analysis_after.png)

| 指标（110–160 帧窗口，仅 TRACKING 口径） | 优化前 | 优化后 |
|---|---|---|
| 误差 \|Δ\| 均值 | 60.05 px | 44.05 px |
| 误差 std | 82.06 px | 70.69 px |
| 转向角 \|Δ\| 均值 | 1.404° | 1.530° |
| 全程 max\|steer\| | 11.067° | 9.164° |
| TRACKING 占比 | 70.1% | 51.0% |

`Kp` 从 0.02 提到 0.035（响应放大 1.75 倍），转向跳变仅微涨约 9%（1.404° → 1.530°），
窗口内误差跳变压低约 26.6%；代价是 `enter_conf=0.45` 滤掉了部分低置信度真目标帧，
TRACKING 占比从 70.1% 降至 51.0%。

基线日志见 `assets/run_log_before.csv` 与 `assets/run_log_after.csv`，可用 `scripts/` 下脚本复算图表。

## 已知限制

- 摄像头模式 `dt` 仍按固定 `1/fps` 近似，CPU 推理在 7 FPS 上下波动时存在时间尺度偏差。
- `Kp` 直接作用于像素误差，未按画面宽度归一化，更换分辨率需重新调参。
- 仅完成单目标 2D 像素级验证，未接串口与真实执行器，快速移动或遮挡下容易跟丢。
