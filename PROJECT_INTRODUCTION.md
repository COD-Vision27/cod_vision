# 项目介绍与核心主逻辑详解

[项目首页](README.md) · [脚本与工具使用手册](SCRIPTS_GUIDE.md) · [44 字节串口通信手册](SERIAL_IMU_GUIDE.md) · [配置文件说明](configs/README.md)

本文档系统阐述 `cod_vision`（基于同济大学 [TongjiSuperPower/sp_vision_25](https://github.com/TongjiSuperPower/sp_vision_25) 重构收敛的**纯实机最终执行版本**）的软件架构、多线程实时流水线、44 字节串口通信、深度学习与空间几何解算、11 维整车旋转 EKF、双轴受约束 TinyMPC 轨迹规划、能量机关打符模块以及相机内参/手眼标定数学原理。关于一键编译、实车脚本参数与 CTest 验收矩阵，请参阅 [脚本与工具使用手册](SCRIPTS_GUIDE.md)。

---

## 目录

1. [分层架构与全仓模块职责](#第-1-章分层架构与全仓模块职责)
2. [并发线程模型、双姿态同步与无损异步流水线](#第-2-章并发线程模型双姿态同步与无损异步流水线)
3. [工业相机采集与 44 字节 SP 串口通信协议](#第-3-章工业相机采集与-44-字节-sp-串口通信协议)
4. [装甲板检测（YOLOV5/V8/11 + 传统精修）与空间解算（Solver V2）](#第-4-章装甲板检测yolov5v811--传统精修与空间解算solver-v2)
5. [Tracker 11 维整车 EKF、Planner 双轴 TinyMPC、火控与能量机关](#第-5-章tracker-11-维整车-ekfplanner-双轴-tinympc火控与能量机关)
6. [相机内参与两阶段手眼标定原理及核心 YAML 配置表](#第-6-章相机内参与两阶段手眼标定原理及核心-yaml-配置表)

---

## 第 1 章：分层架构与全仓模块职责

### 1.1 设计定位与分层视图

本仓库面向车载工控机（Ubuntu x86_64 / aarch64）直接部署运行，剔除了所有离线训练、图形仿真器与外部包装冗余，所有实机控制程序与离线录像复盘工具共享同一套核心算法静态库 `sp_vision_core`（定义于 [cmake/vision_core.cmake](cmake/vision_core.cmake)），确保离线测试与赛场实车行为严格一致。

```mermaid
flowchart TB
  subgraph ENTRY["应用与联调入口层 (src/ · calibration/ · tests/)"]
    E1["standard_mpc\n正式比赛主程序 (自瞄 + 打符)"]
    E2["tracking_test\n双门禁前置 + 100Hz 死锁禁火纯跟踪"]
    E3["main_logic_test\n全链路可视化 HUD 弹窗 (--no-gimbal / --video)"]
    E4["gimbal_serial_test\n44B 串口只读监控 / 回环 / 定点测试"]
    E5["auto_calibrate_camera\n棋盘格内参 + 装车手眼两阶段自主标定"]
  end

  subgraph ALGO["核心感知与规划算法层 (sp_vision_core · auto_buff)"]
    A1["tasks/auto_aim/yolo + yolos/\nOpenVINO YOLOV5/V8/11 + 双槽异步流水线"]
    A2["tasks/auto_aim/detector + classifier\n传统灯条亚像素角点精修 + TinyResNet 分类"]
    A3["tasks/auto_aim/solver\nIPPE PnP + 手眼坐标链 + V2 抛物线偏航角优化"]
    A4["tasks/auto_aim/tracker + target\n四态机 + 11维整车旋转 EKF + NIS 卡方保护"]
    A5["tasks/auto_aim/planner + tinympc/\n2次飞行时间迭代 + 100步参考轨迹 + 双轴 ADMM"]
    A6["tasks/auto_buff/\nYOLO11_BUFF 扇叶检测 + 正弦转速拟合 + 打符瞄准"]
  end

  subgraph HAL["硬件驱动与协议抽象层 (io/)"]
    H1["io::Camera\nHikRobot MVS / MindVision 热恢复取流"]
    H2["io::Gimbal\n44B SP...0x0D 帧同步 (uart44 / quaternion44)"]
    H3["io::USBCamera + tasks/omniperception\n可选多 USB 相机全向感知"]
  end

  subgraph INFRA["公共数学与工程基础设施层 (tools/)"]
    T1["ThreadSafeQueue / ExtendedKalmanFilter / Trajectory / RansacSineFitter"]
    T2["Recorder (可选异步录像) / Plotter / Logger / Exiter / YAML"]
  end

  ENTRY --> ALGO
  ENTRY --> HAL
  ALGO --> INFRA
  HAL --> INFRA
```

### 1.2 目录与核心模块职责矩阵

| 目录 / 模块 | 关键源码位置 | 核心职责 |
|---|---|---|
| **实机主入口** | [src/standard_mpc.cpp](src/standard_mpc.cpp)、[src/tracking_test.cpp](src/tracking_test.cpp)、[src/main_logic_test.cpp](src/main_logic_test.cpp)、[src/auto_aim_debug_mpc.cpp](src/auto_aim_debug_mpc.cpp) | 赛场正式控制主循环、禁发射跟随验收、无云台/录像可视化干跑与 Plotter 调参入口 |
| **自瞄算法核心** | [tasks/auto_aim/](tasks/auto_aim/) | `YOLO` 多模型推理封装、`Detector` 灯条精修、`Solver` PnP 空间解算、`Tracker`/`Target` 11 维整车 EKF、`Planner` 双轴受约束 TinyMPC 与开火窗口判据 |
| **能量机关模块** | [tasks/auto_buff/](tasks/auto_buff/) | `Buff_Detector`（`YOLO11_BUFF`）、`Solver`、`SmallTarget`/`BigTarget` 转速辨识与 `Aimer` 超前弹道瞄准（由 CMake `SP_BUILD_BUFF` 控制） |
| **全向感知（可选）** | [tasks/omniperception/](tasks/omniperception/) | 多路辅助相机检测队列与视场角方位估计，仅提供观测引导，控制权统一归属 `Planner`（`SP_BUILD_OMNIPERCEPTION`） |
| **相机与串口驱动** | [io/camera.cpp](io/camera.cpp)、[io/hikrobot/](io/hikrobot/)、[io/mindvision/](io/mindvision/)、[io/gimbal/](io/gimbal/) | 海康/迈德威视工业相机断流自恢复驱动、44 字节 `uart44` / `quaternion44` 串口收发与无串口纯函数编码器 |
| **标定与视频工具** | [calibration/auto_calibrate_camera.cpp](calibration/auto_calibrate_camera.cpp)、[calibration/capture.cpp](calibration/capture.cpp)、[calibration/split_video.cpp](calibration/split_video.cpp) | 棋盘格两阶段自主内参+手眼标定、对称圆点板分步标定工具链与赛场 `AVI+TXT` 按帧原子裁剪工具 |
| **基础工具与测试** | [tools/](tools/)、[tests/](tests/)、[scripts/](scripts/)、[configs/](configs/) | 无锁/有界线程安全队列、通用 EKF、抛体弹道、异步录像器、源码清单校验、9 项自动化 CTest 与实车脚本 |

### 1.3 四大实机运行与调试程序对比

| 入口程序 | 源码文件 | 硬件依赖 | 并发模型 | 串口发送与开火安全门控 | 适用场景 |
|---|---|---|---|---|---|
| `standard_mpc` | [src/standard_mpc.cpp](src/standard_mpc.cpp) | 真实 `io::Camera` + `io::Gimbal` | 视觉主线程（支持双槽异步推理）+ 100 Hz `sleep_until` 规划线程 | 实发控制与开火指令（`mode = 0/1/2`） | 正式比赛运行（支持 `IDLE` / `AUTO_AIM` / `SMALL_BUFF` / `BIG_BUFF` 自动切换与可选 `Recorder`） |
| `tracking_test` | [src/tracking_test.cpp](src/tracking_test.cpp) | 真实相机 + 串口（或 `--self-test` 虚拟 PTY + 录像） | 前置 Gate1（串口在线只读）+ Gate2（相机与主逻辑探针）→ 100 Hz 跟踪线程 | 默认实发跟随帧（支持 `--dry-run`）；**代码硬锁 `fire=false` 且逐帧断言 `frame[2] != 2`**，断流/退出自动发零帧 | 上车首次联调检验云台转向极性、跟随延迟与稳态误差，物理杜绝误发射 |
| `main_logic_test` | [src/main_logic_test.cpp](src/main_logic_test.cpp) | 真实硬件，或 `--no-gimbal` 虚拟姿态 / `--video` 离线源 | 实机模式 100 Hz `plan_thread`；离线视频模式同步调用 `plan_at` | **默认 `DRY-RUN` 零字节下发**；仅显式传 `--send` 才发跟随帧且强制禁火 | 桌面/实车弹窗检查检测框、绿色 EKF 重投影框、红十字弹道预测点与 44B 待发帧十六进制预览 |
| `gimbal_serial_test` | [tests/gimbal_serial_test.cpp](tests/gimbal_serial_test.cpp) | 仅 `io::Gimbal`（支持 `--self-test` `openpty` 回环） | 单线程实时状态统计与可选定时发送 | **默认严格只读（`tx_attempts = 0`）**；支持 `--check-live`、`--send-zero`、`--send-angles`（禁火，退出清零） | 电控串口波特率、协议帧头帧尾、欧拉角极性/单位核对与串口缺失排障 |

---

## 第 2 章：并发线程模型、双姿态同步与无损异步流水线

### 2.1 端到端异步并发数据流图

系统将**串口高频接收（~200–1000 Hz）**、**工业相机取图（USB 3.0 满帧 150 FPS）**、**OpenVINO 深度学习双槽异步流水线**与**100 Hz 云台轨迹规划线程**解耦在独立时钟域中，通过容量为 `1` 的最新元素覆盖队列消除陈旧帧积压延迟：

```mermaid
flowchart LR
  subgraph HW["硬件采集与串口接收时钟域"]
    CAM["io::Camera 取图线程\nHikRobot / MindVision\nThreadSafeQueue<CameraData, true>(1)"]
    RX["io::Gimbal::read_thread\n44B SP...0x0D 逐字节同步\n历史队列 queue_(1000) + latest_pose()"]
  end

  subgraph VIS["视觉感知主线程 (async_infer 双槽乒乓流水线)"]
    SUB["submit_async(img_k, t_k)\n写入空闲槽 input_buf[s]\n启动 InferRequest[s].start_async()"]
    POP["pop_async() 严格 FIFO 取出帧 k-1\nwait() + NMS + 传统灯条精修"]
    POSE["延后姿态插值绑定\nq_{k-1} = gimbal.q(t_{k-1})\nsolver.set_R_gimbal2world(q_{k-1})"]
    SOLVE_TRK["Solver::solve (IPPE + V2 optimize_yaw)\n+ Tracker::track (11维整车 EKF)"]
  end

  TQ["target_queue\nThreadSafeQueue<optional<Target>, true>(1)\n仅保留最新 EKF 目标快照"]

  subgraph PLAN["100 Hz 控制规划时钟域 (sleep_until 固定 10ms 节拍)"]
    MPC["Planner::plan\n决策延迟 + 2次飞行时间迭代\n100步参考轨迹 + 双轴 TinyMPC"]
    SEND["within_fire_window 火控判据\n+ Gimbal::send 44B 编码下发"]
  end

  CAM -->|"最新帧 (img_k, t_k)"| SUB
  SUB -.->|"OpenVINO 后台推理重叠"| POP
  POP --> POSE
  RX -->|"按 t_{k-1} SLERP 插值"| POSE
  POSE --> SOLVE_TRK
  SOLVE_TRK -->|"push 覆盖旧快照"| TQ
  TQ -->|"front() 非阻塞拷贝"| MPC
  RX -->|"bullet_speed / mode"| MPC
  MPC --> SEND
```

### 2.2 双槽异步推理流水线（`async_infer`）与三条零精度偏差不变量

在 [tasks/auto_aim/yolo.hpp](tasks/auto_aim/yolo.hpp) 与 [tasks/auto_aim/yolo.cpp](tasks/auto_aim/yolo.cpp) 中，`YOLOBase::PipelineState` 同时保留同步 `detect()` 接口与默认开启的双槽异步流水线（`async_infer: true`）。开启异步流水线后，第 $k$ 帧的 OpenVINO 模型推理与第 $k-1$ 帧的后处理、传统灯条角点精修、`Solver` PnP 及 `Tracker` EKF 在时间轴上并行重叠（实测端到端吞吐提升约 `13%~32%`），同时严守以下**三条零精度损失不变量**（实测相对同步模式像素、三维坐标与偏航角最大偏差均为 `0.000`）：

```mermaid
sequenceDiagram
  participant Cam as "Camera 队列 (cap=1)"
  participant Vis as "视觉主线程"
  participant Slot0 as "AsyncSlot[0] (Req0 + Buf0)"
  participant Slot1 as "AsyncSlot[1] (Req1 + Buf1)"
  participant Gimbal as "io::Gimbal"
  participant Plan as "100Hz Plan 线程"

  Cam->>Vis: read(img_0, t_0)
  Vis->>Slot0: submit_async(img_0, t_0) -> start_async()
  Cam->>Vis: read(img_1, t_1)
  Vis->>Slot1: submit_async(img_1, t_1) -> start_async()
  Note over Slot0,Slot1: Slot1 后台推理与 Slot0 等待/后处理重叠执行
  Slot0-->>Vis: pop_async() -> wait() + parse(img_0) -> res(t_0)
  Vis->>Gimbal: q_0 = gimbal.q(t_0) [严格在 pop_async 后按 t_0 插值]
  Vis->>Vis: solver.set_R_gimbal2world(q_0) + tracker.track(armors_0, t_0)
  Vis->>Plan: target_queue.push(target_0)
```

1. **不变量一：双槽物理内存完全隔离与按需局部清零**
   - `std::array<AsyncSlot, 2> slots` 中每个槽各自拥有独立的 `ov::InferRequest`、零拷贝绑定的 `ov::Tensor`、预分配连续内存 `cv::Mat input_buf` 以及原始图像引用 `raw_img`。
   - 缩放填充函数 `prepare_slot()` 仅在首次运行或有效缩放宽高 `(w, h)` 发生变化时清零 Letterbox 黑边区域，既消除每帧整图 `memset` 与堆分配开销，又保证输入张量与原版 **100% Bit-Exact**，绝不发生新帧覆盖在途推理输入缓冲区的竞态。
   - `~PipelineState()` 析构时自动调用 `reset()` 对所有在途 `InferRequest` 执行 `wait()` 排空后再释放 `input_buf`，杜绝退出阶段悬垂指针（UAF）。
2. **不变量二：严格 FIFO 单调时间戳出队**
   - 在途槽号由 `std::queue<int> pending` 管理，严格遵循先入先出顺序，确保喂入 `Tracker::track(armors, timestamp)` 的帧间时间差 `dt > 0` 单调递增。
   - 当运行模式在 `AUTO_AIM`、`SMALL_BUFF`/`BIG_BUFF` 与 `IDLE` 间切换时，立即调用 `yolo.reset_async()` 清空在途旧帧；离线视频回放结束时自动循环排空尾部挂起帧。
3. **不变量三：延后云台姿态绑定（严禁提前污染 `Solver`）**
   - 异步模式下，`submit_async(img_k, t_k)` 阶段**绝不**调用 `solver.set_R_gimbal2world(...)`；必须等到 `pop_async()` 取出已完成推理的 `res`（对应历史曝光时刻 `res->timestamp`）后，才调用 `q = gimbal.q(res->timestamp)` 并在当步立即调用 `solver.set_R_gimbal2world(q)` 与 `tracker.track(...)`，确保 PnP 转世界坐标使用的云台姿态与该帧图像曝光时刻精确一一对应。

### 2.3 相机最新帧覆盖、固定节拍规划与双姿态/双时钟设计

1. **取图零积压覆盖队列（`PopWhenFull = true`）**：
   - [io/hikrobot/hikrobot.hpp](io/hikrobot/hikrobot.hpp)、[io/mindvision/mindvision.hpp](io/mindvision/mindvision.hpp) 与 [io/usbcamera/usbcamera.hpp](io/usbcamera/usbcamera.hpp) 均采用 `tools::ThreadSafeQueue<CameraData, true>(1)`，并在海康取流线程移除人为 `sleep_for(1ms)` 限速。当视觉线程忙于当前帧时，新曝光完成的帧直接原子替换队列中尚未消费的旧帧，保证视觉线程每次 `camera.read(img, t)` 拿到的永远是延迟最低的最新画面。
2. **100 Hz 固定节拍规划线程（`sleep_until`）与可选录像器**：
   - `standard_mpc` 的 `plan_thread` 使用 `next_tick += 10ms` + `std::this_thread::sleep_until(next_tick)`（超时则重置 `next_tick = now` 防追赶突发），消除 `sleep_for(10ms)` 叠加求解耗时导致的频率漂移，并在非自瞄模式下保持 `10 ms` 敏捷唤醒响应模式切换。
   - 赛场录像器 `tools::Recorder` 由 YAML `enable_recorder`（默认 `false`）按需构造（`std::optional<tools::Recorder>`）：正式比赛默认关闭以避免 30 FPS MJPG 编码线程抢占 CPU；开启时文件名自动附带进程 `PID` 与原子递增序号，且严格校验 `.avi` 与 `.txt` 双句柄均成功打开后才启动写盘线程。
3. **双姿态接口（`Gimbal::q(t)` vs `Gimbal::latest_pose()`）与双时钟接口（`plan` vs `plan_at`）**：
   - `Gimbal::q(t_img)` 在容量 `1000` 的历史姿态队列上等待包裹 `t_img` 的前后两帧 IMU 样本（最多等待 `imu_wait_ms`）并做球面线性插值（SLERP），消除相机曝光至推理完成期间云台转动造成的世界坐标伪影；
   - `Gimbal::latest_pose()` 加锁拷贝最新一帧姿态与接收时刻而不消费历史队列，供控制与看门狗线程实时计算 `pose_age_ms`；
   - `Planner::plan` 自动注入主机 `steady_clock::now()` 用于实机闭环，而 `Planner::plan_at(..., frame_ts)` 接受显式录像/仿真时间戳用于离线确定性回放。

---

## 第 3 章：工业相机采集与 44 字节 `SP` 串口通信协议

### 3.1 相机硬件抽象层（`io::Camera` 与辅助相机）

1. **统一工业相机接口（[io/camera.hpp](io/camera.hpp)）**：
   - 根据配置项 `camera_name` 实例化 `HikRobot`（`"hikrobot"`）或 `MindVision`（`"mindvision"`）后端。**注意**：算法模型、相机采集分辨率与标定内参矩阵分辨率三者必须严格一致。
   - **海康机器人后端（[io/hikrobot/hikrobot.cpp](io/hikrobot/hikrobot.cpp)）**：解析 `vid_pid`（如 `"2bdf:0001"`），关闭自动曝光与自动增益，写入手动曝光 `ExposureTime = exposure_ms * 1000`（$\mu\text{s}$）、增益 `Gain = gain` 并设置帧率上限 `150 FPS`；采集线程在 `MV_CC_GetImageBuffer` 返回瞬间记录主机 `steady_clock::now()`，完成 Bayer 转 BGR 后推入最新帧队列。后台 `daemon_thread_` 每 `100 ms` 巡检取流状态，一旦发生静电或线缆抖动断流，自动执行 `capture_stop() -> libusb_reset_device -> capture_start()` 热恢复。
   - **迈德威视后端（[io/mindvision/mindvision.cpp](io/mindvision/mindvision.cpp)）**：初始化 SDK 后关闭自动曝光，配置 `exposure_ms`、`gamma` 与 `vid_pid`，ISP 直接输出 `BGR8` 并配备同款 `daemon_thread_` 自恢复。
2. **通用 USB 相机与可选全向感知（[io/usbcamera/](io/usbcamera/) · [tasks/omniperception/](tasks/omniperception/)）**：
   - `io::USBCamera` 基于 V4L2/OpenCV 封装，供独立测试或全向感知模块使用（不作为主自瞄工业相机入口）。启用全向感知时在 YAML 配置 `omni_cameras` 各相机的实测 `yaw_offset_deg`、`fov_h_deg`、`fov_v_deg`，仅输出目标方位角初值引导云台大范围搜索，精确瞄准始终由主工业相机 PnP 与手眼外参完成。

### 3.2 44 字节 `SP` 串口双协议通信栈（`io::Gimbal`）

[io/gimbal/gimbal.hpp](io/gimbal/gimbal.hpp) 与 [io/gimbal/gimbal.cpp](io/gimbal/gimbal.cpp) 实现了统一的 44 字节定长二进制串口协议栈，通过 `gimbal_protocol` 配置选择 **`uart44`**（欧拉角模式）或 **`quaternion44`**（四元数模式，未填时默认；若旧配置残留 `use_can` 字段会主动报错拦截以防误连）。

#### 1. 逐字节滑动帧同步与健康统计
- `Gimbal::read_thread` 维护 44 字节滑动窗口：当缓冲字节 `>= 2` 时检查帧头 `0x53 0x50`（`'S','P'`），收满 44 字节后校验帧尾 `buffer[43] == 0x0D`。
- 若帧头失配或帧尾错误，使用 `memmove` 仅滑动丢弃 1 个字节并累加 `rx_discarded_bytes`（满帧尾错同步累加 `rx_bad_tails`），可在任意半包粘包或电磁干扰噪点后 1 帧内快速重同步。
- 解包后校验浮点数有限性及四元数单位范数（`|q.norm() - 1| <= 0.01`），通过后归一化写入 `queue_{1000}` 与 `latest_q_`。

#### 2. `uart44`（`sp44`）与 `quaternion44` 44 字节字段布局对照表

所有多字节浮点数与整数均为 **小端序（Little-Endian）**：

| 字节偏移 | `uart44` 上行 RX (`UARTGimbalToVision`) | `uart44` / `sp44` 下行 TX | `quaternion44` 上行 RX (`GimbalToVision`) | `quaternion44` 下行 TX (`VisionToGimbal`) |
|---:|---|---|---|---|
| `0..1` | `'S', 'P'` (`0x53 0x50`) | `'S', 'P'` (`0x53 0x50`) | `'S', 'P'` (`0x53 0x50`) | `'S', 'P'` (`0x53 0x50`) |
| `2` | 保留字节（模式由 `uart_mode` 配置提供） | `mode`：`0` 不控制 / `1` 跟瞄禁火 / `2` 跟瞄并开火 | `mode`：`0` IDLE / `1` AUTO_AIM / `2` SMALL_BUFF / `3` BIG_BUFF | `mode`：`0` 不控制 / `1` 跟瞄禁火 / `2` 跟瞄并开火 |
| `3..18` | 16B 保留零区（**严禁作四元数解析**） | 16B 全零 | `q[4]`：`w, x, y, z`（4×`float32`） | `yaw, yaw_vel, yaw_acc, pitch`（前 4 个 `float32`，弧度） |
| `19..22` | `pitch` (`float32`，单位见 `angle_unit`) | `pitch` (`float32`，单位见 `tx.angle_unit`) | `yaw` (`float32`, rad) | `pitch_vel` (`float32`, rad/s) |
| `23..26` | `roll` (`float32`，单位见 `angle_unit`) | 全零 `0.0f` | `yaw_vel` (`float32`, rad/s) | `pitch_acc` (`float32`, rad/s²) |
| `27..30` | `yaw` (`float32`，单位见 `angle_unit`) | `yaw` (`float32`，单位见 `tx.angle_unit`) | `pitch` (`float32`, rad) | 保留零区（偏移 `27..40` 共 14B） |
| `31..34` | `pitch_vel` (`float32`，单位见 `velocity_unit`) | `pitch_vel` (`float32`，同 `tx.angle_unit`/s) | `pitch_vel` (`float32`, rad/s) | 同上保留零区 |
| `35..38` | `yaw_vel` (`float32`，单位见 `velocity_unit`) | `yaw_vel` (`float32`，同 `tx.angle_unit`/s) | `bullet_speed` (`float32`, m/s) | 同上保留零区 |
| `39..40` | 2B 保留计数 | 2B 全零 | `bullet_count` (`uint16`) | 同上保留零区 |
| `41..42` | `crc16`（保留字段，接收不校验） | `0x0000` | `crc16`（保留字段，接收不校验） | `0x0000` |
| `43` | 帧尾 `0x0D` | 帧尾 `0x0D` | 帧尾 `0x0D` | 帧尾 `0x0D` |

- **`uart44` 姿态合成细节**：`SerialIMUProtocol`（[io/serial_imu_protocol.hpp](io/serial_imu_protocol.hpp)）读取 `rpy_offsets: [23, 19, 27]`（对应 `roll, pitch, yaw`），按 `rpy_signs` 与 `rpy_bias_deg` 修正并转为弧度后，按内旋 **Z-Y-X 顺序**（$q = R_z(\text{yaw}) R_y(\text{pitch}) R_x(\text{roll})$，若 `inverse: true` 则取共轭）合成为单位四元数；下行 `sp44` 仅传输角度与角速度，忽略角加速度字段。
- **无串口独立纯函数编码**：`io::encode_vision_to_gimbal_frame(...)` 与 `Gimbal::send()` 复用完全相同的编码逻辑，使 `main_logic_test --no-gimbal` 无需连接下位机即可在 HUD 上展示精确到字节的待发 44B 报文。

---

## 第 4 章：装甲板检测（`YOLOV5/V8/11` + 传统精修）与空间解算（`Solver` V2）

### 4.1 OpenVINO 装甲板检测与灯条亚像素精修

1. **OpenVINO 图内硬件前处理（[tasks/auto_aim/yolo.cpp](tasks/auto_aim/yolo.cpp)）**：
   - 通过 `ov::preprocess::PrePostProcessor` 将输入声明为 `u8 NHWC BGR`，由 OpenVINO 编译图内部算子融合完成 `BGR -> RGB`、`u8 -> f32`、`/ 255.0` 归一化与 `NHWC -> NCHW` 转置，编译策略设为 `ov::hint::PerformanceMode::LATENCY`。
   - 默认启用 `reuse_infer_request: true` 复用预分配槽位与 `InferRequest`（相比逐帧新建请求提升 CPU 吞吐逾 `2.3×`），并可通过 `inference_num_threads` 约束推理线程数。
2. **三代模型结构与后处理对比（[tasks/auto_aim/yolos/](tasks/auto_aim/yolos/)）**：

   | 模型配置 (`yolo_name`) | 输入尺寸 | 输出张量结构与类别解析 | 关键点重排与精修流程 |
   |---|---|---|---|
   | **`yolov5`**（实车主力） | `640×640` | 每行 22 列：`0..7` 四角点、`8` `sigmoid` 置信度、`9..12` 四色（红/蓝/灭/紫）、`13..21` 九类编号 | 按 `(0,1)->(6,7)->(4,5)->(2,3)` 映射为 `TL,TR,BR,BL` → NMS + 大小装甲合法性校验（`one/base` 大甲板，`two/sentry/outpost` 小甲板）→ `use_traditional: true` 时调用 `Detector::detect` 二值化提取灯条最小外接矩形亚像素精修四角点 |
   | **`yolov8`** | `416×416` | 转置后按 `xywh + 类别 + 8 关键点` 解析 | `sort_keypoints` 几何排序四角点 → 沿灯条方向 `1.125×` 扩展透视裁剪图案 → 送入 `Classifier`（`assets/tiny_resnet.onnx` `32×32` 灰度分类）二次确认编号 |
   | **`yolo11`** | `640×640` | 转置后联合输出颜色/编号类别与 4 关键点 | `sort_keypoints` 排序为 `TL,TR,BR,BL`，端到端直接输出无需二级分类器 |

### 4.2 空间 PnP 坐标变换链（`Solver::solve`）

在 [tasks/auto_aim/solver.cpp](tasks/auto_aim/solver.cpp) 中，装甲板局部三维模型建在 $X_{\text{armor}} = 0$ 平面（$+X$ 垂直甲板向内，$+Y$ 向左，$+Z$ 向上；大装甲宽 `0.230 m`、小装甲宽 `0.135 m`，灯条高均为 `0.056 m`）：

1. **相机系位姿求解**：调用平面解析初值算法 `cv::solvePnP(..., cv::SOLVEPNP_IPPE)` 求得装甲板中心在相机坐标系下的位置 $\mathbf{p}_{\text{cam}}$ 与旋转矩阵 $R_{\text{armor}\to\text{cam}}$。
2. **相机系 → 云台系 → 世界惯性系**：
   $$\mathbf{p}_{\text{gimbal}} = R_{\text{camera}\to\text{gimbal}} \, \mathbf{p}_{\text{cam}} + \mathbf{t}_{\text{camera}\to\text{gimbal}}$$
   $$R_{\text{gimbal}\to\text{world}} = R_{\text{gimbal}\to\text{imubody}}^T \, R_{\text{imu}}(q) \, R_{\text{gimbal}\to\text{imubody}}$$
   $$\mathbf{p}_{\text{world}} = R_{\text{gimbal}\to\text{world}} \, \mathbf{p}_{\text{gimbal}}, \qquad \text{ypd} = \operatorname{xyz2ypd}(\mathbf{p}_{\text{world}})$$

### 4.3 V2 纯 Eigen 外提不变量 + 单调抛物线亚度偏航角优化（`Solver::optimize_yaw`）

单目相机观察远距近似竖直的小尺寸装甲板时，`SOLVEPNP_IPPE` 解出的朝向角 `yaw` 极易受角点噪声干扰产生跳变。`Solver::optimize_yaw`（[tasks/auto_aim/solver.cpp](tasks/auto_aim/solver.cpp)）引入装甲板固定倾角先验（常规地面机器人俯仰角 $+15^\circ$，前哨站 $-15^\circ$），采用经实拍、动态录像与连续真值三组基准择优胜出的 **V2 算法**：

1. **循环不变量外提与纯 Eigen 5 参数畸变投影**：
   - 在搜索循环外一次性计算世界到相机的旋转复合矩阵 $R_{c\leftarrow w}^T = R_{\text{camera}\to\text{gimbal}}^T R_{\text{gimbal}\to\text{world}}^T$、装甲板中心在相机系坐标 $\mathbf{t}_{\text{cam}}$ 以及固定倾角的 $\sin\theta_p, \cos\theta_p$；
   - 循环体内通过 `Solver::eigen_reprojection_error` 直接解析计算 4 个顶点投影与 5 参数径向-切向畸变（$k_1, k_2, p_1, p_2, k_3$），彻底消除 140 次 `cv::projectPoints` 的堆分配与 Rodrigues 转换开销，单次调用耗时由 `~220 μs` 降至 **`~5.6 μs`（提速约 39 倍）**。
2. **140° 穷举防跳谷 + 单调保护三点抛物线亚度插值**：
   - 以当前云台世界偏航角为中心，在 $\pm 70^\circ$（`140` 步，`1°` 步长）内完整评估四顶点像素欧氏误差之和 $E_i$，找到全局整度最优点 $i^*$（避免粗细两阶段搜索在双谷区间发生 $119^\circ$ 跳谷）；
   - 当 $0 < i^* < 139$ 且三点曲率分母 $d = 2(E_{i^*-1} - 2E_{i^*} + E_{i^*+1}) > 10^{-12}$ 时，计算二次抛物线顶点亚度偏移：
     $$\delta = \operatorname{clamp}\!\left(\frac{E_{i^*-1} - E_{i^*+1}}{2\left(E_{i^*-1} - 2E_{i^*} + E_{i^*+1}\right)},\; -0.5,\; 0.5\right), \qquad \psi_{\text{sub}} = \psi_0 + (i^* + \delta)\cdot\frac{\pi}{180}$$
   - **单调保护判据**：额外调用一次 `eigen_reprojection_error` 实测 $E(\psi_{\text{sub}})$，仅当 $E(\psi_{\text{sub}}) < E_{i^*}$ 时采纳 $\psi_{\text{sub}}$，数学上严格保证重投影误差永不劣于整度网格，同时将连续真值下的偏航角量化误差降低逾 `4×`。

---

## 第 5 章：`Tracker` 11 维整车 EKF、`Planner` 双轴 `TinyMPC`、火控与能量机关

### 5.1 `Tracker` 四态状态机与 `Target` 11 维整车旋转 EKF

1. **四态跟踪机与五重鲁棒守卫（[tasks/auto_aim/tracker.cpp](tasks/auto_aim/tracker.cpp)）**：
   - 状态流转：`lost`（首帧锁定敌方颜色目标并初始化 `Target`）→ `detecting`（连续检出累计达 `min_detect_count`）→ `tracking` ↔ `temp_lost`（遮挡掉帧期间仅执行 `predict`，常规车容忍 `max_temp_lost_count` 帧，前哨站容忍 `outpost_max_temp_lost_count` 帧，超限退回 `lost`）。
   - 安全守卫：① 严格过滤非 `enemy_color` 装甲板；② 帧间 `dt <= 0` 或 `dt > max_dt`（`0.1 s`）立即重置；③ 主副旋转半径越出 `(0.05, 0.5) m` 判定发散重置；④ EKF 内部维护 100 次更新滑动窗口的新息归一化平方（NIS）$\chi^2$ 检验（阈值 `0.711`），拒绝异常跳变观测并在近期拒绝率 `>= 40%` 时重置滤波器；⑤ 同帧检出同车多块甲板时按优先级与距画面中心距离排序依次融合。
2. **11 维整车状态方程与非线性球坐标观测（[tasks/auto_aim/target.cpp](tasks/auto_aim/target.cpp)）**：
   - 状态向量将目标建模为刚体旋转中心平动 + 多装甲板定轴自旋：
     $$\mathbf{x} = \begin{bmatrix} x & v_x & y & v_y & z & v_z & a & \omega & r & l & h \end{bmatrix}^T \in \mathbb{R}^{11}$$
     其中 $(x, y, z)$ 与 $(v_x, v_y, v_z)$ 为整车旋转中心世界坐标与线速度，$a$ 为 0 号甲板朝向角，$\omega$ 为自旋角速度，$r$ 为主半径，$l = r_2 - r_1$ 为四甲板长短轴半径差（奇数编号 `1, 3` 使用 $r + l$），$h = z_2 - z_1$ 为相邻甲板高度差（前哨站 3 甲板、平衡步兵 2 甲板、普通车 4 甲板）。
   - 第 $i \in \{0, \dots, N_a - 1\}$ 块装甲板的世界位姿由整车状态解析生成：
     $$\alpha_i = \operatorname{limit\_rad}\!\left(a + \frac{2\pi i}{N_a}\right), \qquad \mathbf{p}_i = \begin{bmatrix} x - r_i \cos\alpha_i \\ y - r_i \sin\alpha_i \\ z_i \end{bmatrix}$$
   - 更新时在距离最近的候选甲板中以 $|\Delta\alpha| + |\Delta\text{bearing}|$ 最小完成板号关联，构造四维观测量 $\mathbf{z} = [\text{yaw}, \text{pitch}, d, \alpha]^T$，解析计算链式雅可比 $H = H_{\text{ypda}} H_{\text{xyza}}$，并以数值稳定的 Joseph 形式更新协方差矩阵。

### 5.2 `Planner` 两步飞行时间不动点迭代、双轴 `TinyMPC` 与火控判据

[tasks/auto_aim/planner/planner.cpp](tasks/auto_aim/planner/planner.cpp) 在每个 `10 ms` 控制周期内执行以下 5 步计算：

1. **高低速决策延迟前推（`plan_at`）**：
   - 按目标当前角速度 $|\omega| > \text{decision\_speed}$ 选择 `high_speed_delay_time` 或 `low_speed_delay_time`，在 `Target` 副本上调用 `target.predict(now + delay_time)` 补偿链路与机构响应滞后。
2. **2 次只读飞行时间不动点迭代（零状态污染）**：
   - 校验弹速有效区间 `[10, 25] m/s`（越界回退默认 `22 m/s`）；
   - 目标在子弹飞行期间仍在平移与旋转，因此先使用**无副作用只读接口** `target.closest_armor(fly_time)` 耦合无阻力重力弹道模型（[tools/trajectory.cpp](tools/trajectory.cpp)，$g = 9.7833\text{ m/s}^2$，取低伸短时解）：
     $$h = d\tan\theta - \frac{g d^2}{2 v_0^2 \cos^2\theta}, \qquad t_{\text{fly}}^{(m+1)} = \operatorname{Trajectory}\!\left(v_0,\; \sqrt{x(t_{\text{fly}}^{(m)})^2 + y(t_{\text{fly}}^{(m)})^2},\; z(t_{\text{fly}}^{(m)})\right).\text{fly\_time}$$
     从 $t_{\text{fly}}^{(0)} = 0$ 起固定迭代 **2 次**（任一步弹道无实数解或非有限值立即安全返回 `Plan{false}`），收敛后再调用一次有状态 `target.predict(fly_time)` 将目标精确推至命中时刻。
3. **1 秒 100 步参考轨迹生成（`get_trajectory`）**：
   - 以命中时刻为中心，在 `[-0.50 s, +0.49 s]` 窗口内（步长 `DT = 0.01 s`，`HORIZON = 100`，中点 `HALF_HORIZON = 50`）调用只读 `target.closest_armor(dt)` 采样理想瞄准角 $\psi_k = \operatorname{limit\_rad}(\operatorname{atan2}(y, x) + \psi_{\text{offset}})$ 与 $\phi_k = -\theta_{\text{ballistic}} - \phi_{\text{offset}}$；
   - 以中点理想偏航角 $\psi_0$ 为零点做相对角解缠 $\psi_{\text{rel},k} = \operatorname{limit\_rad}(\psi_k - \psi_0)$ 消除 $\pm\pi$ 跳变，并用中心差分求取参考角速度，组成 $4 \times 100$ 参考矩阵 `Xref`。
4. **双轴受约束 `TinyMPC` ADMM 前馈轨迹整形**：
   - `yaw_solver_` 与 `pitch_solver_` 各自求解二阶积分器离散最优控制问题：
     $$x_{k+1} = \begin{bmatrix} 1 & \Delta t \\ 0 & 1 \end{bmatrix} x_k + \begin{bmatrix} 0 \\ \Delta t \end{bmatrix} u_k, \qquad |u_k| \le u_{\max}$$
     最小化二次跟踪代价 $\sum (x_k - x_{\text{ref},k})^T Q (x_k - x_{\text{ref},k}) + \sum u_k^T R u_k$，控制输入为角加速度 $u_k = \ddot{\theta}_k$（受 `±max_yaw_acc` 与 `±max_pitch_acc` 硬约束，ADMM 最大迭代 `10` 次）。
   - **前馈与闭环职责边界**：TinyMPC 初值 `x0` 取自参考轨迹首列 `traj(:, 0)` 而非实时云台反馈角，上位机负责在加速度上限内对目标跳变（如反小陀螺切板瞬间）做零相位前馈平滑整形，提取中点 `HALF_HORIZON = 50` 的角度、角速度与角加速度下发给下位机执行高频位置-速度闭环。
5. **开火窗口判定（`within_fire_window`，[tasks/auto_aim/planner/fire_window.hpp](tasks/auto_aim/planner/fire_window.hpp)）**：
   - 取中点超前 `2` 步（`HALF_HORIZON + 2`，即 `+20 ms`）处参考轨迹与 MPC 规划轨迹的残差 $(e_{\text{yaw}}, e_{\text{pitch}})$：
     - 默认模式（`fire_armor_fraction == 0`）：当加权角误差 $\sqrt{(e_{\text{yaw}} / s_{\text{yaw}})^2 + e_{\text{pitch}}^2} \le \text{fire\_thresh}$ 时置 `fire = true`；
     - 几何内切椭圆模式（`fire_armor_fraction > 0`）：联合命中时刻目标斜距 `fire_range`、甲板朝向余弦 `facing_cosine` 与大小装甲物理宽高计算投影张角内切椭圆，并受 `fire_thresh` 上界约束，防止远距或大倾角擦边误射。

### 5.3 能量机关打符模块简述（`tasks/auto_buff`）

当电控上报模式切至 `SMALL_BUFF` 或 `BIG_BUFF` 时，`standard_mpc` 自动调用 `yolo.reset_async()` 清空自瞄异步队列，在主线程同步执行能量机关链路：
1. **扇叶与 R 标检测（`Buff_Detector`）**：基于 OpenVINO INT8 量化模型 `YOLO11_BUFF`（默认 `assets/yolo11_buff_int8.xml`）识别待击打扇叶关键点与旋转中心 R 标（最多容忍连续 `LOSE_MAX = 20` 帧短时丢失）。
2. **三维解算与转速辨识（`Solver` + `SmallTarget` / `BigTarget`）**：解算能量机关平面在世界系下的三维位姿并通过 `Voter` 判定顺/逆时针旋转方向；小符 `SmallTarget` 采用固定角速度 $\omega = \pi/3\text{ rad/s}$ EKF 跟踪，大符 `BigTarget` 结合 EKF 与 `RansacSineFitter`（Ceres 非线性正弦曲线拟合）实时辨识变速周期参数。
3. **弹道超前瞄准与节拍火控（`auto_buff::Aimer::mpc_aim`）**：综合 `predict_time` 与抛体飞行时间外推待激活扇叶命中点，解算云台目标 `yaw / pitch`，并由 `fire_gap_time` 控制单发击打冷却间隔。

---

## 第 6 章：相机内参与两阶段手眼标定原理及核心 YAML 配置表

### 6.1 三组标定几何关系与数学模型

自瞄系统的三维定位精度取决于以下三组严格区分的几何参数：

1. **相机针孔内参 $K$ 与 5 参数畸变（`camera_matrix`、`distort_coeffs`）**：
   $$K = \begin{bmatrix} f_x & 0 & c_x \\ 0 & f_y & c_y \\ 0 & 0 & 1 \end{bmatrix}, \qquad \mathbf{d} = [k_1,\; k_2,\; p_1,\; p_2,\; k_3=0]$$
   固定 `cv::CALIB_FIX_K3`（$k_3 = 0$）；重投影误差定义为全部有效角点像素欧氏距离的算术平均值 $\bar{e} = \frac{1}{M}\sum \| \mathbf{u}_{ij} - \hat{\mathbf{u}}_{ij} \|_2$（建议 `< 0.5 px`，门禁上限 `2.0 px`）。内参仅与“相机 + 镜头焦距/对焦 + 采集分辨率”绑定。
2. **云台轴与 IMU 本体轴安装矩阵（`R_gimbal2imubody`）**：
   - 将项目定义的云台机械坐标系（$+X$ 向前、$+Y$ 向左、$+Z$ 向上）基向量映射到陀螺仪芯片本体轴，通过正交相似变换 $R_{\text{gimbal}\to\text{world}} = R_{\text{g}\to\text{i}}^T \, R_{\text{imu}} \, R_{\text{g}\to\text{i}}$ 转换姿态。标定手眼外参前必须先确认单独水平转云台仅 `yaw` 变化、单独俯仰仅 `pitch` 变化。
3. **相机到云台刚体手眼外参（`R_camera2gimbal`、`t_camera2gimbal`）**：
   - 满足机器人-世界/手眼方程 ${}^{c}T_{\text{board}} \, {}^{\text{board}}T_{\text{world}} = {}^{c}T_{\text{gimbal}} \, {}^{\text{gimbal}}T_{\text{world}}$（即 $AX = ZB$ 与相对运动 $A_{ij} X = X B_{ij}$）。其中平移向量 `t_camera2gimbal` 在 YAML 中以**米（m）**为单位存储，直接依赖标定板真实物理尺寸（mm）。
   - 理想无偏装车状态下（相机光轴 $+Z_c$ 沿云台 $+X_g$、图像右 $+X_c$ 沿云台 $-Y_g$、图像下 $+Y_c$ 沿云台 $-Z_g$），理想基准矩阵为 $R_{\text{gimbal2ideal}} = \begin{bmatrix}0&-1&0\\0&0&-1\\1&0&0\end{bmatrix}$，程序自动解算 $R_{\text{camera2ideal}} = R_{\text{gimbal2ideal}} R_{\text{camera2gimbal}}$ 的欧拉偏角写入 YAML 注释供人工核验机械装配合理性。

### 6.2 棋盘格两阶段全流程自主标定（`auto_calibrate_camera`）核心机制

[calibration/auto_calibrate_camera.cpp](calibration/auto_calibrate_camera.cpp)（由 `./scripts/auto_calibrate.sh <config.yaml> <cols>x<rows> <square_mm>` 启动，详细参数见 [脚本与工具使用手册](SCRIPTS_GUIDE.md)）实现了零按键、防运动模糊、防退化的一键式“内参 + 装车手眼”联合标定：

1. **阶段 1（内参自动采样与先行落盘）**：
   - 优先调用对光照不均与大倾角更鲁棒的 `cv::findChessboardCornersSB`（未检出时回退自适应阈值 + `cornerSubPix`）；
   - 通过**连续 4 帧角点位移 `< 1.5 px` 静止门限**与**7 维归一化位姿特征（中心、尺度、上下/左右透视比、主方向）欧氏距离 `>= 0.11` + `0.45 s` 冷却门限**自动收入多样化样本，采满即解算并先行原子更新 YAML 内参，防止阶段 2 中断丢失成果。
2. **阶段 2（固定棋盘格 + 转动云台手眼标定四重防呆）**：
   - **相机 + IMU 双重静止门限**：连续 `4` 帧同时满足角点帧间位移 `< 1.2 px` 且 `gimbal.q(ts)` 相邻姿态夹角 `< 0.15 deg` 才抓拍，在物理静止瞬间消除相机与串口间微秒/毫秒级时间同步残差；
   - **双轴可观性门限**：要求新样本相对已采云台姿态旋转步进 `>= 3.5 deg`，并以跨 $\pm 180^\circ$ 接缝安全的最小覆盖弧算法强制校验 **`ΔYaw >= 8.0 deg` 且 `ΔPitch >= 5.0 deg`**，杜绝单轴旋转导致的 $AX=XB$ 平移不可观退化；
   - **偶对称棋盘格 180° 刚体方向锁定与坐标系对齐**：当棋盘格内角点列行奇偶性相同（如 `10×8`）时，旋转 $180^\circ$ 后黑白鞍点极性不变，OpenCV 可能随机返回颠倒序。程序在 `|roll| < 75°` 时强制首行向量 `dx > 0`（反之整表 `std::reverse`，对应板面内 $\det=+1$ 的精确 $R_z(180^\circ)$ 刚体旋转而非镜像；方阵 `cols == rows` 额外做 $90^\circ$ 循环正交锁定）。随后在中心化 $Z=0$ 平面 `P_std` 上执行 `SOLVEPNP_IPPE + solvePnPRefineLM`，再右乘正交矩阵 $R_{\text{std}\leftarrow\text{board}} = \begin{bmatrix}0&-1&0\\0&0&-1\\1&0&0\end{bmatrix}$（$\det=+1$）无损转换至仓库板系 `P_board`；
   - **双求解器交叉核验与标定板位移门禁**：调用 `cv::calibrateRobotWorldHandEye` 求取外参与标定板世界位姿，同步调用 `cv::calibrateHandEye(CALIB_HAND_EYE_PARK)` 校验两者旋转差 `<= 3.0 deg`，并核算所有采样帧反推的世界系标定板原点三维离散度 `board_pos_rms <= 0.05 m`（一旦标定板中途被碰动立即拦截），全部通过后按行原位保留全部原有注释原子替换 YAML。
3. **传统对称圆点板离线标定工具链兼容**：
   - 仓库同时保留基于对称圆点阵列（`cv::findCirclesGrid`，配置见 `configs/calibration.yaml`）的分步工具 `capture`、`calibrate_camera`、`calibrate_handeye` 与 `calibrate_robotworld_handeye`，适合已有圆点标定板资产的离线复算。
   - **重标定原则**：拆装相机支架/撞击后重标手眼外参；换镜头/调焦/改分辨率后重标内参；`yaw_offset` 与 `pitch_offset` 仅用于补偿枪管轴线与弹道落点微小偏差，切勿用来掩盖外参或 IMU 轴向错误。

---

### 6.3 核心 YAML 配置字段速查表

实车参数请保存在已被 `.gitignore` 忽略的 `configs/*.local.yaml` 中（模板见 [configs/standard3.yaml](configs/standard3.yaml) 与 [configs/README.md](configs/README.md)）：

| 分类 | 字段名 | 典型值 / 单位 | 说明 |
|---|---|---|---|
| **全局与运行开关** | `enemy_color` | `"red"` / `"blue"` | 待击打敌方装甲板颜色（`Tracker` 严格过滤异色目标） |
| | `async_infer` | `true` (`bool`) | 是否启用双槽乒乓异步推理流水线（默认 `true`） |
| | `reuse_infer_request` | `true` (`bool`) | 复用预分配输入缓冲与 OpenVINO `InferRequest`（默认 `true`） |
| | `enable_recorder` | `false` (`bool`) | `standard_mpc` 是否开启后台 30fps `AVI+TXT` 录像（比赛默认 `false`） |
| **神经网络与精修** | `yolo_name` | `"yolov5"` | 检测模型选择：`yolov5` / `yolov8` / `yolo11` |
| | `yolov5_model_path` | `"assets/yolov5.xml"` | OpenVINO IR 模型路径（另有 `yolov8_model_path`、`yolo11_model_path`） |
| | `device` | `"CPU"` / `"GPU"` | OpenVINO 推理设备（无核显驱动 ICD 时用 `"CPU"`） |
| | `inference_num_threads` | `4` (`int`, 可选) | OpenVINO CPU 推理并发线程数（`0` 为默认自动） |
| | `min_confidence` | `0.8` | 检测置信度阈值 |
| | `use_traditional` | `true` (`bool`) | `YOLOV5` 检出后是否用 `Detector` 传统二值化灯条精修四角点（阈值 `threshold: 150`） |
| **相机驱动参数** | `camera_name` | `"hikrobot"` | 工业相机后端：`"hikrobot"` 或 `"mindvision"` |
| | `exposure_ms` / `gain` | `2.5` (ms) / `16.9` | 工业相机手动曝光时间（ms）与模拟增益（迈德威视配 `gamma`） |
| | `vid_pid` | `"2bdf:0001"` | 相机 USB `VID:PID` 型号标识 |
| **空间标定参数** | `R_gimbal2imubody` | 9 元素行主序矩阵 | 云台机械轴到 IMU 芯片本体轴的正交旋转矩阵 |
| | `camera_matrix` | 9 元素行主序矩阵 | 相机内参矩阵 $K$（像素焦距 $f_x, f_y$ 与主点 $c_x, c_y$） |
| | `distort_coeffs` | 5 元素数组 | 径向-切向畸变系数 $[k_1, k_2, p_1, p_2, 0]$ |
| | `R_camera2gimbal` | 9 元素行主序矩阵 | 相机系到云台系旋转外参矩阵 |
| | `t_camera2gimbal` | 3 元素数组 (m) | 相机光心在云台系下的三维平移向量（**单位：米**） |
| **串口协议与同步** | `gimbal_protocol` | `"uart44"` / `"quaternion44"` | 44 字节串口协议类型 |
| | `serial_imu.port` / `baudrate` | `/dev/serial/by-id/...` / `921600` | `uart44` 串口设备路径（推荐 `by-id`）与波特率（`quaternion44` 用 `com_port`） |
| | `serial_imu.angle_unit` / `tx.angle_unit` | `"degrees"` / `"radians"` | `uart44` 上行角度单位与 `sp44` 下行角度单位（独立配置） |
| | `uart_mode` / `uart_bullet_speed` | `"auto_aim"` / `22` (m/s) | `uart44` 无状态反馈时的默认运行模式与弹速 |
| | `imu_timeout_ms` / `imu_wait_ms` / `imu_max_age_ms` | `3000` / `100` / `200` (ms) | 串口启动首帧超时、SLERP 插值等待上限与姿态最大允许年龄 |
| **Tracker 状态机** | `min_detect_count` | `5` (帧) | `detecting` 进入稳定 `tracking` 所需连续检出帧数 |
| | `max_temp_lost_count` / `outpost_max_temp_lost_count` | `15` / `75` (帧) | 普通目标与前哨站短时遮挡保持预测的最大帧数 |
| **Planner 与火控** | `yaw_offset` / `pitch_offset` | 度（内部 `/57.3` 转 rad） | 枪管与弹道静态瞄准偏置角 |
| | `decision_speed` | `7` (rad/s) | 切换高低转速延迟参数的整车自旋角速度阈值 |
| | `high_speed_delay_time` / `low_speed_delay_time` | `0.0` (s) | 高速小陀螺与常规状态下的系统决策延迟补偿 |
| | `max_yaw_acc` / `max_pitch_acc` | `50` / `100` (rad/s²) | 双轴 TinyMPC 角加速度硬约束上限 |
| | `Q_yaw`, `R_yaw` / `Q_pitch`, `R_pitch` | `[9e6, 0]`, `[1]` | 双轴 TinyMPC 状态（角度、角速度）与控制输入权重 |
| | `fire_thresh` | `0.0035` (rad) | 超前 `20 ms` 参考与规划轨迹最大允许开火角误差（另有可选 `fire_yaw_scale`、`fire_armor_fraction`） |
| **能量机关打符** | `model` | `"assets/yolo11_buff_int8.xml"` | 能量机关扇叶检测模型路径 |
| | `predict_time` / `fire_gap_time` | `0.120` / `0.700` (s) | 打符额外超前预测时间与两次击发最小间隔 |
