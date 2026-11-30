# 项目核心主逻辑与算法架构详解

[项目首页](README.md) · [开发、编译与脚手架手册](DEVELOPMENT_GUIDE.md) · [44字节串口协议](SERIAL_IMU_GUIDE.md) · [Planner/TinyMPC 专题](PLANNER_DEVELOPMENT_GUIDE.md)

本文档基于当前仓库真实 C++ 源码系统梳理 `cod_vision`（基于同济 `sp_vision_25` 重构收敛的纯实机版本）端到端主逻辑，涵盖硬件采集与串口收发、YOLO 推理、PnP 空间解算、11 维整车旋转 EKF、双轴受约束 TinyMPC 规划以及各实机入口的并发与门禁机制。

---

## 第 1 章：端到端总体架构与实时数据流图

系统采用**异步多线程流水线 + 最新帧覆盖队列**架构，将“串口高频接收”、“工业相机采集与视觉感知”和“100 Hz 云台轨迹规划与下发”解耦在各自独立的时钟域中运行：

```mermaid
flowchart LR
  subgraph HW_IN["硬件采集与上行串口线程"]
    CAM["io::Camera (HikRobot / MindVision)\n独立取图线程 + queue_(cap=1)"]
    RX["io::Gimbal::read_thread\n44B SP...0x0D 逐字节重同步\nqueue_(cap=1000) + latest_pose()"]
  end

  subgraph VISION["视觉感知主线程 (Frame-Driven)"]
    SYNC["曝光时刻姿态插值\nq_img = gimbal.q(t_img)"]
    YOLO["auto_aim::YOLO\n(YOLOV5 / YOLOV8 / YOLO11)\nOpenVINO LATENCY 推理"]
    SOLVER["auto_aim::Solver\nSOLVEPNP_IPPE + 手眼外参\n+ 140° 偏航重投影优化"]
    TRACKER["auto_aim::Tracker & Target\n四态机 + 11维整车旋转 EKF\nNIS 卡方检验 / 半径发散保护"]
  end

  Q["tools::ThreadSafeQueue\n(max_size=1, PopWhenFull=true)\n最新 Target 快照覆盖队列"]

  subgraph CTRL["100 Hz 云台控制规划线程 (10 ms 周期)"]
    PLANNER["auto_aim::Planner\n决策延迟 + 抛体 fly_time 前推\n100步参考轨迹 + 双轴 TinyMPC ADMM"]
    FIRE["within_fire_window\n固定阈值 / 装甲板内切椭圆判据"]
    TX["44B 协议编码与下发\nencode_vision_to_gimbal_frame\nuart44 (sp44) / quaternion44"]
  end

  CAM -->|"img, t_img"| SYNC
  RX -->|"q(t_img) SLERP"| SYNC
  SYNC -->|"set_R_gimbal2world(q_img)"| SOLVER
  CAM -->|"img"| YOLO
  YOLO -->|"vector<Armor>"| SOLVER
  SOLVER -->|"xyz/ypr/ypd_in_world"| TRACKER
  TRACKER -->|"optional<Target> 快照"| Q
  Q -->|"front() 非阻塞最新快照"| PLANNER
  RX -->|"gs.bullet_speed / mode / latest_pose"| PLANNER
  PLANNER --> FIRE --> TX
```

### 时序与数据流交互（`sequenceDiagram`）

```mermaid
sequenceDiagram
  participant Cam as "io::Camera 取图线程"
  participant Main as "视觉主线程 (YOLO+Solver+Tracker)"
  participant Gimbal as "io::Gimbal::read_thread"
  participant Ctrl as "100 Hz Plan 线程"

  Gimbal->>Gimbal: 持续接收 44B 帧，写入 queue_{1000} 与 latest_q_
  Cam->>Main: camera.read(img, t_img) 弹出最新一帧与曝光时间戳
  Main->>Gimbal: q_img = gimbal.q(t_img) 按 t_img 线性球面插值 (SLERP)
  Main->>Main: solver.set_R_gimbal2world(q_img)
  Main->>Main: armors = yolo.detect(img)
  Main->>Main: target_opt = tracker.track(armors, t_img)
  Main->>Ctrl: target_queue.push(target_opt) 覆盖旧快照 (cap=1)
  loop 每 10 ms (100 Hz)
    Ctrl->>Ctrl: 读取 target_queue.front() 与 gimbal.state().bullet_speed
    Ctrl->>Ctrl: plan = planner.plan(target, bullet_speed)
    Ctrl->>Gimbal: gimbal.send(control, fire, yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc)
  end
```

---

## 第 2 章：五大核心算法与通信环节源码级精讲

### 2.1 硬件抽象与 44 字节双协议串口层（`io/`）

#### 1. 工业相机驱动：`io::Camera`（`io/camera.{hpp,cpp}`）
- `Camera` 通过配置项 `camera_name` 工厂构造多态后端 `CameraBase`：
  - **`HikRobot`（`io/hikrobot/hikrobot.cpp`）**：
    - 构造时解析 `vid_pid` 并初始化 `libusb`，启动守护线程 `daemon_thread_`（每 `100 ms` 检查 `capturing_` 状态；一旦断流则调用 `capture_stop()` → `libusb_reset_device` → `capture_start()` 自动热恢复）。
    - 取流配置关闭自动曝光/自动增益，写入 `ExposureTime = exposure_ms * 1e3`、`Gain = gain`，并调用 `MV_CC_SetFrameRate(handle_, 150)`；采集线程取到 `MV_FRAME_OUT` 后立即记录主机时间戳 `steady_clock::now()`，将 Bayer 格式（`BayerGR8`/`RG8`/`GB8`/`BG8`）通过 `cv::cvtColor` 转为 RGB/BGR 图后压入容量为 `1` 的覆盖队列 `queue_(1)`。
  - **`MindVision`（`io/mindvision/mindvision.cpp`）**：
    - `CameraSdkInit(1)` → `CameraEnumerateDevice` → `CameraInit`，关闭 AE、设置 `ExposureTime` 与 `Gamma`，强制 ISP 输出 `CAMERA_MEDIA_TYPE_BGR8`，同样由 `daemon_thread_` 与 `queue_(1)` 管理。

#### 2. 云台串口通信与 44 字节双协议：`io::Gimbal`（`io/gimbal/gimbal.{hpp,cpp}`）
- **帧同步状态机（`Gimbal::read_thread`）**：
  - 每次 `serial_.read` 读入字节到 44B `buffer`，先保留半帧（`buffered += count`）；
  - 当 `buffered >= 2` 时逐字节滑动同步：要求 `buffer[0] == 'S' && buffer[1] == 'P'`，且读满 44 字节时 `buffer[43] == 0x0d`。若帧头不对或帧尾错位，执行 `memmove` 丢弃首字节并累计 `rx_discarded_bytes`（满帧尾错额外累计 `rx_bad_tails`）。
  - 校验四元数有限性与范数误差 `|q.norm() - 1| <= 0.01` 后归一化，同时写入历史插值队列 `queue_{1000}` 与最新原子/锁保护快照 `latest_q_`、`latest_pose_time_`、`last_rx_frame_`。
- **双协议字节布局对照**：
  - **`uart44`（`io/serial_imu_protocol.hpp` + `io/serial_command_protocol.hpp`）**：
    - **上行 RX（`UARTGimbalToVision`）**：偏移 `3..18` 为保留零字节（非四元数），小端 `float32` 位于偏移 `19`（`pitch`）、`23`（`roll`）、`27`（`yaw`）、`31`（`pitch_vel`）、`35`（`yaw_vel`）。`SerialIMUProtocol::orientation` 按 `rpy_signs` 与 `rpy_bias_deg` 矫正后，以 **Z-Y-X 顺序**（`AngleAxisd(yaw, Z) * AngleAxisd(pitch, Y) * AngleAxisd(roll, X)`）合成为完整四元数（支持 `inverse: true` 取共轭）。运行模式与弹速由 YAML `uart_mode` / `uart_bullet_speed` 提供。
    - **下行 TX（`sp44`）**：偏移 `0..1` 为 `'S','P'`，偏移 `2` 为 `mode`（`0` 停控 / `1` 控制不开火 / `2` 控制并开火），偏移 `19`（`pitch`）、`27`（`yaw`）、`31`（`pitch_vel`）、`35`（`yaw_vel`）按 `tx.angle_unit`（`degrees` 或 `radians`）编码，**忽略加速度**，其余保留与 CRC 字段填 `0`，偏移 `43` 为 `0x0d`。
  - **`quaternion44`（默认，`GimbalToVision` & `VisionToGimbal`）**：
    - 上行 RX 携带 `mode`（`0: IDLE, 1: AUTO_AIM, 2: SMALL_BUFF, 3: BIG_BUFF`）、四元数 `q[4]`（`w,x,y,z`）、`yaw/yaw_vel/pitch/pitch_vel`（弧度）、`bullet_speed` 与 `bullet_count`；
    - 下行 TX 携带 `mode` 与 6 个弧度制 `float`（`yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc`），14 字节保留，CRC 置 `0`，尾 `0x0d`。
- **无串口纯编码器**：`io::encode_vision_to_gimbal_frame(yaml, control, fire, ...)` 在不打开物理串口的前提下，按同一套协议与单位规则生成与物理线上完全一致的 44 字节帧，供 `main_logic_test` 与 `tracking_test` 实时预览和字节断言。

---

### 2.2 神经网络装甲板检测（`tasks/auto_aim/yolo.*`, `yolos/*`, `detector.*`, `classifier.*`）

- **统一外观（`auto_aim::YOLO`）**：根据 YAML `yolo_name`（`yolov5` / `yolov8` / `yolo11`）实例化具体检测器。
- **OpenVINO 加速与硬件前处理**：
  - 使用 `ov::preprocess::PrePostProcessor` 将输入张量声明为 `u8 NHWC BGR`，在计算图内完成 `u8 -> f32`、`BGR -> RGB` 及 `/ 255.0` 归一化并转为模型要求的 `NCHW`；
  - 编译选项固定 `ov::hint::PerformanceMode::LATENCY`，支持可选 `inference_num_threads`（默认 `0` 使用 OpenVINO 默认值，有效范围 `[0, 256]`）与 `reuse_infer_request`（默认 `false`；设为 `true` 时复用预分配的 `infer_request_`，消除每帧创建 `InferRequest` 的线程与内存开销，实测 CPU 端可带来约 `2.3x~2.4x` 吞吐提升）。
- **三代网络后处理差异**：
  - **`YOLOV5`（`yolov5.cpp`）**：输入 `640×640` 等比例左上角填充（`scale = min(640/H, 640/W)`）。每行 **22 列**输出：`0..7` 为 4 个关键点（按 `(0,1) -> (6,7) -> (4,5) -> (2,3)` 重排为四角点）、`8` 为 `sigmoid` 目标置信度、`9..12` 为 4 色（`red/blue/extinguish/purple`）独热分、`13..21` 为 9 类番号（`one..base/not_armor`）独热分；经 `cv::dnn::NMSBoxes` 与 `check_name`/`check_type`（大装甲仅允许 1 号/基地/3-4-5 平衡，小装甲排除 1 号/基地；注意 `YOLOV5::check_type` 过滤 `one/base` 为大装甲、`two/sentry/outpost` 为小装甲）后，若 `use_traditional: true` 则调用 `Detector::detect(armor, bgr_img)` 用传统二值化灯条边缘精修角点。
  - **`YOLOV8`（`yolov8.cpp`）**：输入 `416×416`，输出转置后按 `xywh + class_num_ + 8` 关键点解析，经 `YOLOBase::sort_keypoints` 排序为 `TL, TR, BR, BL`；通过 `get_pattern` 沿灯条方向按 `1.125 = 0.5 * 126mm / 56mm` 延展裁剪图案送入 `Classifier::classify`（`tiny_resnet.onnx`，`32×32` 灰度图 Softmax）确定编号与置信度。
  - **`YOLO11`（`yolo11.cpp`）**：输入 `640×640`，转置后直接联合预测类别与 4 关键点（经 `sort_keypoints` 排序），无需二级分类器。

---

### 2.3 空间 PnP 解算与坐标变换链（`tasks/auto_aim/solver.{hpp,cpp}`）

1. **物理装甲板三维模型**：
   - 大装甲板：`BIG_ARMOR_WIDTH = 0.230 m`、灯条高 `LIGHTBAR_LENGTH = 0.056 m`；
   - 小装甲板：`SMALL_ARMOR_WIDTH = 0.135 m`、灯条高 `0.056 m`；
   - 四角点按 `TL, TR, BR, BL` 在装甲板局部坐标系 `x=0` 平面构造。
2. **坐标变换链（`Solver::solve`）**：
   - `cv::solvePnP(..., cv::SOLVEPNP_IPPE)` 求解装甲板在相机系位置 `xyz_in_camera` 与旋转矩阵 `R_armor2camera`；
   - 经标定手眼外参转至云台系：
     $$\mathbf{p}_{\text{gimbal}} = R_{\text{camera}\to\text{gimbal}} \mathbf{p}_{\text{camera}} + \mathbf{t}_{\text{camera}\to\text{gimbal}}$$
   - 经云台-IMU 安装基变换与当前帧姿态 $q_{\text{imu}}$ 转至世界惯性系：
     $$R_{\text{gimbal}\to\text{world}} = R_{\text{gimbal}\to\text{imubody}}^T \, R_{\text{imu}} \, R_{\text{gimbal}\to\text{imubody}}$$
     $$\mathbf{p}_{\text{world}} = R_{\text{gimbal}\to\text{world}} \mathbf{p}_{\text{gimbal}}$$
   - 再由 `tools::xyz2ypd` 转换为球坐标 `[yaw, pitch, distance]`。
3. **重投影偏航角搜索优化（`Solver::optimize_yaw`）**：
   - 单目 PnP 对正面近垂直装甲板的朝向角 `yaw` 存在俯仰耦合歧义。对于非平衡步兵装甲板，算法以当前云台世界朝向角 `gimbal_ypr[0]` 为中心，在 **`±70°`（`SEARCH_RANGE = 140°`）范围内以 `1°` 步进**，结合物理先验倾角（前哨站 `-15°`、常规装甲板 `+15°`）调用 `reproject_armor` 将三维装甲板重投影回像素平面，选取四顶点欧氏像素误差之和最小的 `best_yaw` 覆盖 `armor.ypr_in_world[0]`（原始 PnP 解保留在 `armor.yaw_raw`）。

---

### 2.4 多目标状态机与 11 维整车旋转 EKF（`tasks/auto_aim/tracker.*`, `target.*`, `tools/extended_kalman_filter.*`）

1. **`Tracker` 四态状态机与重置守卫**：
   - **状态转换**：`lost`（初检命中）→ `detecting`（连续检出满 `min_detect_count_` 帧）→ `tracking` ↔ `temp_lost`（短时丢失宽限帧数：普通目标 `max_temp_lost_count_`，前哨站 `outpost_max_temp_lost_count_`；超时回到 `lost`）。
   - **硬保护机制**：
     1) **颜色过滤**：仅保留 `armor.color == enemy_color_` 的检测结果；
     2) **帧间隔保护**：若 `dt <= 0` 或 `dt > max_dt_`（默认 `0.1 s`），立即重置为 `lost`；
     3) **半径发散判据（`Target::diverged()`）**：校验主半径 $r = x_8 \in (0.05, 0.5)\text{ m}$ 且副半径 $r + l = x_8 + x_9 \in (0.05, 0.5)\text{ m}$；
     4) **滑动窗口卡方检验（NIS）**：在 `ExtendedKalmanFilter::update` 中计算新息马氏距离平方 $\text{NIS} = \mathbf{r}^T S^{-1} \mathbf{r}$（阈值 `0.711`），近 `window_size = 100` 次更新失败率 `>= 40%` 时自动重置为 `lost`；
     5) **多装甲板融合顺序**：同目标匹配到多块装甲板时，按 `rank`（`priority` 优先、次选距图像中心 `(720, 540)` 距离平方）`std::stable_sort` 后顺序更新 EKF。

2. **`Target` 11 维整车旋转状态向量与观测模型**：
   - 状态向量 $\mathbf{x} \in \mathbb{R}^{11}$：
     $$\mathbf{x} = [x,\; v_x,\; y,\; v_y,\; z,\; v_z,\; a,\; w,\; r,\; l,\; h]^T$$
     - `x[0..5]`：整车旋转中心在世界坐标系下的位置与线速度；
     - `x[6] = a`：0 号基准装甲板朝向角（`limit_rad` 归一化至 $[-\pi, \pi]$）；
     - `x[7] = w`：整车自旋角速度（$\text{rad/s}$）；
     - `x[8] = r`：主轴半径（4 甲板常规车初值 `0.2 m`、前哨站 `0.2765 m`、基地 `0.3205 m`）；
     - `x[9] = l = r_2 - r_1`：四甲板目标相邻长短轴半径差（仅在 `armor_num == 4` 且 `id ∈ {1, 3}` 时生效）；
     - `x[10] = h = z_2 - z_1`：四甲板目标相邻装甲板高度差。
   - **状态预测（`Target::predict(dt)`）**：采用分段白噪声加速度模型构建 $11\times 11$ 过程噪声矩阵 $Q(dt)$（前哨站专用固定方差 `v1=10, v2=0.1`，收敛后若 `|w| > 2` 则钳位至 `±2.51 rad/s` 匹配固定转速）。
   - **装甲板关联与更新（`Target::update`）**：生成全部 `armor_num_` 块甲板预测位姿，筛选距离最近的 $\min(3, \text{armor\_num})$ 块候选甲板，以 `|Δarmor_yaw| + |Δbearing_yaw|` 最小匹配 `id`；构造四维球坐标观测量 $\mathbf{z} = [\text{yaw},\; \text{pitch},\; d,\; \text{armor\_yaw}]^T$（噪声对角阵 $R$ 随斜视角度与距离自适应放大），解析链式求导 $H = H_{\text{ypda}} H_{\text{xyza}}$，以 Joseph 稳定形式更新协方差 $P = (I - KH)P(I - KH)^T + KRK^T$。

---

### 2.5 弹道延迟补偿与双轴受约束 TinyMPC 规划（`tasks/auto_aim/planner/*`, `tools/trajectory.*`）

1. **延迟补偿与抛体前推**：
   - `Planner::plan_at(target, bullet_speed, now)` 先依据整车转速 `|x[7]| > decision_speed_` 选择 `high_speed_delay_time_` 或 `low_speed_delay_time_`，将目标推进到 `now + delay_time`；
   - `Planner::plan` 校验弹速有效范围 `[10, 25] m/s`（越界回退 `22 m/s`），再用 `target.closest_armor()` 结合重力加速度 $g = 9.7833\text{ m/s}^2$ 求解解析抛体弹道 `tools::Trajectory`（取更短飞行时间解），把目标再推进 `bullet_traj.fly_time` 至预测命中时刻（`debug_xyza` 记录该命中时刻装甲板位姿）。
2. **只读无副作用轨迹采样（`Planner::get_trajectory`）**：
   - 在以命中时刻为中心的 `[-0.50 s, +0.49 s]` 窗口内（`DT = 0.01 s`，`HORIZON = 100`，`HALF_HORIZON = 50`），调用只读接口 `target.closest_armor(dt)` 采样 100 步参考瞄准角 `aim(...)`（含 `yaw_offset_ / 57.3` 与 `pitch_offset_ / 57.3` 静态偏置，且与 `Target` EKF 状态和协方差完全隔离）；
   - 以命中时刻的 `yaw0` 为局部参考零点做 `limit_rad(yaw - yaw0)` 解缠消除 `±π` 跳变，用中心差分计算参考角速度 `yaw_vel, pitch_vel`。
3. **双轴独立 TinyMPC ADMM 求解与开火窗口判定**：
   - `yaw_solver_` 与 `pitch_solver_` 均采用二阶积分器离散模型 $A = \begin{bmatrix}1 & \Delta t \\ 0 & 1\end{bmatrix}, B = \begin{bmatrix}0 \\ \Delta t\end{bmatrix}$，控制输入为角加速度 $u$，硬约束为 `±max_yaw_acc` 与 `±max_pitch_acc`，ADMM 最大迭代 `max_iter = 10`；
   - 取地平线中点 `HALF_HORIZON`（第 50 步，对应实时命中前馈点）输出 `[yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc]`；
   - 取超前 2 步 `HALF_HORIZON + 2`（`+20 ms`）处的跟踪误差送入 `within_fire_window`：
     - 当 `fire_armor_fraction == 0` 时，判据为欧氏角误差 $\sqrt{e_{\text{yaw}}^2 + e_{\text{pitch}}^2} < \text{fire\_thresh}$；
     - 当 `fire_armor_fraction > 0` 时，按目标距离 `range`、装甲板物理宽/高（`0.230` 或 `0.135 × 0.056 m`）及朝向余弦 `facing_cosine` 构造内切椭圆自适应阈值并受限于 `threshold` 上界。

---

## 第 3 章：双线程并发同步与双姿态/双时钟机制

1. **为什么必须同时提供 `Gimbal::q(t_img)` 与 `Gimbal::latest_pose()`？**
   - **`Gimbal::q(t_img)`（历史队列 SLERP 插值，用于视觉解算）**：相机从感光曝光完成（`t_img`）到 USB 取图、Bayer 转码、YOLO 推理往往有数毫秒至十几毫秒延迟。如果直接用推理结束时的最新云台姿态把目标转到世界系，云台高速转动时静止装甲板会在世界坐标系中产生虚假反向位移。`q(t_img)` 在串口接收历史队列 `queue_{1000}` 中按 `t_img` 精确等待（上限 `imu_wait_ms_`）并做四元数球面线性插值（超出 `imu_max_age_ms_` 抛出过期异常），彻底消除图像-IMU 异步相位差。
   - **`Gimbal::latest_pose()`（非消费式实时读取，用于控制监控）**：100 Hz 规划与监控线程不能也不应消费视觉线程依赖的历史插值队列。`latest_pose()` 直接加锁拷贝最新接收到的 `(latest_q_, latest_pose_time_)`，既不影响 `q(t_img)` 插值，又能用于实时计算 `pose_age_ms` 过期看门狗与云台当前跟随误差。
2. **为什么同时存在 `Planner::plan` 与 `Planner::plan_at`？**
   - 实机运行时 `plan(target_opt, bullet_speed)` 自动注入当前系统时钟 `steady_clock::now()`，使 `delay_time` 从当前控制时刻起算；
   - 离线录像回放（`auto_aim_test`、`main_logic_test --video`）与仿真闭环时，推理和显示耗时不等于目标物理运动时间，因此必须显式传入录像/仿真时钟 `frame_ts` 调用 `plan_at(target_opt, bullet_speed, frame_ts)`，确保时间一致性。

---

## 第 4 章：四大实机运行与测试入口对比解析

| 入口程序 | 源码位置 | IMU / 相机输入 | 并发模型 | 串口下发与开火门控 | 核心定位与独特逻辑 |
|---|---|---|---|---|---|
| `standard_mpc` | `src/standard_mpc.cpp` | 强制真实 `io::Gimbal` + `io::Camera` | 视觉主线程 + 100 Hz `plan_thread`（`AUTO_AIM` 启用，`SMALL/BIG_BUFF` 主线程直算） | 真实下发，允许 `plan.fire`（`mode=0/1/2`） | 正式比赛主程序，含 `Recorder` 同步录像与四模式自动切换 |
| `tracking_test` | `src/tracking_test.cpp` | 真实串口 + 相机（含 `--self-test` PTY+录像离线模式） | **双自检前置门禁**（Gate1 只读串口 + Gate2 相机/主逻辑探针）→ 100 Hz 闭环 + 可选 HUD | 默认实发跟随帧（支持 `--dry-run`），**常量 `fire=false` + 字节级 `encoded[2] != 2` 断言死锁禁火** + `250ms/200ms` 失联看门狗 | 上车纯云台跟随验收，实时统计 `abs_yaw/pitch_err` Mean/P95 |
| `main_logic_test` | `src/main_logic_test.cpp` | 真实相机/串口，或 `--no-gimbal` 虚拟姿态 / `--video`+`--imu-txt` | 实机模式 100 Hz `plan_thread`；视频模式同步调用 `plan_at` | 默认 **`DRY-RUN`（零字节发送）**；显式 `--send` 才发且强制 `fire=false`（HUD 44B 预览与真实线缆 `mode=1` 一致） | `--enemy-color=auto` 自适应、检测框+绿框 EKF+红十字瞄准+44B 双行 hex HUD 弹窗与最佳帧 PNG 截图 |
| `gimbal_serial_test` | `tests/gimbal_serial_test.cpp` | 仅打开 `io::Gimbal`（含 `--self-test` Linux `openpty()` 双协议回环） | 单线程轮询串口统计与定时发送 | 默认**严格只读（`tx_attempts=0`）**；`--check-live` 1.5s 在线门禁；`--send-zero`/`--send-angles` 强制 `fire=false` 且退出发零帧 | 串口链路诊断、错尾/丢字节统计、44B RX/TX hex 预览、缺口扫描列设备与四步排障 |
