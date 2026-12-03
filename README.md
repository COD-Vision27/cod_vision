# RoboMaster 实机视觉自瞄最终执行仓库（纯实机版）

本仓库（`main` 唯一主分支）为面向车载小主机直接克隆部署的**纯实机最终执行版本**（不含任何图形仿真器、离线训练或冗余外部包装模块）。核心视觉与控制主链路基于同济 [TongjiSuperPower/sp_vision_25](https://github.com/TongjiSuperPower/sp_vision_25)（保留 [LICENSE](LICENSE)）重构收敛为：

**工业相机采集 → OpenVINO YOLO 检测 → Solver/PnP 空间解算 → Tracker 11维整车 EKF → Planner 双轴受约束 TinyMPC → 44字节云台串口通信 (`uart44` / `quaternion44`)**

---

## v.0.2 工具更新

`split_video` 按起止帧裁剪视频和配套文本，起止下标均包含在输出中。交互运行时逐帧预览，批处理可加 `--no-preview`。例如，下面的命令从 `sample.avi` 和 `sample.txt` 取出第 0 帧，并生成 `clip.avi` 和 `clip.txt`。

```bash
./build/split_video sample --start-index=0 --end-index=0 --output-path=clip --no-preview
```

本次更新还包括独立进程日志、源码快照校验和导出目录保护。

## 一、远程小主机一键克隆部署与双套发行包

本仓库默认主分支 `main` 即为纯净实机源码版，同时支持通过打包脚本生成本系统同构免编译发行包（完整说明见 [开发、编译与脚手架手册](DEVELOPMENT_GUIDE.md)）：

- **方式 1：直接克隆 `main` 分支自行编译（推荐，通用全部 Linux 平台）**：

```bash
git clone https://github.com/COD-Vision27/cod_vision.git
cd cod_vision

# 一键编译、CTest 自检并自动扫描当前串口/相机生成 configs/standard3.local.yaml
# （首次裸机部署可附加 --install-apt --setup-udev 自动配置系统库与相机/串口 USB 权限）
./scripts/bootstrap.sh
```

- **方式 2：使用本系统同环境免编译可执行发行包** — **仅限与构建宿主机相同系统环境（Ubuntu 24.04 LTS x86_64, glibc 2.39, CXX11_ABI=1）**，可在开发机通过 `./scripts/package_release.sh --mode=prebuilt`（或一键远程推送 `./scripts/deploy_remote.sh <user@host> '~/cod_vision' --use-prebuilt`）分发，内含 29 个相对 RPATH 预编译可执行程序与 OpenVINO 2024.6 / 海康 MVS / 迈德威视内置运行时（目标机无需安装编译器、OpenVINO 或 MVS）：

```bash
# 解压免编译发行包后（或从 GitHub Tag v1.0.0-final-prebuilt-ubuntu24.04-x86_64 下载解压）：
./scripts/bootstrap.sh --use-prebuilt --setup-udev
```

> 所有实机程序统一通过 `./scripts/sp_run.sh <工具名>` 启动，脚本会自动切换根目录并导出海康 `/opt/MVS`（`MVCAM_COMMON_RUNENV`）或内置 `bundled_runtime/` 与 OpenVINO 动态库路径，避免非交互式 SSH 或开机自启报错找不到相机。运行 `./scripts/sp_run.sh --list` 可随时查看完整工具箱列表。

---

## 二、上车标准三步流程：双项自检 → 纯跟踪测试（禁发射）→ 正式运行

### 第 1 步：云台通信 + 同济主逻辑双项自检

```bash
# 1) 软件全链路自检（无需接相机/串口，验证 44B 串口协议栈 + YOLO/PnP/EKF/TinyMPC 主逻辑 + 禁火门禁）
./scripts/self_check.sh

# 2) 实机硬件在线双自检（接好电控串口与工业相机后执行，只读零控制下发）
./scripts/self_check.sh --live configs/standard3.local.yaml
```

也可以分别单独运行两项专项调试工具：

```bash
# 专项工具 A：云台串口通信监控与诊断（默认严格只读 tx_attempts=0，实时显示姿态 deg/rad、帧率与 44B 原始帧 hex）
./scripts/sp_run.sh gimbal_serial_test configs/standard3.local.yaml

# 专项工具 B：同济主逻辑可视化干跑（支持 --no-gimbal 无云台联调，弹窗标记检测框、绿色 EKF 重投影、红十字瞄准点与 44B 待发帧）
./scripts/sp_run.sh main_logic_test configs/standard3.local.yaml --no-gimbal --enemy-color=auto
```

### 第 2 步：实车纯跟踪测试（双自检通过后仅跟随、硬件级死锁不发射）

当需要上车实际驱动云台检验跟随响应与稳定性、但**严禁发射弹丸**时，使用专用工具 `tracking_test`：

```bash
# 自动顺序执行 [Gate 1 云台串口在线自检] + [Gate 2 相机与同济主逻辑自检]；
# 仅当两项自检全部 PASS 后才进入 100 Hz 闭环跟随，且代码级硬锁 fire=false（wire_mode <= 1）
./scripts/sp_run.sh tracking_test configs/standard3.local.yaml --enemy-color=auto
```

- **双自检前置门禁**：任一门禁失败（串口断线、无有效 44B 帧、姿态过期、相机无图或 TinyMPC 异常）立即中止，全程零字节发送。
- **零发射死锁保障**：`tracking_test` 无任何开火参数开关，底层发送恒定 `fire=false`，且每周期对编码后的 44B 帧做字节级断言（`frame[2] != 2`）；目标丢失、图像/姿态超时或按 `q` / `Ctrl+C` 退出时自动补发全零停控帧释放云台。

### 第 3 步：正式自瞄/打符主程序

在标定参数、云台转向极性与纯跟踪误差全部验收合格后，启动正式主程序：

```bash
./scripts/sp_run.sh standard_mpc configs/standard3.local.yaml
```

### 附：棋盘格全流程自主标定（内参 + 手眼外参一键完成）与高帧率开关

- **装车全流程零按键自主标定（默认 `--mode=all`：相机内参 + 手眼外参一键写回）**：
  - 连接相机与云台串口后执行一行命令（`11x8` 指棋盘格黑白方格**内角点列×行** = `方格列数-1 × 方格行数-1`；`25` 为单格物理边长 `mm`，因手眼平移向量 `t_camera2gimbal` 依赖真实尺度，`all`/`handeye` 模式下必须显式提供）：
    1. **阶段 1/2（内参）**：移动/倾斜棋盘格，经连续 4 帧 `< 1.5 px` 防抖与 7 维位姿去重采满 18 帧，自动解算并先行原子写回 `camera_matrix`、`distort_coeffs`；
    2. **阶段 2/2（手眼外参）**：**固定摆放棋盘格不动**，缓慢转动云台覆盖不同 Yaw（`>= 8°`）与 Pitch（`>= 5°`）角度并停稳约 `0.3s`，经相机 `< 1.2 px` + IMU `< 0.15°` 双重静止门限、180° 方向锁定与双求解器交叉校验，自动解算并**100% 保留原有注释原子写回 `R_camera2gimbal`、`t_camera2gimbal` 及偏角诊断注释**！

```bash
# 1) 装车连接相机+IMU，一行命令完成【相机内参 + 手眼外参】全流程自主标定并原位写回全部参数
./scripts/auto_calibrate.sh configs/standard3.local.yaml 11x8 25

# 2) 未接云台串口时仅自动标定相机内参（或传 --mode=handeye 仅重标手眼外参）
./scripts/auto_calibrate.sh configs/standard3.local.yaml 11x8 --no-gimbal
./scripts/auto_calibrate.sh configs/standard3.local.yaml 11x8 25 --mode=handeye

# 3) 离线 15 视角内参 + 15 姿态手眼完整 --mode=all 闭环精度与 YAML 无损写回自检
./scripts/auto_calibrate.sh --self-test
```

- **高吞吐无损运行时 YAML 开关**（位于 `configs/*.yaml` 神经网络与运行参数区）：
  - `async_infer: true`（默认 `true`）：开启双独立输入缓冲 + 双 `ov::InferRequest` 严格 FIFO 异步推理流水线，将下一帧 OpenVINO 推理与上一帧后处理 / PnP / EKF 重叠执行（设为 `false` 可切回单步同步推理对比）；
  - `reuse_infer_request: true`（默认 `true`）：复用预分配 Letterbox 缓冲与推理请求，消除逐帧内存分配开销；
  - `enable_recorder: false`（`standard_mpc` 默认 `false`）：正式比赛默认关闭 30fps MJPG 后台编码写盘以避免抢占推理 CPU，需录制赛场 `AVI+TXT` 素材时显式设为 `true`。

---

## 三、完整实车工具箱速查表

| 工具命令 (`./scripts/sp_run.sh <工具>`) | 功能定位 | 是否写串口 / 是否允许开火 |
|---|---|---|
| `self_check [--live]` | 一键执行云台串口协议 + 同济主逻辑 + 跟踪门禁自检 | 只读不写串口 / 绝不开火 |
| `gimbal_serial_test` | 云台串口姿态监控、44B 十六进制预览、`--check-live` 门禁、`--send-angles` 定点测试 | 默认只读；显式发送时强制禁火 |
| `main_logic_test` | 全链路可视化联调弹窗（检测框 + EKF 重投影 + 预测准星 + 44B 待发帧 HUD），支持 `--no-gimbal` | 默认 `DRY-RUN`；`--send` 时强制禁火 |
| `tracking_test` | **双自检前置门禁 + 100 Hz 实车纯云台跟踪能力测试**（实时统计 yaw/pitch 跟随误差） | 双门禁通过后发跟随帧 / **硬锁禁火 (`fire=0`)** |
| `camera_test` | 工业相机曝光、增益、分辨率与原始取流帧率检查 | 不连串口 |
| `camera_detect_test` | 工业相机实时取流 + 单模块 YOLO 检测帧率调试 | 不连串口 |
| `auto_calibrate_camera` | **棋盘格内参 + 手眼外参全流程自主标定**（默认 `--mode=all` 两阶段零按键自动采样写回；支持 `--no-gimbal` 纯内参；同 `auto_calibrate.sh`） | 只读姿态（`--no-gimbal` 时不连串口） |
| `capture` | 标定板图像与同步云台四元数成对采集 | 只读姿态 |
| `calibrate_camera` | 相机内参矩阵与畸变系数离线标定解算 | 离线计算 |
| `calibrate_handeye` | 相机-云台手眼旋转与平移外参标定解算 | 离线计算 |
| `auto_aim_test` | 赛场 `AVI + TXT` 同钟录像离线回放与算法复盘 | 离线回放 |
| `standard_mpc` | 正式比赛自瞄/能量机关主控制程序 | 实发控制与开火指令 |

---

## 四、目录结构与专题文档

- `src/`：实机主入口（`standard_mpc.cpp`、`tracking_test.cpp`、`main_logic_test.cpp`、`auto_aim_debug_mpc.cpp`）
- `tasks/auto_aim/`：同济核心算法（`YOLO` OpenVINO 封装、`Solver` PnP、`Tracker`/`Target` 11维整车 EKF、`Planner` 双轴 TinyMPC）
- `tasks/auto_buff/` & `tasks/omniperception/`：能量机关与可选多相机方位感知模块
- `io/`：海康/迈德威视工业相机驱动与 44 字节 `Gimbal` 串口通信（`uart44` / `quaternion44`）
- `calibration/` & `tests/`：C++ 标定工具集（含内参+手眼全流程自主标定 `auto_calibrate_camera.cpp`）与串口/几何/延迟自动化测试
- `configs/`：算法与设备配置模板（实车参数请保存在已忽略的 `configs/*.local.yaml` 中，切勿提交私人设备号或日志）
- `scripts/`：一键自举编译（`bootstrap.sh` / `bootstrap_target.sh`）、双项自检（`self_check.sh`）、统一运行器（`sp_run.sh`）、棋盘格内参+手眼全流程自主标定（`auto_calibrate.sh`）、远程推送（`deploy_remote.sh`）与双版本打包（`package_release.sh`）

进一步架构与参数细节见：[核心主逻辑与算法详解](MAIN_LOGIC.md) · [开发、编译与脚手架手册](DEVELOPMENT_GUIDE.md) · [44字节串口通信协议](SERIAL_IMU_GUIDE.md) · [工业相机指南](CAMERA_GUIDE.md) · [相机与手眼标定指南](CALIBRATION_GUIDE.md) · [Planner/TinyMPC 算法详解](PLANNER_DEVELOPMENT_GUIDE.md) · [配置字段说明](configs/README.md)。
