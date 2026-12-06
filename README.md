# COD Vision 27 — RoboMaster 实机视觉自瞄执行仓库

本仓库（`main` 主分支）为面向车载工控机直接部署运行的 **RoboMaster 纯实机视觉自瞄与打符执行代码库**（不含图形仿真器与离线训练脚本）。核心视觉与控制链路基于 [TongjiSuperPower/sp_vision_25](https://github.com/TongjiSuperPower/sp_vision_25)（保留 [LICENSE](LICENSE)）重构与工程优化为：

**工业相机采集（`PopWhenFull` 零阻塞队列）→ OpenVINO 双槽异步 YOLO（`async_infer`）→ Solver/PnP（Eigen + 抛物线 `optimize_yaw` V2）→ Tracker 11 维整车 EKF → Planner 2 次飞行时间迭代 + 双轴 TinyMPC → 44 字节云台串口通信（`uart44` / `quaternion44`）**

---

## 一、文档导航

仓库根目录提供**四份核心文档**，按阅读场景分工如下：

| 文档 | 定位与核心内容 |
|---|---|
| **[README.md](README.md)**（本页） | 项目总览、环境要求、编译/免编译快速上手、实车上车五步标准流程与仓库目录树 |
| **[PROJECT_INTRODUCTION.md](PROJECT_INTRODUCTION.md)** | 项目架构、并发线程与异步流水线三不变量、相机与 44B 串口架构、YOLO/PnP/EKF/TinyMPC 核心算法、内参+手眼标定原理与核心 YAML 配置表 |
| **[SCRIPTS_GUIDE.md](SCRIPTS_GUIDE.md)** | `scripts/` 全部 7 个脚本逐一详解、`tools/` 校验与打包工具、29 个可执行目标与 9 项 CTest 矩阵、CMake 构建选项与双形态发行包指南 |
| **[SERIAL_IMU_GUIDE.md](SERIAL_IMU_GUIDE.md)** | 云台 44 字节串口通信协议（`uart44` / `quaternion44` 逐字节偏移表、C 结构体参考）、时间插值机制、串口联调命令与常见排障 |
| **[configs/README.md](configs/README.md)** | 各模板配置文件用途与本地私有配置（`*.local.yaml`）隔离规范 |

---

## 二、软硬件系统环境要求

| 维度 | 推荐基线 | 说明 |
|---|---|---|
| **操作系统与架构** | Ubuntu 24.04 LTS (`x86_64`) | 自行编译支持主流 Linux x86_64/arm64；免编译发行包**仅限** Ubuntu 24.04 x86_64（glibc 2.39, `_GLIBCXX_USE_CXX11_ABI=1`） |
| **编译工具链** | GCC 13+（C++17）、CMake 3.16+ | 需安装 `libopencv-dev`、`libeigen3-dev`、`libceres-dev`、`libyaml-cpp-dev`、`libfmt-dev`、`libspdlog-dev`、`nlohmann-json3-dev`、`libusb-1.0-0-dev` |
| **神经网络推理引擎** | OpenVINO C++ Runtime `2024.6.0` | 默认安装于 `/opt/intel/openvino_2024.6.0/runtime`；免编译包已内置 |
| **工业相机与 SDK** | 海康机器人（USB 3.0，MVS 4.8+）或迈德威视 | 推荐使用 USB 3.0 接口以跑满 150 FPS；海康运行库位于 `/opt/MVS/lib/64`，迈德威视 SDK 已内置于 `io/mindvision/` |
| **云台电控通信** | USB 转串口 / ACM（默认 921600 bps，可在 YAML 配置，44 字节 `SP` 协议） | 建议通过 `/dev/serial/by-id/...` 绑定并在 `configs/*.local.yaml` 中配置，避免设备号漂移 |

---

## 三、快速部署：自行编译 vs 免编译发行包

### 方式 1：克隆 `main` 自行编译（推荐，通用 Linux 平台）

```bash
git clone https://github.com/COD-Vision27/cod_vision.git
cd cod_vision

# 一键编译全仓 29 个目标、运行 CTest 自检并扫描串口/相机生成 configs/standard3.local.yaml
# 首次裸机部署可附加 --install-apt --setup-udev 自动安装依赖与配置 USB/串口权限
./scripts/bootstrap.sh
```

### 方式 2：同系统免编译可执行发行包（Ubuntu 24.04 x86_64 专用）

开发机可通过 `./scripts/package_release.sh --mode=prebuilt`（或一键远程推送 `./scripts/deploy_remote.sh <user@host> '~/cod_vision' --use-prebuilt`）生成包含 29 个相对 `$ORIGIN` RPATH 可执行文件与 OpenVINO / MVS 内置运行时的免编译包，目标机无需安装编译器、OpenVINO 或 MVS：

```bash
# 解压免编译发行包后执行免编译自举与 USB 权限配置
./scripts/bootstrap.sh --use-prebuilt --setup-udev
```

> **统一运行入口**：所有实机与调试程序均建议通过 `./scripts/sp_run.sh <工具名> [参数...]` 启动。脚本自动切换仓库根目录，并严格前置 `/opt/MVS/lib/64`（导出 `MVCAM_COMMON_RUNENV`）或包内 `bundled_runtime/` 与 OpenVINO/TBB 动态库路径，防止非交互式 SSH 或开机自启报错。运行 `./scripts/sp_run.sh --list` 查看全部工具。

---

## 四、实车上车五步标准流程

### 第 1 步：环境自举与本地配置生成

```bash
./scripts/bootstrap.sh
# 检查自动生成的本地私有配置（已 .gitignore，绝不入库）
ls -l configs/standard3.local.yaml
```

确认常用无损高帧率开关（位于 `configs/standard3.local.yaml`）：
- `async_infer: true`（默认开启）：双独立输入缓冲 + 双 `ov::InferRequest` 严格 FIFO 异步推理流水线；
- `reuse_infer_request: true`（默认开启）：复用 Letterbox 缓冲与推理请求，零精度偏差；
- `enable_recorder: false`（`standard_mpc` 默认关闭）：避免比赛时后台 MJPG 编码抢占推理 CPU，需录赛场素材时再改为 `true`。

### 第 2 步：棋盘格全流程自主标定（内参 + 手眼外参一键完成）

连接相机与云台串口后，运行一行命令完成两阶段零按键自主标定并保留原注释原子写回 `configs/standard3.local.yaml`（`11x8` 为棋盘格**内角点列×行** = `方格列数-1 × 方格行数-1`，`25` 为单格边长 `mm`）：

```bash
# 默认 --mode=all：阶段 1 移动标定板标内参 -> 阶段 2 固定标定板转动云台标手眼外参
./scripts/auto_calibrate.sh configs/standard3.local.yaml 11x8 25

# 仅标定相机内参（无需接云台串口）或仅重标手眼外参：
./scripts/auto_calibrate.sh configs/standard3.local.yaml 11x8 --no-gimbal
./scripts/auto_calibrate.sh configs/standard3.local.yaml 11x8 25 --mode=handeye
```

### 第 3 步：离线 + 在线双项自检（只读零控制）

```bash
# 1) 离线全链路软件自检（无需相机/串口，验证 44B 协议、主逻辑与禁火门禁）
./scripts/self_check.sh

# 2) 实机硬件在线双自检（接好相机与电控串口后执行，严格只读零下发）
./scripts/self_check.sh --live configs/standard3.local.yaml
```

如需单独排查，可分别运行 `./scripts/sp_run.sh gimbal_serial_test configs/standard3.local.yaml`（44B 串口监控）与 `./scripts/sp_run.sh main_logic_test configs/standard3.local.yaml --no-gimbal --enemy-color=auto`（全链路 HUD 干跑）。

### 第 4 步：实车纯跟踪闭环测试（代码级硬锁禁发射）

双自检通过后，上车检验云台动态跟随响应与误差，**代码级死锁 `fire=false`（`frame[2] != 2` 字节断言），严禁发射弹丸**：

```bash
./scripts/sp_run.sh tracking_test configs/standard3.local.yaml --enemy-color=auto
```

任一前置门禁失败立即中止（零字节发送）；丢失目标、超时或按 `q` / `Ctrl+C` 退出时自动补发全零停控帧释放云台。

### 第 5 步：正式比赛主程序运行

确认标定参数、云台极性与纯跟踪误差全部验收合格后，启动正式自瞄/能量机关主程序：

```bash
./scripts/sp_run.sh standard_mpc configs/standard3.local.yaml
```

---

## 五、常用实车工具速查表

| 工具命令（`./scripts/sp_run.sh <工具>`） | 功能定位 | 串口 / 开火权限 |
|---|---|---|
| `gimbal_serial_test` | 云台 44B 串口姿态监控、`--check-live` 门禁、`--send-angles` 定点测试 | 默认只读；显式发送强制禁火 |
| `main_logic_test` | 全链路可视化联调 HUD（检测框 + EKF 重投影 + 预测准星 + 44B 预览） | 默认 `DRY-RUN`；`--send` 强制禁火 |
| `tracking_test` | 双自检前置门禁 + 100 Hz 实车纯云台跟踪闭环测试 | 门禁通过后跟随 / **硬锁禁火** |
| `auto_calibrate_camera` | 棋盘格内参 + 手眼外参全流程自主标定（同 `./scripts/auto_calibrate.sh`） | 只读姿态（`--no-gimbal` 不连串口） |
| `camera_test` / `camera_detect_test` | 工业相机曝光增益原始取流 / 单模块 YOLO 帧率调试 | 不连串口 |
| `auto_aim_test` | 赛场 `AVI + TXT` 同钟录像离线回放与算法复盘 | 离线回放 |
| `split_video` | 按起止帧（双闭区间）无损裁剪 `AVI + TXT` 录像，支持 `--no-preview` 批处理与中断回滚 | 离线处理 |
| `standard_mpc` | 正式比赛自瞄 / 能量机关主控制程序 | 实发控制与开火指令 |

> 完整 29 个可执行目标、7 个自动化脚本参数与 9 项 CTest 回归矩阵见 [SCRIPTS_GUIDE.md](SCRIPTS_GUIDE.md)。

---

## 六、仓库目录结构

```text
cod_vision/
├── README.md                    # 项目首页、快速部署与实车上车五步流程（本文件）
├── PROJECT_INTRODUCTION.md      # 项目架构、并发流水线、核心自瞄算法与标定原理详解
├── SCRIPTS_GUIDE.md             # 全部脚本、工具、CMake 构建选项、CTest 与发行包手册
├── SERIAL_IMU_GUIDE.md          # 云台 44 字节串口协议（uart44/quaternion44）与联调排障手册
├── CMakeLists.txt               # 顶层构建与 9 项 CTest 注册配置
├── LICENSE                      # 开源许可证（保留上游 TongjiSuperPower/sp_vision_25 许可）
├── src/                         # 实机主入口（standard_mpc、tracking_test、main_logic_test、auto_aim_debug_mpc）
├── tasks/
│   ├── auto_aim/                # YOLO（V5/V8/11 双槽异步）、Solver（optimize_yaw V2）、Tracker EKF、Planner TinyMPC
│   ├── auto_buff/               # 能量机关识别与预测模块
│   └── omniperception/          # 可选多相机全方位感知模块
├── io/                          # 海康 / 迈德威视 / USB 相机驱动与 44B 云台串口协议（uart44 / quaternion44）
├── calibration/                 # 自主标定（auto_calibrate_camera）、capture、calibrate_camera/handeye、split_video
├── tools/                       # 日志、录像器、无锁/线程安全队列、源码清单校验与确定性双版本打包器
├── tests/                       # 串口协议、几何、延迟、split_video 与 release_packager 自动化测试
├── configs/                     # 算法与设备模板配置（含 configs/README.md；私有配置存于已忽略的 *.local.yaml）
├── scripts/                     # 7 个运维脚本（bootstrap、bootstrap_target、sp_run、auto_calibrate、self_check、package_release、deploy_remote）
├── assets/                      # 离线演示素材与模型权重资源
└── docs/                        # 受控源码完整性清单（source-manifest.json）
```
