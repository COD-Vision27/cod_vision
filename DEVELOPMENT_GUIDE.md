# 开发、编译与实机脚手架使用手册

[项目首页](README.md) · [核心主逻辑与算法详解](MAIN_LOGIC.md) · [44字节串口协议](SERIAL_IMU_GUIDE.md) · [相机与手眼标定](CALIBRATION_GUIDE.md)

本仓库根目录即为独立的 `cod_vision`（`sp_vision`）纯实机工程目录，所有构建、包装打包与运行命令均默认在仓库根目录执行。

---

## 第 1 章：双套发行版说明与本系统标准环境基线

本项目在 GitHub（`git@github.com:COD-Vision27/cod_vision.git`）仅保留唯一纯净无仿真的实机主分支 `main`，并提供源码与同环境预编译两套发行形态：

| 发行版本 | 版本与归档标识 | 获取方式 | 包含内容 | 适用场景与系统约束 |
|---|---|---|---|---|
| **第 1 套：源码自行编译版** | 唯一主分支 `main`<br>Tag `v.0.2` | `git clone https://github.com/COD-Vision27/cod_vision.git`<br>或执行 `./scripts/package_release.sh --mode=source` | 纯净 C++ 源码、OpenVINO 模型、标定/测试工具、脚本与文档（不含仿真器、预编译二进制与外部 SDK 副本） | **全平台/异构环境通用**：任何 Ubuntu、Debian 或 `aarch64` 工控机克隆后自行编译 |
| **第 2 套：本系统同环境免编译可执行版** | 发布包 `cod_vision-*-prebuilt-ubuntu24.04-x86_64-*.tar.gz`<br>历史 Tag `v1.0.0-final-prebuilt-ubuntu24.04-x86_64` | 执行 `./scripts/package_release.sh --mode=prebuilt` 产包<br>或 `./scripts/deploy_remote.sh <user@host> '~/cod_vision' --use-prebuilt` | 第 1 套全部内容 + 29 个相对 `$ORIGIN` RPATH 预编译 ELF（`prebuilt/ubuntu24.04-x86_64/`）+ 内置 OpenVINO 2024.6 / oneTBB / 海康 MVS 4.8.1.2 运行时（`bundled_runtime/`）+ `RUNTIME_ENVIRONMENT.md` + `BUILD_METADATA.json` | **免编译、免装 OpenVINO 与 MVS 开箱即用**：**仅限与构建宿主机相同系统环境（Ubuntu 24.04 LTS x86_64, glibc 2.39, CXX11_ABI=1）** |

### 1.1 构建宿主机标准环境基线（免编译版适用边界）

> **重要限制声明**：第 2 套免编译完全可执行版内的 29 个预编译程序及内嵌 OpenVINO C++ Runtime 均链接并构建于下列**宿主机精确环境**；跨大版本系统（如 Ubuntu 20.04/22.04）或非 `x86_64`（如 `aarch64`）主机请勿直接使用预编译二进制，请直接克隆 `main` 分支自行编译。

| 类别 | 组件 | 本机标准版本基线 | 说明 |
|---|---|---|---|
| **OS 与内核** | 操作系统 / 架构 | `Ubuntu 24.04.5 LTS (Noble Numbat)` / `x86_64` | 内核 `Linux 6.8.0-149-generic` |
| **C/C++ 工具链** | glibc / GCC / CMake | `Ubuntu GLIBC 2.39-0ubuntu8.12` / `g++ 13.3.0` / `CMake 3.28.3` | `C++17`，`_GLIBCXX_USE_CXX11_ABI=1` |
| **内置运行时（免安装）** | OpenVINO C++ Runtime + oneTBB | `2024.6.0-17404-4c0f47d2335-releases/2024/6`（ABI=1） | 已随第 2 套发行版打入 `bundled_runtime/openvino/runtime/` |
| **内置运行时（免安装）** | 海康 MVS / 迈德威视 SDK | MVS `4.8.1.2` / `libMVSDK.so` | 已打入 `bundled_runtime/mvs/lib/` 与 `io/mindvision/lib/amd64/` |
| **同系统共享库（运行态需存在）** | OpenCV | `4.6.0+dfsg-13.1ubuntu1` (`libopencv-dev` / `406t64`) | Ubuntu 24.04 官方源 |
| **同系统共享库（运行态需存在）** | Ceres Solver | `2.2.0+dfsg-4.1ubuntu2` (`libceres4t64` / `libceres-dev`) | 能量机关打符非线性优化依赖 |
| **同系统共享库（运行态需存在）** | yaml-cpp / fmt / libusb | `libyaml-cpp0.8` (`0.8.0+dfsg-6build1`), `libfmt9` (`9.1.0+ds1-2`), `libusb-1.0-0` (`2:1.0.27-1`) | Ubuntu 24.04 官方源 |
| **仅源码编译期头文件库** | Eigen3 / spdlog / nlohmann-json | `libeigen3-dev` (`3.4.0-4build0.1`), `libspdlog-dev` (`1:1.9.2+ds-0.2`), `nlohmann-json3-dev` (`3.11.3-1`) | 仅源码编译需要 |

### 1.2 同环境免编译可执行版：3 步开箱直接运行

```bash
# 1) 在全新裸装 Ubuntu 24.04 x86_64 目标机补齐系统基础共享库（无需装编译器、OpenVINO 或海康 MVS）
sudo apt-get update && sudo apt-get install -y \
  python3 libopencv-dev libceres4t64 libyaml-cpp0.8 libfmt9 libusb-1.0-0 xvfb xauth usbutils

# 2) 免编译自举校验 + 配置 USB 相机权限 + 自动生成 configs/standard3.local.yaml
./scripts/bootstrap.sh --use-prebuilt --setup-udev

# 3) 运行软件自检与实机调试程序（sp_run.sh 自动绑定包内 bundled_runtime/）
./scripts/self_check.sh
./scripts/sp_run.sh main_logic_test configs/standard3.local.yaml --no-gimbal --enemy-color=auto
./scripts/sp_run.sh tracking_test configs/standard3.local.yaml --enemy-color=auto
```

---

## 第 2 章：如何从源码自行编译此项目（完整分步指南）

### 2.1 系统 `apt` 编译依赖一键安装

```bash
sudo apt-get update && sudo apt-get install -y \
  build-essential cmake pkg-config python3 \
  libopencv-dev libeigen3-dev libfmt-dev libspdlog-dev \
  libyaml-cpp-dev nlohmann-json3-dev libusb-1.0-0-dev \
  libceres-dev xvfb xauth usbutils
```

- `build-essential cmake pkg-config`：GCC 13、CMake 与链接基础工具链；
- `libopencv-dev libeigen3-dev`：图像处理、PnP 解算、EKF 与 TinyMPC 矩阵库；
- `libfmt-dev libspdlog-dev libyaml-cpp-dev nlohmann-json3-dev`：日志格式化、YAML 配置加载与 JSON 清单工具；
- `libusb-1.0-0-dev`：海康与迈德威视工业相机 USB 复位与枚举支持；
- `libceres-dev`：能量机关打符曲线拟合依赖（若目标机无 Ceres，可设 `-DSP_BUILD_BUFF=OFF` 仅编译自瞄与硬件工具）；
- `xvfb xauth usbutils`：无显示器环境下使用虚拟 X11（`xvfb-run`）测试可视化弹窗与 `lsusb` 排查设备。

### 2.2 OpenVINO 2024.6 C++ Archive SDK（`ABI=1`）与相机权限准备

1. **OpenVINO C++ Runtime 安装路径**：
   - 本项目 CMake 配置（`cmake/vision_core.cmake`）强制检查 `OpenVINO_GLIBCXX_USE_CXX11_ABI` 不得为 `"0"`。
   - 请从 Intel 官方下载适用于 Ubuntu 24.04 的 **OpenVINO 2024.6.0 C++ Archive**（`l_openvino_toolkit_ubuntu24_2024.6.0...tgz`），解压并软链至 `/opt/intel/openvino_2024.6.0/`（确保存在 `/opt/intel/openvino_2024.6.0/runtime/cmake/OpenVINOConfig.cmake`）。
   - **切勿**使用 `pip install openvino` 内附带的 C++ `.so`：PyPI 轮子以 `_GLIBCXX_USE_CXX11_ABI=0` 编译，与 Ubuntu 24.04 系统库 `libopencv-dev` / `libyaml-cpp-dev` 的 `ABI=1` 链接会直接触发符号未定义或运行时崩溃。
2. **海康机器人 MVS 与工业相机 USB 权限**：
   - 如在实机使用海康相机，推荐安装海康官方 MVS Linux SDK 至 `/opt/MVS`（若使用内置 MVS 运行时的预编译包则免装 `/opt/MVS`）。
   - 安装 udev 规则（或直接通过 `./scripts/bootstrap.sh --setup-udev` 自动写入 `/etc/udev/rules.d/80-sp-vision-devices.rules`）并加入用户组：
     ```bash
     echo 'SUBSYSTEM=="usb", ATTR{idVendor}=="2bdf", MODE="0666", GROUP="plugdev"' | sudo tee /etc/udev/rules.d/80-sp-vision-devices.rules
     echo 'SUBSYSTEM=="usb", ATTR{idVendor}=="f622", MODE="0666", GROUP="plugdev"' | sudo tee -a /etc/udev/rules.d/80-sp-vision-devices.rules
     sudo udevadm control --reload-rules && sudo udevadm trigger
     sudo usermod -aG dialout,plugdev "$USER"   # 串口与 USB 相机权限，修改组后需重新登录生效
     ```

### 2.3 方式一：一键自举编译与全套自检（推荐）

```bash
git clone https://github.com/COD-Vision27/cod_vision.git
cd cod_vision

# 自动校验源码 SHA-256 -> 发现 OpenVINO/Ceres -> Release 编译 -> 动态库与 CTest -> 初始化 configs/standard3.local.yaml
./scripts/bootstrap.sh
```

### 2.4 方式二：手动 CMake 分步配置、编译与验证

#### 1. CMake 构建选项说明

| CMake 变量 | 默认值 | 可选值与含义 |
|---|---|---|
| `CMAKE_BUILD_TYPE` | `Release` | 强烈建议 `Release`（开启编译器优化，保证 YOLO 与 TinyMPC 实时耗时达标） |
| `SP_BUILD_HARDWARE` | `ON` | `ON` 编译含相机驱动与 44B 串口测试在内的全部硬件程序；`OFF` 仅编译离线回放与标定解算程序 |
| `SP_BUILD_BUFF` | `ON` | `ON` 编译能量机关打符模块及 `standard_mpc`（需要 Ceres）；无 Ceres 时可设为 `OFF` |
| `SP_BUILD_OMNIPERCEPTION` | `OFF` | `ON` 额外编译多相机全向感知静态库 `omniperception`（依赖 `SP_BUILD_HARDWARE=ON`） |
| `OpenVINO_DIR` | 自动探测路径 | 指向含 `OpenVINOConfig.cmake` 的目录，通常为 `/opt/intel/openvino_2024.6.0/runtime/cmake` |

#### 2. 手动执行配置、编译与校验

```bash
cmake -S . -B build \
  -DCMAKE_BUILD_TYPE=Release \
  -DSP_BUILD_HARDWARE=ON \
  -DSP_BUILD_BUFF=ON \
  -DOpenVINO_DIR=/opt/intel/openvino_2024.6.0/runtime/cmake

cmake --build build -j"$(nproc)"

# 检查全部可执行程序动态库依赖（无 not found）并运行串口回环自测
./scripts/sp_run.sh --check

# 运行已注册的 CTest 自动化测试
ctest --test-dir build --output-on-failure
```

#### 3. 编译产出的全部 29 个可执行目标分类清单

- **核心实机主程序与视觉联调（4 个）**：`standard_mpc`、`tracking_test`、`main_logic_test`、`auto_aim_debug_mpc`
- **打符模块（2 个，`SP_BUILD_BUFF=ON`）**：`auto_buff_debug_mpc`、`auto_buff_test`
- **云台串口与规划测试（6 个）**：`gimbal_serial_test`、`gimbal_protocol_test`、`gimbal_test`、`dm_test`、`planner_test`、`planner_test_offline`
- **工业与 USB 相机测试（6 个）**：`camera_test`、`camera_detect_test`、`camera_thread_test`、`usbcamera_test`、`usbcamera_detect_test`、`multi_usbcamera_test`
- **标定与视频工具（6 个）**：`auto_calibrate_camera`、`capture`、`calibrate_camera`、`calibrate_handeye`、`calibrate_robotworld_handeye`、`split_video`
- **离线回放与几何/开火测试（5 个）**：`auto_aim_test`、`detector_video_test`、`camera_geometry_test`、`handeye_test`、`fire_test`

#### 4. 已注册的 CTest 测试内容

| CTest 名称 | 对应命令 | 验证内容 |
|---|---|---|
| `multi_camera_geometry` | `camera_geometry_test` | 多相机投影/几何变换一致性 |
| `gimbal_protocol` | `gimbal_protocol_test` | `uart44` / `quaternion44` 字节编码、分包与非法参数异常 |
| `gimbal_serial_selftest` | `gimbal_serial_test --self-test` | Linux `openpty()` 虚拟串口双协议回环、错尾/丢字节统计与缺口诊断 |
| `main_logic_offline` | `main_logic_test configs/demo.yaml --video=... --no-gimbal --headless --duration=2` | 离线 `demo` 全链路（YOLO→Solver→Tracker→TinyMPC→44B 编码）与最佳帧截图 |
| `tracking_test_selftest` | `tracking_test --self-test` | PTY + 录像双前置门禁、`fire=false` 死锁及字节断言（`frame[2] != 2`） |
| `auto_calibrate_selftest` | `auto_calibrate_camera --self-test` | 15 视角内参 + 15 姿态手眼（含偶对称棋盘格 180° 锁定与非单位 `R_gimbal2imubody`）`1440×1080` 合成 `--mode=all` 闭环精度（内参 `<1%`、`R` `<0.15°`、`t` `<5mm`）与原注释无损写回自检 |
| `gimbal_latency` | `tests/gimbal_latency_test.py build/gimbal_test` | 虚拟串口高帧率下 RX/TX 统计与延迟回归 |
| `release_packager` | `python3 -m unittest discover -s tests -p test_package_release.py` | 校验发布包与提交的一致性、文件扫描、摘要与导出回滚。安装 Python 即可运行，无需启用硬件构建。 |
| `split_video_files` | `python3 tests/test_split_video.py build/split_video` | 使用 FFmpeg 合成视频核对每帧画面与对应文本，并验证失败时保护旧输出。 |

裁剪的输入和输出参数都是文件名前缀。若文本提前结束，程序返回失败并报告帧号。默认预览允许按 `q` 结束当前片段；`--no-preview` 模式适合无显示器的批处理。


### 2.5 常见编译与运行排障指南

| 现象 | 原因定位 | 解决方法 |
|---|---|---|
| CMake 报错 `OpenVINO C++ ABI=1 SDK required` | 命中了 PyPI/Conda 附带的 `ABI=0` OpenVINO | 改用官方 Ubuntu 24.04 C++ Archive SDK，显式传 `-DOpenVINO_DIR=/opt/intel/openvino_2024.6.0/runtime/cmake` |
| 找不到 `Ceres` 配置导致 CMake 失败 | 未安装 `libceres-dev` | 安装 `sudo apt-get install -y libceres-dev`，或仅自瞄开发时改用 `-DSP_BUILD_BUFF=OFF`（`bootstrap.sh` 会自动降级） |
| 非交互 SSH 或自启服务报错 `MV_CC_EnumDevices failed: 0x80000006` | 缺少海康 `MVCAM_COMMON_RUNENV` 与 `LD_LIBRARY_PATH` | **务必**通过 `./scripts/sp_run.sh <程序名>` 启动（自动探测 `/opt/MVS/lib` 或 `bundled_runtime/mvs/lib`） |
| 启动提示 OpenVINO `GPU` 无设备或编译模型异常 | 小主机未装 `intel-opencl-icd`（仅集显设备节点存在但无 OpenCL ICD） | 将 `configs/*.local.yaml` 中 `device` 改为 `CPU`，推荐开启 `reuse_infer_request: true` 与 `inference_num_threads: 4` |
| 打开 `/dev/ttyACM*` 报 `Permission denied` | 当前用户不在 `dialout` 组或设备被其他进程占用 | 执行 `sudo usermod -aG dialout,plugdev "$USER"` 后重新登录，并用 `fuser /dev/ttyACM0` 排查占用 |

---

## 第 3 章：`scripts/` 目录全部 7 个脚本逐一详解手册

### 3.1 `scripts/bootstrap.sh` — 一键自举总入口

1. **功能定位与适用场景**：面向操作者在项目根目录执行的一键初始化与编译/免编译验收入口。
2. **内部执行流程**：自动定位当前 `scripts/` 目录并将所有命令行参数原封转发给同目录下的 `bootstrap_target.sh`（`exec "${SCRIPT_DIR}/bootstrap_target.sh" "$@"`）。
3. **命令行参数**：与 `bootstrap_target.sh` 完全一致（见 3.2 节）。
4. **环境变量与退出码**：透传 `bootstrap_target.sh` 全部环境变量与退出码（`0` 成功，非 `0` 失败）。
5. **典型实战示例**：
   ```bash
   ./scripts/bootstrap.sh --install-apt --setup-udev   # 全新裸机源码编译安装
   ./scripts/bootstrap.sh --use-prebuilt --setup-udev  # 同环境免编译发行版开箱启用
   ```

---

### 3.2 `scripts/bootstrap_target.sh` — 四阶段幂等目标机安装与自检脚本

1. **功能定位与适用场景**：在本地开发机或被推送部署的远程目标机上，实现源码/预编译完整性检查、依赖探测、编译或免编译自检以及硬件本地配置的幂等生成。
2. **内部执行流程拆解**：
   - **`[1/4]` 源码完整性校验**：执行 `python3 tools/check_tuned_sources.py --standalone`，核对 `docs/source-manifest.json` 内全部受控文件 SHA-256；
   - **`[apt / udev]`（可选）**：若传 `--install-apt` 则调用 `apt-get` 安装全部 C++/OpenCV/Ceres/USB 编译依赖；若传 `--setup-udev` 则写入 `/etc/udev/rules.d/80-sp-vision-devices.rules`（海康 `2bdf` / 迈德威视 `f622`）并检查 `dialout` / `plugdev` 组；
   - **`[2/4] & [3/4]` 构建或免编译校验**：
     - **编译模式（默认）**：按优先级探测非 `ABI=0` 的 `OpenVINOConfig.cmake`（正则忽略注释行）及可选 `CeresConfig.cmake`（自动决定 `SP_BUILD_BUFF=ON/OFF`）→ Release 编译至 `--build-dir` → 调用 `sp_run.sh --check` 检查所有 ELF 无缺库并跑 `gimbal_serial_test --self-test` → 运行 `ctest`；
     - **免编译模式（`--use-prebuilt`）**：跳过 CMake/GCC，校验 `prebuilt/ubuntu24.04-x86_64/` 存在后设置 `SP_PREFER_BUNDLED_RUNTIME=1` 运行 `sp_run.sh --check` 及 6 项离线冒烟验证（`camera_geometry_test`、`gimbal_protocol_test`、`gimbal_serial_test --self-test`、`tracking_test --self-test`、`gimbal_latency_test.py`、`main_logic_test` `demo` 截屏）；
   - **`[4/4]` 幂等本地配置生成**：若 `configs/standard3.local.yaml` **已存在则严格保留不覆盖**（打印 `[KEEP]`）；若不存在且未传 `--no-local-config`，则基于 `configs/standard3.yaml` 注入 `device: CPU`、`reuse_infer_request: true`、`inference_num_threads: 4`、`yolo_debug: false` 并自动扫描 `/dev/serial/by-id/*`（次选 `ttyACM0`/`ttyUSB0`）填入 `serial_imu.port`，同时通过 `lsusb` 提示已连接相机。
3. **完整命令行参数表**：

   | 参数 | 默认值 | 说明 |
   |---|---|---|
   | `-h`, `--help` | - | 打印帮助并退出 |
   | `--build-dir=<dir>` | `build` | 指定编译目录（相对项目根或绝对路径） |
   | `--jobs=<N>` | `min(nproc, 8)` | 并行编译线程数 |
   | `--install-apt` | 关 | 自动安装 Ubuntu C++/OpenCV/Eigen/Ceres/USB 系统依赖 |
   | `--setup-udev` | 关 | 写入海康/迈德威视 USB udev 规则并检查 `dialout,plugdev` 组 |
   | `--use-prebuilt` | 关 | 免编译模式：验证并启用 `prebuilt/ubuntu24.04-x86_64/` 与内置运行时 |
   | `--skip-tests` | 关 | 跳过 CTest 或预编译冒烟测试 |
   | `--no-local-config` | 关 | 跳过自动生成 `configs/standard3.local.yaml` |

4. **环境变量与退出码**：
   - 环境变量：`OpenVINO_DIR`（优先作为 CMake 候选路径）。
   - 退出码：`0` 全部通过；`1` 参数错误、哈希校验失败、未找到 ABI=1 OpenVINO、编译或测试失败。
5. **典型实战示例**：
   ```bash
   OpenVINO_DIR=/opt/intel/openvino_2024.6.0/runtime/cmake ./scripts/bootstrap_target.sh --jobs=8
   ./scripts/bootstrap_target.sh --use-prebuilt --no-local-config
   ```

---

### 3.3 `scripts/sp_run.sh` — 统一运行环境包装启动器

1. **功能定位与适用场景**：所有实机与离线测试程序的统一启动入口。彻底解决因工作目录不对导致相对路径 `assets/...` 加载失败、以及在非交互式 SSH / `systemd` / 开机自启下缺失海康 `MVCAM_COMMON_RUNENV` 报错 `0x80000006` 的问题。
2. **内部执行流程拆解**：
   - 自动切换到项目根目录 `SP_ROOT`；
   - 解析可执行目录 `BIN_DIR`：优先级 `$SP_BIN_DIR` → `./build`（存在 `*test*` 产物时）→ `./prebuilt/ubuntu24.04-x86_64`（同时自动开启 `SP_PREFER_BUNDLED_RUNTIME=1`）；
   - 将 `io/mindvision/lib/amd64` 与 `io/hikrobot/lib/amd64` 加入 `LD_LIBRARY_PATH`；
   - 解析海康 MVS 库并导出 `MVCAM_COMMON_RUNENV` 与 `LD_LIBRARY_PATH`（优先 `$MVS_LIB_ROOT`，在预编译模式优先 `bundled_runtime/mvs/lib`，否则优先 `/opt/MVS/lib` 并回退 `bundled_runtime/mvs/lib`）；
   - 解析 OpenVINO + oneTBB 动态库前置加入 `LD_LIBRARY_PATH`（支持 `$OpenVINO_DIR`、`/opt/intel/openvino*/runtime` 与 `bundled_runtime/openvino/runtime`）；
   - 针对 `standard_mpc` 无参数调用自动补全存在的 `configs/standard3.local.yaml` 或回退 `configs/standard3.yaml`。
3. **完整命令行参数表**：

   | 参数 / 子命令 | 说明 |
   |---|---|
   | `-h`, `--help` | 显示用法 |
   | `--list` | 中文打印 12 个常用实车工具速查列表（含 `auto_calibrate_camera`） |
   | `--env` | 打印解析后的 `SP_ROOT`、`BIN_DIR`、`MVCAM_COMMON_RUNENV`、`OPENVINO_RUNTIME_DIR`、`LD_LIBRARY_PATH` |
   | `--check` | 遍历 `BIN_DIR` 下全部 ELF 可执行程序执行 `ldd` 检查（要求 0 处 `not found`），并运行 `gimbal_serial_test --self-test` |
   | `self_check [args...]` | 转发至 `./scripts/self_check.sh` |
   | `auto_calibrate [args...]` | 转发至 `./scripts/auto_calibrate.sh`（棋盘格自主相机内参标定） |
   | `<program_or_cmd> [args...]` | 若命中 `$BIN_DIR/<program>` 则以配置好的环境 `exec` 启动；否则作为普通系统命令执行（如 `ctest`） |

4. **环境变量与退出码**：
   - 环境变量：`SP_BIN_DIR`、`SP_PREFER_BUNDLED_RUNTIME`（设为 `1` 时优先使用 `bundled_runtime/`）、`MVS_LIB_ROOT`、`OpenVINO_DIR`、`LD_LIBRARY_PATH`。
   - 退出码：`--check` 在缺库或空目录时返回 `1`；运行子程序时透传目标程序退出码。
5. **典型实战示例**：
   ```bash
   ./scripts/sp_run.sh --env
   ./scripts/sp_run.sh --check
   ./scripts/sp_run.sh main_logic_test configs/standard3.local.yaml --no-gimbal --enemy-color=auto
   ```

---

### 3.4 `scripts/self_check.sh` — 云台通信与同济主逻辑一键双项自检

1. **功能定位与适用场景**：上车联调前或实机故障排查时的无风险一键门禁脚本，涵盖离线全链路软件自检与在线实机只读自检两种模式。
2. **内部执行流程拆解**：
   - 顺序执行三项离线软件自检：
     - `[1/3]` `sp_run.sh --check`（动态库 + `gimbal_serial_test --self-test` PTY 回环）；
     - `[2/3]` `sp_run.sh main_logic_test --self-test`（`demo.avi/txt` 跑通 `YOLO -> PnP -> EKF -> TinyMPC -> 44B` 全链路）；
     - `[3/3]` `sp_run.sh tracking_test --self-test`（PTY + 录像双前置门禁与 `fire=false` 死锁断言）；
   - 若传入 `--live [cfg.yaml]`（默认自动选用 `configs/standard3.local.yaml` 或 `configs/standard3.yaml`），追加两项**只读零发送**实机在线检测：
     - `[LIVE 1/2]` `sp_run.sh gimbal_serial_test <cfg> --check-live`（1.5s 只读检验真实 44B 串口姿态流）；
     - `[LIVE 2/2]` `sp_run.sh main_logic_test <cfg> --headless --duration=2.0`（实机相机取流与主逻辑干跑）。
3. **命令行参数表**：

   | 参数 | 默认值 | 说明 |
   |---|---|---|
   | `-h`, `--help` | - | 显示帮助 |
   | `--live` | 关 | 开启实机物理串口与工业相机在线自检 |
   | `[cfg.yaml]` | `configs/standard3.local.yaml`（存在时） | 指定配置文件 |

4. **环境变量与退出码**：通过 `sp_run.sh` 继承全部运行环境；退出码 `0` 表示全部自检通过，非 `0` 表示对应环节失败。
5. **典型实战示例**：
   ```bash
   ./scripts/self_check.sh                                     # 纯软件双自检
   ./scripts/self_check.sh --live configs/standard3.local.yaml # 实机串口+相机在线双自检
   ```

---

### 3.5 `scripts/deploy_remote.sh` — 操作机一键远程流式推送与自举脚本

1. **功能定位与适用场景**：开发机通过 SSH（无需目标机安装 `rsync` 或配置远端 Git 仓库）将纯净源码版或预编译免编译版流式推送至任意远程 Linux 车载主机并自动执行远程自举验收。脚本内零硬编码任何 IP、账号或密钥。
2. **内部执行流程拆解**：
   - 自动校验 `<user@host>` 参数；
   - **本地 `$HOME` 防误展开保护**：若调用方未加单引号导致本地 Shell 把 `~/...` 展开成 `$HOME/...` 绝对路径，且远端用户名与本地不同，脚本自动将其重映射回远端 `$HOME/...`（保留 `/tmp/...` 等显式路径）；
   - 若未传 `--bundle`，自动调用 `tools/package_release.py` 在临时目录打包清洁归档（`--mode=source` 或 `--mode=prebuilt`）；
   - 通过 `ssh` 管道在远端先备份既有 `configs/*.local.yaml` 到临时目录 → `tar -xzf - --strip-components=1` 解压覆盖 → 恢复既有 `configs/*.local.yaml` → 执行远端 `bash "$DEST/scripts/bootstrap_target.sh"`。
3. **完整命令行参数表**：

   | 参数 | 默认值 | 说明 |
   |---|---|---|
   | `<user@host>`（必选） | - | 远端目标主机 SSH 地址（命令行显式传入） |
   | `[target_dir]` | `'~/cod_vision'` | 远端部署目录（建议加单引号） |
   | `--bundle=<tar.gz>` | 自动即时打包 | 直接推送指定本地 `.tar.gz` 发布包 |
   | `--with-runtime` | 关 | 打包并推送含 OpenVINO/MVS 运行时的 `prebuilt` 归档 |
   | `--use-prebuilt` | 关 | 透传 `--use-prebuilt` 给远端 `bootstrap_target.sh`（未指定 `--bundle` 时自动开启 `--with-runtime`） |
   | `--setup-udev` | 关 | 透传 `--setup-udev` 给远端 |
   | `--skip-tests` | 关 | 透传 `--skip-tests` 给远端 |
   | `--port=<ssh_port>` | SSH 默认 | 自定义 SSH 端口 |
   | `--ssh-opts="<opts>"` | 空 | 附加 SSH 参数（如 `"-i ~/.ssh/id_ed25519"`） |
   | `--dry-run` | 关 | 仅打印本地打包与远端 SSH 命令而不实际连接网络 |

4. **环境变量与退出码**：依赖本机 `ssh` 客户端与可选 `SSH_AUTH_SOCK`；退出码 `0` 表示远端推送与自举均成功，非 `0` 表示参数错误、隐私门禁拦截或 SSH/远端验收失败。
5. **典型实战示例**：
   ```bash
   ./scripts/deploy_remote.sh robot@<target_ip> '~/cod_vision' --dry-run
   ./scripts/deploy_remote.sh robot@<target_ip> '~/cod_vision' --setup-udev
   ./scripts/deploy_remote.sh robot@<target_ip> '~/cod_vision' --use-prebuilt
   ```

---

### 3.6 `scripts/package_release.sh` — 双版本发行打包与工作树导出入口

有 Git 的源码仓库使用同一提交中的文件和哈希清单制作发行包。两种归档的 `branch` 和 `tag` 均描述源码快照。直接检出提交时分支字段为 `null`，提交没有标签时标签字段为 `null`。没有 Git 元数据时两项均为 `null`。正式打包前请先提交要发布的改动。没有 Git 元数据的源码包按随包清单校验。导出时请选择与源码、运行库和归档输出目录分开的新目录、空目录，或工作区干净的专用 Git 工作树。已有本地草稿或忽略文件会使导出提前结束。


1. **功能定位与适用场景**：调用 `tools/package_release.py`，在本地可复现产出两套发行归档（源码自行编译版 + Ubuntu 24.04 x86_64 免编译可执行版），或导出用于推送 `final-prebuilt-ubuntu24.04-x86_64` GitHub 分支的洁净预编译工作树。
2. **内部执行流程与四大硬门禁**：
   - **门禁 1**：调用 `tools/check_tuned_sources.py --standalone` 核验所有受控文件 SHA-256；
   - **门禁 2（构建预编译版时）**：在 `/tmp` 隔离目录中用 `-ffile-prefix-map` + `-DCMAKE_BUILD_WITH_INSTALL_RPATH=ON` + `$ORIGIN/...` 相对 RPATH 编译，严格校验产出全部 **29 个**预期 ELF 可执行文件；
   - **门禁 3**：扫描全部文本与 ELF 二进制字节流，拦截任何 `/home/<user>`、私钥头、`*.local.*`、具体 `/dev/serial/by-id/*` 及私有 RFC1918 IP；
   - **门禁 4**：校验全部单文件体积严格 `< 95 MiB`，保证满足 GitHub 100 MiB 单文件上限；
   - 自动采集宿主机精确环境基线生成 `BUILD_METADATA.json` 与 `RUNTIME_ENVIRONMENT.md`，写出确定性 `.tar.gz`、`.sha256` 与 `RELEASE_MANIFEST.json`。
3. **完整命令行参数表**：

   | 参数 | 默认值 | 说明 |
   |---|---|---|
   | `-h`, `--help` | - | 打印帮助 |
   | `--mode=<all\|source\|prebuilt>` | `all`（单独传 `--export-prebuilt-dir` 时为仅导出） | 选择生成的发行包版本 |
   | `--output-dir=<dir>` | `artifacts/releases` | 输出 `.tar.gz`、`.sha256` 与 `RELEASE_MANIFEST.json` 的目录 |
   | `--export-prebuilt-dir=<dir>` | 无 | 导出完整的 `final-prebuilt-ubuntu24.04-x86_64` 目录树（保留目标目录 `.git`，供 `git worktree` 推送分支） |
   | `--openvino-runtime=<dir>` | `/opt/intel/openvino_2024.6.0/runtime` | 指定打入 `bundled_runtime/` 的 OpenVINO 运行时目录 |
   | `--mvs-lib=<dir>` | `/opt/MVS/lib` | 指定打入 `bundled_runtime/` 的海康 MVS `lib` 目录 |
   | `--jobs=<N>` | `min(nproc, 8)` | 隔离重定位编译的并发线程数 |
   | `--private-patterns=<json>` | 无 | 额外禁止出现的私有字符串 JSON 列表 |

4. **环境变量与退出码**：不依赖外部环境变量；任一门禁失败或编译缺件立即抛错并返回非 `0` 退出码。
5. **典型实战示例**：
   ```bash
   ./scripts/package_release.sh --mode=all
   ./scripts/package_release.sh --export-prebuilt-dir=/tmp/wt-prebuilt
   ```

---

### 3.7 `scripts/auto_calibrate.sh` — 棋盘格相机内参 + 手眼外参全流程自主标定入口

1. **功能定位与适用场景**：面向装车连接相机与电控云台串口（IMU）状态下，**一行命令、零按键操作自动完成“阶段 1 相机内参标定 + 阶段 2 相机-云台手眼外参标定”并将全部标定参数与中文诊断注释无损原位写回 YAML**。同时也支持 `--no-gimbal`（无需连接串口，仅标内参）与 `--mode=handeye`（复用已有内参，仅重标手眼外参）。
2. **内部执行流程与多重几何质量门限**：
   - 自动切换工作目录至 `SP_ROOT`，内置与 `sp_run.sh` 完全一致的海康 `/opt/MVS/lib/64` 动态库严格前置优先级（自动剥离旧版 `io/hikrobot/lib/amd64` 干扰并导出 `MVCAM_COMMON_RUNENV`）及 OpenVINO + TBB 运行时路径，调用 `auto_calibrate_camera`；
   - **阶段 1/2（相机内参采样与先行落盘）**：移动并 `20°~45°` 倾斜棋盘格，经 `cv::findChessboardCornersSB`（回退 `findChessboardCorners + cornerSubPix`）、**连续 4 帧位移 `< 1.5 px` 防运动模糊门限**与**7 维位姿特征欧氏距离 `>= 0.11` + `0.45 s` 冷却去重门限**采满样本后，用 `cv::CALIB_FIX_K3` 解算并**先行原子写回** `camera_matrix`、`distort_coeffs` 与 `# 重投影误差: X.XXXXpx`（确保阶段 2 即使中断也不丢失内参成果）；
   - **阶段 2/2（装车手眼外参采样与防退化解算）**：留出 `2.0 s` 准备期提示操作者**将棋盘格固定摆放不动**并缓慢转动云台，严格执行四重防呆保障：
     1. **相机 + IMU 双重静止门限**：连续 `4` 帧同时满足角点帧间平均位移 `< 1.2 px` 且 `gimbal.q(timestamp)` 帧间姿态角变化 `< 0.15 deg` 才抓拍，彻底消除相机-串口微秒/毫秒级同步残差与运动模糊；
     2. **双轴旋转激励与可观性门限**：相邻样本云台旋转角步进 `>= 3.5 deg`，HUD 实时展示 `R_gimbal2imubody` 变换后的云台 `yaw / pitch / roll` 与跨 $\pm 180^\circ$ 安全的 `ΔYaw`、`ΔPitch` 跨度，强制要求 **`ΔYaw >= 8.0 deg` 且 `ΔPitch >= 5.0 deg`**（防止 `AX=XB` 单轴退化，缺失哪一轴实时提示补转哪一轴）；
     3. **偶对称棋盘格 180° 刚体方向锁定与仓库坐标系精确对齐**：当 `|roll| < 75°` 时强制首行向量 `dx > 0`（反之整表 `std::reverse`，对应板面内 $\det=+1$ 的精确 $180^\circ$ 刚体旋转而非镜像，杜绝偶对称棋盘格 $R_z(180^\circ)$ 跳变）；在中心化 $Z=0$ 平面 `P_std` 上调用 `SOLVEPNP_IPPE + solvePnPRefineLM` 后经正交矩阵 $R_{\text{std}\leftarrow\text{board}}=\begin{bmatrix}0&-1&0\\0&0&-1\\1&0&0\end{bmatrix}$ ($\det=+1$) 转换至仓库标定板系 `P_board`；
     4. **双求解器交叉校验与标定板位移门禁**：调用 `cv::calibrateRobotWorldHandEye` 解算 `R_camera2gimbal`、`t_camera2gimbal`（m）及相机/标定板诊断偏角，同时用 `cv::calibrateHandEye` 交叉校验旋转一致性（`< 3.0 deg`）并核算全部采样帧下世界系标定板原点位置标准差 `board_pos_rms <= 0.05 m`，通过后原位保留注释原子写回全部外参与 3 行中文诊断注释。
3. **完整命令行参数表（注意棋盘格“内角点”与方格间距要求）**：

   > **棋盘格 `<cols>x<rows>` 与 `<square_mm>` 说明**：
   > 1. `<cols>x<rows>` 指**黑白方格内部交点的列数 × 行数**（即 `方格列数 - 1` × `方格行数 - 1`），例如 12×9 方格棋盘应填 `11x8`。
   > 2. 在默认 `--mode=all` 或 `--mode=handeye` 下，手眼平移向量 `t_camera2gimbal`（单位：米）直接取决于标定板物理尺寸，**必须显式提供第 3 位置参数 `<square_mm>`（或 `--square-mm=<float>`）**；仅在 `--mode=intrinsics` / `--no-gimbal` 纯内参模式下可省略（默认 `20.0`）。

   | 参数 | 默认值 | 说明 |
   |---|---|---|
   | `<config.yaml> <cols>x<rows> [square_mm]` | 必选（`--self-test` 除外） | 目标 YAML、内角点列×行及方格边长 mm（`all`/`handeye` 模式必传 `square_mm`） |
   | `--mode=<all\|intrinsics\|handeye>` | `all` | `all` 两阶段全标定；`intrinsics` 仅内参；`handeye` 仅手眼外参 |
   | `--no-gimbal` | 关 | 自动切为 `intrinsics` 纯内参模式，不连接云台串口 |
   | `--square-mm=<float>` | 纯内参默认 `20.0` | 棋盘格单格物理边长（mm），等效于第 3 位置参数 |
   | `--samples=<int>` / `--min-samples=<int>` | `18` / `8` | 阶段 1（内参）目标采样帧数与允许提前解算最少帧数 |
   | `--max-error-px=<float>` | `2.0` | 最大允许平均重投影误差（px），超限拒绝修改原 YAML |
   | `--handeye-samples=<int>` / `--min-handeye-samples=<int>` | `15` / `8` | 阶段 2（手眼）目标采样帧数与最少帧数 |
   | `--min-gimbal-step-deg=<float>` | `3.5` | 阶段 2 相邻采样云台最小旋转角距离（deg） |
   | `--min-yaw-span-deg=<float>` / `--min-pitch-span-deg=<float>` | `8.0` / `5.0` | 阶段 2 强制要求的云台双轴最小覆盖张角（deg） |
   | `--max-board-pos-rms-m=<float>` | `0.05` | 阶段 2 世界系标定板原点位置标准差上限（m） |
   | `--prep-sec=<float>` | `2.0` | 实机 `--mode=all` 下阶段 1 到阶段 2 的固定标定板准备倒计时（s） |
   | `--headless` | `DISPLAY` 为空时自动开启 | 无窗口自动采集模式（每 2 秒在终端打印采样与云台角度提示） |
   | `--images-dir=<dir>` / `--handeye-images-dir=<dir>` | 无 | 离线图片目录模式（手眼阶段自动读取同名 `<stem>.txt` 的 `w x y z` 四元数） |
   | `--save-images=<dir>` | 无 | 将采中的原图（及手眼 `<idx>.txt` 四元数）落盘保存至指定目录 |
   | `--self-test` | 关 | 15 视角内参 + 15 姿态手眼（`1440×1080` 合成真值）完整 `--mode=all` 闭环精度与无损写回自检 |
   | `-h`, `--help` | - | 打印中英文参数说明并退出 |

4. **环境变量与退出码**：
   - 环境变量：与 `sp_run.sh` 共享 `SP_BIN_DIR`、`SP_PREFER_BUNDLED_RUNTIME`、`MVS_LIB_ROOT`、`OpenVINO_DIR`、`DISPLAY` / `WAYLAND_DISPLAY`。
   - 退出码：`0` 全流程写回成功或 `--self-test` 通过；`1` 参数缺失、样本或双轴张角不足、误差超限或按 `q` 中止（失败环节绝不污染原 YAML，且阶段 2 中止不影响阶段 1 已落盘的内参）。
5. **典型实战示例**：
   ```bash
   ./scripts/auto_calibrate.sh configs/standard3.local.yaml 11x8 25
   ./scripts/auto_calibrate.sh configs/standard3.local.yaml 11x8 --no-gimbal
   ./scripts/auto_calibrate.sh configs/standard3.local.yaml 11x8 25 --mode=handeye
   ./scripts/auto_calibrate.sh --self-test
   ```

---

## 第 4 章：实车联调标准工作流、高帧率参数与源码完整性校验

1. **本地配置严格隔离**：实车串口路径、相机内参矩阵与手眼外参保存在 `configs/*.local.yaml`（已被 `.gitignore` 排除），**切勿**将现场参数、串口序列号或个人路径写入公共模板 `configs/standard3.yaml` 或提交至 Git。
2. **源码清单校验**：修改受控文件后，必须同步更新 `docs/source-manifest.json`（按文件名字典序排列 SHA-256），并运行以下命令确认无意外篡改：
   ```bash
   python3 tools/check_tuned_sources.py
   ```
3. **高帧率无损运行时配置项（`configs/*.yaml`）**：
   - `async_infer`（布尔值，默认 `true`）：启用双独立输入缓冲 + 双 `ov::InferRequest` 严格 FIFO 乒乓异步推理流水线，使第 $k$ 帧 OpenVINO 推理与第 $k-1$ 帧后处理 / 传统灯条精修 / `Solver` PnP / `Tracker` EKF 并行重叠，且严格在取出第 $k-1$ 帧时绑定对应时间戳云台姿态 `gimbal.q(t_{k-1})`（设为 `false` 则退回单帧同步 `detect()`）；
   - `reuse_infer_request`（布尔值，默认 `true`）：复用预分配缩放缓冲与 `InferRequest`，避免逐帧堆内存分配；
   - `enable_recorder`（布尔值，`standard_mpc` 默认 `false`）：控制 `standard_mpc` 是否启动 30fps MJPG `Recorder` 后台写盘线程；正式上场默认关闭以释放 CPU 算力，需录制赛场 `AVI+TXT` 离线复盘素材时设为 `true`。
4. **上车调试与算法原理**：日常上车按 `auto_calibrate.sh <cfg> 11x8 <square_mm>`（装车一键标定内参 + 手眼外参）→ `self_check.sh --live` → `main_logic_test --no-gimbal` → `tracking_test`（禁发射纯跟踪）→ `standard_mpc` 顺序逐级推进，算法细节与源码接口详见 [核心主逻辑与算法详解](MAIN_LOGIC.md)。
