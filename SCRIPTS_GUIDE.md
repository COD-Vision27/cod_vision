# 项目脚本与工具使用手册（SCRIPTS_GUIDE）

[项目首页](README.md) · [核心主逻辑与算法详解](PROJECT_INTRODUCTION.md) · [44 字节串口通信手册](SERIAL_IMU_GUIDE.md) · [配置文件说明](configs/README.md)

本手册覆盖 `cod_vision`（`sp_vision`）全部 7 个运维脚本、Python 工程工具、CMake 编译选项、29 个可执行目标与 9 项 CTest 回归矩阵，以及源码与免编译双形态发行包的使用与排障方法。所有命令均默认在仓库根目录执行。

---

## 一、脚本全生命周期工作流与总表

```mermaid
flowchart LR
    S1["1. 环境自举<br/>scripts/bootstrap.sh<br/>(-> bootstrap_target.sh)"] --> S2["2. 自主标定<br/>scripts/auto_calibrate.sh<br/>(内参 + 手眼外参)"]
    S2 --> S3["3. 双项自检门禁<br/>scripts/self_check.sh<br/>(软件离线 / --live 实机)"]
    S3 --> S4["4. 统一运行调试与比赛<br/>scripts/sp_run.sh<br/>(tracking_test / standard_mpc)"]
    S4 --> S5["5. 双形态发行打包<br/>scripts/package_release.sh<br/>(-> tools/package_release.py)"]
    S5 --> S6["6. 跨机 SSH 流式部署<br/>scripts/deploy_remote.sh<br/>(保护 *.local.yaml + 远程验收)"]
```

| 脚本 | 核心职责 | 运行前提 | 典型入口 |
|---|---|---|---|
| [scripts/bootstrap.sh](scripts/bootstrap.sh) | 克隆或解包后的一键自举总入口（原封转发至 `bootstrap_target.sh`） | Ubuntu / Debian 或含 `prebuilt/` 的同环境包 | `./scripts/bootstrap.sh --setup-udev` |
| [scripts/bootstrap_target.sh](scripts/bootstrap_target.sh) | 四阶段幂等初始化：SHA-256 校验 → 依赖探测 → 编译/免编译验收 → 本地配置生成 | 同上（可选 `--install-apt`） | `./scripts/bootstrap_target.sh --use-prebuilt` |
| [scripts/sp_run.sh](scripts/sp_run.sh) | 统一运行环境包装器（切根目录、严格前置 MVS/OpenVINO 动态库、`--check`/`--list`） | 已编译 `build/` 或自带 `prebuilt/` | `./scripts/sp_run.sh standard_mpc` |
| [scripts/auto_calibrate.sh](scripts/auto_calibrate.sh) | 棋盘格两阶段（内参 + 手眼外参）零按键自主标定并保留注释写回 YAML | 相机（及手眼模式下电控串口）已连接 | `./scripts/auto_calibrate.sh configs/standard3.local.yaml 11x8 25` |
| [scripts/self_check.sh](scripts/self_check.sh) | 软件全链路自检与实机只读零发送在线门禁（3 项离线 + 2 项在线） | 软件自检零硬件依赖；`--live` 需串口与相机 | `./scripts/self_check.sh --live` |
| [scripts/package_release.sh](scripts/package_release.sh) | 调用 [tools/package_release.py](tools/package_release.py) 产出源码/免编译双版发行包或导出分支树 | 清单校验通过；`prebuilt` 需 OpenVINO/MVS/Ceres | `./scripts/package_release.sh --mode=all` |
| [scripts/deploy_remote.sh](scripts/deploy_remote.sh) | 通过 SSH 将清洁包流式推送至远程目标机、保护本地配置并执行远程自举 | 本机具备 `ssh` 连通目标主机 | `./scripts/deploy_remote.sh user@host '~/cod_vision' --use-prebuilt` |

---

## 二、`scripts/` 全部 7 个脚本逐一详解

### 2.1 `scripts/bootstrap.sh` — 一键自举总入口

- **源码位置**：[scripts/bootstrap.sh](scripts/bootstrap.sh)
- **功能与内部机制**：定位脚本所在目录后直接 `exec "${SCRIPT_DIR}/bootstrap_target.sh" "$@"`，将全部命令行参数、环境变量与退出码原封透传给 `bootstrap_target.sh`。
- **常用示例**：
  ```bash
  ./scripts/bootstrap.sh --install-apt --setup-udev   # 全新机器安装依赖、配置相机权限并源码编译
  ./scripts/bootstrap.sh --use-prebuilt --setup-udev  # 同环境免编译发行包开箱启用
  ```

---

### 2.2 `scripts/bootstrap_target.sh` — 四阶段幂等目标机安装与自检脚本

- **源码位置**：[scripts/bootstrap_target.sh](scripts/bootstrap_target.sh)
- **四阶段内部机制**：
  1. **`[1/4]` 源码完整性校验**：运行 `python3 tools/check_tuned_sources.py --standalone`，核对 [docs/source-manifest.json](docs/source-manifest.json) 中所有受控文件 SHA-256。
  2. **系统依赖与 USB 权限（可选）**：
     - `--install-apt`：安装编译工具链、OpenCV、Eigen3、fmt、spdlog、yaml-cpp、nlohmann-json、libusb、Ceres、`xvfb`、`xauth`、`usbutils`；
     - `--setup-udev`：写入 `/etc/udev/rules.d/80-sp-vision-devices.rules`（放行海康 `idVendor=="2bdf"` 与迈德威视 `idVendor=="f622"`，权限 `0666`，组 `plugdev`），重载 `udevadm`，并检查当前用户是否已加入 `dialout` 与 `plugdev` 组。
  3. **`[2/4] & [3/4]` 编译验证或免编译冒烟**：
     - **源码编译模式（默认）**：按 `$OpenVINO_DIR` → `bundled_runtime/openvino/runtime/cmake` → `/opt/intel/openvino_2024.6.0/runtime/cmake` → `/opt/intel/openvino*/runtime/cmake` 等顺序探测 `OpenVINOConfig.cmake` 并**显式跳过 `_GLIBCXX_USE_CXX11_ABI=0` 版本**；自动探测 `CeresConfig.cmake` 决定 `-DSP_BUILD_BUFF=ON/OFF`；以 `Release` 编译全仓目标后调用 `sp_run.sh --check` 与 `ctest --test-dir <build_dir> --output-on-failure`（完整构建下覆盖全部 9 项 CTest）。
     - **免编译模式（`--use-prebuilt`）**：跳过 CMake/GCC，校验 `prebuilt/ubuntu24.04-x86_64/` 存在后设置 `SP_PREFER_BUNDLED_RUNTIME=1` 运行 `sp_run.sh --check`，并顺序运行 6 项离线冒烟检查（`camera_geometry_test`、`gimbal_protocol_test`、`gimbal_serial_test --self-test`、`tracking_test --self-test`、`tests/gimbal_latency_test.py`、`main_logic_test` `demo` 离线截屏）。
  4. **`[4/4]` 幂等本地配置生成**：若 `configs/standard3.local.yaml` **已存在则严格保留不覆盖（输出 `[KEEP]`）**；不存在且未传 `--no-local-config` 时，基于 [configs/standard3.yaml](configs/standard3.yaml) 注入 `device: CPU`、`reuse_infer_request: true`、`inference_num_threads: 4`、`yolo_debug: false`，自动扫描 `/dev/serial/by-id/*`（优先匹配 `STM32`/`Virtual_ComPort`/`ACM`/`USB`，次选 `/dev/ttyACM0`/`/dev/ttyUSB0`）填入 `serial_imu.port`，并通过 `lsusb` 检测是否接入海康（`2bdf:*`）或迈德威视（`f622:*`）相机。
- **完整命令行参数表**：

  | 参数 | 默认值 | 说明 |
  |---|---|---|
  | `-h`, `--help` | - | 显示帮助并退出 |
  | `--build-dir=<dir>` | `build` | 指定 CMake 构建目录（支持相对路径或绝对路径） |
  | `--jobs=<N>` | `min(nproc, 8)` | 并行编译线程数 |
  | `--install-apt` | 关 | 通过 `apt-get` 安装 Ubuntu 系统编译与运行依赖 |
  | `--setup-udev` | 关 | 安装工业相机 USB udev 规则并检查 `dialout` / `plugdev` 用户组 |
  | `--use-prebuilt` | 关 | 跳过编译，使用 `prebuilt/ubuntu24.04-x86_64/` 与 `bundled_runtime/` 验证 |
  | `--skip-tests` | 关 | 跳过 CTest 或免编译冒烟测试 |
  | `--no-local-config` | 关 | 跳过自动生成 `configs/standard3.local.yaml` |

- **环境变量与退出码**：支持通过 `OpenVINO_DIR` 手动优先指定 OpenVINO CMake 路径；退出码 `0` 表示成功，`1` 表示参数非法、完整性校验失败、缺少 `ABI=1` OpenVINO、编译或测试失败。
- **排障提示**：若因无 Ceres 自动降级为 `SP_BUILD_BUFF=OFF`，自瞄主调试与硬件测试仍正常编出，但打符程序与 `standard_mpc` 不会编出（需补装 `libceres-dev`）。

---

### 2.3 `scripts/sp_run.sh` — 统一运行环境包装启动器

- **源码位置**：[scripts/sp_run.sh](scripts/sp_run.sh)
- **功能定位**：所有实机与离线测试程序的统一启动入口。解决工作目录不在仓库根导致 `assets/...` 加载失败，以及在非交互 SSH、`systemd` 服务下因缺少 `MVCAM_COMMON_RUNENV` 导致海康 `MV_CC_EnumDevices` 返回 `0x80000006` 找不到相机的问题。
- **内部动态库优先级与机制**：
  1. **切换工作目录**：`cd "$SP_ROOT"` 确保所有 YAML 内相对路径生效。
  2. **解析可执行目录 `BIN_DIR`**：按 `$SP_BIN_DIR` → `./build`（存在 `*test*` 可执行文件时）→ `./prebuilt/ubuntu24.04-x86_64` 顺序解析；命中 `prebuilt/` 时自动置 `SP_PREFER_BUNDLED_RUNTIME=1`。
  3. **海康 MVS `/opt/MVS/lib/64` 严格前置机制**：
     - 优先寻找 `$MVS_LIB_ROOT/64` →（预编译/显式指定时）`bundled_runtime/mvs/lib/64` → 系统 `/opt/MVS/lib/64` → 回退 `bundled_runtime/mvs/lib/64`；
     - 一旦命中上述现代 MVS 运行时，脚本**显式从 `LD_LIBRARY_PATH` 中剥离旧版 `io/hikrobot/lib/amd64`**，导出 `MVCAM_SDK_PATH`、`MVCAM_COMMON_RUNENV` 与可选 `MVCAM_GENICAM_CLPROTOCOL`，并将 `${RESOLVED_MVS_LIB}/64` 前置插入 `LD_LIBRARY_PATH` 首位，彻底防止旧版 `.so` 与系统 GenTL `.cti` 不匹配。若无系统/内置 MVS，则回退使用 `io/hikrobot/lib/amd64`；同时前置 `io/mindvision/lib/amd64`。
  4. **OpenVINO + oneTBB 运行时**：按 `$OpenVINO_DIR` →（预编译时）`bundled_runtime/openvino/runtime` → `/opt/intel/openvino_2024.6.0/runtime` → `/opt/intel/openvino*/runtime` → `bundled_runtime/openvino/runtime` 顺序解析，并将 `3rdparty/tbb/lib` 与 `lib/intel64` 前置加入 `LD_LIBRARY_PATH`。
  5. **`standard_mpc` 默认配置补全**：无参数运行 `./scripts/sp_run.sh standard_mpc` 时自动传入 `configs/standard3.local.yaml`（存在时）或回退 `configs/standard3.yaml`。
- **完整参数与子命令表**：

  | 参数 / 子命令 | 说明 |
  |---|---|
  | `-h`, `--help` | 显示使用说明并退出 |
  | `--list` | 输出 12 项实车自检、标定、调试与主程序工具中文速查表 |
  | `--env` | 打印解析后的 `SP_ROOT`、`BIN_DIR`、`MVCAM_COMMON_RUNENV`、`OPENVINO_RUNTIME_DIR`、`LD_LIBRARY_PATH` |
  | `--check` | 遍历 `BIN_DIR` 全部 ELF 可执行文件执行 `ldd` 检查（要求 0 个 `not found`），并运行 `gimbal_serial_test --self-test` |
  | `self_check [args...]` | 透传转发至 [scripts/self_check.sh](scripts/self_check.sh) |
  | `auto_calibrate [args...]` | 透传转发至 [scripts/auto_calibrate.sh](scripts/auto_calibrate.sh) |
  | `<program_or_cmd> [args...]` | 命中 `$BIN_DIR/<program>` 则以配置好的环境 `exec` 启动；否则作为系统命令执行（如 `ctest`） |

- **环境变量**：支持覆写 `SP_BIN_DIR`、`SP_PREFER_BUNDLED_RUNTIME`、`MVS_LIB_ROOT`、`OpenVINO_DIR`、`LD_LIBRARY_PATH`。
- **实操示例**：
  ```bash
  ./scripts/sp_run.sh --env
  ./scripts/sp_run.sh --check
  ./scripts/sp_run.sh main_logic_test configs/standard3.local.yaml --no-gimbal --enemy-color=auto
  ./scripts/sp_run.sh tracking_test configs/standard3.local.yaml --enemy-color=auto
  ./scripts/sp_run.sh standard_mpc
  ```

---

### 2.4 `scripts/auto_calibrate.sh` — 棋盘格相机内参 + 手眼外参全流程自主标定

- **源码位置**：[scripts/auto_calibrate.sh](scripts/auto_calibrate.sh)（底层程序：[calibration/auto_calibrate_camera.cpp](calibration/auto_calibrate_camera.cpp)）
- **功能与内部机制**：
  - 内置与 `sp_run.sh` 完全一致的 `/opt/MVS/lib/64` 严格前置优先级（剥离 `io/hikrobot/lib/amd64` 并导出 `MVCAM_COMMON_RUNENV`）与 OpenVINO/TBB 探测逻辑，随后 `exec "${SP_ROOT}/scripts/sp_run.sh" auto_calibrate_camera "$@"`；
  - **两阶段零按键自动采集流程**：
    - **阶段 1（内参标定）**：`cv::findChessboardCornersSB`（回退 `findChessboardCorners + cornerSubPix`），经连续 `4` 帧位移 `< 1.5 px` 防模糊门限与 7 维位姿特征欧氏距离去重采集样本，以 `CALIB_FIX_K3` 解算并**先行原子写回** `camera_matrix`、`distort_coeffs` 与 `# 重投影误差: X.XXXXpx`；
    - **阶段 2（手眼外参标定）**：固定棋盘格缓慢转动云台，经相机（`< 1.2 px`）+ IMU（`< 0.15 deg`）连续 `4` 帧双重静止门限、相邻步进 `>= 3.5 deg`、双轴张角 `ΔYaw >= 8.0 deg` 且 `ΔPitch >= 5.0 deg`、偶对称棋盘格 180° 方向锁定及 `calibrateRobotWorldHandEye` / `calibrateHandEye` 交叉校验后，保留原注释原子写回 `R_camera2gimbal`、`t_camera2gimbal` 及 3 行中文诊断注释。
  - 传入 `--no-gimbal` 或 `--mode=intrinsics` 时绝不打开云台串口，仅执行阶段 1。
- **完整命令行参数表**：

  > **参数约定**：`<cols>x<rows>` 为黑白方格**内角点数**（`方格列数 - 1 x 行数 - 1`，如 12×9 方格填 `11x8`）；默认 `--mode=all` 与 `--mode=handeye` 下必须提供 `<square_mm>`（或 `--square-mm=<float>`），仅纯内参模式可省略（默认 `20.0` mm）。

  | 参数 | 默认值 | 说明 |
  |---|---|---|
  | `<config.yaml> <cols>x<rows> [square_mm]` | 必选（`--self-test` 除外） | 目标配置文件、内角点列×行及方格物理边长（mm） |
  | `--mode=<all\|intrinsics\|handeye>` | `all` | 工作流模式：两阶段全标 / 仅内参 / 仅手眼外参 |
  | `--no-gimbal` | 关 | 等价于 `--mode=intrinsics`，不打开电控串口 |
  | `--square-mm=<float>` | 纯内参默认 `20.0` | 显式指定棋盘格单格物理边长（mm） |
  | `--samples=<int>` / `--min-samples=<int>` | `18` / `8` | 阶段 1 目标采集帧数 / 允许解算最少帧数（GUI 满此数可按 `c` 提前解算） |
  | `--max-error-px=<float>` | `2.0` | 最大允许平均重投影误差（px），超限拒绝覆写 YAML |
  | `--handeye-samples=<int>` / `--min-handeye-samples=<int>` | `15` / `8` | 阶段 2 目标采集帧数 / 最少帧数 |
  | `--min-gimbal-step-deg=<float>` | `3.5` | 阶段 2 相邻采样云台最小旋转步进（deg） |
  | `--min-yaw-span-deg=<float>` / `--min-pitch-span-deg=<float>` | `8.0` / `5.0` | 阶段 2 云台 Yaw / Pitch 最小覆盖跨度门限（deg） |
  | `--max-board-pos-rms-m=<float>` | `0.05` | 阶段 2 世界系标定板位置离散度上限（m） |
  | `--prep-sec=<float>` | `2.0` | `--mode=all` 阶段 1 完成后固定标定板准备倒计时（s） |
  | `--headless` | 无显示环境变量时自动开启 | 无窗口自动采样模式（`DISPLAY` 与 `WAYLAND_DISPLAY` 均为空时自动启用） |
  | `--images-dir=<dir>` / `--handeye-images-dir=<dir>` | 无 | 离线图像目录标定（手眼阶段自动读取同名 `<stem>.txt` 的 `w x y z` 四元数） |
  | `--save-images=<dir>` | 无 | 将采中图像（及手眼四元数 `.txt`）落盘至指定目录 |
  | `--self-test` | 关 | 运行 15 视角内参 + 15 姿态手眼（`1440×1080` 合成真值）`--mode=all` 闭环自检 |
  | `-h`, `--help` | - | 打印帮助说明并退出 |

- **实操示例与退出码**：
  ```bash
  ./scripts/auto_calibrate.sh configs/standard3.local.yaml 11x8 25         # 装车一键全标定
  ./scripts/auto_calibrate.sh configs/standard3.local.yaml 11x8 --no-gimbal # 仅标内参（无需串口）
  ./scripts/auto_calibrate.sh configs/standard3.local.yaml 11x8 25 --mode=handeye
  ./scripts/auto_calibrate.sh --self-test                                   # 离线合成闭环自检
  ```
  退出码 `0` 表示标定写回成功或自检通过；非 `0` 表示参数错误、样本或张角不足、误差超限或按 `q`/`ESC` 放弃（绝不写坏原 YAML）。

---

### 2.5 `scripts/self_check.sh` — 双项软件与实机只读自检

- **源码位置**：[scripts/self_check.sh](scripts/self_check.sh)
- **内部流程**：
  - **默认软件自检（无需相机与串口）**：
    1. `[1/3]` `./scripts/sp_run.sh --check`（全部 ELF 动态库检查 + `gimbal_serial_test --self-test` 虚拟串口回环）；
    2. `[2/3]` `./scripts/sp_run.sh main_logic_test --self-test`（离线 `demo.avi`/`demo.txt` 跑通 `YOLO -> Solver -> Tracker -> TinyMPC -> 44B`）；
    3. `[3/3]` `./scripts/sp_run.sh tracking_test --self-test`（虚拟串口 + 录像双门禁及 `fire=false` 硬件死锁字节断言）。
  - **实机在线自检（追加 `--live [cfg.yaml]`）**：默认选用 `configs/standard3.local.yaml`（存在时）或回退 `configs/standard3.yaml`，追加执行：
    - `[LIVE 1/2]` `./scripts/sp_run.sh gimbal_serial_test <cfg> --check-live`（只读 `0 TX` 校验 44B 串口姿态帧率与新鲜度）；
    - `[LIVE 2/2]` `./scripts/sp_run.sh main_logic_test <cfg> --headless --duration=2.0`（实机相机取流与主逻辑干跑）。
- **参数表与示例**：

  | 参数 | 默认值 | 说明 |
  |---|---|---|
  | `-h`, `--help` | - | 显示用法 |
  | `--live` | 关 | 追加实机云台串口只读校验与相机主逻辑在线干跑 |
  | `[cfg.yaml]` | `configs/standard3.local.yaml`（存在时） | 指定目标 YAML 配置文件 |

  ```bash
  ./scripts/self_check.sh
  ./scripts/self_check.sh --live configs/standard3.local.yaml
  ```

---

### 2.6 `scripts/package_release.sh` — 双版本发行打包与工作树导出入口

- **源码位置**：[scripts/package_release.sh](scripts/package_release.sh)
- **内部机制**：切换至 `SP_ROOT` 后 `exec python3 "${SP_ROOT}/tools/package_release.py" "$@"`，完整参数与四大门禁见第 3.1 节。
- **典型示例**：
  ```bash
  ./scripts/package_release.sh --mode=all
  ./scripts/package_release.sh --mode=source
  ./scripts/package_release.sh --export-prebuilt-dir=/tmp/wt-prebuilt
  ```

---

### 2.7 `scripts/deploy_remote.sh` — SSH 远端流式推送与自动验收脚本

- **源码位置**：[scripts/deploy_remote.sh](scripts/deploy_remote.sh)
- **核心设计与保护机制**：
  - **零硬编码敏感信息**：目标 `<user@host>`、端口与密钥参数全部通过命令行传入；
  - **Shell `$HOME` 自动重映射**：若本地未加单引号将 `~/...` 展开成 `/home/<local_user>/...`，且远端用户名不同于本机用户名，脚本自动将其重映射为远端 `$HOME/...`；
  - **本地配置与录像防覆盖**：远端解压前自动备份已有 `configs/*.local.yaml` 到临时目录，覆盖解压后立即原位恢复，随后自动在远端执行 `bash "$DEST/scripts/bootstrap_target.sh"`；
  - **洁净流式传输**：存在 [tools/package_release.py](tools/package_release.py) 且未指定 `--bundle` 时，先在临时目录按严格门禁生成 `--mode=source` 或 `--mode=prebuilt` 归档再经标准输入 `ssh` 管道解压（不依赖远端 `rsync` 或外网 Git）。
- **完整命令行参数表**：

  | 参数 | 默认值 | 说明 |
  |---|---|---|
  | `<user@host>`（必选） | - | 远端目标主机 SSH 地址 |
  | `[target_dir]` | `'~/cod_vision'` | 远端部署目录（建议加单引号避免本地先展开） |
  | `-h`, `--help` | - | 显示帮助说明 |
  | `--bundle=<tar.gz>` | 自动调用 `package_release.py` 打包 | 直接推送指定的本地发布包 |
  | `--with-runtime` | 关 | 打包并推送含 OpenVINO/MVS 运行时的 `prebuilt` 包 |
  | `--use-prebuilt` | 关 | 透传 `--use-prebuilt` 给远端 `bootstrap_target.sh`（无 `--bundle` 时自动开启 `--with-runtime`） |
  | `--setup-udev` | 关 | 透传 `--setup-udev` 给远端 |
  | `--skip-tests` | 关 | 透传 `--skip-tests` 给远端 |
  | `--port=<ssh_port>` | SSH 默认 | 指定自定义 SSH 端口 |
  | `--ssh-opts="<opts>"` | 空 | 附加 `ssh` 参数（如 `"-i ~/.ssh/id_ed25519"`） |
  | `--dry-run` | 关 | 仅打印本地打包命令与远端 SSH 命令，不发起网络连接 |

- **实操示例**：
  ```bash
  ./scripts/deploy_remote.sh robot@<target_ip> '~/cod_vision' --dry-run
  ./scripts/deploy_remote.sh robot@<target_ip> '~/cod_vision' --setup-udev
  ./scripts/deploy_remote.sh robot@<target_ip> '~/cod_vision' --use-prebuilt --setup-udev
  ```

---

## 三、Python 工程工具、29 个可执行目标与 9 项 CTest 矩阵

### 3.1 `tools/package_release.py` — 可复现发行打包与隐私门禁工具

- **源码位置**：[tools/package_release.py](tools/package_release.py)
- **四大硬门禁**：
  1. **清单完整性门禁**：调用 `check_tuned_sources.verify(...)` 校验 [docs/source-manifest.json](docs/source-manifest.json) 受控文件 SHA-256；
  2. **29 目标隔离重定位校验（构建免编译版时）**：在 `/tmp` 隔离目录以 `-DCMAKE_BUILD_TYPE=Release -DSP_BUILD_HARDWARE=ON -DSP_BUILD_BUFF=ON`、`-DCMAKE_BUILD_WITH_INSTALL_RPATH=ON`、`$ORIGIN/../../...` 相对 RPATH 及 `-ffile-prefix-map` 编译，严格断言产出的 ELF 可执行文件集合与 `EXPECTED_PREBUILT_EXECUTABLES`（**29 个**）完全一致；
  3. **全文本与 ELF 字节流隐私扫描**：拦截 `/home/<user>/`（白名单仅放行上游闭源 `libMVSDK.so` 既有字串）、私钥头、`*.local.*`、真实 `/dev/serial/by-id/<actual>` 路径及 RFC1918 私有 IP（如 `192.168.*`、`10.*`、`172.16-31.*`）；
  4. **单文件体积门禁**：所有文件体积严格 `< 95 MiB`（`99,614,720` 字节），满足 GitHub 100 MiB 单文件限制。
- **确定性打包与元数据**：`BUILD_METADATA.json` 与 tar mtime 均提取自 `git show -s --format=%cI`（无 Git 仓库时回退至固定 `DEFAULT_EPOCH = 1700000000`），保证同一提交跨秒重复打包产物 SHA-256 完全一致；同时生成 `RUNTIME_ENVIRONMENT.md`、`RELEASE_MANIFEST.json` 与 `.tar.gz.sha256`。
- **CLI 参数表**：

  | 参数 | 默认值 | 说明 |
  |---|---|---|
  | `--mode` | 默认 `all`（单传 `--export-prebuilt-dir` 时为 `export-only`） | `all` / `source` / `prebuilt` |
  | `--output-dir` | `artifacts/releases` | `.tar.gz`、`.sha256` 与 `RELEASE_MANIFEST.json` 输出目录 |
  | `--export-prebuilt-dir` | 无 | 导出完整免编译分支目录树（保留目标目录 `.git` 供 worktree 推送） |
  | `--openvino-runtime` | `/opt/intel/openvino_2024.6.0/runtime` | 打入 `bundled_runtime/` 的 OpenVINO C++ Runtime 目录 |
  | `--mvs-lib` | `/opt/MVS/lib` | 打入 `bundled_runtime/` 的海康 MVS 库目录 |
  | `--jobs` | `min(cpu_count, 8)` | 隔离预编译并行数 |
  | `--private-patterns` | 无 | 额外禁止扫描出现的字符串 JSON 列表文件路径 |

### 3.2 `tools/check_tuned_sources.py` — 受控源码 SHA-256 清单校验

- **源码位置**：[tools/check_tuned_sources.py](tools/check_tuned_sources.py)，清单文件：[docs/source-manifest.json](docs/source-manifest.json)（`schema: sp_planner_source_manifest_v1`）。
- **机制与用法**：按字典序逐项比对清单内所有受控文件 SHA-256；输出标准 JSON（`status: "PASS"` / `"FAIL"`、`mode: "standalone"`、`files_checked`、`unexpected_changes`），返回码 `0` 表示通过，`1` 表示存在未登记改动或缺失文件。
  ```bash
  python3 tools/check_tuned_sources.py --standalone
  ```
  > **本地配置隔离约束**：实车调优后的 `configs/*.local.yaml` 已被 `.gitignore` 忽略，切勿写入 [docs/source-manifest.json](docs/source-manifest.json) 或提交至 Git；每当修改/增删受控源码或文档，均须同步刷新清单并保证本脚本输出 `PASS`。

### 3.3 全仓 29 个可执行目标分类清单

依据 [CMakeLists.txt](CMakeLists.txt) 与 [tools/package_release.py](tools/package_release.py) 中 `EXPECTED_PREBUILT_EXECUTABLES`，全量启用 `SP_BUILD_HARDWARE=ON` 与 `SP_BUILD_BUFF=ON` 时编出以下 **29 个** ELF 可执行目标：

- **核心实机主程序与视觉联调（4 个）**：`standard_mpc`、`tracking_test`、`main_logic_test`、`auto_aim_debug_mpc`
- **能量机关打符模块（2 个，`SP_BUILD_BUFF=ON`）**：`auto_buff_debug_mpc`、`auto_buff_test`
- **云台串口与规划测试（6 个）**：`gimbal_serial_test`、`gimbal_protocol_test`、`gimbal_test`、`dm_test`、`planner_test`、`planner_test_offline`
- **工业与 USB 相机测试（6 个）**：`camera_test`、`camera_detect_test`、`camera_thread_test`、`usbcamera_test`、`usbcamera_detect_test`、`multi_usbcamera_test`
- **自主标定、传统标定与视频工具（6 个）**：`auto_calibrate_camera`、`capture`、`calibrate_camera`、`calibrate_handeye`、`calibrate_robotworld_handeye`、`split_video`
- **离线回放与几何/开火测试（5 个）**：`auto_aim_test`、`detector_video_test`、`camera_geometry_test`、`handeye_test`、`fire_test`

### 3.4 已注册 9 项 CTest 自动化测试矩阵

依据 [CMakeLists.txt](CMakeLists.txt)，完整启用 `SP_BUILD_HARDWARE=ON`、`SP_BUILD_BUFF=ON` 与 Python3 后注册以下 **9 项** CTest：

| CTest 名称 | 执行命令 | 覆盖验证内容 |
|---|---|---|
| `multi_camera_geometry` | `camera_geometry_test` | 多相机几何投影与坐标变换一致性 |
| `release_packager` | `python3 -B -m unittest discover -s tests -p test_package_release.py` | 11 项单测：29 个预期目标校验、隐私扫描、文件大小上限、跨秒确定性时间戳及导出回滚 |
| `split_video_files` | `python3 -B tests/test_split_video.py <split_video>` | FFmpeg 合成视频裁剪逐帧核对、提前终止与 FIFO SIGINT 中断回滚保护 |
| `gimbal_protocol` | `gimbal_protocol_test` | `uart44` / `quaternion44` / `sp44` 协议编码、分包解码与非法输入校验 |
| `gimbal_serial_selftest` | `gimbal_serial_test --self-test` | Linux `openpty()` 虚拟串口双协议回环、错尾/丢字节统计与断帧诊断 |
| `main_logic_offline` | `main_logic_test configs/demo.yaml --video=assets/demo/demo.avi --imu-txt=assets/demo/demo.txt --no-gimbal --headless --duration=2 --save-snapshot=build/main_logic_smoke.png` | 离线 `demo` 全链路（YOLO→Solver→Tracker→TinyMPC→44B 编码）与最佳帧截图 |
| `tracking_test_selftest` | `tracking_test --self-test` | PTY + 录像双门禁前置、`fire=false` 代码级死锁及字节断言 |
| `auto_calibrate_selftest` | `auto_calibrate_camera --self-test` | 15 视角内参 + 15 姿态手眼（`1440×1080` 合成真值）闭环精度、180° 锁定与 YAML 无损写回自检 |
| `gimbal_latency` | `python3 tests/gimbal_latency_test.py <gimbal_test>` | 虚拟串口高帧率 RX/TX 吞吐统计与延迟回归 |

---

## 四、自行编译 CMake 选项与双形态发行包指南

### 4.1 双套发行形态与宿主机环境基线

| 发行形态 | 标识与获取方式 | 包含内容 | 适用平台限制 |
|---|---|---|---|
| **第 1 套：源码自行编译版** | 分支 `main` / Tag `v.0.2`<br>`git clone` 或 `./scripts/package_release.sh --mode=source` | 纯净 C++ 源码、OpenVINO 模型、标定/测试工具、脚本与文档（不含预编译产物） | **全平台通用**：任意 Ubuntu、Debian 或 `aarch64` 工控机自行编译 |
| **第 2 套：同环境免编译可执行版** | `./scripts/package_release.sh --mode=prebuilt`<br>或 `deploy_remote.sh ... --use-prebuilt` | 第 1 套全部内容 + `prebuilt/ubuntu24.04-x86_64/`（29 个相对 `$ORIGIN` RPATH ELF）+ `bundled_runtime/`（内置 OpenVINO/oneTBB 与 MVS 运行时）+ `RUNTIME_ENVIRONMENT.md` + `BUILD_METADATA.json` | **免装编译器/OpenVINO/MVS 开箱运行**：仅限 `Ubuntu 24.04 x86_64`（`glibc 2.39`, `_GLIBCXX_USE_CXX11_ABI=1`） |

构建免编译版的宿主环境基线：`Ubuntu 24.04.5 LTS (x86_64)`、`g++ 13.3.0`、`CMake 3.28.3`、OpenVINO C++ Runtime `2024.6.0`（`ABI=1`）、海康 MVS `4.8.1.2`、OpenCV `4.6.0`、Ceres Solver `2.2.0`、`yaml-cpp 0.8`、`fmt 9`、`libusb 1.0`。

**免编译版 3 步开箱启动**：
```bash
sudo apt-get update && sudo apt-get install -y \
  python3 libopencv-dev libceres4t64 libyaml-cpp0.8 libfmt9 libusb-1.0-0 xvfb xauth usbutils
./scripts/bootstrap.sh --use-prebuilt --setup-udev
./scripts/self_check.sh
```

### 4.2 手动从源码编译依赖与 CMake 选项

1. **安装系统依赖与 OpenVINO（务必 `ABI=1`）**：
   ```bash
   sudo apt-get update && sudo apt-get install -y \
     build-essential cmake pkg-config python3 \
     libopencv-dev libeigen3-dev libfmt-dev libspdlog-dev \
     libyaml-cpp-dev nlohmann-json3-dev libusb-1.0-0-dev \
     libceres-dev xvfb xauth usbutils
   ```
   - OpenVINO 必须使用 Intel 官方适用于 Ubuntu 24.04 的 C++ Archive SDK（安装至 `/opt/intel/openvino_2024.6.0/`）；[cmake/vision_core.cmake](cmake/vision_core.cmake) 会显式拦截 PyPI `pip install openvino` 附带的 `ABI=0` 运行时。
   - 若使用海康相机而未用预编译包，请安装官方 MVS SDK 至 `/opt/MVS` 并执行 `./scripts/bootstrap.sh --setup-udev`（或手动写入 `80-sp-vision-devices.rules` 并 `sudo usermod -aG dialout,plugdev "$USER"`）。

2. **CMake 构建选项表**：

   | CMake 变量 | 默认值 | 说明 |
   |---|---|---|
   | `CMAKE_BUILD_TYPE` | `Release` | 强烈建议 `Release`，保证 YOLO 与 TinyMPC 实时推理及控制周期达标 |
   | `SP_BUILD_HARDWARE` | `ON` | `ON` 编译含相机驱动与 44B 串口程序的全部硬件目标；`OFF` 仅编译离线/标定解算目标 |
   | `SP_BUILD_BUFF` | `ON` | `ON` 编译打符模块与 `standard_mpc`（依赖 Ceres）；无 Ceres 时可设 `OFF` |
   | `SP_BUILD_OMNIPERCEPTION` | `OFF` | `ON` 额外编译多相机全向感知静态库 `omniperception`（依赖 `SP_BUILD_HARDWARE=ON`） |
   | `OpenVINO_DIR` | 自动探测 | 指定含 `OpenVINOConfig.cmake` 的目录，通常为 `/opt/intel/openvino_2024.6.0/runtime/cmake` |

3. **手动配置、编译与验收**：
   ```bash
   cmake -S . -B build \
     -DCMAKE_BUILD_TYPE=Release \
     -DSP_BUILD_HARDWARE=ON \
     -DSP_BUILD_BUFF=ON \
     -DOpenVINO_DIR=/opt/intel/openvino_2024.6.0/runtime/cmake
   cmake --build build -j"$(nproc)"
   ./scripts/sp_run.sh --check
   ctest --test-dir build --output-on-failure
   ```

### 4.3 常见编译与运行排障速查

| 现象 | 原因定位 | 解决方法 |
|---|---|---|
| CMake 报错 `OpenVINO C++ ABI=1 SDK required` | 命中 PyPI/Conda 自带的 `ABI=0` OpenVINO | 改用官方 Ubuntu 24.04 C++ Archive SDK 并显式传 `-DOpenVINO_DIR=/opt/intel/openvino_2024.6.0/runtime/cmake` |
| 非交互 SSH/服务报错 `MV_CC_EnumDevices failed: 0x80000006` | 缺失 `MVCAM_COMMON_RUNENV` 或旧版 `io/hikrobot/lib/amd64` 干扰 | 一律通过 `./scripts/sp_run.sh <程序名>` 或 `./scripts/auto_calibrate.sh` 启动 |
| OpenVINO 报无 `GPU` 设备或模型编译失败 | 主机未安装 OpenCL/NEO GPU ICD（仅存在 `/dev/dri`） | 在 `configs/*.local.yaml` 将 `device` 改为 `CPU`，并开启 `reuse_infer_request: true`、`inference_num_threads: 4` |
| 打开 `/dev/ttyACM*` 报 `Permission denied` | 未加入 `dialout` 组或设备被其他程序占用 | `sudo usermod -aG dialout,plugdev "$USER"` 重新登录，并用 `fuser /dev/ttyACM0` 排查 |
| 运行 Python 单测报 `PYTHONPATH`/`PYTHONHOME` 冲突 | 交互 shell 中污染了外部 Python 环境变量 | 运行 `unset PYTHONHOME PYTHONPATH` 后再执行 `python3` 或 `ctest` |
