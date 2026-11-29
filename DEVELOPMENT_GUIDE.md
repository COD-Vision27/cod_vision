# 开发、编译与实机工具运行指南

本仓库根目录即为独立的 `sp_vision` 实机工程目录，所有构建与运行命令均在仓库根目录执行。

## 1. 环境准备与编译自检

在 Ubuntu 24.04 x86_64 主机上推荐直接使用一键自举脚本（自动探测 OpenVINO C++ Runtime 与可选 Ceres，完成 Release 编译、动态库校验与 6 项 CTest 自动化回归）：

```bash
# 首次裸机可加 --install-apt --setup-udev 安装系统依赖与 USB 相机权限规则
./scripts/bootstrap.sh
```

若需手动调用 CMake（例如仅开发装甲自瞄时跳过打符 Ceres 依赖 `-DSP_BUILD_BUFF=OFF`，或仅编译离线标定/回放工具 `-DSP_BUILD_HARDWARE=OFF`）：

```bash
cmake -S . -B build \
  -DCMAKE_BUILD_TYPE=Release \
  -DSP_BUILD_HARDWARE=ON \
  -DSP_BUILD_BUFF=ON \
  -DOpenVINO_DIR=/opt/intel/openvino_2024.6.0/runtime/cmake
cmake --build build -j"$(nproc)"
ctest --test-dir build --output-on-failure
```

## 2. 实机自检、跟踪与调试工具清单

统一通过 `./scripts/sp_run.sh <程序名>` 启动，自动配齐工作目录、海康 `/opt/MVS`（`MVCAM_COMMON_RUNENV`）及 OpenVINO `LD_LIBRARY_PATH`：

| 调试阶段 | 推荐命令 | 说明 |
|---|---|---|
| 一键软件双自检 | `./scripts/self_check.sh` | 离线验证 44B 云台协议栈、同济主逻辑链路与纯跟踪禁火门禁 |
| 一键实机在线双自检 | `./scripts/self_check.sh --live configs/standard3.local.yaml` | 只读检查真实云台串口姿态流与真实工业相机取流推理 |
| 云台串口通信监控 | `./scripts/sp_run.sh gimbal_serial_test configs/standard3.local.yaml` | 默认只读打印姿态（deg/rad）、帧率、错尾计数与 44B 原始帧 hex |
| 主逻辑无云台联调 | `./scripts/sp_run.sh main_logic_test configs/standard3.local.yaml --no-gimbal --enemy-color=auto` | 弹窗标记装甲板、绿框 EKF 重投影、红十字瞄准点与 44B 待发帧 HUD |
| **纯跟踪能力测试（不发射）** | `./scripts/sp_run.sh tracking_test configs/standard3.local.yaml --enemy-color=auto` | 强制双自检通过后启动 100 Hz 云台跟随，代码级死锁 `fire=0` |
| 相机曝光与检测帧率 | `./scripts/sp_run.sh camera_detect_test --config-path=configs/standard3.local.yaml --display` | 单独调整曝光/增益并观察 YOLO 检测延迟 |
| 标定采集与解算 | `./scripts/sp_run.sh capture` / `calibrate_camera` / `calibrate_handeye` | 详见 [标定指南](CALIBRATION_GUIDE.md) |
| 离线录像回放 | `./scripts/sp_run.sh auto_aim_test --config-path=configs/demo.yaml assets/demo/demo` | 使用录像同钟时间戳驱动 `Planner::plan_at` |
| 正式比赛主程序 | `./scripts/sp_run.sh standard_mpc configs/standard3.local.yaml` | 完整自瞄/打符控制与开火入口 |

## 3. 远程一键同步更新（可选）

除了在目标小主机直接 `git clone -b final` / `git pull` 外，在无外网有线直连场景下，也可从开发机通过 SSH 流式推送至车载小主机并自动保留车上已有的 `configs/*.local.yaml`：

```bash
./scripts/deploy_remote.sh <user@robot_ip> '~/cod_vision'
```

## 4. 源码完整性检查

修改核心源码后可运行清单校验工具核对受控文件 SHA-256：

```bash
python3 tools/check_tuned_sources.py
```
