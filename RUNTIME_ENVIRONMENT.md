# 同环境免编译可执行发行版运行说明（Ubuntu 24.04 x86_64）

> **重要环境限制声明**：本可执行发行版（`final-prebuilt-ubuntu24.04-x86_64`）**仅限在与构建宿主机相同系统环境（Ubuntu 24.04.5 LTS x86_64, GLIBC 2.39, `_GLIBCXX_USE_CXX11_ABI=1`）下直接运行**。若您的目标主机为其他 Linux 发行版、不同 Ubuntu 主版本或 `aarch64` 架构，请使用 [`final` 源码分支](README.md) 从源码自行编译。

## 1. 构建宿主机精确环境基线

| 维度 | 精确版本基线 |
|---|---|
| 源码基准提交 | `5f9435d` (`5f9435df6ceb2a713ee5175c495c646d0d56f734`) |
| 操作系统与架构 | `Ubuntu 24.04.5 LTS` / `x86_64` |
| Linux 内核 | `6.8.0-149-generic` |
| C 运行库（glibc） | `ldd (Ubuntu GLIBC 2.39-0ubuntu8.12) 2.39` |
| C++ 编译器与 ABI | `g++ (Ubuntu 13.3.0-6ubuntu2~24.04.1) 13.3.0` (`C++17`, `_GLIBCXX_USE_CXX11_ABI=1`) |
| 构建工具 | `cmake version 3.28.3` |
| 内置 OpenVINO C++ Runtime | `2024.6.0-17404-4c0f47d2335-releases/2024/6` + oneTBB (`bundled_runtime/openvino/runtime/`) |
| 内置海康机器人 MVS Runtime | `4.8.1.2` (`bundled_runtime/mvs/lib/`) |
| 内置迈德威视 SDK | `io/mindvision/lib/amd64/libMVSDK.so` |

### 目标机系统共享库基线（Ubuntu 24.04 apt 原生包）

本包已内置 OpenVINO、TBB、海康 MVS 与迈德威视运行库，但 28 个预编译可执行程序仍动态链接 Ubuntu 24.04 标准系统库：

| 运行库组件 | 宿主机包版本 |
|---|---|
| OpenCV | `libopencv-dev` / `406t64` (`4.6.0+dfsg-13.1ubuntu1`) |
| Ceres Solver | `libceres4t64` (`2.2.0+dfsg-4.1ubuntu2`) |
| yaml-cpp | `libyaml-cpp0.8` (`0.8.0+dfsg-6build1`) |
| fmt | `libfmt9` (`9.1.0+ds1-2`) |
| libusb-1.0 | `libusb-1.0-0` (`2:1.0.27-1`) |

## 2. 全新同系统（Ubuntu 24.04 x86_64）免编译开箱运行步骤

```bash
# 1) 若目标机为裸装 Ubuntu 24.04，先补齐系统基础运行库（无需安装编译器、OpenVINO 或海康 MVS）
sudo apt-get update && sudo apt-get install -y \
  python3 libopencv-dev libceres4t64 libyaml-cpp0.8 libfmt9 libusb-1.0-0 xvfb xauth usbutils

# 2) 执行免编译自举校验与本地配置文件初始化（首次部署可附加 --setup-udev 配置相机 USB 权限）
./scripts/bootstrap.sh --use-prebuilt [--setup-udev]

# 3) 运行全链路自检与实车工具（统一通过 sp_run.sh 自动绑定包内 bundled_runtime/）
./scripts/self_check.sh
./scripts/sp_run.sh gimbal_serial_test configs/standard3.local.yaml
./scripts/sp_run.sh main_logic_test configs/standard3.local.yaml --no-gimbal --enemy-color=auto
./scripts/sp_run.sh tracking_test configs/standard3.local.yaml --enemy-color=auto
./scripts/sp_run.sh standard_mpc configs/standard3.local.yaml
```
