#!/usr/bin/env bash
# ==============================================================================
# bootstrap_target.sh — 目标实机端一键环境检查、编译、自检与本地配置初始化脚本
#
# 四阶段幂等流程：
#   [1/4] 独立源码完整性校验（check_tuned_sources.py --standalone 核对受控文件 SHA-256）；
#   [2/4] 自动发现 ABI=1 兼容的 OpenVINO CMake 目录与可选 Ceres（或校验免编译可执行版）；
#   [3/4] 执行 Release 编译（或 --use-prebuilt 免编译验证）并通过 sp_run.sh 跑通动态库检查与 7 项 CTest；
#   [4/4] 首次部署时扫描当前主机工业相机与串口，生成带推理调优参数的 configs/standard3.local.yaml
#         （若目标机已存在该本地配置文件则严格保留原文件，绝不覆盖实车标定参数）。
# ==============================================================================
set -euo pipefail

SP_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$SP_ROOT"

BUILD_DIR="build"
NPROC_VAL="$(nproc 2>/dev/null || echo 4)"
JOBS=$(( NPROC_VAL < 8 ? NPROC_VAL : 8 ))
INSTALL_APT=0
SETUP_UDEV=0
USE_PREBUILT=0
SKIP_TESTS=0
NO_LOCAL_CONFIG=0

print_usage() {
  cat <<'EOF'
Usage: ./scripts/bootstrap_target.sh [options]

Target-host bootstrapper for standalone cod_vision (sp_vision) deployment:
  1) Verifies standalone SHA-256 source integrity (check_tuned_sources.py --standalone)
  2) Discovers ABI-compatible OpenVINO & optional Ceres (or validates prebuilt binaries)
  3) Builds Release executables & runs ldd + 7-item CTest suite via sp_run.sh
  4) Generates configs/standard3.local.yaml idempotently (never overwrites existing local config)

Options:
  -h, --help              Show this help message and exit
  --build-dir=<dir>       Build directory relative to project root or absolute (default: build)
  --jobs=<N>              Parallel build jobs (default: min(nproc, 8))
  --install-apt           Install Ubuntu C++/OpenCV/Eigen/Ceres/USB dependencies via apt
  --setup-udev            Install Hikrobot/MindVision USB udev rules & check dialout/plugdev groups
  --use-prebuilt          Skip compilation; verify & smoke-test prebuilt/ubuntu24.04-x86_64 binaries
  --skip-tests            Skip CTest / smoke-test execution
  --no-local-config       Do not generate configs/standard3.local.yaml when absent
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    -h|--help)
      print_usage
      exit 0
      ;;
    --build-dir=*)
      BUILD_DIR="${1#*=}"
      shift
      ;;
    --build-dir)
      BUILD_DIR="${2:?Missing value for --build-dir}"
      shift 2
      ;;
    --jobs=*)
      JOBS="${1#*=}"
      shift
      ;;
    --jobs)
      JOBS="${2:?Missing value for --jobs}"
      shift 2
      ;;
    --install-apt)
      INSTALL_APT=1
      shift
      ;;
    --setup-udev)
      SETUP_UDEV=1
      shift
      ;;
    --use-prebuilt)
      USE_PREBUILT=1
      shift
      ;;
    --skip-tests)
      SKIP_TESTS=1
      shift
      ;;
    --no-local-config)
      NO_LOCAL_CONFIG=1
      shift
      ;;
    *)
      echo "[bootstrap][ERROR] Unknown option: $1" >&2
      print_usage >&2
      exit 1
      ;;
  esac
done

echo "==> [1/4] Verifying project standalone file integrity..."
python3 "${SP_ROOT}/tools/check_tuned_sources.py" --standalone

if [[ "$INSTALL_APT" -eq 1 ]]; then
  echo "==> [apt] Installing Ubuntu system dependencies..."
  SUDO=""
  if [[ "${EUID:-$(id -u)}" -ne 0 ]]; then
    SUDO="sudo"
  fi
  $SUDO apt-get update
  $SUDO apt-get install -y \
    build-essential cmake pkg-config python3 \
    libopencv-dev libeigen3-dev libfmt-dev libspdlog-dev \
    libyaml-cpp-dev nlohmann-json3-dev libusb-1.0-0-dev \
    libceres-dev xvfb xauth usbutils
fi

if [[ "$SETUP_UDEV" -eq 1 ]]; then
  echo "==> [udev] Configuring USB camera permissions (/etc/udev/rules.d/80-sp-vision-devices.rules)..."
  SUDO=""
  if [[ "${EUID:-$(id -u)}" -ne 0 ]]; then
    SUDO="sudo"
  fi
  $SUDO tee /etc/udev/rules.d/80-sp-vision-devices.rules >/dev/null <<'RULES'
SUBSYSTEM=="usb", ATTR{idVendor}=="2bdf", MODE="0666", GROUP="plugdev"
SUBSYSTEM=="usb", ATTR{idVendor}=="f622", MODE="0666", GROUP="plugdev"
RULES
  $SUDO udevadm control --reload-rules
  $SUDO udevadm trigger
  CUR_USER="${SUDO_USER:-$(id -un)}"
  USER_GROUPS="$(id -nG "$CUR_USER" 2>/dev/null || true)"
  for grp in dialout plugdev; do
    if [[ " ${USER_GROUPS} " != *" ${grp} "* ]]; then
      echo "[bootstrap][WARN] User '${CUR_USER}' is not in group '${grp}'."
      echo "                  Run: sudo usermod -aG dialout,plugdev ${CUR_USER}  (then re-login)"
    fi
  done
fi

discover_openvino_cmake() {
  local candidates=()
  if [[ -n "${OpenVINO_DIR:-}" ]]; then
    candidates+=("${OpenVINO_DIR}")
  fi
  candidates+=("${SP_ROOT}/bundled_runtime/openvino/runtime/cmake")
  candidates+=("/opt/intel/openvino_2024.6.0/runtime/cmake")
  for d in /opt/intel/openvino*/runtime/cmake; do
    [[ -d "$d" ]] && candidates+=("$d")
  done
  candidates+=(
    "/usr/lib/x86_64-linux-gnu/cmake/openvino2024.6.0"
    "/usr/lib/x86_64-linux-gnu/cmake/openvino"
    "/usr/local/runtime/cmake"
  )

  for cand in "${candidates[@]}"; do
    if [[ -f "${cand}/OpenVINOConfig.cmake" ]]; then
      if grep -Eq '^[[:space:]]*set\(OpenVINO_GLIBCXX_USE_CXX11_ABI[[:space:]]+"?0"?\)' "${cand}/OpenVINOConfig.cmake" 2>/dev/null; then
        echo "[bootstrap][WARN] Skipping ABI=0 OpenVINO at ${cand}" >&2
        continue
      fi
      (cd "$cand" && pwd)
      return 0
    fi
  done
  return 1
}

discover_ceres() {
  local ceres_paths=(
    /usr/local/lib/cmake/Ceres/CeresConfig.cmake
    /usr/lib/x86_64-linux-gnu/cmake/Ceres/CeresConfig.cmake
    /usr/lib/aarch64-linux-gnu/cmake/Ceres/CeresConfig.cmake
    /usr/lib/cmake/Ceres/CeresConfig.cmake
    /usr/share/cmake/Ceres/CeresConfig.cmake
  )
  for p in "${ceres_paths[@]}"; do
    if [[ -f "$p" ]]; then
      return 0
    fi
  done
  return 1
}

if [[ "$USE_PREBUILT" -eq 1 ]]; then
  PREBUILT_DIR="${SP_ROOT}/prebuilt/ubuntu24.04-x86_64"
  echo "==> [2/4] Validating offline prebuilt binaries (${PREBUILT_DIR})..."
  if [[ ! -d "$PREBUILT_DIR" ]]; then
    echo "[bootstrap][ERROR] Prebuilt directory missing: ${PREBUILT_DIR}" >&2
    echo "                   Use the ubuntu24.04-x86_64-offline bundle or omit --use-prebuilt to compile." >&2
    exit 1
  fi
  SP_BIN_DIR="$PREBUILT_DIR" SP_PREFER_BUNDLED_RUNTIME=1 "${SP_ROOT}/scripts/sp_run.sh" --check

  if [[ "$SKIP_TESTS" -eq 0 ]]; then
    echo "==> [3/4] Running offline prebuilt smoke tests..."
    SMOKE_PNG="/tmp/sp_prebuilt_smoke_$$.png"
    trap 'rm -f "$SMOKE_PNG"' EXIT
    SP_BIN_DIR="$PREBUILT_DIR" SP_PREFER_BUNDLED_RUNTIME=1 "${SP_ROOT}/scripts/sp_run.sh" camera_geometry_test
    SP_BIN_DIR="$PREBUILT_DIR" SP_PREFER_BUNDLED_RUNTIME=1 "${SP_ROOT}/scripts/sp_run.sh" gimbal_protocol_test
    SP_BIN_DIR="$PREBUILT_DIR" SP_PREFER_BUNDLED_RUNTIME=1 "${SP_ROOT}/scripts/sp_run.sh" gimbal_serial_test --self-test
    SP_BIN_DIR="$PREBUILT_DIR" SP_PREFER_BUNDLED_RUNTIME=1 "${SP_ROOT}/scripts/sp_run.sh" tracking_test --self-test
    SP_BIN_DIR="$PREBUILT_DIR" SP_PREFER_BUNDLED_RUNTIME=1 "${SP_ROOT}/scripts/sp_run.sh" \
      python3 "${SP_ROOT}/tests/gimbal_latency_test.py" "${PREBUILT_DIR}/gimbal_test"
    SP_BIN_DIR="$PREBUILT_DIR" SP_PREFER_BUNDLED_RUNTIME=1 "${SP_ROOT}/scripts/sp_run.sh" \
      main_logic_test configs/demo.yaml \
      --video=assets/demo/demo.avi --imu-txt=assets/demo/demo.txt \
      --no-gimbal --headless --duration=2 --save-snapshot="$SMOKE_PNG"
    rm -f "$SMOKE_PNG"
    trap - EXIT
    echo "[bootstrap][PASS] All 6 prebuilt offline verification checks passed."
  else
    echo "==> [3/4] Skipping prebuilt smoke tests (--skip-tests)."
  fi
else
  echo "==> [2/4] Discovering C++ SDKs (OpenVINO & optional Ceres)..."
  OV_CMAKE_DIR="$(discover_openvino_cmake || true)"
  if [[ -z "$OV_CMAKE_DIR" ]]; then
    echo "[bootstrap][ERROR] Could not locate ABI-compatible OpenVINOConfig.cmake." >&2
    echo "  Install OpenVINO 2024.6 C++ runtime to /opt/intel/openvino_2024.6.0," >&2
    echo "  set OpenVINO_DIR=/path/to/runtime/cmake, or use the offline bundle with bundled_runtime." >&2
    exit 1
  fi
  echo "[bootstrap][INFO] Found OpenVINO_DIR=${OV_CMAKE_DIR}"

  BUFF_OPT="OFF"
  if discover_ceres; then
    BUFF_OPT="ON"
    echo "[bootstrap][INFO] Found Ceres Solver -> SP_BUILD_BUFF=ON"
  else
    echo "[bootstrap][WARN] Ceres Solver not found -> SP_BUILD_BUFF=OFF (auto-aim & hardware tools still enabled)"
  fi

  if [[ "$BUILD_DIR" = /* ]]; then
    ABS_BUILD_DIR="$BUILD_DIR"
  else
    ABS_BUILD_DIR="${SP_ROOT}/${BUILD_DIR}"
  fi

  echo "==> [3/4] Building Release targets in ${ABS_BUILD_DIR} (-j${JOBS})..."
  cmake -S "$SP_ROOT" -B "$ABS_BUILD_DIR" \
    -DCMAKE_BUILD_TYPE=Release \
    -DSP_BUILD_HARDWARE=ON \
    -DSP_BUILD_BUFF="$BUFF_OPT" \
    -DOpenVINO_DIR="$OV_CMAKE_DIR"
  cmake --build "$ABS_BUILD_DIR" -j"$JOBS"

  SP_BIN_DIR="$ABS_BUILD_DIR" "${SP_ROOT}/scripts/sp_run.sh" --check
  if [[ "$SKIP_TESTS" -eq 0 ]]; then
    SP_BIN_DIR="$ABS_BUILD_DIR" "${SP_ROOT}/scripts/sp_run.sh" \
      ctest --test-dir "$ABS_BUILD_DIR" --output-on-failure
  else
    echo "[bootstrap][INFO] Skipping CTest suite (--skip-tests)."
  fi
fi

echo "==> [4/4] Checking local hardware configuration (configs/standard3.local.yaml)..."
LOCAL_CFG="${SP_ROOT}/configs/standard3.local.yaml"
if [[ "$NO_LOCAL_CONFIG" -eq 1 ]]; then
  echo "[SKIP] --no-local-config specified; skipping local YAML generation."
elif [[ -f "$LOCAL_CFG" ]]; then
  echo "[KEEP] Preserving existing configs/standard3.local.yaml (never overwritten)."
else
  python3 - "$SP_ROOT" <<'PY'
from pathlib import Path
import re
import sys

sp_root = Path(sys.argv[1])
template = (sp_root / "configs/standard3.yaml").read_text(encoding="utf-8")

# Detect candidate serial port on target host
serial_port = "/dev/serial/by-id/REPLACE_WITH_ACTUAL_CONTROLLER"
by_id = Path("/dev/serial/by-id")
if by_id.is_dir():
    entries = sorted(by_id.iterdir(), key=lambda p: p.name)
    preferred = [p for p in entries if re.search(r"STM32|Virtual_ComPort|ACM|USB", p.name, re.I)]
    chosen = preferred[0] if preferred else (entries[0] if entries else None)
    if chosen is not None:
        serial_port = str(chosen)
else:
    for fallback in ("/dev/ttyACM0", "/dev/ttyUSB0"):
        if Path(fallback).exists():
            serial_port = fallback
            break

# Switch device to CPU for out-of-the-box compatibility and inject tuned inference flags
updated = re.sub(
    r"^device:\s*\S+.*$",
    "device: CPU\nreuse_infer_request: true\ninference_num_threads: 4\nyolo_debug: false",
    template,
    count=1,
    flags=re.M,
)
updated = re.sub(
    r"^(\s*port:\s*)/dev/serial/by-id/REPLACE_WITH_ACTUAL_CONTROLLER\b",
    rf"\g<1>{serial_port}",
    updated,
    count=1,
    flags=re.M,
)

target_cfg = sp_root / "configs/standard3.local.yaml"
target_cfg.write_text(updated, encoding="utf-8")
print(f"[INIT] Generated {target_cfg} (device=CPU, reuse_infer_request=true, threads=4, port={serial_port})")
PY
fi

if command -v lsusb >/dev/null 2>&1; then
  USB_SUMMARY="$(lsusb 2>/dev/null || true)"
  if echo "$USB_SUMMARY" | grep -qi "2bdf:"; then
    echo "[HW] Detected Hikrobot USB3 Vision camera (2bdf:*)."
  fi
  if echo "$USB_SUMMARY" | grep -qi "f622:"; then
    echo "[HW] Detected MindVision industrial camera (f622:*)."
  fi
fi

cat <<'DONE'

========================================================================
sp_vision bootstrap complete! Quick-start commands:
  ./scripts/self_check.sh                                        # 软件双自检（云台协议 + 同济主逻辑）
  ./scripts/self_check.sh --live configs/standard3.local.yaml    # 实机串口 + 相机在线双自检
  ./scripts/sp_run.sh tracking_test configs/standard3.local.yaml # 双自检通过后纯跟踪测试（死锁禁发射）
  ./scripts/sp_run.sh standard_mpc configs/standard3.local.yaml  # 正式主程序
========================================================================
DONE
