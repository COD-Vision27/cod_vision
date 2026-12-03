#!/usr/bin/env bash
# ==============================================================================
# sp_run.sh — cod_vision (sp_vision) 统一运行环境包装启动器
#
# 功能说明：
#   1. 自动切换工作目录至项目根目录，确保 YAML 内模型与标定相对路径始终生效；
#   2. 自动探测系统 (/opt/MVS/lib) 或离线包内置 (bundled_runtime/mvs/lib) 的海康 MVS 运行时，
#      导出 MVCAM_COMMON_RUNENV 与 LD_LIBRARY_PATH，解决非交互式 SSH 或自启动服务中调用
#      MV_CC_EnumDevices 返回 0x80000006 找不到相机的问题；
#   3. 自动探测系统 (/opt/intel/openvino*) 或离线包内置的 OpenVINO + TBB 动态库目录；
#   4. 自动从 $SP_BIN_DIR、./build 或免编译预编译目录 ./prebuilt/ubuntu24.04-x86_64 解析目标程序。
# ==============================================================================
set -euo pipefail

SP_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$SP_ROOT"

print_usage() {
  cat <<'EOF'
Usage:
  ./scripts/sp_run.sh --help
  ./scripts/sp_run.sh --list
  ./scripts/sp_run.sh --env
  ./scripts/sp_run.sh --check
  ./scripts/sp_run.sh self_check [--live] [config.yaml]
  ./scripts/sp_run.sh auto_calibrate <config.yaml> <cols>x<rows> [square_mm] [options]
  ./scripts/sp_run.sh <program_or_cmd> [args...]

Unified runtime wrapper for cod_vision (sp_vision):
  - Switches working directory to project root so relative asset/config paths resolve.
  - Auto-configures Hikrobot MVS (MVCAM_COMMON_RUNENV + LD_LIBRARY_PATH) and MindVision SDK.
  - Auto-discovers OpenVINO + TBB runtime libraries (system /opt/intel or bundled_runtime).
  - Resolves executables from $SP_BIN_DIR, ./build, or ./prebuilt/ubuntu24.04-x86_64.

Examples:
  ./scripts/sp_run.sh --check
  ./scripts/sp_run.sh gimbal_serial_test --self-test
  ./scripts/sp_run.sh auto_calibrate_camera configs/standard3.local.yaml 11x8 25
  ./scripts/sp_run.sh main_logic_test configs/standard3.local.yaml --no-gimbal --enemy-color=auto
  ./scripts/sp_run.sh standard_mpc
EOF
}

prepend_ld_path() {
  local dir="$1"
  if [[ -d "$dir" ]]; then
    local cleaned=""
    local item
    IFS=':' read -ra _parts <<< "${LD_LIBRARY_PATH:-}"
    for item in "${_parts[@]}"; do
      if [[ -n "$item" ]] && [[ "$item" != "$dir" ]]; then
        cleaned="${cleaned:+${cleaned}:}${item}"
      fi
    done
    LD_LIBRARY_PATH="${dir}${cleaned:+:${cleaned}}"
  fi
}

remove_ld_path() {
  local target="$1"
  local cleaned=""
  local item
  IFS=':' read -ra _parts <<< "${LD_LIBRARY_PATH:-}"
  for item in "${_parts[@]}"; do
    if [[ -n "$item" ]] && [[ "$item" != "$target" ]]; then
      cleaned="${cleaned:+${cleaned}:}${item}"
    fi
  done
  LD_LIBRARY_PATH="$cleaned"
}

# 1. Resolve executable directory first so we know if running from prebuilt offline bundle
BIN_DIR=""
USING_PREBUILT=0
if [[ -n "${SP_BIN_DIR:-}" ]]; then
  if [[ "${SP_BIN_DIR}" = /* ]]; then
    BIN_DIR="${SP_BIN_DIR}"
  else
    BIN_DIR="${SP_ROOT}/${SP_BIN_DIR}"
  fi
elif [[ -d "${SP_ROOT}/build" ]] && compgen -G "${SP_ROOT}/build/*test*" >/dev/null; then
  BIN_DIR="${SP_ROOT}/build"
elif [[ -d "${SP_ROOT}/prebuilt/ubuntu24.04-x86_64" ]]; then
  BIN_DIR="${SP_ROOT}/prebuilt/ubuntu24.04-x86_64"
  USING_PREBUILT=1
else
  BIN_DIR="${SP_ROOT}/build"
fi

PREFER_BUNDLED="${SP_PREFER_BUNDLED_RUNTIME:-0}"
if [[ "$USING_PREBUILT" -eq 1 ]]; then
  PREFER_BUNDLED=1
fi

# 2. Vendor MindVision SDK path inside repository
prepend_ld_path "${SP_ROOT}/io/mindvision/lib/amd64"

# 3. Hikrobot MVS runtime discovery:
#    Must take strict precedence over legacy io/hikrobot/lib/amd64/libMvCameraControl.so,
#    even when interactive ~/.bashrc already placed /opt/MVS/lib/64 later in LD_LIBRARY_PATH.
RESOLVED_MVS_LIB=""
if [[ -n "${MVS_LIB_ROOT:-}" ]] && [[ -d "${MVS_LIB_ROOT}/64" ]]; then
  RESOLVED_MVS_LIB="${MVS_LIB_ROOT}"
elif [[ "$PREFER_BUNDLED" = "1" || -n "${MVS_LIB_ROOT+x}" ]] && [[ -d "${SP_ROOT}/bundled_runtime/mvs/lib/64" ]]; then
  RESOLVED_MVS_LIB="${SP_ROOT}/bundled_runtime/mvs/lib"
elif [[ -d "/opt/MVS/lib/64" ]]; then
  RESOLVED_MVS_LIB="/opt/MVS/lib"
elif [[ -d "${SP_ROOT}/bundled_runtime/mvs/lib/64" ]]; then
  RESOLVED_MVS_LIB="${SP_ROOT}/bundled_runtime/mvs/lib"
fi

if [[ -n "$RESOLVED_MVS_LIB" ]]; then
  remove_ld_path "${SP_ROOT}/io/hikrobot/lib/amd64"
  export MVCAM_SDK_PATH="$(dirname "$RESOLVED_MVS_LIB")"
  export MVCAM_COMMON_RUNENV="$RESOLVED_MVS_LIB"
  if [[ -d "${RESOLVED_MVS_LIB}/CLProtocol" ]]; then
    export MVCAM_GENICAM_CLPROTOCOL="${RESOLVED_MVS_LIB}/CLProtocol"
  fi
  prepend_ld_path "${RESOLVED_MVS_LIB}/64"
else
  prepend_ld_path "${SP_ROOT}/io/hikrobot/lib/amd64"
fi

# 4. OpenVINO + TBB runtime discovery
RESOLVED_OV_RUNTIME=""
if [[ -n "${OpenVINO_DIR:-}" ]] && [[ -d "$(dirname "${OpenVINO_DIR}")/lib/intel64" ]]; then
  RESOLVED_OV_RUNTIME="$(cd "$(dirname "${OpenVINO_DIR}")" && pwd)"
elif [[ "$PREFER_BUNDLED" = "1" || -n "${OpenVINO_DIR+x}" ]] && [[ -d "${SP_ROOT}/bundled_runtime/openvino/runtime/lib/intel64" ]]; then
  RESOLVED_OV_RUNTIME="${SP_ROOT}/bundled_runtime/openvino/runtime"
elif [[ -d "/opt/intel/openvino_2024.6.0/runtime/lib/intel64" ]]; then
  RESOLVED_OV_RUNTIME="/opt/intel/openvino_2024.6.0/runtime"
else
  for cand in /opt/intel/openvino*/runtime; do
    if [[ -d "${cand}/lib/intel64" ]]; then
      RESOLVED_OV_RUNTIME="$cand"
      break
    fi
  done
  if [[ -z "$RESOLVED_OV_RUNTIME" ]] && [[ -d "${SP_ROOT}/bundled_runtime/openvino/runtime/lib/intel64" ]]; then
    RESOLVED_OV_RUNTIME="${SP_ROOT}/bundled_runtime/openvino/runtime"
  fi
fi

if [[ -n "$RESOLVED_OV_RUNTIME" ]]; then
  prepend_ld_path "${RESOLVED_OV_RUNTIME}/3rdparty/tbb/lib"
  prepend_ld_path "${RESOLVED_OV_RUNTIME}/lib/intel64"
fi

export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:-}"

if [[ $# -eq 0 ]] || [[ "${1:-}" == "-h" ]] || [[ "${1:-}" == "--help" ]]; then
  print_usage
  exit 0
fi

if [[ "$1" == "--list" ]]; then
  cat <<'EOF'
实车自检、调试与运行工具箱（统一通过 ./scripts/sp_run.sh <工具名> 调用）：
  1. self_check             一键双项自检（云台串口协议 + 同济主逻辑；加 --live 检查实机串口与相机）
  2. gimbal_serial_test     云台串口专用工具（默认只读监控姿态/帧率/44B hex；--check-live 在线门禁；--send-angles 定点测试）
  3. main_logic_test        主逻辑可视化测试（弹窗显示检测框/EKF重投影/预测准星/44B待发帧；支持 --no-gimbal 无串口联调）
  4. tracking_test          实车纯跟踪测试（强制双自检通过后才发控，代码级死锁 fire=0 绝不发射，仅测云台跟随）
  5. camera_detect_test     工业相机实时取流帧率与单模块 YOLO 检测调试工具
  6. camera_test            工业相机曝光/增益参数与原始画面检查工具
  7. auto_calibrate_camera  棋盘格内参+手眼全流程自主标定（默认两阶段一键写回；传 --no-gimbal 仅标内参；同 ./scripts/auto_calibrate.sh）
  8. capture                实车标定板图像与同步云台四元数成对采集工具
  9. calibrate_camera       相机内参与畸变系数离线标定解算工具
  10. calibrate_handeye     相机-云台手眼外参标定解算工具
  11. auto_aim_test         赛场 AVI+TXT 录像离线复盘回放工具
  12. standard_mpc          正式比赛主程序（自瞄/打符完整控制入口）
EOF
  exit 0
fi

if [[ "$1" == "self_check" ]]; then
  shift
  exec "${SP_ROOT}/scripts/self_check.sh" "$@"
fi

if [[ "$1" == "auto_calibrate" ]]; then
  shift
  exec "${SP_ROOT}/scripts/auto_calibrate.sh" "$@"
fi

if [[ "$1" == "--env" ]]; then
  echo "SP_ROOT=${SP_ROOT}"
  echo "BIN_DIR=${BIN_DIR}"
  echo "MVCAM_COMMON_RUNENV=${MVCAM_COMMON_RUNENV:-}"
  echo "OPENVINO_RUNTIME_DIR=${RESOLVED_OV_RUNTIME}"
  echo "LD_LIBRARY_PATH=${LD_LIBRARY_PATH}"
  exit 0
fi

if [[ "$1" == "--check" ]]; then
  if [[ ! -d "$BIN_DIR" ]]; then
    echo "[sp_run][FAIL] Binary directory does not exist: ${BIN_DIR}" >&2
    exit 1
  fi
  checked=0
  missing=0
  while IFS= read -r -d '' f; do
    if [[ ! -x "$f" ]] || [[ -d "$f" ]]; then
      continue
    fi
    # Check ELF magic header (\x7fELF)
    magic="$(LC_ALL=C head -c 4 "$f" 2>/dev/null | od -An -tx1 | tr -d ' \n')"
    if [[ "$magic" != "7f454c46" ]]; then
      continue
    fi
    checked=$((checked + 1))
    ldd_out="$(ldd "$f" 2>&1 || true)"
    if echo "$ldd_out" | grep -q "not found"; then
      echo "[sp_run][FAIL] Missing shared libraries for $(basename "$f"):" >&2
      echo "$ldd_out" | grep "not found" >&2
      missing=$((missing + 1))
    fi
  done < <(find "$BIN_DIR" -maxdepth 1 -type f -print0 | sort -z)

  if [[ "$checked" -eq 0 ]]; then
    echo "[sp_run][FAIL] No ELF executables found in ${BIN_DIR}" >&2
    exit 1
  fi
  if [[ "$missing" -gt 0 ]]; then
    echo "[sp_run][FAIL] ${missing}/${checked} executables have unresolved libraries" >&2
    exit 1
  fi
  echo "[sp_run][OK] Dynamic library check passed for ${checked} ELF executables in ${BIN_DIR}"

  if [[ -x "${BIN_DIR}/gimbal_serial_test" ]]; then
    "${BIN_DIR}/gimbal_serial_test" --self-test
  fi
  echo "[sp_run][PASS] Environment & self-test check succeeded."
  exit 0
fi

PROG="$1"
shift

if [[ -x "${BIN_DIR}/${PROG}" ]] && [[ ! -d "${BIN_DIR}/${PROG}" ]]; then
  if [[ "$PROG" == "standard_mpc" ]] && [[ $# -eq 0 ]]; then
    if [[ -f "${SP_ROOT}/configs/standard3.local.yaml" ]]; then
      exec "${BIN_DIR}/${PROG}" "configs/standard3.local.yaml"
    else
      exec "${BIN_DIR}/${PROG}" "configs/standard3.yaml"
    fi
  fi
  exec "${BIN_DIR}/${PROG}" "$@"
fi

exec "$PROG" "$@"
