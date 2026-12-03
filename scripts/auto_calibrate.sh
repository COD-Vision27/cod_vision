#!/usr/bin/env bash
# ==============================================================================
# auto_calibrate.sh — 棋盘格全流程自主相机内参 + 手眼外参一键标定启动脚本
#
# 功能说明：
#   1. 自动切换工作目录至项目根目录，默认开启 --mode=all（装车一键完成“相机内参 + 手眼外参”两阶段标定）：
#        ./scripts/auto_calibrate.sh <配置文件路径> <内角点列x行> <方格间距mm> [可选参数...]
#      例如：
#        ./scripts/auto_calibrate.sh configs/standard3.local.yaml 11x8 25
#   2. 支持仅标内参（无需串口：传 --no-gimbal 或 --mode=intrinsics）及仅标手眼外参（--mode=handeye）；
#   3. 内置与 sp_run.sh 完全一致的海康 /opt/MVS/lib/64 动态库严格前置优先级逻辑
#      （自动移除旧版 io/hikrobot/lib/amd64 干扰并导出 MVCAM_COMMON_RUNENV）与 OpenVINO 运行时路径；
#   4. 阶段 1 自动防抖+多样性去重标内参并先行原子写回；阶段 2 固定棋盘格转动云台，经相机+IMU双重静止门限、
#      双轴张角校验与 180° 方向锁定自动解算 R_camera2gimbal / t_camera2gimbal 及诊断注释并无损原子写回 YAML。
# ==============================================================================
set -euo pipefail

SP_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$SP_ROOT"

print_usage() {
  cat <<'EOF'
Usage:
  ./scripts/auto_calibrate.sh <config.yaml> <cols>x<rows> <square_mm> [options]        # 默认 --mode=all (内参 + 手眼全标定)
  ./scripts/auto_calibrate.sh <config.yaml> <cols>x<rows> --no-gimbal [options]        # 仅标定相机内参 (无需连接云台串口)
  ./scripts/auto_calibrate.sh <config.yaml> <cols>x<rows> <square_mm> --mode=handeye   # 仅标定手眼外参 (复用已有内参)
  ./scripts/auto_calibrate.sh --self-test

棋盘格全流程自主相机内参 + 手眼外参一键标定脚本（零按键自动采样、保留原注释原子写回全部参数）

必选参数说明：
  <config.yaml>              待读取设备参数并原位更新标定结果的目标 YAML（如 configs/standard3.local.yaml）
  <cols>x<rows>              棋盘格【内角点】列数x行数（即黑白方格列数-1 x 行数-1，例如 12x9 方格填 11x8）
  <square_mm>                单个方格物理边长（mm；在默认 --mode=all 或 --mode=handeye 下【必选】，因为手眼平移
                             向量 t_camera2gimbal 单位米直接依赖真实物理尺度；在 --no-gimbal 纯内参模式下可选默认 20.0）

模式与可选参数：
  --mode=<all|intrinsics|handeye>  标定工作流模式（默认 all：先标内参写回，再标手眼外参写回）
  --no-gimbal                      切换为纯内参模式（不打开云台串口，等价于 --mode=intrinsics）
  --square-mm=<float>              等效于第 3 位置参数，显式指定棋盘格方格边长（mm）
  --samples=<int>                  阶段 1（内参）自动采集目标帧数（默认 18）
  --min-samples=<int>              阶段 1 允许解算的最少有效帧数（默认 8；窗口模式满此数可按 'c' 提前解算）
  --max-error-px=<float>           最大允许平均重投影误差（px，默认 2.0；超限拒绝覆写配置文件）
  --handeye-samples=<int>          阶段 2（手眼）自动采集目标帧数（默认 15）
  --min-handeye-samples=<int>      阶段 2 允许解算的最少有效帧数（默认 8）
  --min-gimbal-step-deg=<float>    阶段 2 相邻采样云台最小旋转角步进（deg，默认 3.5）
  --min-yaw-span-deg=<float>       阶段 2 云台 Yaw 最小覆盖跨度门限（deg，默认 8.0）
  --min-pitch-span-deg=<float>     阶段 2 云台 Pitch 最小覆盖跨度门限（deg，默认 5.0）
  --max-board-pos-rms-m=<float>    阶段 2 世界系标定板位置离散度上限（m，默认 0.05，防标定板晃动污染）
  --prep-sec=<float>               阶段 1 完成后进入阶段 2 的固定标定板准备倒计时（秒，默认 2.0）
  --headless                       无窗口自动模式（DISPLAY 与 WAYLAND_DISPLAY 为空时自动启用）
  --images-dir=<dir>               离线图片目录标定（手眼模式自动配对读取同名 <stem>.txt 的 w x y z 四元数）
  --handeye-images-dir=<dir>       --mode=all 离线模式下单独指定阶段 2 图片+四元数目录
  --save-images=<dir>              将自动采中的标定原图（及手眼四元数 .txt）落盘保存至指定目录
  --self-test                      运行 15 视角内参 + 15 姿态手眼（1440x1080 合成真值）完整 --mode=all 闭环自检
  -h, --help                       显示本帮助信息并退出

典型示例：
  # 1) 装车连接相机+电控串口，一行命令自动完成【内参 + 手眼外参】全流程标定并写回全部参数：
  ./scripts/auto_calibrate.sh configs/standard3.local.yaml 11x8 25

  # 2) 未接云台串口时，仅自动标定相机内参：
  ./scripts/auto_calibrate.sh configs/standard3.local.yaml 11x8 --no-gimbal

  # 3) 内参已标好，装车仅重标相机-云台手眼外参：
  ./scripts/auto_calibrate.sh configs/standard3.local.yaml 11x8 25 --mode=handeye

  # 4) 离线全链路合成闭环精度与 YAML 无损写回自检：
  ./scripts/auto_calibrate.sh --self-test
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

if [[ $# -eq 0 ]] || [[ "${1:-}" == "-h" ]] || [[ "${1:-}" == "--help" ]]; then
  print_usage
  exit 0
fi

# 1. Determine whether running from prebuilt offline bundle
USING_PREBUILT=0
if [[ -z "${SP_BIN_DIR:-}" ]]; then
  if [[ ! -d "${SP_ROOT}/build" ]] || ! compgen -G "${SP_ROOT}/build/*test*" >/dev/null; then
    if [[ -d "${SP_ROOT}/prebuilt/ubuntu24.04-x86_64" ]]; then
      USING_PREBUILT=1
    fi
  fi
fi

PREFER_BUNDLED="${SP_PREFER_BUNDLED_RUNTIME:-0}"
if [[ "$USING_PREBUILT" -eq 1 ]]; then
  PREFER_BUNDLED=1
fi

# 2. Vendor MindVision SDK path inside repository
prepend_ld_path "${SP_ROOT}/io/mindvision/lib/amd64"

# 3. Hikrobot MVS runtime discovery (/opt/MVS/lib/64 strict precedence over legacy io/hikrobot/lib/amd64)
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

exec "${SP_ROOT}/scripts/sp_run.sh" auto_calibrate_camera "$@"
