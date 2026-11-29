#!/usr/bin/env bash
# ==============================================================================
# self_check.sh — 云台通信 + 同济自瞄主逻辑一键双项自检工具
#
# 模式说明：
#   1. 默认软件自检（无需接硬件，git clone 编译后即可验证）：
#      - [Check 1] 云台 44B 通信协议栈与 PTY 回环自检（gimbal_serial_test --self-test）
#      - [Check 2] 同济主逻辑全链路自检（main_logic_test --self-test：YOLO->PnP->EKF->TinyMPC->44B）
#      - [Check 3] 纯跟踪双门禁与禁火死锁自检（tracking_test --self-test）
#   2. 实机硬件自检（传入 --live [config.yaml]）：
#      额外检查真实云台串口上行姿态流（--check-live）与真实工业相机 + 主逻辑干跑。
# ==============================================================================
set -euo pipefail

SP_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$SP_ROOT"

LIVE_MODE=0
CONFIG_PATH=""

print_usage() {
  cat <<'EOF'
Usage:
  ./scripts/self_check.sh                  # 软件全链路双自检（无需连接相机/串口）
  ./scripts/self_check.sh --live [cfg.yaml] # 软件自检 + 实机云台串口与相机主逻辑自检

Options:
  -h, --help      显示帮助说明
  --live          启用实机物理云台串口与工业相机在线自检
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    -h|--help)
      print_usage
      exit 0
      ;;
    --live)
      LIVE_MODE=1
      shift
      ;;
    -*)
      echo "[self_check][ERROR] Unknown option: $1" >&2
      print_usage
      exit 1
      ;;
    *)
      CONFIG_PATH="$1"
      shift
      ;;
  esac
done

if [[ -z "$CONFIG_PATH" ]]; then
  if [[ -f "${SP_ROOT}/configs/standard3.local.yaml" ]]; then
    CONFIG_PATH="configs/standard3.local.yaml"
  else
    CONFIG_PATH="configs/standard3.yaml"
  fi
fi

echo "======================================================================"
echo " [1/3] 动态库完整性与云台 44B 串口协议栈自检 (gimbal_serial_test)"
echo "======================================================================"
"${SP_ROOT}/scripts/sp_run.sh" --check

echo ""
echo "======================================================================"
echo " [2/3] 同济自瞄主逻辑全链路自检 (YOLO -> PnP -> EKF -> TinyMPC -> 44B)"
echo "======================================================================"
"${SP_ROOT}/scripts/sp_run.sh" main_logic_test --self-test

echo ""
echo "======================================================================"
echo " [3/3] 双门禁前置与纯跟踪禁发射死锁自检 (tracking_test --self-test)"
echo "======================================================================"
"${SP_ROOT}/scripts/sp_run.sh" tracking_test --self-test

if [[ "$LIVE_MODE" -eq 1 ]]; then
  echo ""
  echo "======================================================================"
  echo " [LIVE 1/2] 实机云台串口在线通信自检 (${CONFIG_PATH})"
  echo "======================================================================"
  "${SP_ROOT}/scripts/sp_run.sh" gimbal_serial_test "${CONFIG_PATH}" --check-live

  echo ""
  echo "======================================================================"
  echo " [LIVE 2/2] 实机工业相机取流与同济主逻辑在线干跑 (${CONFIG_PATH})"
  echo "======================================================================"
  "${SP_ROOT}/scripts/sp_run.sh" main_logic_test "${CONFIG_PATH}" --headless --duration=2.0
fi

echo ""
echo "======================================================================"
if [[ "$LIVE_MODE" -eq 1 ]]; then
  echo " [ALL SELF-CHECKS PASSED] 软件 + 实机云台通信与同济主逻辑自检全部通过！"
  echo " 下一步可运行纯跟踪测试（不发射）："
  echo "   ./scripts/sp_run.sh tracking_test ${CONFIG_PATH}"
else
  echo " [SOFTWARE SELF-CHECKS PASSED] 云台通信协议与同济主逻辑自检全部通过！"
  echo " 接入实车串口与相机后，可运行在线双自检与纯跟踪测试："
  echo "   ./scripts/self_check.sh --live ${CONFIG_PATH}"
  echo "   ./scripts/sp_run.sh tracking_test ${CONFIG_PATH}"
fi
echo "======================================================================"
