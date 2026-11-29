#!/usr/bin/env bash
# ==============================================================================
# bootstrap.sh — 克隆仓库后的一键环境检查、编译、自检与本地配置初始化入口
# 直接转发至同目录 bootstrap_target.sh，支持全部参数（如 --install-apt --setup-udev）
# ==============================================================================
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
exec "${SCRIPT_DIR}/bootstrap_target.sh" "$@"
