#!/usr/bin/env bash
# ==============================================================================
# package_release.sh — 双版本发行打包与预编译工作树导出入口
#
# 用法：
#   ./scripts/package_release.sh                         # 生成源码版 + 同环境免编译可执行版双包
#   ./scripts/package_release.sh --mode=source           # 仅生成源码自行编译版归档
#   ./scripts/package_release.sh --mode=prebuilt         # 仅生成 Ubuntu 24.04 x86_64 免编译可执行版归档
#   ./scripts/package_release.sh --export-prebuilt-dir=<dir> # 导出免编译分支目录树（供 git worktree 推送）
# ==============================================================================
set -euo pipefail

SP_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$SP_ROOT"

exec python3 "${SP_ROOT}/tools/package_release.py" "$@"
