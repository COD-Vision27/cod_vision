#!/usr/bin/env bash
# ==============================================================================
# deploy_remote.sh — 操作机端 SSH 一键流式推送与远程自举部署脚本
#
# 设计约束：
#   - 目标主机账号/IP/端口均由命令行参数显式传入，脚本内零硬编码私人网络或凭据信息；
#   - 自动处理调用方 Shell 对未加引号 ~/... 参数的本地 $HOME 展开，跨用户名时安全重映射至远端 $HOME；
#   - 支持推送标准源码包（portable）或免编译离线运行包（offline，配合 --use-prebuilt）；
#   - 远端解包前自动备份并在解包后恢复已有的 configs/*.local.yaml，保护现场实测标定不被覆盖。
# ==============================================================================
set -euo pipefail

SP_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

REMOTE_HOST=""
TARGET_DIR="~/cod_vision"
BUNDLE_PATH=""
WITH_RUNTIME=0
USE_PREBUILT=0
SETUP_UDEV=0
SKIP_TESTS=0
SSH_PORT=""
SSH_EXTRA_OPTS=""
DRY_RUN=0

print_usage() {
  cat <<'EOF'
Usage:
  ./scripts/deploy_remote.sh <user@host> [target_dir='~/cod_vision'] [options]

Push cod_vision (sp_vision) to any remote Linux host over SSH and run bootstrap_target.sh.
Connection targets are strictly passed via CLI (zero hardcoded host/IP/account).
Remote configs/*.local.yaml, logs/, and records*/ are always preserved.

Options:
  -h, --help              Show this help message and exit
  --bundle=<tar.gz>       Upload an existing source or prebuilt release archive
  --with-runtime          Build & upload the prebuilt Ubuntu 24.04 x86_64 bundle (with OpenVINO/MVS runtime)
  --use-prebuilt          Pass --use-prebuilt to remote bootstrap_target.sh (implies --with-runtime if no --bundle)
  --setup-udev            Pass --setup-udev to remote bootstrap_target.sh
  --skip-tests            Pass --skip-tests to remote bootstrap_target.sh
  --port=<ssh_port>       Custom SSH port
  --ssh-opts="<opts>"     Additional ssh options (e.g. "-i /path/to/key")
  --dry-run               Print local & remote commands without opening network connections
EOF
}

POSITIONAL=()
while [[ $# -gt 0 ]]; do
  case "$1" in
    -h|--help)
      print_usage
      exit 0
      ;;
    --bundle=*)
      BUNDLE_PATH="${1#*=}"
      shift
      ;;
    --bundle)
      BUNDLE_PATH="${2:?Missing value for --bundle}"
      shift 2
      ;;
    --with-runtime)
      WITH_RUNTIME=1
      shift
      ;;
    --use-prebuilt)
      USE_PREBUILT=1
      shift
      ;;
    --setup-udev)
      SETUP_UDEV=1
      shift
      ;;
    --skip-tests)
      SKIP_TESTS=1
      shift
      ;;
    --port=*)
      SSH_PORT="${1#*=}"
      shift
      ;;
    --port)
      SSH_PORT="${2:?Missing value for --port}"
      shift 2
      ;;
    --ssh-opts=*)
      SSH_EXTRA_OPTS="${1#*=}"
      shift
      ;;
    --ssh-opts)
      SSH_EXTRA_OPTS="${2:?Missing value for --ssh-opts}"
      shift 2
      ;;
    --dry-run)
      DRY_RUN=1
      shift
      ;;
    -*)
      echo "[deploy_remote][ERROR] Unknown option: $1" >&2
      print_usage >&2
      exit 1
      ;;
    *)
      POSITIONAL+=("$1")
      shift
      ;;
  esac
done

if [[ ${#POSITIONAL[@]} -lt 1 ]] || [[ ${#POSITIONAL[@]} -gt 2 ]]; then
  echo "[deploy_remote][ERROR] <user@host> is required." >&2
  print_usage >&2
  exit 1
fi

REMOTE_HOST="${POSITIONAL[0]}"
if [[ ${#POSITIONAL[@]} -eq 2 ]]; then
  TARGET_DIR="${POSITIONAL[1]}"
fi

if [[ "$USE_PREBUILT" -eq 1 ]] && [[ -z "$BUNDLE_PATH" ]]; then
  WITH_RUNTIME=1
fi

SSH_ARGS=()
if [[ -n "$SSH_PORT" ]]; then
  SSH_ARGS+=("-p" "$SSH_PORT")
fi
if [[ -n "$SSH_EXTRA_OPTS" ]]; then
  # shellcheck disable=SC2206
  EXTRA_ARR=( $SSH_EXTRA_OPTS )
  SSH_ARGS+=("${EXTRA_ARR[@]}")
fi

BOOTSTRAP_FLAGS=()
[[ "$USE_PREBUILT" -eq 1 ]] && BOOTSTRAP_FLAGS+=("--use-prebuilt")
[[ "$SETUP_UDEV" -eq 1 ]] && BOOTSTRAP_FLAGS+=("--setup-udev")
[[ "$SKIP_TESTS" -eq 1 ]] && BOOTSTRAP_FLAGS+=("--skip-tests")

# Resolve remote path expression safely so ~/ expands on the remote machine
LOCAL_USER="$(id -un)"
REMOTE_USER=""
if [[ "$REMOTE_HOST" == *"@"* ]]; then
  REMOTE_USER="${REMOTE_HOST%%@*}"
fi

if [[ "$TARGET_DIR" == "~" ]]; then
  REMOTE_DIR_EXPR='$HOME'
elif [[ "$TARGET_DIR" == "~/"* ]]; then
  REMOTE_SUB="${TARGET_DIR#\~/}"
  REMOTE_DIR_EXPR="\$HOME/${REMOTE_SUB}"
elif [[ -n "${HOME:-}" ]] && [[ -n "$REMOTE_USER" ]] && [[ "$REMOTE_USER" != "$LOCAL_USER" ]] && [[ "$TARGET_DIR" == "$HOME" ]]; then
  echo "[deploy_remote][INFO] Remapped shell-expanded local HOME '${TARGET_DIR}' -> remote '~' for user '${REMOTE_USER}'"
  TARGET_DIR="~"
  REMOTE_DIR_EXPR='$HOME'
elif [[ -n "${HOME:-}" ]] && [[ -n "$REMOTE_USER" ]] && [[ "$REMOTE_USER" != "$LOCAL_USER" ]] && [[ "$TARGET_DIR" == "${HOME}/"* ]]; then
  REMOTE_SUB="${TARGET_DIR#${HOME}/}"
  echo "[deploy_remote][INFO] Remapped shell-expanded local HOME '${TARGET_DIR}' -> remote '~/${REMOTE_SUB}' for user '${REMOTE_USER}'"
  TARGET_DIR="~/${REMOTE_SUB}"
  REMOTE_DIR_EXPR="\$HOME/${REMOTE_SUB}"
else
  REMOTE_DIR_EXPR="$TARGET_DIR"
fi

REMOTE_CMD="set -euo pipefail; DEST=\"${REMOTE_DIR_EXPR}\"; mkdir -p \"\$DEST\"; "
REMOTE_CMD+="BACKUP_DIR=\$(mktemp -d); trap 'rm -rf \"\$BACKUP_DIR\"' EXIT; "
REMOTE_CMD+="if compgen -G \"\$DEST/configs/*.local.yaml\" >/dev/null; then cp -a \"\$DEST\"/configs/*.local.yaml \"\$BACKUP_DIR/\"; fi; "
REMOTE_CMD+="tar -xzf - --strip-components=1 -C \"\$DEST\"; "
REMOTE_CMD+="if compgen -G \"\$BACKUP_DIR/*.local.yaml\" >/dev/null; then cp -a \"\$BACKUP_DIR\"/*.local.yaml \"\$DEST/configs/\"; fi; "
REMOTE_CMD+="bash \"\$DEST/scripts/bootstrap_target.sh\" ${BOOTSTRAP_FLAGS[*]:-}"

if [[ "$DRY_RUN" -eq 1 ]]; then
  echo "[deploy_remote][DRY-RUN] Target host : ${REMOTE_HOST}"
  echo "[deploy_remote][DRY-RUN] Target dir  : ${TARGET_DIR}"
  if [[ -n "$BUNDLE_PATH" ]]; then
    echo "[deploy_remote][DRY-RUN] Archive src : ${BUNDLE_PATH}"
  elif [[ -f "${SP_ROOT}/tools/package_release.py" ]]; then
    PKG_MODE="source"
    [[ "$WITH_RUNTIME" -eq 1 ]] && PKG_MODE="prebuilt"
    echo "[deploy_remote][DRY-RUN] Local pack  : python3 ${SP_ROOT}/tools/package_release.py --mode=${PKG_MODE} --output-dir <tmp>"
  else
    echo "[deploy_remote][DRY-RUN] Stream tar  : tar -czf - --exclude='build*' --exclude='logs' --exclude='imgs' --exclude='records*' --exclude='*.local.*' --exclude='.venv' --exclude='artifacts' -C $(dirname "${SP_ROOT}") $(basename "${SP_ROOT}")"
  fi
  echo "[deploy_remote][DRY-RUN] Remote exec : ssh ${SSH_ARGS[*]:-} ${REMOTE_HOST} '${REMOTE_CMD}'"
  exit 0
fi

TMP_PACK_DIR=""
cleanup() {
  if [[ -n "$TMP_PACK_DIR" ]] && [[ -d "$TMP_PACK_DIR" ]]; then
    rm -rf "$TMP_PACK_DIR"
  fi
}
trap cleanup EXIT

ARCHIVE_TO_SEND=""
if [[ -n "$BUNDLE_PATH" ]]; then
  if [[ ! -f "$BUNDLE_PATH" ]]; then
    echo "[deploy_remote][ERROR] Bundle file not found: ${BUNDLE_PATH}" >&2
    exit 1
  fi
  ARCHIVE_TO_SEND="$BUNDLE_PATH"
elif [[ -f "${SP_ROOT}/tools/package_release.py" ]]; then
  TMP_PACK_DIR="$(mktemp -d)"
  if [[ "$WITH_RUNTIME" -eq 1 ]]; then
    echo "==> [deploy_remote] Building prebuilt Ubuntu 24.04 x86_64 bundle via package_release.py..."
    python3 "${SP_ROOT}/tools/package_release.py" --mode=prebuilt --output-dir "$TMP_PACK_DIR"
    ARCHIVE_TO_SEND="$(ls -1 "${TMP_PACK_DIR}"/cod_vision-final-prebuilt-ubuntu24.04-x86_64-*.tar.gz | head -n 1)"
  else
    echo "==> [deploy_remote] Building clean source release bundle via package_release.py..."
    python3 "${SP_ROOT}/tools/package_release.py" --mode=source --output-dir "$TMP_PACK_DIR"
    ARCHIVE_TO_SEND="$(ls -1 "${TMP_PACK_DIR}"/cod_vision-final-source-*.tar.gz | head -n 1)"
  fi
fi

echo "==> [deploy_remote] Streaming bundle to ${REMOTE_HOST}:${TARGET_DIR} and running bootstrap_target.sh..."
if [[ -n "$ARCHIVE_TO_SEND" ]]; then
  ssh "${SSH_ARGS[@]}" "$REMOTE_HOST" "$REMOTE_CMD" < "$ARCHIVE_TO_SEND"
else
  tar -czf - \
    --exclude='build' \
    --exclude='build-*' \
    --exclude='CMakeFiles' \
    --exclude='CMakeCache.txt' \
    --exclude='logs' \
    --exclude='imgs' \
    --exclude='records*' \
    --exclude='*.local.*' \
    --exclude='.git' \
    --exclude='.venv' \
    --exclude='artifacts' \
    --exclude='MvSdkLog' \
    --exclude='testvideos' \
    --exclude='Camera' \
    --exclude='.local' \
    -C "$(dirname "$SP_ROOT")" "$(basename "$SP_ROOT")" \
    | ssh "${SSH_ARGS[@]}" "$REMOTE_HOST" "$REMOTE_CMD"
fi

echo "==> [deploy_remote] Remote deployment & verification succeeded on ${REMOTE_HOST}:${TARGET_DIR}."
