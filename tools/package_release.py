#!/usr/bin/env python3
"""Reproducible release packager for cod_vision (source edition & Ubuntu 24.04 x86_64 prebuilt edition)."""
import argparse
from contextlib import contextmanager
from datetime import datetime, timezone
import gzip
import hashlib
import importlib.util
import io
import json
import os
from pathlib import Path
import platform
import re
import shutil
import subprocess
import tarfile
import tempfile

ROOT = Path(__file__).resolve().parents[1]
MANIFEST_REL = 'docs/source-manifest.json'

MAX_FILE_BYTES = 95 * 1024 * 1024  # Strictly below GitHub's 100 MiB per-file limit
HOME_PATH_RE = re.compile(rb'/(?:home|Users)/[^/\s"\x27\x00]+/')
PRIVATE_KEY_RE = re.compile(rb'-----BEGIN (?:OPENSSH |RSA |EC |DSA )?PRIVATE KEY-----')
SERIAL_BY_ID_RE = re.compile(
    rb'/dev/serial/by-id/(?!REPLACE_WITH_ACTUAL_CONTROLLER(?![A-Za-z0-9_.-]))[A-Za-z0-9_.:@-]+'
)
RFC1918_IP_RE = re.compile(
    r'\b(?:192\.168\.\d{1,3}\.\d{1,3}|10\.\d{1,3}\.\d{1,3}\.\d{1,3}|'
    r'172\.(?:1[6-9]|2\d|3[01])\.\d{1,3}\.\d{1,3})\b'
)

FORBIDDEN_DIR_NAMES = {
    '.git', '.local', '.ssh', '.aws', '.venv', '.codex', '.agents',
    'CMakeFiles', 'artifacts', 'logs', 'imgs', 'MvSdkLog', 'testvideos', 'Camera', '__pycache__',
}
VENDOR_IP_EXEMPT_RELS = {
    'io/mindvision/include/CameraApi.h',
}
# Closed-source MindVision SDK .so files embed upstream vendor build-host strings
VENDOR_HOME_ALLOWLIST = {
    'io/mindvision/lib/amd64/libMVSDK.so': {b'/' + b'home/yjf/'},
    'io/mindvision/lib/arm64/libMVSDK.so': {
        b'/' + b'home/mindvision/',
        b'/' + b'home/yjf/',
    },
}

EXPECTED_PREBUILT_EXECUTABLES = sorted([
    'auto_aim_debug_mpc',
    'auto_aim_test',
    'auto_buff_debug_mpc',
    'auto_buff_test',
    'auto_calibrate_camera',
    'calibrate_camera',
    'calibrate_handeye',
    'calibrate_robotworld_handeye',
    'camera_detect_test',
    'camera_geometry_test',
    'camera_test',
    'camera_thread_test',
    'capture',
    'detector_video_test',
    'dm_test',
    'fire_test',
    'gimbal_protocol_test',
    'gimbal_serial_test',
    'gimbal_test',
    'handeye_test',
    'main_logic_test',
    'multi_usbcamera_test',
    'planner_test',
    'planner_test_offline',
    'split_video',
    'standard_mpc',
    'tracking_test',
    'usbcamera_detect_test',
    'usbcamera_test',
])

DEFAULT_EPOCH = 1700000000


class PrivacyViolationError(RuntimeError):
    """Raised when an entry contains forbidden paths, secrets, or private configuration."""


class SizeLimitError(RuntimeError):
    """Raised when any single file exceeds the GitHub 95 MiB safety ceiling."""


def load_source_checker():
    spec = importlib.util.spec_from_file_location(
        'check_tuned_sources', ROOT / 'tools/check_tuned_sources.py'
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def git_commit_info(repo_root: Path = ROOT):
    if not (repo_root / '.git').exists():
        return 'unknown', 'nogit', DEFAULT_EPOCH, None, None
    # Read the commit from the resolved ref so a checkout cannot relabel the snapshot.
    ref = subprocess.check_output(
        ['git', 'rev-parse', '--symbolic-full-name', 'HEAD'], cwd=repo_root, text=True,
    ).strip()
    branch = ref.removeprefix('refs/heads/') if ref.startswith('refs/heads/') else None
    fields = subprocess.check_output(
        ['git', 'log', '-1', '--no-notes', '--no-decorate', '--no-show-signature',
         '--abbrev=7', '--format=%H%x00%h%x00%ct', ref, '--'],
        cwd=repo_root, text=True,
    ).strip().split('\0')
    full_sha, short_sha, timestamp = fields
    tag = subprocess.run(
        ['git', 'describe', '--exact-match', '--tags', full_sha], cwd=repo_root,
        text=True, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
    )
    exact_tag = tag.stdout.strip() if tag.returncode == 0 else None
    return full_sha, short_sha, int(timestamp), branch, exact_tag


def normalize_relpath(relpath: str) -> str:
    if not relpath or relpath.startswith('/') or any(part in {'', '.', '..'} for part in relpath.split('/')):
        raise PrivacyViolationError(f'Invalid relative path: {relpath!r}')
    return relpath


def check_relpath_clean(relpath: str):
    rel = normalize_relpath(relpath)
    parts = Path(rel).parts
    for part in parts[:-1]:
        if part in FORBIDDEN_DIR_NAMES or part.startswith('build') or part.startswith('records'):
            raise PrivacyViolationError(f'{rel}: forbidden directory segment "{part}"')
    name = parts[-1]
    if (
        '.local.' in name
        or name.endswith(('.pem', '.key', '.pyc'))
        or name in {'.env', 'CMakeCache.txt', 'cache.json', 'watchdog.sh'}
        or name.startswith('.env.')
    ):
        raise PrivacyViolationError(f'{rel}: forbidden private or generated file "{name}"')


def scan_content_bytes(relpath: str, data: bytes, extra_tokens=()):
    rel = normalize_relpath(relpath)
    if len(data) >= MAX_FILE_BYTES:
        raise SizeLimitError(
            f'{rel}: file size {len(data)} bytes exceeds {MAX_FILE_BYTES} bytes limit'
        )

    allowed_homes = VENDOR_HOME_ALLOWLIST.get(rel, set())
    for m_home in HOME_PATH_RE.finditer(data):
        raw_match = m_home.group(0)
        if raw_match in allowed_homes:
            continue
        snippet = raw_match.decode('utf-8', 'replace')
        raise PrivacyViolationError(f'{rel}: contains personal host path "{snippet}"')

    if PRIVATE_KEY_RE.search(data):
        raise PrivacyViolationError(f'{rel}: contains private key material')

    m_ser = SERIAL_BY_ID_RE.search(data)
    if m_ser:
        snippet = m_ser.group(0).decode('utf-8', 'replace')
        raise PrivacyViolationError(f'{rel}: contains concrete serial device ID "{snippet}"')

    if extra_tokens:
        folded = data.lower()
        for tok in extra_tokens:
            if tok and tok.encode('utf-8').lower() in folded:
                raise PrivacyViolationError(f'{rel}: contains forbidden private token')
        del folded

    is_bundled_runtime = rel.startswith('bundled_runtime/')
    is_prebuilt_bin = rel.startswith('prebuilt/')
    if (
        not is_bundled_runtime
        and not is_prebuilt_bin
        and rel not in VENDOR_IP_EXEMPT_RELS
        and b'\x00' not in data
    ):
        text = data.decode('utf-8', 'ignore')
        m_ip = RFC1918_IP_RE.search(text)
        if m_ip:
            raise PrivacyViolationError(
                f'{rel}: contains private RFC1918 IP address "{m_ip.group(0)}"'
            )


def scan_entries(entries, extra_tokens=()):
    """Validate all candidate entries (relpath relative to project root) before packaging/export."""
    max_bytes = 0
    max_rel = ''
    for entry in entries:
        rel = normalize_relpath(entry['relpath'])
        check_relpath_clean(rel)
        kind = entry['kind']
        if kind == 'symlink':
            link_bytes = entry['linkname'].encode('utf-8')
            if HOME_PATH_RE.search(link_bytes) or entry['linkname'].startswith('/'):
                raise PrivacyViolationError(
                    f'{rel}: symlink target must be relative and non-private ({entry["linkname"]})'
                )
        elif kind == 'bytes':
            data = entry['data']
            scan_content_bytes(rel, data, extra_tokens=extra_tokens)
            if len(data) > max_bytes:
                max_bytes = len(data)
                max_rel = rel
        elif kind == 'file':
            data = entry['path'].read_bytes()
            scan_content_bytes(rel, data, extra_tokens=extra_tokens)
            if len(data) > max_bytes:
                max_bytes = len(data)
                max_rel = rel
        else:
            raise ValueError(f'Unknown entry kind: {kind}')
    return max_bytes, max_rel


@contextmanager
def source_snapshot(root, commit):
    """Materialize the exact Git blobs, independent of working files and checkout filters."""
    if commit == 'unknown':
        yield root, None
        return

    tree = subprocess.check_output(['git', 'ls-tree', '-rz', commit], cwd=root)
    with tempfile.TemporaryDirectory(prefix='cod_vision_source_') as tmp:
        snapshot = Path(tmp)
        tracked = []
        with subprocess.Popen(
            ['git', 'cat-file', '--batch'], cwd=root,
            stdin=subprocess.PIPE, stdout=subprocess.PIPE,
        ) as blobs:
            for record in tree.split(b'\0'):
                if not record:
                    continue
                metadata, raw_path = record.split(b'\t', 1)
                mode, kind, oid = metadata.split()
                name = os.fsdecode(raw_path)
                check_relpath_clean(name)
                if kind != b'blob':
                    raise ValueError(f'Unsupported Git tree entry: {name}')
                blobs.stdin.write(oid + b'\n')
                blobs.stdin.flush()
                header = blobs.stdout.readline().split()
                if len(header) != 3 or header[:2] != [oid, b'blob']:
                    raise ValueError(f'Cannot read committed file: {name}')
                size = int(header[2])
                if size >= MAX_FILE_BYTES:
                    raise SizeLimitError(f'{name}: file size {size} bytes exceeds limit')
                data = blobs.stdout.read(size)
                if len(data) != size or blobs.stdout.read(1) != b'\n':
                    raise OSError(f'Incomplete committed file: {name}')
                dst = snapshot / name
                dst.parent.mkdir(parents=True, exist_ok=True)
                if mode == b'120000':
                    target = os.fsdecode(data)
                    if os.path.isabs(target) or not (dst.parent / target).resolve().is_relative_to(snapshot):
                        raise ValueError(f'Source symlink must stay in the snapshot: {name}')
                    dst.symlink_to(target)
                else:
                    dst.write_bytes(data)
                    dst.chmod(int(mode, 8) & 0o777)
                del data
                tracked.append(name)
            blobs.stdin.close()
            if blobs.wait() != 0:
                raise OSError('Could not read Git source snapshot')
        yield snapshot, tracked


def collect_source_entries(root: Path, manifest: dict, tracked=None):
    if tracked is None:
        rels = set(manifest['files']) | {MANIFEST_REL}
        for sub in ('assets', 'io/hikrobot/lib', 'io/mindvision/lib'):
            for f in (root / sub).rglob('*'):
                if f.is_file():
                    rels.add(f.relative_to(root).as_posix())
    else:
        rels = tracked

    entries = []
    for rel in sorted(rels):
        src = root / rel
        if src.is_symlink():
            entries.append({'relpath': rel, 'kind': 'symlink', 'linkname': os.readlink(src)})
            continue
        if not src.is_file():
            raise FileNotFoundError(f'Missing source edition file: {rel}')
        is_exec = (
            (rel.startswith('scripts/') and rel.endswith('.sh'))
            or (os.access(src, os.X_OK) and src.suffix in {'.sh', '.py', '.so'})
        )
        entries.append({
            'relpath': rel,
            'kind': 'file',
            'path': src,
            'mode': 0o755 if is_exec else 0o644,
        })
    return entries


def collect_tree_entries(src_root: Path, rel_prefix: str, exclude_names=frozenset()):
    entries = []
    for dirpath, dirnames, filenames in os.walk(src_root, followlinks=False):
        dirnames[:] = sorted(
            d for d in dirnames if d not in exclude_names and d != '__pycache__'
        )
        rel_dir = Path(dirpath).relative_to(src_root)
        for fname in sorted(filenames):
            if fname in exclude_names or fname.endswith('.pyc'):
                continue
            full = Path(dirpath) / fname
            rel = (Path(rel_prefix) / rel_dir / fname).as_posix()
            if full.is_symlink():
                target = os.readlink(full)
                if os.path.isabs(target):
                    resolved = full.resolve()
                    entries.append({
                        'relpath': rel,
                        'kind': 'file',
                        'path': resolved,
                        'mode': 0o755 if os.access(resolved, os.X_OK) else 0o644,
                    })
                else:
                    entries.append({
                        'relpath': rel,
                        'kind': 'symlink',
                        'linkname': target,
                    })
            elif full.is_file():
                entries.append({
                    'relpath': rel,
                    'kind': 'file',
                    'path': full,
                    'mode': 0o755 if os.access(full, os.X_OK) else 0o644,
                })
    for dirpath, dirnames, _ in os.walk(src_root, followlinks=False):
        rel_dir = Path(dirpath).relative_to(src_root)
        for dname in sorted(dirnames):
            if dname in exclude_names:
                continue
            full_d = Path(dirpath) / dname
            if full_d.is_symlink():
                target = os.readlink(full_d)
                if not os.path.isabs(target):
                    entries.append({
                        'relpath': (Path(rel_prefix) / rel_dir / dname).as_posix(),
                        'kind': 'symlink',
                        'linkname': target,
                    })
    return entries


def is_elf_executable(path: Path) -> bool:
    if not path.is_file() or path.is_symlink() or not os.access(path, os.X_OK):
        return False
    if path.suffix in {'.so', '.sh', '.py', '.cmake', '.png', '.txt', '.json'}:
        return False
    with path.open('rb') as f:
        return f.read(4) == b'\x7fELF'


def build_relocatable_executables(
    source_entries, root: Path, openvino_runtime: Path, jobs: int, out_bin_dir: Path
):
    """Compile cod_vision in an isolated /tmp workspace with $ORIGIN RPATH and -ffile-prefix-map."""
    ov_cmake = openvino_runtime / 'cmake'
    if not (ov_cmake / 'OpenVINOConfig.cmake').is_file():
        raise FileNotFoundError(f'OpenVINOConfig.cmake not found under {ov_cmake}')

    ceres_found = any(
        Path(p).is_file()
        for p in (
            '/usr/local/lib/cmake/Ceres/CeresConfig.cmake',
            '/usr/lib/x86_64-linux-gnu/cmake/Ceres/CeresConfig.cmake',
            '/usr/lib/cmake/Ceres/CeresConfig.cmake',
            '/usr/share/cmake/Ceres/CeresConfig.cmake',
        )
    )
    if not ceres_found:
        raise RuntimeError(
            'Ceres Solver is required to build all 28 executables (including auto_buff / standard_mpc).'
        )

    rel_rpath = ':'.join([
        '$ORIGIN/../../io/hikrobot/lib/amd64',
        '$ORIGIN/../../io/mindvision/lib/amd64',
        '$ORIGIN/../../bundled_runtime/openvino/runtime/lib/intel64',
        '$ORIGIN/../../bundled_runtime/openvino/runtime/3rdparty/tbb/lib',
        '$ORIGIN/../../bundled_runtime/mvs/lib/64',
    ])

    with tempfile.TemporaryDirectory(prefix='cod_vision_reloc_') as tmp_str:
        tmp_root = Path(tmp_str)
        staged_src = tmp_root / 'src'
        build_dir = tmp_root / 'build'

        for entry in source_entries:
            rel = entry['relpath']
            if rel.startswith('assets/') or entry['kind'] != 'file':
                continue
            dst = staged_src / rel
            dst.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(entry['path'], dst)

        prefix_flags = f'-ffile-prefix-map={staged_src}=. -ffile-prefix-map={tmp_root}=.'
        cmake_cmd = [
            'cmake',
            '-S', str(staged_src),
            '-B', str(build_dir),
            '-DCMAKE_BUILD_TYPE=Release',
            '-DSP_BUILD_HARDWARE=ON',
            '-DSP_BUILD_BUFF=ON',
            f'-DOpenVINO_DIR={ov_cmake}',
            '-DCMAKE_BUILD_WITH_INSTALL_RPATH=ON',
            f'-DCMAKE_INSTALL_RPATH={rel_rpath}',
            f'-DCMAKE_CXX_FLAGS={prefix_flags}',
            f'-DCMAKE_C_FLAGS={prefix_flags}',
        ]
        subprocess.run(cmake_cmd, check=True)
        subprocess.run(['cmake', '--build', str(build_dir), f'-j{jobs}'], check=True)

        out_bin_dir.mkdir(parents=True, exist_ok=True)
        built_names = []
        for candidate in sorted(build_dir.iterdir(), key=lambda p: p.name):
            if is_elf_executable(candidate):
                dst_bin = out_bin_dir / candidate.name
                shutil.copy2(candidate, dst_bin)
                dst_bin.chmod(0o755)
                built_names.append(candidate.name)

        if sorted(built_names) != EXPECTED_PREBUILT_EXECUTABLES:
            missing = sorted(set(EXPECTED_PREBUILT_EXECUTABLES) - set(built_names))
            extra = sorted(set(built_names) - set(EXPECTED_PREBUILT_EXECUTABLES))
            raise RuntimeError(
                f'Prebuilt executable set mismatch (expected {len(EXPECTED_PREBUILT_EXECUTABLES)}, '
                f'got {len(built_names)}): missing={missing}, extra={extra}'
            )
        return built_names


def _cmd_first_line(cmd):
    try:
        return subprocess.check_output(cmd, stderr=subprocess.STDOUT, text=True).splitlines()[0].strip()
    except Exception:
        return 'unknown'


def _dpkg_versions(packages):
    versions = {}
    try:
        out = subprocess.check_output(
            ['dpkg-query', '-W', '-f=${Package}\t${Version}\n', *packages],
            stderr=subprocess.DEVNULL, text=True,
        )
        for line in out.splitlines():
            if '\t' in line:
                pkg, ver = line.split('\t', 1)
                versions[pkg] = ver
    except Exception:
        pass
    return versions


def deterministic_build_timestamp(
    full_sha: str, repo_root: Path = ROOT, fallback_epoch: int = DEFAULT_EPOCH
) -> str:
    if full_sha and full_sha != 'unknown' and (repo_root / '.git').exists():
        res = subprocess.run(
            ['git', 'show', '-s', '--format=%cI', full_sha],
            cwd=repo_root, text=True, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
        )
        raw = res.stdout.strip()
        if res.returncode == 0 and raw:
            return datetime.fromisoformat(raw).astimezone(timezone.utc).strftime('%Y-%m-%dT%H:%M:%SZ')
    return datetime.fromtimestamp(fallback_epoch, timezone.utc).strftime('%Y-%m-%dT%H:%M:%SZ')


def collect_host_metadata(
    full_sha: str,
    short_sha: str,
    openvino_runtime: Path,
    prebuilt_names,
    repo_root: Path = ROOT,
    commit_timestamp: int | None = None,
):
    os_pretty = 'Ubuntu 24.04 LTS'
    os_rel = Path('/etc/os-release')
    if os_rel.is_file():
        for line in os_rel.read_text(encoding='utf-8', errors='ignore').splitlines():
            if line.startswith('PRETTY_NAME='):
                os_pretty = line.split('=', 1)[1].strip().strip('"')
                break

    ov_version = '2024.6.0'
    ov_ver_file = openvino_runtime / 'version.txt'
    if ov_ver_file.is_file():
        ov_version = ov_ver_file.read_text(encoding='utf-8', errors='ignore').strip()

    dpkg_pkgs = _dpkg_versions([
        'libopencv-dev',
        'libceres-dev',
        'libceres4t64',
        'libyaml-cpp-dev',
        'libyaml-cpp0.8',
        'libfmt-dev',
        'libfmt9',
        'libusb-1.0-0-dev',
        'libusb-1.0-0',
        'libeigen3-dev',
        'libspdlog-dev',
        'nlohmann-json3-dev',
    ])

    built_at_utc = deterministic_build_timestamp(
        full_sha,
        repo_root=repo_root,
        fallback_epoch=DEFAULT_EPOCH if commit_timestamp is None else commit_timestamp,
    )

    return {
        'schema': 'cod_vision_build_metadata_v1',
        'edition': 'final-prebuilt-ubuntu24.04-x86_64',
        'source_git_commit': full_sha,
        'source_git_short_sha': short_sha,
        'built_at_utc': built_at_utc,
        'host_environment': {
            'os_pretty_name': os_pretty,
            'architecture': platform.machine(),
            'kernel': platform.release(),
            'glibc': _cmd_first_line(['ldd', '--version']),
            'compiler': _cmd_first_line(['g++', '--version']),
            'cxx_standard': 'C++17',
            'cxx11_abi': 1,
            'cmake': _cmd_first_line(['cmake', '--version']),
        },
        'bundled_runtime': {
            'openvino_cpp_runtime': ov_version,
            'hikrobot_mvs_runtime': '4.8.1.2',
            'mindvision_sdk': 'io/mindvision/lib/amd64/libMVSDK.so',
        },
        'ubuntu_packages': dpkg_pkgs,
        'prebuilt_executables_count': len(prebuilt_names),
        'prebuilt_executables': list(prebuilt_names),
    }


def render_runtime_environment_md(meta: dict) -> str:
    host = meta['host_environment']
    pkgs = meta['ubuntu_packages']
    ov_ver = meta['bundled_runtime']['openvino_cpp_runtime']
    return f"""# 同环境免编译可执行发行版运行说明（Ubuntu 24.04 x86_64）

> **重要环境限制声明**：本可执行发行版（`final-prebuilt-ubuntu24.04-x86_64`）**仅限在与构建宿主机相同系统环境（{host['os_pretty_name']} {host['architecture']}, GLIBC 2.39, `_GLIBCXX_USE_CXX11_ABI=1`）下直接运行**。该归档的源码提交、分支与标签记录在 `RELEASE_MANIFEST.json` 中。

## 1. 构建宿主机精确环境基线

| 维度 | 精确版本基线 |
|---|---|
| 源码基准提交 | `{meta['source_git_short_sha']}` (`{meta['source_git_commit']}`) |
| 操作系统与架构 | `{host['os_pretty_name']}` / `{host['architecture']}` |
| Linux 内核 | `{host['kernel']}` |
| C 运行库（glibc） | `{host['glibc']}` |
| C++ 编译器与 ABI | `{host['compiler']}` (`{host['cxx_standard']}`, `_GLIBCXX_USE_CXX11_ABI={host['cxx11_abi']}`) |
| 构建工具 | `{host['cmake']}` |
| 内置 OpenVINO C++ Runtime | `{ov_ver}` + oneTBB (`bundled_runtime/openvino/runtime/`) |
| 内置海康机器人 MVS Runtime | `{meta['bundled_runtime']['hikrobot_mvs_runtime']}` (`bundled_runtime/mvs/lib/`) |
| 内置迈德威视 SDK | `io/mindvision/lib/amd64/libMVSDK.so` |

### 目标机系统共享库基线（Ubuntu 24.04 apt 原生包）

本包已内置 OpenVINO、TBB、海康 MVS 与迈德威视运行库，但 28 个预编译可执行程序仍动态链接 Ubuntu 24.04 标准系统库：

| 运行库组件 | 宿主机包版本 |
|---|---|
| OpenCV | `libopencv-dev` / `406t64` (`{pkgs.get('libopencv-dev', '4.6.0+dfsg-13.1ubuntu1')}`) |
| Ceres Solver | `libceres4t64` (`{pkgs.get('libceres4t64', '2.2.0+dfsg-4.1ubuntu2')}`) |
| yaml-cpp | `libyaml-cpp0.8` (`{pkgs.get('libyaml-cpp0.8', '0.8.0+dfsg-6build1')}`) |
| fmt | `libfmt9` (`{pkgs.get('libfmt9', '9.1.0+ds1-2')}`) |
| libusb-1.0 | `libusb-1.0-0` (`{pkgs.get('libusb-1.0-0', '2:1.0.27-1')}`) |

## 2. 全新同系统（Ubuntu 24.04 x86_64）免编译开箱运行步骤

```bash
# 1) 若目标机为裸装 Ubuntu 24.04，先补齐系统基础运行库（无需安装编译器、OpenVINO 或海康 MVS）
sudo apt-get update && sudo apt-get install -y \\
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
"""


def write_deterministic_tar_gz(entries, top_dir: str, archive_path: Path, mtime: int):
    archive_path.parent.mkdir(parents=True, exist_ok=True)
    sorted_entries = sorted(entries, key=lambda e: e['relpath'])
    seen = set()

    with archive_path.open('wb') as raw_f:
        with gzip.GzipFile(filename='', mode='wb', fileobj=raw_f, compresslevel=6, mtime=mtime) as gz_f:
            with tarfile.open(mode='w', fileobj=gz_f, format=tarfile.PAX_FORMAT) as tf:
                for entry in sorted_entries:
                    rel = normalize_relpath(entry['relpath'])
                    arcname = f'{top_dir}/{rel}'
                    if arcname in seen:
                        continue
                    seen.add(arcname)

                    ti = tarfile.TarInfo(name=arcname)
                    ti.uid = 0
                    ti.gid = 0
                    ti.uname = 'root'
                    ti.gname = 'root'
                    ti.mtime = mtime

                    kind = entry['kind']
                    if kind == 'symlink':
                        ti.type = tarfile.SYMTYPE
                        ti.linkname = entry['linkname']
                        ti.mode = 0o777
                        tf.addfile(ti)
                    elif kind == 'bytes':
                        payload = entry['data']
                        ti.type = tarfile.REGTYPE
                        ti.size = len(payload)
                        ti.mode = entry.get('mode', 0o644)
                        tf.addfile(ti, io.BytesIO(payload))
                    elif kind == 'file':
                        payload = entry['path'].read_bytes()
                        ti.type = tarfile.REGTYPE
                        ti.size = len(payload)
                        ti.mode = entry.get('mode', 0o644)
                        tf.addfile(ti, io.BytesIO(payload))

    archive_hash = hashlib.sha256()
    buffer = memoryview(bytearray(1024 * 1024))
    with archive_path.open('rb') as archive:
        while count := archive.readinto(buffer):
            archive_hash.update(buffer[:count])
    digest = archive_hash.hexdigest()
    sha_path = archive_path.with_name(archive_path.name + '.sha256')
    sha_path.write_text(f'{digest}  {archive_path.name}\n', encoding='utf-8')
    return digest


def check_export_location(destination, protected):
    resolved = destination.resolve()
    for path in protected:
        path = path.resolve()
        if resolved.is_relative_to(path) or path.is_relative_to(resolved):
            raise ValueError(f'Export directory overlaps an input or output: {destination}')


def check_export_contents(destination):
    if not destination.exists() or not any(destination.iterdir()):
        return
    if not (destination / '.git').exists():
        raise ValueError(f'Export requires an empty directory or clean Git worktree: {destination}')
    status = subprocess.check_output(
        ['git', '--no-optional-locks', 'status', '--porcelain', '--untracked-files=all', '--ignored=matching'],
        cwd=destination,
    )
    if status:
        raise ValueError(f'Export worktree has local changes or private files: {destination}')


@contextmanager
def lock_export_parent(parent):
    import fcntl

    fd = os.open(parent, os.O_RDONLY | os.O_DIRECTORY)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX)
        yield
    finally:
        os.close(fd)


def export_entries_to_dir(entries, export_dir: Path):
    """Stage all files before replacing the contents of a dedicated export directory."""
    export_dir = export_dir.resolve()
    check_export_location(export_dir, [ROOT, *(e['path'] for e in entries if e['kind'] == 'file')])
    check_export_contents(export_dir)
    export_dir.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='.release-stage-', dir=export_dir.parent) as tmp:
        stage = Path(tmp)
        for entry in sorted(entries, key=lambda e: e['relpath']):
            rel = normalize_relpath(entry['relpath'])
            check_relpath_clean(rel)
            dst = stage / rel
            if rel == '.git' or not dst.resolve().is_relative_to(stage):
                raise ValueError(f'Invalid export path: {rel}')
            dst.parent.mkdir(parents=True, exist_ok=True)
            kind = entry['kind']
            if kind == 'symlink':
                os.symlink(entry['linkname'], dst)
            elif kind == 'bytes':
                dst.write_bytes(entry['data'])
            elif kind == 'file':
                shutil.copyfile(entry['path'], dst)
            else:
                raise ValueError(f'Unknown entry kind: {kind}')
            if kind != 'symlink':
                dst.chmod(entry.get('mode', 0o644))

        with lock_export_parent(export_dir.parent):
            check_export_contents(export_dir)
            if not export_dir.exists():
                stage.rename(export_dir)
                return
            # Keep .git in place, including linked-worktree pointer files.
            backup = Path(tempfile.mkdtemp(prefix='.release-backup-', dir=export_dir.parent))
            installed = []
            try:
                for old in export_dir.iterdir():
                    if old.name != '.git':
                        old.rename(backup / old.name)
                for new in stage.iterdir():
                    target = export_dir / new.name
                    new.rename(target)
                    installed.append(target)
            except BaseException:
                # The backup survives on disk if an external failure interrupts rollback.
                for target in installed:
                    target.rename(stage / target.name)
                for old in backup.iterdir():
                    old.rename(export_dir / old.name)
                backup.rmdir()
                raise
        shutil.rmtree(backup)


def build_prebuilt_entries(
    source_entries,
    root: Path,
    full_sha: str,
    short_sha: str,
    openvino_runtime: Path,
    mvs_lib: Path,
    jobs: int,
    tmp_bin_dir: Path,
):
    if not openvino_runtime.is_dir():
        raise FileNotFoundError(f'OpenVINO runtime directory not found: {openvino_runtime}')
    if not (mvs_lib / '64').is_dir():
        raise FileNotFoundError(f'Hikrobot MVS lib/64 directory not found: {mvs_lib / "64"}')

    prebuilt_names = build_relocatable_executables(
        source_entries, root, openvino_runtime, jobs, tmp_bin_dir
    )

    entries = list(source_entries)
    for bname in prebuilt_names:
        entries.append({
            'relpath': f'prebuilt/ubuntu24.04-x86_64/{bname}',
            'kind': 'file',
            'path': tmp_bin_dir / bname,
            'mode': 0o755,
        })

    version_txt = openvino_runtime / 'version.txt'
    if version_txt.is_file():
        entries.append({
            'relpath': 'bundled_runtime/openvino/runtime/version.txt',
            'kind': 'file',
            'path': version_txt,
            'mode': 0o644,
        })
    for sub in ('cmake', 'include', '3rdparty', 'lib'):
        sub_path = openvino_runtime / sub
        if sub_path.is_dir():
            entries.extend(
                collect_tree_entries(
                    sub_path,
                    f'bundled_runtime/openvino/runtime/{sub}',
                    exclude_names=frozenset({'cache.json'}),
                )
            )

    for sub in ('64', 'CLProtocol'):
        sub_path = mvs_lib / sub
        if sub_path.is_dir():
            entries.extend(
                collect_tree_entries(
                    sub_path,
                    f'bundled_runtime/mvs/lib/{sub}',
                )
            )

    meta = collect_host_metadata(
        full_sha, short_sha, openvino_runtime, prebuilt_names, repo_root=root
    )
    runtime_md = render_runtime_environment_md(meta)

    entries.append({
        'relpath': 'BUILD_METADATA.json',
        'kind': 'bytes',
        'data': (json.dumps(meta, indent=2, ensure_ascii=False) + '\n').encode('utf-8'),
        'mode': 0o644,
    })
    entries.append({
        'relpath': 'RUNTIME_ENVIRONMENT.md',
        'kind': 'bytes',
        'data': runtime_md.encode('utf-8'),
        'mode': 0o644,
    })
    return entries, prebuilt_names


def create_releases(
    mode: str = 'all',
    output_dir: Path = ROOT / 'artifacts/releases',
    export_prebuilt_dir: Path | None = None,
    openvino_runtime: Path = Path('/opt/intel/openvino_2024.6.0/runtime'),
    mvs_lib: Path = Path('/opt/MVS/lib'),
    jobs: int = 4,
    extra_private_tokens=(),
):
    if export_prebuilt_dir is not None:
        check_export_location(export_prebuilt_dir, (ROOT, output_dir, openvino_runtime, mvs_lib))
        check_export_contents(export_prebuilt_dir)
    commit = git_commit_info(ROOT)
    with source_snapshot(ROOT, commit[0]) as (snapshot, tracked):
        return package_snapshot(snapshot, tracked, commit, mode, output_dir, export_prebuilt_dir,
                                openvino_runtime, mvs_lib, jobs, extra_private_tokens)


def package_snapshot(snapshot, tracked, commit, mode, output_dir, export_prebuilt_dir,
                     openvino_runtime, mvs_lib, jobs, extra_private_tokens):
    checker = load_source_checker()
    manifest = json.loads((snapshot / MANIFEST_REL).read_text(encoding='utf-8'))
    integrity = checker.verify_standalone(snapshot, manifest)
    if integrity['status'] != 'PASS':
        raise RuntimeError(
            f'Source manifest check failed: {integrity["unexpected_changes"]}'
        )

    full_sha, short_sha, commit_ts, source_branch, source_tag = commit
    source_entries = collect_source_entries(snapshot, manifest, tracked)
    src_max_bytes, src_max_rel = scan_entries(source_entries, extra_tokens=extra_private_tokens)

    bundles_meta = []
    if mode in ('all', 'source'):
        src_name = f'cod_vision-final-source-{short_sha}.tar.gz'
        src_path = output_dir / src_name
        src_sha256 = write_deterministic_tar_gz(
            source_entries, 'cod_vision-final-source', src_path, commit_ts
        )
        bundles_meta.append({
            'edition': 'source',
            'branch': source_branch,
            'tag': source_tag,
            'filename': src_name,
            'sha256_file': src_name + '.sha256',
            'sha256': src_sha256,
            'size_bytes': src_path.stat().st_size,
            'file_count': sum(1 for e in source_entries if e['kind'] != 'symlink'),
            'symlink_count': sum(1 for e in source_entries if e['kind'] == 'symlink'),
            'max_single_file_bytes': src_max_bytes,
            'max_single_file_relpath': src_max_rel,
        })

    need_prebuilt = mode in ('all', 'prebuilt', 'export-only') or export_prebuilt_dir is not None
    if need_prebuilt:
        with tempfile.TemporaryDirectory(prefix='cod_vision_prebuilt_out_') as tmp_bins:
            prebuilt_entries, prebuilt_names = build_prebuilt_entries(
                source_entries,
                ROOT,
                full_sha,
                short_sha,
                openvino_runtime,
                mvs_lib,
                jobs,
                Path(tmp_bins),
            )
            pre_max_bytes, pre_max_rel = scan_entries(
                prebuilt_entries, extra_tokens=extra_private_tokens
            )

            if export_prebuilt_dir is not None:
                export_entries_to_dir(prebuilt_entries, export_prebuilt_dir)

            if mode in ('all', 'prebuilt'):
                pre_name = f'cod_vision-final-prebuilt-ubuntu24.04-x86_64-{short_sha}.tar.gz'
                pre_path = output_dir / pre_name
                pre_sha256 = write_deterministic_tar_gz(
                    prebuilt_entries,
                    'cod_vision-final-prebuilt-ubuntu24.04-x86_64',
                    pre_path,
                    commit_ts,
                )
                bundles_meta.append({
                    'edition': 'prebuilt-ubuntu24.04-x86_64',
                    'branch': source_branch,
                    'tag': source_tag,
                    'filename': pre_name,
                    'sha256_file': pre_name + '.sha256',
                    'sha256': pre_sha256,
                    'size_bytes': pre_path.stat().st_size,
                    'file_count': sum(1 for e in prebuilt_entries if e['kind'] != 'symlink'),
                    'symlink_count': sum(1 for e in prebuilt_entries if e['kind'] == 'symlink'),
                    'prebuilt_executables_count': len(prebuilt_names),
                    'prebuilt_executables': prebuilt_names,
                    'max_single_file_bytes': pre_max_bytes,
                    'max_single_file_relpath': pre_max_rel,
                })

    release_manifest = {
        'schema': 'cod_vision_release_manifest_v1',
        'git_commit': full_sha,
        'git_short_sha': short_sha,
        'source_manifest_files_verified': integrity['files_checked'],
        'privacy_scan': 'PASS',
        'github_file_size_limit_bytes': MAX_FILE_BYTES,
        'size_limit_pass': True,
        'bundles': bundles_meta,
    }
    if export_prebuilt_dir is not None:
        release_manifest['exported_prebuilt_dir'] = str(export_prebuilt_dir)

    if mode != 'export-only':
        output_dir.mkdir(parents=True, exist_ok=True)
        (output_dir / 'RELEASE_MANIFEST.json').write_text(
            json.dumps(release_manifest, indent=2) + '\n', encoding='utf-8'
        )
    return release_manifest


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        '--mode', choices=['all', 'source', 'prebuilt'], default=None,
        help='Which release edition(s) to package (default: all, or export-only if --export-prebuilt-dir is set alone)',
    )
    parser.add_argument(
        '--output-dir', type=Path, default=ROOT / 'artifacts/releases',
        help='Directory for generated .tar.gz, .sha256, and RELEASE_MANIFEST.json (default: artifacts/releases)',
    )
    parser.add_argument(
        '--export-prebuilt-dir', type=Path, default=None,
        help='Export full final-prebuilt-ubuntu24.04-x86_64 tree to this directory (e.g. temporary git worktree)',
    )
    parser.add_argument(
        '--openvino-runtime', type=Path, default=Path('/opt/intel/openvino_2024.6.0/runtime'),
        help='Path to local OpenVINO runtime directory',
    )
    parser.add_argument(
        '--mvs-lib', type=Path, default=Path('/opt/MVS/lib'),
        help='Path to local Hikrobot MVS lib directory',
    )
    parser.add_argument(
        '--jobs', type=int, default=min(os.cpu_count() or 4, 8),
        help='Parallel build jobs for relocatable prebuilt binaries',
    )
    parser.add_argument(
        '--private-patterns', type=Path,
        help='Optional JSON list of extra private strings to forbid during scan',
    )
    args = parser.parse_args(argv)
    effective_mode = args.mode
    if effective_mode is None:
        effective_mode = 'export-only' if args.export_prebuilt_dir is not None else 'all'

    extra_tokens = json.loads(args.private_patterns.read_text(encoding='utf-8')) if args.private_patterns else []

    result = create_releases(
        mode=effective_mode,
        output_dir=args.output_dir.resolve(),
        export_prebuilt_dir=args.export_prebuilt_dir.resolve() if args.export_prebuilt_dir else None,
        openvino_runtime=args.openvino_runtime,
        mvs_lib=args.mvs_lib,
        jobs=max(1, args.jobs),
        extra_private_tokens=extra_tokens,
    )
    print(json.dumps(result, indent=2))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
