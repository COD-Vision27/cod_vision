"""Unit tests for dual-edition release packager, privacy/size gates, and script CLI behavior."""
from contextlib import contextmanager
from datetime import datetime, timezone
import hashlib
import importlib.util
import json
import multiprocessing
import os
from pathlib import Path
import subprocess
import tarfile
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]


def git(repo, *args):
    return subprocess.check_output(['git', '-c', 'user.name=Test', '-c', 'user.email=test@example.invalid',
                                    *args], cwd=repo, text=True).strip()


pkg_spec = importlib.util.spec_from_file_location(
    'package_release', ROOT / 'tools/package_release.py'
)
pkg = importlib.util.module_from_spec(pkg_spec)
pkg_spec.loader.exec_module(pkg)


class PackageReleaseTests(unittest.TestCase):
    def test_privacy_and_size_gates(self):
        # 1. Personal home path in ELF bytes must be blocked
        synthetic_home = ('/' + 'home' + '/builder/cod_vision/lib').encode('utf-8')
        with self.assertRaises(pkg.PrivacyViolationError):
            pkg.scan_entries([{
                'relpath': 'prebuilt/ubuntu24.04-x86_64/main_logic_test',
                'kind': 'bytes',
                'data': b'\x7fELF\x02\x01\x01\x00RUNPATH=' + synthetic_home + b'\x00',
            }])

        # 2. Forbidden *.local.yaml must be blocked
        with self.assertRaises(pkg.PrivacyViolationError):
            pkg.scan_entries([{
                'relpath': 'configs/standard3.local.yaml',
                'kind': 'bytes',
                'data': b'device: CPU\n',
            }])

        # 3. Private key header must be blocked (dynamically constructed)
        synthetic_key = b'-----BEGIN ' + b'OPENSSH PRIVATE KEY-----\nabc\n'
        with self.assertRaises(pkg.PrivacyViolationError):
            pkg.scan_entries([{
                'relpath': 'configs/id_ed25519',
                'kind': 'bytes',
                'data': synthetic_key,
            }])

        # 4. Concrete USB serial by-id path must be blocked (constructed dynamically)
        synthetic_serial = (b'port: /dev/serial/' + b'by-id/usb-SyntheticVendor_12345-if00\n')
        with self.assertRaises(pkg.PrivacyViolationError):
            pkg.scan_entries([{
                'relpath': 'configs/custom.yaml',
                'kind': 'bytes',
                'data': synthetic_serial,
            }])

        # 5. Private RFC1918 IP in script/config must be blocked (constructed dynamically)
        synthetic_ip = ('HOST="op@' + '10.42.' + '0.10"\n').encode('utf-8')
        with self.assertRaises(pkg.PrivacyViolationError):
            pkg.scan_entries([{
                'relpath': 'scripts/custom.sh',
                'kind': 'bytes',
                'data': synthetic_ip,
            }])

        # 6. Oversized file >= 95 MiB must be blocked (GitHub 100 MiB safety gate)
        with tempfile.TemporaryDirectory() as tmp:
            oversized = Path(tmp) / 'huge.bin'
            with oversized.open('wb') as f:
                f.seek(pkg.MAX_FILE_BYTES)
                f.write(b'\x00')
            with self.assertRaises(pkg.SizeLimitError):
                pkg.scan_entries([{
                    'relpath': 'assets/huge.bin',
                    'kind': 'file',
                    'path': oversized,
                }])

        # 7. Clean $ORIGIN ELF and clean placeholder config must pass
        max_b, max_r = pkg.scan_entries([
            {
                'relpath': 'configs/standard3.yaml',
                'kind': 'bytes',
                'data': b'port: /dev/serial/by-id/REPLACE_WITH_ACTUAL_CONTROLLER\n',
            },
            {
                'relpath': 'prebuilt/ubuntu24.04-x86_64/demo_bin',
                'kind': 'bytes',
                'data': b'\x7fELF\x02\x01\x01\x00$ORIGIN/../../bundled_runtime/mvs/lib/64\x00',
            },
        ])
        self.assertGreater(max_b, 0)
        self.assertIn(max_r, {'configs/standard3.yaml', 'prebuilt/ubuntu24.04-x86_64/demo_bin'})

    def test_deterministic_tar_and_worktree_export_preserves_dot_git(self):
        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            entries = [
                {
                    'relpath': 'scripts/sp_run.sh',
                    'kind': 'bytes',
                    'data': b'#!/usr/bin/env bash\necho ok\n',
                    'mode': 0o755,
                },
                {
                    'relpath': 'RUNTIME_ENVIRONMENT.md',
                    'kind': 'bytes',
                    'data': b'# Runtime\n',
                    'mode': 0o644,
                },
                {
                    'relpath': 'bundled_runtime/mvs/lib/64/libDemo.so',
                    'kind': 'symlink',
                    'linkname': 'libDemo.so.1',
                },
            ]
            pkg.scan_entries(entries)

            tar1 = tmp_path / 'a.tar.gz'
            tar2 = tmp_path / 'b.tar.gz'
            sha1 = pkg.write_deterministic_tar_gz(entries, 'cod_vision-test', tar1, mtime=1700000000)
            sha2 = pkg.write_deterministic_tar_gz(list(reversed(entries)), 'cod_vision-test', tar2, mtime=1700000000)
            self.assertEqual(sha1, sha2)

            with tarfile.open(tar1, 'r:gz') as tf:
                members = {m.name: m for m in tf.getmembers()}
                self.assertIn('cod_vision-test/scripts/sp_run.sh', members)
                self.assertIn('cod_vision-test/RUNTIME_ENVIRONMENT.md', members)
                self.assertIn('cod_vision-test/bundled_runtime/mvs/lib/64/libDemo.so', members)
                self.assertEqual(members['cod_vision-test/scripts/sp_run.sh'].mode, 0o755)
                self.assertTrue(members['cod_vision-test/bundled_runtime/mvs/lib/64/libDemo.so'].issym())

            self.assertEqual(sha1, hashlib.sha256(tar1.read_bytes()).hexdigest())
            self.assertEqual(tar1.with_name('a.tar.gz.sha256').read_text(), f'{sha1}  a.tar.gz\n')
            seed = tmp_path / 'seed'
            seed.mkdir()
            git(seed, 'init', '-q')
            (seed / 'stale.txt').write_text('old')
            git(seed, 'add', 'stale.txt')
            git(seed, 'commit', '-qm', 'initial')
            wt = tmp_path / 'worktree'
            git(seed, 'worktree', 'add', '-q', '--detach', str(wt))
            git_pointer = (wt / '.git').read_bytes()
            with self.assertRaises(FileNotFoundError):
                pkg.export_entries_to_dir([{'kind': 'file', 'relpath': 'missing',
                                            'path': tmp_path / 'missing'}], wt)
            self.assertEqual((wt / 'stale.txt').read_text(), 'old')
            pkg.export_entries_to_dir(entries, wt)
            self.assertEqual((wt / '.git').read_bytes(), git_pointer)
            self.assertTrue((wt / '.git').is_file())
            self.assertFalse((wt / 'stale.txt').exists())
            self.assertTrue((wt / 'scripts/sp_run.sh').is_file())
            self.assertTrue((wt / 'bundled_runtime/mvs/lib/64/libDemo.so').is_symlink())

    def test_export_refuses_source_overlap_and_preserves_drafts(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / 'source'
            root.mkdir()
            source = root / 'draft.txt'
            source.write_text('original draft')
            entries = [{'kind': 'file', 'relpath': 'draft.txt', 'path': source}]
            with patch.object(pkg, 'ROOT', root):
                for dest in (root, root.parent, root / 'nested'):
                    with self.subTest(dest=dest), self.assertRaises(ValueError):
                        pkg.export_entries_to_dir(entries, dest)
            self.assertEqual(source.read_text(), 'original draft')
            target = root.parent / 'published'
            pkg.export_entries_to_dir(entries, target)
            self.assertEqual((target / 'draft.txt').read_text(), 'original draft')
            with self.assertRaisesRegex(ValueError, 'empty directory'):
                pkg.export_entries_to_dir(entries, target)
            git(target, 'init', '-q')
            with self.assertRaisesRegex(ValueError, 'local changes'):
                pkg.export_entries_to_dir(entries, target)

    def test_export_restores_clean_worktree_if_installation_fails(self):
        with tempfile.TemporaryDirectory() as tmp:
            target = Path(tmp) / 'checkout'
            target.mkdir()
            git(target, 'init', '-q')
            (target / 'old').write_text('keep this')
            git(target, 'add', 'old')
            git(target, 'commit', '-qm', 'fixture')
            rename = Path.rename

            def fail_second_install(path, destination):
                if path.name == 'b' and destination == target / 'b':
                    raise OSError('temporary write failure')
                return rename(path, destination)

            entries = [{'kind': 'bytes', 'relpath': name, 'data': b'new'} for name in ('a', 'b')]
            with patch.object(Path, 'rename', fail_second_install), self.assertRaises(OSError):
                pkg.export_entries_to_dir(entries, target)
            self.assertEqual((target / 'old').read_text(), 'keep this')
            self.assertEqual(git(target, 'status', '--porcelain'), '')

    def test_two_exports_install_one_complete_result(self):
        context = multiprocessing.get_context('fork')
        ready = context.Barrier(2)
        outcomes = context.Queue()
        acquire = pkg.lock_export_parent

        @contextmanager
        def simultaneous_install(parent):
            ready.wait(timeout=8)
            with acquire(parent):
                yield

        def publish(target, edition):
            entries = [{'kind': 'bytes', 'relpath': f'part-{i}', 'data': edition}
                       for i in range(5)]
            try:
                with patch.object(pkg, 'lock_export_parent', simultaneous_install):
                    pkg.export_entries_to_dir(entries, target)
            except ValueError as error:
                if 'local changes' not in str(error):
                    raise
                outcomes.put(None)
            else:
                outcomes.put(edition)

        with tempfile.TemporaryDirectory() as tmp:
            target = Path(tmp) / 'checkout'
            target.mkdir()
            git(target, 'init', '-q')
            (target / 'old').write_text('old')
            git(target, 'add', 'old')
            git(target, 'commit', '-qm', 'fixture')
            processes = [context.Process(target=publish, args=(target, edition))
                         for edition in (b'first', b'second')]
            for process in processes:
                process.start()
            try:
                for process in processes:
                    process.join(timeout=10)
                    self.assertEqual(process.exitcode, 0)
                results = [outcomes.get(timeout=2) for _ in processes]
                self.assertEqual(results.count(None), 1)
                winner = next(edition for edition in results if edition is not None)
                self.assertFalse((target / 'old').exists())
                self.assertEqual([p.read_bytes() for p in target.glob('part-*')], [winner] * 5)
                self.assertEqual(set(Path(tmp).iterdir()), {target})
            finally:
                for process in processes:
                    if process.is_alive():
                        process.terminate()
                        process.join()

    def test_git_source_archives_are_pinned_to_the_commit(self):
        checker = pkg.load_source_checker()
        with tempfile.TemporaryDirectory() as tmp:
            base = Path(tmp)
            root = base / 'repo'
            root.mkdir()
            (root / 'docs').mkdir()
            (root / 'assets').mkdir()
            (root / 'reviewed.txt').write_bytes(b'committed')
            (root / 'assets' / 'sample').write_bytes(b'asset-1')
            manifest = root / pkg.MANIFEST_REL
            manifest.write_text(json.dumps({
                'schema': 'sp_planner_source_manifest_v1',
                'files': {'reviewed.txt': hashlib.sha256(b'committed').hexdigest()},
            }))
            git(root, 'init', '-q', '-b', 'review/metadata')
            git(root, 'add', '.')
            git(root, 'commit', '-qm', 'fixture')
            git(root, 'tag', 'v.0.2')
            with patch.object(pkg, 'ROOT', root), patch.object(pkg, 'load_source_checker', return_value=checker):
                def package(directory, branch='review/metadata', tag='v.0.2'):
                    # Only the manifest is under test; the second bundle contains fixture bytes.
                    with patch.object(pkg, 'build_prebuilt_entries',
                                      side_effect=lambda entries, *args: (entries, [])):
                        result = pkg.create_releases(mode='all', output_dir=directory)
                    bundle, binary_fixture = result['bundles']
                    for entry in (bundle, binary_fixture):
                        self.assertEqual((entry['branch'], entry['tag']), (branch, tag))
                    with tarfile.open(directory / bundle['filename']) as archive:
                        self.assertEqual(archive.extractfile('cod_vision-final-source/assets/sample').read(),
                                         b'asset-1')
                        self.assertEqual(archive.extractfile('cod_vision-final-source/reviewed.txt').read(),
                                         b'committed')
                    self.assertEqual(result['git_commit'], git(root, 'rev-parse', 'HEAD'))
                    return bundle['sha256']
                before = package(base / 'first')
                git(root, 'checkout', '-q', '--detach')
                self.assertEqual(package(base / 'detached', branch=None), before)
                git(root, 'switch', '-q', 'review/metadata')
                (root / 'assets' / 'sample').write_bytes(b'asset-2')
                git(root, 'add', 'assets/sample')
                (root / 'reviewed.txt').unlink()
                manifest.write_text('{}')
                self.assertEqual(package(base / 'second'), before)
                git(root, 'tag', '-d', 'v.0.2')
                self.assertEqual(package(base / 'untagged', tag=None), before)
                git(root, 'add', '-A')
                git(root, 'commit', '-qm', 'broken manifest')
                with self.assertRaises(ValueError):
                    pkg.create_releases(mode='source', output_dir=base / 'invalid')

    def test_local_source_distribution_without_git(self):
        checker = pkg.load_source_checker()
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / 'repo'
            (root / 'docs').mkdir(parents=True)
            (root / 'sample.txt').write_text('standalone')
            (root / pkg.MANIFEST_REL).write_text(json.dumps({
                'schema': 'sp_planner_source_manifest_v1',
                'files': {'sample.txt': hashlib.sha256(b'standalone').hexdigest()},
            }))
            with patch.object(pkg, 'ROOT', root), patch.object(pkg, 'load_source_checker', return_value=checker):
                result = pkg.create_releases(mode='source', output_dir=Path(tmp) / 'out')
            self.assertEqual(result['git_commit'], 'unknown')
            self.assertIsNone(result['bundles'][0]['branch'])
            self.assertIsNone(result['bundles'][0]['tag'])

    def test_optional_patterns_keep_case_insensitive_matching(self):
        pkg.scan_content_bytes('example.txt', b'Sample DATA', ['', 'other', 'third'])
        with self.assertRaisesRegex(pkg.PrivacyViolationError, 'forbidden private token'):
            pkg.scan_content_bytes('example.txt', b'Sample DATA', ['', 'other', 'dAta'])

    def test_deploy_remote_and_package_release_cli(self):
        deploy_script = ROOT / 'scripts/deploy_remote.sh'
        dry = subprocess.run(
            ['bash', str(deploy_script), 'robot@example.invalid', '~/cod_vision', '--use-prebuilt', '--dry-run'],
            capture_output=True, text=True, check=True,
        )
        self.assertIn('[DRY-RUN]', dry.stdout)
        self.assertIn('tools/package_release.py --mode=prebuilt', dry.stdout)
        self.assertIn('--use-prebuilt', dry.stdout)

        # Remapped shell-expanded $HOME for different remote user
        expanded_local = str(Path.home() / 'cod_vision')
        remapped = subprocess.run(
            ['bash', str(deploy_script), 'other_user@example.invalid', expanded_local, '--dry-run'],
            capture_output=True, text=True, check=True,
        )
        self.assertIn('DEST="$HOME/cod_vision"', remapped.stdout)

        # Wrapper help check
        pkg_help = subprocess.run(
            ['bash', str(ROOT / 'scripts/package_release.sh'), '--help'],
            capture_output=True, text=True, check=True,
        )
        self.assertIn('--export-prebuilt-dir', pkg_help.stdout)

    def test_expected_prebuilt_executables_count_is_29(self):
        self.assertEqual(len(pkg.EXPECTED_PREBUILT_EXECUTABLES), 29)
        self.assertIn('auto_calibrate_camera', pkg.EXPECTED_PREBUILT_EXECUTABLES)
        self.assertIn('standard_mpc', pkg.EXPECTED_PREBUILT_EXECUTABLES)
        self.assertIn('tracking_test', pkg.EXPECTED_PREBUILT_EXECUTABLES)
        self.assertIn('main_logic_test', pkg.EXPECTED_PREBUILT_EXECUTABLES)
        self.assertIn('gimbal_serial_test', pkg.EXPECTED_PREBUILT_EXECUTABLES)

    def test_prebuilt_metadata_timestamp_is_deterministic_across_time(self):
        with tempfile.TemporaryDirectory() as tmp:
            base = Path(tmp)
            repo = base / 'repo'
            repo.mkdir()
            (repo / 'hello.txt').write_text('hello\n', encoding='utf-8')
            git(repo, 'init', '-q')
            git(repo, 'add', 'hello.txt')
            commit_env = {
                **os.environ,
                'GIT_AUTHOR_DATE': '2025-06-01T12:34:56+08:00',
                'GIT_COMMITTER_DATE': '2025-06-01T12:34:56+08:00',
            }
            subprocess.check_call(
                ['git', '-c', 'user.name=Test', '-c', 'user.email=test@example.invalid',
                 'commit', '-qm', 'fixed timestamp commit'],
                cwd=repo, env=commit_env,
            )
            full_sha, short_sha, commit_ts, _, _ = pkg.git_commit_info(repo)

            ov_rt = base / 'ov_runtime'
            ov_rt.mkdir()
            (ov_rt / 'version.txt').write_text('2024.6.0\n', encoding='utf-8')
            mvs_lib = base / 'mvs_lib'
            (mvs_lib / '64').mkdir(parents=True)
            (mvs_lib / '64' / 'libMvDemo.so').write_bytes(b'\x7fELFdemo')

            source_entries = [{
                'relpath': 'hello.txt',
                'kind': 'file',
                'path': repo / 'hello.txt',
                'mode': 0o644,
            }]

            def fake_build_bins(entries, root, openvino_runtime, jobs, out_bin_dir):
                out_bin_dir.mkdir(parents=True, exist_ok=True)
                demo_bin = out_bin_dir / 'standard_mpc'
                demo_bin.write_bytes(b'\x7fELF\x02\x01\x01\x00prebuilt-demo')
                demo_bin.chmod(0o755)
                return ['standard_mpc']

            class FakeDateTime(datetime):
                wall_now = datetime(2026, 1, 1, 0, 0, 1, tzinfo=timezone.utc)

                @classmethod
                def now(cls, tz=None):
                    return cls.wall_now

            shas = []
            built_timestamps = []
            with patch.object(pkg, 'build_relocatable_executables', side_effect=fake_build_bins), \
                 patch.object(pkg, 'datetime', FakeDateTime):
                for idx, wall in enumerate((
                    datetime(2026, 1, 1, 0, 0, 1, tzinfo=timezone.utc),
                    datetime(2027, 7, 15, 23, 59, 59, tzinfo=timezone.utc),
                )):
                    FakeDateTime.wall_now = wall
                    entries, _ = pkg.build_prebuilt_entries(
                        source_entries, repo, full_sha, short_sha,
                        ov_rt, mvs_lib, 1, base / f'bins_{idx}',
                    )
                    meta_entry = next(e for e in entries if e['relpath'] == 'BUILD_METADATA.json')
                    meta = json.loads(meta_entry['data'].decode('utf-8'))
                    built_timestamps.append(meta['built_at_utc'])
                    tar_path = base / f'prebuilt_{idx}.tar.gz'
                    shas.append(
                        pkg.write_deterministic_tar_gz(
                            entries, 'cod_vision-final-prebuilt-ubuntu24.04-x86_64', tar_path, commit_ts
                        )
                    )

            self.assertEqual(built_timestamps, ['2025-06-01T04:34:56Z', '2025-06-01T04:34:56Z'])
            self.assertEqual(shas[0], shas[1])

            # Without git commit metadata, fallback must stay pinned to DEFAULT_EPOCH.
            no_git_dir = base / 'no_git'
            no_git_dir.mkdir()
            no_git_meta = pkg.collect_host_metadata(
                'unknown', 'nogit', ov_rt, ['standard_mpc'], repo_root=no_git_dir
            )
            self.assertEqual(no_git_meta['built_at_utc'], '2023-11-14T22:13:20Z')


if __name__ == '__main__':
    unittest.main()
