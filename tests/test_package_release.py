"""Unit tests for dual-edition release packager, privacy/size gates, and script CLI behavior."""
import importlib.util
import json
from pathlib import Path
import subprocess
import tarfile
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]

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

            # Export to a simulated git worktree with a .git pointer file + stale file
            wt = tmp_path / 'worktree'
            wt.mkdir()
            (wt / '.git').write_text('gitdir: /tmp/fake.git\n', encoding='utf-8')
            (wt / 'stale.txt').write_text('old', encoding='utf-8')
            pkg.export_entries_to_dir(entries, wt)
            self.assertTrue((wt / '.git').is_file())
            self.assertFalse((wt / 'stale.txt').exists())
            self.assertTrue((wt / 'scripts/sp_run.sh').is_file())
            self.assertTrue((wt / 'bundled_runtime/mvs/lib/64/libDemo.so').is_symlink())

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

    def test_expected_prebuilt_executables_count_is_28(self):
        self.assertEqual(len(pkg.EXPECTED_PREBUILT_EXECUTABLES), 28)
        self.assertIn('standard_mpc', pkg.EXPECTED_PREBUILT_EXECUTABLES)
        self.assertIn('tracking_test', pkg.EXPECTED_PREBUILT_EXECUTABLES)
        self.assertIn('main_logic_test', pkg.EXPECTED_PREBUILT_EXECUTABLES)
        self.assertIn('gimbal_serial_test', pkg.EXPECTED_PREBUILT_EXECUTABLES)


if __name__ == '__main__':
    unittest.main()
