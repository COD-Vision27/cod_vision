#!/usr/bin/env python3
"""Verify the reviewed current Planner workspace; never refresh hashes implicitly."""
import argparse
import hashlib
import json
from pathlib import Path

SP_ROOT = Path(__file__).resolve().parents[1]
ROOT = SP_ROOT.parent
MANIFEST = SP_ROOT / 'docs/source-manifest.json'


def verify(root, manifest):
    if manifest.get('schema') != 'sp_planner_source_manifest_v1' or not manifest.get('files'):
        raise ValueError('Unsupported or empty source manifest')
    changed = []
    for name, digest in manifest['files'].items():
        path = root / name
        if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest() != digest:
            changed.append(name)
    return {'status': 'FAIL' if changed else 'PASS', 'files_checked': len(manifest['files']),
            'unexpected_changes': changed}


def verify_standalone(sp_root, manifest):
    if manifest.get('schema') != 'sp_planner_source_manifest_v1' or not manifest.get('files'):
        raise ValueError('Unsupported or empty source manifest')
    prefix = 'sp_vision_25/'
    has_prefixed = any(name.startswith(prefix) for name in manifest['files'])
    scoped = (
        {name: digest for name, digest in manifest['files'].items() if name.startswith(prefix)}
        if has_prefixed
        else dict(manifest['files'])
    )
    if not scoped:
        raise ValueError('No entries found in source manifest')
    changed = []
    for name, digest in sorted(scoped.items()):
        rel = name[len(prefix):] if (has_prefixed and name.startswith(prefix)) else name
        path = sp_root / rel
        if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest() != digest:
            changed.append(name)
    return {
        'status': 'FAIL' if changed else 'PASS',
        'mode': 'standalone',
        'files_checked': len(scoped),
        'unexpected_changes': changed,
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        '--standalone', action='store_true',
        help='Verify sp_vision entries against the local project root directory')
    args = parser.parse_args(argv)
    manifest_data = json.loads(MANIFEST.read_text(encoding='utf-8'))
    is_root_standalone = SP_ROOT.name != 'sp_vision_25' or not (ROOT / 'sp_vision_25').is_dir()
    if args.standalone or is_root_standalone:
        result = verify_standalone(SP_ROOT, manifest_data)
        print(json.dumps(result, indent=2))
        return result['status'] != 'PASS'

    result = verify(ROOT, manifest_data)
    output = ROOT / 'artifacts/tuned_source_integrity.json'
    output.parent.mkdir(exist_ok=True)
    output.write_text(json.dumps(result, indent=2) + '\n', encoding='utf-8')
    print(json.dumps(result, indent=2))
    return result['status'] != 'PASS'


if __name__ == '__main__':
    raise SystemExit(main())
