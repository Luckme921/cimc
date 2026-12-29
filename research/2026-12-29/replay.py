"""Replay only the local SDK executables. No ROS, camera or robot connection."""
import argparse
import csv
import hashlib
import lzma
from pathlib import Path
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]


def table(filename, key):
    with (HERE / filename).open(encoding='utf-8', newline='') as stream:
        return {row[key]: row for row in csv.DictReader(stream)}


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def replay(row, cloud, dest):
    prefix = HERE / row['prefix']
    binary = ('x86_weld_seam_test/install/bin/weld_seam_extractor' if row['group'] == 'wave'
              else 'gooseneck_weld/install/bin/gooseneck_weld_extractor')
    key = row['id']
    args = [ROOT / binary, cloud, dest, key]
    for line in prefix.with_name(key+'_settings.conf').read_text().splitlines():
        if line and not line.startswith('#'):
            args.extend(['--set', line])
    result = subprocess.run(args, text=True, capture_output=True, timeout=60)
    output = result.stdout + result.stderr
    (dest / (key+'.log')).write_text(output)
    new = dest / (key+'_features.csv')
    if row['status'] == 'rejected':
        signature = {'reference_planes': 'Expected two parallel upright faces and a base face',
                     'missing_left_vertical': '左竖缝无实测点'}[row['reason']]
        if result.returncode != 1 or new.exists() or signature not in output:
            raise RuntimeError(f'{key}: unexpected failure type or unexpected path')
        print(key, 'expected rejection:', row['reason'])
        return
    if result.returncode:
        raise RuntimeError(output[-700:])
    for ext in ('_features.csv', '_feature_points.ply'):
        if digest(dest / (key+ext)) != digest(prefix.with_name(key+ext)):
            raise ValueError(key+' differs: '+ext)
    if digest(dest / (key+'_result.ply')) != row['result_sha256']:
        raise ValueError(key+' differs: result PLY')
    print(key, 'identical CSV, target PLY and result PLY')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', nargs='*', help='IDs from runs.csv. Default: all bundled inputs')
    parser.add_argument('--input-dir', type=Path, help='External original PLY directory')
    parser.add_argument('--output', type=Path, help='New directory to keep results')
    args = parser.parse_args()
    sources = table('inputs.csv', 'input')
    runs = table('runs.csv', 'id')
    selected = args.runs or [k for k, r in runs.items() if args.input_dir or
                             sources[r['input']]['included'] == 'yes']
    if args.output:
        args.output.mkdir(parents=True, exist_ok=False)
    with tempfile.TemporaryDirectory() as tmp:
        for key in selected:
            name = runs[key]['input']
            cloud = (args.input_dir or Path(tmp)) / name
            if not args.input_dir and not cloud.exists():
                cloud.write_bytes(lzma.decompress((HERE / 'inputs' / (name+'.xz')).read_bytes()))
            if digest(cloud) != sources[name]['sha256']:
                raise ValueError(f'Input SHA-256 mismatch: {name}')
            replay(runs[key], cloud, args.output or Path(tmp))
    print('Verified', len(selected), 'runs')


if __name__ == '__main__':
    main()
