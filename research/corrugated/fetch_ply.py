"""Extract indexed PLYs from local Git tags or fetch a missing batch from origin."""
import argparse
import csv
import hashlib
from pathlib import Path
import subprocess

base = Path(__file__).resolve().parent


def table(name, key):
    with (base / 'history' / name).open(encoding='utf8') as stream:
        return {row[key]: row for row in csv.DictReader(stream)}


def git(*args):
    return subprocess.check_output(['git', '-C', str(base), *args])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('ids', nargs='+')
    parser.add_argument('--out', type=Path, default=Path('wave_download'))
    args = parser.parse_args()
    records = table('index.csv', 'id')
    tags = table('tags.csv', 'tag')
    for number in args.ids:
        if number not in records:
            parser.error(f'Unknown ID {number}')
        row = records[number]
        tag = row['tag']
        commit = tags[tag]['commit']
        ref = 'refs/tags/' + tag
        if not git('tag', '--list', tag).strip():
            git('fetch', '--no-tags', 'origin', ref + ':' + ref)
        if git('rev-parse', ref).decode().strip() != commit:
            raise ValueError(f'Unexpected tag {tag}')
        data = git('cat-file', 'blob', commit + ':' + row['path'])
        if hashlib.sha256(data).hexdigest() != row['sha256_ply']:
            raise ValueError(f'Hash mismatch {number}')
        args.out.mkdir(exist_ok=True, parents=True)
        target = args.out / (number + '_result.ply')
        with target.open('xb') as stream:
            stream.write(data)
        print(target)


if __name__ == '__main__':
    main()
