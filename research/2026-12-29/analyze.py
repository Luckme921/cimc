"""Read runs.csv and raw SDK rows, validate mapping, summarize by input and run."""
from collections import Counter, defaultdict
import csv
from pathlib import Path
from statistics import mean, median, stdev
import math

HERE = Path(__file__).resolve().parent


def load(path):
    with path.open(newline='', encoding='utf-8') as stream:
        return list(csv.DictReader(stream))


def export(name, records):
    with (HERE / name).open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, records[0].keys(), lineterminator='\n')
        writer.writeheader()
        writer.writerows(records)


def main():
    inputs = load(HERE / 'inputs.csv')
    runs = load(HERE / 'runs.csv')
    targets = load(HERE / 'targets.csv')
    assert len({r['sha256'] for r in inputs}) == len(inputs)
    assert {r['input'] for r in runs} == {r['input'] for r in inputs}
    assert len({r['id'] for r in runs}) == len(runs)
    assert len(targets) == sum(int(r['poses']) for r in runs)
    groups, pairs = defaultdict(list), defaultdict(dict)
    for r in runs:
        group, key = r['group'], r['id']
        groups[group].append(r)
        if group not in ('modes', 'wave'):
            assert r['mode'] == 'dual_groove'
            assert r['slot'] not in pairs[r['input']]
            pairs[r['input']][r['slot']] = r
        rows = [p for p in targets if p['id'] == key]
        assert len(rows) == int(r['poses'])
        assert sum(int(p['weld_enabled']) for p in rows) == int(r['weld_targets'])
        src = HERE / r['prefix']
        assert src.with_suffix('.log').is_file()
        assert src.with_name(key+'_settings.conf').is_file()
        if r['status'] == 'ok':
            detail = load(src.with_name(key+'_features.csv'))
            assert len(detail) == len(rows) > 0
            for i, (a, b) in enumerate(zip(detail, rows)):
                assert int(a['order']) == i == int(b['P'])-1
                assert all(v == a.get(k, '') for k, v in b.items() if k not in ('P', 'id'))
                assert abs(math.sqrt(sum(float(b['q'+k])**2 for k in 'wxyz'))-1) < 1e-5
            assert float(r['sdk_ms']) > 0
        else:
            assert r['status'] == 'rejected' and r['reason'] and not rows and not r['sdk_ms']
    paired = []
    for name, by_slot in pairs.items():
        a, b = by_slot['1'], by_slot['2']
        assert a['group'] == b['group']
        paired.append(dict(input=name, group=a['group'], outer_id=a['id'], inner_id=b['id'],
                           outer_result=a['reason'] or 'ok', inner_result=b['reason'] or 'ok',
                           outer_ms=a['sdk_ms'], inner_ms=b['sdk_ms']))
    export('paired.csv', paired)
    summary = []
    for group, group_runs in groups.items():
        times = [float(r['sdk_ms']) for r in group_runs if r['status'] == 'ok']
        counts = Counter(r['reason'] for r in group_runs)
        summary.append(dict(group=group, frames=len({r['input'] for r in group_runs}),
                            attempts=len(group_runs), ok=len(times), rejected=len(group_runs)-len(times),
                            missing_left_vertical=counts['missing_left_vertical'],
                            reference_planes=counts['reference_planes'],
                            median_ms=round(median(times), 5) if times else '',
                            mean_ms=round(mean(times), 5) if times else '',
                            sd_ms=round(stdev(times), 5) if len(times)>1 else '',
                            min_ms=min(times, default=''), max_ms=max(times, default='')))
    export('summary.csv', summary)
    print(len(inputs), 'inputs,', len(runs), 'runs,', len(targets), 'poses,', len(paired), 'paired frames')


if __name__ == '__main__':
    main()
