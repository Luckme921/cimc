"""Offline archive consistency check. No ROS or hardware dependencies."""
import csv
import hashlib
import statistics
from pathlib import Path

base = Path(__file__).resolve().parent


def read(name):
    with (base / name).open(encoding='utf-8', newline='') as stream:
        return list(csv.DictReader(stream))


def unique(rows, key):
    values = [r[key] for r in rows if r[key]]
    if len(values) != len(set(values)):
        raise ValueError(f'Duplicate {key}')


for line in (base / 'SHA256SUMS').read_text().splitlines():
    digest, name = line.split('  ', 1)
    if hashlib.sha256((base / name).read_bytes()).hexdigest() != digest:
        raise ValueError(name)

runs = read('runs.csv')
events = read('events.csv')
inputs = read('inputs.csv')
unique(events, 'event')
unique(inputs, 'input')
for field in ('run', 'finish_event', 'result_id', 'camera_event',
              'abb_start', 'abb_finish', 'ack_event'):
    unique(runs, field)
sources = {r['file'] for r in read('sources.csv')}
timestamps = {r['event']: float(r['time_unix']) for r in events}
if {key.rsplit(':', 1)[0] for key in timestamps} != sources:
    raise ValueError('Source mismatch')
index = {r['id']: r for r in read('../history/index.csv')}
for row in runs:
    times = [timestamps[row[field]] for field in
             ('abb_start', 'camera_event', 'run', 'finish_event', 'abb_finish', 'ack_event')
             if row[field]]
    if times != sorted(times):
        raise ValueError(row['run'])
    if row['result_id']:
        record = index[row['result_id']]
        if record['points'] != row['path'] or record['result_name'] != (
                'weld_seam_' + Path(row['input']).stem + '_result.ply'):
            raise ValueError(row['result_id'])
for row in inputs:
    if sum(r['input'] == row['input'] for r in runs) != int(row['attempts']):
        raise ValueError(row['input'])
for row in read('preview.csv'):
    item = index[row['id']]
    log = (base / 'preview' / (row['id'] + '.log')).read_text()
    if item['result_name'] not in log:
        raise ValueError(row['id'])
for key, state, value in [('outcome', 'ok', 'sdk_ms'), ('abb_outcome', 'sent', 'abb_ms')]:
    sample = [float(r[value]) for r in runs if r[key] == state]
    print(value, len(sample), statistics.median(sample),
          round(statistics.quantiles(sample, n=100, method='inclusive')[94], 3))
print('OK', len(runs), len(events))
