"""Offline-only ROI batches: never concatenate paths or publish robot data."""

import csv
import json
import math
from pathlib import Path
import re
import subprocess
import time

try:
    from cimc.weld_algorithm import preview_command
except ModuleNotFoundError:
    from weld_algorithm import preview_command

BOUND_KEYS = tuple(f'roi.{bound}_{axis}' for axis in 'xyz' for bound in ('min', 'max'))


def validate_regions(regions):
    if not isinstance(regions, list) or not 1 <= len(regions) <= 8:
        raise ValueError('多 ROI 须包含 1–8 个区域；请先把编辑框加入区域列表')
    checked, names = [], set()
    for region in regions:
        name = str(region.get('name', ''))
        if not re.fullmatch(r'[A-Za-z][A-Za-z0-9_-]{0,31}', name) or name in names:
            raise ValueError('区域名须唯一，以字母开头，仅含字母、数字、下划线或短横线（最长32字）')
        names.add(name)
        item = {'name': name}
        for key in BOUND_KEYS:
            value = float(region[key])
            if math.isnan(value):
                raise ValueError(f'{name} {key} 不能为 NaN')
            item[key] = format(value, '.12g')
        for axis in 'xyz':
            if float(item[f'roi.min_{axis}']) >= float(item[f'roi.max_{axis}']):
                raise ValueError(f'{name} {axis.upper()} 最小值须小于最大值')
        checked.append(item)
    return checked


def profile_text(enabled, regions):
    # JSON is valid YAML; strings keep infinities portable between Python/YAML.
    checked = validate_regions(regions) if regions else []
    if enabled and not checked:
        raise ValueError('多 ROI 已启用，但区域列表为空')
    return json.dumps({'offline_only': True, 'enabled': bool(enabled), 'regions': checked},
                      ensure_ascii=False, indent=2) + '\n'


def run_roi_batch(workspace, source, directory, prefix, overrides, regions,
                  config_file='', on_region=None):
    """Each SDK run crops the same source in camera mm, preserving XYZ origin.

    A failed region is recorded, not hidden by successful neighbours. The manifest
    contains independent CSV/PLY files, never an aggregate executable trajectory.
    """
    regions = validate_regions(regions)
    source = Path(source).resolve(strict=True)
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    started = time.perf_counter()
    report = {'offline_only': True, 'source_ply': str(source), 'regions': []}
    manifest = directory / f'{prefix}_regions.json'
    for region in regions:
        name = region['name']
        region_prefix = f'{prefix}_{name}'
        log = directory / f'{region_prefix}.log'
        settings = dict(overrides, **{key: region[key] for key in BOUND_KEYS})
        settings['roi.enable'] = 'true'
        entry = {'name': name, 'roi': region, 'success': False, 'points': 0,
                 'log': str(log), 'csv': str(directory / f'{region_prefix}_features.csv'),
                 'result_ply': str(directory / f'{region_prefix}_result.ply')}
        tick = time.perf_counter()
        if on_region:
            on_region(name)
        try:
            result = subprocess.run(preview_command(workspace, source, directory,
                                    region_prefix, settings, config_file),
                                    capture_output=True, text=True, timeout=60)
            output = result.stdout + '\n' + result.stderr
            log.write_text(output, encoding='utf-8')
            entry['warnings'] = [line for line in output.splitlines()
                                 if line.strip().startswith('WARNING:')]
            if result.returncode:
                raise RuntimeError(f'算法退出码 {result.returncode}；{output[-1000:]}')
            with Path(entry['csv']).open(newline='', encoding='utf-8') as stream:
                rows = list(csv.DictReader(stream))
            if not 1 <= len(rows) <= 100:
                raise ValueError(f'区域点数 {len(rows)} 不在 ABB 的 1–100 点范围')
            if not Path(entry['result_ply']).is_file():
                raise ValueError('缺少结果 PLY')
            entry.update(success=True, points=len(rows))
        except (OSError, ValueError, RuntimeError, subprocess.TimeoutExpired) as exc:
            entry['error'] = str(exc)
            if not log.exists():
                log.write_text(str(exc), encoding='utf-8')
        entry['elapsed_ms'] = round(1000 * (time.perf_counter() - tick), 3)
        report['regions'].append(entry)
    report['success'] = all(item['success'] for item in report['regions'])
    report['elapsed_ms'] = round(1000 * (time.perf_counter() - started), 3)
    manifest.write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    return report, manifest
