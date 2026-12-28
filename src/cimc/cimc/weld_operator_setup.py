"""One-time operator review before the camera/ABB perception chain starts.

This process never publishes robot commands. The camera viewer must exit before
this process can approve, so the ROS camera node can acquire the device.
"""

import csv
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

import numpy as np
import yaml

try:
    from cimc.weld_algorithm import (BACKENDS, GOOSENECK_CHOICES, GOOSENECK_DEFAULTS, GOOSENECK_FIELDS,
                                    GOOSENECK_ROLES, preview_command, role_enabled, validate_gooseneck)
except ModuleNotFoundError:
    # The manual launch also executes this source file directly.
    from weld_algorithm import (BACKENDS, GOOSENECK_CHOICES, GOOSENECK_DEFAULTS, GOOSENECK_FIELDS,
                                GOOSENECK_ROLES, preview_command, role_enabled, validate_gooseneck)

try:
    from cimc.weld_roi_batch import BOUND_KEYS, profile_text, run_roi_batch, validate_regions
except ModuleNotFoundError:
    from weld_roi_batch import BOUND_KEYS, profile_text, run_roi_batch, validate_regions


GROUP_DEFAULTS = {
    'start_transition': (0, 0, 0),
    'end_transition': (0, 0, 0),
    'protruding_left': (2.5, 0, 0),
    'protruding_right': (-0.5, 0, 0),
    'recessed_left': (0, 1, 0),
    'recessed_right': (0, 1, 0),
    'straight_protruding_flat': (0, 0, 0),
    'straight_left_waist': (0, 0, 0),
    'straight_recessed_flat': (0, 0, 0),
    'straight_right_waist': (0, 0, 0),
    'adaptive_contour': (0, 0, 0),
}
GROUP_LABELS = {
    'start_transition': '起始安全点', 'end_transition': '末尾安全点',
    'protruding_left': '凸角左', 'protruding_right': '凸角右',
    'recessed_left': '凹角左', 'recessed_right': '凹角右',
    'straight_protruding_flat': '凸平边中点', 'straight_left_waist': '左斜边中点',
    'straight_recessed_flat': '凹平边中点', 'straight_right_waist': '右斜边中点',
    'adaptive_contour': '自适应轮廓点',
}
ROI_KEYS = ('roi.enable', 'roi.min_x', 'roi.max_x', 'roi.min_y',
            'roi.max_y', 'roi.min_z', 'roi.max_z')
MODES = ('feature_points', 'rounded_features', 'adaptive_contour', 'spot_weld')
MODE_HELP = {
    'feature_points': '单角点连续焊：四类角点 + 首末安全点。',
    'rounded_features': '圆角连续焊：内部圆角离散 + 直线中点 + 首末安全点。',
    'adaptive_contour': '轮廓连续焊：按曲率自适应离散 + 首末安全点。',
    'spot_weld': ('斜边中点点焊：起始安全点 → 按顺序的左/右斜边中点 → 末尾安全点；'
                  '不输出平边或圆角。复用原中点位姿、空洞处理及偏移。'
                  'old_corner_constant策略沿用两旧角姿态插值；独立斜边工作角仅在legacy直线策略下生效。'
                  '仅输出目标点，不自动起弧；ABB须逐点启停焊接，跨点移动不得带弧。'),
}
CAMERA_FIELDS = (
    ('depth_min_mm', '深度下限 / mm'),
    ('depth_max_mm', '深度上限 / mm'),
    ('depth_gain', '深度增益'),
    ('depth_exposure', '曝光 / μs'),
    ('depth_frame_time', '帧时间 / μs'),
    ('capture_max_attempts', '稀疏帧重拍次数'),
    ('min_valid_depth_ratio', '最小有效深度比例'),
)
WELD_COMMON = (
    ('feature.safe_transition_offset_y', '安全点 +Y / mm', '20'),
    ('feature.safe_transition_offset_z', '安全点 +Z / mm', '20'),
    ('path.rounded_corner_spacing', '内部圆角采样间距 / mm', '3'),
    ('path.rounded_corner_point_count', '内部圆角点数（奇数）', '5'),
    ('orientation.protruding_left.work_angle_deg', '凸角左工作角 / °', '45'),
    ('orientation.protruding_right.work_angle_deg', '凸角右工作角 / °', '45'),
    ('orientation.recessed_left.work_angle_deg', '凹角左工作角 / °', '45'),
    ('orientation.recessed_right.work_angle_deg', '凹角右工作角 / °', '45'),
    ('orientation.straight_left_waist.work_angle_deg', '左斜边中点/点焊工作角 / °', '45'),
    ('orientation.straight_right_waist.work_angle_deg', '右斜边中点/点焊工作角 / °', '45'),
    ('orientation.straight_left_waist.lead_angle_deg', '左斜边中点/点焊前倾角 / °', '0'),
    ('orientation.straight_right_waist.lead_angle_deg', '右斜边中点/点焊前倾角 / °', '0'),
)
HANDEYE_FIELDS = ('matrix_file', 'matrix_key', 'matrix_direction',
                  'matrix_translation_unit')
PARAMETER_DEFAULTS = {
    'pipeline.algorithm': 'corrugated', 'roi.enable': 'false',
    'path.mode': 'feature_points',
    **{key: '-inf' if 'min_' in key else 'inf' for key in ROI_KEYS[1:]},
    **{f'offset.{group}.{axis}': str(default)
       for group, defaults in GROUP_DEFAULTS.items() for axis, default in zip('xyz', defaults)},
    **{key: default for key, _label, default in WELD_COMMON},
    **GOOSENECK_DEFAULTS,
}


def algorithm_scope_text(backend, config_path):
    name = {'corrugated': '波纹板（corrugated）',
            'gooseneck': '鹅颈槽（gooseneck）'}.get(backend, f'未知算法（{backend}）')
    return (f'当前工件算法：{name}；最终确认写入：{config_path}\n'
            'ROI 共用；波纹板使用 path.* / orientation.* / offset.*，'
            '鹅颈槽使用 gooseneck.*。另一工件的专用参数不参与本次提取。')


def preview_failure_explanation(output):
    """Give actionable context without converting an unsafe failed path to success."""
    if 'cannot select measured end boundary on supported seam' in output:
        return ('圆角路径末端的拟合直线没有找到足够接近的真实红色焊缝点，'
                '本次轨迹已拒绝输出。请检查原始 PLY 的末端是否有转角、'
                '反光空洞或 ROI 裁掉了转角后的支撑线；必要时重新取景/拍照。'
                '不要单纯放大吸附距离，也不要把单角点模式的短路径直接用于焊接。')
    if 'cannot select measured start boundary on supported seam' in output:
        return ('圆角路径起始端缺少靠近拟合直线的可靠实测红点，'
                '本次轨迹已拒绝输出。请核对起点两侧的点云与 ROI，必要时重新拍照。')
    return ''


def camera_save_directory(camera_params):
    """Match the camera ROS node's configured/default PLY directory."""
    configured = str(camera_params.get('output_directory', '')).strip()
    if configured:
        return Path(configured).expanduser()
    data_root = os.environ.get('SCUT_WELD_DATA_ROOT', '').strip()
    return (Path(data_root).expanduser() if data_root else
            Path.home() / 'scut_weld_data') / 'pointclouds'


def viewer_command(executable, save_directory, manifest, camera_params, roi_values):
    """Use the same depth settings as camera.yaml, plus the live ROI controls."""
    command = [str(executable), '--network', 'true', '--usb', 'false',
               # Keep the operator window responsive when the camera is off;
               # a later click can retry while the ROS node keeps its YAML policy.
               '--attempts', '3', '--retry-ms', '500',
               '--save-dir', str(save_directory), '--snapshot-manifest', str(manifest),
               # Display decimation never changes the complete S-key PLY.
               '--point-size', '2', '--max-display-points', '150000',
               '--fullscreen', 'true',
               '--roi', roi_values['roi.enable']]
    for key in ROI_KEYS[1:]:
        value = roi_values[key]
        if math.isfinite(float(value)):
            command += ['--' + key.replace('.', '-').replace('_', '-'), value]
    for key, flag in (('depth_min_mm', '--depth-min-mm'),
                      ('depth_max_mm', '--depth-max-mm'), ('depth_gain', '--gain'),
                      ('depth_exposure', '--exposure'),
                      ('depth_frame_time', '--frame-time')):
        if key in camera_params:
            command += [flag, str(camera_params[key])]
    return command


def maximize_window(window):
    """Fill the display on X11, with a geometry fallback for other Tk WMs."""
    try:
        window.attributes('-zoomed', True)
    except tk.TclError:
        try:
            window.state('zoomed')
        except tk.TclError:
            window.geometry(f'{window.winfo_screenwidth()}x{window.winfo_screenheight()}+0+0')
    window.lift()
    window.focus_force()


def bind_page_wheel(canvas):
    """Give the finished form a page-local wheel binding ahead of widget defaults."""
    tag = f'PageWheel:{canvas}'

    def scroll(event):
        number = getattr(event, 'num', None)
        if number in (4, 5):
            steps = -1 if number == 4 else 1
        elif event.delta:
            steps = -int(math.copysign(max(1, abs(event.delta) // 120), event.delta))
        else:
            return
        canvas.yview_scroll(3 * steps, 'units')
        return 'break'

    for sequence in ('<Button-4>', '<Button-5>', '<MouseWheel>'):
        canvas.bind_class(tag, sequence, scroll)
    widgets = [canvas.master]
    while widgets:
        widget = widgets.pop()
        if isinstance(widget, (tk.Listbox, ttk.Treeview, tk.Text)):
            continue  # independently scrollable lists keep their native binding
        widget.bindtags((tag, *widget.bindtags()))
        widgets.extend(widget.winfo_children())


def scrollable_page(notebook, title):
    """Constrain requested height so a long form cannot push actions off screen."""
    frame = ttk.Frame(notebook)
    notebook.add(frame, text=title)
    canvas = tk.Canvas(frame, height=180, width=400, highlightthickness=0,
                       background='#f5f8fb')
    vertical = ttk.Scrollbar(frame, orient='vertical', command=canvas.yview)
    horizontal = ttk.Scrollbar(frame, orient='horizontal', command=canvas.xview)
    vertical.pack(side='right', fill='y')
    horizontal.pack(side='bottom', fill='x')
    canvas.pack(fill='both', expand=True)
    canvas.configure(yscrollcommand=vertical.set, xscrollcommand=horizontal.set)
    content = ttk.Frame(canvas, padding=10)
    inner = canvas.create_window((0, 0), window=content, anchor='nw')
    def resize(_event=None):
        canvas.itemconfigure(inner, width=max(canvas.winfo_width(), content.winfo_reqwidth()))
        canvas.configure(scrollregion=canvas.bbox('all'))
    content.bind('<Configure>', resize)
    canvas.bind('<Configure>', resize)
    canvas.after_idle(lambda: bind_page_wheel(canvas))
    return content


def result_preview_command(path):
    """Cold-start Code in this result directory, never in the source workspace."""
    result = Path(path).resolve(strict=True)
    if result.suffix.lower() != '.ply':
        raise ValueError(f'结果预览文件不是 PLY：{result}')
    code = shutil.which('code')
    if code:
        return [code, '--new-window', str(result.parent), str(result)]
    opener = shutil.which('xdg-open')
    if opener:
        return [opener, str(result.parent)]
    raise FileNotFoundError('未找到 VS Code 或系统文件管理器（xdg-open）')


def camera_direct_environment():
    """Keep the camera SDK's HTTP requests to LAN devices off local proxies."""
    environment = os.environ.copy()
    environment['NO_PROXY'] = '*'
    environment['no_proxy'] = '*'
    return environment


def viewer_log_tail(path):
    """Read only the end of a viewer log, even after a long preview session."""
    try:
        with Path(path).open('rb') as stream:
            stream.seek(0, os.SEEK_END)
            stream.seek(max(0, stream.tell() - 4096))
            return stream.read().decode('utf-8', errors='replace').strip()[-1200:]
    except OSError:
        return ''


def active_overrides(config_text):
    data = yaml.safe_load(config_text)
    items = data['weld_seam_node']['ros__parameters']['algorithm_overrides']
    result = {}
    for item in items:
        key, value = item.split('=', 1)
        if key in result:
            raise ValueError(f'YAML 存在重复生效参数：{key}')
        result[key] = value
    return result


def replace_active_overrides(config_text, changes):
    """Preserve comments and all unrelated YAML lines; add only changed keys."""
    active_overrides(config_text)
    lines = config_text.splitlines(keepends=True)
    remaining = dict(changes)
    pattern = re.compile(r'^(\s*-\s*["\'])([^= "\']+)=([^"\']*)(["\']\s*)$')
    for index, line in enumerate(lines):
        match = pattern.match(line.rstrip('\r\n'))
        if match and match.group(2) in remaining:
            key = match.group(2)
            ending = '\n' if line.endswith('\n') else ''
            lines[index] = f'{match.group(1)}{key}={remaining.pop(key)}{match.group(4)}{ending}'
    if remaining:
        marker = next((i for i, line in enumerate(lines)
                       if line.strip() == 'algorithm_overrides:'), None)
        if marker is None:
            raise ValueError('YAML 缺少 algorithm_overrides')
        lines[marker + 1:marker + 1] = [
            f'      - "{key}={value}"\n' for key, value in remaining.items()]
    result = ''.join(lines)
    parsed = active_overrides(result)
    if any(parsed[key] != value for key, value in changes.items()):
        raise ValueError('配置写入校验失败')
    return result


def replace_camera_parameters(config_text, changes):
    """Update existing ROS scalar keys only, preserving comments and unrelated YAML."""
    original = yaml.safe_load(config_text)['chishine_camera_node']['ros__parameters']
    missing = set(changes) - original.keys()
    if missing:
        raise ValueError(f'camera.yaml 缺少参数：{sorted(missing)}')
    lines = config_text.splitlines(keepends=True)
    found = set()
    for index, line in enumerate(lines):
        match = re.match(r'^(    )([a-z_]+):(.*?)(\r?\n)?$', line)
        if match and match.group(2) in changes:
            key = match.group(2)
            if key in found:
                raise ValueError(f'camera.yaml 参数重复：{key}')
            found.add(key)
            ending = match.group(4) or ''
            lines[index] = f'{match.group(1)}{key}: {changes[key]}{ending}'
    if found != set(changes):
        raise ValueError(f'camera.yaml 未找到参数行：{sorted(set(changes) - found)}')
    result = ''.join(lines)
    parsed = yaml.safe_load(result)['chishine_camera_node']['ros__parameters']
    if any(float(parsed[key]) != float(value) for key, value in changes.items()):
        raise ValueError('相机配置写入校验失败')
    return result


def replace_handeye_parameters(config_text, changes):
    """Edit only selected bridge scalars; the matrix file itself is never written."""
    original = yaml.safe_load(config_text)['handeye_abb_bridge_node']['ros__parameters']
    if set(changes) - (set(HANDEYE_FIELDS) & original.keys()):
        raise ValueError('手眼配置包含未知或缺失的参数')
    lines = config_text.splitlines(keepends=True)
    found = set()
    for index, line in enumerate(lines):
        match = re.match(r'^(    )([a-z_]+):(.*?)(\r?\n)?$', line)
        if match and match.group(2) in changes:
            key = match.group(2)
            if key in found:
                raise ValueError(f'手眼配置参数重复：{key}')
            found.add(key)
            lines[index] = f'{match.group(1)}{key}: {json.dumps(changes[key])}{match.group(4) or ""}'
    if found != set(changes):
        raise ValueError(f'手眼配置未找到参数行：{sorted(set(changes) - found)}')
    result = ''.join(lines)
    parsed = yaml.safe_load(result)['handeye_abb_bridge_node']['ros__parameters']
    if any(parsed[key] != value for key, value in changes.items()):
        raise ValueError('手眼配置写入校验失败')
    return result


def inspect_handeye_matrix(path, key):
    """Use the same rigid-transform validity limits as the bridge node."""
    text = Path(path).read_text(encoding='utf-8')
    match = re.search(
        rf'{re.escape(key)}\s*:\s*!!opencv-matrix.*?data\s*:\s*\[([^]]+)\]',
        text, flags=re.DOTALL)
    if not match:
        raise ValueError(f'矩阵文件中未找到 OpenCV 键 {key}')
    values = [float(value) for value in re.findall(
        r'[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?', match.group(1))]
    if len(values) != 16:
        raise ValueError(f'矩阵必须有 16 个数，实际 {len(values)} 个')
    matrix = np.asarray(values, dtype=float).reshape(4, 4)
    rotation = matrix[:3, :3]
    if (not np.all(np.isfinite(matrix)) or
            not np.allclose(matrix[3], [0, 0, 0, 1], atol=1.0e-5) or
            not np.allclose(rotation.T @ rotation, np.eye(3), atol=5.0e-3) or
            np.linalg.det(rotation) < 0.99):
        raise ValueError('矩阵不是有效的右手刚体变换；禁止启动手眼桥接')
    return matrix, hashlib.sha256(text.encode()).hexdigest()


def finite_or_infinity(value):
    number = float(value)
    if math.isnan(number):
        raise ValueError('ROI 不能包含 NaN')
    return format(number, '.9g')


def make_highlight_ply(result_ply, row, target_ply):
    """Copy SDK result and add one cyan cross without altering existing vertices."""
    data = result_ply.read_bytes()
    end = data.find(b'end_header\n')
    if end < 0 or end > 16384:
        raise ValueError('SDK 结果 PLY 缺少有效头部')
    head_end = end + len(b'end_header\n')
    header = data[:head_end]
    if b'format binary_little_endian 1.0' not in header:
        raise ValueError('高亮只支持 SDK 的二进制小端 result.ply')
    required = (b'property float x\n', b'property float y\n',
                b'property float z\n', b'property uchar red\n',
                b'property uchar green\n', b'property uchar blue\n')
    if not all(field in header for field in required):
        raise ValueError('SDK 结果 PLY 顶点格式与预期不符，未生成高亮文件')
    match = re.search(rb'(?m)^element vertex (\d+)\r?$', header)
    if not match:
        raise ValueError('SDK 结果 PLY 缺少顶点数量')
    count = int(match.group(1))
    vertex_end = head_end + count * 15  # float32 XYZ + uint8 RGB
    if vertex_end > len(data):
        raise ValueError('SDK 结果 PLY 顶点数据不完整')
    center = tuple(float(row[key]) for key in ('x', 'y', 'z'))
    marker = bytearray()
    # Five-millimetre cyan XYZ cross, sampled densely enough for PLY viewers.
    for axis in range(3):
        for step in range(-20, 21):
            point = list(center)
            point[axis] += step * 0.25
            marker.extend(struct.pack('<fffBBB', *point, 0, 255, 255))
    updated_header = (header[:match.start(1)] +
                      str(count + len(marker) // 15).encode('ascii') +
                      header[match.end(1):])
    target_ply.write_bytes(
        updated_header + data[head_end:vertex_end] + marker + data[vertex_end:])
    return target_ply


class PreviewWindow:
    """Keep point-to-YAML mapping separate from the uncluttered SDK PLY."""

    def __init__(self, parent, result_ply, rows):
        self.result_ply = result_ply
        self.rows = rows
        self.window = tk.Toplevel(parent)
        self.window.title(f'焊缝结果核对：{len(rows)} 个点')
        self.window.geometry('1280x650')
        self.window.transient(parent)
        maximize_window(self.window)
        self.window.protocol('WM_DELETE_WINDOW', self.close)
        self.parent = parent
        frame = ttk.Frame(self.window, padding=10)
        frame.pack(fill='both', expand=True)
        ttk.Label(frame, text=(
            '原始 result.ply 保持算法生成效果；下表列出点序号与 YAML 偏移组。'
            '选中一行可生成仅高亮该点的点云（青色十字）。'),
            wraplength=1200).pack(anchor='w')
        ttk.Label(frame, text=str(result_ply), wraplength=1200).pack(anchor='w')
        controls = ttk.Frame(frame)
        controls.pack(fill='x', pady=6)
        ttk.Label(controls, text='按偏移组筛选：').pack(side='left')
        self.group = tk.StringVar(value='全部')
        groups = ['全部'] + sorted({row['position_offset_group'] for row in rows})
        selector = ttk.Combobox(controls, textvariable=self.group, values=groups,
                                width=26, state='readonly')
        selector.pack(side='left')
        selector.bind('<<ComboboxSelected>>', lambda _event: self.populate())
        ttk.Button(controls, text='在 VS Code 打开原始 result.ply',
                   command=lambda: self.open_ply(result_ply)).pack(side='left', padx=8)
        ttk.Button(controls, text='打开本次结果文件夹',
                   command=self.open_result_directory).pack(side='left', padx=8)
        ttk.Button(controls, text='高亮选中点并在 VS Code 打开',
                   command=self.highlight_selected).pack(side='left', padx=8)
        ttk.Button(controls, text='复制原始 PLY 路径',
                   command=self.copy_path).pack(side='left', padx=8)

        columns = ('point', 'feature', 'group', 'offset', 'source', 'camera', 'workpiece')
        table_frame = ttk.Frame(frame)
        table_frame.pack(fill='both', expand=True)
        self.table = ttk.Treeview(table_frame, columns=columns, show='headings',
                                  selectmode='browse')
        goose = bool(rows and rows[0].get('tool_x_reference') in (
            'gooseneck_transverse', 'base_front_intersection'))
        headings = ('点序号', '特征类型', 'YAML 偏移组',
                    '相机偏移 X/Y/Z mm' if goose else '实际偏移 X/Y/Z mm',
                    '点来源', '相机 XYZ mm', '工件 XYZ mm')
        widths = (65, 290, 190, 160, 250, 175, 175)
        for column, title, width in zip(columns, headings, widths):
            self.table.heading(column, text=title)
            self.table.column(column, width=width, minwidth=50, stretch=True)
        horizontal = ttk.Scrollbar(table_frame, orient='horizontal',
                                   command=self.table.xview)
        horizontal.pack(side='bottom', fill='x')
        self.table.pack(side='left', fill='both', expand=True)
        scrollbar = ttk.Scrollbar(table_frame, orient='vertical', command=self.table.yview)
        scrollbar.pack(side='right', fill='y')
        self.table.configure(yscrollcommand=scrollbar.set,
                             xscrollcommand=horizontal.set)
        self.table.bind('<<TreeviewSelect>>', self.show_selection)
        self.detail = tk.StringVar(value='选择一行，查看该点对应的 YAML 参数名。')
        ttk.Label(frame, textvariable=self.detail, wraplength=1200).pack(
            fill='x', pady=6)
        self.populate()

    def populate(self):
        self.table.delete(*self.table.get_children())
        for row in self.rows:
            if self.group.get() not in ('全部', row['position_offset_group']):
                continue
            order = int(row['order'])
            offset_frame = ('camera' if row.get('tool_x_reference') in (
                'gooseneck_transverse', 'base_front_intersection')
                            else 'workpiece')
            feature = row['feature_type']
            if row.get('pass_id') in ('pass_a', 'pass_b'):
                label = '过渡' if row['weld_enabled'] == '0' else '焊点 ' + row['weld_number']
                feature = f"槽{row['groove']} · {row['pass_id'][-1].upper()} 段 · {label}"
            values = (
                f'P{order + 1}', feature, row['position_offset_group'],
                '/'.join(row[f'applied_offset_{offset_frame}_{axis}'] for axis in 'xyz'),
                row['point_source'],
                '/'.join(row[axis] for axis in 'xyz'),
                '/'.join(row[f'workpiece_{axis}'] for axis in 'xyz'),
            )
            self.table.insert('', 'end', iid=str(order), values=values)

    def selected_row(self):
        selected = self.table.selection()
        if not selected:
            raise ValueError('请先在表格里选中一个点')
        order = int(selected[0])
        return next(row for row in self.rows if int(row['order']) == order)

    def show_selection(self, _event=None):
        try:
            row = self.selected_row()
        except ValueError:
            return
        group = row['position_offset_group']
        if row.get('tool_x_reference') in ('gooseneck_transverse', 'base_front_intersection'):
            self.detail.set(
                f"P{int(row['order']) + 1} · 槽 {row['groove']} → {row['feature_type']}；"
                f'YAML：gooseneck.{group}.dx / dy / dz（相机轴 mm）；'
                f'roll / pitch / yaw（工具局部轴 °）；'
                f"当前逐点旋转：{row['roll']}/{row['pitch']}/{row['yaw']}°；"
                f"姿态模式：{row.get('orientation_mode', 'shared')}；"
                f"X偏离有向交线：{row.get('tool_x_intersection_error_deg', '旧结果未记录')}°；"
                f"侧面法向来源：{row.get('side_normal_source', '旧结果未记录')}；"
                f"整体抬枪修正：{row.get('body_tilt_deg', '0')}°；"
                f"侧板外倾：{row.get('side_lean_deg', '0')}°；"
                f"枪体轴与底板夹角：{row.get('body_angle_to_base_deg', '旧结果未记录')}°。")
            return
        self.detail.set(
            f"P{int(row['order']) + 1} → {row['feature_type']}；"
            f"对应 YAML：offset.{group}.x / .y / .z；"
            f"来源：{row['point_source']}。偏移作用于工件坐标系，不是相机 XYZ。")

    def copy_path(self):
        self.window.clipboard_clear()
        self.window.clipboard_append(str(self.result_ply))
        self.detail.set('已复制原始 result.ply 路径；可直接粘贴到 VS Code 打开。')

    def open_ply(self, path):
        try:
            subprocess.Popen(result_preview_command(path),
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except (OSError, ValueError) as exc:
            messagebox.showerror('打开 PLY 失败', str(exc), parent=self.window)

    def open_result_directory(self):
        opener = shutil.which('xdg-open')
        if not opener:
            messagebox.showerror('打开结果文件夹失败', '系统未找到 xdg-open',
                                 parent=self.window)
            return
        try:
            subprocess.Popen([opener, str(self.result_ply.parent)],
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except OSError as exc:
            messagebox.showerror('打开结果文件夹失败', str(exc), parent=self.window)

    def close(self):
        self.window.destroy()
        self.parent.lift()
        self.parent.focus_force()

    def highlight_selected(self):
        try:
            row = self.selected_row()
            order = int(row['order'])
            target = self.result_ply.with_name(
                f'{self.result_ply.stem}_highlight_P{order + 1}.ply')
            make_highlight_ply(self.result_ply, row, target)
            self.open_ply(target)
            self.detail.set(f'P{order + 1} 已用青色十字高亮；原始 result.ply 未修改。')
        except Exception as exc:
            messagebox.showerror('高亮失败', str(exc), parent=self.window)


class SetupWindow:
    def __init__(self, workspace, config_path, camera_path, handeye_path=None, offline_only=False):
        self.workspace = workspace
        self.offline_only = offline_only
        self.config_path = config_path
        self.camera_path = camera_path
        self.handeye_path = (handeye_path if handeye_path is not None else
                             workspace / 'src/cimc/config/handeye_bridge.yaml')
        self.original_text = config_path.read_text(encoding='utf-8')
        self.original_hash = hashlib.sha256(self.original_text.encode()).hexdigest()
        self.original = active_overrides(self.original_text)
        self.roi_profile_path = workspace / 'src/cimc/config/operator_roi_profiles.yaml'
        self.roi_profile_original = (self.roi_profile_path.read_text(encoding='utf-8')
                                     if self.roi_profile_path.is_file() else '')
        profile = yaml.safe_load(self.roi_profile_original) or {}
        self.roi_regions = validate_regions(profile['regions']) if profile.get('regions') else []
        self.goose_profile_loaded = any(key.startswith('gooseneck.') for key in self.original)
        self.camera_original_text = camera_path.read_text(encoding='utf-8')
        self.camera_hash = hashlib.sha256(self.camera_original_text.encode()).hexdigest()
        self.handeye_original_text = self.handeye_path.read_text(encoding='utf-8')
        self.handeye_hash = hashlib.sha256(self.handeye_original_text.encode()).hexdigest()
        self.handeye_params = yaml.safe_load(self.handeye_original_text)[
            'handeye_abb_bridge_node']['ros__parameters']
        try:
            _, self.initial_matrix_hash = inspect_handeye_matrix(
                self.handeye_params['matrix_file'], self.handeye_params['matrix_key'])
        except (ValueError, OSError):
            # Let the operator select a repaired file in the calibration tab.
            self.initial_matrix_hash = None
        sessions = workspace / 'operator_sessions'
        sessions.mkdir(parents=True, exist_ok=True)
        self.session = Path(tempfile.mkdtemp(prefix=time.strftime('%Y%m%d_%H%M%S_'), dir=sessions))
        self.manifest = self.session / 'viewer_snapshot.yaml'
        self.viewer_log = self.session / 'live_viewer.log'
        self.ply = None
        self.viewer_running = False
        self.viewer_process = None
        self.viewer_manifest_time = None
        self.viewer_saved_this_run = False
        self.preview_signature = None
        self.preview_rows = None
        self.preview_warnings = []
        self.preview_window = None
        self.preview_result_ply = None
        self.preview_index = 0
        self.preview_history = []
        self.approved = False
        self.camera_params = yaml.safe_load(self.camera_original_text)[
            'chishine_camera_node']['ros__parameters']
        self.root = tk.Tk()
        self.root.title('华南理工大学智能焊接实验室 · 焊缝任务启动前确认')
        self.root.geometry('1060x760')
        self.root.minsize(870, 620)
        maximize_window(self.root)
        self.root.protocol('WM_DELETE_WINDOW', self.cancel)
        style = ttk.Style(self.root)
        if 'clam' in style.theme_names():
            style.theme_use('clam')
        style.configure('TFrame', background='#f5f8fb')
        style.configure('TLabel', background='#f5f8fb', foreground='#1c2b39',
                        font=('Noto Sans CJK SC', 10))
        style.configure('Title.TLabel', font=('Noto Sans CJK SC', 19, 'bold'),
                        foreground='#133a56')
        style.configure('Brand.TLabel', font=('Noto Sans CJK SC', 12, 'bold'),
                        foreground='#167a78')
        style.configure('Muted.TLabel', foreground='#526576')
        style.configure('Safety.TLabel', foreground='#8a4b00',
                        font=('Noto Sans CJK SC', 10, 'bold'))
        style.configure('Accent.TButton', font=('Noto Sans CJK SC', 10, 'bold'),
                        foreground='white', background='#167a78', padding=(14, 8))
        style.map('Accent.TButton', background=[('active', '#116a68')])
        style.configure('TButton', padding=(10, 6))
        style.configure('TLabelframe', background='#f5f8fb')
        style.configure('TLabelframe.Label', background='#f5f8fb',
                        foreground='#254b63', font=('Noto Sans CJK SC', 10, 'bold'))
        self.root.configure(background='#f5f8fb')

        self.vars = {}
        self.vars['roi.enable'] = tk.StringVar(value=self.original.get('roi.enable', 'false'))
        for key in ROI_KEYS[1:]:
            self.vars[key] = tk.StringVar(value=self.original.get(
                key, '-inf' if 'min_' in key else 'inf'))
        self.vars['path.mode'] = tk.StringVar(value=self.original.get(
            'path.mode', 'feature_points'))
        for group, defaults in GROUP_DEFAULTS.items():
            for axis, default in zip('xyz', defaults):
                key = f'offset.{group}.{axis}'
                self.vars[key] = tk.StringVar(value=self.original.get(key, str(default)))
        for key, _label, default in WELD_COMMON:
            self.vars[key] = tk.StringVar(value=self.original.get(key, default))
        for key, default in {'pipeline.algorithm': 'corrugated', **GOOSENECK_DEFAULTS}.items():
            if key.startswith(('gooseneck.pass_a_weld_3.', 'gooseneck.pass_b_weld_3.')):
                default = self.original.get('gooseneck.corner_2.' + key.split('.')[-1], default)
            self.vars[key] = tk.StringVar(value=self.original.get(key, default))
        self.camera_vars = {key: tk.StringVar(value=str(self.camera_params[key]))
                            for key, _label in CAMERA_FIELDS}
        self.handeye_vars = {key: tk.StringVar(value=str(self.handeye_params[key]))
                             for key in HANDEYE_FIELDS}
        self.matrix_verified = tk.BooleanVar(value=False)
        self.verified_matrix_digest = None

        self.multi_roi = tk.BooleanVar(value=offline_only and profile.get('enabled', False))
        self.region_name = tk.StringVar(value='ROI_1')
        self.region_vars = {key: tk.StringVar(value=self.vars[key].get()) for key in BOUND_KEYS}
        # Pack the dock FIRST, outside the expandable notebook. A notebook's
        # natural height must never consume the last pixels before these buttons.
        self.action_dock = ttk.Frame(self.root, padding=(18, 8, 18, 10))
        self.action_dock.pack(side='bottom', fill='x')
        footer = ttk.Frame(self.action_dock)
        footer.pack(fill='x')
        self.status = tk.StringVar(value='先选择历史 PLY，再点击下方离线预览；无需连接硬件。')
        ttk.Label(self.action_dock, textvariable=self.status, style='Muted.TLabel',
                  wraplength=1000).pack(anchor='w', pady=(5, 0))

        outer = ttk.Frame(self.root, padding=18)
        outer.pack(fill='both', expand=True)
        header = tk.Frame(outer, background='#102a3b', padx=22, pady=15)
        header.pack(fill='x', pady=(0, 9))
        tk.Label(header, text='华南理工大学智能焊接实验室',
                 font=('Noto Sans CJK SC', 26, 'bold'), foreground='#f4fafc',
                 background='#102a3b', anchor='w').pack(fill='x')
        tk.Label(header, text='INTELLIGENT WELDING  /  OPERATOR CONSOLE',
                 font=('DejaVu Sans', 11, 'bold'), foreground='#62c8c5',
                 background='#102a3b', anchor='w').pack(fill='x', pady=(3, 0))
        ttk.Label(outer, text='焊缝任务启动前确认', style='Title.TLabel').pack(anchor='w', pady=(2, 0))
        ttk.Label(outer, text='① 工件与公共设置  →  ② 对应工件参数  →  ③ 离线预览  →  ④ 复核确认',
                  style='Muted.TLabel').pack(anchor='w', pady=(3, 8))
        ttk.Label(outer, text=('纯离线：不启动ABB或相机节点；确认只保存配置并退出。'
                  if self.offline_only else
                  '安全边界：ABB TCP 可先连接；确认前拒绝拍照指令，不缓存旧机器人位姿。'),
                  style='Safety.TLabel').pack(anchor='w', pady=(0, 12))

        self.algorithm_scope = tk.StringVar()
        ttk.Label(outer, textvariable=self.algorithm_scope, wraplength=1000,
                  style='Muted.TLabel').pack(anchor='w', fill='x', pady=(0, 9))

        tabs = ttk.Notebook(outer)
        tabs.pack(fill='both', expand=True)
        capture_tab = ttk.Frame(tabs, padding=16)
        offset_tab = ttk.Frame(tabs, padding=16)
        tabs.add(capture_tab, text='  1  工件与系统公共设置  ')
        tabs.add(offset_tab, text='  2  波纹板参数  ')
        goose_page = scrollable_page(tabs, '  3  鹅颈槽参数  ')
        review_tab = scrollable_page(tabs, '  4  复核与启动  ')

        capture_pages = ttk.Notebook(capture_tab)
        capture_pages.pack(fill='both', expand=True)
        system_page = scrollable_page(capture_pages, '  工件选择与公共信息  ')
        roi_page = scrollable_page(capture_pages, '  点云与 ROI  ')
        camera_page = scrollable_page(capture_pages, '  相机成像参数  ')
        handeye_tab = scrollable_page(capture_pages, '  手眼标定 / TCP  ')
        capture = ttk.LabelFrame(roi_page, text='点云来源', padding=12)
        capture.pack(fill='x', pady=(0, 12))
        ttk.Button(capture, text='实时预览相机并画 ROI',
                   command=self.open_viewer).grid(row=0, column=0, sticky='w')
        ttk.Label(capture, text='S 保存当前 ROI 点云 → Q 退出预览，释放相机').grid(
            row=0, column=1, padx=14, sticky='w')
        ttk.Button(capture, text='选择历史 PLY', command=self.pick_ply).grid(
            row=1, column=0, sticky='w', pady=(8, 0))
        self.ply_label = ttk.Label(capture, text='尚未选择 PLY；若不改配置，可直接确认沿用已有配置。',
                                   wraplength=740)
        self.ply_label.grid(row=1, column=1, padx=14, pady=(8, 0), sticky='w')
        ttk.Button(capture, text='清除已选 PLY', command=self.clear_ply).grid(
            row=2, column=0, sticky='w', pady=(8, 0))
        roi_box = ttk.LabelFrame(roi_page, text='算法 ROI · 相机坐标系 / mm', padding=12)
        roi_box.pack(fill='x')
        ttk.Label(roi_box, text='启用 ROI').grid(row=0, column=0, sticky='w', pady=4)
        ttk.Combobox(roi_box, textvariable=self.vars['roi.enable'], values=('true', 'false'),
                     width=12, state='readonly').grid(row=0, column=1, sticky='w')
        ttk.Label(roi_box, text='最小值').grid(row=1, column=1, sticky='w')
        ttk.Label(roi_box, text='最大值').grid(row=1, column=2, sticky='w')
        for row, axis in enumerate('xyz', 2):
            ttk.Label(roi_box, text=f'{axis.upper()} 轴').grid(row=row, column=0, sticky='w', pady=5)
            for col, bound in enumerate(('min', 'max'), 1):
                ttk.Entry(roi_box, textvariable=self.vars[f'roi.{bound}_{axis}'],
                          width=18).grid(row=row, column=col, padx=(0, 14), sticky='w')
        ttk.Label(roi_box, text='-inf / inf = 该方向不裁剪。历史 PLY 若已裁剪，也会再次应用这里的算法 ROI。',
                  style='Muted.TLabel').grid(row=5, column=0, columnspan=3, sticky='w', pady=(8, 0))
        self.build_multi_roi_panel(roi_page)

        camera_box = ttk.LabelFrame(camera_page, text='ROS 相机配置 · camera.yaml', padding=14)
        camera_box.pack(fill='x')
        for row, (key, label) in enumerate(CAMERA_FIELDS):
            ttk.Label(camera_box, text=label).grid(row=row, column=0, sticky='w', pady=6)
            ttk.Entry(camera_box, textvariable=self.camera_vars[key], width=20).grid(
                row=row, column=1, padx=(15, 0), sticky='w')
            ttk.Label(camera_box, text=key, style='Muted.TLabel').grid(
                row=row, column=2, padx=(18, 0), sticky='w')
        ttk.Label(camera_page, text=(
            '实时预览使用上面当前输入的深度参数，网络 true / USB false、显示点大小 2、最多显示 150000 点（保存不降采样）；'
            f'按 S 保存到 {camera_save_directory(self.camera_params)}。最终确认才写入 camera.yaml，ROS 相机节点随后读取。'
            '重拍次数和有效比例仅影响 ROS 拍照节点，不影响实时预览。'),
            style='Muted.TLabel', wraplength=900).pack(anchor='w', pady=(12, 0))

        offset_pages = ttk.Notebook(offset_tab)
        offset_pages.pack(fill='both', expand=True)
        common_page = scrollable_page(offset_pages, '  姿态与路径参数  ')
        point_page = scrollable_page(offset_pages, '  波纹板分类点位偏移  ')

        backend_box = ttk.LabelFrame(system_page, text='工件选择 · 确认后写入当前 YAML', padding=10)
        backend_box.pack(fill='x', pady=(0, 8))
        ttk.Combobox(backend_box, textvariable=self.vars['pipeline.algorithm'],
                     values=BACKENDS, state='readonly', width=20).pack(side='left')
        ttk.Label(backend_box, text='corrugated 波纹板 / gooseneck 鹅颈槽；参数在各自独立主栏目中',
                  style='Muted.TLabel').pack(side='left', padx=10)
        shared_box = ttk.LabelFrame(system_page, text='公共配置 · 不随工件切换', padding=12)
        shared_box.pack(fill='x', pady=8)
        ttk.Label(shared_box, text=(f'相机：{self.camera_path}\n手眼：{self.handeye_path}\n'
                  f'算法参数保存至：{self.config_path}\n'
                  '切换工件不改变相机曝光、TCP、手眼矩阵或ABB协议。ROI在“点云与ROI”页。'),
                  wraplength=930).pack(anchor='w')
        receiver_path = workspace / 'src/cimc/config/data_receiver.yaml'
        receiver = (yaml.safe_load(receiver_path.read_text())['data_receiver_node']['ros__parameters']
                    if receiver_path.is_file() else {})
        ttk.Label(system_page, text=(
            f'ABB本机监听：{receiver.get("listen_host", "未配置")}:{receiver.get("listen_port", "?")}；'
            f'允许的机器人IP：{receiver.get("abb_allowed_ip", "未配置")}\n'
            '网络参数在data_receiver.yaml维护，本窗口只读。Errno99表示本机没有监听IP；'
            '未接硬件请用workflow_mode:=offline，不影响历史PLY预览。'),
            wraplength=930, style='Muted.TLabel').pack(anchor='w', pady=12)

        passes = ttk.LabelFrame(goose_page, text='焊接路径 · 单槽 / 双槽流水线', padding=10)
        passes.pack(fill='x', pady=(0, 8))
        self.pass_widgets = {}
        self.pass_hint = tk.StringVar()
        for index, (key, label) in enumerate((
                ('pass_mode', '输出模式'), ('pass_a_direction', 'A 段方向'),
                ('pass_b_direction', 'B 段方向'), ('pass_a_clearance_mm', 'A 段 3 侧退距 / mm'),
                ('pass_b_clearance_mm', 'B 段 3 侧退距 / mm'))):
            name = 'gooseneck.' + key
            row, column = divmod(index, 3)
            ttk.Label(passes, text=label).grid(row=row, column=2*column, sticky='w', pady=4)
            if name in GOOSENECK_CHOICES:
                control = ttk.Combobox(passes, textvariable=self.vars[name],
                                       values=GOOSENECK_CHOICES[name], width=15, state='readonly')
            else:
                control = ttk.Entry(passes, textvariable=self.vars[name], width=13)
            control.grid(row=row, column=2*column+1, padx=(6, 18), sticky='w')
            self.pass_widgets[name] = control
        ttk.Label(passes, text='single 单槽 8 点    split 同槽两段 11 点    pass_a 仅 A 段 5 点    pass_b 仅 B 段 6 点\n'
                  'dual_groove 双槽各取一段 11 点    |    forward 正向    reverse 反向').grid(
                      row=2, column=0, columnspan=6, sticky='w', pady=4)
        ttk.Label(passes, textvariable=self.pass_hint, style='Safety.TLabel',
                  wraplength=890).grid(row=3, column=0, columnspan=6, sticky='w')
        goose_common = ttk.LabelFrame(goose_page, text='槽位与工具姿态', padding=10)
        goose_common.pack(fill='x')
        for row, (key, label) in enumerate((
                ('gooseneck.vertical_length_mm', '两端竖缝长度上限 / mm'),
                ('gooseneck.clearance_mm', '焊点 1、6 侧退距 / mm'),
                ('gooseneck.groove_index', '槽号（横向从小到大，双槽填 A 段槽号 1 或 2，B 取另一槽）'),
                ('gooseneck.orientation_mode', '姿态：fixed_workpiece_x固定交线X / 另两项为旧模式'),
                ('gooseneck.body_tilt_deg', '整体抬枪修正 / °（-30~30，+远离底板）'),
                ('gooseneck.side_lean_deg', '额外左右侧板外倾 / °（0~20，0为无额外修正）'),
                ('gooseneck.tool_x_positive', '工具 X 正负：true 朝相机+X / false 反向'),
                ('gooseneck.tool_z_to_body', '工具 +Z：false 枪体→TCP / true TCP→枪体'))):
            ttk.Label(goose_common, text=label).grid(row=row, column=0, sticky='w', pady=3)
            if key in GOOSENECK_CHOICES:
                widget = ttk.Combobox(goose_common, textvariable=self.vars[key],
                                      values=GOOSENECK_CHOICES[key], state='readonly', width=22)
            else:
                widget = ttk.Entry(goose_common, textvariable=self.vars[key], width=17)
            widget.grid(row=row, column=1, padx=12)
        goose_offsets = ttk.LabelFrame(goose_page, text='鹅颈槽：相机 XYZ 平移 / mm；工具局部 X/Y/Z 旋转 / °', padding=10)
        goose_offsets.pack(fill='x', pady=8)
        for column, title in enumerate(('点角色', *GOOSENECK_FIELDS)):
            ttk.Label(goose_offsets, text=title).grid(row=0, column=column, padx=5)
        for row, (role, label) in enumerate(GOOSENECK_ROLES, 1):
            ttk.Label(goose_offsets, text=f'{role} · {label}').grid(row=row, column=0, sticky='w', pady=3)
            for column, field in enumerate(GOOSENECK_FIELDS, 1):
                name = f'gooseneck.{role}.{field}'
                control = ttk.Entry(goose_offsets, textvariable=self.vars[name], width=9)
                control.grid(row=row, column=column, padx=5)
                self.pass_widgets[name] = control
        ttk.Label(goose_page, text='焊点 3 按段独立补偿，双槽时各用本槽实测点。3 侧过渡点继承本段焊点的位姿，'
                  '沿枪体方向退让，再叠加本行平移和转角。反向只改变顺序。', wraplength=930).pack(anchor='w')
        ttk.Label(goose_page, text='ROI 共用“点云与 ROI”页。鹅颈槽独立补偿不使用波纹板 offset.*。'
                  '安全点位置先继承邻接焊点补偿再叠加自身补偿。'
                  '工具 X 翻转会改变绕 Z 的角度180°，真机前须核对TCP轴。',
                  wraplength=950).pack(anchor='w')
        ttk.Label(goose_page, text='白线是TCP→枪体；当+Z为枪体→TCP时，白线与+Z相反。'
                  'fixed_workpiece_x严格固定绿色底板/黄色立面交线X；只可用roll调角，pitch/yaw和side_lean须0。'
                  '抬枪正值远离底板但会靠近前立面，负值相反；不能只看某一面判断防撞。'
                  'joint_bisector会明显向左右让枪；X为原方向的最近正交投影，也会转动。'
                  'shared且两修正角为0保持原姿态；本软件未包含完整焊枪碰撞模型。',
                  style='Safety.TLabel', wraplength=950).pack(anchor='w', pady=(8, 0))

        mode_box = ttk.LabelFrame(common_page, text='波纹板专用 · 路径算法', padding=12)
        mode_box.pack(fill='x', pady=(0, 10))
        mode_row = ttk.Frame(mode_box)
        mode_row.pack(fill='x')
        ttk.Label(mode_row, text='焊接路径模式 · path.mode').pack(side='left')
        ttk.Combobox(mode_row, textvariable=self.vars['path.mode'], values=MODES,
                     width=24, state='readonly').pack(side='left', padx=12)
        ttk.Label(mode_row, text='点焊请选择 spot_weld', style='Title.TLabel').pack(side='left')
        self.path_mode_help = tk.StringVar(value=MODE_HELP.get(self.vars['path.mode'].get(), ''))
        ttk.Label(mode_box, textvariable=self.path_mode_help, wraplength=950,
                  style='Safety.TLabel').pack(anchor='w', pady=(6, 0))
        common_box = ttk.LabelFrame(common_page, text='波纹板专用 · 常用姿态与圆角参数', padding=12)
        common_box.pack(fill='x')
        for row, (key, label, _default) in enumerate(WELD_COMMON):
            ttk.Label(common_box, text=label).grid(row=row, column=0, sticky='w', pady=4)
            ttk.Entry(common_box, textvariable=self.vars[key], width=15).grid(
                row=row, column=1, padx=(12, 18), sticky='w')
            ttk.Label(common_box, text=key, style='Muted.TLabel').grid(
                row=row, column=2, sticky='w')
        ttk.Label(common_page, text='本栏目仅用于波纹板。工件选择、相机和手眼在“工件与系统公共设置”；'
                  '鹅颈槽在独立主栏目调节，其工具轴方向开关也在鹅颈槽栏目。',
                  style='Muted.TLabel', wraplength=950).pack(anchor='w', pady=(12, 0))
        groups_box = ttk.LabelFrame(point_page, text='波纹板专用 · 工件坐标系 XYZ 点位偏移 / mm', padding=10)
        groups_box.pack(fill='both', expand=True)
        for column, title in enumerate(('参数组（预览表格会标出）', 'X', 'Y', 'Z')):
            ttk.Label(groups_box, text=title).grid(row=0, column=column, padx=(0, 12), sticky='w')
        for row, (group, defaults) in enumerate(GROUP_DEFAULTS.items(), 1):
            ttk.Label(groups_box, text=f'{GROUP_LABELS[group]} · {group}').grid(
                row=row, column=0, padx=(0, 12), pady=3, sticky='w')
            for column, axis in enumerate('xyz', 1):
                ttk.Entry(groups_box, textvariable=self.vars[f'offset.{group}.{axis}'],
                          width=15).grid(row=row, column=column, padx=(0, 12), pady=3, sticky='w')
        ttk.Label(point_page, text='对应 offset.<参数组>.x / y / z，沿波纹板工件轴，不是相机轴。'
                  '点焊使用 straight_left_waist / straight_right_waist，以及 start/end_transition；'
                  '鹅颈槽不使用本页补偿，请到“鹅颈槽参数与逐点补偿”页设置。'
                  '离线预览使用当前输入，只有最终确认才写正式 YAML。',
                  style='Muted.TLabel', wraplength=950).pack(anchor='w', pady=(10, 0))

        matrix_box = ttk.LabelFrame(handeye_tab, text='标定文件与变换约定 · handeye_bridge.yaml', padding=12)
        matrix_box.pack(fill='x')
        for row, (key, label) in enumerate((
                ('matrix_file', 'OpenCV 标定矩阵文件'),
                ('matrix_key', '矩阵键名'),
                ('matrix_direction', '矩阵方向'),
                ('matrix_translation_unit', '矩阵平移单位'))):
            ttk.Label(matrix_box, text=label).grid(row=row, column=0, sticky='w', pady=7)
            if key in ('matrix_direction', 'matrix_translation_unit'):
                choices = (('tcp_from_camera', 'camera_from_tcp') if key == 'matrix_direction'
                           else ('mm', 'm'))
                widget = ttk.Combobox(matrix_box, textvariable=self.handeye_vars[key],
                                      values=choices, width=28, state='readonly')
            else:
                widget = ttk.Entry(matrix_box, textvariable=self.handeye_vars[key],
                                   width=64 if key == 'matrix_file' else 28)
            widget.grid(row=row, column=1, sticky='w', padx=(14, 8), pady=7)
            if key == 'matrix_file':
                ttk.Button(matrix_box, text='选择文件', command=self.pick_matrix).grid(
                    row=row, column=2, sticky='w')
        ttk.Label(handeye_tab, text=(
            'tcp_from_camera：TCP ← Camera；camera_from_tcp：Camera ← TCP，桥接节点会求逆。'
            '只改变方向并不会重新标定，位置与姿态都可能明显错误。'),
            style='Safety.TLabel', wraplength=920).pack(anchor='w', pady=(12, 6))
        self.matrix_info = tk.StringVar()
        ttk.Label(handeye_tab, textvariable=self.matrix_info, font=('DejaVu Sans Mono', 10),
                  wraplength=920).pack(anchor='w', fill='x', pady=(5, 8))
        ttk.Label(handeye_tab, text=(
            f'输出坐标系：{self.handeye_params.get("output_frame_id")}；'
            f'发送 ABB：{self.handeye_params.get("send_to_abb")}；'
            f'最多点数：{self.handeye_params.get("max_trajectory_points")}。'
            '这三项及矩阵文件数值在本窗口只读，防止误操作。'),
            style='Muted.TLabel', wraplength=920).pack(anchor='w')
        ttk.Checkbutton(handeye_tab,
                        text='若修改标定文件、方向或单位：我已核对 TCP/相机坐标系和矩阵来源',
                        variable=self.matrix_verified, command=self.verify_matrix).pack(
            anchor='w', pady=(15, 0))

        ttk.Label(review_tab, text='复核当前输入', style='Title.TLabel').pack(anchor='w')
        self.pending = tk.StringVar()
        ttk.Label(review_tab, textvariable=self.pending, wraplength=930).pack(
            anchor='w', fill='x', pady=(8, 12))
        self.preview_info = tk.StringVar(value='尚未离线预览。若不修改参数且不选 PLY，可直接确认沿用原配置。')
        ttk.Label(review_tab, textvariable=self.preview_info, wraplength=930).pack(
            anchor='w', fill='x')
        self.warning_info = tk.StringVar(value='')
        ttk.Label(review_tab, textvariable=self.warning_info, style='Safety.TLabel',
                  wraplength=930).pack(anchor='w', fill='x', pady=(7, 0))
        ttk.Label(review_tab, text=(
            '预览成功后：原始 result.ply 会尝试在 VS Code 打开；独立表格可按偏移组筛选，'
            '并高亮单个 P 点。若修改任何输入值，需重新预览。'),
            style='Muted.TLabel', wraplength=930).pack(anchor='w', pady=(12, 0))
        self.auto_open_result = tk.BooleanVar(value=True)
        ttk.Checkbutton(review_tab, text='预览完成后自动在 VS Code 打开原始 result.ply',
                        variable=self.auto_open_result).pack(anchor='w', pady=(12, 5))
        ttk.Label(review_tab, text='本次启动的预览历史（每次结果单独保留，不覆盖上一版）：').pack(
            anchor='w', pady=(12, 3))
        self.history_listbox = tk.Listbox(review_tab, height=7, exportselection=False,
                                          background='white', foreground='#1c2b39',
                                          selectbackground='#d3eeeb')
        self.history_listbox.pack(fill='x')
        self.history_listbox.bind('<Double-Button-1>', lambda _event: self.open_history())
        ttk.Button(review_tab, text='打开选中历史结果', command=self.open_history).pack(
            anchor='w', pady=(8, 0))

        ttk.Button(footer, text='取消本次启动', command=self.cancel).pack(side='left')
        self.preview_button = ttk.Button(footer, text='用当前参数离线预览',
                                         style='Accent.TButton', command=self.preview)
        self.preview_button.pack(side='right', padx=(8, 0))
        self.approve_button = ttk.Button(footer, text=('保存配置并结束离线验证' if self.offline_only else
                                         '确认配置并启动自动链路'),
                                         style='Accent.TButton', command=self.approve)
        self.approve_button.pack(side='right', padx=(8, 0))
        self.multi_roi.trace_add('write', self.mark_changed)
        self.root.bind('<Control-Return>', lambda _event: self.preview())
        for key, variable in self.vars.items():
            variable.trace_add('write', self.backend_changed if key == 'pipeline.algorithm' else self.mark_changed)
        for variable in self.camera_vars.values():
            variable.trace_add('write', self.mark_changed)
        for variable in self.handeye_vars.values():
            variable.trace_add('write', self.mark_handeye_changed)
        self.update_matrix_info()
        if self.vars['pipeline.algorithm'].get() == 'gooseneck' and not self.goose_profile_loaded:
            self.backend_changed()
        self.update_review()

    def build_multi_roi_panel(self, parent):
        box = ttk.LabelFrame(parent, text='同一帧多 ROI · 离线预览 / 双区点焊', padding=12)
        box.pack(fill='x', pady=(12, 0))
        ttk.Checkbutton(box, text='启用区域列表（覆盖上方单 ROI，依列表顺序处理）',
                        variable=self.multi_roi).pack(anchor='w')
        ttk.Label(box, text='拍照只需一帧完整 PLY；已裁掉的点无法恢复。每个区域必须保留足够的底面/侧面支撑。'
                  '人工启动支持两个分开的点焊区。确认前核对第一区退枪到第二区进枪的通道。',
                  wraplength=900, style='Safety.TLabel').pack(anchor='w', pady=6)
        buttons = ttk.Frame(box)
        buttons.pack(fill='x')
        ttk.Button(buttons, text='在已选 PLY 中画一个区域', command=self.open_roi_editor).pack(side='left')
        ttk.Button(buttons, text='复制上方单 ROI 到编辑框', command=self.copy_single_roi).pack(side='left', padx=8)
        fields = ttk.Frame(box)
        fields.pack(fill='x', pady=6)
        ttk.Label(fields, text='区域名').grid(row=0, column=0, sticky='w')
        ttk.Entry(fields, textvariable=self.region_name, width=16).grid(row=0, column=1, sticky='w')
        for row, axis in enumerate('xyz', 1):
            ttk.Label(fields, text=f'{axis.upper()} min / max (mm)').grid(row=row, column=0, sticky='w')
            for col, bound in enumerate(('min', 'max'), 1):
                ttk.Entry(fields, textvariable=self.region_vars[f'roi.{bound}_{axis}'], width=16).grid(
                    row=row, column=col, padx=(0, 10), pady=2)
        actions = ttk.Frame(box)
        actions.pack(fill='x', pady=4)
        for label, command in (('加入区域列表', self.add_region), ('更新选中区域', self.update_region),
                               ('载入选中区域', self.load_region), ('删除选中区域', self.delete_region)):
            ttk.Button(actions, text=label, command=command).pack(side='left', padx=(0, 6))
        self.region_list = tk.Listbox(box, height=4, exportselection=False)
        self.region_list.pack(fill='x', pady=5)
        self.region_list.bind('<Double-Button-1>', lambda _e: self.load_region())
        self.refresh_regions()
        ttk.Label(box, text='操作：画区后 S 保存、Q 退出 → 加入区域列表 → 画第二区 → 加入列表 → '
                  '底部“用当前参数离线预览”。成功结果按区域列在“复核与启动”的历史列表。'
                  'offline 保存供下次预览；人工启动的双区配置只在本次运行中生效。',
                  wraplength=900, style='Muted.TLabel').pack(anchor='w', pady=(4, 0))

    def batch_enabled(self):
        return hasattr(self, 'multi_roi') and self.multi_roi.get()

    def dual_run_records(self):
        regions = validate_regions(self.roi_regions)
        if (len(regions) != 2 or self.vars['pipeline.algorithm'].get() != 'corrugated'
                or self.vars['path.mode'].get() != 'spot_weld'):
            raise ValueError('双区自动运行需要选择 corrugated、spot_weld，并加入两个区域')
        a, b = regions
        if not any(float(a[f'roi.max_{axis}']) < float(b[f'roi.min_{axis}']) or
                   float(b[f'roi.max_{axis}']) < float(a[f'roi.min_{axis}']) for axis in 'xyz'):
            raise ValueError('两个点焊 ROI 应留出间隔，不能重叠或接触')
        return [','.join([r['name'], *[r[key] for key in BOUND_KEYS]]) for r in regions]

    def batch_profile_changes(self):
        if not hasattr(self, 'roi_profile_path') or not self.offline_only:
            return False
        old = yaml.safe_load(self.roi_profile_original) or {}
        return profile_text(self.batch_enabled(), self.roi_regions) != profile_text(
            old.get('enabled', False), old.get('regions', []))

    def copy_single_roi(self):
        for key, var in self.region_vars.items():
            var.set(self.vars[key].get())

    def edited_region(self):
        return {'name': self.region_name.get().strip(),
                **{key: var.get().strip() for key, var in self.region_vars.items()}}

    def refresh_regions(self):
        self.region_list.delete(0, 'end')
        for region in self.roi_regions:
            self.region_list.insert('end', region['name'] + '   ' + '  '.join(
                f'{axis.upper()}[{region[f"roi.min_{axis}"]}, {region[f"roi.max_{axis}"]}]'
                for axis in 'xyz'))

    def add_region(self):
        try:
            self.roi_regions = validate_regions(self.roi_regions + [self.edited_region()])
            self.refresh_regions()
            self.region_name.set(next(f'ROI_{i}' for i in range(1, 10)
                                     if f'ROI_{i}' not in {r['name'] for r in self.roi_regions}))
            self.mark_changed()
        except (ValueError, KeyError) as exc:
            messagebox.showerror('区域未加入', str(exc), parent=self.root)

    def selected_region(self):
        selection = self.region_list.curselection()
        if not selection:
            raise ValueError('请先在区域列表选中一项')
        return selection[0]

    def update_region(self):
        try:
            regions = list(self.roi_regions)
            regions[self.selected_region()] = self.edited_region()
            self.roi_regions = validate_regions(regions)
            self.refresh_regions()
            self.mark_changed()
        except (ValueError, KeyError) as exc:
            messagebox.showerror('区域未更新', str(exc), parent=self.root)

    def load_region(self):
        try:
            region = self.roi_regions[self.selected_region()]
            self.region_name.set(region['name'])
            for key, var in self.region_vars.items():
                var.set(region[key])
        except ValueError as exc:
            messagebox.showinfo('载入区域', str(exc), parent=self.root)

    def delete_region(self):
        try:
            del self.roi_regions[self.selected_region()]
            self.refresh_regions()
            self.mark_changed()
        except ValueError as exc:
            messagebox.showinfo('删除区域', str(exc), parent=self.root)

    def open_roi_editor(self):
        if self.viewer_running or self.ply is None or not self.ply.is_file():
            messagebox.showinfo('先选择完整点云', '请先选择历史 PLY 或保存一帧完整点云，且关闭已有预览。', parent=self.root)
            return
        exe = self.workspace / 'x86_chishine_live_viewer/build/chishine_live_viewer'
        command = [str(exe), '--input-ply', str(self.ply.resolve()), '--fullscreen', 'true',
                   '--snapshot-manifest', str(self.manifest), '--max-display-points', '150000',
                   '--roi', 'true']
        try:
            region = validate_regions([self.edited_region()])[0]
            for key in BOUND_KEYS:
                command += ['--' + key.replace('.', '-').replace('_', '-'), region[key]]
            self.start_viewer(command, offline_editor=True)
        except Exception as exc:
            messagebox.showerror('离线画区失败', str(exc), parent=self.root)

    def mark_changed(self, *_args):
        self.preview_signature = None
        self.update_review()

    def backend_changed(self, *_args):
        # First explicit selection in an old corrugated-only YAML: seed absent,
        # untouched fields from the independent goose profile. Never write here.
        if self.vars['pipeline.algorithm'].get() == 'gooseneck' and not self.goose_profile_loaded:
            self.goose_profile_loaded = True
            profile = self.workspace / 'src/weld_seam_perception/config/gooseneck.yaml'
            if profile.is_file():
                recommended = active_overrides(profile.read_text(encoding='utf-8'))
                for key, default in GOOSENECK_DEFAULTS.items():
                    if key not in self.original and self.vars[key].get() == default:
                        self.vars[key].set(recommended.get(key, default))
                self.status.set('首次切换鹅颈槽：已载入独立配置中的缺省参数至当前输入；预览后最终确认才保存。')
        self.mark_changed()

    def mark_handeye_changed(self, *_args):
        self.matrix_verified.set(False)
        self.verified_matrix_digest = None
        self.preview_signature = None
        self.update_matrix_info()
        self.update_review()

    def verify_matrix(self):
        if self.matrix_verified.get():
            try:
                _values, _matrix, self.verified_matrix_digest = self.handeye_values()
            except (ValueError, OSError) as exc:
                self.matrix_verified.set(False)
                self.verified_matrix_digest = None
                messagebox.showerror('手眼矩阵不可用', str(exc), parent=self.root)
        else:
            self.verified_matrix_digest = None
        self.update_review()

    def pick_matrix(self):
        name = filedialog.askopenfilename(
            title='选择手眼标定 OpenCV YAML',
            filetypes=[('YAML 标定矩阵', '*.yaml *.yml'), ('所有文件', '*.*')],
            parent=self.root)
        if name:
            self.handeye_vars['matrix_file'].set(name)

    def handeye_values(self):
        values = {key: var.get().strip() for key, var in self.handeye_vars.items()}
        if not re.fullmatch(r'[A-Za-z_]\w*', values['matrix_key']):
            raise ValueError('矩阵键名只能使用字母、数字和下划线')
        if values['matrix_direction'] not in ('tcp_from_camera', 'camera_from_tcp'):
            raise ValueError('手眼矩阵方向必须明确选择 TCP←Camera 或 Camera←TCP')
        if values['matrix_translation_unit'] not in ('mm', 'm'):
            raise ValueError('手眼矩阵平移单位只能选择 mm 或 m')
        matrix_path = Path(values['matrix_file']).expanduser()
        if not matrix_path.is_absolute():
            matrix_path = self.workspace / matrix_path
        matrix_path = matrix_path.resolve(strict=True)
        values['matrix_file'] = str(matrix_path)
        matrix, digest = inspect_handeye_matrix(matrix_path, values['matrix_key'])
        return values, matrix, digest

    def handeye_changes(self):
        values, matrix, digest = self.handeye_values()
        changes = {key: value for key, value in values.items()
                   if value != str(self.handeye_params[key])}
        return changes, matrix, digest

    def update_matrix_info(self):
        try:
            values, matrix, _digest = self.handeye_values()
            lines = ['已验证右手刚体矩阵（未改写矩阵文件）：']
            lines.extend('  '.join(f'{number: .6f}' for number in row) for row in matrix)
            lines.append(f'平移 {matrix[:3, 3].tolist()} {values["matrix_translation_unit"]}；'
                         f'解释为 {values["matrix_direction"]}。')
            self.matrix_info.set('\n'.join(lines))
        except (ValueError, OSError) as exc:
            self.matrix_info.set(f'标定矩阵不可用：{exc}')

    def update_pass_controls(self):
        mode = self.vars['gooseneck.pass_mode'].get()
        for key, widget in self.pass_widgets.items():
            enabled = role_enabled(key.split('.')[1], mode)
            normal = 'readonly' if key in GOOSENECK_CHOICES else 'normal'
            widget.configure(state=normal if enabled else 'disabled')
        if mode == 'single':
            self.pass_hint.set('过渡 → 1 → 2 → 3 → 4 → 5 → 6 → 过渡')
            return
        paths = []
        dual = mode == 'dual_groove'
        if dual:
            try:
                slot = float(self.vars['gooseneck.groove_index'].get())
            except ValueError:
                slot = None
            if slot not in (1, 2):
                self.pass_hint.set('请在下方填写 A 段槽号 1 或 2。')
                return
        for name, numbers in [('a', '123'), ('b', '3456')]:
            if mode not in ('split', 'dual_groove', 'pass_' + name):
                continue
            if self.vars[f'gooseneck.pass_{name}_direction'].get() == 'reverse':
                numbers = numbers[::-1]
            prefix = f"槽 {int(slot if name == 'a' else 3-slot)} · " if dual else ''
            paths.append(prefix + name.upper() + ' 段  过渡 → ' + ' → '.join(numbers) + ' → 过渡')
        if dual:
            paths.append('P5 → P6 跨槽，须核对整段净空及 ABB 分段起熄弧。')
        elif mode == 'split':
            paths.append('P5、P6 为转场点。ABB 只接收位姿，需由控制器分段起熄弧。')
        self.pass_hint.set('    |    '.join(paths))

    def update_review(self):
        self.update_pass_controls()
        if self.batch_enabled() and self.offline_only:
            self.approve_button.configure(text='保存离线分区并退出')
        elif self.batch_enabled():
            self.approve_button.configure(text='确认双区点焊并等待 ABB')
        else:
            self.approve_button.configure(text=('保存配置并结束离线验证' if self.offline_only else
                                               '确认配置并启动自动链路'))
        if hasattr(self, 'path_mode_help'):
            self.path_mode_help.set(MODE_HELP.get(self.vars['path.mode'].get(), '未知路径模式'))
        if hasattr(self, 'algorithm_scope'):
            self.algorithm_scope.set(algorithm_scope_text(
                self.vars['pipeline.algorithm'].get(), self.config_path))
        try:
            changes = self.changes()
            camera_changes = self.camera_changes()
            handeye_changes, _matrix, matrix_digest = self.handeye_changes()
            profile_changed = self.batch_profile_changes()
            if self.batch_enabled() and not self.offline_only:
                self.dual_run_records()
        except (ValueError, KeyError, OSError) as exc:
            self.pending.set(f'输入尚未有效：{exc}')
            self.approve_button.configure(state='disabled')
            return
        if changes or camera_changes or handeye_changes or profile_changed:
            weld_names = '、'.join(changes) if changes else '无'
            camera_names = '、'.join(camera_changes) if camera_changes else '无'
            self.pending.set(
                f'相机待写入 {len(camera_changes)} 项：{camera_names}\n'
                f'焊缝待写入 {len(changes)} 项：{weld_names}\n'
                f'手眼待写入 {len(handeye_changes)} 项：{", ".join(handeye_changes) if handeye_changes else "无"}\n'
                f'离线分区列表：{"待保存" if profile_changed else "未改动"}；'
                '只有最终确认后才写入相应 src 配置 YAML。')
        else:
            self.pending.set('当前输入与启动时三份 YAML 一致；确认时不会重写配置文件。')
        preview_needed = bool(changes or self.ply is not None or self.batch_enabled())
        if self.batch_enabled() and self.offline_only:
            self.pending.set('多区结果使用当前输入。确认仅保存分区列表，现场算法、相机和手眼 YAML 保持原值。')
        elif self.batch_enabled():
            self.pending.set('双区按列表顺序组成一条点列。本次焊缝参数另存到启动会话，相机/手眼改动按常规流程确认。')
        try:
            preview_current = self.preview_signature == self.signature(
                changes, camera_changes, handeye_changes, matrix_digest)
        except OSError as exc:
            self.pending.set(f'已选点云文件不可用：{exc}')
            self.approve_button.configure(state='disabled')
            return
        if preview_needed and not preview_current:
            self.approve_button.configure(state='disabled')
            self.preview_info.set('当前输入尚未通过离线预览；请先用最新值生成结果，再确认。')
            self.warning_info.set('')
        elif not handeye_changes and matrix_digest != self.initial_matrix_hash:
            self.approve_button.configure(state='disabled')
            self.preview_info.set('矩阵文件在窗口打开后发生变化；请重新启动并复核标定。')
            self.warning_info.set('')
        elif handeye_changes and (not self.matrix_verified.get() or
                                 self.verified_matrix_digest != matrix_digest):
            self.approve_button.configure(state='disabled')
            self.preview_info.set('手眼参数已修改；请先核对矩阵文件、方向和单位，再勾选标定确认。')
            self.warning_info.set('离线焊缝预览不验证手眼标定方向或机器人可达性。')
        else:
            self.approve_button.configure(state='normal')
            if preview_current and self.preview_rows is not None:
                self.preview_info.set(
                    f'当前输入已预览：{getattr(self, "batch_summary", "") or str(len(self.preview_rows)) + " 个轨迹点"}；'
                    f'结果在 {self.preview_result_ply}。')
                self.warning_info.set('\n'.join(self.preview_warnings))
            else:
                self.preview_info.set(
                    '相机参数已校验，但没有点云可离线验收成像；确认后仍须现场核对。'
                    if camera_changes else
                    '无需修改或预览；可直接沿用已有 YAML 启动自动链路。')
                self.warning_info.set('')

    def changes(self):
        wanted = {}
        for key, var in self.vars.items():
            value = var.get().strip()
            if key.startswith('roi.') and key != 'roi.enable':
                value = finite_or_infinity(value)
            elif key.startswith('offset.'):
                number = float(value)
                if not math.isfinite(number) or abs(number) > 100:
                    raise ValueError(f'{key} 必须是有限数，绝对值不超过 100 mm')
                value = format(number, '.9g')
            elif key.startswith('gooseneck.') and key not in GOOSENECK_CHOICES:
                value = format(float(value), '.15g')
            elif key == 'path.rounded_corner_point_count':
                count = int(value)
                if str(count) != value or count < 1 or count > 9 or count % 2 != 1:
                    raise ValueError('内部圆角点数必须是 1–9 内的奇数')
            elif key in {item[0] for item in WELD_COMMON}:
                number = float(value)
                if not math.isfinite(number):
                    raise ValueError(f'{key} 必须是有限数')
                if key.endswith('work_angle_deg') and not 0 < number < 90:
                    raise ValueError(f'{key} 必须在 0–90° 之间（不含端点）')
                if key.endswith('lead_angle_deg') and abs(number) >= 85:
                    raise ValueError(f'{key} 必须在 -85–85° 之间（不含端点）')
                if key == 'path.rounded_corner_spacing' and not 0 < number <= 50:
                    raise ValueError('圆角采样间距必须大于 0 且不超过 50 mm')
                if key.startswith('feature.safe_transition_') and not 0 <= number <= 100:
                    raise ValueError('安全点抬离距离必须在 0–100 mm')
                value = format(number, '.9g')
            wanted[key] = value
        if wanted['roi.enable'] not in ('true', 'false') or wanted['path.mode'] not in MODES:
            raise ValueError('ROI 开关或算法模式无效')
        if wanted.get('pipeline.algorithm', 'corrugated') not in BACKENDS:
            raise ValueError('工件算法选择无效')
        validate_gooseneck(wanted)
        for axis in 'xyz':
            if float(wanted[f'roi.min_{axis}']) > float(wanted[f'roi.max_{axis}']):
                raise ValueError(f'ROI {axis.upper()} 最小值大于最大值')
        if (float(wanted['feature.safe_transition_offset_y']) <= 0 and
                float(wanted['feature.safe_transition_offset_z']) <= 0):
            raise ValueError('安全点 +Y 和 +Z 不可同时为 0')
        changes = {}
        for key, value in wanted.items():
            # Freeze the two independent corrections when splitting an old profile.
            # An explicit zero must override a non-zero legacy corner_2 correction.
            if key.startswith(('gooseneck.pass_a_weld_3.', 'gooseneck.pass_b_weld_3.')) and key not in self.original:
                if wanted.get('gooseneck.pass_mode', 'single') != 'single':
                    changes[key] = value
                continue
            previous = self.original.get(key, PARAMETER_DEFAULTS.get(key, value))
            if (key.startswith('offset.') or
                    (key.startswith('gooseneck.') and key not in GOOSENECK_CHOICES) or
                    (key.startswith('roi.') and key != 'roi.enable') or
                    key in {item[0] for item in WELD_COMMON}):
                # YAML often spells the same number as 1.000 or 188.380. Do not
                # silently rewrite tuned values when the operator did not edit them.
                changed = float(value) != float(previous)
            else:
                changed = value != previous
            if changed:
                changes[key] = value
        return changes

    def current_camera_params(self):
        params = dict(self.camera_params)
        for key, _label in CAMERA_FIELDS:
            value = self.camera_vars[key].get().strip()
            try:
                if key in ('depth_min_mm', 'depth_max_mm', 'capture_max_attempts'):
                    number = int(value)
                    if str(number) != value:
                        raise ValueError()
                else:
                    number = float(value)
                    if not math.isfinite(number):
                        raise ValueError()
            except ValueError as exc:
                raise ValueError(f'相机 {key} 必须输入有效数值') from exc
            params[key] = number
        if not 0 <= params['depth_min_mm'] < params['depth_max_mm']:
            raise ValueError('相机深度范围必须满足 0 ≤ 下限 < 上限')
        if params['depth_gain'] < 0 or params['depth_exposure'] <= 0 or params['depth_frame_time'] <= 0:
            raise ValueError('增益必须 ≥ 0；曝光与帧时间必须 > 0')
        if params['depth_exposure'] > params['depth_frame_time']:
            raise ValueError('曝光时间不能超过帧时间')
        if params['capture_max_attempts'] < 1 or not 0 <= params['min_valid_depth_ratio'] < 1:
            raise ValueError('重拍次数须 ≥ 1；最小有效深度比例须在 [0,1)')
        return params

    def camera_changes(self):
        params = self.current_camera_params()
        return {key: str(params[key]) for key, _label in CAMERA_FIELDS
                if params[key] != self.camera_params[key]}

    def open_viewer(self):
        if self.viewer_running:
            messagebox.showinfo('相机预览', '实时点云窗口已经打开，请在该窗口调 ROI 并按 S 保存。')
            return
        exe = self.workspace / 'x86_chishine_live_viewer/build/chishine_live_viewer'
        if not exe.is_file():
            messagebox.showerror('预览程序缺失', f'请先构建：{exe}')
            return
        try:
            camera_params = self.current_camera_params()
            roi_values = {key: self.vars[key].get().strip() for key in ROI_KEYS}
            command = viewer_command(
                exe, camera_save_directory(camera_params), self.manifest,
                camera_params, roi_values)
            if self.batch_enabled():
                command += ['--save-full-cloud', 'true']
            self.start_viewer(command, offline_editor=False)
        except Exception as exc:
            messagebox.showerror('相机预览失败', str(exc))

    def start_viewer(self, command, offline_editor=False):
        self.viewer_manifest_time = (self.manifest.stat().st_mtime_ns
                                     if self.manifest.is_file() else None)
        self.viewer_saved_this_run = False
        self.viewer_is_roi_editor = offline_editor
        self.status.set('点云窗口：T/B、X/Y/Z、N/M、[ ] 调 ROI；S 回填编辑框，Q 退出后加入区域列表。'
                        if offline_editor else
                        ('多 ROI：S 保存完整一帧（不裁剪），Q 退出后在同一 PLY 上分别画区。'
                         if self.batch_enabled() else 'S 保存当前 ROI 点云并回填，Q 退出后可离线预览。'))
        with self.viewer_log.open('w', encoding='utf-8') as log:
            self.viewer_process = subprocess.Popen(command, env=camera_direct_environment(),
                                                   stdout=log, stderr=subprocess.STDOUT)
        self.viewer_running = True
        self.root.after(200, self.poll_viewer)

    def import_viewer_snapshot(self):
        if not self.manifest.is_file():
            return
        modified = self.manifest.stat().st_mtime_ns
        if self.viewer_manifest_time is not None and modified <= self.viewer_manifest_time:
            return
        data = yaml.safe_load(self.manifest.read_text(encoding='utf-8'))
        ply = Path(data['ply'])
        if not ply.is_file():
            raise ValueError(f'实时预览清单指向的 PLY 不存在：{ply}')
        self.viewer_manifest_time = modified
        self.viewer_saved_this_run = True
        self.ply = ply
        self.ply_label.configure(text=f'已保存：{ply}')
        destination = (self.region_vars if getattr(self, 'viewer_is_roi_editor', False)
                       or (self.batch_enabled() and data.get('full_cloud_saved')) else self.vars)
        for key in ROI_KEYS:
            if key in data and key in destination:
                destination[key].set(str(data[key]).lower())
        self.preview_signature = None
        self.status.set('ROI 已回填到多区编辑框，未自动加入列表；Q 退出后请点击“加入区域列表/更新选中区域”。'
                        if destination is not self.vars else
                        '按 S 保存的 ROI 已回填到表单；按 Q 退出点云窗口后可离线生成结果。')
        self.update_review()

    def poll_viewer(self):
        try:
            self.import_viewer_snapshot()
        except Exception as exc:
            self.status.set(f'读取相机保存结果失败：{exc}')
        process = self.viewer_process
        if process is None:
            return
        returncode = process.poll()
        if returncode is None:
            self.root.after(200, self.poll_viewer)
            return
        self.viewer_process = None
        self.viewer_running = False
        self.root.lift()
        self.root.focus_force()
        if returncode != 0:
            detail = viewer_log_tail(self.viewer_log)
            reason = ('查看器发生段错误（可能是显卡/VTK 窗口问题）。'
                      if returncode == -11 else '查看器启动或运行失败。')
            if self.viewer_saved_this_run:
                self.status.set(
                    f'ROI/PLY 已成功保存并回填；查看器退出码 {returncode} 异常，'
                    f'本次结果仍可离线预览。日志：{self.viewer_log}')
            else:
                messagebox.showerror(
                    '相机预览失败',
                    f'{reason}\n退出码：{returncode}\n'
                    f'日志：{self.viewer_log}\n\n{detail or "日志没有更多输出"}',
                    parent=self.root)
        elif not self.viewer_saved_this_run:
            self.status.set('预览已退出但没有新保存的 PLY；仍使用之前选择的点云。')

    def pick_ply(self):
        name = filedialog.askopenfilename(filetypes=[('PLY 点云', '*.ply')])
        if name:
            self.ply = Path(name)
            self.ply_label.configure(text=f'离线 PLY：{name}')
            self.preview_signature = None
            self.update_review()

    def clear_ply(self):
        self.ply = None
        self.ply_label.configure(text='未选择 PLY；若未改参数，可直接沿用现有 YAML。')
        self.preview_signature = None
        self.update_review()

    def open_history(self):
        selected = self.history_listbox.curselection()
        if not selected:
            messagebox.showinfo('预览历史', '请先选中一条历史预览。', parent=self.root)
            return
        item = self.preview_history[selected[0]]
        if 'error' in item:
            messagebox.showerror('区域提取失败', f"{item['error']}\n日志 {item['log']}", parent=self.root)
            return
        if self.preview_window is not None and self.preview_window.window.winfo_exists():
            self.preview_window.window.destroy()
        self.preview_window = PreviewWindow(self.root, item['result_ply'], item['rows'])
        self.preview_window.open_ply(item['result_ply'])

    def signature(self, changes, camera_changes=None, handeye_changes=None,
                  matrix_digest=None):
        if self.ply is None:
            file_identity = None
        else:
            stat = self.ply.stat()
            file_identity = (str(self.ply.resolve()), stat.st_size, stat.st_mtime_ns)
        return (file_identity, tuple(sorted(changes.items())),
                tuple(sorted((camera_changes or {}).items())),
                tuple(sorted((handeye_changes or {}).items())), matrix_digest,
                self.batch_enabled(),
                profile_text(True, self.roi_regions) if self.batch_enabled() else None)

    def preview_batch(self, overrides, config_file, changes, camera_changes,
                      handeye_changes, matrix_digest):
        self.preview_signature = None
        self.approve_button.configure(state='disabled')
        prefix = f'operator_preview_{self.preview_index:03d}'
        report, manifest = run_roi_batch(
            self.workspace, self.ply, self.session, prefix, overrides, self.roi_regions,
            config_file, on_region=self.show_batch_progress)
        self.batch_summary = ' / '.join(f'{r["name"]}: {r["points"]}点'
                                        for r in report['regions'])
        successful = []
        for item in report['regions']:
            if not item['success']:
                self.history_listbox.insert('end', f'{prefix} · {item["name"]} · 失败，见 {item["log"]}')
                self.preview_history.append({'error': item.get('error'), 'log': item['log']})
                continue
            result_ply = Path(item['result_ply'])
            with Path(item['csv']).open(newline='', encoding='utf-8') as stream:
                rows = list(csv.DictReader(stream))
            history = {'result_ply': result_ply, 'rows': rows, 'region': item['roi'],
                       'source_ply': self.ply, 'changes': dict(changes)}
            self.preview_history.append(history)
            self.history_listbox.insert('end', f'{prefix} · {item["name"]} · {len(rows)} 点 · '
                                               f'{item["elapsed_ms"]} ms')
            successful.append(history)
        # Inspect a successful region even if another failed; never mark the
        # entire batch approved on a partial success or reuse an old signature.
        self.preview_warnings = [f'{r["name"]}: {w}' for r in report['regions']
                                 for w in r.get('warnings', [])]
        if successful:
            first = successful[0]
            self.preview_rows, self.preview_result_ply = first['rows'], first['result_ply']
            if self.preview_window is not None and self.preview_window.window.winfo_exists():
                self.preview_window.window.destroy()
            self.preview_window = PreviewWindow(self.root, first['result_ply'], first['rows'])
            if self.auto_open_result.get():
                self.preview_window.open_ply(first['result_ply'])
        if not report['success']:
            raise RuntimeError('部分区域未成功；成功区域仍保留在预览历史。\n' + str(manifest) + '\n' +
                               '\n'.join(f'{r["name"]}: {r.get("error", "")}'
                                         for r in report['regions'] if not r['success']))
        self.batch_points = sum(r['points'] for r in report['regions'])
        if not self.offline_only:
            self.dual_run_records()
            if self.batch_points > int(self.handeye_params['max_trajectory_points']):
                raise ValueError('两区预览总点数超过 ABB 配置容量')
        self.preview_signature = self.signature(changes, camera_changes, handeye_changes, matrix_digest)
        self.status.set(f'多区完成：{self.batch_summary}；共 {report["elapsed_ms"]} ms。'
                        f'各区独立结果见复核页预览历史；清单：{manifest}')
        self.update_review()

    def show_batch_progress(self, name):
        self.status.set(f'正在离线处理 {name}，使用同一份原始 PLY；不会发送 ABB。')
        self.root.update_idletasks()

    def preview(self):
        try:
            if self.viewer_running or self.ply is None or not self.ply.is_file():
                raise ValueError('请先选择历史 PLY，或在实时预览中按 S 保存并按 Q 退出')
            changes = self.changes()
            camera_changes = self.camera_changes()
            handeye_changes, _matrix, matrix_digest = self.handeye_changes()
            overrides = dict(self.original)
            overrides.update(changes)
            self.preview_index += 1
            prefix = f'operator_preview_{self.preview_index:03d}'
            config_file = yaml.safe_load(self.original_text)[
                'weld_seam_node']['ros__parameters'].get('config_file', '')
            if self.batch_enabled():
                return self.preview_batch(overrides, config_file, changes, camera_changes,
                                          handeye_changes, matrix_digest)
            self.batch_summary = ''
            command = preview_command(self.workspace, self.ply, self.session,
                                      prefix, overrides, config_file)
            started = time.perf_counter()
            result = subprocess.run(command, capture_output=True, text=True, timeout=60)
            warnings = [line.strip() for line in (result.stdout + '\n' + result.stderr).splitlines()
                        if line.strip().startswith('WARNING:')]
            log_path = self.session / f'extract_{self.preview_index:03d}.log'
            log_path.write_text(
                result.stdout + '\n' + result.stderr, encoding='utf-8')
            if result.returncode:
                guidance = preview_failure_explanation(
                    result.stdout + '\n' + result.stderr)
                raise RuntimeError(f'算法失败，见 {log_path}\n'
                                   + (guidance + '\n\n' if guidance else '')
                                   + (result.stderr or result.stdout)[-1000:])
            csv_path = self.session / f'{prefix}_features.csv'
            with csv_path.open(newline='', encoding='utf-8') as stream:
                rows = list(csv.DictReader(stream))
            if not 1 <= len(rows) <= 100:
                raise ValueError(f'点数 {len(rows)} 超过 ABB 的 100 点限制或为空')
            result_ply = self.session / f'{prefix}_result.ply'
            if self.preview_window is not None and self.preview_window.window.winfo_exists():
                self.preview_window.window.destroy()
            self.preview_window = PreviewWindow(self.root, result_ply, rows)
            self.preview_signature = self.signature(
                changes, camera_changes, handeye_changes, matrix_digest)
            self.preview_rows = rows
            self.preview_warnings = warnings
            self.preview_result_ply = result_ply
            self.preview_history.append({
                'result_ply': result_ply, 'rows': rows,
                'source_ply': self.ply, 'changes': dict(changes),
                'camera_changes': dict(camera_changes),
                'handeye_changes': dict(handeye_changes),
            })
            self.history_listbox.insert(
                'end', f'{prefix} · {len(rows)} 点 · 变更 {len(changes)} 项 · '
                       f'{self.ply.name}')
            self.history_listbox.selection_clear(0, 'end')
            self.history_listbox.selection_set('end')
            self.status.set(f'预览成功：{len(rows)} 点，耗时 {1000 * (time.perf_counter()-started):.1f} ms；'
                            f'原始 result.ply：{result_ply}；表格可按偏移组筛选并单点高亮。')
            self.update_review()
            if self.auto_open_result.get():
                self.preview_window.open_ply(result_ply)
        except Exception as exc:
            self.preview_signature = None
            self.update_review()
            messagebox.showerror('离线预览失败', str(exc))

    def approve(self):
        try:
            dual_runtime = self.batch_enabled() and not self.offline_only
            if dual_runtime:
                records = self.dual_run_records()
                if not os.environ.get('CIMC_RUNTIME_WELD_FILE'):
                    raise ValueError('请从 camera_weld_operator_abb.launch.py 人工模式启动')
            if self.viewer_running:
                raise ValueError('请先按 Q 关闭相机预览，释放相机连接')
            changes = self.changes()
            camera_changes = self.camera_changes()
            handeye_changes, _matrix, matrix_digest = self.handeye_changes()
            if ((changes or self.ply is not None or self.batch_enabled()) and
                    self.preview_signature != self.signature(
                        changes, camera_changes, handeye_changes, matrix_digest)):
                raise ValueError('已选择 PLY 或修改参数；必须针对当前数值成功预览后才能确认')
            if self.batch_enabled() and self.offline_only:
                current = (self.roi_profile_path.read_text(encoding='utf-8')
                           if self.roi_profile_path.exists() else '')
                if current != self.roi_profile_original:
                    raise ValueError('离线分区配置已被其他程序修改，请重新打开窗口')
                if not messagebox.askyesno('保存离线分区', f'{self.batch_summary}\n保存区域到 '
                                           f'{self.roi_profile_path} 并退出？现场参数保持原值。',
                                           parent=self.root):
                    return
                if self.batch_profile_changes():
                    (self.session / 'operator_roi_profiles.before.yaml').write_text(current, encoding='utf-8')
                    with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', delete=False,
                                                     dir=self.roi_profile_path.parent) as temporary:
                        temporary.write(profile_text(True, self.roi_regions))
                    os.replace(temporary.name, self.roi_profile_path)
                self.approved = True
                self.root.destroy()
                return
            if handeye_changes and (not self.matrix_verified.get() or
                                     self.verified_matrix_digest != matrix_digest):
                raise ValueError('手眼参数已改变：须核对矩阵、方向和单位并勾选标定确认')
            if not handeye_changes and matrix_digest != self.initial_matrix_hash:
                raise ValueError('标定矩阵文件在窗口打开后发生变化；请重新启动以复核')
            current_text = self.config_path.read_text(encoding='utf-8')
            camera_text = self.camera_path.read_text(encoding='utf-8')
            handeye_text = self.handeye_path.read_text(encoding='utf-8')
            if hashlib.sha256(current_text.encode()).hexdigest() != self.original_hash:
                raise ValueError('YAML 被其他程序修改；为避免覆盖请取消并重新启动')
            if hashlib.sha256(camera_text.encode()).hexdigest() != self.camera_hash:
                raise ValueError('camera.yaml 在窗口打开后被修改；请重新启动以核对成像参数')
            if hashlib.sha256(handeye_text.encode()).hexdigest() != self.handeye_hash:
                raise ValueError('handeye_bridge.yaml 在窗口打开后被修改；请重新启动以复核标定')
            profile_changed = self.batch_profile_changes()
            if profile_changed and ((self.roi_profile_path.read_text(encoding='utf-8')
                                     if self.roi_profile_path.is_file() else '') != self.roi_profile_original):
                raise ValueError('离线分区配置已被其他程序修改，请重新打开窗口')
            proposed_weld = replace_active_overrides(current_text, changes) if changes else current_text
            proposed_camera = replace_camera_parameters(camera_text, camera_changes) if camera_changes else camera_text
            proposed_handeye = (replace_handeye_parameters(handeye_text, handeye_changes)
                                if handeye_changes else handeye_text)
            preview_current = self.preview_signature == self.signature(
                changes, camera_changes, handeye_changes, matrix_digest)
            preview_points = (len(self.preview_rows)
                              if preview_current and self.preview_rows else None)
            warning_text = ('算法提示：' + '\n'.join(self.preview_warnings) + '\n\n'
                            if preview_current and self.preview_warnings else '')
            if (self.vars.get('pipeline.algorithm') and self.vars['pipeline.algorithm'].get() == 'gooseneck'
                    and self.vars['gooseneck.pass_mode'].get() in ('split', 'dual_groove')):
                warning_text += self.pass_hint.get() + '\n\n'
            weld_target = self.config_path
            if dual_runtime:
                weld_target = Path(os.environ['CIMC_RUNTIME_WELD_FILE'])
                if not weld_target.is_symlink() or weld_target.resolve() != self.config_path.resolve():
                    raise ValueError('本次启动的双区参数交接文件无效，请重新启动')
                snapshot = yaml.safe_load(proposed_weld)
                params = snapshot['weld_seam_node']['ros__parameters']
                params['dual_spot_regions'] = records
                params['dual_spot_max_points'] = int(self.handeye_params['max_trajectory_points'])
                proposed_weld = yaml.safe_dump(snapshot, allow_unicode=True)
                preview_points = self.batch_points
                warning_text += (f'分区顺序：{self.batch_summary}。每区保留进枪、焊点、退枪，合成一条 ABB 点列。'
                                 '请核对跨夹具的退枪→进枪路径。原协议没有焊点标志；若 ABB 把所有中间点当焊点，'
                                 '请使用只收点的测试程序。\n\n')
            if (not dual_runtime and self.vars.get('pipeline.algorithm') is not None and
                    self.vars['pipeline.algorithm'].get() == 'corrugated' and
                    self.vars['path.mode'].get() == 'spot_weld'):
                warning_text += MODE_HELP['spot_weld'] + '\n\n'
            if not messagebox.askyesno('最终确认',
                    ('确认保存配置并结束离线验证？\n\n' if getattr(self, 'offline_only', False) else
                     '确认启动自动链路？\n\n') +
                    f'相机配置 {self.camera_path}：{len(camera_changes)} 项\n'
                    f'焊缝配置 {weld_target}：{len(changes)} 项\n'
                    f'离线多区配置：{"待保存" if profile_changed else "未修改"}\n'
                    f'手眼配置 {self.handeye_path}：{len(handeye_changes)} 项\n'
                    f'矩阵：{self.handeye_vars["matrix_file"].get()}\n'
                    f'方向：{self.handeye_vars["matrix_direction"].get()}；'
                    f'平移单位：{self.handeye_vars["matrix_translation_unit"].get()}\n'
                    f'{"当前预览点数 " + str(preview_points) if preview_points else "未使用离线预览，须现场核对"}。\n\n'
                    + warning_text +
                    ('确认后只保存配置并退出；不启动相机、ABB或自动链路。'
                     if getattr(self, 'offline_only', False) else
                     '确认后启动相机、焊缝、手眼、协调节点；之后多条ABB请求自动处理，不再逐次询问。'),
                    parent=self.root):
                return
            plans = []
            if profile_changed:
                plans.append((self.roi_profile_path, self.roi_profile_original,
                              profile_text(self.batch_enabled(), self.roi_regions),
                              self.session / 'operator_roi_profiles.before.yaml'))
            if camera_changes:
                plans.append((self.camera_path, camera_text, proposed_camera,
                              self.session / 'camera.before.yaml'))
            if changes or dual_runtime:
                plans.append((weld_target, current_text, proposed_weld,
                              self.session / 'weld_seam.before.yaml'))
            if handeye_changes:
                plans.append((self.handeye_path, handeye_text, proposed_handeye,
                              self.session / 'handeye_bridge.before.yaml'))
            completed = []
            try:
                for path, before, updated, backup in plans:
                    backup.write_text(before, encoding='utf-8')
                    temporary = path.with_name(path.name + '.operator_tmp')
                    temporary.write_text(updated, encoding='utf-8')
                    os.replace(temporary, path)
                    completed.append((path, before))
                    if path.read_text(encoding='utf-8') != updated:
                        raise OSError(f'配置写入后校验失败：{path}')
                    print(f'[配置已写入并校验] {path}', flush=True)
                (self.session / 'approval.json').write_text(json.dumps({
                    'approved_at': time.strftime('%Y-%m-%d %H:%M:%S'),
                    'config': str(weld_target), 'changes': changes,
                    'camera_config': str(self.camera_path), 'camera_changes': camera_changes,
                    'handeye_config': str(self.handeye_path),
                    'handeye_changes': handeye_changes,
                    'matrix_sha256': matrix_digest,
                    'preview_ply': str(self.ply) if preview_current and self.ply else None,
                    'preview_result_ply': (str(self.preview_result_ply)
                                           if preview_current and self.preview_result_ply else None),
                    'preview_points': preview_points,
                    'offline_roi_regions': getattr(self, 'roi_regions', []),
                    'multi_roi_enabled': self.batch_enabled(),
                    'config_sha256_after': hashlib.sha256(
                        weld_target.read_bytes()).hexdigest(),
                    'camera_sha256_after': hashlib.sha256(
                        self.camera_path.read_bytes()).hexdigest(),
                    'handeye_sha256_after': hashlib.sha256(
                        self.handeye_path.read_bytes()).hexdigest(),
                }, ensure_ascii=False, indent=2), encoding='utf-8')
            except Exception:
                for path, before in reversed(completed):
                    temporary = path.with_name(path.name + '.operator_tmp')
                    if dual_runtime and path == weld_target:
                        temporary.symlink_to(self.config_path.resolve())
                    else:
                        temporary.write_text(before, encoding='utf-8')
                    os.replace(temporary, path)
                raise
            self.approved = True
            print(f'[人工配置确认] 算法={self.vars.get("pipeline.algorithm").get() if "pipeline.algorithm" in self.vars else "corrugated"}；'
                  f'焊缝配置={weld_target}；变更={len(changes)}项；记录={self.session / "approval.json"}',
                  flush=True)
            self.root.destroy()
        except Exception as exc:
            messagebox.showerror('不能启动自动链路', str(exc))

    def cancel(self):
        if self.viewer_running:
            messagebox.showinfo('先退出点云预览', '请先在实时点云窗口按 Q，释放相机后再取消。')
            return
        if messagebox.askyesno('取消', '取消人工确认并停止本次 launch？'):
            self.root.destroy()


def main():
    arguments = [arg for arg in sys.argv[1:] if arg != '--offline']
    if len(arguments) not in (3, 4):
        raise SystemExit('用法: weld_operator_setup [--offline] <workspace> <weld_yaml> <camera_yaml> [handeye_yaml]')
    window = SetupWindow(*(Path(arg).resolve() for arg in arguments), offline_only='--offline' in sys.argv)
    window.root.mainloop()
    return 0 if window.approved else 2


if __name__ == '__main__':
    sys.exit(main())
