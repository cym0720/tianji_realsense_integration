"""Render a non-executable Reset preset from a saved formal OpenRAIL observation."""
import argparse
import hashlib
from html import escape
import json
import re
from pathlib import Path

import numpy as np

from .pi05_box600 import finite, load_reset


def preview(trajectory, controller_ini, record_dir):
    preset = load_reset(trajectory)
    raw_ini = controller_ini.read_bytes()
    limits = {}
    axis = None
    for line in raw_ini.decode('ascii', errors='replace').splitlines():
        line = line.strip()
        if line.startswith('['):
            match = re.fullmatch(r'\[R\.A([01])\.L([0-6])\.BASIC\]', line)
            axis = tuple(map(int, match.groups())) if match else None
        elif axis is not None:
            key, sep, value = line.partition('=')
            if sep and key.strip() in ('LimitNeg', 'LimitPos'):
                pair = limits.setdefault(axis, {})
                if key.strip() in pair:
                    raise ValueError('duplicate controller limit')
                pair[key.strip()] = float(value)
    rows = (record_dir/'records.jsonl').read_text(encoding='utf-8').splitlines()
    rec = json.loads(rows[-1])
    if rec.get('executable') is not False or not re.fullmatch(r'\d+-\d+', rec['file_prefix']):
        raise ValueError('not a supported OpenRAIL diagnostic observation')
    with np.load(record_dir/(rec['file_prefix']+'.input.npz'), allow_pickle=False) as data:
        ts = int(data['ref_timestamp_ns'])
        if ts != rec['ref_timestamp_ns']:
            raise ValueError('observation timestamp mismatch')
        current = finite(data['openrail_state'], (16,))[:14]
    target = finite(preset['joints_rad'], (14,))
    axes = []
    for k, (actual, candidate) in enumerate(zip(current, target, strict=True)):
        arm, joint = divmod(k, 7)
        lo, hi = np.deg2rad([limits[arm, joint][key] for key in ('LimitNeg', 'LimitPos')])
        if not np.isfinite([lo, hi]).all() or not lo < hi:
            raise ValueError('invalid installed controller limits')
        axes.append(dict(axis=f'{"LR"[arm]}J{joint+1}', current_rad=float(actual),
                         candidate_rad=float(candidate), nominal_delta_rad=float(candidate-actual),
                         limit_min_rad=float(lo), limit_max_rad=float(hi),
                         direct_numeric_limit_check=bool(lo <= candidate <= hi)))
    return dict(label='Reset 预设预览｜不可执行', executable=False,
                preset=preset, order='L1..L7, R1..R7', unit='rad',
                candidate_coordinates='marvin-manual-v1 actuator coordinates; controller sign/zero unverified',
                feedback_coordinates='installed controller feedback radians',
                observation_timestamp_ns=ts, observation_file=rec['file_prefix']+'.input.npz',
                controller_limit_source='/mnt/FUSION/Config/cfg/robot.ini',
                controller_limit_sha256=hashlib.sha256(raw_ini).hexdigest(), axes=axes,
                blockers=['关节方向与零位未核实', '执行路径未审核'],
                note='当前角为已落盘快照；差值和限位仅作同索引数值对照，不是轨迹、运动许可或路径校验。不含夹爪，不使用 F5 帧。')


def render(report):
    lines = []
    for row in report['axes']:
        values = [row[key] for key in ('current_rad', 'candidate_rad', 'nominal_delta_rad', 'limit_min_rad', 'limit_max_rad')]
        cells = [row['axis'], *(f'{x:+.5f}' for x in values), '限内（仅数值）' if row['direct_numeric_limit_check'] else '越限（仅数值）']
        lines.append('<tr>'+''.join(f'<td>{escape(cell)}</td>' for cell in cells)+'</tr>')
    metadata = {k: v for k, v in report.items() if k != 'axes'}
    return ('<!doctype html><html lang="zh"><meta charset="utf-8"><title>OpenRAIL Reset 预览</title>'
            '<style>body{font:16px system-ui;max-width:980px;margin:2em auto}td,th{padding:.38em .7em;border:1px solid #bbb}table{border-collapse:collapse}pre{white-space:pre-wrap}</style>'
            '<h1>OpenRAIL Reset 预设 · 不可执行</h1><p>'+escape(report['note'])+'</p>'
            '<table><thead><tr><th>轴<th>当前角 rad<th>候选 rad<th>名义差 rad<th>下限 rad<th>上限 rad<th>候选检查</thead><tbody>'
            +''.join(lines)+'</tbody></table><pre>'+escape(json.dumps(metadata, ensure_ascii=False, indent=2))+'</pre></html>')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for name in ('trajectory', 'controller-ini', 'record-dir', 'output'):
        p.add_argument('--'+name, type=Path, required=True)
    a = p.parse_args()
    report = preview(a.trajectory, a.controller_ini, a.record_dir)
    a.output.mkdir(mode=0o700, exist_ok=False)
    (a.output/'reset-preview.json').write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
    (a.output/'reset-preview.html').write_text(render(report), encoding='utf-8')
    print(a.output/'reset-preview.html')


if __name__ == '__main__':
    main()
