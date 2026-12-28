"""Read-only baseline measurement and table report for clock exchanges."""
import argparse
from dataclasses import asdict
from datetime import datetime, timezone
import json
from pathlib import Path
import platform
import subprocess
import time

from robot_integration.timing.clock_alignment import fit_clock_map
from robot_integration.timing.measurement import summarize
from robot_integration.timing.ssh_clock import SSHClockSession


def build_report(samples, errors, metadata):
    if len(samples) < 3:
        raise ValueError('at least three clock samples required')
    mapping = fit_clock_map(samples)
    rtt = summarize(s.network_rtt_ns / 1e6 for s in samples)
    steady_rtt = summarize(s.network_rtt_ns / 1e6 for s in samples[1:])
    residual = summarize(abs(mapping.to_host_ns((s.controller_receive_ns + s.controller_send_ns)//2) -
                             (s.host_send_ns + s.host_receive_ns)//2) / 1e6 for s in samples)
    def row(label, x):
        return f"| {label} | {x['count']} | {x['p50']:.3f} | {x['p95']:.3f} | {x['p99']:.3f} | {x['max']:.3f} |"
    return '\n'.join(['# 控制器与上位机时钟测量', '',
        f"- 测量时间：{metadata['started_utc']}；主机：{metadata['hostname']}；平台：{metadata['platform']}",
        f"- 版本：{metadata['revision']}；成功样本：{len(samples)}；失败：{len(errors)}",
        f"- 拟合速率：{mapping.host_ns_per_controller_ns:.9f}；参与拟合：{mapping.samples_used} 个",
        '', '| 指标（ms） | 样本 | P50 | P95 | P99 | 最大值 |', '|---|---:|---:|---:|---:|---:|',
        row('网络往返时间（含首次建连）', rtt), row('网络往返时间（不含首次）', steady_rtt),
        row('映射残差（含未参与拟合样本）', residual), '',
        '残差是相对于同一批数据拟合模型的诊断值，不是独立验证或真实同步精度；网络不对称和设备内部延迟未知。',
        'SSH 四时间戳是诊断基线，不等同于最终共享服务时间接口。', ''])


def main(argv=None):
    parser = argparse.ArgumentParser(description='只读控制器时钟测量及 Markdown 报告')
    parser.add_argument('--count', type=int, default=60)
    parser.add_argument('--output', type=Path, default=Path('outputs/timing'))
    args = parser.parse_args(argv)
    if not 3 <= args.count <= 1000: parser.error('count must be in 3..1000')
    now = datetime.now(timezone.utc)
    dest = args.output / now.strftime('%Y%m%dT%H%M%S_%fZ')
    dest.mkdir(parents=True, exist_ok=False)
    try:
        revision = subprocess.check_output(['git', 'rev-parse', 'HEAD'], text=True, stderr=subprocess.DEVNULL).strip()
    except (OSError, subprocess.CalledProcessError): revision = 'unknown'
    metadata = {'started_utc': now.isoformat(), 'hostname': platform.node(), 'platform': platform.platform(), 'revision': revision,
                'transport': 'ssh', 'interval_s': .1, 'requested_samples': args.count}
    samples, errors = [], []
    session = SSHClockSession()
    try:
        session.open()
        for i in range(args.count):
            try: samples.append(session.exchange(timeout_s=20 if i == 0 else 2))
            except (OSError, RuntimeError, TimeoutError, ValueError) as exc:
                errors.append({'index': i, 'error': str(exc)})
                break
            time.sleep(.1)
    finally: session.close()
    (dest / 'metadata.json').write_text(json.dumps(metadata, indent=2, ensure_ascii=False) + '\n')
    with (dest / 'samples.jsonl').open('w') as f:
        for s in samples: f.write(json.dumps(asdict(s)) + '\n')
    (dest / 'errors.json').write_text(json.dumps(errors, indent=2, ensure_ascii=False) + '\n')
    if len(samples) < 3:
        print(f'测量未完成：{len(samples)} 个有效样本；数据：{dest}；错误：{errors}')
        return 1
    report = build_report(samples, errors, metadata)
    (dest / 'report.md').write_text(report)
    print(report, '\n报告目录：', dest)
    return 1 if errors else 0
