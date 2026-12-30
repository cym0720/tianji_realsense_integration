"""Read-only, three-camera synchronization check on the acquisition host."""
import argparse
from collections import Counter, defaultdict
from contextlib import ExitStack
from dataclasses import asdict
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import platform
import time

from ..camera.manager import CameraManager
from ..camera.rgbd import RGBDCameraAPI
from ..controller_client.client import ControllerClient
from ..information.whole_body_sync import WholeBodySynchronizer
from ..parameters.camera import load_settings
from ..timing.live_clock import ClockMonitor
from ..timing.measurement import summarize
from ..timing.ssh_clock import SSHClockSession


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--camera-config', default='configs/cameras/cameras.local.yaml')
    parser.add_argument('--rgbd', action='store_true')
    parser.add_argument('--seconds', type=float, default=15)
    parser.add_argument('--warmup', type=float, default=25)
    parser.add_argument('--max-skew-ms', type=int, default=100)
    parser.add_argument('--max-camera-span-ms', type=float, help='Group span; overrides camera sync configuration')
    parser.add_argument('--max-age-ms', type=int, default=300)
    parser.add_argument('--output', type=Path, default=Path('outputs/timing'))
    args = parser.parse_args(argv)
    if any(not math.isfinite(x) or x <= 0 for x in (args.seconds, args.warmup)):
        parser.error('durations must be finite and positive')
    if min(args.max_skew_ms, args.max_age_ms) <= 0:
        parser.error('time limits must be positive')
    settings = load_settings(args.camera_config, profile='rgbd_usb2' if args.rgbd else 'preview_usb2')
    span_ms = args.max_camera_span_ms if args.max_camera_span_ms is not None else settings.max_camera_span_ms
    if span_ms is not None and (not math.isfinite(span_ms * 1e6) or span_ms < 1e-6):
        parser.error('camera group span must be finite and at least one nanosecond')
    span_ns = None if span_ms is None else int(span_ms * 1e6)
    span_source = ('CLI' if args.max_camera_span_ms is not None else 'YAML') if span_ns else '未配置'
    manager = CameraManager(settings)
    status = ControllerClient('192.168.1.190', 5761)
    clock = ClockMonitor(SSHClockSession)
    sync = WholeBodySynchronizer(status, RGBDCameraAPI(manager) if args.rgbd else manager, clock,
        cameras=(c.name for c in settings.cameras), max_skew_ns=args.max_skew_ms*1_000_000,
        max_age_ns=args.max_age_ms*1_000_000, max_camera_span_ns=span_ns)
    start = datetime.now(timezone.utc)
    dest = args.output / start.strftime('whole_body_%Y%m%dT%H%M%S_%fZ')
    dest.mkdir(parents=True)
    rejected = Counter()
    skews = defaultdict(list)
    camera_spans = []
    complete = attempts = 0
    error = None
    try:
        with ExitStack() as stack:
            stack.enter_context(status)
            clock.start()
            stack.callback(clock.stop)
            stack.callback(manager.stop)
            manager.start()
            clock.wait_ready(args.warmup)
            deadline = time.monotonic() + args.seconds
            with (dest / 'samples.jsonl').open('w', encoding='utf-8') as out:
                while time.monotonic() < deadline:
                    result = sync.sample()
                    if result.reasons != ('reference_frame_already_emitted',):
                        attempts += 1
                        obs = result.observation
                        if obs is None:
                            rejected.update(result.reasons)
                            health = clock.health()
                            record = dict(host_ns=time.monotonic_ns(), reasons=result.reasons,
                                          clock_state=health.state.value, clock_error=clock.last_error)
                        else:
                            complete += 1
                            for name, point in obs.timing.items():
                                skews[name].append(abs(point.skew_ns)/1e6)
                            cameras = [p.host_receive_ns for name, p in obs.timing.items() if name.startswith('camera.')]
                            span = max(cameras) - min(cameras)
                            camera_spans.append(span/1e6)
                            record = dict(camera_span_ns=span, camera_span_limit_ns=span_ns,
                                reference_ns=obs.reference_time_ns, time_basis=obs.time_basis,
                                clock_generation=obs.clock_generation, clock_age_ns=obs.clock_age_ns,
                                minimum_rtt_ns=obs.minimum_rtt_ns, fit_residual_ns=obs.fit_residual_ns,
                                timing={name: asdict(point) for name, point in obs.timing.items()})
                        out.write(json.dumps(record, ensure_ascii=False)+'\n')
                    time.sleep(.02)
    except (OSError, ValueError, RuntimeError) as exc:
        error = str(exc)
    lines = ['# 整机软件时间对齐诊断', '', f'- 主机：{platform.node()}；UTC：{start.isoformat()}',
             f'- 完整观测：{complete}；诊断尝试：{attempts}；拒绝原因：{dict(rejected)}',
             f'- 阈值：偏差 {args.max_skew_ms} ms；年龄 {args.max_age_ms} ms',
             f'- 相机组跨度上限：{span_ms} ms（{span_source}）；未配置时仅诊断，不作严格验收。',
             f'- 运行错误：{error or "无"}', '',
             '| 通道绝对偏差 (ms) | N | P50 | P95 | P99 | 最大 |', '|---|---:|---:|---:|---:|---:|']
    if camera_spans:
        skews["相机组完整跨度"] = camera_spans
    for name, values in sorted(skews.items()):
        x = summarize(values)
        lines.append(f"| {name} | {x['count']} | {x['p50']:.3f} | {x['p95']:.3f} | {x['p99']:.3f} | {x['max']:.3f} |")
    lines += ['', '绝对偏差是软件事件配对结果，不是曝光或设备内部采样同步精度。', '']
    (dest / 'report.md').write_text('\n'.join(lines), encoding='utf-8')
    print('\n'.join(lines), '报告目录：', dest)
    return int(error is not None or not complete)


if __name__ == '__main__':
    raise SystemExit(main())
