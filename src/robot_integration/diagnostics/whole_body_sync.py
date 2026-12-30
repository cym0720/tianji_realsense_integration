"""Read-only, three-camera synchronization check on the acquisition host."""
import argparse
from collections import Counter, defaultdict
from contextlib import ExitStack, nullcontext
from dataclasses import asdict
from datetime import datetime, timezone
import json
import hashlib
import math
from pathlib import Path
import platform
import time

from ..camera.manager import CameraManager
from ..camera.rgbd import RGBDCameraAPI
from ..controller_client.client import ControllerClient
from ..information.whole_body_sync import WholeBodySynchronizer
from ..information.episode import Episode
from ..parameters.camera import load_settings
from ..timing.live_clock import ClockMonitor
from ..timing.measurement import summarize
from ..timing.ssh_clock import SSHClockSession
from .device_quality import CameraMetadata, write_jsonl
from .status_capture import StatusCapture, status_row
from .segmented import SegmentedRecorder
from .segment_audit import audit


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--camera-config', default='configs/cameras/cameras.local.yaml')
    parser.add_argument('--profile', help='Override the YAML default profile; never implies USB2')
    parser.add_argument('--rgbd', action='store_true', help='Require the selected profile to provide RGB-D')
    parser.add_argument('--seconds', type=float, default=15)
    parser.add_argument('--warmup', type=float, default=25)
    parser.add_argument('--max-skew-ms', type=float, help='Override whole_body_max_skew_ms')
    parser.add_argument('--max-camera-span-ms', type=float, help='Group span; overrides camera sync configuration')
    parser.add_argument('--max-age-ms', type=float, help='Override whole_body_max_age_ms')
    parser.add_argument('--output', type=Path, default=Path('outputs/timing'))
    parser.add_argument('--quality-capture', action='store_true', help='record bounded Q2–Q4 metadata alongside observations')
    parser.add_argument('--capacity', type=int, default=65536, help='short mode: rows per source; segmented mode: maximum queue rows')
    parser.add_argument('--segment-rows', type=int, help='use a bounded queue and rotated metadata files')
    parser.add_argument('--episode-baseline', action='store_true',
                        help='Write up to 10 seconds of real pixels using the existing synchronous Episode writer')
    parser.add_argument('--run-label', help='version / phase description for the capture metadata')
    args = parser.parse_args(argv)
    if any(not math.isfinite(x) or x <= 0 for x in (args.seconds, args.warmup)):
        parser.error('durations must be finite and positive')
    settings = load_settings(args.camera_config, profile=args.profile)
    skew_ms = settings.whole_body_max_skew_ms if args.max_skew_ms is None else args.max_skew_ms
    age_ms = settings.whole_body_max_age_ms if args.max_age_ms is None else args.max_age_ms
    if any(not math.isfinite(v * 1e6) or v < 1e-6 for v in (skew_ms, age_ms)):
        parser.error('time limits must be finite and at least one nanosecond')
    skew_ns, age_ns = int(skew_ms * 1e6), int(age_ms * 1e6)
    threshold_sources = dict(age='YAML/default' if args.max_age_ms is None else 'CLI',
                             skew='YAML/default' if args.max_skew_ms is None else 'CLI')
    if not all(c.enable_color for c in settings.cameras):
        parser.error('whole-body synchronization requires color for every camera')
    depth_count = sum(c.depth.enabled for c in settings.cameras)
    if depth_count not in (0, len(settings.cameras)) or (args.rgbd and not depth_count):
        parser.error('RGB-D requires depth enabled for all cameras in the selected profile')
    rgbd = bool(depth_count)
    if args.episode_baseline:
        if args.seconds > 10 or not args.quality_capture or not args.run_label:
            parser.error('--episode-baseline requires quality capture, run label and duration <= 10 seconds')
        settings.trial_names()
    span_ms = args.max_camera_span_ms if args.max_camera_span_ms is not None else settings.max_camera_span_ms
    if span_ms is not None and (not math.isfinite(span_ms * 1e6) or span_ms < 1e-6):
        parser.error('camera group span must be finite and at least one nanosecond')
    span_ns = None if span_ms is None else int(span_ms * 1e6)
    span_source = ('CLI' if args.max_camera_span_ms is not None else 'YAML') if span_ns else '未配置'
    if args.quality_capture and (not args.run_label or not 1 <= args.capacity <= 500_000):
        parser.error('quality capture requires --run-label and capacity in 1..500000')
    if args.segment_rows is not None and (not args.quality_capture or args.segment_rows < 1):
        parser.error('--segment-rows requires --quality-capture and a positive limit')
    segmented = args.segment_rows is not None
    status_capture = StatusCapture(args.capacity) if args.quality_capture and not segmented else None
    camera_capture = CameraMetadata(args.capacity) if args.quality_capture and not segmented else None
    recorder = None
    window = None

    def camera_frame(name, stream, frame):
        if window and window[0] <= frame.received_monotonic_ns < window[1]:
            if recorder is not None:
                recorder.record('camera', CameraMetadata.row(name, stream, frame))
            elif camera_capture is not None:
                camera_capture.record(name, stream, frame)

    def status_frame(snapshot, decoded_ns):
        if window and window[0] <= snapshot.host_receive_ns < window[1]:
            if recorder is not None:
                recorder.record('status', status_row(snapshot, decoded_ns))
            elif status_capture is not None:
                status_capture.record(snapshot, decoded_ns)

    manager = (CameraManager(settings, on_accepted_frame=camera_frame)
               if args.quality_capture else CameraManager(settings))
    status = (ControllerClient('192.168.1.190', 5761, on_status_frame=status_frame)
              if args.quality_capture else ControllerClient('192.168.1.190', 5761))
    clock = ClockMonitor(SSHClockSession)
    sync = WholeBodySynchronizer(status, RGBDCameraAPI(manager) if rgbd else manager, clock,
        cameras=(c.name for c in settings.cameras), max_skew_ns=skew_ns,
        max_age_ns=age_ns, max_camera_span_ns=span_ns)
    start = datetime.now(timezone.utc)
    dest = args.output / start.strftime('whole_body_%Y%m%dT%H%M%S_%fZ')
    dest.mkdir(parents=True)
    if segmented:
        recorder = SegmentedRecorder(dest / 'segments', capacity=args.capacity, segment_rows=args.segment_rows)
    rejected = Counter()
    skews = defaultdict(list)
    camera_spans = []
    complete = non_reused = business_valid = attempts = 0
    loss = False
    error = None
    start_ns = end_ns = None
    negotiated = {}
    episode_write_ms = []
    episode = None
    channels = [f'camera.{c.name}.{stream}' for c in settings.cameras
                for stream, enabled in (('color', c.enable_color), ('depth', c.depth.enabled)) if enabled]
    config_hash = hashlib.sha256(Path(args.camera_config).read_bytes()).hexdigest()
    try:
        with ExitStack() as stack:
            stack.enter_context(status)
            clock.start()
            stack.callback(clock.stop)
            stack.callback(manager.stop)
            manager.start()
            clock.wait_ready(args.warmup)
            start_ns = time.monotonic_ns()
            deadline = start_ns + int(args.seconds * 1e9)
            window = (start_ns, deadline)
            with (nullcontext() if segmented else (dest / 'samples.jsonl').open('x', encoding='utf-8')) as out:
                while time.monotonic_ns() < deadline:
                    result = sync.sample()
                    sampled_ns = time.monotonic_ns()
                    if sampled_ns >= deadline:
                        break
                    if result.reasons != ('reference_frame_already_emitted',):
                        attempts += 1
                        obs = result.observation
                        if obs is None:
                            rejected.update(result.reasons)
                            health = clock.health()
                            record = dict(host_ns=sampled_ns, reasons=result.reasons,
                                          clock_state=health.state.value, clock_error=clock.last_error)
                        else:
                            if args.episode_baseline and obs.business_valid:
                                if episode is None:
                                    profiles = {name: backend.active_profiles for name, backend in manager.backends.items()}
                                    episode = stack.enter_context(Episode(dest / 'episode-baseline',
                                        software_version=args.run_label, camera_roles=settings.roles,
                                        camera_parameters=dict(profile=settings.selected_profile, config_sha256=config_hash,
                                            requested=[asdict(c) for c in settings.cameras], negotiated=profiles)))
                                write_start_ns = time.monotonic_ns()
                                episode.record(result)
                                episode_write_ms.append((time.monotonic_ns() - write_start_ns) / 1e6)
                            complete += 1
                            non_reused += obs.non_reused
                            business_valid += obs.business_valid
                            if not segmented:
                                for name, point in obs.timing.items():
                                    skews[name].append(abs(point.skew_ns)/1e6)
                            cameras = [p.host_receive_ns for name, p in obs.timing.items() if name.startswith('camera.')]
                            span = max(cameras) - min(cameras)
                            if not segmented:
                                camera_spans.append(span/1e6)
                            record = dict(host_ns=sampled_ns, camera_span_ns=span, camera_span_limit_ns=span_ns,
                                business_valid=obs.business_valid,
                                grippers_initialized=all(g.initialized for g in obs.grippers.values()),
                                reference_ns=obs.reference_time_ns, time_basis=obs.time_basis,
                                clock_generation=obs.clock_generation, clock_age_ns=obs.clock_age_ns,
                                minimum_rtt_ns=obs.minimum_rtt_ns, fit_residual_ns=obs.fit_residual_ns,
                                timing={name: asdict(point) for name, point in obs.timing.items()})
                        if recorder is not None:
                            recorder.record('sample', record)
                        else:
                            out.write(json.dumps(record, ensure_ascii=False)+'\n')
                    time.sleep(.01 if args.quality_capture else .02)
            end_ns = deadline
            negotiated = {name: backend.active_profiles for name, backend in manager.backends.items()}
    except (OSError, ValueError, RuntimeError) as exc:
        error = str(exc)
    except KeyboardInterrupt:
        error = 'interrupted'
    finally:
        if recorder is not None:
            closed = recorder.close(metadata=dict(
                start_ns=start_ns, end_ns=end_ns or time.monotonic_ns(), error=error,
                label=args.run_label, max_age_ns=age_ns, camera_config=args.camera_config,
                camera_channels=channels, profile=settings.selected_profile, config_sha256=config_hash,
                max_skew_ns=skew_ns, camera_span_limit_ns=span_ns, threshold_sources={**threshold_sources, "span": span_source},
                camera_pair_age_ms=settings.max_age_ms, camera_pair_skew_ms=settings.max_skew_ms,
                completed=end_ns is not None, requested=[asdict(c) for c in settings.cameras], negotiated=negotiated))
            loss = bool(closed['error'] or any(closed['failed'].values()) or any(closed['dropped'].values())
                        or not closed['written'].get('status') or not closed['written'].get('camera'))
    if recorder is not None and start_ns is not None:
        try:
            report = audit(dest / 'segments')
            (dest / 'segments-audit.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
        except (OSError, ValueError, KeyError) as exc:
            error = error or f'segment audit failed: {exc}'
    if status_capture and camera_capture:
        status_capture.dump(dest / 'status.jsonl')
        write_jsonl(dest / 'camera.jsonl', camera_capture.rows)
        channels = [f'camera.{c.name}.{stream}' for c in settings.cameras
                    for stream, enabled in (('color', c.enable_color), ('depth', c.depth.enabled)) if enabled]
        (dest / 'capture.json').write_text(json.dumps(dict(
            start_ns=start_ns, end_ns=end_ns, label=args.run_label, host=platform.node(),
            max_age_ns=age_ns, max_skew_ns=skew_ns, threshold_sources={**threshold_sources, "span": span_source},
            camera_pair_age_ms=settings.max_age_ms, camera_pair_skew_ms=settings.max_skew_ms,
            camera_span_limit_ns=span_ns, camera_config=args.camera_config,
            camera_channels=channels, profile=settings.selected_profile, config_sha256=config_hash,
            requested=[asdict(c) for c in settings.cameras], negotiated=negotiated,
            completed=end_ns is not None, status_dropped=status_capture.dropped,
            camera_dropped=camera_capture.dropped, error=error), indent=2), encoding='utf-8')
    if args.episode_baseline:
        (dest / 'episode-baseline-timing.json').write_text(json.dumps(dict(
            writer='synchronous_npz_sqlite_full',
            record_ms=summarize(episode_write_ms) if episode_write_ms else None,
            bytes=(episode.path.stat().st_size if episode is not None else 0)), indent=2), encoding='utf-8')
    (dest / 'streams.json').write_text(json.dumps(dict(profile=settings.selected_profile,
        config_sha256=config_hash, requested=[asdict(c) for c in settings.cameras],
        negotiated=negotiated), indent=2), encoding='utf-8')
    lines = ['# 整机软件时间对齐诊断', '', f'- 主机：{platform.node()}；UTC：{start.isoformat()}',
             f'- 完整：{complete}；非复用：{non_reused}；业务有效：{business_valid}；诊断尝试：{attempts}；拒绝原因：{dict(rejected)}',
             f'- 阈值：偏差 {skew_ms} ms；年龄 {age_ms} ms',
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
    (dest / 'capture-result.json').write_text(json.dumps(dict(
        capture_success=end_ns is not None and error is None and not loss and not bool(
            status_capture and camera_capture and (status_capture.dropped or camera_capture.dropped)),
        evidence_valid=None, acceptance_passed=None, business_valid_observations=business_valid, error=error),
        indent=2), encoding='utf-8')
    print('\n'.join(lines), '报告目录：', dest)
    return int(end_ns is None or error is not None or loss or
               bool(status_capture and camera_capture and (status_capture.dropped or camera_capture.dropped)))


if __name__ == '__main__':
    raise SystemExit(main())
