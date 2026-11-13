"""Observe an existing sensor deployment; never acquire a motion command sink.

Run once per variant, alternating baseline/candidate order. --source-root can
select an archived working source tree; --config must match that tree's schema.
All native algorithm children are owned by this invocation and closed on exit.
"""
import argparse
import asyncio
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import traceback


def distribution(values):
    import numpy as np
    return dict(count=len(values), **{name: float(np.percentile(values, q)) if values else None
                for name, q in (('p50', 50), ('p95', 95), ('p99', 99), ('max', 100))})


async def worker(args):
    # This is a development comparison harness, not product import routing.
    sys.path.insert(0, str(args.source_root.resolve()))
    import rsim
    from rsim.core.signal import as_signal
    from rsim.drivers.mapping import MappingFactory
    from rsim.runtime import Runtime
    graph = MappingFactory.from_config(args.config, overrides={
        'name': 'benchmark_mapping', 'database': str(args.output/'rtabmap.db')}).build()
    ingress = graph.ingress
    native_sources = (ingress.sources if hasattr(ingress, 'sources') else ingress.remote)
    raw_imu = as_signal(native_sources['imu'])
    routed_imu = (ingress.chassis_signals['imu'] if hasattr(ingress, 'chassis_signals') else raw_imu)
    ports = dict(raw_imu=raw_imu, routed_imu=routed_imu)
    if args.stage == 'graph':
        ports.update(odometry=graph.odometry, pose=graph.pose, rgb_map=graph.rgb_map)
        if graph.fusion is not None:
            ports['body_imu'] = graph.fusion.body_imu.output
    result = dict(stage=args.stage, source_file=rsim.__file__, config=str(args.config),
                  harness_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                  config_sha256=hashlib.sha256(args.config.read_bytes()).hexdigest(),
                  warmup_s=args.warmup, requested_seconds=args.seconds,
                  source_sha256={str(p.relative_to(args.source_root)): hashlib.sha256(p.read_bytes()).hexdigest()
                                 for p in (args.source_root/'rsim').rglob('*.py')})
    previous = dict.fromkeys(ports, 0)
    delays = {name: [] for name in ports}
    counts = dict.fromkeys(ports, 0)
    source_gaps = {name: [] for name in ports}
    stamps = {}
    loop_intervals = []
    main = asyncio.current_task()
    for signum in (signal.SIGINT, signal.SIGTERM):
        asyncio.get_running_loop().add_signal_handler(signum, main.cancel)
    failure = None
    try:
        async with Runtime(graph if args.stage == 'graph' else ingress):
            failure = asyncio.create_task((graph if args.stage == 'graph' else ingress).wait())
            await asyncio.sleep(args.warmup)
            if failure.done():
                await failure
            for name, port in ports.items():
                if port.frames:
                    previous[name] = port.frames[-1].sequence
            start = last_tick = time.monotonic()
            (args.output/'measuring.json').write_text(json.dumps(dict(monotonic=start, pid=os.getpid())))
            while time.monotonic() - start < args.seconds:
                if failure.done():
                    await failure
                now = time.monotonic()
                loop_intervals.append((now-last_tick)*1000)
                last_tick = now
                for name, port in ports.items():
                    for frame in port.frames:
                        if frame.sequence <= previous[name]:
                            continue
                        previous[name] = frame.sequence
                        counts[name] += 1
                        delays[name].append((time.time_ns()-frame.received_ns)*1e-6)
                        if name in stamps:
                            source_gaps[name].append((frame.stamp_ns-stamps[name])*1e-6)
                        stamps[name] = frame.stamp_ns
                await asyncio.sleep(.002)
            result['seconds'] = time.monotonic()-start
            (args.output/'measured.json').write_text(json.dumps(dict(monotonic=time.monotonic())))
            result.update(ports={name: dict(samples=counts[name], hz=counts[name]/result['seconds'],
                reception_to_observer_ms=distribution(delays[name]), source_gap_ms=distribution(source_gaps[name]))
                for name in ports}, observer_interval_ms=distribution(loop_intervals),
                ingress=ingress.diagnostics(), status=graph.latest.get('status').data if graph.latest.get('status') else None)
            node = ingress.ros.node
            result['ros_endpoints'] = dict(
                publishers=list(node.get_publisher_names_and_types_by_node(node.get_name(), node.get_namespace())),
                subscriptions=list(node.get_subscriber_names_and_types_by_node(node.get_name(), node.get_namespace())))
            if args.stage == 'graph' and graph.rgb_map.frames:
                import numpy as np
                cloud = graph.rgb_map.frames[-1].data.points
                result['map_points'] = len(cloud)
                np.save(args.output/'rgb-map.npy', cloud, allow_pickle=False)
            result['success'] = counts['raw_imu'] > 0 and counts['routed_imu'] > 0
            if args.stage == 'graph':
                result['success'] &= counts['odometry'] > 0 and bool(graph.rgb_map.frames)
            if not result['success']:
                raise RuntimeError('benchmark did not produce required sensor/odometry/map samples')
    except BaseException:
        result.update(success=False, error=traceback.format_exc(), ingress=ingress.diagnostics())
        raise
    finally:
        if failure is not None:
            failure.cancel()
            await asyncio.gather(failure, return_exceptions=True)
        (args.output/'result.json').write_text(json.dumps(result, indent=2))


def observe(args):
    import psutil
    argv = [sys.executable, str(Path(__file__).resolve()), '--worker', '--source-root', str(args.source_root),
            '--config', str(args.config), '--output', str(args.output), '--stage', args.stage,
            '--warmup', str(args.warmup), '--seconds', str(args.seconds)]
    env = dict(os.environ, OPENBLAS_NUM_THREADS='1', MKL_NUM_THREADS='1', BLIS_NUM_THREADS='1')
    last, cpu, peak_rss, rss_samples, observations = {}, 0., 0, [], 0
    started = stopped = None
    with (args.output/'run.log').open('w') as log:
        process = subprocess.Popen(argv, stdout=log, stderr=subprocess.STDOUT, env=env)
        try:
            root = psutil.Process(process.pid)
            while process.poll() is None:
                measuring = (args.output/'measuring.json').exists() and not (args.output/'measured.json').exists()
                now = time.monotonic()
                if measuring:
                    if started is None:
                        started = now
                    stopped = now
                    rss = 0
                    for child in [root, *root.children(recursive=True)]:
                        try:
                            key = child.pid, child.create_time()
                            times = child.cpu_times()
                            total = times.user + times.system
                            if key in last:
                                cpu += max(0., total-last[key])
                            last[key] = total
                            rss += child.memory_info().rss
                        except psutil.Error:
                            pass
                    rss_samples.append(rss)
                    peak_rss = max(peak_rss, rss)
                    observations += 1
                time.sleep(.02)
        except BaseException:
            process.send_signal(signal.SIGINT)
            process.wait(timeout=30)
            raise
    elapsed = stopped-started if started is not None and stopped is not None else None
    report = dict(exit_code=process.returncode, observer_seconds=elapsed, samples=observations,
        cpu_seconds=cpu, cpu_percent=cpu/elapsed*100 if elapsed else None,
        peak_rss_bytes=peak_rss, rss_bytes=distribution(rss_samples),
        metric='CPU seconds / observed wall seconds across worker and native children; 100% is one core. '
               'RSS sums simultaneous per-process RSS and can double-count shared pages. '
               'Reception delay includes the observer polling interval; it is not device-to-host latency.')
    (args.output/'resources.json').write_text(json.dumps(report, indent=2))
    print(json.dumps(dict(output=str(args.output), **report)), flush=True)
    return process.returncode


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source-root', type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--stage', choices=('ingress', 'graph'), default='graph')
    parser.add_argument('--warmup', type=float, default=15.)
    parser.add_argument('--seconds', type=float, default=30.)
    parser.add_argument('--worker', action='store_true', help=argparse.SUPPRESS)
    args = parser.parse_args()
    args.source_root, args.config, args.output = (p.resolve() for p in (args.source_root, args.config, args.output))
    if args.warmup < 0 or args.seconds <= 0:
        parser.error('warmup must be nonnegative and seconds positive')
    if not args.worker:
        args.output.mkdir(parents=True, exist_ok=False)
    if args.worker:
        asyncio.run(worker(args))
    else:
        raise SystemExit(observe(args))


if __name__ == '__main__':
    main()
