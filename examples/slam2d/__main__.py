"""Run from the project root with python -m examples.slam2d."""
import argparse
import asyncio
from dataclasses import asdict
import json
import math
import signal
import sqlite3
import time

from .config import Recipe, database_info, prepare_session


def pose_value(port):
    if not port.frames:
        return None
    frame = port.frames[-1]
    return dict(stamp_ns=frame.stamp_ns, world=frame.data.wrd_frame,
                position=frame.data.position.tolist(), rotation=frame.data.quat.tolist())


async def run(recipe, *, duration=None):
    from rsim import Runtime
    from .pipeline import build
    from .native import save_grid
    directory = prepare_session(recipe)
    graph = build(recipe, directory)
    from rsim.runtime.command_service import CommandService
    settings = dict(recipe.command_service)
    service = CommandService(settings.pop('name', 'slam2d'), graph.command,
                             outputs={'status': graph.status, 'commands': graph.commands}, **settings)
    print(json.dumps({'session': str(directory), 'mode': recipe.mode,
                      'estimator': recipe.estimator, 'ros_namespace': recipe.prefix}), flush=True)
    stop = asyncio.Event()
    loop = asyncio.get_running_loop()
    for sig in (signal.SIGINT, signal.SIGTERM):
        loop.add_signal_handler(sig, stop.set)
    error = None
    started = time.monotonic()
    try:
        with (directory / 'status.jsonl').open('w') as log:
            async with Runtime(graph if recipe.mode == 'odometry' else service):
                while not stop.is_set() and (duration is None or time.monotonic() - started < duration):
                    frame = await graph.status.get(timeout=recipe.startup_timeout + 5)
                    record = dict(frame.data, pose=pose_value(graph.pose), map_pose=pose_value(graph.map_pose))
                    log.write(json.dumps(record, allow_nan=False) + '\n')
                    log.flush()
                    print(json.dumps(dict(ready=record['ready'], counts=record['counts'],
                        input_age_s=record['input_age_s'], match_age_s=record['match_age_s'],
                        pose=record['pose'], map_pose=record['map_pose']), allow_nan=False), flush=True)
                    try:
                        await asyncio.wait_for(stop.wait(), 1.)
                    except TimeoutError:
                        pass
        status = graph.boundary.last_status
        if not status or not status['ready']:
            raise RuntimeError('run ended before odometry became ready; see session logs')
        if recipe.mode != 'odometry' and not status['counts']['backend']:
            raise RuntimeError('run ended before RTAB-Map processed any scans; see session logs')
        if recipe.mode == 'localization' and not status['counts']['matches']:
            raise RuntimeError('run ended without an accepted saved-map match; check initial pose and scans')
        if recipe.resume and not status['resume_connected']:
            raise RuntimeError('run ended before resume connected to the map; localization and initial motion are required')
    except BaseException as exc:
        error = f'{type(exc).__name__}: {exc}'
        raise
    finally:
        for sig in (signal.SIGINT, signal.SIGTERM):
            loop.remove_signal_handler(sig)
        summary = dict(mode=recipe.mode, estimator=recipe.estimator, error=error,
                       elapsed_s=time.monotonic() - started, status=graph.boundary.last_status)
        if graph.boundary.last_grid is not None:
            save_grid(directory, graph.boundary.last_grid)
            summary['grid_shape'] = list(graph.boundary.last_grid['data'].shape)
        database = directory / 'rtabmap.db'
        if database.is_file():
            try:
                summary['database'] = database_info(database)
            except (ValueError, OSError, sqlite3.Error) as exc:
                summary['database_error'] = str(exc)
        (directory / 'summary.json').write_text(json.dumps(summary, indent=2, allow_nan=False) + '\n')
        print(json.dumps(dict(finished=str(directory), error=error,
            database=summary.get('database'), grid_shape=summary.get('grid_shape'))), flush=True)
    return directory


def main():
    parser = argparse.ArgumentParser(description='Planar RTAB ICP / fused odometry, mapping and saved-map localization')
    parser.add_argument('--config', required=True, help='local recipe YAML')
    parser.add_argument('--mode', choices=('odometry', 'mapping', 'localization'))
    parser.add_argument('--estimator', choices=('icp', 'fused'))
    parser.add_argument('--database', help='saved RTAB database; copied to the new session')
    parser.add_argument('--resume', action='store_true', default=None, help='extend a saved map copy in mapping mode')
    parser.add_argument('--initial-pose', nargs=3, type=float, metavar=('X', 'Y', 'YAW_DEG'))
    parser.add_argument('--duration', type=float, help='stop after this many wall-clock seconds including startup')
    parser.add_argument('--check', action='store_true', help='validate and print recipe; do not start ROS or create files')
    args = parser.parse_args()
    if args.duration is not None and (args.duration <= 0 or not math.isfinite(args.duration)):
        parser.error('--duration must be positive and finite')
    overrides = {key: getattr(args, key) for key in ('mode', 'estimator', 'database', 'resume', 'initial_pose')
                 if getattr(args, key) is not None}
    # CLI paths follow the shell's working directory; YAML paths follow YAML.
    if args.database:
        from pathlib import Path
        overrides['database'] = str(Path(args.database).expanduser().resolve())
    recipe = Recipe.from_config(args.config, overrides=overrides)
    if args.check:
        if recipe.database:
            database_info(recipe.database)
        print(json.dumps(asdict(recipe), indent=2))
        return
    asyncio.run(run(recipe, duration=args.duration))


if __name__ == '__main__':
    main()
