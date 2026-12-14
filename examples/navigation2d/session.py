"""Independent navigation provider; all prerequisites are connected inputs."""
import asyncio
from dataclasses import asdict
from pathlib import Path
from datetime import datetime
import tempfile
import json
import time

import numpy as np
from pyrobo import Footprint, pose2d
from rsim import Runtime, Connect, ProcessPlacement
from rsim.transport.descriptor import DescriptorTransport, TransportConfig
from rsim.runtime import RuntimeOptions, RuntimePaths
from rsim.drivers.configuration import positive

from .control import Mission, Navigation, Execution, bounded_observation
from .geometry import wrap
from .observations import NavigationObservations, healthy


class TurnProgress:
    """Integrate signed local yaw: 0 and 2π must not be the same task."""
    def __init__(self, angle):
        self.previous, self.total = angle, 0.

    def update(self, angle):
        delta = float(wrap(angle-self.previous))
        if abs(delta) > .5:
            raise RuntimeError('local odometry jumped during a turn')
        self.total += delta
        self.previous = angle
        return self.total


class Session:
    def __init__(self, recipe, *, sources=None, actuator=None, ros=None):
        if recipe.motion_enabled and not recipe.geometry_confirmed:
            raise ValueError('measure the full body and confirm geometry before enabling motion')
        from rsim.drivers.configuration import connect_source, shared_ros_context
        from rsim.core.signal import as_signal
        from rsim.devices import Chassis
        from rsim.runtime.command_service import CommandService
        from .frames import FrameInputs
        from .commands import NavigationCommands
        self.recipe, self.backend = recipe, 'external'
        root = next(p for p in Path(__file__).resolve().parents
                    if (p/'pyproject.toml').is_file() and (p/'rsim').is_dir())
        output = root/'assets/navigation2d'
        output.mkdir(parents=True, exist_ok=True)
        self.directory = Path(tempfile.mkdtemp(dir=output, prefix=datetime.now().strftime('%Y%m%d-%H%M%S-')))
        (self.directory/'navigation-recipe.json').write_text(json.dumps(asdict(recipe), indent=2)+'\n')
        injected = dict(sources or {})
        if set(injected)-{'map', 'odom', 'scan', 'state', 'pose'}:
            raise ValueError('unknown navigation input')
        ros = shared_ros_context(ros, *injected.values())
        connected = {key: as_signal(injected[key]) if key in injected else
                     connect_source(recipe.sources[key], kind=kind, ros=ros)
                     for key, kind in (('map', 'grid'), ('odom', 'odom'), ('scan', 'scan'), ('state', 'state'))}
        global_pose = injected.get('pose')
        if global_pose is None and 'pose' in recipe.sources:
            global_pose = connect_source(recipe.sources['pose'], kind='pose', ros=ros)
        self.frames = FrameInputs(connected['odom'], recipe=recipe, ros=ros, global_pose=global_pose)
        self.robot = Chassis(**dict(channel='navigation') | recipe.actuator) if actuator is None else actuator
        self.observations = NavigationObservations(pose=self.frames.pose, odometry=connected['odom'],
            grid=connected['map'], map_pose=self.frames.global_pose, scan=connected['scan'],
            hardware_state=connected['state'], recipe=recipe)
        self.mission = Mission()
        self.navigation = Navigation(self.observations.snapshots, self.mission.intent, recipe)
        self.execution = Execution(self.observations.snapshots, self.navigation.proposals, self.mission.intent,
            recipe, motion_enabled=recipe.motion_enabled, arbitration=getattr(self.robot, 'state', None))
        self.connection = Connect(self.execution.commands, self.robot.velocity, hz=None)
        self.tools = NavigationCommands(self)
        settings = dict(recipe.command_service)
        service = CommandService(settings.pop('name', 'navigation2d'), self.tools.command,
            outputs={name: getattr(self.tools, name) for name in ('status', 'pose', 'path', 'trajectory', 'results')}, **settings)
        transport = TransportConfig()
        roots = [service]
        if recipe.rviz.get('enabled', False):
            from .rviz import RVizBridge
            from .device import NavigationDevice
            client = NavigationDevice(**recipe.command_service)
            client.dependencies += (service,)
            roots.append(RVizBridge(client, ros=ros, recipe=recipe))
        self.runtime = Runtime(DescriptorTransport(transport), *roots,
            placement={self.navigation: ProcessPlacement('navigation2d-planning', transport)},
            options=RuntimeOptions(paths=RuntimePaths(log_root=self.directory/'runtime')))
        self.home = self.target = None
        self.events, self.records = [], []
        self.monitor = self.recorder = None
        self.running = False
        self._phase = False

    def event(self, name, **values):
        record = dict(event=name, monotonic=time.monotonic(), **values)
        self.events.append(record)
        print(json.dumps(record), flush=True)

    async def __aenter__(self):
        return await self.start()

    async def __aexit__(self, *args):
        await self.close()

    async def start(self):
        if self.running:
            raise RuntimeError('session already running')
        try:
            # Import/backend/font initialization can hold the GIL for hundreds
            # of milliseconds. Finish it before starting time-sensitive inputs.
            from scipykit.mtp_initializer import subplots, plt
            figure, _ = subplots()
            figure.canvas.draw()
            plt.close(figure)
            await self.runtime.__aenter__()
            self.running = True
            self.monitor = asyncio.create_task(self.runtime.wait())
            self.recorder = asyncio.create_task(self.record())
            await self.wait_ready()
            self.home = list(self.data()['pose'])
            self.event('ready', backend=self.backend, home=self.home, directory=str(self.directory))
            return self
        except BaseException:
            await self.close()
            raise

    def data(self):
        if self.monitor and self.monitor.done():
            self.monitor.result()
            raise RuntimeError('runtime ended')
        data = self.observations.last or {}
        reason = healthy(data, self.recipe, time.monotonic())
        if reason:
            raise LookupError(reason)
        return data

    async def wait_ready(self, timeout=None):
        end = time.monotonic() + (timeout or 40.)
        reason = ''
        while time.monotonic() < end:
            try:
                return self.data()
            except LookupError as exc:
                reason = str(exc)
            await asyncio.sleep(.1)
        raise TimeoutError('navigation inputs not ready: '+reason)

    async def phase_data(self):
        # Short callback/input gaps are fail-closed in Execution. A prolonged
        # gap aborts the phase, and an interlock always requires a new phase.
        end = time.monotonic()+1.
        while True:
            try:
                return self.data()
            except LookupError as exc:
                if 'interlock' in str(exc) or time.monotonic() >= end:
                    raise
            await asyncio.sleep(.05)

    async def stop(self):
        """Stop the current phase; keep RTAB and sensor recording running."""
        if self.running:
            await self.mission.set('stop')
            await asyncio.sleep(2*self.recipe.execution_period)

    async def settled(self, timeout=5.):
        end, since = time.monotonic()+timeout, None
        while time.monotonic() < end:
            data = await self.phase_data()
            if self.at_rest(data):
                since = since or time.monotonic()
                if time.monotonic()-since > .5:
                    return data
            else:
                since = None
            await asyncio.sleep(.05)
        raise TimeoutError('robot did not settle')

    @staticmethod
    def at_rest(data):
        return np.all(np.abs(data['velocity']) < [.012, .025])

    def begin_phase(self, *, motion=True):
        if not self.running or self._phase:
            raise RuntimeError('session must be running with no other phase active')
        if motion and not self.execution.motion_enabled:
            raise RuntimeError('hardware motion is disabled in this recipe')
        self._phase = True
        return self.mission.current['epoch']

    def check_epoch(self, epoch):
        if self.mission.current['epoch'] != epoch:
            raise asyncio.CancelledError('phase stopped')

    async def spin(self, *, initial=False):
        preparing = self.begin_phase()
        progress = None
        try:
            data = await self.settled()
            self.check_epoch(preparing)
            if not data['body_clear'] or (not initial and not data['body_known_free']):
                raise RuntimeError('body is not in sufficient mapped free space for this turn')
            if initial and np.linalg.norm(np.asarray(data['pose'][:2])-np.asarray(self.home[:2])) > self.recipe.goal_tolerance:
                raise ValueError('initial scan is only allowed at the startup position')
            progress = TurnProgress(data['local_pose'][2])
            await self.mission.set('initial_spin' if initial else 'spin', home=self.home,
                speed=self.recipe.max_angular, timeout=self.recipe.phase_timeout)
            epoch, end = self.mission.current['epoch'], self.mission.current['expires']
            self.event('spin_started', initial=initial)
            while time.monotonic() < end:
                if self.mission.current['epoch'] != epoch:
                    raise asyncio.CancelledError('phase stopped')
                data = await self.phase_data()
                angle = progress.update(data['local_pose'][2])
                remaining = 2*np.pi-angle
                if remaining <= self.recipe.yaw_tolerance:
                    await self.stop()
                    data = await self.settled()
                    angle = progress.update(data['local_pose'][2])
                    self.event('spin_finished', initial=initial, radians=angle)
                    return angle
                speed = min(self.recipe.max_angular, max(.02, .8*remaining))
                await self.mission.adjust_spin(speed)
                await asyncio.sleep(.05)
            raise TimeoutError(f'turn incomplete: {progress.total:.3f} radians')
        except BaseException as exc:
            self.event('phase_failed', phase='spin', error=f'{type(exc).__name__}: {exc}')
            raise
        finally:
            try:
                await self.stop()
            finally:
                self._phase = False

    def checked_goal(self, goal, data, grid):
        """Map metres and optional yaw radians; the complete destination is free."""
        goal = np.array(goal, dtype=float, copy=True)
        if goal.shape not in ((2,), (3,)) or not np.isfinite(goal).all():
            raise ValueError('goal must be finite [x, y] or [x, y, yaw_radians]')
        if goal.shape == (2,):
            delta = goal-np.asarray(data['pose'][:2])
            heading = np.arctan2(delta[1], delta[0]) if np.linalg.norm(delta) > 1e-9 else data['pose'][2]
            goal = np.append(goal, heading)
        goal[2] = wrap(goal[2])
        body = Footprint(**self.recipe.footprint)
        if (self.recipe.max_distance is not None and
                np.linalg.norm(goal[:2]-np.asarray(self.home[:2]))+body.radius > self.recipe.max_distance):
            raise ValueError('complete goal footprint is outside the mission radius')
        if not grid.body_clear(pose2d(*goal, frame=data['frame']), body):
            raise ValueError('complete goal footprint must be inside known free map space')
        return goal.tolist()

    async def choose_route(self, candidates, data, epoch):
        """One snapshot for preview; recheck its destination on the latest map."""
        if not data['body_known_free']:
            raise RuntimeError('observe free space around the complete body before selecting a route')
        grid = self.observations.grid
        def choose():
            stack = self.recipe.stack(cell_radius=data['cell_radius'])
            _, index, _, _ = stack.control()
            o = bounded_observation(data, dict(mode='navigate', home=self.home), self.recipe, self.recipe.control_period)
            world = index.get(o.obstacles)
            planner = stack.global_planner()
            rejected = []
            for candidate in candidates:
                try:
                    goal = self.checked_goal(candidate['goal'], data, grid)
                except ValueError as exc:
                    rejected.append(str(exc))
                    continue
                result = planner.plan(o.chassis.pose, pose2d(*goal, frame=o.frame), world, o.bounds)
                if result.success:
                    return dict(candidate, goal=goal, path=result.route.xy.tolist(), planner=self.recipe.planner,
                                map_revision=data['map_revision'], rejected=rejected)
                rejected.append(str(result.status))
            raise RuntimeError(f'no reachable route in known free space; {len(candidates)} candidates, {rejected}')
        target = await asyncio.to_thread(choose)
        self.check_epoch(epoch)
        self.checked_goal(target['goal'], self.data(), self.observations.grid)
        self.target = target
        return target

    async def plan_goal(self, goal):
        """Preview a manually selected map goal without sending motion commands.

        Accept [x, y] (heading towards the point) or [x, y, yaw_radians].
        A failed selection clears the old target, so navigate() cannot run it.
        """
        epoch = self.begin_phase(motion=False)
        self.target = None
        try:
            data = await self.settled()
            self.check_epoch(epoch)
            goal = self.checked_goal(goal, data, self.observations.grid)
            target = await self.choose_route([dict(goal=goal)], data, epoch)
            self.event('target_selected', source='manual', **target)
            return target
        finally:
            self._phase = False

    async def select_target(self):
        """Known-space clearance peaks, then a real pyrobo reachability check."""
        epoch = self.begin_phase(motion=False)
        self.target = None
        try:
            data = await self.settled()
            self.check_epoch(epoch)
            candidates = self.observations.grid.candidates(data['pose'], self.home, self.recipe)
            target = await self.choose_route(candidates, data, epoch)
            self.event('target_selected', source='automatic', **target)
            return target
        finally:
            self._phase = False

    async def navigate(self, goal=None, *, timeout=None):
        """Navigate to a previewed or explicit goal; replan before moving.

        timeout overrides the finite per-phase time budget, not command leases.
        """
        if goal is None:
            if self.target is None:
                raise ValueError('plan_goal or select_target first')
            goal = self.target['goal']
        duration = self.recipe.phase_timeout if timeout is None else timeout
        positive(duration, 'navigation timeout')
        preparing = self.begin_phase()
        self.target = None
        try:
            data = await self.settled()
            self.check_epoch(preparing)
            if not data['body_known_free']:
                raise RuntimeError('the complete body must start in known free space')
            goal = self.checked_goal(goal, data, self.observations.grid)
            await self.choose_route([dict(goal=goal)], data, preparing)
            await self.mission.set('navigate', home=self.home, goal=goal, timeout=duration)
            epoch, end = self.mission.current['epoch'], self.mission.current['expires']
            self.event('navigation_started', goal=goal, timeout_s=duration)
            settled_since = None
            while time.monotonic() < end:
                if self.mission.current['epoch'] != epoch:
                    raise asyncio.CancelledError('phase stopped')
                data = await self.phase_data()
                error = np.asarray(data['pose'])-goal
                if (np.linalg.norm(error[:2]) <= self.recipe.goal_tolerance
                        and abs(wrap(error[2])) <= self.recipe.yaw_tolerance and self.at_rest(data)):
                    stamp = data['source_times']['odom']
                    if settled_since is None:
                        settled_since = stamp
                    elif stamp - settled_since >= .5:
                        self.check_epoch(epoch)
                        self.event('navigation_finished', goal=goal, pose=list(data['pose']))
                        return data['pose']
                else:
                    settled_since = None
                await asyncio.sleep(.1)
            raise TimeoutError('navigation did not reach the goal; inspect execution and planner logs')
        except BaseException as exc:
            self.event('phase_failed', phase='navigate', error=f'{type(exc).__name__}: {exc}')
            raise
        finally:
            try:
                await self.stop()
            finally:
                self._phase = False

    async def run_mission(self):
        try:
            await self.spin(initial=True)
            await self.select_target()
            await self.navigate()
            await self.spin()
            await self.navigate(self.home)
            self.event('mission_complete')
        finally:
            await self.stop()

    async def record(self):
        with (self.directory/'navigation.jsonl').open('w') as output:
            while True:
                data = self.observations.last or {}
                command = self.execution.status.frames[-1].data if self.execution.status.frames else {}
                planner = self.navigation.status.frames[-1].data if self.navigation.status.frames else {}
                record = dict(monotonic=time.monotonic(), mode=self.mission.current['mode'],
                    ready=data.get('ready', False), reason=data.get('reason'), pose=data.get('pose'),
                    sources=data.get('source_times'), map_revision=data.get('map_revision'),
                    execution=command, planner={k: planner.get(k) for k in ('sequence', 'compute_ms', 'status', 'reason', 'safe')})
                self.records.append(record)
                output.write(json.dumps(record)+'\n')
                output.flush()
                await asyncio.sleep(.1)

    async def preview(self):
        """Render off the runtime loop; return an image path for Notebook display."""
        grid = self.observations.grid
        if grid is None:
            raise LookupError('no map yet')
        positions = np.asarray([r['pose'][:2] for r in tuple(self.records) if r['pose']])
        return await asyncio.to_thread(self._render_preview, grid, self.target, self.home, positions)

    def _render_preview(self, grid, target, home, positions):
        import os
        root = next(p for p in Path(__file__).resolve().parents if (p/'pyproject.toml').is_file())
        os.environ['NOTEBOOK_ASSETS_ROOT'] = str(root/'assets')
        from scipykit.mtp_initializer import subplots, plt
        from matplotlib.colors import ListedColormap
        fig, ax = subplots()
        rows, cols = np.indices((grid.data.shape[0]+1, grid.data.shape[1]+1))
        corners = grid.xy(rows.ravel()-.5, cols.ravel()-.5).reshape((*rows.shape, 2))
        classes = np.where(grid.data < 0, 0, np.where(grid.free, 1, 2))
        ax.pcolormesh(corners[:, :, 0], corners[:, :, 1], classes,
            cmap=ListedColormap(['#cbd5e1', '#ffffff', '#111827']), vmin=0, vmax=2, shading='flat')
        if target:
            path = np.asarray(target['path'])
            ax.plot(path[:, 0], path[:, 1], color='tab:blue', label='planned path')
            ax.plot(*target['goal'][:2], 'x', color='tab:blue')
        if home:
            ax.plot(*home[:2], 'o', color='tab:green', label='home')
        if len(positions):
            ax.plot(positions[:, 0], positions[:, 1], color='tab:orange', label='estimated motion')
        ax.set(xlabel='map x / m', ylabel='map y / m', aspect='equal')
        ax.legend(loc='upper left', bbox_to_anchor=(1.01, 1.))
        path = self.directory/'navigation.png'
        fig.savefig(path, dpi=160, bbox_inches='tight')
        plt.close(fig)
        return path

    async def close(self):
        try:
            await self.stop()
        finally:
            for task in (self.recorder, self.monitor):
                if task is not None:
                    task.cancel()
            await asyncio.gather(*(t for t in (self.recorder, self.monitor) if t is not None), return_exceptions=True)
            try:
                await self.runtime.aclose()
            finally:
                self.running = False
                summary = dict(backend=self.backend, home=self.home, target=self.target, events=self.events,
                    complete=any(e['event']=='mission_complete' for e in self.events))
                command_timings = list(getattr(self.robot, 'command_timings', ()))
                (self.directory/'control-timings.json').write_text(json.dumps(command_timings, indent=2)+'\n')
                summary['expired_commands'] = self.connection.dropped
                timings = list({r['planner']['sequence']: r['planner']['compute_ms']
                    for r in self.records if r['planner'].get('compute_ms') is not None}.values())
                if timings:
                    summary['compute_ms_p50_p95_max'] = np.percentile(timings, [50, 95, 100]).tolist()
                execution = list({r['execution']['sequence']: r['execution']['compute_ms']
                    for r in self.records if r['execution'].get('compute_ms') is not None}.values())
                if execution:
                    summary['execution_ms_p50_p95_max'] = np.percentile(execution, [50, 95, 100]).tolist()
                (self.directory/'navigation-summary.json').write_text(json.dumps(summary, indent=2)+'\n')
