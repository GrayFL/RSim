"""One administrative command entrance for Notebook, DDS and RViz clients."""
import asyncio
from collections import OrderedDict
import time
import uuid
import math

import numpy as np
from rsim.core import Component, CommandSink, CommandRejected


class NavigationCommands(Component):
    def __init__(self, session):
        super().__init__(session.observations, session.navigation, session.execution, session.connection,
                         inputs=(session.observations.snapshots, session.navigation.status,
                                 session.execution.status, session.frames.global_pose))
        self.session = session
        self.command = CommandSink(self, 'command', self.apply, max_ttl=2., fallback=None, safe=lambda _: None)
        for key in ('status', 'path', 'trajectory', 'results'):
            setattr(self, key, self.signal(key, history=16, clock='host:monotonic'))
        self.pose = self.signal('pose', history=64, clock='ros:system')
        self.pose_sequence = 0
        self.jobs = OrderedDict()
        self.selected_goal = None
        self.worker = None
        self.state = 'idle'
        self.track = []
        self.last_pose_stamp = None

    async def open(self):
        self.task('navigation-feedback', self.report, hz=10)

    async def stop(self):
        # Stop first, then wait for preparation/cleanup to finish; a cancelled
        # preview or delayed result cannot revive the old navigation epoch.
        await self.session.mission.set('stop')
        if self.worker is not None and not self.worker.done():
            self.worker.cancel()
            await asyncio.gather(self.worker, return_exceptions=True)
        self.worker = None

    async def apply(self, envelope):
        value = envelope.value
        if not isinstance(value, dict) or not isinstance(value.get('op'), str):
            raise CommandRejected('expected a JSON object with op')
        op = value['op']
        if op == 'result':
            if set(value) != {'op', 'job'} or value['job'] not in self.jobs:
                raise CommandRejected('unknown job')
            return dict(self.jobs[value['job']])
        if op == 'status':
            return self.status.frames[-1].data if self.status.frames else dict(state=self.state)
        if op not in ('pause', 'cancel', 'end') and (not self.session.running or self.session.home is None):
            raise CommandRejected('navigation inputs are not ready')
        if op == 'goal':
            if set(value) != {'op', 'goal', 'frame_id'} or value['frame_id'] != self.session.recipe.map_frame:
                raise CommandRejected('goal must declare the configured map frame_id')
            try:
                goal = self.session.checked_goal(value['goal'], self.session.data(), self.session.observations.grid)
            except (ValueError, LookupError, TypeError) as exc:
                raise CommandRejected(str(exc)) from exc
            await self.stop()
            self.selected_goal, self.session.target, self.state = goal, None, 'goal_selected'
            return dict(accepted=True, goal=goal, frame_id=value['frame_id'])
        if set(value) - ({'op', 'timeout'} if op in ('start', 'resume', 'return_home') else {'op'}):
            raise CommandRejected('unexpected operation arguments')
        timeout = value.get('timeout', self.session.recipe.phase_timeout)
        if type(timeout) not in (int, float) or not math.isfinite(timeout) or not 0 < timeout <= 3600:
            raise CommandRejected('timeout must be positive and at most 3600 seconds')
        if op in ('pause', 'cancel', 'end'):
            await self.stop()
            self.state = 'paused' if op == 'pause' else 'idle' if op == 'cancel' else 'ended'
            if op != 'pause':
                self.selected_goal = self.session.target = None
            return dict(accepted=True, state=self.state)
        if op not in ('preview', 'start', 'resume', 'spin', 'initial_spin', 'mission', 'select_target', 'return_home'):
            raise CommandRejected('unknown navigation operation')
        if self.worker is not None and not self.worker.done():
            raise CommandRejected('an operation is running; pause or cancel it first')
        if op == 'resume' and self.state != 'paused':
            raise CommandRejected('resume requires a paused goal')
        if op in ('start', 'resume', 'spin', 'initial_spin', 'mission', 'return_home') and not self.session.recipe.motion_enabled:
            raise CommandRejected('navigation motion is disabled')
        if op == 'return_home':
            self.selected_goal = self.session.home
        if op in ('preview', 'start', 'resume', 'return_home') and self.selected_goal is None:
            raise CommandRejected('select a goal first')
        job = uuid.uuid4().hex
        self.jobs[job] = dict(job=job, op=op, done=False, state='running', timeout=timeout)
        while len(self.jobs) > 32:
            self.jobs.popitem(last=False)
        self.state = 'previewing' if op in ('preview', 'select_target') else 'running'
        self.worker = asyncio.create_task(self.perform(job), name='rsim:navigation-operation')
        return dict(accepted=True, job=job)

    async def perform(self, job):
        result = self.jobs[job]
        op = result['op']
        try:
            if op == 'preview':
                value = await self.session.plan_goal(self.selected_goal)
                self.state = 'ready'
            elif op == 'select_target':
                value = await self.session.select_target()
                self.selected_goal, self.state = value['goal'], 'ready'
            elif op in ('spin', 'initial_spin'):
                value = await self.session.spin(initial=op == 'initial_spin')
                self.state = 'completed'
            elif op == 'mission':
                value = await self.session.run_mission()
                self.state = 'completed'
            else:
                value = await self.session.navigate(self.selected_goal, timeout=result['timeout'])
                self.state = 'completed'
            # Full planner paths remain local; DDS visualization is bounded.
            if isinstance(value, dict) and 'path' in value:
                value = dict(value, path=display_path(value['path']))
            result.update(done=True, state='completed', result=value)
        except asyncio.CancelledError:
            result.update(done=True, state='cancelled')
        except Exception as exc:
            result.update(done=True, state='failed', error=f'{type(exc).__name__}: {exc}')
            self.state = 'failed'
        if not self._closed and not self._closing and self._failure is None:
            await self.results.publish(dict(result), stamp_ns=time.monotonic_ns(), clock='host:monotonic')

    async def report(self):
        session = self.session
        data = session.observations.last or {}
        execution = session.execution.status.frames[-1].data if session.execution.status.frames else {}
        pose = data.get('pose')
        source_stamp = data.get('source_times', {}).get('odom')
        if pose is not None and source_stamp != self.last_pose_stamp:
            self.last_pose_stamp = source_stamp
            self.track.append(list(pose[:2]))
            self.track = self.track[-4096:]
        now = time.monotonic_ns()
        frame_id = session.recipe.map_frame
        if session.frames.global_pose.frames:
            frame = session.frames.global_pose.frames[-1]
            if frame.sequence > self.pose_sequence:
                self.pose_sequence = frame.sequence
                p = frame.data
                await self.pose.publish(dict(position=p.position.tolist(), rotation=p.quat.tolist(),
                    wrd_frame=p.wrd_frame, ego_frame=p.ego_frame), stamp_ns=frame.stamp_ns,
                    clock=frame.clock, received_ns=frame.received_ns)
        await self.status.publish(dict(state=self.state, ready=data.get('ready', False),
            phase=session.mission.current['mode'],
            expired_commands=session.connection.dropped,
            reason=data.get('reason'), pose=pose, frame_id=frame_id, goal=self.selected_goal,
            home=session.home, execution=execution, jobs=[{k: v for k, v in j.items() if k != 'result'}
                                                       for j in list(self.jobs.values())[-4:]]),
            stamp_ns=now, clock='host:monotonic')
        path = session.target.get('path', []) if session.target else []
        if session.navigation.status.frames and self.state == 'running':
            path = session.navigation.status.frames[-1].data.get('path', path)
        await self.path.publish(dict(frame_id=frame_id, points=display_path(path)), stamp_ns=now, clock='host:monotonic')
        await self.trajectory.publish(dict(frame_id=frame_id, points=display_path(self.track)), stamp_ns=now, clock='host:monotonic')

    async def close(self):
        if self.worker is not None and not self.worker.done():
            self.worker.cancel()
            await asyncio.gather(self.worker, return_exceptions=True)


def display_path(points):
    points = np.asarray(points, dtype=float).reshape(-1, 2)
    if len(points) > 256:
        points = points[np.linspace(0, len(points)-1, 256, dtype=int)]
    return points.tolist()
