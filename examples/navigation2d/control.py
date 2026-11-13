"""pyrobo computation and independently expiring command execution."""
import asyncio
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
import time
from uuid import uuid4

import numpy as np
from pyrobo import Navigator, pose2d, Bounds2D, PointCloud, Twist2D, Footprint
from pyrobo.core import MotionPolicy, MotionRequest, MotionResult, MotionStatus, SafetyAssessment, Diagnostics
from pyrobo.runtime.leases import CommandProposal, LeaseExecutor
from rsim import Component, CommandEnvelope, VelocityCommand

from .observations import observation, healthy


class Mission(Component):
    def __init__(self):
        super().__init__()
        self.intent = self.signal('intent', clock='host:monotonic', history=4)
        self.current = dict(epoch=uuid4().hex, mode='stop', home=None, expires=0.)

    async def open(self):
        await self.set('stop')

    async def set(self, mode, *, home=None, goal=None, speed=None, timeout=0.):
        self.current = dict(epoch=uuid4().hex, mode=mode, home=home,
                            goal=goal, speed=speed, expires=time.monotonic()+timeout)
        await self.intent.publish(self.current, stamp_ns=time.monotonic_ns(), clock='host:monotonic')

    async def adjust_spin(self, speed):
        # Keep the original phase deadline and planner epoch.
        self.current = dict(self.current, speed=speed)
        await self.intent.publish(self.current, stamp_ns=time.monotonic_ns(), clock='host:monotonic')


def bounded_observation(data, mission, recipe, dt, *, now=None):
    result = observation(data, dt, now=now, bootstrap=mission['mode'] == 'initial_spin')
    if mission.get('home') is not None and recipe.max_distance is not None:
        x, y = mission['home'][:2]
        b, r = result.bounds, recipe.max_distance
        result = replace(result, bounds=Bounds2D(max(b.xmin, x-r), min(b.xmax, x+r),
                                                 max(b.ymin, y-r), min(b.ymax, y+r)))
        angles = np.linspace(-np.pi, np.pi, max(64, int(np.ceil(2*np.pi*r/.03))), endpoint=False)
        fence = np.column_stack((x+r*np.cos(angles), y+r*np.sin(angles)))
        result = replace(result, obstacles=PointCloud(np.vstack((result.obstacles.points[:, :2], fence)),
            result.frame, timestamp=result.obstacles.timestamp))
    return result


class Navigation(Component):
    """One serial background worker owns Navigator/DWA state; never the actuator."""
    def __init__(self, snapshots, missions, recipe):
        super().__init__(inputs=(snapshots, missions))
        self.snapshots, self.missions, self.recipe = snapshots, missions, recipe
        self.proposals = self.signal('proposals', clock='host:monotonic', history=2)
        self.status = self.signal('status', clock='host:monotonic', history=8)
        self.pool = None

    async def open(self):
        self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix='pyrobo-navigation2d')
        self.navigator = self.stack = None
        self.epoch = None
        self.last_source = 0.
        self.sequence = 0
        self.task('plan-and-dwa', self.compute, hz=1/self.recipe.control_period)

    def solve(self, data, mission):
        started = time.monotonic()
        if self.stack is None or self.cell_radius != data['cell_radius']:
            self.cell_radius = data['cell_radius']
            self.stack = self.recipe.stack(cell_radius=self.cell_radius)
            plant, index, optimizer, guard = self.stack.control()
            self.navigator = Navigator(model=self.stack.model, footprint=self.stack.footprint,
                dynamics=plant, local_optimizer=optimizer, global_planner=self.stack.global_planner(),
                settings=self.stack.navigation, index=index, safety=guard,
                max_cloud_age=self.recipe.map_timeout or self.recipe.input_timeout, retry_interval=.5)
            self.epoch = None
        if mission['epoch'] != self.epoch:
            self.navigator.reset()
            self.epoch = mission['epoch']
        o = bounded_observation(data, mission, self.recipe, self.recipe.control_period,
                                now=data.get('captured_at', data['source_times']['odom']))
        if mission['mode'] in ('initial_spin', 'spin'):
            request = MotionRequest(MotionPolicy.TELEOP_STOP, o.timestamp,
                desired=Twist2D(0., mission['speed']),
                max_turn_deviation=0., max_lateral_deviation=0., ttl=self.recipe.command_ttl)
            # A prescribed in-place turn has one candidate. Prove that full
            # command with the same guard; a DWA search adds no path choice.
            motion = MotionResult(self.stack.model.command(0., mission['speed']),
                MotionStatus.TRACKING, SafetyAssessment.SAFE_UNDER_MODEL, None, Diagnostics())
            motion = self.navigator.safety.enforce(o, motion, request)
            path, status = np.empty((0, 2)), 'spinning'
        else:
            goal = pose2d(*mission['goal'], frame=data['frame'])
            request = self.navigator.make_motion_request(o, goal=goal)
            motion = self.navigator.optimizer.optimize(o, request)
            # DWA already checks candidate sweeps and braking. The independent
            # execution component re-proves the chosen command on NEW inputs;
            # repeating its final gate here only ages the same planning data.
            status = str(self.navigator.status)
            path = self.navigator.path.xy.copy()
        return dict(native=self.stack.model.encode_command(motion.command), command_mode=motion.command.mode,
                    safe=motion.safe, reason=motion.diagnostics.reason, status=status, path=path,
                    compute_ms=(time.monotonic()-started)*1000, feasible=motion.diagnostics.feasible_count)

    async def compute(self):
        if not self.snapshots.frames or not self.missions.frames:
            return
        frame, mission = self.snapshots.frames[-1], self.missions.frames[-1].data
        data, now = frame.data, time.monotonic()
        if (healthy(data, self.recipe, now) or mission['mode'] == 'stop' or now >= mission['expires']
                or data['source_times']['odom'] <= self.last_source):
            return
        self.last_source = data['source_times']['odom']
        result = await asyncio.get_running_loop().run_in_executor(self.pool, self.solve, data, mission)
        self.sequence += 1
        # Anchor the proposal at capture BEFORE computation. Measurement ages
        # remain in source_times and are independently checked by both gates.
        issued = frame.stamp_ns/1e9
        packet = dict(result, sequence=self.sequence, epoch=mission['epoch'],
            map_revision=data.get('map_epoch', data['map_revision']),
            issued_at=issued, valid_until=issued+self.recipe.command_ttl)
        await self.proposals.publish(packet, stamp_ns=int(packet['issued_at']*1e9), clock='host:monotonic')
        await self.status.publish(packet, stamp_ns=int(packet['issued_at']*1e9), clock='host:monotonic')

    async def close(self):
        if self.pool is not None:
            await asyncio.to_thread(self.pool.shutdown, wait=True, cancel_futures=True)
            self.pool = None


class Execution(Component):
    """Fresh scan/map gate and bounded command leases, independent of planning."""
    def __init__(self, snapshots, proposals, missions, recipe, *, motion_enabled, arbitration=None):
        super().__init__(inputs=(snapshots, proposals, missions, *((arbitration,) if arbitration is not None else ())))
        self.snapshots, self.proposals, self.missions, self.recipe = snapshots, proposals, missions, recipe
        self.motion_enabled = motion_enabled
        self.arbitration = arbitration
        self.body_radius = Footprint(**recipe.footprint).radius
        self.commands = self.signal('commands', clock='host:monotonic', history=2)
        self.status = self.signal('status', clock='host:monotonic', history=8)

    async def open(self):
        self.executor = self.stack = None
        self.previous = self.sequence = 0
        self.epoch = uuid4().hex
        self.task('verify-and-execute', self.execute, hz=1/self.recipe.execution_period)

    async def execute(self):
        now = time.monotonic()
        deadline = now + self.recipe.command_ttl
        value, reason = VelocityCommand(), 'waiting_for_inputs'
        safe = False
        if self.snapshots.frames and self.missions.frames:
            data, mission = self.snapshots.frames[-1].data, self.missions.frames[-1].data
            reason = healthy(data, self.recipe, now)
            if (self.arbitration is not None and self.arbitration.frames
                    and self.arbitration.frames[-1].data.get('selected') == 'manual'):
                reason = 'manual_override'
            active = self.motion_enabled and mission['mode'] != 'stop' and now < mission['expires']
            if not reason and active:
                if not data.get('body_clear', False):
                    reason = 'body_outside_free_map'
                elif mission['mode'] != 'initial_spin' and not data.get('body_known_free', False):
                    reason = 'body_in_unknown_map'
                elif mission.get('home') is not None and self.recipe.max_distance is not None:
                    if np.linalg.norm(np.asarray(data['pose'][:2])-np.asarray(mission['home'][:2]))+self.body_radius > self.recipe.max_distance:
                        reason = 'body_outside_mission_radius'
            if not reason and active:
                if self.stack is None or self.cell_radius != data['cell_radius']:
                    self.cell_radius = data['cell_radius']
                    self.stack = self.recipe.stack(cell_radius=self.cell_radius)
                    self.executor = LeaseExecutor(self.stack.control()[-1], max_result_age=self.recipe.command_ttl,
                                                  max_horizon=self.recipe.command_ttl, bound_to_proposal=True)
                incoming = self.proposals.frames[-1] if self.proposals.frames else None
                proposal = None
                if incoming is not None and incoming.sequence != self.previous:
                    self.previous = incoming.sequence
                    p = incoming.data
                    proposal = CommandProposal(self.stack.model.decode_command(p['native'], p['command_mode']),
                        p['issued_at'], p['valid_until'], p['sequence'], p['epoch'], p['map_revision'])
                version = data.get('map_epoch', data['map_revision'])
                # Prove the full possible downstream interval. The executor
                # then bounds its history to the SELECTED proposal's deadline;
                # an old proposal must not shorten a newly accepted command.
                deadline = min(deadline, mission['expires'])
                o = bounded_observation(data, mission, self.recipe, deadline-now, now=now)
                # Ordinary map growth does not change command coordinates.
                # The guard re-proves safety on this latest cloud every tick.
                result = self.executor.step(o, task_epoch=mission['epoch'],
                    map_revision=version, proposal=proposal)
                deadline = self.executor.last_deadline
                safe, reason = result.safe, result.diagnostics.reason
                if result.command.mode == 'track':
                    command = result.command
                    value = VelocityCommand((command.left+command.right)/2,
                                            (command.right-command.left)/self.stack.model.track)
                    if self.executor.active is not None:
                        deadline = min(deadline, self.executor.active.valid_until, mission['expires'])
                # Rotation stages never translate, including recovery policies.
                if mission['mode'] in ('initial_spin', 'spin') and abs(value.linear_x) > 1e-9:
                    value, reason, safe = VelocityCommand(), 'spin_translation_rejected', False
                    self.executor = self.stack = None
                if abs(value.linear_x) > self.recipe.max_linear+1e-9 or abs(value.angular_z) > self.recipe.max_angular+1e-9:
                    value, reason, safe = VelocityCommand(), 'speed_limit_rejected', False
                    self.executor = self.stack = None
            else:
                reason = reason or ('motion_disabled' if not self.motion_enabled else 'mission_stopped_or_expired')
                # This branch sends a stop outside LeaseExecutor. Discard its
                # propagation history rather than claiming the previous track
                # command was actually held through this externally gated stop.
                self.executor = self.stack = None
        if deadline <= time.monotonic():
            value, reason, safe = VelocityCommand(), 'execution_deadline_elapsed', False
            deadline = time.monotonic()+2*self.recipe.execution_period
            self.executor = self.stack = None
        self.sequence += 1
        # A finite downstream lease is re-proved every execution tick. A dead
        # event loop/Notebook cannot renew it. Connect preserves the envelope.
        envelope = CommandEnvelope(value, 'navigation2d', self.epoch, self.sequence,
                                   int(deadline*1e9))
        await self.commands.publish(envelope, stamp_ns=int(now*1e9), clock='host:monotonic')
        await self.status.publish(dict(sequence=self.sequence, command=[value.linear_x, value.angular_z],
                                  safe=safe, reason=reason, compute_ms=(time.monotonic()-now)*1000,
                                  deadline=deadline),
                                  stamp_ns=int(now*1e9), clock='host:monotonic')
