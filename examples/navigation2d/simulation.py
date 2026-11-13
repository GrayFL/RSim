"""Finite-force pyrobo plant and timed sensors; truth never enters navigation."""
from collections import deque
from types import SimpleNamespace
import time

import numpy as np
from pyrobo import Bounds2D, Footprint, pose2d
from pyrobo.simulation.world import Box, World2D, Simulator2D
from rsim import Component, CommandSink, VelocityCommand

from .geometry import interpolate, yaw


class SimulatedRobot(Component):
    def __init__(self, recipe):
        super().__init__()
        self.recipe = recipe
        for name in ('wheel', 'imu', 'scan', 'state'):
            setattr(self, name, self.signal(name, history=512, clock='ros:system'))
        self.velocity = CommandSink(self, 'velocity', self.apply, fallback=VelocityCommand(), safe=self.stop)
        # Asymmetric room and pillar, so ICP can constrain translation and yaw.
        self.world = World2D(Bounds2D(-2., 3.5, -2., 2.8), [Box(.7, 1.05, 1.3, 1.7)], frame='truth')
        stack = recipe.stack()
        self.simulator = Simulator2D(self.world, pose2d(0, 0, 0, frame='truth', body='base_footprint'),
            footprint=Footprint(**recipe.footprint), model=stack.model, dynamics=stack.dynamics)
        self.history = deque(maxlen=1024)
        self.truth = []
        self.command = VelocityCommand()
        self.deadline = 0
        self.enabled = True

    async def apply(self, envelope):
        self.command, self.deadline = envelope.value, envelope.deadline_ns

    async def stop(self, value):
        self.command, self.deadline = value, 0

    async def open(self):
        self.last_tick = time.monotonic()
        self.next_wheel = self.next_scan = self.next_state = 0.
        self.task('physics-and-sensors', self.tick, hz=200)

    async def tick(self):
        now, wall = time.monotonic(), time.time_ns()
        dt = now-self.last_tick
        self.last_tick = now
        command = self.command if time.monotonic_ns() < self.deadline else VelocityCommand()
        native = self.simulator.model.command(command.linear_x, command.angular_z)
        state = self.simulator.step(native, dt)
        if self.simulator.collided:
            raise RuntimeError('independent simulation truth detected a collision')
        self.history.append(SimpleNamespace(stamp_ns=wall, data=state.pose))
        if not self.enabled:
            return  # Physics/watchdog continue during sensor-drop tests.
        zero = dict(x=0., y=0., z=0.)
        q = dict(zip(('x', 'y', 'z', 'w'), state.pose.quat.tolist()))
        cov3 = (np.eye(3)*1e-4).ravel().tolist()
        await self.imu.publish(dict(header={'frame_id': 'imu_frame'}, orientation=q,
            orientation_covariance=cov3, angular_velocity=dict(x=0., y=0., z=state.velocity.angular),
            angular_velocity_covariance=cov3,
            linear_acceleration=dict(x=state.acceleration, y=state.velocity.linear*state.velocity.angular, z=9.80665),
            linear_acceleration_covariance=cov3), stamp_ns=wall, clock='ros:system')
        if now >= self.next_wheel:
            self.next_wheel = now+.019
            pose = dict(position=dict(zip(('x', 'y', 'z'), state.pose.position.tolist())), orientation=q)
            await self.wheel.publish(dict(header={'frame_id': 'wheel_odom'}, child_frame_id='base_footprint',
                pose=dict(pose=pose, covariance=(np.eye(6)*1e-4).ravel().tolist()),
                twist=dict(twist=dict(linear=dict(x=state.velocity.linear, y=0., z=0.),
                                     angular=dict(x=0., y=0., z=state.velocity.angular)),
                           covariance=(np.eye(6)*1e-4).ravel().tolist())), stamp_ns=wall, clock='ros:system')
            self.truth.append([now, *state.pose.position[:2].tolist(), yaw(state.pose),
                               state.velocity.linear, state.velocity.angular])
        if now >= self.next_state:
            self.next_state = now+.05
            await self.state.publish(dict(normal=True, estop='0', soft_estop='0', bumper='0',
                motor_error_left='0', motor_error_right='0'), stamp_ns=wall, clock='ros:system')
        if now >= self.next_scan and len(self.history)>2 and self.history[0].stamp_ns <= wall-60_000_000:
            self.next_scan = now+1/15
            angles = np.linspace(-np.pi, np.pi, 720, endpoint=False)
            start = wall-60_000_000
            try:
                poses = interpolate(self.history, start+np.rint(np.linspace(0, 60_000_000, 720)).astype(np.int64))
            except LookupError:
                return  # Never synthesize motion through a startup/event-loop gap.
            direction = np.column_stack((np.cos(angles+poses[:, 2]), np.sin(angles+poses[:, 2])))
            edges = self.world.segments()
            edge = edges[:, 1]-edges[:, 0]
            offset = edges[None, :, 0]-poses[:, None, :2]
            cross = lambda a, b: a[..., 0]*b[..., 1]-a[..., 1]*b[..., 0]
            denominator = cross(direction[:, None], edge[None])
            with np.errstate(divide='ignore', invalid='ignore'):
                distances = cross(offset, edge[None])/denominator
                fraction = cross(offset, direction[:, None])/denominator
            valid = (abs(denominator)>1e-12) & (distances>=.1) & (fraction>=0) & (fraction<=1)
            ranges = np.where(valid, distances, np.inf).min(axis=1).astype(np.float32)
            await self.scan.publish(dict(header={'frame_id': 'laser_frame'},
                angle_min=float(angles[0]), angle_max=float(angles[-1]), angle_increment=2*np.pi/720,
                time_increment=.06/719, scan_time=1/15, range_min=.1, range_max=12.,
                ranges=ranges, intensities=np.zeros(720, dtype=np.float32)), stamp_ns=start, clock='ros:system')
