"""Navigation input snapshots, independent of the map or odometry provider."""
import time

import numpy as np
from graphmap.pose import Pose
from pyrobo import ChassisState, Twist2D, pose2d, PointCloud, Bounds2D, RobotObservation, Footprint
from rsim import Component
from types import SimpleNamespace
from rsim.core.signal import as_signal

from .geometry import Grid, interpolate, scan_points, yaw


def hardware_values(data):
    """Normalize raw ROS diagnostics or an already decoded chassis state."""
    if 'statuses' not in data:
        return data
    statuses = data['statuses']
    required = {'estop', 'soft_estop', 'bumper', 'motor_error_left', 'motor_error_right'}
    matches = [s for s in statuses if required <= set(s.get('values', {}))]
    if len(matches) != 1:
        return {'normal': False}
    return dict(matches[0]['values'], normal=all(s.get('level') == 0 for s in statuses))


def healthy(data, recipe, now):
    if not data.get('ready'):
        return data.get('reason', 'inputs_not_ready')
    for key, stamp in data['source_times'].items():
        age = now-stamp
        limit = recipe.map_timeout if key == 'map' else recipe.input_timeout
        if limit is not None and not -.02 <= age <= limit:
            return key + '_stale'
    return ''


def observation(data, dt, *, now=None, bootstrap=False):
    pose = pose2d(*data['pose'], frame=data['frame'], body='base_footprint')
    state = ChassisState(pose, Twist2D(*data['velocity']), timestamp=data['source_times']['odom'],
        acceleration=data['acceleration'][0], yaw_acceleration=data['acceleration'][1])
    points = data['occupied_points'] if bootstrap else data['points']
    cloud = PointCloud(points, data['frame'], timestamp=(data['source_times']['scan'] if data.get('static_map') else
        min(data['source_times']['map'], data['source_times']['scan'])))
    return RobotObservation(state, cloud, Bounds2D(*data['bounds']), dt, timestamp=now)


class NavigationObservations(Component):
    def __init__(self, *, pose, odometry, grid, map_pose, scan, hardware_state, recipe):
        self.sources = SimpleNamespace(**{key: as_signal(value) for key, value in
            dict(pose=pose, odometry=odometry, grid=grid, map_pose=map_pose, scan=scan).items()})
        self.hardware_state, self.recipe = as_signal(hardware_state), recipe
        super().__init__(inputs=(*vars(self.sources).values(), self.hardware_state))
        self.snapshots = self.signal('snapshots', clock='host:monotonic', history=8)
        self.status = self.signal('status', clock='host:monotonic', history=8)
        self.grid = self.correction = None
        self.map_fault = None
        self.last = None

    async def open(self):
        self.wall_offset = time.time_ns()-time.monotonic_ns()
        self.grid_sequence = self.map_revision = 0
        self.previous_velocity = None
        self.mount = Pose(**self.recipe.scan_mount)
        self.footprint = Footprint(**self.recipe.footprint)
        self.task('mapping-observations', self.sample, hz=1/self.recipe.execution_period)

    def stamp(self, frame):
        if frame.clock != 'ros:system':
            raise ValueError('online navigation expects ROS system timestamps')
        return (frame.stamp_ns-self.wall_offset)/1e9

    def update_map(self):
        if self.map_fault:
            raise ValueError(self.map_fault)
        frame = self.sources.grid.frames[-1]
        poses = self.sources.pose.frames
        global_frame = next((f for f in reversed(self.sources.map_pose.frames)
                             if poses[0].stamp_ns <= f.stamp_ns <= poses[-1].stamp_ns), None)
        if global_frame is None:
            raise LookupError('waiting_for_global_pose_odometry_pair')
        pose = global_frame.data
        if (pose.wrd_frame != self.recipe.map_frame or pose.ego_frame != self.recipe.body_frame
                or frame.data['frame_id'] != self.recipe.map_frame):
            raise ValueError('map/global pose frame differs from configured frames')
        local = interpolate(poses, [global_frame.stamp_ns])[0]
        angle = yaw(pose)-local[2]
        c, s = np.cos(angle), np.sin(angle)
        offset = pose.position[:2]-np.array([[c, -s], [s, c]]) @ local[:2]
        correction = Pose(position=[*offset, 0], yaw=angle, degrees=False,
            wrd_frame=pose.wrd_frame, ego_frame=self.recipe.odom_frame)
        grid = (self.grid if frame.sequence == self.grid_sequence and self.grid is not None else
                Grid.from_value(frame.data, max_cells=self.recipe.max_map_cells))
        if self.correction is not None:
            delta = correction * ~self.correction
            # A fixed home and geofence cannot be silently carried across a
            # discontinuous map correction. End this session, rather than
            # restarting motion on a later, apparently valid scan.
            if (np.linalg.norm(delta.position[:2]) > self.recipe.map_jump_distance or
                    abs(yaw(delta)) > self.recipe.map_jump_angle or self.grid.frame != grid.frame or
                    abs(self.grid.resolution-grid.resolution) > 1e-9):
                self.map_fault = 'map_frame_jump: start a new mission after checking localization'
                raise ValueError(self.map_fault)
        changed = (self.grid is None or self.grid.data.shape != grid.data.shape or
                   not np.array_equal(self.grid.data, grid.data) or
                   not np.allclose(self.grid.origin.matrix, grid.origin.matrix, atol=1e-6, rtol=0))
        if changed:
            self.map_revision += 1
            self.blocked, self.occupied = grid.boundary(), grid.boundary(unknown=False)
        self.grid, self.correction = grid, correction
        self.grid_sequence, self.grid_frame = frame.sequence, frame
        self.correction_frame = global_frame

    async def sample(self):
        now = time.monotonic()
        channels = (self.sources.pose, self.sources.odometry, self.sources.grid, self.sources.map_pose,
                    self.sources.scan, self.hardware_state)
        reason = ''
        try:
            if any(not source.frames for source in channels):
                raise LookupError('waiting_for_navigation_inputs')
            try:
                self.update_map()
            except LookupError:
                if self.grid is None:
                    raise
                # DDS callbacks may deliver a new grid before its paired pose.
                # Keep the preceding consistent map pair, with its ORIGINAL age.
            poses = self.sources.pose.frames
            odoms = [f for f in self.sources.odometry.frames if poses[0].stamp_ns <= f.stamp_ns <= poses[-1].stamp_ns]
            if not odoms:
                raise LookupError('waiting_for_odometry_pose_pair')
            odom, state = odoms[-1], self.hardware_state.frames[-1]
            # A completed scan needs odometry over every beam acquisition.
            scans = [f for f in self.sources.scan.frames if f.stamp_ns + round(
                (len(f.data['ranges'])-1)*f.data['time_increment']*1e9) <= poses[-1].stamp_ns]
            if not scans:
                raise LookupError('waiting_for_scan_motion_coverage')
            scan = scans[-1]
            values = hardware_values(state.data)
            flags = ('estop', 'soft_estop', 'bumper', 'motor_error_left', 'motor_error_right')
            if values.get('normal') is not True or any(str(values.get(k, 'missing')) != '0' for k in flags):
                raise LookupError('hardware_interlock_or_invalid_feedback')
            points = scan_points(scan, poses, self.mount, self.correction,
                                 min_fraction=self.recipe.min_scan_fraction)
            all_points = np.vstack((self.blocked, points))
            if len(all_points) > self.recipe.max_obstacle_points:
                raise ValueError('obstacle count exceeds configured budget; no implicit decimation')
            local = interpolate(poses, [odom.stamp_ns])[0]
            pose = self.correction * pose2d(*local, frame=self.correction.ego_frame, body='base_footprint')
            twist = odom.data['twist']['twist']
            velocity = np.array([twist['linear']['x'], twist['angular']['z']], dtype=float)
            acceleration = np.zeros(2)
            stamp = self.stamp(odom)
            if self.previous_velocity is not None and stamp > self.previous_velocity[0]:
                acceleration = (velocity-self.previous_velocity[1])/(stamp-self.previous_velocity[0])
            self.previous_velocity = stamp, velocity
            if (odom.data['header']['frame_id'], odom.data['child_frame_id']) != (self.recipe.odom_frame, self.recipe.body_frame):
                raise ValueError('odometry frame differs from configured frames')
            data = dict(ready=True, reason='', captured_at=now, frame=self.grid.frame, map_revision=self.map_revision,
                map_epoch=1, static_map=self.recipe.map_timeout is None,
                pose=[*pose.position[:2].tolist(), yaw(pose)], local_pose=local,
                velocity=velocity, acceleration=acceleration, points=all_points,
                body_known_free=self.grid.body_clear(pose, self.footprint),
                body_clear=self.grid.body_clear(pose, self.footprint, known=False),
                occupied_points=np.vstack((self.occupied, points)), bounds=self.grid.bounds(),
                cell_radius=self.grid.cell_radius,
                source_times=dict(odom=stamp, scan=self.stamp(scan), state=self.stamp(state),
                    pose=self.stamp(self.correction_frame), map=self.stamp(self.grid_frame)))
            reason = healthy(data, self.recipe, now)
            if reason:
                data.update(ready=False, reason=reason)
        except (LookupError, ValueError) as exc:
            data = dict(ready=False, reason=str(exc))
            reason = str(exc)
        self.last = data
        await self.snapshots.publish(data, stamp_ns=int(now*1e9), clock='host:monotonic')
        await self.status.publish(dict(ready=not reason, reason=reason, map_revision=self.map_revision),
                                  stamp_ns=int(now*1e9), clock='host:monotonic')
