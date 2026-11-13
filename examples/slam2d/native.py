"""The example's native ROS boundary; all application ports remain Signals."""
from collections import deque
from pathlib import Path
import time

import numpy as np
from graphmap.pose import Pose

from rsim.core import Component
from rsim.core.signal import as_signal
from rsim.adapters.ros2.chassis import fill_ros2
from rsim.adapters.ros2.mapping_input import pose_transform
from rsim.adapters.ros2.scan_odometry import scan_interval


def body_pose(value, world, body='base_footprint'):
    p, q = value['position'], value['orientation']
    xyz, xyzw = [p[k] for k in 'xyz'], [q[k] for k in 'xyzw']
    if not np.isfinite(xyz + xyzw).all() or abs(np.linalg.norm(xyzw) - 1) > .01:
        raise ValueError('invalid odometry pose')
    return Pose(position=xyz, rotation=xyzw, wrd_frame=world, ego_frame=body)


class NativeBoundary(Component):
    """Publish only at the native boundary; wait for whole-scan motion coverage.

    The example has its own TF topics. It never owns the robot's global TF tree
    or a velocity command. Backend corrections never feed back into local EKF.
    """
    def __init__(self, scan, odometry, *, ros, recipe, backend=None, saved_node_max=0, direct=None):
        self.scan_source, self.odom_source = as_signal(scan), as_signal(odometry)
        self.ros, self.recipe = ros, recipe
        self.backend = backend
        self.saved_node_max = saved_node_max
        self.direct = dict(direct or {})
        self.paused = self.maintenance = False
        self.backend_grace = 0.
        super().__init__(ros, *((backend,) if backend else ()),
                         inputs=(self.scan_source, self.odom_source))
        self.pose = self.signal('pose', history=512, clock='ros:system')
        self.grid = self.signal('grid', history=1, clock='ros:system')
        self.map_pose = self.signal('map_pose', history=32, clock='ros:system')
        self.map_to_odom = self.signal('map_to_odom', history=32, clock='ros:system')
        self.status = self.signal('status', history=32, clock='ros:system')
        self.last_grid = self.last_status = None
        self.publishers, self.subscriptions = [], []
        self.resume_client = None

    async def open(self):
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from nav_msgs.msg import OccupancyGrid, Odometry
        from sensor_msgs.msg import LaserScan
        from tf2_msgs.msg import TFMessage
        from rtabmap_msgs.msg import Info, MapGraph
        from rclpy.qos import QoSProfile, DurabilityPolicy
        node, prefix = self.ros.node, self.recipe.prefix
        self.odom_pub = None if 'odom' in self.direct else node.create_publisher(Odometry, prefix + '/odom', 128)
        self.scan_pub = None if 'scan' in self.direct else node.create_publisher(LaserScan, prefix + '/scan', 32)
        self.tf_pub = (node.create_publisher(TFMessage, self.recipe.tf['topic'], 128)
                       if self.recipe.tf['publish_odometry'] else None)
        self.static_pub = (node.create_publisher(TFMessage, self.recipe.tf['static_topic'],
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            if self.recipe.tf['publish_mount'] else None)
        self.publishers = [p for p in (self.odom_pub, self.scan_pub, self.tf_pub, self.static_pub) if p is not None]
        if self.static_pub is not None:
            self.static_pub.publish(TFMessage(transforms=[pose_transform(Pose(**self.recipe.scan_mount))]))
        self.previous = {'scan': 0, 'odom': 0}
        self.stamps = {'scan': -1, 'odom': -1}
        self.seen_stamps = dict(self.stamps)
        self.pending = deque(maxlen=32)
        self.odom_times = deque(maxlen=512)
        self.backend_start_stamp = None
        self.incoming = {}
        self.counts = dict(odom=0, scan=0, dropped=0, uncovered=0, startup_skipped=0,
                           invalid_odom=0, stale_odom=0, backend=0, matches=0)
        self.mapping_enabled = self.recipe.mode == 'mapping' and not self.recipe.resume
        self.resume_motion = False
        self.resume_connected = False
        self.resume_enabled_stamp = None
        self.resume_future = None
        self.info = None
        self.last_backend = self.last_match = None
        self.started = time.monotonic()
        if self.backend:
            if self.recipe.resume:
                from std_srvs.srv import Empty
                self.resume_client = node.create_client(Empty, prefix + '/rtabmap/set_mode_mapping')
            def receive(key):
                return lambda msg: self.incoming.__setitem__(key, (msg, time.time_ns()))
            def receive_tf(msg):
                if any((t.header.frame_id, t.child_frame_id) == (self.recipe.map_frame, self.recipe.odom_frame)
                       for t in msg.transforms):
                    self.incoming['tf'] = (msg, time.time_ns())
            self.subscriptions = [
                node.create_subscription(OccupancyGrid, prefix + '/map', receive('grid'),
                    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
                node.create_subscription(PoseWithCovarianceStamped, prefix + '/localization_pose', receive('pose'), 8),
                node.create_subscription(Info, prefix + '/info', receive('info'), 8),
                node.create_subscription(TFMessage, self.recipe.tf['topic'], receive_tf, 128),
            ]
            if self.recipe.resume:
                self.subscriptions.append(node.create_subscription(MapGraph, prefix + '/mapGraph', receive('graph'), 8))
        self.task('native-inputs', self.feed, hz=200)
        self.task('native-outputs', self.receive, hz=100)
        self.task('health', self.report, hz=5)

    async def feed(self):
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import LaserScan
        from tf2_msgs.msg import TFMessage
        for name, source in (('odom', self.odom_source), ('scan', self.scan_source)):
            if source.frames:
                await source.get(timeout=.01)
            for frame in source.frames:
                if frame.sequence <= self.previous[name]:
                    continue
                self.previous[name] = frame.sequence
                if frame.clock != 'ros:system' or frame.stamp_ns <= self.seen_stamps[name]:
                    raise ValueError('native input clock changed or timestamps stopped increasing')
                self.seen_stamps[name] = frame.stamp_ns
                if name == 'odom':
                    data = frame.data
                    if (data['header']['frame_id'], data['child_frame_id']) != (self.recipe.odom_frame, 'base_footprint'):
                        raise ValueError('odometry frame differs from example frame contract')
                    if abs(time.time_ns() - frame.stamp_ns) > self.recipe.input_timeout * 1e9:
                        self.counts['stale_odom'] += 1
                        continue  # Startup backlog is not a ready/current pose.
                    cov = np.asarray(data['pose']['covariance']).reshape(6, 6)
                    if (not np.isfinite(cov).all() or
                            max(cov[0, 0], cov[1, 1], cov[5, 5]) >= 1e3):
                        self.counts['invalid_odom'] += 1
                        continue  # Native ICP's initialization/lost-registration sentinel.
                    pose = body_pose(data['pose']['pose'], self.recipe.odom_frame)
                    if (self.backend and self.backend_start_stamp is None
                            and (self.odom_pub is None or self.odom_pub.get_subscription_count() > 0)
                            and (self.scan_pub is None or self.scan_pub.get_subscription_count() > 0)
                            and (self.tf_pub is None or self.tf_pub.get_subscription_count() >= 2)):
                        # Own TF observer + native listener. Earlier TF messages
                        # may have preceded discovery and cannot cover scans.
                        self.backend_start_stamp = frame.stamp_ns
                    if self.tf_pub is not None:
                        from builtin_interfaces.msg import Time
                        sec, nanosec = divmod(frame.stamp_ns, 10**9)
                        self.tf_pub.publish(TFMessage(transforms=[pose_transform(pose, Time(sec=sec, nanosec=nanosec))]))
                    if self.odom_pub is not None:
                        message = fill_ros2(Odometry(), data)
                        message.header.stamp.sec, message.header.stamp.nanosec = divmod(frame.stamp_ns, 10**9)
                        self.odom_pub.publish(message)
                    self.odom_times.append(frame.stamp_ns)
                    self.stamps[name] = frame.stamp_ns
                    self.counts['odom'] += 1
                    await self.pose.publish(pose, stamp_ns=frame.stamp_ns, clock=frame.clock,
                                            received_ns=frame.received_ns)
                else:
                    if frame.data['header']['frame_id'] != self.recipe.scan_mount['ego_frame']:
                        raise ValueError('scan frame differs from configured mount')
                    self.stamps[name] = frame.stamp_ns
                    if self.scan_pub is None:
                        self.counts['scan'] += 1
                        continue
                    message = fill_ros2(LaserScan(), frame.data)
                    message.header.stamp.sec, message.header.stamp.nanosec = divmod(frame.stamp_ns, 10**9)
                    start, end = scan_interval(message)
                    if message.header.frame_id != self.recipe.scan_mount['ego_frame']:
                        raise ValueError('scan frame differs from configured mount')
                    self.stamps[name] = frame.stamp_ns
                    if len(self.pending) == self.pending.maxlen:
                        self.counts['dropped'] += 1
                    self.pending.append((start, end, message))
        self.flush()

    def flush(self):
        while self.pending and self.odom_times:
            start, end, message = self.pending[0]
            if self.backend and (self.backend_start_stamp is None or start < self.backend_start_stamp):
                self.pending.popleft()
                self.counts['startup_skipped'] += 1
                continue
            if end > self.odom_times[-1]:
                break
            self.pending.popleft()
            times = np.asarray(self.odom_times, dtype=np.int64)
            lo, hi = np.searchsorted(times, start, side='right') - 1, np.searchsorted(times, end)
            if lo < 0 or np.any(np.diff(times[lo:hi+1]) > 150_000_000):
                self.counts['uncovered'] += 1
                continue
            if time.time_ns() - start > max(.5, self.recipe.input_timeout) * 1e9:
                self.counts['dropped'] += 1
                continue
            self.scan_pub.publish(message)
            self.counts['scan'] += 1

    async def receive(self):
        from rosidl_runtime_py.convert import message_to_ordereddict
        pending, self.incoming = self.incoming, {}
        for key, (msg, received) in pending.items():
            if key == 'tf':
                for transform in msg.transforms:
                    if (transform.header.frame_id, transform.child_frame_id) == (self.recipe.map_frame, self.recipe.odom_frame):
                        t = transform.transform
                        pose = Pose(position=[t.translation.x, t.translation.y, t.translation.z],
                            rotation=[t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w],
                            wrd_frame=self.recipe.map_frame, ego_frame=self.recipe.odom_frame)
                        stamp = transform.header.stamp.sec * 10**9 + transform.header.stamp.nanosec
                        await self.map_to_odom.publish(pose, stamp_ns=stamp, clock='ros:system', received_ns=received)
                continue
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            if msg.header.frame_id != self.recipe.map_frame:
                raise ValueError('RTAB output map frame changed')
            if key == 'graph':
                if self.mapping_enabled and stamp > self.resume_enabled_stamp:
                    nodes = set(msg.poses_id)
                    self.resume_connected = any(
                        link.from_id in nodes and link.to_id in nodes and
                        0 < min(link.from_id, link.to_id) <= self.saved_node_max < max(link.from_id, link.to_id)
                        for link in msg.links)
            elif key == 'grid':
                data = np.asarray(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width).copy()
                data.flags.writeable = False
                self.last_grid = dict(data=data, resolution=msg.info.resolution,
                    origin=message_to_ordereddict(msg.info.origin), frame_id=msg.header.frame_id)
                await self.grid.publish(self.last_grid, stamp_ns=stamp, clock='ros:system', received_ns=received)
            elif key == 'pose':
                pose = body_pose(message_to_ordereddict(msg.pose.pose), self.recipe.map_frame)
                await self.map_pose.publish(pose, stamp_ns=stamp, clock='ros:system', received_ns=received,
                    metadata={'covariance': list(msg.pose.covariance)})
            elif key == 'info':
                self.last_backend = time.monotonic()
                matched = bool(msg.loop_closure_id or msg.proximity_detection_id or msg.landmark_id)
                if matched:
                    self.last_match = self.last_backend
                    self.counts['matches'] += 1
                if self.recipe.resume and not self.mapping_enabled:
                    # RTAB checks for an identity odometry pose when entering
                    # mapping. Wait for a matched, non-zero pose actually
                    # processed by RTAB, otherwise it discards the old local
                    # graph as an odometry reset. Never fabricate an offset.
                    self.resume_motion = False
                    for node_id, value in zip(msg.odom_cache.poses_id, msg.odom_cache.poses):
                        if node_id == msg.ref_id:
                            p, q = value.position, value.orientation
                            self.resume_motion = (matched and
                                max(abs(p.x), abs(p.y), abs(q.z)) > .001)
                self.counts['backend'] += 1
                self.info = dict(ref_id=msg.ref_id, loop_closure_id=msg.loop_closure_id,
                    proximity_detection_id=msg.proximity_detection_id, matched=matched,
                    working_memory=len(msg.wm_state), stats=dict(zip(msg.stats_keys, msg.stats_values)))

    async def report(self):
        now, stamp = time.monotonic(), time.time_ns()
        ages = {key: None if value < 0 else (stamp - value) * 1e-9 for key, value in self.stamps.items()}
        ready = bool(self.counts['odom'] and self.counts['scan'])
        if now - self.started > self.recipe.startup_timeout and not ready:
            raise RuntimeError(f'2D inputs did not become ready: {ages}')
        if ready and any(abs(value) > self.recipe.input_timeout for value in ages.values()):
            raise RuntimeError(f'2D input stopped or became stale: {ages}')
        if (self.backend and not self.paused and not self.maintenance and now > self.backend_grace
                and now - self.started > self.recipe.startup_timeout):
            if self.last_backend is None or now - self.last_backend > self.recipe.backend_timeout:
                raise RuntimeError('RTAB-Map backend stopped processing scans')
        if (self.resume_client and not self.resume_connected and not self.mapping_enabled
                and not self.paused and not self.maintenance):
            if self.last_match is not None and now - self.started > self.recipe.startup_timeout and not self.resume_client.service_is_ready():
                raise RuntimeError('RTAB-Map resume service is unavailable')
            if self.resume_future is None and self.resume_motion and self.resume_client.service_is_ready():
                from std_srvs.srv import Empty
                self.resume_future = self.resume_client.call_async(Empty.Request())
                self.resume_requested = now
            if self.resume_future is not None:
                if self.resume_future.done():
                    self.resume_future.result()  # Propagate service failure.
                    self.mapping_enabled = True
                    self.resume_enabled_stamp = stamp
                    self.resume_enabled_at = now
                elif now - self.resume_requested > self.recipe.backend_timeout:
                    raise RuntimeError('RTAB-Map did not acknowledge resume after localization')
        if (self.recipe.resume and self.mapping_enabled and not self.resume_connected
                and now - self.resume_enabled_at > self.recipe.backend_timeout):
            raise RuntimeError('resumed trajectory did not connect to the saved map')
        self.last_status = dict(mode=self.recipe.mode, estimator=self.recipe.estimator, ready=ready,
            paused=self.paused, maintenance=self.maintenance, native_inputs=dict(self.direct),
            mapping_enabled=self.mapping_enabled,
            resume_waiting_for_motion=(self.recipe.resume and self.last_match is not None
                                       and not self.mapping_enabled and not self.resume_motion),
            resume_connected=self.resume_connected,
            counts=dict(self.counts), input_age_s=ages, pending=len(self.pending), backend=self.info,
            backend_age_s=None if self.last_backend is None else now - self.last_backend,
            match_age_s=None if self.last_match is None else now - self.last_match)
        await self.status.publish(self.last_status, stamp_ns=stamp, clock='ros:system')

    async def close(self):
        for subscription in self.subscriptions:
            self.ros.node.destroy_subscription(subscription)
        for publisher in self.publishers:
            self.ros.node.destroy_publisher(publisher)
        if self.resume_client is not None:
            self.ros.node.destroy_client(self.resume_client)
            self.resume_client = None
        self.subscriptions, self.publishers = [], []


def save_grid(directory, grid):
    """Export a Nav2-compatible trinary map; keep the complete grid separately."""
    import yaml
    directory = Path(directory)
    data = grid['data']
    pixels = np.full(data.shape, 205, dtype=np.uint8)
    pixels[(data >= 0) & (data <= 19)] = 254
    pixels[data >= 65] = 0
    height, width = pixels.shape
    with (directory / 'map.pgm').open('wb') as file:
        file.write(f'P5\n{width} {height}\n255\n'.encode())
        file.write(np.flipud(pixels).tobytes())
    pose = body_pose(grid['origin'], grid['frame_id'], 'grid_origin')
    qx, qy, qz, qw = pose.quat
    yaw = float(np.arctan2(2 * (qw*qz + qx*qy), 1 - 2 * (qy*qy + qz*qz)))
    np.savez_compressed(directory / 'grid.npz', data=data, resolution=grid['resolution'],
                       origin=pose.matrix, frame_id=grid['frame_id'])
    metadata = dict(image='map.pgm', mode='trinary', resolution=grid['resolution'],
        origin=[float(pose.position[0]), float(pose.position[1]), yaw],
        negate=0, occupied_thresh=.65, free_thresh=.196)
    (directory / 'map.yaml').write_text(yaml.safe_dump(metadata, sort_keys=False))
