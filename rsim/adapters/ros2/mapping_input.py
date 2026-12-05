"""Timed mapping inputs; preserve point acquisition offsets across clock domains."""
import asyncio
from collections import deque
import time

import numpy as np

from rsim.core import Component, Image, PointCloud
from rsim.core.signal import as_signal
from .chassis import fill_ros2


class ClockAlignment:
    """Explicit fixed offset, or a frozen minimum reception-delay estimate.

    Reception alignment includes unknown transport latency; it is not clock
    synchronization. A source reset requires a fresh mapping session.
    """
    def __init__(self, *, offset_s=None, samples=20):
        if offset_s is not None and not np.isfinite(offset_s):
            raise ValueError("clock offset must be finite")
        if samples < 2:
            raise ValueError("clock estimation needs at least two samples")
        self.offset = offset_s
        self.estimated = offset_s is None
        self.samples = samples
        self.delays = []
        self.previous = None

    def observe(self, source_end, received):
        if not np.isfinite(source_end) or not np.isfinite(received):
            raise ValueError("nonfinite timestamp")
        if self.previous is not None and source_end <= self.previous:
            raise ValueError("mapping source clock moved backwards or repeated")
        self.previous = source_end
        if self.offset is None:
            self.delays.append(received - source_end)
            if len(self.delays) < self.samples:
                return None
            self.offset = min(self.delays)
        return source_end + self.offset

    def report(self):
        return dict(offset_s=self.offset, estimated=self.estimated,
                    calibration_samples=len(self.delays))


TIMED_DTYPE = np.dtype([(name, '<f4') for name in ('x', 'y', 'z', 'intensity', 'time')])


def timed_points(points, *, min_range=.3, max_range=50., stride=1):
    """Absolute seconds -> sorted PointCloud2 relative-seconds schema."""
    points = points.reshape(-1)
    required = {'x', 'y', 'z', 'intensity', 'timestamp'}
    if not required <= set(points.dtype.names or ()):
        raise ValueError("mapping requires xyz, intensity and per-point timestamp")
    if stride < 1 or not 0 <= min_range < max_range:
        raise ValueError("invalid mapping cloud filter")
    ts = points['timestamp']
    if not len(points) or not np.isfinite(ts).all():
        raise ValueError("empty cloud or invalid per-point timing")
    start, end = float(ts.min()), float(ts.max())
    if not 0 < end - start < .5:
        raise ValueError("expected a timed scan shorter than half a second")
    valid = np.ones(len(points), dtype=bool)
    distance = np.zeros(len(points))
    for axis in 'xyz':
        valid &= np.isfinite(points[axis])
        distance += points[axis].astype('f8') ** 2
    valid &= (distance > min_range ** 2) & (distance < max_range ** 2)
    # Sort indices, not full vendor records (which contain unused fields).
    # Gather only the fields needed by Super-LIO after filtering/subsampling.
    selected = np.flatnonzero(valid)[::stride]
    selected = selected[np.argsort(ts[selected], kind='stable')]
    result = np.empty(len(selected), dtype=TIMED_DTYPE)
    for field in ('x', 'y', 'z', 'intensity'):
        result[field] = points[field][selected]
    result['time'] = ts[selected] - start
    return result, start, end


def ros_stamp(seconds):
    from builtin_interfaces.msg import Time
    nanoseconds = round(seconds * 1e9)
    return Time(sec=nanoseconds // 10**9, nanosec=nanoseconds % 10**9)


def pose_transform(pose, stamp=None):
    from geometry_msgs.msg import TransformStamped
    msg = TransformStamped()
    msg.header.frame_id, msg.child_frame_id = pose.wrd_frame, pose.ego_frame
    if stamp is not None:
        msg.header.stamp = stamp
    for axis, value in zip('xyz', pose.position):
        setattr(msg.transform.translation, axis, float(value))
    for axis, value in zip('xyzw', pose.quat):
        setattr(msg.transform.rotation, axis, float(value))
    return msg


def rgb_message_fields(image):
    """Convert a shared RGB payload without changing acquisition time or pixels."""
    if not isinstance(image, Image) or image.encoding not in ('rgb8', 'bgr8'):
        raise ValueError('mapping camera source requires an RGB/BGR Image')
    pixels = np.ascontiguousarray(image.pixels)
    if pixels.dtype != np.uint8 or pixels.ndim != 3 or pixels.shape[2] != 3 or min(pixels.shape[:2]) < 1:
        raise ValueError('mapping camera source requires uint8 HxWx3 pixels')
    return dict(header={'frame_id': image.frame_id}, height=pixels.shape[0], width=pixels.shape[1],
                encoding=image.encoding, is_bigendian=0, step=pixels.shape[1] * 3, data=pixels.tobytes())


class MappingInputs(Component):
    """Signal consumers at the Super-LIO boundary, plus fixed sensor TF.

    Source ownership and fan-out belong to the driver graph. No subscriptions,
    hardware launchers, or intermediate wheel/scan/camera topics live here.
    """
    def __init__(self, ros, *, prefix, sources, mounts, lidar_frame, imu_frame,
                 timing, cloud_filter, imu_topic=None, native_lidar=False):
        self.sources = {name: as_signal(value) for name, value in sources.items()}
        required = {'imu', 'wheel', 'scan', 'lidar', 'camera', 'camera_info'}
        if set(self.sources) != required:
            raise ValueError(f'mapping requires Signals: {sorted(required)}')
        for name in ('imu', 'wheel', 'scan'):
            if self.sources[name].clock != 'ros:system':
                raise ValueError('chassis sources require ROS system time')
        clock = self.sources['camera'].clock
        if clock != self.sources['camera_info'].clock:
            raise ValueError('camera and camera_info must use one source clock')
        if clock != 'ros:system' and 'camera' not in timing:
            raise ValueError('device camera clock requires explicit camera timing')
        super().__init__(ros, inputs=tuple(self.sources.values()))
        self.ros, self.prefix, self.mounts = ros, prefix, mounts
        self.lidar_frame, self.imu_frame = lidar_frame, imu_frame
        self.native_lidar = native_lidar
        self.relay_imu = imu_topic is None
        self.imu_topic = imu_topic or prefix + '/imu'
        self.cloud_filter = cloud_filter
        self.camera_offset_ns = round(timing.get('camera', {}).get('offset_s', 0.) * 1e9)
        self.lidar_clock = ClockAlignment(**timing['lidar'])
        self.pending = deque(maxlen=4)
        self.last = dict.fromkeys(self.sources, 0)
        self.counts = dict.fromkeys(self.sources, 0)
        self.received, self.max_gap, self.source_stamps, self.max_source_gap = {}, {}, {}, {}
        self.dropped = 0
        self.publishers = {}

    async def open(self):
        from sensor_msgs.msg import Imu, PointCloud2
        from rclpy.qos import qos_profile_sensor_data, QoSProfile
        from tf2_ros import StaticTransformBroadcaster
        node = self.ros.node
        if not self.native_lidar:
            self.publishers['lidar'] = node.create_publisher(PointCloud2, self.prefix + '/lidar', QoSProfile(depth=4))
        if self.relay_imu:
            self.imu_type = Imu
            self.publishers['imu'] = node.create_publisher(Imu, self.imu_topic, qos_profile_sensor_data)
        self.static_tf = StaticTransformBroadcaster(node)
        self.static_tf.sendTransform([pose_transform(pose) for pose in self.mounts])
        self.started = time.monotonic()
        self.task('native-inputs', self.update, hz=500)
        if not self.native_lidar:
            self.task('lidar-time', self.lidar, hz=100)
        self.task('input-health', self.health, hz=2)

    async def update(self):
        for name, source in self.sources.items():
            # get() checks producer failure even when history is retained. The
            # zero timeout only skips sources that have not published yet.
            try:
                newest = await source.get(timeout=0)
            except TimeoutError:
                continue
            if newest.sequence <= self.last[name]:
                continue
            for frame in source.frames:
                if frame.sequence <= self.last[name]:
                    continue
                if frame.clock != source.clock:
                    raise ValueError('mapping source clock changed')
                previous = self.source_stamps.get(name)
                if previous is not None:
                    gap = (frame.stamp_ns - previous) * 1e-9
                    if name == 'imu' and gap <= 0:
                        raise ValueError('mapping IMU source clock moved backwards or repeated')
                    self.max_source_gap[name] = max(self.max_source_gap.get(name, 0.), gap)
                self.source_stamps[name] = frame.stamp_ns
                self.last[name] = frame.sequence
                self.counts[name] += 1
                self.record_received(name)
                if name == 'lidar':
                    if not isinstance(frame.data, PointCloud) or frame.data.frame_id != self.lidar_frame:
                        raise ValueError('mapping lidar source requires PointCloud in its configured mount frame')
                    if self.native_lidar:
                        self.lidar_clock.observe(frame.stamp_ns * 1e-9, frame.received_ns * 1e-9)
                        continue
                    if len(self.pending) == self.pending.maxlen:
                        self.dropped += 1
                    self.pending.append(frame)
                elif name == 'imu':
                    if frame.data['header']['frame_id'] != self.imu_frame:
                        raise ValueError('IMU frame differs from configured mount')
                    if self.relay_imu:
                        msg = fill_ros2(self.imu_type(), frame.data)
                        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(frame.stamp_ns, 10**9)
                        self.publishers['imu'].publish(msg)

    async def lidar(self):
        if not self.pending:
            return
        from sensor_msgs.msg import PointCloud2, PointField
        frame = self.pending.popleft()
        data, start, end = await asyncio.to_thread(timed_points, frame.data.points, **self.cloud_filter)
        mapped_end = self.lidar_clock.observe(end, frame.received_ns * 1e-9)
        if mapped_end is None or len(data) < 20:
            return
        cloud = PointCloud2()
        cloud.header.frame_id = self.lidar_frame
        cloud.header.stamp = ros_stamp(start + self.lidar_clock.offset)
        cloud.height, cloud.width = 1, len(data)
        cloud.is_dense = True
        cloud.point_step, cloud.row_step = data.dtype.itemsize, data.nbytes
        cloud.fields = [PointField(name=name, offset=data.dtype.fields[name][1],
                                   datatype=PointField.FLOAT32, count=1) for name in data.dtype.names]
        cloud.data = data.tobytes()
        self.publishers['lidar'].publish(cloud)

    async def health(self):
        if time.monotonic() - self.started < 30:
            return
        for name in ('lidar', 'imu'):
            if time.monotonic() - self.received.get(name, self.started) > 3:
                raise RuntimeError(f'mapping input stopped: {name}')

    def record_received(self, name):
        now = time.monotonic()
        if name in self.received:
            self.max_gap[name] = max(self.max_gap.get(name, 0.), now - self.received[name])
        self.received[name] = now

    def diagnostics(self):
        return dict(counts=dict(self.counts), lidar_clock=self.lidar_clock.report(),
                    dropped_lidar=self.dropped, native_imu_topic=self.imu_topic,
                    input_age_s={key: time.monotonic() - value for key, value in self.received.items()},
                    max_input_gap_s=dict(self.max_gap), max_source_gap_s=dict(self.max_source_gap),
                    source_queue_drops={key: source.producer.dropped for key, source in self.sources.items()
                                        if hasattr(source.producer, 'dropped')})

    async def close(self):
        for publisher in self.publishers.values():
            self.ros.node.destroy_publisher(publisher)
        if hasattr(self, 'static_tf'):
            self.ros.node.destroy_publisher(self.static_tf.pub_tf)
