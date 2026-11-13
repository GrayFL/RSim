from collections import deque
import copy
import time
from rsim.core import PrimaryComponent
from .context import RosContext
from .conversions import (
    pointcloud_array, image_array, imu_data, scan_data, odom_data,
    diagnostics_data,
)

class RosSensor(PrimaryComponent):

    def __init__(
            self, topic, kind, *, clock, driver=None, hz=200, history=16, ros=None,
            queue_size=2, batch_size=1, reliability='best_effort', durability='volatile'
        ):
        if not isinstance(queue_size, int) or isinstance(queue_size, bool) or queue_size < 1:
            raise ValueError('queue_size must be a positive integer')
        if not isinstance(batch_size, int) or isinstance(batch_size, bool) or batch_size < 1:
            raise ValueError('batch_size must be a positive integer')
        if reliability not in ('best_effort', 'reliable'):
            raise ValueError('reliability must be best_effort or reliable')
        if durability not in ('volatile', 'transient_local'):
            raise ValueError('durability must be volatile or transient_local')
        children = (ros if ros is not None else RosContext(), ) + ((driver, ) if driver else ())
        super().__init__(
            *children, key=f"ros:{kind}:{topic}", history=history, output_name=kind, clock=clock
            )
        setattr(self, kind, self.output)
        self.topic, self.kind, self.clock, self.hz = topic, kind, clock, hz
        self.pending = deque(maxlen=queue_size)
        self.batch_size = batch_size
        self.reliability = reliability
        self.durability = durability
        self.subscription = None
        self.dropped = 0

    def configuration(self):
        return (
            super().configuration(),
            self.topic,
            self.kind,
            self.clock,
            self.hz,
            self.pending.maxlen,
            self.batch_size,
            self.reliability,
            self.durability,
            tuple(c.configuration() for c in self.children)
            )

    async def open(self):
        from sensor_msgs.msg import Image as RosImage, PointCloud2, Imu, LaserScan, CameraInfo
        from nav_msgs.msg import Odometry, OccupancyGrid
        from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
        from diagnostic_msgs.msg import DiagnosticArray
        from rclpy.qos import qos_profile_sensor_data, ReliabilityPolicy, DurabilityPolicy
        self.pending.clear()

        def receive(msg):
            if len(self.pending) == self.pending.maxlen:
                self.dropped += 1
            self.pending.append((msg, time.time_ns()))

        qos = copy.copy(qos_profile_sensor_data)
        qos.depth = max(qos.depth, self.pending.maxlen)
        qos.reliability = (ReliabilityPolicy.RELIABLE if self.reliability == 'reliable'
                           else ReliabilityPolicy.BEST_EFFORT)
        qos.durability = (DurabilityPolicy.TRANSIENT_LOCAL if self.durability == 'transient_local'
                          else DurabilityPolicy.VOLATILE)
        self.subscription = self.children[0].node.create_subscription(
            {"points": PointCloud2, "image": RosImage, "imu": Imu,
             "scan": LaserScan, "odom": Odometry,
             "state": DiagnosticArray, "camera_info": CameraInfo, 'grid': OccupancyGrid,
             'pose': PoseStamped, 'pose_covariance': PoseWithCovarianceStamped}[self.kind],
            self.topic,
            receive,
            qos
            )
        self.task("convert", self.convert, hz=self.hz)

    async def convert(self):
        from rosidl_runtime_py.convert import message_to_ordereddict
        for _ in range(min(len(self.pending), self.batch_size)):
            msg, received_ns = self.pending.popleft()
            data = {"points": pointcloud_array, "image": image_array,
                    "imu": imu_data, "scan": scan_data, "odom": odom_data,
                    "state": diagnostics_data, "camera_info": message_to_ordereddict,
                    'grid': grid_data, 'pose': pose_data, 'pose_covariance': pose_data}[self.kind](msg)
            await self.publish(
                data,
                stamp_ns=msg.header.stamp.sec * 10**9
                + msg.header.stamp.nanosec,
                clock=self.clock,
                received_ns=received_ns
                )

    async def close(self):
        if self.subscription is not None:
            self.children[0].node.destroy_subscription(self.subscription)
            self.subscription = None
        self.pending.clear()


def grid_data(msg):
    import numpy as np
    from rosidl_runtime_py.convert import message_to_ordereddict
    data = np.asarray(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width).copy()
    data.flags.writeable = False
    return dict(data=data, resolution=msg.info.resolution,
                origin=message_to_ordereddict(msg.info.origin), frame_id=msg.header.frame_id)


def pose_data(msg):
    from graphmap.pose import Pose
    pose = msg.pose.pose if hasattr(msg.pose, 'covariance') else msg.pose
    p, q = pose.position, pose.orientation
    return Pose(position=[p.x, p.y, p.z], rotation=[q.x, q.y, q.z, q.w],
                wrd_frame=msg.header.frame_id, ego_frame='base_footprint')
