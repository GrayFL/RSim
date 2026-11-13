"""Driver-side odometry and TF conversion; no TF assumptions in the device."""
import time

from graphmap.pose import Pose
from rsim.core import Component
from rsim.core.signal import as_signal


def local_pose(data, recipe):
    if (data['header']['frame_id'], data['child_frame_id']) != (recipe.odom_frame, recipe.body_frame):
        raise ValueError('odometry frames differ from navigation configuration')
    p, q = data['pose']['pose']['position'], data['pose']['pose']['orientation']
    return Pose(position=[p[k] for k in 'xyz'], rotation=[q[k] for k in 'xyzw'],
                wrd_frame=recipe.odom_frame, ego_frame=recipe.body_frame)


class FrameInputs(Component):
    def __init__(self, odometry, *, recipe, ros=None, global_pose=None):
        self.odom, self.recipe, self.ros = as_signal(odometry), recipe, ros
        self.external = None if global_pose is None else as_signal(global_pose)
        super().__init__(*((ros,) if ros is not None and global_pose is None else ()), inputs=(self.odom,))
        self.pose = self.signal('pose', history=512, clock='ros:system')
        if self.external is not None:
            self.expose('global_pose', self.external)
        else:
            self.global_pose = self.signal('global_pose', history=512, clock='ros:system')
        self.subscriptions = []

    async def open(self):
        self.previous = self.transformed = 0
        if self.external is None:
            from tf2_ros import Buffer
            from tf2_msgs.msg import TFMessage
            from rclpy.qos import QoSProfile, DurabilityPolicy
            self.buffer = Buffer()
            def receive(msg, static=False):
                for transform in msg.transforms:
                    if static:
                        self.buffer.set_transform_static(transform, 'configured-source')
                    else:
                        self.buffer.set_transform(transform, 'configured-source')
            self.subscriptions = [
                self.ros.node.create_subscription(TFMessage, self.recipe.tf['topic'], receive, 128),
                self.ros.node.create_subscription(TFMessage, self.recipe.tf['static_topic'],
                    lambda msg: receive(msg, True), QoSProfile(depth=32, durability=DurabilityPolicy.TRANSIENT_LOCAL))]
        self.task('frame-inputs', self.sample, hz=200)

    async def sample(self):
        # Preserve acquisition and reception times; a TF retry cannot refresh odom.
        for frame in self.odom.frames:
            if frame.sequence <= self.previous:
                continue
            if frame.clock != 'ros:system':
                raise ValueError('navigation odometry requires ros:system timestamps')
            pose = local_pose(frame.data, self.recipe)
            await self.pose.publish(pose, stamp_ns=frame.stamp_ns, clock=frame.clock, received_ns=frame.received_ns)
            self.previous = frame.sequence
        if self.external is not None or not self.odom.frames:
            return
        frame = self.odom.frames[-1]
        if frame.sequence <= self.transformed:
            return
        from rclpy.time import Time
        from tf2_ros import TransformException
        try:
            transform = self.buffer.lookup_transform(self.recipe.map_frame, self.recipe.odom_frame,
                                                    Time(nanoseconds=frame.stamp_ns))
        except TransformException:
            return  # Explicitly remain unready; never fabricate identity TF.
        t = transform.transform
        correction = Pose(position=[t.translation.x, t.translation.y, t.translation.z],
            rotation=[t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w],
            wrd_frame=self.recipe.map_frame, ego_frame=self.recipe.odom_frame)
        await self.global_pose.publish(correction*local_pose(frame.data, self.recipe),
            stamp_ns=frame.stamp_ns, clock=frame.clock, received_ns=frame.received_ns)
        self.transformed = frame.sequence

    async def close(self):
        for subscription in self.subscriptions:
            self.ros.node.destroy_subscription(subscription)
        self.subscriptions.clear()
