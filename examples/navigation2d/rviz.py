"""Optional ROS UI adapter; goals and JSON commands use the same DDS entrance."""
from collections import deque
import json
import math

from rsim.core import Component, CommandRejected


class RVizBridge(Component):
    def __init__(self, device, *, ros, recipe):
        super().__init__(device, ros, inputs=(device.path, device.trajectory, device.status))
        self.device, self.ros, self.recipe = device, ros, recipe
        self.pending = deque(maxlen=16)
        self.publishers, self.subscriptions = [], []

    async def open(self):
        from geometry_msgs.msg import PointStamped, PoseStamped
        from nav_msgs.msg import Path
        from std_msgs.msg import String
        node = self.ros.node
        defaults = dict(goal_topic='/goal_pose', command_topic='/rsim/navigation2d/command',
            path_topic='/rsim/navigation2d/path', trajectory_topic='/rsim/navigation2d/trajectory',
            status_topic='/rsim/navigation2d/status', goal_action='preview')
        self.settings = defaults | self.recipe.rviz
        self.subscriptions = [
            node.create_subscription(PoseStamped, self.settings['goal_topic'],
                                     lambda msg: self.pending.append(('goal', msg)), 1),
            node.create_subscription(String, self.settings['command_topic'],
                                     lambda msg: self.pending.append(('command', msg)), 8)]
        if 'point_topic' in self.settings:
            self.subscriptions.append(node.create_subscription(PointStamped, self.settings['point_topic'],
                lambda msg: self.pending.append(('point', msg)), 1))
        self.path_pub = node.create_publisher(Path, self.settings['path_topic'], 1)
        self.trajectory_pub = node.create_publisher(Path, self.settings['trajectory_topic'], 1)
        self.status_pub = node.create_publisher(String, self.settings['status_topic'], 1)
        self.publishers = [self.path_pub, self.trajectory_pub, self.status_pub]
        self.task('rviz-input', self.forward, hz=50)
        self.task('rviz-output', self.publish, hz=10)

    async def forward(self):
        if not self.pending:
            return
        kind, message = self.pending.popleft()
        try:
            if kind in ('goal', 'point'):
                p = message.point if kind == 'point' else message.pose.position
                if not all(math.isfinite(v) for v in (p.x, p.y, p.z)):
                    raise ValueError('non-finite RViz goal')
                yaw = None
                if kind == 'goal':
                    q = message.pose.orientation
                    if (not all(math.isfinite(v) for v in (q.x, q.y, q.z, q.w))
                            or abs(q.x)+abs(q.y) > .01 or abs(q.z*q.z+q.w*q.w-1) > .01):
                        raise ValueError('RViz goal must have a planar unit quaternion')
                    yaw = math.atan2(2*q.w*q.z, 1-2*q.z*q.z)
                await self.device.goal(p.x, p.y, yaw, frame_id=message.header.frame_id)
                result = await self.device.send({'op': self.settings['goal_action']})
            else:
                result = await self.device.send(json.loads(message.data))
            self.last_response = result
        except (CommandRejected, ValueError, TypeError) as exc:
            self.last_response = dict(error=str(exc))

    async def publish(self):
        from geometry_msgs.msg import PoseStamped
        from nav_msgs.msg import Path
        from std_msgs.msg import String
        stamp = self.ros.node.get_clock().now().to_msg()
        for source, publisher in ((self.device.path, self.path_pub), (self.device.trajectory, self.trajectory_pub)):
            if not source.frames:
                continue
            data = source.frames[-1].data
            message = Path()
            message.header.stamp, message.header.frame_id = stamp, data['frame_id']
            for x, y in data['points']:
                pose = PoseStamped()
                pose.header = message.header
                pose.pose.position.x, pose.pose.position.y = float(x), float(y)
                pose.pose.orientation.w = 1.
                message.poses.append(pose)
            publisher.publish(message)
        if self.device.status.frames:
            value = dict(self.device.status.frames[-1].data,
                         rviz_response=getattr(self, 'last_response', None))
            self.status_pub.publish(String(data=json.dumps(value, allow_nan=False)))

    async def close(self):
        for subscription in self.subscriptions:
            self.ros.node.destroy_subscription(subscription)
        for publisher in self.publishers:
            self.ros.node.destroy_publisher(publisher)
        self.subscriptions.clear()
        self.publishers.clear()
