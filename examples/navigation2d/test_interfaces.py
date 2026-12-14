"""Exercise the UI protocol against an independent administrative provider."""
import asyncio
from dataclasses import replace
import json
import os
from pathlib import Path
import time
from types import SimpleNamespace
import uuid

import pytest
from graphmap.pose import Pose
from rsim import Component, Runtime
from rsim.runtime.command_service import CommandService
from .commands import NavigationCommands
from .config import Recipe
from .control import Mission
from .device import NavigationDevice


def test_native_diagnostics_normalization_rejects_missing_or_faulted_state():
    from .observations import hardware_values
    values = dict(estop='0', soft_estop='0', bumper='0', motor_error_left='0', motor_error_right='0')
    assert hardware_values(dict(statuses=[dict(level=0, values=values)]))['normal']
    assert not hardware_values(dict(statuses=[dict(level=1, values=values)]))['normal']
    assert not hardware_values(dict(statuses=[]))['normal']
    assert not hardware_values(dict(statuses=[dict(level=0, values=values)]*2))['normal']


def test_navigation_graph_only_connects_prerequisites():
    from .session import Session
    recipe = Recipe.from_config(Path(__file__).with_name('hardware.example.yaml'))
    session = Session(recipe)
    visited = set()
    def visit(component):
        if component in visited:
            return
        visited.add(component)
        for source in component.dependencies:
            visit(source)
        for port in component.inputs:
            visit(port.producer)
    visit(session.tools)
    types = {type(c).__module__+'.'+type(c).__name__ for c in visited}
    assert not any(any(s in name for s in ('slam2d', 'NativeProcess', 'STM32', 'Odometry', 'SimulatedRobot'))
                   for name in types)
    assert any(name.endswith('.RosSensor') for name in types)
    assert any(name == 'rsim.devices.chassis.Chassis' for name in types)


class Work(Component):
    """Slow task stand-in: observes cancellation ordering, owns no actuator."""
    def __init__(self, recipe):
        super().__init__()
        self.recipe, self.running, self.home = recipe, True, [0., 0., 0.]
        self.status = self.signal('status')
        self.snapshots = self.signal('snapshots')
        self.global_pose = self.signal('global_pose', clock='ros:system')
        self.observations = self.navigation = self.execution = self.connection = self.frames = self
        self.mission = Mission()
        self.dependencies += (self.mission,)
        self.last = dict(ready=True, pose=self.home, source_times={'odom': 1.})
        self.grid, self.target, self.dropped = None, None, 0
        self.active = self.started = self.cleaned = 0
    async def open(self):
        await self.global_pose.publish(Pose(wrd_frame=self.recipe.map_frame, ego_frame='base_footprint'),
                                       stamp_ns=time.time_ns(), clock='ros:system')
    def data(self):
        return self.last
    def checked_goal(self, goal, *_):
        return goal
    async def plan_goal(self, goal):
        await asyncio.sleep(.05)
        self.target = dict(goal=goal, path=[[0., 0.], goal[:2]])
        return self.target
    async def navigate(self, goal, **_):
        self.started += 1
        self.active += 1
        assert self.active == 1, 'cancelled work must finish before replacement starts'
        try:
            await asyncio.sleep(30)
        finally:
            await asyncio.sleep(.03)
            self.active -= 1
            self.cleaned += 1


@pytest.mark.skipif(os.environ.get('RSIM_TEST_NAVIGATION2D_NATIVE') != '1', reason='explicit isolated ROS UI bridge')
def test_rviz_goals_preview_pause_resume_end_use_the_command_service(monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '184')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    for name in ('FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE', 'CYCLONEDDS_URI',
                 'ROS_DISCOVERY_SERVER', 'ROS_STATIC_PEERS'):
        monkeypatch.delenv(name, raising=False)
    from rsim.adapters.ros2.context import RosContext
    from geometry_msgs.msg import PointStamped, PoseStamped
    from nav_msgs.msg import Path as PathMessage
    from std_msgs.msg import String
    from .rviz import RVizBridge
    recipe = replace(Recipe.from_config(Path(__file__).with_name('simulation.example.yaml')),
                     rviz={'enabled': True, 'point_topic': '/clicked_point'})
    work, ros = Work(recipe), RosContext(max_callbacks=16)
    commands = NavigationCommands(work)
    name = 'nav_'+uuid.uuid4().hex
    server = CommandService(name, commands.command, transport={'domain_id':184},
        outputs={k:getattr(commands,k) for k in ('status','pose','path','trajectory','results')})
    client = NavigationDevice(name, transport={'domain_id':184})
    client.dependencies += (server,)
    bridge = RVizBridge(client, ros=ros, recipe=recipe)
    async def until(predicate, timeout=5):
        async with asyncio.timeout(timeout):
            while not predicate():
                await asyncio.sleep(.02)
    async def run():
        async with Runtime(bridge):
            goal = ros.node.create_publisher(PoseStamped, '/goal_pose', 1)
            point = ros.node.create_publisher(PointStamped, '/clicked_point', 1)
            command = ros.node.create_publisher(String, '/rsim/navigation2d/command', 8)
            paths = []
            sub = ros.node.create_subscription(PathMessage, '/rsim/navigation2d/path', paths.append, 1)
            try:
                await until(lambda: goal.get_subscription_count() and point.get_subscription_count()
                            and command.get_subscription_count())
                message = PoseStamped()
                message.header.frame_id = 'wrong_frame'
                message.pose.position.x = 1.
                message.pose.orientation.w = 1.
                goal.publish(message)
                await until(lambda: 'error' in getattr(bridge, 'last_response', {}))
                assert commands.selected_goal is None
                message.header.frame_id = recipe.map_frame
                goal.publish(message)
                await until(lambda: commands.state == 'ready' and any(len(p.poses)==2 for p in paths))
                assert work.started == 0, 'RViz default goal action only previews'
                click = PointStamped()
                click.header.frame_id = recipe.map_frame
                click.point.x, click.point.y = .75, -.25
                point.publish(click)
                await until(lambda: commands.selected_goal == [.75, -.25] and commands.state == 'ready')
                assert work.started == 0
                pose = await client.pose.get(timeout=2)
                assert isinstance(pose.data, Pose) and pose.data.wrd_frame == recipe.map_frame
                for op, state in [('start','running'),('pause','paused'),('resume','running'),('end','ended')]:
                    command.publish(String(data=json.dumps({'op':op})))
                    await until(lambda: commands.state == state)
                assert work.started == work.cleaned == 2 and work.active == 0
                assert commands.selected_goal is None
                assert all(j['done'] for j in commands.jobs.values())
                assert all(p.header.frame_id == recipe.map_frame for p in paths)
            finally:
                ros.node.destroy_subscription(sub)
                ros.node.destroy_publisher(point)
                ros.node.destroy_publisher(goal)
                ros.node.destroy_publisher(command)
    asyncio.run(run())
