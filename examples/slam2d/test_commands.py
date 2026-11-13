"""Native service results and direct native input routing, on an isolated domain."""
import asyncio
from dataclasses import replace
import os
from pathlib import Path
import time

import pytest

from rsim import Component, Runtime
from rsim.devices import CommandDevice
from rsim.runtime.command_service import CommandService
from rsim.transport.descriptor import TransportConfig
from .config import Recipe, database_info
from .pipeline import build
from .test_slam2d import SyntheticRoom


@pytest.mark.skipif(os.environ.get('RSIM_TEST_SLAM2D_NATIVE') != '1', reason='explicit isolated native integration')
def test_native_direct_inputs_save_pause_resume_and_mode_commands(tmp_path, monkeypatch):
    from rsim.adapters.ros2.context import RosContext
    from rsim.adapters.ros2.chassis import fill_ros2
    monkeypatch.setenv('ROS_DOMAIN_ID', str(110+os.getpid()%80))
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp')
    for name in ('FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE',
                 'CYCLONEDDS_URI', 'ROS_DISCOVERY_SERVER', 'ROS_STATIC_PEERS'):
        monkeypatch.delenv(name, raising=False)
    prefix = '/test/commands_'+str(os.getpid())
    ros = RosContext(max_callbacks=32)
    room = SyntheticRoom(moving=False)
    class NativeSource(Component):
        def __init__(self):
            super().__init__(ros, inputs=(room.scan, room.wheel))
        async def open(self):
            from nav_msgs.msg import Odometry
            from sensor_msgs.msg import LaserScan
            from rclpy.qos import qos_profile_sensor_data
            self.types = dict(scan=LaserScan, wheel=Odometry)
            self.pubs = {k: ros.node.create_publisher(v, prefix+'/'+k, qos_profile_sensor_data)
                         for k, v in self.types.items()}
            self.previous = dict(scan=0, wheel=0)
            self.task('native-source', self.publish_inputs, hz=200)
        async def publish_inputs(self):
            for name, pub in self.pubs.items():
                frames = getattr(room, name).frames
                if not frames or frames[-1].sequence == self.previous[name]:
                    continue
                frame = frames[-1]
                msg = fill_ros2(self.types[name](), frame.data)
                msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(frame.stamp_ns, 10**9)
                if name == 'wheel':
                    msg.header.frame_id = 'odom_2d'
                pub.publish(msg)
                self.previous[name] = frame.sequence
        async def close(self):
            for pub in self.pubs.values():
                ros.node.destroy_publisher(pub)
    r = Recipe(scan_mount=dict(wrd_frame='base_footprint', ego_frame='laser_frame'),
        mode='mapping', prefix=prefix+'/slam', backend_timeout=1.5,
        sources=dict(scan=dict(kind='ros_topic', topic=prefix+'/scan'),
                     odom=dict(kind='ros_topic', topic=prefix+'/wheel')))
    graph = build(r, tmp_path, ros=ros)
    bus = TransportConfig(backend='inprocess')
    server = CommandService('slam_test', graph.command, outputs=dict(status=graph.status), transport=bus)
    client = CommandDevice('slam_test', transport=bus)
    async def run():
        async with Runtime(NativeSource(), server, client):
            await graph.grid.get(timeout=30)
            assert graph.icp is None and graph.fusion is None
            assert graph.boundary.scan_pub is None and graph.boundary.odom_pub is None
            result = await client.execute({'op': 'save'}, timeout=40)
            assert result['state'] == 'completed', result
            assert database_info(result['database'])['nodes'] > 0
            assert Path(result['map']).is_file()
            assert Path(result['directory'], 'map.pgm').is_file()
            assert graph.command is graph.sinks['command']
            assert (await client.execute({'op': 'pause'}))['state'] == 'completed'
            assert graph.boundary.paused
            before = graph.boundary.counts['backend']
            await asyncio.sleep(2.)  # Exceeds watchdog interval; pause is intentional.
            assert graph.boundary.counts['backend'] == before
            assert (await client.execute({'op': 'resume'}))['state'] == 'completed'
            async with asyncio.timeout(8):
                while graph.boundary.counts['backend'] <= before:
                    await asyncio.sleep(.1)
            assert (await client.execute({'op': 'localization'}))['state'] == 'completed'
            assert not graph.boundary.mapping_enabled
            assert (await client.execute({'op': 'mapping'}))['state'] == 'completed'
            assert graph.boundary.mapping_enabled
    asyncio.run(run())
