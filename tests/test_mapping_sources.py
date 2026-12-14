"""Source identity and serialization belong to explicit component boundaries."""
import asyncio
from types import SimpleNamespace

import numpy as np
import pytest

from rsim.core import Component, ComponentError, Image
from rsim.runtime import Runtime
from rsim.adapters.ros2.mapping_input import MappingInputs


@pytest.mark.parametrize('native', [True, False])
def test_native_boundary_only_publishes_needed_inputs_and_preserves_exact_stamp(monkeypatch, native):
    pytest.importorskip('sensor_msgs.msg')
    import tf2_ros
    published, destroyed = {}, []
    def publisher(cls, topic, qos):
        messages = published.setdefault(topic, [])
        return SimpleNamespace(publish=messages.append)
    monkeypatch.setattr(tf2_ros, 'StaticTransformBroadcaster', lambda node: SimpleNamespace(
        sendTransform=lambda values: None, pub_tf=object()))
    ros, owner = Component(), Component()
    ros.node = SimpleNamespace(create_publisher=publisher, destroy_publisher=destroyed.append)
    sources = {name: owner.signal(name, clock='ros:system') for name in
               ('imu', 'wheel', 'scan', 'lidar', 'camera', 'camera_info')}
    boundary = MappingInputs(ros, prefix='/mapping', sources=sources, mounts=[],
        lidar_frame='lidar', imu_frame='imu', timing={'lidar': {'offset_s': 0}},
        cloud_filter={}, imu_topic='/raw/imu' if native else None)
    stamp = 1_793_934_793_123_456_789
    async def run():
        async with Runtime(boundary):
            value = {'header': {'frame_id': 'imu'}}
            frame = await sources['imu'].publish(value, stamp_ns=stamp, clock='ros:system', received_ns=stamp+123)
            await boundary.update()
            assert sources['imu'].frames[-1] is frame and frame.data is value
            assert 'stamp' not in value['header']
            assert set(published) == ({'/mapping/lidar'} if native else {'/mapping/lidar', '/mapping/imu'})
            if not native:
                message, = published['/mapping/imu']
                assert message.header.stamp.sec*10**9+message.header.stamp.nanosec == stamp
                await boundary.update()
                assert len(published['/mapping/imu']) == 1
            owner._failure = RuntimeError('source failed with retained history')
            with pytest.raises(ComponentError):
                await boundary.update()
            owner._failure = None
        assert len(destroyed) == len(published)+1
    asyncio.run(run())


def test_camera_frames_are_shared_until_native_keyframe_encoding():
    msgs = pytest.importorskip('sensor_msgs.msg')
    from rosidl_runtime_py.convert import message_to_ordereddict
    from rsim.adapters.ros2.laser_mapping import LaserMappingIO
    source = Component()
    image = source.signal('image', clock='camera')
    calibration = source.signal('info', clock='camera')
    io = LaserMappingIO(ledger=None, pose_history=None, keyframe_type=None, camera_type=None,
        colorize=None, T_base_imu=None, camera=image, camera_info=calibration, camera_offset_ns=123)
    pixels = np.zeros((4, 6, 3), dtype=np.uint8)
    stamp = 1_793_934_793_123_456_789
    async def run():
        async with Runtime(source):
            original = await image.publish(Image(pixels, 'rgb8', 'optical'), stamp_ns=stamp, clock='camera')
            info = msgs.CameraInfo(width=6, height=4)
            info.header.frame_id = 'optical'
            await calibration.publish(message_to_ordereddict(info), stamp_ns=stamp, clock='camera')
            await io.update_camera()
            retained, = io.images
            assert retained.data is original.data and retained.data.pixels is pixels
            assert retained.stamp_ns == stamp+123 and retained.sample_id is original.sample_id
            assert retained.received_ns == original.received_ns
            assert original.stamp_ns == stamp and original.clock == 'camera'
            await io.update_camera()
            assert len(io.images) == 1
    asyncio.run(run())


@pytest.mark.parametrize('field', ['connection', 'start_drivers', 'lidar_ip', 'geometry_file', 'topics',
                                  'camera_parameters', 'lidar_parameters'])
def test_removed_mapping_entry_points_fail_before_side_effects(tmp_path, field):
    from rsim.drivers.mapping import MappingFactory
    config = tmp_path/'mapping.yaml'
    config.write_text(f'mapping:\n  {field}: unused\n')
    with pytest.raises(ValueError, match='unknown MappingFactory'):
        MappingFactory.from_config(config)
    assert list(tmp_path.iterdir()) == [config]


def test_native_parameters_cannot_bypass_the_declared_source_graph(tmp_path):
    from rsim.drivers.mapping import MappingFactory
    mounts = {f'body_{name}': dict(wrd_frame='base_footprint', ego_frame=name)
              for name in ('imu', 'lidar', 'camera')}
    recipe = MappingFactory(database=str(tmp_path/'map.db'), mounts=mounts,
        timing={'lidar': {'offset_s': 0}}, lio_parameters={'lio.ros.imu_topic': '/unrelated'})
    with pytest.raises(ValueError, match='source graph'):
        recipe.build()
    assert not list(tmp_path.iterdir())


def test_topic_cli_supports_camera_calibration_and_bounded_receive_options():
    from rsim.drivers.cli import _parse_args, _sensor_from_args
    args = _parse_args(['ros-topic', '--topic', '/camera/info', '--kind', 'camera_info',
                       '--queue-size', '4', '--batch-size', '2', '--hz', '100', '--reliability', 'reliable'])
    source = _sensor_from_args(args).factory.__self__.build()
    assert source.kind == 'camera_info' and source.pending.maxlen == 4
    assert source.batch_size == 2 and source.hz == 100 and source.reliability == 'reliable'
    args = _parse_args(['ros-topic', '--topic', '/points', '--kind', 'points', '--clock', 'device:seyond'])
    assert _sensor_from_args(args).factory.__self__.build().points.clock == 'device:seyond'


def test_ros_topic_provider_and_client_declare_the_same_source_clock():
    from rsim.drivers.ros_topics import ROS2TopicFactory
    recipe = ROS2TopicFactory('/points', 'points', clock='device:seyond')
    assert recipe.build().points.clock == recipe.shared().points.clock == recipe.device().points.clock == 'device:seyond'


def test_mapping_rejects_a_mislabeled_cloud_without_rewriting_its_frame(tmp_path):
    from rsim.core import PointCloud
    from rsim.drivers.mapping import MappingFactory
    mounts = {f'body_{name}': dict(wrd_frame='base_footprint', ego_frame=name)
              for name in ('imu', 'lidar', 'camera')}
    owner = Component()
    sources = {name: owner.signal(name, clock='ros:system') for name in
               ('imu', 'wheel', 'scan', 'camera', 'camera_info')}
    sources['lidar'] = owner.signal('points', clock='device:seyond')
    graph = MappingFactory(database=str(tmp_path/'map.db'), mounts=mounts,
        timing={'lidar': {'offset_s': 0}}).build(sources=sources)
    payload = PointCloud(np.zeros(1, dtype=[('x', 'f4')]), 'wrong_mount')
    async def run():
        async with Runtime(owner):
            await sources['lidar'].publish(payload, stamp_ns=10, clock='device:seyond')
            with pytest.raises(ValueError, match='configured mount frame'):
                await graph.ingress.update()
            assert payload.frame_id == 'wrong_mount'
    asyncio.run(run())


def test_external_lidar_mount_is_used_for_mapping_with_one_tf_owner(tmp_path):
    import yaml
    from rsim.drivers.mapping import MappingFactory
    external = {'wrd_frame': 'base_footprint', 'ego_frame': 'laser',
                'position': [.25, .1, .9], 'rotation': [180., 0., 90.]}
    (tmp_path/'mounts.yaml').write_text(yaml.safe_dump({'sensor_params': {'body_lidar': external}}))
    mapping = dict(database='map.db', timing={'lidar': {'offset_s': 0}},
                   mounts={f'body_{name}': dict(wrd_frame='base_footprint', ego_frame=name)
                           for name in ('imu', 'camera')},
                   external_mounts_file='mounts.yaml')
    path = tmp_path/'mapping.yaml'
    path.write_text(yaml.safe_dump({'mapping': mapping}))
    graph = MappingFactory.from_config(path).build()
    assert graph.ingress.lidar_frame == 'laser'
    assert {pose.ego_frame for pose in graph.ingress.mounts} == {'imu', 'camera'}
    assert graph.mapping.T_base_lidar.apply([1., 0., 0.]) == pytest.approx([.25, 1.1, .9])
    with pytest.raises(ValueError, match='both a mapping and an external'):
        MappingFactory.from_config(path, overrides={'mounts': {'body_lidar': external}})


def test_ros_topic_shared_ports_deliver_native_samples_and_release_owner(monkeypatch):
    """Real ROS/DDS transport, using a synthetic IMU in an isolated domain."""
    import time
    import uuid
    pytest.importorskip('rclpy')
    pytest.importorskip('cyclonedds')
    Imu = pytest.importorskip('sensor_msgs.msg').Imu
    from rsim.adapters.ros2 import RosContext
    from rsim.drivers.ros_topics import ROS2TopicFactory
    from rsim.transport.descriptor import TransportConfig
    monkeypatch.setenv('ROS_DOMAIN_ID', '176')
    topic = '/source_contract/imu_' + uuid.uuid4().hex
    ros = RosContext(max_callbacks=8)
    class Publisher(Component):
        async def open(self):
            from rclpy.qos import qos_profile_sensor_data
            self.publisher = ros.node.create_publisher(Imu, topic, qos_profile_sensor_data)
            self.task('synthetic-imu', self.emit, hz=200)

        async def emit(self):
            msg = Imu()
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(time.time_ns(), 10**9)
            msg.header.frame_id = 'imu'
            msg.orientation.w, msg.linear_acceleration.z = 1., 9.8
            self.publisher.publish(msg)

        async def close(self):
            ros.node.destroy_publisher(self.publisher)

    recipe = ROS2TopicFactory(topic, 'imu', history=128)
    transport = TransportConfig('cyclonedds', 176)
    provider, client = recipe.shared(transport=transport), recipe.device(transport=transport)
    async def run():
        async with Runtime(Publisher(ros), provider.imu):
            async with Runtime(client.imu):
                previous = 0
                ids, stamps = [], []
                for _ in range(40):
                    frame = await client.imu.get(after=previous, timeout=10)
                    previous = frame.sequence
                    assert frame.clock == 'ros:system'
                    assert frame.data['header']['frame_id'] == 'imu'
                    assert frame.data['linear_acceleration']['z'] == 9.8
                    assert frame.received_ns >= frame.stamp_ns
                    ids.append(frame.sample_id.publication_sequence)
                    stamps.append(frame.stamp_ns)
                assert all(b > a for a, b in zip(ids, ids[1:]))
                assert all(b > a for a, b in zip(stamps, stamps[1:]))
        async with asyncio.timeout(5):
            while provider.directory.exists():
                await asyncio.sleep(.02)
    asyncio.run(run())


def test_livox_native_topic_requires_a_matching_system_time_source(tmp_path):
    from rsim.drivers.mapping import MappingFactory
    mounts = {f'body_{name}': dict(wrd_frame='base_footprint', ego_frame=name)
              for name in ('imu', 'lidar', 'camera')}
    settings = dict(database=str(tmp_path/'map.db'), mounts=mounts,
                    livox_custom_topic='/sensors/custom',
                    sources={'lidar': {'kind': 'ros_topic', 'topic': '/sensors/points', 'clock': 'ros:system'}})
    with pytest.raises(ValueError, match='zero lidar offset'):
        MappingFactory(**settings, timing={'lidar': {'offset_s': -37}})
    recipe = MappingFactory(**settings, timing={'lidar': {'offset_s': 0}})
    with pytest.raises(ValueError, match='injected lidar'):
        recipe.build(sources={'lidar': Component().signal('points')})
    with pytest.raises(ValueError, match='lidar_type 1'):
        MappingFactory(**settings, timing={'lidar': {'offset_s': 0}},
                       lio_parameters={'lio.sensor.lidar_type': 3})


def test_keyframe_scan_preserves_lidar_viewpoint_and_body_geometry():
    pytest.importorskip('sensor_msgs.msg')
    from graphmap.pose import Pose
    from sensor_msgs.msg import CameraInfo, Image as RosImage
    from rsim.adapters.ros2.conversions import pointcloud_array
    from rsim.adapters.ros2.laser_mapping import LaserMappingIO

    mount = Pose(translation=[0.1, -0.03, 0.8], rotation=[179., 2., -8.],
                 degrees=True, wrd_frame='base', ego_frame='lidar')
    pose = Pose(wrd_frame='odom', ego_frame='base')
    source = Component()
    io = LaserMappingIO(ledger=None, pose_history=None, keyframe_type=None, camera_type=None,
        colorize=None, T_base_imu=None, T_base_lidar=mount,
        camera=source.signal('camera'), camera_info=source.signal('camera_info'))
    io.owner = SimpleNamespace(frames={'base': 'base'}, broadcaster=SimpleNamespace(sendTransform=lambda tf: None))
    messages = {k: [] for k in ('scan', 'odom', 'info', 'rgb')}
    io.publishers = {k: SimpleNamespace(publish=v.append) for k, v in messages.items()}
    raw = np.array([[0., 0., 0.], [2.1, -0.3, 0.7]])
    image = RosImage()
    image.header.stamp.sec = 42
    io.publish_inputs(image, CameraInfo(), mount.apply(raw), np.array([7., 11.]), pose)
    scan, = messages['scan']
    assert scan.header.frame_id == 'lidar' and scan.header.stamp == image.header.stamp
    points = pointcloud_array(scan).points.reshape(-1)
    np.testing.assert_allclose(np.column_stack([points[k] for k in 'xyz']), raw, atol=1e-6)
    np.testing.assert_array_equal(points['intensity'], [7., 11.])
    assert messages['odom'][0].child_frame_id == 'base'
