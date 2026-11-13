"""Run explicitly: python -m pytest examples/slam2d/test_slam2d.py.

Set RSIM_TEST_SLAM2D_NATIVE=1 for the isolated, actuator-free native round trip.
"""
import asyncio
from dataclasses import replace
import hashlib
import json
import os
from pathlib import Path
import sqlite3
import time

import numpy as np
import pytest

from rsim import Component, Runtime
from examples.slam2d.config import Recipe, backend_parameters, database_info, prepare_session
from examples.slam2d.native import save_grid
from examples.slam2d.pipeline import build


def recipe(**settings):
    return Recipe(scan_mount=dict(wrd_frame='base_footprint', ego_frame='laser_frame'),
                  imu_mount=dict(wrd_frame='base_footprint', ego_frame='imu_frame'), **settings)


def independent_graph(r, directory, room):
    odom_recipe = replace(r, mode='odometry', database=None, resume=False, initial_pose=None,
                          prefix=r.prefix+'/estimate')
    estimate = build(odom_recipe, directory, sources={name: getattr(room, name) for name in ('wheel', 'scan', 'imu')})
    if r.mode == 'odometry':
        return estimate, estimate
    graph = build(r, directory, sources={'odom': estimate.odometry, 'scan': room.scan})
    return graph, estimate


def test_invalid_modes_and_native_overrides_fail_before_build():
    for settings in (dict(mode='other'), dict(mode='localization'), dict(resume=True),
                     dict(database='old.db'), dict(rtabmap={'subscribe_rgb': True}),
                     dict(rtabmap={'Mem/IncrementalMemory': 'false'}),
                     dict(icp={'Reg/Force3DoF': 'false'}), dict(icp={'Icp/VoxelSize': .03}),
                     dict(fusion={'odom1': '/unrelated'}),
                     dict(icp={'guess_frame_id': 'unrelated'})):
        with pytest.raises(ValueError):
            recipe(**settings)
    r = recipe(mode='localization', database='old.db', initial_pose=[1, 2, 90])
    params = backend_parameters(r, '/session/map.db')
    assert params['initial_pose'].split()[-1] == str(np.pi / 2)
    assert params['Mem/IncrementalMemory'] == 'false'


def test_config_and_build_are_lazy_and_share_sources(tmp_path):
    settings = tmp_path / 'recipe.yaml'
    settings.write_text('slam2d:\n  estimator: icp\n  scan_mount: '
                       '{wrd_frame: base_footprint, ego_frame: laser_frame}\n')
    r = Recipe.from_config(settings)
    graph = build(r, tmp_path / 'not-created')
    assert not (tmp_path / 'not-created').exists()
    assert graph.fusion is None and graph.backend is None
    assert set(graph.sources) == {'wheel', 'scan'}
    assert graph.icp.sources['scan'] is graph.sources['scan']
    assert graph.boundary.scan_source is graph.sources['scan']
    graph = build(recipe(angle_masks=[[-.2, .2]]), tmp_path / 'not-created')
    assert graph.icp.sources['wheel'] is graph.sources['wheel']
    assert graph.fusion.wheel is graph.sources['wheel']
    assert graph.icp.sources['scan'] is graph.boundary.scan_source
    assert graph.fusion.scan is graph.icp
    assert set(graph.sinks) == {'command'}


def test_saved_map_copy_preserves_committed_wal_and_original(tmp_path, monkeypatch):
    import examples.slam2d.config as configuration
    monkeypatch.setattr(configuration, 'ROOT', tmp_path)
    source = tmp_path / 'original.db'
    connection = sqlite3.connect(source)
    connection.executescript('PRAGMA journal_mode=WAL; CREATE TABLE Node(id INTEGER);'
                             'CREATE TABLE Data(id INTEGER); CREATE TABLE Link(id INTEGER);')
    connection.execute('INSERT INTO Node VALUES(7)')
    connection.commit()
    before = source.read_bytes()
    r = recipe(mode='localization', database=str(source), initial_pose=[0, 0, 0],
               output=str(tmp_path / 'assets'))
    first, second = prepare_session(r), prepare_session(r)
    assert first != second
    assert database_info(first / 'rtabmap.db')['nodes'] == 1
    with sqlite3.connect(first / 'rtabmap.db') as copy:
        copy.execute('INSERT INTO Node VALUES(8)')
    assert database_info(source)['nodes'] == 1
    assert source.read_bytes() == before
    connection.close()


def test_empty_or_non_rtab_database_rejected(tmp_path):
    path = tmp_path / 'empty.db'
    with sqlite3.connect(path) as database:
        database.executescript('CREATE TABLE Node(id INTEGER); CREATE TABLE Data(id INTEGER); CREATE TABLE Link(id INTEGER);')
    with pytest.raises(ValueError, match='no map nodes'):
        database_info(path)


def test_build_cannot_reuse_existing_map_as_a_new_session(tmp_path):
    path = tmp_path / 'rtabmap.db'
    path.write_bytes(b'existing map')
    with pytest.raises(FileExistsError, match='fresh session'):
        build(recipe(mode='mapping'), tmp_path)
    assert path.read_bytes() == b'existing map'


def test_grid_export_preserves_unknown_and_yaw_radians(tmp_path):
    import yaml
    from graphmap.pose import Pose
    q = Pose(rotation=[0, 0, 90], degrees=True).quat
    grid = dict(data=np.array([[-1, 0], [100, 50]], dtype=np.int8), resolution=.05,
        frame_id='map', origin=dict(position=dict(x=1., y=2., z=0.), orientation=dict(zip('xyzw', q))))
    save_grid(tmp_path, grid)
    assert (tmp_path / 'map.pgm').read_bytes().endswith(bytes([0, 205, 205, 254]))
    metadata = yaml.safe_load((tmp_path / 'map.yaml').read_text())
    assert metadata['origin'] == pytest.approx([1, 2, np.pi / 2])


def test_stale_scan_fails_even_when_fused_odometry_is_fresh(tmp_path):
    graph = build(recipe(), tmp_path)
    boundary = graph.boundary
    boundary.started = time.monotonic() - 2
    boundary.stamps = {'scan': time.time_ns() - 500_000_000, 'odom': time.time_ns()}
    boundary.counts = {'scan': 10, 'odom': 100}
    with pytest.raises(RuntimeError, match='stale'):
        asyncio.run(boundary.report())


class SyntheticRoom(Component):
    """Timed planar rays, wheel odometry and gravity-bearing IMU; no ROS writer."""
    def __init__(self, *, moving=True, origin=(0, 0, 0)):
        super().__init__()
        self.moving = moving
        self.origin = origin
        for name in ('wheel', 'scan', 'imu'):
            setattr(self, name, self.signal(name, history=512, clock='ros:system'))

    async def open(self):
        self.start = time.time_ns()
        self.index = 0
        self.enabled = True
        self.task('room', self.tick, hz=200)

    def position(self, seconds):
        return np.clip(np.asarray(seconds) - 4, 0, 10) * (.025 if self.moving else 0)

    async def tick(self):
        if not self.enabled:
            return
        now = time.time_ns()
        t = (now - self.start) * 1e-9
        zero = dict(x=0., y=0., z=0.)
        quat = dict(x=0., y=0., z=0., w=1.)
        covariance = (np.eye(3) * 1e-4).ravel().tolist()
        await self.imu.publish(dict(header={'frame_id': 'imu_frame'}, orientation=quat,
            orientation_covariance=covariance, angular_velocity=zero, angular_velocity_covariance=covariance,
            linear_acceleration=dict(x=0., y=0., z=9.8), linear_acceleration_covariance=covariance),
            stamp_ns=now, clock='ros:system')
        if self.index % 4 == 0:
            pose = dict(position=dict(x=float(self.position(t)), y=0., z=0.), orientation=quat)
            twist = dict(linear=dict(x=.025 if self.moving and 4 < t < 14 else 0., y=0., z=0.), angular=zero)
            await self.wheel.publish(dict(header={'frame_id': 'wheel_odom'}, child_frame_id='base_footprint',
                pose=dict(pose=pose, covariance=(np.eye(6) * 1e-4).ravel().tolist()),
                twist=dict(twist=twist, covariance=(np.eye(6) * .001).ravel().tolist())),
                stamp_ns=now, clock='ros:system')
        if self.index % 13 == 0:
            angles = np.linspace(-np.pi, np.pi, 720, endpoint=False)
            ox, oy, yaw = self.origin
            yaw = np.radians(yaw)
            direction = np.stack((np.cos(angles + yaw), np.sin(angles + yaw)), axis=1)
            start = now - 60_000_000
            progress = self.position(t - .06 + np.linspace(0, .06, len(angles)))
            x, y = ox + np.cos(yaw) * progress, oy + np.sin(yaw) * progress
            with np.errstate(divide='ignore', invalid='ignore'):
                distances = np.stack(((3 - x) / direction[:, 0], (-2 - x) / direction[:, 0],
                                      (2.2 - y) / direction[:, 1], (-1.8 - y) / direction[:, 1]))
            distances[distances <= 0] = np.inf
            ranges = distances.min(axis=0)
            # An off-centre pillar makes this room geometrically distinctive.
            ox, oy = x - .8, y - .8
            b = ox * direction[:, 0] + oy * direction[:, 1]
            disc = b*b - (ox*ox + oy*oy - .3**2)
            hit = -b - np.sqrt(np.maximum(0, disc))
            ranges = np.minimum(ranges, np.where((disc >= 0) & (hit > 0), hit, np.inf))
            await self.scan.publish(dict(header={'frame_id': 'laser_frame'},
                angle_min=float(angles[0]), angle_max=float(angles[-1]), angle_increment=2*np.pi/720,
                time_increment=.06/719, scan_time=.065, range_min=.1, range_max=12.,
                ranges=ranges.astype(np.float32), intensities=np.zeros(720, dtype=np.float32)),
                stamp_ns=start, clock='ros:system')
        self.index += 1


@pytest.mark.skipif(os.environ.get('RSIM_TEST_SLAM2D_NATIVE') != '1', reason='explicit isolated native integration')
def test_native_masked_scan_does_not_clear_unobserved_space(tmp_path, monkeypatch):
    """A missing forward sector must not clear the room's wall or space behind it."""
    pytest.importorskip('rtabmap_msgs.msg')
    import examples.slam2d.config as configuration
    monkeypatch.setattr(configuration, 'ROOT', tmp_path)
    monkeypatch.setenv('ROS_DOMAIN_ID', str(110 + os.getpid() % 80))
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp')
    for key in ('FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE', 'CYCLONEDDS_URI',
                'ROS_DISCOVERY_SERVER', 'ROS_STATIC_PEERS'):
        monkeypatch.delenv(key, raising=False)
    r = recipe(mode='mapping', estimator='icp', angle_masks=[[-.3, .3]],
               prefix=f'/test/slam2d_mask_{os.getpid()}',
               output=str(tmp_path / 'assets'))
    session = prepare_session(r)
    room = SyntheticRoom(moving=False)
    graph, estimate = independent_graph(r, session, room)

    async def run():
        async with Runtime(graph):
            await graph.grid.get(timeout=30)
            # Include repeated latest-scan overlays, not just the first keyframe.
            await asyncio.sleep(3)
            grid = graph.boundary.last_grid
            data = grid['data']
            origin = grid['origin']['position']
            x = origin['x'] + (np.arange(data.shape[1]) + .5) * grid['resolution']
            y = origin['y'] + (np.arange(data.shape[0]) + .5) * grid['resolution']
            x, y = np.meshgrid(x, y)
            blind = (x > 1.5) & (x < 2.5) & (np.abs(y) < .15)
            assert np.any(blind)
            assert np.all(data[blind] == -1), 'masked beams must remain unknown'
            outside = (x > 3.15) | (x < -2.15) | (y > 2.35) | (y < -1.95)
            assert not np.any(data[outside] == 0), 'no free space beyond the enclosed room'
            assert np.any(data == 0) and np.any(data == 100)
    asyncio.run(run())


@pytest.mark.skipif(os.environ.get('RSIM_TEST_SLAM2D_NATIVE') != '1', reason='explicit isolated native integration')
def test_native_odometry_mapping_localization_and_resume(tmp_path, monkeypatch):
    pytest.importorskip('rtabmap_msgs.msg')
    import examples.slam2d.config as configuration
    monkeypatch.setattr(configuration, 'ROOT', tmp_path)
    # Independent DDS domain and localhost transport: never discover hardware.
    monkeypatch.setenv('ROS_DOMAIN_ID', str(110 + os.getpid() % 80))
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp')
    for key in ('FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE', 'CYCLONEDDS_URI',
                'ROS_DISCOVERY_SERVER', 'ROS_STATIC_PEERS'):
        monkeypatch.delenv(key, raising=False)
    results = []

    async def trial(mode, estimator='fused', database=None, resume=False, moving=True, duration=16, origin=(0, 0, 0)):
        r = recipe(mode=mode, estimator=estimator, output=str(tmp_path / 'assets'),
            database=str(database) if database else None, resume=resume,
            initial_pose=list(origin) if database else None,
            rtabmap={'RGBD/LinearUpdate': '0', 'RGBD/AngularUpdate': '0'})
        session = prepare_session(r)
        room = SyntheticRoom(moving=moving, origin=origin)
        graph, estimate = independent_graph(r, session, room)
        started = time.monotonic()
        async with Runtime(graph):
            while time.monotonic() - started < duration:
                await graph.status.get(timeout=35)
                if resume and (time.time_ns() - room.start) * 1e-9 < 4:
                    assert not graph.boundary.mapping_enabled, 'identity odometry must keep resume in localization'
                await asyncio.sleep(.2)
            assert graph.pose.frames, str(session)
            assert graph.boundary.last_status['ready'], str(session)
            if mode != 'odometry':
                assert graph.grid.frames and graph.map_pose.frames, str(session)
                assert graph.map_to_odom.frames, str(session)
                data = graph.grid.frames[-1].data['data']
                assert np.any(data == 0) and np.any(data >= 65), str(session)
                if mode == 'localization':
                    assert graph.boundary.counts['matches'] > 0, str(session)
                if resume:
                    assert graph.boundary.last_status['resume_connected'], str(session)
                actual = graph.map_pose.frames[-1].data
                displacement = graph.pose.frames[-1].data.position[0]
                yaw = np.radians(origin[2])
                expected = np.array(origin[:2]) + displacement * np.array([np.cos(yaw), np.sin(yaw)])
                assert actual.position[:2] == pytest.approx(expected, abs=.05), str(session)
                assert actual.quat[2:] == pytest.approx([np.sin(yaw/2), np.cos(yaw/2)], abs=.02), str(session)
            result = dict(mode=mode, estimator=estimator, resume=resume,
                session=str(session), status=graph.boundary.last_status,
                local_pose=graph.pose.frames[-1].data.position.tolist())
            if graph.map_pose.frames:
                result['map_pose'] = dict(position=actual.position.tolist(), rotation=actual.quat.tolist())
        if mode != 'odometry':
            result['database'] = database_info(session / 'rtabmap.db')
            save_grid(session, graph.boundary.last_grid)
            assert graph.backend.process.returncode == 0
        assert estimate.icp.driver.process.returncode == 0
        results.append(result)
        (tmp_path / 'results.json').write_text(json.dumps(results, indent=2))
        return session

    async def run():
        await trial('odometry', estimator='icp', duration=7)
        saved = await trial('mapping')
        database = saved / 'rtabmap.db'
        before = hashlib.sha256(database.read_bytes()).hexdigest()
        original = database_info(database)
        localized = await trial('localization', database=database, moving=False, duration=10, origin=(.15, .05, 10))
        assert database_info(localized / 'rtabmap.db')['nodes'] == original['nodes']
        extended = await trial('mapping', database=database, resume=True, duration=11, origin=(.1, -.1, -12))
        assert database_info(extended / 'rtabmap.db')['nodes'] > original['nodes']
        with sqlite3.connect(database) as original_db:
            original_max = original_db.execute('SELECT max(id) FROM Node').fetchone()[0]
        with sqlite3.connect(extended / 'rtabmap.db') as resumed_db:
            connected = resumed_db.execute('SELECT count(*) FROM Link WHERE from_id <= ? AND to_id > ?',
                                           (original_max, original_max)).fetchone()[0]
        assert connected > 0, 'new trajectory must connect to the original map, not just add disjoint nodes'
        assert hashlib.sha256(database.read_bytes()).hexdigest() == before
    asyncio.run(run())
