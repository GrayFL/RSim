"""Geometry, real pyrobo planners, command leases, and opt-in native mission."""
import asyncio
from dataclasses import replace
import json
import os
from pathlib import Path
import time
from types import SimpleNamespace

import numpy as np
import pytest
from pyrobo import pose2d
from rsim import Component, Runtime

from .config import Recipe
from .control import Execution, Mission, Navigation, bounded_observation
from .geometry import Grid, interpolate, scan_points
from .observations import NavigationObservations, healthy
from .session import Session, TurnProgress
from .experiment import SimulationSession


HERE = Path(__file__).parent


def recipe(**changes):
    return replace(Recipe.from_config(HERE/'simulation.example.yaml'), **changes)


def grid(data, *, angle=0.):
    p = pose2d(-2, -2, angle, frame='map', body='grid')
    return Grid(np.asarray(data, dtype=np.int8), .1, p, 'map')


def snapshot(*, points=None):
    now = time.monotonic()
    return dict(ready=True, reason='', body_known_free=True, body_clear=True,
        frame='map', map_revision=1, pose=[0., 0., 0.], local_pose=np.zeros(3),
        velocity=np.zeros(2), acceleration=np.zeros(2), points=np.empty((0, 2)) if points is None else points,
        occupied_points=np.empty((0, 2)), bounds=[-2., 2., -2., 2.], cell_radius=.05/np.sqrt(2),
        source_times=dict(odom=now, scan=now, state=now, map=now))


def test_full_turn_accumulates_across_wrapping():
    progress = TurnProgress(2.8)
    for angle in np.linspace(2.8, 2.8+2*np.pi, 100):
        progress.update((angle+np.pi) % (2*np.pi)-np.pi)
    assert progress.total == pytest.approx(2*np.pi)
    with pytest.raises(RuntimeError, match='jumped'):
        progress.update(1.)


def test_unknown_grid_edges_rotated_origin_and_cell_padding():
    values = np.zeros((40, 40), dtype=np.int8)
    values[12:17, 10:15] = -1
    value = grid(values, angle=.6)
    assert value.cell(value.xy([9], [7])[0]) == (9, 7)
    assert not value.free[12, 10]
    edges = value.boundary()
    assert any(np.all(np.isclose(edges, value.xy([12], [10])), axis=1))
    assert any(np.all(np.isclose(edges, value.xy([-1], [7])), axis=1))
    padded = recipe().stack(cell_radius=value.cell_radius).footprint
    assert padded.margin >= recipe().footprint['margin']+.1/np.sqrt(2)-1e-12


def test_candidates_exclude_disconnected_unknown_and_outside_fence():
    values = np.zeros((60, 70), dtype=np.int8)
    values[:, 31:36] = -1
    value = grid(values)
    r = recipe(max_distance=2.5)
    candidates = value.candidates([0, 0, 0], [0, 0, 0], r)
    assert candidates
    for item in candidates:
        row, column = value.cell(item['goal'][:2])
        assert column < 31 and value.free[row, column]
        assert np.linalg.norm(item['goal'][:2]) < r.max_distance


@pytest.mark.parametrize('radius', [0., -1., float('inf'), float('nan'), True])
def test_radius_is_positive_finite_or_none(radius):
    with pytest.raises(ValueError):
        recipe(max_distance=radius)


def test_no_radius_limit_keeps_map_bounds_and_unknown_obstacles():
    values = np.zeros((100, 120), dtype=np.int8)
    values[70:, 60:] = -1
    value = grid(values)
    r = recipe(max_distance=None)
    data = snapshot(points=value.boundary())
    data['bounds'] = value.bounds()
    o = bounded_observation(data, dict(mode='navigate', home=[0, 0, 0]), r, .1)
    assert [o.bounds.xmin, o.bounds.xmax, o.bounds.ymin, o.bounds.ymax] == data['bounds']
    np.testing.assert_array_equal(o.obstacles.points[:, :2], data['points'])
    candidates = value.candidates(data['pose'], [0, 0, 0], r)
    assert candidates and max(np.linalg.norm(c['goal'][:2]) for c in candidates) > 2.
    assert all(value.free[value.cell(c['goal'][:2])] for c in candidates)


def planning_session(values=None, **changes):
    """Exercise the real public goal methods and planners without launching ROS."""
    session = object.__new__(Session)
    session.recipe = recipe(**changes)
    value = grid(np.zeros((80, 100), dtype=np.int8) if values is None else values)
    session.observations = SimpleNamespace(grid=value)
    session.home = [0., 0., 0.]
    session.target = None
    session.running, session._phase = True, False
    session.execution = SimpleNamespace(motion_enabled=True)
    session.mission, session.events = Mission(), []
    def current():
        data = snapshot(points=value.boundary())
        data.update(bounds=value.bounds(), cell_radius=value.cell_radius)
        return data
    session.data = current
    async def settled():
        return current()
    session.settled = settled
    return session


@pytest.mark.parametrize('planner', ['voronoi', 'rrt'])
def test_manual_goal_previews_real_route_without_command_and_clears_failed_goal(planner):
    async def trial():
        session = planning_session(max_distance=None, planner=planner, planner_options={'time_budget': .5})
        # Preview is available with motion disabled; it never sets an intent.
        session.execution.motion_enabled = False
        target = await session.plan_goal([3., .5])
        assert target['goal'] == pytest.approx([3., .5, np.arctan2(.5, 3.)])
        assert len(target['path']) > 2 and target['planner'] == planner
        assert session.mission.current['mode'] == 'stop'
        with pytest.raises(ValueError, match='known free'):
            await session.plan_goal([30., 0.])
        assert session.target is None and not session._phase
        with pytest.raises(ValueError, match='plan_goal'):
            await session.navigate()
    asyncio.run(trial())


@pytest.mark.skipif(os.environ.get('RSIM_TEST_NAVIGATION2D_NATIVE') != '1', reason='explicit native manual takeover')
def test_native_navigation_manual_takeover_and_command_pause(monkeypatch):
    from rsim.devices import Chassis
    from rsim import VelocityCommand
    from .device import NavigationDevice
    monkeypatch.setenv('ROS_DOMAIN_ID', '178')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    for name in ('FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE', 'CYCLONEDDS_URI',
                 'ROS_DISCOVERY_SERVER', 'ROS_STATIC_PEERS'):
        monkeypatch.delenv(name, raising=False)
    async def until(predicate, timeout=10):
        async with asyncio.timeout(timeout):
            while not predicate():
                await asyncio.sleep(.02)
    async def trial():
        async with SimulationSession(recipe()) as session:
            client = NavigationDevice(**session.recipe.command_service)
            manual = Chassis(session.recipe.actuator['name'], transport=session.recipe.actuator['transport'])
            async with Runtime(client, manual):
                job = await client.send({'op':'initial_spin'})
                await until(lambda: session.simulated.simulator.state.velocity.angular > .05)
                for _ in range(12):
                    await manual.drive(VelocityCommand(), ttl=.2)
                    await asyncio.sleep(.03)
                assert abs(session.simulated.simulator.state.velocity.angular) < .025
                assert session.execution.status.frames[-1].data['reason'] == 'manual_override'
                await manual.stop()
                await until(lambda: session.simulated.simulator.state.velocity.angular > .05)
                await client.pause()
                await until(lambda: abs(session.simulated.simulator.state.velocity.angular) < .025, timeout=1.5)
                assert abs(session.simulated.simulator.state.velocity.angular) < .025
                result = await client.send({'op':'result','job':job['job']})
                assert result['state'] == 'cancelled'
                await client.end()
                assert not session.simulated.simulator.collided
    asyncio.run(trial())


@pytest.mark.parametrize('blocked', [-1, 100])
def test_manual_goal_rejects_body_overlapping_unknown_or_occupied_cells(blocked):
    async def trial():
        values = np.zeros((80, 100), dtype=np.int8)
        values[19, 40] = blocked  # Goal centre is free, but its rectangle overlaps.
        session = planning_session(values, max_distance=None)
        with pytest.raises(ValueError, match='complete goal footprint'):
            await session.plan_goal([1.8, 0., 0.])
        assert session.target is None
    asyncio.run(trial())


def test_manual_goal_inside_disconnected_free_area_is_rejected():
    async def trial():
        values = np.zeros((80, 100), dtype=np.int8)
        values[:, 30:34] = -1
        session = planning_session(values, max_distance=None)
        with pytest.raises(RuntimeError, match='no reachable route'):
            await session.plan_goal([3., 0., 0.])
        assert session.target is None
    asyncio.run(trial())


def test_manual_goal_checks_complete_footprint_against_optional_radius():
    async def trial():
        session = planning_session(max_distance=2.)
        with pytest.raises(ValueError, match='mission radius'):
            await session.plan_goal([1.9, 0.])
        assert session.target is None
    asyncio.run(trial())


def test_goal_requires_fresh_settled_poses_inside_tolerance():
    async def trial():
        session = planning_session(max_distance=None)
        samples = [
            (.91, .0, 1.), (.89, .0, 1.6),   # A brief crossing followed by jitter.
            (.94, .04, 1.8), (.95, .0, 2.),  # Still moving, then stopped.
            (.95, .0, 2.), (.96, .0, 2.5),
        ]
        seen = []
        async def phase_data():
            x, vx, stamp = samples[len(seen)]
            seen.append(stamp)
            data = snapshot()
            data.update(pose=[x, 0., 0.], velocity=[vx, 0.])
            data['source_times']['odom'] = stamp
            return data
        session.phase_data = phase_data
        async with Runtime(session.mission):
            result = await session.navigate([1., 0., 0.], timeout=3.)
        assert result == [.96, 0., 0.] and len(seen) == len(samples)
        assert session.mission.current['mode'] == 'stop'
    asyncio.run(trial())


@pytest.mark.parametrize('action', ['spin', 'navigate', 'plan_goal'])
def test_stop_during_preparation_cannot_start_motion_later(action):
    async def trial():
        session = planning_session(max_distance=None)
        entered, release = asyncio.Event(), asyncio.Event()
        async def settling():
            entered.set()
            await release.wait()
            return session.data()
        session.settled = settling
        async with Runtime(session.mission):
            operation = session.spin(initial=True) if action == 'spin' else getattr(session, action)([1., 0., 0.])
            task = asyncio.create_task(operation)
            await entered.wait()
            await session.stop()
            release.set()
            with pytest.raises(asyncio.CancelledError):
                await task
            assert session.mission.current['mode'] == 'stop' and not session._phase
            assert not any(event['event'].endswith('_started') for event in session.events)
    asyncio.run(trial())


@pytest.mark.parametrize('action', ['spin', 'navigate'])
def test_repeated_cancellation_releases_phase_during_stop_cleanup(action):
    async def trial():
        session = planning_session(max_distance=None)
        entered, cleaning = asyncio.Event(), asyncio.Event()
        async def settling():
            entered.set()
            await asyncio.Event().wait()
        async def stopping():
            await session.mission.set('stop')
            cleaning.set()
            await asyncio.Event().wait()
        session.settled, session.stop = settling, stopping
        async with Runtime(session.mission):
            operation = session.spin(initial=True) if action == 'spin' else session.navigate([1., 0., 0.])
            task = asyncio.create_task(operation)
            await entered.wait()
            task.cancel()
            await cleaning.wait()
            task.cancel()
            with pytest.raises(asyncio.CancelledError):
                await task
            assert not session._phase
            assert session.mission.current['mode'] == 'stop'
    asyncio.run(trial())


def test_body_deep_in_unknown_space_is_not_free():
    from pyrobo import Footprint
    value = grid(np.full((40, 40), -1))
    body = Footprint(.4, .4, .1)
    pose = pose2d(0, 0, 0, frame='map')
    assert not value.body_clear(pose, body)
    assert value.body_clear(pose, body, known=False)


def test_mapping_never_fills_missing_rays_as_free():
    from examples.slam2d.config import Recipe as SlamRecipe, backend_parameters
    r = SlamRecipe.from_config(HERE/'simulation-slam.example.yaml')
    parameters = backend_parameters(r, '/unused.db')
    assert parameters['Grid/Scan2dUnknownSpaceFilled'] == 'false'
    assert parameters['map_empty_ray_tracing'] is False


def test_discontinuous_map_correction_latches_a_fault():
    async def trial():
        slam, hardware = Component(), Component()
        for name in ('pose', 'odometry', 'grid', 'map_pose', 'scan'):
            setattr(slam, name, slam.signal(name, clock='ros:system'))
        state = hardware.signal('state', clock='ros:system')
        slam.boundary = SimpleNamespace(recipe=SimpleNamespace(odom_frame='odom'))
        adapter = NavigationObservations(**{k: getattr(slam, k) for k in ('pose', 'odometry', 'grid', 'map_pose', 'scan')},
            hardware_state=state, recipe=recipe(map_frame='map', odom_frame='odom'))
        adapter.grid_sequence = adapter.map_revision = 0
        value = dict(data=np.zeros((40, 40), dtype=np.int8), resolution=.1, frame_id='map',
            origin=dict(position=dict(x=-2., y=-2., z=0.), orientation=dict(x=0., y=0., z=0., w=1.)))
        async with Runtime(slam, hardware):
            for stamp in (100_000_000, 200_000_000):
                await slam.pose.publish(pose2d(0, 0, 0, frame='odom', body='base_footprint'), stamp_ns=stamp, clock='ros:system')
            for stamp, x in ((150_000_000, 0), (210_000_000, 1)):
                await slam.map_pose.publish(pose2d(x, 0, 0, frame='map', body='base_footprint'), stamp_ns=stamp, clock='ros:system')
                await slam.grid.publish(value, stamp_ns=stamp, clock='ros:system')
                adapter.update_map()
                assert adapter.correction_frame.stamp_ns == 150_000_000
            await slam.pose.publish(pose2d(0, 0, 0, frame='odom', body='base_footprint'),
                                    stamp_ns=220_000_000, clock='ros:system')
            with pytest.raises(ValueError, match='map_frame_jump'):
                adapter.update_map()
            with pytest.raises(ValueError, match='map_frame_jump'):
                adapter.update_map()
    asyncio.run(trial())


@pytest.mark.parametrize('planner', ['voronoi', 'rrt'])
def test_actual_pyrobo_planner_respects_blocked_unknown_barrier(planner):
    r = recipe(planner=planner, planner_options={'time_budget': .3})
    values = np.zeros((40, 40), dtype=np.int8)
    values[:, 19:22] = -1
    value = grid(values)
    data = snapshot(points=value.boundary())
    data['pose'] = [-1., 0., 0.]
    stack = r.stack(cell_radius=value.cell_radius)
    o = bounded_observation(data, dict(mode='navigate', home=[0, 0, 0]), r, .1)
    world = stack.control()[1].get(o.obstacles)
    assert not stack.global_planner().plan(o.chassis.pose, pose2d(1, 0, 0, frame='map'), world, o.bounds).success
    result = stack.global_planner().plan(o.chassis.pose, pose2d(-1, .7, 0, frame='map'), world, o.bounds)
    assert result.success, result


@pytest.mark.parametrize('planner', ['voronoi', 'rrt'])
def test_real_planner_and_dwa_route_around_solid_obstacle(planner):
    from pyrobo import Bounds2D
    from pyrobo.simulation.world import World2D, Box
    source = Component()
    r = recipe(planner=planner, planner_options={'time_budget': .5})
    nav = Navigation(source.signal('data'), source.signal('intent'), r)
    nav.navigator = nav.stack = nav.epoch = None
    world = World2D(Bounds2D(-2, 2, -2, 2), [Box(-.15, .15, -.5, .5)], frame='map')
    data = snapshot(points=world.point_cloud(spacing=.1).points[:, :2])
    data['pose'] = [-.9, 0, 0]
    result = nav.solve(data, dict(mode='navigate', home=[0, 0, 0], epoch='a', goal=[.9, 0, 0]))
    assert result['safe'] and result['status'] == 'navigating', result
    assert abs(result['path'][:, 1]).max() > .8
    assert result['command_mode'] == 'track'


def test_scan_deskew_requires_history_and_mount():
    poses = [SimpleNamespace(stamp_ns=t, data=pose2d(x, 0, 0, frame='odom', body='base'))
             for t, x in [(100_000_000, 0), (200_000_000, .1)]]
    scan = SimpleNamespace(stamp_ns=100_000_000, data=dict(header={'frame_id': 'laser'},
        ranges=np.array([1., 1.]), range_min=.1, range_max=10., angle_min=0., angle_increment=0., time_increment=.1))
    mount = pose2d(.2, 0, 0, frame='base', body='laser')
    correction = pose2d(1, 0, 0, frame='map', body='odom')
    points = scan_points(scan, poses, mount, correction)
    np.testing.assert_allclose(points, [[2.2, 0], [2.3, 0]])
    with pytest.raises(LookupError):
        interpolate(poses, [300_000_000])
    scan.data['ranges'][:] = np.nan
    with pytest.raises(ValueError, match='few valid'):
        scan_points(scan, poses, mount, correction)


@pytest.mark.parametrize('name', ['scan', 'odom', 'state', 'map'])
def test_source_age_is_not_replaced_by_publication_time(name):
    data = snapshot()
    data['source_times'][name] -= 3
    assert healthy(data, recipe(), time.monotonic()) == name+'_stale'


def test_spin_uses_real_dwa_and_never_translation():
    r = recipe()
    source = Component()
    nav = Navigation(source.signal('data'), source.signal('intent'), r)
    # Solver state is independent of Component scheduling.
    nav.navigator = nav.stack = None
    nav.epoch = None
    result = nav.solve(snapshot(), dict(mode='initial_spin', home=[0, 0, 0], epoch='a', speed=.3))
    assert result['safe'], result
    assert sum(result['native']) == pytest.approx(0)
    assert result['native'][1] > 0


@pytest.mark.parametrize('fault', ['expired', 'scan_stale', 'obstacle', 'revision', 'stop', 'unknown', 'fence'])
def test_execution_rejects_old_or_unsafe_commands(fault):
    async def trial():
        r = recipe()
        source = Component()
        snapshots, proposals = source.signal('snapshots'), source.signal('proposals')
        mission = Mission()
        execution = Execution(snapshots, proposals, mission.intent, r, motion_enabled=True)
        # Drive execute explicitly so timing and packet order are deterministic.
        execution.task = lambda *args, **kwargs: None
        async with Runtime(source, mission, execution):
            await mission.set('navigate', home=[0, 0, 0], goal=[1, 0, 0], timeout=5.)
            sequence = 0
            async def send(*, fault_now=False):
                nonlocal sequence
                sequence += 1
                data = snapshot()
                if fault_now and fault == 'scan_stale':
                    data['source_times']['scan'] -= 1
                if fault_now and fault == 'obstacle':
                    data['points'] = np.array([[.27, 0]])
                if fault_now and fault == 'revision':
                    data['map_revision'] = 2
                if fault_now and fault == 'unknown':
                    data['body_known_free'] = False
                if fault_now and fault == 'fence':
                    data['pose'] = [1.7, 1.7, 0]
                await snapshots.publish(data, stamp_ns=time.monotonic_ns(), clock='host:monotonic')
                stamp = time.monotonic() - (1 if fault_now and fault == 'expired' else 0)
                model = r.stack().model
                await proposals.publish(dict(native=model.encode_command(model.command(.1, 0)), command_mode='track',
                    issued_at=stamp, valid_until=stamp+r.command_ttl, sequence=sequence,
                    epoch=mission.current['epoch'], map_revision=1), stamp_ns=time.monotonic_ns(), clock='host:monotonic')
                await execution.execute()
            # Fresh measurement at execution time needs no unknown prehistory.
            for _ in range(5):
                await send()
                await asyncio.sleep(.02)
            assert execution.commands.frames[-1].data.value.linear_x > 0
            # For rejected packets, first let the previously accepted lease expire.
            if fault in ('expired', 'revision'):
                await asyncio.sleep(.22)
            if fault == 'stop':
                await mission.set('stop')
            await send(fault_now=True)
            assert execution.commands.frames[-1].data.value.linear_x == 0
            assert execution.commands.frames[-1].data.value.angular_z == 0
    asyncio.run(trial())


def test_hardware_cannot_use_unconfirmed_geometry():
    with pytest.raises(ValueError, match='confirm geometry'):
        Session(recipe(motion_enabled=True, geometry_confirmed=False))


def test_simulated_actuator_lease_expires_without_more_commands():
    from rsim import VelocityCommand
    from .simulation import SimulatedRobot
    async def trial():
        robot = SimulatedRobot(recipe())
        async with Runtime(robot):
            for _ in range(8):
                await robot.velocity.set(VelocityCommand(0, .3), ttl=.15)
                await asyncio.sleep(.05)
            assert robot.simulator.state.velocity.angular > .05
            await asyncio.sleep(1.2)
            assert robot.command == VelocityCommand()
            assert abs(robot.simulator.state.velocity.angular) < .01
            assert not robot.simulator.collided
    asyncio.run(trial())


@pytest.mark.skipif(os.environ.get('RSIM_TEST_NAVIGATION2D_NATIVE') != '1', reason='explicit native closed-loop integration')
def test_native_complete_mission(monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '179')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp')
    for name in ('FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE', 'CYCLONEDDS_URI', 'ROS_DISCOVERY_SERVER'):
        monkeypatch.delenv(name, raising=False)
    async def trial():
        async with SimulationSession(recipe()) as session:
            from .device import NavigationDevice
            client = NavigationDevice(**session.recipe.command_service)
            async with Runtime(client):
                result = await client.execute({'op': 'mission'}, timeout=480)
                assert result['state'] == 'completed', result
            await session.preview()
            assert not session.simulated.simulator.collided
            assert np.linalg.norm(session.simulated.simulator.state.pose.position[:2]) < .15
            turns = [event['radians'] for event in session.events if event['event'] == 'spin_finished']
            assert len(turns) == 2 and all(abs(angle-2*np.pi) < .08 for angle in turns)
            assert session.observations.grid is not None
        summary = json.loads((session.directory/'navigation-summary.json').read_text())
        assert summary['complete'] and summary['database']['nodes'] > 10
        print('native mission assets:', session.directory)
    asyncio.run(trial())


@pytest.mark.skipif(os.environ.get('RSIM_TEST_NAVIGATION2D_NATIVE') != '1', reason='explicit native interruption integration')
def test_native_cancellation_and_sensor_loss(monkeypatch):
    from rsim import VelocityCommand
    from rsim.core.errors import ComponentError
    monkeypatch.setenv('ROS_DOMAIN_ID', '180')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp')
    for name in ('FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE', 'CYCLONEDDS_URI', 'ROS_DISCOVERY_SERVER'):
        monkeypatch.delenv(name, raising=False)
    async def trial():
        async with SimulationSession(recipe()) as session:
            async def moving():
                end = time.monotonic()+8
                while time.monotonic() < end:
                    if (session.simulated.simulator.state.velocity.angular > .05 and
                            session.execution.commands.frames[-1].data.value.angular_z > .05):
                        return
                    await asyncio.sleep(.05)
                raise TimeoutError('test did not establish nonzero motion')
            phase = asyncio.create_task(session.spin(initial=True))
            await moving()
            phase.cancel()
            with pytest.raises(asyncio.CancelledError):
                await phase
            await asyncio.sleep(1.5)
            assert session.execution.commands.frames[-1].data.value == VelocityCommand()
            assert abs(session.simulated.simulator.state.velocity.angular) < .025
            phase = asyncio.create_task(session.spin(initial=True))
            await moving()
            lost = time.monotonic()
            session.simulated.enabled = False
            with pytest.raises((ComponentError, LookupError)):
                await asyncio.wait_for(phase, 3.)
            await asyncio.sleep(.15)
            stopped = time.monotonic()
            assert session.execution.commands.frames[-1].data.value == VelocityCommand()
            assert stopped-lost < 1.5
            assert not session.simulated.simulator.collided
            (session.directory/'fault-result.json').write_text(json.dumps(dict(
                cancellation_stopped=True, sensor_loss_stopped=True, observed_stop_within_s=stopped-lost), indent=2)+'\n')
        print('native fault assets:', session.directory)
    asyncio.run(trial())
