"""Applications must not acquire hardware; cross-host control must preserve TTL."""
import asyncio
from pathlib import Path
from types import SimpleNamespace
import pytest
import yaml

from rsim.adapters.ros2.stm32 import DriverClock
from rsim.core import ComponentError
from rsim.core.commands import CommandRejected
from rsim.config import load_chassis

ROOT = Path(__file__).resolve().parents[1]


def test_clock_translation_consumes_response_delay_and_expires():
    clock = DriverClock()
    # Two hosts with unrelated monotonic epochs and 10 ms each-way latency.
    sent, received, server = 1_000_000_000, 1_020_000_000, 900_010_000_000
    clock.observe('first', server, sent, received)
    deadline = clock.deadline(received + 200_000_000, received)
    assert deadline == 900_210_000_000
    assert deadline < 900_020_000_000 + 200_000_000
    with pytest.raises(CommandRejected, match='expired'):
        clock.deadline(received + 4_000_000_000, received + 4_000_000_000)
    with pytest.raises(ComponentError, match='restarted'):
        clock.observe('restarted', server, sent, received)


def test_slow_clock_samples_do_not_refresh_the_bound():
    clock = DriverClock()
    with pytest.raises(TimeoutError):
        clock.observe('first', 10**12, 1, 100_000_001)
    clock.observe('first', 10**12, 1, 10_000_001)
    before = clock.received
    clock.observe('first', 10**12 + 100_000_000, 100_000_000, 200_000_000)
    assert clock.received == before


@pytest.mark.parametrize('kind', ['stm32', 'imu', 'scan'])
def test_service_rejects_hardware_start_before_constructing_graph(tmp_path, kind):
    settings = yaml.safe_load((ROOT/'examples/control/chassis_topics.example.yaml').read_text())
    settings['chassis'].setdefault(kind, {})['start_driver'] = True
    if kind == 'scan':
        settings['chassis']['scan']['topic'] = '/scan'
    path = tmp_path/'service.yaml'
    path.write_text(yaml.safe_dump(settings))
    with pytest.raises(ValueError, match='forbidden'):
        load_chassis(path, hardware=False)


def test_topic_service_graph_only_contains_algorithm_driver(tmp_path):
    settings = yaml.safe_load((ROOT/'examples/control/chassis_topics.example.yaml').read_text())
    settings['chassis']['directory'] = str(tmp_path/'out')
    path = tmp_path/'service.yaml'
    path.write_text(yaml.safe_dump(settings))
    robot = load_chassis(path, hardware=False)
    from rsim.adapters.ros2.driver import Driver
    from rsim.runtime.host import SharedSensor
    pending=[robot.control, robot.chassis]; seen=set(); drivers=[]; relays=[]
    while pending:
        node=pending.pop()
        if id(node) in seen: continue
        seen.add(id(node))
        if isinstance(node, Driver): drivers.append(node.package)
        if isinstance(node, SharedSensor): relays.append(node.source_key)
        pending.extend(node.dependencies)
        pending.extend(signal.producer for signal in node.inputs)
    assert drivers == ['robot_localization']
    # Topic recipes connect existing ROS topics. Relay ownership is an explicit
    # deployment choice; constructing the service must not start extra providers.
    assert relays == []
    assert robot.chassis.remote_clock


def test_mapping_application_rejects_hardware_recipes(tmp_path):
    from rsim.apps.mapping_service import run
    for field in ('start_drivers', 'connection'):
        path=tmp_path/'mapping.yaml'
        path.write_text(yaml.safe_dump({'mapping': {field: True}}))
        with pytest.raises(ValueError, match='unknown MappingFactory'):
            asyncio.run(run(SimpleNamespace(config=path, output=tmp_path/'out')))
        assert not (tmp_path/'out').exists()


def test_mapping_service_preserves_last_diagnostics_on_failure(tmp_path, monkeypatch):
    import json
    from rsim.apps import mapping_service
    from rsim.core import Component

    class FailedMapping(Component):
        def __init__(self):
            super().__init__()
            for name in ('pose', 'status', 'map', 'rgb_map'):
                setattr(self, name, self.signal(name, clock='test'))

        async def open(self):
            assert set(self._runtime.demanded_ports) == {self.pose, self.status}
            await self.status.publish({'input_age_s': {'imu': .01}}, stamp_ns=1, clock='test')
            await self.pose.publish(1, stamp_ns=1, clock='test')
            self.task('failed-graph', self.fail, hz=20)

        async def fail(self):
            raise RuntimeError('graph response timed out')

    config = tmp_path/'config.yaml'
    config.write_text((ROOT/'examples/mapping/mapping_topics.example.yaml').read_text())
    monkeypatch.setattr(mapping_service, 'load_mapper', lambda *a, **kw: FailedMapping())
    with pytest.raises(ComponentError):
        asyncio.run(mapping_service.run(SimpleNamespace(config=config, output=tmp_path/'sessions')))
    report, = (tmp_path/'sessions').glob('*/failure.json')
    assert json.loads(report.read_text())['last_status']['input_age_s']['imu'] == .01


def test_default_mapping_graph_has_no_hardware_owner(tmp_path):
    from rsim.config import load_mapper
    settings=yaml.safe_load((ROOT/'examples/mapping/mapping_topics.example.yaml').read_text())
    settings['mapping']['database']=str(tmp_path/'map.db')
    path=tmp_path/'mapping.yaml';path.write_text(yaml.safe_dump(settings))
    graph=load_mapper(path).factory()
    from rsim.adapters.ros2.driver import Driver
    pending=[graph];seen=set();packages=[];lio=None
    while pending:
        node=pending.pop()
        if id(node) in seen:continue
        seen.add(id(node))
        assert not node.command_targets
        assert not node.sinks
        if isinstance(node,Driver):
            packages.append(node.package)
            if node.package == 'super_lio':lio=node
        pending.extend(node.dependencies)
        pending.extend(signal.producer for signal in node.inputs)
    assert sorted(packages)==['rtabmap_slam','super_lio']
    assert graph.ingress.sources['lidar'].producer.topic=='/iv_points'
    assert graph.mapping.camera.producer.topic=='/rsim/d435/color/image_raw'
    assert graph.mapping.rate_policy.history is graph.mapping.history
    assert graph.mapping.rate_policy.min_hz == .1
    assert graph.mapping.rate_policy.max_hz == graph.mapping.keyframe_hz == 1.
    assert graph.ingress.sources['imu'].producer.topic=='/rsim/chassis/imu/data'
    assert graph.ingress.sources['wheel'].producer.topic=='/rsim/chassis/odom'
    assert graph.ingress.sources['imu'].producer.pending.maxlen == 32
    assert lio.parameters['lio.ros.imu_topic'] == '/rsim/chassis/imu/data'
