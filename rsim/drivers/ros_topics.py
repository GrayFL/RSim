"""Explicit provider recipes for existing native ROS 2 topics."""
from dataclasses import dataclass
from typing import ClassVar

from rsim.runtime.sharing import PortSpec, SharedProvider, validate_component_ports
from rsim.devices.ros_topics import TOPIC_INTERFACE_VERSION
from .configuration import fingerprint, positive


@dataclass(frozen=True)
class ROS2TopicFactory:
    topic: str
    kind: str
    history: int = 8
    clock: str = 'ros:system'
    hz: float = 500.
    queue_size: int | None = None
    batch_size: int | None = None
    reliability: str | None = None
    durability: str | None = None
    FACTORY_VERSION: ClassVar[str] = 'ros2-topic-factory-v2'
    INTERFACE_VERSION: ClassVar[str] = TOPIC_INTERFACE_VERSION

    def __post_init__(self):
        if self.kind not in ('imu', 'scan', 'odom', 'state', 'points', 'image', 'camera_info',
                             'grid', 'pose', 'pose_covariance'):
            raise ValueError('unsupported ROS 2 topic kind')
        if not isinstance(self.topic, str) or not self.topic.startswith('/') or '//' in self.topic:
            raise ValueError('topic must be an absolute ROS 2 name')
        if not isinstance(self.clock, str) or not self.clock:
            raise ValueError('clock must name the source time domain')
        defaults = dict(queue_size=32 if self.kind == 'imu' else 4 if self.kind == 'points' else 2,
                        batch_size=32 if self.kind == 'imu' else 1,
                        reliability='reliable' if self.kind in ('points', 'grid') else 'best_effort',
                        durability='transient_local' if self.kind == 'grid' else 'volatile')
        for name, value in defaults.items():
            if getattr(self, name) is None:
                object.__setattr__(self, name, value)
        positive(self.hz, 'hz')
        positive(self.queue_size, 'queue_size', integer=True)
        positive(self.batch_size, 'batch_size', integer=True)
        if self.reliability not in ('best_effort', 'reliable'):
            raise ValueError('reliability must be best_effort or reliable')
        if self.durability not in ('volatile', 'transient_local'):
            raise ValueError('durability must be volatile or transient_local')
        self.port_specs(self.kind, clock=self.clock, history=self.history)

    @staticmethod
    def port_specs(kind, *, clock='ros:system', history=8):
        return {kind: PortSpec(clock=clock, history_capacity=history)}

    def fingerprint(self):
        return fingerprint(self)

    def build(self, *, ros=None):
        from rsim.adapters.ros2.sensor import RosSensor
        specs = self.port_specs(self.kind, clock=self.clock, history=self.history)
        spec = specs[self.kind]
        source = RosSensor(self.topic, self.kind, clock=spec.clock, history=spec.history_capacity,
                           ros=ros, hz=self.hz, queue_size=self.queue_size, batch_size=self.batch_size,
                           reliability=self.reliability, durability=self.durability)
        validate_component_ports(source, specs)
        return source

    def shared(self, *, transport=None):
        return SharedProvider(factory=self.build, key=f'ros2-topic:{self.kind}:{self.topic}',
            ports=self.port_specs(self.kind, clock=self.clock, history=self.history), transport=transport,
            interface_version=self.INTERFACE_VERSION, provider_version=self.fingerprint())

    def device(self, *, transport=None):
        from rsim.devices.ros_topics import ROS2Topic as TopicDevice
        return TopicDevice(self.topic, self.kind, history=self.history, transport=transport, clock=self.clock)


def ROS2Topic(topic, kind, *, history=8, transport=None, clock='ros:system', **settings):
    """Declare a provider; its Runtime owns the subscription process."""
    return ROS2TopicFactory(topic, kind, history, clock, **settings).shared(transport=transport)
