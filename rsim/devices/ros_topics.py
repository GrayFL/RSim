"""ROS-free views of locally relayed ROS 2 topics."""

from rsim.runtime.sharing import SharedComponent, PortSpec

TOPIC_INTERFACE_VERSION = 'ros2-topic-ports-v1'


def ROS2Topic(topic, kind, *, history=8, transport=None, clock='ros:system'):
    """Connect to a relay started by rsim.drivers.ROS2Topic on this host."""
    if kind not in ("imu", "scan", "odom", "state", "points", "image", "camera_info", 'grid', 'pose', 'pose_covariance'):
        raise ValueError("unsupported ROS 2 topic kind")
    if not isinstance(topic, str) or not topic.startswith("/") or "//" in topic:
        raise ValueError("topic must be an absolute ROS 2 name")
    if not isinstance(clock, str) or not clock:
        raise ValueError('clock must name the source time domain')
    return SharedComponent(
        key=f"ros2-topic:{kind}:{topic}",
        interface_version=TOPIC_INTERFACE_VERSION,
        ports={kind: PortSpec(clock=clock, history_capacity=history)},
        transport=transport,
    )
