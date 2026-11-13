"""Portable native-ROS chassis recipes and legacy local-calibration recipes."""
from pathlib import Path
from .loader import read_config


def load_chassis(path, *, motion_enabled=False, hardware=True, mode=None, feedback=None):
    path = Path(path).expanduser().resolve()
    config = read_config(path)
    if 'calibration' in config or 'chassis' not in config:
        if not hardware:
            raise ValueError('chassis service needs a topic-only chassis recipe; legacy recipes own hardware')
        from .local_chassis import load_local_chassis
        return load_local_chassis(path, motion_enabled=motion_enabled)
    from rsim.drivers.native_chassis import NativeChassisFactory, TopicChassisFactory
    factory = NativeChassisFactory if hardware else TopicChassisFactory
    overrides = {'motion_enabled': motion_enabled}
    overrides.update({key: value for key, value in dict(mode=mode, feedback=feedback).items() if value is not None})
    return factory.from_config(path, overrides=overrides).build()
