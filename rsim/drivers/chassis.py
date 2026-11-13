"""RPC control-service recipes around explicitly supplied local resources."""
from dataclasses import dataclass
from typing import ClassVar

from rsim.runtime.sharing import PortSpec, component_ports, validate_component_ports
from .configuration import fingerprint, freeze_fields, plain


@dataclass(frozen=True)
class ChassisFactory:
    name: str = 'chassis'
    simulate: bool = False
    motion_enabled: bool | None = None
    control: object = None
    navigation_name: str | None = None
    FACTORY_VERSION: ClassVar[str] = 'chassis-service-factory-v1'

    def __post_init__(self):
        from rsim.runtime.service import topic_prefix
        topic_prefix(self.name)
        topic_prefix(self.navigation_name or self.name+'_navigation')
        freeze_fields(self)

    @staticmethod
    def port_specs(*, pose):
        """Declare local telemetry using the explicitly injected pose source.

        The source is inspected only for this call, never retained in the recipe.
        Motion remains the existing RPC protocol, not a shared command sink.
        """
        return {'pose': component_ports(pose.producer)[pose.name],
                'state': PortSpec(history_capacity=32, clock='host:monotonic')}

    def fingerprint(self):
        return fingerprint(self)

    def device(self, *, transport=None):
        from rsim.devices.chassis import Chassis as ChassisDevice
        return ChassisDevice(self.name, transport=transport)

    def build(self, robot=None, *, transport=None, pose=None, velocity=None, state=None):
        name, simulate, motion_enabled = self.name, self.simulate, self.motion_enabled
        control = plain(self.control)
        from rsim.adapters.control_service import MotionService
        from rsim.components.motion import ChassisController

        def service_for(controller, state):
            from rsim.core import CommandMux, CommandInput, Connect, VelocityCommand
            from rsim.components.command_channel import CommandChannel, MuxConnection
            channels = {key: CommandChannel(max_ttl=controller.velocity.guard.max_ttl_ns/1e9,
                                           wait_for_delivery=key == 'manual')
                        for key in ('manual', 'navigation')}
            options = {key: getattr(controller, key) for key in (
                'motion_enabled', 'hz', 'max_linear', 'max_angular', 'min_angular',
                'linear_acceleration', 'angular_acceleration', 'distance_tolerance',
                'angle_tolerance', 'pose_timeout', 'command_ttl', 'settle_samples')}
            controllers = {key: ChassisController(pose=controller.pose._target, velocity=channel.command, **options)
                           for key, channel in channels.items()}
            mux = CommandMux(manual=CommandInput(channels['manual'].output, priority=100, timeout=.5),
                navigation=CommandInput(channels['navigation'].output, priority=10, timeout=.5),
                fallback=VelocityCommand(), ttl=min(.25, controller.command_ttl), hz=200)
            connection = MuxConnection(mux, controller.velocity, channels)
            service = MotionService(controllers['manual'], name=name, state=state, transport=transport)
            navigation = MotionService(controllers['navigation'],
                name=self.navigation_name or name+'_navigation', state=state, transport=transport)
            for channel, target in (('manual', service), ('navigation', navigation)):
                target.mux, target.channel = mux, channel
            service.dependencies += (navigation, connection)
            service.navigation, service.channels = navigation, channels
            service.actuator, service.connection = controller.velocity, connection
            validate_component_ports(service, self.port_specs(pose=controller.pose))
            return service

        if pose is not None or velocity is not None:
            if robot is not None or simulate:
                raise ValueError('pass pose/velocity ports, a robot, or simulate=True')
            controller = ChassisController(pose=pose, velocity=velocity,
                motion_enabled=bool(motion_enabled), **(control or {}))
            return service_for(controller, state)
        if state is not None:
            raise ValueError('state is only used with explicit pose/velocity ports')

        if simulate:
            if robot is not None:
                raise ValueError("pass a robot or simulate=True")
            from pyrobo.rsim.drivers import MemoryChassisFactory
            source = MemoryChassisFactory(motion_enabled=bool(motion_enabled)).build()
            controller = ChassisController(
                pose=source.pose, velocity=source.velocity,
                motion_enabled=bool(motion_enabled), **(control or {})
            )
            return service_for(controller, source.state)
        if robot is None:
            raise ValueError("supply a configured local robot or simulate=True")
        if control:
            raise ValueError("configure the supplied robot controller before serving it")
        if (
            motion_enabled is not None
            and bool(motion_enabled) != robot.control.motion_enabled
        ):
            raise ValueError("motion_enabled must match the supplied robot controller")
        service = service_for(robot.control, robot.chassis.state)
        scan = getattr(robot, 'scan', None)
        if scan is not None:
            service.dependencies += (scan.producer,)
        return service


def Chassis(robot=None, *, name='chassis', simulate=False, motion_enabled=None,
            transport=None, control=None, pose=None, velocity=None, state=None, navigation_name=None):
    """Compatibility constructor; resources are injected into the recipe build."""
    return ChassisFactory(name, simulate, motion_enabled, control, navigation_name).build(
        robot, transport=transport, pose=pose, velocity=velocity, state=state)
