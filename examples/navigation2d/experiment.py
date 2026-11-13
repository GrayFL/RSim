"""Explicit multi-process simulation; navigation connects like a deployed client."""
import asyncio
from dataclasses import replace
import json
import multiprocessing
import time
from pathlib import Path
from types import SimpleNamespace
import uuid

import numpy as np

from .session import Session


def prerequisites(recipe, directory, name, pipe):
    """Test owner of hardware/odom/SLAM; never called by the navigation CLI."""
    from rsim import Component, Runtime, drivers
    from rsim.adapters.ros2.context import RosContext
    from examples.slam2d.config import Recipe as SlamRecipe, prepare_session, database_info
    from examples.slam2d.pipeline import build
    from examples.slam2d.native import save_grid
    from .simulation import SimulatedRobot

    async def run():
        ros = RosContext(max_callbacks=32)
        robot = SimulatedRobot(recipe)
        slam_recipe = SlamRecipe.from_config(Path(__file__).with_name('simulation-slam.example.yaml'))
        slam_recipe = replace(slam_recipe, odom_frame=recipe.odom_frame, map_frame=recipe.map_frame,
            tf=dict(recipe.tf, publish_odometry=True, publish_mount=True))
        mapping_directory = prepare_session(slam_recipe)
        estimate = build(replace(slam_recipe, mode='odometry', prefix=slam_recipe.prefix+'/estimate'),
            mapping_directory, sources={k: getattr(robot, k) for k in ('wheel', 'imu', 'scan')}, ros=ros)
        slam = build(slam_recipe, mapping_directory,
            sources=dict(odom=estimate.odometry, scan=robot.scan), ros=ros)
        chassis = drivers.Chassis(name=name, pose=estimate.pose, velocity=robot.velocity, state=robot.state,
            transport=recipe.actuator['transport'], motion_enabled=True,
            control=dict(max_linear=recipe.max_linear, max_angular=recipe.max_angular, command_ttl=.2))
        deliveries = []
        def trace(label, method):
            async def wrapped(envelope):
                deliveries.append(dict(kind=label, now=time.monotonic(), deadline=envelope.deadline_ns/1e9,
                    angular=envelope.value.angular_z, sequence=envelope.sequence))
                return await method(envelope)
            return wrapped
        robot.velocity.apply = trace('actuator', robot.velocity.apply)
        inlet = chassis.channels['navigation']
        inlet.command.apply = trace('inlet', inlet.command.apply)

        class Diagnostics(Component):
            def __init__(self):
                super().__init__(ros, inputs=(robot.state,))
            async def open(self):
                from diagnostic_msgs.msg import DiagnosticArray
                self.publisher = ros.node.create_publisher(DiagnosticArray, recipe.sources['state']['topic'], 8)
                self.previous = 0
                self.task('diagnostics', self.publish, hz=50)
            async def publish(self):
                from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
                if not robot.state.frames or robot.state.frames[-1].sequence == self.previous:
                    return
                frame = robot.state.frames[-1]
                message = DiagnosticArray()
                message.header.stamp.sec, message.header.stamp.nanosec = divmod(frame.stamp_ns, 10**9)
                message.status = [DiagnosticStatus(level=bytes([0]), name='simulation', message='normal',
                    values=[KeyValue(key=k, value=str(v)) for k, v in frame.data.items() if k != 'normal'])]
                self.publisher.publish(message)
                self.previous = frame.sequence
            async def close(self):
                ros.node.destroy_publisher(self.publisher)

        control_trace = []
        try:
            async with Runtime(chassis, slam, Diagnostics()) as runtime:
                monitor = asyncio.create_task(runtime.wait())
                while True:
                    if monitor.done():
                        monitor.result()
                        raise RuntimeError('simulation prerequisites stopped')
                    if pipe.poll():
                        command = pipe.recv()
                        if command == 'close':
                            break
                        if command == 'lose_sensors':
                            robot.enabled = False
                    state = robot.simulator.state
                    pipe.send(dict(position=state.pose.position.tolist(), angular=state.velocity.angular,
                        collided=robot.simulator.collided))
                    control_trace.append(dict(now=time.monotonic(), selected=chassis.mux.selected,
                        command=[robot.command.linear_x, robot.command.angular_z], deadline=robot.deadline/1e9,
                        velocity=[state.velocity.linear, state.velocity.angular]))
                    await asyncio.sleep(.05)
                monitor.cancel()
                await asyncio.gather(monitor, return_exceptions=True)
        finally:
            if slam.boundary.last_grid is not None:
                save_grid(mapping_directory, slam.boundary.last_grid)
            result = dict(collision=robot.simulator.collided,
                truth_return_distance_m=float(np.linalg.norm(robot.simulator.state.pose.position[:2])),
                mapping_directory=str(mapping_directory))
            database = mapping_directory/'rtabmap.db'
            if database.exists():
                try:
                    result['database'] = database_info(database)
                except ValueError as exc:
                    result['database_error'] = str(exc)
            Path(directory, 'simulation-result.json').write_text(json.dumps(result, indent=2)+'\n')
            np.save(Path(directory, 'truth.npy'), np.asarray(robot.truth))
            Path(directory, 'actuator-trace.json').write_text(json.dumps(control_trace))
            Path(directory, 'deliveries.json').write_text(json.dumps(deliveries))
    try:
        asyncio.run(run())
    except BaseException:
        import traceback
        Path(directory, 'simulation-error.txt').write_text(traceback.format_exc())
        raise
    finally:
        pipe.close()


class SimulationSession(Session):
    def __init__(self, recipe):
        name = 'simulation_'+uuid.uuid4().hex[:12]
        recipe = replace(recipe, sources=dict(
            map=dict(kind='ros_topic', topic='/rsim/navigation2d/map'),
            odom=dict(kind='ros_topic', topic='/rsim/navigation2d/odom', history=512, queue_size=32, batch_size=32),
            scan=dict(kind='ros_topic', topic='/rsim/navigation2d/scan', history=32),
            state=dict(kind='ros_topic', topic='/rsim/navigation2d/diagnostics')),
            actuator=dict(name=name, channel='navigation', transport={'domain_id': 186}),
            command_service=dict(name=name+'_tools', transport={'domain_id': 186}))
        super().__init__(recipe)
        context = multiprocessing.get_context('spawn')
        self.pipe, child = context.Pipe()
        self.process = context.Process(target=prerequisites, args=(recipe, str(self.directory), name, child))
        self.simulated = SimpleNamespace(enabled=True, simulator=SimpleNamespace(collided=False,
            state=SimpleNamespace(pose=SimpleNamespace(position=np.zeros(3)), velocity=SimpleNamespace(angular=0.))))
        self.truth_reader = None

    def __getstate__(self):
        return {key: value for key, value in self.__dict__.items()
                if key not in ('pipe', 'process', 'truth_reader')}

    async def read_truth(self):
        sent_loss = False
        while self.process.is_alive():
            if not self.simulated.enabled and not sent_loss:
                self.pipe.send('lose_sensors')
                sent_loss = True
            while self.pipe.poll():
                try:
                    packet = self.pipe.recv()
                except EOFError:
                    return
                simulator = self.simulated.simulator
                simulator.collided = packet['collided']
                simulator.state.pose.position = np.asarray(packet['position'])
                simulator.state.velocity.angular = packet['angular']
            await asyncio.sleep(.02)

    async def start(self):
        self.process.start()
        self.truth_reader = asyncio.create_task(self.read_truth())
        return await super().start()

    async def close(self):
        try:
            await super().close()
        finally:
            if self.process.pid is not None and self.process.is_alive():
                self.pipe.send('close')
                await asyncio.to_thread(self.process.join, 15)
                if self.process.is_alive():
                    self.process.terminate()
                    await asyncio.to_thread(self.process.join, 5)
            if self.truth_reader is not None:
                self.truth_reader.cancel()
                await asyncio.gather(self.truth_reader, return_exceptions=True)
            result = self.directory/'simulation-result.json'
            path = self.directory/'navigation-summary.json'
            if result.exists() and path.exists():
                path.write_text(json.dumps(json.loads(path.read_text()) | json.loads(result.read_text()), indent=2)+'\n')
