import asyncio
import time
import uuid

import pytest

from rsim.core import Component, CommandSink, CommandRejected
from rsim.devices.command import CommandDevice
from rsim.runtime import Runtime
from rsim.runtime.command_service import CommandService
from rsim.runtime.service import RemoteError
from rsim.transport.descriptor import TransportConfig


def test_json_command_service_serializes_clients_without_shared_files(monkeypatch):
    from rsim.transport.shared import SharedStore
    def forbidden(*args, **kwargs):
        raise AssertionError('small JSON command must not allocate shared storage')
    monkeypatch.setattr(SharedStore, '__init__', forbidden)

    async def run():
        provider = Component()
        status = provider.signal('status')
        applied = []
        async def apply(envelope):
            applied.append(envelope)
            await status.publish(dict(operation=envelope.value['op']),
                                 stamp_ns=time.monotonic_ns(), clock='host:monotonic')
            return dict(accepted=True, operation=envelope.value['op'])
        sink = CommandSink(provider, 'command', apply, fallback=None, safe=lambda _: None, max_ttl=2.)
        bus = TransportConfig(backend='inprocess')
        name = 'cmd_'+uuid.uuid4().hex
        server = CommandService(name, sink, outputs={'status': status}, transport=bus)
        first, second = [CommandDevice(name, transport=bus) for _ in range(2)]
        async with Runtime(server, first, second):
            assert (await first.send('{"op":"goal","xy":[1,2]}'))['accepted']
            assert (await second.send({'op': 'pause'}))['operation'] == 'pause'
            async with asyncio.timeout(1):
                while not first.status.frames or first.status.frames[-1].data['operation'] != 'pause':
                    await asyncio.sleep(.01)
            original = first.status.frames[-1]
            await asyncio.sleep(.15)
            assert first.status.frames[-1] is original, 'telemetry must not refresh unchanged source data'
            packet = dict(op='command', session=first.session, sequence=first.sequence,
                          deadline_ns=time.monotonic_ns()+100_000_000, value={'op': 'start'})
            with pytest.raises(RemoteError, match='replayed'):
                await server.handle(packet)
            packet.update(sequence=first.sequence+1, deadline_ns=time.monotonic_ns()-1)
            with pytest.raises(RemoteError, match='expired'):
                await server.handle(packet)
            with pytest.raises(ValueError):
                await first.send({'op': 'goal', 'x': float('nan')})
            with pytest.raises(CommandRejected):
                await first.command.set({'op': 'goal', 'x': float('nan')})
            assert (await first.send({'op': 'status'}))['accepted']
            assert [e.value['op'] for e in applied] == ['goal', 'pause', 'status']
            assert all(e.deadline_ns > 0 for e in applied)
    asyncio.run(run())


def test_command_client_rejects_stale_clock():
    async def run():
        source = Component()
        applied = []
        sink = CommandSink(source, 'command', lambda e: applied.append(e.value),
                           fallback=None, safe=lambda _: None, max_ttl=2.)
        bus = TransportConfig(backend='inprocess')
        name = 'cmd_'+uuid.uuid4().hex
        server = CommandService(name, sink, transport=bus)
        client = CommandDevice(name, outputs=(), transport=bus)
        async with Runtime(server, client):
            client.clock_sample_ns = time.monotonic_ns()-4_000_000_000
            with pytest.raises(CommandRejected, match='clock bound'):
                await client.send({'op': 'start'})
            assert not applied
    asyncio.run(run())


def test_command_client_rejects_interface_mismatch():
    async def run():
        source = Component()
        sink = CommandSink(source, 'command', lambda e: None,
                           fallback=None, safe=lambda _: None, max_ttl=2.)
        bus = TransportConfig(backend='inprocess')
        name = 'cmd_'+uuid.uuid4().hex
        server = CommandService(name, sink, interface='different', transport=bus)
        async with Runtime(server):
            with pytest.raises(Exception, match='interface/ports/TTL'):
                async with Runtime(CommandDevice(name, outputs=(), transport=bus)):
                    pytest.fail('incompatible service connected')
    asyncio.run(run())


def test_json_commands_across_independent_dds_process_without_ros_or_shared_files():
    import os
    import sys
    import json
    pytest.importorskip('cyclonedds')
    code = '''
import sys, asyncio, json
from importlib.abc import MetaPathFinder
class NoROS(MetaPathFinder):
    def find_spec(self, fullname, path=None, target=None):
        if fullname.split('.')[0] in {'rclpy', 'rospy', 'sensor_msgs', 'nav_msgs'} or fullname.startswith('rsim.drivers'):
            raise AssertionError(fullname)
sys.meta_path.insert(0, NoROS())
from rsim.runtime import Runtime
from rsim.devices import CommandDevice
from rsim.transport.shared import SharedStore
def forbidden(*a, **k):
    raise AssertionError('shared storage used for small JSON commands')
SharedStore.__init__ = forbidden
async def run():
    client = CommandDevice(sys.argv[1], outputs=(), transport={'domain_id': 187})
    async with Runtime(client):
        answers = []
        for i in range(20):
            answers.append(await client.command.set({'op': 'goal', 'goal': [i*.01, 2., 0.]}, ttl=1.))
        print(json.dumps(answers), flush=True)
asyncio.run(run())
'''
    async def run():
        producer = Component()
        received = []
        async def apply(envelope):
            received.append(envelope.value)
            return dict(accepted=True, sequence=len(received))
        sink = CommandSink(producer, 'command', apply, fallback=None, safe=lambda _: None, max_ttl=2.)
        name = 'json_'+uuid.uuid4().hex
        server = CommandService(name, sink, transport={'domain_id': 187})
        async with Runtime(server):
            process = await asyncio.create_subprocess_exec(
                os.environ.get('RSIM_TEST_CLIENT_PYTHON', sys.executable), '-c', code, name,
                stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.PIPE)
            try:
                stdout, stderr = await asyncio.wait_for(process.communicate(), 25)
                assert process.returncode == 0, stderr.decode()
                assert len(json.loads(stdout)) == 20
                assert received[-1] == dict(op='goal', goal=[.19, 2., 0.])
            finally:
                if process.returncode is None:
                    process.kill()
                    await process.wait()
    asyncio.run(run())
