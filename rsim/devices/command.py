"""Connection-only JSON CommandSink client, including cross-host clock bounds."""
import asyncio
import json
import time
import uuid

from rsim.core.commands import CommandSink, CommandRejected
from rsim.runtime.command_service import json_value
from rsim.runtime.service import RPCClient, RemoteError


class CommandDevice(RPCClient):
    def __init__(self, name, *, outputs=('status',), transport=None,
                 interface='json-commands-v1', max_ttl=2.):
        super().__init__(name, transport=transport)
        self.interface = interface
        self.feedback = {name: self.signal(name, history=32) for name in outputs}
        for name, port in self.feedback.items():
            if hasattr(self, name):
                raise ValueError('feedback name conflicts with device attribute: '+name)
            setattr(self, name, port)
        self.command = CommandSink(self, 'command', self._send, max_ttl=max_ttl,
                                  fallback=None, safe=lambda _: None)

    async def open(self):
        self.session, self.sequence = uuid.uuid4().hex, 0
        self.generation, self.clock_sample_ns, self.offset = None, 0, 0
        self.feedback_sequences = {}
        await super().open()
        async with asyncio.timeout(15):
            while self.generation is None:
                try:
                    await self.synchronize()
                except TimeoutError:
                    await asyncio.sleep(.05)
        info = await self.request(dict(op='describe', generation=self.generation))
        if (info['interface'] != self.interface or not set(self.feedback) <= set(info['outputs'])
                or self.command.guard.max_ttl_ns > round(info['max_ttl'] * 1e9)):
            raise RemoteError('command service interface/ports/TTL differ from this device')
        self.task('command-clock', self.synchronize, hz=1)
        self.task('command-feedback', self.receive_feedback, hz=100)

    async def synchronize(self):
        sent = time.monotonic_ns()
        result = await self.request({'op': 'hello'}, timeout=.5)
        received = time.monotonic_ns()
        if self.generation is not None and self.generation != result['generation']:
            raise RemoteError('provider restarted; reconnect explicitly')
        if received-sent > 50_000_000:
            if not self.clock_sample_ns or received-self.clock_sample_ns > 3_000_000_000:
                raise TimeoutError('no sufficiently fresh provider clock sample')
            return
        self.generation = result['generation']
        self.offset = result['server_ns']-received
        self.clock_sample_ns = received

    async def _send(self, envelope):
        if envelope.source_bound is not None:
            raise CommandRejected('JSON commands do not carry simulation source bounds')
        if time.monotonic_ns()-self.clock_sample_ns > 3_000_000_000:
            raise CommandRejected('provider clock bound expired')
        try:
            value = json_value(envelope.value)
        except (ValueError, TypeError) as exc:
            raise CommandRejected(str(exc)) from exc
        self.sequence += 1
        try:
            return await self.request(dict(op='command', generation=self.generation,
                session=self.session, sequence=self.sequence,
                deadline_ns=envelope.deadline_ns+self.offset, value=value),
                timeout=max(.001, (envelope.deadline_ns-time.monotonic_ns())/1e9))
        except (RemoteError, TimeoutError) as exc:
            raise CommandRejected(str(exc) or 'command acknowledgement expired') from exc

    async def send(self, value, *, ttl=1.):
        if isinstance(value, str):
            value = json.loads(value)
        return await self.command.set(json_value(value), ttl=ttl)

    async def execute(self, value, *, timeout=120.):
        """Await an acknowledged operation's result; a timeout does not cancel it."""
        result = await self.send(value)
        if 'job' not in result:
            return result
        async with asyncio.timeout(timeout):
            while True:
                current = await self.send({'op': 'result', 'job': result['job']})
                if current['done']:
                    return current
                await asyncio.sleep(.1)

    async def receive_feedback(self):
        while self.states:
            packet = json.loads(self.states.popleft())
            if packet['generation'] != self.generation:
                raise RemoteError('provider restarted; reconnect explicitly')
            for name, sample in packet['samples'].items():
                if name not in self.feedback or sample['sequence'] <= self.feedback_sequences.get(name, 0):
                    continue
                self.feedback_sequences[name] = sample['sequence']
                clock = sample['clock']
                if clock != 'ros:system':
                    clock = 'provider:'+self.generation+':'+str(clock)
                await self.feedback[name].publish(self.decode_feedback(name, sample['data']), stamp_ns=sample['stamp_ns'],
                    clock=clock, received_ns=time.time_ns()-sample['age_ns'])

    def decode_feedback(self, name, value):
        return value
