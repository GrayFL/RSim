"""Small JSON command/feedback service; no shared paths or array descriptors.

Commands have an acceptance deadline. Long operations return a job identifier
and report completion on feedback Signals; they must not block the RPC loop.
"""
import json
import time

from rsim.core.commands import CommandEnvelope, CommandRejected
from rsim.core.signal import as_signal
from .service import RPCServer, RemoteError
from .locks import acquire_device


def json_value(value):
    """Copy plain JSON values and reject non-finite or executable payloads."""
    encoded = json.dumps(value, allow_nan=False, separators=(',', ':'))
    if len(encoded.encode('utf-8')) > 48_000:
        raise ValueError('command/feedback payload exceeds 48 KB')
    return json.loads(encoded)


class CommandService(RPCServer):
    """Serialize remote requests through one explicitly owned CommandSink.

    Each client has its own replay cursor. The service owns the target sink,
    so distinct UI clients can issue stop/goal operations without masquerading
    as the previous client's controller. Arbitration of *velocity* remains at
    the chassis CommandMux, outside this administrative command protocol.
    """
    def __init__(self, name, sink, *, outputs=None, transport=None, interface='json-commands-v1'):
        super().__init__(name, sink.producer, transport=transport)
        self.sink, self.interface = sink, interface
        self.feedback = {key: as_signal(value) for key, value in (outputs or {}).items()}
        self.inputs = tuple(self.feedback.values())
        self.command_targets = (sink,)
        self.lease = None

    async def open(self):
        self.lease = acquire_device('json-command-service:'+self.bus.config.backend+':'+
                                   str(self.bus.config.domain_id)+':'+self.prefix)
        self.cursors, self.sequence, self.telemetry_sequence = {}, 0, 0
        await super().open()
        self.task('json-feedback', self.publish_feedback, hz=10)

    async def close(self):
        try:
            if hasattr(self, 'subscription'):
                await super().close()
        finally:
            if self.lease is not None:
                self.lease.close()
                self.lease = None

    async def handle(self, request):
        if request.get('op') == 'describe':
            return dict(interface=self.interface, outputs=list(self.feedback),
                        max_ttl=self.sink.guard.max_ttl_ns / 1e9)
        session, sequence = request.get('session'), request.get('sequence')
        deadline = request.get('deadline_ns')
        now = time.monotonic_ns()
        if (request.get('op') != 'command' or not isinstance(session, str)
                or not 1 <= len(session) <= 128 or type(sequence) is not int
                or sequence <= self.cursors.get(session, 0)
                or type(deadline) is not int
                or not 0 < deadline-now <= self.sink.guard.max_ttl_ns):
            raise RemoteError('invalid, replayed or expired command request')
        if session not in self.cursors and len(self.cursors) >= 1024:
            raise RemoteError('command session history full; restart provider')
        value = json_value(request['value'])
        self.cursors[session] = sequence
        self.sequence += 1
        envelope = CommandEnvelope(value, self.prefix, self.generation, self.sequence, deadline)
        try:
            result = await self.sink.set(envelope, _writer=self)
        except CommandRejected as exc:
            raise RemoteError(str(exc), reason=exc.reason) from exc
        return json_value(result)

    async def publish_feedback(self):
        samples = {}
        now = time.time_ns()
        for name, source in self.feedback.items():
            if source.frames:
                frame = source.frames[-1]
                samples[name] = dict(sequence=frame.sequence, data=json_value(frame.data),
                    stamp_ns=frame.stamp_ns, clock=frame.clock,
                    age_ns=max(0, now-frame.received_ns))
        self.telemetry_sequence += 1
        packet = dict(generation=self.generation, sequence=self.telemetry_sequence, samples=samples)
        self.telemetry.publish(json.dumps(packet, allow_nan=False, separators=(',', ':')))
