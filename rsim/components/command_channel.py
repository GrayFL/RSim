"""Local command inlet for a CommandMux; never renew an input's deadline."""
import time
import asyncio

from rsim.core import Component, CommandSink, VelocityCommand, Connect, CommandRejected


class CommandChannel(Component):
    def __init__(self, *, max_ttl=.5, wait_for_delivery=True):
        super().__init__()
        self.output = self.signal('output', history=1, clock='host:monotonic')
        # Expiry simply removes this candidate. Publishing a fresh zero on
        # every expiry would extend the high-priority channel's ownership.
        self.command = CommandSink(self, 'command', self.apply, max_ttl=max_ttl,
                                  fallback=VelocityCommand(), safe=lambda _: None, hz=500)
        self.pending = None
        self.wait_for_delivery = wait_for_delivery

    async def apply(self, envelope):
        if not self._runtime.accepting:
            # Runtime has already invoked the final owner's fallback. Its
            # forwarding tasks are stopped, so shutdown must not queue work.
            return dict(accepted=True, selected=False)
        await self.output.publish(envelope, stamp_ns=time.monotonic_ns(), clock='host:monotonic')
        if not self.wait_for_delivery:
            return dict(accepted=True, stage='queued')
        future = asyncio.get_running_loop().create_future()
        self.pending = self.output.frames[-1].sequence, future
        try:
            return await asyncio.wait_for(future, max(.001, (envelope.deadline_ns-time.monotonic_ns())/1e9))
        except TimeoutError as exc:
            raise CommandRejected('mux delivery expired', reason='expired') from exc
        finally:
            self.pending = None

    def acknowledge(self, sequence, *, selected, error=None):
        if self.pending is not None:
            expected, future = self.pending
            if sequence >= expected and not future.done():
                if error is not None:
                    future.set_exception(error)
                else:
                    future.set_result(dict(accepted=True, selected=selected))


class MuxConnection(Connect):
    """Return an idle actuator to its own fallback without renewing zero leases."""
    def __init__(self, mux, sink, channels):
        self.mux, self.channels = mux, channels
        super().__init__(mux.output, sink, hz=500)

    async def forward(self):
        seen, selected = dict(self.mux._seen), self.mux.selected
        error = None
        if self.mux.selected is None:
            await self.sink._safe()
        elif self.source.frames:
            frame = self.source.frames[-1]
            if frame.sequence > self.previous:
                self.previous = frame.sequence
                try:
                    await self.sink.set(frame.data, _writer=self)
                except CommandRejected as exc:
                    error = exc
                    await self.sink._safe()
        for name, channel in self.channels.items():
            channel.acknowledge(seen.get(name, 0), selected=name == selected,
                                error=error if name == selected else None)
