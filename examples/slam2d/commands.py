"""RSim operations around RTAB's native services and exported map snapshots."""
import asyncio
from collections import OrderedDict
import json
from pathlib import Path
import shutil
import time
import uuid

from rsim.core import Component, CommandSink, CommandRejected

from .config import database_info
from .native import save_grid


class SlamCommands(Component):
    def __init__(self, boundary, directory):
        super().__init__(boundary)
        self.boundary, self.directory = boundary, Path(directory)
        self.commands = self.signal('commands', history=32, clock='host:monotonic')
        self.command = CommandSink(self, 'command', self.apply, fallback=None,
                                  safe=lambda _: None, max_ttl=2.)
        self.jobs = OrderedDict()
        self.worker = None
        self.clients = {}

    async def apply(self, envelope):
        value = envelope.value
        if not isinstance(value, dict) or not isinstance(value.get('op'), str):
            raise CommandRejected('expected a JSON object with op')
        operation = value['op']
        if operation == 'result':
            if set(value) != {'op', 'job'} or value['job'] not in self.jobs:
                raise CommandRejected('unknown job')
            return dict(self.jobs[value['job']])
        if set(value) != {'op'}:
            raise CommandRejected('operation accepts only op; snapshots stay in the session directory')
        if operation == 'status':
            return dict(self.boundary.last_status or {}, jobs=list(self.jobs.values()))
        if operation not in ('save', 'pause', 'resume', 'mapping', 'localization'):
            raise CommandRejected('unknown SLAM operation')
        if self.boundary.backend is None:
            raise CommandRejected('odometry mode has no SLAM backend')
        if self.worker is not None and not self.worker.done():
            raise CommandRejected('another SLAM operation is running')
        if operation == 'save' and self.boundary.last_grid is None:
            raise CommandRejected('map is not ready to save')
        if (operation == 'mapping' and self.boundary.recipe.resume
                and not self.boundary.resume_connected):
            raise CommandRejected('resume must first match and connect to the saved map')
        job = uuid.uuid4().hex
        self.jobs[job] = dict(job=job, op=operation, state='running', done=False)
        while len(self.jobs) > 32:
            self.jobs.popitem(last=False)
        self.worker = asyncio.create_task(self.perform(job), name='rsim:slam-operation')
        return dict(accepted=True, job=job)

    async def native(self, service):
        from std_srvs.srv import Empty
        client = self.clients.get(service)
        if client is None:
            client = self.boundary.ros.node.create_client(
                Empty, self.boundary.recipe.prefix+'/rtabmap/'+service)
            self.clients[service] = client
        async with asyncio.timeout(120):
            while not client.service_is_ready():
                await asyncio.sleep(.05)
            future = client.call_async(Empty.Request())
            try:
                while not future.done():
                    await asyncio.sleep(.02)
                future.result()
            finally:
                if not future.done():
                    # No automatic retry: the server may already have applied it.
                    client.remove_pending_request(future)

    async def perform(self, job):
        result = self.jobs[job]
        op, boundary = result['op'], self.boundary
        boundary.maintenance = True
        try:
            if op == 'save':
                snapshot = self.directory/'snapshots'/job
                snapshot.mkdir(parents=True, exist_ok=False)
                paused = boundary.paused
                await self.native('pause')
                boundary.paused = True
                # The native backup flushes memory before copying, then reloads
                # RTAB. Copying the open SQLite file alone loses unsaved nodes.
                grid = boundary.last_grid
                backup = self.directory/'rtabmap.db.back'
                before = backup.stat().st_mtime_ns if backup.exists() else None
                await self.native('backup')
                if not backup.exists() or backup.stat().st_mtime_ns == before:
                    raise RuntimeError('native backup did not produce a fresh database')
                await asyncio.to_thread(shutil.copyfile, backup, snapshot/'rtabmap.db')
                info = await asyncio.to_thread(database_info, snapshot/'rtabmap.db')
                await asyncio.to_thread(save_grid, snapshot, grid)
                result.update(directory=str(snapshot), database=str(snapshot/'rtabmap.db'),
                              map=str(snapshot/'map.yaml'), database_info=info)
                if not paused:
                    await self.native('resume')
                    boundary.paused = False
            else:
                service = dict(mapping='set_mode_mapping', localization='set_mode_localization').get(op, op)
                await self.native(service)
                if op in ('pause', 'resume'):
                    boundary.paused = op == 'pause'
                else:
                    boundary.mapping_enabled = op == 'mapping'
            result.update(state='completed', done=True)
        except asyncio.CancelledError:
            result.update(state='interrupted', done=True, error='provider stopped; native completion may be unknown')
            raise
        except Exception as exc:
            result.update(state='failed', done=True, error=f'{type(exc).__name__}: {exc}')
        finally:
            boundary.maintenance = False
            boundary.backend_grace = time.monotonic()+boundary.recipe.backend_timeout
            (self.directory/'commands.json').write_text(json.dumps(list(self.jobs.values()), indent=2)+'\n')
            await self.commands.publish(dict(result), stamp_ns=time.monotonic_ns(), clock='host:monotonic')

    async def close(self):
        if self.worker is not None and not self.worker.done():
            self.worker.cancel()
            await asyncio.gather(self.worker, return_exceptions=True)
        for client in self.clients.values():
            self.boundary.ros.node.destroy_client(client)
        self.clients.clear()
