"""Connection-only navigation API; imports no ROS, planner or hardware driver."""
from rsim.devices.command import CommandDevice


class NavigationDevice(CommandDevice):
    def __init__(self, name='navigation2d', *, transport=None):
        super().__init__(name, transport=transport, outputs=('status', 'pose', 'path', 'trajectory', 'results'))

    async def open(self):
        from graphmap.pose import Pose
        self.pose_type = Pose
        await super().open()

    def decode_feedback(self, name, value):
        return self.pose_type(**value) if name == 'pose' else value

    async def goal(self, x, y, yaw=None, *, frame_id):
        return await self.send(dict(op='goal', goal=[x, y] if yaw is None else [x, y, yaw], frame_id=frame_id))

    async def preview(self):
        return await self.execute({'op': 'preview'})

    async def start(self):
        return await self.send({'op': 'start'})

    async def pause(self):
        return await self.send({'op': 'pause'})

    async def resume(self):
        return await self.send({'op': 'resume'})

    async def cancel(self):
        return await self.send({'op': 'cancel'})

    async def end(self):
        return await self.send({'op': 'end'})
