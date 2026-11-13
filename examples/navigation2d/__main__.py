"""Start only navigation; hardware, odometry, map and chassis services are external."""
import argparse
import asyncio
from dataclasses import asdict, replace
import json
import signal

from .config import Recipe


async def run(recipe, duration=None):
    from .session import Session
    stop = asyncio.Event()
    loop = asyncio.get_running_loop()
    for sig in (signal.SIGINT, signal.SIGTERM):
        loop.add_signal_handler(sig, stop.set)
    try:
        async with Session(recipe) as session:
            print(json.dumps(dict(ready=True, directory=str(session.directory),
                                  command_service=recipe.command_service)), flush=True)
            waiting = asyncio.create_task(stop.wait())
            try:
                done, _ = await asyncio.wait((waiting, session.monitor), timeout=duration,
                                             return_when=asyncio.FIRST_COMPLETED)
                if session.monitor in done:
                    session.monitor.result()
            finally:
                waiting.cancel()
                await asyncio.gather(waiting, return_exceptions=True)
    finally:
        for sig in (signal.SIGINT, signal.SIGTERM):
            loop.remove_signal_handler(sig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', required=True)
    parser.add_argument('--rviz', action=argparse.BooleanOptionalAction, default=None)
    parser.add_argument('--duration', type=float)
    parser.add_argument('--check', action='store_true')
    args = parser.parse_args()
    if args.duration is not None:
        from rsim.drivers.configuration import positive
        positive(args.duration, 'duration')
    recipe = Recipe.from_config(args.config)
    if args.rviz is not None:
        recipe = replace(recipe, rviz=dict(recipe.rviz, enabled=args.rviz))
    if args.check:
        print(json.dumps(asdict(recipe), indent=2))
    else:
        asyncio.run(run(recipe, args.duration))


if __name__ == '__main__':
    main()
