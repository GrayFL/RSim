"""Execute one local argv recipe, with no SSH or implicit dependency startup."""

import argparse
import os
from pathlib import Path
import re
import shlex
from string import Template

from ..drivers.configuration import read_config, require_keys


ROOT = Path(__file__).resolve().parents[2]


def resolve_command(path, command="main", arguments=(), *, environ=None):
    path = Path(path).expanduser().resolve()
    config = read_config(path)
    require_keys(config, ("schema_version", "environment", "commands"), "launch")
    if type(config.get("schema_version", 1)) is not int or config.get("schema_version", 1) != 1:
        raise ValueError("unsupported launch schema_version")
    environment = dict(os.environ if environ is None else environ)
    variables = {**environment, "RSIM_ROOT": str(ROOT), "CONFIG_DIR": str(path.parent)}

    def expand(value):
        if not isinstance(value, str) or "\0" in value:
            raise ValueError("launch environment and argv values must be strings without NUL")
        try:
            return Template(value).substitute(variables)
        except (KeyError, ValueError) as error:
            raise ValueError(f"invalid launch substitution in {value!r}: {error}") from error

    configured = config.get("environment", {})
    if not isinstance(configured, dict):
        raise ValueError("launch environment must be a mapping")
    # Each value sees the inherited environment and the two path variables.
    # Sibling settings do not depend on YAML key order.
    for name, value in configured.items():
        if not isinstance(name, str) or not re.fullmatch(r"[A-Za-z_][A-Za-z_0-9]*", name):
            raise ValueError(f"invalid environment name: {name!r}")
        environment[name] = expand(value)
    variables.update(environment)
    variables.update(RSIM_ROOT=str(ROOT), CONFIG_DIR=str(path.parent))
    commands = config.get("commands")
    if not isinstance(commands, dict) or not commands:
        raise ValueError("launch commands must be a nonempty mapping of argv lists")
    for name, argv in commands.items():
        if not isinstance(name, str) or not isinstance(argv, list) or not argv:
            raise ValueError("each launch command must be a named nonempty argv list")
        if any(not isinstance(value, str) or "\0" in value for value in argv) or not argv[0]:
            raise ValueError(f"invalid argv for launch command {name!r}")
    if command not in commands:
        raise ValueError(f"launch command {command!r} missing from {path}")
    argv = [expand(value) for value in commands[command]] + list(arguments)
    if not argv[0]:
        raise ValueError("launch executable must not be empty")
    return argv, environment


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True)
    parser.add_argument("--command", default="main")
    parser.add_argument("--plan", action="store_true")
    parser.add_argument("arguments", nargs=argparse.REMAINDER)
    args = parser.parse_args()
    arguments = args.arguments[1:] if args.arguments[:1] == ["--"] else args.arguments
    try:
        argv, environment = resolve_command(args.config, args.command, arguments)
    except (ValueError, TypeError, OSError) as error:
        parser.error(str(error))
    if args.plan:
        print(shlex.join(argv))
        return
    os.chdir(ROOT)
    os.execvpe(argv[0], argv, environment)


if __name__ == "__main__":
    main()
