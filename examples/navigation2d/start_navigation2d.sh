#!/usr/bin/env bash
launch_entry=$(realpath -- "${BASH_SOURCE[0]}")
source "$(dirname -- "$launch_entry")/../_launch.sh"
launch_help() { echo 'Independent navigation over existing sources. Forward --rviz or --no-rviz as needed.'; }
launch_main navigation2d "$@"
