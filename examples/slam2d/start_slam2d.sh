#!/usr/bin/env bash
launch_entry=$(realpath -- "${BASH_SOURCE[0]}")
source "$(dirname -- "$launch_entry")/../_launch.sh"
launch_help() { echo '2D algorithms only. Forward --mode odometry|mapping|localization and other CLI arguments.'; }
launch_main slam2d "$@"
