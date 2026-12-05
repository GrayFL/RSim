#!/usr/bin/env bash
launch_entry=$(realpath -- "${BASH_SOURCE[0]}")
source "$(dirname -- "$launch_entry")/../_launch.sh"
launch_help() { echo 'Local 3D lidar recipe; append native --ros-args as needed.'; }
launch_main lidar "$@"
