#!/usr/bin/env bash
launch_entry=$(realpath -- "${BASH_SOURCE[0]}")
source "$(dirname -- "$launch_entry")/../_launch.sh"
launch_help() { echo 'Mapping algorithms only; camera/lidar/IMU publishers must already exist.'; }
launch_main mapping "$@"
