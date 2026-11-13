#!/usr/bin/env bash
launch_entry=$(realpath -- "${BASH_SOURCE[0]}")
source "$(dirname -- "$launch_entry")/../_launch.sh"
launch_group=1
LAUNCH_WINDOWS=(stm32 imu bluesea)
launch_help() { echo 'Local native ROS2 hardware only. Select windows: start [stm32 imu bluesea].'; }
launch_main hardware "$@"
