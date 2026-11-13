#!/usr/bin/env bash
launch_entry=$(realpath -- "${BASH_SOURCE[0]}")
source "$(dirname -- "$launch_entry")/../_launch.sh"
launch_help() {
    echo 'Expose existing ROS2 topics as same-host rsim.devices.ROS2Topic providers.'
    echo 'Arguments pass to examples.ros2.relays; no hardware is started.'
}
launch_main relays "$@"
