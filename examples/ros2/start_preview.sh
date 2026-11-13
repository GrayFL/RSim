#!/usr/bin/env bash
launch_entry=$(realpath -- "${BASH_SOURCE[0]}")
source "$(dirname -- "$launch_entry")/../_launch.sh"
launch_help() { echo 'Local bounded point-cloud preview only. Subscribes existing hardware topics.'; }
launch_main preview "$@"
