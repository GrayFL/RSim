#!/usr/bin/env bash
launch_entry=$(realpath -- "${BASH_SOURCE[0]}")
source "$(dirname -- "$launch_entry")/../_launch.sh"
launch_help() { echo 'Topic-only controller service on this host. Hardware must be started separately.'; }
launch_main chassis "$@"
