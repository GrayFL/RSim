#!/usr/bin/env bash
launch_entry=$(realpath -- "${BASH_SOURCE[0]}")
source "$(dirname -- "$launch_entry")/../_launch.sh"
launch_help() {
    echo 'Default: pygame window with zero-only output. Add --live for manual movement.'
    echo 'One-shot CLI: run command status | run command move 0 | run command rotate --deg 0'
    echo 'Other arguments pass through to keyboard_control (e.g. --input terminal).'
}
launch_config_command() {
    if [[ ${1:-} == command ]]; then
        shift
        launch_recipe command "$@"
    else
        local options=() dry_run=1 arg
        for arg in "$@"; do
            if [[ $arg == --live ]]; then dry_run=0; else options+=("$arg"); fi
        done
        [[ $dry_run == 0 ]] || options+=(--dry-run)
        launch_recipe main "${options[@]}"
    fi
}
launch_main remote "$@"
