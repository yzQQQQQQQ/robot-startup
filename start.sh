#!/usr/bin/env bash
set -e
root="$(cd -- "$(dirname -- "$0")" && pwd)"
role="$(cat "$root/.startup_board")"
profile="$root/robot-startup/profiles/$role.local.json"
runner=(bash "$root/robot-startup/start_robot.sh" --profile "$profile")
arm=()
if [[ "$role" == orin ]]; then arm=(--arm real); fi
case "${1:-start}" in
    start) exec "${runner[@]}" start --prepare-can "${arm[@]}" ;;
    plan|status) exec "${runner[@]}" "$1" "${arm[@]}" ;;
    cameras)
        [[ "$role" == orin ]] || { echo 'Run cameras on Orin.' >&2; exit 2; }
        exec "${runner[@]}" start
        ;;
    *) echo 'Usage: bash ~/LSJQR/start.sh [start|status|plan|cameras]' >&2; exit 2 ;;
esac
