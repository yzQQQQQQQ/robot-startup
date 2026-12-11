#!/usr/bin/env bash
set -e
root="$(cd -- "$(dirname -- "$0")" && pwd)"
exec /usr/bin/python3 "$root/robot_startup.py" "$@"
