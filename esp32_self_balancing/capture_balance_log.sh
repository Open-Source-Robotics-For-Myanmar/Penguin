#!/usr/bin/env bash
set -euo pipefail

project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
log_dir="${HOME}/Desktop/balancing_log"
timestamp="$(date '+%Y%m%d_%H%M%S')"
log_file="${log_dir}/balance_${timestamp}.log"
monitor_args=()

if ! command -v pio >/dev/null 2>&1; then
  printf 'PlatformIO CLI (pio) was not found in PATH.\n' >&2
  exit 1
fi

if [[ $# -gt 1 ]]; then
  printf 'Usage: %s [serial-port]\n' "$0" >&2
  exit 2
elif [[ $# -eq 1 ]]; then
  monitor_args=(--port "$1")
elif [[ -e /dev/penguin_bot ]]; then
  monitor_args=(--port /dev/penguin_bot)
fi

mkdir -p "$log_dir"
printf 'Opening the serial monitor may reset or disarm the robot.\n'
printf 'Secure and disarm the robot before continuing.\n'
read -r -p 'Type YES to continue: ' confirmation
if [[ "$confirmation" != "YES" ]]; then
  printf 'Cancelled; no serial port was opened.\n'
  exit 1
fi

printf 'Saving serial output to %s\n' "$log_file"
printf 'Press Ctrl+C to stop recording.\n'

pio device monitor \
  --project-dir "$project_dir" \
  "${monitor_args[@]}" \
  --baud 115200 \
  --filter default \
  --filter time | tee "$log_file"
