#!/usr/bin/env bash
set -eo pipefail

baseline_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
set -u
cd "$baseline_root"

supervisor_config="${SUPERMARKET_SUPERVISOR_CONFIG:-$baseline_root/config/base_command_supervisor.yaml}"
navigation_config="${SUPERMARKET_NAVIGATION_CONFIG:-$baseline_root/config/m2_navigation.yaml}"
supervisor_log="${SUPERMARKET_SUPERVISOR_LOG:-/tmp/m2_cmd_vel_trace.jsonl}"

python3 -m ros_nodes.base_command_supervisor \
  --ros-args --params-file "$supervisor_config" \
  -p "log_path:=$supervisor_log" &
supervisor_pid=$!

python3 -m ros_nodes.path_follower_node \
  --ros-args --params-file "$navigation_config" &
navigator_pid=$!

cleanup_started=0
cleanup() {
  if [[ "$cleanup_started" -eq 1 ]]; then
    return
  fi
  cleanup_started=1
  kill -TERM "$navigator_pid" 2>/dev/null || true
  wait "$navigator_pid" 2>/dev/null || true
  sleep "${SUPERMARKET_SUPERVISOR_TTL_GRACE_SEC:-0.35}"
  kill -TERM "$supervisor_pid" 2>/dev/null || true
  wait "$supervisor_pid" 2>/dev/null || true
}
trap cleanup EXIT

set +e
wait -n "$navigator_pid" "$supervisor_pid"
exit_status=$?
set -e
exit "$exit_status"
