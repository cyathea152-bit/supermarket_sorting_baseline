#!/usr/bin/env bash
set -eo pipefail

baseline_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
set -u
cd "$baseline_root"

supervisor_config="${SUPERMARKET_SUPERVISOR_CONFIG:-$baseline_root/config/base_command_supervisor.yaml}"
supervisor_log="${SUPERMARKET_SUPERVISOR_LOG:-/tmp/m1_cmd_vel_trace.jsonl}"

python3 -m ros_nodes.base_command_supervisor \
  --ros-args \
  --params-file "$supervisor_config" \
  -p "log_path:=$supervisor_log" &
supervisor_pid=$!

python3 -m perception.kele_detect \
  --weights "${SUPERMARKET_BASELINE_WEIGHTS:-$baseline_root/weights/kele.pt}" \
  --device "${SUPERMARKET_DETECTOR_DEVICE:-auto}" &
detector_pid=$!

python3 client_task_1.py &
controller_pid=$!

cleanup_started=0
cleanup() {
  if [[ "$cleanup_started" -eq 1 ]]; then
    return
  fi
  cleanup_started=1

  # Stop every upper command source first. The supervisor remains alive long
  # enough to enforce TTL zero, and is always the last process stopped.
  kill -TERM "$controller_pid" 2>/dev/null || true
  wait "$controller_pid" 2>/dev/null || true
  kill -TERM "$detector_pid" 2>/dev/null || true
  wait "$detector_pid" 2>/dev/null || true
  sleep "${SUPERMARKET_SUPERVISOR_TTL_GRACE_SEC:-0.35}"
  kill -TERM "$supervisor_pid" 2>/dev/null || true
  wait "$supervisor_pid" 2>/dev/null || true
}
trap cleanup EXIT

set +e
wait -n "$controller_pid" "$detector_pid" "$supervisor_pid"
exit_status=$?
set -e

if ! kill -0 "$supervisor_pid" 2>/dev/null; then
  echo "BaseCommandSupervisor exited; stopping upper command sources." >&2
fi

exit "$exit_status"
