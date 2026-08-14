#!/usr/bin/env bash
set -eo pipefail

baseline_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
set -u
cd "$baseline_root"

python3 -m perception.kele_detect \
  --weights "${SUPERMARKET_BASELINE_WEIGHTS:-$baseline_root/weights/supermarket_9class_final.pt}" \
  --device "${SUPERMARKET_DETECTOR_DEVICE:-auto}" \
  --confidence "${SUPERMARKET_DETECTOR_CONFIDENCE:-0.25}" &
detector_pid=$!

cleanup() {
  kill "$detector_pid" 2>/dev/null || true
  wait "$detector_pid" 2>/dev/null || true
}
trap cleanup EXIT

# R1 deliberately starts the search/lock-only controller.  The legacy
# client_task_1.py contains grasp phases and must not run in this stage.
python3 random_target_search.py
