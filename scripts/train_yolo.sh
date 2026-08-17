#!/usr/bin/env bash
set -euo pipefail

baseline_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$baseline_root"

python3 tools/train_yolo.py "$@"
