#!/usr/bin/env bash
# One-command live demo (no RTX / Isaac Sim needed):
# a real-time 3D preview window driven by a UDP pose stream.
#   ./vr_lab/demo_live.sh [seconds]
set -e
cd "$(dirname "$0")/.."
if [ -x ".venv/bin/python" ]; then PY=".venv/bin/python"; else PY="${PYTHON:-python3}"; fi
DUR="${1:-30}"
"$PY" vr_lab/preview_pose.py --live --reach --focus &
PREVIEW_PID=$!
sleep 1.5
"$PY" vr_lab/send_pose.py --duration "$DUR" --rate 60
kill "$PREVIEW_PID" 2>/dev/null || true