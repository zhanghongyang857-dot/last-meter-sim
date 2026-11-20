#!/usr/bin/env bash
# One-time setup on a new machine: Python environment, robot model, Webots runtime files, textures, world.
set -eu
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"
[ -x .venv/bin/python ] || { uv venv --python 3.14 .venv && uv pip install --python .venv/bin/python numpy scipy opencv-python matplotlib; }
tools/fetch_protos.sh
# Webots must run the controllers with this project's Python (written locally, not committed)
for c in agv referee; do printf '[python]\nCOMMAND = %s\n' "$ROOT/.venv/bin/python" > "controllers/$c/runtime.ini"; done
.venv/bin/python tools/make_tags.py
.venv/bin/python tools/make_world.py
[ -d .webots-batch/Webots.app ] || tools/make_silent_webots.sh
echo "setup done; try: LM_MODE=smoke LM_QUIT_AFTER=8 tools/run_batch.sh"
