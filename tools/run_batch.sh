#!/usr/bin/env bash
# Run a world headless and wait for the referee to quit it.
# Usage: LM_MODE=smoke LM_QUIT_AFTER=8 tools/run_batch.sh [world] [wall-clock timeout s]
set -u
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
WORLD="${1:-$ROOT/worlds/delivery_arena.wbt}"
LIMIT="${2:-300}"
# Prefer a local copy marked LSBackgroundOnly (no window, no Dock icon); see tools/make_silent_webots.sh.
APP=/Applications/Webots.app
[ -d "$ROOT/.webots-batch/Webots.app" ] && APP="$ROOT/.webots-batch/Webots.app"
WEBOTS="$APP/Contents/MacOS/webots"
export QT_PLUGIN_PATH="$APP/Contents/lib/webots/qt/plugins"
export QT_QPA_PLATFORM_PLUGIN_PATH=$QT_PLUGIN_PATH/platforms
export QT_MAC_DISABLE_FOREGROUND_APPLICATION_TRANSFORM=1   # Qt must not turn the silent copy into a Dock app
RENDER_FLAG=--no-rendering
[ "${LM_RENDER:-0}" = "1" ] && RENDER_FLAG=""        # needed for movie recording
# A Webots killed on timeout leaves /tmp/webots/$USER/<port>; the next instance then hangs at start-up.
# Clear it when no other Webots is running.
# Parallel runs set LM_KEEP_TMP=1: a clean-up here could remove the folder of an instance that is just starting.
[ "${LM_KEEP_TMP:-0}" = "1" ] || pgrep -f "MacOS/webots" >/dev/null || rm -rf "/tmp/webots/$USER"
"$WEBOTS" --batch --mode=fast $RENDER_FLAG --minimize --stdout --stderr "$WORLD" &
PID=$!
for ((i = 0; i < LIMIT; i++)); do
  kill -0 "$PID" 2>/dev/null || { wait "$PID"; exit $?; }
  sleep 1
done
echo "run_batch: timeout after ${LIMIT}s, killing Webots" >&2
kill -9 "$PID" 2>/dev/null
sleep 1
pgrep -f "MacOS/webots" >/dev/null || rm -rf "/tmp/webots/$USER"
exit 124
