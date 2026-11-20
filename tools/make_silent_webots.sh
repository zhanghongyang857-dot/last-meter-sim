#!/usr/bin/env bash
# Clone /Applications/Webots.app (APFS copy-on-write, no extra space) into .webots-batch/ and mark
# it LSBackgroundOnly so headless batch runs never open a window or Dock icon.
set -eu
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
rm -rf "$ROOT/.webots-batch/Webots.app"
mkdir -p "$ROOT/.webots-batch"
cp -cR /Applications/Webots.app "$ROOT/.webots-batch/"
/usr/libexec/PlistBuddy -c "Add :LSBackgroundOnly bool true" "$ROOT/.webots-batch/Webots.app/Contents/Info.plist"
echo "silent Webots ready in $ROOT/.webots-batch"
