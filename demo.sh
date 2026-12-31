#!/usr/bin/env bash
# Builds everything, runs one random room and draws output/demo.gif.
# Usage: ./demo.sh [seed]
source "$(dirname "$0")/tools/setup.sh"
SEED="${1:-12}"
build_core
mkdir -p "$ROOT/output"
STATUS=0
"$BUILD/demo" "$SEED" "$ROOT/output/recording.txt" || STATUS=$?
if [ "$STATUS" -eq 1 ]; then exit 1; fi  # 1 = error, 2 = the goal was not reached
"$VENV/bin/python" "$ROOT/tools/make_gif.py" "$ROOT/output/recording.txt" "$ROOT/output/demo.gif"
exit "$STATUS"
