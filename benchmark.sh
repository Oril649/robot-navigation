#!/usr/bin/env bash
# Repeats the measurements in the README: 200 rooms that were never used for tuning,
# with three ways of knowing the position. Takes several minutes.
source "$(dirname "$0")/tools/setup.sh"
build_core
mkdir -p "$ROOT/output"
"$BUILD/benchmark" 1000 200 "$ROOT/output/benchmark.csv"
"$VENV/bin/python" "$ROOT/tools/summarize.py" "$ROOT/output/benchmark.csv"
