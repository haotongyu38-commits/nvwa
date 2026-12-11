#!/usr/bin/env bash
# One command: record a diagnostic trace from the live run, then report where
# the blocks die. Ctrl-C the camera and the analysis runs by itself.
set -eo pipefail
cd "$(dirname "$0")/.."
trace="${1:-/tmp/b129_trace.jsonl}"
rm -f "$trace"
echo "[B129 diag] recording to $trace -- Ctrl-C the camera when done"
B129_TRACE="$trace" bash scripts/b123.sh run
echo
echo "[B129 diag] run ended, analysing"
python3 scripts/b129_diagnose.py "$trace"
