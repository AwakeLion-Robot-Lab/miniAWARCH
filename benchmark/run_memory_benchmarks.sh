#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT="${REPO_ROOT:-/work}"
export REPO_ROOT

exec python3 "$REPO_ROOT/benchmark/run_memory_benchmarks.py" "$@"
