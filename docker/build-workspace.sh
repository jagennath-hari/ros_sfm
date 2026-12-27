#!/usr/bin/env bash
set -euo pipefail
jobs="${BUILD_JOBS:-auto}"
if [[ "$jobs" == auto ]]; then jobs="$(nproc)"; fi
if [[ ! "$jobs" =~ ^[1-9][0-9]*$ ]]; then
  printf 'sfm-build: BUILD_JOBS must be auto or a positive integer\n' >&2
  exit 2
fi
export CMAKE_BUILD_PARALLEL_LEVEL="$jobs"
export MAKEFLAGS="-j$jobs"
printf 'Building with %s compiler jobs; one package at a time.\n' "$jobs"
exec colcon build --parallel-workers 1 "$@"
