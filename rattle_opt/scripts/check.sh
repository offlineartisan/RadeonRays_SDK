#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
set -euo pipefail
cd "$(dirname "$0")/.."
export RATTLE_BAZEL_DISK_CACHE="${RATTLE_BAZEL_DISK_CACHE:-$HOME/.cache/rattle-bazel-disk-cache}"
bazel test --disk_cache="$RATTLE_BAZEL_DISK_CACHE" --jobs=2 --nocache_test_results \
  @rattle_dsp_proofs//dsp_core:dsp_core_test //base/... //opt/...
bazel build --disk_cache="$RATTLE_BAZEL_DISK_CACHE" --jobs=2 \
  //:radeonrays_sdk_bridge //:libradeonrays_sdk_rattle.so
mkdir -p build
cp bazel-bin/libradeonrays_sdk_rattle.so build/
g++ -O3 -std=c++17 -fno-fast-math -ffp-contract=off -Wall -Wextra \
  -I../bvh_analyzer -Iinclude \
  harness/test_rattle_ffi.cpp \
  -Lbuild -Wl,-rpath,"$PWD/build" -lradeonrays_sdk_rattle -lm \
  -o build/test_rattle_ffi
taskset -c 0 ./build/test_rattle_ffi
