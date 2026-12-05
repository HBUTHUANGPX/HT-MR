#!/usr/bin/env bash
set -euo pipefail

repo_root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
build_dir=${1:-"$repo_root/../htmr-full-build"}
shift || true

# Checked-in full EMR/UMR configuration. Pinned acceptance paths are supplied
# by the closure environment and can be overridden with additional -D args.
cmake -S "$repo_root" -B "$build_dir" \
  -DCMAKE_BUILD_TYPE=Release \
  -DHTMR_ENABLE_EMR=ON \
  -DHTMR_ENABLE_EMR_HOI=ON \
  -DHTMR_ENABLE_EMR_TRAJECTORY_FILTER=ON \
  -DHTMR_EMR_ARCTIC_CONTACT_ACCEPTANCE=ON \
  -DHTMR_HOI_BUILD_OBJECT_TRAJECTORY=ON \
  -DHTMR_HOI_NATIVE_HUMOTO=ON \
  -DHTMR_TEST_ELASTIQP=ON \
  -DUMR_ENABLE_BODY_MODEL=ON \
  -DUMR_ENABLE_NUMERICS=ON \
  -DUMR_ENABLE_SOLVER=ON \
  -DUMR_ENABLE_SPARSE=ON \
  -DUMR_REQUIRE_RETARGET_PIPELINE=ON \
  -DUMR_ATEN_CUDA=OFF \
  -DUMR_PROBE_TORCH=ON \
  -DHTMR_ENABLE_STRICT_BIT_DIAGNOSTICS=OFF \
  "$@"

echo "Configured full HT-MR build at $build_dir"
echo "Run: cmake --build $build_dir -j\$(nproc)"
echo "Then: ctest --test-dir $build_dir --output-on-failure"
