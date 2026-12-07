#!/usr/bin/env bash
# Tested Ubuntu dependency paths; CPU comparison profile, not CUDA reproduction.
set -euo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)
deps=${UMR_DEPS_ROOT:-$(dirname "$root")/htmr-deps}
build=${UMR_BUILD_DIR:-$deps/build-umr-cpu}
evidence=${UMR_EVIDENCE_DIR:-$deps/evidence-umr/full}
envs=/home/ubuntu/anaconda3/envs
sysroot=$deps/sysroot/usr
wheelroot=$(dirname "$root")/htmr-oracle-env/lib/python3.12/site-packages
numpy=$envs/hsde-lab/lib/python3.11/site-packages/numpy.libs
scipy=$envs/mujoco_3x/lib/python3.11/site-packages/scipy.libs
export PATH="$deps/rust/bin:$PATH" CARGO_HOME="$deps/cargo"
export CARGO_BUILD_JOBS=${UMR_BUILD_JOBS:-4}
export PKG_CONFIG_PATH="$sysroot/lib/x86_64-linux-gnu/pkgconfig"
export LD_LIBRARY_PATH="$numpy:$scipy:$wheelroot/torch/lib:$sysroot/lib/x86_64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export OPENBLAS_CORETYPE=Haswell OMP_NUM_THREADS=16 MKL_NUM_THREADS=16 OPENBLAS_NUM_THREADS=16
mkdir -p "$evidence"
run_logged() {
  local name=$1 status=0
  shift
  printf '%q ' "$@" > "$evidence/$name.command"
  printf '\n' >> "$evidence/$name.command"
  "$@" > "$evidence/$name.log" 2>&1 || status=$?
  printf '%s\n' "$status" > "$evidence/$name.exit"
  tail -n 12 "$evidence/$name.log"
  return "$status"
}
[[ $(rustc --version) == 'rustc 1.100.1 '* ]]
run_logged cpu-cargo-runtime cargo build --release --locked \
  --manifest-path "$root/native/solvers/clarabel_runtime/Cargo.toml" \
  --target-dir "$deps/build-umr/clarabel"
run_logged cpu-cargo-legacy cargo build --release --locked \
  --manifest-path "$root/native/solvers/clarabel_legacy/Cargo.toml" \
  --target-dir "$build/native/legacy_core"
run_logged cpu-configure cmake -S "$root" -B "$build" \
  -DCMAKE_BUILD_TYPE=Release -DHTMR_ENABLE_EMR=OFF \
  -DCMAKE_PREFIX_PATH="$sysroot" \
  -DBZIP2_LIBRARY_RELEASE=/lib/x86_64-linux-gnu/libbz2.so.1.0 \
  -DLIBLZMA_LIBRARY=/lib/x86_64-linux-gnu/liblzma.so.5 \
  -DUMR_ENABLE_SOLVER=ON -DUMR_ENABLE_NUMERICS=ON -DUMR_ENABLE_SPARSE=ON \
  -DUMR_ENABLE_BODY_MODEL=ON -DUMR_PROBE_TORCH=ON -DUMR_ATEN_CUDA=OFF \
  -DUMR_REQUIRE_RETARGET_PIPELINE=ON -DUMR_ENABLE_GPU_BATCH=OFF \
  -DATEN_ROOT="$wheelroot/torch" -DATEN_CXX11_ABI=1 \
  -DMUJOCO_ROOT="$envs/gmr/lib/python3.10/site-packages/mujoco" \
  -DUMR_SOLVER_LIBRARY="$deps/build-umr/clarabel/release/libhtmr_clarabel_runtime.so" \
  -DUMR_BLAS_LIBRARY="$numpy/libopenblas64_p-r0-0cf96a72.3.23.dev.so" \
  -DUMR_SCIPY_BLAS_LIBRARY="$scipy/libscipy_openblas-6cdc3b4a.so" \
  -DUMR_EMBREE_LIBRARY="$envs/hsde-lab/lib/python3.11/site-packages/embreex.libs/libembree4-4aef3270.so.4" \
  -DUMR_SPATIALINDEX_LIBRARY="$wheelroot/rtree.libs/libspatialindex-e5350069.so"
run_logged cpu-build cmake --build "$build" --parallel "$CARGO_BUILD_JOBS"
run_logged cpu-ctest ctest --test-dir "$build" --output-on-failure
cp "$build/native/umr/capabilities.txt" "$evidence/cpu-capabilities.txt"
