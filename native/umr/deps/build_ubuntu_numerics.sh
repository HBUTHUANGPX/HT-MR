#!/usr/bin/env bash
# Scoped Linux UMR dependency build. No ATen, Python runtime, or full-pipeline claim.
# Prerequisite: Rust 1.100.1 installed at $UMR_DEPS_ROOT/rust.
set -euo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)
deps=${UMR_DEPS_ROOT:-$(dirname "$root")/htmr-deps}
build=${UMR_BUILD_DIR:-$deps/build-umr}
evidence=${UMR_EVIDENCE_DIR:-$deps/evidence-umr}
source=$root
envs=/home/ubuntu/anaconda3/envs
sysroot=$deps/sysroot/usr
mujoco=$envs/gmr/lib/python3.10/site-packages/mujoco
numpy=$envs/hsde-lab/lib/python3.11/site-packages/numpy.libs
scipy=$envs/mujoco_3x/lib/python3.11/site-packages/scipy.libs
export PATH="$deps/rust/bin:$PATH"
export CARGO_HOME="$deps/cargo"
export CARGO_BUILD_JOBS=${UMR_BUILD_JOBS:-4}
export PKG_CONFIG_PATH="$sysroot/lib/x86_64-linux-gnu/pkgconfig"
export LD_LIBRARY_PATH="$numpy:$scipy:$sysroot/lib/x86_64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export OPENBLAS_CORETYPE=Haswell
export OMP_NUM_THREADS=16 MKL_NUM_THREADS=16 OPENBLAS_NUM_THREADS=16
mkdir -p "$evidence"
# Optional isolated graph extraction while the root no-ATen configure is blocked.
# Retains verbatim upstream CMake statements and symlinks unchanged source files.
# This is explicitly a numerical-subgraph build, never a root workflow build.
if [[ ${UMR_NUMERICS_SCOPE_ONLY:-0} == 1 ]]; then
  source=$deps/numerics-source
  mkdir -p "$source/native/umr"
  ln -sfn "$root/Cargo.toml" "$source/Cargo.toml"
  ln -sfn "$root/Cargo.lock" "$source/Cargo.lock"
  for directory in common third_party solvers packaging; do
    ln -sfn "$root/native/$directory" "$source/native/$directory"
  done
  for directory in src include kernels probes tests cmake aten_runtime.cmake; do
    ln -sfn "$root/native/umr/$directory" "$source/native/umr/$directory"
  done
  sed '/^option(UMR_ENABLE_BODY_MODEL /,$d' "$root/native/umr/cmake/core_and_numerics.cmake" \
    > "$source/native/umr/CMakeLists.txt"
  cat > "$source/CMakeLists.txt" <<'CMAKE'
cmake_minimum_required(VERSION 3.22)
project(umr_numerical_subgraph LANGUAGES CXX)
enable_testing()
add_subdirectory(native/umr)
get_property(targets DIRECTORY native PROPERTY BUILDSYSTEM_TARGETS)
foreach(target IN LISTS targets)
  if(target MATCHES "test")
    target_compile_options(${target} PRIVATE -UNDEBUG)
  endif()
endforeach()
file(WRITE "${CMAKE_BINARY_DIR}/native/capabilities.txt"
  "scope=numerical-subgraph-only\nconfig=enabled\nstorage=enabled\nsolver=enabled\nnumerics=enabled\nsparse=enabled\nkinematics=enabled\nframe=enabled\nbody-model=disabled\nretarget=disabled\npipeline=disabled\n")
CMAKE
  sha256sum "$root/native/umr/cmake/core_and_numerics.cmake" "$source/native/CMakeLists.txt" \
    "$source/CMakeLists.txt" > "$evidence/scoped-cmake.sha256"
fi
run_logged() {
  local name=$1
  shift
  printf '%q ' "$@" > "$evidence/$name.command"
  printf '\n' >> "$evidence/$name.command"
  local status=0
  "$@" > "$evidence/$name.log" 2>&1 || status=$?
  printf '%s\n' "$status" > "$evidence/$name.exit"
  tail -n 20 "$evidence/$name.log"
  return "$status"
}
rustc --version | tee "$evidence/rustc-version.txt"
cargo --version | tee "$evidence/cargo-version.txt"
[[ $(rustc --version) == 'rustc 1.100.1 '* ]]
run_logged cargo-runtime cargo build --release --locked \
  --manifest-path "$root/native/solvers/clarabel_runtime/Cargo.toml" \
  --target-dir "$build/clarabel"
run_logged cargo-legacy cargo build --release --locked \
  --manifest-path "$root/native/solvers/clarabel_legacy/Cargo.toml" \
  --target-dir "$build/native/legacy_core"
run_logged cmake-configure cmake -S "$source" -B "$build" \
  -DCMAKE_BUILD_TYPE=Release -DHTMR_ENABLE_EMR=OFF \
  -DCMAKE_PREFIX_PATH="$sysroot" \
  -DBZIP2_LIBRARY_RELEASE=/lib/x86_64-linux-gnu/libbz2.so.1.0 \
  -DLIBLZMA_LIBRARY=/lib/x86_64-linux-gnu/liblzma.so.5 \
  -DUMR_ENABLE_SOLVER=ON -DUMR_ENABLE_NUMERICS=ON -DUMR_ENABLE_SPARSE=ON \
  -DUMR_ENABLE_BODY_MODEL=OFF -DUMR_PROBE_TORCH=OFF \
  -DUMR_REQUIRE_RETARGET_PIPELINE=OFF -DUMR_ENABLE_GPU_BATCH=OFF \
  -DMUJOCO_ROOT="$mujoco" \
  -DUMR_SOLVER_LIBRARY="$build/clarabel/release/libhtmr_clarabel_runtime.so" \
  -DUMR_BLAS_LIBRARY="$numpy/libopenblas64_p-r0-0cf96a72.3.23.dev.so" \
  -DUMR_SCIPY_BLAS_LIBRARY="$scipy/libscipy_openblas-6cdc3b4a.so"
run_logged cmake-build cmake --build "$build" --parallel "$CARGO_BUILD_JOBS"
run_logged ctest ctest --test-dir "$build" --output-on-failure
cp "$build/native/umr/capabilities.txt" "$evidence/capabilities.txt"
