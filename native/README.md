# Complete native UMR migration — in progress

The destination is a C++/Rust runtime for **all** existing stages, not a Python
pipeline calling isolated kernels. The current executable does **not** retarget
trajectories yet. The governing plan is
`docs/superpowers/plans/2026-12-01-full-native-workflow.md`.

## Implemented and checked on the 4060

- Native ordered config values, arbitrary-precision JSON integers, JSON/YAML
  parsing, inheritance/defaults and legacy config paths. Twenty synthetic cases
  and 21 repository JSON configs match the original values, types, key order and
  tested error categories. This is not exhaustive YAML or CLI coverage.
- Scalar-dtype NPY reading via mmap; stored/compressed NPZ reading; native array
  construction and export; atomic NPZ/cache publication. C/F layouts, endian,
  Unicode/byte strings, complex/half values, signed zero and NaN payload bytes
  are preserved in fixtures. Malformed/truncated inputs do not publish outputs.
- Native chunk storage preallocates mapped NPY arrays, enforces consecutive frame
  coverage, flushes before publishing, rejects incomplete buffers and cleans
  staging on failure. Native-generated arrays are read back by the original
  NumPy loader.
- The actual 3945-frame source cache was read and exported natively: all 21
  arrays / 677,849,020 data bytes match exactly. This is **cache equivalence**,
  not retargeting equivalence or a speed measurement.
- Config and full-cache commands run in an ELF-dependency-only filesystem with
  neither a Python executable nor libpython mounted. The broader ATen/MuJoCo
  probes only have the earlier hidden-venv deployment check so far.
- A standalone Rust Clarabel 0.11.1 replay program enables `faer-sparse` and
  exact JSON float roundtrips. Five diagnostic problems plus 3959 historical
  trajectory QPs match Python bit-for-bit for x/s/z, objectives and residuals,
  and exactly for status/iterations. Its JSON transport is a test interface;
  the production C ABI and native trajectory state machine are still pending.
- AddressSanitizer/UndefinedBehaviorSanitizer runs of the config/storage fixture
  suite pass. This does not replace integration and full-workflow tests.

## Build and inspect

C++ requires CMake >=3.22, a C++20 compiler, Boost headers, libyaml, minizip/zlib
and pkg-config. No Python is required to compile or run these native commands.

```sh
cmake -S native -B native/build -DCMAKE_BUILD_TYPE=Release
cmake --build native/build -j2
native/build/umr-native inspect-config --root /path/to/HT_UMR /path/to/config.json
native/build/umr-native copy-cache /path/to/input.npycache /path/to/output.npz
cargo build --release --locked --manifest-path native/clarabel_runtime/Cargo.toml
```

Optional native dependency probes use `MUJOCO_ROOT`, `UMR_PROBE_TORCH` and
`ATEN_ROOT`; see CMakeLists.txt. Offline differential scripts are in
`scripts/benchmarks/native_workflow/`; Python there is the original oracle, not
a native runtime dependency. Machine-readable evidence is under
`docs/native_full_evidence/`.

## Remaining gates — not removed from scope

Structured/object dtype and legacy pickle/joblib input, less common YAML tags,
non-string keys/cyclic aliases/timestamps, full CLI/helper behavior, raw source
readers, models/preprocessing, correspondence construction/training, complete
residual/constraint and trajectory loops, postprocessing, batch scheduling and
rendering remain unfinished. Source cache chunk-view APIs and arbitrary-stride
array writing still need migration. Generic non-array ZIP members and legacy
ZIP-name encodings need compatibility work. Known gaps must not be treated as
accepted behavior changes; do not use this experimental runtime as a production
replacement yet.

The standalone Rust replay does not establish equivalence for all wheel compile
features or every cone/setting; unused Python/SDP/Pardiso/buildinfo features are
not reproduced. It also does not establish PiPlus full-trajectory behavior.
The original Python pipeline and its existing acceleration paths are unchanged.

Complete workflow groups verified: **0/10** inventory groups. No new end-to-end
speedup, single-/multi-worker throughput gain or complete native migration is
claimed by this checkpoint.

## In-progress native frame runtime

The new `umr-solver` owns the Rust Clarabel C ABI lifecycle; `umr-numerics`
preserves the pinned NumPy/OpenBLAS operation dispatch and indirect sort order.
`umr-kinematics` implements grouped slot transforms, per-linearization caches,
MuJoCo Jacobians, joint bounds and collision rows. `umr-frame` now assembles
residuals/constraints, solves, integrates and clamps each iteration in C++.
The trajectory owner and bidirectional DP are being integrated and tested.

Evidence so far: 3964 solver C ABI replay cases; 46 matmul cases; 209 sort/
partition cases; 20 kinematics/bounds/ground/self-collision cases; 64 synthetic
frame configurations with three iterations each. Three actual G1 frames (15,
1, 1 iterations) match every captured J, residual, dq, integrated qpos and cost
bit for bit. These are component/short-frame checks, **not complete trajectory
or full workflow acceptance**. Native source preparation, training, full
trajectory postprocessing and production batch integration remain pending.

Subsequent full cached-source verification: all 3945 G1 frames in both directions
(7890 frame calls) match original float64 states and costs exactly, followed by
exact DP scores/selection and exact final float32 qpos after native SuperLU LQR.
See `full_directional_raw_parity.json`, `full_dp_parity.json`, and
`g1_final_qpos_parity.json`. The native slots NPZ/config-driven robot binding also
matches all 4096 original slot geom IDs, local points and normals. This is still
not raw-to-output workflow acceptance: reference normal setup, source model /
feature computation, correspondence training and other workflow groups remain
under migration. No speedup claim is made from these correctness runs.
