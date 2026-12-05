# Ubuntu UMR dependency and regression audit

Date: 2026-12-04. Host: Ubuntu 24.04 x86_64, GCC 13.3, CMake 3.28.3,
Intel Xeon w5-3435X, RTX 4090 / NVIDIA driver 550.127.08.
Repository baseline: ad734f91e98f36428c760d7479ac41b8ca62d7ba.
Concurrent main-agent changes are not authored or reverted by this dependency task.

## Scope and status

The initial audit was read-only. The subsequent authorized task installs Rust in
the sibling `htmr-deps` directory, builds both Clarabel crates and the available
UMR solver/numerics/sparse/MuJoCo branches, and records actual tests. No sudo,
credentials, push, core algorithm changes, or CUDA parity claim are involved.
The initial scoped build disabled ATen/body-model. Later authorization permits
the root CPU build and complete G1/PiPlus regressions described below.
`htmr-oracle-env` Torch 2.15 CPU is not the pinned CUDA reference.

Execution results are recorded under `docs/evidence/ubuntu-umr-dependencies/`.
The numerical subgraph and the real root CPU build both succeed. Root target
guards are repaired; all 19 CPU CTests pass. Both full CPU trajectories now pass all 12 fields exactly, without tolerance
relaxation. See the current full-regression section below.

## Exact numerical dependencies

Local environment prefix: `/home/ubuntu/anaconda3/envs`.

| Component | Reference requirement | Available local path relative to environment prefix |
| --- | --- | --- |
| MuJoCo | 3.3.7, native headers and shared library | `gmr/lib/python3.10/site-packages/mujoco` |
| NumPy BLAS | OpenBLAS 0.3.23.dev ILP64, `cblas_*64_` symbols | `hsde-lab/lib/python3.11/site-packages/numpy.libs/libopenblas64_p-r0-0cf96a72.3.23.dev.so` |
| SciPy BLAS | OpenBLAS 0.3.30 LP64, `scipy_*` symbols | `mujoco_3x/lib/python3.11/site-packages/scipy.libs/libscipy_openblas-6cdc3b4a.so` |
| SuperLU | 6.0.1 with SciPy 1.17.1 patches | vendored `native/vendor/scipy-superlu` |
| Embree | 4.4.0, embreex 4.4.0.post1 | `hsde-lab/lib/python3.11/site-packages/embreex.libs/libembree4-4aef3270.so.4` |
| ATen | Torch 2.15.0+cu132, CXX11 ABI=1 | matching CUDA build not found during audit |
| Rust | historical tested toolchain 1.100.1 | installed under `htmr-deps/rust` |
| Clarabel | 0.11.1 in each separate crate | repository sources and separate Cargo.lock files |

Both crate manifests lack a `rust-version` constraint: 1.100.1 is the selected
historically tested toolchain, not a claimed minimum compiler version. Runtime
locks serde 1.0.229, serde_json 1.0.154 and faer 0.21.9 (faer-sparse feature).
The legacy core is a separate build with its own locked dependencies/features.

The four inspected native library files match historical `raw_confirm/report.json`
SHA-256 values exactly:

```
23841520ecf60ad648405674a757f260949f7cf6b44deb284398b9851b3f061d  libmujoco.so.3.3.7
9254d0854dd7615e11de28d771ae408878ca8123a7ac204f21e4cc7a376cc2e5  libopenblas64_p-r0-0cf96a72.3.23.dev.so
8fb864c29cac4b25f6e2c139491ea96f2724dde42d51394f84e9c4a622e34790  libscipy_openblas-6cdc3b4a.so
aa4eb9d81e30237d032418832efd9caee19bead50f49939fb08347a053898c7a  libembree4-4aef3270.so.4
```

NumPy's library requires its sibling libgfortran and libquadmath; keep these in
the loader search path. This host selects SapphireRapids/SkylakeX by default,
whereas the recorded numerical reference selects Haswell. Both local libraries
were queried successfully with `OPENBLAS_CORETYPE=Haswell`. Pin this plus thread
counts to 1 for the scoped tests. Identical library hashes alone do not establish
identical CPU dispatch or trajectory results. Existing isolation scripts use
`--clearenv`; a future cross-host parity run must explicitly preserve this choice.

## Available sources and full-workflow extras

Official sources were checked without credentials:

- [Rust 1.100.1 manifest](https://static.rust-lang.org/dist/channel-rust-1.100.1.toml).
  Download component archives from this manifest and verify their SHA-256 values.
- [MuJoCo 3.3.7](https://pypi.org/project/mujoco/3.3.7/),
  [NumPy 1.26.4](https://pypi.org/project/numpy/1.26.4/),
  [SciPy 1.17.1](https://pypi.org/project/scipy/1.17.1/): x86_64 native wheel libraries.
- [Torch cu132 index](https://download.pytorch.org/whl/cu132/torch/):
  `torch-2.15.0+cu132-cp312-cp312-manylinux_2_28_x86_64.whl`, SHA-256
  `84936484ed0a2e55fc89f29c7e580be2eff4fb4c9c2c46c88849cf8062281f96`.
  Metadata pins CUDA Toolkit 13.2.2, cuDNN 9.26.0.51, cuSPARSELt 0.8.1,
  NCCL 2.30.7 and NVSHMEM 3.7.2. Preserve native transitive dependencies.
- [rtree 1.4.1](https://pypi.org/project/rtree/1.4.1/) supplies libspatialindex
  2.1.0. Its Linux wheel's `libspatialindex-e5350069.so` was read in memory and
  matches historical SHA-256
  `e4eec0695dee7d3864e5d6e6ec3b3ba80a5adf8e65e7586bf0d8ed4584b91449`.
  Required for region preparation; now supplied by
  `htmr-oracle-env/lib/python3.12/site-packages/rtree.libs/libspatialindex-e5350069.so`.
- [CoACD 1.0.5](https://pypi.org/project/coacd/1.0.5/) native `lib_coacd.so`,
  loaded dynamically through `UMR_COACD_LIBRARY`, is needed for object decomposition.
- [Warp 1.19.0](https://pypi.org/project/warp-lang/1.19.0/): native `bin/warp.so`,
  `bin/warp-clang.so`, `native/` for SOMA/MHR. Only older versions found locally.
  Kernels derive from py-soma-x 0.3.6; runtime does not execute Python.
- [OpenUSD v26.11.0](https://github.com/PixarAnimationStudios/OpenUSD/tree/v26.11.0),
  built without Python, and oneTBB 2021.12.0 are required for GRAIL USD assets.
  Recipe: `native/deps/build_openusd.sh`.
- Full viewing additionally needs PNG headers, JPEG 3.2.0 ABI62, EGL, GLFW,
  FFmpeg, MuJoCo source commit `f1d45bd5422c74beddfb0d1deb590a02583d21de`
  and lodepng `b4ed2cd7ecf61d29076169b49199371456d4f90b`.

Boost 1.83, libyaml 0.2.5, minizip 1.3.0, zlib 1.3, liblzma 5.4.5,
liblz4 1.9.4, libxml2 2.9.14 and OpenSSL 3.0.13 are available from the host
plus `/home/ubuntu/HPX_LOCO_2/htmr-deps/sysroot/usr`. Its bz2/lzma development
symlinks have missing local targets; use the host versioned shared libraries
explicitly and the sysroot headers. bwrap, strace, patchelf and rsync exist;
isolation permissions were not tested by the initial audit.

## Original UMR and trajectory assets

The clone is not shallow. Original references remain in local Git history at
`66441b7620b6f056374812b486ae766a2b205052` and `449a344`.
The three scripts in `native/rust/clarabel_core/native_pins.json` match both
commits exactly. Commit 449a344 also contains `check_legacy_full.py`,
`compare_npz.py`, `prepare_full_reference_cache.py` and the original workflow.
An external archive/worktree can provide offline reference tools without adding
Python source or runtime requirements to this native repository.

Available complete inputs, with matching historical hashes:

- `sample_data/lafan1_smplx/dance1_subject2.npz`: 3945 frames,
  `5abee53b15bd34723353d67b229fdd736bbea9355eb4d68f0a9647e4dffa35b3`.
- `sample_data/omnicontact/soccer/case3_kick_right/20260330000586_1_1775269234/motion_actor.npz`:
  5771 frames, `4562905ad390ef85f83641caa7f2a8c5e40187ddb199cfee1de4da4533b1a8fb`.

The initial missing model/slots/prepared assets are now verified and available
under `../htmr-regression/umr_assets` (transfer commit `3641b66`). Historical configs
are relocated below. Still unavailable: actual frozen full trajectory outputs;
seven remaining converted
inputs and associated golden/source-cache manifests from the eight-motion suite;
raw LAFAN BVH and complete SOMA model assets. Reports/paths/hashes exist but are
not substitutes for these files. Use the supplied assets; no further asset request is needed for these two CPU runs.

## Acceptance boundaries

`UMR_REQUIRE_RETARGET_PIPELINE=ON` checks existence of the retarget/export pipeline,
not all asset/viewer branches. The initial numerical subgraph leaves that gate OFF. The current root CPU
build sets it ON and reports body-model, retarget and pipeline enabled.

The current 550.127.08 driver is below CUDA 13.x's minimum 580 series. Installing
user-space CUDA does not upgrade the kernel driver. GeForce 4090 support for the
forward-compat package must not be assumed. See NVIDIA's
[minor compatibility](https://docs.nvidia.com/deploy/cuda-compatibility/latest/minor-version-compatibility.html)
and [forward compatibility](https://docs.nvidia.com/deploy/cuda-compatibility/latest/forward-compatibility.html).

Numerical CTests are scoped evidence. Full acceptance still requires complete
3945/5771-frame comparisons of all 12 fields, schema and numerical bytes, followed
by the eight-motion batch and raw-input cold build/train/export workflows and
native-only deployment tracing. Historical native/cpp/cpp_core backends must each
be compared with their corresponding original backend. No tolerance relaxation.

## Executed dependency build and tests

Rust/cargo 1.100.1 were installed without sudo into
`/home/ubuntu/HPX_LOCO_2/htmr-deps/rust`. rustc reports commit
`20ddd01716a87c0fcf06ae4752d85a4abc15bcdf`, LLVM 23.1.5. The rustc, cargo and
rust-std archives were verified against the official 1.100.1 release manifest
before invoking each archive's `install.sh --prefix=.../htmr-deps/rust
--disable-ldconfig`. Download hashes and install logs are retained.

Both original crates build with `--release --locked`; neither Cargo.lock nor
Rust source was changed. Cargo test also exits successfully, but **both crates
currently contain zero Rust unit tests**. Numerical evidence comes from the
C++ tests and independent offline comparisons listed below, not that zero-test run.

### Initial root configuration blocker (now repaired)

The first ordinary root configure failed at `native/CMakeLists.txt:637`:

```
Cannot specify link libraries for target "umr-source-features" which is not
built by this project.
```

With numerics/MuJoCo enabled but ATen disabled, `umr-composite-racket` exists,
while `umr-source-features`, `umr-source-setup` and `umr-retarget` do not.
The original lines 637-639 nevertheless call `target_link_libraries` on all
three. After expanded authorization, each consumer is guarded with
`if(TARGET ...)`, preserving link direction. A separate missing OpenSSL imported
target in the no-ATen collision-assets branch is also explicitly discovered.
The saved `cmake-configure-initial-blocker.log` and `.exit` record this failure.

### Successful scoped build

To continue within the permitted `native/deps` scope, the new
`native/deps/build_ubuntu_numerics.sh` supports an explicit
`UMR_NUMERICS_SCOPE_ONLY=1` fallback. It copies the existing native CMake prefix
verbatim, stopping before `option(UMR_ENABLE_BODY_MODEL ...)`, into an external
staging directory and symlinks the unchanged native source directories. It
preserves floating-point flags and enables assertions for Release test targets.
It does not patch algorithms, fake absent targets, or repair the root build.
The generated CMake files and their hashes are included in the evidence.

Shortest repeat command from any directory:

```sh
UMR_NUMERICS_SCOPE_ONLY=1 \
UMR_BUILD_DIR=/home/ubuntu/HPX_LOCO_2/htmr-deps/build-umr-scoped \
UMR_EVIDENCE_DIR=/home/ubuntu/HPX_LOCO_2/htmr-deps/evidence-umr/scoped \
bash /home/ubuntu/HPX_LOCO_2/HT-MR/native/deps/build_ubuntu_numerics.sh
```

The root guard repair is now present. Omit the three environment assignments
to use the ordinary no-ATen root build at `htmr-deps/build-umr`. Do not
reuse the scoped build directory for the different source tree.

Produced artifacts:

```
/home/ubuntu/HPX_LOCO_2/htmr-deps/build-umr-scoped/clarabel/release/libumr_clarabel_runtime.so
/home/ubuntu/HPX_LOCO_2/htmr-deps/build-umr-scoped/native/legacy_core/release/libhpx_clarabel_core.so
/home/ubuntu/HPX_LOCO_2/htmr-deps/build-umr-scoped/native/umr-native
/home/ubuntu/HPX_LOCO_2/htmr-deps/build-umr-scoped/native/umr-test-matmul
/home/ubuntu/HPX_LOCO_2/htmr-deps/build-umr-scoped/native/umr-test-sparse
/home/ubuntu/HPX_LOCO_2/htmr-deps/build-umr-scoped/native/umr-test-frame
```

The configured subgraph also builds kinematics, QP-step, frame, LQR and KD-tree
targets and their available fixture executables. Its `umr-native` executable
does **not** expose a complete retarget pipeline. `capabilities.txt` explicitly
marks body-model, retarget and pipeline disabled.

| Check | Actual result | Scope |
| --- | --- | --- |
| Scoped CMake build | exit 0 | original numerical source graph before ATen |
| CTest | 7/7 pass | MuJoCo FK, trace filter, solver ABI, legacy-core errors, cache reuse, frame cache final pose, sparse input validation |
| Matmul vs NumPy 1.26.4 | 46/46 byte-exact | layouts, dimensions, Gram and zero dimensions |
| Sparse solve vs SciPy 1.17.1 | 15/15 byte-exact | sizes 2/5/30/120/3943, RHS columns 1/3/32 |
| Runtime vs Python Clarabel 0.11.1 | 5/5 bit-exact | status, iterations, primal/dual/slack, objective and residual fields |
| Legacy C ABI vs Python Clarabel 0.11.1 | 10/10 byte-exact | dimensions 2/8/28/31/35, nonnegative and second-order cones; solution and iterations |
| ELF inspection | 8 artifacts, no missing libs or libpython/libtorch dependencies | current loader environment, not complete dynamic runtime coverage |
| Repository Python-artifact check | pass | working-tree policy check |

All comparisons used `OPENBLAS_CORETYPE=Haswell` and BLAS/OMP/MKL thread limits 1.
Offline reference packages live separately at `htmr-deps/oracle-umr`, pinned to
NumPy 1.26.4, SciPy 1.17.1, Clarabel 0.11.1 and MuJoCo 3.3.7. Torch is not installed into this environment; its .pth file now exposes
the main agent's CPU Torch and supporting packages after the pinned local packages. Existing matmul/sparse/runtime oracles were
exported unchanged from commit 449a344 into `htmr-deps/reference-checks`.
A small external ctypes driver exercises the legacy C ABI against the pinned
Clarabel wheel. Python is used only for these offline checks; it is absent from
the native artifacts' linked dependency graphs and the repository working tree.

Full logs, exit codes, commands, artifact/source SHA-256 values, reference
versions and the structured result are in
`docs/evidence/ubuntu-umr-dependencies/summary.json` and adjacent evidence files.
The external staging/build/oracle directories are retained for continuation.
No commit or push was performed by this task.


## Current root CPU build and full regression (2026-12-04)

This supersedes the initial root-build blocker. The default `UMR_ATEN_CUDA=ON`
retains the original libtorch_cuda link and CPU/CUDA probe. Explicit OFF links
ATen CPU and registers `aten_native_cpu`; it makes no CUDA acceptance claim.
The configure-only default-profile evidence confirms the CUDA link/test remain.
No numerical solver, geometry, filter, or tolerance was changed for this build.

Shortest tested complete root CPU build command (all dependency paths encoded):

```sh
bash /home/ubuntu/HPX_LOCO_2/HT-MR/native/deps/build_ubuntu_umr_cpu.sh
```

The script builds both locked Rust crates, configures the actual repository root
with `UMR_REQUIRE_RETARGET_PIPELINE=ON`, builds all enabled UMR targets, and runs
CTest. EMR is OFF to keep this independent of the main agent's work. Output:
`/home/ubuntu/HPX_LOCO_2/htmr-deps/build-umr-cpu/native/umr-native`.
All 19 registered tests passed, including the CPU ATen and MuJoCo probes.
The full build needs the matched rtree spatial-index library: without it the
SOMA/MHR identity graph leaves `soma_mhr_motion` unresolved at link time.
This profile explicitly supplies that dependency; the failure log is preserved.

Frozen Python baseline: `../htmr-deps/umr-reference-449a344`, exported from Git.
Interpreter: `../htmr-deps/oracle-umr/bin/python`; pinned NumPy 1.26.4,
SciPy 1.17.1, MuJoCo 3.3.7, Clarabel 0.11.1; CPU Torch 2.15.0+cpu via the
main environment. This is an external offline oracle, not a runtime dependency.
Historical metadata alone is not an executable oracle, but the Git source plus
verified model, motion, slots and robot assets is sufficient to run these cases.
Frozen historical output binaries are absent, so regenerated CPU outputs must
not be called historical golden files.

Work directory: `/home/ubuntu/HPX_LOCO_2/htmr-regression/cpu-full-20261204`.
`protocol.json` records exact relocations and template selection. G1 uses the
historical GMR `g1_mocap_29dof.xml`, not the repo's different G1 XML. A byte-copy
named `clip_a.npz` preserves sequence selection: a symlink does not, because the
original Python resolver canonicalizes its filename. The original unchanged
shared-template helper regenerated the missing binding; both sides reuse it.
PiPlus uses the soccer motion with fixed dance-derived betas, as required by
`docs/native_full_evidence/piplus_soccer_protocol.json`; solver settings unchanged.
The transfer history describes the failed dance run (2080/3945), not a successful
5771-frame soccer trajectory.

Final CPU result (historical `native` backend, full uncached pipeline):

| Case | Full frames / qpos shape | Field comparison | Native syscall trace |
| --- | --- | --- | --- |
| G1 dance | 3945 / (3945, 36) | all 12 exact; order, dtype, shape, numeric bytes and object values | no Python execution, libpython load or Python source reads |
| PiPlus soccer | 5771 / (5771, 29) | all 12 exact; order, dtype, shape, numeric bytes and object values | same no-Python result |

Each traced output also matches its untraced native output in every field.
ELF inspection finds CPU ATen/c10, no missing libraries, no libpython and no
libtorch_cuda. Evidence: `docs/evidence/ubuntu-umr-full-cpu/summary.json`, with
case comparisons, full logs, exact commands, input/output/binary hashes, source
hash snapshot, dependency versions, syscall traces and archived initial failures.
Actual full trajectory NPZ files remain in the external work directory; their
absolute paths and SHA-256 values are in `artifacts.json`. No timing claim.

The first G1 attempt with host AVX512 sorting failed in 120 qpos frames (max abs
0.002380460500717163). Its result was not accepted. The environment-only correction
below closes this failure with the unchanged native binary and original sources.

An additional EMR body-only configuration (`UMR_ENABLE_BODY_MODEL=ON`, numerics
OFF) exposed a separate missing OpenSSL imported target in `umr-warp-alignment`.
That consumer now discovers Crypto when necessary. The existing
`build/ubuntu-emr-body` configure/generate succeeds with its original options;
this task did not reconfigure its numerics or build EMR. Before/after logs are
`body-only-openssl-*`. Full UMR CPU build and 19 CTests pass again after this fix.


### Portable CPU ordering requirement and reproducible run command

Besides `OPENBLAS_CORETYPE=Haswell` and single-thread limits, the original oracle
must set `NPY_DISABLE_CPU_FEATURES=AVX512F`. Native `sort.cpp` deliberately ports
NumPy 1.26.4's portable argsort from the historical i9-12900K. This Xeon enables
NumPy's AVX512 argsort by default; equal-key order differs. The unchanged
`check_sort.py` fails on a 15-element repeated-value array with host dispatch,
and passes all 209 cases with AVX512F disabled. This is a pinned execution-profile
requirement, not an algorithm/tolerance repair. Both host-profile outputs and
traces remain in `cpu-full-20261204/{g1,piplus}/host-avx512` and G1 `diagnostic`.
The first divergent G1 frame (1234 forward) replays exactly in native from the
original frame inputs: all J, r, dq, qpos and cost bytes match. Therefore its
initial mismatch precedes the frame solver. With only the portable sorting
profile changed, G1 now matches all 3945 frames; PiPlus also passes all 5771 frames
in that same profile. Its host and portable original outputs are identical.

To repeat the complete two-case test into a **new** output directory after building:

```sh
export LD_LIBRARY_PATH=/home/ubuntu/anaconda3/envs/hsde-lab/lib/python3.11/site-packages/numpy.libs:/home/ubuntu/anaconda3/envs/mujoco_3x/lib/python3.11/site-packages/scipy.libs:/home/ubuntu/HPX_LOCO_2/htmr-oracle-env/lib/python3.12/site-packages/torch/lib:/home/ubuntu/HPX_LOCO_2/htmr-deps/sysroot/usr/lib/x86_64-linux-gnu
export UMR_ASSETS_VERIFIED_COMMIT=3641b66 UMR_PARITY_SCOPE=cpu-same-host
export UMR_FULL_BINARY=/home/ubuntu/HPX_LOCO_2/htmr-deps/build-umr-cpu/native/umr-native
export UMR_ORACLE_PYTHON=/home/ubuntu/HPX_LOCO_2/htmr-deps/oracle-umr/bin/python
export UMR_G1_CONFIG=/home/ubuntu/HPX_LOCO_2/htmr-regression/cpu-full-20261204/g1/config.json
export UMR_G1_SLOTS=/home/ubuntu/HPX_LOCO_2/htmr-regression/umr_assets/g1/correspondence_slots_final.npz
export UMR_PIPLUS_CONFIG=/home/ubuntu/HPX_LOCO_2/htmr-regression/cpu-full-20261204/piplus/config.json
export UMR_PIPLUS_PREPARED=/home/ubuntu/HPX_LOCO_2/htmr-regression/umr_assets/piplus_prepared
export UMR_TRAJECTORY_OUT=/home/ubuntu/HPX_LOCO_2/htmr-regression/cpu-repeat
bash /home/ubuntu/HPX_LOCO_2/HT-MR/native/deps/run_ubuntu_full_parity.sh
```

The shell harness runs the Git-exported original `check_legacy_full.py`, selects
the historical `native` backend in both implementations, and requires exactly
3945/5771 frames and 12 exact fields. It pins BLAS, NumPy sorting and threading.
It neither patches the original solver nor treats the failed 2080-frame dance
history as a successful baseline. This convenience harness is syntax checked;
the current run's independently logged phase commands are in each case's
`*.provenance.json`. Broader `cpp`/`cpp_core`, eight-motion, raw-input and viewing
acceptance are separate from this two-case CPU check.


### Remaining acceptance boundaries

There is no remaining build/input/numerical blocker for these two full CPU runs.
They do not establish CUDA equivalence: Torch is CPU 2.15.0, and driver 550.127.08
cannot provide the pinned CUDA 13.2 environment. No historical full trajectory
binary was found, so this validates against a newly executed frozen original
baseline rather than that missing historical artifact. It does not certify
other backends, eight-motion/raw-input suites, USD/Warp/CoACD asset workflows,
rendering or complete EMR acceptance. Those remain separate main-task work.
