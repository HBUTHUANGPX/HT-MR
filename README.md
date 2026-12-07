# HT-MR v3.0

## Motion demonstrations

Each robot's UMR/EMR pair uses the same source motion and frame interval.
The native renderer shows the robot mesh beside the source human skeleton;
the bundled FFmpeg encodes these six-second, 20 fps GIFs.

| Robot | UMR | EMR |
| --- | --- | --- |
| Unitree G1 | ![UMR G1 dance](docs/media/g1_umr.gif) | ![EMR G1 dance](docs/media/g1_emr.gif) |
| HighTorque PiPlus, 22 DOF | ![UMR PiPlus motion](docs/media/piplus_umr.gif) | ![EMR PiPlus motion](docs/media/piplus_emr.gif) |

HT-MR is a C++20/Rust motion-retargeting implementation with three unified
executables: `umr-native`, `emr-native`, and `spark-native`. The source tree
contains **zero Python files**. EMR's **32/32 command scripts** have native
in-process routes across `retarget`, `eval`, `tools`, `visualize`, `setup`, and
`data`, while `spark-native` adds native floating-base kinodynamic trajectory
optimization (`KTO -> ID QP -> KDTO`) and physics-consistent motion editing.

The original **52 configuration/support files and `registry-sha256.txt`**
retain their frozen bytes. PiPlus robot, locomotion and generated collision
configurations are additional files. Model and dataset assets are
separate inputs; their licenses and availability are not implied by the binary
package. See the [parity map](docs/design/emr-full-parity-map.md) and
[release evidence](docs/evidence/htmr-v2.0-release-verification.json).

Acceptance covers the recorded synthetic/short fixtures, not arbitrary full
production datasets. Native test drivers use independently generated, SHA-checked
frozen references; new original-reference scenarios require offline preparation
outside this repository. Historical evidence describes its recorded revision.

## v3.0 native SPARK kinodynamic retargeting

HT-MR v3.0 integrates a pure C++20 reproduction of **SPARK: Skeleton-Parameter
Aligned Retargeting on Humanoid Robots with Kinodynamic Trajectory Optimization**
(`arXiv:2603.11480`) under `native/spark/` (`spark-native`) and `configs/spark/`,
supporting both **Unitree G1 (29 DOF)** and **HighTorque PiPlus (`piplus_40v_0908`,
22 DOF)** on the unified official URDF assets:

- **Stage 1 (`calibrate`, `retarget --stage ik`)**: explicit Human URDF
  construction in aligned frame $\mathcal{A}$, five-group geometric calibration
  (end-effector alignment, scalar arm scaling, 3D leg vector replacement,
  main-body $xz$-shear affine transformation, and root scaling $s_{\text{root}}$),
  automatic wrist orientation drop when wrist rotational DOFs $< 3$, and
  constrained Gauss-Newton SQP IK via `ElastiQP` (`dance1_subject2` 3,945 frames:
  `G1` $E_{\text{mpbpe}}$ `5.20 -> 2.73 cm` at `2,703 FPS`, `PiPlus` `5.92 -> 2.00 cm`
  at `5,264 FPS` on Apple M5 Max).
- **Stage 2 (`retarget --stage kto|id|kdto`, `batch`)**: progressive whole-body
  kinodynamic optimization combining $SO(3)$ tangent-space Kinematic TO (`IPOPT`
  + Pinocchio analytical `LOCAL` frame velocity derivatives), per-frame convex
  Inverse Dynamics QP (`ElastiQP` + 17-row linear 6D Contact Wrench Cone), and
  dimensionless reduced-coordinate full Kinodynamic TO (`IPOPT` + analytical
  `computeRNEADerivatives`, full floating-base RNEA EoM residual `< 1.5e-5 N`),
  exporting `qpos`, `qvel`, `qacc`, dynamically consistent feedforward `torques`,
  `contact_wrenches`, and `contact_labels` to `.npz`.
- **Motion editing (`edit --mode jump_higher|connect_standing`)**: ballistic
  $\sqrt{\alpha_{\text{CoM}}}$ aerial flight resampling at fixed $\Delta t$ and
  footprint-matched minimum-jerk standing transitions optimized through KDTO.

Linux ELF sealing (`-Wl,--wrap=main`, `.htmr_sha` manifest, `install_bundle.sh`
including same-inode OpenBLAS `SONAME` closure, `audit_bundle.sh`, and relocated
`env -i` `strace` + `audit_trace.sh` with zero Python/forbidden opens) and
cryptographic `configs/spark` tamper rejection are verified. See the
[SPARK manual](docs/spark/README.md),
[paper fidelity notes](docs/spark/paper-fidelity-and-engineering-notes.md),
[robot config schema](configs/spark/README.md), and
[v3.0 release verification](docs/evidence/htmr-v3.0-release-verification.json).

## v2.3 execution modes

The default locomotion path retains the frozen floating-point arithmetic profile.
It avoids unused QP relaxation/diagnostics, reuses allocation capacity, and caches
immutable SMPL-X model tensors within a process. Model files must remain unchanged
for that process's lifetime. The verified small Gram-matrix region evaluates on
the calling thread; larger shapes retain the original thread-pool implementation.

`emr-native retarget locomotion --fast` and `htmr-emr-retarget --fast` explicitly
select a separate AVX2/FMA assembly and incremental QP backend. Its Eigen and
ElastiQP symbols and compiler flags are isolated from the default implementation.
FAST is not a bitwise-parity mode. `--fast-steps` and `--fast-tol` are experimental
overrides requiring `--fast`; neither disables joint, floor, no-slip or configured
self-collision constraints. Availability is checked before entering AVX2 code.

Set `HTMR_EMR_PROFILE=/absolute/report.json` for inclusive native stage timings.
Nested scope times overlap and must not be added together; disable profiling for
throughput measurements. Measured improvements do not establish a theoretical
instruction-set or mathematical performance limit.

## v2.3 performance evidence

CPU-only Xeon Gold 6462C measurements; S1 pins CPU 0 with one thread, S8 pins
CPUs 0–7 with eight threads. G1 uses the complete 3,945-frame `dance1_subject2`
input. Values are wall / native solve seconds, each the median of three measured
rounds after one excluded warmup.

| G1 mode | S1 wall / solve (s) | S8 wall / solve (s) | Recorded quality status |
| --- | ---: | ---: | --- |
| Historical UMR | 28.221 / 8.770† | 28.000 / 8.696† | Different method; historical result |
| EMR v2.2 self | 8.932 / 7.472 | 8.836 / 7.383 | Reference |
| EMR v2.2 no-self | 7.839 / 6.120 | 7.801 / 6.093 | Reference ablation |
| EMR v2.3 default self | 6.351 / 4.913 | 6.334 / 4.905 | q bits and sanity equal to reference |
| EMR v2.3 default no-self | 5.499 / 3.800 | 5.487 / 3.800 | q bits and sanity equal to reference |
| EMR v2.3 FAST self | 5.758 / 4.336 | 5.743 / 4.328 | Engineering gate passed; fast2-tol6 |
| EMR v2.3 FAST no-self | 4.381 / 2.691 | 4.368 / 2.684 | Engineering gate passed; fast2-tol6 |

† Historical UMR wall is the three-round `table_A` median; solve is its recorded
solve-stage value, not a new three-round solve median. Filter/selection costs are separate. These UMR
results are reused. UMR/EMR objectives and contact conventions differ; no-self is
an ablation, not an accuracy-equivalent comparison. Existing G1 and historical
reports retain their earlier Python orchestration/timing boundary; they do not
establish a Python-free benchmark harness. Retargeting itself uses native binaries.

The finalized FAST engineering gate requires nonfinite=0, no increase in below-floor frames, configured-limit worsening <= `1e-4 rad`, clearance reduction <= `0.5 mm`, and joint RMS difference <= `0.02 rad`. The selected `fast2-tol6` candidate uses two substeps and `fast_tol=2e-4`; both self and no-self groups pass this gate. FAST is an explicitly approximate mode and is not a 0ULP mode.

Hilbert’s isolated follow-up completed **eight full 3,945-frame runs**, testing
cold setup and Ruiz refresh ratios 0, 1 and 2 in both groups. All four self
candidates passed; all four no-self candidates failed the unchanged exact
clearance gate. **Dual-group gate: false**; these candidates do not replace the
recorded benchmark settings. The isolated harness overrides only FAST backend settings;
its single-run solve timings are retained in the evidence, separate from the
three-round server benchmark above.

A further **eight full arithmetic-trial runs** tested four configurations in
both groups: original FAST at `eps_abs=1e-7`, AVX2 without contraction, product
assembly, and scalar arithmetic without contraction. All four self runs passed;
all four no-self runs failed, so the **dual-group gate remains false**.
**FAST no-self is not accepted.** The final bounded sweep with the original backend completed six additional
full no-self runs at `eps_abs=3e-6, 7e-6, 8e-6, 3e-5, 8e-5, 2e-4`: **0/6 accepted**
under the unchanged exact gate. No self runs were performed in this sweep.
Selection remains provisional; no successful dual-group selection is declared. These
finite experiments do not establish a theoretical performance lower bound.

PiPlus shell/native server follow-up: S8, complete `soccer5771` (5,771 frames),
warmup **7.016 s**, measured wall **6.987 / 7.009 / 7.024 s** (median **7.009 s**),
native solve **5.373715776 / 5.397513132 / 5.410017570 s** (median **5.397513132 s**).
The main agent measured these runs with shell/native commands on `aliyun-4090-4`,
separately from the earlier Python timing boundary. All three retrieved outputs
have shape **5,771 × 29**, float64, and **0 nonfinite values**. Source SHA-256 is
`15826c63ec322723098c03ad8af1bbb0f8b167176c5cf147ee855f79c58bb548`;
server binary SHA-256 is
`350468998dca02c75d20b24d515f54b683a88b5b56dc319d8b575ba6c1bc75ce`.
The three summaries and output arrays were retrieved and checked.

The PiPlus demonstration reuses historical UMR qpos unchanged. Its dynamic source
uses the motion betas, shared with EMR; UMR template betas belong to static
template/slots/scaling. The human overlay copies `clip_params` from the paired
EMR result for scale/floor placement; these are **not UMR solver parameters**.
The local independent geometry evaluation reports 1.26% self-collision frames
(maximum depth 3.5 mm), distinct from configured solver sanity.

The final source suite, including the robust HOI metadata fix, passed
**517/517 CTests**, with **0 failures and 0 retries**, under restricted PATH in
**1088.21 s**. The focused HOI metadata regression passed **11/11** in **58.72 s**,
covering pipeline configuration, body-stage references, HUMOTO raw/model/fit/
conversion/without-IK stages, full/window adapters and synthetic full/window
production regressions. The earlier 682.54 s pass remains historical; the five
prior TTY/FFmpeg timeouts remain recorded.

The earlier Fermat package remains historical evidence. The current final-source
package at `/home/ubuntu/HPX_LOCO_2/htmr-full-closure/v23-verified-final` is
installed and audited: **1,089 payload SHA-256 checks passed**, and its final
trace passed with **3 execve, 167 successful opens, 0 Python executions, and
0 forbidden successful opens**. A relocated **10-frame `--fast` smoke** exited
0 with zero nonfinite values, floor/self-collision frames, or joint-limit
violations. That smoke checks deployment only; it does **not** satisfy FAST's
full-trajectory strict gate. **FAST no-self remains failed and unaccepted.**
**Release incomplete; no commit, tag or upload.**
See [v2.3 evidence](docs/evidence/htmr-v2.3-performance-fast-piplus.json)
for raw runs, quality candidates, provenance and historical limitations.

## v2.1 upstream integration

The five upstream commits after `449a344` through `315b40e` are integrated
selectively: RFC1950 compressed motion collections, typed sequence metadata,
missing-translation slicing semantics, proximity candidate fallbacks, and
optional sealed GPU cubins with host-driver provenance. Lazy NPZ pose loading,
the 16-thread regression gate, and the unified EMR runtime are retained.
Acceptance: **506/506 CTests passed** under the Python-denial PATH. Relocated
UMR two-worker collections, PiPlus local-region audit and EMR locomotion produced
zero Python executions and zero forbidden successful opens in strace.
No upstream Python scripts are imported. Historical upstream throughput numbers
are not current HT-MR benchmarks; see the [merge evidence](docs/evidence/htmr-v2.1-umr-independent-workers-merge.json).

## Build and test

A complete build requires the pinned native dependencies and model/reference
fixtures described in [packaging](native/packaging/README.md). A minimal CMake
build is not a full pipeline acceptance build.

```sh
native/packaging/configure_full_build.sh /absolute/build -C /absolute/dependency-cache.cmake
cmake --build /absolute/build -j4
# Use a directory of rejecting python/python3 shims to enforce the test policy.
env PATH=/absolute/python-denial-bin:/usr/bin:/bin \
  PYTHONHOME=/__no_python__ PYTHONPATH=/__no_python__ \
  ctest --test-dir /absolute/build --output-on-failure -j4
```

The v2.0 acceptance build retains all 490 baseline tests and the Step 6A additions.
The release report records the final count and result. Run CTest without an outer
`strace`: two deployment tests invoke their own tracing, and nested ptrace is not
supported. Trace individual relocated production commands instead.

## Assemble and relocate

```sh
native/packaging/install_bundle.sh /absolute/build /absolute/htmr-release-v2.0
native/packaging/audit_bundle.sh /absolute/htmr-release-v2.0
cp -a /absolute/htmr-release-v2.0 /tmp/htmr-relocated
cd /tmp
# No EMR_CONFIG_DIR is needed: configs resolve beside the installed executable.
env -i HOME=/tmp PATH=/usr/bin:/bin /tmp/htmr-relocated/bin/emr-native --help
```

The bundle includes sealed executables and `.runtime` manifests, relative
`$ORIGIN` RPATHs, native libraries, licenses, configs and an independent FFmpeg
closure. Do not edit sealed resources. Source-identity and final-input manifests
are emitted beside the bundle; `audit/SHA256SUMS` records installed payload bytes.

Set `EMR_ASSETS_DIR`, `EMR_DATA_DIR`, `EMR_BODY_MODELS_DIR`, `EMR_MANO_DIR`, dataset
roots, `EMR_OUTPUTS_DIR` and `EMR_CACHE_DIR` for your separate data. For example:

```text
emr-native retarget locomotion --grab s1/clip --robot unitree_g1 --out-dir locomotion
emr-native retarget hoi --clips grab:s1/clip --method decoupled --max-frames 10
emr-native retarget dexterous --clips s1/clip --methods contact_frax --max-frames 10
emr-native eval locomotion --run native=/path/to/amass-like-results --out /path/to/eval
emr-native eval hoi --run native=/path/to/hoi-run --clips grab:s1/clip --out /path/to/table
emr-native eval compare-dexterous --run native=/path/to/hand-run:contact_frax --out /path/to/table
emr-native visualize hoi-compare --clips grab:s1/clip --run native=/path/to/run --out /path/to/videos
emr-native setup fetch-assets --link-from /path/to/local-assets --no-download --check
emr-native data noisy-inputs --src clean --dst noisy
spark-native retarget --robot g1 --motion clip.npz --stage kdto --out g1_kdto.npz
spark-native retarget --robot piplus --motion clip.bvh --stage kdto --out piplus_kdto.npz
spark-native batch --robot piplus --in-dir clips/ --out-dir kdto_npz/ --stage kdto
spark-native edit --robot g1 --motion jump.bvh --mode jump_higher --scale 1.6 --out g1_jump_1p6x.npz
```

Use each command's `--help` for complete options. Eval locomotion expects
AMASS-like SMPL-X or SOMA source metadata; a GRAB retarget output alone is not a
supported reference input. The CPU release is independent of Python and CUDA.
A separate RTX 4090 build verified BONES CUDA fitting; the currently pinned Warp
CUDA 13.4 package is incompatible with the host's CUDA 12.4 driver interface and
is explicitly rejected. This is not a claim that all modules execute on GPU.

## Source layout

- `native/src`, `native/include`: UMR workflow and interfaces.
- `native/emr`: native EMR command families and C++ tests.
- `native/spark`: native SPARK Stage 1 alignment/IK and Stage 2 kinodynamic trajectory optimization (`KTO -> ID -> KDTO`).
- `native/rust`, `native/clarabel_runtime`: native solver backends.
- `native/vendor`, `native/third_party`, `native/reference`: pinned native dependencies.
- `native/packaging`: assembly, sealing, licenses and deployment audits.
- `docs/evidence`: measured results and their scope limitations.
