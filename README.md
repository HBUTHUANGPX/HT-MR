# HT-MR

HT-MR is a zero-Python **C++20/Rust** humanoid and dexterous motion-retargeting suite with a unified top-level CLI (**`htmr`**) dispatching three specialized native engines: **`umr-native`**, **`emr-native`**, and **`spark-native`**.

## Visual Demonstrations

Each row compares all three pipelines on the exact same human motion clip and frame interval (`6.0 s` at `20 fps`, `120` frames), showing the target robot beside the Z-up source human skeleton. In the **SPARK (KDTO)** column, coral-red 3D vectors at the feet visualize dynamically consistent ground reaction forces inside the 6D Contact Wrench Cone.

| Robot | UMR (`umr-native`) | EMR (`emr-native`) | SPARK KDTO (`spark-native`) |
| :--- | :---: | :---: | :---: |
| **Unitree G1**<br>*(29 DoF, `dance1_subject2` f600–779)* | ![UMR G1](docs/media/g1_umr.gif) | ![EMR G1](docs/media/g1_emr.gif) | ![SPARK G1](docs/media/g1_spark.gif) |
| **HighTorque PiPlus**<br>*(22 DoF, `soccer5771` f900–1439, stride 3)* | ![UMR PiPlus](docs/media/piplus_umr.gif) | ![EMR PiPlus](docs/media/piplus_emr.gif) | ![SPARK PiPlus](docs/media/piplus_spark.gif) |

---

## 1. Architecture & Pipeline Contracts

The source tree contains **zero Python files** (`repository.no_python` CTest gate) and links **zero `libpython` libraries**. Model weights (`SMPL-X`, `MANO`, `SOMA`) and motion datasets are external inputs resolved via explicit flags or environment variables.

| Pipeline | Executable | Mathematical Formulation | Physical & Contact Guarantees | Supported Inputs | Exported `.npz` Trajectory Contract | Primary Use Cases |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **UMR** | `umr-native` | Mesh/correspondence alignment + whole-body & object interaction solver (CPU & optional CUDA normal-Jacobian CUBIN) | Kinematic joint bounds, source-contact preservation, mesh/object proximity | `SMPL-X`, `SOMA`, `BVH`, `FBX`, `OBJ/USD` | Floating-base `qpos`, contact/slot metadata, Viser scene streams | High-correspondence human-object & mesh-aware retargeting |
| **EMR** | `emr-native` | Sequential constrained differential-IK QP (`ElastiQP`, plus opt-in AVX2/FMA `--fast` solver) across `32/32` native subcommands | Joint position/velocity bounds, floor points/links, stance no-slip, sphere/capsule self-collision | `SMPL-X`, `SOMA`, `BVH`, `GRAB`, `ARCTIC`, `OakInk2`, `HUMOTO` | `q` (`[px,py,pz, qw,qx,qy,qz, joints]`), `fps`, `joint_names`, `clip_params` | High-throughput locomotion, dexterous hand (`MANO`), and whole-body `HOI` retargeting |
| **SPARK** | `spark-native` | 5-group skeleton-parameter calibration + SQP IK $\to$ $SO(3)$ KTO $\to$ convex ID QP $\to$ dimensionless full KDTO (`Pinocchio` + `ElastiQP` + `IPOPT`) | **Full floating-base rigid-body EoM (`RNEA`)**, **17-row 6D Contact Wrench Cone (CWC)**, holonomic stance $z=0$ & zero slip, actuated torque limits, self-collision | `SMPL-X` `.npz`, `SOMA` `.npz`, `LAFAN1`/`SOMA` `.bvh` | `qpos`, `qvel`, `qacc`, feedforward `torques`, 12D `contact_wrenches`, `contact_labels` | Torque-consistent RL locomotion tracking (`BeyondMimic`) & physics-consistent motion editing |

---

## 2. Performance & Physical-Fidelity Benchmarks

### 2.1 Kinematic Locomotion Throughput (`UMR` & `EMR`)

CPU-only measurements on Intel Xeon Gold 6462C (`S1`: 1 thread pinned to CPU 0; `S8`: 8 threads pinned to CPUs 0–7; median of 3 measured rounds after 1 warmup):

| Robot & Clip | Pipeline & Mode | S1 Wall / Solve (s) | S8 Wall / Solve (s) | Solve Throughput (S8) | Numerical & Constraint Contract |
| :--- | :--- | ---: | ---: | ---: | :--- |
| **Unitree G1** *(29 DoF)*<br>`dance1_subject2` (3,945f) | `umr-native` | 28.221 / 8.770 | 28.000 / 8.696 | 453.7 FPS | Full UMR mesh/contact objective |
| **Unitree G1** *(29 DoF)*<br>`dance1_subject2` (3,945f) | `emr-native` (default, self-collision) | 6.351 / 4.913 | 6.334 / 4.905 | 804.3 FPS | Frozen IEEE-754 arithmetic profile |
| **Unitree G1** *(29 DoF)*<br>`dance1_subject2` (3,945f) | `emr-native` (default, no-self) | 5.499 / 3.800 | 5.487 / 3.800 | 1,038.2 FPS | Frozen IEEE-754 arithmetic profile |
| **Unitree G1** *(29 DoF)*<br>`dance1_subject2` (3,945f) | `emr-native --fast` (self-collision) | 5.758 / 4.336 | 5.743 / 4.328 | 911.5 FPS | Opt-in AVX2/FMA (`fast2-tol6`, RMS diff $\le 0.02\text{ rad}$) |
| **Unitree G1** *(29 DoF)*<br>`dance1_subject2` (3,945f) | `emr-native --fast` (no-self) | 4.381 / 2.691 | 4.368 / 2.684 | 1,469.8 FPS | Opt-in AVX2/FMA (`fast2-tol6`) |
| **HighTorque PiPlus** *(22 DoF)*<br>`soccer5771` (5,771f) | `emr-native` (default, self-collision) | — | 7.009 / 5.398 | 1,069.2 FPS | 0 nonfinite, full fitted sphere/floor constraints |

### 2.2 SPARK Stage 1 & Stage 2 Kinodynamic Performance (`spark-native`)

Single-process CPU measurements on Apple M5 Max (`arm64`, `-O3`, `IPOPT` + sequential MUMPS):

#### Stage 1: Skeleton-Parameter Calibration & Constrained SQP IK (Full-Sequence Throughput)

| Robot | Actuated DoFs / $N_{\text{EE}}$ | Motion Sequence | Frames | Uncalibrated $E_{\text{mpbpe}}$ | SPARK Calibrated $E_{\text{mpbpe}}$ | Mean EE Rot Error | Solve Time | Throughput |
| :--- | :---: | :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| **Unitree G1** | 29 DoF / 4 EEs | `dance1_subject2` (SMPL-X) | 3,945 | 5.20 cm | **2.73 – 3.50 cm** | **0.42°** | **1.040 s** | **3,792 FPS** |
| **HighTorque PiPlus** | 22 DoF / 2 EEs | `dance1_subject2` (SMPL-X) | 3,945 | 5.92 cm | **2.00 cm** | **0.58°** | **0.749 s** | **5,264 FPS** |
| **HighTorque PiPlus** | 22 DoF / 2 EEs | `soccer5771` (SMPL-X, 90 Hz) | 5,771 | 5.64 cm | **2.11 cm** | **0.13°** | **0.670 s** | **8,613 FPS** |

#### Stage 2: Progressive Kinodynamic Optimization (`KTO -> ID QP -> KDTO`) & Motion Editing

| Robot & Task (`180` frames @ 30 Hz = `6.0 s` unless noted) | Stage / Mode | Solve Time | Throughput | Full RNEA EoM Residual | Max 6D CWC Violation | Min Foot $z$ | Max Stance Slip | Torque Ratio ($\|\bm{\tau}\|_\infty / \tau_{\max}$) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| **Unitree G1** (`dance1_subject2` f600–779) | Stage 2A `KTO` | 6.985 s | 25.8 FPS | *(kinematic)* | — | `-2.7e-9 m` | `1.5e-8 m/s` | — |
| **Unitree G1** (`dance1_subject2` f600–779) | Stage 2B `ID QP` | 0.022 s | 8,215 FPS | `2.09e-10 N` | `9.08e-11` | `-2.7e-9 m` | `1.5e-8 m/s` | `1.000` |
| **Unitree G1** (`dance1_subject2` f600–779) | Stage 2C `KDTO` | 7.648 s | **23.5 FPS** | **`5.01e-5 N`** | **`3.13e-6`** | **`-7.4e-9 m`** | **`6.1e-8 m/s`** | **`1.000`** |
| **HighTorque PiPlus** (`soccer5771` f900–1439, s3) | Stage 2A `KTO` | 3.685 s | 48.8 FPS | *(kinematic)* | — | `-2.4e-8 m` | `2.5e-8 m/s` | — |
| **HighTorque PiPlus** (`soccer5771` f900–1439, s3) | Stage 2B `ID QP` | 0.015 s | 12,360 FPS | `2.80e-10 N` | `1.30e-10` | `-2.4e-8 m` | `2.5e-8 m/s` | `0.774` |
| **HighTorque PiPlus** (`soccer5771` f900–1439, s3) | Stage 2C `KDTO` | 4.074 s | **44.2 FPS** | **`2.35e-5 N`** | **`1.44e-6`** | **`-9.2e-9 m`** | **`3.2e-8 m/s`** | **`1.000`** |
| **Unitree G1** (`high_jump` 85f, `edit --mode jump_higher --scale 1.6`) | `JumpHigher` (`KDTO`) | 5.12 s | 16.6 FPS | **`1.18e-5 N`** | **`0.0`** | `-4.1e-9 m` | `2.9e-8 m/s` | `1.000` *(flight `18 -> 23`f, CoM `+47.0 cm`)* |
| **HighTorque PiPlus** (`high_jump` 128f, `edit --mode connect_standing`) | `ConnectStanding` (`KDTO`) | 4.38 s | 29.2 FPS | **`8.94e-6 N`** | **`0.0`** | `-3.8e-9 m` | `1.9e-8 m/s` | `0.912` *(smooth quintic splice)* |

Measured machine-readable reports are stored under [`docs/archive/evidence/`](docs/archive/evidence/) (including [`htmr-v3.0-release-verification.json`](docs/archive/evidence/htmr-v3.0-release-verification.json)).

---

## 3. CLI Usage & Environment Contracts

All subcommands can be invoked either through the unified `htmr <spark|emr|umr> ...` entrypoint or directly via `{spark,emr,umr}-native`.

### 3.1 `htmr spark` / `spark-native` (Kinodynamic Retargeting & Motion Editing)

```sh
# Full Stage 1 + Stage 2 (KTO -> ID -> KDTO) retargeting with feedforward torques & wrenches
htmr spark retarget --target g1 --motion sample_data/lafan1_smplx/dance1_subject2.npz \
  --smplx-dir /path/to/smplx --start 600 --frames 180 --stage kdto --out outputs/g1_kdto.npz

# Subsample 90 Hz mocap by stride 3 to 30 Hz and retarget onto HighTorque PiPlus (22 DoF)
htmr spark retarget --target piplus --motion /path/to/soccer5771-zup.npz \
  --start 900 --frames 540 --stride 3 --stage kdto --out outputs/piplus_kdto.npz

# Batch-retarget a folder of .npz / .bvh clips
htmr spark batch --target piplus --in-dir /path/to/clips --out-dir /path/to/out_npz --stage kdto

# Physics-consistent motion editing: ballistic jump scaling & smooth standing transitions
htmr spark edit --target g1 --motion jump.bvh --mode jump_higher --scale 1.6 --out outputs/g1_jump_1p6x.npz
htmr spark edit --target piplus --motion jump.bvh --mode connect_standing --prepend 24 --append 24 --out outputs/piplus_connected.npz

# Export calibrated Human URDF XML or run uncalibrated-vs-calibrated stage ablation
htmr spark calibrate --target g1 --motion clip.bvh --out-urdf outputs/human_calibrated.urdf
htmr spark eval --target g1 --motion clip.npz --frames 120 --out-report outputs/eval.json
```

Environment overrides (configs resolve automatically relative to `../share/htmr/configs/spark` in relocated bundles): `HTMR_CONFIG_DIR` / `SPARK_CONFIG_DIR`, `HTMR_ASSETS_DIR` / `SPARK_ASSETS_DIR`, `HTMR_BODY_MODELS_DIR` / `SPARK_BODY_MODELS_DIR`. Full manual: [`docs/spark/README.md`](docs/spark/README.md).

### 3.2 `htmr emr` / `emr-native` (Locomotion, Dexterous & HOI Differential-IK Suite)

```sh
# Locomotion retargeting (default deterministic profile, or opt-in AVX2/FMA --fast)
htmr emr retarget locomotion --motion /path/to/clip.npz --robot unitree_g1 --out-dir outputs/loco
htmr emr retarget locomotion --fast --fast-steps 2 --fast-tol 0.0002 --motion /path/to/clip.npz --robot piplus_40v_0908 --out-dir outputs/loco_fast

# Whole-body human-object interaction (HOI) and MANO dexterous hand retargeting
htmr emr retarget hoi --clips grab:s1/clip --method decoupled --max-frames 150
htmr emr retarget dexterous --clips s1/clip --methods contact_frax --max-frames 150

# Native evaluation, CPU video rendering, asset verification, and dataset preparation
htmr emr eval locomotion --run native=/path/to/results --out /path/to/eval
htmr emr eval hoi --run native=/path/to/hoi-run --clips grab:s1/clip --out /path/to/table
htmr emr visualize locomotion --result /path/to/result.npz --human --out /path/to/video.mp4
htmr emr setup fetch-assets --link-from /path/to/local-assets --no-download --check
```

Environment overrides for `emr-native`: `HTMR_CONFIG_DIR` / `EMR_CONFIG_DIR`, `HTMR_ASSETS_DIR` / `EMR_ASSETS_DIR`, `HTMR_DATA_DIR` / `EMR_DATA_DIR`, `HTMR_BODY_MODELS_DIR` / `EMR_BODY_MODELS_DIR`, `EMR_MANO_DIR`, `HTMR_OUTPUTS_DIR` / `EMR_OUTPUTS_DIR`, `HTMR_CACHE_DIR` / `EMR_CACHE_DIR`, and optional `HTMR_EMR_PROFILE=/path/to/profile.json` (disable profiling when measuring throughput).

### 3.3 `htmr umr` / `umr-native` (Mesh/Correspondence Retargeting & Viser Server)

```sh
htmr umr retarget --root /path/to/project --config configs/umr/robots/humanoid_retarget_unitree_g1_example.json --out /path/to/result.npz
htmr umr --help
```

---

## 4. Build, Test & Sealed Distribution

### 4.1 Configure, Build & Run Python-Free Tests

```sh
# Validate Rust Clarabel C-ABI solver workspace
cargo fmt --all -- --check
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace --locked

# Full UMR + EMR + SPARK C++20 build (supply environment-specific library paths via -C or -DCMAKE_PREFIX_PATH)
native/packaging/configure_full_build.sh /absolute/build -C /absolute/dependency-cache.cmake -DHTMR_ENABLE_SPARK=ON
cmake --build /absolute/build -j8

# Enforce zero-Python execution during CTest
env PATH=/absolute/python-denial-bin:/usr/bin:/bin \
  PYTHONHOME=/__no_python__ PYTHONPATH=/__no_python__ \
  ctest --test-dir /absolute/build --output-on-failure -j4
```

Key CMake feature flags:
- `HTMR_ENABLE_EMR` (`ON`): Build `emr-native` and shared kinematics/motion/QP libraries.
- `HTMR_ENABLE_SPARK` (`ON`): Build `spark-native` and the 5-layer `htmr-spark-{contracts,math,core,io,service}` targets (`Pinocchio`, `IPOPT`, `Coal`/`HPP-FCL`, `URDFDOM`).
- `HTMR_EMR_FAST_BACKEND` (`ON` on GNU/Clang `x86_64`): Build isolated opt-in `--fast` AVX2/FMA QP solver.
- `HTMR_ENABLE_EMR_HOI` (`ON`): Build HOI pipeline (requires explicit pinned `HTMR_HOI_SVD_LIBRARY`; set `OFF` for locomotion/SPARK-only builds).

### 4.2 Assemble & Verify a Sealed Relocatable Linux Bundle

```sh
PATCHELF=/usr/bin/patchelf HTMR_FFMPEG=/usr/bin/ffmpeg \
  native/packaging/install_bundle.sh /absolute/build /absolute/htmr-release
native/packaging/audit_bundle.sh /absolute/htmr-release

cp -a /absolute/htmr-release /tmp/htmr-relocated
env -i HOME=/tmp PATH=/usr/bin:/bin /tmp/htmr-relocated/bin/htmr --version
env -i HOME=/tmp PATH=/usr/bin:/bin /tmp/htmr-relocated/bin/htmr spark --version
env -i HOME=/tmp PATH=/usr/bin:/bin /tmp/htmr-relocated/bin/htmr emr --help
```

See [`native/packaging/README.md`](native/packaging/README.md) for `.htmr_sha` runtime manifest verification, license collection, optional `--gpu-cubin` sealing, and `strace` isolation audits (`audit_trace.sh`).

---

## 5. Extending HT-MR & Repository Layout

### Onboarding a New Humanoid Robot
- **For `spark-native`**: Place a floating-base URDF (with link `<inertial>` tags, joint `<limit effort="..." velocity="..."/>`, and `.STL`/`.OBJ` foot meshes) under `assets/robots/<vendor>_<model>/` and create `configs/spark/robots/<robot>.json` following [`configs/spark/README.md`](configs/spark/README.md) (or register a custom `spark::RobotProvider` with `spark::RobotRegistry` for programmatic/synthetic targets). Pass `--target <robot>` (or `--robot <robot>`) to any `htmr spark` subcommand; wrist rotational DoFs and rectangular sole support half-extents $(X, Y)$ are inferred automatically at startup.
- **For `emr-native`**: Place robot URDF/MJCF assets under `assets/robots/<vendor>_<model>/`, add robot kinematics and sphere/capsule/floor collision specs under `configs/emr/robots/<robot>.json`, and add task mappings under `configs/emr/locomotion/`.

### Directory Layout

- `Cargo.toml`, `Cargo.lock`: Root Rust workspace governing `native/solvers/clarabel_runtime` (`htmr-clarabel-runtime`) and `native/solvers/clarabel_legacy` (`htmr-clarabel-legacy`).
- `native/app`: Unified top-level `htmr` CLI dispatcher (`htmr <spark|emr|umr> ...`).
- `native/common`: Shared cross-platform foundation (`htmr-common-platform`, pure-Eigen `htmr-common-io` BVH reader, and `htmr-runtime` ELF sealing library).
- `native/umr`: `umr-native` modular CMake build (`cmake/`), core workflow (`src/`, `include/umr/`), static viewer assets (`assets/`), and tests (`tests/`).
- `native/emr`: `emr-native` command families (`locomotion`, `dexterous`, `hoi`, `eval`, `vis`, `setup`, `data`, `piplus`) with isolated `<module>/tests/` suites (see [`native/emr/README.md`](native/emr/README.md)).
- `native/spark`: `spark-native` 5-layer unidirectional architecture (`contracts`, `math`, `core`, `io`, `service`, `cli`) and `tests/` suite (see [`docs/spark/README.md`](docs/spark/README.md)).
- `native/solvers`, `native/third_party`: Rust Clarabel C-ABI crates and vendored C/C++ libraries (`elastiqp`, `sleef`, `svml`, `scipy-ckdtree`).
- `native/packaging`: Linux ELF sealing, transitive closure bundler, license collector, and `strace` audit scripts (see [`native/packaging/README.md`](native/packaging/README.md)).
- `configs/{umr,emr,spark}`: Shipped robot, task, collision, dataset, and benchmark configurations.
- `assets/robots/`: Standardized `<vendor>_<model>` robot MJCF/URDF descriptions and meshes (`unitree_g1`, `unitree_h2`, `hightorque_piplus_40v`, `hightorque_piplus_pro`, `booster_k1`, `engineai_t800`, `mimickit_humanoid`), plus `assets/smplx_parts_segm.npz`.
- `tests/fixtures/{emr,umr}`: Isolated binary and JSON numerical regression fixtures.
- `docs/`: Documentation index ([`docs/README.md`](docs/README.md)), cross-subsystem architecture ([`docs/architecture/README.md`](docs/architecture/README.md)), SPARK specifications ([`docs/spark/`](docs/spark/)), media ([`docs/media/`](docs/media/)), and historical archives ([`docs/archive/`](docs/archive/)).
