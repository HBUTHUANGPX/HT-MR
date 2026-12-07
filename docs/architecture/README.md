# HT-MR Unified Architecture & Cross-Subsystem Contracts

HT-MR is a zero-Python **C++20 / Rust** humanoid and dexterous motion-retargeting system organized around a single unified CLI dispatcher (`htmr`), three symmetric native subsystems (`native/umr/`, `native/emr/`, `native/spark/`), a shared cross-platform foundation (`native/common/`), and isolated optimization solver backends (`native/solvers/`, `native/third_party/elastiqp/`).

## 1. Repository Blueprint

```text
HT-MR/
├── CMakeLists.txt                   # Root CMake entry (options, CTest assertions, runtime finalizer)
├── Cargo.toml / Cargo.lock          # Rust workspace (htmr-clarabel-runtime, htmr-clarabel-legacy)
├── assets/
│   ├── robots/                      # Canonical <vendor>_<model> URDF/MJCF & mesh packages
│   │   ├── unitree_g1/
│   │   ├── unitree_h2/
│   │   ├── hightorque_piplus_40v/
│   │   ├── hightorque_piplus_pro/
│   │   ├── booster_k1/
│   │   ├── engineai_t800/
│   │   └── mimickit_humanoid/
│   └── smplx_parts_segm.npz         # Native NumPy SMPL-X face-part segmentation array
├── configs/
│   ├── umr/                         # UMR retargeting defaults & per-robot JSON schemas
│   ├── emr/                         # EMR robots, collision YAML, datasets & benchmark manifests
│   └── spark/                       # SPARK robot kinematics/dynamics & sole mesh specifications
├── native/
│   ├── app/                         # Unified top-level `htmr` CLI facade (execv domain dispatch)
│   ├── common/                      # htmr-common-platform, htmr-common-io (BVH), htmr-runtime seal
│   ├── solvers/                     # Rust Clarabel C-ABI crates (clarabel_runtime, clarabel_legacy)
│   ├── third_party/                 # Vendored C/C++ libraries (elastiqp, sleef, svml, scipy-ckdtree)
│   ├── umr/                         # UMR engine (cmake/, include/umr/, src/, assets/, tests/)
│   ├── emr/                         # EMR engine (<module>/ production code + <module>/tests/)
│   ├── spark/                       # SPARK 5-layer engine (contracts, math, core, io, service, cli)
│   └── packaging/                   # Linux ELF .htmr_sha sealing, bundle installer & strace auditor
├── sample_data/                     # Small smoke-test clips (LAFAN1 SMPL-X, GRAIL, humanoid)
├── tests/fixtures/                  # Isolated binary/JSON regression fixtures (emr/, umr/)
└── docs/
    ├── architecture/                # Cross-subsystem architecture & binary data contracts
    ├── spark/                       # SPARK user manual & mathematical specification
    ├── media/                       # Visual demonstration GIFs & figures
    └── archive/                     # Frozen historical release notes, parity evidence & designs
```

## 2. Unidirectional Layering & Process Isolation

```mermaid
flowchart TD
  CLI["native/app/htmr (Unified CLI Dispatcher)"]
  UMR["native/umr/umr-native"]
  EMR["native/emr/emr-native"]
  SPARK["native/spark/spark-native"]
  CLARABEL["native/solvers/clarabel_* (Rust C-ABI)"]
  ELASTIQP["native/third_party/elastiqp (Dual Active-Set / IPM QP)"]
  COMMON["native/common/ (htmr-common-platform, htmr-common-io, htmr-runtime)"]

  CLI -->|execv| UMR
  CLI -->|execv| EMR
  CLI -->|execv| SPARK
  UMR --> CLARABEL
  UMR --> COMMON
  EMR --> ELASTIQP
  EMR --> COMMON
  SPARK --> ELASTIQP
  SPARK --> COMMON
```

- **Process-Level BLAS/LAPACK Isolation**: `htmr <spark|emr|umr> ...` resolves the sibling domain binary (`spark-native`, `emr-native`, `umr-native`) via `htmr::common::executable_path()` and dispatches with `execv`. Each subsystem runs in its own isolated address space so UMR's dual-BLAS/ATen providers, EMR's frozen IEEE-754 / SLEEF arithmetic, and SPARK's Pinocchio + IPOPT/MUMPS stack never collide.
- **Compiler-Enforced Unidirectional Targets**:
  - `native/common` depends only on the C++20 standard library (`htmr-common-platform`), `Eigen3` (`htmr-common-io`), and `OpenSSL::Crypto` (`htmr-runtime`).
  - `native/spark` enforces `cli` $\to$ `service` $\to$ `core` & `io` $\to$ `math` $\to$ `contracts` with strict `PUBLIC`/`PRIVATE` CMake target visibility.
  - All first-party headers use target-rooted includes (`"common/..."`, `"umr/..."`, `"emr/..."`, `"spark/..."`) with zero cross-directory `../` relative includes and zero global-scope namespace aliases in headers.

## 3. Coordinate Frame & `.npz` Trajectory Conventions

All three subsystems operate in a right-handed **Z-up** world frame ($+X$ forward, $+Y$ left, $+Z$ up; gravity $\mathbf{g} = [0, 0, -9.81]^\top\,\text{m/s}^2$) and serialize floating-base root poses with **scalar-first `wxyz` unit quaternions**:

$$\mathbf{q}_{\text{base}} = [p_x,\; p_y,\; p_z,\; q_w,\; q_x,\; q_y,\; q_z]^\top \in \mathbb{R}^7$$

| Subsystem | Primary Pose Array | Generalized Dynamics Arrays | Metadata Arrays |
| :--- | :--- | :--- | :--- |
| **UMR** (`umr-native`) | `qpos` `(T, 7 + nj)` `float64` | — | `fps`, `joint_names`, `robot_xml`, contact/slot fields |
| **EMR** (`emr-native`) | `q` `(T, 7 + nj)` `float64` | — | `fps`, `joint_names`, `clip_params` |
| **SPARK** (`spark-native`) | `qpos` `(T, 7 + nj)` `float64` | `qvel` `(T, 6 + nj)`, `qacc` `(T, 6 + nj)`, `torques` `(T, nj)`, `contact_wrenches` `(T, 12)` | `contact_labels` `(T, 2)`, `fps`, `joint_names`, `robot_name` |

## 4. Unified Environment Variable Contract

In relocated Linux bundles, configuration directories resolve automatically relative to `<exe_dir>/../share/htmr/configs/{umr,emr,spark}`. Explicit environment overrides follow a unified `HTMR_*` primary naming convention with subsystem-specific fallbacks:

| Primary Variable | Subsystem-Specific Overrides | Purpose |
| :--- | :--- | :--- |
| `HTMR_CONFIG_DIR` | `SPARK_CONFIG_DIR`, `EMR_CONFIG_DIR` | Root configuration directory (`configs/` or subsystem config root) |
| `HTMR_ASSETS_DIR` | `SPARK_ASSETS_DIR`, `EMR_ASSETS_DIR` | Robot URDF/MJCF and mesh root (`assets/`) |
| `HTMR_DATA_DIR` | `EMR_DATA_DIR` | Motion dataset root (`datasets/` and `raw_datasets/`) |
| `HTMR_BODY_MODELS_DIR` | `SPARK_BODY_MODELS_DIR`, `EMR_BODY_MODELS_DIR` | Human body model directory (`SMPLX_NEUTRAL.npz`, SOMA assets) |
| `HTMR_OUTPUTS_DIR` | `EMR_OUTPUTS_DIR` | Default output root directory |
| `HTMR_CACHE_DIR` | `EMR_CACHE_DIR` | Persistent preprocessing/feature cache directory |

## 5. Dot-Hierarchical CTest Suite

Every CTest in the repository follows `<domain>.<case>` naming so individual domains can be filtered deterministically via `ctest -R "^<domain>\."`:

- `repository.*`: Source-tree hygiene gates (`repository.no_python`).
- `deployment.*`: Linux `.htmr_sha` runtime hash verification, resource manifest sealing, relocation tamper rejection, and `strace` filter checks.
- `app.*`: Unified `htmr` top-level CLI flags and `spark`/`emr`/`umr` domain dispatch tests.
- `elastiqp.*`: Dual Active-Set, PDAL, IPM, Ruiz equilibration, and C-ABI solver tests.
- `umr.*`: Clarabel Rust FFI ABI, dual-BLAS isolation, Viser tasks/buffers, mesh/contact kernels, and CPU/CUDA device self-tests.
- `emr.*`: Locomotion, dexterous, HOI, PiPlus URDF export/FK, config registry, and IEEE-754 reference tests.
- `spark.*`: Contracts/math invariants, Stage 1 calibration + SQP IK, Stage 2 `KTO`/`ID QP`/`KDTO`, motion editing, and CLI workflows.
