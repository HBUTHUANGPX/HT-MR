# Native EMR Engine (`native/emr/`)

`emr-native` is the standalone C++20 differential-IK and ElastiQP Dual Active-Set retargeting, setup, evaluation, and visualization dispatcher in HT-MR.

## Module Layout

| Directory | CMake Targets | Responsibility |
| :--- | :--- | :--- |
| `include/`, `src/` | `htmr-emr-math`, `htmr-emr-primitives`, `htmr-emr-preprocess` | Rotation primitives, SLEEF / isolated MKL math kernels, and trajectory preprocessing. |
| `kinematics/`, `piplus/` | `htmr-emr-kinematics`, `htmr-export-piplus-urdf` | Analytic URDF forward kinematics, geometric Jacobians, mimic joints, and PiPlus MJCF-to-URDF verification. |
| `solver/` | `htmr-emr-qp`, `htmr-emr-fast-backend` | ElastiQP 0.2.1 Dual Active-Set wrapper and isolated AVX2/FMA incremental `FAST` solver backend. |
| `diffik/` | `htmr-emr-diffik` | Weighted least-squares QP row assembly, initial pose convergence, and floating-base quaternion integration. |
| `config/` | `htmr-emr-config` | Robot/task JSON & YAML schema loading and relocated `share/htmr/configs/emr` root discovery. |
| `human/`, `io/` | `htmr-emr-human`, `htmr-emr-smplx`, `htmr-emr-motion`, `htmr-emr-result` | SMPL-X and SOMA motion loaders, canonical frame preparation, and `.npz` trajectory serialization. |
| `locomotion/` | `htmr-emr-locomotion-rows`, `htmr-emr-runner`, `htmr-emr-locomotion-cli` | Locomotion task/floor/capsule/sphere-collision rows, multi-clip `LocomotionRunner`, and `--fast` mode. |
| `dexterous/` | `htmr-emr-dexterous-*`, `htmr-emr-dexterous-cli` | Dexterous hand retargeting, cluster bounds, interaction-mesh residuals, and surface contact preparation. |
| `hoi/` | `htmr-emr-hoi*`, `htmr-emr-hoi-cli` | Hand-object interaction (HOI) stages, object trajectory fitting, and decoupled whole-body/hand execution. |
| `setup/`, `geometry/` | `htmr-emr-sphere-fit`, `htmr-emr-setup` | Collision sphere/capsule fitting, floor-point extraction, thumb-map fitting, and composite robot assembly. |
| `eval/`, `vis/`, `data/` | `htmr-emr-evaluation`, `htmr-emr-vis`, `htmr-emr-data` | Kinematic/contact evaluation metrics, pure-CPU software rendering, and dataset conversion pipelines. |
| `cli/` | `htmr-emr-native` (`emr-native`) | Thin unified CLI entry (`retarget`, `eval`, `visualize`, `setup`, `data`, `tools`). |

## Contracts & Configuration

- **Test & Fixture Isolation**: Production library sources reside at `<module>/*.{hpp,cpp}`, module unit/replay tests are isolated under `<module>/tests/`, and regression fixtures reside under `../../tests/fixtures/emr/`.
- **Configuration Discovery**: `HTMR_CONFIG_DIR` / `EMR_CONFIG_DIR` $>$ `<repo>/configs/emr` $>$ `<exe>/../share/htmr/configs/emr`.
- **Asset & Data Roots**: Controlled via `HTMR_EMR_ROOT`, `HTMR_ASSETS_DIR` / `EMR_ASSETS_DIR`, `HTMR_DATA_DIR` / `EMR_DATA_DIR`, `HTMR_BODY_MODELS_DIR` / `EMR_BODY_MODELS_DIR`, `HTMR_OUTPUTS_DIR` / `EMR_OUTPUTS_DIR`, and `HTMR_CACHE_DIR` / `EMR_CACHE_DIR`.
- **`FAST` Mode Contract**: `LocomotionRunner` validates `RunnerOptions` on construction—`fast_steps` ($\in \{1, 2\}$) and `fast_tol` ($> 0$) require `fast = true` and an AVX2/FMA-capable x86-64 build (`fast_solver_available()`). Default mode remains bit-exact and isolated from `FAST` thread-local state.
