# HT-MR Native SPARK (`spark-native`)

`native/spark/` implements skeleton-parameter aligned **kinodynamic** human-to-humanoid motion retargeting and physics-consistent motion editing in pure **C++20**. Given a human motion clip (`SMPL-X` `.npz`, `SOMA` `.npz`, or `LAFAN1`/`SOMA` `.bvh`) and a floating-base humanoid URDF, `spark-native` computes trajectories $(\mathbf{q}, \mathbf{v}, \mathbf{a}, \bm{\tau}_j, \mathbf{w}_L, \mathbf{w}_R)$ that simultaneously satisfy full rigid-body equations of motion, 6D rectangular Contact Wrench Cone (CWC) feasibility, non-slip stance contact, joint/velocity/torque limits, and self-collision avoidance.

## 1. Pipeline Architecture

```text
Human Motion (.npz SMPL-X / SOMA, or .bvh)
   │
   ▼  [Stage 1A/B: Skeleton-Parameter Alignment — core/human_urdf.{hpp,cpp}]
Explicit Human URDF in Aligned Frame A + 5-Group Geometric Calibration
(EE Alignment, Scalar Arm Scaling, 3D Leg Replacement, Main-Body Affine Shear, s_root)
   │
   ▼  [Stage 1C: Constrained Differential SQP IK — core/ik.{hpp,cpp}]
Kinematic Seed q_IK[0..T-1]  (Pinocchio FK/Jacobians + ElastiQP + Armijo line search)
   │
   ▼  [Stage 2A: Kinematic Trajectory Optimization (KTO) — core/kto.{hpp,cpp}]
Time-Consistent Smooth Kinematics (q_KTO, v_KTO, a_KTO)
(IPOPT + MUMPS on SO(3) tangent space: Lie-group Euler integration, stance z=0, no-slip, collision)
   │
   ▼  [Stage 2B: Per-Frame Convex Inverse Dynamics QP (ID) — core/id_qp.{hpp,cpp}]
Dynamically Feasible Warm-Start (a_ID, tau_ID, w_L, w_R)
(ElastiQP with Pinocchio CRBA M(q) + RNEA H(q,v), 17-row linear CWC, torque bounds)
   │
   ▼  [Stage 2C: Full Kinodynamic Trajectory Optimization (KDTO) — core/kdto.{hpp,cpp}]
Jointly Optimal Whole-Body Trajectory (q*, v*, a*, tau*, w_L*, w_R*)
(Dimensionless reduced-coordinate IPOPT + analytical Pinocchio computeRNEADerivatives)
   │
   ▼  [Export / Motion Editing — core/edit.{hpp,cpp}, io/motion_io.{hpp,cpp}]
HT-MR / RL Reference Bundle (.npz) + JumpHigher / ConnectStanding Editing
```

## 2. Unidirectional Layering & Source Targets (`native/spark/`)

`native/spark/` enforces compiler-checked unidirectional CMake target boundaries (`cli` $\to$ `service` $\to$ `core` & `io` $\to$ `math` $\to$ `contracts`):

| CMake Target | Directory & Modules | Contract & Responsibility | PUBLIC Dependencies |
| :--- | :--- | :--- | :--- |
| `htmr-spark-contracts` | `contracts/{constants,skeleton,options,trajectory}.hpp`, `contracts/contracts.cpp` | Compile-time dimension constants (`static_assert`), strongly-typed immutable `Options`/`Config` structs with `.validate()`, `StageObserver` non-intrusive telemetry hook, and trajectory/skeleton data contracts | `Eigen3::Eigen` |
| `htmr-spark-math` | `math/{cwc,so3,mesh_aabb}.{hpp,cpp}` | 17-row linear 6D Contact Wrench Cone ($\mathbf{C}_{\text{CWC}}\mathbf{w} \le \mathbf{0}$), `SO(3)` Rodrigues/Euler/affine-shear/minimum-jerk math, and binary/ASCII `.STL`/`.OBJ` sole AABB geometry | `htmr-spark-contracts` |
| `htmr-spark-core` | `core/{robot_spec,human_urdf,ik,id_qp,kto,kdto,trajectory_metrics,edit}.{hpp,cpp}` | `RobotProvider` / `RobotRegistry` factory (including `make_synthetic_biped_spec()`), pre-cached frame/joint index tables, zero-allocation hot-path `IK`, `KTO`, `ID QP`, `KDTO`, shared trajectory residual metrics, and physics-consistent motion editing | `htmr-spark-math`, `Pinocchio` (`htmr-common-platform`, `nlohmann_json`, `elastiqp`, `ipopt` `PRIVATE`) |
| `htmr-spark-io` | `io/motion_io.{hpp,cpp}` | Isolated disk codec for `SMPL-X` / `SOMA` / `BVH` ingestion (`htmr-common-io`), right-handed rest-frame assembly, contact phase detection, and `.npz` export | `htmr-spark-math` (`htmr-common-io`, `htmr-common-platform`, `htmr-emr-{motion,result}` `PRIVATE`) |
| `htmr-spark-service` | `service/workflows.{hpp,cpp}` | Request/outcome orchestration (`run_calibrate`, `run_retarget`, `run_batch`, `run_edit`, `run_eval`) | `htmr-spark-core`, `htmr-spark-io` |
| `spark-native` | `cli/spark_main.cpp` | Thin CLI parser (`calibrate`, `retarget`, `batch`, `edit`, `eval`) accepting `--target <name>` (or `--robot <name>`) | `htmr-spark-service` |

## 3. CLI Reference (`spark-native`)

### Single-Clip Kinodynamic Retargeting (`retarget`)
```sh
# Unitree G1 (29-DoF, N_EE = 4) from SMPL-X .npz
spark-native retarget \
  --robot g1 \
  --motion sample_data/lafan1_smplx/dance1_subject2.npz \
  --smplx-dir /path/to/smplx_models \
  --start 600 --frames 180 \
  --stage kdto \
  --out outputs/g1_dance_kdto.npz \
  --out-report outputs/g1_dance_report.json

# HighTorque PiPlus (22-DoF, N_EE = 2) from 90 Hz clip subsampled by stride 3 to 30 Hz
spark-native retarget \
  --robot piplus \
  --motion /path/to/soccer5771-zup.npz \
  --start 900 --frames 540 --stride 3 \
  --stage kdto \
  --out outputs/piplus_soccer_kdto.npz
```
Supported `--stage` values: `ik` (Stage 1 only), `kto` (Stage 1 + 2A), `id` (Stage 1 + 2A + 2B), `kdto` (default, full Stage 1 + 2A + 2B + 2C).

### Batch Directory Retargeting (`batch`)
```sh
spark-native batch \
  --robot piplus \
  --in-dir /path/to/input_clips \
  --out-dir /path/to/output_npz \
  --stage kdto \
  --out-report /path/to/batch_summary.json
```
Recursively discovers `.npz` and `.bvh` clips under `--in-dir` and mirrors relative paths to `.npz` under `--out-dir` (pass `--continue-on-error` to record per-clip failures without aborting).

### Physics-Consistent Motion Editing (`edit`)
```sh
# Amplify aerial jump height by 1.6x (resamples flight duration by sqrt(alpha_CoM) at fixed dt)
spark-native edit \
  --robot g1 --motion /path/to/jump.bvh \
  --mode jump_higher --scale 1.6 \
  --out outputs/g1_jump_1p6x.npz

# Splice smooth natural standing segments before and after a dynamic motion
spark-native edit \
  --robot piplus --motion /path/to/jump.bvh \
  --mode connect_standing --prepend 24 --append 24 \
  --out outputs/piplus_jump_connected.npz
```

### Calibration Export & Stage-by-Stage Evaluation (`calibrate`, `eval`)
```sh
spark-native calibrate --robot g1 --motion clip.bvh --out-urdf outputs/human_calibrated.urdf
spark-native eval --robot g1 --motion clip.npz --frames 120 --out-report outputs/eval.json
```

### Environment Variables & Relocated Discovery
- `HTMR_CONFIG_DIR` / `SPARK_CONFIG_DIR`: Robot JSON config directory (default search: `--repo <dir>/configs/spark` $\to$ `./configs/spark` $\to$ `<exe_dir>/../share/htmr/configs/spark`).
- `HTMR_ASSETS_DIR` / `SPARK_ASSETS_DIR`: Robot URDF & foot mesh root directory (fallback: `EMR_ASSETS_DIR` $\to$ package root).
- `HTMR_BODY_MODELS_DIR` / `SPARK_BODY_MODELS_DIR`: Directory containing `SMPLX_NEUTRAL.npz` (fallback: `SPARK_SMPLX_DIR` $\to$ `EMR_BODY_MODELS_DIR`).

## 4. Output `.npz` Binary Contract & Downstream RL Integration

| Key | Shape | Dtype | Convention & Semantics |
| :--- | :--- | :---: | :--- |
| `qpos` | `(T, 7 + nj)` | `float64` | `[px, py, pz, qw, qx, qy, qz, joints...]` (scalar-first `wxyz` root quaternion in Z-up world) |
| `qvel` | `(T, 6 + nj)` | `float64` | `[vx_b, vy_b, vz_b, wx_b, wy_b, wz_b, djoints...]` (body-local spatial velocity + joint velocities) |
| `qacc` | `(T, 6 + nj)` | `float64` | Generalized accelerations $\mathbf{a}[k]$ consistent with Pinocchio `FreeFlyer` dynamics |
| `torques` | `(T, nj)` | `float64` | Dynamically consistent feedforward actuated joint torques $\bm{\tau}_j[k]$ ($\text{N}\cdot\text{m}$) |
| `contact_wrenches` | `(T, 12)` | `float64` | `[f_Lx, f_Ly, f_Lz, tau_Lx, tau_Ly, tau_Lz, f_Rx, ...]` in operational sole local frames |
| `contact_labels` | `(T, 2)` | `int32` | `[left_phase, right_phase]`: `0 = Swing`, `1 = FirstContact`, `2 = Stance` |
| `fps` | `(1,)` | `float64` | Output sequence frame rate (Hz) |
| `joint_names` | `(nj,)` | `<U...` | Actuated joint names in URDF joint order |
| `robot_name` | `(1,)` | `<U...` | Target robot identifier (`unitree_g1`, `piplus_40v_0908`, etc.) |

When consuming `torques` in a downstream RL policy tracker (e.g., `BeyondMimic`), formulate the exponential torque-tracking reward with a negative exponent:

$$r_{\tau_j} = \exp\!\left(-\frac{\|\bm{\tau}_j^{\text{sim}} - \bm{\tau}_j^{\text{KDTO}}\|_2^2}{n_j\,\sigma_\tau}\right)$$

## 5. Extending SPARK to a New Humanoid Robot

1. Provide a floating-base URDF with `<inertial>` mass/inertia tags on all links, `<limit lower="..." upper="..." effort="..." velocity="..."/>` on all actuated joints, and `.STL` or `.OBJ` foot sole meshes.
2. Add `configs/spark/robots/<robot_name>.json` following [`configs/spark/README.md`](../../configs/spark/README.md) (mapping the 14 `keyframes`, `foot_meshes`, `ankle_sole_offset_z`, `tpose_joint_overrides`, `standing_joint_overrides`, optional physiological `joint_limit_overrides`, and `collision_pairs`), or register an in-memory `spark::RobotProvider` via `spark::RobotRegistry::register_provider(...)`.
3. Verify calibration and full KDTO retargeting (`--target` and `--robot` are interchangeable):
   ```sh
   spark-native calibrate --target configs/spark/robots/<robot_name>.json --motion clip.bvh --out-urdf /tmp/human_cal.urdf
   spark-native eval --target configs/spark/robots/<robot_name>.json --motion clip.bvh --frames 60
   ```
4. For mathematical formulations and solver internals, see [`mathematical-specification.md`](mathematical-specification.md).
