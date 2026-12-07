# HT-MR Native SPARK (`spark-native`)

`native/spark/` implements **SPARK: Skeleton-Parameter Aligned Retargeting on Humanoid Robots with Kinodynamic Trajectory Optimization** ([arXiv:2603.11480](https://arxiv.org/pdf/2603.11480)) in pure **C++20** with zero Python runtime or build-time files. Together with `umr-native` and `emr-native`, `spark-native` forms the third unified production CLI for **HT-MR v3.0**, adding full floating-base whole-body dynamics, Contact Wrench Cone (CWC) feasibility, and physically consistent feedforward joint torques.

## 1. Pipeline Overview

```text
Human Motion (.npz SMPL-X / SOMA, or .bvh LAFAN1 / SOMA)
   │
   ▼  [Stage 1A/B: Skeleton-Parameter Alignment — human_urdf.{hpp,cpp}]
Explicit Human URDF in Aligned Frame A + 5-Group Geometric Calibration
(EE Offsets, Scalar Arm Scaling, 3D Leg Replacement, Main-Body Affine Shear, s_root)
   │
   ▼  [Stage 1C: Constrained Differential SQP IK — ik.{hpp,cpp}]
Kinematic Seed q_IK[0..T-1]  (ElastiQP + Armijo line search, uniform weights 1.0)
   │
   ▼  [Stage 2A: Kinematic Trajectory Optimization (KTO) — kto.{hpp,cpp}]
Time-Consistent Smooth Kinematics (q_KTO, v_KTO, a_KTO)
(IPOPT + MUMPS on SO(3) tangent space: Euler integration, holonomic stance z=0, no-slip, collision)
   │
   ▼  [Stage 2B: Per-Frame Convex Inverse Dynamics QP (ID) — id_qp.{hpp,cpp}]
Dynamically Feasible Warm-Start (a_ID, tau_ID, w_L, w_R)
(ElastiQP with Pinocchio CRBA M(q) + RNEA H(q,v), 17-row CWC, torque limits)
   │
   ▼  [Stage 2C: Full Kinodynamic Trajectory Optimization (KDTO) — kdto.{hpp,cpp}]
Jointly Optimal Whole-Body Trajectory (q*, v*, a*, tau*, w_L*, w_R*)
(Dimensionless reduced-coordinate IPOPT + analytical Pinocchio computeRNEADerivatives)
   │
   ▼  [Export / Motion Editing — edit.{hpp,cpp}, motion_io.{hpp,cpp}]
HT-MR / RL Reference Bundle (.npz) + JumpHigher / ConnectStanding Editing
```

## 2. Source Module Map (`native/spark/`)

| Module | Responsibility | Key Solver / Library |
| :--- | :--- | :--- |
| `mesh_aabb.{hpp,cpp}` | Binary/ASCII `.STL` & `.OBJ` parser extracting rectangular foot sole half-extents $(X, Y)$ | Pure C++20 |
| `robot_spec.{hpp,cpp}` | Pinocchio `FreeFlyer` URDF loader, wrist DoF counter, sole frames, limits, relocated root resolver | Pinocchio + `nlohmann_json` |
| `motion_io.{hpp,cpp}` | Unified `SMPL-X` `.npz` + `SOMA` `.npz` + `BVH` loader, right-handed $SO(3)$ rest builder, contact detector, `.npz` writer | Eigen + `htmr-emr-motion` |
| `human_urdf.{hpp,cpp}` | Aligned-frame Human URDF builder, XML serializer, 5-group calibration, $SO(3)$ generalized replay | Eigen + Pinocchio URDF |
| `ik.{hpp,cpp}` | Stage 1C constrained Gauss-Newton SQP IK with physiological joint & velocity bounds | Pinocchio + `ElastiQP` |
| `cwc.{hpp,cpp}` | Exact 17-row linear Caron-Pham-Nakamura 6D Rectangular Contact Wrench Cone $\mathbf{C}_{\text{CWC}}\mathbf{w} \le \mathbf{0}$ | Eigen |
| `kto.{hpp,cpp}` | Stage 2A sliding-window Kinematic TO with analytical `LOCAL` frame velocity & Lie group derivatives | Pinocchio + `IPOPT` |
| `id_qp.{hpp,cpp}` | Stage 2B per-frame convex Inverse Dynamics QP solving $(a, \tau_j, w_L, w_R)$ | Pinocchio CRBA/RNEA + `ElastiQP` |
| `kdto.{hpp,cpp}` | Stage 2C dimensionless reduced-coordinate full Kinodynamic TO with `computeRNEADerivatives` | Pinocchio + `IPOPT` |
| `edit.{hpp,cpp}` | `edit_jump_higher` ($\sqrt{\alpha_{\text{CoM}}}$ flight resampling) and `edit_connect_standing` (minimum-jerk splice) | KTO $\to$ ID $\to$ KDTO |
| `spark_main.cpp` | Production CLI `spark-native` (`calibrate`, `retarget`, `batch`, `edit`, `eval`) | All above |

## 3. CLI Usage (`spark-native`)

### Single-Clip Kinodynamic Retargeting
```sh
# Retarget SMPL-X clip to Unitree G1 (29-DoF) through full KDTO
spark-native retarget \
  --robot g1 \
  --motion sample_data/lafan1_smplx/dance1_subject2.npz \
  --smplx-dir /path/to/smplx_models \
  --frames 180 \
  --stage kdto \
  --out outputs/g1_dance_kdto.npz \
  --out-report outputs/g1_dance_report.json

# Retarget BVH clip to HighTorque PiPlus (22-DoF)
spark-native retarget \
  --robot piplus \
  --motion /path/to/jumps1_subject1.bvh \
  --start 305 --frames 140 \
  --stage kdto \
  --out outputs/piplus_jumps_kdto.npz
```

### Batch Directory Retargeting
```sh
spark-native batch \
  --robot piplus \
  --in-dir /path/to/bvh_or_smplx_clips \
  --out-dir /path/to/retargeted_npz \
  --stage kdto \
  --out-report /path/to/batch_summary.json
```

### Physics-Consistent Motion Editing
```sh
# 1. Amplify aerial jump height by 1.6x (auto-resamples flight duration by sqrt(alpha_CoM) at fixed dt)
spark-native edit \
  --robot g1 \
  --motion /path/to/high_jump.bvh \
  --mode jump_higher --scale 1.6 \
  --out outputs/g1_jump_1p6x.npz

# 2. Prepend/append smooth natural standing transitions around a dynamic clip
spark-native edit \
  --robot piplus \
  --motion /path/to/high_jump.bvh \
  --mode connect_standing --prepend 24 --append 24 \
  --out outputs/piplus_jump_connected.npz
```

### Calibration Inspection & Full Ablation Evaluation
```sh
# Export calibrated Human URDF XML + 5-group scaling report
spark-native calibrate --robot g1 --motion clip.bvh --out-urdf outputs/human_calibrated.urdf

# Run Uncalibrated IK vs Calibrated IK -> KTO -> ID QP -> KDTO benchmark
spark-native eval --robot g1 --motion clip.npz --frames 120 --out-report outputs/eval.json
```

## 4. Output `.npz` Contract & Stage 3 RL Integration

Every trajectory `.npz` written by `save_spark_npz` contains:

| Array Key | Shape | Dtype | Convention & Description |
| :--- | :--- | :---: | :--- |
| `qpos` | `(T, 7 + nj)` | `float64` | `[px, py, pz, qw, qx, qy, qz, joints...]` (**HT-MR / MuJoCo scalar-first quaternion**) |
| `qvel` | `(T, 6 + nj)` | `float64` | `[vx_b, vy_b, vz_b, wx_b, wy_b, wz_b, djoints...]` (body-local spatial twist + joint velocities) |
| `qacc` | `(T, 6 + nj)` | `float64` | Generalized accelerations $\mathbf{a}[k]$ consistent with Pinocchio `FreeFlyer` RNEA |
| `torques` | `(T, nj)` | `float64` | Dynamically consistent feedforward actuated joint torques $\bm{\tau}_j[k]$ ($\text{N}\cdot\text{m}$) |
| `contact_wrenches` | `(T, 12)` | `float64` | `[f_Lx, f_Ly, f_Lz, tau_Lx, tau_Ly, tau_Lz, f_Rx, ...]` in sole local frames |
| `contact_labels` | `(T, 2)` | `int32` | `[left_phase, right_phase]`: `0 = Swing`, `1 = FirstContact`, `2 = Stance` |
| `fps` | `(1,)` | `float64` | Sequence frame rate (Hz) |
| `joint_names` | `(nj,)` | `<U...` | Actuated joint names in URDF order |
| `robot_name` | `(1,)` | `<U...` | Target robot identifier (`unitree_g1`, `piplus_40v_0908`, etc.) |

### Stage 3 RL Torque Tracking Note (`BeyondMimic` / `HPXLoco`)

When adding the feedforward joint-torque tracking term from SPARK Sec. IV-E (Eq. 22) to an RL locomotion tracker, **include the negative sign inside the exponential** (correcting the missing minus typo in the arXiv preprint):

$$r_{\tau_j} = \exp\!\left(-\frac{\|\bm{\tau}_j^{\text{sim}} - \bm{\tau}_j^{\text{KDTO}}\|_2^2}{n_j\,\sigma_\tau}\right)$$

## 5. Related Documentation

- [Robot Config Schema](../../configs/spark/README.md)
- [Paper Fidelity & Resolved Mathematical Pitfalls](paper-fidelity-and-engineering-notes.md)
- [HT-MR v3.0 Merge & Release Checklist](v3-merge-and-release-checklist.md)
- [macOS Apple Silicon Verification Evidence](../evidence/spark-stage1-stage2-mac-verification.json)
