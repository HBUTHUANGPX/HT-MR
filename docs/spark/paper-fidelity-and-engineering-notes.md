# SPARK Paper Fidelity & Engineering Notes

Reference paper: **SPARK: Skeleton-Parameter Aligned Retargeting on Humanoid Robots with Kinodynamic Trajectory Optimization**, Hanwen Wang, Qiayuan Liao, Bike Zhang, Kunzhao Ren, Koushil Sreenath, Xiaobin Xiong (`arXiv:2603.11480`).

## 1. Equation-by-Equation Implementation Matrix

| Paper Section & Equations | Mathematical Formulation | Native C++20 Implementation (`native/spark/`) | Status |
| :--- | :--- | :--- | :---: |
| **Sec. III-A, Eq. (1)–(3)** | Explicit Human URDF construction in aligned frame $\mathcal{A}$ + generalized coordinate extraction | `human_urdf.cpp`: `build_human_urdf()`, `to_urdf_xml()`, `extract_human_generalized_coords()` | Exact |
| **Sec. III-B, Eq. (4)** | Group 1 EE frame alignment + Group 2 scalar upper-arm & forearm segment scaling | `human_urdf.cpp`: `build_calibrated_reference()` (Steps 1–2) | Exact |
| **Sec. III-B, Eq. (5)–(6)** | Group 3 3D leg vector replacement + Group 4 main-body $xz$-shear affine matrix $\mathbf{A}$ | `human_urdf.cpp`: `make_xz_shear_affine()` + guarded application | Exact |
| **Sec. III-B, Eq. (7)** | Group 5 root translation scale $s_{\text{root}} = \|\mathbf{p}^{\text{robot}}_{\text{waist,ank}}\| / \|\mathbf{p}^{\text{human}}_{\text{waist,ank}}\|$ | `human_urdf.cpp`: `s_root` + ground-sole reference alignment | Exact |
| **Sec. III-B ($N_{\text{EE}}$ rule)** | Automatic wrist orientation drop when wrist rotational DoFs $< 3$ | `robot_spec.cpp`: `count_rotational_dofs_between()` (`G1` $\to 4$, `PiPlus` $\to 2$) | Exact |
| **Sec. III-C, Eq. (8)** | Constrained differential SQP IK (14 link positions + $N_{\text{EE}}$ orientations, uniform weights `1.0`) | `ik.cpp`: `solve_stage1_ik()` via `ElastiQP` + Armijo line search | Exact |
| **Sec. IV-B, Eq. (9)–(14)** | Stage 2A KTO: Lie group backward Euler $\mathbf{q}[k+1] = \mathbf{q}[k] \oplus \mathbf{v}[k]\Delta t$, foot $z \ge 0$, first-contact flat orientation, stance no-slip, collision, limits | `kto.cpp`: `solve_stage2a_kto()` (`Ipopt::TNLP`, analytical `dIntegrate`/`dDifference` & `LOCAL` frame velocity Jacobians, FD error $\le 7.22\times 10^{-10}$) | Exact |
| **Sec. IV-C, Eq. (15)–(19)** | Stage 2B per-frame convex ID QP: full floating-base EoM $\mathbf{M}\mathbf{a} + \mathbf{H} = \mathbf{S}^T\bm{\tau}_j + \sum \mathbf{J}_c^T\mathbf{w}_c$, swing $\mathbf{w}_c=\mathbf{0}$, 6D CWC, torque bounds | `id_qp.cpp` + `cwc.cpp`: `solve_stage2b_id_qp()` (`ElastiQP`, `~8–12 ms` per 100-frame clip) | Exact |
| **Sec. IV-D, Eq. (20)–(21)** | Stage 2C full KDTO warm-started from KTO + ID QP | `kdto.cpp`: `solve_stage2c_kdto()` (`Ipopt::TNLP` + analytical `computeRNEADerivatives`, FD error $\le 2.72\times 10^{-10}$, EoM residual $< 1.5\times 10^{-5}\text{ N}$) | Exact |
| **Sec. V-B (Motion Editing)** | `JumpHigher` ($\sqrt{\alpha_{\text{CoM}}}$ flight resampling at fixed $\Delta t$) and `ConnectStanding` boundary smoothing | `edit.cpp`: `edit_jump_higher()`, `edit_connect_standing()` | Exact |
| **Sec. IV-E, Eq. (22)** | Downstream RL policy training (`BeyondMimic`) | Out of HT-MR C++ retargeter scope; `.npz` exports all required `qpos`, `qvel`, `torques` arrays | Interface Ready |

## 2. Six Paper Pitfalls Identified & Resolved

1. **Eq. (22) Missing Minus Sign Typo**:
   - The paper writes $r_{\tau_j} = \exp(\tau_{j,\text{MSE}} / \sigma)$, which diverges to $+\infty$ as torque error grows. Downstream RL consumers must use $\exp(-\tau_{j,\text{MSE}} / \sigma)$.
2. **Eq. (12b) First-Contact Flat-Foot LICQ Violation**:
   - At flat contact ($\phi_x = \phi_y = 0$), $R_{zz} = \cos\phi_x\cos\phi_y = 1$ sits at its smooth global maximum on $SO(3)$, so $\nabla_{\mathbf{q}}(R_{zz} - 1) = \mathbf{0}$, violating IPOPT's Linear Independence Constraint Qualification (LICQ).
   - **Resolution**: Formulated as a single-sided inequality $1 - \epsilon_{\text{tilt}} \le R_{\text{first contact}, zz} \le \infty$ ($\epsilon_{\text{tilt}} = 1.5\times 10^{-3}$, i.e., $\le 3.1^\circ$).
3. **Eq. (18) Non-Differentiable $|\cdot|$ in Contact Wrench Cone**:
   - Absolute values $|f_x| \le \mu f_z$, $|\tau_x| \le Y f_z$, and $|\tau_z - \tau_{z,\min}|$ have undefined derivatives at zero wrench.
   - **Resolution**: `cwc.cpp` expands the exact Caron–Pham–Nakamura 6D rectangular support wrench cone into **17 smooth linear rows** $\mathbf{C}_{\text{CWC}}(X, Y, \mu)\mathbf{w} \le \mathbf{0}$ shared identically between `id_qp.cpp` and `kdto.cpp`.
4. **Eq. (2c) ZYX Euler Gimbal Lock During Motion Replay**:
   - Exporting 3-DoF spherical human joints as ZYX revolute triples in URDF XML suffers gimbal lock near $\theta_y = \pm 90^\circ$ on dynamic kicks/dances.
   - **Resolution**: `human_urdf.cpp` serializes standard ZYX revolute joints in `to_urdf_xml()` for URDF viewers, while `replay_human_urdf()` multiplies exact per-joint $SO(3)$ rotation matrices $\mathbf{R}_{J_i}[k]$ internally (achieving identity replay error $1.15\times 10^{-16}\text{ m}$).
5. **Eq. (5) Affine Shear Near-Zero Denominator on Coplanar Pelvis Joints**:
   - On LAFAN1 BVH skeletons, `Hips -> LeftUpLeg` has near-zero vertical offset ($|p_{Lz}| \approx 1\text{ mm}$), causing unguarded $a_{xz} = (\tilde{p}_x - p_x)/p_z$ to blow up by $>100\times$.
   - **Resolution**: `make_xz_shear_affine()` guards $|p_{Ly}| > 10^{-3}\text{ m}$ and $|p_{Lz}| > 10^{-3}\text{ m}$, falling back cleanly on degenerate axes.
6. **Eq. (21) KDTO Numerical Conditioning & Variable Redundancy**:
   - Treating $(\mathbf{q}, \mathbf{v}, \mathbf{a}, \bm{\tau}_j, \mathbf{w}_c)$ as explicit NLP variables couples radians ($\sim 10^0$) with Newtons ($\sim 400\text{ N}$) and inflates MUMPS KKT factorizations.
   - **Resolution**: `kdto.cpp` substitutes $\mathbf{a}[k] = (\mathbf{v}[k+1]-\mathbf{v}[k])/\Delta t$ analytically, enforces the 6 unactuated floating-base RNEA rows normalized by robot weight $W_0 = mg$, and bounds the $n_j$ actuated rows directly by $[-\bm{\tau}_{\lim}/W_0, +\bm{\tau}_{\lim}/W_0]$, accelerating IPOPT by $\sim 9\times$ (`~3.1s` per 120-frame clip on Apple M5 Max) with full dimensional EoM residual $< 1.5\times 10^{-5}\text{ N}$.

## 3. Critical Pinocchio & Retargeting Engineering Notes

- **`pinocchio::LOCAL` Velocity Derivatives**: `pinocchio::getFrameVelocityDerivatives(..., LOCAL)` is the exact analytical derivative of `getFrameVelocity(..., LOCAL)`, whereas `LOCAL_WORLD_ALIGNED` omits the frame-rotation derivative term when body velocity is nonzero. Using `LOCAL` reduced finite-difference Jacobian discrepancy from `0.438` to `7.22e-10`.
- **Holonomic Stance Sole Height ($p_z = 0$)**: Enforcing discrete backward-Euler velocity $v_z = 0$ alone permits $O(\Delta t^2)$ chord drift (`~9.8 mm`) when foot pitch changes. Replacing $v_z = 0$ with exact holonomic sole height $p_z = 0$ plus the 5 remaining `LOCAL` slip/angular velocities $(v_x, v_y, \omega_x, \omega_y, \omega_z) = \mathbf{0}$ preserves full rank-6 LICQ and keeps stance penetration at `~1e-9 m`.
- **Right-Handed ($\det = +1$) BVH Rest-Frame Construction**: BVH files store arbitrary zero-angle rest poses and centimeter offsets (plus an optional SOMA dummy ground `Root` node). `motion_io.cpp` strips dummy roots, scales offsets by `0.01`, constructs an explicit right-handed pelvis frame (`fwd = hip_lateral.cross(UnitZ)`, runtime-checked for $\det(\mathbf{R}) = +1$), and preserves flat-standing ankle pitch/roll.
- **Physiological Sub-Range Overrides**: Mechanical humanoid URDFs often allow $>180^\circ$ elbow/hip ranges (e.g., `G1` elbow upper limit `+2.094 rad` where `+1.5708 rad` is straight). `joint_limit_overrides` in `configs/spark/robots/*.json` + gentle pelvis orientation tracking (`w_pelvis_rot = 0.25`) prevent non-humanoid reverse-elbow and inverted-hip local minima.
