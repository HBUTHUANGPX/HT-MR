# SPARK Mathematical & Numerical Specification

This document specifies the coordinate conventions, geometric calibration equations, and constrained optimization formulations implemented in `native/spark/` (based on *SPARK: Skeleton-Parameter Aligned Retargeting on Humanoid Robots with Kinodynamic Trajectory Optimization*, `arXiv:2603.11480`).

---

## 1. Coordinate Frames & Generalized State Conventions

- **World Frame $\mathcal{W}$**: Right-handed Z-up (`+X` forward, `+Y` left, `+Z` up), gravity $\mathbf{g} = (0, 0, -9.81)^T\text{ m/s}^2$.
- **Aligned Anatomical Rest Frame $\mathcal{A}$**: Right-handed frame constructed in the standing T-pose (`+X` anterior = `hip_lateral` $\times \hat{\mathbf{z}}$, `+Y` left lateral, `+Z` superior, enforced with $\det(\mathbf{R}_{\mathcal{W}\mathcal{A}}) = +1$).
- **Pinocchio Internal State** ($\mathbf{q}_{\text{pin}} \in \mathbb{R}^{7+n_j}$, $\mathbf{v} \in \mathbb{R}^{6+n_j}$):
  - $\mathbf{q}_{\text{pin}} = [p_x, p_y, p_z,\, q_x, q_y, q_z, q_w,\, \mathbf{q}_j^T]^T$ (`JointModelFreeFlyer` `xyzw` quaternion).
  - $\mathbf{v} = [\mathbf{v}_b^T, \bm{\omega}_b^T, \dot{\mathbf{q}}_j^T]^T$ (`LOCAL` body-frame linear & angular twist + joint velocities).
- **HT-MR Exported Configuration** ($\mathbf{q}_{\text{htmr}} \in \mathbb{R}^{7+n_j}$):
  - $\mathbf{q}_{\text{htmr}} = [p_x, p_y, p_z,\, q_w, q_x, q_y, q_z,\, \mathbf{q}_j^T]^T$ (scalar-first `wxyz` quaternion).

---

## 2. Stage 1: Human URDF Construction, Calibration & SQP IK

### 2.1 Explicit Human URDF in Aligned Frame $\mathcal{A}$ (`human_urdf.cpp`)

From the standing rest pose $r$, each human bone $B_i$ with parent $p(i)$ is assigned an aligned link frame $L_i$ parallel to $\mathcal{A}$:

$$\mathbf{R}_{B_i L_i} = \mathbf{R}_{\mathcal{W} B_i}[r]^T \mathbf{R}_{\mathcal{W}\mathcal{A}}, \qquad \mathbf{p}_{L_{p(i)} L_i}[r] = \mathbf{R}_{\mathcal{W}\mathcal{A}}^T \big(\mathbf{p}_{\mathcal{W} B_i}[r] - \mathbf{p}_{\mathcal{W} B_{p(i)}}[r]\big)$$

At frame $k$, generalized human coordinates consist of scaled root pose $(\tilde{\mathbf{p}}_{\text{root}}[k], \mathbf{R}_{\mathcal{W} L_0}[k])$ and exact per-joint $SO(3)$ relative rotations $\mathbf{R}_{J_i}[k] = \mathbf{R}_{\mathcal{W} L_{p(i)}}[k]^T \mathbf{R}_{\mathcal{W} L_i}[k]$. `to_urdf_xml()` exports standard ZYX revolute triples for external URDF tools, while `replay_human_urdf()` multiplies exact $\mathbf{R}_{J_i}[k] \in SO(3)$ matrices directly to avoid Euler singularities.

### 2.2 Five-Group Skeleton-Parameter Calibration (`human_urdf.cpp`)

Evaluated against the target robot's anatomical T-pose (`RobotSpec::tpose_q()`):

1. **End-Effector Alignment**: Attaches fixed operational offsets $\mathbf{R}_{L_{\text{ee}} R_{\text{ee}}}$ so calibrated human ankle and wrist target frames match the robot's T-pose end-effector orientations. Wrist orientation targets are enabled iff both robot arms have $\ge 3$ rotational DoFs between elbow and wrist (`Unitree G1`: $N_{\text{EE}} = 4$; `HighTorque PiPlus`: $N_{\text{EE}} = 2$).
2. **Upper-Limb Scalar Segment Scaling**: Scales upper-arm (`shoulder -> elbow`) and forearm (`elbow -> wrist`) rest vectors by segment-length ratios so shoulder-to-elbow and elbow-to-wrist lengths match the robot while preserving limb direction.
3. **Lower-Limb 3D Vector Replacement**: Replaces rest vectors along `hip -> knee -> ankle` directly with the robot's T-pose 3D segment vectors in $\mathcal{A}$, ensuring exact rest-pose foot contact geometry.
4. **Main-Body $xz$-Shear Affine Transformation**: Maps each trunk chain (`waist -> left/right shoulder`, `waist -> left/right hip`) via an upper-triangular shear-scale matrix $\mathbf{A}$ preserving lateral/vertical symmetry:
   - Horizontal lateral chains (`waist -> shoulder`, $|p_y| > 10^{-3}\text{ m}$): scales along $y$ and shears $(x, z)$ proportional to $y$.
   - Vertical chains (`waist -> hip`, $|p_z| > 10^{-3}\text{ m}$): scales along $z$ and shears $x$ proportional to $z$, falling back cleanly when $|p_z| \le 10^{-3}\text{ m}$ on coplanar pelvis hierarchies.
5. **Root Translation Scaling**: Scales horizontal/vertical pelvis motion by $s_{\text{root}} = \|\mathbf{p}^{\text{robot}}_{\text{waist,ank}}\| / \|\mathbf{p}^{\text{human}}_{\text{waist,ank}}\|$ anchored at the ground contact plane $z = 0$.

### 2.3 Constrained Differential SQP IK (`ik.cpp`)

At each frame $k$, `solve_stage1_ik()` minimizes unweighted tracking residuals over $\Delta \mathbf{v} \in \mathbb{R}^{6+n_j}$ via `ElastiQP` with Armijo backtracking line search on $\mathbf{q} \leftarrow \mathbf{q} \oplus \alpha \Delta \mathbf{v}$:

$$\min_{\Delta\mathbf{v}}\; \sum_{i \in \mathcal{K}_{14}} \|\mathbf{p}_i(\mathbf{q}) + \mathbf{J}_{p,i}\Delta\mathbf{v} - \mathbf{p}_i^{\text{ref}}[k]\|_2^2 + \sum_{e \in \mathcal{E}_{N_{\text{EE}}}} \|\text{Log}(\mathbf{R}_e(\mathbf{q})^T \mathbf{R}_e^{\text{ref}}[k]) - \mathbf{J}_{\omega,e}\Delta\mathbf{v}\|_2^2 + R(\mathbf{q}, \Delta\mathbf{v})$$

subject to intersected mechanical/physiological joint position bounds $\mathbf{q}_{\min} \le \mathbf{q}_j + \Delta\mathbf{q}_j \le \mathbf{q}_{\max}$ and per-step velocity bounds $|\Delta\mathbf{q}_j| \le \mathbf{v}_{\max}\Delta t$, where $R(\mathbf{q}, \Delta\mathbf{v})$ provides gentle pelvis orientation guidance ($w_{\text{pelvis}} = 0.25$), T-pose posture regularization ($w_{\text{posture}} = 3\times 10^{-3}$), and velocity damping ($w_{\text{reg}} = 2\times 10^{-3}$).

---

## 3. Stage 2: Progressive Kinodynamic Trajectory Optimization

### 3.1 17-Row Linear 6D Contact Wrench Cone (`cwc.cpp`)

For a rectangular foot sole of half-length $X$, half-width $Y$ (extracted automatically from foot `.STL`/`.OBJ` meshes in `mesh_aabb.cpp`), and friction coefficient $\mu$, a local contact wrench $\mathbf{w} = [f_x, f_y, f_z, \tau_x, \tau_y, \tau_z]^T$ is feasible iff $\mathbf{C}_{\text{CWC}}(X, Y, \mu)\mathbf{w} \le \mathbf{0}$ (`17 x 6`):
- **Row 0**: Unilateral normal push $-f_z \le 0$.
- **Rows 1–4**: Linearized friction pyramid $\pm f_x - \mu f_z \le 0$, $\pm f_y - \mu f_z \le 0$.
- **Rows 5–8**: Center-of-Pressure (CoP) non-tipping bounds $\pm \tau_x - Y f_z \le 0$, $\pm \tau_y - X f_z \le 0$.
- **Rows 9–16**: Exact Caron–Pham–Nakamura coupled yaw-moment envelope:
  $$\tau_z + \mu(X+Y)f_z \pm (Y f_x - \mu\tau_x) \pm (X f_y - \mu\tau_y) \ge 0$$
  $$\tau_z - \mu(X+Y)f_z \pm (Y f_x + \mu\tau_x) \pm (X f_y + \mu\tau_y) \le 0$$

### 3.2 Stage 2A: Kinematic Trajectory Optimization (`kto.cpp`)

Parameterized on the tangent space $\mathbf{q}[k] = \bar{\mathbf{q}}[k] \oplus \bm{\delta}[k]$ ($\bm{\delta}[k] \in \mathbb{R}^{6+n_j}$) over sliding windows ($N_w = 50$, overlap $10$) and solved with `IPOPT` + MUMPS using exact analytical derivatives (`pinocchio::dIntegrate`, `pinocchio::dDifference`, `pinocchio::getFrameVelocityDerivatives(..., LOCAL)`):
- **Manifold Backward-Euler Integration**: $\mathbf{q}[k+1] \ominus (\mathbf{q}[k] \oplus \mathbf{v}[k+1]\Delta t) = \mathbf{0}$.
- **Contact Constraints**:
  - `Swing`: Sole height $p_{\text{sole}, z}[k] \ge 0$.
  - `FirstContact`: Single-sided flat-landing inequality $R_{\text{sole}, zz}[k] \ge 1 - \epsilon_{\text{tilt}}$ ($\epsilon_{\text{tilt}} = 1.5\times 10^{-3}$, preserving full rank LICQ at flat contact) plus $p_{\text{sole}, z}[k] = 0$.
  - `Stance`: Holonomic sole height $p_{\text{sole}, z}[k] = 0$ combined with zero 5-DoF `LOCAL` tangential/angular slip $(v_x, v_y, \omega_x, \omega_y, \omega_z)_{\text{sole}}[k] = \mathbf{0}$ (rank 6, eliminating discrete Euler chord drift).
- **Self-Collision & Joint Limits**: Analytical pairwise link distance margins $\|\mathbf{p}_a - \mathbf{p}_b\|_2 \ge d_{\min}$ and box bounds on $(\mathbf{q}_j, \dot{\mathbf{q}}_j)$.

### 3.3 Stage 2B: Per-Frame Convex Inverse Dynamics QP (`id_qp.cpp`)

Given $(\mathbf{q}_{\text{KTO}}[k], \mathbf{v}_{\text{KTO}}[k], \mathbf{a}_{\text{KTO}}[k])$, `solve_stage2b_id_qp()` computes Pinocchio `CRBA` inertia $\mathbf{M}(\mathbf{q})$ and `RNEA` bias $\mathbf{H}(\mathbf{q}, \mathbf{v})$ and solves an independent strictly convex QP at each frame $k$ over $(\mathbf{a}[k], \bm{\tau}_j[k], \mathbf{w}_L[k], \mathbf{w}_R[k])$ via `ElastiQP`:
- Hard equality: $\mathbf{M}(\mathbf{q})\mathbf{a} - \mathbf{S}^T\bm{\tau}_j - \mathbf{J}_L^T\mathbf{w}_L - \mathbf{J}_R^T\mathbf{w}_R = -\mathbf{H}(\mathbf{q}, \mathbf{v})$, with $\mathbf{w}_c = \mathbf{0}$ in `Swing`.
- Hard inequalities: $\mathbf{C}_{\text{CWC}}\mathbf{w}_c \le \mathbf{0}$ in `FirstContact`/`Stance`, and $-\bm{\tau}_{\max} \le \bm{\tau}_j \le \bm{\tau}_{\max}$.
- Objective: Acceleration tracking $\|\mathbf{a} - \mathbf{a}_{\text{KTO}}\|_W^2$, stance spatial acceleration penalty $\|\mathbf{J}_c\mathbf{a} + \dot{\mathbf{J}}_c\mathbf{v}\|_2^2$, and torque/wrench regularization.

### 3.4 Stage 2C: Full Kinodynamic Trajectory Optimization (`kdto.cpp`)

Warm-started from $(\mathbf{q}_{\text{KTO}}, \mathbf{v}_{\text{KTO}}, \mathbf{w}_{\text{ID}})$, `solve_stage2c_kdto()` jointly optimizes $(\bm{\delta}[k], \mathbf{v}[k], \tilde{\mathbf{w}}_L[k], \tilde{\mathbf{w}}_R[k])$ where wrenches are normalized by robot weight $W_0 = mg$ ($\mathbf{w}_c = W_0 \tilde{\mathbf{w}}_c$) and $\mathbf{a}[k] = (\mathbf{v}[k+1] - \mathbf{v}[k]) / \Delta t$ is substituted directly into Pinocchio's inverse dynamics $\bm{\tau}_{\text{RNEA}}(\mathbf{q}[k], \mathbf{v}[k], \mathbf{a}[k], \mathbf{f}_{\text{ext}})$:
- **Unactuated Floating-Base Dynamics (6 equalities/frame)**: $\frac{1}{W_0}\bm{\tau}_{\text{RNEA}, 0..5} = \mathbf{0}$.
- **Actuated Joint Torque Limits ($n_j$ two-sided inequalities/frame)**: $-\frac{\bm{\tau}_{\max}}{W_0} \le \frac{1}{W_0}\bm{\tau}_{\text{RNEA}, 6..6+n_j} \le +\frac{\bm{\tau}_{\max}}{W_0}$.
- **CWC, Contact, Collision & Manifold Integration**: Enforced simultaneously using exact analytical `pinocchio::computeRNEADerivatives` Jacobians ($\frac{\partial \bm{\tau}}{\partial \mathbf{q}}, \frac{\partial \bm{\tau}}{\partial \mathbf{v}}, \frac{\partial \bm{\tau}}{\partial \mathbf{a}}$) composed via the chain rule with $\Delta t^{-1}$ and right-trivialized frame rotation derivatives.

---

## 4. Physics-Consistent Motion Editing (`edit.cpp`)

1. **`edit_jump_higher` (`--mode jump_higher --scale s`)**:
   - Scales aerial pelvis vertical excursion above takeoff/landing baseline by $s > 1$, computes the resulting whole-body CoM apex excursion ratio $\alpha_{\text{CoM}}$, resamples aerial flight frames by $M' = \text{round}(M\sqrt{\alpha_{\text{CoM}}})$ at fixed $\Delta t$ via `pinocchio::interpolate` (preserving gravitational ballistic timing $T_{\text{flight}} \propto \sqrt{\Delta z_{\text{CoM}}}$), and solves `KTO -> ID QP -> KDTO`.
2. **`edit_connect_standing` (`--mode connect_standing --prepend P --append A`)**:
   - Computes footprint-matched natural standing configurations (`standing_joint_overrides` + damped least-squares sole placement matching boundary foot yaw/translation), bridges boundary windows via minimum-jerk quintic splines $s(\tau) = 10\tau^3 - 15\tau^4 + 6\tau^5$, and solves `KTO -> ID QP -> KDTO` across the full spliced sequence.
