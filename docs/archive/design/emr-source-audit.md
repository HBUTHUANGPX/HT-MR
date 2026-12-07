# EMR source audit, pinned 2026-12-03

Reference checkout `/tmp/emr_source_audit`, commit `67ad41c3997b810b0a6b779155f7d9dd57928074`.
Dependency frax `/tmp/emr_frax_audit`, commit `f5e87ab59a0b82ba43095e882c1b88c9b0dacf07`.
ElastiQP 0.2.1 sdist `/tmp/emr_elastiqp_audit`, SHA256 `47505601579184916568957b79aaced30835cb89aaeafb57f5d5776bd14114db`.
Paper downloaded `/tmp/emr_source_audit.pdf`, extracted `/tmp/emr_source_audit.txt`.

## Findings that determine exact migration behavior

1. EMR locomotion is differential IK + ElastiQP elastic inequalities, distinct from UMR surface matching. Preserve the reference task objective, not an approximated UMR configuration.
2. The paper describes log-orientation residuals; pinned frax actually uses twice the shortest-sign quaternion vector of R_current R_target^T (`frax/utils/rotation_utils.py:366`). Implement source behavior and disclose this distinction.
3. Per-link weights multiply residual/Jacobian rows, so objective weights are squared. P=(wJ)^T(wJ)+diag(reg), c=-(wv_des)^T(wJ).
4. G1 defaults use two relinearized QPs per frame, each integrated with the complete frame dt; per-step velocity limits are divided by two. Do not divide dt.
5. Quaternion root integration right-multiplies q by exp(body_angular_velocity dt), then normalizes. Root translation uses world velocity.
6. Initialization solves the first QP before any iteration, then accepts strictly decreasing costs, halves failed dt and doubles accepted dt to dt_max. Stop at max|v|<=1e-3 or dt<1e-3 dt_max, max 300 iterations. First result frame is converged q, subsequent frames begin at input frame one.
7. Reference JAX FFI constructs a fresh C++ DAS solver each call, sets up all matrices, explicitly installs previous x/y/z, solves, then runs relax(kappa=1e-3,tol=min(eps_abs,1e-6),50). Forward values are tight solution, not relaxed solution. Persistent solver changes are a separate optimization.
8. Joint constraints default to elastic penalty 1e6. Capsule penalty 1e8. Do not silently substitute hard boxes/Clarabel.
9. Rotation preprocessing sign-aligns quaternions, applies componentwise nearest-edge Gaussian smoothing and renormalizes; it is not SLERP smoothing.
10. Default collision is enabled but paper main locomotion results disable self-collision. Benchmark scope must say which.
11. Source inputs differ: LAFAN1-to-SOMA performs fixed frame transforms, ankle -20 degree correction, per-subject limb scaling and trunk PCA fitting, per-frame root fitting, frame-zero mesh grounding, and toe lift. A renamed BVH skeleton is not source-equivalent.
12. Whole-body HOI includes hand SQP, object placement, banded full-clip Gauss-Newton smoothing and repeated body passes; a locomotion-only port does not complete all EMR.

## Default G1 chain

14 tracked links; nq=36/nv=35; gain30; default damping10, shoulders1000,wrist100,ankle300. Solver eps_abs1e-5, DAS max_iter10000,Ruiz enabled. Uniform scale ratio of summed robot leg+upper chain to human counterpart. Root target uses scaled hip center plus rotated zero-pose root offset; floor drop uses scaled human rest ankle+floor minus robot ankle. Arm rotations reconstructed from bones and elbow plane with 35 degree blending. SMPL-X rest calibration enabled, SOMA disabled. Rotation smoothing sigma0.05 seconds.

Contacts OR ankle and toe height/speed tests: floor percentile +0.05m and speed<0.45m/s. Lock stance horizontal ankle targets to contact mean, quintic 8-frame entry/exit and 5-frame settle. No-slip contact weights ramp 4 frames in/out by cosine.

Floor: all foot hull points and lowest four body points per link; gain30 margin0.001m. Capsule constraints choose closest32; margin0.002m, gain30, zero-pose pair margin min(margin,d0). No-slip uses weighted sole centroid horizontal velocity (two rows per foot), not all-point locking. Shares exp(-(z-zmin)/sigma), normalized within foot; weight200 sqrt(contact). Plant uses point Z Jacobians, weight100 sqrt(contact*share), gain10 and sigma0.03.

Root regularizer adds 30000 to first3 P diagonals, references root target velocity only on first substep, zero on second. SCA-local regularizer adds 1000*activity to relevant actuated-joint diagonals; activity=max(current capsule proximity,0.85 previous), reference is previous frame's same-substep velocity. Neither active in first-frame converge.

## Acceptance structure

Freeze source/config/assets and external reference runtime. Differential checkpoints: input body poses/rest geometry; processed targets/contact arrays; FK/Jacobians; each QP P/c/G/h/penalty and row IDs; tight x/y/z and solver iterations; each accepted initialization decision; every substep q/v/activity; saved full trajectory. Keep exact-byte acceptance and numerical diagnostics separate. Passing a small solver fixture does not establish full-trajectory equivalence.
