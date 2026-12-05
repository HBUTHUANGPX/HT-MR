# Actual Offline initialization context

The actual whole-Offline initialization produces the same initial q as native:
all 36 values match bitwise, including root z. The standalone
`jit(retargeter.initial_q)` root-z difference is not a native defect.
Do not change native prepared targets to match that diagnostic compilation.

The original whole-init integration also produces the same stored q as native,
but its immediately consumed FK quaternion follows a different arithmetic graph.
Let `raw` be the quaternion product before normalization, `n1 = norm(raw)`,
`unit = raw / n1`, and `n2 = norm(unit)`. Stored q contains `unit`. The
whole-init FK instead consumes `raw / (n1 * n2)`, while converting stored q to
a matrix separately consumes `unit / n2`. These two expressions round
differently. Preserve the stored quaternion when addressing this consumer.

## Original compiled evidence

Original EMR `67ad41c3997b810b0a6b779155f7d9dd57928074`, Frax
`f5e87ab59a0b82ba43095e882c1b88c9b0dacf07`, JAX 0.9.1, NumPy 2.5.5.
The original 3945-frame dance Offline graph was compiled with padding to 3968
frames. Full original retargeting was not rerun. The optimized HLO and unchanged
object files are in `/home/ubuntu/HPX_LOCO_2/htmr-oracle/recorded-targets/`,
under `actual-3968.hlo` and `dump/module_0213.jit_batched*`.

In the initialization while body:

1. `bitcast_concatenate_fusion.12` computes the raw quaternion product.
2. `reduce_sqrt_fusion.2` computes n1, and `broadcast_divide_fusion.2` computes unit.
3. `reduce_sqrt_fusion.1` computes n2. Its HLO is canonically identical to the
   first norm and is deduplicated; replay uses the same original norm object.
4. `broadcast_divide_fusion.1`, HLO `fused_computation.549`, multiplies n1 and n2,
   then divides raw by the product. Its LLVM explicitly contains one `fmul`
   and four `fdiv` operations, overwriting the raw input buffer.
5. `bitcast_concatenate_fusion.9`, `.10`, `.11` and
   `concatenate_concatenate_fusion.1` consume this result for the root transform.
6. `select_select_fusion.5` selects the stored candidate q independently.

The emitted norm assembly uses
`sqrt(fma(z,z,fma(y,y,fma(w,w,x*x))))`; this matches the current native norm.
The difference is division reassociation, not a missing FMA in that norm.

## Strict replay results

| Check | Values | Bitwise differences |
|---|---:|---:|
| Actual initial q versus native initial q | 36 | 0 |
| Whole-init stored q, existing 1000-case integration probe | 36,000 | 0 |
| Whole-init stored q, 43 native convergence inputs | 1,548 | 0 |
| FK quaternion, collapsed versus staged normalization, 1000 cases | 4,000 | 56 |
| FK quaternion, collapsed versus staged normalization, 43 inputs | 172 | 6 |
| Root transform through identical original kernels, 43 inputs | 516 | 22 |

On native convergence inputs the quaternion differences occur at integration
steps 3, 6 and 22 (zero-based), components y and z. The first root-transform
difference is step 3, which feeds candidate QP 4 when the initial QP is index 0.
Maximum root-transform difference is 3.3306690738754696e-16.

These are replays at identical native q/velocity/dt inputs, not a complete
original whole-loop trajectory. They establish a concrete context gap but do
not prove that no other whole-loop consumer diverges earlier. The independent
whole-QP object audit must establish the first overall divergence. Passing
standalone integration or standalone QP tests does not close that requirement.

## Reproduction and scope

External probes in `/home/ubuntu/HPX_LOCO_2/htmr-oracle/`:

- `replay_actual_initial_root.py`: actual initial position and quaternion objects.
- `replay_actual_init_integrate.py`: original whole-init integration object replay;
  pass `convergence` to use the 43 captured native inputs.
- `replay_actual_init_rotation.py`: root-transform consumer replay.
- `wrap_convergence_integrations.py`: external GNU linker wrapper captures native
  integration inputs and outputs without modifying production sources.

The captured rows in `recorded-targets/native-convergence-integrations.bin`
contain q[36], velocity[35], dt[1], stored output q[36], all doubles.
The original-object regression fixture is
`native/emr/diffik/fixtures/whole-init/integration.bin`: 1043 cases, each with
q, velocity, dt, original stored q and original FK-normalized quaternion.
Its adjacent JSON specifies the binary schema, provenance and SHA-256.
`root-transform.bin` contains the corresponding original whole-init root
transforms (1043 x 3 x 4 doubles). Both fixtures are checked by
`emr.integration_context_linux_exact_reference`.
Reports, selected HLO/LLVM/assembly and provenance hashes are saved under
`docs/evidence/ubuntu-init-context/`. The scripts remain outside the repository.

## Native API implementation

With main's explicit authorization, `step.hpp/.cpp` now expose
`QuaternionIntegration { Eigen::VectorXd q; Eigen::Vector4d fk_quaternion; }`
and `integrate_quaternion_base_context(q,v,dt)`. The legacy integration function
delegates and returns the identical stored q. The context helper retains the
raw product and computes its FK quaternion using the multiplied denominators.

`RobotKinematics::forward_with_root_quaternion(q, fk_quaternion)` consumes the
already-FK-normalized wxyz quaternion without another normalization. Its joint
and world-transform calculations share the existing implementation. Normal
`forward` and the `forward_sanity` unfused local-origin diagnostic retain their
existing branches. Engine/trajectory context lifetime and plumbing remain main's
scope; this change does not claim complete trajectory acceptance.

The test was run before implementation: stored q and legacy q were exact, but
FK quaternion had 62/4172 differing values and root transform 188/12516. After
implementation all four fields are exact: stored q 37548, FK quaternion 4172,
root transform 12516, and legacy q 37548. Existing integration, DiffIK state
machine, basic kinematics and Linux frozen FK tests also pass. Build and test
execution use only `/home/ubuntu/HPX_LOCO_2/htmr-deps/build-targets-exact`.
