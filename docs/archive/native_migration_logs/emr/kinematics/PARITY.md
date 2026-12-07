# FK/Jacobian acceptance

Implemented native URDF tree FK and analytic world-frame Jacobians, with world
base translation and body-frame base angular velocity. Quaternion normalization
and URDF RPY expressions follow the pinned Frax source.

The local test is a finite-difference Jacobian check, not an external Frax byte
comparison. Eigen matrix multiplication/AngleAxis, fixed-joint composition and
floating-point reduction order still require source-operation alignment.
Replay executable exists for external oracle comparisons. Mimic joints and unsupported
URDF joint forms are explicitly rejected; this is a restricted component interface,
not full Frax loader compatibility. Do not mark the complete migration accepted.

Current arithmetic alignment uses explicit Frax revolute expressions, ordered
quaternion reduction, fused root-rotation/cross-product expressions and signed-zero
ancestor masking. The four fixed-base-orientation G1 fixtures matched. Expanded
100 random base orientations: 86 exact, 14 differ, maximum 7.771561172376096e-16.
This remains an acceptance failure. Do not select only the passing four-pose set.

Follow-up correction: the pinned JAX CPU quaternion norm accumulates `x*x` first,
then FMA `w*w`, `y*y`, `z*z`, rather than the earlier `w,x,y,z` order. Testing all
24 FMA permutations against 1000 unit-quaternion norm probes identified this order
with zero mismatches; the earlier order had 63 mismatches. After this correction,
all 100 previously frozen random-base G1 fixtures match byte-for-byte (maximum
absolute difference zero), including signed zeros. See
`docs/design/fk-extended-parity.json`. This supersedes the earlier 86/100 result,
but does not establish parity for arbitrary URDFs, offset points, or full EMR clips.

The 100-case external oracle is now frozen under `fixtures/` (provenance and
SHA256 in its README) and exercised by the pure C++ CTest
`emr.kinematics_frax_exact_reference`. This test compares all 655400 output doubles
byte-for-byte and requires no Python runtime. Both kinematics tests pass locally.
