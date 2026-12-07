# Frozen thumb fitting regression

The two `bench_thumb_varied_*.npz` files contain float64 `x` (16x12) and
`theta` (16x5 SHARPA, 16x4 Dex5) arrays from the read-only EMR reference's
`human_thumb_data` with its default solver settings. Four consecutive rows
form one clip; warm starts reset at each clip boundary.

Generated from the isolated batch4b synthetic MANO/GRAB fixture, varying all
45 right-hand pose components over time and across four clips. Both centered
feature matrices have rank 12. These are test inputs and oracle targets,
not runtime fit coefficients or robot assets.

Replay with the existing test executable:

```
htmr-test-emr-bench-thumb --regression INPUT.npz ROBOT.json ASSETS OUTPUT.npz
```

The regression fits both oracle and native targets on identical features,
and asserts maximum absolute A and b differences <= 5e-6. The external
end-to-end harness additionally requires angle-statistic errors <= 1e-4 deg,
checks exclusions/heldout selection, metadata types, and JSON/NPZ exports.

Oracle: NumPy 2.5.5 / SciPy 1.18.1, RobotHand float32, ridge 1e-6,
frames_per_clip=4. Original Eigen-SVD implementation fails SHARPA with
A error 4.02e-5 and b error 6.98e-5. SciPy gesdd alone reduces these to
8.94e-6 / 1.05e-5 but still fails the unchanged threshold.

The corrected solver preserves the observed U.T GEMV layout, sequential
small-vector derivative reduction, and NumPy SVML power kernel. The isolated
final replay gives zero target, A, and b differences for both robots; the
asserted coefficient threshold remains 5e-6.
