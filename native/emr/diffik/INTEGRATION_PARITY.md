# Quaternion-base integration investigation

Pinned frax Robot.integrate, 100 random normalized base configurations with
29 actuated joints; first 10 angular velocities scaled by 1e-8, dt=1/30.
External script: .references/oracle/integrate_parity.py.

Baseline scalar-jitted comparison: 290 unequal doubles, maximum 2.220446049250313e-16
(9 translation, 158 quaternion, 123 actuated joints).
Explicit FMA for translation/joint updates reduced this to 158 quaternion values,
maximum 1.1102230246251565e-16. However complete synthetic retarget changed from
max 2.5174307083375425e-13 /3039 unequal values to 2.6056934387952424e-13 /3013.
Neither passes exact acceptance. The experimental math change was reverted.

This confirms the scalar expression's fusion but does not validate its complete
compiled-context use. The replay executable is retained for diagnosis. No
threshold was loosened and no approximate integration path was promoted.
