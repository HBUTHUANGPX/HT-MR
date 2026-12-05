# EMR setup collision migration

Implement the user-specified Step 4A on release/htmr-native-v1.0, no goal mode, no persistent/background loops, no push.

1. Add the shared sphere-fit parts/settings, Qhull export, exact PCG64 sampling, support-point selection and greedy coverage with regression tests.
2. Add shared MuJoCo context and four in-process setup runners with underscore aliases and reference metadata/config updates.
3. Incrementally build, run relevant CTests and execute Python/native comparisons in isolated config/output directories. Record actual numerical and structural differences.
4. Update parity map and evidence; check tracked configs unchanged; make one local commit and confirm clean status.

Decisions: reuse existing RobotModel and NumPy-compatible RNG, libqhull_r, libyaml parser and OpenSSL hashing. JSON syntax is permitted YAML; preserve JSON/YAML data schema, reference key insertion order and numeric rounding. Tests use copied config roots for all writes.
