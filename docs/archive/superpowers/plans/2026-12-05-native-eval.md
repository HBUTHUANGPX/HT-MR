# Native EMR evaluation implementation plan

**Goal:** Replace the public evaluation placeholders with in-process C++ implementations of the pinned original evaluation scripts.

**Architecture:** A shared `native/emr/eval` library owns MuJoCo robot trajectories, locomotion metrics/reporting, hand-run comparisons and certified geometry diagnostics. Existing native human/hand preparation, scoring and result codecs supply the inputs. The standalone legacy difference utility remains for internal regression tests.

**Constraints:** Work on release/htmr-native-v1.0; no goal mode, background loops or push; one final local commit. Production must not call Python. Validation uses the unmodified reference scripts and records fixture limitations, duration exclusions and measured errors honestly.

- [x] Build evaluation geometry and collision-only trajectories from the existing MuJoCo model compiler; implement all locomotion metrics and reconstruct source motions from result metadata.
- [x] Implement hand-run comparison, including subsets, anchor/init equality, box checks and objective checks.
- [x] Implement uncached exact/certified extraction/scoring and directory/cache/run comparisons.
- [x] Route the three public commands in-process, preserving standalone internal regression behavior.
- [x] Incrementally build; run focused CTests and same-argument reference comparisons for schemas, arrays and metrics with tolerance 1e-4.
- [x] Record evidence and update the parity map, review the diff, commit once and verify clean status.
