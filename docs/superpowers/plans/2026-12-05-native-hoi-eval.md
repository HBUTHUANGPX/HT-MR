# Native HOI Evaluation Implementation Plan

**Goal:** Migrate the original HOI evaluator and CLI to in-process C++, with active-contact and H2 differential evidence.

**Architecture:** `hoi_geometry` owns MuJoCo context, sampled geometry and cached signed distance grids. `hoi_metrics` evaluates stored trajectories against native dataset inputs. `hoi_reports` supplies config-driven gates/pooling/tables; `hoi_cli` supplies loading, cache and worker dispatch. Existing standalone internal difference utility stays available.

**Tech Stack:** C++20, Eigen, MuJoCo, ATen, Qhull, existing native mesh/cavity/NPZ codecs.

**Spec:** User Step 2B, pinned `eval/hoi.py`, `scripts/eval/hoi.py`, `benchmarks/hoi_metrics.json`.

## Constraints and review focus

- No goal mode, background loops, Python in production, push, or intermediate commits; one local commit on release/htmr-native-v1.0.
- Preserve exact metric definitions, per-part and per-hand calculations, source frame checks and NaN/null behavior.
- Match sampled geometry and SDF interpolation, including open-cavity hand pockets and off-grid queries.
- Verify scaled-object guard, cached results, absent data, group/tag ordering and worker affinity.
- Verify nonempty active contacts and real H2 assets; report fixture limits honestly.

## Tasks

- [x] Implement `hoi_geometry.hpp/.cpp`, expose MuJoCo data needed by HOI, and pin SDF/context behavior with reference oracles.
- [x] Implement `hoi_metrics.hpp/.cpp`, all eight groups and floating-reference behavior, plus targeted metric checks.
- [x] Implement `hoi_reports.hpp/.cpp` and `hoi_cli.cpp`, direct dispatcher/CMake wiring, legacy result loading and raw clip loading; test gates, pooling, cache and CLI behavior.
- [x] Prepare active rigid/multipart and H2 fixtures with original Python reports; compare same-argument native runs, schemas/gates and every numeric field at absolute tolerance 1e-4.
- [x] Build htmr-emr-native, run focused CTests and existing eval regressions, resolve review findings and write batch2b evidence/map updates.
- [x] Prepare one local commit with measured results and limitations; verify the worktree immediately after committing.
