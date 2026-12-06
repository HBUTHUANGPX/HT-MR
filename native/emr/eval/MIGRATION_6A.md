# Step 6A eval test migration

## Implementation

The six Python test/generator programs are replaced by C++ entry points.
CTest invokes C++ executables without an interpreter. Shared comparison and
runner code lives in `test_support.hpp` and `parity_runner.hpp`; frozen oracle
export lives in `frozen_oracle.hpp`. Validation targets link `umr-storage` and
OpenSSL Crypto. Exporters do not compute expectations with native evaluators.

## Assertion coverage

The following describes implemented assertions, not a claim that the full
regression suite has passed.

| C++ entry point | Assertions and cases |
| --- | --- |
| `test_batch2a_parity.cpp` | Eight CLI cases; argv/cwd/environment/fixture/source provenance and exit codes; locomotion, alternate reference, legacy/shared inputs, objective/subset and certified geometry. JSON schema, NPZ keys/dtype/shape/exact non-floating values, numeric atol=1e-4/rtol=0, NaN and signed-Inf masks, Markdown text/token structure, certified verdict/maxdiff stdout. Only fresh wall durations are excluded. Comparator mutations cover duration boundaries, numeric statistics, empty ratios and large-integer precision. |
| `test_batch2b_parity.cpp` | Eleven cases: overwrite/cache/no-F1/scaled guard/scaled allow/workers/active hand/exact/certified/compare/H2. Exact gates/pass counts, frozen fixture hashes, reference self_pairs stability, active anchors, four-frame inputs, floating references, unchanged cache, row inventories, positive contact frames, null no-F1/scaled metrics and workspace locking. |
| `test_hoi_cli.cpp` | Help, group order, weighted/max/FPS pooling, gate counts, subsets, relative paths, one per-clip section, unchanged cache, equals-form arguments, worker equivalence when two CPUs are available, and invalid arguments. |
| `generate_robot_model_oracle.cpp` | Exports frozen seed-410, 30-frame mixed/visual/auto/collision/tree_zero/zero_contacts/URDF cases and optional unitree_g1. Existing consumer checks joints/limits, keypoints/rotations, evaluation/bench geometry, lowest-point ordering, contacts, repeat/empty trajectories and invalid FPS/width. |
| `generate_hoi_geometry_oracle.cpp` | Exports box/sphere/capsule samples and closed-shell/open-cavity/open-handfree grids. Existing consumer checks sample order, grid shape/origin/nodes, pocket info, queries and cache roundtrip. |
| `generate_hoi_humoto_input_oracle.cpp` | Exports synthetic/held and contact sequences with contact/limited/window cases. Existing consumer checks frames/FPS, object/cavity, object/body transforms, both hands, anchor geometry/forces/activity and extraction before truncation. |

Batch2A self-test also exercises export membership: an unsealed matching HUMOTO
JSON must reject without output; sealing the same bytes permits export;
tampering rejects again. Negative cases cover fixed oracle names, robot metadata
and synthetic assets.

## Independent frozen reference boundary

Expected data comes from independently generated original-EMR outputs, never
native outputs. External geometry, robot and HUMOTO bundles carry
`frozen-manifest.json`. Every export candidate must have its relative path in
`manifest.files` and match its SHA256 before use. This includes scanned HUMOTO
JSON, fixed oracle names, robot metadata and each synthetic asset.

Batch2 workspaces use `cpp-reference-manifest.json` to seal reference outputs,
staged inputs and case/environment manifests. `prepare` validates these frozen
inputs; it does not regenerate reference conversions. Runtime actions are
`run native`, `compare`, `verify-native` and `self-test`; `run python` is absent.
Archived reference-generation sources remain external and are not executed by
C++ or CTest.

New robots or sequences require independently generated, reviewed frozen data.
Exports preserve original JSON bytes, including NaN/Inf, and stored model/input
roots. Referenced assets must remain available. Export tests validate and copy
reference data; consumer tests perform native numerical comparisons.

## Configuration

`HTMR_EMR_EVAL_FROZEN_ROOT` defaults to empty. Set it explicitly to a bundle root
containing `geometry/`, `robot/` and `humoto/` to enable four exporter tests:
geometry, synthetic robot cases and both HUMOTO sequences. A configured root
with missing required manifests or HUMOTO oracle files fails configuration
rather than silently omitting tests. Exporter commands require `--frozen-root`.

Existing test names and reference variables remain unchanged:

- `HTMR_EMR_EVAL_PARITY_ORACLE_ROOT`
- `HTMR_EMR_HOI_PARITY_ORACLE_ROOT`
- `HTMR_EMR_EVAL_ROBOT_ORACLES`
- `HTMR_EMR_HOI_GEOMETRY_ORACLE`
- `HTMR_EMR_HOI_HUMOTO_ORACLES`

Existing numerical/CLI/reference tests do not depend on the new frozen-root
option. Parity runners accept `--base`, `--binary`, `--case`, `--timeout` and
`--total-timeout`.

Certified geometry resolves `HTMR_EMR_ROOT` first, executable-relative
`../share/htmr` when it contains `configs/emr` second, then the source fallback.
`emr_roots()` retains `EMR_CONFIG_DIR` and other environment overrides.
