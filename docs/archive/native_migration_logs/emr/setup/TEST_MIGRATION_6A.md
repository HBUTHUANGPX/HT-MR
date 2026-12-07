# Setup test migration (6A)

## Implementation

`test_cli_isolation.py` and `test_batch4a_parity.py` are replaced by
`test_cli_isolation.cpp` and `test_batch4a_parity.cpp`, sharing
`test_support.hpp`. These drivers and their CTest entries never launch Python.

## Assertion coverage

| Area | Checks |
| --- | --- |
| CLI parsing | Four setup commands; 24 missing-value cases with exit 2, required stderr diagnostic and unchanged workspace; four negative numeric argument cases with exit 0. |
| Output isolation | Absolute, `..` and symlink escapes rejected without mutations; no-write fitting produces a nonempty output without changing configs. |
| Config writes | Default preserved without `--set-default`; source URI and generated pair list checked; unrelated JSON unchanged; exactly the robot JSON and requested collision YAML change. |
| Source safety | Original config inventory and outside sentinel unchanged; optional default-pairs helper leaves files unchanged and retains null/missing/none/string/empty checks. |
| Parity cases | G1 spheres with named config/default write, G1 floor, G1 capsules with pair-samples=8 and split-axes=0, G1 SHARPA build with config write. H2 and the full 2000-pose capsule search are outside this scope. |
| Comparison | Recursive object keys, array lengths/order, types and scalar values; exact integers and ordered pair lists; float absolute tolerance `1e-6` by default; nonfinite YAML rejected. Comparator self-checks exercise accepted and rejected inputs. |
| Evidence and writes | Completed runs and valid outputs required; recorded hashes and changed paths match actual files; only expected config writes permitted; backend changed-path lists agree. |
| Execution | Bounded subprocesses with captured stdout/stderr and process-group termination; completed or mutated evidence cannot be overwritten; eligible failed retries are archived. |

## Frozen reference boundary

The reference is completed independent original Python evidence stored outside
this repository. `prepare` and `snapshot` import it after checking original
script hashes, source config hashes, baseline hashes, completion status and
original command arguments. They copy only `python/<case>` evidence and create
fresh native configs from original sources. `_oracle` and
`run --backend python` are unavailable; new reference cases require independent
external generation.

CTest uses `check`, which creates a unique temporary workspace, executes the
current native binary for all four cases, and compares those fresh outputs.
It does not reuse an old native report or run tree. The persistent report is
`<setup binary directory>/batch4a-comparison.json`, containing controls,
artifact metadata, numeric error summaries and mismatches.

The reference workspace must retain `manifest.json` and
`python/<case>/{configs,baseline.json,run.json,run.log,command.txt}`, plus the
original source config/script and asset paths recorded in the manifest.
Historical command records may mention the removed Python driver as provenance.
Missing or changed required evidence fails validation.

## Configuration

| CMake variable | Default / purpose |
| --- | --- |
| `HTMR_SETUP_PARITY_REFERENCE_WORK` | Empty; set to an independent reference workspace to enable four-case parity. |
| `HTMR_SETUP_TEST_ASSETS` | Empty; set to real robot assets to enable full CLI isolation. |
| `HTMR_SETUP_TEST_CONFIG_ROOT` | `${PROJECT_SOURCE_DIR}/configs/emr`; configs copied for CLI isolation. |

Example values for the existing external fixtures:

```text
-DHTMR_SETUP_PARITY_REFERENCE_WORK=/home/ubuntu/HPX_LOCO_2/htmr-full-closure/batch4a-setup-parity
-DHTMR_SETUP_TEST_ASSETS=/home/ubuntu/HPX_LOCO_2/htmr-full-closure/batch2b-eval-parity/assets
-DHTMR_SETUP_TEST_CONFIG_ROOT=/home/ubuntu/HPX_LOCO_2/HT-MR/configs/emr
```

Parity uses the assets and configs recorded in its manifest; the CLI isolation
variables do not override those paths.

Targets are `htmr-test-emr-setup-cli-isolation`,
`htmr-test-emr-setup-batch4a-parity`, and the existing asset-dependent
`htmr-test-emr-setup-default-pairs`.

CTest entries:

- `emr.setup_cli_parser_contracts`: unconditional; 30-second timeout.
- `emr.setup_batch4a_comparator`: unconditional comparator self-checks.
- `emr.setup_cli_isolation`: requires assets; 90-second timeout.
- `emr.setup_batch4a_parity`: requires reference workspace; 1000-second timeout,
  with four sequential native subprocesses limited to 240 seconds each.

For persistent per-case evidence, use `prepare`/`snapshot`, `run`, and `compare`
with `--from-work`, `--work`, and `--native`. Test selection:
`^emr\.setup_(cli_parser_contracts|cli_isolation|batch4a_comparator|batch4a_parity)$`.
