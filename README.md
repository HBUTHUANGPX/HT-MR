# HT-MR v2.1

HT-MR is a C++20/Rust motion-retargeting implementation with two unified
executables: `umr-native` and `emr-native`. The source tree contains **zero
Python files**. EMR's **32/32 command scripts** have native in-process routes
across `retarget`, `eval`, `tools`, `visualize`, `setup`, and `data`.

The full `configs/emr` payload is shipped unchanged: **52 configuration/support
files plus `registry-sha256.txt` (53 files total)**. Model and dataset assets are
separate inputs; their licenses and availability are not implied by the binary
package. See the [parity map](docs/design/emr-full-parity-map.md) and
[release evidence](docs/evidence/htmr-v2.0-release-verification.json).

Acceptance covers the recorded synthetic/short fixtures, not arbitrary full
production datasets. Native test drivers use independently generated, SHA-checked
frozen references; new original-reference scenarios require offline preparation
outside this repository. Historical evidence describes its recorded revision.

## v2.1 upstream integration

The five upstream commits after `449a344` through `315b40e` are integrated
selectively: RFC1950 compressed motion collections, typed sequence metadata,
missing-translation slicing semantics, proximity candidate fallbacks, and
optional sealed GPU cubins with host-driver provenance. Lazy NPZ pose loading,
the 16-thread regression gate, and the unified EMR runtime are retained.
Acceptance: **506/506 CTests passed** under the Python-denial PATH. Relocated
UMR two-worker collections, PiPlus local-region audit and EMR locomotion produced
zero Python executions and zero forbidden successful opens in strace.
No upstream Python scripts are imported. Historical upstream throughput numbers
are not current HT-MR benchmarks; see the [merge evidence](docs/evidence/htmr-v2.1-umr-independent-workers-merge.json).

## Build and test

A complete build requires the pinned native dependencies and model/reference
fixtures described in [packaging](native/packaging/README.md). A minimal CMake
build is not a full pipeline acceptance build.

```sh
native/packaging/configure_full_build.sh /absolute/build -C /absolute/dependency-cache.cmake
cmake --build /absolute/build -j4
# Use a directory of rejecting python/python3 shims to enforce the test policy.
env PATH=/absolute/python-denial-bin:/usr/bin:/bin \
  PYTHONHOME=/__no_python__ PYTHONPATH=/__no_python__ \
  ctest --test-dir /absolute/build --output-on-failure -j4
```

The v2.0 acceptance build retains all 490 baseline tests and the Step 6A additions.
The release report records the final count and result. Run CTest without an outer
`strace`: two deployment tests invoke their own tracing, and nested ptrace is not
supported. Trace individual relocated production commands instead.

## Assemble and relocate

```sh
native/packaging/install_bundle.sh /absolute/build /absolute/htmr-release-v2.0
native/packaging/audit_bundle.sh /absolute/htmr-release-v2.0
cp -a /absolute/htmr-release-v2.0 /tmp/htmr-relocated
cd /tmp
# No EMR_CONFIG_DIR is needed: configs resolve beside the installed executable.
env -i HOME=/tmp PATH=/usr/bin:/bin /tmp/htmr-relocated/bin/emr-native --help
```

The bundle includes sealed executables and `.runtime` manifests, relative
`$ORIGIN` RPATHs, native libraries, licenses, configs and an independent FFmpeg
closure. Do not edit sealed resources. Source-identity and final-input manifests
are emitted beside the bundle; `audit/SHA256SUMS` records installed payload bytes.

Set `EMR_ASSETS_DIR`, `EMR_DATA_DIR`, `EMR_BODY_MODELS_DIR`, `EMR_MANO_DIR`, dataset
roots, `EMR_OUTPUTS_DIR` and `EMR_CACHE_DIR` for your separate data. For example:

```text
emr-native retarget locomotion --grab s1/clip --robot unitree_g1 --out-dir locomotion
emr-native retarget hoi --clips grab:s1/clip --method decoupled --max-frames 10
emr-native retarget dexterous --clips s1/clip --methods contact_frax --max-frames 10
emr-native eval locomotion --run native=/path/to/amass-like-results --out /path/to/eval
emr-native eval hoi --run native=/path/to/hoi-run --clips grab:s1/clip --out /path/to/table
emr-native eval compare-dexterous --run native=/path/to/hand-run:contact_frax --out /path/to/table
emr-native visualize hoi-compare --clips grab:s1/clip --run native=/path/to/run --out /path/to/videos
emr-native setup fetch-assets --link-from /path/to/local-assets --no-download --check
emr-native data noisy-inputs --src clean --dst noisy
```

Use each command's `--help` for complete options. Eval locomotion expects
AMASS-like SMPL-X or SOMA source metadata; a GRAB retarget output alone is not a
supported reference input. The CPU release is independent of Python and CUDA.
A separate RTX 4090 build verified BONES CUDA fitting; the currently pinned Warp
CUDA 13.4 package is incompatible with the host's CUDA 12.4 driver interface and
is explicitly rejected. This is not a claim that all modules execute on GPU.

## Source layout

- `native/src`, `native/include`: UMR workflow and interfaces.
- `native/emr`: native EMR command families and C++ tests.
- `native/rust`, `native/clarabel_runtime`: native solver backends.
- `native/vendor`, `native/third_party`, `native/reference`: pinned native dependencies.
- `native/packaging`: assembly, sealing, licenses and deployment audits.
- `docs/evidence`: measured results and their scope limitations.
