# HT-MR

C++20 / Rust motion retargeting. Derived from HT_UMR commit
`449a344689f32e5339ecd7dee1b9f6b9d73db4ca`.

This repository is being migrated to a native-only maintained codebase. EMR
integration is in progress and has **not** passed full-trajectory parity acceptance.
See [design](docs/design/ht-mr.md) and [implementation plan](docs/plans/ht-mr.md).
Historical reports under docs describe their recorded commits, not this checkout.

## Layout

- `native/src`, `native/include`: existing native workflow and public interfaces.
- `native/kernels`: C++ kernels formerly housed under Python scripts.
- `native/rust`: retained Rust compatibility QP backend.
- `native/clarabel_runtime`: UMR native solver ABI.
- `native/tests`: native regression tests.
- `native/vendor`, `native/third_party`, `native/reference`: pinned dependencies and notices.
- `robot_configs`, `assets`, `sample_data`: original configuration and reference inputs.
- `docs/design`, `docs/plans`: current design, acceptance gates and progress.

Configure from this root with CMake. Optional workflow components require their
explicit pinned native dependencies; a minimal build is not the complete pipeline.
Python references live outside this repository. No Python runtime is permitted in
the delivered workflow. C++ implementations of pickle/string semantics remain
necessary for compatibility with existing data formats.

## EMR native entry point

The unified `emr-native` executable is built with the native EMR targets. The
current verified commands are:

```text
emr-native retarget locomotion ...
emr-native retarget dexterous ...
emr-native retarget hoi ...
emr-native eval locomotion REFERENCE.npz NATIVE.npz --max-frames 30
emr-native eval compare-dexterous REFERENCE.npz NATIVE.npz --max-frames 30
emr-native eval hoi REFERENCE.npz NATIVE.npz --max-frames 30
emr-native visualize locomotion --root ROOT ...
emr-native setup fetch-assets --link-from LOCAL_ASSETS --no-download --check
emr-native data lafan1-to-smplx --bvh-file INPUT.bvh --model-path MODEL --out OUTPUT.npz
```

The eval adapters report shape, dtype/finite status, mean and maximum absolute
error, and bit-exact ratio. Full reference flag and output-schema parity for
the remaining EMR scripts is tracked in `docs/design/emr-full-parity-map.md`.
