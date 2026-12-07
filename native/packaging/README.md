# Native Runtime Packaging & Sealing (`native/packaging/`)

`native/packaging/` assembles self-contained, relocatable, cryptographically sealed Linux distributions for HT-MR's C++ executables (`htmr`, `umr-native`, `emr-native`, `spark-native`) with **zero Python files or `libpython` dependencies**.

## 1. Packaging Architecture & Security Contract

1. **Direct C++ ELF Entry (`__wrap_main`)**:
   - On Linux builds, `runtime.cmake` links `htmr-runtime` (`native/common/runtime_library.cpp` and `native/common/runtime_entry.cpp`) into production and test executables with `-Wl,--wrap=main`.
   - Each sealed executable `<exe>` is paired with a sibling `<exe>.runtime` manifest whose SHA-256 digest is embedded directly inside `<exe>`'s `.htmr_sha` ELF section (`seal_runtime.cmake`).
   - Before `main()` runs, `__wrap_main` verifies `<exe>.runtime` against `.htmr_sha` and verifies the SHA-256 of every bundled `resource/*` payload (configs, UI assets, optional CUDA CUBINs). Any byte modification causes immediate rejection before user code executes.

2. **Transitive ELF Closure & Relative `$ORIGIN` RPATHs**:
   - `install_bundle.sh` resolves each executable's shared-library closure via `ldd` (including same-inode sibling `DT_NEEDED` `SONAME`s such as `libblas.so.3` alongside `liblapack.so.3`), isolates `bin/ffmpeg`'s library closure under `lib/ffmpeg/`, rejects any `libpython*` or `*.cpython-*` dependency, and rewrites all ELF RPATHs to relative `$ORIGIN:$ORIGIN/../lib` via `patchelf` (leaving `ld-linux*` untouched).
   - Host-owned NVIDIA kernel/driver libraries (`libcuda.so*`, `libnvidia-*.so*`, `libGLX_nvidia.so*`, `libEGL_nvidia.so*`) are intentionally excluded from `lib/` and recorded by hash in `audit/host-driver-requirements.tsv`.

3. **License & Provenance Sidecars**:
   - `collect_licenses.sh` requires a matching license/copyright file for every bundled ELF artifact (via system `dpkg`, `providers.tsv`, or explicit `HTMR_LICENSE_MAP`) and writes `share/licenses/index.tsv`.
   - Developer-path provenance manifests (`<dest>.source-identity.tsv` and `<dest>.final-inputs.tsv`) are emitted **beside** the installed directory rather than inside it, keeping build-host paths out of distributed files.

---

## 2. Assembling & Auditing a Bundle

Build the configured Linux targets first, then assemble and audit into a fresh destination directory:

```sh
PATCHELF=/usr/bin/patchelf \
HTMR_FFMPEG=/usr/bin/ffmpeg \
  ./native/packaging/install_bundle.sh /absolute/build /absolute/htmr-bundle
  # Optional flags:
  #   --include-tests            Include test executables in bin/
  #   --gpu-cubin /path/to.cubin Seal GPU normal-Jacobian CUBIN at share/umr/cuda/normal_jacobian.cubin

./native/packaging/audit_bundle.sh /absolute/htmr-bundle
```

### Environment Variables Consumed by `install_bundle.sh`

| Variable | Purpose |
| :--- | :--- |
| `PATCHELF` | Path to `patchelf` binary (defaults to `patchelf` on `PATH`; supply `>= 0.14.3`) |
| `HTMR_FFMPEG` | Path to an unpatched native `ffmpeg` ELF binary (bundled into `bin/ffmpeg` + `lib/ffmpeg/`) |
| `HTMR_LICENSE_MAP` | Optional TSV file (`<lib_basename>\t<license_dir>`) supplying license directories for non-system C++ libraries |
| `HTMR_BUNDLE_EXECUTABLE_LIST` | Optional newline-separated override file listing specific built executables to bundle (defaults to `runtime-production-executables.txt`) |

### Installed Directory Layout

```text
<bundle>/
├── ASSEMBLED
├── audit/
│   ├── SHA256SUMS                 # SHA-256 of every file under bin/, lib/, share/
│   ├── ldd.txt                    # Clean env -i ldd verification log
│   └── host-driver-requirements.tsv
├── bin/
│   ├── htmr (+ .runtime)
│   ├── umr-native (+ .runtime)
│   ├── emr-native (+ .runtime)
│   ├── spark-native (+ .runtime)
│   └── ffmpeg
├── lib/                           # Relative $ORIGIN shared-library closure (+ lib/ffmpeg/, lib/htmr/mkl/, lib/usd/)
└── share/
    ├── htmr/configs/{umr,emr,spark}/ # Sealed default configs discovered relative to ../share/htmr/configs/
    ├── umr/{viser-1.1.1,soma_warp,warp,cuda}/
    └── licenses/
```

---

## 3. Relocation & `strace` Isolation Verification

Verify relocated execution from an empty working directory under `env -i` and audit system calls with `audit_trace.sh` (do not wrap CTest itself in an outer `strace`, as internal deployment tests invoke `ptrace` directly):

```sh
cp -a /absolute/htmr-bundle /tmp/htmr-relocated
mkdir -p /tmp/empty-cwd /tmp/trace-out

(cd /tmp/empty-cwd && env -i HOME=/tmp PATH=/usr/bin:/bin \
  SPARK_ASSETS_DIR=/path/to/readonly-assets \
  strace -f -qq -s 4096 -e trace=execve,openat -o /tmp/trace-out/spark.strace \
  /tmp/htmr-relocated/bin/spark-native retarget \
    --robot g1 --motion /path/to/clip.npz --frames 20 --stage kdto \
    --out /tmp/trace-out/out.npz)

./native/packaging/audit_trace.sh /tmp/trace-out/spark.strace
```

`audit_trace.sh` parses split/resumed multi-thread `strace` records and exits non-zero if any `python*` execution or any successful `openat` to `.py`/`.pyc` files, `libpython`, `.venv`, `site-packages`, `anaconda`, or build checkouts occurs.
