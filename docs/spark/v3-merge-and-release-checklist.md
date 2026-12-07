# HT-MR v3.0 Merge & Release Checklist (`feat/native-spark` -> `v3.0.0`)

This checklist documents the exact procedure for merging `feat/native-spark` onto the finalized **HT-MR v2.3** baseline and sealing **HT-MR v3.0**.

## 1. Branch Footprint & Conflict Surface

`feat/native-spark` intentionally keeps modifications to existing HT-MR files minimal so merging onto `v2.3` is nearly conflict-free:

### New Self-Contained Directories & Assets
- `native/spark/` — Pure C++20 SPARK library (`htmr-spark-core`), production CLI (`spark-native`), and 3 CTest executables (`htmr-test-spark-*`)
- `configs/spark/` — Robot configs (`unitree_g1.json`, `piplus_40v_0908.json`), schema `README.md`, and `registry-sha256.txt`
- `assets/piplus_40v_0908/piplus_40v_260908.urdf` — Floating-base URDF with full inertials and effort limits corresponding to `piplus_40v_260908_no_hyperextension.xml`
- `docs/spark/` & `docs/evidence/spark-stage1-stage2-mac-verification.json` — Architecture manual, paper-fidelity notes, and verification report

### Touched Existing Files (7 files total)
1. `CMakeLists.txt` — Adds `option(HTMR_ENABLE_SPARK ... ON)` + `add_subdirectory(native/spark)` before `htmr_enable_test_assertions()`, and guards Linux-only `deployment.trace_audit`
2. `native/packaging/runtime.cmake` — Adds `spark` to `target MATCHES "^(htmr|umr|emr|spark)"` so `spark-native` is automatically sealed on Linux builds
3. `native/packaging/finalize_runtime.cmake` & `native/packaging/register_runtimes.cmake` — Keeps `htmr-runtime` static linking active on both macOS and Linux while gating ELF-only bundle/tamper targets on `CMAKE_SYSTEM_NAME STREQUAL "Linux"`
4. `native/packaging/install_bundle.sh` — Iterates `for cfg_family in emr spark` so `configs/spark` is copied to `share/htmr/configs/spark` and sealed as `resource/config/spark/*`
5. `native/packaging/collect_licenses.sh` — Recognizes `spark-*` alongside `umr*` / `emr-*` for repository `LICENSE` provenance
6. `native/src/runtime_library.cpp` — Adds `#ifdef __APPLE__` Mach-O dyld / `_NSGetExecutablePath` support while keeping Linux `/proc/self/exe` + `dl_iterate_phdr` paths bit-identical

> **Note**: Top-level `README.md` was intentionally left untouched on `feat/native-spark` to avoid conflicting with `v2.3` release notes. Apply Section 4 below during the `v3.0.0` release commit.

---

## 2. Linux Build Dependencies (Ubuntu 22.04/24.04 / `aliyun-4090-4`)

Before configuring with `-DHTMR_ENABLE_SPARK=ON` on the Linux packaging host, ensure native C++ libraries for Pinocchio, URDFDOM, Coal/HPP-FCL, and IPOPT+MUMPS are installed (zero Python runtime dependencies):

```sh
# Ubuntu / Debian (or robotpkg / Conda-forge pure C++ prefix without libpython linkage)
# Note on Ubuntu 22.04 (GCC 11.4): when linking against a newer Conda-forge libpinocchio/libcoal
# prefix ($DEPS), create `ln -sf $DEPS/lib/libstdc++.so.6 $DEPS/lib/libstdc++.so` and pass
# `-DCMAKE_EXE_LINKER_FLAGS="-L$DEPS/lib -Wl,-rpath-link,$DEPS/lib"` so ld resolves GLIBCXX_3.4.31+.
sudo apt-get update && sudo apt-get install -y \
  coinor-libipopt-dev \
  liburdfdom-dev \
  liburdfdom-headers-dev \
  libboost-filesystem-dev \
  libboost-serialization-dev
# Pinocchio >= 3.x / 4.x + libcoal (or libhpp-fcl) via robotpkg or pinned C++ prefix:
# Pass -DCMAKE_PREFIX_PATH=/opt/openrobots (or add paths to dependency-cache.cmake)
```

Verify zero `libpython` linkage on the built Linux binary:
```sh
ldd /absolute/build/native/spark/spark-native | grep -i python && exit 1 || echo "CLEAN: zero libpython"
```

---

## 3. Step-by-Step Merge & Sealed Release Procedure (`v2.3` -> `v3.0.0`)

```sh
# 1. Fetch finalized v2.3 release branch/tag and create v3.0 release branch
git fetch origin
git checkout -b release/htmr-native-v3.0 v2.3.0
git merge --no-ff feat/native-spark -m "Merge native SPARK kinodynamic retargeting for HT-MR v3.0"

# 2. Verify zero Python files in repository
cmake -DROOT="$PWD" -P cmake/no_python.cmake

# 3. Configure & build full unified native suite (umr-native + emr-native + spark-native)
native/packaging/configure_full_build.sh /absolute/build-v3 -C /absolute/dependency-cache.cmake -DHTMR_ENABLE_SPARK=ON
cmake --build /absolute/build-v3 -j8

# 4. Run full CTest gate under Python-denial environment
env PATH=/absolute/python-denial-bin:/usr/bin:/bin \
  PYTHONHOME=/__no_python__ PYTHONPATH=/__no_python__ \
  ctest --test-dir /absolute/build-v3 --output-on-failure -j4

# 5. Assemble & audit sealed Linux distribution bundle
PATCHELF=/usr/bin/patchelf HTMR_FFMPEG=/usr/bin/ffmpeg \
  native/packaging/install_bundle.sh /absolute/build-v3 /absolute/htmr-release-v3.0
native/packaging/audit_bundle.sh /absolute/htmr-release-v3.0

# 6. Relocated strace acceptance on spark-native (zero Python, zero source-tree opens)
cp -a /absolute/htmr-release-v3.0 /tmp/htmr-v3-relocated
mkdir -p /tmp/empty-cwd /tmp/spark-trace-out
(cd /tmp/empty-cwd && env -i HOME=/tmp PATH=/usr/bin:/bin \
  SPARK_ASSETS_DIR=/path/to/readonly-assets \
  strace -f -qq -s 4096 -e trace=execve,openat -o /tmp/spark-trace-out/spark.strace \
  /tmp/htmr-v3-relocated/bin/spark-native retarget \
    --robot g1 --motion /path/to/clip.bvh --frames 40 --stage kdto \
    --out /tmp/spark-trace-out/out.npz)
native/packaging/audit_trace.sh /tmp/spark-trace-out/spark.strace
```

---

## 4. Version Bump & Top-Level `README.md` Update for `v3.0.0`

1. In `CMakeLists.txt`, update `project(ht_mr VERSION 3.0.0 LANGUAGES CXX)`.
2. In `native/spark/spark_main.cpp`, update `kSparkVersion` from `3.0.0-rc1` to `3.0.0`.
3. Update `README.md` header to `# HT-MR v3.0`:
   - State the **three unified native executables**: `umr-native`, `emr-native`, and `spark-native` (`0` Python files).
   - Add a `## v3.0 native SPARK integration` section linking to `docs/spark/README.md`, `configs/spark/README.md`, and the Linux v3.0 release verification JSON under `docs/evidence/`.
   - Tag `v3.0.0` once CTest + `audit_bundle.sh` + `audit_trace.sh` are green.
