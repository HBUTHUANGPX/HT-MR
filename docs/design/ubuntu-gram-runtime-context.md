# Linux XLA large Gram: thread-pool context

Date: 2026-12-04. Scope: `native/emr/diffik/xla_gram.cpp/.hpp`; external oracle probes and this evidence. No changes to `assembly.cpp`, shared CMake, fixture data, or the main agent's build directories.

## Result

The existing strict `emr.qp_gram_linux_exact_reference` test changes from **18 cases / 16,876 values / 1,082 different** to **18 cases / 16,876 values / 0 different**. All previous differences were in the final 513×35 weighted Jacobian. The independent assembly and DIFFIK state-machine tests also pass (3/3 focused CTests).

The cause is the **Eigen contraction execution device and its concurrency**, not a special 513-row rule. Native previously used `DefaultDevice`. The original JAX 0.9.1 executable calls the newer XLA `DotThunk` with a non-null **32-thread `ThreadPoolDevice`**, even with `XLA_FLAGS='--xla_cpu_multi_thread_eigen=false intra_op_parallelism_threads=1'`. Eigen's cost model can choose inner-dimension sharding for larger contractions, changing the reduction tree. Merely changing the number of threads is numerically observable.

## Source and runtime evidence

Pinned XLA revision: `3cc8846c10052cc1c32c4db87866eac4e4cdbccd`.

- [DotThunk](https://raw.githubusercontent.com/openxla/xla/3cc8846c10052cc1c32c4db87866eac4e4cdbccd/xla/backends/cpu/runtime/dot_thunk.cc) passes `params.intra_op_threadpool` to `TypedMatMul`, and represents row-major operands by swapping operands and logical transpose flags.
- [dot_lib.h](https://raw.githubusercontent.com/openxla/xla/3cc8846c10052cc1c32c4db87866eac4e4cdbccd/xla/backends/cpu/runtime/dot_lib.h) dispatches on 16-byte pointer alignment, contracts with the supplied device and completion callback, and uses the default device only if the pointer is null.
- [PJRT CPU client](https://raw.githubusercontent.com/openxla/xla/3cc8846c10052cc1c32c4db87866eac4e4cdbccd/xla/pjrt/cpu/cpu_client.cc) derives concurrency from `max(DefaultThreadPoolSize(), cpu_device_count)` and caps the intra-op pool at 256.
- [DefaultThreadPoolSize](https://raw.githubusercontent.com/openxla/xla/3cc8846c10052cc1c32c4db87866eac4e4cdbccd/xla/pjrt/utils.cc) uses the first valid integer in `PJRT_NPROC`, then `NPROC`, otherwise the platform's maximum parallelism. [Linux platform implementation](https://raw.githubusercontent.com/openxla/xla/3cc8846c10052cc1c32c4db87866eac4e4cdbccd/xla/tsl/platform/default/port.cc) counts schedulable CPUs from affinity, with dynamic CPU-set allocation and fallback 4.

A debugger breakpoint at the real runtime `TypedMatMul` reports `DOT_DEVICE_THREADS=32` for the 35×35 output. This is direct evidence, not an inference from environment variables. See [runtime-device.log](../evidence/ubuntu-gram/runtime-device.log). The diagnostic script resolves a build-specific symbol offset in the installed `libjax_common.so`; these offsets are **external diagnostic details only**, absent from production.

Rejected explanations:

| Probe | Observation |
|---|---|
| Eigen 3.4.0 vs XLA-pinned Eigen `dcbaf2d608f306450f1e74949eb87e9a22a7ef4b`, both DefaultDevice | Same 1,082 differences in final case |
| Real XLA and native cache values | Both L1 49,152 / L2 2,097,152 / L3 47,185,920 bytes |
| Real and native blocking heuristic for 513×35 | Both kc=264, mc=35, nc=35 |
| Logical transpose alone, still DefaultDevice | Same 1,082 differences |
| Original JAX multi-thread flag false vs true | Both reproduce the frozen outputs exactly |
| ThreadPoolDevice workers 1 / 2 / 4 | Final case differs by 1,082 / 1,082 / 1,063 scalars respectively |
| ThreadPoolDevice workers 8 / 16 / 32 / 64 | All 18 frozen cases exact |

The Eigen archive was verified against the SHA256 in the [pinned workspace](https://raw.githubusercontent.com/openxla/xla/3cc8846c10052cc1c32c4db87866eac4e4cdbccd/third_party/eigen3/workspace.bzl): `a71517b3815984c1a8174db1ebc58a17d4f5c23c06e377bbc4a5dfc85855a516`. Production retains its existing Eigen 3.4.0 guard; no dependency was installed or upgraded.

## Implementation

The private `HtmrXlaEigen` namespace and raw-pointer ABI remain. The function now uses a reusable thread pool initialized on first use, the original logical transpose and contraction dimensions, 16-byte alignment dispatch, and an asynchronous Eigen contraction followed by a completion wait. Native concurrency follows the pinned **one-device PJRT** policy: valid `PJRT_NPROC`, then `NPROC`, else CPU affinity, clamped to [1,256]. Eigen chooses blocking, sharding and the reduction tree without case-size constants.

This remains an AVX/no-AVX2/no-FMA isolated source under `HTMR_EMR_XLA_AVX_GEMM=ON`. No Python or JAX runtime dependency is introduced. The Linux affinity policy and one-device assumption are deliberate parts of this profile. Changing affinity or environment after first use does not rebuild the pool, analogous to an existing PJRT client.

## Independent verification

Build source: `/home/ubuntu/HPX_LOCO_2/htmr-oracle/gram-diagnostic/source`.
Build directory: `/home/ubuntu/HPX_LOCO_2/HT-MR/build/ubuntu-gram`.

```bash
cmake -S /home/ubuntu/HPX_LOCO_2/htmr-oracle/gram-diagnostic/source \
  -B /home/ubuntu/HPX_LOCO_2/HT-MR/build/ubuntu-gram \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH=/home/ubuntu/HPX_LOCO_2/htmr-deps/sysroot/usr \
  -DHTMR_EMR_XLA_AVX_GEMM=ON -DHTMR_ENABLE_EMR_HOI=OFF
cmake --build /home/ubuntu/HPX_LOCO_2/HT-MR/build/ubuntu-gram \
  --target htmr-test-emr-gram-reference htmr-test-emr-assembly htmr-test-emr-step -j4
ctest --test-dir /home/ubuntu/HPX_LOCO_2/HT-MR/build/ubuntu-gram \
  -R '^(emr.qp_gram_linux_exact_reference|emr.qp_assembly|emr.diffik_state_machine)$' \
  --output-on-failure
```

The source snapshot has 1,390 hashed files. Between the red and green runs, exactly `xla_gram.cpp/.hpp` changed. They match the shared checkout's delivered files. The snapshot intentionally excludes subsequent main-agent `assembly.cpp` changes. See [source verification](../evidence/ubuntu-gram/source-verification.json), [red CTest](../evidence/ubuntu-gram/ctest-red.log), [green CTest](../evidence/ubuntu-gram/ctest-green.log), and [strict counts](../evidence/ubuntu-gram/ctest-gram-verbose.log).

Fresh oracle verification calls the **actual fixed implementation**, compiled from the frozen source, rather than the earlier thread-pool prototype. Every fresh matrix uses independent seed 385091; every oracle runs `jax.jit(lambda a: a.T @ a)` with x64 enabled and the stated legacy single-thread flags. Each fresh shape is checked with aligned and deliberately 8-byte-offset input/output buffers. All comparisons inspect IEEE-754 bits and bytes, report first mismatch and both nonfinite counts, and exit nonzero on any discrepancy.

| Runtime profile | Comparisons | Scalars | Scalar / byte differences | Nonfinite native / oracle |
|---|---:|---:|---:|---:|
| Default affinity 32, including original 18 and 75 fresh shapes twice | 168 | 235,392 | 0 / 0 | 0 / 0 |
| Each of 10 other contexts below | 20 | 35,984 | 0 / 0 | 0 / 0 |
| **Total** | **368** | **595,232** | **0 / 0** | **0 / 0** |

Other contexts: `PJRT_NPROC` 1, 2, 4, 8, 32; `NPROC=3` fallback; invalid `PJRT_NPROC` with `NPROC=4`; negative `PJRT_NPROC` clamped to one device; `PJRT_NPROC=2` overriding `NPROC=8`; and neither variable with affinity restricted to 4 CPUs. Each context runs in a new process and compares against a fresh JAX oracle in that same context, rather than incorrectly reusing the 32-thread frozen expected values.

The 75 fresh shapes cross k=129,256,257,384,511,512,513,514,768,1024,1025,2049 with n=4,16,29,35,64; and k=4,16,64,90,128 with n=33,35,64. The ten alternative contexts each exercise 10 shapes around those reduction boundaries, including 513×64 and 2049×64. See [aggregate](../evidence/ubuntu-gram/production-summary.json) and per-profile JSON reports in the same directory.

External reproduction:

```bash
python3 /home/ubuntu/HPX_LOCO_2/htmr-oracle/gram-diagnostic/run_production_checks.py
```

The wrapper `.so` is built with `g++ -std=c++20 -O3 -pthread -fPIC -shared -mavx -mno-avx2 -mno-avx512f -mno-fma -ffp-contract=off -fno-fast-math -I/usr/include/eigen3 production-probe.cpp -o production-probe.so`. The runner selects the existing oracle Python and preloads system `libstdc++.so.6` because that Python environment's bundled older C++ library lacks the compiler's thread-pool symbol version. This is an external probe loader requirement; the native CTest executable runs directly.

## Integration boundary and remaining work

- Existing `assembly-gram.json` describes its profile as “single-thread CPU”. That describes supplied flags, **not the observed 32-thread DotThunk device**. Main should update the profile metadata and freeze `PJRT_NPROC=32` in any replay intended to reproduce this captured context. This task does not edit shared fixtures or CMake.
- The existing option and source compile flags remain required. No additional CMake source or target is needed for this fix; all three standalone executables linked successfully on this Ubuntu environment.
- This evidence establishes exactness for the recorded cases and contexts on the stated Linux AVX profile. It does not assert arbitrary CPU/cache/compiler/Eigen versions or multi-device PJRT compatibility.
- Main's current assembly arithmetic and remaining point-Jacobian/G/h/cost differences require main integration reruns. This fix does not claim complete QP or trajectory acceptance.
- Collision implementation remains available as previously handed off, but its original strict test still has 8,058 scalar differences and its short trajectories are not bitwise equal; see [sphere/links report](ubuntu-sphere-links-collision.md). The Gram fix does not resolve those independent gaps.

All captured evidence has a size/SHA256 manifest; external binary artifacts have absolute paths and hashes in `external-artifacts.json`. Production files remain in the shared checkout; no commit or shared build was performed.

## Evidence packaging correction

The nine Python oracle scripts formerly copied into this evidence directory violated `repository.no_python`; those checkout copies were removed after SHA256 equality checks against the existing external originals. They remain exclusively under `/home/ubuntu/HPX_LOCO_2/htmr-oracle/gram-diagnostic`. [External script manifest](../evidence/ubuntu-gram/external-oracle-scripts.json) records each absolute path, size and SHA256. The numerical results are unchanged. The no-Python guard is not relaxed.
