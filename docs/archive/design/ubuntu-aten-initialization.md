# ATen process initialization, Linux x86-64

The native ATen dependency closure now uses `umr-aten-initialized`. Its startup
object is placed on final link lines, rather than left as an unreferenced member
of a static archive. It initializes before application C++ globals/main; library
loaders also have the idempotent `umr::initialize_aten_runtime()` API. BodyRuntime,
body device resolution, and SmplxModel call the same API. The dynamic Torch
coexistence test calls it after loading Torch. Non-Linux/x86-64 builds perform no
VML initialization and retain their existing numerical profile.

The initializer checks that host sin/cos and mode functions come from the same
`libtorch_cpu.so`, then uses `std::call_once` to finish scalar HA sin/cos dispatch
initialization before parallel work. It never changes ATen/MKL thread counts and
never enters the isolated primitives MKL namespace. It preserves errno, floating
point environment and VML mode. In this pinned MKL, specifying FTZDAZ_OFF changes
sticky mode bits that a subsequent FTZDAZ_CURRENT does not clear; initialization
therefore preserves the existing FTZDAZ/error policy and changes only the
per-call accuracy to HA, restoring the saved mode afterward. Unsupported global
MKL interposition fails closed before application work.

The production CMake entry points are `umr-body-model` (PUBLIC dependency) and
`umr-probe-aten`; EMR's direct ATen gate uses the same startup object. The explicit
concurrent initialization test deliberately links only the runtime, without the
startup object, and races eight callers. No test-only warmup is used by the main
primitive gate. No new opt-out flag is introduced. Existing `ATEN_ROOT` and
`HTMR_EMR_PRIMITIVES_TEST_ATEN_ROOT`/MKL profile options remain in use.

Explicit CTest gates:

- `emr.primitives_mkl_aten_namespace_16_threads`
- `emr.aten_concurrent_initialization_16_threads`

Both set `OMP_NUM_THREADS=16;MKL_NUM_THREADS=16` and require ATen to report 16.
The previous namespace/rotation/trig gates remain registered. Active native
CTest OMP/MKL single-thread environment overrides and native dependency/audit
build-script overrides were removed; original oracle provenance was retained.
User-selected batch-worker thread counts and existing unrelated legacy unit
fixtures' internal thread choices are not a new determinism mechanism.

## Evidence and acceptance boundary

Evidence directory: `/home/ubuntu/HPX_LOCO_2/htmr-full-closure/mkl`.

- `red-runs.json`: before the production fix, first parallel sin at index 10005
  differs from host HA. The initial manual harness missing the profile macro is
  separately retained as `red-harness-missing-profile-*`, not counted as a bug.
- `final-cohort/cold-runs.json` (and the retained initial `cold-runs.json`):
  100/100 fresh production-startup processes per cohort, each retaining
  all 26,116 original primitive fixture comparisons plus first-call scalar-HA
  checks and before/after sin/cos/bmm/matmul comparisons; also 100/100 fresh
  concurrent-init processes, each checking 192,032 values. Binary and fixture
  hashes unchanged during both cohorts. Per-run exit/stdout/stderr are retained.
- `provider.full.log`, `provider.summary.log`, `foreign-provider.json`: host
  Torch binds in namespace 0; primitive bridge uses private MKL namespace 1;
  global-MKL preload is rejected. Rejection is provider protection, not evidence
  that the earlier mixed runtime necessarily produced wrong numbers.
- `aten-link-coverage.json`, `retarget-elf.txt`, `retarget-init-array.txt`,
  `retarget-nm.txt`: production dependency retention and startup proof.

**Separate remaining strict-profile failure:** after removing SMPL-X replay and
motion-test internal single-thread settings, the original motion fixture has
4,748/48,524 differences at 16 threads. The original one-thread diagnostic is
48,524/48,524 exact. Two independent 16-thread full55 replays agree on all 3,466
values, while 16 versus 1 differs on 350 (78 rest-position and 272 posed-position
values, zero rotation differences). The first observed divergence is the rest
joint contraction, before Rodrigues. This is a deterministic thread-count
arithmetic-profile difference, not evidence of recurring cold-start sin drift.
Do not restore thread clamping, modify fixtures, or claim the full body/trajectory
suite is green. `contraction-root.json` confirms original Torch produces exactly the native
rest values at each thread count: shaped vertices match on all 31,425 values,
while `einsum("bik,ji->bjk")` differs on 78/165 rest values between 1 and 16
threads (maximum 5.55e-16). Its fixed-order reduction profile needs separate ownership and
verification. The initialization/100-process gate does not close that failure.
