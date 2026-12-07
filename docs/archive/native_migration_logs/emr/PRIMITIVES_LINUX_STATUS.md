# Linux primitives profile status

2026-12-04: standalone LP64 sequential MKL 2024.2 profile passes the original
Linux oracle: 2112 rotation doubles, 256 segment doubles and 24004 trig doubles,
zero differing bits. Five independent-build CTests passed, including invariants,
preprocess and the existing XLA exp gate. No main build was run.

Root causes: the original Linux Torch small batched skew product is unfused
(64 entries differ from explicit FMA); its double sin/cos uses MKL VML HA,
not the SLEEF vector wrapper. SLEEF sin differs at 3/132 angles; moving from
two to eight lanes does not fix it. glibc matches those 132 but fails 20 sin
and 26 cos outputs on the extended probe, so libm substitution was rejected.
Reference-matrix quaternion and reference-quaternion log stages are exact.

The opt-in profile affects Rodrigues only. Generic multiply, existing SLEEF
functions and the Apple path remain unchanged. Without MKL, all platforms retain
emr.primitives_exact_reference against the unchanged historical Apple fixture.
On Linux this is a deliberately failing strict diagnostic, not skipped or
WILL_FAIL. With MKL, separate Linux rotation and trig gates use the sourced
Linux fixtures. Neither configuration can silently omit the rotation gate.
No claim of Apple execution, all-platform parity or downstream retarget
acceptance is made.

## Build and loading boundary

Set HTMR_EMR_PRIMITIVES_MKL_LIBRARY to:
/home/ubuntu/HPX_LOCO_2/htmr-oracle/primitives-linux-diagnostic/mkl/mkl-2024.2.0.data/data/lib/libmkl_intel_lp64.so.2

Set HTMR_EMR_PRIMITIVES_MKL_INCLUDE_DIR to:
/home/ubuntu/HPX_LOCO_2/htmr-oracle/primitives-linux-diagnostic/mkl-include/mkl_include-2024.2.0.data/data/include

The published profile uses glibc Linux x86_64 dlmopen isolation. The host links
only libdl for this runtime; a private bridge owns LP64/sequential/core and is
loaded with LM_ID_NEWLM, RTLD_LOCAL | RTLD_NOW. The runtime rejects the base
namespace, unexpected MKL components and components outside the pinned canonical
directory. It audits the full link-map before VML and after sin/cos warmup,
checks entrypoint providers and MKL 2024.2 build 20240605, and retains one namespace
for process lifetime. No exceptions or allocated ownership cross the narrow C ABI.
Failure throws in the host; there is no fallback to global MKL.

Published-source verification: five independent CTests pass (strict rotation,
strict trig, Torch-first, runtime-first, directly linked ATen). Rotation includes
matrix, quaternion and axis-angle: 2112 doubles; segments: 256; trig: 24004.
ATen sin/cos/bmm/matmul remain bitwise unchanged, with intra/inter-op threads
unchanged at 16/16; concurrent first initialization is covered. ELF inspection
shows no standalone MKL DT_NEEDED in the host. LD_DEBUG confirms Torch VML
references bind Torch in namespace 0 while the bridge binds pinned MKL in its
private namespace. A foreign sequential library via LD_LIBRARY_PATH is rejected.

Optional additional test configuration:
HTMR_EMR_PRIMITIVES_TEST_ATEN_ROOT=/home/ubuntu/HPX_LOCO_2/htmr-oracle-env/lib/python3.12/site-packages/torch

The bridge path and MKL directory are compiled as absolute build paths; this is
not a relocatable installation scheme. Preserve the bridge and complete matching
MKL directory (including CPU dispatch libraries) and vendor license when packaging.
Current CPU validation covers AVX512 dispatch only. Runtime audits paths/version,
not file contents: same-directory replacement is outside this check; pin content
using the external MKL_SHA256SUMS manifest. No MKL binaries or license were added
to this repository. macOS/SLEEF and no-MKL strict diagnostics remain unchanged.

Publication evidence:
/home/ubuntu/HPX_LOCO_2/htmr-oracle/primitives-linux-isolation
publish-ctest.log, publish-aten.log, publish-bindings.log, publish-host-elf.log,
publish-bridge-elf.log, publish-foreign-reject.log, PUBLISHED_SHA256SUMS.
Earlier snapshot smplx.log covers two synthetic real-model frames only.
Full main CLI 3945/GRAB3/full-suite revalidation is pending the coordinating user;
earlier main-build passing results are not claims about this isolated publication.

Downloaded wheels (outside repository):

- mkl-2024.2.0: 8b4b731a5652258d84e10dd9c28d68d391e5a81a97a482348f602649837611da
- mkl_include-2024.2.0: 63ed16ece64d9420e9fe1d5e1b55e0680632b61ad1c0e5f207b17f85233fcc09

Evidence directory:
/home/ubuntu/HPX_LOCO_2/htmr-oracle/primitives-linux-diagnostic

ctest-final.log, trig-final.log, loader.log, oracle-vs-existing.json,
native-vs-linux.log (pre-fix), stages.log (pre-fix). The build directory is
/home/ubuntu/HPX_LOCO_2/htmr-oracle/hand-cost-regression.

Source changes are uncommitted; cost sources and main build directories were
not modified. Main full build is intentionally deferred to the coordinating user.
