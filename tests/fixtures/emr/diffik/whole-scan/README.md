# Whole Offline scan integration fixture

`integration.bin` freezes identical recorded q/v/dt scan inputs through the
original HLO integration graph and its immediate consumers. It is independent
of the native integration implementation and contains 5 adjacent post-
convergence scan updates (frames 1–5) plus the actual new-run frame 274; both
substeps and two contexts per input (24 records total). Frame 274 inputs come
from a fresh externally wrapped run whose complete 142,020-value q output was
bitwise identical to the saved `scan-context-cli` result. That run output has
its first mismatch at frame index 274. This fixture is a local arithmetic regression, not a solved
trajectory.

Binary format is little endian. Header: 8 bytes `HTMRSCN1`, then six uint32:
schema version (1), record count (24), q width (36), velocity width (35),
record bytes (944), reserved (0). Each record: uint32 output frame index,
source substep (0 or 1), integration context (1 or 2), flags; then binary64
q[36], v[35], dt[1], expected stored q[36], raw quaternion[4], FK consumer
quaternion[4]. If flag bit 1 is absent, the final four values are reserved +0
and not an expected FK output. Flag bit 0 indicates stored/raw outputs; bit 1
indicates FK output. Context 1 replays the first scan substep integration plus
its collapsed FK consumer. Context 2 replays the second scan substep
integration and stored frame materialization; it intentionally does not claim
an immediate FK consumer at that boundary.

Provenance, absolute source/object paths, sizes, hashes, exact inputs and
per-record cross-checks are in `provenance.json`. Frames 1–5 were frozen from the initial external boundary trace. Frame 274 was
captured by externally wrapping the scan-context CLI and independently replayed
from original XLA objects at the captured q/v/dt. The wrapped CLI output
(`/home/ubuntu/HPX_LOCO_2/htmr-oracle/frame4-context/scan-output/dance1_subject2.npz`)
was verified bitwise against the saved run. Raw object binaries and LLVM/HLO
inputs are hashed in provenance. The frame1–5 data remains a probe suite; the
frame274 records specifically correspond to the new run that first differs
from the original trajectory at output frame index 274.
Each context pair consumes one and the same q/v/dt values; they are retained
separately to make intended caller selection testable. Context 1 is the
first-substep original scan consumer. Context 2 supplies the second-substep
materialized stored q and does not assert an immediate FK consumer.

No source, tests, or CMake files are included here. Intended consumer is the
main-owned explicit scan integration API and its independent bitwise test.


Record offsets (bytes from record start): frame 0, source substep 4, context 8,
flags 12, input q 16, input v 304, dt 584, expected stored q 592,
expected raw wxyz quaternion 880, expected FK wxyz quaternion 912.
Stored quaternion is `expected_stored_q[3:7]`. There is no padding.

Test all 36 stored q components for every record, raw quaternion if exposed,
and the four FK components only when `(flags & 2) != 0`. Flags=1 does not mean
that FK is zero; it means no immediate collapsed FK consumer is observed in
that original second-substep context. Context-1 records with source substep=1
are deliberate identical-input kernel probes, not a claim that the actual
second-substep result consumes that FK quaternion before frame reset.

All recorded dt values equal the original scan literal `1/30` bitwise.
No arbitrary-dt, convergence-context or corrected full-trajectory acceptance
is implied. Python exporters/validators remain outside the repository.
