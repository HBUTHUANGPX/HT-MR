# Assembly exactness investigation

Local Apple AArch64, pinned JAX 0.9.1, original weighted QP formula.
The external probe `.references/oracle/assembly_parity.py` is not a full motion test.

Baseline mismatches:
- n=3, rows=6: P 2 values, c 2 values, cost 1 value.
- n=35, rows=90: P 24 values; c and cost exact.
- n=35, rows=130: P 27 values; c and cost exact.

Most 35-dof P differences occur in the final row/column, consistent with Eigen
matrix multiplication scalar edge kernels rather than an objective difference.
An explicit sequential FMA dot eliminated all but 1 and 2 P differences for the
35-dof shapes, but was not exact. Row-major Eigen changed which edge differed;
it did not fix parity. Both experiments were reverted, preserving the original
assembly implementation instead of introducing shape-specific patches.

XLA dump `/tmp/htmr-assembly-xla` shows that cost is not necessarily evaluated as
an independently reduced constraint penalty then a final addition: the compiler
fuses the task error as the starting addend of its constraint GEMV. Consequently,
a standalone equivalent reduction can differ even with identical operands.
The c calculation is also a fused weighted dot. Exactness therefore requires
matching the complete compiled arithmetic context, not only the mathematical
formula or a library switch. The remaining P edge cases need inspection of the
pinned XLA matrix multiplication implementation and generated object code.

No tolerance was relaxed and no passing acceptance fixture was fabricated.
`docs/design/assembly-parity.json` contains the restored baseline result.
