# Original small-QP CPU goldens

See `docs/evidence/ubuntu-assembly-small/README.md` for source provenance, coverage,
red/green results, exact commands and target limitations. Python oracle scripts
are outside the checkout; all registered tests execute native code only.

`original-qp*.bin`: little-endian uint32 case count. Each case contains uint32
rows,columns then float64 arrays in order J(row-major), desired, weights,
regularization, damping(scalar), expected P(row-major), expected c, cost(scalar).
Use htmr-test-emr-small-assembly-reference.

`w-weighted-vector.bin`: 80 standalone weighted dots, rows1..80, width35.
`full-weighted-vector.bin`: weighted-vector projection of the 136 original QPs.
Both use the existing vector reader's weighted format: uint32 count; per case
uint32 rows,columns; float64 J(row-major), desired, weights, expected c.
Use htmr-test-emr-vector-reference with the `weighted` argument.

No tolerance is applied. SHA256SUMS identifies the frozen bytes.
