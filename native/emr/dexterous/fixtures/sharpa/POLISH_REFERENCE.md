# Original sequential polish reference

`polish-original.txt` is an additional component reference, not a replacement for
the existing raw solver reference and not real captured motion acceptance.
Inputs are the unchanged four frames in `frames.txt`, with an explicit filtered
reference pose (the initializer plus translation `[0.0002,-0.0001,0.0003]`).
The reference is stored first, followed by the original polished poses and
`iters,total,viol` per frame. Format: `HTPOL001 T nv`, then row-major doubles.

Expected outputs come from unchanged EMR `67ad41c` `make_engine` /
`step.polish_chunk`, default polish settings enabled. Native outputs are never
used as expected values. An independent run with JAX persistent compilation
cache disabled produced the identical file. SHA256:
`4fb92c86b2245b0e5f575d9746950436d5d350eb31515700c6f4e7a1a7137c81`.

External reproducibility drivers and raw logs are in
`/home/ubuntu/HPX_LOCO_2/htmr-full-closure/hand-pipeline/`:
`freeze-polish.py`, `freeze-polish-cold.py`, and `polish-oracle*.log`.
This gate compares every output bit, including metrics. Initial native result:
70/124 differing scalars, maximum absolute difference 9.0995e-5 (cost), with
matching iteration counts. The failure remains an engineering task.
