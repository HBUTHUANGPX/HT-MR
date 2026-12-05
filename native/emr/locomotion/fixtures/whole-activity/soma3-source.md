# SOMA three-frame trajectory reference

`soma3-q.npy` contains only q from the unchanged original public retargeter,
source commit `67ad41c3997b810b0a6b779155f7d9dd57928074`. It is not native output.
The original command driver is outside the repository at
`/home/ubuntu/HPX_LOCO_2/htmr-oracle/freeze_cli_runs.py`.
It loads `native/emr/human/fixtures/soma-random.npz`, slices frames [0,3),
and calls `LocomotionRetargeter('unitree_g1', human_model='soma').retarget`
with bucket 128. This is synthetic prepared SOMA input, not a recording.

- Input SHA256: `36931878bac6a56a226fe5a86ed0714d79369509c0296cfaa0efec2c59e94290`.
- Original saved NPZ: `/home/ubuntu/HPX_LOCO_2/htmr-regression/emr-cli/original/soma3.npz`.
- Original NPZ SHA256: `bfb6a3d2fbb03f767ef1e9ba04ad4c4b754c380b0dcc790421d54e043e499155`.
- Extracted q NPY SHA256: `8d424175aeb32f072fe1750225ca27ea60950e3c9ed7a577a65b45a016aaf156`.

The standalone arithmetic fails at 22/108 values; switching only the execution
profile to the existing whole-Offline implementation gives 0/108 differences.
The public runner test preserves the three-frame input and bucket 128, and
compares every finite float64 value by bits. General robot/fps/config overrides
remain outside this narrow profile extension.

## Complete synthetic 100-frame extension

`soma100-q.npy` uses all 100 frames of the same input, with bucket 128. Its
SHA256 is `9b5d87102ab349525f808d2bec90c10ee3ec7e32be86a8e47ff9454f77d3162a`.
The original source ran with `EMR_JAX_CACHE=0`, `JAX_ENABLE_X64=1`,
`OPENBLAS_NUM_THREADS=1`, `OMP_NUM_THREADS=1`, `PJRT_NPROC=32`, and
`XLA_FLAGS='--xla_cpu_multi_thread_eigen=false --xla_cpu_scheduler_type=CPU_SCHEDULER_TYPE_MEMORY_OPTIMIZED'`.
The external driver is `htmr-oracle/soma-whole-context/original100-cold.py`
(SHA256 `b9a58c71af80cff2c07193b633a1f7523a55468df43cd8bc9fabf7a0f9c8a345`),
under `/home/ubuntu/HPX_LOCO_2`. Original and current CLI match 3600/3600 values.
The first oracle attempt lacked its assets path and failed; a cached run and
the subsequent cold run produced the same reference. Their separate logs are
retained in the external directory. No failed run was rewritten as a pass.
