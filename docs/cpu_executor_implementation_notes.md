# Native CPU batch executors

The native batch configuration accepts `batch.cpu_executor` with values
`"process"` and `"thread"`. Explicit process mode uses a persistent
`cpu-worker` subprocess per consumer. Thread mode calls the same C++ retarget
function directly from the existing bounded consumer pool. When the field is
omitted, the existing `persistent_workers` settings still apply. The batch
summary records the executor.

For the thread route, start the native CLI with single-threaded BLAS and
OpenMP, and use `--retarget-cpu-threads 1`. The environment must be in place
before process startup so worker threads can use the libraries without
mutating global configuration. A device list is compatible with these
explicit CPU modes when decoupled source preprocessing uses the devices.

```sh
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 \
  /path/to/umr-native batch --root /path/to/HT_UMR \
  --config /path/to/retarget.json --batch-config /path/to/batch.json \
  --workers 4 --retarget-cpu-threads 1
```

## Worker isolation

- Each retarget invocation owns its model and data, collision data, solver
  buffers, source-feature/cache readers, SMPL-X model cache, and warm-start
  trajectory. The inference path explicitly uses the CPU in a thread, matching
  the CPU subprocess visibility. Existing solve, frame ordering, LQR and FP64
  calculations are shared.
- A mutex covers legacy MuJoCo model compilation and the associated XML
  preparation. Optional object-model initialization uses the same lock.
  Retarget does not install MuJoCo callbacks. Trajectory solving does not
  hold the mutex. The pinning check for BLAS/OpenMP reads environment settings.
  The worker saves its floating-point environment, applies the standard
  defaults used at executable startup and restores the prior environment.
- Native profiling state and Rust Clarabel diagnostic counters use
  thread-local storage. Clarabel numerical state is owned by its solver
  instance. The thread worker returns its own profile value. Retarget and
  object diagnostics use a per-job stream and batch console emission is
  synchronized. Thread mode rejects the shared
  `UMR_SOURCE_FEATURE_AUDIT` file override.
- Batch validates unique job IDs and normalized result destinations before
  consumer admission. Each task uses the existing atomic NPZ publisher and
  source cache cleanup. SIGINT stops batch admission. Admitted thread work
  can finish and publish its result before the interrupted batch exits, as
  for a signal sent to the batch process alone in process mode. A terminal
  process-group signal can also reach subprocesses.
- The stream overload of `retarget_smpl_cached` takes optional
  `RetargetHooks`. The begin hook runs immediately before trajectory solve.
  The end hook runs after filtering and finite-output validation, before
  result serialization. These are success-path hooks. A harness using a
  barrier must release its waiters if setup or a hook fails.

## Verification

```sh
cmake --build /path/to/build --target umr-native umr-test-batch-executor
ctest --test-dir /path/to/build --output-on-failure -R 'batch_executor|native-process'
```

The focused test validates output collisions, duplicate IDs, concurrent error
association, per-job profiles, and floating-point environment restoration.
Compilation and a focused linked run were carried out in a separate Linux
scratch directory using the existing native dependencies. The full motion
parity sweep across 1/2/4/8 workers, heterogeneous-model regression, process
group cancellation experiment, and ASan/TSan motion tests require the
integration validation environment.

## Separate-process timing gate

The offline `umr-test-parallel-retarget` driver accepts optional
`ready_path`, `go_path`, `end_path` and `barrier_timeout_ms` on the job.
For external gating, send one job to each persistent driver process with
`workers` set to `1`. The controller starts the wave after every ready
marker appears, writes each go marker, and records completion after every
end marker appears. The timeout applies to the wait between ready and go.
Each request needs fresh marker paths and a distinct trajectory output.
The controller can monitor the driver's completion record alongside marker
files so setup and solver errors surface immediately. The gate works with
the CPU and GPU backends when their respective builds are available.
